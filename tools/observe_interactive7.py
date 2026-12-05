"""Observe the deployed interactive controller, without inputs, in a disposable Webots project."""
import argparse
import csv
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
C = r'''
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <webots/robot.h>
#include <webots/supervisor.h>
int main(void) {
  wb_robot_init();
  WbFieldRef children = wb_supervisor_node_get_field(wb_supervisor_node_get_root(), "children");
  WbNodeRef dog = NULL, wi = NULL;
  for (int i = 0; i < wb_supervisor_field_get_count(children); ++i) {
    WbNodeRef n = wb_supervisor_field_get_mf_node(children, i);
    if (!strcmp(wb_supervisor_node_get_type_name(n), "QuadrupedV11_1")) dog = n;
    if (!strcmp(wb_supervisor_node_get_type_name(n), "WorldInfo")) wi = n;
  }
  if (!dog || !wi) { wb_supervisor_simulation_quit(2); return 2; }
  WbFieldRef gravity = wb_supervisor_node_get_field(wi,"gravity");
  WbFieldRef args = wb_supervisor_node_get_field(dog,"controllerArgs");
  FILE *meta=fopen("identity.txt","w");
  if (!meta) { wb_supervisor_simulation_quit(2); return 2; }
  fprintf(meta,"observed controller=%s argc=%d", wb_supervisor_field_get_sf_string(wb_supervisor_node_get_field(dog,"controller")), wb_supervisor_field_get_count(args));
  for (int i=0;i<wb_supervisor_field_get_count(args);i++) fprintf(meta," arg=%s",wb_supervisor_field_get_mf_string(args,i));
  fputc('\n',meta); fclose(meta);
  const int dt=(int)wb_robot_get_basic_time_step();
  const char *defs[]={"WHEEL_FL_SOLID","WHEEL_FR_SOLID","WHEEL_RL_SOLID","WHEEL_RR_SOLID"};
  WbNodeRef wheel[4];
  for (int i=0;i<4;i++) {
    wheel[i]=wb_supervisor_node_get_from_proto_def(dog,defs[i]);
    if (!wheel[i]) { wb_supervisor_simulation_quit(2); return 2; }
    wb_supervisor_node_enable_contact_points_tracking(wheel[i],dt,false);
  }
  FILE *f=fopen("trace.csv","w");
  if (!f) { wb_supervisor_simulation_quit(2); return 2; }
  fputs("time_s,z_m,roll_deg,pitch_deg,gravity_m_s2,wheel_floor_mask\n",f);
  while (wb_robot_step(dt)!=-1) {
    double t=wb_robot_get_time(), z=wb_supervisor_node_get_position(dog)[2];
    const double *r=wb_supervisor_node_get_orientation(dog);
    double roll=atan2(r[7],r[8])*57.29577951308232, pitch=atan2(-r[6],hypot(r[7],r[8]))*57.29577951308232;
    int mask=0;
    for(int i=0;i<4;i++) {
      int count=0;
      const WbContactPoint *p=wb_supervisor_node_get_contact_points(wheel[i],false,&count);
      for(int j=0;j<count;j++) if (fabs(p[j].point[2])<0.003) mask |= 1<<i;
    }
    fprintf(f,"%.6f,%.10f,%.8f,%.8f,%.8f,%d\n",t,z,roll,pitch,wb_supervisor_field_get_sf_float(gravity),mask);
    if(t>=12.0-1e-9) break;
  }
  fclose(f); wb_supervisor_simulation_quit(0); wb_robot_cleanup(); return 0;
}
'''

def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out', type=Path, required=True, help='Fresh evidence directory')
    p.add_argument('--world', type=Path, default=ROOT/'worlds/el05_7kg_stand.wbt')
    p.add_argument('--exe', type=Path, default=ROOT/'controllers/my_controller/my_controller.exe')
    args=p.parse_args()
    out=args.out.resolve(); out.mkdir(parents=True,exist_ok=False)
    home=Path(os.environ['WEBOTS_HOME']); bin=home/'msys64/mingw64/bin'
    env=dict(os.environ, PATH=os.pathsep.join(map(str,[bin,home/'lib/controller',os.environ['PATH']])))
    with tempfile.TemporaryDirectory(prefix='observe7_') as tmp:
        base=Path(tmp); observer=base/'controllers/observer'; observer.mkdir(parents=True)
        ctr=base/'controllers/my_controller'; ctr.mkdir(); exe=ctr/'my_controller.exe'; shutil.copyfile(args.exe,exe)
        worlds=base/'worlds'; worlds.mkdir(); protos=base/'protos'; protos.mkdir()
        proto=protos/'QuadrupedV11_1.proto'; shutil.copyfile(ROOT/'protos'/proto.name,proto)
        world=worlds/'el05_7kg_stand.wbt'; original=args.world.read_bytes()
        world.write_bytes(original+b'\nRobot { name "independent observer" controller "observer" supervisor TRUE }\n')
        source=observer/'observer.c'; source.write_text(C,encoding='utf-8')
        subprocess.run([bin/'gcc.exe','-O2',source,'-I'+str(home/'include/controller/c'),'-L'+str(home/'lib/controller'),'-lController','-lm','-o',observer/'observer.exe'],env=env,check=True)
        with (out/'webots.log').open('w') as log:
            subprocess.run([bin/'webots.exe','--batch','--mode=fast','--no-rendering','--stdout','--stderr',world],env=env,cwd=base,stdout=log,stderr=subprocess.STDOUT,check=True,timeout=180)
        shutil.copyfile(observer/'trace.csv',out/'trace.csv')
        shutil.copyfile(observer/'identity.txt',out/'identity.txt')
        hashes=dict(controller=sha(exe),world=hashlib.sha256(original).hexdigest(),proto=sha(proto),observer=sha(source))
    text=(out/'identity.txt').read_text()
    if 'observed controller=my_controller argc=1 arg=--profile-7kg' not in text:
        raise ValueError('Original interactive arguments not observed')
    with (out/'trace.csv').open() as f: rows=[{k:float(v) for k,v in row.items()} for row in csv.DictReader(f)]
    if len(rows)!=2400 or any(abs(r['time_s']-.005*i)>1e-6 or not all(map(math.isfinite,r.values())) for i,r in enumerate(rows,1)):
        raise ValueError('Incomplete trace')
    tail=[r for r in rows if r['time_s']>=9]
    def bounds(key, data): return [min(r[key] for r in data),max(r[key] for r in data)]
    z=bounds('z_m',tail); g=bounds('gravity_m_s2',tail); roll=max(abs(r['roll_deg']) for r in tail); pitch=max(abs(r['pitch_deg']) for r in tail)
    summary=dict(sha256=hashes,samples=len(rows),score_window_s=[9,12],window_samples=len(tail),z_range_m=z,peak_abs_roll_deg=roll,peak_abs_pitch_deg=pitch,gravity_range_m_s2=g,full_gravity_range_m_s2=bounds('gravity_m_s2',rows),four_wheel_contact_samples=sum(r['wheel_floor_mask']==15 for r in tail),criteria='Every score-window sample: z within [0.20,0.23] m; absolute roll and pitch <=5 deg; gravity 9.81 +/- 0.00001 m/s2.',contact_method='Per-wheel Webots contact point within 3 mm of floor z=0. Bits FL,FR,RL,RR from least significant. Proximity indicates contact, not contact force.',held=.20<=z[0]<=z[1]<=.23 and max(roll,pitch)<=5 and max(abs(v-9.81) for v in g)<1e-5)
    (out/'summary.json').write_text(json.dumps(summary,indent=2)+'\n'); print(json.dumps(summary,indent=2))

if __name__=='__main__': main()
