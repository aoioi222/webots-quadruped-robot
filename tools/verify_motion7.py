"""Measure the deployed 7 kg controller, without changing world physics or controller arguments."""
import argparse
import csv
import gzip
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import statistics
import subprocess
import tempfile
from datetime import datetime

ROOT = Path(__file__).resolve().parents[1]
KEYS = ('NONE', 'W', 'S', 'A', 'D', 'Q', 'E')
LEGS = ('FL','FR','RL','RR')
C = r'''
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <webots/robot.h>
#include <webots/supervisor.h>
int main(void) {
  wb_robot_init();
  WbNodeRef dog=NULL, wi=NULL, wheels[4];
  WbFieldRef children=wb_supervisor_node_get_field(wb_supervisor_node_get_root(),"children");
  for(int i=0;i<wb_supervisor_field_get_count(children);++i) {
    WbNodeRef n=wb_supervisor_field_get_mf_node(children,i);
    const char *type=wb_supervisor_node_get_type_name(n);
    if(!strcmp(type,"QuadrupedV11_1")) dog=n;
    if(!strcmp(type,"WorldInfo")) wi=n;
  }
  int dt=(int)wb_robot_get_basic_time_step();
  if(!dog || !wi || dt!=5) goto error;
  WbFieldRef args=wb_supervisor_node_get_field(dog,"controllerArgs");
  if(wb_supervisor_field_get_count(args)!=1 || strcmp(wb_supervisor_field_get_mf_string(args,0),"--profile-7kg") ||
     strcmp(wb_supervisor_field_get_sf_string(wb_supervisor_node_get_field(dog,"controller")),"my_controller")) goto error;
  WbFieldRef gravity=wb_supervisor_node_get_field(wi,"gravity");
  FILE *f=fopen("physical.csv","w");
  if(!f) goto error;
  const char *legs[]={"FL","FR","RL","RR"};
  fprintf(f,"t,x,y,z,roll,pitch,yaw,g");
  for(int i=0;i<4;++i) {
    char def[50]; snprintf(def,sizeof def,"WHEEL_%s_SOLID",legs[i]);
    wheels[i]=wb_supervisor_node_get_from_proto_def(dog,def);
    if(!wheels[i]) goto error;
    wb_supervisor_node_enable_contact_points_tracking(wheels[i],dt,false);
    fprintf(f,",%s_contact,%s_z,%s_slip",legs[i],legs[i],legs[i]);
  }
  fputc('\n',f);
  while(wb_robot_step(dt)!=-1) {
    double t=wb_robot_get_time(); const double *p=wb_supervisor_node_get_position(dog), *r=wb_supervisor_node_get_orientation(dog);
    const double deg=57.29577951308232;
    fprintf(f,"%.3f,%.9f,%.9f,%.9f,%.7f,%.7f,%.7f,%.7f",t,p[0],p[1],p[2],deg*atan2(r[7],r[8]),deg*atan2(-r[6],hypot(r[7],r[8])),deg*atan2(r[3],r[0]),wb_supervisor_field_get_sf_float(gravity));
    for(int i=0;i<4;++i) {
      const double *center=wb_supervisor_node_get_position(wheels[i]), *v=wb_supervisor_node_get_velocity(wheels[i]);
      int n=0, floor=0; double slip=0;
      const WbContactPoint *contacts=wb_supervisor_node_get_contact_points(wheels[i],false,&n);
      for(int j=0;j<n;++j) {
        const double *q=contacts[j].point;
        if(fabs(q[2])>.003) continue;
        double x=q[0]-center[0],y=q[1]-center[1],z=q[2]-center[2];
        slip=fmax(slip,hypot(v[0]+v[4]*z-v[5]*y,v[1]+v[5]*x-v[3]*z)); floor=1;
      }
      fprintf(f,",%d,%.8f,%.8f",floor,center[2],slip);
    }
    fputc('\n',f); if(t>=12-1e-9) break;
  }
  fclose(f); wb_supervisor_simulation_quit(0); wb_robot_cleanup(); return 0;
error:
  fprintf(stderr,"Physical observer could not verify world identity or devices\n"); wb_supervisor_simulation_quit(2); wb_robot_cleanup(); return 2;
}
'''

def score(path,key):
    with path.open() as f:
        rows=[{k:float(v) for k,v in r.items()} for r in csv.DictReader(f)]
    if len(rows)!=2400 or any(not all(map(math.isfinite,r.values())) or abs(r['t']-i*.005)>1e-6 for i,r in enumerate(rows,1)):
        raise ValueError('Incomplete/nonfinite Webots trace')
    # Accumulate incremental yaw so turns crossing the +/-180 degree seam keep their sign.
    for prev,r in zip(rows,rows[1:]): r['yaw']=prev['yaw']+math.remainder(r['yaw']-prev['yaw'],360)
    pre=rows[999:1200]; move=rows[1199:2000]; stop=rows[1999:]; late=rows[2199:]; full=rows[1199:]
    c=math.cos(math.radians(move[0]['yaw'])); s=math.sin(math.radians(move[0]['yaw']))
    def pose(r,a):
        x,y=r['x']-a['x'],r['y']-a['y']; return (c*x+s*y,-s*x+c*y,r['yaw']-a['yaw'])
    def segment(window):
        offsets=[pose(r,window[0]) for r in window]; return dict(dx_m=offsets[-1][0],dy_m=offsets[-1][1],dyaw_deg=offsets[-1][2],peak_xy_m=max(math.hypot(x,y) for x,y,_ in offsets),peak_yaw_deg=max(abs(a) for _,_,a in offsets))
    def posture(window):
        return dict(min_z_m=min(r['z'] for r in window),max_z_m=max(r['z'] for r in window),max_roll_deg=max(abs(r['roll']) for r in window),max_pitch_deg=max(abs(r['pitch']) for r in window),gravity_error=max(abs(r['g']-9.81) for r in window))
    def upright(p,zmin,zmax,angle):
        return zmin<=p['min_z_m']<=p['max_z_m']<=zmax and max(p['max_roll_deg'],p['max_pitch_deg'])<=angle and p['gravity_error']<1e-5
    def foot(window,leg):
        contact=[bool(r[leg+'_contact']) for r in window]; slip=[r[leg+'_slip'] for r,on in zip(window,contact) if on]; z=[r[leg+'_z'] for r in window]
        return dict(contact_fraction=sum(contact)/len(contact),liftoffs=sum(a and not b for a,b in zip(contact,contact[1:])),touchdowns=sum(not a and b for a,b in zip(contact,contact[1:])),height_range_m=max(z)-min(z),mean_contact_slip_m_s=statistics.mean(slip) if slip else None)
    a,b,d=posture(pre),posture(full),segment(move); h=segment(stop); l=segment(late); pre_d=segment(pre)
    feet={leg:foot(move,leg) for leg in LEGS}; settle_feet={leg:foot(stop,leg) for leg in LEGS}
    anchor=sum(any(r[leg+'_contact'] and r[leg+'_slip']<=.015 for leg in LEGS) for r in move)/len(move)
    # Release-time displacement can land at a swing maximum. The settled pose at
    # the end of the trace is what tells whether the robot actually went there.
    def offset_of(r):
        x,y=r['x']-move[0]['x'],r['y']-move[0]['y']; return (c*x+s*y,-s*x+c*y,r['yaw']-move[0]['yaw'])
    sx,sy,sh=offset_of(rows[-1]); settled=dict(dx_m=sx,dy_m=sy,dyaw_deg=sh)
    if key=='NONE': directional=d['peak_xy_m']<=.005 and d['peak_yaw_deg']<=2; sustained=directional
    elif key in 'WSAD':
        primary=d['dx_m'] if key in 'WS' else d['dy_m']; cross=d['dy_m'] if key in 'WS' else d['dx_m']; directional=primary*(1 if key in 'WA' else -1)>=.02 and abs(primary)>abs(cross) and abs(d['dyaw_deg'])<=15
        sp,sc=(sx,sy) if key in 'WS' else (sy,sx); sustained=sp*(1 if key in 'WA' else -1)>=.012 and abs(sp)>abs(sc) and abs(sh)<=15
    else:
        directional=d['dyaw_deg']*(1 if key=='Q' else -1)>=5 and d['peak_xy_m']<=.05
        sustained=sh*(1 if key=='Q' else -1)>=3 and math.hypot(sx,sy)<=.06
    checks=dict(prestand=upright(a,.20,.23,5) and pre_d['peak_xy_m']<.005 and pre_d['peak_yaw_deg']<2,upright=upright(b,.18,.25,12),directional=directional,sustained=sustained,
                physical_steps=(key=='NONE' or (sum(f['liftoffs']>0 and f['touchdowns']>0 and f['height_range_m']>=.002 for f in feet.values())>=2 and anchor>=.50)),
                stop=h['peak_xy_m']<=.03 and h['peak_yaw_deg']<=8 and l['peak_xy_m']<=.005 and l['peak_yaw_deg']<=2)
    return dict(passed=all(checks.values()),checks=checks,prestand=a,prestand_drift=pre_d,movement=d,settled=settled,motion_release_posture=b,release=h,last_second=l,feet=feet,release_feet=settle_feet,low_slip_support_fraction=anchor)

def summarize_current(path):
    """Keep electrical evidence separate from the observer's physical score."""
    joints = {(leg,axis):[] for leg in LEGS for axis in ('HAA','HFE','KFE')}
    wheel_peak=None
    with path.open() as f:
        for r in csv.DictReader(f):
            timeseries=joints[r['leg'],r['axis']]; t=float(r['time_s']); iq=float(r['iq_a'])
            if t>=6 and 'wheel_cmd_rad_s' in r:
                wheel=float(r['wheel_cmd_rad_s'])
                if not math.isfinite(wheel): raise ValueError('Nonfinite wheel command')
                wheel_peak=max(wheel_peak or 0,abs(wheel))
            if not math.isfinite(iq) or abs(t-.005*(len(timeseries)+1))>1e-6:
                raise ValueError('Nonfinite current or broken time sequence')
            timeseries.append((t,iq,int(r['valid']),int(r['nonfinite']),int(r['saturated'])))
    n={len(v) for v in joints.values()}
    if not n.issubset({2399,2400}) or len(n)!=1: raise ValueError('Broken twelve-joint current trace')
    held={leg+'_'+axis:[v for v in seq if 6<=v[0]<=10] for (leg,axis),seq in joints.items()}
    samples=[v for seq in held.values() for v in seq]; peak=max(abs(v[1]) for v in samples)
    return dict(samples_per_joint=n.pop(),wheel_peak_cmd_rad_s_6_to_12=wheel_peak,held_peak_current_a=peak,held_valid_in_limit=peak<=1.50001 and all(v[2] and not v[3] for v in samples),held_per_joint={name:dict(rms_a=math.sqrt(statistics.mean(v[1]**2 for v in seq)),peak_abs_a=max(abs(v[1]) for v in seq),fraction_saturated=statistics.mean(v[4] for v in seq)) for name,seq in held.items()})


def main():
    p=argparse.ArgumentParser(description=__doc__); p.add_argument('--out',type=Path,default=ROOT/'measurements/motion7'/datetime.now().strftime('%Y%m%d-%H%M%S-%f')); p.add_argument('--case',choices=KEYS,action='append'); p.add_argument('--exe',type=Path,default=ROOT/'controllers/my_controller/my_controller.exe'); args=p.parse_args()
    cases=args.case or KEYS
    if len(set(cases))!=len(cases): p.error('Cases must be unique')
    home=Path(os.environ['WEBOTS_HOME']); bin=home/'msys64/mingw64/bin'; env=dict(os.environ,PATH=os.pathsep.join(map(str,[bin,home/'lib/controller',os.environ['PATH']]))); env.pop('WEBOTS_7KG_MOVE',None)
    out=args.out.resolve(); out.mkdir(parents=True,exist_ok=False); print('Output:',out,flush=True)
    world=ROOT/'worlds/el05_7kg_stand.wbt'; proto=ROOT/'protos/QuadrupedV11_1.proto'; result={'cases':{},'sha256':{},'criteria':{'prestand_5_to_6':'All z 0.20..0.23 m, |roll,pitch| <=5 deg, displacement <5 mm, yaw <2 deg at Earth gravity.', 'motion_release_6_to_12':'All z 0.18..0.25 m, |roll,pitch| <=12 deg at Earth gravity.', 'motion_6_to_10':'Translation >=20 mm signed, larger than cross-axis, |net yaw| <=15 deg; turn >=5 deg signed with <=50 mm wander. Baseline peak <=5 mm and <=2 deg.', 'foot_evidence':'At least two wheels each leave and regain floor and change height >=2 mm; at least one supporting contact moving <=15 mm/s on >=50% of frames. Slip proxy is rigid-body horizontal contact-point speed, not proof of no slip.', 'release_10_to_12':'Peak excursion <=30 mm and <=8 deg from release; <=5 mm and <=2 deg from 11 to 12 s.'}}
    with tempfile.TemporaryDirectory(prefix='motion7_') as tmp:
        base=Path(tmp); (base/'protos').mkdir(); (base/'worlds').mkdir(); observer=base/'controllers/observer'; observer.mkdir(parents=True); ctrl=base/'controllers/my_controller'; ctrl.mkdir()
        frozen=ctrl/'my_controller.exe'; shutil.copyfile(args.exe,frozen); shutil.copyfile(proto,base/'protos'/proto.name); source=observer/'observer.c'; source.write_text(C,encoding='utf-8'); original=world.read_bytes()
        for name,data in [(world.name,original),(proto.name,(base/'protos'/proto.name).read_bytes()),(frozen.name,frozen.read_bytes()),(source.name,source.read_bytes())]: result['sha256'][name]=hashlib.sha256(data).hexdigest()
        subprocess.run([bin/'gcc.exe','-std=c11','-O2','-Wall',source,'-I'+str(home/'include/controller/c'),'-L'+str(home/'lib/controller'),'-lController','-lm','-o',observer/'observer.exe'],env=env,check=True)
        for key in cases:
            w=base/'worlds'/(key+'.wbt'); w.write_bytes(original+b'\nRobot { name "motion observer" controller "observer" supervisor TRUE }\n'); dest=out/key; dest.mkdir(); local=env.copy()
            if key!='NONE': local['WEBOTS_7KG_MOVE']=key
            with (dest/'webots.log').open('w') as f:
                subprocess.run([bin/'webots.exe','--batch','--mode=fast','--no-rendering','--stdout','--stderr',w],env=local,cwd=base,stdout=f,stderr=subprocess.STDOUT,check=True,timeout=180)
            trace=observer/'physical.csv'; row=score(trace,key); result['cases'][key]=row
            current=ctrl/'profile7_current.csv'
            if current.is_file():
                metrics=row['controller_current']=summarize_current(current)
                row['checks']['current_valid']=metrics['held_valid_in_limit']
                if metrics['wheel_peak_cmd_rad_s_6_to_12'] is not None:
                    row['checks']['wheels_zero']=metrics['wheel_peak_cmd_rad_s_6_to_12']==0
            elif key!='NONE': row['checks']['current_valid']=False
            row['passed']=all(row['checks'].values())
            for path in [trace,*ctrl.glob('*.csv')]:
                with path.open('rb') as src,gzip.open(dest/(path.name+'.gz'),'wb') as dst: shutil.copyfileobj(src,dst)
                path.unlink()
            print(key,row['checks'],row['movement'],flush=True)
            (out/'summary.json').write_text(json.dumps(result,indent=2)+'\n',encoding='utf-8')
    return 0 if all(x['passed'] for x in result['cases'].values()) else 1

if __name__=='__main__': raise SystemExit(main())
