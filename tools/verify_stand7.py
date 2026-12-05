"""Run fresh Webots standing trials on Windows. Output dir must not already exist."""
import argparse
import csv
import gzip
import hashlib
import json
import math
import os
from pathlib import Path
import re
import shutil
import subprocess
import tempfile
from datetime import datetime

ROOT = Path(__file__).resolve().parents[1]
LEGS = ('FL', 'FR', 'RL', 'RR')
AXES = ('HAA', 'HFE', 'KFE')
CASES = [(135, False), (135, True), (90, True)]


def replace(text, old, new, count):
    if text.count(old) != count:
        raise ValueError('Unexpected PROTO structure at '+old)
    return text.replace(old, new)


def score(path, height):
    joints = {f'{leg}_{axis}': [] for leg in LEGS for axis in AXES}
    with path.open() as f:
        for row in csv.DictReader(f):
            data = [float(row[k]) for k in ('height_m','roll_deg','pitch_deg','error_deg','speed_rad_s','request_nm','iq_a')]
            joint = joints[row['leg']+'_'+row['axis']]
            if not all(map(math.isfinite,data)) or abs(data[-1]) > 1.50001 or int(row['step']) != len(joint)+1:
                raise ValueError('Invalid trace')
            joint.append(data)
    if any(len(rows)!=1000 for rows in joints.values()): raise ValueError('Incomplete run')
    ref = joints['FL_HAA']; out = {}
    for window, start in [('full',0), ('last_second',800)]:
        rows = ref[start:]
        items = [r for samples in joints.values() for r in samples[start:]]
        metrics = dict(min_z_m=min(r[0] for r in rows), mean_z_m=sum(r[0] for r in rows)/len(rows),
                       max_roll_deg=max(abs(r[1]) for r in rows),max_pitch_deg=max(abs(r[2]) for r in rows),
                       max_error_deg=max(abs(r[3]) for r in items),
                       max_any_cap_s=max(sum(abs(r[-1])>=1.49999 for r in samples[start:])*.005 for samples in joints.values()))
        out[window] = metrics
    out['per_joint_last_second'] = {name:dict(mean_error_deg=sum(r[3] for r in samples[-200:])/200,
        max_abs_error_deg=max(abs(r[3]) for r in samples[-200:]),peak_speed_rad_s=max(abs(r[4]) for r in samples[-200:]),
        mean_iq_a=sum(r[6] for r in samples[-200:])/200,at_cap_s=sum(abs(r[6])>=1.49999 for r in samples[-200:])*.005,
        demand_over_cap_s=sum(abs(r[5])>1.005 for r in samples[-200:])*.005) for name,samples in joints.items()}
    m = out['last_second']; out['held'] = m['min_z_m']>=.9*height and max(m['max_roll_deg'],m['max_pitch_deg'])<=5 and m['max_error_deg']<=10
    return out


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out',type=Path,default=ROOT/'stand7_runs'/datetime.now().strftime('%Y%m%d-%H%M%S-%f'))
    p.add_argument('--helper',type=Path,default=ROOT.parent/'HAL/RCS_Template_F407/RCS/user/robot/Motor/edulite05_current.h')
    args=p.parse_args(); out=args.out.resolve(); out.mkdir(parents=True,exist_ok=False)
    home=Path(os.environ['WEBOTS_HOME']); bin=home/'msys64/mingw64/bin'; exe=bin/'webots.exe'
    env=dict(os.environ,PATH=os.pathsep.join([str(bin),str(home/'lib/controller'),os.environ['PATH']]))
    proto=ROOT/'protos/QuadrupedV11_1.proto'; original=proto.read_text(encoding='utf-8'); source=ROOT/'controllers/stand7_verify/stand7_verify.c'
    result={'sha256':{f.name:hashlib.sha256(f.read_bytes()).hexdigest() for f in [source,proto,args.helper]},'cases':{}}
    with tempfile.TemporaryDirectory(prefix='stand7_') as tmp:
        base=Path(tmp); ctr=base/'controllers/stand7_verify'; ctr.mkdir(parents=True); worlds=base/'worlds'; worlds.mkdir(); protos=base/'protos'; protos.mkdir()
        shutil.copyfile(args.helper,ctr/'edulite05_current.h')
        subprocess.run([str(bin/'gcc.exe'),'-std=c11','-O2',str(source),'-I'+str(ctr),'-I'+str(home/'include/controller/c'),'-L'+str(home/'lib/controller'),'-lController','-lm','-o',str(ctr/'stand7_verify.exe')],check=True,env=env)
        for beta,biased,mode in [(b,c,m) for m in ('cold','ramp') for b,c in CASES]+[(135,False,'servo')]:
            label=f'beta{beta}-'+('biased' if biased else 'centered')+'-'+mode; knee=math.radians(180-beta)
            hip=math.atan2(.1025*math.sin(knee),.0924+.1025*math.cos(knee)); height=.04+.0924*math.cos(hip)+.1025*math.cos(hip-knee)
            text=original
            for key,ref in [('0.414160932',hip),('0.7853981634',knee)]:
                for prefix in ['position ', 'rotation 0 '+('1' if key.startswith('0.41') else '-1')+' 0 ']:
                    text=replace(text,prefix+key,prefix+str(ref),4)
            com='0.15 0.08 0' if biased else '0 0 0'
            text=replace(text,'mass IS bodyMass\n      centerOfMass [ 0 0 0 ]','mass IS bodyMass\n      centerOfMass [ '+com+' ]',1)
            if abs(sum(map(float,re.findall(r'^\s+mass ([\d.]+)\s*$',text,re.M)))+1.48-7)>1e-6: raise ValueError('Mass budget changed')
            (protos/proto.name).write_text(text,encoding='utf-8'); world=worlds/(label+'.wbt')
            world.write_text(f'''#VRML_SIM R2025a utf8
EXTERNPROTO "../protos/{proto.name}"
DEF WI WorldInfo {{ gravity {0 if mode == "ramp" else 9.81} basicTimeStep 5 randomSeed 1 optimalThreadCount 1 contactProperties [ ContactProperties {{ material1 "v11_1_wheel" coulombFriction [ 0.05, 0.9, 0.85 ] bounce 0 forceDependentSlip [ 0.012, 0, 0 ] }} ] }}
Viewpoint {{ position 2 0 1 }}
Solid {{ name "floor" boundingObject Plane {{ size 100 100 }} }}
QuadrupedV11_1 {{ bodyMass 1.48 translation 0 0 {height} rotation 0 0 1 1.5708 controller "stand7_verify" controllerArgs [ "{hip}" "{knee}" "{mode}" ] }}
''',encoding='utf-8')
            trace=ctr/'trace.csv'
            if trace.exists(): raise ValueError('Stale trace')
            with (out/(label+'.log')).open('w') as log:
                subprocess.run([str(exe),'--batch','--mode=fast','--no-rendering','--stdout','--stderr',str(world)],env=env,stdout=log,stderr=subprocess.STDOUT,check=True,timeout=120)
            report=score(trace,height); report.update(target_z_m=height,chassis_com_m=com,mode=mode); result['cases'][label]=report
            with gzip.open(out/(label+'.csv.gz'),'wb') as dst, trace.open('rb') as src: shutil.copyfileobj(src,dst)
            trace.unlink(); print(label,report['held'],report['last_second'],flush=True)
            (out/'summary.json').write_text(json.dumps(result,indent=2)+'\n',encoding='utf-8')


if __name__=='__main__': main()
