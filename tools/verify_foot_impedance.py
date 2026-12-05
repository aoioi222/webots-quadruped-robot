"""Run the frozen foot impedance binary in disposable physical Webots worlds."""
import argparse
import csv
import gzip
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]


def score(rows, case):
    body = [r for r in rows if r['leg'] == 'FL']
    tail = [r for r in body if r['t'] >= 5]
    start = min(body, key=lambda r: abs(r['t']-6))
    end = body[-1]
    dx, dy = end['x']-start['x'], end['y']-start['y']
    c, s = math.cos(start['yaw']), math.sin(start['yaw'])
    forward, lateral = c*dx+s*dy, -s*dx+c*dy
    previous = {}
    electrical = True
    for row in rows:
        for a in range(3):
            iq = row[f'iq{a}']; old = previous.get((row['leg'], a), 0)
            prior = abs(old) if old*iq > 0 else 0
            electrical &= abs(iq) <= 1.500001 and abs(iq) <= prior+0.030001
            previous[row['leg'], a] = iq
    movement = [r for r in rows if 6 <= r['t'] <= 10]
    stepping = sum(any(r['leg'] == leg and r['swing'] and not r['contact'] for r in movement)
                   for leg in ('FL', 'FR', 'RL', 'RR'))
    checks = dict(complete=len(rows) == 12/0.005*4,
                  finite=all(math.isfinite(v) for r in rows for k,v in r.items() if k!='leg'),
                  upright=min(r['z'] for r in tail) >= .18 and max(abs(r[k]) for r in tail for k in ('roll','pitch')) <= math.radians(12),
                  full_gravity=all(abs(r['gravity']-9.81)<1e-5 for r in tail),
                  kinematics=max(r['fk_error'] for r in rows)<.001,
                  current=electrical, wheels_zero=all(r['wheel_cmd']==0 for r in rows),
                  enabled=all(r['enabled'] for r in body))
    if case == 'NONE':
        checks['stationary'] = math.hypot(dx,dy)<.005
    elif case in ('W','S','A','D'):
        main, cross = (forward,lateral) if case in ('W','S') else (lateral,forward)
        checks['progress'] = main*(1 if case in ('W','A') else -1)>=.012 and abs(main)>abs(cross)
        checks['physical_steps'] = stepping>=2
        late=[r for r in body if r['t']>=11]
        checks['settled'] = math.hypot(late[-1]['x']-late[0]['x'],late[-1]['y']-late[0]['y'])<.005
    elif case in ('Q','E'):
        checks['progress'] = math.remainder(end['yaw']-start['yaw'],2*math.pi)*(1 if case=='Q' else -1)>=math.radians(3)
    elif case == 'OBSTACLE':
        hits=[r for r in rows if r['obstacle'] and r['swing']]
        latched=[r for r in rows if r['collision_latched']]
        checks['actual_collision'] = bool(hits)
        checks['response'] = bool(latched) and bool(hits) and latched[0]['t']-hits[0]['t']<=.015
        checks['no_new_swing'] = bool(latched) and not any(r['swing'] for r in rows if r['t']>latched[0]['t']+.02)
        checks['stopped'] = bool(latched) and math.hypot(body[-1]['x']-body[-201]['x'],body[-1]['y']-body[-201]['y'])<.005
    return dict(passed=all(checks.values()),checks=checks,forward_m=forward,lateral_m=lateral,
                yaw_deg=math.degrees(math.remainder(end['yaw']-start['yaw'],2*math.pi)),
                min_height_m=min(r['z'] for r in tail),max_tilt_deg=math.degrees(max(abs(r[k]) for r in tail for k in ('roll','pitch'))),
                max_fk_error_m=max(r['fk_error'] for r in rows),physical_swing_legs=stepping)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out',type=Path,required=True)
    parser.add_argument('--exe',type=Path,default=ROOT/'controllers/foot_impedance/foot_impedance.exe')
    parser.add_argument('--case',action='append',choices=('NONE','W','S','A','D','Q','E','OBSTACLE'))
    args=parser.parse_args()
    args.out.mkdir(parents=True,exist_ok=False)
    home=Path(os.environ['WEBOTS_HOME']); binary=home/'msys64/mingw64/bin'
    env=dict(os.environ,PATH=os.pathsep.join(map(str,[binary,home/'lib/controller',os.environ['PATH']])),FI_TEST_DURATION='12')
    result={'cases':{},'sha256':{}}
    with tempfile.TemporaryDirectory(prefix='fi_') as tmp:
        base=Path(tmp); ctrl=base/'controllers/foot_impedance'; ctrl.mkdir(parents=True)
        (base/'protos').mkdir(); (base/'worlds').mkdir()
        exe=args.exe.resolve()
        shutil.copyfile(exe,ctrl/'foot_impedance.exe')
        shutil.copyfile(ROOT/'protos/QuadrupedV11_1.proto',base/'protos/QuadrupedV11_1.proto')
        original=(ROOT/'worlds/foot_impedance.wbt').read_text(encoding='utf-8')
        for path in (exe,ROOT/'protos/QuadrupedV11_1.proto',ROOT/'worlds/foot_impedance.wbt'):
            result['sha256'][path.name]=hashlib.sha256(path.read_bytes()).hexdigest()
        for case in args.case or ('NONE','W','S','A','D','Q','E','OBSTACLE'):
            local=env.copy(); local.pop('FI_TEST_MOVE',None)
            if case!='NONE': local['FI_TEST_MOVE']='W' if case=='OBSTACLE' else case
            world=base/'worlds/check.wbt'
            text=original
            if case=='OBSTACLE':
                for x in (.17,-.17):
                    for y in (.095,-.095):
                        text+=f'''\nSolid {{
  translation {x} {y} 0.097
  children [ Shape {{ appearance PBRAppearance {{ baseColor 0.9 0.2 0.1 }} geometry Box {{ size 0.06 0.06 0.02 }} }} ]
  boundingObject Box {{ size 0.06 0.06 0.02 }}
  locked TRUE
}}\n'''
            world.write_text(text,encoding='utf-8')
            dest=args.out/case; dest.mkdir()
            with (dest/'webots.log').open('w',encoding='utf-8') as log:
                process=subprocess.run([str(binary/'webots.exe'),'--batch','--mode=fast','--no-rendering','--stdout','--stderr',str(world)],env=local,cwd=base,stdout=log,stderr=subprocess.STDOUT,timeout=90)
            trace=ctrl/'impedance.csv'
            if not trace.exists(): raise RuntimeError(f'No trace: {dest}')
            with trace.open() as f:
                rows=[{k:(v if k=='leg' else float(v)) for k,v in r.items()} for r in csv.DictReader(f)]
            row=score(rows,case); row['exit_code']=process.returncode; row['passed'] &= process.returncode==0
            result['cases'][case]=row
            with trace.open('rb') as src,gzip.open(dest/'impedance.csv.gz','wb') as dst: shutil.copyfileobj(src,dst)
            trace.unlink()
            (args.out/'summary.json').write_text(json.dumps(result,indent=2)+'\n',encoding='utf-8')
            print(case,json.dumps(row),flush=True)
    return 0 if all(r['passed'] for r in result['cases'].values()) else 1


if __name__=='__main__': raise SystemExit(main())
