"""Build the Webots controller and measure lateral yaw in four fresh flat worlds."""
import argparse
import csv
import hashlib
import math
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
from datetime import datetime

ROOT = Path(__file__).resolve().parents[1]
CTRL = ROOT / 'controllers' / 'my_controller'
CASES = ('normal-left', 'normal-right', 'climb-left', 'climb-right')


def summarize(path):
    with path.open() as f:
        rows = [{k: float(v) for k, v in r.items()} for r in csv.DictReader(f)]
    if len(rows) != 1201 or any(abs(r['time_s'] - (2.3 + i * .005)) > 1e-6 or
                                not all(map(math.isfinite, r.values())) for i, r in enumerate(rows)):
        raise RuntimeError(f'Incomplete or nonfinite trace: {path}')
    steady = [r for r in rows if r['time_s'] >= 4.3]
    if not all(r['valid'] for r in steady):
        raise RuntimeError(f'Wrong mode or posture in steady window: {path}')
    yaw = [r['yaw_deg'] for r in steady]
    return dict(pp_deg=round(max(yaw)-min(yaw), 5), drift_deg=round(yaw[-1]-yaw[0], 5),
                lateral_m=rows[-1]['lateral_m'], steady_lateral_m=round(steady[-1]['lateral_m']-steady[0]['lateral_m'], 8),
                full_drift_deg=rows[-1]['yaw_deg'])


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out', type=Path, default=ROOT/'yaw_runs'/datetime.now().strftime('%Y%m%d-%H%M%S-%f'))
    ap.add_argument('--binary', type=Path, help='Use this frozen controller instead of building')
    ap.add_argument('--case', choices=CASES, action='append', help='Run only selected cases')
    args = ap.parse_args()
    webots = Path(os.environ['WEBOTS_HOME'])
    mingw = webots/'msys64/mingw64/bin'
    usr = webots/'msys64/usr/bin'
    env = dict(os.environ, PATH=os.pathsep.join(map(str, [mingw, usr, os.environ['PATH']])))
    binary = args.binary or CTRL/'my_controller.exe'
    if not args.binary:
        subprocess.run([str(usr/'make.exe'), '-j4'], env=env, cwd=CTRL, check=True)
    out = args.out.resolve()
    out.mkdir(parents=True, exist_ok=False)
    print('Output:', out, flush=True)
    (out/'controller.sha256').write_text(hashlib.sha256(binary.read_bytes()).hexdigest()+'\n')
    with tempfile.TemporaryDirectory(prefix='yaw_') as temp:
        project = Path(temp)
        worlds = project/'worlds'
        worlds.mkdir()
        controller = project/'controllers/my_controller'
        controller.mkdir(parents=True)
        shutil.copyfile(binary, controller/'my_controller.exe')
        proto = ROOT/'protos/QuadrupedV11_1.proto'
        # Keep production wheel/floor friction, robot pose and timestep. Omit nearby debris and barriers.
        with (out/'summary.csv').open('w', newline='') as summary:
            writer = None
            for case in args.case or CASES:
                world = worlds/(case+'.wbt')
                world.write_text(f'''#VRML_SIM R2025a utf8
EXTERNPROTO "{proto.as_posix()}"
WorldInfo {{ basicTimeStep 5 randomSeed 1 optimalThreadCount 1 contactProperties [
 ContactProperties {{ material1 "v11_1_wheel" coulombFriction [ 0.05, 0.9, 0.85 ] bounce 0 forceDependentSlip [ 0.012, 0, 0 ] }} ] }}
Viewpoint {{ position 2 0 1 }}
Solid {{ name "floor" boundingObject Plane {{ size 100 100 }} }}
QuadrupedV11_1 {{ translation 0.37999 -0.00108484 0.221 rotation 0 0 1 1.5708 controllerArgs [ "--yaw-test" "{case}" ] }}
''', encoding='utf-8')
                with (out/(case+'.log')).open('w') as log:
                    subprocess.run([str(mingw/'webots.exe'), '--batch', '--mode=fast', '--no-rendering', '--stdout', '--stderr', str(world)],
                                   stdout=log, stderr=subprocess.STDOUT, env=env, timeout=120, check=True)
                raw = out/(case+'.csv')
                shutil.copyfile(controller/f'hal_yaw_{case}.csv', raw)
                row = dict(case=case, **summarize(raw))
                if writer is None:
                    writer = csv.DictWriter(summary, fieldnames=list(row)); writer.writeheader()
                writer.writerow(row); summary.flush()
                print(row, flush=True)


if __name__ == '__main__':
    main()
