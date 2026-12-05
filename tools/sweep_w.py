"""Sweep forward-gait constants in the Webots controller, rebuilding and measuring each.

Only the forward (W) case is measured. A variant counts as progress when the pose
after settling, not the instant of release, shows net forward translation.
"""
import json
import os
import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / 'controllers/my_controller/hal_webots/webots_platform.c'
STRIDE = re.compile(r'\(move_axis\[0\] > 0\.0 \? [0-9.]+ : [0-9.]+\) \* move_axis\[0\]')
PITCH = re.compile(r'0\.18 \+ [0-9.]+ \* move_axis\[0\];')
KNEE = re.compile(r'move_amplitude \* \(-[0-9.]+ \+ [0-9.]+ \* lift\)')
HIP = re.compile(r'const double hip = [0-9.]+ \* knee')
ORDER = re.compile(r'const double offset = front > 0 \? \(lateral > 0 \? [0-9.]+ : [0-9.]+\) : '
                   r'\(lateral > 0 \? [0-9.]+ : [0-9.]+\);')
STANDARD_ORDER = (0.0, 0.50, 0.75, 0.25)

# name, stride_m, pitch_rad, (FL,FR,RL,RR) lift order, knee baseline_rad, lift_amp, hip_coef
VARIANTS = [
    ('hip060', 0.011, 0.03, STANDARD_ORDER, 0.155, 0.43, 0.6),
    ('hip070', 0.011, 0.03, STANDARD_ORDER, 0.155, 0.43, 0.7),
    ('hip080', 0.011, 0.03, STANDARD_ORDER, 0.155, 0.43, 0.8),
]


def apply(stride, pitch, order, knee_base, lift_amp, hip_coef):
    text = SOURCE.read_text(encoding='utf-8')
    text = STRIDE.sub(f'(move_axis[0] > 0.0 ? {stride} : 0.008) * move_axis[0]', text)
    text = PITCH.sub(f'0.18 + {pitch} * move_axis[0];', text)
    text = KNEE.sub(f'move_amplitude * (-{knee_base} + {lift_amp} * lift)', text)
    text = HIP.sub(f'const double hip = {hip_coef} * knee', text)
    fl, fr, rl, rr = order
    text = ORDER.sub(f'const double offset = front > 0 ? (lateral > 0 ? {fl} : {fr}) : '
                     f'(lateral > 0 ? {rl} : {rr});', text)
    SOURCE.write_text(text, encoding='utf-8')


def build():
    home = Path(os.environ['WEBOTS_HOME'])
    env = dict(os.environ, PATH=os.pathsep.join([str(home / 'msys64/mingw64/bin'),
                                                 str(home / 'msys64/usr/bin'), os.environ['PATH']]))
    result = subprocess.run([str(home / 'msys64/usr/bin/make.exe'), '-j4', '-C',
                             str(ROOT / 'controllers/my_controller')], env=env,
                            stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
    if result.returncode:
        raise RuntimeError('build failed')


def measure(name):
    out = ROOT / 'measurements/motion7' / f'w_{name}'
    subprocess.run([sys.executable, '-B', str(ROOT / 'tools/verify_motion7.py'),
                    '--out', str(out), '--case', 'W'], cwd=ROOT, check=False)
    return json.loads((out / 'summary.json').read_text(encoding='utf-8'))['cases']['W']


if __name__ == '__main__':
    for name, stride, pitch, order, knee_base, lift_amp, hip_coef in VARIANTS:
        apply(stride, pitch, order, knee_base, lift_amp, hip_coef)
        build()
        case = measure(name)
        settled, move = case['settled'], case['movement']
        print(f"{name}: release dx={1000*move['dx_m']:.1f} mm, settled dx={1000*settled['dx_m']:.1f} mm, "
              f"checks={case['checks']}", flush=True)
