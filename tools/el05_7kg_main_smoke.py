"""Run the interactive 7 kg controller's finite smoke test in an isolated project."""
import argparse
from pathlib import Path
import hashlib
import os
import re
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--log', type=Path, required=True)
    args = parser.parse_args()
    log = args.log.resolve()
    log.parent.mkdir(parents=True, exist_ok=True)
    webots = Path(os.environ['WEBOTS_HOME'])
    mingw = webots / 'msys64/mingw64/bin'
    usr = webots / 'msys64/usr/bin'
    env = dict(os.environ, PATH=os.pathsep.join(map(str, [mingw, usr, os.environ['PATH']])))
    src = ROOT / 'controllers/my_controller'
    subprocess.run([str(usr / 'make.exe'), '-j4'], cwd=src, env=env, check=True)
    with tempfile.TemporaryDirectory(prefix='el05_main_') as tmp:
        project = Path(tmp)
        controller = project / 'controllers/my_controller'
        controller.mkdir(parents=True)
        exe = controller / 'my_controller.exe'
        shutil.copyfile(src / exe.name, exe)
        world = project / 'worlds/el05_7kg_stand.wbt'
        world.parent.mkdir()
        text = (ROOT / 'worlds' / world.name).read_text(encoding='utf-8')
        text, count = re.subn(r'controllerArgs\s*\[\s*"--profile-7kg"\s*\]', 'controllerArgs [ "--profile-7kg" "--smoke-test" ]', text)
        if count != 1:
            raise RuntimeError('Expected interactive profile arguments in 7 kg world')
        world.write_text(text.replace('../protos/QuadrupedV11_1.proto', (ROOT / 'protos/QuadrupedV11_1.proto').as_posix()), encoding='utf-8')
        with log.open('w', encoding='utf-8') as stream:
            print('controller sha256:', hashlib.sha256(exe.read_bytes()).hexdigest(), file=stream, flush=True)
            subprocess.run([str(mingw / 'webots.exe'), '--batch', '--mode=fast', '--no-rendering', '--stdout', '--stderr', str(world)], cwd=project, env=env, stdout=stream, stderr=subprocess.STDOUT, timeout=100, check=True)
        marker = (controller / 'current_profile_check.txt').read_text().strip()
        with log.open('a', encoding='utf-8') as stream:
            print(marker, file=stream)
        if not marker.startswith('current-profile smoke PASS '):
            raise RuntimeError(marker)
        print(marker, log)


if __name__ == '__main__':
    main()
