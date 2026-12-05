"""Compare complete per-key runs; never combine results into a fictitious passing binary."""
import argparse
import json
from pathlib import Path


def report(path):
    data = json.loads(path.read_text(encoding='utf-8'))
    print(f"\n{path}: {data['sha256']['my_controller.exe']}")
    print('| 键 | 前向 mm | 左向 mm | 偏航 ° | 最低高度 mm | 松键最大余移 mm | 未通过项 |')
    print('|---|---:|---:|---:|---:|---:|---|')
    for key in ('NONE','W','S','A','D','Q','E'):
        row = data['cases'].get(key)
        if not row:
            continue
        m, p, stop = row['movement'], row['motion_release_posture'], row['release']
        fails = ', '.join(k for k,v in row['checks'].items() if not v) or '无'
        print(f"| {key} | {1000*m['dx_m']:.1f} | {1000*m['dy_m']:.1f} | {m['dyaw_deg']:.2f} | {1000*p['min_z_m']:.1f} | {1000*stop['peak_xy_m']:.1f} | {fails} |")


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('summaries', nargs='+', type=Path)
    for file in parser.parse_args().summaries:
        report(file)
