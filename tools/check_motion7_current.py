"""Summarize modeled Iq in physical move tests; input is a raw or gzipped controller CSV."""
import argparse
import csv
import gzip
import math
from pathlib import Path


def summarize(path):
    read = gzip.open if path.suffix == '.gz' else open
    samples, previous = {}, {}
    with read(path, 'rt', newline='') as stream:
        for row in csv.DictReader(stream):
            t, iq = float(row['time_s']), float(row['iq_a'])
            if not 6.0 <= t < 10.0:
                continue
            name = (row['leg'], row['axis'])
            if 'wheel_cmd_rad_s' in row and abs(float(row['wheel_cmd_rad_s'])) > 1e-8:
                raise ValueError((path, t, name, 'driven wheel during foot motion'))
            if not math.isfinite(iq) or abs(iq) > 1.50001 or int(row['nonfinite']) or not int(row['valid']):
                raise ValueError((path, t, name, 'invalid Iq frame'))
            if name in previous:
                old_t, old_iq = previous[name]
                prior = abs(old_iq) if iq * old_iq > 0 else 0
                if abs(t - old_t - .005) > 1e-6 or abs(iq) > prior + .03001:
                    raise ValueError((path, t, name, 'gap or excessive current increase'))
            previous[name] = t, iq
            samples.setdefault(name, []).append(iq)
    if len(samples) != 12 or any(len(x) != 800 for x in samples.values()):
        raise ValueError((path, 'incomplete move window'))
    def metrics(items):
        return (round(max(map(abs, items)), 4), round(math.sqrt(sum(x*x for x in items)/len(items)), 4),
                round(100*sum(abs(x) >= 1.49999 for x in items)/len(items), 3))
    return {k: metrics(v) for k, v in sorted(samples.items())}


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('csv', type=Path, nargs='+')
    for path in parser.parse_args().csv:
        print(path, 'leg/axis: peak_A, rms_A, time_at_cap_pct')
        for name, values in summarize(path).items():
            print(*name, *values)
