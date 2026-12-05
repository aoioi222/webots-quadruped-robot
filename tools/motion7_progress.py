"""Summarize actual chassis motion every second, in the frame at key press."""
import argparse
import csv
import gzip
import math
from pathlib import Path


def progress(path):
    with gzip.open(path, 'rt') as f:
        points = {round(float(r['t'])): tuple(float(r[k]) for k in ('x','y','yaw')) for r in csv.DictReader(f) if abs(float(r['t'])-round(float(r['t']))) < .00001}
    x0,y0,h0 = points[6]
    c,s = math.cos(math.radians(h0)),math.sin(math.radians(h0))
    for t in range(6,13):
        x,y,h = points[t]; x-=x0; y-=y0
        yield t, 1000*(c*x+s*y), 1000*(-s*x+c*y), math.remainder(h-h0,360)


if __name__ == '__main__':
    p=argparse.ArgumentParser(description=__doc__); p.add_argument('runs',type=Path,nargs='+')
    for run in p.parse_args().runs:
        print(run, 'time_s,forward_mm,left_mm,yaw_deg')
        for row in progress(run): print('%d,%.3f,%.3f,%.3f' % row)
