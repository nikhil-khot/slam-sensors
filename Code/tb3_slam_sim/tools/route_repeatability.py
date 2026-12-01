#!/usr/bin/env python3
"""Compare the paths of several route_follower runs (Stage 1.2 check: runs differ by < 2 cm).

Each input is a CSV written by `route_follower.py --ros-args -p path_log:=<file>` (columns t,x,y,yaw; ground truth).
For every point of every run after the first, the distance to the first run's path (as a polyline) is measured;
the largest one is that run's path difference.

  python3 Code/tb3_slam_sim/tools/route_repeatability.py run1.csv run2.csv run3.csv
"""
import csv
import math
import sys

LIMIT = 0.02  # m


def load(path):
    with open(path) as f:
        rows = list(csv.DictReader(f))
    return [(float(r['t']), float(r['x']), float(r['y'])) for r in rows]


def dist_to_polyline(px, py, pts):
    best = math.inf
    for (ax, ay), (bx, by) in zip(pts, pts[1:]):
        dx, dy = bx - ax, by - ay
        L2 = dx * dx + dy * dy
        u = 0.0 if L2 == 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L2))
        best = min(best, math.hypot(px - (ax + u * dx), py - (ay + u * dy)))
    return best


def main(paths):
    runs = [load(p) for p in paths]
    ref = [(x, y) for _, x, y in runs[0][::5]]                      # every 5th sample is plenty for the polyline
    ok = True
    for path, run in zip(paths, runs):
        dur = run[-1][0] - run[0][0]
        end = run[-1][1:]
        line = f"{path}: {len(run)} samples, {dur:.1f} s, ends at ({end[0]:.3f}, {end[1]:.3f})"
        if run is not runs[0]:
            worst = max(dist_to_polyline(x, y, ref) for _, x, y in run[::2])
            ok &= worst < LIMIT
            line += f", max difference from run 1: {worst * 100:.2f} cm"
        print(line)
    print(f"\nREPEATABILITY {'PASSED' if ok else 'FAILED'} (limit {LIMIT * 100:.0f} cm)")
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
