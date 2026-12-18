#!/usr/bin/env python3
"""Map accuracy, ghost obstacles and the failure flag of one run (task 3.5; Implementation Proposal 4.5, Table II).

  ~/.venvs/slam-eval/bin/python Code/evaluation/map_metrics.py <run folder> [--plot out.png]

metrics.py calls evaluate() for every run and stores the result as the "map" and "failure" parts of metrics.json;
run on its own, this script only prints them (and with --plot draws the check picture).

True map: the static objects of Code/tb3_slam_sim/tools/lab_layout.py -- the file the Gazebo worlds are generated
from: the 4 walls, the furniture boxes, the pillar and the barrel (all solid from the floor, so the lidar at 13 cm and
the depth camera see their outlines). It is moved into the SLAM map frame with the run's first ground-truth pose: the
map frame starts where the robot starts, as in the ATE (align_origin).

True surfaces = the faces of those objects that face open floor (sampled every 1 cm): not a wall's outside, not a
face pressed against a wall or another object -- the robot can't see those.
- Map accuracy, from the occupied cells of map.pgm (outside the moving obstacles' areas):
    map_err_mean_cm     mean distance from an occupied cell's centre to the nearest true surface
    map_precision_pct   % of occupied cells within TOL (10 cm = 2 cells) of a true surface
    map_recall_pct      % of the true surfaces with an occupied cell within TOL -- how much of the room the map shows. Only surfaces inside the
                        saved map's area count: map_saver crops the grid to the scan endpoints, so a wall lying
                        exactly on the grid's edge is cut off in some maps (rounding), not missed by SLAM
- Ghost obstacles: occupied cells inside the area a moving obstacle covers in lab_dynamic (its circle path + body
  radius + TOL) and farther than TOL from any static surface. Counted in the static world too, where it must be ~0.
- Level 3 worlds (Stage 6.2; true map and random paths from Code/tb3_slam_sim/tools/level3_worlds.py): in the corridor nothing
  moves. In the random world the obstacles roam the whole room, right up to the walls, so a wall drawn too far in would look
  like a ghost: there a ghost must lie on an obstacle's path (+ body radius + TOL) and farther than GHOST_CLEAR_RANDOM from any
  static surface, and every other cell counts for the map accuracy.
- Failure flag (did SLAM lose track?): failed if the scored poses cover less than MIN_COVERAGE of the true path
  (tracking stopped part-way) or the SLAM error ever exceeds MAX_ERROR_M (it carried on in the wrong place).
"""
import argparse
import importlib.util
import sys
from pathlib import Path

import numpy as np

TOL = 0.10            # m: a cell counts as on a surface within 10 cm (2 map cells of 5 cm)
SAMPLE_STEP = 0.01    # m between samples on the true surfaces
MIN_COVERAGE = 0.95   # failure: less than 95 % of the true path scored
MAX_ERROR_M = 2.0     # failure: SLAM more than 2 m off at any moment
GHOST_CLEAR_RANDOM = 0.20  # m, random world only (see above); 0 false ghosts in the 20 static-world maps of A and D
OCCUPIED_BELOW = 100  # map.pgm (trinary): occupied 0, unknown 205, free 254

LAYOUT = Path(__file__).resolve().parents[1] / 'tb3_slam_sim' / 'tools' / 'lab_layout.py'
LEVEL3 = LAYOUT.with_name('level3_worlds.py')


def _load(path):
    spec = importlib.util.spec_from_file_location(path.stem, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def load_layout(world='static'):
    """The layout of a world: static, dynamic (lab_layout.py), random or corridor (level3_worlds.py)."""
    if world in ('random', 'corridor'):
        level3 = _load(LEVEL3)
        lay = level3.layout(world)
        lay.RANDOM_PATHS = level3.random_paths() if world == 'random' else {}
        return lay
    return _load(LAYOUT)


def world_of(run):
    """The world of a run folder <config>/<world>/s<seed>."""
    return Path(run).resolve().parent.name


def static_shapes(lay):
    """Boxes (x0, y0, x1, y1) and circles (cx, cy, r) of everything that doesn't move, in world coordinates."""
    t, w, h = lay.WALL_T, lay.ROOM_W, lay.ROOM_H
    boxes = [(-t, -t, w + t, 0.0), (-t, h, w + t, h + t), (-t, 0.0, 0.0, h), (w, 0.0, w + t, h)]   # S N W E walls
    boxes += [b[:4] for b in lay.BOXES.values()]
    circles = [c[:3] for c in lay.CYLINDERS.values()]
    return np.array(boxes, float), np.array(circles, float)


def inside_any(px, py, boxes, circles, margin=0.0):
    hit = np.zeros(px.shape, bool)
    for x0, y0, x1, y1 in boxes:
        hit |= (px > x0 - margin) & (px < x1 + margin) & (py > y0 - margin) & (py < y1 + margin)
    for cx, cy, r in circles:
        hit |= np.hypot(px - cx, py - cy) < r + margin
    return hit


def surface_samples(lay, boxes, circles):
    """Points every SAMPLE_STEP on the outlines that face open floor (not against a wall or another object)."""
    pts, normals = [], []
    for x0, y0, x1, y1 in boxes:
        for (ax, ay), (bx, by), n in (((x0, y0), (x1, y0), (0, -1)), ((x1, y0), (x1, y1), (1, 0)),
                                      ((x1, y1), (x0, y1), (0, 1)), ((x0, y1), (x0, y0), (-1, 0))):
            k = max(1, int(np.hypot(bx - ax, by - ay) / SAMPLE_STEP))
            s = (np.arange(k) + 0.5) / k
            pts.append(np.c_[ax + (bx - ax) * s, ay + (by - ay) * s])
            normals.append(np.tile(n, (k, 1)))
    for cx, cy, r in circles:
        k = max(8, int(2 * np.pi * r / SAMPLE_STEP))
        a = (np.arange(k) + 0.5) / k * 2 * np.pi
        pts.append(np.c_[cx + r * np.cos(a), cy + r * np.sin(a)])
        normals.append(np.c_[np.cos(a), np.sin(a)])
    pts, normals = np.vstack(pts), np.vstack(normals)
    probe = pts + 0.02 * normals                          # 2 cm in front of the face
    in_room = (probe[:, 0] > 0) & (probe[:, 0] < lay.ROOM_W) & (probe[:, 1] > 0) & (probe[:, 1] < lay.ROOM_H)
    keep = in_room & ~inside_any(probe[:, 0], probe[:, 1], boxes, circles)
    return pts[keep]


def mover_zones(lay):
    """(cx, cy, radius) of the area each moving obstacle ever covers, plus TOL."""
    return np.array([(cx, cy, pr + br + TOL) for cx, cy, pr, _, _, br, _ in lay.MOVERS.values()], float)


def on_random_path(lay, wx, wy):
    """Is the point on the area an obstacle of the random world swept (path + body radius + TOL) during the drive?"""
    hit = np.zeros(wx.shape, bool)
    for name, path in lay.RANDOM_PATHS.items():
        reach = lay.MOVERS[name][5] + TOL
        for (_, ax, ay), (_, bx, by) in zip(path, path[1:]):
            dx, dy = bx - ax, by - ay
            f = np.clip(((wx - ax) * dx + (wy - ay) * dy) / max(dx * dx + dy * dy, 1e-12), 0.0, 1.0)
            hit |= np.hypot(wx - ax - f * dx, wy - ay - f * dy) <= reach
    return hit


def read_tum_first_pose(path):
    with open(path) as f:
        for line in f:
            if line.strip() and not line.startswith('#'):
                _, x, y, _, qx, qy, qz, qw = map(float, line.split()[:8])
                return x, y, np.arctan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
    raise ValueError(f'no pose in {path}')


def read_occupied(run):
    """Centres (map frame) of the occupied cells of map.pgm, the cell size and the grid's extent (map frame)."""
    from PIL import Image
    meta = {}
    for line in (run / 'map.yaml').read_text().splitlines():
        if ':' in line:
            k, v = line.split(':', 1)
            meta[k.strip()] = v.strip()
    res = float(meta['resolution'])
    ox, oy = [float(v) for v in meta['origin'].strip('[]').split(',')[:2]]
    img = np.asarray(Image.open(run / meta['image']))
    if meta.get('negate', '0').strip() == '1':
        img = 255 - img
    rows, cols = np.nonzero(img < OCCUPIED_BELOW)
    h = img.shape[0]
    extent = (ox, oy, ox + img.shape[1] * res, oy + h * res)
    return np.c_[ox + (cols + 0.5) * res, oy + (h - rows - 0.5) * res], res, extent


def evaluate(run, slam=None, gt_path_length_m=None, world=None):
    """{'map': ..., 'failure': ...} for one run folder. slam = metrics.json's 'slam' part (for the failure flag).
    world: which true map to use (default: the run folder's own world)."""
    run = Path(run)
    world = world_of(run) if world is None else world
    lay = load_layout(world)
    boxes, circles = static_shapes(lay)
    out = {}

    if (run / 'map.pgm').exists():
        cells_map, res, (gx0, gy0, gx1, gy1) = read_occupied(run)
        x0, y0, yaw0 = read_tum_first_pose(run / 'traj_gt.tum')        # map frame = robot start pose
        c, s = np.cos(yaw0), np.sin(yaw0)
        wx = x0 + c * cells_map[:, 0] - s * cells_map[:, 1]
        wy = y0 + s * cells_map[:, 0] + c * cells_map[:, 1]
        from scipy.spatial import cKDTree
        surface = surface_samples(lay, boxes, circles)
        d_static, _ = cKDTree(surface).query(np.c_[wx, wy])                 # to the nearest visible true surface
        zones = mover_zones(lay) if world != 'random' and lay.MOVERS else np.empty((0, 3))
        in_zone = np.zeros(wx.shape, bool)
        for cx, cy, r in zones:
            in_zone |= np.hypot(wx - cx, wy - cy) <= r
        ghost = in_zone & (d_static > TOL)
        mapped = ~in_zone
        if world == 'random':
            ghost = on_random_path(lay, wx, wy) & (d_static > GHOST_CLEAR_RANDOM)
            mapped = ~ghost
        sx, sy = surface[:, 0] - x0, surface[:, 1] - y0                    # world -> map frame
        mx, my = c * sx + s * sy, -s * sx + c * sy
        m = res / 2
        samples = surface[(mx > gx0 + m) & (mx < gx1 - m) & (my > gy0 + m) & (my < gy1 - m)]
        if mapped.any() and len(samples):
            nearest, _ = cKDTree(np.c_[wx[mapped], wy[mapped]]).query(samples)
            recall = float(np.mean(nearest <= TOL) * 100)
        else:
            recall = 0.0
        out['map'] = {
            'occupied_cells': int(len(wx)), 'cell_size_m': res,
            'map_err_mean_cm': float(d_static[mapped].mean() * 100) if mapped.any() else None,
            'map_precision_pct': float(np.mean(d_static[mapped] <= TOL) * 100) if mapped.any() else None,
            'map_recall_pct': recall,
            'ghost_cells': int(ghost.sum()), 'ghost_area_m2': float(ghost.sum() * res * res),
            'tolerance_m': TOL, 'surface_samples': int(len(samples)),
        }
        out['_plot'] = (wx, wy, d_static, ghost, samples, boxes, circles, zones)

    if slam is not None:
        if gt_path_length_m is None:
            gt = np.loadtxt(run / 'traj_gt.tum', usecols=(1, 2))
            gt_path_length_m = float(np.sum(np.hypot(*np.diff(gt, axis=0).T)))
        coverage = slam['path_length_m'] / gt_path_length_m if gt_path_length_m > 0 else 0.0
        reasons = []
        if coverage < MIN_COVERAGE:
            reasons.append(f'covers {coverage * 100:.0f} % of the route (< {MIN_COVERAGE * 100:.0f} %): lost track')
        if slam['ate_max_m'] > MAX_ERROR_M:
            reasons.append(f"max error {slam['ate_max_m']:.2f} m (> {MAX_ERROR_M:g} m)")
        out['failure'] = {'failed': bool(reasons), 'reasons': reasons, 'coverage_pct': coverage * 100,
                          'true_path_length_m': gt_path_length_m,
                          'min_coverage_pct': MIN_COVERAGE * 100, 'max_error_m': MAX_ERROR_M}
    return out


def plot(result, out_png, title=''):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle, Rectangle
    wx, wy, d, ghost, samples, boxes, circles, zones = result['_plot']
    m = result['map']
    fig, ax = plt.subplots(figsize=(9, 7.5), dpi=120)
    for x0, y0, x1, y1 in boxes:
        ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fc='#e6e5e1', ec='#8a8984', lw=0.8))
    ax.add_patch(Rectangle((0, 0), 0, 0, fc='#e6e5e1', ec='#8a8984', lw=0.8, label='true map (lab_layout.py)'))
    for cx, cy, r in circles:
        ax.add_patch(Circle((cx, cy), r, fc='#e6e5e1', ec='#8a8984', lw=0.8))
    for cx, cy, r in zones:
        ax.add_patch(Circle((cx, cy), r, fc='none', ec='#7c5cd6', lw=1, ls='--'))
    ax.plot([], [], color='#7c5cd6', lw=1, ls='--', label='area a moving obstacle covers (dynamic world)')
    ok = (d <= TOL) & ~ghost
    ax.scatter(wx[ok], wy[ok], s=2, c='#257de0', label='SLAM occupied, on a true surface')
    ax.scatter(wx[~ok & ~ghost], wy[~ok & ~ghost], s=2, c='#f47230', label='SLAM occupied, off (> 10 cm)')
    ax.scatter(wx[ghost], wy[ghost], s=6, c='#7c5cd6', label='ghost (moving-obstacle area)')
    ax.set_aspect('equal')
    ax.set_title(f"{title}: SLAM map vs. true map\nmap error {m['map_err_mean_cm']:.1f} cm mean · "
                 f"{m['map_precision_pct']:.0f} % of cells on a true surface · {m['map_recall_pct']:.0f} % of the "
                 f"surfaces mapped · ghost cells {m['ghost_cells']}", loc='left', fontsize=10)
    ax.set_xlabel('x (m)')
    ax.set_ylabel('y (m)')
    ax.legend(loc='upper left', bbox_to_anchor=(0, -0.08), ncol=2, frameon=False, fontsize=8)
    fig.tight_layout()
    fig.savefig(out_png)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('run', type=Path)
    ap.add_argument('--plot', type=Path, help='also draw the true map, the SLAM cells and the ghosts to this PNG')
    a = ap.parse_args()
    import json
    m = json.loads((a.run / 'metrics.json').read_text()) if (a.run / 'metrics.json').exists() else {}
    r = evaluate(a.run, m.get('slam'))
    if a.plot and '_plot' in r:
        plot(r, a.plot, '/'.join(a.run.resolve().parts[-3:]))
    r.pop('_plot', None)
    print(json.dumps(r, indent=2))


if __name__ == '__main__':
    sys.exit(main())
