#!/usr/bin/env python3
"""Statistics and figures of the 100 official runs (task 5.1; Implementation Proposal 4.5).

  ~/.venvs/slam-eval/bin/python Code/evaluation/analyze_seeds.py

Reads  results/seeds1-10/results.csv and every run's trajectories + map. Changes no run.
Writes results/seeds1-10/analysis/
         tables.md              mean +- std per condition; every planned comparison with its test
         tests.csv              the same comparisons, all metrics, one row each
         heading.csv            per run: heading error and rotation drift (computed here, not in metrics.json)
         ate_by_config.png      SLAM ATE, every seed as a dot + mean +- std
         metrics_bars.png       bar charts per metric (mean +- std)
         error_over_time.png    position error during the run, mean and range over the seeds
         paths.png              all SLAM paths over the true path
         a_vs_d.png             Config A vs. D on the same noisy seed
         imu_effect.png         heading and position error, A vs. D, odometry alone and SLAM
         first_leg.png          where the lidar configs lose distance: error along the first leg
         ghost_map.png          SLAM map vs. true map with the ghost cells (Config A, dynamic)

Statistics (planned in the Implementation Proposal): the seeds are shared by all configs, so every comparison is paired by
seed: Wilcoxon signed-rank test (exact, two-sided, n = 10), Holm correction over the 13 planned comparisons of a metric
(4 config pairs x 2 worlds + static vs. dynamic for 5 configs; 8 for the odometry, where static vs. dynamic has no meaning
for wheels and IMU). SLAM ATE is the main metric. std = sample standard deviation. The 95 % interval of the mean
difference is a bootstrap over the 10 seeds (fixed random seed).
Heading: yaw error after aligning the start pose, like the ATE. Rotation drift: evo RPE, angle, per 1 m travelled.
"""
import csv
import sys
import warnings
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from evo.core import metrics, sync
from evo.tools import file_interface
from matplotlib.ticker import FixedFormatter, FixedLocator, NullLocator
from scipy.stats import wilcoxon

from map_metrics import evaluate as map_evaluate, load_layout, plot as map_plot, static_shapes
from plot_run import GRID, INK, INK2, ODOM, SLAM, SURFACE, TRUTH, read_map, to_start_frame

REPO = Path(__file__).resolve().parents[2]
RESULTS = REPO / 'results' / 'seeds1-10'
OUT = RESULTS / 'analysis'
SEEDS = range(1, 11)
WORLDS = ('static', 'dynamic')
NAMES = {'A': 'lidar + wheels', 'B': 'lidar only', 'C': 'camera only', 'D': 'lidar + EKF', 'E': 'camera + EKF'}
STATIC_COLOR, DYNAMIC_COLOR = '#257de0', '#f47230'
# One fixed colour per config (palette slots 1-5); the lidar configs get the three that stay apart when lines cross
COLOR = {'A': '#257de0', 'D': '#f47230', 'B': '#00b894', 'C': '#f2a600', 'E': '#ee7fac'}
PAIRS = [('A', 'D', 'C3'), ('A', 'B', 'C2'), ('B', 'C', 'C1'), ('C', 'E', 'C4')]
METRICS = {   # key: (label, unit, digits)
    'slam_ate_rmse_cm': ('SLAM ATE', 'cm', 2),
    'slam_rpe_rmse_cm_per_m': ('RPE, translation', 'cm/m', 2),
    'slam_rot_rpe_deg_per_m': ('RPE, rotation', 'deg/m', 2),
    'slam_heading_rmse_deg': ('SLAM heading error', 'deg', 2),
    'map_err_mean_cm': ('Map error', 'cm', 2),
    'odom_ate_rmse_cm': ('Odometry ATE (before SLAM)', 'cm', 1),
    'odom_heading_rmse_deg': ('Odometry heading error', 'deg', 2),
}
ODOM_METRICS = ('odom_ate_rmse_cm', 'odom_heading_rmse_deg')
T = np.arange(2.0, 198.5, 0.5)   # s, common time axis for the error curves
LEG1 = (T >= 6) & (T <= 57)      # first leg: straight along x, from x = 1.8 m to 8.6 m
LEG1_END = (T >= 45) & (T <= 57)
LEG_ENDS = {'leg 1': 58.0, 'leg 2': 98.0, 'leg 3': 156.0, 'leg 4': 198.0}   # s, just before each turn and at the end
CART = (T >= 108) & (T <= 118)   # dynamic world: an obstacle (Cart N) moves in the camera's view, early on leg 3


# ---------------------------------------------------------------- data
def yaw(q_wxyz):
    w, x, y, z = q_wxyz.T
    return np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def run_dir(config, world, seed):
    return RESULTS / config / world / f's{seed}'


def load_run(config, world, seed, name):
    """Estimate aligned at the start pose, like metrics.py: heading RMSE, rotation drift, error curves, xy path."""
    run = run_dir(config, world, seed)
    gt = file_interface.read_tum_trajectory_file(str(run / 'traj_gt.tum'))
    est = file_interface.read_tum_trajectory_file(str(run / name))
    valid = np.linalg.norm(est.orientations_quat_wxyz, axis=1) > 0.5      # RTAB-Map's empty "lost" poses
    if not valid.all():
        est.reduce_to_ids(np.flatnonzero(valid))
    gt, est = sync.associate_trajectories(gt, est, max_diff=0.02)
    est.align_origin(gt)
    t = gt.timestamps
    pos = np.linalg.norm(est.positions_xyz[:, :2] - gt.positions_xyz[:, :2], axis=1) * 100
    head = yaw(est.orientations_quat_wxyz) - yaw(gt.orientations_quat_wxyz)
    head = np.degrees((head + np.pi) % (2 * np.pi) - np.pi)
    rpe = metrics.RPE(metrics.PoseRelation.rotation_angle_deg, delta=1.0, delta_unit=metrics.Unit.meters, all_pairs=False)
    rpe.process_data((gt, est))
    start = gt.poses_se3[0]
    return {'heading_rmse': float(np.sqrt(np.mean(head ** 2))),
            'rot_rpe': float(rpe.get_statistic(metrics.StatisticsType.rmse)),
            'pos_curve': np.interp(T, t, pos), 'head_curve': np.interp(T, t, np.abs(head)),
            'dx_curve': np.interp(T, t, est.positions_xyz[:, 0] - gt.positions_xyz[:, 0]) * 100,   # cm, + = too far east
            'true_x': np.interp(T, t, gt.positions_xyz[:, 0]),
            'xy': to_start_frame(est, start), 'gt_xy': to_start_frame(gt, start)}


def load_all():
    table = {}
    with open(RESULTS / 'results.csv', newline='') as f:
        for r in csv.DictReader(f):
            table[r['config'], r['world'], int(r['seed'])] = r
    missing = [(c, w, s) for c in NAMES for w in WORLDS for s in SEEDS if (c, w, s) not in table]
    if missing:
        sys.exit(f'missing runs in results.csv: {missing}')
    runs = {}
    for key, r in table.items():
        runs[key] = {'slam': load_run(*key, 'traj_est.tum'), 'odom': load_run(*key, 'traj_odom.tum')}
        r['slam_heading_rmse_deg'] = runs[key]['slam']['heading_rmse']
        r['slam_rot_rpe_deg_per_m'] = runs[key]['slam']['rot_rpe']
        r['odom_heading_rmse_deg'] = runs[key]['odom']['heading_rmse']
        r['odom_rot_rpe_deg_per_m'] = runs[key]['odom']['rot_rpe']
    return table, runs


def values(table, config, world, key):
    return np.array([float(table[config, world, s][key]) for s in SEEDS])


def beams_along_x(x, y=2.0, movers=False):
    """How many of the 360 lidar beams at (x, y) end, within range, on a surface that faces along x (so that driving along x
    changes their length). Moving obstacles at the centre of their circle."""
    lay = load_layout()
    boxes, circles = static_shapes(lay)
    circles = list(circles) + ([(m[0], m[1], m[5]) for m in lay.MOVERS.values()] if movers else [])
    a = np.radians(np.arange(360) + 1e-4)
    dx, dy = np.cos(a), np.sin(a)
    best, along = np.full(360, np.inf), np.zeros(360, bool)

    def hit(dist, ok, facing_x):
        closer = ok & (dist > 0) & (dist < best)
        best[closer] = dist[closer]
        along[closer] = np.broadcast_to(facing_x, 360)[closer]

    for x0, y0, x1, y1 in list(boxes) + [(0, 0, lay.ROOM_W, lay.ROOM_H)]:
        for wall in (x0, x1):
            d = (wall - x) / dx
            hit(d, (y0 <= y + d * dy) & (y + d * dy <= y1), True)
        for wall in (y0, y1):
            d = (wall - y) / dy
            hit(d, (x0 <= x + d * dx) & (x + d * dx <= x1), False)
    for cx, cy, r in circles:
        b = (x - cx) * dx + (y - cy) * dy
        disc = b * b - ((x - cx) ** 2 + (y - cy) ** 2 - r * r)
        d = -b - np.sqrt(np.where(disc > 0, disc, np.nan))
        hit(np.nan_to_num(d, nan=-1.0), disc > 0, np.abs((x + d * dx - cx) / r) > 0.5)
    return int((along & (best <= lay.LIDAR_RANGE)).sum())


# ---------------------------------------------------------------- statistics
def compare(a, b):
    """Paired comparison b - a over the seeds."""
    d = b - a
    boot = np.random.default_rng(0).choice(d, (10000, len(d))).mean(axis=1)
    return {'mean_a': a.mean(), 'mean_b': b.mean(), 'diff': d.mean(), 'lo': np.percentile(boot, 2.5),
            'hi': np.percentile(boot, 97.5), 'b_lower': int((d < 0).sum()), 'p': float(wilcoxon(a, b, method='exact').pvalue)}


def holm(p):
    p = np.asarray(p)
    order = np.argsort(p)
    adjusted = np.maximum.accumulate(p[order] * (len(p) - np.arange(len(p))))
    out = np.empty(len(p))
    out[order] = np.minimum(adjusted, 1.0)
    return out


def all_tests(table):
    tests = []
    for key in METRICS:
        family = []
        for a, b, question in PAIRS:
            for w in WORLDS:
                family.append({'metric': key, 'question': question, 'comparison': f'{a} vs. {b}', 'world': w,
                               **compare(values(table, a, w, key), values(table, b, w, key))})
        if key not in ODOM_METRICS:
            for c in NAMES:
                family.append({'metric': key, 'question': 'C6', 'comparison': f'{c}: static vs. dynamic', 'world': 'both',
                               **compare(values(table, c, 'static', key), values(table, c, 'dynamic', key))})
        for row, p in zip(family, holm([r['p'] for r in family])):
            row['p_holm'] = p
        tests += family
    return tests


def fmt_p(p):
    return '< 0.001' if p < 0.001 else f'{p:.3f}'


def write_tables(table, runs, tests):
    lines = ['<!-- Written by Code/evaluation/analyze_seeds.py; don\'t edit by hand. -->', '',
             '## Results per condition (mean ± standard deviation, 10 seeds)', '',
             '| Cond. | Config | World | SLAM ATE (cm) | RPE (cm/m) | RPE rotation (°/m) | Heading error (°) | Map error (cm) | '
             'Ghost cells | Odometry ATE (cm) | Failure flag | ATE > 0.5 m |', '|' + '---|' * 12]
    number = {(c, w): 2 * i + 1 + j for i, c in enumerate('ABCDE') for j, w in enumerate(WORLDS)}
    for (c, w), n in number.items():
        def ms(key, digits):
            v = values(table, c, w, key)
            return f'{v.mean():.{digits}f} ± {v.std(ddof=1):.{digits}f}'
        failed = sum(table[c, w, s]['failed'] == 'yes' for s in SEEDS)
        over = int((values(table, c, w, 'slam_ate_rmse_cm') > 50).sum())
        lines.append(f'| {n} | {c} ({NAMES[c]}) | {w} | **{ms("slam_ate_rmse_cm", 2)}** | {ms("slam_rpe_rmse_cm_per_m", 2)} | '
                     f'{ms("slam_rot_rpe_deg_per_m", 2)} | {ms("slam_heading_rmse_deg", 2)} | {ms("map_err_mean_cm", 2)} | '
                     f'{ms("ghost_cells", 0)} | {ms("odom_ate_rmse_cm", 1)} | {failed} of 10 | {over} of 10 |')
    lines += ['', '*Failure flag:* less than 95 % of the route covered, or more than 2 m off at any moment. *ATE > 0.5 m:* the limit '
              'named in the Implementation Proposal (4.5).', '']
    lines += ['## Error along the first leg (cm; mean ± standard deviation over 10 seeds)', '',
              'Estimated minus true x at the end of the first leg (mean of 45-57 s); the leg is straight along x. Negative = the '
              'distance driven is estimated too short.', '', '| Config | World | Odometry | SLAM |', '|---|---|---|---|']
    for c in 'ADB':
        for w in WORLDS:
            o, m = (curves(runs, c, w, level, 'dx_curve')[:, LEG1_END].mean(axis=1) for level in ('odom', 'slam'))
            lines.append(f'| {c} ({NAMES[c]}) | {w} | {o.mean():+.1f} ± {o.std(ddof=1):.1f} | {m.mean():+.1f} ± {m.std(ddof=1):.1f} |')
    spots = (3.0, 3.5, 4.0, 4.5, 5.0, 5.5, 6.0, 7.0, 8.0)
    lines += ['', 'Lidar beams (of 360) that end within range on a surface facing along x, for a robot on the first leg (from '
              '`lab_layout.py`, moving obstacles at the centre of their circle):', '',
              '| Robot at x (m) | ' + ' | '.join(f'{x:g}' for x in spots) + ' |', '|' + '---|' * (len(spots) + 1),
              '| static world | ' + ' | '.join(str(beams_along_x(x)) for x in spots) + ' |',
              '| dynamic world | ' + ' | '.join(str(beams_along_x(x, movers=True)) for x in spots) + ' |', '']
    lines += ['## Error along the route (mean over 10 seeds)', '',
              'SLAM error at the end of each leg. *108-118 s* = largest position error in that time; in the dynamic world the '
              'obstacle "Cart N" is in front of the camera then.', '',
              '| Config | World | ' + ' | '.join(f'Position, end of {k} (cm)' for k in LEG_ENDS) + ' | '
              + ' | '.join(f'Heading, end of {k} (°)' for k in LEG_ENDS) + ' | Position, 108-118 s (cm): mean, lowest-highest seed |',
              '|' + '---|' * 11]
    for c in NAMES:
        for w in WORLDS:
            pos, head = (curves(runs, c, w, 'slam', k) for k in ('pos_curve', 'head_curve'))
            at = [int(np.argmin(np.abs(T - t))) for t in LEG_ENDS.values()]
            peak = pos[:, CART].max(axis=1)
            lines.append(f'| {c} ({NAMES[c]}) | {w} | ' + ' | '.join(f'{pos[:, i].mean():.1f}' for i in at) + ' | '
                         + ' | '.join(f'{head[:, i].mean():.1f}' for i in at)
                         + f' | {peak.mean():.0f}, {peak.min():.0f}-{peak.max():.0f} |')
    lines.append('')
    for key, (label, unit, digits) in METRICS.items():
        rows = [t for t in tests if t['metric'] == key]
        lines += [f'## {label} ({unit}): planned comparisons', '',
                  '| Question | Comparison | World | Mean, first | Mean, second | Difference [95 % interval] | Second lower in | p | '
                  'p (Holm) | Significant |', '|' + '---|' * 10]
        for t in rows:
            lines.append(f'| {t["question"]} | {t["comparison"]} | {t["world"]} | {t["mean_a"]:.{digits}f} | {t["mean_b"]:.{digits}f} | '
                         f'{t["diff"]:+.{digits}f} [{t["lo"]:+.{digits}f}, {t["hi"]:+.{digits}f}] | {t["b_lower"]} of 10 | {fmt_p(t["p"])} | '
                         f'{fmt_p(t["p_holm"])} | {"**yes**" if t["p_holm"] < 0.05 else "no"} |')
        lines.append('')
    lines.append('Wilcoxon signed-rank test, exact, two-sided, paired by seed (smallest possible p with 10 seeds: 0.002); Holm '
                 'correction within each metric; significant = p (Holm) < 0.05.')
    (OUT / 'tables.md').write_text('\n'.join(lines) + '\n', encoding='utf-8')
    with open(OUT / 'tests.csv', 'w', newline='') as f:
        w = csv.writer(f, lineterminator='\n')
        w.writerow(['metric', 'question', 'comparison', 'world', 'mean_first', 'mean_second', 'diff', 'diff_lo95', 'diff_hi95',
                    'second_lower_in', 'p', 'p_holm'])
        for t in tests:
            w.writerow([t['metric'], t['question'], t['comparison'], t['world']]
                       + [f'{t[k]:.4f}' for k in ('mean_a', 'mean_b', 'diff', 'lo', 'hi')]
                       + [t['b_lower'], f'{t["p"]:.5f}', f'{t["p_holm"]:.5f}'])
    with open(OUT / 'heading.csv', 'w', newline='') as f:
        w = csv.writer(f, lineterminator='\n')
        keys = ['slam_heading_rmse_deg', 'slam_rot_rpe_deg_per_m', 'odom_heading_rmse_deg', 'odom_rot_rpe_deg_per_m']
        w.writerow(['config', 'world', 'seed'] + keys)
        for (c, wo, s), r in sorted(table.items(), key=lambda kv: (kv[0][0], WORLDS.index(kv[0][1]), kv[0][2])):
            w.writerow([c, wo, s] + [f'{r[k]:.4f}' for k in keys])


# ---------------------------------------------------------------- figures
def style(ax, grid='y'):
    ax.set_facecolor(SURFACE)
    ax.grid(axis=grid, color=GRID, lw=0.8)
    ax.set_axisbelow(True)
    for side in ('top', 'right'):
        ax.spines[side].set_visible(False)


def save(fig, name):
    fig.patch.set_facecolor(SURFACE)
    fig.savefig(OUT / name, dpi=160, facecolor=SURFACE)
    plt.close(fig)


def title(fig, head, sub):
    fig.text(0.01, 0.985, head, ha='left', va='top', fontsize=13, color=INK)
    fig.text(0.01, 0.985 - 0.30 / fig.get_figheight(), sub, ha='left', va='top', fontsize=9.5, color=INK2)


def fig_ate(table):
    fig, ax = plt.subplots(figsize=(9, 5.4))
    jitter = np.linspace(-0.09, 0.09, 10)
    for i, c in enumerate('ABCDE'):
        for off, w, color, marker in ((-0.2, 'static', STATIC_COLOR, 'o'), (0.2, 'dynamic', DYNAMIC_COLOR, 'D')):
            v = values(table, c, w, 'slam_ate_rmse_cm')
            ax.scatter(i + off + jitter, v, s=34, marker=marker, color=color, alpha=0.55, lw=0, zorder=2,
                       label=f'{w} world (one mark = one seed)' if i == 0 else None)
            lo = max(v.mean() - v.std(ddof=1), 1.0)
            ax.plot([i + off] * 2, [lo, v.mean() + v.std(ddof=1)], color=INK, lw=1.4, zorder=3)
            ax.plot([i + off - 0.13, i + off + 0.13], [v.mean()] * 2, color=INK, lw=2.4, zorder=3,
                    label='mean ± standard deviation' if i == 0 and w == 'static' else None)
            ax.annotate(f'{v.mean():.1f}', (i + off, max(v.max(), v.mean() + v.std(ddof=1))), xytext=(0, 6),
                        textcoords='offset points', ha='center', fontsize=9, color=INK)
    ax.set_yscale('log')
    ticks = [2, 5, 10, 20, 50, 100]
    ax.yaxis.set_major_locator(FixedLocator(ticks))
    ax.yaxis.set_major_formatter(FixedFormatter([str(t) for t in ticks]))
    ax.yaxis.set_minor_locator(NullLocator())
    ax.set_ylim(1.8, 130)
    ax.set_xticks(range(5), [f'{c}\n{NAMES[c]}' for c in 'ABCDE'])
    ax.set_ylabel('SLAM ATE, RMSE (cm, log scale)', color=INK2)
    style(ax)
    ax.legend(frameon=False, loc='upper center', bbox_to_anchor=(0.5, -0.13), ncol=3, fontsize=9, labelcolor=INK2)
    fig.tight_layout(rect=(0, 0, 1, 0.90))
    title(fig, 'Lidar SLAM with wheels (A) or EKF (D) is the most accurate', '10 noise seeds per condition; number = mean')
    save(fig, 'ate_by_config.png')


def fig_bars(table):
    panels = [('slam_ate_rmse_cm', 'SLAM ATE (cm)'), ('slam_rpe_rmse_cm_per_m', 'RPE, translation (cm per m)'),
              ('slam_heading_rmse_deg', 'SLAM heading error (°)'), ('odom_ate_rmse_cm', 'Odometry ATE, before SLAM (cm)'),
              ('map_err_mean_cm', 'Map error (cm)'), ('ghost_cells', 'Ghost cells (400 cells = 1 m²)')]
    fig, axes = plt.subplots(2, 3, figsize=(13, 7))
    for ax, (key, label) in zip(axes.flat, panels):
        top = 0
        for i, c in enumerate('ABCDE'):
            for off, w, color in ((-0.18, 'static', STATIC_COLOR), (0.18, 'dynamic', DYNAMIC_COLOR)):
                v = values(table, c, w, key)
                sd = v.std(ddof=1)
                ax.bar(i + off, v.mean(), 0.33, color=color, label=f'{w} world' if i == 0 else None)
                ax.plot([i + off] * 2, [max(v.mean() - sd, 0), v.mean() + sd], color=INK, lw=1.2)
                digits = 0 if key == 'ghost_cells' else 1
                ax.annotate(f'{v.mean():.{digits}f}', (i + off, v.mean() + sd), xytext=(0, 3), textcoords='offset points',
                            ha='center', fontsize=8, color=INK2)
                top = max(top, v.mean() + sd)
        ax.set_ylim(0, top * 1.12)
        ax.set_xticks(range(5), list('ABCDE'))
        ax.set_title(label, loc='left', fontsize=10.5, color=INK)
        style(ax)
    handles, labels = axes[0, 0].get_legend_handles_labels()
    fig.legend(handles, labels, frameon=False, loc='lower center', ncol=2, fontsize=9.5, labelcolor=INK2)
    fig.tight_layout(rect=(0, 0.05, 1, 0.91))
    title(fig, 'All metrics, mean ± standard deviation over 10 seeds (lower is better)',
          ' · '.join(f'{c} = {NAMES[c]}' for c in 'ABCDE'))
    save(fig, 'metrics_bars.png')


def curves(runs, config, world, level, key):
    return np.array([runs[config, world, s][level][key] for s in SEEDS])


def band(ax, y, color, label, ls='-'):
    ax.fill_between(T, y.min(axis=0), y.max(axis=0), color=color, alpha=0.12, lw=0)
    ax.plot(T, y.mean(axis=0), color=color, lw=2, ls=ls, label=label)


def fig_time(runs):
    fig, axes = plt.subplots(2, 2, figsize=(12, 7.6), sharex=True, sharey='row')
    for i, group in enumerate(('ADB', 'CE')):
        top = 0
        for j, w in enumerate(WORLDS):
            ax = axes[i, j]
            for c in group:
                y = curves(runs, c, w, 'slam', 'pos_curve')
                band(ax, y, COLOR[c], f'{c} ({NAMES[c]})')
                top = max(top, y.max())
            ax.set_title(f'{"Lidar" if i == 0 else "Camera"} configs, {w} world', loc='left', fontsize=10.5, color=INK)
            style(ax)
            if j == 0:
                ax.set_ylabel('position error (cm)', color=INK2)
            if i == 1:
                ax.set_xlabel('time since start (s, simulation)', color=INK2)
        axes[i, 0].set_ylim(0, top * 1.04)
    handles = [h for ax in axes[:, 0] for h in ax.get_legend_handles_labels()[0]]
    fig.legend(handles, [h.get_label() for h in handles], frameon=False, loc='lower center', ncol=5, fontsize=9.5, labelcolor=INK2)
    fig.tight_layout(rect=(0, 0.04, 1, 0.91))
    title(fig, 'SLAM position error during the run', 'Line = mean of 10 seeds, band = lowest to highest seed. The two rows have '
          'different scales.')
    save(fig, 'error_over_time.png')


def fig_paths(runs):
    fig, axes = plt.subplots(2, 5, figsize=(15, 6.5), sharex=True, sharey=True)
    for i, w in enumerate(WORLDS):
        for j, c in enumerate('ABCDE'):
            ax = axes[i, j]
            for s in SEEDS:
                ax.plot(*runs[c, w, s]['slam']['xy'], color=SLAM, lw=0.9, alpha=0.6, label='SLAM path, one per seed' if s == 1 else None)
            ax.plot(*runs[c, w, 1]['slam']['gt_xy'], color=TRUTH, lw=1.6, label='true path')
            ax.set_aspect('equal')
            ax.set_title(f'{c} ({NAMES[c]}), {w}', loc='left', fontsize=9.5, color=INK)
            style(ax, 'both')
            if j == 0:
                ax.set_ylabel('y (m)', color=INK2)
            if i == 1:
                ax.set_xlabel('x (m)', color=INK2)
    handles, labels = axes[0, 0].get_legend_handles_labels()
    fig.legend(handles, labels, frameon=False, loc='lower center', ncol=2, fontsize=9.5, labelcolor=INK2)
    fig.tight_layout(rect=(0, 0.05, 1, 0.90))
    title(fig, 'SLAM paths of all 100 runs over the true path', 'Every path starts at (0, 0), where the SLAM map starts')
    save(fig, 'paths.png')


def typical_seed(table, configs, world, keys):
    """The seed closest to the median of every (config, metric), so the example isn't hand-picked."""
    score = np.zeros(10)
    for c in configs:
        for k in keys:
            v = values(table, c, world, k)
            score += np.abs(v - np.median(v)) / v.std(ddof=1)
    return int(np.argmin(score)) + 1


def fig_a_vs_d(table, runs, world='dynamic'):
    seed = typical_seed(table, 'AD', world, ('slam_ate_rmse_cm', 'odom_ate_rmse_cm'))
    fig, axes = plt.subplots(1, 2, figsize=(13, 6.6), sharex=True, sharey=True)
    for ax, c, what in ((axes[0], 'A', 'raw wheel odometry'), (axes[1], 'D', 'our EKF (wheels + IMU)')):
        r = runs[c, world, seed]
        img, extent = read_map(run_dir(c, world, seed))
        shade = np.where(img < 100, 0.55, np.where(img > 250, 1.0, 0.93))
        ax.imshow(shade, cmap='gray', vmin=0, vmax=1, extent=extent, origin='upper', zorder=0)
        ax.plot(*r['slam']['gt_xy'], color=TRUTH, lw=2.8, label='true path', zorder=2)
        ax.plot(*r['odom']['xy'], color=ODOM, lw=1.8, ls=(0, (4, 3)), label='odometry given to SLAM', zorder=3)
        ax.plot(*r['slam']['xy'], color=SLAM, lw=2, label='SLAM path', zorder=4)
        t = table[c, world, seed]
        ax.set_title(f'Config {c}: SLAM gets {what}\nodometry alone {float(t["odom_ate_rmse_cm"]):.1f} cm ATE, '
                     f'SLAM {float(t["slam_ate_rmse_cm"]):.1f} cm ATE, heading error {t["slam_heading_rmse_deg"]:.2f}°',
                     loc='left', fontsize=10.5, color=INK)
        ax.set_aspect('equal')
        ax.set_xlabel('x (m)', color=INK2)
        style(ax, 'both')
    xs = np.concatenate([runs[c, world, seed][k]['xy'][0] for c in 'AD' for k in ('slam', 'odom')])
    ys = np.concatenate([runs[c, world, seed][k]['xy'][1] for c in 'AD' for k in ('slam', 'odom')])
    axes[0].set_xlim(min(extent[0], xs.min()) - 0.3, max(extent[1], xs.max()) + 0.3)
    axes[0].set_ylim(min(extent[2], ys.min()) - 0.3, max(extent[3], ys.max()) + 0.3)
    axes[0].set_ylabel('y (m)', color=INK2)
    handles, labels = axes[0].get_legend_handles_labels()
    fig.legend(handles, labels, frameon=False, loc='lower center', ncol=3, fontsize=9.5, labelcolor=INK2)
    fig.tight_layout(rect=(0, 0.05, 1, 0.91))
    title(fig, f'The EKF gives SLAM a much better odometry, but the SLAM position is not better (seed {seed}, {world} world)',
          f'Seed {seed} is the most typical one: closest to the median of A and D. Grey = SLAM map')
    save(fig, 'a_vs_d.png')
    return seed


def fig_imu(runs, world='static'):
    fig, axes = plt.subplots(2, 2, figsize=(12, 7.2), sharex=True)
    for j, (level, where) in enumerate((('odom', 'odometry alone'), ('slam', 'after SLAM'))):
        for i, (key, what, unit) in enumerate((('head_curve', 'Heading error', '°'), ('pos_curve', 'Position error', 'cm'))):
            ax = axes[i, j]
            for c, label in (('A', 'A: wheels'), ('D', 'D: EKF (wheels + IMU)')):
                band(ax, curves(runs, c, world, level, key), COLOR[c], label)
            for lo, hi in ((59, 62), (99, 102), (157, 161)):
                ax.axvspan(lo, hi, color=INK2, alpha=0.10, lw=0, label='robot turns on the spot' if lo == 59 else None)
            ax.set_ylim(bottom=0)
            ax.set_title(f'{what}, {where}', loc='left', fontsize=10.5, color=INK)
            ax.set_ylabel(f'{what.lower()} ({unit})', color=INK2)
            style(ax)
            if i == 1:
                ax.set_xlabel('time since start (s, simulation)', color=INK2)
    handles, labels = axes[0, 0].get_legend_handles_labels()
    fig.legend(handles, labels, frameon=False, loc='lower center', ncol=3, fontsize=9.5, labelcolor=INK2)
    fig.tight_layout(rect=(0, 0.05, 1, 0.91))
    title(fig, 'What the IMU contributes: a better heading, but not a better SLAM position',
          f'{world.capitalize()} world; line = mean of 10 seeds, band = lowest to highest seed. Left and right have different scales.')
    save(fig, 'imu_effect.png')


def fig_first_leg(runs):
    fig, axes = plt.subplots(1, 2, figsize=(12, 4.9), sharex=True, sharey=True)
    for ax, w in zip(axes, WORLDS):
        x = runs['A', w, 1]['slam']['true_x'][LEG1]
        ax.axvspan(4.0, 5.0, color=INK2, alpha=0.10, lw=0, label='almost no beam shows progress along x (static: 0-3 of 360)')
        for c in 'ADB':
            y = curves(runs, c, w, 'slam', 'dx_curve')[:, LEG1]
            ax.fill_between(x, y.min(axis=0), y.max(axis=0), color=COLOR[c], alpha=0.12, lw=0)
            ax.plot(x, y.mean(axis=0), color=COLOR[c], lw=2, label=f'{c} ({NAMES[c]})')
        ax.set_title(f'{w.capitalize()} world', loc='left', fontsize=10.5, color=INK)
        ax.set_xlabel('true position along the first leg, x (m)', color=INK2)
        style(ax)
    axes[0].set_ylabel('SLAM error along x (cm)', color=INK2)
    handles, labels = axes[0].get_legend_handles_labels()
    fig.legend(handles, labels, frameon=False, loc='lower center', ncol=4, fontsize=9.5, labelcolor=INK2)
    fig.tight_layout(rect=(0, 0.07, 1, 0.87))
    title(fig, 'Lidar-only SLAM (B) loses most of its distance in one spot on the first leg',
          'Below zero = SLAM thinks the robot drove less far than it did. Line = mean of 10 seeds, band = lowest to highest seed')
    save(fig, 'first_leg.png')


def main():
    warnings.filterwarnings('ignore', category=RuntimeWarning)
    OUT.mkdir(exist_ok=True)
    plt.rcParams.update({'font.size': 10, 'axes.edgecolor': GRID, 'xtick.color': INK2, 'ytick.color': INK2})
    table, runs = load_all()
    tests = all_tests(table)
    write_tables(table, runs, tests)
    fig_ate(table)
    fig_bars(table)
    fig_time(runs)
    fig_paths(runs)
    seed = fig_a_vs_d(table, runs)
    fig_imu(runs)
    fig_first_leg(runs)
    ghost = typical_seed(table, 'A', 'dynamic', ('ghost_cells', 'map_err_mean_cm'))
    map_plot(map_evaluate(run_dir('A', 'dynamic', ghost)), OUT / 'ghost_map.png', f'Config A, dynamic world, seed {ghost}')
    print((OUT / 'tables.md').read_text(encoding='utf-8'))
    print(f'A vs. D figure: seed {seed}; ghost map: seed {ghost}\n-> {OUT.relative_to(REPO)}/')


if __name__ == '__main__':
    main()
