#!/usr/bin/env python3
"""Statistics and figures of the Level 3 runs (Stage 6; questions X1, X2, X4 in Project Log/Questions.md).

  ~/.venvs/slam-eval/bin/python Code/evaluation/analyze_level3.py

Reads  results/level3/ (Code/pipeline/run_level3.sh) and, to compare with, results/seeds1-10/ and results/seed0/. Changes no run.
Writes results/level3/analysis/
         tables.md            mean +- std and every comparison with its test, one part per task
         tests.csv            the same comparisons, one row each
         fusion.png           6.1: A, D and F (wheels / + IMU / + IMU + camera), every seed as a dot
         noise_sweep.png      6.4: error vs. noise level, A vs. D, before and after SLAM
         worlds.png           6.2: A and D in the random world and the corridor, next to the official worlds
         corridor_error.png   6.2: where along the corridor the position error grows
         random_map.png       6.2: a SLAM map of the random world with its ghost cells
A part whose runs aren't complete (10 seeds) is skipped with a message.

Same statistics as analyze_seeds.py: paired by seed, Wilcoxon signed-rank (exact, two-sided, n = 10), Holm correction within
one metric and one task. The seeds draw the same wheel, IMU and lidar noise in every world and at every noise level (scaled),
so runs with the same seed are comparable across them too.
"""
import csv
import json
import sys
from functools import lru_cache
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from evo.core import sync
from evo.tools import file_interface
from matplotlib.ticker import FixedFormatter, FixedLocator, NullLocator

from analyze_seeds import COLOR, SEEDS, compare, fmt_p, holm, style, title, yaw
from map_metrics import evaluate as map_evaluate, plot as map_plot
from plot_run import INK, INK2, SURFACE

RESULTS = Path(__file__).resolve().parents[2] / 'results'
LEVEL3 = RESULTS / 'level3'
OUT = LEVEL3 / 'analysis'
OFFICIAL = RESULTS / 'seeds1-10'
COLORS = {**COLOR, 'F': '#7c5cd6'}
NAMES = {'A': 'wheels', 'D': 'wheels + IMU', 'F': 'wheels + IMU + camera'}
MARKER = {'A': 'o', 'D': 'D', 'F': 's'}
LEVELS = ('0.5', '1', '2', '4')
METRICS = {   # key: (label, unit, digits)
    'ate': ('SLAM ATE', 'cm', 2),
    'rpe': ('RPE, translation', 'cm/m', 2),
    'heading': ('SLAM heading error', '°', 2),
    'map': ('Map error', 'cm', 2),
    'odom_ate': ('Odometry ATE (before SLAM)', 'cm', 1),
    'odom_heading': ('Odometry heading error', '°', 2),
}


# ---------------------------------------------------------------- data
def folder(config, world, seed, level='1'):
    """The run folder of one run: official, sweep, Config F or a Level 3 world."""
    if seed == 0:
        base = RESULTS / 'seed0'
    elif world in ('random', 'corridor'):
        base = LEVEL3 / 'worlds'
    elif level != '1':
        base = LEVEL3 / 'noise_sweep' / f'x{level}'
    else:
        base = LEVEL3 / 'config_f' if config == 'F' else OFFICIAL
    return base / config / world / f's{seed}'


@lru_cache(maxsize=None)
def track(run, name):
    """Time, position error (cm), heading error (deg) and true position of one path, aligned at the start pose."""
    gt = file_interface.read_tum_trajectory_file(str(run / 'traj_gt.tum'))
    est = file_interface.read_tum_trajectory_file(str(run / name))
    gt, est = sync.associate_trajectories(gt, est, max_diff=0.02)
    est.align_origin(gt)
    err = np.linalg.norm(est.positions_xyz[:, :2] - gt.positions_xyz[:, :2], axis=1) * 100
    head = yaw(est.orientations_quat_wxyz) - yaw(gt.orientations_quat_wxyz)
    head = np.degrees((head + np.pi) % (2 * np.pi) - np.pi)
    return gt.timestamps, err, head, gt.positions_xyz[:, :2], est.positions_xyz[:, :2]


@lru_cache(maxsize=None)
def scores(config, world, seed, level='1'):
    run = folder(config, world, seed, level)
    m = json.loads((run / 'metrics.json').read_text())
    rms = lambda v: float(np.sqrt(np.mean(v ** 2)))
    return {'ate': m['slam']['ate_rmse_m'] * 100, 'rpe': m['slam']['rpe_trans_rmse_m_per_m'] * 100,
            'odom_ate': m['odometry']['ate_rmse_m'] * 100, 'map': m['map']['map_err_mean_cm'],
            'ghost': m['map']['ghost_cells'], 'failed': m['failure']['failed'], 'max': m['slam']['ate_max_m'] * 100,
            'heading': rms(track(run, 'traj_est.tum')[2]), 'odom_heading': rms(track(run, 'traj_odom.tum')[2])}


def vals(key, config, world, level='1'):
    return np.array([float(scores(config, world, s, level)[key]) for s in SEEDS])


def complete(runs):
    missing = [folder(*r) for r in runs if not (folder(*r) / 'metrics.json').exists()]
    if missing:
        print(f'  not complete: {len(missing)} of {len(runs)} runs missing, e.g. {missing[0].relative_to(RESULTS)} -> skipped')
    return not missing


# ---------------------------------------------------------------- tables
TESTS = []


def ms(key, *cond):
    v = vals(key, *cond)
    d = METRICS[key][2] if key in METRICS else 0
    return f'{v.mean():.{d}f} ± {v.std(ddof=1):.{d}f}'


def condition_table(rows):
    """rows: (label, config, world, level)."""
    out = ['| Runs | SLAM ATE (cm) | RPE (cm/m) | Heading error (°) | Map error (cm) | Ghost cells | Odometry ATE (cm) | '
           'Odometry heading error (°) | Failure flag |', '|' + '---|' * 9]
    for label, *cond in rows:
        failed = sum(scores(cond[0], cond[1], s, cond[2])['failed'] for s in SEEDS)
        out.append(f'| {label} | **{ms("ate", *cond)}** | ' + ' | '.join(ms(k, *cond) for k in ('rpe', 'heading', 'map', 'ghost',
                   'odom_ate', 'odom_heading')) + f' | {failed} of 10 |')
    return out + ['']


def test_tables(task, pairs, metrics=METRICS, note=''):
    """pairs: (label, (config, world, level), (config, world, level)); one Holm family per metric."""
    out = []
    for key in metrics:
        label, unit, digits = METRICS[key]
        rows = [{'task': task, 'metric': label, 'comparison': name, **compare(vals(key, *a), vals(key, *b))}
                for name, a, b in pairs]
        for row, p in zip(rows, holm([r['p'] for r in rows])):
            row['p_holm'] = p
        TESTS.extend(rows)
        out += [f'**{label} ({unit})**', '', '| Comparison | Mean, first | Mean, second | Difference [95 % interval] | '
                'Second lower in | p | p (Holm) | Significant |', '|' + '---|' * 8]
        for t in rows:
            out.append(f'| {t["comparison"]} | {t["mean_a"]:.{digits}f} | {t["mean_b"]:.{digits}f} | {t["diff"]:+.{digits}f} '
                       f'[{t["lo"]:+.{digits}f}, {t["hi"]:+.{digits}f}] | {t["b_lower"]} of 10 | {fmt_p(t["p"])} | '
                       f'{fmt_p(t["p_holm"])} | {"**yes**" if t["p_holm"] < 0.05 else "no"} |')
        out.append('')
    return out


# ---------------------------------------------------------------- figures
def save(fig, name):
    fig.patch.set_facecolor(SURFACE)
    fig.savefig(OUT / name, dpi=160, facecolor=SURFACE)
    plt.close(fig)


def log_axis(ax, ticks, lo, hi):
    ax.set_yscale('log')
    ax.yaxis.set_major_locator(FixedLocator(ticks))
    ax.yaxis.set_major_formatter(FixedFormatter([f'{t:g}' for t in ticks]))
    ax.yaxis.set_minor_locator(NullLocator())
    ax.set_ylim(lo, hi)


def dots(ax, x, v, config, label=None):
    """One group: every seed as a dot, mean as a bar, +- standard deviation as a line, the mean as a number."""
    ax.scatter(x + np.linspace(-0.07, 0.07, len(v)), v, s=30, marker=MARKER[config], color=COLORS[config], alpha=0.55, lw=0,
               zorder=2, label=label)
    sd = v.std(ddof=1)
    ax.plot([x, x], [max(v.mean() - sd, v.min() * 0.8), v.mean() + sd], color=INK, lw=1.3, zorder=3)
    ax.plot([x - 0.1, x + 0.1], [v.mean()] * 2, color=INK, lw=2.2, zorder=3)
    ax.annotate(f'{v.mean():.1f}', (x, max(v.max(), v.mean() + sd)), xytext=(0, 6), textcoords='offset points', ha='center',
                fontsize=9, color=INK)


def grouped(name, configs, groups, panels, head, sub):
    """panels: (metric, axis label, log ticks, ylim); groups: (tick label, world)."""
    fig, axes = plt.subplots(1, len(panels), figsize=(6.2 * len(panels), 5.2))
    step = 0.8 / len(configs)
    for ax, (key, label, ticks, (lo, hi)) in zip(np.atleast_1d(axes), panels):
        for i, (_, world) in enumerate(groups):
            for j, c in enumerate(configs):
                dots(ax, i + (j - (len(configs) - 1) / 2) * step, vals(key, c, world), c,
                     f'{c}: lidar + {NAMES[c]}' if i == 0 else None)
        log_axis(ax, ticks, lo, hi)
        ax.set_xticks(range(len(groups)), [g[0] for g in groups])
        ax.set_xlim(-0.55, len(groups) - 0.45)
        ax.set_title(label, loc='left', fontsize=10.5, color=INK)
        style(ax)
    handles, labels = np.atleast_1d(axes)[0].get_legend_handles_labels()
    fig.legend(handles, labels, frameon=False, loc='lower center', ncol=len(configs), fontsize=9.5, labelcolor=INK2)
    fig.tight_layout(rect=(0, 0.06, 1, 0.89))
    title(fig, head, sub)
    save(fig, name)


# ---------------------------------------------------------------- the three parts
def part_fusion():
    print('6.1 Config F')
    if not complete([('F', w, s) for w in ('static', 'dynamic') for s in SEEDS]):
        return []
    rows = [(f'{c}, {w}', c, w, '1') for w in ('static', 'dynamic') for c in 'ADF']
    pairs = [(f'D vs. F, {w}', ('D', w), ('F', w)) for w in ('static', 'dynamic')]
    grouped('fusion.png', 'ADF', [('static world', 'static'), ('dynamic world', 'dynamic')],
            [('odom_ate', 'Odometry alone: ATE (cm, log scale)', (2, 5, 10, 20, 50, 100), (2, 160)),
             ('ate', 'After SLAM: ATE (cm, log scale)', (2, 5, 10, 20), (1.5, 32))],
            'Config F: the camera as a third input of the EKF', '10 noise seeds per condition; number = mean, line = ± standard deviation')
    return ['## 6.1 Full fusion: Config F (wheels + IMU + camera) vs. D (wheels + IMU)', ''] + condition_table(rows) \
        + test_tables('6.1', pairs)


def part_sweep():
    print('6.4 noise sweep')
    conds = [(c, w, s, k) for k in LEVELS for c in 'AD' for w in ('static', 'dynamic') for s in SEEDS]
    if not complete(conds):
        return []
    rows = [(f'{c}, {w}, noise ×{k}', c, w, k) for w in ('static', 'dynamic') for k in LEVELS for c in 'AD']
    pairs = [(f'A vs. D, {w}, noise ×{k}', ('A', w, k), ('D', w, k)) for w in ('static', 'dynamic') for k in LEVELS]
    fig, axes = plt.subplots(1, 4, figsize=(15, 4.9))
    x = np.array([float(k) for k in LEVELS])
    for ax, (key, w) in zip(axes, [('odom_ate', 'static'), ('odom_ate', 'dynamic'), ('ate', 'static'), ('ate', 'dynamic')]):
        for c, off in (('A', 0.96), ('D', 1.04)):
            v = np.array([vals(key, c, w, k) for k in LEVELS])
            for xi, row in zip(x, v):
                ax.scatter(np.full(10, xi * off), row, s=16, marker=MARKER[c], color=COLORS[c], alpha=0.4, lw=0)
            ax.plot(x * off, v.mean(axis=1), color=COLORS[c], lw=2, marker=MARKER[c], ms=6,
                    label=f'{c}: lidar + {NAMES[c]} (mean; dots = seeds)')
            clean = scores(c, w, 0)[key]
            ax.scatter([0.25 * off], [clean], s=42, marker=MARKER[c], facecolor=SURFACE, edgecolor=COLORS[c], lw=1.6,
                       label='no added noise (1 run)' if c == 'A' else None)
        ax.set_xscale('log', base=2)
        ax.xaxis.set_major_locator(FixedLocator([0.25, *x]))
        ax.xaxis.set_major_formatter(FixedFormatter(['0', '×½', '×1', '×2', '×4']))
        ax.xaxis.set_minor_locator(NullLocator())
        log_axis(ax, (1, 2, 5, 10, 20, 50, 100, 200, 500) if key == 'odom_ate' else (2, 5, 10, 20, 50),
                 *((1, 700) if key == 'odom_ate' else (1.5, 60)))
        ax.set_title(f'{"Odometry alone" if key == "odom_ate" else "After SLAM"}, {w} world', loc='left', fontsize=10.5, color=INK)
        ax.set_xlabel('noise level (×1 = the official runs)', color=INK2)
        style(ax)
    axes[0].set_ylabel('ATE, RMSE (cm, log scale)', color=INK2)
    handles, labels = axes[0].get_legend_handles_labels()
    fig.legend(handles, labels, frameon=False, loc='lower center', ncol=3, fontsize=9.5, labelcolor=INK2)
    fig.tight_layout(rect=(0, 0.07, 1, 0.88))
    title(fig, 'Position error vs. sensor noise: without (A) and with (D) the EKF', '10 noise seeds per level')
    save(fig, 'noise_sweep.png')
    return ['## 6.4 Noise sweep: A (wheels) vs. D (wheels + IMU)', ''] + condition_table(rows) \
        + test_tables('6.4', pairs, ('ate', 'rpe', 'heading', 'odom_ate', 'odom_heading'))


def part_worlds():
    print('6.2 random world + corridor')
    if not complete([(c, w, s) for w in ('random', 'corridor') for c in 'AD' for s in SEEDS]):
        return []
    rows = [(f'{c}, {w}', c, w, '1') for w in ('static', 'dynamic', 'random', 'corridor') for c in 'AD']
    pairs = [(f'A vs. D, {w}', ('A', w), ('D', w)) for w in ('random', 'corridor')]
    pairs += [(f'{c}: {w} vs. random', (c, w), (c, 'random')) for c in 'AD' for w in ('static', 'dynamic')]
    grouped('worlds.png', 'AD', [('static', 'static'), ('dynamic\n(circles)', 'dynamic'), ('random\nmotion', 'random'),
                                 ('corridor\n(35 m route)', 'corridor')],
            [('odom_ate', 'Odometry alone: ATE (cm, log scale)', (2, 5, 10, 20, 50, 100, 200), (2, 300)),
             ('ate', 'After SLAM: ATE (cm, log scale)', (2, 5, 10, 20, 50, 100), (1.5, 160))],
            'Config A and D in the two harder worlds', '10 noise seeds per condition; number = mean, line = ± standard deviation')

    # along-corridor and sideways error against time
    fig, axes = plt.subplots(1, 2, figsize=(12, 4.6), sharey=False)
    grid = np.arange(2.0, 286.0, 1.0)
    lines = ['Corridor: error along the corridor (estimated minus true x, cm; mean ± standard deviation over 10 seeds)', '',
             '| Config | | far end (x = 18.8 m) | back at the start |', '|---|---|---|---|']
    for c in 'AD':
        for level, name, ls in (('SLAM', 'traj_est.tum', '-'), ('odometry', 'traj_odom.tum', ':')):
            dx, dy = [], []
            for s in SEEDS:
                t, _, _, g, e = track(folder(c, 'corridor', s), name)
                dx.append(np.interp(grid, t, (e - g)[:, 0] * 100))
                dy.append(np.interp(grid, t, (e - g)[:, 1] * 100))
            dx, dy = np.array(dx), np.array(dy)
            for ax, v in ((axes[0], dx), (axes[1], dy)):
                ax.plot(grid, np.sqrt((v ** 2).mean(axis=0)), color=COLORS[c], ls=ls, lw=2, label=f'{c}, {level}')
            far, back = (dx[:, int(np.argmin(np.abs(grid - k)))] for k in (140.0, 283.0))
            lines.append(f'| {c} | {level} | {far.mean():+.1f} ± {far.std(ddof=1):.1f} | {back.mean():+.1f} ± {back.std(ddof=1):.1f} |')
    for ax, label in zip(axes, ('Error along the corridor (cm)', 'Error across the corridor (cm)')):
        ax.axvspan(140.8, 147.5, color=INK2, alpha=0.12, lw=0)
        ax.set_title(label + ': RMS over 10 seeds', loc='left', fontsize=10.5, color=INK)
        ax.set_xlabel('time (s); grey = turning round at the far end', color=INK2)
        log_axis(ax, (0.2, 0.5, 1, 2, 5, 10, 20, 50, 100, 200), 0.2, 300)
        style(ax)
    handles, labels = axes[0].get_legend_handles_labels()
    fig.legend(handles, labels, frameon=False, loc='lower center', ncol=4, fontsize=9.5, labelcolor=INK2)
    fig.tight_layout(rect=(0, 0.08, 1, 0.88))
    title(fig, 'Corridor: where the position error comes from', 'solid = after SLAM, dotted = odometry alone')
    save(fig, 'corridor_error.png')

    ghost = min(SEEDS, key=lambda s: abs(scores('A', 'random', s)['ghost'] - np.median(vals('ghost', 'A', 'random'))))
    map_plot(map_evaluate(folder('A', 'random', ghost)), OUT / 'random_map.png', f'Config A, random world, seed {ghost}')
    return ['## 6.2 Random obstacles and long corridor: Configs A and D', ''] + condition_table(rows) + lines + [''] \
        + test_tables('6.2', pairs)


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    body = part_fusion() + part_sweep() + part_worlds()
    if not body:
        sys.exit('nothing to write yet')
    head = ['<!-- Written by Code/evaluation/analyze_level3.py; don\'t edit by hand. -->', '',
            '# Level 3: tables', '', 'Mean ± standard deviation over the 10 noise seeds. Tests: Wilcoxon signed-rank, exact, '
            'two-sided, paired by seed; Holm correction within each metric and task; significant = p (Holm) < 0.05. '
            'Findings in words: [`../summary.md`](../summary.md).', '']
    (OUT / 'tables.md').write_text('\n'.join(head + body).rstrip() + '\n', encoding='utf-8')
    with open(OUT / 'tests.csv', 'w', newline='', encoding='utf-8') as f:
        w = csv.writer(f, lineterminator='\n')
        w.writerow(['task', 'metric', 'comparison', 'mean_first', 'mean_second', 'diff', 'diff_lo95', 'diff_hi95',
                    'second_lower_in', 'p', 'p_holm'])
        for t in TESTS:
            w.writerow([t['task'], t['metric'], t['comparison']] + [f'{t[k]:.4f}' for k in ('mean_a', 'mean_b', 'diff', 'lo', 'hi')]
                       + [t['b_lower'], f'{t["p"]:.5f}', f'{t["p_holm"]:.5f}'])
    print(f'-> {OUT}')


if __name__ == '__main__':
    main()
