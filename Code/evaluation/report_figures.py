#!/usr/bin/env python3
"""The report's result figures, sized for one IEEE column (3.4 in wide, 8-pt text). Changes no run.

  ~/.venvs/slam-eval/bin/python Code/evaluation/report_figures.py

Same data as analyze_seeds.py and analyze_level3.py, only drawn smaller and without titles (the report has captions).
Writes Deliverables/Report Figures/
  fig3_baseline_maps.png   Level 1: maps of the baseline (Config A) without noise, static and dynamic world
  fig4_ate.png             Level 2: SLAM ATE of all 100 runs
  fig5_error_time.png      Level 2: position error during the run, mean of 10 seeds
  fig6_noise.png           Level 3: error vs. noise level, A vs. D, static world
  fig7_corridor.png        Level 3: error along the corridor
"""
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.lines import Line2D
from matplotlib.patches import Circle, Rectangle
from matplotlib.ticker import FixedFormatter, FixedLocator, NullLocator

from analyze_level3 import MARKER, folder, track, vals
from analyze_seeds import COLOR, SEEDS, T, WORLDS, load_run
from map_metrics import evaluate
from plot_run import GRID, INK, INK2

OUT = Path(__file__).resolve().parents[2] / 'Deliverables' / 'Report Figures'
WIDTH = 3.4
GHOST = '#7c5cd6'
plt.rcParams.update({'font.family': 'STIXGeneral', 'mathtext.fontset': 'stix', 'font.size': 8, 'axes.linewidth': 0.6,
                     'axes.labelsize': 8, 'axes.titlesize': 8, 'xtick.labelsize': 8, 'ytick.labelsize': 8, 'legend.fontsize': 8,
                     'xtick.major.width': 0.6, 'ytick.major.width': 0.6, 'xtick.major.size': 2.5, 'ytick.major.size': 2.5})


def style(ax):
    ax.grid(axis='y', color=GRID, lw=0.5)
    ax.set_axisbelow(True)
    for side in ('top', 'right'):
        ax.spines[side].set_visible(False)


def log_y(ax, ticks, lo, hi):
    ax.set_yscale('log')
    ax.yaxis.set_major_locator(FixedLocator(ticks))
    ax.yaxis.set_major_formatter(FixedFormatter([f'{t:g}' for t in ticks]))
    ax.yaxis.set_minor_locator(NullLocator())
    ax.set_ylim(lo, hi)


def save(fig, name):
    fig.savefig(OUT / name, dpi=400, facecolor='white')
    plt.close(fig)
    print('->', name)


def maps():
    fig, axes = plt.subplots(1, 2, figsize=(WIDTH, 1.72))
    for ax, w, tag in zip(axes, WORLDS, 'ab'):
        run = folder('A', w, 0)
        wx, wy, _, ghost, _, boxes, circles, _ = evaluate(run)['_plot']
        ax.add_patch(Rectangle((0, 0), 10, 8, fc='none', ec='#b9b7b1', lw=0.5))
        for x0, y0, x1, y1 in boxes:
            if x1 - x0 < 9 and y1 - y0 < 7:
                ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fc='#dddbd5', lw=0))
        for cx, cy, r in circles:
            ax.add_patch(Circle((cx, cy), r, fc='#dddbd5', lw=0))
        ax.scatter(wx[~ghost], wy[~ghost], s=0.9, c=INK, lw=0)
        ax.scatter(wx[ghost], wy[ghost], s=1.6, c=GHOST, lw=0)
        path = track(run, 'traj_est.tum')[4]
        ax.plot(path[:, 0], path[:, 1], color=COLOR['A'], lw=1.0)
        ax.set_xlim(-0.3, 10.3)
        ax.set_ylim(-0.3, 8.3)
        ax.set_aspect('equal')
        ax.axis('off')
        ax.set_title(f'({tag}) {w}', pad=1)
    fig.legend([Line2D([], [], marker='s', ms=2.5, color=INK, lw=0), Line2D([], [], color=COLOR['A'], lw=1.2),
                Line2D([], [], marker='s', ms=2.5, color=GHOST, lw=0)], ['SLAM map', 'SLAM path', 'ghost obstacles'],
               loc='lower center', ncol=3, frameon=False, handletextpad=0.4, columnspacing=1.4, borderaxespad=0.1)
    fig.subplots_adjust(left=0, right=1, top=0.92, bottom=0.12, wspace=0.03)
    save(fig, 'fig3_baseline_maps.png')


def ate():
    fig, ax = plt.subplots(figsize=(WIDTH, 2.35))
    jitter = np.linspace(-0.1, 0.1, 10)
    for i, c in enumerate('ABCDE'):
        for off, w in ((-0.21, 'static'), (0.21, 'dynamic')):
            v = vals('ate', c, w)
            ax.scatter(i + off + jitter, v, s=11, marker='o' if w == 'static' else 'D', lw=0.7, edgecolor=COLOR[c],
                       facecolor=COLOR[c] if w == 'static' else 'white', zorder=2)
            m, sd = v.mean(), v.std(ddof=1)
            ax.plot([i + off] * 2, [m - sd, m + sd], color=INK, lw=0.8, zorder=3)
            ax.plot([i + off - 0.15, i + off + 0.15], [m, m], color=INK, lw=1.5, zorder=3)
            ax.annotate(f'{m:.1f}', (i + off, max(v.max(), m + sd)), xytext=(0, 3), textcoords='offset points', ha='center')
    log_y(ax, (2, 5, 10, 20, 50, 100), 1.9, 125)
    ax.set_xticks(range(5), ['A\nLiDAR +\nwheels', 'B\nLiDAR\nonly', 'C\ncamera\nonly', 'D\nLiDAR +\nEKF', 'E\ncamera +\nEKF'])
    ax.tick_params(axis='x', length=0)
    ax.set_ylabel('SLAM ATE (cm, log scale)')
    style(ax)
    fig.legend([Line2D([], [], marker='o', ms=3.4, color=INK2, lw=0),
                Line2D([], [], marker='D', ms=3.2, markerfacecolor='white', color=INK2, lw=0), Line2D([], [], color=INK, lw=1.5)],
               ['static', 'dynamic', 'mean ± SD'], loc='upper center', ncol=3, frameon=False, handletextpad=0.4, borderaxespad=0.1)
    fig.subplots_adjust(left=0.125, right=0.995, top=0.91, bottom=0.2)
    save(fig, 'fig4_ate.png')


def error_time():
    fig, axes = plt.subplots(2, 1, figsize=(WIDTH, 2.9), sharex=True)
    for ax, w, tag in zip(axes, WORLDS, 'ab'):
        for c, ls in (('A', '-'), ('B', '-'), ('C', '-'), ('D', '--'), ('E', '--')):
            y = np.mean([load_run(c, w, s, 'traj_est.tum')['pos_curve'] for s in SEEDS], axis=0)
            ax.plot(T, y, color=COLOR[c], lw=1.2, ls=ls, label=c)
        log_y(ax, (1, 3, 10, 30, 100), 0.8, 160)
        ax.set_xlim(0, 200)
        ax.text(2, 100, f'({tag}) {w}', va='center')
        style(ax)
    axes[1].set_xlabel('time (s)', labelpad=1)
    fig.supylabel('mean position error (cm, log scale)', fontsize=8, x=0.005)
    fig.legend(*axes[0].get_legend_handles_labels(), loc='upper center', ncol=5, frameon=False, handlelength=1.9,
               columnspacing=1.5, handletextpad=0.4, borderaxespad=0.1)
    fig.subplots_adjust(left=0.135, right=0.965, top=0.925, bottom=0.115, hspace=0.1)
    save(fig, 'fig5_error_time.png')


def noise():
    levels = ('0.5', '1', '2', '4')
    fig, axes = plt.subplots(1, 2, figsize=(WIDTH, 1.85))
    for ax, key, head in zip(axes, ('odom_ate', 'ate'), ('(a) odometry only', '(b) after SLAM')):
        for c, off in (('A', 0.95), ('D', 1.05)):
            v = np.array([vals(key, c, 'static', k) for k in levels])
            x = np.array([float(k) for k in levels]) * off
            for xi, row in zip(x, v):
                ax.scatter(np.full(10, xi), row, s=6, marker=MARKER[c], color=COLOR[c], alpha=0.35, lw=0)
            ax.plot(x, v.mean(axis=1), color=COLOR[c], lw=1.2, ls='-' if c == 'A' else '--', marker=MARKER[c], ms=3.4, label=c)
        ax.set_xscale('log', base=2)
        ax.xaxis.set_major_locator(FixedLocator([0.5, 1, 2, 4]))
        ax.xaxis.set_major_formatter(FixedFormatter(['×0.5', '×1', '×2', '×4']))
        ax.xaxis.set_minor_locator(NullLocator())
        log_y(ax, *(((2, 5, 10, 20, 50, 100, 200, 500), 2, 650) if key == 'odom_ate' else ((2, 5, 10, 20), 2, 26)))
        ax.set_title(head, pad=3)
        style(ax)
    axes[0].set_ylabel('ATE (cm, log scale)', labelpad=1)
    fig.supxlabel('noise level', fontsize=8, y=0.005)
    fig.legend(axes[0].get_legend_handles_labels()[0], ['A: LiDAR + wheels', 'D: LiDAR + EKF'], loc='upper center', ncol=2,
               frameon=False, borderaxespad=0.1, handletextpad=0.4)
    fig.subplots_adjust(left=0.135, right=0.99, top=0.81, bottom=0.175, wspace=0.2)
    save(fig, 'fig6_noise.png')


def corridor():
    fig, ax = plt.subplots(figsize=(WIDTH, 1.85))
    grid = np.arange(2.0, 286.0, 1.0)
    for c in 'AD':
        for name, ls, lw, label in (('traj_est.tum', '-', 1.3, 'SLAM'), ('traj_odom.tum', ':', 1.5, 'odometry')):
            dx = []
            for s in SEEDS:
                t, _, _, g, e = track(folder(c, 'corridor', s), name)
                dx.append(np.interp(grid, t, (e - g)[:, 0] * 100))
            ax.plot(grid, np.sqrt(np.mean(np.square(dx), axis=0)), color=COLOR[c], ls=ls, lw=lw, label=f'{c}, {label}')
    ax.axvspan(140.8, 147.5, color=INK2, alpha=0.15, lw=0)
    ax.text(144, 1.15, 'turn at\nfar end', ha='center', va='bottom', linespacing=0.95)
    log_y(ax, (1, 3, 10, 30, 100), 1, 220)
    ax.set_xlim(0, 288)
    ax.set_xlabel('time (s)', labelpad=1)
    ax.set_ylabel('error along corridor\n(cm, log scale)', labelpad=1)
    style(ax)
    fig.legend(*ax.get_legend_handles_labels(), loc='upper center', ncol=4, frameon=False, handlelength=1.6, columnspacing=1.0,
               handletextpad=0.4, borderaxespad=0.1)
    fig.subplots_adjust(left=0.165, right=0.99, top=0.89, bottom=0.175)
    save(fig, 'fig7_corridor.png')


if __name__ == '__main__':
    OUT.mkdir(parents=True, exist_ok=True)
    maps(), ate(), error_time(), noise(), corridor()
