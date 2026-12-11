#!/usr/bin/env python3
"""Seed summary: table of Conditions 1-10 + ATE bar chart, from a set's results.csv (Issue #19; Stage 5 later reuses it).

  ~/.venvs/slam-eval/bin/python Code/evaluation/summarize.py --seed 0
  ~/.venvs/slam-eval/bin/python Code/evaluation/summarize.py --seed 0 --plot-runs     # also plot.png + map_check.png
                                                                                     # in every run folder

Set:   results/seed0/ for seed 0, results/seeds1-10/ for seeds 1-10 (--results to choose another folder)
Reads  <set>/results.csv            (written by collect_results.py: one row per run, distances in cm)
Writes <set>/summary_s<seed>_table.md   two markdown tables (trajectory; map + failure), one row per condition
       <set>/summary_s<seed>_ate.png    SLAM ATE RMSE per config, static vs. dynamic (log scale)
Every number is copied from results.csv; coverage = coverage_pct (scored path / true path, metrics.py), or for older
rows path_length_m / --route-m (the full scripted route, 22.46 m).
Needs matplotlib only (--plot-runs also needs evo, i.e. the slam-eval venv).
"""
import argparse
import csv
import subprocess
import sys
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.ticker import FixedFormatter, FixedLocator, NullFormatter, NullLocator

REPO = Path(__file__).resolve().parents[2]
CONFIG_NAMES = {'A': 'lidar + wheel odom', 'B': 'lidar only', 'C': 'camera only', 'D': 'lidar + EKF',
                'E': 'camera + EKF', 'F': 'all fused'}
INK, GRID = '#0b0b0b', '#e6e5e1'
STATIC_COLOR, DYNAMIC_COLOR = '#257de0', '#f47230'


def num(row, key):
    try:
        return float(row[key])
    except (KeyError, ValueError, TypeError):
        return None


def fmt(value, digits=2):
    return '-' if value is None else f'{value:.{digits}f}'


def load(results, seed):
    rows = []
    with open(results / 'results.csv', newline='') as f:
        for r in csv.DictReader(f):
            if str(r.get('seed', '')).strip() == str(seed):
                rows.append(r)
    rows.sort(key=lambda r: int(r['condition']))
    if not rows:
        sys.exit(f'no rows with seed {seed} in {results / "results.csv"}')
    return rows


def table(rows, route_m):
    head = ['Cond.', 'Config', 'World', 'SLAM ATE RMSE (cm)', 'SLAM ATE max (cm)', 'RPE (cm/m)', 'Poses',
            'Coverage (%)', 'Odometry ATE (cm)']
    lines = ['| ' + ' | '.join(head) + ' |', '|' + '|'.join(['---'] * len(head)) + '|']
    for r in rows:
        coverage = num(r, 'coverage_pct')
        length = num(r, 'path_length_m')
        if coverage is None and length is not None:
            coverage = 100.0 * length / route_m
        lines.append('| ' + ' | '.join([
            r['condition'], f"{r['config']} ({CONFIG_NAMES.get(r['config'], '')})", r['world'],
            fmt(num(r, 'slam_ate_rmse_cm')), fmt(num(r, 'slam_ate_max_cm')), fmt(num(r, 'slam_rpe_rmse_cm_per_m')),
            r['slam_poses'], fmt(coverage, 1), fmt(num(r, 'odom_ate_rmse_cm'))]) + ' |')
    return '\n'.join(lines) + '\n'


def map_table(rows):
    head = ['Cond.', 'Config', 'World', 'Map error (cm)', 'Cells on a true surface (%)', 'Surfaces mapped (%)',
            'Ghost cells', 'Failed']
    lines = ['| ' + ' | '.join(head) + ' |', '|' + '|'.join(['---'] * len(head)) + '|']
    for r in rows:
        lines.append('| ' + ' | '.join([
            r['condition'], f"{r['config']} ({CONFIG_NAMES.get(r['config'], '')})", r['world'],
            fmt(num(r, 'map_err_mean_cm')), fmt(num(r, 'map_precision_pct'), 1), fmt(num(r, 'map_recall_pct'), 1),
            r.get('ghost_cells') or '-', r.get('failed') or '-']) + ' |')
    return '\n'.join(lines) + '\n'


def chart(rows, seed, path):
    configs = sorted({r['config'] for r in rows})
    fig, ax = plt.subplots(figsize=(8, 4.5))
    width = 0.38
    seen = set()
    for offset, world, color, hatch in ((-width / 2, 'static', STATIC_COLOR, ''), (width / 2, 'dynamic', DYNAMIC_COLOR, '//')):
        for i, c in enumerate(configs):
            match = [r for r in rows if r['config'] == c and r['world'] == world]
            value = num(match[0], 'slam_ate_rmse_cm') if match else None
            if value is None:
                continue
            ax.bar(i + offset, value, width, color=color, hatch=hatch, edgecolor=INK, linewidth=0.6,
                   label=world if world not in seen else None)
            seen.add(world)
            ax.annotate(f'{value:.1f}', (i + offset, value), ha='center', va='bottom', fontsize=8, color=INK,
                        xytext=(0, 2), textcoords='offset points')
    ax.set_yscale('log')
    ticks = [t for t in (1, 2, 5, 10, 20, 50, 100, 200, 500) if t <= max(num(r, 'slam_ate_rmse_cm') or 0 for r in rows) * 3]
    ax.yaxis.set_major_locator(FixedLocator(ticks))
    ax.yaxis.set_major_formatter(FixedFormatter([str(t) for t in ticks]))
    ax.yaxis.set_minor_locator(NullLocator())
    ax.set_xticks(range(len(configs)))
    ax.set_xticklabels([f'{c}\n{CONFIG_NAMES.get(c, "")}' for c in configs], fontsize=9)
    ax.set_ylabel('SLAM ATE RMSE (cm, log scale)')
    ax.set_title(f'Seed {seed}, clean bag, one run per condition: SLAM ATE by configuration', fontsize=10)
    ax.grid(axis='y', color=GRID, linewidth=0.8, which='major')
    ax.set_axisbelow(True)
    for side in ('top', 'right'):
        ax.spines[side].set_visible(False)
    ax.legend(frameon=False)
    fig.tight_layout()
    fig.savefig(path, dpi=200)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--results', type=Path, help='result set folder (default: results/seed0 or results/seeds1-10)')
    ap.add_argument('--route-m', type=float, default=22.46, help='length of the full scripted route (m)')
    ap.add_argument('--plot-runs', action='store_true', help='also run plot_run.py on every run of this seed')
    a = ap.parse_args()
    if a.results is None:
        a.results = REPO / 'results' / ('seed0' if a.seed == 0 else 'seeds1-10')
    rows = load(a.results, a.seed)
    md = table(rows, a.route_m) + '\n' + map_table(rows)
    (a.results / f'summary_s{a.seed}_table.md').write_text(md)
    chart(rows, a.seed, a.results / f'summary_s{a.seed}_ate.png')
    print(md)
    print(f'-> {a.results}/summary_s{a.seed}_table.md, summary_s{a.seed}_ate.png')
    if a.plot_runs:
        for r in rows:
            run = a.results / r['config'] / r['world'] / f's{a.seed}'
            subprocess.run([sys.executable, str(Path(__file__).with_name('plot_run.py')), str(run)], check=False)
            subprocess.run([sys.executable, str(Path(__file__).with_name('map_metrics.py')), str(run),
                            '--plot', str(run / 'map_check.png')], check=False, stdout=subprocess.DEVNULL)


if __name__ == '__main__':
    main()
