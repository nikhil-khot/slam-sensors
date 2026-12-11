#!/usr/bin/env python3
"""Summarise every run of a result set into one table: results.csv (one row per run; Implementation Proposal 4.5).

  python3 Code/evaluation/collect_results.py [set folder]     # default: both sets, results/seed0 + results/seeds1-10

Reads every <config>/<world>/s<seed>/metrics.json under the set folder and rewrites its results.csv from scratch,
so it always matches the run folders (run_condition.sh calls it after each run; if two branches both change the
CSV, just run this again instead of merging it by hand). Distances in cm, drift in cm per metre travelled.
Standard library only.
"""
import csv
import json
import sys
from pathlib import Path

CONFIGS = 'ABCDEF'          # condition = 2 * index + 1 (static) or + 2 (dynamic): A 1/2 ... F 11/12
WORLDS = ('static', 'dynamic')
COLUMNS = ['condition', 'config', 'world', 'seed',
           'slam_ate_rmse_cm', 'slam_ate_mean_cm', 'slam_ate_median_cm', 'slam_ate_max_cm',
           'slam_rpe_rmse_cm_per_m', 'slam_rpe_mean_cm_per_m', 'slam_poses', 'path_length_m',
           'odom_ate_rmse_cm', 'odom_ate_max_cm',
           'map_err_mean_cm', 'map_precision_pct', 'map_recall_pct', 'ghost_cells', 'coverage_pct', 'failed',
           'commit', 'date', 'machine']


def cm(value):
    return '' if value is None else f'{value * 100:.3f}'


def num(value, digits):
    return '' if value is None else f'{value:.{digits}f}'


def row(metrics_file):
    m = json.loads(metrics_file.read_text())
    info = m.get('run_info', {})
    seed_dir, world_dir, config_dir = metrics_file.parent, metrics_file.parent.parent, metrics_file.parent.parent.parent
    config, world, seed = config_dir.name, world_dir.name, int(seed_dir.name.lstrip('s'))
    slam, odom, mp, fail = m.get('slam', {}), m.get('odometry', {}), m.get('map', {}), m.get('failure', {})
    condition = 2 * CONFIGS.index(config) + 1 + WORLDS.index(world) if config in CONFIGS and world in WORLDS else ''
    return {
        'condition': condition, 'config': config, 'world': world, 'seed': seed,
        'slam_ate_rmse_cm': cm(slam.get('ate_rmse_m')), 'slam_ate_mean_cm': cm(slam.get('ate_mean_m')),
        'slam_ate_median_cm': cm(slam.get('ate_median_m')), 'slam_ate_max_cm': cm(slam.get('ate_max_m')),
        'slam_rpe_rmse_cm_per_m': cm(slam.get('rpe_trans_rmse_m_per_m')),
        'slam_rpe_mean_cm_per_m': cm(slam.get('rpe_trans_mean_m_per_m')),
        'slam_poses': slam.get('poses_compared', ''),
        'path_length_m': f"{slam['path_length_m']:.2f}" if 'path_length_m' in slam else '',
        'odom_ate_rmse_cm': cm(odom.get('ate_rmse_m')), 'odom_ate_max_cm': cm(odom.get('ate_max_m')),
        'map_err_mean_cm': num(mp.get('map_err_mean_cm'), 3), 'map_precision_pct': num(mp.get('map_precision_pct'), 1),
        'map_recall_pct': num(mp.get('map_recall_pct'), 1), 'ghost_cells': mp.get('ghost_cells', ''),
        'coverage_pct': num(fail.get('coverage_pct'), 1),
        'failed': '' if 'failed' not in fail else ('yes' if fail['failed'] else 'no'),
        'commit': info.get('commit', ''), 'date': info.get('date', ''), 'machine': info.get('machine', ''),
    }


def main(results):
    results = Path(results).expanduser()
    rows = [row(f) for f in sorted(results.glob('*/*/s*/metrics.json'))]
    rows.sort(key=lambda r: (r['condition'] if r['condition'] != '' else 99, r['seed']))
    out = results / 'results.csv'
    with out.open('w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=COLUMNS, lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)
    print(f'{out}: {len(rows)} run(s)')


if __name__ == '__main__':
    if len(sys.argv) > 2:
        sys.exit(__doc__)
    if len(sys.argv) == 2:
        main(sys.argv[1])
    else:
        for result_set in ('seed0', 'seeds1-10'):          # clean development runs / the 100 official runs
            folder = Path(__file__).resolve().parents[2] / 'results' / result_set
            if folder.is_dir():
                main(folder)
