#!/usr/bin/env python3
"""Summarise every run into one table: results/results.csv (one row per run; Implementation Proposal 4.5).

  python3 Code/evaluation/collect_results.py [results folder]     # default: <repo>/results

Reads every <config>/<world>/s<seed>/metrics.json under the results folder and rewrites results.csv from scratch,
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
           'odom_ate_rmse_cm', 'odom_ate_max_cm', 'commit', 'date', 'machine']


def cm(value):
    return '' if value is None else f'{value * 100:.3f}'


def row(metrics_file):
    m = json.loads(metrics_file.read_text())
    info = m.get('run_info', {})
    seed_dir, world_dir, config_dir = metrics_file.parent, metrics_file.parent.parent, metrics_file.parent.parent.parent
    config, world, seed = config_dir.name, world_dir.name, int(seed_dir.name.lstrip('s'))
    slam, odom = m.get('slam', {}), m.get('odometry', {})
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
    main(sys.argv[1] if len(sys.argv) == 2 else Path(__file__).resolve().parents[2] / 'results')
