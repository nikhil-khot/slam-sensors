#!/usr/bin/env python3
"""Score raw odometry, our EKF (offline + ROS node) and robot_localization on one bag (Stage 3.2 table).

  ~/.venvs/slam-eval/bin/python Code/slam_ekf/tools/compare.py <bag> <folder>

<folder> holds traj_node.tum / traj_rl.tum from tools/compare.launch.py (each optional). The offline EKF, the
bag's odometry and ground truth are (re)computed here. Prints one Markdown row per estimate (ATE as in
Code/evaluation/metrics.py) and the largest difference between the node and the offline EKF, which should be ~0.
"""
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import run_offline  # noqa: E402  (sets up the import paths for slam_ekf and metrics)
from metrics import ate_rpe  # noqa: E402
from slam_ekf.ekf_core import run  # noqa: E402


def main(bag, folder):
    bag, folder = Path(bag).expanduser(), Path(folder).expanduser()
    params, _ = run_offline.load_params(run_offline.DEFAULT_CONFIG, [])
    msgs, odom, gt = run_offline.read_bag(bag)
    out, _ = run(msgs, params, initial_pose=odom[0][1:])
    for name, rows in (('traj_gt.tum', gt), ('traj_odom.tum', odom), ('traj_ekf.tum', [o[:4] for o in out])):
        with open(folder / name, 'w') as f:
            f.writelines(run_offline.tum_line(*r) for r in rows)

    gt_file = folder / 'traj_gt.tum'
    rows, result = [], {'bag': str(bag)}
    for label, name in (('raw /odom', 'traj_odom.tum'), ('our EKF (offline)', 'traj_ekf.tum'),
                        ('our EKF (ROS node)', 'traj_node.tum'), ('robot_localization', 'traj_rl.tum')):
        if not (folder / name).exists():
            continue
        m = ate_rpe(gt_file, folder / name)
        result[name] = m
        rows.append(f"| {label} | {m['ate_rmse_m'] * 100:.2f} | {m['ate_max_m'] * 100:.2f} | "
                    f"{m['rpe_trans_rmse_m_per_m'] * 100:.2f} | {m['poses_compared']} |")
    print(f'{bag.name}\n\n| Estimate | ATE RMSE (cm) | ATE max (cm) | RPE (cm/m) | poses |\n|---|---|---|---|---|')
    print('\n'.join(rows))
    if (folder / 'traj_node.tum').exists():
        a, b = np.loadtxt(folder / 'traj_ekf.tum'), np.loadtxt(folder / 'traj_node.tum')
        i = np.clip(np.searchsorted(a[:, 0], b[:, 0] - 1e-6), 0, len(a) - 1)
        same = np.abs(a[i, 0] - b[:, 0]) < 1e-6  # compare on the stamps both have
        diff = np.abs(a[i[same], 1:3] - b[same, 1:3]).max() if same.any() else float('nan')
        result['node_vs_offline_max_m'] = float(diff)
        print(f'\nROS node vs. offline EKF: {len(b)} vs. {len(a)} poses ({same.sum()} shared stamps), '
              f'largest position difference {diff:.2e} m')
    (folder / 'compare.json').write_text(json.dumps(result, indent=2) + '\n')


if __name__ == '__main__':
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    main(sys.argv[1], sys.argv[2])
