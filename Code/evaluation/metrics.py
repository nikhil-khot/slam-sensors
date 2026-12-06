#!/usr/bin/env python3
"""ATE and RPE of one run -> metrics.json (pipeline step 5; Implementation Proposal 4.5).

  ~/.venvs/slam-eval/bin/python Code/evaluation/metrics.py <run folder>

Reads traj_est.tum + traj_gt.tum (+ traj_odom.tum, run_info.yaml if present) from the run folder.
- ATE: evo APE, translation part, estimate vs. ground truth associated by timestamp (within 0.02 s), aligned at the
  start pose (align_origin, like evo_ape --align_origin). Reported as RMSE (the headline number), mean, median, max.
- RPE: translation drift per 1 m travelled (evo_rpe --delta 1 --delta_unit m).
- The same ATE for the odometry SLAM was given (traj_odom.tum), to show how much SLAM improves on it.
- Poses with an all-zero orientation are skipped and counted (`lost_poses_skipped`): RTAB-Map's camera odometry
  (Configs C, E) publishes such an empty pose at (0, 0) when it loses a frame - a "lost" signal, not a position.
"""
import json
import sys
from pathlib import Path

import numpy as np
from evo.core import metrics, sync
from evo.tools import file_interface

MAX_DIFF = 0.02  # s


def ate_rpe(gt_file, est_file, with_rpe=True):
    ref = file_interface.read_tum_trajectory_file(str(gt_file))
    est = file_interface.read_tum_trajectory_file(str(est_file))
    valid = np.linalg.norm(est.orientations_quat_wxyz, axis=1) > 0.5
    lost = int((~valid).sum())
    if lost:
        est.reduce_to_ids(np.flatnonzero(valid))
    ref, est = sync.associate_trajectories(ref, est, max_diff=MAX_DIFF)
    est.align_origin(ref)
    ape = metrics.APE(metrics.PoseRelation.translation_part)
    ape.process_data((ref, est))
    s = ape.get_all_statistics()
    out = {'ate_rmse_m': s['rmse'], 'ate_mean_m': s['mean'], 'ate_median_m': s['median'], 'ate_max_m': s['max'],
           'poses_compared': est.num_poses, 'path_length_m': ref.path_length, 'lost_poses_skipped': lost}
    if with_rpe:
        rpe = metrics.RPE(metrics.PoseRelation.translation_part, delta=1.0, delta_unit=metrics.Unit.meters,
                          all_pairs=False)
        rpe.process_data((ref, est))
        r = rpe.get_all_statistics()
        out.update({'rpe_trans_rmse_m_per_m': r['rmse'], 'rpe_trans_mean_m_per_m': r['mean']})
    return out


def main(run):
    run = Path(run).expanduser()
    result = {'run': '/'.join(run.parts[-3:])}   # <config>/<world>/s<seed>, e.g. A/static/s0
    info = run / 'run_info.yaml'
    if info.exists():
        import yaml
        result['run_info'] = yaml.safe_load(info.read_text())
    result['slam'] = ate_rpe(run / 'traj_gt.tum', run / 'traj_est.tum')
    if (run / 'traj_odom.tum').exists():
        result['odometry'] = ate_rpe(run / 'traj_gt.tum', run / 'traj_odom.tum', with_rpe=False)
    (run / 'metrics.json').write_text(json.dumps(result, indent=2) + '\n')
    s = result['slam']
    line = (f"{run.name}: ATE {s['ate_rmse_m'] * 100:.2f} cm RMSE (max {s['ate_max_m'] * 100:.2f} cm, "
            f"{s['poses_compared']} poses, {s['path_length_m']:.1f} m), RPE {s['rpe_trans_rmse_m_per_m'] * 100:.2f} cm/m")
    if 'odometry' in result:
        line += f"; odometry alone: ATE {result['odometry']['ate_rmse_m'] * 100:.2f} cm"
    print(line)
    print(f"-> {run / 'metrics.json'}")


if __name__ == '__main__':
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    main(sys.argv[1])
