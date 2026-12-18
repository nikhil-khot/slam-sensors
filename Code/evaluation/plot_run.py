#!/usr/bin/env python3
"""Picture of one run: SLAM map + true / SLAM / odometry paths, and position error over time -> plot.png.

  ~/.venvs/slam-eval/bin/python Code/evaluation/plot_run.py <run folder>

Paths are drawn in the map frame: every trajectory starts at its own first pose (= align_origin, as in the ATE),
which is where the SLAM map frame starts. Colours: neutral ink = truth (the reference), categorical slot 1 (blue)
= SLAM estimate, slot 2 (orange) = the odometry SLAM was given.
"""
import json
import sys
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from evo.tools import file_interface
from PIL import Image

SURFACE, INK, INK2, GRID = '#fcfcfb', '#0b0b0b', '#52514e', '#e6e5e1'
TRUTH, SLAM, ODOM = '#3a3a38', '#257de0', '#f47230'
# The odometry each config gives SLAM (traj_odom.tum = pose_recorder's odom_topic for that config)
ODOM_LABEL = {'A': 'Wheel odometry', 'B': 'Lidar odometry (rf2o)', 'C': 'Camera odometry (RTAB-Map)',
              'D': 'EKF odometry (wheels + IMU)', 'E': 'EKF odometry (camera + IMU)',
              'F': 'EKF odometry (wheels + IMU + camera)'}


def to_start_frame(traj, start_se3):
    """Express positions relative to start_se3 (4x4), i.e. in the frame where the run starts at (0, 0)."""
    inv = np.linalg.inv(start_se3)
    p = np.c_[traj.positions_xyz, np.ones(traj.num_poses)] @ inv.T
    return p[:, 0], p[:, 1]


def error_over_time(gt_xy, gt_t, xy, t):
    """Distance to the true position at each pose's own time (truth interpolated, so no sampling jitter)."""
    gxi = np.interp(t, gt_t, gt_xy[0])
    gyi = np.interp(t, gt_t, gt_xy[1])
    return np.hypot(xy[0] - gxi, xy[1] - gyi)


def read_map(run):
    meta = {}
    for line in (run / 'map.yaml').read_text().splitlines():
        if ':' in line:
            k, v = line.split(':', 1)
            meta[k.strip()] = v.strip()
    res = float(meta['resolution'])
    ox, oy = [float(v) for v in meta['origin'].strip('[]').split(',')[:2]]
    img = np.asarray(Image.open(run / meta['image']))
    h, w = img.shape
    return img, [ox, ox + w * res, oy, oy + h * res]


def main(run):
    run = Path(run).expanduser()
    m = json.loads((run / 'metrics.json').read_text())
    info = m.get('run_info', {})
    odom_label = ODOM_LABEL.get(info.get('config'), 'Odometry')
    gt = file_interface.read_tum_trajectory_file(str(run / 'traj_gt.tum'))
    est = file_interface.read_tum_trajectory_file(str(run / 'traj_est.tum'))
    odo = file_interface.read_tum_trajectory_file(str(run / 'traj_odom.tum'))
    # every path in the frame of its own first pose (= where the map frame starts; matches align_origin)
    gx, gy = to_start_frame(gt, gt.poses_se3[0])
    ex, ey = to_start_frame(est, est.poses_se3[0])
    ox_, oy_ = to_start_frame(odo, odo.poses_se3[0])
    err_s = error_over_time((gx, gy), gt.timestamps, (ex, ey), est.timestamps)
    err_o = error_over_time((gx, gy), gt.timestamps, (ox_, oy_), odo.timestamps)

    plt.rcParams.update({'font.size': 10, 'axes.edgecolor': GRID, 'axes.labelcolor': INK2,
                         'xtick.color': INK2, 'ytick.color': INK2})
    fig, (ax, ax2) = plt.subplots(1, 2, figsize=(13, 5.6), dpi=130, gridspec_kw={'width_ratios': [1.25, 1]})
    fig.patch.set_facecolor(SURFACE)

    # --- map + paths
    if (run / 'map.pgm').exists():
        img, extent = read_map(run)
        shade = np.where(img < 100, 0.55, np.where(img > 250, 1.0, 0.93))   # occupied / free / unknown
        ax.imshow(shade, cmap='gray', vmin=0, vmax=1, extent=extent, origin='upper', zorder=0)
        ax.set_xlim(extent[0] - 0.3, extent[1] + 0.3)
        ax.set_ylim(extent[2] - 0.3, extent[3] + 0.3)
    ax.plot(gx, gy, color=TRUTH, lw=2.6, label='True path (ground truth)', zorder=2)
    ax.plot(ox_, oy_, color=ODOM, lw=1.6, ls=(0, (4, 3)), label=f'SLAM input: {odom_label}', zorder=3)
    ax.plot(ex, ey, color=SLAM, lw=2.0, label='SLAM estimate', zorder=4)
    ax.plot(0, 0, marker='o', ms=8, mfc=SURFACE, mec=INK, mew=2, zorder=5)
    ax.annotate('start / finish', (0, 0), xytext=(0.15, -0.45), color=INK, fontsize=9)
    ax.set_aspect('equal')
    ax.set_xlabel('x (m)')
    ax.set_ylabel('y (m)')
    ax.grid(color=GRID, lw=0.6, zorder=1)
    ax.legend(loc='upper left', bbox_to_anchor=(0.0, -0.11), ncol=3, frameon=False, fontsize=9, labelcolor=INK2)
    ax.set_title('Map and paths (map frame)', loc='left', color=INK, fontsize=11)

    # --- error over time (one y-axis, cm)
    t0 = gt.timestamps[0]
    ax2.plot(odo.timestamps - t0, err_o * 100, color=ODOM, lw=1.6, ls=(0, (4, 3)), label=odom_label)
    ax2.plot(est.timestamps - t0, err_s * 100, color=SLAM, lw=2.0, label='SLAM estimate')
    ax2.set_xlabel('time since start (s, simulation)')
    ax2.set_ylabel('position error (cm)')
    ax2.set_ylim(bottom=0)
    ax2.grid(color=GRID, lw=0.6)
    for s in ('top', 'right'):
        ax2.spines[s].set_visible(False)
    ax2.legend(loc='upper left', frameon=False, fontsize=9, labelcolor=INK2)
    ax2.set_title('Position error over time', loc='left', color=INK, fontsize=11)

    s = m['slam']
    title = (f"{info.get('world', '?')} world · Config {info.get('config', '?')} · seed {info.get('seed', '?')}"
             f"  —  SLAM ATE {s['ate_rmse_m'] * 100:.2f} cm RMSE")
    sub = (f"{s['path_length_m']:.1f} m route · {s['poses_compared']} SLAM poses · max error {s['ate_max_m'] * 100:.2f} cm"
           f" · RPE {s['rpe_trans_rmse_m_per_m'] * 100:.2f} cm/m")
    if 'odometry' in m:
        sub += f" · {odom_label} alone: ATE {m['odometry']['ate_rmse_m'] * 100:.2f} cm"
    sub += f" · commit {info.get('commit', '?')}"
    fig.suptitle(title, x=0.01, ha='left', fontsize=13, color=INK, y=0.995)
    fig.text(0.01, 0.925, sub, ha='left', fontsize=9.5, color=INK2)
    fig.tight_layout(rect=(0, 0, 1, 0.92))
    out = run / 'plot.png'
    fig.savefig(out, facecolor=SURFACE)
    plt.close(fig)
    print(f'-> {out}')


if __name__ == '__main__':
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    main(sys.argv[1])
