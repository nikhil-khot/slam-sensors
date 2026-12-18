#!/usr/bin/env python3
"""Run the EKF over a bag offline, in timestamp order -> traj_ekf.tum, scored against ground truth (Stage 3.2).

  ~/.venvs/slam-eval/bin/python Code/slam_ekf/tools/run_offline.py ~/bags/noisy/static_s1_nocam ~/ekf/static_s1
  ... run_offline.py ~/bags/official/static ~/ekf/static_s0                      # the clean bag
  ... run_offline.py <bag> <out> --set odom_w_sigma_from_v=0.2                   # try other filter values
  ... run_offline.py <bag> <out> --vo <run folder of Config C>/traj_odom.tum      # + visual odometry (Config F)

Writes into <out>: traj_ekf.tum (the EKF pose at every odometry message), traj_odom.tum (the bag's wheel odometry),
traj_gt.tum (ground truth), ekf_metrics.json (ATE + RPE of EKF and odometry, same alignment as
Code/evaluation/metrics.py). Filter values come from Code/slam_ekf/config/ekf.yaml (the ROS node uses the same).
"""
import argparse
import json
import math
import sys
from pathlib import Path

import yaml
from rosbags.highlevel import AnyReader

HERE = Path(__file__).resolve().parent
PKG = HERE.parent
sys.path.insert(0, str(PKG))                                   # slam_ekf.ekf_core
sys.path.insert(0, str(PKG.parent / 'evaluation'))             # metrics.ate_rpe
from slam_ekf.ekf_core import EkfParams, run  # noqa: E402

DEFAULT_CONFIG = PKG / 'config' / 'ekf.yaml'


def stamp(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def tum_line(t, x, y, th):
    return f'{t:.6f} {x:.6f} {y:.6f} 0.000000 0.000000 0.000000 {math.sin(th / 2):.9f} {math.cos(th / 2):.9f}\n'


def load_params(config, overrides):
    d = yaml.safe_load(Path(config).read_text())
    d = next(iter(d.values()))['ros__parameters']                # same file as the ROS node
    for item in overrides:
        k, v = item.split('=', 1)
        d[k] = float(v)
    return EkfParams.from_dict(d), d


def read_bag(bag, odom_topic='/odom', imu_topic='/imu'):
    msgs, odom, gt = [], [], []
    with AnyReader([Path(bag).expanduser()]) as r:
        conns = [c for c in r.connections if c.topic in (odom_topic, imu_topic, '/ground_truth')]
        for c, _, raw in r.messages(connections=conns):
            m = r.deserialize(raw, c.msgtype)
            t = stamp(m.header)
            if c.topic == imu_topic:
                msgs.append(('imu', t, m.angular_velocity.z, m.linear_acceleration.x))
            elif c.topic == odom_topic:
                tw, p = m.twist.twist, m.pose.pose
                msgs.append(('odom', t, tw.linear.x, tw.angular.z))
                odom.append((t, p.position.x, p.position.y, yaw_of(p.orientation)))
            else:
                p = m.pose.pose
                gt.append((t, p.position.x, p.position.y, yaw_of(p.orientation)))
    return msgs, odom, gt


def read_vo(tum, after):
    """Visual odometry poses from a TUM file, without RTAB-Map's empty "lost" poses."""
    rows = []
    for line in open(tum):
        t, x, y, _, qx, qy, qz, qw = map(float, line.split()[:8])
        if t > after and qx * qx + qy * qy + qz * qz + qw * qw > 0.25:
            rows.append(('vo', t, x, y, math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))))
    return rows


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag', type=Path)
    ap.add_argument('out', type=Path)
    ap.add_argument('--config', type=Path, default=DEFAULT_CONFIG)
    ap.add_argument('--set', action='append', default=[], metavar='NAME=VALUE', help='override a filter value')
    ap.add_argument('--vo', type=Path, help='also fuse this visual odometry (TUM file), as in Config F')
    args = ap.parse_args()
    params, raw_params = load_params(args.config, args.set)

    msgs, odom, gt = read_bag(args.bag)
    if not odom or not gt:
        sys.exit(f'{args.bag}: no /odom or /ground_truth messages')
    if args.vo:
        msgs += read_vo(args.vo, after=odom[0][0])
    out, ekf = run(msgs, params, initial_pose=odom[0][1:])     # start where the odometry starts (its frame)

    args.out.mkdir(parents=True, exist_ok=True)
    with open(args.out / 'traj_ekf.tum', 'w') as f:
        f.writelines(tum_line(t, x, y, th) for t, x, y, th, *_ in out)
    with open(args.out / 'traj_odom.tum', 'w') as f:
        f.writelines(tum_line(*o) for o in odom)
    with open(args.out / 'traj_gt.tum', 'w') as f:
        f.writelines(tum_line(*g) for g in gt)

    from metrics import ate_rpe                                   # evo, venv only
    result = {'bag': str(args.bag), 'params': raw_params,
              'ekf': ate_rpe(args.out / 'traj_gt.tum', args.out / 'traj_ekf.tum'),
              'odometry': ate_rpe(args.out / 'traj_gt.tum', args.out / 'traj_odom.tum'),
              'final_gyro_bias_rad_s': ekf.bias, 'odom_speeds_rejected': ekf.n_rejected}
    if args.vo:
        result['visual_odometry'] = {'updates': ekf.n_vo, 'rejected': ekf.n_vo_rejected}
    (args.out / 'ekf_metrics.json').write_text(json.dumps(result, indent=2) + '\n')
    e, o = result['ekf'], result['odometry']
    print(f"{args.bag.name}: EKF ATE {e['ate_rmse_m'] * 100:.2f} cm (max {e['ate_max_m'] * 100:.2f}), "
          f"RPE {e['rpe_trans_rmse_m_per_m'] * 100:.2f} cm/m | odometry ATE {o['ate_rmse_m'] * 100:.2f} cm "
          f"(max {o['ate_max_m'] * 100:.2f}), RPE {o['rpe_trans_rmse_m_per_m'] * 100:.2f} cm/m | "
          f"bias {ekf.bias:+.4f} rad/s, {ekf.n_rejected} speeds gated")


if __name__ == '__main__':
    main()
