#!/usr/bin/env python3
"""Measure the noise in a noisy bag against its clean official bag and compare it with the model (Stage 3.1).

  ~/.venvs/slam-eval/bin/python Code/noise_injection/check_noise.py ~/bags/noisy/static_s1

Reads noise.yaml in the noisy bag (world, model values, slip events, gyro bias), walks both bags message by message
(same order by construction) and prints a Markdown table: measured vs. model, per sensor.
"""
import math
import sys
from pathlib import Path

import numpy as np
import yaml
from rosbags.highlevel import AnyReader

TOPICS = ('/odom', '/imu', '/scan', '/camera/depth/image_raw')
DEPTH_EVERY = 10          # depth frames are big: measure every 10th


def stamp(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def pairs(clean_bag, noisy_bag, topics):
    with AnyReader([clean_bag]) as rc, AnyReader([noisy_bag]) as rn:
        cn = [c for c in rn.connections if c.topic in topics]
        present = {c.topic for c in cn}                      # e.g. no camera in a --no-camera bag
        cc = [c for c in rc.connections if c.topic in present]
        depth_i = 0
        for (c1, t1, raw1), (c2, t2, raw2) in zip(rc.messages(connections=cc), rn.messages(connections=cn)):
            if (c1.topic, t1) != (c2.topic, t2):
                sys.exit(f'bags out of step at {c1.topic} {t1} vs {c2.topic} {t2}')
            if c1.topic == '/camera/depth/image_raw':
                depth_i += 1
                if depth_i % DEPTH_EVERY:
                    continue
            yield c1.topic, rc.deserialize(raw1, c1.msgtype), rn.deserialize(raw2, c2.msgtype)


def main(noisy):
    noisy = Path(noisy).expanduser()
    info = yaml.safe_load((noisy / 'noise.yaml').read_text())
    m = info['model']
    clean = Path.home() / 'bags/official' / info['world']
    slips = [(s['t'], s['t'] + m['slip_duration_s']) for s in info['slip_events']]

    odom, gyro_err, accel_err, gyro_t, scan_err, depth_rel = [], [], [], [], [], []
    inf_kept = [0, 0]
    ori_flag = True
    for topic, a, b in pairs(clean, noisy, TOPICS):
        if topic == '/odom':
            pa, pb = a.pose.pose, b.pose.pose
            odom.append((stamp(a.header), a.twist.twist.linear.x, b.twist.twist.linear.x,
                         a.twist.twist.angular.z, b.twist.twist.angular.z,
                         pb.position.x - pa.position.x, pb.position.y - pa.position.y,
                         yaw_of(pb.orientation) - yaw_of(pa.orientation)))
        elif topic == '/imu':
            ga, gb = a.angular_velocity, b.angular_velocity
            la, lb = a.linear_acceleration, b.linear_acceleration
            gyro_t.append(stamp(a.header))
            gyro_err.append((gb.x - ga.x, gb.y - ga.y, gb.z - ga.z))
            accel_err.append((lb.x - la.x, lb.y - la.y, lb.z - la.z))
            ori_flag &= b.orientation_covariance[0] == -1.0
        elif topic == '/scan':
            ra, rb = np.asarray(a.ranges, float), np.asarray(b.ranges, float)
            valid = np.isfinite(ra) & (ra >= a.range_min) & (ra <= a.range_max)
            scan_err.append(rb[valid] - ra[valid])
            inf_kept[0] += np.sum(~np.isfinite(ra))
            inf_kept[1] += np.sum(~np.isfinite(ra) & ~np.isfinite(rb))
        else:
            da = np.frombuffer(a.data.tobytes(), '<f4')
            db = np.frombuffer(b.data.tobytes(), '<f4')
            valid = np.isfinite(da) & (da > 0)
            depth_rel.append((db[valid] - da[valid]) / da[valid])

    rows = []
    if odom:
        o = np.array(odom)
        in_slip = np.array([any(s <= t < e for s, e in slips) for t in o[:, 0]])
        moving = (np.abs(o[:, 1]) > 0.05) & ~in_slip
        ratio = o[moving, 2] / o[moving, 1] - 1
        drift = np.hypot(o[:, 5], o[:, 6])
        slip_seen = (np.abs(o[:, 1]) > 0.05) & in_slip
        drop = 1 - o[slip_seen, 2] / o[slip_seen, 1] if slip_seen.any() else np.array([])
        rows += [
            ('/odom', 'speed error v\'/v - 1 (std, driving straight, no slip)', f'{ratio.std():.4f}',
             f'{m["wheel_scale_sigma"] / math.sqrt(2):.4f} (= sigma/sqrt 2, two wheels)'),
            ('/odom', 'slip events (count; while driving)', f'{len(slips)}; {int(slip_seen.sum())} msgs',
             f'~{o[-1, 0] / m["slip_mean_interval_s"]:.1f} expected in {o[-1, 0]:.0f} s'),
            ('/odom', 'speed drop during slips (min-max)',
             f'{drop.min():.2f}-{drop.max():.2f}' if drop.size else 'no slip while driving',
             f'{m["slip_drop_min"]}-{m["slip_drop_max"]}'),
            ('/odom', 'pose drift from the clean odometry (end / max)', f'{drift[-1]:.3f} / {drift.max():.3f} m',
             'grows with distance'),
            ('/odom', 'heading drift from the clean odometry (end)',
             f'{math.degrees(math.atan2(math.sin(o[-1, 7]), math.cos(o[-1, 7]))):.2f} deg', 'grows with turning'),
        ]
    if gyro_err:
        g, acc, t = np.array(gyro_err), np.array(accel_err), np.array(gyro_t)
        first = t < t[0] + 5.0
        white_g = np.diff(g, axis=0).std(axis=0) / math.sqrt(2)
        white_a = np.diff(acc, axis=0).std(axis=0) / math.sqrt(2)
        drift_g = g[-1000:].mean(axis=0) - g[first].mean(axis=0)
        rows += [
            ('/imu', 'gyro bias x/y/z (mean error, first 5 s)', ' / '.join(f'{v:+.4f}' for v in g[first].mean(axis=0)),
             ' / '.join(f'{v:+.4f}' for v in info['gyro_bias_rad_s']) + f' (drawn, sigma {m["gyro_bias_sigma"]})'),
            ('/imu', 'gyro white noise x/y/z (std)', ' / '.join(f'{v:.5f}' for v in white_g), f'{m["gyro_sigma"]}'),
            ('/imu', 'gyro bias walk, end minus start x/y/z', ' / '.join(f'{v:+.4f}' for v in drift_g),
             f'~{m["gyro_bias_walk"] * math.sqrt(t[-1] - t[0]):.4f} (sigma after {t[-1] - t[0]:.0f} s)'),
            ('/imu', 'accel white noise x/y/z (std)', ' / '.join(f'{v:.4f}' for v in white_a), f'{m["accel_sigma"]}'),
            ('/imu', 'orientation marked "not provided" (cov[0] = -1)', 'all messages' if ori_flag else 'NO', 'all'),
        ]
    if scan_err:
        e = np.concatenate(scan_err)
        rows += [('/scan', 'range error, valid beams (mean / std)', f'{e.mean():+.4f} / {e.std():.4f} m',
                  f'0 / {m["scan_sigma"]} m'),
                 ('/scan', 'beams without a return kept', f'{inf_kept[1]} of {inf_kept[0]}', 'all')]
    if depth_rel:
        d = np.concatenate(depth_rel)
        rows.append(('/camera/depth/image_raw', f'relative error (std, every {DEPTH_EVERY}th frame)',
                     f'{d.std():.4f}', f'{m["depth_sigma_rel"]} (+ {m["depth_quantum_m"] * 1000:g} mm rounding)'))

    print(f'{noisy.name}: seed {info["seed"]}, scale {info["scale"]}, sha256 {info["sha256"][:16]}...\n')
    print('| Sensor | Quantity | Measured | Model |')
    print('|---|---|---|---|')
    for r in rows:
        print('| ' + ' | '.join(r) + ' |')


if __name__ == '__main__':
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    main(sys.argv[1])
