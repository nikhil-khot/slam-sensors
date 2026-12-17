#!/usr/bin/env python3
"""Make a noisy copy of an official bag (Stage 3.1, Implementation Proposal 4.1).

  ~/.venvs/slam-eval/bin/python Code/noise_injection/inject_noise.py static 1     # -> ~/bags/noisy/static_s1/
  ... inject_noise.py dynamic 3 --no-camera     # lidar configs only (A, B, D): no camera topics, ~20 MB, not 1.5 GB
  ... inject_noise.py static 1 --scale 2         # every noise magnitude x2 (sweep, Stage 6.4) -> static_s1_x2
  ... inject_noise.py corridor 1 --no-camera     # Level 3 worlds (Stage 6.2; random, corridor): from ~/bags/level3

Reads ~/bags/official/<world> (SHA-256 checked against SHA256SUMS), adds the noise in noise_model.py and writes a
rosbag2 MCAP bag with the same topics, QoS, timestamps and message order. Noisy: /odom, /imu, /scan,
/camera/depth/image_raw. Copied unchanged: everything else (/ground_truth, /tf_static, /clock, RGB images, ...).
Seed 0 is the clean official bag itself, so seeds start at 1. The same seed gives a byte-identical bag on any
machine (one random generator per stream, messages in recorded order). Also writes noise.yaml (seed, scale,
model values, source bag, commit) into the bag folder. Never overwrites an existing bag.
"""
import argparse
import hashlib
import math
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
import yaml
from rosbags.highlevel import AnyReader
from rosbags.rosbag2 import CompressionFormat, CompressionMode, StoragePlugin, Writer

from noise_model import NoiseParams, ImuNoise, OdomNoise, depth_noise, rng_for, scan_noise

CAMERA_TOPICS = ('/camera/image_raw', '/camera/camera_info', '/camera/depth/image_raw', '/camera/depth/camera_info')
BAG_VERSION = 8      # Humble's rosbag2 reads metadata version 8, not 9


def stamp(header):
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def sha256(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for block in iter(lambda: f.read(1 << 20), b''):
            h.update(block)
    return h.hexdigest()


def check_source(bags, world):
    sums = bags / 'SHA256SUMS'
    want = [line.split()[0] for line in sums.read_text().splitlines() if f' {world}/' in line]
    files = sorted((bags / world).glob('*.mcap'))
    if len(want) != 1 or len(files) != 1:
        sys.exit(f'cannot find the {world} bag and its checksum in {bags} -- run Code/pipeline/fetch_bags.sh')
    if sha256(files[0]) != want[0]:
        sys.exit(f'{files[0]}: SHA-256 does not match {sums}')
    return want[0]


class Streams:
    """Per-topic noise; each handler changes a deserialized message in place."""

    def __init__(self, params, seed):
        self.p, self.seed = params, seed
        self.odom = OdomNoise(params, seed)
        self.imu = ImuNoise(params, seed)
        self.rng_scan = rng_for(seed, '/scan')
        self.rng_depth = rng_for(seed, '/camera/depth/image_raw')
        self.handlers = {'/odom': self.on_odom, '/imu': self.on_imu, '/scan': self.on_scan,
                         '/camera/depth/image_raw': self.on_depth}

    def on_odom(self, m):
        pose, tw = m.pose.pose, m.twist.twist
        x, y, yaw, v, w = self.odom.apply(stamp(m.header), pose.position.x, pose.position.y,
                                          yaw_of(pose.orientation), tw.linear.x, tw.angular.z)
        pose.position.x, pose.position.y = x, y
        q = pose.orientation
        q.x, q.y, q.z, q.w = 0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)
        tw.linear.x, tw.angular.z = v, w

    def on_imu(self, m):
        g, a = m.angular_velocity, m.linear_acceleration
        gn, an = self.imu.apply(stamp(m.header), [g.x, g.y, g.z], [a.x, a.y, a.z])
        g.x, g.y, g.z = (float(v) for v in gn)
        a.x, a.y, a.z = (float(v) for v in an)
        # The simulator's orientation is the true attitude (= ground truth heading). Mark it "not provided"
        # (REP-145: orientation_covariance[0] = -1) so no filter can use it.
        q = m.orientation
        q.x, q.y, q.z, q.w = 0.0, 0.0, 0.0, 1.0
        cov = np.zeros(9)
        cov[0] = -1.0
        m.orientation_covariance = cov

    def on_scan(self, m):
        m.ranges = scan_noise(self.rng_scan, m.ranges, m.range_min, m.range_max, self.p.scan_sigma)

    def on_depth(self, m):
        if m.encoding != '32FC1' or m.is_bigendian:
            sys.exit(f'unexpected depth encoding {m.encoding!r} (big-endian: {m.is_bigendian})')
        d = np.frombuffer(m.data.tobytes(), dtype='<f4').reshape(m.height, m.step // 4)
        noisy = depth_noise(self.rng_depth, d, self.p.depth_sigma_rel, self.p.depth_quantum_m)
        m.data = np.frombuffer(noisy.astype('<f4').tobytes(), dtype=np.uint8)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('world', choices=['static', 'dynamic', 'random', 'corridor'])
    ap.add_argument('seed', type=int, help='1, 2, ... (seed 0 = the clean official bag)')
    ap.add_argument('--scale', type=float, default=1.0, help='multiply every noise magnitude (default 1)')
    ap.add_argument('--no-camera', action='store_true', help='leave out the camera topics (lidar configs only)')
    ap.add_argument('--duration', type=float, default=0.0, help='only the first N seconds (quick tests)')
    ap.add_argument('--bags', type=Path, help='folder of the clean bag (default ~/bags/official; random and corridor: ~/bags/level3)')
    ap.add_argument('--out', type=Path, help='output bag folder (default ~/bags/noisy/<world>_s<seed>[...])')
    args = ap.parse_args()
    if args.seed < 1:
        sys.exit('seed 0 is the clean official bag -- use it directly; noisy seeds start at 1')
    if args.bags is None:
        args.bags = Path.home() / ('bags/official' if args.world in ('static', 'dynamic') else 'bags/level3')

    name = f'{args.world}_s{args.seed}'
    if args.scale != 1.0:
        name += f'_x{args.scale:g}'
    if args.no_camera:
        name += '_nocam'
    out = (args.out or Path.home() / 'bags/noisy' / name).expanduser()
    if out.exists():
        sys.exit(f'{out} already exists -- noisy bags are never overwritten (delete it to make it again)')
    out.parent.mkdir(parents=True, exist_ok=True)

    t_start = time.monotonic()
    src_sha = check_source(args.bags.expanduser(), args.world)
    params = NoiseParams().scaled(args.scale)
    streams = Streams(params, args.seed)

    writer = Writer(out, version=BAG_VERSION, storage_plugin=StoragePlugin.MCAP)
    writer.set_compression(CompressionMode.STORAGE, CompressionFormat.ZSTD)
    writer.open()
    counts = {}
    with AnyReader([args.bags.expanduser() / args.world]) as reader:
        conns = [c for c in reader.connections if not (args.no_camera and c.topic in CAMERA_TOPICS)]
        out_conn = {c.id: writer.add_connection(c.topic, c.msgtype, typestore=reader.typestore,
                                                offered_qos_profiles=c.ext.offered_qos_profiles) for c in conns}
        t_first = None
        for conn, t, raw in reader.messages(connections=conns):
            t_first = t if t_first is None else t_first
            if args.duration and t - t_first > args.duration * 1e9:
                break
            handler = streams.handlers.get(conn.topic)
            if handler:
                msg = reader.deserialize(raw, conn.msgtype)
                handler(msg)
                raw = reader.typestore.serialize_cdr(msg, conn.msgtype)
            writer.write(out_conn[conn.id], t, raw)
            counts[conn.topic] = counts.get(conn.topic, 0) + 1
    writer.close()

    mcap = next(out.glob('*.mcap'))
    repo = Path(__file__).resolve().parents[2]
    commit = subprocess.run(['git', '-C', str(repo), 'rev-parse', '--short', 'HEAD'],
                            capture_output=True, text=True).stdout.strip()
    dirty = subprocess.run(['git', '-C', str(repo), 'status', '--porcelain', '--', 'Code'],
                           capture_output=True, text=True).stdout.strip()
    info = {
        'world': args.world, 'seed': args.seed, 'scale': args.scale, 'camera': not args.no_camera,
        'duration_limit_s': args.duration or None,
        'source_sha256': src_sha,
        'commit': commit + (' (uncommitted changes in Code/)' if dirty else ''),
        'model': params.as_dict(),
        'gyro_bias_rad_s': [float(b) for b in streams.imu.bias],
        'slip_events': [{'t': round(s, 3), 'drop': round(d, 3)} for s, d in streams.odom.slips],
        'messages': counts,
        'sha256': sha256(mcap),
    }
    (out / 'noise.yaml').write_text(yaml.safe_dump(info, sort_keys=False))
    print(f'{out}: {sum(counts.values())} messages, {mcap.stat().st_size / 1e6:.0f} MB, '
          f'{len(streams.odom.slips)} slip events, {time.monotonic() - t_start:.0f} s')
    print(f'sha256 {info["sha256"]}  {mcap.name}')


if __name__ == '__main__':
    main()
