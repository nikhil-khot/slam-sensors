#!/usr/bin/env python3
"""How often do distant posters vanish from the simulated camera images? (check for the report, task 5.2)

  ~/.venvs/slam-eval/bin/python Code/evaluation/poster_flicker.py [static|dynamic]      # ~1 min, needs the official bag

The posters hang 2 mm in front of the walls and furniture. Seen from far away the renderer can't always tell which of
the two is in front, so parts of a poster show the bare surface for single frames. This script measures it on the official bag:
every 3rd camera image, every poster: project a grid of points on the poster into the image (true robot pose + camera
position), keep the points the camera really sees (the depth image agrees within 6 cm), and count those that have the
colour of the surface right beside the poster.
"""
import sys
from pathlib import Path

import numpy as np
from evo.tools import file_interface
from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores, get_typestore

from map_metrics import load_layout

REPO = Path(__file__).resolve().parents[2]
CAMERA = (0.069, -0.047, 0.117)    # m, optical centre in the robot frame: ahead, left, up (waffle_slam.urdf.xacro)
BANDS = ((0, 3), (3, 4), (4, 5), (5, 6), (6, 7), (7, 10))   # m, distance to the poster
RGB, DEPTH, INFO = '/camera/image_raw', '/camera/depth/image_raw', '/camera/camera_info'


def grid(poster, along, z):
    x0, y0, x1, y1 = poster
    a, h = np.meshgrid(along, z)
    return np.c_[(x0 + (x1 - x0) * a).ravel(), (y0 + (y1 - y0) * a).ravel(), h.ravel()]


def look(points, pose, k, image, depth):
    """Colour and distance of the points the camera really sees."""
    x, y, th = pose
    dx, dy = points[:, 0] - x, points[:, 1] - y
    ahead = np.cos(th) * dx + np.sin(th) * dy - CAMERA[0]
    left = -np.sin(th) * dx + np.cos(th) * dy - CAMERA[1]
    ok = ahead > 0.2
    ahead, left, up = ahead[ok], left[ok], points[ok, 2] - CAMERA[2]
    u, v = (k[2] - k[0] * left / ahead).astype(int), (k[5] - k[4] * up / ahead).astype(int)
    ok = (u >= 2) & (u < image.shape[1] - 2) & (v >= 2) & (v < image.shape[0] - 2)
    u, v, ahead = u[ok], v[ok], ahead[ok]
    seen = np.abs(depth[v, u] - ahead) < 0.06
    return image[v[seen], u[seen]].astype(int), ahead[seen]


def main():
    world = sys.argv[1] if len(sys.argv) > 1 else 'static'
    posters = load_layout().POSTERS
    gt = file_interface.read_tum_trajectory_file(str(REPO / 'results/seeds1-10/A' / world / 's1/traj_gt.tum'))   # same in every run
    w, qx, qy, z = gt.orientations_quat_wxyz.T
    heading = np.unwrap(np.arctan2(2 * (w * z + qx * qy), 1 - 2 * (qy * qy + z * z)))
    views, k, rgb, dep, frames = [], None, {}, {}, 0     # views: (frame, distance, share of the poster that is missing)
    with AnyReader([Path.home() / 'bags/official' / world], default_typestore=get_typestore(Stores.ROS2_HUMBLE)) as bag:
        wanted = [c for c in bag.connections if c.topic in (RGB, DEPTH, INFO)]
        for c, _, raw in bag.messages(connections=wanted):
            m = bag.deserialize(raw, c.msgtype)
            if c.topic == INFO:
                k = np.array(m.k, float) if k is None else k
                continue
            s = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            if c.topic == DEPTH:
                dep[s] = np.frombuffer(bytes(m.data), np.float32).reshape(m.height, m.width)
            else:
                rgb[s] = np.asarray(m.data).reshape(m.height, m.width, 3)
            if s not in rgb or s not in dep:
                continue
            image, depth = rgb.pop(s), dep.pop(s)
            frames += 1
            if frames % 3 or k is None:
                continue
            pose = [np.interp(s, gt.timestamps, v) for v in (gt.positions_xyz[:, 0], gt.positions_xyz[:, 1], heading)]
            for p in posters:
                edge = 0.06 / np.hypot(p[2] - p[0], p[3] - p[1])       # 6 cm beside the poster
                colour, dist = look(grid(p, np.linspace(0.04, 0.96, 24), np.linspace(0.13, 0.87, 12)), pose, k, image, depth)
                beside, _ = look(grid(p, (-edge, 1 + edge), np.linspace(0.2, 0.8, 7)), pose, k, image, depth)
                if len(colour) >= 100 and len(beside) >= 3:
                    missing = np.abs(colour - np.median(beside, axis=0)).max(axis=1) < 10
                    views.append((frames, np.median(dist), missing.mean()))
    views = np.array(views)
    print(f'{world}: {len(views)} views of a poster in {len(np.unique(views[:, 0]))} images')
    print('| Distance (m) | Views | More than 20 % of the poster missing |\n|---|---|---|')
    for lo, hi in BANDS:
        v = views[(views[:, 1] >= lo) & (views[:, 1] < hi)]
        if len(v):
            print(f'| {lo}-{hi} | {len(v)} | {100 * (v[:, 2] > 0.2).mean():.0f} % |')


if __name__ == '__main__':
    main()
