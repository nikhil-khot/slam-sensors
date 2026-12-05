#!/usr/bin/env python3
"""One-page picture of our TurtleBot3 Waffle: where each sensor sits, what it publishes, which config uses it.

Every position and sensor setting is read from the robot model itself (urdf/waffle_slam.urdf.xacro, expanded with
`xacro`), so the picture stays true if a sensor moves. The robot is drawn from the same 3D meshes Gazebo shows
(ROBOTIS turtlebot3_description), shaded, seen from above and from the side. Writes "Project Log/Robot Sensors.png"
(~30 s: the base mesh has ~330k triangles).

  source /opt/ros/humble/setup.bash          # for `xacro` and turtlebot3_description
  ~/.venvs/slam-eval/bin/python Code/tb3_slam_description/tools/sensor_layout.py [out.png]
"""
import math
import struct
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve()
XACRO = HERE.parents[1] / 'urdf' / 'waffle_slam.urdf.xacro'
OUT = HERE.parents[3] / 'Project Log' / 'Robot Sensors.png'

# Same palette as the lab floor plan (tb3_slam_sim/tools/lab_layout.py): one colour per sensor.
SURFACE, INK, INK2, MUTED = '#fcfcfb', '#0b0b0b', '#52514e', '#8a8984'
BODY, CAM_BODY, GRID = '#b4b3ae', '#3d3c39', '#e6e5e1'     # robot body / camera bar (meshes, shaded)
LIDAR, CAMERA, IMU, WHEEL, GT = '#1baf7a', '#eb6834', '#7c5cd6', '#2a78d6', '#52514e'


# ----------------------------------------------------------------------------- read the model

def rpy_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def origin(el):
    T = np.eye(4)
    if el is not None:
        T[:3, :3] = rpy_matrix(*map(float, el.get('rpy', '0 0 0').split()))
        T[:3, 3] = list(map(float, el.get('xyz', '0 0 0').split()))
    return T


def load_model():
    urdf = subprocess.run(['xacro', str(XACRO)], check=True, capture_output=True, text=True).stdout
    root = ET.fromstring(urdf)
    parent = {j.find('child').get('link'): (j.find('parent').get('link'), origin(j.find('origin')))
              for j in root.findall('joint')}

    def pose(link):                                   # link pose in base_footprint
        T = np.eye(4)
        while link in parent:
            up, Tj = parent[link]
            T = Tj @ T
            link = up
        return T

    shapes, meshes = {}, {}
    for link in root.findall('link'):
        col = link.find('collision')
        if col is not None:
            geom = col.find('geometry')[0]
            shapes[link.get('name')] = (geom.tag, pose(link.get('name')) @ origin(col.find('origin')), geom.attrib)
        vis = link.find('visual')
        mesh = vis.find('geometry/mesh') if vis is not None else None
        if mesh is not None and mesh.get('filename', '').endswith('.stl'):
            scale = np.array(list(map(float, mesh.get('scale', '1 1 1').split())))
            T = pose(link.get('name')) @ origin(vis.find('origin'))
            tris = read_stl(mesh.get('filename').replace('file://', '')) * scale
            meshes[link.get('name')] = tris @ T[:3, :3].T + T[:3, 3]
    # The camera's mesh is COLLADA (.dae): draw its collision box instead -- the RealSense bar is a box anyway.
    meshes['camera_link'] = box_triangles(shapes['camera_link'])

    def sensor(name):
        s = next(s for s in root.iter('sensor') if s.get('name') == name)
        return lambda path, cast=float: cast(s.find(path).text)

    def plugin(name):
        p = next(p for p in root.iter('plugin') if p.get('name').endswith(name))
        return lambda path, cast=float: cast(p.find(path).text)

    lidar, imu, cam = sensor('lidar'), sensor('imu'), sensor('rgbd_camera')
    drive, gt = plugin('DiffDrive'), plugin('OdometryPublisher')
    spec = {
        'lidar_rate': lidar('update_rate'), 'lidar_samples': lidar('lidar/scan/horizontal/samples', int),
        'lidar_min': lidar('lidar/range/min'), 'lidar_max': lidar('lidar/range/max'),
        'imu_rate': imu('update_rate'),
        'cam_rate': cam('update_rate'), 'cam_w': cam('camera/image/width', int), 'cam_h': cam('camera/image/height', int),
        'cam_hfov': math.degrees(cam('camera/horizontal_fov')),
        'cam_near': cam('camera/depth_camera/clip/near'), 'cam_far': cam('camera/depth_camera/clip/far'),
        'odom_rate': drive('odom_publish_frequency'), 'wheel_sep': drive('wheel_separation'),
        'wheel_r': drive('wheel_radius'), 'gt_rate': gt('odom_publish_frequency'),
    }
    spec['cam_vfov'] = math.degrees(2 * math.atan(math.tan(math.radians(spec['cam_hfov']) / 2)
                                                  * spec['cam_h'] / spec['cam_w']))
    frames = {name: pose(name)[:3, 3] for name in ('base_scan', 'imu_link', 'camera_rgb_frame',
                                                   'wheel_left_link', 'wheel_right_link', 'base_link')}
    return frames, meshes, spec


def read_stl(path):
    """Binary STL -> (n, 3, 3) array of triangle corners."""
    data = Path(path).read_bytes()
    n = struct.unpack('<I', data[80:84])[0]
    rec = np.frombuffer(data, dtype=np.dtype([('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')]), count=n, offset=84)
    return rec['v'].reshape(n, 3, 3).astype(float)


def box_triangles(shape):
    """A collision box -> 12 triangles, wound so their normals point outwards."""
    _, T, a = shape
    half = np.array(list(map(float, a['size'].split()))) / 2
    c = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]) * half
    quads = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
    tris = np.array([[c[q[0]], c[q[i]], c[q[i + 1]]] for q in quads for i in (1, 2)])
    return tris @ T[:3, :3].T + T[:3, 3]


def shade(ax, parts, view):
    """Draw meshes as shaded triangles. view 'top' looks down -z; 'side' looks from the robot's right (+y).
    Only faces turned towards the viewer are drawn, far ones first (painter's algorithm)."""
    from matplotlib.collections import PolyCollection
    from matplotlib.colors import to_rgb
    tris = np.concatenate([t for t, _ in parts])
    rgb = np.concatenate([np.tile(to_rgb(c), (len(t), 1)) for t, c in parts])
    n = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-12
    if view == 'top':
        axes, facing, depth, light = [0, 1], n[:, 2] > 0, tris[:, :, 2].mean(1), np.array([-0.35, 0.45, 1.0])
    else:
        axes, facing, depth, light = [0, 2], n[:, 1] < 0, -tris[:, :, 1].mean(1), np.array([-0.4, -1.0, 0.8])
    light /= np.linalg.norm(light)
    keep = np.flatnonzero(facing)
    keep = keep[np.argsort(depth[keep])]              # farthest first
    lit = np.clip(n[keep] @ light, 0, 1)[:, None]
    colour = rgb[keep] * (0.42 + 0.58 * lit) + (1 - rgb[keep]) * 0.18 * lit ** 4
    ax.add_collection(PolyCollection(tris[keep][:, :, axes], facecolors=colour, edgecolors=colour,
                                     linewidths=0.15, zorder=2))


# ----------------------------------------------------------------------------- drawing

def main(out_png):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle, Polygon, Rectangle

    frames, meshes, s = load_model()
    scan, imu, cam = frames['base_scan'], frames['imu_link'], frames['camera_rgb_frame']
    wl, wr = frames['wheel_left_link'], frames['wheel_right_link']

    plt.rcParams.update({'font.size': 9.5, 'axes.edgecolor': MUTED, 'axes.labelcolor': INK2,
                         'xtick.color': INK2, 'ytick.color': INK2})
    fig = plt.figure(figsize=(17, 10.6), dpi=150)
    fig.patch.set_facecolor(SURFACE)
    XL, YL, ZL = (-0.34, 0.56), (-0.33, 0.33), (-0.03, 0.31)
    gs = fig.add_gridspec(1, 2, width_ratios=[1.0, 1.02], left=0.045, right=0.985, top=0.875, bottom=0.05,
                          wspace=0.10)
    left = gs[0].subgridspec(2, 1, height_ratios=[YL[1] - YL[0], ZL[1] - ZL[0]], hspace=0.16)
    right = gs[1].subgridspec(3, 1, height_ratios=[0.37, 0.29, 0.34], hspace=0.14)
    top, side = fig.add_subplot(left[0]), fig.add_subplot(left[1])
    tab, cfg, tf = fig.add_subplot(right[0]), fig.add_subplot(right[1]), fig.add_subplot(right[2])

    fig.text(0.045, 0.965, 'Our TurtleBot3 Waffle: the sensors and where they sit', fontsize=17,
             fontweight='bold', color=INK)
    fig.text(0.045, 0.922, 'Simulated in Gazebo Fortress with no built-in sensor noise (noise is added later from '
             'the seed). Positions in metres from base_footprint: on the floor, midway between the wheels;\n'
             'x forward, y left, z up. Positions are read from the model file '
             '(Code/tb3_slam_description/urdf/waffle_slam.urdf.xacro), the robot is drawn from its 3D meshes; '
             'lidar beams and camera views are drawn short.',
             fontsize=10, color=INK2, linespacing=1.5)

    halo = dict(boxstyle='square,pad=0.15', fc=SURFACE, ec='none', alpha=0.85)

    def label(ax, text, xy, xytext, color, ha='left'):
        ax.annotate(text, xy=xy, xytext=xytext, color=color, fontsize=9.5, fontweight='bold', ha=ha, va='center',
                    bbox=halo, arrowprops=dict(arrowstyle='-', color=color, lw=1.0, shrinkA=2, shrinkB=1), zorder=8)

    def note(ax, x, y, text, **kw):
        ax.text(x, y, text, fontsize=8.5, color=INK2, zorder=8, bbox=halo, **kw)

    def style(ax, xl, yl, ylabel, title):
        ax.set_xlim(*xl)
        ax.set_ylim(*yl)
        ax.set_aspect('equal', adjustable='box')
        ax.set_facecolor(SURFACE)
        ax.grid(True, color=GRID, lw=0.6, zorder=0)
        ax.set_xticks(np.arange(-0.3, 0.56, 0.1))
        ax.set_xlabel('x (m)  →  forward', fontsize=9)
        ax.set_ylabel(ylabel, fontsize=9)
        ax.set_title(title, loc='left', fontsize=12, fontweight='bold', color=INK)
        for sp in ax.spines.values():
            sp.set_color(GRID)

    robot = [(meshes['base_link'], BODY), (meshes['wheel_left_link'], WHEEL), (meshes['wheel_right_link'], WHEEL),
             (meshes['base_scan'], LIDAR), (meshes['camera_link'], CAM_BODY)]

    # ---- top view
    style(top, XL, YL, 'y (m)  →  left', 'Top view')
    for deg in range(0, 360, 10):                     # lidar beams (every 10th of the 360 drawn, not to scale)
        a = math.radians(deg)
        top.plot([scan[0] + 0.07 * math.cos(a), scan[0] + 0.27 * math.cos(a)],
                 [scan[1] + 0.07 * math.sin(a), scan[1] + 0.27 * math.sin(a)], color=LIDAR, lw=0.7, alpha=0.35,
                 zorder=1)
    top.add_patch(Circle(scan[:2], s['lidar_min'], fill=False, ec=LIDAR, lw=1.0, ls='--', zorder=6))
    shade(top, robot, 'top')
    half, reach = math.radians(s['cam_hfov'] / 2), 0.40
    arc = [(cam[0] + reach * math.cos(t), cam[1] + reach * math.sin(t)) for t in np.linspace(-half, half, 30)]
    top.add_patch(Polygon([cam[:2]] + arc, closed=True, fc=CAMERA, ec=CAMERA, alpha=0.13, zorder=1))
    top.add_patch(Polygon([cam[:2]] + arc, closed=True, fill=False, ec=CAMERA, lw=1.0, zorder=1))
    top.plot(*cam[:2], 'o', color=CAMERA, ms=5, zorder=7)
    top.plot(*scan[:2], '+', color=INK, ms=7, mew=1.2, zorder=7)
    top.annotate('', xy=(0.11, 0), xytext=(0, 0), arrowprops=dict(arrowstyle='-|>', color=INK, lw=1.3), zorder=7)
    top.annotate('', xy=(0, 0.11), xytext=(0, 0), arrowprops=dict(arrowstyle='-|>', color=INK, lw=1.3), zorder=7)
    top.text(0.115, -0.012, 'x', fontsize=9, zorder=8)
    top.text(0.008, 0.112, 'y', fontsize=9, zorder=8)
    top.plot(*imu[:2], 's', color=IMU, ms=7, zorder=7)

    label(top, f"2D lidar  /scan\n360°, {s['lidar_samples']} beams, {s['lidar_min']:g}–{s['lidar_max']:g} m",
          (scan[0] - 0.012, scan[1] + 0.03), (-0.33, 0.275), LIDAR)
    note(top, -0.33, 0.215, f"+ = scan centre (base_scan); dashed circle =\n{s['lidar_min']:g} m minimum range",
         va='center')
    label(top, 'wheel odometry  /odom\nleft + right wheel', (wl[0] + 0.02, wl[1] + 0.005), (0.10, 0.285), WHEEL)
    note(top, 0.10, 0.225, f"radius {s['wheel_r']:g} m, {s['wheel_sep']:g} m apart", va='center')
    label(top, f"RGB-D camera  /camera/...\n{s['cam_hfov']:.0f}° wide, depth {s['cam_near']:g}–{s['cam_far']:g} m",
          (cam[0] + 0.004, cam[1] - 0.006), (0.22, -0.28), CAMERA)
    label(top, 'IMU  /imu  (above the origin)', (imu[0] - 0.005, imu[1] - 0.005), (-0.33, -0.235), IMU)
    note(top, -0.33, -0.29, 'origin = base_footprint (the x / y arrows);\n/ground_truth = its true pose (scoring only)',
         va='center')

    # ---- side view (from the robot's right side)
    style(side, XL, ZL, 'z (m)  →  up', "Side view (from the robot's right)")
    side.axhspan(ZL[0], 0, color=GRID, zorder=0)
    side.axhline(0, color=MUTED, lw=1.0, zorder=1)
    side.axhline(scan[2], color=LIDAR, lw=1.0, ls='--', zorder=1)
    shade(side, robot, 'side')
    vhalf, L = math.radians(s['cam_vfov'] / 2), 0.40
    floor_hit = cam[0] + cam[2] / math.tan(vhalf)
    wedge = [cam[[0, 2]], (cam[0] + L, cam[2] + L * math.tan(vhalf)), (cam[0] + L, 0.0), (floor_hit, 0.0)]
    side.add_patch(Polygon(wedge, closed=True, fc=CAMERA, ec=CAMERA, alpha=0.13, zorder=1))
    side.plot([cam[0], cam[0] + L], [cam[2], cam[2] + L * math.tan(vhalf)], color=CAMERA, lw=1.0, zorder=1)
    side.plot([cam[0], floor_hit], [cam[2], 0], color=CAMERA, lw=1.0, zorder=1)
    side.plot(cam[0], cam[2], 'o', color=CAMERA, ms=5, zorder=7)
    side.plot(imu[0], imu[2], 's', color=IMU, ms=7, zorder=7)
    side.plot(scan[0], scan[2], '+', color=INK, ms=7, mew=1.2, zorder=7)
    side.annotate('', xy=(0.11, 0), xytext=(0, 0), arrowprops=dict(arrowstyle='-|>', color=INK, lw=1.3), zorder=7)
    side.annotate('', xy=(0, 0.11), xytext=(0, 0), arrowprops=dict(arrowstyle='-|>', color=INK, lw=1.3), zorder=7)

    label(side, f'lidar  {scan[2]:.3f} m\ndashed line = scan plane:\nsees only what crosses it',
          (scan[0] - 0.03, scan[2] + 0.01), (-0.33, 0.245), LIDAR)
    label(side, f"camera  {cam[2]:.3f} m  ({s['cam_hfov']:.0f}° × {s['cam_vfov']:.0f}°)", (cam[0], cam[2] + 0.004),
          (0.02, 0.285), CAMERA)
    side.plot([floor_hit, floor_hit], [-0.006, 0.0], color=CAMERA, lw=1.2, zorder=3)
    side.text(floor_hit - 0.006, -0.016, f'camera sees the floor from {floor_hit - cam[0]:.2f} m ahead',
              fontsize=8.5, color=INK2, va='center', ha='right', zorder=8)
    side.text(-0.01, -0.016, 'base_footprint (origin)', fontsize=8.5, color=INK2, va='center', ha='right', zorder=8)
    label(side, f'IMU  {imu[2]:.3f} m', (imu[0] - 0.005, imu[2]), (-0.33, 0.098), IMU)
    label(side, f'wheel axle  {wr[2]:.3f} m', (wr[0] - 0.03, wr[2]), (-0.33, 0.040), WHEEL)

    # ---- sensor table
    tab.axis('off')
    tab.set_title('What each sensor publishes', loc='left', fontsize=12, fontweight='bold', color=INK)
    p = lambda v: '0' if abs(v) < 5e-4 else f'{v:.3f}'
    rows = [
        (LIDAR, '2D lidar', '/scan\nframe base_scan', f"{s['lidar_rate']:g} Hz",
         f'{p(scan[0])}, {p(scan[1])}, {p(scan[2])}',
         f"{s['lidar_samples']} beams, 1° apart,\n{s['lidar_min']:g}–{s['lidar_max']:g} m (as the real LDS-01)"),
        (IMU, 'IMU', '/imu\nframe imu_link', f"{s['imu_rate']:g} Hz", f'{p(imu[0])}, {p(imu[1])}, {p(imu[2])}',
         'gyroscope + accelerometer'),
        (CAMERA, 'RGB-D camera', '/camera/image_raw  (colour)\n/camera/depth/image_raw  (metres)\n'
         'frame camera_rgb_optical_frame', f"{s['cam_rate']:g} Hz", f'{p(cam[0])}, {p(cam[1])}, {p(cam[2])}',
         f"{s['cam_w']}×{s['cam_h']}, {s['cam_hfov']:.0f}° × {s['cam_vfov']:.0f}°\ndepth {s['cam_near']:g}–"
         f"{s['cam_far']:g} m"),
        (WHEEL, 'Wheel odometry', '/odom\nodom → base_footprint', f"{s['odom_rate']:g} Hz",
         f'{p(wl[0])}, ±{abs(wl[1]):.3f}, {p(wl[2])}\n(each wheel)', 'from wheel rotation\n(Gazebo DiffDrive)'),
        (GT, 'Ground truth', '/ground_truth\nworld → base_footprint', f"{s['gt_rate']:g} Hz", '0, 0, 0',
         'true pose (sim only)\nused only for scoring'),
    ]
    cols = [0.0, 0.18, 0.49, 0.555, 0.76]
    heads = ['Sensor', 'Topic · frame', 'Rate', 'x, y, z (m)', 'What it gives']
    ax_h = tab.get_position().height * fig.get_figheight()
    line = (9.0 * 1.38 / 72) / ax_h                   # one text line in axes units
    y = 0.98
    for x, h in zip(cols, heads):
        tab.text(x, y, h, transform=tab.transAxes, fontsize=9, fontweight='bold', color=INK2, va='top')
    y -= line * 1.25
    tab.plot([0, 1], [y, y], transform=tab.transAxes, color=MUTED, lw=0.8, clip_on=False)
    for color, *cells in rows:
        y -= line * 0.45
        tab.add_patch(Rectangle((0.0, y - 0.62 * line), 0.012, 0.5 * line, transform=tab.transAxes, fc=color,
                                ec=color, clip_on=False))
        for i, (x, text) in enumerate(zip(cols, cells)):
            tab.text(x + (0.02 if i == 0 else 0), y, text, transform=tab.transAxes, va='top',
                     fontsize=8.3 if i in (1, 3) else 9, color=color if i == 0 else INK,
                     fontweight='bold' if i == 0 else 'normal', family='monospace' if i in (1, 3) else 'sans-serif')
        n = max(c.count('\n') + 1 for c in cells)
        y -= line * n + line * 0.35
        tab.plot([0, 1], [y, y], transform=tab.transAxes, color=GRID, lw=0.8, clip_on=False)

    # ---- which config uses which sensor
    cfg.axis('off')
    cfg.set_title('Which sensors each config uses', loc='left', fontsize=12, fontweight='bold', color=INK)
    configs = [  # config, conditions, lidar, wheel, imu, camera, odometry into SLAM, SLAM
        ('A', '1 / 2', 1, 1, 0, 0, 'raw wheel odometry', 'slam_toolbox'),
        ('B', '3 / 4', 1, 0, 0, 0, 'lidar odometry (scan matching)', 'slam_toolbox'),
        ('C', '5 / 6', 0, 0, 0, 1, 'visual odometry', 'RTAB-Map'),
        ('D', '7 / 8', 1, 1, 1, 0, 'EKF: wheel + IMU', 'slam_toolbox'),
        ('E', '9 / 10', 0, 0, 1, 1, 'EKF: visual odometry + IMU', 'RTAB-Map'),
        ('F (Level 3)', '11 / 12', 1, 1, 1, 1, 'EKF: wheel + IMU + visual odometry', 'slam_toolbox'),
    ]
    cx = [0.0, 0.13, 0.235, 0.305, 0.375, 0.445, 0.53, 0.86]
    heads = ['Config', 'Conditions\nstatic / dyn.', 'Lidar', 'Wheels', 'IMU', 'Camera', 'Odometry fed to SLAM', 'SLAM']
    sens_col = [LIDAR, WHEEL, IMU, CAMERA]
    ax_h = cfg.get_position().height * fig.get_figheight()
    line = (9.0 * 1.38 / 72) / ax_h
    y = 0.97
    for i, (x, h) in enumerate(zip(cx, heads)):
        cfg.text(x + (0.03 if 2 <= i <= 5 else 0), y, h, transform=cfg.transAxes, fontsize=9, fontweight='bold',
                 color=sens_col[i - 2] if 2 <= i <= 5 else INK2, va='top', ha='center' if 2 <= i <= 5 else 'left')
    y -= line * 2.2
    cfg.plot([0, 1], [y, y], transform=cfg.transAxes, color=MUTED, lw=0.8)
    for name, cond, *rest in configs:
        flags, odo, slam = rest[:4], rest[4], rest[5]
        y -= line * 1.15
        cfg.text(cx[0], y, name, transform=cfg.transAxes, fontsize=9.5, fontweight='bold', color=INK, va='center')
        cfg.text(cx[1], y, cond, transform=cfg.transAxes, fontsize=9, color=INK2, va='center')
        for k, on in enumerate(flags):
            cfg.plot(cx[2 + k] + 0.03, y, 'o', transform=cfg.transAxes, ms=9 if on else 5,
                     color=sens_col[k] if on else GRID, zorder=3)
        cfg.text(cx[6], y, odo, transform=cfg.transAxes, fontsize=9, color=INK, va='center')
        cfg.text(cx[7], y, slam, transform=cfg.transAxes, fontsize=9, color=INK, va='center')
    note(cfg, 0.0, y - line * 1.4, 'Odd condition = static lab, even = dynamic lab (3 moving cylinders). '
         'slam_toolbox = lidar SLAM, RTAB-Map = camera SLAM.', transform=cfg.transAxes, va='top')

    # ---- frame tree
    tf.axis('off')
    tf.set_xlim(0, 1)
    tf.set_ylim(0, 1)
    tf.set_title('Coordinate frames (TF tree) and who publishes them', loc='left', fontsize=12, fontweight='bold',
                 color=INK)

    def box(x, y, text, color=INK2):
        return tf.text(x, y, text, ha='center', va='center', fontsize=8.8, family='monospace', color=INK, zorder=3,
                       bbox=dict(boxstyle='round,pad=0.35', fc=SURFACE, ec=color, lw=1.4 if color != INK2 else 1.0))

    def arrow(src, dst, start, end, color=MUTED, ls='-'):
        # start / end: point on the box, as a fraction of it, e.g. (0.5, 0) = middle of its bottom edge
        tf.annotate('', xy=end, xycoords=dst, xytext=start, textcoords=src, zorder=2,
                    arrowprops=dict(arrowstyle='-|>', color=color, lw=1.1, ls=ls, shrinkA=4, shrinkB=4))

    def say(x, y, text, ha='center'):
        tf.text(x, y, text, ha=ha, va='center', fontsize=8.2, color=INK2, zorder=4)

    right, left, below, above = (1, 0.5), (0, 0.5), (0.5, 0), (0.5, 1)
    yr = 0.84
    b_map, b_odom = box(0.06, yr, 'map'), box(0.33, yr, 'odom')
    b_foot, b_world = box(0.64, yr, 'base_footprint'), box(0.93, yr, 'world', GT)
    arrow(b_map, b_odom, right, left)
    say(0.195, yr + 0.08, 'SLAM')
    arrow(b_odom, b_foot, right, left)
    say(0.485, yr + 0.105, "the config's odometry\n(wheels / lidar / visual / EKF)")
    arrow(b_world, b_foot, left, right, color=GT, ls='--')
    say(0.86, yr + 0.105, '/ground_truth\n(scoring only)')
    b_link = box(0.64, 0.58, 'base_link')
    arrow(b_foot, b_link, below, above)
    say(0.66, 0.71, 'fixed, from the model file\n(robot_state_publisher)', ha='left')
    yc = 0.33
    kids = [box(0.10, yc, 'base_scan', LIDAR), box(0.33, yc, 'imu_link', IMU), box(0.60, yc, 'camera_link', CAMERA),
            box(0.88, yc, 'wheel_left_link\nwheel_right_link', WHEEL)]
    for k in kids:
        arrow(b_link, k, below, above)
    b_rgb = box(0.60, 0.08, 'camera_rgb_frame → camera_rgb_optical_frame', CAMERA)
    arrow(kids[2], b_rgb, below, above)
    note(tf, 0.88, 0.17, 'turn with /joint_states', ha='center', va='center')

    fig.savefig(out_png, facecolor=SURFACE)
    print(f'wrote {out_png}')


if __name__ == '__main__':
    main(Path(sys.argv[1]) if len(sys.argv) > 1 else OUT)
