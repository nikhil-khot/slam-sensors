#!/usr/bin/env python3
"""The two Level 3 worlds (Stage 6.2), described as changes to tools/lab_layout.py.

  ~/.venvs/slam-eval/bin/python Code/tb3_slam_sim/tools/level3_worlds.py

random    lab_random.sdf: the lab with the same 3 moving obstacles as lab_dynamic (same bodies), but they wander: each walks
          straight to a random point, at a random speed (0.15-0.35 m/s, mean 0.25 = the circles' speed), waits up to 2 s, and
          picks the next point. Same room and robot route as lab_static / lab_dynamic, so only the motion differs.
corridor  corridor.sdf: a 20 m x 2 m corridor with something to see only near its ends. In between, the lidar (3.5 m reach)
          sees two parallel walls, so a scan can't tell how far along the corridor the robot is. Route: to the far
          end and back (35 m). No posters: for the lidar configs (A, B, D).

The random paths are drawn here, once, from a fixed seed, as timed points (config/random_movers.yaml) that
scripts/random_movers.py follows during the recording. So they are checked before anything moves: each path keeps clear of walls and
furniture, of the other obstacles, and of the robot, whose position is known at every moment (the route follower's
drive is simulated here). The obstacles may cross the robot's route, but only where the robot isn't.

Writes worlds/lab_random.sdf, worlds/corridor.sdf, config/random_movers.yaml, config/corridor_route.yaml and the floor plans
docs/lab_random_plan.png + docs/corridor_plan.png. layout(world) is also the true map for Code/evaluation/map_metrics.py.
"""
import importlib.util
import math
import random
from pathlib import Path

HERE = Path(__file__).resolve().parent
PKG = HERE.parent

# ---- random obstacles
SEED = 5550
SPEED = (0.15, 0.35)         # m/s
PAUSE = (0.0, 2.0)           # s at each point
STEP = (0.8, 4.0)            # m, length of one walk
DURATION = 215.0             # s after the robot's first ground-truth message (the route takes ~197 s)
GAP_STATIC = 0.10            # m between an obstacle's edge and walls / furniture
GAP_ROBOT = 0.25             # m between an obstacle's edge and the robot's edge, also if the robot is 1.5 s early or late
GAP_MOVER = 0.10             # m between two obstacles
ROBOT_TIME_TOL = 1.5         # s
DT = 0.1                     # s between the checked positions
START_DELAY = 5.0            # s, record.launch.py's start_delay


def _load_lab():
    """A fresh copy of lab_layout.py: its functions read the module's own values, so a world = a copy with other values."""
    spec = importlib.util.spec_from_file_location("lab_layout", HERE / "lab_layout.py")
    lay = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(lay)
    return lay


def layout(world):
    """The layout module of a world: static, dynamic (the lab itself), random or corridor."""
    lay = _load_lab()
    if world == "random":
        lay.PURPOSE = "lab with randomly wandering obstacles (Stage 6.2)"
        lay.MOVERS_NOTE = ("obstacles wandering at random, driven by\n  scripts/random_movers.py along "
                           "config/random_movers.yaml")
        lay.GENERATOR = "tools/level3_worlds.py"
        lay._mover_model = lambda name, spec: _driven_mover_model(lay, name, spec)
    elif world == "corridor":
        lay.PURPOSE = "corridor with almost nothing to see between its ends (Stage 6.2)"
        lay.GENERATOR = "tools/level3_worlds.py"
        lay.ROOM_W, lay.ROOM_H = 20.0, 2.0
        lay.BOXES = {
            "Cabinet W": (1.60, 0.00, 2.20, 0.35, 1.00),
            "Locker W": (0.00, 1.55, 0.45, 2.00, 1.80),
            "Crate E": (17.80, 1.70, 18.40, 2.00, 0.60),
            "Shelf E": (19.60, 0.00, 20.00, 0.70, 1.80),
        }
        lay.CYLINDERS, lay.POSTERS, lay.MOVERS = {}, [], {}
        lay.START = (1.2, 1.0, 0.0)
        lay.ROUTE = [(1.2, 1.0), (18.8, 1.0), (1.2, 1.0)]
    elif world not in ("static", "dynamic"):
        raise ValueError(f"unknown world {world}")
    return lay


def _driven_mover_model(lay, name, spec):
    """Same body as in lab_dynamic, without its own motion: it waits for velocity commands and reports its true position."""
    r, h = spec[5], spec[6]
    x, y = random_paths()[name][0][1:]
    m, slug = 40.0, lay._slug(name)
    ixx, izz = m * (3 * r ** 2 + h ** 2) / 12, m * r ** 2 / 2
    geom = f"<cylinder><radius>{r:.3f}</radius><length>{h:.3f}</length></cylinder>"
    rgb = lay.MOVER_RGB["Cart" if name.startswith("Cart") else "Walker"]
    return (f'    <model name="{slug}">\n'
            f'      <pose>{x:.3f} {y:.3f} {h / 2 + 0.002:.3f} 0 0 0</pose>\n'
            f'      <link name="link">\n        <gravity>false</gravity>\n'
            f'        <inertial><mass>{m:g}</mass><inertia><ixx>{ixx:.4f}</ixx><iyy>{ixx:.4f}</iyy><izz>{izz:.4f}</izz>'
            f'<ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>\n'
            f'        <collision name="c"><geometry>{geom}</geometry></collision>\n'
            f'        <visual name="v"><geometry>{geom}</geometry>{lay._material(rgb)}</visual>\n'
            f'      </link>\n'
            f'      <plugin filename="ignition-gazebo-velocity-control-system" name="ignition::gazebo::systems::VelocityControl"/>\n'
            f'      <plugin filename="ignition-gazebo-odometry-publisher-system" name="ignition::gazebo::systems::OdometryPublisher">\n'
            f'        <odom_frame>world</odom_frame>\n        <robot_base_frame>link</robot_base_frame>\n'
            f'        <odom_publish_frequency>20</odom_publish_frequency>\n'
            f'        <odom_topic>/mover/{slug}</odom_topic>\n        <tf_topic>/gz_only/mover_tf</tf_topic>\n'
            f'      </plugin>\n    </model>\n')


# ----------------------------------------------------------------------------- the robot's drive (for the checks)
def robot_drive(lay, dt=0.02):
    """[(t, x, y, yaw)] of the route, t from the first ground-truth message: route_follower.py's steering on a perfect robot."""
    wrap = lambda a: (a + math.pi) % (2 * math.pi) - math.pi
    clamp = lambda v, lim: max(-lim, min(lim, v))
    x, y, yaw = lay.START
    t, out = 0.0, []
    while t < START_DELAY:
        out.append((t, x, y, yaw))
        t += dt
    for (ax, ay), (bx, by) in zip(lay.ROUTE, lay.ROUTE[1:]):
        length = math.hypot(bx - ax, by - ay)
        ux, uy = (bx - ax) / length, (by - ay) / length
        heading, turning = math.atan2(uy, ux), True
        while True:
            v = w = 0.0
            err = wrap(heading - yaw)
            if turning and abs(err) < 0.005:
                turning = False
            if turning:
                w = clamp(2.0 * err, lay.TURN_RATE)
                w = math.copysign(max(abs(w), 0.05), w)
            else:
                left = length - ((x - ax) * ux + (y - ay) * uy)
                if left <= 0.002:
                    break
                cross = -(x - ax) * uy + (y - ay) * ux
                v, w = min(lay.ROUTE_SPEED, max(0.02, left)), clamp(1.5 * err - 3.0 * cross, lay.TURN_RATE)
            out.append((t, x, y, yaw))
            x, y, yaw = x + v * math.cos(yaw) * dt, y + v * math.sin(yaw) * dt, wrap(yaw + w * dt)
            t += dt
    out.append((t, x, y, yaw))
    return out


# ----------------------------------------------------------------------------- random paths
_paths = None


def random_paths():
    """{name: [(t, x, y), ...]}: where each obstacle is at each time; straight and at constant speed in between."""
    global _paths
    if _paths is None:
        _paths = _draw_paths()
    return _paths


def _interp(path, t):
    if t <= path[0][0]:
        return path[0][1:]
    for (t0, x0, y0), (t1, x1, y1) in zip(path, path[1:]):
        if t <= t1:
            f = (t - t0) / (t1 - t0) if t1 > t0 else 1.0
            return x0 + (x1 - x0) * f, y0 + (y1 - y0) * f
    return path[-1][1:]


def _sampled(path):
    """Positions every DT seconds (fast lookup by index)."""
    out, k = [], 0
    for i in range(int(DURATION / DT) + 1):
        t = i * DT
        while k < len(path) - 2 and path[k + 1][0] < t:
            k += 1
        out.append(_interp(path[k:k + 2], t))
    return out


def _draw_paths():
    lay = _load_lab()
    drive = robot_drive(lay)
    n = int(DURATION / DT) + 1
    step = round(DT / 0.02)
    robot = [drive[min(i * step, len(drive) - 1)][1:3] for i in range(n)]
    tol = round(ROBOT_TIME_TOL / DT)

    def gap_static(x, y, r):
        d = [lay._dist_point_box(x, y, b) for b in lay.BOXES.values()]
        d += [math.hypot(x - cx, y - cy) - cr for cx, cy, cr, _ in lay.CYLINDERS.values()]
        return min(d + [x, y, lay.ROOM_W - x, lay.ROOM_H - y]) - r

    rng = random.Random(SEED)
    done = {}                                                        # name: positions every DT
    result = {}
    for name, (cx, cy, pr, _, a0, r, _) in lay.MOVERS.items():
        others = [(pos, lay.MOVERS[o][5]) for o, pos in done.items()]

        def free(i, x, y):
            """Is the obstacle clear of the robot and of the other obstacles at time i * DT?"""
            near = range(max(0, i - tol), min(n, i + tol + 1), 3)
            if any(math.hypot(x - robot[j][0], y - robot[j][1]) < r + lay.ROBOT_RADIUS + GAP_ROBOT for j in near):
                return False
            return all(math.hypot(x - p[i][0], y - p[i][1]) >= r + o + GAP_MOVER for p, o in others)

        for attempt in range(2000):                                  # start over if the obstacle gets cornered
            a = math.radians(a0)
            t, x, y = 0.0, cx + pr * math.cos(a), cy + pr * math.sin(a)      # same start as in lab_dynamic
            path, stuck = [(t, x, y)], False
            while t < DURATION and not stuck:
                for _ in range(60):
                    ang, dist = rng.uniform(-math.pi, math.pi), rng.uniform(*STEP)
                    speed, pause = rng.uniform(*SPEED), rng.uniform(*PAUSE)
                    nx, ny = x + dist * math.cos(ang), y + dist * math.sin(ang)
                    walk = dist / speed
                    k = max(2, int(dist / 0.05))
                    if any(gap_static(x + (nx - x) * j / k, y + (ny - y) * j / k, r) < GAP_STATIC for j in range(k + 1)):
                        continue
                    i0, i1, i2 = int(t / DT), math.ceil((t + walk) / DT), math.ceil((t + walk + pause) / DT)
                    ok = all(free(i, x + (nx - x) * min(1, max(0, (i * DT - t) / walk)),
                                  y + (ny - y) * min(1, max(0, (i * DT - t) / walk)))
                             for i in range(i0, min(i2, n - 1) + 1))
                    if ok:
                        t += walk
                        path.append((t, nx, ny))
                        if pause > 0.05:
                            t += pause
                            path.append((t, nx, ny))
                        x, y = nx, ny
                        break
                else:
                    stuck = True
            if not stuck:
                break
        else:
            raise RuntimeError(f"no path found for {name}")
        result[name], done[name] = path, _sampled(path)
    return result


def check_paths():
    """Per obstacle: smallest gap to robot / static objects / other obstacles, share of time moving, mean speed, and how
    often it is within the lidar's reach of the robot."""
    lay = _load_lab()
    drive = robot_drive(lay)
    robot = [drive[min(i * 5, len(drive) - 1)][1:3] for i in range(int(DURATION / DT) + 1)]
    t_end = drive[-1][0]
    pos = {k: _sampled(p) for k, p in random_paths().items()}
    for name, path in random_paths().items():
        r = lay.MOVERS[name][5]
        p = pos[name]
        to_robot = [math.hypot(a[0] - b[0], a[1] - b[1]) - r - lay.ROBOT_RADIUS for a, b in zip(p, robot)]
        static = min(min([lay._dist_point_box(x, y, b) for b in lay.BOXES.values()]
                         + [math.hypot(x - cx, y - cy) - cr for cx, cy, cr, _ in lay.CYLINDERS.values()]
                         + [x, y, lay.ROOM_W - x, lay.ROOM_H - y]) - r for x, y in p)
        other = min(math.hypot(a[0] - b[0], a[1] - b[1]) - r - lay.MOVERS[o][5]
                    for o in pos if o != name for a, b in zip(p, pos[o]))
        steps = [math.hypot(b[0] - a[0], b[1] - a[1]) / DT for a, b in zip(p, p[1:])]
        k = int(t_end / DT)
        yield {'name': name, 'robot': min(to_robot), 'static': static, 'other': other,
               'moving': sum(s > 0.01 for s in steps[:k]) / k, 'length': sum(steps[:k]) * DT,
               'near': sum(d < lay.LIDAR_RANGE for d in to_robot[:k]) / k}


def write_paths_yaml(out):
    lay = _load_lab()
    lines = ["# GENERATED by tools/level3_worlds.py (fixed seed); don't edit by hand. Followed by scripts/random_movers.py.",
             "# Per obstacle: [t, x, y]; t = seconds after the robot's first ground-truth message, straight lines in between."]
    for name, path in random_paths().items():
        pts = ", ".join(f"[{t:.2f}, {x:.3f}, {y:.3f}]" for t, x, y in path)
        lines.append(f"{lay._slug(name)}: [{pts}]")
    out.write_text("\n".join(lines) + "\n")


# ----------------------------------------------------------------------------- floor plans
def draw_plan(world, out_png):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle, Rectangle
    lay = layout(world)
    wide = world == "corridor"
    fig, ax = plt.subplots(figsize=(13, 2.9) if wide else (9, 8.2), dpi=130)
    t = lay.WALL_T
    for x, y, w, h in [(-t, -t, lay.ROOM_W + 2 * t, t), (-t, lay.ROOM_H, lay.ROOM_W + 2 * t, t),
                       (-t, 0, t, lay.ROOM_H), (lay.ROOM_W, 0, t, lay.ROOM_H)]:
        ax.add_patch(Rectangle((x, y), w, h, fc=lay.WALL_GRAY))
    for name, (x0, y0, x1, y1, _) in lay.BOXES.items():
        ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fc=lay.FURN_FILL, ec=lay.FURN_EDGE))
    for cx, cy, r, _ in lay.CYLINDERS.values():
        ax.add_patch(Circle((cx, cy), r, fc=lay.FURN_FILL, ec=lay.FURN_EDGE))
    rx, ry = zip(*lay.ROUTE)
    if world == "random":
        colors = (lay.VIOLET, lay.ORANGE, lay.AQUA)
        for (name, path), col in zip(random_paths().items(), colors):
            ax.plot([p[1] for p in path], [p[2] for p in path], color=col, lw=1.2, alpha=0.8, label=f"{name}: random path")
            ax.add_patch(Circle(path[0][1:], lay.MOVERS[name][5], fc=col, ec="none", alpha=0.8))
        title = "lab_random: same room and route as lab_dynamic, the 3 obstacles wander at random"
    else:
        ax.axvspan(2.2 + lay.LIDAR_RANGE, 17.8 - lay.LIDAR_RANGE, color=lay.ORANGE, alpha=0.12,
                   label="the lidar (3.5 m reach) sees only the two side walls here")
        title = "corridor: 20 m x 2 m, something to see only near the ends; route to the far end and back (35 m)"
    ax.plot(rx, ry, color=lay.BLUE, lw=2, label="robot route")
    ax.plot(*lay.START[:2], "o", ms=8, mfc="white", mec=lay.INK, mew=2, label="start / finish")
    ax.set_xlim(-0.4, lay.ROOM_W + 0.4)
    ax.set_ylim(-0.4, lay.ROOM_H + 0.4)
    ax.set_aspect("equal")
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_title(title, loc="left", fontsize=11)
    ax.legend(loc="upper left", bbox_to_anchor=(0, -0.28 if wide else -0.07), ncol=4, frameon=False, fontsize=9)
    fig.savefig(out_png, facecolor="white", bbox_inches="tight")
    plt.close(fig)


if __name__ == "__main__":
    lay = layout("corridor")
    print(f"corridor: route {lay.route_length():.1f} m, {robot_drive(lay)[-1][0]:.0f} s")
    for k, d in sorted(lay.check_layout()[0].items(), key=lambda kv: kv[1]):
        print(f"  {k:<10} gap to the robot's edge {d - lay.ROBOT_RADIUS:4.2f} m  {'OK' if d - lay.ROBOT_RADIUS >= 0.3 else 'TIGHT'}")
    lay.write_sdf(PKG / "worlds" / "corridor.sdf", "corridor")
    lay.write_route_yaml(PKG / "config" / "corridor_route.yaml")
    draw_plan("corridor", PKG / "docs" / "corridor_plan.png")

    print("random obstacles: smallest gap to robot / furniture or wall / another obstacle; moving; distance; in lidar reach")
    for c in check_paths():
        print(f"  {c['name']:<9} {c['robot']:.2f} / {c['static']:.2f} / {c['other']:.2f} m   {c['moving'] * 100:.0f} %   "
              f"{c['length']:.0f} m   {c['near'] * 100:.0f} % of the drive")
    layout("random").write_sdf(PKG / "worlds" / "lab_random.sdf", "lab_random")
    write_paths_yaml(PKG / "config" / "random_movers.yaml")
    draw_plan("random", PKG / "docs" / "lab_random_plan.png")
    print("wrote worlds/lab_random.sdf, worlds/corridor.sdf, config/random_movers.yaml, config/corridor_route.yaml, docs/*_plan.png")
