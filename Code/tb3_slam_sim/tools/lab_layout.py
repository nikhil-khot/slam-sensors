#!/usr/bin/env python3
"""Lab world layout -- single source of truth (Stage 1.1).

One description of the lab (walls, furniture, posters, route) that everything else is made from:
  now:    a top-down floor plan for review          -> Code/tb3_slam_sim/docs/lab_floor_plan.png
  later:  worlds/lab_static.sdf + lab_dynamic.sdf (Gazebo) and the ground-truth grid for map accuracy
The Level 3 worlds (lab_random, corridor) are variations of it: tools/level3_worlds.py.

Coordinates: metres, origin at the room's south-west inner corner, x east, y north.
Furniture is modelled as solid blocks so the lidar (0.13 m above the floor) sees it. Posters sit in the
0.1-0.9 m band: the camera is 0.10 m high with a 60 x 47 deg view, so from 1.5 m it sees a wall up to ~0.75 m.

Run with the team venv (has matplotlib):
  ~/.venvs/slam-eval/bin/python Code/tb3_slam_sim/tools/lab_layout.py
"""
import math
from pathlib import Path

ROOM_W, ROOM_H = 10.0, 8.0      # inner size (m)
WALL_T, WALL_H = 0.15, 2.5      # wall thickness / height (m)
LIDAR_RANGE = 3.5               # m (LDS-01, matches the robot model)
ROBOT_RADIUS = 0.21             # m, half-diagonal of the Waffle footprint

# name: (x0, y0, x1, y1, height_m)
BOXES = {
    "Lab bench":    (3.50, 3.60, 6.50, 4.40, 0.90),
    "Bench (L)":    (6.50, 3.60, 7.30, 5.40, 0.90),
    "Shelves":      (0.00, 0.80, 0.45, 2.60, 1.80),
    "Partition":    (0.00, 5.00, 0.90, 5.15, 2.00),
    "Cabinet":      (4.20, 0.00, 5.40, 0.60, 1.00),
    "Crate":        (9.35, 4.20, 9.95, 4.80, 0.60),
    "Desk":         (8.80, 7.20, 10.0, 8.00, 0.75),
    "Bookshelf":    (2.50, 7.55, 4.50, 8.00, 1.80),
}
# name: (cx, cy, radius, height_m)
CYLINDERS = {
    "Pillar": (8.60, 0.90, 0.25, WALL_H),
    "Barrel": (1.00, 7.00, 0.30, 0.90),
}
# Poster / texture panels on inner faces: (x0, y0, x1, y1), 0.1-0.9 m high
POSTERS = [
    # south wall (y = 0)
    (1.0, 0.0, 1.8, 0.0), (2.6, 0.0, 3.4, 0.0), (6.2, 0.0, 7.0, 0.0), (7.6, 0.0, 8.2, 0.0),
    # east wall (x = 10)
    (10.0, 1.2, 10.0, 2.0), (10.0, 2.8, 10.0, 3.6), (10.0, 5.4, 10.0, 6.2),
    # north wall (y = 8)
    (1.6, 8.0, 2.3, 8.0), (5.0, 8.0, 5.8, 8.0), (6.4, 8.0, 7.2, 8.0), (7.8, 8.0, 8.6, 8.0),
    # west wall (x = 0)
    (0.0, 3.2, 0.0, 4.0), (0.0, 6.0, 0.0, 6.8),
    # island faces the route passes
    (4.0, 3.6, 4.8, 3.6), (5.4, 3.6, 6.2, 3.6), (7.3, 4.0, 7.3, 4.8), (4.0, 4.4, 4.8, 4.4),
]
# Moving obstacles -- lab_dynamic only. Each circles at a constant speed (Gazebo VelocityControl with an initial
# velocity), so its position is a fixed function of simulation time: the same in every run, no extra node.
# name: (centre x, centre y, path radius, speed m/s, start angle deg, body radius, height)
MOVERS = {
    "Walker S": (6.60, 0.95, 0.30, 0.25, 0, 0.20, 1.70),     # south of the route, in front of the south-wall posters
    "Walker W": (2.85, 4.00, 0.30, 0.25, 90, 0.20, 1.70),    # inside the loop, west of the lab bench
    "Cart N":   (5.00, 5.30, 0.35, 0.25, 180, 0.22, 1.00),   # inside the loop, north of the lab bench
}
# Counter-clockwise loop around the island, back to the start for loop closure
START = (1.8, 2.0, 0.0)         # x, y, yaw (rad)
ROUTE = [(1.8, 2.0), (8.6, 2.0), (8.6, 6.4), (1.8, 6.4), (1.8, 2.0)]
ROUTE_SPEED = 0.13              # m/s -> ~3 min loop

# ----------------------------------------------------------------------------- geometry checks


def _dist_point_box(px, py, b):
    x0, y0, x1, y1 = b[:4]
    dx = max(x0 - px, 0.0, px - x1)
    dy = max(y0 - py, 0.0, py - y1)
    return math.hypot(dx, dy)


def _route_samples(step=0.05):
    pts = []
    for (ax, ay), (bx, by) in zip(ROUTE, ROUTE[1:]):
        n = max(1, int(math.hypot(bx - ax, by - ay) / step))
        pts += [(ax + (bx - ax) * i / n, ay + (by - ay) * i / n) for i in range(n)]
    return pts


def route_length():
    return sum(math.hypot(bx - ax, by - ay) for (ax, ay), (bx, by) in zip(ROUTE, ROUTE[1:]))


def check_layout():
    """Clearance from the route to every obstacle and wall; nearest surface along the route."""
    worst = {}
    nearest_surface = 0.0
    for px, py in _route_samples():
        dists = {}
        for name, b in BOXES.items():
            dists[name] = _dist_point_box(px, py, b)
        for name, (cx, cy, r, _) in CYLINDERS.items():
            dists[name] = math.hypot(px - cx, py - cy) - r
        dists["walls"] = min(px, py, ROOM_W - px, ROOM_H - py)
        for k, d in dists.items():
            worst[k] = min(worst.get(k, 1e9), d)
        nearest_surface = max(nearest_surface, min(dists.values()))
    return worst, nearest_surface


def check_movers():
    """For each moving obstacle: smallest gap (m) to the robot's edge anywhere on the route, and to furniture/walls."""
    route = _route_samples()
    out = {}
    for name, (cx, cy, pr, _, _, br, _) in MOVERS.items():
        sweep = pr + br                               # everything the obstacle's body ever covers
        to_robot = min(math.hypot(px - cx, py - cy) for px, py in route) - sweep - ROBOT_RADIUS
        statics = [_dist_point_box(cx, cy, b) for b in BOXES.values()]
        statics += [math.hypot(cx - x, cy - y) - r for x, y, r, _ in CYLINDERS.values()]
        statics.append(min(cx, cy, ROOM_W - cx, ROOM_H - cy))
        out[name] = (to_robot, min(statics) - sweep, 2 * math.pi * pr / MOVERS[name][3])
    return out


# ----------------------------------------------------------------------------- floor plan

# Reference palette (dataviz skill, light mode): route = slot 1 blue, posters = slot 2 orange,
# lidar range = slot 3 aqua. Furniture and walls are neutral, text is ink.
SURFACE, INK, INK2 = "#fcfcfb", "#0b0b0b", "#52514e"
BLUE, ORANGE, AQUA, VIOLET = "#2a78d6", "#eb6834", "#1baf7a", "#7c5cd6"
WALL_GRAY, FURN_FILL, FURN_EDGE, GRID = "#52514e", "#d9d8d3", "#8a8984", "#e6e5e1"


def draw_floor_plan(out_png):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle, Circle, FancyArrowPatch
    from matplotlib.lines import Line2D

    fig, ax = plt.subplots(figsize=(11, 9), dpi=130)
    fig.patch.set_facecolor(SURFACE)
    ax.set_facecolor(SURFACE)

    # 1 m grid, recessive
    ax.set_xticks(range(0, 11)); ax.set_yticks(range(0, 9))
    ax.grid(color=GRID, linewidth=0.8, zorder=0)
    ax.tick_params(colors=INK2, labelsize=9, length=0)
    for s in ax.spines.values():
        s.set_visible(False)

    # walls (outside the inner faces)
    t = WALL_T
    for x, y, w, h in [(-t, -t, ROOM_W + 2 * t, t), (-t, ROOM_H, ROOM_W + 2 * t, t),
                       (-t, 0, t, ROOM_H), (ROOM_W, 0, t, ROOM_H)]:
        ax.add_patch(Rectangle((x, y), w, h, facecolor=WALL_GRAY, edgecolor="none", zorder=3))

    # furniture
    for name, (x0, y0, x1, y1, h) in BOXES.items():
        ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, facecolor=FURN_FILL, edgecolor=FURN_EDGE,
                               linewidth=1.0, hatch="////" if name == "Partition" else None, zorder=2))
    for name, (cx, cy, r, h) in CYLINDERS.items():
        ax.add_patch(Circle((cx, cy), r, facecolor=FURN_FILL, edgecolor=FURN_EDGE, linewidth=1.0, zorder=2))

    # selective direct labels (ink, never the series colour)
    label_at = {
        "Lab bench": (5.0, 4.0), "Bench (L)": (7.4, 5.1, "left"), "Shelves": (0.62, 1.7, "left"),
        "Partition": (1.0, 5.32, "left"), "Cabinet": (4.8, 0.78), "Crate": (9.65, 4.98),
        "Desk": (9.4, 7.6), "Bookshelf": (3.5, 7.37), "Pillar": (8.6, 0.42), "Barrel": (1.0, 7.48),
    }
    for name, spec in label_at.items():
        x, y = spec[0], spec[1]
        ha = spec[2] if len(spec) > 2 else "center"
        ax.text(x, y, name, ha=ha, va="center", fontsize=8.5, color=INK2, zorder=6)

    # posters / textured panels on wall and island faces
    for x0, y0, x1, y1 in POSTERS:
        ax.plot([x0, x1], [y0, y1], color=ORANGE, linewidth=5, solid_capstyle="butt", zorder=4)

    # moving obstacles (lab_dynamic only): circular path + body at its start position
    for name, (cx, cy, pr, v, a0, br, h) in MOVERS.items():
        ax.add_patch(Circle((cx, cy), pr, fill=False, edgecolor=VIOLET, linewidth=1.5, linestyle=(0, (3, 2)), zorder=4))
        bx, by = cx + pr * math.cos(math.radians(a0)), cy + pr * math.sin(math.radians(a0))
        ax.add_patch(Circle((bx, by), br, facecolor=VIOLET, edgecolor="none", alpha=0.85, zorder=4))
        ax.text(cx, cy - pr - br - 0.12, name, ha="center", va="top", fontsize=8.5, color=INK2, zorder=6)

    # route + direction arrows
    rx, ry = zip(*ROUTE)
    ax.plot(rx, ry, color=BLUE, linewidth=2, zorder=5)
    for (ax0, ay0), (bx, by) in zip(ROUTE, ROUTE[1:]):
        mx, my = (ax0 + bx) / 2, (ay0 + by) / 2
        dx, dy = (bx - ax0), (by - ay0)
        n = math.hypot(dx, dy)
        ax.add_patch(FancyArrowPatch((mx - 0.25 * dx / n, my - 0.25 * dy / n),
                                     (mx + 0.25 * dx / n, my + 0.25 * dy / n),
                                     arrowstyle="-|>", mutation_scale=16, color=BLUE, zorder=5))

    # start pose
    sx, sy, syaw = START
    ax.plot(sx, sy, marker="o", markersize=9, markerfacecolor=SURFACE, markeredgecolor=INK,
            markeredgewidth=2, zorder=7)
    ax.annotate("Start / finish", (sx, sy), xytext=(sx + 0.15, sy - 0.45), fontsize=9, color=INK, zorder=7)

    # lidar reach from one point on the route
    lx, ly = 3.4, 2.0
    reach = Circle((lx, ly), LIDAR_RANGE, fill=False, edgecolor=AQUA, linewidth=1.5,
                   linestyle=(0, (5, 4)), zorder=1)
    ax.add_patch(reach)
    room = Rectangle((0, 0), ROOM_W, ROOM_H, transform=ax.transData)
    reach.set_clip_path(room)  # walls block the lidar
    ax.plot(lx, ly, marker="o", markersize=5, color=AQUA, zorder=6)

    ax.set_xlim(-0.6, ROOM_W + 0.6)
    ax.set_ylim(-0.6, ROOM_H + 0.6)
    ax.set_aspect("equal")
    ax.set_xlabel("x (m)", color=INK2, fontsize=10)
    ax.set_ylabel("y (m)", color=INK2, fontsize=10)

    L = route_length()
    ax.set_title("lab_static / lab_dynamic — floor plan", loc="left", fontsize=14, color=INK, pad=26)
    ax.text(0.0, 1.015, f"{ROOM_W:.0f} × {ROOM_H:.0f} m room · route {L:.1f} m counter-clockwise "
            f"≈ {L / ROUTE_SPEED / 60:.1f} min at {ROUTE_SPEED} m/s · lab_dynamic = same layout + {len(MOVERS)} moving obstacles",
            transform=ax.transAxes, fontsize=9.5, color=INK2)

    handles = [
        Line2D([], [], color=WALL_GRAY, linewidth=6, label="Walls (2.5 m high)"),
        Rectangle((0, 0), 1, 1, facecolor=FURN_FILL, edgecolor=FURN_EDGE, label="Furniture (solid, lidar sees it)"),
        Line2D([], [], color=ORANGE, linewidth=5, label="Posters / textures (0.1–0.9 m high, for the camera)"),
        Line2D([], [], color=BLUE, linewidth=2, marker=">", markersize=7, label="Route (ground-truth waypoints)"),
        Line2D([], [], color=VIOLET, linewidth=1.5, linestyle=(0, (3, 2)), marker="o", markersize=8,
               label="Moving obstacle + its circle (lab_dynamic only)"),
        Line2D([], [], color=AQUA, linewidth=1.5, linestyle=(0, (5, 4)), label="Lidar reach (3.5 m) from one point"),
    ]
    leg = ax.legend(handles=handles, loc="upper left", bbox_to_anchor=(1.01, 1.0), frameon=False,
                    fontsize=9, labelcolor=INK2)
    fig.tight_layout()
    out_png.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_png, facecolor=SURFACE, bbox_inches="tight")
    plt.close(fig)


# ----------------------------------------------------------------------------------------------------------------
# Gazebo world
# ----------------------------------------------------------------------------------------------------------------
WALL_RGB = {"south": (0.80, 0.45, 0.40), "east": (0.45, 0.65, 0.45), "north": (0.45, 0.50, 0.75), "west": (0.80, 0.72, 0.45)}
FURNITURE_RGB = (0.55, 0.45, 0.35)


def _material(rgb):
    c = f"{rgb[0]:.2f} {rgb[1]:.2f} {rgb[2]:.2f} 1"
    return f"<material><ambient>{c}</ambient><diffuse>{c}</diffuse></material>"


def _static_model(name, pose, geometry, rgb):
    x, y, z = pose
    return (f'    <model name="{name}">\n      <static>true</static>\n      <pose>{x:.3f} {y:.3f} {z:.3f} 0 0 0</pose>\n'
            f'      <link name="link">\n        <collision name="c"><geometry>{geometry}</geometry></collision>\n'
            f'        <visual name="v"><geometry>{geometry}</geometry>{_material(rgb)}</visual>\n'
            f'      </link>\n    </model>\n')


def _slug(name):
    return "".join(ch if ch.isalnum() else "_" for ch in name.lower()).strip("_").replace("__", "_")


POSTER_Z = (0.1, 0.9)           # bottom / top (m), matches the floor-plan note at the top
POSTER_T = 0.005                # panel thickness (m)
TEXTURE_DIR = "textures"        # next to the world file: worlds/textures/poster_NN.png


def _poster_normal(x0, y0, x1, y1):
    """Unit normal pointing from the poster's surface into free space (room interior, not inside furniture)."""
    mx, my = (x0 + x1) / 2, (y0 + y1) / 2
    candidates = [(0, 1), (0, -1)] if abs(y1 - y0) < 1e-9 else [(1, 0), (-1, 0)]
    for nx, ny in candidates:
        px, py = mx + 0.05 * nx, my + 0.05 * ny
        in_room = 0 < px < ROOM_W and 0 < py < ROOM_H
        in_box = any(b[0] < px < b[2] and b[1] < py < b[3] for b in BOXES.values())
        if in_room and not in_box:
            return nx, ny
    raise ValueError(f"poster {(x0, y0, x1, y1)} has no free side")


def write_textures(out_dir, size=512):
    """One distinct, high-contrast image per poster (random shapes, sharp corners = visual features). Seeded."""
    import random
    from PIL import Image, ImageDraw          # pillow comes with matplotlib in the team venv
    out_dir.mkdir(parents=True, exist_ok=True)
    for i in range(len(POSTERS)):
        rng = random.Random(5550 + i)
        img = Image.new("RGB", (size, size), tuple(rng.randint(205, 255) for _ in range(3)))
        d = ImageDraw.Draw(img)
        for _ in range(45):
            col = tuple(rng.randint(0, 190) for _ in range(3))
            x, y = rng.randint(-40, size), rng.randint(-40, size)
            w, h = rng.randint(18, 150), rng.randint(18, 150)
            kind = rng.random()
            if kind < 0.35:
                d.rectangle([x, y, x + w, y + h], fill=col)
            elif kind < 0.6:
                d.ellipse([x, y, x + w, y + h], fill=col)
            elif kind < 0.8:
                d.polygon([(x, y), (x + w, y + rng.randint(-60, 60)), (x + rng.randint(-60, 60), y + h)], fill=col)
            else:
                d.line([(x, y), (x + w, y + h)], fill=col, width=rng.randint(4, 14))
        d.rectangle([0, 0, size - 1, size - 1], outline=(20, 20, 20), width=10)
        img.save(out_dir / f"poster_{i:02d}.png", optimize=True)


def _poster_model(i, seg):
    x0, y0, x1, y1 = seg
    nx, ny = _poster_normal(*seg)
    length = math.hypot(x1 - x0, y1 - y0)
    zb, zt = POSTER_Z
    off = POSTER_T / 2 + 0.002                  # just in front of the surface (no flicker between faces)
    cx, cy = (x0 + x1) / 2 + nx * off, (y0 + y1) / 2 + ny * off
    sx, sy = (length, POSTER_T) if ny else (POSTER_T, length)
    geom = f"<box><size>{sx:.3f} {sy:.3f} {zt - zb:.3f}</size></box>"
    mat = (f"<material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse>"
           f"<pbr><metal><albedo_map>{TEXTURE_DIR}/poster_{i:02d}.png</albedo_map></metal></pbr></material>")
    return (f'    <model name="poster_{i:02d}">\n      <static>true</static>\n'
            f'      <pose>{cx:.3f} {cy:.3f} {(zb + zt) / 2:.3f} 0 0 0</pose>\n'
            f'      <link name="link">\n        <collision name="c"><geometry>{geom}</geometry></collision>\n'
            f'        <visual name="v"><geometry>{geom}</geometry>{mat}</visual>\n'
            f'      </link>\n    </model>\n')


TURN_RATE = 0.5                 # rad/s, turning on the spot at the route's corners


def write_route_yaml(out_yaml):
    """The route for scripts/route_follower.py (so the waypoints live only in this file)."""
    wps = ", ".join(f"[{x:g}, {y:g}]" for x, y in ROUTE)
    out_yaml.write_text(
        f"# GENERATED by {GENERATOR}: change the route there and re-run it; don't edit by hand.\n"
        "# Used by scripts/route_follower.py. Units: m, m/s, rad, rad/s; frame = world (= ground truth).\n"
        f"start: [{START[0]:g}, {START[1]:g}, {START[2]:g}]\n"
        f"speed: {ROUTE_SPEED:g}\n"
        f"turn_rate: {TURN_RATE:g}\n"
        f"waypoints: [{wps}]\n")


MOVER_RGB = {"Walker": (0.20, 0.35, 0.75), "Cart": (0.85, 0.60, 0.15)}


def _mover_model(name, spec):
    """A cylinder that circles forever: VelocityControl's initial velocity (body frame) + turn rate = speed / radius.
    No gravity and 2 mm above the floor, so no friction disturbs it: its pose is an exact function of sim time."""
    cx, cy, pr, v, a0, br, h = spec
    a = math.radians(a0)
    x, y = cx + pr * math.cos(a), cy + pr * math.sin(a)
    yaw = a + math.pi / 2                       # heading along the circle, counter-clockwise
    m = 40.0
    ixx = m * (3 * br ** 2 + h ** 2) / 12
    izz = m * br ** 2 / 2
    geom = f"<cylinder><radius>{br:.3f}</radius><length>{h:.3f}</length></cylinder>"
    rgb = MOVER_RGB["Cart" if name.startswith("Cart") else "Walker"]
    return (f'    <model name="{_slug(name)}">\n'
            f'      <pose>{x:.3f} {y:.3f} {h / 2 + 0.002:.3f} 0 0 {yaw:.4f}</pose>\n'
            f'      <link name="link">\n        <gravity>false</gravity>\n'
            f'        <inertial><mass>{m:g}</mass><inertia><ixx>{ixx:.4f}</ixx><iyy>{ixx:.4f}</iyy><izz>{izz:.4f}</izz>'
            f'<ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>\n'
            f'        <collision name="c"><geometry>{geom}</geometry></collision>\n'
            f'        <visual name="v"><geometry>{geom}</geometry>{_material(rgb)}</visual>\n'
            f'      </link>\n'
            f'      <plugin filename="ignition-gazebo-velocity-control-system" name="ignition::gazebo::systems::VelocityControl">\n'
            f'        <initial_linear>{v:g} 0 0</initial_linear>\n'
            f'        <initial_angular>0 0 {v / pr:.6f}</initial_angular>\n'
            f'      </plugin>\n    </model>\n')


# World-file texts that tools/level3_worlds.py replaces for its worlds
PURPOSE = "lab for the official recordings (Stage 1.1)"
MOVERS_NOTE = "obstacles circling at constant speed (their positions are a fixed function of sim time)"
GENERATOR = "tools/lab_layout.py"


def write_sdf(out_sdf, world_name="lab_static"):
    """Lab world: walls, furniture and textured posters; lab_dynamic adds the moving obstacles (MOVERS)."""
    dynamic = world_name != "lab_static" and bool(MOVERS)
    t, h = WALL_T, WALL_H
    walls = {  # name: (centre x, centre y, size x, size y) -- walls sit outside the inner room
        "south": (ROOM_W / 2, -t / 2, ROOM_W + 2 * t, t),
        "north": (ROOM_W / 2, ROOM_H + t / 2, ROOM_W + 2 * t, t),
        "west": (-t / 2, ROOM_H / 2, t, ROOM_H),
        "east": (ROOM_W + t / 2, ROOM_H / 2, t, ROOM_H),
    }
    models = []
    for name, (cx, cy, sx, sy) in walls.items():
        models.append(_static_model(f"wall_{name}", (cx, cy, h / 2), f"<box><size>{sx:.3f} {sy:.3f} {h:.3f}</size></box>",
                                    WALL_RGB[name]))
    for name, (x0, y0, x1, y1, bh) in BOXES.items():
        models.append(_static_model(_slug(name), ((x0 + x1) / 2, (y0 + y1) / 2, bh / 2),
                                    f"<box><size>{x1 - x0:.3f} {y1 - y0:.3f} {bh:.3f}</size></box>", FURNITURE_RGB))
    for name, (cx, cy, r, ch) in CYLINDERS.items():
        models.append(_static_model(_slug(name), (cx, cy, ch / 2),
                                    f"<cylinder><radius>{r:.3f}</radius><length>{ch:.3f}</length></cylinder>", FURNITURE_RGB))
    for i, seg in enumerate(POSTERS):
        models.append(_poster_model(i, seg))
    if dynamic:
        for name, spec in MOVERS.items():
            models.append(_mover_model(name, spec))
    gx, gy = ROOM_W / 2, ROOM_H / 2
    movers_note = f"\n  Same layout as lab_static + {len(MOVERS)} {MOVERS_NOTE}." if dynamic else ""
    sdf = f"""<?xml version="1.0"?>
<!--
  {world_name}: {ROOM_W:g} m x {ROOM_H:g} m {PURPOSE}.{movers_note}
  GENERATED by {GENERATOR}: change the layout there and re-run it; don't edit this file by hand.
  Origin = the room's south-west inner corner (x east, y north). Robot start: x={START[0]} y={START[1]}
  (ros2 launch tb3_slam_sim sim.launch.py world:={world_name} x:={START[0]} y:={START[1]}).
-->
<sdf version="1.8">
  <world name="{world_name}">
    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>

    <plugin filename="ignition-gazebo-physics-system" name="ignition::gazebo::systems::Physics"/>
    <plugin filename="ignition-gazebo-user-commands-system" name="ignition::gazebo::systems::UserCommands"/>
    <plugin filename="ignition-gazebo-scene-broadcaster-system" name="ignition::gazebo::systems::SceneBroadcaster"/>
    <plugin filename="ignition-gazebo-sensors-system" name="ignition::gazebo::systems::Sensors"/>
    <plugin filename="ignition-gazebo-imu-system" name="ignition::gazebo::systems::Imu"/>

    <scene>
      <ambient>0.6 0.6 0.6 1</ambient>
      <background>0.85 0.85 0.85 1</background>
      <shadows>false</shadows>
    </scene>

    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>{gx:g} {gy:g} 10 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.5 0.1 -0.9</direction>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <pose>{gx:g} {gy:g} 0 0 0 0</pose>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>{ROOM_W + 4:g} {ROOM_H + 4:g}</size></plane></geometry>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>{ROOM_W + 4:g} {ROOM_H + 4:g}</size></plane></geometry>
          {_material((0.7, 0.7, 0.7))}
        </visual>
      </link>
    </model>

{"".join(models)}  </world>
</sdf>
"""
    out_sdf.write_text(sdf)


if __name__ == "__main__":
    worst, nearest = check_layout()
    print(f"route length {route_length():.1f} m, ~{route_length() / ROUTE_SPEED / 60:.1f} min at {ROUTE_SPEED} m/s")
    print("closest approach of the robot centre to each obstacle (m):")
    for k, d in sorted(worst.items(), key=lambda kv: kv[1]):
        flag = "OK" if d - ROBOT_RADIUS >= 0.3 else "TIGHT"
        print(f"  {k:<10} {d:5.2f}  (gap to robot edge {d - ROBOT_RADIUS:4.2f})  {flag}")
    print(f"farthest the robot ever is from its nearest surface: {nearest:.2f} m (lidar reach {LIDAR_RANGE} m)")
    out = Path(__file__).resolve().parents[1] / "docs" / "lab_floor_plan.png"
    draw_floor_plan(out)
    print(f"floor plan -> {out}")
    print("moving obstacles (lab_dynamic): smallest gap to the robot's edge / to furniture or walls, lap time:")
    for name, (to_robot, to_static, lap) in check_movers().items():
        flag = "OK" if to_robot >= 0.3 and to_static >= 0.1 else "TIGHT"
        print(f"  {name:<9} {to_robot:4.2f} m / {to_static:4.2f} m   lap {lap:4.1f} s  {flag}")
    worlds = Path(__file__).resolve().parents[1] / "worlds"
    write_textures(worlds / TEXTURE_DIR)
    for name in ("lab_static", "lab_dynamic"):
        write_sdf(worlds / f"{name}.sdf", name)
    print(f"worlds     -> {worlds}/lab_static.sdf, lab_dynamic.sdf (+ {len(POSTERS)} poster textures in {TEXTURE_DIR}/)")
    route_yaml = worlds.parent / "config" / "lab_route.yaml"
    write_route_yaml(route_yaml)
    print(f"route      -> {route_yaml}")
