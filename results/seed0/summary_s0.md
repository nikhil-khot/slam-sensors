# Seed-0 summary: Configs A–E (Conditions 1–10)

> **Preliminary.** Seed 0 only: the clean recordings, **no added noise**, **one run per condition**, no statistics yet.
> C and E (RTAB-Map) vary from run to run; A, B and D repeat exactly. The real comparison is the 10 noisy seeds
> (Stage 4). Issue #19.

Reproduce both tables, the chart and every run's `plot.png` + `map_check.png` with one command:

```bash
~/.venvs/slam-eval/bin/python Code/evaluation/summarize.py --seed 0 --plot-runs
```

## Results

| Cond. | Config | World | SLAM ATE RMSE (cm) | SLAM ATE max (cm) | RPE (cm/m) | Poses | Coverage (%) | Odometry ATE (cm) |
|---|---|---|---|---|---|---|---|---|
| 1 | A (lidar + wheel odom) | static | 2.05 | 3.78 | 1.18 | 995 | 100.0 | 3.78 |
| 2 | A (lidar + wheel odom) | dynamic | 2.87 | 9.14 | 1.41 | 994 | 100.0 | 3.78 |
| 3 | B (lidar only) | static | 14.43 | 20.28 | 2.98 | 986 | 100.0 | 47.82 |
| 4 | B (lidar only) | dynamic | 12.85 | 47.78 | 11.48 | 993 | 100.0 | 94.56 |
| 5 | C (camera only) | static | 32.19 | 124.01 | 13.59 | 992 | 100.0 | 41.82 |
| 6 | C (camera only) | dynamic | 46.57 | 128.92 | 14.60 | 993 | 100.0 | 47.48 |
| 7 | D (lidar + EKF) | static | 2.92 | 5.05 | 0.79 | 995 | 100.0 | 1.75 |
| 8 | D (lidar + EKF) | dynamic | 4.94 | 9.58 | 3.47 | 994 | 100.0 | 1.66 |
| 9 | E (camera + EKF) | static | 71.56 | 144.95 | 12.59 | 992 | 100.0 | 71.48 |
| 10 | E (camera + EKF) | dynamic | 48.48 | 85.72 | 22.48 | 992 | 100.0 | 64.13 |

- **SLAM ATE:** how far SLAM's estimated path is from the true path (RMSE; max = the worst moment). **RPE:** drift per
  metre driven. **Coverage:** how much of the true route SLAM's poses cover ÷ the full route (22.46 m).
- **Odometry ATE:** the odometry each config gives SLAM, scored on its own: A the wheels, B rf2o (lidar odometry),
  C RTAB-Map's camera odometry, D our EKF (wheels + IMU), E `robot_localization`'s EKF (camera odometry + IMU; a
  stand-in for our EKF, Progress task 3.4).

![SLAM ATE per configuration, static vs. dynamic](summary_s0_ate.png)

## Map and failure

| Cond. | Config | World | Map error (cm) | Cells on a true surface (%) | Surfaces mapped (%) | Ghost cells | Failed |
|---|---|---|---|---|---|---|---|
| 1 | A (lidar + wheel odom) | static | 3.12 | 100.0 | 93.3 | 0 | no |
| 2 | A (lidar + wheel odom) | dynamic | 3.25 | 100.0 | 91.6 | 228 | no |
| 3 | B (lidar only) | static | 7.22 | 72.4 | 65.0 | 13 | no |
| 4 | B (lidar only) | dynamic | 6.74 | 80.3 | 84.0 | 227 | no |
| 5 | C (camera only) | static | 14.47 | 46.8 | 38.4 | 0 | no |
| 6 | C (camera only) | dynamic | 27.16 | 32.4 | 23.4 | 4 | no |
| 7 | D (lidar + EKF) | static | 2.37 | 100.0 | 94.7 | 0 | no |
| 8 | D (lidar + EKF) | dynamic | 3.13 | 100.0 | 88.8 | 235 | no |
| 9 | E (camera + EKF) | static | 34.12 | 33.0 | 28.6 | 0 | no |
| 10 | E (camera + EKF) | dynamic | 27.31 | 35.4 | 30.7 | 8 | no |

- **True map:** the walls and furniture of `Code/tb3_slam_sim/tools/lab_layout.py`, the file the Gazebo worlds are
  generated from, placed in SLAM's map frame by the robot's start pose. Only faces that face open floor count (the
  robot can't see a wall's outside). Code: `Code/evaluation/map_metrics.py`, called by `metrics.py` for every run.
- **Map error:** mean distance from SLAM's occupied cells (5 cm) to the nearest true surface. **Cells on a true
  surface:** share of occupied cells within 10 cm of one. **Surfaces mapped:** share of the true surfaces (inside the
  saved map) with an occupied cell within 10 cm. Cells where a moving obstacle can be are left out of these three.
- **Ghost cells:** occupied cells where a moving obstacle circles (its path + body + 10 cm) and no real surface is
  near; 400 cells = 1 m². In the static world they show map error near those areas (B: the bench's end mapped 15 cm
  off), not ghosts.
- **Failed:** yes if SLAM's poses cover less than 95 % of the true path (it lost track) or SLAM is ever more than 2 m
  off (it kept going in the wrong place).

## Findings

1. **Wheels help lidar SLAM a lot (A vs. B; [Questions](../../Project%20Log/Questions.md) C2).** With the same lidar and
   SLAM, A (lidar + wheels) is 2.05 / 2.87 cm off, B (lidar only) 14.4 / 12.8 cm: **4–7× worse**. B's own lidar
   odometry (rf2o) is 47.8 / 94.6 cm off, against 3.78 cm for the wheels. On the noisy seeds the wheels slip too, so
   Stage 4 decides how much of this holds.
2. **The EKF gives no gain on clean data (D vs. A; C3, O4).** D is 2.92 / 4.94 cm off, A 2.05 / 2.87 cm, even though
   D's odometry is better (EKF 1.75 / 1.66 cm vs. wheels 3.78 cm). With clean data the odometry is already good, so
   slam_toolbox's scan matching sets the limit. Where the EKF matters is noisy data: on noisy static seeds 1–5 it cut
   the odometry error from 82.4 to 15.3 cm (`Code/slam_ekf/README.md`); SLAM on those seeds is Stage 4.
3. **The lidar beats the camera (B vs. C; C1).** Lidar only (B) 14.4 / 12.8 cm vs. camera only (C) 32.2 / 46.6 cm:
   **2–4× better**, and A (lidar + wheels) is 16× better than C. C's run-to-run spread (O7) is too small to change this.
4. **C vs. E can't be decided from one run (C4, O7).** The official runs give E 71.6 / 48.5 cm vs. C 32.2 / 46.6 cm,
   but with the same code and data, E static gave 45.4, 18.9 and 71.6 cm in three runs (C static 41.4, 41.9 and
   32.2 cm). RTAB-Map runs on live timing, so its result changes run to run. Needs several runs per condition or the
   noisy seeds.
5. **Moving obstacles hurt every lidar config and leave ghost obstacles (static vs. dynamic; C6, O3).** A 2.05 → 2.87 cm,
   D 2.92 → 4.94 cm. B's average stays about the same (14.4 → 12.8 cm), but its worst moment grows 20.3 → 47.8 cm and
   its drift 3.0 → 11.5 cm/m. The lidar maps keep **ghost obstacles** where the three cylinders circled: A 228,
   B 227, D 235 cells, about **0.57 m²** each, against 0 in the static world (B's 13 there are the bench's end mapped
   off; figure below): the same in all three, whatever the odometry. C and E show almost none (4 and 8), but
   their maps show only 23–38 % of the room, so this says little. For C (32.2 → 46.6 cm) and E (71.6 → 48.5 cm) the
   ATE change is within their run-to-run spread.
6. **The maps rank like the paths (Map and failure table).** A and D: every occupied cell within 10 cm of a true
   surface, 2.4–3.3 cm off on average, 89–95 % of the surfaces mapped. B: 6.7–7.2 cm, 72–80 % of the cells on a
   surface (its map sits ~15 cm off at the east and west walls). C and E: 14–34 cm, only 32–47 % of the cells on a
   surface and 23–38 % of the surfaces mapped. In the static world D's map (2.4 cm) is slightly better than A's
   (3.1 cm), though its path is slightly worse (O4).
7. **No official run failed, and the failure flag catches the old broken ones (O6).** All ten runs cover 100 % of the
   route and stay within 1.5 m. Before the camera fix (PR #20), C lost track in a turn and scored only part of the
   route, and that partial run looked *better* (5.2 cm ATE, 1.7 cm map error): ATE alone can't tell. Scored again,
   the four runs from before the fix all fail: C covered 30 % and 80 % of the route, E was up to 9.8 m and 3.0 m off.

## Figures: error over time

**Condition 2 (A, dynamic):** SLAM stays within ~9 cm; the black scribbles left of and above the middle bench and at
the bottom right are the ghost obstacles.

![Condition 2: Config A, dynamic](A/dynamic/s0/plot.png)

**Condition 2, map vs. true map:** blue = on a true surface, purple = ghost cells inside the dashed areas where the
cylinders circle.

![Condition 2: Config A, dynamic, map check](A/dynamic/s0/map_check.png)

**Condition 4 (B, dynamic):** same lidar and SLAM without wheels: rf2o's odometry drifts up to 1.4 m, and SLAM's error
jumps twice (up to 48 cm).

![Condition 4: Config B, dynamic](B/dynamic/s0/plot.png)

**Condition 6 (C, dynamic):** camera only. The whole route is tracked, but the path wanders, and the last leg (left side)
tilts away, so the error grows to ~1.3 m at the end.

![Condition 6: Config C, dynamic](C/dynamic/s0/plot.png)

Every run's pictures: `results/seed0/<config>/<world>/s0/plot.png` (map + paths + error over time), `map_check.png` (map
vs. true map, ghost cells) and `rviz.png` (RViz2).
