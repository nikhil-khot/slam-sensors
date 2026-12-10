# Seed-0 summary: Configs A–E (Conditions 1–10)

> **Preliminary.** Seed 0 only: the clean recordings, **no added noise**, **one run per condition**, no statistics yet.
> C and E (RTAB-Map) vary from run to run; A, B and D repeat exactly. The real comparison is the 10 noisy seeds
> (Stage 4). Issue #19.

Reproduce the table, the chart and every run's `plot.png` with one command:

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

## Findings

1. **Wheels help lidar SLAM a lot (A vs. B; [Questions](../Project%20Log/Questions.md) C2).** With the same lidar and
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
   its drift 3.0 → 11.5 cm/m. The lidar maps (A, B, D) keep **ghost obstacles** where the three cylinders circled
   (figure below). For C (32.2 → 46.6 cm) and E (71.6 → 48.5 cm) the change is within their run-to-run spread.
6. **Every run now covers the whole route, but ATE alone can't tell (O6).** All ten runs cover 100 % of the route since
   the camera fix (PR #20). Before it, C lost track in a turn and scored only part of the route, and that partial run
   looked *better* (5.2 cm). A failure flag that catches lost tracking is still to do (task 3.5).

## Figures: error over time

**Condition 2 (A, dynamic):** SLAM stays within ~9 cm; the black scribbles left of and above the middle bench and at
the bottom right are the ghost obstacles.

![Condition 2: Config A, dynamic](A/dynamic/s0/plot.png)

**Condition 4 (B, dynamic):** same lidar and SLAM without wheels: rf2o's odometry drifts up to 1.4 m, and SLAM's error
jumps twice (up to 48 cm).

![Condition 4: Config B, dynamic](B/dynamic/s0/plot.png)

**Condition 6 (C, dynamic):** camera only. The whole route is tracked, but the path wanders, and the last leg (left side)
tilts away, so the error grows to ~1.3 m at the end.

![Condition 6: Config C, dynamic](C/dynamic/s0/plot.png)

Every run's picture: `results/<config>/<world>/s0/plot.png` (map + paths + error over time) and `rviz.png` (RViz2).
