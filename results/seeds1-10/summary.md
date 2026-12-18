# Results of the 100 official runs (seeds 1–10)

Task 5.1, 2026-12-15. Conditions 1–10 × 10 noise seeds, all run from the frozen tag `v1.0-runs`. Every number here comes from
[`analysis/tables.md`](analysis/tables.md) (full tables, all tests) and [`results.csv`](results.csv) (one row per run).
Redo it with `~/.venvs/slam-eval/bin/python Code/evaluation/analyze_seeds.py`.

## In short

- **Lidar SLAM that gets wheel odometry is by far the most accurate:** 4–6 cm in the static world, 10–11 cm in the dynamic one.
- **Our EKF (wheels + IMU) makes the odometry 3× better** (58 → 18 cm) and more than halves SLAM's heading error, **but it
  doesn't make the SLAM position better.** No difference could be shown between A and D in SLAM ATE.
- **The camera configs are about 4–11× less accurate than A and D** in SLAM ATE, and adding the IMU made no difference we could show.
- **Moving obstacles raise the error of A and D by 2–2.5×** and leave about 0.57 m² of ghost obstacles in every lidar map.

## Results per condition (mean ± standard deviation, 10 seeds)

| Cond. | Config | World | SLAM ATE (cm) | RPE (cm/m) | Heading error (°) | Map error (cm) | Ghost cells | Odometry ATE (cm) | Failure flag |
|---|---|---|---|---|---|---|---|---|---|
| 1 | A (lidar + wheels) | static | **4.13 ± 1.15** | 2.18 ± 0.45 | 0.92 ± 0.18 | 3.43 ± 0.53 | 0 | 58.4 ± 28.4 | 0 of 10 |
| 2 | A (lidar + wheels) | dynamic | **10.31 ± 3.28** | 3.40 ± 0.42 | 0.94 ± 0.15 | 5.96 ± 1.00 | 230 ± 8 | 58.4 ± 28.4 | 0 of 10 |
| 3 | B (lidar only) | static | **33.71 ± 6.45** | 7.25 ± 2.36 | 0.53 ± 0.18 | 13.94 ± 2.33 | 29 ± 10 | 47.4 ± 6.8 | 0 of 10 |
| 4 | B (lidar only) | dynamic | **17.29 ± 5.53** | 16.16 ± 4.40 | 0.57 ± 0.20 | 8.36 ± 2.82 | 222 ± 11 | 49.7 ± 9.1 | 0 of 10 |
| 5 | C (camera only) | static | **40.79 ± 12.97** | 16.82 ± 5.34 | 8.18 ± 2.08 | 22.32 ± 5.61 | 0 | 43.7 ± 10.6 | 1 of 10 |
| 6 | C (camera only) | dynamic | **41.55 ± 21.13** | 17.83 ± 2.60 | 5.93 ± 3.03 | 22.71 ± 9.70 | 51 ± 23 | 49.9 ± 17.8 | 0 of 10 |
| 7 | D (lidar + EKF) | static | **5.58 ± 2.25** | 1.57 ± 0.24 | 0.38 ± 0.14 | 4.23 ± 0.78 | 0 | 18.0 ± 12.3 | 0 of 10 |
| 8 | D (lidar + EKF) | dynamic | **11.30 ± 2.91** | 2.98 ± 0.35 | 0.38 ± 0.07 | 6.36 ± 1.31 | 232 ± 13 | 18.0 ± 12.3 | 0 of 10 |
| 9 | E (camera + EKF) | static | **44.26 ± 10.65** | 16.31 ± 3.63 | 7.53 ± 3.45 | 24.88 ± 5.07 | 0 | 36.1 ± 10.3 | 0 of 10 |
| 10 | E (camera + EKF) | dynamic | **43.42 ± 12.61** | 21.61 ± 5.36 | 6.65 ± 2.43 | 24.96 ± 7.23 | 36 ± 15 | 45.0 ± 12.0 | 0 of 10 |

![SLAM ATE per config, one mark per seed](analysis/ate_by_config.png)

All metrics as bar charts: [`analysis/metrics_bars.png`](analysis/metrics_bars.png).

## How we tested

The 10 seeds are shared by all configs, so every comparison is paired by seed: Wilcoxon signed-rank test, with the Holm
correction because we make 13 comparisons per metric. "Significant" means a corrected p below 0.05. SLAM ATE is the main metric.
**"Not significant" doesn't mean "equal":** with 10 seeds, small differences can't be shown.

## Findings

### 1. Wheels help lidar SLAM a lot (A vs. B, question C2)
Without the wheels, the SLAM ATE rises from 4.1 to 33.7 cm (static) and from 10.3 to 17.3 cm (dynamic). Both are significant
(p = 0.025 and 0.039).

**Why B is so much worse:** it loses its distance in one spot. Between x = 4 and 5 m on the first leg the robot drives between
the lab bench and the south wall, and the surfaces that would show progress are out of the lidar's 3.5 m range or hidden: only 0–3 of the 360
beams hit one. The lidar odometry then underestimates the distance. SLAM ends that leg 34 cm short, and the error
stays in the map for the rest of the run. The wheels measure that distance, so A and D don't have the problem.

![Error along the first leg](analysis/first_leg.png)

**Why B is better in the dynamic world** (17.3 vs. 33.7 cm, p = 0.025): the moving obstacles give the lidar 12–15 beams to hold on
to in that same spot, and SLAM recovers most of the lost distance a few seconds later. We didn't test this explanation separately. It is not a
general advantage: B's drift (RPE) more than doubles in the dynamic world, from 7.3 to 16.2 cm/m (p = 0.025).

### 2. The EKF improves the odometry and the heading, not the SLAM position (A vs. D, questions C3 and C5)

| What | A (wheels) | D (wheels + IMU) | D better in | Significant |
|---|---|---|---|---|
| Odometry ATE, before SLAM (static) | 58.4 cm | **18.0 cm** | 9 of 10 seeds | yes (p = 0.047) |
| SLAM heading error, static / dynamic | 0.92 / 0.94° | **0.38 / 0.38°** | 10 and 10 of 10 | yes (p = 0.025) |
| SLAM rotation drift, static / dynamic | 1.15 / 1.19 °/m | **0.20 / 0.27 °/m** | 10 and 10 of 10 | yes (p = 0.025) |
| SLAM drift (RPE), static / dynamic | 2.18 / 3.40 cm/m | **1.57 / 2.98 cm/m** | 9 and 8 of 10 | no (p = 0.068, 0.082) |
| SLAM ATE, static / dynamic | **4.13 / 10.31 cm** | 5.58 / 11.30 cm | 3 and 3 of 10 | no (p = 0.92, 1.0) |

**Why a better heading doesn't give a better position:** the IMU measures rotation, so it corrects heading. SLAM already
corrects the heading by matching the lidar to its map. What remains is mostly distance error, and for that the EKF
has nothing better than the same wheels: at the end of the first leg the odometry is 4.2 cm short for A and 3.7 cm for D. In the
dynamic world SLAM is even further off there than its own odometry (10.6 and 11.6 cm short), so the rest comes from the
scan matching, which is the same in both.

![What the IMU contributes](analysis/imu_effect.png)

Example on one seed, picked as the most typical one: [`analysis/a_vs_d.png`](analysis/a_vs_d.png).

### 3. Lidar vs. camera (B vs. C, question C1)
In the dynamic world the lidar alone is clearly better: 17.3 vs. 41.5 cm (p = 0.039). In the static world the ATE difference
(33.7 vs. 40.8 cm) isn't significant, because B has the corridor problem there. The lidar's map is better in both worlds (14 and 8 cm
error vs. 22 and 23 cm, p = 0.035), and so is its heading (about 0.5° vs. 6–8°). The camera's error grows all along the route.

### 4. The IMU doesn't measurably help the camera (C vs. E, question C4)
SLAM ATE 40.8 vs. 44.3 cm (static) and 41.5 vs. 43.4 cm (dynamic); no metric shows a significant difference. The camera configs also give different
results when the same run is repeated, so an effect of less than about 10 cm would be hidden here. E uses the standard
`robot_localization` filter, not our own EKF.

### 5. Moving obstacles (static vs. dynamic, question C6)
- **A and D:** the ATE rises by about 6 cm (A 4.1 → 10.3, D 5.6 → 11.3; p = 0.039 and 0.025), and drift and map error rise too.
- **Ghost obstacles:** every lidar map has about 222–232 ghost cells (0.57 m²) where the cylinders moved, whatever the odometry.
  Fusing the IMU doesn't help against them.
- **C and E:** no change we could show (C +0.8 cm, E −0.8 cm, intervals about ±10 cm).

![SLAM map with ghost obstacles](analysis/ghost_map.png)

### 6. Failures
The failure flag (route not covered, or more than 2 m off) came up in 1 of 100 runs: C, static, seed 8 (2.4 m off). With the stricter limit from
the Implementation Proposal (ATE above 0.5 m), C has 7 of 20 runs over the limit, E 6 of 20, and the lidar configs 0 of 60.

More figures: [error during the run](analysis/error_over_time.png) · [all 100 SLAM paths](analysis/paths.png).

## Limits of these results
- **One room, one route, simulation.** The corridor effect in finding 1 depends on this room and the lidar's 3.5 m range.
- **10 seeds** show large differences, not small ones. The seeds vary the sensor noise, not the route or the obstacles.
- **C and E vary from run to run** on the same data (RTAB-Map runs in real time), which adds to their spread. In seeds 1–3 their visual odometry
  also processed fewer frames (1521–2748 of 3019 in 11 of 12 runs) because the laptop was busier; we saw no link with the ATE.
- **The camera images have a rendering flaw** (found 2026-12-16): posters hang 2 mm in front of the walls, and from 4 m on about 15 % of the poster views miss more than a
  fifth of the poster for single frames (closer than 3 m: practically none). C and E may be somewhat worse than with clean images; not measured by how much. Check:
  [`poster_flicker.py`](../../Code/evaluation/poster_flicker.py).
- **Noise model:** wheel slip always lowers the measured distance, and the lidar noise (1 cm) is optimistic compared with the
  real sensor's datasheet.
- **A and D have practically the same odometry in both worlds** (same route, same noise seeds), so the odometry result counts once, not twice.
- The heading and rotation numbers were added after the runs, to explain why A and D differ in drift but not in ATE. The other metrics were
  fixed before the runs.
