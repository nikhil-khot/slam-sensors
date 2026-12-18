# Results of Level 3 (extra credit, Stage 6)

Tasks 6.1, 6.2 and 6.4, 2026-12-17. 180 runs on noise seeds 1–10, all from commit `7d9b4ad`, all scored. The ×1 noise level and the
A and D results in the official worlds come from the [100 official runs](../seeds1-10/summary.md). Every number here comes from
[`analysis/tables.md`](analysis/tables.md) (full tables, all tests). Redo it with
`~/.venvs/slam-eval/bin/python Code/evaluation/analyze_level3.py`.

## In short

- **Full fusion (Config F):** the camera as a third EKF input cuts the odometry error by another 41–44 % (18.0 → 10.6 / 10.0 cm), but no
  improvement could be shown after SLAM.
- **Noise sweep:** no crossover found. From half to four times the normal noise, the EKF never made a difference in SLAM position that we could show.
  It does keep SLAM's heading error lower, by about 60 % from ×1 up.
- **Random obstacles:** no harder for lidar SLAM than obstacles on circles (7.9 and 8.0 cm).
- **Long corridor:** the one world where lidar SLAM breaks down: ~91 cm error for A and D alike. With the EKF, odometry alone (50 cm) is better than SLAM.

## 6.1 Config F: the camera as a third input (question X1)

| Config | Odometry ATE (cm), static / dynamic | Odometry heading error (°) | SLAM ATE (cm) | SLAM heading error (°) |
|---|---|---|---|---|
| A (wheels) | 58.4 / 58.4 | 6.82 / 6.82 | 4.13 / 10.31 | 0.92 / 0.94 |
| D (wheels + IMU) | 18.0 / 18.0 | 2.35 / 2.35 | 5.58 / 11.30 | 0.38 / 0.38 |
| F (wheels + IMU + camera) | **10.6 / 10.0** | **1.32 / 1.00** | 5.93 / 9.79 | 0.29 / 0.34 |

F vs. D: odometry ATE and heading are significantly better in both worlds (p Holm 0.004–0.027). SLAM ATE isn't (p Holm 0.63 static, 0.55 dynamic),
nor are RPE, SLAM heading or map error. Same pattern as A vs. D: scan matching already removes what better odometry would have removed.

![Config F](analysis/fusion.png)

## 6.4 Noise sweep (question X4)

| Noise | Odometry ATE (cm), A / D (static) | SLAM ATE (cm), static, A / D | SLAM ATE (cm), dynamic, A / D | SLAM heading (°), static, A / D |
|---|---|---|---|---|
| ×0.5 | 29.4 / 8.7 | 4.42 / 4.15 | 8.12 / 9.46 | 0.52 / 0.27 |
| ×1 | 58.4 / 18.0 | 4.13 / 5.58 | 10.31 / 11.30 | 0.92 / 0.38 |
| ×2 | 112.7 / 55.5 | 6.91 / 7.36 | 8.62 / 9.19 | 1.67 / 0.63 |
| ×4 | 209.1 / 199.0 | 10.03 / 8.89 | 10.45 / 10.27 | 3.24 / 1.30 |

- SLAM ATE, A vs. D: no significant difference at any level in either world (all p Holm = 1.0). At ×4 D has the lower error in 8 of 10 static and 7 of 10
  dynamic seeds, but a few bad seeds cancel that out.
- D's heading error after SLAM is lower at every level in the static world and from ×1 up in the dynamic one; its RPE as well (all significant).
- The EKF's own advantage **shrinks** with the noise: odometry 70 % better at ×0.5, 69 % at ×1, 51 % at ×2 (no longer significant), 5 % at ×4. Its settings were kept as
  for ×1 at every level, so it trusts the sensors too much at ×4; a likely cause is that the wheel errors then pull the gyro-bias estimate away. Not tested.

![Noise sweep](analysis/noise_sweep.png)

## 6.2 Random obstacles and a long corridor (question X2)

| World | SLAM ATE (cm), A / D | Odometry ATE (cm), A / D | Map error (cm), A / D | Ghost cells, A / D |
|---|---|---|---|---|
| static | 4.13 / 5.58 | 58.4 / 18.0 | 3.43 / 4.23 | 0 / 0 |
| dynamic (circles) | 10.31 / 11.30 | 58.4 / 18.0 | 5.96 / 6.36 | 230 / 232 |
| random motion | 7.87 / 8.04 | 58.4 / 18.0 | 6.14 / 5.94 | 138 / 140 |
| corridor (35 m route) | **91.1 / 91.9** | 96.5 / 50.5 | 6.59 / 6.76 | 0 / 0 |

- **Random motion:** SLAM ATE differs significantly neither from the circles nor from the static world (A: +3.7 cm vs. static, p 0.020, Holm 0.117). Fewer ghost cells than
  with circles, spread over a larger part of the room.
- **Corridor:** the error is almost all *along* the corridor. In its plain part the walls look the same in every scan, so scan matching reports too little motion: at
  the far end (18.8 m) SLAM is 114 (A) / 117 cm (D) short, the odometry only 23 / 15 cm. Across the corridor SLAM stays within 8 cm. Once the robot is back at
  the start, SLAM recognizes it and the error falls to ~4 cm.
- With the EKF, the odometry alone beats SLAM in 9 of 10 seeds (A: 6 of 10). Better odometry didn't help SLAM, because slam_toolbox trusts the scan match over it.
- Failure flag (> 2 m off at some point): 2 of 40 runs, both in the corridor (A seed 3: 2.59 m, D seed 7: 2.66 m).

![Worlds](analysis/worlds.png)
![Corridor](analysis/corridor_error.png)

## Limits

- Simulation, one recording per world, one random motion pattern, one corridor.
- Config F's camera noise values were measured on development seeds 11 + 12, never on seeds 1–10. F uses RTAB-Map's camera odometry, so it isn't exactly repeatable (Questions O7).
- "SLAM worse than odometry alone in the corridor" was noticed after the runs and isn't one of the planned tests.
- Not significant doesn't mean equal: with 10 seeds, differences of 1–3 cm in SLAM ATE can stay hidden.
