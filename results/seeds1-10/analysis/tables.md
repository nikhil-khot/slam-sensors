<!-- Written by Code/evaluation/analyze_seeds.py; don't edit by hand. -->

## Results per condition (mean ± standard deviation, 10 seeds)

| Cond. | Config | World | SLAM ATE (cm) | RPE (cm/m) | RPE rotation (°/m) | Heading error (°) | Map error (cm) | Ghost cells | Odometry ATE (cm) | Failure flag | ATE > 0.5 m |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | A (lidar + wheels) | static | **4.13 ± 1.15** | 2.18 ± 0.45 | 1.15 ± 0.27 | 0.92 ± 0.18 | 3.43 ± 0.53 | 0 ± 0 | 58.4 ± 28.4 | 0 of 10 | 0 of 10 |
| 2 | A (lidar + wheels) | dynamic | **10.31 ± 3.28** | 3.40 ± 0.42 | 1.19 ± 0.33 | 0.94 ± 0.15 | 5.96 ± 1.00 | 230 ± 8 | 58.4 ± 28.4 | 0 of 10 | 0 of 10 |
| 3 | B (lidar only) | static | **33.71 ± 6.45** | 7.25 ± 2.36 | 0.44 ± 0.09 | 0.53 ± 0.18 | 13.94 ± 2.33 | 29 ± 10 | 47.4 ± 6.8 | 0 of 10 | 0 of 10 |
| 4 | B (lidar only) | dynamic | **17.29 ± 5.53** | 16.16 ± 4.40 | 0.49 ± 0.10 | 0.57 ± 0.20 | 8.36 ± 2.82 | 222 ± 11 | 49.7 ± 9.1 | 0 of 10 | 0 of 10 |
| 5 | C (camera only) | static | **40.79 ± 12.97** | 16.82 ± 5.34 | 2.62 ± 0.77 | 8.18 ± 2.08 | 22.32 ± 5.61 | 0 ± 0 | 43.7 ± 10.6 | 1 of 10 | 4 of 10 |
| 6 | C (camera only) | dynamic | **41.55 ± 21.13** | 17.83 ± 2.60 | 2.21 ± 0.37 | 5.93 ± 3.03 | 22.71 ± 9.70 | 51 ± 23 | 49.9 ± 17.8 | 0 of 10 | 3 of 10 |
| 7 | D (lidar + EKF) | static | **5.58 ± 2.25** | 1.57 ± 0.24 | 0.20 ± 0.05 | 0.38 ± 0.14 | 4.23 ± 0.78 | 0 ± 0 | 18.0 ± 12.3 | 0 of 10 | 0 of 10 |
| 8 | D (lidar + EKF) | dynamic | **11.30 ± 2.91** | 2.98 ± 0.35 | 0.27 ± 0.05 | 0.38 ± 0.07 | 6.36 ± 1.31 | 232 ± 13 | 18.0 ± 12.3 | 0 of 10 | 0 of 10 |
| 9 | E (camera + EKF) | static | **44.26 ± 10.65** | 16.31 ± 3.63 | 1.80 ± 0.35 | 7.53 ± 3.45 | 24.88 ± 5.07 | 0 ± 0 | 36.1 ± 10.3 | 0 of 10 | 3 of 10 |
| 10 | E (camera + EKF) | dynamic | **43.42 ± 12.61** | 21.61 ± 5.36 | 1.99 ± 0.46 | 6.65 ± 2.43 | 24.96 ± 7.23 | 36 ± 15 | 45.0 ± 12.0 | 0 of 10 | 3 of 10 |

*Failure flag:* less than 95 % of the route covered, or more than 2 m off at any moment. *ATE > 0.5 m:* the limit named in the Implementation Proposal (4.5).

## Error along the first leg (cm; mean ± standard deviation over 10 seeds)

Estimated minus true x at the end of the first leg (mean of 45-57 s); the leg is straight along x. Negative = the distance driven is estimated too short.

| Config | World | Odometry | SLAM |
|---|---|---|---|
| A (lidar + wheels) | static | -4.2 ± 2.2 | -1.7 ± 0.9 |
| A (lidar + wheels) | dynamic | -4.2 ± 2.2 | -10.6 ± 4.8 |
| D (lidar + EKF) | static | -3.7 ± 1.8 | -3.1 ± 2.1 |
| D (lidar + EKF) | dynamic | -3.7 ± 1.8 | -11.6 ± 3.9 |
| B (lidar only) | static | -60.4 ± 11.6 | -33.7 ± 7.3 |
| B (lidar only) | dynamic | +0.8 ± 10.6 | -13.5 ± 8.6 |

Lidar beams (of 360) that end within range on a surface facing along x, for a robot on the first leg (from `lab_layout.py`, moving obstacles at the centre of their circle):

| Robot at x (m) | 3 | 3.5 | 4 | 4.5 | 5 | 5.5 | 6 | 7 | 8 |
|---|---|---|---|---|---|---|---|---|---|
| static world | 79 | 40 | 3 | 0 | 0 | 9 | 16 | 84 | 133 |
| dynamic world | 85 | 51 | 15 | 13 | 14 | 22 | 26 | 94 | 136 |

## Error along the route (mean over 10 seeds)

SLAM error at the end of each leg. *108-118 s* = largest position error in that time; in the dynamic world the obstacle "Cart N" is in front of the camera then.

| Config | World | Position, end of leg 1 (cm) | Position, end of leg 2 (cm) | Position, end of leg 3 (cm) | Position, end of leg 4 (cm) | Heading, end of leg 1 (°) | Heading, end of leg 2 (°) | Heading, end of leg 3 (°) | Heading, end of leg 4 (°) | Position, 108-118 s (cm): mean, lowest-highest seed |
|---|---|---|---|---|---|---|---|---|---|---|
| A (lidar + wheels) | static | 2.6 | 5.4 | 4.6 | 3.1 | 0.5 | 0.4 | 0.6 | 0.5 | 6, 3-10 |
| A (lidar + wheels) | dynamic | 10.9 | 12.0 | 10.3 | 10.9 | 0.5 | 0.6 | 0.6 | 0.8 | 12, 5-18 |
| B (lidar only) | static | 34.0 | 37.9 | 36.2 | 33.9 | 0.4 | 0.3 | 0.4 | 0.8 | 39, 28-46 |
| B (lidar only) | dynamic | 14.9 | 18.5 | 15.6 | 13.8 | 0.5 | 0.4 | 0.5 | 0.8 | 20, 9-35 |
| C (camera only) | static | 12.3 | 23.1 | 35.1 | 109.3 | 1.2 | 4.2 | 9.0 | 14.7 | 28, 12-53 |
| C (camera only) | dynamic | 14.8 | 20.3 | 46.5 | 90.4 | 0.7 | 4.4 | 7.3 | 8.4 | 67, 39-87 |
| D (lidar + EKF) | static | 4.5 | 7.6 | 6.4 | 4.8 | 0.4 | 0.3 | 0.3 | 0.4 | 7, 3-12 |
| D (lidar + EKF) | dynamic | 11.6 | 13.3 | 11.5 | 10.9 | 0.3 | 0.3 | 0.3 | 0.7 | 14, 6-18 |
| E (camera + EKF) | static | 16.6 | 24.8 | 57.6 | 89.8 | 1.2 | 5.1 | 6.5 | 16.3 | 36, 19-48 |
| E (camera + EKF) | dynamic | 13.6 | 20.3 | 45.4 | 86.7 | 1.4 | 4.9 | 9.2 | 13.7 | 78, 48-108 |

## SLAM ATE (cm): planned comparisons

| Question | Comparison | World | Mean, first | Mean, second | Difference [95 % interval] | Second lower in | p | p (Holm) | Significant |
|---|---|---|---|---|---|---|---|---|---|
| C3 | A vs. D | static | 4.13 | 5.58 | +1.45 [+0.06, +2.87] | 3 of 10 | 0.131 | 0.916 | no |
| C3 | A vs. D | dynamic | 10.31 | 11.30 | +0.98 [-1.05, +2.78] | 3 of 10 | 0.375 | 1.000 | no |
| C2 | A vs. B | static | 4.13 | 33.71 | +29.58 [+25.71, +33.00] | 0 of 10 | 0.002 | 0.025 | **yes** |
| C2 | A vs. B | dynamic | 10.31 | 17.29 | +6.98 [+3.58, +10.85] | 1 of 10 | 0.004 | 0.039 | **yes** |
| C1 | B vs. C | static | 33.71 | 40.79 | +7.08 [-1.25, +15.61] | 4 of 10 | 0.322 | 1.000 | no |
| C1 | B vs. C | dynamic | 17.29 | 41.55 | +24.25 [+13.28, +35.40] | 1 of 10 | 0.004 | 0.039 | **yes** |
| C4 | C vs. E | static | 40.79 | 44.26 | +3.47 [-4.13, +11.45] | 5 of 10 | 0.492 | 1.000 | no |
| C4 | C vs. E | dynamic | 41.55 | 43.42 | +1.88 [-11.39, +15.55] | 4 of 10 | 0.922 | 1.000 | no |
| C6 | A: static vs. dynamic | both | 4.13 | 10.31 | +6.18 [+3.96, +8.30] | 1 of 10 | 0.004 | 0.039 | **yes** |
| C6 | B: static vs. dynamic | both | 33.71 | 17.29 | -16.42 [-19.22, -13.28] | 10 of 10 | 0.002 | 0.025 | **yes** |
| C6 | C: static vs. dynamic | both | 40.79 | 41.55 | +0.76 [-9.18, +11.86] | 7 of 10 | 0.846 | 1.000 | no |
| C6 | D: static vs. dynamic | both | 5.58 | 11.30 | +5.71 [+3.69, +7.83] | 0 of 10 | 0.002 | 0.025 | **yes** |
| C6 | E: static vs. dynamic | both | 44.26 | 43.42 | -0.83 [-10.59, +8.84] | 5 of 10 | 0.846 | 1.000 | no |

## RPE, translation (cm/m): planned comparisons

| Question | Comparison | World | Mean, first | Mean, second | Difference [95 % interval] | Second lower in | p | p (Holm) | Significant |
|---|---|---|---|---|---|---|---|---|---|
| C3 | A vs. D | static | 2.18 | 1.57 | -0.60 [-0.91, -0.29] | 9 of 10 | 0.010 | 0.068 | no |
| C3 | A vs. D | dynamic | 3.40 | 2.98 | -0.42 [-0.64, -0.19] | 8 of 10 | 0.014 | 0.082 | no |
| C2 | A vs. B | static | 2.18 | 7.25 | +5.07 [+3.58, +6.61] | 0 of 10 | 0.002 | 0.025 | **yes** |
| C2 | A vs. B | dynamic | 3.40 | 16.16 | +12.76 [+9.90, +14.93] | 0 of 10 | 0.002 | 0.025 | **yes** |
| C1 | B vs. C | static | 7.25 | 16.82 | +9.57 [+6.68, +12.57] | 0 of 10 | 0.002 | 0.025 | **yes** |
| C1 | B vs. C | dynamic | 16.16 | 17.83 | +1.67 [-0.65, +4.11] | 4 of 10 | 0.232 | 0.697 | no |
| C4 | C vs. E | static | 16.82 | 16.31 | -0.51 [-4.79, +3.27] | 4 of 10 | 0.922 | 1.000 | no |
| C4 | C vs. E | dynamic | 17.83 | 21.61 | +3.78 [+0.27, +7.60] | 2 of 10 | 0.084 | 0.336 | no |
| C6 | A: static vs. dynamic | both | 2.18 | 3.40 | +1.22 [+0.89, +1.50] | 0 of 10 | 0.002 | 0.025 | **yes** |
| C6 | B: static vs. dynamic | both | 7.25 | 16.16 | +8.91 [+6.82, +10.58] | 0 of 10 | 0.002 | 0.025 | **yes** |
| C6 | C: static vs. dynamic | both | 16.82 | 17.83 | +1.01 [-1.98, +4.14] | 5 of 10 | 0.625 | 1.000 | no |
| C6 | D: static vs. dynamic | both | 1.57 | 2.98 | +1.40 [+1.24, +1.55] | 0 of 10 | 0.002 | 0.025 | **yes** |
| C6 | E: static vs. dynamic | both | 16.31 | 21.61 | +5.30 [+1.59, +9.05] | 1 of 10 | 0.037 | 0.186 | no |

## RPE, rotation (deg/m): planned comparisons

| Question | Comparison | World | Mean, first | Mean, second | Difference [95 % interval] | Second lower in | p | p (Holm) | Significant |
|---|---|---|---|---|---|---|---|---|---|
| C3 | A vs. D | static | 1.15 | 0.20 | -0.94 [-1.12, -0.80] | 10 of 10 | 0.002 | 0.025 | **yes** |
| C3 | A vs. D | dynamic | 1.19 | 0.27 | -0.91 [-1.10, -0.72] | 10 of 10 | 0.002 | 0.025 | **yes** |
| C2 | A vs. B | static | 1.15 | 0.44 | -0.71 [-0.89, -0.54] | 10 of 10 | 0.002 | 0.025 | **yes** |
| C2 | A vs. B | dynamic | 1.19 | 0.49 | -0.70 [-0.91, -0.49] | 10 of 10 | 0.002 | 0.025 | **yes** |
| C1 | B vs. C | static | 0.44 | 2.62 | +2.19 [+1.75, +2.67] | 0 of 10 | 0.002 | 0.025 | **yes** |
| C1 | B vs. C | dynamic | 0.49 | 2.21 | +1.72 [+1.47, +1.95] | 0 of 10 | 0.002 | 0.025 | **yes** |
| C4 | C vs. E | static | 2.62 | 1.80 | -0.83 [-1.41, -0.32] | 9 of 10 | 0.010 | 0.068 | no |
| C4 | C vs. E | dynamic | 2.21 | 1.99 | -0.21 [-0.61, +0.27] | 7 of 10 | 0.232 | 1.000 | no |
| C6 | A: static vs. dynamic | both | 1.15 | 1.19 | +0.04 [-0.07, +0.16] | 5 of 10 | 0.557 | 1.000 | no |
| C6 | B: static vs. dynamic | both | 0.44 | 0.49 | +0.05 [-0.05, +0.15] | 3 of 10 | 0.375 | 1.000 | no |
| C6 | C: static vs. dynamic | both | 2.62 | 2.21 | -0.42 [-0.92, +0.07] | 6 of 10 | 0.275 | 1.000 | no |
| C6 | D: static vs. dynamic | both | 0.20 | 0.27 | +0.07 [+0.03, +0.11] | 2 of 10 | 0.020 | 0.117 | no |
| C6 | E: static vs. dynamic | both | 1.80 | 1.99 | +0.20 [-0.06, +0.56] | 4 of 10 | 0.432 | 1.000 | no |

## SLAM heading error (deg): planned comparisons

| Question | Comparison | World | Mean, first | Mean, second | Difference [95 % interval] | Second lower in | p | p (Holm) | Significant |
|---|---|---|---|---|---|---|---|---|---|
| C3 | A vs. D | static | 0.92 | 0.38 | -0.54 [-0.67, -0.40] | 10 of 10 | 0.002 | 0.025 | **yes** |
| C3 | A vs. D | dynamic | 0.94 | 0.38 | -0.56 [-0.66, -0.45] | 10 of 10 | 0.002 | 0.025 | **yes** |
| C2 | A vs. B | static | 0.92 | 0.53 | -0.39 [-0.56, -0.22] | 8 of 10 | 0.010 | 0.078 | no |
| C2 | A vs. B | dynamic | 0.94 | 0.57 | -0.37 [-0.49, -0.23] | 9 of 10 | 0.004 | 0.035 | **yes** |
| C1 | B vs. C | static | 0.53 | 8.18 | +7.66 [+6.44, +8.94] | 0 of 10 | 0.002 | 0.025 | **yes** |
| C1 | B vs. C | dynamic | 0.57 | 5.93 | +5.36 [+3.74, +7.25] | 0 of 10 | 0.002 | 0.025 | **yes** |
| C4 | C vs. E | static | 8.18 | 7.53 | -0.65 [-2.87, +1.62] | 4 of 10 | 0.846 | 1.000 | no |
| C4 | C vs. E | dynamic | 5.93 | 6.65 | +0.72 [-1.80, +3.28] | 3 of 10 | 0.375 | 1.000 | no |
| C6 | A: static vs. dynamic | both | 0.92 | 0.94 | +0.02 [-0.04, +0.07] | 3 of 10 | 0.492 | 1.000 | no |
| C6 | B: static vs. dynamic | both | 0.53 | 0.57 | +0.04 [-0.11, +0.19] | 4 of 10 | 0.557 | 1.000 | no |
| C6 | C: static vs. dynamic | both | 8.18 | 5.93 | -2.25 [-3.69, -0.67] | 8 of 10 | 0.027 | 0.191 | no |
| C6 | D: static vs. dynamic | both | 0.38 | 0.38 | -0.00 [-0.07, +0.06] | 3 of 10 | 1.000 | 1.000 | no |
| C6 | E: static vs. dynamic | both | 7.53 | 6.65 | -0.88 [-3.06, +1.41] | 6 of 10 | 0.492 | 1.000 | no |

## Map error (cm): planned comparisons

| Question | Comparison | World | Mean, first | Mean, second | Difference [95 % interval] | Second lower in | p | p (Holm) | Significant |
|---|---|---|---|---|---|---|---|---|---|
| C3 | A vs. D | static | 3.43 | 4.23 | +0.80 [+0.20, +1.34] | 1 of 10 | 0.037 | 0.223 | no |
| C3 | A vs. D | dynamic | 5.96 | 6.36 | +0.40 [-0.32, +1.03] | 3 of 10 | 0.322 | 1.000 | no |
| C2 | A vs. B | static | 3.43 | 13.94 | +10.51 [+9.04, +11.92] | 0 of 10 | 0.002 | 0.025 | **yes** |
| C2 | A vs. B | dynamic | 5.96 | 8.36 | +2.41 [+0.78, +4.25] | 3 of 10 | 0.027 | 0.191 | no |
| C1 | B vs. C | static | 13.94 | 22.32 | +8.38 [+4.89, +11.74] | 1 of 10 | 0.004 | 0.035 | **yes** |
| C1 | B vs. C | dynamic | 8.36 | 22.71 | +14.34 [+9.12, +19.43] | 1 of 10 | 0.004 | 0.035 | **yes** |
| C4 | C vs. E | static | 22.32 | 24.88 | +2.56 [-0.68, +5.76] | 5 of 10 | 0.232 | 1.000 | no |
| C4 | C vs. E | dynamic | 22.71 | 24.96 | +2.25 [-4.59, +9.82] | 4 of 10 | 0.846 | 1.000 | no |
| C6 | A: static vs. dynamic | both | 3.43 | 5.96 | +2.53 [+1.97, +3.09] | 0 of 10 | 0.002 | 0.025 | **yes** |
| C6 | B: static vs. dynamic | both | 13.94 | 8.36 | -5.58 [-6.82, -4.27] | 10 of 10 | 0.002 | 0.025 | **yes** |
| C6 | C: static vs. dynamic | both | 22.32 | 22.71 | +0.38 [-4.18, +5.37] | 7 of 10 | 1.000 | 1.000 | no |
| C6 | D: static vs. dynamic | both | 4.23 | 6.36 | +2.13 [+1.26, +3.15] | 0 of 10 | 0.002 | 0.025 | **yes** |
| C6 | E: static vs. dynamic | both | 24.88 | 24.96 | +0.08 [-4.37, +4.77] | 5 of 10 | 0.922 | 1.000 | no |

## Odometry ATE (before SLAM) (cm): planned comparisons

| Question | Comparison | World | Mean, first | Mean, second | Difference [95 % interval] | Second lower in | p | p (Holm) | Significant |
|---|---|---|---|---|---|---|---|---|---|
| C3 | A vs. D | static | 58.4 | 18.0 | -40.4 [-58.7, -22.5] | 9 of 10 | 0.006 | 0.047 | **yes** |
| C3 | A vs. D | dynamic | 58.4 | 18.0 | -40.4 [-58.7, -22.4] | 9 of 10 | 0.006 | 0.047 | **yes** |
| C2 | A vs. B | static | 58.4 | 47.4 | -11.0 [-26.2, +3.0] | 6 of 10 | 0.322 | 1.000 | no |
| C2 | A vs. B | dynamic | 58.4 | 49.7 | -8.7 [-30.4, +10.7] | 5 of 10 | 0.492 | 1.000 | no |
| C1 | B vs. C | static | 47.4 | 43.7 | -3.7 [-11.1, +5.0] | 6 of 10 | 0.275 | 1.000 | no |
| C1 | B vs. C | dynamic | 49.7 | 49.9 | +0.2 [-12.3, +15.5] | 6 of 10 | 0.695 | 1.000 | no |
| C4 | C vs. E | static | 43.7 | 36.1 | -7.6 [-16.2, +1.4] | 7 of 10 | 0.131 | 0.785 | no |
| C4 | C vs. E | dynamic | 49.9 | 45.0 | -4.9 [-18.9, +7.4] | 4 of 10 | 0.770 | 1.000 | no |

## Odometry heading error (deg): planned comparisons

| Question | Comparison | World | Mean, first | Mean, second | Difference [95 % interval] | Second lower in | p | p (Holm) | Significant |
|---|---|---|---|---|---|---|---|---|---|
| C3 | A vs. D | static | 6.82 | 2.35 | -4.48 [-6.91, -2.22] | 9 of 10 | 0.006 | 0.023 | **yes** |
| C3 | A vs. D | dynamic | 6.82 | 2.35 | -4.48 [-6.91, -2.22] | 9 of 10 | 0.006 | 0.023 | **yes** |
| C2 | A vs. B | static | 6.82 | 2.56 | -4.27 [-6.34, -2.47] | 10 of 10 | 0.002 | 0.016 | **yes** |
| C2 | A vs. B | dynamic | 6.82 | 2.66 | -4.17 [-6.26, -2.40] | 10 of 10 | 0.002 | 0.016 | **yes** |
| C1 | B vs. C | static | 2.56 | 10.01 | +7.45 [+6.17, +8.75] | 0 of 10 | 0.002 | 0.016 | **yes** |
| C1 | B vs. C | dynamic | 2.66 | 6.93 | +4.27 [+2.75, +5.81] | 0 of 10 | 0.002 | 0.016 | **yes** |
| C4 | C vs. E | static | 10.01 | 7.42 | -2.58 [-4.47, -0.66] | 7 of 10 | 0.084 | 0.168 | no |
| C4 | C vs. E | dynamic | 6.93 | 6.67 | -0.26 [-2.40, +1.85] | 5 of 10 | 0.846 | 0.846 | no |

Wilcoxon signed-rank test, exact, two-sided, paired by seed (smallest possible p with 10 seeds: 0.002); Holm correction within each metric; significant = p (Holm) < 0.05.
