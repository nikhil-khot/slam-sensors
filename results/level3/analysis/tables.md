<!-- Written by Code/evaluation/analyze_level3.py; don't edit by hand. -->

# Level 3: tables

Mean ± standard deviation over the 10 noise seeds. Tests: Wilcoxon signed-rank, exact, two-sided, paired by seed; Holm correction within each metric and task; significant = p (Holm) < 0.05. Findings in words: [`../summary.md`](../summary.md).

## 6.1 Full fusion: Config F (wheels + IMU + camera) vs. D (wheels + IMU)

| Runs | SLAM ATE (cm) | RPE (cm/m) | Heading error (°) | Map error (cm) | Ghost cells | Odometry ATE (cm) | Odometry heading error (°) | Failure flag |
|---|---|---|---|---|---|---|---|---|
| A, static | **4.13 ± 1.15** | 2.18 ± 0.45 | 0.92 ± 0.18 | 3.43 ± 0.53 | 0 ± 0 | 58.4 ± 28.4 | 6.82 ± 3.27 | 0 of 10 |
| D, static | **5.58 ± 2.25** | 1.57 ± 0.24 | 0.38 ± 0.14 | 4.23 ± 0.78 | 0 ± 0 | 18.0 ± 12.3 | 2.35 ± 1.56 | 0 of 10 |
| F, static | **5.93 ± 2.27** | 1.98 ± 0.71 | 0.29 ± 0.06 | 4.21 ± 1.06 | 1 ± 3 | 10.6 ± 5.5 | 1.32 ± 0.75 | 0 of 10 |
| A, dynamic | **10.31 ± 3.28** | 3.40 ± 0.42 | 0.94 ± 0.15 | 5.96 ± 1.00 | 230 ± 8 | 58.4 ± 28.4 | 6.82 ± 3.27 | 0 of 10 |
| D, dynamic | **11.30 ± 2.91** | 2.98 ± 0.35 | 0.38 ± 0.07 | 6.36 ± 1.31 | 232 ± 13 | 18.0 ± 12.3 | 2.35 ± 1.57 | 0 of 10 |
| F, dynamic | **9.79 ± 2.67** | 2.86 ± 0.40 | 0.34 ± 0.07 | 6.05 ± 1.63 | 225 ± 9 | 10.0 ± 4.9 | 1.00 ± 0.61 | 0 of 10 |

**SLAM ATE (cm)**

| Comparison | Mean, first | Mean, second | Difference [95 % interval] | Second lower in | p | p (Holm) | Significant |
|---|---|---|---|---|---|---|---|
| D vs. F, static | 5.58 | 5.93 | +0.35 [-1.23, +1.83] | 4 of 10 | 0.625 | 0.625 | no |
| D vs. F, dynamic | 11.30 | 9.79 | -1.51 [-3.95, +1.06] | 6 of 10 | 0.275 | 0.551 | no |

**RPE, translation (cm/m)**

| Comparison | Mean, first | Mean, second | Difference [95 % interval] | Second lower in | p | p (Holm) | Significant |
|---|---|---|---|---|---|---|---|
| D vs. F, static | 1.57 | 1.98 | +0.41 [+0.01, +0.82] | 4 of 10 | 0.084 | 0.168 | no |
| D vs. F, dynamic | 2.98 | 2.86 | -0.12 [-0.32, +0.12] | 7 of 10 | 0.322 | 0.322 | no |

**SLAM heading error (°)**

| Comparison | Mean, first | Mean, second | Difference [95 % interval] | Second lower in | p | p (Holm) | Significant |
|---|---|---|---|---|---|---|---|
| D vs. F, static | 0.38 | 0.29 | -0.09 [-0.18, -0.00] | 7 of 10 | 0.160 | 0.320 | no |
| D vs. F, dynamic | 0.38 | 0.34 | -0.04 [-0.11, +0.05] | 6 of 10 | 0.375 | 0.375 | no |

**Map error (cm)**

| Comparison | Mean, first | Mean, second | Difference [95 % interval] | Second lower in | p | p (Holm) | Significant |
|---|---|---|---|---|---|---|---|
| D vs. F, static | 4.23 | 4.21 | -0.02 [-0.69, +0.67] | 6 of 10 | 1.000 | 1.000 | no |
| D vs. F, dynamic | 6.36 | 6.05 | -0.31 [-1.84, +1.12] | 5 of 10 | 0.922 | 1.000 | no |

**Odometry ATE (before SLAM) (cm)**

| Comparison | Mean, first | Mean, second | Difference [95 % interval] | Second lower in | p | p (Holm) | Significant |
|---|---|---|---|---|---|---|---|
| D vs. F, static | 18.0 | 10.6 | -7.4 [-12.7, -2.5] | 8 of 10 | 0.027 | 0.027 | **yes** |
| D vs. F, dynamic | 18.0 | 10.0 | -8.0 [-13.5, -3.3] | 9 of 10 | 0.004 | 0.008 | **yes** |

**Odometry heading error (°)**

| Comparison | Mean, first | Mean, second | Difference [95 % interval] | Second lower in | p | p (Holm) | Significant |
|---|---|---|---|---|---|---|---|
| D vs. F, static | 2.35 | 1.32 | -1.03 [-1.70, -0.39] | 8 of 10 | 0.020 | 0.020 | **yes** |
| D vs. F, dynamic | 2.35 | 1.00 | -1.35 [-2.06, -0.79] | 10 of 10 | 0.002 | 0.004 | **yes** |

## 6.4 Noise sweep: A (wheels) vs. D (wheels + IMU)

| Runs | SLAM ATE (cm) | RPE (cm/m) | Heading error (°) | Map error (cm) | Ghost cells | Odometry ATE (cm) | Odometry heading error (°) | Failure flag |
|---|---|---|---|---|---|---|---|---|
| A, static, noise ×0.5 | **4.42 ± 1.31** | 1.55 ± 0.22 | 0.52 ± 0.12 | 3.59 ± 0.53 | 0 ± 0 | 29.4 ± 14.2 | 3.43 ± 1.68 | 0 of 10 |
| D, static, noise ×0.5 | **4.15 ± 0.83** | 1.13 ± 0.16 | 0.27 ± 0.13 | 3.48 ± 0.30 | 0 ± 0 | 8.7 ± 5.3 | 1.11 ± 0.59 | 0 of 10 |
| A, static, noise ×1 | **4.13 ± 1.15** | 2.18 ± 0.45 | 0.92 ± 0.18 | 3.43 ± 0.53 | 0 ± 0 | 58.4 ± 28.4 | 6.82 ± 3.27 | 0 of 10 |
| D, static, noise ×1 | **5.58 ± 2.25** | 1.57 ± 0.24 | 0.38 ± 0.14 | 4.23 ± 0.78 | 0 ± 0 | 18.0 ± 12.3 | 2.35 ± 1.56 | 0 of 10 |
| A, static, noise ×2 | **6.91 ± 2.90** | 3.77 ± 0.93 | 1.67 ± 0.27 | 4.75 ± 1.02 | 1 ± 4 | 112.7 ± 55.8 | 13.37 ± 6.37 | 0 of 10 |
| D, static, noise ×2 | **7.36 ± 2.30** | 1.99 ± 0.47 | 0.63 ± 0.35 | 4.82 ± 1.16 | 1 ± 3 | 55.5 ± 48.8 | 7.76 ± 6.96 | 0 of 10 |
| A, static, noise ×4 | **10.03 ± 2.29** | 6.52 ± 1.17 | 3.24 ± 0.34 | 6.50 ± 1.19 | 2 ± 7 | 209.1 ± 105.3 | 25.84 ± 12.22 | 0 of 10 |
| D, static, noise ×4 | **8.89 ± 5.09** | 3.77 ± 1.53 | 1.30 ± 0.90 | 5.81 ± 1.62 | 5 ± 12 | 199.0 ± 200.9 | 28.11 ± 28.60 | 0 of 10 |
| A, dynamic, noise ×0.5 | **8.12 ± 2.98** | 3.11 ± 0.63 | 0.57 ± 0.13 | 4.61 ± 1.05 | 226 ± 10 | 29.4 ± 14.2 | 3.43 ± 1.68 | 0 of 10 |
| D, dynamic, noise ×0.5 | **9.46 ± 3.03** | 2.71 ± 0.49 | 0.43 ± 0.20 | 5.22 ± 1.31 | 228 ± 9 | 8.7 ± 5.3 | 1.11 ± 0.59 | 0 of 10 |
| A, dynamic, noise ×1 | **10.31 ± 3.28** | 3.40 ± 0.42 | 0.94 ± 0.15 | 5.96 ± 1.00 | 230 ± 8 | 58.4 ± 28.4 | 6.82 ± 3.27 | 0 of 10 |
| D, dynamic, noise ×1 | **11.30 ± 2.91** | 2.98 ± 0.35 | 0.38 ± 0.07 | 6.36 ± 1.31 | 232 ± 13 | 18.0 ± 12.3 | 2.35 ± 1.57 | 0 of 10 |
| A, dynamic, noise ×2 | **8.62 ± 2.33** | 4.34 ± 1.03 | 1.75 ± 0.28 | 6.02 ± 1.13 | 223 ± 10 | 112.7 ± 55.8 | 13.37 ± 6.37 | 0 of 10 |
| D, dynamic, noise ×2 | **9.19 ± 2.38** | 3.10 ± 0.50 | 0.70 ± 0.34 | 6.31 ± 1.51 | 222 ± 10 | 55.5 ± 48.9 | 7.76 ± 6.97 | 0 of 10 |
| A, dynamic, noise ×4 | **10.45 ± 1.96** | 6.33 ± 1.15 | 3.13 ± 0.35 | 6.73 ± 0.87 | 220 ± 13 | 209.0 ± 105.3 | 25.84 ± 12.22 | 0 of 10 |
| D, dynamic, noise ×4 | **10.27 ± 4.99** | 4.36 ± 1.35 | 1.29 ± 0.71 | 6.71 ± 2.39 | 218 ± 9 | 198.9 ± 200.8 | 28.10 ± 28.60 | 0 of 10 |

**SLAM ATE (cm)**

| Comparison | Mean, first | Mean, second | Difference [95 % interval] | Second lower in | p | p (Holm) | Significant |
|---|---|---|---|---|---|---|---|
| A vs. D, static, noise ×0.5 | 4.42 | 4.15 | -0.26 [-0.99, +0.49] | 5 of 10 | 0.625 | 1.000 | no |
| A vs. D, static, noise ×1 | 4.13 | 5.58 | +1.45 [+0.06, +2.87] | 3 of 10 | 0.131 | 1.000 | no |
| A vs. D, static, noise ×2 | 6.91 | 7.36 | +0.45 [-2.19, +2.89] | 5 of 10 | 0.557 | 1.000 | no |
| A vs. D, static, noise ×4 | 10.03 | 8.89 | -1.14 [-3.65, +2.14] | 8 of 10 | 0.193 | 1.000 | no |
| A vs. D, dynamic, noise ×0.5 | 8.12 | 9.46 | +1.34 [-0.19, +2.97] | 4 of 10 | 0.322 | 1.000 | no |
| A vs. D, dynamic, noise ×1 | 10.31 | 11.30 | +0.98 [-1.05, +2.78] | 3 of 10 | 0.375 | 1.000 | no |
| A vs. D, dynamic, noise ×2 | 8.62 | 9.19 | +0.57 [-0.84, +1.99] | 3 of 10 | 0.557 | 1.000 | no |
| A vs. D, dynamic, noise ×4 | 10.45 | 10.27 | -0.18 [-2.98, +2.89] | 7 of 10 | 0.695 | 1.000 | no |

**RPE, translation (cm/m)**

| Comparison | Mean, first | Mean, second | Difference [95 % interval] | Second lower in | p | p (Holm) | Significant |
|---|---|---|---|---|---|---|---|
| A vs. D, static, noise ×0.5 | 1.55 | 1.13 | -0.42 [-0.57, -0.30] | 10 of 10 | 0.002 | 0.016 | **yes** |
| A vs. D, static, noise ×1 | 2.18 | 1.57 | -0.60 [-0.91, -0.29] | 9 of 10 | 0.010 | 0.049 | **yes** |
| A vs. D, static, noise ×2 | 3.77 | 1.99 | -1.77 [-2.29, -1.37] | 10 of 10 | 0.002 | 0.016 | **yes** |
| A vs. D, static, noise ×4 | 6.52 | 3.77 | -2.75 [-3.90, -1.38] | 9 of 10 | 0.010 | 0.049 | **yes** |
| A vs. D, dynamic, noise ×0.5 | 3.11 | 2.71 | -0.41 [-0.91, +0.20] | 9 of 10 | 0.084 | 0.084 | no |
| A vs. D, dynamic, noise ×1 | 3.40 | 2.98 | -0.42 [-0.64, -0.19] | 8 of 10 | 0.014 | 0.049 | **yes** |
| A vs. D, dynamic, noise ×2 | 4.34 | 3.10 | -1.23 [-1.74, -0.71] | 9 of 10 | 0.004 | 0.023 | **yes** |
| A vs. D, dynamic, noise ×4 | 6.33 | 4.36 | -1.97 [-3.12, -0.87] | 8 of 10 | 0.014 | 0.049 | **yes** |

**SLAM heading error (°)**

| Comparison | Mean, first | Mean, second | Difference [95 % interval] | Second lower in | p | p (Holm) | Significant |
|---|---|---|---|---|---|---|---|
| A vs. D, static, noise ×0.5 | 0.52 | 0.27 | -0.25 [-0.36, -0.15] | 10 of 10 | 0.002 | 0.016 | **yes** |
| A vs. D, static, noise ×1 | 0.92 | 0.38 | -0.54 [-0.67, -0.40] | 10 of 10 | 0.002 | 0.016 | **yes** |
| A vs. D, static, noise ×2 | 1.67 | 0.63 | -1.04 [-1.24, -0.85] | 10 of 10 | 0.002 | 0.016 | **yes** |
| A vs. D, static, noise ×4 | 3.24 | 1.30 | -1.94 [-2.41, -1.40] | 10 of 10 | 0.002 | 0.016 | **yes** |
| A vs. D, dynamic, noise ×0.5 | 0.57 | 0.43 | -0.14 [-0.27, +0.01] | 8 of 10 | 0.131 | 0.131 | no |
| A vs. D, dynamic, noise ×1 | 0.94 | 0.38 | -0.56 [-0.66, -0.45] | 10 of 10 | 0.002 | 0.016 | **yes** |
| A vs. D, dynamic, noise ×2 | 1.75 | 0.70 | -1.05 [-1.25, -0.85] | 10 of 10 | 0.002 | 0.016 | **yes** |
| A vs. D, dynamic, noise ×4 | 3.13 | 1.29 | -1.83 [-2.25, -1.42] | 10 of 10 | 0.002 | 0.016 | **yes** |

**Odometry ATE (before SLAM) (cm)**

| Comparison | Mean, first | Mean, second | Difference [95 % interval] | Second lower in | p | p (Holm) | Significant |
|---|---|---|---|---|---|---|---|
| A vs. D, static, noise ×0.5 | 29.4 | 8.7 | -20.7 [-29.5, -12.1] | 10 of 10 | 0.002 | 0.016 | **yes** |
| A vs. D, static, noise ×1 | 58.4 | 18.0 | -40.4 [-58.7, -22.5] | 9 of 10 | 0.006 | 0.035 | **yes** |
| A vs. D, static, noise ×2 | 112.7 | 55.5 | -57.2 [-98.1, -10.9] | 9 of 10 | 0.037 | 0.148 | no |
| A vs. D, static, noise ×4 | 209.1 | 199.0 | -10.1 [-131.0, +119.1] | 7 of 10 | 0.625 | 1.000 | no |
| A vs. D, dynamic, noise ×0.5 | 29.4 | 8.7 | -20.7 [-29.5, -12.1] | 9 of 10 | 0.004 | 0.027 | **yes** |
| A vs. D, dynamic, noise ×1 | 58.4 | 18.0 | -40.4 [-58.7, -22.4] | 9 of 10 | 0.006 | 0.035 | **yes** |
| A vs. D, dynamic, noise ×2 | 112.7 | 55.5 | -57.2 [-98.1, -10.9] | 9 of 10 | 0.037 | 0.148 | no |
| A vs. D, dynamic, noise ×4 | 209.0 | 198.9 | -10.1 [-131.0, +119.0] | 7 of 10 | 0.625 | 1.000 | no |

**Odometry heading error (°)**

| Comparison | Mean, first | Mean, second | Difference [95 % interval] | Second lower in | p | p (Holm) | Significant |
|---|---|---|---|---|---|---|---|
| A vs. D, static, noise ×0.5 | 3.43 | 1.11 | -2.32 [-3.47, -1.25] | 9 of 10 | 0.006 | 0.047 | **yes** |
| A vs. D, static, noise ×1 | 6.82 | 2.35 | -4.48 [-6.91, -2.22] | 9 of 10 | 0.006 | 0.047 | **yes** |
| A vs. D, static, noise ×2 | 13.37 | 7.76 | -5.61 [-11.53, +0.88] | 8 of 10 | 0.105 | 0.422 | no |
| A vs. D, static, noise ×4 | 25.84 | 28.11 | +2.27 [-15.52, +21.54] | 6 of 10 | 1.000 | 1.000 | no |
| A vs. D, dynamic, noise ×0.5 | 3.43 | 1.11 | -2.32 [-3.48, -1.25] | 9 of 10 | 0.006 | 0.047 | **yes** |
| A vs. D, dynamic, noise ×1 | 6.82 | 2.35 | -4.48 [-6.91, -2.22] | 9 of 10 | 0.006 | 0.047 | **yes** |
| A vs. D, dynamic, noise ×2 | 13.37 | 7.76 | -5.61 [-11.53, +0.88] | 8 of 10 | 0.105 | 0.422 | no |
| A vs. D, dynamic, noise ×4 | 25.84 | 28.10 | +2.27 [-15.53, +21.53] | 6 of 10 | 1.000 | 1.000 | no |

## 6.2 Random obstacles and long corridor: Configs A and D

| Runs | SLAM ATE (cm) | RPE (cm/m) | Heading error (°) | Map error (cm) | Ghost cells | Odometry ATE (cm) | Odometry heading error (°) | Failure flag |
|---|---|---|---|---|---|---|---|---|
| A, static | **4.13 ± 1.15** | 2.18 ± 0.45 | 0.92 ± 0.18 | 3.43 ± 0.53 | 0 ± 0 | 58.4 ± 28.4 | 6.82 ± 3.27 | 0 of 10 |
| D, static | **5.58 ± 2.25** | 1.57 ± 0.24 | 0.38 ± 0.14 | 4.23 ± 0.78 | 0 ± 0 | 18.0 ± 12.3 | 2.35 ± 1.56 | 0 of 10 |
| A, dynamic | **10.31 ± 3.28** | 3.40 ± 0.42 | 0.94 ± 0.15 | 5.96 ± 1.00 | 230 ± 8 | 58.4 ± 28.4 | 6.82 ± 3.27 | 0 of 10 |
| D, dynamic | **11.30 ± 2.91** | 2.98 ± 0.35 | 0.38 ± 0.07 | 6.36 ± 1.31 | 232 ± 13 | 18.0 ± 12.3 | 2.35 ± 1.57 | 0 of 10 |
| A, random | **7.87 ± 3.14** | 3.09 ± 0.54 | 0.94 ± 0.14 | 6.14 ± 1.84 | 138 ± 8 | 58.4 ± 28.4 | 6.82 ± 3.27 | 0 of 10 |
| D, random | **8.04 ± 3.33** | 2.53 ± 0.50 | 0.36 ± 0.08 | 5.94 ± 1.63 | 140 ± 13 | 18.0 ± 12.2 | 2.35 ± 1.56 | 0 of 10 |
| A, corridor | **91.14 ± 14.75** | 19.26 ± 6.94 | 0.89 ± 0.13 | 6.59 ± 1.10 | 0 ± 0 | 96.5 ± 63.1 | 8.87 ± 5.65 | 1 of 10 |
| D, corridor | **91.94 ± 15.60** | 20.35 ± 9.10 | 0.27 ± 0.11 | 6.76 ± 1.06 | 0 ± 0 | 50.5 ± 26.5 | 4.20 ± 2.57 | 1 of 10 |

Corridor: error along the corridor (estimated minus true x, cm; mean ± standard deviation over 10 seeds)

| Config | | far end (x = 18.8 m) | back at the start |
|---|---|---|---|
| A | SLAM | -113.6 ± 10.8 | -3.9 ± 2.9 |
| A | odometry | -22.7 ± 10.5 | +34.1 ± 63.8 |
| D | SLAM | -117.4 ± 12.0 | -3.4 ± 3.6 |
| D | odometry | -14.8 ± 5.4 | +6.8 ± 13.6 |

**SLAM ATE (cm)**

| Comparison | Mean, first | Mean, second | Difference [95 % interval] | Second lower in | p | p (Holm) | Significant |
|---|---|---|---|---|---|---|---|
| A vs. D, random | 7.87 | 8.04 | +0.18 [-2.17, +2.24] | 4 of 10 | 0.846 | 1.000 | no |
| A vs. D, corridor | 91.14 | 91.94 | +0.80 [-12.37, +13.85] | 5 of 10 | 1.000 | 1.000 | no |
| A: static vs. random | 4.13 | 7.87 | +3.74 [+1.69, +5.66] | 2 of 10 | 0.020 | 0.117 | no |
| A: dynamic vs. random | 10.31 | 7.87 | -2.44 [-5.27, +0.58] | 7 of 10 | 0.232 | 0.697 | no |
| D: static vs. random | 5.58 | 8.04 | +2.46 [+0.18, +5.02] | 3 of 10 | 0.105 | 0.527 | no |
| D: dynamic vs. random | 11.30 | 8.04 | -3.25 [-5.99, +0.19] | 8 of 10 | 0.131 | 0.527 | no |

**RPE, translation (cm/m)**

| Comparison | Mean, first | Mean, second | Difference [95 % interval] | Second lower in | p | p (Holm) | Significant |
|---|---|---|---|---|---|---|---|
| A vs. D, random | 3.09 | 2.53 | -0.55 [-0.88, -0.23] | 8 of 10 | 0.020 | 0.078 | no |
| A vs. D, corridor | 19.26 | 20.35 | +1.08 [-5.73, +8.07] | 5 of 10 | 0.922 | 0.922 | no |
| A: static vs. random | 2.18 | 3.09 | +0.91 [+0.65, +1.19] | 0 of 10 | 0.002 | 0.012 | **yes** |
| A: dynamic vs. random | 3.40 | 3.09 | -0.31 [-0.63, +0.03] | 8 of 10 | 0.105 | 0.211 | no |
| D: static vs. random | 1.57 | 2.53 | +0.96 [+0.64, +1.32] | 0 of 10 | 0.002 | 0.012 | **yes** |
| D: dynamic vs. random | 2.98 | 2.53 | -0.45 [-0.73, -0.14] | 8 of 10 | 0.027 | 0.082 | no |

**SLAM heading error (°)**

| Comparison | Mean, first | Mean, second | Difference [95 % interval] | Second lower in | p | p (Holm) | Significant |
|---|---|---|---|---|---|---|---|
| A vs. D, random | 0.94 | 0.36 | -0.59 [-0.66, -0.51] | 10 of 10 | 0.002 | 0.012 | **yes** |
| A vs. D, corridor | 0.89 | 0.27 | -0.63 [-0.73, -0.52] | 10 of 10 | 0.002 | 0.012 | **yes** |
| A: static vs. random | 0.92 | 0.94 | +0.03 [-0.02, +0.07] | 4 of 10 | 0.275 | 1.000 | no |
| A: dynamic vs. random | 0.94 | 0.94 | +0.01 [-0.02, +0.04] | 4 of 10 | 0.770 | 1.000 | no |
| D: static vs. random | 0.38 | 0.36 | -0.02 [-0.12, +0.08] | 5 of 10 | 0.922 | 1.000 | no |
| D: dynamic vs. random | 0.38 | 0.36 | -0.02 [-0.09, +0.06] | 5 of 10 | 0.770 | 1.000 | no |

**Map error (cm)**

| Comparison | Mean, first | Mean, second | Difference [95 % interval] | Second lower in | p | p (Holm) | Significant |
|---|---|---|---|---|---|---|---|
| A vs. D, random | 6.14 | 5.94 | -0.20 [-1.21, +0.70] | 5 of 10 | 0.770 | 1.000 | no |
| A vs. D, corridor | 6.59 | 6.76 | +0.17 [-0.85, +1.07] | 4 of 10 | 0.625 | 1.000 | no |
| A: static vs. random | 3.43 | 6.14 | +2.71 [+1.48, +3.91] | 1 of 10 | 0.004 | 0.023 | **yes** |
| A: dynamic vs. random | 5.96 | 6.14 | +0.18 [-1.01, +1.35] | 5 of 10 | 0.922 | 1.000 | no |
| D: static vs. random | 4.23 | 5.94 | +1.71 [+0.56, +2.83] | 3 of 10 | 0.027 | 0.137 | no |
| D: dynamic vs. random | 6.36 | 5.94 | -0.42 [-1.67, +0.96] | 6 of 10 | 0.625 | 1.000 | no |

**Odometry ATE (before SLAM) (cm)**

| Comparison | Mean, first | Mean, second | Difference [95 % interval] | Second lower in | p | p (Holm) | Significant |
|---|---|---|---|---|---|---|---|
| A vs. D, random | 58.4 | 18.0 | -40.4 [-58.7, -22.4] | 9 of 10 | 0.006 | 0.035 | **yes** |
| A vs. D, corridor | 96.5 | 50.5 | -46.0 [-81.5, -13.1] | 7 of 10 | 0.027 | 0.137 | no |
| A: static vs. random | 58.4 | 58.4 | +0.0 [-0.0, +0.0] | 5 of 10 | 1.000 | 1.000 | no |
| A: dynamic vs. random | 58.4 | 58.4 | +0.0 [-0.0, +0.0] | 4 of 10 | 0.432 | 1.000 | no |
| D: static vs. random | 18.0 | 18.0 | +0.0 [-0.0, +0.0] | 4 of 10 | 0.322 | 1.000 | no |
| D: dynamic vs. random | 18.0 | 18.0 | +0.0 [-0.0, +0.0] | 5 of 10 | 0.922 | 1.000 | no |

**Odometry heading error (°)**

| Comparison | Mean, first | Mean, second | Difference [95 % interval] | Second lower in | p | p (Holm) | Significant |
|---|---|---|---|---|---|---|---|
| A vs. D, random | 6.82 | 2.35 | -4.48 [-6.92, -2.22] | 9 of 10 | 0.006 | 0.035 | **yes** |
| A vs. D, corridor | 8.87 | 4.20 | -4.67 [-8.24, -1.45] | 7 of 10 | 0.037 | 0.186 | no |
| A: static vs. random | 6.82 | 6.82 | +0.00 [-0.00, +0.00] | 4 of 10 | 0.232 | 0.930 | no |
| A: dynamic vs. random | 6.82 | 6.82 | +0.00 [-0.00, +0.00] | 3 of 10 | 0.232 | 0.930 | no |
| D: static vs. random | 2.35 | 2.35 | -0.00 [-0.01, +0.01] | 4 of 10 | 0.557 | 0.930 | no |
| D: dynamic vs. random | 2.35 | 2.35 | -0.00 [-0.00, +0.00] | 6 of 10 | 0.275 | 0.930 | no |
