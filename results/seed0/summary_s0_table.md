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
