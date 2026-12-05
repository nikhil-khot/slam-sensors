# Noise injection (Stage 3.1)

Adds realistic, **repeatable** sensor errors to a copy of an official bag. Pure Python (`rosbags` + numpy, in
`~/.venvs/slam-eval`); no ROS or Gazebo needed. Issue #9, Implementation Proposal (IP) §4.1.

```bash
PY=~/.venvs/slam-eval/bin/python
$PY Code/noise_injection/inject_noise.py static 1               # -> ~/bags/noisy/static_s1/   (~1.5 min, 1.5 GB)
$PY Code/noise_injection/inject_noise.py dynamic 1 --no-camera  # -> ~/bags/noisy/dynamic_s1_nocam/ (lidar configs, ~20 MB)
$PY Code/noise_injection/inject_noise.py static 1 --scale 2     # every noise magnitude x2 -> static_s1_x2 (Stage 6.4)
$PY Code/noise_injection/check_noise.py ~/bags/noisy/static_s1  # measured noise vs. the model (Markdown table)
bash Code/noise_injection/repeat_test.sh                        # same seed twice -> identical SHA-256
python3 -m pytest Code/noise_injection -q                       # unit tests of the model (system pytest)
```

- **Seeds start at 1.** Seed 0 is the clean official bag itself (no copy).
- The output has the same topics, QoS (incl. latched `/tf_static`), timestamps and message order as the official
  bag, and plays with `ros2 bag play` (rosbag2 metadata version 8; Humble can't read version 9).
- `noise.yaml` in the bag folder records the seed, scale, every model value, the drawn gyro bias, every slip event,
  the source bag's SHA-256, the commit and the noisy bag's own SHA-256.
- An existing output folder is never overwritten.

## Noise model

Noisy topics: `/odom`, `/imu`, `/scan`, `/camera/depth/image_raw`. Everything else (`/ground_truth`, `/tf_static`,
`/clock`, `/robot_description`, `/joint_states`, `/cmd_vel`, RGB image, camera info) is copied byte for byte.

| Sensor | Error | Value | Source |
|---|---|---|---|
| Wheel odometry `/odom` | Per-wheel distance scale error (1 + ε), ε redrawn every 1 s | ε ~ N(0, 0.02) | IP §4.1 (applied per wheel, see below) |
| | Slip events: reported distance drops for 0.3 s | ≈ 1 per 20 s (Poisson), drop U(30 %, 60 %) | IP §4.1 |
| IMU `/imu` gyro (x, y, z) | Constant bias per seed and axis | N(0, 0.005 rad/s) | IP §4.1 |
| | Slow bias random walk | 1e-4 rad/s/√s | **Assumption** (IP: "slow random walk", no value) |
| | White noise per sample (200 Hz) | σ = 2e-4 rad/s | Stock TurtleBot3 Waffle Gazebo model¹ |
| IMU accelerometer (x, y, z) | White noise per sample | σ = 1.7e-2 m/s² | Stock TurtleBot3 Waffle Gazebo model¹ |
| IMU orientation | Removed: `orientation_covariance[0] = -1` ("not provided", REP-145) | — | Design decision, see below |
| Lidar `/scan` | Gaussian range noise on beams with a return, clipped to [0.12, 3.5] m | σ = 0.01 m | IP §4.1; same as the stock Waffle model¹ |
| Depth `/camera/depth/image_raw` | Gaussian noise proportional to depth on valid pixels | σ = 0.01 · z | IP §4.1 |
| | Rounded to 1 mm | 0.001 m | Real RGB-D cameras report depth in whole mm (REP-118 16UC1); also halves the bag size |

¹ ROBOTIS `turtlebot3_simulations`, branch `humble`, `turtlebot3_gazebo/models/turtlebot3_waffle/model.sdf`:
IMU `angular_velocity` stddev `2e-4`, `linear_acceleration` stddev `1.7e-2`; lidar `hls_lfcd_lds` stddev `0.01`.

**Real lidar for comparison (design question D1):** the ROBOTIS e-Manual's LDS-01 page
(<https://emanual.robotis.com/docs/en/platform/turtlebot3/appendix_lds_01/>) lists distance accuracy ±15 mm at
0.12–0.5 m and ±5.0 % at 0.5–3.5 m (precision ±10 mm / ±3.5 %). So σ = 1 cm, like the stock simulation, is
optimistic beyond ~0.5 m: at 3 m the datasheet allows ±15 cm. *(Figures to double-check on the page before the
report cites them.)* `--scale` covers stronger noise.

## Design decisions

- **One random generator per stream**, `np.random.default_rng([seed, crc32(name)])` (`crc32`, not Python's
  `hash()`, which changes every run). Each message always draws the same number of values whatever its data, and
  messages are processed in recorded order, so a seed gives **byte-identical bags on every machine**. The bag also
  stores its own file name, so only bags in same-named folders can match (`repeat_test.sh` does this).
- **Odometry pose from the clean pose steps, not re-integrated velocities.** Integrating the 30 Hz twist alone is
  already ~2 cm off the clean pose with no noise (Gazebo integrates the wheels internally at the physics rate). So
  each message's pose step (relative to the previous message) is split into left/right wheel distances, each scaled
  by its factor, and chained onto the previous noisy pose. With zero noise the output equals the clean bag exactly
  (checked: `--scale 0`). The twist gets the same factors, so pose and twist stay consistent.
- **Scale error per wheel**, not one factor on v and ω: a wheel with a wrong radius changes both the distance and
  the turning, as on a real robot. Measured effect on speed: σ/√2 = 0.014.
- **IMU orientation removed.** Gazebo's IMU publishes the *true* attitude, i.e. the ground-truth heading. Left in,
  any filter could read the heading straight from the simulator. The EKF (3.2) integrates the gyro instead.
- **Slip lowers the reported distance**, as IP §4.1 states. (A real slipping wheel spins without moving the robot,
  so its encoder *over*-reports; flip the sign of the drop in `noise_model.py` if the team prefers that.)
- **`--scale k`** multiplies every magnitude (σ, bias, walk, slip drop, capped at 95 %) but keeps the same random
  draws, so a noise-level sweep changes only the size of the errors, not their pattern.

## Size and speed

| Bag | Size | Time (Mac VM) |
|---|---|---|
| Official (clean) | 0.8 GB | — |
| Noisy, all topics | 1.5 GB (noisy depth compresses worse) | ~1.5 min |
| Noisy, `--no-camera` | ~20 MB | ~10 s |

10 seeds × 2 worlds with cameras ≈ 30 GB. Configs A, B and D only need `--no-camera` bags.

## Results so far (seed 1, static)

- `check_noise.py ~/bags/noisy/static_s1`: every measured value matches the model (speed error 0.0142 vs.
  0.0141, gyro white 2.0e-4, accel 0.0170, lidar 0.0100 m, depth 0.0100 · z, 11 slips in 199 s vs. ~10 expected).
- The noisy odometry ends 1.47 m / 9.9° from the clean odometry after the 22.5 m route, mostly heading drift from
  the per-second wheel scale errors.
- Config A replayed on this bag (seed 1, same slam_toolbox settings): SLAM ATE **3.51 cm** (clean 2.05 cm);
  wheel odometry alone **90.7 cm** (clean 3.78 cm).
