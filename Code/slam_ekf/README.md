# Custom EKF (Stage 3.2)

Fuses wheel odometry and the IMU gyro into a better odometry estimate, for Config D (lidar + EKF → slam_toolbox,
Conditions 7 + 8) and later Config E (visual odometry instead of wheels). Issue #9, Implementation Proposal (IP) §4.2.

```bash
# offline, over a bag in timestamp order -> traj_ekf.tum + ATE/RPE (venv: rosbags, evo)
~/.venvs/slam-eval/bin/python Code/slam_ekf/tools/run_offline.py ~/bags/noisy/static_s1_nocam ~/ekf/static_s1
# ROS node (replays): /odom + /imu -> /odometry/ekf + TF odom -> base_footprint
ros2 run slam_ekf ekf_node --ros-args --params-file Code/slam_ekf/config/ekf.yaml
# unit tests (system pytest)
python3 -m pytest Code/slam_ekf/test -q
# comparison with robot_localization: play a bag through each filter, then score
ros2 launch Code/slam_ekf/tools/compare.launch.py bag:=<bag> out:=<folder> filter:=slam_ekf
ros2 launch Code/slam_ekf/tools/compare.launch.py bag:=<bag> out:=<folder> filter:=robot_localization
~/.venvs/slam-eval/bin/python Code/slam_ekf/tools/compare.py <bag> <folder>
```

| File | What |
|---|---|
| `slam_ekf/ekf_core.py` | The filter: plain numpy, no ROS — runs in the venv (offline) and in the node |
| `slam_ekf/ekf_node.py` | ROS 2 node (`ros2 run slam_ekf ekf_node`, node name `slam_ekf`) |
| `config/ekf.yaml` | Every filter value + node parameters; the node and the offline runner both read it |
| `test/test_ekf_core.py` | Unit tests: straight line, pure rotation, gyro bias recovered within 30 s, … |
| `tools/run_offline.py` | Bag → `traj_ekf.tum`, `traj_odom.tum`, `traj_gt.tum`, `ekf_metrics.json` |
| `tools/compare.launch.py`, `compare.py`, `cov_relay.py`, `record_odom.py`, `config/robot_localization.yaml` | Comparison with `robot_localization` |

## Config D (Conditions 7 + 8)

Config D = Config A with this EKF in place of `odom_to_tf`: `replay.launch.py config:=D` plays `/scan /odom /imu
/ground_truth`, starts `ekf_node` (publishing `odom → base_footprint`) and points the recorder's `traj_odom.tum` at
`/odometry/ekf` — the odometry slam_toolbox is given. slam_toolbox settings are unchanged.

```bash
bash Code/pipeline/run_condition.sh static D 0     # Condition 7
bash Code/pipeline/run_condition.sh dynamic D 0    # Condition 8
```

Two runs of the same condition give byte-identical trajectories and maps.

## Config F (Conditions 11 + 12, Stage 6.1)

Config F = Config D + the camera as a third input: RTAB-Map's `rgbd_odometry` (the same node and settings as Config C)
publishes visual odometry (VO) on `/rtabmap/odom`, `ekf_node` gets it through the parameter `vo_topic`. slam_toolbox
is unchanged. Without `vo_topic` the filter is exactly Config D's.

```bash
bash Code/pipeline/run_condition.sh static F 1     # Condition 11, seed 1
```

How the camera is fused (`EkfCore.vo`):

- VO gives a pose in its own, drifting frame, so only its **motion since a key pose 3 s ago** is used: z = [forward,
  sideways, turn]. The filter keeps a copy of its own pose at the key time and that copy's covariance with the state
  (*stochastic cloning*), so it knows how uncertain its own motion since then is. Then a new key pose is set.
- This measures a displacement, so (unlike the speeds) it may correct the pose.
- A VO motion that disagrees too much is rejected (Mahalanobis gate, 99.9 %); RTAB-Map's empty "lost" poses are skipped.
- **Noise values are measured, not tuned on the results:** error of the VO motion over 3 s against ground truth, on
  **development seeds 11 + 12** (both worlds, 4 runs; the official seeds 1–10 are not used): σ forward 4.2 cm, sideways
  10.8 cm, turn 0.026 rad (1.5°), correlation sideways/turn −0.91: the camera can't tell a small turn from a small
  sidestep. Leaving that link out costs most of the gain. The interval was chosen from 1, 2, 3 and 5 s on the same 4 runs.

Odometry ATE on the development seeds (offline, cm), static / dynamic:

| Seed | raw `/odom` | EKF, Config D | EKF, Config F |
|---|---|---|---|
| 11 | 28.5 / 28.5 | 25.3 / 25.5 | **10.7 / 8.3** |
| 12 | 43.2 / 43.2 | 32.7 / 32.6 | **19.3 / 10.8** |

RPE gets slightly worse (1.28 → 1.51, 2.23 → 2.39 cm/m static): each camera update shifts the pose a little.
These runs also set the noise values, so the test is the official seeds: `results/level3/summary.md`.

## Interface (for Config D / E)

- Subscribes to an odometry topic (`odom_topic`, default `/odom`; Config E: visual odometry) and `imu_topic`
  (`/imu`). Uses the odometry **twist** (forward speed, yaw rate) and the gyro z rate.
- Publishes `nav_msgs/Odometry` on `/odometry/ekf` (frame `odom` → `base_footprint`, with pose and twist
  covariance from the filter) and the TF `odom → base_footprint` (`publish_tf`), one per odometry message,
  stamped with that message's time. `use_sim_time: true`.
- **Deterministic on replays** (Config D; in Config F RTAB-Map's odometry itself varies from run to run): messages are
  buffered and fed in header-stamp order, only up to the newest time all
  streams have reached, over reliable subscriptions — the node gives the same output as the offline runner
  (largest difference 0.17 mm over the whole seed-1 route).

## Filter

State **s = [x, y, θ, v, ω, b]**: pose in the odometry frame, forward speed, yaw rate, gyro z bias (IP §4.2).

| Step | When | Model |
|---|---|---|
| Predict | every IMU message (200 Hz) | unicycle: x += v cos θ̄ dt, y += v sin θ̄ dt, θ += ω dt (θ̄ = mid-step heading); v, ω, b random walks |
| Gyro update | every IMU message | z = ω + b, σ = 2e-4 rad/s |
| Wheel update | every odometry message (30 Hz) | z = [v, ω]; σ_v = 0.002 + 0.03·\|v\|, σ_ω = 0.002 + 0.05·\|ω\| + 0.15·\|v\| |

- **Gyro as a measurement of ω + b** (not plugged straight into θ as IP §4.2 words it): with the wheel yaw rate also
  measuring ω, the bias becomes observable and is estimated — `robot_localization` has no bias state.
- **Velocity measurements correct only v, ω, b — not the pose** (`velocity_only_updates`). Nothing measures the
  pose directly; letting the speed corrections shift it through the cross-covariances made the pose jump at every
  odometry message (the wheel errors are correlated over each 1 s segment, not white as the filter assumes).
  Effect on static seeds 1–5 (mean): ATE 30.4 → 15.3 cm, RPE 5.16 → 1.58 cm/m.
- **The odometry pose is not used**: it is the same twist, integrated — no new information.
- **Bias is observable when the robot stands still** (wheels then report exactly 0): the route starts with 3 s of
  standing still and stops at every corner. A wheel yaw-rate error that never changes would be indistinguishable
  from a gyro bias (documented in a unit test); the noise model's wheel errors change every second and average out.
- **Noise values come from the noise model (Stage 3.1), not from tuning on the results:** gyro σ = the injected
  white noise; wheel σ_ω ≈ 0.02·√2·\|v\|/0.287 m ≈ 0.1·\|v\| from the per-wheel scale errors, raised to 0.15 for
  their correlation in time.
- **Tried, off by default:** driving v with the IMU forward acceleration plus a gate that rejects wheel speeds
  during slips (`use_accel`, `gate_chi2`). The accelerometer does see real starts and stops (and slips don't show
  in it), but no setting beat wheel speed alone (clean bag 2.7 vs. 1.7 cm; seeds 2, 5: 8.5 / 6.0 vs. 7.9 / 5.5 cm).

## Results (odometry level, ATE as in `Code/evaluation/metrics.py`)

Noisy bags made with `Code/noise_injection` (`--no-camera`), static world:

| Seed | raw `/odom` ATE | EKF ATE | raw RPE | EKF RPE |
|---|---|---|---|---|
| 0 (clean) | 3.77 cm | **1.74 cm** | 0.46 cm/m | 0.48 cm/m |
| 1 | 90.69 | **26.41** | 2.36 | **1.36** |
| 2 | 52.92 | **7.92** | 2.28 | **1.45** |
| 3 | 79.58 | **9.10** | 2.67 | **1.90** |
| 4 | 103.95 | **27.29** | 2.54 | **1.83** |
| 5 | 84.73 | **5.52** | 2.59 | **1.37** |
| mean 1–5 | 82.4 | **15.3** | 2.49 | **1.58** |

Dynamic world, seeds 1–5: the same to within 0.1 cm (moving obstacles don't affect odometry).
Seeds 1 and 4 stay highest: the wheel-slip distance errors are not corrected (see *Tried* above).

**robot_localization** (same inputs: wheel vx + yaw rate, gyro yaw rate, covariances from `config/ekf.yaml` via
`tools/cov_relay.py`), scored with `tools/compare.py`:

| Bag | raw `/odom` ATE | our EKF ATE (offline / node) | robot_localization ATE | RPE raw / ours / r_l |
|---|---|---|---|---|
| clean (`~/bags/official/static`) | 3.77 cm | 1.74 / 1.77 | **1.05** | 0.46 / 0.48 / 0.47 cm/m |
| noisy seed 1 | 90.69 | **26.41** / 26.41 | 48.26 | 2.36 / 1.36 / 1.49 |

On the clean bag (no gyro bias, no wheel-scale errors) robot_localization is slightly better; with the injected
noise ours is far better, as expected from its gyro-bias state. Node vs. offline: largest difference 0.17 mm
(seed 1) and 0.59 mm (clean; that node run missed the first 1.5 s, while the robot stands still).
