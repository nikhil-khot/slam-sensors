# Progress — EECE 5550 "Sensors in SLAM"

## Overall status

| Date | Overall (core) | Level 1 | Level 2 | Level 3 (extra credit) | Note |
|---|---|---|---|---|---|
| 2026-11-11 | **8%** | 19% | 0% | 0% | Setup kit (Gazebo Fortress) + repo ready; custom Waffle done and verified (smoke test: lidar, camera, IMU, odometry, ground truth, SLAM map) |

**How the % is calculated**
- Each task scores ⬜ Not started = 0, 🟡 In progress = 50, ✅ Done = 100.
- Level % = average of its task scores.
- **Overall (core) = 40% × Level 1 + 60% × Level 2.** Level 3 is extra credit, so it's tracked separately and not in the overall %.

---

## Level 1 — Simulation framework, baseline, evaluation pipeline  (19%)

| # | Task | Status | Notes |
|---|---|---|---|
| 1.1 | Shared environment (Ubuntu 22.04, ROS 2 Humble, Gazebo, RViz2) on **all** members' machines | 🟡 | Setup kit in `Code/setup/` ✅ — same full setup (Gazebo Fortress) on Windows/WSL2 and Mac VMs, Intel and Apple Silicon. Reference machine ✅ (smoke test passed on Fortress). Member on Windows/WSL2 ⬜. Member on M2 Mac ⬜ (Ubuntu 22.04 ARM64 VM) |
| 1.2 | TurtleBot3 Waffle model with lidar, IMU, camera, wheel encoders + ground-truth pose | ✅ | `Code/tb3_slam_description` + `Code/tb3_slam_sim` (Gazebo Fortress). 360° lidar 5 Hz, IMU 200 Hz, wheel odometry `/odom` 30 Hz, 640×480 RGB-D camera 15 Hz (registered depth), `/ground_truth` 50 Hz. No built-in sensor noise. Gazebo publishes no `odom → base_footprint` TF (`odom_to_tf.py` provides it for live viewing only). Robot description has no Gazebo build dependencies. Sensors render on the CPU (`cpu_render:=true`) — needed under WSL2 for a correct lidar. Verified: walls at the right distances, robot drives, slam_toolbox maps the 6×5 m test room (120×100 cells) |
| 1.3 | Review strengths/limits of lidar, IMU, camera, ultrasonic for SLAM | ⬜ | Split by sensor owner |
| 1.4 | Build static world and dynamic world (obstacles on set paths) in Gazebo | ⬜ | Same layout in both. Textured walls/posters (RTAB-Map needs visual features). Dynamic: 2–3 obstacles on fixed, timed paths crossing **near** the route, never blocking it |
| 1.5 | Scripted route follower (completes route with no teleop) | ⬜ | Waypoints driven with the **ground-truth pose**, so the path is identical in both worlds and independent of the sensors under test. ~3 min, returns to start (loop closure) |
| 1.6 | Record the two official rosbags (static + dynamic; all sensors + ground truth) | ⬜ | One machine (the reference laptop), built-in noise off so nothing is random, MCAP (`-s mcap`), `sim.launch.py gui:=false rviz:=false odom_tf:=false`. Each bag records **all sensors at once** — configs A–F are applied at replay. Topics: `/scan /imu /odom /joint_states /camera/image_raw /camera/camera_info /camera/depth/image_raw /camera/depth/camera_info /ground_truth /tf_static /robot_description /clock /cmd_vel`. No point clouds. ~6–12 GB per 3-min bag. Test runs first, then two official takes labelled with commit + manifest. Share a sample bag early so everyone can start on replay |
| 1.7 | Run slam_toolbox with raw wheel odometry in static world (Condition 1); RViz2 shows estimated vs. true trajectory | ⬜ | Pipeline already smoke-tested in `test_room` (slam_toolbox map 120×100 cells) |
| 1.8 | Evaluation pipeline computes ATE for the baseline | ⬜ | evo 1.38.0 in `~/.venvs/slam-eval` (installed by the setup kit) |

**Level 1 success criteria (proposal):** robot follows the scripted route with no teleop, slam_toolbox builds a map of the static world, RViz2 shows the estimated and true trajectories, and the pipeline computes baseline ATE.

## Level 2 — Core result: sensor fusion vs. baseline in static and dynamic worlds  (0%)

| # | Task | Status | Notes |
|---|---|---|---|
| 2.1 | Custom EKF (wheel + IMU for Config D; camera + IMU for Config E) | ⬜ | Core as plain Python processing the bag in timestamp order (deterministic) + thin ROS node for live demos. `robot_localization` installed as a reference to sanity-check against |
| 2.2 | Noise injection: wheel slip, Gaussian noise, IMU bias, set by a random seed | ⬜ | Runs on the official bag → one noisy bag per seed. One RNG per sensor stream, fixed seeds, messages processed by recorded timestamp (not arrival order) → identical on every machine |
| 2.3 | Lidar-only odometry for Config B (scan matching, `rf2o_laser_odometry`) | ⬜ | Not in Humble apt → build from source |
| 2.4 | RTAB-Map visual SLAM pipeline for Configs C and E | ⬜ | Needs the RGB-D camera from 1.2 |
| 2.5 | Run conditions 1–10 × 10 noise seeds (100 runs) | ⬜ | slam_toolbox **sync** mode + slower playback (`-r 0.5`) so slower machines don't skip scans. One command per run (`run_condition.sh <config> <seed>`). Split across machines by **seeds**, never by sensor — after the cross-machine check |
| 2.6 | Evaluate every run: ATE, RPE, map accuracy, ghost obstacles, failure rate | ⬜ | Each result stores git commit + environment manifest |
| 2.7 | Statistics + plots + written analysis | ⬜ | mean ± std, significance tests, bar charts, error-over-time, trajectory overlays, IMU contribution |

## Level 3 — Extra credit: more sensors, harder environments  (0%)

| # | Task | Status | Notes |
|---|---|---|---|
| 3.1 | Camera visual odometry for full fusion; conditions 11–12 (Config F) | ⬜ | |
| 3.2 | Dynamic world with random obstacle motion + extra layouts (e.g. long corridor) | ⬜ | |
| 3.3 | Ultrasonic sensor on the robot model, evaluated separately from localization | ⬜ | |
| 3.4 | Sweep noise levels to find where fusion starts to matter | ⬜ | |

## Other tracked items (not in %)

| Item | Status | Notes |
|---|---|---|
| Fix proposal draft inconsistencies | ⬜ | (1) Fig. 1 config letters/SLAM assignment don't match Table I. Fig. 1: B = Fused, C = Lidar only, D = Vision only, E = Full fusion; slam_toolbox A/B/C/E, RTAB-Map D. Table I: B = Lidar, C = Vision, D = Lidar+IMU, E = Vision+IMU, F = Full; RTAB-Map C/E. (2) Fig. 1 caption says six configs A–F, figure shows five. (3) Abstract leads with camera fusion (Config F = Level 3 extra credit). (4) Level 1 reviews ultrasonic, which only appears in Level 3. |
| Team git repo | ✅ | https://github.com/mic0430/EECE5550_Proj (private) — clone into `~/eece5550_ws/src/EECE5550` |
| Short setup guide for teammates (on the repo) | ⬜ | Small, clean step list: WSL2 / Mac ARM64 VM → clone → setup script → `--check` → manifest → smoke test |
| Cross-machine check before splitting runs | ⬜ | Script in `Code/benchmark/` (after the custom Waffle). Every machine processes the same official bag with the same seed (Condition 1 + Condition 7, seed 1) and compares: noisy-data checksum (identical), EKF trajectory max difference (~0), ATE/RPE RMSE + map accuracy (within the reference machine's run-to-run spread, measured by running it 3×). All three machines take part, the M2 included |

---

## Key decisions

| Date | Decision | Why |
|---|---|---|
| 2026-11-11 | **Gazebo Fortress** + `ros_gz` | Fortress is the Gazebo paired with Humble and has ARM builds, so every member (M2 Mac included) has the same full setup. TurtleBot3 has no ready-made Fortress simulation for Humble, so we build our own Waffle setup |
| 2026-11-11 | Gazebo renders its **sensors on the CPU** (`cpu_render:=true`, `render_engine:=ogre`); the Gazebo window and RViz2 stay on the GPU | Under WSL2 the GPU driver (OpenGL 4.1) makes Fortress's lidar return the minimum range on every beam and crashes `ogre2`. CPU rendering is correct everywhere; ~0.8–0.9× real time doesn't change sim-time data |
| 2026-11-11 | Build in the Ubuntu workspace (`~/eece5550_ws`); the repo lives inside Ubuntu or in a local Windows folder linked into the workspace — never in OneDrive | Build outputs stay on the fast Linux filesystem; OneDrive sync fights git and colcon |
| 2026-11-11 | evo + analysis libraries in an isolated, pinned venv (`~/.venvs/slam-eval`) | Keeps numpy 2.x away from ROS Python packages; identical results across the team |
| 2026-11-11 | Custom Waffle: 640×480 RGB-D camera + ground truth, built-in noise off | Stock camera is RGB-only 1080p (RTAB-Map can't run, huge bags); no ground truth by default |
| 2026-11-11 | **Record once, process deterministically:** two official bags (static + dynamic, all sensors, built-in noise off) recorded on one machine (the reference laptop); noise injection + EKF run offline on the bag (seeded, timestamp order); slam_toolbox sync mode + slower playback; environment frozen during data collection; cross-machine check before splitting the 100 runs | Removes machine-to-machine simulation differences; every config is compared on identical data (see README) |
| 2026-11-11 | Repo layout: all code under `Code/` (setup kit in `Code/setup/`), repo cloned into `~/eece5550_ws/src/` | `colcon build` in `~/eece5550_ws` finds every ROS package automatically |

---

## Session log

### Session 1 — 2026-11-11
- Read the proposal and fixed the stack: Ubuntu 22.04, ROS 2 Humble, Gazebo Fortress, RViz2, TurtleBot3 Waffle, slam_toolbox, RTAB-Map, evo.
- Built the team setup kit (`Code/setup/`): one-command installer, end-to-end smoke test, version manifest, pinned Python versions.
- Reviewed the proposal against the stock robot: needs an RGB-D camera, ground truth and rf2o (tasks 1.2, 2.3); listed the draft inconsistencies (Other tracked items).
- Agreed the data plan: two official recordings, all configs computed on replay, cross-machine check before splitting the runs (README).
- Created the team repo with the setup kit, Progress, Command List (all commands tested) and Structure.
- Built the custom Waffle (`Code/tb3_slam_description`) and the simulation package (`Code/tb3_slam_sim`). Fixed the lidar under WSL2 by rendering sensors on the CPU.
- Reference machine verified: Gazebo Fortress 6.18.0, ros_gz 0.244.26, slam_toolbox 2.6.10, RTAB-Map 0.23.13, robot_localization 3.5.4, rosbag2 MCAP, evo 1.38.0. Smoke test **PASSED** (lidar sees the room, robot drives, slam_toolbox maps the room 120×100 cells, Gazebo + RViz2 running).
- **Next:** static + dynamic worlds (1.4) and the route follower (1.5), then rf2o for Config B (2.3).
