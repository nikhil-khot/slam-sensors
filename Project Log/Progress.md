# Progress — EECE 5550 "Sensors in SLAM"

Tasks, stage numbers and owners follow the
[Implementation Proposal](Implementation%20Proposal.pdf) (Section 5). What each stage involves: [`Stages.md`](Stages.md).

## Overall status

| Date | Overall (core) | Level 1 | Level 2 | Level 3 (extra credit) | Note |
|---|---|---|---|---|---|
| 2026-11-11 | **7%** | 17% | 0% | 0% | Setup kit (Gazebo Fortress) + repo ready; custom Waffle done and verified (smoke test: lidar, camera, IMU, odometry, ground truth, SLAM map) |
| 2026-11-18 | **9%** | 22% | 0% | 0% | Reference laptop re-verified; private team repo; worlds started (draft floor plan for review) |

**How the % is calculated**
- Each task scores ⬜ Not started = 0, 🟡 In progress = 50, ✅ Done = 100.
- Level % = average of its task scores.
- **Overall (core) = 40% × Level 1 + 60% × Level 2.** Level 3 is extra credit, so it's tracked separately and not in the overall %.

Owners: **Michael** = lidar (configs A, B) · **Nikhil** = IMU + EKF (config D) · **Alyssa** = camera (configs C, E).

---

## Level 1 — Framework, baseline, evaluation  (22%)

| # | Task | Owner | Status | Done when | Notes |
|---|---|---|---|---|---|
| **0** | **Environment** | | | | |
| 0.1 | Setup kit + custom Waffle | Michael | ✅ | Smoke test PASS on the reference laptop | Setup kit in `Code/setup/`. Robot: `Code/tb3_slam_description` + `Code/tb3_slam_sim` (Gazebo Fortress). 360° lidar 5 Hz, IMU 200 Hz, wheel odometry `/odom` 30 Hz, 640×480 RGB-D camera 15 Hz (registered depth), `/ground_truth` 50 Hz. No built-in sensor noise. Gazebo publishes no `odom → base_footprint` TF (`odom_to_tf.py` provides it for live viewing only). Sensors render on the CPU (`cpu_render:=true`) — needed under WSL2 for a correct lidar. Verified: walls at the right distances, robot drives, slam_toolbox maps the 6×5 m test room (120×100 cells) |
| 0.2 | Every machine set up | all | 🟡 | `--check` all ok + manifest committed + smoke test PASS on all 3 machines | Reference laptop ✅ (re-verified 2026-11-18: manifest identical to `reference_env.txt`, smoke test PASSED). Windows/WSL2 teammate ⬜. M2 Mac teammate ⬜ (Ubuntu 22.04 ARM64 VM — first real Mac test, report anything that fails). Steps: README *Who does what* |
| 0.3 | Sensor review (lidar, IMU, camera, ultrasonic) | each owner | ⬜ | ½-page notes per sensor in `Deliverables/` | Strengths and limits of each sensor for SLAM |
| **1** | **Data** | | | | |
| 1.1 | Static + dynamic worlds | Michael | 🟡 | Same layout; RTAB-Map tracks the camera through the whole room; obstacles visible in `/scan` | Draft floor plan on branch `feat/worlds` (`Code/tb3_slam_sim/docs/lab_floor_plan.png`, made by `tools/lab_layout.py`), awaiting review. 2026-12-01: the same script now writes `worlds/lab_static.sdf` — walls + furniture load in Gazebo, robot spawns at the route start, lidar sees the room (257/360 beams, distances match the layout). Same day: 17 posters with generated high-contrast textures (`worlds/textures/`, seeded) — the camera sees them; no texture errors. `worlds/lab_static.sdf`: ~10 × 8 m indoor layout, textured walls + posters (RTAB-Map needs visual features), furniture-size obstacles. `worlds/lab_dynamic.sdf`: same + 2–3 obstacles on fixed, timed paths crossing **near** the route, never blocking it |
| 1.2 | Route follower | Michael | ⬜ | 3 runs in a row, no teleop, path difference < 2 cm between runs | Waypoints driven with the **ground-truth pose**, so the path is identical in both worlds and independent of the sensors under test. ~3 min, returns to start (loop closure) |
| 1.3 | Dev clips shared | Michael | ⬜ | 30 s clip of each world in the shared folder | Lets everyone build their stage before the official bags exist |
| 1.4 | Two official bags | Michael | ⬜ | Both recorded, checksums in `datasets.yaml`, commit + manifest noted | One machine (the reference laptop), built-in noise off so nothing is random, MCAP (`-s mcap`), `sim.launch.py gui:=false rviz:=false odom_tf:=false`. Each bag records **all sensors at once** — configs A–F are applied at replay. Topics: `/scan /imu /odom /joint_states /camera/image_raw /camera/camera_info /camera/depth/image_raw /camera/depth/camera_info /ground_truth /tf_static /robot_description /clock /cmd_vel`. No point clouds. ~6–12 GB per 3-min bag |
| **2** | **Baseline** | | | | |
| 2.1 | Condition 1 (A, static) | Michael | ⬜ | slam_toolbox map of the static world; RViz2 shows estimated vs. true path | Pipeline already smoke-tested in `test_room` |
| 2.2 | Evaluation v1 | Michael + Nikhil | ⬜ | `metrics.json` with ATE for Condition 1 | evo 1.38.0 in `~/.venvs/slam-eval` (installed by the setup kit) |

**Level 1 success criteria (proposal):** robot follows the scripted route with no teleop, slam_toolbox builds a map of the static world, RViz2 shows the estimated and true trajectories, and the pipeline computes baseline ATE.

## Level 2 — Core result: sensor fusion vs. baseline in static and dynamic worlds  (0%)

| # | Task | Owner | Status | Done when | Notes |
|---|---|---|---|---|---|
| **3** | **Modules** | | | | |
| 3.1 | Noise injection | Nikhil | ⬜ | Same seed → identical checksum twice; noise stats match the model | `Code/noise_injection/`: Python + rosbags, runs on the official bag → one noisy bag per seed. One RNG per sensor stream, messages processed in recorded-timestamp order → identical on every machine |
| 3.2 | Custom EKF | Nikhil | ⬜ | Unit tests pass; odometry-level ATE beats raw `/odom` on noisy data; agrees with robot_localization | `Code/slam_ekf/`: core as plain Python over the bag in timestamp order (deterministic) + thin ROS node for live demos. `robot_localization` installed as a reference |
| 3.3 | Lidar odometry (Config B) | Michael | ⬜ | rf2o (or icp_odometry) runs Condition 3 end-to-end | `rf2o_laser_odometry` isn't in Humble apt → build from source. Fallback: RTAB-Map `icp_odometry` (installed) |
| 3.4 | RTAB-Map pipeline (Configs C, E) | Alyssa | ⬜ | Condition 5 produces a 2D map + trajectory | `rgbd_odometry` on the RGB-D topics; `Reg/Force3DoF=true` and a 2D grid so the map is comparable with slam_toolbox's |
| 3.5 | Full evaluation | Michael + Alyssa | ⬜ | RPE, map accuracy, ghost cells, failure flag on any run | Each result stores git commit + environment manifest |
| **4** | **Runs** | | | | |
| 4.1 | Freeze + cross-machine check | all | ⬜ | `v1.0-runs` tag; packages held; check passes (or fallback chosen) | Every machine processes the same official bag with the same seed (Condition 1 + Condition 7, seed 1): noisy-data checksum identical, EKF trajectory max difference < 1 mm, ATE/RPE + map accuracy within the reference laptop's run-to-run spread (run 3×). All three machines take part |
| 4.2 | Conditions 1–10 × 10 seeds (100 runs) | all, split by seed | ⬜ | 100 `metrics.json` in `results.csv`, each with commit + manifest | slam_toolbox **sync** mode + slower playback (`-r 0.5`) so slower machines don't skip scans. One command per run (`run_condition.sh <world> <config> <seed>`). Split by **seeds**, never by sensor |
| **5** | **Analysis** | | | | |
| 5.1 | Statistics + plots | all | ⬜ | mean ± std, paired tests, bar charts, error-over-time, overlays | |
| 5.2 | Written analysis | each owner | ⬜ | Report section per sensor + what the IMU contributes | |

## Level 3 — Extra credit: more sensors, harder environments  (0%)

Only after Stage 4.

| # | Task | Owner | Status | Done when |
|---|---|---|---|---|
| 6.1 | Config F, conditions 11–12 | Alyssa + Nikhil | ⬜ | 20 runs evaluated like Level 2 |
| 6.2 | Random-motion world + long corridor | Michael | ⬜ | New bag(s), Config A + D re-run |
| 6.3 | Ultrasonic sensor | Alyssa | ⬜ | Sensor on the model; detection evaluated separately from localization |
| 6.4 | Noise-level sweep (×0.5, ×1, ×2, ×4) | Nikhil | ⬜ | ATE vs. noise level for A vs. D; crossover point reported |

## Other tracked items (not in %)

| Item | Status | Notes |
|---|---|---|
| Fix proposal draft inconsistencies | ⬜ | (1) Fig. 1 config letters/SLAM assignment don't match Table I. Fig. 1: B = Fused, C = Lidar only, D = Vision only, E = Full fusion; slam_toolbox A/B/C/E, RTAB-Map D. Table I: B = Lidar, C = Vision, D = Lidar+IMU, E = Vision+IMU, F = Full; RTAB-Map C/E. (2) Fig. 1 caption says six configs A–F, figure shows five. (3) Abstract leads with camera fusion (Config F = Level 3 extra credit). (4) Level 1 reviews ultrasonic, which only appears in Level 3. |
| Team git repo | ✅ | https://github.com/mic0430/EECE5550_Proj (private) — clone into `~/eece5550_ws/src/EECE5550` |
| Short setup guide for teammates (on the repo) | ✅ | [`SETUP.md`](../SETUP.md): Ubuntu 22.04 (WSL2 / Mac ARM64 VM) → GitHub login → clone + install → `--check` + smoke test → manifest on a `setup/<name>` branch + pull request → try the simulation |
| Update the Implementation Proposal | ⬜ | Architecture diagram still shows the old repo link (now `mic0430/EECE5550_Proj`); name the shared folder for bags; Mac role is inconsistent (Sec. 2.3 "develops + runs" vs. risks table "only replays bags"); Sec. 2.1 says "one teammate reviews" → now mic0430 reviews and merges |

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
| 2026-11-18 | **Team git workflow:** one branch per task → pull request → review → merge; nobody commits to `main` directly | `main` always builds and passes the smoke test, so three people can work in parallel without breaking each other (Implementation Proposal Sec. 2.1) |
| 2026-11-20 | **mic0430 reviews and merges every pull request** (`.github/CODEOWNERS` = mic0430 for the whole repo) and is the only one who edits `Project Log/`; teammates read it and report what to log | One person checks everything that reaches `main` and keeps progress, commands and structure consistent; no merge conflicts in the logs from parallel branches |
| 2026-11-20 | **Every branch passes `Code/setup/clone_test.sh` before it's merged:** fresh clone inside Ubuntu → every `#!` script executable in git → build → smoke test. Scripts are marked executable in git (`chmod +x`, or `git update-index --chmod=+x` from Windows) | `odom_to_tf.py` was stored without the executable flag: it worked on the reference laptop (repo on the Windows drive, where every file looks executable) but stopped the whole simulation launch on a teammate's fresh clone. Testing a fresh clone checks what teammates actually get |

---

## Session log

### Session 1 — 2026-11-11
- Read the proposal and fixed the stack: Ubuntu 22.04, ROS 2 Humble, Gazebo Fortress, RViz2, TurtleBot3 Waffle, slam_toolbox, RTAB-Map, evo.
- Built the team setup kit (`Code/setup/`): one-command installer, end-to-end smoke test, version manifest, pinned Python versions.
- Reviewed the proposal against the stock robot: needs an RGB-D camera, ground truth and rf2o (tasks 0.1, 3.3); listed the draft inconsistencies (Other tracked items).
- Agreed the data plan: two official recordings, all configs computed on replay, cross-machine check before splitting the runs (README).
- Created the team repo with the setup kit, Progress, Command List (all commands tested) and Structure.
- Built the custom Waffle (`Code/tb3_slam_description`) and the simulation package (`Code/tb3_slam_sim`). Fixed the lidar under WSL2 by rendering sensors on the CPU.
- Reference machine verified: Gazebo Fortress 6.18.0, ros_gz 0.244.26, slam_toolbox 2.6.10, RTAB-Map 0.23.13, robot_localization 3.5.4, rosbag2 MCAP, evo 1.38.0. Smoke test **PASSED** (lidar sees the room, robot drives, slam_toolbox maps the room 120×100 cells, Gazebo + RViz2 running).
- **Next:** static + dynamic worlds (1.1) and the route follower (1.2), then rf2o for Config B (3.3).

### Session 2 — 2026-11-18
- Re-verified the reference laptop: `--check` all ok, manifest identical to `reference_env.txt`, smoke test **PASSED** (326 of 360 lidar beams hit the room, map 120×100 cells).
- New private team repo: https://github.com/mic0430/EECE5550_Proj.
- Added the Implementation Proposal (`Project Log/Implementation Proposal.pdf`); Progress now follows its stages, with owners.
- Team workflow is now branch per task + pull request + review (README *Team workflow*, Command List §11). README gained *Who does what* and everyone's first tasks.
- Setup guides (README Quick start, `Code/setup/README.md` step 2, Command List §11) now set up the GitHub login **before** cloning, since the repo is private: Windows/WSL2 reuses Git for Windows' login (tested), Mac VM uses a GitHub token.
- Added [`SETUP.md`](../SETUP.md): one-page setup for teammates, ending with their first branch (manifest + pull request).
- Started the worlds (1.1): one layout script (`Code/tb3_slam_sim/tools/lab_layout.py`) describes the 10 × 8 m lab — walls, furniture as solid blocks (lidar is 0.13 m high), posters 0.1–0.9 m high (camera is 0.10 m high), 22.4 m counter-clockwise route (~3 min) with ≥ 0.49 m clearance — and draws a floor plan for review. Later it also writes `lab_static.sdf` / `lab_dynamic.sdf` and the ground-truth map. On branch `feat/worlds`, not merged yet.
- **Next:** teammates set up their machines (0.2) and write their sensor notes (0.3); Michael reviews the floor plan, then the 3D worlds (1.1) and the route follower (1.2).

### Session 3 — 2026-11-20
- Teammates added to the repo; `.github/CODEOWNERS` makes mic0430 the reviewer of every pull request; mic0430 is the only one who edits `Project Log/`.
- RViz2 depth panel fixed (fixed 0–5 m brightness scale instead of auto-normalize); driving documented with both keyboard tools (`teleop_twist_keyboard` more responsive).
- Added [`Stages.md`](Stages.md): every stage and task at a glance.
- A teammate's fresh clone couldn't launch the simulation (`executable 'odom_to_tf.py' not found`): the script wasn't executable in git. Fixed in pull request #2.
- Pull request #3: `Code/setup/clone_test.sh` — every branch is tested on a fresh clone inside Ubuntu (scripts executable → build → smoke test) before it's merged; all scripts are now executable in git.

### Session 4 — 2026-12-01
- The layout script now also writes the Gazebo world `worlds/lab_static.sdf` (walls + all furniture). Tested: the robot spawns at the route start and the lidar sees the room as laid out (257/360 beams). Then 17 posters with generated high-contrast textures (camera features) — checked in Gazebo and RViz2.
- Merged pull request #1 (Alyssa's setup manifest). `Stages.md` now opens with a short "Where we are".
- **Next:** dynamic world (1.1) → route follower (1.2). Open: the merged manifest shows newer ROS patch releases than `reference_env.txt` (e.g. ros-gz 0.244.27 vs 0.244.26) — align versions before the cross-machine check.
