# Terms — EECE 5550 "Sensors in SLAM"

The words we use in this project: what each one means in general, and what it means **here** (which file, topic,
number or stage). Add a term whenever a new one comes up. Plans and stages: [`Stages.md`](Stages.md) · commands:
[`Command List.md`](Command%20List.md) · **IP** = [Implementation Proposal](Implementation%20Proposal.pdf).

**Last updated:** 2026-12-16

---

## 1. Scores (how good is a run?)

| Term | What it means | In this project |
|---|---|---|
| **Ground truth** | The true answer you compare against | The robot's exact pose from Gazebo (`/ground_truth`, 50 Hz). Not a sensor: no robot has it in real life, we only use it to drive the route and to score |
| **Trajectory** | The path of the robot over time: a pose (position + heading) at each moment | Saved per run as `traj_est.tum` (SLAM), `traj_gt.tum` (ground truth), `traj_odom.tum` (wheel odometry) in `results/<set>/<config>/<world>/s<seed>/` (`seed0` or `seeds1-10`) |
| **ATE** (absolute trajectory error) | At each moment, the distance between where the robot **thinks** it is and where it **really** is | At every lidar scan (995 over the route) we compare slam_toolbox's position with ground truth. Both paths start at the same point first (*align origin*). Condition 1: **2.05 cm** (RMSE) |
| **RMSE** (root mean square error) | One number for many errors: square each error, average, take the square root. Like an average, but big errors count more | The headline number for ATE. Next to it in `metrics.json`: **mean** (plain average, 1.88 cm), **median** (middle value) and **max** (worst moment, 3.78 cm) |
| **RPE** (relative pose error) | How much error builds up over a fixed distance, no matter how much there was before — i.e. **drift** | Measured over every 1 m of the route, reported in cm per metre. Condition 1: **1.18 cm/m** |
| **Drift** | Error that keeps growing, because each small mistake is added to the next one | Wheel odometry drifts (wheel slip, rounding); SLAM corrects it with the lidar map. Wheel odometry alone: ATE 3.78 cm vs. SLAM 2.05 cm |
| **Heading error** | How many degrees the estimated direction of the robot is off | RMSE over the run, after aligning the start pose. SLAM: A 0.92°, D 0.38° (static, 10 seeds). In `analysis/tables.md` (5.1), not in `metrics.json` |
| **Standard deviation (std)** | How much the values spread around their mean | Over the 10 seeds: A static 4.13 ± 1.15 cm |
| **Paired test** | Compares two configs seed by seed (same noise in both) instead of only comparing their averages | All our comparisons (5.1): the 10 seeds are shared by every config |
| **Wilcoxon signed-rank test** | A paired test that ranks the per-seed differences; doesn't assume a bell-shaped distribution | With 10 seeds the smallest possible p is 0.002 |
| **p-value / significant** | How likely a difference at least this large would be if there were no real difference. Below 0.05 = "significant" | "Not significant" means not shown, not "equal" |
| **Holm correction** | Makes p-values stricter when many tests are done, so a lucky result isn't taken as real | 13 comparisons per metric (8 for the odometry) |
| **Map accuracy** | How well the SLAM map matches the real room | SLAM's `map.pgm` compared with the true map (walls + furniture from `lab_layout.py`, only faces that face open floor): **map error** = mean distance from an occupied cell to the nearest true surface; **cells on a true surface** = % within 10 cm; **surfaces mapped** = % of the true surfaces with an occupied cell within 10 cm (`map_metrics.py`, 3.5) |
| **Ghost obstacles** | Cells the map marks as solid where nothing solid is | Left behind by the moving obstacles in the dynamic world: the key measure of how each sensor setup copes with motion. First seen in Condition 2's map (2026-12-03): black cells where the three cylinders moved. Counted as **ghost cells**: occupied cells where a moving obstacle circles and no real surface is near (400 cells = 1 m²); Condition 2: 228 |
| **Failure** | A run where SLAM loses track (error too large, map broken) | A yes/no flag per run → the *failure rate* per condition. **Failed** = SLAM's poses cover < 95 % of the true path (**coverage**: it stopped) or SLAM is ever > 2 m off (it drifted away); `map_metrics.py`, 3.5 |
| **`metrics.json`** | The score file of one run | Written by `Code/evaluation/metrics.py` at the end of `run_condition.sh`: ATE (RMSE, mean, median, max), RPE, number of poses, path length, plus the run's commit, bag checksum and versions |
| **`results.csv`** | A table with one row per run | `results/seed0/results.csv`: condition, config, world, seed, ATE (RMSE, mean, median, max), RPE, poses, odometry ATE, commit, date — rebuilt from every `metrics.json` after each run (`Code/evaluation/collect_results.py`). Easiest way to compare runs; Stage 5's statistics read it |
| **evo** | Python tool for comparing trajectories | Computes ATE and RPE for us (`~/.venvs/slam-eval`, version 1.38.0) |
| **TUM format** | A plain-text trajectory file: `time x y z qx qy qz qw` per line | What `pose_recorder.py` writes and evo reads |

## 2. Data (what every run is computed from)

| Term | What it means | In this project |
|---|---|---|
| **rosbag (bag)** | A recording of ROS messages with their timestamps, which can be played back later exactly as recorded | Our bags are **MCAP** files compressed with zstd. Stored in `~/bags/`, never in git |
| **Official bags** | The two recordings every result comes from | `static` and `dynamic`: the same 192 s route, all sensors at once, built-in noise off, recorded **once** on the reference laptop (199.2 s each). GitHub release `bags-v1`, checksums in `Code/pipeline/datasets.yaml`. Why once: [README](../README.md) |
| **Dev clips** | Short practice recordings | 30 s of each world, release `dev-clips-v1` — for trying things without the full bags |
| **Replay** | Playing a bag back into ROS as if it were live | `run_condition.sh` → `replay.launch.py`: plays the bag through a configuration's SLAM. **No Gazebo runs during a replay** |
| **Playback rate** | Speed of the replay compared with the recording | 1× by default (~3.5 min per run); `RATE=0.5` for a slow machine. Same results at 0.5×, 1× and 2× (sync mode) |
| **Checksum (SHA-256)** | A fingerprint of a file: any change to the file changes it | Proves everyone's bag is byte-for-byte the official one (`fetch_bags.sh`, and again at the start of every run) |
| **Sim time** | The simulation's own clock (`/clock`), which can run slower or faster than real time | All data is stamped in sim time; during a replay the bag provides the clock (`--clock`, `use_sim_time`) |
| **Route** | The fixed path the robot drives | Counter-clockwise loop round the lab, 22.5 m at 0.13 m/s, from (1.8, 2.0) back to the start; driven by `route_follower.py` on ground truth (`config/lab_route.yaml`) |
| **Static / dynamic world** | The two simulated rooms | `lab_static` (10 × 8 m lab, furniture, 17 posters) and `lab_dynamic` (same + 3 obstacles circling at 0.25 m/s) |

## 3. Experiment design

| Term | What it means | In this project |
|---|---|---|
| **Configuration (Config A–F)** | Which sensors feed SLAM, and how | A lidar + raw wheel odometry (baseline) · B lidar only (lidar odometry) · C camera only (RTAB-Map) · D lidar + EKF(wheel + IMU) · E camera + EKF(visual odometry + IMU) · F everything (Level 3). Table: IP §1 |
| **Condition (1–12)** | One configuration in one world | Configs × {static, dynamic}: A 1/2 · B 3/4 · C 5/6 · D 7/8 · E 9/10 · F 11/12 (odd = static). **Condition 1 = Config A on the static bag** (our baseline) |
| **Seed** | The starting number of a random generator: the same seed always gives the same "random" noise | Seed 0 = the clean bag, no added noise. Seeds 1–10 = ten different, repeatable noise draws (Stage 3.1) |
| **Noise injection** | Adding realistic sensor errors on purpose | Wheel slip, Gaussian noise, IMU bias added to the bag's data **after** recording, from a seed (Nikhil, 3.1) |
| **Noisy bag** | A copy of a recording with sensor errors added | `~/bags/noisy/<world>_s<seed>/` from `inject_noise.py` (3.1), with `noise.yaml` listing every value drawn; `_nocam` = without camera topics (lidar configs) |
| **Run** | One condition × one seed | `bash Code/pipeline/run_condition.sh <world> <config> <seed>` → `results/<set>/<config>/<world>/s<seed>/`, set = `seed0` or `seeds1-10` (e.g. `results/seed0/A/static/s0/`). 10 conditions × 10 seeds = the 100 runs (Stage 4.2) |
| **Baseline** | The simplest setup everything else is compared with | Config A (lidar + raw wheel odometry, no fusion) |
| **Cross-machine check** | Proof that every laptop gets the same numbers from the same input | Planned for Stage 4.1 (reference laptop 3×, the others once, before splitting the 100 runs). **Cut 2026-12-10:** one machine runs all 100 runs, so 4.1 is the freeze + a repeat check on the reference laptop. A spot check matched anyway (Mac: identical seed-1 noisy bag, same Condition 7 result) |
| **Freeze** | Locking the code and software before the final experiments, so every result comes from the same setup | Stage 4.1 (2026-12-11): git tag **`v1.0-runs`** (code), ROS + Gazebo packages held at the versions in `Code/setup/manifests/reference_env.txt`, the official bags (`bags-v1`) + seeds. Anyone can re-run an official result from it. Checked by the **repeat check**: Conditions 1 + 7 on seed 1, 3× each, byte-identical |
| **Mean ± std, paired test** *(Stage 5)* | Average and spread over the 10 seeds; a statistical test comparing two configs on the *same* seeds | How we'll say whether fusion really beats the baseline |
| **Full fusion (Config F)** *(Stage 6)* | Combining every sensor: wheels, IMU, camera and lidar | Our EKF gets the camera's motion estimate as a third input, then slam_toolbox as in Config D. Conditions 11/12 (6.1) |
| **Noise sweep, crossover point** *(Stage 6)* | Repeating an experiment at several noise strengths; the crossover is the strength where the other method starts to win | Every noise value × 0.5, 1, 2, 4 (`--scale`), same random draws. Question: from which level on does the EKF (D) give a better SLAM position than plain wheels (A)? (6.4) |
| **Corridor problem** | Between two long parallel walls every lidar scan looks the same, so it can't tell how far along the robot is | Tested in a 20 m corridor: with 3.5 m reach the lidar sees only the two walls for about 8.6 m each way (6.2) |

## 4. Robot and sensors

| Term | What it means | In this project |
|---|---|---|
| **TurtleBot3 Waffle** | A small two-wheeled research robot | Our simulated robot: ROBOTIS's body and meshes, with **our** sensor and Gazebo definitions (`Code/tb3_slam_description/urdf/waffle_slam.urdf.xacro`) |
| **URDF** (Unified Robot Description Format) | An XML file format used in robotics, especially with ROS and ROS 2, to describe a robot's physical structure, movement, and appearance. It models a robot as a tree of rigid parts (**links**: body, wheels, sensors) connected by **joints**, so simulators, visualizers, and motion planners can understand how the robot is built. **Xacro** is a shorter way to write one, with variables and reusable blocks; it gets expanded into a plain URDF | Ours is `Code/tb3_slam_description/urdf/waffle_slam.urdf.xacro`, the file that says where each sensor sits on the robot. Gazebo spawns the robot from it; `robot_state_publisher` reads it to publish the sensor positions as TF, in the simulation and in every replay |
| **Lidar** | Spins a laser and measures the distance to whatever each beam hits | `/scan`: 360 beams, 5 Hz, 0.12–3.5 m, mounted 13 cm high (sees only things at that height). Configs A, B, D |
| **IMU** | Measures turning rate (gyroscope) and acceleration (accelerometer) | `/imu`, 200 Hz, at the robot's centre. Fused by the EKF (D, E) |
| **Gyro bias** | A gyroscope's constant offset: it reports turning even when standing still, so the heading drifts | Drawn per seed in the noisy bags (3.1); our EKF estimates it as part of its state, `robot_localization` can't |
| **RGB-D camera** | A colour camera that also measures depth for every pixel | `/camera/image_raw` + `/camera/depth/image_raw`, 640×480, 15 Hz, at the front, ~10 cm high. Configs C, E (RTAB-Map); the posters give it features to track |
| **Wheel encoders** | Count how far each wheel turned | Gazebo's DiffDrive turns them into `/odom` (30 Hz) |
| **Odometry** | Estimating motion by adding up small movements | **Wheel odometry** (`/odom`), **lidar odometry** (matching consecutive scans; rf2o, Config B, 3.3), **visual odometry** (from camera images: RTAB-Map's `rgbd_odometry`, Configs C and E). All drift |
| **Built-in noise off** | Gazebo's own sensor noise disabled | So the bags are clean and repeatable; our seeded noise injection adds the errors instead |

## 5. SLAM

| Term | What it means | In this project |
|---|---|---|
| **SLAM** (simultaneous localization and mapping) | Building a map of an unknown place while working out where you are in it | The core of the project: how much does sensor fusion help it? |
| **slam_toolbox** | A lidar SLAM package for ROS 2 | Used for Configs A, B, D, F, with the same settings for all (`Code/pipeline/config/slam_toolbox_sync.yaml`, 5 cm map cells) |
| **Sync mode** | slam_toolbox processes **every** scan, queuing them if it's busy (async mode skips scans when it falls behind) | Why replays give identical results at any speed and on any machine |
| **Scan matching** | Lining up a new lidar scan with the map/previous scans to see how the robot moved | How slam_toolbox corrects wheel-odometry drift |
| **Loop closure** | Recognising a place you've already been and fixing the error built up since | Our route is a loop that ends at its start, so slam_toolbox can close it |
| **rf2o** (range flow 2D odometry) | Lidar odometry: estimates how the robot moved between two consecutive scans from how every beam's distance changed ("range flow"), no wheels or IMU | Config B's odometry (3.3): `/odom_rf2o` + TF `odom → base_footprint`. Copied into `Code/third_party/rf2o_laser_odometry/` ("third-party code": code we didn't write, kept in our repo so every machine builds the same version) with one fix (it assumed scans centred on the lidar's forward axis; ours run 0..2π — `Code/third_party/README.md`) |
| **RTAB-Map** | A camera-based (RGB-D) SLAM package | Used for Configs C and E (Alyssa, 3.4) |
| **EKF** (extended Kalman filter) | Combines several noisy sensors into one better estimate, weighting each by how much it's trusted | Nikhil's custom EKF (3.2) fuses wheel odometry + IMU (D) or visual odometry + IMU (E); checked against `robot_localization` |
| **`robot_localization`** | The standard ROS 2 package of Kalman filters for robot odometry | Reference for checking our EKF (3.2); Config E's stand-in EKF for now |
| **Occupancy grid map** | A map made of small square cells, each free, occupied or unknown | slam_toolbox's map, saved as `map.pgm` + `map.yaml`. In RViz2: **light grey/white** = seen and empty · **black edges** = solid surfaces the lidar hit · **dark grey** = never seen (outside the walls, and inside solid furniture the beams can't enter) |
| **TF / frames** | ROS's tree of coordinate frames and the transforms between them | `map → odom → base_footprint → base_link → base_scan / imu_link / camera_link`. Odometry gives `odom → base_footprint`; SLAM adds `map → odom` (its correction) |

## 6. ROS and tools

| Term | What it means | In this project |
|---|---|---|
| **ROS 2 Humble** | The robot software framework (version Humble, for Ubuntu 22.04) | Everything runs on it, on every machine |
| **Node / topic** | A node is one running program; nodes talk by publishing messages on named topics | e.g. slam_toolbox (node) reads `/scan` and `/odom` (topics) and publishes `/map` |
| **Launch file** | Starts several nodes at once with their settings | `sim.launch.py` (simulation), `record.launch.py` (recording), `replay.launch.py` (replay + SLAM) |
| **QoS** (quality of service): *reliable* vs. *best effort* | How a topic delivers messages. Reliable: lost pieces are sent again, every message arrives. Best effort: whatever doesn't arrive in time is dropped (fine for small, frequent messages) | RTAB-Map subscribed to the camera best effort by default: ~80 % of the 1–2 MB images never reached it, so the camera configs lost track in the turns. Since 2026-12-06 reliable (`qos: 1`, task 3.4) |
| **Parameter file (YAML)** | A node's settings in a text file, listed under the node's name | `Code/pipeline/config/*.yaml`. The name must match the node's full name including its namespace (`/**/name` matches any namespace) — otherwise ROS ignores the settings without any warning |
| **Unit test (`pytest`)** | A small automatic check of one piece of code | `python3 -m pytest Code/noise_injection -q` and `Code/slam_ekf/test` (3.1, 3.2) |
| **Gazebo Fortress** | The 3D robot simulator (physics + sensors) | Simulates the robot and the lab; renders its sensors on the CPU under WSL2. Connected to ROS by the `ros_gz` bridge |
| **RViz2** | ROS's viewer: shows maps, scans, paths, robot | Only for watching — it never changes a result. In a replay: map, scan, **true path (green) vs. SLAM path (red)** |
| **WSL2 / WSLg** | Ubuntu inside Windows / the part that shows Linux windows on the Windows desktop | If Linux windows stop appearing: `wsl --shutdown` |
| **GitHub Release** | Files attached to a tagged version of a repo, outside git history (up to 2 GB each) | Where the bags live: `bags-v1` (official), `dev-clips-v1` (30 s clips) |
| **GitHub CLI (`gh`)** | GitHub from the terminal, logged in as you | Downloads the (private) release straight into Ubuntu — `fetch_bags.sh` uses it; also `gh pr list/view/create` for pull requests |
| **Manifest** | A list of every installed package version | `Code/setup/manifests/`: compared across machines (Stage 0.2, 4.1) |
| **Package hold** | Tells apt never to update a package | Keeps every machine's ROS + Gazebo versions frozen for the experiment |
| **Smoke test / clone test** | A quick end-to-end check that everything works / the same on a fresh copy of a branch | `smoke_test.sh` (Gazebo → sensors → SLAM → RViz2); `clone_test.sh` before every merge |
