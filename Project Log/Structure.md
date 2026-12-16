# Project Structure — EECE 5550 "Sensors in SLAM"

| Place | What's there |
|---|---|
| **GitHub repo** https://github.com/mic0430/EECE5550_Proj | Code, setup kit, project log, proposal |
| **Your working copy** | Your clone of the repo — **edit here**. Either inside Ubuntu at `~/eece5550_ws/src/EECE5550`, or a local Windows folder (e.g. `C:\Users\<you>\EECE5550`, **not** OneDrive) linked to that path. Either way, builds run in Ubuntu |

| Same repo folder seen from... | Path |
|---|---|
| Ubuntu | `~/eece5550_ws/src/EECE5550` (a folder, or a link to the Windows folder) |
| Windows (repo in a Windows folder) | `C:\Users\<you>\EECE5550` — open it in VS Code directly |
| Windows (repo inside Ubuntu) | `\\wsl.localhost\Ubuntu-22.04\home\<linux-user>\eece5550_ws\src\EECE5550` |

---

## 1. The repo (`EECE5550/`)

```
EECE5550/
├── README.md                          Project overview, quick start, and the two-official-rosbags plan (why record once)
├── SETUP.md                           One-page setup for new teammates: Ubuntu -> GitHub login -> clone + install -> check -> manifest
├── .gitignore                         Keeps colcon build/ install/ log/, rosbags (*.mcap, *.db3) and run logs out of git
├── .gitattributes                     Unix line endings for every file, even when edited/committed from Windows
├── .github/CODEOWNERS                 mic0430 owns the whole repo: every pull request requests mic0430's review
├── Code/                              ALL project code
│   ├── README.md                      What goes in Code/ and how to add a ROS package
│   ├── setup/                         Team environment setup kit (everyone uses the same one)
│   │   ├── README.md                  Guide: WSL / Mac VM -> clone -> run script -> verify; daily use; troubleshooting
│   │   ├── setup_ros2_humble_wsl.sh   One installer: apt packages (incl. Gazebo Fortress + ros_gz), workspace build, venv, ~/.bashrc block
│   │   │                                --system  apt packages (needs sudo/root)
│   │   │                                --user    workspace build + venv + ~/.bashrc (normal user)
│   │   │                                --check   verifies everything is installed (incl. our packages)
│   │   │                                --manifest [FILE]  writes installed versions to a file
│   │   ├── smoke_test.sh              End-to-end PASS/FAIL test: Gazebo -> sensors -> lidar sanity -> drive -> slam_toolbox map -> RViz2
│   │   ├── clone_test.sh              Before merging: fresh clone of a branch inside Ubuntu -> scripts executable -> build -> smoke test
│   │   └── manifests/                 Installed versions per machine (`--manifest`); diff against the reference
│   │       ├── reference_env.txt      Reference laptop (Michael)
│   │       ├── eece5550_env_alyssawu.txt  Alyssa (Windows/WSL2)
│   │       └── eece5550_env_nkhot23.txt   Nikhil (Mac, Ubuntu ARM64 VM)
│   ├── pipeline/                      Official data (Stage 1.4) and one-command runs (Stage 2+)
│   │   ├── record_official.sh         Records the two official bags once (reference laptop), checksums, release files
│   │   ├── fetch_bags.sh              Everyone: download GitHub release bags-v1 -> ~/bags/official, verify SHA-256
│   │   ├── datasets.yaml              The official bags: commit, release, SHA-256, size, duration (written by record_official.sh)
│   │   ├── run_condition.sh           One run: <world> <config> <seed> -> checksum, replay, metrics.json in results/seed0 or seeds1-10
│   │   ├── run_seeds.sh               The 100 official runs (Stage 4.2): one seed at a time -- noisy bags, 10 conditions, delete bags
│   │   ├── launch/replay.launch.py    Replay a bag through a config's SLAM (A–E): robot model + odometry + SLAM + recorder
│   │   ├── wait_for_subscribers.py    Used by the replay: the bag starts only once SLAM and the recorder are listening
│   │   └── config/                    slam_toolbox_sync.yaml (A/B/D/F), rtabmap.yaml (C/E), ekf_standin.yaml (E, robot_localization),
│   │                                  replay.rviz (map + true vs. SLAM path)
│   ├── evaluation/                    Scoring (Implementation Proposal 4.5)
│   │   ├── pose_recorder.py           During a replay: traj_est.tum (SLAM pose at every scan), traj_gt.tum, traj_odom.tum
│   │   ├── metrics.py                 ATE + RPE with evo, + map accuracy / ghost cells / failure -> metrics.json
│   │   ├── map_metrics.py             Map vs. true map (lab_layout.py), ghost cells, failure flag; --plot -> map_check.png
│   │   ├── collect_results.py         All runs' metrics.json -> results/seed0/results.csv (one row per run; after every run)
│   │   ├── plot_run.py                plot.png: map + true / SLAM / odometry paths + error over time
│   │   ├── summarize.py               Table of Conditions 1-10 + ATE bar chart for one seed, from results.csv (--seed N)
│   │   └── analyze_seeds.py           Seeds 1-10 (5.1): mean +- std, paired Wilcoxon tests + Holm, figures -> results/seeds1-10/analysis/
│   ├── noise_injection/               Stage 3.1 (Nikhil): seeded sensor noise on a copy of an official bag (Python, venv)
│   │   ├── README.md                  How to run it; the noise model with a source for every value; design decisions
│   │   ├── inject_noise.py            <world> <seed> [--no-camera] [--scale k] -> ~/bags/noisy/... + noise.yaml
│   │   ├── noise_model.py             The noise model (one random generator per sensor stream)
│   │   ├── check_noise.py             Measured noise of a noisy bag vs. the model
│   │   ├── repeat_test.sh             Same seed twice -> identical SHA-256
│   │   └── test_noise_model.py        Unit tests (pytest)
│   ├── slam_ekf/                      ROS package, Stage 3.2 (Nikhil): our EKF — wheel odometry + IMU gyro, with gyro bias
│   │   ├── README.md                  Filter, design decisions, results, comparison with robot_localization
│   │   ├── slam_ekf/ekf_core.py       The filter in plain numpy (shared by the offline runner and the node)
│   │   ├── slam_ekf/ekf_node.py       ROS node: /odom + /imu -> /odometry/ekf + TF odom -> base_footprint (Config D)
│   │   ├── config/                    ekf.yaml (every filter value), robot_localization.yaml (comparison)
│   │   ├── test/                      Unit tests (pytest)
│   │   └── tools/                     run_offline.py (bag -> trajectory + ATE), compare.launch.py + compare.py (vs. robot_localization)
│   ├── third_party/                   Code we didn't write, copied in (no Humble apt package) so every machine builds the same
│   │   ├── README.md                  Upstream, version, licence, and our one change to each package
│   │   └── rf2o_laser_odometry/       ROS package (C++, GPL-3.0), Stage 3.3: lidar odometry from /scan alone (Config B);
│   │                                    upstream commit b38c68e + our fix for scans that run 0..2π
│   ├── tb3_slam_description/          ROS package: our TurtleBot3 Waffle (no Gazebo build dependencies)
│   │   ├── package.xml, CMakeLists.txt
│   │   ├── urdf/waffle_slam.urdf.xacro  Robot + sensors + Gazebo Fortress plugins; tunable rates/resolution at the top
│   │   └── tools/sensor_layout.py   Draws Project Log/Robot Sensors.png from the model file (positions, rates, configs)
│   └── tb3_slam_sim/                  ROS package: simulation
│       ├── package.xml, CMakeLists.txt
│       ├── launch/sim.launch.py       Gazebo server (CPU-rendered sensors) + window + robot + ROS bridge (+ RViz2)
│       │                                args: world gui rviz odom_tf cpu_render render_engine x y yaw
│       ├── launch/record.launch.py    One-command recording: headless sim + route follower + rosbag2 (MCAP, zstd); clip:=N for dev clips
│       ├── worlds/test_room.sdf       6 m x 5 m room with 3 obstacles, for checking robot and sensors
│       ├── worlds/lab_static.sdf      10 m x 8 m lab: walls, furniture, 17 posters — GENERATED by tools/lab_layout.py
│       ├── worlds/lab_dynamic.sdf     Same lab + 3 obstacles circling near the route (VelocityControl) — GENERATED
│       ├── worlds/textures/           poster_00..16.png: one seeded random-shape image per poster (camera features) — GENERATED
│       ├── config/bridge.yaml         Which Gazebo topics become which ROS topics (no odom/ground-truth TF on purpose)
│       ├── config/lab_route.yaml      Route waypoints, speed, turn rate for route_follower.py — GENERATED by tools/lab_layout.py
│       ├── rviz/sim.rviz              RViz2 layout: robot, lidar, wheel odometry, RGB + depth images
│       ├── scripts/odom_to_tf.py      Publishes odom -> base_footprint TF from /odom (live viewing; replay configs)
│       ├── scripts/route_follower.py  Drives the route on the ground-truth pose (turn on the spot, drive straight), stops at the start
│       ├── tools/lab_layout.py        Lab layout, single source: walls, furniture, posters, moving obstacles, route + clearance
│       │                                checks; draws the floor plan, writes lab_static.sdf + lab_dynamic.sdf (later: ground-truth map)
│       ├── tools/route_repeatability.py  Compares route_follower path logs: largest difference between runs (< 2 cm)
│       └── docs/lab_floor_plan.png    Top-down floor plan of both lab worlds (moving obstacles drawn with their circles)
├── Project Log/
│   ├── Progress.md                    Overall %, Level 1/2/3 task lists, key decisions, session log
│   ├── Stages.md                      Fixed reference: every stage (0-6), its tasks, owners, what they involve, done-when, timeline
│   ├── Command List.md                Tested terminal commands (PowerShell + Ubuntu) grouped by task
│   ├── Structure.md                   This file — what each folder and file is for
│   ├── Terms.md                       Glossary: ATE, RMSE, RPE, bag, seed, sync mode, ... — what each means in this project
│   ├── Questions.md                   What we're trying to find out: proposal questions, upcoming design questions, observations
│   ├── Robot Sensors.png              One page: where each sensor sits on the Waffle, what it publishes, which config uses it
│   └── Implementation Proposal.pdf    How we build it: architecture, same workspace on every machine, pipeline, stages + owners
├── results/                           Run results (made by run_condition.sh), two sets with the same layout:
│   ├── seed0/                         Clean bags (seed 0): one development run per condition, Stages 2-3
│   │   ├── results.csv                One row per run (condition, config, world, seed, ATE, RPE, odometry ATE, map, ghost cells, failed, commit)
│   │   ├── summary_s0.md              Seed-0 summary: tables, figures, findings (preliminary: no added noise, one run each)
│   │   ├── summary_s0_table.md / _ate.png  Tables (trajectory; map + failure) + ATE bar chart, made by summarize.py --seed 0
│   │   └── <config>/<world>/s0/       e.g. A/static/s0 = Condition 1: metrics.json, run_info.yaml, map.pgm/.yaml,
│   │                                    traj_est/gt/odom.tum, rviz.png (RViz2 screenshot, kept on RERUN), plot.png (plot_run.py),
│   │                                    map_check.png (map_metrics.py). replay.log stays local
│   └── seeds1-10/                     The 100 official runs (Stage 4.2, noisy seeds 1-10, run_seeds.sh): results.csv +
│       │                                <config>/<world>/s<seed>/ with the same files (no rviz.png: headless)
│       ├── summary.md                 Findings of the 100 runs (5.1), one section per question
│       └── analysis/                  Made by analyze_seeds.py: tables.md, tests.csv, heading.csv + 8 figures
└── Deliverables/
    └── EECE5550 Project Proposal.docx.pdf   The proposal (goals, Levels 1-3, Table I configs A-F)
```

ROS packages go under `Code/`. Because the repo sits at `~/eece5550_ws/src/EECE5550`, `colcon build` in
`~/eece5550_ws` finds them automatically.

**ROS topics from the simulation:** `/clock /cmd_vel /odom /ground_truth /joint_states /imu /scan
/camera/image_raw /camera/camera_info /camera/depth/image_raw /camera/depth/camera_info` (+ `/robot_description`,
`/tf`, `/tf_static` from robot_state_publisher).

## 2. Inside Ubuntu (outside the repo)

```
~/
├── eece5550_ws/                       colcon (ROS 2) workspace — BUILD AND RUN HERE
│   ├── src/EECE5550                   The team repo (section 1), as a folder or a link to the Windows folder
│   └── build/  install/  log/         Generated by `colcon build` — never edit, never commit
├── .venvs/slam-eval/                  Python venv for analysis: evo 1.38.0, numpy, scipy, pandas, matplotlib, rosbags
├── .bashrc                            Managed block "# >>> eece5550-slam >>>" ... "<<<": sources ROS + workspace,
│                                        TURTLEBOT3_MODEL=waffle, NVIDIA GPU if present, adds the venv's bin/ to the END of PATH
├── .bashrc.bak.eece5550               Backup of ~/.bashrc made by the setup script
├── .evo/settings.json                 evo settings (created on first run)
└── bags/                             Rosbags — never in git
    ├── official/static, dynamic/      The two official bags (from GitHub release bags-v1) + SHA256SUMS, env_manifest.txt
    ├── noisy/                         <world>_s<seed>[_nocam]/ from inject_noise.py (Stage 3.1), each with noise.yaml
    └── dev/                           30 s dev clips (Stage 1.3; GitHub release dev-clips-v1)

/opt/ros/humble/                       ROS 2 Humble + apt-installed ROS packages (ros_gz, slam_toolbox, ...) — don't edit
/opt/ros/humble/share/turtlebot3_description/meshes/   TurtleBot3 3D meshes our Waffle reuses
/usr/lib/x86_64-linux-gnu/ign-gazebo-6/plugins/        Gazebo Fortress system plugins (diff drive, sensors, ...)
/tmp/eece5550_smoke/                   Logs from the last smoke_test.sh run — /tmp is wiped when WSL restarts
/tmp/eece5550_clone_test/              Workspace + build log from the last clone_test.sh run
```

## 3. How the pieces fit

```
Code/setup/setup_ros2_humble_wsl.sh ──installs──> /opt/ros/humble (+ Gazebo Fortress, ros_gz, SLAM)
        │                                         builds ~/eece5550_ws, ~/.venvs/slam-eval, ~/.bashrc block
        └──--manifest──> Code/setup/manifests/*.txt  (compare machines)

ros2 launch tb3_slam_sim sim.launch.py
   Gazebo server (physics + CPU-rendered sensors) ── ros_gz bridge ──> ROS topics ──> RViz2 / slam_toolbox / rosbag
   Gazebo window (GPU)          robot_state_publisher (waffle_slam.urdf.xacro) ──> /robot_description, /tf_static

Recording machine:  sim (static + dynamic world, scripted route) ──record──> 2 official bags ──share──> team
Any machine:        bag ──seeded noise──> EKF (D/E/F) ──> slam_toolbox / RTAB-Map ──> evo (ATE, RPE, ...)
Team:               git pull ──> edit in your working copy ──> colcon build ──> git push
```

## 4. Planned additions (not created yet)

| Path | Purpose | Progress task |
|---|---|---|
| `Code/benchmark/` | Repeat check (same bag + seed, 3× → same numbers) | 4.1 |

*Update this file whenever folders or files are added, moved or removed.*
