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
├── .gitignore                         Keeps colcon build/ install/ log/ and rosbags (*.mcap, *.db3) out of git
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
│   │   └── manifests/
│   │       └── reference_env.txt      Versions on the reference machine; add yours and diff
│   ├── tb3_slam_description/          ROS package: our TurtleBot3 Waffle (no Gazebo build dependencies)
│   │   ├── package.xml, CMakeLists.txt
│   │   └── urdf/waffle_slam.urdf.xacro  Robot + sensors + Gazebo Fortress plugins; tunable rates/resolution at the top
│   └── tb3_slam_sim/                  ROS package: simulation
│       ├── package.xml, CMakeLists.txt
│       ├── launch/sim.launch.py       Gazebo server (CPU-rendered sensors) + window + robot + ROS bridge (+ RViz2)
│       │                                args: world gui rviz odom_tf cpu_render render_engine x y yaw
│       ├── worlds/test_room.sdf       6 m x 5 m room with 3 obstacles, for checking robot and sensors
│       ├── config/bridge.yaml         Which Gazebo topics become which ROS topics (no odom/ground-truth TF on purpose)
│       ├── rviz/sim.rviz              RViz2 layout: robot, lidar, wheel odometry, RGB + depth images
│       ├── scripts/odom_to_tf.py      Publishes odom -> base_footprint TF from /odom (live viewing; replay configs)
│       ├── tools/lab_layout.py        Lab layout, single source: walls, furniture, posters, route + clearance check;
│       │                                draws the floor plan (later also writes lab_static/lab_dynamic.sdf + ground-truth map)
│       └── docs/lab_floor_plan.png    Top-down floor plan of the lab world (draft for review)
├── Project Log/
│   ├── Progress.md                    Overall %, Level 1/2/3 task lists, key decisions, session log
│   ├── Stages.md                      Fixed reference: every stage (0-6), its tasks, owners, what they involve, done-when, timeline
│   ├── Command List.md                Tested terminal commands (PowerShell + Ubuntu) grouped by task
│   ├── Structure.md                   This file — what each folder and file is for
│   └── Implementation Proposal.pdf    How we build it: architecture, same workspace on every machine, pipeline, stages + owners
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
└── bags/  maps/                       (planned) official rosbags and saved maps — never in git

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
| `Code/tb3_slam_sim/worlds/` static + dynamic worlds | Same layout, textured walls; dynamic = obstacles on timed paths | 1.4 |
| route follower + record launch (in `Code/`) | Scripted route driven on ground truth; one-command official recording | 1.5, 1.6 |
| `Code/benchmark/` | Cross-machine check (same bag + seed → same numbers) | Other |
| noise injection, EKF, `run_condition.sh` (in `Code/`) | Seeded offline noise, EKF core + ROS wrapper, one command per condition × seed | 2.1, 2.2, 2.5 |
| `rf2o_laser_odometry` (source build) | Lidar scan-matching odometry for Config B | 2.3 |
| `~/bags/` (Ubuntu, not in git) | Official rosbags (MCAP) | 1.6 |

*Update this file whenever folders or files are added, moved or removed.*
