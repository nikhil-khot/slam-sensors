# Command List — EECE 5550 "Sensors in SLAM"

Commands used in this project, grouped by task. **Shared with the team.**

- 🪟 = run in **Windows PowerShell**
- 🐧 = run in the **Ubuntu 22.04 terminal** (WSL)
- `<you>` = your Windows username · `<linux-user>` = your Ubuntu username

Everything here was tested on the reference laptop on 2026-11-11 unless marked *(planned)*.

**Mac users:** sections 1–2 are Windows/WSL-only. Run every 🐧 command in your Ubuntu VM's terminal instead
(the simulation runs slower in a VM). See `Code/setup/README.md` step 1b.

---

## 1. WSL basics 🪟

| Command | What it does |
|---|---|
| `wsl ~` | Open Ubuntu (default distro) in your Linux home folder |
| `wsl -d Ubuntu-22.04` | Open a specific distro. Use this if 22.04 isn't your default |
| `wsl -l -v` | List distros, running/stopped, WSL version (must be **2**) |
| `wsl --status` | Show default distro and version |
| `wsl --set-default Ubuntu-22.04` | Make 22.04 the default |
| `wsl --shutdown` | Stop all of WSL. Needed after editing `.wslconfig`; also the fix for a "stuck" WSL |
| `wsl --terminate Ubuntu-22.04` | Stop only this distro |
| `wsl --update` | Update WSL + WSLg (the graphics support) |
| `wsl --install -d Ubuntu-22.04` | **First time only, as Administrator** — install Ubuntu 22.04 |

**Several terminals at once:** ROS needs 3–4 terminals (Gazebo, SLAM, RViz2, teleop/recording). In **Windows Terminal**, `Alt+Shift+D` splits the current pane. Or open more tabs from the Start menu → *Ubuntu 22.04*.

## 2. Moving between Windows and Ubuntu files

| Where | Command | What it does |
|---|---|---|
| 🐧 | `cd ~/eece5550_ws/src/EECE5550` | Go to the team repo (code, setup, shared project log) |
| 🐧 | `cd ~/eece5550_ws` | Go to the ROS workspace root (where you run `colcon build`) |
| 🪟 | `cd C:\Users\<you>\EECE5550` | Go to the repo, if you keep it in a local Windows folder (`Code/setup/README.md` step 2) |
| 🪟 | `code C:\Users\<you>\EECE5550` | Open that Windows folder in VS Code |
| 🐧 | `ls -l ~/eece5550_ws/src/` | Where the workspace link points (`EECE5550 -> /mnt/c/Users/<you>/EECE5550`), if you keep the repo in a Windows folder |
| 🐧 | `ln -sfn /mnt/c/Users/<you>/EECE5550 ~/eece5550_ws/src/EECE5550` | Re-point the link after moving the Windows folder (e.g. out of OneDrive), then `cd ~/eece5550_ws && colcon build --symlink-install` |
| 🪟 | Explorer / VS Code: `\\wsl.localhost\Ubuntu-22.04\home\<linux-user>\eece5550_ws\src\EECE5550` | The repo seen from Windows, if it lives inside Ubuntu |
| 🐧 | `explorer.exe .` | Open the current Ubuntu folder in Windows Explorer |
| 🐧 | `code .` | Open the current folder in VS Code (WSL mode; VS Code's WSL extension sets itself up the first time) |
| 🐧 | `wslpath 'C:\Users\<you>\Downloads'` | Windows path → Ubuntu path (`/mnt/c/Users/<you>/Downloads`) |
| 🐧 | `wslpath -w ~` | Ubuntu path → Windows path (`\\wsl.localhost\Ubuntu-22.04\home\<linux-user>`) |
| 🪟 | Explorer address bar: `\\wsl$\Ubuntu-22.04\home\<linux-user>` | Browse your Ubuntu files from Windows |

## 3. Environment setup and checks 🐧

The setup scripts live in the repo's `Code/setup/` folder (`cd ~/eece5550_ws/src/EECE5550/Code/setup`; see `Code/setup/README.md`).

| Command | What it does |
|---|---|
| `bash setup_ros2_humble_wsl.sh` | Full install (asks for your sudo password once) |
| `bash setup_ros2_humble_wsl.sh --check` | Verify everything is installed (every line should say `ok`) |
| `bash setup_ros2_humble_wsl.sh --manifest` | Write your versions to `~/eece5550_env_<linux-user>.txt` to compare with the team |
| `bash smoke_test.sh` | End-to-end test: Gazebo → sensors → slam_toolbox → RViz2. Must end in `PASSED` |
| `SW=1 bash smoke_test.sh` | Same, with CPU rendering for everything (machines whose GPU can't run Gazebo/RViz2) |
| `bash clone_test.sh origin/<branch>` | **Before merging a pull request** (`git fetch` first): fresh clone of the branch inside Ubuntu → scripts executable → build → smoke test. Must end in `CLONE TEST PASSED`. No argument = the branch you're on (committed state) |
| `source ~/.bashrc` | Reload environment in the current terminal (new terminals do it automatically) |
| `printenv \| grep -E 'ROS_DISTRO\|TURTLEBOT3'` | Should show `ROS_DISTRO=humble`, `TURTLEBOT3_MODEL=waffle` |
| `glxinfo -B \| grep renderer` | Which GPU is rendering (`llvmpipe` = CPU, slow) |
| `free -h` · `nproc` · `df -h ~` | RAM, CPU cores, disk space available to WSL |
| `sed -i 's/\r$//' <script>.sh` | Fix `$'\r': command not found` (Windows line endings) |

## 4. Simulation — Gazebo Fortress + our Waffle 🐧

| Command | What it does |
|---|---|
| `ros2 launch tb3_slam_sim sim.launch.py` | Gazebo window + our Waffle in `test_room` + ROS bridge + RViz2 |
| `ros2 launch tb3_slam_sim sim.launch.py gui:=false rviz:=false` | Same, headless (no windows) — for recordings |
| `ros2 launch tb3_slam_sim sim.launch.py world:=<name>` | Another world from `Code/tb3_slam_sim/worlds/<name>.sdf` |
| `ros2 launch tb3_slam_sim sim.launch.py world:=lab_static x:=1.8 y:=2.0` | The 10 × 8 m lab (Stage 1.1: walls, furniture, 17 textured posters), robot at the route start. Build once after the world file is added: `cd ~/eece5550_ws && colcon build --symlink-install` |
| `ros2 launch tb3_slam_sim sim.launch.py world:=lab_dynamic x:=1.8 y:=2.0` | Same lab + 3 moving obstacles circling near the route at 0.25 m/s (positions are a fixed function of sim time — same in every run) |
| `ros2 run tb3_slam_sim route_follower.py --ros-args -p use_sim_time:=true` | **Drive the scripted route** (Stage 1.2; second terminal, lab world running): waits 3 s, follows the waypoints in `config/lab_route.yaml` on the **ground-truth** pose (~3.2 min sim time), stops back at the start and exits. Add `-p path_log:=<file>.csv` to save the path |
| `python3 Code/tb3_slam_sim/tools/route_repeatability.py run1.csv run2.csv run3.csv` | (from the repo folder) Compare saved paths: largest difference from run 1, must be < 2 cm |
| `ros2 run teleop_twist_keyboard teleop_twist_keyboard` | **Easiest way to drive** (second terminal; click its window first). `i` forward · `,` back · `j`/`l` turn left/right on the spot · `u`/`o` forward + turn left/right · `m`/`.` back + turn · **`k` stop**. A key jumps straight to the set speed and the robot **keeps doing it until you press `k`** (or another key) — it is not one step per press. Starts at 0.5 m/s: `z` = slower (−10 % per press), `q` = faster |
| `ros2 run turtlebot3_teleop teleop_keyboard` | TurtleBot3's own keyboard tool: `w`/`x` speed up/down, `a`/`d` turn, `s` or space = stop. Each press only adds 0.01 m/s or 0.1 rad/s, and the last speed keeps being sent until you press `s` |
| `ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"` | Stop the robot |
| `ign topic -l` | List Gazebo-side topics (before the bridge) |
| `ign topic -e -n 1 -t /stats` | One message of simulation stats; `real_time_factor` 1.0 = real time |
| `pkill -f "ign gazebo"` | Kill a stuck or leftover Gazebo |
| `~/.venvs/slam-eval/bin/python Code/tb3_slam_sim/tools/lab_layout.py` | (from the repo folder) Check the lab layout's route clearances, redraw `Code/tb3_slam_sim/docs/lab_floor_plan.png` check the moving obstacles' clearances, and regenerate `worlds/lab_static.sdf`, `worlds/lab_dynamic.sdf`, the poster images (`worlds/textures/`) and the route (`config/lab_route.yaml`); then rebuild |
| `source /opt/ros/humble/setup.bash && ~/.venvs/slam-eval/bin/python Code/tb3_slam_description/tools/sensor_layout.py` | (from the repo folder) Redraw `Project Log/Robot Sensors.png` from the robot model: sensor positions, topics, rates, which config uses which sensor, TF tree. Run it again after changing a sensor in the xacro |

## 5. SLAM 🐧

| Command | What it does |
|---|---|
| `ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true` | Lidar SLAM (Configs A, B, D). `use_sim_time:=true` is required with Gazebo or bag replay |
| `ros2 run nav2_map_server map_saver_cli -f ~/maps/my_map` | Save the current `/map` as `my_map.pgm` + `my_map.yaml` (`mkdir -p ~/maps` first) |

## 6. RViz2 🐧

| Command | What it does |
|---|---|
| `rviz2` | Open RViz2. Set **Fixed Frame** = `map`, then **Add → By topic**: `/map`, `/scan`; **Add → By display type**: `TF`, `RobotModel` |
| `rviz2 -d <file>.rviz` | Open a saved layout (save with *File → Save Config As*) |

## 7. Inspecting what ROS is doing 🐧

| Command | What it does |
|---|---|
| `ros2 topic list` | All active topics (`-t` also shows message types) |
| `ros2 topic hz /scan` | Publish rate of a topic (Ctrl+C to stop) |
| `ros2 topic echo /odom --once` | Print one message |
| `ros2 topic echo /map --once --no-arr` | Print one message without huge arrays (map data, images) |
| `ros2 topic info /scan -v` | Who publishes/subscribes, and their QoS |
| `ros2 node list` | Running nodes |
| `ros2 run tf2_ros tf2_echo map base_footprint` | Live transform between two frames |
| `ros2 run tf2_tools view_frames` | Writes a PDF of the whole TF tree to the current folder |
| `rqt_graph` | Diagram of nodes and topics |
| `ros2 daemon stop; ros2 daemon start` | Fix a stale/incomplete `ros2 topic list` |

## 8. Rosbags — recording and replaying runs 🐧

Keep bags in `~/bags` (Linux side), **not** on OneDrive — they get large.

| Command | What it does |
|---|---|
| `mkdir -p ~/bags && cd ~/bags` | Bag folder |
| `ros2 launch tb3_slam_sim record.launch.py world:=lab_static out:=$HOME/bags/dev/dev_lab_static_30s clip:=30` | **Dev clip** (Stage 1.3): headless lab + route follower + recording of every sensor (MCAP, zstd, sim-time stamps); stops by itself after 30 s of driving (~1 min wall, ~85–105 MB). `out` must not exist yet. Same with `world:=lab_dynamic` |
| `ros2 launch tb3_slam_sim record.launch.py world:=lab_static out:=$HOME/bags/<name>` | Whole route (Stage 1.4 official bags): stops by itself when the robot is back at the start |
| `bash Code/pipeline/record_official.sh` | **Official bags, once, reference laptop only** (Stage 1.4, ~9 min): records both lab worlds into `~/bags/official/{static,dynamic}`, checks 13 topics, writes checksums to `Code/pipeline/datasets.yaml` + `SHA256SUMS`, packs `.tar` files into `~/bags/official/release/`. Refuses with uncommitted `Code/`, an open simulation or existing bags |
| `bash Code/pipeline/record_level3.sh` | **Level 3 recordings (6.2), once, reference laptop only** (~12 min, no windows): the lab with 3 randomly wandering obstacles, and the 20 m corridor → `~/bags/level3/{random,corridor}`, checksums in `Code/pipeline/datasets_level3.yaml`. Refuses uncommitted changes in `Code/` and never overwrites *(rehearsed 2026-12-16)* |
| `~/.venvs/slam-eval/bin/python Code/tb3_slam_sim/tools/level3_worlds.py` | Writes the two Level 3 worlds, the random paths, the corridor route and both floor plans, and prints the clearances *(tested 2026-12-16)* |
| `bash Code/pipeline/fetch_bags.sh` | **Get the official bags** (everyone): downloads GitHub release `bags-v1` into `~/bags/official/`, unpacks, verifies SHA-256. Needs `gh` (below) |
| `sudo apt install gh` · `gh auth login` | Once, in Ubuntu: GitHub's command-line tool, used by `fetch_bags.sh` (GitHub.com → HTTPS → web browser) |
| `cd ~/bags/official && sha256sum -c SHA256SUMS` | Check the bags are exactly the official ones (every line `OK`) — before any run |
| `~/.venvs/slam-eval/bin/python Code/noise_injection/inject_noise.py static 1` | **Noisy bag** (Stage 3.1): official static bag + seed 1 → `~/bags/noisy/static_s1/` with `noise.yaml` (~1.5 min, 1.5 GB). Same seed → byte-identical bag on every machine. Seeds start at 1 (seed 0 = the official bag); an existing folder is never overwritten |
| `~/.venvs/slam-eval/bin/python Code/noise_injection/inject_noise.py dynamic 1 --no-camera` | Same without the camera topics (~20 MB, ~10 s) — enough for the lidar configs A, B, D → `~/bags/noisy/dynamic_s1_nocam/` *(tested on the Mac VM)* |
| `~/.venvs/slam-eval/bin/python Code/noise_injection/check_noise.py ~/bags/noisy/static_s1` | Measured noise of a noisy bag vs. the model *(tested on the Mac VM)* |
| `bash Code/noise_injection/repeat_test.sh` | Makes the same seed twice and compares the SHA-256 (must be identical) *(tested on the Mac VM)* |
| `ros2 bag record -s mcap -o run01 /scan /imu /odom /joint_states /ground_truth /camera/image_raw /camera/camera_info /camera/depth/image_raw /camera/depth/camera_info /tf_static /robot_description /clock /cmd_vel` | Record the official topic set as MCAP. **Ctrl+C to stop** |
| `ros2 bag record -s mcap -a -o run01` | Record **all** topics (big — avoid with the camera on) |
| `ros2 bag info run01` | Duration, message counts, topics |
| `ros2 bag play run01 --clock` | Replay and publish `/clock`, so nodes with `use_sim_time:=true` follow bag time. Don't run Gazebo at the same time |
| `ros2 bag play run01 -r 2.0` | Replay at 2× speed (`-l` = loop) |

## 9. Building our code 🐧

| Command | What it does |
|---|---|
| `cd ~/eece5550_ws && colcon build --symlink-install` | Build all packages in `src/` |
| `colcon build --symlink-install --packages-select <pkg>` | Build one package |
| `source install/setup.bash` | Use the new build in this terminal (new terminals do it automatically) |
| `rosdep install --from-paths src --ignore-src -y` | Install system dependencies of packages in `src/` |
| `cd src && ros2 pkg create --build-type ament_python <pkg>` | New Python ROS package |
| `rm -rf build install log` | Clean build (run in `~/eece5550_ws`) |
| `python3 -m pytest Code/noise_injection -q` · `python3 -m pytest Code/slam_ekf/test -q` | Unit tests of the noise model (11) and the EKF (8) — run from the repo folder. If `pytest` is missing: `sudo apt install python3-pytest` |

## 10. Evaluation — evo (ATE / RPE) 🐧

evo lives in `~/.venvs/slam-eval`; its commands are on your PATH. Order is always **reference (ground truth) first, then estimate**.
*(`/ground_truth` is published by the simulation; evo commands were tested on a bag with that topic.)*

| Command | What it does |
|---|---|
| `bash Code/pipeline/run_condition.sh static A 0` | **One run = world × config × seed** (from the repo folder; Stage 2.1 = `static A 0`): checks the bag's SHA-256 → replays it in real time through the config's SLAM (slam_toolbox sync, `Code/pipeline/config/`) → `results/seed0/A/static/s0/` in the repo with `traj_est/gt/odom.tum`, `map.pgm/.yaml`, `run_info.yaml`, **`metrics.json`** (ATE, RPE). **~3.5 min.** Skips runs that already have `metrics.json` (`RERUN=1` to redo). A replay stopped early (Ctrl+C, terminal closed) is **not scored** — run it again. Seed 0 = no added noise (seeds 1–10 need Stage 3.1) |
| `RVIZ=true bash Code/pipeline/run_condition.sh static A 0` | Same, watching it in RViz2: SLAM map, scan, **true path (green) vs. estimated path (red)**. Map: light grey = seen and empty, black edges = solid surfaces the lidar hit, dark grey = never seen. When the bag ends the terminal says *close RViz2 to score the run*: RViz2 **stays open until you close it** (time for a screenshot; close without saving), then the run is scored. Closing RViz2 earlier doesn't stop the run |
| `RERUN=1 RVIZ=true bash Code/pipeline/run_condition.sh static A 0` | Redo a run that's already done (here: watch Condition 1 again) |
| `RVIZ=true bash Code/pipeline/run_condition.sh dynamic A 0` | **Condition 2** (Config A, dynamic world): same, on the bag with the 3 moving obstacles → `results/seed0/A/dynamic/s0/`. Save your RViz2 screenshot there as `rviz.png` |
| `bash Code/pipeline/run_condition.sh static B 0` · `... dynamic B 0` | **Conditions 3 + 4** (Config B: lidar only — rf2o lidar odometry from `/scan` + slam_toolbox) → `results/seed0/B/<world>/s0/`; `traj_odom.tum` = rf2o's odometry. rf2o is built from `Code/third_party/` — after pulling it the first time, run `colcon build --symlink-install` in `~/eece5550_ws` |
| `bash Code/pipeline/run_condition.sh static D 0` · `... dynamic D 0` | **Conditions 7 + 8** (Config D: lidar + our EKF of wheel odometry and IMU) → `results/seed0/D/<world>/s0/`; `traj_odom.tum` = the EKF's output. Same options (`RVIZ`, `RERUN`, `RATE`) |
| `bash Code/pipeline/run_condition.sh static C 0` · `... static E 0` | **Conditions 5 / 9** (Config C: camera only, RTAB-Map; Config E: camera + IMU) → `results/seed0/C/...`, `results/seed0/E/...`; `dynamic` = Conditions 6 / 10 |
| `bash Code/pipeline/run_condition.sh static D 1` | **One run on a noisy bag** (seeds 1–10, Stage 4) → `results/seeds1-10/D/static/s1/`. Uses `~/bags/noisy/static_s1/` and makes it first if it's missing (~1.5 min, 1.5 GB); refuses a bag whose `noise.yaml` doesn't match the run or whose SHA-256 changed. Seed 0 still goes to `results/seed0/` *(tested 2026-12-11, seed 1, all 5 configs, both worlds)* |
| `bash Code/pipeline/run_seeds.sh` | **The 100 official runs** (Stage 4.2): seeds 1–10 × Conditions 1–10, ~7 h, headless → `results/seeds1-10/` + its `results.csv`. One seed at a time: makes its 2 noisy bags, runs its 10 conditions, deletes the bags (disk space); stops if < 5 GB free; run it again to continue after a stop (finished runs are skipped). Batch log: `~/run_seeds_<date>.log`. Keep the laptop plugged in and awake *(tested 2026-12-11 with seed 1: 10 runs, 42 min)* |
| `bash Code/pipeline/run_seeds.sh 3 5` · `KEEP_BAGS=1 ...` · `CONFIGS="A D" ...` | Only seeds 3–5 · keep the noisy bags afterwards · only some configs |
| `bash Code/pipeline/run_level3.sh sweep` | **Level 3, noise sweep (6.4):** noise ×0.5, ×2, ×4 × Configs A + D × both worlds × seeds 1–10 = 120 runs, ~1 h → `results/level3/noise_sweep/x<level>/` (×1 = the official runs). Four replays side by side at double speed: checked to give the official seed-1 results byte for byte. Same options as `run_seeds.sh`: `sweep 1 3` = seeds 1–3 only, `KEEP_BAGS=1`; run it again to continue *(tested 2026-12-16 with one seed)* |
| `bash Code/pipeline/run_level3.sh worlds` | **Level 3, random world + corridor (6.2):** Configs A + D × seeds 1–10 = 40 runs, ~25 min → `results/level3/worlds/`. Needs the two recordings in `~/bags/level3/` (§8) *(tested 2026-12-16 with one seed)* |
| `bash Code/pipeline/run_level3.sh fusion` | **Level 3, Config F (6.1):** Conditions 11 + 12 × seeds 1–10 = 20 runs, ~2 h, one at a time in real time → `results/level3/config_f/` |
| `NOISE_SCALE=2 bash Code/pipeline/run_condition.sh static D 1` · `... random A 1` · `... static F 1` | One Level 3 run. More options (camera-free bags, several replays side by side): top of the script |
| `RATE=0.5 bash Code/pipeline/run_condition.sh static A 0` | Half-speed playback (~7 min) for slow machines. Sync mode gives the same result at 0.5×, 1× and 2× |
| `~/.venvs/slam-eval/bin/python Code/evaluation/plot_run.py results/seed0/A/static/s0` | Picture of a run → `plot.png`: map + true / SLAM / odometry paths, and position error over time |
| `~/.venvs/slam-eval/bin/python Code/evaluation/summarize.py --seed 0` | Summary of one seed from `results/seed0/results.csv` → `results/seed0/summary_s0_table.md` (Conditions 1–10: trajectory table + map/failure table) + `results/seed0/summary_s0_ate.png` (ATE bar chart). `--plot-runs` also redraws every run's `plot.png` and `map_check.png` |
| `~/.venvs/slam-eval/bin/python Code/evaluation/analyze_seeds.py` | **Statistics of the 100 official runs** (5.1, ~45 s, changes no run): mean ± std, paired Wilcoxon tests with Holm correction, figures → `results/seeds1-10/analysis/`. The findings in `results/seeds1-10/summary.md` are written by hand *(tested 2026-12-15)* |
| `~/.venvs/slam-eval/bin/python Code/evaluation/report_figures.py` | Draws figures 3–7 of the final report (one IEEE column wide, 8-pt text) from the official runs → `Deliverables/Report Figures/` (~2 min) |
| `~/.venvs/slam-eval/bin/python Code/evaluation/poster_flicker.py static` | How often distant posters vanish from the simulated camera images (Questions O9; `static` or `dynamic`, ~1 min, reads the official bag) *(tested 2026-12-16)* |
| `~/.venvs/slam-eval/bin/python Code/evaluation/metrics.py results/seed0/A/static/s0` | Re-score a run → `metrics.json`: ATE, RPE, map accuracy, ghost cells, failure flag (run by `run_condition.sh`) |
| `~/.venvs/slam-eval/bin/python Code/evaluation/map_metrics.py results/seed0/A/dynamic/s0 --plot results/seed0/A/dynamic/s0/map_check.png` | Map accuracy, ghost cells and failure flag of a run, printed (not saved); `--plot` draws the map against the true map |
| `python3 Code/evaluation/collect_results.py` | Rebuild `results/seed0/results.csv` and `results/seeds1-10/results.csv` from every run's `metrics.json` (one row per run: condition, config, world, seed, ATE, RPE, odometry ATE, map, ghost cells, failed, commit). `run_condition.sh` does it after each run; run it by hand after moving/deleting a run folder, or if two branches both changed the CSV |
| `~/.venvs/slam-eval/bin/python Code/slam_ekf/tools/run_offline.py ~/bags/noisy/static_s1_nocam ~/ekf/static_s1` | The EKF alone over a bag, offline → `traj_ekf.tum` + its ATE/RPE vs. raw `/odom` (no SLAM, a few seconds) *(tested on the Mac VM)* |
| `evo_traj bag2 run01 /odom /ground_truth --plot` | Plot trajectories from a bag (window opens via WSLg) |
| `evo_ape bag2 run01 /ground_truth /odom -va --plot` | **ATE**: `-a` aligns trajectories, `-v` prints stats (rmse, mean, max...) |
| `evo_rpe bag2 run01 /ground_truth /odom -va --delta 1 --delta_unit m` | **RPE** (drift) per 1 m travelled |
| `... --save_results results/run01_ape.zip --save_plot results/run01_ape.pdf` | Add to `evo_ape`/`evo_rpe` to keep the numbers and the figure |
| `evo_res results/*_ape.zip -p --use_filenames` | Compare many runs (table + plots). `--use_filenames` is needed because every run's estimate is named `/odom` |
| `~/.venvs/slam-eval/bin/python analyze.py` | Run our own analysis scripts with the venv's Python (numpy, pandas, scipy, evo) |

## 11. Git — team repo 🐧

Repo: https://github.com/mic0430/EECE5550_Proj (private — ask mic0430 for access) · working copy: `~/eece5550_ws/src/EECE5550`

**Workflow:** `main` always builds and passes the smoke test, so nobody commits to `main` directly. One branch per
task → push it → open a pull request on GitHub → mic0430 reviews and merges. Don't edit `Project Log/`.

| Command | What it does |
|---|---|
| `git config --global credential.helper "/mnt/c/Program\ Files/Git/mingw64/bin/git-credential-manager.exe"` | **Windows/WSL2, once, before cloning:** Ubuntu uses Git for Windows' GitHub login (private repo) |
| `git config --global credential.helper store` | **Mac VM, once, before cloning:** remember a GitHub token (classic, **repo** scope) pasted as the password *(not tested on a Mac yet)* |
| `git clone https://github.com/mic0430/EECE5550_Proj.git ~/eece5550_ws/src/EECE5550` | First time: get the repo into your workspace |
| `git checkout main && git pull` | **Before starting a task:** get the latest `main` |
| `git checkout -b feat/<task>` | New branch for the task, e.g. `feat/ekf`, `feat/noise`, `setup/<your-name>` |
| `git checkout main && git pull` · `git checkout feat/<task> && git merge main` | Bring fixes merged into `main` into your branch |
| `git status` | What changed / what's staged |
| `git add <file>` · `git add -A` | Stage changes |
| `git commit -m "short message"` | Save a snapshot locally (on your branch) |
| `chmod +x <file>` | Make a new script executable (Ubuntu) — `ros2 run`/`ros2 launch` only start executable files; git records it on commit |
| `git update-index --chmod=+x <file>` | Same, when committing from Windows (git there can't see the flag) |
| `git push -u origin feat/<task>` | Upload the branch (first push; later just `git push`). Then on GitHub: **Compare & pull request** |
| `git checkout main && git pull` · `git branch -d feat/<task>` | After the pull request is merged: back to `main`, delete your local branch |
| `git fetch --prune` | Forget branches that were deleted on GitHub |
| `git log --oneline -10` | Last 10 commits |
| `git diff` | Unstaged changes, line by line |

Never commit rosbags, `build/`, `install/` or `log/` — the repo's `.gitignore` blocks them.

## 12. Quick fixes

| Where | Command | When |
|---|---|---|
| 🐧 | `pkill -f "ign gazebo"` | Gazebo won't start / old robot still there |
| 🐧 | `ros2 launch tb3_slam_sim sim.launch.py cpu_render:=true` | Lidar shows only tiny ranges (it's the default — make sure nobody set it to `false`) |
| 🐧 | `export LIBGL_ALWAYS_SOFTWARE=1` | Gazebo/RViz2 window is black → CPU rendering **for this terminal only** |
| 🐧 | `chmod +x <file>` then `cd ~/eece5550_ws && colcon build --symlink-install` | `executable '<file>' not found on the libexec directory` — the script isn't executable (first `git pull`: the fix may already be on `main`) |
| 🐧 | `rosdep update` | rosdep complains its cache is stale |
| 🐧 | `sudo apt update && sudo apt upgrade` | Get the latest ROS package fixes (then re-run `--manifest` and tell the team) |
| 🐧 | `sudo apt-mark hold 'ros-humble-*' 'libignition-*' 'ignition-*'` · `apt-mark showhold` | **Freeze** ROS + Gazebo versions before data collection (reference laptop: done 2026-12-01). To install or update one package later: `sudo apt-mark unhold <package>` first |
| 🪟 | `wsl --shutdown` | Anything weird with WSL itself — full restart (note: this clears `/tmp`) |

