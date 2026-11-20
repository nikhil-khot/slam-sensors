# EECE 5550 – Sensors in SLAM: team dev environment

Everyone runs the **same stack** (proposal, Level 1):

| Component | Version |
|---|---|
| OS | Ubuntu **22.04** (WSL2 on Windows, a VM on a Mac) |
| ROS 2 | **Humble** Desktop (includes RViz2, rosbag2, rqt) |
| Simulator | **Gazebo Fortress** (`ign gazebo` 6) + `ros_gz` — the modern Gazebo officially paired with Humble |
| Robot | Our custom TurtleBot3 **Waffle** (`Code/tb3_slam_description`): lidar, IMU, wheel odometry, 640×480 RGB-D camera, ground truth |
| SLAM | `slam_toolbox` (configs A, B, D), RTAB-Map (configs C, E) |
| Fusion reference | `robot_localization` (to sanity-check our custom EKF) |
| Evaluation | `evo` + pandas/scipy/matplotlib in `~/.venvs/slam-eval` |

Everything is installed by **one script**, so the setups stay identical. It needs Ubuntu 22.04:

| Your computer | How you get Ubuntu 22.04 | What you get |
|---|---|---|
| Windows | WSL2 (step 1) | Full setup |
| Intel Mac | Ubuntu 22.04 VM (step 1b) | Full setup (simulation slower in a VM) |
| Apple Silicon Mac (M1–M4) | Ubuntu 22.04 **ARM64** VM (step 1b) | Full setup (simulation slower in a VM) |
| Ubuntu 22.04 PC | — | Full setup |

---

## 1. Install WSL2 + Ubuntu 22.04 (Windows, one time)

Open **PowerShell as Administrator**:

```powershell
wsl --install -d Ubuntu-22.04
```

Reboot if asked, then open **Ubuntu 22.04** from the Start menu and create your Linux username/password.

> ⚠️ It must be **22.04**. A plain `wsl --install` gives Ubuntu 24.04, which needs ROS 2 *Jazzy*, not Humble.

Check it is WSL **2**:

```powershell
wsl --update
wsl -l -v          # Ubuntu-22.04 ... VERSION 2
```

**Optional – more RAM for Gazebo.** WSL gets half your RAM by default. On a 16 GB laptop, create
`C:\Users\<you>\.wslconfig` with:

```ini
[wsl2]
memory=10GB
swap=8GB
```

then run `wsl --shutdown` and reopen Ubuntu.

## 1b. Mac users (instead of step 1)

macOS can't run the script directly. You need **Ubuntu 22.04 in a virtual machine**; then do steps 2–3 in
the VM's terminal. Check your chip: Apple menu → **About This Mac**.

- **Intel Mac** ("Processor: Intel"): Ubuntu 22.04 Desktop (amd64) in UTM, VirtualBox, VMware Fusion or Parallels.
- **Apple Silicon** ("Chip: Apple M…"): Ubuntu 22.04 **ARM64** in UTM (free, https://mac.getutm.app) or
  Parallels. If there's no 22.04 desktop ISO for ARM, install the 22.04 *server* ISO for ARM
  (https://cdimage.ubuntu.com/releases/22.04/release/) and then run `sudo apt install ubuntu-desktop`.
- Give the VM at least **8 GB RAM, 4 CPU cores, 60 GB disk**.

Both get the **full setup**, including Gazebo Fortress (it has ARM builds). Inside a VM the simulation runs
slower than real time, which is fine for development. The official rosbags are recorded once on the reference
machine anyway, and all experiments run on those bags (see the repo README).

> Not yet tested on a real Mac. The first Mac teammate to try it: report anything odd so it can be
> shared with the team.

## 2. Log in to GitHub, get the repo, run the setup script (inside Ubuntu)

The repo is **private**. First accept the collaborator invitation from mic0430 (GitHub email, or
https://github.com/notifications). Then set up a GitHub login **inside Ubuntu**, once — GitHub does not
accept your account password from the command line:

```bash
sudo apt update && sudo apt install -y git            # fresh Ubuntu may not have git yet
git config --global user.name "<github-username>"
git config --global user.email "<your-github-noreply-email>"   # GitHub → Settings → Emails shows it
```

Then the line for your computer:

- **Windows (WSL2):** install **Git for Windows** (https://git-scm.com/download/win) if you don't have it, then
  reuse its GitHub login:
  ```bash
  git config --global credential.helper "/mnt/c/Program\ Files/Git/mingw64/bin/git-credential-manager.exe"
  ```
  The first `git clone` opens a browser window to sign in to GitHub; after that it's remembered.
- **Mac VM:** make a token — GitHub → Settings → Developer settings → Personal access tokens →
  **Tokens (classic)** → Generate new token, tick **repo**, copy it (tip: do this in the VM's own browser so
  you can paste it there). Then:
  ```bash
  git config --global credential.helper store   # remembers it (saved in ~/.git-credentials)
  ```
  The first `git clone` asks for a username (your GitHub username) and a password: **paste the token**.

Clone the team repo straight into the ROS workspace, then run the installer from it:

```bash
mkdir -p ~/eece5550_ws/src
git clone https://github.com/mic0430/EECE5550_Proj.git ~/eece5550_ws/src/EECE5550
cd ~/eece5550_ws/src/EECE5550/Code/setup
bash setup_ros2_humble_wsl.sh          # asks for your sudo password once; ~15-30 min
```

Run it as your normal user (not `sudo bash ...`). It is safe to re-run.

**Prefer the files in a Windows folder (e.g. to open them in VS Code without WSL)?** Clone to a local
Windows folder **outside OneDrive** instead and link it into the workspace — builds still happen in Ubuntu:

```bash
git clone https://github.com/mic0430/EECE5550_Proj.git /mnt/c/Users/<you>/EECE5550
mkdir -p ~/eece5550_ws/src && ln -s /mnt/c/Users/<you>/EECE5550 ~/eece5550_ws/src/EECE5550
cd ~/eece5550_ws/src/EECE5550 && git config core.filemode false
```

**Pushing** uses the same login (your first push is your manifest, step 3). If you work from the Windows
folder in a Windows terminal instead, Git for Windows uses its own GitHub login.

What the script does:

- Adds the ROS 2 apt repo (official method) if missing, then installs ROS 2 Humble Desktop, Gazebo Fortress +
  `ros_gz`, TurtleBot3 description/teleop, slam_toolbox, RTAB-Map, robot_localization, rosbag2 MCAP.
- Builds the colcon workspace `~/eece5550_ws`, including the repo's ROS packages.
- Creates the Python analysis venv `~/.venvs/slam-eval` with evo.
- Adds a marked block to `~/.bashrc` that sources ROS + the workspace, sets `TURTLEBOT3_MODEL=waffle`, and makes
  WSLg render on your NVIDIA GPU if you have one. A backup goes to `~/.bashrc.bak.eece5550`.

## 3. Verify that you match everyone else

```bash
source ~/.bashrc
bash setup_ros2_humble_wsl.sh --check      # every line should say "ok"
bash smoke_test.sh                         # opens Gazebo + RViz2 for ~1 min, must end in PASSED
bash setup_ros2_humble_wsl.sh --manifest   # writes ~/eece5550_env_<you>.txt
```

Copy your `eece5550_env_<you>.txt` into `Code/setup/manifests/` in the repo (commit it on a branch such as
`setup/<your-name>` and open a pull request — see the main README's *Team workflow*) and compare it with
`reference_env.txt` there (in `Code/setup`: `diff manifests/reference_env.txt manifests/eece5550_env_<you>.txt`):

- **apt lines:** the version before `-1jammy` / `-1~jammy` must match, for example `ros-gz 0.244.26`,
  `libignition-gazebo6 6.18.0`, `slam-toolbox 2.6.10`. The date stamp after it can differ.
- **python venv lines:** must match exactly. The script pins them.
- **renderer:** should name your real GPU (`D3D12 (NVIDIA ...)` or `D3D12 (Intel ...)`); that's what the
  Gazebo window and RViz2 use. Gazebo's *sensors* are deliberately rendered on the CPU (see below).

Reference smoke test, RTX 4050 laptop, 2026-11-11:

```
simulation up after 4 s
PASS  /scan 2.9 Hz   /imu 121 Hz   /odom 15 Hz   /ground_truth 27 Hz   /camera 5.7 Hz   /depth 7.0 Hz
      (wall-clock rates; the simulation runs at ~0.8x real time, sim-time data is unaffected)
PASS  lidar sees the room (most beams beyond 0.5 m)
PASS  robot moved 0.44 m (ground truth)
PASS  slam_toolbox mapped the room (120x100 cells)
PASS  ign gazebo / rviz2 / slam_toolbox / bridge running
real-time factor 0.81   memory 1.4 GiB / 7.6 GiB   SMOKE TEST PASSED
```

**Why sensors render on the CPU:** under WSL2 the GPU driver only offers OpenGL 4.1. With it, Gazebo
Fortress's lidar returns the minimum range on every beam and its newer `ogre2` renderer crashes. So
`sim.launch.py` runs the Gazebo *server* (physics + sensors) with CPU rendering (`cpu_render:=true`,
`render_engine:=ogre` by default) and the Gazebo *window* on the GPU. Everything runs on simulation time,
so running slower than real time doesn't change the data.

## Daily use

Each command goes in its own terminal:

```bash
ros2 launch tb3_slam_sim sim.launch.py                               # Gazebo window + robot + RViz2
ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true  # lidar SLAM
ros2 run teleop_twist_keyboard teleop_twist_keyboard                 # drive (more responsive): i/,/j/l, k = stop
ros2 run turtlebot3_teleop teleop_keyboard                           # or TurtleBot3's own: w/x/a/d, s = stop
```

Headless (no windows), e.g. for recordings: `ros2 launch tb3_slam_sim sim.launch.py gui:=false rviz:=false`.

Record a run:

```bash
mkdir -p ~/bags
ros2 bag record -s mcap -o ~/bags/test_run /scan /imu /odom /joint_states /ground_truth \
  /camera/image_raw /camera/camera_info /camera/depth/image_raw /camera/depth/camera_info \
  /tf_static /robot_description /clock /cmd_vel
```

Evaluate a run (the analysis venv is on your PATH): `evo_ape bag2 ~/bags/test_run /ground_truth /odom -va`

## Where things live — important

- **Build and run in Ubuntu (`~/eece5550_ws`).** The repo lives either inside Ubuntu or in a local Windows
  folder linked into the workspace (step 2). **Never in OneDrive**: its sync fights git and colcon.
- **Code lives in the git repo** https://github.com/mic0430/EECE5550_Proj. The repo's `.gitattributes` keeps
  every file on Unix line endings. Work on a branch and open a pull request — never commit to `main` directly
  (see the main README's *Team workflow*).
- **Rosbags get large** (camera images especially). Keep them in `~/bags`, never in git.

## Troubleshooting

| Symptom | Fix |
|---|---|
| `$'\r': command not found` | `sed -i 's/\r$//' <script>.sh` |
| `ros2: command not found` | open a new terminal, or `source ~/.bashrc` |
| `Package 'tb3_slam_sim' not found` | the repo isn't in `~/eece5550_ws/src/` or isn't built: `cd ~/eece5550_ws && colcon build --symlink-install` |
| Lidar shows only tiny ranges / map is a thin strip | sensors are rendering on the GPU; keep `cpu_render:=true` (the default) |
| Gazebo crashes with an `OGRE EXCEPTION` | don't use `render_engine:=ogre2` under WSL2; the default `ogre` works |
| Gazebo/RViz2 window is black | In `~/.bashrc`, uncomment `export LIBGL_ALWAYS_SOFTWARE=1` (CPU rendering for everything, slower) |
| Old robot still there / Gazebo won't start | `pkill -f "ign gazebo"` |
| Everything slow, `free -h` shows < 8 GB | Add the `.wslconfig` above |
| On a Mac | See step 1b. Full setup; simulation runs slower in the VM |

## Official references

- ROS 2 Humble install (Ubuntu debs): https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html
- Gazebo Fortress docs: https://gazebosim.org/docs/fortress
- ros_gz (ROS 2 ↔ Gazebo bridge), Humble branch: https://github.com/gazebosim/ros_gz/tree/humble
- TurtleBot3 e-Manual (robot specs): https://emanual.robotis.com/docs/en/platform/turtlebot3/features/
- WSL install: https://learn.microsoft.com/en-us/windows/wsl/install
- slam_toolbox: https://github.com/SteveMacenski/slam_toolbox
- evo: https://github.com/MichaelGrupp/evo
