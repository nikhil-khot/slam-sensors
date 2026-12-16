# EECE 5550 — Sensors in SLAM

How much does sensor fusion help 2D SLAM, especially around moving obstacles? A simulated **TurtleBot3 Waffle**
(ROS 2 Humble + Gazebo Fortress) drives a scripted route through a **static** and a **dynamic** indoor world.
We compare lidar, vision, and EKF-fused odometry (wheel + IMU + camera) as input to **slam_toolbox** /
**RTAB-Map**, evaluated against simulation ground truth (ATE, RPE, map accuracy, ghost obstacles, failure rate).

EECE 5550 Mobile Robotics, Fall 2026, Northeastern University — Michael Chu, Nikhil Khot, Alyssa Wu.
Proposal: [`Deliverables/EECE5550 Project Proposal.docx.pdf`](Deliverables/EECE5550%20Project%20Proposal.docx.pdf) ·
How we build it (architecture, same workspace on every machine, pipeline, stages + owners):
[`Project Log/Implementation Proposal.pdf`](Project%20Log/Implementation%20Proposal.pdf)

## Quick start

**New teammate? Follow [`SETUP.md`](SETUP.md)** — the same steps, one page, in order. The short version:

You need **Ubuntu 22.04**: WSL2 on Windows, or a VM on a Mac (see [`Code/setup/README.md`](Code/setup/README.md) steps 1 / 1b).

The repo is **private**: accept mic0430's collaborator invitation, then give Ubuntu a GitHub login **before
cloning** (details: [`Code/setup/README.md`](Code/setup/README.md) step 2):

- **Windows (WSL2)**, with Git for Windows installed — the first clone opens a browser sign-in:
  `git config --global credential.helper "/mnt/c/Program\ Files/Git/mingw64/bin/git-credential-manager.exe"`
- **Mac VM** — make a GitHub token (Settings → Developer settings → Personal access tokens → Tokens (classic),
  tick **repo**); when the clone asks for a password, paste the token:
  `git config --global credential.helper store`

```bash
sudo apt update && sudo apt install -y git
mkdir -p ~/eece5550_ws/src
git clone https://github.com/mic0430/EECE5550_Proj.git ~/eece5550_ws/src/EECE5550
cd ~/eece5550_ws/src/EECE5550/Code/setup
bash setup_ros2_humble_wsl.sh            # installs everything (sudo password once, ~15-30 min)
source ~/.bashrc
bash setup_ros2_humble_wsl.sh --check    # every line "ok"
bash smoke_test.sh                       # Gazebo -> sensors -> slam_toolbox -> RViz2, must PASS
```

Every machine gets the same full setup, Apple Silicon Macs included (Gazebo Fortress has ARM builds; inside a
Mac VM the simulation runs slower).

Run the simulation (Gazebo window + custom Waffle + RViz2), then drive with the keyboard in a second terminal
— either tool works; **`teleop_twist_keyboard` is more responsive**:

```bash
ros2 launch tb3_slam_sim sim.launch.py
ros2 run teleop_twist_keyboard teleop_twist_keyboard   # more responsive: i forward, , back, j/l turn, k STOP
ros2 run turtlebot3_teleop teleop_keyboard             # TurtleBot3's own: w/x speed up/down (small steps), a/d turn, s STOP
```

Both keep the robot moving until you press their stop key.

## Who does what

One sensor per member (proposal Sec. V). Stage numbers are from the Implementation Proposal — every stage and
task is listed in [`Stages.md`](Project%20Log/Stages.md); status is in [`Progress.md`](Project%20Log/Progress.md).

| Member | Sensor | Configs | Main tasks |
|---|---|---|---|
| Michael | Lidar | A, B | Setup kit + robot (0.1 ✅), sensor notes for all sensors (0.3), worlds (1.1 ✅), route follower (1.2), dev clips + official bags (1.3, 1.4), baseline (2.1), lidar odometry (3.3) |
| Nikhil | IMU + EKF | D | Noise injection (3.1), custom EKF (3.2), evaluation v1 with Michael (2.2) |
| Alyssa | Camera | C, E | RTAB-Map pipeline (3.4), full evaluation with Michael (3.5) |

**Your first task (everyone) — set up your machine (Stage 0.2):** follow the Quick start above. Done when
`--check` shows every line "ok", `smoke_test.sh` ends in PASSED, and your version manifest is in
`Code/setup/manifests/` (commit it on a branch `setup/<your-name>` and open a pull request — see *Team workflow*
below and `Code/setup/README.md` step 3). The sensor notes (Stage 0.3) are written by mic0430 for all sensors.

## Repo layout

| Path | What |
|---|---|
| [`Code/setup/`](Code/setup/) | Environment setup kit: installer, smoke test, version manifests |
| [`Code/tb3_slam_description/`](Code/tb3_slam_description/) | Our TurtleBot3 Waffle: 640×480 RGB-D camera, `/ground_truth`, noise-free sensors |
| [`Code/tb3_slam_sim/`](Code/tb3_slam_sim/) | Gazebo Fortress worlds, launch file, ROS bridge config, RViz2 layout |
| `Code/` | All project code — more ROS packages (route follower, EKF, noise injection) and evaluation scripts go here |
| [`Project Log/Progress.md`](Project%20Log/Progress.md) | Status (% done), Level 1/2/3 tasks, key decisions, session log |
| [`Project Log/Command List.md`](Project%20Log/Command%20List.md) | Tested commands: WSL, Gazebo, SLAM, RViz2, rosbag, git, evo |
| [`Project Log/Structure.md`](Project%20Log/Structure.md) | What every folder and file is for |
| [`Project Log/Terms.md`](Project%20Log/Terms.md) | Glossary: ATE, RMSE, RPE, bags, seeds, configs, SLAM terms — and what each means in this project |
| [`Project Log/Questions.md`](Project%20Log/Questions.md) | What we're trying to find out: the proposal's questions, upcoming design questions, things we noticed |
| [`results/`](results/) | Run results in two sets: [`seed0/`](results/seed0/) (clean bags, one development run per condition) and [`seeds1-10/`](results/seeds1-10/) (the 100 official runs; findings in [`summary.md`](results/seeds1-10/summary.md)). Each has a `results.csv` = one row per run (compare runs here), plus one folder per config / world / seed, e.g. `results/seed0/A/static/s0/`: `metrics.json` (ATE, RPE), map, true / SLAM / odometry paths, RViz2 screenshot. Seed 0 (clean bag) now; seeds 1–10 in Stage 4 |
| [`Deliverables/`](Deliverables/) | Proposal (later: report, slides) |

## The official dataset: two rosbags, recorded once

**mic0430 runs the simulation once and records two official rosbags.** They are the benchmark dataset that
every configuration and every noise seed is evaluated on, and they're shared with the whole team.

| Official bag | World | Contents |
|---|---|---|
| **Static** | Indoor layout, nothing moves | Scripted ~3-min route; all sensors at once (lidar, IMU, wheel odometry, 640×480 RGB-D camera) + ground-truth pose |
| **Dynamic** | Same layout + 2–3 obstacles moving on fixed, timed paths | Exactly the same route, sensors and settings |

Both are recorded on one machine, with Gazebo's built-in sensor noise **off**, so nothing in the simulation is random.

**Recorded 2026-12-01** (commit `8c4c598`, 199 s each, all 13 topics at full rate). They're attached to the repo's
GitHub release **`bags-v1`** (checksums in [`Code/pipeline/datasets.yaml`](Code/pipeline/datasets.yaml)); 30-second
dev clips are in release `dev-clips-v1`. Get them in your Ubuntu terminal:

```bash
sudo apt install gh && gh auth login     # once: GitHub.com -> HTTPS -> web browser
cd ~/eece5550_ws/src/EECE5550 && git pull
bash Code/pipeline/fetch_bags.sh         # -> ~/bags/official/{static,dynamic}, SHA-256 verified
```

Bags stay in `~/bags` (Ubuntu), never in the repo folder.

**Why mic0430 records them:** all official data has to come from a *single* machine (see below), and it should be
the fastest one: the simulation renders its sensors on the CPU, so inside a Mac VM it runs too slowly for a
clean recording. mic0430's laptop already runs the full simulation and passed the end-to-end smoke test, so it's
the recording machine. Any fast member *could* do it — what matters is that it's one machine, once.

### Why record once instead of everyone running their own simulation?

1. **Gazebo isn't repeatable across machines — or even across runs.** The stock sensors add random noise with a
   new seed every launch. CPU load, GPU and simulation speed change exactly when commands and sensor messages
   arrive, and slower machines drop camera frames. Two people running "the same" simulation get different data,
   so differences between configs would mix sensor effects with machine effects.
2. **Configs A–F are processing choices, not separate simulations.** Each config reads a different set of topics
   from the same recording, so one recording per world is all we need. Every config is then compared on
   identical input — which is what lets us say the differences come from the sensors alone.
3. **The noise is ours, and it's seeded.** Wheel slip, Gaussian noise and IMU bias are added *after* recording
   from a fixed random seed, so all 10 seeds per condition are reproducible on any machine.
4. **Anyone can check a result.** Replaying bags gives the same input on every team machine (the Mac VM included,
   where live simulation is slow), so any run can be repeated on any laptop. The 100 official runs (conditions
   1–10 × 10 seeds) all run on one machine, mic0430's laptop (see *Why freeze the setup*).

### How a result is produced

```
official bag ──> seeded noise injection ──> EKF (Configs D/E/F) ──> slam_toolbox / RTAB-Map ──> evo
                                                                     (ATE, RPE, map accuracy, ghost obstacles, failure rate)
```

One run = one command, e.g. Condition 1 (Config A, static world): `RVIZ=true bash Code/pipeline/run_condition.sh static A 0`
(~3.5 min; no Gazebo — the bag is played back). Everything the run produces goes to [`results/seed0/`](results/seed0/)`A/static/s0/`
(scores in `metrics.json`, the map, the three paths, and the RViz2 screenshot `rviz.png`). This is what RViz2 shows when the
bag ends:

![Condition 1 replay in RViz2: slam_toolbox's map of the lab with the true and estimated paths](results/seed0/A/static/s0/rviz.png)

- **The map** is built by slam_toolbox from the lidar alone: **light grey** = seen and empty, **black edges** = walls and
  furniture the lidar hit, **dark grey** = never seen (outside the room, inside solid furniture, and small gaps beside the
  route — see [`Questions.md`](Project%20Log/Questions.md) O1). Orange dots = the last lidar scan.
- **Green** = the true path (ground truth), **red** = where SLAM thought the robot was. They overlap almost everywhere:
  the SLAM estimate stays within 3.8 cm of the truth (**ATE 2.05 cm**; wheel odometry alone: 3.78 cm).
- **Dynamic world** (Condition 2, `run_condition.sh dynamic A 0`): [`results/seed0/A/dynamic/s0/rviz.png`](results/seed0/A/dynamic/s0/rviz.png)
  — the moving obstacles leave **ghost obstacles** (black scribbles) in the map; ATE 2.87 cm. All runs side by side:
  [`results/seed0/results.csv`](results/seed0/results.csv).
- Words like ATE and RMSE: [`Terms.md`](Project%20Log/Terms.md).

### Why freeze the setup before the 100 runs?

All 100 official runs run on **one machine**, mic0430's laptop, so a difference between two configs can't come from
*whose laptop ran it* (a slower machine, another CPU, one updated package). Before they start, everything a number
depends on is frozen:

1. **Code:** the git tag `v1.0-runs`. Every run also records its commit in `run_info.yaml`.
2. **Software:** ROS 2 and Gazebo packages held at the versions in `Code/setup/reference_env.txt`.
3. **Data:** the two official bags (release `bags-v1`, checksums in `Code/pipeline/datasets.yaml`) and seeded noise:
   the same seed gives a byte-identical noisy bag on any machine.

The laptop then runs a small test (Condition 1 + Condition 7, seed 1) **3 times** to check it gets the same numbers
every time.

**Anyone can re-run any result on their own machine** from the tag, with one command
(`bash Code/pipeline/run_condition.sh <world> <config> <seed>`). A spot check already matched across machines: the
Mac VM made a byte-identical noisy bag for seed 1 and the same Condition 7 result. The camera configs (C, E) are the
exception: RTAB-Map's result changes slightly from run to run on any machine, so their numbers come with a spread.
We first planned to split the runs across the three laptops after a cross-machine check; with one machine doing all
of them, that check isn't needed.

## Team workflow

`main` must always build and pass the smoke test, so **nobody commits to `main` directly**:

```bash
git checkout main && git pull          # start from the latest main
git checkout -b feat/<task>            # one branch per task, e.g. feat/ekf, feat/noise, setup/<your-name>
# ... work, git add, git commit ...
git push -u origin feat/<task>         # then on GitHub: "Compare & pull request"
```

**mic0430 reviews and merges every pull request** into `main` — GitHub requests the review automatically
(`.github/CODEOWNERS`). Don't merge your own pull request. Before merging, the branch goes through
`Code/setup/clone_test.sh`: a fresh clone inside Ubuntu (exactly what a teammate gets), checked, built and
smoke-tested — so `main` works on every machine, not just the one it was written on. Scripts must be executable
in git (`chmod +x <file>`; see [`Code/README.md`](Code/README.md)).

**`Project Log/` is maintained by mic0430 only.** Read it any time, but don't edit it in your branches — tell
mic0430 what to log (task status, new commands, new files) and it gets updated.

Before the 100 runs we tag the frozen
pipeline `v1.0-runs`; every official result must come from that tag. Never commit rosbags or `build/ install/ log/`
(the `.gitignore` blocks them). Build with `cd ~/eece5550_ws && colcon build --symlink-install`.
More git commands: [`Command List.md`](Project%20Log/Command%20List.md) §11.
