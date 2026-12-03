# Stages — EECE 5550 "Sensors in SLAM"

The plan at a glance: every stage, its tasks, who owns them and when each counts as done. This is a fixed
reference — **status lives in [`Progress.md`](Progress.md)** (same task numbers), and the details live in the
docs linked in the last column. **IP** = [Implementation Proposal](Implementation%20Proposal.pdf).

Owners: **Michael** = lidar (configs A, B) · **Nikhil** = IMU + EKF (config D) · **Alyssa** = camera (configs C, E).
Configs A–F and condition numbers 1–12: IP §1. Why everything runs on two shared recordings: [README](../README.md).

> **Where we are (2026-12-03):** Stages **0–2 ✅** — all three machines set up; the two official bags are GitHub release
> `bags-v1` (`bash Code/pipeline/fetch_bags.sh`); one command per run (`bash Code/pipeline/run_condition.sh static A 0`),
> Condition 1: SLAM ATE 2.05 cm vs. 3.78 cm for wheel odometry alone. **Now: Stage 3**, everyone working in parallel from
> the official bags — issue [#9](https://github.com/mic0430/EECE5550_Proj/issues/9) Nikhil: noise (3.1) + EKF (3.2) + Config D · issue [#10](https://github.com/mic0430/EECE5550_Proj/issues/10) Alyssa: RTAB-Map (3.4),
> Configs C + E · Michael: lidar odometry (3.3, Config B) + full evaluation (3.5). Task-by-task status:
> [`Progress.md`](Progress.md).

## Overview

| Stage | Name | Level | Goal | Planned week |
|---|---|---|---|---|
| 0 | Environment | 1 | Same working setup on all three machines; the robot model | Nov 11–17 |
| 1 | Data | 1 | The two worlds, the scripted route, the two official recordings | Nov 11–24 |
| 2 | Baseline | 1 | First real result: Config A on the static recording, scored with ATE | Nov 18–24 |
| 3 | Modules | 2 | Noise injection, EKF, lidar odometry, RTAB-Map, full evaluation | Nov 18 – Dec 1 |
| 4 | Runs | 2 | Freeze, check the machines agree, run all 100 runs | Dec 2–8 |
| 5 | Analysis | 2 | Statistics, plots, written analysis | Dec 9–15 |
| 6 | Extensions | 3 (extra credit) | More sensors, harder worlds, noise sweep — only after Stage 4 | if time allows |

Level 1 = Stages 0–2 (done = the proposal's success criteria) · Level 2 = Stages 3–5 (the core result) · Level 3 = Stage 6.
Weekly milestones: IP §5 · If time runs short: IP §6.

## Tasks

| # | Task | Owner | Done when | Details |
|---|---|---|---|---|
| **0** | **Environment** | | | |
| 0.1 | Setup kit + custom Waffle | Michael | Smoke test PASS on the reference laptop | [`Code/setup/README.md`](../Code/setup/README.md), IP §2.1 |
| 0.2 | Every machine set up | all | `--check` all ok + manifest committed + smoke test PASS on all 3 machines | [`SETUP.md`](../SETUP.md) |
| 0.3 | Sensor review (lidar, IMU, camera, ultrasonic) | Michael | ½-page notes per sensor in `Deliverables/` | — |
| **1** | **Data** | | | |
| 1.1 | Static + dynamic worlds | Michael | Same layout; RTAB-Map tracks the camera through the whole room; obstacles visible in `/scan` | IP §3 |
| 1.2 | Route follower | Michael | 3 runs in a row, no teleop, path difference < 2 cm | IP §3 |
| 1.3 | Dev clips shared | Michael | 30 s clip of each world in the shared folder | IP §3 |
| 1.4 | Two official bags | Michael | Both recorded, checksums in `datasets.yaml`, commit + manifest noted | IP §3, [Command List](Command%20List.md) §8 |
| **2** | **Baseline** | | | |
| 2.1 | Condition 1 (Config A, static) | Michael | slam_toolbox map of the static world; RViz2 shows estimated vs. true path | IP §4, §4.4 |
| 2.2 | Evaluation v1 | Michael + Nikhil | `metrics.json` with ATE for Condition 1 | IP §4.5, [Command List](Command%20List.md) §10 |
| **3** | **Modules** | | | |
| 3.1 | Noise injection | Nikhil | Same seed → identical checksum twice; noise stats match the model | IP §4.1, issue [#9](https://github.com/mic0430/EECE5550_Proj/issues/9) |
| 3.2 | Custom EKF | Nikhil | Unit tests pass; odometry-level ATE beats raw `/odom` on noisy data; agrees with `robot_localization`; Config D (Condition 7) runs end-to-end | IP §4.2, issue [#9](https://github.com/mic0430/EECE5550_Proj/issues/9) |
| 3.3 | Lidar odometry (Config B) | Michael | rf2o (or icp_odometry) runs Condition 3 end-to-end | IP §4.3 |
| 3.4 | RTAB-Map pipeline (Configs C, E) | Alyssa | RTAB-Map tracks the camera through the whole room; Condition 5 produces a 2D map + trajectory | IP §4.3, issue [#10](https://github.com/mic0430/EECE5550_Proj/issues/10) |
| 3.5 | Full evaluation | Michael + Alyssa | RPE, map accuracy, ghost cells, failure flag on any run | IP §4.5 |
| **4** | **Runs** | | | |
| 4.1 | Freeze + cross-machine check | all | `v1.0-runs` tag; packages held; check passes (or fallback chosen) | IP §2.2, [README](../README.md) *Why benchmark the machines* |
| 4.2 | Conditions 1–10 × 10 seeds (100 runs) | all, split by seed | 100 `metrics.json` in `results.csv`, each with commit + manifest | IP §4 |
| **5** | **Analysis** | | | |
| 5.1 | Statistics + plots | all | mean ± std, paired tests, bar charts, error-over-time, overlays | IP §4.5 |
| 5.2 | Written analysis | each owner | Report section per sensor + what the IMU contributes | — |
| **6** | **Extensions** (only after Stage 4) | | | |
| 6.1 | Config F, conditions 11–12 | Alyssa + Nikhil | 20 runs evaluated like Level 2 | IP §1, §4.3 |
| 6.2 | Random-motion world + long corridor | Michael | New bag(s), Config A + D re-run | IP §5 |
| 6.3 | Ultrasonic sensor | Alyssa | Sensor on the model; detection evaluated separately from localization | IP §5 |
| 6.4 | Noise-level sweep (×0.5, ×1, ×2, ×4) | Nikhil | ATE vs. noise level for A vs. D; crossover point reported | IP §4.1 |
