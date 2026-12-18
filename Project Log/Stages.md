# Stages — EECE 5550 "Sensors in SLAM"

The plan at a glance: every stage, its tasks, who owns them and when each counts as done. This is a fixed
reference — **status lives in [`Progress.md`](Progress.md)** (same task numbers), and the details live in the
docs linked in the last column. **IP** = [Implementation Proposal](Implementation%20Proposal.pdf).

Owners: **Michael** = lidar (configs A, B) · **Nikhil** = IMU + EKF (config D) · **Alyssa** = camera (configs C, E).
Configs A–F and condition numbers 1–12: IP §1. Why everything runs on two shared recordings: [README](../README.md).

> **Where we are (2026-12-17):** Stages **0–2 ✅** — all three machines set up; the two official bags are GitHub release
> `bags-v1` (`bash Code/pipeline/fetch_bags.sh`); one command per run (`bash Code/pipeline/run_condition.sh static A 0`).
> **Stage 3:** noise injection (3.1) ✅, custom EKF (3.2) ✅, lidar odometry (3.3) ✅ — **every config A–E runs, and every
> seed-0 condition 1–10 has a result**. Camera pipeline (3.4) ✅: C and E track the whole route since a replay fix
> (2026-12-06). Full evaluation (3.5) ✅: ATE, RPE, map accuracy, ghost cells and a failure flag on every run; seed-0
> summary in [`results/seed0/summary_s0.md`](../results/seed0/summary_s0.md). **Stages 3 and 4 complete (2026-12-15):**
> freeze + repeat check (4.1) ✅ — tag `v1.0-runs`, repeat runs byte-identical; the 100 runs (4.2) ✅ in
> [`results/seeds1-10/`](../results/seeds1-10/) ([`results.csv`](../results/seeds1-10/results.csv): one row per run). Mean SLAM ATE over
> 10 seeds, static / dynamic (cm): A 4.13 / 10.31 · B 33.71 / 17.29 · C 40.79 / 41.55 · D 5.58 / 11.30 · E 44.26 / 43.42.
> **Stage 5:** statistics + plots (5.1) ✅ — findings in [`results/seeds1-10/summary.md`](../results/seeds1-10/summary.md).
> Written analysis (5.2) 🟡: draft in [`Deliverables/Written Analysis.md`](../Deliverables/Written%20Analysis.md), lidar section done, IMU/EKF and camera sections to be written by their owners. The clean development runs stay in [`results/seed0/`](../results/seed0/).
> **Stage 6 (Level 3) ✅:** Config F, the random world, the corridor and the noise sweep: 180 runs scored, findings in [`results/level3/summary.md`](../results/level3/summary.md) (6.5 forfeited). Task-by-task status: [`Progress.md`](Progress.md).

## Overview

| Stage | Name | Level | Goal | Planned week |
|---|---|---|---|---|
| 0 | Environment | 1 | Same working setup on all three machines; the robot model | Nov 11–17 |
| 1 | Data | 1 | The two worlds, the scripted route, the two official recordings | Nov 11–24 |
| 2 | Baseline | 1 | First real result: Config A on the static recording, scored with ATE | Nov 18–24 |
| 3 | Modules | 2 | Noise injection, EKF, lidar odometry, RTAB-Map, full evaluation — every config working on both bags | Nov 18 – Dec 1 |
| 4 | Runs | 2 | Freeze, check the machines agree, run all 100 runs | Dec 2–8 |
| 5 | Analysis | 2 | Statistics, plots, written analysis | Dec 9–15 |
| 6 | Extensions | 3 (extra credit) | Full fusion (Config F), harder worlds, noise sweep — only after Stage 4 | if time allows |

Level 1 = Stages 0–2 (done = the proposal's success criteria) · Level 2 = Stages 3–5 (the core result) · Level 3 = Stage 6.
Weekly milestones: IP §5 · If time runs short: IP §6.

## Conditions (config × world)

| Config | Sensors → SLAM | Owner | Static | Dynamic | First run (seed 0, no added noise) | Official runs |
|---|---|---|---|---|---|---|
| **A** (baseline) | lidar + raw wheel odometry → slam_toolbox | Michael | **1** | **2** | 1: task 2.1 · 2: task 3.5 | 4.2 |
| **B** | lidar only (lidar odometry) → slam_toolbox | Michael | **3** | **4** | task 3.3 | 4.2 |
| **C** | camera only (visual odometry) → RTAB-Map | Alyssa | **5** | **6** | task 3.4 | 4.2 |
| **D** | lidar + EKF (wheel odometry + IMU) → slam_toolbox | Nikhil | **7** | **8** | task 3.2 | 4.2 |
| **E** | camera + EKF (visual odometry + IMU) → RTAB-Map | Alyssa | **9** | **10** | task 3.4 | 4.2 |
| **F** *(Level 3)* | lidar + EKF (wheel, IMU, visual odometry) | Michael | 11 | 12 | task 6.1 | 6.1 |

Every config is first made to work on **both** bags (static and dynamic) with seed 0 in its own task; the official
numbers are 10 noisy seeds per condition in Stage 4.2.

## Tasks

| # | Task | Owner | Done when | Details |
|---|---|---|---|---|
| **0** | **Environment** | | | |
| 0.1 | Setup kit + custom Waffle | Michael | Smoke test PASS on the reference laptop | [`Code/setup/README.md`](../Code/setup/README.md), IP §2.1 |
| 0.2 | Every machine set up | all | `--check` all ok + manifest committed + smoke test PASS on all 3 machines | [`SETUP.md`](../SETUP.md) |
| 0.3 | Sensor review (lidar, IMU, camera) | — | Dropped as a separate task 2026-12-15 → part of the report (5.2) | — |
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
| 3.2 | Custom EKF | Nikhil | Unit tests pass; odometry-level ATE beats raw `/odom` on noisy data; agrees with `robot_localization`; Config D runs Conditions **7 (static) + 8 (dynamic)** end-to-end | IP §4.2, issue [#9](https://github.com/mic0430/EECE5550_Proj/issues/9) |
| 3.3 | Lidar odometry (Config B) | Michael | rf2o (or icp_odometry) runs Conditions **3 (static) + 4 (dynamic)** end-to-end | IP §4.3 |
| 3.4 | RTAB-Map pipeline (Configs C, E) | Alyssa | RTAB-Map tracks the camera through the whole room; Conditions **5 + 6** (C) and **9 + 10** (E), static + dynamic, each produce a 2D map + trajectory | IP §4.3, issue [#10](https://github.com/mic0430/EECE5550_Proj/issues/10) |
| 3.5 | Full evaluation | Michael + Alyssa | RPE, map accuracy, ghost cells, failure flag on any run; Condition **2** (Config A, dynamic) run, and ghost cells checked on it | IP §4.5 |
| **4** | **Runs** | | | |
| 4.1 | Freeze + repeat check | Michael | `v1.0-runs` tag; packages held; Conditions 1 + 7, seed 1, run 3× on the reference laptop give the same numbers (cross-machine comparison cut 2026-12-10: one machine runs all 100) | IP §2.2, [README](../README.md) *Why freeze the setup* |
| 4.2 | Conditions 1–10 (Configs A–E × static + dynamic) × 10 seeds (100 runs) | Michael (all 100, reference laptop) | 100 `metrics.json` in `results.csv`, each with commit + manifest | IP §4 |
| **5** | **Analysis** | | | |
| 5.1 | Statistics + plots | all | mean ± std, paired tests, bar charts, error-over-time, overlays | IP §4.5 |
| 5.2 | Written analysis | each owner | Report section per sensor + what the IMU contributes + strengths and limits of each sensor (was 0.3) | — |
| **6** | **Extensions** (only after Stage 4) | | | |
| 6.1 | Config F, conditions 11–12 | Michael | 20 runs evaluated like Level 2 | IP §1, §4.3 |
| 6.2 | Random-motion world + long corridor | Michael | New bag(s), Config A + D re-run | IP §5 |
| 6.4 | Noise-level sweep (×0.5, ×1, ×2, ×4) | Michael | ATE vs. noise level for A vs. D; crossover point reported | IP §4.1 |
| 6.5 | Walking-people world — **forfeited 2026-12-16** | Michael | Won't be done. Was: a third bag: the dynamic lab with 3 animated walking people (Gazebo actors) instead of the cylinders, same route; lidar sees their legs; Config A + D (+ C) re-run and compared with the cylinder world (ATE, ghost cells) | [`Questions.md`](Questions.md) X5 (added 2026-12-03) |
