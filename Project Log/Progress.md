# Progress — EECE 5550 "Sensors in SLAM"

Tasks, stage numbers and owners follow the
[Implementation Proposal](Implementation%20Proposal.pdf) (Section 5). What each stage involves: [`Stages.md`](Stages.md).

## Overall status

| Date | Overall (core) | Level 1 | Level 2 | Level 3 (extra credit) | Note |
|---|---|---|---|---|---|
| 2026-11-11 | **7%** | 17% | 0% | 0% | Setup kit (Gazebo Fortress) + repo ready; custom Waffle done and verified (smoke test: lidar, camera, IMU, odometry, ground truth, SLAM map) |
| 2026-11-18 | **9%** | 22% | 0% | 0% | Reference laptop re-verified; private team repo; worlds started (draft floor plan for review) |
| 2026-12-01 | **33%** | 83% | 0% | 0% | Stage 1 done (worlds, route follower, dev clips, official bags in GitHub release `bags-v1`); Stage 2 done: Condition 1 (Config A, static, no added noise) SLAM ATE 2.05 cm vs. 3.78 cm for wheel odometry alone |
| 2026-12-03 | **39%** | 89% | 6% | 0% | All three machines set up (0.2); Stage 3 started in parallel (issues #9, #10); Condition 2 (Config A, dynamic): SLAM ATE 2.87 cm vs. 2.05 cm static, ghost obstacles in the map; results now in the repo (`results/`, one row per run in `results/seed0/results.csv`) |
| 2026-12-05 | **56%** | 89% | 33% | 0% | Noise injection (3.1) and the custom EKF (3.2) done (Nikhil): the same seed gives a byte-identical noisy bag on the Mac and the reference laptop; on noisy static seeds 1–5 the EKF cuts the odometry error (ATE) from 82 to 15 cm; Config D runs Conditions 7 + 8. RTAB-Map Configs C + E merged (3.4, Alyssa; settings fix on merge), their full runs still to come |
| 2026-12-06 | **62%** | 89% | 44% | 0% | Lidar odometry (3.3) done: Config B (rf2o, lidar only) runs Conditions 3 + 4 — SLAM ATE 14.4 cm static, 12.8 cm dynamic vs. 2.05 / 2.87 cm for Config A (lidar + wheels). Every seed-0 condition 1–10 now run (`results/`); the camera configs C + E lose track in the turns (3.4 open) |
| 2026-12-06 | **66%** | 89% | 50% | 0% | Camera pipeline (3.4) done: the camera configs lost track in the turns because of a replay bug (RTAB-Map received only ~1 camera frame in 7) — fixed, and C and E now track the whole route. Seed 0, SLAM ATE static / dynamic: C (camera only) 32.2 / 46.6 cm, E (camera + EKF) 71.6 / 48.5 cm; C and E vary from run to run (e.g. E static 19–72 cm in three runs), A, B, D don't |
| 2026-12-10 | **69%** | 89% | 56% | 0% | Full evaluation (3.5) done: every run is now also scored on **map accuracy** (SLAM's map vs. the true map from `lab_layout.py`), **ghost obstacles** and a **failure flag** (lost track: < 95 % of the route covered or > 2 m off). Seed 0: A and D maps 2.4–3.3 cm off, B ~7 cm, C and E 14–34 cm; the lidar configs leave ~0.57 m² of ghost obstacles in the dynamic world; no official run fails, while the four broken camera runs from before the fix all do. Seed-0 summary: [`results/seed0/summary_s0.md`](../results/seed0/summary_s0.md). **Stage 3 complete → Stage 4 next** |
| 2026-12-11 | **79%** | 89% | 72% | 0% | Freeze + repeat check (4.1) done: tag `v1.0-runs` (environment identical to the pinned manifest, packages held); Conditions 1 + 7 on seed 1 run 3× each give byte-identical paths, maps and scores. Seeds 1–10 run with one command (`run_seeds.sh`, rehearsed on seed 1); results split into `results/seed0/` and `results/seeds1-10/`. First noisy result (seed 1): D beats A (2.36 vs. 4.28 cm static). **The 100 official runs (4.2) started:** seeds 1–3 (30 runs) all scored, from the frozen tag. **Next: seeds 4–10** |
| 2026-12-15 | **93%** | 100% | 89% | 0% | **All 100 official runs done (4.2 ✅):** Conditions 1–10 × seeds 1–10, all scored from the frozen tag `v1.0-runs`; 1 run has the failure flag (Condition 5, seed 8). Mean SLAM ATE (static / dynamic, cm): A 4.13 / 10.31, B 33.71 / 17.29, C 40.79 / 41.55, D 5.58 / 11.30, E 44.26 / 43.42. **Level 1 complete:** the sensor review (0.3) is no longer a separate task, it moves into the final report (5.2). **Statistics + plots (5.1) done:** [`results/seeds1-10/summary.md`](../results/seeds1-10/summary.md). Wheels help lidar SLAM a lot (significant); the EKF improves odometry and heading (significant) but not the SLAM position; the IMU makes no measurable difference for the camera. **Next: the written analysis (5.2)** |
| 2026-12-16 | **97%** | 100% | 94% | 0% | **Written analysis (5.2) started:** the team writes it in the final report, from the numbers in [`summary.md`](../results/seeds1-10/summary.md) and [`tables.md`](../results/seeds1-10/analysis/tables.md). New finding: distant posters flicker in the simulated camera images (Questions O9), reported as a limit of the camera results |
| 2026-12-16 | **97%** | 100% | 94% | 50% | **Level 3 started:** 6.1 (Config F), 6.2 (random obstacles, long corridor) and 6.4 (noise sweep) are built and tested on development seeds; both official Level 3 recordings are done, the runs come next. 6.5 (walking people) forfeited |
| 2026-12-17 | **97%** | 100% | 94% | 100% | **Level 3 done:** all 180 runs scored, findings in [`results/level3/summary.md`](../results/level3/summary.md). Config F (camera as a third EKF input) cuts the odometry error from 18 to ~10 cm, but not the SLAM error; no noise level from ×0.5 to ×4 at which the EKF improves the SLAM position; random obstacles are no harder than circling ones; in the 20 m corridor lidar SLAM is ~91 cm off, worse than the EKF's odometry alone (50 cm) |

**How the % is calculated**
- Each task scores ⬜ Not started = 0, 🟡 In progress = 50, ✅ Done = 100.
- Level % = average of its task scores.
- **Overall (core) = 40% × Level 1 + 60% × Level 2.** Level 3 is extra credit, so it's tracked separately and not in the overall %.

Owners: **Michael** = lidar (configs A, B) · **Nikhil** = IMU + EKF (config D) · **Alyssa** = camera (configs C, E).

## Conditions (seed 0 runs — not in %)

Each condition first runs on the clean bag (seed 0) in its task; the official 10-seed runs are task 4.2. Results stay
in the repo under `results/seed0/<config>/<world>/s0/` (seed 0; the official seeds 1–10 go to `results/seeds1-10/`, 2026-12-11); one row per run in `results/seed0/results.csv`. Which config is which: [`Stages.md`](Stages.md#conditions-config--world).

| Condition | Config | World | Task | Seed 0 run | Note |
|---|---|---|---|---|---|
| 1 | A | static | 2.1 | ✅ | SLAM ATE 2.05 cm vs. 3.78 cm for wheel odometry alone (2026-12-01, same on 2026-12-02 and 12-03) |
| 2 | A | dynamic | 3.5 | ✅ | SLAM ATE **2.87 cm** (max 9.14 cm), RPE 1.40 cm/m vs. 2.05 / 3.78 / 1.18 static; odometry 3.78 cm (unchanged). Ghost obstacles visible where the 3 cylinders moved (2026-12-03, [`Questions.md`](Questions.md) O3) |
| 3 | B | static | 3.3 | ✅ | SLAM ATE **14.4 cm** (max 20.3), RPE 2.98 cm/m, 986 poses; rf2o's lidar odometry alone 47.8 cm. vs. Config A (lidar + wheels) 2.05 cm ([`Questions.md`](Questions.md) C2). Same numbers on every run (2026-12-06) |
| 4 | B | dynamic | 3.3 | ✅ | SLAM ATE **12.8 cm** (max 47.8), RPE 11.5 cm/m, 993 poses; rf2o alone 94.6 cm. Ghost obstacles at the 3 cylinders. vs. Config A 2.87 cm (2026-12-06) |
| 5 | C | static | 3.4 | ✅ | Run 2026-12-06 (`54004e1`, with RViz2) after the camera fix (3.4): **whole route** (992 poses), SLAM ATE **32.2 cm** (max 1.24 m), RPE 13.6 cm/m; camera odometry alone 41.8 cm. The last leg (left side) tilts away → left wall doubled in the map. Earlier runs of the same condition: 41.4 / 41.9 cm (RTAB-Map varies run to run, Questions O7). First run (2026-12-05, replay bug): lost track in the 3rd turn |
| 6 | C | dynamic | 3.4 | ✅ | Run 2026-12-06 (`54004e1`, with RViz2): **whole route** (993 poses), SLAM ATE **46.6 cm** (max 1.29 m), RPE 14.6 cm/m; camera odometry alone 47.5 cm. Same tilt on the last leg. First run (replay bug): lost track in the 1st turn |
| 7 | D | static | 3.2 | ✅ | SLAM ATE **2.92 cm** (max 5.05), RPE 0.79 cm/m, 995 poses; EKF odometry alone 1.75 cm (raw wheels 3.78). Same on Nikhil's Mac. Worse than Config A's 2.05 cm on this clean bag (O4). Run 2026-12-05 |
| 8 | D | dynamic | 3.2 | ✅ | SLAM ATE **4.94 cm** (max 9.58), RPE 3.47 cm/m, 994 poses; EKF odometry alone 1.66 cm. Worse than Config A's 2.87 cm (O4). Test runs before the replay fix gave 4.80 (reference laptop) and 4.78 cm (Mac) — O5. Run 2026-12-05 |
| 9 | E | static | 3.4 | ✅ | Run 2026-12-06 (`54004e1`, with RViz2): **whole route** (992 poses), SLAM ATE **71.6 cm** (max 1.45 m), RPE 12.6 cm/m; EKF odometry alone 71.5 cm. Off from the 2nd turn on, the map ends up slightly rotated. Same condition in two earlier runs: 45.4 / 18.9 cm (O7). First run (replay bug): 81.3 cm |
| 10 | E | dynamic | 3.4 | ✅ | Run 2026-12-06 (`54004e1`, with RViz2): **whole route** (992 poses), SLAM ATE **48.5 cm** (max 0.86 m), RPE 22.5 cm/m; EKF odometry alone 64.1 cm. Earlier run: 48.8 cm. First run (replay bug): 4.67 m |

---

## Level 1 — Framework, baseline, evaluation  (100%)

| # | Task | Owner | Status | Done when | Notes |
|---|---|---|---|---|---|
| **0** | **Environment** | | | | |
| 0.1 | Setup kit + custom Waffle | Michael | ✅ | Smoke test PASS on the reference laptop | Setup kit in `Code/setup/`. Robot: `Code/tb3_slam_description` + `Code/tb3_slam_sim` (Gazebo Fortress). 360° lidar 5 Hz, IMU 200 Hz, wheel odometry `/odom` 30 Hz, 640×480 RGB-D camera 15 Hz (registered depth), `/ground_truth` 50 Hz. No built-in sensor noise. Gazebo publishes no `odom → base_footprint` TF (`odom_to_tf.py` provides it for live viewing only). Sensors render on the CPU (`cpu_render:=true`) — needed under WSL2 for a correct lidar. Verified: walls at the right distances, robot drives, slam_toolbox maps the 6×5 m test room (120×100 cells) |
| 0.2 | Every machine set up | all | ✅ | `--check` all ok + manifest committed + smoke test PASS on all 3 machines | Reference laptop ✅ (re-verified 2026-11-18: manifest identical to `reference_env.txt`, smoke test PASSED). Windows/WSL2 teammate ⬜. Mac teammate ⬜ (Ubuntu 22.04 ARM64 VM — first real Mac test, report anything that fails). Steps: README *Who does what* **2026-12-03: all three machines work** (both teammates downloaded the official bags and replay Config A); **2026-12-05:** the Mac teammate's manifest added (PR #14: Apple M1 Pro, Ubuntu 22.04 ARM64 VM; same package versions as the reference laptop) |
| 0.3 | Sensor review (lidar, IMU, camera) | — | ➡ 5.2 | — | **Dropped as a separate task 2026-12-15** (not counted in the %): the strengths and limits of each sensor go into the final report instead (5.2) |
| **1** | **Data** | | | | |
| 1.1 | Static + dynamic worlds | Michael | ✅ | Same layout; RTAB-Map tracks the camera through the whole room; obstacles visible in `/scan` | Both worlds come from one script, `Code/tb3_slam_sim/tools/lab_layout.py` (floor plan: `docs/lab_floor_plan.png`). `worlds/lab_static.sdf` (merged, PR #4): 10 × 8 m lab, walls + furniture + 17 textured posters (camera features); lidar and camera checked. `worlds/lab_dynamic.sdf` (2026-12-01): same + 3 obstacles circling near the route at 0.25 m/s, ≥ 0.32 m from the robot's edge, never blocking; positions are a fixed function of sim time (checked to 0.1 mm / 0.04°); visible in `/scan` (20 beams change in 2 s; 0 in the static world). Done 2026-12-01. The RTAB-Map check (camera tracked through the whole room) moves to the dev clips (1.3), once the route follower drives the route |
| 1.2 | Route follower | Michael | ✅ | 3 runs in a row, no teleop, path difference < 2 cm between runs | `scripts/route_follower.py` drives `config/lab_route.yaml` (generated by `tools/lab_layout.py`) on the **ground-truth pose**: turn on the spot, drive straight at 0.13 m/s steering back onto the line, stop at the start (loop closure). 2026-12-01: 3 runs in lab_static 192.2–192.3 s (sim), stop 1.9 mm from the start, paths within **0.16 cm** of run 1; a lab_dynamic run within 0.13 cm (same path in both worlds). Check: `tools/route_repeatability.py` |
| 1.3 | Dev clips shared | Michael | ✅ | 30 s clip of each world in the shared folder | `launch/record.launch.py ... clip:=30` (headless sim + route follower + rosbag2, MCAP + zstd, sim-time stamps). 2026-12-01: `dev_lab_static_30s` (88 MB) and `dev_lab_dynamic_30s` (111 MB), 37 s each, all 13 topics at full rate, recording before the robot moves; shared as GitHub release **`dev-clips-v1`**. The RTAB-Map whole-room check (from 1.1) runs on the official static bag — now step 1 of 3.4 (issue [#10](https://github.com/mic0430/EECE5550_Proj/issues/10)) |
| 1.4 | Two official bags | Michael | ✅ | Both recorded, checksums in `datasets.yaml`, commit + manifest noted | `Code/pipeline/record_official.sh`, 2026-12-01 at commit `8c4c598`, reference laptop, packages held. `static` (802 MB) and `dynamic` (836 MB): 199.2 s each, the whole route (192.3 s, back 1.9 mm from the start), all 13 topics at full rate (lidar 5, IMU 200, odom 30, ground truth 50, RGB + depth 15 Hz). SHA-256 in `Code/pipeline/datasets.yaml`; environment manifest + checksums in GitHub release **`bags-v1`** (every file verified against GitHub's checksum). Get them: `Code/pipeline/fetch_bags.sh` |
| **2** | **Baseline** | | | | |
| 2.1 | Condition 1 (A, static) | Michael | ✅ | slam_toolbox map of the static world; RViz2 shows estimated vs. true path | 2026-12-01, commit `853228a`: `bash Code/pipeline/run_condition.sh static A 0` replays the official static bag at 0.5× through slam_toolbox (sync, `Code/pipeline/config/slam_toolbox_sync.yaml`) with the raw wheel odometry as its odometry. Map saved; `RVIZ=true` shows the true (green) and estimated (red) paths on top of each other. Seed 0 = no added noise yet (noise comes with 3.1). Same result at 2× and 0.5× playback (sync mode) |
| 2.2 | Evaluation v1 | Michael + Nikhil | ✅ | `metrics.json` with ATE for Condition 1 | `results/seed0/A/static/s0/metrics.json` (`Code/evaluation/metrics.py`, evo 1.38.0): **SLAM ATE 2.05 cm RMSE** (mean 1.88, max 3.78 cm, 995 poses, 22.46 m), RPE 1.18 cm/m; **wheel odometry alone ATE 3.78 cm** (drifts to 7.5 cm at the end). `Code/evaluation/plot_run.py` → `plot.png` (map + paths + error over time) |

**Level 1 success criteria (proposal):** robot follows the scripted route with no teleop, slam_toolbox builds a map of the static world, RViz2 shows the estimated and true trajectories, and the pipeline computes baseline ATE.

## Level 2 — Core result: sensor fusion vs. baseline in static and dynamic worlds  (94%)

| # | Task | Owner | Status | Done when | Notes |
|---|---|---|---|---|---|
| **3** | **Modules** | | | | |
| 3.1 | Noise injection | Nikhil | ✅ | Same seed → identical checksum twice; noise stats match the model | `Code/noise_injection/` (PR #15, merged 2026-12-05; how to run it and every value with its source: its README). Official bag + seed → `~/bags/noisy/<world>_s<seed>/` (1.5 GB; `--no-camera` ~20 MB for the lidar configs A, B, D) with `noise.yaml`. Noise: per-wheel scale error (σ 2 %, redrawn every second) + wheel slips (~1 per 20 s), gyro bias + slow drift + white noise, accelerometer noise, lidar σ 1 cm, depth σ 1 % of the distance; the IMU's orientation is removed (Key decisions). One random generator per sensor → **the same seed gives a byte-identical bag on every machine**: static seed 1 made on the Mac and on the reference laptop has the same SHA-256. Measured noise matches the model (`check_noise.py`); 11 unit tests pass. Seed 1, Config A: wheel odometry alone 90.7 cm, SLAM 3.51 cm. Issue [#9](https://github.com/mic0430/EECE5550_Proj/issues/9). Open team decisions: slip direction, lidar noise level (Other tracked items) |
| 3.2 | Custom EKF | Nikhil | ✅ | Unit tests pass; odometry-level ATE beats raw `/odom` on noisy data; agrees with robot_localization; Config D runs Conditions **7 (static) + 8 (dynamic)** end-to-end | `Code/slam_ekf/` (ROS package, PR #16, merged 2026-12-05; details + results: its README). State: position, heading, speed, turn rate **and the gyro's bias**; predicts with every IMU message (200 Hz), corrects with the gyro and the wheel speeds. Plain-numpy core (offline over a bag) + ROS node for replays; the node processes messages in timestamp order → same output as offline (largest difference 0.17 mm). Publishes `/odometry/ekf` + TF `odom → base_footprint`; the odometry input topic is a parameter (for Config E). 8 unit tests pass. **Odometry ATE, static world:** clean bag 3.77 → 1.74 cm; noisy seeds 1–5 82.4 → **15.3 cm** (mean; RPE 2.49 → 1.58 cm/m). vs. `robot_localization` (same inputs): clean 1.05 cm (slightly better), noisy seed 1 48.3 cm vs. ours 26.4 (it has no bias state). Config D in `replay.launch.py`: Conditions 7 + 8 (table above) |
| 3.3 | Lidar odometry (Config B) | Michael | ✅ | rf2o (or icp_odometry) runs Conditions **3 (static) + 4 (dynamic)** end-to-end | **rf2o** (2026-12-06): not in Humble apt → copied into the repo (`Code/third_party/rf2o_laser_odometry/`, upstream commit `b38c68e`, GPL-3.0), so `colcon build` builds the same version on every machine (Key decisions). **One fix:** rf2o assumes a scan centred on the lidar's forward axis; ours (TurtleBot3 convention) runs 0 → 6.28 rad, so rf2o read every beam 180° off and drove the route mirrored (ATE 7.75 m) → one line turns its lidar mounting by the scan's centre angle (`Code/third_party/README.md`). Config B in `replay.launch.py`: `/scan` → rf2o → `/odom_rf2o` + TF `odom → base_footprint` → slam_toolbox (same settings as A/D). Deterministic (two runs byte-identical), no scan skipped. Conditions 3 + 4: table above |
| 3.4 | RTAB-Map pipeline (Configs C, E) | Alyssa | ✅ | RTAB-Map tracks the camera through the whole room; Conditions **5 + 6** (C) and **9 + 10** (E), static + dynamic, each produce a 2D map + trajectory | `rgbd_odometry` on the RGB-D topics; `Reg/Force3DoF=true` and a 2D grid so the map is comparable with slam_toolbox's. Issue [#10](https://github.com/mic0430/EECE5550_Proj/issues/10); Config E uses `robot_localization` as a stand-in for the custom EKF (same topic `/odometry/ekf`) until 3.2 is ready. **2026-12-05:** code merged into `main` (branch `cameraSensorCode`, without a pull request this once, after review + fresh-clone test): `Code/pipeline/config/rtabmap.yaml` (same settings for C and E), `ekf_standin.yaml`, Configs C + E in `replay.launch.py` (now one file for A, C, D, E), and `pose_recorder.py` records each config's own odometry. **Fixed on merge:** `rtabmap.yaml` wasn't applied at all (the RTAB-Map nodes run in the namespace `/rtabmap`; the file's node names didn't match) → names `/**/rgbd_odometry` + `/**/rtabmap`, and `Grid/Sensor: "1"` (depth) instead of the old `Grid/FromDepth`. To do: whole-room check and Conditions 5, 6, 9, 10 with the fix; two runs of Condition 5 (repeatability). **2026-12-06 (Michael): why C and E lost track in the turns — a replay bug, fixed (`54004e1`, branch `fix/camera-input`).** RTAB-Map subscribed to the camera *best effort*, so DDS dropped ~80 % of the 1–2 MB images: the odometry got ~2–3 frames/s instead of 15, i.e. 10–15° between frames in a 29°/s turn. Now reliable QoS + input queues of 10/30 + exact RGB–depth pairing (our camera stamps them identically): every frame arrives (test: 881 of ~900 processed, 3 lost; before 142, 113 lost). Second fix: RTAB-Map publishes `/map` only while something subscribes (RViz2 did) → headless C/E runs saved no map → `pose_recorder.py` now listens to `/map`. Headless rehearsal of Conditions 5, 6, 9, 10: **whole route in all four**. **Official runs (2026-12-06, `54004e1`, with RViz2): all four track the whole route** — SLAM ATE C 32.2 / 46.6 cm, E 71.6 / 48.5 cm (static / dynamic). Repeatability: Condition 5 ran three times with the fix (41.4, 41.9, 32.2 cm), Condition 9 three times (45.4, 18.9, 71.6 cm) — RTAB-Map isn't exactly repeatable (Questions O7). Scoring fix: on a lost frame RTAB-Map publishes an empty pose at (0, 0); `metrics.py` now skips these (C's odometry alone 45.8 → 41.8 cm), runs re-scored from their files |
| 3.5 | Full evaluation | Michael + Alyssa | ✅ | RPE, map accuracy, ghost cells, failure flag on any run; Condition **2** (Config A, dynamic) run, and ghost cells checked on it | Each result stores git commit + environment manifest. 2026-12-03: Condition 2 run (`results/seed0/A/dynamic/s0/`); every run adds a row to `results/seed0/results.csv` (`Code/evaluation/collect_results.py`). Still to build: map accuracy, ghost-cell count, failure flag — it must also catch runs that lose track part-way (Condition 5's first run scored only 6.8 of 22.5 m) **2026-12-06:** seed-0 summary (table of Conditions 1–10, ATE chart, findings) handed to Alyssa as her part of 3.5: issue [#19](https://github.com/mic0430/EECE5550_Proj/issues/19); map accuracy, ghost cells and the failure flag stay with Michael (after the presentation) **2026-12-10:** seed-0 summary done — Alyssa's `Code/evaluation/summarize.py` (table of Conditions 1–10 + ATE chart, `--seed N` for Stage 5) and a `plot.png` per run (PR #21), findings in [`results/seed0/summary_s0.md`](../results/seed0/summary_s0.md) (PR #22; run plots now name each config's own odometry). **2026-12-10 (later):** map accuracy, ghost cells and the failure flag built — `Code/evaluation/map_metrics.py`, called by `metrics.py` for every run (new columns in `results.csv`, a second table in the summary, a `map_check.png` per run). True map = walls + furniture from `lab_layout.py`, placed by the start pose. All 10 seed-0 runs re-scored from their saved files (ATE/RPE unchanged): maps A/D 2.4–3.3 cm, B 6.7–7.2, C/E 14–34 cm; ghost cells A 228, B 227, D 235 (≈ 0.57 m²) in the dynamic world, 0 static (B 13 = map error); no run fails, the 4 broken camera runs from before the fix all fail → **3.5 ✅** |
| **4** | **Runs** | | | | |
| 4.1 | Freeze + repeat check | Michael | ✅ | `v1.0-runs` tag; packages held; Conditions 1 + 7, seed 1, run 3× on the reference laptop give the same numbers | Cut 2026-12-10: Michael runs all 100 runs (4.2) on one machine, so the three-machine comparison is no longer needed. **The freeze stays**, so anyone can re-run any result on their own machine: same tag, same package versions (`Code/setup/reference_env.txt`), same bags and seeds. Cross-machine evidence so far (Questions D6): Nikhil's Mac made a byte-identical seed-1 noisy bag and the same Condition 7 result (2.92 cm). **Done 2026-12-11:** environment identical to `reference_env.txt` (20 of 20 entries), ROS + Gazebo packages held; tag **`v1.0-runs`** → `cae2b47` (pushed). Repeat check: Conditions 1 + 7, seed 1, 3× each → SLAM path, odometry, map and every score byte-identical (A 4.275 cm, D 2.356 cm), and equal to the seed-1 rehearsal before the tag |
| 4.2 | Conditions 1–10 (Configs A–E × static + dynamic) × 10 seeds (100 runs) | Michael | ✅ | 100 `metrics.json` in `results.csv`, each with commit + manifest | slam_toolbox **sync** mode, so slower machines don't skip scans; playback in real time (~3.5 min per run, `RATE=0.5` on a slow machine). One command per run (`run_condition.sh <world> <config> <seed>`). **All 100 runs by Michael on the reference laptop** (2026-12-10; was: split by seed across the three machines). **Disk:** the noisy bags are made one seed at a time (both worlds, ~3 GB), all 10 conditions run on them, then they are deleted — all 20 full bags (~30 GB; C and E need the camera) don't fit in the laptop's free space (~31 GB). Headless, no RViz2 screenshots; `plot.png` + `map_check.png` drawn from the files. **Done 2026-12-15:** 100 of 100 scored, all stamped `cae2b47`, coverage 100 %; 1 run has the failure flag (Condition 5, seed 8). Condition 6, seed 7 was redone (the laptop slept during the first try); 2 Condition 6 runs not scored the first time (true path missing 2–4 poses at ~0.4 s) were redone |
| **5** | **Analysis** | | | | |
| 5.1 | Statistics + plots | all | ✅ | mean ± std, paired tests, bar charts, error-over-time, overlays | **Showcase figures (decided 2026-12-10):** (1) SLAM ATE per config, each of the 10 seeds as a dot + mean ± std, static next to dynamic; (2) A vs. D on the same noisy seed, side by side (`plot.png`): raw wheel odometry vs. our EKF, both SLAM paths over the true path. No RViz2 screenshots for the 100 runs **Done 2026-12-15:** `Code/evaluation/analyze_seeds.py` → [`results/seeds1-10/summary.md`](../results/seeds1-10/summary.md) (findings) + `analysis/` (tables, all tests, 8 figures). Wilcoxon paired by seed + Holm, as planned |
| 5.2 | Written analysis | each owner | 🟡 | Report section per sensor + what the IMU contributes + **strengths and limits of lidar, IMU and camera for SLAM** (was task 0.3) | The course proposal lists this review as a Level 1 goal and names the ultrasonic sensor too → one sentence on why it was dropped (2026-12-10). Written by the team in the final report; the numbers come from [`summary.md`](../results/seeds1-10/summary.md) and [`tables.md`](../results/seeds1-10/analysis/tables.md) |

## Level 3 — Extra credit: more sensors, harder environments  (100%)

Only after Stage 4.

| # | Task | Owner | Status | Done when |
|---|---|---|---|---|
| 6.1 | Config F, conditions 11–12 | Michael | ✅ | 20 runs evaluated like Level 2 |
| 6.2 | Random-motion world + long corridor | Michael | ✅ | New bag(s), Config A + D re-run |
| 6.4 | Noise-level sweep (×0.5, ×1, ×2, ×4) | Michael | ✅ | ATE vs. noise level for A vs. D; crossover point reported |
| 6.5 | Walking-people world (added 2026-12-03) | Michael | 🚫 Forfeited | **Forfeited 2026-12-16, won't be done** (not counted in the %). Was: a third bag: the dynamic lab with 3 animated walking people (Gazebo actors) instead of the cylinders, same route; lidar sees their legs; Config A + D (+ C) re-run and compared with the cylinder world (ATE, ghost cells) |

## Other tracked items (not in %)

| Item | Status | Notes |
|---|---|---|
| Fix proposal draft inconsistencies | ⬜ | (1) Fig. 1 config letters/SLAM assignment don't match Table I. Fig. 1: B = Fused, C = Lidar only, D = Vision only, E = Full fusion; slam_toolbox A/B/C/E, RTAB-Map D. Table I: B = Lidar, C = Vision, D = Lidar+IMU, E = Vision+IMU, F = Full; RTAB-Map C/E. (2) Fig. 1 caption says six configs A–F, figure shows five. (3) Abstract leads with camera fusion (Config F = Level 3 extra credit). (4) Level 1 reviews ultrasonic, which only appears in Level 3 (and is dropped from Level 3, 2026-12-10). |
| Team git repo | ✅ | https://github.com/mic0430/EECE5550_Proj (private) — clone into `~/eece5550_ws/src/EECE5550` |
| Short setup guide for teammates (on the repo) | ✅ | [`SETUP.md`](../SETUP.md): Ubuntu 22.04 (WSL2 / Mac ARM64 VM) → GitHub login → clone + install → `--check` + smoke test → manifest on a `setup/<name>` branch + pull request → try the simulation |
| **Final report: due Fri 2026-12-18, 23:59** (accepted until Sat 12-19, noon) | 🟡 | PDF (or zip with supporting material), one upload per team. IEEE two-column template, 11-pt Times New Roman, at most 8 pages with references. Sections: abstract 10 %, introduction 15 %, objectives and scope 15 %, methods 20 %, results and discussion 30 % (Levels 1 + 2), **Level 3 as its own section** (extra credit), conclusion and future work 10 %, references. Numbers and figures: [`results/seeds1-10/summary.md`](../results/seeds1-10/summary.md) (Level 2) and [`results/level3/summary.md`](../results/level3/summary.md) (Level 3) |
| Demo recording (decide before writing the report) | ⬜ | **2026-12-16: the report is being written without it**; can still be added if a video is needed. Optional: one RViz2 screen recording of a single noisy run (Config A or D, dynamic world: the map being built, ghost obstacles appearing). Only A or D: they repeat exactly, so recording doesn't change a result. Decide whether it's needed before the report (5.2) |
| Update the Implementation Proposal | ⬜ | Architecture diagram still shows the old repo link (now `mic0430/EECE5550_Proj`); name the shared folder for bags; Mac role is inconsistent (Sec. 2.3 "develops + runs" vs. risks table "only replays bags"); Sec. 2.1 says "one teammate reviews" → now mic0430 reviews and merges; bags are shared via a GitHub Release, not a shared folder/OneDrive; route follower lives in `tb3_slam_sim` (not a separate `route_follower/` package) |
| Seeds 1–10 in `run_condition.sh` | ✅ | Done 2026-12-11 (PR #24): reads the noisy bags (`~/bags/noisy/<world>_s<seed>`) and checks them against their `noise.yaml`; `run_seeds.sh` runs all seeds |
| Noise-model decisions | ✅ | From `Code/noise_injection/README.md`: (1) a wheel slip *lowers* the reported distance (as the Implementation Proposal says), but a real slipping wheel spins without moving, so its encoder *over*-reports; (2) lidar σ 1 cm (stock TurtleBot3 simulation) is optimistic: the LDS-01 datasheet allows ±5 % beyond 0.5 m. Decide before Stage 4. **Decided 2026-12-11: both kept as they are, reported as limitations** (Key decisions) |
| `python3-pytest` in the setup script | ⬜ | The unit tests of 3.1 and 3.2 use the system `pytest`; not installed by `setup_ros2_humble_wsl.sh` yet (`sudo apt install python3-pytest`) |

---

## Key decisions

| Date | Decision | Why |
|---|---|---|
| 2026-11-11 | **Gazebo Fortress** + `ros_gz` | Fortress is the Gazebo paired with Humble and has ARM builds, so every member (the Mac included) has the same full setup. TurtleBot3 has no ready-made Fortress simulation for Humble, so we build our own Waffle setup |
| 2026-11-11 | Gazebo renders its **sensors on the CPU** (`cpu_render:=true`, `render_engine:=ogre`); the Gazebo window and RViz2 stay on the GPU | Under WSL2 the GPU driver (OpenGL 4.1) makes Fortress's lidar return the minimum range on every beam and crashes `ogre2`. CPU rendering is correct everywhere; ~0.8–0.9× real time doesn't change sim-time data |
| 2026-11-11 | Build in the Ubuntu workspace (`~/eece5550_ws`); the repo lives inside Ubuntu or in a local Windows folder linked into the workspace — never in OneDrive | Build outputs stay on the fast Linux filesystem; OneDrive sync fights git and colcon |
| 2026-11-11 | evo + analysis libraries in an isolated, pinned venv (`~/.venvs/slam-eval`) | Keeps numpy 2.x away from ROS Python packages; identical results across the team |
| 2026-11-11 | Custom Waffle: 640×480 RGB-D camera + ground truth, built-in noise off | Stock camera is RGB-only 1080p (RTAB-Map can't run, huge bags); no ground truth by default |
| 2026-11-11 | **Record once, process deterministically:** two official bags (static + dynamic, all sensors, built-in noise off) recorded on one machine (the reference laptop); noise injection + EKF run offline on the bag (seeded, timestamp order); slam_toolbox sync mode + slower playback; environment frozen during data collection; cross-machine check before splitting the 100 runs | Removes machine-to-machine simulation differences; every config is compared on identical data (see README) |
| 2026-11-11 | Repo layout: all code under `Code/` (setup kit in `Code/setup/`), repo cloned into `~/eece5550_ws/src/` | `colcon build` in `~/eece5550_ws` finds every ROS package automatically |
| 2026-11-18 | **Team git workflow:** one branch per task → pull request → review → merge; nobody commits to `main` directly | `main` always builds and passes the smoke test, so three people can work in parallel without breaking each other (Implementation Proposal Sec. 2.1) |
| 2026-11-20 | **mic0430 reviews and merges every pull request** (`.github/CODEOWNERS` = mic0430 for the whole repo) and is the only one who edits `Project Log/`; teammates read it and report what to log | One person checks everything that reaches `main` and keeps progress, commands and structure consistent; no merge conflicts in the logs from parallel branches |
| 2026-11-20 | **Every branch passes `Code/setup/clone_test.sh` before it's merged:** fresh clone inside Ubuntu → every `#!` script executable in git → build → smoke test. Scripts are marked executable in git (`chmod +x`, or `git update-index --chmod=+x` from Windows) | `odom_to_tf.py` was stored without the executable flag: it worked on the reference laptop (repo on the Windows drive, where every file looks executable) but stopped the whole simulation launch on a teammate's fresh clone. Testing a fresh clone checks what teammates actually get |
| 2026-12-01 | **Official bags are shared as a GitHub Release** of the team repo (`bags-v1`; 30 s dev clips in `dev-clips-v1`), downloaded with `Code/pipeline/fetch_bags.sh` into `~/bags/official/` and checked against the SHA-256 in `Code/pipeline/datasets.yaml` — instead of OneDrive (course proposal Sec. V) | Same access as the repo, tagged next to the commit that recorded them, one-command download into Ubuntu, files up to 2 GB; bags never enter git |
| 2026-12-01 | Reference laptop updated to the newest Humble patch releases (same versions as the teammates), then ROS + Gazebo packages **held** before recording | Every machine must run the same versions for the cross-machine check; nothing may update mid-experiment (Implementation Proposal 2.1) |
| 2026-12-02 | **Results go into the repo once, at the analysis stage:** run outputs (`metrics.json`, maps, trajectories, `plot.png`) stay in `~/results/` on each machine during Stages 2–4; `results.csv`, plots, tables and report figures are committed together in Stage 5 (`Deliverables/`). One exception: an RViz2 screenshot of the Condition 1 replay in `Code/pipeline/docs/`, to show the team what a replay does | Every run can be regenerated from the code + `bags-v1`; one commit of the final, consistent set instead of many partial ones. Headline numbers are logged here meanwhile |
| 2026-12-02 | **Replays play the bag in real time** (`-r 1`, ~3.5 min per run) instead of half speed (~7 min); `RATE=0.5` stays available for a slow machine | slam_toolbox's sync mode processes every scan whatever the speed: Condition 1 gave identical numbers at 0.5×, 1× and 2×. Halves the time of the 100 runs; the cross-machine check (4.1) shows whether the Mac VM needs 0.5× |
| 2026-12-03 | **Stage 3 runs in parallel, handed out as GitHub issues:** [#9](https://github.com/mic0430/EECE5550_Proj/issues/9) Nikhil (3.1 noise, 3.2 EKF, Config D), [#10](https://github.com/mic0430/EECE5550_Proj/issues/10) Alyssa (3.4, Configs C + E); Michael 3.3 (Config B) + 3.5. Fixed hand-off points: noisy bags in `~/bags/noisy/<world>_s<seed>/`; the EKF publishes `/odometry/ekf` + TF `odom → base_footprint`; Config E uses `robot_localization` until the custom EKF is ready | Everyone works only from the official bags, so no task waits on another person's code; Stage 3 is already past its planned weeks (Nov 18 – Dec 1) |
| 2026-12-03 | **The lab keeps its simple shapes:** furniture stays plain boxes and the moving obstacles stay cylinders in both official worlds. Walking people (animated Gazebo actors) become Level 3 task **6.5**, on a third bag. Realistic furniture from Gazebo's model library is **dropped** (not even as an extension) | Changing the furniture would mean re-recording both official bags in the middle of Stage 3 (teammates are building on `bags-v1`) and losing Condition 1. The lidar sees only shape at 13 cm height, so realistic models would change the results, not just the look; the posters already give the camera features. Plain boxes give an exact true map from `lab_layout.py` for map accuracy (3.5). Walking people only add a bag, so the official bags stay frozen ([`Questions.md`](Questions.md) X5) |
| 2026-12-03 | **Seed-0 results are shared now, in the repo:** each run writes to `results/<config>/<world>/s<seed>/` (e.g. `results/seed0/A/static/s0/` = Condition 1) with `metrics.json`, map, the three paths and the RViz2 screenshot `rviz.png` (kept when a run is redone); `replay.log` stays local. Replaces the 2026-12-02 plan of keeping run outputs on each machine until Stage 5; the README screenshot moved there from `Code/pipeline/docs/` | The team can see every result and how it looks as soon as it exists, in the same place it will be analysed from. `run_info` records the machine only as CPU type + an anonymous ID. Each run is ~1.3 MB, so whether every file of the 100 seed 1–10 runs goes into git (~130 MB) is decided before Stage 4 |
| 2026-12-05 | **Noisy bags carry no IMU orientation** (`orientation_covariance[0] = -1`, "not provided"); the EKF integrates the gyro instead | Gazebo's IMU reports the *true* attitude, i.e. the ground-truth heading: left in, any filter could read the heading straight from the simulator. Real IMUs on a TurtleBot have to integrate their gyro, with its bias (Nikhil, 3.1) |
| 2026-12-05 | Alyssa's Configs C + E merged into `main` directly, **without a pull request, this once**; review and fresh-clone test as usual | Her code was on a branch with no pull request; merging it straight away let Configs C, D and E run together from one `main`. Every other change still goes through a pull request |
| 2026-12-06 | **rf2o is copied into the repo** (`Code/third_party/rf2o_laser_odometry/`, upstream `b38c68e` + one marked fix), not downloaded by the setup script | No Humble apt package. In the repo, `git pull` + `colcon build` gives every machine exactly the same version (frozen with the repo for Stage 4), the fresh-clone test builds it, and our fix travels with it. Licence GPL-3.0 kept in the folder; provenance in `Code/third_party/README.md` |
| 2026-12-06 | **Alyssa does the seed-0 summary** (issue #19) as her part of 3.5; Michael keeps map accuracy, ghost cells and the failure flag | A table + chart + findings for the presentation is 2–3 h of data analysis from `results.csv`, no simulation needed; the rest of 3.5 needs the true map and comes after the presentation |
| 2026-12-06 | **Official C/E results are the committed runs; they are not re-run for a better number.** C and E are run again only when their code changes (new runs replace the old) or on purpose to measure the run-to-run spread (stored separately). Stage 4: once per seed, like every config | RTAB-Map (C, E) gives a slightly different score every run (Condition 9: 45.4 vs. 18.9 cm, same code + bag; Questions O7) — the freeze locks code and versions, not this timing. Picking the best of several runs would bias the comparison |
| 2026-12-10 | **Map accuracy, ghost cells and failure are scored against the true map from `lab_layout.py`** (walls + furniture, only the faces that face open floor; 10 cm tolerance = 2 map cells). **A run fails** if SLAM's poses cover < 95 % of the true path (lost track) or SLAM is ever > 2 m off (kept going in the wrong place) | Fixed before the 100 runs (Questions D5). The worlds are generated from `lab_layout.py`, so the true map is exact. The two failure tests match the two ways the camera configs failed before the fix (O6): all four of those runs fail, all ten official runs pass (worst: E static, 1.45 m). Ghost cells counted only where a moving obstacle can be, so the static world shows the false-positive floor |
| 2026-12-10 | **Ultrasonic sensor dropped from Level 3** (task 6.3 and question X3 removed; the other task numbers stay) | Gazebo Fortress has no ultrasonic sensor (it would be a narrow lidar imitation), it needs a new recording, and obstacle detection doesn't answer the main question (fusion vs. single sensors). Level 3 time goes to Config F, the noise sweep (6.4) and the harder worlds |
| 2026-12-10 | **Michael runs the freeze (4.1) and all 100 official runs (4.2)** on the reference laptop; 4.1's cross-machine comparison is cut, **the freeze stays** (tag + held packages) so teammates can re-run any result | One machine for every run: no differences between machines can enter the results, and nobody waits for anyone else's runs. The freeze still matters: it pins the code and software every number came from |
| 2026-12-10 | **Noisy bags made one seed at a time, deleted after its runs** | 20 full noisy bags (~30 GB) don't fit in the reference laptop's ~31 GB of free space; one seed needs ~3 GB. The same seed always gives the identical bag, so any bag can be made again |
| 2026-12-11 | **Config E keeps `robot_localization` (the standard ROS EKF) for the official runs**; our custom EKF stays Config D's | E tracks the whole route with it (seed 0). Switching would need the EKF tuned for camera odometry, seed 0 re-run and tested again, with Stage 4 already behind schedule. The report names E "camera + standard ROS EKF"; D shows our EKF. Our EKF on camera odometry = future work |
| 2026-12-11 | **Noise model kept as it is** for the official runs: a wheel slip *lowers* the reported distance (as in the Implementation Proposal) and lidar σ = 1 cm | Both values have a source (proposal, stock TurtleBot3 simulation); changing them now means re-making and re-checking the noise. Stronger noise is what the noise sweep (6.4, `--scale`) tests. Both go into the report as limitations (real encoders over-report in a slip; the LDS-01 datasheet allows ±5 % beyond 0.5 m) |
| 2026-12-11 | **Every file of the 100 official runs goes into git** (like seed 0) | ~1.5 MB per run (half of it the true path) ≈ 150 MB before git's compression. Anyone can re-plot or re-score a run from its files without running it again (as done for the map metrics, 2026-12-10) |
| 2026-12-11 | **Results in two folders:** `results/seed0/` (clean bags, one development run per condition) and `results/seeds1-10/` (the 100 official runs), each with its own `results.csv` | Keeps the preliminary seed-0 numbers apart from the official ones; same `<config>/<world>/s<seed>/` layout inside, so every script works on both |
| 2026-12-15 | **Sensor review (0.3) dropped as a separate task**; the strengths and limits of lidar, IMU and camera are written in the final report (5.2) | It isn't one of the proposal's Level 1 success criteria, and the report can back it up with our own results. Level 1 counts as complete (8 of 8 tasks) |
| 2026-12-15 | **Heading error and rotation drift added to the statistics** (`analyze_seeds.py`); the runs and their `metrics.json` are unchanged | A and D differ in drift but not in ATE, and the planned metrics couldn't show why. Added after the runs, so the summary says so |
| 2026-12-16 | **Task 6.5 (walking people) forfeited**; 6.1, 6.2 and 6.4 go ahead, all owned by Michael (6.1 was Alyssa + Nikhil, 6.4 was Nikhil) | The time left goes into the three tasks that answer open questions (X1, X2, X4). The row stays in the table, not counted in the % |
| 2026-12-16 | **Level 3 is developed on seeds 11 + 12**, never on the official seeds 1–10. The camera's noise values in Config F's EKF are the error measured on those seeds against the true path | Settings chosen on the test seeds would make Config F look better than it is |
| 2026-12-16 | **Noise sweep: the EKF keeps its ×1 settings at every noise level** | A real robot doesn't know its noise level either. The result then says how D copes with noise it wasn't set up for (to state in the report) |
| 2026-12-16 | **A and D in Level 3 run four at a time at double speed, from bags without the camera; Config F runs alone in real time** | Checked: gives the official seed-1 results of A and D byte for byte, and the sweep takes ~1 h instead of ~7 h. F uses RTAB-Map's camera odometry, which depends on the computer's load (O7) |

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
- **Worlds (1.1 ✅):** the layout script now writes both Gazebo worlds — `lab_static.sdf` (walls, furniture, 17 posters with generated high-contrast textures) and `lab_dynamic.sdf` (+ 3 obstacles circling near the route at 0.25 m/s, positions a fixed function of simulation time). Checked: the lidar sees the room as laid out, the camera sees the posters, the obstacles move in `/scan`. Pull requests #4, #5.
- **Route follower (1.2 ✅):** `scripts/route_follower.py` drives the route on ground truth; 3 runs within 0.16 cm, the dynamic world on the same path.
- **Recording (1.3 ✅, 1.4 ✅):** `launch/record.launch.py` (headless sim + route follower + rosbag2, MCAP + zstd). Reference laptop updated to the newest Humble patch releases (same versions as the merged teammate manifest), packages held, then `Code/pipeline/record_official.sh` recorded both official bags (199 s, 13 topics at full rate). Shared as GitHub releases `bags-v1` (official) and `dev-clips-v1` (30 s clips); everyone gets them with `bash Code/pipeline/fetch_bags.sh`. Pull request #6.
- **Baseline (2.1 ✅, 2.2 ✅):** `Code/pipeline/run_condition.sh static A 0` replays the static bag through slam_toolbox (sync) and scores it: SLAM ATE **2.05 cm** vs. **3.78 cm** for wheel odometry alone; map + paths in RViz2 and `plot.png`.
- Merged pull request #1 (a teammate's setup manifest). `Stages.md` opens with "Where we are"; 0.3 sensor notes now mic0430's (deferred).
- **Next:** Stage 3 — noise injection (3.1) and EKF (3.2, Nikhil), lidar odometry for Config B (3.3, Michael), RTAB-Map for C/E (3.4, Alyssa). Open: remaining setup manifest (0.2); sensor notes (0.3, deferred).

### Session 5 — 2026-12-02
- Drove the robot by hand in the lab world (Gazebo + RViz2 + `teleop_twist_keyboard`): the lab works with manual driving as well as with the route follower.
- **Replays (branch `feat/replay-options`):** the bag now plays in real time (~3.5 min per run instead of ~7; `RATE=0.5` for slow machines) — Condition 1 gives identical numbers at 0.5×, 1× and 2×. With `RVIZ=true`, RViz2 stays open after the bag until it's closed (time for a screenshot); closing it earlier doesn't stop the run. The bag starts only once slam_toolbox and the recorder are listening (`Code/pipeline/wait_for_subscribers.py`), and a run is scored only if it recorded every ground-truth message and saved a map — a late start or an interrupted run used to give slightly different or partial numbers. Re-run of Condition 1: **ATE 2.05 cm, 995 poses — identical to 2026-12-01**.
- Screenshot of the Condition 1 replay in the README (`Code/pipeline/docs/replay_rviz.png`): map colours, true vs. estimated path.
- New: [`Terms.md`](Terms.md) (glossary — ATE, RMSE, RPE, bags, seeds, SLAM terms, what each means here) and [`Questions.md`](Questions.md) (what we're trying to find out: the proposal's questions, upcoming design questions, observations). First observation (O1): the unknown patches beside the route in the lidar map come from the 3.5 m range and the open middle of the room, not from where the lidar is mounted.
- Decisions: result files (plots, tables, maps) go into the repo together in Stage 5; replays at 1×.
- Pull request #8 merged. Both teammates downloaded the official bags (checksums OK) and can run Config A; `fetch_bags.sh` needs a small fix for Ubuntu 22.04's older `gh` (no `--clobber`) — until then: `cd ~/bags/official && gh release download bags-v1 -R mic0430/EECE5550_Proj`, then `bash Code/pipeline/fetch_bags.sh`.
- **Next:** Stage 3 — lidar odometry for Config B (3.3, Michael); noise injection + EKF (3.1, 3.2, Nikhil); RTAB-Map (3.4, Alyssa). Open: remaining setup manifest (0.2).

### Session 6 — 2026-12-03
- **Stage 3 handed out as GitHub issues** so everyone works in parallel from the official bags: [#9](https://github.com/mic0430/EECE5550_Proj/issues/9) Nikhil (3.1 noise injection, 3.2 EKF, Config D), [#10](https://github.com/mic0430/EECE5550_Proj/issues/10) Alyssa (3.4 RTAB-Map, Configs C + E, starting with the whole-room check). Each issue lists the hand-off points (noisy bags in `~/bags/noisy/`, the EKF on `/odometry/ekf`, `robot_localization` as Config E's stand-in), what to deliver and what to post. Michael: 3.3 (lidar odometry, Config B) + 3.5.
- Pull request #11 merged: Stages / Progress updated for the Stage 3 split; `fetch_bags.sh` now works with Ubuntu 22.04's own `gh` (no `--clobber`). Fresh-clone test passed (first attempt: one-off `/imu` timeout, passed on the rerun).
- Drove the dynamic lab by hand (3 moving obstacles). Decision: the lab keeps its simple shapes; walking people become Level 3 task 6.5 (third bag, [`Questions.md`](Questions.md) X5); realistic library furniture dropped (Key decisions).
- **Every condition now has a place:** a Conditions table in [`Stages.md`](Stages.md#conditions-config--world) (config × world → condition number, owner, task) and a status table at the top of this file; each Stage 3 task's "done when" names both worlds. Condition 2 (Config A, dynamic) belongs to 3.5.
- **Condition 2 run** (Config A, dynamic world, seed 0): SLAM ATE **2.87 cm** (static 2.05), worst moment **9.14 cm** (static 3.78), RPE 1.40 cm/m (static 1.18); wheel odometry alone unchanged at 3.78 cm. The map shows **ghost obstacles** where the three cylinders moved ([`Questions.md`](Questions.md) O3). Condition 1 re-run: identical again (2.05 cm).
- **Results are now in the repo** (decision changed today): `results/<config>/<world>/s<seed>/` with `metrics.json`, map, the three paths and the RViz2 screenshot `rviz.png` (kept when a run is redone; `replay.log` stays local, the machine is recorded only as CPU type + anonymous ID), and **`results/seed0/results.csv`** — one row per run, rebuilt after every run. The README screenshot moved from `Code/pipeline/docs/` to `results/seed0/A/static/s0/rviz.png`.
- [`Questions.md`](Questions.md): new section *What outcome we study, and why 10 seeds*; C2, C6 updated with Condition 2; X5 (walking people). [`Terms.md`](Terms.md): `results.csv`.
- 0.2 ✅ (all three machines work) → **39 %** overall (Level 1 89 %, Level 2 6 % with 3.5 started).
- **Next:** 3.3 lidar odometry (Config B, Conditions 3 + 4); 3.5 map accuracy + ghost-cell count on Conditions 1 + 2; teammates post their Condition 1 numbers in #9 / #10 (first cross-machine check). Results paths in the issues changed to `results/seed0/A/static/s0/` (comment to follow).

### Session 7 — 2026-12-04
- **Condition 2 re-run** headless at the merged commit: identical numbers (ATE 2.87 cm, 994 poses), trajectories and map
  byte-identical → `metrics.json`, `run_info.yaml` and `results.csv` refreshed so the run records a clean commit (PR #13).
- A replay with RViz2 open once started late (missed the first 2 s of the bag) and was rightly **not scored**. Advice for
  everyone: scored runs headless (`RVIZ=false`); RViz2 for watching.
- New one-page figure [`Robot Sensors.png`](Robot%20Sensors.png): where each sensor sits on the Waffle (top + side view
  drawn from the ROBOTIS meshes), what it publishes, which config uses it, TF tree. Drawn from the model file by
  `Code/tb3_slam_description/tools/sensor_layout.py`.

### Session 8 — 2026-12-05
- **Nikhil's Stage 3 merged** (PRs #14 manifest, #15 noise injection = 3.1, #16 EKF + Config D = 3.2), after checks on the
  reference laptop: fresh-clone test of all three together passed; unit tests 11 + 8 pass; static seed-1 noisy bag
  **byte-identical** to the one made on the Mac; Config D: Condition 7 ATE 2.92 cm (identical to the Mac), Condition 8
  4.80 cm (Mac 4.78).
- **Finding:** the EKF's odometry is much better than raw wheels (1.75 vs. 3.78 cm on the clean bag), yet Config D's SLAM is
  *worse* than Config A's (2.92 vs. 2.05 cm static, 4.80 vs. 2.87 cm dynamic) — [`Questions.md`](Questions.md) O4. The
  real comparison is on the noisy seeds (Stage 4). Same numbers across machines so far: O5.
- **Alyssa's Configs C + E merged** (branch `cameraSensorCode`, directly into `main` this once — Key decisions). Fixed on
  merge: RTAB-Map had ignored every setting in `rtabmap.yaml` (namespace mismatch) → fixed and checked. `replay.launch.py`
  now runs A, C, D and E, and every config records its own odometry as `traj_odom.tum`. Her first Condition 5 run (before
  the fix) lost the camera odometry after 58 s → only 6.8 of 22.5 m scored → re-run; the failure flag (3.5) must catch such
  partial runs. Her results branches are not merged (redone with the fix).
- 3.1 ✅, 3.2 ✅, 3.4 🟡 → **56 %** overall (Level 2 33 %).
- **Seed-0 runs of Conditions 5–10** (reference laptop, 2026-12-05 evening → 12-06): `results/seed0/C`, `results/seed0/D`, `results/seed0/E`
  with RViz2 screenshots. Two replays had missed the bag's first ~2 s (not scored) → the player now waits 5 s before
  playing; every run since was complete first time.
  - **D:** Condition 7 = 2.92 cm (same as the Mac), Condition 8 = **4.94 cm** (test runs 4.80 / 4.78 — O5).
  - **C and E:** the camera odometry loses track in a turn on the spot. C then stops (only 80 % / 30 % of the route
    scored), E carries on with the IMU and drifts (81 cm static, **4.7 m** dynamic). Both still pass the score gate →
    3.5 needs a coverage check + an error threshold (D5); C/E re-run once the camera odometry keeps track (3.4) — O6.
- **3.3 lidar odometry done (Config B, 2026-12-06):** rf2o copied into `Code/third_party/` with one fix (it read our
  0 → 6.28 rad scans 180° off and drove the route mirrored). Conditions 3 + 4: SLAM ATE **14.4 / 12.8 cm** vs. Config A's
  2.05 / 2.87 cm — on clean data the wheels help lidar SLAM a lot (C2). Replay fix: the map saver now waits up to 10 s
  for the map (2 s was too short once → Condition 4 unscored) and says so when it fails.
- 3.3 ✅ → **62 %** overall (Level 2 44 %). Every seed-0 condition 1–10 has a result in `results/`.
- **Next:** 3.5 map accuracy + ghost cells + failure flag (coverage + error threshold); camera odometry tuning (3.4,
  Alyssa); seeds 1–10 in `run_condition.sh` and the noise-model decisions before Stage 4.

### Session 9 — 2026-12-06
- **PR #18 merged** (Config B + seed-0 results B–E). **Issue [#19](https://github.com/mic0430/EECE5550_Proj/issues/19)**
  to Alyssa: seed-0 summary of Conditions 1–10 for the presentation (her part of 3.5).
- **3.4: why the camera configs lost track in the turns — a replay bug, not the camera.** The bags hold every frame
  (3019 at 15 Hz, RGB/depth/camera_info with identical stamps), but RTAB-Map subscribed *best effort* and DDS dropped
  ~80 % of the 1–2 MB images → its odometry saw ~2–3 frames/s, too few for a 29°/s turn. Fix (`54004e1`, branch
  `fix/camera-input`): reliable QoS, input queues 10/30, exact RGB–depth pairing → every frame arrives. Second fix:
  RTAB-Map publishes `/map` only while something subscribes (RViz2 did), so headless C/E runs saved no map →
  `pose_recorder.py` listens to `/map`.
- Headless rehearsal of Conditions 5, 6, 9, 10 with the fix: **whole route in all four** — SLAM ATE C 41.9 / 54.2 cm,
  E 18.9 / 48.8 cm (static / dynamic).
- **RTAB-Map isn't repeatable run to run** (Condition 9: 45.4 cm in a test, 18.9 cm in the rehearsal — same code, bag
  and machine; Questions O7): A, B, D repeat exactly (slam_toolbox sync mode), C and E don't, frozen or not.
  Decision: the committed C/E runs are official and aren't re-run for a better number; extra runs only when the
  code changes or to measure the spread. Stage 4 reports the C/E spread including this.
- **Scoring bug found in the camera configs' "odometry alone" number** (Condition 5, official run): when RTAB-Map's
  camera odometry loses a frame it publishes an empty pose at (0, 0) as a "lost" signal, and the recorder wrote it into
  `traj_odom.tum` as a real position → odometry-alone ATE 45.8 cm (max 7.0 m) instead of 41.8 cm (max 1.4 m). The SLAM
  score, map and trajectory files are not affected. Fix: `metrics.py` skips these empty poses and counts them
  (`lost_poses_skipped`) — applied **after** the four official runs (each run calls `metrics.py` at its end, so all four
  are scored the same way first), then Conditions 5, 6, 9, 10 are **re-scored from their saved files — no re-run**;
  A, B, D have no empty poses and must come out unchanged. **Done:** all 10 runs re-scored — only C's odometry-alone
  numbers changed (static 45.8 → 41.8 cm, dynamic 48.1 → 47.5 cm; 3 and 4 empty poses); A, B, D, E identical.
- **Official runs of Conditions 5, 6, 9, 10** (Michael, with RViz2, from `54004e1`): all four track the whole route —
  SLAM ATE **C 32.2 / 46.6 cm, E 71.6 / 48.5 cm** (static / dynamic). The rehearsal had E clearly ahead of C (18.9 vs.
  41.9 cm static); the official run has it the other way round (71.6 vs. 32.2). Condition 9 has now given 18.9, 45.4
  and 71.6 cm with the same code and bag, so one run per condition can't tell whether the IMU helps the camera (C4).
  The lidar configs are far ahead on the clean bag (A 2.05, B 14.4, D 2.92 cm static).
- 3.4 ✅ → **66 %** overall (Level 2 50 %).
- **Next:** commit + PR (fixes, C/E results, Project Log) before Alyssa starts #19; after the presentation: the rest of
  3.5 (map accuracy, ghost cells, failure flag), the C/E spread (several seed-0 runs, `Rtabmap/DetectionRate 0` test),
  seeds 1–10 in `run_condition.sh`.
- **PR #20 merged** (camera fix + metrics fix + C/E results + this log) → `main` `f0bd837`. Issue #19 updated for
  the new C/E results: no "camera loses track" finding; C vs. E can't be decided from one run (O7).

### Session 10 — 2026-12-10
- **Seed-0 summary (3.5, issue #19):** PR #21 merged (Alyssa: `summarize.py`, the table of Conditions 1–10, the ATE
  chart and a `plot.png` per run). PR #22 adds the findings, [`results/seed0/summary_s0.md`](../results/seed0/summary_s0.md):
  wheels help lidar SLAM (B 4–7× worse than A, C2) · no EKF gain on clean data (D vs. A, C3/O4) · lidar 2–4× better
  than camera (B vs. C, C1) · C vs. E can't be decided from one run (C4/O7) · moving obstacles add error and ghost
  obstacles (C6/O3) · every run covers the whole route, but ATE alone can't show lost tracking (O6). Labelled
  preliminary: seed 0 only, no added noise, one run per condition.
- `plot_run.py` labelled every config's odometry "Wheel odometry"; it now names each config's own SLAM input (B rf2o,
  C RTAB-Map camera odometry, D/E EKF). All 10 seed-0 plots redrawn.
- Terms: URDF (2026-12-07). Level 2 heading corrected to 50 % (the status table already had it).
- **Rest of 3.5 done (later the same day):** `Code/evaluation/map_metrics.py` scores every run's map against the true
  map from `lab_layout.py` (map error, % of cells on a true surface, % of the surfaces mapped), counts ghost cells where
  the cylinders circle, and flags failures (< 95 % of the route covered or > 2 m off). `metrics.py` calls it, so
  `run_condition.sh` scores it on every run; `results.csv` has 6 new columns; `summarize.py` writes a second table and
  a `map_check.png` per run. All 10 seed-0 runs re-scored from their saved files — ATE, RPE and odometry unchanged.
  Maps: A/D 2.4–3.3 cm (every cell within 10 cm), B ~7 cm (its map sits ~15 cm off at the east/west walls), C/E
  14–34 cm. Ghost cells in the dynamic world: A 228, B 227, D 235 (≈ 0.57 m² each); C/E 4 / 8 (maps show only
  23–38 % of the room). No official run fails; the four broken camera runs from before the fix all do (C: 30 % /
  80 % covered; E: 9.8 m / 3.0 m off). Findings 5–7 of the summary updated; PR #22's files are in PR #23 too.
- 3.5 ✅ → **Stage 3 complete**, overall **69 %** (Level 2 56 %). PR #23 merged (PR #22 closed, its files are in #23).
- **Plan changes:** the ultrasonic sensor is dropped from Level 3 (6.3 and X3 removed); Michael owns 4.1 and runs all
  100 runs of 4.2 on the reference laptop, so 4.1 becomes **freeze + repeat check** (no cross-machine comparison; the
  freeze stays so anyone can re-run a result). Only ~31 GB free on the reference laptop → noisy bags one seed at a
  time. The 100 runs are headless: no RViz2 screenshots, figures are drawn from the saved files.
- **Behind schedule:** Stage 4 (planned Dec 2–8) hasn't started; Stage 5 is planned for Dec 9–15. **Next, in order:**
  seeds 1–10 in `run_condition.sh` → decide before the freeze: Config E with our EKF or the
  `robot_localization` stand-in, and the noise-model questions (slip direction, lidar σ) → freeze + repeat
  check (4.1) → the 100 runs (4.2).

### Session 11 — 2026-12-11
- **Seeds 1–10 run with one command (4.2 prep):** `run_condition.sh <world> <config> <seed>` takes seeds 1–10 — it uses
  the noisy copy `~/bags/noisy/<world>_s<seed>/` (made first if missing) and refuses a bag whose `noise.yaml` doesn't
  match (world, seed, noise scale, source bag) or whose checksum changed; `run_info.yaml` records the noisy bag's and
  the official bag's checksums. Fixed on the way: the ground-truth check couldn't read the noisy bags' `metadata.yaml`
  (fields in another order). New `Code/pipeline/run_seeds.sh`: one seed at a time — its two noisy bags, its 10
  conditions, then the bags are deleted (disk space), stops if < 5 GB free, resumes where it stopped.
- **Decisions before the freeze (Key decisions):** Config E keeps `robot_localization`; the noise model stays as it is;
  every file of the 100 runs goes into git; results split into `results/seed0/` and `results/seeds1-10/`.
- **Seed-1 rehearsal** (`run_seeds.sh 1 1`, into a scratch folder, uncommitted code — not official): all 10 conditions
  scored in 42 min, none failed; the dynamic seed-1 bag was made on the way. First noisy numbers: D beats A (2.36 vs.
  4.28 cm static, 10.6 vs. 15.0 cm dynamic) — Questions O8.
- **Results reorganized:** seed 0 moved to `results/seed0/` (git keeps the history: pure renames); the official runs
  will go to `results/seeds1-10/`. Every link in the docs and every script updated; seed 0's table and chart rebuilt
  unchanged.
- **PR #24 merged** (seeds 1–10, results layout, log). **Freeze (4.1) ✅:** environment identical to the pinned
  manifest, packages held, tag `v1.0-runs` → `cae2b47`. Repeat check: Conditions 1 + 7 on seed 1, 3× each — paths,
  maps and scores byte-identical (A 4.275 cm, D 2.356 cm), same as the rehearsal. → **76 %** (Level 2 67 %).
- **The 100 official runs (4.2) started** (headless, own terminal, in chunks by seed: ~45 min per seed). Seeds 1–3: 28
  of 30 runs scored in 132 min; the 2 misses were both **Condition 6** (C, dynamic; seeds 2 and 3): the true path lost 2–4
  poses at ~0.4 s, so the gate refused to score them (as designed). Redone without any code change (`run_seeds.sh 2 3`,
  9 min) → **30 of 30 scored**, none failed, coverage 100 %, all from `cae2b47`. → **79 %** (Level 2 72 %, 4.2 🟡).
- **First look, seeds 1–3 (mean SLAM ATE static / dynamic, cm):** A 3.68 / 12.53 · B 35.77 / 17.77 · C 38.86 / 28.50 ·
  D 4.54 / 10.11 · E 37.48 / 50.15. A vs. D per seed: static D wins 1 of 3 (seed 1), dynamic D wins 2 of 3 (seeds 1, 2)
  — so the seed-1 "D beats A in both worlds" (Questions O8) doesn't hold so far. Too early to decide: the paired test
  (5.1) uses all 10 seeds.
- **Next:** seeds 4–10 (`run_seeds.sh 4 6`, then `7 10`; re-run the same range after each chunk if a run isn't scored),
  then the statistics (5.1).

### Session 12 — 2026-12-13
- **Official runs (4.2), seeds 4–6:** all 30 runs scored on the first try in 127 min (00:06–02:14) → **60 of 100** done,
  none failed, coverage 100 %, all from `cae2b47`, one noisy bag per world and seed. Condition 6 had no missing poses
  this time. Overall stays at **79 %** (4.2 🟡).
- **Mean SLAM ATE, seeds 1–6 (static / dynamic, cm):** A 4.48 / 10.49 · B 35.02 / 19.03 · C 43.90 / 45.88 ·
  D 5.67 / 10.85 · E 44.69 / 44.59. D has the lower ATE than A in 2 of 6 seeds in each world: no ATE gain from the EKF
  so far, although it cuts the odometry drift from 75.2 to 15.1 cm. RPE is lower for D in all 12 pairs (mean static
  2.27 → 1.55, dynamic 3.44 → 2.94 cm/m). Questions O8; preliminary until 5.1.
- **Seeds 7–10** (13:44–21:31): 39 of 40 scored → **99 of 100**. The missing one is Condition 6, seed 7: the laptop went to
  sleep during it (14:15–19:24), the true path lost 4 poses at that moment and the gate refused to score it. No other run
  overlaps the sleep (the replay logs of all the others span under 4.5 min). Its noisy bags were kept.
- **First failure flag:** Condition 5 (C, static), seed 8: largest position error 2.40 m, over the 2 m limit (ATE 55.7 cm,
  whole route covered). A real result, not a technical fault → it stays, and isn't re-run.
- **Mean SLAM ATE, 10 seeds (static / dynamic, cm):** A 4.13 / 10.31 · B 33.71 / 17.29 · C 40.79 / 43.94 (dynamic: 9 seeds) ·
  D 5.58 / 11.30 · E 44.26 / 43.42. A vs. D: lower ATE for D in 3 of 10 seeds in each world, lower RPE in 9 and 8 of 10 (O8).
- **Next:** redo Condition 6, seed 7 (`run_seeds.sh 7 7`, ~4 min) → 4.2 ✅, then the statistics (5.1).

### Session 13 — 2026-12-15
- **All 100 official runs done (4.2 ✅)** (Level 2 78 %). With Level 1 complete (0.3 moved into the report) → **87 %**. The last one, Condition 6, seed 7, was redone
  (`run_seeds.sh 7 7`, 4 min) and scored: ATE 19.96 cm, all 9960 true poses.
- **Check of the full set:** 100 `metrics.json` + 100 rows in `results.csv`, all from `cae2b47`, coverage 100 %, one noisy
  bag per world and seed (20 different bags). One failure flag (Condition 5, seed 8, largest error 2.40 m) — kept.
- **Final means, 10 seeds (SLAM ATE static / dynamic, cm):** A 4.13 / 10.31 · B 33.71 / 17.29 · C 40.79 / 41.55 ·
  D 5.58 / 11.30 · E 44.26 / 43.42.
- **Camera frames:** in 11 of the 12 C/E runs of seeds 1–3 visual odometry processed fewer frames (1521–2748 of 3019) than
  usual (~2980), because the laptop was busier. No run lost tracking for more than 4 frames, and over the 40 C/E runs
  there is no visible link between frames and ATE (Questions O7). To mention in the report.
- **PR #25 merged** (the 100 runs + Project Log 12-11 to 12-15).
- **0.3 dropped as a separate task** → Level 1 complete. The strengths and limits of lidar, IMU and camera go into the report (5.2).
- **Statistics + plots (5.1 ✅)** → Level 2 89 %, overall **93 %**. New script `Code/evaluation/analyze_seeds.py`, results in
  [`results/seeds1-10/summary.md`](../results/seeds1-10/summary.md). Main findings (SLAM ATE, paired by seed, Holm-corrected):
  - **A vs. B:** wheels help lidar SLAM, significant in both worlds. B loses ~34 cm in one spot of the first leg, where only 0–3 of 360
    lidar beams show progress along the corridor.
  - **A vs. D:** the EKF cuts the odometry error from 58 to 18 cm and SLAM's heading error from 0.92 to 0.38° (both significant), but the SLAM
    ATE is not better (D lower in 3 of 10 seeds per world, not significant). The IMU corrects rotation; what is left is distance error.
  - **B vs. C:** lidar better than camera in the dynamic world (significant); static not significant in ATE, but the map is.
  - **C vs. E:** no measurable effect of the IMU on camera SLAM.
  - **Static vs. dynamic:** A and D get ~6 cm worse (significant), the camera configs show no change we could measure.
- **Next:** the written analysis (5.2). First decide whether the report needs a demo recording (Other tracked items).

### Session 14 — 2026-12-16
- PR #26 (statistics, 5.1) merged.
- **Written analysis (5.2) started:** it goes straight into the final report, written by the team. Level 2 94 %, overall **97 %**.
- **Our A vs. D result matches the literature:** Merrick and Nandikolla (2026, reference [1] of the proposal) also find that an EKF improves the odometry
  a lot (61–75 % less error; ours 69 %) without a proportional gain after SLAM, on recorded data from a real robot.
- **Found while checking the camera results (Questions O9):** distant posters flicker in the simulated camera images. C and E may be somewhat worse than with
  clean images. Reported as a limit; nothing was re-run.
- **Camera error explained:** it comes from heading drift that grows along the route (C static: 1° after leg 1, 15° at the end), and in the dynamic world the
  camera is misled for ~10 s when a moving obstacle fills part of the image (~113 s). New table "Error along the route" in `tables.md`.
- **Level 3 started (evening):** 6.5 forfeited; 6.1, 6.2 and 6.4 built and tested; no official runs yet.
  - **Config F (6.1):** our EKF takes the camera's motion (visual odometry) as a third input, then slam_toolbox as in D. The camera confuses small
    turns with small sidesteps (correlation −0.9); only after the filter was told so did the camera help clearly.
  - **Two new worlds (6.2):** the lab with the 3 obstacles wandering at random, and a 20 m × 2 m corridor (35 m there and back). Rehearsal recordings
    are fine: obstacles within 2.5 cm of their planned paths and never closer than 0.76 m to the robot (centre to centre).
  - **Noise sweep (6.4):** every noise value × 0.5, 2 and 4 for A and D; ×1 = the official runs.
  - One command per part: `Code/pipeline/run_level3.sh fusion | worlds | sweep`.
- **Official Level 3 recordings done** (night to 2026-12-17, code `d51debe`): random world 199.2 s, obstacles within 2.5 cm of their planned paths;
  corridor 288.8 s. Both routes finished, checksums in `Code/pipeline/datasets_level3.yaml`.
- **Owners:** 6.1 and 6.4 move to Michael.
- **The 180 Level 3 runs are done** (2026-12-17, finished 16:11, code `7d9b4ad`): all scored; 2 have the failure flag, both in the corridor (error > 2 m at some
  point). Statistics, figures and findings: [`results/level3/summary.md`](../results/level3/summary.md). Noise sweep: **no crossover found** up to ×4.
- **Next:** the final report (due 2026-12-18): results, Level 3 section, conclusion.

### Session 15 — 2026-12-18
- **Level 3 merged (PR #27):** Config F, the random world, the corridor, the noise sweep and their 180 runs.
- Level 2 additions, no run or score changed: table "Error along the route" in [`tables.md`](../results/seeds1-10/analysis/tables.md) and the poster
  flicker as a limit in [`summary.md`](../results/seeds1-10/summary.md).
- Figures 3–7 for the final report at column width: `Code/evaluation/report_figures.py` → `Deliverables/Report Figures/`.
- **The technical part is finished.** Open: the final report (5.2), written by the team and added to the repo by hand when it's done.
