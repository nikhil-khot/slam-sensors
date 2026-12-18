# Questions — EECE 5550 "Sensors in SLAM"

What this project is trying to find out: the questions from the [proposal](../Deliverables/EECE5550%20Project%20Proposal.docx.pdf),
the ones coming up in the next stages, and new ones we notice along the way. Each one says **how** we'll answer it
(which configs / conditions, which score, which stage) and **what we know so far**. Words: [`Terms.md`](Terms.md) ·
stages: [`Stages.md`](Stages.md) · status: [`Progress.md`](Progress.md).

Status: ⬜ open · 🟡 partly answered · ✅ answered · **Last updated:** 2026-12-16

Conditions (proposal Table I): A 1/2 · B 3/4 · C 5/6 · D 7/8 · E 9/10 · F 11/12 (static / dynamic world).

---

## 1. The main question (proposal Sec. II)

> **How effectively do different sensors support SLAM for a mobile robot — and does fusing them work better than
> using them on their own, especially around moving obstacles?**

Answered by Level 2: conditions 1–10 × 10 noise seeds, every run scored at the odometry level and the SLAM level
(ATE, RPE, map accuracy, ghost obstacles, failure rate), reported as mean ± std with significance tests (Stage 5).

### What outcome we study, and why 10 seeds

- **Per run** (one condition × one seed): the five scores — ATE, RPE, map accuracy, ghost obstacles (dynamic world),
  failure yes/no. One row per run in [`results/seed0/results.csv`](../results/seed0/results.csv).
- **Why seeds:** from Stage 3.1 every run gets realistic sensor errors (wheel slip, Gaussian noise, IMU bias) drawn from
  a random generator. One draw can be lucky or unlucky, so one run per condition could make a config look better or
  worse by chance. **10 seeds = 10 different, repeatable draws** (same seed → identical noise on every machine).
  The seed is the only randomness: slam_toolbox gives the same result for the same input on every replay.
- **Per condition:** **mean ± std over seeds 1–10** for each score (the proposal's Table II) — how good a config is,
  and how much it varies with the noise.
- **Per comparison** (C1–C6 below, e.g. D vs. A): the **same 10 seeds** go through both configs, so we compare them
  seed by seed — the difference per seed, its average (% better or worse), and a **paired test** (t-test or Wilcoxon)
  for whether it's bigger than chance. Outcome: *better*, *no real difference*, or *worse*, for each question.
- **Why 10 and not more:** the uncertainty of an average shrinks with √n; 10 gives a usable mean ± std and enough pairs
  for the test, and 10 conditions × 10 seeds = 100 runs × ~3.5 min ≈ 6 h, all on the reference laptop (2026-12-10; first planned to be split across the
  three laptops; 100 seeds would be ~60 h).
- **Seed 0** (the clean bag, no added noise) is for building and checking each config — not part of the final numbers.
- Figures (Stage 5.1): bar charts of mean ± std per condition, error over time along the route, map overlays.

## 2. Core questions (Level 2)

**Final answers (100 runs, seeds 1–10, 2026-12-15):** [`summary.md`](../results/seeds1-10/summary.md). SLAM ATE, paired by seed, p-values Holm-corrected.

Seed-0 results for every condition, with findings per question: [`results/seed0/summary_s0.md`](../results/seed0/summary_s0.md) (preliminary: no added noise, one run per condition).

| # | Question | How we answer it | Status — what we know so far |
|---|---|---|---|
| C1 | **Lidar alone vs. camera alone** — which gives the better trajectory and map? | B vs. C (conditions 3 vs. 5, 4 vs. 6): ATE, RPE, map accuracy | ✅ **Lidar, clearly in the dynamic world:** B 17.3 vs. C 41.5 cm (p = 0.039). Static 33.7 vs. 40.8 cm: not significant, because B loses its distance in one corridor-like spot (C2). Map and heading are better with the lidar in both worlds (significant). *Earlier (seed 0 and first looks):* Seed 0: B 14.4 / 12.8 cm (whole route) vs. C 17.0 / 5.2 cm — but C covered only 80 % / 30 % of the route because of a replay bug (O6, fixed 2026-12-06). **Official re-run with the fix: C 32.2 / 46.6 cm, whole route** → on the clean bag the lidar (B) is 2–4× more accurate than the camera (C). C varies run to run (O7), but not by enough to change this **Maps (2026-12-10, 3.5):** B 7.2 / 6.7 cm mean error, 72 / 80 % of its cells on a true surface vs. C 14.5 / 27.2 cm, 47 / 32 % — the lidar map is better too ([`summary_s0.md`](../results/seed0/summary_s0.md)) |
| C2 | Does **wheel odometry** help lidar SLAM, compared with lidar alone? | A vs. B (1 vs. 3, 2 vs. 4) | ✅ **Yes, a lot:** A 4.1 / 10.3 vs. B 33.7 / 17.3 cm, significant in both worlds (p = 0.025, 0.039). B loses ~34 cm at one spot of the first leg where only 0–3 of 360 beams show progress along the corridor; the wheels measure that distance. *Earlier (seed 0 and first looks):* Clean bag (seed 0): **yes, a lot** — A 2.05 / 2.87 cm vs. B (lidar only, rf2o) **14.4 / 12.8 cm** static / dynamic; drift 1.18 / 1.40 vs. 2.98 / 11.5 cm/m. rf2o's odometry alone: 47.8 / 94.6 cm vs. the wheels' 3.78 cm. The noisy seeds (Stage 4) decide, since there the wheels slip too |
| C3 | Does **EKF fusion of wheel odometry + IMU** improve lidar SLAM over raw wheel odometry? | D vs. A (7 vs. 1, 8 vs. 2), on noisy data (seeds 1–10). Also at the odometry level: EKF output vs. raw `/odom` | ✅ **Odometry and heading yes, SLAM position no:** odometry ATE 58.4 → 18.0 cm (p = 0.047), SLAM heading error 0.92 → 0.38° (p = 0.025), but SLAM ATE A 4.1 / 10.3 vs. D 5.6 / 11.3 cm, not significant (p = 0.92, 1.0). *Earlier (seed 0 and first looks):* Odometry level, noisy static seeds 1–5: raw `/odom` ATE 82.4 cm → EKF **15.3 cm** (2026-12-05). SLAM on the clean bag: D is *worse* than A (2.92 vs. 2.05 cm static, 4.94 vs. 2.87 dynamic) — O4. The answer comes from seeds 1–10 (Stage 4) **Seed-1 rehearsal (2026-12-11, not official):** D 2.36 / 10.57 cm vs. A 4.28 / 14.96 cm — D ahead on noisy data (O8) |
| C4 | Does the **IMU help camera SLAM**? | E vs. C (9 vs. 5, 10 vs. 6) | ✅ **No effect we could measure:** C 40.8 / 41.5 vs. E 44.3 / 43.4 cm, no metric significant. The spread of C and E (O7) would hide an effect below ~10 cm. *Earlier (seed 0 and first looks):* Seed 0 (2026-12-05/06): E is *worse* than C (81 vs. 17 cm static, 4.7 m vs. 5 cm dynamic), but only because the camera odometry fails in the turns: C then stops (part of the route scored), E carries on with the IMU and drifts (O6). That was a replay bug (O6, fixed 2026-12-06). With the fix: official runs E 71.6 / 48.5 cm vs. C 32.2 / 46.6 cm — but a rehearsal had E 18.9 vs. C 41.9 cm static. **One run per condition can't answer it**: E static alone gave 19, 45 and 72 cm (O7). Needs several runs per condition or the noisy seeds (Stage 4) **Official runs (decided 2026-12-11):** E uses `robot_localization` (the standard ROS EKF), not our custom EKF — so C4 is answered for a standard EKF |
| C5 | **What does the IMU contribute?** (the proposal asks for a written analysis) | D − A and E − C, per world; which error it reduces (heading drift in turns?) | ✅ **Heading.** With the lidar, rotation drift drops from 1.15 to 0.20 °/m (static) and 1.19 to 0.27 °/m (dynamic), better in all 20 pairs. It can't correct distance, which is what remains after SLAM's scan matching, so the position doesn't improve. With the camera: no measurable effect. |
| C6 | **How much do moving obstacles hurt each configuration?** | Each config static vs. dynamic (odd vs. even condition): ATE/RPE increase, **ghost obstacles**, failures | ✅ **A and D get ~6 cm worse** (A 4.1 → 10.3, D 5.6 → 11.3 cm, significant). **B gets better in ATE** (33.7 → 17.3, significant), probably because the moving obstacles give the lidar something to hold on to in the corridor spot, but its drift more than doubles. C and E: no change we could measure. Ghost cells 222–232 for every lidar config. Failures: 1 of 100 (C static, seed 8). *Earlier (seed 0 and first looks):* Config A, clean bag: ATE 2.05 → **2.87 cm**, worst moment 3.78 → 9.14 cm, ghost obstacles visible at all 3 obstacles (O3). Config D: 2.92 → **4.94 cm** (O4). Config B: 14.4 → 12.8 cm, but the worst moment 20 → 48 cm and drift 3.0 → 11.5 cm/m (the moving cylinders disturb the scan-to-scan odometry most). C (official, 2026-12-06): 32.2 → 46.6 cm; E 71.6 → 48.5 cm — within E's run-to-run spread (O7), so no conclusion for the camera configs from one run. Seeds 1–10: Stage 4 **Ghost cells (2026-12-10, 3.5):** A 228, B 227, D 235 in the dynamic world (≈ 0.57 m² each), 0 static — the same whatever the odometry; C 4, E 8, but their maps show only 23–38 % of the room |
| C7 | Are the differences **real or noise**? | 10 seeds per condition; paired tests on the same seeds (Stage 5) — see *What outcome we study* above | ✅ **Tested:** Wilcoxon signed-rank, paired by seed, Holm-corrected per metric. Real: A vs. B, B vs. C (dynamic), static vs. dynamic for A, B, D, and D's better odometry and heading. Not shown: A vs. D in ATE, C vs. E. All tests: [`tables.md`](../results/seeds1-10/analysis/tables.md). |

## 3. Extra-credit questions (Level 3, only after Stage 4)

| # | Question | How we answer it | Status |
|---|---|---|---|
| X1 | Does **full fusion** (lidar + EKF of wheel, IMU and camera visual odometry) beat lidar + wheel + IMU? | F vs. D (11 vs. 7, 12 vs. 8) | ✅ **Only before SLAM:** odometry ATE 18.0 → 10.6 / 10.0 cm (significant); SLAM ATE 5.6 vs. 5.9 cm static, 11.3 vs. 9.8 cm dynamic (not significant). Details: [`summary.md`](../results/level3/summary.md) |
| X2 | How do the configs cope with **obstacles moving randomly** and with a **long corridor** (few features along the way)? | New bag(s), Config A + D re-run (6.2) | ✅ **Random motion:** no harder than circles (A 7.9, D 8.0 cm). **Corridor:** SLAM breaks down along its plain part (A 91, D 92 cm), worse than the EKF's odometry alone (50 cm) |
| X4 | **At what noise level does fusion start to matter?** | Noise ×0.5, ×1, ×2, ×4 for A vs. D: where the ATE curves cross (6.4) | ✅ **For the SLAM position at no level up to ×4** (no significant difference anywhere). For heading: from ×1 up in both worlds, about 60 % less error |
| X5 | *(forfeited 2026-12-16, won't be answered)* Do **realistic walking people** hurt SLAM more than simple moving cylinders? | The lidar (13 cm high) sees two moving legs instead of one solid cylinder; the camera sees a whole moving person. Third bag with animated people on the same route, Config A + D (+ C) re-run, compared with the cylinder world: ATE, ghost cells (6.5) | ⬜ |

## 4. Questions coming up in the next stages (design decisions)

| # | Question | Where it gets decided | Status |
|---|---|---|---|
| D1 | What noise is **realistic**: how much wheel slip, which Gaussian noise levels, how big an IMU bias? | Noise model, Stage 3.1 (Nikhil) — values need a source (datasheets / papers) | ✅ Model in `Code/noise_injection/README.md`, every value with its source (Implementation Proposal, stock TurtleBot3 simulation, LDS-01 datasheet). **Decided 2026-12-11:** slip direction and lidar σ kept as they are (1 cm vs. the datasheet's ±5 % beyond 0.5 m), reported as limitations; stronger noise = the noise sweep (6.4) |
| D2 | How do we build the **true map** to score map accuracy against? | Stage 3.5: from `lab_layout.py` (the world's single source), at the lidar's height (13 cm) | ⬜ |
| D3 | How do we count **unknown cells** (never seen) in map accuracy — as missing, or ignore them? | Stage 3.5 — see O1: the lidar map always has some unknown cells inside the room | ⬜ |
| D4 | What exactly is a **ghost obstacle**? | Stage 3.5: cells marked solid in the SLAM map that are free in the true map, in the dynamic world | ✅ **Decided 2026-12-10 (3.5, `map_metrics.py`):** an occupied cell inside the area a moving obstacle covers (its circle path + body radius + 10 cm) and more than 10 cm from any real surface. Counted in both worlds: in the static world it shows map error near those areas, not ghosts (B: 13 cells). Seed 0, dynamic: A 228, B 227, D 235 cells (≈ 0.57 m²), C 4, E 8 (O3, C6) |
| D5 | When does a run count as a **failure**? | Stage 3.5: an ATE or map threshold, fixed before the 100 runs | ✅ **Decided 2026-12-10 (3.5, `map_metrics.py`): failed = SLAM's poses cover < 95 % of the true path, or SLAM is ever > 2 m off.** All 10 official seed-0 runs pass (worst E static, 1.45 m); the four broken camera runs from before the fix all fail. Earlier: O6: a run can fail by **stopping** (C: no SLAM pose after the camera loses track, yet the run is scored on what's left) or by **drifting** (E: whole route, metres off) → needs a coverage check *and* an error threshold |
| D6 | Do all three machines give the **same numbers** from the same bag + seed? | Cross-machine check, Stage 4.1 | ✅ **Not needed any more (2026-12-10):** all 100 runs on the reference laptop; the freeze lets anyone re-run a result. What we have: same machine: yes (O2). Mac vs. reference laptop: identical noisy bag (seed 1), Condition 7 identical; Condition 8: 4.78 (Mac) vs. 4.80 / 4.94 cm (reference laptop, before / after the replay fix) — O5. **C and E differ even on one machine** (RTAB-Map timing, O7) → 4.1 checks A and D only |

## 5. Questions from what we noticed

### O1 — 2026-12-02 — Why are there unknown (dark grey) patches right next to the path in the lidar map? Does the sensor's position matter? 🟡
- **Seen:** Condition 1's map (RViz2 replay) has small dark-grey patches **beside the route, always on the inside of the loop**
  (the robot's left, since it drives counter-clockwise) — never on the outside, by the walls.
- **What we checked:**
  - **Not the robot blocking its own lidar.** In the first 500 scans (100 s) no beam is blocked all the time. The lidar
    sits on top of the robot and sees all 360°.
  - **It's the 3.5 m range plus the room's layout.** On the robot's right, the walls are within 3.5 m, so almost every
    beam hits something (0–5 % without a return). On its left the loop's open middle is wider than 3.5 m, so 26–47 % of
    beams get no return (and 55–65 % straight ahead and behind, along the long sides of the route).
  - **slam_toolbox skips beams with no return when it clears free space.** So it marks a cell "empty" only if a beam
    that *did* hit something passed through it. The lidar's 1° beam spacing and slam_toolbox adding a scan to the map
    only every 0.2 m leave gaps between those beams, near the robot.
- **So far:** caused by the sensor's **range and resolution** and the room, not by where the lidar is mounted. The mounting
  position and height are the same in every configuration, so they're not something this project compares. Height does
  decide *what* the lidar can see: only things at 13 cm.
- **Still open:** how much this lowers map accuracy (D3); whether the camera configs (60° view, only what's in front) leave
  more unknown cells than the lidar ones (C1).

### O2 — 2026-12-02 — Does the replay speed or the day change the result? ✅
- Condition 1 gave **identical** numbers (ATE 2.05 cm, 995 poses) at 0.5×, 1× and 2× playback, and on two different days.
- **Why:** slam_toolbox's sync mode processes every scan, however fast the bag plays. So runs now play at 1× (~3.5 min).
- Across machines: still to check (D6, Stage 4.1).

### O3 — 2026-12-03 — How much do the moving obstacles hurt Config A, and what do they leave in the map? 🟡
- **Seen:** Condition 2 (Config A, dynamic world, seed 0; [`results/seed0/A/dynamic/s0/rviz.png`](../results/seed0/A/dynamic/s0/rviz.png))
  vs. Condition 1 (static): SLAM ATE **2.87 cm** vs. 2.05 cm, worst moment **9.14 cm** vs. 3.78 cm, drift (RPE)
  1.40 vs. 1.18 cm/m. Wheel odometry alone is the same in both worlds (3.78 cm) — the wheels don't see the obstacles,
  so the whole difference comes from the lidar side of SLAM.
- **In the map:** three clusters of black "obstacle" cells where the cylinders moved — above the bench (Cart N), at the
  bench's west end (Walker W) and south of the route (Walker S). These are **ghost obstacles**: cells left marked solid
  after the obstacle moved on (or only partly cleared).
- **So far:** one run, no added noise. Moving obstacles raise the error by ~40 % and the worst moment ~2.4×, but SLAM
  still stays within 10 cm of the truth.
- **Counted (2026-12-10, task 3.5):** **228 ghost cells** (≈ 0.57 m²) inside the three areas where the cylinders circle,
  0 in the static world (`results/seed0/A/dynamic/s0/map_check.png`). D (lidar + EKF) leaves the same amount (235), so the
  better odometry doesn't clear them.
- **Still open:** where along the route the 9.14 cm happens (near which obstacle?); whether the noisy seeds change it (C6).

### O4 — 2026-12-05 — The EKF makes the odometry better, so why is Config D's SLAM worse than Config A's on the clean bags? 🟡
- **Seen (seed 0, no added noise; official runs on the reference laptop, 2026-12-05 — Condition 7 the same on Nikhil's Mac):**

  | | Config A | Config D |
  |---|---|---|
  | Odometry fed to SLAM, ATE | 3.78 cm (raw wheels) | **1.75 cm** (EKF) |
  | SLAM ATE, static (Conditions 1 / 7) | **2.05 cm** | 2.92 cm |
  | SLAM ATE, dynamic (Conditions 2 / 8) | **2.87 cm** | 4.94 cm |
  | SLAM drift (RPE), static / dynamic | 1.18 / 1.40 cm/m | **0.79** / 3.47 cm/m |

- With the EKF, SLAM ends up **worse than its own odometry input** (2.92 vs. 1.75 cm). With raw wheels, SLAM improves
  on its input (2.05 vs. 3.78 cm).
- **So far:** on clean data the odometry is already good, so the result is limited by slam_toolbox's scan matching
  (5 cm map cells), not by the odometry. In the dynamic world D's drift (RPE) is 2.5× Config A's — moving obstacles
  disturb scan matching more when SLAM leans on it.
- **Still open:** the real comparison is on the noisy seeds 1–10 (raw odometry ATE ~80 cm, EKF ~15 cm, Stage 4);
  whether slam_toolbox's trust in odometry vs. scan matching (`distance_variance_penalty`, `angle_variance_penalty`)
  explains it; where along the route Condition 8's error happens.

### O5 — 2026-12-05 — Do the noisy bags and Config D come out the same on every machine? 🟡
- **Noisy bags:** static seed 1 made on the Mac VM (ARM) and on the reference laptop (x86) → **byte-identical**
  (SHA-256 `1cbda838…`). Same seed → same noise everywhere, as designed (one random generator per sensor).
- **Config D, seed 0:** Condition 7 identical on both machines (ATE 2.92 cm, RPE 0.79 cm/m, 995 poses); Condition 8
  4.78 vs. 4.80 cm (RPE 3.17 on both) — the dynamic run differs very slightly between machines.
- **Still open:** why Condition 8 differs by 0.02 cm. (The formal cross-machine check was cut from 4.1 on 2026-12-10:
  all 100 runs on one machine, D6.)
- **Official run (2026-12-05, reference laptop, after the replay fix):** Condition 7 identical again (2.92 cm). Condition 8
  **4.94 cm**, RPE 3.47 cm/m, 2 scans without a map pose — vs. 4.80 cm, 3.17 cm/m, 11 scans in the test run on the same
  laptop that day. The code changed between the two (the player waits 5 s instead of 1 s before playing; Configs C + E
  merged into `replay.launch.py`), so it's open whether the change or run-to-run variation makes the difference.
- **To check:** run Condition 8 twice more at the same commit. If the numbers differ, the dynamic D runs are not exactly
  repeatable, and 4.1 must allow for that.

### O6 — 2026-12-06 — Why do the camera configs (C, E) lose their way, and why does the score not show it? ✅
- **Seen (seed 0, reference laptop, after the `rtabmap.yaml` fix):**

  | Condition | Route with a SLAM pose | SLAM ATE | Drift (RPE) | Where it goes wrong |
  |---|---|---|---|---|
  | 5 (C static) | 18.1 of 22.5 m | 17.0 cm | 6.4 cm/m | camera odometry lost in the 3rd turn (157 s), never back |
  | 6 (C dynamic) | 6.8 of 22.5 m | 5.2 cm | 10.3 cm/m | lost in the 1st turn (60 s), never back |
  | 9 (E static) | whole route | 81.3 cm | 40.5 cm/m | > 0.5 m off from 152 s, > 1 m after the 3rd turn |
  | 10 (E dynamic) | whole route | **4.67 m** | 98 cm/m | > 0.5 m off from 72 s (after the 1st turn), 9.8 m at the end |

- **What we checked:** the route turns on the spot at each corner (3 turns, 29°/s; the robot doesn't move forward). Both
  of C's losses happen during a turn. RTAB-Map's camera odometry is set to never restart once lost
  (`Odom/ResetCountdown: "0"`), so C gets no new pose for the rest of the bag. In E the EKF keeps going on the IMU alone,
  so E has a pose everywhere but drifts away from the truth.
- **So far:**
  - The score gate (every ground-truth pose recorded + a map saved) passes all four runs. A run can fail by
    **stopping** (C: scored only on the part before the loss, so the ATE even looks *better*: 5.2 cm on 30 % of the
    route) or by **drifting** (E). Task 3.5 needs a coverage check (`path_length_m` in `results.csv` already shows it)
    *and* an error threshold (D5). **Built 2026-12-10 (`map_metrics.py`):** < 95 % covered or > 2 m off = failed;
    all four runs in the table above fail, all ten official runs pass.
  - C vs. E (C4) can't be answered yet: the camera odometry has to keep track through the turns first (3.4).
- **Answered (2026-12-06, task 3.4): a replay bug, not the camera.** The bags hold every frame (3019 at 15 Hz), but
  RTAB-Map subscribed to the camera *best effort*, and DDS dropped ~80 % of the 1–2 MB images: its odometry saw only
  ~2–3 frames per second, i.e. 10–15° of turn between two frames → too few matches → lost. Fix `54004e1`: reliable
  delivery, input queues, exact RGB–depth pairing → every frame arrives (test: 881 of ~900 processed, 3 lost; before
  142, 113 lost). Headless rehearsal with the fix: **all four conditions track the whole route** (C 41.9 / 54.2 cm,
  E 18.9 / 48.8 cm static / dynamic). The table above is the buggy first run. **Official runs with the fix** (2026-12-06,
  `54004e1`): whole route in all four — SLAM ATE C 32.2 / 46.6 cm, E 71.6 / 48.5 cm (static / dynamic).
- **Still valid:** the score gate passed runs that stopped or drifted → task 3.5 still needs the coverage check and an
  error threshold (D5).

### O7 — 2026-12-06 — Why do C and E give a different score every time they run, when A, B and D repeat exactly? 🟡
- **Seen:** same code, same bag, same machine: Condition 9 (E static) **45.4 cm** (test, headless), **18.9 cm** an hour
  later (headless), **71.6 cm** (official run, with RViz2); Condition 5 (C static) 41.4 / 41.9 / 32.2 cm; Condition 10
  48.8 / 48.5 cm. The spread of one condition (E static: 19–72 cm) is bigger than the gap between C and E. Every re-run of A, B or D so far was identical (O2; two B runs
  even byte-identical).
- **Why:** slam_toolbox (A, B, D) runs in sync mode — every scan, in order, one at a time; its odometry inputs (bag
  `/odom`, the EKF in timestamp order, rf2o on every scan) are just as orderly. RTAB-Map (C, E) runs on live timing:
  its mapping step wakes once a second and takes the newest frame, in E it pairs each frame with the EKF message
  closest in time, its matching uses random sampling (RANSAC), and one loop closure accepted or rejected re-shapes the
  whole path. RViz2 doesn't cause it (it only takes CPU, which shifts the timing a little).
- **What the freeze does and doesn't do:** the `v1.0-runs` freeze locks the code and package versions — A, B, D then
  repeat exactly; C and E still vary from run to run, frozen or not.
- **How we treat it (decision 2026-12-06, see Progress → Key decisions):**
  - The committed run is the official result. C/E runs are **never re-run to get a better number** (that would be
    picking the best run).
  - C/E are run again only if their code changes (the new runs replace the old, as on 2026-12-06 after the camera fix),
    or on purpose to **measure the spread** — those extra runs are stored separately and don't replace the official one.
  - Stage 4: C and E run once per seed like every config; their spread over the seeds includes this run-to-run
    variation — report it.
  - The repeat check (4.1) uses Conditions 1 + 7 (A, D) — unaffected.
- **Official runs (2026-12-15):** how many of the 3019 camera frames visual odometry processed depends on how busy the laptop
  is. Seeds 1–3: 1521–2959 frames (median update 27–89 ms per frame); seeds 4–10: ~2980 in 24 of 28 runs (23–28 ms),
  2485–2810 in the other 4. Only 2–4 frames per run were lost. Over all 40 C/E runs, frames and ATE aren't visibly
  linked (Spearman 0.13, p = 0.41) — that doesn't prove there is no effect. A, B and D aren't affected (sync mode).
- **Still open:** how big the spread is (run seed 0 of C and E 3–5 times); whether `Rtabmap/DetectionRate 0` (process
  every frame instead of one per second) makes them (nearly) repeatable — to test after the presentation, and only
  before the freeze, since it changes the code.


### O8 — 2026-12-11 — First look at noisy data (seed 1, rehearsal): does fusion start to pay off? ✅
- **Seen:** a rehearsal of `run_seeds.sh` for seed 1 (all 10 conditions, reference laptop, uncommitted code — **not
  official**; the official seed-1 runs come after the freeze):

  | Config | SLAM ATE static / dynamic (cm) | Seed 0 (clean) | Its odometry alone, static (cm) |
  |---|---|---|---|
  | A (lidar + wheels) | 4.28 / 14.96 | 2.05 / 2.87 | 90.7 (wheels) |
  | B (lidar only) | 37.26 / 23.90 | 14.4 / 12.8 | 53.0 (rf2o) |
  | C (camera only) | 21.30 / 65.54 | 32.2 / 46.6 | 15.9 |
  | D (lidar + EKF) | **2.36 / 10.57** | 2.92 / 4.94 | 26.4 (our EKF) |
  | E (camera + EKF) | 22.15 / 37.42 | 71.6 / 48.5 | 14.6 |

- **So far:** with noisy wheels, **D beats A** in both worlds (2.36 vs. 4.28 cm static, 10.6 vs. 15.0 cm dynamic) — the
  opposite of seed 0 (O4), where the clean wheels were already good enough. The noisy wheels alone drift 90.7 cm; our
  EKF (wheels + IMU) cuts that to 26.4 cm, and SLAM's scan matching does the rest. The dynamic world costs every lidar
  config more on noisy data (A 2.87 → 15.0 cm). No run failed; ghost cells as on seed 0 (A 226, B 225, D 239).
- **Update — official seeds 1–3 (2026-12-11):** SLAM ATE A vs. D (cm):

  | Seed | Static A / D | Dynamic A / D |
  |---|---|---|
  | 1 | 4.28 / **2.36** | 14.95 / **10.57** |
  | 2 | **2.87** / 3.80 | 9.93 / **6.20** |
  | 3 | **3.89** / 7.45 | **12.71** / 13.57 |
  | Mean | **3.68** / 4.54 | 12.53 / **10.11** |

  Seed 1 was the friendliest seed for D. Over 3 seeds D wins 1 of 3 static and 2 of 3 dynamic — so "D beats A in both
  worlds" doesn't hold so far; at most a small edge for D in the dynamic world. The rehearsal numbers for seed 1 were
  reproduced exactly by the official run for A, B and D. C and E were not (C dynamic: 65.5 cm in the rehearsal, 18.3 cm
  official, same bag) — the run-to-run variation of O7.
- **Update — official seeds 1–6 (2026-12-13):** SLAM ATE A vs. D (cm), seeds 4–6 added:

  | Seed | Static A / D | Dynamic A / D |
  |---|---|---|
  | 4 | 6.57 / **6.46** | **11.45** / 11.91 |
  | 5 | **4.31** / 8.75 | **4.31** / 9.33 |
  | 6 | **4.98** / 5.18 | **9.56** / 13.54 |
  | Mean, seeds 1–6 | **4.48** / 5.67 | **10.49** / 10.85 |

  D now has the lower ATE in only 2 of 6 seeds in each world, and the dynamic edge seen after 3 seeds is gone. Our EKF
  still cuts the drift of the odometry alone a lot (mean 75.2 → 15.1 cm), but so far that doesn't reach SLAM's ATE. **RPE
  is lower for D in all 6 seeds in both worlds** (mean static 2.27 → 1.55, dynamic 3.44 → 2.94 cm/m): the motion over
  each metre is more accurate, the overall position isn't. Why the two disagree isn't known yet.
- **Update — all 10 official seeds of A and D (2026-12-13):** SLAM ATE A vs. D (cm), seeds 7–10 added:

  | Seed | Static A / D | Dynamic A / D |
  |---|---|---|
  | 7 | **4.77** / 4.92 | **5.74** / 7.28 |
  | 8 | 3.45 / **2.49** | **10.89** / 15.21 |
  | 9 | **3.65** / 8.26 | **10.08** / 12.77 |
  | 10 | **2.54** / 6.18 | 13.49 / **12.61** |
  | Mean, seeds 1–10 | **4.13** / 5.58 | **10.31** / 11.30 |

  D has the lower ATE in 3 of 10 seeds in each world; the lower RPE in 9 of 10 (static, mean 2.18 → 1.57 cm/m) and 8 of 10
  (dynamic, 3.40 → 2.98 cm/m). Odometry alone: 58.4 → 18.0 cm. So in our setup the EKF improves the odometry and the
  local accuracy, but not the overall position.
- **Answer (5.1, 2026-12-15):** the EKF pays off in the odometry and the heading, not in the SLAM position. The ATE difference between A
  and D isn't significant (p = 0.92 static, 1.0 dynamic after the Holm correction).
- **Why better odometry doesn't give a better ATE:** the IMU measures rotation, and D's heading is indeed better in all 20 pairs (0.92 → 0.38°
  static). But SLAM's scan matching already keeps A's heading within about 1°. What remains is distance error, and there the EKF has only the same wheels: at the
  end of the first leg the odometry is 4.2 cm short for A and 3.7 cm for D. In the dynamic world SLAM ends that leg 10.6 (A) and 11.6 cm (D)
  short, more than its own odometry, so that part comes from the scan matching. Details: [`summary.md`](../results/seeds1-10/summary.md), finding 2.

### O9 — 2026-12-16 — Do the simulated camera images make the camera configs look worse than they should? 🟡
- **Seen:** in the official recordings, parts of distant posters vanish for single frames, also in the static world (e.g. at 113.06, 113.12 and 113.39 s).
- **Cause (likely):** the posters hang 2 mm in front of the walls; from far away the renderer can't tell which of the two is in front.
- **What we checked:** [`poster_flicker.py`](../Code/evaluation/poster_flicker.py) on both official bags, ~2,000 poster views each. Views that miss more than a fifth of the
  poster: 0 % below 3 m, 2 % at 3–4 m, about 15 % from 4 m on, 24–28 % from 7 m on.
- **So far:** posters are the camera's main source of features, so C and E may be somewhat worse than with clean images. The lidar isn't affected (posters stand only 7 mm out from the wall).
  Comparisons within the camera (C vs. E) use the same images. Reported as a limit of the lidar vs. camera comparison (C1).
- **Still open:** how much it matters. Test: record the static world again with posters 2 cm in front of the walls and run C several times on both recordings.

<!-- New observation template:
### O<n> — <YYYY-MM-DD> — <question> ⬜/🟡/✅
- **Seen:**
- **What we checked:**
- **So far:**
- **Still open:**
-->
