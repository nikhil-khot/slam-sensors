# Questions — EECE 5550 "Sensors in SLAM"

What this project is trying to find out: the questions from the [proposal](../Deliverables/EECE5550%20Project%20Proposal.docx.pdf),
the ones coming up in the next stages, and new ones we notice along the way. Each one says **how** we'll answer it
(which configs / conditions, which score, which stage) and **what we know so far**. Words: [`Terms.md`](Terms.md) ·
stages: [`Stages.md`](Stages.md) · status: [`Progress.md`](Progress.md).

Status: ⬜ open · 🟡 partly answered · ✅ answered · **Last updated:** 2026-12-05

Conditions (proposal Table I): A 1/2 · B 3/4 · C 5/6 · D 7/8 · E 9/10 · F 11/12 (static / dynamic world).

---

## 1. The main question (proposal Sec. II)

> **How effectively do different sensors support SLAM for a mobile robot — and does fusing them work better than
> using them on their own, especially around moving obstacles?**

Answered by Level 2: conditions 1–10 × 10 noise seeds, every run scored at the odometry level and the SLAM level
(ATE, RPE, map accuracy, ghost obstacles, failure rate), reported as mean ± std with significance tests (Stage 5).

### What outcome we study, and why 10 seeds

- **Per run** (one condition × one seed): the five scores — ATE, RPE, map accuracy, ghost obstacles (dynamic world),
  failure yes/no. One row per run in [`results/results.csv`](../results/results.csv).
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
  for the test, and 10 conditions × 10 seeds = 100 runs × ~3.5 min ≈ 6 h, split across the three laptops (100 seeds
  would be ~60 h).
- **Seed 0** (the clean bag, no added noise) is for building and checking each config — not part of the final numbers.
- Figures (Stage 5.1): bar charts of mean ± std per condition, error over time along the route, map overlays.

## 2. Core questions (Level 2)

| # | Question | How we answer it | Status — what we know so far |
|---|---|---|---|
| C1 | **Lidar alone vs. camera alone** — which gives the better trajectory and map? | B vs. C (conditions 3 vs. 5, 4 vs. 6): ATE, RPE, map accuracy | ⬜ needs lidar odometry (3.3) and RTAB-Map (3.4) |
| C2 | Does **wheel odometry** help lidar SLAM, compared with lidar alone? | A vs. B (1 vs. 3, 2 vs. 4) | ⬜ A done on the clean bag (seed 0): SLAM ATE **2.05 cm** static, **2.87 cm** dynamic; B comes with 3.3 |
| C3 | Does **EKF fusion of wheel odometry + IMU** improve lidar SLAM over raw wheel odometry? | D vs. A (7 vs. 1, 8 vs. 2), on noisy data (seeds 1–10). Also at the odometry level: EKF output vs. raw `/odom` | 🟡 Odometry level, noisy static seeds 1–5: raw `/odom` ATE 82.4 cm → EKF **15.3 cm** (2026-12-05). SLAM on the clean bag: D is *worse* than A (2.92 vs. 2.05 cm static, 4.80 vs. 2.87 dynamic) — O4. The answer comes from seeds 1–10 (Stage 4) |
| C4 | Does the **IMU help camera SLAM**? | E vs. C (9 vs. 5, 10 vs. 6) | ⬜ needs 3.2 + 3.4 |
| C5 | **What does the IMU contribute?** (the proposal asks for a written analysis) | D − A and E − C, per world; which error it reduces (heading drift in turns?) | ⬜ Stage 5 |
| C6 | **How much do moving obstacles hurt each configuration?** | Each config static vs. dynamic (odd vs. even condition): ATE/RPE increase, **ghost obstacles**, failures | 🟡 Config A, clean bag: ATE 2.05 → **2.87 cm**, worst moment 3.78 → 9.14 cm, ghost obstacles visible at all 3 obstacles (O3). Other configs + seeds 1–10: Stage 4 |
| C7 | Are the differences **real or noise**? | 10 seeds per condition; paired tests on the same seeds (Stage 5) — see *What outcome we study* above | ⬜ |

## 3. Extra-credit questions (Level 3, only after Stage 4)

| # | Question | How we answer it | Status |
|---|---|---|---|
| X1 | Does **full fusion** (lidar + EKF of wheel, IMU and camera visual odometry) beat lidar + wheel + IMU? | F vs. D (11 vs. 7, 12 vs. 8) | ⬜ |
| X2 | How do the configs cope with **obstacles moving randomly** and with a **long corridor** (few features along the way)? | New bag(s), Config A + D re-run (6.2) | ⬜ |
| X3 | Can an **ultrasonic sensor** detect close obstacles the others miss? | Added to the robot, evaluated separately from localization (6.3) | ⬜ |
| X4 | **At what noise level does fusion start to matter?** | Noise ×0.5, ×1, ×2, ×4 for A vs. D: where the ATE curves cross (6.4) | ⬜ |
| X5 | Do **realistic walking people** hurt SLAM more than simple moving cylinders? | The lidar (13 cm high) sees two moving legs instead of one solid cylinder; the camera sees a whole moving person. Third bag with animated people on the same route, Config A + D (+ C) re-run, compared with the cylinder world: ATE, ghost cells (6.5) | ⬜ |

## 4. Questions coming up in the next stages (design decisions)

| # | Question | Where it gets decided | Status |
|---|---|---|---|
| D1 | What noise is **realistic**: how much wheel slip, which Gaussian noise levels, how big an IMU bias? | Noise model, Stage 3.1 (Nikhil) — values need a source (datasheets / papers) | 🟡 Model in `Code/noise_injection/README.md`, every value with its source (Implementation Proposal, stock TurtleBot3 simulation, LDS-01 datasheet). Open: slip direction and lidar σ (1 cm vs. the datasheet's ±5 % beyond 0.5 m) |
| D2 | How do we build the **true map** to score map accuracy against? | Stage 3.5: from `lab_layout.py` (the world's single source), at the lidar's height (13 cm) | ⬜ |
| D3 | How do we count **unknown cells** (never seen) in map accuracy — as missing, or ignore them? | Stage 3.5 — see O1: the lidar map always has some unknown cells inside the room | ⬜ |
| D4 | What exactly is a **ghost obstacle**? | Stage 3.5: cells marked solid in the SLAM map that are free in the true map, in the dynamic world | ⬜ |
| D5 | When does a run count as a **failure**? | Stage 3.5: an ATE or map threshold, fixed before the 100 runs | ⬜ |
| D6 | Do all three machines give the **same numbers** from the same bag + seed? | Cross-machine check, Stage 4.1 | 🟡 same machine: yes (O2). Mac vs. reference laptop: identical noisy bag (seed 1), Condition 7 identical, Condition 8 within 0.02 cm (O5) |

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
- **Seen:** Condition 2 (Config A, dynamic world, seed 0; [`results/A/dynamic/s0/rviz.png`](../results/A/dynamic/s0/rviz.png))
  vs. Condition 1 (static): SLAM ATE **2.87 cm** vs. 2.05 cm, worst moment **9.14 cm** vs. 3.78 cm, drift (RPE)
  1.40 vs. 1.18 cm/m. Wheel odometry alone is the same in both worlds (3.78 cm) — the wheels don't see the obstacles,
  so the whole difference comes from the lidar side of SLAM.
- **In the map:** three clusters of black "obstacle" cells where the cylinders moved — above the bench (Cart N), at the
  bench's west end (Walker W) and south of the route (Walker S). These are **ghost obstacles**: cells left marked solid
  after the obstacle moved on (or only partly cleared).
- **So far:** one run, no added noise. Moving obstacles raise the error by ~40 % and the worst moment ~2.4×, but SLAM
  still stays within 10 cm of the truth.
- **Still open:** where along the route the 9.14 cm happens (near which obstacle?); counting ghost cells against the true
  map (D4, task 3.5); whether the fused configs (D, E) suffer less (C6).

### O4 — 2026-12-05 — The EKF makes the odometry better, so why is Config D's SLAM worse than Config A's on the clean bags? 🟡
- **Seen (seed 0, no added noise; Nikhil's runs, reproduced on the reference laptop):**

  | | Config A | Config D |
  |---|---|---|
  | Odometry fed to SLAM, ATE | 3.78 cm (raw wheels) | **1.75 cm** (EKF) |
  | SLAM ATE, static (Conditions 1 / 7) | **2.05 cm** | 2.92 cm |
  | SLAM ATE, dynamic (Conditions 2 / 8) | **2.87 cm** | 4.80 cm |
  | SLAM drift (RPE), static / dynamic | 1.18 / 1.40 cm/m | **0.79** / 3.17 cm/m |

- With the EKF, SLAM ends up **worse than its own odometry input** (2.92 vs. 1.75 cm). With raw wheels, SLAM improves
  on its input (2.05 vs. 3.78 cm).
- **So far:** on clean data the odometry is already good, so the result is limited by slam_toolbox's scan matching
  (5 cm map cells), not by the odometry. The dynamic run also lost 11 scans (vs. 2) — moving obstacles disturb scan
  matching more when SLAM leans on it.
- **Still open:** the real comparison is on the noisy seeds 1–10 (raw odometry ATE ~80 cm, EKF ~15 cm, Stage 4);
  whether slam_toolbox's trust in odometry vs. scan matching (`distance_variance_penalty`, `angle_variance_penalty`)
  explains it; where along the route Condition 8's error and the 11 lost scans happen.

### O5 — 2026-12-05 — Do the noisy bags and Config D come out the same on every machine? 🟡
- **Noisy bags:** static seed 1 made on the Mac VM (ARM) and on the reference laptop (x86) → **byte-identical**
  (SHA-256 `1cbda838…`). Same seed → same noise everywhere, as designed (one random generator per sensor).
- **Config D, seed 0:** Condition 7 identical on both machines (ATE 2.92 cm, RPE 0.79 cm/m, 995 poses); Condition 8
  4.78 vs. 4.80 cm (RPE 3.17 on both) — the dynamic run differs very slightly between machines.
- **Still open:** the formal cross-machine check (D6, task 4.1: Conditions 1 + 7, seed 1); why Condition 8 differs by
  0.02 cm (the lost scans in O4?).

<!-- New observation template:
### O<n> — <YYYY-MM-DD> — <question> ⬜/🟡/✅
- **Seen:**
- **What we checked:**
- **So far:**
- **Still open:**
-->
