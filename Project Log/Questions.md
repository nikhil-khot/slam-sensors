# Questions — EECE 5550 "Sensors in SLAM"

What this project is trying to find out: the questions from the [proposal](../Deliverables/EECE5550%20Project%20Proposal.docx.pdf),
the ones coming up in the next stages, and new ones we notice along the way. Each one says **how** we'll answer it
(which configs / conditions, which score, which stage) and **what we know so far**. Words: [`Terms.md`](Terms.md) ·
stages: [`Stages.md`](Stages.md) · status: [`Progress.md`](Progress.md).

Status: ⬜ open · 🟡 partly answered · ✅ answered · **Last updated:** 2026-12-02

Conditions (proposal Table I): A 1/2 · B 3/4 · C 5/6 · D 7/8 · E 9/10 · F 11/12 (static / dynamic world).

---

## 1. The main question (proposal Sec. II)

> **How effectively do different sensors support SLAM for a mobile robot — and does fusing them work better than
> using them on their own, especially around moving obstacles?**

Answered by Level 2: conditions 1–10 × 10 noise seeds, every run scored at the odometry level and the SLAM level
(ATE, RPE, map accuracy, ghost obstacles, failure rate), reported as mean ± std with significance tests (Stage 5).

## 2. Core questions (Level 2)

| # | Question | How we answer it | Status — what we know so far |
|---|---|---|---|
| C1 | **Lidar alone vs. camera alone** — which gives the better trajectory and map? | B vs. C (conditions 3 vs. 5, 4 vs. 6): ATE, RPE, map accuracy | ⬜ needs lidar odometry (3.3) and RTAB-Map (3.4) |
| C2 | Does **wheel odometry** help lidar SLAM, compared with lidar alone? | A vs. B (1 vs. 3, 2 vs. 4) | ⬜ A done for the static world, clean data: SLAM ATE **2.05 cm**; B comes with 3.3 |
| C3 | Does **EKF fusion of wheel odometry + IMU** improve lidar SLAM over raw wheel odometry? | D vs. A (7 vs. 1, 8 vs. 2), on noisy data (seeds 1–10). Also at the odometry level: EKF output vs. raw `/odom` | ⬜ needs noise injection (3.1) and the EKF (3.2). On the clean bag (seed 0), wheel odometry alone is already 3.78 cm |
| C4 | Does the **IMU help camera SLAM**? | E vs. C (9 vs. 5, 10 vs. 6) | ⬜ needs 3.2 + 3.4 |
| C5 | **What does the IMU contribute?** (the proposal asks for a written analysis) | D − A and E − C, per world; which error it reduces (heading drift in turns?) | ⬜ Stage 5 |
| C6 | **How much do moving obstacles hurt each configuration?** | Each config static vs. dynamic (odd vs. even condition): ATE/RPE increase, **ghost obstacles**, failures | ⬜ dynamic bag recorded (3 obstacles circling near the route); runs in Stage 4 |
| C7 | Are the differences **real or noise**? | 10 seeds per condition; paired tests on the same seeds (Stage 5) | ⬜ |

## 3. Extra-credit questions (Level 3, only after Stage 4)

| # | Question | How we answer it | Status |
|---|---|---|---|
| X1 | Does **full fusion** (lidar + EKF of wheel, IMU and camera visual odometry) beat lidar + wheel + IMU? | F vs. D (11 vs. 7, 12 vs. 8) | ⬜ |
| X2 | How do the configs cope with **obstacles moving randomly** and with a **long corridor** (few features along the way)? | New bag(s), Config A + D re-run (6.2) | ⬜ |
| X3 | Can an **ultrasonic sensor** detect close obstacles the others miss? | Added to the robot, evaluated separately from localization (6.3) | ⬜ |
| X4 | **At what noise level does fusion start to matter?** | Noise ×0.5, ×1, ×2, ×4 for A vs. D: where the ATE curves cross (6.4) | ⬜ |

## 4. Questions coming up in the next stages (design decisions)

| # | Question | Where it gets decided | Status |
|---|---|---|---|
| D1 | What noise is **realistic**: how much wheel slip, which Gaussian noise levels, how big an IMU bias? | Noise model, Stage 3.1 (Nikhil) — values need a source (datasheets / papers) | ⬜ |
| D2 | How do we build the **true map** to score map accuracy against? | Stage 3.5: from `lab_layout.py` (the world's single source), at the lidar's height (13 cm) | ⬜ |
| D3 | How do we count **unknown cells** (never seen) in map accuracy — as missing, or ignore them? | Stage 3.5 — see O1: the lidar map always has some unknown cells inside the room | ⬜ |
| D4 | What exactly is a **ghost obstacle**? | Stage 3.5: cells marked solid in the SLAM map that are free in the true map, in the dynamic world | ⬜ |
| D5 | When does a run count as a **failure**? | Stage 3.5: an ATE or map threshold, fixed before the 100 runs | ⬜ |
| D6 | Do all three machines give the **same numbers** from the same bag + seed? | Cross-machine check, Stage 4.1 | 🟡 same machine: yes (O2) |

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

<!-- New observation template:
### O<n> — <YYYY-MM-DD> — <question> ⬜/🟡/✅
- **Seen:**
- **What we checked:**
- **So far:**
- **Still open:**
-->
