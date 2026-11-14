# COURSE_CONTEXT — Robotics

> Living summary of this course. Keep it short and current — it exists so any AI (or person) can re-orient in under a minute. Update it as a proposed change whenever something meaningful shifts.

## Snapshot

- **Course:** Intelligent Mobile Robots (0135343), formerly titled Intelligent Mobile Robots
- **Version:** v2 (semester 20252)
- **Status:** stable (materials complete, migrating to hub)
- **Last meaningful update:** 2026-06-17

## Purpose & audience

For AI and Data Science undergraduates with Python and ML experience but no robotics background. The course uses a data-first, project-based approach: students progressively build a fully autonomous warehouse robot by integrating perception, localization, mapping, planning, and control.

## Structure

The course follows a progressive "Sense-Plan-Act" architecture across four project blocks:

| Block | Focus | Lectures | Labs |
|-------|-------|----------|------|
| 1 — Perception | Intro, sensors | Lecture 1 | Lab 1 |
| 2 — Localization & Mapping | Kalman filter, LiDAR, grids | Lectures 2–3 | Labs 3–4 |
| 3 — Planning | A*, RRT | Lecture 4 | Lab 5 |
| 4 — Control | PID, Pure Pursuit | Lecture 5 | Lab 6 |
| Final | Full integration | — | Final Project |

Each lab builds one layer of the autonomous pipeline. The final project wires all layers together.

## Current focus

Migrating existing Moodle materials to the `zuj-robotics` GitHub repository and MkDocs site structure. All lectures, labs, exam materials, and the final project are complete and have been delivered in semester 20252.

## Open questions

- Should PPTX lectures be converted to Markdown for the site, or served as downloadable files?
- Should the video (Robotics-01.mp4, 17 MB) be hosted on the site or linked from an external source?
- What fills the slot freed by the computer vision lecture (2026/27)?

## Decisions

- (2026-06-17) — Course materials migrated from Moodle export to organized directory structure.
- (2026-06-17) — Repository structure: `lectures/`, `labs/lab-NN-topic/`, `assessments/`, `project/`, `resources/`.
- (2026-06-17) — Lab READMEs serve as the primary lab handouts (already in Markdown).
- (2026-06-17) — Assessment model: 60% PBL (labs + final project), 40% final exam.
- (2026-10-26) — Computer vision lecture dropped: students take it in Computer Vision (0135326), and no lab, project stage or exam question used it. Localization becomes Lecture 2; lectures renumber 1–5. The CV deck stays in `lectures/` but is no longer listed. Lab numbers are unchanged (there is still no Lab 2).
- (2026-10-26) — Lecture 2 (localization) rebuilt around one storyline: uncertainty → belief → motion alone (odometry drives the predict step as the control input) → sensing alone (GPS, the update step) → a first idea that fails (the gated reset) → weighing by uncertainty (the Kalman gain) → the Kalman filter → 2D with matrices. 1D and 2D worked examples match interactive module 2. The slides mention that some books treat odometry as a velocity measurement instead.
- (2026-10-27) — The gated reset and the fusion are taught on one scenario everywhere: a 60 m straight aisle, odometry over-reading by 0.1 m/s (≈ 6 m drift), GPS σ = 3 m at 1 Hz, errors averaged over 20 runs. Lecture 2 slides 7–12, module 2 sections 3 and 7, and Lab 3 Activity 3 share it (odometry ≈ 3.5 m, GPS ≈ 3 m, any gate ≈ 3 m, Kalman ≈ 1 m with K settling at 0.17). Activity 3 was rewritten: PyBullet now runs 24 physics steps per 0.1 s step (the old version ran one 1/240 s step, so the robot barely moved), and it compares odometry, GPS, the gated reset and the Kalman filter with odometry in predict.
- (2026-10-27) — Lab 3 Activity 2 rebuilt to follow module 2 section 5: state [x, y], odometry displacement as u (F = B = I), GPS (H = I) or a wall sensor (H = [1, 0]). Part A prints the lecture's 2D example matrix by matrix; Part B runs it on R2D2 driving an L-shaped path whose first leg is along [1, 0.5], with Q stretched along the direction of travel. The GUI turns off on Colab. `check_my_lab.py` references removed from Labs 1 and 3 (neither lab ships one; Lab 6 does and keeps it).
- (2026-10-26) — Planned: a new Lecture 3, Motion Models (velocity and odometry models, the banana-shaped uncertainty, the EKF idea), with its own lab; mapping, planning and control move to Lectures 4–6. Not built yet. Lab numbers stay as they are until then.
- (2026-11-14) — Course name everywhere is now the formal one, Intelligent Mobile Robots (0135343); the week 1 lecture keeps its title, Introduction to Robotics. Interactive module 3, "Map the Warehouse", added on the course site for Lecture 3 + Lab 4. It uses Lab 4's numbers (log-odds +0.85/−0.4, clamp ±5, free < 0.4, occupied > 0.6, 0.1 m cells on a 12 m grid); Lecture 3's slides use +1/−1, ±10 and 0.3/0.7 as their example, which the module mentions.

## Conventions

- **Branch flow:** `main` → `develop` → `feature/[task]`
- **File naming:** Labs as `lab-NN-topic/`, lectures by descriptive name
- **Tone:** Academic but accessible; explain the "why" behind the "what"
- **Code:** Extensive comments explaining concepts; educational clarity over brevity
- **Student-facing materials:** Avoid mentioning specific week numbers; use "Block N" or "Lab N"
- **Learning outcomes:** Every lecture/lab maps to program learning outcomes (MK1, MK2, MS1, MS2, MC1, MC2, MT1)
- **Tools:** Python 3.11, Anaconda, PyBullet, NumPy, Matplotlib, OpenCV
- **Simulation:** PyBullet with Husky and R2D2 robot models in warehouse environment
