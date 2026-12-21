# Lab 14 — Pure pursuit, digits 9 1

Assignment: [../README.md](../README.md). The robot draws **9** and **1** without stopping: it looks 10 cm ahead on the path and drives
the arc to that point. The program is the course's [`Square_pure_pursuit.qrs`](../Square_pure_pursuit.qrs) with small edits: same
blocks, names, Kalman filter, lookahead search and arc.

| File | What |
|---|---|
| **`Square_pure_pursuit_91.qrs`** | the program for the **real robot** |
| **`Square_pure_pursuit_91_sim.qrs`** | the same program for the 2D model (other values in block 3) |
| `Lab14_pure_pursuit.ipynb` | report: `κ = 2 sin α / L_d`, eigenvalues, path and lookahead search, `L_d` sweep, comparison with go-to-goal and move to pose, Kalman plots, real robot, answers to the four questions |
| `lab14_visual_explanation.pdf` | the program block by block, the theory in pictures, results, steps on the robot, questions |
| `sim_logs/` | logs of the 2D model (`*.txt`) and its true pose (`*_truth.csv`); `model_pp_91_real*` is a computer model of the robot, **not a real drive** |

Questions for the defense: [`../../Defense/defense_booklet_weeks13-15.pdf`](../../Defense/defense_booklet_weeks13-15.pdf).

## Changes in the professor's program

| Block | Change | Why |
|---|---|---|
| **new:** loop, sum, timer, mean | gyro offset from 100 readings at rest (blocks from week 10) | an offset turns the course during the whole drive |
| start values | digits, `last_seg = 5`, robot values `r`, `B`, `gs`, `dir` | task, robot |
| start values | `Ld = 0.10` (was 0.15) | shorter weaves on slow motors, longer cuts the corners |
| start values | `K_pow = 1/(r·G)` = 150 (2D model 372) | then 0.12 m/s in the program is 0.12 m/s on the floor |
| gyro angle | `gs * (gyroscope[2] - g_gd)` | offset removed |
| arc and wheels (subprogram) | `dist_goal = Ld - (t2 - 1) * sqrt(qa)` | what is left of the last stroke; the distance to the last point may never get small |
| log, write to file | collected in `str`, written once after the drive | a write inside the loop blocked it for 2.1 s in Lab 12 |
| motors | `dir * control`; **new:** motors off at the end | motor direction differs between the course robots |
| removed | unused spiral points | – |

## Run it on the robot

1. Same marks as in Lab 13: start, 0.6 m forward, 0.3 m to the left, 0.3 m to the right.
2. Open `Square_pure_pursuit_91.qrs` in TRIK Studio, connect, switch to the real robot, start.
   The wheel axle stands on the start, the robot looks **up the stem of the 9**.
3. **Hands off** for the first 1–2 s (gyro offset).
4. It must drive **forward** and turn **left** shortly before the first corner. Backward: `dir = -1`. Circles: `gs = -1`.
5. Let the program finish by itself, the log is written at the end. Measure the end point with a tape. Film the run.
6. Get the log and put it next to the notebook:
   `python trik-studio-skill/trik-studio/scripts/trik_robot.py --ip <ip> pull trajectory_data.txt pp_91_real.txt`
7. Run the notebook. Section 7 reads `pp_91_real.txt`; write the tape measurement into `END_MEAS`.

Weaves: larger `Ld` or smaller `v_pp`. Cuts corners: smaller `Ld`. More cases are in section 18 of the PDF.

## Results

`L_d` sweep in the TRIK 2D model, and computed for the slow motors of the real robot (78 ms per pass, 0.25 s motor lag):

| L_d | corner cut, largest / mean | RMS to the digits | time | with slow motors: RMS, way driven |
|---|---|---|---|---|
| 3 cm | – | – | – | 2.6 cm, 6.0 m (**weaves**; the digits are 2.5 m) |
| 5 cm | 3.9 / 2.0 cm | 0.5 cm | 20.7 s | 1.1 cm, 2.6 m |
| **10 cm** | 5.6 / 3.5 cm | 1.0 cm | 19.7 s | 1.1 cm, 2.5 m |
| 15 cm | 8.6 / 4.6 cm | 1.8 cm | 19.1 s | 1.7 cm, 2.4 m |
| 25 cm | 16.4 / 7.5 cm | 4.1 cm | 17.8 s | 3.8 cm, 2.2 m (**cuts corners**) |

| Method (2D model) | corner, largest miss | RMS | largest distance | time |
|---|---|---|---|---|
| **pure pursuit**, L_d = 10 cm | 5.6 cm | 1.0 cm | 3.1 cm | **19.7 s** |
| go to goal (Lab 13, k_β = 0) | 0.7 cm | 1.5 cm | 3.0 cm | 34.9 s |
| move to pose, turn on the spot | 1.1 cm | **0.7 cm** | 1.5 cm | 42.6 s |
| move to pose, bisector heading | 0.6 cm | 3.2 cm | 6.6 cm | 38.2 s |

Kalman filter: K22 = 0.404 after a few passes. With the professor's `Q` and `R` the band ±2√S is ±40°: the gain is fine, the band says
nothing (section 16 of the PDF).

## Still to do on the real robot

- [ ] drive, tape measurement, log `pp_91_real.txt`, notebook run again
- [ ] video of the run

Submit to `CS413 - Robotics/Lab14`: both `.qrs`, the notebook, the PDF, the video.
