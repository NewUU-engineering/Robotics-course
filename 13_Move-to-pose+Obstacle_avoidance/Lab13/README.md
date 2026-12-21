# Lab 13 — Move to pose, digits 9 1

Assignment: [../README.md](../README.md). The robot draws **9** and **1**. Every corner is a pose (point + heading). The program is the
course's [`Moving_to_pose.qrs`](../Moving_to_pose.qrs) with small edits: same blocks, names, odometry, Kalman filter and control law.

| File | What |
|---|---|
| **`Moving_to_pose_91.qrs`** | the program for the **real robot** |
| **`Moving_to_pose_91_sim.qrs`** | the same program for the 2D model (other values in block 3, marker to draw the digits) |
| `Lab13_move_to_pose.ipynb` | report: derivation, stability analysis, four gain sets, time constants, corners, Kalman plots (P, K, innovation ±2√S), real robot |
| `lab13_visual_explanation.pdf` | the program block by block, the theory in pictures, results, steps on the robot, questions |
| `sim_logs/` | logs of the 2D model (`*.txt`) and its true pose (`*_truth.csv`); `model_mtp_91_real*` is a computer model of the robot, **not a real drive** |

Questions for the defense: [`../../Defense/defense_booklet_weeks13-15.pdf`](../../Defense/defense_booklet_weeks13-15.pdf).

## Changes in the professor's program

| Block | Change | Why |
|---|---|---|
| **new:** loop, sum, timer, mean | gyro offset from 100 readings at rest (blocks from week 10) | an offset of 0.5 °/s turned the course by 20° in 43 s |
| start values | digits, robot values `r`, `B`, `gs`, `dir`, gains with names, `Theta_out` | task; a test changes one number in one block |
| gyro angle | `gs * (gyroscope[2] - g_gd)` | offset removed |
| distance and angles | two lines for `turn` | rotation still needed at the corner |
| inner loop | `(arrived == 0) or (abs(turn) > eps_th)` | reach the point, then finish the turn |
| **new:** If, turn on the spot | drive while the point is far, else turn | sharp corners |
| control | gains by name, steering limited to `u_max`, `k_beta = -20` | `30 * pose` is exactly on the limit of strong stability |
| log, write to file | collected in `str`, written once after the drive | a write inside the loop blocked it for 2.1 s in Lab 12 |
| motors | `dir * control`; **new:** motors off at the end | motor direction differs between the course robots |
| removed | unused spiral points | – |

## Run it on the robot

1. Mark the start and the corners: 0.6 m forward, 0.3 m to the left, 0.3 m to the right. Free space about 1.2 × 1.2 m.
2. Open `Moving_to_pose_91.qrs` in TRIK Studio, connect, switch to the real robot, start.
   The wheel axle stands on the start, the robot looks **up the stem of the 9**.
3. **Hands off** for the first 1–2 s (gyro offset).
4. It must drive **forward** and turn **left** at the first corner. Backward: `dir = -1`. Wrong side: `gs = -1`.
5. Let the program finish by itself, the log is written at the end. Measure the end point with a tape. Film the run.
6. Get the log and put it next to the notebook:
   `python trik-studio-skill/trik-studio/scripts/trik_robot.py --ip <ip> pull trajectory_data.txt mtp_91_real.txt`
7. Run the notebook. Section 9 reads `mtp_91_real.txt` and prints the results of the real drive.

More cases ("what happens → what to change") are in section 23 of the PDF. All settings are in one block, "start values".

## Results (TRIK 2D model)

| Gain set (motor %: k_ρ, k_α, k_β) | Eigenvalues (1/s) | Prediction | 2D model |
|---|---|---|---|
| A 100, 50, −20 | −0.27, −1.34, −0.14 | stable, 11° left at the point | 15.8 s, 11° |
| B 100, 50, 0 | −0.27, −1.48, **0** | heading not controlled, 52° left | 15.5 s, 52° |
| C 100, 2, −20 | −0.27, **+0.10 ± 0.42j** | unstable | point not reached |
| D 100, 50, −50 | −0.27, −1.01, −0.46 | stable, but not strongly stable | 17.2 s; second test: α up to 83° |

Time constants of set A: ρ 3.86 s (theory 3.72 s), β 7.37 s (theory 7.12 s).

| Corners of the "91" | RMS to the digits | largest distance | time |
|---|---|---|---|
| **turn on the spot** (used) | **0.7 cm** | 1.5 cm | 42.6 s |
| bisector heading | 3.2 cm | 6.6 cm | 38.2 s |
| outgoing heading | 5.2 cm | 14.8 cm | 46.1 s |

Kalman filter: K22 = 0.944 after a few passes, 2√S = 2.4°. The same filter on two real logs of Lab 12: 100 % and 99.8 % of the
innovations inside ±2√S.

## Still to do on the real robot

- [ ] drive, tape measurement, log `mtp_91_real.txt`, notebook run again
- [ ] video of the run

Submit to `CS413 - Robotics/Lab13`: both `.qrs`, the notebook, the PDF, the video.
