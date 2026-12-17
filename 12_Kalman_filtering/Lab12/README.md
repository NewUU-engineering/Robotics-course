# Lab 12 — Extended Kalman filter for the robot course (digits 9 1)

Assignment: [12_Kalman_filtering/README.md](../README.md). The robot drives **9** and **1** as seven-segment digits on the marker
grid and fuses encoders (predict) and the gyro heading (update) in the EKF of README section 2. Chosen interventions: **T2** (with
T2b) and **T4**, driven on the robot. T1, T3 and T5 are replayed on the baseline logs.

| File | What |
|---|---|
| `lab12_visual_explanation.pdf` | the presentation: filter, program, runs, results, answers to the questions |
| `Lab12_kalman_filter.ipynb` | analysis of the robot logs: calibration, baseline, T1–T5, digit table, tape comparison, answers |
| **`Trajectory_Kalman_filter_91.qrs`** | **the program**: the course's [`Trajectory_Kalman_filter.qrs`](../Trajectory_Kalman_filter.qrs) with small edits |
| `Trajectory_Kalman_filter_91_sim.qrs` | same program for the 2D model (r = 2.8 cm, B = 15.4 cm) |
| `kalman_filter.qrs`, `kalman_filter_sim.qrs` | first, longer version; it recorded the logs below |
| `kf_replay.py` | offline replay of a log: odometry-only / gyro-only / EKF routes, innovation ±2·sqrt(S), P22, K |
| `kf_cal.txt`, `kf_base*.txt`, `kf_t2_*.txt`, `kf_t4_*.txt` | robot logs, 2026-12-17 |
| `extra_runs/` | two drives that were repeated (see "Repeated drives") |
| `sim_logs/` | 2D-model logs and the simulator's true pose (`*_truth.csv`); `SIM = True` in the notebook |

## Results on the robot

Loop period 60 ms (median), never longer than 139 ms. Calibration check (motors off, 60 s): the gyro heading moved at most 0.08°,
drift −0.03 °/min. `kf_replay.py` reproduces all seven drives to 1e-13.

Target F = (120, 100) cm; x ahead of A, y to its left. "Lag" is the largest difference between the EKF heading and the gyro heading.

| Run | innovations inside ±2·sqrt(S) | lag | EKF end (cm) | tape end (cm) | EKF to tape | tape to F |
|---|---|---|---|---|---|---|
| baseline 1 | 98.2 % | 1.9° | 123.9, 101.7 | 120, 107 | 6.6 cm | 7.0 cm |
| baseline 2 | 98.1 % | 1.6° | 121.4, 103.3 | 116, 106 | 6.1 cm | 7.2 cm |
| T2, k2 = 5e-7 | **0.9 %** | **9.0°** | 124.2, 103.0 | 117, 109 | 9.4 cm | 9.5 cm |
| T2, k2 = 5e-5 | 96.3 % | 1.7° | 121.3, 104.1 | 112, 107 (uncertain) | 9.7 cm | 10.6 cm |
| T2b, k2 = 5e-3 | 100 % | 0.2° | 122.1, 104.0 | 117, 111 | 8.7 cm | 11.4 cm |
| T4, k2 = 5e-7, hand turn 51° | 48.4 % (1 % in the stop) | **43.9°** | 120.0, 102.6 | 123, 120 | **17.7 cm** | 20.2 cm |
| T4, q = 4e-4, hand turn 37° | 98.7 % (91 % in the stop) | 1.0° | 122.1, 102.3 | 120, 104 | **2.7 cm** | 4.0 cm |

One sentence per run:

- **Baseline:** the filter is consistent and keeps the heading within 2° of the gyro although the odometry heading slips by up to 12°.
- **T2, 5e-7:** it trusts the wrong wheel radius, lags the gyro and does not know it. **5e-5:** the lag is gone and the bound is right.
  **T2b, 5e-3:** it follows the gyro completely, the bound is too wide, and the heading is not noisier on this quiet gyro.
- **T4, 5e-7:** travel-scaled Q is zero at rest, so the hand turn is rejected as noise and the robot misses F by 20 cm while believing it
  is 2.6 cm away. **q = 4e-4:** the turn is followed at once. On the same 51° log, replayed with q = 4e-4, the end estimate improves from
  17.7 to 3.8 cm from the tape, so the unequal hand turns are not the reason.

Replays on the baseline logs:

| Replay | Result |
|---|---|
| T1, 10° wrong start heading | P22_0 = 3e-2: gone after 1 step. P22_0 = 1e-6: 14 steps (1.1 s), 1.3 cm position error stays |
| T3, gyro bias +0.5 °/s, calibration off | 40 °/min for all three R (0.5 °/s plus the robot's own 0.169 °/s); 30 °/min with b0 removed |
| T5, 20 s without gyro | heading σ 0.2° → 6.2°; real error 9.5° / 1.9° (run 1 / 2); removed by the first update, K = 0.96 |

**Limits.** One drive per setting and one tape reading per drive; the end heading was not measured. All drives end 1–3° to the left of
the estimate, most likely from aiming the robot at the start, so the tape does not separate the T2 runs and does not show the EKF
beating odometry in the baseline (run 2: odometry alone 2.7 cm from the tape, EKF 6.1 cm). T4 is the run where the tape decides.

Answers to the five questions: last section of the notebook and the PDF.

## The program

`Trajectory_Kalman_filter_91.qrs` keeps the blocks, names and steering law of the original. Changes:

| Block | Change | Why |
|---|---|---|
| filter settings | `P22, k2, q, N2, SB2, R_const, theta0, bias_on, extra_bias, pause_node` | README sections 3 and 5: a test changes only variables |
| **new:** loop, sum, timer | average the gyro for 2 s at rest | bias calibration |
| start values | `r`, `B` of the real robot, `r_r` for the right wheel, 9 points in `X_ref`, `Y_ref` | digits 9 and 1; T2 sets `r_r = 0.0441` |
| gyro angle | `gyroscope[2] - bias`, time counted from the start | calibration, growing R |
| odometry | `theta_r * r_r`, `theta_l * r` | T2 |
| Kalman filter | `Q` from the wheel travel, `R` from the time, the `Qs` terms | README section 2 |
| inner loop | only `distance > threshold` | the angle test ended a leg as soon as the robot faced the point |
| outer loop | `i < 9` | nine points |
| next point, control, motors | `pause_end`, `go * control` | 5 s stop with the filter running (T4) |
| control, write to file | nine log columns, written once after the drive | a write inside the loop once blocked it for 2.1 s |
| **new:** motors off | before the end | README section 5, rule 6 |

Settings per run: baseline as in the file; T2 `r_r = 0.0441` with `k2` = 5e-7, 5e-5, 5e-3; T4 `pause_node = 4` (E) with `k2 = 5e-7`,
or `k2 = 0, q = 4e-4`. The route is typed in as points; another ID needs other `X_ref`, `Y_ref`.

**Tested** in the 2D model (both digits complete) and with the seven robot logs: fed with the logged encoders and gyro it gives the same
x, y, course, P22 and innov as the first version at every step (difference below 1e-13). It has not driven on the real robot yet.

## First version (recorded the logs)

One `init` block holds everything a run changes (README section 5, rule 4):

| Variable | Meaning | Baseline |
|---|---|---|
| `ID` | last two digits of the ID → route | 91 |
| `QMODE`, `k2`, `q` | Q: travel-scaled `k²·(\|d_r\|+\|d_l\|)/B²` (0) or constant `q` per step (1) | 0, 5e-5 m |
| `RMODE`, `N2`, `SB2`, `Rc` | R: growing `N²·t + σb²·t²` (1) or constant `Rc` (0) | 1, 3e-8, 7.6e-7 |
| `P22_0`, `theta0` | initial heading variance (rad²) and estimate (deg) | 3e-4, 0 |
| `BIAS_ON`, `extra_bias` | subtract the calibrated b0; artificial bias (deg/s) | 1, 0 |
| `PAUSE` | route index where the robot waits 5 s (−1 = never) | −1 |
| `RF` | right wheel radius factor (T2: wrong motion model) | 1 |
| `TEST` | 1 = calibration check: motors off, 60 s | 0 |

Flow: **setup** → **gyro calibration** (`T_CAL = 2 s` at rest, b0 = mean rate) → header line → **loop**:
`step` (gyro heading `z`, encoders, EKF predict) → `upd` (EKF update with `z`) → `ctrl` (waypoint `k`, turn then drive)
→ motors → **finish** (motors off, write the log, `sync`).

- **Route from the ID.** `RT` holds a node path for each digit (Euler paths over the lit segments; 3 and 4 retrace one
  segment). Nodes A–F of a cell are (0,0) (0.5,0) (0.5,0.5) (0,0.5) (0,1) (0.5,1) m; cell 2 is shifted by 0.7 m.
  For 91: A → B → C → F → E → D → C (the 9), diagonal to B of cell 2, B → C → F (the 1); 9 waypoints, 4.8 m.
- **Waypoint reached:** within 5 cm and less than 1 cm left along the course, or passed by more than 5 cm.
- **EKF.** Only the third column of P is kept (H = [0 0 1]), exactly the README equations; F and G at the old course.
- **Log** `kf_log.txt`: `theta_l, theta_r, gyro, t, x, y, course, P22, innov, S, K, k, pL, pR, z` (encoder degrees,
  mdeg/s, ms, m, rad). The header `# ID= … b0= … r= …` carries every setting, so `kf_replay.py` needs nothing else. The log stays in
  memory and is written after the motors stop.

Real-robot constants as in Lab 11: r = 4.2 cm, B = 19.4 cm (Lab 9: fits the gyro), GS = +1, s = 0.0016. The motor polarity `PM`
differs between the course robots; it is +1 on the one used here. With the wrong sign the robot drives backwards.
The assignment lists the 2D-model geometry (2.8 / 15.4 cm); that is what `kalman_filter_sim.qrs` uses.

## Repeated drives

| File | What went wrong | Consequence |
|---|---|---|
| `extra_runs/kf_base2_stall.txt` | the log was written to flash every 200 passes; one write blocked the loop for 2.1 s while the motors ran | the robot drove blind past D; log now written after the run, baseline 2 repeated |
| `extra_runs/kf_t4_k2_5e-7_turn_at_C.txt` | the robot was turned at C while driving, not during the stop at E | T4 repeated |

## kf_replay.py

```
python kf_replay.py kf_base1.txt                             # replay as driven (prints the match with the robot)
python kf_replay.py kf_base1.txt --theta0 10 --r 7e-4 --p22 1e-6    # T1
python kf_replay.py kf_base1.txt --no-bias-cal --add-bias 500       # T3 (+0.5 deg/s)
python kf_replay.py kf_base1.txt --dropout 4 24                     # T5
python kf_replay.py kf_t4_k2_5e-7.txt --q 4e-4                      # T4 log with the other Q
python kf_replay.py kf_base1.txt --q 4e-4 --save base1_q            # PNGs instead of windows
```

Also `--k2 --n2 --sb2` (baseline-type Q and R), `--q0` (time-based floor added to Q, question 3), `--rf` (right-wheel factor),
`--inject T1 T2 DEG` (a hand turn added to the gyro, filter only), `--id`.
