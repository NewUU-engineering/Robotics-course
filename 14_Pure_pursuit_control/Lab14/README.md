# Lab 14 — Pure pursuit with an EKF pose (digits 9 1)

| File | What |
|---|---|
| `lab14_real.qrs` | block program for the real robot; all settings in the first block `init` |
| `lab14_sim.qrs` | same program for the 2D model (r = 2.8 cm, B = 15.4 cm, G = 0.096, GS = −1, PM = +1) |
| `sim_logs/` | 2D-model logs written by the program (`*.txt`) and the simulator's true pose (`*_truth.csv`): `L_d` = 3, 6, 10, 15, 25 cm and go-to-goal |
| `Lab14_pure_pursuit.ipynb` | Colab analysis: `κ = 2 sin α / L_d`, damping `1/√2`, lookahead search, `L_d` sweep (2D model and a model with the real motor lag), pure pursuit vs go-to-goal vs move to pose, Kalman plots, real runs, answers to the questions |
| `lab14_visual_explanation.pdf` | step-by-step explanation of the program and the results |
| `scripts/make_programs.py` | builds both `.qrs` (reuses the calibration, sense and EKF blocks of Lab 13) |
| `scripts/run_sim_experiments.py` | runs every 2D-model experiment and refills `sim_logs/` |
| `scripts/make_notebook.py` | regenerates the notebook |

The defense booklet for weeks 13–14 (Kalman filter, move to pose, pure pursuit, questions on the code) is
`../../Defense/defense_booklet_weeks13-14.pdf`.

## The program

Lab 13's program (same calibration, sensing and EKF) with the move-to-pose law replaced by pure pursuit on the "91"
polyline:

```
start → init → remove log → "calibrating" → 10 s still: b0 (two-stage mean) → header → clear E3, E4
while hold < 15:
    sense:  course_g (gyro), wheel arcs d_l, d_r, ds, dth                         (Lab 13)
    ekf:    predict with odometry, update with the gyro course (new sample only)  (Lab 12/13)
    la:     circle (robot, LD) ∩ line of segment seg:  qa t² + qb t + qc = 0
            t2 = (−qb + √max(disc, 0)) / (2 qa),  lookahead = P_seg + t2·(P_seg+1 − P_seg)
    adv:    while t2 > 1 and seg < last_seg:  seg = seg + 1, recompute la         (loop of blocks)
    ctrl:   α = wrap(atan2(y_la − y, x_la − x) − θ),  κ = 2 sin α / LD
            v_R,L = V·(1 ± κ·B/2), both scaled so that max |v| ≤ VW;  power = v/(r·G) + DZ·sgn
            stop on the last segment at EPS_END from the end, or past its end (u_end ≥ 1)
    M3 = PM·pR, M4 = PM·pL;  every 100 passes write the log;  Timer 10 ms
motors off → write the rest → sync
```

No resampling of the path: the lookahead point is the exact crossing of the circle with the current segment, as in the
professor's program. The segment index only moves forward. On the last segment `t2 > 1` is allowed (the line is extended
past the end point), so the lookahead never collapses at the end.

**Settings (`init`):**

| Name | Value | Meaning |
|---|---|---|
| `LD` | 0.10 m | lookahead distance |
| `V` | 0.10 m/s | robot speed |
| `VW` | 0.14 m/s | largest wheel speed; at high curvature both wheels are scaled down together |
| `EPS_END` | 2 cm | stop distance at the end |
| `k2, n2, sb2, P22_0` | 5e-5 m, 3e-8, 7.6e-7, 3e-4 | EKF, Lab 12 baseline |
| `r, B, G, DZ` | 0.042 m, 0.194 m, 0.13, 10 % | geometry (Lab 10), motor gain and start-up boost (Lab 10/11 logs) |
| `GS, sgyr, PM` | +1, 0.0016, −1 | gyro sign and scale (Lab 9), motor polarity |
| `X_ref, Y_ref` | "91", m | `{0, 0.6, 0.6, 0.3, 0.3, 0, 0.6, 0.515}`, `{0, 0, 0.3, 0.3, 0, −0.3, −0.3, −0.215}` |

**Log `pp_log.txt`:** `t, ts, seg, encL, encR, gz, x, y, course, course_odom, course_g, P02, P12, P22, R, innov, S, newz,
K02, K12, K22, x_la, y_la, t2, alpha, kappa, cte, pL, pR`; header with every setting and the calibration.

## Running it on the robot

1. Same start as Lab 13: axle midpoint on the taped start point, **facing up the 9's stem**.
2. `LD = 0.10`. Upload and run, hands off for the 10 s calibration. Film it. Pull and rename:
   `python trik_robot.py --ip <ip> pull pp_log.txt .` → `pp_LD10.txt`. Tape-measure the end point.
3. Sweep (optional, for question 2 on the floor): `LD = 0.06` → `pp_LD06.txt`, `LD = 0.15` → `pp_LD15.txt`.
4. Colab: put the logs next to the notebook and Run all (section 7 reads every `pp_LD*.txt`; put the tape measurements
   in `END_MEAS`).

If the robot weaves on the straights: raise `LD` or lower `V`. If it stops at a corner (power below the dead zone on the
inner wheel): raise `DZ` by 2–3.

## Results (TRIK 2D model)

All runs are the block program in the TRIK 2D model (`scripts/run_sim_experiments.py`); the real-robot runs are still
to do. Corner miss = closest approach to the vertex while on the two segments that meet there.

**`L_d` sweep** (`V = 0.1 m/s`):

| L_d | corner miss max / mean | RMS cross-track | time | path | model of the real robot (80 ms, T_m 0.25 s): RMS, time |
|---|---|---|---|---|---|
| 3 cm | 1.8 / 1.2 cm | 0.24 cm | 30.6 s | 2.55 m | 0.83 cm, 44.8 s — weaves, curls at the 135° corners |
| 6 cm | 3.5 / 2.4 cm | 0.60 cm | 28.8 s | 2.48 m | 0.97 cm, 33.7 s — slight weaving |
| **10 cm** | 6.0 / 4.0 cm | 1.12 cm | 26.7 s | 2.39 m | 1.30 cm, 30.1 s — smooth |
| 15 cm | 9.4 / 6.0 cm | 1.86 cm | 24.1 s | 2.24 m | 1.92 cm, 27.4 s |
| 25 cm | 24.9 / 11.7 cm | 3.12 cm | 18.9 s | 1.82 m | 3.01 cm, 23.2 s — the 9's loop rounded off, the 1's flag skipped |

**Three controllers on the "91"** (same EKF and robot):

| Controller | corner miss max | RMS cross-track | max off-path | time |
|---|---|---|---|---|
| pure pursuit, L_d = 10 cm | 6.0 cm | 1.1 cm | 3.2 cm | **26.7 s** |
| go-to-goal (Lab 13 program, k_β = 0) | 4.2 cm | 1.4 cm | 3.2 cm | 55.3 s |
| move to pose, turn in place (Lab 13) | **2.0 cm** | **0.5 cm** | 1.9 cm | 63.6 s |
| move to pose, outgoing heading (Lab 13) | 0.7 cm | 7.5 cm | 20.6 cm | 62.4 s |

**Kalman filter:** estimate within 0.4 cm of the true pose; 100 % of the innovations inside ±2√S (ideal gyro in the 2D
model).

## Questions

1. **`κ = 2 sin α / L_d`.** The arc tangent to the heading through the lookahead point: the chord `L_d` subtends `2α`
   at the centre, so `L_d/2 = R sin α`.
2. **Damping `1/√2`.** On a straight path: `ë + (2v/L_d) ė + (2v²/L_d²) e = 0`, so `ω_n = √2·v/L_d`,
   `ζ = 1/√2` for any `v` and `L_d`; roots `(v/L_d)(−1 ± j)`. `L_d` sets the distance over which the error decays,
   not the damping. In practice a short `L_d` weaves because of the motor lag and the loop period.
3. **`B = 0.154 m`, `L_d = 0.05 m`.** `κ_max = 2/L_d = 40 1/m`, `κ_max·B/2 = 3.08 > 1`: the inner wheel turns
   backwards (`−2.08 v`) at full deflection; it reverses whenever `|sin α| > L_d/B`, i.e. `|α| > 19°`.
4. **Which controller where.** Vertices of a digit: move to pose with a turn in place (the only one that reaches the
   vertex). Strokes and arcs: pure pursuit (constant speed, no stops).

## Short analysis

- The block program and a Python twin of it agree within millimetres in the 2D model, so the twin is used for what the
  2D model cannot show: the 80 ms loop and the motor lag of the real robot.
- The corner cut grows ≈ linearly with `L_d` (≈ 0.35 `L_d` at 90°, 0.6 `L_d` at 135°); a short `L_d` weaves once
  `L_d/v` is close to the motor time constant. Choice: `L_d = 10 cm` at 0.1 m/s.
- Pure pursuit is about twice as fast as go-to-goal and move to pose on the "91" because it never stops; move to pose
  with a turn in place is the most accurate at the vertices.
