# Lab 13 — Move to pose with an EKF pose (digits 9 1)

| File | What |
|---|---|
| `lab13_real.qrs` | block program for the real robot; all settings in the first block `init` |
| `lab13_sim.qrs` | same program for the 2D model (r = 2.8 cm, B = 15.4 cm, G = 0.096, GS = −1, PM = +1) |
| `sim_logs/` | 2D-model logs written by the program (`*.txt`) and the simulator's true pose (`*_truth.csv`) |
| `Lab13_move_to_pose.ipynb` | Colab analysis: waypoint table, stability analysis, gain conversion, 4 gain sets, time constants, corners, Kalman filter plots (P, K, innovation ±2√S), replay, real runs |
| `lab13_visual_explanation.pdf` | step-by-step explanation of the program and the results |
| `scripts/make_programs.py` | builds both `.qrs` from one block spec (`python scripts/make_programs.py`) |
| `scripts/run_sim_experiments.py` | runs every 2D-model experiment and refills `sim_logs/` |
| `scripts/make_notebook.py` | regenerates the notebook |

The defense booklet for weeks 13–14 (Kalman filter, move to pose, pure pursuit, questions on the code) is
`../../Defense/defense_booklet_weeks13-14.pdf`.

## The program

Lab 11's program with the complementary filter replaced by the Lab 12 EKF and the go-to-goal law replaced by move to
pose. One loop, four kinds of blocks:

```
start → init → remove log → "calibrating" → 10 s still: b0 (Lab 11 two-stage mean) → header → clear E3, E4
while hold < 15:
    sense:  course_g += GS·(gz/1000 − b0)/(1 + sgyr)·dt·π/180          (dt from the gyro clock)
            d_l, d_r = wheel arcs of this step;  ds = (d_r + d_l)/2,  dth = (d_r − d_l)/B
    ekf:    predict  x += ds·cos θ,  y += ds·sin θ,  θ += dth
                     P02 += −ds·sin θ·P22 + cos θ·σsθ,  P12 += ds·cos θ·P22 + sin θ·σsθ,  P22 += σθ²
            update   (only when the gyro sent a new sample: newz = 1)
                     ν = wrap(course_g − θ),  S = P22 + R(t),  K = [P02, P12, P22]/S
                     x += K02·ν,  y += K12·ν,  θ += K22·ν,  P·2 −= K·2·P22
    ctrl:   waypoint k, goal heading θ_g; ρ, α, β;  v = KRHO·ρ·cos α,  ω = KALPHA·α + KBETA·β
            v_R,L = v ± ω·B/2, scaled to |v| ≤ VW;  power = v/(r·G) + DZ·sgn
            ρ < EPS → next waypoint; CORNER 0: turn in place to the next stroke first (mode 1)
    M3 = PM·pR, M4 = PM·pL;  every 100 passes write the log;  Timer 10 ms
motors off → write the rest → sync
```

No `if` in Function blocks: every branch is a 0/1 flag built from `max(0, sgn(…))`.

**Settings (`init`):**

| Name | Value | Meaning |
|---|---|---|
| `ROUTE` | 1 / 0 | digits "91" / one test pose `(X_test, Y_test, TH_test)` |
| `CORNER` | 0 / 1 / 2 | turn in place / bisector heading / outgoing heading (pure move to pose) |
| `KRHO, KALPHA, KBETA` | 0.42, 2.77, −1.04 | gains in **robot units** (1/s); the program converts them to power with `r`, `B`, `G` |
| `VW` | 0.12 m/s | largest wheel speed; both wheels are scaled together (curvature kept) |
| `EPS`, `EPS_END` | 3 cm (sim 2 cm), 2 cm | reach tolerance at a waypoint / at the last point |
| `k2, n2, sb2, P22_0` | 5e-5 m, 3e-8, 7.6e-7, 3e-4 | Lab 12 baseline: Q from wheel slip, R(t) = n2·t + sb2·t² (+1e-8), P0 |
| `r, B` | 0.042, 0.194 m | Lab 10 geometry (r/B fits the gyro) |
| `G, DZ` | 0.13 rad/s per %, 10 % | floor motor gain (Lab 10/11 logs) and start-up boost |
| `GS, sgyr, PM` | +1, 0.0016, −1 | gyro sign and scale (Lab 9), motor polarity |

**Waypoints** (m, start frame): `X_ref = {0, 0.6, 0.6, 0.3, 0.3, 0, 0.6, 0.515}`, `Y_ref = {0, 0, 0.3, 0.3, 0, −0.3, −0.3,
−0.215}`: the same "91" as Labs 6–11, but the robot starts on the bottom of the 9's stem **facing up the stem**, so the
start pose is `(0, 0, 0)` as the move-to-pose analysis assumes. Headings: `θ_i = θ_in + CW·wrap(θ_out − θ_in)`,
`CW = CORNER/2` (table in the notebook, section 1).

**Log `mtp_log.txt`:** `t, ts, i, mode, encL, encR, gz, x, y, course, course_odom, course_g, P02, P12, P22, R, innov, S,
newz, K02, K12, K22, rho, alpha, beta, thg, pL, pR`, header with every setting and the calibration (`b0, sd, ncal, nrej`).

## Running it on the robot

1. Tape the start point and a 60 cm line for the stem. Robot axle midpoint on the start point, **facing along the stem**.
2. Test pose (time constants): in `init` set `ROUTE = 0`, gains A. Upload and run, hands off 10 s, it drives to
   (0.5 m ahead, 0.5 m to the left, same heading). Pull and rename: `python trik_robot.py --ip <ip> pull mtp_log.txt .` → `mtp_test1_A.txt`.
3. Digits: `ROUTE = 1`, `CORNER = 0`. Film it. Pull → `mtp_91.txt`. Measure the real end point with a tape.
4. Colab: put the two logs next to the notebook, Run all (section 9 reads them).

**Tuning on the floor.** If the robot stops short of a waypoint and never switches: raise `DZ` by 2–3. If it overshoots the
waypoints: lower `VW`. If the notebook's estimate of `G` (section 9) differs from 0.13 by more than 20 %, put it in `G`,
otherwise all gains are scaled by `G_true/G`.

## Results (TRIK 2D model)

All runs are the block program in the TRIK 2D model (`scripts/run_sim_experiments.py`); the real-robot runs are still to do.

**Gain sets** (test pose `(0.5, 0.5, 0)` from `(0, 0, 0)`):

| Set | k_ρ, k_α, k_β | Eigenvalues (1/s) | Strong margin | 2D model | Final θ err | τ_ρ meas / theory | τ_β meas / theory |
|---|---|---|---|---|---|---|---|
| A stable | 0.42, 2.77, −1.04 | −2.15, −0.42, −0.20 | +0.77 | smooth S-curve, 11.0 s | 14.9° | 2.45 / 2.38 s | 4.96 / 4.91 s |
| B k_β = 0 | 0.42, 2.77, 0 | −2.35, −0.42, **0** | +2.50 | straight to the point, 10.5 s | 51.5° | 2.37 / 2.38 s | ∞ (β constant) |
| C k_α < k_ρ | 0.42, 0.35, −1.04 | −0.42, **+0.04 ± 0.66j** | −1.65 | loops, 26.0 s | 39.8° | — | grows |
| D not strongly stable | 0.42, 2.77, −2.77 | −1.64, −0.71, −0.42 | **−2.11** | sharp turn, 12.0 s | 0.6° | 2.40 / 2.38 s | 1.43 / 1.41 s |

Test pose 2 `(0.6, 0, 90°)`: max |α| = 34° with set A, **83°** with set D (the negative margin brings α close to ±90°,
where the robot would have to reverse).

**Power units** (what the gains are as % of power): real robot `K_ρ = 76.9 %/m, K_α = 49.2 %/rad, K_β = −18.5 %/rad`;
2D model `156 %/m, 79 %/rad, −30 %/rad`. The professor's notebook gains (8, 4, −1.5) are the same set A.

**Corners** ("91", gain set A, 2D model):

| CORNER | max off-path | RMS off-path | path | time |
|---|---|---|---|---|
| 0 turn in place | **1.9 cm** | 0.5 cm | 2.49 m | 63.6 s |
| 1 bisector | 10.9 cm | 4.2 cm | 2.74 m | 56.4 s |
| 2 outgoing heading | 20.6 cm | 7.5 cm | 3.10 m | 62.4 s |

**Kalman filter:** EKF estimate within 2 mm of the simulator's true pose; 100 % of the innovations inside ±2√S (ideal
gyro). The replay with a +0.5 °/s gyro bias drifts 31° and still stays inside the band: a bias cannot be seen by the
consistency test nor removed by R.

## Short analysis

- The 2D model follows the linear analysis closely: slopes of `ln ρ` and `ln |β|` within 3 % of `−k_ρ` and of the slow
  `(α, β)` root. The 2 cm stop leaves ≈ 30 % of the first β (τ_β = 5 s): set A's 15° final heading error.
- `k_β = 0` is go-to-goal (zero eigenvalue); `k_α < k_ρ` is unstable; set D is locally the best (fastest β) but not
  strongly stable, which shows only for large heading changes.
- Digits made of straight strokes: turn in place at the vertices, pose law on the strokes.
- On the real robot the analysis assumes a fast motor (Lab 5: `T_m` ≈ 0.25 s at 30 % power, a pole at 4 1/s, only 2× the
  α mode), `|λ|·dt` = 0.17 at the ~80 ms loop, the right `G`, and a perfect pose — the controller drives the *estimate*
  to the goal, so slip and gyro drift become position errors the robot cannot see.
