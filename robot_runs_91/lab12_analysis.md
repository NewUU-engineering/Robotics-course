## Analysis and answers

**Baseline.** Both drives complete the "91" (4.8 m route, 27 s of driving). The filter is consistent: 98.2 % and 98.1 % of the
innovations lie inside ±2·sqrt(S) (about 95 % expected). In run 1 the wheels slipped more, so odometry and gyro disagree
by up to 11.9° (4.5° in run 2), but the EKF never moves more than 1.9° away from the gyro. K falls from 1 to 0.06 because
R(t) grows with time. `kf_replay.py` reproduces the robot's own estimate to 1e-13, so the replays below use the same filter.

**What the tape says.** The real end points are 6.6 and 6.1 cm from the estimate and 7.0 and 7.2 cm from F. In run 2
odometry alone would have been closer (2.7 cm): with little slip and only two runs the tape does *not* show that the EKF
beats odometry in the baseline. All seven drives end 1–3° to the left of the estimate, and turning the path about A explains
most of that gap. The likely reason is the aim at the start (1° is 2.7 cm at the end point), which no filter can see; a small
gyro scale error would look similar. The end heading was not measured, so the two cannot be separated.

**T2, wrong wheel radius.** Odometry alone ends 84–95° wrong in all three drives.

- `k2 = 5e-7`: the estimate lags the gyro by up to 9.0° (mean 4.0°) and only 0.9 % of the innovations are inside the bound.
  The filter is wrong and sure of itself.
- `k2 = 5e-5`: lag at most 1.7°, 96.3 % inside.
- `k2 = 5e-3` (T2b): lag at most 0.2°, 100 % inside, so the bound is now too wide. The README expects a noisier heading here;
  the log does not show it (step-to-step jitter 0.53°, against 0.62° in the other two), because this gyro is very quiet.

The end points (8.7–9.7 cm from the estimate, one reading uncertain) do not separate the three runs: the start aim is as large
as the effect. The evidence for T2 is the lag and the innovations.

**T4, hand turn during the stop.** The robot was turned 51° and 37° (20° was planned).

- `k2 = 5e-7`: no wheel travel, so Q = 0, K ≈ 0.02 and the turn is treated as noise. 1 % of the innovations in the stop are inside the
  bound, the heading is still 25° wrong when the robot drives on, and it stays under 2° only 22 s after the stop began. The robot
  believed it ended 2.6 cm from F; the tape says 20 cm. Gyro heading plus wheel distance gives the real end point within 3.8 cm.
- Constant `q = 4e-4`: K ≈ 0.77 in the stop, error at most 1.0°, 91 % inside, estimate 2.7 cm from the tape.
- The turns were not equal, so both logs were also replayed with the other Q. On the *same* 51° log, `q = 4e-4` brings the end
  estimate from 17.7 to 3.8 cm from the tape. The difference comes from Q, not from the size of the turn.

### Questions

1. **T2 and T2b: why recalibrate the radius if a larger q removes the lag?** A larger q only tells the filter to ignore the model.
   The heading follows the gyro, but the 5 % radius error still makes every Δs 2.5 % too long, and a heading measurement cannot
   see a distance error. A large q also gives up the smoothing and the backup that odometry provides when the gyro fails (T5).
   kalmanfilter.net reaches the same point in examples 7 and 8: more process noise removes the lag of a wrong model, but an
   accurate model is better. Here the model can be corrected, so measure the radius.
2. **T3: why can no R fix a biased gyro?** The filter assumes the gyro heading has zero-mean error. R only sets how fast the estimate
   follows z, and z itself drifts: 40 °/min for all three R (0.5 °/s plus the robot's own 0.169 °/s, which is no longer subtracted;
   30 °/min when it is). 98–100 % of the innovations stay inside the bound, so the consistency check does not notice. The fix is a bias
   state, x = [x, y, θ, b]: the gyro rate then predicts θ, and the odometry heading makes b observable.
3. **T4: a Q for slip and for hand turns.** Add a floor that grows with time: Q = k²·(|d_r| + |d_l|)/B² + q0·Δt. The first term covers slip while
   driving, the second anything that happens at rest. Replayed with the baseline k² and q0 = 1e-3 rad²/s, the same 51° turn leaves
   at most 7.7° of error, 0° when the robot drives on, and an end estimate 3.8 cm from the tape. A gate helps further: when
   |ν| > 3·sqrt(S), enlarge P22 for that step.
4. **T1: what does P0 express?** How sure the filter is about the start heading. With P22_0 = 3e-2 the first gain is 0.98 and the 10° error is
   gone after one step. With 1e-6 the first gain is 0.001: the filter believes the wrong start, needs 14 steps (1.1 s), and the position
   keeps a 1.3 cm error to the end. It recovers this fast only because the wheels turn and Q raises P22; at rest it would not.
5. **Which digits are hardest?** For odometry **8** (8.5 m of wheel travel, 2σ ≈ 12°) and **3** (540° of turning, 5.4° per 1 % error in r/B).
   For the gyro the longest runs, also **8** and **3** (20 and 19 s, 2σ ≈ 2°). **1** and **7** are the easiest for both. For every digit the
   gyro bound is about 6–13 times smaller than the odometry bound, so the EKF should lean on the gyro.

**T5, dropout (replay).** Without the gyro for 20 s the heading σ grows from 0.2° to 6.2°. The real error reaches 9.5° in run 1 and 1.9° in run 2,
inside ±2σ both times, and the first update afterwards (K = 0.96) removes it. The position error made meanwhile partly stays (5.5 and 0.8 cm).

### Limits of these results

- One drive per setting (two for the baseline), one tape reading per drive, no end heading.
- The tape reading of `t2_k2_5e-5` is uncertain (x first reported as 102, then as 112 cm). No conclusion uses it.
- Two drives were repeated and are kept in `extra_runs/`: a baseline in which writing the log blocked the loop for 2.1 s (the log is now
  written after the motors stop), and a T4 drive in which the robot was turned at the wrong place.
- The README's R(t) is very cautious for this gyro: at rest z moved at most 0.08° in 60 s, while the bound allows ±6°.
