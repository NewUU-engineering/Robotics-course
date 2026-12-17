# Session 13 — Move to pose, obstacle avoidance

## Lecture

**Builds on:** Session 2 (PID), 5 (motor identification), 7 (go-to-goal), 12 (Kalman filter).
**Leads to:** Session 14 (pure pursuit).

### 1. Problem statement

Go-to-goal (Session 7) brings the robot to a point `(x_goal, y_goal)`, but it arrives with whatever heading it happens to have. Move to pose also prescribes the final heading:

> Given the current pose `(x, y, theta)`, find `v(t)`, `omega(t)` such that `(x, y, theta) -> (x_goal, y_goal, theta_goal)`.

The robot is a unicycle driven through the two motor signals `u_L`, `u_R`:

```
dx/dt     = v * cos(theta)
dy/dt     = v * sin(theta)
dtheta/dt = omega
```

It cannot move sideways, and by Brockett's condition no smooth, time-invariant feedback `u = k(x, y, theta)` can stabilize it at a pose. The way around this is a controller written in polar coordinates, which are discontinuous at the goal.

### 2. The pose controller

**Error coordinates:**

```
dx    = x_goal - x
dy    = y_goal - y
rho   = sqrt(dx^2 + dy^2)
alpha = wrap(atan2(dy, dx) - theta)
beta  = wrap(theta_goal - theta - alpha)

wrap(a) = (a + pi) mod (2*pi) - pi          # result in [-pi, pi)
```

| Variable | Meaning | In the go-to-goal code |
|---|---|---|
| `rho` | distance to the goal | `distance` |
| `alpha` | direction to the goal relative to the robot heading | `courseAngle` |
| `beta` | goal heading relative to the line of sight | **new** |

**Kinematics in polar form** (derive in class from the unicycle model, valid for `-pi/2 < alpha <= pi/2`):

```
drho/dt   = -v * cos(alpha)
dalpha/dt =  v * sin(alpha) / rho - omega
dbeta/dt  = -v * sin(alpha) / rho
```

**Control law:**

```
v     = k_rho * rho
omega = k_alpha * alpha + k_beta * beta
```

In motor signals, as in the notebook:

```
steer = k_alpha * alpha + k_beta * beta
u_L   = clip(k_rho * rho - steer, -8, 8)
u_R   = clip(k_rho * rho + steer, -8, 8)
```

**What each gain does:**

| Gain | Required | Effect | Too small | Too large |
|---|---|---|---|---|
| `k_rho` | `k_rho > 0` | speed of approach | slow, long tail near the goal | saturation far from the goal |
| `k_alpha` | `k_alpha > k_rho` | turns the robot toward the goal | `alpha` not corrected, unstable | fast turning, but slows the `beta` mode |
| `k_beta` | `k_beta < 0` | bends the approach so the robot arrives with `theta_goal` | final heading not controlled | wide swings, the robot may have to reverse |

Go-to-goal is the same law with `k_beta = 0`.

### 3. Stability analysis

**Closed loop.** Substitute the control law into the polar kinematics:

```
drho/dt   = -k_rho * rho * cos(alpha)
dalpha/dt =  k_rho * sin(alpha) - k_alpha * alpha - k_beta * beta
dbeta/dt  = -k_rho * sin(alpha)
```

`v / rho = k_rho` removes the division by `rho`: the closed loop is smooth in `(rho, alpha, beta)` even though the controller is discontinuous in `(x, y, theta)`.

**Linearization at the goal** (`sin(alpha) ≈ alpha`, `cos(alpha) ≈ 1`):

```
d/dt [rho, alpha, beta] = A * [rho, alpha, beta]

A = [ -k_rho,          0,            0      ]
    [   0,   -(k_alpha - k_rho),  -k_beta   ]
    [   0,        -k_rho,              0     ]

det(lambda*I - A) = (lambda + k_rho) * (lambda^2 + (k_alpha - k_rho)*lambda - k_rho*k_beta)
```

The `rho` mode is decoupled: `lambda_1 = -k_rho`. The `(alpha, beta)` block is a second-order system; by Routh–Hurwitz both its roots are in the left half-plane if and only if both coefficients are positive.

```
lambda_1    = -k_rho
lambda_2,3  = ( -(k_alpha - k_rho) ± sqrt((k_alpha - k_rho)^2 + 4*k_rho*k_beta) ) / 2
```

| Property | Condition | Meaning |
|---|---|---|
| Local exponential stability | `k_rho > 0`, `k_beta < 0`, `k_alpha - k_rho > 0` | all three eigenvalues negative |
| No oscillation in heading | `(k_alpha - k_rho)^2 >= -4 * k_rho * k_beta` | `(alpha, beta)` roots real |
| Strong stability | `k_alpha + 5/3 * k_beta - 2/pi * k_rho > 0` | `alpha` stays in `(-pi/2, pi/2]`: the robot never needs to reverse |

**Gains in robot units.** The notebook gains act on motor signals. In steady state the wheel turns at `u / k_e`, so

```
v     = r / k_e         * u_v      = 0.052 * u_v       # u_v = (u_R + u_L) / 2
omega = 2*r / (k_e * B) * u_omega  = 0.693 * u_omega   # u_omega = (u_R - u_L) / 2

k_rho_robot   = 0.052 * k_rho
k_alpha_robot = 0.693 * k_alpha
k_beta_robot  = 0.693 * k_beta
```

The stability conditions must be checked on the converted gains. On TRIK, use the motor gain identified in Session 5 instead of `1 / k_e`.

**Gain sets (notebook model, signal units → robot units):**

| `k_rho, k_alpha, k_beta` | Robot units | Eigenvalues | Strong-stability margin | Behaviour |
|---|---|---|---|---|
| 8, 1, 0 (go-to-goal) | 0.42, 0.69, 0 | −0.42, −0.28, **0** | — | reaches the point, final heading not controlled |
| **8, 4, −1.5** (notebook) | 0.42, 2.77, −1.04 | −0.42, −2.16, −0.20 | 0.78 | stable, slow `beta` mode (`tau ≈ 5 s`) |
| 8, 4, −2 | 0.42, 2.77, −1.39 | −0.42, −2.08, −0.28 | 0.20 | stable, faster heading convergence |
| 8, 8, −1.5 | 0.42, 5.55, −1.04 | −0.42, −5.05, −0.09 | 3.55 | stable, but larger `k_alpha` *slows* the `beta` mode |
| 8, 4, −4 | 0.42, 2.77, −2.77 | −0.42, −1.66, −0.69 | **−2.11** | locally stable, not strongly stable: may reverse |
| 8, 0.5, −1.5 | 0.42, 0.35, −1.04 | −0.42, **+0.03 ± 0.66j** | — | unstable: `k_alpha < k_rho`, growing oscillation |
| 8, 4, +1 | 0.42, 2.77, +0.69 | −0.42, −2.47, **+0.12** | — | unstable: `k_beta > 0` |

**Reading the eigenvalues.** For the notebook gains:

```
tau_rho   = 1 / 0.42           ≈ 2.4 s
tau_beta  = 1 / 0.20           ≈ 5 s
t_switch  = ln(0.6 / 0.05) / 0.42 ≈ 6 s     # time to reach the 5 cm threshold from rho = 0.6 m
beta_left = exp(-t_switch / tau_beta) ≈ 0.3  # 30% of the initial beta remains
```

This is the residual heading error seen in the spiral example (§5).

**Assumptions behind the analysis** (each one is a discussion point for the report):

1. *Motor dynamics neglected.* The motor pole `1 / T_m = 12.5 1/s` is much faster than the fastest closed-loop pole (≈ 2–5 1/s), so the kinematic model is enough. Very large gains break this.
2. *Linearization is local.* Far from the goal, saturation of `u_L`, `u_R` dominates and the eigenvalues do not describe the motion. Strong stability is the condition that covers large `alpha`.
3. *Continuous time.* With a 10–20 ms loop the discretization is negligible for these eigenvalues; check `abs(lambda) * dt << 1`.
4. *Perfect pose.* The analysis assumes the true pose; with odometry or a Kalman estimate, estimation error enters as a disturbance.

### 4. Angles at the waypoints

Each waypoint is a pose `(x_i, y_i, theta_i)`. Angles are measured from the robot's starting x axis (its initial heading), counter-clockwise positive, in radians, wrapped to `[-pi, pi)`.

```
# start
theta_0 = 0                                              # robot's actual heading in the start frame

# straight stroke: direction of the outgoing segment
for i in 1 .. N-1:
    theta_i = atan2(y[i+1] - y[i], x[i+1] - x[i])

# last point: direction of the incoming segment
theta_N = atan2(y[N] - y[N-1], x[N] - x[N-1])

# curve (digits 0, 2, 3, 5, 6, 8, 9): tangent in the direction of travel
theta_i = atan2(dy/ds, dx/ds) at point i
```

With the outgoing direction as `theta_i`, the robot leaves every waypoint already pointing at the next one, so `alpha ≈ 0` and `beta ≈ 0` at the start of each segment.

**Example: the digit 7** (start at A facing +x, size 0.6 × 1 m):

| Point | `(x, y)`, m | `theta` | Comment |
|---|---|---|---|
| A | (0, 0) | 0° | start pose |
| B | (0.6, 0) | −111.8° | `atan2(-1, -0.4)`: direction of the diagonal |
| C | (0.2, −1) | −111.8° | last point: keep the incoming direction |

**Sharp corners.** At B the heading must change by 112°. The pose controller can only do this by swinging out before the corner, and the initial `abs(beta)` is large, so the strong-stability margin matters. Two options, to compare in the lab:

```
# option 1: turn in place at the corner
pose B1 = (x_B, y_B, theta_in)        # theta_in  = direction of AB
turn in place to theta_out            # theta_out = direction of BC

# option 2: bisector heading, rounds the corner but keeps moving
theta_B = wrap(theta_in + wrap(theta_out - theta_in) / 2)
```

For the spiral in the notebook, `theta_i` is the tangent from `np.arctan2(np.gradient(y_t), np.gradient(x_t))`; with 21 points this tangent is rough in the tight curves.

### 5. Example: the spiral in `eng_Trajectory_6_CF_pose.ipynb`

The section *Moving to a pose* at the end of the notebook reuses the point-to-point loop with three changes: each waypoint gets a heading, `beta` is computed, and `k_beta * beta` is added to the steering signal.

| | Point-to-point (`k_beta = 0`) | Move to pose (8, 4, −1.5) |
|---|---|---|
| Loops at waypoints | yes | no |
| Path length | 15.2 m | 13.2 m |
| Time to finish | 135 s | 122 s |
| Heading error at waypoints | not controlled | 3–7° on gentle parts, up to 22° in tight curves |

### 6. Implementation notes

```
# wrap after every subtraction
alpha = wrap(alpha);  beta = wrap(beta)

# goal behind the robot: drive backwards
if abs(alpha) > pi/2:
    v = -v;  use theta + pi when computing alpha and beta

# saturation: scale both signals by the same factor, keeps the curvature
s = max(abs(u_L), abs(u_R)) / 8
if s > 1:
    u_L = u_L / s;  u_R = u_R / s

# stop at the last point
if rho < eps_rho and abs(wrap(theta - theta_goal)) < eps_theta:
    stop
```

Clipping one wheel instead of scaling both changes the curvature, and the stability analysis no longer holds.

### 7. Obstacle avoidance

*To be added.*

### Reading

- R. Siegwart, I. Nourbakhsh, D. Scaramuzza, *Introduction to Autonomous Mobile Robots*, §3.6 (polar controller and its stability conditions)
- P. Corke, *Robotics, Vision and Control*, ch. 4, "Moving to a pose"
- A. Astolfi, "Exponential stabilization of a wheeled mobile robot via discontinuous control", *J. Dyn. Sys., Meas., Control*, 1999
- C. P. Scotti, M. J. K. Erdtmann, M. R. Stemmer, "Pose control in mobile robots"
- PythonRobotics, [`Control/move_to_pose`](https://github.com/AtsushiSakai/PythonRobotics)

## Lab 13

### Goal

Analyse the stability of the move-to-pose controller and confirm the analysis by experiment. Implement the controller in TRIK Studio. Use it to draw the last two digits of your student ID with pose waypoints, first in the simulator and then on the real robot.

### Deliverables

1. **Report, centred on stability analysis:**
   - derivation of the polar kinematics, the closed loop and the linearized matrix `A`;
   - conversion of your TRIK gains to robot units, using your wheel radius, wheel base and the motor gain from Session 5;
   - eigenvalues, the three conditions of §3 and the time constants for your gains;
   - at least four gain sets: stable, `k_beta = 0`, `k_alpha < k_rho` and not strongly stable. For each, the predicted behaviour against the simulated one;
   - measured time constants of `rho(t)` and `beta(t)` from your logs, compared with `1 / abs(lambda)`;
   - which assumptions of §3 hold on the real robot and which do not;
   - the waypoint table `(x_i, y_i, theta_i)` for your digits, and how you handled the sharp corners.
2. Two `.qrs` programs: simulation and real robot.
3. A Colab notebook with the eigenvalue calculations and the plots of `rho`, `alpha`, `beta` and the trajectories for each gain set.
4. A video of the real run with your final gains.

Submit to `CS413 - Robotics/Lab13/<content>`.
