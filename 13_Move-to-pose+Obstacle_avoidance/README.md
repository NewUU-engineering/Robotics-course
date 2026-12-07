# Session 13 — Move to pose, obstacle avoidance

## Lecture

**Builds on:** Session 2 (PID), 5 (motor identification), 7 (go-to-goal), 12 (Kalman filter).
**Leads to:** Session 14 (pure pursuit).

### 1. Problem statement

Go-to-goal (Session 7) brings the robot to a point $(x^*, y^*)$, but it arrives with whatever heading it happens to have. Move to pose also prescribes the final heading:

> Given the current pose $(x, y, \theta)$, find $v(t), \omega(t)$ such that $(x, y, \theta) \to (x^*, y^*, \theta^*)$.

The robot is the unicycle $\dot x = v\cos\theta,\ \dot y = v\sin\theta,\ \dot\theta = \omega$, driven through the two motor signals $u_L, u_R$. It cannot move sideways, and by Brockett's condition no smooth, time-invariant feedback $u = k(x, y, \theta)$ can stabilize it at a pose. The way around this is a controller written in polar coordinates, which are discontinuous at the goal.

### 2. The pose controller

**Error coordinates** (angles wrapped to $[-\pi, \pi)$), with $\Delta x = x^* - x$, $\Delta y = y^* - y$:

$$
\rho = \sqrt{\Delta x^2 + \Delta y^2},\qquad
\alpha = \operatorname{atan2}(\Delta y, \Delta x) - \theta,\qquad
\beta = \theta^* - \theta - \alpha
$$

| Symbol | Meaning | In the go-to-goal code |
|---|---|---|
| $\rho$ | distance to the goal | `distance` |
| $\alpha$ | direction to the goal relative to the robot heading | `courseAngle` |
| $\beta$ | goal heading relative to the line of sight | **new** |

**Kinematics in polar form** (derive in class from the unicycle model, valid for $\alpha \in (-\pi/2, \pi/2]$):

$$
\dot\rho = -v\cos\alpha,\qquad
\dot\alpha = \frac{v\sin\alpha}{\rho} - \omega,\qquad
\dot\beta = -\frac{v\sin\alpha}{\rho}
$$

**Control law:**

$$
v = k_\rho\,\rho,\qquad \omega = k_\alpha\,\alpha + k_\beta\,\beta
$$

In motor signals, as in the notebook: $u_{L,R} = k_\rho\rho \mp (k_\alpha\alpha + k_\beta\beta)$, each limited to $\pm 8$.

**What each gain does:**

| Gain | Sign | Effect | Too small | Too large |
|---|---|---|---|---|
| $k_\rho$ | $> 0$ | speed of approach | slow, long tail near the goal | saturation far from the goal |
| $k_\alpha$ | $> k_\rho$ | turns the robot toward the goal | $\alpha$ not corrected → unstable | fast turning, but slows the $\beta$ mode |
| $k_\beta$ | $< 0$ | bends the approach so the robot arrives with $\theta^*$ | final heading not controlled | wide swings, the robot may have to reverse |

Go-to-goal is the same law with $k_\beta = 0$.

### 3. Stability analysis

**Closed loop.** Substitute the control law into the polar kinematics:

$$
\dot\rho = -k_\rho\rho\cos\alpha,\qquad
\dot\alpha = k_\rho\sin\alpha - k_\alpha\alpha - k_\beta\beta,\qquad
\dot\beta = -k_\rho\sin\alpha
$$

$v/\rho = k_\rho$ removes the $1/\rho$ singularity: the closed loop is smooth in $(\rho, \alpha, \beta)$ even though the controller is discontinuous in $(x, y, \theta)$.

**Linearization at the goal** ($\sin\alpha \approx \alpha$, $\cos\alpha \approx 1$):

$$
\frac{d}{dt}\begin{bmatrix}\rho\\ \alpha\\ \beta\end{bmatrix} =
\underbrace{\begin{bmatrix}-k_\rho & 0 & 0\\ 0 & -(k_\alpha - k_\rho) & -k_\beta\\ 0 & -k_\rho & 0\end{bmatrix}}_{A}
\begin{bmatrix}\rho\\ \alpha\\ \beta\end{bmatrix}
$$

$$
\det(\lambda I - A) = (\lambda + k_\rho)\,\big(\lambda^2 + (k_\alpha - k_\rho)\lambda - k_\rho k_\beta\big)
$$

The $\rho$ mode is decoupled: $\lambda_1 = -k_\rho$. The $(\alpha, \beta)$ block is a second-order system; by Routh–Hurwitz both its roots are in the left half-plane if and only if both coefficients are positive.

| Property | Condition | Meaning |
|---|---|---|
| Local exponential stability | $k_\rho > 0,\ k_\beta < 0,\ k_\alpha - k_\rho > 0$ | all three eigenvalues negative |
| No oscillation in heading | $(k_\alpha - k_\rho)^2 \ge -4k_\rho k_\beta$ | $(\alpha, \beta)$ roots real |
| Strong stability | $k_\alpha + \tfrac53 k_\beta - \tfrac2\pi k_\rho > 0$ | $\alpha$ stays in $(-\pi/2, \pi/2]$: the robot never needs to reverse |

**Gains in robot units.** The notebook gains act on motor signals. In steady state the wheel turns at $u/k_e$, so

$$
v = \frac{r}{k_e}\,u_v = 0.052\,u_v,\qquad \omega = \frac{2r}{k_e B}\,u_\omega = 0.693\,u_\omega .
$$

The stability conditions must be checked on the converted gains: $k_\rho^{rob} = 0.052\,k_\rho$, $k_{\alpha,\beta}^{rob} = 0.693\,k_{\alpha,\beta}$. On TRIK, use the motor gain identified in Session 5 instead of $1/k_e$.

**Gain sets (notebook model, signal units → robot units):**

| $k_\rho, k_\alpha, k_\beta$ | Robot units | Eigenvalues | Strong-stability margin | Behaviour |
|---|---|---|---|---|
| 8, 1, 0 (go-to-goal) | 0.42, 0.69, 0 | −0.42, −0.28, **0** | — | reaches the point, final heading not controlled |
| **8, 4, −1.5** (notebook) | 0.42, 2.77, −1.04 | −0.42, −2.16, −0.20 | 0.78 | stable, slow $\beta$ mode ($\tau \approx 5$ s) |
| 8, 4, −2 | 0.42, 2.77, −1.39 | −0.42, −2.08, −0.28 | 0.20 | stable, faster heading convergence |
| 8, 8, −1.5 | 0.42, 5.55, −1.04 | −0.42, −5.05, −0.09 | 3.55 | stable, but larger $k_\alpha$ *slows* the $\beta$ mode |
| 8, 4, −4 | 0.42, 2.77, −2.77 | −0.42, −1.66, −0.69 | **−2.11** | locally stable, not strongly stable: may reverse |
| 8, 0.5, −1.5 | 0.42, 0.35, −1.04 | −0.42, **+0.03 ± 0.66j** | — | unstable: $k_\alpha < k_\rho$, growing oscillation |
| 8, 4, +1 | 0.42, 2.77, +0.69 | −0.42, −2.47, **+0.12** | — | unstable: $k_\beta > 0$ |

**Reading the eigenvalues.** For the notebook gains, $\rho$ decays with $\tau_\rho = 1/0.42 \approx 2.4$ s, but the slow $(\alpha, \beta)$ eigenvalue $-0.20$ gives $\tau_\beta \approx 5$ s. Reaching the 5 cm threshold from $\rho_0 = 0.6$ m takes $\ln(0.6/0.05)/0.42 \approx 6$ s, about $1.2\,\tau_\beta$, so roughly 30% of the initial $\beta$ is still left when the waypoint switches. This is the residual heading error seen in the spiral example (§5).

**Assumptions behind the analysis** (each one is a discussion point for the report):

1. *Motor dynamics neglected.* The motor pole $1/T_m = 12.5\ \text{s}^{-1}$ is much faster than the fastest closed-loop pole (≈ 2–5 s⁻¹), so the kinematic model is enough. Very large gains break this.
2. *Linearization is local.* Far from the goal, saturation of $u_L, u_R$ dominates and the eigenvalues do not describe the motion. Strong stability is the condition that covers large $\alpha$.
3. *Continuous time.* With a 10–20 ms loop the discretization is negligible for these eigenvalues; check $|\lambda|\Delta t \ll 1$.
4. *Perfect pose.* The analysis assumes the true pose; with odometry or a Kalman estimate, estimation error enters as a disturbance.

### 4. Angles at the waypoints

Each waypoint is a pose $(x_i, y_i, \theta_i^*)$. Angles are measured from the robot's starting $x$ axis (its initial heading), counter-clockwise positive, in radians, wrapped to $[-\pi, \pi)$.

| Waypoint | Rule for $\theta_i^*$ |
|---|---|
| Start | the robot's actual heading (0 in the start frame) |
| On a straight stroke | direction of the outgoing segment: $\theta_i^* = \operatorname{atan2}(y_{i+1} - y_i,\ x_{i+1} - x_i)$ |
| On a curve (digits 0, 2, 3, 5, 6, 8, 9) | tangent of the curve at the point, in the direction of travel |
| Last point | direction of the incoming segment: $\theta_N^* = \operatorname{atan2}(y_N - y_{N-1},\ x_N - x_{N-1})$ |

With the outgoing direction as $\theta_i^*$, the robot leaves every waypoint already pointing at the next one, so $\alpha \approx 0$ and $\beta \approx 0$ at the start of each segment.

**Example: the digit 7** (start at A facing $+x$, size 0.6 × 1 m):

| Point | $(x, y)$, m | $\theta^*$ | Comment |
|---|---|---|---|
| A | (0, 0) | 0° | start pose |
| B | (0.6, 0) | −111.8° | $\operatorname{atan2}(-1, -0.4)$: direction of the diagonal |
| C | (0.2, −1) | −111.8° | last point: keep the incoming direction |

**Sharp corners.** At B the heading must change by 112°. The pose controller can only do this by swinging out before the corner, and the initial $|\beta|$ is large, so the strong-stability margin matters. Two options, to compare in the lab:

- an extra waypoint at the corner with $\theta^*$ equal to the *incoming* direction, followed by a turn in place to the outgoing direction (turn – drive – turn at the corner);
- $\theta^*$ = the bisector of the incoming and outgoing directions, which rounds the corner but keeps the robot moving.

For the spiral in the notebook, $\theta_i^*$ is the tangent from `np.arctan2(np.gradient(y_t), np.gradient(x_t))`; with 21 points this tangent is rough in the tight curves.

### 5. Example: the spiral in `eng_Trajectory_6_CF_pose.ipynb`

The section *Moving to a pose* at the end of the notebook reuses the point-to-point loop with three changes: each waypoint gets a heading, $\beta$ is computed, and $k_\beta\beta$ is added to the steering signal.

| | Point-to-point ($k_\beta = 0$) | Move to pose (8, 4, −1.5) |
|---|---|---|
| Loops at waypoints | yes | no |
| Path length | 15.2 m | 13.2 m |
| Time to finish | 135 s | 122 s |
| Heading error at waypoints | not controlled | 3–7° on gentle parts, up to 22° in tight curves |

### 6. Implementation notes

- Wrap $\alpha$ and $\beta$ after every subtraction.
- If the goal is behind ($|\alpha| > \pi/2$), drive backwards: $v \to -v$ and use $\theta + \pi$.
- Under saturation, scale both motor signals by the same factor: clipping one wheel changes the curvature and the analysis no longer holds.
- Stop on $\rho < \varepsilon_\rho$ *and* $|\theta - \theta^*| < \varepsilon_\theta$ at the last point.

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
   - derivation of the polar kinematics, the closed loop and the linearized matrix $A$;
   - conversion of your TRIK gains to robot units, using your wheel radius, wheel base and the motor gain from Session 5;
   - eigenvalues, the three conditions of §3 and the time constants for your gains;
   - at least four gain sets: stable, $k_\beta = 0$, $k_\alpha < k_\rho$ and not strongly stable. For each, the predicted behaviour against the simulated one;
   - measured time constants of $\rho(t)$ and $\beta(t)$ from your logs, compared with $1/|\lambda|$;
   - which assumptions of §3 hold on the real robot and which do not;
   - the waypoint table $(x_i, y_i, \theta_i^*)$ for your digits, and how you handled the sharp corners.
2. Two `.qrs` programs: simulation and real robot.
3. A Colab notebook with the eigenvalue calculations and the plots of $\rho$, $\alpha$, $\beta$ and the trajectories for each gain set.
4. A video of the real run with your final gains.

Submit to `CS413 - Robotics/Lab13/<content>`.# Move to pose and obstacle avoidance
