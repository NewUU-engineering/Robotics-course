# Session 14 — Pure pursuit control

## Lecture

**Builds on:** Session 7 (go-to-goal), 12 (Kalman filter), 13 (move to pose).
**Leads to:** Session 15 (mapping).

### Materials

- PythonRobotics, [`PathTracking/pure_pursuit`](https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathTracking/pure_pursuit): reference implementation (car-like robot, bicycle model)
- BugBot, [Pure pursuit path following explained, with demos](https://www.bugbotlab.com/learn/pure-pursuit/): interactive demos of weaving, corner cutting and rejoining the path; tips on choosing the lookahead distance
- F1TENTH Autonomous Racing, [Lab 6: Pure Pursuit](https://github.com/f1tenth/f1tenth_labs/tree/master/lab6) (`F1TENTH_Lab6_Pure_Pursuit.pdf`): the same algorithm on a ROS racing car, with a path logged from a particle filter. © Safe Autonomous Systems Lab, University of Pennsylvania (R. Mangharam), CC BY-NC-SA 4.0

### 1. Problem statement

Go-to-goal (Session 7) and move to pose (Session 13) care about where the robot **ends up**. Pure pursuit cares about the path **between** the points:

> Given a path `(cx[i], cy[i])` and the pose `(x, y, theta)`, find `omega(t)` that keeps the robot on the path while it drives at speed `v`.

| | Go-to-goal (S7) | Move to pose (S13) | Pure pursuit (S14) |
|---|---|---|---|
| Target | a point | a point and a heading | a path |
| Final heading | not controlled | controlled | follows the path tangent |
| Speed | from the law (`rho`) | from the law (`rho`) | free, usually constant |

### 2. Geometry: the arc through the lookahead point

Pick the point on the path at distance `L_d` ahead of the robot (the **lookahead point**) and drive the circular arc that is tangent to the robot's heading and passes through it.

```
alpha = wrap(atan2(ty - y, tx - x) - theta)     # direction to the lookahead point

L_d / 2 = R * sin(alpha)
kappa   = 1 / R = 2 * sin(alpha) / L_d
```

In the robot frame, with `y_l` the lateral offset of the lookahead point, this is the form used in the F1TENTH lab:

```
kappa = 2 * y_l / L_d^2
```

**From curvature to the robot:**

| Robot | Command | Reference point |
|---|---|---|
| Car (PythonRobotics, F1TENTH) | `delta = atan(W * kappa)`, `W` = wheelbase | rear axle |
| Differential drive (TRIK) | `omega = v * kappa` | axle centre = odometry pose |

For TRIK, curvature sets the ratio of the wheel signals; only the track width `B` is needed:

```
u_R = u_v * (1 + kappa * B / 2)
u_L = u_v * (1 - kappa * B / 2)
```

### 3. Choosing the lookahead distance

Linearized on a straight path (lateral error `e`, heading error `psi`):

```
d²e/dt² + (2v / L_d) * de/dt + (2v² / L_d²) * e = 0

lambda = (v / L_d) * (-1 ± j),   zeta = 1/sqrt(2),   error envelope ~ exp(-s / L_d)
```

The damping does not depend on `v` or `L_d`. `L_d` is the distance over which the robot returns to the path. On a circular path the kinematic model tracks the circle exactly; errors come from corners (curvature changes), motor lag and pose error.

| `L_d` | Effect |
|---|---|
| too short | weaving around the path, once `L_d` is close to `v * T_m` (motor lag) |
| too long | corner cutting, roughly `0.4–0.5 * L_d` on a 112° corner |
| starting point | about 1 s of travel at cruising speed; `L_d = L_0 + k * v` |

### 4. The algorithm

```
every control step:
    1. pose (x, y, theta) from the estimator (Session 12)
    2. i = nearest path point, searched forward from the last i
    3. j = first point after i with distance(path[j], robot) >= L_d
    4. alpha = wrap(atan2(cy[j] - y, cx[j] - x) - theta)
    5. kappa = 2 * sin(alpha) / L_d
    6. u_R = u_v * (1 + kappa * B / 2),  u_L = u_v * (1 - kappa * B / 2)
    7. stop when i reaches the last point
```

### 5. Gotchas

- **Nearest-point search at sharp corners.** PythonRobotics stops at the first point where the distance starts to grow. If the robot cuts inside a corner by more than `L_d`, the search stalls on the incoming segment and the robot circles (in the digit-7 simulation, for every `L_d >= 0.1 m`). Search over a window ahead, or project the robot onto the nearest segment and walk `L_d` along the path, as BugBot does.
- **End of the path.** The lookahead point cannot go past the last point. Extend the path by `L_d`, or finish with move to pose (Session 13).
- **Path density.** Resample the digit path every 1–2 cm, much finer than `L_d`.
- **Angle wrapping.** `wrap(alpha)` after every subtraction.

### 6. Questions

1. Derive `kappa = 2 * sin(alpha) / L_d` from the geometry of the arc.
2. Show that the damping of the linearized loop is `1/sqrt(2)` for any `v` and `L_d`.
3. With `B = 0.154 m` and `L_d = 0.05 m`, what is the largest `kappa`? Does a wheel reverse?
4. Which would you use for the vertices of a digit, and which for the strokes: pure pursuit or move to pose?

### Reading

- R. C. Coulter, "Implementation of the Pure Pursuit Path Tracking Algorithm", CMU-RI-TR-92-01, 1992
- J. M. Snider, "Automatic Steering Methods for Autonomous Automobile Path Tracking", CMU-RI-TR-09-08, 2009
- P. Corke, *Robotics, Vision and Control*, ch. 4, "Following a path"
- S. Macenski et al., "Regulated Pure Pursuit for Robot Path Tracking", *Autonomous Robots*, 2023 (ROS2 Nav2 controller)

## Lab 14

### Goal

Implement pure pursuit in TRIK Studio and use it to draw the last two digits of your student ID as a continuous path, first in the simulator and then on the real robot. Study how the lookahead distance `L_d` trades tracking accuracy against smoothness, and compare pure pursuit with go-to-goal (Session 7) and move to pose (Session 13) on the same digits.

### Deliverables

1. **Report:**
   - the derivation of `kappa` and the eigenvalues for your `v` and `L_d`;
   - your path: waypoints, resampling step, and how the nearest-point search handles the sharp corners of your digits;
   - an `L_d` sweep with at least four values, including one that weaves and one that clearly cuts corners. For each: corner cut, RMS cross-track error, run time;
   - pure pursuit vs go-to-goal vs move to pose on your digits: trajectory plot and the three metrics in one table.
2. Two `.qrs` programs: simulation and real robot.
3. A Colab notebook with the `L_d` sweep in simulation and the trajectories reconstructed from the robot logs.
4. A video of the real run with your final `L_d`.

Submit as a pull request: see [submissions/README.md](../submissions/README.md) (folder `submissions/lab14/<your-github-login>/`).
