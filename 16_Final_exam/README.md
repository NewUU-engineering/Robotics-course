# CS413 Robotics — Final Exam Guidelines

**Fall Semester 2026 · Week 16 · Weight: 30% of the final grade**

| | |
|---|---|
| Date and time | *to be announced* |
| Room | *to be announced* |
| Duration | 120 minutes |
| Allowed materials | Engineering calculator, pen and ruler |
| Not allowed | Notes, books, phones, laptops, smartwatches, any other device |

---

## 1. Exam structure

| Section | Type | Questions | Points | Recommended time |
|---|---|---|---|---|
| 1 | Multiple choice | 10 × 3 points | 30 | 30 min |
| 2 | Written response | 10 × 5 points | 50 | 55 min |
| 3 | Code reading and bug fixing | 5 × 4 points | 20 | 35 min |
| | **Total** | **25** | **100** | **120 min** |

- **Multiple choice.** Each question has five options, A–E. Option E is always "None of the above". Write the letter on the answer line next to the question. Only the letter on the answer line is graded.
- **Written response.** Each question has two parts, (a) and (b). Write your answer in the box under the question. Some questions use a plot printed in the exam, and some continue from the result of the previous question.
- **Code reading and bug fixing.** The questions refer to a program listing printed in the appendix at the end of the exam. It is Python code exported from TRIK Studio, with line numbers. You will be asked to explain what parts of the code do, trace values by hand, find bugs and write corrected lines.

## 2. Formulas

**No formula sheet is provided.** You are expected to know the formulas from the lectures and labs. A formula is printed in a question only where the course uses a specific convention or variant that you could not be expected to guess.

## 3. Topics

The exam covers the whole course. Sessions 9–15 carry more weight because the midterm already tested sessions 1–7. For each topic, the list says what was covered in the lectures and labs and what you should be able to do.

### Sessions 1–4 · Robot programming, PID control and line following
- TRIK robot hardware: motors, encoders, light sensors, gyroscope; reading sensors and setting motor power in a control loop.
- PID controller: the role of the P, I and D terms, the discrete form used on the robot (sampling period, integration, differentiation), typical effects of each gain on the response.
- Line following with light sensors: forming the error signal and choosing the gains.
- **Be able to:** compute a controller output by hand for given gains and errors, and explain how changing a gain changes the robot's behaviour.

### Session 5 · Motor parameter identification
- First-order DC motor model: steady-state speed, time constant, motor constant.
- Speed and angle step responses, and how the parameters show up in each.
- **Be able to:** read motor parameters from step-response plots and use the model to predict the speed or angle at a given time.

### Sessions 6–7 · Localization and go-to-goal control
- Differential-drive kinematics: linear and angular velocity from wheel speeds and back, the robot pose (x, y, θ).
- Go-to-goal control: distance and heading error to a goal point, the nonlinear (Lyapunov-based) controller used in the labs, angle wrapping and `atan2`.
- **Be able to:** compute the errors and the control signals for a given robot pose and goal.

### Session 9 · Gyroscope parameters
- Gyroscope output and its units on TRIK, bias and noise, integrating the rate into a heading.
- Calibrating the gyroscope while the robot stands still.
- **Be able to:** convert raw gyroscope readings into a heading change and estimate the heading error a given bias produces.

### Session 10 · Odometry and gyro-based localization
- Odometry from wheel encoders: travelled distance and heading change per step, Euler integration of the pose.
- Systematic and random odometry errors, and combining encoder and gyroscope headings.
- **Be able to:** update the pose by hand from encoder increments and say which errors make the estimate drift.

### Session 11 · Complementary filtering
- Fusing a fast but drifting sensor (gyroscope) with a slow but absolute one (encoders, accelerometer).
- The complementary filter as a low-pass plus high-pass pair, the filter coefficient α and the time constant.
- Comparison with simple filters that use one sensor only.
- **Be able to:** write the filter update, relate α to the time constant, and explain the behaviour of different filters.

### Session 12 · Kalman filter and Extended Kalman filter
- The Kalman filter cycle: prediction with the motion model, update with a measurement, the meaning of the state, covariance, noise matrices and gain.
- The link between the steady-state Kalman filter and the complementary filter.
- The Extended Kalman filter for a differential-drive robot: nonlinear motion and measurement models, linearisation with Jacobian matrices.
- **Be able to:** write the filter equations with the dimension of every matrix, derive Jacobians of the robot model, and carry out prediction and update steps by hand for small matrices.

### Session 13 · Moving to a pose and obstacle avoidance
- Why reaching a pose (position and heading) is harder than reaching a point, polar error coordinates ρ, α, β, the move-to-pose control law and the conditions on its gains.
- Turning the controller output into wheel commands, and the practical issues of running the controller on the robot.
- Obstacle avoidance with artificial potential fields: attractive and repulsive forces, their limitations and ways around them.
- **Be able to:** compute the polar errors and the commands for a given pose, reason about the choice of gains, and compute potential-field forces.

### Session 14 · Pure pursuit control
- Following a path instead of reaching a single point: the lookahead distance, finding the lookahead point on the path, the curvature of the arc towards it.
- Choosing the lookahead distance.
- **Be able to:** apply the pure-pursuit geometry and control law to a given robot pose and path.

### Session 15 · Mapping and EKF-SLAM basics
- Landmark maps, range-bearing sensors, expected measurements and innovations.
- EKF-SLAM: estimating the robot pose and the landmark positions together, adding new landmarks to the map.
- **Be able to:** compute expected measurements and new landmark positions for a given pose, and explain how EKF-SLAM uses its measurements.

### Code reading
- Python programs exported from TRIK Studio that combine the topics above (sensing, estimation, control) in one loop.
- **Be able to:** follow a program by its line numbers, say what each block does, trace variable values through one iteration, find bugs and write corrected lines.

## 4. How answers are graded

- **Show your method.** Write the formula first, then substitute the numbers, then give the result **with units**. A correct number without a method gets at most half the points.
- **Partial credit.** Each part of a written question is graded separately. A correct method with an arithmetic slip still earns most of the points.
- **Answers that build on earlier results.** If you carry a wrong result from one part into the next, a correct method in the later part still earns its points.
- **Units.** Say whether an angle is in degrees or radians, and give every result in SI units unless the question asks otherwise.
- **Code answers.** Refer to the program by its **line numbers**. When you fix a bug, write the corrected line or lines, not only a description of the fix.
- **Rounding.** Keep at least 3 significant figures in intermediate results.

## 5. How to prepare

1. **Write the key formulas from memory**, without notes, for every topic in the table above, and check them against the lecture notes.
2. **Practise the hand calculations** with your calculator: vectors and matrices, trigonometry, and conversions between units.
3. **Read code line by line.** Take your own lab programs and trace one loop iteration by hand: what each variable holds and in which units. Practise finding and fixing bugs in them.
4. **Read plots.** Be able to get numbers and behaviour from plots of sensor signals and system responses.
5. **Use the midterm.** Review your midterm and its feedback, especially the questions you lost points on.
6. **Time yourself.** About 3 minutes per multiple-choice question, 5–6 minutes per written question and 7 minutes per code question.

## 6. Rules on the day

- Arrive 10 minutes early with your student ID.
- Write your full name, ID and signature on the cover page, and your ID and signature on every even page.
- Do not open the exam paper until you are told to.
- Phones and other devices must be switched off and left in your bag.
- Do not detach pages from the exam booklet.
- Follow the University Examination Rules. Any unauthorized assistance is a violation of the Statement of Ethics on the cover page.
