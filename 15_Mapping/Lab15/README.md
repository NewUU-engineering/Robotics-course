# Lab 15 — Mapping with the lidar

> **Week 15 has no task text on the course page yet**, only the example [`lidar.qrs`](../lidar.qrs). This lab is my own next step:
> known pose (Labs 12, 13) + scan (`lidar.qrs`) = map. When the task is published, compare it with this page first.

| File | What |
|---|---|
| `lidar_91.qrs` | the professor's `lidar.qrs`, which is written in Python, line by line in **blocks**; for the **real robot** (stands still) |
| `lidar_91_sim.qrs` | the same for the 2D model |
| **`lidar_mapping_91.qrs`** | the Lab 13 program + subprogram **"Scan and map"**: drive a square of 0.6 m, stop, scan, store; for the **real robot** |
| **`lidar_mapping_91_sim.qrs`** | the same in the professor's room: 7 places. A run takes about 3.5 minutes |
| `Lab15_mapping.ipynb` | report: beam → point of the room, all scans together, occupancy grid, effect of a wrong pose, real robot |
| `lab15_visual_explanation.pdf` | both programs block by block, the theory in pictures, lidar test, steps on the robot, questions |
| `sim_logs/` | drive logs, scans (`*_map.txt`) and true pose of the 2D model; `model_mapping_real*` is a computer model of the robot, **not a real scan** |

Questions for the defense: [`../../Defense/defense_booklet_weeks13-15.pdf`](../../Defense/defense_booklet_weeks13-15.pdf).

## Changes

| Program | Change | Why |
|---|---|---|
| `lidar_91` | Python → blocks, same numbers and formulas; no green background; `speed = 0` on the robot | the course asks for block programs; the original drives with 100 % forward and back |
| `lidar_mapping_91`, start values | route, `v_max`, lidar and screen values | see the room from several places |
| inner loop | also waits until the robot turns slower than 1 °/s | a scan needs a robot that stands still |
| control, turn on the spot | speed limit; no turning power inside `eps_th` | the robot must come to rest |
| **new:** "Scan and map" | motors off, Read Lidar, beam → point, draw it, write the line to `map_data.txt`, restart the gyro clock | the topic of this lab |

## Run it on the robot

**Step 1: test the lidar with `lidar_91.qrs`.** I could not check on a real robot in which direction the numbers run, where number 0
points, where the lidar sits and whether it counts in cm. Do this first:

1. Start the program. The robot stands still and draws the walls on its screen. Stop it with the button "up".
2. Box 40 cm in front: the dots must appear on the line that shows "forward". Else set `l_zero`.
3. Move the box to the right side: the dots must move clockwise. Else set `l_sign = 1`.
4. Measure from the middle of the lidar to the wheel axle: `l_x`.

The table in section 14 of the PDF says which value belongs to which picture.

**Step 2: make the map with `lidar_mapping_91.qrs`.**

1. Write `l_sign`, `l_zero`, `l_x` from step 1 into the block "start values".
2. Closed area of about 2 × 2 m, walls higher than the lidar. Start, hands off for 1–2 s.
3. The robot scans at 5 places. Let it finish. Take a photo and measure the area.
4. Get both files and put them next to the notebook:
   `python trik-studio-skill/trik-studio/scripts/trik_robot.py --ip <ip> pull map_data.txt map_real.txt`
   `python trik-studio-skill/trik-studio/scripts/trik_robot.py --ip <ip> pull trajectory_data.txt mapping_real.txt`
5. Write your lidar values into `LIDAR_REAL` in section 6 of the notebook and run it.

## Results (TRIK 2D model)

| | |
|---|---|
| route | 7.0 m, 76 s, 7 scans of 360 beams |
| distance of a wall point to the true wall | 1.2 cm typical, 95 % closer than 3.8 cm |
| the same with a gyro offset of 0.5 °/s left in | 7.7 cm typical, 95 % closer than 50 cm |
| map | cells of 5 cm, 94 × 53: 7 % occupied, 60 % free, 33 % unknown |

It is **mapping with known poses**, not SLAM: the pose comes from the Kalman filter and the map does not correct it.

## Still to do on the real robot

- [ ] lidar test, values `l_sign`, `l_zero`, `l_x`
- [ ] mapping drive, `map_real.txt`, `mapping_real.txt`, photo, video, notebook run again
