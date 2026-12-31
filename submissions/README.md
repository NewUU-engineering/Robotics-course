# Submission for Labs 14 and 15

Each lab must be submitted as a separate pull request (PR). Place all files in `submissions/lab14/<your-GitHub-username>/` or `submissions/lab15/<your-GitHub-username>/`.

> The repository is public. Do not include your full student ID, name, or other personal information in the filenames or the PR title.

1. Fork the repository and create a new branch.
2. Add your files to your designated folder and open a PR against the `main` branch.
3. Wait for feedback: this will include the results of the file checks and comments on your report.
4. The first submission will always be returned for revisions. Make the necessary changes to `report.md`, address all issues marked with ❌, and push the updates to the same branch.

Your report should be logical and easy to follow: explain what you did, what results you obtained, and why those results occurred.

Do not upload videos directly to the repository; instead, provide a link in the `video_url` field. The file size must not exceed 20 MB.

## Lab 14

| File | Description |
|---|---|
| `submission.json` | Parameters and a list of test runs (see below) |
| `report.md` | Report covering the items listed in the "Deliverables" section |
| `sim.qrs`, `real.qrs` | Programs for the simulator and the robot, respectively |
| `notebook.ipynb` | Colab notebook |
| `path.csv` | Path coordinates (`x, y`) in meters, in the order they were traversed |
| `logs/*.csv` | One row per cycle: `theta_l, theta_r, gyro, t` |

Log format: wheel angles (in radians) relative to the starting position (add `"encoder_unit": "deg"` if using degrees); `gyro` corresponds to `read()[2]` in mdeg/s; `t` is in milliseconds. Start at point (0, 0), heading 0 along the x-axis.

```json
{
"digits": "90",
"r": 0.028,
"B": 0.154,
"video_url": "https://...",
"runs": [
{"file": "logs/sim_ld005.csv", "method": "pure_pursuit", "Ld": 0.05},
{"file": "logs/sim_ld010.csv", "method": "pure_pursuit", "Ld": 0.10},
{"file": "logs/sim_ld015.csv", "method": "pure_pursuit", "Ld": 0.15},
{"file": "logs/sim_ld025.csv", "method": "pure_pursuit", "Ld": 0.25},
{"file": "logs/sim_goto.csv", "method": "go_to_goal"},
{"file": "logs/sim_mtp.csv", "method": "move_to_pose"},
{"file": "logs/real.csv", "method": "pure_pursuit", "Ld": 0.10, "real": true}
]
}
```

Specify your own values ​​for `r` and `B` (in meters).

## Lab 15

| File | Description |
|---|---|
| `submission.json` | `digits`, `r`, `B` (m), `video_url`, and optionally `lidar_x` (m; defaults to 0.075) |
| `report.md` | Report covering the Deliverables |
| `program.qrs` | Field layout and block-based program |
| `notebook.ipynb` | Colab notebook with EKF SLAM |
| `log.txt` | Two lines per cycle: 180 LiDAR readings (in cm, every 2nd beam), followed by `encL, encR, gyro, t` (degrees, degrees, mdeg/s, ms) |
| `plan.csv` | Coordinates of the plan's corners (`index, x, y`) in cm, with the origin at the starting pose (x-axis forward, y-axis to the left) |

The robot remains stationary for the first 3 seconds. The run concludes at the starting point.

## How metrics are calculated

The trajectory is reconstructed from your log using data from the encoders and the gyroscope. For Lab 15, the evaluation process runs an EKF SLAM algorithm on your log. The thresholds are: ≥ 70% of the corners detected, an RMS error for the corners ≤ 10 cm, and a return to the starting point within ≤ 30 cm. Meeting these thresholds does not guarantee a full score; the final report and the oral defense are evaluated by the instructor.
