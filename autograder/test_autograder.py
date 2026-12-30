"""Synthetic submissions: a square path for lab 14, a ray-cast room for lab 15."""
import json
import tempfile
import unittest
import zipfile
from pathlib import Path

import numpy as np

from check import check
from review import review_report

# L-shaped room, cm; the start pose is (0, 0) heading +x
CORNERS = np.array([(-40, -40), (200, -40), (200, 60), (80, 60), (80, 160), (-40, 160)], float)
ROUTE = [(0, 0), (130, 0), (20, 0), (20, 110), (20, 0), (0, 0)]
R, B = 2.8, 15.4


def drive(points, dt=0.05, speed=20.0, rate=np.radians(60), still=3.0):
    """Turn-then-drive route. Returns poses and (encL deg, encR deg, gyro mdeg/s, t ms)."""
    pose, enc = np.zeros(3), np.zeros(2)
    poses, rows, t = [], [], 0.0

    def step(v, w):
        nonlocal t
        pose[:] += (v * dt * np.cos(pose[2] + w * dt / 2), v * dt * np.sin(pose[2] + w * dt / 2), w * dt)
        enc[:] += np.degrees(np.array([v - w * B / 2, v + w * B / 2]) * dt / R)
        t += dt
        poses.append(pose.copy())
        rows.append((*enc, np.degrees(w) * 1000, t * 1000))

    for _ in range(int(still / dt)):
        step(0, 0)
    for target in points[1:]:
        delta = np.array(target) - pose[:2]
        turn = (np.arctan2(delta[1], delta[0]) - pose[2] + np.pi) % (2 * np.pi) - np.pi
        n = max(int(np.ceil(abs(turn) / (rate * dt))), 1)
        for _ in range(n):
            step(0, turn / n / dt)
        n = max(int(np.ceil(np.hypot(*delta) / (speed * dt))), 1)
        for _ in range(n):
            step(np.hypot(*delta) / n / dt, 0)
    return np.array(poses), np.array(rows)


def scan(pose, rng):
    a = pose[2] - np.radians(np.arange(180) * 2)
    origin = pose[:2] + 7.5 * np.array([np.cos(pose[2]), np.sin(pose[2])])
    d = np.stack([np.cos(a), np.sin(a)], 1)
    best = np.full(180, np.inf)
    for p, q in zip(CORNERS, np.roll(CORNERS, -1, 0)):
        e, f = q - p, p - origin
        det = d[:, 1] * e[0] - d[:, 0] * e[1]
        with np.errstate(divide="ignore", invalid="ignore"):
            s = (f[1] * e[0] - f[0] * e[1]) / det
            u = (d[:, 0] * f[1] - d[:, 1] * f[0]) / det
        hit = (s > 0) & (u >= 0) & (u <= 1)
        best[hit] = np.minimum(best[hit], s[hit])
    return best + rng.normal(0, 0.5, 180)


def common(folder, meta):
    folder.mkdir(exist_ok=True)
    (folder / "submission.json").write_text(json.dumps({"digits": "90", "video_url": "https://example.com/v", **meta}))
    (folder / "report.md").write_text("x" * 2000)
    (folder / "notebook.ipynb").write_text('{"cells": [{"cell_type": "code", "source": "1"}]}')
    for name in ("sim.qrs", "real.qrs", "program.qrs"):
        with zipfile.ZipFile(folder / name, "w") as z:
            z.writestr("tree/x", "")


class AutograderTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.dir = Path(self.tmp.name) / "s"

    def tearDown(self):
        self.tmp.cleanup()

    def lab14(self):
        path = [(0, 0), (50, 0), (50, 50), (0, 50)]
        _, rows = drive(path, still=0)
        rows[:, :2] = np.radians(rows[:, :2])
        runs = [{"file": f"logs/p{i}.csv", "method": "pure_pursuit", "Ld": i / 10} for i in range(1, 5)]
        runs += [{"file": "logs/g.csv", "method": "go_to_goal"}, {"file": "logs/m.csv", "method": "move_to_pose"},
                 {"file": "logs/r.csv", "method": "pure_pursuit", "Ld": 0.1, "real": True}]
        common(self.dir, {"r": R / 100, "B": B / 100, "runs": runs})
        (self.dir / "logs").mkdir()
        for run in runs:
            np.savetxt(self.dir / run["file"], rows, delimiter=",")
        np.savetxt(self.dir / "path.csv", np.array(path) / 100, delimiter=",")

    def test_lab14_complete(self):
        self.lab14()
        report = check("lab14", self.dir)
        self.assertTrue(report.passed, report.markdown("lab14"))
        self.assertLess(report.table[0]["RMS, см"], 1)

    def test_lab14_rejects_escape_and_missing(self):
        self.lab14()
        (self.dir / "path.csv").unlink()
        (self.dir / "path.csv").symlink_to("/etc/passwd")
        (self.dir / "real.qrs").unlink()
        report = check("lab14", self.dir)
        self.assertFalse(report.passed)
        self.assertNotIn("root:", report.markdown("lab14"))

    def test_lab15_reference_slam(self):
        poses, rows = drive(ROUTE)
        rng = np.random.default_rng(0)
        common(self.dir, {"r": R / 100, "B": B / 100})
        with (self.dir / "log.txt").open("w") as log:
            for pose, row in zip(poses, rows):
                log.write(",".join(f"{v:.0f}" for v in scan(pose, rng)) + "\n")
                log.write(",".join(f"{v:.3f}" for v in row) + "\n")
        np.savetxt(self.dir / "plan.csv", np.c_[np.arange(1, 7), CORNERS], delimiter=",")
        report = check("lab15", self.dir)
        self.assertTrue(report.passed, report.markdown("lab15"))

    def test_review_rounds(self):
        ask = lambda prompt: {"verdict": "accept", "comment": "Поясните выбор L_d. " * 100 + "@someone"}
        verdict, first = review_report("task", "report one", [], 300, ask)
        self.assertEqual(verdict, "revise")  # the first round never passes
        self.assertLess(len(first.split("\n", 1)[1]), 301)
        self.assertEqual(review_report("task", "report  one\n", [first], 300, ask), ("revise", None))
        verdict, second = review_report("task", "report two", [first], 300, ask)
        self.assertEqual(verdict, "accept")
        self.assertEqual(review_report("task", "report three", [first, second], 300, ask), ("accept", None))


if __name__ == "__main__":
    unittest.main()
