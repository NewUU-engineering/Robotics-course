"""Runs the Lab 13 experiments in the TRIK 2D model and stores the logs in sim_logs/.

    python scripts/run_sim_experiments.py

Each experiment = lab13_sim.qrs with a few init lines changed. For every run two files are kept:
    sim_logs/<name>.txt        the program's own log (mtp_log.txt), exactly as written in the simulator
    sim_logs/<name>_truth.csv  the simulator's true pose of the axle midpoint (t_ms, x_cm, y_cm, heading_deg)

Needs TRIK Studio's 2D-model (set TRIK_STUDIO_DIR). TRIK_SIM may name another command that behaves
like the skill's sim.py (on Linux the headless "checker" build needs --platform minimal).
"""
import os
import shlex
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
LAB = HERE.parent
sys.path.insert(0, str(HERE))
import make_programs  # noqa: E402

SIM = shlex.split(os.environ.get("TRIK_SIM", "%s %s" % (
    sys.executable, LAB.parents[1] / "trik-studio-skill" / "trik-studio" / "scripts" / "sim.py")))

GAINS = {  # robot units: KRHO, KALPHA, KBETA
    "A_stable": (0.42, 2.77, -1.04),
    "B_kbeta0": (0.42, 2.77, 0),
    "C_kalpha_lt_krho": (0.42, 0.35, -1.04),
    "D_not_strong": (0.42, 2.77, -2.77),
}

EXPERIMENTS = {
    # the digits with the three ways to handle the corners
    "sim_91_corner0_turn": {"ROUTE": 1, "CORNER": 0},
    "sim_91_corner1_bisector": {"ROUTE": 1, "CORNER": 1},
    "sim_91_corner2_pose": {"ROUTE": 1, "CORNER": 2},
}
for name, (kr, ka, kb) in GAINS.items():
    # test pose 1: (0.5, 0.5, 0) - the four gain sets look different
    EXPERIMENTS["sim_test1_" + name] = {"ROUTE": 0, "KRHO": kr, "KALPHA": ka, "KBETA": kb,
                                        "X_test": 0.5, "Y_test": 0.5, "TH_test": 0, "TLIM": 60000}
for name in ("A_stable", "D_not_strong"):
    kr, ka, kb = GAINS[name]
    # test pose 2: (0.6, 0, pi/2) - large beta, shows the strong-stability margin
    EXPERIMENTS["sim_test2_" + name] = {"ROUTE": 0, "KRHO": kr, "KALPHA": ka, "KBETA": kb,
                                        "X_test": 0.6, "Y_test": 0, "TH_test": "pi / 2", "TLIM": 60000}


def main(only=None):
    out = LAB / "sim_logs"
    out.mkdir(exist_ok=True)
    for name, ov in EXPERIMENTS.items():
        if only and name not in only:
            continue
        with tempfile.TemporaryDirectory() as tmp:
            prog = Path(tmp) / (name + ".qrs")
            make_programs.build("sim", prog, ov)
            work = Path(tmp) / "work"
            res = subprocess.run(SIM + ["run", str(prog), "--mode", "diagram", "--timeout", "240",
                                        "--workdir", str(work), "--csv", str(out / (name + "_truth.csv"))],
                                 capture_output=True, text=True)
            log = work / "mtp_log.txt"
            if not log.exists():
                print(res.stdout[-2000:], res.stderr[-2000:])
                raise SystemExit("no log for " + name)
            shutil.copy(log, out / (name + ".txt"))
            summary = [l for l in res.stdout.splitlines() if l.startswith(("robot:", "  end", "  moved"))]
            print(name, "|", " | ".join(s.strip() for s in summary))


if __name__ == "__main__":
    main(sys.argv[1:] or None)
