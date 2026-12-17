"""Runs the Lab 14 experiments in the TRIK 2D model and stores the logs in sim_logs/.

    python scripts/run_sim_experiments.py

  sim_pp_LD<cm>.txt   pure pursuit (lab14_sim.qrs) with lookahead LD = 3, 6, 10, 15, 25 cm
  sim_gtg_91.txt      go-to-goal through the same waypoints: the Lab 13 program with KBETA = 0
(+ *_truth.csv = the simulator's true pose). Move to pose on the same digits is in ../../13_*/Lab13/sim_logs/.
Needs TRIK Studio's 2D-model; TRIK_SIM may name a sim.py-compatible command (see the Lab 13 script).
"""
import importlib.util
import os
import shlex
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
LAB = HERE.parent
REPO = LAB.parents[1]


def _load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


lab14 = _load("lab14_programs", HERE / "make_programs.py")
lab13 = _load("lab13_programs", REPO / "13_Move-to-pose+Obstacle_avoidance" / "Lab13" / "scripts" / "make_programs.py")

SIM = shlex.split(os.environ.get("TRIK_SIM", "%s %s" % (
    sys.executable, REPO / "trik-studio-skill" / "trik-studio" / "scripts" / "sim.py")))

EXPERIMENTS = {"sim_pp_LD%02d" % round(100 * ld): (lab14, {"LD": ld}, "pp_log.txt") for ld in (0.03, 0.06, 0.10, 0.15, 0.25)}
EXPERIMENTS["sim_gtg_91"] = (lab13, {"ROUTE": 1, "CORNER": 2, "KBETA": 0}, "mtp_log.txt")


def main(only=None):
    out = LAB / "sim_logs"
    out.mkdir(exist_ok=True)
    for name, (mod, ov, logname) in EXPERIMENTS.items():
        if only and name not in only:
            continue
        with tempfile.TemporaryDirectory() as tmp:
            prog = Path(tmp) / (name + ".qrs")
            mod.build("sim", prog, ov)
            work = Path(tmp) / "work"
            res = subprocess.run(SIM + ["run", str(prog), "--mode", "diagram", "--timeout", "240",
                                        "--workdir", str(work), "--csv", str(out / (name + "_truth.csv"))],
                                 capture_output=True, text=True)
            log = work / logname
            if not log.exists():
                print(res.stdout[-2000:], res.stderr[-2000:])
                raise SystemExit("no log for " + name)
            shutil.copy(log, out / (name + ".txt"))
            summary = [l for l in res.stdout.splitlines() if l.startswith(("robot:", "  moved"))]
            print(name, "|", " | ".join(s.strip() for s in summary))


if __name__ == "__main__":
    main(sys.argv[1:] or None)
