"""Lab 12 runner on the real TRIK robot (works offline, like run_labs.py).

    python run_lab12.py --ip 192.168.50.198                  # all steps in order
    python run_lab12.py --ip 192.168.50.198 --only base1     # one step again

For every step: read the instructions, put the robot on A, press Enter. The script builds the run's JS
(lab12_build.py) if needed, starts it, waits until the log is complete, copies it to ./logs/kf_<run>.txt
and asks for the tape-measured end pose and notes (./logs/notes.json). Nothing is deleted.
"""
import argparse, json, subprocess, sys, time
from pathlib import Path
import run_labs as R                       # trik(), ask(), notes file

HERE = Path(__file__).resolve().parent
LOGS = R.LOGS

FIELD = ("Field: 12 markers, two cells 0.5 m wide x 1.0 m high (rows 0, 0.5, 1.0 m), cell 2 starts at x = 0.7 m.\n"
         "  Route: 9 = A>B>C>F>E>D>C in cell 1, then diagonal to B of cell 2, 1 = B>C>F. Needs ~1.4 x 1.2 m of floor.")
START = ("Robot: axle midpoint on A of cell 1 (bottom left), facing +x (towards B).\n"
         "  Do NOT touch it for the first 2 s (gyro calibration).")
MEAS = ("After it stops: measure the axle midpoint in the start frame: x to the right along A>B, y up along A>E (cm),\n"
        "  and the heading (deg, 0 = facing +x, + = turned left). The goal is F of cell 2 = (120, 100) cm.")
HAND = ("HAND TURN: the robot stops 5 s at E (top left of the 9, after the top bar).\n"
        "  Within those 5 s: lift it, turn it ~20 deg to ITS LEFT, put it down on the same spot, let go.\n"
        "  Partner: note roughly how many degrees.")
STEPS = [
    ("cal", "Calibration check (motors off, 60 s)", "Robot anywhere on the floor. Nobody touches the robot or the table for 65 s.", True),
    ("base1", "Baseline, run 1", START + "\n  " + MEAS, False),
    ("base2", "Baseline, run 2", START + "\n  " + MEAS, False),
    ("t2_k2_5e-7", "T2: right wheel r x1.05, k2 = 5e-7 (expect a bent path)", START + "\n  " + MEAS, False),
    ("t2_k2_5e-5", "T2: right wheel r x1.05, k2 = 5e-5", START + "\n  " + MEAS, False),
    ("t2_k2_5e-3", "T2b: right wheel r x1.05, k2 = 5e-3", START + "\n  " + MEAS, False),
    ("t4_k2_5e-7", "T4: hand turn at E, travel-scaled Q k2 = 5e-7", START + "\n  " + HAND + "\n  " + MEAS, False),
    ("t4_q_4e-4", "T4: hand turn at E, constant q = 4e-4", START + "\n  " + HAND + "\n  " + MEAS, False),
]


def finished(path, test):
    rows = []
    for l in path.read_text(errors="replace").splitlines():
        if l and (l[0].isdigit() or l[0] == "-"):
            try:
                rows.append([float(v) for v in l.split(",")])
            except ValueError:
                pass
    if len(rows) < 5 or len(rows[-1]) < 14:
        return False, len(rows), 0
    t, k, pL, pR = rows[-1][3], rows[-1][11], rows[-1][12], rows[-1][13]
    done = pL == 0 and pR == 0 and (t >= 60000 if test else k >= 10)
    return done, len(rows), t / 1000


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ip", default="192.168.77.1")
    ap.add_argument("--only", nargs="*")
    a = ap.parse_args()
    print(FIELD)
    print(f"checking robot {a.ip} ...")
    for _ in range(5):
        rc, out = R.trik(a.ip, "status", timeout=40)
        print("  ", out.splitlines()[-1] if out else rc)
        if rc == 0:
            break
        time.sleep(3)
    else:
        sys.exit("robot not reachable - joined its Wi-Fi? right IP?")

    for key, title, how, test in STEPS:
        if a.only and key not in a.only:
            continue
        js = HERE / f"kf_{key}_91.js"; remote = f"kf_{key}_91.txt"; local = f"kf_{key}.txt"
        if not js.exists():
            subprocess.run([sys.executable, str(HERE / "lab12_build.py"), "--run", key], check=True)
        while True:
            print("\n" + "=" * 70 + f"\n{title}\n  {how}")
            c = R.ask("Enter = start,  s = skip this step,  q = quit: ").lower()
            if c == "q":
                return
            if c == "s":
                break
            rc, out = R.trik(a.ip, "start", str(js), timeout=60)
            print("  " + (out.splitlines()[-1] if out else "?"))
            if rc != 0:
                print("  start failed - check Wi-Fi, then try again"); continue
            t0 = time.time(); done = False
            print("  running ... (calibration 2 s, then it moves)")
            while time.time() - t0 < 300:
                time.sleep(6)
                rc, out = R.trik(a.ip, "pull", remote, str(LOGS), timeout=40)
                p = LOGS / remote
                if rc != 0 or not p.exists():
                    print(f"  {time.time() - t0:5.0f} s  (log not readable yet)"); continue
                done, n, tl = finished(p, test)
                print(f"  {time.time() - t0:5.0f} s  log: {n} lines, t = {tl:.1f} s" + ("  -> finished" if done else ""))
                if done:
                    break
            p = LOGS / remote
            if not p.exists():
                print("  no log - repeat this step"); continue
            if not done:
                print("  log looks incomplete (robot stuck / stopped / time limit?).")
            dst = LOGS / local
            if dst.exists():
                dst.rename(LOGS / (dst.stem + f"_old{int(time.time())}" + dst.suffix))
            p.rename(dst)
            print(f"  saved {dst}")
            nt = R.notes(); rec = nt.get("lab12_" + key, {})
            if not test:
                rec["end_xy_heading"] = R.ask("  measured end  x y heading  (cm cm deg, blank = not measured): ")
            if key.startswith("t4"):
                rec["hand_turn_deg"] = R.ask("  hand turn, deg (blank = unknown): ")
            rec["comment"] = R.ask("  any other note (blank = none): ")
            nt["lab12_" + key] = rec; R.NOTES.write_text(json.dumps(nt, indent=1))
            if R.ask("  repeat this run?  y / Enter = next: ").lower() != "y":
                break
    print("\nAll done. Logs and notes are in", LOGS)


if __name__ == "__main__":
    main()
