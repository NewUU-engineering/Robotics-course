"""Offline runner for Lab 10 + Lab 11 on the TRIK robot (works without internet).

    python run_labs.py                 # robot at 192.168.77.1 (TRIK hotspot)
    python run_labs.py --ip 192.168.50.221
    python run_labs.py --only cf_098   # one step again

For every step: read the instructions, put the robot on the tape, press Enter. The script uploads and
starts the program, waits until the log is complete, copies it into ./logs and asks for your notes.
Logs and notes stay in ./logs; nothing is deleted.
"""
import argparse, json, subprocess, sys, time
from pathlib import Path

HERE = Path(__file__).resolve().parent
TRIK = HERE.parent / "trik-studio-skill/trik-studio/scripts/trik_robot.py"
LOGS = HERE / "logs"; LOGS.mkdir(exist_ok=True)
NOTES = LOGS / "notes.json"

START = ("Robot on the tape start mark (point between the wheels on the cross), facing the start direction.\n"
         "  Do NOT touch it for the first 10 s (gyro calibration).")
MEAS = "After it stops: measure the end point of the axle midpoint: x along the start direction, y to the LEFT (cm), heading (deg, + = turned left)."
DISTURB = ("HAND DISTURBANCE on the first straight (stem of the 9, robot drives to its left from the start):\n"
           "  when it is ~30 cm along it: hold it firmly on the floor ~3 s, rotate it ~45 deg to ITS LEFT, let go.\n"
           "  Partner: film it, note the time (s after the robot started moving) of grab and release.")

STEPS = [
    ("lab10_A", "lab10_A_91.js", "lab10_A_91.csv", "lab10_A.csv", "Lab 10 run A (course from encoders)", START + "\n  " + MEAS, False),
    ("lab10_B", "lab10_B_91.js", "lab10_B_91.csv", "lab10_B.csv", "Lab 10 run B (course from gyro)", START + "\n  " + MEAS, False),
    ("cf_cal", "cf_cal_91.js", "cf_cal_91.txt", "cf_cal.txt", "Lab 11 calibration check (motors off, 70 s)",
     "Robot anywhere on the floor. Nobody touches the robot or the table for 70 s.", True),
    ("cf_098", "cf_098_91.js", "cf_098_91.txt", "cf_098.txt", "Lab 11 run 1, K = 0.98", START + "\n  " + DISTURB + "\n  " + MEAS, False),
    ("cf_050", "cf_050_91.js", "cf_050_91.txt", "cf_050.txt", "Lab 11 run 2, K = 0.5", START + "\n  " + DISTURB + "\n  " + MEAS, False),
    ("cf_002", "cf_002_91.js", "cf_002_91.txt", "cf_002.txt", "Lab 11 run 3, K = 0.02", START + "\n  " + DISTURB + "\n  " + MEAS, False),
]


def trik(ip, *args, timeout=60):
    try:
        r = subprocess.run([sys.executable, str(TRIK), "--ip", ip, *args], capture_output=True, text=True, timeout=timeout)
        return r.returncode, (r.stdout + r.stderr).strip()
    except subprocess.TimeoutExpired:
        return 1, "timeout"


def finished(path, test):
    lines = [l for l in path.read_text().splitlines() if l and l[0].isdigit()]
    if len(lines) < 5:
        return False, len(lines), 0
    try:
        f = lines[-1].split(",")
        t, i, pL, pR = float(f[0]), float(f[2]), float(f[-2]), float(f[-1])
    except (ValueError, IndexError):          # last line still being written
        return False, len(lines), 0
    done = pL == 0 and pR == 0 and (t >= 60000 if test else i >= 8) and len(lines) > 20
    return done, len(lines), t / 1000


def notes():
    return json.loads(NOTES.read_text()) if NOTES.exists() else {}


def ask(prompt):
    try:
        return input(prompt).strip()
    except EOFError:
        return ""


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ip", default="192.168.77.1")
    ap.add_argument("--only", nargs="*")
    a = ap.parse_args()

    print(f"checking robot {a.ip} ...")
    for k in range(5):
        rc, out = trik(a.ip, "status", timeout=40)
        print("  ", out.splitlines()[-1] if out else rc)
        if rc == 0:
            break
        time.sleep(3)
    else:
        sys.exit("robot not reachable - joined its Wi-Fi? right IP?")

    for key, js, remote, local, title, how, test in STEPS:
        if a.only and key not in a.only:
            continue
        while True:
            print("\n" + "=" * 70 + f"\n{title}\n  {how}")
            c = ask("Enter = start,  s = skip this step,  q = quit: ").lower()
            if c == "q":
                return
            if c == "s":
                break
            rc, out = trik(a.ip, "start", str(HERE / js), timeout=60)
            print("  " + (out.splitlines()[-1] if out else "?"))
            if rc != 0:
                print("  start failed - check Wi-Fi, then try again"); continue
            t0 = time.time(); tmp = LOGS / ("_" + local)
            print("  running ... (calibration 10 s, then it moves)")
            done = False
            while time.time() - t0 < 240:
                time.sleep(5)
                rc, out = trik(a.ip, "pull", remote, str(LOGS), timeout=40)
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
                print("  log looks incomplete (robot stuck / stopped?).")
            dst = LOGS / local
            if dst.exists():
                dst.rename(LOGS / (dst.stem + f"_old{int(time.time())}" + dst.suffix))
            p.rename(dst)
            print(f"  saved {dst}")
            nt = notes(); rec = nt.get(key, {})
            if not test:
                rec["end_xy_heading"] = ask("  measured end  x y heading  (cm cm deg, blank = not measured): ")
            if key.startswith("cf_0"):
                rec["disturb_times"] = ask("  hand disturbance  grab release  (s after start of motion, blank = unknown): ")
                rec["behaviour"] = ask("  what did the robot do after you let go? ")
            rec["comment"] = ask("  any other note (blank = none): ")
            nt[key] = rec; NOTES.write_text(json.dumps(nt, indent=1))
            if ask("  repeat this run?  y / Enter = next: ").lower() != "y":
                break
    print("\nAll done. Logs and notes are in", LOGS)


if __name__ == "__main__":
    main()
