"""python go12.py <ip> <run>: start kf_<run>_91.js on the robot, poll its log until finished, save logs/kf_<run>.txt."""
import sys, time
import run_labs as R
from run_lab12 import finished, HERE, LOGS

ip, key = sys.argv[1], sys.argv[2]
js = HERE / f"kf_{key}_91.js"; remote = f"kf_{key}_91.txt"; local = LOGS / f"kf_{key}.txt"
test = key == "cal"
for _ in range(4):
    rc, out = R.trik(ip, "start", str(js), timeout=60)
    if rc == 0:
        break
    time.sleep(2)
print(key, "->", out.splitlines()[-1] if out else rc, flush=True)
if rc:
    sys.exit(1)
t0 = time.time(); done = False
time.sleep(15)
while time.time() - t0 < 300:
    rc, _ = R.trik(ip, "pull", remote, str(LOGS), timeout=40)
    p = LOGS / remote
    if rc == 0 and p.exists():
        done, n, tl = finished(p, test)
        print(f"{time.time() - t0:5.0f}s  {n} lines  t={tl:.1f}s" + ("  FINISHED" if done else ""), flush=True)
        if done:
            break
    else:
        print(f"{time.time() - t0:5.0f}s  (no log yet / link down)", flush=True)
    time.sleep(6)
p = LOGS / remote
if p.exists():
    if local.exists():
        local.rename(LOGS / (local.stem + f"_old{int(time.time())}" + local.suffix))
    p.replace(local)
    print("saved", local, "complete" if done else "INCOMPLETE")
