"""Build the Lab 12 (EKF) block programs and per-run variants.

    python lab12_build.py                       # Lab12/kalman_filter.qrs (real) + kalman_filter_sim.qrs (2D model)
    python lab12_build.py --run base1           # robot_runs_91/kf_base1_91.js (+ .qrs) with that run's settings
    python lab12_build.py --list                # the runs and their settings

The diagram is written as a JSON spec and built with trik-studio-skill's qrs_tool.py (never raw XML).
Every run changes only variables of the `init` block (the README's "one initialisation block" rule).
"""
import argparse, json, re, subprocess, sys, tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
LAB = ROOT / "12_Kalman_filtering" / "Lab12"
SKILL = ROOT / "trik-studio-skill" / "trik-studio" / "scripts"
TPL_REAL = ROOT / "11_Complementary_filtering" / "Lab11" / "complementary_filter.qrs"
TPL_SIM = ROOT / "11_Complementary_filtering" / "Lab11" / "complementary_filter_sim.qrs"

# ---------------------------------------------------------------- robot constants
REAL = dict(r="0.042", B="0.194", GS="1", PM="1", TMIN="20", VMIN="25",
            r_note="-- wheel radius and track, m (Lab 9/11: r = 4.2 cm fits the gyro)",
            gs_note="-- real gyro is CCW-positive (Lab 9)",
            pm_note="-- motor polarity: +1 if +power makes the encoders count up\n-- (differs between robots: probe it first)")
SIM = dict(r="0.028", B="0.154", GS="-1", PM="1", TMIN="12", VMIN="20",
           r_note="-- wheel radius and track, m (2D model robot)",
           gs_note="-- 2D model gyro is CW-positive",
           pm_note="-- motor polarity (+1 normal)")

# ---------------------------------------------------------------- settings of every run
BASE = dict(QMODE="0", k2="0.00005", q="0.0004", RMODE="1", N2="0.00000003", SB2="0.00000076", Rc="0.0007",
            P22_0="0.0003", theta0="0", RF="1", BIAS_ON="1", extra_bias="0", PAUSE="-1", TEST="0", LOG="kf_log.txt")
RUNS = {
    "cal":   dict(TEST="1", note="calibration check: motors off, 60 s still"),
    "base1": dict(note="baseline (README section 3), run 1"),
    "base2": dict(note="baseline, run 2"),
    # T2 / T2b: wrong motion model (r 10 % too large), three process noises
    "t2_k2_5e-7": dict(k2="0.0000005", RF="1.05", note="T2: right wheel r x1.05, k2 = 5e-7"),
    "t2_k2_5e-5": dict(k2="0.00005", RF="1.05", note="T2: right wheel r x1.05, k2 = 5e-5"),
    "t2_k2_5e-3": dict(k2="0.005", RF="1.05", note="T2b: right wheel r x1.05, k2 = 5e-3"),
    # T4: hand rotation while the robot waits 5 s at route index 4 (node E, top left of the 9)
    "t4_k2_5e-7": dict(k2="0.0000005", PAUSE="4", note="T4: pause at E, k2 = 5e-7"),
    "t4_q_4e-4":  dict(QMODE="1", q="0.0004", PAUSE="4", note="T4: pause at E, constant q = 4e-4"),
    # T1 / T3 on the robot (they can also be replayed on a baseline log)
    "t1_p_1e-6": dict(theta0="10", RMODE="0", Rc="0.0007", P22_0="0.000001", note="T1: theta0 = 10 deg, P22_0 = 1e-6"),
    "t1_p_3e-2": dict(theta0="10", RMODE="0", Rc="0.0007", P22_0="0.03", note="T1: theta0 = 10 deg, P22_0 = 3e-2"),
    "t3_bias":   dict(BIAS_ON="0", extra_bias="0.5", note="T3: no bias calibration, +0.5 deg/s"),
}


def init_body(rb, st):
    return f"""-- ===== 1. SETUP: everything a run changes is here =====
-- student ID: last two digits = the two seven-segment digits
ID = 91
-- process noise Q: QMODE 0 = travel-scaled (k2, m)
-- QMODE 1 = constant q per step (rad^2)
QMODE = {st['QMODE']}
k2 = {st['k2']}
q = {st['q']}
-- measurement noise R: RMODE 1 = growing N2*t + SB2*t^2
-- RMODE 0 = constant Rc (rad^2)
RMODE = {st['RMODE']}
N2 = {st['N2']}
SB2 = {st['SB2']}
Rc = {st['Rc']}
-- initial heading variance (rad^2), initial estimate (deg)
P22_0 = {st['P22_0']}
theta0 = {st['theta0']}
-- gyro: BIAS_ON 1 = subtract the calibrated b0
-- extra_bias (deg/s) is added to the gyro rate
BIAS_ON = {st['BIAS_ON']}
extra_bias = {st['extra_bias']}
-- route index where the robot waits 5 s (-1 = never)
PAUSE = {st['PAUSE']}
-- TEST 1 = calibration check: motors off, 60 s still
TEST = {st['TEST']}
-- gyro calibration at rest, s (README: 2 s)
T_CAL = 2
{rb['r_note']}
r = {rb['r']}
B = {rb['B']}
-- right wheel radius factor (T2: wrong motion model)
RF = {st['RF']}
{rb['gs_note']}
GS = {rb['GS']}
-- gyro scale factor (Lab 9)
s = 0.0016
{rb['pm_note']}
PM = {rb['PM']}
-- field: cell width, row spacing, x of cell 2 (m)
CW = 0.5
ROW = 0.5
CELL2 = 0.7
-- seven-segment routes, nodes A0 B1 C2 D3 E4 F5
-- (A B bottom, D C middle, E F top; left, right)
RT = {{0, 1, 2, 5, 4, 3, 0, 1, 2, 5, 4, 5, 2, 3, 0, 1, 0, 1, 2, 3, 2, 5, 4, 4, 3, 2, 5, 2, 1, 5, 4, 3, 2, 1, 0, 5, 4, 3, 0, 1, 2, 3, 4, 5, 2, 1, 2, 1, 0, 3, 4, 5, 2, 3, 0, 1, 2, 5, 4, 3, 2}}
OFF = {{0, 7, 10, 16, 23, 29, 35, 42, 46, 54}}
LEN = {{7, 3, 6, 7, 6, 6, 7, 4, 8, 7}}
NXu = {{0, 1, 1, 0, 0, 1}}
NYu = {{0, 0, 1, 1, 2, 2}}
dg1 = floor(ID / 10) - 10 * floor(ID / 100)
dg2 = ID - 10 * floor(ID / 10)
L1 = LEN[dg1]
NWP = L1 + LEN[dg2]
-- the robot starts on A: skip the first node if it is A
k = 1 - min(1, RT[OFF[dg1]])
-- controller (m, %)
EPS = 0.05
EON = 0.01
ALIGN = 0.07
TMIN = {rb['TMIN']}
TMAX = 30
KT = 40
VMIN = {rb['VMIN']}
VMAX = 40
KV = 200
KH = 35
DFADE = 0.15
-- give up after TLIM ms
TLIM = 200000
-- state: pose, gyro heading z, covariance column 3
x = 0
y = 0
course = theta0 * pi / 180
z = 0
P02 = 0
P12 = 0
P22 = P22_0
innov = 0
Sv = 0
Kt = 0
el = 0
er = 0
elp = 0
erp = 0
tp = 0
drive = 0
hold = 0
pz = -1
pL = 0
pR = 0
n1 = 0
s1 = 0
q1 = 0
buf = ""
n = 0"""


STEP = """-- time since the start, gyro heading z
tt = time() - t0
dt = (tt - tp) / 1000
tp = tt
gz = gyroscope[2]
wg = GS * (gz / 1000 - BIAS_ON * b0 + extra_bias) / (1 + s) * pi / 180
z = z + wg * dt
-- encoders -> wheel travel this step, m
el = encoder4
er = encoder3
dl = (el - elp) * pi / 180 * r
dr = (er - erp) * pi / 180 * r * RF
elp = el
erp = er
ds = (dl + dr) / 2
dth = (dr - dl) / B
-- EKF predict (F, G at the old course)
c = cos(course)
sn = sin(course)
x = x + ds * c
y = y + ds * sn
course = course + dth
Qt = QMODE * q + (1 - QMODE) * k2 * (abs(dr) + abs(dl)) / (B * B)
Qs = (1 - QMODE) * k2 * (abs(dr) - abs(dl)) / (2 * B)
P02 = P02 - ds * sn * P22 + c * Qs
P12 = P12 + ds * c * P22 + sn * Qs
P22 = P22 + Qt"""

UPDATE = """-- R: gyro drift grows with time, or constant
ts = tt / 1000
Rv = RMODE * (N2 * ts + SB2 * ts * ts) + (1 - RMODE) * Rc
-- innovation: gyro heading - predicted course
innov = z - course
innov = atan2(sin(innov), cos(innov))
Sv = max(P22 + Rv, 0.000000000001)
Kx = P02 / Sv
Ky = P12 / Sv
Kt = P22 / Sv
x = x + Kx * innov
y = y + Ky * innov
course = course + Kt * innov
P02 = P02 - Kx * P22
P12 = P12 - Ky * P22
P22 = P22 - Kt * P22"""

CTRL = """-- waypoint k of the route (cell 1 digit, then cell 2)
act = (1 - TEST) * max(0, sgn(NWP - k)) * max(0, sgn(TLIM - tt))
kk = min(k, NWP - 1)
first = max(0, sgn(L1 - kk))
node = RT[OFF[dg1] + kk + (1 - first) * (OFF[dg2] - OFF[dg1] - L1)]
xr = NXu[node] * CW + (1 - first) * CELL2
yr = NYu[node] * ROW
dx = xr - x
dy = yr - y
distance = sqrt(dx * dx + dy * dy)
-- rem = distance left along the course
rem = dx * cos(course) + dy * sin(course)
e = atan2(dy, dx) - course
courseAngle = atan2(sin(e), cos(e))
-- turn until aligned, then drive (latched)
ok = max(0, sgn(ALIGN - abs(courseAngle)))
drive = max(drive, ok)
-- reached: within EPS and on top of it, or passed it
near = max(0, sgn(EPS - distance))
ontop = max(0, sgn(EON - rem))
passed = max(0, sgn(0 - EPS - rem))
reach = act * drive * min(1, near * ontop + passed)
-- wait 5 s at waypoint PAUSE
pz = max(pz, reach * (1 - min(1, abs(k - PAUSE))) * (tt + 5000))
k = k + reach
drive = drive * (1 - reach)
act = act * max(0, sgn(NWP - k)) * (1 - max(0, sgn(pz - tt)))
fin = max(1 - max(0, sgn(NWP - k)), max(0, sgn(tt - TLIM)))
hold = hold + (1 - TEST) * fin + TEST * max(0, sgn(tt - 60000))
ut = sgn(courseAngle) * min(TMAX, TMIN + KT * abs(courseAngle))
v = min(VMAX, max(VMIN, KV * rem)) * max(0, cos(courseAngle))
w = max(0 - TMAX, min(TMAX, KH * courseAngle)) * min(1, distance / DFADE)
pL = act * ((1 - drive) * (0 - ut) + drive * (v - w))
pR = act * ((1 - drive) * ut + drive * (v + w))
buf = buf .. el .. "," .. er .. "," .. gz .. "," .. tt .. "," .. x .. "," .. y .. "," .. course .. "," .. P22 .. "," .. innov
buf = buf .. "," .. Sv .. "," .. Kt .. "," .. k .. "," .. pL .. "," .. pR .. "," .. z .. "\\n"
n = n + 1"""

CAL_ADD = """-- gyro rate at rest, deg/s
gc = gyroscope[2] / 1000
n1 = n1 + 1
s1 = s1 + gc
q1 = q1 + gc * gc"""

B0 = """-- bias b0 = mean rate at rest (deg/s)
b0 = s1 / max(1, n1)
sd = sqrt(max(0, q1 / max(1, n1) - b0 * b0))
hdr = "# ID=" .. ID .. " QMODE=" .. QMODE .. " k2=" .. k2 .. " q=" .. q .. " RMODE=" .. RMODE .. " N2=" .. N2 .. " SB2=" .. SB2 .. " Rc=" .. Rc
hdr = hdr .. " P22_0=" .. P22_0 .. " theta0=" .. theta0 .. " BIAS_ON=" .. BIAS_ON .. " extra_bias=" .. extra_bias .. " PAUSE=" .. PAUSE
hdr = hdr .. " TEST=" .. TEST .. " T_CAL=" .. T_CAL .. " b0=" .. b0 .. " sd=" .. sd .. " ncal=" .. n1 .. " r=" .. r .. " RF=" .. RF .. " B=" .. B
hdr = hdr .. " s=" .. s .. " GS=" .. GS .. " CW=" .. CW .. " ROW=" .. ROW .. " CELL2=" .. CELL2 .. "\\n"
hdr = hdr .. "theta_l,theta_r,gyro,t,x,y,course,P22,innov,S,K,k,pL,pR,z\\n\""""

T0 = """-- t = 0: encoders just cleared, robot still
t0 = time()"""


def spec(rb, st):
    log = st["LOG"]
    blocks = [
        dict(id="start", type="InitialNode", x=0, y=0),
        dict(id="init", type="Function", x=170, y=0, props=dict(Body=init_body(rb, st))),
        dict(id="rm", type="TrikRemoveFile", x=340, y=0, props=dict(File=log)),
        dict(id="msg_cal", type="TrikPrintText", x=510, y=0,
             props=dict(Evaluate="false", FontSize="20", PrintText="calibrating: do not touch", Redraw="true",
                        XCoordinateText="1", YCoordinateText="1")),
        dict(id="tc0", type="Function", x=680, y=0, props=dict(Body="tc = time()")),
        dict(id="cal", type="PreconditionalLoop", x=850, y=0, props=dict(Condition="time() - tc < T_CAL * 1000")),
        dict(id="cal_add", type="Function", x=850, y=130, props=dict(Body=CAL_ADD)),
        dict(id="cal_tick", type="Timer", x=1020, y=130, props=dict(Delay="10")),
        dict(id="b0", type="Function", x=1020, y=0, props=dict(Body=B0)),
        dict(id="hdr", type="TrikWriteToFile", x=1190, y=0, props=dict(File=log, Text="hdr")),
        dict(id="clr", type="TrikV62ClearEncoder", x=1360, y=0, props=dict(Ports="E3, E4")),
        dict(id="t0", type="Function", x=1530, y=0, props=dict(Body=T0)),
        dict(id="loop", type="PreconditionalLoop", x=0, y=300, props=dict(Condition="hold < 15")),
        dict(id="step", type="Function", x=170, y=300, props=dict(Body=STEP)),
        dict(id="upd", type="Function", x=340, y=300, props=dict(Body=UPDATE)),
        dict(id="ctrl", type="Function", x=510, y=300, props=dict(Body=CTRL)),
        dict(id="mR", type="TrikV6EnginesForward", x=680, y=300, props=dict(Ports="M3", Power="PM * pR")),
        dict(id="mL", type="TrikV6EnginesForward", x=850, y=300, props=dict(Ports="M4", Power="PM * pL")),
        dict(id="full", type="IfBlock", x=1020, y=300, props=dict(Condition="n >= 5000")),
        dict(id="write", type="TrikWriteToFile", x=1020, y=430, props=dict(File=log, Text="buf")),
        dict(id="clear", type="Function", x=1190, y=430, props=dict(Body='buf = ""\nn = 0')),
        dict(id="fi", type="FiBlock", x=1190, y=300),
        dict(id="tick", type="Timer", x=1360, y=300, props=dict(Delay="10")),
        dict(id="stop", type="TrikV6EnginesStop", x=170, y=620, props=dict(Mode="float", Ports="M3, M4")),
        dict(id="last", type="TrikWriteToFile", x=340, y=620, props=dict(File=log, Text="buf")),
        dict(id="sync", type="TrikSystem", x=510, y=620,
             props=dict(Code="true", Command='script.system("sync", true);', Evaluate="false")),
        dict(id="done", type="TrikPrintText", x=680, y=620,
             props=dict(Evaluate="false", FontSize="20", PrintText="done", Redraw="true",
                        XCoordinateText="1", YCoordinateText="1")),
        dict(id="end", type="FinalNode", x=850, y=620),
        # comments
        dict(id="c1", type="CommentBlock", x=0, y=-190, props=dict(Comment=(
            "1. SETUP (one block)\nID -> two digits -> route.\nQ, R, P0, theta0, bias switch,\n"
            "extra_bias, PAUSE, TEST: every\nintervention changes only these."))),
        dict(id="c2", type="CommentBlock", x=680, y=-190, props=dict(Comment=(
            "2. GYRO CALIBRATION\nT_CAL = 2 s at rest: b0 = mean rate.\nBIAS_ON = 0 skips it (T3).\n"
            "Header line: all settings + b0."))),
        dict(id="c3", type="CommentBlock", x=0, y=430, props=dict(Comment=(
            "3. ONE LOOP\nstep: gyro heading z, encoders,\nEKF predict (x, y, course, P)\n"
            "upd: EKF update with z\nctrl: turn, then drive to\nwaypoint k"))),
        dict(id="c4", type="CommentBlock", x=170, y=600, props=dict(Comment=(
            "predict: P02 -= ds sin*P22 + cos*Qs\n         P12 += ds cos*P22 + sin*Qs\n         P22 += Qt\n"
            "update:  S = P22 + R, K = P_2/S\n         x += K*innov, P -= K*P22"))),
        dict(id="c5", type="CommentBlock", x=510, y=600, props=dict(Comment=(
            "waypoint reached: within 5 cm and\non top (1 cm along the course),\nor passed. "
            "At k = PAUSE the motors\nstop for 5 s (T4: turn it by hand)."))),
        dict(id="c6", type="CommentBlock", x=1190, y=530, props=dict(Comment=(
            "Log lines collect in buf, written\nonce, after the run. Columns:\ntheta_l,theta_r,gyro,t,x,y,course,\n"
            "P22,innov,S,K,k,pL,pR,z"))),
        dict(id="c7", type="CommentBlock", x=1020, y=620, props=dict(Comment="4. FINISH\nmotors off, last block, sync")),
    ]
    L = lambda a, b, g="", fp=1.5, tp=3.5: {"from": a, "to": b, "guard": g, "fromPort": fp, "toPort": tp}
    links = [
        L("start", "init"), L("init", "rm"), L("rm", "msg_cal"), L("msg_cal", "tc0"), L("tc0", "cal"),
        L("cal", "cal_add", "iteration", 2.5, 0.5), L("cal_add", "cal_tick"), L("cal_tick", "cal", "", 0.5, 1.5),
        L("cal", "b0"), L("b0", "hdr"), L("hdr", "clr"), L("clr", "t0"), L("t0", "loop", "", 2.5, 0.5),
        L("loop", "step", "iteration"), L("step", "upd"), L("upd", "ctrl"), L("ctrl", "mR"), L("mR", "mL"),
        L("mL", "full"), L("full", "write", "true", 2.5, 0.5), L("full", "fi", "false"), L("write", "clear"),
        L("clear", "fi", "", 0.5, 2.5), L("fi", "tick"), L("tick", "loop", "", 0.5, 0.5),
        L("loop", "stop", "", 2.5, 3.5), L("stop", "last"), L("last", "sync"), L("sync", "done"), L("done", "end"),
        L("c1", "init", "", 2.5, 0.5), L("c2", "cal", "", 2.5, 0.5), L("c3", "loop", "", 0.5, 2.5),
        L("c4", "step", "", 0.5, 2.5), L("c5", "ctrl", "", 0.5, 2.5), L("c6", "full", "", 0.5, 2.5),
        L("c7", "stop", "", 3.5, 1.5),
    ]
    return {"blocks": blocks, "links": links}


def build(rb, st, out, template):
    with tempfile.TemporaryDirectory() as td:
        sp = Path(td) / "spec.json"
        sp.write_text(json.dumps(spec(rb, st), ensure_ascii=False, indent=1), encoding="utf-8")
        r = subprocess.run([sys.executable, str(SKILL / "qrs_tool.py"), "build", str(sp), "-o", str(out),
                            "--template", str(template), "--drop-code"], capture_output=True, text=True)
        if r.returncode:
            sys.exit(r.stdout + r.stderr)
        if r.stderr.strip():
            print(r.stderr.strip())
    print("built", out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", nargs="*", help="build robot JS for these runs (robot_runs_91/kf_<run>_91.js)")
    ap.add_argument("--sim", nargs="*", help="build 2D-model variants of these runs into a folder")
    ap.add_argument("--out", default=str(HERE), help="folder for --run/--sim output")
    ap.add_argument("--list", action="store_true")
    a = ap.parse_args()
    if a.list:
        for k, v in RUNS.items():
            print(f"{k:12s} {v['note']}")
        return
    if a.run is None and a.sim is None:
        LAB.mkdir(parents=True, exist_ok=True)
        build(REAL, BASE, LAB / "kalman_filter.qrs", TPL_REAL)
        build(SIM, BASE, LAB / "kalman_filter_sim.qrs", TPL_SIM)
        return
    out = Path(a.out); out.mkdir(parents=True, exist_ok=True)
    for name in a.sim or []:
        st = {**BASE, **RUNS[name], "LOG": f"kf_sim_{name}.txt"}
        build(SIM, st, out / f"kf_sim_{name}.qrs", TPL_SIM)
    for name in a.run or []:
        st = {**BASE, **RUNS[name], "LOG": f"kf_{name}_91.txt"}
        q = out / f"kf_{name}_91.qrs"
        build(REAL, st, q, TPL_REAL)
        js = out / f"kf_{name}_91.js"
        r = subprocess.run([sys.executable, str(SKILL / "sim.py"), "gen", str(q), "--lang", "javascript", "-o", str(js)],
                           capture_output=True, text=True)
        if r.returncode:
            sys.exit(r.stdout + r.stderr)
        print("compiled", js)


if __name__ == "__main__":
    main()
