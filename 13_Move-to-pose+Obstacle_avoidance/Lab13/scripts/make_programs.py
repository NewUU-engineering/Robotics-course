"""Builds the Lab 13 block programs (real robot and 2D model) from one block spec.

    python scripts/make_programs.py            # writes lab13_real.qrs and lab13_sim.qrs next to scripts/

Needs the trik-studio skill (trik-studio-skill/trik-studio/scripts/qrs_tool.py in this repository).
The Lab 11 projects are used as templates, so the robot configuration and the 2D world stay the same.
"""
import json
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
LAB = HERE.parent
REPO = LAB.parents[1]
QRS_TOOL = REPO / "trik-studio-skill" / "trik-studio" / "scripts" / "qrs_tool.py"
TEMPLATE = {
    "real": REPO / "11_Complementary_filtering" / "Lab11" / "complementary_filter.qrs",
    "sim": REPO / "11_Complementary_filtering" / "Lab11" / "complementary_filter_sim.qrs",
}

# Robot-specific constants. Everything else is identical in both programs.
ROBOT = {
    "real": """-- robot: geometry, m (Lab 10: r = 4.2 cm fits the gyro)
r = 0.042
B = 0.194
-- motor gain on the floor: wheel rad/s per 1 % of power
-- (Lab 10/11 logs, 25..40 %) and start-up boost DZ, %
G = 0.13
DZ = 10
-- turn in place (Lab 10 values)
ALIGN = 0.07
KT = 40
TMIN = 20
TMAX = 30
-- gyro (Lab 9): sign (+1 = CCW), scale factor
GS = 1
sgyr = 0.0016
-- motor polarity: +power -> encoders count down
PM = -1""",
    "sim": """-- robot: 2D model geometry, m
r = 0.028
B = 0.154
-- 2D model motor: wheel rad/s per 1 % (measured), no dead zone
G = 0.096
DZ = 0
-- turn in place
ALIGN = 0.07
KT = 40
TMIN = 8
TMAX = 20
-- 2D model gyro is CW-positive, ideal scale
GS = -1
sgyr = 0
-- motor polarity
PM = 1""",
}

INIT = """-- ===== Lab 13: move to pose + EKF, digits 9 1 =====
-- ROUTE 1 = digits "91", ROUTE 0 = one test pose
ROUTE = 1
-- corners: 0 = turn in place, 1 = bisector heading,
-- 2 = outgoing heading (pure move to pose)
CORNER = 0
-- gains, robot units: v = KRHO*rho (m/s),
-- w = KALPHA*alpha + KBETA*beta (rad/s)
KRHO = 0.42
KALPHA = 2.77
KBETA = -1.04
-- max wheel speed, m/s (both wheels scaled together)
VW = 0.12
-- reach tolerance: waypoint / last point, m
EPS = {EPS}
EPS_END = 0.02
-- ROUTE 0 test pose: m, m, rad
X_test = 0.5
Y_test = 0.5
TH_test = 0
-- EKF (Lab 12 baseline): Q wheel slip k2 (m),
-- R gyro drift n2*t + sb2*t^2, P0 heading
k2 = 0.00005
n2 = 0.00000003
sb2 = 0.00000076
P22_0 = 0.0003
{ROBOT}
-- gyro timestamp unit (s), calibration time (s)
TICK = 0.000256
T_CAL = 10
-- give up after TLIM ms
TLIM = 150000
-- waypoints "91", m. Start (0, 0, 0): axle on the
-- bottom of the 9's stem, facing up the stem (+x)
X_ref = {{0, 0.6, 0.6, 0.3, 0.3, 0, 0.6, 0.515}}
Y_ref = {{0, 0, 0.3, 0.3, 0, -0.3, -0.3, -0.215}}
N = ROUTE * 8 + (1 - ROUTE) * 2
CW = CORNER / 2
TURN = max(0, 1 - CORNER)
-- state
i = 1
mode = 0
act = 1
hold = 0
x = 0
y = 0
course = 0
course_g = 0
course_odom = 0
prev_l = 0
prev_r = 0
P02 = 0
P12 = 0
P22 = P22_0
pL = 0
pR = 0
n1 = 0
s1 = 0
q1 = 0
m1 = 0
sd1 = 0
n2c = 0
s2 = 0
nrej = 0
buf = ""
n = 0"""

CAL_ADD = """gc = gyroscope[2] / 1000
-- stage 1, first 3 s: plain mean m1, std sd1
p1 = max(0, sgn(3000 - time() + tc))
n1 = n1 + p1
s1 = s1 + p1 * gc
q1 = q1 + p1 * gc * gc
m1 = s1 / max(1, n1)
sd1 = sqrt(max(0, q1 / max(1, n1) - m1 * m1))
-- stage 2: keep samples within 4 sd of m1
ok = (1 - p1) * max(0, sgn(4 * sd1 + 0.02 - abs(gc - m1)))
n2c = n2c + ok
s2 = s2 + ok * gc
nrej = nrej + (1 - p1) * (1 - ok)"""

B0 = """-- gyro offset b0 (deg/s): mean of the stage-2 samples
b0 = s2 / max(1, n2c)
ts0 = gyroscope[3]
t0 = time()
hdr = "# ROUTE=" .. ROUTE .. " CORNER=" .. CORNER .. " KRHO=" .. KRHO .. " KALPHA=" .. KALPHA .. " KBETA=" .. KBETA
hdr = hdr .. " VW=" .. VW .. " EPS=" .. EPS .. " EPS_END=" .. EPS_END .. " X_test=" .. X_test .. " Y_test=" .. Y_test .. " TH_test=" .. TH_test
hdr = hdr .. " k2=" .. k2 .. " n2=" .. n2 .. " sb2=" .. sb2 .. " P22_0=" .. P22_0 .. " r=" .. r .. " B=" .. B .. " G=" .. G .. " DZ=" .. DZ
hdr = hdr .. " b0=" .. b0 .. " sd=" .. sd1 .. " ncal=" .. n2c .. " nrej=" .. nrej .. " GS=" .. GS .. " sgyr=" .. sgyr .. " TICK=" .. TICK .. "\\n"
hdr = hdr .. "t,ts,i,mode,encL,encR,gz,x,y,course,course_odom,course_g,P02,P12,P22,R,innov,S,newz,K02,K12,K22,rho,alpha,beta,thg,pL,pR\\n\""""

SENSE = """-- 1) gyro course: integrate the calibrated rate
g = gyroscope
dt = (g[3] - ts0) * TICK
ts0 = g[3]
-- newz = 1 if the gyro sent a new sample
newz = max(0, sgn(dt))
gz = g[2]
course_g = course_g + GS * (gz / 1000 - b0) / (1 + sgyr) * dt * pi / 180
-- 2) encoder odometry: wheel arcs of this step
el = encoder4
er = encoder3
theta_l = el * pi / 180
theta_r = er * pi / 180
d_l = (theta_l - prev_l) * r
d_r = (theta_r - prev_r) * r
prev_l = theta_l
prev_r = theta_r
ds = (d_r + d_l) / 2
dth = (d_r - d_l) / B
course_odom = course_odom + dth"""

EKF = """-- PREDICT  x- = f(x, u),  P- = F P F' + Q
-- F = [1 0 -ds*sin; 0 1 ds*cos; 0 0 1], H = [0 0 1]:
-- only the 3rd column of P (P02, P12, P22) is needed
sth2 = k2 * (abs(d_r) + abs(d_l)) / (B * B)
ssth = k2 * (abs(d_r) - abs(d_l)) / (2 * B)
x = x + ds * cos(course)
y = y + ds * sin(course)
P02 = P02 - ds * sin(course) * P22 + cos(course) * ssth
P12 = P12 + ds * cos(course) * P22 + sin(course) * ssth
P22 = P22 + sth2
course = course + dth
-- UPDATE with z = course_g (gyro course), only
-- when a new gyro sample came (newz = 1): a sample
-- used twice would shrink P twice (2D model: the
-- sensors refresh every 20 ms, the loop is 10 ms)
-- R floor 1e-8 keeps S > 0 at t = 0
tk = (time() - t0) / 1000
R = n2 * tk + sb2 * tk * tk + 0.00000001
ei = course_g - course
innov = newz * atan2(sin(ei), cos(ei))
S = P22 + R
K02 = P02 / S
K12 = P12 / S
K22 = P22 / S
x = x + K02 * innov
y = y + K12 * innov
course = course + K22 * innov
P02 = P02 - newz * K02 * P22
P12 = P12 - newz * K12 * P22
P22 = P22 - newz * K22 * P22"""

CTRL = """-- goal pose (gx, gy, thg) of waypoint k
k = min(i, N - 1)
kn = min(k + 1, N - 1)
gx = ROUTE * X_ref[k] + (1 - ROUTE) * X_test
gy = ROUTE * Y_ref[k] + (1 - ROUTE) * Y_test
th_in = atan2(gy - ROUTE * Y_ref[k - 1], gx - ROUTE * X_ref[k - 1])
th_out = atan2(Y_ref[kn] - Y_ref[k], X_ref[kn] - X_ref[k])
last = max(0, sgn(k - N + 2))
dio = th_out - th_in
thg = ROUTE * (th_in + (1 - last) * CW * atan2(sin(dio), cos(dio))) + (1 - ROUTE) * TH_test
-- polar errors rho, alpha, beta
dx = gx - x
dy = gy - y
rho = sqrt(dx * dx + dy * dy)
ea = atan2(dy, dx) - course
alpha = atan2(sin(ea), cos(ea))
eb = thg - course - alpha
beta = atan2(sin(eb), cos(eb))
-- waypoint logic, 0/1 flags (no if in blocks)
act = act * max(0, sgn(N - i)) * max(0, sgn(TLIM - time() + t0))
epsk = (1 - last) * EPS + last * EPS_END
reach = act * (1 - mode) * max(0, sgn(epsk - rho))
i = i + reach
mode = max(mode, reach * TURN * (1 - last))
-- mode 1: turn in place to the new segment
kk = min(i, N - 1)
et = atan2(Y_ref[kk] - Y_ref[kk - 1], X_ref[kk] - X_ref[kk - 1]) - course
e_turn = atan2(sin(et), cos(et))
mode = mode * max(0, sgn(abs(e_turn) - ALIGN))
act = act * max(0, sgn(N - i))
hold = hold + 1 - act
-- move-to-pose law (robot units)
v = KRHO * rho * cos(alpha)
w = KALPHA * alpha + KBETA * beta
vR = v + w * B / 2
vL = v - w * B / 2
sc = max(1, max(abs(vR), abs(vL)) / VW)
-- wheel m/s -> power %: / (r * G), + start-up boost
uR = vR / sc / (r * G) + DZ * sgn(vR)
uL = vL / sc / (r * G) + DZ * sgn(vL)
ut = sgn(e_turn) * min(TMAX, TMIN + KT * abs(e_turn))
pR = act * ((1 - mode) * uR + mode * ut)
pL = act * ((1 - mode) * uL - mode * ut)
-- log line (P after the update, K of this step)
tt = time() - t0
buf = buf .. tt .. "," .. ts0 .. "," .. i .. "," .. mode .. "," .. el .. "," .. er .. "," .. gz
buf = buf .. "," .. x .. "," .. y .. "," .. course .. "," .. course_odom .. "," .. course_g
buf = buf .. "," .. P02 .. "," .. P12 .. "," .. P22 .. "," .. R .. "," .. innov .. "," .. S .. "," .. newz
buf = buf .. "," .. K02 .. "," .. K12 .. "," .. K22 .. "," .. rho .. "," .. alpha .. "," .. beta .. "," .. thg
buf = buf .. "," .. pL .. "," .. pR .. "\\n"
n = n + 1"""

COMMENTS = {
    "c1": "1. SETUP (init)\nROUTE 1 = digits 91, 0 = test pose\nCORNER 0 turn / 1 bisector / 2 pose\nGains in robot units (1/s):\nKRHO, KALPHA, KBETA\nEKF: k2, n2, sb2, P22_0",
    "c2": "2. GYRO CALIBRATION (Lab 11)\nT_CAL s at rest. First 3 s: mean m1,\nstd sd1. Rest: mean of samples within\nm1 +- 4 sd1 -> b0. Do not touch.",
    "c3": "3. ONE LOOP (Timer 10 ms)\nsense -> ekf -> ctrl -> motors\n-> log (every 100 passes)\nuntil hold = 15 passes after the end",
    "c_sense": "SENSE\ngyro course course_g\n+ wheel arcs d_l, d_r\nds = (d_r + d_l)/2\ndth = (d_r - d_l)/B",
    "c_ekf": "EKF (Lab 12)\npredict: x, y, course by odometry,\nP02, P12, P22 grow (F P F' + Q)\nupdate (new gyro sample only):\ninnov = z - course,\nS = P22 + R, K = P(:,3)/S",
    "c_ctrl": "MOVE TO POSE\nrho, alpha, beta -> v, w\nv = KRHO rho cos(alpha)\nw = KALPHA alpha + KBETA beta\nreach -> next waypoint;\nCORNER 0: turn in place",
    "c6": "Log lines collect in buf,\nwritten to mtp_log.txt\nevery 100 passes.",
    "c7": "4. FINISH\nmotors off, last block, sync",
}


def spec(robot):
    eps = "0.03" if robot == "real" else "0.02"
    blocks = [
        {"id": "start", "type": "InitialNode", "x": 0, "y": 0},
        {"id": "init", "type": "Function", "x": 170, "y": 0,
         "props": {"Body": INIT.format(EPS=eps, ROBOT=ROBOT[robot])}},
        {"id": "rm", "type": "TrikRemoveFile", "x": 340, "y": 0, "props": {"File": "mtp_log.txt"}},
        {"id": "msg_cal", "type": "TrikPrintText", "x": 510, "y": 0,
         "props": {"PrintText": "calibrating: do not touch", "Evaluate": "false", "Redraw": "true",
                   "XCoordinateText": "1", "YCoordinateText": "1", "FontSize": "20"}},
        {"id": "tc0", "type": "Function", "x": 680, "y": 0, "props": {"Body": "tc = time()"}},
        {"id": "cal", "type": "PreconditionalLoop", "x": 850, "y": 0,
         "props": {"Condition": "time() - tc < T_CAL * 1000"}},
        {"id": "cal_add", "type": "Function", "x": 850, "y": 130, "props": {"Body": CAL_ADD}},
        {"id": "cal_tick", "type": "Timer", "x": 1020, "y": 130, "props": {"Delay": "10"}},
        {"id": "b0", "type": "Function", "x": 1020, "y": 0, "props": {"Body": B0}},
        {"id": "hdr", "type": "TrikWriteToFile", "x": 1190, "y": 0, "props": {"File": "mtp_log.txt", "Text": "hdr"}},
        {"id": "clr", "type": "TrikV62ClearEncoder", "x": 1360, "y": 0, "props": {"Ports": "E3, E4"}},
        {"id": "loop", "type": "PreconditionalLoop", "x": 0, "y": 300, "props": {"Condition": "hold < 15"}},
        {"id": "sense", "type": "Function", "x": 170, "y": 300, "props": {"Body": SENSE}},
        {"id": "ekf", "type": "Function", "x": 340, "y": 300, "props": {"Body": EKF}},
        {"id": "ctrl", "type": "Function", "x": 510, "y": 300, "props": {"Body": CTRL}},
        {"id": "mR", "type": "TrikV6EnginesForward", "x": 680, "y": 300, "props": {"Ports": "M3", "Power": "PM * pR"}},
        {"id": "mL", "type": "TrikV6EnginesForward", "x": 850, "y": 300, "props": {"Ports": "M4", "Power": "PM * pL"}},
        {"id": "full", "type": "IfBlock", "x": 1020, "y": 300, "props": {"Condition": "n >= 100"}},
        {"id": "write", "type": "TrikWriteToFile", "x": 1020, "y": 430, "props": {"File": "mtp_log.txt", "Text": "buf"}},
        {"id": "clear", "type": "Function", "x": 1190, "y": 430, "props": {"Body": "buf = \"\"\nn = 0"}},
        {"id": "fi", "type": "FiBlock", "x": 1190, "y": 300},
        {"id": "tick", "type": "Timer", "x": 1360, "y": 300, "props": {"Delay": "10"}},
        {"id": "stop", "type": "TrikV6EnginesStop", "x": 170, "y": 620, "props": {"Ports": "M3, M4", "Mode": "float"}},
        {"id": "last", "type": "TrikWriteToFile", "x": 340, "y": 620, "props": {"File": "mtp_log.txt", "Text": "buf"}},
        {"id": "sync", "type": "TrikSystem", "x": 510, "y": 620,
         "props": {"Command": "script.system(\"sync\", true);", "Code": "true", "Evaluate": "false"}},
        {"id": "done", "type": "TrikPrintText", "x": 680, "y": 620,
         "props": {"PrintText": "done", "Evaluate": "false", "Redraw": "true",
                   "XCoordinateText": "1", "YCoordinateText": "1", "FontSize": "20"}},
        {"id": "end", "type": "FinalNode", "x": 850, "y": 620},
    ]
    cpos = {"c1": (0, -190), "c2": (680, -190), "c3": (0, 450), "c_sense": (170, 450),
            "c_ekf": (340, 470), "c_ctrl": (510, 450), "c6": (1190, 540), "c7": (1020, 620)}
    for cid, text in COMMENTS.items():
        blocks.append({"id": cid, "type": "CommentBlock", "x": cpos[cid][0], "y": cpos[cid][1],
                       "props": {"Comment": text}})
    links = [
        ["start", "init"], ["init", "rm"], ["rm", "msg_cal"], ["msg_cal", "tc0"], ["tc0", "cal"],
        {"from": "cal", "to": "cal_add", "guard": "iteration", "fromPort": 2.5, "toPort": 0.5},
        ["cal_add", "cal_tick"],
        {"from": "cal_tick", "to": "cal", "fromPort": 0.5, "toPort": 1.5},
        {"from": "cal", "to": "b0", "guard": "", "fromPort": 1.5, "toPort": 3.5},
        ["b0", "hdr"], ["hdr", "clr"],
        {"from": "clr", "to": "loop", "fromPort": 2.5, "toPort": 0.5},
        {"from": "loop", "to": "sense", "guard": "iteration", "fromPort": 1.5, "toPort": 3.5},
        ["sense", "ekf"], ["ekf", "ctrl"], ["ctrl", "mR"], ["mR", "mL"], ["mL", "full"],
        {"from": "full", "to": "write", "guard": "true", "fromPort": 2.5, "toPort": 0.5},
        {"from": "full", "to": "fi", "guard": "false", "fromPort": 1.5, "toPort": 3.5},
        ["write", "clear"],
        {"from": "clear", "to": "fi", "fromPort": 1.5, "toPort": 2.5},
        ["fi", "tick"],
        {"from": "tick", "to": "loop", "fromPort": 0.5, "toPort": 0.5},
        {"from": "loop", "to": "stop", "guard": "", "fromPort": 2.5, "toPort": 3.5},
        ["stop", "last"], ["last", "sync"], ["sync", "done"], ["done", "end"],
        {"from": "c1", "to": "init", "fromPort": 2.5, "toPort": 0.5},
        {"from": "c2", "to": "cal", "fromPort": 2.5, "toPort": 0.5},
        {"from": "c3", "to": "loop", "fromPort": 0.5, "toPort": 2.5},
        {"from": "c_sense", "to": "sense", "fromPort": 0.5, "toPort": 2.5},
        {"from": "c_ekf", "to": "ekf", "fromPort": 0.5, "toPort": 2.5},
        {"from": "c_ctrl", "to": "ctrl", "fromPort": 0.5, "toPort": 2.5},
        {"from": "c6", "to": "clear", "fromPort": 0.5, "toPort": 2.5},
        {"from": "c7", "to": "stop", "fromPort": 3.5, "toPort": 1.5},
    ]
    return {"blocks": blocks, "links": links}


def build(robot, out, overrides=None):
    s = spec(robot)
    if overrides:  # used for the simulator experiments: replace "NAME = value" lines in init
        body = s["blocks"][1]["props"]["Body"].split("\n")
        for name, value in overrides.items():
            hits = [j for j, line in enumerate(body) if line.split("=")[0].strip() == name]
            if not hits:
                raise SystemExit("no init line for %s" % name)
            body[hits[0]] = "%s = %s" % (name, value)
        s["blocks"][1]["props"]["Body"] = "\n".join(body)
    tmp = Path(out).with_suffix(".json")
    tmp.write_text(json.dumps(s, indent=1))
    subprocess.run([sys.executable, str(QRS_TOOL), "build", str(tmp), "-o", str(out),
                    "--template", str(TEMPLATE[robot]), "--drop-code"], check=True)
    tmp.unlink()


if __name__ == "__main__":
    build("real", LAB / "lab13_real.qrs")
    build("sim", LAB / "lab13_sim.qrs")
