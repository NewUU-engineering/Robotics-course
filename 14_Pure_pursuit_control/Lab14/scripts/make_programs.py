"""Builds the Lab 14 block programs (real robot and 2D model) from one block spec.

    python scripts/make_programs.py            # writes lab14_real.qrs and lab14_sim.qrs next to scripts/

The calibration, sense and EKF blocks are the same as in Lab 13 (imported from
13_Move-to-pose+Obstacle_avoidance/Lab13/scripts/make_programs.py); only init, the lookahead blocks and ctrl differ.
"""
import json
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
LAB = HERE.parent
REPO = LAB.parents[1]
import importlib.util  # noqa: E402

_spec = importlib.util.spec_from_file_location(
    "lab13_programs", REPO / "13_Move-to-pose+Obstacle_avoidance" / "Lab13" / "scripts" / "make_programs.py")
lab13 = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(lab13)

QRS_TOOL = lab13.QRS_TOOL
TEMPLATE = lab13.TEMPLATE

ROBOT = {
    "real": lab13.ROBOT["real"].replace("-- turn in place (Lab 10 values)\nALIGN = 0.07\nKT = 40\nTMIN = 20\nTMAX = 30\n", ""),
    "sim": lab13.ROBOT["sim"].replace("-- turn in place\nALIGN = 0.07\nKT = 40\nTMIN = 8\nTMAX = 20\n", ""),
}

INIT = """-- ===== Lab 14: pure pursuit + EKF, digits 9 1 =====
-- lookahead distance, m
LD = 0.10
-- robot speed, m/s (constant)
V = 0.10
-- max wheel speed, m/s (both wheels scaled together)
VW = 0.14
-- stop within EPS_END of the last point, m
EPS_END = 0.02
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
-- path "91": polyline, m. Start (0, 0, 0): axle on the
-- bottom of the 9's stem, facing up the stem (+x)
X_ref = {{0, 0.6, 0.6, 0.3, 0.3, 0, 0.6, 0.515}}
Y_ref = {{0, 0, 0.3, 0.3, 0, -0.3, -0.3, -0.215}}
NP = 8
last_seg = NP - 2
-- state
seg = 0
t2 = 0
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

B0 = """-- gyro offset b0 (deg/s): mean of the stage-2 samples
b0 = s2 / max(1, n2c)
ts0 = gyroscope[3]
t0 = time()
hdr = "# LD=" .. LD .. " V=" .. V .. " VW=" .. VW .. " EPS_END=" .. EPS_END
hdr = hdr .. " k2=" .. k2 .. " n2=" .. n2 .. " sb2=" .. sb2 .. " P22_0=" .. P22_0 .. " r=" .. r .. " B=" .. B .. " G=" .. G .. " DZ=" .. DZ
hdr = hdr .. " b0=" .. b0 .. " sd=" .. sd1 .. " ncal=" .. n2c .. " nrej=" .. nrej .. " GS=" .. GS .. " sgyr=" .. sgyr .. " TICK=" .. TICK .. "\\n"
hdr = hdr .. "t,ts,seg,encL,encR,gz,x,y,course,course_odom,course_g,P02,P12,P22,R,innov,S,newz,K02,K12,K22,x_la,y_la,t2,alpha,kappa,cte,pL,pR\\n\""""

LA = """-- lookahead point: where the circle of radius LD
-- around the robot crosses segment seg (forward root)
x1 = X_ref[seg]
y1 = Y_ref[seg]
sx = X_ref[seg + 1] - x1
sy = Y_ref[seg + 1] - y1
fx = x1 - x
fy = y1 - y
qa = sx * sx + sy * sy
qb = 2 * (fx * sx + fy * sy)
qc = fx * fx + fy * fy - LD * LD
-- no crossing (robot farther than LD): disc = 0,
-- t2 = foot of the perpendicular on the line
disc = max(qb * qb - 4 * qa * qc, 0)
t2 = (sqrt(disc) - qb) / (2 * qa)
x_la = x1 + t2 * sx
y_la = y1 + t2 * sy"""

CTRL = """-- arc through the lookahead point
ea = atan2(y_la - y, x_la - x) - course
alpha = atan2(sin(ea), cos(ea))
kappa = 2 * sin(alpha) / LD
-- signed distance from the current segment (left +)
cte = (sx * (y - y1) - sy * (x - x1)) / sqrt(qa)
-- end: on the last segment and at the last point,
-- or past its end (u_end >= 1)
gx = X_ref[NP - 1]
gy = Y_ref[NP - 1]
dist_goal = sqrt((gx - x) * (gx - x) + (gy - y) * (gy - y))
ex = gx - X_ref[NP - 2]
ey = gy - Y_ref[NP - 2]
u_end = ((x - X_ref[NP - 2]) * ex + (y - Y_ref[NP - 2]) * ey) / (ex * ex + ey * ey)
onlast = max(0, sgn(seg - last_seg + 1))
fin = onlast * max(max(0, sgn(EPS_END - dist_goal)), max(0, sgn(u_end - 1)))
act = act * (1 - fin) * max(0, sgn(TLIM - time() + t0))
hold = hold + 1 - act
-- wheel speeds v*(1 +- kappa*B/2), scaled to VW
vR = V * (1 + kappa * B / 2)
vL = V * (1 - kappa * B / 2)
sc = max(1, max(abs(vR), abs(vL)) / VW)
-- wheel m/s -> power %: / (r * G), + start-up boost
pR = act * (vR / sc / (r * G) + DZ * sgn(vR))
pL = act * (vL / sc / (r * G) + DZ * sgn(vL))
-- log line (P after the update, K of this step)
tt = time() - t0
buf = buf .. tt .. "," .. ts0 .. "," .. seg .. "," .. el .. "," .. er .. "," .. gz
buf = buf .. "," .. x .. "," .. y .. "," .. course .. "," .. course_odom .. "," .. course_g
buf = buf .. "," .. P02 .. "," .. P12 .. "," .. P22 .. "," .. R .. "," .. innov .. "," .. S .. "," .. newz
buf = buf .. "," .. K02 .. "," .. K12 .. "," .. K22 .. "," .. x_la .. "," .. y_la .. "," .. t2
buf = buf .. "," .. alpha .. "," .. kappa .. "," .. cte .. "," .. pL .. "," .. pR .. "\\n"
n = n + 1"""

COMMENTS = {
    "c1": "1. SETUP (init)\nLD lookahead, V speed, VW wheel limit\npath: polyline X_ref, Y_ref (91)\nEKF: k2, n2, sb2, P22_0",
    "c2": "2. GYRO CALIBRATION (Lab 11)\nT_CAL s at rest. First 3 s: mean m1,\nstd sd1. Rest: mean of samples within\nm1 +- 4 sd1 -> b0. Do not touch.",
    "c3": "3. ONE LOOP (Timer 10 ms)\nsense -> ekf -> lookahead\n-> ctrl -> motors -> log\nuntil hold = 15 passes after the end",
    "c_sense": "SENSE\ngyro course course_g\n+ wheel arcs d_l, d_r\nds = (d_r + d_l)/2\ndth = (d_r - d_l)/B",
    "c_ekf": "EKF (Lab 12)\npredict: x, y, course by odometry,\nP02, P12, P22 grow (F P F' + Q)\nupdate (new gyro sample only):\ninnov = z - course,\nS = P22 + R, K = P(:,3)/S",
    "c_la": "LOOKAHEAD\ncircle (robot, LD) x segment seg:\nforward crossing t2 in 0..1\nt2 > 1: crossing past the end\n-> next segment (loop)",
    "c_ctrl": "PURE PURSUIT\nalpha to the lookahead point\nkappa = 2 sin(alpha) / LD\nvR,L = V (1 +- kappa B/2)\nstop at the end of the path",
    "c6": "Log lines collect in buf,\nwritten to pp_log.txt\nevery 100 passes.",
    "c7": "4. FINISH\nmotors off, last block, sync",
}


def spec(robot):
    s13 = lab13.spec(robot)
    by_id = {b["id"]: b for b in s13["blocks"]}
    keep = ["start", "rm", "msg_cal", "tc0", "cal", "cal_add", "cal_tick", "hdr", "clr", "loop", "sense", "ekf",
            "mR", "mL", "full", "write", "clear", "fi", "tick", "stop", "last", "sync", "done", "end"]
    blocks = [dict(by_id[k]) for k in keep]
    for b in blocks:
        b["props"] = dict(b.get("props", {}))
        if b["props"].get("File") == "mtp_log.txt":
            b["props"]["File"] = "pp_log.txt"
    blocks += [
        {"id": "init", "type": "Function", "x": 170, "y": 0, "props": {"Body": INIT.format(ROBOT=ROBOT[robot])}},
        {"id": "b0", "type": "Function", "x": 1020, "y": 0, "props": {"Body": B0}},
        {"id": "la", "type": "Function", "x": 510, "y": 300, "props": {"Body": LA}},
        {"id": "adv", "type": "PreconditionalLoop", "x": 680, "y": 300,
         "props": {"Condition": "(t2 > 1) and (seg < last_seg)"}},
        {"id": "inc", "type": "Function", "x": 680, "y": 170, "props": {"Body": "seg = seg + 1"}},
        {"id": "ctrl", "type": "Function", "x": 850, "y": 300, "props": {"Body": CTRL}},
    ]
    # shift motors, log and timer one column right to make room for the lookahead blocks
    for b in blocks:
        if b["id"] in ("mR", "mL", "full", "write", "clear", "fi", "tick"):
            b["x"] += 340
    cpos = {"c1": (0, -190), "c2": (680, -190), "c3": (0, 450), "c_sense": (170, 450), "c_ekf": (340, 470),
            "c_la": (510, 450), "c_ctrl": (850, 450), "c6": (1530, 540), "c7": (1020, 620)}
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
        ["sense", "ekf"], ["ekf", "la"], ["la", "adv"],
        {"from": "adv", "to": "inc", "guard": "iteration", "fromPort": 0.5, "toPort": 2.5},
        {"from": "inc", "to": "la", "fromPort": 3.5, "toPort": 0.5},
        {"from": "adv", "to": "ctrl", "guard": "", "fromPort": 1.5, "toPort": 3.5},
        ["ctrl", "mR"], ["mR", "mL"], ["mL", "full"],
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
        {"from": "c_la", "to": "la", "fromPort": 0.5, "toPort": 2.5},
        {"from": "c_ctrl", "to": "ctrl", "fromPort": 0.5, "toPort": 2.5},
        {"from": "c6", "to": "clear", "fromPort": 0.5, "toPort": 2.5},
        {"from": "c7", "to": "stop", "fromPort": 3.5, "toPort": 1.5},
    ]
    return {"blocks": blocks, "links": links}


def build(robot, out, overrides=None):
    s = spec(robot)
    if overrides:
        init = next(b for b in s["blocks"] if b["id"] == "init")
        body = init["props"]["Body"].split("\n")
        for name, value in overrides.items():
            hits = [j for j, line in enumerate(body) if line.split("=")[0].strip() == name]
            if not hits:
                raise SystemExit("no init line for %s" % name)
            body[hits[0]] = "%s = %s" % (name, value)
        init["props"]["Body"] = "\n".join(body)
    tmp = Path(out).with_suffix(".json")
    tmp.write_text(json.dumps(s, indent=1))
    subprocess.run([sys.executable, str(QRS_TOOL), "build", str(tmp), "-o", str(out),
                    "--template", str(TEMPLATE[robot]), "--drop-code"], check=True)
    tmp.unlink()


if __name__ == "__main__":
    build("real", LAB / "lab14_real.qrs")
    build("sim", LAB / "lab14_sim.qrs")
