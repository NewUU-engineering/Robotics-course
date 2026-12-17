"""Lab 12 program as a small set of edits to the professor's Trajectory_Kalman_filter.qrs.

    python lab12_minimal.py                  # Lab12/Trajectory_Kalman_filter_91.qrs (robot) + ..._sim.qrs (2D model)
    python lab12_minimal.py --run base1      # robot_runs_91/min_base1_91.qrs + .js with that run's settings
    python lab12_minimal.py --sim DIR        # 2D-model variants of all runs into DIR
    python lab12_minimal.py --diff           # print the changes, block by block

Every edit is listed in edits() as (block, old text, new text); anything not listed is the original.
"""
import argparse, copy, difflib, json, subprocess, sys, tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
LAB = ROOT / "12_Kalman_filtering" / "Lab12"
ORIG = ROOT / "12_Kalman_filtering" / "Trajectory_Kalman_filter.qrs"
SKILL = ROOT / "trik-studio-skill" / "trik-studio" / "scripts"

REAL = dict(r="0.042", B="0.194")
SIM = dict(r="0.028", B="0.154")

BASE = dict(P22="0.0003", k2="0.00005", q="0", N2="0.00000003", SB2="0.00000076", R_const="0",
            theta0="0", bias_on="1", extra_bias="0", pause_node="0", rf=1.0)
RUNS = {
    "base1": {}, "base2": {},
    "t2_k2_5e-7": dict(rf=1.05, k2="0.0000005"), "t2_k2_5e-5": dict(rf=1.05), "t2_k2_5e-3": dict(rf=1.05, k2="0.005"),
    "t4_k2_5e-7": dict(k2="0.0000005", pause_node="4"), "t4_q_4e-4": dict(k2="0", q="0.0004", pause_node="4"),
}


def edits(rb, st):
    r_r = f"{float(rb['r']) * st['rf']:.5f}".rstrip("0")
    return [
        # 1. filter settings: the values of README section 3, all in this block
        ("function9", "P22 = 0.0001\nQ = 0.0004\nR = 0.000025", f"""-- filter settings: a test changes only these
P22 = {st['P22']} -- P0
k2 = {st['k2']} -- Q from wheel travel
q = {st['q']} -- constant Q
N2 = {st['N2']} -- growing R
SB2 = {st['SB2']}
R_const = {st['R_const']} -- constant R
theta0 = {st['theta0']} -- start heading, deg
bias_on = {st['bias_on']} -- 1 = remove gyro bias
extra_bias = {st['extra_bias']} -- mdeg/s
pause_node = {st['pause_node']} -- wait 5 s at this point, 0 = never
gyro_sum = 0
n = 0
t0 = time()"""),
        # 2. robot size, route of the digits 9 and 1, start of the clock and of the log
        ("function1", "course = 0.0;", "course = theta0 * pi / 180;"),
        ("function1", "r = 0.028;\nB= 0.154;", f"r = {rb['r']};\nr_r = {r_r}; -- right wheel (T2: 5 % larger)\nB= {rb['B']};"),
        ("function1", "X_ref = {0.5, 0.5, 0, 0};\nY_ref = {0, 0.5, 0.5, 0};",
         "-- digit 9, then digit 1\nX_ref = {0.5, 0.5, 0.5, 0, 0, 0.5, 1.2, 1.2, 1.2};\nY_ref = {0, 0.5, 1, 1, 0.5, 0.5, 0, 0.5, 1};"),
        ("function1", "prev_time = time();",
         "bias = bias_on * gyro_sum / n - extra_bias;\nt0 = time();\nprev_time = 0;\npause_end = 0;\nstr = \"\";"),
        # 3. gyro: bias removed, time counted from the start
        ("function6", "gyro = gyroscope[2] ;", "gyro = gyroscope[2] - bias;"),
        ("function6", "t = time(); -- reading internal time", "t = time() - t0; -- time from the start"),
        # 4. odometry: the right wheel has its own radius
        ("function2", "path = (theta_r  + theta_l) * r / 2 * pi / 180;", "path = (theta_r * r_r + theta_l * r) / 2 * pi / 180;"),
        ("function2", "course_odom = (theta_r  - theta_l) * r  / B * pi / 180;", "course_odom = (theta_r * r_r - theta_l * r) / B * pi / 180;"),
        # 5. filter: Q from the wheel travel, R from the time
        ("function7", "ds = path - prev_path\n", """ds = path - prev_path
dth = course_odom - prev_course_odom
dr = ds + dth * B / 2 -- travel of each wheel
dl = ds - dth * B / 2
Q = q + k2 * (abs(dr) + abs(dl)) / B ^ 2
Qs = k2 * (abs(dr) - abs(dl)) / (2 * B)
R = R_const + N2 * t / 1000 + SB2 * (t / 1000) ^ 2
"""),
        ("function7", "P02 = P02 - ds * sin(course) * P22\n", "P02 = P02 - ds * sin(course) * P22 + cos(course) * Qs\n"),
        ("function7", "P12 = P12 + ds * cos(course) * P22\n", "P12 = P12 + ds * cos(course) * P22 + sin(course) * Qs\n"),
        ("function7", "course = course + (course_odom - prev_course_odom)", "course = course + dth"),
        # 6. log: nine columns, collected in str and written once at the end
        ("function4", 'str = theta_l .. "," .. theta_r .. "," .. gyro .. "," .. t .. "\\n";',
         'str = str .. theta_l .. "," .. theta_r .. "," .. gyro .. "," .. t;\n'
         'str = str .. "," .. x .. "," .. y .. "," .. course .. "," .. P22 .. "," .. innov .. "\\n";\n'
         'go = max(0, sgn(t - pause_end)); -- 0 while waiting'),
        # 7. 5 s pause at a chosen point
        ("function3", "i = i +1;", "i = i +1;\npause_end = t + 5000 * max(0, 1 - abs(i - pause_node));"),
        ("trikv6enginesforward1", "control_r", "go * control_r"),
        ("trikv6enginesforward2", "control_l", "go * control_l"),
        # 8. loops: nine points, and a point is reached only by distance
        ("preconditionalloop2", "i < 4", "i < 9"),
        ("preconditionalloop1", "(distance > threshold) and (abs(courseAngle) > threshold)", "distance > threshold"),
    ]


PROP = {"Function": "Body", "PreconditionalLoop": "Condition", "TrikV6EnginesForward": "Power"}


def tool(*a):
    r = subprocess.run([sys.executable, *map(str, a)], capture_output=True, text=True, encoding="utf-8")
    if r.returncode:
        sys.exit(r.stdout + r.stderr)
    return r.stdout


def original():
    with tempfile.TemporaryDirectory() as td:
        f = Path(td) / "o.json"
        tool(SKILL / "qrs_tool.py", "dump", ORIG, "-o", f)
        return json.loads(f.read_text(encoding="utf-8"))


def spec(rb, st):
    d = copy.deepcopy(original())
    by = {b["id"]: b for b in d["blocks"]}
    for bid, old, new in edits(rb, st):
        p, key = by[bid]["props"], PROP[by[bid]["type"]]
        assert p[key].count(old) == 1, (bid, old)
        p[key] = p[key].replace(old, new)
    # the unused second route (not connected in the original) is dropped
    d["blocks"] = [b for b in d["blocks"] if b["id"] != "function8"]
    # new blocks: 2 s gyro calibration (three) and motors off (one)
    d["blocks"] += [
        dict(id="cal", type="PreconditionalLoop", x=-250, y=225, props=dict(Condition="time() - t0 < 2000")),
        dict(id="cal_sum", type="Function", x=-375, y=225, props=dict(Body="gyro_sum = gyro_sum + gyroscope[2]\nn = n + 1")),
        dict(id="cal_timer", type="Timer", x=-375, y=125, props=dict(Delay="10")),
        dict(id="stop", type="TrikV6EnginesStop", x=-25, y=425, props=dict(Mode="float", Ports="M3, M4")),
        dict(id="c_cal", type="CommentBlock", x=-375, y=325, props=dict(Comment="Gyro calibration, 2 s")),
    ]
    by["trikwritetofile1"].update(x=-25, y=525)          # moved out of the loop
    by["finalnode1"].update(x=-25, y=625)
    cut = {("function9", "function1"), ("preconditionalloop2", "finalnode1"),
           ("trikv6enginesforward2", "trikwritetofile1"), ("trikwritetofile1", "timer1")}
    d["links"] = [l for l in d["links"] if (l["from"], l["to"]) not in cut]
    d["links"] += [["function9", "cal"], ["cal", "cal_sum", "iteration"], ["cal_sum", "cal_timer"], ["cal_timer", "cal"],
                   ["cal", "function1"], ["trikv6enginesforward2", "timer1"],
                   ["preconditionalloop2", "stop"], ["stop", "trikwritetofile1"], ["trikwritetofile1", "finalnode1"],
                   ["c_cal", "cal_sum"]]
    return d


def build(rb, st, out):
    with tempfile.TemporaryDirectory() as td:
        f = Path(td) / "s.json"
        f.write_text(json.dumps(spec(rb, st), ensure_ascii=False), encoding="utf-8")
        tool(SKILL / "qrs_tool.py", "build", f, "-o", out, "--template", ORIG, "--drop-code")
    print("built", out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", nargs="*"); ap.add_argument("--sim"); ap.add_argument("--diff", action="store_true")
    a = ap.parse_args()
    if a.diff:
        o = {b["id"]: b for b in original()["blocks"]}
        for b in spec(REAL, BASE)["blocks"]:
            key = PROP.get(b["type"])
            if key and b["id"] in o and o[b["id"]]["props"][key] != b["props"][key]:
                print(f"\n== {b['id']}")
                for l in difflib.ndiff(o[b["id"]]["props"][key].splitlines(), b["props"][key].splitlines()):
                    if l[0] in "+-":
                        print(l)
    elif a.sim:
        for n, s in RUNS.items():
            build(SIM, {**BASE, **s}, Path(a.sim) / f"min_sim_{n}.qrs")
    elif a.run:
        for n in a.run:
            q = HERE / f"min_{n}_91.qrs"
            build(REAL, {**BASE, **RUNS[n]}, q)
            tool(SKILL / "sim.py", "gen", q, "--lang", "javascript", "-o", q.with_suffix(".js"))
    else:
        build(REAL, BASE, LAB / "Trajectory_Kalman_filter_91.qrs")
        build(SIM, BASE, LAB / "Trajectory_Kalman_filter_91_sim.qrs")


if __name__ == "__main__":
    main()
