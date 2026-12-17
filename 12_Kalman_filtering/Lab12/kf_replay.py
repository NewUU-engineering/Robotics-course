"""kf_replay.py: offline replay of a Lab 12 log (EKF: odometry predict, gyro-heading update).

The replay uses only the first four log columns (theta_l, theta_r in encoder degrees, gyro in mdeg/s, t in ms)
and the settings in the log's '# ...' header line, so it reproduces what the robot computed, and can recompute
the same drive with other Q, R, P0, theta0, bias or a gyro dropout.

    python kf_replay.py kf_base1.txt                         # as driven
    python kf_replay.py kf_base1.txt --q 4e-4 --r 7e-4       # constant Q and R
    python kf_replay.py kf_base1.txt --theta0 10 --r 7e-4 --p22 1e-6    # T1
    python kf_replay.py kf_base1.txt --add-bias 500          # T3: +0.5 deg/s on the gyro
    python kf_replay.py kf_base1.txt --dropout 20 40         # T5: no gyro update for 20-40 s
    python kf_replay.py kf_base1.txt --id 91 --save base1    # base1_route.png, base1_filter.png

As a module (notebook): load(), replay(), route(), summary(), plot_route(), plot_filter().
"""
import argparse, re
from pathlib import Path
import numpy as np

COLS = ["theta_l", "theta_r", "gyro", "t", "x", "y", "course", "P22", "innov", "S", "K", "k", "pL", "pR", "z"]
NODES_X = np.array([0, 1, 1, 0, 0, 1])          # A B C D E F, in cell widths
NODES_Y = np.array([0, 0, 1, 1, 2, 2])          # in row spacings
ROUTES = {0: [0, 1, 2, 5, 4, 3, 0], 1: [1, 2, 5], 2: [4, 5, 2, 3, 0, 1], 3: [0, 1, 2, 3, 2, 5, 4],
          4: [4, 3, 2, 5, 2, 1], 5: [5, 4, 3, 2, 1, 0], 6: [5, 4, 3, 0, 1, 2, 3], 7: [4, 5, 2, 1],
          8: [2, 1, 0, 3, 4, 5, 2, 3], 9: [0, 1, 2, 5, 4, 3, 2]}
SEGMENTS = {0: "abcdef", 1: "bc", 2: "abdeg", 3: "abcdg", 4: "bcfg", 5: "acdfg", 6: "acdefg", 7: "abc",
            8: "abcdefg", 9: "abcdfg"}
SEG_NODES = {"a": (4, 5), "b": (5, 2), "c": (2, 1), "d": (0, 1), "e": (3, 0), "f": (4, 3), "g": (3, 2)}


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def load(path):
    """-> (meta dict from the '# k=v' header, dict of numpy columns)."""
    meta, rows = {}, []
    header = dict(ID=91, QMODE=0, k2=5e-5, q=0.0, RMODE=1, N2=3e-8, SB2=7.6e-7, Rc=0.0, P22_0=3e-4, theta0=0, BIAS_ON=1,
                  extra_bias=0.0, b0=0.0, GS=1, s=0.0, r=0.042, RF=1.0, B=0.194)   # bias is already removed in that log
    for line in open(path, encoding="utf-8", errors="replace"):
        line = line.strip()
        if line.startswith("#"):
            for k, v in re.findall(r"(\w+)=(\S+)", line):
                try:
                    meta[k] = float(v)
                except ValueError:
                    meta[k] = v
        elif line and (line[0].isdigit() or line[0] == "-"):
            try:
                rows.append([float(v) for v in line.split(",")])
            except ValueError:
                pass                                  # a line cut by a power-off
    n = min(len(r) for r in rows) if rows else 0
    a = np.array([r[:n] for r in rows])
    if not meta:
        meta = header
    return meta, {c: a[:, j] for j, c in enumerate(COLS[:n])}


def route(ID=91, CW=0.5, ROW=0.5, CELL2=0.7):
    """Waypoints (x, y) in m, starting at A of cell 1; the start node is dropped if the route begins on A."""
    d1, d2 = (int(ID) // 10) % 10, int(ID) % 10
    pts = [(NODES_X[n] * CW, NODES_Y[n] * ROW) for n in ROUTES[d1]]
    pts += [(NODES_X[n] * CW + CELL2, NODES_Y[n] * ROW) for n in ROUTES[d2]]
    pts = np.array(pts)
    return pts if ROUTES[d1][0] == 0 else np.vstack([[0, 0], pts])


def digit_segments(ID=91, CW=0.5, ROW=0.5, CELL2=0.7):
    """The lit segments of both digits, for drawing: list of ((x0, y0), (x1, y1))."""
    out = []
    for cell, d in enumerate([(int(ID) // 10) % 10, int(ID) % 10]):
        for s in SEGMENTS[d]:
            a, b = SEG_NODES[s]
            out.append(((NODES_X[a] * CW + cell * CELL2, NODES_Y[a] * ROW), (NODES_X[b] * CW + cell * CELL2, NODES_Y[b] * ROW)))
    return out


def replay(meta, d, q=None, k2=None, r=None, n2=None, sb2=None, p22=None, theta0=None, add_bias=0.0,
           bias_on=None, dropout=None, r_wheel=None, B=None, rf=None, inject=None, q0=0.0):
    """Recompute the EKF from the raw columns. Unset options keep the values the robot used (log header).
    q -> constant Q per step; r -> constant R; add_bias in mdeg/s; dropout = (t1, t2) s without gyro updates;
    rf = right-wheel radius factor; inject = (t1, t2, deg): extra gyro rotation spread over t1..t2 s
    (a hand turn the encoders do not see; only the filter is replayed, not the robot's reaction);
    q0 (rad^2/s) adds q0*dt to the heading variance every step, also at rest (README question 3)."""
    rw = meta["r"] if r_wheel is None else r_wheel
    Bw = meta["B"] if B is None else B
    rf = meta.get("RF", 1.0) if rf is None else rf
    qmode = 1 if q is not None else (0 if k2 is not None else int(meta["QMODE"]))
    q = meta["q"] if q is None else q
    k2 = meta["k2"] if k2 is None else k2
    rmode = 0 if r is not None else (1 if (n2 is not None or sb2 is not None) else int(meta["RMODE"]))
    Rc = meta["Rc"] if r is None else r
    n2 = meta["N2"] if n2 is None else n2
    sb2 = meta["SB2"] if sb2 is None else sb2
    p22 = meta["P22_0"] if p22 is None else p22
    th0 = meta["theta0"] if theta0 is None else theta0
    bon = meta["BIAS_ON"] if bias_on is None else bias_on
    b0, GS, s, eb = meta["b0"], meta["GS"], meta["s"], meta.get("extra_bias", 0.0)

    el, er, gz, t = d["theta_l"], d["theta_r"], d["gyro"] + add_bias, d["t"]
    if inject:
        t1, t2, deg = inject
        gz = gz + np.where((t / 1000 >= t1) & (t / 1000 < t2), meta["GS"] * 1000 * deg / (t2 - t1), 0.0)
    n = len(t)
    out = {k: np.zeros(n) for k in ("x", "y", "course", "z", "P22", "innov", "S", "K", "upd",
                                    "x_odo", "y_odo", "th_odo", "x_gyr", "y_gyr")}
    x = y = 0.0; c = np.radians(th0); z = 0.0; P02 = P12 = 0.0; P22 = p22
    xo = yo = tho = 0.0; xg = yg = 0.0; elp = erp = 0.0; tp = 0.0
    for i in range(n):
        tt = t[i]; dt = (tt - tp) / 1000; tp = tt
        wg = GS * (gz[i] / 1000 - bon * b0 + eb) / (1 + s) * np.pi / 180
        zprev = z; z += wg * dt
        dl = (el[i] - elp) * np.pi / 180 * rw; dr = (er[i] - erp) * np.pi / 180 * rw * rf
        elp, erp = el[i], er[i]
        ds, dth = (dl + dr) / 2, (dr - dl) / Bw
        # odometry only and gyro only (same path, other heading)
        xo += ds * np.cos(tho); yo += ds * np.sin(tho); tho += dth
        xg += ds * np.cos(zprev); yg += ds * np.sin(zprev)
        # EKF predict
        cs, sn = np.cos(c), np.sin(c)
        x += ds * cs; y += ds * sn; c += dth
        Qt = q if qmode else k2 * (abs(dr) + abs(dl)) / Bw ** 2
        Qs = 0.0 if qmode else k2 * (abs(dr) - abs(dl)) / (2 * Bw)
        P02 += -ds * sn * P22 + cs * Qs
        P12 += ds * cs * P22 + sn * Qs
        P22 += Qt + q0 * dt
        # EKF update with the gyro heading
        ts = tt / 1000
        Rv = n2 * ts + sb2 * ts * ts if rmode else Rc
        nu = float(wrap(z - c))
        S = max(P22 + Rv, 1e-12)
        upd = not (dropout and dropout[0] <= ts < dropout[1])
        Kt = P22 / S if upd else 0.0
        if upd:
            Kx, Ky = P02 / S, P12 / S
            x += Kx * nu; y += Ky * nu; c += Kt * nu
            P02 -= Kx * P22; P12 -= Ky * P22; P22 -= Kt * P22
        for k, v in (("x", x), ("y", y), ("course", c), ("z", z), ("P22", P22), ("innov", nu), ("S", S), ("K", Kt),
                     ("upd", upd), ("x_odo", xo), ("y_odo", yo), ("th_odo", tho), ("x_gyr", xg), ("y_gyr", yg)):
            out[k][i] = v
    out["t"] = t / 1000
    return out


def summary(meta, d, o, end=None):
    """Numbers of the README's 'what to record': final pose, share of innovations inside the 2-sigma bound."""
    pts = route(meta.get("ID", 91), meta.get("CW", .5), meta.get("ROW", .5), meta.get("CELL2", .7))
    goal = pts[-1]
    moving = np.abs(np.diff(d["theta_l"], prepend=d["theta_l"][0])) + np.abs(np.diff(d["theta_r"], prepend=d["theta_r"][0])) > 0
    m = o["upd"].astype(bool)
    inside = np.abs(o["innov"]) <= 2 * np.sqrt(o["S"])
    res = {
        "steps": len(o["t"]), "run (s)": o["t"][-1], "dt median (ms)": 1000 * np.median(np.diff(o["t"])),
        "inside 2 sqrt(S) all (%)": 100 * inside[m].mean(),
        "inside 2 sqrt(S) moving (%)": 100 * inside[m & moving].mean() if (m & moving).any() else np.nan,
        "EKF end error (cm)": 100 * np.hypot(o["x"][-1] - goal[0], o["y"][-1] - goal[1]),
        "EKF end heading (deg)": np.degrees(o["course"][-1]),
        "gyro end heading (deg)": np.degrees(o["z"][-1]),
        "odometry end heading (deg)": np.degrees(o["th_odo"][-1]),
        "max |innov| (deg)": np.degrees(np.abs(o["innov"][m]).max()),
        "final P22 (deg^2)": np.degrees(np.degrees(o["P22"][-1])),
    }
    if end is not None:                         # tape-measured end pose (x cm, y cm, heading deg)
        res["measured end error (cm)"] = np.hypot(end[0] - 100 * goal[0], end[1] - 100 * goal[1])
        res["EKF vs measured (cm)"] = np.hypot(100 * o["x"][-1] - end[0], 100 * o["y"][-1] - end[1])
    return res


# one colour per source of the estimate, the same in every plot
C_ODO, C_GYR, C_EKF, C_REF, C_BAND = "#257de0", "#f47230", "#191919", "#00b894", "#cfe0f5"


def plot_route(meta, d, o, ax=None, title="", truth=None, truth_label="true (2D model)", tape=None, legend=True):
    """Route, markers and the three estimates; truth = (x, y) arrays, tape = measured end point (x cm, y cm)."""
    import matplotlib.pyplot as plt
    if ax is None:
        _, ax = plt.subplots(figsize=(7, 6))
    for (a, b) in digit_segments(meta.get("ID", 91), meta.get("CW", .5), meta.get("ROW", .5), meta.get("CELL2", .7)):
        ax.plot([a[0], b[0]], [a[1], b[1]], color="0.9", lw=9, solid_capstyle="round", zorder=0)
    pts = route(meta.get("ID", 91), meta.get("CW", .5), meta.get("ROW", .5), meta.get("CELL2", .7))
    ax.plot(*np.vstack([[0, 0], pts]).T, color="0.55", ls="--", lw=.9, label="route", zorder=1)
    for cell in (0, 1):
        xs = NODES_X * meta.get("CW", .5) + cell * meta.get("CELL2", .7)
        ax.plot(xs, NODES_Y * meta.get("ROW", .5), "s", color="0.45", ms=4, zorder=1)
    ax.plot(o["x_odo"], o["y_odo"], color=C_ODO, lw=1.4, label="odometry only")
    ax.plot(o["x_gyr"], o["y_gyr"], color=C_GYR, lw=1.4, label="gyro heading + wheel distance")
    ax.plot(o["x"], o["y"], color=C_EKF, lw=2, label="EKF (robot's estimate)")
    if truth is not None:
        ax.plot(truth[0], truth[1], color=C_REF, lw=1.6, ls=":", label=truth_label)
    ax.plot(0, 0, "o", color=C_EKF, ms=7, zorder=5)
    if tape is not None:
        ax.plot(tape[0] / 100, tape[1] / 100, "*", color=C_REF, mec="#191919", mew=.8, ms=17, zorder=6, label="tape: real end point")
    ax.set_aspect("equal"); ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)")
    if legend:
        ax.legend(fontsize=8, loc="upper center", bbox_to_anchor=(.5, -.13), ncol=2, frameon=False)
    ax.set_title(title or "route")
    return ax


def plot_filter(meta, d, o, axs=None, title=""):
    import matplotlib.pyplot as plt
    if axs is None:
        _, axs = plt.subplots(3, 1, figsize=(8.6, 7.6), sharex=True)
    t = o["t"]; sd2 = 2 * np.degrees(np.sqrt(o["S"])); inn = np.degrees(o["innov"])
    up = o["upd"].astype(bool); out = up & (np.abs(inn) > sd2)
    axs[0].fill_between(t, -sd2, sd2, color=C_BAND, label="±2·sqrt(S)")
    axs[0].plot(t, inn, color=C_EKF, lw=.9, label="innovation ν")
    if out.any():
        axs[0].plot(t[out], inn[out], "o", color=C_GYR, ms=4, label="outside")
    if not up.all():
        axs[0].plot(t[~up], np.zeros((~up).sum()), "|", color=C_GYR, label="no update")
    lim = max(1.0, 1.15 * np.abs(inn).max())
    axs[0].set_ylim(-lim, lim); axs[0].set_ylabel("ν (deg)"); axs[0].legend(fontsize=8, loc="lower right", bbox_to_anchor=(1, 1), ncol=4, frameon=False)
    axs[1].semilogy(t, np.maximum(np.degrees(np.degrees(o["P22"])), 1e-8), color=C_ODO)
    axs[1].set_ylabel("P22 (deg²)")
    axs[2].plot(t, o["K"], color=C_REF); axs[2].set_ylabel("gain K (heading)"); axs[2].set_ylim(-0.02, 1.02)
    axs[2].set_xlabel("t (s)")
    axs[0].set_title(title or "innovation, P22, K", loc="left")
    return axs


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("log")
    ap.add_argument("--id", type=int, help="student ID digits (default: from the log)")
    ap.add_argument("--q", type=float, help="constant Q per step (rad^2)")
    ap.add_argument("--r", type=float, help="constant R (rad^2)")
    ap.add_argument("--p22", type=float, help="initial P22 (rad^2)")
    ap.add_argument("--k2", type=float, help="travel-scaled Q: k^2 (m)")
    ap.add_argument("--n2", type=float, help="growing R: N^2 (rad^2/s)")
    ap.add_argument("--sb2", type=float, help="growing R: sigma_b^2 (rad^2/s^2)")
    ap.add_argument("--theta0", type=float, help="initial heading estimate (deg)")
    ap.add_argument("--add-bias", type=float, default=0.0, help="artificial gyro bias (mdeg/s)")
    ap.add_argument("--no-bias-cal", action="store_true", help="do not subtract the calibrated b0")
    ap.add_argument("--dropout", type=float, nargs=2, metavar=("T1", "T2"), help="no gyro update between T1 and T2 s")
    ap.add_argument("--rf", type=float, help="right-wheel radius factor (T2)")
    ap.add_argument("--inject", type=float, nargs=3, metavar=("T1", "T2", "DEG"), help="extra gyro rotation (hand turn)")
    ap.add_argument("--q0", type=float, default=0.0, help="time-based floor added to Q (rad^2/s)")
    ap.add_argument("--save", help="file prefix: save PNGs instead of showing")
    a = ap.parse_args()
    meta, d = load(a.log)
    if a.id is not None:
        meta["ID"] = a.id
    o = replay(meta, d, q=a.q, k2=a.k2, r=a.r, n2=a.n2, sb2=a.sb2, p22=a.p22, theta0=a.theta0,
               add_bias=a.add_bias, bias_on=0 if a.no_bias_cal else None, dropout=a.dropout,
               rf=a.rf, inject=a.inject, q0=a.q0)
    if "course" in d and a.q is a.k2 is a.r is a.n2 is a.sb2 is a.p22 is a.theta0 is None and not (a.add_bias or a.dropout or a.no_bias_cal or a.rf or a.inject or a.q0):
        print(f"replay vs robot: max |course diff| {np.degrees(np.abs(o['course'] - d['course'])).max():.2e} deg,"
              f" max |xy diff| {1000 * np.hypot(o['x'] - d['x'], o['y'] - d['y']).max():.2e} mm")
    for k, v in summary(meta, d, o).items():
        print(f"  {k:28s} {v:10.3f}")
    import matplotlib
    if a.save:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plot_route(meta, d, o, title=Path(a.log).name); plt.tight_layout()
    if a.save:
        plt.savefig(a.save + "_route.png", dpi=120)
    plot_filter(meta, d, o, title=Path(a.log).name); plt.tight_layout()
    if a.save:
        plt.savefig(a.save + "_filter.png", dpi=120)
    else:
        plt.show()


if __name__ == "__main__":
    main()
