"""Writes Lab14_pure_pursuit.ipynb (python scripts/make_notebook.py, then run it top to bottom)."""
from pathlib import Path

import nbformat as nbf

LAB = Path(__file__).resolve().parent.parent
cells = []


def md(s):
    cells.append(nbf.v4.new_markdown_cell(s.strip("\n")))


def code(s):
    cells.append(nbf.v4.new_code_cell(s.strip("\n")))


md(r"""
# Lab 14 — Pure pursuit with an EKF pose, digits 9 1

**Program:** `lab14_real.qrs` / `lab14_sim.qrs` (TRIK Studio blocks). One loop: **sense** → **ekf** (same blocks as
Lab 13) → **lookahead** (circle ∩ current segment, with a loop that moves to the next segment) → **ctrl**
(`κ = 2 sin α / L_d`, wheel speeds `V(1 ± κB/2)`) → motors → log.

**This notebook:**

1. the arc through the lookahead point: `κ = 2 sin α / L_d`, and what it means for the wheels;
2. the linearised loop: eigenvalues and damping `1/√2` for any `v`, `L_d`;
3. the path and the lookahead search at the sharp corners of "91";
4. the `L_d` sweep in the TRIK 2D model (3, 6, 10, 15, 25 cm), and in a model with the real robot's motor lag and loop
   period: corner cut, RMS cross-track error, run time;
5. pure pursuit vs go-to-goal vs move to pose on the same digits;
6. the Kalman filter plots of the run (P, K, innovation ±2√S);
7. trajectories reconstructed from the real-robot logs (when present);
8. answers to the four questions of the lab.

**Data:** `sim_logs/` (this lab) and `../../13_Move-to-pose+Obstacle_avoidance/Lab13/sim_logs/` (move to pose), written by
the block programs in the TRIK 2D model, plus the simulator's true pose (`*_truth.csv`). Real logs (`pp_LD10.txt`, …)
go next to the notebook. In Colab the repository copies are downloaded automatically.
""")

code(r"""
import os, re, io, glob, urllib.request
import numpy as np, pandas as pd, matplotlib.pyplot as plt

C = ['#257de0', '#f47230', '#00b894', '#f2a600', '#ee7fac', '#008a17']
INK, MUTED = '#191919', '#666666'
plt.rcParams.update({'figure.dpi': 110, 'axes.grid': True, 'grid.color': '#d9d9d9', 'grid.alpha': .7,
                     'lines.linewidth': 1.8, 'axes.prop_cycle': plt.cycler(color=C), 'axes.spines.top': False,
                     'axes.spines.right': False, 'legend.frameon': False, 'axes.titlesize': 10, 'font.size': 9})

GH = 'https://raw.githubusercontent.com/dilyorm/Robotics-course/{br}/'
HERE = '14_Pure_pursuit_control/Lab14/'
L13 = '13_Move-to-pose%2BObstacle_avoidance/Lab13/'
BRANCHES = ['main', 'claude/stoic-ramanujan-k022bh']

def fetch(path, lab=HERE):
    local = path if lab == HERE else os.path.join('..', '..', lab.replace('%2B', '+'), path)
    if os.path.exists(local):
        return open(local).read()
    for br in BRANCHES:
        try:
            return urllib.request.urlopen(GH.format(br=br) + lab + path, timeout=30).read().decode()
        except Exception:
            pass
    return None

def load(path, lab=HERE):
    txt = fetch(path, lab)
    if txt is None:
        return None, None
    hdr, body = txt.split('\n', 1)
    meta = {k: float(v) for k, v in re.findall(r'(\w+)=([-+\d.eE]+)', hdr)}
    d = pd.read_csv(io.StringIO(body)); d['t_s'] = d.t / 1000
    return d, meta

wrap = lambda a: np.arctan2(np.sin(a), np.cos(a))

def load_truth(path, d, lab=HERE):
    tr = pd.read_csv(io.StringIO(fetch(path, lab)))
    t = tr.t_ms.values / 1000
    x, y, h = tr.x_cm.values / 100, -tr.y_cm.values / 100, -np.radians(tr.heading_deg.values)
    moved = np.nonzero(np.hypot(np.diff(x), np.diff(y)) > 1e-5)[0]
    t_move = t[moved[0] + 1]
    log_move = d.t_s[(d.encL != 0) | (d.encR != 0)].iloc[0]
    c, s = np.cos(-h[0]), np.sin(-h[0])
    out = pd.DataFrame({'t_s': t - (t_move - log_move), 'x': c * (x - x[0]) - s * (y - y[0]),
                        'y': s * (x - x[0]) + c * (y - y[0]), 'th': np.unwrap(h - h[0])})
    return out[(out.t_s >= 0) & (out.t_s <= d.t_s.iloc[-1])].reset_index(drop=True)

page = lambda x, y: (-np.asarray(y), np.asarray(x))     # start frame -> page (robot starts facing up the page)
X_REF = np.array([0, 0.6, 0.6, 0.3, 0.3, 0, 0.6, 0.515])
Y_REF = np.array([0, 0, 0.3, 0.3, 0, -0.3, -0.3, -0.215])

def cross_track(px, py):
    P = np.c_[px, py]; best = np.full(len(P), np.inf)
    for a, b in zip(np.c_[X_REF, Y_REF][:-1], np.c_[X_REF, Y_REF][1:]):
        ab = b - a; u = np.clip(((P - a) @ ab) / (ab @ ab), 0, 1)
        best = np.minimum(best, np.hypot(*(P - (a + u[:, None] * ab)).T))
    return best

def corner_miss(px, py, near):
    # near[k] = boolean mask: samples while the robot is on the two segments that meet at vertex k
    return np.array([np.min(np.hypot(px[m] - X_REF[k], py[m] - Y_REF[k])) if m.any() else np.nan
                     for k, m in near.items()])

def metrics(d, tr, kind):
    # kind 'pp': segment index seg; kind 'mtp': waypoint index i (Lab 13 program)
    idx = np.interp(tr.t_s, d.t_s, d.seg if kind == 'pp' else d.i)
    idx = np.floor(idx + 1e-9)
    if kind == 'pp':
        near = {k: (idx == k - 1) | (idx == k) for k in range(1, 7)}
    else:
        near = {k: (idx == k) | (idx == k + 1) for k in range(1, 7)}
    cm = corner_miss(tr.x.values, tr.y.values, near)
    ct = cross_track(tr.x.values, tr.y.values)
    return dict(turn=np.degrees(tr.th.iloc[-1] - tr.th.iloc[0]),
                corner_max=100 * np.nanmax(cm), corner_mean=100 * np.nanmean(cm), rms=100 * np.sqrt(np.mean(ct ** 2)),
                ct_max=100 * ct.max(), time=d.t_s.iloc[-1], path=np.hypot(np.diff(tr.x), np.diff(tr.y)).sum(),
                end=100 * np.hypot(tr.x.iloc[-1] - X_REF[-1], tr.y.iloc[-1] - Y_REF[-1]), corners=100 * cm)
""")

md(r"""
## 1. The arc through the lookahead point

The robot is at the origin of its own frame, heading along +x. The lookahead point `P` is at distance `L_d`, at angle
`α` from the heading. The circle tangent to the heading at the robot has its centre on the robot's y axis, at
`(0, R)`. `P = (L_d cos α, L_d sin α)` lies on it:

```
(L_d cos α)² + (L_d sin α − R)² = R²   →   L_d² − 2 R L_d sin α = 0   →   R = L_d / (2 sin α)
κ = 1/R = 2 sin α / L_d                    (robot frame: y_l = L_d sin α  →  κ = 2 y_l / L_d²)
```

(the chord `L_d` subtends the angle `2α` at the centre, so `L_d/2 = R sin α`). A differential drive follows the arc
with `ω = v κ`; the wheel speeds are `v_R,L = v ± ω B/2 = v (1 ± κ B/2)`, so only the track `B` is needed.

**Question 3.** `B = 0.154 m`, `L_d = 0.05 m`: the largest curvature is at `α = ±90°`, `κ_max = 2/L_d = 40 1/m`, and
`κ B/2 = 3.08 > 1`: the inner wheel turns **backwards** (`v (1 − 3.08) = −2.08 v`). The inner wheel stops at
`κ = 2/B`, i.e. it reverses whenever `sin α > L_d / B`.
""")

code(r"""
for B in (0.154, 0.194):
    for Ld in (0.03, 0.05, 0.06, 0.10, 0.15, 0.25):
        kmax = 2 / Ld
        print(f'B = {B:.3f} m, L_d = {Ld:.2f} m: κ_max = {kmax:5.1f} 1/m, κ_max·B/2 = {kmax*B/2:4.2f}, '
              f'inner wheel {"reverses" if kmax*B/2 > 1 else "never reverses"} '
              f'(when |sin α| > {min(1, Ld/B):.2f}, |α| > {np.degrees(np.arcsin(min(1, Ld/B))):.0f}°)')
""")

md(r"""
## 2. The linearised loop: damping `1/√2` for any `v` and `L_d`

On a straight path, let `e` be the lateral error (left of the path positive) and `ψ` the heading error. For small
errors `ė = v sin ψ ≈ v ψ`. The lookahead point is on the path about `L_d` ahead, so its lateral offset in the robot
frame is `y_l ≈ −e − L_d ψ`. Then

```
ψ̇ = v κ = v · 2 y_l / L_d² = −(2v/L_d²)(e + L_d ψ)
ë = v ψ̇ = −(2v²/L_d²) e − (2v/L_d) ė        →   ë + (2v/L_d) ė + (2v²/L_d²) e = 0
```

Compare with `ë + 2ζω_n ė + ω_n² e = 0`: `ω_n = √2·v/L_d`, `2ζω_n = 2v/L_d` → **`ζ = 1/√2`**, whatever `v` and
`L_d`: both scale `ω_n` together. Roots `λ = (v/L_d)(−1 ± j)`. With the distance travelled `s = v t`, the envelope is
`exp(−s/L_d)`: `L_d` is the distance over which the robot returns to the path. Speed only sets how fast in time.
""")

code(r"""
V = 0.10
rows = []
for Ld in (0.03, 0.06, 0.10, 0.15, 0.25):
    wn = np.sqrt(2) * V / Ld
    rows.append([Ld, f'{-V/Ld:+.2f} ± {V/Ld:.2f}j', wn, 1 / np.sqrt(2), Ld / V, V / Ld * 0.08, V / Ld * 0.25])
print(pd.DataFrame(rows, columns=['L_d (m)', 'λ (1/s) at v = 0.1 m/s', 'ω_n (1/s)', 'ζ', 'τ = L_d/v (s)',
                                  '|Re λ|·dt (80 ms)', '|Re λ|·T_m (0.25 s)']).round(3).to_string(index=False))
""")

md(r"""
The last two columns are the reason a short `L_d` fails on the real robot: when `L_d/v` approaches the loop period or
the motor time constant (`|Re λ|·T_m → 1`), the delay is no longer negligible and the damping falls: weaving.
""")

md(r"""
## 3. The path and the lookahead search at the corners

The path is the "91" polyline itself (7 segments, 2.644 m, 6 corners of 90–135°). There is **no resampling**: the
lookahead point is computed exactly, as the forward crossing of the circle `(robot, L_d)` with the line of the current
segment `seg` (the professor's method):

```
P(t) = P_seg + t·(P_seg+1 − P_seg),   |P(t) − robot| = L_d   →   qa t² + qb t + qc = 0,   t2 = (−qb + √disc)/(2qa)
```

* `0 ≤ t2 ≤ 1`: the point is on the segment.
* `t2 > 1`: the circle reaches past the end of the segment → `seg + 1`, and again (a loop of blocks), so a short
  segment inside the circle is skipped in one pass. On the last segment `t2 > 1` is allowed: the line is extended
  beyond the end (the "extend the path by `L_d`" fix of the gotchas).
* `disc < 0` (robot farther than `L_d` from the line): `disc` is clamped to 0 and `t2` becomes the foot of the
  perpendicular, so the robot heads straight back to the line.

The index only moves forward and only one segment is looked at: this is the "search over a window ahead". It cannot
stall at a corner the way the PythonRobotics nearest-point search does: if the robot cuts inside a corner, the foot of
the perpendicular on the old segment is past its end (`t2 > 1`), so the search moves on.
""")

code(r"""
d, m = load('sim_logs/sim_pp_LD10.txt'); tr = load_truth('sim_logs/sim_pp_LD10_truth.csv', d)
fig, axs = plt.subplots(1, 2, figsize=(13, 6))
axs[0].plot(*page(X_REF, Y_REF), '--', color=INK, lw=1, label='path')
axs[0].plot(*page(tr.x, tr.y), color=C[0], label='2D model (true)')
every = slice(0, None, 40)
axs[0].plot(*page(d.x_la[every], d.y_la[every]), '.', color=C[1], ms=4, label='lookahead point (every 0.4 s)')
for k in range(0, len(d), 160):
    axs[0].plot(*page([d.x[k], d.x_la[k]], [d.y[k], d.y_la[k]]), color=C[1], lw=.6)
axs[0].set_aspect('equal'); axs[0].legend(loc='lower right'); axs[0].set_title('L_d = 10 cm: robot and lookahead point')
axs[1].plot(d.t_s, d.seg, color=C[0], label='segment index seg'); axs[1].plot(d.t_s, d.t2.clip(-0.5, 1.5), color=C[1], lw=1, label='t2 (clipped to −0.5…1.5)')
axs[1].axhline(1, color=MUTED, lw=.8, ls='--'); axs[1].set_xlabel('t (s)'); axs[1].legend(); axs[1].set_title('segment switching: when t2 passes 1')
plt.tight_layout(); plt.show()
""")

md(r"""
## 4. The `L_d` sweep

### 4.1 TRIK 2D model

`lab14_sim.qrs`, `V = 0.10 m/s`, `VW = 0.14 m/s`, `L_d` = 3, 6, 10, 15, 25 cm. **Corner miss** = closest approach of the
true path to the vertex while the robot is on the two segments meeting there (≈ the corner cut); **RMS / max
cross-track** = distance to the polyline.
""")

code(r"""
LDS = [3, 6, 10, 15, 25]
SW = {}
for Ld in LDS:
    d, m = load(f'sim_logs/sim_pp_LD{Ld:02d}.txt'); tr = load_truth(f'sim_logs/sim_pp_LD{Ld:02d}_truth.csv', d)
    SW[Ld] = (d, m, tr, metrics(d, tr, 'pp'))
fig, axs = plt.subplots(1, 5, figsize=(17, 4.6), sharey=True)
for a, c, Ld in zip(axs, C, LDS):
    d, m, tr, mt = SW[Ld]
    a.plot(*page(X_REF, Y_REF), '--', color=INK, lw=1)
    a.plot(*page(tr.x, tr.y), color=c)
    a.set_aspect('equal'); a.set_title(f'L_d = {Ld} cm: RMS {mt["rms"]:.1f} cm, {mt["time"]:.0f} s')
plt.tight_layout(); plt.show()
SWT = pd.DataFrame([[Ld, SW[Ld][3]['corner_max'], SW[Ld][3]['corner_mean'], SW[Ld][3]['rms'], SW[Ld][3]['ct_max'],
                     SW[Ld][3]['time'], SW[Ld][3]['path'], SW[Ld][3]['end'], SW[Ld][3]['turn']] for Ld in LDS],
                   columns=['L_d (cm)', 'corner miss max (cm)', 'corner miss mean (cm)', 'RMS cross-track (cm)',
                            'max cross-track (cm)', 'time (s)', 'path (m)', 'end error (cm)', 'net turn (deg)'])
print(SWT.round(2).to_string(index=False))
print('\ncorner miss per vertex (cm), vertices 1..6 with turns +90, +90, +90, -45, +135, +135 deg:')
for Ld in LDS:
    print(f'  L_d = {Ld:2d} cm:', np.round(SW[Ld][3]['corners'], 1))
""")

md(r"""
### 4.2 The same sweep with the real robot's loop period and motor lag

The 2D world has ideal motors (`realisticMotors = false`) and a 10 ms loop, so it cannot show the weaving of a short
`L_d`. A Python twin of the blocks (same lookahead, same `κ`, same wheel scaling) is run with the real robot's numbers:
loop period 80 ms (Lab 10/11 logs), first-order wheel lag `T_m = 0.25 s` (Lab 5 at 20–40 % power), `B = 0.194 m`.
It is checked first against the 2D model with `dt = 10 ms`, `T_m = 0`.
""")

code(r"""
def twin(Ld, V=0.10, VW=0.14, B=0.154, dt=0.01, Tm=0.0, tmax=120, EPS_END=0.02, dt_phys=0.001):
    x = y = th = 0.0; vla = vra = vlc = vrc = 0.0; seg, last = 0, len(X_REF) - 2; out = []; t = 0.0
    def la(seg, x, y):
        x1, y1 = X_REF[seg], Y_REF[seg]; sx, sy = X_REF[seg + 1] - x1, Y_REF[seg + 1] - y1
        fx, fy = x1 - x, y1 - y; qa = sx * sx + sy * sy; qb = 2 * (fx * sx + fy * sy); qc = fx * fx + fy * fy - Ld * Ld
        t2 = (np.sqrt(max(qb * qb - 4 * qa * qc, 0)) - qb) / (2 * qa); return t2, x1 + t2 * sx, y1 + t2 * sy
    n = int(round(dt / dt_phys))
    while t < tmax:
        for _ in range(n):
            if Tm > 0: vla += (vlc - vla) * dt_phys / Tm; vra += (vrc - vra) * dt_phys / Tm
            else: vla, vra = vlc, vrc
            v, w = (vla + vra) / 2, (vra - vla) / B
            x += v * np.cos(th) * dt_phys; y += v * np.sin(th) * dt_phys; th += w * dt_phys
        t += dt
        t2, xl, yl = la(seg, x, y)
        while t2 > 1 and seg < last:
            seg += 1; t2, xl, yl = la(seg, x, y)
        kappa = 2 * np.sin(wrap(np.arctan2(yl - y, xl - x) - th)) / Ld
        ex, ey = X_REF[-1] - X_REF[-2], Y_REF[-1] - Y_REF[-2]
        u_end = ((x - X_REF[-2]) * ex + (y - Y_REF[-2]) * ey) / (ex * ex + ey * ey)
        done = seg == last and (np.hypot(X_REF[-1] - x, Y_REF[-1] - y) < EPS_END or u_end >= 1)
        vr, vl = V * (1 + kappa * B / 2), V * (1 - kappa * B / 2); sc = max(1, max(abs(vr), abs(vl)) / VW)
        vrc, vlc = (0, 0) if done else (vr / sc, vl / sc)
        out.append((t, x, y, th, seg))
        if done: break
    d = pd.DataFrame(out, columns=['t_s', 'x', 'y', 'th', 'seg'])
    return d, metrics(d, d, 'pp')

rows = []
for Ld in LDS:
    _, mt = twin(Ld / 100)
    rows.append([Ld, SW[Ld][3]['rms'], mt['rms'], SW[Ld][3]['corner_max'], mt['corner_max'], SW[Ld][3]['time'], mt['time']])
print('check: twin (dt 10 ms, no lag) vs 2D model')
print(pd.DataFrame(rows, columns=['L_d (cm)', 'RMS 2D model', 'RMS twin', 'corner max 2D', 'corner max twin', 'time 2D', 'time twin']).round(2).to_string(index=False))

REALTWIN = {Ld: twin(Ld / 100, B=0.194, dt=0.08, Tm=0.25) for Ld in LDS}
fig, axs = plt.subplots(1, 5, figsize=(17, 4.6), sharey=True)
for a, c, Ld in zip(axs, C, LDS):
    d, mt = REALTWIN[Ld]
    a.plot(*page(X_REF, Y_REF), '--', color=INK, lw=1); a.plot(*page(d.x, d.y), color=c)
    a.set_aspect('equal'); a.set_title(f'L_d = {Ld} cm: RMS {mt["rms"]:.1f} cm')
fig.suptitle('Model of the real robot (dt = 80 ms, T_m = 0.25 s, B = 0.194 m), V = 0.10 m/s', y=1.02); plt.tight_layout(); plt.show()
RT = pd.DataFrame([[Ld, REALTWIN[Ld][1]['corner_max'], REALTWIN[Ld][1]['rms'], REALTWIN[Ld][1]['ct_max'], REALTWIN[Ld][1]['time'],
                    REALTWIN[Ld][1]['path'], REALTWIN[Ld][1]['turn']] for Ld in LDS],
                  columns=['L_d (cm)', 'corner miss max (cm)', 'RMS cross-track (cm)', 'max cross-track (cm)', 'time (s)',
                           'path (m)', 'net turn (deg)'])
print(RT.round(2).to_string(index=False))
""")

md(r"""
**Reading the sweep.**

* **Corner cut grows with `L_d`.** The robot starts to turn when the circle reaches the next stroke, about `L_d` before
  the vertex. In the 2D model the miss is ≈ 0.35 `L_d` at the 90° corners, ≈ 0.6 `L_d` at the 135° corners and ≈ 0.2 `L_d`
  at the 45° one (mean ≈ 0.4 `L_d`). RMS cross-track error grows the same way: 0.24 cm at 3 cm, 1.1 cm at 10 cm.
* **A long `L_d` changes the digit.** At 25 cm the path is 1.82 m instead of 2.64 m, the net turn is 357° instead of the
  495° of the "91": the 9's loop is rounded off, and the robot passes the end of the last stroke (`u_end ≥ 1`) 21 cm away
  from the end point, so the flag of the 1 is never drawn.
* **A short `L_d` needs a fast loop.** In the ideal 2D model (10 ms loop, no motor lag) 3 cm is the best. With the real
  robot's 80 ms loop and 0.25 s motor lag, 3 cm weaves along every stroke, curls at the 135° corners, drives 2.73 m
  instead of 2.55 m and needs 45 s instead of 31 s (at high curvature the wheel limit `VW` slows the robot).
  `L_d/v` = 0.3 s is no longer slow compared with `T_m` (last column of the table in section 2).
* **Choice: `L_d = 10 cm`** at 0.1 m/s (≈ 1 s of travel): smooth in both models, ≤ 6 cm corner miss, RMS 1.1–1.3 cm.
  For the 135° corners of the "91" one could reduce `V` near the vertices or lower `L_d` with the speed
  (`L_d = k·v`, the usual adaptive pure pursuit).
""")

md(r"""
## 5. Pure pursuit vs go-to-goal vs move to pose on "91"

All three in the TRIK 2D model, the same waypoints, robot and EKF:

* **pure pursuit** `L_d = 10 cm` (`lab14_sim.qrs`);
* **go-to-goal** = the Lab 13 program with `k_β = 0` (waypoint to waypoint, the heading is free, `EPS = 2 cm`);
* **move to pose** = Lab 13, gain set A, `CORNER 0` (turn in place at the vertices) and `CORNER 2` (outgoing heading).
""")

code(r"""
CMP = {}
d, m = load('sim_logs/sim_pp_LD10.txt'); CMP['pure pursuit L_d = 10 cm'] = (d, load_truth('sim_logs/sim_pp_LD10_truth.csv', d), 'pp')
d, m = load('sim_logs/sim_gtg_91.txt'); CMP['go-to-goal (k_β = 0)'] = (d, load_truth('sim_logs/sim_gtg_91_truth.csv', d), 'mtp')
for n, f in [('move to pose, turn in place', 'sim_91_corner0_turn'), ('move to pose, outgoing heading', 'sim_91_corner2_pose')]:
    d, m = load(f'sim_logs/{f}.txt', L13); CMP[n] = (d, load_truth(f'sim_logs/{f}_truth.csv', d, L13), 'mtp')
fig, ax = plt.subplots(figsize=(7, 7))
ax.plot(*page(X_REF, Y_REF), '--', color=INK, lw=1, label='path')
rows = []
for c, (n, (d, tr, kind)) in zip(C, CMP.items()):
    mt = metrics(d, tr, kind)
    ax.plot(*page(tr.x, tr.y), color=c, label=n)
    rows.append([n, mt['corner_max'], mt['corner_mean'], mt['rms'], mt['ct_max'], mt['time'], mt['path']])
ax.set_aspect('equal'); ax.legend(loc='upper center', bbox_to_anchor=(0.5, -0.06), ncol=2)
ax.set_title('2D model, "91": three controllers'); plt.show()
CMPT = pd.DataFrame(rows, columns=['controller', 'corner miss max (cm)', 'corner miss mean (cm)', 'RMS cross-track (cm)',
                                   'max cross-track (cm)', 'time (s)', 'path (m)'])
print(CMPT.round(2).to_string(index=False))
""")

md(r"""
**Reading.**

* **Time.** Pure pursuit never stops: 26.7 s. Go-to-goal (55 s) and move to pose (62–64 s) slow down to almost zero at
  every waypoint, because the speed is `k_ρ ρ`; the turn in place costs a few more seconds.
* **Corners.** Move to pose with a turn in place passes within 2 cm of every vertex (`EPS = 2 cm`) and has the smallest
  RMS error (0.5 cm). Go-to-goal leaves each waypoint at `EPS` and cuts the corner by up to 4 cm. Pure pursuit rounds
  every corner (mean 4 cm, max 6 cm at the 135° corners), but follows the strokes within 1.1 cm RMS.
* **Move to pose with the outgoing heading** touches the vertices (0.7 cm) but swings up to 21 cm off the strokes to
  arrive already turned: the pose law is not a path follower.

**Question 4.** For the vertices of a digit, move to pose with a turn in place (it is the only one that reaches the vertex
and leaves it on the next stroke's heading); along the strokes and arcs, pure pursuit (constant speed, no stops,
smooth). A combined program would use pure pursuit on each stroke and switch to a turn in place when the remaining
distance to a sharp vertex is below `L_d`.
""")

md(r"""
## 6. The Kalman filter in the pure-pursuit run

Same EKF as Labs 12–13. The run is shorter (27 s) and has no turns in place, so `P22` grows only through the wheel
travel in the curves, never as fast as in Lab 13's turns in place.
""")

code(r"""
d, m = load('sim_logs/sim_pp_LD10.txt')
fig, axs = plt.subplots(3, 2, figsize=(13, 7), sharex=True)
for a, col, c in zip(axs[:, 0], ['P02', 'P12', 'P22'], C): a.plot(d.t_s, d[col], color=c); a.set_ylabel(col)
u = d.newz == 1                                  # K of the lines where the update ran
for a, col, c in zip(axs[:, 1], ['K02', 'K12', 'K22'], C): a.plot(d.t_s[u], d[col][u], color=c); a.set_ylabel(col)
axs[0, 0].set_title('P (after each update)'); axs[0, 1].set_title('K (update steps)'); axs[2, 0].set_xlabel('t (s)'); axs[2, 1].set_xlabel('t (s)')
plt.tight_layout(); plt.show()
b = 2 * np.sqrt(d.S); u = d.newz == 1            # lines with an update
fig, ax = plt.subplots(figsize=(13, 2.8))
ax.fill_between(d.t_s, -np.degrees(b), np.degrees(b), color=C[0], alpha=.15, lw=0, label='±2√S')
ax.plot(d.t_s[u], np.degrees(d.innov[u]), color=C[0], lw=1, label='innovation')
ax.set_title(f'innovation, {100*np.mean(np.abs(d.innov[u]) <= b[u]):.1f} % inside ±2√S'); ax.set_ylabel('deg'); ax.set_xlabel('t (s)'); ax.legend(); plt.show()
tr = load_truth('sim_logs/sim_pp_LD10_truth.csv', d)
print(f'max |EKF − true| position: {100*np.hypot(d.x - np.interp(d.t_s, tr.t_s, tr.x), d.y - np.interp(d.t_s, tr.t_s, tr.y)).max():.2f} cm')
""")

md(r"""
## 7. Real robot

Pull each run with `python trik_robot.py --ip <robot ip> pull pp_log.txt .` and rename it `pp_LD<cm>.txt`
(`pp_LD10.txt` for the final `L_d`; others for the sweep on the floor). The cell reconstructs, for every file found:
the robot's EKF estimate, the odometry-only path and the gyro-course path from the raw encoders and `gz`, the loop period,
the cross-track statistics of the estimate, and the innovation consistency. `END_MEAS` takes the tape measurement of the
end point.
""")

code(r"""
END_MEAS = {}        # e.g. {'pp_LD10.txt': (51.0, -22.0)}  end point (cm) in the start frame, from a tape

def recon(d, m):
    thl, thr = np.radians(d.encL.values), np.radians(d.encR.values)
    dl = np.diff(thl, prepend=0.0) * m['r']; dr = np.diff(thr, prepend=0.0) * m['r']; ds = (dr + dl) / 2
    th_o = np.cumsum((dr - dl) / m['B'])
    dt = np.diff(d.ts.values, prepend=d.ts.values[0]) * m['TICK']
    th_g = np.cumsum(m['GS'] * (d.gz.values / 1000 - m['b0']) / (1 + m['sgyr']) * dt * np.pi / 180)
    path = lambda th: (np.cumsum(ds * np.cos(np.r_[0, th[:-1]])), np.cumsum(ds * np.sin(np.r_[0, th[:-1]])))
    return path(th_o), path(th_g)

files = sorted(glob.glob('pp_LD*.txt'))
if not files:
    print('no real-robot logs (pp_LD*.txt) next to the notebook yet - upload them and run this cell again')
rows = []
for fn in files:
    d, m = load(fn, HERE)
    (xo, yo), (xg, yg) = recon(d, m)
    ct = cross_track(d.x.values, d.y.values)
    u = d.newz == 1
    inside = np.mean(np.abs(d.innov[u]) <= 2 * np.sqrt(d.S[u]))
    rows.append([fn, m['LD'], 1000 * d.t_s.diff().median(), d.t_s.iloc[-1], 100 * np.sqrt(np.mean(ct ** 2)), 100 * ct.max(),
                 100 * inside, END_MEAS.get(fn)])
    fig, axs = plt.subplots(1, 2, figsize=(13, 5.5))
    axs[0].plot(*page(X_REF, Y_REF), '--', color=INK, lw=1, label='path')
    axs[0].plot(*page(d.x, d.y), color=C[0], label='EKF estimate (what the robot steered)')
    axs[0].plot(*page(xo, yo), color=C[1], lw=1, label='odometry only')
    axs[0].plot(*page(xg, yg), color=C[2], lw=1, label='gyro course + encoder distance')
    if END_MEAS.get(fn):
        axs[0].plot(*page(END_MEAS[fn][0] / 100, END_MEAS[fn][1] / 100), 'x', color=INK, ms=9, label='tape')
    axs[0].set_aspect('equal'); axs[0].legend(loc='lower right', fontsize=7); axs[0].set_title(fn)
    b = 2 * np.sqrt(d.S)
    axs[1].fill_between(d.t_s, -np.degrees(b), np.degrees(b), color=C[0], alpha=.15, lw=0, label='±2√S')
    axs[1].plot(d.t_s[u], np.degrees(d.innov[u]), color=C[0], lw=1, label=f'innovation, {100*inside:.0f} % inside')
    axs[1].legend(); axs[1].set_xlabel('t (s)'); plt.tight_layout(); plt.show()
if rows:
    print(pd.DataFrame(rows, columns=['file', 'L_d (m)', 'dt (ms)', 'time (s)', 'RMS cross-track of the estimate (cm)',
                                      'max (cm)', '% innov. inside', 'tape end (cm)']).round(2).to_string(index=False))
""")

md(r"""
## 8. Answers to the lab questions

1. **`κ = 2 sin α / L_d`** — section 1: the lookahead point lies on the circle tangent to the heading; the chord `L_d`
   subtends `2α`, so `L_d/2 = R sin α`.
2. **Damping `1/√2`** — section 2: `ë + (2v/L_d) ė + (2v²/L_d²) e = 0`, `ω_n = √2 v/L_d`, `ζ = (2v/L_d)/(2ω_n) = 1/√2`.
3. **`B = 0.154 m`, `L_d = 0.05 m`** — `κ_max = 40 1/m`, `κ B/2 = 3.08`: the inner wheel reverses at full deflection
   (whenever `|α| > 18°`).
4. **Vertices vs strokes** — section 5: move to pose (turn in place) at the vertices, pure pursuit along the strokes
   and arcs.
""")

md(r"""
## 9. Summary
""")

code(r"""
print('L_d sweep, 2D model:'); print(SWT.round(2).to_string(index=False)); print()
print('L_d sweep, model of the real robot:'); print(RT.round(2).to_string(index=False)); print()
print('Controllers on "91", 2D model:'); print(CMPT.round(2).to_string(index=False))
""")

md(r"""
**Short analysis (2D model and model of the robot).**

* The block program and its Python twin agree within millimetres in the 2D model (RMS 1.12 vs 1.09 cm at 10 cm), so the
  twin can be trusted for what the 2D model cannot show: motor lag and an 80 ms loop.
* `L_d` trades corner accuracy against smoothness. The corner miss grows ≈ linearly with `L_d` (≈ 0.4 `L_d` on
  average); a short `L_d` weaves once `L_d/v` approaches the motor time constant. Final choice `L_d = 10 cm` at 0.1 m/s.
* Pure pursuit is ≈ 2× faster than go-to-goal and move to pose on the "91" because it never stops, at the price of
  rounded corners. Move to pose with a turn in place is the most accurate at the vertices.
* The EKF is the one of Lab 13: estimate within 0.4 cm of the true pose, 100 % of the innovations inside `±2√S` (the 2D
  gyro is ideal). Without turns in place, `P22` grows only with the wheel travel in the curves.
* Real robot: section 7 once the logs are in.
""")

nb = nbf.v4.new_notebook()
nb["cells"] = cells
nb["metadata"] = {"kernelspec": {"name": "python3", "display_name": "Python 3"}, "language_info": {"name": "python"}}
nbf.write(nb, LAB / "Lab14_pure_pursuit.ipynb")
print("wrote", LAB / "Lab14_pure_pursuit.ipynb")
