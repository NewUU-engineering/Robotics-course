"""Writes Lab13_move_to_pose.ipynb (python scripts/make_notebook.py, then run it top to bottom)."""
from pathlib import Path

import nbformat as nbf

LAB = Path(__file__).resolve().parent.parent
cells = []


def md(s):
    cells.append(nbf.v4.new_markdown_cell(s.strip("\n")))


def code(s):
    cells.append(nbf.v4.new_code_cell(s.strip("\n")))


md(r"""
# Lab 13 — Move to pose with an EKF pose, digits 9 1

**Program:** `lab13_real.qrs` / `lab13_sim.qrs` (TRIK Studio blocks). One loop: **sense** (gyro course + wheel arcs) →
**ekf** (Lab 12 filter: predict with odometry, update with the gyro course) → **ctrl** (move-to-pose law) → motors → log.

**This notebook:**

1. the waypoint table `(x_i, y_i, θ_i)` for "91" and the three ways to handle the corners;
2. the stability analysis: polar kinematics → closed loop → linearised matrix `A` → eigenvalues and the three conditions;
3. the conversion of the gains between robot units and TRIK power units, using `r`, `B` and the motor gain;
4. four gain sets (stable, `k_β = 0`, `k_α < k_ρ`, not strongly stable): prediction vs the TRIK 2D model;
5. time constants of `ρ(t)` and `β(t)` measured from the logs vs `1/|λ|`;
6. the "91" runs: corner strategies, path errors;
7. the Kalman filter inside the loop: `P02, P12, P22`, `K02, K12, K22`, the innovation with `±2√S`, and a replay with what-if settings;
8. the real-robot runs (when the logs are present) and which assumptions of the analysis hold.

**Data.** `sim_logs/` holds the TRIK 2D-model logs written by the block program itself, plus the simulator's true pose
(`*_truth.csv`). Real-robot logs go next to the notebook: `mtp_test1_A.txt` (test pose, gain set A) and `mtp_91.txt`
(digits). Locally the files are read from disk; in Colab they are fetched from the GitHub repository, and real logs that
are not in the repository can be uploaded with the file panel.

Log columns: `t, ts, i, mode, encL, encR, gz, x, y, course, course_odom, course_g, P02, P12, P22, R, innov, S, newz, K02,
K12, K22, rho, alpha, beta, thg, pL, pR` (`P` after the update, `K` = the gain of that step, `newz` = 1 when the gyro
sent a new sample and the update was applied; on `newz = 0` lines only the prediction ran and `innov` is 0). The header line holds every
setting. Raw encoders and `gz` are logged, so the filter can be replayed offline with other `Q`, `R`.
""")

code(r"""
import os, re, io, urllib.request
import numpy as np, pandas as pd, matplotlib.pyplot as plt

# fixed series order (validated categorical palette), near-black for the reference
C = ['#257de0', '#f47230', '#00b894', '#f2a600', '#ee7fac', '#008a17']
INK, MUTED = '#191919', '#666666'
plt.rcParams.update({'figure.dpi': 110, 'axes.grid': True, 'grid.color': '#d9d9d9', 'grid.alpha': .7,
                     'lines.linewidth': 1.8, 'axes.prop_cycle': plt.cycler(color=C), 'axes.spines.top': False,
                     'axes.spines.right': False, 'legend.frameon': False, 'axes.titlesize': 10, 'font.size': 9})

GH = 'https://raw.githubusercontent.com/dilyorm/Robotics-course/{br}/13_Move-to-pose%2BObstacle_avoidance/Lab13/'
BRANCHES = ['main', 'claude/stoic-ramanujan-k022bh']

def fetch(path):
    # local file first, then the repository copy (Colab)
    if os.path.exists(path):
        return open(path).read()
    for br in BRANCHES:
        try:
            return urllib.request.urlopen(GH.format(br=br) + path, timeout=30).read().decode()
        except Exception:
            pass
    return None

def load(path):
    txt = fetch(path)
    if txt is None:
        return None, None
    hdr, body = txt.split('\n', 1)
    meta = {k: float(v) for k, v in re.findall(r'(\w+)=([-+\d.eE]+)', hdr)}
    d = pd.read_csv(io.StringIO(body))
    d['t_s'] = d.t / 1000
    return d, meta

wrap = lambda a: np.arctan2(np.sin(a), np.cos(a))

def load_truth(path, d):
    # 2D-model true pose -> start frame (x forward, y left), m / rad, on the log's clock
    tr = pd.read_csv(io.StringIO(fetch(path)))
    t = tr.t_ms.values / 1000
    x, y, h = tr.x_cm.values / 100, -tr.y_cm.values / 100, -np.radians(tr.heading_deg.values)
    moved = np.nonzero(np.hypot(np.diff(x), np.diff(y)) > 1e-5)[0]
    t_move = t[moved[0] + 1] if len(moved) else t[0]
    log_move = d.t_s[(d.encL != 0) | (d.encR != 0)].iloc[0]
    c, s = np.cos(-h[0]), np.sin(-h[0])
    return pd.DataFrame({'t_s': t - (t_move - log_move), 'x': c * (x - x[0]) - s * (y - y[0]),
                         'y': s * (x - x[0]) + c * (y - y[0]), 'th': np.unwrap(h - h[0])})

def page(x, y):
    # start frame -> page view: the robot starts facing up the page, so the "91" reads upright
    return -np.asarray(y), np.asarray(x)

X_REF = np.array([0, 0.6, 0.6, 0.3, 0.3, 0, 0.6, 0.515])     # "91", m, start frame
Y_REF = np.array([0, 0, 0.3, 0.3, 0, -0.3, -0.3, -0.215])

def off_path(px, py, X=X_REF, Y=Y_REF):
    # distance of each point to the reference polyline
    P = np.c_[px, py]; best = np.full(len(P), np.inf)
    for a, b in zip(np.c_[X, Y][:-1], np.c_[X, Y][1:]):
        ab = b - a; u = np.clip(((P - a) @ ab) / (ab @ ab), 0, 1)
        best = np.minimum(best, np.hypot(*(P - (a + u[:, None] * ab)).T))
    return best
""")

md(r"""
## 1. Waypoints and headings for "91"

Same "91" as Labs 6–11 (60 cm tall, the "1" 30 cm to the right of the 9, with its flag). For move to pose the start
pose must be `(0, 0, 0)`, so the robot stands on the bottom of the 9's stem **facing up the stem** (+x of the start
frame; y to the left). In the plots the start frame is turned so that +x points up the page and the digits read upright.

Every waypoint gets a heading `θ_i`. The heading of the segment that arrives at point `i` is `θ_in`, of the one that
leaves it `θ_out`. The program uses

```
θ_i = θ_in + CW · wrap(θ_out − θ_in)          CW = CORNER / 2,   last point: θ = θ_in
```

| `CORNER` | `CW` | `θ_i` | at the waypoint |
|---|---|---|---|
| 0 | 0 | incoming direction | the robot arrives straight, then **turns in place** to `θ_out` (mode 1) |
| 1 | 0.5 | bisector | the robot rounds the corner and keeps moving |
| 2 | 1 | outgoing direction (pure move to pose) | the robot must swing out before the corner to arrive already turned |
""")

code(r"""
th_seg = np.arctan2(np.diff(Y_REF), np.diff(X_REF))
rows = []
for k in range(1, len(X_REF)):
    t_in = th_seg[k - 1]; t_out = th_seg[k] if k < len(X_REF) - 1 else t_in
    turn = wrap(t_out - t_in)
    rows.append([k, X_REF[k], Y_REF[k], np.degrees(t_in), np.degrees(t_out), np.degrees(turn),
                 np.degrees(t_in), np.degrees(wrap(t_in + turn / 2)), np.degrees(wrap(t_in + turn))])
WP = pd.DataFrame(rows, columns=['i', 'x (m)', 'y (m)', 'θ_in', 'θ_out', 'turn', 'θ_i CORNER 0', 'θ_i CORNER 1', 'θ_i CORNER 2'])
print('start pose (0, 0, 0); angles in degrees, counter-clockwise positive, from the start heading')
print(WP.round(1).to_string(index=False))
print(f'\ntotal turning {np.abs(WP.turn).sum():.0f} deg, path length {np.hypot(np.diff(X_REF), np.diff(Y_REF)).sum():.3f} m')
""")

md(r"""
## 2. Stability analysis

**Polar error coordinates** (goal `(x_g, y_g, θ_g)`, pose `(x, y, θ)` from the EKF):

```
ρ = √(Δx² + Δy²),   α = wrap(atan2(Δy, Δx) − θ),   β = wrap(θ_g − θ − α)
```

**Kinematics in polar form.** With `ẋ = v cos θ`, `ẏ = v sin θ`, `θ̇ = ω`, the goal fixed:

* `ρ̇ = (Δx·Δẋ + Δy·Δẏ)/ρ = −v (cos φ cos θ + sin φ sin θ) = −v cos α`, where `φ = atan2(Δy, Δx) = α + θ`;
* `φ̇ = (Δx·Δẏ − Δy·Δẋ)/ρ² = v sin(φ − θ)/ρ = v sin α / ρ`, so `α̇ = φ̇ − θ̇ = v sin α / ρ − ω`;
* `β = θ_g − φ`, so `β̇ = −φ̇ = −v sin α / ρ`.

**Control law** `v = k_ρ ρ`, `ω = k_α α + k_β β` (the program multiplies `v` by `cos α`, which is 1 near the goal and makes
the robot back up when the goal is behind it). **Closed loop:**

```
ρ̇ = −k_ρ ρ cos α
α̇ =  k_ρ sin α − k_α α − k_β β
β̇ = −k_ρ sin α
```

`v/ρ = k_ρ` removes the division by `ρ`: the closed loop is smooth although the law is discontinuous in `(x, y, θ)`
(Brockett: no smooth time-invariant law `u = k(x, y, θ)` can stabilise a unicycle at a pose).

**Linearisation at the goal** (`sin α ≈ α`, `cos α ≈ 1`):

```
      ⎡ −k_ρ        0          0  ⎤
A  =  ⎢   0    −(k_α − k_ρ)  −k_β ⎥      det(λI − A) = (λ + k_ρ)·(λ² + (k_α − k_ρ) λ − k_ρ k_β)
      ⎣   0       −k_ρ         0  ⎦
```

`λ₁ = −k_ρ` (the `ρ` mode is decoupled). The `(α, β)` block is second order; by Routh–Hurwitz both roots are in the left
half-plane iff both coefficients are positive: `k_α − k_ρ > 0` and `−k_ρ k_β > 0`.

| Property | Condition |
|---|---|
| local exponential stability | `k_ρ > 0`, `k_β < 0`, `k_α − k_ρ > 0` |
| no oscillation in heading | `(k_α − k_ρ)² ≥ −4 k_ρ k_β` (real roots) |
| strong stability (α stays in (−π/2, π/2], no reversing) | `k_α + 5/3 k_β − 2/π k_ρ > 0` |
""")

md(r"""
## 3. Gains: robot units ↔ TRIK power

The program works in **robot units**: it computes `v` (m/s) and `ω` (rad/s), then the wheel speeds
`v_R,L = v ± ω B/2`, scales both by the same factor if one exceeds `VW` (keeps the curvature), and turns them into power
with the motor gain `G` (wheel rad/s per 1 % of power) plus a small start-up boost `DZ`:

```
u_R,L (%) = v_R,L / (r · G) + DZ · sgn(v_R,L)
```

So the stability analysis is done directly on `KRHO, KALPHA, KBETA`, and the same gain set behaves the same on both
robots. Written as the professor's notebook does (`u_v = (u_R + u_L)/2`, `u_ω = (u_R − u_L)/2`), the power gains are

```
v = r·G·u_v        ω = 2·r·G/B · u_ω        →   K_ρ% = k_ρ/(r·G),   K_α% = k_α·B/(2·r·G),   K_β% = k_β·B/(2·r·G)
```

`G` sources: Lab 5 (wheels lifted) `ω ≈ 0.11·PWM + 3.4…5.9 rad/s` → 0.157–0.161 rad/s per % at 100 %; on the floor
(Lab 10/11 logs, 25–40 %) `ω/PWM ≈ 0.12–0.14` → `G = 0.13`; 2D model `G = 0.096` (measured from the Lab 11 2D-model log).
If the real `G` differs, every gain is scaled by `G_true/G`: the eigenvalues move, the signs and the conditions do not
(they are ratios of gains, except strong stability, which is linear in all three and also keeps its sign).
""")

code(r"""
GEOM = {'real robot': dict(r=0.042, B=0.194, G=0.13), '2D model': dict(r=0.028, B=0.154, G=0.096)}
SETS = {'A stable': (0.42, 2.77, -1.04), 'B k_β = 0': (0.42, 2.77, 0.0), 'C k_α < k_ρ': (0.42, 0.35, -1.04),
        'D not strongly stable': (0.42, 2.77, -2.77), 'E faster β (README 8, 4, −2)': (0.42, 2.77, -1.39),
        'F large k_α (README 8, 8, −1.5)': (0.42, 5.55, -1.04)}
rows = []
for name, (kr, ka, kb) in SETS.items():
    row = [name, kr, ka, kb]
    for g in GEOM.values():
        row += [kr / (g['r'] * g['G']), ka * g['B'] / (2 * g['r'] * g['G']), kb * g['B'] / (2 * g['r'] * g['G'])]
    rows.append(row)
cols = ['set', 'k_ρ (1/s)', 'k_α (1/s)', 'k_β (1/s)'] + [f'{n}: {k}' for n in GEOM for k in ('K_ρ %/m', 'K_α %/rad', 'K_β %/rad')]
GT = pd.DataFrame(rows, columns=cols)
print(GT.round(2).to_string(index=False))
print("\nprofessor's notebook model: v = r/k_e·u = 0.052·u, ω = 2r/(k_e B)·u = 0.693·u  ->  (8, 4, -1.5) = (0.42, 2.77, -1.04)")
""")

md(r"""
## 4. Eigenvalues and the three conditions for each gain set
""")

code(r"""
def analyse(kr, ka, kb):
    A = np.array([[-kr, 0, 0], [0, -(ka - kr), -kb], [0, -kr, 0]])
    lam = np.linalg.eigvals(A)
    lam = lam[np.argsort(lam.real)]
    local = kr > 0 and kb < 0 and ka - kr > 0
    real = (ka - kr) ** 2 >= -4 * kr * kb
    margin = ka + 5 / 3 * kb - 2 / np.pi * kr
    return A, lam, local, real, margin

def behaviour(kr, ka, kb):
    A, lam, local, real, margin = analyse(kr, ka, kb)
    if np.max(lam.real) > 1e-9:
        return 'unstable: ' + ('growing oscillation' if np.any(np.abs(lam.imag) > 1e-9) else 'diverges')
    if np.max(lam.real) > -1e-9:
        return 'reaches the point, final heading not controlled (λ = 0)'
    s = 'stable' + ('' if real else ', oscillating heading')
    s += '' if margin > 0 else ', not strongly stable: α may leave ±90° (reverse)'
    return s

rows = []
for name, (kr, ka, kb) in SETS.items():
    A, lam, local, real, margin = analyse(kr, ka, kb)
    slow = -np.max(lam.real)
    rows.append([name, ', '.join(f'{l.real:+.2f}' + (f'{l.imag:+.2f}j' if abs(l.imag) > 1e-9 else '') for l in lam),
                 local, real, round(margin, 2), (1 / slow) if slow > 1e-9 else np.inf, behaviour(kr, ka, kb)])
EIG = pd.DataFrame(rows, columns=['set', 'eigenvalues (1/s)', 'local stab.', 'real roots', 'strong margin', 'slowest τ (s)', 'predicted behaviour'])
pd.set_option('display.width', 200); pd.set_option('display.max_colwidth', 80)
print(EIG.round(2).to_string(index=False))

kr, ka, kb = SETS['A stable']
t_sw = np.log(0.6 / 0.05) / kr
print(f'\nset A: τ_ρ = {1/kr:.1f} s, τ_β = {1/0.2026:.1f} s; from ρ = 0.6 m the 5 cm threshold is reached after '
      f'{t_sw:.1f} s, when exp(-t/τ_β) = {np.exp(-t_sw * 0.2026):.2f} of the first β is still left')
""")

md(r"""
### Prediction: the closed loop with perfect pose

A Python twin of the `ctrl` block (same law, same wheel-speed scaling `VW = 0.12 m/s`, perfect pose, ideal motors) drives
from `(0, 0, 0)` to the test pose `(0.5, 0.5, 0)`. This is the "predicted" behaviour that the 2D model is compared with.
""")

code(r"""
def predict(kr, ka, kb, goal=(0.5, 0.5, 0.0), B=0.154, VW=0.12, eps=0.02, dt=0.01, tmax=60):
    x = y = th = 0.0; out = []
    gx, gy, gth = goal
    for k in range(int(tmax / dt)):
        dx, dy = gx - x, gy - y
        rho = np.hypot(dx, dy); alpha = wrap(np.arctan2(dy, dx) - th); beta = wrap(gth - th - alpha)
        out.append((k * dt, x, y, th, rho, alpha, beta))
        if rho < eps:
            break
        v = kr * rho * np.cos(alpha); w = ka * alpha + kb * beta
        vr, vl = v + w * B / 2, v - w * B / 2
        sc = max(1, max(abs(vr), abs(vl)) / VW); vr /= sc; vl /= sc
        v, w = (vr + vl) / 2, (vr - vl) / B
        x += v * np.cos(th) * dt; y += v * np.sin(th) * dt; th += w * dt
    return pd.DataFrame(out, columns=['t_s', 'x', 'y', 'th', 'rho', 'alpha', 'beta'])

TEST = ['A stable', 'B k_β = 0', 'C k_α < k_ρ', 'D not strongly stable']
PRED = {n: predict(*SETS[n]) for n in TEST}
fig, ax = plt.subplots(figsize=(5.5, 5))
for c, n in zip(C, TEST):
    p = PRED[n]; ax.plot(p.x, p.y, color=c, label=f'{n}: {p.t_s.iloc[-1]:.1f} s, θ err {np.degrees(wrap(p.th.iloc[-1])):+.0f}°')
ax.plot(0.5, 0.5, 'o', color=INK); ax.annotate('goal (0.5, 0.5, 0°)', (0.5, 0.5), (0.3, 0.55), color=INK)
ax.set_aspect('equal'); ax.set_xlabel('x (m)'); ax.set_ylabel('y (m)'); ax.legend(loc='lower right')
ax.set_title('Prediction (perfect pose, ideal motors), start (0, 0, 0°)'); plt.show()
""")

md(r"""
## 5. TRIK 2D model, test pose 1: the four gain sets

The block program `lab13_sim.qrs` with `ROUTE = 0`, test pose `(0.5, 0.5, 0)`, the four gain sets
(`scripts/run_sim_experiments.py` changes only the `init` lines). Solid: the simulator's true path; dotted: the
robot's own EKF estimate; thin grey: the prediction above.
""")

code(r"""
FILES = {'A stable': 'A_stable', 'B k_β = 0': 'B_kbeta0', 'C k_α < k_ρ': 'C_kalpha_lt_krho', 'D not strongly stable': 'D_not_strong'}
T1 = {}
for n, f in FILES.items():
    d, m = load(f'sim_logs/sim_test1_{f}.txt'); tr = load_truth(f'sim_logs/sim_test1_{f}_truth.csv', d)
    T1[n] = (d[d.i == 1], m, tr)

fig, axs = plt.subplots(1, 4, figsize=(15, 4), sharey=True)
for a, c, n in zip(axs, C, TEST):
    d, m, tr = T1[n]; p = PRED[n]
    trm = tr[(tr.t_s >= 0) & (tr.t_s <= d.t_s.iloc[-1] + 0.05)]
    a.plot(p.x, p.y, color='#b0b0b0', lw=1, label='prediction')
    a.plot(trm.x, trm.y, color=c, label='2D model (true)')
    a.plot(d.x, d.y, ':', color=INK, lw=1.2, label='EKF estimate')
    a.plot(0.5, 0.5, 'o', color=INK); a.set_aspect('equal'); a.set_title(n); a.set_xlabel('x (m)')
axs[0].set_ylabel('y (m)'); axs[0].legend(loc='lower right'); plt.tight_layout(); plt.show()

fig, axs = plt.subplots(3, 1, figsize=(11, 8), sharex=True)
for c, n in zip(C, TEST):
    d, m, tr = T1[n]
    axs[0].plot(d.t_s, d.rho, color=c, label=n)
    axs[1].plot(d.t_s, np.degrees(d.alpha), color=c)
    axs[2].plot(d.t_s, np.degrees(d.beta), color=c)
for a, lab in zip(axs, ['ρ (m)', 'α (deg)', 'β (deg)']):
    a.set_ylabel(lab)
axs[1].axhline(90, color=MUTED, lw=.8, ls='--'); axs[1].axhline(-90, color=MUTED, lw=.8, ls='--')
axs[0].legend(ncol=4, loc='upper right'); axs[2].set_xlabel('t (s)'); axs[0].set_title('2D model, test pose 1')
plt.tight_layout(); plt.show()

rows = []
for n in TEST:
    d, m, tr = T1[n]
    trm = tr[(tr.t_s >= 0) & (tr.t_s <= d.t_s.iloc[-1] + 0.05)]
    th_end = tr.th.values[np.searchsorted(tr.t_s.values, d.t_s.iloc[-1])]
    rows.append([n, d.t_s.iloc[-1], np.hypot(np.diff(trm.x), np.diff(trm.y)).sum(), np.degrees(np.abs(d.alpha).max()),
                 np.degrees(wrap(th_end)), PRED[n].t_s.iloc[-1], np.degrees(wrap(PRED[n].th.iloc[-1])), behaviour(*SETS[n])])
SUM1 = pd.DataFrame(rows, columns=['set', 'time (s)', 'path (m)', 'max |α| (deg)', 'final θ err (deg)', 'pred. time (s)', 'pred. θ err (deg)', 'predicted'])
print(SUM1.round(2).to_string(index=False))
""")

md(r"""
## 6. Time constants measured from the logs vs `1/|λ|`

* **ρ mode.** Where the wheels are not saturated, `ρ̇ ≈ −k_ρ ρ`: the slope of `ln ρ(t)` is `λ₁ = −k_ρ`. The fit uses
  `0.03 m < ρ < 0.25 m` (below 0.25 m `k_ρ ρ` is under `VW`).
* **β mode.** Near the goal the fast `(α, β)` root has died out and `β` decays with the slow root: the slope of `ln |β|`
  over the last 45 % of the approach.
""")

code(r"""
def fit_rates(d):
    s = (d.rho > 0.03) & (d.rho < 0.25)
    lr = np.polyfit(d.t_s[s], np.log(d.rho[s]), 1)[0] if s.sum() > 10 else np.nan
    tl = d.t_s.iloc[-1]; s = (d.t_s > 0.55 * tl) & (np.abs(d.beta) > 1e-3)
    lb = np.polyfit(d.t_s[s], np.log(np.abs(d.beta[s])), 1)[0] if s.sum() > 10 else np.nan
    return lr, lb

rows = []
for n in TEST:
    d, m, tr = T1[n]
    A, lam, *_ = analyse(*SETS[n])
    ab = [l for l in lam if abs(l.real + SETS[n][0]) > 1e-6 or abs(l.imag) > 1e-9]
    slow_ab = max(ab, key=lambda l: l.real)
    lr, lb = fit_rates(d)
    rows.append([n, -SETS[n][0], lr, 1 / SETS[n][0], -1 / lr, f'{slow_ab.real:+.3f}' + (f' ± {abs(slow_ab.imag):.2f}j' if abs(slow_ab.imag) > 1e-9 else ''),
                 lb, (-1 / slow_ab.real) if slow_ab.real < -1e-9 else np.inf, (-1 / lb) if lb < 0 else np.inf])
TAU = pd.DataFrame(rows, columns=['set', 'λ_ρ theory', 'λ_ρ measured', 'τ_ρ theory (s)', 'τ_ρ measured (s)',
                                  'slow (α,β) root', 'λ_β measured', 'τ_β theory (s)', 'τ_β measured (s)'])
print(TAU.round(3).to_string(index=False))

fig, axs = plt.subplots(1, 2, figsize=(12, 3.6))
for c, n in zip(C, ['A stable', 'D not strongly stable']):
    d, m, tr = T1[n]; lr, lb = fit_rates(d)
    axs[0].semilogy(d.t_s, d.rho, color=c, label=f'{n}: slope {lr:+.3f} 1/s')
    axs[1].semilogy(d.t_s, np.abs(np.degrees(d.beta)) + 1e-3, color=c, label=f'{n}: late slope {lb:+.3f} 1/s')
axs[0].set_ylabel('ρ (m), log scale'); axs[1].set_ylabel('|β| (deg), log scale')
for a in axs: a.set_xlabel('t (s)'); a.legend()
plt.tight_layout(); plt.show()
""")

md(r"""
### Test pose 2: the strong-stability margin

Goal `(0.6, 0, 90°)`: straight ahead but turned by 90°, so `β₀ = 90°`. Set A has a positive margin (0.78), set D a
negative one (−2.11). Strong stability is the condition that keeps `α` inside `(−90°, 90°]` for large errors.
""")

code(r"""
fig, axs = plt.subplots(1, 2, figsize=(12, 4))
for c, n, f in [(C[0], 'A stable', 'A_stable'), (C[3], 'D not strongly stable', 'D_not_strong')]:
    d, m = load(f'sim_logs/sim_test2_{f}.txt'); tr = load_truth(f'sim_logs/sim_test2_{f}_truth.csv', d); d = d[d.i == 1]
    trm = tr[(tr.t_s >= 0) & (tr.t_s <= d.t_s.iloc[-1] + 0.05)]
    th_end = tr.th.values[np.searchsorted(tr.t_s.values, d.t_s.iloc[-1])]
    axs[0].plot(trm.x, trm.y, color=c, label=f'{n}: max |α| {np.degrees(np.abs(d.alpha).max()):.0f}°, '
                f'final θ err {np.degrees(wrap(th_end - np.pi / 2)):+.0f}°, {d.t_s.iloc[-1]:.1f} s')
    axs[1].plot(d.t_s, np.degrees(d.alpha), color=c, label=n)
axs[0].plot(0.6, 0, 'o', color=INK); axs[0].annotate('', (0.6, 0.08), (0.6, 0), arrowprops=dict(arrowstyle='->', color=INK))
axs[0].set_aspect('equal'); axs[0].legend(loc='lower left', fontsize=8); axs[0].set_title('2D model, test pose 2 (0.6, 0, 90°)')
axs[1].axhline(90, color=MUTED, ls='--', lw=.8); axs[1].axhline(-90, color=MUTED, ls='--', lw=.8)
axs[1].set_ylabel('α (deg)'); axs[1].set_xlabel('t (s)'); axs[1].legend(); plt.tight_layout(); plt.show()
""")

md(r"""
## 7. The digits "91": three ways to take the corners

`ROUTE = 1`, gain set A, `EPS = 2 cm` (2D model). Metrics on the simulator's true path: largest and RMS distance from the
reference polyline, path length, run time, end error.
""")

code(r"""
CORNERS = {'CORNER 0: turn in place': 'sim_91_corner0_turn', 'CORNER 1: bisector': 'sim_91_corner1_bisector',
           'CORNER 2: outgoing heading': 'sim_91_corner2_pose'}
D91 = {}
fig, axs = plt.subplots(1, 3, figsize=(15, 5.5))
rows = []
for a, c, (n, f) in zip(axs, C, CORNERS.items()):
    d, m = load(f'sim_logs/{f}.txt'); tr = load_truth(f'sim_logs/{f}_truth.csv', d)
    trm = tr[(tr.t_s >= 0) & (tr.t_s <= d.t_s.iloc[-1])]
    D91[n] = (d, m, trm)
    off = off_path(trm.x.values, trm.y.values)
    a.plot(*page(X_REF, Y_REF), '--', color=INK, lw=1, label='reference')
    a.plot(*page(trm.x, trm.y), color=c, label='2D model (true)')
    a.plot(*page(d.x, d.y), ':', color=INK, lw=1, label='EKF estimate')
    a.set_aspect('equal'); a.set_title(n); a.set_xlabel('page x = −y (m)')
    end = np.hypot(trm.x.iloc[-1] - X_REF[-1], trm.y.iloc[-1] - Y_REF[-1])
    rows.append([n, 100 * off.max(), 100 * np.sqrt(np.mean(off ** 2)), np.hypot(np.diff(trm.x), np.diff(trm.y)).sum(),
                 d.t_s.iloc[-1], 100 * end, 100 * np.hypot(d.x - np.interp(d.t_s, tr.t_s, tr.x), d.y - np.interp(d.t_s, tr.t_s, tr.y)).max()])
axs[0].set_ylabel('page y = x (m)'); axs[0].legend(loc='lower right')
plt.tight_layout(); plt.show()
CORN = pd.DataFrame(rows, columns=['corners', 'max off-path (cm)', 'RMS off-path (cm)', 'path (m)', 'time (s)', 'end error (cm)', 'max |EKF − true| (cm)'])
print(CORN.round(2).to_string(index=False))
print(f'reference path {np.hypot(np.diff(X_REF), np.diff(Y_REF)).sum():.3f} m')
""")

md(r"""
**Reading.** Turning in place makes every stroke a straight line with `α ≈ β ≈ 0` at its start, so the controller only
corrects small lateral errors. The bisector heading asks for half the turn while moving, so each corner is rounded. With
the outgoing heading (pure move to pose) `β` starts at the full turn (90–135°) at every corner; the controller has to
swing far out to arrive already turned. For digits made of straight strokes, the vertices need a turn in place and the
strokes need the pose law.
""")

md(r"""
## 8. The Kalman filter inside the loop

Same filter as Lab 12 (`x = [x, y, θ]`, `z` = gyro course, `H = [0 0 1]`). The digits run, CORNER 0.

* `P22` = variance of the heading error (rad²); `P02`, `P12` = covariances of the x and y errors with the heading error.
* `K = [P02, P12, P22]ᵀ / S`, `S = P22⁻ + R`. `K22` is the share of the innovation that goes into the heading;
  `K02`, `K12` move x and y because their errors are correlated with the heading error.
* The update runs only when the gyro sent a new sample (`newz = 1`). The 2D model refreshes its sensors every 20 ms and
  the loop runs every 10 ms: without the check, every second update would reuse the same measurement and shrink `P`
  twice for one piece of information (`K22` zigzags). On the robot (loop ≈ 80 ms) every loop has a new sample.
* In the 2D model the gyro has no noise or bias and the wheels do not slip, so the innovation is tiny; the shapes of
  `P` and `K` are the same as on the robot, because they depend only on `Q`, `R`, `P0` and the path, not on the data.
""")

code(r"""
d, m, trm = D91['CORNER 0: turn in place']
fig, axs = plt.subplots(3, 2, figsize=(13, 8), sharex=True)
for a, col, c in zip(axs[:, 0], ['P02', 'P12', 'P22'], C):
    a.plot(d.t_s, d[col], color=c); a.set_ylabel(col + (' (rad²)' if col == 'P22' else ' (m·rad)'))
u = d.newz == 1                                 # K of the lines where the update ran
for a, col, c in zip(axs[:, 1], ['K02', 'K12', 'K22'], C):
    a.plot(d.t_s[u], d[col][u], color=c); a.set_ylabel(col + (' (–)' if col == 'K22' else ' (m/rad)'))
axs[0, 0].set_title('state covariance P (after each update)'); axs[0, 1].set_title('Kalman gain K (update steps)')
axs[2, 0].set_xlabel('t (s)'); axs[2, 1].set_xlabel('t (s)'); plt.tight_layout(); plt.show()

fig, axs = plt.subplots(2, 1, figsize=(13, 5.5), sharex=True)
b = 2 * np.sqrt(d.S); u = d.newz == 1          # updates only
axs[0].fill_between(d.t_s, -np.degrees(b), np.degrees(b), color=C[0], alpha=.15, lw=0, label='±2√S')
axs[0].plot(d.t_s[u], np.degrees(d.innov[u]), color=C[0], lw=1, label='innovation ν = z − θ⁻')
inside = np.mean(np.abs(d.innov[u]) <= b[u])
axs[0].set_ylabel('deg'); axs[0].legend(loc='upper right'); axs[0].set_title(f'innovation, {100*inside:.1f} % inside ±2√S')
axs[1].semilogy(d.t_s, d.R, color=C[1], label='R = n2·t + sb2·t² (gyro course variance)')
axs[1].semilogy(d.t_s, d.P22, color=C[2], label='P22 after the update')
axs[1].set_ylabel('rad², log'); axs[1].set_xlabel('t (s)'); axs[1].legend(); plt.tight_layout(); plt.show()
""")

md(r"""
### Replay: the same filter offline, and what-if settings

The replay recomputes everything from the raw `encL, encR, gz, ts` exactly as the blocks do. First check: it must
reproduce the logged `course`. Then the same log is replayed with other settings, against the simulator's true heading:

| case | change | what it imitates |
|---|---|---|
| baseline | Lab 12 values | — |
| gyro bias | +0.5 °/s added to `gz` | an uncalibrated gyro (Lab 12, T3) |
| R tiny | `R = 1e-8` constant | trusting the gyro completely |
| R huge | `R = 1` constant | ignoring the gyro: odometry only |
""")

code(r"""
def replay(d, m, k2=None, n2=None, sb2=None, P22_0=None, add_bias=0.0, R_const=None):
    k2 = m['k2'] if k2 is None else k2; n2 = m['n2'] if n2 is None else n2
    sb2 = m['sb2'] if sb2 is None else sb2; P22 = m['P22_0'] if P22_0 is None else P22_0
    r, B = m['r'], m['B']
    thl, thr = np.radians(d.encL.values), np.radians(d.encR.values)
    dl = np.diff(thl, prepend=0.0) * r; dr = np.diff(thr, prepend=0.0) * r
    dt = np.diff(d.ts.values, prepend=d.ts.values[0]) * m['TICK']
    nz = d.newz.values
    cg = np.cumsum(m['GS'] * ((d.gz.values + 1000 * add_bias) / 1000 - m['b0']) / (1 + m['sgyr']) * dt * np.pi / 180)
    x = y = th = P02 = P12 = 0.0
    out = np.zeros((len(d), 9))
    for k in range(len(d)):
        ds, dth = (dr[k] + dl[k]) / 2, (dr[k] - dl[k]) / B
        sth2 = k2 * (abs(dr[k]) + abs(dl[k])) / B ** 2; ssth = k2 * (abs(dr[k]) - abs(dl[k])) / (2 * B)
        x += ds * np.cos(th); y += ds * np.sin(th)
        P02 += -ds * np.sin(th) * P22 + np.cos(th) * ssth
        P12 += ds * np.cos(th) * P22 + np.sin(th) * ssth
        P22 += sth2; th += dth
        tk = d.t.values[k] / 1000
        R = R_const if R_const is not None else n2 * tk + sb2 * tk * tk + 1e-8
        nu = nz[k] * wrap(cg[k] - th); S = P22 + R
        K02, K12, K22 = P02 / S, P12 / S, P22 / S
        x += K02 * nu; y += K12 * nu; th += K22 * nu
        P02 -= nz[k] * K02 * P22; P12 -= nz[k] * K12 * P22; P22 -= nz[k] * K22 * P22
        out[k] = (x, y, th, P22, K22, nu, S, P02, P12)
    return pd.DataFrame(out, columns=['x', 'y', 'th', 'P22', 'K22', 'nu', 'S', 'P02', 'P12'])

d, m, trm = D91['CORNER 0: turn in place']
tr_full = load_truth('sim_logs/sim_91_corner0_turn_truth.csv', d)
base = replay(d, m)
print(f'replay vs logged: max |course| diff {np.degrees(np.abs(base.th - d.course)).max():.2e} deg, '
      f'max |x| diff {np.abs(base.x - d.x).max():.2e} m')
th_true = np.interp(d.t_s, tr_full.t_s, tr_full.th)
CASES = {'baseline': {}, 'gyro bias +0.5 °/s': {'add_bias': 0.5}, 'R tiny (1e-8)': {'R_const': 1e-8}, 'R huge (1)': {'R_const': 1.0}}
fig, axs = plt.subplots(1, 3, figsize=(15, 4))
rows = []; nzk = d.newz.values == 1
for c, (n, kw) in zip(C, CASES.items()):
    rp = replay(d, m, **kw)
    err = np.degrees(wrap(rp.th - th_true))
    axs[0].plot(d.t_s, err, color=c, label=n); axs[1].plot(d.t_s[nzk], rp.K22[nzk], color=c, label=n)
    axs[2].plot(*page(rp.x, rp.y), color=c, label=n)
    rows.append([n, np.asarray(err)[-1], np.abs(err).max(), np.mean((np.abs(rp.nu) <= 2 * np.sqrt(rp.S))[nzk]) * 100])
axs[2].plot(*page(X_REF, Y_REF), '--', color=INK, lw=1)
axs[0].set_ylabel('heading error vs truth (deg)'); axs[1].set_ylabel('K22'); axs[2].set_aspect('equal')
for a in axs[:2]: a.set_xlabel('t (s)')
axs[0].legend(); axs[2].set_title('replayed estimate'); plt.tight_layout(); plt.show()
print(pd.DataFrame(rows, columns=['case', 'final θ err (deg)', 'max |θ err| (deg)', '% innov. inside ±2√S']).round(2).to_string(index=False))
""")

md(r"""
**Reading.**

* **Gyro bias.** The heading drifts by ≈ 32° in 64 s (0.5 °/s × 64 s) and the innovations still stay inside `±2√S`: the
  estimate follows the gyro, so `z − θ⁻` stays small, and `R(t)` widens the band with time anyway. The consistency test
  cannot see a constant bias, and no value of `R` removes it, because the filter treats the gyro course as unbiased.
  The fix is a bias state, `x = [x, y, θ, b]`, or a good calibration at rest (what the program does for 10 s).
* **R tiny** makes `K22 → 1`: the estimate *is* the gyro course. **R huge** makes `K22 → 0`: odometry only. In the 2D
  model the wheels do not slip, so odometry alone is already right here; on the real robot it is not (Lab 10: −11° of
  course lost over the "91").
""")

md(r"""
## 9. Real robot

Expected files (pull them with `python trik_robot.py --ip <robot ip> pull mtp_log.txt .` and rename):

| file | `init` settings |
|---|---|
| `mtp_test1_A.txt` | `ROUTE = 0`, gain set A, test pose (0.5, 0.5, 0) |
| `mtp_91.txt` | `ROUTE = 1`, `CORNER = 0`, gain set A |

The cell estimates the loop period, the real motor gain `G` (wheel speed / power while driving), the time constants, the
innovation consistency, and the final error of the estimate. The tape measurement of the end pose goes into `END_MEAS`.
""")

code(r"""
END_MEAS = {'mtp_91.txt': None}      # measured end pose with a tape: (x_cm, y_cm, heading_deg) in the start frame

def real_report(fn):
    d, m = load(fn)
    if d is None:
        print(f'{fn}: not found - upload it next to the notebook (Colab: Files panel) and run again')
        return None
    dt = d.t_s.diff().median()
    print(f'{fn}: {len(d)} lines, {d.t_s.iloc[-1]:.1f} s, loop period median {1000*dt:.0f} ms, waypoints reached {int(d.i.max()) - 1}')
    # motor gain: wheel speed (rad/s) per % while driving (mode 0, both wheels forward)
    w = np.radians(np.gradient(d.encR.values, d.t_s.values)); u = d.pR.shift(1).values
    s = (d['mode'] == 0) & (np.abs(u) > 15) & np.isfinite(w)
    G_est = np.median(w[s] / u[s]) if s.sum() > 20 else np.nan   # encoders count with the program's power sign
    print(f'motor gain G used {m["G"]}, estimated {abs(G_est):.3f} rad/s per % -> gains scaled by {abs(G_est)/m["G"]:.2f}')
    u = d.newz == 1
    inside = np.mean(np.abs(d.innov[u]) <= 2 * np.sqrt(d.S[u]))
    print(f'innovations inside ±2√S: {100*inside:.1f} % (about 95 % if Q and R are right)')
    lr, lb = fit_rates(d[d.i == 1]) if m['ROUTE'] == 0 else (np.nan, np.nan)
    if m['ROUTE'] == 0:
        k = abs(G_est) / m['G']
        A, lam, *_ = analyse(m['KRHO'] * k, m['KALPHA'] * k, m['KBETA'] * k)
        print(f'rho slope {lr:+.3f} (theory with the real G {-m["KRHO"]*k:+.3f}), beta slope {lb:+.3f} (theory {max(lam.real):+.3f})')
    fig, axs = plt.subplots(1, 3, figsize=(15, 4))
    if m['ROUTE'] == 1:
        axs[0].plot(*page(X_REF, Y_REF), '--', color=INK, lw=1, label='reference')
        axs[0].plot(*page(d.x, d.y), color=C[0], label='EKF estimate')
        axs[0].plot(*page(*xy_odom(d, m)), color=C[1], lw=1, label='odometry only')
    else:
        axs[0].plot(d.x, d.y, color=C[0], label='EKF estimate'); axs[0].plot(m['X_test'], m['Y_test'], 'o', color=INK)
    axs[0].set_aspect('equal'); axs[0].legend()
    b = 2 * np.sqrt(d.S)
    axs[1].fill_between(d.t_s, -np.degrees(b), np.degrees(b), color=C[0], alpha=.15, lw=0, label='±2√S')
    axs[1].plot(d.t_s[u], np.degrees(d.innov[u]), color=C[0], lw=1, label='innovation'); axs[1].legend(); axs[1].set_ylabel('deg')
    for col, c in zip(['K02', 'K12', 'K22'], C): axs[2].plot(d.t_s[u], d[col][u], color=c, label=col)
    axs[2].legend(); axs[2].set_xlabel('t (s)'); plt.tight_layout(); plt.show()
    return d, m

def xy_odom(d, m):
    thl, thr = np.radians(d.encL.values), np.radians(d.encR.values)
    dl = np.diff(thl, prepend=0.0) * m['r']; dr = np.diff(thr, prepend=0.0) * m['r']
    th = np.cumsum((dr - dl) / m['B']); ds = (dr + dl) / 2
    th_prev = np.r_[0, th[:-1]]
    return np.cumsum(ds * np.cos(th_prev)), np.cumsum(ds * np.sin(th_prev))

REAL = {fn: real_report(fn) for fn in ['mtp_test1_A.txt', 'mtp_91.txt']}
""")

md(r"""
## 10. Assumptions of the analysis
""")

code(r"""
lam_fast = {n: np.max(np.abs(analyse(*SETS[n])[1])) for n in TEST}
Tm = {'Lab 5, ±100 %': 0.045, 'Lab 5, ±30 %': 0.25, 'Lab 5, ±10 %': 0.33}
rows = [['motor pole 1/T_m vs fastest closed-loop pole (set A: %.2f 1/s)' % lam_fast['A stable'],
         ', '.join(f'{k}: {1/v:.1f} 1/s' for k, v in Tm.items()),
         'holds at high power only; at 20–30 % the motor pole (≈ 4 1/s) is only 2× faster than the α mode'],
        ['linearisation is local', f'saturation VW = 0.12 m/s active for ρ > {0.12/0.42:.2f} m',
         'far from the goal the speed is capped; the eigenvalues describe only the last ~0.3 m'],
        ['continuous time: |λ|·dt ≪ 1', f'2D model dt = 10 ms: {lam_fast["A stable"]*0.01:.3f};  robot dt ≈ 80 ms: {lam_fast["A stable"]*0.08:.2f}',
         'holds in the 2D model; on the robot 0.17 is small but not negligible'],
        ['perfect pose', 'EKF estimate vs truth (2D model) < 1 cm; robot: wheel slip, gyro drift',
         'pose error enters as a disturbance; the controller drives the estimate, not the robot, to the goal']]
print(pd.DataFrame(rows, columns=['assumption', 'numbers', 'verdict']).to_string(index=False))
""")

md(r"""
## 11. Summary
""")

code(r"""
print('Gain sets (robot units) - eigenvalues, prediction, 2D model:')
print(EIG[EIG.set.isin(TEST)][['set', 'eigenvalues (1/s)', 'strong margin', 'predicted behaviour']].to_string(index=False))
print()
print(TAU[['set', 'τ_ρ theory (s)', 'τ_ρ measured (s)', 'τ_β theory (s)', 'τ_β measured (s)']].round(2).to_string(index=False))
print()
print(CORN.round(2).to_string(index=False))
""")

md(r"""
**Short analysis (2D model).**

* The four gain sets behave as the eigenvalues predict. Set A reaches the pose; the slow `β` root (`τ ≈ 5 s`) leaves
  ≈ 15° of heading error when the 2 cm threshold stops the run. `k_β = 0` has a zero eigenvalue: `β` never changes, so
  the robot arrives with the heading it had (≈ 52° off). `k_α < k_ρ` puts a complex pair in the right half-plane: the
  path loops and the approach takes 2.5× longer. Set D has the fastest `β` root and arrives within 1°, but its
  strong-stability margin is negative: with a 90° heading change (test 2) `α` reaches 83°, close to the point where
  the robot would have to back up.
* The measured slopes of `ln ρ` and `ln |β|` agree with `λ₁ = −k_ρ` and the slow `(α, β)` root within a few per cent.
* For the "91" the vertices need a turn in place: pure move to pose with the outgoing heading swings up to 20 cm out at
  the 90–135° corners.
* The EKF estimate stays within 2 mm of the simulator's true pose (CORNER 0 run). `K22` starts at 1 (at `t = 0` the gyro
  course is exact, `R = 0`) and falls as `R(t)` grows. `P22` jumps at every turn in place: `Q` grows with the wheel travel
  `|d_r| + |d_l|`, and in a turn both wheels travel while `ds = 0`. `P02`, `P12` (and `K02`, `K12`) build up along each
  straight through `−ds·sin θ·P22` and `ds·cos θ·P22`, so their sign follows the direction of travel; the gyro updates
  pull them back toward 0.
* Real robot: see section 9 when the logs are in.
""")

nb = nbf.v4.new_notebook()
nb["cells"] = cells
nb["metadata"] = {"kernelspec": {"name": "python3", "display_name": "Python 3"}, "language_info": {"name": "python"}}
nbf.write(nb, LAB / "Lab13_move_to_pose.ipynb")
print("wrote", LAB / "Lab13_move_to_pose.ipynb")
