"""Write and execute the three lab notebooks:  python3 make_notebooks.py [13] [14] [15]"""
import sys
from concurrent.futures import ProcessPoolExecutor

import nbformat as nbf

import make_programs as mp
from nb_common import COMMON

cells = []


def md(s):
    cells.append(nbf.v4.new_markdown_cell(s.strip('\n')))


def code(s):
    cells.append(nbf.v4.new_code_cell(s.strip('\n')))


KF13 = "KF = dict(P22=1e-4, Q=4e-4, R=2.5e-5)        # Kalman settings of the professor's Lab 13 program"
KF14 = "KF = dict(P22=0.01, Q=0.02, R=0.073)         # Kalman settings of the professor's Lab 14 program"


# =============================================================================================== Lab 13
def lab13():
    md(r"""
# Lab 13 — Move to pose, digits 9 1

**Programs:** `Moving_to_pose_91.qrs` (robot), `Moving_to_pose_91_sim.qrs` (2D model) — the professor's `Moving_to_pose.qrs` with small changes (listed in
`README.md`). Loop: *Gyro angle → Odometry → Kalman filter → Ref param calc → Control calc / Turn on the spot → motors → log*.

**Data.** The program writes `trajectory_data.txt` with the professor's four columns `theta_l, theta_r, gyro, t`. The Kalman filter has no
random part, so running the same lines on this log gives back `x, y, course, P, K` and the innovation of every step (`replay` below).
`sim_logs/*.txt` are logs of the TRIK 2D model, `*_truth.csv` the true pose from the simulator. A real log goes next to the notebook as
`mtp_91_real.txt`.

1 poses · 2 stability analysis · 3 gains in robot units · 4 eigenvalues of the gain sets · 5 predicted vs simulated · 6 time constants ·
7 digits and corners · 8 Kalman filter plots (2D model, and the filter on a real drive) · 9 real robot · 10 assumptions · 11 summary
""")
    code("HERE = '13_Move-to-pose+Obstacle_avoidance/Lab13/'\n" + COMMON.strip('\n') + '\n\n' + KF13)
    md(r"""
## 1. Poses for "91" and the three ways to take a corner

The robot starts at the bottom of the 9 and faces up the stem: start pose `(0, 0, 0)`, x forward, y to the left, angles counter-clockwise.
The stroke from the closed loop of the 9 to the top of the 1 is the flag of the 1, so the pen stays down.

`θ_in` = direction of the stroke that arrives, `θ_out` = direction of the stroke that leaves. The program has two headings per point:
`Theta_ref` (arrival, used by the move-to-pose law) and `Theta_out` (reached by turning on the spot).

| option | `Theta_ref` | `Theta_out` | what happens at the corner |
|---|---|---|---|
| **turn on the spot** (used) | θ_in | θ_out | straight strokes, sharp corners |
| bisector (as in the professor's square) | middle | middle | rounded corners, no stop |
| outgoing heading only | θ_out | θ_out | wide swing before the corner |
""")
    code(r"""
seg = np.arctan2(np.diff(YP), np.diff(XP)); rows = []
for k in range(1, len(XP)):
    a = seg[k - 1]; b = seg[k] if k < len(XP) - 1 else a
    rows.append([k - 1, XP[k], YP[k], np.degrees(a), np.degrees(b), np.degrees(wrap(b - a)), np.degrees(wrap(a + wrap(b - a) / 2))])
WP = pd.DataFrame(rows, columns=['i', 'x (m)', 'y (m)', 'θ_in (deg)', 'θ_out (deg)', 'turn (deg)', 'bisector (deg)'])
print(WP.round(1).to_string(index=False))
print(f'path length {np.hypot(np.diff(XP), np.diff(YP)).sum():.2f} m, turning {WP["turn (deg)"].abs().sum():.0f} deg')
""")
    md(r"""
## 2. Stability analysis

**Errors** (goal `x_g, y_g, θ_g`): `ρ = √(Δx² + Δy²)` (`distance`), `α = wrap(atan2(Δy, Δx) − θ)` (`courseAngle`), `β = wrap(θ_g − θ − α)` (`pose`).

**Polar kinematics.** With `ẋ = v cos θ`, `ẏ = v sin θ`, `θ̇ = ω` and the line of sight `φ = atan2(Δy, Δx) = θ + α`:

* `ρ̇ = −v cos(φ − θ) = −v cos α` (only the part of the speed along the line of sight shortens the distance);
* `φ̇ = v sin α / ρ` (the sideways part turns the line of sight), so `α̇ = φ̇ − θ̇ = v sin α / ρ − ω`;
* `β = θ_g − φ`, so `β̇ = −v sin α / ρ`.

**Closed loop** with `v = k_ρ ρ`, `ω = k_α α + k_β β`:

```
ρ̇ = −k_ρ ρ cos α        α̇ = k_ρ sin α − k_α α − k_β β        β̇ = −k_ρ sin α
```

**Linearised at the goal** (`sin α ≈ α`, `cos α ≈ 1`):

```
      ⎡ −k_ρ       0           0  ⎤
A  =  ⎢   0   −(k_α − k_ρ)   −k_β ⎥        det(λI − A) = (λ + k_ρ) (λ² + (k_α − k_ρ) λ − k_ρ k_β)
      ⎣   0      −k_ρ          0  ⎦
```

`λ₁ = −k_ρ`; `λ₂,₃ = (−(k_α − k_ρ) ± √((k_α − k_ρ)² + 4 k_ρ k_β)) / 2`.

| property | condition |
|---|---|
| all eigenvalues negative | `k_ρ > 0`, `k_β < 0`, `k_α > k_ρ` |
| heading does not oscillate | `(k_α − k_ρ)² ≥ −4 k_ρ k_β` |
| strong stability (α stays within ±90°, no reversing) | `k_α + 5/3 k_β − 2/π k_ρ > 0` |
""")
    md(r"""
## 3. Gains in robot units

The program computes motor power in %. In steady state a wheel turns at `G·u` rad/s, so

```
v = r G u_v ,   ω = (2 r G / B) u_ω        with  u_v = (u_R + u_L)/2,  u_ω = (u_R − u_L)/2 = steer
k_ρ = r G · 40 ,   k_α = (2 r G / B) · 50 ,   k_β = (2 r G / B) · (−20) ,   v₀ = r G · 20  (the constant +20 %)
```

`G` = 0.096 rad/s per % in the 2D model and 0.16 on the course robot (fitted on the Lab 10 / 11 logs; the Lab 12 logs give 0.16–0.18, Lab 5 0.157–0.161 at full power).

**The +20 %.** The professor's speed is `40·ρ + 20`, not `40·ρ`: without the constant the robot would creep at the end and not overcome friction.
`v = k_ρ ρ + v₀ = (k_ρ + v₀/ρ) ρ`, so the gain in the analysis is `k_ρ + v₀/ρ` and it grows near the goal. `k_α > k_ρ + v₀/ρ` holds only for
`ρ > v₀/(k_α − k_ρ)`: closer than that the heading loop is not stable any more, which is why the point has to count as reached at a few cm.
""")
    code(r"""
def units(g, rob):
    a, b = rob['r'] * rob['G'], 2 * rob['r'] * rob['G'] / rob['B']
    return a * g[0], b * g[2], b * g[3], a * g[1]                  # k_rho, k_alpha, k_beta (1/s), v0 (m/s)

FINAL = (40, 20, 50, -20)                                          # k_rho, v_min, k_alpha, k_beta in %
rows = []
for n, rob in (('2D model', SIM), ('real robot', REAL)):
    for m, g in (('professor (40, 20, 50, −30)', (40, 20, 50, -30)), ('mine (40, 20, 50, −20)', FINAL)):
        kr, ka, kb, v0 = units(g, rob)
        rows.append([n, m, kr, ka, kb, v0, 100 * v0 / (ka - kr), ka + 5 / 3 * kb - 2 / np.pi * kr])
print(pd.DataFrame(rows, columns=['robot', 'gains (%)', 'k_ρ (1/s)', 'k_α (1/s)', 'k_β (1/s)', 'v₀ (m/s)', 'stable for ρ > (cm)', 'strong margin']).round(3).to_string(index=False))
""")
    md(r"""
With the professor's `k_β = −30` the strong-stability margin is `50 − 5/3·30 = 0` minus the small `2/π·k_ρ`: exactly on the border. I use `k_β = −20`,
which makes it clearly positive. The strokes are straight, so β is small and the weaker `k_β` costs nothing.
""")
    md(r"""
## 4. Eigenvalues of the gain sets

The four required sets, tested with `v_min = 0` as in the theory. `k_ρ = 100 %/m` gives about the same speed as `40·ρ + 20` on a 0.3 m stroke.
""")
    code(r"""
SETS = {'A stable': (100, 0, 50, -20), 'B k_β = 0': (100, 0, 50, 0), 'C k_α < k_ρ': (100, 0, 2, -20), 'D not strongly stable': (100, 0, 50, -50)}

def analyse(g, rob=SIM):
    kr, ka, kb, _ = units(g, rob)
    lam = np.linalg.eigvals(np.array([[-kr, 0, 0], [0, -(ka - kr), -kb], [0, -kr, 0]]))
    ab = np.roots([1, ka - kr, -kr * kb]); slow = max(ab, key=lambda l: l.real)
    margin = ka + 5 / 3 * kb - 2 / np.pi * kr
    if slow.real > 1e-9: txt = 'unstable, growing oscillation'
    elif slow.real > -1e-9: txt = 'reaches the point, heading not controlled (λ = 0)'
    elif margin < 0: txt = 'stable near the goal, α may leave ±90°'
    else: txt = 'stable'
    return dict(kr=kr, ka=ka, kb=kb, lam=ab, slow=slow, margin=margin, txt=txt)

fmt = lambda l: f'{l.real:+.3f}' + (f'{l.imag:+.3f}j' if abs(l.imag) > 1e-9 else '')
rows = []
for n, g in {**SETS, 'final (without the +20 %)': (40, 0, 50, -20)}.items():
    a = analyse(g)
    rows.append([n, g[0], g[2], g[3], round(a['kr'], 3), round(a['ka'], 3), round(a['kb'], 3), f"{-a['kr']:+.3f}", ', '.join(map(fmt, a['lam'])),
                 a['ka'] > a['kr'] and a['kb'] < 0, bool((a['ka'] - a['kr']) ** 2 >= -4 * a['kr'] * a['kb']), round(a['margin'], 2),
                 round(1 / a['kr'], 1), round(-1 / a['slow'].real, 1) if a['slow'].real < -1e-9 else '∞', a['txt']])
EIG = pd.DataFrame(rows, columns=['set', 'k_ρ %', 'k_α %', 'k_β %', 'k_ρ', 'k_α', 'k_β', 'λ₁', 'λ₂, λ₃', 'stable', 'no oscill.', 'strong margin', 'τ_ρ (s)', 'τ_β (s)', 'prediction'])
print(EIG.to_string(index=False))
""")
    md(r"""
## 5. Four gain sets: predicted against the 2D model

Test pose 1: `(0.4, 0.4, 0°)`; test pose 2: `(0.6, 0, 90°)` for A and D. *Predicted* = the same control lines with ideal motors and perfect pose;
*2D model* = the block program with other numbers in its first block (stop at 1 cm or after 20 s, no turn on the spot).
""")
    code(r"""
def law(x, y, th, goal, g):
    dx, dy = goal[0] - x, goal[1] - y; rho = np.hypot(dx, dy); los = np.arctan2(dy, dx)
    al, be = wrap(los - th), wrap(goal[2] - los)
    steer = np.clip(g[2] * al + g[3] * be, -60, 60); s = (g[0] * rho + g[1]) * np.cos(al)
    return rho, al, be, np.clip(s - steer, -100, 100), np.clip(s + steer, -100, 100)

def predict(g, goal, rob=SIM, dt=0.01, tmax=20, eps=0.01):
    x = y = th = 0.0; out = []
    for k in range(int(tmax / dt)):
        rho, al, be, ul, ur = law(x, y, th, goal, g); out.append((k * dt, x, y, th, rho, al, be))
        if rho < eps: break
        v, w = rob['r'] * rob['G'] * (ur + ul) / 2, rob['r'] * rob['G'] * (ur - ul) / rob['B']
        x += v * np.cos(th) * dt; y += v * np.sin(th) * dt; th += w * dt
    return pd.DataFrame(out, columns=['t_s', 'x', 'y', 'th', 'rho', 'al', 'be'])

def errors(d, goal):
    los = np.arctan2(goal[1] - d.y, goal[0] - d.x)
    return d.assign(rho=np.hypot(goal[0] - d.x, goal[1] - d.y), al=wrap(los - d.course), be=wrap(goal[2] - los))

GOAL = {1: (0.4, 0.4, 0.0), 2: (0.6, 0.0, np.pi / 2)}
FILE = {'A stable': 'A_stable', 'B k_β = 0': 'B_kbeta0', 'C k_α < k_ρ': 'C_kalpha_small', 'D not strongly stable': 'D_not_strong'}
RUN = {(t, n): errors(load(f'sim_logs/test{t}_{f}.txt', SIM, KF), GOAL[t]) for n, f in FILE.items() for t in (1, 2) if t == 1 or f[0] in 'AD'}

fig, axs = plt.subplots(1, 4, figsize=(15, 4), sharey=True)
for a, c, n in zip(axs, C, SETS):
    p = predict(SETS[n], GOAL[1]); d = RUN[1, n]; tr = truth(f'sim_logs/test1_{FILE[n]}_truth.csv')
    a.plot(p.x, p.y, color='#a8a8a8', lw=3, label='predicted'); a.plot(tr.x, tr.y, color=c, label='2D model')
    a.plot(*GOAL[1][:2], 'o', color=INK); a.set_aspect('equal'); a.set_title(n); a.set_xlabel('x (m)')
axs[0].set_ylabel('y (m)'); axs[0].legend(loc='lower right'); plt.tight_layout(); plt.show()

fig, axs = plt.subplots(3, 1, figsize=(12, 7.5), sharex=True)
for c, n in zip(C, SETS):
    d = RUN[1, n]
    axs[0].plot(d.t_s, d.rho, color=c, label=n); axs[1].plot(d.t_s, np.degrees(d.al), color=c, lw=1.2); axs[2].plot(d.t_s, np.degrees(d.be), color=c, lw=1.2)
for a, lab in zip(axs, ['ρ (m)', 'α (deg)', 'β (deg)']): a.set_ylabel(lab)
axs[0].legend(ncol=4); axs[2].set_xlabel('t (s)'); axs[0].set_title('ρ, α, β of the four gain sets, 2D model, test pose 1'); plt.tight_layout(); plt.show()

rows = []
for (t, n), d in RUN.items():
    p = predict(SETS[n], GOAL[t]); tr = truth(f'sim_logs/test{t}_{FILE[n]}_truth.csv')
    ok = d.rho.iloc[-1] < 0.02; e = lambda th: f'{np.degrees(wrap(th - GOAL[t][2])):+.0f}°'
    amax = lambda q: np.degrees(np.abs(q.al[q.rho > 0.05]).max())
    rows.append([t, n, f'{p.t_s.iloc[-1]:.1f}' if p.rho.iloc[-1] < .02 else 'not reached', f'{d.t_s.iloc[-1]:.1f}' if ok else 'not reached',
                 e(p.th.iloc[-1]), e(tr.theta.iloc[-1]), round(amax(p)), round(amax(d)), analyse(SETS[n])['txt']])
SUM = pd.DataFrame(rows, columns=['test', 'set', 'time pred. (s)', 'time 2D (s)', 'θ error pred.', 'θ error 2D', 'max |α| pred.', 'max |α| 2D', 'prediction from the eigenvalues'])
print(SUM.to_string(index=False))
""")
    code(r"""
fig, axs = plt.subplots(1, 2, figsize=(12, 3.8))
for c, n in ((C[0], 'A stable'), (C[3], 'D not strongly stable')):
    tr = truth(f'sim_logs/test2_{FILE[n]}_truth.csv'); d = RUN[2, n]
    axs[0].plot(tr.x, tr.y, color=c, label=n); axs[1].plot(d.t_s, np.degrees(d.al), color=c, label=n)
axs[0].plot(*GOAL[2][:2], 'o', color=INK); axs[0].annotate('', (0.6, 0.1), (0.6, 0), arrowprops=dict(arrowstyle='->', color=INK))
axs[0].set_aspect('equal'); axs[0].legend(); axs[0].set_title('test pose 2: (0.6, 0, 90°), 2D model'); axs[0].set_xlabel('x (m)'); axs[0].set_ylabel('y (m)')
for v in (90, -90): axs[1].axhline(v, color=MUTED, ls='--', lw=.8)
axs[1].set_ylabel('α (deg)'); axs[1].set_xlabel('t (s)'); axs[1].set_title('strong stability: does α stay within ±90°?'); plt.tight_layout(); plt.show()
""")
    md(r"""
## 6. Time constants from the logs

* `ρ`: slope of `ln ρ(t)` = `−k_ρ` while `cos α ≈ 1` (last part of the run, 2 cm < ρ < 20 cm).
* `β`: near the goal the fast root has died out, the slope of `ln |β|` = the slow root (same part of the run).
* With the `+20 %` the distance follows `ρ̇ = −(k_ρ ρ + v₀) cos α`: a straight line of `−ρ̇ / cos α` against `ρ` gives `k_ρ` (slope) and `v₀`
  (offset). This works on the digit runs too, also on the real log.
""")
    code(r"""
def slope(d, col, lo=0.02, hi=0.20):
    s = (d.rho > lo) & (d.rho < hi) & (np.abs(d[col]) > 1e-3)
    return np.polyfit(d.t_s[s], np.log(np.abs(d[col][s])), 1)[0] if s.sum() > 20 else np.nan

rows = []
for n in ('A stable', 'B k_β = 0', 'D not strongly stable'):
    d, a = RUN[1, n], analyse(SETS[n]); sr, sb = slope(d, 'rho'), slope(d, 'be')
    rows.append([n, 1 / a['kr'], -1 / sr, -1 / a['slow'].real if a['slow'].real < -1e-9 else np.inf, -1 / sb if sb < -5e-3 else np.inf])
TAU = pd.DataFrame(rows, columns=['set', 'τ_ρ = 1/|λ₁| (s)', 'τ_ρ measured (s)', 'τ_β = 1/|λ_slow| (s)', 'τ_β measured (s)'])
print(TAU.round(2).to_string(index=False))
fig, axs = plt.subplots(1, 2, figsize=(12, 3.4))
for c, n in zip(C, SETS):
    if n[0] == 'C': continue
    d = RUN[1, n]; axs[0].semilogy(d.t_s, d.rho, color=c, label=n); axs[1].semilogy(d.t_s, np.degrees(np.abs(d.be)) + 1e-2, color=c, label=n)
axs[0].set_ylabel('ρ (m), log'); axs[1].set_ylabel('|β| (deg), log'); axs[0].legend()
for a in axs: a.set_xlabel('t (s)')
plt.tight_layout(); plt.show()
""")
    md(r"""
## 7. The digits "91"

Same program, only the two heading tables differ. Distances are measured on the simulator's true path.
""")
    code(r"""
def follow(d, goals, thr, eps):
    '''the i / arrived / turn logic of the program on the replayed pose -> i, rho, alpha, beta, phase of every step'''
    i, arrived, out = 0, 0, []
    for x, y, c in zip(d.x.values, d.y.values, d.course.values):
        if i >= len(goals): out.append((i - 1, np.nan, np.nan, np.nan, 2)); continue
        gx, gy, a, b = goals[i]; rho = np.hypot(gx - x, gy - y); los = np.arctan2(gy - y, gx - x)
        turn = wrap(b - c); drive = rho > thr and not arrived
        out.append((i, rho, wrap(los - c), wrap(a - los), 0 if drive else 1))
        arrived = arrived or not drive
        if arrived and abs(turn) <= eps: i, arrived = i + 1, 0
    return d.assign(**dict(zip(['i', 'rho', 'al', 'be', 'phase'], np.array(out).T)))

OPT = {'turn on the spot': 'turn', 'bisector': 'bisector', 'outgoing heading': 'out'}
IN, OUTH = np.radians(WP['θ_in (deg)']), np.radians(WP['θ_out (deg)'])
GOALS = np.c_[XP[1:], YP[1:], IN, OUTH]
fig, axs = plt.subplots(1, 3, figsize=(13, 5)); rows = []; D91 = {}
for a, c, (n, f) in zip(axs, C, OPT.items()):
    d = load(f'sim_logs/mtp_91_{f}.txt', SIM, KF); tr = truth(f'sim_logs/mtp_91_{f}_truth.csv'); D91[n] = d
    a.plot(*page(XP, YP), '--', color=INK, lw=1, label='reference'); a.plot(*page(tr.x, tr.y), color=c, label='robot (2D model)')
    a.set_aspect('equal'); a.set_title(n); a.set_xlabel('−y (m)')
    e = np.hypot(d.x.iloc[-1] - tr.x.iloc[-1], d.y.iloc[-1] - tr.y.iloc[-1])
    rows.append({'corners': n, **metrics(tr.x, tr.y, d.t_s), 'EKF − true at the end (cm)': 100 * e})
axs[0].set_ylabel('x (m)'); axs[0].legend(loc='lower right'); plt.tight_layout(); plt.show()
CORN = pd.DataFrame(rows); print(CORN.round(1).to_string(index=False))
""")
    code(r"""
d = follow(D91['turn on the spot'], GOALS, 0.01, 0.02)
fig, axs = plt.subplots(3, 1, figsize=(12, 6.5), sharex=True)
for a, col, k, lab, c in zip(axs, ['rho', 'al', 'be'], [1, 57.3, 57.3], ['ρ (m)', 'α (deg)', 'β (deg)'], C):
    a.plot(d.t_s, k * d[col].where((d.phase == 0) & ((col == 'rho') | (d.rho > 0.03))), color=c); a.set_ylabel(lab)
    for s in d.t_s[(d.phase == 1) & (d.phase.shift() == 0)]: a.axvline(s, color=MUTED, lw=.6, ls=':')
axs[0].set_title('digits, turn on the spot: ρ, α, β while driving (dotted: a point is reached; α, β shown for ρ > 3 cm)'); axs[2].set_xlabel('t (s)')
plt.tight_layout(); plt.show()

def speed_fit(d, w):
    # rho-dot over w samples against rho, driving phase only
    q = d[(d.phase == 0)]; v = -(q.rho.shift(-w) - q.rho.shift(w)) / (q.t_s.shift(-w) - q.t_s.shift(w)) / np.cos(q.al)
    s = (q.i.shift(-w) == q.i.shift(w)) & (q.rho > 0.08) & (np.abs(q.al) < 0.35) & np.isfinite(v)
    s &= q.rho < q.groupby('i').rho.transform('max') - 0.10                # skip the acceleration
    k, v0 = np.polyfit(q.rho[s], v[s], 1); return k, v0

k, v0 = speed_fit(d, 10); kr, ka, kb, vv = units(FINAL, SIM)
print(f'digits, 2D model: k_ρ measured {k:.3f} 1/s (expected {kr:.3f}), v₀ measured {100*v0:.1f} cm/s (expected {100*vv:.1f})')
""")
    md(r"""
## 8. The Kalman filter inside the loop

State `[x, y, course]`; prediction from the encoders, measurement = gyro course, `H = [0 0 1]`. One step of the *Kalman filter* block:

```
P02 −= ds·sin(course)·P22     P12 += ds·cos(course)·P22     P22 += Q          (P⁻ = F P Fᵀ + Q)
S = P22 + R     K02 = P02/S     K12 = P12/S     K22 = P22/S     ν = wrap(course_gyro − course)
x += K02·ν      y += K12·ν      course += K22·ν      P·2 −= K·2·P22
```
""")
    code(r"""
kalman_plots(D91['turn on the spot'], 'digits, 2D model'); innovation_plot(D91['turn on the spot'], 'digits, 2D model')
d = D91['turn on the spot']; q, r = KF['Q'], KF['R']
Pm = (q + np.sqrt(q * q + 4 * q * r)) / 2                               # steady state: P⁻ = P + Q, P = P⁻ R / (P⁻ + R)
print(f'steady state from Q and R: K22 = {Pm/(Pm+r):.4f}, S = {Pm+r:.2e}, 2√S = {np.degrees(2*np.sqrt(Pm+r)):.2f} deg;  last step of the log: K22 = {d.K22.iloc[-1]:.4f}')
""")
    md(r"""
* `P22` and `K22` settle after two or three steps: they depend only on `Q` and `R`, not on the data. `K22 ≈ 0.94`: the course is taken almost
  completely from the gyro, the encoders fill in between two gyro readings.
* `P02`, `P12` = how much an error of the course has already moved x and y. They follow the direction of travel (`−ds·sin`, `+ds·cos`), stay at zero
  in a turn on the spot (`ds = 0`) and are pulled back to zero by every update.
* In the 2D model there is no slip, bias or noise; the innovation comes only from the integer encoder degrees and the 20 ms sensor refresh. The loop
  takes 10 ms, so every second step sees `ds = 0`: that is why the `P02`, `P12` curves jump between a value and zero and look like filled areas.

**What if?** The same log with other settings, and with a gyro offset that was not removed:
""")
    code(r"""
tr = truth('sim_logs/mtp_91_turn_truth.csv'); th = np.interp(d.t_s + tr.t.iloc[-1] - d.t_s.iloc[-1], tr.t, tr.theta)
CASE = {"professor's Q, R": {}, 'R = 1e8: encoders only': dict(R=1e8), 'R = 1e-9: gyro only': dict(R=1e-9), 'gyro offset 0.5 °/s': dict(bias=0.5),
        'gyro offset, R = 1': dict(bias=0.5, R=1.0), 'gyro offset, R = 1e8': dict(bias=0.5, R=1e8)}
fig, axs = plt.subplots(1, 2, figsize=(13, 3.8)); rows = []
for c, (n, kw) in zip(C, CASE.items()):
    q = replay(d, SIM, KF, **kw); e = np.degrees(wrap(q.course - th))
    axs[0].plot(d.t_s, e, color=c, label=n); axs[1].plot(d.t_s, q.K22, color=c)
    rows.append([n, q.K22.iloc[-1], np.asarray(e)[-1], 100 * np.mean(np.abs(q.nu) <= 2 * np.sqrt(q.S))])
axs[0].set_ylabel('course error (deg)'); axs[1].set_ylabel('K22'); axs[0].legend(fontsize=8)
for a in axs: a.set_xlabel('t (s)')
plt.tight_layout(); plt.show()
print(pd.DataFrame(rows, columns=['case', 'K22', 'course error at the end (deg)', '% inside ±2√S']).round(2).to_string(index=False))
""")
    md(r"""
* A gyro offset goes straight into the course (0.5 °/s · 43 s ≈ 21°) and the innovation does not show it: the filter has no bias state. That is why
  the program measures the offset for about a second before the start (the professor's calibration blocks from week 10).
* Even `R = 1` (`K22 = 0.02`) does not protect from the offset: with 100 updates per second 2 % per step still pulls the course to the gyro within half
  a second. `Q` and `R` are values *per step*, so the same numbers mean something else at another loop time.
""")
    md(r"""
**The same filter on real sensor data.** My Lab 12 drives on the robot logged the same encoders and gyro (`kf_base1.txt`, `kf_base2.txt`, another route).
Below, the filter of this lab with the Lab 13 values runs on these two real logs (gyro offset removed, as the program does it).
""")
    code(r"""
def lab12_log(name):
    txt = fetch(name, '12_Kalman_filtering/Lab12/')
    b0 = float(txt.split('b0=')[1].split()[0]) * 1000                     # gyro offset measured on the robot before the drive, mdeg/s
    d = pd.read_csv(io.StringIO(txt.split('\n', 1)[1])); d['gyro'] -= b0; d['t_s'] = (d.t - d.t.iloc[0]) / 1000
    return d[['theta_l', 'theta_r', 'gyro', 't', 't_s']].join(replay(d, REAL, KF)), d

rows = []
for n in ('kf_base1.txt', 'kf_base2.txt'):
    q, d = lab12_log(n)
    rows.append([n, len(q), 1000 * q.t_s.diff().median(), q.K22.iloc[-1], np.degrees(2 * np.sqrt(q.S.iloc[-1])), 100 * np.mean(np.abs(q.nu) <= 2 * np.sqrt(q.S)),
                 np.degrees(np.abs(q.course - q.course_gyro).max()), np.degrees(np.abs(q.course_odom - q.course_gyro).max()),
                 100 * np.hypot(q.x.iloc[-1] - d.x.iloc[-1], q.y.iloc[-1] - d.y.iloc[-1])])
    if n == 'kf_base1.txt': kalman_plots(q, 'REAL robot data (Lab 12 drive), Lab 13 filter'); innovation_plot(q, 'REAL robot data (Lab 12 drive), Lab 13 filter')
RL = pd.DataFrame(rows, columns=['real log', 'steps', 'loop (ms)', 'K22', '2√S (deg)', '% inside ±2√S', 'max |filter − gyro| (deg)', 'max |encoders − gyro| (deg)', 'end: distance to the Lab 12 filter (cm)'])
print(RL.round(2).to_string(index=False))
""")
    md(r"""
On the real robot the wheels slip in turns, so encoders and gyro disagree by several degrees at the end, yet the filter stays on the gyro because
`K22 ≈ 0.94`. The gain and the bound reach the same constant values as in the 2D model: they depend only on `P0`, `Q` and `R`, not on the data.
""")
    md(r"""
## 9. Real robot

Put the log of `Moving_to_pose_91.qrs` next to this notebook as `mtp_91_real.txt` and fill in the end point measured with a tape.

Until then the cell shows what to expect: `sim_logs/model_mtp_91_real.txt` comes from running the blocks of the real program on a **computer model** of the
robot (about 75 ms per loop, 0.25 s motor lag, wheel slip, gyro noise and offset; `Defense/scripts/robot_twin.py`). It is not a measurement.
""")
    code(r"""
END_MEAS = None                          # (x_cm, y_cm) measured from the start point, x forward, y to the left

def robot_report(name, title):
    d = load(name, REAL, KF)
    if d is None:
        print(f'{name} is not here yet: run the real program, pull trajectory_data.txt from the robot and rename it'); return
    d = follow(d, GOALS, 0.03, 0.07)
    print(f'{title}: {len(d)} steps, {d.t_s.iloc[-1]:.1f} s, one step = {1000 * d.t_s.diff().median():.0f} ms, points reached: {int(d.i.max()) + 1} of 6')
    fig, ax = plt.subplots(figsize=(4.6, 4.6)); ax.plot(*page(XP, YP), '--', color=INK, lw=1, label='reference')
    ax.plot(*page(d.x, d.y), color=C[0], label='Kalman filter'); ax.set_aspect('equal'); ax.set_title(title)
    ds = np.diff((d.theta_r + d.theta_l) * REAL['r'] / 2 * np.pi / 180, prepend=0)
    ax.plot(*page(np.cumsum(ds * np.cos(d.course_odom)), np.cumsum(ds * np.sin(d.course_odom))), color=C[1], lw=1, label='encoders only'); ax.legend(fontsize=8); plt.show()
    print(pd.DataFrame([metrics(d.x, d.y, d.t_s)]).round(1).to_string(index=False))
    k, v0 = speed_fit(d, 1); kr, ka, kb, vv = units(FINAL, REAL)
    print(f'k_ρ measured {k:.3f} 1/s (expected {kr:.3f}), v₀ measured {100*v0:.1f} cm/s (expected {100*vv:.1f})')
    if END_MEAS: print(f'end point: filter ({100*d.x.iloc[-1]:.1f}, {100*d.y.iloc[-1]:.1f}) cm, tape {END_MEAS} cm')
    kalman_plots(d, title); innovation_plot(d, title)

robot_report('sim_logs/model_mtp_91_real.txt', 'COMPUTER MODEL of the course robot (not a real run)')
robot_report('mtp_91_real.txt', 'digits, REAL robot')
""")
    md(r"""
## 10. Which assumptions hold on the real robot?
""")
    code(r"""
kr, ka, kb, v0 = units(FINAL, REAL); fast = -min(np.roots([1, ka - kr, -kr * kb]).real)
rows = [['motor much faster than the loop', f'motor 1/T_m = 1/0.25 s = 4 1/s, fastest eigenvalue {fast:.1f} 1/s', 'no: about the same speed, the robot overshoots a little in a turn'],
        ['linearised at the goal', f'speed 40ρ + 20 %, steering limited to 50 %', 'only near the goal; the strong-stability margin covers large α'],
        ['continuous time', f'|λ|·dt = {fast:.1f} · 0.08 = {fast * 0.08:.2f} (2D model {fast * 0.5 * 0.01:.2f})', 'acceptable, not negligible'],
        ['perfect pose', 'wheel slip, gyro offset, 60–80 ms loop', 'no: the controller drives the estimate to the goal, not the robot'],
        ['v = k_ρ ρ', f'v = k_ρ ρ + v₀, stable for ρ > {100 * v0 / (ka - kr):.1f} cm', 'holds until the last centimetres']]
print(pd.DataFrame(rows, columns=['assumption', 'numbers', 'holds?']).to_string(index=False))
print('(T_m = 0.25 s comes from my Lab 10-12 logs; one loop took 78 ms in Labs 10-11 and 61 ms in Lab 12)')
""")
    md('## 11. Summary')
    code(r"""
print(EIG[['set', 'λ₁', 'λ₂, λ₃', 'strong margin', 'prediction']].to_string(index=False)); print()
print(SUM[['test', 'set', 'time 2D (s)', 'θ error 2D', 'max |α| 2D']].to_string(index=False)); print()
print(TAU.round(1).to_string(index=False)); print()
print(CORN.round(1).to_string(index=False))
""")
    return mp.D13 / 'Lab13' / 'Lab13_move_to_pose.ipynb'


# =============================================================================================== Lab 14
def lab14():
    md(r"""
# Lab 14 — Pure pursuit, digits 9 1

**Programs:** `Square_pure_pursuit_91.qrs` (robot), `Square_pure_pursuit_91_sim.qrs` (2D model) — the professor's `Square_pure_pursuit.qrs` with small changes (listed in
`README.md`). Loop: *Gyro angle → Odometry → Kalman filter → subprogram "Pure pursuit" → Log string → motors → log*.

**Data.** `trajectory_data.txt` with the professor's four columns `theta_l, theta_r, gyro, t`; the pose, `P`, `K` and the innovation are computed again
from it (`replay`). `sim_logs/*.txt`: TRIK 2D model, `*_truth.csv`: true pose. A real log goes next to the notebook as `pp_91_real.txt`.

1 the arc · 2 eigenvalues · 3 path and lookahead search · 4 `L_d` sweep · 5 comparison with go-to-goal and move to pose · 6 Kalman filter plots ·
7 real robot · 8 the four questions
""")
    code("HERE = '14_Pure_pursuit_control/Lab14/'\n" + COMMON.strip('\n') + '\n\n' + KF14)
    md(r"""
## 1. The arc through the lookahead point

Robot frame: robot at the origin, heading along +x. The lookahead point is `P = (L_d cos α, L_d sin α)`. The circle that touches the heading line at the
robot has its centre at `(0, R)`. `P` lies on it:

```
(L_d cos α)² + (L_d sin α − R)² = R²   →   L_d² − 2 R L_d sin α = 0   →   R = L_d / (2 sin α)   →   κ = 1/R = 2 sin α / L_d
```

Differential drive: `ω = v κ`, wheel speeds `v_R = v + ω B/2`, `v_L = v − ω B/2`, power = `K_pow` · wheel speed with `K_pow = 1/(r G)`:
372 %/(m/s) in the 2D model, 150 on the course robot.
""")
    code(r"""
for n, rob in (('2D model', SIM), ('real robot', REAL)):
    print(f"{n}: K_pow = 1/(r·G) = {1 / (rob['r'] * rob['G']):.0f} % per m/s")
rows = [[B, L, 2 / L, 2 / L * B / 2, f'{1 - 2 / L * B / 2:+.2f} v', '|α| > %.0f°' % np.degrees(np.arcsin(L / B)) if L < B else 'never'] for B in (0.154, 0.194) for L in (0.05, 0.10, 0.15, 0.25)]
print(pd.DataFrame(rows, columns=['B (m)', 'L_d (m)', 'κ_max = 2/L_d (1/m)', 'κ_max·B/2', 'inner wheel at κ_max', 'inner wheel reverses for']).round(2).to_string(index=False))
""")
    md(r"""
## 2. Eigenvalues for `v` and `L_d`

Straight path, lateral error `e`, heading error `ψ`, both small: `ė = v ψ`. The lookahead point lies on the path, `L_d` ahead, so in the robot frame its
sideways offset is `y_l = −(e + L_d ψ)`, and `ψ̇ = v κ = v · 2 y_l / L_d²`:

```
ë + (2v/L_d) ė + (2v²/L_d²) e = 0        λ = (v/L_d)(−1 ± j)        ω_n = √2 v/L_d ,  ζ = (2v/L_d)/(2 ω_n) = 1/√2
```

The damping does not depend on `v` or `L_d`. `|e| ~ exp(−v t/L_d) = exp(−s/L_d)`: `L_d` is the distance over which the robot returns to the path.
""")
    code(r"""
V = 0.12; T_m, dt = 0.25, 0.078
rows = [[L, f'{-V/L:.2f} ± {V/L:.2f}j', 0.71, L / V, V / L * T_m, 'weaves strongly' if V / L * T_m > .8 else 'starts to weave' if V / L * T_m > .45 else 'ok'] for L in (0.03, 0.05, 0.10, 0.15, 0.25)]
print(f'v = {V} m/s, motor lag T_m = {T_m} s')
print(pd.DataFrame(rows, columns=['L_d (m)', 'λ (1/s)', 'ζ', 'L_d/v (s)', '|Re λ|·T_m', 'expected']).round(2).to_string(index=False))
""")
    md(r"""
## 3. The path and the lookahead search

**Path:** the corner points of "91" (6 strokes, 2.52 m). **No resampling:** the lookahead point is computed exactly as the crossing of the circle
`(robot, L_d)` with the line of the current stroke, as in the professor's subprogram:

```
P(t) = P1 + t (P2 − P1),  |P(t) − robot| = L_d   →   qa t² + qb t + qc = 0,   t2 = (√(qb² − 4 qa qc) − qb) / (2 qa)
```

* `t2 ≤ 1`: the point is on the stroke. `t2 > 1`: the circle reaches past its end → `seg = seg + 1` (the *If* block). The index only grows, so the search
  cannot jump back or stall at a sharp corner.
* No crossing (robot farther than `L_d` from the line): the discriminant is set to 0, `t2` is the foot of the perpendicular → the robot drives back to
  the line.
* **End of the path.** On the last stroke `t2` may pass 1, the line is simply longer. `dist_goal = L_d − (t2 − 1)·|P2 − P1|` is the piece of the stroke
  that is still left; the program stops when it is used up. The professor's distance to the last point also works on the square, but if the robot passes
  the point sideways by more than the threshold it never stops.
""")
    code(r"""
def lookahead(x, y, seg, Ld, X=XP, Y=YP):
    x1, y1, dx, dy = X[seg], Y[seg], X[seg + 1] - X[seg], Y[seg + 1] - Y[seg]; fx, fy = x1 - x, y1 - y
    qa, qb, qc = dx * dx + dy * dy, 2 * (fx * dx + fy * dy), fx * fx + fy * fy - Ld * Ld
    t2 = (np.sqrt(max(qb * qb - 4 * qa * qc, 0)) - qb) / (2 * qa)
    return t2, x1 + t2 * dx, y1 + t2 * dy, Ld - (t2 - 1) * np.sqrt(qa)

def follow(d, Ld):
    '''seg, t2 and the lookahead point of every step, from the replayed pose'''
    seg, out = 0, []
    for x, y in zip(d.x.values, d.y.values):
        t2, xl, yl, left = lookahead(x, y, seg, Ld); out.append((seg, t2, xl, yl, left))
        if t2 > 1 and seg < len(XP) - 2: seg += 1
    return d.assign(**dict(zip(['seg', 't2', 'xl', 'yl', 'left'], np.array(out).T)))

d = follow(load('sim_logs/pp_Ld10.txt', SIM, KF), 0.10); tr = truth('sim_logs/pp_Ld10_truth.csv')
fig, axs = plt.subplots(1, 2, figsize=(12.5, 5), gridspec_kw=dict(width_ratios=[1, 1.5]))
axs[0].plot(*page(XP, YP), '--', color=INK, lw=1, label='path'); axs[0].plot(*page(d.x, d.y), color=C[0], label='robot')
q = d[::70]; axs[0].plot(*page(q.xl, q.yl), '.', color=C[1], label='lookahead point')
for _, r in q.iterrows(): axs[0].plot(*page([r.x, r.xl], [r.y, r.yl]), color=C[1], lw=.6)
axs[0].set_aspect('equal'); axs[0].legend(loc='lower right', fontsize=8); axs[0].set_title('L_d = 10 cm, 2D model')
axs[1].plot(d.t_s, d.t2.clip(0, 1.4), color=C[1], label='t2'); axs[1].plot(d.t_s, d.seg, color=C[0], label='seg'); axs[1].axhline(1, color=MUTED, lw=.8, ls='--')
axs[1].set_xlabel('t (s)'); axs[1].legend(); axs[1].set_title('t2 reaches 1 → next stroke'); plt.tight_layout(); plt.show()
""")
    md(r"""
## 4. `L_d` sweep

**4.1 TRIK 2D model** (block program, only `Ld` changed), `v = 0.12 m/s`. *Corner* = smallest distance between the robot and the corner point (how much is
cut); *cross-track* = distance to the nearest stroke.
""")
    code(r"""
LDS = (5, 10, 15, 25); rows = []
fig, axs = plt.subplots(1, 4, figsize=(15, 4.8), sharey=True)
for a, c, L in zip(axs, C, LDS):
    tr = truth(f'sim_logs/pp_Ld{L:02d}_truth.csv'); d = load(f'sim_logs/pp_Ld{L:02d}.txt', SIM, KF); m = metrics(tr.x, tr.y, d.t_s)
    a.plot(*page(XP, YP), '--', color=INK, lw=1); a.plot(*page(tr.x, tr.y), color=c); a.set_aspect('equal'); a.set_title(f'L_d = {L} cm: RMS {m["RMS cross-track (cm)"]:.1f} cm')
    rows.append({'L_d (cm)': L, **m})
plt.tight_layout(); plt.show()
SW = pd.DataFrame(rows); print(SW.round(1).to_string(index=False))
""")
    md(r"""
**4.2 With the loop and the motors of the real robot.** The 2D model has ideal motors and a 10 ms loop, so a short `L_d` looks perfect there. The same
equations with a 78 ms loop (my Labs 10–11; Lab 12 had 61 ms), a 0.25 s motor lag and `B = 0.194 m` show the weaving. (Checked first without lag against the 2D model.)
""")
    code(r"""
def simulate(Ld, v=0.12, B=0.194, dt=0.078, Tm=0.25, h=0.002, tmax=90):
    x = y = th = t = 0.0; w = np.zeros(2); cmd = np.zeros(2); seg = 0; out = [(0, 0, 0, 0)]
    while t < tmax:
        t2, xl, yl, left = lookahead(x, y, seg, Ld)
        if t2 > 1 and seg < len(XP) - 2: seg += 1; left = 9
        if seg == len(XP) - 2 and left <= 0: break
        k = 2 * np.sin(wrap(np.arctan2(yl - y, xl - x) - th)) / Ld
        cmd = v * np.array([1 + k * B / 2, 1 - k * B / 2])
        for _ in range(int(round(dt / h))):
            w = w + (cmd - w) * h / Tm if Tm else cmd
            s, om = w.mean(), (w[0] - w[1]) / B; x += s * np.cos(th) * h; y += s * np.sin(th) * h; th += om * h; t += h
        out.append((t, x, y, th))
    return pd.DataFrame(out, columns=['t', 'x', 'y', 'theta'])

chk = [[L, metrics(*simulate(L / 100, B=.154, dt=.01, Tm=0)[['x', 'y', 't']].values.T)['RMS cross-track (cm)'], SW['RMS cross-track (cm)'][i]] for i, L in enumerate(LDS)]
print(pd.DataFrame(chk, columns=['L_d (cm)', 'RMS, these equations', 'RMS, 2D model']).round(2).to_string(index=False), '\n')
fig, axs = plt.subplots(1, 5, figsize=(16, 4.4), sharey=True); rows = []
for a, c, L in zip(axs, C, (3, 5, 10, 15, 25)):
    q = simulate(L / 100); m = metrics(q.x, q.y, q.t); rows.append({'L_d (cm)': L, **m})
    a.plot(*page(XP, YP), '--', color=INK, lw=1); a.plot(*page(q.x, q.y), color=c); a.set_aspect('equal'); a.set_title(f'L_d = {L} cm: RMS {m["RMS cross-track (cm)"]:.1f} cm')
fig.suptitle('78 ms loop and 0.25 s motor lag (computed, not a real run)', y=1.02); plt.tight_layout(); plt.show()
RSW = pd.DataFrame(rows); print(RSW.round(1).to_string(index=False))
""")
    md(r"""
* Longer `L_d` → the robot starts to turn earlier and cuts more of the corner; at 25 cm the digit is no longer readable.
* Shorter `L_d` → closer to the path in the ideal model, but with the motor lag the robot reacts too late and weaves (`L_d` near `v·T_m = 3 cm`).
* **Final choice `L_d = 10 cm`** at 0.12 m/s: about 1 s of travel, no weaving, corners cut by a few cm.

## 5. Pure pursuit, go-to-goal, move to pose

All in the 2D model on the same points. Go-to-goal = the Lab 13 program with `k_β = 0` and no turn on the spot; move to pose = Lab 13 as submitted.
""")
    code(r"""
RUNS = [('pure pursuit, L_d = 10 cm', 'pp_Ld10', HERE), ('go-to-goal', 'gtg_91', HERE), ('move to pose + turn on the spot', 'mtp_91_turn', L13), ('move to pose, bisector', 'mtp_91_bisector', L13)]
fig, axs = plt.subplots(1, 4, figsize=(15, 4.8), sharey=True); rows = []
for a, c, (n, f, lab) in zip(axs, C, RUNS):
    tr = truth(f'sim_logs/{f}_truth.csv', lab); d = load(f'sim_logs/{f}.txt', SIM, KF, lab)
    a.plot(*page(XP, YP), '--', color=INK, lw=1); a.plot(*page(tr.x, tr.y), color=c); a.set_aspect('equal'); a.set_title(n)
    m = metrics(tr.x, tr.y, d.t_s); rows.append({'method': n, **{k: m[k] for k in ('corner max (cm)', 'corner mean (cm)', 'RMS cross-track (cm)', 'max cross-track (cm)', 'time (s)')}})
plt.tight_layout(); plt.show()
CMP = pd.DataFrame(rows); print(CMP.round(1).to_string(index=False))
""")
    md(r"""
Pure pursuit is the fastest (constant speed, no stops) and rounds the corners. Go-to-goal reaches every point but leaves it with the old heading, so the
next stroke starts with a curve. Move to pose with a turn on the spot gives the sharpest digits and takes about twice as long.

## 6. The Kalman filter in this run
""")
    code(r"""
d = load('sim_logs/pp_Ld10.txt', SIM, KF); kalman_plots(d, 'L_d = 10 cm, 2D model'); innovation_plot(d, 'L_d = 10 cm, 2D model')
q, r = KF['Q'], KF['R']; Pm = (q + np.sqrt(q * q + 4 * q * r)) / 2
print(f'steady state from Q and R: K22 = {Pm/(Pm+r):.3f}, 2√S = {np.degrees(2*np.sqrt(Pm+r)):.0f} deg; last step of the log: K22 = {d.K22.iloc[-1]:.3f}')
""")
    md(r"""
The professor's Lab 14 numbers (`Q = 0.02`, `R = 0.073`) are much larger than in Lab 13 (`4e-4`, `2.5e-5`). Only the ratio `Q/R` decides `K`: here
`K22 = 0.40`, the gyro counts 40 % per step instead of 94 %. The size of `Q` and `R` decides `S`, so the band `±2√S` is about ±40° — far wider than the
innovations: these values are not real sensor variances but a tuned ratio.

## 7. Real robot
""")
    code(r"""
END_MEAS = None                          # (x_cm, y_cm) measured with a tape from the start point

def robot_report(name, title, Ld=0.10):
    d = load(name, REAL, KF)
    if d is None:
        print(f'{name} is not here yet: run the real program, pull trajectory_data.txt from the robot and rename it'); return
    print(f'{title}: {len(d)} steps, {d.t_s.iloc[-1]:.1f} s, one step = {1000 * d.t_s.diff().median():.0f} ms')
    fig, axs = plt.subplots(1, 2, figsize=(12, 4.4), gridspec_kw=dict(width_ratios=[1, 1.7]))
    axs[0].plot(*page(XP, YP), '--', color=INK, lw=1, label='path'); axs[0].plot(*page(d.x, d.y), color=C[0], label='Kalman filter'); axs[0].set_aspect('equal')
    axs[0].legend(fontsize=8); axs[0].set_title(title); axs[1].plot(d.t_s, 100 * cross_track(d.x, d.y), color=C[0]); axs[1].set_ylabel('cross-track error (cm)'); axs[1].set_xlabel('t (s)')
    plt.tight_layout(); plt.show(); print(pd.DataFrame([metrics(d.x, d.y, d.t_s)]).round(1).to_string(index=False))
    w = np.radians((d.theta_l + d.theta_r).diff(6) / 2) / d.t_s.diff(6) * REAL['r']
    print(f'driving speed: median {w.median():.3f} m/s (wanted {0.12}); if it differs, new K_pow = {150 * 0.12 / w.median():.0f}')
    if END_MEAS: print(f'end point: filter ({100*d.x.iloc[-1]:.1f}, {100*d.y.iloc[-1]:.1f}) cm, tape {END_MEAS} cm')
    kalman_plots(d, title); innovation_plot(d, title)

robot_report('sim_logs/model_pp_91_real.txt', 'COMPUTER MODEL of the course robot (not a real run)')
robot_report('pp_91_real.txt', 'digits, REAL robot')
""")
    md(r"""
The first block above uses `sim_logs/model_pp_91_real.txt`: the blocks of the real program on a computer model of the robot, only to show what to expect.

## 8. The four questions of the lab

1. **Derive `κ = 2 sin α / L_d`.** Section 1: the point `(L_d cos α, L_d sin α)` lies on the circle with centre `(0, R)`.
2. **Damping `1/√2`.** Section 2: `ω_n = √2 v/L_d` and `2ζω_n = 2v/L_d`, so `ζ = 1/√2` for any `v`, `L_d`.
3. **`B = 0.154 m`, `L_d = 0.05 m`.** `κ_max = 2/0.05 = 40 1/m` (α = 90°). `κB/2 = 3.08 > 1`, so the inner wheel turns backwards (−2.08 v). It
   reverses as soon as `sin α > L_d/B`, `α > 19°`.
4. **Corners and strokes.** Corners: move to pose with a turn on the spot, because the point *and* the heading matter there. Strokes: pure pursuit, because
   the path between the points matters and the speed stays constant.
""")
    return mp.D14 / 'Lab14' / 'Lab14_pure_pursuit.ipynb'


# =============================================================================================== Lab 15
def lab15():
    md(r"""
# Lab 15 — Mapping with the lidar

The course page of week 15 has only the example `lidar.qrs` (no task text yet), so this lab does the natural next step: **drive with the known pose
(Labs 12–13), scan with the lidar (`lidar.qrs`), put all scans into one map.**

**Programs** (blocks):

* `lidar_91.qrs`, `lidar_91_sim.qrs` — the professor's Python program from `lidar.qrs`, line by line in blocks: the scan on the robot screen;
* `lidar_mapping_91.qrs`, `lidar_mapping_91_sim.qrs` — the Lab 13 program; at every pose the robot stands still and the subprogram *Scan and map* reads the lidar, draws the points
  on the screen and writes `map_data.txt`: one line per scan, `i, x, y, course, d0 … d359` (d in cm, 0 = nothing seen).

1 one scan · 2 from beam to point · 3 all scans together · 4 occupancy grid · 5 what a pose error does · 6 real robot
""")
    walls = [tuple(round(v, 4) for v in ((x1 - .035), -(y1 - .0875), (x2 - .035), -(y2 - .0875))) for x1, y1, x2, y2 in mp.lab15_walls()]
    code("HERE = '15_Mapping/Lab15/'\n" + COMMON.strip('\n') + '\n\n' + KF13 + '\n\n# walls of the professor\'s room (lidar.qrs) in the start frame of the robot: x1, y1, x2, y2, m\nWALLS = np.array(%s)'
         % repr([list(w) for w in walls]).replace('], [', '],\n                  ['))
    md(r"""
## 1. One scan

The lidar turns and measures 360 distances, one per degree. In the 2D model the numbers grow **clockwise** (the professor's program draws them on a screen
whose y axis points down, which is the same thing). `0` means nothing in range.
""")
    code(r"""
LIDAR = dict(sign=-1, zero=0.0, lx=0.135, per_m=100)   # direction of the numbers, angle of number 0 (rad), lidar in front of the axle (m), numbers per metre

def scans(name):
    txt = fetch(name)
    return None if txt is None else np.array([[float(v) for v in l.split(',')] for l in txt.split('\n') if l.strip()])

M = scans('sim_logs/mapping_map.txt'); print(f'{len(M)} scans; beams that saw something: {(M[:, 4:] > 0).sum(1)} of 360')
d0 = M[0, 4:]
fig = plt.figure(figsize=(12, 4)); a = fig.add_subplot(1, 2, 1); a.plot(d0, '.', ms=3); a.set_xlabel('number in the list = angle (deg)'); a.set_ylabel('distance (cm)'); a.set_title('scan 0 as numbers')
b = fig.add_subplot(1, 2, 2, projection='polar'); ok = d0 > 0; b.plot(-np.radians(np.arange(360))[ok], d0[ok], '.', ms=3); b.set_title('the same scan around the robot (0° = forward)'); plt.tight_layout(); plt.show()
""")
    md(r"""
## 2. From a beam to a point of the room

```
beam = course + l_zero + l_sign · j · π/180
x_m  = x + l_x cos(course) + d cos(beam)
y_m  = y + l_x sin(course) + d sin(beam)
```

`x, y, course` = Kalman filter pose of the robot at the scan; `l_x` = distance of the lidar in front of the wheel axle.

## 3. All scans in one frame
""")
    code(r"""
def points(M, L=LIDAR, pose=None):
    P = M[:, 1:4] if pose is None else pose; out = []
    for (x, y, th), d in zip(P, M[:, 4:]):
        b = th + L['zero'] + L['sign'] * np.radians(np.arange(360)); ok = d > 0
        out.append(np.c_[x + L['lx'] * np.cos(th) + d / L['per_m'] * np.cos(b), y + L['lx'] * np.sin(th) + d / L['per_m'] * np.sin(b)][ok])
    return out

def wall_error(P):
    best = np.full(len(P), np.inf)
    for x1, y1, x2, y2 in WALLS:
        a, ab = np.array([x1, y1]), np.array([x2 - x1, y2 - y1]); u = np.clip((P - a) @ ab / (ab @ ab), 0, 1)
        best = np.minimum(best, np.hypot(*(P - a - u[:, None] * ab).T))
    return np.abs(best - 0.0175)                                      # the walls are 3.5 cm thick, the lidar sees their surface

def draw_walls(a):
    for x1, y1, x2, y2 in WALLS: a.plot([x1, x2], [y1, y2], color='#c9c9c9', lw=5, solid_capstyle='round', zorder=0)

PT = points(M); d = load('sim_logs/mapping.txt', SIM, KF)
fig, ax = plt.subplots(figsize=(11, 5.6)); draw_walls(ax); ax.plot(d.x, d.y, color=MUTED, lw=1, label='path of the robot')
for k, q in enumerate(PT): ax.plot(*q.T, '.', ms=3, color=C[k % 6], alpha=.8); ax.plot(*M[k, 1:3], '^', color=INK); ax.annotate(f' {k}', M[k, 1:3])
ax.set_aspect('equal'); ax.set_xlabel('x (m)'); ax.set_ylabel('y (m)'); ax.legend(loc='upper left', bbox_to_anchor=(0, -.08)); ax.set_title('scan points of all poses (grey: the real walls)'); plt.show()
E = [100 * wall_error(q) for q in PT]
print(pd.DataFrame({'scan': range(len(M)), 'x (m)': M[:, 1], 'y (m)': M[:, 2], 'course (deg)': np.degrees(M[:, 3]), 'points': [len(q) for q in PT],
                    'median distance to the wall (cm)': [np.median(e) for e in E], '95 % (cm)': [np.percentile(e, 95) for e in E]}).round(1).to_string(index=False))
""")
    md(r"""
## 4. Occupancy grid

The room is cut into 5 cm cells. Every beam says: the cells it flew through are free, the cell where it ended is occupied. Each cell keeps the log-odds
`l = ln(p / (1 − p))`; independent observations add up:

```
l ← l + l_occ   (cell where the beam ended,  l_occ = ln(0.7/0.3) = +0.85)
l ← l + l_free  (cells the beam crossed,     l_free = ln(0.4/0.6) = −0.41)          p = 1 − 1/(1 + e^l)
```

`l = 0` means p = 0.5, unknown. This is *mapping with known poses*: the pose comes from the Kalman filter and is not corrected by the map (that would be SLAM).
""")
    code(r"""
CELL = 0.05; L_OCC, L_FREE = np.log(.7 / .3), np.log(.4 / .6)

def grid(M, L=LIDAR, box=None, pose=None, rmax=4.5):
    P = M[:, 1:4] if pose is None else pose; pts = np.vstack(points(M, L, P))
    box = box or (pts[:, 0].min() - .2, pts[:, 0].max() + .2, pts[:, 1].min() - .2, pts[:, 1].max() + .2)
    nx, ny = int(np.ceil((box[1] - box[0]) / CELL)), int(np.ceil((box[3] - box[2]) / CELL)); g = np.zeros((ny, nx))
    for (x, y, th), dist in zip(P, M[:, 4:]):
        x0, y0 = x + L['lx'] * np.cos(th), y + L['lx'] * np.sin(th)
        for j in np.nonzero(dist > 0)[0]:
            b, r = th + L['zero'] + L['sign'] * np.radians(j), dist[j] / L['per_m']
            s = np.arange(0, r, CELL / 2); I = np.c_[(y0 + s * np.sin(b) - box[2]) // CELL, (x0 + s * np.cos(b) - box[0]) // CELL].astype(int)
            hit = (int((y0 + r * np.sin(b) - box[2]) // CELL), int((x0 + r * np.cos(b) - box[0]) // CELL))
            for c in {tuple(q) for q in I} - {hit}:
                if 0 <= c[0] < ny and 0 <= c[1] < nx: g[c] += L_FREE
            if 0 <= hit[0] < ny and 0 <= hit[1] < nx: g[hit] += L_OCC
    return 1 - 1 / (1 + np.exp(np.clip(g, -10, 10))), box

def show(a, p, box, title):
    a.imshow(p, origin='lower', extent=(box[0], box[0] + CELL * p.shape[1], box[2], box[2] + CELL * p.shape[0]), cmap='Greys', vmin=0, vmax=1); a.grid(False); a.set_title(title)

p1, box = grid(M); fig, axs = plt.subplots(1, 3, figsize=(16, 3.6))
for a, n in zip(axs, (1, 3, len(M))):
    p, _ = grid(M[:n], box=box); show(a, p, box, f'after {n} scan' + ('s' if n > 1 else '')); a.plot(M[:n, 1], M[:n, 2], '^', color=C[1], ms=5)
plt.tight_layout(); plt.show()
fig, ax = plt.subplots(figsize=(11, 5.6)); show(ax, p1, box, 'final map: black = occupied, white = free, grey = unknown'); ax.plot(d.x, d.y, color=C[0], lw=1); ax.plot(M[:, 1], M[:, 2], '^', color=C[1]); ax.set_xlabel('x (m)'); ax.set_ylabel('y (m)'); plt.show()
print(f'{p1.shape[1]} × {p1.shape[0]} cells of {100*CELL:.0f} cm: {100*np.mean(p1 > .6):.0f} % occupied, {100*np.mean(p1 < .4):.0f} % free, {100*np.mean(np.abs(p1-.5) <= .1):.0f} % unknown')
""")
    md(r"""
## 5. What a pose error does to the map

The lidar measures from the robot, so an error of the course by δ moves a wall at distance `d` by `d·δ`: 3° at 2 m = 10 cm. The same scans with the pose
from the encoders and a gyro whose offset was not removed (0.5 °/s, about 75 s of driving):
""")
    code(r"""
def pose_at_scans(M, q):
    k = [int(np.argmin(np.hypot(d.x - x, d.y - y) + np.abs(d.course - th))) for x, y, th in M[:, 1:4]]
    return q[['x', 'y', 'course']].values[k]

rows = []; fig, axs = plt.subplots(1, 2, figsize=(14, 4))
for a, (n, kw) in zip(axs, (('gyro offset removed (as in the program)', {}), ('gyro offset 0.5 °/s not removed', dict(bias=0.5)))):
    q = replay(d, SIM, KF, **kw); pose = pose_at_scans(M, q); p, bx = grid(M, pose=pose); show(a, p, bx, n)
    e = 100 * wall_error(np.vstack(points(M, pose=pose))); rows.append([n, np.median(e), np.percentile(e, 95)])
plt.tight_layout(); plt.show()
print(pd.DataFrame(rows, columns=['pose', 'median distance to the wall (cm)', '95 % (cm)']).round(1).to_string(index=False))
""")
    md(r"""
## 6. Real robot

Pull `map_data.txt` and `trajectory_data.txt` from the robot and save them next to the notebook as `map_real.txt` and `mapping_real.txt`. Put the measured
`l_x` (lidar in front of the wheel axle) into `LIDAR_REAL`; `sign`, `zero` and `per_m` come from the check with `lidar_91.qrs` (README).
""")
    code(r"""
LIDAR_REAL = dict(sign=-1, zero=0.0, lx=0.05, per_m=100)     # per_m = 1000 if the lidar counts in mm

def robot_map(fmap, title):
    M = scans(fmap)
    if M is None:
        print(f'{fmap} is not here yet: run lidar_mapping_91.qrs, pull map_data.txt from the robot and rename it'); return
    print(f'{title}: {len(M)} scans, beams that saw something: {(M[:, 4:] > 0).sum(1)}')
    fig, axs = plt.subplots(1, 2, figsize=(12, 5)); p, bx = grid(M, LIDAR_REAL); show(axs[1], p, bx, 'occupancy grid')
    for k, q in enumerate(points(M, LIDAR_REAL)): axs[0].plot(*q.T, '.', ms=3, color=C[k % 6], label=f'scan {k}'); axs[0].plot(*M[k, 1:3], '^', color=INK)
    axs[0].set_aspect('equal'); axs[0].legend(fontsize=7, loc='center left', bbox_to_anchor=(1, .5)); axs[0].set_title(title); plt.tight_layout(); plt.show()

robot_map('sim_logs/model_mapping_real_map.txt', 'COMPUTER MODEL of the robot in a 2.2 × 2 m room (not a real run)')
robot_map('map_real.txt', 'REAL robot')
""")
    md(r"""
## Summary

* The block version of `lidar.qrs` and the mapping program use the same numbers: list index = degree, distance in cm, 0 = nothing.
* With the Kalman pose the scans of all poses fall on the walls of the professor's room (table in section 3).
* The map is only as good as the course: section 5. That is why the robot calibrates the gyro first and stands still while it scans.
* Not done here: correcting the pose with the map (scan matching, SLAM).
""")
    return mp.D15 / 'Lab15' / 'Lab15_mapping.ipynb'


BUILD = {'13': lab13, '14': lab14, '15': lab15}


def make(k):
    from nbclient import NotebookClient
    cells.clear(); path = BUILD[k]()
    nb = nbf.v4.new_notebook(); nb['cells'] = cells
    for i, c in enumerate(cells):
        c['id'] = 'lab%s-%02d' % (k, i)
    nb['metadata'] = {'kernelspec': {'name': 'python3', 'display_name': 'Python 3'}, 'language_info': {'name': 'python'}}
    err = ''
    try:
        NotebookClient(nb, timeout=120, resources={'metadata': {'path': str(path.parent)}}).execute()
    except Exception as e:
        err = '\n' + str(e)[-2500:]
    for c in nb.cells:
        c.metadata.pop('execution', None)
    nbf.write(nb, path)
    return 'wrote %s%s' % (path.name, err)


if __name__ == '__main__':
    with ProcessPoolExecutor(3) as ex:
        for r in ex.map(make, sys.argv[1:] or list(BUILD)):
            print(r)
