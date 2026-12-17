"""Write 12_Kalman_filtering/Lab12/Lab12_kalman_filter.ipynb and run it (--no-run: only write)."""
import subprocess
import sys
from pathlib import Path

import nbformat as nbf

OUT = Path(__file__).resolve().parent.parent / "12_Kalman_filtering" / "Lab12" / "Lab12_kalman_filter.ipynb"
cells = []
md = lambda s: cells.append(nbf.v4.new_markdown_cell(s.strip("\n")))
code = lambda s: cells.append(nbf.v4.new_code_cell(s.strip("\n")))

md(r"""
# Lab 12 — Extended Kalman filter: odometry + gyroscope (digits 9 1)

The robot drives the last two digits of my ID, **9** and **1**, as seven-segment digits on the marker grid
(cells 0.5 × 1.0 m, gap 0.2 m) and estimates its pose with the EKF of the assignment README:

```
predict (encoders):  x += Δs·cos θ,  y += Δs·sin θ,  θ += Δθ          P⁻ = F·P·Fᵀ + G·Σu·Gᵀ
update  (gyro):      z = Σ (ω − b0)·Δt,   ν = wrap(z − θ⁻),   S = P22⁻ + R,   K = [P02, P12, P22]ᵀ / S
baseline:            Q from wheel travel, k² = 5e-5 m;   R(t) = N²·t + σb²·t²;   P22(0) = 3e-4 rad²
```

Route (A = start, facing +x): **9** = A → B → C → F → E → D → C, transit to B of cell 2, **1** = B → C → F.

All robot runs: 2026-12-17, one TRIK robot, one session.

| Run | What changes (only the `init` block) | log |
|---|---|---|
| calibration check | `TEST = 1`: motors off, 60 s | `kf_cal.txt` |
| baseline 1, 2 | README section 3 | `kf_base1.txt`, `kf_base2.txt` |
| T2 / T2b | right wheel radius × 1.05 (`RF`), `k2` = 5e-7, 5e-5, 5e-3 | `kf_t2_k2_*.txt` |
| T4 | 5-s pause at E (`PAUSE = 4`), robot turned by hand; `k2 = 5e-7` vs constant `q = 4e-4` | `kf_t4_*.txt` |
| T1, T3, T5 | replayed on the baseline with `kf_replay.py` | — |

Log columns: `theta_l, theta_r, gyro, t, x, y, course, P22, innov, S, K, k, pL, pR, z` (encoders in degrees, gyro in
mdeg/s, t in ms), header `# ...` with every setting and the calibrated `b0`. `kf_replay.py` recomputes the filter from
the first four columns, so any Q, R, P0, θ0, bias or dropout can be tried on a log offline.
""")

code(r"""
import os, numpy as np, pandas as pd, matplotlib.pyplot as plt
plt.rcParams.update({'figure.dpi': 130, 'axes.grid': True, 'grid.alpha': .25, 'axes.spines.top': False,
                     'axes.spines.right': False, 'axes.titlesize': 11, 'legend.frameon': False})

SIM = False          # True: 2D-model logs in sim_logs/ (ideal gyro, nobody can turn the robot by hand)

def get(fn):
    # a file from here or sim_logs/; in Colab upload it (kf_replay.py and the logs)
    for p in (fn, os.path.join('sim_logs', fn)):
        if os.path.exists(p):
            return p
    try:
        from google.colab import files
        print('upload', fn); files.upload()
        return fn if os.path.exists(fn) else None
    except ImportError:
        return None

get('kf_replay.py')
import kf_replay as KF
from kf_replay import C_ODO, C_GYR, C_EKF, C_REF, C_BAND

PRE = 'kf_sim_' if SIM else 'kf_'
NAMES = ['cal', 'base1', 'base2', 't2_k2_5e-7', 't2_k2_5e-5', 't2_k2_5e-3', 't4_k2_5e-7', 't4_q_4e-4']
if SIM:
    NAMES.remove('base2')                      # the 2D model is deterministic: run 2 = run 1
L = {}
for nm in NAMES:
    p = get(PRE + nm + '.txt')
    if p:
        L[nm] = KF.load(p)
print('loaded:', ', '.join(f'{k} ({len(v[1]["t"])} lines)' for k, v in L.items()))

# tape-measured end point of each robot run (x cm ahead, y cm left of A); the end heading was not measured
END_MEAS = {} if SIM else {
    'base1': (120, 107), 'base2': (116, 106),
    't2_k2_5e-7': (117, 109), 't2_k2_5e-5': (112, 107), 't2_k2_5e-3': (117, 111),
    't4_k2_5e-7': (123, 120), 't4_q_4e-4': (120, 104)}
UNSURE = {'t2_k2_5e-5'}          # x first read as 102, then given as 112: not a confirmed reading
GOAL = KF.route()[-1]

def truth(nm):
    # 2D model only: the simulator's own pose (axle midpoint), turned into the start frame (x ahead, y left), m
    p = get(PRE + nm + '_truth.csv') if SIM else None
    if not p:
        return None
    tr = pd.read_csv(p)
    h0 = np.radians(-tr.heading_deg[0])
    dx, dy = tr.x_cm - tr.x_cm[0], -(tr.y_cm - tr.y_cm[0])
    return ((np.cos(h0) * dx + np.sin(h0) * dy).values / 100, (-np.sin(h0) * dx + np.cos(h0) * dy).values / 100,
            np.radians(-(tr.heading_deg - tr.heading_deg[0])).values)

def real_end(nm):
    # real end point in cm: 2D-model truth, else the tape measurement, else NaN
    tr = truth(nm)
    return (100 * tr[0][-1], 100 * tr[1][-1]) if tr is not None else END_MEAS.get(nm, (np.nan, np.nan))

def dist(a, b): return float(np.hypot(a[0] - b[0], a[1] - b[1]))
def end(o, s=''): return 100 * o['x' + s][-1], 100 * o['y' + s][-1]

R0 = {nm: KF.replay(*L[nm]) for nm in L}        # every log replayed with the settings it was driven with
""")

md(r"""
## Step 1 — Gyro calibration and the R(t) model

The robot stands still for `T_CAL = 2 s` (README) and takes the mean rate as `b0`. Check run (`TEST = 1`): motors off,
60 s, filter running. The gyro heading `z` must stay inside ±2·sqrt(R(t)), with `R(t) = N²·t + σb²·t²`
(σb = 0.05 °/s of bias left after a 2-s average).
""")

code(r"""
if 'cal' in L:
    m, d = L['cal']; o = R0['cal']; t = o['t']
    zdeg = np.degrees(o['z']); env = 2 * np.degrees(np.sqrt(m['N2'] * t + m['SB2'] * t ** 2))
    slope = np.polyfit(t / 60, zdeg, 1)[0]
    fig, axs = plt.subplots(1, 2, figsize=(12, 3.4))
    axs[0].fill_between(t, -env, env, color=C_BAND, label='±2·sqrt(R(t)), README values')
    axs[0].plot(t, zdeg, color=C_GYR, lw=1.6, label='gyro heading z'); axs[0].set_title('Robot still for 60 s: z against the bound')
    axs[1].plot(t, zdeg, color=C_GYR, lw=1.4); axs[1].set_title('The same z, zoomed in')
    for ax in axs: ax.set_xlabel('t (s)'); ax.set_ylabel('deg')
    axs[0].legend(fontsize=8, loc='upper left'); plt.tight_layout(); plt.show()
    print(f"b0 = {m['b0']:.4f} deg/s, sd = {m['sd']:.4f} deg/s, {int(m['ncal'])} samples in {m['T_CAL']:g} s")
    print(f"z after 60 s: {np.interp(60, t, zdeg):+.3f} deg, largest |z| {np.abs(zdeg).max():.3f} deg, drift {slope:+.3f} deg/min; "
          f"2-sigma bound at 60 s: ±{np.interp(60, t, env):.2f} deg; inside: {100 * np.mean(np.abs(zdeg) <= env + 1e-9):.0f} %")
""")

md("## Loop period")

code(r"""
rows = []
for nm, (m, d) in L.items():
    dts = np.diff(d['t'])
    rows.append([nm, len(d['t']), np.median(dts), dts.std(), dts.max(), d['t'][-1] / 1000, m['b0']])
DT = pd.DataFrame(rows, columns=['run', 'steps', 'dt median (ms)', 'dt std (ms)', 'dt max (ms)', 'length (s)', 'b0 (deg/s)'])
print(DT.round(3).to_string(index=False))
""")

md(r"""
## Step 2 — Baseline

Replay check first: `kf_replay.py`, given only the first four columns and the header, must give the same `x, y, course`
as the robot. Then the README's numbers: final-pose error, share of innovations inside ±2·sqrt(S), P22 and K.

In the plots, black is what the robot believed while driving, blue and orange are the same drive recomputed with only one
heading source, and the star is the end point measured with the tape.
""")

code(r"""
BASE = [nm for nm in ('base1', 'base2') if nm in L]
for nm in L:
    if nm == 'cal': continue
    m, d = L[nm]; o = R0[nm]
    print(f"{nm:11s} replay vs robot: course {np.degrees(np.abs(o['course'] - d['course'])).max():.1e} deg, "
          f"x, y {1000 * np.hypot(o['x'] - d['x'], o['y'] - d['y']).max():.1e} mm")

def table(names):
    rows = []
    for nm in names:
        m, d = L[nm]; o = R0[nm]; s = KF.summary(m, d, o); e = real_end(nm)
        rows.append([nm, s['inside 2 sqrt(S) all (%)'], np.degrees(np.abs(KF.wrap(o['course'] - o['z']))).max(), s['max |innov| (deg)'],
                     *end(o), *e, dist(end(o), 100 * GOAL), dist(e, 100 * GOAL),
                     dist(end(o), e), dist(end(o, '_gyr'), e), dist(end(o, '_odo'), e)])
    return pd.DataFrame(rows, columns=['run', 'innov inside 2√S (%)', 'max |θ − z| (deg)', 'max |ν| (deg)', 'EKF x', 'EKF y', 'real x',
                                       'real y', 'EKF to F', 'real to F', 'EKF to real', 'gyro path to real', 'odometry to real'])
print('\nend points and distances in cm, F = target (120, 100)')
print(table(BASE).round(1).to_string(index=False))
""")

code(r"""
fig, axs = plt.subplots(1, len(BASE), figsize=(5.2 * len(BASE), 5.4), squeeze=False)
for ax, nm in zip(axs[0], BASE):
    KF.plot_route(*L[nm], R0[nm], ax=ax, title=f'Baseline, run {nm[-1]}', truth=truth(nm), tape=END_MEAS.get(nm))
plt.tight_layout(); plt.show()
""")

code(r"""
# baseline filter: innovation, P22, K
KF.plot_filter(*L[BASE[0]], R0[BASE[0]], title='Baseline run 1: innovation, heading variance and gain'); plt.tight_layout(); plt.show()
fig, axs = plt.subplots(1, len(BASE), figsize=(6.2 * len(BASE), 3), squeeze=False, sharey=True)
for ax, nm in zip(axs[0], BASE):
    o = R0[nm]; ax.axhline(0, color='0.6', lw=.8)
    ax.plot(o['t'], np.degrees(KF.wrap(o['th_odo'] - o['z'])), color=C_ODO, lw=1.6, label='odometry − gyro')
    ax.plot(o['t'], np.degrees(KF.wrap(o['course'] - o['z'])), color=C_EKF, lw=1.6, label='EKF − gyro')
    ax.set_title(f'Baseline, run {nm[-1]}: heading difference'); ax.set_xlabel('t (s)'); ax.set_ylabel('deg'); ax.legend(fontsize=8, loc='upper left')
plt.tight_layout(); plt.show()
for nm in BASE:
    o = R0[nm]
    print(nm, f"largest |odometry − gyro| {np.degrees(np.abs(KF.wrap(o['th_odo'] - o['z']))).max():.1f} deg, "
          f"K at 1 / 5 / 10 / 20 s / end:", ' '.join(f"{np.interp(q, o['t'], o['K']):.2f}" for q in (1, 5, 10, 20, o['t'][-1])))
""")

md(r"""
## Step 3 — T1: wrong initial guess (replay on baseline 1)

`theta0 = 10°`, constant `R = 7e-4`, and `P22_0 = 1e-6` (overconfident) vs `3e-2` (σ ≈ 10°). The curve is the part of the
heading error that comes from the wrong start: the replay with `theta0 = 10°` minus the same replay with `theta0 = 0`.
A replay does not change how the robot drove.
""")

code(r"""
m, d = L['base1']
fig, axs = plt.subplots(1, 2, figsize=(12, 3.6), width_ratios=[3, 2])
rows = []
leg = np.searchsorted(d['k'], 2)                           # end of the first leg (A -> B)
for p22, col in ((1e-6, C_GYR), (3e-2, C_ODO)):
    o, ref = KF.replay(m, d, theta0=10, r=7e-4, p22=p22), KF.replay(m, d, theta0=0, r=7e-4, p22=p22)
    err = np.degrees(KF.wrap(o['course'] - ref['course'])); t = o['t']; bad = np.flatnonzero(np.abs(err) > 1)
    n_conv = bad[-1] + 1 if len(bad) else 0
    axs[0].plot(t, err, '-o', ms=3, color=col, label=f'P22_0 = {p22:g}')
    axs[1].plot(t, o['K'], '-o', ms=3, color=col, label=f'P22_0 = {p22:g}')
    off = 100 * np.hypot(o['x'] - ref['x'], o['y'] - ref['y'])
    rows.append([f'{p22:g}', o['K'][0], n_conv + 1, t[n_conv], off[leg], off[-1]])
axs[0].set_xlim(-.05, 3); axs[0].set_xlabel('t (s)'); axs[0].set_ylabel('error left from the start (deg)'); axs[0].legend(fontsize=8)
axs[0].set_title('T1: a 10° wrong start heading'); axs[1].set_xlim(-.05, 3); axs[1].set_ylim(0, 1.02)
axs[1].set_xlabel('t (s)'); axs[1].set_ylabel('gain K'); axs[1].set_title('T1: gain'); plt.tight_layout(); plt.show()
T1 = pd.DataFrame(rows, columns=['P22_0', 'first K', 'steps to error < 1°', 'time (s)', 'position off at B (cm)', 'at the end (cm)'])
print(T1.round(4).to_string(index=False))
""")

md(r"""
## Step 4 — T2 / T2b: wrong motion model (robot runs)

The right wheel radius in the program is 5 % too large (`RF = 1.05`), so the odometry reports a false left turn on every
straight (about 15° per metre). Three process noises: `k2 = 5e-7` (trusts the wrong model), `5e-5` (baseline),
`5e-3` (T2b). The gyro is not affected by the wheel radius, so the lag `θ − z` shows how far the estimate is pulled away.
""")

code(r"""
K2 = {'t2_k2_5e-7': '5e-7', 't2_k2_5e-5': '5e-5', 't2_k2_5e-3': '5e-3'}
T2N = [nm for nm in ('t2_k2_5e-7', 't2_k2_5e-5', 't2_k2_5e-3') if nm in L]
fig, axs = plt.subplots(1, len(T2N), figsize=(5 * len(T2N), 5.4), squeeze=False)
rows = []
for ax, nm in zip(axs[0], T2N):
    m, d = L[nm]; o = R0[nm]; s = KF.summary(m, d, o)
    KF.plot_route(m, d, o, ax=ax, title=f"T2, k2 = {K2[nm]}" + (' (tape uncertain)' if nm in UNSURE else ''),
                  truth=truth(nm), tape=END_MEAS.get(nm), legend=False)
    lag = np.degrees(KF.wrap(o['course'] - o['z'])); c = np.degrees(o['course'])
    rows.append([nm, K2[nm], s['inside 2 sqrt(S) all (%)'], np.abs(lag).max(), np.abs(lag).mean(), o['K'].mean(),
                 np.degrees(np.abs(o['th_odo'] - o['z'])).max(), np.abs(np.diff(c, 2)).mean()])
h, l = axs[0, 0].get_legend_handles_labels()
fig.legend(h, l, loc='lower center', ncol=5, fontsize=9); plt.tight_layout(rect=(0, .06, 1, 1)); plt.show()
T2 = pd.DataFrame(rows, columns=['run', 'k2', 'innov inside 2√S (%)', 'max lag |θ − z| (deg)', 'mean lag (deg)', 'mean K',
                                 'max |odometry − z| (deg)', 'step-to-step jitter (deg)'])
print(T2.round(2).to_string(index=False))
""")

code(r"""
# T2 innovations, same scale in every panel
fig, axs = plt.subplots(len(T2N), 1, figsize=(8.6, 2.4 * len(T2N) + .4), sharex=True, sharey=True, squeeze=False)
for ax, nm in zip(axs[:, 0], T2N):
    o = R0[nm]; t = o['t']; b = 2 * np.degrees(np.sqrt(o['S'])); ins = 100 * np.mean(np.abs(o['innov']) <= 2 * np.sqrt(o['S']))
    ax.fill_between(t, -b, b, color=C_BAND, label='±2·sqrt(S)'); ax.plot(t, np.degrees(o['innov']), color=C_EKF, lw=1, label='innovation ν')
    ax.set_ylabel('ν (deg)'); ax.set_title(f"T2, k2 = {K2[nm]}: {ins:.1f} % inside", loc='left'); ax.set_ylim(-11, 11)
axs[0, 0].legend(fontsize=8, loc='upper right', ncol=2); axs[-1, 0].set_xlabel('t (s)'); plt.tight_layout(); plt.show()
""")

md(r"""
## Step 5 — T3: biased gyro (replay on baseline 1)

`extra_bias = 0.5 °/s` with the bias calibration switched off, for three R: 2.5e-5, 7e-4 and the growing R(t).
Reference: the calibrated gyro heading of the same log. With the calibration off the robot's own bias `b0` stays in as
well, so the total bias is 0.5 + b0. The second drift column repeats the replay with `b0` still subtracted (0.5 °/s exactly).
""")

code(r"""
m, d = L['base1']; ref = R0['base1']
fig, ax = plt.subplots(figsize=(11, 3.4)); rows = []
for lab, kw, col, ls in (('R = 2.5e-5', dict(r=2.5e-5), C_ODO, '-'), ('R = 7e-4', dict(r=7e-4), C_GYR, '--'), ('growing R(t)', {}, C_EKF, ':')):
    o = KF.replay(m, d, bias_on=0, add_bias=500, **kw); o2 = KF.replay(m, d, bias_on=1, add_bias=500, **kw)
    err, err2 = (np.degrees(KF.wrap(q['course'] - ref['z'])) for q in (o, o2)); t = o['t']
    ax.plot(t, err, lw=2, ls=ls, color=col, label=lab)
    rows.append([lab, np.polyfit(t / 60, err, 1)[0], np.polyfit(t / 60, err2, 1)[0], err[-1], KF.summary(m, d, o)['inside 2 sqrt(S) all (%)'],
                 dist(end(o), end(ref))])
ax.set_xlabel('t (s)'); ax.set_ylabel('heading error (deg)'); ax.legend(); ax.set_title('T3: biased gyro, three values of R'); plt.show()
T3 = pd.DataFrame(rows, columns=['R', 'drift (deg/min)', 'drift, b0 removed (deg/min)', 'error at end (deg)', 'innov inside 2√S (%)', 'end off by (cm)'])
print(f"own bias b0 = {m['b0']:.3f} deg/s -> total {m['b0'] + .5:.3f} deg/s = {60 * (m['b0'] + .5):.1f} deg/min")
print(T3.round(1).to_string(index=False))
""")

md(r"""
## Step 6 — T4: sudden manoeuvre during the pause (robot runs)

The robot waits 5 s at E (`PAUSE = 4`) and is turned to its left by hand. The gyro sees the turn, the encoders do not.
Travel-scaled Q is zero at rest, a constant `q = 4e-4` is not. The size of the hand turn is read from the log: rotation
seen by the gyro minus rotation seen by the wheels during the pause.

For `SIM = True` a 20° hand turn is injected into the logged gyro rate instead (filter only).
""")

code(r"""
T4N = [nm for nm in ('t4_k2_5e-7', 't4_q_4e-4') if nm in L]
def pause(nm):
    # first and last log row of the 5-s stop
    m, d = L[nm]; i0 = np.flatnonzero(d['k'] >= m['PAUSE'] + 1)[0]
    i1 = np.flatnonzero((np.arange(len(d['k'])) > i0 + 5) & ((d['pL'] != 0) | (d['pR'] != 0)))[0]
    return i0, i1

def t4(nm, **kw):
    # replay a T4 log (kw: other Q) and measure how the filter handles the hand turn
    m, d = L[nm]; i0, i1 = pause(nm); t = d['t'] / 1000
    o = KF.replay(m, d, inject=(t[i0] + 1, t[i0] + 3, 20) if SIM else None, **kw)
    hand = np.degrees(o['z'] - o['th_odo']); err = np.degrees(KF.wrap(o['course'] - o['z'])); bad = np.flatnonzero(np.abs(err[i0:]) > 2)
    rec = 0 if not len(bad) else (t[i0 + bad[-1] + 1] - t[i0] if i0 + bad[-1] + 1 < len(t) else np.inf)
    return o, dict(hand=hand[i1 - 1] - hand[i0 + 6], inside=100 * np.mean(np.abs(o['innov'][i0:i1]) <= 2 * np.sqrt(o['S'][i0:i1])),
                   maxerr=np.abs(err[i0:]).max(), drive=abs(err[i1]), rec=rec, K=o['K'][i0:i1].mean(), end=end(o), end_err=dist(end(o), real_end(nm)))

fig, axs = plt.subplots(3, len(T4N), figsize=(5 * len(T4N), 8.6), squeeze=False, sharey='row')
for j, nm in enumerate(T4N):
    i0, i1 = pause(nm); o, r = t4(nm); t = o['t']; b = 2 * np.degrees(np.sqrt(o['S'])); nu = np.degrees(o['innov'])
    for ax in axs[:, j]: ax.axvspan(t[i0], t[i1], color='#fff1cc', zorder=0); ax.set_xlim(t[i0] - 3, t[i1] + 6)
    axs[0, j].plot(t, np.degrees(o['z'] - o['z'][i0]), color=C_GYR, lw=3, label='gyro z')
    axs[0, j].plot(t, np.degrees(o['course'] - o['z'][i0]), color=C_EKF, lw=1.6, label='EKF θ')
    axs[0, j].set_ylim(-110, 150); axs[0, j].set_title(('k2 = 5e-7' if j == 0 else 'constant q = 4e-4') + f": hand turn {r['hand']:.0f}°")
    axs[1, j].fill_between(t, -b, b, color=C_BAND, label='±2·sqrt(S)'); axs[1, j].plot(t, nu, color=C_EKF, lw=1.2, label='innovation ν')
    axs[2, j].plot(t, o['K'], color=C_REF, lw=1.6); axs[2, j].set_ylim(0, 1.02); axs[2, j].set_xlabel('t (s)')
for i, lab in enumerate(('heading since the stop (deg)', 'ν (deg)', 'gain K')): axs[i, 0].set_ylabel(lab)
for i in (0, 1): axs[i, 0].legend(fontsize=8, loc='upper left')
plt.tight_layout(); plt.show()
""")

code(r"""
# T4 paths, and the same logs replayed with another Q (the hand turn is then identical)
fig, axs = plt.subplots(1, len(T4N), figsize=(5.2 * len(T4N), 5.2), squeeze=False)
for ax, nm, ti in zip(axs[0], T4N, ('T4, k2 = 5e-7', 'T4, constant q = 4e-4')):
    KF.plot_route(*L[nm], t4(nm)[0], ax=ax, title=ti, truth=truth(nm), tape=END_MEAS.get(nm))
    ax.set_xlim(-.15, 1.45); ax.set_ylim(-.15, 1.3)
plt.tight_layout(); plt.show()
QS = [('k2 = 5e-7', dict(k2=5e-7)), ('k2 = 5e-5 (baseline)', dict(k2=5e-5)), ('constant q = 4e-4', dict(q=4e-4)),
      ('k2 = 5e-5 plus q0 = 1e-3 rad²/s', dict(k2=5e-5, q0=1e-3))]
driven = {'t4_k2_5e-7': 0, 't4_q_4e-4': 2}
rows = []
for nm in T4N:
    for i, (lab, kw) in enumerate(QS):
        r = t4(nm, **kw)[1]
        rows.append([nm, lab + (' *' if driven[nm] == i else ''), r['hand'], r['K'], r['inside'], r['maxerr'], r['drive'], r['rec'], *r['end'], r['end_err']])
T4 = pd.DataFrame(rows, columns=['log', 'Q (* = as driven)', 'hand turn (deg)', 'mean K in the stop', 'inside 2√S in the stop (%)', 'max |θ − z| (deg)',
                                 'when it drives on (deg)', '< 2° for good after (s)', 'end x (cm)', 'end y (cm)', 'end to real (cm)'])
print(T4.round(2).to_string(index=False))
""")

md(r"""
## Step 7 — T5: gyro dropout (replay on the baseline)

No gyro update for 20 s in the middle of the route: prediction only, P22 grows by Q every step.
""")

code(r"""
m, d = L['base1']; tm = R0['base1']['t'][-1] / 2; drop = (tm - 10, tm + 10)
o = KF.replay(m, d, dropout=drop); ref = R0['base1']; t = o['t']
fig, axs = plt.subplots(1, 3, figsize=(14, 3.5))
err = np.degrees(KF.wrap(o['course'] - ref['z'])); sd = 2 * np.degrees(np.sqrt(o['P22']))
for ax in axs: ax.axvspan(*drop, color='#fff1cc', zorder=0); ax.set_xlabel('t (s)')
axs[0].fill_between(t, -sd, sd, color=C_BAND, label='±2·sqrt(P22)'); axs[0].plot(t, err, color=C_EKF, lw=1.6, label='θ − gyro heading')
axs[0].set_title('T5: heading error'); axs[0].set_ylabel('deg'); axs[0].legend(fontsize=8, loc='upper left')
axs[1].semilogy(t, np.degrees(np.degrees(o['P22'])), color=C_ODO); axs[1].set_title('P22 (deg²)')
axs[2].plot(t, o['K'], color=C_REF); axs[2].set_title('gain K'); axs[2].set_ylim(-.02, 1.02); plt.tight_layout(); plt.show()
for nm in BASE:
    mm, dd = L[nm]; rf = R0[nm]; tm = rf['t'][-1] / 2; dr = (tm - 10, tm + 10); o = KF.replay(mm, dd, dropout=dr)
    i0, i1 = np.searchsorted(o['t'], dr); e = np.degrees(KF.wrap(o['course'] - rf['z']))
    print(f"{nm}: no update {dr[0]:.1f}–{dr[1]:.1f} s; sigma of the heading {np.degrees(np.sqrt(o['P22'][i0 - 1])):.2f} -> {np.degrees(np.sqrt(o['P22'][i1 - 1])):.2f} deg; "
          f"error at the end of the dropout {e[i1 - 1]:+.1f} deg, after the first update {e[i1]:+.2f} deg; K {o['K'][i0 - 1]:.2f} -> {o['K'][i1]:.2f}; "
          f"end point moved by {dist(end(o), end(rf)):.1f} cm")
""")

md(r"""
## Which digits are hard for which sensor? (question 5)

For every digit: route length and total turning (one cell, from its first node), and an estimated run time from the
baseline's own speeds. Odometry heading error grows with the turning and with the wheel travel (Q ∝ |d_r| + |d_l|);
gyro error grows with time (R(t) = N²·t + σb²·t²). A 1 % error in r/B (odometry) or in the gyro scale factor turns
into 1 % of the total turning.
""")

code(r"""
m, d = L['base1']; o = R0['base1']; t = o['t']
ds = np.hypot(np.diff(o['x']), np.diff(o['y'])); dth = np.abs(np.diff(o['course'])); dt = np.diff(t)
drv = ds / np.maximum(dt, 1e-3) > 0.03
v = ds[drv].sum() / dt[drv].sum()
w = dth[~drv & (dth / np.maximum(dt, 1e-3) > 0.2)].sum() / dt[~drv & (dth / np.maximum(dt, 1e-3) > 0.2)].sum()
rows = []
for dg in range(10):
    pts = np.array([(KF.NODES_X[n] * .5, KF.NODES_Y[n] * .5) for n in KF.ROUTES[dg]])
    seg = np.diff(pts, axis=0); length = np.hypot(*seg.T).sum()
    hd = np.arctan2(seg[:, 1], seg[:, 0]); turn = np.degrees(np.abs(KF.wrap(np.diff(hd)))).sum()
    rows.append([dg, len(seg), length, turn, length / v + np.radians(turn) / w])
DG = pd.DataFrame(rows, columns=['digit', 'legs', 'length (m)', 'turning (deg)', 'est. time (s)'])
# wheel travel |d_r| + |d_l|: 2 x length on the straights + B x angle for turns in place
DG['wheel travel (m)'] = 2 * DG['length (m)'] + m['B'] * np.radians(DG['turning (deg)'])
DG['odometry 2σ (deg)'] = 2 * np.degrees(np.sqrt(m['k2'] * DG['wheel travel (m)'] / m['B'] ** 2))
DG['scale error 1 % (deg)'] = 0.01 * DG['turning (deg)']
DG['gyro 2σ (deg)'] = 2 * np.degrees(np.sqrt(m['N2'] * DG['est. time (s)'] + m['SB2'] * DG['est. time (s)'] ** 2))
print(f'baseline speeds: {100 * v:.1f} cm/s driving, {np.degrees(w):.0f} deg/s turning in place')
print(DG.round(2).to_string(index=False))
""")

md(r"""
## Summary of the runs, and what the tape can and cannot tell
""")

code(r"""
S = table([nm for nm in L if nm != 'cal']); print(S.round(1).to_string(index=False))
if not SIM:
    # the part of the tape error that a rotation of the whole path about A explains (e.g. the robot not aimed exactly at B)
    rows = []
    for nm in S.run:
        o = R0[nm]; e = END_MEAS[nm]; est = end(o, '_gyr') if nm == 't4_k2_5e-7' else end(o)
        rot = np.degrees(np.arctan2(e[1], e[0]) - np.arctan2(est[1], est[0]))
        rows.append([nm + (' (tape uncertain)' if nm in UNSURE else ''), 'gyro path' if nm == 't4_k2_5e-7' else 'EKF', dist(est, e), rot,
                     np.hypot(*e) - np.hypot(*est)])
    ROT = pd.DataFrame(rows, columns=['run', 'estimate used', 'distance to tape (cm)', 'rotation about A (deg, + = left)', 'rest: tape longer by (cm)'])
    print(); print(ROT.round(1).to_string(index=False))
""")

code(r"""
# end points: robot's estimate against the tape
if not SIM:
    fig, ax = plt.subplots(figsize=(7.4, 5.6))
    lab = {'base1': 'baseline 1', 'base2': 'baseline 2', 't2_k2_5e-7': 'T2 5e-7', 't2_k2_5e-5': 'T2 5e-5 (tape uncertain)', 't2_k2_5e-3': 'T2 5e-3',
           't4_k2_5e-7': 'T4 k2 = 5e-7', 't4_q_4e-4': 'T4 q = 4e-4'}
    off = {'base1': (10, -2), 'base2': (-10, -10), 't2_k2_5e-7': (-10, -5), 't2_k2_5e-5': (-10, 2), 't2_k2_5e-3': (-10, 6), 't4_k2_5e-7': (12, 0), 't4_q_4e-4': (-10, -10)}
    for nm in S.run:
        a, b = end(R0[nm]), END_MEAS[nm]
        ax.plot([a[0], b[0]], [a[1], b[1]], color='0.6', lw=1.2, ls=':' if nm in UNSURE else '-', zorder=1)
        ax.plot(*a, 'o', color=C_EKF, ms=7, label='EKF estimate' if nm == 'base1' else None)
        ax.plot(*b, '*', color=C_REF, mec=C_EKF, mew=.7, ms=16, label='tape' if nm == 'base1' else None)
        ax.annotate(lab[nm], b, xytext=off[nm], textcoords='offset points', fontsize=9, ha='left' if off[nm][0] > 0 else 'right', va='center')
    ax.plot(120, 100, 's', color='0.45', ms=9, label='target F'); ax.set_aspect('equal'); ax.set_xlim(100, 134); ax.set_ylim(98, 123)
    ax.set_xlabel('x, ahead of A (cm)'); ax.set_ylabel('y, left of A (cm)'); ax.set_title('End points of the seven drives'); ax.legend(fontsize=9, loc='upper left')
    plt.tight_layout(); plt.show()
""")

ANALYSIS = Path(__file__).with_name("lab12_analysis.md")
md(ANALYSIS.read_text(encoding="utf-8") if ANALYSIS.exists() else "(analysis to be written)")

nb = nbf.v4.new_notebook(); nb.cells = cells
for i, c in enumerate(nb.cells):
    c.id = f"c{i:02d}"
nb.metadata = {"kernelspec": {"display_name": "Python 3", "language": "python", "name": "python3"},
               "language_info": {"name": "python"}}
nbf.write(nb, OUT)
if "--no-run" not in sys.argv:
    subprocess.run([sys.executable, "-m", "nbconvert", "--to", "notebook", "--execute", "--inplace", str(OUT)], check=True)
print("wrote", OUT)
