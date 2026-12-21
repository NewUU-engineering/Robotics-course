"""First code cell of the three notebooks: loading the logs and replaying the Kalman filter from them."""

COMMON = r'''
import os, io, urllib.request
import numpy as np, pandas as pd, matplotlib.pyplot as plt

C = ['#257de0', '#f47230', '#00b894', '#f2a600', '#ee7fac', '#008a17']
INK, MUTED = '#191919', '#666666'
plt.rcParams.update({'figure.dpi': 110, 'axes.grid': True, 'grid.color': '#d9d9d9', 'grid.alpha': .7,
                     'lines.linewidth': 1.8, 'axes.prop_cycle': plt.cycler(color=C), 'axes.spines.top': False,
                     'axes.spines.right': False, 'legend.frameon': False, 'axes.titlesize': 10, 'font.size': 9})
pd.set_option('display.width', 220); pd.set_option('display.max_colwidth', 90)

GH = 'https://raw.githubusercontent.com/dilyorm/Robotics-course/%s/'
L13, L14, L15 = '13_Move-to-pose+Obstacle_avoidance/Lab13/', '14_Pure_pursuit_control/Lab14/', '15_Mapping/Lab15/'

def fetch(path, lab=HERE):
    # a file next to the notebook, else in the repository folder, else from GitHub (Colab)
    for p in ([path] if lab == HERE else []) + ['../../' + lab + path]:
        if os.path.exists(p):
            return open(p).read()
    for br in ('main', 'claude/stoic-ramanujan-k022bh'):
        try:
            return urllib.request.urlopen(GH % br + (lab + path).replace('+', '%2B'), timeout=30).read().decode()
        except Exception:
            pass
    return None

wrap = lambda a: (np.asarray(a) + np.pi) % (2 * np.pi) - np.pi

SIM  = dict(r=0.028, B=0.154, G=0.096)      # 2D model: wheel radius, wheel base (m), motor gain (rad/s per % of power)
REAL = dict(r=0.042, B=0.194, G=0.16)       # course robot: Lab 10 geometry, G fitted on my drives of Labs 10-12

def replay(d, rob, KF, Q=None, R=None, bias=0.0):
    """the program's gyro + odometry + Kalman blocks, line by line, on a log with theta_l, theta_r, gyro, t"""
    P02, P12, P22 = 0.0, 0.0, KF['P22']; Q = KF['Q'] if Q is None else Q; R = KF['R'] if R is None else R
    r, B = rob['r'], rob['B']
    x = y = course = path = odom = cg = 0.0; out = []
    dt = np.diff(d.t.values, prepend=d.t.values[0]) / 1000
    for tl, tr, g, h in zip(d.theta_l.values, d.theta_r.values, d.gyro.values, dt):
        cg += np.radians(g / 1000 + bias) * h
        p0, o0 = path, odom
        path = (tr + tl) * r / 2 * np.pi / 180; odom = (tr - tl) * r / B * np.pi / 180
        ds = path - p0
        x += ds * np.cos(course); y += ds * np.sin(course)
        P02 -= ds * np.sin(course) * P22; P12 += ds * np.cos(course) * P22; P22 += Q
        course += odom - o0
        nu = wrap(cg - course); S = P22 + R
        K02, K12, K22 = P02 / S, P12 / S, P22 / S
        x += K02 * nu; y += K12 * nu; course += K22 * nu
        P02 -= K02 * P22; P12 -= K12 * P22; P22 -= K22 * P22
        out.append((x, y, course, cg, odom, P02, P12, P22, K02, K12, K22, nu, S))
    return pd.DataFrame(out, columns='x y course course_gyro course_odom P02 P12 P22 K02 K12 K22 nu S'.split(), index=d.index)

def load(path, rob, KF, lab=HERE):
    """trajectory_data.txt (4 columns, no header, as in the professor's programs) + the replayed filter"""
    txt = fetch(path, lab)
    if txt is None:
        return None
    d = pd.read_csv(io.StringIO(txt), header=None, names=['theta_l', 'theta_r', 'gyro', 't'])
    d['t_s'] = (d.t - d.t.iloc[0]) / 1000
    return d.join(replay(d, rob, KF))

def truth(path, lab=HERE):
    return pd.read_csv(io.StringIO(fetch(path, lab)))        # t (s), x, y (m), theta (rad), start frame

page = lambda x, y: (-np.asarray(y), np.asarray(x))          # the robot starts facing up the page: "91" reads upright
XP = np.array([0, .6, .6, .3, .3, .6, 0]); YP = np.array([0, 0, .3, .3, 0, -.3, -.3])   # digits "91", m

def cross_track(px, py, X=XP, Y=YP):
    P = np.c_[px, py]; best = np.full(len(P), np.inf)
    for a, b in zip(np.c_[X, Y][:-1], np.c_[X, Y][1:]):
        ab = b - a; u = np.clip(((P - a) @ ab) / (ab @ ab), 0, 1)
        best = np.minimum(best, np.hypot(*(P - (a + u[:, None] * ab)).T))
    return best

def metrics(x, y, t, X=XP, Y=YP):
    x, y, t = map(np.asarray, (x, y, t)); ct = cross_track(x, y, X, Y)
    s = np.r_[0, np.cumsum(np.hypot(np.diff(x), np.diff(y)))]; L = np.r_[0, np.cumsum(np.hypot(np.diff(X), np.diff(Y)))]
    cut = []                                                  # closest approach to each corner, in the matching part of the run
    for k in range(1, len(X) - 1):
        w = np.abs(s / s[-1] - L[k] / L[-1]) < 0.09
        cut.append(np.min(np.hypot(x[w] - X[k], y[w] - Y[k])))
    return {'corner max (cm)': 100 * max(cut), 'corner mean (cm)': 100 * np.mean(cut), 'RMS cross-track (cm)': 100 * np.sqrt(np.mean(ct ** 2)),
            'max cross-track (cm)': 100 * ct.max(), 'path (m)': s[-1], 'time (s)': t[-1] - t[0],
            'end error (cm)': 100 * np.hypot(x[-1] - X[-1], y[-1] - Y[-1])}

def kalman_plots(d, title):
    fig, axs = plt.subplots(3, 2, figsize=(13, 7.5), sharex=True)
    for a, col, c, u in zip(axs[:, 0], ['P02', 'P12', 'P22'], C, [' (m·rad)', ' (m·rad)', ' (rad²)']):
        a.plot(d.t_s, d[col], color=c); a.set_ylabel(col + u)
    for a, col, c, u in zip(axs[:, 1], ['K02', 'K12', 'K22'], C, [' (m/rad)', ' (m/rad)', ' (–)']):
        a.plot(d.t_s, d[col], color=c); a.set_ylabel(col + u)
    axs[2, 1].set_ylim(0, 1.05)
    axs[0, 0].set_title(title + ': covariance P after each step'); axs[0, 1].set_title('Kalman gain K')
    axs[2, 0].set_xlabel('t (s)'); axs[2, 1].set_xlabel('t (s)'); plt.tight_layout(); plt.show()

def innovation_plot(d, title):
    fig, ax = plt.subplots(figsize=(13, 3)); b = 2 * np.sqrt(d.S)
    ax.fill_between(d.t_s, -np.degrees(b), np.degrees(b), color=C[0], alpha=.15, lw=0, label='±2√S')
    ax.plot(d.t_s, np.degrees(d.nu), color=C[0], lw=1, label='innovation ν = gyro course − predicted course')
    ax.set_ylabel('deg'); ax.set_xlabel('t (s)'); ax.legend(loc='upper right', ncol=2)
    ax.set_title(f'{title}: {100 * np.mean(np.abs(d.nu) <= b):.1f} % of the innovations inside ±2√S'); plt.tight_layout(); plt.show()
'''
