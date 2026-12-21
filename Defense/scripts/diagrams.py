"""Geometry diagrams for the PDFs (matplotlib, returned as data URIs)."""
import numpy as np
import matplotlib
import matplotlib.font_manager
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Arc, Polygon, Circle

from common import C, INK, MUTED, png

FONTS = {f.name for f in matplotlib.font_manager.fontManager.ttflist}
MONO = [f for f in ('JetBrains Mono', 'Consolas', 'DejaVu Sans Mono') if f in FONTS]
plt.rcParams.update({'font.family': [f for f in ('Inter', 'Segoe UI', 'DejaVu Sans') if f in FONTS], 'font.size': 10, 'axes.spines.top': False, 'axes.spines.right': False})


def robot(ax, x, y, th, size=0.09, color=C[0]):
    pts = np.array([[size, 0], [-size * 0.6, size * 0.5], [-size * 0.6, -size * 0.5]])
    R = np.array([[np.cos(th), -np.sin(th)], [np.sin(th), np.cos(th)]])
    ax.add_patch(Polygon(pts @ R.T + [x, y], closed=True, fc=color, ec=INK, lw=1, zorder=5))


def arrow(ax, x, y, th, L, color=INK, lw=1.4, ls='-'):
    ax.annotate('', xy=(x + L * np.cos(th), y + L * np.sin(th)), xytext=(x, y),
                arrowprops=dict(arrowstyle='-|>', color=color, lw=lw, ls=ls, shrinkA=0, shrinkB=0))


def angle_arc(ax, x, y, a0, a1, r, color, label, loff=1.25):
    lo, hi = (a0, a1) if a1 >= a0 else (a1, a0)
    ax.add_patch(Arc((x, y), 2 * r, 2 * r, theta1=np.degrees(lo), theta2=np.degrees(hi), color=color, lw=1.8))
    am = (a0 + a1) / 2
    ax.text(x + loff * r * np.cos(am), y + loff * r * np.sin(am), label, color=color, fontsize=13, ha='center',
            va='center', fontweight='bold')


def move_to_pose():
    fig, ax = plt.subplots(figsize=(6.2, 4.6))
    xr, yr, th = 0.0, 0.0, np.radians(15)
    xg, yg, thg = 1.0, 0.62, np.radians(95)
    robot(ax, xr, yr, th, color=C[0]); robot(ax, xg, yg, thg, color='#d9d9d9')
    ax.plot([xr, xg], [yr, yg], color=INK, lw=1.2)
    ax.text(0.47, 0.36, 'ρ', fontsize=15, fontweight='bold', color=INK)
    los = np.arctan2(yg - yr, xg - xr)
    arrow(ax, xr, yr, th, 0.45, color=C[0]); ax.text(0.47, 0.06, 'heading θ', color=C[0], fontsize=9)
    angle_arc(ax, xr, yr, th, los, 0.3, C[1], 'α')
    ax.plot([xg, xg + 0.35 * np.cos(los)], [yg, yg + 0.35 * np.sin(los)], color=MUTED, lw=1, ls='--')
    arrow(ax, xg, yg, thg, 0.38, color=C[2]); ax.text(xg - 0.2, yg + 0.38, 'goal heading θ_g', color=C[2], fontsize=9)
    angle_arc(ax, xg, yg, los, thg, 0.22, C[3], 'β', loff=1.45)
    ax.text(xr - 0.05, yr - 0.15, 'robot (x, y, θ)', fontsize=9, color=INK)
    ax.text(xg + 0.08, yg - 0.1, 'goal (x_g, y_g, θ_g)', fontsize=9, color=INK)
    ax.set_xlim(-0.2, 1.55); ax.set_ylim(-0.25, 1.1); ax.set_aspect('equal'); ax.axis('off')
    ax.text(-0.2, 1.05, 'ρ = distance to the goal\nα = goal direction − θ   (where to look)\nβ = θ_g − θ − α   (how the goal is turned)',
            fontsize=9, va='top', color=INK)
    return png(fig)


def pure_pursuit():
    fig, ax = plt.subplots(figsize=(6.2, 4.8))
    Ld, al = 1.0, np.radians(38)
    R = Ld / (2 * np.sin(al))
    P = np.array([Ld * np.cos(al), Ld * np.sin(al)])
    ax.add_patch(Circle((0, 0), Ld, fc='none', ec=MUTED, ls=':', lw=1))
    ax.text(-0.95, -0.55, 'circle of radius L_d', color=MUTED, fontsize=8.5)
    ph = np.linspace(-np.pi / 2, -np.pi / 2 + 2 * al, 60)
    ax.plot(R * np.cos(ph), R + R * np.sin(ph), color=C[0], lw=2.4)
    ax.plot([0, 0], [0, R], color=MUTED, lw=1, ls='--'); ax.plot([0, P[0]], [R, P[1]], color=MUTED, lw=1, ls='--')
    ax.plot(0, R, 'o', color=INK, ms=4); ax.text(0.05, R + 0.02, 'centre (0, R)', fontsize=9)
    ax.text(-0.17, R / 2, 'R', fontsize=13, fontweight='bold')
    angle_arc(ax, 0, R, -np.pi / 2, np.arctan2(P[1] - R, P[0]), 0.28, C[3], '2α', loff=0.55)
    ax.plot([0, P[0]], [0, P[1]], color=C[1], lw=1.4); ax.text(0.2, 0.3, 'L_d', color=C[1], fontsize=13, fontweight='bold')
    arrow(ax, 0, 0, 0, 1.15, color=INK); ax.text(1.0, -0.12, 'heading (x_r)', fontsize=9)
    angle_arc(ax, 0, 0, 0, al, 0.3, C[1], 'α', loff=1.35)
    ax.plot(*P, 'o', color=C[1], ms=8, zorder=6); ax.text(P[0] + 0.06, P[1] + 0.04, 'lookahead point\n(L_d cos α, L_d sin α)', fontsize=9)
    ax.plot([-1.3, 1.6], [0.95, 0.35], color=INK, lw=1, ls='--'); ax.text(-1.25, 1.0, 'path', fontsize=9)
    robot(ax, 0, 0, 0, size=0.11)
    ax.set_xlim(-1.35, 1.75); ax.set_ylim(-0.75, 1.75); ax.set_aspect('equal'); ax.axis('off')
    ax.text(-1.33, 1.72, 'chord L_d sees the angle 2α at the centre:\nL_d / 2 = R sin α  →  κ = 1/R = 2 sin α / L_d',
            fontsize=9.5, va='top')
    return png(fig)


def lookahead_search():
    fig, ax = plt.subplots(figsize=(6.0, 4.0))
    A, B, Cc = np.array([0, 0]), np.array([1.2, 0]), np.array([1.2, 0.9])
    ax.plot(*np.c_[A, B, Cc], color=INK, lw=1.2, ls='--')
    ax.text(0.05, -0.13, 'segment seg', fontsize=9); ax.text(1.25, 0.8, 'segment seg + 1', fontsize=9)
    for rp, Ld, c, lab in [((0.55, 0.12), 0.4, C[0], 't2 ≤ 1: point on seg'), ((1.0, 0.1), 0.45, C[1], 't2 > 1: move to seg + 1')]:
        ax.add_patch(Circle(rp, Ld, fc='none', ec=c, lw=1.3))
        robot(ax, rp[0], rp[1], 0, size=0.06, color=c)
    # crossings
    f = np.array([0 - 0.55, 0 - 0.12]); s = B - A
    qa, qb, qc = s @ s, 2 * f @ s, f @ f - 0.4 ** 2
    t2 = (np.sqrt(qb * qb - 4 * qa * qc) - qb) / (2 * qa); P = A + t2 * s
    ax.plot(*P, 'o', color=C[0], ms=7)
    ax.text(P[0] - 0.12, P[1] - 0.2, f't2 = {t2:.2f}', color=C[0], fontsize=9)
    f2 = A - np.array([1.0, 0.1]); qb2 = 2 * f2 @ s; qc2 = f2 @ f2 - 0.45 ** 2
    t2b = (np.sqrt(qb2 * qb2 - 4 * qa * qc2) - qb2) / (2 * qa)
    ax.plot(*(A + t2b * s), 'x', color=C[1], ms=9, mew=2)
    ax.text(1.32, -0.16, f't2 = {t2b:.2f} > 1', color=C[1], fontsize=9)
    s2 = Cc - B; f3 = B - np.array([1.0, 0.1]); qa3 = s2 @ s2; qb3 = 2 * f3 @ s2; qc3 = f3 @ f3 - 0.45 ** 2
    t3 = (np.sqrt(qb3 * qb3 - 4 * qa3 * qc3) - qb3) / (2 * qa3); P3 = B + t3 * s2
    ax.plot(*P3, 'o', color=C[1], ms=7); ax.text(P3[0] + 0.05, P3[1], f'new t2 = {t3:.2f}', color=C[1], fontsize=9)
    ax.set_xlim(-0.1, 1.9); ax.set_ylim(-0.4, 1.2); ax.set_aspect('equal'); ax.axis('off')
    ax.text(-0.1, 1.2, 'P(t) = P_seg + t·(P_seg+1 − P_seg),  |P(t) − robot| = L_d\n'
                        'qa·t² + qb·t + qc = 0,   t2 = (−qb + √disc) / (2·qa)   (the forward root)', fontsize=9, va='top')
    return png(fig)


def kalman_cycle():
    """1-D picture: prior, measurement and posterior Gaussians (heading)."""
    fig, ax = plt.subplots(figsize=(6.0, 3.2))
    x = np.linspace(-6, 8, 600)
    g = lambda m, s: np.exp(-0.5 * ((x - m) / s) ** 2) / (s * np.sqrt(2 * np.pi))
    m1, s1, m2, s2 = 0.0, 2.0, 4.0, 1.2
    K = s1 ** 2 / (s1 ** 2 + s2 ** 2); m = m1 + K * (m2 - m1); s = np.sqrt((1 - K) * s1 ** 2)
    ax.plot(x, g(m1, s1), color=C[0], lw=2, label='prediction θ⁻, variance P⁻ (odometry)')
    ax.plot(x, g(m2, s2), color=C[1], lw=2, label='measurement z, variance R (gyro course)')
    ax.plot(x, g(m, s), color=C[2], lw=2.4, label=f'update θ⁺ = θ⁻ + K·(z − θ⁻),  K = P⁻/(P⁻+R) = {K:.2f}')
    ax.annotate('', xy=(m2, 0.4), xytext=(m1, 0.4), arrowprops=dict(arrowstyle='<->', color=INK))
    ax.text((m1 + m2) / 2, 0.42, 'innovation ν = z − θ⁻', ha='center', fontsize=9)
    ax.set_yticks([]); ax.set_xlabel('heading (any units)'); ax.legend(loc='upper left', fontsize=8, frameon=False)
    ax.set_ylim(0, 0.68)
    return png(fig)


def digits_poses(X, Y, IN, OUT, start=(0, 0, 0)):
    """the digits as poses, drawn upright: x of the start frame points up the page. blue = heading on arrival, orange = heading to leave with"""
    fig, ax = plt.subplots(figsize=(5.4, 5.0))
    P = [(start[0], start[1])] + list(zip(X, Y)); up = lambda x, y: (-y, x)
    U = np.array([up(*p) for p in P])
    ax.plot(U[:, 0], U[:, 1], color='#c9ced6', lw=9, solid_capstyle='round', solid_joinstyle='round', zorder=1)
    for k in range(len(U) - 1):
        m = (U[k] * .42 + U[k + 1] * .58); d = U[k + 1] - U[k]; d = d / np.hypot(*d)
        ax.annotate('', m + d * .012, m - d * .012, arrowprops=dict(arrowstyle='-|>', color='#7a8494', lw=1.4), zorder=2)
    robot(ax, *U[0], np.pi / 2, size=.05, color='#d9d9d9'); ax.text(U[0][0] + .045, U[0][1] - .012, 'start\n(0, 0, 0°)', fontsize=9, va='center')
    for k, (p, a, b) in enumerate(zip(U[1:], IN, OUT)):
        for ang, c, l in ((a, C[0], .085), (b, C[1], .085)):
            t = ang + np.pi / 2
            ax.annotate('', p + l * np.array([np.cos(t), np.sin(t)]), p, arrowprops=dict(arrowstyle='-|>', color=c, lw=2.4, shrinkA=0, shrinkB=0), zorder=4)
        ax.add_patch(Circle(p, .021, fc=INK, zorder=6)); ax.text(*p, str(k), color='w', fontsize=9, fontweight='bold', ha='center', va='center', zorder=7)
    ax.plot([], [], color=C[0], lw=2.4, label='arrive with (Theta_ref)'); ax.plot([], [], color=C[1], lw=2.4, label='leave with (Theta_out)')
    ax.legend(loc='upper center', bbox_to_anchor=(.5, -.02), ncol=2, frameon=False, fontsize=9)
    ax.set_aspect('equal'); ax.set_xlim(-.45, .45); ax.set_ylim(-.12, .72); ax.axis('off')
    return png(fig)


def odometry():
    """an arc driven by two wheels: left short, right long, the middle is the path"""
    fig, ax = plt.subplots(figsize=(6.0, 3.6)); a = np.linspace(0, np.radians(50), 60); R, b = 1.5, .3
    for rad, c, w, t, at, ha in ((R - b, C[1], 2.6, 'left wheel: r · $\\theta_l$', (-.02, .47), 'left'), (R, INK, 3.2, 'middle = path', None, ''), (R + b, C[0], 2.6, 'right wheel: r · $\\theta_r$', (1.12, -.22), 'left')):
        ax.plot(rad * np.sin(a), R - rad * np.cos(a), color=c, lw=w, ls='-' if rad != R else '--')
        if at:
            ax.text(*at, t, color=c, fontsize=11, ha=ha, va='center')
    ax.text(.52, .02, 'path', color=INK, fontsize=11, fontweight='bold')
    for ang, col in ((0, '#d9d9d9'), (a[-1], '#cfe3fa')):
        c = np.array([R * np.sin(ang), R - R * np.cos(ang)]); n = np.array([-np.sin(ang), np.cos(ang)])
        ax.plot(*np.c_[c - b * n, c + b * n], color=INK, lw=2.2, zorder=4)
        for s_ in (-1, 1):
            q = c + s_ * b * n; d = .09 * np.array([np.cos(ang), np.sin(ang)]); ax.plot(*np.c_[q - d, q + d], color=INK, lw=7, solid_capstyle='butt', zorder=5)
        robot(ax, *c, ang, size=.12, color=col)
    ax.annotate('', (-.17, -b), (-.17, b), arrowprops=dict(arrowstyle='<->', color=MUTED, lw=1.2)); ax.text(-.25, 0, 'B', fontsize=13, fontweight='bold', color=MUTED, ha='right', va='center')
    e = np.array([R * np.sin(a[-1]), R - R * np.cos(a[-1])]); ax.plot([e[0], e[0] + .55], [e[1], e[1]], color=MUTED, lw=1, ls=':'); arrow(ax, *e, a[-1], .5, color=C[2])
    angle_arc(ax, *e, 0, a[-1], .32, C[2], 'Δθ', loff=1.32)
    ax.text(-.3, 1.0, 'right wheel rolls further than the left one\n→ the robot turns left, θ grows', fontsize=10)
    ax.set_xlim(-.4, 2.1); ax.set_ylim(-.42, 1.15); ax.set_aspect('equal'); ax.axis('off')
    return png(fig)


def beam_to_room():
    """robot pose + lidar offset + beam -> point in the room frame"""
    fig, ax = plt.subplots(figsize=(6.2, 4.4)); th = np.radians(25); j = np.radians(50); x, y = .55, .35; lx, d = .28, 1.05
    arrow(ax, 0, 0, 0, 1.95); arrow(ax, 0, 0, np.pi / 2, 1.45); ax.text(1.97, -.02, 'x', fontsize=11, va='center'); ax.text(0, 1.49, 'y', fontsize=11, ha='center')
    ax.text(.03, -.1, 'start (0, 0)', fontsize=9, color=MUTED)
    L = np.array([x + lx * np.cos(th), y + lx * np.sin(th)]); b = th - j; H = L + d * np.array([np.cos(b), np.sin(b)])
    ax.plot([x, x], [0, y], color=MUTED, lw=1, ls=':'); ax.plot([0, x], [y, y], color=MUTED, lw=1, ls=':')
    robot(ax, x, y, th, size=.15); ax.text(x - .06, y + .13, '(x, y)', fontsize=10, color=C[0], ha='right', fontweight='bold')
    ax.plot([x, x + .75], [y, y], color=MUTED, lw=1, ls='--'); arrow(ax, x, y, th, 1.0, color=C[0]); angle_arc(ax, x, y, 0, th, .42, C[0], '')
    ax.annotate('course', (x + .41, y + .07), (x + .3, y - .24), fontsize=11, color=C[0], fontweight='bold', arrowprops=dict(arrowstyle='-', color=C[0], lw=1))
    ax.plot(*L, 'o', color=C[2], ms=9, zorder=7); ax.annotate('lidar, l_x in front\nof the axle', L, (L[0] - .32, L[1] + .42), fontsize=9.5, color=C[2], arrowprops=dict(arrowstyle='-', color=C[2], lw=1))
    ax.plot(*np.c_[L, H], color=C[1], lw=2); ax.text(*(L + .55 * (H - L) + [.02, .06]), 'd', color=C[1], fontsize=14, fontweight='bold')
    angle_arc(ax, *L, th, b, .34, C[1], 'j°', loff=1.3)
    ax.plot([1.45, 2.05], [-.42, .28], color=INK, lw=6, solid_capstyle='butt'); ax.text(1.98, .33, 'wall', fontsize=10); ax.plot(*H, 'o', color=C[1], ms=9, zorder=7)
    ax.text(H[0] - .06, H[1] - .16, '(x_m, y_m)', color=C[1], fontsize=10, ha='right', fontweight='bold')
    ax.set_xlim(-.15, 2.25); ax.set_ylim(-.5, 1.6); ax.set_aspect('equal'); ax.axis('off')
    return png(fig)


def ray_cells():
    """one beam through the cells of the occupancy grid"""
    fig, ax = plt.subplots(figsize=(6.4, 3.0)); n, m = 12, 5; a, b = np.array([.5, .6]), np.array([10.4, 3.7])
    hit = (int(b[0]), int(b[1])); cells = {(int(q[0]), int(q[1])) for q in (a + t * (b - a) for t in np.linspace(0, 1, 800))} - {hit}
    for i in range(n):
        for k in range(m):
            ax.add_patch(plt.Rectangle((i, k), 1, 1, fc='#d9f3ea' if (i, k) in cells else '#262b33' if (i, k) == hit else '#eceff3', ec='w', lw=1.6))
            t = '−0.41' if (i, k) in cells else '+0.85' if (i, k) == hit else '0'
            ax.text(i + .5, k + .22, t, ha='center', fontsize=7.6, color='#00735a' if (i, k) in cells else 'w' if (i, k) == hit else '#a4abb6')
    ax.plot(*np.c_[a, b], color=C[1], lw=2); ax.plot(*b, 'o', color=C[1], ms=7); robot(ax, *a, np.arctan2(3.1, 9.9), size=.4)
    ax.set_xlim(-.1, n + .1); ax.set_ylim(-.1, m + .1); ax.set_aspect('equal'); ax.axis('off')
    return png(fig)


def filter_steps(sets=(('Lab 13: Q = 4e-4, R = 2.5e-5', 1e-4, 4e-4, 2.5e-5), ('Lab 14: Q = 0.02, R = 0.073', 0.01, 0.02, 0.073)), n=8):
    """P22 before and after every update and the gain K22, first passes of both labs"""
    fig, axs = plt.subplots(2, 2, figsize=(8.6, 4.1), sharex=True)
    for k, (name, P, Q, R) in enumerate(sets):
        T, V, Kk = [0], [P], []
        for i in range(1, n + 1):
            Pm = P + Q; K = Pm / (Pm + R); P = (1 - K) * Pm
            T += [i - 0.12, i + 0.12]; V += [Pm, P]; Kk.append(K)
        a = axs[0, k]; a.plot(T, V, color=C[0], lw=1.6); a.plot(T[1::2], V[1::2], 'o', color=C[1], ms=5, label='after the prediction, P⁻')
        a.plot(T[2::2], V[2::2], 'o', color=C[2], ms=5, label='after the update, P'); a.set_title(name, fontsize=10); a.set_ylabel('P22 (rad²)'); a.set_ylim(0, max(V) * 1.45)
        a.legend(fontsize=8, frameon=False, loc='upper right', ncol=2)
        b = axs[1, k]; b.plot(range(1, n + 1), Kk, 'o-', color=C[0], lw=1.6, ms=5); b.set_ylim(0, 1.08); b.set_ylabel('K22'); b.set_xlabel('pass'); b.set_xticks(range(0, n + 1))
        b.annotate(f'{Kk[-1]:.3f}', (n, Kk[-1]), xytext=(0, -14), textcoords='offset points', ha='center', fontsize=9)
    for a in axs.flat:
        a.spines[['top', 'right']].set_visible(False); a.grid(alpha=.3)
    fig.tight_layout()
    return png(fig)


def gain_curve():
    """final gain K22 as a function of Q/R"""
    q = np.logspace(-4, 3, 300); f = lambda q: (lambda p: p / (1 + p))((q + np.sqrt(q * q + 4 * q)) / 2)
    fig, a = plt.subplots(figsize=(5.2, 2.7))
    a.semilogx(q, f(q), color=C[0], lw=2)
    for v, t, dy in ((16, 'Lab 13\nQ/R = 16, K = 0.94', -24), (0.02 / 0.073, 'Lab 14\nQ/R = 0.27, K = 0.40', -8)):
        a.plot(v, f(v), 'o', color=C[1], ms=7); a.annotate(t, (v, f(v)), xytext=(12, dy), textcoords='offset points', ha='left', va='center', fontsize=9)
    a.text(1.4e-4, .13, 'trust the encoders', fontsize=8.5, color=MUTED); a.text(900, .5, 'trust the gyro', fontsize=8.5, color=MUTED, ha='right')
    a.set_xlabel('Q / R'); a.set_ylabel('final K22'); a.set_ylim(0, 1.05); a.spines[['top', 'right']].set_visible(False); a.grid(alpha=.3)
    fig.tight_layout()
    return png(fig)
