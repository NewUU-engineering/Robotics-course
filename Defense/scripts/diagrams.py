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


if __name__ == '__main__':
    for f in (move_to_pose, pure_pursuit, lookahead_search, kalman_cycle):
        f()
    print('ok')


KIND = {'InitialNode': ('start', '#191919'), 'FinalNode': ('end', '#191919'), 'Function': ('Function', '#dcebfb'),
        'PreconditionalLoop': ('while', '#fdebb3'), 'Timer': ('Timer', '#fde0cc'), 'TrikRemoveFile': ('remove file', '#eceef1'),
        'TrikPrintText': ('screen', '#eceef1'), 'TrikWriteToFile': ('write file', '#eceef1'),
        'TrikV62ClearEncoder': ('clear enc.', '#eceef1'), 'TrikV6EnginesForward': ('motor', '#cdf1e5'),
        'IfBlock': ('if', '#fbd9e8'), 'FiBlock': ('end if', '#fbd9e8'), 'TrikV6EnginesStop': ('motors off', '#cdf1e5'),
        'TrikSystem': ('system', '#eceef1')}


def block_diagram(spec, highlight=(), routes=None, ports=None):
    """Schematic of a TRIK block program from its build spec (TRIK Studio positions, y down; right-angle links)."""
    routes = routes or {}
    ports = ports or {}
    blocks = {b['id']: b for b in spec['blocks'] if b['type'] != 'CommentBlock'}
    W, H, RC = 140, 78, 26
    fig, ax = plt.subplots(figsize=(13, 5.4))

    def port(b, k):
        x, y = b['x'], b['y']
        hw, hh = (RC, RC) if b['type'] in ('InitialNode', 'FinalNode') else (W / 2, H / 2)
        d = {0.5: (0, -1), 1.5: (1, 0), 2.5: (0, 1), 3.5: (-1, 0)}[k]
        return np.array([x + d[0] * hw, y + d[1] * hh], float), np.array(d, float)

    for b in blocks.values():
        kind, fc = KIND.get(b['type'], (b['type'], '#eee'))
        x, y = b['x'], -b['y']
        pr = b.get('props', {})
        sub = {'PreconditionalLoop': pr.get('Condition', ''), 'Timer': pr.get('Delay', '') + ' ms',
               'TrikV6EnginesForward': pr.get('Ports', '') + ' = ' + pr.get('Power', ''), 'IfBlock': pr.get('Condition', ''),
               'TrikWriteToFile': pr.get('Text', ''), 'TrikV62ClearEncoder': pr.get('Ports', ''),
               'TrikV6EnginesStop': pr.get('Mode', '')}.get(b['type'], '')
        if b['type'] in ('InitialNode', 'FinalNode'):
            ax.add_patch(Circle((x, y), RC, fc=fc, ec=INK, lw=1, zorder=3))
            ax.text(x, y - RC - 8, kind, ha='center', va='top', fontsize=7, zorder=4)
            continue
        hl = b['id'] in highlight
        ax.add_patch(matplotlib.patches.FancyBboxPatch((x - W / 2, y - H / 2), W, H, boxstyle='round,pad=0,rounding_size=9',
                                                       fc=fc, ec=C[1] if hl else '#8a8f98', lw=2.2 if hl else 0.9, zorder=3))
        ax.text(x, y + 17, b['id'], ha='center', va='center', fontsize=8, fontweight='bold', zorder=4)
        ax.text(x, y + 1, kind, ha='center', va='center', fontsize=5.8, color='#555', zorder=4)
        if sub:
            sub = sub if len(sub) <= 24 else sub[:23] + '…'
            ax.text(x, y - 18, sub, ha='center', va='center', fontsize=4.9, color='#222', zorder=4, family=MONO)

    for l in spec['links']:
        if isinstance(l, list):
            f, t, g, fp, tp = l[0], l[1], (l[2] if len(l) > 2 else ''), None, None
        else:
            f, t, g, fp, tp = l['from'], l['to'], l.get('guard', ''), l.get('fromPort'), l.get('toPort')
        if f not in blocks or t not in blocks:
            continue
        a, b = blocks[f], blocks[t]
        fp, tp = ports.get((f, t), (fp, tp))
        if fp is None:
            fp, tp = (1.5, 3.5) if abs(a['y'] - b['y']) < 1 else ((2.5, 0.5) if b['y'] > a['y'] else (0.5, 2.5))
        p, dp = port(a, fp); q, dq = port(b, tp)
        if (f, t) in routes:
            via = [np.array(w, float) for w in routes[(f, t)]]
            pts = [p] + via + ([] if routes.get((f, t, 'ends_on_box')) else [q])
        elif dp[0] == 0 and dq[0] == 0:
            if abs(p[0] - q[0]) < 1:
                pts = [p, q]
            else:
                lane = min(p[1], q[1]) - 30 if dp[1] < 0 and dq[1] < 0 else p[1] + 30 * dp[1]
                pts = [p, np.array([p[0], lane]), np.array([q[0], lane]), q]
        elif dp[0] == 0:
            pts = [p, np.array([p[0], q[1]]), q]
        elif dq[0] == 0:
            pts = [p, np.array([q[0], p[1]]), q]
        else:
            if abs(p[1] - q[1]) < 1:
                pts = [p, q]
            else:
                mx = (p[0] + q[0]) / 2
                pts = [p, np.array([mx, p[1]]), np.array([mx, q[1]]), q]
        P = np.array(pts); P[:, 1] *= -1
        ax.plot(P[:-1, 0].tolist() + [P[-1, 0]], P[:-1, 1].tolist() + [P[-1, 1]], color='#6b7280', lw=0.9, zorder=2)
        ax.annotate('', xy=P[-1], xytext=P[-1] - (P[-1] - P[-2]) / max(np.linalg.norm(P[-1] - P[-2]), 1) * 14,
                    arrowprops=dict(arrowstyle='-|>', color='#6b7280', lw=0.9, shrinkA=0, shrinkB=0), zorder=2)
        if g:
            m = (P[0] + P[1]) / 2
            vert = abs(P[1, 0] - P[0, 0]) < 1
            ax.text(m[0] + (5 if vert else 0), m[1] + (0 if vert else 6), g, fontsize=5.8, color=C[1], zorder=5,
                    ha='left' if vert else 'center', va='center' if vert else 'bottom')
    xs = [b['x'] for b in blocks.values()]; ys = [-b['y'] for b in blocks.values()]
    ax.set_xlim(min(xs) - 115, max(xs) + 90); ax.set_ylim(min(ys) - 60, max(ys) + 75)
    ax.set_aspect('equal'); ax.axis('off')
    return png(fig)


ROUTES = {('cal_tick', 'cal'): [(1020, 65), (885, 65), (885, 40)], ('cal_tick', 'cal', 'ends_on_box'): True,
          ('clr', 'loop'): [(1360, 70), (-100, 70), (-100, 300)]}
PORTS = {('cal_tick', 'cal'): (0.5, 2.5), ('clear', 'fi'): (0.5, 2.5), ('clr', 'loop'): (2.5, 3.5),
         ('tick', 'loop'): (0.5, 0.5), ('loop', 'stop'): (2.5, 3.5), ('inc', 'la'): (3.5, 0.5)}
