"""lab12_visual_explanation.pdf (the presentation) and Defense/lab12_defense_notes.pdf (speaker notes).

Figures come from the executed Lab 12 notebook; the worked filter step is taken from the baseline log.
"""
import importlib.util
import re
import sys

import numpy as np

import diagrams as dg
from common import C, INK, LAB12, MUTED, REPO, code, img, mat, nb_figures, page, png, render, table

plt = dg.plt
sys.path.insert(0, str(LAB12))
import kf_replay as KF  # noqa: E402

spec = importlib.util.spec_from_file_location('lab12_build', REPO / 'robot_runs_91' / 'lab12_build.py')
P12 = importlib.util.module_from_spec(spec); spec.loader.exec_module(P12)
spec = importlib.util.spec_from_file_location('lab12_minimal', REPO / 'robot_runs_91' / 'lab12_minimal.py')
MIN = importlib.util.module_from_spec(spec); spec.loader.exec_module(MIN)
NB = LAB12 / 'Lab12_kalman_filter.ipynb'
FOOT = 'Lab 12 · Extended Kalman filter · digits 9 1'

CSS12 = """
body { font-size: 11pt; line-height: 1.42; }
.lead { font-size: 12.5pt; } h3 { font-size: 12pt; } h4 { font-size: 11.2pt; }
table.t { font-size: 10pt; } table.t th { font-size: 9.2pt; text-transform: none; letter-spacing: 0; }
table.t td.r { white-space: nowrap; } .nb { white-space: nowrap; }
.grid { align-items: start; } .g21 { grid-template-columns: 1.9fr 1fr; } table.t td { padding: 4px 6px; }
.small { font-size: 10pt; } .formula { font-size: 12pt; } .formula .lbl { font-size: 9pt; }
code, .mono { font-size: 9.8pt; } pre.code { font-size: 8.8pt; } .cap { font-size: 9pt; }
.ph h2 { font-size: 19pt; } .step .box { height: 74px; } .step .box span { font-size: 8.6pt; } .step .cap { font-size: 9pt; }
.tile .k, .tile .s { font-size: 9pt; } .mat td { font-size: 11pt; } .qa .q { font-size: 11.5pt; } .qa { margin-bottom: 10px; }
.page { padding-top: 10mm; } .foot { font-size: 8pt; }
.msg { font-size: 12.5pt; font-weight: 650; margin: 0 0 8px 0; }
"""


def field():
    """Marker grid, both digits and the numbered route."""
    fig, ax = plt.subplots(figsize=(7.4, 6.4))
    for a, b in KF.digit_segments():
        ax.plot([a[0], b[0]], [a[1], b[1]], color='#e3e6ea', lw=17, solid_capstyle='round', zorder=0)
    pts = KF.route()
    for i, (p, q) in enumerate(zip(pts[:-1], pts[1:])):
        ax.annotate('', xy=p + .95 * (q - p), xytext=p + .05 * (q - p), arrowprops=dict(arrowstyle='-|>', color=C[0], lw=2))
        m = p + .5 * (q - p)
        ax.text(*m, str(i + 1), ha='center', va='center', fontsize=11, color='white', fontweight='bold',
                bbox=dict(boxstyle='circle,pad=.28', fc=C[0], ec='white', lw=1.5), zorder=5)
    for cell in (0, 1):
        for n, (nx, ny) in enumerate(zip(KF.NODES_X, KF.NODES_Y)):
            x, y = nx * .5 + cell * .7, ny * .5
            ax.plot(x, y, 's', color=INK, ms=8, zorder=4)
            left = nx == 0 and cell == 0
            ax.text(x + (-.035 if left else .035), y + .04, 'ABCDEF'[n] + ('' if cell == 0 else '2'), ha='right' if left else 'left', fontsize=12, fontweight='bold')
    ax.plot(0, 0, 'o', ms=17, mfc='none', mec=C[1], mew=3, zorder=6)
    ax.text(.02, -.1, 'start: axle on A, facing B', color=INK, fontsize=10.5, ha='left')
    ax.text(1.2, 1.09, 'finish', fontsize=10.5, ha='center')
    ax.annotate('pause for T4', xy=(-.015, 1.02), xytext=(-.02, 1.13), fontsize=10.5, ha='center', arrowprops=dict(arrowstyle='-', color=MUTED))
    ax.set_xlim(-.17, 1.36); ax.set_ylim(-.16, 1.2); ax.set_aspect('equal'); ax.set_xlabel('x (m), ahead'); ax.set_ylabel('y (m), left')
    return png(fig)


def real_step(t_want=10.0):
    """One real pass of the filter, taken from baseline 1."""
    m, d = KF.load(LAB12 / 'kf_base1.txt'); o = KF.replay(m, d)
    i = int(np.argmin(np.abs(o['t'] - t_want)))
    rw, B = m['r'], m['B']
    dl, dr = ((d[k][i] - d[k][i - 1]) * np.pi / 180 * rw for k in ('theta_l', 'theta_r'))
    dth = (dr - dl) / B; th0 = o['course'][i - 1]; thp = th0 + dth
    R = m['N2'] * o['t'][i] + m['SB2'] * o['t'][i] ** 2; Pm = o['S'][i] - R
    assert abs(KF.wrap(o['z'][i] - thp) - o['innov'][i]) < 1e-9 and abs(Pm / o['S'][i] - o['K'][i]) < 1e-9
    g = np.degrees
    return dict(t=o['t'][i], dl=1000 * dl, dr=1000 * dr, dth=g(dth), th0=g(th0), thp=g(thp), z=g(o['z'][i]), nu=g(o['innov'][i]),
                P0=o['P22'][i - 1], Q=m['k2'] * (abs(dr) + abs(dl)) / B ** 2, Pm=Pm, R=R, S=o['S'][i], K=o['K'][i], th=g(o['course'][i]),
                P=o['P22'][i], bound=2 * g(np.sqrt(o['S'][i])))


def tidy(doc):
    """Outside tags and code: subscripts, and no line break inside 5e-7 or between a number and its unit."""
    out = []
    for x in re.split(r'(<pre.*?</pre>|<code>.*?</code>|<[^>]+>)', doc, flags=re.S):
        if not x.startswith('<'):
            x = re.sub(r'(d|σ)_(sθ|[rlbθ])', r'\1<sub>\2</sub>', x)
            x = re.sub(r'(\d(?:\.\d)?e-\d+)', r'<span class="nb">\1</span>', x)
            x = re.sub(r'(\d) (%|°/min|°/s|cm|mm|ms|m|s|rad)(?![A-Za-z])', '\\1\u00a0\\2', x)
        out.append(x)
    return ''.join(out)


def sci(v):
    m, e = f'{v:.2e}'.split('e')
    return f'{m}·10<sup>−{abs(int(e))}</sup>'


def marked(new, old):
    """Code with the lines that are not in the original highlighted."""
    import html
    old = [l.strip() for l in old.splitlines()]
    out = []
    for l in new.splitlines():
        t = html.escape(l) or ' '
        out.append(t if l.strip() in old else f'<span style="display:block;background:#fde3d3;margin:0 -8px;padding:0 8px">{t}</span>')
    body = ''.join(o if o.startswith('<span') else o + '\n' for o in out)
    return f'<pre style="background:#f5f6fa;color:#191919;border:1px solid #e3e6ee;border-radius:7px;padding:8px;font:8.6pt/1.42 Consolas,monospace;white-space:pre-wrap;margin:0">{body}</pre>'


def program_diagram():
    """The professor's diagram at its original positions, coloured by what was done to each block."""
    from matplotlib.patches import FancyBboxPatch
    s, o = MIN.spec(MIN.REAL, MIN.BASE), {b['id']: b for b in MIN.original()['blocks']}
    name = dict(initialnode1='start', trikv62clearencoder1='clear\nencoders', trikremovefile1='remove\nold log', function9='filter\nsettings',
                function1='start\nvalues', preconditionalloop2='loop\ni < 9', preconditionalloop1='loop to\npoint i',
                function6='gyro\nangle', function2='odo-\nmetry', function7='Kalman\nfilter', function5='distance,\nangle',
                function4='control', trikv6enginesforward1='motor\nM3', trikv6enginesforward2='motor\nM4', timer1='timer\n5 ms',
                function3='next\npoint', trikwritetofile1='write\nlog', finalnode1='end', cal='loop\n2 s', cal_sum='sum of\ngyro',
                cal_timer='timer\n10 ms', stop='motors\noff')
    col = dict(same=('#eceef2', '#8a93a3'), edit=('#fde3d3', '#f47230'), new=('#d3f2e8', '#00a884'), moved=('#dbe8fb', '#257de0'))
    pos, fig, ax = {}, *plt.subplots(figsize=(13, 6.1))
    for b in s['blocks']:
        if b['type'] == 'CommentBlock':
            continue
        i = b['id']; x, y = b['x'], -b['y'] * .86
        x += 12 * (i == 'function2') + 37 * (i == 'function7') + 12 * (i == 'function5')     # even spacing in the drawing
        pos[i] = (x, y)
        k = 'new' if i not in o else 'edit' if o[i]['props'] != b['props'] else 'moved' if (o[i]['x'], o[i]['y']) != (b['x'], b['y']) else 'same'
        f, e = col[k]
        ax.add_patch(FancyBboxPatch((x - 36, y - 27), 72, 54, boxstyle='round,pad=0,rounding_size=7', fc=f, ec=e, lw=1.6, zorder=3))
        ax.text(x, y, name[i], ha='center', va='center', fontsize=9.5, zorder=4, linespacing=1.05)
    for l in s['links']:
        a, b = (l[0], l[1]) if isinstance(l, list) else (l['from'], l['to'])
        if a not in pos or b not in pos:
            continue
        (x0, y0), (x1, y1) = pos[a], pos[b]
        ar = dict(arrowstyle='-|>', color='#5b6472', lw=1.2, shrinkA=0, shrinkB=0)
        if abs(x0 - x1) < 2 or abs(y0 - y1) < 2:
            sx, sy = np.sign(x1 - x0) * (abs(x1 - x0) >= 2), np.sign(y1 - y0) * (abs(y1 - y0) >= 2)
            ax.annotate('', (x1 - 36 * sx, y1 - 27 * sy), (x0 + 36 * sx, y0 + 27 * sy), arrowprops=ar, zorder=2)
        else:                                             # one corner
            if b == 'function1':   P = [(x0, y0 - 27), (x0, y1), (x1 - 36, y1)]
            elif a == 'timer1':    P = [(x0 - 36, y0), (x1, y0), (x1, y1 + 27)]
            elif a == 'cal_timer': P = [(x0 + 36, y0), (x1, y0), (x1, y1 + 27)]
            elif b == 'timer1':    P = [(x0, y0 + 27), (x0, y1), (x1 + 36, y1)]
            else:                  P = [(x0 - 36, y0), (x1 + 62, y0), (x1 + 62, y1 - 12), (x1 + 36, y1 - 12)]
            ax.plot(*zip(*P[:-1]), color='#5b6472', lw=1.2, zorder=1)
            ax.annotate('', P[-1], P[-2], arrowprops=ar, zorder=2)
    for n, (k, t) in enumerate([('same', 'original'), ('edit', 'edited'), ('new', 'new'), ('moved', 'moved')]):
        ax.add_patch(FancyBboxPatch((420 + n * 110, 12), 20, 14, boxstyle='round,pad=0,rounding_size=3', fc=col[k][0], ec=col[k][1], lw=1.4))
        ax.text(446 + n * 110, 19, t, va='center', fontsize=10.5)
    ax.set_xlim(-420, 870); ax.set_ylim(-575, 55); ax.set_aspect('equal'); ax.axis('off')
    return png(fig)


def build(out_pdf, work=None):
    F = {k: nb_figures(NB, mk) for k, mk in dict(
        cal='The same z, zoomed in', route="title=f'Baseline, run {nm[-1]}', truth", filt='# baseline filter: innovation', t1='T1: a 10° wrong start heading',
        t2='T2N = [', t2i='# T2 innovations', t3='T3: biased gyro, three values', t4='def pause(nm)', t4p='# T4 paths', t5='T5: heading error',
        ends='# end points: robot').items()}
    pages, n = [], [0]

    def add(num, title, tag, body):
        n[0] += 1
        pages.append(page(num, title, tag, body, FOOT if n[0] > 1 else 'dilyorm · 12_Kalman_filtering/Lab12', n[0]))

    def note(col, head, txt, cls='small'):
        return f'<div class="note {col} {cls}"><h4>{head}</h4>{txt}</div>'

    # ------------------------------------------------------------------ cover
    add(None, '', '', f'''
<div class="eyebrow">CS413 Robotics · Lab 12 · TRIK robot</div>
<h1>Extended Kalman filter: odometry + gyroscope</h1>
<p class="lead">The robot draws the last two digits of my ID, <b>9</b> and <b>1</b>, on a marker grid and finds its own pose on the way.
The wheel encoders predict the motion, the gyroscope corrects the heading. Then I break the filter's assumptions on purpose.</p>
<div class="steps">
 <div class="step"><div class="box"><b>2 s</b><span>standing still:<br>gyro bias b0</span></div><div class="cap">1 · Calibrate</div></div>
 <div class="arrow">→</div>
 <div class="step"><div class="box"><b>predict</b><span>encoders move x, y, θ<br>P22 grows by Q</span></div><div class="cap">2 · Odometry</div></div>
 <div class="arrow">→</div>
 <div class="step"><div class="box"><b>update</b><span>compare θ with gyro z<br>K = P22 / (P22 + R)</span></div><div class="cap">3 · Gyro</div></div>
 <div class="arrow">→</div>
 <div class="step"><div class="box"><b>steer</b><span>to the next marker,<br>using the estimate</span></div><div class="cap">4 · Control</div></div>
 <div class="arrow">→</div>
 <div class="step dark"><div class="box"><b>check</b><span>tape measure and<br>innovations in ±2√S</span></div><div class="cap">5 · Judge it</div></div>
</div>
<div class="grid g3">
 {note('blue', 'Question', 'How do Q, R and P0 decide whom the filter believes, and what happens when they do not match reality?', '')}
 {note('orange', 'Method', 'Two baseline drives, three drives with a wrong wheel radius (T2), two drives with a hand turn (T4). T1, T3 and T5 are replayed on the logs.', '')}
 {note('green', 'Answer in short', 'With the right Q the filter is consistent. With a too small Q it is wrong <b>and sure of itself</b>: after a hand turn the robot missed the target by 20 cm and believed it was there.', '')}
</div>
<h3>Result at a glance (real robot, 7 drives)</h3>
<div class="tiles">
 <div class="tile"><div class="k">baseline: innovations inside ±2√S</div><div class="v" style="color:{C[0]}">98 %</div><div class="s">about 95 % expected</div></div>
 <div class="tile"><div class="k">T2, k2 = 5e-7: inside ±2√S</div><div class="v" style="color:{C[1]}">0.9 %</div><div class="s">96 % with k2 = 5e-5</div></div>
 <div class="tile"><div class="k">T4, k2 = 5e-7: estimate to tape</div><div class="v" style="color:{C[1]}">17.7 cm</div><div class="s">hand turn of 51° rejected as noise</div></div>
 <div class="tile"><div class="k">T4, constant q: estimate to tape</div><div class="v" style="color:{C[0]}">2.7 cm</div><div class="s">hand turn of 37° followed at once</div></div>
</div>''')

    # ------------------------------------------------------------------ 1 task
    add(1, 'The task', 'field, route and runs', f'''
<div class="grid g2"><div>{img(field())}</div><div>
<p>Two digit cells of 0.5 × 1.0 m with a 0.2 m gap. The route has 9 straight legs and is 4.8 m long:
<b>9</b> is legs 1–6, leg 7 is the transit, <b>1</b> is legs 8–9.</p>
{table(['Run', 'What is different'], [
 ['calibration check', 'motors off, robot still for 60 s'],
 ['baseline 1 and 2', 'Q, R and P0 from the assignment'],
 ['T2: wrong motion model', 'right wheel radius 5 % too large, <code>k2</code> = 5e-7, 5e-5, 5e-3'],
 ['T4: sudden manoeuvre', '5 s stop at E, I turn the robot by hand; <code>k2</code> = 5e-7 against constant <code>q</code> = 4e-4'],
 ['T1, T3, T5', 'replayed offline on the baseline logs']])}
{note('blue', 'How each drive is judged', '<b>Tape:</b> distance from A to the axle midpoint after the drive. <b>Log:</b> share of innovations inside ±2√S, the lag behind the gyro, P22 and K.')}
{note('gray', 'Replay', 'The log holds the raw encoders and gyro. <code>kf_replay.py</code> runs the same filter on them and matches the robot to 1e-13, so other settings can be tried without driving again.')}
</div></div>''')

    # ------------------------------------------------------------------ 2 why
    add(2, 'Why two sensors?', 'each one fails in its own way', f'''
<p class="msg">Encoders are precise over a short time but slip. The gyro sees every rotation but drifts with time.</p>
{img(F['filt'][1], 'width:100%')}
<p class="cap">Heading difference to the gyro in the two baseline drives. Blue: odometry alone. Black: the Kalman filter.</p>
<div class="grid g2" style="margin-top:8px"><div>
{table(['', 'Encoders (odometry)', 'Gyroscope'], [
 ['gives', 'distance and rotation', 'rotation only'],
 ['error source', 'wheel slip, wrong r or B', 'bias, scale factor'],
 ['error grows with', 'wheel travel', 'time'],
 ['blind to', 'being lifted or turned by hand', 'any movement in x, y'],
 ['role in the filter', 'prediction, noise <b>Q</b>', 'measurement, noise <b>R</b>']])}
</div><div>
{note('yellow', 'What the plot shows', 'In run 1 the wheels slipped: odometry ends about 10° away from the gyro, with a peak of 11.9°. In run 2 the peak is 4.5°. The filter stays within 1.9° and 1.6° of the gyro.')}
{note('blue', 'The idea of the filter', 'Do not choose one sensor. Keep a variance for each, and weight them by it at every step.')}
</div></div>''')

    # ------------------------------------------------------------------ 3 equations
    add(3, 'The filter', 'state, prediction, update', f'''
<div class="grid g2"><div>
<div class="formula left"><span class="lbl">state and measurement</span>x = [x, y, θ]ᵀ &nbsp;&nbsp; z = Σ (ω − b0)·Δt &nbsp;&nbsp; H = [0 0 1]</div>
<div class="formula left"><span class="lbl">encoders → motion of this step</span>Δs = (d_r + d_l) / 2 &nbsp;&nbsp;&nbsp; Δθ = (d_r − d_l) / B</div>
<div class="formula left"><span class="lbl">1 · predict</span>x⁻ = x + Δs·cos θ, &nbsp; y⁻ = y + Δs·sin θ, &nbsp; θ⁻ = θ + Δθ<br>P⁻ = F·P·Fᵀ + Q,
&nbsp; F = {mat([['1', '0', '−Δs·sin θ'], ['0', '1', 'Δs·cos θ'], ['0', '0', '1']])}</div>
<div class="formula left"><span class="lbl">2 · update</span>ν = wrap(z − θ⁻) &nbsp;&nbsp; S = P22⁻ + R &nbsp;&nbsp; K = [P02⁻, P12⁻, P22⁻]ᵀ / S<br>x = x⁻ + K·ν &nbsp;&nbsp;&nbsp; P = (I − K·H)·P⁻</div>
{note('blue', 'Why "extended"', 'cos θ and sin θ make the motion nonlinear. F is the motion model linearised at the current heading.')}
</div><div>
{img(dg.kalman_cycle())}
{note('green', 'K decides whom to believe', 'For the heading K = P22⁻ / (P22⁻ + R). K near 1: follow the gyro. K near 0: stay with the encoders. In the picture the gyro is the better sensor, so the result lies close to it and is narrower than both.')}
{note('orange', 'Only one column of P', 'The gyro measures θ only (H = [0 0 1]), so the update needs just P02, P12 and P22. P02 and P12 also let a heading correction repair x and y.')}
</div></div>''')

    # ------------------------------------------------------------------ 4 Q R P0
    s = real_step(); assert s['dth'] < 0
    add(4, 'Q, R and P0', 'the three numbers that set the trust', f'''
{table(['', 'Meaning', 'Baseline value', 'Where it comes from'], [
 ['<b>Q</b>', 'how much the encoders can be wrong in this step', 'k²·(|d_r| + |d_l|) / B², &nbsp; k² = 5e-5 m', 'wheel slip: 7 mm of random error per wheel and metre; zero when the wheels stand still'],
 ['<b>R</b>', 'how much the gyro heading can be wrong', 'N²·t + σ_b²·t², &nbsp; N² = 3e-8, σ_b² = 7.6e-7', 'rate noise and a bias of 0.05 °/s left after calibration; the integrated error grows with time'],
 ['<b>P0</b>', 'how well the start heading is known', 'P22 = 3e-4 rad² (σ ≈ 1°)', 'the robot is aimed at B by eye']])}
<h3>One real step: baseline 1, t = {s['t']:.2f} s</h3>
<div class="grid g3">
 <div class="card"><h4>Predict (encoders)</h4><p>Left wheel {s['dl']:.2f} mm, right wheel {s['dr']:.2f} mm.</p><p>Δθ = −{abs(s['dth']):.2f}°, so θ⁻ = {s['th0']:.2f}° − {abs(s['dth']):.2f}° = <b>{s['thp']:.2f}°</b></p>
 <p>P22⁻ = {sci(s['P0'])} + Q, Q = {sci(s['Q'])}<br>= <b>{sci(s['Pm'])}</b> rad²</p></div>
 <div class="card"><h4>Compare (gyro)</h4><p>Gyro heading z = <b>{s['z']:.2f}°</b></p><p>Innovation ν = z − θ⁻ = <b>{s['nu']:+.2f}°</b></p>
 <p>R = {sci(s['R'])}, S = P22⁻ + R = {sci(s['S'])} rad². The bound is ±2√S = ±{s['bound']:.2f}°, so ν is {'inside' if abs(s['nu']) <= s['bound'] else 'outside'}.</p></div>
 <div class="card"><h4>Update</h4><p>K = P22⁻ / S = <b>{s['K']:.2f}</b></p><p>θ = {s['thp']:.2f}° + {s['K']:.2f} · ({s['nu']:+.2f}°) = <b>{s['th']:.2f}°</b></p>
 <p>P22 = (1 − K)·P22⁻ = <b>{sci(s['P'])}</b> rad²: the filter is more certain than before the update.</p></div>
</div>
<div style="margin-top:10px">{note('yellow', 'How to check the choice', 'If Q and R are right, about 95 % of the innovations satisfy |ν| ≤ 2√S. Far fewer inside: the filter is overconfident. Always 100 % inside: it is too cautious. This check needs no tape measure.')}</div>''')

    # ------------------------------------------------------------------ 5 program
    add(5, 'The program: small edits to the original', 'Trajectory_Kalman_filter_91.qrs', f'''
{img(program_diagram())}
<div class="grid g3" style="margin-top:6px">
 {note('green', 'New: 4 blocks', 'Three blocks average the gyro for 2 s at rest. One block stops the motors at the end.')}
 {note('orange', 'Edited', 'Only lines inside the block. The steering law and the block order are the original ones.')}
 {note('blue', 'Moved', 'The log is written once after the drive. A write inside the loop once blocked it for 2.1 s.')}
</div>''')

    # ------------------------------------------------------------------ 6 code
    new_code = {b['id']: b['props'].get('Body', '') for b in MIN.spec(MIN.REAL, MIN.BASE)['blocks']}
    old_code = {b['id']: b['props'].get('Body', '') for b in MIN.original()['blocks']}
    add(6, 'What changed in the code', 'orange = new or edited line', f'''
<div class="grid g2"><div><h3 style="margin-top:0">Kalman filter block</h3>{marked(new_code['function7'], old_code['function7'])}</div>
<div><h3 style="margin-top:0">Filter settings block</h3>{marked(new_code['function9'], old_code['function9'])}
{table(['Other edits', 'Why'], [
 ['inner loop: only <code>distance &gt; threshold</code>', 'the angle test ended every straight leg at once'],
 ['<code>X_ref, Y_ref</code>: 9 points', 'digits 9 and 1'],
 ['<code>gyro = gyroscope[2] - bias</code>', 'calibration'],
 ['<code>r_r</code> for the right wheel', 'T2 changes one number'],
 ['<code>go * control</code>', '5 s stop for T4']])}
</div></div>
{note('gray', 'Same filter as in the recorded drives', 'The drives in this document were recorded with my first, longer program. Fed with those seven logs, this program gives the same x, y, θ, P22 and ν at every step (difference below 1e-13). It has been tested in simulation.')}''')

    # ------------------------------------------------------------------ 7 calibration
    add(7, 'Check before driving', 'calibration and loop time', f'''
<p class="msg">Standing still for 60 s, the gyro heading moved by at most 0.08°.</p>
{img(F['cal'][0])}
<div class="grid g2" style="margin-top:8px"><div>
{table(['Quantity', 'Value'], [
 ['gyro bias b0 (mean of 2 s)', '0.178 °/s'], ['noise of one reading', '0.050 °/s'], ['drift after removing b0', '−0.03 °/min'],
 ['bound ±2·sqrt(R) after 60 s', '±6.0°'], ['loop period, median', '59–61 ms'], ['longest loop in the 7 drives', '139 ms']], right=(1,))}
</div><div>
{note('green', 'Passed', 'The bias is measured again before every drive. It changed between 0.11 and 0.18 °/s during the session, which is why a fixed value would not do.')}
{note('yellow', 'The R(t) of the assignment is cautious', 'This gyro is far better than R(t) assumes. The filter therefore gives the gyro less weight late in the drive than it deserves. It is safe, not optimal.')}
</div></div>''')

    # ------------------------------------------------------------------ 8 baseline paths
    add(8, 'Baseline: the two drives', 'Q, R and P0 from the assignment', f'''
<div class="grid g21"><div>{img(F['route'][0])}
<p class="cap">Grey: digits and markers. The orange gyro path lies under the black one. Star: end point measured with the tape.</p>
<div class="grid g2">{note('green', 'Works', 'Both digits are complete. The robot passes every marker within about 3 cm in its own estimate, and the filter is consistent.')}
{note('gray', 'Numbers to compare', 'Tape against estimate says how good the filter is. Tape against target also contains the steering.')}</div></div><div>
{table(['', 'Run 1', 'Run 2'], [
 ['end, filter (cm)', '123.9, 101.7', '121.4, 103.3'], ['end, tape (cm)', '120, 107', '116, 106'], ['<b>filter to tape</b>', '<b>6.6 cm</b>', '<b>6.1 cm</b>'],
 ['tape to target F', '7.0 cm', '7.2 cm'], ['odometry to tape', '9.5 cm', '2.7 cm'], ['largest odometry error in heading', '11.9°', '4.5°'],
 ['innovations inside ±2√S', '98.2 %', '98.1 %'], ['driving time', '27.5 s', '26.9 s']], right=(1, 2))}
{note('orange', 'What these two runs do not prove', 'In run 2 odometry alone ended closer to the tape than the filter. Both real end points lie 2° to the left of the estimate, most likely because the robot was not aimed exactly at B. No filter can see that.')}
</div></div>''')

    # ------------------------------------------------------------------ 9 inside
    add(9, 'Baseline: inside the filter', 'innovation, variance and gain of run 1', f'''
<div class="grid g32"><div>{img(F['filt'][0])}</div><div>
{note('blue', 'Innovation', 'Gyro minus prediction. It stays around zero and 98.2 % lies inside the band, so Q and R fit the real errors.')}
{note('gray', 'P22, the heading variance', 'The start value of 3e-4 rad² is gone after the first update, because R is almost 0 there. Then P22 grows slowly: Q adds with every metre and R with every second.')}
{note('green', 'Gain K', 'At the start R is almost 0, so K = 1: the gyro is simply believed. K falls to 0.78 at 5 s, 0.52 at 10 s and 0.32 at 20 s. The last drop to 0.06 is the stop: no wheel travel, no new Q.')}
{note('yellow', 'The dip at 23 s', 'The wheels slip in the turn at B2. Odometry is suddenly wrong, ν reaches −2.5° and the filter takes about 1 s to pull the heading back.')}
</div></div>''')

    # ------------------------------------------------------------------ 10 T2 paths
    add(10, 'T2: wrong wheel radius', 'RF = 1.05, three values of k2', f'''
<p class="msg">The program believes the right wheel is 5 % larger than it is. On every straight the odometry reports a left turn of 15° per metre.</p>
{img(F['t2'][0])}
<div class="grid g32" style="margin-top:4px"><div>
{table(['k2', 'inside ±2√S', 'largest lag', 'mean lag', 'mean K', 'odometry error', 'filter to tape'], [
 ['5e-7', '<b>0.9 %</b>', '<b>9.0°</b>', '4.0°', '0.10', '95°', '9.4 cm'], ['5e-5', '96.3 %', '1.7°', '0.4°', '0.45', '90°', '9.7 cm (uncertain)'],
 ['5e-3', '100 %', '0.2°', '0.0°', '0.94', '84°', '8.7 cm']], right=(1, 2, 3, 4, 5, 6))}
</div><div>{note('orange', 'Read this first', 'Lag is the filter heading minus the gyro heading. The tape does not separate the three runs: the start aim matters as much as the effect. The log does.')}</div></div>''')

    # ------------------------------------------------------------------ 11 T2 innovations
    add(11, 'T2: the innovations tell the story', 'same scale in all three panels', f'''
<div class="grid g32"><div>{img(F['t2i'][0])}</div><div>
{note('orange', 'k2 = 5e-7: overconfident', 'Q says the encoders are nearly perfect. The innovation leaves the band right after the start and does not come back. The filter lags 4° on average and does not know it.')}
{note('green', 'k2 = 5e-5: about right', 'The innovation is noise around zero with 96 % inside. The wrong radius is still there, but the gyro corrects it at every step.')}
{note('blue', 'k2 = 5e-3: too cautious', 'No lag, but the band is far wider than the innovations (100 % inside). The odometry is practically ignored.')}
{note('gray', 'Different from the expected result', 'The assignment expects a noisier heading at 5e-3. I do not see it: the jitter is 0.53° per step, against 0.62° in the other two. This gyro is very quiet.')}
</div></div>''')

    # ------------------------------------------------------------------ 12 T4 time
    add(12, 'T4: turned by hand', '5-second stop at E, yellow in the plots', f'''
<div class="grid g32"><div>{img(F['t4'][0])}</div><div>
<p>The robot stands at E. I turn it to its left and let go. The gyro sees the turn, the encoders do not.</p>
{table(['', 'k2 = 5e-7', 'q = 4e-4'], [
 ['hand turn (from the log)', '51°', '37°'], ['mean K in the stop', '0.02', '0.77'], ['inside ±2√S in the stop', '<b>1 %</b>', '<b>91 %</b>'],
 ['largest heading error', '44°', '1.0°'], ['error when it drives on', '<b>25°</b>', '<b>0°</b>'], ['error below 2° for good', 'after 22 s', 'at once']], right=(1, 2))}
{note('orange', 'Small travel-scaled Q', 'No wheel travel, so Q = 0 and K falls to almost 0. The filter takes 51° of real rotation for gyro noise.')}
{note('green', 'Constant q', 'P22 grows also at rest, K stays high, and the heading follows within one or two steps.')}
</div></div>''')

    # ------------------------------------------------------------------ 13 T4 paths
    add(13, 'T4: what the robot believed and where it was', 'the strongest result of the lab', f'''
<div class="grid g21"><div>{img(F['t4p'][0])}
<p class="cap">Black: the robot's own estimate. Orange: gyro heading with wheel distance. Star: tape.</p>
<h3>Is it only because the turns were different? No: the same 51° log, replayed with other Q</h3>
{table(['Q', 'error when it drives on', 'end to tape'], [
 ['k2 = 5e-7 (as driven)', '24.9°', '17.7 cm'], ['k2 = 5e-5 (baseline)', '12.2°', '5.5 cm'], ['constant q = 4e-4', '0.0°', '3.8 cm'], ['k2 = 5e-5 plus q0·Δt (question 3)', '0.0°', '3.8 cm']], right=(1, 2), hl=(0,))}
</div><div>
<p class="msg">Left: it believed it was 2.6 cm from F. The tape says 20 cm.</p>
{table(['T4', 'k2 = 5e-7', 'q = 4e-4'], [
 ['end, filter (cm)', '120.0, 102.6', '122.1, 102.3'], ['end, tape (cm)', '123, 120', '120, 104'], ['<b>filter to tape</b>', '<b>17.7 cm</b>', '<b>2.7 cm</b>'], ['gyro path to tape', '3.8 cm', '2.7 cm']], right=(1, 2))}
{note('orange', 'What happened on the left', 'The robot steered by a heading that was 25° wrong. It drew the rest of the 9 rotated and shifted, while its own estimated path looks perfect. Only the innovations show the fault.')}
{note('blue', 'How I know the real path', 'The orange path uses the gyro heading directly. It ends 3.8 cm from the tape, so it is close to the truth.')}
</div></div>''')

    # ------------------------------------------------------------------ 14 T1 T3
    add(14, 'T1 and T3, replayed on baseline 1', 'wrong start heading, biased gyro', f'''
<div class="grid g2"><div>
<h3 style="margin-top:0">T1: the robot is told it starts at 10° instead of 0°</h3>
{img(F['t1'][0])}
{table(['P22 at the start', 'first K', 'error below 1°', 'position error left'], [['3e-2 (honest: σ ≈ 10°)', '0.98', 'after 1 step', '0.0 cm'], ['1e-6 (overconfident)', '0.001', 'after 14 steps, 1.1 s', '1.3 cm']], right=(1, 2, 3))}
{note('blue', 'Meaning', 'P0 is how sure the filter is about the start. If it is too small, the filter defends a wrong start. It recovers here only because the wheels turn and Q raises P22.')}
</div><div>
<h3 style="margin-top:0">T3: the gyro has a constant bias</h3>
{img(F['t3'][0])}
{table(['R', 'drift', 'error at the end', 'inside ±2√S'], [['2.5e-5', '40 °/min', '18.7°', '98 %'], ['7e-4', '40 °/min', '18.5°', '100 %'], ['growing R(t)', '40 °/min', '18.5°', '98 %']], right=(1, 2, 3))}
{note('orange', 'Meaning', 'All three R give the same drift, and the innovations look fine. The filter treats the gyro as the truth in the long run, so it cannot notice a bias.')}
{note('gray', 'Why 40 and not 30 °/min', 'With calibration off, the bias this gyro already has (0.17 °/s) is added to the 0.5 °/s. Without it the drift is 30 °/min, as the assignment says.')}
</div></div>''')

    # ------------------------------------------------------------------ 15 T5
    add(15, 'T5: no gyro for 20 seconds', 'replayed on the baseline', f'''
<p class="msg">Without updates the filter only predicts. The error grows, but the filter knows that it grows.</p>
{img(F['t5'][0])}
<div class="grid g2" style="margin-top:8px"><div>
{table(['', 'Run 1', 'Run 2'], [['heading σ before → after the gap', '0.2° → 6.2°', '0.2° → 6.2°'], ['real heading error at the end of the gap', '9.5°', '1.9°'], ['first K after the gap', '0.96', '0.96'],
 ['heading error after the first update', '0.3°', '0.1°'], ['shift of the end point', '5.5 cm', '0.8 cm']], right=(1, 2))}
</div><div>
{note('green', 'Honest uncertainty', 'In both runs the error stays inside ±2σ. P22 grows with Q, so the first gyro reading after the gap gets K = 0.96 and repairs the heading in one step.')}
{note('yellow', 'What does not come back', 'The position error collected during the gap is repaired only partly, through P02 and P12. Nothing in this robot measures x and y directly.')}
</div></div>''')

    # ------------------------------------------------------------------ 16 tape
    add(16, 'What the tape can and cannot tell', 'all seven drives', f'''
<div class="grid g2"><div>{img(F['ends'][0])}
{note('gray', 'Better next time', 'Aim along a tape strip from A to B, measure the end heading, and drive every setting three times.')}</div><div>
{table(['Drive', 'filter to tape', 'rotation that explains it', 'left over'], [
 ['baseline 1', '6.6 cm', '2.3° left', '0.5 cm'], ['baseline 2', '6.1 cm', '2.0° left', '−2.3 cm'], ['T2, 5e-7', '9.4 cm', '3.3° left', '−1.4 cm'],
 ['T2, 5e-5 (uncertain)', '9.7 cm', '3.1° left', '−4.9 cm'], ['T2, 5e-3', '8.7 cm', '3.1° left', '0.9 cm'], ['T4, k2 = 5e-7', '17.7 cm', 'no: lost heading', ''], ['T4, q = 4e-4', '2.7 cm', '1.0° left', '−0.6 cm']], right=(1, 2, 3), hl=(5,))}
{note('blue', 'A common offset', 'Every drive ends to the left of its estimate. Turning the whole path by 1–3° about A explains most of the gap. The robot is aimed by eye, and 1° is 2.7 cm at the end point. A small gyro scale error would look the same.')}
{note('orange', 'Limits', 'One drive per setting, one tape reading per drive, no end heading. One reading (T2, 5e-5) is uncertain and no conclusion uses it.')}
</div></div>''')

    # ------------------------------------------------------------------ 17, 18 questions
    qa = lambda cls, q, a: f'<div class="qa {cls}"><div class="q">{q}</div>{a}</div>'
    add(17, 'Answers to the questions', '1 to 3', f'''
{qa('', '1 · T2 and T2b: a larger q removed the lag. Why is recalibrating the wheel radius still better?',
    'A larger q only tells the filter to ignore its model. The heading then follows the gyro, but every Δs is still 2.5 % too long, and a heading measurement cannot see a distance error. '
    'The odometry is also the backup when the gyro fails (T5), and a large q gives that up. kalmanfilter.net says the same in examples 7 and 8: more process noise hides a wrong model, an accurate model is better. '
    '<b>Here the model can be corrected, so measure the radius.</b>')}
{qa('o', '2 · T3: why can no value of R fix a biased gyro? Which extra state would?',
    'R only sets how fast the estimate follows z. The filter assumes z has zero-mean error, but z itself drifts, so the estimate drifts with it: 40 °/min for all three R. '
    '<b>The fix is a bias state</b>, x = [x, y, θ, b]. The gyro rate minus b then predicts θ, and the odometry heading makes b observable, because a bias shows up as a steadily growing difference between the two.')}
{qa('g', '3 · T4: travel-scaled Q fits slip but fails for a manual rotation. How would you design Q for both?',
    'Add a part that grows with time, also at rest:')}
<div class="formula">Q = k²·(|d_r| + |d_l|) / B² &nbsp;+&nbsp; q0·Δt</div>
<div class="grid g2">
{table(['On the 51° hand turn', 'largest error', 'when it drives on', 'end to tape'], [['k² = 5e-5 alone', '39.9°', '12.2°', '5.5 cm'], ['k² = 5e-5 plus q0 = 1e-3 rad²/s', '<b>7.7°</b>', '<b>0.0°</b>', '<b>3.8 cm</b>']], right=(1, 2, 3))}
{note('green', 'Tested by replay', 'The first term covers slip while driving, the second anything that happens at rest. A gate helps further: if |ν| > 3√S, enlarge P22 for that step.')}
</div>''')
    add(18, 'Answers to the questions', '4 and 5', f'''
{qa('y', '4 · T1: what does P0 express, and what happens when it is too small?',
    'How sure the filter is about the start heading. With P22 = 3e-2 the first gain is 0.98 and a 10° error is gone after one step. With 1e-6 the first gain is 0.001: the filter believes the wrong start, '
    'needs 14 steps, and the position stays 1.3 cm off. At rest, where Q = 0, it would hardly recover at all.')}
{qa('p', '5 · Which digits make odometry errors largest, and which gyro errors?',
    'Odometry errors grow with <b>wheel travel and turning</b>: worst are <b>8</b> (8.5 m of wheel travel) and <b>3</b> (540° of turning). Gyro errors grow with <b>time</b>: the longest digits, again <b>8</b> and <b>3</b>. <b>1</b> and <b>7</b> are the easiest for both.')}
<div class="grid g32"><div>
{table(['Digit', 'length', 'turning', 'wheel travel', 'time', 'odometry 2σ', 'gyro 2σ'], [
 ['0', '3.0 m', '270°', '6.9 m', '16 s', '11.0°', '1.6°'], ['1', '1.0 m', '0°', '2.0 m', '5 s', '5.9°', '0.5°'], ['2, 4, 5', '2.5 m', '360°', '6.2 m', '15 s', '10.4°', '1.5°'],
 ['3', '3.0 m', '540°', '7.8 m', '19 s', '11.7°', '1.9°'], ['6, 9', '3.0 m', '360°', '7.2 m', '17 s', '11.2°', '1.7°'], ['7', '1.5 m', '90°', '3.3 m', '8 s', '7.6°', '0.8°'],
 ['8', '3.5 m', '450°', '8.5 m', '20 s', '12.2°', '2.0°']], right=(1, 2, 3, 4, 5, 6), hl=(3, 6))}
<p class="cap">Times use the speeds of baseline 1: 22 cm/s on the straights, 106 °/s in the turns. 2σ from the Q and R of the assignment.</p></div><div>
{note('blue', 'For every digit', 'The gyro bound is 6 to 13 times smaller than the odometry bound. The filter should lean on the gyro for the heading and on the encoders for the distance, and it does.')}
</div></div>''')

    # ------------------------------------------------------------------ 19 summary
    add(19, 'Summary', 'takeaways, problems solved, files', f'''
<div class="grid g2"><div>
<div class="note green"><h4>Takeaways</h4><ol>
<li>The EKF works on the robot: consistent in both baselines, heading within 2° of the gyro while odometry slipped by up to 12°.</li>
<li>Too small a Q is dangerous. The filter is wrong and reports that it is certain (T2, T4).</li>
<li>Q must describe what can really happen. Slip needs travel, a hand turn needs time.</li>
<li>No R repairs a bias, and the innovations do not reveal it (T3).</li>
<li>The innovation check finds bad tuning without a tape. The tape finds what the filter cannot see, such as a wrong start direction.</li></ol></div>
</div><div>
<h3 style="margin-top:0">Problems on the real robot</h3>
{table(['Problem', 'Solution'], [
 ['The log was written every 200 steps. One write blocked the loop for 2.1 s and the robot drove blind past D.', 'Log stays in memory, written after the motors stop. Drive repeated.'],
 ['First T4 drive: I turned the robot at the wrong place.', 'Drive repeated. The old log is kept in <code>extra_runs/</code>.'],
 ['Motor polarity differs between the course robots.', 'Tested before the session, <code>PM = 1</code> here.']])}
<h3>Files in 12_Kalman_filtering/Lab12</h3>
{table(['File', 'What'], [
 ['<code>Trajectory_Kalman_filter_91.qrs</code>', 'the program, edited from the original'], ['<code>kalman_filter.qrs</code>', 'first version, recorded the logs'], ['<code>Lab12_kalman_filter.ipynb</code>', 'all plots and tables of this document'],
 ['<code>kf_replay.py</code>', 'the filter offline, with any Q, R, P0'], ['<code>kf_*.txt</code>', 'logs of the 8 robot runs'], ['<code>README.md</code>', 'results and instructions']])}
</div></div>''')

    render([tidy(p) for p in pages], 'Lab 12: Extended Kalman filter, odometry + gyroscope', out_pdf, work, CSS12, fit=1.4)


def notes(out_pdf, work=None):
    """Two pages for the speaker."""
    qa = lambda cls, q, a: f'<div class="qa {cls}"><div class="q">{q}</div>{a}</div>'
    foot = 'Lab 12 · notes for the presentation'
    p1 = page('A', 'Two-minute talk', 'Lab 12, notes for me', f'''
<div class="grid g2"><div><ol style="font-size:12pt">
<li style="margin-bottom:8px"><b>Goal.</b> The robot draws 9 and 1 and must know where it is. Encoders slip, the gyro drifts, so I fuse them with an extended Kalman filter. <i>(pages 1–3)</i></li>
<li style="margin-bottom:8px"><b>Filter.</b> The encoders predict x, y and θ, and the uncertainty grows by Q. The gyro corrects θ. The gain K = P / (P + R) decides whom to believe. <i>(pages 4–5)</i></li>
<li style="margin-bottom:8px"><b>Baseline.</b> Two drives, 98 % of the innovations inside the 2-sigma bound, end point 6 to 7 cm from the estimate. <i>(pages 9–10)</i></li>
<li style="margin-bottom:8px"><b>T2, wrong wheel radius.</b> With a small Q the filter follows the wrong encoders: 9° of lag, and fewer than 1 % of the innovations inside. With the normal Q it is fine. <i>(pages 11–12)</i></li>
<li style="margin-bottom:8px"><b>T4, hand turn.</b> This is the main result. With travel-scaled Q the robot ignores the turn and misses the target by 20 cm, but believes it arrived. With a constant q the estimate is 3 cm from the tape. <i>(pages 13–14)</i></li>
<li><b>Conclusion.</b> Q must describe everything that can really happen, otherwise the filter is wrong and certain. <i>(page 20)</i></li></ol>
</div><div><h3 style="margin-top:0">Numbers to remember</h3>
{table(['What', 'Value'], [['wheel radius, track width', '4.2 cm, 19.4 cm'], ['loop period', '60 ms'], ['route', '9 legs, 4.8 m, 27 s'], ['baseline inside ±2√S', '98.2 %, 98.1 %'], ['baseline, filter to tape', '6.6 cm, 6.1 cm'],
 ['T2 largest lag (5e-7, 5e-5, 5e-3)', '9.0°, 1.7°, 0.2°'], ['T2 inside ±2√S', '0.9 %, 96.3 %, 100 %'], ['T4 hand turns', '51°, 37°'], ['T4 heading error when driving on', '25°, 0°'], ['T4 filter to tape', '17.7 cm, 2.7 cm']], right=(1,))}
<div class="note yellow"><h4>Show, do not only tell</h4>Open page 14 for T4: black is what the robot believed, the star is where it was.</div></div></div>''', foot, 1)
    p2 = page('B', 'Questions the professor may ask', 'short, honest answers', f'''
<div class="grid g2"><div>
{qa('', 'In run 2 odometry was closer to the tape than your filter. So why the filter?', 'True: 2.7 against 6.1 cm. Two drives with little slip cannot show a difference, because the aim at the start costs more than that. The benefit appears when something goes wrong: in T2 and T4 odometry alone ends 0.8 to 1.3 m away.')}
{qa('o', 'Why are all end points left of the estimate?', 'A rotation of 1–3° about the start explains most of it. The robot is aimed by eye. A gyro scale error is also possible. I did not measure the end heading, so I cannot separate the two.')}
{qa('g', 'Why is K = 1 at the start?', 'R(t) starts at 0: a gyro heading that has just been set to zero has no error yet.')}
{qa('y', 'Why does K drop at the very end?', 'The robot stands. Without wheel travel Q is 0, so P22 only shrinks. The same effect causes the failure in T4.')}
{qa('p', 'The task says 20°. Why 51° and 37°?', 'I turned it by hand and it was more than planned. I read the true angle from the log (gyro minus wheels) and replayed the same log with both Q, so the comparison does not depend on the angle.')}
</div><div>
{qa('', 'What is linearised in this filter?', 'The motion model, because of cos θ and sin θ. F is its derivative at the current heading. The measurement z = θ is already linear.')}
{qa('o', 'Why is the innovation wrapped?', 'Angles jump at ±180°. Without wrapping, 359° and −1° would look 360° apart.')}
{qa('g', 'How do x and y get corrected if the gyro only measures θ?', 'Through P02 and P12. They store how a heading error has moved x and y, so a heading correction also moves the position.')}
{qa('y', '98 % inside instead of 95 %. Is that a problem?', 'It is slightly cautious. The assumed R is larger than the error of this gyro: 0.08° measured in 60 s, up to 6° allowed.')}
{qa('p', 'Why did you repeat two drives?', 'In one the log write blocked the loop for 2.1 s, in the other I turned the robot at the wrong place. Both logs are in <code>extra_runs/</code>.')}
{qa('g', 'What did you change in my program?', 'Four new blocks: gyro calibration and motors off. The log is written after the drive. The rest are edited lines: Q and R from the assignment, the route, the bias, and the inner loop, which stopped as soon as the robot faced the target. <i>(pages 6–7)</i>')}
{qa('', 'One T2 tape value is marked uncertain. Why?', 'I read 102 cm first and then gave 112 cm. I could not confirm it, so no conclusion uses it.')}
</div></div>''', foot, 2)
    render([tidy(p1), tidy(p2)], 'Lab 12: notes for the presentation', out_pdf, None, CSS12, fit=1.4)


if __name__ == '__main__':
    build(LAB12 / 'lab12_visual_explanation.pdf', sys.argv[1] if len(sys.argv) > 1 else None)
    notes(REPO / 'Defense' / 'lab12_defense_notes.pdf')
