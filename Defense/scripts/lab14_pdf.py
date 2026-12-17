"""lab14_visual_explanation.pdf: step-by-step explanation of the Lab 14 program and results."""
import importlib.util

import diagrams as dg
from common import LAB14, code, img, mat, nb_figures, page, render, table

spec = importlib.util.spec_from_file_location('lab14_programs', LAB14 / 'scripts' / 'make_programs.py')
P14 = importlib.util.module_from_spec(spec); spec.loader.exec_module(P14)
NB = LAB14 / 'Lab14_pure_pursuit.ipynb'
FOOT = 'Lab 14 · pure pursuit + EKF'


def build(out_pdf, work=None):
    F = {
        'run': nb_figures(NB, 'segment switching'),
        'sweep': nb_figures(NB, 'LDS = [3, 6, 10, 15, 25]'),
        'twin': nb_figures(NB, 'def twin('),
        'cmp': nb_figures(NB, 'CMP = {}'),
        'kal': nb_figures(NB, "P (after each update)"),
    }
    pages = []
    n = [0]

    def add(num, title, tag, body):
        n[0] += 1
        pages.append(page(num, title, tag, body, FOOT if n[0] > 1 else 'dilyorm · 14_Pure_pursuit_control/Lab14', n[0]))

    # ---------------------------------------------------------------- cover
    add(None, '', '', '''
<div class="eyebrow">CS413 Robotics · Lab 14 · TRIK</div>
<h1>Pure pursuit on the "91", with the EKF pose</h1>
<p class="lead">Lab 13's program with the move-to-pose law replaced by pure pursuit: the robot chases a point L_d ahead on
the path and drives the arc through it. No stops at the vertices; the lookahead distance L_d decides how the corners
are cut and whether the robot weaves.</p>
<h3>The whole thing in one picture</h3>
<div class="steps">
 <div class="step"><div class="box"><b>EKF</b><span>same calibration, sense<br>and filter as Lab 13</span></div><div class="cap">1 · Pose</div><div class="sub">x, y, θ every 10 ms</div></div>
 <div class="arrow">→</div>
 <div class="step"><div class="box"><b>circle ∩ seg</b><span>t2 = forward root<br>t2 &gt; 1 → next segment</span></div><div class="cap">2 · Lookahead point</div><div class="sub">la + adv blocks</div></div>
 <div class="arrow">→</div>
 <div class="step"><div class="box"><b style="font-size:12pt">κ = 2 sin α / L_d</b><span>arc through the point</span></div><div class="cap">3 · Curvature</div><div class="sub">ctrl block</div></div>
 <div class="arrow">→</div>
 <div class="step"><div class="box"><b>V(1 ± κB/2)</b><span>scaled to VW<br>→ power with r, G</span></div><div class="cap">4 · Wheels</div><div class="sub">constant speed V</div></div>
 <div class="arrow">→</div>
 <div class="step"><div class="box"><b>3 … 25 cm</b><span>2D model + model of<br>the real motor lag</span></div><div class="cap">5 · L_d sweep</div><div class="sub">corner cut vs weaving</div></div>
 <div class="arrow">→</div>
 <div class="step dark"><div class="box"><b>3 laws</b><span>pure pursuit · go-to-goal<br>· move to pose</span></div><div class="cap">6 · Comparison</div><div class="sub">Lab14_pure_pursuit.ipynb</div></div>
</div>
<div class="grid g3">
 <div class="note blue"><h4>Question</h4>How does the lookahead distance trade corner accuracy against smoothness on
 the sharp corners of "91"? Is pure pursuit better than go-to-goal and move to pose for drawing digits?</div>
 <div class="note orange"><h4>Method</h4>Block program with the exact circle–segment lookahead. L_d = 3, 6, 10, 15,
 25 cm in the TRIK 2D model; a Python twin of the blocks (checked against the 2D model) adds the real 80 ms loop and
 0.25 s motor lag. Same "91" with go-to-goal and move to pose.</div>
 <div class="note green"><h4>Answer in short</h4>Corner miss ≈ 0.4·L_d (0.6·L_d at 135° corners); a short L_d weaves
 once L_d/v ≈ T_m. L_d = 10 cm: RMS 1.1 cm, max corner miss 6 cm, 26.7 s — twice as fast as go-to-goal
 or move to pose, which stop at every vertex (move to pose: 2 cm at the vertices).</div>
</div>
<h3>Result at a glance (TRIK 2D model, L_d = 10 cm, V = 0.1 m/s)</h3>
<div class="tiles">
 <div class="tile"><div class="k">RMS cross-track error</div><div class="v" style="color:#257de0">1.1 cm</div><div class="s">max 3.2 cm off the strokes</div></div>
 <div class="tile"><div class="k">corner miss (6 vertices)</div><div class="v" style="color:#f47230">4.0 / 6.0 cm</div><div class="s">mean / max · ≈ 0.4 L_d</div></div>
 <div class="tile"><div class="k">time for the "91"</div><div class="v" style="color:#00b894">26.7 s</div><div class="s">go-to-goal 55 s · move to pose 64 s</div></div>
 <div class="tile"><div class="k">damping of the linear loop</div><div class="v" style="color:#191919">ζ = 1/√2</div><div class="s">for every v and L_d</div></div>
</div>
''')

    # ---------------------------------------------------------------- block diagram
    add(1, 'The block program', 'lab14_real.qrs (comments omitted)', f'''
{img(dg.block_diagram(P14.spec('real'), ('la', 'adv', 'inc', 'ctrl'), dg.ROUTES, dg.PORTS))}
<div class="grid g3" style="margin-top:4px">
<div class="note gray small"><b>Same as Lab 13:</b> setup, the 10 s two-stage gyro calibration, sense and ekf (the EKF
updates only on a new gyro sample), motors, buffered log, Timer 10 ms, finish with sync.</div>
<div class="note orange small"><b>New (orange):</b> <b>la</b> computes the lookahead point on segment seg;
<b>adv</b> is a <i>while</i> loop: while t2 &gt; 1 and seg &lt; last_seg → <b>inc</b> (seg = seg + 1) → la again. So a
short segment inside the circle is skipped in one control step.</div>
<div class="note blue small"><b>ctrl:</b> α to the lookahead point, κ = 2 sin α / L_d, wheel speeds, the end
condition and the CSV line (seg, x_la, y_la, t2, α, κ, cte …).</div>
</div>''')

    # ---------------------------------------------------------------- lookahead
    add(2, 'The lookahead point', 'la, adv and inc blocks', f'''
<div class="grid g2">
<div>{code(P14.LA)}
{code(chr(10).join(['-- adv: PreconditionalLoop', '--   condition (t2 > 1) and (seg < last_seg)', '-- inc (iteration branch):', 'seg = seg + 1', '-- then back to la']))}
<div class="note yellow small"><b>Why the forward root?</b> The line crosses the circle twice (behind and ahead of the
robot); (−qb + √disc)/(2qa) is the larger t, the crossing further along the segment.</div>
</div>
<div>{img(dg.lookahead_search(), 'width:88%; margin:0 auto')}
<div class="note blue small"><b>Cases.</b> 0 ≤ t2 ≤ 1: the point is on the segment. t2 &gt; 1: the circle already reaches
past the segment's end → next segment (loop). disc &lt; 0 (robot farther than L_d from the line): disc is clamped to 0,
t2 becomes the foot of the perpendicular and the robot heads straight back to the line. On the last segment t2 &gt; 1
is allowed: the line is extended past the end, so the point never collapses onto the robot.</div>
<div class="note green small"><b>No resampling, no search.</b> The path is the polyline itself; the index only moves
forward and only the current segment is looked at. It cannot stall at a corner: cutting inside a corner makes the old
segment's crossing lie past its end (t2 &gt; 1), so the index moves on.</div>
</div></div>''')

    # ---------------------------------------------------------------- pure pursuit law
    add(3, 'The pure pursuit law', 'ctrl block', f'''
<div class="grid g2">
<div>{img(dg.pure_pursuit(), 'width:80%; margin:0 auto')}
<div class="formula">κ = 1/R = 2 sin α / L_d &nbsp;=&nbsp; 2 y_l / L_d² &nbsp;&nbsp;(y_l = lateral offset of the point)</div>
<div class="formula">ω = v·κ, &nbsp;&nbsp; v_R,L = v ± ω·B/2 = V·(1 ± κ·B/2)</div>
</div>
<div>{code(P14.CTRL.split('-- log line')[0])}
<div class="note yellow small"><b>Question 3: B = 0.154 m, L_d = 0.05 m.</b> κ_max = 2/L_d = 40 1/m (α = 90°),
κ·B/2 = 3.08 &gt; 1 → the inner wheel turns backwards (−2.08·V). It reverses whenever |sin α| &gt; L_d/B, i.e.
|α| &gt; 19°. On the robot (B = 0.194 m) with L_d = 10 cm: |α| &gt; 31°.</div>
<div class="note blue small"><b>Scaling.</b> sc = max(1, max|v|/VW) divides both wheels: the curvature is kept, the speed
drops in sharp turns. <b>End:</b> on the last segment, stop at EPS_END from the end or once past it (u_end ≥ 1).</div>
</div></div>''')

    # ---------------------------------------------------------------- linear analysis
    add(4, 'The linearised loop: damping 1/√2', 'straight path, small errors', f'''
<div class="grid g2">
<div>
<div class="formula left"><span class="lbl">lateral error e (left +), heading error ψ, straight path</span>
ė = v sin ψ ≈ v ψ<br>lookahead point on the path ≈ L_d ahead → y_l ≈ −e − L_d ψ<br>
ψ̇ = v κ = v · 2 y_l / L_d² = −(2v / L_d²)(e + L_d ψ)</div>
<div class="formula">ë + (2v / L_d) ė + (2v² / L_d²) e = 0</div>
<div class="formula left"><span class="lbl">compare with ë + 2ζω_n ė + ω_n² e = 0</span>
ω_n = √2 · v / L_d,&nbsp;&nbsp; 2ζω_n = 2v / L_d &nbsp;→&nbsp; <b>ζ = 1/√2 ≈ 0.707</b><br>
roots λ = (v / L_d)(−1 ± j)</div>
<div class="note green small"><b>What it means.</b> v and L_d scale ω_n together, so the damping is the same for every
speed and lookahead. With the distance travelled s = v·t the envelope is exp(−s/L_d): L_d is the distance over which
the robot returns to the path; the speed only decides how fast in time.</div>
</div>
<div>
{table(['L_d', 'λ at v = 0.1 m/s', 'ω_n (1/s)', 'τ = L_d/v', '|Re λ|·dt (80 ms)', '|Re λ|·T_m (0.25 s)'], [
    ['3 cm', '−3.33 ± 3.33j', '4.71', '0.3 s', '0.27', '<b>0.83</b>'],
    ['6 cm', '−1.67 ± 1.67j', '2.36', '0.6 s', '0.13', '0.42'],
    ['10 cm', '−1.00 ± 1.00j', '1.41', '1.0 s', '0.08', '0.25'],
    ['15 cm', '−0.67 ± 0.67j', '0.94', '1.5 s', '0.05', '0.17'],
    ['25 cm', '−0.40 ± 0.40j', '0.57', '2.5 s', '0.03', '0.10'],
], right=(2, 4, 5), hl=(2,))}
<div class="note yellow small"><b>Why a short L_d still weaves.</b> The analysis assumes the wheels follow the command at
once and the loop is continuous. When the loop mode |Re λ| = v/L_d is close to 1/T_m of the motor (last column
→ 1) or to the sampling rate, the delay adds phase and the damping drops below 0.707: weaving. L_d = 3 cm at
0.1 m/s is already at 0.83.</div>
</div></div>''')

    # ---------------------------------------------------------------- run
    add(5, 'One run in the 2D model', 'L_d = 10 cm, V = 0.1 m/s', f'''
{img(F['run'][0], 'width:92%; margin:0 auto')}
<div class="grid g2" style="margin-top:4px">
<div class="note blue small"><b>Left:</b> true path (2D model) and the lookahead point every 0.4 s, with the line from the
robot to it every 1.6 s. The point runs along the stroke L_d ahead; at a corner it jumps to the next stroke as soon as
the circle reaches it, and the robot starts turning ≈ L_d before the vertex.</div>
<div class="note green small"><b>Right:</b> the segment index seg (steps 0 … 6) and t2 (the position of the point
along the segment, 0 at its start, 1 at its end). Every time t2 passes 1, seg goes up and t2 restarts near 0. On the
last segment t2 &gt; 1 is allowed (extension past the end).</div>
</div>''')

    # ---------------------------------------------------------------- sweep 2D
    add(6, 'L_d sweep in the TRIK 2D model', '3, 6, 10, 15, 25 cm', f'''
{img(F['sweep'][0])}
<div class="grid g32" style="margin-top:4px">
{table(['L_d', 'corner miss max / mean', 'RMS cross-track', 'max cross-track', 'time', 'path', 'net turn'], [
    ['3 cm', '1.8 / 1.2 cm', '0.24 cm', '0.95 cm', '30.6 s', '2.55 m', '498°'],
    ['6 cm', '3.5 / 2.4 cm', '0.60 cm', '1.89 cm', '28.8 s', '2.48 m', '507°'],
    ['10 cm', '6.0 / 4.0 cm', '1.12 cm', '3.20 cm', '26.7 s', '2.39 m', '490°'],
    ['15 cm', '9.4 / 6.0 cm', '1.86 cm', '4.95 cm', '24.1 s', '2.24 m', '446°'],
    ['25 cm', '24.9 / 11.7 cm', '3.12 cm', '7.39 cm', '18.9 s', '1.82 m', '357°'],
], right=(1, 2, 3, 4, 5, 6), hl=(2,))}
<div class="note yellow small"><b>Corner miss</b> = closest approach to the vertex while on the two segments that meet there.
It grows ≈ linearly: ≈ 0.35 L_d at the 90° corners, 0.6 L_d at the 135° ones, 0.2 L_d at the 45° one. Reference: path
2.644 m, net turn 495°. At 25 cm the 9's loop is rounded off and the flag of the 1 is never drawn (the robot passes the
end of the last stroke 21 cm from the end point).</div>
</div>''')

    # ---------------------------------------------------------------- sweep real model
    add(7, 'L_d sweep with the real robot\'s lag', 'Python twin: 80 ms loop, T_m = 0.25 s, B = 0.194 m', f'''
{img(F['twin'][0])}
<div class="grid g32" style="margin-top:4px">
{table(['L_d', 'RMS (2D / twin)', 'corner max', 'RMS cross-track', 'max cross-track', 'time', 'path'], [
    ['3 cm', '0.24 / 0.25', '0.5 cm', '0.83 cm', '2.91 cm', '<b>44.8 s</b>', '2.73 m'],
    ['6 cm', '0.60 / 0.59', '1.8 cm', '0.97 cm', '3.40 cm', '33.7 s', '2.61 m'],
    ['10 cm', '1.12 / 1.09', '4.2 cm', '1.30 cm', '4.23 cm', '30.1 s', '2.49 m'],
    ['15 cm', '1.86 / 1.87', '6.9 cm', '1.92 cm', '5.83 cm', '27.4 s', '2.38 m'],
    ['25 cm', '3.12 / 3.11', '14.3 cm', '3.01 cm', '6.69 cm', '23.2 s', '2.11 m'],
], right=(1, 2, 3, 4, 5, 6), hl=(2,))}
<div class="note green small"><b>The twin</b> is the same lookahead, κ and wheel scaling in Python; with a 10 ms loop and
no lag it matches the 2D model (2nd column). With the real loop and lag, <b>3 cm weaves</b> along every stroke, curls at
the 135° corners and needs 45 s instead of 31 s. <b>Choice: L_d = 10 cm</b> (≈ 1 s of travel): smooth, RMS 1.1–1.3 cm,
corner miss ≤ 6 cm. Better: reduce V near sharp corners, or L_d = k·v (adaptive).</div>
</div>''')

    # ---------------------------------------------------------------- comparison
    add(8, 'Pure pursuit vs go-to-goal vs move to pose', 'same "91", robot and EKF (2D model)', f'''
<div class="grid g23">
<div>{img(F['cmp'][0])}</div>
<div>
{table(['controller', 'corner miss max', 'RMS', 'max off-path', 'time'], [
    ['pure pursuit L_d = 10 cm', '6.0 cm', '1.1 cm', '3.2 cm', '<b>26.7 s</b>'],
    ['go-to-goal (Lab 13, k_β = 0)', '4.2 cm', '1.4 cm', '3.2 cm', '55.3 s'],
    ['move to pose, turn in place', '<b>2.0 cm</b>', '<b>0.5 cm</b>', '1.9 cm', '63.6 s'],
    ['move to pose, outgoing heading', '0.7 cm', '7.5 cm', '20.6 cm', '62.4 s'],
], right=(1, 2, 3, 4))}
<div class="note blue small"><b>Time.</b> Pure pursuit never stops. Go-to-goal and move to pose slow down to almost zero at
every waypoint (v = k_ρ·ρ); the turn in place costs a few more seconds.</div>
<div class="note green small"><b>Corners.</b> Move to pose with a turn in place passes within 2 cm of every vertex and
has the smallest RMS. Pure pursuit rounds the corners (mean 4 cm) but follows the strokes within 1.1 cm. Move to pose
with the outgoing heading touches the vertices but swings 21 cm off the strokes: it is not a path follower.</div>
<div class="note yellow small"><b>Question 4.</b> Vertices: move to pose with a turn in place. Strokes and arcs (curved
digits 0, 2, 3, 5, 6, 8, 9): pure pursuit. Combined: pure pursuit on each stroke, turn in place when the remaining
distance to a sharp vertex is below L_d.</div>
</div></div>''')

    # ---------------------------------------------------------------- EKF
    add(9, 'The Kalman filter in the pure-pursuit run', 'P, K and the innovation', f'''
<div class="grid g21">
<div>{img(F['kal'][0])}{img(F['kal'][1], 'margin-top:4px')}
<div class="cap">Innovation with ±2√S: 100 % inside (ideal 2D gyro). EKF − true pose ≤ 0.4 cm.</div></div>
<div>
<div class="note green small"><b>P22</b> starts at P22_0 = 3e-4, collapses at the first update, then grows slowly with
the wheel travel: no turns in place here, so no steps as in Lab 13 (max ≈ 6e-5 rad² vs 1.3e-4).</div>
<div class="note blue small"><b>P02, P12</b> follow the heading of each stroke (P02 += −ds·sinθ·P22, P12 +=
ds·cosθ·P22): the sign changes with the direction of travel. <b>K02, K12</b> = P02/S, P12/S.</div>
<div class="note orange small"><b>K22</b> falls from 1 to ≈ 0.1 as R(t) grows: early on the gyro is believed, later
odometry carries more weight. K is shown on the update steps only (newz = 1).</div>
<div class="note gray small"><b>±2√S</b>: S = P22⁻ + R is the predicted variance of the innovation; ≈ 95 % of the
innovations should fall inside if Q and R are right. 100 % with ν ≪ band = pessimistic (the 2D gyro is perfect).</div>
</div></div>''')

    # ---------------------------------------------------------------- robot + summary
    add(10, 'On the real robot, and the answers', 'what to run, what to report', f'''
<div class="grid g2">
<div>
{table(['step', 'what to do'], [
    ['1', 'Same start as Lab 13: axle midpoint on the start point, <b>facing up the 9\'s stem</b>.'],
    ['2', '<code>lab14_real.qrs</code>, <code>LD = 0.10</code>. Run, hands off 10 s. Film it. Pull <code>pp_log.txt</code> → <code>pp_LD10.txt</code>, tape-measure the end.'],
    ['3', 'Optional sweep on the floor: <code>LD = 0.06</code> → <code>pp_LD06.txt</code>, <code>LD = 0.15</code> → <code>pp_LD15.txt</code>.'],
    ['4', 'Colab: logs next to the notebook, Run all (section 7 plots EKF, odometry-only and gyro-course paths, innovation %).'],
])}
<div class="note yellow small"><b>Tuning.</b> Weaves on the straights → raise LD or lower V. Stops in a sharp corner (inner
wheel below the dead zone) → raise DZ by 2–3. Cuts too much → lower LD, or lower V together with LD.</div>
<div class="note orange small"><b>Status:</b> all numbers here are from the TRIK 2D model running the block program, and
from the twin for the lag. The real-robot runs are still to do (lab14_real.qrs was smoke-tested in the simulator).</div>
</div>
<div>
<div class="qa"><div class="q">1 · Why κ = 2 sin α / L_d?</div>The arc tangent to the heading through the lookahead
point: the chord L_d subtends 2α at the centre, so L_d/2 = R sin α.</div>
<div class="qa o"><div class="q">2 · Why is the damping 1/√2?</div>ë + (2v/L_d)ė + (2v²/L_d²)e = 0 → ω_n = √2·v/L_d,
ζ = 1/√2 for any v, L_d. L_d sets the distance of the decay, not the damping; lag and sampling make a short L_d weave.</div>
<div class="qa g"><div class="q">3 · B = 0.154 m, L_d = 0.05 m?</div>κ_max = 40 1/m, κ_max·B/2 = 3.08: the inner wheel
reverses (−2.08·V); it reverses for |α| &gt; 19°.</div>
<div class="qa y"><div class="q">4 · Which controller for digits?</div>Move to pose with a turn in place at the vertices,
pure pursuit along strokes and arcs.</div>
<div class="note green small"><b>Takeaways.</b> Exact lookahead, no resampling; corner miss ≈ 0.4·L_d; short L_d weaves
with real lag; L_d = 10 cm; pure pursuit 2× faster than stop-and-go laws; same EKF as Lab 13.</div>
</div></div>''')

    render(pages, 'Lab 14 visual explanation', out_pdf, work)


if __name__ == '__main__':
    import sys
    build(LAB14 / 'lab14_visual_explanation.pdf', sys.argv[1] if len(sys.argv) > 1 else None)
