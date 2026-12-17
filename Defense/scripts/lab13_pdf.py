"""lab13_visual_explanation.pdf: step-by-step explanation of the Lab 13 program and results."""
import importlib.util

import diagrams as dg
from common import LAB13, code, img, mat, nb_figures, page, render, table

spec = importlib.util.spec_from_file_location('lab13_programs', LAB13 / 'scripts' / 'make_programs.py')
P13 = importlib.util.module_from_spec(spec); spec.loader.exec_module(P13)
NB = LAB13 / 'Lab13_move_to_pose.ipynb'
FOOT = 'Lab 13 · move to pose + EKF'


def section(src, start, end=None):
    lines = src.split('\n')
    i = next(k for k, l in enumerate(lines) if start in l)
    j = next((k for k, l in enumerate(lines) if end and end in l and k > i), len(lines))
    return '\n'.join(lines[i:j])


def build(out_pdf, work=None):
    F = {
        'pred': nb_figures(NB, 'def predict('),
        'test1': nb_figures(NB, "axs[0].set_title('2D model, test pose 1')"),
        'tau': nb_figures(NB, 'def fit_rates'),
        'test2': nb_figures(NB, 'test pose 2 (0.6'),
        'corners': nb_figures(NB, "a.set_xlabel('page x = −y (m)')"),
        'kal': nb_figures(NB, 'state covariance P'),
        'replay': nb_figures(NB, 'def replay('),
    }
    pages = []
    n = [0]

    def add(num, title, tag, body):
        n[0] += 1
        pages.append(page(num, title, tag, body, FOOT if n[0] > 1 else 'dilyorm · 13_Move-to-pose+Obstacle_avoidance/Lab13', n[0]))

    # ---------------------------------------------------------------- 1 cover
    add(None, '', '', f'''
<div class="eyebrow">CS413 Robotics · Lab 13 · TRIK</div>
<h1>Move to pose, with the EKF pose of Lab 12</h1>
<p class="lead">One block program: the robot localises itself with the Lab 12 Kalman filter (odometry predicts, the gyro corrects)
and drives to a sequence of poses with the polar move-to-pose law. Four gain sets test the stability conditions; the
digits "91" test three ways of passing a corner.</p>
<h3>The whole thing in one picture</h3>
<div class="steps">
 <div class="step"><div class="box"><b>10 s</b><span>still: gyro offset b0<br>two-stage mean</span></div><div class="cap">1 · Calibration</div><div class="sub">cal_add block</div></div>
 <div class="arrow">→</div>
 <div class="step"><div class="box"><b>sense</b><span>gyro course course_g<br>wheel arcs d_l, d_r</span></div><div class="cap">2 · Sensors</div><div class="sub">every 10 ms</div></div>
 <div class="arrow">→</div>
 <div class="step"><div class="box"><b>EKF</b><span>predict: odometry<br>update: gyro, K = P(:,3)/S</span></div><div class="cap">3 · Pose x, y, θ</div><div class="sub">Lab 12 baseline</div></div>
 <div class="arrow">→</div>
 <div class="step"><div class="box"><b>ρ, α, β</b><span>v = k_ρ ρ cos α<br>ω = k_α α + k_β β</span></div><div class="cap">4 · Move to pose</div><div class="sub">ctrl block</div></div>
 <div class="arrow">→</div>
 <div class="step"><div class="box"><b>4 sets</b><span>eigenvalues →<br>prediction → 2D model</span></div><div class="cap">5 · Stability</div><div class="sub">test pose (0.5, 0.5, 0)</div></div>
 <div class="arrow">→</div>
 <div class="step dark"><div class="box"><b>"91"</b><span>3 corner strategies<br>P, K, innovation plots</span></div><div class="cap">6 · Digits + notebook</div><div class="sub">Lab13_move_to_pose.ipynb</div></div>
</div>
<div class="grid g3">
 <div class="note blue"><h4>Question</h4>Do the linear stability conditions of the move-to-pose law predict what the robot
 really does? How should the vertices of a digit be passed, and what does the Kalman filter do while the robot drives?</div>
 <div class="note orange"><h4>Method</h4>Derive the linearised system, choose 4 gain sets (stable, k_β = 0, k_α &lt; k_ρ,
 not strongly stable), predict each one, run each in the TRIK 2D model with the block program, then fit the time
 constants. Digits with 3 corner strategies. Log P, K, innovation and S at every step.</div>
 <div class="note green"><h4>Answer in short</h4>The 2D model follows the eigenvalues within 3 %: τ_ρ = 2.45 s
 (theory 2.38 s), τ_β = 4.96 s (4.91 s). k_β = 0 loses the final heading, k_α &lt; k_ρ loops. On the digits, turn in
 place at the vertices: 1.9 cm max off the path. The EKF stays within 2 mm of the true pose.</div>
</div>
<h3>Result at a glance (TRIK 2D model)</h3>
<div class="tiles">
 <div class="tile"><div class="k">set A eigenvalues (1/s)</div><div class="v m" style="color:#257de0">−2.15 · −0.42 · −0.20</div><div class="s">k_ρ, k_α, k_β = 0.42, 2.77, −1.04</div></div>
 <div class="tile"><div class="k">time constants τ_ρ / τ_β, measured</div><div class="v" style="color:#00b894">2.45 / 4.96 s</div><div class="s">theory 2.38 / 4.91 s</div></div>
 <div class="tile"><div class="k">digits "91", turn in place</div><div class="v" style="color:#f47230">1.9 cm</div><div class="s">max off the path · RMS 0.5 cm · 63.6 s</div></div>
 <div class="tile"><div class="k">EKF vs true pose</div><div class="v" style="color:#191919">0.17 cm</div><div class="s">max error · 100 % innovations inside ±2√S</div></div>
</div>
''')

    # ---------------------------------------------------------------- 1b block diagram
    add(1, 'The block program', 'lab13_real.qrs as TRIK Studio shows it (comments omitted)', f'''
{img(dg.block_diagram(P13.spec('real'), ('sense', 'ekf', 'ctrl'), dg.ROUTES, dg.PORTS))}
<div class="grid g3" style="margin-top:4px">
<div class="note blue small"><b>Top row: setup and calibration.</b> init (all settings) → remove the old log → screen text
→ tc0 (t = now) → <b>while</b> time() − tc &lt; T_CAL·1000: cal_add + Timer 10 ms → b0 (offset, header) → write the
header → clear encoders E3, E4.</div>
<div class="note orange small"><b>Middle row: the control loop</b> (orange = the three Function blocks of this lab).
<b>while</b> hold &lt; 15: sense → ekf → ctrl → motor M3 → motor M4 → <b>if</b> n ≥ 100: write buf, clear → Timer
10 ms → back to the loop condition.</div>
<div class="note gray small"><b>Bottom row: finish.</b> Motors off (float) → write the last lines → <code>sync</code> (so
the file is on the disk before the robot is switched off) → "done" on the screen → end.</div>
</div>''')

    # ---------------------------------------------------------------- 2 program
    add(2, 'The blocks, stage by stage', 'what each part does', f'''
<div class="grid g2">
<div>
{table(['stage', 'blocks', 'what happens'], [
    ['SETUP', 'start → <b>init</b> → remove file → screen', 'all settings, waypoints, state = 0, P22 = P22_0'],
    ['CALIBRATE', 'while time &lt; T_CAL: <b>cal_add</b> → Timer 10 ms', 'robot still 10 s: stage 1 (3 s) mean m1, std sd1; stage 2 keeps samples within 4·sd1'],
    ['START', '<b>b0</b> → write header → clear E3, E4', 'b0 = gyro offset (deg/s), ts0, t0, header line with every setting'],
    ['LOOP', 'while hold &lt; 15:', ''],
    ['', '<b>sense</b>', 'gyro course course_g (dt from the gyro clock), wheel arcs d_l, d_r, ds, dth'],
    ['', '<b>ekf</b>', 'predict x, y, θ and P; update with the gyro course if a new sample came'],
    ['', '<b>ctrl</b>', 'waypoint, goal heading, ρ α β, move-to-pose law, powers pR, pL, CSV line'],
    ['', 'M3 = PM·pR, M4 = PM·pL', 'right, left motor'],
    ['', 'n ≥ 100? → write buf', 'log every 100 lines (writing every line would slow the loop)'],
    ['', 'Timer 10 ms', '2D model: 10 ms per loop; robot: ≈ 80 ms (JS + file + sensors)'],
    ['FINISH', 'motors off (float) → write rest → sync', 'hold counts 15 loops after the last waypoint'],
])}
<div class="note yellow small"><b>No <code>if</code> in Function blocks.</b> Every branch is a 0/1 flag:
<code>max(0, sgn(a − b))</code> is 1 when a &gt; b. Example: <code>reach = act·(1 − mode)·max(0, sgn(EPS − ρ))</code>, then
<code>i = i + reach</code>.</div>
</div>
<div>
{code(section(P13.CAL_ADD, 'gc = '))}
<div class="note blue small"><b>Two-stage calibration (from Lab 11).</b> A bump during the 10 s would shift a plain mean.
Stage 1 learns the noise level; stage 2 averages only samples within m1 ± 4σ. The header logs
<code>b0, sd, ncal, nrej</code>, so a disturbed calibration shows in the file. Then
<code>b0 = s2 / max(1, n2c)</code>.</div>
{table(['setting', 'robot', '2D model'], [
    ['r, B (m)', '0.042, 0.194', '0.028, 0.154'],
    ['G (rad/s per %), DZ (%)', '0.13, 10', '0.096, 0'],
    ['GS, PM, sgyr', '+1, −1, 0.0016', '−1, +1, 0'],
    ['EPS (waypoint), EPS_END', '3 cm, 2 cm', '2 cm, 2 cm'],
], right=())}
</div></div>''')

    # ---------------------------------------------------------------- 3 sense + EKF
    add(3, 'Sensing and the Kalman filter', 'the Lab 12 EKF inside the loop', f'''
<div class="grid g2">
<div>{code(P13.SENSE + chr(10) + chr(10) + P13.EKF).replace('class="code"', 'class="code xs"')}</div>
<div>
<div class="formula left"><span class="lbl">state, measurement</span>
x = [x, y, θ]ᵀ,&nbsp;&nbsp; z = course_g (integrated gyro),&nbsp;&nbsp; H = [0 0 1]</div>
<div class="formula left"><span class="lbl">predict (odometry):  x⁻ = f(x, u),  P⁻ = F P Fᵀ + Q</span>
F = ∂f/∂x = {mat([['1', '0', '−ds·sin θ'], ['0', '1', 'ds·cos θ'], ['0', '0', '1']])}
<br>Q from the wheel slip: k2 per metre of wheel travel</div>
<div class="formula left"><span class="lbl">update (gyro):</span>
ν = wrap(z − θ⁻),&nbsp; S = H P⁻ Hᵀ + R = P22 + R,&nbsp; K = P⁻Hᵀ S⁻¹ = [P02, P12, P22]ᵀ / S<br>
x⁺ = x⁻ + K ν,&nbsp;&nbsp; P⁺ = (I − K H) P⁻ → P·2 −= K·2 · P22</div>
<div class="note blue small"><b>Why only P02, P12, P22?</b> H picks the third column of P, and F changes that column
only through itself: <code>P02 += −ds·sinθ·P22</code>, <code>P12 += ds·cosθ·P22</code>. x and y are not measured,
so P00, P11, P01 never reach K: they are not computed.</div>
<div class="note orange small"><b>R(t) = n2·t + sb2·t²</b> (Lab 12): the gyro course is an integral, its error grows with
time (white noise → n2·t, bias instability → sb2·t²). The floor 1e-8 keeps S &gt; 0 at t = 0.
<b>Q</b>: σθ² = k2(|d_r|+|d_l|)/B², and the x–θ / y–θ terms from σsθ = k2(|d_r|−|d_l|)/(2B).</div>
<div class="note green small"><b>newz</b> = 1 only when the gyro sent a new sample. The 2D model refreshes its sensors every
20 ms and the loop runs every 10 ms: without the check, half of the updates would reuse the same z and shrink P
twice for one piece of information. On the robot (≈ 80 ms loop) newz is always 1.</div>
</div></div>''')

    # ---------------------------------------------------------------- 4 move-to-pose law
    ctrl_law = section(P13.CTRL, '-- polar errors', '-- waypoint logic') + '\n' + section(P13.CTRL, '-- move-to-pose law', '-- log line')
    add(4, 'The move-to-pose law', 'polar coordinates ρ, α, β', f'''
<div class="grid g2">
<div>{img(dg.move_to_pose(), 'width:92%')}
<div class="formula">v = k_ρ · ρ · cos α &nbsp;&nbsp;&nbsp; ω = k_α · α + k_β · β</div>
<div class="note yellow small"><b>Why cos α?</b> When the goal is beside or behind the robot (|α| near 90°) it should
turn first, not drive away: cos α scales v to zero. Near the goal cos α ≈ 1, so the linear analysis is the same as
for v = k_ρ ρ.</div>
</div>
<div>{code(ctrl_law)}
<div class="formula left"><span class="lbl">wheel speeds → power</span>
v_R,L = v ± ω·B/2,&nbsp; scaled together so max |v_R,L| ≤ VW (curvature kept)<br>
power % = v_wheel / (r·G) + DZ·sgn(v_wheel)&nbsp;&nbsp; (G = wheel rad/s per %)</div>
<div class="note blue small"><b>Gains in robot units.</b> k_ρ in 1/s (v in m/s per m), k_α, k_β in 1/s (ω in rad/s
per rad). The program converts to power with r, B, G, so the same gains mean the same dynamics on the robot and in the
2D model. In power units: K_ρ = k_ρ/(rG) = 76.9 %/m, K_α = k_α B/(2rG) = 49.2 %/rad, K_β = −18.5 %/rad (robot).
The professor's (8, 4, −1.5) are the same set A.</div>
</div></div>''')

    # ---------------------------------------------------------------- 5 waypoints & corners
    add(5, 'Waypoints, goal headings and corners', 'ctrl block, first half', f'''
<div class="grid g2">
<div>{code(section(P13.CTRL, '-- goal pose', '-- polar errors') + chr(10) + section(P13.CTRL, '-- waypoint logic', '-- move-to-pose law'))}</div>
<div>
{table(['i', 'x, y (m)', 'θ_in', 'θ_out', 'CORNER 0', 'CORNER 1', 'CORNER 2'], [
    ['1', '0.6, 0', '0°', '90°', '0°', '45°', '90°'],
    ['2', '0.6, 0.3', '90°', '180°', '90°', '135°', '180°'],
    ['3', '0.3, 0.3', '180°', '−90°', '180°', '−135°', '−90°'],
    ['4', '0.3, 0', '−90°', '−135°', '−90°', '−112.5°', '−135°'],
    ['5', '0, −0.3', '−135°', '0°', '−135°', '−67.5°', '0°'],
    ['6', '0.6, −0.3', '0°', '135°', '0°', '67.5°', '135°'],
    ['7', '0.515, −0.215', '135°', '—', '135°', '135°', '135°'],
], right=())}
<div class="formula">θ_i = θ_in + CW · wrap(θ_out − θ_in),&nbsp;&nbsp; CW = CORNER / 2</div>
<div class="note blue small"><b>Three corner strategies.</b> CORNER 0: arrive along the stroke (θ_in) and then
<b>turn in place</b> (mode 1) to the next stroke until |e_turn| &lt; ALIGN. CORNER 1: arrive on the bisector.
CORNER 2: arrive already on the outgoing heading (pure move to pose, no turn).</div>
<div class="note yellow small"><b>Flags.</b> <code>reach</code> = 1 for one loop when ρ &lt; EPS;
<code>mode</code> = 1 while turning in place; <code>act</code> = 0 after the last point or after TLIM;
<code>hold</code> counts the stopped loops (the outer loop ends at 15). <code>last</code> = 1 on the final waypoint:
no turn there, EPS_END instead of EPS.</div>
<div class="note green small"><b>Turn in place:</b> ut = sgn(e)·min(TMAX, TMIN + KT·|e|) — a minimum power so the
wheels do not stall in the dead zone, a cap so it does not overshoot.</div>
</div></div>''')

    # ---------------------------------------------------------------- 6 stability
    add(6, 'Stability analysis', 'linearised at the goal', f'''
<div class="grid g2">
<div>
<div class="formula left"><span class="lbl">kinematics in polar coordinates (goal frame)</span>
ρ̇ = −v cos α,&nbsp;&nbsp; α̇ = v sin α / ρ − ω,&nbsp;&nbsp; β̇ = −v sin α / ρ</div>
<div class="formula left"><span class="lbl">with the law, near (ρ, α, β) = 0:  cos α ≈ 1,  sin α ≈ α</span>
d/dt [ρ α β]ᵀ = A [ρ α β]ᵀ,&nbsp;&nbsp;
A = {mat([['−k_ρ', '0', '0'], ['0', '−(k_α − k_ρ)', '−k_β'], ['0', '−k_ρ', '0']])}</div>
<div class="formula left"><span class="lbl">characteristic polynomial</span>
(λ + k_ρ) · (λ² + (k_α − k_ρ) λ − k_ρ k_β) = 0</div>
{table(['condition', 'formula', 'meaning'], [
    ['local stability', 'k_ρ &gt; 0, k_β &lt; 0, k_α − k_ρ &gt; 0', 'all 3 eigenvalues in the left half-plane'],
    ['real roots', '(k_α − k_ρ)² ≥ −4 k_ρ k_β', 'no oscillation of α, β'],
    ['strong stability', 'k_α + 5/3·k_β − 2/π·k_ρ &gt; 0', 'α stays in (−90°, 90°]: never needs to reverse'],
])}
<div class="note yellow small"><b>Brockett:</b> no smooth time-invariant feedback u(x, y, θ) stabilises a
differential-drive robot to a pose. The polar law escapes it because the change of coordinates is singular at
ρ = 0 (α, β undefined at the goal).</div>
</div>
<div>
{table(['set', 'k_ρ, k_α, k_β', 'eigenvalues (1/s)', 'strong margin', 'prediction'], [
    ['A stable', '0.42, 2.77, −1.04', '−2.15, −0.42, −0.20', '+0.77', 'stable, smooth'],
    ['B k_β = 0', '0.42, 2.77, 0', '−2.35, −0.42, <b>0</b>', '+2.50', 'reaches the point, heading free'],
    ['C k_α &lt; k_ρ', '0.42, 0.35, −1.04', '−0.42, <b>+0.04 ± 0.66j</b>', '−1.65', 'unstable oscillation'],
    ['D not strong', '0.42, 2.77, −2.77', '−1.64, −0.71, −0.42', '<b>−2.11</b>', 'stable, α may pass ±90°'],
], hl=(0,))}
<div class="note blue small"><b>Reading the eigenvalues.</b> −k_ρ = −0.42 is the ρ mode: τ_ρ = 1/0.42 = 2.38 s.
The other two belong to (α, β): for set A, −2.15 (fast, α turns toward the goal) and −0.20 (slow, β:
τ_β = 4.9 s). The slowest one decides how much heading error is left when the robot stops at EPS.</div>
{img(F['pred'][0], 'width:62%; margin:0 auto')}
<div class="cap" style="text-align:center">Prediction (Python, perfect pose, ideal motors) for the 4 sets, start (0, 0, 0°)
→ goal (0.5, 0.5, 0°).</div>
</div></div>''')

    # ---------------------------------------------------------------- 7 test pose 1
    add(7, 'Test pose 1 in the 2D model', 'ROUTE = 0, (0.5 m, 0.5 m, 0°)', f'''
{img(F['test1'][0])}
<div class="grid g2" style="margin-top:6px">
{table(['set', 'time', 'max |α|', 'final θ error', 'predicted time', 'predicted θ error'], [
    ['A stable', '10.97 s', '45°', '14.8°', '11.00 s', '15.0°'],
    ['B k_β = 0', '10.49 s', '45°', '51.6°', '10.54 s', '51.9°'],
    ['C k_α &lt; k_ρ', '25.95 s', '89°', '39.8°', '25.0 s', '37.6°'],
    ['D not strong', '11.99 s', '45°', '0.6°', '12.01 s', '0.6°'],
], right=(1, 2, 3, 4, 5))}
<div>
<div class="note green small"><b>The prediction holds.</b> Times within 1 %, final heading within 0.3° (A, B, D). C
swings out in a growing S (α up to 89°) and needs 26 s — the growing oscillation of the complex pair; it stops only
because ρ &lt; 2 cm ends the run.
B goes straight to the point and keeps its 52° heading error (zero eigenvalue: β is not controlled).</div>
<div class="note yellow small"><b>Why does stable A still miss the heading by 15°?</b> The robot stops at ρ &lt; 2 cm
after ≈ 6 s, when exp(−t/τ_β) ≈ 0.3 of the first β is still left. A smaller EPS or a faster β mode (set D: 0.6°)
reduces it.</div>
</div></div>''')

    # ---------------------------------------------------------------- 8 time constants
    add(8, 'Time constants', 'slopes of ln ρ and ln |β|, test pose 1', f'''
{img(F['tau'][0], 'width:88%; margin:0 auto')}
<div class="grid g32" style="margin-top:6px">
{table(['set', 'τ_ρ theory', 'τ_ρ measured', 'slow (α,β) root', 'τ_β theory', 'τ_β measured'], [
    ['A stable', '2.38 s', '2.45 s', '−0.203', '4.91 s', '4.96 s'],
    ['B k_β = 0', '2.38 s', '2.37 s', '0', '∞', '∞'],
    ['C k_α &lt; k_ρ', '2.38 s', '3.51 s', '+0.035 ± 0.66j', '∞ (grows)', '—'],
    ['D not strong', '2.38 s', '2.40 s', '−0.709', '1.41 s', '1.43 s'],
], right=(1, 2, 3, 4, 5))}
<div class="note blue small"><b>How it is measured.</b> In the linear region ρ(t) ∝ e^(−k_ρ t), so the slope of ln ρ
is −k_ρ; |β| decays with the slow root of the (α, β) pair. Far from the goal VW limits the speed (saturation for
ρ &gt; 0.29 m), so the fit uses the last part only. Within 3 % for A, B, D; C has no decay rate (unstable).</div>
</div>''')

    add(9, 'Test pose 2: strong stability', 'ROUTE = 0, (0.6 m, 0, 90°)', f'''
{img(F['test2'][0], 'width:90%; margin:0 auto')}
<div class="grid g2" style="margin-top:6px">
<div class="note yellow small"><b>The goal is straight ahead but turned 90°.</b> Set A: max |α| = 34°. Set D (not
strongly stable): max |α| = <b>83°</b>, close to ±90°, where cos α = 0 and the robot would have to drive backwards.</div>
<div class="note blue small"><b>Strong stability</b> (k_α + 5/3·k_β − 2/π·k_ρ &gt; 0) keeps α inside (−90°, 90°] for
large initial errors. Set D is locally the best (fastest β mode, 0.6° final error) — the linear analysis cannot see
the problem, only a large turn shows it.</div>
</div>''')

    # ---------------------------------------------------------------- 9 digits
    add(10, 'Digits "91": three corner strategies', 'ROUTE = 1, gain set A', f'''
{img(F['corners'][0], 'width:96%')}
<div class="grid g2" style="margin-top:4px">
{table(['CORNER', 'max off-path', 'RMS', 'path', 'time', 'max |EKF − true|'], [
    ['0 turn in place', '<b>1.9 cm</b>', '0.5 cm', '2.49 m', '63.6 s', '0.17 cm'],
    ['1 bisector', '10.9 cm', '4.2 cm', '2.74 m', '56.4 s', '1.84 cm'],
    ['2 outgoing heading', '20.6 cm', '7.5 cm', '3.10 m', '62.4 s', '0.55 cm'],
], right=(1, 2, 3, 4, 5), hl=(0,))}
<div class="note blue small">Reference path 2.644 m. With the outgoing heading, β starts at the full corner (90–135°):
the controller must swing far out to arrive already turned. With a turn in place β ≈ 0 at the start of every stroke,
so each stroke is a straight line. <b>Digits of straight strokes: turn in place at the vertices, pose law on the
strokes.</b></div>
</div>''')

    # ---------------------------------------------------------------- 10 P and K
    add(11, 'Kalman filter: P02, P12, P22 and K02, K12, K22', 'digits run, CORNER 0', f'''
<div class="grid g21">
<div>{img(F['kal'][0])}</div>
<div>
<div class="note green small"><b>P22</b> (rad²) = variance of the heading error. Starts at P22_0 = 3e-4 (placement
± 1°), collapses at the first update (R ≈ 0 at t = 0). It grows when the wheels travel (Q ∝ |d_r|+|d_l|) — the steps
are the turns in place, where both wheels travel and odometry gets the most slip — and shrinks with every gyro update.</div>
<div class="note blue small"><b>P02, P12</b> (m·rad) = how an x / y error goes with the heading error. They change
through F: P02 += −ds·sinθ·P22, P12 += ds·cosθ·P22. Driving along x (θ = 0) builds P12 (a heading error moves the
robot sideways, in y); driving along y builds P02. They decay back while the gyro keeps θ right.</div>
<div class="note orange small"><b>K22 = P22⁻/(P22⁻+R)</b> = share of the innovation put into θ. ≈ 1 at the start
(R tiny: the gyro is believed), falls as R(t) grows: the integrated gyro becomes less trustworthy than odometry.
<b>K02, K12</b> = P02/S, P12/S (m/rad): how much x and y are corrected per radian of innovation. They exist only
because of the correlation: the gyro also corrects the position.</div>
</div></div>''')

    # ---------------------------------------------------------------- 11 innovation, replay
    add(12, 'Innovation and ±2√S', 'consistency of the filter', f'''
<div class="grid g21">
<div>{img(F['kal'][1])}</div>
<div>
<div class="note blue small"><b>Innovation</b> ν = z − θ⁻: what the gyro says minus what odometry predicted. Plotted only
on the steps where the update ran (newz = 1).</div>
<div class="note green small"><b>±2√S.</b> S = H P⁻ Hᵀ + R = P22⁻ + R is the variance the filter predicts for ν. If Q
and R are right, ν is zero-mean with variance S, so ≈ 95 % of the samples are inside ±2√S (2σ of a Gaussian).</div>
<div class="note orange small"><b>Reading it.</b> Here 100 % are inside and ν ≪ band: the 2D gyro is ideal and the
wheels do not slip, so the filter is pessimistic. Many points outside → Q or R too small (over-confident). The band
widens because R(t) grows with t. Lower plot: R overtakes P22 after ≈ 2 s, so K22 falls.</div>
</div></div>''')

    add(13, 'What-if: the same log, other settings', 'offline replay of the EKF', f'''
{img(F['replay'][0])}
<div class="grid g2" style="margin-top:6px">
{table(['replay', 'final θ error', 'max |θ error|', 'inside ±2√S'], [
    ['baseline (Lab 12 values)', '0.01°', '0.90°', '100 %'],
    ['gyro bias +0.5 °/s', '−31.3°', '31.4°', '100 %'],
    ['R tiny (1e-8)', '0.00°', '0.83°', '88 %'],
    ['R huge (1)', '−0.06°', '0.60°', '100 %'],
], right=(1, 2, 3))}
<div class="note yellow small"><b>Replay</b> = the same EKF recomputed from the logged raw encL, encR, gz, ts (it matches
the logged course to 1e-12°). A constant <b>gyro bias</b> drifts 31° and the innovations still stay inside the band:
the filter believes the gyro is unbiased, so no R removes it — calibrate it, or add a bias state.
<b>R tiny</b> → K22 = 1 (gyro only); <b>R huge</b> → K22 = 0 (odometry only, fine here because nothing slips).</div>
</div>''')

    # ---------------------------------------------------------------- 12 robot
    add(14, 'On the real robot', 'what to run and what to check', f'''
<div class="grid g2">
<div>
{table(['step', 'what to do'], [
    ['1', 'Tape the start point and a 60 cm line. Axle midpoint on the start, <b>facing up the stem</b> (start pose (0, 0, 0)).'],
    ['2', '<code>lab13_real.qrs</code>, init: <code>ROUTE = 0</code>, gains A. Run, hands off 10 s. Pull <code>mtp_log.txt</code> → <code>mtp_test1_A.txt</code>.'],
    ['3', '<code>ROUTE = 1, CORNER = 0</code>. Film it. Pull → <code>mtp_91.txt</code>. Tape-measure the end point.'],
    ['4', 'Colab: logs next to the notebook, Run all. Section 9 estimates G, the slopes and the innovation statistics.'],
])}
<div class="note yellow small"><b>Tuning on the floor.</b> Stops short of a waypoint and never switches → raise DZ by
2–3. Overshoots → lower VW. If the notebook's G differs from 0.13 by &gt; 20 %, put it in G (otherwise all gains are
scaled by G_true/G and the eigenvalues move).</div>
<div class="note orange small"><b>Status:</b> every result in this document is from the TRIK 2D model running the block
program. The real-robot runs are still to be done with <code>lab13_real.qrs</code> (smoke-tested in the simulator: no
runtime errors).</div>
</div>
<div>
{table(['assumption of the analysis', 'numbers', 'verdict'], [
    ['motor much faster than the loop', 'Lab 5: T_m ≈ 0.25 s at 30 % → pole 4 1/s vs fastest mode 2.15 1/s', 'only 2× apart on the robot'],
    ['linearisation is local', 'VW = 0.12 m/s saturates for ρ &gt; 0.29 m', 'eigenvalues describe the last 0.3 m'],
    ['continuous time', '|λ|·dt = 0.02 (10 ms), 0.17 (80 ms)', 'small, not negligible on the robot'],
    ['perfect pose', 'EKF − true &lt; 1 cm in 2D; robot: slip, drift', 'the controller drives the <i>estimate</i>'],
])}
<div class="note blue small"><b>What will differ on the robot.</b> The loop is ≈ 80 ms instead of 10 ms, the motors have
a dead zone (DZ) and lag, the wheels slip at the turns in place (Lab 10: −11° of course lost on the "91" by odometry),
and the gyro has noise and a residual bias. The innovation band and the end-point tape measurement are the checks.</div>
</div></div>''')

    # ---------------------------------------------------------------- 13 summary
    add(15, 'Summary', 'takeaways and files', f'''
<div class="grid g2">
<div>
<div class="note green"><h4>Takeaways</h4><ol class="small">
<li>Linearised move to pose: eigenvalues −k_ρ and the roots of λ² + (k_α − k_ρ)λ − k_ρ k_β. The 2D model matches them within 3 %.</li>
<li>k_β = 0 → zero eigenvalue: go-to-goal, heading free. k_α &lt; k_ρ → unstable oscillation (loops).</li>
<li>Strong stability (k_α + 5/3 k_β − 2/π k_ρ &gt; 0) is about large errors: set D is locally the fastest but α reaches 83°.</li>
<li>The slowest mode sets the heading error left at the stop: τ_β = 4.9 s → 15° for set A.</li>
<li>Digits: turn in place at the vertices (1.9 cm), the pure pose law swings 21 cm out.</li>
<li>EKF: K = [P02, P12, P22]/(P22 + R); the gyro corrects x and y through P02, P12. Update only on a new sample.</li>
<li>±2√S checks the tuning, but cannot see a constant gyro bias.</li>
</ol></div>
</div>
<div>
{table(['file', 'what'], [
    ['lab13_real.qrs / lab13_sim.qrs', 'block programs: robot / 2D model'],
    ['Lab13_move_to_pose.ipynb', 'Colab: all derivations, plots, tables, real-run section'],
    ['sim_logs/', '2D-model logs + true pose (*_truth.csv)'],
    ['scripts/make_programs.py', 'builds both .qrs from one spec'],
    ['scripts/run_sim_experiments.py', 'all 2D-model runs'],
    ['README.md', 'program, settings, instructions, results'],
    ['../../Defense/defense_booklet_weeks13-14.pdf', 'questions and answers for the defense'],
])}
<div class="note blue small"><b>Log columns:</b> t, ts, i, mode, encL, encR, gz, x, y, course, course_odom, course_g,
P02, P12, P22, R, innov, S, newz, K02, K12, K22, rho, alpha, beta, thg, pL, pR — raw sensors included, so the filter
can be replayed with any Q, R.</div>
</div></div>''')

    render(pages, 'Lab 13 visual explanation', out_pdf, work)


if __name__ == '__main__':
    import sys
    build(LAB13 / 'lab13_visual_explanation.pdf', sys.argv[1] if len(sys.argv) > 1 else None)
