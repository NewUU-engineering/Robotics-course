"""lab14_visual_explanation.pdf: the block program of Lab 14 step by step, the theory behind it and the results.

    python3 lab14_pdf.py            figures come from the executed notebook, code from the .qrs files
"""
import sys

import diagrams as dg
import make_programs as mp
from blockmap import block_map, legend
from common import C, LAB14, img, nb_figures, table
from lab_labels import LAB14 as LABELS, LAB14SUB
from labpage import Book, Program, note, qa, steps, tile

NB = LAB14 / 'Lab14_pure_pursuit.ipynb'
REAL, ORIG = LAB14 / 'Square_pure_pursuit_91.qrs', mp.D14 / 'Square_pure_pursuit.qrs'


def build(out, work=None):
    F = {k: nb_figures(NB, m) for k, m in dict(path='def lookahead(', sweep='LDS = (', lag='def simulate(', cmp='RUNS = [', kal="SIM, KF); kalman_plots(d", model='END_MEAS').items()}
    P = Program(REAL, ORIG); b = Book('Lab 14 · Pure pursuit · digits 9 1', 'dilyorm · 14_Pure_pursuit_control/Lab14')

    b.add(None, '', '', f'''
<div class="eyebrow">CS413 Robotics · Lab 14 · TRIK robot</div>
<h1>Pure pursuit: chase a point that runs ahead on the path</h1>
<p class="lead">The robot draws <b>9</b> and <b>1</b> without stopping. It always looks at the point of the path that is <b>10 cm ahead</b> and drives the arc that leads there.
The program is the professor's <code>Square_pure_pursuit.qrs</code> with small changes.</p>
{steps([('x, y, θ', 'encoders + gyro<br>in a Kalman filter', 'Where am I?'), ('circle', 'radius L_d, crossing<br>with the stroke', 'Lookahead point'), ('arc', 'curvature<br>κ = 2·sin α / L_d', 'How sharp?'),
        ('v ± ω·B/2', 'left and right<br>wheel speed', 'Wheels'), ('t2 &gt; 1', 'point past the end:<br>next stroke', 'Corner')])}
<div class="grid g3">
 {note('blue', 'Question', 'How far ahead should the robot look, and is this better than driving from point to point?', '')}
 {note('orange', 'Method', 'Derive the arc, check the damping, try L_d = 5, 10, 15, 25 cm in the 2D model, then again with the slow motors of the real robot.', '')}
 {note('green', 'Answer in short', 'L_d = 10 cm. Shorter: the real robot weaves. Longer: it cuts the corners. Pure pursuit is twice as fast as move to pose but rounds the corners.', '')}
</div>
<h3>Result at a glance <span class="muted small">(TRIK 2D model, L_d = 10 cm, 0.12 m/s; the real drive is still to be done)</span></h3>
<div class="tiles">
 {tile('RMS distance to the digits', '1.0 cm', 'at most 3.1 cm away from a stroke', C[0])}
 {tile('corner cut, largest / mean', '5.6 / 3.5 cm', 'the robot turns before it reaches the corner', C[1])}
 {tile('time for both digits', '19.7 s', 'move to pose with turns: 42.6 s', C[2])}
 {tile('damping of the loop', 'ζ = 0.71', '1/√2 for every speed and every L_d')}
</div>''')

    b.add(1, 'The task: digits as a path', 'points, no headings', f'''
{img(F['path'][0], 'width:86%;margin:0 auto')}
<div class="grid g3">
{note('blue', 'The path', '7 points, 6 strokes, 2.52 m:<br><code>X_ref = {0, 0.6, 0.6, 0.3, 0.3, 0.6, 0}</code><br><code>Y_ref = {0, 0, 0.3, 0.3, 0, -0.3, -0.3}</code><br>x forward, y to the left. The first point is the start.')}
{note('green', 'No headings needed', 'In Lab 13 every corner was a pose. Here the robot only follows the line, the heading comes by itself.')}
{note('orange', 'What to see in the picture', 'The orange points are the lookahead points. They run along the stroke 10 cm ahead of the robot. At a corner they jump to the next stroke and the robot starts to turn early.')}
</div>''')

    b.add(2, 'The program as blocks', 'Square_pure_pursuit_91.qrs, positions as in TRIK Studio', f'''
{block_map(REAL, ORIG, LABELS)}
{legend()}
<div class="grid g3">
 {note('gray', 'Before the drive (1–3)', 'Reset the encoders, delete the old log, average the gyro at rest, set robot, path and L_d.')}
 {note('gray', 'One loop (4–10)', 'Every pass: gyro → odometry → Kalman filter → <b>pure pursuit</b> → log line → motors. One loop for the whole path, no stop at the corners.')}
 {note('gray', 'At the end (11–12)', 'Motors off, write the log to the file.')}
</div>''')

    b.add(3, 'The subprogram "Pure pursuit"', 'block 8 opened', f'''
<div class="grid" style="grid-template-columns:1fr 2.1fr"><div>{block_map(REAL, ORIG, LAB14SUB, sub=True, pad=(70, 26, 90, 30), style='width:86%;margin:0 auto')}</div><div>
{table(['Block', 'What it does', 'In words'], [
 ['<b>8a</b> lookahead point', 'crossing of the circle (robot, L_d) with the stroke', 'where is the point 10 cm ahead?'],
 ['<b>8b</b> If', '<code>(t2 &gt; 1) and (seg &lt; last_seg)</code>', 'has it passed the end of this stroke?'],
 ['<b>8c</b> next stroke', '<code>seg = seg + 1</code>', 'yes: the next pass uses the next stroke'],
 ['<b>8d</b> arc and wheels', 'α, κ, ω, wheel speeds, power', 'drive the arc to the point']])}
{note('blue', 'Why a subprogram?', 'It is the professor\'s structure: the main diagram shows the loop, the subprogram holds the new method. All variables are shared.')}
{note('green', 'Only one line is different here', 'In 8d the distance to the end is measured along the stroke (section 7). Everything else is the professor\'s text.')}
{note('yellow', 'Compared with Lab 13', 'Blocks 1–7 and 9–12 are the same as in Lab 13. "Distance and angles", "control law" and "turn on the spot" are replaced by this subprogram.')}
</div></div>''')

    b.add(4, "What I changed in the professor's program", 'and why', f'''
{table(['Block', "Professor's file", 'Mine', 'Why'], [
 ['<b>new</b> calibration (2)', '–', 'mean of 100 gyro values at rest; blocks from week 10', 'a gyro offset turns the course during the whole drive'],
 ['path (3)', 'square 0.5 m, <code>last_seg = 3</code>', 'digits 9 1, <code>last_seg = 5</code>', 'task'],
 ['robot values (3)', '<code>r = 0.028</code>, <code>B = 0.154</code>', 'robot: <code>r = 0.042</code>, <code>B = 0.194</code>', 'the course robot is larger than the 2D model'],
 ['<code>Ld</code> (3)', '0.15 m', '0.10 m', 'sections 12 and 13'],
 ['<code>K_pow</code> (3)', '200, "calibrate!"', '1/(r·G): robot 150, 2D model 372', 'then 0.12 m/s in the program is 0.12 m/s on the floor'],
 ['end of the path (8d)', 'distance to the last point', 'what is left of the last stroke', 'the robot can pass a point 3 cm beside it and would never stop; the end of a stroke is always reached'],
 ['log (9, 12)', 'written in every pass', 'collected in <code>str</code>, written once after the drive', 'in Lab 12 one write inside the loop froze the robot for 2.1 s'],
 ['motors (10, 11)', '<code>control_r</code>', '<code>dir * control_r</code>; motors off at the end', 'motor direction differs between the course robots'],
 ['removed', 'unused spiral points', '–', 'not used by the program']])}
<div class="grid g2">{note('green', 'What stayed the same', 'The main loop and its condition, odometry, the Kalman filter with its <code>P22</code>, <code>Q</code>, <code>R</code>, the lookahead search, the arc, the 4-column log.')}
{note('blue', 'Robot and 2D model', '<code>Square_pure_pursuit_91.qrs</code> is for the robot, <code>Square_pure_pursuit_91_sim.qrs</code> for the 2D model. They differ only in the values of block 3.')}</div>''')

    b.add(5, 'The settings', 'block 3', f'''
<div class="grid g2"><div>
{P.card(3, 'Function', 'last_seg = ', 'Settings', '', start='threshold =', stop='control_r', pt=8.0)}
</div><div>
{table(['Value', 'Meaning', 'If it is wrong'], [
 ['<code>Ld</code>', 'how far ahead the robot looks', 'short: weaves; long: cuts corners'],
 ['<code>v_pp</code>', 'speed of the robot, constant', 'fast: less time to react'],
 ['<code>K_pow</code>', 'motor % for a wheel speed of 1 m/s', 'only the speed is wrong, not the shape'],
 ['<code>last_seg</code>', 'number of the last stroke', 'points − 2, because strokes start at 0'],
 ['<code>threshold</code>', 'stop when so much of the path is left', '3 cm: the robot rolls on a little']])}
<div class="formula">K<sub>pow</sub> = 1/(r·G) = 1/(0.042·0.16) ≈ 150</div>
{note('blue', 'Example', 'v = 0.12 m/s → 0.12 · 150 = <b>18 %</b> on both motors when driving straight. G = 0.16 rad/s per % is the motor gain from my Lab 10–12 logs.')}
{note('gray', 'control_l = 0.0', 'The value itself is not used. TRIK Studio only needs to know that this is a number, otherwise it cannot generate the robot program.')}
</div></div>''')

    b.add(6, 'Lookahead point and next stroke', 'blocks 8a, 8b, 8c', f'''
<div class="grid g2"><div>
{P.card('8a', 'Function', 'x1 = X_ref[seg]', 'Lookahead point', '', pt=8.2)}
{P.card('8b', 'IfBlock', '', 'Past the end of the stroke?', '', key='Condition')}
{P.card('8c', 'Function', 'seg = seg + 1', 'Next stroke', 'The number only grows. So the search never jumps back and never gets stuck at a corner.')}
</div><div>{img(dg.lookahead_search(), 'width:96%;margin:0 auto')}
{note('blue', 'The equation', 'A point of the stroke is P1 + t·(P2 − P1). Its distance to the robot must be L_d. Squared, that is <code>qa·t² + qb·t + qc = 0</code>.')}
{note('yellow', 'Why the root with +√?', 'The line cuts the circle twice, behind and in front of the robot. The larger t is the point in front.')}
{note('orange', 'Robot too far away', 'If the robot is more than L_d away from the line there is no crossing. <code>disc</code> becomes 0 and the point is the nearest point of the line: the robot drives back to the path.')}
</div></div>''')

    b.add(7, 'Arc and wheels', 'block 8d', f'''
<div class="grid g2"><div>
{P.card('8d', 'Function', 'kappa = 2', 'Arc and wheels', '', pt=8.2)}
{table(['Line', 'Meaning'], [
 ['<code>alpha</code>', 'angle from the heading to the lookahead point, wrapped to ±180°'],
 ['<code>kappa</code>', 'curvature = 1/radius of the arc'],
 ['<code>dist_goal</code>', 'what is left of the stroke, used on the last one'],
 ['<code>omega</code>', 'turning speed: ω = v·κ'],
 ['<code>v_l, v_r</code>', 'the outer wheel has the longer way'],
 ['<code>control_l, control_r</code>', 'wheel speed → motor %']])}
</div><div>{img(dg.pure_pursuit(), 'width:88%;margin:0 auto')}
{note('green', 'My line: dist_goal', 'On the last stroke the lookahead point runs past the end. <code>(t2 − 1)·√qa</code> is how far. When it is L_d past the end, the robot itself is at the end.')}
{note('yellow', 'Only steering, no speed control', 'The speed is the same everywhere. That is why the robot does not stop at a corner, and why it cannot turn on the spot.')}
</div></div>''')

    b.add(8, 'The other blocks of the loop', 'the same as in Lab 13', f'''
<div class="grid g2"><div>
{P.card(5, 'Function', 'gyroscope[2] - g_gd', 'Gyro course', 'Turning speed × time, added up. <code>g_gd</code> is the offset measured before the drive.', pt=7.6)}
{P.card(6, 'Function', 'theta_l = encoder4', 'Odometry', 'Mean of the wheels = way, difference / B = rotation.', pt=7.6)}
{P.card(10, 'TrikV6EnginesForward', 'M3', 'Right motor M3 (left: M4)', 'Robot drives backward → <code>dir = −1</code>.', key='Power', pt=7.6)}
</div><div>
{P.card(7, 'Function', 'ds = path - prev_path', 'Kalman filter', 'Predict with the encoders, correct with the gyro course. Lines 2–7 predict, <code>innov</code> … <code>K22</code> compare, the last six lines correct.', pt=7.6)}
{P.card(9, 'Function', 'str = str ..', 'Log line', '', pt=7.6)}
</div></div>''')

    b.add(9, 'Theory 1: the arc through the point', 'question 1 of the lab', f'''
<div class="grid g2"><div>
<p class="msg">Which circle starts in my driving direction and goes through the lookahead point?</p>
<div class="formula left"><span class="lbl">1 · the point, seen from the robot</span>P = (L_d·cos α, L_d·sin α)</div>
<div class="formula left"><span class="lbl">2 · the circle touches the heading, so its centre is beside the robot</span>M = (0, R)</div>
<div class="formula left"><span class="lbl">3 · P lies on the circle: distance to M is R</span>(L_d·cos α)² + (L_d·sin α − R)² = R²<br>L_d² − 2·R·L_d·sin α = 0</div>
<div class="formula left"><span class="lbl">4 · solve for 1/R</span><b>κ = 1/R = 2·sin α / L_d</b></div>
</div><div>{img(dg.pure_pursuit(), 'width:88%;margin:0 auto')}
{note('blue', 'With numbers', 'L_d = 10 cm, α = 30°: κ = 2 · 0.5 / 0.1 = 10 1/m. The robot drives an arc with a radius of 10 cm.')}
{note('green', 'Special cases', 'α = 0: κ = 0, straight on. α = 90°: κ = 2/L_d, the sharpest arc.')}
</div></div>''')

    b.add(10, 'Theory 2: inner wheel backward?', 'question 3 of the lab', f'''
<div class="grid g2"><div>
<div class="formula left">v_r = v·(1 + κ·B/2)<br>v_l = v·(1 − κ·B/2)</div>
<p>The inner wheel stops when κ·B/2 = 1 and turns backward above that. With κ = 2·sin α / L_d:</p>
<div class="formula">inner wheel backward: &nbsp;sin α &gt; L_d / B</div>
{note('orange', 'Question 3: B = 0.154 m, L_d = 0.05 m', 'Largest curvature 2/L_d = <b>40 1/m</b>. κ·B/2 = 3.08, so the inner wheel runs at 1 − 3.08 = <b>−2.08·v</b>. It starts to turn backward at α &gt; <b>19°</b>.')}
{note('blue', 'In the program', 'With v = 0.12 m/s and K_pow = 150 the outer wheel may ask for 18 · 2.94 = 53 % on the robot (L_d = 10 cm). That is no problem for the motors.')}
</div><div>
{table(['Robot', 'L_d', 'largest κ', 'inner wheel then', 'backward for α above'], [
 ['<span class="nb">2D model</span>', '5 cm', '40', '−2.08 v', '19°'], ['<span class="nb">B = 15.4 cm</span>', '<b>10 cm</b>', '20', '−0.54 v', '40°'], ['', '15 cm', '13.3', '−0.03 v', '77°'], ['', '25 cm', '8', '+0.38 v', 'never'],
 ['<span class="nb">real robot</span>', '5 cm', '40', '−2.88 v', '15°'], ['<span class="nb">B = 19.4 cm</span>', '<b>10 cm</b>', '20', '−0.94 v', '31°'], ['', '15 cm', '13.3', '−0.29 v', '51°'], ['', '25 cm', '8', '+0.22 v', 'never']], right=(1, 2, 3, 4), hl=(1, 5))}
</div></div>''')

    b.add(11, 'Theory 3: why the damping is always 1/√2', 'question 2 of the lab', f'''
<div class="grid g2"><div>
<p>Straight path, small errors: <b>e</b> = distance to the path, <b>ψ</b> = heading error.</p>
<div class="formula left"><span class="lbl">driving with a wrong heading changes the distance</span>ė = v·ψ</div>
<div class="formula left"><span class="lbl">the lookahead point is on the path, L_d ahead; seen from the robot it is beside it by</span>y = −(e + L_d·ψ)</div>
<div class="formula left"><span class="lbl">sin α = y / L_d, so the arc turns the robot with</span>ψ̇ = v·κ = 2·v·y / L_d²</div>
<div class="formula left"><span class="lbl">both together</span>ë + (2v/L_d)·ė + (2v²/L_d²)·e = 0</div>
<div class="formula left"><span class="lbl">compare with ë + 2ζω·ė + ω²·e = 0</span>ω = √2·v/L_d &nbsp;&nbsp; <b>ζ = 1/√2 ≈ 0.71</b><br>λ = (v/L_d)·(−1 ± j)</div>
</div><div>
{table(['L_d', 'λ at 0.12 m/s', 'L_d/v', 'motor lag / (L_d/v)', 'expected'], [
 ['3 cm', '−4.0 ± 4.0j', '0.25 s', '<b>1.00</b>', 'weaves strongly'], ['5 cm', '−2.4 ± 2.4j', '0.42 s', '0.60', 'starts to weave'],
 ['10 cm', '−1.2 ± 1.2j', '0.83 s', '0.30', 'fine'], ['15 cm', '−0.8 ± 0.8j', '1.25 s', '0.20', 'fine'], ['25 cm', '−0.48 ± 0.48j', '2.08 s', '0.12', 'fine, cuts corners']], right=(1, 2, 3), hl=(2,))}
{note('green', 'What L_d means', 'The error fades like e<sup>−s/L_d</sup>, s = way driven. After 10 cm of driving 37 % of the error is left. The speed does not matter for the shape.')}
{note('orange', 'Then why does a short L_d weave?', 'The formula assumes motors that react at once. The real motors need 0.25 s. If L_d/v is not much longer than that, the correction comes too late.')}
</div></div>''')

    b.add(12, 'Trying four lookahead distances', 'TRIK 2D model, only Ld changed', f'''
{img(F['sweep'][0], 'width:96%;margin:0 auto')}
<div class="grid g32"><div>{table(['L_d', 'corner cut, largest', 'mean', 'RMS to the digits', 'largest distance', 'time', 'miss at the end'], [
 ['5 cm', '3.9 cm', '2.0 cm', '0.5 cm', '1.5 cm', '20.7 s', '1.5 cm'], ['<b>10 cm</b>', '5.6 cm', '3.5 cm', '1.0 cm', '3.1 cm', '19.7 s', '1.2 cm'],
 ['15 cm', '8.6 cm', '4.6 cm', '1.8 cm', '5.2 cm', '19.1 s', '0.9 cm'], ['25 cm', '16.4 cm', '7.5 cm', '4.1 cm', '9.3 cm', '17.8 s', '4.5 cm']], right=(1, 2, 3, 4, 5, 6), hl=(1,))}</div><div>
{note('blue', 'Long L_d', 'The robot turns when the point is on the next stroke, so about L_d before the corner. At 25 cm the 9 cannot be read any more.')}
{note('yellow', 'Is 5 cm the best then?', 'Here yes, because the 2D motors react at once and one pass takes 10 ms. The next section shows the real robot\'s side.')}
</div></div>''')

    b.add(13, 'The same with slow motors', 'computed, not a real run', f'''
{img(F['lag'][0], 'width:98%;margin:0 auto')}
<div class="grid g32"><div>{table(['L_d', 'corner cut, largest', 'RMS to the digits', 'way driven', 'time'], [
 ['3 cm', '12.4 cm', '2.6 cm', '<b>6.0 m</b>', '50.2 s'], ['5 cm', '1.9 cm', '1.1 cm', '2.6 m', '22.3 s'], ['<b>10 cm</b>', '3.5 cm', '1.1 cm', '2.5 m', '20.7 s'],
 ['15 cm', '5.8 cm', '1.7 cm', '2.4 m', '20.0 s'], ['25 cm', '12.6 cm', '3.8 cm', '2.2 m', '19.0 s']], right=(1, 2, 3, 4), hl=(2,))}
<p class="cap">The same equations with 78 ms per pass, 0.25 s motor lag and B = 19.4 cm. Without lag they give the 2D model\'s results (RMS within 0.15 cm).</p></div><div>
{note('orange', '3 cm', 'The robot weaves and drives 6.0 m instead of 2.5 m. That fits the table of section 11: L_d/v is as long as the motor lag.')}
{note('green', 'My choice: 10 cm', 'About 5 cm gives the same RMS, but it is close to weaving. 10 cm keeps a reserve if the motors are slower than I think.')}
</div></div>''')

    b.add(14, 'Three ways to draw the digits', 'question 4 of the lab', f'''
{img(F['cmp'][0], 'width:96%;margin:0 auto')}
<div class="grid g32"><div>{table(['Method (2D model)', 'corner, largest miss', 'RMS to the digits', 'largest distance', 'time'], [
 ['<b>pure pursuit</b>, L_d = 10 cm', '5.6 cm', '1.0 cm', '3.1 cm', '<b>19.7 s</b>'], ['go to goal (Lab 13, k_β = 0)', '0.7 cm', '1.5 cm', '3.0 cm', '34.9 s'],
 ['move to pose + turn on the spot', '1.1 cm', '<b>0.7 cm</b>', '1.5 cm', '42.6 s'], ['move to pose, bisector', '0.6 cm', '3.2 cm', '6.6 cm', '38.2 s']], right=(1, 2, 3, 4), hl=(0,))}</div><div>
{note('green', 'Which one for which part?', '<b>Corners:</b> move to pose with a turn on the spot, there the point and the heading matter. <b>Strokes and curves:</b> pure pursuit, there the way between the points matters.')}
{note('blue', 'Why is it faster?', 'The other laws slow down before every point (speed ∝ ρ). Pure pursuit keeps 0.12 m/s.')}
</div></div>''')

    b.add(15, 'Kalman filter: P and K plots', 'L_d = 10 cm, 2D model', f'''
{img(F['kal'][0], 'width:76%;margin:0 auto')}
<div class="grid g4">
{note('blue', 'P22, K22', 'Constant after a few passes: K22 = <b>0.404</b>. Per pass 40 % of the heading difference is taken from the gyro (Lab 13: 94 %).')}
{note('orange', 'P02, P12: the signs', 'P02 changes with −ds·sin θ, P12 with +ds·cos θ. On the first stroke (θ = 0) only P12 grows, on the second (90°) only P02, negative.')}
{note('green', 'No zero phases', 'In Lab 13 the curves were 0 in every turn on the spot. Here the robot never stops, so <code>ds</code> is never 0 for long.')}
{note('yellow', 'Only the ratio counts', 'Q/R decides K. Q = 0.02, R = 0.073 give the same K22 as Q = 0.0002, R = 0.00073.')}
</div>''')

    b.add(16, 'Innovation and ±2√S', "with the professor's values", f'''
{img(F['kal'][1])}
<div class="grid g3">
{note('orange', 'The band is ±40°', 'S = P22 + R = 0.12 rad² → 2√S = 40°. The real differences are about 1°. So 100 % inside says nothing here.')}
{note('blue', 'What are these Q and R?', 'No real sensor errors: √R = 15° would be a very bad gyro. They are a tuned <b>ratio</b>. The gain is fine, the band is not.')}
{note('green', 'How to make the band useful', 'Divide Q, R and P22 by the same number. K and the path stay the same, only the band gets narrower. Lab 13 uses values of a useful size (±2.4°).')}
</div>''')

    b.add(17, 'What to expect on the real robot', 'computer model, not a measurement', f'''
{img(F['model'][0], 'width:80%;margin:0 auto')}
<div class="grid g2"><div>
<p>I ran the blocks of the real program on a <b>computer model</b> of the robot: motor lag 0.25 s, 78 ms per pass, slip, gyro noise. The values come from my Lab 10–12 logs.</p>
{table(['Computer model', ''], [['time', '21 s'], ['corner cut, largest', '3.0 cm'], ['RMS / largest distance to the digits', '1.8 / 6.0 cm'], ['miss at the end', '2.1 cm'], ['speed (wanted 0.12)', '0.121 m/s'],
  ['30 runs with other motors, slip, loop times', 'all finished, corners ≤ 5.0 cm']], right=(1,))}</div><div>
{note('yellow', 'Difference to the 2D model', 'The robot turns later, because the motors are slow. So it cuts the corner less but swings out behind it.')}
<div class="todo small"><b>Still open (real robot):</b> drive, tape measurement, log <code>pp_91_real.txt</code>, video. This program has not driven on the real robot yet.</div>
</div></div>''')

    b.add(18, 'Run it on the robot', 'step by step', f'''
<div class="grid g2"><div>
<ol>
<li><b>Floor:</b> the same marks as in Lab 13: start cross, 0.6 m up, 0.3 m to the left, 0.3 m to the right. Free space about 1.2 × 1.2 m.</li>
<li><b>Open</b> <code>Square_pure_pursuit_91.qrs</code> in TRIK Studio, connect, choose the mode for the real robot.</li>
<li><b>Place</b> the middle of the wheel axle on the start, looking up the stem of the 9.</li>
<li><b>Start, hands off</b> for one or two seconds: gyro offset.</li>
<li><b>First check:</b> it drives <b>forward</b> and turns <b>left</b> shortly before the first corner.</li>
<li><b>Let it finish.</b> The log is written after the last stroke.</li>
<li><b>Measure</b> the end point with a tape.</li>
<li><b>Copy</b> <code>trajectory_data.txt</code>, save it next to the notebook as <code>pp_91_real.txt</code>, run the notebook.</li>
<li><b>Film</b> the run. If there is time: repeat with <code>Ld = 0.05</code> and <code>Ld = 0.15</code>.</li></ol>
</div><div>
{table(['What happens', 'What to change'], [
 ['drives backward', '<code>dir = −1</code>'], ['turns to the wrong side, drives in circles', '<code>gs = −1</code>; check that M3 is the right wheel'],
 ['weaves on the straight strokes', '<code>Ld = 0.15</code> or <code>v_pp = 0.08</code>'], ['cuts the corners too much', '<code>Ld = 0.07</code>'],
 ['stops in a corner, motors hum', '<code>v_pp = 0.15</code> (more power for the slow wheel)'], ['too fast or too slow', 'the notebook prints a better <code>K_pow</code>'],
 ['digits too long (too short)', 'make the wheel radius <code>r</code> larger (smaller)'], ['no log file', 'the program was stopped by hand; let it finish']])}
{note('gray', 'What to submit', '<code>Square_pure_pursuit_91_sim.qrs</code> (simulation), <code>Square_pure_pursuit_91.qrs</code> (robot), <code>Lab14_pure_pursuit.ipynb</code> (report and logs), this PDF, the video. Folder: <code>CS413 - Robotics/Lab14</code>.')}
</div></div>''')

    b.add(19, 'Questions the professor may ask', 'short answers', f'''
<div class="grid g2"><div>
{qa('1 · Where does κ = 2 sin α / L_d come from?', '<p>The arc touches my heading and goes through the point (L_d cos α, L_d sin α). Put the point into the circle with the centre (0, R) and solve for 1/R.</p>')}
{qa('2 · Why is the damping 1/√2 for every speed?', '<p>ω = √2·v/L_d and 2ζω = 2v/L_d. The factor v/L_d cancels. Speed and L_d change only how fast the error fades.</p>', 'o')}
{qa('3 · B = 0.154 m, L_d = 0.05 m?', '<p>κ is at most 40 1/m, the inner wheel then runs at −2.08·v. It turns backward for α above 19°.</p>', 'g')}
{qa('4 · Which method for corners, which for strokes?', '<p>Corners: move to pose with a turn on the spot. Strokes: pure pursuit.</p>', 'y')}
</div><div>
{qa('What if the robot is far away from the path?', '<p>No crossing: <code>disc</code> is set to 0 and the robot drives to the nearest point of the line.</p>', 'p')}
{qa('Why does it not need a heading?', '<p>The heading error is inside α. The robot turns until α = 0, then it drives along the path.</p>')}
{qa('Why does pure pursuit cut corners?', '<p>The lookahead point is on the next stroke while the robot is still L_d before the corner. Smaller L_d: less cutting.</p>', 'o')}
{qa('What did you change in my program?', '<p>Section 4: digits, calibration, L_d, K_pow, the end of the path, log after the drive. The method is yours.</p>', 'g')}
{qa('What would you improve?', '<p>Slow down before a sharp corner, or make L_d grow with the speed.</p>', 'y')}
</div></div>''')
    b.save('Lab 14: Pure pursuit, digits 9 1', out, work)


if __name__ == '__main__':
    build(LAB14 / 'lab14_visual_explanation.pdf', sys.argv[1] if len(sys.argv) > 1 else None)
