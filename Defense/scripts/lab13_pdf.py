"""lab13_visual_explanation.pdf: the block program of Lab 13 step by step, the theory behind it and the results.

    python3 lab13_pdf.py            figures come from the executed notebook, code from the .qrs files
"""
import sys

import diagrams as dg
import make_programs as mp
from blockmap import block_map, legend
from common import C, LAB13, code, img, mat, nb_figures, table
from lab_labels import LAB13 as LABELS
from labpage import Book, Program, note, qa, steps, tile

pi = dg.np.pi
NB = LAB13 / 'Lab13_move_to_pose.ipynb'
REAL, ORIG = LAB13 / 'Moving_to_pose_91.qrs', mp.D13 / 'Moving_to_pose.qrs'
X, Y = [.6, .6, .3, .3, .6, 0], [0, .3, .3, 0, -.3, -.3]
IN, OUT = [0, pi / 2, pi, -pi / 2, -pi / 4, pi], [pi / 2, pi, -pi / 2, -pi / 4, pi, pi]


def build(out, work=None):
    F = figs()
    P = Program(REAL, ORIG); b = Book('Lab 13 · Move to pose · digits 9 1', 'dilyorm · 13_Move-to-pose+Obstacle_avoidance/Lab13')

    b.add(None, '', '', f'''
<div class="eyebrow">CS413 Robotics · Lab 13 · TRIK robot</div>
<h1>Move to pose: drive to a point <i>and</i> arrive with the right heading</h1>
<p class="lead">The robot draws the last two digits of my ID, <b>9</b> and <b>1</b>. Every corner of the digits is a <b>pose</b>: a point plus a heading.
The program is the professor's <code>Moving_to_pose.qrs</code> with small changes.</p>
{steps([('1 s', 'stand still,<br>measure the gyro offset', 'Calibrate'), ('x, y, θ', 'encoders + gyro<br>in a Kalman filter', 'Where am I?'), ('ρ, α, β', 'distance and two angles<br>to the next pose', 'What is left?'),
        ('u = k·error', 'speed from ρ,<br>steering from α and β', 'Control law'), ('turn', 'on the spot to<br>the next stroke', 'At the corner')])}
<div class="grid g3">
 {note('blue', 'Question', 'Which gains bring the robot to the pose without oscillation, and how do I drive sharp corners with a law that was made for smooth arrivals?', '')}
 {note('orange', 'Method', 'Linearise the closed loop, read its eigenvalues, predict four gain sets, then check every prediction in the TRIK 2D model.', '')}
 {note('green', 'Answer in short', 'The 2D model confirmed all six predictions. With <code>k_beta</code> = −20 the loop is strongly stable (the original −30 sits exactly on the limit). A turn on the spot keeps the corners sharp.', '')}
</div>
<h3>Result at a glance <span class="muted small">(TRIK 2D model; the real drive is still to be done)</span></h3>
<div class="tiles">
 {tile('largest miss at a corner', '1.1 cm', 'turn on the spot, 6 poses, 42.6 s', C[0])}
 {tile('RMS distance to the digits', '0.7 cm', 'bisector 3.2 cm, outgoing heading 5.2 cm', C[0])}
 {tile('time constant of ρ, gain set A', '3.86 s', 'theory: 1/|λ₁| = 3.72 s', C[2])}
 {tile('innovations inside ±2√S', '100 %', 'also on two real Lab 12 logs (99.8–100 %)', C[2])}
</div>''')

    b.add(1, 'The task: digits as poses', 'point + heading', f'''
<div class="grid g2"><div>{img(dg.digits_poses(X, Y, IN, OUT))}</div><div>
<p>The robot starts at the bottom of the 9's stem, looking up the stem. That is the start frame: <b>x forward, y to the left</b>, θ counter-clockwise.</p>
{table(['i', 'x (m)', 'y (m)', 'arrive with', 'leave with', 'turn'], [
  ['0', '0.6', '0', '0°', '90°', '+90°'], ['1', '0.6', '0.3', '90°', '180°', '+90°'], ['2', '0.3', '0.3', '180°', '−90°', '+90°'],
  ['3', '0.3', '0', '−90°', '−45°', '+45°'], ['4', '0.6', '−0.3', '−45°', '180°', '−135°'], ['5', '0', '−0.3', '180°', '180°', '0°']], right=(0, 1, 2, 3, 4, 5))}
<p class="small muted">Path 2.52 m, total turning 450°. Poses 0–3 draw the 9, the way to 4 is the diagonal of the 1, 5 is the end of the 1.</p>
{note('blue', 'How the heading of a pose is found', '<code>θ = atan2(Δy, Δx)</code> of the stroke. <b>Arrive</b> uses the stroke that ends at the point, <b>leave</b> uses the stroke that starts there. At the last point both are the same.')}
{note('yellow', 'Why two headings?', 'The strokes meet at sharp corners. If the robot must already have the next heading when it arrives, it swings out before the corner (section 17). So it arrives straight and then turns on the spot.')}
</div></div>''')

    b.add(2, 'The program as blocks', 'Moving_to_pose_91.qrs, positions as in TRIK Studio', f'''
{block_map(REAL, ORIG, LABELS)}
{legend()}
<div class="grid g3">
 {note('gray', 'Before the drive (1–3)', 'Reset the encoders, delete the old log, average the gyro at rest, set robot, poses and gains.')}
 {note('gray', 'The loop (4–14)', 'Every pass: gyro → odometry → Kalman filter → distance and angles → drive <b>or</b> turn → log line → motors.')}
 {note('gray', 'After a pose (15) and at the end (16–17)', 'Next pose. After the last one: motors off, write the log to the file.')}
</div>''')

    b.add(3, "What I changed in the professor's program", 'and why', f'''
{table(['Block', "Professor's file", 'Mine', 'Why'], [
 ['<b>new</b> calibration (2)', '–', 'mean of 100 gyro values at rest; blocks from week 10 (<code>Base_observer.qrs</code>)', 'an offset of 0.5 °/s turned the course by 20° in the 43 s of the 2D model (section 21)'],
 ['settings (3)', 'square, <code>r</code>, <code>B</code> of the 2D model', 'digits 9 1, robot values, gains with names, <code>Theta_out</code>', 'task; a test changes one number in one block'],
 ['steering gain', '<code>30 * pose</code>', '<code>k_beta = −20</code>', '−30 is exactly on the strong-stability limit (section 13)'],
 ['inner loop (5)', '<code>distance &gt; threshold</code> and the angle test', '<code>(arrived == 0) or (abs(turn) &gt; eps_th)</code>', 'first reach the point, then finish the turn'],
 ['<b>new</b> If + turn (10, 12)', '–', 'drive while the point is far, else turn on the spot', 'sharp corners'],
 ['control (11)', 'no limit', 'steering limited to <code>u_max</code>', 'faster than 286 °/s the gyro is cut off and the course is lost'],
 ['log (13, 17)', 'written in every pass', 'collected in <code>str</code>, written once after the drive', 'in Lab 12 one write inside the loop froze the robot for 2.1 s'],
 ['motors (14, 16)', '<code>control_r</code>', '<code>dir * control_r</code>; motors off at the end', 'motor direction differs between the course robots'],
 ['removed', 'unused spiral points, marker block', '–', 'the marker exists only in the 2D model (kept in the <code>_sim</code> file)']])}
<div class="grid g2">{note('green', 'What stayed the same', 'The order of the blocks, the variable names, odometry, the whole Kalman filter with its <code>P22</code>, <code>Q</code>, <code>R</code>, the control law and the 4-column log.')}
{note('blue', 'Robot and 2D model', f'<code>Moving_to_pose_91.qrs</code> is for the robot, <code>Moving_to_pose_91_sim.qrs</code> for the 2D model. They differ only in the values of block 3 and in the marker block.')}</div>''')

    b.add(4, 'Before the drive', 'blocks 1–3', f'''
<div class="grid g2"><div>
{P.card(1, 'Function', 'P02 = 0.0', 'Filter start values', '<code>P22</code> = variance of the start heading: √0.0001 = 0.01 rad = 0.6°, the robot is aimed by hand. <code>Q</code> = how much one encoder step may be wrong, <code>R</code> = how much the gyro course may be wrong. <code>P02 = P12 = 0</code>: at the start the position errors do not depend on the heading error.')}
{P.card(2, 'Function', 'g_gd = gd', 'Gyro offset', 'A gyro at rest does not show exactly 0. The loop adds 100 readings (<code>gd</code>), this block takes the mean. <b>Do not touch the robot during this second or two.</b> My robot showed 0.17 °/s in Lab 12.')}
{note('blue', 'Units', 'The gyro gives thousandths of a degree per second, the encoders degrees of wheel rotation, <code>time()</code> milliseconds.')}
</div><div>
{P.card(3, 'Function', 'threshold = ', 'Settings', '', start='threshold =', stop='u_max', pt=8.0)}
</div></div>''')

    b.add(5, 'Two loops and the gyro course', 'blocks 4–6', f'''
<div class="grid g2"><div>
{P.card(4, 'PreconditionalLoop', 'i < ', 'Outer loop: every pose', 'Runs once per pose, <code>i</code> = 0 … 5. Arrays start at 0 in TRIK.', key='Condition')}
{P.card(5, 'PreconditionalLoop', 'eps_th', 'Inner loop: until this pose is reached', '<code>arrived</code> becomes 1 when the point is reached. Then the loop goes on until the heading error <code>turn</code> is below <code>eps_th</code> = 0.07 rad = 4°.', key='Condition')}
{P.card(15, 'Function', 'i = i +1', 'Next pose', 'Big start values, so that the loop does not end before the first new measurement.')}
</div><div>
{P.card(6, 'Function', 'gyroscope[2] - g_gd', 'Gyro course', '')}
<p>The gyro measures <b>how fast</b> the robot turns. Speed × time = angle, added up in every pass:</p>
<div class="formula">θ<sub>gyro</sub> ← θ<sub>gyro</sub> + ω · Δt</div>
<p class="small"><code>/1000</code> twice: thousandths of a degree → degree, ms → s. <code>pi/180</code>: degree → radian. The time step is measured, not assumed: one pass takes about 10 ms in the 2D model and 60–80 ms on the robot.</p>
{note('orange', 'gs: the sign of the gyro', 'A left turn must make the course grow. On the robot the gyro already does that (<code>gs = 1</code>), in the 2D model it is the other way round (<code>gs = −1</code>).')}
</div></div>''')

    b.add(6, 'Odometry', 'block 7, unchanged', f'''
<div class="grid g2"><div>
{P.card(7, 'Function', 'theta_l = encoder4', 'Odometry', '')}
<p>Each wheel rolled <code>angle · r</code>. The mean of both wheels is the way, the difference is the rotation:</p>
<div class="formula">path = r · (θ<sub>r</sub> + θ<sub>l</sub>) / 2<br>course<sub>odom</sub> = r · (θ<sub>r</sub> − θ<sub>l</sub>) / B</div>
</div><div>{img(dg.odometry())}
{note('blue', 'Why keep prev_path and prev_course_odom?', 'The encoders count from the start. The filter needs only the step since the last pass: <code>ds = path − prev_path</code>.')}
{note('orange', 'What odometry cannot see', 'Slip. In my real Lab 12 drives the encoder heading ended up to 11° away from the gyro. That is why the gyro corrects the course in the next block.')}
</div></div>''')

    b.add(7, 'Kalman filter', 'block 8, unchanged', f'''
<div class="grid g2"><div>
{P.card(8, 'Function', 'ds = path - prev_path', 'Kalman filter', '', pt=8.4)}
{img(dg.kalman_cycle(), 'width:92%;margin:0 auto')}
</div><div>
{table(['Lines', 'Step', 'In words'], [
 ['<code>x = … y = …</code>', '1 predict the pose', 'go <code>ds</code> in the direction of <code>course</code>'],
 ['<code>P02, P12, P22</code>', '2 predict P = F·P·Fᵀ + Q', 'the heading gets less certain; a wrong heading moves the position sideways'],
 ['<code>course = …</code>', '1 predict the heading', 'add the turn seen by the encoders'],
 ['<code>innov = …</code>', '3 innovation ν = z − θ', 'gyro course minus predicted course, wrapped to ±180°'],
 ['<code>S = P22 + R</code>', '4 its variance', 'uncertainty of prediction + of gyro'],
 ['<code>x + P02 / S * innov</code>', '5 update', 'K = [P02, P12, P22]/S: what part of ν goes into x, y, θ'],
 ['last three lines', '6 new P', 'after a measurement we know more, P gets smaller']])}
{note('green', 'In this lab', 'K22 = P22/(P22+R) = <b>0.944</b>: 94 % of every heading difference is taken from the gyro.')}
</div></div>''')

    b.add(8, 'Distance and angles', 'block 9', f'''
<div class="grid g2"><div>
{P.card(9, 'Function', 'bearing =atan2', 'Ref param calc', '', pt=8.2)}
{table(['Theory', 'Program', 'Meaning'], [
 ['ρ', '<code>distance</code>', 'how far is the point'], ['α', '<code>courseAngle</code>', 'how far must I turn to look at the point'],
 ['β', '<code>pose</code>', 'how far is the wanted heading from the line to the point'], ['–', '<code>turn</code> (new)', 'rotation still needed at the corner']])}
</div><div>{img(dg.move_to_pose())}
<div class="formula left">ρ = √((x<sub>g</sub>−x)² + (y<sub>g</sub>−y)²)<br>α = atan2(y<sub>g</sub>−y, x<sub>g</sub>−x) − θ<br>β = θ<sub>g</sub> − θ − α</div>
{note('yellow', 'Why the lines with floor?', '<code>a − 2π·floor((a+π)/2π)</code> puts an angle into −180° … +180°. Without it 350° would make the robot turn almost a full circle instead of −10°.')}
</div></div>''')

    b.add(9, 'Drive or turn', 'blocks 10–12', f'''
<div class="grid g2"><div>
{P.card(10, 'IfBlock', '', 'Is the point still far?', '<b>true:</b> drive (11). <b>false:</b> the point is reached, turn (12). Once <code>arrived</code> is 1 it stays 1, so the robot does not start driving again if the turn moves it a little.', key='Condition')}
{P.card(11, 'Function', '-- control calc', 'Control law', 'Speed is large far away and small near the point. <code>v_min</code> keeps the robot moving at the end. <code>cos(α)</code> stops it from driving away while it looks in the wrong direction. The steering is added to the right wheel and taken from the left one.')}
</div><div>
{P.card(12, 'Function', '-- turn on the spot', 'Turn on the spot', 'Same gain <code>k_alpha</code>, but only rotation: the wheels run in opposite directions. <code>u_turn</code> = 15 % is the smallest power that still turns the robot on the floor.')}
<div class="formula left"><span class="lbl">the law, in motor %</span>speed = (k_ρ·ρ + v<sub>min</sub>)·cos α<br>steer = k_α·α + k_β·β &nbsp; (at most ±u<sub>max</sub>)<br>left = speed − steer<br>right = speed + steer</div>
{note('orange', "The minus of k_beta", "With β &gt; 0 the wanted heading is to the left of the line. The robot must first swing to the <b>right</b> so that it can arrive turning left. So k_β is negative. The professor writes <code>− 30 * pose</code>, I write <code>k_beta = −20</code>.")}
</div></div>''')

    b.add(10, 'Log, motors, end', 'blocks 13–17', f'''
<div class="grid g2"><div>
{P.card(13, 'Function', 'str = str ..', 'Log line', 'Four numbers per pass: both encoders, gyro, time. <code>str</code> grows in memory during the drive.', pt=8.2)}
{P.card(14, 'TrikV6EnginesForward', 'M3', 'Right motor M3 (left: M4)', 'If the robot drives <b>backward</b>, set <code>dir = −1</code> in block 3. Nothing else changes.', key='Power')}
</div><div>
{P.card(16, 'TrikV6EnginesStop', '', 'Motors off', 'Without this block the last power would stay on.', key=None)}
{P.card(17, 'TrikWriteToFile', '', 'Write the log', 'Once, after the drive. Let the program finish by itself, otherwise there is no log.', key='Text')}
{log_rows()}
{note('green', 'Why four columns are enough', 'The filter has no random part. The notebook runs the same lines on the logged encoders and gyro and gets back x, y, course, P, K and the innovation of every pass.')}
</div></div>''')

    b.add(11, 'Theory 1: how ρ, α, β change', 'polar kinematics', f'''
<div class="grid g2"><div>
<p class="msg">The robot can only drive forward (v) and turn (ω).</p>
<div class="formula left"><span class="lbl">split the speed v into two directions</span>along the line: v·cos α &nbsp;→ ρ gets smaller<br>across the line: v·sin α &nbsp;→ the line turns by v·sin α/ρ</div>
<div class="formula left"><span class="lbl">polar kinematics</span>ρ̇ = −v·cos α<br>α̇ = (v/ρ)·sin α − ω<br>β̇ = −(v/ρ)·sin α</div>
<div class="formula left"><span class="lbl">control law</span>v = k_ρ·ρ·cos α<br>ω = k_α·α + k_β·β</div>
<div class="formula left"><span class="lbl">put the law into the kinematics: closed loop</span>ρ̇ = −k_ρ·ρ·cos² α<br>α̇ = k_ρ·sin α·cos α − k_α·α − k_β·β<br>β̇ = −k_ρ·sin α·cos α</div>
</div><div>{img(dg.move_to_pose())}
{note('blue', 'Where the minus of ω comes from', 'α = (direction of the goal) − θ. When the robot turns left, θ grows and α gets smaller by the same amount.')}
{note('green', 'The trick with ρ', 'v contains ρ, so v/ρ = k_ρ·cos α: the division by ρ is gone and nothing blows up at the goal.')}
</div></div>''')

    b.add(12, 'Theory 2: is it stable?', 'linearise, eigenvalues, three conditions', f'''
<div class="grid g2"><div>
<p>Near the goal the angles are small: sin α ≈ α, cos α ≈ 1. The closed loop becomes linear:</p>
<div class="formula">d/dt {mat([['ρ'], ['α'], ['β']])} = {mat([['−k_ρ', '0', '0'], ['0', '−(k_α−k_ρ)', '−k_β'], ['0', '−k_ρ', '0']])} {mat([['ρ'], ['α'], ['β']])}</div>
<div class="formula left"><span class="lbl">characteristic polynomial: det(λI − A) = 0</span>(λ + k_ρ) · (λ² + (k_α−k_ρ)·λ − k_ρ·k_β) = 0</div>
<div class="formula left" style="font-size:11.2pt"><span class="lbl">eigenvalues</span>λ₁ = −k_ρ<br>λ₂,₃ = −½·(k_α−k_ρ) ± ½·√((k_α−k_ρ)² + 4·k_ρ·k_β)</div>
{note('blue', 'What an eigenvalue tells', 'Each error fades like e<sup>λt</sup>. Negative: it fades with the time constant 1/|λ|. Positive: it grows. With an imaginary part: it swings.')}
</div><div>
{table(['Property', 'Condition', 'In words'], [
 ['stable', 'k_ρ &gt; 0<br>k_β &lt; 0<br>k_α &gt; k_ρ', 'turning to the goal must be faster than driving to it'],
 ['no oscillation', '(k_α−k_ρ)² ≥ −4·k_ρ·k_β', 'the roots are real'],
 ['strongly stable', 'k_α + 5/3·k_β − 2/π·k_ρ &gt; 0', 'α stays inside ±90°, the robot never has to drive backward']])}
{note('yellow', 'Why both coefficients must be positive', 'For λ² + bλ + c = 0 both roots are negative (or have a negative real part) exactly when b &gt; 0 and c &gt; 0. Here b = k_α − k_ρ and c = −k_ρ·k_β.')}
{note('gray', 'ρ goes its own way', 'The first row has no α or β: the distance fades with k_ρ alone. The heading part does not change that.')}
{note('orange', 'Limits', 'The matrix is valid only close to the goal, for fast motors, a short loop time and a correct pose. Section 22 checks each point for the robot.')}
</div></div>''')

    b.add(13, 'My gains in real units', 'from motor % to 1/s', f'''
<div class="grid g2"><div>
<p class="msg">The conditions compare k_ρ with k_α, so both must be in the same unit first.</p>
<p>A motor power u turns the wheel with G·u rad/s. The wheel radius r makes it a speed:</p>
<div class="formula left">v = r·G·u<sub>speed</sub> &nbsp;&nbsp;&nbsp; ω = (2·r·G/B)·u<sub>steer</sub></div>
{table(['', 'r', 'B', 'G (Lab 5, 10–12)', 'v per %', 'ω per %'], [['2D model', '2.8 cm', '15.4 cm', '0.096 rad/s', '0.0027 m/s', '0.035 rad/s'], ['real robot', '4.2 cm', '19.4 cm', '0.16 rad/s', '0.0067 m/s', '0.069 rad/s']])}
{note('blue', 'Example, 2D model', 'k_ρ = 40 % per m · 0.0027 = <b>0.108 1/s</b><br>k_α = 50 % per rad · 0.035 = <b>1.745 1/s</b><br>k_β = −20 · 0.035 = <b>−0.698 1/s</b>')}
</div><div>
{table(['Gains (motor %)', 'k_ρ', 'k_α', 'k_β', 'strong margin'], [
 ["2D model, professor's 40, 50, −30", '0.108', '1.745', '−1.047', '<b>−0.068</b>'], ['2D model, mine 40, 50, −20', '0.108', '1.745', '−0.698', '<b>+0.513</b>'],
 ["robot, professor's 40, 50, −30", '0.269', '3.464', '−2.078', '<b>−0.171</b>'], ['robot, mine 40, 50, −20', '0.269', '3.464', '−1.386', '<b>+0.984</b>']], right=(1, 2, 3, 4), hl=(1, 3))}
{note('green', 'Why −20 and not −30', '50 − 5/3·30 = 0, so with −30 only the negative term −2/π·k_ρ is left: the margin is below zero on every robot. With −20 it is clearly positive.')}
{note('orange', 'The extra 20 % (v_min)', 'speed = 40·ρ + 20. That acts like a larger k_ρ near the point: k_ρ + v₀/ρ. It stays below k_α until ρ = 3.3 cm in the 2D model and 4.2 cm on the robot. The point counts as reached at 1 cm (2D model) and 3 cm (robot), so the last centimetres are not covered by the theory. The runs show no problem there, because the robot already looks at the point.')}
</div></div>''')

    b.add(14, 'Four gain sets: predicted and simulated', 'test 1: go to (0.4, 0.4), heading 0°', f'''
{img(F['sets'][0])}
{table(['Set (motor %: k_ρ, k_α, k_β)', 'Eigenvalues (1/s)', 'Prediction', 'Time 2D', 'Heading error at the point', 'Largest&nbsp;|α|'], [
 ['<b>A</b> 100, 50, −20', '−0.27, −1.34, −0.14', 'stable, no oscillation', '15.8 s', '+11° (predicted +11°)', '45°'],
 ['<b>B</b> 100, 50, 0', '−0.27, −1.48, <b>0</b>', 'reaches the point, heading not controlled', '15.5 s', '+52° (predicted +52°)', '45°'],
 ['<b>C</b> 100, 2, −20', '−0.27, <b>+0.10 ± 0.42j</b>', 'unstable, k_α &lt; k_ρ, growing oscillation', 'not reached', '–', '180°'],
 ['<b>D</b> 100, 50, −50', '−0.27, −1.01, −0.46', 'stable near the goal, not strongly stable', '17.2 s', '0° (predicted 0°)', '45°']], hl=(0,))}
<div class="grid g3">{note('blue', 'Grey = predicted', 'The prediction is the closed loop with my converted gains, computed step by step. The coloured line is the TRIK 2D model.')}
{note('orange', 'B: an eigenvalue of 0', 'With k_β = 0 nothing pulls β back. The robot drives straight to the point and keeps the heading it happens to have.')}
{note('yellow', 'For these tests v_min = 0', 'The theory has no extra 20 %, so the test programs switch it off. Everything else is the same program.')}</div>''')

    b.add(15, 'Time constants from the log', 'ρ(t), β(t) and 1/|λ|', f'''
<div class="grid g32"><div>{img(F['sets'][1])}{img(F['tau'][0])}</div><div>
<p class="msg">On a logarithmic axis e<sup>−t/τ</sup> is a straight line. Its slope gives τ.</p>
{table(['Set', 'τ_ρ theory', 'τ_ρ measured', 'τ_β theory', 'τ_β measured'], [['A', '3.72 s', '3.86 s', '7.12 s', '7.37 s'], ['B', '3.72 s', '3.71 s', '∞', '∞'], ['D', '3.72 s', '3.80 s', '2.16 s', '2.33 s']], right=(1, 2, 3, 4))}
{note('green', 'Result', 'Theory and log agree within 8 %. The heading fades more slowly than the distance in set A, so 11° are left when the point is reached.')}
{note('blue', 'In words', 'After one time constant 37 % of the error is left, after three 5 %.')}
</div></div>''')

    b.add(16, 'Strongly stable or not', 'test 2: go to (0.6, 0), heading 90°', f'''
{img(F['strong'][0])}
<div class="grid g3">{note('green', 'A: margin +0.41', 'α stays below 36°. The robot makes a gentle curve and arrives after 18.0 s.')}
{note('orange', 'D: margin −1.33', 'α goes to 83°, almost sideways, and the path is much longer. After 20 s the point is not reached.')}
{note('blue', 'What to remember', 'Eigenvalues describe the end of the motion. Strong stability describes the beginning, when the angles are still large.')}</div>''')

    b.add(17, 'Three ways through a corner', 'only the table of poses changes', f'''
{img(F['corners'][0], 'width:88%;margin:0 auto')}
{table(['Corner', 'Theta_ref / Theta_out', 'Largest miss at a corner', 'RMS to the digits', 'Largest distance', 'Time'], [
 ['<b>turn on the spot</b> (used)', 'arrive heading / leave heading', '1.1 cm', '<b>0.7 cm</b>', '1.5 cm', '42.6 s'],
 ['bisector', 'the middle of both, twice', '0.6 cm', '3.2 cm', '6.6 cm', '38.2 s'],
 ['outgoing heading', 'leave heading, twice', '0.9 cm', '5.2 cm', '14.8 cm', '46.1 s']], hl=(0,))}
<div class="grid g3">{note('green', 'Turn on the spot', 'Straight strokes and sharp corners. The robot stops for about 2 s at a corner.')}
{note('blue', 'Bisector', 'Fastest: the robot turns a little less but bulges out between the corners.')}
{note('orange', 'Outgoing heading', 'To arrive with the next heading it must swing out before the corner. The digit is hard to read.')}</div>''')

    b.add(18, 'Kalman filter: P and K plots', 'digits, 2D model', f'''
{img(F['kal'][0], 'width:76%;margin:0 auto')}
<div class="grid g4">
{note('blue', 'P22, K22', 'After a few passes both are constant. They depend only on P0, Q and R, not on the data: K22 = 0.944.')}
{note('orange', 'P02, P12: the signs', 'P02 changes with −ds·sin θ, P12 with +ds·cos θ. Stroke 1 (θ = 0): only P12, positive. At 90° only P02, negative. At 180° P12 is negative.')}
{note('green', 'Why filled areas?', 'The 2D sensors refresh every 20 ms, one pass takes 10 ms. Every second pass has <code>ds</code> = 0, the curve jumps to almost 0 and back.')}
{note('yellow', 'Why so small?', 'With 100 gyro updates per second a heading error never lives long enough to move the position. In a turn on the spot <code>ds</code> ≈ 0.')}
</div>''')

    b.add(19, 'The same filter on real sensor data', 'encoders and gyro of my real Lab 12 drive', f'''
<div class="grid g53"><div>{img(F['real'][0])}{img(F['real'][1])}</div><div>
{note('blue', 'What this is', 'The Lab 13 filter with its Q and R runs on the recorded log <code>kf_base1.txt</code>: real robot, another route, 28 s, 61 ms per pass.')}
{note('green', 'Result', '100 % and 99.8 % of the innovations are inside ±2√S in the two drives. The filter stays within 0.2° of the gyro, while the encoders drift up to 11° away.')}
{note('orange', 'Difference to the 2D model', 'P02 and P12 are about 10 times larger: a pass takes 6 times longer and the robot is faster, so <code>ds</code> per pass is larger. P22 and K22 are the same.')}
</div></div>''')

    b.add(20, 'Innovation and ±2√S', 'does the filter know how good it is?', f'''
{img(F['kal'][1])}
<div class="grid g2"><div>
<div class="formula left">ν = θ<sub>gyro</sub> − θ<sub>predicted</sub> &nbsp;&nbsp;&nbsp; S = P22 + R<br>√S = expected size of ν</div>
<p>If the filter's model is right, ν is random around 0 and about <b>95 %</b> of the values lie inside ±2√S (two standard deviations). Here S = 4.5e-4 rad², so 2√S = <b>2.4°</b>.</p>
{table(['What you see', 'What it means'], [['about 95 % inside', 'Q and R fit reality'], ['many outside', 'overconfident: Q or R too small'], ['always 100 %, far inside', 'too cautious: Q or R too large'], ['ν not around 0', 'something is biased, for example a wrong wheel radius']])}
</div><div>
{note('blue', 'The bursts in the plot', 'They are the turns on the spot. Encoders and gyro are read at slightly different moments, so in a fast turn they differ by about 1°.')}
{note('yellow', 'Honest reading', '100 % inside means that Q and R are cautious here. The 2D model has no slip, so the encoders are better than the filter believes.')}
{note('orange', 'What it cannot show', 'A constant gyro offset (section 21).')}
</div></div>''')

    b.add(21, 'What if? Changing Q, R and the gyro', 'the 2D log, filtered again', f'''
{img(F['what'][0], 'width:92%;margin:0 auto')}
<div class="grid g2"><div>{table(['Case', 'K22', 'course error at the end', 'inside ±2√S'], [
 ["professor's Q, R", '0.94', '−1.4°', '100 %'], ['R = 1e8: encoders only', '0', '0.0°', '100 %'], ['R = 1e-9: gyro only', '1', '−1.4°', '100 %'],
 ['<b>gyro offset 0.5 °/s</b>', '0.94', '<b>+19.9°</b>', '100 %'], ['gyro offset, R = 1', '0.02', '+19.7°', '100 %'], ['gyro offset, R = 1e8', '0', '0.0°', '100 %']], right=(1, 2, 3), hl=(3,))}</div><div>
{note('orange', 'The offset is invisible', 'The course is 20° wrong and all innovations are still inside the band. The filter follows the wrong gyro step by step, so it never notices. Only the calibration before the drive helps.')}
{note('yellow', 'Why not trust only the encoders?', 'In the 2D model nothing slips, so R = 1e8 looks best. On the real robot the encoder heading was up to 11° away from the gyro in Lab 12.')}
{note('blue', 'Q and R count per pass', 'Even K22 = 0.02 follows the gyro within half a second, because there are 100 passes per second.')}
</div></div>''')

    b.add(22, 'Which assumptions hold on the real robot?', 'question of the assignment', f'''
{table(['Assumption of the theory', 'Numbers', 'Does it hold?'], [
 ['the motor is much faster than the loop', 'motor lag 0.25 s, that is 4 1/s; fastest eigenvalue 3.1 1/s', '<b>no</b>: similar speed, the robot overshoots a little in turns'],
 ['the angles are small', 'steering is limited to 50 %', '<b>only near the goal</b>; strong stability covers large angles'],
 ['continuous time', '|λ|·Δt = 3.1 · 0.08 s = 0.25 (2D model 0.02)', '<b>acceptable</b>, not negligible'],
 ['the pose is exact', 'slip, gyro offset, 60–80 ms per pass', '<b>no</b>: the law brings the <i>estimate</i> to the goal; the robot is off by the filter error'],
 ['v = k_ρ·ρ', 'speed = 40·ρ + 20 %', '<b>until 4.2 cm</b> before the point']])}
<div class="grid g2"><div>{img(F['model'][0], 'width:80%;margin:0 auto')}</div><div>
<p class="msg">What to expect on the floor</p>
<p>I ran the blocks of the real program on a <b>computer model</b> of the robot (motor lag 0.25 s, about 70 ms per pass, slip, gyro noise; values fitted on my Lab 10–12 logs).
It is not a measurement.</p>
{table(['Computer model', ''], [['time', '17 s'], ['largest miss at a corner', '0.8 cm'], ['RMS to the digits', '0.9 cm'], ['30 runs with other motors, slip, loop times', 'all finished, corners ≤ 2.8 cm']], right=(1,))}
{note('yellow', 'Small waves after the corners', 'come from the motor lag: the wheels still turn when the program already wants to drive straight.')}
</div></div>''')

    b.add(23, 'Run it on the robot', 'step by step', f'''
<div class="grid g2"><div>
<ol>
<li><b>Floor:</b> mark the start cross and the corners: 0.6 m up, 0.3 m to the left, 0.3 m to the right. Free space about 1.2 × 1.2 m.</li>
<li><b>Open</b> <code>Moving_to_pose_91.qrs</code> in TRIK Studio, connect to the robot, choose the mode for the real robot.</li>
<li><b>Place</b> the middle of the wheel axle on the start, looking up the stem of the 9.</li>
<li><b>Start, hands off.</b> For the first one or two seconds the robot measures the gyro offset.</li>
<li><b>First check:</b> it must drive <b>forward</b> and turn <b>left</b> at the first corner. If not, see the table.</li>
<li><b>Let it finish.</b> The log is written after the last pose.</li>
<li><b>Measure</b> the end point with a tape (x forward, y to the left, from the start).</li>
<li><b>Copy</b> <code>trajectory_data.txt</code> from the robot, save it next to the notebook as <code>mtp_91_real.txt</code> and run the notebook.</li>
<li><b>Film</b> the run.</li></ol>
</div><div>
{table(['What happens', 'What to change'], [
 ['drives backward', '<code>dir = −1</code>'], ['turns to the wrong side and spins', 'swap the sign: <code>gs = −1</code>; check that M3 is the right wheel'],
 ['stops before a turn is complete, motors hum', '<code>u_turn = 20</code>'], ['swings around the heading at a corner', '<code>u_max = 40</code> or <code>eps_th = 0.1</code>'],
 ['digits too long (too short)', 'make the wheel radius <code>r</code> larger (smaller)'], ['the figure slowly rotates', 'the gyro offset is wrong: keep the robot still during calibration, start again'],
 ['no log file', 'the program was stopped by hand; let it finish']])}
<div class="todo small"><b>Still open (real robot):</b> drive, tape measurement, log <code>mtp_91_real.txt</code>, video. My Lab 12 robot had <code>dir = 1</code> and <code>gs = 1</code>; these are the values in the file. This program itself has not driven on the real robot yet.</div>
</div></div>''')

    b.add(24, 'Questions the professor may ask', 'short answers', f'''
<div class="grid g2"><div>
{qa('Why are there three error variables and only two motors?', '<p>v and ω are the two controls. ρ is handled by v. α and β share ω. That works because driving forward changes α and β too.</p>')}
{qa('Why must k_α be larger than k_ρ?', '<p>Driving toward the goal makes α grow (term k_ρ·α). The steering must be faster than that, otherwise α grows: set C.</p>', 'o')}
{qa('Why is k_β negative?', '<p>c = −k_ρ·k_β must be positive. In the picture: the robot has to swing out first to arrive with the right heading.</p>', 'g')}
{qa('What happens at ρ = 0?', '<p>α and β are not defined there (atan2 of 0, 0). So the program stops driving at <code>threshold</code> and only turns.</p>', 'y')}
</div><div>
{qa('What does ±2√S show?', '<p>The band in which about 95 % of the innovations must lie if Q and R are right.</p>', 'p')}
{qa('What is the gain in the steady state?', '<p>P⁻ solves P⁻² − Q·P⁻ − Q·R = 0. With Q = 4e-4, R = 2.5e-5: P⁻ = 4.24e-4, K22 = 4.24/(4.24+0.25) = 0.944.</p>')}
{qa('Why does the filter not repair a gyro offset?', '<p>The filter assumes errors with mean 0. A constant offset looks like a real rotation. It would need the offset as a fourth state, or a calibration.</p>', 'o')}
{qa('What did you change in my program?', '<p>Section 3: digits, calibration, turn on the spot, limit, k_β, log after the drive. Loop, filter and law are yours.</p>', 'g')}
{note('gray', 'What to submit', '<code>Moving_to_pose_91_sim.qrs</code> (simulation), <code>Moving_to_pose_91.qrs</code> (robot), <code>Lab13_move_to_pose.ipynb</code> (report with the stability analysis and the logs), this PDF, the video. Folder: <code>CS413 - Robotics/Lab13</code>.')}
</div></div>''')
    b.save('Lab 13: Move to pose, digits 9 1', out, work)



def log_rows():
    L = (LAB13 / 'sim_logs' / 'model_mtp_91_real.txt').read_text().split('\n')
    rows = [l.split(',') for l in L[60:63]]
    return table(['encoder left (°)', 'encoder right (°)', 'gyro (°/s · 1000)', 'time (ms)'], [[r[0], r[1], f'{float(r[2]):.0f}', r[3]] for r in rows], right=(0, 1, 2, 3)) + '<p class="cap">Three lines of a log (computer model).</p>'


def figs():
    m = dict(sets='def law(', corners='def follow(', tau='def slope(', real='def lab12_log', model='def robot_report', kal="innovation_plot(D91", strong='test2_{FILE[n]}_truth')
    F = {k: nb_figures(NB, v) for k, v in m.items()}
    F['what'] = nb_figures(NB, 'mtp_91_turn_truth.csv')
    return F


if __name__ == '__main__':
    build(LAB13 / 'lab13_visual_explanation.pdf', sys.argv[1] if len(sys.argv) > 1 else None)
