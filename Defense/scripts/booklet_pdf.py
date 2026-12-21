"""defense_booklet_weeks13-15.pdf: questions the professor may ask about Labs 13-15, each with a short answer first.

    python3 booklet_pdf.py          figures come from the executed notebooks, code from the .qrs files
"""
import sys

import diagrams as dg
import make_programs as mp
from common import LAB13, LAB14, LAB15, REPO, img, mat, nb_figures, page, table
from labpage import Book, Program, note, tile

NB13, NB14, NB15 = LAB13 / 'Lab13_move_to_pose.ipynb', LAB14 / 'Lab14_pure_pursuit.ipynb', LAB15 / 'Lab15_mapping.ipynb'
FOOT, FIRST = 'Defense booklet · weeks 13–15', 'dilyorm · Defense/defense_booklet_weeks13-15.pdf'
FMAT = mat([['1', '0', '−ds·sin θ'], ['0', '1', 'ds·cos θ'], ['0', '0', '1']])


def say(q, short, more='', cls=''):
    """a question, the answer to say first, then details"""
    return f'<div class="qa {cls}"><div class="q">{q}</div><p><b>Say:</b> {short}</p>' + (f'<p class="small muted">{more}</p>' if more else '') + '</div>'


def build(out, work=None):
    kal13, set13 = nb_figures(NB13, "innovation_plot(D91"), nb_figures(NB13, 'def law(')
    sweep, grid = nb_figures(NB14, 'LDS = ('), nb_figures(NB15, 'CELL = 0.05')
    P13 = Program(LAB13 / 'Moving_to_pose_91.qrs', mp.D13 / 'Moving_to_pose.qrs')
    P14 = Program(LAB14 / 'Square_pure_pursuit_91.qrs', mp.D14 / 'Square_pure_pursuit.qrs')
    P15 = Program(LAB15 / 'lidar_mapping_91.qrs', LAB13 / 'Moving_to_pose_91.qrs')
    b = Book(FOOT, FIRST); b.pages.append('')            # cover: written last, it needs the page numbers
    PG = {}

    def add(num, title, tag, body):
        PG[num] = len(b.pages) + 1; b.add(num, title, tag, body)

    # ------------------------------------------------------------------------------------------------ A Kalman filter
    add('A1', 'What does the Kalman filter solve?', 'asked in week 13', f'''
<div class="grid g2"><div>
{say('What does the Kalman filter solve?', 'It estimates something I cannot measure directly, here the pose x, y, θ. It combines a prediction from a model with a noisy measurement, weights both by their uncertainty, and also says how uncertain the result is.',
     'Formally: for a linear system with Gaussian noise it computes the estimate with the smallest mean squared error, step by step. It needs only the last estimate, not the whole history.')}
{say('Why not only the encoders or only the gyro?', 'Because they fail in different ways. Encoders are wrong when a wheel slips, the gyro course is wrong when its zero offset adds up over time.', '', 'o')}
{table(['', 'Encoders (odometry)', 'Gyro course'], [
 ['gives', 'x, y and θ', 'only θ'], ['error grows with', 'slip, mostly in turns', 'time (offset)'], ['my Lab 12 robot', 'heading up to 11° off', 'offset 0.17 °/s, removed before the drive'], ['role in the filter', '<b>prediction</b>', '<b>measurement z</b>']])}
{say('How often does it run?', 'Once per pass of the loop: every 10 ms in the 2D model, every 60–80 ms on the robot.', '', 'g')}
</div><div>
{img(dg.kalman_cycle())}
<p class="cap">One heading update. Blue: prediction. Orange: measurement. Green: the result lies between them, closer to the more certain one, and is narrower than both.</p>
{note('green', 'The two steps', '<b>1 · Predict</b> with the encoders. The uncertainty P <b>grows</b>.<br><b>2 · Update</b> with the gyro. The uncertainty P <b>shrinks</b>.')}
{note('blue', 'The gyro also corrects x and y', 'It measures only the heading. But a wrong heading also led to a wrong position. P02 and P12 remember by how much, so the update can correct x and y too.')}
</div></div>''')

    add('A2', 'Kalman gain of the linear filter', 'asked in week 13', f'''
<div class="grid g2"><div>
{say('What is the Kalman gain formula when the system is linear?', 'K = P⁻Hᵀ · (H P⁻ Hᵀ + R)⁻¹. In words: uncertainty of the prediction divided by uncertainty of prediction plus measurement.',
     'With one state and H = 1: <b>K = P⁻ / (P⁻ + R)</b>.')}
<div class="formula left"><span class="lbl">linear model</span>x<sub>k</sub> = F·x<sub>k−1</sub> + B·u<sub>k</sub> + w, &nbsp; w ~ N(0, Q)<br>z<sub>k</sub> = H·x<sub>k</sub> + v, &nbsp; v ~ N(0, R)</div>
<div class="formula left"><span class="lbl">1 · predict</span>x⁻ = F·x + B·u<br>P⁻ = F·P·Fᵀ + Q</div>
<div class="formula left"><span class="lbl">2 · update</span>ν = z − H·x⁻ &nbsp; (innovation)<br>S = H·P⁻·Hᵀ + R<br><b>K = P⁻·H<sup>T</sup>·S⁻¹</b><br>x = x⁻ + K·ν<br>P = (I − K·H)·P⁻</div>
</div><div>
{say('Where does this formula come from?', 'K is chosen so that the error after the update is as small as possible: the trace of P is minimal.',
     'P = (I−KH)P⁻(I−KH)ᵀ + KRKᵀ. Set the derivative of trace(P) with respect to K to zero: −2P⁻Hᵀ + 2K(HP⁻Hᵀ + R) = 0. Solve for K.', 'o')}
{table(['Case', 'K', 'What the filter does'], [['R → 0, perfect sensor', '1', 'takes the measurement'], ['R → ∞, useless sensor', '0', 'keeps the prediction'], ['P⁻ = R, both equally good', '0.5', 'takes the middle'],
 ['P⁻ → 0, sure of itself', '0', 'ignores the sensor']], right=(1,))}
{say('And in your program?', 'My sensor sees only θ, so H = [0 0 1]. Then S = P22 + R is one number and K = [P02, P12, P22] / S.', 'No matrix inverse is needed, only a division. That is why it fits into one block.', 'g')}
{say('Does the gain change?', 'With constant Q and R it settles after a few passes: 0.944 in Lab 13 and 0.404 in Lab 14.', '', 'y')}
{note('gray', 'Is the gain formula different for the EKF?', 'No, the formula is the same. F and H are then derivatives (Jacobians) of the nonlinear model.')}
</div></div>''')

    add('A3', 'Our filter, line by line', 'Kalman block of Lab 13', f'''
<div class="grid g2"><div>
{P13.card(8, 'Function', 'ds = path - prev_path', 'Kalman filter', '', pt=8.6)}
{note('blue', 'Order of the last three lines', '<code>P22</code> must be last. P02 and P12 still need the P22 from before the update.')}
{say('Is it a KF or an EKF?', 'An extended Kalman filter. x and y depend on cos θ and sin θ, that is not linear. The measurement θ is linear.', '')}
</div><div>
{table(['Formula', 'Block line'], [
 ['x⁻ = x + ds·cos θ', '<code>x = x + ds * cos(course)</code>'], ['P02⁻ = P02 − ds·sin θ·P22', '<code>P02 = P02 - ds * sin(course) * P22</code>'], ['P12⁻ = P12 + ds·cos θ·P22', '<code>P12 = P12 + ds * cos(course) * P22</code>'],
 ['P22⁻ = P22 + Q', '<code>P22 = P22 + Q</code>'], ['θ⁻ = θ + dθ', '<code>course = course + (course_odom − …)</code>'], ['ν = z − θ⁻', '<code>innov = course_gyro - course</code>'], ['S = H·P⁻·Hᵀ + R', '<code>S = P22 + R</code>'],
 ['K22 = P22⁻/S', '<code>P22 / S</code>'], ['θ = θ⁻ + K22·ν', '<code>course = course + P22 / S * innov</code>'], ['P22 = (1 − K22)·P22⁻', '<code>P22 = P22 - P22 / S * P22</code>']])}
{say('Why only three numbers of P?', 'K needs only the third column of P: P02, P12, P22. The others never enter the calculation, so the program does not compute them.', '', 'o')}
{say('Why is Q only added to P22?', 'The professor\'s program puts all model errors into the heading. That is the error that matters most: 1° moves the end of a 1 m stroke by 1.7 cm.', '', 'g')}
</div></div>''')

    add('A4', 'What is the matrix P?', 'asked in week 13', f'''
<div class="grid g2"><div>
{say('What is P? Explain.', 'P is the covariance matrix of the estimation error. It says how uncertain the filter is about x, y and θ, and how these errors belong together.',
     'P = E[(x − x̂)(x − x̂)ᵀ]. It is symmetric and never negative.')}
<div class="formula">P = {mat([['P00', 'P01', '<b>P02</b>'], ['P01', 'P11', '<b>P12</b>'], ['P02', 'P12', '<b>P22</b>']])}</div>
{table(['Entry', 'Meaning', 'Unit'], [['P00, P11', 'variance of the error in x, in y', 'm²'], ['<b>P22</b>', 'variance of the heading error', 'rad²'], ['P01', 'how the x and y errors belong together', 'm²'],
 ['<b>P02, P12</b>', 'how the error in x (y) belongs to the heading error', 'm·rad']])}
{say('How do I read a number of P?', 'Take the square root of the diagonal: that is the typical error.', 'Lab 13: P22 = 2.36e-5 rad² → √P22 = 0.0049 rad = <b>0.28°</b> after an update. At the start P22 = 1e-4 → 0.57°, because the robot is aimed by hand.', 'o')}
</div><div>
{say('When does P grow, when does it shrink?', 'It grows in the prediction, P⁻ = F·P·Fᵀ + Q, because the model is not perfect. It shrinks in the update, P = (I − K·H)·P⁻, because a measurement adds information.', '', 'g')}
{img(dg.filter_steps())}
<p class="cap">The first passes. Every pass goes up by Q and down by the update. After about 3 passes (Lab 13) or 6 passes (Lab 14) nothing changes any more.</p>
{say('Does P depend on the measured values?', 'P22 does not: only on P0, Q and R. P02 and P12 also depend on where the robot drives, but not on the innovation.', '', 'y')}
{say('Can the filter know x and y exactly?', 'No. Nothing measures x or y, so P00 and P11 only grow. That is why I measure the end point with a tape.', '', 'p')}
</div></div>''')

    add('A5', 'What is F?', 'asked in week 13', f'''
<div class="grid g2"><div>
{say('What is F?', 'F is the state transition matrix: how the state and its error go from one step to the next. In our EKF it is the derivative of the motion model, F = ∂f/∂x.', 'It is used in P⁻ = F·P·Fᵀ + Q.')}
<div class="formula left"><span class="lbl">motion model f (encoders)</span>x⁺ = x + ds·cos θ<br>y⁺ = y + ds·sin θ<br>θ⁺ = θ + dθ</div>
<div class="formula left"><span class="lbl">differentiate every row by x, y, θ</span>∂x⁺/∂θ = −ds·sin θ, &nbsp; ∂y⁺/∂θ = ds·cos θ<br>F = {FMAT}</div>
{say('What does the third column mean?', 'If the heading is wrong by δθ and the robot drives ds, the position is wrong by ds·δθ, sideways to the driving direction.', '', 'o')}
</div><div>
{heading_error()}
{say('Why are there ones on the diagonal?', 'An error in x stays an error in x. Driving does not make it better or worse.', '', 'g')}
{table(['Matrix', 'Size', 'What it is', 'In our program'], [['F', '3×3', 'model from step to step', 'inside the lines P02 and P12'], ['P', '3×3', 'uncertainty of the estimate', '<code>P02, P12, P22</code>'], ['Q', '3×3', 'new uncertainty per step', '<code>Q</code>, only for θ'],
 ['H', '1×3', 'what the sensor sees', '[0 0 1], so it does not appear'], ['R', '1×1', 'uncertainty of the sensor', '<code>R</code>'], ['K', '3×1', 'weight of the innovation', '<code>P02/S, P12/S, P22/S</code>']])}
{say('Show me F in your code.', 'The lines <code>P02 = P02 - ds * sin(course) * P22</code> and <code>P12 = P12 + ds * cos(course) * P22</code> are the third column of F·P·Fᵀ.', '', 'y')}
</div></div>''')

    add('A6', 'What is ±2√S in the innovation graph?', 'asked in week 13', f'''
{img(kal13[1])}<p class="cap">Lab 13, digits in the 2D model. The bursts are the turns on the spot.</p>
<div class="grid g2"><div>
{say('What is ±2√S?', 'S is the variance that the filter expects for the innovation. √S is its standard deviation. If Q and R are right, about 95 % of the innovations lie between −2√S and +2√S.',
     'Normal distribution: ±1√S contains 68 %, ±2√S 95.4 %, ±3√S 99.7 %.')}
<div class="formula">ν = z − θ⁻ &nbsp;&nbsp;&nbsp; S = P22⁻ + R</div>
{table(['Lab', 'P22⁻', 'R', 'S', '2√S'], [['13', '4.24e-4', '2.5e-5', '4.49e-4', '<b>2.4°</b>'], ['14', '0.0495', '0.073', '0.122', '<b>40°</b>']], right=(1, 2, 3, 4))}
</div><div>
{table(['What you see', 'What it means'], [['about 95 % inside, around 0', 'Q and R fit'], ['many outside', 'too sure of itself: Q or R too small'], ['all far inside', 'too careful: Q or R too large'], ['not around 0', 'something is biased, for example <code>r</code> or <code>B</code>']])}
{say('Your plot has 100 % inside. Is that good?', 'It is safe, but too careful. The 2D model has no slip, so the encoders are better than the filter believes.', 'On my two real Lab 12 logs the same filter gives 100 % and 99.8 %.', 'o')}
</div></div>
<div class="grid g2"><div>
{say('Can this test find a gyro offset?', 'No. With an offset of 0.5 °/s the course was 20° wrong and still 100 % were inside.', 'The filter follows the wrong gyro in small steps, so ν stays small. Only the calibration before the drive helps.', 'y')}
</div><div>
{say('Why is the band in Lab 14 so wide?', 'The values Q = 0.02 and R = 0.073 are only a ratio that gives a good gain. As real variances they are far too large, so there the band says nothing.', '', 'p')}
</div></div>''')

    add('A7', 'Draw the P02–P22 and K02–K22 plots', 'asked in week 13, needed in the report', f'''
{img(kal13[0], 'width:62%;margin:0 auto')}
<div class="grid g3">
{note('blue', 'P22 and K22', 'Start value, a quick jump in the first passes, then <b>constant</b>. K22 = 0.944.')}
{note('orange', 'P02 and K02', 'Change with −ds·<b>sin θ</b>. Zero on strokes along x, <b>negative</b> at +90°, <b>positive</b> at −90°.')}
{note('green', 'P12 and K12', 'Change with +ds·<b>cos θ</b>. <b>Positive</b> when driving forward along x, <b>negative</b> at 180°.')}
</div>
<div class="grid g2"><div>
{table(['Stroke of the digits', 'θ', 'P02, K02', 'P12, K12'], [['1: up the stem', '0°', '0', '+'], ['2: to the left', '90°', '−', '0'], ['3: back', '180°', '0', '−'], ['4: to the right', '−90°', '+', '0'], ['5: diagonal of the 1', '−45°', '+', '+'], ['6: down', '180°', '0', '−'], ['turn on the spot', '–', '0', '0']], right=(1, 2, 3))}
</div><div>
{say('How do you get the plots?', 'The robot logs only encoders, gyro and time. The notebook runs the same filter lines on the log and gets back every P and K.', 'That works because the filter has no random part.')}
{say('Why do K02 and P02 look the same?', 'K02 = P02/S and S is constant after the first passes. So it is the same curve with another scale.', '', 'o')}
{say('Why are they so small?', 'The gyro corrects the heading in every pass. A heading error never lives long enough to move the position much.', '', 'g')}
</div></div>''')

    add('A8', 'Best method and best way', 'two different questions, asked in week 13', f'''
<div class="grid g2"><div>
{say('What is the best <u>method</u> for a Kalman filter?', 'It depends on the system. Linear with Gaussian noise: the normal Kalman filter is optimal. Slightly nonlinear, like our robot: the extended Kalman filter. Strongly nonlinear: the unscented filter or a particle filter.')}
{table(['Method', 'Idea', 'When'], [['KF', 'exact', 'linear model'], ['<b>EKF</b> (ours)', 'straight line instead of the curve (Jacobian)', 'a little nonlinear, small steps'], ['UKF', 'sends a few chosen points through the model', 'more nonlinear, no derivatives'],
 ['particle filter', 'many random guesses', 'several possible places, needs much computing'], ['complementary filter', 'fixed weight chosen by hand', 'simple, Lab 11']])}
{note('green', 'Why the EKF is right here', 'In one pass the robot moves 1–2 cm. On such a short piece the curve is almost a straight line. Fast turns happen on the spot, where <code>ds</code> is about 0. And the whole filter is 16 short lines.')}
</div><div>
{say('What is the best <u>way</u> to do a Kalman filter?', 'First the model, then Q and R from measurements, then check the innovations. Not by guessing until the plot looks nice.', '', 'o')}
<ol style="padding-left:22px">
<li><b>Model:</b> choose state, motion model and measurement. Derive F and H.</li>
<li><b>R from the sensor:</b> let the gyro stand still and look at noise and offset (Labs 9 and 12).</li>
<li><b>Q from the model error:</b> how much can the wheels slip in one step?</li>
<li><b>P0:</b> how well do I know the start? Aimed by hand: about 0.6°.</li>
<li><b>Remove the offset</b> before the drive, or add it as a state.</li>
<li><b>Check:</b> are about 95 % of the innovations inside ±2√S, spread around 0?</li>
<li><b>Tune:</b> estimate too slow → larger Q. Estimate too noisy → larger R.</li>
<li><b>Log the raw values,</b> so that you can try other Q and R without driving again.</li></ol>
{note('yellow', 'My reading of the two questions', '<b>Method</b> = which kind of filter. <b>Way</b> = how to build and tune it. If the professor means something else, ask back: "Do you mean the type of the filter or how to tune it?"')}
{note('blue', 'If the way to calculate P is meant', 'P = (I−KH)P⁻(I−KH)ᵀ + KRKᵀ (Joseph form) is the safest: P stays symmetric and positive even with rounding errors. With three numbers the short form is enough.')}
{img(dg.gain_curve(), 'width:88%;margin:0 auto')}
<p class="cap">Only the ratio Q/R decides the final gain. Lab 13 trusts the gyro, Lab 14 mixes both.</p>
</div></div>''')

    add('A9', 'One pass by hand, and quick questions', 'Lab 13 values', f'''
<div class="grid g2"><div>
<p class="msg">Robot drives along x (θ = 0), ds = 1 cm, the gyro shows 1° more than predicted.</p>
<div class="formula left"><span class="lbl">predict</span>P12⁻ = 0 + 0.01 · 2.36e-5 = 2.4e-7<br>P22⁻ = 2.36e-5 + 4e-4 = <b>4.24e-4</b></div>
<div class="formula left"><span class="lbl">innovation variance and gain</span>S = 4.24e-4 + 0.25e-4 = 4.49e-4 &nbsp; (2√S = 2.4°)<br>K22 = 4.24 / 4.49 = <b>0.944</b><br>K12 = 2.4e-7 / 4.49e-4 = 5.3e-4 m/rad</div>
<div class="formula left"><span class="lbl">update, ν = 1° = 0.0175 rad</span>θ grows by 0.944 · 1° = <b>0.94°</b><br>y grows by 5.3e-4 · 0.0175 = 0.009 mm<br>P22 = (1 − 0.944) · 4.24e-4 = <b>2.36e-5</b></div>
<p>P22 is back at the value from before the pass. That is the steady state.</p>
<div class="formula left"><span class="lbl">steady state without trying</span>P⁻² − Q·P⁻ − Q·R = 0<br>P⁻ = ½·(Q + √(Q² + 4·Q·R)) = 4.24e-4</div>
{say('What is the innovation?', 'The measurement minus the prediction: the part that the prediction did not know.')}
</div><div>
{say('What if Q = 0?', 'The filter thinks its model is perfect. K goes to 0 and it stops listening to the gyro. In my Lab 12 hand-turn test a Q that was 0 while the robot stood still missed the turn.', '', 'o')}
{say('What if R = 0?', 'K22 = 1: the course is just the gyro course.', '', 'g')}
{say('Why do you wrap the innovation?', '359° and 1° differ by 2°, not by 358°. The line with <code>floor</code> puts every angle between −180° and +180°.', '', 'y')}
{say('Why is R constant? The gyro error grows with time.', 'Right, it is a simplification of the professor\'s program. With the offset removed and drives of 20–45 s it works well.', 'In Lab 12 I used an R that grows with time.', 'p')}
{say('How could the filter find the offset itself?', 'With a fourth state for the offset. When the encoders show no turn but the gyro does, the filter learns it.')}
{say('What is the link to Lab 11?', 'The complementary filter has a weight chosen by hand. The Kalman filter calculates the weight. When K has settled, both have the same form.', '', 'o')}
{say('Is the EKF optimal?', 'Not exactly, because of the linearisation. For our small steps the difference does not matter.', '', 'g')}
</div></div>''')

    # ------------------------------------------------------------------------------------------------ B move to pose
    add('B1', 'Move to pose: the law and why it is stable', 'Lab 13', f'''
<div class="grid g2"><div>{img(dg.move_to_pose(), 'width:60%;margin:0 auto')}
<div class="formula left"><span class="lbl">control law</span>v = k_ρ·ρ·cos α &nbsp;&nbsp;&nbsp; ω = k_α·α + k_β·β</div>
<div class="formula left"><span class="lbl">kinematics</span>ρ̇ = −v·cos α, &nbsp; α̇ = v·sin α/ρ − ω, &nbsp; β̇ = −v·sin α/ρ</div>
<div class="formula left"><span class="lbl">near the goal</span>A = {mat([['−k_ρ', '0', '0'], ['0', '−(k_α−k_ρ)', '−k_β'], ['0', '−k_ρ', '0']])}<br>(λ + k_ρ)·(λ² + (k_α−k_ρ)·λ − k_ρ·k_β) = 0</div>
{table(['Gains in 1/s', 'k_ρ', 'k_α', 'k_β'], [['2D model', '0.108', '1.745', '−0.698'], ['robot', '0.269', '3.464', '−1.386']], right=(1, 2, 3))}
<p class="cap">From motor % (40, 50, −20): times r·G for the speed, times 2·r·G/B for the turning.</p>
</div><div>
{say('What are ρ, α and β?', 'ρ is the distance to the point. α is how far I must turn to look at the point. β is how much the wanted heading differs from the line to the point.')}
{say('What does each gain do?', 'k_ρ: drive to the point. k_α: look at the point. k_β: bend the way so that the final heading fits.', '', 'o')}
{say('When is it stable?', 'k_ρ &gt; 0, k_β &lt; 0 and k_α &gt; k_ρ. Then all eigenvalues have a negative real part.', '', 'g')}
{say('And without oscillation?', '(k_α − k_ρ)² ≥ −4·k_ρ·k_β, then the eigenvalues are real.', '', 'y')}
{say('What is strong stability?', 'k_α + 5/3·k_β − 2/π·k_ρ &gt; 0. Then α stays inside ±90° and the robot never has to drive backward.', 'The original −30 gives −0.07 (2D model) and −0.17 (robot), my −20 gives +0.51 and +0.98.', 'p')}
{say('Why cos α in the speed?', 'If the point is beside the robot, cos α is 0: turn first, then drive.')}
{say('Three errors but two motors. How?', 'α and β share the steering. Driving forward changes both of them, so both can go to zero.', '', 'o')}
</div></div>''')

    add('B2', 'Move to pose: tests and corners', 'Lab 13', f'''
{img(set13[0], 'width:94%;margin:0 auto')}
{table(['Set', 'Gains (motor %)', 'Eigenvalues (1/s)', 'What happened'], [['<b>A</b>', '100, 50, −20', '−0.27, −1.34, −0.14', 'smooth, arrives with 11° left, as predicted'], ['<b>B</b>', '100, 50, 0', '−0.27, −1.48, <b>0</b>', 'reaches the point, heading 52° wrong: nobody controls β'],
 ['<b>C</b>', '100, 2, −20', '−0.27, <b>+0.10 ± 0.42j</b>', 'swings more and more, never arrives'], ['<b>D</b>', '100, 50, −50', '−0.27, −1.01, −0.46', 'heading good, but α goes up to 83° for a side goal']], hl=(0,))}
<div class="grid g2"><div>
{say('How did you check the theory?', 'I predicted τ<sub>ρ</sub> = 1/k_ρ = 3.72 s and measured 3.86 s in the log of the 2D model. For β: 7.12 s predicted, 7.37 s measured.')}
{say('Why does set A arrive with 11° error?', 'The heading fades more slowly than the distance. When the point is reached, some of β is left. The theory predicts the same 11°.', '', 'o')}
{say('Why do you turn on the spot at the corners?', 'So that the strokes stay straight. The robot arrives with the heading of the stroke and then turns to the next one.', '', 'g')}
</div><div>
{table(['Corner', 'RMS', 'Largest distance', 'Time'], [['<b>turn on the spot</b>', '0.7 cm', '1.5 cm', '42.6 s'], ['bisector', '3.2 cm', '6.6 cm', '38.2 s'], ['outgoing heading', '5.2 cm', '14.8 cm', '46.1 s']], right=(1, 2, 3), hl=(0,))}
{say('What is different on the real robot?', 'The motors need 0.25 s, one pass takes 60–80 ms and the wheels slip. The theory assumes fast motors and an exact pose.', '', 'y')}
{say('What stops the robot at the point?', '<code>distance &gt; threshold</code> is false at 3 cm. Then the If block goes to "turn on the spot" until the heading error is below 4°.', '', 'p')}
</div></div>''')

    # ------------------------------------------------------------------------------------------------ C pure pursuit
    add('C1', 'Pure pursuit: the arc and the damping', 'Lab 14', f'''
<div class="grid g2"><div>{img(dg.pure_pursuit(), 'width:80%;margin:0 auto')}
{say('Where does κ = 2·sin α / L_d come from?', 'The arc starts in my driving direction, so its centre is beside me at (0, R). The point (L_d·cos α, L_d·sin α) must lie on that circle.', 'Put it in: L_d² − 2·R·L_d·sin α = 0, so 1/R = 2·sin α / L_d.')}
<div class="formula left"><span class="lbl">wheels</span>ω = v·κ, &nbsp;&nbsp; v_r = v + ω·B/2, &nbsp;&nbsp; v_l = v − ω·B/2</div>
{say('B = 0.154 m and L_d = 0.05 m: what happens?', 'κ is at most 2/L_d = 40 1/m. The inner wheel then runs at −2.08·v, so backward. It starts at α &gt; 19°.', 'Condition: sin α &gt; L_d/B.', 'o')}
</div><div>
{say('Why is the damping 1/√2 for every speed?', 'v/L_d is in both terms and cancels.', '', 'g')}
<div class="formula left"><span class="lbl">e = distance to the path</span>ë + (2v/L_d)·ė + (2v²/L_d²)·e = 0<br>ω = √2·v/L_d, &nbsp; 2ζω = 2v/L_d &nbsp;→&nbsp; <b>ζ = 1/√2</b><br>λ = (v/L_d)·(−1 ± j)</div>
{say('Then why does a short L_d weave on the robot?', 'The formula assumes motors that react at once. Ours need 0.25 s. With L_d = 3 cm, L_d/v is also 0.25 s: the correction comes too late.', '', 'y')}
{say('What is L_d in one sentence?', 'After driving the way L_d, 37 % of the error is left.', '', 'p')}
{say('How do you find the lookahead point?', 'I cross a circle around the robot with the line of the stroke. That is a quadratic equation, and the larger root is the point in front.')}
<div class="formula left">P = P1 + t·(P2 − P1), &nbsp; |P − robot| = L_d<br>qa·t² + qb·t + qc = 0<br>t2 = (−qb + √disc) / (2·qa)</div>
{say('When does it take the next stroke?', 'When t2 &gt; 1: the point is past the end of the stroke. The number of the stroke only grows, so it cannot jump back.', '', 'o')}
</div></div>''')

    add('C2', 'Pure pursuit: choosing L_d, comparing methods', 'Lab 14', f'''
{img(sweep[0], 'width:96%;margin:0 auto')}
<div class="grid g2"><div>
{table(['L_d', 'Corner, largest cut', 'RMS', 'Time'], [['5 cm', '3.9 cm', '0.5 cm', '20.7 s'], ['<b>10 cm</b>', '5.6 cm', '1.0 cm', '19.7 s'], ['15 cm', '8.6 cm', '1.8 cm', '19.1 s'], ['25 cm', '16.4 cm', '4.1 cm', '17.8 s']], right=(1, 2, 3), hl=(1,))}
{say('Why did you take 10 cm?', 'Longer cuts the corners. 5 cm is a little better in the 2D model, but on the slow real motors it is close to weaving. 10 cm keeps a reserve.')}
{say('Why does it cut the corners?', 'The point is already on the next stroke while the robot is still about L_d before the corner.', '', 'o')}
</div><div>
{table(['Method, 2D model', 'Corner', 'RMS', 'Time'], [['<b>pure pursuit</b>', '5.6 cm', '1.0 cm', '<b>19.7 s</b>'], ['go to goal', '0.7 cm', '1.5 cm', '34.9 s'], ['move to pose + turn', '1.1 cm', '<b>0.7 cm</b>', '42.6 s']], right=(1, 2, 3), hl=(0,))}
{say('Which method for what?', 'Sharp corners: move to pose with a turn on the spot. Strokes and curves: pure pursuit, because the way between the points matters and it does not stop.', '', 'g')}
{say('What if the robot is far from the path?', 'Then the circle does not touch the line and <code>disc</code> is negative. <code>max(…, 0)</code> makes it 0, and the robot drives to the nearest point of the line.', '', 'y')}
{say('Why is the end condition not the distance to the last point?', 'The robot can pass the last point 3 cm beside it. Then the distance never gets small and it drives on for ever. The rest of the stroke always gets to 0.', '', 'p')}
</div></div>''')

    # ------------------------------------------------------------------------------------------------ D mapping
    add('D1', 'Mapping with the lidar', 'Lab 15, my own extension of lidar.qrs', f'''
<div class="grid g2"><div>{img(dg.beam_to_room(), 'width:62%;margin:0 auto')}
<div class="formula left"><span class="lbl">beam → point of the room</span>beam = course + l<sub>zero</sub> + l<sub>sign</sub>·j°<br>x_m = x + l<sub>x</sub>·cos(course) + d·cos(beam)<br>y_m = y + l<sub>x</sub>·sin(course) + d·sin(beam)</div>
{say('What does the lidar give?', '360 distances, one per degree. 0 means that nothing came back, so this beam is skipped.')}
{say('Why does the robot stand still for a scan?', 'All 360 beams use one pose. If the robot moves meanwhile, the walls bend.', '', 'o')}
{say('What is the difference between localization, mapping and SLAM?', 'Localization: map known, pose wanted. Mapping: pose known, map wanted. SLAM: both at the same time. My program does mapping with known poses.', '', 'g')}
</div><div>{img(grid[1], 'width:80%;margin:0 auto')}<p class="cap">Map after 7 scans in the 2D model. White: free, black: wall, grey: unknown.</p>
{say('What is an occupancy grid?', 'The floor is cut into cells of 5 cm. Each cell stores how likely it is occupied. A beam votes "free" for the cells it crosses and "occupied" for the cell at its end.')}
<div class="formula left">l = ln(p/(1 − p)) &nbsp;&nbsp; hit: l + 0.85 &nbsp;&nbsp; crossed: l − 0.41</div>
{say('Why log-odds?', 'Then new information is just added. 0 means unknown, plus means wall, minus means free.', '', 'y')}
{say('What matters most for a good map?', 'The course. 3° wrong moves a wall 2 m away by 10 cm.', 'Kalman pose: wall points typically 1.2 cm off. Same scans with a gyro offset of 0.5 °/s left in: 7.7 cm typically, and 5 % are more than 50 cm off.', 'p')}
{say('Why is there no obstacle avoidance?', 'The task text says "To be added". It would need only the newest scan: is something close in front? Then stop or steer away.', '', 'o')}
</div></div>''')

    # ------------------------------------------------------------------------------------------------ E code
    add('E1', 'Questions on the code: Lab 13', 'open the block and point at the line', f'''
<div class="grid g2"><div>
{P13.card(9, 'Function', 'bearing =atan2', 'Distance and angles', '', pt=8)}
{P13.card(12, 'Function', '-- turn on the spot', 'Turn on the spot', '', pt=8)}
{P13.card(11, 'Function', '-- control calc', 'Control law', '', pt=8)}
{note('gray', 'Colours', 'Orange lines are mine, the rest is the professor\'s text.')}
</div><div>
{say('Why atan2 and not atan?', 'atan2 looks at the signs of both numbers and gives the right quadrant, all 360°. atan gives only half of them.')}
{say('What does <code>a - 2 * pi * floor((a + pi) / (2 * pi))</code> do?', 'It subtracts full circles until the angle is between −180° and +180°.', '', 'o')}
{say('What does <code>sgn(turn) * max(k_alpha * abs(turn), u_turn)</code> do?', 'Turning power proportional to the error, but at least 15 %. With less power the motors only hum. <code>sgn</code> puts the direction back.', '', 'g')}
{say('Why does steer go to the left wheel with a minus?', 'Right wheel faster, left wheel slower: the robot turns left, the course grows.', '', 'y')}
{say('Why are there two loops?', 'The outer one counts the poses, <code>i &lt; 6</code>. The inner one runs until this pose is reached and the turn is done.', '', 'p')}
{say('Why <code>arrived</code>?', 'It remembers that the point was reached. Without it a small move during the turn could start the driving again.')}
{say('Why is the log written after the drive?', 'Writing to the file takes time. In Lab 12 one write inside the loop stopped the robot for 2.1 s.', 'So <code>str</code> grows in memory and is written once at the end. Price: if the program is stopped by hand, there is no log.', 'o')}
</div></div>''')

    add('E2', 'Questions on the code: Labs 14 and 15', 'open the block and point at the line', f'''
<div class="grid g2"><div>
{P14.card('8a', 'Function', 'x1 = X_ref[seg]', 'Lookahead point (Lab 14)', '', pt=7.8)}
{P14.card('8d', 'Function', 'kappa = 2', 'Arc and wheels (Lab 14)', '', pt=7.8)}
{P15.card('f', 'Function', 'd = scan[j]', 'Beam to a point (Lab 15)', '', pt=7.8)}
</div><div>
{say('Where do qa, qb, qc come from?', 'From |P1 + t·s − robot|² = L_d². Multiply out: the number at t² is s·s, at t it is 2·f·s, without t it is f·f − L_d².', 's = (dx, dy) is the stroke, f = (fx, fy) goes from the robot to the start of the stroke.')}
{say('What is K_pow?', 'It turns wheel speed into motor power: 1/(r·G). On the robot 1/(0.042·0.16) ≈ 150, so 0.12 m/s needs 18 %.', '', 'o')}
{say('What is <code>dist_goal = Ld - (t2 - 1) * sqrt(qa)</code>?', 'How much of the stroke is left for the robot. When the lookahead point is L_d past the end, the robot is at the end.', '', 'g')}
{say('Why <code>last_seg = 5</code> with 7 points?', '7 points make 6 strokes, and counting starts at 0.', '', 'y')}
{say('Why <code>d / 100</code>?', 'The lidar counts in centimetres, the program in metres.', '', 'p')}
{say('Why <code>prev_time = time()</code> after the scan?', 'The gyro course is speed × time. Without it the next pass would multiply the gyro value with the whole scan time.')}
{say('Why a subprogram?', 'It keeps the main diagram short and shows the new part in one block. It uses the same variables.', '', 'o')}
</div></div>''')

    add('E3', 'Questions on TRIK and on my changes', 'all labs', f'''
<div class="grid g2"><div>
{say('Which motor and encoder is which wheel?', 'M3 and E3 are the right wheel, M4 and E4 the left one.')}
{say('What is <code>gyroscope[2]</code>?', 'The turning speed around the vertical axis, in thousandths of a degree per second. [0] and [1] are the other two axes, [3] is the time stamp.', '', 'o')}
{say('What do <code>gs</code> and <code>dir</code> do?', '<code>gs</code> is the sign of the gyro: a left turn must count positive. <code>dir</code> is the sign of the motors: positive power must drive forward.', '', 'g')}
{say('How do you find the gyro offset?', 'The robot stands still, the program adds 100 readings, 10 ms apart, and takes the mean. In the loop it is subtracted.', 'One drive needs 20–45 s. 0.5 °/s would already be 10–20°.', 'y')}
{say('Why measure the time instead of assuming 5 ms?', 'The Timer waits 5 ms, but sensors and calculation need time too. One pass takes about 10 ms in the 2D model and 60–80 ms on the robot.', '', 'p')}
{say('Why <code>pi / 180</code>?', 'The encoders give degrees, sin, cos and the arc length need radians.')}
{say('Where does <code>r</code> = 4.2 cm and <code>B</code> = 19.4 cm come from?', 'From Lab 10, measured on the robot. The 2D model has 2.8 cm and 15.4 cm.', '', 'o')}
</div><div>
<p class="msg">What did you change in my program?</p>
{table(['Lab', 'New or changed', 'Unchanged'], [
 ['<b>13</b>', 'digits; gyro offset; turn on the spot; steering limit; k_β = −20; log after the drive; motors off', 'loop, gyro, odometry, Kalman filter, control law'],
 ['<b>14</b>', 'digits; gyro offset; L_d = 10 cm; K_pow calculated; end of the path; log after the drive; motors off', 'loop, Kalman filter, lookahead search, arc'],
 ['<b>15</b>', '<code>lidar.qrs</code> from Python to blocks; subprogram "Scan and map" in the Lab 13 program', 'all calculations of <code>lidar.qrs</code>, the driving of Lab 13']])}
{say('Why k_β = −20 and not −30?', 'With −30 the strong stability condition is just missed: 50 − 5/3·30 = 0, minus a bit for k_ρ. With −20 there is a clear reserve.')}
{say('Did you run it on the real robot?', '<i>Say what is true on that day.</i> Until you have driven: "The plots are from the TRIK 2D model. The filter I also tested on my real Lab 12 logs."', '', 'y')}
{say('What would you improve?', 'The gyro offset as a fourth state. Slower before sharp corners in Lab 14. Scan matching in Lab 15, so that the map also corrects the pose.', '', 'g')}
{say('Did you use AI help?', '<i>Answer honestly, and show that you understand every block.</i> Practise: open a block, cover the text of this booklet, and explain each line.', '', 'p')}
</div></div>''')

    # ------------------------------------------------------------------------------------------------ F sheets
    add('F1', 'Formula sheet', 'everything on one page', f'''
<div class="grid g2"><div>
<h4>Kalman filter, linear</h4>
<div class="formula left">x⁻ = F·x + B·u &nbsp;&nbsp;&nbsp; P⁻ = F·P·Fᵀ + Q<br>ν = z − H·x⁻ &nbsp;&nbsp;&nbsp; S = H·P⁻·Hᵀ + R<br><b>K = P⁻·H<sup>T</sup>·S⁻¹</b><br>x = x⁻ + K·ν &nbsp;&nbsp;&nbsp; P = (I − K·H)·P⁻</div>
<h4>Our filter</h4>
<div class="formula left">F = {FMAT} &nbsp; H = [0 0 1]<br>K = [P02, P12, P22] / (P22 + R)<br>about 95 % of ν inside ±2√S<br>P⁻ = ½·(Q + √(Q² + 4QR)) in the steady state</div>
<h4>Odometry and gyro</h4>
<div class="formula left">path = r·(θ<sub>r</sub> + θ<sub>l</sub>)/2 &nbsp;&nbsp; course = r·(θ<sub>r</sub> − θ<sub>l</sub>)/B<br>θ<sub>gyro</sub> ← θ<sub>gyro</sub> + (ω − offset)·Δt</div>
<h4>Mapping</h4>
<div class="formula left">beam = course + l<sub>zero</sub> + l<sub>sign</sub>·j°<br>x_m = x + l<sub>x</sub>·cos(course) + d·cos(beam)<br>y_m = y + l<sub>x</sub>·sin(course) + d·sin(beam)<br>l = ln(p/(1−p)), &nbsp; p = 1 − 1/(1 + e<sup>l</sup>)</div>
</div><div>
<h4>Move to pose</h4>
<div class="formula left">ρ = √(Δx² + Δy²)<br>α = atan2(Δy, Δx) − θ, &nbsp; β = θ<sub>g</sub> − θ − α<br>v = k_ρ·ρ·cos α, &nbsp; ω = k_α·α + k_β·β</div>
<div class="formula left">(λ + k_ρ)·(λ² + (k_α−k_ρ)·λ − k_ρ·k_β) = 0<br>stable: k_ρ &gt; 0, k_β &lt; 0, k_α &gt; k_ρ<br>no oscillation: (k_α−k_ρ)² ≥ −4·k_ρ·k_β<br>strong: k_α + 5/3·k_β − 2/π·k_ρ &gt; 0<br>time constant: τ = 1/|λ|</div>
<div class="formula left"><span class="lbl">motor % → 1/s</span>k_ρ·r·G, &nbsp;&nbsp; k_α·2rG/B, &nbsp;&nbsp; k_β·2rG/B</div>
<h4>Pure pursuit</h4>
<div class="formula left">κ = 2·sin α / L_d, &nbsp; ω = v·κ, &nbsp; v<sub>r,l</sub> = v ± ω·B/2<br>ë + (2v/L_d)·ė + (2v²/L_d²)·e = 0<br>ζ = 1/√2, &nbsp; λ = (v/L_d)·(−1 ± j)<br>inner wheel backward: sin α &gt; L_d/B<br>K<sub>pow</sub> = 1/(r·G)</div>
<div class="formula left"><span class="lbl">lookahead point</span>qa = s·s, &nbsp; qb = 2·f·s, &nbsp; qc = f·f − L_d²<br>t2 = (−qb + √(qb² − 4·qa·qc)) / (2·qa)</div>
</div></div>''')

    add('F2', 'Numbers and three short talks', 'learn this page last', f'''
<div class="grid g2"><div>
{table(['Number', '2D model', 'Real robot'], [['wheel radius r', '2.8 cm', '4.2 cm'], ['wheel distance B', '15.4 cm', '19.4 cm'], ['motor gain G', '0.096', '0.16 rad/s per %'], ['one pass of the loop', '10 ms', '60–80 ms'], ['motor lag', 'none', '0.25 s']], right=(1, 2))}
{table(['Kalman filter', 'Lab 13', 'Lab 14'], [['P22 at the start', '1e-4', '0.01'], ['Q', '4e-4', '0.02'], ['R', '2.5e-5', '0.073'], ['final K22', '0.944', '0.404'], ['2√S', '2.4°', '40°']], right=(1, 2))}
{table(['Result in the 2D model', ''], [['Lab 13: RMS, time', '0.7 cm, 42.6 s'], ['Lab 13: τ<sub>ρ</sub> theory / log', '3.72 s / 3.86 s'], ['Lab 14: RMS, time (L_d = 10 cm)', '1.0 cm, 19.7 s'], ['Lab 14: largest corner cut', '5.6 cm'], ['Lab 15: typical error of a wall point', '1.2 cm'], ['Lab 15: route, scans, cell', '7.0 m, 7, 5 cm']], right=(1,))}
{note('orange', 'After your real drives', 'Write your own numbers next to these: end point by tape, time, largest distance to the digits.')}
</div><div>
{note('blue', 'Lab 13 in one minute', '"The robot draws my digits 9 and 1. Every corner is a pose, a point and a heading. A Kalman filter tells the robot where it is: the encoders predict, the gyro corrects the heading. The law uses the distance and two angles. I made it linear near the goal and looked at the eigenvalues. They told me how four gain sets behave, and the 2D model did exactly that. I changed k beta from −30 to −20, because then the loop is strongly stable. At sharp corners the robot turns on the spot."', '')}
{note('green', 'Lab 14 in one minute', '"Same digits, same filter, but now the robot follows a line. It looks 10 cm ahead, finds that point with a quadratic equation, and drives an arc to it. The curvature is 2 sin alpha over L d. The damping is always one over root two, so L d only decides the scale. Short L d weaves because the motors are slow, long L d cuts corners. It is twice as fast as move to pose, but the corners are round."', '')}
{note('yellow', 'Lab 15 in one minute', '"The professor\'s lidar program was in Python, I rebuilt it in blocks. Then I put it into the Lab 13 program: the robot stops at some places and takes a scan. Every beam is turned by the course and shifted by the position. The notebook makes a grid with free, occupied and unknown cells. The map is only as good as the pose: with a gyro offset the walls smear."', '')}
{note('gray', 'If you do not know an answer', 'Say what you do know about it, and point at the formula or the block. "I am not sure, but I would check it in the log like this …" is a good answer.')}
</div></div>''')

    b.pages[0] = page(None, '', '', cover(PG), FIRST, 1)
    b.save('Defense booklet, weeks 13-15', out, work)


def heading_error():
    plt, np = dg.plt, dg.np
    fig, a = plt.subplots(figsize=(5.4, 2.1)); d = np.radians(16)
    dg.robot(a, 0, 0, 0, size=.1)
    dg.arrow(a, .08, 0, 0, 1.55, dg.C[0]); dg.arrow(a, .08, 0, d, 1.55, dg.C[1])
    a.text(.95, -.07, 'where the filter thinks it drives: ds', color=dg.C[0], ha='center', va='top', fontsize=9); a.text(.8, .33, 'where it really drives', color=dg.C[1], ha='center', fontsize=9, rotation=16)
    a.annotate('', xy=(1.68, .43), xytext=(1.68, 0), arrowprops=dict(arrowstyle='<->', color=dg.INK)); a.text(1.73, .21, 'error ds·δθ', fontsize=10, va='center')
    dg.angle_arc(a, .08, 0, 0, d, .5, dg.C[2], 'δθ', loff=1.14)
    a.set_xlim(-.15, 2.25); a.set_ylim(-.2, .55); a.set_aspect('equal'); a.axis('off')
    return img(dg.png(fig))


def cover(PG):
    row = lambda q, k: [q, f'<b>{k}</b>', str(PG[k])]
    return f'''
<div class="eyebrow">CS413 Robotics · defense of weeks 13, 14 and 15</div>
<h1>Defense booklet: questions and short answers</h1>
<p class="lead">Kalman filter, move to pose, pure pursuit, mapping and the block programs. Every answer starts with <b>Say:</b> one or two sentences to say first. The grey text below is for follow-up questions.</p>
<div class="grid g2"><div>
<h3>Asked in week 13 (from my friend)</h3>
{table(['Question', 'Part', 'Page'], [row('What does the Kalman filter solve?', 'A1'), row('What is the Kalman gain formula when it is linear?', 'A2'), row('What is the matrix P? Explain.', 'A4'), row('What is F?', 'A5'), row('What is ±2√S in the innovation graph?', 'A6'),
  row('Draw the P02–P22 and K02–K22 plots', 'A7'), row('What is the best method for a Kalman filter?', 'A8'), row('What is the best way for a Kalman filter?', 'A8')], right=(2,))}
{note('yellow', 'How to answer', '1 · the short answer. 2 · one formula. 3 · point at a plot or at the line in the block.')}
{note('orange', 'Be honest about the data', 'All plots are from the TRIK 2D model. Only the Kalman filter was also tested on real data: my two Lab 12 logs. The real drives of Labs 13–15 are still to be done.')}
</div><div>
<h3>What is inside</h3>
{table(['Part', 'Topic', 'Pages'], [['<b>A</b>', 'Kalman filter: purpose, gain, P, F, ±2√S, plots, method and way, one pass by hand', f'{PG["A1"]}–{PG["A9"]}'], ['<b>B</b>', 'Move to pose (Lab 13)', f'{PG["B1"]}–{PG["B2"]}'], ['<b>C</b>', 'Pure pursuit (Lab 14)', f'{PG["C1"]}–{PG["C2"]}'],
  ['<b>D</b>', 'Mapping (Lab 15)', str(PG['D1'])], ['<b>E</b>', 'Questions on the blocks, what I changed', f'{PG["E1"]}–{PG["E3"]}'], ['<b>F</b>', 'Formula sheet, numbers, short talks', f'{PG["F1"]}–{PG["F2"]}']], right=(2,))}
<div class="tiles" style="grid-template-columns:repeat(2,1fr)">
{tile('Kalman gain', 'K = P⁻Hᵀ/S', 'S = HP⁻Hᵀ + R', cls='')}
{tile('final K22', '0.94 / 0.40', 'Lab 13 / Lab 14')}
</div>
{note('blue', 'Plan for the last evening', '1 · read the three lab PDFs once. 2 · answer the questions of this booklet aloud, with the text covered. 3 · open each program in TRIK Studio and explain it block by block. 4 · page F2.')}
{note('gray', 'Open on the laptop', 'the three <code>_91_sim.qrs</code> programs in TRIK Studio and the three notebooks.')}
</div></div>'''


if __name__ == '__main__':
    build(REPO / 'Defense' / 'defense_booklet_weeks13-15.pdf', sys.argv[1] if len(sys.argv) > 1 else None)
