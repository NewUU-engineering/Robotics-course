"""defense_booklet_weeks13-14.pdf: questions and answers for the defense of Labs 13 and 14 (Kalman filter,
move to pose, pure pursuit, the block code)."""
import importlib.util

import diagrams as dg
from common import LAB13, LAB14, REPO, code, img, mat, nb_figures, page, render, table

spec = importlib.util.spec_from_file_location('lab13_programs', LAB13 / 'scripts' / 'make_programs.py')
P13 = importlib.util.module_from_spec(spec); spec.loader.exec_module(P13)
spec = importlib.util.spec_from_file_location('lab14_programs', LAB14 / 'scripts' / 'make_programs.py')
P14 = importlib.util.module_from_spec(spec); spec.loader.exec_module(P14)
NB13 = LAB13 / 'Lab13_move_to_pose.ipynb'
NB14 = LAB14 / 'Lab14_pure_pursuit.ipynb'
FOOT = 'Defense booklet · weeks 13–14 · Kalman filter, move to pose, pure pursuit'


def qa(q, say, more='', cls=''):
    """One question: q, the short answer to say first, then details."""
    m = f'<div class="small">{more}</div>' if more else ''
    return f'<div class="qa {cls}"><div class="q">{q}</div><div><b>Say:</b> {say}</div>{m}</div>'


def build(out_pdf, work=None):
    kal = nb_figures(NB13, 'state covariance P')
    test1 = nb_figures(NB13, "axs[0].set_title('2D model, test pose 1')")
    sweep = nb_figures(NB14, 'LDS = [3, 6, 10, 15, 25]')
    pages = []
    n = [0]

    def add(num, title, tag, body):
        n[0] += 1
        pages.append(page(num, title, tag, body, FOOT, n[0]))

    # ================================================================ cover
    add(None, '', '', f'''
<div class="eyebrow">CS413 Robotics · defense of weeks 13 and 14</div>
<h1>Defense booklet: Kalman filter, move to pose, pure pursuit</h1>
<p class="lead">Questions the professor may ask on the theory and on the code of Lab 13 (move to pose + EKF) and Lab 14
(pure pursuit + EKF). Every answer starts with <b>Say:</b> — one or two sentences to say first — then the details
and where it is in our program. The numbers are from our block programs in the TRIK 2D model.</p>
<div class="grid g2">
<div>
<h3>Asked at a defense of week 13 (from a classmate)</h3>
{table(['question', 'page'], [
    ['What does the Kalman filter solve?', 'A1 · p. 2'],
    ['What is the Kalman gain formula when the system is linear?', 'A2 · p. 3'],
    ['What is matrix P? Explain.', 'A4 · p. 5'],
    ['What is F?', 'A4 · p. 5'],
    ['What is ±2√S in the innovation graph?', 'A5 · p. 6'],
    ['Draw the K02–K22 and P02–P22 plots (in the report)', 'A6 · p. 7'],
    ['What is the best <i>method</i> for a Kalman filter?', 'A7 · p. 8'],
    ['What is the best <i>way</i> to do a Kalman filter (not the same question)?', 'A7 · p. 8'],
])}
<div class="note yellow small"><b>Strategy.</b> Say the short answer first, then one formula, then point at our plot or our
code line. If you do not know: say what you <i>do</i> know about it (e.g. "S is the innovation covariance, so the band
is the 95 % region") — it is better than silence.</div>
</div>
<div>
<h3>Contents</h3>
{table(['part', 'pages'], [
    ['A · Kalman filter: what it solves, linear KF and the gain, our EKF, P, F, ±2√S, the plots, best method / best way, worked example, quick questions', '2–9'],
    ['B · Move to pose: law, linearisation, eigenvalues, stability conditions, corners', '10–11'],
    ['C · Pure pursuit: curvature, damping 1/√2, lookahead distance, the search', '12'],
    ['D · The code, block by block: setup, calibration, sense, ekf, ctrl, lookahead, log, TRIK specifics', '13–15'],
    ['E · Formula sheet and the numbers to remember', '16–17'],
])}
<div class="note blue small"><b>Files to have open:</b> <code>Lab13/lab13_real.qrs</code> (or the 2D version) in TRIK Studio,
<code>Lab13_move_to_pose.ipynb</code> (sections 2, 4, 8), <code>Lab14_pure_pursuit.ipynb</code> (sections 1–5), and
the two <code>*_visual_explanation.pdf</code>.</div>
<div class="note orange small"><b>Be honest about the data.</b> The plots are from the TRIK 2D model running our block
programs (ideal gyro, no wheel slip). The real-robot runs are done with <code>lab13_real.qrs</code> /
<code>lab14_real.qrs</code>; their logs go into section 9 / 7 of the notebooks.</div>
</div></div>''')

    # ================================================================ A1 what it solves
    add('A1', 'What does the Kalman filter solve?', 'the problem, in our robot', f'''
<div class="grid g2">
<div>
{qa('What does the Kalman filter solve?',
    'It estimates a state we cannot measure directly (here the pose x, y, θ) from a model that predicts it and from '
    'noisy measurements, and it gives the best weighting of the two at every step together with how uncertain the '
    'estimate is (the covariance P).',
    'Formally: for a linear system with Gaussian noise, x<sub>k</sub> = F x<sub>k−1</sub> + B u<sub>k</sub> + w, '
    'z<sub>k</sub> = H x<sub>k</sub> + v, w ~ N(0, Q), v ~ N(0, R), it computes recursively the mean and covariance '
    'of x<sub>k</sub> given all measurements so far — the minimum-mean-square-error estimate. It needs only the last '
    'estimate (recursive): no history is stored.')}
{qa('Why do we need it in this lab — why not only the gyro, or only the encoders?',
    'Each sensor fails in a different way: odometry drifts with wheel slip, the integrated gyro drifts with time '
    '(noise and bias). The filter trusts each one where it is good.', '', 'o')}
{table(['', 'odometry (encoders)', 'gyro course (integrated)'], [
    ['error grows with', 'distance and turning (slip): Q ∝ wheel travel', 'time: R(t) = n2·t + sb2·t²'],
    ['good at', 'short term, straight lines', 'turns, short-to-medium term'],
    ['bad at', 'turns in place, slippery floor, held robot', 'long runs (bias drift)'],
    ['gives', 'x, y, θ (all three)', 'θ only'],
])}
</div>
<div>
{img(dg.kalman_cycle(), 'width:92%; margin:0 auto')}
<div class="cap">One update in 1-D: the prediction (odometry) and the measurement (gyro) are both Gaussians; the
update is a weighted mean, closer to the more certain one, and narrower than both.</div>
<div class="note green small"><b>The cycle every loop (10 ms in 2D, ≈ 80 ms on the robot):</b><br>
1 · <b>predict</b> with odometry: x⁻ = f(x, u), P⁻ = F P Fᵀ + Q — uncertainty grows.<br>
2 · <b>update</b> with the gyro: ν = z − H x⁻, K = P⁻Hᵀ(HP⁻Hᵀ + R)⁻¹, x = x⁻ + Kν, P = (I − KH)P⁻ — uncertainty
shrinks.</div>
<div class="note blue small"><b>Bonus:</b> because x and y errors are correlated with the θ error (P02, P12), the gyro
also corrects the position, although it measures only the heading.</div>
</div></div>''')

    # ================================================================ A2 linear KF + gain
    add('A2', 'The linear Kalman filter and the Kalman gain', '"What is the Kalman gain formula when it is linear?"', f'''
<div class="grid g2">
<div>
<div class="formula left"><span class="lbl">model (linear)</span>
x<sub>k</sub> = F x<sub>k−1</sub> + B u<sub>k</sub> + w<sub>k</sub>,&nbsp; w ~ N(0, Q)<br>
z<sub>k</sub> = H x<sub>k</sub> + v<sub>k</sub>,&nbsp; v ~ N(0, R)</div>
<div class="formula left"><span class="lbl">predict</span>
x̂⁻ = F x̂ + B u<br>P⁻ = F P Fᵀ + Q</div>
<div class="formula left"><span class="lbl">update</span>
ν = z − H x̂⁻ &nbsp;&nbsp;(innovation)<br>
S = H P⁻ Hᵀ + R &nbsp;&nbsp;(innovation covariance)<br>
<b>K = P⁻ Hᵀ S⁻¹ = P⁻ Hᵀ (H P⁻ Hᵀ + R)⁻¹</b><br>
x̂ = x̂⁻ + K ν<br>
P = (I − K H) P⁻ &nbsp;&nbsp;(Joseph form: (I−KH)P⁻(I−KH)ᵀ + K R Kᵀ)</div>
{qa('What is the Kalman gain formula when it is linear?',
    'K = P⁻Hᵀ(HP⁻Hᵀ + R)⁻¹: the predicted uncertainty seen through the measurement, divided by the total uncertainty '
    'of the innovation. Scalar case: K = P⁻/(P⁻ + R).',
    'In our filter H = [0 0 1], so HP⁻Hᵀ = P22⁻ and P⁻Hᵀ = third column of P⁻: '
    '<b>K = [P02, P12, P22]ᵀ / (P22⁻ + R)</b>.')}
</div>
<div>
{qa('Where does the formula come from?',
    'K is chosen to make the error covariance after the update as small as possible (minimum trace of P).',
    'P⁺ = (I−KH)P⁻(I−KH)ᵀ + KRKᵀ. d trace(P⁺)/dK = −2(HP⁻)ᵀ + 2K(HP⁻Hᵀ + R) = 0 → K = P⁻Hᵀ(HP⁻Hᵀ+R)⁻¹. '
    'For Gaussian noise this is also the exact conditional mean (Bayes rule with two Gaussians).', 'o')}
{qa('What happens to K at the limits?',
    'R → 0 (perfect sensor): K → H⁻¹ (scalar: K = 1), the estimate jumps to the measurement. R → ∞ or P⁻ → 0: '
    'K → 0, the measurement is ignored and we keep the prediction.',
    'In our log K22 ≈ 1 at the start (R(0) ≈ 1e-8: the gyro course is perfect at t = 0) and falls to ≈ 0.02 at 60 s '
    '(R has grown: the integrated gyro is now less trustworthy than odometry).', 'g')}
{qa('Is the gain constant?',
    'No: K changes every step with P⁻ and R. For a time-invariant system with constant Q and R it converges to a '
    'steady-state gain (that is what a complementary filter with a fixed K is).',
    'Lab 11 used a fixed K = 0.98 (τ = K·dt/(1−K)); the Kalman filter computes the weight from the uncertainties '
    'instead of fixing it by hand.', 'y')}
{qa('What are the dimensions?',
    'n = 3 states, m = 1 measurement: F, P, Q are 3×3, H is 1×3, R and S are 1×1, K is 3×1.',
    'Because S is a scalar, the matrix inverse is just a division: this is why the filter fits in a Function block.', 'p')}
</div></div>''')

    # ================================================================ A3 our EKF
    sense_ekf = P13.EKF
    add('A3', 'Our filter: the EKF of Labs 12–14', 'model, Jacobian, noise — and the code line for each', f'''
<div class="grid g2">
<div>
<div class="formula left"><span class="lbl">state, input, measurement</span>
x = [x, y, θ]ᵀ,&nbsp; u = (d_l, d_r) wheel arcs of this step,&nbsp; z = course_g = ∫ gyro rate dt</div>
<div class="formula left"><span class="lbl">motion model f (odometry), ds = (d_r + d_l)/2, dθ = (d_r − d_l)/B</span>
x⁺ = x + ds·cos θ,&nbsp; y⁺ = y + ds·sin θ,&nbsp; θ⁺ = θ + dθ</div>
<div class="formula left"><span class="lbl">Jacobian F = ∂f/∂x and measurement H = ∂h/∂x</span>
F = {mat([['1', '0', '−ds·sin θ'], ['0', '1', 'ds·cos θ'], ['0', '0', '1']])}&nbsp;&nbsp;
H = [0 &nbsp;0 &nbsp;1]</div>
<div class="formula left"><span class="lbl">noise</span>
Q: wheel slip, variance k2 per metre of travel of each wheel → σθ² = k2(|d_r|+|d_l|)/B²,
σ<sub>sθ</sub> = k2(|d_r|−|d_l|)/(2B)<br>
R(t) = n2·t + sb2·t² (+1e-8): angle random walk + bias instability of the integrated gyro (Lab 12)</div>
{table(['math', 'block line'], [
    ['P⁻ = F P Fᵀ + Q (3rd column)', '<code>P02 = P02 - ds*sin(course)*P22 + cos(course)*ssth</code>'],
    ['', '<code>P12 = P12 + ds*cos(course)*P22 + sin(course)*ssth</code>'],
    ['', '<code>P22 = P22 + sth2</code>'],
    ['ν = z − θ⁻ (wrapped)', '<code>innov = newz * atan2(sin(ei), cos(ei))</code>'],
    ['S = H P⁻ Hᵀ + R', '<code>S = P22 + R</code>'],
    ['K = P⁻ Hᵀ / S', '<code>K02 = P02 / S</code> … <code>K22 = P22 / S</code>'],
    ['P = (I − K H) P⁻', '<code>P22 = P22 - newz * K22 * P22</code> (and P02, P12)'],
])}
</div>
<div>{code(sense_ekf).replace('class="code"', 'class="code xs"')}
<div class="note blue small"><b>Why it is an EKF, not a KF:</b> f contains cos θ, sin θ — nonlinear in the state. We
linearise at the current estimate (F) to propagate P. The measurement is linear (H constant).
<b>Why only 3 numbers of P:</b> H takes the 3rd column, and F changes the 3rd column only through itself.</div>
</div></div>''')

    # ================================================================ A4/A5 P and F
    add('A4', 'What is matrix P? What is F?', 'the two questions about matrices', f'''
<div class="grid g2">
<div>
{qa('What is matrix P?',
    'P is the covariance matrix of the estimation error, P = E[(x − x̂)(x − x̂)ᵀ]: how uncertain the filter is about '
    'its own estimate. Diagonal = variances of x, y, θ; off-diagonal = how the errors are correlated.',
    'It is symmetric and positive semi-definite. √P22 is the standard deviation of the heading: P22 = 3.5e-5 rad² → '
    'σθ = 0.34° (our log at 20 s).')}
{table(['entry', 'meaning', 'unit'], [
    ['P00, P11', 'variance of the x, y error', 'm²'],
    ['P22', 'variance of the heading error', 'rad²'],
    ['P01', 'x–y error correlation', 'm²'],
    ['<b>P02, P12</b>', 'how the x / y error goes with the heading error', 'm·rad'],
])}
{qa('How does P change?',
    'It grows in the prediction (P⁻ = FPFᵀ + Q: the model is not perfect) and shrinks in the update '
    '(P = (I − KH)P⁻: the measurement adds information).',
    'P0 = the uncertainty at the start: we put the robot on the tape within ≈ ±1°, so P22_0 = 3e-4 rad² '
    '(σ = 1°); x and y start exact (0).', 'o')}
{qa('Why do P02 and P12 matter?',
    'They are what lets the gyro correct the position: K02 = P02/S, K12 = P12/S. If the heading was wrong while we '
    'drove, the position is wrong in a known direction; the update moves it back.',
    'P12 grows while driving along x (θ ≈ 0): a heading error δθ shifts the robot sideways by ds·δθ in y.', 'g')}
{qa('What happens to P00 and P11?',
    'They grow without bound: nothing measures x or y (the gyro measures θ only), so the position is not observable. '
    'That is why the robot cannot know its true end point; only a tape measurement shows it.', '', 'y')}
</div>
<div>
{qa('What is F?',
    'F is the state-transition matrix: how the state (and its error) moves from one step to the next. In the EKF it '
    'is the Jacobian of the motion model, F = ∂f/∂x, evaluated at the current estimate.',
    'In a linear KF it is the system matrix (x<sub>k</sub> = F x<sub>k−1</sub> + B u). It is used to propagate the '
    'covariance: P⁻ = F P Fᵀ + Q.')}
<div class="formula left"><span class="lbl">derivation from f</span>
∂x⁺/∂θ = −ds·sin θ,&nbsp; ∂y⁺/∂θ = ds·cos θ,&nbsp; ∂θ⁺/∂θ = 1, the rest identity →<br>
F = {mat([['1', '0', '−ds·sin θ'], ['0', '1', 'ds·cos θ'], ['0', '0', '1']])}</div>
{qa('What does F mean physically?',
    'A heading error δθ, after driving ds, becomes a position error (−ds sin θ·δθ, ds cos θ·δθ): perpendicular to the '
    'direction of travel. x and y errors just carry over (the 1s).',
    'This is how P22 "leaks" into P02, P12 while driving — the ramps in the P02, P12 plots.', 'o')}
{qa('What are Q and the noise Jacobian?',
    'Q is the covariance of the model error added each step. Our Q comes from wheel slip: each wheel arc has variance '
    'k2·|d|, mapped into x, y, θ by the Jacobian of f with respect to (d_l, d_r).',
    'Q = G Σ<sub>u</sub> Gᵀ, Σ<sub>u</sub> = diag(k2|d_l|, k2|d_r|). Turning in place: both wheels travel, ds ≈ 0 → '
    'large σθ², which is why P22 jumps at the turns in place (Lab 13).', 'g')}
{qa('What is H?',
    'H maps the state to what the sensor sees: the gyro course is θ, so H = [0 0 1]. It is constant (linear '
    'measurement).', '', 'p')}
</div></div>''')

    # ================================================================ A6 ±2√S
    add('A5', 'What is ±2√S in the innovation graph?', 'the consistency check', f'''
<div class="grid g2">
<div>{img(kal[1])}
<div class="cap">Lab 13, digits run in the 2D model: innovation (blue) and the ±2√S band; below, R(t) and P22.</div>
<div class="formula">ν = z − H x̂⁻ &nbsp;&nbsp;&nbsp; S = H P⁻ Hᵀ + R = P22⁻ + R &nbsp;&nbsp;&nbsp; ν ~ N(0, S) if the filter is right</div>
</div>
<div>
{qa('What is ±2√S?',
    'S is the variance the filter predicts for the innovation (prediction uncertainty P22⁻ plus measurement noise R). '
    '√S is its standard deviation, so ±2√S is the band where ≈ 95 % of the innovations should fall if Q, R and the '
    'model are right.',
    'For a Gaussian: ±1σ 68 %, ±2σ 95.4 %, ±3σ 99.7 %. At 20 s in our log: S = 3.44e-4 rad² → 2√S = 2.1°, '
    'ν = 0.38°.')}
{qa('How do you read the graph?',
    'Count the points outside the band and look at the shape of ν.', '', 'o')}
{table(['what you see', 'meaning', 'what to change'], [
    ['≈ 5 % outside, zero-mean, noise-like', 'consistent filter', 'nothing'],
    ['many points outside', 'over-confident: Q or R too small', 'increase Q (or R)'],
    ['all inside, ν ≪ band', 'pessimistic: Q or R too big', 'decrease them (ours in 2D: ideal gyro)'],
    ['ν drifts to one side', 'a model error: bias, wrong B, wrong r', 'calibrate / add a bias state'],
    ['spikes at turns', 'slip larger than Q assumes', 'Q larger when turning'],
])}
{qa('Why does the band widen with time?',
    'Because R(t) = n2·t + sb2·t² grows: the integrated gyro course gets less certain with time, so the filter '
    'expects larger innovations.', '', 'g')}
{qa('Can the band detect a gyro bias?',
    'No. In our replay with +0.5 °/s bias the heading drifted 31° and all innovations stayed inside: the estimate '
    'follows the biased gyro, so ν stays small. A bias is found by calibration or by a bias state, not by this test.',
    '', 'y')}
{qa('What is NIS?',
    'The normalised innovation squared ν²/S. For a consistent filter its mean is 1 (the number of measurements); '
    '|ν| ≤ 2√S is the same as NIS ≤ 4.', '', 'p')}
</div></div>''')

    # ================================================================ A7 plots
    add('A6', 'The P02–P22 and K02–K22 plots', 'Lab 13 digits run (2D model), gain set A, turn in place', f'''
<div class="grid g21">
<div>{img(kal[0])}
{code(chr(10).join([
    "d = pd.read_csv('mtp_91.txt', skiprows=1); d['t_s'] = d.t / 1000",
    "u = d.newz == 1                         # steps where the update ran",
    "fig, axs = plt.subplots(3, 2, sharex=True)",
    "for a, c in zip(axs[:, 0], ['P02', 'P12', 'P22']): a.plot(d.t_s, d[c]); a.set_ylabel(c)",
    "for a, c in zip(axs[:, 1], ['K02', 'K12', 'K22']): a.plot(d.t_s[u], d[c][u]); a.set_ylabel(c)",
]), '#')}
</div>
<div>
<div class="note green small"><b>P22</b> (rad²): starts at 3e-4 (±1° placement), drops at the first update (R ≈ 0
at t = 0). Steps up at each turn in place (both wheels travel → big Q), decays between them as the gyro updates
pull it down. Stays ≈ 1e-4 rad² (σ ≈ 0.6°).</div>
<div class="note blue small"><b>P02, P12</b> (m·rad): zero while driving straight with P22 small; after a turn
the heading uncertainty is large, and the next stroke turns it into position uncertainty: P02 when moving along y,
P12 when moving along x (sign = direction). Then they decay.</div>
<div class="note orange small"><b>K22</b> (no unit): ≈ 1 at the start → falls as R(t) grows, with small bumps at the
turns (P22⁻ up). It is the share of the gyro innovation put into θ.</div>
<div class="note yellow small"><b>K02, K12</b> (m/rad): copies of P02, P12 divided by S; how many metres x, y move per
radian of innovation. Non-zero only through the correlation.</div>
<div class="note gray small"><b>What to say if asked to draw them</b>: "P grows in prediction, shrinks in update;
P22 steps at turns; P02/P12 appear when we drive after a heading uncertainty; K22 = P22/(P22+R) goes from 1 to small
because R grows with time."</div>
</div></div>''')

    # ================================================================ A8 best method / best way
    add('A7', 'Best method and best way for a Kalman filter', 'two different questions', f'''
<div class="grid g2">
<div>
{qa('"What is the best method for a Kalman filter?"',
    'For a linear system with Gaussian noise, the Kalman filter itself is the optimal estimator (minimum mean-square '
    'error); for nonlinear systems there is no single best: EKF, UKF or a particle filter, chosen by how nonlinear '
    'and how non-Gaussian the problem is. For our robot the EKF is the right choice.',
    'Even without Gaussian noise the KF is the best <i>linear</i> unbiased estimator (BLUE).')}
{table(['method', 'idea', 'when'], [
    ['KF', 'exact for linear-Gaussian', 'linear model and measurement'],
    ['<b>EKF</b> (ours)', 'linearise f, h with Jacobians at the estimate', 'mildly nonlinear, small errors per step'],
    ['UKF', 'propagate 2n+1 sigma points, no Jacobians', 'stronger nonlinearity, no derivatives'],
    ['particle filter', 'many samples, any distribution', 'multi-modal (global localisation), more CPU'],
    ['error-state / indirect KF', 'filter the error, not the state', 'IMU navigation, attitude'],
    ['complementary filter', 'fixed gain, high-pass + low-pass', 'steady-state KF for 1-D, Lab 11'],
])}
<div class="note blue small"><b>Why EKF here:</b> f is nonlinear only through cos θ, sin θ and the errors per step are
tiny (millimetres, tenths of a degree), so linearising is accurate; the measurement is linear; and with H = [0 0 1]
the whole filter is a dozen lines in a Function block (3 numbers of P, a scalar S).</div>
</div>
<div>
{qa('"What is the best way to do a Kalman filter?" — the procedure',
    'Model first, then the noise from data, then check consistency with the innovations, and keep the numerics safe.',
    '', 'o')}
<ol class="small">
<li><b>Model:</b> choose the state, f (motion), h (measurement); derive F, H.</li>
<li><b>R from the sensor at rest</b> (Lab 9/12): gyro noise and bias drift → n2, sb2; do not guess.</li>
<li><b>Q from physics</b>: wheel slip proportional to distance (k2 per metre), larger when turning.</li>
<li><b>P0</b> from how well the start pose is known (placement ±1°).</li>
<li><b>Calibrate before</b> (gyro offset b0, 10 s still, two-stage mean) or add a bias state.</li>
<li><b>Check consistency:</b> ≈ 95 % of innovations inside ±2√S, zero-mean, white; in simulation compare with
the true pose (NEES).</li>
<li><b>Tune:</b> estimate lags / innovations too large → more Q; estimate noisy → more R.</li>
<li><b>Numerics:</b> wrap angles (atan2(sin, cos)), keep P symmetric and positive (Joseph form), use the
sensor's own timestamps for dt, update only when a new measurement arrives (our newz).</li>
<li><b>Log the raw data</b> (encoders, gz, ts) so the filter can be replayed offline with other Q, R.</li>
</ol>
<div class="note green small">Our program does all of these: calibration block, Lab 12 values for k2, n2, sb2, P0,
wrap with atan2, dt from the gyro clock, newz, and a log that replays to 1e-12°.</div>
</div></div>''')

    # ================================================================ A9 worked example + quick
    add('A8', 'A worked step, and quick Kalman questions', 'numbers from our Lab 13 log at t = 20 s', f'''
<div class="grid g2">
<div>
<div class="formula left"><span class="lbl">one update at t = 20 s (θ ≈ 176°, driving along −x)</span>
P22⁻ = 3.92e-5 rad² &nbsp; R = n2·20 + sb2·20² = 6e-7 + 3.04e-4 = 3.05e-4 rad²<br>
S = P22⁻ + R = 3.44e-4 rad² → 2√S = 2.1°<br>
K22 = 3.92e-5 / 3.44e-4 = <b>0.114</b>, &nbsp; K02 = 9.0e-5, K12 = −2.8e-4 m/rad<br>
ν = 0.38° → θ moves by K22·ν = 0.044°<br>
P22⁺ = (1 − 0.114)·3.92e-5 = 3.47e-5 rad² → σθ = 0.34°</div>
{qa('Q = 0?', 'The filter thinks the model is perfect: P → 0, K → 0, the measurements are ignored and it cannot follow '
    'slip — filter divergence ("smug" filter).', '', 'o')}
{qa('R = 0?', 'K22 = 1: the estimate is the gyro course (our replay "R tiny"). Any gyro error goes straight into θ.', '', 'g')}
{qa('Why does R grow with time here?', 'The "measurement" is the integral of the gyro rate. Integrating white noise '
    'gives a random walk (variance ∝ t), integrating a slowly wandering bias gives ∝ t². This is a simplification: '
    'the errors of successive z are correlated, which a textbook KF does not assume.', '', 'y')}
{qa('Why wrap the innovation?', 'θ and the gyro course are angles: 359° vs 1° is a 2° error, not 358°. atan2(sin e, cos e) '
    'maps any angle to (−π, π].', '', 'p')}
</div>
<div>
{qa('Difference between KF and EKF?', 'KF: linear f and h, exact. EKF: nonlinear f, h; it propagates the mean through f and '
    'the covariance through the Jacobian F (first-order approximation).')}
{qa('What is the innovation?', 'ν = z − Hx̂⁻: the part of the measurement the prediction did not explain — the "news". '
    'The update adds K·ν.', '', 'o')}
{qa('Why is K02 not zero if the gyro does not measure x?', 'Because the x error is correlated with the heading error '
    '(P02 ≠ 0): learning that θ was wrong also tells us how x is wrong.', '', 'g')}
{qa('How is it related to Lab 11?', 'The complementary filter course = K·(course + gyro_inc) + (1−K)·odom uses a fixed '
    'weight. The Kalman filter computes the weight each step from P and R; with constant Q and R it would converge to '
    'a fixed gain — a complementary filter.', '', 'y')}
{qa('Can the filter estimate the gyro bias?', 'Yes, with a 4th state b: θ̇ = gyro − b, b constant + small random walk. '
    'Then a second heading source (odometry when not slipping) makes b observable. Our 3-state filter cannot.', '', 'p')}
{qa('Why update only when newz = 1?', 'Using the same gyro sample twice counts one piece of information twice and shrinks '
    'P too much. In the 2D model the sensors refresh every 20 ms, the loop runs every 10 ms.', '')}
{qa('Is the EKF optimal?', 'No — only approximately (linearisation). It can diverge if the errors are large or P0 is too '
    'small. Here the steps are tiny, so it works well (estimate within 2 mm of the 2D truth).', '', 'o')}
</div></div>''')

    # ================================================================ B move to pose 1
    add('B1', 'Move to pose: the law and its linearisation', 'Lab 13 theory', f'''
<div class="grid g2">
<div>{img(dg.move_to_pose(), 'width:80%; margin:0 auto')}
<div class="formula">v = k_ρ ρ cos α &nbsp;&nbsp;&nbsp; ω = k_α α + k_β β</div>
<div class="formula left"><span class="lbl">polar kinematics</span>
ρ̇ = −v cos α,&nbsp; α̇ = v sin α / ρ − ω,&nbsp; β̇ = −v sin α / ρ</div>
<div class="formula left"><span class="lbl">linearised at the goal (cos α ≈ 1, sin α ≈ α)</span>
A = {mat([['−k_ρ', '0', '0'], ['0', '−(k_α − k_ρ)', '−k_β'], ['0', '−k_ρ', '0']])}&nbsp;
(λ + k_ρ)(λ² + (k_α − k_ρ)λ − k_ρ k_β) = 0</div>
</div>
<div>
{qa('What are ρ, α, β?', 'ρ = distance to the goal, α = angle from the robot heading to the goal direction (where to '
    'turn now), β = angle from the goal direction to the goal heading (how the final pose is turned).')}
{qa('What does each gain do?', 'k_ρ drives the distance down (speed), k_α turns the robot toward the goal, k_β (negative) '
    'turns the approach so the robot arrives with the right heading.', '', 'o')}
{qa('Stability conditions?', 'Local: k_ρ > 0, k_β < 0, k_α − k_ρ > 0. Real eigenvalues (no oscillation): '
    '(k_α − k_ρ)² ≥ −4k_ρk_β. Strong stability: k_α + 5/3·k_β − 2/π·k_ρ > 0 keeps α in (−90°, 90°].', '', 'g')}
{qa('Our gains and eigenvalues?', 'Set A: k_ρ = 0.42, k_α = 2.77, k_β = −1.04 1/s → λ = −2.15, −0.42, −0.20. '
    'τ_ρ = 1/0.42 = 2.4 s, τ_β = 1/0.20 = 4.9 s. Measured in 2D: 2.45 s and 4.96 s.', '', 'y')}
{qa('Why cos α in v?', 'If the goal is beside or behind (|α| ≈ 90°), cos α ≈ 0: turn first instead of driving away. '
    'Near the goal cos α ≈ 1, so the linear analysis is unchanged.', '', 'p')}
{qa('What does Brockett\'s condition say?', 'No smooth, time-invariant state feedback can stabilise a non-holonomic '
    '(differential-drive) robot to a pose. The polar law works because the coordinate change is singular at ρ = 0.')}
</div></div>''')

    # ================================================================ B move to pose 2
    add('B2', 'Move to pose: the experiments and corners', 'what we saw, and why', f'''
{img(test1[0], 'width:94%; margin:0 auto')}
<div class="grid g3" style="margin-top:4px">
<div>
{qa('What happened with k_β = 0 (set B)?', 'One eigenvalue is 0: β is not controlled. The robot goes straight to the '
    'point (go-to-goal) and keeps a 52° heading error.')}
{qa('With k_α < k_ρ (set C)?', 'k_α − k_ρ < 0: a complex pair with positive real part (+0.04 ± 0.66j): a growing '
    'oscillation — big S-curves, 26 s instead of 11 s.', '', 'o')}
</div>
<div>
{qa('Set D is not strongly stable — so what?', 'Locally it is the best (λ = −1.64, −0.71, −0.42: 0.6° final error), but '
    'for a 90° turned goal α reached 83°, near the ±90° where the robot would need to reverse.', '', 'g')}
{qa('Why does set A stop 15° off the heading?', 'The run stops at ρ < 2 cm after ≈ 6 s; with τ_β = 4.9 s about 30 % '
    'of the first β is still there.', '', 'y')}
</div>
<div>
{qa('Why turn in place at the vertices?', 'With the outgoing heading β starts at 90–135°: the robot swings 21 cm out. '
    'Turning in place first makes β ≈ 0 at every stroke: max 1.9 cm off the path.', '', 'p')}
{qa('How are gains converted to power?', 'Power % = wheel speed/(r·G) + DZ·sgn: K_ρ = k_ρ/(rG) = 76.9 %/m, '
    'K_α = k_α·B/(2rG) = 49.2 %/rad on the robot (G = 0.13 rad/s per %).')}
</div></div>''')

    # ================================================================ C pure pursuit
    add('C', 'Pure pursuit', 'Lab 14 theory', f'''
<div class="grid g3">
<div>{img(dg.pure_pursuit())}
{qa('Derive κ = 2 sin α / L_d.', 'The arc is tangent to the heading, so its centre is on the robot\'s y-axis at (0, R). '
    'The lookahead point (L_d cos α, L_d sin α) is on the circle: L_d² = 2 R L_d sin α → R = L_d/(2 sin α).')}
{qa('Wheel speeds?', 'ω = vκ, v_R,L = v ± ωB/2 = V(1 ± κB/2), both scaled down together if one exceeds VW.', '', 'o')}
</div>
<div>
{qa('Why is the damping 1/√2?', 'Straight path, small errors: ë + (2v/L_d)ė + (2v²/L_d²)e = 0 → ω_n = √2 v/L_d, '
    '2ζω_n = 2v/L_d → ζ = 1/√2 for any v, L_d. Roots (v/L_d)(−1 ± j).', '', 'g')}
{qa('Then why does a short L_d weave?', 'The analysis ignores the motor lag (T_m ≈ 0.25 s) and the 80 ms loop. When '
    'v/L_d approaches 1/T_m the delay removes damping. Twin of the robot: L_d = 3 cm weaves, 45 s instead of 31 s.', '', 'y')}
{qa('And a long L_d?', 'It cuts the corners: the robot starts turning ≈ L_d before the vertex. Corner miss ≈ 0.4·L_d '
    '(0.6·L_d at 135°); at 25 cm the 9\'s loop is rounded off. We chose L_d = 10 cm.', '', 'p')}
{qa('Question 3 (B = 0.154 m, L_d = 0.05 m)?', 'κ_max = 2/L_d = 40 1/m, κB/2 = 3.08 > 1: the inner wheel reverses '
    '(−2.08·V), for |α| > 19°.')}
</div>
<div>
{qa('How is the lookahead point found?', 'Exactly: the circle (robot, L_d) crossed with the line of the current '
    'segment, qa t² + qb t + qc = 0, forward root t2. If t2 > 1, the next segment (a while loop of blocks).', '', 'o')}
{qa('Why no resampling / nearest-point search?', 'The index only moves forward and only one segment is checked, so '
    'it cannot jump back or stall at a corner. disc < 0 (too far from the line) → clamp to 0: go to the foot of the '
    'perpendicular.', '', 'g')}
{qa('Pure pursuit vs move to pose?', 'Pure pursuit: constant speed, no stops, 26.7 s, rounded corners. Move to pose with '
    'a turn in place: vertices within 2 cm but 63.6 s. Digits: turn in place at sharp vertices, pure pursuit on strokes '
    'and arcs.', '', 'y')}
</div></div>
{img(sweep[0], 'width:90%; margin:4px auto 0')}
<div class="cap">L_d sweep in the 2D model (3, 6, 10, 15, 25 cm): short L_d hugs the strokes, long L_d rounds the corners and the 9's loop.</div>''')

    # ================================================================ D code 1
    add('D1', 'The code: setup, calibration, sensing', 'questions on the blocks', f'''
<div class="grid g2">
<div>
{qa('What is in the init block?', 'All settings (gains, VW, EPS, Q/R parameters, robot geometry r, B, G, DZ, GS, PM), '
    'the waypoints as arrays X_ref, Y_ref, and the state variables set to 0 (x, y, course, P02, P12; P22 = P22_0). '
    'One place to change everything.')}
{qa('How does the calibration work? (cal_add)', 'For T_CAL = 10 s the robot stays still and the loop adds gyro samples. '
    'Stage 1 (first 3 s): mean m1 and std sd1. Stage 2: only samples within m1 ± 4·sd1 are averaged → b0. A bump is '
    'rejected and counted in nrej.', '', 'o')}
{code(P13.CAL_ADD).replace('class="code"', 'class="code xs"')}
{qa('What is p1 = max(0, sgn(3000 − time() + tc))?', 'A 0/1 flag: 1 during the first 3000 ms, 0 after. Blocks have no '
    '"if", so flags multiply the terms that should be on or off.', '', 'g')}
</div>
<div>
{code(P13.SENSE).replace('class="code"', 'class="code xs"')}
{qa('Why dt from g[3] and TICK?', 'g[3] is the gyro\'s own timestamp; its unit is 0.256 ms (TICK, Lab 9). Using the '
    'sensor clock gives the true time between samples, independent of the loop jitter.', '', 'y')}
{qa('What are GS, sgyr, b0?', 'GS = sign of the gyro axis (+1 robot, −1 2D model); sgyr = scale error from Lab 9 '
    '(0.16 %); b0 = offset in deg/s from the calibration. gz is in mdeg/s, hence /1000.', '', 'p')}
{qa('Why encoder4 and encoder3?', 'Left wheel on port E4, right on E3 (motors M4, M3). Encoders count degrees, so '
    '· π/180 · r gives metres. d_l, d_r are the arcs of this step; ds and dth follow.')}
{qa('What is newz?', '1 if the gyro timestamp changed (a new sample), else 0. The EKF update is multiplied by it.', '', 'o')}
</div></div>''')

    # ================================================================ D code 2
    ctrl13 = P13.CTRL.split('-- log line')[0]
    add('D2', 'The code: control and lookahead', 'ctrl (Lab 13), la / adv / ctrl (Lab 14)', f'''
<div class="grid g3">
<div>{code(ctrl13).replace('class="code"', 'class="code xs"')}</div>
<div>
{qa('How does the robot know which waypoint?', 'i is the index of the goal. reach = 1 for one loop when ρ < EPS, and '
    'i = i + reach. With CORNER 0, mode = 1 starts a turn in place until |e_turn| < ALIGN.')}
{qa('What do act and hold do?', 'act = 1 while driving; it becomes 0 after the last waypoint or after TLIM. hold counts '
    'the loops with act = 0; the main loop runs while hold < 15, then the motors stop.', '', 'o')}
{qa('What is sc?', 'max(1, max(|vR|, |vL|)/VW): if a wheel would exceed VW, both are divided by sc. The ratio (the '
    'curvature) is kept, only the speed drops.', '', 'g')}
{qa('What is DZ·sgn(v)?', 'A start-up boost: below ≈ 10 % power the motors do not turn (dead zone, Lab 5), so the '
    'sign of the command is pushed over it. 0 in the 2D model.', '', 'y')}
{qa('Why PM·pR on the motor?', 'PM = −1 on our robot: the motors are mounted so that positive power drives backwards. '
    'One sign in init instead of minus signs everywhere.', '', 'p')}
</div>
<div>{code(P14.LA).replace('class="code"', 'class="code xs"')}
{qa('Explain qa, qb, qc.', '|P_seg + t·s − robot|² = L_d² with f = P_seg − robot: (s·s)t² + 2(f·s)t + (f·f − L_d²) = 0.')}
{qa('What does the adv loop do?', 'A PreconditionalLoop: while (t2 > 1) and (seg < last_seg): inc (seg = seg + 1) and '
    'la again. A short segment inside the circle is skipped in the same control step.', '', 'o')}
{qa('How does it stop?', 'On the last segment: when the distance to the end point < EPS_END, or when the robot has '
    'passed the end (u_end ≥ 1, projection on the last segment).', '', 'g')}
</div></div>''')

    # ================================================================ D code 3
    add('D3', 'The code: logging and TRIK specifics', 'and what you would improve', f'''
<div class="grid g2">
<div>
{qa('Why is the log written every 100 lines?', 'Writing a file is slow. Lines are concatenated into buf ("..") and '
    'written by the if-block when n ≥ 100; the rest after the loop. Then script.system("sync") so the file is really '
    'on the disk before the robot is switched off.')}
{qa('Why log raw encoders and gz?', 'So the whole filter can be recomputed offline (replay) with other Q, R or a bias '
    '— the notebook does this and matches the robot\'s own course to 1e-12°.', '', 'o')}
{qa('Why Timer 10 ms, but the robot loop is ≈ 80 ms?', 'The timer adds 10 ms; on the robot the Function blocks, sensor '
    'reads and string building take the rest. dt comes from the gyro clock, so the filter does not care.', '', 'g')}
{qa('What are the rules of the Function-block language?', 'Lua-like: no if/while inside a block (use flags or loop '
    'blocks), arrays start at 0 ({0, 0.6, …}), ".." joins strings, sgn, abs, min, max, atan2, sqrt exist, angles in '
    'radians, sensor values are read by name (gyroscope, encoder3).', '', 'y')}
{qa('Why atan2(sin(e), cos(e))?', 'Wraps any angle into (−π, π]. Used for α, β, the innovation and the turn error.', '', 'p')}
{qa('How do the real and 2D programs differ?', 'Only the robot block in init: r, B, G, DZ, GS, PM, sgyr, turn powers. '
    'Both .qrs are built from one spec (scripts/make_programs.py), so the logic is identical.')}
</div>
<div>
<div class="note green"><h4>"What would you improve?"</h4><ol class="small">
<li>Add the gyro bias as a 4th state of the EKF (the band cannot see a bias).</li>
<li>Q larger while turning in place (slip is larger than on straights).</li>
<li>Pure pursuit: L_d proportional to speed, slow down before sharp corners, or a turn in place at
vertices sharper than ≈ 90°.</li>
<li>Move to pose: a smaller EPS with a minimum speed, or a faster β mode (k_β more negative but strongly
stable).</li>
<li>Real robot: re-estimate G from the log (notebook section 9) and correct the gains.</li>
<li>A second position sensor (camera, line, beacon) to make x, y observable.</li>
</ol></div>
<div class="note blue small"><b>If asked to show something in TRIK Studio:</b> open the init block (settings), the ekf
block (point at <code>K22 = P22 / S</code>), the ctrl block (the law), and the 2D model run. The comment blocks in the
diagram name each stage.</div>
<div class="note yellow small"><b>If asked "is it your code?":</b> explain why each line is there — the flags (no if),
newz, the forward root t2, the scaling sc, the dead-zone boost — rather than reading it.</div>
</div></div>''')

    # ================================================================ E formula sheet
    add('E1', 'Formula sheet', 'one page to remember', f'''
<div class="grid g3">
<div>
<h4>Kalman filter (linear)</h4>
<div class="formula left small">x̂⁻ = F x̂ + B u &nbsp; P⁻ = F P Fᵀ + Q<br>ν = z − H x̂⁻ &nbsp; S = H P⁻ Hᵀ + R<br>
K = P⁻ Hᵀ S⁻¹<br>x̂ = x̂⁻ + K ν &nbsp; P = (I − K H) P⁻</div>
<h4>Our EKF</h4>
<div class="formula left small">F = {mat([['1', '0', '−ds sin θ'], ['0', '1', 'ds cos θ'], ['0', '0', '1']])} H = [0 0 1]<br>
K = [P02, P12, P22]ᵀ / (P22 + R)<br>R(t) = n2·t + sb2·t², &nbsp; σθ² = k2(|d_r|+|d_l|)/B²<br>
k2 = 5e-5 m, n2 = 3e-8, sb2 = 7.6e-7, P22_0 = 3e-4</div>
<h4>Consistency</h4>
<div class="formula left small">|ν| ≤ 2√S for ≈ 95 % (NIS = ν²/S ≤ 4)</div>
<h4>Odometry</h4>
<div class="formula left small">d = Δenc·π/180·r, &nbsp; ds = (d_r + d_l)/2, &nbsp; dθ = (d_r − d_l)/B</div>
</div>
<div>
<h4>Move to pose</h4>
<div class="formula left small">ρ = √(Δx² + Δy²), &nbsp; α = atan2(Δy, Δx) − θ, &nbsp; β = θ_g − θ − α<br>
v = k_ρ ρ cos α, &nbsp; ω = k_α α + k_β β</div>
<div class="formula left small">A = {mat([['−k_ρ', '0', '0'], ['0', '−(k_α−k_ρ)', '−k_β'], ['0', '−k_ρ', '0']])}<br>
(λ + k_ρ)(λ² + (k_α − k_ρ)λ − k_ρk_β) = 0</div>
<div class="formula left small">stable: k_ρ &gt; 0, k_β &lt; 0, k_α &gt; k_ρ<br>real roots: (k_α − k_ρ)² ≥ −4k_ρk_β<br>
strong: k_α + 5/3·k_β − 2/π·k_ρ &gt; 0</div>
<h4>Power conversion</h4>
<div class="formula left small">u% = v_wheel/(r·G) + DZ·sgn,&nbsp; v_R,L = v ± ωB/2<br>K_ρ% = k_ρ/(rG), &nbsp; K_α% = k_α B/(2rG)</div>
</div>
<div>
<h4>Pure pursuit</h4>
<div class="formula left small">α = atan2(y_la − y, x_la − x) − θ<br>κ = 2 sin α / L_d = 2 y_l / L_d²<br>
v_R,L = V(1 ± κB/2), &nbsp; sc = max(1, max|v|/VW)</div>
<div class="formula left small">ë + (2v/L_d)ė + (2v²/L_d²)e = 0<br>ω_n = √2·v/L_d, &nbsp; ζ = 1/√2, &nbsp; λ = (v/L_d)(−1 ± j)</div>
<div class="formula left small">inner wheel reverses when |sin α| &gt; L_d/B<br>κ_max = 2/L_d</div>
<h4>Lookahead</h4>
<div class="formula left small">s = P_seg+1 − P_seg, &nbsp; f = P_seg − p<br>qa = s·s, qb = 2 f·s, qc = f·f − L_d²<br>
t2 = (−qb + √max(qb² − 4qa·qc, 0)) / (2qa)</div>
<h4>Gaussian</h4>
<div class="formula left small">±1σ 68 %, ±2σ 95.4 %, ±3σ 99.7 %</div>
</div></div>''')

    # ================================================================ E numbers
    add('E2', 'Numbers to remember, and the 60-second summaries', 'our results (TRIK 2D model)', f'''
<div class="grid g2">
<div>
{table(['what', 'value'], [
    ['Lab 13 gains (robot units)', 'k_ρ 0.42, k_α 2.77, k_β −1.04 1/s'],
    ['… in power units (robot)', '76.9 %/m, 49.2 %/rad, −18.5 %/rad'],
    ['eigenvalues set A', '−2.15, −0.42, −0.20 1/s'],
    ['τ_ρ / τ_β theory → 2D model', '2.38 / 4.91 s → 2.45 / 4.96 s'],
    ['test pose 1, set A', '11.0 s, final θ error 15°'],
    ['digits, turn in place', 'max 1.9 cm, RMS 0.5 cm, 63.6 s'],
    ['digits, outgoing heading', 'max 20.6 cm, 62.4 s'],
    ['EKF vs truth (2D)', '≤ 0.17 cm (Lab 13), ≤ 0.40 cm (Lab 14)'],
    ['K22 over a run', '≈ 1 → ≈ 0.02 (R grows)'],
    ['innovations inside ±2√S (2D)', '100 % (ideal gyro)'],
    ['gyro bias +0.5 °/s replay', '31° drift, still 100 % inside'],
    ['Lab 14 L_d', '10 cm at V = 0.1 m/s, VW = 0.14 m/s'],
    ['Lab 14 L_d = 10 cm', 'RMS 1.1 cm, corner miss 4.0 / 6.0 cm, 26.7 s'],
    ['go-to-goal on the "91"', '55.3 s'],
    ['robot: r, B, G, loop', '4.2 cm, 19.4 cm, 0.13 rad/s per %, ≈ 80 ms'],
])}
</div>
<div>
<div class="note blue small"><b>Lab 13 in 60 seconds.</b> "The robot localises itself with the Lab 12 EKF: odometry predicts
x, y, θ, the integrated gyro corrects θ with K = P(:,3)/(P22 + R), and the correlation P02, P12 corrects x and y.
It drives with the polar move-to-pose law v = k_ρρcosα, ω = k_αα + k_ββ. We linearised it, chose four gain sets
(stable, k_β = 0, k_α &lt; k_ρ, not strongly stable), predicted each from the eigenvalues, and the 2D model matched
within 3 %. For the digits a turn in place at each vertex keeps the robot within 2 cm of the strokes."</div>
<div class="note green small"><b>Lab 14 in 60 seconds.</b> "Same EKF, but the robot follows the "91" polyline with pure
pursuit: the lookahead point is the exact crossing of a circle of radius L_d with the current segment, the robot
drives the arc κ = 2 sin α/L_d through it at constant speed. The linear loop always has ζ = 1/√2; L_d trades corner
cutting (≈ 0.4·L_d) against weaving, which comes from the motor lag. L_d = 10 cm: 1.1 cm RMS, twice as fast as
move to pose, which is more accurate at the vertices."</div>
<div class="note orange small"><b>Kalman in 30 seconds.</b> "The Kalman filter combines a prediction and a measurement,
weighting each by its uncertainty. P is the error covariance, F the Jacobian of the motion model that propagates it,
K = P⁻Hᵀ(HP⁻Hᵀ + R)⁻¹ the optimal weight, and the innovation must stay inside ±2√S about 95 % of the time if the
noise model is right."</div>
</div></div>''')

    render(pages, 'Defense booklet weeks 13-14', out_pdf, work)


if __name__ == '__main__':
    import sys
    out = REPO / 'Defense' / 'defense_booklet_weeks13-14.pdf'
    build(out, sys.argv[1] if len(sys.argv) > 1 else None)
