"""lab15_visual_explanation.pdf: the lidar programs of Lab 15 step by step, the theory of the map and the results.

    python3 lab15_pdf.py            figures come from the executed notebook, code from the .qrs files
"""
import html
import re
import sys
import zipfile

import diagrams as dg
import make_programs as mp
from blockmap import block_map, legend
from common import C, LAB13, LAB15, code, img, nb_figures, table
from lab_labels import MAP, MAPSUB, VIEW
from labpage import Book, Program, note, qa, steps, tile

NB = LAB15 / 'Lab15_mapping.ipynb'
VREAL, VORIG = LAB15 / 'lidar_91.qrs', mp.D15 / 'lidar.qrs'
MREAL, M13 = LAB15 / 'lidar_mapping_91.qrs', LAB13 / 'Moving_to_pose_91.qrs'


def professors_python():
    meta = zipfile.ZipFile(VORIG).read('metaInfo.xml').decode()
    return html.unescape(re.search(r'<info value="([^"]*)" key="activeCode"', meta).group(1)).replace('\r', '').strip()


def build(out, work=None):
    F = {k: nb_figures(NB, m) for k, m in dict(scan='LIDAR = dict(', pts='def points(M', grid='CELL = 0.05', err='def pose_at_scans', model='LIDAR_REAL = dict').items()}
    V, M = Program(VREAL, VORIG), Program(MREAL, M13)
    b = Book('Lab 15 · Mapping with the lidar', 'dilyorm · 15_Mapping/Lab15')
    from13 = legend().replace("professor's block, unchanged", 'as in Lab 13')

    b.add(None, '', '', f'''
<div class="eyebrow">CS413 Robotics · Lab 15 · TRIK robot</div>
<h1>Mapping: draw the room while driving</h1>
<p class="lead">The lidar measures 360 distances around the robot. The Kalman filter knows where the robot stands. Together they give points of the walls, and many scans give a <b>map</b>.</p>
{steps([('drive', 'Lab 13 program,<br>pose by pose', 'Go to a pose'), ('stop', 'the robot must stand<br>still during a scan', 'Stand still'), ('360 beams', 'one per degree,<br>0 = nothing seen', 'Read lidar'),
        ('point', 'turn by the course,<br>shift by x and y', 'Into the room'), ('grid', 'each cell: free,<br>occupied or unknown', 'Map')])}
<div class="grid g3">
 {note('blue', 'Question', 'How do scans from different places become one picture, and how good must the pose be for that?', '')}
 {note('orange', 'Method', 'Professor\'s <code>lidar.qrs</code> rebuilt in blocks, then added as a subprogram to the Lab 13 program. The notebook makes the occupancy grid.', '')}
 {note('green', 'Answer in short', 'With the Kalman pose the wall points are 1–2 cm off. With a gyro offset of 0.5 °/s that was not removed, the walls smear by up to 50 cm.', '')}
</div>
<h3>Result at a glance <span class="muted small">(TRIK 2D model, the professor's room; the real scan is still to be done)</span></h3>
<div class="tiles">
 {tile('wall points, typical error', '1.2 cm', 'median over 7 scans of 360 beams', C[0])}
 {tile('95 % of the points closer than', '3.8 cm', 'cells of the map are 5 cm', C[0])}
 {tile('route', '7.0 m in 76 s', '7 places, 2520 beams', C[2])}
 {tile('map', '94 × 53 cells', '7 % occupied, 60 % free, 33 % unknown', C[2])}
</div>''')

    b.add(1, 'What week 15 gives, and what I made', 'read this first', f'''
<div class="grid g2"><div>
{table(['On the course page', 'State'], [['<code>15_Mapping/lidar.qrs</code>', 'an example: shows one scan on the robot screen; written in <b>Python</b>, the block diagram is empty'],
 ['task, deliverables, questions', 'not published yet'], ['week 13, part 7 "Obstacle avoidance"', '"To be added"']])}
{note('orange', 'So this lab is my own extension', 'I took the next natural step: known pose (Labs 12 and 13) + scan (<code>lidar.qrs</code>) = map. If the professor publishes a task, compare it with this page first.')}
</div><div>
{table(['My file', 'What it is'], [
 ['<code>lidar_91.qrs</code>', "the professor's Python program, line by line in blocks; for the robot"], ['<code>lidar_91_sim.qrs</code>', 'the same for the 2D model'],
 ['<code>lidar_mapping_91.qrs</code>', 'Lab 13 program + subprogram "Scan and map"; for the robot'], ['<code>lidar_mapping_91_sim.qrs</code>', "the same in the professor's room"],
 ['<code>Lab15_mapping.ipynb</code>', 'points, occupancy grid, effect of a wrong pose']])}
{note('blue', 'Two steps', 'First <code>lidar_91</code>: is the lidar connected, and which number is which direction? Then <code>lidar_mapping_91</code>: drive and make the map.')}
</div></div>''')

    b.add(2, 'One scan', 'what the lidar gives', f'''
{img(F['scan'][0], 'width:88%;margin:0 auto')}
<div class="grid g3">
{note('blue', 'A list of 360 numbers', '<code>data[0]</code> … <code>data[359]</code>: one distance in <b>cm</b> per degree. The list index <b>is</b> the angle.')}
{note('orange', 'Index 0 is forward, then clockwise', 'In the 2D model the numbers grow clockwise. Mathematics counts counter-clockwise, so the program needs a minus: <code>l_sign = −1</code>.')}
{note('yellow', '0 is not a distance', '0 means: no echo, nothing in range. Such a beam must be skipped, otherwise it would draw a wall inside the robot.')}
</div>''')

    b.add(3, 'From Python to blocks', "the professor's lidar.qrs and my lidar_91.qrs", f'''
<div class="grid g2"><div>{code(professors_python(), '#').replace('<pre class="code">', '<pre class="code" style="font-size:6.9pt;line-height:1.33">')}</div><div>
{table(['Python', 'Block', 'No.'], [
 ['<code>w, h, scale, waitTimer …</code>', 'Function', '1'], ['<code>while not … wasPressed(Up)</code>', 'loop <code>buttonUp == 0</code>', '2'],
 ['<code>power = 100 / −100</code>', 'Function with <code>sgn(sin(…))</code>', '3'], ["<code>motor('M3').setPower</code>", 'motors M3, M4', '4'], ['<code>pic = [0x008800] * …</code>', 'Clear Screen', '5'],
 ['<code>brick.lidar().read()</code>', '<b>Read Lidar</b> into <code>data</code>', '6'], ['<code>for i in range(360)</code>', 'loop <code>i &lt; 360</code>', '7'], ['<code>theta, x, y, x_px, y_px</code>', 'Function', '8'],
 ['<code>if distance == 0: continue</code>', 'If <code>distance &gt; 0</code>', '9'], ['<code>pic[…] = 0</code>', 'Draw Pixel', '10'], ['<code>pic[h//2 …] = 0x888888</code>', 'Draw Line: robot forward', '11'], ['<code>script.wait(waitTimer)</code>', 'Timer', '12']], right=(2,))}
{note('green', 'Same numbers, same picture', 'All calculations are the professor\'s. Only the green background is missing: a block cannot fill a picture pixel by pixel in reasonable time.')}
{note('orange', 'One difference on the robot', '<code>speed = 0</code>: the robot stands still. The original drives with 100 % forward and back; that is only for the 2D model.')}
</div></div>''')

    b.add(4, 'The viewer as blocks', 'lidar_91.qrs, positions as in TRIK Studio', f'''
{block_map(VREAL, None, VIEW)}
<p class="muted small" style="text-align:right">{legend().split('margin-left:auto;font-size:7pt">')[1].split('</span>')[0]}</p>
<div class="grid g2"><div>{V.card(1, 'Function', 'waitTimer = ', 'Settings', '', pt=8)}</div><div>
{V.card(8, 'Function', 'distance = data[i]', 'Beam to pixel', 'Polar → Cartesian: x = d·cos, y = d·sin. Then × <code>scale</code>, shifted to the middle of the screen. <code>min</code> and <code>max</code> keep the pixel on the screen.', pt=8)}</div></div>''')

    b.add(5, 'The mapping program as blocks', 'lidar_mapping_91.qrs', f'''
{block_map(MREAL, M13, MAP)}
{from13}
<div class="grid g3">
 {note('gray', 'It is the Lab 13 program', 'Gyro, odometry, Kalman filter, distance and angles, control law, motors: numbers 1–17 as in the Lab 13 PDF.')}
 {note('green', 'New: block 18, "Scan and map"', 'It runs when a pose is reached, between "until pose reached" (5) and "next pose" (15). The robot stands still there.')}
 {note('orange', 'Edited: poses and speed', 'Another route, a speed limit for long ways, and the loop waits until the robot does not turn any more.')}
</div>''')

    b.add(6, 'The subprogram "Scan and map"', 'block 18 opened', f'''
<div class="grid" style="grid-template-columns:1.15fr 1.5fr"><div>{block_map(MREAL, M13, MAPSUB, sub=True, pad=(120, 26, 100, 30), style='width:92%;margin:0 auto')}</div><div>
{table(['', 'Block', 'Why'], [
 ['a', 'motors off', 'a scan needs time; a moving robot would bend the picture'], ['b', 'save the drive log', 'the robot stands, so writing to the file cannot disturb the drive'],
 ['c', 'Read Lidar into <code>scan</code>', '360 distances'], ['d', 'start a line with <code>i, x, y, course</code>', 'where was the robot at this scan?'],
 ['e', 'loop over 360 beams', ''], ['f', 'beam → point of the room', 'section 8'], ['g', 'If <code>d &gt; 0</code>', 'skip beams without echo'], ['h', 'Draw Pixel', 'the map grows on the robot screen'],
 ['i', 'write the line to <code>map_data.txt</code>', 'one line per scan: 4 + 360 numbers'], ['j', 'text "scan i"', 'shows the progress'], ['k', '<code>prev_time = time()</code>', 'the gyro clock restarts after the pause']])}
{note('yellow', 'Why block k matters', 'The gyro course is speed × time. Without block k the first pass after the scan would multiply the gyro value with the whole scan time and turn the course.')}
</div></div>''')

    b.add(7, 'What is different from Lab 13', 'and why', f'''
{table(['Block', 'Lab 13', 'Lab 15', 'Why'], [
 ['settings (3)', 'digits 9 1', 'route: a square of 0.6 m (2D model: 7 places in the professor\'s room)', 'see the room from several places'],
 ['settings (3)', '–', '<code>scan, l_sign, l_zero, l_x, x_scr, y_scr, scale</code>', 'lidar and screen'],
 ['inner loop (5)', '<code>abs(turn) &gt; eps_th</code>', '<code>… or (abs(gyro) &gt; 1000)</code>', 'scan only when the robot turns slower than 1 °/s'],
 ['control law (11)', 'speed grows with the distance', 'at most <code>v_max</code> (50 % on the robot)', 'the way between two places can be long'],
 ['turn (12)', 'at least <code>u_turn</code>', '0 when the heading is within <code>eps_th</code>', 'the robot must come to rest before the scan'],
 ['<b>new</b> 18', '–', 'subprogram "Scan and map"', 'the topic of this lab'],
 ['files', '<code>trajectory_data.txt</code>', '+ <code>map_data.txt</code>', 'the notebook makes the grid from it']])}
<div class="grid g2">{M.card(12, 'Function', '-- turn on the spot', 'Turn on the spot', '<code>sgn(max(abs(turn) − eps_th, 0))</code> is 1 while the turn is too large and 0 when it is done.', pt=8)}
{M.card(11, 'Function', '-- control calc', 'Control law', '', pt=8)}</div>''')

    b.add(8, 'From a beam to a point of the room', 'block f', f'''
<div class="grid g2"><div>
{M.card('f', 'Function', 'd = scan[j]', 'Beam to a point of the room', '', pt=8)}
<div class="formula left"><span class="lbl">direction of the beam in the room</span>beam = course + l<sub>zero</sub> + l<sub>sign</sub>·j°</div>
<div class="formula left"><span class="lbl">robot + lidar on the robot + beam</span>x_m = x + l<sub>x</sub>·cos(course) + d·cos(beam)<br>y_m = y + l<sub>x</sub>·sin(course) + d·sin(beam)</div>
{M.card('h', 'TrikDrawPixel', '', 'Dot on the screen', 'Column = 120 − 40·y, row = 160 − 40·x. So forward is up and 1 m is 40 pixels.', key=None)}
</div><div>{img(dg.beam_to_room(), 'width:96%;margin:0 auto')}
{note('blue', 'Example', 'Robot at (0.6, 0), course 90°, lidar 5 cm in front of the axle. Beam j = 90 sees 80 cm: beam = 90° − 90° = 0°, so the wall point is (0.6 + 0 + 0.8, 0 + 0.05 + 0) = <b>(1.4, 0.05)</b>.')}
{note('orange', 'The course counts most', 'An error of 1 cm in x moves the wall by 1 cm. An error of 3° in the course moves a wall 2 m away by 10 cm.')}
</div></div>''')

    b.add(9, 'All scans in one frame', 'TRIK 2D model', f'''
{img(F['pts'][0], 'width:78%;margin:0 auto')}
<div class="grid g3">
{note('blue', 'What the picture shows', 'Each colour is one scan from another place. Grey: the true walls of the professor\'s room. The points of all scans lie on the same walls.')}
{note('green', 'Numbers', 'Median distance of the points to the true wall per scan: 0.9, 0.8, 1.1, 1.5, 1.7, 1.2 and 1.3 cm. In every scan 95 % of the points are closer than 4.7 cm.')}
{note('orange', 'Why not 0?', 'The distances are whole centimetres, and the pose of the Kalman filter is 1–2 cm off.')}
</div>''')

    b.add(10, 'Occupancy grid: the idea', 'free, occupied, unknown', f'''
<div class="grid g2"><div>
<p class="msg">Cut the floor into cells of 5 cm. Each cell collects votes.</p>
{img(dg.ray_cells())}
<p class="cap">One beam: the cells on its way get −0.41 (free), the cell at its end +0.85 (occupied).</p>
<div class="formula left"><span class="lbl">log-odds of a cell</span>l = ln( p / (1 − p) ) &nbsp;&nbsp; p = 1 − 1/(1 + e<sup>l</sup>)</div>
<div class="formula left"><span class="lbl">every beam adds a number</span>l ← l + 0.85 &nbsp; hit, ln(0.7/0.3)<br>l ← l − 0.41 &nbsp; crossed, ln(0.4/0.6)</div>
</div><div>
{table(['Votes', 'l', 'p(occupied)', 'Meaning'], [['none', '0', '50 %', 'unknown'], ['1 × hit', '+0.85', '70 %', 'maybe a wall'], ['3 × hit', '+2.54', '93 %', 'wall'], ['1 × crossed', '−0.41', '40 %', 'maybe free'], ['3 × crossed', '−1.22', '23 %', 'free'],
  ['3 × hit, 1 × crossed', '+2.14', '89 %', 'still a wall']], right=(1, 2))}
{note('blue', 'Why log-odds?', 'Independent observations are multiplied in probabilities. With the logarithm this becomes a simple sum, and l can grow without passing 0 or 1.')}
{note('green', 'Why is one hit not enough?', 'A beam can be wrong. A wall is seen by many beams, a mistake only by one.')}
{note('yellow', 'Assumptions', 'The room does not change, the cells do not depend on each other, and <b>the pose is known</b>. That is why it is called "mapping with known poses".')}
</div></div>''')

    b.add(11, 'The map grows', 'after 1, 3 and 7 scans', f'''
{img(F['grid'][0], 'width:100%')}
{img(F['grid'][1], 'width:52%;margin:0 auto')}
<div class="grid g3">
{note('gray', 'Grey = unknown', 'One scan sees only what is not hidden. Behind the inner walls the map stays grey until the robot goes there.')}
{note('green', 'White = free, black = occupied', '94 × 53 cells: 7 % occupied, 60 % free, 33 % unknown. Unknown is mostly outside of the room.')}
{note('blue', 'What is it good for?', 'A path planner may use white cells only. That is the bridge to obstacle avoidance.')}
</div>''')

    b.add(12, 'A wrong pose ruins the map', 'the same scans, two different poses', f'''
{img(F['err'][0], 'width:92%;margin:0 auto')}
<div class="grid g2"><div>
{table(['Pose from', 'typical error of a wall point', '95 % closer than'], [['Kalman filter, gyro offset removed', '<b>1.2 cm</b>', '3.8 cm'], ['the same, offset 0.5 °/s not removed', '7.7 cm', '<b>50.0 cm</b>']], right=(1, 2), hl=(0,))}
{note('blue', 'Calculation', '0.5 °/s · 75 s = 38° at the end. At a distance of 1 m that is already more than 60 cm.')}
</div><div>
{note('orange', 'The lidar is not the problem', 'All distances are the same in both pictures. Only the place where they are drawn is wrong. A map can never be better than the pose.')}
{note('green', 'What the program does about it', 'It measures the gyro offset before the start, takes the course from the Kalman filter and stands still during the scan.')}
</div></div>''')

    b.add(13, 'Localization, mapping, SLAM', 'keep the words apart', f'''
{table(['', 'Known', 'Looked for', 'In this course'], [
 ['<b>Localization</b>', 'map (here: gyro and encoders instead)', 'pose of the robot', 'Lab 12, Kalman filter'], ['<b>Mapping</b>', 'pose', 'map', '<b>this lab</b>'], ['<b>SLAM</b>', 'nothing', 'pose <b>and</b> map at the same time', 'not done here']], hl=(1,))}
<div class="grid g2"><div>
{note('blue', 'Why SLAM is harder', 'The pose needs the map and the map needs the pose. SLAM compares every new scan with the map so far (scan matching) and moves the pose until the walls fit.')}
{note('orange', 'What happens without it', 'The error of the Kalman pose grows slowly with every metre. In a small room and one minute this is fine. In a whole building the walls would not close.')}
</div><div>
{note('green', 'Loop closure', 'When the robot comes back to a place it knows, SLAM sees the difference and corrects the whole path. My robot also returns to its start, but the program does not use that.')}
{note('yellow', 'Obstacle avoidance', 'It needs only the newest scan, no map: is something closer than, say, 30 cm in front? This part of week 13 is still "To be added" on the course page, so it is not in the program.')}
</div></div>''')

    b.add(14, 'On the robot, step 1: test the lidar', 'lidar_91.qrs', f'''
<div class="grid g2"><div>
<ol>
<li><b>Open</b> <code>lidar_91.qrs</code>, connect, start it. The robot stands still, <code>speed = 0</code>.</li>
<li><b>Look</b> at the screen: dots are the walls around the robot, the line shows "forward".</li>
<li><b>Put a box</b> 40 cm in <b>front</b> of the robot. The dots must appear on the line, 20 pixels from the middle.</li>
<li><b>Move the box to the right</b> side of the robot. In the 2D model the dots move <b>clockwise</b> on the screen. Does the robot show the same?</li>
<li><b>Measure</b> with a ruler: middle of the lidar to the wheel axle.</li>
<li><b>Stop</b> with the button "up".</li></ol>
{note('gray', 'No picture at all?', 'Is the lidar plugged in and set as "lidar" in the robot model of TRIK Studio (settings → robot → ports)?')}
</div><div>
{table(['What you see', 'Set in lidar_mapping_91.qrs'], [
 ['box in front → dots on the line', '<code>l_zero = 0.0</code> is right'], ['box in front → dots at the opposite side', '<code>l_zero = pi</code>'], ['box in front → dots down (up)', '<code>l_zero = pi/2</code> (<code>−pi/2</code>)'],
 ['box to the right → dots move clockwise', '<code>l_sign = −1</code> is right'], ['box to the right → counter-clockwise', '<code>l_sign = 1</code>, and swap ±pi/2 above'], ['box at 40 cm → dots at the edge of the screen', 'the lidar counts in mm: block f with <code>d / 1000</code>, notebook <code>per_m=1000</code>'], ['ruler: lidar 7 cm in front of the axle', '<code>l_x = 0.07</code>; behind the axle: negative']])}
{note('orange', 'I could not check these values', 'They depend on how the lidar is mounted. The program expects the 2D model\'s convention. <code>l_x = 0.05</code> is only a guess. <b>Do this test before the mapping drive.</b>')}
{note('blue', 'Where do the l_zero values come from?', 'The program draws index i at the angle i, screen y points down. Dots at the bottom mean: forward has index 90. With l_sign = −1 the beam angle is l_zero − 90° and must be 0.')}
</div></div>''')

    b.add(15, 'On the robot, step 2: make the map', 'lidar_mapping_91.qrs', f'''
<div class="grid g2"><div>
<ol>
<li><b>Place:</b> a closed area, for example boxes or boards around 2 × 2 m, height above the lidar. The route is a square of 0.6 m, to the front and to the left.</li>
<li><b>Set</b> <code>l_sign</code>, <code>l_zero</code>, <code>l_x</code> from step 1.</li>
<li><b>Start, hands off</b> for one or two seconds: gyro offset.</li>
<li>The robot scans at the start and at each corner: <b>5 scans</b>. "scan 0" … "scan 4" appears on the screen. Do not stand next to it, you would be on the map.</li>
<li><b>Let it finish.</b></li>
<li><b>Copy</b> <code>map_data.txt</code> → <code>map_real.txt</code> and <code>trajectory_data.txt</code> → <code>mapping_real.txt</code>, next to the notebook.</li>
<li><b>Measure</b> the area with a tape, <b>take a photo</b>, run the notebook with <code>LIDAR_REAL</code> = your three values.</li></ol>
</div><div>
{table(['What happens', 'What to change'], [
 ['drives backward / turns the wrong way', '<code>dir = −1</code> / <code>gs = −1</code>'], ['every scan is a mirror picture', 'change the sign of <code>l_sign</code>'], ['walls of the scans are turned against each other', 'gyro offset: keep still at the start; check <code>l_zero</code>'],
 ['walls are double, about 5–10 cm apart', '<code>l_x</code> is wrong'], ['robot waits at a pose and does not scan', 'it still trembles: use 2000 instead of 1000 in the inner loop'], ['map larger than the screen', '<code>scale = 25</code>']])}
{note('gray', 'How long does it take?', 'On the computer model a scan takes about 12 s, because it counts 6.5 ms for every block. The real robot runs the generated program directly and should be much faster.')}
<div class="todo small"><b>Still open (real robot):</b> lidar test, mapping drive, <code>map_real.txt</code>, photo, video. These programs have not run on the real robot yet.</div>
</div></div>''')

    b.add(16, 'What to expect', 'computer model of the robot, not a measurement', f'''
{img(F['model'][0], 'width:82%;margin:0 auto')}
<div class="grid g3">
{note('blue', 'What this is', 'The blocks of <code>lidar_mapping_91.qrs</code> on a computer model of the robot in an invented room of 2.2 × 2 m with a box.')}
{note('green', 'Result', '5 scans, the four walls and the box are clearly visible. In 14 runs with other motors, slip and loop times the robot always finished, at most 7.6 cm from the end point.')}
{note('orange', 'What it does not include', 'Errors of the real lidar: dark or shiny surfaces, glass, a tilted sensor. Expect more scattered points.')}
</div>''')

    b.add(17, 'Questions the professor may ask', 'short answers', f'''
<div class="grid g2"><div>
{qa('What does the lidar measure?', '<p>360 distances, one per degree, from the lidar itself. Nothing about where the robot is.</p>')}
{qa('How do you get a point of the room?', '<p>Turn the beam by the course, shift it by the robot position and by the lidar position on the robot (section 8).</p>', 'o')}
{qa('Why does the robot stop?', '<p>The 360 beams are not measured at the same moment. And all of them use one pose.</p>', 'g')}
{qa('Why log-odds and not probabilities?', '<p>Adding is simple and stable. 0 is "unknown", plus is wall, minus is free.</p>', 'y')}
{qa('What is the difference between crossed and unknown?', '<p>Crossed: a beam flew through, the cell is empty. Unknown: no beam has been there.</p>', 'p')}
</div><div>
{qa('Is this SLAM?', '<p>No. The pose comes from the Kalman filter and the map never corrects it.</p>')}
{qa('What is the largest source of error?', '<p>The course. 3° are 10 cm at 2 m.</p>', 'o')}
{qa('Why is the cell 5 cm large?', '<p>95 % of the points are within 4 cm, and at 2 m two beams are 3.5 cm apart. Smaller cells would leave holes in the walls.</p>', 'g')}
{qa('What did you change in my program?', '<p><code>lidar.qrs</code> was Python, now it is blocks with the same calculations. The driving part is the Lab 13 program.</p>', 'y')}
{note('gray', 'Files for submission', '<code>lidar_91_sim.qrs</code>, <code>lidar_mapping_91_sim.qrs</code> (simulation), <code>lidar_91.qrs</code>, <code>lidar_mapping_91.qrs</code> (robot), <code>Lab15_mapping.ipynb</code>, this PDF, video. Check the task text first, it was not published when I wrote this.')}
</div></div>''')
    b.save('Lab 15: Mapping with the lidar', out, work)


if __name__ == '__main__':
    build(LAB15 / 'lab15_visual_explanation.pdf', sys.argv[1] if len(sys.argv) > 1 else None)
