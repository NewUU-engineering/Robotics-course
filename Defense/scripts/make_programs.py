"""Build the programs of Labs 13-15 from the professor's .qrs files with minimal changes.

    python3 make_programs.py            # writes <name>_91.qrs (robot) and <name>_91_sim.qrs (2D model) of the three labs

Every program is the professor's file with a few edited / added blocks; `qrs_edit.diff` prints exactly which.
The two programs of a lab differ only in the "robot settings" lines (and the 2D-model marker block).
"""
import html
import re
import zipfile
from pathlib import Path

from qrs_edit import Qrs

REPO = Path(__file__).resolve().parents[2]
D13 = REPO / '13_Move-to-pose+Obstacle_avoidance'
D14 = REPO / '14_Pure_pursuit_control'
D15 = REPO / '15_Mapping'

SIM = dict(r='0.028', B='0.154', gs='-1', dir='1')
REAL = dict(r='0.042', B='0.194', gs='1', dir='1')
NOTE = dict(r='wheel radius, m', B='wheel base, m', gs='gyro sign: + must mean a left turn',
            dir='motor direction: robot drives backward -> -1')

# digits "91" in the start frame: x forward (up on the drawing), y to the left
X91 = '{0.6, 0.6, 0.3, 0.3, 0.6, 0}'
Y91 = '{0, 0.3, 0.3, 0, -0.3, -0.3}'
IN91 = '{0, pi/2, pi, -pi/2, -pi/4, pi}'
OUT91 = '{pi/2, pi, -pi/2, -pi/4, pi, pi}'
BIS91 = '{pi/4, 3*pi/4, -3*pi/4, -3*pi/8, -5*pi/8, pi}'


def setting(k, v):
    return ('%s = %s;' % (k, v)).ljust(14) + '-- ' + NOTE[k]


def robot_settings(p, init, s):
    """r, B get the values of this robot; gs, dir are new"""
    p.replace(init, 'r = 0.028;\n', setting('r', s['r']) + '\n')
    for old in ('B= 0.154;', 'B = 0.154;'):
        if old in p.get(init, 'Body').replace('\r', ''):
            p.replace(init, old, '\n'.join(setting(k, s[k]) for k in ('B', 'gs', 'dir')))
    g = p.find('Function', 'gyro = gyroscope[2] ;')
    p.replace(g, 'gyro = gyroscope[2] ;', 'gyro = gs * (gyroscope[2] - g_gd);  -- zero offset removed')
    p.set(p.find('TrikV6EnginesForward', 'M3'), Power='dir * control_r')
    p.set(p.find('TrikV6EnginesForward', 'M4'), Power='dir * control_l')


def calibration(p, before, init):
    """the professor's own gyro calibration (Base_observer.qrs, week 10) between `before` and `init`"""
    p.append(p.find('Function', 'P02 = 0.0'), 'gd = 0;')
    (x, y) = p.pos(init)
    loop = p.add('Loop', x - 125, y - 100, name='Loop', Iterations='100')
    add = p.add('Function', x - 250, y - 100, name='Function', Body='gd = gd + gyroscope[2];', Init='false')
    tick = p.add('Timer', x - 250, y, name='Timer', Delay='10')
    mean = p.add('Function', x - 125, y, name='Function', Init='false',
                 Body='g_gd = gd / 100;   -- gyro zero offset\nprint("gyro offset: " .. g_gd);')
    p.add('CommentBlock', x - 275, y - 175, name='Comment', Comment='Gyro calibration')
    p.unlink(before, init)
    p.link(before, loop, ports=(3.5, 1.5)); p.link(loop, add, 'iteration', ports=(3.5, 1.5))
    p.link(add, tick); p.link(tick, loop, ports=(1.5, 3.25))
    p.link(loop, mean, ports=(2.5, 0.5)); p.link(mean, init, ports=(1.5, 3.5))


def finish(p, loop, init):
    """after the last loop: motors off, then write the log once (as in Lab 12: writing inside the loop once blocked it for 2.1 s)"""
    end, wr, tick = p.find('FinalNode', diagram=p.main()), p.find('TrikWriteToFile'), p.find('Timer', '5')
    m4 = p.find('TrikV6EnginesForward', 'M4')
    p.replace(p.find('Function', 'str = theta_l'), 'str = theta_l', 'str = str .. theta_l')
    p.append(init, 'str = "";     -- log: grows in memory, written after the drive')
    x, y = p.pos(end)
    st = p.add('TrikV6EnginesStop', x, y - 100, name='Stop Motors', Mode='brake', Ports='M3, M4')
    p.unlink(m4, wr); p.unlink(wr, tick); p.unlink(loop, end)
    p.move(wr, x, y); p.move(end, x, y + 100)
    p.link(m4, tick); p.link(loop, st); p.link(st, wr); p.link(wr, end)


def lab13(real=False, corner='turn', gains=None, init_extra='', digits=True, poses=None):
    """professor's Moving_to_pose.qrs -> digits 91"""
    p = Qrs(D13 / 'Moving_to_pose.qrs', seed='lab13')
    s = REAL if real else SIM
    k = dict(k_rho=40, v_min=20, k_alpha=50, k_beta=-20); k.update(gains or {})
    X, Y, IN, OUT = poses or (X91, Y91) + dict(turn=(IN91, OUT91), bisector=(BIS91, BIS91), out=(OUT91, OUT91))[corner]
    n = X.count(',') + 1

    # --- data: poses, gains, robot
    init = p.find('Function', 'threshold = 0.05')
    robot_settings(p, init, s)
    p.replace(init, 'threshold = 0.05;', 'threshold = %s;%s-- point reached, m\neps_th = %s;    -- heading reached, rad\narrived = 0;'
              % (('0.03', '  ', '0.07') if real else ('0.01', '  ', '0.02')))
    p.replace(init, 'X_ref = {0.5, 0.5, 0, 0};\nY_ref = {0, 0.5, 0.5, 0};\nTheta_ref = {pi/4, 3*pi/4, 5*pi/4, 7*pi/4}',
              '-- poses: point, heading on arrival, heading to leave with\nX_ref = %s;\nY_ref = %s;\nTheta_ref = %s;\nTheta_out = %s;\n'
              '-- gains (motor %%): speed, steering\nk_rho = %g;\nv_min = %g;\nk_alpha = %g;\nk_beta = %g;\nu_turn = %s;     -- weakest turn on the spot, %%\nu_max = %s;      -- strongest steering, %% (gyro limit 286 deg/s)'
              % (X, Y, IN, OUT, k['k_rho'], k['v_min'], k['k_alpha'], k['k_beta'], '15' if real else '5', '50' if real else '60'))
    if init_extra:
        p.append(init, init_extra)
    p.set(p.find('PreconditionalLoop', 'i < 4'), Condition='i < %d' % n)

    # --- the same loop, with the turn on the spot added
    ref = p.find('Function', 'bearing =atan2')
    p.append(ref, 'turn = Theta_out[i] - course;   -- what is left to turn at the point\nturn = turn - 2 * pi * floor((turn + pi) / (2 * pi));')
    p.set(p.find('PreconditionalLoop', 'distance > threshold'), Condition='(arrived == 0) or (abs(turn) > eps_th)')
    p.append(p.find('Function', 'i = i +1'), 'arrived = 0;')
    ctl = p.find('Function', 'control_l = (40')
    p.set(ctl, Body='steer = k_alpha * courseAngle + k_beta * pose;\n'
                    'steer = min(max(steer, -u_max), u_max);\n'
                    'control_l = (k_rho * distance + v_min) * cos(courseAngle) - steer;\n'
                    'control_r = (k_rho * distance + v_min) * cos(courseAngle) + steer;\n-- control calc')
    m3, m4, tick = p.find('TrikV6EnginesForward', 'M3'), p.find('TrikV6EnginesForward', 'M4'), p.find('Timer', '5')
    p.unlink(ref, ctl); p.unlink(ctl, m3)
    p.move(ctl, 725, 325); p.move(p.find('CommentBlock', 'Control calc'), 700, 225)
    cond = p.add('IfBlock', 600, 325, name='If', Condition='(distance > threshold) and (arrived == 0)')
    spot = p.add('Function', 725, 450, name='Function', Init='false',
                 Body='arrived = 1;\nsteer = sgn(turn) * max(k_alpha * abs(turn), u_turn);\nsteer = min(max(steer, -u_max), u_max);\n'
                      'control_l = -steer;\ncontrol_r = steer;\n-- turn on the spot to Theta_out')
    p.add('CommentBlock', 700, 525, name='Comment', Comment='Turn on the spot')
    fi = p.add('FiBlock', 850, 325, name='Fi')
    log = p.add('Function', 950, 325, name='Function', Init='false',
                Body='str = theta_l .. "," .. theta_r .. "," .. gyro .. "," .. t .. "\\n";\n-- string for file writing')
    p.add('CommentBlock', 925, 225, name='Comment', Comment='Log string')
    p.move(m3, 1050, 325); p.move(m4, 1150, 325); p.move(tick, 600, 125)
    p.link(ref, cond); p.link(cond, ctl, 'true'); p.link(cond, spot, 'false', ports=(2.5, 3.5))
    p.link(ctl, fi); p.link(spot, fi, ports=(1.5, 2.5)); p.link(fi, log); p.link(log, m3)

    # --- before and after the drive
    p.remove(p.find('Function', '-0.81'))                      # unused spiral points
    mark, st0 = p.find('MarkerDown'), p.find('Function', 'P02 = 0.0')
    calibration(p, mark, init)
    if real:                                                    # the marker block exists in the 2D model only
        cal = p.find('Loop')
        p.unlink(st0, mark); p.unlink(mark, cal); p.remove(mark)
        p.link(st0, cal, ports=(2.5, 1.5))
    finish(p, p.find('PreconditionalLoop', 'i < %d' % n), init)
    p.wheels('M4', 'M3')
    p.robot_start(0, 0, 270)
    return p


def lab14(real=False, Ld=None, v=None, path=None, init_extra=''):
    """professor's Square_pure_pursuit.qrs -> digits 91"""
    p = Qrs(D14 / 'Square_pure_pursuit.qrs', seed='lab14')
    s = REAL if real else SIM
    X, Y = path or ('{0, 0.6, 0.6, 0.3, 0.3, 0.6, 0}', '{0, 0, 0.3, 0.3, 0, -0.3, -0.3}')
    init = p.find('Function', 'last_seg = 3')
    robot_settings(p, init, s)
    p.replace(init, 'threshold = 0.05;', 'threshold = %s;' % ('0.03' if real else '0.0'))
    p.replace(init, 'X_ref = {0.0, 0.5, 0.5, 0.0, 0.0};\nY_ref = {0.0, 0.0, 0.5, 0.5, 0.0};',
              '-- digits "91": x forward, y to the left, m\nX_ref = %s;\nY_ref = %s;' % (X, Y))
    p.replace(init, 'Ld = 0.15; ', 'Ld = %s; ' % (Ld or '0.10'))
    if v:
        p.replace(init, 'v_pp = 0.12;', 'v_pp = %s;' % v)
    p.replace(init, 'K_pow = 200.0;', 'K_pow = %s;' % ('150.0' if real else '372.0'))
    p.replace(init, '(calibrate!)', '= 1 / (r * G)')
    p.replace(init, 'last_seg = 3; ', 'last_seg = %d; ' % (X.count(',') - 1))
    p.append(init, 'control_l = 0.0;  -- number type, needed to generate the robot code\ncontrol_r = 0.0;')
    if init_extra:
        p.append(init, init_extra)
    law = p.find('Function', 'kappa = 2')
    p.replace(law, 'dist_goal = sqrt((X_ref[last_seg + 1] - x) ^ 2 + (Y_ref[last_seg + 1] - y) ^ 2);',
              'dist_goal = Ld - (t2 - 1) * sqrt(qa);    -- path left to the end of the segment')
    p.remove(p.find('Function', '-0.81'))
    calibration(p, p.find('Function', 'P02 = 0.0'), init)
    finish(p, p.find('PreconditionalLoop'), init)
    p.wheels('M4', 'M3')
    p.robot_start(0, 0, 270)
    return p


# ------------------------------------------------------------------------------------------------ Lab 15
PX = 0.0035                                     # professor's lidar.qrs keeps its world in pixels: 16 px = 5.6 cm


def lab15_walls():
    """walls of the professor's room, metres, 2D-model axes (y down)"""
    meta = zipfile.ZipFile(D15 / 'lidar.qrs').read('metaInfo.xml').decode()
    world = html.unescape(re.search(r'<info value="([^"]*)" key="worldModel"', meta).group(1))
    out = []
    for w in re.findall(r'<wall [^>]*/>', world):
        e, b = (tuple(float(v) * PX for v in re.search(r'\b%s="([^"]+)"' % k, w).group(1).split(':')) for k in ('end', 'begin'))
        out.append(b + e)
    return out


def lidar_world(p):
    """the professor's room and lidar (position on the robot as in lidar.qrs) in the current world format"""
    walls = ''.join('<wall id="{%08d-0000-4000-8000-000000000000}" begin="%.4f:%.4f" end="%.4f:%.4f" fill="#ff000000" '
                    'stroke="#ff000000" stroke-style="none" stroke-width="0.035"/>' % ((i + 1,) + w)
                    for i, w in enumerate(lab15_walls()))
    lidar = ('<sensor direction="0" port="LidarPort###input######lidar" position="%.4f:%.4f" '
             'type="kitBase::robotModel::robotParts::LidarSensor"/>' % (49 * PX, 22 * PX))
    if 'worldModel.xml' not in p.data:          # old project: its world sits in metaInfo.xml
        base = Qrs(D13 / 'Moving_to_pose.qrs')
        p.put('worldModel.xml', base.text('worldModel.xml'))
        p.put('metaInfo.xml', re.sub(r'\s*<info(?=[^<]*?key="worldModel")(?:\s+\w+="[^"]*")+\s*/>', '', p.text('metaInfo.xml')))
    p.world(lambda w: re.sub(r'<walls\s*/>', '<walls>%s</walls>' % walls, w).replace('</sensors>', lidar + '</sensors>'))
    p.wheels('M4', 'M3')
    p.robot_start(0, 0, 0)


def lab15_view(real=False):
    """the Python program of the professor's lidar.qrs, line by line in blocks"""
    p = Qrs(D15 / 'lidar.qrs', seed='lab15view')
    F = lambda x, y, body: p.add('Function', x, y, name='Function', Init='false', Body=body)
    start = p.find('InitialNode'); end = p.find('FinalNode')
    p.unlink(start, end); p.move(start, -125, 50); p.move(end, 0, 550)
    init = F(-125, 200, 'w = 240;\nh = 280;\nscale = 0.5;          -- pixels per cm\nwaitTimer = 500;      -- ms\n'
                        'moveControl = 0;\ndata = {0};           -- the scan: a list of numbers\nspeed = %s;          -- motor power, %%%s'
             % (('0', ' (0: stand still, turn the robot by hand)') if real else ('100', '')))
    loop = p.add('PreconditionalLoop', 0, 200, name='Loop', Condition='buttonUp == 0')
    move = F(100, 200, 'moveControl = moveControl + 1;\npower = speed * sgn(sin(moveControl / 2));   -- forward, then back')
    m3 = p.add('TrikV6EnginesForward', 200, 200, name='Motors Forward', Ports='M3', Power='power', Mode='brake')
    m4 = p.add('TrikV6EnginesForward', 300, 200, name='Motors Forward', Ports='M4', Power='power', Mode='brake')
    clear = p.add('ClearScreen', 400, 200, name='Clear Screen', Redraw='false')
    read = p.add('TrikReadLidar', 500, 200, name='Read Lidar', variable='data')
    zero = F(600, 200, 'i = 0;')
    lp = p.add('PreconditionalLoop', 700, 200, name='Loop', Condition='i < 360')
    pt = F(800, 200, 'distance = data[i];            -- cm, 0 = nothing seen\ntheta = i * pi / 180;\nx = distance * cos(theta);\n'
                     'y = distance * sin(theta);\nx_px = min(w - 1, max(0, floor(x * scale + w / 2)));\n'
                     'y_px = min(h - 1, max(0, floor(y * scale + h / 2)));')
    cond = p.add('IfBlock', 900, 200, name='If', Condition='distance > 0')
    px = p.add('TrikDrawPixel', 1000, 200, name='Draw Pixel', XCoordinatePix='x_px', YCoordinatePix='y_px', Redraw='false')
    fi = p.add('FiBlock', 900, 325, name='Fi')
    nxt = F(800, 325, 'i = i + 1;')
    line = p.add('TrikDrawLine', 700, 425, name='Draw Line', X1CoordinateLine='w / 2', Y1CoordinateLine='h / 2',
                 X2CoordinateLine='w', Y2CoordinateLine='h / 2', Redraw='true')
    tick = p.add('Timer', 300, 425, name='Timer', Delay='waitTimer')
    for x, y, t in ((-150, 125, 'Settings'), (75, 125, 'Forward, back'), (475, 125, 'Read the scan'), (775, 125, 'Angle, distance to pixel'),
                    (675, 500, 'Robot forward line')):
        p.add('CommentBlock', x, y, name='Comment', Comment=t)
    p.link(start, init); p.link(init, loop); p.link(loop, move, 'iteration')
    for a, b in ((move, m3), (m3, m4), (m4, clear), (clear, read), (read, zero), (zero, lp)):
        p.link(a, b)
    p.link(lp, pt, 'iteration'); p.link(pt, cond); p.link(cond, px, 'true'); p.link(cond, fi, 'false')
    p.link(px, fi, ports=(2.5, 1.5)); p.link(fi, nxt); p.link(nxt, lp, ports=(3.5, 2.75)); p.link(lp, line, ports=(2.25, 0.5)); p.link(line, tick)
    p.link(tick, loop, ports=(3.5, 2.75))
    st = p.add('TrikV6EnginesStop', 0, 475, name='Stop Motors', Mode='brake', Ports='M3, M4')
    p.link(loop, st, ports=(2.25, 0.5)); p.link(st, end)
    lidar_world(p)
    return p


# route through the professor's room (2D model) and a small default loop for a real floor: x forward, y left, m
ROUTE_SIM = ('{0, 1.6, 1.6, 1.6, 0.3, -0.9, -0.9}', '{0, 0, 0.75, -0.6, -0.65, 0.1, 0.75}',
             '{0, 0, pi/2, -pi/2, pi, 2.58, pi/2}', '{0, pi/2, -pi/2, pi, 2.58, pi/2, pi/2}')
ROUTE_REAL = ('{0, 0.6, 0.6, 0, 0}', '{0, 0, 0.6, 0.6, 0}', '{0, 0, pi/2, pi, -pi/2}', '{0, pi/2, pi, -pi/2, 0}')


def lab15_map(real=False, poses=None):
    """Lab 13 program (professor's Moving_to_pose.qrs) + a scan at every pose"""
    p = lab13(real, poses=poses or (ROUTE_REAL if real else ROUTE_SIM))
    p.seed, p.n = 'lab15map', 0
    init = p.find('Function', 'arrived = 0;\n')
    p.append(init, '-- lidar: direction of the numbers (-1 clockwise), angle of number 0, place on the robot\n'
                   'scan = {0};\nl_sign = -1;\nl_zero = 0.0;    -- rad\nl_x = %s;      -- m in front of the wheel axle\n'
                   '-- map on the robot screen\nx_scr = 120;\ny_scr = 160;\nscale = 40;       -- pixels per metre'
             % ('0.05' if real else '0.135'))
    p.replace(init, 'v_min = 20;', 'v_min = 20;\nv_max = %d;' % (50 if real else 90))
    # stand still at the pose before the scan, and do not rush on long legs
    p.set(p.find('PreconditionalLoop', 'eps_th'),
          Condition='(arrived == 0) or (abs(turn) > eps_th) or (abs(gyro) > 1000)')
    p.replace(init, 'eps_th = %s;' % ('0.07' if real else '0.02'), 'eps_th = 0.1; ')
    spot = p.find('Function', '-- turn on the spot')
    p.replace(spot, 'steer = sgn(turn) * max(k_alpha * abs(turn), u_turn);',
              'steer = sgn(turn) * max(k_alpha * abs(turn), u_turn) * sgn(max(abs(turn) - eps_th, 0));')
    ctl = p.find('Function', '-- control calc')
    p.replace(ctl, 'control_l = (k_rho * distance + v_min) * cos(courseAngle) - steer;\n'
                   'control_r = (k_rho * distance + v_min) * cos(courseAngle) + steer;',
              'speed = min(k_rho * distance + v_min, v_max);\ncontrol_l = speed * cos(courseAngle) - steer;\n'
              'control_r = speed * cos(courseAngle) + steer;')
    # new file, removed at the start like the first one
    rm, st0 = p.find('TrikRemoveFile'), p.find('Function', 'P02 = 0.0')
    x, y = p.pos(rm)
    rm2 = p.add('TrikRemoveFile', x + 125, y, name='Remove File', File='map_data.txt')
    p.unlink(rm, st0); p.link(rm, rm2); p.link(rm2, st0, ports=(2.5, 1.5))
    # the scan between "pose reached" and "next pose"
    loop, nxt = p.find('PreconditionalLoop', 'eps_th'), p.find('Function', 'i = i +1')
    call, sub = p.add_subprogram('Scan and map', *(p.pos(nxt)[0], p.pos(nxt)[1] - 100))
    p.unlink(loop, nxt); p.link(loop, call); p.link(call, nxt)
    p.add('CommentBlock', p.pos(nxt)[0] + 75, p.pos(nxt)[1] - 100, name='Comment', Comment='Lidar scan')

    A = lambda typ, x, y, **kw: p.add(typ, x, y, sub, **kw)
    a = [A('InitialNode', 0, 0, name='Initial Node'),
         A('TrikV6EnginesStop', 0, 100, name='Stop Motors', Mode='brake', Ports='M3, M4'),
         A('TrikWriteToFile', 125, 100, name='Write to File', File='trajectory_data.txt', Text='str'),
         A('TrikReadLidar', 0, 200, name='Read Lidar', variable='scan'),
         A('Function', 0, 300, name='Function', Init='false', Body='str = "";      -- the drive log is saved here, while the robot stands\nj = 0;\nline = i .. "," .. x .. "," .. y .. "," .. course;\n-- pose of this scan'),
         A('PreconditionalLoop', 0, 425, name='Loop', Condition='j < 360')]
    pt = A('Function', 125, 425, name='Function', Init='false',
           Body='d = scan[j];                     -- distance, cm (0 = nothing seen)\nline = line .. "," .. d;\n'
                'beam = course + l_zero + l_sign * j * pi / 180;\n'
                'x_m = x + l_x * cos(course) + d / 100 * cos(beam);   -- the hit point in the room\n'
                'y_m = y + l_x * sin(course) + d / 100 * sin(beam);')
    cond = A('IfBlock', 250, 425, name='If', Condition='d > 0')
    px = A('TrikDrawPixel', 375, 425, name='Draw Pixel', XCoordinatePix='floor(x_scr - y_m * scale)',
           YCoordinatePix='floor(y_scr - x_m * scale)', Redraw='false')
    fi = A('FiBlock', 250, 550, name='Fi')
    nxt = A('Function', 125, 550, name='Function', Init='false', Body='j = j + 1;')
    b = [A('TrikWriteToFile', 0, 650, name='Write to File', File='map_data.txt', Text='line .. "\\n"'),
         A('TrikPrintText', 0, 750, name='Print Text', PrintText='"scan " .. i', Evaluate='true', XCoordinateText='1',
           YCoordinateText='1', FontSize='20', Redraw='true'),
         A('Function', 0, 850, name='Function', Init='false', Body='prev_time = time();   -- the scan time must not be integrated by the gyro'),
         A('FinalNode', 0, 950, name='Final Node')]
    for x, y, t in ((100, 325, 'Beam to a point of the room'), (350, 350, 'Point on the screen')):
        A('CommentBlock', x, y, name='Comment', Comment=t)
    for u, v in zip(a, a[1:]):
        p.link(u, v)
    p.link(a[-1], pt, 'iteration'); p.link(pt, cond); p.link(cond, px, 'true')
    p.link(cond, fi, 'false'); p.link(px, fi, ports=(2.5, 1.5)); p.link(fi, nxt); p.link(nxt, a[-1], ports=(3.5, 2.75))
    p.link(a[-1], b[0], ports=(2.25, 0.5))
    for u, v in zip(b, b[1:]):
        p.link(u, v)
    lidar_world(p)
    return p


def main():
    for real in (False, True):
        for d, lab, name, build in ((D13, 'Lab13', 'Moving_to_pose', lab13), (D14, 'Lab14', 'Square_pure_pursuit', lab14),
                                    (D15, 'Lab15', 'lidar', lab15_view), (D15, 'Lab15', 'lidar_mapping', lab15_map)):
            (d / lab).mkdir(exist_ok=True)
            build(real).save(d / lab / (name + ('_91.qrs' if real else '_91_sim.qrs')))
    print('programs written')


if __name__ == '__main__':
    main()
