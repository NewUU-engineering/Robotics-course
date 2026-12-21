"""Run the lab programs in the TRIK Studio 2D model (headless) and keep the logs in each lab's sim_logs/.

    python3 run_sims.py                 # all experiments, 4 at a time
    python3 run_sims.py mtp_91_turn     # only these

<name>.txt       = trajectory_data.txt written by the program itself (theta_l,theta_r,gyro,t)
<name>_truth.csv = true pose of the robot from the simulator, start frame: t (s), x, y (m), heading (rad), every 5th sample
Needs TRIK Studio's 2D-model; TRIK_SIM may name another sim.py-compatible command.
"""
import math
import os
import shlex
import shutil
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import make_programs as mp

SIM = shlex.split(os.environ.get('TRIK_SIM', '%s %s' % (
    sys.executable, mp.REPO / 'trik-studio-skill' / 'trik-studio' / 'scripts' / 'sim.py')))

# gain-set tests: one pose, no turn on the spot (eps_th = 7), v_min = 0 as in the theory
POSE1 = ('{0.4}', '{0.4}', '{0}', '{0}')
POSE2 = ('{0.6}', '{0}', '{pi/2}', '{pi/2}')
SETS = {'A_stable': (100, 0, 50, -20), 'B_kbeta0': (100, 0, 50, 0), 'C_kalpha_small': (100, 0, 2, -20),
        'D_not_strong': (100, 0, 50, -50)}


def gain_test(pose, g):
    p = mp.lab13(False, poses=pose, gains=dict(zip(('k_rho', 'v_min', 'k_alpha', 'k_beta'), g)),
                 init_extra='-- gain test: stop at the point, at most 20 s\neps_th = 7;\nt = 0;')
    p.set(p.find('PreconditionalLoop', 'eps_th'), Condition='((arrived == 0) or (abs(turn) > eps_th)) and (t < 21000)')
    return p


EXP = {}
for c in ('turn', 'bisector', 'out'):
    EXP['mtp_91_' + c] = (mp.D13 / 'Lab13', lambda c=c: mp.lab13(False, c))
for k, g in SETS.items():
    EXP['test1_' + k] = (mp.D13 / 'Lab13', lambda g=g: gain_test(POSE1, g))
for k in ('A_stable', 'D_not_strong'):
    EXP['test2_' + k] = (mp.D13 / 'Lab13', lambda g=SETS[k]: gain_test(POSE2, g))
for ld in (0.05, 0.10, 0.15, 0.25):
    EXP['pp_Ld%02d' % round(100 * ld)] = (mp.D14 / 'Lab14', lambda ld=ld: mp.lab14(False, Ld='%.2f' % ld))
EXP['gtg_91'] = (mp.D14 / 'Lab14', lambda: mp.lab13(False, 'out', gains=dict(k_beta=0), init_extra='eps_th = 7;   -- go to goal: no heading control'))
EXP['mapping'] = (mp.D15 / 'Lab15', lambda: mp.lab15_map(False))


def thin(src, dst, every=5):
    rows = [list(map(float, r.split(','))) for r in Path(src).read_text().split('\n')[1:] if r]
    t0, x0, y0, h0 = rows[0]
    out = ['t,x,y,theta']
    a0 = math.radians(-h0)                       # the simulator's y axis points down, angles are clockwise
    for r in rows[::every] + [rows[-1]]:
        dx, dy = (r[1] - x0) / 100, -(r[2] - y0) / 100
        out.append('%.3f,%.4f,%.4f,%.4f' % ((r[0] - t0) / 1000, dx * math.cos(a0) + dy * math.sin(a0),
                                            -dx * math.sin(a0) + dy * math.cos(a0), math.radians(h0 - r[3])))
    Path(dst).write_text('\n'.join(out) + '\n')


def one(name):
    lab, build = EXP[name]
    out = lab / 'sim_logs'; out.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory() as tmp:
        prog = Path(tmp) / (name + '.qrs'); build().save(prog)
        work = Path(tmp) / 'work'; csv = Path(tmp) / 'truth.csv'
        res = subprocess.run(SIM + ['run', str(prog), '--mode', 'diagram', '--timeout', '240', '--workdir', str(work),
                                    '--csv', str(csv)], capture_output=True, text=True)
        logs = [f for f in work.glob('*_data.txt')] if work.exists() else []
        if not logs or not csv.exists():
            return name + ' FAILED\n' + res.stdout[-1500:] + res.stderr[-1500:]
        for f in logs:
            shutil.copy(f, out / (name + ('.txt' if f.name.startswith('traj') else '_map.txt')))
        thin(csv, out / (name + '_truth.csv'))
        return name + ' | ' + ' | '.join(l.strip() for l in res.stdout.splitlines() if l.startswith(('robot:', '  moved')))


# the robot programs (*_91.qrs) on the computer model of the course robot (robot_twin.py), with a room for the lidar
ROOM = [(-.7, -.6, 1.5, -.6), (1.5, -.6, 1.5, 1.4), (1.5, 1.4, -.7, 1.4), (-.7, 1.4, -.7, -.6),
        (.2, .2, .4, .2), (.4, .2, .4, .4), (.4, .4, .2, .4), (.2, .4, .2, .2)]


def models():
    import robot_twin as rt
    for name, lab, prog in (('model_mtp_91_real', mp.D13 / 'Lab13', 'Moving_to_pose_91.qrs'),
                            ('model_pp_91_real', mp.D14 / 'Lab14', 'Square_pure_pursuit_91.qrs'),
                            ('model_mapping_real', mp.D15 / 'Lab15', 'lidar_mapping_91.qrs')):
        bot, V, ok = rt.run(lab / prog, seed=1, walls=ROOM if 'mapping' in name else ())
        for f, text in bot.files.items():
            (lab / 'sim_logs' / (name + ('.txt' if f.startswith('traj') else '_map.txt'))).write_text(text)
        rows = ['t,x,y,theta'] + ['%.3f,%.4f,%.4f,%.4f' % (t / 1000, x, y, h) for t, x, y, h in bot.truth[::10] + bot.truth[-1:]]
        (lab / 'sim_logs' / (name + '_truth.csv')).write_text('\n'.join(rows) + '\n')
        print(name, 'finished' if ok else 'NOT FINISHED', '%.1f s' % (bot.t / 1000))


if __name__ == '__main__':
    if sys.argv[1:] == ['models'] or not sys.argv[1:]:
        models()
        if sys.argv[1:]:
            sys.exit()
    with ThreadPoolExecutor(4) as ex:
        for r in ex.map(one, sys.argv[1:] or list(EXP)):
            print(r, flush=True)
