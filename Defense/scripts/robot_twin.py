"""Run the blocks of a .qrs program on a model of the real course robot.

The TRIK 2D model has no motor lag, no stiction and a 10 ms loop; the real robot has a 60-80 ms loop and a
0.25 s motor lag (fitted on the Lab 10 - 12 logs). This file interprets the diagram block by block
(Function, If, loops, subprogram, motors, timer, files, gyroscope, encoders, lidar) against such a robot,
so `*_91.qrs` can be checked before it goes on the floor.

    python3 robot_twin.py prog.qrs            # prints the result of one run
"""
import math
import re
import sys

from qrs_edit import Qrs, kind

REAL = dict(r=0.042, B=0.194, G=0.16, stiction=12.0, Tm=0.25, block_ms=6.5, polarity=1,
            gyro_bias=0.17, gyro_noise=0.06, gyro_max=286.0, slip=0.01, lr=0.03, gyro_ccw=1,
            lidar_x=0.05)


# ------------------------------------------------------------------ TRIK expressions -> Python
def _split(s, sep):
    out, depth, q, cur, i = [], 0, None, '', 0
    while i < len(s):
        c = s[i]
        if q:
            if c == '\\':
                cur += s[i:i + 2]; i += 2; continue
            q = None if c == q else q
        elif c in '"\'':
            q = c
        elif c in '({[':
            depth += 1
        elif c in ')}]':
            depth -= 1
        elif depth == 0 and s.startswith(sep, i) and not (sep == '..' and s[i:i + 3] == '...'):
            out.append(cur); cur = ''; i += len(sep); continue
        cur += c; i += 1
    return out + [cur]


def _close(s, i):
    """index of the bracket that closes s[i]"""
    depth, q = 0, None
    for j in range(i, len(s)):
        c = s[j]
        if q:
            q = None if c == q and s[j - 1] != '\\' else q
        elif c in '"\'':
            q = c
        else:
            depth += (c == '(') - (c == ')')
            if depth == 0:
                return j
    raise SyntaxError(s)


FUN = {'sin', 'cos', 'atan2', 'atan', 'sqrt', 'abs', 'sgn', 'floor', 'ceil', 'min', 'max', 'time', 'print', 'exp'}


def expr(s):
    s = s.strip()
    parts = _split(s, '..')
    if len(parts) > 1:
        return '(' + ' + '.join('S(%s)' % expr(p) for p in parts) + ')'
    out, i = '', 0
    while i < len(s):
        c = s[i]
        if c in '"\'':
            j = i + 1
            while s[j] != c:
                j += 2 if s[j] == '\\' else 1
            out += s[i:j + 1]; i = j + 1; continue
        m = re.match(r'[A-Za-z_]\w*', s[i:])
        if m and not (i and s[i - 1].isdigit()):
            w = m.group(0)
            out += (' %s ' % w if w in ('and', 'or', 'not') else w if w in FUN else
                    {'pi': 'pi', 'true': 'True', 'false': 'False'}.get(w, 'V[%r]' % w))
            i += len(w); continue
        if c == '(':                       # inside the brackets the same rules apply again
            j = _close(s, i)
            out += '(' + ', '.join(expr(a) for a in _split(s[i + 1:j], ',') if a.strip()) + ')'; i = j + 1; continue
        if c == '{': c = '['
        elif c == '}': c = ']'
        elif c == '^': c = '**'
        elif s.startswith('~=', i): c = '!='; i += 1
        out += c; i += 1
    return out


def body(src):
    lines = []
    for ln in src.replace('\r', '').split('\n'):
        ln = _split(ln, '--')[0]
        lines += [p for p in _split(ln, ';')]
    joined, buf = [], ''
    for ln in lines:                       # arrays may span lines
        buf += ' ' + ln
        if buf.count('{') == buf.count('}') and buf.count('(') == buf.count(')'):
            joined.append(buf.strip()); buf = ''
    code = []
    for st in joined:
        if not st:
            continue
        m = re.match(r'([A-Za-z_]\w*)\s*(\[(.+?)\])?\s*=(?!=)(.*)', st, re.S)
        if m:
            tgt = 'V[%r]' % m.group(1) + ('[%s]' % expr(m.group(3)) if m.group(2) else '')
            code.append('%s = %s' % (tgt, expr(m.group(4))))
        else:
            code.append(expr(st))
    return compile('\n'.join(code), '<block>', 'exec')


class Vars(dict):
    def __init__(self, bot):
        super().__init__(); self.bot = bot

    def __missing__(self, k):
        return self.bot.sensor(k)


# ------------------------------------------------------------------ robot physics
class Robot:
    def __init__(self, seed=0, walls=(), pose=(0.0, 0.0, 0.0), **kw):
        import random
        self.p = dict(REAL, **kw); self.rng = random.Random(seed)
        self.t = 0.0; self.x, self.y, self.th = pose
        self.w = [0.0, 0.0]; self.u = [0.0, 0.0]; self.enc = [0.0, 0.0]; self.off = [0.0, 0.0]   # right M3, left M4
        self.om = 0.0; self.walls = walls; self.truth = [(0.0,) + tuple(pose)]; self.files = {}; self.screen = []
        s = self.p['lr']
        self.kg = [1 + self.rng.uniform(-s, s), 1 + self.rng.uniform(-s, s)]
        self.gb = self.p['gyro_bias'] * self.rng.choice((-1, 1)); self.maxw = 0.0

    def advance(self, ms):
        p, dt = self.p, 0.002
        for _ in range(max(1, int(round(ms / 2)))):
            for i in (0, 1):
                u = max(-100, min(100, self.u[i]))
                tgt = p['G'] * self.kg[i] * u
                if abs(u) < p['stiction'] and abs(self.w[i]) < 1.0:
                    tgt = 0.0
                self.w[i] += (tgt - self.w[i]) * (dt / p['Tm'] if p['Tm'] > 0 else 1)
                self.enc[i] += math.degrees(self.w[i] * dt)
            # +power makes the encoders count down on a robot with polarity -1; "forward" is encoder +
            vr = p['polarity'] * self.w[0] * p['r'] * (1 + self.rng.gauss(0, p['slip']))
            vl = p['polarity'] * self.w[1] * p['r'] * (1 + self.rng.gauss(0, p['slip']))
            v, self.om = (vr + vl) / 2, (vr - vl) / p['B']
            self.x += v * math.cos(self.th) * dt; self.y += v * math.sin(self.th) * dt; self.th += self.om * dt
            self.t += dt * 1000; self.maxw = max(self.maxw, abs(math.degrees(self.om)))
        self.truth.append((self.t, self.x, self.y, self.th))

    def sensor(self, k):
        if k in ('encoder3', 'encoder4'):
            i = 0 if k == 'encoder3' else 1
            return int(self.p['polarity'] * (self.enc[i] - self.off[i]))
        if k == 'gyroscope':
            g = math.degrees(self.om) * self.p['gyro_ccw'] + self.gb + self.rng.gauss(0, self.p['gyro_noise'])
            g = max(-self.p['gyro_max'], min(self.p['gyro_max'], g))
            return [0, 0, int(g * 1000), int(self.t * 3.906)]
        if k.startswith('button'):
            return 0
        raise NameError('variable %s used before it is set' % k)

    def lidar(self, sign=-1):
        """360 distances in cm, one per degree; sign = -1: index grows clockwise (as in the 2D model)"""
        out = []
        lx, ly = self.x + self.p['lidar_x'] * math.cos(self.th), self.y + self.p['lidar_x'] * math.sin(self.th)
        for i in range(360):
            a = self.th + sign * math.radians(i); ca, sa = math.cos(a), math.sin(a); best = 1e9
            for x1, y1, x2, y2 in self.walls:
                ex, ey = x2 - x1, y2 - y1; det = ca * (-ey) + ex * sa
                if abs(det) < 1e-12:
                    continue
                dx, dy = x1 - lx, y1 - ly
                s = (dx * (-ey) + ex * dy) / det; u = (ca * dy - sa * dx) / det
                if s > 0 and 0 <= u <= 1:
                    best = min(best, s)
            d = best * 100 + self.rng.gauss(0, 0.7)
            out.append(int(d) if 5 < d < 600 else 0)
        return out


# ------------------------------------------------------------------ diagram interpreter
PROPS = ('Body', 'Condition', 'Ports', 'Power', 'Delay', 'File', 'Text', 'Iterations', 'variable', 'outgoingExplosion',
         'XCoordinatePix', 'YCoordinatePix')


class Stop(Exception):
    pass


def run(path, seed=0, tmax=200.0, robot=None, init=None, **kw):
    """returns (robot, variables, finished?)"""
    q = Qrs(path); bot = robot or Robot(seed, **kw); V = Vars(bot)
    env = dict(V=V, pi=math.pi, sin=math.sin, cos=math.cos, atan2=math.atan2, atan=math.atan, sqrt=math.sqrt,
               abs=abs, sgn=lambda a: (a > 0) - (a < 0), floor=math.floor, ceil=math.ceil, min=min, max=max,
               exp=math.exp, print=lambda a: None, time=lambda: int(bot.t),
               S=lambda v: v if isinstance(v, str) else ('%g' % v if isinstance(v, float) and v == int(v) else str(v)))
    nxt = {}
    for _, a, b, g in q.links():
        if kind(a) != 'CommentBlock':
            nxt.setdefault(a, {})[g] = b
    diag = {q.lid(d): d for d in q.diagrams()}
    cache = {}

    def ev(s):
        if s not in cache:
            cache[s] = compile(expr(s), '<expr>', 'eval')
        return eval(cache[s], env)

    def play(d):
        b = q.find('InitialNode', diagram=d)
        while True:
            k = kind(b); cost = bot.p['block_ms']
            if k == 'FinalNode':
                return
            if bot.t > tmax * 1000:
                raise Stop
            if b not in info:
                info[b] = {x: q.get(b, x) for x in PROPS}
            get = info[b]
            g = ''
            if k == 'Function':
                if b not in cache:
                    cache[b] = body(get['Body'])
                exec(cache[b], env)
                if init and 'threshold' in get['Body'] and not init.get('_done'):
                    V.update({a: c for a, c in init.items() if a != '_done'}); init['_done'] = True
            elif k == 'IfBlock':
                g = 'true' if ev(get['Condition']) else 'false'
            elif k == 'PreconditionalLoop':
                g = 'iteration' if ev(get['Condition']) else ''
            elif k == 'Loop':
                n = cnt.get(b, 0); lim = ev(get['Iterations'])
                g, cnt[b] = ('iteration', n + 1) if n < lim else ('', 0)
            elif k == 'TrikV6EnginesForward':
                for port in re.split(r'\s*,\s*', get['Ports']):
                    bot.u[0 if port == 'M3' else 1] = ev(get['Power'])
            elif k == 'TrikV6EnginesStop':
                bot.u = [0.0, 0.0]
            elif k == 'Timer':
                cost = ev(get['Delay'])
            elif k == 'TrikV62ClearEncoder':
                bot.off = list(bot.enc)
            elif k == 'TrikRemoveFile':
                bot.files[get['File']] = ''
            elif k == 'TrikWriteToFile':
                bot.files[get['File']] = bot.files.get(get['File'], '') + env['S'](ev(get['Text']))
            elif k == 'TrikReadLidar':
                V[get['variable']] = bot.lidar()
            elif k == 'TrikDrawPixel':
                bot.screen.append((ev(get['XCoordinatePix']), ev(get['YCoordinatePix']))); cost = 0.3
            elif k == 'Subprogram':
                play(diag[get['outgoingExplosion']]); cost = 0
            bot.advance(cost)
            nx = nxt.get(b, {})
            b = nx.get(g, nx.get('', nx.get('false'))) if k == 'IfBlock' else nx[g]
    info, cnt = {}, {}
    try:
        play(q.main()); done = True
    except Stop:
        done = False
    return bot, V, done


if __name__ == '__main__':
    for s in range(3):
        bot, V, ok = run(sys.argv[1], seed=s)
        print('seed %d: %s after %.1f s at (%.3f, %.3f) m, %.0f deg; max turn rate %.0f deg/s; files %s' % (
            s, 'finished' if ok else 'NOT FINISHED', bot.t / 1000, bot.x, bot.y, math.degrees(bot.th), bot.maxw,
            {k: len(v) for k, v in bot.files.items()}))
