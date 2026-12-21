"""Draw a .qrs diagram as TRIK Studio shows it (its own block icons, its own block positions) for the PDFs.

Every block can get a number and a label; the frame shows what was done to the professor's file:
none = original, orange = edited, green = new, blue = moved.
"""
import base64
import html
from pathlib import Path

from common import esc
from qrs_edit import Qrs, kind, props_of, TEXT_KEYS

ICONS = Path(__file__).resolve().parent / 'icons'
COL = {'edit': '#f47230', 'new': '#00a884', 'moved': '#257de0'}
LOOPS = ('Loop', 'PreconditionalLoop')
SVG_CREDIT = 'Block icons: TRIK Studio, T. Yanchuk, CC BY 4.0'
_cache = {}


def icon_uri(k):
    if k not in _cache:
        _cache[k] = 'data:image/png;base64,' + base64.b64encode((ICONS / (k + '.png')).read_bytes()).decode()
    return _cache[k]


def icon(k, size=30):
    return f'<img src="{icon_uri(k)}" style="width:{size}px;height:{size}px;vertical-align:middle">'


def status(new, old):
    """{block: 'same' | 'edit' | 'new' | 'moved'} compared with the professor's file (blocks keep their ids)"""
    O = {old.lid(g): g for g in old.blocks()} if old else {}
    out = {}
    for g in new.blocks():
        o = O.get(new.lid(g))
        if o is None:
            out[g] = 'new'; continue
        a, b = props_of(new.l(g)), props_of(old.l(o))
        ch = any((a.get(k) or '').replace('\r', '') != (b.get(k) or '').replace('\r', '') for k in TEXT_KEYS + ('Ports',))
        out[g] = 'edit' if ch else 'same'
    return out


def route(q, a, b, guard, blocks):
    """orthogonal line between two blocks, block icons are 50 x 50"""
    (xa, ya), (xb, yb) = q.pos(a), q.pos(b)
    ka, kb = kind(a), kind(b)
    ca, cb = (xa + 25, ya + 25), (xb + 25, yb + 25)
    if abs(ya - yb) < 10:
        s = 1 if xb > xa else -1
        return [(ca[0] + 25 * s, ca[1]), (cb[0] - 25 * s, ca[1])]
    if abs(xa - xb) < 10:
        s = 1 if yb > ya else -1
        return [(ca[0], ca[1] + 25 * s), (ca[0], cb[1] - 25 * s)]
    sx, sy = (1 if xb > xa else -1), (1 if yb > ya else -1)
    hv = [(ca[0] + 25 * sx, ca[1]), (cb[0], ca[1]), (cb[0], cb[1] - 25 * sy)]
    vh = [(ca[0], ca[1] + 25 * sy), (ca[0], cb[1]), (cb[0] - 25 * sx, cb[1])]
    if kb in LOOPS:
        if ya > yb:                                         # from below: beside the exit line of the loop
            if any(abs(q.pos(c)[0] - xb) < 40 and abs(q.pos(c)[1] - ya) < 40 for c in blocks):
                m = (ca[0] + 25 * sx + cb[0] - 25 * sx) / 2
                return [(ca[0] + 25 * sx, ca[1]), (m, ca[1]), (m, cb[1] + 14), (cb[0] - 25 * sx, cb[1] + 14)]
            return [hv[0], (cb[0] - 13 * sx, ca[1]), (cb[0] - 13 * sx, cb[1] + 25)]
        return hv
    if kb == 'FiBlock':
        return hv if ya > yb else vh
    if ka == 'IfBlock' and guard == 'true':
        return hv
    return vh


def wrap2(text, x, y, anchor, size, color='#191919', weight=600):
    lines = text.split('\n')
    return ''.join(f'<text x="{x:g}" y="{y + i * size * 1.12:g}" text-anchor="{anchor}" font-size="{size}" font-weight="{weight}" fill="{color}" stroke="#fff" stroke-width="4" paint-order="stroke" stroke-linejoin="round">{html.escape(l)}</text>'
                   for i, l in enumerate(lines))


def block_map(path, orig, labels, sub=False, size=15.5, pad=(62, 26, 26, 40), only=None, style=''):
    """labels: [(kind, text in the block, label, side b/t/l/r, number or None)] -> inline <svg>"""
    q = Qrs(path); old = Qrs(orig) if orig else None
    st = status(q, old)
    d = [x for x in q.diagrams() if (x != q.main()) == sub][0]
    B = [g for g in q.blocks(d) if kind(g) != 'CommentBlock']
    if only:
        B = [g for g in B if only(q.pos(g))]
    lab = {}
    for typ, contains, text, side, num in labels:
        hit = [g for g in B if kind(g) == typ and any(contains in (q.get(g, k) or '') for k in TEXT_KEYS + ('Ports', 'name', 'variable'))]
        assert len(hit) == 1, (typ, contains, len(hit))
        lab[hit[0]] = (text, side, num)
    xs, ys = [q.pos(g)[0] for g in B], [q.pos(g)[1] for g in B]
    x0, y0, x1, y1 = min(xs) - pad[0], min(ys) - pad[1], max(xs) + 50 + pad[2], max(ys) + 50 + pad[3]
    o = [f'<svg viewBox="{x0:g} {y0:g} {x1 - x0:g} {y1 - y0:g}" style="width:100%;display:block;background:#fff;{style}" font-family="Inter,Segoe UI,DejaVu Sans,sans-serif">',
         '<defs><marker id="ah" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto-start-reverse"><path d="M0,0 L10,5 L0,10 z" fill="#3b4350"/></marker>'
         '<pattern id="gr" width="50" height="50" patternUnits="userSpaceOnUse"><path d="M50,0 L0,0 L0,50" fill="none" stroke="#eef0f3" stroke-width="1"/></pattern></defs>',
         f'<rect x="{x0:g}" y="{y0:g}" width="{x1 - x0:g}" height="{y1 - y0:g}" fill="url(#gr)"/>']
    for _, a, b, g in q.links(d):
        if a not in B or b not in B:
            continue
        P = route(q, a, b, g, [c for c in B if c not in (a, b)])
        o.append('<polyline points="%s" fill="none" stroke="#3b4350" stroke-width="1.7" marker-end="url(#ah)"/>' % ' '.join('%g,%g' % p for p in P))
        if g:
            (xa, ya), (xb, yb) = P[0], P[1]
            if abs(ya - yb) < 1:
                s = 1 if xb > xa else -1
                o.append(f'<text x="{xa + 4 * s:g}" y="{ya - 4:g}" text-anchor="{"start" if s > 0 else "end"}" font-size="10.5" fill="#666">{dict(iteration="repeat").get(g, g)}</text>')
            else:
                o.append(f'<text x="{xa + 5:g}" y="{ya + 13:g}" font-size="10.5" fill="#666">{g}</text>')
    for g in B:
        x, y = q.pos(g); c = COL.get(st[g])
        if c and orig:
            o.append(f'<rect x="{x - 4:g}" y="{y - 4:g}" width="58" height="58" rx="8" fill="{c}" fill-opacity=".22" stroke="{c}" stroke-width="2.4"/>')
        o.append(f'<image href="{icon_uri(kind(g))}" x="{x:g}" y="{y:g}" width="50" height="50"/>')
        if g in lab:
            text, side, num = lab[g]; n = text.count('\n') + 1
            if side == 'b':
                o.append(wrap2(text, x + 25, y + 54 + size, 'middle', size))
            elif side == 't':
                o.append(wrap2(text, x + 25, y - 10 - (n - 1) * size * 1.12, 'middle', size))
            elif side == 'r':
                o.append(wrap2(text, x + 60, y + 25 + size * .36 - (n - 1) * size * .56, 'start', size))
            else:
                o.append(wrap2(text, x - 10, y + 25 + size * .36 - (n - 1) * size * .56, 'end', size))
            if num is not None:
                o.append(f'<circle cx="{x + 3:g}" cy="{y + 3:g}" r="11" fill="#191919"/><text x="{x + 3:g}" y="{y + 7.6:g}" text-anchor="middle" font-size="13" font-weight="700" fill="#fff">{num}</text>')
    return ''.join(o) + '</svg>'


def legend(moved=False):
    it = [('#fff', '#c4c9d1', "professor's block, unchanged"), ('#fcdccb', COL['edit'], 'text edited'), ('#c7eee3', COL['new'], 'new block')]
    return '<div style="display:flex;gap:18px;font-size:8.4pt;margin:3px 0 6px 0;align-items:center">' + ''.join(
        f'<span><span style="display:inline-block;width:13px;height:13px;border-radius:3px;background:{f};border:2px solid {e};vertical-align:-2px"></span> {t}</span>' for f, e, t in it) + \
        f'<span class="muted" style="margin-left:auto;font-size:7pt">{SVG_CREDIT}</span></div>'


def changed(new, old='', pt=8.2):
    """light code pane; lines that are not in the professor's block are orange, his removed lines are struck through below"""
    olds = [l.strip() for l in old.replace('\r', '').splitlines() if l.strip()]
    news = [l.strip() for l in new.replace('\r', '').splitlines()]
    out = []
    for l in new.replace('\r', '').strip('\n').splitlines():
        c, _, k = l.partition('--')
        t = esc(c) + (f'<span class="cm">--{esc(k)}</span>' if k or '--' in l else '')
        hit = bool(old) and l.strip() and l.strip() not in olds
        out.append(f'<span class="{"hit" if hit else "ln"}">{t or " "}</span>')
    return f'<pre class="lc" style="font-size:{pt}pt">' + ''.join(out) + '</pre>'


CSS = """
pre.lc { background:#f7f8fa; color:#191919; border:1px solid #e3e6ee; border-radius:7px; padding:6px 0; margin:0 0 6px 0; line-height:1.4;
         font-family:'JetBrains Mono','Consolas','DejaVu Sans Mono',monospace; white-space:pre-wrap; }
pre.lc span.ln, pre.lc span.hit { display:block; padding:0 9px; } pre.lc span.hit { background:#fde3d3; }
pre.lc .cm { color:#7a8494; }
.bh { display:flex; align-items:center; gap:8px; margin:0 0 5px 0; } .bh b { font-size:11pt; }
.bh .n { background:#191919; color:#fff; border-radius:50%; width:19px; height:19px; display:inline-flex; align-items:center; justify-content:center; font-size:8.5pt; font-weight:700; }
.bh .st { font-size:7.4pt; font-weight:700; border-radius:9px; padding:0 7px; color:#fff; }
"""


def head(num, k, title, st='same'):
    name = dict(same=('original', '#8a93a3'), edit=('edited', COL['edit']), new=('new', COL['new']))[st]
    n = f'<span class="n">{num}</span>' if num is not None else ''
    return f'<div class="bh">{n}{icon(k, 28)}<b>{title}</b><span class="st" style="background:{name[1]}">{name[0]}</span></div>'
