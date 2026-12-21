"""Pages of the lab PDFs (same style as the Lab 12 PDF). The code on the pages is read from the .qrs files."""
import re

from blockmap import CSS as CSS_BLOCKS, changed, head, status
from common import page, render, table
from qrs_edit import Qrs, TEXT_KEYS, kind

CSS_LAB = """
body { font-size: 11pt; line-height: 1.42; }
.lead { font-size: 12.5pt; } h3 { font-size: 12pt; } h4 { font-size: 11.2pt; }
table.t { font-size: 10pt; } table.t th { font-size: 9.2pt; text-transform: none; letter-spacing: 0; }
table.t td.r { white-space: nowrap; } .nb { white-space: nowrap; } table.t td { padding: 4px 6px; }
.grid { align-items: start; } .g21 { grid-template-columns: 1.9fr 1fr; } .g12 { grid-template-columns: 1fr 1.9fr; } .g53 { grid-template-columns: 1.6fr 1fr; } .g32 { grid-template-columns: 1.35fr 1fr; } .g4 { grid-template-columns: repeat(4, 1fr); }
.small { font-size: 10pt; } .formula { font-size: 12pt; } .formula .lbl { font-size: 9pt; }
code, .mono { font-size: 9.6pt; } pre.code { font-size: 8.8pt; } .cap { font-size: 9pt; }
.ph h2 { font-size: 19pt; } .step .box { height: 74px; } .step .box span { font-size: 8.6pt; } .step .cap { font-size: 9pt; }
.tile .k, .tile .s { font-size: 9pt; } .mat td { font-size: 11pt; } .qa .q { font-size: 11.5pt; } .qa { margin-bottom: 10px; }
.page { padding-top: 10mm; } .foot { font-size: 8pt; }
.msg { font-size: 12.5pt; font-weight: 650; margin: 0 0 8px 0; }
.blk { break-inside: avoid; margin-bottom: 10px; } .blk p { font-size: 10.4pt; }
.todo { background: repeating-linear-gradient(45deg,#fff,#fff 8px,#fff8e6 8px,#fff8e6 16px); border: 1.5px dashed #f2a600; border-radius: 8px; padding: 8px 11px; margin-bottom: 7px; }
""" + CSS_BLOCKS


def tidy(doc):
    """outside tags and code: no line break between a number and its unit"""
    out = []
    for x in re.split(r'(<svg.*?</svg>|<pre.*?</pre>|<code>.*?</code>|<[^>]+>)', doc, flags=re.S):
        if not x.startswith('<'):
            x = re.sub(r'(\d(?:\.\d)?e-\d+)', r'<span class="nb">\1</span>', x)
            x = re.sub(r'(\d) (%|°/min|°/s|cm/s|cm|mm|ms|m/s|m|s|rad)(?![A-Za-z])', '\\1\u00a0\\2', x)
        out.append(x)
    return ''.join(out)


def note(col, title, txt, cls='small'):
    return f'<div class="note {col} {cls}">' + (f'<h4>{title}</h4>' if title else '') + f'{txt}</div>'


def qa(q, a, cls=''):
    return f'<div class="qa {cls}"><div class="q">{q}</div>{a}</div>'


def tile(k, v, s, color='#191919', cls=''):
    return f'<div class="tile"><div class="k">{k}</div><div class="v {cls}" style="color:{color}">{v}</div><div class="s">{s}</div></div>'


def steps(items):
    out = []
    for i, (big, small, cap) in enumerate(items):
        out.append(f'<div class="step{" dark" if i == len(items) - 1 else ""}"><div class="box"><b>{big}</b><span>{small}</span></div><div class="cap">{i + 1} · {cap}</div></div>')
    return '<div class="steps">' + '<div class="arrow">→</div>'.join(out) + '</div>'


class Program:
    """a program next to the professor's file it was made from"""

    def __init__(self, path, orig, against=None):
        self.q, self.o = Qrs(path), Qrs(orig) if orig else None
        self.st = status(self.q, self.o) if self.o else {}
        self.old = {self.o.lid(g): g for g in self.o.blocks()} if self.o else {}

    def find(self, typ, contains=''):
        hit = [g for g in self.q.blocks() if kind(g) == typ and any(contains in (self.q.get(g, k) or '') for k in TEXT_KEYS + ('Ports',))]
        assert len(hit) == 1, (typ, contains, len(hit))
        return hit[0]

    def text(self, typ, contains, key='Body'):
        g = self.find(typ, contains); o = self.old.get(self.q.lid(g))
        return self.q.get(g, key).replace('\r', ''), (self.o.get(o, key).replace('\r', '') if o else ''), self.st.get(g, 'same')

    def card(self, num, typ, contains, title, text='', key='Body', start=None, stop=None, pt=8.6, extra=''):
        """one block: number, icon, name, original/edited/new, its code (changed lines orange), a plain explanation"""
        new, old, st = self.text(typ, contains, key) if key else ('', '', self.st.get(self.find(typ, contains), 'same'))
        lines = [l for l in new.split('\n')]
        if start:
            i = next(k for k, l in enumerate(lines) if start in l); lines = lines[i:]
        if stop:
            i = next(k for k, l in enumerate(lines) if stop in l); lines = lines[:i + 1]
        while lines and not lines[-1].strip():
            lines.pop()
        body = changed('\n'.join(l for l in lines if l.strip()), old, pt) if key else ''
        return f'<div class="blk">{head(num, typ, title, st)}{body}{extra}{"<p>" + text + "</p>" if text else ""}</div>'


class Book:
    def __init__(self, foot, first):
        self.foot, self.first, self.pages = foot, first, []

    def add(self, num, title, tag, body):
        n = len(self.pages) + 1
        self.pages.append(page(num, title, tag, body, self.foot if n > 1 else self.first, n))

    def save(self, title, out, work=None, fit=1.4):
        render([tidy(p) for p in self.pages], title, out, work, CSS_LAB, fit=fit)
