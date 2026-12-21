"""Edit a TRIK Studio project (.qrs) in place.

Unlike `qrs_tool.py build` (which writes a new diagram), this keeps every block, position, name,
comment and subprogram of the original file and only touches what is asked for. It is how the
programs of Labs 13-15 are made from the professor's files with minimal changes.

    p = Qrs('Moving_to_pose.qrs')
    f = p.find('Function', 'threshold = 0.05')      # block whose text contains this
    p.replace(f, 'r = 0.028', 'r = 0.042')          # exact text, must occur once
    b = p.add('TrikV6EnginesStop', -25, 450, Ports='M3, M4')
    p.unlink(loop, end); p.link(loop, b); p.link(b, end)
    p.save('out.qrs')
"""
import html
import re
import uuid
import zipfile

NS = 'qrm:/RobotsMetamodel/RobotsDiagram/'
ROOT = 'qrm:/ROOT_ID/ROOT_ID/ROOT_ID/ROOT_ID'
ROOT_FILE = 'tree/logical/ROOT_ID/ROOT_ID/ROOT_ID/ROOT_ID'
TAG = re.compile(r'<([\w:]+)((?:\s+\w+="[^"]*")+)\s*/>')
ATTR = re.compile(r'(\w+)="([^"]*)"')
TEXT_KEYS = ('Body', 'Condition', 'Power', 'Text', 'Comment', 'Delay', 'File', 'Iterations', 'variable')


def esc(v):
    v = str(v).replace('&', '&amp;').replace('<', '&lt;').replace('"', '&quot;')
    return v.replace('\n', '&#xa;').replace('\t', '&#x9;')


def kind(qid):
    return qid[len(NS):].split('/')[0]


def props_of(xml):
    out = {}
    for _, attrs in TAG.findall(xml):
        a = {k: html.unescape(v) for k, v in ATTR.findall(attrs)}
        if 'key' in a:
            out.setdefault(a['key'], a.get('value', ''))
    return out


def set_prop(xml, key, value):
    def repl(m):
        a = dict(ATTR.findall(m.group(2)))
        if a.get('key') != key or repl.done:
            return m.group(0)
        repl.done = True
        return '<%s key="%s" value="%s"/>' % (m.group(1), key, esc(value))
    repl.done = False
    new = TAG.sub(repl, xml)
    if not repl.done:
        raise KeyError(key)
    return new


def list_edit(xml, open_tag, close_tag, add=(), drop=()):
    """add / drop <object id=".."/> entries of <children> or <links type="qReal::IdList">"""
    name = open_tag.split()[0]
    empty = re.compile(r'<%s\s*/>' % re.escape(open_tag))
    full = re.compile(r'<%s\s*>(.*?)</%s>' % (re.escape(open_tag), re.escape(name)), re.S)
    m = full.search(xml)
    ids = re.findall(r'id="([^"]+)"', m.group(1)) if m else []
    ids = [i for i in ids if i not in drop] + list(add)
    body = ('<%s>\n%s    </%s>' % (open_tag, ''.join('      <object id="%s"/>\n' % i for i in ids), name)
            if ids else '<%s/>' % open_tag)
    return (full if m else empty).sub(lambda _: body, xml, count=1)


class Qrs:
    def __init__(self, path, seed=''):
        with zipfile.ZipFile(path) as z:
            self.names = z.namelist()
            self.data = {n: z.read(n) for n in self.names}
        self.seed, self.n = seed, 0
        # the professor's files carry an old Python program next to the diagram: drop it, the blocks are the program
        self.drop_code()

    # ---------------------------------------------------------- basics
    def text(self, name):
        return self.data[name].decode('utf-8')

    def put(self, name, text):
        if name not in self.data:
            self.names.append(name)
        self.data[name] = text.encode('utf-8')

    def path(self, qid, tree):
        return 'tree/%s/%s' % (tree, qid[len('qrm:/'):])

    def g(self, gid):
        return self.text(self.path(gid, 'graphical'))

    def lid(self, gid):
        return re.search(r'logicalId="([^"]+)"', self.g(gid)).group(1)

    def l(self, gid):
        return self.text(self.path(self.lid(gid), 'logical'))

    def new_id(self, typ):
        self.n += 1
        return '%s%s/{%s}' % (NS, typ, uuid.uuid5(uuid.NAMESPACE_URL, 'cs413/%s/%d' % (self.seed, self.n)))

    def drop_code(self):
        for key in ('activeCode', 'activeCodeLanguageExtension'):
            self.put('metaInfo.xml', re.sub(r'\s*<info(?=[^<]*?key="%s")(?:\s+\w+="[^"]*")+\s*/>' % key, '',
                                            self.text('metaInfo.xml')))

    # ---------------------------------------------------------- queries
    def diagrams(self):
        out = []
        for n in self.names:
            m = re.match(r'tree/graphical/(RobotsMetamodel/RobotsDiagram/(RobotsDiagramNode|SubprogramDiagram)/.+)', n)
            if m:
                out.append('qrm:/' + m.group(1))
        return sorted(out, key=lambda d: kind(d) != 'RobotsDiagramNode')

    def main(self):
        return self.diagrams()[0]

    def children(self, diagram):
        ch = re.search(r'<children>(.*?)</children>', self.g(diagram), re.S)
        return re.findall(r'id="([^"]+)"', ch.group(1)) if ch else []

    def blocks(self, diagram=None):
        return [c for d in ([diagram] if diagram else self.diagrams()) for c in self.children(d)
                if kind(c) != 'ControlFlow']

    def links(self, diagram=None):
        """[(link gid, from gid, to gid, guard)]"""
        out = []
        for d in ([diagram] if diagram else self.diagrams()):
            for c in self.children(d):
                if kind(c) == 'ControlFlow':
                    p = props_of(self.g(c))
                    out.append((c, p['from'], p['to'], props_of(self.l(c)).get('Guard', '')))
        return out

    def get(self, gid, key):
        return props_of(self.l(gid)).get(key, '')

    def pos(self, gid):
        return tuple(float(v) for v in props_of(re.sub(r'<graphicalParts>.*', '', self.g(gid), flags=re.S))['position'].split(','))

    def find(self, typ, contains='', diagram=None):
        hits = [b for b in self.blocks(diagram) if kind(b) == typ
                and any(contains in self.get(b, k) for k in TEXT_KEYS + ('Ports', 'name'))]
        if len(hits) != 1:
            raise LookupError('%s containing %r: %d matches' % (typ, contains, len(hits)))
        return hits[0]

    # ---------------------------------------------------------- edits
    def set(self, gid, **kw):
        f = self.path(self.lid(gid), 'logical')
        for k, v in kw.items():
            self.put(f, set_prop(self.text(f), k, v))

    def replace(self, gid, old, new, key='Body'):
        t = self.get(gid, key).replace('\r', '')
        if t.count(old) != 1:
            raise LookupError('%r occurs %d times in:\n%s' % (old, t.count(old), t))
        self.set(gid, **{key: t.replace(old, new)})

    def append(self, gid, text, key='Body'):
        self.set(gid, **{key: self.get(gid, key).rstrip('\n') + '\n' + text})

    def move(self, gid, x, y):
        f = self.path(gid, 'graphical')
        head, sep, tail = self.text(f).partition('<graphicalParts')
        self.put(f, set_prop(head, 'position', '%g, %g' % (x, y)) + sep + tail)

    def _register(self, lid, gid, diagram):
        self.put(ROOT_FILE, list_edit(self.text(ROOT_FILE), 'children', '', add=[lid]))
        f = self.path(diagram, 'graphical')
        self.put(f, list_edit(self.text(f), 'children', '', add=[gid]))
        for q, tree in ((lid, 'logical'), (gid, 'graphical')):     # zip directory entry of a new block type
            d = self.path(q, tree).rsplit('/', 1)[0] + '/'
            if d not in self.data:
                self.names.append(d); self.data[d] = b''

    def add(self, typ, x, y, diagram=None, name=None, **props):
        diagram = diagram or self.main()
        lid, gid = self.new_id(typ), self.new_id(typ)
        extra = ''.join('    <QString key="%s" value="%s"/>\n' % (k, esc(v)) for k, v in sorted(props.items()))
        self.put(self.path(lid, 'logical'),
                 '<object id="%s" parent="%s">\n  <children/>\n  <properties>\n%s    <qReal::Id key="from" value="%s"/>\n'
                 '    <incomingExplosions type="qReal::IdList"/>\n    <int key="linkShape" value="0"/>\n'
                 '    <links type="qReal::IdList"/>\n    <QString key="name" value="%s"/>\n'
                 '    <qReal::Id key="outgoingExplosion" value="qrm:/"/>\n    <qReal::Id key="to" value="%s"/>\n'
                 '  </properties>\n</object>\n' % (lid, ROOT, extra, ROOT, esc(name or typ), ROOT))
        w, h = (100, 50) if typ == 'CommentBlock' else (50, 50)
        self.put(self.path(gid, 'graphical'),
                 '<object logicalId="%s" id="%s" parent="%s">\n  <children/>\n  <properties>\n'
                 '    <QPolygon key="configuration" value="0, 0 : %d, 0 : %d, %d : 0, %d : "/>\n'
                 '    <qReal::Id key="from" value="%s"/>\n    <double key="fromPort" value="0"/>\n'
                 '    <links type="qReal::IdList"/>\n    <QString key="name" value="%s"/>\n'
                 '    <QPointF key="position" value="%g, %g"/>\n    <qReal::Id key="to" value="%s"/>\n'
                 '    <double key="toPort" value="0"/>\n  </properties>\n  <graphicalParts/>\n</object>\n'
                 % (lid, gid, diagram, w, w, h, h, ROOT, esc(name or typ), x, y, ROOT))
        self._register(lid, gid, diagram)
        return gid

    def _links_list(self, gid, add=(), drop=()):
        """add / drop are graphical link ids"""
        for q, tree, conv in ((gid, 'graphical', lambda i: i), (self.lid(gid), 'logical', self.lid)):
            f = self.path(q, tree)
            self.put(f, list_edit(self.text(f), 'links type="qReal::IdList"', '',
                                  add=[conv(i) for i in add], drop=[conv(i) for i in drop]))

    def _port_xy(self, gid, port):
        (x, y), side, fr = self.pos(gid), int(port) % 4, port - int(port)
        return {0: (x + fr * 50, y), 1: (x + 50, y + fr * 50),
                2: (x + (1 - fr) * 50, y + 50), 3: (x, y + (1 - fr) * 50)}[side]

    def link(self, a, b, guard='', ports=None, diagram=None):
        """ports = (from, to): 0.5 top, 1.5 right, 2.5 bottom, 3.5 left"""
        diagram = diagram or next(d for d in self.diagrams() if a in self.children(d))
        if ports is None:
            (xa, ya), (xb, yb) = self.pos(a), self.pos(b)
            dx, dy = xb - xa, yb - ya
            ports = ((2.5, 0.5) if dy > 0 else (0.5, 2.5)) if abs(dy) >= abs(dx) else \
                    ((1.5, 3.5) if dx > 0 else (3.5, 1.5))
        lid, gid = self.new_id('ControlFlow'), self.new_id('ControlFlow')
        (x0, y0), (x1, y1) = self._port_xy(a, ports[0]), self._port_xy(b, ports[1])
        self.put(self.path(lid, 'logical'),
                 '<object id="%s" parent="%s">\n  <children/>\n  <properties>\n    <QString key="Guard" value="%s"/>\n'
                 '    <qReal::Id key="from" value="%s"/>\n    <incomingExplosions type="qReal::IdList"/>\n'
                 '    <int key="linkShape" value="0"/>\n    <links type="qReal::IdList"/>\n'
                 '    <QString key="name" value="Link"/>\n    <qReal::Id key="outgoingExplosion" value="qrm:/"/>\n'
                 '    <qReal::Id key="to" value="%s"/>\n  </properties>\n</object>\n'
                 % (lid, ROOT, esc(guard), self.lid(a), self.lid(b)))
        self.put(self.path(gid, 'graphical'),
                 '<object logicalId="%s" id="%s" parent="%s">\n  <children/>\n  <properties>\n'
                 '    <QPolygon key="configuration" value="0, 0 : %g, %g : "/>\n    <qReal::Id key="from" value="%s"/>\n'
                 '    <double key="fromPort" value="%g"/>\n    <links type="qReal::IdList"/>\n'
                 '    <QString key="name" value="Link"/>\n    <QPointF key="position" value="%g, %g"/>\n'
                 '    <qReal::Id key="to" value="%s"/>\n    <double key="toPort" value="%g"/>\n  </properties>\n'
                 '  <graphicalParts/>\n</object>\n'
                 % (lid, gid, diagram, x1 - x0, y1 - y0, a, ports[0], x0, y0, b, ports[1]))
        self._register(lid, gid, diagram)
        self._links_list(a, add=[gid]); self._links_list(b, add=[gid])
        return gid

    def _delete(self, gid):
        lid = self.lid(gid)
        for d in self.diagrams():
            f = self.path(d, 'graphical')
            self.put(f, list_edit(self.text(f), 'children', '', drop=[gid]))
        self.put(ROOT_FILE, list_edit(self.text(ROOT_FILE), 'children', '', drop=[lid]))
        for n in (self.path(gid, 'graphical'), self.path(lid, 'logical')):
            del self.data[n]; self.names.remove(n)

    def unlink(self, a, b, guard=None):
        hits = [k for k, f, t, gd in self.links() if f == a and t == b and guard in (None, gd)]
        if len(hits) != 1:
            raise LookupError('%d links between the two blocks' % len(hits))
        self._links_list(a, drop=hits); self._links_list(b, drop=hits)
        self._delete(hits[0])

    def remove(self, gid):
        for k, f, t, _ in self.links():
            if gid in (f, t):
                for b in {f, t}:
                    self._links_list(b, drop=[k])
                self._delete(k)
        self._delete(gid)

    def add_subprogram(self, name, x, y, diagram=None, color=2):
        """new subprogram: returns (call block in the main diagram, subprogram diagram id)"""
        call = self.add('Subprogram', x, y, diagram, name=name, dynamicProperties='<properties/>\n')
        lid, gid = self.new_id('SubprogramDiagram'), self.new_id('SubprogramDiagram')
        shape = ('<picture sizex="50" sizey="50">\n<image x1="0" y1="0" y2="50" name="subprogramImages/subprogramBackgrounds/'
                 'color%d.svg" x2="50"/>\n<image x1="0" y1="0" y2="50" name="images/subprogramRobotsBlock.png" x2="50"/>\n'
                 '</picture>\n' % color)
        self.put(self.path(lid, 'logical'),
                 '<object id="%s" parent="%s">\n  <children/>\n  <properties>\n    <qReal::Id key="from" value="%s"/>\n'
                 '    <incomingExplosions type="qReal::IdList">\n      <object id="%s"/>\n    </incomingExplosions>\n'
                 '    <int key="linkShape" value="0"/>\n    <links type="qReal::IdList"/>\n    <QString key="name" value="%s"/>\n'
                 '    <qReal::Id key="outgoingExplosion" value="qrm:/"/>\n    <QString key="shape" value="%s"/>\n'
                 '    <qReal::Id key="to" value="%s"/>\n  </properties>\n</object>\n'
                 % (lid, ROOT, ROOT, self.lid(call), esc(name), esc(shape), ROOT))
        self.put(self.path(gid, 'graphical'),
                 '<object logicalId="%s" id="%s" parent="%s">\n  <children/>\n  <properties>\n'
                 '    <QPolygon key="configuration" value=""/>\n    <qReal::Id key="from" value="%s"/>\n'
                 '    <double key="fromPort" value="0"/>\n    <links type="qReal::IdList"/>\n'
                 '    <QString key="name" value="%s"/>\n    <QPointF key="position" value="-102, 0"/>\n'
                 '    <qReal::Id key="to" value="%s"/>\n    <double key="toPort" value="0"/>\n  </properties>\n'
                 '  <graphicalParts/>\n</object>\n' % (lid, gid, ROOT, ROOT, esc(name), ROOT))
        self.put(ROOT_FILE, list_edit(self.text(ROOT_FILE), 'children', '', add=[lid, gid]))
        for q, tree in ((lid, 'logical'), (gid, 'graphical')):
            d = self.path(q, tree).rsplit('/', 1)[0] + '/'
            if d not in self.data:
                self.names.append(d); self.data[d] = b''
        f = self.path(self.lid(call), 'logical')
        self.put(f, set_prop(self.text(f), 'outgoingExplosion', lid))
        return call, gid

    # ---------------------------------------------------------- 2D world
    def world(self, edit):
        """edit(xml) -> xml, applied to worldModel.xml and to its copy inside the diagram"""
        self.put('worldModel.xml', edit(self.text('worldModel.xml')))
        f = self.path(self.lid(self.main()), 'logical')
        p = props_of(self.text(f))
        if p.get('worldModel'):
            self.put(f, set_prop(self.text(f), 'worldModel', edit(p['worldModel'])))

    def wheels(self, left, right):
        port = lambda m: '%s###output###%s###' % (m, m.replace('M', '\u041c'))
        self.world(lambda w: re.sub(r'<wheels left="[^"]*" right="[^"]*"\s*/>',
                                    '<wheels left="%s" right="%s"/>' % (port(left), port(right)), w))

    def robot_start(self, x=0.0, y=0.0, direction=0.0):
        """start pose of the 2D robot (top-left corner of its box, in metres; direction in degrees, clockwise)"""
        def edit(w):
            w = re.sub(r'<robot direction="[^"]*" position="[^"]*">',
                       '<robot direction="%g" position="%g:%g">' % (direction, x, y), w)
            return re.sub(r'<startPosition direction="[^"]*"( id="[^"]*")? x="[^"]*" y="[^"]*"/>',
                          lambda m: '<startPosition direction="%g"%s x="%g" y="%g"/>'
                          % (direction, m.group(1) or '', x + 0.0875, y + 0.0875), w)
        self.world(edit)

    def save(self, path):
        with zipfile.ZipFile(path, 'w', zipfile.ZIP_DEFLATED) as z:
            for n in self.names:
                i = zipfile.ZipInfo(n, date_time=(2026, 12, 21, 12, 0, 0))
                i.compress_type = zipfile.ZIP_STORED if n.endswith('/') else zipfile.ZIP_DEFLATED
                i.external_attr = (0o40755 << 16 | 0x10) if n.endswith('/') else 0o644 << 16
                z.writestr(i, self.data[n])


def diff(a, b):
    """what changed between two projects: [(block type, what, before, after)]"""
    A = {a.lid(g): (g, props_of(a.l(g))) for g in a.blocks()}
    B = {b.lid(g): (g, props_of(b.l(g))) for g in b.blocks()}
    out = []
    for k in A:
        if k not in B:
            out.append((kind(k), 'removed', A[k][1], None))
            continue
        for key in TEXT_KEYS + ('Ports',):
            x, y = A[k][1].get(key), B[k][1].get(key)
            if x is not None and x.replace('\r', '') != (y or '').replace('\r', ''):
                out.append((kind(k), 'changed ' + key, x.replace('\r', ''), y.replace('\r', '')))
    out += [(kind(k), 'added', None, B[k][1]) for k in B if k not in A]
    return out
