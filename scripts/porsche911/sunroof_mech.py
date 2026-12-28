"""Porsche 911 SC (1983, USA): electric sunroof, catalogue 811-00. The painted frame under the roof and the lining of the panel belong to the
body (called by body.build_sunroof); rails, wind deflector, cables, gear, motor and drains are built here.

Seen from above on BaT-162 nos 194, 195: velvet strip on the edge of the roof, red gutter, dark grey deflector blade on two arms, black rails with a
screwed-on strip. Not visible anywhere: depth of the frame, place of gear and motor. They follow the diagram and the room under the roof [E].
"""
import math
import numpy as np
from mathutils import Vector
from mathutils.bvhtree import BVHTree
from carkit import lib
from carkit.lib import Asm
from . import kit as T
from . import skins as K
from .panel import Sheet, bead, edge_line, region

SIDES = (("L", -1), ("R", 1))
DEEP = .0300                                                        # top of the frame under the outside of the roof [E]
OUT = lib.rect2d(1.0880, 1.7720, -.5000, .5000, .0600, 8)
HOLE = lib.rect2d(1.1625, 1.5475, -.4030, .4030, .0300, 6)
LINING = lib.rect2d(1.1655, 1.5445, -.4000, .4000, .0280, 6)        # opening in the headliner
FRAME = lib.rect2d(1.1550, 1.5550, -.4100, .4100, .0350, 6)         # 820 x 400 [P]
UC, U0 = .4415, .4180                                               # middle and inner edge of the rail (47 wide)
XG, YG = 1.8380, 0.0                                                # gear
_tree = []


def Z(x, y):
    """Outside of the roof."""
    if not _tree:
        B = K.skin("B")
        _tree.append(BVHTree.FromPolygons(B.V.tolist(), [tuple(f) for f in B.F]))
    h = _tree[0].ray_cast(Vector((float(x), float(y), 1.0)), Vector((0, 0, 1)))
    return h[0].z


def field(x0, x1, y0, y1, step, h):
    """Grid that follows the roof, h(X, Y) metres above it."""
    xs, ys = np.arange(x0, x1 + step * .5, step), np.arange(y0, y1 + step * .5, step)
    X, Y = np.meshgrid(xs, ys, indexing="ij")
    R = np.array([[Z(x, y) for y in ys] for x in xs])
    G = np.stack([X, Y, R + h(X, Y)], -1)
    return Sheet.patch(G, np.broadcast_to(np.array([0, 0, 1.0]), G.shape))


def at(pts, grow=0):
    return region(pts, "XY", grow=grow, where=lambda P: P[:, 2] > 1.05)


def tray():
    a = Asm("sunroof_tray", "Sunroof frame", "body", info={"Welded to": "Roof", "Drains": 4}, out=(0, 0, -1))
    ribs = lambda X, Y: sum(.0030 * np.clip(1.6 - np.abs(X - c) / .0070, 0, 1) for c in (1.6000, 1.6500, 1.7000)) * np.clip((.390 - np.abs(Y)) / .012, 0, 1)      # noqa: E731
    sh = field(1.0800, 1.7800, -.5080, .5080, .0080, lambda X, Y: -DEEP + ribs(X, Y)).cut(at(OUT)).without(at(HOLE))
    edge = lambda P: (np.abs(P[:, 1]) < .4500) & (P[:, 0] > 1.13) & (P[:, 0] < 1.60)                                                # noqa: E731
    from .body import INNER, PAINT
    sh.solid("tray_pan", PAINT, a, thick=.0010, flange=.0022, inner=INNER, flange_if=edge)
    # black ledge in front, between the deflector and the headliner [F BaT-162 nos 194, 195]
    field(1.1500, 1.1880, -.4750, .4750, .0040, lambda X, Y: np.full(X.shape, -DEEP + .0008)).cut(at(lib.rect2d(1.1525, 1.1815, -.4700, .4700, .0040, 3))).without(at(HOLE)).solid("tray_ledge", "trim_black", a, thick=.0007, flange=.0002)
    line = edge_line(sh, step=.012, pick=lambda V: np.abs(V[:, 1]).max())
    t = DEEP - .0016
    bead("tray_wall", line, [(-.0010, -.0008), (0, -.0008), (0, t - .0010), (.0100, t - .0010), (.0100, t), (-.0010, t)], PAINT, a, smooth=30)
    # shelf for the gear behind the rear wall
    O = Vector((XG, YG, Z(XG, YG)))
    ex, ey, n = basis(XG, YG)
    T.pl("tray_shelf", [(-.0650, -.0650), (.0560, -.0650), (.0560, .0650), (-.0650, .0650)], O, ex, ey, -.0137, -.0125, holes=[(0, 0, .0100)] + [(-.0120, v, .0024) for v in (-.0400, .0400)] + [(0, v, .0027) for v in (-.0560, .0560)],
         r=.006, n=n, mat=PAINT, asm=a, bevel=.0003)
    for sd, s in SIDES:
        for nm, x, y, d in (("f", 1.1052, .4824, (-.62, .66, -.40)), ("r", 1.7548, .4824, (.62, .66, -.40))):
            p = Vector((x, s * y, Z(x, s * y) - DEEP + .0045))
            e = Vector((d[0], s * d[1], d[2])).normalized()
            lib.ring(f"tray_nipple_{nm}{sd}", tuple(p + e * .0010), tuple(p + e * .0200), .0050, .0038, mat=PAINT, asm=a)
    return a


def basis(x, y, e=.004):
    ex = Vector((2 * e, 0, Z(x + e, y) - Z(x - e, y))).normalized()
    ey = Vector((0, 2 * e, Z(x, y + e) - Z(x, y - e))).normalized()
    n = ex.cross(ey).normalized()
    return ex, n.cross(ex).normalized(), n


def liner(parent):
    """2: frame with the lining, 42 clamps, leaf springs with knurled nuts, 48 protective strips."""
    a = Asm("sunroof_frame", "Sunroof lining frame", "interior", info={"Size": "820 x 400 mm", "Held by": "7 clamps"}, parent=parent, out=(0, 0, -1))
    sh = field(1.1400, 1.5700, -.4240, .4240, .0080, lambda X, Y: np.full(X.shape, -.0275)).cut(at(FRAME)).flip()
    sh.solid("sunroof_liner", "headliner", a, thick=.0030, flange=.0060)
    edge = np.array(T.smooth_path([(x, y, 0) for x, y in lib.rect2d(1.1620, 1.5480, -.4030, .4030, .0290, 6)], 2))
    edge = np.vstack([edge, edge[:1]])
    lib.tube("sl_rim", [(x, y, Z(x, y) - .0218) for x, y, _ in edge], .0026, seg=8, mat="zinc", asm=a)
    for i, x in enumerate((1.2500, 1.4400)):
        ys = np.linspace(-.4000, .4000, 41)
        lib.loft(f"sl_bar{i}", [[(x + u, y, Z(x + u, y) - .0244 + h) for u, h in ((-.0130, 0), (.0130, 0), (.0130, .0010), (.0060, .0010), (.0050, .0035), (-.0050, .0035), (-.0060, .0010), (-.0130, .0010))] for y in ys], mat="zinc", asm=a, smooth=30)
    for i in range(7):
        y = -.3600 + .1200 * i
        z = Z(1.1620, y) - .0240
        ex, ey, n = basis(1.1620, y)
        T.pl(f"sl_clamp{i}", [(-.0070, 0), (.0090, 0), (.0090, .0010), (.0020, .0018), (.0052, .0120), (.0010, .0128), (-.0014, .0062), (-.0052, .0056), (-.0070, .0030)], Vector((1.1620, y, z)), ex, n, -.0060, .0060, n=ey, mat="steel_dark", asm=a, bevel=.0003)
    for sd, s in SIDES:
        y = s * .2000
        pts = [(1.2000, y - .0300 + .0600 * k, Z(1.2000, y - .0300 + .0600 * k) - .0240 + .0002 + .0060 * math.sin(math.pi * k) ** 1.4) for k in np.linspace(0, 1, 15)]
        lib.loft(f"sl_leaf_{sd}", [[(1.1950, q[1], q[2]), (1.2050, q[1], q[2]), (1.2050, q[1], q[2] + .0010), (1.1950, q[1], q[2] + .0010)] for q in pts], mat="steel_dark", asm=a, smooth=30)
        for k in (0, 1):
            q = pts[0 if k == 0 else -1]
            lib.cyl(f"sl_knurl_{sd}{k}", (1.2000, q[1] + (.0050 if k == 0 else -.0050), q[2] + .0014), (1.2000, q[1] + (.0050 if k == 0 else -.0050), q[2] + .0052), .0042, 18, .0004, mat="brass", asm=a)
        o = Vector((1.4980, s * .3870, Z(1.4980, s * .3870)))
        ex, ey, n = basis(o.x, o.y)
        T.pl(f"sl_strip_{sd}", lib.rect2d(-.0425, .0425, -.0150, .0150, .0060, 5), o, ex, ey, -.0243, -.0228, holes=[lib.rect2d(-.0330, .0330, -.0070, .0060, .0030, 4)], n=n, mat="plastic_black", asm=a, bevel=.0004)
    return a


# ---------------------------------------------------------------------- rails
class Rail:
    """Point at x, u across the rail from its inner edge outwards, h above the frame."""
    def __init__(self, s):
        self.s, self.k = s, {}

    def __call__(self, x, u, h):
        key = round(float(x), 4)
        if key not in self.k:
            z, m = Z(x, self.s * UC), (Z(x, self.s * (UC + .02)) - Z(x, self.s * (UC - .02))) / .04
            c = 1 / math.hypot(1, m)
            self.k[key] = Vector((x, self.s * UC, z - DEEP + .0003)), Vector((0, self.s * c, m * c)), Vector((0, -self.s * m * c, c))
        o, ey, n = self.k[key]
        return o + ey * (u - .0235) + n * h

    def run(self, name, sec, x0, x1, mat, asm, step=.030, bevel=0):
        xs = np.linspace(x0, x1, max(2, int(round((x1 - x0) / step)) + 1))
        return lib.loft(name, [[tuple(self(x, u, h)) for u, h in sec] for x in xs], mat=mat, asm=asm, bevel=bevel, smooth=30)

    def block(self, name, x0, x1, u0, u1, h0, h1, mat, asm, bevel=.0004):
        return self.run(name, [(u0, h0), (u1, h0), (u1, h1), (u0, h1)], x0, x1, mat, asm, bevel=bevel)

    def n(self, x):
        self(x, 0, 0)
        return self.k[round(float(x), 4)][2]


SECTION = [(0, 0), (.0470, 0), (.0470, .0095), (.0415, .0095), (.0415, .0083), (.0458, .0083), (.0458, .0014), (.0222, .0014), (.0222, .0083), (.0240, .0083), (.0240, .0095), (0, .0095), (0, .0083), (.0210, .0083), (.0210, .0014), (0, .0014)]
X_RAIL = 1.1830, 1.7650


def rails():
    for sd, s in SIDES:
        q = Rail(s)
        a = Asm(f"sunroof_rail_{sd}", "Sunroof guide rail", "body", info={"Fixed with": "8 screws 3.9 x 9.5"}, out=(0, 0, 1))
        q.run(f"sr_rail_{sd}", SECTION, *X_RAIL, "trim_black", a)
        # 20 strip in front with the ramp at its rear end, notched for the hook of the deflector arm
        st = [(.0245, .0084), (.0411, .0084), (.0411, .0097), (.0245, .0097)]
        nt = [(.0296, .0084), (.0411, .0084), (.0411, .0097), (.0296, .0097)]
        for i, (x0, x1, sec) in enumerate(((1.1900, 1.2780, st), (1.2780, 1.2990, nt), (1.2990, 1.4360, st))):
            q.run(f"sr_strip_{sd}{i}", sec, x0, x1, "trim_black", a)
        up = lambda d: [(u, h + d) for u, h in st]                                                                                  # noqa: E731
        lib.loft(f"sr_ramp_{sd}", [[tuple(q(x, u, h)) for u, h in up(d)] for x, d in ((1.4360, 0), (1.4400, .0008), (1.4470, .0040), (1.4600, .0044))], mat="trim_black", asm=a, smooth=30)
        for i, (x, u, h) in enumerate(((1.2130, .0328, .0097), (1.3940, .0328, .0097), (1.4850, .0330, .0014), (1.5700, .0330, .0014), (1.6500, .0330, .0014), (1.7400, .0330, .0014), (1.2600, .0100, .0014), (1.6200, .0100, .0014))):
            screw(f"sr_screw_{sd}{i}", q(x, u, h), q.n(x), .0034 if h > .005 else .0030, a, .0130 if h > .005 else .0045)


def screw(name, p, n, r, asm, L):
    """Countersunk head with a cross slot, nearly flush."""
    lib.lathe(name, [(0, .0006), (r * .9, .0004), (r, .0001), (r * .5, -r * .55), (r * .5, -L + .002), (.0004, -L), (0, -L)], origin=tuple(p), axis=tuple(n), seg=24, mat="steel_dark", asm=asm)
    e = n.orthogonal().normalized()
    f = n.cross(e)
    k, w = r * .55, r * .13
    T.pl(name + "_x", [(-k, -w), (-w, -w), (-w, -k), (w, -k), (w, -w), (k, -w), (k, w), (w, w), (w, k), (-w, k), (-w, w), (-k, w)], p, e, f, .0004, .0008, n=n, mat="hole_black", asm=asm)


# ---------------------------------------------------------------------- deflector
def deflector():
    a = Asm("sunroof_deflector", "Wind deflector", "body", info={"Lifts": "By springs when the roof opens"}, out=(-.3, 0, 1))
    ys = np.r_[-.4520, -.4500, -.4460, np.linspace(-.4400, .4400, 45), .4460, .4500, .4520]
    secs = []
    for y in ys:
        k = math.sqrt(max(1 - max((abs(y) - .4370) / .0152, 0) ** 2, .02))
        c, w = 1.1350, .0155 * k
        prof = [(-1, .0008), (-.6, .0028), (0, .0040), (.6, .0032), (1, .0012), (1, 0), (.6, .0016), (0, .0024), (-.6, .0012), (-1, 0)]
        secs.append([(c + u * w, y, Z(1.1350, y) - .0208 + h) for u, h in prof])
    lib.loft("sd_plate", secs, mat="deflector_grey", asm=a, smooth=45)
    for sd, s in SIDES:
        q = Rail(s)
        u = .0270
        ey = (q(1.24, .03, 0) - q(1.24, .02, 0)).normalized()
        eye = q(1.1420, u, .0046)
        # 25C arm: eye on the pin, T section, hook in the notch of the rail
        path = [(1.1500, .0062), (1.1660, .0100), (1.1830, .0122), (1.2850, .0122)]
        lib.loft(f"sd_arm_{sd}", [[tuple(q(x, u + d, h + e)) for d, e in ((-.0034, .0016), (-.0008, .0010), (-.0008, -.0018), (.0008, -.0018), (.0008, .0010), (.0034, .0016), (.0034, .0026), (-.0034, .0026))] for x, h in path], mat="trim_black", asm=a, smooth=30)
        lib.ring(f"sd_eye_{sd}", tuple(eye - ey * .0028), tuple(eye + ey * .0028), .0042, .0022, mat="enamel_black", asm=a)
        T.pl(f"sd_neck_{sd}", [(.0030, -.0020), (.0100, .0008), (.0100, .0040), (.0020, .0036)], eye, Vector((1, 0, 0)), q.n(1.142), -.0026, .0026, n=ey, mat="enamel_black", asm=a)
        q.block(f"sd_hook_{sd}", 1.2840, 1.2880, u - .0020, u + .0020, .0030, .0140, "enamel_black", a)
        lib.cyl(f"sd_pin_{sd}", tuple(eye - ey * .0150), tuple(eye + ey * .0100), .0021, 16, .0002, mat="zinc", asm=a)
        for k, d in enumerate((-.0055, .0042)):
            lib.ring(f"sd_stop_{sd}{k}", tuple(eye + ey * d - ey * .0010), tuple(eye + ey * d + ey * .0016), .0046, .0023, mat="rubber", asm=a)
        spiral(f"sd_spring_{sd}", eye - ey * .0140, ey, .0036, .0005, .0070, 6, a)
        # 25F clip under the plate
        for k, d in enumerate((-.0160, .0085)):
            lo = eye + ey * d
            T.pl(f"sd_clip_{sd}{k}", [(-.0090, .0052), (-.0050, -.0036), (.0050, -.0036), (.0050, .0052)], lo, Vector((1, 0, 0)), q.n(1.142), -.0008, .0008, holes=[(0, 0, .0022)], n=ey, mat="plastic_black", asm=a, bevel=.0002)
        q.block(f"sd_clip_top_{sd}", 1.1330, 1.1470, u - .0168, u + .0093, .0092, .0101, "plastic_black", a, bevel=.0002)


def spiral(name, p, ax, r, w, L, turns, asm):
    e = ax.orthogonal().normalized()
    f = ax.cross(e)
    pts = [tuple(p + ax * (L * t) + (e * math.cos(2 * math.pi * turns * t) + f * math.sin(2 * math.pi * turns * t)) * r) for t in np.linspace(0, 1, turns * 16 + 1)]
    return lib.tube(name, pts, w, seg=6, mat="steel", asm=asm)


# ---------------------------------------------------------------------- lid: supports, guides, cables
def guides(lid):
    for sd, s in SIDES:
        q = Rail(s)
        a = Asm(f"sunroof_guide_{sd}", "Sunroof lid guides", "body", parent=lid, info={"Adjusted by": "2 wedge screws"}, out=(0, 0, -1))
        # 49 supports on the inside of the lid, two on each side
        top = lambda x: DEEP - .0003 - .0016                                               # noqa: E731
        for k, (x0, x1, hl) in enumerate(((1.1750, 1.2650, .0100), (1.4300, 1.5290, .0123))):
            h = top((x0 + x1) / 2)
            sec = [(-.0150, hl), (.0032, hl), (.0032, h - .0012), (.0200, h - .0012), (.0200, h), (.0020, h), (.0020, hl + .0012), (-.0150, hl + .0012)]
            q.run(f"sg_support_{sd}{k}", sec, x0, x1, "zinc", a, bevel=.0002)
        # 43 shoe in the inner channel of the rail
        q.run(f"sg_shoe_{sd}", [(-.0130, .0070), (-.0040, .0070), (-.0040, .0028), (.0190, .0028), (.0190, .0078), (-.0010, .0078), (-.0010, .0098), (-.0130, .0098)], 1.2050, 1.2360, "plastic_white", a, bevel=.0003)
        # 44 guide: runs in the outer channel, bridges the inner one
        q.run(f"sg_guide_{sd}", [(.0230, .0022), (.0410, .0022), (.0410, .0076), (.0385, .0076), (.0385, .0114), (-.0140, .0114), (-.0140, .0099), (.0265, .0099), (.0265, .0076), (.0230, .0076)], 1.4660, 1.5500, "alu_cast", a, bevel=.0003)
        q.block(f"sg_tab_{sd}", 1.4720, 1.5270, -.0132, .0010, .0114, .0121, "steel", a, bevel=.0001)
        for k, x in enumerate((1.4850, 1.5140)):
            T.bolt(f"sg_wedge_{sd}{k}", q(x, -.0062, .0099), -q.n(x), .0080, a, mat="zinc", h=.0030, washer=.0044, L=.0075)
        # 7 cable with its end piece, 8 reinforcement, bolts 9
        b = Asm(f"sunroof_cable_{sd}", "Sunroof cable", "body", info={"Drive": "Threaded cable, pushes and pulls"}, out=(0, -s, 1))
        uc, hc = .0436, .0036
        P = [tuple(q(x, uc, hc)) for x in np.linspace(1.5560, 1.7640, 8)]
        lib.tube(f"sc_cable_{sd}", P, .0018, seg=10, mat="steel_dark", asm=b)
        thread(f"sc_thread_{sd}", P, .0021, .0024, b)
        q.run(f"sc_end_{sd}", [(.0268, .0020), (.0455, .0020), (.0455, .0060), (.0390, .0060), (.0390, .0102), (.0430, .0102), (.0430, .0114), (.0200, .0114), (.0200, .0102), (.0268, .0102)], 1.5530, 1.5880, "zinc", b, bevel=.0002)
        q.block(f"sc_plate_{sd}", 1.5200, 1.5860, .0070, .0420, .0115, .0126, "zinc", b, bevel=.0003)
        for k, (x, u) in enumerate(((1.5320, .0150), (1.5700, .0320))):
            T.bolt(f"sc_bolt_{sd}{k}", q(x, u, .0126), q.n(x), .0070, b, mat="zinc", h=.0020, washer=.0038, L=.0040)


def thread(name, P, r, pitch, asm):
    """The wound wire of the drive cable."""
    P = [Vector(p) for p in P]
    d = [0.0]
    for p, q in zip(P, P[1:]):
        d.append(d[-1] + (q - p).length)
    n = int(d[-1] / pitch) * 10
    out = []
    for i in range(n + 1):
        t = d[-1] * i / n
        j = min(max(int(np.searchsorted(d, t)) - 1, 0), len(P) - 2)
        e = (P[j + 1] - P[j]).normalized()
        u = e.orthogonal().normalized()
        w = e.cross(u)
        g = 2 * math.pi * i / 10
        out.append(tuple(P[j] + e * (t - d[j]) + (u * math.cos(g) + w * math.sin(g)) * (r - .0003)))
    lib.tube(name, out, .0004, seg=4, mat="steel", asm=asm)


# ---------------------------------------------------------------------- drive
def drive():
    ex, ey, n = basis(XG, YG)
    O = Vector((XG, YG, Z(XG, YG)))
    G = lambda u, v, h: O + ex * u + ey * v + n * h                                                                                 # noqa: E731
    a = Asm("sunroof_pipes", "Cable guide pipes", "body", info={"Fixed with": "2 nuts M5"}, out=(0, 0, 1))
    for k, (s, dx) in enumerate(((1, -.0103), (-1, .0103))):
        q = Rail(s)
        e = q(1.7740, .0436, .0036)
        pts = [e, e + Vector((.0060, 0, 0))]
        x = XG + dx
        for y, h in ((.4300, -.0215), (.3900, -.0110), (.3300, -.0086), (.2500, -.0086), (.1500, -.0086), (.0600, -.0086), (0, -.0086), (-.0600, -.0086), (-.1500, -.0086), (-.2500, -.0086)):
            xx = x if y < .40 else 1.8080 if dx < 0 else 1.8180
            pts.append(Vector((xx, s * y, Z(xx, s * y) + h)))
        P = T.smooth_path([tuple(p) for p in pts], 6)
        lib.tube(f"sp_pipe{k}", P, .0030, seg=14, mat="zinc", asm=a)
        d = Vector((1, 0, 0))
        lib.ring(f"sp_flare{k}", tuple(e - d * .0010), tuple(e + d * .0040), .0046, .0024, mat="zinc", asm=a)
    T.pl("sp_strap", [(-.0165, -.0620), (.0165, -.0620), (.0165, .0620), (-.0165, .0620)], O, ex, ey, -.0053, -.0045, holes=[(0, 0, .0085)], r=.004, n=n, mat="zinc", asm=a, bevel=.0002)
    for k, v in enumerate((-.0560, .0560)):
        lib.cyl(f"sp_stud{k}", tuple(G(0, v, -.0052)), tuple(G(0, v, -.0190)), .0025, 14, .0002, mat="zinc", asm=a)
        lib.ring(f"sp_post{k}", tuple(G(0, v, -.0053)), tuple(G(0, v, -.0124)), .0042, .0026, mat="zinc", asm=a)
        T.nut(f"sp_nut{k}", G(0, v, -.0137), -n, .0080, a, mat="zinc", h=.0036, bore=.0025, washer=.0048, stud=0, wt=.0008)

    xm, hm = .0330, -.0190
    g = Asm("sunroof_gear", "Sunroof gear", "body", info={"Ratio": "Worm drive", "Emergency": "Crank from below"}, out=(0, 0, -1))
    out = [(-.0260, -.0480), (-.0040, -.0480), (.0060, -.0260), (.0420, -.0260), (.0420, .0300), (.0060, .0300), (-.0040, .0480), (-.0260, .0480), (-.0260, .0200), (-.0300, .0120), (-.0300, -.0120), (-.0260, -.0200)]
    T.pl("sg_flange", out, O, ex, ey, -.0182, -.0140, holes=[(-.0120, -.0400, .0024), (-.0120, .0400, .0024)], r=.005, n=n, mat="alu_cast", asm=g, bevel=.0006)
    lib.lathe("sg_wheelcase", [(0, .0300), (.0100, .0300), (.0110, .0290), (.0205, .0285), (.0225, .0270), (.0230, .0180), (0, .0180)], origin=tuple(O), axis=tuple(-n), seg=48, smooth=40, mat="alu_cast", asm=g)
    lib.cyl("sg_wormcase", tuple(G(xm, -.0240, -.0225)), tuple(G(xm, .0300, -.0225)), .0075, 28, .0010, mat="alu_cast", asm=g)
    lib.cyl("sg_wormshaft", tuple(G(xm, .0300, -.0225)), tuple(G(xm, .0380, -.0225)), .0030, 16, .0003, mat="steel", asm=g)
    for k, v in enumerate((-.0400, .0400)):
        # 37 sleeve nut above the shelf, 38 countersunk screw M4 x 25 from below
        lib.lathe(f"sg_sleeve{k}", [(.0022, -.0124), (.0042, -.0124), (.0042, -.0070), (.0022, -.0070)], origin=tuple(G(-.0120, v, 0)), axis=tuple(n), seg=20, closed=True, mat="zinc", asm=g)
        lib.lathe(f"sg_csk{k}", [(0, -.0190), (.0036, -.0190), (.0020, -.0170), (.0020, -.0072), (0, -.0072)], origin=tuple(G(-.0120, v, 0)), axis=tuple(n), seg=20, mat="zinc", asm=g)
    # 28A pinion between the two cables
    teeth = [((.0070 if i % 4 in (0, 1) else .0054) * math.cos(math.pi * i / 24), (.0070 if i % 4 in (0, 1) else .0054) * math.sin(math.pi * i / 24)) for i in range(48)]
    T.pl("sg_pinion", teeth, O, ex, ey, -.0122, -.0052, n=n, mat="steel", asm=g, bevel=.0002)
    lib.cyl("sg_pinionshaft", tuple(G(0, 0, -.0180)), tuple(G(0, 0, -.0120)), .0045, 20, 0, mat="steel", asm=g)
    lib.lathe("sg_cap", [(0, .0326), (.0100, .0326), (.0112, .0318), (.0112, .0306), (0, .0306)], origin=tuple(O), axis=tuple(-n), seg=36, mat="plastic_black", asm=g)
    for k in range(3):
        lib.ring(f"sg_washer{k}", tuple(G(0, 0, -.0300 - .00020 * k)), tuple(G(0, 0, -.03018 - .00020 * k)), .0090, .0050, mat="steel", asm=g)

    m = Asm("sunroof_motor", "Sunroof motor", "electrics", info={"Voltage": "12 V", "Fixed with": "2 nuts M5"}, out=(0, 0, -1))
    lib.cyl("sm_clutch", tuple(G(xm, .0384, -.0225)), tuple(G(xm, .0600, -.0225)), .0060, 24, .0006, mat="rubber", asm=m)
    lib.cyl("sm_shaft", tuple(G(xm, .0600, -.0225)), tuple(G(xm, .0700, -.0225)), .0030, 16, .0002, mat="steel", asm=m)
    body = lambda k, v: [tuple(G(xm + u * k, v, hm + h * k)) for u, h in lib.rect2d(-.0185, .0185, -.0122, .0122, .0060, 5)]                                       # noqa: E731
    lib.loft("sm_case", [body(.86, .0700), body(1, .0720), body(1, .1330), body(.98, .1338)], mat="enamel_black", asm=m, smooth=40, bevel=.0002)
    lib.loft("sm_end", [body(.98, .1340), body(1, .1348), body(1, .1540), body(.90, .1556)], mat="alu_cast", asm=m, smooth=40, bevel=.0002)
    lib.cyl("sm_bearing", tuple(G(xm, .1552, hm)), tuple(G(xm, .1590, hm)), .0070, 28, .0008, mat="alu_cast", asm=m)
    T.pl("sm_label", lib.rect2d(-.0140, .0140, .0820, .1220, .0010, 3), O + ex * xm, ex, ey, hm - .0123, hm - .0121, n=n, mat="alu", asm=m)
    for k, (u, c) in enumerate(((-.0060, "rubber"), (.0060, "rubber"))):
        P = [tuple(G(xm + u, .1540, hm + .004)), tuple(G(xm + u, .1700, hm + .004)), tuple(G(xm + u * .5, .1900, -.0180)), tuple(G(xm - .010 + u * .5, .2300, -.0215)), tuple(G(-.0300 + u * .6, .2700, -.0255))]          # the roof falls off to the side
        lib.tube(f"sm_wire{k}", T.smooth_path(P, 5), .0012, seg=8, mat=c, asm=m)
        lib.cyl(f"sm_plug{k}", P[-1], tuple(Vector(P[-1]) + (Vector(P[-1]) - Vector(P[-2])).normalized() * .0180), .0026, 12, .0004, mat="brass", asm=m)
    # 30 support with the neck of the motor, nuts 31 on its studs
    T.pl("sm_support", [(xm - .0185, -.0312), (xm + .0200, -.0312), (xm + .0200, -.0075), (xm + .0100, -.0058), (xm - .0185, -.0058)], O, ex, n, .0682, .0696, holes=[(xm, -.0225, .0064), (xm - .0125, -.0112, .0026), (xm + .0125, -.0112, .0026)], n=ey, mat="zinc", asm=m, bevel=.0003)
    T.pl("sm_support_foot", [(xm - .0185, .0520), (xm + .0200, .0520), (xm + .0200, .0696), (xm - .0185, .0696)], O, ex, ey, -.0312, -.0298, n=n, mat="zinc", asm=m, bevel=.0002)
    for k, u in enumerate((-.0125, .0125)):
        T.nut(f"sm_nut{k}", G(xm + u, .0682, -.0112), -ey, .0080, m, mat="zinc", h=.0036, bore=.0025, washer=.0042, stud=.0060, wt=.0010)

    c = Asm("sunroof_gear_support", "Gear support", "body", info={"Fixed with": "1 bolt M5 x 8"}, out=(0, 0, -1))
    T.pl("sc_support", [(-.0240, -.0350), (.0550, -.0350), (.0550, .1500), (.0080, .1500), (.0080, .0520), (-.0240, .0520)], O, ex, ey, -.0334, -.0324 + .0004, holes=[(0, 0, .0125), (xm, .0610, .0028)], r=.006, n=n, mat="zinc", asm=c, bevel=.0003)
    T.pl("sc_support_lip", [(-.0350, -.0330), (.1500, -.0330), (.1500, -.0230), (.1420, -.0200), (-.0280, -.0200), (-.0350, -.0230)], O + ex * .0550, ey, n, 0, .0010, n=ex, mat="zinc", asm=c, bevel=.0002)
    T.bolt("sc_support_bolt", G(xm, .0610, -.0334), -n, .0080, c, mat="zinc", h=.0026, washer=.0050, L=.0060)

    # 52, 53 perforated covers over the headliner
    d = Asm("sunroof_covers", "Sunroof drive covers", "interior", info={"Pieces": 2}, out=(0, 0, -1))
    for nm, y0, y1, x0, x1 in (("L", -.4300, -.0790, 1.7900, 1.8370), ("R", -.0750, .4300, 1.7900, 1.8640)):
        ys = np.arange(y0, y1 + .001, (y1 - y0) / 40)
        o = [(x0, y0 + (.030 if nm == "L" else 0)), (x0, y1 - (.030 if nm == "R" else 0)), (x0 + .018, y1), (x1, y1), (x1, y0), (x0 + .018, y0)]
        sh = field(x0 - .004, x1 + .004, y0 - .004, y1 + .004, .0030, lambda X, Y: -.0350 + .0120 * np.clip((np.abs(Y) - .36) / .07, 0, 1) ** 2).cut(at(lib.fillet2d(o, .006, 4)))
        k = int((y1 - y0) / .062)
        for i in range(k):
            y = y0 + (y1 - y0) * (i + .5) / k
            for x in (x0 + .016, x1 - .016) if i % 2 else (x0 + .5 * (x1 - x0),):
                if math.hypot(x - XG, y - YG) > .022:
                    sh = sh.without(at(lib.circle2d(x, y, .0065, 18)))
        if nm == "R":
            sh = sh.without(at(lib.circle2d(XG, YG, .0135, 28))).without(at(lib.circle2d(XG + .033, .0610, .0085, 20)))
        sh.solid(f"scv_{nm}", "board_black", d, thick=.0010, flange=0.0002)


# ---------------------------------------------------------------------- drains
def drains():
    """11 rear hoses into the side panels, 12 front hoses with the tubes 13 in the windscreen pillars."""
    # middle of the hollow of the pillars, between skin, door frame and lining (sections through the model)
    front = [(1.0800, .5220, 1.2030), (1.0400, .5410, 1.1780), (.9800, .5620, 1.0980), (.8940, .6030, 1.0060), (.8440, .6220, .9570)]
    rear = [(1.8000, .5410, 1.1880), (1.8500, .5430, 1.1690), (1.9000, .5430, 1.1540), (1.9600, .5430, 1.1370), (2.0200, .5440, 1.1200), (2.0800, .5440, 1.0990), (2.1400, .5450, 1.0800), (2.2000, .5450, 1.0610)]
    for sd, s in SIDES:
        a = Asm(f"sunroof_drain_{sd}", "Sunroof drain", "body", info={"Runs through": "Windscreen pillar and side panel"}, out=(0, s, -.4))
        for nm, x, y, d, run, ro, ri in (("front", 1.1052, .4824, (-.62, .66, -.40), front, .0070, .0052), ("rear", 1.7548, .4824, (.62, .66, -.40), rear, .0080, .0060)):
            p = Vector((x, s * y, Z(x, s * y) - DEEP + .0045))
            e = Vector((d[0], s * d[1], d[2])).normalized()
            pts = [p + e * .0080, p + e * .0220] + [Vector((x, s * y, z)) for x, y, z in run[:3 if nm == "front" else None]]
            lib.tube(f"dr_{nm}_{sd}", T.smooth_path([tuple(q) for q in pts], 5), ro * .8, seg=14, mat="rubber", asm=a)
        P = [Vector((x, s * y, z)) for x, y, z in front[2:]]
        lib.tube(f"dr_tube_{sd}", T.smooth_path([tuple(q) for q in P], 4), .0036, seg=14, mat="zinc", asm=a)


def crank():
    """40: emergency crank, kept in the glove compartment."""
    a = Asm("sunroof_crank", "Sunroof emergency crank", "interior", info={"Kept in": "Glove compartment"}, out=(1, 0, 0))
    O = Vector((.5700, .3100, .7088))
    ex, ey, n = Vector((.35, .94, 0)).normalized(), Vector((-.94, .35, 0)).normalized(), Vector((0, 0, 1))
    P = lambda u, v, h: tuple(O + ex * u + ey * v + n * h)                                                                          # noqa: E731
    lib.loft("ck_arm", [[P(u, -w, 0), P(u, w, 0), P(u, w * .8, t), P(u, -w * .8, t)] for u, w, t in ((-.0480, .0085, .0090), (-.0300, .0080, .0085), (.0300, .0062, .0070), (.0420, .0060, .0070))], mat="alu_cast", asm=a, smooth=30, bevel=.0008)
    lib.lathe("ck_hub", [(0, 0), (.0110, 0), (.0118, .0010), (.0118, .0105), (.0060, .0120), (.0045, .0120), (.0045, .0250), (0, .0250)], origin=P(-.0480, 0, 0), axis=(0, 0, 1), seg=32, mat="alu_cast", asm=a)
    lib.lathe("ck_grip", [(0, 0), (.0060, 0), (.0072, .0010), (.0078, .0240), (.0065, .0265), (0, .0265)], origin=P(.0440, 0, .0002), axis=(0, 0, 1), seg=28, mat="plastic_black", asm=a)


def build():
    lid = next((q for q in lib.ASSEMBLIES if q.key == "sunroof"), None)
    rails()
    deflector()
    guides(lid)
    drive()
    drains()
    crank()
