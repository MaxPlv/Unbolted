"""Porsche 911 SC (1983, USA), gearbox 915/63: transmission case with the bell, side cover, gear housing, front cover, shift cover.

Catalogue sections 302-00, 302-05, 304-00/5-11. Frame: spec.py (engine frame); x', z' below are taken from the axis of the differential.
Size bases: [P] published, [K] catalogue, [S] measured on the diagram, [F] photo, [E] estimate.
Photographs behind the shapes: complete 915 from the left and from the right, bare case, gear housing and 1982 front cover from sale listings,
front face of a machined 915 case square on, BaT-165 No 287 and 289 for the underside (research/porsche911_audit.md).
"""
import math

import numpy as np
from mathutils import Vector

from carkit import lib
from . import kit as T
from .engine_case import T_asm
from .engine_oil import printed
from .spec import Z_CRANK as ZC, X_BELL, X_DIFF as XD, Z_DIFF as ZD, X_GCASE_F, X_GCOVER, SHAFT_DIST

ALU, RAW = "case_alu", "steel_forged"
XB, XF, XN = X_BELL - XD, X_GCASE_F - XD, X_GCOVER - XD                                  # .1790, -.1350, -.3350
ZM, ZP = ZC - ZD, ZC - ZD - SHAFT_DIST                                                   # main shaft and pinion shaft: .0640, -.0130
C = lambda x, y, z: (XD + x, y, ZD + z)                                                  # noqa: E731
YZ = lambda P: [(p[0], ZD + p[1]) for p in P]                                            # noqa: E731
FF = lambda y, z: (y / 1000, ZM + z / 1000)                                              # noqa: E731  millimetres from the main shaft, as read off the front face
ROOT = {}

# joint case / gear housing: outline, ten studs, two dowels, bores [F: 915 case square on, scale from the shafts' 77 mm]
OUT = [FF(*p) for p in ((7.3, 86.3), (-14.6, 85.0), (-30.1, 81.5), (-32.4, 71.7), (-53.5, 57.8), (-65.8, 44.9), (-77.9, 40.7), (-80.3, 28.7), (-77.1, 22.1), (-81.6, -23.9), (-90.1, -31.4), (-90.9, -40.1),
       (-83.8, -50.7), (-83.1, -71.5), (-82.5, -81.8), (-81.4, -105.5), (-89.2, -114.1), (-88.3, -120.7), (-81.8, -128.1), (-52.0, -185.7), (-46.6, -192.0), (-9.4, -193.2), (-7.3, -202.3), (9.1, -202.8), (10.3, -195.6),
       (31.2, -192.6), (38.0, -183.9), (39.2, -176.3), (62.3, -169.4), (84.5, -159.4), (98.8, -155.3), (101.8, -145.4), (113.7, -117.1), (122.8, -98.6), (130.5, -94.3), (130.7, -83.8), (119.8, -76.0), (117.1, -43.1),
       (112.7, -42.4), (102.2, -13.8), (105.8, 1.5), (101.5, 10.3), (86.2, 10.6), (77.6, 26.1), (54.0, 56.0), (55.7, 68.0), (51.0, 73.6), (16.0, 79.2))]
JOINT = [FF(*p) for p in ((46.9, 64.9), (-22.1, 74.8), (-69.7, 35.3), (97.0, 1.7), (-80.7, -35.3), (120.7, -87.8), (-79.4, -117.5), (89.9, -150.3), (27.5, -181.6), (-40.1, -180.9))]
DOWEL = [FF(.3, 75.5), FF(.8, -189.5)]
PLATE = [FF(*p) for p in ((37.2, 23.4), (-37.4, 23.6), (37.4, -19.3), (-37.9, -19.8), (40.3, -39.9), (-38.6, -39.2), (53.5, -79.9), (-53.1, -80.8), (27.8, -122.6), (-26.8, -122.6))]      # 302-00/3 round the two bearings
RODS = (FF(63.6, -41.7), FF(72.5, -75.4), FF(.7, -143.4))                                # shift rods 3/4, 1/2 and the main one
# joint gear housing / front cover [S 302-05/35, F: 1982 cover from behind and from the front]
OUT2 = [FF(*p) for p in ((76.6, 53.7), (59.7, 64.6), (10.3, 74.0), (-39.2, 72.6), (-56.2, 58.1), (-70.4, 40.8), (-100.1, 33.8), (-114.0, 19.8), (-107.4, -4.2), (-101.0, -41.9), (-103.0, -63.4), (-93.8, -90.8), (-73.0, -126.3),
        (-74.3, -143.3), (-57.4, -158.7), (-37.6, -161.5), (-19.4, -186.5), (-2.5, -196.4), (30.0, -198.6), (58.3, -183.9), (93.7, -185.3), (102.2, -175.8), (108.0, -143.6), (115.2, -114.6), (126.6, -107.1),
        (119.6, -89.1), (114.2, -55.4), (122.0, -30.1), (113.0, -12.4), (97.5, -3.9), (88.0, 25.0))]
JOINT2 = [FF(*p) for p in ((63.9, 51.3), (13.0, 57.6), (-101.7, 16.3), (-88.0, -65.8), (-60.1, -145.0), (-6.6, -181.3), (17.4, -183.0), (88.1, -172.3), (112.5, -100.9))]
DOWEL2 = [FF(-30.8, 58.6), FF(110.1, -24.0)]
# side opening, left: twelve studs on a circle of 224 [F]
R_SIDE, Y_SIDE = .1120, .0900
A_SIDE = [math.radians(q) for q in (137.4, 107.5, 77.8, 47.5, 16.7, -22.5, -47.1, -72.0, -102.8, -131.9, -162.4, 166.5)]
R_BELL = .1505
LUGS = ((-1, 24), (-1, -66), (1, -66), (1, 62))                                          # screwed ears of the bell: side, angle [F, +-15 deg]
A_START = math.radians(38.0)                                                             # starter: angle and distance from the crank [F]
STARTER = (.1490 * math.cos(A_START), ZM + .1490 * math.sin(A_START))
START_STUDS = [(STARTER[0] + .0530 * math.cos(q), STARTER[1] + .0530 * math.sin(q)) for q in (math.radians(62), math.radians(242))]
X_START = .0980                                                                          # face of the starter's flange
FORK = (.1140, .0600)                                                                    # vertical shaft of the clutch fork: x', y [F: its end from below on two cars]
LIFT = {5: .0100, 6: .0100, 7: .0120, 8: .0120}                                           # side cover studs M8x38 (302-00/2): brackets 301-05/22 and 23 sit under their nuts
LIFT2 = {0: .0052, 3: .0015, 4: .0020}                                                    # front cover nuts with something under them: ground strap, clip 37, bracket 36 [E]
PLATE25 = (.1118, -.0960)                                                                # 301-05/25 on the bell, from below: x', y [F]
SHIFT_STUDS = ((-.2330, .0185), (-.2323, .1007), (-.1654, .0384), (-.1638, .1009))        # shift cover from below: x', y [F: a 1982 gearbox from below, camera fitted to the joints]
SHIFT_OUT = [(-.2405, .0085), (-.2405, .1055), (-.1560, .1055), (-.1560, .0440), (-.1690, .0230), (-.1850, .0110), (-.2000, .0085)]
SHIFT_WIN = [(-.2220, .0270), (-.2290, .0350), (-.2290, .0880), (-.1660, .0900), (-.1660, .0530), (-.1840, .0270), (-.2030, .0215)]
GUIDE6 = ((-.1964, .0342), (-.2178, .0596), (-.1760, .0596))                             # three studs of the guide inside the cover, under the round bosses
REAR_NUTS = (7, 8)                                                                       # joint studs that point to the rear: the shift cover is in the way of their nuts
Z_SHIFT = -.1130                                                                         # its joint
NOSE_STUDS = [(-.4570, -.0130), (-.4570, .0640), (-.4115, -.0240), (-.4115, .0780)]      # 302-05/23: the carrier hangs here [F: underside of a car on a lift]
Z_NOSE = -.1265                                                                          # rails under the front cover
IDLER = (-.0461, .0448)                                                                  # reverse idler: 50 mm from the main shaft, 74 from the pinion, so it meshes with both; the hub on the 1982 cover sits there [F]
ROD5 = (.0640, -.0560)                                                                   # rod of 5th and reverse [E]
Y_ROD, Z_ROD = .0120, -.0810                                                             # gear shift rod where it leaves the front cover [F]
DRAIN = (-.0060, -.0384, -.1205)                                                          # [F: same photograph]
SEND, SEND_SCREW = (-.0440, .0965, .0520), (-.0220, .0960, .0580)                         # pulse sender 906-05/6 and its bolt 9: right side, over the output flange [S: picture 906-05; owners: starter side]
BAR = (.0305, .0170, -.0520, .0520)                                                      # bar with the casting date: x', width, y from/to; its face slopes
BAR_Z = lambda y: -.1345 + .147 * (y + .0500)                                            # noqa: E731
X_LEVER = -.2960                                                                         # reverse lever and its bolt 302-05/9 [F: housing from the left and from below]
FILL = (-.2205, -.0320)                                                                  # 302-05/11, left side of the gear housing


def groot():
    if "g" not in ROOT:
        ROOT["g"] = T_asm("gearbox", "915 five-speed transaxle", None, dict([("Type", "915/63"), ("Final drive", "8:31")]), (0, 0, -1))
    return ROOT["g"]


# --------------------------------------------------------------------------------------------------- skins
class Skin:
    """Tube along x given by polygons (y, z') at stations: r(angle) round one centre, so inner walls, ribs and pockets follow the outside."""
    N = 180

    def __init__(self, st, c=(.0080, .0050), soft=5):
        self.c, self.x = c, [q[0] for q in st]
        self.R = np.array([self.polar(p, soft) for _, p in st])

    def polar(self, P, soft):
        return radial(P, self.c, self.N, soft)

    def r(self, x):
        return np.array([np.interp(x, self.x, self.R[:, k]) for k in range(self.N)])

    def ra(self, x, th):
        k = (th % (2 * math.pi)) / (2 * math.pi) * self.N
        i, f = int(k) % self.N, k - int(k)
        q = self.r(x)
        return q[i] * (1 - f) + q[(i + 1) % self.N] * f

    def ring(self, x, off=0.0, sc=1.0):
        th = np.arange(self.N) * 2 * math.pi / self.N
        r = self.r(x) * sc + off
        return [C(x, self.c[0] + a * math.cos(t), self.c[1] + a * math.sin(t)) for a, t in zip(r, th)]

    def pt(self, x, th, off=0.0):
        r = self.ra(x, th) + off
        return Vector(C(x, self.c[0] + r * math.cos(th), self.c[1] + r * math.sin(th)))

    def nrm(self, x, th):
        a, b = self.pt(x, th - .03), self.pt(x, th + .03)
        d = b - a
        return Vector((0, d.z, -d.y)).normalized()

    def at_z(self, x, z, side):
        """Angle where the skin of one side (+1 right, -1 left) passes height z'."""
        best = min((abs(self.c[1] + self.ra(x, q) * math.sin(q) - z), q) for q in np.linspace(-math.pi / 2, math.pi / 2, 241) * side + (0 if side > 0 else math.pi))
        return best[1]

    def body(self, name, xs, off=0.0, **kw):
        return lib.loft(name, [self.ring(x, o if o is not None else off) for x, o in xs], **kw)


def radial(P, c, n, soft=0):
    out = []
    for k in range(n):
        t = 2 * math.pi * k / n
        d = (math.cos(t), math.sin(t))
        best = 0.0
        for (ax, ay), (bx, by) in zip(P, P[1:] + P[:1]):
            ax, ay, bx, by = ax - c[0], ay - c[1], bx - c[0], by - c[1]
            ex, ey = bx - ax, by - ay
            den = d[0] * ey - d[1] * ex
            if abs(den) < 1e-12:
                continue
            s, u = (ax * ey - ay * ex) / den, (ax * d[1] - ay * d[0]) / den
            if -1e-9 <= u <= 1 + 1e-9 and s > best:
                best = s
        out.append(best)
    out = np.array(out)
    for _ in range(soft):
        out = (np.roll(out, 1) + 2 * out + np.roll(out, -1)) / 4
    return out


def rib(name, S, path, h, w, root=.0040, n=None, taper=.7):
    """Cast rib on a skin along [(x', angle)]; h - height, w - thickness at the foot."""
    P = [S.pt(*q) for q in path]
    secs = []
    for i, q in enumerate(path):
        t = (P[min(i + 1, len(P) - 1)] - P[max(i - 1, 0)]).normalized()
        m = Vector(n) if n is not None else S.nrm(*q)
        m = (m - t * m.dot(t)).normalized()
        b = t.cross(m)
        hh = h[i] if isinstance(h, (list, tuple)) else h
        secs.append([tuple(P[i] - m * root - b * w / 2), tuple(P[i] - m * root + b * w / 2), tuple(P[i] + m * hh + b * w / 2 * taper), tuple(P[i] + m * hh - b * w / 2 * taper)])
    return lib.loft(name, secs)


def pockets(name, rout, holes, inner, S, xs, webs, x0, x1, wall=.0110, web=.0048, least=.0070):
    """Blind pockets between a flange ring and the bearing wall inside it. holes: circles (y, z, r) left standing in the ring, inner: circles that make up the bearing wall;
    S, xs: the skin behind the flange, which has to close them."""
    n, c = 720, S.c
    th = np.arange(n) * 2 * math.pi / n
    back = np.min([S.r(x) for x in xs], axis=0) - .0060
    ri, ro = np.zeros(n), np.minimum(radial(rout, c, n, 3) - wall, np.interp(th, np.arange(S.N + 1) * 2 * math.pi / S.N, np.append(back, back[0])))
    for k, t in enumerate(th):
        d = np.array((math.cos(t), math.sin(t)))
        for y, z, r in inner:
            q = np.array((y - c[0], z - c[1]))
            s = q @ d
            h2 = r * r - (q @ q - s * s)
            if h2 > 0 and s + math.sqrt(h2) > 0:
                ri[k] = max(ri[k], s + math.sqrt(h2))
        for y, z, r in holes:
            q = np.array((y - c[0], z - c[1]))
            s = q @ d
            h2 = r * r - (q @ q - s * s)
            if h2 > 0 and s > 0:
                ro[k] = min(ro[k], s - math.sqrt(h2))
    for _ in range(6):
        ri = (np.roll(ri, 1) + 2 * ri + np.roll(ri, -1)) / 4
        ro = (np.roll(ro, 1) + 2 * ro + np.roll(ro, -1)) / 4
    ok = ro - ri > least
    for w in webs:
        q = math.radians(w)
        half = web / 2 / np.maximum(ro, .03)
        ok &= np.abs((th - q + math.pi) % (2 * math.pi) - math.pi) > half
    out, k0 = [], int(np.argmin(ok))
    run = []
    for j in range(n + 1):
        k = (k0 + j) % n
        if ok[k] and j < n:
            run.append(k)
            continue
        if len(run) * (ro[run].mean() if run else 0) * 2 * math.pi / n > .0110:
            m = run[::2] if len(run) > 12 else run
            poly = [(c[0] + ro[i] * math.cos(th[i]), c[1] + ro[i] * math.sin(th[i])) for i in m] + [(c[0] + ri[i] * math.cos(th[i]), c[1] + ri[i] * math.sin(th[i])) for i in reversed(m)]
            out.append(lib.prism(f"{name}{len(out)}", YZ(lib.fillet2d(poly, .0022, 3)), "YZ", XD + x0, XD + x1))
        run = []
    return out


def ears(P, name, holes, r, x0, x1):
    for k, (y, z) in enumerate(holes):
        P.append(lib.cyl(f"{name}{k}", C(x0, y, z), C(x1, y, z), r, seg=24))


# --------------------------------------------------------------------------------------------------- transmission case
CASE_S = [(-.1300, [(.045, .134), (-.022, .138), (-.047, .118), (-.068, .098), (-.074, .060), (-.078, 0), (-.077, -.050), (-.070, -.072), (-.046, -.116), (-.010, -.126), (.028, -.125), (.078, -.098), (.092, -.082), (.104, -.050), (.110, -.020), (.106, .010), (.094, .050), (.072, .084), (.050, .112)]),
          (-.0500, [(.030, .136), (-.020, .136), (-.050, .116), (-.078, .100), (-.0845, .060), (-.0845, -.040), (-.0845, -.075), (-.060, -.105), (-.010, -.122), (.030, -.121), (.060, -.104), (.085, -.070), (.092, -.020), (.092, .030), (.086, .070), (.066, .108)]),
          (0.0, [(.030, .134), (-.020, .134), (-.050, .116), (-.078, .098), (-.0845, .060), (-.0845, -.040), (-.0845, -.078), (-.060, -.107), (-.010, -.120), (.030, -.119), (.060, -.101), (.082, -.070), (.089, -.020), (.089, .030), (.084, .070), (.066, .106)]),
          (.0600, [(.030, .128), (-.020, .128), (-.048, .112), (-.074, .092), (-.0845, .055), (-.0845, -.035), (-.0810, -.065), (-.055, -.090), (-.010, -.102), (.030, -.101), (.058, -.086), (.078, -.058), (.086, -.015), (.086, .030), (.082, .068), (.064, .100)]),
          (.0980, [(.030, .118), (-.020, .118), (-.045, .106), (-.068, .086), (-.080, .050), (-.080, -.020), (-.072, -.045), (-.050, -.062), (-.010, -.071), (.030, -.070), (.056, -.055), (.072, -.035), (.082, -.005), (.082, .030), (.078, .062), (.060, .094)])]
BELL_O = [(0, .0930), (.0600, .0930), (.1000, .1000), (.1300, .1160), (.1460, .1310), (R_BELL, .1335), (R_BELL, XB + .003)]
BELL_I = [(.1425, XB + .010), (.1425, .1400), (.1320, .1300), (.1000, .1100), (.0600, .1010), (0, .1010)]
CREST = [(-.112, .1360, -.006, 0), (-.053, .1405, -.006, 0), (.005, .1430, -.007, .001), (.037, .1500, -.008, .010), (.0605, .1640, -.009, .030), (.075, .1800, -.010, .050), (.087, .1985, -.012, .070), (.100, .2100, -.013, .085), (.114, .2190, -.015, .096), (.128, .2200, -.015, .098), (.137, .2200, -.015, .098)]      # [F, seen from the left]


def bell_r(x):
    """Outer radius of the bell's cone at x'."""
    return float(np.interp(x, [q[1] for q in BELL_O[1:6]], [q[0] for q in BELL_O[1:6]]))


def case():
    g = groot()
    a = g
    S = Skin(CASE_S)
    P, cut = [], []
    box = lambda n, *q: P.append(lib.box("gc_" + n, XD + q[0], XD + q[1], q[2], q[3], ZD + q[4], ZD + q[5]))      # noqa: E731
    cy = lambda n, p, q, r, seg=28: P.append(lib.cyl("gc_" + n, C(*p), C(*q), r, seg=seg))                        # noqa: E731
    cc = lambda n, p, q, r, seg=40: cut.append(lib.cyl("gcut_" + n, C(*p), C(*q), r, seg=seg))                    # noqa: E731
    P.append(lib.prism("gc_flange", YZ(lib.fillet2d(OUT, .004, 3)), "YZ", XD + XF - .0040, XD - .1220))
    P.append(S.body("gc_shell", [(x, 0.0) for x in (-.1360, -.110, -.090, -.070, -.050, -.025, 0, .020, .040, .060, .080, .0980)]))
    P.append(lib.lathe("gc_bell", BELL_O + BELL_I, origin=C(0, 0, ZM), axis=(1, 0, 0), seg=120))
    # raised edge round the front of the bell, with the ears
    P.append(lib.ring("gc_ridge", C(.1325, 0, ZM), C(.1385, 0, ZM), .1560, .1450, seg=120))
    for k, (s, q) in enumerate(LUGS + ((-1, 62),)):
        q = math.radians(q)
        y, z = s * R_BELL * math.cos(q), ZM + R_BELL * math.sin(q)
        cy(f"lug{k}", (.1300, y, z), (XB + .003, y, z), .0152, 26)
        if k < 3:
            cc(f"lugf{k}", (.1000, y, z), (.1540, y, z), .0112, 24)
        cc(f"lugh{k}", (.1000, y, z), (.2000, y, z), .0053, 16)
    for k, (x, q) in enumerate(((.1325, 8), (.1710, 26), (.1760, -3))):                                    # stubs facing outwards on the band [F]
        q = math.radians(q)
        cy(f"stub{k}", (x, -.1460 * math.cos(q), ZM + .1460 * math.sin(q)), (x, -.1600 * math.cos(q), ZM + .1600 * math.sin(q)), .0068, 20)
    # side opening: ring with lobes
    cy("ring", (0, -.0560, 0), (0, -Y_SIDE - .003, 0), .1125, 96)
    for k, q in enumerate(A_SIDE):
        p = (R_SIDE * math.cos(q), R_SIDE * math.sin(q))
        cy(f"lobe{k}", (p[0], -.0660, p[1]), (p[0], -Y_SIDE - .003, p[1]), .0125, 24)
        cc(f"side{k}", (p[0], -.0700, p[1]), (p[0], -.1200, p[1]), .0040, 14)
        if p[0] > .085:                                                                                     # the bell gives way to the nuts, thicker inside
            r = math.hypot(.1050, p[1] - ZM)
            cy(f"pad{k}", (.1000, -.1050, p[1]), (.1235, -.1050, p[1]), .0200, 24)
            cc(f"nutway{k}", (p[0], -Y_SIDE, p[1]), (p[0], -.1500, p[1]), .0135, 28)
    # right side: seat of the bearing with fins and a grid of ribs
    cy("boss", (0, .0450, 0), (0, .1035, 0), .0460, 64)
    cy("bossin", (0, .0445, 0), (0, .0700, 0), .0480, 64)
    for k, q in enumerate((200.5, 217.5, 234.5, 251.5, 268.5, 285.5, 319.5, 336.5)):                                                             # radial fins: from the seat to the lower edge, over the arc
        t = math.radians(q)
        u, v = Vector((math.cos(t), 0, math.sin(t))), Vector((-math.sin(t), 0, math.cos(t))) * .0022
        o, up = Vector(C(0, 0, 0)), lambda y: Vector((0, y, 0))                                              # noqa: E731
        r1 = min(.1120, .0980 / max(.01, abs(math.cos(t))))
        P.append(lib.loft(f"gc_fin{k}", [[tuple(o + u * r - v + up(y0)), tuple(o + u * r + v + up(y0)), tuple(o + u * r + v * .8 + up(y1)), tuple(o + u * r - v * .8 + up(y1))] for r, y0, y1 in ((.0400, .0700, .1000), (.0720, .0500, .0930), (r1, .0350, .0700))]))
    P.append(lib.loft("gc_arc", [[C(r * math.cos(t), y, r * math.sin(t)) for r, y in ((.0660, .0600), (.0705, .0600), (.0695, .0955), (.0670, .0955))] for t in np.linspace(math.radians(192), math.radians(342), 26)]))
    for k, z in enumerate((.0440, .0730, .0990)):                                                           # lengthwise ribs, right
        xs = np.linspace(-.1280, .1010 if k else .1060, 14)
        P.append(rib(f"gc_long{k}", S, [(min(x, .0980), S.at_z(min(x, .0980), z, 1)) for x in xs[:-1]], .0070, .0046))
    for k, x in enumerate((-.0980, -.0680, -.0440, -.0080, .0220, .0520, .0800)):                            # upright ribs above the seat
        z0 = .0440
        P.append(rib(f"gc_up{k}", S, [(x, S.at_z(x, z, 1)) for z in np.linspace(z0, .1180, 8)], .0065, .0044))
    for k, z in enumerate((.0150, -.0060, -.0270)):                                                         # behind the seat, running into the bell
        box(f"tail{k}", .0350, .1080, .0700, .0935, z - .0022, z + .0022)
    for k, (z, z1) in enumerate(((.0150, .0150), (-.0270, -.0270))):
        box(f"fore{k}", -.1280, -.0350, .0800, .1020, z - .0022, z + .0022)
    for k, (x, z) in enumerate(((-.0900, .0290), (-.0900, .0000))):                                         # detents of the shift rods: two bolts to the right
        cy(f"det{k}", (x, .0800, z), (x, .1135, z), .0100, 26)
        cc(f"det{k}", (x, .0600, z), (x, .1300, z), .0052, 18)
        cc(f"detf{k}", (x, .1120, z), (x, .1300, z), .0140, 28)
    cy("send", (SEND[0], .0700, SEND[2]), SEND, .0152, 44)                                                  # seat of the pulse sender, boss of its bolt
    cc("send", (SEND[0], .0600, SEND[2]), (SEND[0], .1200, SEND[2]), .0118, 44)
    cy("sends", (SEND_SCREW[0], .0720, SEND_SCREW[2]), SEND_SCREW, .0080, 26)
    cc("sends", (SEND_SCREW[0], .0830, SEND_SCREW[2]), (SEND_SCREW[0], .1200, SEND_SCREW[2]), .0031, 16)
    # top: crest with cross ribs, wide sheet that sweeps up to the bell
    for i in range(len(CREST) - 1):
        (x0, z0, a0, b0), (x1, z1, a1, b1) = CREST[i], CREST[i + 1]
        t = .0050
        lo = (lambda x, z: .1100) if x1 < .038 else (lambda x, z: z - t)
        P.append(lib.loft(f"gc_crest{i}", [[C(x0 - .0004, a0, lo(x0, z0)), C(x0 - .0004, b0, lo(x0, z0)), C(x0 - .0004, b0, z0), C(x0 - .0004, a0, z0)], [C(x1 + .0004, a1, lo(x1, z1)), C(x1 + .0004, b1, lo(x1, z1)), C(x1 + .0004, b1, z1), C(x1 + .0004, a1, z1)]]))
    P.append(lib.prism("gc_keel", [(XD + x, ZD + z) for x, z in ((.020, .1200), (.037, .1480), (.0605, .1620), (.0605, .1500), (.0660, .1300), (.0700, .1200))], "XZ", -.0080, -.0030))
    for k, y in enumerate((.0330, .0640)):                                                                  # webs that carry the sheet on the right
        P.append(lib.prism(f"gc_shw{k}", [(XD + x, ZD + z) for x, z in (((.0300, .1200), (.0620, .1625), (.0880, .1900), (.1150, .2030), (.1320, .2030), (.1320, .1500), (.0900, .1000)) if k == 0 else ((.0560, .0900), (.0820, .1840), (.1150, .2030), (.1320, .2030), (.1320, .1500), (.0900, .0900)))], "XZ", y - .0024, y + .0024))
    for k, (x, y1) in enumerate(((-.0930, .0560), (-.0620, .0600), (-.0310, .0620), (.0050, .0620), (.0330, .0600))):      # oblique ribs over the top
        P.append(lib.loft(f"gc_ob{k}", [[C(x + d * .9 - .0022, y, .1200), C(x + d * .9 + .0022, y, .1200), C(x + d * .9 + .0018, y, z), C(x + d * .9 - .0018, y, z)] for d, y, z in ((0, -.004, .1385), (.0060, .0200, .1390), (.0120, .0400, .1330), (.0160, y1, .1200))]))
    for k, x in enumerate((-.0850, -.0520, -.0170, .0240)):
        P.append(lib.loft(f"gc_obl{k}", [[C(x + d - .0022, y, .1000), C(x + d + .0022, y, .1000), C(x + d + .0018, y, z), C(x + d - .0018, y, z)] for d, y, z in ((0, -.003, .1385), (-.0040, -.0250, .1375), (-.0080, -.0450, .1250), (-.0110, -.0640, .1090))]))
    for k, (x, y) in enumerate(((-.0690, -.0200), (-.0340, -.0220), (.0060, -.0220))):                      # stubs in the bays
        cy(f"st{k}", (x, y, .1250), (x, y, .1430), .0062, 18)
    cy("bleed", (-.0115, -.0030, .1200), (-.0115, -.0030, .1480), .0100, 24)
    cc("bleed", (-.0115, -.0030, .1050), (-.0115, -.0030, .1600), .0045, 16)
    # underside: drain boss, seam, bar with the casting date
    cy("drain", (DRAIN[0], DRAIN[1], -.0850), (DRAIN[0], DRAIN[1], DRAIN[2] - .003), .0185, 36)
    cc("drain", (DRAIN[0], DRAIN[1], -.0700), (DRAIN[0], DRAIN[1], -.1400), .0112, 32)
    cc("drainf", (DRAIN[0], DRAIN[1], DRAIN[2]), (DRAIN[0], DRAIN[1], -.1500), .0260, 32)
    P.append(lib.prism("gc_seam", [(XD + x, ZD + z) for x, z in ((-.1280, -.1000), (-.1280, -.1290), (.0390, -.1275), (.0750, -.1050), (.1000, -.0760), (.1000, -.0500))], "XZ", -.0060, .0080))
    for k, y in enumerate((-.0600, .0500)):
        P.append(lib.prism(f"gc_low{k}", [(XD + x, ZD + z) for x, z in ((-.1280, -.0900), (-.1280, -.1270 + k * .012), (.0200, -.1240 + k * .012), (.0750, -.0980 + k * .008), (.1000, -.0720), (.1000, -.0500))], "XZ", y - .0022, y + .0022))
    bx, bw, b0, b1 = BAR
    P.append(lib.prism("gc_bar", YZ([(b0, BAR_Z(b0)), (b1, BAR_Z(b1)), (b1, -.0800), (b0, -.0800)]), "YZ", XD + bx - bw / 2, XD + bx + bw / 2))
    cy("barend", (bx, b1 - .0040, -.1070), (bx, b1 + .0040, -.1070), .0078, 24)                             # stud 4: the pull-off spring of the clutch hooks on here
    cc("finway", (bx, b1 + .0052, -.1070), (bx, b1 + .0400, -.1070), .0112, 32)                               # a fin gives way to the hook
    cc("barend", (bx, b1 - .0140, -.1070), (bx, b1 + .0100, -.1070), .0048, 16)
    # starter: nose with an oval flange, in front of the bell
    ring = [(STARTER[0] + .0500 * math.cos(q), STARTER[1] + .0500 * math.sin(q)) for q in np.linspace(0, 2 * math.pi, 60, endpoint=False)]
    from .engine_intake import hull as convex
    pts = ring + [(p[0] + .0110 * math.cos(q), p[1] + .0110 * math.sin(q)) for p in START_STUDS for q in np.linspace(0, 2 * math.pi, 20, endpoint=False)]
    P.append(lib.prism("gc_startf", YZ(convex(pts)), "YZ", XD + X_START - .003, XD + X_START + .0125))
    cy("startn", (X_START, *STARTER), (.1360, *STARTER), .0480, 60)
    cy("startn2", (.1300, *STARTER), (XB + .003, *STARTER), .0240, 40)
    for k, p in enumerate(START_STUDS):
        cy(f"startb{k}", (X_START, *p), (X_START + .0300, *p), .0108, 24)
        cc(f"startb{k}", (X_START - .01, *p), (X_START + .0240, *p), .0050, 16)
    # inside the bell: seat of the guide tube with its webs, bosses of the vertical shaft
    cy("seat", (.0960, 0, ZM), (.1065, 0, ZM), .0330, 48)
    for k, q in enumerate((0, 90, 180, 270)):
        t = math.radians(q)
        u = Vector((0, math.cos(t), math.sin(t)))
        w = Vector((0, -math.sin(t), math.cos(t))) * .0024
        b, e = Vector(C(0, 0, ZM)) + u * .0250, Vector(C(0, 0, ZM)) + u * .1180
        P.append(lib.loft(f"gc_in{k}", [[tuple(b + w + Vector((.0950, 0, 0))), tuple(b - w + Vector((.0950, 0, 0))), tuple(b - w + Vector((.1065, 0, 0))), tuple(b + w + Vector((.1065, 0, 0)))],
                                        [tuple(e + w + Vector((.1080, 0, 0))), tuple(e - w + Vector((.1080, 0, 0))), tuple(e - w + Vector((.1220, 0, 0))), tuple(e + w + Vector((.1220, 0, 0)))]]))
    fx, fy = FORK
    cy("fk0", (fx, fy, ZM + .0275), (fx, fy, ZM + .0660), .0165, 30)
    cy("fk1", (fx, fy, ZM - .0580), (fx, fy, ZM - .0290), .0170, 30)
    box("fk0w", .0980, fx, fy - .0060, fy + .0060, ZM + .0275, ZM + .0640)
    box("fk1w", .0980, fx, fy - .0060, fy + .0060, ZM - .0580, ZM - .0290)
    # ---- machined and cored places
    inner = lib.loft("gcut_room", [S.ring(x, -.0075 - o) for x, o in ((-.1040, .0050), (-.1000, 0), (-.080, 0), (-.050, 0), (-.025, 0), (0, 0), (.020, 0), (.040, 0), (.060, 0), (.078, 0), (.0870, .0030), (.0920, .0110))])
    cut.append(inner)
    cc("side", (0, -.0600, 0), (0, -.1300, 0), .1006, 96)
    cut.append(lib.box("gcut_sidef", XD - .1210, XD + .0935, -.1250, -Y_SIDE, ZD - .1290, ZD + .1300))
    cc("sided", (0, -Y_SIDE, 0), (0, -.1040, 0), .1080, 96)
    cc("bearing", (0, .0400, 0), (0, .0745, 0), .0400, 64)
    cc("sealr", (0, .0700, 0), (0, .1200, 0), .0275, 48)
    cc("sealr2", (0, .0880, 0), (0, .1200, 0), .0312, 48)
    cut.append(lib.box("gcut_rf", XD - .0600, XD + .0600, .1005, .1200, ZD - .0600, ZD + .0600))
    cut.append(lib.box("gcut_front", XD - .1800, XD + XF, -.2000, .2000, ZD - .2000, ZD + .3000))
    cut.append(lib.box("gcut_rear", XD + XB, XD + .2200, -.2500, .2500, ZD - .2500, ZD + .3500))
    cc("main", (-.1500, 0, ZM), (-.0900, 0, ZM), .0310, 64)
    cc("mainr", (-.1235, 0, ZM), (-.0900, 0, ZM), .0318, 64)
    cc("pin", (-.1500, 0, ZP), (-.0900, 0, ZP), .0415, 72)
    cc("neck", (.0850, 0, ZM), (.1200, 0, ZM), .0175, 40)
    cc("neck2", (.0964, 0, ZM), (.1300, 0, ZM), .0225, 48)
    cut.append(lib.lathe("gcut_seat", [(0, .1045), (.0395, .1045), (.0395, .1300), (0, .1300)], origin=C(0, 0, ZM), axis=(1, 0, 0), seg=48))
    for k, (y, z) in enumerate(RODS):
        cc(f"rod{k}", (-.1500, y, z), (-.1130 if k == 2 else -.0980, y, z), .0076, 24)
    for k, (y, z) in enumerate(JOINT):
        cc(f"jo{k}", (-.1500, y, z), (-.1140, y, z), .0044 if k in REAR_NUTS else .0040, 14)
        if k in REAR_NUTS:
            cy(f"jp{k}", (-.1300, y, z), (-.0950, y, z), .0150, 30)
            cc(f"jn{k}", (-.1170, y, z), (-.0930, y, z), .0104, 28)
    for k, (y, z) in enumerate(PLATE):
        cc(f"pl{k}", (-.1500, y, z), (-.1180, y, z), .0040, 14)
    for k, (y, z) in enumerate(DOWEL):
        cc(f"dw{k}", (-.1500, y, z), (-.1250, y, z), .0050, 16)
    inr = [(0, ZM, .0430), (0, ZP, .0530)] + [(y, z, .0120) for y, z in PLATE] + [(y, z, .0140) for y, z in RODS] + [(*FF(52.9, -24.5), .0110), (*FF(58.7, -127.3), .0130)]
    cut += pockets("gcut_p", OUT, [(y, z, .0105) for y, z in JOINT + DOWEL], inr, S, (-.1220, -.1130), (74, 90, 108, 128, 150, 166, 176, 186, 196, 207, 225, 243, 262, 280, 300, 318, 335, 350, 8, 24, 42), -.1500, -.1130)
    # oval hole in the cone, windows of the bell
    q = math.radians(97)
    cut.append(lib.prism("gcut_oval", YZ([(.0980 * math.cos(q) + .0270 * math.cos(t), ZM + .0980 * math.sin(q) + .0220 * math.sin(t)) for t in np.linspace(0, 2 * math.pi, 40, endpoint=False)]), "YZ", XD + .0860, XD + .1330))
    for k, (y, z) in enumerate(((-.0950, -.0550), (.1000, -.0700))):
        cut.append(lib.prism(f"gcut_w{k}", YZ(lib.fillet2d([(y - .010, ZM + z - .015), (y + .010, ZM + z - .015), (y + .010, ZM + z + .015), (y - .010, ZM + z + .015)], .006, 4)), "YZ", XD + .0950, XD + .1420))
    cut.append(lib.box("gcut_notch", XD + .1420, XD + .1900, -.0230, .0230, ZD + ZM - .1700, ZD + ZM - .1330))
    # starter: seat of its flange, way of the pinion into the bell
    cut.append(lib.prism("gcut_startf", YZ(convex([(y + (y - STARTER[0]) * .10, z + (z - STARTER[1]) * .10) for y, z in pts])), "YZ", XD + .0500, XD + X_START))
    cc("start", (.0800, *STARTER), (.1290, *STARTER), .0428, 64)
    cc("start2", (.1200, *STARTER), (.2000, *STARTER), .0190, 40)
    cc("fork", (fx, fy, ZM - .1000), (fx, fy, ZM + .0600), .0102, 32)
    cc("forkb", (fx, fy, ZM - .1800), (fx, fy, ZM - .0533), .0133, 32)                                       # pipe 302-00/8
    cy("p25", (*PLATE25, -.0300), (*PLATE25, -.0640), .0112, 28)                                            # seat of plate 301-05/25
    cc("p25", (*PLATE25, -.0480), (*PLATE25, -.0700), .0031, 16)
    cut.append(lib.lathe("gcut_ring", [(.0980, .1300), (.1250, .1300), (.1422, .1405), (.1422, .2000), (.0980, .2000)], origin=C(0, 0, ZM), axis=(1, 0, 0), seg=120, closed=True))    # the ring gear turns here
    s5, k5 = Vector(C(R_SIDE * math.cos(A_SIDE[5]), -.1036, R_SIDE * math.sin(A_SIDE[5]))), Vector(C(.1130, -.1036, -.0880))
    e5 = (k5 - s5).normalized()
    cut.append(T.pl("gcut_br22", [(0, -.0068), (.0420, -.0068), (.0420, .0085), (0, .0085)], s5, e5, Vector((0, -1, 0)).cross(e5), 0, .0400, n=(0, -1, 0), bevel=0))      # way of bracket 301-05/22
    for s25 in (-1, 1):
        cc(f"gt{s25}", (.0880, s25 * .0310, ZM), (.1100, s25 * .0310, ZM), .0030, 16)
    cut.append(lib.box("gcut_forkm", XD + .0982, XD + fx + .0400, fy - .0240, fy + .0240, ZD + ZM - .0290, ZD + ZM + .0275))
    ob = T.cast("gearcase", P, a, ALU, voxel=.0020, it=4, cut=cut)
    # ---- fittings that stay in the case
    for k, (y, z) in enumerate(DOWEL):
        lib.cyl(f"gc_dowel{k}", C(-.1255, y, z), C(-.1415, y, z), .0050, seg=20, edge=.0006, mat="steel_brushed", asm=a)
    for k, (y, z) in enumerate(JOINT):
        if k not in REAR_NUTS:
            T.thread(f"gc_stud{k}", C(-.1150, y, z), C(-.1590, y, z), .0038, a, "zinc_yellow")
    for k, (y, z) in enumerate(PLATE):
        T.thread(f"gc_pstud{k}", C(-.1190, y, z), C(-.1530, y, z), .0038, a, "zinc_yellow")
    for k, q in enumerate(A_SIDE):
        p = (R_SIDE * math.cos(q), R_SIDE * math.sin(q))
        T.thread(f"gc_sstud{k}", C(p[0], -.0720, p[1]), C(p[0], -.1180 - LIFT.get(k, 0), p[1]), .0038, a, "zinc_yellow")
    for k, p in enumerate(START_STUDS):
        T.thread(f"gc_startstud{k}", C(X_START + .0230, *p), C(X_START - .0230, *p), .0048, a, "zinc_yellow")
    lib.lathe("gc_seal_r", [(.0202, 0), (.0310, 0), (.0310, .0100), (.0220, .0100), (.0202, .0060)], origin=C(0, .0895, 0), axis=(0, 1, 0), seg=56, closed=True, mat="guide_black", asm=a)      # 10
    lib.lathe("gc_seal_m", [(.0128, 0), (.0223, 0), (.0223, .0055), (.0150, .0055), (.0128, .0040)], origin=C(.0967, 0, ZM), axis=(1, 0, 0), seg=48, closed=True, mat="guide_black", asm=a)      # 11
    T.clip_ring("gc_clip62", C(-.1225, 0, ZM), (1, 0, 0), .0308, a, "steel", .0008)                          # 12
    # 13 magnetic drain plug, 14 breather, 20 detent bolts with rings, 23 blind plug
    lib.cyl("gc_drain_ring", C(DRAIN[0], DRAIN[1], DRAIN[2]), C(DRAIN[0], DRAIN[1], DRAIN[2] - .0015), .0155, seg=36, mat="copper", asm=a)
    lib.lathe("gc_drain", [(0, 0), (.0110, 0), (.0110, .0160), (.0150, .0160), (.0150, .0200), (.0140, .0215), (.0070, .0215), (.0070, .0140), (0, .0140)], origin=C(DRAIN[0], DRAIN[1], DRAIN[2] + .0145), axis=(0, 0, -1), seg=48, mat="steel", asm=a, smooth=30)
    lib.cyl("gc_drain_mag", C(DRAIN[0], DRAIN[1], DRAIN[2] + .0140), C(DRAIN[0], DRAIN[1], DRAIN[2] + .0220), .0050, seg=24, mat="steel_dark", asm=a)
    T.bolt("gc_bleeder", C(-.0115, -.0030, .1478), (0, 0, 1), .0140, a, "zinc_yellow", h=.0120, shank=.0043, L=.0160)
    lib.cyl("gc_bleeder_pipe", C(-.0115, -.0030, .1330), C(-.0115, -.0030, .1180), .0032, seg=18, mat="zinc_yellow", asm=a)
    lib.cyl("gc_bleeder_hole", C(-.0189, -.0030, .1540), C(-.0184, -.0030, .1540), .0016, seg=14, mat="film_black", asm=a)
    for k, (x, z) in enumerate(((-.0900, .0290), (-.0900, .0000))):
        lib.ring(f"gc_det_ring{k}", C(x, .1121, z), C(x, .1136, z), .0080, .0050, seg=28, mat="alu_flex", asm=a)
        T.bolt(f"gc_det{k}", C(x, .1136, z), (0, 1, 0), .0140, a, "zinc", h=.0062, shank=.0049, L=.0140)
        lib.spring(f"gc_det_spring{k}", C(x, .0780, z), .0034, .0008, .0200, 7, axis=(0, 1, 0), mat="steel", asm=a)
        lib.cyl(f"gc_det_pin{k}", C(x, .0650, z), C(x, .0775, z), .0045, seg=20, edge=.0015, mat="steel_brushed", asm=a)
    lib.lathe("gc_plug23", [(0, 0), (.0090, 0), (.0100, .0012), (.0080, .0036), (0, .0044)], origin=C(-.0830, *(lambda p: (p.y, p.z - ZD))(S.pt(-.0830, S.at_z(-.0830, .0580, 1), -.0004))), axis=(0, 1, 0), seg=30, mat="zinc", asm=a)
    # 6, 7 bushes of the fork's shaft
    for k, z in enumerate((ZM + .0400, ZM - .0530)):
        lib.ring(f"gc_bush{k}", C(fx, fy, z), C(fx, fy, z + (.0170 if k == 0 else .0080)), .0101, .0091, seg=32, mat="bronze", asm=a)
    # casting numbers: on the band of the bell, below on the bar
    f = lambda x, y, h: tuple(Vector(C(0, 0, ZM)) + Vector((.1575 + y, -(R_BELL + h) * math.cos((x - .012) / R_BELL), (R_BELL + h) * math.sin((x - .012) / R_BELL))))      # noqa: E731
    printed("gc_no", lambda x, y, h: f(x, -y, h), "915 301 101 0R", .0085, .0006, ALU, a)
    printed("gc_date", lambda x, y, h: C(BAR[0] + y, x, BAR_Z(x) - h), "74 D 1982", .0120, .0007, ALU, a)
    T.thread("gc_stud4", C(BAR[0], BAR[3] - .0080, -.1070), C(BAR[0], BAR[3] + .0190, -.1070), .0048, a, "zinc_yellow")
    return ob


# --------------------------------------------------------------------------------------------------- side cover 302-00/15
def side_cover():
    a = T_asm("diff_cover", "Differential side cover", groot(), {"Studs": "12, M8"}, (0, -1, 0))
    P, cut = [], []
    c = lambda y: C(0, -y, 0)                                                                                # noqa: E731
    P.append(lib.lathe("dc_disc", [(.0300, .0800), (.0990, .0800), (.0990, .0880), (.1070, .0880), (.1070, .1010), (.0985, .1010), (.0950, .0930), (.0520, .0930), (.0480, .1075), (.0300, .1075)], origin=C(0, 0, 0), axis=(0, -1, 0), seg=110, closed=True))
    P.append(lib.ring("dc_cup", c(.0560), c(.0900), .0475, .0300, seg=64))
    for k, q in enumerate(A_SIDE):
        p = (R_SIDE * math.cos(q), R_SIDE * math.sin(q))
        P.append(lib.cyl(f"dc_lobe{k}", C(p[0], -.0880, p[1]), C(p[0], -.1060, p[1]), .0122, seg=26))
        cut.append(lib.cyl(f"dcut_h{k}", C(p[0], -.0700, p[1]), C(p[0], -.1200, p[1]), .0044, seg=16))
        q1 = A_SIDE[(k - 1) % 12]
        d = ((q - q1 + math.pi) % (2 * math.pi)) - math.pi
        for t in (q - .125, q + .125, q - d * .5 + 0.0) if abs(d) > .60 else (q - .125, q + .125):            # ribs run in pairs to the bosses, one more in the wide gaps
            u, v = Vector((math.cos(t), 0, math.sin(t))), Vector((-math.sin(t), 0, math.cos(t))) * .0021
            o = Vector(C(0, 0, 0))
            y = lambda h: Vector((0, -h, 0))                                                                  # noqa: E731
            P.append(lib.loft(f"dc_rib{k}{t:.2f}", [[tuple(o + u * r - v + y(.0900)), tuple(o + u * r + v + y(.0900)), tuple(o + u * r + v * .75 + y(h)), tuple(o + u * r - v * .75 + y(h))] for r, h in ((.0440, .1065), (.0700, .1045), (.1010, .1025))]))
    for k, q in enumerate((62, 150, 270)):                                                                   # small plugs in the web [F]
        t = math.radians(q)
        P.append(lib.cyl(f"dc_plug{k}", C(.080 * math.cos(t), -.0930, .080 * math.sin(t)), C(.080 * math.cos(t), -.0985, .080 * math.sin(t)), .0060, seg=20))
    cut += [lib.cyl("dcut_bear", c(.0500), c(.0805), .0400, seg=64), lib.cyl("dcut_crown", c(.0400), c(.0622), .1005, seg=96), lib.cyl("dcut_hole", c(.0790), c(.1200), .0275, seg=48), lib.cyl("dcut_seal", c(.0950), c(.1200), .0312, seg=48),
            lib.box("dcut_out", XD - .0600, XD + .0600, -.1200, -.1060, ZD - .0600, ZD + .0600),
            lib.ring("dcut_seat", c(Y_SIDE + .0002), c(.0700), .1350, .1001, seg=110)]
    T.cast("diffcover", P, a, ALU, voxel=.0018, it=4, cut=cut)
    lib.lathe("dc_oring", [(.0992 + .0016 * math.cos(q), .0846 + .0016 * math.sin(q)) for q in np.linspace(0, 2 * math.pi, 10, endpoint=False)], origin=C(0, 0, 0), axis=(0, -1, 0), seg=96, closed=True, mat="rubber", asm=a, smooth=80)
    lib.lathe("dc_seal", [(.0202, 0), (.0310, 0), (.0310, .0100), (.0220, .0100), (.0202, .0060)], origin=c(.0955), axis=(0, -1, 0), seg=56, closed=True, mat="guide_black", asm=a)
    for k, q in enumerate(A_SIDE):
        T.nut(f"dc_nut{k}", C(R_SIDE * math.cos(q), -.1058 - LIFT.get(k, 0), R_SIDE * math.sin(q)), (0, -1, 0), .0130, a, "zinc_yellow", h=.0065, bore=.0040, washer=.0074)


# --------------------------------------------------------------------------------------------------- gear housing 302-05/1
HOUS_S = [(-.3350, [(.040, .110), (-.010, .114), (-.036, .110), (-.062, .096), (-.076, .062), (-.078, 0), (-.074, -.040), (-.062, -.066), (-.044, -.090), (-.010, -.109), (.030, -.113), (.070, -.096), (.086, -.060), (.090, -.020), (.086, .020), (.078, .060), (.062, .092)]),
          (-.2350, [(.036, .124), (-.012, .126), (-.038, .118), (-.060, .098), (-.071, .066), (-.0715, 0), (-.0715, -.044), (-.066, -.072), (-.050, -.095), (-.010, -.111), (.030, -.1135), (.070, -.098), (.087, -.066), (.090, -.030), (.088, .010), (.082, .056), (.066, .096)]),
          (-.1350, [(.030, .134), (-.015, .134), (-.042, .122), (-.062, .100), (-.0705, .076), (-.0705, .050), (-.0705, -.050), (-.068, -.078), (-.055, -.099), (-.010, -.112), (.030, -.1135), (.070, -.100), (.088, -.075), (.092, -.040), (.090, 0), (.086, .040), (.072, .078), (.055, .108)])]


def housing():
    a = T_asm("gear_housing", "Gear housing", groot(), {"Material": "Aluminium casting"}, (-1, 0, 0))
    S = Skin(HOUS_S)
    P, cut = [], []
    box = lambda n, *q: P.append(lib.box("gh_" + n, XD + q[0], XD + q[1], q[2], q[3], ZD + q[4], ZD + q[5]))      # noqa: E731
    cy = lambda n, p, q, r, seg=28: P.append(lib.cyl("gh_" + n, C(*p), C(*q), r, seg=seg))                        # noqa: E731
    cc = lambda n, p, q, r, seg=40: cut.append(lib.cyl("ghcut_" + n, C(*p), C(*q), r, seg=seg))                   # noqa: E731
    xs = [XN - .003 + .206 * k / 10 for k in range(11)]
    P.append(S.body("gh_shell", [(x, 0.0) for x in xs]))
    P.append(lib.prism("gh_fr", YZ(lib.fillet2d(OUT, .004, 3)), "YZ", XD - .1460, XD + XF + .003))
    P.append(lib.prism("gh_ff", YZ(lib.fillet2d(OUT2, .004, 3)), "YZ", XD + XN - .003, XD - .3230))
    ears(P, "gh_er", JOINT + DOWEL, .0105, -.1500, XF)
    ears(P, "gh_ef", [JOINT2[2], JOINT2[3], JOINT2[4], JOINT2[8]] + DOWEL2, .0110, XN, -.3080)
    # ribs: three hoops, two lengthwise above, fins below them; upright fins along the bottom edge [F: housing from both sides]
    for k, x in enumerate((-.2670, -.2205, -.1730)):
        for s, z0, z1 in ((-1, -.0830, .1180), (1, -.0700, .1140)):
            P.append(rib(f"gh_hoop{k}{s}", S, [(x, S.at_z(x, z, s)) for z in np.linspace(z0, z1, 26)], .0092, .0044))
    for k, x in enumerate((-.2670, -.2205, -.1730)):                                                         # over the top
        t0, t1 = S.at_z(x, .1080, 1), S.at_z(x, .1100, -1)
        P.append(rib(f"gh_top{k}", S, [(x, t) for t in np.linspace(t0, t1 if t1 > t0 else t1 + 2 * math.pi, 16)], .0080, .0044))
    line = lambda z, s, x0=-.3150, x1=-.1490: [(x, S.at_z(x, z, s)) for x in np.linspace(x0, x1, 8)]           # noqa: E731
    for s in (-1, 1):
        for k, z in enumerate((.0580, .0280)):
            P.append(rib(f"gh_l{k}{s}", S, line(z, s), .0092, .0044, n=(0, s, 0)))
        for k in range(9):
            z = .0160 - .0109 * k
            x1 = -.1720 if s < 0 and k not in (3, 4) else -.1520
            P.append(rib(f"gh_f{k}{s}", S, line(z, s, -.2900 if s < 0 else -.3050, x1), .0090, .0036, n=(0, s, 0)))
    for k in range(10):
        x = -.2966 + .0125 * k
        P.append(lib.prism(f"gh_b{k}", YZ([(-.0790, -.0830), (-.0790, -.0960), (-.0640, -.1150), (-.0010, -.1185), (-.0010, -.0950), (-.0500, -.0800)]), "YZ", XD + x - .0019, XD + x + .0019))
    P.append(lib.prism("gh_keel", [(XD - .3100, ZD - .0950), (XD - .3100, ZD - .1130), (XD - .1450, ZD - .1250), (XD - .1450, ZD - .0950)], "XZ", -.0025, .0035))
    # filler: boss with its plug, second small boss
    cy("fill", (FILL[0], -.0600, FILL[1]), (FILL[0], -.0835, FILL[1]), .0165, 36)
    cc("fill", (FILL[0], -.0500, FILL[1]), (FILL[0], -.0900, FILL[1]), .0108, 32)
    cy("boss2", (X_LEVER, -.0600, -.0760), (X_LEVER, -.0850, -.0760), .0095, 26)
    cc("boss2", (X_LEVER, -.0500, -.0760), (X_LEVER, -.0900, -.0760), .0044, 16)
    # low box of the shift cover, right
    P.append(lib.prism("gh_sbox", [(XD + x, y) for x, y in lib.fillet2d(shrink(SHIFT_OUT, -.0015, (-.1980, .0580)), .008, 5)], "XY", ZD + Z_SHIFT - .003, ZD - .0600))
    for x, y in SHIFT_STUDS:
        cy(f"ssb{x}", (x, y, Z_SHIFT - .003), (x, y, -.0800), .0092, 26)
    for x, y in ((-.2536, .0540), (-.1500, .0760)):                                                         # two round noses beside the cover
        P.append(lib.sphere(f"gh_ball{x}", C(x, y, -.1080), .0088, seg=24, rings=14))
        cy(f"balln{x}", (x, y, -.1080), (x, y, -.0850), .0088, 24)
    cut.append(lib.box("ghcut_sbox", XD - .2450, XD - .1535, -.0200, .1250, ZD - .1500, ZD + Z_SHIFT))
    cut.append(lib.prism("ghcut_sway", [(XD + x, y) for x, y in lib.fillet2d(SHIFT_WIN, .008, 5)], "XY", ZD - .1400, ZD - .0800))
    for k, (x, y) in enumerate(SHIFT_STUDS):
        cc(f"ss{k}", (x, y, -.1300), (x, y, -.0950), .0040, 14)
    # detent and lock of the reverse gear on top [S 302-05/14-20]
    cy("rev", (-.3000, .0420, .0900), (-.3000, .0420, .1290), .0130, 26)
    cc("rev", (-.3000, .0420, .0700), (-.3000, .0420, .1400), .0088, 28)
    # ---- cored and machined
    cut.append(lib.loft("ghcut_room", [S.ring(x, -.0065 - o) for x, o in ((-.3120, .0060), (-.3070, 0), (-.290, 0), (-.260, 0), (-.230, 0), (-.200, 0), (-.170, 0), (-.1450, 0), (-.1300, 0))]))
    cut.append(lib.box("ghcut_r", XD + XF, XD - .1100, -.2000, .2000, ZD - .2000, ZD + .3000))
    cut.append(lib.box("ghcut_f", XD - .3700, XD + XN, -.2000, .2000, ZD - .2000, ZD + .3000))
    cc("main", (-.3500, 0, ZM), (-.3000, 0, ZM), .0310, 64)
    cc("pin", (-.3500, 0, ZP), (-.3000, 0, ZP), .0310, 64)
    for k, z in enumerate((ZM, ZP)):                                                                         # grooves of the circlips 302-05/7
        cc(f"gr{k}", (-.3174, 0, z), (-.3154, 0, z), .0324, 64)
    for k, (y, z) in enumerate(JOINT):
        cc(f"jo{k}", (-.1700, y, z), (-.1200, y, z), .0045, 14)
        if k not in REAR_NUTS:
            cc(f"jof{k}", (-.1800, y, z), (-.1480, y, z), .0100, 24)
    for k, (y, z) in enumerate(DOWEL):
        cc(f"dw{k}", (-.1430, y, z), (-.1200, y, z), .0051, 16)
    for k, (y, z) in enumerate(JOINT2):
        cc(f"jf{k}", (-.3500, y, z), (-.3170, y, z), .0040, 14)
    for k, (y, z) in enumerate(DOWEL2):
        cc(f"df{k}", (-.3500, y, z), (-.3260, y, z), .0050, 16)
    cc("rod5", (-.3500, *ROD5), (-.3000, *ROD5), .0078, 24)
    for k, (y, z) in enumerate(RODS[:2]):
        cc(f"rod{k}", (-.3300, y, z), (-.3000, y, z), .0078, 24)
    cc("rod2", (-.3500, Y_ROD, Z_ROD), (-.3000, Y_ROD, Z_ROD), .0084, 24)
    inr = [(0, ZM, .0400), (0, ZP, .0410), (*ROD5, .0140), (Y_ROD, Z_ROD, .0120)] + [(y, z, .0140) for y, z in RODS[:2]]
    cut += pockets("ghcut_p", OUT2, [(y, z, .0110) for y, z in JOINT2 + DOWEL2], inr, S, (-.3230, -.3200), (60, 90, 118, 150, 185, 212, 240, 262, 285, 310, 335, 5, 30), -.3500, -.3205)
    cc("lev", (X_LEVER, -.0220, -.0982), (X_LEVER, -.0220, -.0700), .0098, 30)
    cc("way12", (-.3050, *RODS[1]), (-.1450, *RODS[1]), .0146, 30)                                            # room for the fork on the rod next to the wall
    T.cast("gearhousing", P, a, ALU, voxel=.0015, it=4, cut=cut)
    ga = lambda y, z, r: lib.circle2d(y, ZD + z, r, 18)                                                       # noqa: E731
    lib.prism("gh_gasket21", YZ(lib.fillet2d(OUT, .004, 3)), "YZ", XD + XF - .0001, XD + XF + .0002, holes=[ga(y, z, .0048) for y, z in JOINT + DOWEL] + [YZ(lib.fillet2d([tuple(q) for q in shrink(OUT, .0170)], .004, 3))], mat="gasket", asm=a)
    for k, (y, z) in enumerate(DOWEL2):
        lib.cyl(f"gh_dowel{k}", C(-.3265, y, z), C(-.3425, y, z), .0050, seg=20, edge=.0006, mat="steel_brushed", asm=a)
    for k, (y, z) in enumerate(JOINT2):
        T.thread(f"gh_stud{k}", C(-.3180, y, z), C(-.3590, y, z), .0038, a, "zinc_yellow")
    for k, (y, z) in enumerate(JOINT):
        r = k in REAR_NUTS
        T.nut(f"gh_nut{k}", C(-.1170 if r else -.1480, y, z), (1 if r else -1, 0, 0), .0130, a, "zinc_yellow", h=.0065, bore=.0040, washer=.0074)
        if r:                                                                                                # 302-05/4
            T.thread(f"gh_stud4{k}", C(-.1560, y, z), C(-.1060, y, z), .0038, a, "zinc_yellow")
    for k, (x, y) in enumerate(SHIFT_STUDS):
        T.thread(f"gh_sstud{k}", C(x, y, -.0960), C(x, y, -.1330), .0038, a, "zinc_yellow")
    T.allen("gh_plug", C(FILL[0], -.0834, FILL[1]), (0, -1, 0), .0145, a, "steel", h=.0075, L=.0120)
    f = lambda x, y, h: tuple(S.pt(-.2430 + x, S.at_z(-.2430 + x, .0920 + y, -1), h))                        # noqa: E731
    printed("gh_no", f, "915 301 102 0R", .0062, .0005, ALU, a)


def shrink(P, d, c=(.0080, .0050)):
    out = []
    for p in P:
        v = np.array(p) - np.array(c)
        r = float(np.hypot(*v))
        out.append(tuple(np.array(c) + v * (r - d) / r))
    return out


# --------------------------------------------------------------------------------------------------- front cover 302-05/22A
def front_cover():
    """302-05/22A in the shape of 1982 [F: sale photos from the front and from below]. Length from the joint: dome 80, hub 91 (the cross tube of the body passes 4 in front of it), neck 184 [F, camera fit]."""
    a = T_asm("front_cover", "Front transmission cover", groot(), None, (-1, 0, 0))
    P, cut = [], []
    cy = lambda n, p, q, r, seg=28: P.append(lib.cyl("fc_" + n, C(*p), C(*q), r, seg=seg))                        # noqa: E731
    cc = lambda n, p, q, r, seg=40: cut.append(lib.cyl("fcut_" + n, C(*p), C(*q), r, seg=seg))                    # noqa: E731
    base = [(.0693, .0850), (.0384, .1130), (0, .1230), (-.0390, .1190), (-.0700, .0980), (-.0890, .0680), (-.0900, .0260), (-.0780, -.0240), (-.0500, -.0680), (-.0170, -.1010), (.0300, -.1090), (.0750, -.0950), (.0960, -.0400), (.0930, .0150), (.0860, .0600)]
    mid = [(.0680, .0790), (.0360, .1000), (0, .1050), (-.0360, .1030), (-.0640, .0880), (-.0840, .0620), (-.0850, .0260), (-.0700, -.0230), (-.0450, -.0600), (-.0170, -.0850), (.0280, -.0900), (.0660, -.0780), (.0840, -.0380), (.0860, .0150), (.0800, .0560)]
    far = [(.0590, .0700), (.0330, .0840), (0, .0890), (-.0340, .0890), (-.0620, .0780), (-.0810, .0560), (-.0810, .0200), (-.0630, -.0200), (-.0400, -.0500), (-.0150, -.0680), (.0230, -.0700), (.0550, -.0600), (.0730, -.0320), (.0750, .0110), (.0690, .0470)]
    S = Skin([(-.4040, far), (-.3850, mid), (-.3640, [tuple(np.array(p) * .45 + np.array(q) * .55) for p, q in zip(base, mid)]), (-.3320, base)], c=(.0050, .0150), soft=4)
    P.append(S.body("fc_shell", [(x, o) for x, o in ((-.4110, -.0100), (-.4095, -.0040), (-.4060, 0), (-.3950, 0), (-.3850, 0), (-.3740, 0), (-.3600, 0), (-.3450, 0), (-.3320, 0))]))
    P.append(lib.prism("fc_fl", YZ(lib.fillet2d(OUT2, .004, 3)), "YZ", XD - .3455, XD + XN + .003))
    ears(P, "fc_ear", JOINT2 + DOWEL2, .0105, -.3480, XN)
    dome = lambda n, y, z, r, x0, x1, e=.008: P.append(lib.lathe("fc_" + n, [(0, -x1), (r, -x1), (r, -x0 - e), (r - e * .3, -x0 - e * .3), (r - e, -x0), (0, -x0)], origin=C(0, y, z), axis=(-1, 0, 0), seg=72))      # noqa: E731
    dome("dome", 0, ZP, .0570, -.4150, -.3600, .006)                                                         # sliding gear of 5th and reverse
    dome("disc", *IDLER, .0385, -.4165, -.3600, .004)                                                         # seat of the reverse idler, its shaft shows in the hub
    dome("hub", *IDLER, .0145, -.4265, -.4000, .003)
    cc("hub", (-.4600, *IDLER), (-.4000, *IDLER), .0078, 32)
    P.append(lib.prism("fc_hubrib", [(XD + x, y) for x, y in ((-.4250, -.0500), (-.4250, -.0600), (-.4100, -.0870), (-.3800, -.0870), (-.3800, -.0500))], "XY", ZD + IDLER[1] - .0025, ZD + IDLER[1] + .0025))
    P.append(lib.box("fc_hubline", XD - .4180, XD - .4100, -.0350, .0080, ZD + IDLER[1] + .0030, ZD + IDLER[1] + .0056))
    # flat kidney with a scalloped edge, right: a deep heart-shaped pocket and a slot at its lower end [F]
    kid = [(.0010, .0960), (.0180, .1010), (.0290, .0960), (.0420, .0985), (.0530, .0900), (.0580, .0790), (.0700, .0745), (.0760, .0640), (.0770, .0530), (.0865, .0440), (.0880, .0320), (.0780, .0235), (.0650, .0290), (.0560, .0410), (.0400, .0520), (.0210, .0590), (.0060, .0680)]
    P.append(lib.prism("fc_kid", YZ(lib.fillet2d(kid, .0070, 6)), "YZ", XD - .4195, XD - .3700))
    cut.append(lib.prism("fcut_kid", YZ(lib.fillet2d([(.0190, .0900), (.0330, .0920), (.0440, .0850), (.0500, .0730), (.0610, .0680), (.0600, .0610), (.0460, .0620), (.0330, .0660), (.0220, .0760)], .0038, 4)), "YZ", XD - .4300, XD - .4060))
    cut.append(lib.prism("fcut_kid2", YZ(lib.fillet2d([(.0680, .0405), (.0800, .0385), (.0800, .0310), (.0680, .0330)], .0030, 3)), "YZ", XD - .4300, XD - .4085))
    # bean with two lobes from the shift rod's neck up over the dome, ruler on the dome
    P.append(T.spine("fc_bean", [(C(-.4060, .0060, .0060), .0110, .0130), (C(-.4090, .0050, -.0030), .0165, .0155), (C(-.4150, .0030, -.0210), .0185, .0160), (C(-.4300, .0060, -.0520), .0220, .0185), (C(-.4450, Y_ROD, Z_ROD), .0230, .0200)], up=(-1, 0, 0), n=2.4))
    P.append(T.spine("fc_bean2", [(C(-.4060, -.0290, -.0110), .0100, .0110), (C(-.4080, -.0220, -.0150), .0150, .0145), (C(-.4130, -.0100, -.0270), .0180, .0150), (C(-.4240, .0010, -.0450), .0180, .0160)], up=(-1, 0, 0), n=2.4))
    P.append(lib.box("fc_bar", XD - .4168, XD - .4100, .0290, .0340, ZD - .0300, ZD + .0060))
    # lower box: the rod's neck, bores of the switch and of the stop, rails with the carrier's studs
    P.append(lib.loft("fc_box", [[C(x, y0, z0), C(x, y1, z0), C(x, y1, z1b), C(x, y0, z1)] for x, y0, y1, z0, z1, z1b in ((-.4690, -.0240, .0620, -.1230, -.0960, -.0900), (-.4620, -.0330, .0700, -.1270, -.0760, -.0660), (-.4300, -.0400, .0770, -.1290, -.0500, -.0440), (-.4050, -.0480, .0830, -.1290, -.0360, -.0320), (-.3640, -.0600, .0920, -.1290, -.0270, -.0240), (-.3400, -.0600, .0930, -.1200, -.0240, -.0220))]))
    for n, Q in (("0", [(-.4690, .0010), (-.4690, -.0300), (-.4400, -.0400), (-.3960, -.0430), (-.3800, -.0420), (-.3800, -.0080)]), ("1", [(-.4690, .0480), (-.4690, .0760), (-.4400, .0820), (-.3960, .0920), (-.3800, .0930), (-.3800, .0560)])):
        P.append(lib.prism("fc_rail" + n, [(XD + x, y) for x, y in Q], "XY", ZD + Z_NOSE - .0030, ZD - .1000))
    cy("neck", (-.5190, Y_ROD, Z_ROD), (-.4400, Y_ROD, Z_ROD), .0195, 40)
    P.append(lib.lathe("fc_neckfoot", [(0, .4400), (.0290, .4400), (.0270, .4640), (.0220, .4720), (.0195, .4780), (0, .4780)], origin=C(0, Y_ROD, Z_ROD), axis=(-1, 0, 0), seg=48))
    cy("sw", (-.4900, .0490, -.0720), (-.4300, .0490, -.0720), .0145, 30)
    cy("tube", (-.4590, .0830, -.0740), (-.3400, .0830, -.0740), .0125, 30)                                     # open tube beside the box
    cy("pad", (-.4880, .0330, -.0960), (-.4600, .0330, -.0960), .0115, 26)
    cc("neck", (-.5300, Y_ROD, Z_ROD), (-.3000, Y_ROD, Z_ROD), .0080, 28)
    cc("neck2", (-.5300, Y_ROD, Z_ROD), (-.5110, Y_ROD, Z_ROD), .0145, 36)
    cc("sw", (-.5000, .0490, -.0720), (-.3700, .0490, -.0720), .0070, 24)
    cc("tube", (-.4700, .0830, -.0740), (-.4400, .0830, -.0740), .0068, 24)
    cut.append(lib.box("fcut_rail", XD - .5000, XD - .3560, -.0900, .1200, ZD - .1700, ZD + Z_NOSE))
    cut.append(lib.prism("fcut_rec", lib.fillet2d([(XD - .4660, .0020), (XD - .4660, .0470), (XD - .3630, .0540), (XD - .3630, -.0070)], .003, 3), "XY", ZD - .1500, ZD - .1225))      # sunk plate between the rails
    cut.append(lib.prism("fcut_ch", [(.0810, ZD + Z_NOSE - .0012), (.1150, ZD + Z_NOSE + .0340), (.1150, ZD - .1600), (.0810, ZD - .1600)], "YZ", XD - .4800, XD - .3400))          # corner of the right rail clears the rising arm of the carrier
    cut.append(lib.box("fcut_nuts", XD - .3660, XD - .3470, -.0190, .0300, ZD - .1500, ZD - .1080, bevel=.0040))               # hollow over the two nuts at the bottom
    for k, Q in enumerate(([(-.4460, -.0040), (-.4460, -.0300), (-.4240, -.0360), (-.4240, -.0100)], [(-.4000, -.0130), (-.4000, -.0380), (-.3850, -.0370), (-.3850, -.0130)], [(-.4460, .0530), (-.4460, .0750), (-.4240, .0800), (-.4240, .0580)], [(-.4000, .0610), (-.4000, .0870), (-.3850, .0870), (-.3850, .0610)])):      # pockets of the rails
        cut.append(lib.prism(f"fcut_pk{k}", lib.fillet2d([(XD + x, y) for x, y in Q], .003, 3), "XY", ZD - .1505, ZD - .1160))
    for k, (x, y) in enumerate(NOSE_STUDS):
        cc(f"ns{k}", (x, y, -.1500), (x, y, -.1090), .0040, 14)
    # room for the gears
    cut.append(lib.loft("fcut_room", [S.ring(x, -.0055 - o) for x, o in ((-.4010, .0120), (-.3970, .0030), (-.3850, 0), (-.3640, 0), (-.3500, 0), (-.3300, 0))]))
    cut.append(lib.lathe("fcut_dome", [(0, .3300), (.0495, .3300), (.0495, .4060), (.0440, .4110), (0, .4110)], origin=C(0, 0, ZP), axis=(-1, 0, 0), seg=64))
    cut.append(lib.lathe("fcut_disc", [(0, .3310), (.0345, .3310), (.0345, .4130), (0, .4130)], origin=C(0, *IDLER), axis=(-1, 0, 0), seg=64))
    cc("gear5", (-.3575, 0, ZM), (-.3270, 0, ZM), .0470, 64)
    cc("rod5", (-.3985, *ROD5), (-.3000, *ROD5), .0078, 24)
    cut.append(lib.box("fcut_f", XD + XN, XD - .3000, -.2000, .2000, ZD - .2000, ZD + .2000))
    cut.append(lib.box("fcut_sump", XD - .4280, XD - .3700, -.0280, .0660, ZD - .1130, ZD - .0560))
    for k, (y, z) in enumerate(JOINT2):
        cc(f"j{k}", (-.3700, y, z), (-.3300, y, z), .0045, 14)
        cc(f"jf{k}", (-.3850 if k not in (5, 6, 7) else -.3660, y, z), (-.3470, y, z), .0098, 24)
    for k in (3, 4):                                                                        # way out for the clip and the bracket under these nuts
        cut.append(lib.box(f"fcut_br{k}", XD - .3700, XD - .3470, JOINT2[k][0] - .0400, JOINT2[k][0], ZD + JOINT2[k][1] - .0096, ZD + JOINT2[k][1] + .0096))
    for k, (y, z) in enumerate(DOWEL2):
        cc(f"d{k}", (-.3435, y, z), (-.3300, y, z), .0051, 16)
    cc("way5", (-.4000, .0630, -.0600), (-.3560, .0630, -.0600), .0200, 40)                                  # room for the fork of 5th and reverse
    T.cast("frontcover", P, a, ALU, voxel=.0016, it=4, cut=cut)
    ga = lambda y, z, r: lib.circle2d(y, ZD + z, r, 18)                                                       # noqa: E731
    lib.prism("fc_gasket35", YZ(lib.fillet2d(OUT2, .004, 3)), "YZ", XD + XN - .0002, XD + XN + .0001, holes=[ga(y, z, .0048) for y, z in JOINT2 + DOWEL2] + [YZ(lib.fillet2d(shrink(OUT2, .0230), .004, 3))], mat="gasket", asm=a)
    for k, (y, z) in enumerate(JOINT2):
        T.nut(f"fc_nut{k}", C(-.3470 - LIFT2.get(k, 0), y, z), (-1, 0, 0), .0130, a, "zinc_yellow", h=.0065, bore=.0040, washer=.0074)
    for k, (x, y) in enumerate(NOSE_STUDS):
        T.thread(f"fc_stud{k}", C(x, y, -.1100), C(x, y, Z_NOSE - .0200), .0038, a, "zinc_yellow")
    lib.lathe("fc_seal26", [(.0074, 0), (.0143, 0), (.0143, .0070), (.0110, .0070), (.0074, .0050)], origin=C(-.5112, Y_ROD, Z_ROD), axis=(-1, 0, 0), seg=40, closed=True, mat="guide_black", asm=a)
    lib.lathe("fc_stop25", [(0, 0), (.0060, 0), (.0060, .0080), (.0120, .0080), (.0110, .0140), (0, .0140)], origin=C(-.4515, .0830, -.0740), axis=(-1, 0, 0), seg=32, mat="rubber", asm=a)
    for k, w in enumerate(("915 301 301 6R", "915 301 316 0R")):
        printed(f"fc_no{k}", lambda x, y, h: C(-.4152 - h, .0060 - x, .0290 - .0085 * k + y), w, .0050, .0005, ALU, a)
    # 43 back-up light switch with its pin and boot, 40 ground strap with washers 41, 37 clip
    b = T_asm("backup_switch", "Back-up light switch", a, None, (-1, 0, 0))
    lib.cyl("bs_pin", C(-.3895, .0490, -.0720), C(-.4300, .0490, -.0720), .0029, seg=16, mat="steel_brushed", asm=b)
    lib.lathe("bs_body", [(0, 0), (.0068, 0), (.0068, .0560), (.0160, .0560), (.0160, .0640), (.0130, .0650), (.0130, .0800), (.0070, .0820), (0, .0820)], origin=C(-.4340, .0490, -.0720), axis=(-1, 0, 0), seg=6 * 8, mat="zinc", asm=b)
    lib.lathe("bs_boot", [(.0105, .0005), (.0168, .0005), (.0168, .0120), (.0150, .0140), (.0150, .0200), (.0165, .0220), (.0130, .0260), (.0080, .0400), (.0055, .0460), (0, .0460), (0, .0200), (.0105, .0190)], origin=C(-.5000, .0490, -.0720), axis=(-1, 0, 0), seg=40, mat="rubber", asm=b)


# --------------------------------------------------------------------------------------------------- shift cover 304-00/5
def shift_cover():
    a = T_asm("shift_cover", "Shift cover", groot(), None, (0, 0, -1))
    P, cut = [], []
    out = lib.fillet2d(SHIFT_OUT, .007, 5)
    z = Z_SHIFT
    P.append(lib.prism("sc_plate", [(XD + x, y) for x, y in out], "XY", ZD + z - .0060, ZD + z + .003))
    for k, (x, y) in enumerate(SHIFT_STUDS):
        P.append(lib.cyl(f"sc_lobe{k}", C(x, y, z - .0070), C(x, y, z + .003), .0092, seg=28))
    c = (-.1968, .0545)                                                                                      # raised ring, ribs to the corners, three round bosses on the ring [F]
    P.append(lib.ring("sc_ring", C(*c, z - .0095), C(*c, z - .0040), .0245, .0195, seg=56))
    P.append(lib.cyl("sc_dome", C(*c, z - .0078), C(*c, z - .0040), .0200, seg=48))
    for k, (x, y) in enumerate(((-.2300, .0270), (-.2310, .0960), (-.1720, .0420), (-.1710, .0960), (-.1965, .0110), (-.2380, .0640))):
        d = Vector((x - c[0], y - c[1], 0))
        n = Vector((-d.y, d.x, 0)).normalized() * .0018
        p0, p1 = Vector(C(*c, z - .0040)) + d.normalized() * .0215, Vector(C(x, y, z - .0040))
        P.append(lib.loft(f"sc_rib{k}", [[tuple(p - n), tuple(p + n), tuple(p + n * .8 + Vector((0, 0, -h))), tuple(p - n * .8 + Vector((0, 0, -h)))] for p, h in ((p0, .0055), (p1, .0045))]))
    P.append(lib.box("sc_ribb", XD - .2220, XD - .1740, .0975, .1010, ZD + z - .0090, ZD + z - .0040))
    for k, (x, y) in enumerate(GUIDE6):
        P.append(lib.cyl(f"sc_b{k}", C(x, y, z - .0040), C(x, y, z - .0100), .0068, seg=26))
        P.append(lib.sphere(f"sc_bs{k}", C(x, y, z - .0100), .0068, seg=26, rings=14))
        cut.append(lib.cyl(f"scut_g{k}", C(x, y, z - .0080), C(x, y, z + .0100), .0030, seg=14))
    cut.append(lib.box("scut_top", XD - .2600, XD - .1200, -.0300, .1300, ZD + z - .0002, ZD - .0900))
    for k, (x, y) in enumerate(SHIFT_STUDS):
        cut.append(lib.cyl(f"scut_{k}", C(x, y, -.1400), C(x, y, -.1000), .0045, seg=16))
        cut.append(lib.cyl(f"scutf_{k}", C(x, y, -.1400), C(x, y, z - .0068), .0092, seg=24))
    T.cast("shiftcover", P, a, "cyl_alu", voxel=.0012, it=4, cut=cut)
    ga = lib.fillet2d(shrink(SHIFT_OUT, -.0010, (-.1980, .0580)), .008, 5)
    lib.prism("sc_gasket9", [(XD + x, y) for x, y in ga], "XY", ZD + z - .0002, ZD + z + .0001, holes=[lib.circle2d(XD + x, y, .0048, 18) for x, y in SHIFT_STUDS] + [[(XD + x, y) for x, y in lib.fillet2d(SHIFT_WIN, .008, 5)]], mat="gasket", asm=a)
    for k, (x, y) in enumerate(SHIFT_STUDS):
        T.nut(f"sc_nut{k}", C(x, y, z - .0068), (0, 0, -1), .0130, a, "steel_dark", h=.0065, bore=.0040, washer=.0074)
    # guide 6 on three studs inside the cover: foot, wall, two horns [S 304-00/6]
    b = T_asm("shift_guide", "Shift gate guide", a, None, (0, 0, 1))
    foot = lib.fillet2d([(-.2250, .0560), (-.2235, .0670), (-.1705, .0670), (-.1690, .0560), (-.1890, .0275), (-.2040, .0275)], .005, 4)
    ob = lib.prism("sg_foot", [(XD + x, y) for x, y in foot], "XY", ZD + z, ZD + z + .0050, holes=[lib.circle2d(XD + x, y, .0033, 18) for x, y in GUIDE6], mat=RAW, asm=b, bevel=.0006)
    lib.loft("sg_wall", [[C(x0, y0, zz), C(x1, y0, zz), C(x1, y1, zz), C(x0, y1, zz)] for zz, x0, x1, y0, y1 in ((z + .0045, -.2110, -.1830, .0480, .0540), (z + .0200, -.2100, -.1840, .0490, .0535))], mat=RAW, asm=b, bevel=.0010)
    for k, x in enumerate((-.2070, -.1870)):
        lib.loft(f"sg_horn{k}", [[C(x - w, y - .0022, zz), C(x + w, y - .0022, zz), C(x + w, y + .0022, zz), C(x - w, y + .0022, zz)] for zz, y, w in ((z + .0190, .0512, .0032), (z + .0290, .0500, .0030), (z + .0350, .0480, .0026))], mat=RAW, asm=b, bevel=.0008)
    for k, (x, y) in enumerate(GUIDE6):
        T.thread(f"sg_stud{k}", C(x, y, z - .0075), C(x, y, z + .0125), .0028, b, "zinc")
        T.nut(f"sg_nut{k}", C(x, y, z + .0050), (0, 0, 1), .0100, b, "zinc", h=.0050, bore=.0030, washer=.0055)


def build():
    case()
    side_cover()
    housing()
    front_cover()
    shift_cover()
