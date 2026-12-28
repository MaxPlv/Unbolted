"""Porsche 911 SC (1983, USA), engine 930/16: cylinder heads, valve gear, camshaft housings, timing chains and their housings.

Catalogue sections 103-00, 103-05, 103-10, 103-15. Local frame of a bank: x along the car, u = |y|, w = height above the crankshaft.
"""
import math

import bmesh
import numpy as np
from mathutils import Vector

from carkit import lib
from . import kit as T
from .engine_case import SIDES, STUD, half_shell, T_asm, root, oval, gear, CHEST_STUDS, RAIL, Y_CHEST, DIST, chest_window, chest_outline
from .spec import Z_CRANK as ZC, CYL_X, Y_TDC, Y_HEADTOP as YH, CAM, Z_INTER, X_CHAIN, X_CHEST, X_CASE_R

FIRE = {1: 0, 6: 1, 2: 2, 4: 3, 3: 4, 5: 5}                 # [P] 1-6-2-4-3-5
IN = dict(a=27.0, seat=(.2235, .0250), r=.0245, L=.1101, stem=.0045, w=1)        # [P] angles, sizes; seats on the chamber's sphere
EX = dict(a=31.0, seat=(.2206, -.0290), r=.02075, L=.1084, stem=.0045, w=-1)
CAM_W = (CAM[0], CAM[1] - ZC)                               # camshaft in (u, w)
SHAFT = {1: (.3296, .0416), -1: (.3250, -.0557)}            # rocker shafts [D: factory cross-section]
CB, CL = .0155, .0080                                       # base radius and lift of the cams: they have to pass through journals of 47
CONTACT = {1: 35.0, -1: -37.0}                              # where the rockers' pads touch the cam, degrees above the horizontal [D]
PLUG = ((.0220, .2225, -.0010), (.0540, .3650, .0530))      # spark plug: dx towards the free side, u, w [S: gasket 103-05/18; F: injectors stand 50-57 from the plugs; +-5]
EXS = (.0235, .0275)                                        # studs of the exhaust ports stand diagonally, 72 apart, the same way on both banks [S 202-00/26, 31; F BaT-165 No 301]
# studs of the camshaft housing (dx towards the plug, w): three stand 30 from the camshaft's axis between the valves [D], the plug's well takes the place of the fourth [E]
CAM_ST = ((-.0180, .0229), (.0425, .0610), (-.0110, -.0371), (.0190, -.0371))
W_IN, W_EX = .1076, -.0835                                  # faces of the intake and exhaust ports [D]
SPR = .0665                                                 # spring seat, from the valve's face
L_CH = 98 * .009525                                         # [K] chain


class Bank:
    def __init__(b, sd):
        b.sd, b.s = sd, (-1 if sd == "L" else 1)
        b.name = "left" if sd == "L" else "right"
        b.d = 1 if sd == "L" else -1                        # side of the plug: rear on the left bank, front on the right one
        b.x = CYL_X[sd]
        b.x1 = X_CHEST[sd][0] - .0040                       # chain end of the camshaft housing: thrust plate, shim and flange need 26 to the chain plane
        b.x0 = min(b.x) - .0780                               # [F: FIA photos; +-15; S: 380 long]
        b.xc = X_CHAIN[sd]

    def __call__(b, x, u, w):
        return (x, b.s * u, ZC + w)

    def v(b, u, w):
        return Vector((0, b.s * u, w))

    def yz(b, pts):
        return [(b.s * u, ZC + w) for u, w in pts]


def lift(n, k):
    """Cam angle between the lobe and the rocker's pad, and the cam lift, for the drawn position (cylinder 1 fires)."""
    phase = (-120 * FIRE[n]) % 720
    peak = 470 if k["w"] > 0 else 250
    d = ((peak - phase) + 360) % 720 - 360
    d /= 2
    return d, CL * math.cos(math.radians(90 * d / 58)) ** 2 if abs(d) < 58 else 0.0


def ex_flange(x, y, r=.0275, e=.0105, n=9):
    """Outline of an exhaust port's flange: a round middle and two ears on the diagonal of the studs."""
    a = math.atan2(EXS[1], EXS[0])
    h = math.hypot(*EXS)
    P = []
    t = math.acos((r - e) / h)                              # the tangents from the middle to the ears
    for c, rr, a0, a1 in ((h, e, -t, t), (0, r, t, math.pi - t), (-h, e, math.pi - t, math.pi + t), (0, r, math.pi + t, 2 * math.pi - t)):
        P += [(c + rr * math.cos(q), rr * math.sin(q)) for q in np.linspace(a0, a1, n)]
    return [(x + u * math.cos(a) - v * math.sin(a), y + u * math.sin(a) + v * math.cos(a)) for u, v in P]


# --------------------------------------------------------------------------------------------------- cylinder head
def head(b, k, e):
    x, n, d = b.x[k], k + 1 + (3 if b.sd == "R" else 0), b.d
    a = T_asm(f"head_{n}", f"Cylinder head {n}", e, {"Valves": "49 / 41.5 mm"}, (0, b.s, 0))
    q = lambda nm: f"h{n}_{nm}"                                                                           # noqa: E731
    ex = (1, 0, 0)
    ey, nn = (0, 0, 1), (0, b.s, 0)
    y0 = Y_TDC + .0003
    P = [T.pl(q("deck"), lib.rect2d(-.0578, .0578, -.0680, .0670, .010), b(x, y0, 0), ex, ey, 0, .0170, n=nn)]
    top = lib.fillet2d([(-.0572, -.0660), (-.0350, -.0930), (.0350, -.0930), (.0572, -.0660), (.0572, .0640), (.0360, .0820), (-.0360, .0820), (-.0572, .0640)], .006)
    P.append(T.pl(q("top"), top, b(x, YH - .0090, 0), ex, ey, 0, .0090, n=nn))
    for v in (IN, EX):                                      # walls of the spring wells
        S, o = valve_axis(b, x, v)
        P.append(lib.cyl(q(f"wb{v['w']}"), S + o * .0420, S + o * .0800, .0225, seg=32))
    P.append(lib.cyl(q("core"), b(x, .2120, 0), b(x, YH - .003, 0), .0455, seg=48))
    P.append(lib.tube(q("in"), [b(x, .2300, .0180), b(x, .2420, .0420), b(x, .2440, W_IN - .0010)], .0245, seg=30, fillet=.02))
    P.append(lib.tube(q("ex"), [b(x, .2280, -.0230), b(x, .2420, -.0450), b(x, .2440, W_EX + .0020)], .0225, seg=30, fillet=.02))
    P.append(lib.prism(q("inf"), [(x + u, b.s * v) for u, v in lib.fillet2d([(-.0430, .2320), (-.0240, .2170), (.0240, .2170), (.0430, .2320), (.0430, .2560), (.0240, .2710), (-.0240, .2710), (-.0430, .2560)], .008)], "XY", ZC + W_IN - .0090, ZC + W_IN))
    P.append(lib.prism(q("exf"), ex_flange(x, b.s * .2440), "XY", ZC + W_EX, ZC + W_EX + .0090))
    for i in (-1, 1):
        for j in (-1, 1):
            P.append(lib.cyl(q(f"sb{i}{j}"), b(x + i * STUD, .2150, j * STUD), b(x + i * STUD, YH - .002, j * STUD), .0125, seg=20))
    A, B = Vector(b(x + d * PLUG[0][0], *PLUG[0][1:])), Vector(b(x + d * PLUG[1][0], *PLUG[1][1:]))
    ax = (B - A).normalized()
    P.append(lib.cyl(q("plug"), A, A + ax * .0660, .0165, seg=26))
    cut = []
    cc = lambda nm, p0, p1, r, sg=32: cut.append(lib.cyl("cut" + q(nm), p0, p1, r, seg=sg))              # noqa: E731
    cut.append(lib.sphere("cut" + q("ch"), b(x, .1745, 0), .0550, seg=64, rings=40))
    cut.append(lib.tube("cut" + q("in"), [b(x, .2250, .0240), b(x, .2420, .0440), b(x, .2440, W_IN + .0030)], .0195, seg=30, fillet=.02))
    cut.append(lib.tube("cut" + q("ex"), [b(x, .2220, -.0280), b(x, .2420, -.0460), b(x, .2440, W_EX - .0030)], .0175, seg=30, fillet=.02))
    cut.append(lib.box("cut" + q("face"), x - .08, x + .08, *sorted((b.s * YH, b.s * (YH + .04))), ZC - .14, ZC + .14))
    for v in (IN, EX):
        S, o = valve_axis(b, x, v)
        cc(f"g{v['w']}", S + o * .0100, S + o * .1000, .0065, 24)
        cc(f"w{v['w']}", S + o * (SPR - .0040), S + o * .1100, .0185, 40)
        cc(f"s{v['w']}", S - o * .0100, S + o * .0050, v["r"] + .0014, 48)
    cc("p0", A - ax * .02, A + ax * .03, .0069, 24)
    cc("p1", A + ax * .0205, A + ax * .10, .0128, 30)
    for i in (-1, 1):
        for j in (-1, 1):
            cc(f"st{i}{j}", b(x + i * STUD, .19, j * STUD), b(x + i * STUD, .30, j * STUD), .0056, 18)
            cc(f"sn{i}{j}", b(x + i * STUD, .2560, j * STUD), b(x + i * STUD, .30, j * STUD), .0088, 24)
    cut.append(lib.prism("cut" + q("spot"), ex_flange(x, b.s * .2440, r=.0287, e=.0117), "XY", ZC + W_EX - .0300, ZC + W_EX - .0002))          # spot face of the exhaust flange
    T.cast(f"head{n}_body", P, a, "cyl_alu", voxel=.0019, it=5, cut=cut)
    # cooling fins: two halves, the ports pass between them
    for i in range(10):
        u0 = Y_TDC + .0215 + i * .0052
        for m in (-1, 1):
            arc = [(m * .0380 * math.cos(t), .0380 * math.sin(t)) for t in np.linspace(math.radians(50), math.radians(-52), 16)]
            pts = [(m * .0245, .0640), (m * .0575, .0640), (m * .0575, -.0670), (m * .0235, -.0670)] + arc[::-1]
            fin = T.pl(f"head{n}_fin{i}{m}", pts, b(x, u0, 0), ex, ey, 0, .0018, n=nn, mat="cyl_alu", asm=a, bevel=0)
            if m == d and i > 2:                            # the plug's well passes the fins
                T.safe_cut(fin, [lib.cyl("cut" + q(f"fp{i}"), A + ax * .0150, A + ax * .0900, .0150, seg=30)], keep=.2)
    # 3, 4 seat rings; 2 guides
    for v, nm in ((IN, "in"), (EX, "ex")):
        S, o = valve_axis(b, x, v)
        r = v["r"]
        lib.lathe(f"head{n}_seat_{nm}", [(r - .0032, .0062), (r + .0013, .0062), (r + .0013, -.0010), (r + .0002, -.0010), (r + .0002, .0016), (r - .0032, .0050)], origin=S, axis=o, seg=48, closed=True, mat="steel", asm=a)
        lib.lathe(f"head{n}_guide_{nm}", [(.00455, .0190), (.0060, .0190), (.0066, .0230), (.0066, .0700), (.0060, .0701), (.00455, .0701)], origin=S, axis=o, seg=24, closed=True, mat="bronze", asm=a)
    # 5, 6 studs; 7 studs of the camshaft housing, 8 dowel
    for i in (-1, 1):
        T.thread(f"head{n}_stud_in{i}", b(x + i * .0340, .2440, W_IN - .0090), b(x + i * .0340, .2440, W_IN + .0190), .0040, a, "zinc")
        T.thread(f"head{n}_stud_ex{i}", (x + i * EXS[0], b.s * .2440 + i * EXS[1], ZC + W_EX + .0090), (x + i * EXS[0], b.s * .2440 + i * EXS[1], ZC + W_EX - .0200), .0040, a, "zinc")
    for i, (dx, w) in enumerate(CAM_ST):
        T.thread(f"head{n}_stud_cam{i}", b(x + d * dx, YH - .010, w), b(x + d * dx, YH + .0230, w), .0040, a, "zinc")
    lib.cyl(f"head{n}_dowel", b(x - .0400, YH - .006, 0), b(x - .0400, YH + .0060, 0), .0040, seg=16, mat="steel", asm=a)
    # 16, 17 washers and barrel nuts of the head studs
    c = T_asm(f"head_nuts_{n}", f"Cylinder head nuts {n}", a, {"Thread": "M10, 4 per head"}, (0, b.s, 0))
    for i in (-1, 1):
        for j in (-1, 1):
            p = Vector(b(x + i * STUD, .2560, j * STUD))
            o = Vector(nn)
            lib.ring(f"head{n}_washer{i}{j}", p, p + o * .0020, .0084, .0054, seg=24, mat="zinc", asm=c)
            lib.lathe(f"head{n}_nut{i}{j}", [(.0050, .0020), (.0080, .0020), (.0080, .0190), (.0072, .0200), (.0050, .0200), (.0050, .0100)], origin=p, axis=o, seg=28, closed=True, mat="steel_dark", asm=c)
            lib.lathe(f"head{n}_nuthex{i}{j}", [(.0054, .0110), (.0074, .0110), (.0074, .0202), (.0054, .0202)], origin=p, axis=o, seg=6, closed=True, mat="steel_dark", asm=c, smooth=20)
    for v, nm, wd in ((IN, "in", "Intake"), (EX, "ex", "Exhaust")):
        valve(b, x, n, v, nm, wd, a)
    return a


def valve_axis(b, x, v):
    q = math.radians(v["a"])
    return Vector(b(x, *v["seat"])), Vector((0, b.s * math.cos(q), v["w"] * math.sin(q)))


def valve(b, x, n, v, nm, wd, head_a):
    a = T_asm(f"valve_{nm}_{n}", f"{wd} valve {n}", head_a, {"Diameter": "49 mm" if v is IN else "41.5 mm"}, (0, -b.s, 0))
    S, o = valve_axis(b, x, v)
    _, c = lift(n, v)
    h = 1.30 * c                                            # the valve opens inwards
    F = S - o * h
    r, L, st = v["r"], v["L"], v["stem"]
    lib.lathe(f"valve_{nm}{n}", [(0, .0012), (r * .80, .0008), (r * .84, 0), (r, 0), (r, .0014), (r - .0030, .0044), (.0105, .0090), (.0062, .0160), (st, .0260), (st, L - .0075), (st * .86, L - .0072), (st * .86, L - .0048), (st, L - .0045), (st, L - .0006), (st * .9, L), (0, L)],
              origin=F, axis=o, seg=48, mat="steel_brushed", asm=a)
    c0 = T_asm(f"springs_{nm}_{n}", f"{wd} valve springs {n}", a, None, (0, b.s, 0))
    lib.ring(f"springseat_{nm}{n}", S + o * (SPR - .0036), S + o * (SPR - .0004), .0180, .0075, seg=36, mat="zinc", asm=c0)              # 11, 12
    lib.lathe(f"stemseal_{nm}{n}", [(.0067, SPR + .0010), (.0078, SPR + .0010), (.0078, SPR + .0080), (.0062, SPR + .0110), (st, SPR + .0110), (st, SPR + .0040), (.0067, SPR + .0036)], origin=S, axis=o, seg=24, closed=True, mat="rubber", asm=c0)
    top = L - .0100 - h                                     # underside of the retainer
    lib.spring(f"spring_o_{nm}{n}", tuple(S + o * (SPR + .0012)), .0138, .0021, top - SPR - .0030, turns=4.6, axis=tuple(o), mat="steel", asm=c0)
    lib.spring(f"spring_i_{nm}{n}", tuple(S + o * (SPR + .0012)), .0092, .0014, top - SPR - .0010, turns=6, axis=tuple(o), mat="steel_dark", asm=c0)
    lib.lathe(f"retainer_{nm}{n}", [(.0062, -.0030), (.0078, -.0030), (.0080, .0010), (.0112, .0014), (.0112, .0028), (.0160, .0032), (.0160, .0062), (.0130, .0068), (.0085, .0068)], origin=S + o * top, axis=o, seg=40, closed=True, mat="steel_forged", asm=c0)
    lib.lathe(f"collets_{nm}{n}", [(st * 1.01, -.0030), (.0061, -.0030), (.0084, .0066), (st * 1.01, .0072)], origin=S + o * top, axis=o, seg=30, closed=True, mat="steel", asm=c0)


# --------------------------------------------------------------------------------------------------- camshaft housing, covers
UP = dict(lo=(.3701, .0075), hi=(.3200, .0962))             # sealing face of the upper cover, seen along the car [D]
LOW = dict(lo=(.3696, -.0253), hi=(.3088, -.1272))
SPLASH = (.3546, .0016)                                     # oil splash tube [D]
# lower cover: six nuts along the ridge, in turn lower and higher, five unevenly spaced ones along the lower edge; symmetrical to the middle cylinder, the same part on both banks [S 103-05/19; F: FIA photo D, BaT-165 No 293, 294, 301]
LOW_ST = ((-.1430, .0170), (-.0845, .0085), (-.0230, .0170), (.0350, .0085), (.0940, .0170), (.1430, .0085), (-.1310, .1015), (-.0820, .1015), (0, .1015), (.0820, .1015), (.1310, .1015))


def cov_studs(b, t):
    """Studs of a valve cover: (x, distance from the ridge). Upper cover: beside every plug one below, 36 away, and one above, 82 away [F: FIA photos C, D; heights D]."""
    if t == "u":
        return [(x + b.d * .0180, .0310) for x in b.x] + [(x - b.d * .0285, .0985) for x in b.x]
    return [(b.x[1] + b.d * dx, h) for dx, h in LOW_ST]


def face(b, F):
    """Frame of a cover's sealing face: origin at the ridge, y direction away from the ridge, outward normal."""
    lo, hi = Vector(F["lo"]), Vector(F["hi"])
    L = (hi - lo).length
    e = (hi - lo) / L
    n = Vector((abs(e.y), -e.x * (1 if e.y > 0 else -1)))
    if n.x < 0:
        n = -n
    return b(0, *lo), tuple(b.v(e.x, e.y)), tuple(b.v(n.x, n.y)), L


def plug_x(b):
    return [x + b.d * PLUG[1][0] for x in b.x]


RETW, UNION_U = -.1090, .3180                               # oil return tubes at the housing [D: factory cross-section]; union of the cam's oil line [S 103-05/27]


def ret_x(b):
    return [(b.x[k] + b.x[k + 1]) / 2 for k in (0, 1)]


def return_tubes(b, e):
    """101-05/16, 17: oil return tubes in two halves with a circlip, sealed at both ends."""
    sd = b.sd
    for k, x in enumerate(ret_x(b)):
        a = T_asm(f"oil_return_{sd}{k + 1}", f"Oil return tube, {b.name}", e, {"Type": "two-piece"}, (0, 0, -1))
        A, B = Vector(b(x, .1060, -.1115)), Vector(b(x, .3080, RETW))
        o = (B - A).normalized()
        L = (B - A).length
        lib.lathe(f"oilret_{sd}{k}_in", [(.0150, 0), (.0160, 0), (.0160, .0060), (.0148, .0062), (.0148, .0090), (.0165, .0092), (.0165, .1120), (.0158, .1120), (.0140, .0100)], origin=A, axis=o, seg=40, closed=True, mat="zinc", asm=a)
        lib.lathe(f"oilret_{sd}{k}_out", [(.0145, .0900), (.0157, .0900), (.0157, .1125), (.0175, .1130), (.0175, .1180), (.0165, .1190), (.0165, L - .0092), (.0148, L - .0090), (.0148, L - .0062), (.0160, L - .0060), (.0160, L), (.0150, L), (.0145, .1130)], origin=A, axis=o, seg=40, closed=True, mat="zinc", asm=a)
        T.clip_ring(f"oilret_{sd}{k}_clip", A + o * .1100, tuple(o), .0166, a, mat="steel", w=.0012)
        for m in (.0076, L - .0076):
            lib.lathe(f"oilret_{sd}{k}_seal{m:.2f}", [(.0151 + .0012 + .0012 * math.cos(t), .0012 * math.sin(t)) for t in np.linspace(0, 2 * math.pi, 9)[:-1]], origin=A + o * m, axis=o, seg=36, closed=True, mat="rubber", asm=a)


def cam_housing(b, e):
    """103-05/13: the factory cross-section extruded along the car, three wet rocker chambers and three dry wells of the spark plugs cut into it."""
    s, sd, d = b.s, b.sd, b.d
    a = T_asm(f"cam_housing_{sd}", f"Camshaft housing, {b.name}", e, {"Material": "aluminium"}, (0, s, 0))
    q = lambda nm: f"ch{sd}_{nm}"                                                                         # noqa: E731
    sec = [(YH + .0003, -.1285), (YH + .0003, .0953), (.3128, .0953), (.3200, .0962), (.3701, .0075), (.3720, .0030), (.3720, -.0210), (.3696, -.0253), (.3088, -.1272), (.3045, -.1245), (.3030, -.1185), (.3000, -.1185), (.3000, -.1285)]      # [D]
    body = lib.prism(q("body"), b.yz(sec), "YZ", b.x0, b.x1)
    cut = []
    ext = lambda nm, pts, x0, x1: cut.append(lib.prism("cut" + q(nm), b.yz(pts), "YZ", *sorted((x0, x1))))                                       # noqa: E731
    for k, x in enumerate(b.x):
        X = lambda dx: x + d * dx                                                                         # noqa: E731, B023
        # intake rocker: a hook, wide at the spring, narrow at the camshaft [gasket 18; D]
        ext(f"iu{k}", [(.2700, .0316), (.2700, .0850), (.2900, .0850), (.3268, .0850), (.3700, .1090), (.4200, .1090), (.4200, .0316)], X(-.0270), X(.0100))
        ext(f"iun{k}", [(.3120, .0110), (.3120, .0360), (.4200, .0500), (.4140, .0470), (.3640, .0188), (.3560, .0110)], X(-.0160), X(.0100))
        ext(f"iup{k}", [(.3230, -.0040), (.3230, .0400), (.3540, .0400), (.3540, .0020), (.3480, -.0040)], X(-.0160), X(.0100))
        ext(f"iuq{k}", [(.2953, .0130), (.2953, .0330), (.3125, .0330), (.3125, .0130)], X(-.0280), X(.0020))            # room of the nut on the stud
        # exhaust rocker
        ext(f"il{k}", [(.2700, -.0480), (.2700, -.0960), (.3060, -.0985), (.3235, -.1026), (.3665, -.1283), (.4051, -.0636), (.3621, -.0379), (.3595, -.0270), (.3560, -.0115), (.3200, -.0115), (.3120, -.0283), (.2953, -.0283), (.2953, -.0480)], X(-.0130), X(.0210))
        ext(f"ilq{k}", [(.2953, -.0470), (.2953, -.0275), (.3120, -.0275), (.3120, -.0470)], X(-.0210), X(.0290))
        # dry well of the spark plug; the one at the end is open to the outside through an arch
        ext(f"well{k}", [(.2975, .0850), (.2975, .0500), (.3200, .0270), (.3440, .0240), (.3611, .0240), (.4110, .0520), (.4110, .1330), (.3268, .0850)], X(.0325), X(.0665))
        if x == (max(b.x) if d > 0 else min(b.x)):
            ext(f"arch{k}", [(.3300, .0480), (.3300, .0740), (.4200, .1200), (.4200, .0480)], X(.0600), b.x1 + .01 if d > 0 else b.x0 - .01)
        if b.x0 + .012 < min(X(.0360), X(.0780)) and max(X(.0360), X(.0780)) < b.x1 - .030:                # pocket above the oil return [gasket 20]
            ext(f"pk{k}", [(.3000, -.0940), (.3000, -.0560), (.3448, -.0520), (.3910, -.0780), (.3690, -.1230), (.3262, -.0980)], X(.0360), X(.0780))
    v0 = T.volume(body)
    T.cut_each(body, cut)
    print(f"[housing] {sd}: {v0 * 1e6:.0f} -> {T.volume(body) * 1e6:.0f} cm3 after the chambers")
    P = [body]
    cx = {1: -.0125, -1: .0040}                                                                          # middle of the rocker shafts beside the cylinder
    for k, x in enumerate(b.x):
        A, B = Vector(b(x + d * PLUG[0][0], *PLUG[0][1:])), Vector(b(x + d * PLUG[1][0], *PLUG[1][1:]))
        ax = (B - A).normalized()
        t = lambda u: (u - PLUG[0][1]) / abs(ax.y)                                                        # noqa: E731, B023
        P.append(lib.cyl(q(f"plug{k}"), A + ax * t(YH + .0020), A + ax * t(.3190), .0165, seg=30))
        for wv, (i0, i1) in ((1, (-.0270, .0100)), (-1, (-.0130, .0210))):                                # bosses of the rocker shafts
            u, w = SHAFT[wv]
            for p0, p1 in ((cx[wv] - .0385, i0), (i1, cx[wv] + .0385)):
                P.append(lib.cyl(q(f"rb{k}{wv}{p0:.3f}"), b(x + d * p0, u, w), b(x + d * p1, u, w), .0137, seg=24))
    for k, x in enumerate(ret_x(b)):
        P.append(lib.cyl(q(f"ret{k}"), b(x, YH + .0003, RETW), b(x, .3160, RETW), .0225, seg=32))
    P.append(lib.cyl(q("un"), b(b.x1 - .0085, UNION_U - .0050, .0880), b(b.x1 - .0085, UNION_U - .0050, .1040), .0085, seg=24))
    P.append(lib.cyl(q("flange"), b(b.x1 - .0100, *CAM_W), b(b.x1, *CAM_W), .0470, seg=48))
    for m in (90, 210, 330):
        t = math.radians(m)
        c = (CAM_W[0] + .0380 * math.cos(t), CAM_W[1] + .0380 * math.sin(t))
        P.append(lib.cyl(q(f"fb{m}"), b(b.x1 - .0160, *c), b(b.x1, *c), .0095, seg=20))
    O, ey, n, L = face(b, UP)
    for k, (x, h) in enumerate(cov_studs(b, "u")):                                                        # bosses of the upper studs bulge over the top edge [S 103-05/13]
        if h > .05:
            c = Vector(O) + Vector((x, 0, 0)) + Vector(ey) * h
            P.append(lib.cyl(q(f"tb{k}"), c - Vector(n) * .0240, c, .0090, seg=24))
    cut = []
    cc = lambda nm, p0, p1, r, sg=32: cut.append(lib.cyl("cut" + q(nm), p0, p1, r, seg=sg))              # noqa: E731
    for F in (UP, LOW):
        O, ey, n, L = face(b, F)
        cut.append(T.pl("cut" + q(f"f{F['hi'][1]}"), [(b.x0 - .05, 0), (b.x1 - .0170, 0), (b.x1 - .0170, .14), (b.x0 - .05, .14)], O, (1, 0, 0), ey, .0001, .04, n=n))
    cut.append(lib.box("cut" + q("in"), b.x0 - .05, b.x1 + .05, *sorted((s * .20, s * (YH + .0003))), ZC - .2, ZC + .2))
    rx = sorted(ret_x(b))
    for g0, g1 in ((b.x0 + .0550, rx[0] - .0260), (rx[0] + .0260, rx[1] - .0260), (rx[1] + .0260, b.x1 - .0550)):      # grooves of the underside [D; F BaT-165 No 293]
        for m, (u0, u1) in enumerate(((.2898, .2921), (.2946, .2970))):
            if g1 - g0 > .012:
                cut.append(lib.box("cut" + q(f"gr{m}{g0:.3f}"), g0, g1, *sorted((s * u0, s * u1)), ZC - .14, ZC - .1185))
    for k, x in enumerate(rx):
        cc(f"ret{k}", b(x, .28, RETW), b(x, .3080, RETW), .0177, 32)
    cc("spl", b(b.x0 + .008, *SPLASH), b(b.x1 - .0140, *SPLASH), .0037, 16)
    cc("un", b(b.x1 - .0085, UNION_U - .0050, .085), b(b.x1 - .0085, UNION_U - .0050, .12), .0052, 20)
    cc("bore", b(b.x0 + .0110, *CAM_W), b(b.x1 + .02, *CAM_W), .0238, 48)
    cc("lid", b(b.x0 - .01, *CAM_W), b(b.x0 + .0110, *CAM_W), .0200, 40)
    for k, x in enumerate(b.x):
        A, B = Vector(b(x + d * PLUG[0][0], *PLUG[0][1:])), Vector(b(x + d * PLUG[1][0], *PLUG[1][1:]))
        ax = (B - A).normalized()
        cc(f"pl{k}", A + ax * .04, B + ax * .03, .0130, 32)
        for wv in (1, -1):
            u, w = SHAFT[wv]
            c = x + d * cx[wv]
            cc(f"rs{k}{wv}", b(c - .0450, u, w), b(c + .0450, u, w), .0091, 28)
            v = IN if wv > 0 else EX                        # well of the valve spring
            S0, o = valve_axis(b, x, v)
            cc(f"vs{k}{wv}", S0 + o * (SPR - .0060), S0 + o * (v["L"] - .0100 + .0090), .0182, 40)
        cc(f"dw{k}", b(x - .0400, .28, 0), b(x - .0400, YH + .0070, 0), .0041, 14)
        for i, (dx, w) in enumerate(CAM_ST):
            cc(f"hs{k}{i}", b(x + d * dx, .28, w), b(x + d * dx, YH + .0120, w), .0046, 14)
            cc(f"hn{k}{i}", b(x + d * dx, YH + .0100, w), b(x + d * dx, YH + (.0600 if w > .05 else .0240), w), .0086, 24)
    lib_ob = T.cast(f"cam_housing_{sd}_body", P, a, "case_alu", voxel=.0020, it=4, cut=cut)
    print(f"[housing] {sd}: {T.volume(lib_ob) * 1e6:.0f} cm3 finished, x {min(v.co.x for v in lib_ob.data.vertices):.4f} .. {max(v.co.x for v in lib_ob.data.vertices):.4f}")
    # 7: nuts on the studs of the heads
    for k, x in enumerate(b.x):
        for i, (dx, w) in enumerate(CAM_ST):
            T.nut(f"ch_nut_{sd}{k}{i}", b(x + d * dx, YH + .0101, w), (0, s, 0), .013, a, h=.0065, bore=.0040, washer=.0078)
    # 16 round lid at the front end; 26 plug
    c = T_asm(f"cam_lid_{sd}", f"Camshaft housing plug, {b.name}", a, None, (-1, 0, 0))
    lib.lathe(f"cam_lid_{sd}_disc", [(0, .0020), (.0150, .0020), (.0185, 0), (.0210, 0), (.0210, .0060), (0, .0060)], origin=b(b.x0 - .0015, *CAM_W), axis=(1, 0, 0), seg=44, mat="zinc", asm=c)
    lib.ring(f"cam_plugring_{sd}", b(b.x0, *SPLASH), b(b.x0 - .0015, *SPLASH), .0080, .0055, seg=24, mat="copper", asm=c)
    T.bolt(f"cam_plug_{sd}", b(b.x0 - .0015, *SPLASH), (-1, 0, 0), .014, c, h=.0060, shank=.0055, L=.008)
    lib.ring(f"cam_splash_{sd}", b(b.x0 + .0100, *SPLASH), b(b.x1 - .0150, *SPLASH), .0035, .0025, seg=14, mat="steel", asm=a)       # oil splash tube
    for m in (b.x0 + .0090, b.x1 - .0142):
        lib.cyl(f"cam_splash_stop_{sd}{m:.2f}", b(m - .0005, *SPLASH), b(m + .0005, *SPLASH), .0036, seg=14, mat="steel_dark", asm=a)
    # 14, 15 studs of the covers
    for F, t in ((UP, "u"), (LOW, "l")):
        O, ey, n, L = face(b, F)
        O, ey, n = Vector(O), Vector(ey), Vector(n)
        for i, (x, h) in enumerate(cov_studs(b, t)):
            p = O + Vector((x, 0, 0)) + ey * h
            T.thread(f"cov_stud_{sd}{t}{i}", p - n * .010, p + n * ((.0215 if h > .05 else .0170) if t == "u" else .0345), .0040, a, "zinc", seg=16)
    return lib_ob


def covers(b, e):
    """103-05/16 upper, 19 lower cover with gaskets 18 and 20; section of the upper one from the factory cross-section, faces from photographs."""
    sd, s, d = b.sd, b.s, b.d
    X1 = Vector((1, 0, 0))
    # ---- upper
    O, ey, n, L = face(b, UP)
    O, E, N = Vector(O), Vector(ey), Vector(n)
    c = T_asm(f"valve_cover_u_{sd}", f"Upper valve cover, {b.name}", e, None, tuple(N))
    g = T_asm(f"valve_cover_gasket_u_{sd}", f"Upper valve cover gasket, {b.name}", c, None, tuple(N))
    ST = cov_studs(b, "u")
    far = max(b.x) if d > 0 else min(b.x)                                                                    # cylinder whose plug stands in the open end
    near = min(b.x) if d > 0 else max(b.x)
    xa, xb = sorted((near - d * .0425, far + d * (PLUG[1][0] + .0085)))
    B = Vector(b(0, *PLUG[1][1:]))
    ax = (B - Vector(b(0, *PLUG[0][1:]))).normalized()                                                    # where the plug's axis passes the cover, seen along the car
    at = lambda out: B + ax * ((out - (B - O).dot(N)) / ax.dot(N))                                        # noqa: E731
    hp = (at(.0200) - O).dot(E)
    q = lambda v: f"cvu{sd}_{v}"                                                                          # noqa: E731
    ext = lambda nm, pts, x0, x1: T.pl(q(nm), pts, O + X1 * min(x0, x1), ey, n, 0, abs(x1 - x0), n=(1, 0, 0))                                    # noqa: E731
    win = []
    for x in b.x:
        X = lambda dx: x + d * dx                                                                         # noqa: E731, B023
        hook = [(X(-.0270), .0400), (X(-.0160), .0400), (X(-.0160), .0125), (X(.0095), .0125), (X(.0095), .0895), (X(-.0165), .0895), (X(-.0165), .0800), (X(-.0270), .0800)]
        win.append(hook if d > 0 else hook[::-1])
        w = sorted((X(.0330), X(.0660)))
        if x != far:
            win.append(lib.rect2d(w[0], w[1], .0190, .0860, .005))
    T.pl(f"cover_gasket_u{sd}", lib.rect2d(xa, far + d * .0300 if d > 0 else xb, .0004, .1050, .004) if d > 0 else lib.rect2d(far + d * .0300, xb, .0004, .1050, .004), O, X1, ey, .0002, .0012, n=n,
         holes=win + [lib.circle2d(x, h, .0043, 12) for x, h in ST], mat="gasket", asm=g, bevel=0)
    P = [ext("body", [(-.0028, .0012), (-.0028, .0170), (.0139, .0245), (.0900, .0255), (.0945, .0200), (.0955, .0075), (.1019, .0070), (.1019, .0012)], xa, xb)]
    cut = []
    cav = lambda top, g=0: [(.0075 + g, -.0020 - g), (.0075 + g, .0066 - g), (.0150 + g, .0200 - g), (top, .0205 - g), (top, -.0020 - g)]      # noqa: E731
    for k, x in enumerate(b.x):
        hi = lambda h0, h1, g: [(h0, -.0020 - g), (h0, .0202 - g), (h1, .0205 - g), (h1, -.0020 - g)]     # noqa: E731
        cut.append(ext(f"cuta{k}", hi(.0460, .0800, 0), x - d * .0270, x + d * .0098))
        cut.append(ext(f"cutb{k}", hi(.0464, .0922, .0004), x - d * .0165, x + d * .0094))
        cut.append(ext(f"cutd{k}", cav(.0480, .0002), x - d * .0160, x + d * .0030))
        w1 = x + d * .0660 if x != far else (xb + .01 if d > 0 else xa - .01)
        cut.append(ext(f"cutc{k}", cav(.0870), x + d * .0330, w1))
    T.cut_each(P[0], cut)
    cut = []
    for i, (x, h) in enumerate(ST):
        p = O + X1 * x + E * h
        if h > .05:                                                                                       # half round bosses over the top edge
            P.append(lib.cyl(q(f"ear{i}"), p + N * .0012, p + N * .0136, .0095, seg=24))
            cut.append(lib.cyl("cut" + q(f"n{i}"), p + N * .0136, p + N * .06, .0093, seg=26))
        else:                                                                                             # arched pockets open to the lower edge
            P.append(lib.cyl(q(f"ear{i}"), p + N * .0012, p + N * .0230, .0150, seg=32))
            cut.append(T.pl("cut" + q(f"n{i}"), [(x - .0118, -.0200), (x + .0118, -.0200), (x + .0118, h)] + [(x + .0118 * math.cos(t), h + .0118 * math.sin(t)) for t in np.linspace(.15, math.pi - .15, 14)] + [(x - .0118, h)], O, X1, ey, .0085, .0600, n=n))
        cut.append(lib.cyl("cut" + q(f"h{i}"), p - N * .01, p + N * .04, .0044, seg=16))
    for k, x in enumerate(b.x):
        c0 = Vector((x + d * PLUG[1][0], 0, 0)) + Vector((0, 1, 0)) * at(.0200).y + Vector((0, 0, 1)) * at(.0200).z
        cut.append(lib.cyl("cut" + q(f"p{k}"), c0 - N * .012, c0 + N * .03, .0160, seg=36))
        cut.append(lib.cyl("cut" + q(f"pr{k}"), c0 + N * .0025, c0 + N * .03, .0205, seg=36))
    cut.append(T.pl("cut" + q("seat"), [(xa - .02, -.03), (xb + .02, -.03), (xb + .02, .13), (xa - .02, .13)], O, X1, ey, -.03, .0012, n=n))
    T.cast(f"valve_cover_u{sd}_body", P, c, "case_alu", voxel=.0015, it=4, cut=cut)
    for i, (x, h) in enumerate(ST):
        T.nut(f"cover_nut_u{sd}{i}", O + X1 * x + E * h + N * (.0136 if h > .05 else .0085), n, .013, c, h=.0065, bore=.0040, washer=.0082)
    # ---- lower, one part for both banks
    O, ey, n, L = face(b, LOW)
    O, E, N = Vector(O) + X1 * b.x[1], Vector(ey), Vector(n)
    c = T_asm(f"valve_cover_l_{sd}", f"Lower valve cover, {b.name}", e, None, tuple(N))
    g = T_asm(f"valve_cover_gasket_l_{sd}", f"Lower valve cover gasket, {b.name}", c, None, tuple(N))
    ST = [(x - b.x[1], h) for x, h in cov_studs(b, "l")]
    rim = [(-.1600, .0004), (.1600, .0004), (.1720, .0230), (.1720, .0720), (.1510, .1184), (-.1510, .1184), (-.1720, .0720), (-.1720, .0230)]
    win = []
    for x in b.x:
        X = lambda dx: x - b.x[1] + d * dx                                                                # noqa: E731, B023
        w = [(X(-.0110), .0275), (X(.0190), .0275), (X(.0190), .0880), (X(-.0110), .0880)]
        win.append(w if d > 0 else w[::-1])
    T.pl(f"cover_gasket_l{sd}", rim, O, X1, ey, .0002, .0012, n=n, holes=win + [lib.circle2d(x, h, .0043, 12) for x, h in ST], mat="gasket", asm=g, bevel=0)
    q = lambda v: f"cvl{sd}_{v}"                                                                          # noqa: E731
    HR, HB = .0235, .0262
    P = [T.pl(q("body"), rim, O, X1, ey, .0012, .0112, n=n), T.pl(q("bar"), [(-.1560, .0004), (.1560, .0004), (.1610, .0090), (-.1610, .0090)], O, X1, ey, .0012, HR + .0010, n=n)]
    T.safe_cut(P[0], [T.pl("cut" + q("in"), lib.rect2d(-.1560, .1560, .0275, .0890, .008), O, X1, ey, -.002, .0076, n=n)])
    low = [v for v in ST if v[1] > .05]
    for i, (x, h) in enumerate(ST):
        p = O + X1 * x + E * h
        P.append(lib.cyl(q(f"boss{i}"), p + N * .0012, p + N * HB, .0092, seg=26))
        if h < .05:                                                                                       # diagonal ribs from the ridge to the nuts of the lower edge
            for j, (x1, h1) in enumerate(sorted(low, key=lambda v: abs(v[0] - x))[:2]):                   # noqa: B023
                P.append(T.pl(q(f"rib{i}{j}"), [(x - .0014, h), (x + .0014, h), (x1 + .0014, h1), (x1 - .0014, h1)], O, X1, ey, .0090, HR, n=n))
    for j, h in enumerate((.0480, .0780)):                                                                # wavy ribs along the cover [F: FIA photo D; BaT-165 No 293, 294]
        xs = np.linspace(-.1660, .1660, 49)
        ys = [h + .0045 * math.cos(2 * math.pi * v / .0590) for v in xs]
        P.append(T.pl(q(f"wave{j}"), [(v, y - .0014) for v, y in zip(xs, ys)] + [(v, y + .0014) for v, y in zip(xs[::-1], ys[::-1])], O, X1, ey, .0090, HR - .0040, n=n))
    cut = []
    for i, (x, h) in enumerate(ST):
        p = O + X1 * x + E * h
        cut += [lib.cyl("cut" + q(f"h{i}"), p - N * .01, p + N * .05, .0044, seg=16), lib.cyl("cut" + q(f"nb{i}"), p + N * HB, p + N * .06, .0110, seg=24)]
    cut.append(T.pl("cut" + q("seat"), [(-.20, -.03), (.20, -.03), (.20, .15), (-.20, .15)], O, X1, ey, -.03, .0012, n=n))
    T.cast(f"valve_cover_l{sd}_body", P, c, "case_alu", voxel=.0015, it=3, cut=cut)
    for i, (x, h) in enumerate(ST):
        T.nut(f"cover_nut_l{sd}{i}", O + X1 * x + E * h + N * HB, n, .013, c, h=.0065, bore=.0040, washer=.0082)


# --------------------------------------------------------------------------------------------------- camshaft, rockers
def camshaft(b, e):
    s, sd = b.s, b.sd
    a = T_asm(f"camshaft_{sd}", f"Camshaft, {b.name}", e, {"Journals": "3, 47 mm"}, (1, 0, 0))
    X = lambda x: b(x, *CAM_W)                                                                            # noqa: E731
    d = b.d
    mid = b.x[1] + d * .0620
    J = [(b.x0 + .0120, b.x0 + .0300), (mid - .011, mid + .011), (b.x1 - .0270, b.x1 + .0015)]
    lib.cyl(f"cam_shaft_{sd}", X(b.x0 + .0125), X(b.x1 + .001), .0128, seg=36, mat="steel_forged", asm=a)
    for i, (x0, x1) in enumerate(J):
        lib.cyl(f"cam_journal_{sd}{i}", X(x0), X(x1), .0235, seg=56, edge=.0008, mat="steel_brushed", asm=a)
    lib.lathe(f"cam_nose_{sd}", [(0, 0), (.0190, 0), (.0190, .0130), (.0150, .0135), (.0150, b.xc + .0100 - b.x1), (.0142, b.xc + .0110 - b.x1), (.0065, b.xc + .0110 - b.x1), (.0065, .02), (0, .02)], origin=X(b.x1), axis=(1, 0, 0), seg=40, mat="steel_brushed", asm=a)
    for k, x in enumerate(b.x):
        n = k + 1 + (3 if sd == "R" else 0)
        for v in (IN, EX):
            dl, _ = lift(n, v)
            c = CONTACT[v["w"]]
            c = c if s > 0 else 180 - c
            q = math.radians(c - dl)                        # both camshafts turn anticlockwise seen from the rear
            pts = []
            for t in np.linspace(-180, 180, 72, endpoint=False):
                r = CB + (CL * math.cos(math.radians(90 * t / 58)) ** 2 if abs(t) < 58 else 0)
                pts.append((s * CAM[0] + r * math.cos(q + math.radians(t)), CAM[1] + r * math.sin(q + math.radians(t))))
            xx = x - d * .0070 * v["w"]
            lib.prism(f"cam_lobe_{sd}{k}{v['w']}", pts, "YZ", xx - .0062, xx + .0062, mat="steel_brushed", asm=a, bevel=.0005)
    # thrust plate 31 with O-ring 30, gasket 29, screws 33; washers 34, 35; flange 36, sprocket 38, pin 39, washer 40A, bolt 41A
    f = T_asm(f"cam_thrust_{sd}", f"Camshaft thrust plate, {b.name}", a, None, (1, 0, 0))
    x = b.x1
    tri = []
    for t in np.linspace(0, 2 * math.pi, 60, endpoint=False):
        r = .0330 + .0150 * max(0, math.cos(3 * (t - math.pi / 2))) ** 3
        tri.append((r * math.cos(t), r * math.sin(t)))
    T.pl(f"cam_thrust_gasket_{sd}", tri, X(x), (0, 1, 0), (0, 0, 1), .0001, .0006, n=(1, 0, 0), holes=[lib.circle2d(0, 0, .0240, 40)], mat="gasket", asm=f, bevel=0)
    lib.lathe(f"cam_thrust_plate_{sd}", [(.0194, .0006), (.0330, .0006), (.0345, .0016), (.0345, .0066), (.0372, .0070), (.0372, .0120), (.0355, .0128), (.0194, .0128)], origin=X(x), axis=(1, 0, 0), seg=60, closed=True, mat="arm_cast", asm=f)
    T.clip_ring(f"cam_oring_{sd}", X(x + .0058), (1, 0, 0), .0359, f, mat="rubber", w=.0012)
    for m in (90, 210, 330):
        t = math.radians(m)
        T.bolt(f"cam_thrust_screw_{sd}{m}", X(0)[:0] + (x + .0128, s * CAM[0] + .0280 * math.cos(t), CAM[1] + .0280 * math.sin(t)), (1, 0, 0), .010, f, h=.0045, washer=.0058)
    g = T_asm(f"cam_sprocket_{sd}", f"Camshaft sprocket, {b.name}", a, {"Teeth": "28"}, (1, 0, 0))
    lib.ring(f"cam_shim_{sd}", X(x + .0131), X(x + .0170), .0205, .0152, seg=36, mat="steel", asm=g)
    lib.lathe(f"cam_flange_{sd}", [(.0151, .0172), (.0215, .0172), (.0215, b.xc - x - .0070), (.0290, b.xc - x - .0068), (.0290, b.xc - x - .0028), (.0215, b.xc - x - .0026), (.0215, b.xc - x + .0060), (.0151, b.xc - x + .0060)], origin=X(x), axis=(1, 0, 0), seg=40, closed=True, mat="steel_forged", asm=g)
    return g


def rocker(b, x, n, v, e, a):
    """48 rocker with adjusting screw 49, nut 50 and bush; 44 shaft with screw 45, cone 46, nut 47."""
    s, wv, d = b.s, v["w"], b.d
    us, ws = SHAFT[wv]
    S, o = valve_axis(b, x, v)
    _, c = lift(n, v)
    tip = S + o * (v["L"] - 1.30 * c)
    ang = math.radians(CONTACT[wv])
    r = CB + c
    pad = Vector(b(x, CAM_W[0] + r * math.cos(ang), CAM_W[1] + r * math.sin(ang)))
    nrm = b.v(math.cos(ang), math.sin(ang))
    C = Vector(b(x, us, ws))
    nm = f"{'in' if wv > 0 else 'ex'}{n}"
    dx = -d * .0070 * wv
    X = Vector((1, 0, 0))
    H = C + X * (dx * .64)                                  # the hub stands aside with the arm of the cam
    P = [lib.cyl(f"rk{nm}_hub", H - X * .0125, H + X * .0125, .0137, seg=30)]
    q0 = pad + nrm * .0045 + X * dx
    P.append(T.spine(f"rk{nm}_arm", [(C + X * dx * .3, .0085, .0100), ((C + q0) / 2 + X * dx * .3, .0075, .0070), (q0, .0066, .0046)], up=tuple(nrm), n=3.0, k=20))
    tan = (nrm.cross(X)).normalized()
    P.append(T.pl(f"rk{nm}_pad", [(-.0110, .0030), (-.0060, .0008), (0, .0001), (.0060, .0008), (.0110, .0030), (.0095, .0068), (-.0095, .0068)], pad + X * (dx - .0062), tan, nrm, 0, .0124, n=X))
    eye = tip + o * .0105
    P.append(T.spine(f"rk{nm}_arm2", [(C, .0095, .0100), ((C + eye) / 2, .0080, .0070), (eye, .0074, .0060)], up=tuple(o), n=3.0, k=20))
    P.append(lib.cyl(f"rk{nm}_eye", tip + o * .0060, tip + o * .0150, .0076, seg=24))
    T.cast(f"rocker_{nm}", P, a, "steel_forged", voxel=.0012, it=4, cut=[lib.cyl(f"cutrk{nm}", C - X * .02, C + X * .02, .0100, seg=32)])
    lib.ring(f"rocker_bush_{nm}", H - X * .0128, H + X * .0128, .0101, .0091, seg=32, mat="bronze", asm=a)
    T.thread(f"adjuster_{nm}", tip + o * .0050, tip + o * .0210, .0040, a, "steel_dark", pitch=.0010)
    lib.lathe(f"adjuster_foot_{nm}", [(0, 0), (.0042, 0), (.0046, .0010), (.0046, .0026), (.0034, .0044), (.0034, .0056), (0, .0056)], origin=tip, axis=o, seg=20, mat="steel", asm=a)
    T.nut(f"adjuster_nut_{nm}", tip + o * .0150, o, .013, a, mat="steel_dark", h=.0055, bore=.0041)
    c0 = C + X * (d * (-.0125 if wv > 0 else .0040))
    lib.ring(f"rocker_shaft_{nm}", c0 - X * .0360, c0 + X * .0360, .0090, .0045, seg=32, mat="steel_brushed", asm=a)
    for m in (-1, 1):
        lib.lathe(f"rocker_cone_{nm}{m}", [(.0028, -.0050), (.0050, -.0050), (.0082, .0010), (.0082, .0030), (.0028, .0030)], origin=c0 + X * (m * .0345), axis=X * m, seg=24, closed=True, mat="steel_dark", asm=a)
    T.allen(f"rocker_screw_{nm}", c0 + X * .0374, X, .0050, a, mat="steel_dark", h=.0045)
    T.nut(f"rocker_nut_{nm}", c0 - X * .0374, -X, .010, a, mat="steel_dark", h=.0045, bore=.0029)


def rockers(b, e):
    for k, x in enumerate(b.x):
        n = k + 1 + (3 if b.sd == "R" else 0)
        for v, nm, wd in ((IN, "in", "intake"), (EX, "ex", "exhaust")):
            a = T_asm(f"rocker_{nm}_{n}", f"Rocker arm, {wd} {n}", e, None, (0, b.s, 0))
            rocker(b, x, n, v, e, a)


# --------------------------------------------------------------------------------------------------- chains
def pitch_r(z):
    return .009525 / (2 * math.sin(math.pi / z))


R28, R24, RI = pitch_r(28), pitch_r(24), .0290
IDLER = {"L": (.1940, None), "R": (.2000, None)}             # u of the idler [S 103-05: stud and pin of the housings; between the case and the camshaft]


def tangents(c0, r0, c1, r1, side):
    """External (side of r1 > 0) or crossing (r1 < 0) tangent of two circles; the line keeps circle 0 on its right for side=+1."""
    d = np.array(c1) - np.array(c0)
    L = np.hypot(*d)
    d = d / L
    n = np.array((-d[1], d[0])) * side
    c = (r0 - r1) / L
    m = d * c + n * math.sqrt(max(1 - c * c, 0))
    return np.array(c0) + m * r0, np.array(c1) + m * r1, m


def chain_path(sd, wi, k=2400):
    """Closed line of the chain in (u, w) for an idler at height wi; returns points and length."""
    D, C = (0.0, Z_INTER - ZC), CAM_W
    I = (IDLER[sd][0], wi)
    up = 1
    # strand without idler, strand with it (the idler presses inwards from outside)
    free, bent = (-up, up) if sd == "L" else (up, -up)
    a0, a1, m0 = tangents(D, R24, C, R28, free)             # free strand, driver -> cam
    b0, b1, m1 = tangents(C, R28, I, -RI, -bent)            # cam -> idler (the chain passes the idler on its inner side)
    c0, c1, m2 = tangents(I, -RI, D, R24, -bent)            # idler -> driver
    arc = lambda c, r, m, q, sg: arcs(c, r, m, q, sg)                                                     # noqa: E731
    P = [a0, a1] + arc(C, R28, m0, m1, -free) + [b0, b1] + arc(I, RI, -m1, -m2, free) + [c0, c1] + arc(D, R24, m2, m0, -free)
    P = np.array(P)
    seg = np.hypot(*(np.roll(P, -1, 0) - P).T)
    return P, seg.sum()


def arcs(c, r, m, q, sg):
    a0, a1 = math.atan2(m[1], m[0]), math.atan2(q[1], q[0])
    while (a1 - a0) * sg < 0:
        a1 += 2 * math.pi * sg
    return [np.array(c) + r * np.array((math.cos(t), math.sin(t))) for t in np.linspace(a0, a1, 60)]


def solve_chain(sd):
    f = lambda w: chain_path(sd, w)[1] - L_CH                                                             # noqa: E731
    lo, hi = (-.060, .005) if sd == "L" else (-.090, -.050)
    ws = np.linspace(lo, hi, 60)
    v = [f(w) for w in ws]
    for i in range(59):
        if v[i] * v[i + 1] <= 0:
            a, c = ws[i], ws[i + 1]
            for _ in range(40):
                m = (a + c) / 2
                if f(a) * f(m) <= 0:
                    c = m
                else:
                    a = m
            return (a + c) / 2
    raise RuntimeError(f"chain {sd}: no idler position, {v[0]:.4f} .. {v[-1]:.4f}")


def chain(b, a, pins):
    """98 links of a duplex chain: rollers, inner and outer plates, pins."""
    bm = bmesh.new()
    s = b.s

    def plate(p, q, x0, x1, r):
        p, q = np.array(p), np.array(q)
        d = (q - p) / np.hypot(*(q - p))
        nn = np.array((-d[1], d[0]))
        pts = []
        for i in range(9):
            t = math.pi / 2 + math.pi * i / 8
            pts.append(p + r * (d * math.cos(t) + nn * math.sin(t)))
        pts.append((p + q) / 2 - nn * r * .72)
        for i in range(9):
            t = -math.pi / 2 + math.pi * i / 8
            pts.append(q + r * (d * math.cos(t) + nn * math.sin(t)))
        pts.append((p + q) / 2 + nn * r * .72)
        A = [bm.verts.new(b(x0, *t)) for t in pts]
        B = [bm.verts.new(b(x1, *t)) for t in pts]
        bm.faces.new(A)
        bm.faces.new(B[::-1])
        for i in range(len(A)):
            j = (i + 1) % len(A)
            bm.faces.new((A[i], B[i], B[j], A[j]))

    def rod(p, x0, x1, r, k=10):
        A = [bm.verts.new(b(x0, p[0] + r * math.cos(2 * math.pi * i / k), p[1] + r * math.sin(2 * math.pi * i / k))) for i in range(k)]
        B = [bm.verts.new(b(x1, p[0] + r * math.cos(2 * math.pi * i / k), p[1] + r * math.sin(2 * math.pi * i / k))) for i in range(k)]
        bm.faces.new(A)
        bm.faces.new(B[::-1])
        for i in range(k):
            j = (i + 1) % k
            bm.faces.new((A[i], B[i], B[j], A[j]))

    n = len(pins)
    x = b.xc
    for i in range(n):
        p, q = pins[i], pins[(i + 1) % n]
        rod(p, x - .0092, x + .0092, .00166)
        for m in (-1, 1):
            rod(p, x + m * .0051 - .0024, x + m * .0051 + .0024, .00318)
        if i % 2:
            xs = ((-.0088, -.0077), (-.0006, .0006), (.0077, .0088))
        else:
            xs = ((-.0076, -.0065), (-.0037, -.0026), (.0026, .0037), (.0065, .0076))
        for x0, x1 in xs:
            plate(p, q, x + x0, x + x1, .0041)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    return lib.obj_from_bm(f"timing_chain_{b.sd}_links", bm, mat="steel_gear", asm=a, smooth=30)


def sprocket(name, b, c, x, z, pin, asm, bore, hub=None, mat="steel_gear", holes=0):
    """Duplex toothed wheel; pin = a chain pin lying in a tooth gap (sets the phase)."""
    R = pitch_r(z)
    a0 = math.atan2(pin[1] - c[1], pin[0] - c[0])
    n = z * 10
    prof = []
    for i in range(n):
        ph = (i % 10) / 10
        d = min(ph, 1 - ph)
        r = R - .0033 + (.0066 if d > .36 else .0066 * max(0, (d - .10) / .26) ** 1.1 if d > .10 else 0)
        t = a0 + 2 * math.pi * i / n
        prof.append((c[0] + r * math.cos(t), c[1] + r * math.sin(t)))
    hs = [lib.circle2d(c[0], c[1], bore, 40)]
    if holes:
        hs += [lib.circle2d(c[0] + .0215 * math.cos(t), c[1] + .0215 * math.sin(t), .0026, 10) for t in np.linspace(0, 2 * math.pi, holes, endpoint=False)]
    for m in (-1, 1):
        lib.prism(f"{name}_t{m}", b.yz(prof), "YZ", x + m * .0051 - .0024, x + m * .0051 + .0024, holes=[b.yz(h) for h in hs], mat=mat, asm=asm, bevel=0)
    lib.ring(f"{name}_hub", b(x - .0030, *c), b(x + .0030, *c), R - .0055, bore if not holes else .0250, seg=48, mat=mat, asm=asm)


def timing(b, e, g):
    s, sd = b.s, b.sd
    wi = solve_chain(sd)
    print(f"[chain] {sd}: idler at {wi:.4f}")
    P, L = chain_path(sd, wi)
    # pins at equal distances along the line
    Q = np.vstack([P, P[:1]])
    cum = np.concatenate([[0], np.cumsum(np.hypot(*(Q[1:] - Q[:-1]).T))])
    t = np.arange(98) * L / 98
    pins = np.stack([np.interp(t, cum, Q[:, i]) for i in (0, 1)], 1)
    I = (IDLER[sd][0], wi)
    D = (0.0, Z_INTER - ZC)
    near = lambda c: min(pins, key=lambda p: math.hypot(*(p - np.array(c))))                              # noqa: E731
    a = T_asm(f"timing_chain_{sd}", f"Timing chain, {b.name}", e, {"Links": "98"}, (1, 0, 0))
    chain(b, a, pins)
    sprocket(f"cam_sprocket_{sd}_w", b, CAM_W, b.xc, 28, near(CAM_W), g, .0216, holes=17)
    X = lambda x: b(x, *CAM_W)                                                                            # noqa: E731
    lib.lathe(f"cam_washer_{sd}", [(.0062, 0), (.0190, 0), (.0190, .0030), (.0170, .0040), (.0062, .0040)], origin=X(b.xc + .0112), axis=(1, 0, 0), seg=40, closed=True, mat="zinc", asm=g)
    T.bolt(f"cam_bolt_{sd}", X(b.xc + .0152), (1, 0, 0), .019, g, mat="steel_dark", h=.0080, shank=.0060, L=.0320)
    lib.cyl(f"cam_pin_{sd}", b(b.xc - .0090, CAM_W[0] + .0215, CAM_W[1]), b(b.xc + .0050, CAM_W[0] + .0215, CAM_W[1]), .0025, seg=14, mat="steel", asm=g)
    # idler 6 on arm 5 with pin 7
    c = T_asm(f"chain_idler_{sd}", f"Chain idler and arm, {b.name}", e, None, (1, 0, 0))
    ring = [(I[0] + r * math.cos(q), I[1] + r * math.sin(q)) for r, q in [(RI + (.0020 if i % 4 in (1, 2) else -.0033), 2 * math.pi * i / 80) for i in range(80)]]
    for m in (-1, 1):
        lib.prism(f"idler_{sd}_t{m}", b.yz(ring), "YZ", b.xc + m * .0051 - .0022, b.xc + m * .0051 + .0022, holes=[b.yz(lib.circle2d(*I, .0110, 28))], mat="steel_gear", asm=c, bevel=0)
    lib.ring(f"idler_{sd}_hub", b(b.xc - .0085, *I), b(b.xc + .0085, *I), .0160, .0076, seg=36, mat="steel_gear", asm=c)
    lib.cyl(f"idler_{sd}_pin", b(b.xc - .0110, *I), b(b.xc + .0190, *I), .0075, seg=28, mat="steel_brushed", asm=c)
    T.clip_ring(f"idler_{sd}_circlip", b(b.xc - .0098, *I), (1, 0, 0), .0078, c, mat="steel", w=.0009)
    V = POST[sd]
    xs = b.xc + .0100                                       # the arm and the tensioner lie behind the chain
    hub = b(xs, *V)
    m = 1 if sd == "L" else -1                              # the tensioner's piston lifts the arm's short end on the side away from the idler (L), under the idler (R)
    K = PAD[sd]
    A = [lib.cyl(f"arm{sd}_h", b(b.xc - .0060 if sd == "L" else xs, *V), b(xs + .0100, *V), .0150, seg=30),
         lib.cyl(f"arm{sd}_i", b(xs, *I), b(xs + .0085, *I), .0125, seg=28),
         T.spine(f"arm{sd}_a", [(b(xs + .0045, *V), .0045, .0110), (b(xs + .0045, (V[0] + I[0]) / 2, (V[1] + I[1]) / 2 + .003), .0045, .0085), (b(xs + .0045, *I), .0045, .0100)], up=(0, 0, 1), n=4),
         T.spine(f"arm{sd}_b", [(b(xs + .0045, *V), .0045, .0110), (b(xs + .0050, V[0] + (K[0] - V[0]) * .52, V[1] + (K[1] - V[1]) * .52), .0050, .0075), (b(xs + .0130, *K), .0080, .0050)], up=(0, 0, 1), n=4)]
    T.cast(f"idler_arm_{sd}", A, c, "steel_forged", voxel=.0014, it=5, cut=[lib.cyl(f"cutarm{sd}", b(b.xc - .02, *V), b(xs + .03, *V), .0096, seg=28)])
    lib.cyl(f"idler_{sd}_roll", b(xs + .0040, I[0], I[1] - .0135), b(xs + .0040, I[0], I[1] + .0135), .0015, seg=10, mat="steel", asm=c)
    tensioner(b, e, hub, m, K, xs)
    # 2 guide rails, each below its strand, with bolts 3 and rings 4 (left, in the crankcase) or pins from the front wall
    D, C = tuple(D), CAM_W
    free = tangents(D, R24, C, R28, -1 if sd == "L" else 1)
    bent = tangents(I, -RI, D, R24, -1 if sd == "L" else 1)
    r = T_asm(f"chain_guides_{sd}", f"Chain guides, {b.name}", e, None, (1, 0, 0))
    for i, (line, uc) in enumerate(((bent, .1090), (free, .1090), (free, .2440 if sd == "L" else .2262))):
        p, q = np.array(line[0]), np.array(line[1])
        if p[0] > q[0]:
            p, q = q, p
        t = (q - p) / np.hypot(*(q - p))
        nn = np.array((t[1], -t[0]))                        # downwards
        lo, hi = max(p[0] + .002, uc - .0585), min(q[0] - .002, uc + .0585)
        A_, B_ = p + t * (lo - p[0]) / t[0], p + t * (hi - p[0]) / t[0]
        L2 = np.hypot(*(B_ - A_))
        pts = [A_ + nn * .0062 + t * .001, A_ + nn * .0046 + t * .008, B_ + nn * .0046 - t * .008, B_ + nn * .0062 - t * .001, B_ + nn * .0110 - t * .003, B_ + nn * .0125 - t * .010, A_ + nn * .0125 + t * .010, A_ + nn * .0110 + t * .003]
        lib.prism(f"guide_{sd}{i}", b.yz([tuple(z) for z in pts]), "YZ", b.xc - .0062, b.xc + .0062, mat="guide_black", asm=r, bevel=.0010)
        for k in (0, 1):
            if i < 2:
                z = np.array(RAIL[sd][2 * i + k])           # bolts of the crankcase
            else:
                z = np.array((uc + (-.0230, .0230)[k], 0))
                z = p + t * (z[0] - p[0]) / t[0] + nn * .0220
            f = z - nn * ((z - p) @ nn - .0118)             # foot of the clip on the back of the rail
            up = b.v(*(-nn))
            T.cast(f"guide_{sd}{i}_clip{k}", [lib.cyl(f"gc{sd}{i}{k}a", b(b.xc - .0055, *z), b(b.xc + .0055, *z), .0068, seg=22), T.spine(f"gc{sd}{i}{k}b", [(b(b.xc, *z), .0055, .0052), (b(b.xc, *f), .0055, .0085)], up=(0, s * t[0], t[1]), n=4, k=16)], r, "guide_black", voxel=.0011, it=2,
                   cut=[lib.cyl(f"cutgc{sd}{i}{k}", b(b.xc - .02, *z), b(b.xc + .02, *z), .0043, seg=18)])
            if i == 2:
                lib.cyl(f"guide_{sd}{i}_pin{k}", b(b.x1 + .0050, *z), b(b.xc + .0070, *z), .0042, seg=16, edge=.0006, mat="steel", asm=r)
    return pins, near(D)


POST = {"L": (.2320, .0270), "R": (.2570, -.0920)}           # pins carrying the idler arm and the tensioner's eye [S 103-05/1, 2]
PAD = {"L": (.2700, .0340), "R": (.2110, -.0810)}            # where the piston of the tensioner pushes up


TEN_AX = {"L": (.1500, -.9890), "R": (-.1200, -.9930)}       # down along the tensioner's cylinder


def tensioner(b, e, hub, m, K, xs):
    """10: hydraulic tensioner: cylinder with the long ear to the pin and the foot to the stud; piston 11, spring 17, cap 23, bleeder screw 25."""
    sd = b.sd
    a = T_asm(f"chain_tensioner_{sd}", f"Chain tensioner, {b.name}", e, {"Type": "hydraulic"}, (1, 0, 0))
    q = lambda v: f"ten{sd}_{v}"                                                                          # noqa: E731
    xc = xs + .0168
    ax = b.v(*TEN_AX[sd]).normalized()                                            # downwards along the cylinder
    top = Vector(b(xc, *K)) + ax * .0175
    V = Vector(b(xc, *POST[sd]))
    foot = Vector(b(xc, *STUDP[sd]))
    P = [lib.cyl(q("cyl"), top, top + ax * TEN_L[sd], .0163, seg=40), lib.cyl(q("eye"), V - Vector((.0060, 0, 0)), V + Vector((.0060, 0, 0)), .0140, seg=30),
         lib.cyl(q("foot"), foot - Vector((.0060, 0, 0)), foot + Vector((.0060, 0, 0)), .0095, seg=24),
         T.spine(q("ear"), [(V, .0050, .0095), ((V + foot) / 2, .0050, .0075), (foot, .0050, .0080)], up=tuple(b.v(1, 0)), n=4),
         T.spine(q("web"), [(top + ax * .030, .0050, .0110), ((top + ax * .030) * .5 + (V + foot) * .25, .0050, .0100), ((V + foot) / 2, .0050, .0110)], up=(0, 0, 1), n=4)]
    T.cast(f"tensioner_{sd}_body", P, a, "arm_cast", voxel=.0013, it=5,
           cut=[lib.cyl("cut" + q("e"), V - Vector((.02, 0, 0)), V + Vector((.02, 0, 0)), .0096, seg=28), lib.cyl("cut" + q("f"), foot - Vector((.02, 0, 0)), foot + Vector((.02, 0, 0)), .0043, seg=16),
                lib.cyl("cut" + q("b"), top - ax * .01, top + ax * .0100, .0138, seg=36)])
    lib.lathe(f"tensioner_{sd}_cap", [(.0062, -.0010), (.0136, -.0010), (.0136, .0050), (.0062, .0050)], origin=top, axis=ax, seg=36, closed=True, mat="steel", asm=a)
    T.clip_ring(f"tensioner_{sd}_circlip", top - ax * .0004 + ax * .0002, tuple(ax), .0132, a, mat="steel_dark", w=.0007)
    lib.lathe(f"tensioner_{sd}_piston", [(0, -.0118), (.0045, -.0116), (.0058, -.0098), (.0058, .0300), (0, .0300)], origin=top, axis=ax, seg=28, mat="steel_brushed", asm=a)
    w = b.v(1 if sd == "L" else -1, 0)
    p = top + ax * (TEN_L[sd] - .0140 if sd == "L" else .0130) + w * .0155
    T.bolt(f"tensioner_{sd}_bleed", p, w, .010, a, h=.0045, washer=.0062)
    T.nut(f"tensioner_{sd}_nut", foot + Vector((.0060, 0, 0)), (1, 0, 0), .013, a, h=.0065, bore=.0040, washer=.0080)
    lib.ring(f"tensioner_{sd}_sleeve", V - Vector((.0066, 0, 0)), V - Vector((.0061, 0, 0)), .0140, .0096, seg=30, mat="steel", asm=a)    # 10A


STUDP = {"L": (.2540, -.0360), "R": (.2320, -.1400)}
TEN_L = {"L": .0580, "R": .0495}


def intermediate(e, banks, pins):
    """43 intermediate shaft: gear screwed to its flange, the sprocket of the left chain in front of it, that of the right one (43A) behind;
    bearings 47 at the fifth web and 46 in the rear wall. Places along x from two photographs of the right half with fitted cameras, +-3 [F]."""
    a = T_asm("intermediate_shaft", "Intermediate shaft", e, {"Gear": "48 teeth"}, (0, -1, 0))
    X = lambda x: (x, 0, Z_INTER)                                                                         # noqa: E731
    x0 = 2.7650
    prof = [(.0055, 2.7650), (.0068, 2.7650), (.0068, 2.7812), (.0078, 2.7820), (.0078, 2.7992), (.0115, 2.8000), (.0115, 2.8240), (.0108, 2.8246), (.0108, 2.8590), (.0163, 2.8600), (.0163, 2.8890), (.0365, 2.8890), (.0365, 2.8960), (.0200, 2.8965), (.0200, 2.9080),
            (.0165, 2.9085), (.0165, 2.9390), (.0160, 2.9400), (.0130, 2.9410), (.0130, 2.9752), (.0175, 2.9756), (.0175, 2.9820), (.0130, 2.9826), (.0130, 2.9845), (.0090, 2.9845), (.0090, 2.9660), (.0055, 2.9650)]
    lib.lathe("chain_inter_shaft", [(r, x - x0) for r, x in prof], origin=X(x0), axis=(1, 0, 0), seg=48, closed=True, mat="steel_brushed", asm=a)
    T.splined("inter_splines", X(2.7655), X(2.7805), .0075, 18, a, mat="steel_brushed", depth=.0007)
    lib.lathe("inter_flange_face", [(.0170, 2.8885 - x0), (.0440, 2.8885 - x0), (.0450, 2.8878 - x0), (.0452, 2.8884 - x0), (.0442, 2.8892 - x0), (.0170, 2.8892 - x0)], origin=X(x0), axis=(1, 0, 0), seg=56, closed=True, mat="steel_dark", asm=a)      # thin steel disc on the front of the gear [F]
    gear("inter_gear", X(2.8870), (1, 0, 0), 48, .0676, .0620, .02, .0195, a, "cyl_alu", helix=-.0468, bore=.0560, at=((0, 0, 1), 0))
    lib.lathe("inter_gear_web", [(.0200, 2.8966 - x0), (.0370, 2.8966 - x0), (.0370, 2.8895 - x0), (.0561, 2.8895 - x0), (.0561, 2.9050 - x0), (.0480, 2.9042 - x0), (.0440, 2.9030 - x0), (.0200, 2.9030 - x0)], origin=X(x0), axis=(1, 0, 0), seg=64, closed=True, mat="cyl_alu", asm=a)
    D = (0.0, Z_INTER - ZC)
    for b, p in zip(banks, pins):
        g = a if b.sd == "L" else T_asm("inter_sprocket_R", "Intermediate shaft sprocket, right chain", a, {"Teeth": "24"}, (1, 0, 0))
        bo = .0164 if b.sd == "L" else .0166
        sprocket(f"inter_sprocket_{b.sd}", b, D, b.xc, 24, p, g, bo)
        lib.ring(f"inter_sprhub_{b.sd}", X(b.xc - .0078), X(b.xc + .0078), .0255, bo, seg=40, mat="steel_gear", asm=g)
        T.clip_ring(f"inter_circlip_{b.sd}", X(b.xc + (.0088 if b.sd == "R" else -.0088)), (1, 0, 0), .0168, g, mat="steel", w=.0009)      # 44
    T.clip_ring("inter_circlip45", X(2.7985), (1, 0, 0), .0080, a, mat="steel", w=.0007)
    lib.box("inter_key43B", X_CHAIN["R"] - .0065, X_CHAIN["R"] + .0060, -.0020, .0020, Z_INTER + .0140, Z_INTER + .0186, mat="steel", asm=a)
    for k in range(3):
        t = 2 * math.pi * k / 3 + .5
        T.bolt(f"inter_screw{k}", (2.9031, .0300 * math.cos(t), Z_INTER + .0300 * math.sin(t)), (1, 0, 0), .010, a, mat="steel_dark", h=.0045, shank=.0030, L=.0100)
    lib.lathe("inter_stopper48", [(0, 0), (.0086, 0), (.0086, .0120), (.0040, .0120), (.0040, .0040), (0, .0040)], origin=X(2.9672), axis=(1, 0, 0), seg=30, mat="zinc", asm=a)
    T.clip_ring("inter_circlip49", X(2.9812), (1, 0, 0), .0084, a, mat="steel", w=.0008)
    m = T_asm("inter_bearings", "Intermediate shaft bearings", e, {"Quantity": "2 pairs of shells"}, (0, 0, -1))
    for sd, s in (("L", -1), ("R", 1)):
        half_shell(f"inter_bearing_f_{sd}", X(2.8080), (1, 0, 0), s, .0116, .0135, .0118, m)             # 47
        half_shell(f"inter_bearing_r_{sd}", X(2.9600), (1, 0, 0), s, .0131, .0153, .0148, m, flange=.0192)     # 46 with collars


# --------------------------------------------------------------------------------------------------- chain housings
def inset(P, g):
    """Closed outline (u, w) moved g inwards, the same number of points."""
    P = np.array(P, float)
    a = np.roll(P, 1, 0)
    c = np.roll(P, -1, 0)
    if ((P[:, 0] * c[:, 1] - c[:, 0] * P[:, 1]).sum()) < 0:
        g = -g
    t0, t1 = P - a, c - P
    t0 /= np.linalg.norm(t0, axis=1, keepdims=True)
    t1 /= np.linalg.norm(t1, axis=1, keepdims=True)
    n0, n1 = np.stack([-t0[:, 1], t0[:, 0]], 1), np.stack([-t1[:, 1], t1[:, 0]], 1)
    m = n0 + n1
    m /= np.maximum((m * n0).sum(1, keepdims=True), .35)
    return [tuple(v) for v in P + m * g]


def rim_at(deg, r=.0570):
    return (CAM_W[0] + r * math.cos(math.radians(deg)), CAM_W[1] + r * math.sin(math.radians(deg)))


# nuts of the chain covers [S 103-05/6, 7, sheared by the slant of the drawing, 1.85 px/mm across and 2.05 up; five of them agree with BaT-165 No 301 within 8 mm]
RIM_ST = {"L": ((.1615, -.1365), (.2300, -.1285), (.2910, -.1085), (.3430, -.0790), rim_at(-25), rim_at(32), (.3130, .0480), (.2500, .0460), (.1615, .0060), (.1615, -.0790)),
          "R": ((.1615, -.1270), (.2115, -.1595), (.2760, -.1190), (.3290, -.0815), rim_at(-42), rim_at(-3), rim_at(50), (.3060, .0475), (.2330, .0360), (.1615, .0100), (.1615, -.0690))}
YC = Y_CHEST + .0005


def outline(sd, g=0.0):
    """Rear rim of the chain housing in (u, w), g mm inside [S 103-05; F BaT-165 No 300, 301]."""
    if sd == "L":
        P = [(YC, -.1450), (.1720, -.1450), (.2320, -.1362), (.2940, -.1162), (.3490, -.0868)] + [rim_at(q, .0635) for q in np.linspace(-38, 96, 24)] + [(.2360, .0512), (.2000, .0385), (YC, .0120)]
    else:
        P = [(YC, -.1365), (.1660, -.1365), (.1960, -.1665), (.2110, -.1682), (.2228, -.1650), (.2713, -.1265), (.3345, -.0880)] + [rim_at(q, .0640) for q in np.linspace(-44, 100, 24)] + [(.2330, .0440), (.1650, .0205), (YC, .0195)]
    return inset(P, g) if g else P


RIM = {k: X_CHEST[k][1] + .0005 for k in "LR"}               # behind the joint with the crankcase; the photographs give nuts about 11 further forward
H_COV = .0268


def chain_case(b, e):
    s, sd = b.s, b.sd
    x0, x1 = X_CHEST[sd]
    xw = b.x1 + .0007                                       # the wall bears on the camshaft housing, gasket 103-10/29 between them
    xr = RIM[sd]
    a = T_asm(f"chain_case_{sd}", f"Timing chain housing, {b.name}", e, {"Material": "aluminium"}, (0, s, 0))
    q = lambda v: f"cs{sd}_{v}"                                                                           # noqa: E731
    out, inn = outline(sd), outline(sd, .0045)
    up = sorted((u, w) for u, w in out if w > -.02 and u < .25)
    top = lambda u: float(np.interp(u, [v[0] for v in up], [v[1] for v in up]))                           # noqa: E731
    P = [lib.prism(q("wall"), b.yz(out), "YZ", xw, xr, holes=[b.yz(inn)])]
    P.append(lib.prism(q("front"), b.yz(out), "YZ", xw, xw + .0055))
    P.append(lib.prism(q("fl"), [(max(p, xw), ZC + r) for p, r in chest_outline(sd)], "XZ", *sorted((s * YC, s * (Y_CHEST + .0100)))))
    P.append(lib.prism(q("toe"), b.yz([(YC, -.1655), (Y_CHEST + .0100, -.1655), (.1850, -.1420), (.1850, -.1300), (YC, -.1300)]), "YZ", x0 + .0015, x1 - .0015))
    P.append(lib.prism(q("neck"), b.yz([(YC, .0780)] + [(u, top(u) - .0010) for u in (YC, .1650, .1800, .1950, .2100)] + [(.2100, top(.21) + .0110), (.1800, .0600), (.1680, .0780)]), "YZ", x0 + .0015, x0 + .0305))      # the tall frame of the joint runs on above the rim
    P.append(lib.cyl(q("bore"), b(xw, *CAM_W), b(min(xw + .0220, b.xc - .0112), *CAM_W), .0440, seg=48))
    st = RIM_ST[sd]
    for k, p in enumerate(st):
        P.append(lib.cyl(q(f"b{k}"), b(xr - .0260, *p), b(xr, *p), .0078, seg=18))
    P.append(lib.cyl(q("post"), b(xw, *POST[sd]), b(xw + .0110, *POST[sd]), .0170, seg=28))
    P.append(lib.cyl(q("stud"), b(xw, *STUDP[sd]), b(X_CHAIN[sd] + .0170 if sd == "R" else xw + .0120, *STUDP[sd]), .0095, seg=24))
    for k, (p0, p1) in enumerate((((.2350, .0200), (.2080, -.1050)), ((.2450, .0200), (.2750, -.1050))) if sd == "L" else (((.2500, -.0800), (.2750, .0100)),)):
        P.append(T.spine(q(f"rb{k}"), [(b(xw + .0070, *p0), .0022, .0045), (b(xw + .0070, *p1), .0022, .0045)], up=(1, 0, 0), n=4, k=12))
    # upright shelf for the engine tin along the front edge, its outer end curved down, with a drilled lug
    P.append(lib.prism(q("shelf"), b.yz([(.1600, .0100), (.1600, .0700), (.3100, .0700), (.3300, .0660), (.3460, .0560), (.3500, .0420), (.3200, .0300)]), "YZ", xw, xw + .0045))
    P.append(lib.box(q("lug"), xw, xw + .0120, *sorted((s * .2380, s * .2520)), ZC + .0350, ZC + .0680))
    cut = [lib.prism("cut" + q("win"), [(p, ZC + r) for p, r in chest_window(sd)], "XZ", *sorted((s * .1400, s * .1625))), lib.cyl("cut" + q("cam"), b(xw - .02, *CAM_W), b(xw + .05, *CAM_W), .0349, seg=64), lib.cyl("cut" + q("cam2"), b(xw + .0040, *CAM_W), b(xw + .05, *CAM_W), .0380, seg=64),
           lib.box("cut" + q("in"), x0 - .03, xr + .03, *sorted((s * .10, s * YC)), ZC - .2, ZC + .12), lib.cyl("cut" + q("post"), b(xw - .001, *POST[sd]), b(xw + .02, *POST[sd]), .0094, seg=28),
           lib.cyl("cut" + q("lug"), b(xw - .01, .2450, .0600), b(xw + .02, .2450, .0600), .0033, seg=14)]
    # the hollow behind the joint: the chain runs through it
    if sd == "L":                                           # flat scallop over the exhaust adapter [E]
        cut.append(lib.cyl("cut" + q("exh"), (2.8200, -.2115, .2392), (2.8700, -.2176, .2320), .0402, seg=72))
    if sd == "L":                                           # hollow under the bowl of the distributor
        cut.append(lib.cyl("cut" + q("bowl"), DIST(.1200), DIST(.2000), .0445, seg=56))
    hol = lib.prism("cut" + q("hol"), b.yz([(Y_CHEST + .0098, -.1330), (.1900, -.1330)] + [(u, top(u) - .0048) for u in (.1900, .1800, .1650, Y_CHEST + .0098)]), "YZ", xw + .0055, xr + .01)
    cut.append(hol)
    for k, (x, w) in enumerate(CHEST_STUDS(sd)):
        cut.append(lib.cyl("cut" + q(f"fh{k}"), b(x, Y_CHEST - .01, w), b(x, Y_CHEST + .0150, w), .0045, seg=14))
        if k in (1, 3):                                     # the dowel sleeves stand in both parts
            cut.append(lib.cyl("cut" + q(f"dow{k}"), b(x, Y_CHEST - .01, w), b(x, Y_CHEST + .0049, w), .0062, seg=24))
        cut.append(lib.cyl("cut" + q(f"fn{k}"), b(x, Y_CHEST + .0108, w), b(x, Y_CHEST + .0290, w), .0088, seg=22))
    T.cast(f"chain_case_{sd}_body", P, a, "case_alu", voxel=.0020, it=4, cut=cut)
    T.pl(f"chain_case_gasket_{sd}", chest_outline(sd, -.0002), (0, s * (Y_CHEST + .0001), ZC), (1, 0, 0), (0, 0, 1), 0, .0004, n=(0, s, 0),
         holes=[chest_window(sd)] + [lib.circle2d(x, w, .0045, 10) for x, w in CHEST_STUDS(sd)], mat="gasket", asm=a, bevel=0)
    for k, (x, w) in enumerate(CHEST_STUDS(sd)):
        T.nut(f"chain_case_nut_{sd}{k}", b(x, Y_CHEST + .0109, w), (0, s, 0), .013, a, h=.0065, bore=.0040, washer=.0080)
    lib.cyl(f"chain_case_post_{sd}", b(xw + .0010, *POST[sd]), b(xr + .0040, *POST[sd]), .0093, seg=32, edge=.0010, mat="steel_brushed", asm=a)
    T.thread(f"chain_case_stud_{sd}", b(xw + .0100, *STUDP[sd]), b(X_CHAIN[sd] + .0415, *STUDP[sd]), .0040, a, "zinc")
    for k, p in enumerate(st):
        T.thread(f"chain_case_st_{sd}{k}", b(xr - .012, *p), b(xr + .0170, *p), .0030, a, "zinc", seg=14)
    # lid 6 / 7 with gasket 8 / 9
    c = T_asm(f"chain_cover_{sd}", f"Timing chain cover, {b.name}", e, None, (1, 0, 0))
    gk = lib.prism(f"chain_cover_gasket_{sd}", b.yz(out), "YZ", xr + .0001, xr + .0005, holes=[b.yz(lib.circle2d(*p, .0034, 10)) for p in st] + [b.yz(lib.circle2d(*POST[sd], .0098, 28))], mat="gasket", asm=c)
    T.safe_cut(gk, [lib.prism(f"cutgk{sd}", b.yz(outline(sd, .0145)), "YZ", xr - .01, xr + .01)], keep=.05)
    q = lambda v: f"cc{sd}v_{v}"                                                                          # noqa: E731
    z0, H = xr + .0005, H_COV
    P = [lib.prism(q("rim"), b.yz(out), "YZ", z0, z0 + .0060, holes=[b.yz(outline(sd, .0140))])]
    dome = lib.loft(q("dome"), [[(x, *p) for p in b.yz(outline(sd, g))] for x, g in ((z0 + .001, .0115), (z0 + H - .005, .0125), (z0 + H - .001, .0150), (z0 + H, .0185))])
    hol = lib.loft("cut" + q("in"), [[(x, *p) for p in b.yz(outline(sd, g))] for x, g in ((z0 - .002, .0155), (z0 + H - .0042, .0165))])
    P.append(dome)
    for k, p in enumerate(st):
        P.append(lib.cyl(q(f"e{k}"), b(z0, *p), b(z0 + .0120, *p), .0082, seg=22))
    # raised column over the tensioner, shelf of the tin across the whole width, dome, bosses of sender and plugs
    K, ax = np.array(PAD[sd]), np.array(TEN_AX[sd])
    g0, g1 = K + ax * .018, K + ax * .068
    zi = z0 + H - .0036                                     # room of the tensioner, its pin and its stud
    for nm, c0, x9, r9 in (("po2", POST[sd], zi + .0038, .0147),):
        P.append(lib.cyl(q("w" + nm), b(z0, *c0), b(x9, *c0), r9, seg=30))
    P.append(T.spine(q("ten"), [(b(z0 + H - .003, *g0), .0130, .0080), (b(z0 + H - .001, *g1), .0145, .0095)], up=(1, 0, 0), n=2.6))
    wsh, ush = (-.0445, (.1600, .3640)) if sd == "L" else (-.0250, (.1600, .3700))                         # [F BaT-165 No 301: left at .367]
    P.append(lib.box(q("shelf"), z0 + .004, z0 + H + .0140, *sorted((s * ush[0], s * ush[1])), ZC + wsh, ZC + wsh + .0035))
    ball = (.2820, -.0640) if sd == "L" else (.2320, -.1400)
    P.append(lib.sphere(q("ball"), b(z0 + H - .0020, *ball), .0125, seg=28, rings=16))
    sen, plg = ((.2330, .0065), (.3420, .0030)) if sd == "L" else ((.3500, .0200), (.2790, -.0720))
    P.append(lib.cyl(q("sen"), b(z0 + .004, *sen), b(z0 + H + .0040, *sen), .0125, seg=28))
    P.append(lib.cyl(q("plg"), b(z0 + .004, *plg), b(z0 + H + .0030, *plg), .0110, seg=28))
    T.safe_cut(P[1], [hol])
    cut = [lib.cyl("cut" + q(f"h{k}"), b(z0 - .01, *p), b(z0 + .04, *p), .0035, seg=14) for k, p in enumerate(st)]
    cut += [lib.cyl("cut" + q(f"hn{k}"), b(z0 + .0120, *p), b(z0 + .06, *p), .0078, seg=20) for k, p in enumerate(st)]
    cut.append(lib.loft("cut" + q("in2"), [[(x, *p) for p in b.yz(outline(sd, g))] for x, g in ((z0 - .002, .0155), (z0 + H - .0042, .0165))]))
    cut.append(lib.cyl("cut" + q("po2"), b(z0 - .0023, *POST[sd]), b(zi + .0004, *POST[sd]), .0112, seg=30))
    cut += [lib.cyl("cut" + q(f"sh{k}"), b(z0 + H + .0080, u, wsh - .01), b(z0 + H + .0080, u, wsh + .02), .0033, seg=14) for k, u in enumerate((ush[0] + .0120, ush[1] - .0120))]
    cut.append(lib.cyl("cut" + q("plg"), b(z0 + H - .0010, *plg), b(z0 + H + .02, *plg), .0076, seg=24))
    T.cast(f"chain_cover_{sd}_body", P, c, "case_alu", voxel=.0016, it=4, cut=cut)
    for k, p in enumerate(st):
        T.nut(f"chain_cover_nut_{sd}{k}", b(z0 + .0121 + (.0050 if sd == "R" and k == 1 else 0), *p), (1, 0, 0), .010, c, h=.0060, bore=.0030, washer=.0062, stud=.002, nyloc=True)
    if sd == "L":                                           # screw plug with a hexagon head, round lid 10 on the right cover
        T.bolt(f"chain_cover_lid_{sd}", b(z0 + H + .0030, *plg), (1, 0, 0), .017, c, h=.0060, washer=.0105, shank=.0070, L=.0040)
    else:
        lib.lathe(f"chain_cover_lid_{sd}", [(0, 0), (.0074, 0), (.0074, .0030), (.0060, .0034), (0, .0034)], origin=b(z0 + H - .0008, *plg), axis=(1, 0, 0), seg=28, mat="zinc", asm=c)                   # 10
    t = T_asm(f"chain_cover_sensor_{sd}", "Oil temperature switch" if sd == "L" else "Oil temperature sender", c, None, (1, 0, 0))
    p = Vector(b(z0 + H + .0040, *sen))
    X = Vector((1, 0, 0))
    lib.ring(f"ccsens_ring_{sd}", p, p + X * .0015, .0095, .0072, seg=26, mat="copper", asm=t)
    T.bolt(f"ccsens_hex_{sd}", p + X * .0015, X, .017, t, mat="brass", h=.0065, shank=.0068, L=.0160)
    lib.cyl(f"ccsens_iso_{sd}", p + X * .0080, p + X * .0145, .0066, seg=22, mat="plastic_black" if sd == "L" else "brass", asm=t)
    for w in ((-1, 1) if sd == "L" else (0,)):
        lib.box(f"ccsens_bl_{sd}{w}", p.x + .0145, p.x + .0225, p.y + w * .0030 - .0004, p.y + w * .0030 + .0004, p.z - .0030, p.z + .0030, mat="brass", asm=t)


def build():
    e = root()
    banks = [Bank("L"), Bank("R")]
    ph = []
    for b in banks:
        for k in range(3):
            head(b, k, e)
        cam_housing(b, e)
        return_tubes(b, e)
        covers(b, e)
        g = camshaft(b, e)
        rockers(b, e)
        _, p = timing(b, e, g)
        ph.append(p)
        chain_case(b, e)
    intermediate(e, banks, ph)
