"""Porsche 911 SC (1983, USA), engine 930/16: exhaust system with catalytic converter, heat exchangers, heater control boxes.

Catalogue sections 202-00, 202-20. The places are triangulated from two photos of a stock 1983 car with fitted cameras
(BaT-165 No 287, 295, 300, 301: +-1..2 cm), the shapes come from the catalogue's figures. The exchanger is one part number
for both sides, so it is one function set twice, not mirrored.
"""
import math

import numpy as np
from mathutils import Vector

from carkit import lib
from . import kit as T
from .engine_case import T_asm, root
from .engine_fan import sheet, resample
from .engine_head import EXS, ex_flange
from .engine_intake import worm, lbox
from . import spec as SP
from .spec import CYL_X, X_CASE_R

YP = .2440                                                   # exhaust ports of the heads
ZF = .3270                                                   # upper face of the exchangers' flanges, 1 mm gasket above it
FL = (2.3720, -.1310, .2035)                                   # flange of the three pipes: x, r (from the ports' line), z in the left exchanger's frame
UP = (2.4960, -.3620, .2430)                                 # upper inlet of the converter, for the pipe from the right bank [F 300, 301]
CAT = (-.4625, .2850)                                        # axis of the converter y, z
MUF = (3.1100, .3220)                                        # axis of the silencer x, z
TRI = [(.0400 * math.cos(math.radians(a)), .0400 * math.sin(math.radians(a))) for a in (90, 210, 330)]


def tri_at(r):
    return [(u * r / .04, v * r / .04) for u, v in TRI]


def tri(c=(0, 0), r=.0400, e=.0115, n=8, k=1.0):
    """Outline of a triangular flange, apex up: three ears joined by straight sides."""
    P = []
    for a in (90, 210, 330):
        m = (r * math.cos(math.radians(a)), r * math.sin(math.radians(a)))
        P += [(c[0] + m[0] + e * math.cos(q), c[1] + m[1] + e * math.sin(q)) for q in np.linspace(math.radians(a - 60), math.radians(a + 60), n)]
    return P


RL = .0432                                                   # bolt circle of the exchangers' own flanges [F: photo 287], the others .0400


def flange_y(name, c, y0, y1, hole, asm, mat="exh_steel", oval=0.0, e=.0115, r=.0400):
    """Triangular flange in a plane across the car."""
    hs = [[(c[0] + u, c[1] + v) for u, v in T.rounded(hole + oval, hole, 2.4, 40)]] + [lib.circle2d(c[0] + u * r / .04, c[1] + v * r / .04, .0043, 16) for u, v in TRI]
    return lib.prism(name, tri(c, r=r, e=e), "XZ", y0, y1, holes=hs, mat=mat, asm=asm, bevel=.0008)


def flange_bolts(tagname, c, y0, y1, asm, head=-1, L=.0400, r=.0400):
    """15, 16: screws M8 x 40 with lock nuts; head: side of the screw heads."""
    for k, (u, v) in enumerate(tri_at(r)):
        a, b = (y0, y1) if head < 0 else (y1, y0)
        d = (0, head, 0)
        T.bolt(f"{tagname}_b{k}", (c[0] + u, a, c[1] + v), d, .013, asm, h=.0053, shank=.0040, L=L)
        T.nut(f"{tagname}_n{k}", (c[0] + u, b, c[1] + v), (0, -head, 0), .013, asm, h=.0080, bore=.0040, washer=.0083, nyloc=True)


# --------------------------------------------------------------------------------------------------- heat exchangers
EDGE = np.array([                                            # x, inner edge, outer edge (r), top, bottom of the shell, seam of the halves [F 295, 301: outline traced with a joint camera fit]
    (2.3660, .0450, .0220, .2050, .1720, .1780), (2.3720, .0600, .0080, .2120, .1690, .1785), (2.3860, .0840, -.0040, .2210, .1670, .1800), (2.4100, .1060, -.0120, .2290, .1670, .1870),
    (2.4400, .1250, -.0180, .2330, .1690, .1960), (2.4750, .1360, -.0220, .2340, .1720, .2060), (2.5000, .1440, -.0240, .2360, .1750, .2095), (2.5200, .1490, -.0260, .2640, .1780, .2135), (2.5500, .1510, -.0280, .2770, .1840, .2180),
    (2.5850, .1500, -.0290, .2785, .1910, .2205), (2.6220, .1380, -.0300, .2785, .1960, .2235), (2.6620, .1110, -.0320, .2785, .1990, .2270), (2.6950, .0890, -.0350, .2790, .2000, .2315),
    (2.7310, .0740, -.0370, .2800, .2020, .2365), (2.7700, .0690, -.0370, .2790, .2030, .2380), (2.8000, .0680, -.0270, .2785, .2045, .2395), (2.8160, .0670, -.0020, .2785, .2050, .2400)])
# at the ports: box under the head 54 each way, top .2785, bottom .1995; beside it a flat duct, top about 18 above the seam [D: factory cross-section]
COL = (.0325, .2400)                                         # collar at the rear: r, z


def edge(x):
    return [float(np.interp(x, EDGE[:, 0], EDGE[:, i])) for i in range(1, 6)]


def shell_curve(x, k=84):
    a, b, zt, zb, zm = edge(x)
    m, w = (a + b) / 2, (a - b) / 2
    out = []
    for t in np.linspace(0, 2 * math.pi, k, endpoint=False):
        g = math.cos(t)                                      # evenly along r on the flat sides, close together round the ends
        r = m + w * g
        q = math.copysign(math.sqrt(max(0.0, 1 - abs(g) ** (2 / .62))), math.sin(t))
        h = abs(q) ** .72
        z = zm + ((zt - zm) if q > 0 else (zb - zm)) * h
        # pressed relief: a wavy valley between the row of holes and the bulge underneath, hollows between the ports on top
        f = math.exp(-((x - 2.62) / .16) ** 4)
        if q < 0:
            v = .0620 + .0130 * math.sin(2 * math.pi * (x - 2.560) / .1180)
            z += .0095 * f * abs(q) * math.exp(-((r - v) / .0170) ** 2)
        else:
            near = min(abs(x - c_) for c_ in CYL_X["L"])
            z -= (.0040 + .0060 * min(1.0, max(0.0, (r - .020) / .040))) * f * q * (1 - math.exp(-(near / .0360) ** 4))
            low = zm + .0165                                 # step down to the flat duct
            if zt > low:
                v = min(1.0, max(0.0, (r - .0480) / .0200))
                z = min(z, zt + (low - zt) * v * v * (3 - 2 * v))
        out.append((r, z))
    return out


def exchanger(e, sd):
    s, dx = (-1, 0.0) if sd == "L" else (1, .0590)
    yc = s * YP
    p = lambda x, r, z: Vector((x + dx, yc + r, z))                                                   # noqa: E731
    a = T_asm(f"heat_exchanger_{sd}", f"Heat exchanger, {'left' if s < 0 else 'right'}", e, {"Role": "exhaust manifold and cabin heater", "Same part": "left and right"}, (0, 0, -1))
    xs = np.concatenate([np.linspace(2.3665, 2.3950, 8), np.linspace(2.4040, 2.7960, 47), np.linspace(2.8020, 2.8180, 6)])
    sh = lib.loft(f"hx{sd}_shell", [[tuple(p(x, r, z)) for r, z in shell_curve(x)] for x in xs], mat="exh_shell", asm=a, smooth=60)
    # access holes under the inner studs, bore of the rear collar
    cut = [lib.cyl(f"cut_h{k}", p(x + EXS[0], EXS[1], .150), p(x + EXS[0], EXS[1], .320), .0095, seg=28) for k, x in enumerate(CYL_X["L"])]
    cut.append(lib.cyl("cut_col", p(2.7850, COL[0], COL[1]), p(2.8400, COL[0], COL[1]), .0325, seg=40))
    T.safe_cut(sh, cut, keep=.5)
    for k, x in enumerate(CYL_X["L"]):                       # flanged rims of the holes
        zz = min(z for r, z in shell_curve(x + EXS[0], 120) if abs(r - EXS[1]) < .010)
        lib.lathe(f"hx{sd}_rim{k}", [(.0095, 0), (.0118, .0002), (.0118, .0016), (.0109, .0030), (.0109, .0200), (.0095, .0200)], origin=p(x + EXS[0], EXS[1], zz - .0006), axis=(0, 0, 1), seg=32, closed=True, mat="exh_shell", asm=a)
    # seam flange round the shell, it falls towards the nose
    xx = list(np.linspace(2.3660, 2.8160, 60))
    A = [(x, edge(x)[0], edge(x)[4]) for x in xx] + [(x, edge(x)[1], edge(x)[4]) for x in reversed(xx)]
    n = len(A)
    G = []
    for i in list(range(n)) + [0]:
        u, v = A[(i - 1) % n], A[(i + 1) % n]
        d = Vector((v[0] - u[0], v[1] - u[1])).normalized()
        G.append([p(A[i][0] - d.y * o, A[i][1] + d.x * o, A[i][2]) for o in (-.0030, .0010, .0060)])
    sheet(f"hx{sd}_seam", G, .0024, "exh_shell", a, up=(0, 0, 1))
    lib.ring(f"hx{sd}_collar", p(2.8160, *COL), p(2.8360, *COL), .0345, .0328, seg=48, mat="exh_shell", asm=a)
    # ports: flange, stub with a flared foot
    for k, x in enumerate(CYL_X["L"]):
        q = p(x, 0, 0)
        lib.prism(f"hx{sd}_fl{k}", ex_flange(q.x, q.y), "XY", ZF - .0100, ZF, holes=[lib.circle2d(q.x, q.y, .0178, 32)] + [lib.circle2d(q.x + i * EXS[0], q.y + i * EXS[1], .0044, 16) for i in (-1, 1)], mat="exh_steel", asm=a, bevel=.0010)
        zt = max(z for r, z in shell_curve(x, 120) if abs(r) < .015)
        lib.lathe(f"hx{sd}_stub{k}", [(.0178, ZF - .0060), (.0208, ZF - .0060), (.0208, zt + .0110), (.0222, zt + .0060), (.0262, zt + .0015), (.0268, zt - .0060), (.0178, zt - .0060)], origin=(q.x, q.y, 0), axis=(0, 0, 1), seg=44, closed=True, mat="exh_steel", asm=a)
        # 31 gasket, 32 hex nut outside, 33 socket head nut above the access hole
        lib.prism(f"hx{sd}_31{k}", ex_flange(q.x, q.y), "XY", ZF, ZF + .0010, holes=[lib.circle2d(q.x, q.y, .0180, 32)] + [lib.circle2d(q.x + i * EXS[0], q.y + i * EXS[1], .0044, 16) for i in (-1, 1)], mat="gasket", asm=a, bevel=0)
        T.nut(f"hx{sd}_32{k}", (q.x - EXS[0], q.y - EXS[1], ZF - .0100), (0, 0, -1), .013, a, h=.0065, bore=.0041, mat="zinc")
        m = (q.x + EXS[0], q.y + EXS[1], ZF - .0100)
        lib.lathe(f"hx{sd}_33{k}", [(.0041, 0), (.0066, 0), (.0066, .0168), (.0060, .0175), (.0036, .0175), (.0036, .0110), (.0041, .0100)], origin=m, axis=(0, 0, -1), seg=26, closed=True, mat="zinc", asm=a)
        lib.lathe(f"hx{sd}_33h{k}", [(.0034, .0105), (.0050, .0105), (.0050, .0177), (.0034, .0177)], origin=m, axis=(0, 0, -1), seg=6, closed=True, mat="steel_dark", asm=a, smooth=20)
    # three pipes from the front of the shell to the flange
    fx, fr, fz = FL
    P = []
    for i, st in enumerate((
            [((2.4080, .0300, .1990), .0205), ((2.3980, -.0300, .2020), .0200), ((2.3720, -.0850, .2060), .0175), ((fx - .0150, fr + .0040, fz - .0005), .0165)],
            [((2.4520, .0300, .2090), .0205), ((2.4380, -.0300, .2130), .0200), ((2.3960, -.0850, .2120), .0175), ((fx + .0030, fr + .0040, fz + .0050), .0150)],
            [((2.4970, .0300, .2000), .0205), ((2.4660, -.0300, .2020), .0195), ((2.4120, -.0850, .2055), .0175), ((fx + .0150, fr + .0040, fz - .0005), .0165)])):
        P.append(T.spine(f"p{i}", [(p(*c), r, r) for c, r in st], n=2, k=28, up=(0, 0, 1)))
    lp = T.cast(f"hx{sd}_pipes", P, a, "exh_steel", voxel=.0016, it=3)
    T.safe_cut(lp, [lib.box("cut_flat", fx + dx - .06, fx + dx + .06, yc + fr - .05, yc + fr + .0008, fz - .06, fz + .06)], keep=.5)          # flush with the sealing face
    T.safe_cut(lp, [T.spine("cut_fl", [(p(fx, fr - .006, fz), .0282, .0144), (p(fx + .010, fr + .030, fz), .0275, .0130)], n=2.4, k=28)], keep=.5)
    y = yc + fr
    c = (fx + dx, fz)
    flange_y(f"hx{sd}_flange", c, y, y + .0095, .0168, a, oval=.0118, e=.0125, r=RL)
    # horn that carries the warm air to the control box: flat at the shell, round at the top
    st = [((2.4120, .0360, .2200), .0420, .0130), ((2.4000, .0340, .2560), .0470, .0160), ((2.3780, .0270, .3000), .0450, .0185), ((2.3640, .0150, .3480), .0380, .0230), ((2.3530, .0060, .3880), .0310, .0282), ((2.3400, .0020, .4070), .0298, .0298)]          # the mouth looks forwards, over the half shaft; on the right it stands in front of the oil cooler [F 287, engine from the flywheel side]
    hb = T.spine(f"hx{sd}_horn", [(p(*c_), u, v) for c_, u, v in st], n=2.6, k=44, up=(1, 0, 0), mat="exh_shell", asm=a, smooth=60)
    d = (p(*st[-1][0]) - p(*st[-2][0])).normalized()
    t = p(*st[-1][0])
    T.safe_cut(hb, [T.spine("cut_horn", [(p(*c_), u - .0024, v - .0024) for c_, u, v in st[-3:]] + [(t + d * .004, .0274, .0274)], n=2.6, k=44, up=(1, 0, 0))], keep=.3)
    o = T.spine(f"hx{sd}_panel", [(p(c_[0] + v * .94, c_[1], c_[2]), u * .62, .0028) for (c_, u, v) in st[1:4]], n=2.4, k=30, up=(1, 0, 0), mat="exh_shell", asm=a, smooth=60)
    for q in (-1, 1):                                        # welded edges of its two halves
        T.spine(f"hx{sd}_hs{q}", [(p(c_[0], c_[1] + q * (u + .0015), c_[2]), .0022, .0016) for (c_, u, v) in st[1:5]], n=3, k=10, up=(1, 0, 0), mat="exh_shell", asm=a)
    return a


def gasket13(name, c, y, asm):
    flange_y(name, c, y, y + .0010, .0172, asm, mat="gasket", oval=.0122, e=.0122, r=RL)


# --------------------------------------------------------------------------------------------------- 27 adapters, 28 clamps, 29 flexible pipe
def adapter(e, sd):
    s, dx = (-1, 0.0) if sd == "L" else (1, .0590)
    a = T_asm(f"hx_adapter_{sd}", f"Heat exchanger adapter, {'left' if s < 0 else 'right'}", e, None, (1, 0, -.4))
    c0 = Vector((2.8260 + dx, s * YP + COL[0], COL[1]))
    if s < 0:                                                # turned outboard, the flexible pipe follows it [F 300, 301]
        P = [c0, (2.8440, -.2115, .2375), (2.8620, -.2165, .2320), (2.8790, -.2335, .2320), (2.8880, -.2560, .2380), (2.8940, -.2780, .2440), (2.9000, -.3000, .2530)]
    else:
        P = [c0, (2.8920, .2765, .2400), (2.8985, .2765, .2400), (2.9060, .2768, .2400), (2.9190, .2845, .2378), (2.9340, .3020, .2440), (2.9410, .3235, .2580), (2.9385, .3490, .2775), (2.9335, .3690, .2885), (2.9300, .3830, .2980)]
    Q = [Vector(q) for q in T.smooth_path([tuple(q) for q in P], 8)]
    S_ = np.cumsum([0.0] + [(Q[i + 1] - Q[i]).length for i in range(len(Q) - 1)])
    rr = [.0366 - (.0066 * min(1.0, max(0.0, (float(q) - float(S_[-1]) + .0330) / .0130)) if s > 0 else 0.0) for q in S_]      # right: drawn in to 60, the fabric hose is pushed over it [E]
    lib.tube(f"had{sd}_body", [tuple(q) for q in Q], rr, seg=44, cap=False, mat="exh_steel", asm=a, smooth=70)
    lib.tube(f"had{sd}_bore", [tuple(q) for q in Q], [q - .0016 for q in rr], seg=44, cap=False, mat="exh_dark", asm=a, smooth=70)
    for k, (q, d, r_) in enumerate(((Q[0], Q[0] - Q[1], rr[0]), (Q[-1], Q[-1] - Q[-2], rr[-1]))):
        d = d.normalized()
        lib.ring(f"had{sd}_lip{k}", q - d * .0005, q + d * .0004, r_, r_ - .0016, seg=44, mat="exh_steel", asm=a)
    # weld seams of the two halves on the bend
    mid = Q[10:-8] if s < 0 else [q for q, t_ in zip(Q, S_) if .0350 < t_ < S_[-1] - .0360]
    for q in (-1, 1):
        pts = []
        for i, m in enumerate(mid):
            d = (mid[min(i + 1, len(mid) - 1)] - mid[max(i - 1, 0)]).normalized()
            n = Vector((0, 0, 1)) - d * d.z
            pts.append(tuple(m + n.normalized() * (.0370 * q)))
        T.spine(f"had{sd}_seam{q}", [(v, .0012, .0032) for v in pts[::3]], n=3, k=10, up=(0, 0, q), mat="exh_steel", asm=a)
    # 28 clamp SP 68/20: band, two bent ears, screw M8 x 35
    c = c0 + Vector((.0106, 0, 0))
    lib.ring(f"had{sd}_28", c - Vector((.0100, 0, 0)), c + Vector((.0100, 0, 0)), .0382, .0368, seg=56, mat="exh_strap", asm=a)
    v = Vector((0, s * .93, .36)).normalized() if s > 0 else Vector((0, -s * .30, .954)).normalized()      # ears up, clear of the chain housing [E]
    u = Vector((1, 0, 0)).cross(v)
    for q in (-1, 1):
        lbox(f"had{sd}_28e{q}", c + v * .0375 + u * (q * .0052), (1, 0, 0), v, (-.0100, .0100), (0, .0185), (-.0010, .0010), n=u, mat="exh_strap", asm=a)
    T.bolt(f"had{sd}_28b", c + v * .0480 + u * .0062, u, .013, a, h=.0053, washer=.0080, shank=.0040, L=.0260)
    T.nut(f"had{sd}_28n", c + v * .0480 - u * .0062, -u, .013, a, h=.0065, bore=.0040)
    return a, Q


# under the chain case, behind the converter's tapered end and up [F 300, 301: clamp (2.923, -.283, .237), side (2.945, -.357, .269) on its lower surface]
FLEX_L = [(2.8955, -.2835, .2463), (2.9000, -.3000, .2530), (2.9140, -.3300, .2630), (2.9300, -.3560, .2800), (2.9465, -.3800, .3010), (2.9515, -.3995, .3290), (2.9470, -.4140, .3600), (2.9400, -.4200, .3880), (2.9320, -.4200, .4100)]


def flexible(e):
    """29 corrugated aluminium pipe from the left adapter up through the tins, 30 its clamps."""
    a = T_asm("hx_flexible_pipe", "Flexible pipe", e, {"Material": "aluminium", "Bore": "60 mm"}, (0, -1, .4))
    P = np.array(T.smooth_path(FLEX_L, 14))
    L = float(np.linalg.norm(P[1:] - P[:-1], axis=1).sum())
    n = int(L / .0034) * 4 + 1
    P = resample(P, n)
    f = (0, .8, 1, .8)
    ro = lambda i: (.0392 - .0014 * f[i % 4])                                                         # noqa: E731
    lib.tube("hfx_out", [tuple(q) for q in P], [ro(i) if i < 26 else max(ro(i) - .0095 * min(1.0, max(0.0, (i - n + 60) / 40)), .0299) for i in range(n)], seg=40, cap=False, mat="alu_flex", asm=a, smooth=75)
    lib.tube("hfx_in", [tuple(q) for q in P], [(.0372 if i < 26 else max(.0372 - .0087 * min(1.0, max(0.0, (i - n + 60) / 40)), .0285)) for i in range(n)], seg=40, cap=False, mat="alu_flex", asm=a, smooth=75)
    d0, d1 = Vector(P[4] - P[0]).normalized(), Vector(P[-1] - P[-5]).normalized()
    for q, d, r0, r1 in ((Vector(P[0]), -d0, .0392, .0372), (Vector(P[-1]), d1, .0299, .0285)):
        lib.ring(f"hfx_lip{r0:.3f}", q - d * .0004, q + d * .0004, r0, r1, seg=40, mat="alu_flex", asm=a)
    worm("hfx_30a", Vector(P[12]), d0, .0394, a, to=(1, 0, -.4), mat="zinc_yellow")
    return a


# --------------------------------------------------------------------------------------------------- 17, 18 pipe from the right bank
def crossover(e):
    a = T_asm("exhaust_line", "Exhaust pipe under the engine", e, None, (0, 0, -1))
    yr = YP + FL[1]                                          # sealing face of the right exchanger
    c = (FL[0] + .0590, FL[2])
    gasket13("xl_13", c, yr - .0010, a)
    flange_y("xl_flange", c, yr - .0105, yr - .0010, .0205, a, oval=.0040, e=.0125, r=RL)
    flange_bolts("xl", c, yr - .0105, yr + .0095, a, head=1, r=RL)
    P = [(c[0], yr - .0060, FL[2]), (2.4330, .0900, .2025), (2.4370, .0700, .2013), (2.4359, .0350, .1994), (2.4350, 0, .1985), (2.4354, -.0350, .2010), (2.4400, -.0700, .2190), (2.4465, -.1000, .2420), (2.4520, -.1200, .2525), (2.4585, -.1450, .2605),
         (2.4680, -.1900, .2630), (2.4760, -.2400, .2610), (2.4900, -.2700, .2500), (UP[0] - .0002, -.2920, UP[2] + .0006), (UP[0], -.3020, UP[2]), (UP[0], -.3150, UP[2]), (UP[0], UP[1] + .0230, UP[2])]
    lib.tube("xl_pipe", T.smooth_path(P, 9), .0245, seg=40, mat="exh_steel", asm=a, smooth=70)
    # 18 compensating socket with its flange, 14 gasket, 22, 23 rings, 19 clamp halves, 20, 21 screws
    b = T_asm("exhaust_socket", "Compensating socket", e, {"Role": "takes up movement between the banks"}, (0, .5, 1))
    y1 = UP[1] + .0010
    cu = (UP[0], UP[2])
    flange_y("xs_flange", cu, y1, y1 + .0095, .0240, b)
    flange_y("xs_14", cu, UP[1], y1, .0245, b, mat="gasket", e=.0112)
    prof = [(.0245, .0060), (.0262, .0060), (.0262, .0170)]
    ny = 5
    for i in range(ny):
        y0 = .0175 + .0062 * i                               # clear of the screw heads
        prof += [(.0345, y0 + .0010), (.0352, y0 + .0021), (.0345, y0 + .0032), (.0280, y0 + .0044), (.0276, y0 + .0053)]
    prof += [(.0285, .0175 + .0062 * ny), (.0285, .0520), (.0262, .0520), (.0258, .0175)]
    lib.lathe("xs_bellows", prof, origin=(UP[0], y1, UP[2]), axis=(0, 1, 0), seg=52, closed=True, mat="exh_steel", asm=b, smooth=70)
    yk = y1 + .0560
    lib.ring("xs_23", (UP[0], yk - .0040, UP[2]), (UP[0], yk + .0060, UP[2]), .0300, .0246, seg=44, mat="gasket", asm=b)
    lib.ring("xs_22", (UP[0], yk + .0062, UP[2]), (UP[0], yk + .0076, UP[2]), .0310, .0246, seg=44, mat="exh_steel", asm=b)
    for q in (-1, 1):
        half = [(.0325 * math.cos(t), q * .0325 * math.sin(t)) for t in np.linspace(math.radians(5), math.radians(175), 26)]
        half2 = [(.0350 * math.cos(t), q * .0350 * math.sin(t)) for t in np.linspace(math.radians(175), math.radians(5), 26)]
        lib.prism(f"xs_19{q}", [(UP[0] + u, UP[2] + v) for u, v in half + half2], "XZ", yk - .0100, yk + .0100, mat="exh_steel", asm=b)
        for w, x in (("r", 1), ("f", -1)):
            lib.box(f"xs_19{q}{w}", *sorted((UP[0] + x * .0322, UP[0] + x * .0490)), yk - .0085, yk + .0085, *sorted((UP[2] + q * .0022, UP[2] + q * .0050)), mat="exh_steel", asm=b)
    for w, x in (("r", 1), ("f", -1)):
        T.bolt(f"xs_20{w}", (UP[0] + x * .0415, yk, UP[2] + .0050), (0, 0, 1), .010, b, h=.0040, shank=.0030, L=.0260)
        T.nut(f"xs_21{w}", (UP[0] + x * .0415, yk, UP[2] - .0050), (0, 0, -1), .010, b, h=.0060, bore=.0030, nyloc=True)


# --------------------------------------------------------------------------------------------------- 6 catalytic converter
def catalyst(e):
    a = T_asm("catalytic_converter", "Catalytic converter", e, {"Type": "three-way, with oxygen sensor"}, (0, -1, -.6))
    y, z = CAT
    ribs = [(.0655 - g, .0500 + .0240 * i + u) for i in range(11) for u, g in ((-.0070, 0), (-.0050, .0006), (-.0025, .0022), (0, .0026), (.0025, .0022), (.0050, .0006), (.0070, 0))]          # swaged ribs every 24 mm [F 287, 300, 301]
    lib.lathe("cat_can", [(0, .0000), (.0435, .0000), (.0435, .0080), (.0560, .0230), (.0640, .0300), (.0655, .0340), *ribs, (.0655, .3140), (.0640, .3180), (.0560, .3260), (.0420, .3400), (.0310, .3510), (.0300, .3700), (0, .3700)], origin=(2.5900, y, z), axis=(1, 0, 0), seg=72, mat="exh_steel", asm=a, smooth=50)
    for x in (2.6230, 2.9040):                               # welded rims of the can
        lib.ring(f"cat_rim{x:.2f}", (x - .0016, y, z), (x + .0016, y, z), .0668, .0640, seg=72, mat="exh_steel", asm=a)
    P = [T.spine("c0", [((FL[0], -.3800, FL[2]), .0290, .0185), ((2.3730, -.3900, .2050), .0285, .0190), ((2.3830, -.3955, .2100), .0230, .0225), ((2.4050, -.3985, .2180), .0165, .0270), ((2.4250, -.4080, .2310), .0200, .0320),
                        ((2.4550, -.4300, .2530), .0310, .0380), ((2.4950, -.4560, .2740), .0405, .0425), ((2.5450, y, z), .0432, .0432), ((2.6000, y, z), .0432, .0432)], n=2.1, k=40, up=(0, 0, 1))]      # drawn in beside the shock absorber [F 287, 295, 301]
    P.append(T.spine("c2", [((UP[0] + .0160, -.4440, .2700), .0300, .0290), ((UP[0] + .0030, -.4000, UP[2] + .0050), .0280, .0275), ((UP[0], UP[1] - .0070, UP[2]), .0270, .0270)], n=2, k=32, up=(0, 0, 1)))
    c0 = T.cast("cat_inlet", P, a, "exh_steel", voxel=.0016, it=5)
    sn = Vector((0, .42, .907)).normalized()
    T.safe_cut(c0, [lib.cyl("k2", Vector((2.5780, y, z)) + sn * .0150, Vector((2.5780, y, z)) + sn * .0480, .0092, seg=28), T.spine("k0", [((FL[0], -.3700, FL[2]), .0265, .0160), ((FL[0] + .001, -.3930, FL[2] + .002), .0255, .0160)], n=2.4, k=28), lib.cyl("k1", (UP[0], UP[1] + .0010, UP[2]), (UP[0] + .004, -.4150, UP[2] + .004), .0238, seg=36)], keep=.4)
    flange_y("cat_fl0", (FL[0], FL[2]), -YP + FL[1] - .0105, -YP + FL[1] - .0010, .0168, a, oval=.0118, e=.0125, r=RL)
    gasket13("cat_13", (FL[0], FL[2]), -YP + FL[1] - .0010, a)
    flange_bolts("cat_l", (FL[0], FL[2]), -YP + FL[1] - .0105, -YP + FL[1] + .0095, a, head=1, r=RL)
    flange_y("cat_fl1", (UP[0], UP[2]), UP[1] - .0095, UP[1], .0240, a)
    flange_bolts("cat_u", (UP[0], UP[2]), UP[1] - .0095, UP[1] + .0105, a, head=1)
    # rear flange with the thick sealing face, stands across the axis
    xr = 2.9600
    T.pl("cat_fl2", tri(), (xr, y, z), (0, 1, 0), (0, 0, 1), 0, .0100, holes=[(0, 0, .0265)] + [(u, v, .0043) for u, v in TRI], n=(1, 0, 0), mat="exh_steel", asm=a)
    # strap holders of the heat shields: hoops round the inlet pipe and the can [S 6]
    for i, (x, r) in enumerate(((2.5450, .0436), (2.6150, .0658))):
        lib.ring(f"cat_hoop{i}", (x - .0090, y, z), (x + .0090, y, z), r + .0018, r, seg=56, mat="exh_steel", asm=a)
        for v in (-.0460, .0410) if i else ():
            for up in (-1, 1):
                h = .0610 if up < 0 else .0700
                rr = math.sqrt((r + .0010) ** 2 - v * v)
                lib.box(f"cat_foot{i}{v:.2f}{up}", x - .0090, x + .0090, y + v - .0010, y + v + .0010, *sorted((z + up * (rr - .0010), z + up * h)), mat="exh_steel", asm=a)
                lib.box(f"cat_pad{i}{v:.2f}{up}", x - .0090, x + .0090, *sorted((y + v, y + v + .0180 * math.copysign(1, v))), *sorted((z + up * h, z + up * (h + .0020))), mat="exh_steel", asm=a)
    # 8 plug M18 with 6A oxygen sensor on the inlet pipe, before the ceramic body
    lib.lathe("cat_boss", [(.0092, .0380), (.0135, .0380), (.0135, .0520), (.0092, .0520)], origin=(2.5780, y, z), axis=(0, .42, .907), seg=28, closed=True, mat="exh_steel", asm=a)
    lib.lathe("cat_boss8", [(0, .0380), (.0130, .0380), (.0130, .0490), (0, .0490)], origin=(2.5780, y, z), axis=(0, -.80, .60), seg=28, mat="exh_steel", asm=a)
    n8 = Vector((0, -.80, .60))
    lib.ring("cat_8B", Vector((2.5780, y, z)) + n8 * .0490, Vector((2.5780, y, z)) + n8 * .0505, .0125, .0090, seg=28, mat="copper", asm=a)
    T.bolt("cat_8", Vector((2.5780, y, z)) + n8 * .0505, n8, .019, a, h=.0090)
    o = T_asm("oxygen_sensor", "Oxygen sensor", a, {"Length": "98 mm", "Thread": "M18"}, (0, .4, 1))
    c, d = Vector((2.5780, y, z)), Vector((0, .42, .907)).normalized()
    lib.lathe("oxs_body", [(0, .0200), (.0060, .0200), (.0060, .0420), (.0088, .0430), (.0088, .0520), (.0125, .0520), (.0125, .0535), (.0105, .0540), (.0105, .0545), (.0080, .0640), (.0075, .0650), (.0075, .0900), (.0060, .0930), (.0060, .1010), (.0040, .1030), (0, .1030)], origin=c, axis=d, seg=30, mat="steel_brushed", asm=o)
    lib.lathe("oxs_hex", [(.0060, .0540), (.0127, .0540), (.0127, .0630), (.0060, .0630)], origin=c, axis=d, seg=6, closed=True, mat="steel_brushed", asm=o, smooth=20)
    lib.cyl("oxs_boot", c + d * .0960, c + d * .1180, .0085, seg=24, mat="rubber", asm=o, edge=.002)
    W = [c + d * .1150, c + d * .1350, (2.5680, -.3970, .4400), (2.5720, -.4100, .4800), (2.5880, -.4270, .5400), (2.6000, -.4320, .6000)]
    lib.tube("oxs_lead", T.smooth_path([tuple(q) for q in W], 8), .0030, seg=10, mat="lead_dark", asm=o)
    lib.lathe("oxs_grommet", [(.0030, -.0040), (.0110, -.0040), (.0110, -.0012), (.0085, -.0010), (.0085, .0010), (.0110, .0012), (.0110, .0040), (.0030, .0040)], origin=(2.5710, -.4073, .4720), axis=(.1, -.25, .95), seg=26, closed=True, mat="rubber", asm=o)
    return a


# plan of shield 7: both edges traced in photos 287, 295, 300, 301 at the height of its floor; beside the shock absorber the outer edge is held clear of its eye
SHI = np.array([(2.2990, -.3780), (2.3150, -.3860), (2.3300, -.3900), (2.4180, -.3900), (2.4350, -.3700), (2.4730, -.3650), (2.4970, -.3750), (2.5630, -.3790), (2.6130, -.3850), (2.8540, -.3850), (2.9300, -.3940), (2.9850, -.3940)])
SHO = np.array([(2.2990, -.3930), (2.3150, -.4100), (2.3330, -.4200), (2.3480, -.4290), (2.4060, -.4310), (2.4160, -.4600), (2.4330, -.4870), (2.4620, -.5020), (2.4940, -.5140), (2.5330, -.5240), (2.5860, -.5440), (2.6240, -.5440), (2.8540, -.5410), (2.9400, -.5430), (2.9850, -.5430)])
_SL, _ST = SP.to_engine((SP.P_SHOCK_LOW[0], -SP.P_SHOCK_LOW[1], SP.P_SHOCK_LOW[2])), SP.to_engine((SP.P_SHOCK_TOP[0], -SP.P_SHOCK_TOP[1], SP.P_SHOCK_TOP[2]))
SHOCK = lambda z: tuple(_SL[i] + (_ST[i] - _SL[i]) * (z - _SL[2]) / (_ST[2] - _SL[2]) for i in (0, 1))       # noqa: E731  axis of the left rear shock absorber, radius 28


def pan_z(x):
    """Height of the floor: front part, level run, fold at 2.857, ramp up to the bracket on the rear flange [F 300, 301]."""
    return float(np.interp(x, (2.2990, 2.4500, 2.4800, 2.8540, 2.9360, 2.9850), (.1690, .1690, .1735, .1735, .1960, .1960)))


def shields(e):
    a = T_asm("cat_heat_shield_low", "Heat shield under the converter", e, None, (0, 0, -1))
    xs = np.concatenate([np.linspace(2.2990, 2.3480, 9), np.linspace(2.3550, 2.4060, 7), np.linspace(2.4160, 2.4750, 9), np.linspace(2.4830, 2.8500, 40), np.linspace(2.8580, 2.9850, 16)])
    seats = [(2.6260, CAT[0] + .0400), (2.6260, CAT[0] - .0475)]
    G = []
    for x in xs:
        i, o = float(np.interp(x, SHI[:, 0], SHI[:, 1])), float(np.interp(x, SHO[:, 0], SHO[:, 1]))
        z = pan_z(x)
        f = min(1.0, max(0.0, (x - 2.6300) / .03)) * min(1.0, max(0.0, (2.850 - x) / .03))
        hi = .0115 * min(1.0, max(0.0, (x - 2.4200) / .03))                                          # rims: none at the flange, low beside the shock absorber
        ho = .0070 + .0130 * min(1.0, max(0.0, (x - 2.4300) / .06))
        row = [(x, i + .0010, z + hi + .0006), (x, i + .0004, z + .3 * hi + .0003), (x, i - .0022, z)]
        for t in np.linspace(.04, .96, 40):
            y = i + (o - i) * t
            h = 0.0
            for r in seats:                                  # two lengthwise ribs, pressed upwards, start at the seats [S 7]
                h += .0045 * f * math.exp(-((y - r[1]) / .0070) ** 4)
            for sx, sy in seats:                             # dished seats of the screws
                q = math.hypot(x - sx, y - sy)
                h = max(h, .0070 * min(1.0, max(0.0, (.0200 - q) / .0080)))
            row.append((x, y, z + h))
        G.append(row + [(x, o + .0022, z), (x, o - .0004, z + .3 * ho), (x, o - .0010, z + ho)])
    # upturned lip at the rear, narrowed corners
    x1 = xs[-1]
    for dx, dz in ((.0022, .0020), (.0030, .0100)):
        G.append([(x1 + dx, (y + .4685) * .985 - .4685, max(z, pan_z(x1)) + dz) for _, y, z in G[len(xs) - 1]])
    pan = sheet("csl_pan", G, .0011, "exh_shield", a, up=(0, 0, -1))
    T.safe_cut(pan, [lib.cyl(f"cut_p{k}", (x, y, .150), (x, y, .230), .0036, seg=18) for k, (x, y) in enumerate([*seats, (2.9582, CAT[0] - .0560), (2.9582, CAT[0] + .0560)])], keep=.8)
    # tall wall round the front corner, between the inlet pipe and the shock absorber; dished screw hole over an oval opening, a crease across [S 7]
    path = resample(np.array([(2.3000, -.3840), (2.3200, -.4060), (2.3450, -.4240), (2.4050, -.4290), (2.4180, -.4560), (2.4380, -.4840), (2.4800, -.5050)]), 44)
    W = []
    for k, (x, y) in enumerate(path):
        t = k / 43
        h = .1250 * (1 - abs(2 * t - 1) ** 3.5) + .0100
        col = []
        for v in np.linspace(0, 1, 22):
            z = pan_z(x) + .0012 + h * v
            yy = y + .0100 * v
            c = SHOCK(z)
            if abs(x - c[0]) < .0340 and z > .2050:          # hollowed round the shock absorber and its bolt
                yy = max(yy, c[1] + math.sqrt(.0340 ** 2 - (x - c[0]) ** 2))
            elif abs(x - 2.3780) < .0220 and z > .1800:
                yy = max(yy, -.4205)
            yy += .0018 * math.exp(-((v - .30 - .45 * t) / .035) ** 2)
            col.append((x, yy, z))
        W.append(col)
    wall = sheet("csl_wall", W, .0010, "exh_shield", a, up=(-.3, -1, 0))
    T.safe_cut(wall, [T.spine("cut_w", [((2.3920, -.5000, .2240), .0300, .0300), ((2.3920, -.3400, .2240), .0300, .0300)], n=2, k=40, up=(0, 0, 1)), lib.cyl("cut_s", (2.4350, -.5400, .2660), (2.4350, -.3800, .2660), .0042, seg=20)], keep=.4)
    lib.lathe("csl_seat", [(.0042, 0), (.0110, .0002), (.0125, .0020), (.0118, .0024), (.0106, .0009), (.0042, .0008)], origin=(2.4350, -.4735, .2660), axis=(-.45, .89, 0), seg=30, closed=True, mat="exh_shield", asm=a)
    # 9, 10, 11 cage nuts, screws, washers
    for k, (x, y) in enumerate(seats):
        T.bolt(f"csl_10{k}", (x, y, .1735 + .0070 - .0011), (0, 0, -1), .010, a, h=.0045, washer=.0080, shank=.0030, L=.0480, wt=.0012)
        T.nut(f"csl_9{k}", (x, y, CAT[1] - .0610), (0, 0, 1), .010, a, h=.0050, bore=.0030)
    # 12 bracket on the rear flange: two ears, a saddle between them, foot turned to the front [S 12]
    b = T_asm("cat_shield_bracket", "Heat shield bracket", a, None, (1, 0, -.3))
    y, z = CAT
    ears = [(TRI[1][0], TRI[1][1]), (TRI[2][0], TRI[2][1])]
    zf = pan_z(2.9600) + .0014 - z                           # underside of the foot
    half = [(.0735, zf), (.0735, zf + .0130), (.0560, zf + .0240)] + [(ears[1][0] + .0115 * math.cos(q), ears[1][1] + .0115 * math.sin(q)) for q in np.linspace(math.radians(-15), math.radians(140), 12)] + [(.0330 * math.cos(q), .0330 * math.sin(q)) for q in np.linspace(math.radians(-42), math.radians(-90), 9)]
    out = half + [(-u, v) for u, v in reversed(half[:-1])]
    T.pl("csb_plate", out, (2.9700, y, z), (0, 1, 0), (0, 0, 1), 0, .0025, holes=[(u, v, .0043) for u, v in ears], n=(1, 0, 0), mat="zinc", asm=b)
    T.pl("csb_foot", [(-.0735, -.0220), (.0735, -.0220), (.0735, 0), (-.0735, 0)], (2.9702, y, z + zf), (0, 1, 0), (1, 0, 0), 0, .0025, holes=[(-.0560, -.0120, .0033), (.0560, -.0120, .0033)], n=(0, 0, 1), mat="zinc", asm=b)
    for k, u in enumerate((-.0560, .0560)):
        T.bolt(f"csb_10{k}", (2.9582, y + u, pan_z(2.9582) - .0011), (0, 0, -1), .010, b, h=.0045, washer=.0080, shank=.0030, L=.0160, wt=.0012)
        T.nut(f"csb_9{k}", (2.9582, y + u, z + zf + .0025), (0, 0, 1), .010, b, h=.0050, bore=.0030)
    # 24 shield above, 25 its bracket; begins behind the shock absorber
    c = T_asm("cat_heat_shield_top", "Heat shield above the converter", e, None, (0, 0, 1))
    si = np.array([(2.4200, -.4080), (2.4700, -.4000), (2.5200, -.4000), (2.8500, -.4000), (2.8700, -.4150), (2.9000, -.4660), (2.9600, -.4700)])          # cut away for the flexible pipe
    so = np.array([(2.4200, -.4950), (2.5200, -.5380), (2.6000, -.5400), (2.9600, -.5400)])
    G = []
    for x in np.linspace(2.4200, 2.9570, 50):
        i, o = float(np.interp(x, si[:, 0], si[:, 1])), float(np.interp(x, so[:, 0], so[:, 1]))
        f = min(1.0, max(0.0, (x - 2.47) / .05)) * min(1.0, max(0.0, (2.90 - x) / .05))
        z = float(np.interp(x, (2.42, 2.50, 2.60, 2.96), (.3750, .3750, .3600, .3560)))
        lip = .0120 if i > -.4100 else .0022                 # no rim where it lies close over the can
        row = [(x, i + .0008, z - lip), (x, i + .0002, z - .16 * lip), (x, i - .0025, z)]
        for t in np.linspace(.05, .95, 28):
            yy = i + (o - i) * t
            h = .0045 * f * (math.exp(-((t - .30) / .045) ** 4) + math.exp(-((t - .66) / .045) ** 4)) if i - o > .08 else 0.0
            for sx, sy in ((2.6150, CAT[0] - .0550), (2.6150, CAT[0] + .0500)):
                q = math.hypot(x - sx, yy - sy)
                h = min(h, 0.0) if q < .026 else h
            row.append((x, yy, z + h))
        G.append(row + [(x, o + .0025, z), (x, o - .0002, z - .0030), (x, o - .0008, z - .0260)])
    top = sheet("cst_pan", G, .0011, "exh_shield", c, up=(0, 0, 1))
    sn = Vector((0, .42, .907)).normalized()                 # the oxygen sensor comes up through it
    m = Vector((2.5780, *CAT))
    T.safe_cut(top, [lib.cyl("cut_o", m + sn * .0600, m + sn * .1200, .0165, seg=36)], keep=.8)
    for k, v in enumerate((-.0550, .0500)):
        T.bolt(f"cst_10{k}", (2.6150, CAT[0] + v, .3602), (0, 0, 1), .010, c, h=.0045, washer=.0080, shank=.0030, L=.0140, wt=.0012)
    bar = [(-.0520, 0), (.0520, 0), (.0520, .0130), (.0300, .0080), (-.0300, .0080), (-.0520, .0130)]
    T.pl("cst_25", bar, (2.4270, -.4520, .3772), (0, 1, 0), (0, 0, 1), 0, .0020, holes=[(-.0160, .0040, .0022), (.0160, .0040, .0022)], n=(1, 0, 0), mat="exh_shield", asm=c)
    for q in (-1, 1):                                        # its two turned feet on the shield
        lbox(f"cst_25f{q}", (2.4270, -.4520 + q * .0420, .3762), (1, 0, 0), (0, 1, 0), (-.0001, .0170), (-.0100, .0100), (0, .0020), n=(0, 0, 1), mat="exh_shield", asm=c)
        T.bolt(f"cst_25s{q}", (2.4360, -.4520 + q * .0420, .3782), (0, 0, 1), .010, c, h=.0040, shank=.0030, L=.0080)


# --------------------------------------------------------------------------------------------------- 1 silencer
def silencer(e):
    a = T_asm("silencer", "Exhaust silencer", e, {"Length": "0.92 m"}, (1, 0, -.5))
    x0, z0 = MUF
    R, H, YC = .0810, .4845, .0045                          # ends at -.488 and +.497 [F 300]
    prof = [(0, -H - .0040), (.0300, -H - .0030), (.0550, -H + .0020), (.0700, -H + .0120), (.0790, -H + .0270), (.0820, -H + .0400), (R, -H + .0550), (R, H - .0550), (.0820, H - .0400), (.0790, H - .0270), (.0700, H - .0120), (.0550, H - .0020), (.0300, H + .0030), (0, H + .0040)]
    lib.lathe("sil_body", prof, origin=(x0, YC, z0), axis=(0, 1, 0), seg=96, mat="exh_steel", asm=a, smooth=60)
    # folded seam along the body, stepped under the straps [S 1]
    q = math.radians(196)
    n = Vector((math.cos(q), 0, math.sin(q)))
    t = Vector((-math.sin(q), 0, math.cos(q)))
    P = []
    for y in np.linspace(-.4420, .4500, 90):
        k = 1 if abs(y) < .1450 else 0
        P.append((Vector((x0, y, z0)) + n * (R + .0010) + t * (.0060 * k), .0060, .0022))
    T.spine("sil_seam", P, n=4, k=14, up=tuple(n), smooth_pts=0, mat="exh_steel", asm=a)
    # inlet elbow from the converter's flange
    y, z = CAT
    fx = 2.9725
    lib.ring("sil_2", (fx, y, z), (fx + .0012, y, z), .0320, .0268, seg=44, mat="gasket", asm=a)
    T.pl("sil_fl", tri(), (fx + .0012, y, z), (0, 1, 0), (0, 0, 1), 0, .0095, holes=[(0, 0, .0265)] + [(u, v, .0043) for u, v in TRI], n=(1, 0, 0), mat="exh_steel", asm=a)
    T.spine("sil_elbow", [((fx + .0040, y, z), .0310, .0310), ((fx + .0250, y, z + .0010), .0320, .0320), ((3.0320, y + .0060, z + .0070), .0330, .0330), ((3.0620, y + .0220, z + .0180), .0320, .0320), ((3.0800, y + .0480, z + .0260), .0300, .0300)], n=2, k=40, mat="exh_steel", asm=a, smooth=70)
    for k, (u, v) in enumerate(TRI):
        T.bolt(f"sil_3{k}", (fx + .0107, y + u, z + v), (1, 0, 0), .013, a, h=.0053, washer=.0080 if k == 0 else 0, shank=.0040, L=.0400)
        T.nut(f"sil_4{k}", (2.9600, y + u, z + v), (-1, 0, 0), .013, a, h=.0080, bore=.0040, nyloc=True)
    # tail pipe through the cut-out of the apron, 1A black end piece
    # mouth in the car at (3.274, -.568, .299) [F BaT-165 nos. 29, 31; 1979 drawing .285]
    TP = [(3.1050, -.4300, .3320), (3.1080, -.4850, .3260), (3.1180, -.5300, .3090), (3.1420, -.5600, .2850), (3.1800, -.5680, .2690), (3.2450, -.5680, .2627)]
    lib.tube("sil_tail", T.smooth_path(TP, 10), .0265, seg=40, mat="exh_steel", asm=a, smooth=70)
    b = T_asm("exhaust_tip", "Exhaust end piece", a, {"Colour": "black"}, (1, 0, -.1))
    lib.lathe("tip_1A", [(.0268, .0000), (.0284, .0000), (.0284, .0340), (.0300, .0380), (.0300, .0760), (.0312, .0785), (.0300, .0805), (.0272, .0805), (.0272, .0360)], origin=(3.2200, -.5680, .2638), axis=(1, 0, -.04), seg=52, closed=True, mat="black_paint", asm=b)
    lib.cyl("tip_dark", (3.2440, -.5680, .2628), (3.2560, -.5680, .2624), .0268, seg=40, mat="exh_dark", asm=b)
    # 5 straps, 5A screws M10 x 50, 34 bracket on the engine
    ang = math.radians(212)
    rh, th = Vector((math.cos(ang), 0, math.sin(ang))), Vector((math.sin(ang), 0, -math.cos(ang)))          # outwards at the ears; along the screw, up
    C = Vector((x0, 0, z0))
    ey = Vector((0, 1, 0))
    for k, yy in enumerate((-.0820, .0860)):
        c = T_asm(f"silencer_strap_{'L' if k == 0 else 'R'}", f"Silencer strap, {'left' if k == 0 else 'right'}", a, None, (0, 0, -1))
        o = C + ey * yy
        g = .0580
        out = []
        for t_ in np.linspace(ang + g, ang + 2 * math.pi - g, 110):
            w = (t_ - q + math.pi) % (2 * math.pi) - math.pi                                          # carried over the folded seam
            r_ = R + .0009 + .0032 * math.exp(-((w - .037) / .165) ** 4)
            out.append([(x0 + r_ * math.cos(t_), y_, z0 + r_ * math.sin(t_)) for y_ in np.linspace(yy - .0150, yy + .0150, 5)])
        sheet(f"sst{k}_band", out, .0013, "exh_strap", c, up=(-1, 0, .1))
        ear = [(-.0150, .0006), (.0150, .0006), (.0150, .0130)] + [(.0130 * math.cos(v), .0130 + .0130 * math.sin(v)) for v in np.linspace(.2, math.pi - .2, 14)] + [(-.0150, .0130)]
        for q_ in (-1, 1):                                   # folded ears above and below the rail of the bracket
            T.pl(f"sst{k}_ear{q_}", ear, o + rh * R + th * (q_ * .0046), ey, rh, -.0023, .0023, holes=[(0, .0125, .0056)], n=th, mat="exh_strap", asm=c)
        m = o + rh * (R + .0125)
        T.allen(f"sst{k}_5A", m - th * .0070, -th, .0100, c, mat="zinc_yellow", h=.0060, washer=.0100, L=.0260)
        T.nut(f"sst{k}_n", m + th * .0070, th, .017, c, h=.0080, bore=.0050)
    b = T_asm("silencer_bracket", "Silencer bracket", e, None, (1, 0, -.6))
    x2 = X_CASE_R + .0062                                    # on the lower plate of the engine bracket
    zb = .2650                                               # its two screws [F 295, 301: triangulated .262]
    half = [(.0560, .2500), (.0560, .2560)] + [(.0340 + .0150 * math.cos(q_), zb + .0150 * math.sin(q_)) for q_ in np.linspace(math.radians(-10), math.radians(100), 12)]
    T.pl("sbr_plate", half + [(-u, v) for u, v in reversed(half)], (x2, 0, 0), (0, 1, 0), (0, 0, 1), 0, .0030, holes=[(-.0340, zb, .0043), (.0340, zb, .0043), [(u, v + .2655) for u, v in T.rounded(.0140, .0055, 4, 32)]], n=(1, 0, 0), mat="black_paint", asm=b)
    # lower flange: turned to the rear, its ends sweep up and out and lie between the ears of the straps
    n0, f0 = C + rh * (R + .0265), C + rh * (R + .0030)
    G = []
    for y in np.linspace(-.1060, .1060, 73):
        t = min(1.0, max(0.0, (abs(y) - .0380) / .0300))
        t = t * t * (3 - 2 * t)
        near, far = Vector((x2 - .0002, y, .2490)), Vector((x2 + .0220, y, .2490))
        near, far = near.lerp(Vector((n0.x, y, n0.z)), t), far.lerp(Vector((f0.x, y, f0.z)), t)
        cut = .0070 * max(0.0, (abs(y) - .098) / .008) ** 2                                         # rounded ends
        dv = (far - near).normalized()
        near, far = near + dv * cut, far - dv * cut
        G.append([tuple(near.lerp(far, v)) for v in np.linspace(0, 1, 9)])
    fl = sheet("sbr_rail", G, .0030, "black_paint", b, up=(0, 0, 1))
    hs = [C + rh * (R + .0125) + ey * y for y in (-.0820, .0860)]
    T.safe_cut(fl, [lib.cyl(f"k{h.y:.2f}", h - th * .02, h + th * .02, .0056, seg=20) for h in hs], keep=.8)
    for k, u in enumerate((-.0340, .0340)):
        T.bolt(f"sbr_38{k}", (X_CASE_R + .0032, u, zb), (-1, 0, 0), .013, b, h=.0030, shank=.0040, L=.0001)
        T.nut(f"sbr_35{k}", (x2 + .0030, u, zb), (1, 0, 0), .013, b, h=.0065, bore=.0040, washer=.0083, stud=.0030)


# --------------------------------------------------------------------------------------------------- 202-20 heater control boxes
def boxes(e):
    for sd, s in (("L", -1), ("R", 1)):
        a = T_asm(f"heater_box_{sd}", f"Heater control box, {'left' if s < 0 else 'right'}", e, {"Colour": "black"}, (0, s, .3))
        # on the flange of the longitudinal above the half shaft (factory's dimension sheet, figure 801-10/1), the hose comes down over the shaft [F 287, 298]
        # fixed to the body, so its place is carried back into the frame of the tilted engine
        O = Vector(SP.to_engine((SP.P_HEATER[0], s * SP.P_HEATER[1], SP.P_HEATER[2])))
        ax = Vector(SP.turn((SP.HEATER_D[0], s * SP.HEATER_D[1], SP.HEATER_D[2]), back=True))
        u, v, w = T.basis(ax, SP.turn((0, 0, 1), back=True))
        u = u if u.x > 0 else -u                             # backwards on both sides; the single stud is the front one
        at = lambda p, q, r: O + u * p + v * q + ax * r                                                   # noqa: E731
        fl, studs = lib.fillet2d(SP.HEATER_FLANGE, .012), SP.HEATER_STUDS
        T.pl(f"hcb{sd}_7", fl, at(0, 0, 0), u, v, 0, .0015, holes=[(0, 0, .0340)] + [(p, q, .0033) for p, q in studs], n=ax, mat="gasket", asm=a, bevel=0)
        T.pl(f"hcb{sd}_flange", fl, at(0, 0, .0015), u, v, 0, .0022, holes=[(0, 0, .0335)] + [(p, q, .0033) for p, q in studs], n=ax, mat="black_paint", asm=a)
        for k, (p, q) in enumerate(studs):
            T.nut(f"hcb{sd}_8{k}", at(p, q, .0037), ax, .010, a, h=.0060, bore=.0030, washer=.0064, stud=.0040, nyloc=True)
        lib.lathe(f"hcb{sd}_body", [(.0333, .0020), (.0395, .0020), (.0380, .0050), (.0355, .0075), (.0355, .1050), (.0348, .1060), (.0348, .1500), (.0333, .1500)], origin=O, axis=ax, seg=56, closed=True, mat="black_paint", asm=a)
        # warm air leaves through the slide's opening when the flap is shut: pressed housing of the slide underneath
        T.spine(f"hcb{sd}_slidebox", [(at(0, -.0420, .0180), .0290, .0085), (at(0, -.0420, .0980), .0290, .0085)], n=6, k=32, up=tuple(v), mat="black_paint", asm=a)
        T.pl(f"hcb{sd}_12", [(-.0460, 0), (.0460, 0)] + [(.0460 * math.cos(q_), .0460 * math.sin(q_)) for q_ in np.linspace(.12, math.pi - .12, 20)], at(-.0100, -.0515, .0600), ax, u, 0, .0016, holes=[(0, .0100, .0050)], n=-v, mat="zinc_yellow", asm=a)
        T.pl(f"hcb{sd}_12l", [(-.0070, -.0060), (.0070, -.0060), (.0055, .0360), (-.0055, .0360)], at(-.0100, -.0533, .0600), -u, ax, 0, .0020, holes=[(0, .0290, .0032)], n=-v, mat="zinc_yellow", asm=a)
        lib.cyl(f"hcb{sd}_spindle", at(0, -.0565, .0600), at(0, .0430, .0600), .0050, seg=24, mat="zinc", asm=a)
        for q in (-1, 1):                                     # 10 bearings, 13 speed fix, 14 cotter
            b0, b1 = (at(0, .0330, .0600), at(0, .0410, .0600)) if q > 0 else (at(0, -.0600, .0600), at(0, -.0553, .0600))
            lib.ring(f"hcb{sd}_10{q}", b0, b1, .0115, .0052, seg=30, mat="plastic_black", asm=a)
        lib.lathe(f"hcb{sd}_13", [(.0040, 0), (.0100, 0), (.0090, .0012), (.0050, .0022), (.0040, .0022)], origin=at(0, .0411, .0600), axis=v, seg=24, closed=True, mat="zinc", asm=a)
        T.cotter(f"hcb{sd}_14", at(0, -.0625, .0600), ax, u, .0050, a, wire=.0010)
        lib.spring(f"hcb{sd}_15", at(-.0100, -.0622, .0600), .0090, .0011, .0060, turns=3, axis=tuple(-v), mat="zinc", asm=a)
        cl = at(-.0390, -.0557, .0600)                       # 16, 17, 18, 19: clamp of the cable from the lever between the seats
        T.bolt(f"hcb{sd}_16", cl, -v, .008, a, h=.0045, washer=.0055, shank=.0025, L=.0080, wt=.0010)
        T.nut(f"hcb{sd}_19", at(-.0390, -.0492, .0600), v, .007, a, h=.0032, bore=.0020)
        f = T_asm(f"heater_flap_{sd}", f"Heater flap, {'left' if s < 0 else 'right'}", a, {"Diameter": "66 mm"}, (0, 0, 1))
        fu = (u * math.cos(math.radians(40)) + ax * math.sin(math.radians(40))).normalized()
        T.pl(f"hfl{sd}_11", lib.circle2d(0, 0, .0325, 40), at(0, 0, .0600), fu, v, .0050, .0062, mat="zinc", asm=f)
        T.pl(f"hfl{sd}_rib", [(-.0070, -.0310), (.0070, -.0310), (.0070, .0310), (-.0070, .0310)], at(0, 0, .0600), fu, v, .0062, .0078, mat="zinc", asm=f)
        # 2 clamp with its stub for the lubrication hose, 3, 4 screw
        c = at(0, 0, .1400)
        lib.ring(f"hcb{sd}_2", c - ax * .0070, c + ax * .0070, .0364, .0349, seg=52, mat="zinc", asm=a)
        d = (u * .95 - v * .3).normalized()
        g = ax.cross(d)
        for q in (-1, 1):
            lbox(f"hcb{sd}_2e{q}", c + d * .0355 + g * (q * .0040), ax, d, (-.0070, .0070), (0, .0150), (-.0008, .0008), n=g, mat="zinc", asm=a)
        T.bolt(f"hcb{sd}_3", c + d * .0450 + g * .0048, g, .010, a, h=.0042, washer=.0058, shank=.0030, L=.0190)
        lib.cyl(f"hcb{sd}_2s", c - d * .0355, c - d * .0530, .0040, seg=18, mat="zinc", asm=a)
        # 20 slotted sleeve, 5 connecting hose to the exchanger's horn, 6 clamp
        h = T_asm(f"heater_connector_{sd}", f"Heater connecting hose, {'left' if s < 0 else 'right'}", e, None, (0, 0, 1))
        lib.ring(f"hch{sd}_20", at(0, 0, .1200), at(0, 0, .1800), .0331, .0318, seg=48, mat="exh_shield", asm=h)
        dx = 0 if s < 0 else .0590
        top = Vector((2.3400 + dx, s * YP + .0020, .4070))
        dn = Vector((.0160, .0040, -.0190)).normalized()
        a0, a1 = at(0, 0, .1500), at(0, 0, .1780)
        way = [(2.2610, -.2520, .4765), (2.2860, -.2330, .4750), (2.3070, -.2360, .4600), (2.3190, -.2460, .4400)] if s < 0 else [(2.2660, .2500, .4750), (2.3020, .2300, .4770), (2.3420, .2290, .4690), (2.3670, .2390, .4490), (2.3790, .2460, .4330)]
        way = [(x - .0023 * w, y, z + .0423 * w) for (x, y, z), w in zip(way, (.85, .62, .36, .14, .0) if s < 0 else (.70, .24, .06, .0, .0))]         # the box belongs to the body, the engine leans under it
        m = [a0, a1, *(Vector(q_) for q_ in way), top - dn * .0060, top + dn * .0070, top + dn * .0140]
        P = resample(np.array(T.smooth_path([tuple(q) for q in m], 12)), 4 * 58 + 1)
        ff = (0, .8, 1, .8)
        lib.tube(f"hch{sd}_5", [tuple(q) for q in P], [.0356 - .0022 * ff[i % 4] for i in range(len(P))], seg=36, cap=False, mat="plastic_black", asm=h, smooth=75)
        lib.tube(f"hch{sd}_5i", [tuple(q) for q in P], .0332 if s else 0, seg=36, cap=False, mat="plastic_black", asm=h, smooth=75)
        for k, i in enumerate((8, len(P) - 7)):
            d = Vector(P[i + 1] - P[i - 1]).normalized()
            worm(f"hch{sd}_6{k}", Vector(P[i]), d, .0357, h, to=(0, 0, -1) if k == 0 else (1, 0, 0), mat="zinc_yellow")


def build():
    e = root()
    x = T_asm("exhaust_system", "Exhaust system", e, {"Outlet": "single, left"}, (0, 0, -1))
    exchanger(x, "L")
    exchanger(x, "R")
    adapter(x, "L")
    adapter(x, "R")
    flexible(x)
    crossover(x)
    catalyst(x)
    shields(x)
    silencer(x)
    boxes(x)
