"""Porsche 911 SC (1983, USA), engine 930/16: hoses and pipes of the lubrication system, catalogue sections 104-00 (17-20, 30-43), 104-05 (9-12,
18-27), 103-05 (27-29) and 101-05 (31-33).

Everything here is written in the car frame. The ways of the lines were searched between the finished parts of the engine and the body and pulled
towards the points measured on photographs of the one-owner car (BaT-165, No 256, 262, 293-298).
Size bases: [P] published, [K] catalogue, [S] measured on the diagram, [F] photo, [E] estimate.
"""
import math

import bmesh
import numpy as np
from mathutils import Matrix, Vector

from carkit import lib
from . import kit as T
from . import spec as C
from .engine_case import DIST, UNION31, root
from .engine_fan import resample, sheet
from .engine_intake import lbox, worm
from .engine_oil import BOSS10, E13, NECK, STUB33, STUB35, STUB35_D, U9, U10, U11, U12, body_asm, pipe_nut, printed

NX, NY, NZ = Vector((1, 0, 0)), Vector((0, 1, 0)), Vector((0, 0, 1))
SHIFT = Vector(C.POWER_SHIFT)
tilt = lambda p, w=1.0, back=False: Vector(C.tilt(tuple(p), w, back))         # noqa: E731  points written for the level engine; w = 1 on the engine, 0 on the body


def level_asm(*k):
    """Assembly on the engine whose points are written in the car frame of the level engine; engine_place tilts it."""
    a = body_asm(*k)
    a.in_car = "level"
    return a


def blend(P, W):
    return [tuple(tilt(p, w)) for p, w in zip(P, W)]


# --------------------------------------------------------------------------------------------------- helpers
def frames(P):
    P = [Vector(p) for p in P]
    n = len(P)
    t = [(P[min(i + 1, n - 1)] - P[max(i - 1, 0)]).normalized() for i in range(n)]
    up = NZ if abs(t[0].z) < .9 else NY
    u = (up - t[0] * up.dot(t[0])).normalized()
    out = []
    for i in range(n):
        if i:
            ax = t[i - 1].cross(t[i])
            if ax.length > 1e-8:
                u = Matrix.Rotation(t[i - 1].angle(t[i]), 3, ax.normalized()) @ u
            u = (u - t[i] * u.dot(t[i])).normalized()
        out.append((P[i], t[i], u, t[i].cross(u)))
    return out


def hollow(name, P, ro, ri, asm, mat, seg=28):
    """Hose or pipe with a real bore; ro may be a list."""
    F = frames(P)
    R = ro if isinstance(ro, (list, tuple)) else [ro] * len(F)
    bm = bmesh.new()
    cs = [(math.cos(2 * math.pi * k / seg), math.sin(2 * math.pi * k / seg)) for k in range(seg)]
    A = [[bm.verts.new(p + (u * c + v * s) * r) for c, s in cs] for (p, t, u, v), r in zip(F, R)]
    B = [[bm.verts.new(p + (u * c + v * s) * ri) for c, s in cs] for p, t, u, v in F]
    for k in range(seg):
        j = (k + 1) % seg
        for a, b in zip(A, A[1:]):
            bm.faces.new((a[k], a[j], b[j], b[k]))
        for a, b in zip(B, B[1:]):
            bm.faces.new((a[k], b[k], b[j], a[j]))
        bm.faces.new((A[0][k], B[0][k], B[0][j], A[0][j]))
        bm.faces.new((A[-1][k], A[-1][j], B[-1][j], B[-1][k]))
    return lib.obj_from_bm(name, bm, mat=mat, asm=asm, smooth=60)


def hose(name, P, ro, ri, asm, mat="rubber_hose", k=10):
    """Curved hose through the points; the ends stay straight on their stubs."""
    return hollow(name, T.smooth_path(P, k), ro, ri, asm, mat)


def pipe(name, P, r, asm, mat, fil, wall=.0015, seg=26):
    return hollow(name, lib.fillet3d(P, fil, 8), r, r - wall, asm, mat, seg)


def straight(P, i, d):
    """Extra points next to the ends so that the spline keeps their direction."""
    p = Vector(P[i])
    return p + Vector(d).normalized()


def ferrule(name, p, d, rp, rh, asm, L=.0300, mat="zinc"):
    """Crimped sleeve between a metal pipe (at p) and a hose that goes off along d; the hose starts .008 further."""
    p, d = Vector(p), Vector(d).normalized()
    u, v, w = T.basis(d, NZ)
    seg = 64
    prof = [(rp, 0), (rh * .92, 0), (rh + .0010, .0030), (rh + .0022, .0045), (rh + .0022, .0085), (rh + .0014, .0095), (rh + .0014, .0250 / .03 * L - .0010),
            (rh + .0022, .0250 / .03 * L), (rh + .0022, L - .0010), (rh + .0014, L), (rh + .0001, L), (rh + .0001, .0080), (rp, .0080)]
    bm = bmesh.new()
    G = []
    for i, (r, z) in enumerate(prof):
        crimp = i in (5, 6)
        G.append([bm.verts.new(p + w * z + (u * math.cos(2 * math.pi * k / seg) + v * math.sin(2 * math.pi * k / seg)) * (r - (.0013 if crimp and k % 4 < 2 else 0))) for k in range(seg)])
    n = len(G)
    for i in range(n):
        a, b = G[i], G[(i + 1) % n]
        for k in range(seg):
            j = (k + 1) % seg
            bm.faces.new((a[k], a[j], b[j], b[k]))
    return lib.obj_from_bm(name, bm, mat=mat, asm=asm, smooth=30)


def male(name, p, d, r, asm, af=.030, mat="zinc", rt=.0128):
    """Screwed union on the end of a pipe: thread with its tip at p, hexagon behind it; d points out of the pipe."""
    p, d = Vector(p), Vector(d).normalized()
    R = af / math.sqrt(3)
    lib.ring(name + "_t", p - d * .0140, p, rt, r - .0012, seg=32, mat=mat, asm=asm)
    for i in range(5):
        lib.ring(f"{name}_t{i}", p - d * (.0032 + .0021 * i), p - d * (.0022 + .0021 * i), rt + .0006, rt - .0002, seg=32, mat=mat, asm=asm)
    lib.lathe(name, [(r + .0002, 0), (R * .93, 0), (R, .0010), (R, .0090), (R * .94, .0100), (r + .0002, .0100)], origin=p - d * .0240, axis=d, seg=6, closed=True, mat=mat, asm=asm, smooth=25)
    lib.lathe(name + "_c", [(r + .0002, 0), (r + .0030, 0), (R * .80, .0040), (R * .80, .0045), (r + .0002, .0045)], origin=p - d * .0284, axis=d, seg=30, closed=True, mat=mat, asm=asm)
    return p - d * .0150


def strap(name, P, W, w, t, mat, asm, up, k=8):
    """Flat strip through the points; W - direction of its width at every point."""
    Q = T.smooth_path(P, k)
    m = len(Q)
    s = np.linspace(0, len(W) - 1, m)
    G = []
    for q, x in zip(Q, s):
        i = min(int(x), len(W) - 2)
        d = (Vector(W[i]).normalized() * (1 - x + i) + Vector(W[i + 1]).normalized() * (x - i)).normalized()
        G.append([tuple(Vector(q) + d * (w * f)) for f in (-.5, 0, .5)])
    return sheet(name, G, t, mat, asm, up=up)


def saddle(name, c, ax, up, side, sp, R, w, t, asm, hole, slot=0, mat="zinc", lip=.0060):
    """Clamp for two pipes, bent out of one strip: two saddles and a flat middle with the hole. c - middle between the pipes, up - away from the wall."""
    c, ax, up, side = Vector(c), Vector(ax).normalized(), Vector(up).normalized(), Vector(side).normalized()
    b = [math.radians(q) for q in np.linspace(172, 40, 15)]
    half = [(-sp / 2 - R - lip, R * .02)] + [(-sp / 2 + R * math.cos(q), R * math.sin(q)) for q in b]
    prof = half + [(half[-1][0] * f, half[-1][1]) for f in (.5, 0, -.5)] + [(-x, h) for x, h in half[::-1]]
    G = [[tuple(c + side * x + up * h + ax * (w * f)) for f in (-.5, -.25, 0, .25, .5)] for x, h in prof]
    sheet(name, G, t, mat, asm, up=tuple(up))
    return c + up * (half[-1][1] + t)


def pclip(name, c, ax, r, e, n, asm, w=.0150, t=.0012, ear=.0150, two=0.0, mat="zinc", hole=.0033):
    """Clip of one strip round a pipe (two: distance of a second one). e - from the pipe to the hole, n - from the pipe to the wall the ear lies on."""
    c, ax, e, n = Vector(c), Vector(ax).normalized(), Vector(e).normalized(), Vector(n).normalized()
    a = np.linspace(math.pi / 2 - .15, -math.pi / 2, 13) + 0
    # from the ear along the wall round the far side and back over the free side
    pr = [(r + ear * .25, r + t)] + [(0 - two * f, r + t) for f in (0, 1)] + [(-two - r * math.sin(q), r * math.cos(q)) for q in np.linspace(.12, math.pi - .12, 15)]
    pr += [(-two * (1 - f), -r) for f in (0, 1)] + [(r * math.sin(q), -r * math.cos(q)) for q in np.linspace(.2, math.pi / 2 + .55, 9)] + [(r + ear * .18, r - .0016)]
    Q = []
    for q in pr:
        if not Q or math.hypot(q[0] - Q[-1][0], q[1] - Q[-1][1]) > 2e-4:
            Q.append(q)
    G = [[tuple(c + e * x + n * h + ax * (w * f)) for f in (-.5, 0, .5)] for x, h in Q]
    sheet(name, G[1:], t, mat, asm, up=tuple(-n))
    h = c + e * (r + ear * .55)
    f = lib.rect2d(-ear * .62, ear * .62, -w / 2, w / 2, .0040)
    for i, z in enumerate((r + .0003, r - t - .0002)):
        T.pl(f"{name}_ear{i}", f, h + n * z, e, ax, 0, t, holes=[(0, 0, hole)], n=n, mat=mat, asm=asm, bevel=.0002)
    return h + n * (r - t - .0002)


# --------------------------------------------------------------------------------------------------- lines to the camshafts
def cam_lines(e):
    # 101-05/31-33: union on the left half of the crankcase
    o, d = Vector(UNION31[0]) + SHIFT, Vector(UNION31[1]).normalized()
    a = level_asm("cam_oil_line_L", "Camshaft oil line, left", e, {"Hose": "OD 13 mm"}, (0, -.6, 1))
    s = level_asm("cam_oil_union", "Union of the camshaft oil line", e, {"Thread": "M 12"}, tuple(d))
    lib.ring("cou_seal", o + d * .0061, o + d * .0075, .0090, .0060, seg=28, mat="copper", asm=s)
    lib.lathe("cou_hex", [(.0030, 0), (.0098, 0), (.0098, .0060), (.0030, .0060)], origin=o + d * .0075, axis=d, seg=6, closed=True, mat="zinc", asm=s, smooth=25)
    lib.ring("cou_shank", o - d * .0060, o + d * .0076, .0054, .0030, seg=24, mat="zinc", asm=s)
    T.thread("cou_thread", o + d * .0130, o + d * .0240, .0070, s, "zinc", pitch=.0015)
    lines = []
    for sd, asm in (("L", a), ("R", level_asm("cam_oil_line_R", "Camshaft oil line, right", e, {"Hose": "OD 13 mm"}, (0, .6, 1)))):
        x = {"L": 2.8212, "R": 2.8760}[sd]
        y = -.3130 if sd == "L" else .3130
        b = level_asm(f"cam_oil_piece_{sd}", "Intermediate piece, " + ("left" if sd == "L" else "right"), e, {"Length": "34 mm"}, (0, 0, 1))      # 103-05/27, 28
        q = Vector((x, y, .5405))
        lib.ring(f"cop_seal_{sd}", q, q + NZ * .0015, .0080, .0060, seg=26, mat="copper", asm=b)
        lib.lathe(f"cop_hex_{sd}", [(.0045, 0), (.0100, 0), (.0100, .0150), (.0045, .0150)], origin=q + NZ * .0015, axis=(0, 0, 1), seg=6, closed=True, mat="zinc", asm=b, smooth=25)
        lib.ring(f"cop_top_{sd}", q + NZ * .0165, q + NZ * .0225, .0082, .0045, seg=30, mat="zinc", asm=b)
        T.thread(f"cop_thread_{sd}", q - NZ * .0115, q + NZ * .0015, .0051, b, "zinc")
        c = level_asm(f"cam_oil_banjo_{sd}", "Banjo bolt, " + ("left" if sd == "L" else "right"), asm, None, (0, 0, 1))                           # 29, 28
        z = q + NZ * .0225
        lib.ring(f"cob_r0_{sd}", z, z + NZ * .0010, .0080, .0046, seg=26, mat="copper", asm=c)
        lib.ring(f"cob_r1_{sd}", z + NZ * .0090, z + NZ * .0100, .0080, .0046, seg=26, mat="copper", asm=c)
        T.bolt(f"cob_bolt_{sd}", z + NZ * .0100, (0, 0, 1), .0150, c, h=.0060, shank=.0044, L=.0210)
        eye = z + NZ * .0050
        lib.lathe(f"col{sd}_eye", [(.0046, -.0039), (.0090, -.0039), (.0098, -.0025), (.0098, .0025), (.0090, .0039), (.0046, .0039)], origin=eye, axis=(0, 0, 1), seg=36, closed=True, mat="zinc", asm=asm)
        lines.append((sd, asm, eye))
    for sd, asm, eye in lines:
        if sd == "L":
            nut = o + d * .0290
            M = [o + d * .0240, o + d * .0400, (2.8265, -.1450, .5420)]
            H = [(2.8265, -.1450, .5420), (2.8250, -.1650, .5530), (2.8100, -.1960, .5680), (2.7990, -.2200, .5745)]
            tee, td = Vector((2.7985, -.2400, .5735)), Vector((0, -1, -.10)).normalized()
            E = [(2.7990, -.2200, .5745), tee + td * .0, (2.7985, -.2720, .5710), eye + (Vector((2.7985, -.2720, .5710)) - eye).normalized() * .0092]
            nd = d
        else:
            s0 = Vector((2.8730, .1550, .5365))
            nut, nd = Vector((2.8730, .1720, .5365)), NY
            tee, td = Vector((2.8730, .2020, .5365)), NY
            H = [(2.8740, .2170, .5375), (2.8785, .2360, .5425), (2.8790, .2540, .5520), (2.8775, .2700, .5610)]
            M = [(2.8730, .1720, .5365), (2.8730, .2050, .5365), H[0]]
            E = [H[-1], (2.8768, .2820, .5660), (2.8765, .2920, eye.z), eye + Vector((.0003, -.0092, 0))]
            del s0
        for i, (P, m) in enumerate(((M, "zinc"), (E, "zinc"))):
            pipe(f"col{sd}_pipe{i}", P, .0040, asm, m, .010, wall=.0010, seg=18)
        Q = T.smooth_path(H, 10)
        hollow(f"col{sd}_hose", Q, .0065, .0040, asm, "braid", 24)
        for i, (p, q) in enumerate(((Q[0], Q[4]), (Q[-1], Q[-5]))):                                    # crimped collars
            v = (Vector(q) - Vector(p)).normalized()
            p = Vector(p) - v * .0030
            lib.lathe(f"col{sd}_crimp{i}", [(.0042, 0), (.0070, 0), (.0080, .0010), (.0080, .0045), (.0073, .0055), (.0080, .0065), (.0080, .0105), (.0073, .0115), (.0080, .0125), (.0080, .0160), (.0068, .0170), (.0066, .0170), (.0066, .0025), (.0042, .0025)],
                      origin=p, axis=v, seg=30, closed=True, mat="zinc", asm=asm)
        w = Vector((-1, 0, 0)) if sd == "L" else Vector((0, 0, 1))                                       # small block with the plugged branch (pressure tensioners of later engines)
        u = td.cross(w).normalized()
        lbox(f"col{sd}_tee", tee, td, u, (-.0070, .0070), (-.0068, .0068), (-.0068, .0068), n=w, mat="zinc", asm=asm, bevel=.0008)
        T.thread(f"col{sd}_branch", tee + w * .0066, tee + w * .0125, .0046, asm, "zinc", pitch=.0012)
        T.bolt(f"col{sd}_plug", tee + w * .0118, w, .0110, asm, h=.0060)
        if sd == "L":                                                                                   # 33 / 40 union nut with the cutting ring
            lib.lathe("colL_nut", [(.0043, .0130), (.0060, .0130), (.0081, .0118), (.0081, 0), (.0072, 0), (.0072, .0090), (.0043, .0100)], origin=nut - d * .0125, axis=d, seg=6, closed=True, mat="zinc", asm=asm, smooth=25)
            lib.ring("colL_ring", nut - d * .0047, nut - d * .0040, .0066, .0041, seg=24, mat="brass", asm=asm)


# --------------------------------------------------------------------------------------------------- 104-00/20 pipe under the engine
T20, D20 = Vector((2.8865, .3898, .2350)), Vector((-.8690, .4100, .2770)).normalized()      # points a little upwards [F 287, 301]
RP = .0110                                                  # pipe 20: 22 mm by the photos against its nut and hoses (figure: 19 +-20 %)
long_z = lambda x: .4703 + (x - 2.48) * .0457               # underside of the rear longitudinal member at x 2.46-2.55  # noqa: E731
STACK = Vector((2.9581, .2120, .2765))                      # lowest stud of the right chain cover: clamp 17 and layer 30 under its nut


def under_pipe(e):
    a = level_asm("oil_return_pipe", "Oil pipe, engine to regulator", e, {"Pipe": "22 mm", "Part": "930 107 741 11"}, (0, 0, -1))
    p0 = Vector((2.5560, -.1400, .2870))
    end = male("orp_male", T20, D20, RP, a, af=.034)
    P = [p0, (2.5560, -.1610, .2870), (2.6440, -.1470, .2868), (2.7160, -.1270, .2430), (2.9240, -.0320, .2300), (2.9370, .0960, .2320), (2.9463, .2060, .2305),
         (2.9463, .3300, .2310), tuple(T20 - D20 * .0480), end]
    pipe("orp_pipe", P, RP, a, "zinc_yellow", .050)
    pipe_nut("orp_nut", p0, NY, RP, a, af=.036, L=.0190)
    # its label [F 295, 296]
    A, B = Vector((2.9370, .0960, .2320)), Vector((2.9463, .2060, .2305))
    w = (B - A).normalized()
    n = (Vector((.55, 0, -.83)) - w * Vector((.55, 0, -.83)).dot(w)).normalized()
    u = w.cross(n)
    m = A + w * .0100                                       # starts right behind the bend
    f = lambda x, y, h: m + w * x + (n * math.cos(y / .0112) + u * math.sin(y / .0112)) * (RP + .0001 + h)     # noqa: E731
    sheet("orp_label", [[tuple(f(x, y, 0)) for y in np.linspace(-.0135, .0135, 13)] for x in np.linspace(-.0360, .0360, 5)], .00025, "tape_white", a, up=tuple(n))
    for k, (t, s, y) in enumerate((("PORSCHE", .0052, .0058), ("OELLEITUNG", .0042, 0), ("930 107 741 11", .0042, -.0056))):
        printed(f"orp_text{k}", lambda x, v, h, y=y: f(-x, v + y, .0003 + h * .3), t, s, .0003, "label_ink", a)
    # 17, 18, 30, 32: clamp of the pipe on the lowest stud of the chain cover [F 295]
    c = level_asm("oil_pipe_clamp", "Clamp of the oil pipe", a, {"Screw": "M 6 x 16"}, (1, 0, -.2))
    r, cx, cz = RP + .0008, 2.9463, .2305
    y = STACK.y
    X = STACK.x                                             # front face of the strip that goes up to the stud
    loop = [(X, .2640), (X, .2305)] + [(cx + r * math.cos(q), cz + r * math.sin(q)) for q in np.linspace(-.35, -math.pi - .75, 17)] + [(X - .0036, .2425), (X - .0024, .2470), (X - .0024, .2620)]
    G = [[(x, y + dy, z) for dy in (-.0125, 0, .0125)] for x, z in loop]
    sheet("opc_strip", G, .0020, "zinc", c, up=(1, 0, 0))
    T.pl("opc_tab", lib.rect2d(-.0072, .0072, .2600, .2810, .0030), (X, y, 0), NY, NZ, 0, .0020, holes=[lib.rect2d(-.0032, .0032, .2722, .2808, .0031, 5)], n=NX, mat="zinc", asm=c, bevel=.0002)
    T.bolt("opc_bolt", (X - .0046, y, .2545), (-1, 0, 0), .010, c, washer=.0060, shank=.0029, L=.0160, h=.0040)
    T.nut("opc_nut", (X + .0021, y, .2545), (1, 0, 0), .010, c, h=.0050, bore=.0030)
    T.pl("opc_layer", lib.rect2d(-.0068, .0068, .2680, .2805, .0010), (X + .0021, y, 0), NY, NZ, 0, .0008, holes=[(0, STACK.z, .0033)], n=NX, mat="steel_dark", asm=c)


# --------------------------------------------------------------------------------------------------- 33 suction hose
def suction(e):
    a = body_asm("oil_suction_hose", "Oil hose, tank to engine", None, {"Hose": "ID 28 mm"}, (0, .6, -1))
    # its way is fitted to two photos of the 1983 car at once (287 and 301): it hangs low and far out [F]
    P = [(2.4540, .3560, .3130), (2.4540, .3700, .3130), (2.4540, .3850, .3130), (2.4570, .4080, .3110), tuple(tilt((2.4748, .4330, .2845), back=True)), (2.4870, .4592, .2785), (2.5197, .4861, .2665), (2.5817, .4898, .2574), (2.6458, .4867, .2515),
         (2.6981, .4903, .2538), (2.7439, .5060, .2717), (2.7922, .5190, .2989), (2.8300, .5215, .3170), (2.8570, .5350, .3235), tuple(STUB33 + NY * .0010), tuple(STUB33 + NY * .0160)]
    P = blend(P, [1, 1, 1, 1, 1, .3, .15] + [0] * 9)
    Q = T.smooth_path(P, 10)
    hollow("osh_hose", Q, .0212, .0141, a, "rubber_hose", 32)
    for k, (p, d, to) in enumerate(((tilt((2.4540, .3660, .3130)), NY, (-.4, 0, -1)), (tuple(STUB33 + NY * .0080), NY, (.3, 0, -1)))):                      # 34
        worm(f"osh_clamp{k}", p, d, .0212, a, to=to, w=.0130, mat="zinc")
    # 33B with the strap 33A: holds the hose at its front bend and goes up to the longitudinal [F 287; the upper end is not seen: E]
    b = body_asm("oil_hose_strap", "Strap of the oil hose", a, {"Fixing": "To the longitudinal member"}, (0, 0, -1))
    i = int(np.argmin([(Vector(q) - Vector((2.4800, .4420, .2800))).length for q in Q]))
    c, ax = Vector(Q[i]), (Vector(Q[i + 1]) - Vector(Q[i - 1])).normalized()
    top = Vector((2.5180, .4950, long_z(2.5180)))
    ed = top - c
    ed = (ed - ax * ed.dot(ax)).normalized()
    s = ax.cross(ed).normalized()
    R = .0214
    prof = [(R * math.cos(q), R * math.sin(q)) for q in np.linspace(math.radians(8), math.radians(352), 44)]
    G = [[tuple(c + ed * u + s * v + ax * w) for w in (-.0070, 0, .0070)] for u, v in [(R + .0200, .0010), (R + .0030, .0012)] + prof + [(R + .0030, -.0012), (R + .0200, -.0010)]]
    sheet("ohs_clamp", G, .0012, "zinc", b, up=tuple(ed))
    h = c + ed * (R + .0125)
    T.bolt("ohs_screw", h + s * .0034, tuple(s), .010, b, washer=.0060, shank=.0029, L=.0140, h=.0040)
    T.nut("ohs_nut", h - s * .0058, tuple(-s), .010, b, h=.0050, bore=.0030)
    g = h - s * .0038
    S = [g - ed * .0070, g, g + ed * .0180, g.lerp(top, .62) - NZ * .0030, top - NZ * .0150 - NY * .0060, top - NZ * .0024 + NY * .0060, top - NZ * .0016 + NY * .0160, top - NZ * .0016 + NY * .0260]
    wd = ax if ax.x > 0 else -ax
    st = strap("ohs_strap", S, [wd, wd, wd, (1, 0, 0), (1, 0, 0), (1, 0, 0), (1, 0, 0), (1, 0, 0)], .0120, .0016, "zinc", b, up=tuple(s))
    q = top + NY * .0180
    T.safe_cut(st, [lib.cyl("cut_ohs", q - NZ * .0080, q + NZ * .0040, .0033, seg=20), lib.cyl("cut_ohs2", g - s * .0060, g + s * .0060, .0033, seg=20)], keep=.3)
    T.bolt("ohs_bolt", q - NZ * .0034, (0, 0, -1), .010, b, washer=.0060, shank=.0029, L=.0140, h=.0040)


# --------------------------------------------------------------------------------------------------- 35 breather hose, 19 hose to the air cleaner
def breather(e):
    a = body_asm("breather_hose", "Breather hose, engine to oil tank", None, {"Hose": "ID 28 mm"}, (-.3, 0, 1))
    d = Vector(C.turn(Vector((.10, .78, .62)).normalized()))
    c = tilt((2.5205, 0, .5945))                            # the lid's stub: breather() of engine_case.py
    m = STUB35
    P = [c + d * .0300, c + d * .0380, c + d * .0500, *blend([(2.5480, .0550, .6260), (2.5680, .1250, .6175), (2.5990, .2100, .6350), (2.5960, .2960, .6760), (2.5670, .3800, .6970), (2.5450, .4130, .7350)], [1, .95, .8, .6, .4, .2]), (2.5380, .4460, .7660), (2.5580, .4730, .7950),
         m + STUB35_D * .0120, m - STUB35_D * .0060, m - STUB35_D * .0220]
    Q = T.smooth_path(P, 9)
    # from 1980 on two hoses 35A, 35B with the ribbed connecting piece 35C between them [K, S 104-00]; its place in the length is an estimate
    i = int(np.argmin([(Vector(p) - Vector((2.5985, .2500, .6540))).length for p in Q]))
    o, t = Vector(Q[i]), (Vector(Q[i + 1]) - Vector(Q[i - 1])).normalized()
    far = lambda q_, s_: [p for p in q_ if (Vector(p) - o).dot(t) * s_ > .0300 or (Vector(p) - o).length > .0600]      # noqa: E731
    qa, qb = far(Q[:i], -1), far(Q[i:], 1)
    hollow("brh_hose_a", [*qa, *(o - t * h for h in (.0240, .0170, .0110, .0050))], .0180, .0141, a, "rubber_hose", 32)
    hollow("brh_hose_b", [*(o + t * h for h in (.0050, .0110, .0170, .0240)), *qb], .0180, .0141, a, "rubber_hose", 32)
    prof = [(.0112, -.0280), (.0132, -.0280)] + [(r_, x_ + d_) for x_ in (-.0230, -.0165, -.0100) for r_, d_ in ((.0140, .0004), (.0133, .0050))] + [(.0140, -.0046), (.0186, -.0046), (.0190, -.0040), (.0190, .0040), (.0186, .0046), (.0140, .0046)]
    prof += [(r_, x_ + d_) for x_ in (.0100, .0165, .0230) for r_, d_ in ((.0133, -.0050), (.0140, -.0004))] + [(.0132, .0280), (.0112, .0280)]
    lib.lathe("brh_connector", prof, origin=o, axis=t, seg=40, closed=True, mat="plastic_black", asm=a, bevel=.0003)
    for k, s_ in enumerate((-1, 1)):
        worm(f"brh_clamp{k + 2}", o + t * (s_ * .0130), t, .0180, a, to=(-.7, -.2, .6), w=.0090)
    worm("brh_clamp0", c + d * .0385, d, .0180, a, to=(0, -.6, 1), w=.0090)
    worm("brh_clamp1", m - STUB35_D * .0130, STUB35_D, .0180, a, to=(-.3, .8, .6), w=.0090)
    # 19
    b = body_asm("air_cleaner_hose", "Hose, oil tank to air cleaner", None, {"Hose": "ID 18 mm"}, (-.4, 0, 1))
    P = [(2.5480, .5240, .7020), (2.5480, .5060, .7020), (2.5490, .4860, .7030), (2.5600, .4580, .7200), (2.5735, .4400, .7400), (2.5960, .4130, .7680), (2.6170, .3850, .7900), (2.6255, .3600, .7970), (2.6260, .3420, .7970), (2.6260, .3305, .7970)]
    P = blend(P, [0, 0, 0, .1, .3, .55, .8, 1, 1, 1])
    Q = T.smooth_path(P, 9)
    hollow("ach_hose", Q, .0125, .0092, b, "rubber_hose", 26)
    worm("ach_clamp0", (2.5480, .5170, .7020), NY, .0125, b, to=(-1, 0, .5), w=.0090)
    worm("ach_clamp1", tilt((2.6260, .3400, .7970)), NY, .0125, b, to=(-.4, 0, 1), w=.0090)
    # 41-43 retaining bracket: strip with two spring loops round the hose
    g = body_asm("air_cleaner_hose_bracket", "Hose bracket", b, {"Screw": "M 6 x 15"}, (0, -1, 0))
    i = int(np.argmin([(Vector(q) - Vector((2.5735, .4400, .7400))).length for q in Q]))
    q, ax = Vector(Q[i]), (Vector(Q[i + 1]) - Vector(Q[i - 1])).normalized()
    u, v, _ = T.basis(ax, (0, .7, -.7))
    r, wr = .0141, .0011
    W = []
    for t in np.linspace(0, 1, 70):                         # two and a half turns of spring wire
        an = 2 * math.pi * 2.5 * t
        W.append(q + ax * (.0110 * (2 * t - 1)) + (v * math.cos(an) + u * math.sin(an)) * r)
    foot = [(2.5735, .5440, .5400), (2.5735, .5440, .5560), (2.5735, .5440, .5800), (2.5735, .5434, .6000), (2.5735, .5405, .6250), (2.5735, .5270, .6700), (2.5735, .4900, .7050)]
    lib.tube("ahb_wire", [tuple(p) for p in W], wr, seg=10, mat="zinc", asm=g, smooth=70)
    top = q + v * (r + .0028)
    strap("ahb_strip", foot + [top], [NX] * 6 + [NX + ax, ax], .0120, .0016, "zinc", g, up=(0, -1, .2))
    T.bolt("ahb_bolt", (2.5735, .5423, .5560), (0, -1, 0), .010, g, washer=.0062, shank=.0029, L=.0150, h=.0040)


# --------------------------------------------------------------------------------------------------- 104-05/9, 10
def regulator_pipes(e):
    a = body_asm("oil_pipe_9", "Oil pipe, engine to thermostat", None, {"Pipe": "20 mm"}, (0, 1, -.5))
    r, M = .0100, "zinc_yellow"
    # 911 107 743 12: the hose is pressed right behind the nut (lower drawing of 104-05; photos 287, 301)
    p0, d0 = tilt(T20), Vector(C.turn(D20))
    pipe_nut("op9_nut0", p0, -d0, r, a, af=.036, L=.0200)
    lib.ring("op9_neck", p0, p0 + d0 * .0165, r, .0082, seg=30, mat=M, asm=a)
    ferrule("op9_f0", p0 + d0 * .0085, d0, r + .0002, .0165, a, L=.0340)
    f2, d2 = Vector((2.5905, .4712, .3470)), Vector((.957, .079, -.277)).normalized()
    ferrule("op9_f1", f2, d2, r + .0002, .0165, a, L=.0300)
    h0 = p0 + d0 * .0165
    H = [h0, h0 + d0 * .0300, *blend([(2.8255, .4166, .2589)], [.4]), (2.8000, .4263, .2695), (2.7762, .4402, .2806), (2.7528, .4547, .2918), (2.7283, .4662, .3026), (2.7022, .4729, .3125), (2.6745, .4756, .3219),
         (2.6459, .4755, .3308), f2 + d2 * .0290, f2 + d2 * .0080]
    hose("op9_hose", H, .0165, .0102, a)
    pipe("op9_pipe1", [f2 + d2 * .0020, f2 - d2 * .0300, (2.5180, .5060, .3960), (2.4800, .5260, .4470), (2.4350, .5590, .4495), (2.2720, .5590, .4520), (2.0400, .5590, .4530), (1.9950, .5665, .4530), U9], r, a, M, .030)
    pipe_nut("op9_nut1", U9, -NX, r, a)
    q9 = Vector((2.4760, .5270, long_z(2.4800) - .0021))                                                        # tab of the pipe under the longitudinal, bolt 27
    T.pl("op9_plate", lib.rect2d(-.0110, .0110, -.0040, .0240, .0040), q9, NX, -NY, 0, .0020, holes=[(0, .0150, .0034)], n=NZ, mat=M, asm=a, bevel=.0003)
    lib.box("op9_web", 2.4690, 2.4830, .5260, .5280, .4540, long_z(2.4800) - .0015, mat=M, asm=a, bevel=.0003)
    b = body_asm("oil_pipe_10", "Oil pipe, thermostat to tank", None, {"Pipe": "22 mm"}, (0, 1, -.5))
    R = .0110
    pipe_nut("op10_nut0", BOSS10, NX, R, b, af=.036, L=.0190)
    lib.ring("op10_neck", BOSS10 - NX * .0110, BOSS10, R, R - .0015, seg=28, mat="zinc", asm=b)
    f3, f4 = BOSS10 - NX * .0075, Vector((2.5000, .5545, .4150))
    ferrule("op10_f0", f3, -NX, R + .0002, .0148, b, L=.0290)
    ferrule("op10_f1", f4, NX, R + .0002, .0148, b, L=.0290)
    hose("op10_hose", [f3 - NX * .0080, f3 - NX * .0270, (2.5940, .5880, .4240), (2.5740, .5650, .4120), (2.5500, .5545, .4125), f4 + NX * .0270, f4 + NX * .0080], .0148, .0112, b)
    pipe("op10_pipe", [f4 + NX * .0020, (2.4500, .5590, .4170), (2.2720, .5590, .4200), (2.0400, .5590, .4100), (1.9950, .5665, .4080), U10], R, b, M, .030)
    pipe_nut("op10_nut1", U10, -NX, R, b)
    # 18-20, 24, 27: clamps on the wall of the wheel housing
    c = body_asm("oil_pipe_clamp_rear", "Double clamp of the oil pipes", a, {"Pipes": "20 and 22 mm"}, (0, 1, 0))
    x = 2.3000
    lib.ring("opr_sleeve", (x - .0235, .5590, .4515), (x + .0235, .5590, .4515), .0116, .0102, seg=30, mat="rubber", asm=c)
    q = saddle("opr_clamp", (x, .5590, .4356), NX, NY, NZ, .0318, .0118, .0310, .0016, c, .0033, lip=.0040)
    T.nut("opr_nut", q + NY * .0016, NY, .010, c, h=.0050, bore=.0030, stud=.0020, washer=.0060, wt=.0014)
    lib.lathe("opr_ring", [(.0032, 0), (.0056, 0), (.0056, .0015), (.0032, .0015)], origin=q, axis=(0, 1, 0), seg=22, closed=True, mat="steel_dark", asm=c)
    T.thread("opr_stud", (x, .5450, .4356), q + NY * .0040, .0030, c, "zinc")
    T.bolt("op9_plate_bolt", q9 - NY * .0150 - NZ * .0016, (0, 0, -1), .010, c, shank=.0029, L=.0150, h=.0040)
    lib.ring("op9_plate_ring", q9 - NY * .0150 - NZ * .0016, q9 - NY * .0150 - NZ * .0001, .0056, .0032, seg=22, mat="steel_dark", asm=c)


# --------------------------------------------------------------------------------------------------- 104-05/11, 12 along the sill
SILL = {"12": (.5720, .6000, E13[0], U12), "11": (.6100, .6240, E13[1], U11)}


def sill_pipes(e):
    R, M = .0110, "zinc"
    par = None
    for k, name, info in (("12", "Oil pipe to the front cooler", "tank side"), ("11", "Oil pipe from the front cooler", "return")):
        y, y2, p, u = SILL[k]
        a = body_asm(f"oil_pipe_{k}", name, None, {"Pipe": "22 mm", "Runs": "Along the right sill"}, (0, .8, -1))
        zf = .2005
        zu = .2450 if k == "12" else .2300
        end = male(f"op{k}_male", p + NX * .0145, -NX, R, a, af=.030)
        P = [u, (u.x, u.y, zu), (1.7900, y + (u.y - y) * .45, zf + .0060), (1.6800, y, zf), (1.4000, y, zf), (.8000, y, zf + .0010), (.5600, y, zf - .0005), (.4650, (y + y2) / 2, zf - .0010), (.4300, y2, zf + .0010), (.3805, y2, .2130), (.3800, y2, .5200),
             (.3680, y2, .6600), (.3430, y2, .7700)] + ([(.3150, y2, .8195), (.2300, y2, .8074), (.1600, y2, .7870)] if k == "12" else [(.3130, y2, .8050), (.2300, y2, .8030), (.1600, y2, .7880)]) + [(.0200, y2, .7600), (-.1050, p.y, .7060), (-.1650, p.y, p.z), end]
        pipe(f"op{k}_pipe", P, R, a, M, .040, seg=28)
        pipe_nut(f"op{k}_nut", u, NZ, R, a)
        par = par or a
    # 21-23: three double clamps under the floor, 18 sleeve
    c = body_asm("oil_pipe_clamps_floor", "Clamps under the floor", par, {"Quantity": "3"}, (0, 0, -1))
    ym, sp = (SILL["12"][0] + SILL["11"][0]) / 2, SILL["11"][0] - SILL["12"][0]
    for k, x in enumerate((1.5000, 1.0000, .6200)):
        z = .2005 + (.0007 if k == 1 else 0)
        q = saddle(f"ocf_clamp{k}", (x, ym, z), NX, -NZ, NY, sp, .0113 + (.0012 if k == 2 else 0), .0310, .0016, c, .0035, lip=.0040)
        T.bolt(f"ocf_screw{k}", q, (0, 0, -1), .010, c, washer=.0080, shank=.0030, L=.0335, h=.0050, wt=.0016)
    lib.ring("ocf_sleeve", (.5965, SILL["12"][0], .2005), (.6435, SILL["12"][0], .2005), .0123, .0111, seg=30, mat="rubber", asm=c)
    # 25, 26, 20, 27: in the front wheel housing
    g = body_asm("oil_pipe_clamps_front", "Clamps in the front wheel housing", par, {"Bolt": "M 6 x 20"}, (-1, 0, 0))
    y0, y1 = SILL["12"][1], SILL["11"][1]
    h = pclip("ocw_double", (.3800, y1, .5000), NZ, .0113, NY, NX, g, two=y1 - y0)
    T.bolt("ocw_bolt0", h - NX * .0016, (-1, 0, 0), .010, g, shank=.0029, L=.0200, h=.0040)
    lib.ring("ocw_ring0", h, h - NX * .0016, .0056, .0032, seg=22, mat="steel_dark", asm=g)
    h = pclip("ocw_single", (.2700, y0, .8131), (1, 0, .142), .0113, -NY, (-.142, 0, 1), g, ear=.0130)
    T.bolt("ocw_bolt1", h - NZ * .0016, (0, 0, -1), .010, g, shank=.0029, L=.0080, h=.0040)
    lib.ring("ocw_ring1", h, h - NZ * .0016, .0056, .0032, seg=22, mat="steel_dark", asm=g)


def build():
    e = root()
    cam_lines(e)
    under_pipe(e)
    suction(e)
    breather(e)
    regulator_pipes(e)
    sill_pipes(e)
