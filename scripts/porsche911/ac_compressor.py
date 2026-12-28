"""Porsche 911 SC (1983, USA): compressor of the air conditioning with clutch, belt and brackets, catalogue 813-15 and 813-30.

Written in the engine frame, engine_place.py carries it into the car. Local axes of the compressor: u to the rear along the shaft, v outboard (away from the sump plate, to the head), w up.
Sizes [D]: published drawing of the York 206/209/210: shaft end 104.9 and other end 68.8 from the middle, 142.7 across the mounting faces, 211.6 from sump to head, shaft 67.8 above the base,
holes 3/8-16 UNC on 114.3 x 85.7. Place [F]: BaT-165 no. 253 (spec.AC_SHAFT); shapes [S]: figures 813-15 and 813-30, the latter is an exact axonometry (y 912, 540; z 0, -1600; x 1461, -337 px/m),
its flat parts were straightened with that. The strut 2 does not close between the two brackets as drawn, it is fitted between their holes [E].
"""
import math

import bmesh
import numpy as np
from mathutils import Vector

from carkit import lib
from . import kit as T
from . import spec as C
from .engine_case import T_asm, root

V = Vector
AY, AZ = C.AC_SHAFT
BX, XG = C.X_AC, C.X_AC_BELT
ZC = C.Z_CRANK
BLK, ALU = "black_paint", "case_alu"
HU, HV = .04285, (-.0358, .0785)                        # threaded holes of the mounting faces
W0 = .0714                                              # half the width across them
RP, RQ = .0585, .0777                                   # outside of the belt on the crankshaft and on the clutch
ZP = AZ - W0                                            # lower mounting face
B1, B2 = (.1464, .4320), (.0916, .3100)                 # holes of the engine bracket for strut 2 [S 813-30/1]
M_, T_ = (.1960, .4520), (.2480, .5120)                 # its holes in the web of bracket 13
STRAP_LOW = (2.8662, .3465, .5215)                      # stud of the upper valve cover
PORT_S = V((BX - .0400, AY + .1610, AZ + .0400))        # threaded ends of the valves, for the hoses
PORT_D = V((BX - .0370, AY + .1590, AZ - .0400))


def P(u, v, w):
    return V((BX + u, AY + v, AZ + w))


BOLTS = [(s * .0500, t * .0240) for s in (-1, 1) for t in (-1, 1)] + [(s * .0360, t * .0500) for s in (-1, 1) for t in (-1, 1)]
SUMP = [(u, s * .0640) for u in (-.0600, -.0330, -.0040, .0250, .0500) for s in (-1, 1)] + [(u, w) for u in (-.0615, .0515) for w in (-.0230, .0230)]
COIL = [(.0500 * math.cos(t), .0500 * math.sin(t)) for t in np.radians((45, 135, 225, 315))]


def octa(hu, hw, fu, fw, r=.006):
    """Outline of the cylinder head: eight corners."""
    return lib.fillet2d([(-fu, hw), (fu, hw), (hu, fw), (hu, -fw), (fu, -hw), (-fu, -hw), (-hu, -fw), (-hu, fw)], r, 4)


def slab(name, pts, v0, v1, asm, mat, holes=(), **kw):
    """Plate square to the cylinders, outline in u, w."""
    return T.pl(name, pts, P(0, 0, 0), (1, 0, 0), (0, 0, 1), v0, v1, n=(0, 1, 0), holes=holes, mat=mat, asm=asm, **kw)


def flat(name, pts, z0, z1, asm, holes=(), r=.004, mat=BLK, **kw):
    """Horizontal sheet, outline in x, y."""
    return T.pl(name, pts, (0, 0, 0), (1, 0, 0), (0, 1, 0), z0, z1, n=(0, 0, 1), r=r, holes=holes, mat=mat, asm=asm, bevel=.0003, **kw)


def upright(name, pts, x0, x1, asm, holes=(), r=.004, mat=BLK, **kw):
    """Sheet square to the shaft, outline in y, z."""
    return T.pl(name, pts, (0, 0, 0), (0, 1, 0), (0, 0, 1), x0, x1, n=(1, 0, 0), r=r, holes=holes, mat=mat, asm=asm, bevel=.0003, **kw)


def slot(cx, cy, hx, hy):
    """Hole with round ends."""
    return lib.rect2d(cx - hx, cx + hx, cy - hy, cy + hy, min(hx, hy) * .98, 8)


def compressor(e):
    a = T_asm("ac_compressor", "Air-conditioning compressor", e, dict([("Maker", "York, two cylinders"), ("Oil", "in its own sump")]), (.3, .4, 1))
    box = lambda n, u0, u1, v0, v1, w0, w1, b=.004: lib.box(n, BX + u0, BX + u1, AY + v0, AY + v1, AZ + w0, AZ + w1, bevel=b)       # noqa: E731
    Q = [box("q0", -.0675, .0570, -.0638, -.0560, -.0700, .0700, .003), box("q1", -.0600, .0500, -.0600, .0700, -.0580, .0580, .010),
         lib.cyl("q2", P(.0400, 0, 0), P(.0540, 0, 0), .0580, seg=64), lib.cyl("q3", P(-.0680, 0, 0), P(-.0500, 0, 0), .0370, seg=48)]
    sec = [(.0550, .0540, .0560, .0400, .0380), (.0780, .0560, .0640, .0300, .0380), (.0900, .0585, .0715, .0220, .0360), (.1044, .0585, .0715, .0220, .0360)]
    Q.append(lib.loft("q4", [[tuple(P(u, v, w)) for u, w in octa(hu, hw, fu, fw)] for v, hu, hw, fu, fw in sec]))
    cut = [box("c0", -.0480, .0440, -.0700, .0340, -.0490, .0490, .008)]
    cut += [lib.cyl(f"c1{k}", P(k * .0270, .0200, 0), P(k * .0270, .1100, 0), .0238, seg=48) for k in (-1, 1)]
    cut += [lib.cyl("c2", P(-.0560, 0, 0), P(.0700, 0, 0), .0145, seg=32), lib.cyl("c3", P(.0440, 0, 0), P(.0600, 0, 0), .0270, seg=40)]
    cut += [lib.cyl(f"c7{k}", P(u, -.0700, w), P(u, -.0520, w), .0034, seg=16) for k, (u, w) in enumerate(SUMP)]
    cut += [lib.cyl(f"c8{k}", P(.0410, v, w), P(.0600, v, w), .0034, seg=16) for k, (v, w) in enumerate(COIL)]
    cut += [lib.cyl(f"c9{k}", P(u, .0880, w), P(u, .1100, w), .0044, seg=16) for k, (u, w) in enumerate(BOLTS)]
    for s in (-1, 1):
        Q.append(box(f"q5{s}", -.0535, .0535, -.0470, .0895, *sorted((s * .0480, s * W0)), .003))
        for u in (-HU, HU):
            for v in HV:
                Q.append(lib.cyl(f"q6{s}{u}{v}", P(u, v, s * .0450), P(u, v, s * W0), .0125, seg=28))
                cut.append(lib.cyl(f"c4{s}{u}{v}", P(u, v, s * .0540), P(u, v, s * (W0 + .002)), .0040, seg=18))
        tray = [(-.0250, -.0405), (.0250, -.0405), (.0465, -.0170), (.0465, .0600), (.0250, .0830), (-.0250, .0830), (-.0465, .0600), (-.0465, -.0170)]
        cut.append(T.pl(f"c5{s}", tray, P(0, 0, s * .0585), (1, 0, 0), (0, 1, 0), 0, .020, n=(0, 0, s), r=.005))
        Q.append(lib.cyl(f"q7{s}", P(0, .0150, s * .0500), P(0, .0150, s * .0615), .0135, seg=32))
        cut.append(lib.cyl(f"c6{s}", P(0, .0150, s * .0450), P(0, .0150, s * .0640), .0050, seg=20))
    T.cast("acc_case", Q, a, ALU, voxel=.0016, it=4, cut=cut)
    T.nut("acc_plug_low", P(0, .0150, -.0586), (0, 0, -1), .0143, a, mat="brass", h=.0060, bore=.0040, washer=.0095)
    # crankshaft with two throws, rods and pistons
    pin = .0237
    lib.lathe("acc_shaft", [(0, -.0545), (.0140, -.0545), (.0140, -.0430), (.0100, -.0420), (0, -.0420)], origin=P(0, 0, 0), axis=(1, 0, 0), seg=36, mat="steel_forged", asm=a)
    nose = lib.lathe("acc_nose", [(0, .0410), (.0140, .0410), (.0140, .0640), (.0120, .0650), (.0092, .1000), (.0088, .1040), (.0080, .1049), (.0045, .1049), (.0045, .0800), (0, .0800)], origin=P(0, 0, 0), axis=(1, 0, 0), seg=36, mat="steel_forged", asm=a)
    T.safe_cut(nose, [lib.box("k", BX + .0778, BX + .0922, AY + .0083, AY + .0160, AZ - .00205, AZ + .00205)], keep=.8)     # keyway of the clutch
    for k, (u0, u1, o) in enumerate(((-.0425, -.0365, (-1,)), (-.0175, -.0110, (-1, 0)), (.0110, .0175, (0, 1)), (.0365, .0415, (1,)))):
        for q in o:
            d = -1 if q <= 0 and k < 2 else 1
            H = [(0, -.0170), (.0120, -.0150), (.0170, 0), (.0130, pin + .0100), (0, pin + .0140), (-.0130, pin + .0100), (-.0170, 0), (-.0120, -.0150)]
            if q:
                T.pl(f"acc_web{k}", [(w, d * v) for w, v in H], P(0, 0, 0), (0, 0, 1), (0, 1, 0), u0, u1, n=(1, 0, 0), r=.004, mat="steel_forged", asm=a, bevel=.001)
    lib.cyl("acc_mid", P(-.0112, 0, 0), P(.0112, 0, 0), .0140, seg=30, mat="steel_forged", asm=a)
    for k, d in ((-1, -1), (1, 1)):
        u, c = k * .0270, d * pin
        lib.cyl(f"acc_pin{k}", P(u - .0098, c, 0), P(u + .0098, c, 0), .0115, seg=28, mat="steel_gear", asm=a)
        top = .1035 if d > 0 else .1035 - 2 * pin
        lib.lathe(f"acc_piston{k}", [(0, 0), (.0230, 0), (.0236, -.0006), (.0236, -.0050), (.0224, -.0052), (.0224, -.0068), (.0236, -.0070), (.0236, -.0330), (.0205, -.0330), (.0205, -.0080), (0, -.0080)], origin=P(u, top, 0), axis=(0, 1, 0), seg=44, mat="cyl_alu", asm=a)
        g = top - .0200
        lib.ring(f"acc_rod_b{k}", P(u - .0070, c, 0), P(u + .0070, c, 0), .0165, .0116, seg=32, mat="alu_cast", asm=a)
        lib.cyl(f"acc_rod_s{k}", P(u - .0070, g, 0), P(u + .0070, g, 0), .0085, seg=24, mat="alu_cast", asm=a)
        lib.box(f"acc_rod{k}", BX + u - .0035, BX + u + .0035, AY + c + .0150, AY + g - .0070, AZ - .0060, AZ + .0060, bevel=.0015, mat="alu_cast", asm=a)
        lib.cyl(f"acc_gudgeon{k}", P(u - .0195, g, 0), P(u + .0195, g, 0), .0050, seg=20, mat="steel_gear", asm=a)
    # name plate on the side to the clutch
    T.pl("acc_name", [(-.0190, -.0190), (.0190, -.0190), (.0190, .0190), (-.0190, .0190)], P(.0590, .0830, -.0020), (0, 1, 0), (0, 0, 1), 0, .0008, n=(1, 0, 0), r=.001, mat="black_paint", asm=a, bevel=0)
    for v, w in ((-.0165, .0165), (.0165, .0165), (-.0165, -.0165), (.0165, -.0165)):
        lib.sphere(f"acc_rivet{v}{w}", P(.0598, .0830 + v, -.0020 + w), .0014, mat="alu", asm=a)
    # 11 gasket and the sump plate with its ribs
    rim = [(-.0680, -.0705), (.0575, -.0705), (.0575, .0705), (-.0680, .0705)]
    g = T_asm("ac_sump_gasket", "Compressor sump gasket", e, None, (0, -1, .3))
    slab("asg_11", rim, -.0646, -.0638, g, "gasket", r=.005, holes=[[(u, w) for u, w in lib.rect2d(-.0500, .0450, -.0510, .0510, .008, 5)]] + [(u, w, .0036) for u, w in SUMP], bevel=0)
    m = T_asm("ac_sump", "Compressor sump plate", e, {"Bolts": "14"}, (0, -1, .5))
    slab("asu_plate", rim, -.0678, -.0646, m, ALU, r=.005, bevel=.0006, holes=[(u, w, .0036) for u, w in SUMP])
    for k, w in enumerate(np.linspace(-.0420, .0420, 5)):
        lib.box(f"asu_rib{k}", BX - .0480, BX + .0430, AY - .0716, AY - .0676, AZ + w - .0018, AZ + w + .0018, bevel=.0008, mat=ALU, asm=m)
    for k, (u, w) in enumerate(SUMP):
        T.bolt(f"asu_b{k}", P(u, -.0678, w), (0, -1, 0), .0111, m, mat="steel_dark", h=.0044, shank=.0031, L=.0140)
    # 13 oil plug with the O-ring 12
    q = T_asm("ac_oil_plug", "Compressor oil plug", e, None, (0, 0, 1))
    T.bolt("aop_13", P(0, .0150, .0631), (0, 0, 1), .0143, q, mat="brass", h=.0060, shank=.0047, L=.0140)
    lib.ring("aop_12", P(0, .0150, .0616), P(0, .0150, .0631), .0092, .0050, seg=28, mat="rubber", asm=q)
    # 7 seal plate, 8 O-ring, 9 seal
    q = T_asm("ac_shaft_seal", "Compressor shaft seal", e, None, (1, 0, 0))
    lib.lathe("ase_7", [(.0150, .0541), (.0415, .0541), (.0415, .0572), (.0405, .0580), (.0225, .0585), (.0205, .0612), (.0150, .0612)], origin=P(0, 0, 0), axis=(1, 0, 0), seg=60, closed=True, mat="steel_dark", asm=q)
    T.clip_ring("ase_8", P(.0530, 0, 0), (1, 0, 0), .0255, q, mat="rubber", w=.0018)
    lib.lathe("ase_9", [(.0145, .0455), (.0250, .0455), (.0250, .0500), (.0215, .0508), (.0215, .0538), (.0145, .0538)], origin=P(0, 0, 0), axis=(1, 0, 0), seg=40, closed=True, mat="steel", asm=q)
    for k in range(6):
        t = math.radians(60 * k + 30)
        T.bolt(f"ase_b{k}", P(.0580, .0335 * math.cos(t), .0335 * math.sin(t)), (1, 0, 0), .0095, q, h=.0036)
    head(e)




def head(e):
    """14 gasket, 15 valve plate, 16 gasket; 17 cylinder head; 18..22 valves."""
    out = octa(.0585, .0715, .0220, .0360)
    vb = [(0, s * w) for s in (-1, 1) for w in (.0180, .0620)]
    hb = [(u, w, .0044) for u, w in BOLTS + vb]
    a = T_asm("ac_valve_plate", "Compressor valve plate and gaskets", e, None, (0, 1, .2))
    slab("avp_14", out, .1044, .1052, a, "gasket", bevel=0, holes=hb + [(k * .0270, 0, .0246) for k in (-1, 1)])
    slab("avp_15", out, .1052, .1112, a, "steel_brushed", bevel=.0004, holes=hb)
    slab("avp_16", out, .1112, .1120, a, "gasket", bevel=0, holes=hb + [[(u, w) for u, w in lib.rect2d(t * .0260 - .0160, t * .0260 + .0160, s * .0290 - .0090, s * .0290 + .0090, .006, 5)] for s in (-1, 1) for t in (-1, 1)])
    for k in (-1, 1):                                       # reeds over both cylinders
        lib.lathe(f"avp_reed{k}", [(0, .1036), (.0120, .1036), (.0130, .1044), (.0130, .1052), (0, .1052)], origin=P(k * .0270, 0, 0), axis=(0, 1, 0), seg=36, mat="steel", asm=a)
    h = T_asm("ac_head", "Compressor cylinder head", e, None, (0, 1, .4))
    Q = [slab("q0", out, .1120, .1270, None, ALU)]
    for s in (-1, 1):                                       # channel across the middle, slanting ribs, pads of the valves
        Q.append(lib.box(f"q1{s}", BX - .0560, BX + .0560, AY + .1250, AY + .1340, AZ + s * .0095 - .0020, AZ + s * .0095 + .0020))
        Q.append(slab(f"q2{s}", lib.fillet2d([(0, s * .0100), (.0150, s * .0220), (.0170, s * .0400), (.0130, s * .0580), (0, s * .0710), (-.0130, s * .0580), (-.0170, s * .0400), (-.0150, s * .0220)], .004, 4), .1250, .1400, None, ALU))
        for t in (-1, 1):
            d = V((t * .0480, 0, s * .0340)) - V((t * .0100, 0, s * .0120))
            L = d.length
            Q.append(T.pl(f"q3{s}{t}", [(0, -.0020), (L, -.0020), (L, .0020), (0, .0020)], P(t * .0100, .1250, s * .0120), d, d.normalized().cross(V((0, 1, 0))), 0, .0080, n=(0, 1, 0)))
    Q.append(lib.box("q4", BX + .0520, BX + .0560, AY + .1250, AY + .1340, AZ - .0110, AZ + .0110))
    Q.append(lib.box("q5", BX - .0560, BX - .0520, AY + .1250, AY + .1340, AZ - .0110, AZ + .0110))
    cut = [lib.cyl(f"c0{u}{w}", P(u, .1100, w), P(u, .1450, w), .0044, seg=16) for u, w in BOLTS] + [lib.cyl(f"c1{w}", P(0, .1100, w), P(0, .1450, w), .0040, seg=16) for u, w in vb]
    cut += [lib.cyl(f"c2{s}", P(0, .1150, s * .0400), P(0, .1450, s * .0400), .0085, seg=28) for s in (-1, 1)]
    cut += [lib.box(f"c3{s}", BX - .0400, BX + .0400, AY + .1100, AY + .1200, AZ + s * .0290 - .0090, AZ + s * .0290 + .0070, bevel=.003) for s in (-1, 1)]
    T.cast("ach_17", Q, h, ALU, voxel=.0012, it=4, cut=cut)
    for k, (u, w) in enumerate(BOLTS):
        T.bolt(f"ach_b{k}", P(u, .1270, w), (0, 1, 0), .0127, h, mat="steel_dark", h=.0056, washer=.0085, shank=.0040, L=.0330)
    for key, label, s, up, port, rt, hx in (("ac_valve_suction", "Suction service valve", 1, .1610, PORT_S, .0110, .0125), ("ac_valve_discharge", "Discharge service valve", -1, .1590, PORT_D, .0094, .0110)):
        a = T_asm(key, label, e, None, (-.2, 1, s * .4))
        w = s * .0400
        oval = lib.fillet2d([(0, w - .0310), (.0105, w - .0240), (.0155, w), (.0105, w + .0240), (0, w + .0310), (-.0105, w + .0240), (-.0155, w), (-.0105, w - .0240)], .006, 4)
        ho = [(0, w - .0220, .0043), (0, w + .0220, .0043)]
        slab(f"{key[3:]}_ring", oval, .1400, .1408, a, "gasket", bevel=0, holes=ho + [(0, w, .0085)])
        c = up
        Q = [slab("q0", oval, .1408, .1470, None, "zinc"), lib.cyl("q1", P(0, .1440, w), P(0, c, w), .0115, seg=32), lib.cyl("q2", P(-.0260, c, w), P(.0220, c, w), .0108, seg=36)]
        Q.append(lib.box("q3", BX - .0140, BX + .0140, AY + c - .0120, AY + c + .0110, AZ + w - .0120, AZ + w + .0120, bevel=.002))
        Q.append(lib.cyl("q4", P(-.0020, c, w), P(-.0020, c, w + s * .0165), .0060, seg=6))
        T.cast(f"{key[3:]}_body", Q, a, "zinc", voxel=.0010, it=3, cut=[lib.cyl(f"c{t}", P(0, .1380, w + t * .0220), P(0, .1560, w + t * .0220), .0043, seg=16) for t in (-1, 1)] + [lib.cyl("c5", P(0, .1380, w), P(0, .1550, w), .0080, seg=24)])
        T.thread(f"{key[3:]}_port", P(-.0250, c, w), port, rt, a, "zinc", pitch=.0018, seg=28)
        lib.cyl(f"{key[3:]}_hex", P(-.0275, c, w), P(-.0235, c, w), hx, seg=6, mat="zinc", asm=a)
        lib.cyl(f"{key[3:]}_neck", P(.0210, c, w), P(.0290, c, w), .0080, seg=24, mat="zinc", asm=a)
        lib.cyl(f"{key[3:]}_gauge", P(-.0020, c, w + s * .0160), P(-.0020, c, w + s * .0215), .0066, seg=24, mat="plug_blue", asm=a)
        lib.lathe(f"{key[3:]}_cap", [(0, .0470), (.0055, .0470), (.0062, .0462), (.0062, .0375), (.0100, .0370), (.0104, .0364), (.0104, .0262), (.0098, .0256), (.0082, .0256), (.0082, .0340), (0, .0340)], origin=P(0, c, w), axis=(1, 0, 0), seg=30, mat="zinc", asm=a)
        for k, t in enumerate((-1, 1)):
            T.bolt(f"{key[3:]}_b{k}", P(0, .1470, w + t * .0220), (0, 1, 0), .0127, a, mat="steel_dark", h=.0056, shank=.0040, L=.0330)


def clutch(e):
    """6 clutch: coil, rotor with two grooves, friction plate on three springs; 1..3 centre bolt, 4 key, 5 bolts of the coil."""
    a = T_asm("ac_clutch", "Magnetic clutch", e, dict([("Belt grooves", "2"), ("Diameter", "152 mm")]), (1, 0, 0))
    O = V((0, AY, AZ))
    lib.lathe("acl_coil", [(.0455, 3.0030), (.0575, 3.0030), (.0580, 3.0036), (.0580, 3.0330), (.0570, 3.0340), (.0465, 3.0340), (.0455, 3.0330)], origin=O, axis=(1, 0, 0), seg=72, closed=True, mat="steel_dark", asm=a)
    ear = [lib.fillet2d([(r * math.cos(t + d), r * math.sin(t + d)) for r, d in ((.0440, -.24), (.0560, -.20), (.0560, .20), (.0440, .24))], .003, 3) for t in np.radians((45, 135, 225, 315))]
    for k, q in enumerate(ear):
        T.pl(f"acl_ear{k}", q, V((2.9967, AY, AZ)), (0, 1, 0), (0, 0, 1), 0, .0024, n=(1, 0, 0), mat="steel_dark", asm=a, bevel=.0003)
    t = math.radians(65)                                    # stub of the twin lead
    lib.box("acl_lead", 2.9975, 3.0070, AY + .0570 * math.cos(t) - .0050, AY + .0570 * math.cos(t) + .0050, AZ + .0570 * math.sin(t) - .0020, AZ + .0570 * math.sin(t) + .0060, bevel=.001, mat="plastic_black", asm=a)
    g = lambda c: [(.0762, c - .0063), (.0667, c - .0032), (.0667, c + .0032), (.0762, c + .0063)]                                              # noqa: E731
    x2 = XG + .0159
    lib.lathe("acl_rotor", [(.0610, 3.0108), (.0748, 3.0108), (.0762, 3.0120)] + g(XG) + g(x2) + [(.0762, x2 + .0079), (.0750, x2 + .0089), (.0610, x2 + .0089), (.0600, x2 + .0086), (.0330, x2 + .0086), (.0330, 3.0060), (.0425, 3.0060), (.0425, 3.0375), (.0610, 3.0375)],
              origin=O, axis=(1, 0, 0), seg=96, closed=True, mat="clutch_grey", asm=a)
    lib.ring("acl_bearing", O + V((3.0085, 0, 0)), O + V((3.0270, 0, 0)), .0329, .0207, seg=48, mat="steel", asm=a)
    lib.ring("acl_hub", O + V((3.0078, 0, 0)), O + V((3.0445, 0, 0)), .0206, .0122, seg=40, mat="steel", asm=a)
    xa = x2 + .0092
    slots = []
    for k in range(6):
        t0 = math.radians(60 * k + 22.6 + 11)
        q = [(.0515 * math.cos(t0 + d), .0515 * math.sin(t0 + d)) for d in np.linspace(0, math.radians(38), 12)] + [(.0475 * math.cos(t0 + d), .0475 * math.sin(t0 + d)) for d in np.linspace(math.radians(38), 0, 12)]
        slots.append(q)
    T.pl("acl_plate", lib.circle2d(0, 0, .0690, 110), V((xa, AY, AZ)), (0, 1, 0), (0, 0, 1), 0, .0046, n=(1, 0, 0), holes=slots + [(0, 0, .0260)], mat="clutch_grey", asm=a, bevel=.0004)
    lib.ring("acl_floor", O + V((x2 + .0086, 0, 0)), O + V((x2 + .0088, 0, 0)), .0560, .0440, seg=64, mat="hose_red", asm=a)           # rust in the slots of the rotor [F]
    # hub plate with three arms
    pts = []
    for k in range(3):
        t0 = math.radians(120 * k + 22.6)
        h = .0115
        pts += [(.0650 * math.cos(t0) - w * math.sin(t0), .0650 * math.sin(t0) + w * math.cos(t0)) for w in (-h * .75, h * .75)]
        b = math.asin(h / .0460)
        pts += [(.0460 * math.cos(t0 + d), .0460 * math.sin(t0 + d)) for d in np.linspace(b, 2 * math.pi / 3 - b, 26)]
    T.pl("acl_arms", pts, V((xa + .0058, AY, AZ)), (0, 1, 0), (0, 0, 1), 0, .0034, n=(1, 0, 0), holes=[(0, 0, .0124)] + [(.0405 * math.cos(t), .0405 * math.sin(t), .0036) for t in np.radians((82.6, 202.6, 322.6))], mat="steel_brushed", asm=a, bevel=.0005)
    for k in range(3):
        t = math.radians(120 * k + 22.6)
        c = V((xa, AY + .0585 * math.cos(t), AZ + .0585 * math.sin(t)))
        lib.lathe(f"acl_rivet{k}", [(0, .0045), (.0045, .0045), (.0045, .0091), (.0070, .0091), (.0068, .0112), (.0050, .0126), (0, .0130)], origin=c, axis=(1, 0, 0), seg=28, mat="steel_brushed", asm=a)
        t = math.radians(120 * k + 82.6)
        c = V((xa + .0091, AY + .0255 * math.cos(t), AZ + .0255 * math.sin(t)))
        lib.lathe(f"acl_dimple{k}", [(0, 0), (.0070, 0), (.0066, .0010), (.0045, .0019), (0, .0022)], origin=c, axis=(1, 0, 0), seg=28, mat="steel_brushed", asm=a)
        c = V((xa + .0050, AY + .0405 * math.cos(t), AZ + .0405 * math.sin(t)))
        lib.lathe(f"acl_stop{k}", [(0, 0), (.0034, 0), (.0034, .0052), (0, .0056)], origin=c, axis=(1, 0, 0), seg=20, mat="rubber", asm=a)
    lib.ring("acl_boss", V((3.0446, AY, AZ)), V((xa + .0060, AY, AZ)), .0190, .0122, seg=40, mat="steel_brushed", asm=a)
    p = V((3.0475, AY, AZ))
    lib.ring("acl_3", p, p + V((.0025, 0, 0)), .0118, .0050, seg=28, mat="steel", asm=a)
    lib.ring("acl_2", p + V((.0025, 0, 0)), p + V((.0044, 0, 0)), .0078, .0050, seg=24, mat="steel_dark", asm=a)
    T.bolt("acl_1", p + V((.0044, 0, 0)), (1, 0, 0), .0127, a, mat="steel_dark", h=.0056, shank=.0039, L=.0200)
    lib.box("acl_4", BX + .0780, BX + .0920, AY + .0085, AY + .0121, AZ - .0020, AZ + .0020, bevel=.0004, mat="steel", asm=a)
    for k, (v, w) in enumerate(COIL):
        T.bolt(f"acl_5{k}", (2.9991, AY + v, AZ + w), (1, 0, 0), .0111, a, h=.0036, shank=.0031, L=.0120)
    x = xa + .0092                                          # maker's label [F 253]
    for nm, y0, y1, mat in (("lab", -.0205, .0045, "label_silver"), ("lab_y", .0056, .0168, "label_yellow")):
        lib.box(f"acl_{nm}", x, x + .0003, AY + y0, AY + y1, AZ - .0390, AZ - .0280, bevel=0, mat=mat, asm=a)


def tangents():
    """Both straight runs of the belt."""
    c1, c2 = np.array((0.0, ZC)), np.array((AY, AZ))
    D = np.linalg.norm(c2 - c1)
    th, dl = math.atan2(AZ - ZC, AY), math.asin((RQ - RP) / D)
    return c1, c2, th, dl


def belt(e):
    """24 V-belt 13 x 1100."""
    from .engine_fan import resample
    a = T_asm("ac_belt", "Air-conditioning belt", e, {"Size": "13 x 1100"}, (1, .3, 0))
    c1, c2, th, dl = tangents()
    up, lo = th + math.pi / 2 + dl, th - math.pi / 2 - dl                                       # directions of the points of contact
    loop = [c2 + RQ * np.array((math.cos(t), math.sin(t))) for t in np.linspace(lo, up, 60)] + [c1 + RP * np.array((math.cos(t), math.sin(t))) for t in np.linspace(up, lo + 2 * math.pi, 44)]
    loop = resample([*loop, loop[0]], 221)[:-1]
    n = np.roll(loop, -1, 0) - np.roll(loop, 1, 0)
    n = np.stack([n[:, 1], -n[:, 0]], 1) / np.linalg.norm(n, axis=1, keepdims=True)
    bm = bmesh.new()
    R = [[bm.verts.new((XG + dx, *(q + m * h))) for dx, h in ((-.0062, 0), (.0062, 0), (.0037, -.0082), (-.0037, -.0082))] for q, m in zip(loop, n)]
    for i in range(len(R)):
        A, B = R[i], R[(i + 1) % len(R)]
        for j in range(4):
            bm.faces.new((A[j], A[(j + 1) % 4], B[(j + 1) % 4], B[j]))
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    lib.obj_from_bm("acb_24", bm, mat="rubber", asm=a, smooth=30)


def brackets(e):
    """16 plate under the compressor, sliding on bracket 13; strut 2 down to the engine bracket, strap 8 to the valve cover."""
    XR = 3.0080
    z1, z0 = ZP, ZP - .0030                                 # plate 16
    y1, y2 = AY + HV[0], AY + HV[1]
    a = T_asm("ac_plate", "Compressor plate", e, {"Bolts": "3/8 inch UNC"}, (0, .2, -1))
    out = [(XR - .0004, .1660), (2.9710, .1640), (2.9690, .2090), (2.8860, .2090), (2.8815, .3410), (2.8560, .3480), (2.8505, .3830), (2.8605, .4010), (2.8930, .3880), (2.9900, .3500), (XR - .0004, .3400)]
    ho = [(BX + s * HU, y, .0050) for s in (-1, 1) for y in (y1, y2)]
    flat("apl_16", out, z0, z1, a, holes=ho + [(BX, (y1 + y2) / 2, .0275), slot(2.8640, .3735, .0045, .0180)], r=.005)
    fl = [(.1660, z1 - .0006), (.3400, z1 - .0006), (.3320, .5511), (.1660, .5511)]
    sl = [(u, v) for u, v in (slot(.2074, .5580, .0170, .0046))], [(u, v) for u, v in (slot(.3110, .5580, .0170, .0046))]
    upright("apl_16f", fl, XR - .0030, XR, a, holes=list(sl), r=.003)
    for s in (-1, 1):
        for y in (y1, y2):
            T.bolt(f"apl_17{s}{y:.2f}", (BX + s * HU, y, z0), (0, 0, -1), .0143, a, h=.0060, shank=.0042, L=.0190)
    b = T_asm("ac_bracket", "Compressor bracket", e, None, (0, .2, -1.3))
    zs = z0 - .0030
    X13 = XR - .0030
    shelf = [(X13 - .0004, .1780), (2.9730, .1760), (2.9720, .2090), (2.9330, .2130), (2.9130, .2230), (2.9130, .2430), (2.8890, .2430), (2.8740, .2470), (2.8705, .3020), (2.8510, .3675), (2.8600, .3820), (2.9200, .3680), (2.9880, .3060), (3.0000, .3120), (X13 - .0004, .3190)]
    flat("abr_13", shelf, zs, z0, b, holes=[slot(BX + HU, .2230, .0100, .0270), slot(BX - HU, .3320, .0100, .0260), (2.8640, .3640, .0043), (2.8705, .3300, .0043)], r=.003)
    web = [(.1780, z0 - .0004), (.3190, z0 - .0004), (.3190, .5450), (.3270, .5470), (.2300, .4400), (.2090, .4300), (.1800, .4300)]
    pts = [(.2000, .5580), (.3030, .5580), T_, M_]
    upright("abr_13w", web, X13 - .0025, X13, b, holes=[(y, z, .0050) for y, z in pts], r=.003)
    for k, (y, z) in enumerate(pts):
        lib.ring(f"abr_wn{k}", (X13 - (.0050 if k == 3 else .0085), y, z), (X13 - .0024, y, z), .0080, .0046, seg=28, mat=BLK, asm=b)
    T.pl("abr_lip", [(X13 - .0200, zs + .0004), (X13, zs + .0004), (X13, .5500), (X13 - .0080, .5500), (X13 - .0200, .5570)], (0, .1780, 0), (1, 0, 0), (0, 0, 1), 0, .0025, n=(0, 1, 0), r=.002, mat=BLK, asm=b, bevel=.0003)
    p = V((X13 - .0100, .1780, .5625))
    T.thread("abr_stud", p, p + V((0, -.0270, 0)), .0040, b, "zinc", seg=18)
    lib.ring("abr_12a", p, p + V((0, -.0018, 0)), .0100, .0042, seg=28, mat="zinc", asm=b)
    T.nut("abr_14a", p + V((0, -.0018, 0)), (0, -1, 0), .013, b, h=.0065, bore=.0040)
    for k, (y, z) in enumerate(pts[:2]):                    # 11 with washer 12 through the slots of the plate
        lib.ring(f"abr_12{k}", (XR, y, z), (XR + .0016, y, z), .0085, .0043, seg=28, mat="zinc", asm=b)
        T.bolt(f"abr_11{k}", (XR + .0016, y, z), (1, 0, 0), .013, b, h=.0050, shank=.0040, L=.0160)
    q = V((2.8640, .3640, 0))
    lib.ring("abr_12c", q + V((0, 0, z1)), q + V((0, 0, z1 + .0016)), .0085, .0043, seg=28, mat="zinc", asm=b)
    T.bolt("abr_11c", q + V((0, 0, z1 + .0016)), (0, 0, 1), .013, b, h=.0053, shank=.0040, L=.0160)
    lib.ring("abr_wnc", q + V((0, 0, zs)), q + V((0, 0, zs - .0060)), .0080, .0044, seg=28, mat=BLK, asm=b)
    # 2 strut with 4 bolts, 5 and 7 washers, 6 nuts
    c = T_asm("ac_strut", "Compressor strut", e, {"Bolts": "4 x M10"}, (1, .2, -.6))
    st = [(.0905, .2965), (.1060, .3020), (.1500, .3800), (.1580, .4140), (.2060, .4390), (.2620, .5040), (.2590, .5230), (.2390, .5240), (.1620, .4590), (.1330, .4460), (.1320, .4260), (.1390, .4200), (.0790, .3190), (.0790, .3020)]
    upright("ast_2", st, X13, X13 + .0025, c, holes=[(y, z, .0053) for y, z in (B1, B2, M_, T_)], r=.005)
    A, B = V((X13, .1640, .4607)), V((X13, .2370, .5222))
    d = (B - A).normalized()
    T.pl("ast_2f", [(0, 0), ((B - A).length, 0), ((B - A).length - .008, .0070), (.008, .0070)], A, d, (1, 0, 0), -.0004, .0018, mat=BLK, asm=c, bevel=.0003)
    for k, (y, z) in enumerate((M_, T_, B1, B2)):
        lib.ring(f"ast_{'77 55'.replace(' ', '')[k]}w{k}", (X13 + .0025, y, z), (X13 + .0040, y, z), .0100, .0053, seg=30, mat="zinc", asm=c)
        T.bolt(f"ast_4{k}", (X13 + .0040, y, z), (1, 0, 0), .015, c, h=.0046, shank=.0046, L=.0085 if k == 0 else .0120)
        if k > 1:
            T.nut(f"ast_6{k}", (X13 - .0030, y, z), (-1, 0, 0), .015, c, h=.0072, bore=.0050)
    # 8 strap, 9 washer, 10 nut, 11A screw, 11B washer
    f = T_asm("ac_strap", "Compressor strap", e, None, (-.4, .5, -1))
    n = V((0, .83, .56)).normalized()
    lo, hi = V(STRAP_LOW), V((2.8705, .3300, zs))
    ex = V((1, 0, 0))
    up = n.cross(ex) * (1 if n.cross(ex).z > 0 else -1)
    G = []
    for q, u, w in ((lo - up * .0120, n, .0065), (lo - up * .0090, n, .0110), (lo + up * .0130, n, .0110), (hi + V((0, .0140, -.0022)), V((0, .10, 1)).normalized(), .0110), (hi + V((0, -.0090, -.0014)), V((0, 0, 1)), .0110), (hi + V((0, -.0120, -.0014)), V((0, 0, 1)), .0065)):
        t = .00125
        G.append([tuple(q + ex * a_ + u * b_) for a_, b_ in ((-w, -t), (w, -t), (w, t), (-w, t))])
    s = lib.loft("asp_8", G, mat=BLK, asm=f)
    T.safe_cut(s, [lib.cyl("cs0", lo - n * .006, lo + n * .006, .0044, seg=18), lib.cyl("cs1", hi - V((0, 0, .008)), hi + V((0, 0, .003)), .0044, seg=18)], keep=.1)
    lib.ring("asp_9", lo + n * .0013, lo + n * .0029, .0085, .0043, seg=26, mat="zinc", asm=f)
    T.nut("asp_10", lo + n * .0029, n, .013, f, h=.0070, bore=.0040)
    T.thread("asp_stud", lo - n * .0060, lo + n * .0125, .0040, f, "zinc", seg=16)
    lib.ring("asp_11b", (hi.x, hi.y, z0), (hi.x, hi.y, z0 + .0016), .0080, .0043, seg=26, mat="zinc", asm=f)
    T.allen("asp_11a", (hi.x, hi.y, z0 + .0016), (0, 0, 1), .0062, f, h=.0060, L=.0180)
    lib.ring("asp_12", (hi.x, hi.y, zs - .0028), (hi.x, hi.y, zs - .0044), .0085, .0043, seg=26, mat="zinc", asm=f)
    T.nut("asp_14", (hi.x, hi.y, zs - .0044), (0, 0, -1), .013, f, h=.0065, bore=.0040)


def build():
    e = root()
    compressor(e)
    clutch(e)
    belt(e)
    brackets(e)
