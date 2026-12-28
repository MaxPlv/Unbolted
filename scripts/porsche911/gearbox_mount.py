"""Porsche 911 SC (1983, USA), gearbox 915/63: starter, transmission carrier with its rubber mounts, nuts of the bell, ground strap.

Catalogue sections 902-05/7-10, 306-00, 302-05/36, 37, 40, 41. Frame: spec.py (engine frame), x', z' from the axis of the differential as in
gearbox_case.py. Carrier: plan measured on the underside of a car on a lift (camera fitted to the joints of the gearbox), arch and rim on
photographs BaT-165 No 291 and 292, shape from figure 306-00. The mounts stand on the threaded tubes of the body [D: factory floor drawing].
"""
import math

import bmesh
import numpy as np
from mathutils import Vector

from carkit import lib
from . import kit as T
from .engine_case import T_asm, gear, root as eroot
from .engine_intake import hull
from .engine_oil_lines import strap
from .gearbox_case import ALU, C, JOINT2, LIFT2, LUGS, NOSE_STUDS, R_BELL, START_STUDS, STARTER, X_START, XB, ZM, Z_NOSE, groot
from .spec import P_GEARBOX_MOUNT, X_DIFF as XD, Z_DIFF as ZD, to_engine, turn

FWD, BACK, DOWN = (-1, 0, 0), (1, 0, 0), (0, 0, -1)
STEEL, DARK, BLACK, GOLD = "steel_brushed", "steel_dark", "black_paint", "zinc_yellow"


# --------------------------------------------------------------------------------------------------- starter 902-05/7
def starter():
    a = T_asm("starter", "Starter motor", groot(), {"Power": "1.5 kW"}, FWD)
    O = C(0, *STARTER)
    turned = lambda n, prof, mat, seg=64, **k: lib.lathe("st_" + n, prof, origin=O, axis=BACK, seg=seg, mat=mat, asm=a, **k)            # noqa: E731
    # drive housing: oval flange, spigot, closed cone with a window for the ring gear, bush at its tip [S 902-05, F: 915 with the starter on]
    ring = [(STARTER[0] + .0495 * math.cos(q), STARTER[1] + .0495 * math.sin(q)) for q in np.linspace(0, 2 * math.pi, 60, endpoint=False)]
    pts = hull(ring + [(p[0] + .0105 * math.cos(q), p[1] + .0105 * math.sin(q)) for p in START_STUDS for q in np.linspace(0, 2 * math.pi, 20, endpoint=False)])
    P = [lib.prism("st0", [(y, ZD + z) for y, z in pts], "YZ", XD + X_START - .0100, XD + X_START - .0001),
         lib.lathe("st1", [(0, .0620), (.0385, .0620), (.0400, .0700), (.0420, .0900), (.0424, .0980), (.0424, .1080), (.0400, .1100), (.0330, .1165), (.0215, .1262), (.0183, .1290), (.0183, .1660), (.0165, .1690), (.0135, .1720), (.0135, .1755), (0, .1755)],
                   origin=O, axis=BACK, seg=64)]
    for k in range(4):                                                                                       # struts between the flange and the motor
        q = math.radians(17 + 90 * k)
        u, v = Vector((0, math.cos(q), math.sin(q))), Vector((0, -math.sin(q), math.cos(q))) * .0028
        o = Vector(O)
        P.append(lib.loft(f"st2{k}", [[tuple(o + Vector((x, 0, 0)) + u * r + v * f) for x, r, f in ((x0, .030, -1), (x0, .030, 1), (x0, r1, 1), (x0, r1, -1))] for x0, r1 in ((.0600, .0410), (.0890, .0470))]))
    # housing of the engaging lever, joins the solenoid to the cone
    sol = Vector((0, math.cos(SOL_Q), math.sin(SOL_Q)))
    side = Vector((0, -sol.z, sol.y))
    o = Vector(O)
    P.append(lib.loft("st3", [[tuple(o + Vector((x, 0, 0)) + sol * p + side * q) for p, q in ((.0200, -w), (h, -w * .8), (h, w * .8), (.0200, w))] for x, h, w in ((.0605, .0930, .0270), (.0700, .0900, .0250), (.0870, .0600, .0200), (.0885, .0450, .0180))]))
    P.append(lib.cyl("st4", tuple(o + Vector((.0450, 0, 0)) + sol * SOL_R), tuple(o + Vector((.0640, 0, 0)) + sol * SOL_R), .0285, seg=44))
    cut = [lib.lathe("stc0", [(0, .0560), (.0350, .0560), (.0360, .0900), (.0360, .1060), (.0300, .1140), (.0155, .1290), (.0155, .1660), (.0065, .1665), (.0065, .1800), (0, .1800)], origin=O, axis=BACK, seg=56),
           lib.lathe("stc1", [(.0800, .1300), (.1416, .1300), (.1416, .1700), (.0800, .1700)], origin=C(0, 0, ZM), axis=BACK, seg=160, closed=True)]
    cut.append(lib.lathe("stcf", [(.0426, .0978), (.1200, .0978), (.1200, .1100), (.0426, .1100)], origin=O, axis=BACK, seg=72, closed=True))                                # machined face
    cut += [lib.cyl(f"stc2{k}", C(.0800, *p), C(.1100, *p), .0052, seg=20) for k, p in enumerate(START_STUDS)]
    cut += [lib.cyl(f"stc3{k}", C(.0600, *p), C(.0879, *p), .0098, seg=24) for k, p in enumerate(START_STUDS)]
    T.cast("st_housing", P, a, "case_alu", voxel=.0013, it=4, cut=cut)
    lib.ring("st_bush", C(.1666, *STARTER), C(.1750, *STARTER), .0066, .0052, seg=28, mat="bronze", asm=a)
    turned("shaft", [(0, .0400), (.0075, .0400), (.0075, .1540), (.0050, .1550), (.0050, .1745), (0, .1750)], STEEL, seg=28)
    gear("st_pinion", C(.1390, *STARTER), BACK, 9, .0115, .0070, .0076, .0145, a, "steel_gear", bore=.0076)
    turned("clutch", [(.0077, .1120), (.0140, .1120), (.0145, .1135), (.0145, .1290), (.0135, .1300), (.0135, .1385), (.0077, .1385)], DARK, seg=44, closed=True)
    # motor: pole ring, seam, end cover with its cap [S, F]
    turned("body", [(0, .0590), (.0400, .0590), (.0405, .0580), (.0405, -.0620), (.0400, -.0628), (.0400, -.0640), (0, -.0640)], "enamel_black")
    turned("seam", [(.0398, -.0641), (.0398, -.0650), (0, -.0650), (0, -.0641)], DARK)
    turned("cover", [(0, -.0652), (.0405, -.0652), (.0405, -.0880), (.0380, -.0945), (.0320, -.0975), (.0180, -.0985), (.0175, -.1060), (.0150, -.1080), (0, -.1080)], "enamel_black")
    for k, q in enumerate((25, 205)):                                                                        # through bolts, screws of the cap
        t = math.radians(q)
        p = (STARTER[0] + .0300 * math.cos(t), STARTER[1] + .0300 * math.sin(t))
        T.bolt(f"st_through{k}", C(-.0974, *p), FWD, .0080, a, h=.0040, washer=.0065)
        p = (STARTER[0] + .0120 * math.cos(t + 1), STARTER[1] + .0120 * math.sin(t + 1))
        lib.sphere(f"st_capscrew{k}", C(-.1078, *p), .0032, seg=18, rings=10, mat="zinc", asm=a)
    for k, q in enumerate((SOL_Q + math.pi / 2, SOL_Q + math.pi, SOL_Q - math.pi / 2)):                      # screws of the poles, slotted and nearly flush
        u = Vector((0, math.cos(q), math.sin(q)))
        v = Vector((0, -u.z, u.y))
        c = o + Vector((-.0080, 0, 0)) + u * .0400
        s = lib.cyl(f"st_pole{k}", tuple(c - u * .0020), tuple(c + u * .0013), .0085, seg=32, edge=.0004, mat="zinc", asm=a)
        T.cut_each(s, [T.pl(f"stps{k}", [(-.0100, -.0010), (.0100, -.0010), (.0100, .0010), (-.0100, .0010)], tuple(c + u * .0004), (.7, *(v * .7)[1:]), (.7, *(-v * .7)[1:]), 0, .0030, n=tuple(u), bevel=0)])
    # solenoid with two screws at the housing, cap with the terminals 30 and field, blade 50
    q = o + sol * SOL_R
    S = lambda x: tuple(q + Vector((x, 0, 0)))                                                               # noqa: E731
    lib.lathe("st_sol", [(0, .0449), (.0265, .0449), (.0270, .0440), (.0270, -.0240), (.0262, -.0250), (0, -.0250)], origin=S(0), axis=BACK, seg=52, mat="enamel_black", asm=a)
    lib.lathe("st_solcap", [(0, -.0251), (.0258, -.0251), (.0258, -.0400), (.0235, -.0440), (0, -.0440)], origin=S(0), axis=BACK, seg=52, mat="plastic_black", asm=a)
    for k, f in enumerate((-1, 1)):
        c = q + side * (.0210 * f) + Vector((.0440, 0, 0)) - sol * .0000
        lib.cyl(f"st_solscrew{k}", tuple(q + side * (.0190 * f) + Vector((-.0452, 0, 0))), tuple(q + side * (.0190 * f) + Vector((-.0438, 0, 0))), .0036, seg=18, mat="zinc", asm=a)
    T30, TF = q + sol * .0115, q - sol * .0115
    for n, p, L in (("30", T30, .0190), ("f", TF, .0165)):
        T.thread("st_term" + n, tuple(p + Vector((-.0440, 0, 0))), tuple(p + Vector((-.0440 - L, 0, 0))), .0039, a, "copper")
        T.nut("st_termlock" + n, tuple(p + Vector((-.0440, 0, 0))), FWD, .0130, a, "copper", h=.0045, bore=.0040)
    T.nut("st_nutf", tuple(TF + Vector((-.0520, 0, 0))), FWD, .0130, a, "zinc", h=.0050, bore=.0040)
    B = tuple(TF + Vector((-.0500, 0, 0)))                                                                   # flat lead from the field terminal into the motor
    E_ = o + sol * .0405 + Vector((-.0740, 0, 0))
    strap("st_lead", [B, tuple(TF + Vector((-.0500, 0, 0)) - sol * .0150), tuple(E_ + sol * .0030 + Vector((.0120, 0, 0))), tuple(E_)], [tuple(side)] * 4, .0100, .0018, "copper", a, up=tuple(sol))
    lib.lathe("st_grommet", [(0, -.0030), (.0085, -.0030), (.0085, .0020), (.0070, .0035), (0, .0035)], origin=tuple(E_), axis=tuple(sol), seg=28, mat="rubber", asm=a)
    T.pl("st_blade50", [(0, -.0032), (.0120, -.0032), (.0140, -.0018), (.0140, .0018), (.0120, .0032), (0, .0032)], tuple(q + side * .0170 + Vector((-.0440, 0, 0))), FWD, tuple(sol), 0, .0008, n=tuple(side), mat="brass", asm=a, bevel=.0001)
    # 10 lock ring, 9 nut, 8 cap: a sleeve over the terminal with a tube for the cable
    b = T_asm("starter_terminal_cap", "Starter terminal cap", a, None, FWD)
    x0 = -.0486
    lib.ring("sp_10", tuple(T30 + Vector((x0, 0, 0))), tuple(T30 + Vector((x0 - .0020, 0, 0))), .0070, .0041, seg=28, mat="zinc", asm=b)
    T.nut("sp_9", tuple(T30 + Vector((x0 - .0020, 0, 0))), FWD, .0130, b, "zinc", h=.0065, bore=.0040)
    up = sol
    c = T30 + Vector((-.0560, 0, 0))
    bodies = [lib.cyl("sp0", tuple(c + Vector((.0110, 0, 0))), tuple(c + Vector((-.0150, 0, 0))), .0112, seg=40),
              lib.cyl("sp1", tuple(c), tuple(c + up * .0400), .0085, seg=36), lib.cyl("sp2", tuple(c + up * .0350), tuple(c + up * .0400), .0108, seg=36)]
    cuts = [lib.cyl("spc0", tuple(c + Vector((.0200, 0, 0))), tuple(c + Vector((-.0132, 0, 0))), .0092, seg=36), lib.cyl("spc1", tuple(c + up * .0010), tuple(c + up * .0500), .0066, seg=32)]
    T.cast("sp_cap8", bodies, b, "rubber", voxel=.0008, it=4, cut=cuts)
    return a


SOL_Q, SOL_R = math.radians(20.0), .0660                                                  # solenoid: direction and distance from the motor [F]


def starter_nuts():
    """306-00/16, 17: spring washers and long round nuts on the two studs of the starter."""
    a = T_asm("starter_nuts", "Starter nuts", groot(), None, FWD)
    for k, p in enumerate(START_STUDS):
        lib.ring(f"sn_16{k}", C(X_START - .0101, *p), C(X_START - .0126, *p), .0088, .0051, seg=32, mat="zinc", asm=a)
        T.nut(f"sn_17h{k}", C(X_START - .0127, *p), FWD, .0150, a, "zinc", h=.0060, bore=.0047)
        lib.lathe(f"sn_17{k}", [(.0047, .0060), (.0074, .0060), (.0074, .0085), (.0066, .0092), (.0066, .0108), (.0074, .0115), (.0074, .0172), (.0068, .0180), (.0047, .0180)], origin=C(X_START - .0127, *p), axis=FWD, seg=36, closed=True, mat="zinc", asm=a)


def bell_nuts():
    """306-00/13-15 on three studs of the crankcase. The fourth ear has no fastener in the catalogue."""
    a = T_asm("bell_nuts", "Gearbox to engine nuts", groot(), {"Nuts": "3 x M10"}, FWD)
    for k, (s, q) in enumerate(LUGS[:3]):
        q = math.radians(q)
        y, z = s * R_BELL * math.cos(q), ZM + R_BELL * math.sin(q)
        x = .1540
        w = 0
        if k:                                                                                              # Schnorr washer at the two lower ones
            lib.lathe(f"bn_13{k}", [(.0052, 0), (.0088, 0), (.0088, .0010), (.0052, .0014)], origin=C(x - .0021, y, z), axis=FWD, seg=32, closed=True, mat=DARK, asm=a)
            w = .0014
        lib.ring(f"bn_14{k}", C(x - .0001, y, z), C(x - .0021, y, z), .0104, .0053, seg=36, mat=GOLD, asm=a)
        T.nut(f"bn_15{k}", C(x - .0021 - w, y, z), FWD, .0170, a, GOLD, h=.0080, bore=.0049)


# --------------------------------------------------------------------------------------------------- carrier 306-00
UP = Vector(turn((0, 0, 1), back=True))                                                   # vertical of the car, seen from the gearbox
P_E = lambda s: Vector(to_engine((P_GEARBOX_MOUNT[0], s * P_GEARBOX_MOUNT[1], P_GEARBOX_MOUNT[2])))                                      # noqa: E731
F_TOP = .0378                                                                             # top of the mount's flange below the body
T_SHEET, RIM = .0030, .0190
YM = P_GEARBOX_MOUNT[1]
O_F = P_E(1) - UP * F_TOP
XM, Z_END = O_F.x - XD, O_F.z - ZD                                                        # middle of the mount and top of its flange in x', z'


def carrier():
    a = T_asm("gearbox_carrier", "Transmission carrier", groot(), None, DOWN)
    st = lambda v, p, q: (lambda t: t * t * (3 - 2 * t))(min(1.0, max(0.0, (v - p) / (q - p))))                                          # noqa: E731
    # plan [F]: 128 mm wide in the middle, 155 over the mounts, 490 long
    ramp = lambda v: 0.0 if v < .0810 else 1.0 if v > .1490 else (lambda u, c: u * u / (2 * c * (1 - c)) if u < c else 1 - (1 - u) ** 2 / (2 * c * (1 - c)) if u > 1 - c else (u - c / 2) / (1 - c))((v - .0810) / .0680, .15)      # flat, arm, seat of the mount
    half = [(.0605, 0), (.0605, .0700), (.0615, .0950), (.0665, .1300), (.0720, .1600), (.0725, .1850), (.0690, .2080), (.0590, .2240), (.0420, .2350), (.0200, .2396), (0, .2400)]
    cx = lambda y: -.4115 + (XM + .4115) * st(abs(y), .070, .160)                                                                        # noqa: E731
    q = T.smooth_path([(p[0], p[1], 0) for p in half], 6)
    right = [(x, y) for x, y, _ in q]
    out = [(x, y) for x, y in right] + [(-x, y) for x, y in reversed(right[:-1])]                                                        # y >= 0, from the rear edge round to the front
    out += [(-x, -y) for x, y in right[1:]] + [(x, -y) for x, y in reversed(right[1:-1])]
    P2 = np.array(out)
    n = len(P2)
    d = np.roll(P2, -1, 0) - np.roll(P2, 1, 0)
    N = np.stack([d[:, 1], -d[:, 0]], 1)
    N /= np.linalg.norm(N, axis=1, keepdims=True)
    if (N * P2).sum() < 0:
        N = -N

    def height(x, y):
        h = Z_NOSE - T_SHEET + (Z_END + T_SHEET / 2 - Z_NOSE + T_SHEET / 2) * ramp(abs(y))        # underside of the sheet: from the rails to the flange of the mount
        flat = st(-abs(y - .0100), -.0770, -.0720) * st(-abs(x + .4145), -.0540, -.0500)                      # sunk field round the studs: the sheet round it stays 2 mm lower
        h -= .0020 * (1 - flat) * (1 - st(abs(y), .0810, .1200))
        dent = st(-abs(y + .0300), -.0300, -.0200) * st(x, -.3750, -.3600)                                     # notch in the rear edge [S]
        return h - .0070 * dent

    # rings from the lip through the wall and the bend to the middle: (offset outwards, drop)
    r = .0070
    prof = [(.0055, RIM), (.0035, RIM), (.0018, RIM - .0006), (.0006, RIM - .0022)] + [(0 - .0018 * k / 4, RIM - .0040 - (RIM - .0040 - r) * k / 4) for k in range(1, 5)]
    prof += [(-.0018 - r * (1 - math.cos(t)), r - r * math.sin(t)) for t in np.linspace(.2, math.pi / 2, 7)]
    rings = []
    for off, dz in prof:
        Q = P2 + N * off
        rings.append([(cx(y) + x, y, height(cx(y) + x, y) - dz) for x, y in Q])
    inner = P2 - N * (.0018 + r)
    core = np.stack([np.zeros(n), np.clip(inner[:, 1], -.1880, .1880)], 1)
    for f in np.linspace(0, 1, 30)[1:-1]:
        Q = inner * (1 - f) + core * f
        rings.append([(cx(y) + x, y, height(cx(y) + x, y)) for x, y in Q])
    G = np.array(rings)
    # solid of constant thickness: normals from the grid, closed round
    bm = bmesh.new()
    du = np.gradient(G, axis=0)
    dv = np.roll(G, -1, 1) - np.roll(G, 1, 1)
    M = np.cross(du, dv)
    M /= np.linalg.norm(M, axis=2, keepdims=True) + 1e-12
    if M[-3, :, 2].sum() < 0:
        M = -M
    for k in range(1, len(prof)):
        if (M[k] * M[k - 1]).sum() < 0:
            M[k] = -M[k]
    A = [[bm.verts.new(C(*p)) for p in row] for row in G]
    B = [[bm.verts.new(C(*p)) for p in row] for row in G + M * T_SHEET]
    m = len(G)
    for i in range(m - 1):
        for j in range(n):
            j1 = (j + 1) % n
            bm.faces.new((A[i][j], A[i][j1], A[i + 1][j1], A[i + 1][j]))
            bm.faces.new((B[i][j], B[i + 1][j], B[i + 1][j1], B[i][j1]))
    for j in range(n):
        j1 = (j + 1) % n
        bm.faces.new((A[0][j], B[0][j], B[0][j1], A[0][j1]))
    for L, w in ((A, 1), (B, -1)):                                                         # the innermost ring is a thin slit along the middle line: two halves joined by quads
        row = L[-1]
        k = n // 4
        for j in range(1, n // 2):
            a0, a1, b0, b1 = row[(k - j) % n], row[(k - j + 1) % n], row[(k + j) % n], row[(k + j - 1) % n]
            f = (a0, a1, b1, b0)
            if len(set(f)) >= 3:
                f = tuple(dict.fromkeys(f))
                try:
                    bm.faces.new(f)
                except ValueError:
                    pass
        j = n // 2
        f = tuple(dict.fromkeys((row[(k - j) % n], row[(k - j + 1) % n], row[(k + j - 1) % n])))
        if len(f) >= 3:
            try:
                bm.faces.new(f)
            except ValueError:
                pass
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    ob = lib.obj_from_bm("cr_1", bm, mat=BLACK, asm=a, smooth=50)
    cut = [lib.cyl(f"crc{k}", C(x, y, -.1700), C(x, y, -.1000), .0044, seg=20) for k, (x, y) in enumerate(NOSE_STUDS)]
    for s in (-1, 1):
        cut.append(lib.cyl(f"crh{s}", C(XM, s * YM, Z_END - .0060), C(XM, s * YM, Z_END + .0100), .0335, seg=56))
        cut += [lib.cyl(f"crb{s}{q}", C(XM + q * .0465, s * YM, Z_END - .0060), C(XM + q * .0465, s * YM, Z_END + .0100), .0045, seg=20) for q in (-1, 1)]
    T.safe_cut(ob, cut)
    b = T_asm("carrier_nuts", "Carrier nuts", a, {"Nuts": "4 x M8"}, DOWN)
    for k, (x, y) in enumerate(NOSE_STUDS):                                                 # 3 washers, 4 lock nuts
        T.nut(f"cn_4{k}", C(x, y, Z_NOSE - T_SHEET), DOWN, .0130, b, GOLD, h=.0080, bore=.0039, washer=.0076, nyloc=True)
    return a


def mounts(ca):
    """306-00/5-11: rubber mounts under the ends of the carrier, seats, bolts into the threaded tubes of the body."""
    for s, sd in ((-1, "L"), (1, "R")):
        m = T_asm(f"gearbox_mount_{sd}", f"Gearbox mount, {'left' if s < 0 else 'right'}", ca, {"Bolt": "M12"}, DOWN)
        P = P_E(s)
        at = lambda t: tuple(P - UP * t)                                                   # noqa: E731  depth below the body along the car's vertical
        for k, t in enumerate((.0002, .0484)):                                              # 6 seats, dished towards the rubber
            prof = [(.0064, 0), (.0275, 0), (.0296, .0010), (.0300, .0026), (.0285, .0028), (.0270, .0022), (.0064, .0022)] if k else [(.0064, .0026), (.0275, .0026), (.0296, .0016), (.0300, 0), (.0285, -.0002), (.0270, .0004), (.0064, .0004)]
            lib.lathe(f"gm_seat{k}_{sd}", prof, origin=at(t), axis=tuple(-UP), seg=52, closed=True, mat=GOLD, asm=m)
        lib.ring(f"gm_core_{sd}", at(.0030), at(.0482), .0110, .0063, seg=36, mat=STEEL, asm=m)
        prof = [(.0111, .0032), (.0180, .0032), (.0200, .0060), (.0205, .0120), (.0225, .0180), (.0280, .0240), (.0300, .0300), (.0310, F_TOP - .0002), (.0385, F_TOP + .0002), (.0385, F_TOP + .0036), (.0300, F_TOP + .0040), (.0270, .0460), (.0240, .0480), (.0111, .0480)]
        ob = lib.lathe(f"gm_rubber_{sd}", prof, origin=at(0), axis=tuple(-UP), seg=60, closed=True, mat="rubber", asm=m)
        for v in ob.data.vertices:                                                          # the flange sits square to the leaning gearbox, the rubber gives
            q = Vector(v.co) - P
            t = -q.dot(UP)
            if q.length and (q + UP * t).length > .0150:
                w = 1.0 if abs(t - F_TOP - .0018) < .0022 else .5 if t < F_TOP else .3
                v.co = Vector(v.co) + Vector((0, 0, 1)) * (-(q + UP * t).x * UP.x / UP.z * -1 * w)
        O = Vector(C(XM, s * YM, Z_END))
        fl = hull([(.0415 * math.cos(t), .0415 * math.sin(t)) for t in np.linspace(0, 2 * math.pi, 48, endpoint=False)] + [(q * .0460 + .0115 * math.cos(t), .0115 * math.sin(t)) for q in (-1, 1) for t in np.linspace(0, 2 * math.pi, 24, endpoint=False)])
        T.pl(f"gm_flange_{sd}", fl, tuple(O), (1, 0, 0), (0, 1, 0), -.0030, 0, holes=[(-.0465, 0, .0045), (.0465, 0, .0045), lib.circle2d(0, 0, .0290, 44)], mat=GOLD, asm=m)
        for q in (-1, 1):                                                                   # 9 M8x16 from above, 10 + 11 from below
            T.bolt(f"gm_9_{sd}{q}", tuple(O + Vector((q * .0465, 0, T_SHEET))), (0, 0, 1), .0130, m, GOLD, h=.0055, shank=.0039, L=.0170)
            lib.ring(f"gm_10_{sd}{q}", tuple(O + Vector((q * .0465, 0, -.0031))), tuple(O + Vector((q * .0465, 0, -.0051))), .0070, .0041, seg=28, mat=GOLD, asm=m)
            T.nut(f"gm_11_{sd}{q}", tuple(O + Vector((q * .0465, 0, -.0052))), DOWN, .0130, m, GOLD, h=.0065, bore=.0039)
        lib.ring(f"gm_7_{sd}", at(.0507), at(.0532), .0100, .0063, seg=32, mat=GOLD, asm=m)                    # 7, 8
        T.bolt(f"gm_8_{sd}", at(.0533), tuple(-UP), .0190, m, GOLD, h=.0080, shank=.0060, L=.1050)


# --------------------------------------------------------------------------------------------------- 302-05/36, 37, 40, 41
def small():
    g = groot()
    a = T_asm("ground_strap", "Gearbox ground strap", g, None, (0, 0, 1))
    y, z = JOINT2[0]
    n0 = Vector(C(-.3470, y, z))
    lib.ring("gs_410", tuple(n0 + Vector((-.0001, 0, 0))), tuple(n0 + Vector((-.0016, 0, 0))), .0092, .0042, seg=32, mat="zinc", asm=a)
    top = Vector(to_engine((1.7480, .0400, .4160)))                                         # front slope of the hump in the floor [E]
    sl = Vector(turn((.916, 0, .402), back=True)).normalized()
    nd = Vector((sl.z, 0, -sl.x)).normalized()                                              # away from the floor
    c0, c1 = n0 + Vector((-.0033, 0, 0)), top + nd * .0050
    G = [c0 + Vector((0, 0, .0110)), c0, c0 + Vector((0, 0, -.0100))]
    G += [Vector(to_engine((x, y + (.0400 - y) * k, z))) for x, z, k in ((1.8820, .4200, .1), (1.8660, .4180, .2), (1.8450, .4190, .4), (1.8290, .4170, .5), (1.8175, .4070, .65), (1.8130, .3910, .75), (1.8030, .3775, .85), (1.7900, .3800, .95), (1.7830, .3960, 1), (1.7770, .4120, 1))]
    G += [c1 + sl * .0200 + nd * .0005, c1 + sl * .0100, c1, c1 - sl * .0110]
    W = [(0, 1, 0)] * len(G)
    b = strap("gs_40", [tuple(p) for p in G], W, .0180, .0018, "braid", a, up=(-1, 0, .2))
    T.cut_each(b, [lib.cyl("gsc0", tuple(c0 + Vector((-.0060, 0, 0))), tuple(c0 + Vector((.0060, 0, 0))), .0043, seg=20), lib.cyl("gsc1", tuple(c1 - nd * .0060), tuple(c1 + nd * .0060), .0043, seg=20)])
    T.bolt("gs_bolt", tuple(c1 + nd * .0020), tuple(nd), .0130, a, "zinc", h=.0055, washer=.0098, shank=.0039, L=.0130)
    lib.ring("gs_411", tuple(c1 - nd * .0045), tuple(c1 - nd * .0004), .0098, .0042, seg=32, mat="zinc", asm=a)
    # 37 clip for the cable of the switch, 36 angle bracket: under the nuts of the joint [E]
    b = T_asm("cover_brackets", "Cable clip and bracket", g, None, (0, -1, 0))
    for nm, k, t, w, L, sg in (("cb_37", 3, .0015, .0140, .0190, -1), ("cb_36", 4, .0020, .0170, .0260, -1)):
        y, z = JOINT2[k]
        O = Vector(C(-.3470, y, z))
        tab = hull([(.0088 * math.cos(q), .0088 * math.sin(q)) for q in np.linspace(0, 2 * math.pi, 40, endpoint=False)] + [(-.0165, -w / 2), (-.0165, w / 2)])
        T.pl(nm + "a", tab, tuple(O), (0, 1, 0), (0, 0, 1), .0001, t - .0001, holes=[(0, 0, .0042)], n=FWD, mat=GOLD, asm=b, bevel=.0002)
        T.pl(nm + "b", lib.fillet2d([(0, -w / 2, .0002), (L, -w / 2, .003 if k == 4 else .0002), (L, w / 2, .003 if k == 4 else .0002), (0, w / 2, .0002)], .003, 4), tuple(O + Vector((-.0001, -.0165, 0))), FWD, (0, 0, 1), 0, t, holes=[(L * .60, 0, .0034)] if k == 4 else [], n=(0, 1, 0), mat=GOLD, asm=b, bevel=.0002)
        if k == 3:                                                                          # the clip is bent into a Z
            T.pl(nm + "c", lib.fillet2d([(0, -w / 2, .0002), (-.0150, -w / 2, .004), (-.0150, w / 2, .004), (0, w / 2, .0002)], .004, 4), tuple(O + Vector((-L, -.0165, 0))), (0, 1, 0), (0, 0, 1), 0, t, holes=[(-.0075, 0, .0034)], n=BACK, mat=GOLD, asm=b, bevel=.0002)


def build():
    starter()
    starter_nuts()
    bell_nuts()
    c = carrier()
    mounts(c)
    small()
