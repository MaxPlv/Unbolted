"""Porsche 911 SC (1983, USA), gearbox 915/63: clutch, release bearing, fork, levers under the bell.

Catalogue sections 301-00 and 301-05. Frame: spec.py (engine frame), x', z' from the axis of the differential as in gearbox_case.py.
Depths along the crank follow from the screws [K: nine M8x42]: 2 mm lock ring, 12 mm starter ring, flange of the pressure plate, 12.5 mm flywheel.
Levers under the bell: two photographs from below (a 1982 gearbox and our car), solved together, +-10 mm; shapes from figure 301-05.
"""
import math

import numpy as np
from mathutils import Vector

from carkit import lib
from . import kit as T
from .engine_case import T_asm, gear, root as eroot
from .engine_intake import hull, pull_spring
from .gearbox_case import A_SIDE, BAR, C, FORK, LIFT, PLATE25, R_SIDE, ZM, groot

STEEL, RAW, DARK, ZN = "steel_brushed", "steel_forged", "steel_dark", "zinc_yellow"
FWD, BACK = (-1, 0, 0), (1, 0, 0)
XFW = .1820                                                                              # face of the flywheel
XFL = XFW - .0153                                                                        # face of the pressure plate's flange
XRG = XFL - .0120                                                                        # front of the starter ring
R_SCREW = .1240
XB0 = .1192                                                                              # groove of the release bearing
FX, FY = FORK
PIN = (.1285, -.0950)                                                                    # eye of the release lever: x', y [F]
PIN22 = (.1171, -.0778)                                                                  # pin of bracket 22 [F]
CS = (.0980, -.1050)                                                                     # middle of the helper spring [F]
SCREW16 = (.0040, -.1180)                                                                # adjusting screw: y, z' [F]
CABLE = ((-.0325, -.0710, -.1355), (.1245, -.0690, -.1235))                              # clutch cable: abutment, hook of the lever [F]

yz = lambda r, q: (r * math.cos(q), ZM + r * math.sin(q))                                # noqa: E731
QS = [2 * math.pi * k / 9 + .17 for k in range(9)]                                       # nine screws, as the threads of the flywheel
QG = [.17 + math.radians(20 + 120 * m) for m in range(3)]                                # three groups of leaf springs, between the screws


def turned(name, prof, asm, mat, closed=True, seg=96, smooth=35):
    """Turned part round the main shaft: profile (r, x')."""
    return lib.lathe(name, prof, origin=C(0, 0, ZM), axis=BACK, seg=seg, closed=closed, mat=mat, asm=asm, smooth=smooth)


def disc():
    a = T_asm("clutch_disc", "Clutch disc", eroot(), {"Diameter": "225 mm"}, FWD)
    # facings 225/150 with sixteen sunk rivets in pairs
    for k, (x0, x1) in enumerate(((.1784, .1818), (.1729, .1763))):
        f = turned(f"cd_face{k}", [(.0750, x0), (.1121, x0), (.1125, x0 + .0004), (.1125, x1 - .0004), (.1121, x1), (.0750, x1)], a, "friction")
        out = x0 if k else x1
        cut = []
        for i in range(8):
            for j, (r, dq) in enumerate(((.1010, -.075), (.0860, .075))):
                y, z = yz(r, 2 * math.pi * i / 8 + dq)
                cut.append(lib.cyl(f"cdc{k}{i}{j}", C(out - .0015, y, z), C(out + .0015, y, z), .0052, seg=20))
        T.cut_each(f, cut)
    turned("cd_carrier", [(.0600, .1766), (.1110, .1766), (.1110, .1781), (.0600, .1781)], a, STEEL)
    for i in range(8):
        for j, (r, dq) in enumerate(((.1010, -.075), (.0860, .075))):
            y, z = yz(r, 2 * math.pi * i / 8 + dq)
            lib.cyl(f"cd_rivet{i}{j}", C(.1746, y, z), C(.1801, y, z), .0030, seg=16, mat="brass", asm=a)
            for x in (.1746, .1801):
                lib.ring(f"cd_rivet_head{i}{j}_{int(x * 1e4)}", C(x - .0002, y, z), C(x + .0002, y, z), .0046, .0012, seg=16, mat="brass", asm=a)
    # torsion damper: two plates, hub, four springs in their windows
    win = [math.radians(45 + 90 * k + 12) for k in range(4)]
    for n, x0, t, ri in (("cd_plate0", .1690, .0018, .0205), ("cd_plate1", .1797, .0014, .0405)):
        p = turned(n, [(ri, x0), (.0695, x0), (.0705, x0 + .0006), (.0705, x0 + t), (ri, x0 + t)], a, STEEL)
        cut = []
        for k, q in enumerate(win):
            c, u, v = Vector(C(x0, *yz(.0525, q))), Vector((0, math.cos(q), math.sin(q))), Vector((0, -math.sin(q), math.cos(q)))
            P = lib.rect2d(-.0085, .0085, -.0165, .0165, .0025, 4)
            cut.append(T.pl(f"cdw{k}", P, c, u, v, -.004, .006, n=BACK, bevel=0))
        T.cut_each(p, cut)
        for k, q in enumerate(win):                                                      # bent lips over the springs
            for s in (-1, 1):
                r = .0525 + s * .0082
                Q = np.linspace(q - .28, q + .28, 9)
                d = -1 if n.endswith("0") else 1
                x1 = x0 if d < 0 else x0 + t
                lib.loft(f"{n}_lip{k}{s}", [[C(x, *yz(rr, w)) for rr, x in ((r, x1 - d * .0010), (r + s * .0012, x1 - d * .0010), (r - s * .0022, x1 + d * (.0030 if d < 0 else .0012)), (r - s * .0032, x1 + d * (.0026 if d < 0 else .0009)))] for w in Q], mat=STEEL, asm=a, smooth=40)
    for k, q in enumerate(win):
        c, v = Vector(C(.1747, *yz(.0525, q))), Vector((0, -math.sin(q), math.cos(q)))
        lib.spring(f"cd_spring{k}", tuple(c - v * .0158), .0052, .0016, .0316, 7, axis=tuple(v), mat=DARK, asm=a)
    for k in range(4):
        y, z = yz(.0570, win[k] + math.pi / 4)
        lib.cyl(f"cd_stop{k}", C(.1676, y, z), C(.1812, y, z), .0040, seg=20, edge=.0006, mat=STEEL, asm=a)
        y, z = yz(.0360, win[k] + math.pi / 4)
        lib.cyl(f"cd_pin{k}", C(.1678, y, z), C(.1790, y, z), .0028, seg=16, edge=.0004, mat=STEEL, asm=a)
    u, v, w = T.basis(Vector(FWD))
    n = 80
    ins = [(.0118 if i % 4 in (0, 1) else .0106) for i in range(n)]
    at = lambda r, i, x: tuple(Vector(C(x, 0, ZM)) + (u * math.cos(2 * math.pi * i / n) + v * math.sin(2 * math.pi * i / n)) * r)      # noqa: E731
    secs = [[at(ins[i] if r is None else r, i, x) for i in range(n)] for r, x in ((None, .1505), (.0172, .1505), (.0182, .1515), (.0182, .1735), (.0400, .1738), (.0400, .1762), (.0190, .1765), (.0190, .1785), (.0180, .1793), (None, .1793))]
    lib.loft("cd_hub", secs + [secs[0]], cap=False, mat=RAW, asm=a, smooth=30)


def pressure_plate():
    a = T_asm("pressure_plate", "Pressure plate", eroot(), {"Diameter": "267 mm", "Type": "pull-release diaphragm spring"}, FWD)
    c = turned("pp_cover", [(.1138, XFW), (.1330, XFW), (.1335, XFW - .0005), (.1335, XFL + .0005), (.1330, XFL), (.1156, XFL), (.1148, XFL - .0008), (.1148, .1425), (.1138, .1388), (.1115, .1369), (.1085, .1362), (.0985, .1362), (.0968, .1368), (.0962, .1380), (.0962, .1398), (.0975, .1412), (.1095, .1425),
                            (.1095, .1700), (.1138, .1704)], a, "cast_iron", seg=144)
    cut = [lib.cyl(f"ppc{k}", C(XFL - .004, *yz(R_SCREW, q)), C(XFW + .004, *yz(R_SCREW, q)), .0044, seg=20) for k, q in enumerate(QS)]
    for m, g in enumerate(QG):
        for s in (-1, 1):                                                                # way for the riveting tool, down the drum
            cut.append(lib.cyl(f"ppr{m}{s}", C(.1300, *yz(.1192, g + s * .155)), C(XFL + .0032, *yz(.1192, g + s * .155)), .0058, seg=28))
        cut.append(T.pl(f"ppf{m}", [(-.0004, -.0160), (.0080, -.0160), (.0080, .0160), (-.0004, .0160)], C(XFL, *yz(.1318, g)), (0, math.cos(g), math.sin(g)), (0, -math.sin(g), math.cos(g)), -.004, .0070, n=BACK, bevel=0))
    T.cut_each(c, cut)
    for m, g in enumerate(QG):
        for s in (-1, 1):
            y, z = yz(.1192, g + s * .155)
            lib.ring(f"pp_rivet{m}{'ab'[s > 0]}", C(XFL + .0032, y, z), C(XFL + .0014, y, z), .0045, .0020, seg=20, mat=STEEL, asm=a)
    # iron ring that presses the disc, with the ridge for the spring
    turned("pp_iron", [(.0735, .1727), (.1120, .1727), (.1124, .1723), (.1124, .1709), (.1085, .1706), (.1078, .1570), (.1025, .1552), (.1003, .1470), (.0987, .1470), (.0965, .1552), (.0780, .1580), (.0735, .1610)], a, "cast_iron")
    lib.ring("pp_iron_face", C(.1727, 0, ZM), C(.17285, 0, ZM), .1120, .0750, seg=96, mat="disc_face", asm=a)
    # diaphragm spring: 21 fingers [S]
    f = lambda r: .1396 + (.1432 - .1396) * (r - .0260) / (.1082 - .0260)                # noqa: E731
    rr = (.0260, .0450, .0700, .0900, .1082)
    d = turned("pp_spring", [(r, f(r)) for r in rr] + [(r, f(r) + .0025) for r in rr[::-1]], a, DARK, seg=126)
    cut = []
    for k in range(21):
        q = 2 * math.pi * (k + .5) / 21
        cut.append(T.pl(f"pps{k}", [(.0200, -.0009), (.0700, -.0009), (.0700, .0009), (.0200, .0009)], C(.1330, 0, ZM), (0, math.cos(q), math.sin(q)), (0, -math.sin(q), math.cos(q)), 0, .0200, n=BACK, bevel=0))
        cut.append(lib.cyl(f"ppo{k}", C(.1330, *yz(.0705, q)), C(.1530, *yz(.0705, q)), .0044, seg=24))
    T.cut_each(d, cut)


def starter_ring():
    a = T_asm("starter_ring", "Starter ring gear", eroot(), {"Teeth": "130"}, FWD)
    g = gear("sr_ring", C(XRG, 0, ZM), BACK, 130, .1397, .1352, 0, .0120, a, "steel_gear", bore=.1153)
    T.cut_each(g, [lib.cyl(f"srg{k}", C(XRG - .004, *yz(R_SCREW, q)), C(XFL + .004, *yz(R_SCREW, q)), .0043, seg=20) for k, q in enumerate(QS)])
    b = T_asm("clutch_screws", "Clutch screws", a, {"Size": "M8 x 42"}, FWD)
    for k, q in enumerate(QS):
        p = Vector(C(XRG, *yz(R_SCREW, q)))
        lib.ring(f"cs_lock{k}", p, p + Vector((-.0020, 0, 0)), .0067, .0041, seg=24, mat=DARK, asm=b)
        T.allen(f"cs_screw{k}", p + Vector((-.0020, 0, 0)), FWD, .0064, b, mat=DARK, h=.0080, L=.0420)


def bearing():
    a = T_asm("release_bearing", "Clutch release bearing", eroot(), {"Works": "pulls the spring towards the gearbox"}, FWD)
    x = XB0
    turned("rb_shell", [(.0265, x - .0068), (.0317, x - .0068), (.0322, x - .0063), (.0322, x - .0045), (.0317, x - .0040), (.0283, x - .0040), (.0283, x + .0040), (.0320, x + .0040), (.0326, x + .0046), (.0326, x + .0136), (.0314, x + .0148), (.0265, x + .0148)], a, STEEL, seg=72)
    turned("rb_inner", [(.0202, x - .0078), (.0258, x - .0078), (.0258, x + .0152), (.0290, x + .0156), (.0290, x + .0190), (.0280, x + .0199), (.0249, x + .0200), (.0249, .1423), (.0238, .1423), (.0238, .1442), (.0249, .1442), (.0249, .1466), (.0240, .1474), (.0202, .1474)], a, DARK, seg=72)
    g = np.linspace(.35, 2 * math.pi - .35, 60)
    lib.loft("rb_ring9a", [[C(xx, *yz(r, q + math.pi / 2)) for r, xx in ((.0239, .1425), (.0282, .1425), (.0282, .1440), (.0239, .1440))] for q in g], mat=STEEL, asm=a, smooth=35)


def cross_screw(name, p, d, r, h, asm, mat, L=0.0):
    """Oval head with a cross recess."""
    p, d = Vector(p), Vector(d).normalized()
    u, v, _ = T.basis(d)
    ob = lib.lathe(name, [(0, 0), (r, 0), (r, h * .35), (r * .8, h * .75), (r * .4, h * .96), (0, h)], origin=tuple(p), axis=tuple(d), seg=32, mat=mat, asm=asm, smooth=50)
    T.cut_each(ob, [T.pl(name + f"c{k}", lib.rect2d(-r * .62, r * .62, -r * .13, r * .13, 0, 1), tuple(p + d * h * .30), e, d.cross(e), 0, h, n=d, bevel=0) for k, e in enumerate((u, v))])
    if L:
        lib.cyl(name + "_shank", tuple(p - d * L), tuple(p + d * h * .2), r * .52, seg=16, mat=mat, asm=asm)


def guide_tube():
    a = T_asm("guide_tube", "Guide tube of the release bearing", groot(), None, BACK)
    P = hull([(.0238 * math.cos(q), .0238 * math.sin(q)) for q in np.linspace(0, 2 * math.pi, 48, endpoint=False)] + [(s * .0310 + .0072 * math.cos(q), .0072 * math.sin(q)) for s in (-1, 1) for q in np.linspace(0, 2 * math.pi, 24, endpoint=False)])
    T.pl("gt_flange", P, C(.1046, 0, ZM), (0, 1, 0), (0, 0, 1), 0, .0026, holes=[(0, 0, .0185), (-.0310, 0, .0032), (.0310, 0, .0032)], n=BACK, mat=ZN, asm=a, bevel=.0004)
    t = turned("gt_tube", [(.0181, .1022), (.0199, .1022), (.0199, .1300), (.0181, .1300)], a, STEEL, seg=72)
    T.cut_each(t, [lib.cyl("gtc", C(.1190, 0, ZM - .03), C(.1190, 0, ZM + .03), .0028, seg=20)])
    lib.lathe("gt_oring", [(.0209 + .0007 * math.cos(q), .0007 * math.sin(q)) for q in np.linspace(0, 2 * math.pi, 10, endpoint=False)], origin=C(.1036, 0, ZM), axis=BACK, seg=56, closed=True, mat="rubber", asm=a, smooth=80)      # 10A
    for k, s in enumerate((-1, 1)):
        cross_screw(f"gt_screw{k}", C(.1072, s * .0310, ZM), BACK, .0056, .0030, a, ZN, L=.0130)


def fork():
    a = T_asm("release_fork", "Clutch release fork", groot(), None, BACK)
    P = [lib.cyl("rfb", C(FX, FY, ZM - .0258), C(FX, FY, ZM + .0258), .0148, seg=40)]
    R = .0395
    for s in (-1, 1):
        st = [(C(FX + .0010, FY - .0060, ZM + s * .0150), .0050, .0085), (C(FX + .0022, FY - .0160, ZM + s * .0165), .0045, .0070)]
        for q in (34, 52, 70, 86):
            t = math.radians(q)
            st.append((C(XB0 - .0008, R * math.cos(t), ZM + s * R * math.sin(t)), .0040, .0052 - .0010 * (q - 34) / 52))
        P.append(T.spine(f"rfp{s}", st, up=(0, .5, s)))
        e = ZM + s * .0395
        P.append(lib.box(f"rfc{s}", FX * 0 + C(XB0 - .0034, 0, 0)[0], C(XB0 + .0034, 0, 0)[0], -.0050, .0062, min(C(0, 0, ZM + s * .0290)[2], C(0, 0, e)[2]), max(C(0, 0, ZM + s * .0290)[2], C(0, 0, e)[2])))
    T.cast("rf_fork", P, a, RAW, voxel=.0013, it=4, cut=[lib.cyl("rfcut", C(FX, FY, ZM - .05), C(FX, FY, ZM + .05), .00925, seg=40), lib.cyl("rfcut3", C(FX - .03, FY, ZM + .0140), C(FX + .03, FY, ZM + .0140), .0030, seg=16)])
    lib.ring("rf_pin3", C(FX - .0142, FY, ZM + .0140), C(FX + .0142, FY, ZM + .0140), .0029, .0017, seg=16, mat=STEEL, asm=a)
    # 2 vertical shaft, 4 seals, 8 circlip; 302-00/8 pipe round it
    b = T_asm("release_shaft", "Shaft of the release fork", groot(), None, (0, 0, -1))
    z0 = -.1286
    o = C(FX, FY, z0)
    prof = [(0, .0040), (.0022, .0040), (.0030, .0008), (.0036, 0), (.0080, 0), (.0089, .0010), (.0089, .0026), (.0083, .0027), (.0083, .0041), (.0088, .0042), (.0088, .0180), (.0098, .0184), (.0098, .0400), (.0091, .0410), (.0091, .0480), (.0098, .0490), (.0098, .0700), (.0089, .0720), (.0089, .1590),
            (.0082, .1600), (.0082, .1620), (.0089, .1630), (.0089, .2500), (.0080, .2512), (0, .2512)]
    sh = lib.lathe("rs_shaft", prof, origin=o, axis=(0, 0, 1), seg=40, mat=STEEL, asm=b, smooth=35)
    T.cut_each(sh, [lib.cyl("rsc", C(FX - .03, FY, ZM + .0140), C(FX + .03, FY, ZM + .0140), .0030, seg=16)])
    T.splined("rs_teeth", C(FX, FY, z0 + .0050), C(FX, FY, z0 + .0170), .0091, 28, b, RAW, .0008)
    T.splined("rs_teeth2", C(FX, FY, ZM - .0250), C(FX, FY, ZM + .0090), .00915, 28, b, RAW, .0008)
    lib.ring("rs_pipe8", C(FX, FY, ZM - .0535), C(FX, FY, -.0800), .0130, .0112, seg=40, mat="black_paint", asm=b)
    for k in range(3):                                                                   # 4
        z = (-.0801, -.0831, .0128)[k]
        lib.lathe(f"rs_seal{k}", [(.0099 if k < 2 else .0091, 0), (.0128, 0), (.0134, .0006), (.0134, .0022), (.0128, .0028), (.0099 if k < 2 else .0091, .0028)] if k < 2 else [(.0091, 0), (.0101, 0), (.0101, .0022), (.0091, .0022)], origin=C(FX, FY, z), axis=(0, 0, -1), seg=40, closed=True, mat="rubber", asm=b)
    T.clip_ring("rs_clip8", C(FX, FY, z0 + .0034), (0, 0, 1), .0094, b, DARK, .0007)


def change_lever():
    a = T_asm("change_lever", "Change lever", groot(), None, (0, 0, -1))
    P = [lib.cyl("clb", C(FX, FY, -.1240), C(FX, FY, -.1114), .0142, seg=40),
         T.spine("cla", [(C(FX - .0010, FY - .0080, -.1178), .0080, .0055), (C(.1070, .0350, -.1178), .0056, .0048), (C(.1010, .0140, -.1180), .0046, .0048), (C(.0985, .0060, -.1180), .0050, .0056)]),
         lib.box("clt", C(.0930, 0, 0)[0], C(.1042, 0, 0)[0], -.0010, .0110, C(0, 0, -.1246)[2], C(0, 0, -.1114)[2])]
    T.cast("cl_lever", P, a, RAW, voxel=.0011, it=3, cut=[lib.cyl("clc", C(FX, FY, -.14), C(FX, FY, -.10), .0092, seg=40), lib.cyl("clh", C(.0994, .0190, -.14), C(.0994, .0190, -.10), .0017, seg=14)])


def release_lever():
    a = T_asm("release_lever", "Clutch release lever", groot(), None, (0, 0, -1))
    ey, sy, sz = PIN, *SCREW16
    hx, hy, hz = CABLE[1]
    st = lambda L: [(C(*p), w, h) for p, w, h in L]                                      # noqa: E731
    P = [lib.cyl("rlb", C(FX, FY, -.1108), C(FX, FY, -.0862), .0155, seg=44),
         T.spine("rlm", st((((FX + .0005, FY - .0080, -.0985), .0085, .0112), ((.1165, .0340, -.0990), .0058, .0105), ((.1180, .0180, -.1070), .0048, .0110), ((.1180, sy, -.1165), .0045, .0105), ((.1175, -.0060, -.1180), .0055, .0095)))),
         T.spine("rla", st((((.1185, -.0010, -.1190), .0045, .0085), ((.1215, -.0160, -.1280), .0036, .0075), ((.1258, -.0320, -.1385), .0034, .0062), ((.1300, -.0500, -.1470), .0034, .0056), ((.1345, -.0680, -.1490), .0036, .0055), ((.1345, -.0820, -.1440), .0040, .0060), ((ey[0], ey[1], -.1350), .0060, .0070)))),
         T.spine("rlh", st((((.1170, -.0030, -.1180), .0042, .0085), ((.1160, -.0250, -.1210), .0034, .0070), ((.1180, -.0450, -.1230), .0034, .0060), ((hx - .0010, hy + .0100, hz), .0040, .0055)))),
         lib.cyl("rle", C(*ey, -.1452), C(*ey, -.1130), .0128, seg=40),
         lib.cyl("rlk", C(hx, hy, hz - .0055), C(hx, hy, hz + .0055), .0122, seg=40),
         lib.cyl("rls", C(.1128, sy, sz), C(.1216, sy, sz), .0078, seg=28)]
    zc = lambda n, p, z0, z1, r: lib.cyl(n, C(*p, z0), C(*p, z1), r, seg=40)              # noqa: E731
    cut = [zc("rlc0", (FX, FY), -.13, -.07, .0101), zc("rlc1", ey, -.16, -.10, .0066), zc("rlc2", ey, -.16, -.1424, .0098), zc("rlc3", (hx, hy), hz - .01, hz + .01, .0064),
           lib.box("rlc4", C(hx - .0160, 0, 0)[0], C(hx, 0, 0)[0], hy - .0036, hy + .0036, C(0, 0, hz - .01)[2], C(0, 0, hz + .01)[2]), lib.cyl("rlc5", C(.1000, sy, sz), C(.1400, sy, sz), .0040, seg=18), lib.cyl("rlc6", C(.1217, sy, sz), C(.1400, sy, sz), .0086, seg=28)]
    T.cast("rl_lever", P, a, RAW, voxel=.0013, it=4, cut=cut)
    for k, (z0, z1) in enumerate(((-.1140, -.1272), (-.1284, -.1416))):                   # 14A
        lib.ring(f"rl_sleeve{k}", C(*ey, z0), C(*ey, z1), .0065, .0042, seg=32, mat=STEEL, asm=a)
    b = T_asm("lever_pin", "Pin of the helper spring", a, None, (0, 0, 1))
    lib.lathe("lp_pin14", [(0, 0), (.0034, 0), (.0040, .0006), (.0040, .0010), (.0035, .0011), (.0035, .0019), (.0040, .0020), (.0040, .0478), (.0035, .0479), (.0035, .0487), (.0040, .0488), (.0040, .0498), (.0034, .0506), (0, .0506)], origin=C(*ey, -.1442), axis=(0, 0, 1), seg=28, mat=STEEL, asm=b)
    lib.ring("lp_washer14b", C(*ey, -.1421), C(*ey, -.1424), .0092, .0041, seg=32, mat=STEEL, asm=b)
    T.clip_ring("lp_clip20a", C(*ey, -.1427), (0, 0, 1), .0042, b, DARK, .0004)
    T.clip_ring("lp_clip20b", C(*ey, -.0959), (0, 0, 1), .0042, b, DARK, .0004)
    lib.ring("lp_washer19a", C(*ey, -.1129), C(*ey, -.1118), .0100, .0041, seg=32, mat=ZN, asm=b)
    lib.ring("lp_washer19b", C(*ey, -.0973), C(*ey, -.0964), .0100, .0041, seg=32, mat=ZN, asm=b)
    lib.lathe("lp_oring19a", [(.0113 + .0007 * math.cos(q), .0007 * math.sin(q)) for q in np.linspace(0, 2 * math.pi, 10, endpoint=False)], origin=C(*ey, -.1122), axis=(0, 0, 1), seg=40, closed=True, mat="rubber", asm=b, smooth=80)
    lib.lathe("lp_lid14c", [(0, 0), (.0084, .0002), (.0096, .0009), (.0096, .0034), (.0088, .0034), (.0088, .0014), (.0074, .0008), (0, .0008)], origin=C(*ey, -.1460), axis=(0, 0, 1), seg=36, mat=STEEL, asm=b, smooth=40)
    c = T_asm("adjusting_screw", "Adjusting screw", a, {"Sets": "clutch play"}, BACK)     # 16, 17
    T.nut("as_nut17", C(.1218, sy, sz), BACK, .0130, c, ZN, h=.0060, bore=.0039)
    T.bolt("as_screw16", C(.1300, sy, sz), BACK, .0130, c, ZN, h=.0053, shank=.0038, L=.0257)


def spring():
    a = T_asm("helper_spring", "Helper spring", groot(), {"Takes": "part of the pedal force"}, (0, 0, -1))
    z0, z1, R = -.1113, -.0975, .0280
    ring_ = lambda q, r=R: (CS[0] + r * math.cos(math.radians(q)), CS[1] + r * math.sin(math.radians(q)))      # noqa: E731
    hook = [(PIN22[0] + .0062 * math.cos(math.radians(q)), PIN22[1] + .0062 * math.sin(math.radians(q))) for q in range(400, 234, -15)]
    loop = [(PIN[0] + .0064 * math.cos(math.radians(q)), PIN[1] + .0064 * math.sin(math.radians(q))) for q in range(180, -80, -15)]
    paths = [hook + [ring_(q) for q in range(66, 347, 7)] + loop, [ring_(q, R - .0021) for q in range(72, 340, 7)], [ring_(q, R - .0042) for q in range(100, 322, 7)]]
    for k, W in enumerate(paths):
        P = [Vector((x, y, 0)) for x, y in W]
        secs = []
        for i, p in enumerate(P):
            d = (P[min(i + 1, len(P) - 1)] - P[max(i - 1, 0)]).normalized()
            n = Vector((-d.y, d.x, 0)) * .0010
            e = .0004
            secs.append([C(*(p + n * m)[:2], z) for m, z in ((1, z0 + e), (1, z1 - e), (.6, z1), (-.6, z1), (-1, z1 - e), (-1, z0 + e), (-.6, z0), (.6, z0))])
        lib.loft(f"hs_leaf{k}", secs, mat=DARK, asm=a, smooth=40)


def brackets():
    stud = lambda k: (R_SIDE * math.cos(A_SIDE[k]), R_SIDE * math.sin(A_SIDE[k]))        # noqa: E731
    ycy = lambda n, p, y0, y1, r: lib.cyl(n, C(p[0], y0, p[1]), C(p[0], y1, p[1]), r, seg=32)      # noqa: E731
    # 22 holds the fixed end of the helper spring
    a = T_asm("spring_bracket", "Bracket of the helper spring", groot(), None, (0, -1, 0))
    s0, s1 = stud(5), stud(6)
    y0, y1 = -.1060, -.1058 - LIFT[5]
    b = (PIN22[0], PIN22[1])
    P = [ycy("b2a", s0, y0, y1, .0105), ycy("b2b", s1, y0, y1, .0105),
         T.spine("b2r0", [(C(s0[0], -.1110, s0[1]), .0040, .0050), (C(s1[0], -.1110, s1[1]), .0040, .0050)], smooth_pts=0, up=(0, 1, 0)),
         T.spine("b2r1", [(C(s0[0] + .0050, -.1110, s0[1] - .003), .0040, .0050), (C(.1130, -.1110, -.0880), .0045, .0050)], smooth_pts=0, up=(0, 1, 0)),
         T.spine("b2r2", [(C((s0[0] + s1[0]) / 2, -.1100, (s0[1] + s1[1]) / 2), .0022, .0036), (C(.1080, -.1100, -.0880), .0022, .0036)], smooth_pts=0, up=(0, 1, 0)),
         T.spine("b2r3", [(C(s1[0], -.1110, s1[1] - .0010), .0045, .0050), (C(.1130, -.1110, -.0880), .0050, .0050)], smooth_pts=0, up=(0, 1, 0)),
         T.spine("b2ar", [(C(.1100, -.1120, -.0880), .0050, .0062), (C(.1135, -.1010, -.0870), .0058, .0065), (C(b[0], b[1], -.0830), .0070, .0070)]),
         lib.cyl("b2p", C(*b, -.0935), C(*b, -.0735), .0092, seg=36)]
    T.cast("br_spring", P, a, "case_alu", voxel=.0014, it=4, cut=[ycy("b2c0", s0, -.09, -.13, .0042), ycy("b2c1", s1, -.09, -.13, .0042)])
    lib.lathe("br_spring_pin", [(0, 0), (.0034, 0), (.0040, .0007), (.0040, .0022), (.0034, .0024), (.0034, .0032), (.0040, .0034), (.0040, .0215), (0, .0215)], origin=C(*b, -.1150), axis=(0, 0, 1), seg=28, mat=STEEL, asm=a)
    # 23 abutment of the cable
    c = T_asm("cable_bracket", "Bracket of the clutch cable", groot(), None, (0, -1, 0))
    s0, s1 = stud(7), stud(8)
    y1 = -.1058 - LIFT[7]
    cx, cy, cz = CABLE[0]
    P = [ycy("b3a", s0, y0, y1, .0110), ycy("b3b", s1, y0, y1, .0110)]
    for k, s in enumerate((s0, s1)):
        P.append(lib.box(f"b3l{k}", C(s[0] - .0085, 0, 0)[0], C(s[0] + .0085, 0, 0)[0], y1 + .0005, y0 - .0005, C(0, 0, -.1300)[2], C(0, 0, s[1])[2]))
    top, bot = -.1262, -.1312
    P.append(T.pl("b3s", [(.0430, y1 + .0005), (.0430, -.1030), (.0200, -.0960), (-.0100, -.0800), (-.0250, -.0680), (-.0400, -.0680), (-.0400, y1 + .0005)], C(0, 0, bot), (1, 0, 0), (0, 1, 0), 0, top - bot, bevel=0))
    P.append(lib.box("b3w", C(-.0400, 0, 0)[0], C(-.0250, 0, 0)[0], y1 + .0005, -.0620, C(0, 0, cz - .0085)[2], C(0, 0, top)[2]))
    P.append(lib.box("b3f", C(-.0350, 0, 0)[0], C(.0430, 0, 0)[0], y1 + .0005, y1 + .0050, C(0, 0, -.1370)[2], C(0, 0, top)[2]))
    T.cast("br_cable", P, c, "case_alu", voxel=.0014, it=4, cut=[ycy("b3c0", s0, -.09, -.13, .0042), ycy("b3c1", s1, -.09, -.13, .0042), lib.cyl("b3c2", C(-.0500, cy, cz), C(-.0150, cy, cz), .0058, seg=28),
                                                           lib.box("b3c3", C(-.0500, 0, 0)[0], C(-.0150, 0, 0)[0], cy, -.0500, C(0, 0, cz - .0056)[2], C(0, 0, cz + .0056)[2])])
    # 24 pulls the change lever off the screw
    d = T_asm("lever_spring", "Return spring of the change lever", groot(), None, (0, 0, -1))
    pull_spring("ls_spring", C(BAR[0], .0655, -.1070), (0, 1, 0), .0058, C(.0930, .0205, -.1180), (.25, 1, 0), .0064, d, r=.0064, wire=.0009, body=(.24, .76), turns=17, mat=ZN)
    # 25 stop plate with bolt and spring washer
    e = T_asm("bell_plate", "Plate on the bell", groot(), None, (0, -.6, -.8))
    n, t = Vector((0, 0, -1)), Vector((0, 1, 0))
    o = Vector(C(*PLATE25, -.0641))
    T.pl("bp_plate", lib.rect2d(-.0070, .0130, -.0075, .0075, .0012, 3), o, BACK, t, 0, .0018, holes=[(0, 0, .0034)], n=n, mat=ZN, asm=e)
    T.pl("bp_tab", lib.rect2d(0, .0095, -.0050, .0050, .0010, 3), o + Vector((.0130, 0, -.0018)), (0, 0, 1), t, 0, .0018, n=BACK, mat=ZN, asm=e, bevel=.0003)
    lib.ring("bp_washer27", o + n * .0018, o + n * .0032, .0056, .0033, seg=24, mat=ZN, asm=e)
    T.bolt("bp_bolt26", o + n * .0032, n, .0100, e, ZN, h=.0040, shank=.0030, L=.0120)


def build():
    disc()
    pressure_plate()
    starter_ring()
    bearing()
    guide_tube()
    fork()
    change_lever()
    release_lever()
    spring()
    brackets()
