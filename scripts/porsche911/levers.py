"""Porsche 911 SC (1983, USA): gear lever with the shift rod (catalogue 701-00) and hand brake with the heater levers (701-05).

Both stand on the tunnel over the openings of the factory's floor plan [D]. Places and lengths measured on BaT-162 and BaT-165 through solved cameras [F], shapes from the
diagrams [S]: one scale (1.32 px/mm) fits the lever, the bracket, the sleeve and the heater levers of 701-05 and the places in the photos.
"""
import math
import bmesh
import bpy
import numpy as np
from mathutils import Vector
from carkit import lib
from carkit.lib import Asm
from . import spec as C
from . import kit as T
from .controls import PInk
from .panel import Sheet, region, round_poly

XG = .7765                                                   # axis of the gear lever [F: sleeve in four photos]
ZT = .2984                                                   # top of the tunnel under its plate
BALL = Vector((XG, 0, .2680))
KNOB = Vector((.8940, 0, .6000))
KN = Vector((.50, 0, .866))                                  # axis of the knob
TRAY = ((.6685, .3830), (.6850, .3620), (.7020, .3450), (.7200, .3350), (.7500, .3325), (.7765, .3315), (.8800, .3220), (.9590, .3135))      # floor of the console (x, z) [F]
XP, ZF = 1.1000, .2965                                       # hand brake: pivot [D: its lower arm must pass the narrow part of the keyhole, x 1.070-1.130; F: the lever's line in four photos], top of its seat
ZP = ZF + .0220


def walls(name, outer, inner, mat, asm, skip=(), smooth=50):
    """Tube with walls: outer and inner loops, section by section with equal counts; cells (section, corner) in skip stay open."""
    me = bpy.data.meshes.new(name)
    n, k = len(outer), len(outer[0])
    V = [tuple(p) for L in (outer, inner) for sec in L for p in sec]
    o = lambda i, j: i * k + j % k                                                                       # noqa: E731
    q = lambda i, j: (n + i) * k + j % k                                                                 # noqa: E731
    skip = {(i, j % k) for i, j in skip}
    F = []
    for i in range(n - 1):
        for j in range(k):
            if (i, j) in skip:
                for (di, dj), (a, b) in {(0, -1): ((i, j), (i + 1, j)), (0, 1): ((i + 1, j + 1), (i, j + 1)), (-1, 0): ((i, j + 1), (i, j)), (1, 0): ((i + 1, j), (i + 1, j + 1))}.items():
                    if (i + di, (j + dj) % k) not in skip:
                        F.append((o(*a), o(*b), q(*b), q(*a)))
                continue
            F += [(o(i, j), o(i, j + 1), o(i + 1, j + 1), o(i + 1, j)), (q(i, j), q(i + 1, j), q(i + 1, j + 1), q(i, j + 1))]
    for j in range(k):
        F += [(o(0, j + 1), o(0, j), q(0, j), q(0, j + 1)), (o(n - 1, j), o(n - 1, j + 1), q(n - 1, j + 1), q(n - 1, j))]
    me.from_pydata(V, [], F)
    bm = bmesh.new()
    bm.from_mesh(me)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    return lib.obj_from_bm(name, bm, mat=mat, asm=asm, smooth=smooth)


def text(s, x, y, size, k, mat="gauge_white"):
    k.text(s, x, y, size, mat, bold=False)


def gear_lever():
    a = Asm("shift_bracket", "Gearshift bracket", "interior", info={"Fixed with": "5 socket-head screws"}, out=(0, 0, 1))
    pts = round_poly([(-.1120, -.0290), (-.0950, -.0350), (.1200, -.0350), (.1200, .0350), (-.0950, .0350), (-.1120, .0290)], .010, 6)
    pl = lib.prism("sb_plate", [(XG + x, y) for x, y in pts], "XY", ZT, ZT + .0060, holes=[lib.circle2d(XG, 0, .0300, 40)], mat="alu_cast", asm=a, bevel=.0010)
    del pl
    lib.lathe("sb_cup", [(.0385, .0055), (.0440, .0055), (.0425, .0620), (.0378, .0620)], origin=(XG, 0, ZT), axis=(0, 0, 1), seg=64, closed=True, mat="alu_cast", asm=a, bevel=.0008)
    for s in (-1, 1):                                        # ribs with the studs of the plate 11
        c = Vector((XG, s * .0415, ZT))
        lib.cyl(f"sb_boss{s}", c + Vector((0, 0, .0055)), c + Vector((0, 0, .0600)), .0055, seg=24, edge=.001, mat="alu_cast", asm=a)
        T.thread(f"sb_stud{s}", c + Vector((0, 0, .0590)), c + Vector((0, 0, .0740)), .0030, a)
    b = Asm("shift_bracket_screws", "Screws of the gearshift bracket", "interior", parent=a, info={"Quantity": "5"}, out=(0, 0, 1))
    for k, (x, y, r) in enumerate(((-.1000, 0, .0065), (.1085, -.0240, .0065), (.1085, .0240, .0065), (-.0700, -.0245, .0050), (-.0700, .0245, .0050))):
        T.allen(f"sb_screw{k}", (XG + x, y, ZT + .0060), (0, 0, 1), r, b, washer=r * 1.45, L=.0200)
    g = Asm("shift_lever", "Gearshift lever", "interior", parent=a, info={"Pattern": "Five forward gears, reverse right and back"}, out=(0, 0, 1))
    P = [tuple(BALL), (XG, 0, .3400), (XG, 0, .4530), (XG + .0042, 0, .4682), tuple(KNOB - KN.normalized() * .0380), tuple(KNOB - KN.normalized() * .0230)]
    lib.tube("sl_rod", P[1:], .0072, seg=24, fillet=.030, mat="black_paint", asm=g)
    lib.cyl("sl_foot", (XG, 0, .2810), (XG, 0, .3450), .0085, seg=24, edge=.0010, mat="steel_dark", asm=g)
    lib.cyl("sl_neck", (XG, 0, .2700), (XG, 0, .2820), .0050, seg=20, mat="steel_dark", asm=g)
    lib.sphere("sl_ball", tuple(BALL), .0085, seg=24, mat="steel_brushed", asm=g)
    # 3 block with the pin 7, 5 sleeve, 5A pin with its nut
    b = Asm("shift_lever_bearing", "Shift lever bearing", "interior", parent=a, out=(0, 0, 1))
    zc = ZT + .0288
    ob = lib.box("sl_block", XG - .0125, XG + .0125, -.0290, .0290, zc - .0110, zc + .0110, mat="steel_brushed", asm=b, bevel=.0010)
    T.safe_cut(ob, [lib.box("c", XG - .0090, XG + .0090, -.0180, .0180, zc - .02, zc + .02)], keep=.1)
    lib.cyl("sl_pin7", (XG - .0370, 0, zc), (XG + .0370, 0, zc), .0040, seg=20, edge=.0006, mat="steel_brushed", asm=b)
    for s in (-1, 1):
        lib.ring(f"sl_circlip{s}", (XG + s * .0290, 0, zc), (XG + s * .0302, 0, zc), .0064, .0040, seg=24, mat="steel_dark", asm=b)
    lib.cyl("sl_sleeve5", (XG, -.0370, zc), (XG, -.0185, zc), .0040, seg=16, mat="steel_dark", asm=b)
    lib.ring("sl_washer4", (XG, -.0308, zc), (XG, -.0294, zc), .0078, .0041, seg=24, mat="zinc", asm=b)
    T.thread("sl_pin5a", (XG, .0185, zc), (XG, .0520, zc), .0040, b)
    T.nut("sl_nut5b", (XG, .0440, zc), (0, 1, 0), .013, b, h=.0050, bore=.0042)
    # 10 buffer plate, 6 guide plate, 9 springs, 11 pawl plate with rings and nuts
    c = Asm("shift_pawl", "Reverse lock of the gearshift", "interior", parent=a, info={"Prevents": "Fifth into reverse"}, out=(0, 0, 1))
    z = ZT + .0460
    hole = lib.rect2d(XG - .0150, XG + .0150, -.0200, .0200, .003)
    lib.prism("sl_buffer", [(XG + .0365 * math.cos(x), .0365 * math.sin(x)) for x in np.linspace(0, 2 * math.pi, 48, endpoint=False)], "XY", z - .0050, z, holes=[hole], mat="plastic_black", asm=c, bevel=.0006)
    z = ZT + .0622
    lib.prism("sl_plate11", [(XG + (.0445 + .0060 * abs(math.sin(x)) ** 8) * math.cos(x), (.0445 + .0060 * abs(math.sin(x)) ** 8) * math.sin(x)) for x in np.linspace(0, 2 * math.pi, 64, endpoint=False)], "XY", z, z + .0025,
              holes=[lib.rect2d(XG - .0170, XG + .0170, -.0210, .0210, .003)] + [lib.circle2d(XG, s * .0415, .0033, 16) for s in (-1, 1)], mat="zinc_yellow", asm=c, bevel=.0004)
    for s in (-1, 1):
        lib.box(f"sl_tab{s}", XG + .0185, XG + .0200, s * .0140 - .0060, s * .0140 + .0060, z + .0020, z + .0140, mat="zinc_yellow", asm=c, bevel=.0004)
        T.nut(f"sl_nut13{s}", (XG, s * .0415, z + .0025), (0, 0, 1), .010, c, h=.0050, bore=.0031, washer=.0058)
        lib.spring(f"sl_spring{s}", (XG - .0290, s * .0100, ZT + .0062), .0055, .0008, .0340, 9, axis=(0, 0, 1), mat="steel_dark", asm=c)
    T.pl("sl_guide6", [(-.0170, -.0400), (.0170, -.0400), (.0170, -.0030), (.0130, .0060), (.0130, .0220), (.0060, .0220), (.0060, -.0020), (-.0060, -.0020), (-.0060, .0220), (-.0130, .0220), (-.0130, .0060), (-.0170, -.0030)],
         (XG - .0195, 0, ZT + .0400), (0, 1, 0), (0, 0, 1), -.0008, .0008, mat="steel_brushed", asm=c)
    # 14 sleeve in steps [F BaT-162: heights and radii through four solved cameras]; it stands on the floor of the console
    d = Asm("shift_boot", "Gearshift sleeve", "interior", parent=a, out=(0, 0, 1))
    prof = [(.0550, .3290), (.0555, .3310), (.0555, .3500), (.0535, .3580), (.0516, .3620), (.0514, .3700), (.0550, .3730), (.0590, .3810), (.0585, .3920), (.0550, .4050), (.0500, .4160), (.0470, .4240),
            (.0475, .4285), (.0455, .4325), (.0400, .4335), (.0412, .4365), (.0414, .4405), (.0398, .4440), (.0352, .4450), (.0363, .4480), (.0366, .4520), (.0350, .4555), (.0300, .4565),
            (.0310, .4595), (.0306, .4625), (.0285, .4633), (.0145, .4633), (.0140, .4665), (.0115, .4680), (.0085, .4680)]
    inn = [(max(r - .0018, .0076), z - (.0014 if z > .335 else 0)) for r, z in prof[::-1]]
    ob = lib.lathe("shift_sleeve", prof + inn, origin=(0, 0, 0), axis=(0, 0, 1), seg=72, closed=True, mat="rubber", asm=d, smooth=60)
    tx, tz = np.array(TRAY).T
    for v in ob.data.vertices:                                # the upper rings lean back with the cranked lever, the foot follows the floor of the console
        x, y, h = v.co
        q = math.radians(25) * float(np.interp(h, [.4240, .4540], [0, 1]))
        c = float(np.interp(h, [.4240, .4680], [0, .0045]))
        z = h - x * math.sin(q)
        z += float(np.interp(h, [.3310, .3520], [1, 0])) * (float(np.interp(XG + x, tx, tz)) + .0004 - .3290)
        v.co = Vector((XG + c + x * math.cos(q), y, z))
    # 16 knob with the shift pattern, 15 retainer
    n = KN.normalized()
    e = Asm("shift_knob", "Gearshift knob", "interior", parent=g, info={"Gears": "1-3-5 up, 2-4-R down"}, out=(0, 0, 1))
    R = .0215
    # black ball with a flat, polished top 29 across; two grey rings round the pattern [F BaT-165 no. 199]
    top = math.pi - math.asin(.0146 / R)
    prof = [(0, -.0440), (.0090, -.0440), (.0105, -.0425), (.0108, -.0300), (.0125, -.0215)] + [(R * math.sin(x), -R * math.cos(x)) for x in np.linspace(.72, top, 26)] + [(.0142, .0166), (0, .0166)]
    lib.lathe("sk_ball", prof, origin=tuple(KNOB), axis=tuple(n), seg=72, mat="enamel_black", asm=e, smooth=50)
    # to the driver: forward is up
    k = PInk(KNOB + n * .0166, (0, 1, 0), Vector((-n.z, 0, n.x)), n)
    for r0, r1 in ((.0136, .0139), (.0128, .0130)):
        k.band(0, 360, r0, r1, "print_grey")
    w = .0010
    bar = lambda x0, x1, y0, y1: k.poly([(x0, y0), (x1, y0), (x1, y1), (x0, y1)], "print_grey")                            # noqa: E731
    for x in (-.0064, 0, .0064):
        bar(x - w / 2, x + w / 2, -.0038, .0038)
    bar(-.0064, .0064, -w / 2, w / 2)
    for q, x, y in (("1", -.0064, .0066), ("3", 0, .0066), ("5", .0064, .0066), ("2", -.0064, -.0066), ("4", 0, -.0066), ("R", .0064, -.0066)):
        k.text(q, x, y, .0040, "print_grey", bold=True)
    k.make("sk_pattern", e)


def shift_rod():
    """59 rod in the tunnel, 58 and 57 ball socket under the lever, 55 bearing bracket with the ring 56, 61 coupling to the gearbox."""
    a = Asm("shift_rod_tunnel", "Gearshift rod", "transmission", info={"Runs": "Through the tunnel to the gearbox"}, out=(1, 0, 0))
    zh, zr, yr = .2375, .2500, .0130
    r = .0085
    P = [(XG + .0120, 0, zh), (.8500, 0, .2380), (.9300, yr, .2410), (1.1500, yr, zr), (1.4300, yr, zr), (1.5200, yr, .2495), (1.5600, .0120, .2480)]
    lib.tube("sr59_rod", P, r, seg=24, fillet=.030, mat="zinc_yellow", asm=a)
    b = Asm("shift_rod_head", "Ball socket of the gearshift", "transmission", parent=a, out=(0, 0, 1))
    lib.lathe("sr58_head", [(.0104, -.0050), (.0145, -.0050), (.0145, .0230), (.0104, .0230)], origin=(XG, 0, .2530), axis=(0, 0, 1), seg=40, closed=True, mat="steel_dark", asm=b, bevel=.0008)
    lib.cyl("sr58_foot", (XG, 0, .2260), (XG, 0, .2490), .0145, seg=40, edge=.001, mat="steel_dark", asm=b)
    lib.lathe("sr57_socket", [(.0086, -.0040), (.0103, -.0040), (.0103, .0250), (.0122, .0250), (.0122, .0262), (.0086, .0262)], origin=(XG, 0, .2530), axis=(0, 0, 1), seg=32, closed=True, mat="plastic_white", asm=b)
    lib.cyl("sr58_boss", (XG + .0100, 0, zh), (XG + .0290, 0, zh), .0120, seg=32, edge=.001, mat="steel_dark", asm=b)
    T.bolt("sr60_screw", (XG + .0200, .0110, zh), (0, 1, 0), .008, b, h=.0050)
    c = Asm("shift_rod_bracket", "Bearing bracket of the gearshift rod", "transmission", parent=a, info={"Holds": "Friction ring"}, out=(0, 0, -1))
    x = 1.3700
    T.pl("sr55_plate", round_poly([(-.0230, -.0200), (.0230, -.0200), (.0230, .0200), (-.0230, .0200)], .005, 4), (x, yr, .2792), (1, 0, 0), (0, 1, 0), 0, .0025, n=(0, 0, 1), holes=[(-.0140, 0, .0032), (.0140, 0, .0032)], mat="black_paint", asm=c)
    T.pl("sr55_leg", round_poly([(-.0200, .0306), (.0200, .0306), (.0195, .0100), (.0120, -.0140), (-.0120, -.0140), (-.0195, .0100)], .006, 5), (x + .0180, yr, zr), (0, 1, 0), (0, 0, 1), 0, .0025, n=(1, 0, 0), holes=[(0, 0, .0135)], mat="black_paint", asm=c)
    lib.lathe("sr56_ring", [(.0087, -.0110), (.0150, -.0110), (.0160, -.0060), (.0134, -.0016), (.0134, .0016), (.0160, .0060), (.0150, .0110), (.0087, .0110)], origin=(x + .01925, yr, zr), axis=(1, 0, 0), seg=40, closed=True, mat="plastic_black", asm=c)
    # 61 coupling with its clamp, 66 and 67 sleeves
    q0, q1 = Vector((1.5600, .0120, .2480)), Vector((1.6720, .0120, .2255))
    d = Asm("shift_coupling", "Gearshift coupling", "transmission", parent=a, info={"Adjusts": "The gearshift"}, out=(0, 0, 1))
    m = Vector((1.6300, .0120, .2400))
    u = (m - q0).normalized()
    lib.cyl("sc61_pin", tuple(q0 - u * .0080), tuple(m - u * .0200), .0072, seg=24, edge=.0006, mat="steel_dark", asm=d)
    lib.lathe("sc62_clamp", [(.0090, 0), (.0135, 0), (.0135, .0200), (.0090, .0200)], origin=tuple(q0 - u * .0240), axis=tuple(u), seg=32, closed=True, mat="steel_dark", asm=d, bevel=.0006)
    c0 = q0 - u * .0140
    v = Vector((0, 1, 0)).cross(u)
    for s in (-1, 1):
        lib.box(f"sc62_ear{s}", c0.x - .0085, c0.x + .0085, c0.y + s * .0040 - .0020, c0.y + s * .0040 + .0020, c0.z + .0110, c0.z + .0270, mat="steel_dark", asm=d, bevel=.0006)
    T.bolt("sc63_bolt", c0 + Vector((0, -.0060, .0200)), (0, -1, 0), .013, d, h=.0055)
    lib.cyl("sc63_shank", tuple(c0 + Vector((0, -.0070, .0200))), tuple(c0 + Vector((0, .0080, .0200))), .0038, seg=16, mat="zinc", asm=d)
    T.nut("sc65_nut", c0 + Vector((0, .0060, .0200)), (0, 1, 0), .013, d, h=.0065, bore=.0040, washer=.0075, stud=.0020)
    w = (q1 - m).normalized()
    # yoke, cross piece and socket on the gearbox's rod
    for s in (-1, 1):
        T.pl(f"sc61_yoke{s}", round_poly([(-.0220, -.0100), (.0060, -.0100), (.0090, 0), (.0060, .0100), (-.0220, .0100)], .004, 5), m + Vector((0, s * .0135, 0)), u, v, -.0025, .0025, n=(0, 1, 0), holes=[(0, 0, .0045)], mat="steel_dark", asm=d)
    lib.cyl("sc61_base", tuple(m - u * .0240), tuple(m - u * .0190), .0160, seg=32, edge=.0010, mat="steel_dark", asm=d)
    lib.cyl("sc61_bush", (m.x, m.y - .0108, m.z), (m.x, m.y + .0108, m.z), .0095, seg=28, edge=.0006, mat="plastic_white", asm=d)
    lib.cyl("sc61_axle", (m.x, m.y - .0175, m.z), (m.x, m.y + .0175, m.z), .0044, seg=20, edge=.0006, mat="steel_brushed", asm=d)
    lib.lathe("sc61_socket", [(.0076, -.0190), (.0125, -.0190), (.0125, .0100), (.0076, .0100)], origin=tuple(q1), axis=tuple(w), seg=32, closed=True, mat="steel_dark", asm=d, bevel=.0008)
    lib.cyl("sc61_stem", tuple(m + w * .0085), tuple(q1 - w * .0185), .0080, seg=24, mat="steel_dark", asm=d)
    T.bolt("sc60_screw", q1 - w * .0060 + Vector((0, 0, .0120)), (0, 0, 1), .008, d, h=.0050)
    return a


def shift_sleeves(rod):
    """66 ribbed sleeve on the rod in front of the coupling [E: place], 67 cup from the gearbox's neck towards the tunnel."""
    a = Asm("shift_sleeve_front", "Sealing sleeve of the gearshift rod", "transmission", parent=rod, info={"Material": "Rubber"}, out=(1, 0, .3))
    prof = [(.0086, 0)]
    for k in range(6):
        x = .0130 * k
        prof += [(.0265, x), (.0290, x + .0015), (.0290, x + .0075), (.0255, x + .0095), (.0255, x + .0115)]
    prof += [(.0086, .0780)]
    lib.lathe("sr66_sleeve", prof, origin=(1.3520, .0130, .2500), axis=(-1, 0, 0), seg=56, closed=True, mat="rubber", asm=a, smooth=40)
    b = Asm("shift_sleeve_rear", "Sealing sleeve at the gearbox", "transmission", parent=rod, info={"Material": "Rubber"}, out=(1, 0, .3))
    o, w = Vector((1.7450, .0120, .2288)), Vector((-1, 0, -.044)).normalized()
    prof = [(.0193, 0), (.0216, 0), (.0216, .0330), (.0262, .0390), (.0262, .0600), (.0310, .0660), (.0310, .0850), (.0330, .0865), (.0330, .0900), (.0290, .0900), (.0290, .0675), (.0242, .0612), (.0242, .0402), (.0193, .0342)]
    lib.lathe("sr67_sleeve", prof, origin=tuple(o), axis=tuple(w), seg=56, closed=True, mat="rubber", asm=b, smooth=40)


_ARCH = np.array(T.smooth_path([(1.0170 + .1370 * f, 0, ZF + .0025 + h) for f, h in ((0, 0), (.06, .0090), (.13, .0170), (.27, .0290), (.40, .0355), (.52, .0388), (.68, .0410), (.80, .0350), (.90, .0215), (1, 0))], 5))[:, [0, 2]]


def arch(x):
    """Upper edge of the bracket 3 (low in front, highest over the pivot) [S]."""
    return np.interp(x, _ARCH[:, 0], _ARCH[:, 1])


def hand_brake():
    a = Asm("hand_brake", "Parking brake lever", "interior", info={"Acts on": "Drum brakes inside the rear discs"}, out=(0, 0, 1))
    # 3 bearing bracket: arched cover with a slot on a flange
    xs = 1.0855 + .0685 * np.sin(np.linspace(-math.pi / 2, math.pi / 2, 41))
    top = [(x, float(arch(x))) for x in xs]
    for s in (-1, 1):
        lib.prism(f"hb3_side{s}", [(xs[0], ZF)] + top[1:-1] + [(xs[-1], ZF)], "XZ", *sorted((s * .0215, s * .0235)), holes=[lib.circle2d(XP, ZP, .0062, 24)], mat="black_paint", asm=a, bevel=.0004)
    band = [p for p in top if p[0] > 1.0910]
    lib.loft("hb3_back", [[(x, y, z - d) for y, d in ((-.0235, 0), (.0235, 0), (.0235, .0020), (-.0235, .0020))] for x, z in band], mat="black_paint", asm=a, smooth=50)
    fl = round_poly([(1.0115, -.0160), (1.0290, -.0340), (1.1170, -.0430), (1.1720, -.0400), (1.1720, .0400), (1.1170, .0430), (1.0290, .0340), (1.0115, .0160)], .008, 6)
    lib.prism("hb3_flange", fl, "XY", ZF, ZF + .0025, holes=[lib.rect2d(1.0390, 1.1330, -.0205, .0205, .006), *[lib.circle2d(x, y, .0043, 16) for x, y in HB_BOLTS]], mat="black_paint", asm=a, bevel=.0006)
    b = Asm("hand_brake_bolts", "Bolts of the parking brake lever", "interior", parent=a, info={"Size": "M 8 x 16", "Quantity": "3"}, out=(0, 0, 1))
    for k, (x, y) in enumerate(HB_BOLTS):
        T.bolt(f"hb56_bolt{k}", (x, y, ZF + .0025), (0, 0, 1), .013, b, washer=.0072, shank=.0039, L=.016)
    # 8 lever, let down: it lies over the rear rim of the console [F]
    g = Asm("hand_brake_lever", "Lever of the parking brake", "interior", parent=a, out=(0, 0, 1))
    H = Vector((.8741, 0, .3641))                              # front end of the grip
    P0 = Vector((XP, 0, ZP))
    u = (H - P0).normalized()
    L = (H - P0).length
    st = [(-.0220, .0105, .0150), (0, .0105, .0165), (.0650, .0102, .0160), (.0780, .0100, .0150), (.1300, .0079, .0079), (L - .0220, .0078, .0078)]
    # pressed from tube: hollow, with an opening on the right through which the rod 14 reaches the pawl
    y1, z1 = Vector((0, 1, 0)), Vector((-u.z, 0, u.x)) * -1
    ds = np.linspace(-.0220, L - .0220, 74)
    hw, hh = (np.convolve(np.pad(np.interp(ds, [q[0] for q in st], [q[i] for q in st]), 3, mode="edge"), np.ones(7) / 7, "valid") for i in (1, 2))
    ring = lambda d, a_, b_, n_: [P0 + u * d + y1 * x + z1 * z for x, z in T.rounded(a_, b_, n_, 40)]                           # noqa: E731
    ns = np.interp(ds, [.07, .12], [3.4, 2.0])
    slot = [(i, j) for i, d in enumerate(ds[:-1]) if .0230 < d < .0600 for j in (-3, -2, -1, 0, 1, 2)]
    walls("hb8_lever", [ring(d, a_, b_, n_) for d, a_, b_, n_ in zip(ds, hw, hh, ns)], [ring(d, a_ - .0014, b_ - .0014, n_) for d, a_, b_, n_ in zip(ds, hw, hh, ns)], "enamel_black", g, slot)
    lib.cyl("hb8_pivot", (XP, -.0265, ZP), (XP, .0300, ZP), .0060, seg=24, edge=.0006, mat="zinc", asm=g)
    # 40 handle with finger waves on its underside, 39 button
    h = Asm("hand_brake_handle", "Parking brake handle", "interior", parent=g, out=tuple(u))
    v = z1
    secs, bore = [], []
    LG = .1000                                                # length of the grip; 20 across, smooth and glossy [F BaT-165 no. 188 through its solved camera, BaT-162 no. 143]
    for t in np.linspace(0, LG, 61):
        e_ = min(t, LG - t)
        r = .0088 + .0010 * math.sin(e_ / .012 * math.pi / 2 if e_ < .012 else math.pi / 2)
        wv = .0007 * math.cos(2 * math.pi * (t - .010) / .0235) * (1 if .012 < t < LG - .012 else 0)
        c = P0 + u * (L - .0040 - t)
        secs.append([tuple(c + Vector((0, 1, 0)) * r * math.cos(x) + v * (r * 1.04 + (wv if math.sin(x) < 0 else 0) * abs(math.sin(x))) * math.sin(x)) for x in np.linspace(0, 2 * math.pi, 32, endpoint=False)])
        rb = .0070 if t < .0170 else .0080
        bore.append([tuple(c + Vector((0, 1, 0)) * rb * math.cos(x) + v * rb * math.sin(x)) for x in np.linspace(0, 2 * math.pi, 32, endpoint=False)])
    walls("hb40_handle", secs, bore, "bezel_black", h, smooth=60)
    # 39 button, 37A guide sleeve, 37 spring, 38 ring and the rod 14 that lifts the pawl
    r = Asm("hand_brake_button", "Release button and rod of the parking brake", "interior", parent=g, info={"Lifts": "The pawl off the segment"}, out=tuple(u))
    lib.cyl("hb39_button", tuple(H - u * .0212), tuple(H + u * .0225), .0067, seg=28, edge=.0016, mat="bezel_black", asm=r)
    lib.ring("hb37a_sleeve", tuple(H - u * .0300), tuple(H - u * .0225), .0063, .0023, seg=28, mat="plastic_white", asm=r)
    lib.spring("hb37_spring", tuple(H - u * .0782), .0054, .0007, .0470, 14, axis=tuple(u), mat="steel_dark", asm=r)
    lib.ring("hb38_ring", tuple(H - u * .0806), tuple(H - u * .0790), .0062, .0023, seg=28, mat="zinc", asm=r)
    e14 = Vector((XP - .0310, .0145, ZP + .0080))
    lib.tube("hb14_rod", [tuple(H - u * .0222), tuple(P0 + u * .0640), tuple(e14 + Vector((-.0150, 0, .0010))), tuple(e14 + Vector((-.0070, .0048, 0))), tuple(e14 + Vector((0, .0048, 0))), tuple(e14 + Vector((0, -.0022, 0)))], .0020, seg=12, fillet=.0040, mat="zinc", asm=r)
    # 9 stop and 13 rivets on the lever, 10 contact bow with 6, 7, 11, 12: it presses the switch 4 when the lever is down
    c = Asm("hand_brake_contact", "Contact bow of the parking brake lever", "interior", parent=g, info={"Presses": "The switch of the warning lamp"}, out=(0, 0, 1))
    top_ = lambda d: P0 + u * d + z1 * float(np.interp(d, ds, hh))                                                                   # noqa: E731
    p9 = top_(.0370)
    T.pl("hb9_stop", round_poly([(-.0110, -.0040), (.0110, -.0040), (.0110, .0040), (-.0110, .0040)], .0020, 4), p9, u, y1, .0001, .0019, n=tuple(z1), mat="plastic_black", asm=c, bevel=.0004)
    for k in (-1, 1):
        lib.sphere(f"hb9_rivet{k}", tuple(p9 + u * k * .0065 + z1 * .0014), .0018, mat="plastic_black", asm=c)
    b0 = top_(.0160)
    lib.ring("hb12_washer", tuple(b0 + z1 * .0001), tuple(b0 + z1 * .0011), .0046, .0024, seg=24, mat="zinc", asm=c)
    y_sw, z_sw = -.0290, ZF + .0374
    path = [b0 + y1 * .0060 + z1 * .0016, b0 - y1 * .0180 + z1 * .0016, Vector((b0.x, -.0255, b0.z + .0012)), Vector((b0.x - .0008, -.0282, z_sw + .0034)), Vector((b0.x - .0014, y_sw, z_sw + .0004))]
    P = [Vector(q) for q in T.smooth_path([tuple(q) for q in path], 6)]
    secs = []
    for i, q in enumerate(P):
        d = (P[min(i + 1, len(P) - 1)] - P[max(i - 1, 0)]).normalized()
        m = d.cross(Vector((1, 0, 0))).normalized()
        secs.append([tuple(q + Vector((x, 0, 0)) + m * w_) for x, w_ in ((-.0042, -.0004), (.0042, -.0004), (.0042, .0004), (-.0042, .0004))])
    lib.loft("hb10_bow", secs, mat="brass", asm=c, smooth=40)
    lib.ring("hb7_washer", tuple(b0 + z1 * .0021), tuple(b0 + z1 * .0027), .0042, .0022, seg=24, mat="zinc", asm=c)
    lib.lathe("hb6_screw", [(0, 0), (.0040, 0), (.0040, .0008), (.0030, .0015), (0, .0017)], origin=tuple(b0 + z1 * .0027), axis=tuple(z1), seg=24, mat="zinc", asm=c)
    lib.cyl("hb6_shank", tuple(b0 - z1 * .0040), tuple(b0 + z1 * .0028), .0019, seg=14, mat="zinc", asm=c)
    lib.lathe("hb11_rivet", [(0, 0), (.0026, 0), (.0022, .0008), (0, .0011)], origin=tuple(b0 - y1 * .0090 + z1 * .0020), axis=tuple(z1), seg=20, mat="zinc", asm=c)
    for k in (0, 1):
        d = .0720 + .0140 * k                                 # [S]
        lib.lathe(f"hb13_rivet{k}", [(.0011, 0), (.0033, 0), (.0033, .0005), (.0024, .0009), (.0011, .0009)], origin=tuple(P0 + u * d - y1 * float(np.interp(d, ds, hw))), axis=(0, -1, 0), seg=24, closed=True, mat="zinc", asm=c)
    # 17 toothed segment, 15 pawl, 14 rod end
    s = Asm("hand_brake_segment", "Locking segment of the parking brake", "interior", parent=a, info={"Holds": "By a pawl"}, out=(0, 0, 1))
    arc = []
    for k in range(13):
        x = math.radians(118 + k * 5.2)
        arc += [(XP + r_ * math.cos(x + d), ZP + r_ * math.sin(x + d)) for r_, d in ((.0215, 0), (.0240, .015), (.0240, .040), (.0215, .075))]
    lib.prism("hb17_segment", arc + [(XP - .0180, ZP - .0212), (XP + .0180, ZP - .0212), (XP + .0180, ZP + .0140)], "XZ", .0130, .0160, holes=[lib.circle2d(XP, ZP, .0066, 24)], mat="zinc_yellow", asm=s, bevel=.0003)
    lib.prism("hb15_pawl", [(XP + x, ZP + z) for x, z in ((-.0320, -.0070), (-.0252, -.0070), (-.0252, .0010), (-.0285, .0130), (-.0360, .0120), (-.0360, -.0050))], "XZ", .0130, .0160, mat="steel_dark", asm=s, bevel=.0004)
    lib.cyl("hb16_bolt", (XP - .0305, .0112, ZP - .0005), (XP - .0305, .0172, ZP - .0005), .0026, seg=18, edge=.0004, mat="zinc", asm=s)
    # 5 contact of the heater lever, 4 switch of the warning lamp, beside the cover
    e = Asm("hand_brake_switches", "Contact switches of the parking brake", "interior", parent=a, info={"Signal": "Warning lamp, heater blower"}, out=(0, 1, 0))
    lib.box("hb4_switch", 1.0760, 1.0920, -.0335, -.0245, ZF + .0030, ZF + .0300, mat="plastic_black", asm=e, bevel=.0012)
    lib.box("hb4_tongue", 1.0790, 1.0870, -.0294, -.0286, ZF + .0290, ZF + .0370, mat="brass", asm=e, bevel=.0002)
    lib.box("hb5_contact", 1.0530, 1.0700, -.0335, -.0245, ZF + .0030, ZF + .0240, mat="plastic_black", asm=e, bevel=.0012)
    for k in (0, 1):
        lib.box(f"hb5_tongue{k}", 1.0565 + k * .0080, 1.0585 + k * .0080, -.0320, -.0270, ZF + .0230, ZF + .0290, mat="brass", asm=e, bevel=.0002)
    # 27, 28 heater levers with the buttons 33, discs and springs 21..26 on the collar bolt 19: bare strips on edge, red buttons [F BaT-162 no. 143, 144]
    for k, (key, lab, y, bend, end) in enumerate((("heater_lever_L", "Heater lever, left side", .0265, (.0010, 1.0650), (.0005, .9930)), ("heater_lever_R", "Heater lever, right side", .0345, (.0050, 1.0650), (.0143, .9930)))):
        m = Asm(key, lab, "interior", parent=a, info={"Opens": "Warm air from the heat exchangers"}, out=(0, 1, .6))
        out_ = lambda x: float(np.interp(x, [end[1], bend[1], 1.0850], [end[0], bend[0], 0]))                                                        # noqa: E731
        pts = [(.0060, -.0135), (.0190, -.0088), (.0262, -.0072), (.0268, .0012), (.0190, .0025), (.0135, .0050), (.0060, .0130), (-.0220, .0330), (-.0340, .0375), (-.0530, .0415), (-.0730, .0450), (-.0980, .0492), (-.0980, .0422), (-.0730, .0375), (-.0530, .0335), (-.0360, .0290), (-.0260, .0240), (-.0115, .0040), (-.0100, -.0060), (-.0010, -.0145)]
        ob = lib.prism(f"hb27_{k}", round_poly([(XP + p, ZP + q) for p, q in pts], .003, 4), "XZ", y, y + .0020, holes=[lib.circle2d(XP, ZP, .0062, 20), lib.circle2d(XP + PULL[0], ZP + PULL[1], .0016, 12)], mat="steel", asm=m, bevel=.0004)
        for v_ in ob.data.vertices:                          # cranked outwards towards the button
            v_.co.y += out_(v_.co.x)
        yk = lambda x: y + .0010 + out_(x)                                                                                                         # noqa: E731
        p0, p1 = Vector((1.0300, yk(1.0300), ZP + .0405)), Vector((.9930, yk(.9930), ZP + .0465))
        w = (p1 - p0).normalized()                            # rear end of the button to the front
        f = Vector((0, 0, 1)) - w * w.z
        f.normalize()
        sd = f.cross(w)
        sec = [(0, .0066, .0068), (.0012, .0074, .0078), (.0200, .0088, .0100), (.0430, .0104, .0126), (.0450, .0100, .0122)]
        lib.loft(f"hb33_{k}", [[tuple(p0 + w * t + sd * x + f * (z + .0012 * t / .045)) for x, z in T.rounded(b_, h_, 5, 40)] for t, b_, h_ in sec], mat="rosette_red", asm=m, smooth=50, bevel=.0006)
        # white windscreen with three rising arrows on top, label with triangles in front [F]
        sl = (.0126 - .0078) / .0418 + .0012 / .045
        nt = (f - w * sl).normalized()
        o_ = p0 + w * .0250
        ht = float(np.interp(.0250, [.0012, .0200, .0430], [.0078, .0100, .0126])) + .0012 * .0250 / .045
        i = PInk(o_ + f * ht + nt * .0003, tuple(sd * (1 if sd.y > 0 else -1)), tuple((w + f * sl).normalized()), nt)
        seg_ = lambda p, q, t_=.0004: i.poly([(p[0] - (q[1] - p[1]) / math.dist(p, q) * t_, p[1] + (q[0] - p[0]) / math.dist(p, q) * t_), (p[0] + (q[1] - p[1]) / math.dist(p, q) * t_, p[1] - (q[0] - p[0]) / math.dist(p, q) * t_),
                                              (q[0] + (q[1] - p[1]) / math.dist(p, q) * t_, q[1] - (q[0] - p[0]) / math.dist(p, q) * t_), (q[0] - (q[1] - p[1]) / math.dist(p, q) * t_, q[1] + (q[0] - p[0]) / math.dist(p, q) * t_)], "gauge_white")       # noqa: E731
        up_ = [(.0072 * math.sin(q), .0052 - .0072 * (1 - math.cos(q)) * 1.2) for q in np.linspace(-1.1, 1.1, 13)]
        lo_ = [(.0036 * math.sin(q), -.0030 - .0036 * (1 - math.cos(q)) * .9) for q in np.linspace(-1.1, 1.1, 9)]
        for poly in (up_, lo_, [up_[0], lo_[0]], [up_[-1], lo_[-1]]):
            for p, q in zip(poly[:-1], poly[1:]):
                seg_(p, q)
        for x in (-.0026, 0, .0026):
            wave = [(x + .0006 * math.sin(z / .0070 * 2 * math.pi), -.0050 + z) for z in np.linspace(0, .0072, 9)]
            for p, q in zip(wave[:-1], wave[1:]):
                seg_(p, q, .0003)
            i.poly([(x - .0009, .0021), (x + .0009, .0021), (x, .0037)], "gauge_white")
        i.make(f"hb33_mark{k}", m)
        q_ = p0 + w * .04515 + f * .0012
        i = PInk(q_, tuple(sd * (-1 if sd.y > 0 else 1)), tuple(f), w)
        for x0, x1 in ((-.0068, -.0008), (.0008, .0068)):
            i.poly([(x0, -.0050), (x1, -.0050), (x1, .0050), (x0, .0050)], "gauge_white")
        i.make(f"hb33_label{k}", m)
        i = PInk(q_ + w * .0002, tuple(sd * (-1 if sd.y > 0 else 1)), tuple(f), w)
        i.poly([(-.0056, -.0024), (-.0020, -.0024), (-.0038, .0024)], "rosette_red")
        i.poly([(.0056, .0024), (.0020, .0024), (.0038, -.0024)], "rosette_red")
        i.make(f"hb33_arrow{k}", m)
    n = Asm("heater_lever_friction", "Friction discs of the heater levers", "interior", parent=a, info={"Keep": "The levers where they are set"}, out=(0, 1, 0))
    for j, (y0, y1_, r_, mat) in enumerate(((.0239, .0254, .0155, "steel_brushed"), (.0255, .0262, .0100, "steel_dark"), (.0288, .0303, .0155, "steel_brushed"), (.0305, .0320, .0195, "steel_dark"), (.0322, .0337, .0155, "steel_brushed"),
                                         (.0368, .0383, .0155, "steel_brushed"), (.0385, .0400, .0195, "steel_dark"), (.0402, .0414, .0120, "steel_dark"), (.0416, .0428, .0120, "steel_dark"))):
        lib.ring(f"hb21_{j}", (XP, y0, ZP), (XP, y1_, ZP), r_, .0062, seg=36, mat=mat, asm=n)
    lib.cyl("hb19_bolt", (XP, .0301, ZP), (XP, .0522, ZP), .0050, seg=20, edge=.0006, mat="zinc", asm=n)
    T.nut("hb25_nut", (XP, .0430, ZP), (0, 1, 0), .013, n, h=.0065, bore=.0051, nyloc=True)
    boot(a, P0, u, z1, ds, hh)
    under(a, XP, ZP)


PULL = (.0222, -.0030)                                       # hole for the heater's wire pull in the short arm of a heater lever, from the pivot [S]
XP_EQ = (XP + .0480, ZP - .0382)                            # turnbuckle of the parking brake cables (x, z)
HB_BOLTS = ((1.0265, 0), (1.1450, -.0325), (1.1450, .0325))
_Q = np.linspace(0, 2 * math.pi, 96, endpoint=False)


def egg(x0, x1, l0, l1, r0, r1, n=2.6):
    """Oval (x, y) round the hand brake: half widths to the left and to the right, in front and behind."""
    c, s = np.cos(_Q), np.sin(_Q)
    x = (x0 + x1) / 2 + (x1 - x0) / 2 * np.sign(c) * np.abs(c) ** (2 / n)
    f = (x - x0) / (x1 - x0)
    w = np.where(s < 0, -(l0 + (l1 - l0) * f), r0 + (r1 - r0) * f)
    return np.stack([x, .004 + (w - .004) * np.abs(s) ** (2 / n)], -1)


def BOOT_FOOT(g=0.0):
    """Outline of the sleeve's foot on the tunnel (x, y), g outside it; the tunnel carpet is cut to it."""
    return [tuple(p) for p in egg(1.0050 - g, 1.2070 + g, .0500 + g, .0580 + g, .0580 + g, .0640 + g)]


def tub_floor(x, y):
    """Floor of the sleeve's trough: just over the bracket, deeper on the right in front of the heater levers."""
    x, y = np.asarray(x, float), np.asarray(y, float)
    st = lambda u: np.clip(u, 0, 1) ** 2 * (3 - 2 * np.clip(u, 0, 1))                                                                  # noqa: E731
    z = np.maximum(arch(x) + .0035, ZF + .0125)
    z = np.maximum(z, ZF + .0455 - .02 * st((np.abs(x - 1.0845) - .010) / .012) - .02 * st((y - .010) / .006))                     # over the contact bow
    z = z - .0120 * st((y - .0250) / .0060) * st((1.1420 - x) / .012)
    # the tube round the lever runs on as a ridge to the rear wall of the trough [F BaT-162 no. 144]
    zt = ZF + np.interp(x, [1.0570, 1.0720, 1.1120, 1.1320, 1.1570], [.0535, .0520, .0515, .0500, .0465])
    ridge = np.where((np.abs(y) < .0134) & (x > 1.0730), zt - .0134 + np.sqrt(np.maximum(.0134 ** 2 - y ** 2, 0)), 0)
    return np.maximum(np.maximum(z, ridge), ZF + .0125)


def boot(a, P0, u, z1, ds, hh):
    """43 sleeve: foot, wall up to an open rim that rises to the rear, trough with a slot for the heater levers and a tube round the brake lever."""
    d = Asm("hand_brake_boot", "Parking brake sleeve", "interior", parent=a, out=(0, 0, 1))
    foot, rim = np.array(BOOT_FOOT()), egg(1.0205, 1.1570, .0270, .0325, .0430, .0500)
    zr = np.interp(rim[:, 0], [1.0205, 1.0370, 1.0610, 1.0870, 1.1170, 1.1570], [ZF + .0190, ZF + .0315, ZF + .0450, ZF + .0510, ZF + .0540, ZF + .0560])
    ctr = np.array([1.0890, .0060])

    def at(k, g, dz=0.0):
        """Point ring at height k (0 foot, 1 rim), moved g inwards."""
        m = float(np.interp(k, [0, .10, .30, .60, .85, 1], [.05, .14, .24, .47, .76, 1]))
        p = foot + (rim - foot) * m
        r = np.linalg.norm(ctr - p, axis=1, keepdims=True)
        p = p + (ctr - p) / r * g
        z = ZF + .0020 + (zr - ZF - .0020) * k + dz
        return np.column_stack([p, z])

    def rimring(g, dz):
        p = rim + (ctr - rim) / np.linalg.norm(ctr - rim, axis=1, keepdims=True) * g
        return np.column_stack([p, zr + dz])
    flat = lambda p, z: np.column_stack([p, np.full(len(p), z)])                                                                        # noqa: E731
    inside = rimring(.0062, 0)[:, :2]
    fl = np.minimum(tub_floor(inside[:, 0], inside[:, 1]), zr - .0015)
    secs = [flat(foot, ZF - .0008), flat(foot, ZF + .0014), at(0, .0010, .0008), at(.12, 0), at(.30, 0), at(.50, 0), at(.70, 0), at(.88, 0), rimring(0, -.0010), rimring(.0008, .0006), rimring(.0022, .0010), rimring(.0036, .0004), rimring(.0044, -.0014),
            np.column_stack([rimring(.0056, 0)[:, :2], (fl + zr) / 2]), np.column_stack([inside, fl]), np.column_stack([inside, fl - .0016]), np.column_stack([rimring(.0036, 0)[:, :2], np.minimum(fl - .0004, zr - .0050)]),
            at(.80, .0024), at(.60, .0024), at(.40, .0024), at(.20, .0024), at(.02, .0040), flat(at(0, .0050)[:, :2], ZF - .0008)]
    lib.loft("hb43_boot", [[tuple(p) for p in q] for q in secs + [secs[0]]], mat="rubber", asm=d, smooth=60, cap=False)
    # trough with its openings
    X, Y = np.meshgrid(np.linspace(1.0210, 1.1570, 100), np.linspace(-.0340, .0500, 70), indexing="ij")
    G = np.stack([X, Y, tub_floor(X, Y)], -1)
    sh = Sheet.patch(G, np.broadcast_to(np.array([0, 0, 1.0]), G.shape)).cut(region([tuple(p) for p in inside], "XY", grow=.0004))
    sh = sh.without(region(round_poly([(1.0590, .0243), (1.1240, .0243), (1.1240, .0408), (1.0590, .0408)], .006, 5), "XY")).without(region(round_poly([(1.0170, -.0116), (1.0745, -.0116), (1.0745, .0116), (1.0170, .0116)], .003, 4), "XY"))
    sh.solid("hb43_trough", "rubber", d, thick=.0014, flange=.0010)
    lib.tube("hb43_crease", [(x, y, float(tub_floor(x, y)) + .0002) for x, y in [(1.1000 + .0190 * c, -.0205 + .0026 * s) for c, s in ((-1, 0), (-.9, .8), (0, 1), (.9, .8), (1, 0), (.9, -.8), (0, -1), (-.9, -.8), (-1, 0))]], .0009, seg=8, fillet=.002, mat="rubber", asm=d)
    # tube round the lever: taller than wide, with a small step
    t = np.array([-.0120, .0040, .0300, .0540, .0546, .0800, .0985, .0998])
    ex = np.interp(t, [.03, .06, .10], [.0072, .0045, .0024]) - np.where(t > .0543, .0005, 0) - np.where(t > .099, .0006, 0)
    wd = np.interp(t, [-.012, .02, .054, .0546, .1], [.0150, .0132, .0130, .0125, .0122]) - np.where(t > .099, .0006, 0)
    ov = lambda q, b, w_: [tuple(P0 + u * q + Vector((0, 1, 0)) * x + z1 * z) for x, z in T.rounded(w_, b, 2.6, 40)]                             # noqa: E731
    H = np.interp(t, ds, hh)
    tb = walls("hb43_tube", [ov(q, h + e, w_) for q, h, e, w_ in zip(t, H, ex, wd)], [ov(q, h + e - .0014, w_ - .0014) for q, h, e, w_ in zip(t, H, ex, wd)], "rubber", d, smooth=60)
    T.safe_cut(tb, [lib.box("c", 1.0730, 1.1470, -.0300, .0300, ZF, ZF + .0448)], keep=.1)
    # bulge over the end of the collar bolt [F]
    lib.loft("hb43_bulge", [[(XP + x, y, ZP - .0030 + z) for x, z in T.rounded(ax, az, 4, 36)] for y, ax, az in ((.0535, .0135, .0160), (.0590, .0130, .0150), (.0604, .0115, .0135))], mat="rubber", asm=d, smooth=50)


def under(a, XP, ZP):
    """34 fork, 42 turnbuckle, 45 cables with their ends: under the lever in the tunnel."""
    b = Asm("hand_brake_equaliser", "Turnbuckle of the parking brake cables", "interior", parent=a, info={"Shares": "The pull between both cables"}, out=(0, 0, -1))
    c = Vector((XP, 0, ZP - .0280))
    for s in (-1, 1):
        lib.prism(f"hb8_ear{s}", [(XP - .0120, ZP - .0100), (XP + .0120, ZP - .0100), (c.x + .0070, c.z - .0070), (c.x - .0070, c.z - .0070)], "XZ", *sorted((s * .0070, s * .0095)), mat="black_paint", asm=b, bevel=.0004)
        lib.prism(f"hb34_fork{s}", [(c.x - .0070, c.z - .0060), (c.x + .0400, c.z - .0092), (c.x + .0450, c.z - .0002), (c.x - .0020, c.z + .0070)], "XZ", *sorted((s * .0040, s * .0062)), mat="zinc_yellow", asm=b, bevel=.0004)
    lib.cyl("hb35_bolt", (c.x, -.0112, c.z), (c.x, .0112, c.z), .0040, seg=20, edge=.0005, mat="zinc", asm=b)
    lib.lathe("hb36_clip", [(.0036, 0), (.0066, 0), (.0066, .0009), (.0036, .0009)], origin=(c.x, .0100, c.z), axis=(0, 1, 0), seg=28, closed=True, mat="steel_dark", asm=b)
    e = Vector((XP_EQ[0], 0, XP_EQ[1]))
    lib.box("hb42_plate", e.x - .0070, e.x + .0070, -.0270, .0270, e.z - .0022, e.z + .0022, mat="zinc_yellow", asm=b, bevel=.0006)
    lib.cyl("hb41_bolt", (e.x, 0, e.z - .0110), (e.x, 0, e.z + .0110), .0030, seg=16, edge=.0005, mat="zinc", asm=b)
    lib.box("hb34_neck", e.x - .0110, e.x - .0040, -.0061, .0061, e.z + .0023, e.z + .0100, mat="zinc_yellow", asm=b, bevel=.0006)
    return e


def build():
    gear_lever()
    shift_sleeves(shift_rod())
    hand_brake()
