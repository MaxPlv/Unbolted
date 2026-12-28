"""Porsche 911 SC (1983, USA), gearbox 915/63: shafts, gears, synchronisers, bearings, selector rods and forks, differential.

Catalogue sections 303-10, 303-15, 304-00, 305-00 and 302-05/5-10, 14-20. Frame: spec.py (engine frame), x', z' from the axis of the differential as in gearbox_case.py.
s below = distance forward from the joint case / gear housing.
Teeth [P]: 11/35, 18/33, 23/29, 26/26, 28/22, final drive 8/31; shafts 77 mm apart. Differential [P: Drexler sheet for the 930/915 housing].
The order and the widths come from a photograph of the assembled gear set, set 6 % closer together so that the front bearings (20 mm wide) stand in the front wall of the housing.
"""
import math

import numpy as np
from mathutils import Vector

from carkit import lib
from . import kit as T
from .engine_case import T_asm, gear
from .gearbox_case import C, FF, IDLER, PLATE, ROD5, RODS, Y_ROD, YZ, Z_ROD, ZM, ZP, XF, groot, X_LEVER
from .spec import SHAFT_DIST, X_DIFF as XD, Z_DIFF as ZD

X = lambda s: XF - s                                                                     # noqa: E731
STEEL, GEAR, RAW = "steel_brushed", "steel_gear", "steel_forged"
FWD = (-1, 0, 0)
S4, S43, S3, S2, S12, S1, SB, S5 = (26.0, 44.7), 62.9, (81.2, 99.9), (101.7, 118.6), 137.8, (157.0, 178.5), (179.6, 199.4), (202.2, 219.6)      # mm: 4th, sleeve 3/4, 3rd, 2nd, sleeve 1/2, 1st, front bearings, 5th
mm = lambda s: s / 1000                                                                  # noqa: E731


def lat(name, prof, z, asm, mat=STEEL, y=0.0, closed=True, seg=64, smooth=35):
    """Turned part round a shaft: profile (r, s) in metres."""
    return lib.lathe(name, prof, origin=C(XF, y, z), axis=FWD, seg=seg, closed=closed, mat=mat, asm=asm, smooth=smooth)


def ringp(ri, ro, a, b, e=.0005):
    return [(ri, a), (ro - e, a), (ro, a + e), (ro, b - e), (ro - e, b), (ri, b)]


def pair(z1, z2):
    """Module and radii (tip, root) of both wheels of one pair on the fixed shaft distance."""
    m = 2 * SHAFT_DIST / (z1 + z2)
    return [(m * z / 2 + .85 * m, m * z / 2 - 1.0 * m) for z in (z1, z2)]


def wheel(name, s, zc, z, rr, bore, up, hand, asm, y=0.0, mat=GEAR):
    """Helical wheel between s = (a, b) mm; up: the partner stands above (True) or below; hand +1 on the main shaft, -1 on the pinion shaft."""
    w = mm(s[1] - s[0])
    d = (0, 0, 1 if up else -1)
    return gear(name, C(X(mm(s[0])), y, zc), FWD, z, rr[0], rr[1], 0, w, asm, mat, helix=hand * w * .55 / ((rr[0] + rr[1]) / 2 + .0002), bore=bore, steps=6, at=(d, .5 if hand > 0 else 0))


def arc_ring(name, ri, ro, a, b, zc, gap, turn, asm, mat, y=0.0, n=60):
    """Split ring: gap in radians, centred on angle turn."""
    th = np.linspace(turn + gap / 2, turn + 2 * math.pi - gap / 2, n)
    return lib.loft(name, [[C(X(s), y + r * math.cos(t), zc + r * math.sin(t)) for r, s in ((ri, a), (ro, a), (ro, b), (ri, b))] for t in th], mat=mat, asm=asm, smooth=35)


def synchro(p, s, d, zc, asm, y=0.0):
    """Porsche ring synchroniser on the neck of a loose wheel: split ring, two brake bands with stop and block, lock ring. s - face of the dog teeth (m), d - direction of the sleeve."""
    o = lambda a, b: tuple(sorted((s + d * a, s + d * b)))                                # noqa: E731
    arc_ring(p + "_ring", .0322, .0374, *o(.0004, .0060), zc, .10, 1.2, asm, STEEL, y)
    arc_ring(p + "_band0", .0294, .0319, *o(.0007, .0057), zc, math.pi + .12, .30, asm, RAW, y, 30)
    arc_ring(p + "_band1", .0294, .0319, *o(.0007, .0057), zc, math.pi + .22, .30 + math.pi, asm, RAW, y, 30)
    for k, q in enumerate((.30 + math.pi / 2, .30 - math.pi / 2)):
        u, v = Vector((0, math.cos(q), math.sin(q))), Vector((0, -math.sin(q), math.cos(q)))
        c = Vector(C(X((s + d * .0032)), y, zc)) + u * .0306
        lib.loft(f"{p}_block{k}", [[tuple(c + v * a * (.0014 + .0006 * k) + u * b * .0013 + Vector((e, 0, 0))) for a, b in ((-1, -1), (1, -1), (1, 1), (-1, 1))] for e in (-.0024, .0024)], mat=STEEL, asm=asm)
    arc_ring(p + "_lock", .0291, .0340, *o(.0063, .0073), zc, .30, 1.2, asm, STEEL, y)


def neck(p, s, d, zc, asm, dog=36, y=0.0, bore=.0227, end=.0077):
    """Dog teeth and synchroniser neck of a loose wheel, from its side face s (m) towards the sleeve."""
    a = s if d > 0 else s - .0046
    gear(p + "_dog", C(X(a), y, zc), FWD, dog, .0388, .0362, 0, .0046, asm, GEAR, bore=bore)
    b0, b1 = sorted((s + d * .0046, s + d * (.0046 + end)))
    lat(p + "_neck", ringp(bore, .0289, b0, b1), zc, asm, GEAR, y)


def needles(name, a, b, zc, asm, ri=.0202, ro=.0225, n=26, y=0.0):
    """Needle cage: two rims and the needles."""
    lat(name + "_c0", ringp(ri, ro - .0002, a, a + .0022, .0002), zc, asm, STEEL, y)
    lat(name + "_c1", ringp(ri, ro - .0002, b - .0022, b, .0002), zc, asm, STEEL, y)
    lat(name + "_c2", ringp(ri + .0003, ro - .0008, a + .0020, b - .0020, .0002), zc, asm, RAW, y)
    for k in range(n):
        q = 2 * math.pi * k / n
        r = (ri + ro) / 2
        lib.cyl(f"{name}_n{k}", C(X(a + .0024), y + r * math.cos(q), zc + r * math.sin(q)), C(X(b - .0024), y + r * math.cos(q), zc + r * math.sin(q)), (ro - ri) / 2, seg=8, mat=STEEL, asm=asm)


def balls(name, a, b, zc, ri, ro, asm, n, flange=None):
    """Four-point ball bearing: split inner ring, outer ring with a snap flange."""
    m, w, c = (ri + ro) / 2, b - a, (a + b) / 2
    rb = min(w * .36, (ro - ri) * .30)
    h = rb * .62
    out = [(m + h, a), (ro - .0006, a), (ro, a + .0006)]
    if flange:
        out += [(ro, flange[1]), (flange[0], flange[1]), (flange[0], flange[2]), (ro - .0002, flange[2])]
    out += [(ro - .0002 if flange else ro, b - .0006), (ro - .0008, b), (m + h, b), (m + rb * .98, c)]
    lat(name + "_out", out, zc, asm, seg=72)
    lat(name + "_in0", [(ri, a), (m - h, a), (m - rb * .98, c - .0001), (ri, c - .0001)], zc, asm)
    lat(name + "_in1", [(ri, c + .0001), (m - rb * .98, c + .0001), (m - h, b), (ri, b)], zc, asm)
    for k in range(n):
        q = 2 * math.pi * k / n
        lib.sphere(f"{name}_b{k}", C(X(c), m * math.cos(q), zc + m * math.sin(q)), rb, seg=18, rings=10, mat=STEEL, asm=asm)


def rollers(name, a, b, zc, ri, ro, asm, n):
    m, w = (ri + ro) / 2, b - a
    h = (ro - ri) * .24
    lat(name + "_out", [(m + h, a), (ro - .0008, a), (ro, a + .0008), (ro, b - .0008), (ro - .0008, b), (m + h, b)], zc, asm, seg=72)
    lat(name + "_in", [(ri, a), (m - h * .4, a), (m - h * .4, a + w * .16), (m - h, a + w * .16), (m - h, b - w * .16), (m - h * .4, b - w * .16), (m - h * .4, b), (ri, b)], zc, asm)
    for k in range(n):
        q = 2 * math.pi * k / n
        lib.cyl(f"{name}_r{k}", C(X(a + w * .18), m * math.cos(q), zc + m * math.sin(q)), C(X(b - w * .18), m * math.cos(q), zc + m * math.sin(q)), min(h * .97, m * math.sin(math.pi / n) * .94), seg=14, mat=STEEL, asm=asm)


def star(c, R, pts, rl, n=144, soft=5):
    """Plate outline: disc R with ears of radius rl round pts."""
    out = []
    for k in range(n):
        t = 2 * math.pi * k / n
        d, r = np.array((math.cos(t), math.sin(t))), R
        for p in pts:
            q = np.array(p) - np.array(c)
            s = q @ d
            h2 = rl * rl - (q @ q - s * s)
            if h2 > 0 and s > 0:
                r = max(r, s + math.sqrt(h2))
        out.append(r)
    out = np.array(out)
    for _ in range(soft):
        out = np.maximum((np.roll(out, 1) + 2 * out + np.roll(out, -1)) / 4, 0)
    return [(c[0] + r * math.cos(2 * math.pi * k / n), c[1] + r * math.sin(2 * math.pi * k / n)) for k, r in enumerate(out)]


def spline_piece(name, a, b, zc, r, n, asm, mat=RAW, depth=.0016):
    T.splined(name, C(X(a), 0, zc), C(X(b), 0, zc), r, n, asm, mat, depth)


# --------------------------------------------------------------------------------------------------- main shaft
def main_shaft():
    g = groot()
    a = T_asm("main_shaft", "Main shaft", g, {"First gear": "11 teeth, cut on the shaft"}, FWD)
    lat("ms_rear", [(0, -.3270), (.0070, -.3270), (.0075, -.3262), (.0075, -.3170), (.0100, -.3150)] + [(.0100, -.2760), (.0128, -.2740), (.0128, -.2280), (.0118, -.2260), (.0118, -.0480), (.0140, -.0460), (.0140, -.0300), (.0149, -.0296),
                    (.0149, .0072), (.0160, .0074), (.0160, .1186), (.0177, .1190), (.0177, .1570), (.0150, .1572), (.0150, .1784), (.0149, .1800), (.0149, .1996), (.0138, .2000), (.0138, .2338), (.0108, .2342), (.0108, .2510), (.0098, .2520), (0, .2520)], ZM, a, RAW, closed=False)
    spline_piece("ms_sp_clutch", -.3150, -.2790, ZM, .0115, 20, a, depth=.0013)
    spline_piece("ms_sp_main", .0076, .1186, ZM, .0175, 14, a)
    spline_piece("ms_sp_front", .2010, .2336, ZM, .0148, 14, a)
    p1 = pair(11, 35)[0]
    gear("ms_first", C(X(mm(S1[0])), 0, ZM), FWD, 11, p1[0], p1[1], 0, mm(S1[1] - S1[0]), a, GEAR, helix=mm(S1[1] - S1[0]) * .50 / .0184, steps=7, at=((0, 0, -1), .5), sub=2)
    T.thread("ms_thread", C(X(.2370), 0, ZM), C(X(.2505), 0, ZM), .0106, a, STEEL)
    b = T_asm("main_spacer", "Main shaft spacer", a, None, (1, 0, 0))
    lat("ms_1a", ringp(.0180, .0225, .1190, .1360), ZM, b, STEEL)
    b = T_asm("gear2_main", "Second gear, driving", a, {"Teeth": "18"}, (1, 0, 0))
    wheel("g2m", S2, ZM, 18, pair(18, 33)[0], .0177, False, 1, b)
    lat("ms_w3", ringp(.0178, .0290, .1001, .1015, .0003), ZM, b, STEEL)
    b = T_asm("gear3_main", "Third gear, driving", a, {"Teeth": "23", "Runs on": "needle bearing"}, (1, 0, 0))
    wheel("g3m", S3, ZM, 23, pair(23, 29)[0], .0227, False, 1, b)
    neck("g3m", mm(S3[0]), -1, ZM, b)
    lat("g3_bush", ringp(.0177, .0201, .0720, .0998, .0003), ZM, b, STEEL)
    needles("g3_nb", .0780, .0995, ZM, b)
    synchro("g3_sy", mm(S3[0]) - .0046, -1, ZM, b)
    b = T_asm("hub34", "Third and fourth gear hub", a, None, (1, 0, 0))
    hub(b, "h34", mm(S43), ZM, .0177)
    b = T_asm("sleeve34", "Third and fourth gear sleeve", a, None, (1, 0, 0))
    sleeve(b, "s34", mm(S43), ZM)
    b = T_asm("gear4_main", "Fourth gear, driving", a, {"Teeth": "26", "Runs on": "needle bearing"}, (1, 0, 0))
    wheel("g4m", S4, ZM, 26, pair(26, 26)[0], .0227, False, 1, b)
    neck("g4m", mm(S4[1]), 1, ZM, b)
    lat("g4m_hub", ringp(.0227, .0295, .0185, mm(S4[0]) + .001), ZM, b, GEAR)
    lat("g4_bush", ringp(.0177, .0201, .0090, .0540, .0003), ZM, b, STEEL)
    needles("g4_nb", .0230, .0450, ZM, b)
    synchro("g4_sy", mm(S4[1]) + .0046, 1, ZM, b)
    lat("g4_w16", ringp(.0177, .0290, .0074, .0089, .0003), ZM, b, STEEL)
    b = T_asm("gear5_main", "Fifth gear, driving", a, {"Teeth": "28"}, FWD)
    wheel("g5m", S5, ZM, 28, pair(28, 22)[0], .0149, False, 1, b)
    b = T_asm("reverse_main", "Reverse gear, driving", a, None, FWD)
    d = Vector((0, IDLER[0], IDLER[1] - ZM)).normalized()
    gear("rev_m", C(X(.2212), 0, ZM), FWD, 14, .0218, .0163, 0, .0135, b, GEAR, bore=.0149, at=(tuple(d), .5))
    b = T_asm("main_nut", "Main shaft nut", a, None, FWD)
    T.castle("ms_nut26", C(X(.2349), 0, ZM), FWD, .0300, b, STEEL, h=.0140, bore=.0108, slots=6, stud=0)
    lib.cyl("ms_pin25", C(X(.2465), 0, ZM - .0130), C(X(.2465), 0, ZM + .0130), .0019, seg=14, mat=STEEL, asm=b)


def hub(a, p, s, zc, bore):
    """Hub with three arms that carry the sleeve (12, 41)."""
    lat(p + "_c", ringp(bore, .0286, s - .0054, s + .0054), zc, a, GEAR)
    for k in range(3):
        q = 2 * math.pi * k / 3 + .4
        u, v = Vector((0, math.cos(q), math.sin(q))), Vector((0, -math.sin(q), math.cos(q)))
        o = Vector(C(X(s), 0, zc))
        lib.loft(f"{p}_arm{k}", [[tuple(o + u * r + v * f * w + Vector((g * h, 0, 0))) for f, g in ((-1, -1), (1, -1), (1, 1), (-1, 1))] for r, w, h in ((.0270, .0095, .0052), (.0376, .0105, .0052), (.0378, .0115, .0100), (.0389, .0117, .0100))], mat=GEAR, asm=a, smooth=30)


def sleeve(a, p, s, zc):
    """Sliding sleeve: inner dog teeth, groove for the fork."""
    w = .0105
    lat(p + "_b", [(.0408, s - w), (.0455, s - w), (.0465, s - w + .0010), (.0465, s - .0042), (.0425, s - .0042), (.0425, s + .0042), (.0465, s + .0042), (.0465, s + w - .0010), (.0455, s + w), (.0408, s + w)], zc, a, GEAR, seg=96)
    n = 36
    prof = []
    for i in range(n * 4):
        prof.append((.0393 if i % 4 in (0, 1) else .0409, 2 * math.pi * (i + .5) / (n * 4)))
    f = lambda x, r0=None: [C(X(x), (r0 or r) * math.cos(q), zc + (r0 or r) * math.sin(q)) for r, q in prof]      # noqa: E731
    lib.loft(p + "_t", [f(s - w), f(s + w), f(s + w, .0414), f(s - w, .0414), f(s - w)], cap=False, mat=GEAR, asm=a, smooth=30)


# --------------------------------------------------------------------------------------------------- bearings with plates
def bearings():
    g = groot()
    a = T_asm("main_bearings_rear", "Main shaft rear bearings", g, {"Size": "30 x 62 x 16 mm"}, FWD)
    balls("mb18", -.0115, .0036, ZM, .0150, .0309, a, 11, (.0340, .0005, .0036))
    rollers("mb19", -.0290, -.0128, ZM, .0150, .0309, a, 13)
    T.nut("mb20", C(X(-.0294), 0, ZM), (1, 0, 0), .0400, a, STEEL, h=.0130, bore=.0140)
    a = T_asm("pinion_bearings_rear", "Pinion shaft rear bearings", g, None, FWD)
    rollers("pb28", -.0305, -.0095, ZP, .0186, .0414, a, 14)
    balls("pb29", -.0090, .0036, ZP, .0186, .0414, a, 14, (.0435, .0005, .0036))
    a = T_asm("bearing_plates", "Bearing retainer plates", g, None, FWD)
    A, B = PLATE[:4], PLATE[4:]
    ho = lambda P: [lib.circle2d(y, ZD + z, .0043, 16) for y, z in P]                    # noqa: E731
    lib.prism("bp17", YZ(star((0, ZM), .0385, A, .0085)), "YZ", XD + X(.0076), XD + X(.0037), holes=ho(A) + [lib.circle2d(0, ZD + ZM, .0305, 48)], mat="zinc", asm=a, bevel=.0004)
    lib.prism("bp30", YZ(star((0, ZP), .0480, B, .0085)), "YZ", XD + X(.0076), XD + X(.0037), holes=ho(B) + [lib.circle2d(0, ZD + ZP, .0395, 56)], mat="zinc", asm=a, bevel=.0004)
    for k, (y, z) in enumerate(PLATE):
        T.nut(f"bp_nut{k}", C(X(.0076), y, z), FWD, .0130, a, "zinc_yellow", h=.0065, bore=.0040, washer=.0066)
    out = star((0, ZM), .0395, A, .0085), star((0, ZP), .0485, B, .0085)
    c = (0, (ZM + ZP) / 2)
    from .gearbox_case import radial
    R = np.maximum(radial(out[0], c, 200) if inside(c, out[0]) else 0, radial(out[1], c, 200))
    R = np.maximum(R, [ray_far(c, q, out[0]) for q in np.linspace(0, 2 * math.pi, 200, endpoint=False)])
    o47 = [(c[0] + r * math.cos(q), c[1] + r * math.sin(q)) for r, q in zip(R, np.linspace(0, 2 * math.pi, 200, endpoint=False))]
    lib.prism("bp47", YZ(o47), "YZ", XD + X(.0004), XD + X(.0001), holes=ho(PLATE) + [lib.circle2d(0, ZD + ZM, .0345, 48), lib.circle2d(0, ZD + ZP, .0416, 56)][:2], mat=STEEL, asm=a)
    for k, (key, lab, zc) in enumerate((("main_bearing_front", "Main shaft front bearing", ZM), ("pinion_bearing_front", "Pinion shaft front bearing", ZP))):
        a = T_asm(key, lab, g, {"Size": "30 x 62 x 20 mm"}, FWD)
        rollers(f"fb{k}", mm(SB[0]), mm(SB[1]), zc, .0150, .0309, a, 13)
        arc_ring(f"fb{k}_sp62", .0305, .0322, .1806, .1822, zc, .25, 1.5, a, STEEL)
        arc_ring(f"fb{k}_sb68", .0296, .0310, .1995, .2010, zc, .25, 1.5, a, STEEL)


def ray_far(c, t, P):
    best = 0.0
    d = (math.cos(t), math.sin(t))
    for (ax, ay), (bx, by) in zip(P, P[1:] + P[:1]):
        ax, ay, bx, by = ax - c[0], ay - c[1], bx - c[0], by - c[1]
        ex, ey = bx - ax, by - ay
        den = d[0] * ey - d[1] * ex
        if abs(den) > 1e-12:
            s, u = (ax * ey - ay * ex) / den, (ax * d[1] - ay * d[0]) / den
            if 0 <= u <= 1 and s > best:
                best = s
    return best


def inside(c, P):
    k = False
    for (ax, ay), (bx, by) in zip(P, P[1:] + P[:1]):
        if (ay > c[1]) != (by > c[1]) and c[0] < (bx - ax) * (c[1] - ay) / (by - ay) + ax:
            k = not k
    return k


# --------------------------------------------------------------------------------------------------- pinion shaft
def bevel(name, st, z, asm, mat, fr, closed=None, turn0=0.0):
    """Bevel wheel from stations (r_tip, a_tip, r_root, a_root, turn): r from the axis, a along it; fr(r, a, angle) -> point. closed: list of plain (r, a) rings that complete the body."""
    n = z * 8
    lev = [0, 0, .55, 1, 1, 1, .55, 0]
    ang = [2 * math.pi * (i / n) + turn0 for i in range(n)]
    secs = [[fr(rr + (rt - rr) * lev[i % 8], ar + (at - ar) * lev[i % 8], q + tn) for i, q in enumerate(ang)] for rt, at, rr, ar, tn in st]
    if closed:
        tn = st[-1][4]
        secs += [[fr(r, a, q + tn * (1 - (k + 1) / len(closed))) for q in ang] for k, (r, a) in enumerate(closed)] + [secs[0]]
        return lib.loft(name, secs, cap=False, mat=mat, asm=asm, smooth=30)
    return lib.loft(name, secs, mat=mat, asm=asm, smooth=30)


def pinion_shaft():
    g = groot()
    a = T_asm("pinion_shaft", "Pinion shaft", g, {"Final drive pinion": "8 teeth"}, FWD)
    fr = lambda r, x, q: C(x, r * math.cos(q), ZP + r * math.sin(q))                     # noqa: E731
    st = []
    for k in range(9):
        t = k / 8
        x = -.0666 - .0290 * t
        rt = .0228 + (.0301 - .0228) * t
        st.append((rt, x, rt - .0061 - .0010 * t, x, .95 * t))
    bevel("ps_head", st, 8, a, GEAR, fr, turn0=PHASE)
    lat("ps_shaft", [(0, -.0680), (.0165, -.0680), (.0185, -.0394), (.0225, -.0392), (.0225, -.0308), (.0185, -.0306), (.0185, .0072), (.0164, .0074), (.0164, .1520), (.0177, .1524), (.0177, .1784), (.0149, .1788), (.0149, .2340),
                     (.0132, .2344), (.0132, .2583), (.0118, .2586), (.0118, .2735), (.0106, .2745), (0, .2745)], ZP, a, RAW, closed=False)
    spline_piece("ps_sp", .0076, .1518, ZP, .0179, 14, a)
    spline_piece("ps_sp2", .2350, .2581, ZP, .0142, 14, a)
    b = T_asm("gear4_pinion", "Fourth gear, driven", a, {"Teeth": "26"}, FWD)
    wheel("g4p", (S4[0], S4[1] - .8), ZP, 26, pair(26, 26)[1], .0181, True, -1, b)
    lat("ps_sp0", ringp(.0181, .0240, .0040, .0258), ZP, b, STEEL)
    b = T_asm("pinion_spacer", "Pinion shaft spacer", a, None, FWD)
    lat("ps_32", ringp(.0181, .0220, .0442, .0816), ZP, b, STEEL)
    b = T_asm("gear3_pinion", "Third gear, driven", a, {"Teeth": "29"}, FWD)
    wheel("g3p", (S3[0] + .6, S3[1] - 1.4), ZP, 29, pair(23, 29)[1], .0181, True, -1, b)
    lat("ps_34", ringp(.0181, .0300, .0987, .1012, .0003), ZP, b, STEEL)
    b = T_asm("gear2_pinion", "Second gear, driven", a, {"Teeth": "33", "Runs on": "needle bearing"}, FWD)
    wheel("g2p", S2, ZP, 33, pair(18, 33)[1], .0227, True, -1, b)
    neck("g2p", mm(S2[1]), 1, ZP, b)
    lat("g2_bush", ringp(.0181, .0201, .1014, .1300, .0003), ZP, b, STEEL)
    needles("g2_nb", .1020, .1230, ZP, b)
    synchro("g2_sy", mm(S2[1]) + .0046, 1, ZP, b)
    b = T_asm("hub12", "First and second gear hub", a, None, FWD)
    hub(b, "h12", mm(S12), ZP, .0181)
    b = T_asm("sleeve12", "First and second gear sleeve", a, None, FWD)
    sleeve(b, "s12", mm(S12), ZP)
    b = T_asm("gear1_pinion", "First gear, driven", a, {"Teeth": "35", "Runs on": "needle bearing"}, FWD)
    p1 = pair(11, 35)[1]
    w = mm(S1[1] - S1[0]) - .0010
    gear("g1p", C(X(mm(S1[0])), 0, ZP), FWD, 35, p1[0], p1[1], 0, w, b, GEAR, helix=-w * .50 / .0586, bore=.0227, steps=6, at=((0, 0, 1), 0))
    neck("g1p", mm(S1[0]), -1, ZP, b)
    lat("g1_bush", ringp(.0179, .0201, .1460, .1782, .0003), ZP, b, STEEL)
    needles("g1_nb", .1550, .1770, ZP, b)
    synchro("g1_sy", mm(S1[0]) - .0046, -1, ZP, b)
    b = T_asm("gear5_pinion", "Fifth gear, driven", a, {"Teeth": "22", "Runs on": "needle bearing"}, FWD)
    wheel("g5p", S5, ZP, 22, pair(28, 22)[1], .0227, True, -1, b)
    neck("g5p", mm(S5[1]), 1, ZP, b, bore=.0227, end=.0077)
    lat("g5_bush", ringp(.0150, .0201, .2020, .2340, .0003), ZP, b, STEEL)
    needles("g5_nb", .2030, .2250, ZP, b)
    synchro("g5_sy", mm(S5[1]) + .0046, 1, ZP, b)
    for k in range(2):
        lat(f"g5_w46_{k}", ringp(.0150, .0290, .2003 + k * .0008, .2010 + k * .0008, .0002), ZP, b, STEEL)
    b = T_asm("guide_sleeve", "Fifth and reverse guide sleeve", a, None, FWD)
    lat("gs_cup", [(.0144, .2375), (.0215, .2375), (.0215, .2460), (.0345, .2510), (.0345, .2380), (.0372, .2380), (.0372, .2700), (.0360, .2715), (.0345, .2715), (.0335, .2705), (.0335, .2590), (.0220, .2585), (.0144, .2585)], ZP, b, GEAR)
    for k in range(10):                                                                  # ten broad lugs guide the sliding wheel
        q = 2 * math.pi * k / 10
        u, v, o = Vector((0, math.cos(q), math.sin(q))), Vector((0, -math.sin(q), math.cos(q))), Vector(C(0, 0, ZP))
        lib.loft(f"gs_lug{k}", [[tuple(o + u * r + v * f * w + Vector((X(s), 0, 0))) for f, r, w in ((-1, .0365, .0088), (1, .0365, .0088), (1, .0403, .0082), (0, .0410, 0), (-1, .0403, .0082))] for s in (.2382, .2712)], mat=GEAR, asm=b, smooth=30)
    b = T_asm("sliding_gear", "Fifth and reverse sliding gear", a, None, FWD)
    lat("sg_b", [(.0412, .2380), (.0440, .2380), (.0440, .2410), (.0428, .2410), (.0428, .2462), (.0440, .2462), (.0440, .2476), (.0418, .2478), (.0418, .2604), (.0412, .2604)], ZP, b, GEAR, seg=96)
    gear("sg_t", C(X(.2475), 0, ZP), FWD, 32, .0460, .0415, 0, .0130, b, GEAR, bore=.0413)
    b = T_asm("pinion_nut", "Pinion shaft nut", a, None, FWD)
    lat("pn_col", ringp(.0119, .0175, .2587, .2605), ZP, b, STEEL)
    T.nut("pn_51", C(X(.2605), 0, ZP), FWD, .0300, b, STEEL, h=.0120, bore=.0118)


def idler():
    g = groot()
    a = T_asm("reverse_idler", "Reverse idler gear", g, {"Turns": "on two needle bearings"}, FWD)
    y, z = IDLER
    d = -Vector((0, y, z - ZM)).normalized()
    gear("ri_a", C(X(.2250), y, z), FWD, 21, .0328, .0268, 0, .0115, a, GEAR, bore=.0128, at=(tuple(d), 0))
    lat("ri_n", ringp(.0128, .0190, .2360, .2612), z, a, GEAR, y)
    gear("ri_b", C(X(.2605), y, z), FWD, 21, .0328, .0268, 0, .0130, a, GEAR, bore=.0128)
    needles("ri_n0", .2262, .2470, z, a, .0100, .0127, 16, y)
    needles("ri_n1", .2492, .2720, z, a, .0100, .0127, 16, y)
    lat("ri_56", ringp(.0100, .0120, .2473, .2489, .0002), z, a, STEEL, y)
    lat("ri_54", ringp(.0100, .0170, .2737, .2752, .0002), z, a, STEEL, y)
    lat("ri_58", ringp(.0100, .0190, .2234, .2248, .0002), z, a, STEEL, y)
    b = T_asm("idler_shaft", "Reverse idler shaft", g, None, FWD)
    lat("ri_53", [(0, .2208), (.0090, .2208), (.0098, .2214), (.0098, .2216), (.0085, .2217), (.0085, .2230), (.0098, .2231), (.0098, .2753), (.0135, .2755), (.0135, .2778), (.0076, .2780), (.0076, .2895), (.0068, .2905), (0, .2905)], z, b, STEEL, y, closed=False)
    lib.lathe("ri_59", [(.0092 + .0010 * math.cos(q), .22235 + .0008 * math.sin(q)) for q in np.linspace(0, 2 * math.pi, 10, endpoint=False)], origin=C(XF, y, z), axis=FWD, seg=40, closed=True, mat="rubber", asm=b, smooth=80)


# --------------------------------------------------------------------------------------------------- rods and forks 304-00
def fork(key, lab, s, c, rod, r_in, asm, span=82, thick=.0070, tail=0, turn=0.0, flip=1, bl=.0230, el=.0095):
    a = T_asm(key, lab, asm, None, (0, 1, 0))
    c, rod = np.array(c), np.array(rod)
    q0 = math.atan2(*(rod - c)[::-1])
    P, secs = [], []
    for t in np.linspace(-span, span, 30):
        q = q0 + math.radians(t)
        f = 1 - (abs(t) / span) ** 3 * .55
        ro = r_in + .0050 + .0055 * f
        h = thick / 2
        secs.append([C(X(s) + e, c[0] + r * math.cos(q), c[1] + r * math.sin(q)) for r, e in ((r_in, -h * .62), (r_in, h * .62), (r_in + .0042, h), (ro, h), (ro, -h), (r_in + .0042, -h))])
    P.append(lib.loft(key + "_arc", secs))
    u = (rod - c) / np.linalg.norm(rod - c)
    v = np.array((-u[1], u[0]))
    L = np.linalg.norm(rod - c)
    b = [c + u * (r_in + .0040) - v * .0260, c + u * (r_in + .0040) + v * .0260, c + u * (L - .004) + v * .0110, c + u * (L - .004) - v * .0110]
    P.append(lib.prism(key + "_web", YZ([tuple(q) for q in b]), "YZ", XD + X(s) - .0030, XD + X(s) + .0030))
    P.append(lib.cyl(key + "_boss", C(X(s) - .0120, *rod), C(X(s) + .0120, *rod), .0128, seg=32))
    ct, sn = math.cos(turn), math.sin(turn)
    n = Vector((0, u[0] * ct - u[1] * sn, u[0] * sn + u[1] * ct))
    w = Vector((0, -n.z, n.y)) * flip
    e0 = Vector(C(X(s), *rod)) + n * .0115
    P.append(lib.cyl(key + "_ear", tuple(e0 - w * el), tuple(e0 + w * el), .0078, seg=26))
    cut = [lib.cyl(key + "_c0", C(X(s) - .0200, *rod), C(X(s) + .0200, *rod), .0076, seg=28), lib.cyl(key + "_c1", tuple(e0 - w * .0200), tuple(e0 + w * .0200), .0042, seg=16)]
    m0, m1 = Vector(C(X(s), *rod)), Vector(C(X(s), *rod)) + n * .0300
    cut.append(lib.loft(key + "_c2", [[tuple(m + w * f * .0010 + Vector((g * .0220, 0, 0))) for f, g in ((-1, -1), (1, -1), (1, 1), (-1, 1))] for m in (m0, m1)]))
    if tail:
        e = Vector(C(X(s), *rod)) + Vector((0, -.0136, .0050))                           # eye of the reverse lever
        P.append(lib.cyl(key + "_tail", tuple(e - Vector((.0040, 0, 0))), tuple(e + Vector((.0040, 0, 0))), .0070, seg=24))
        cut.append(lib.cyl(key + "_tailc", tuple(e - Vector((.0100, 0, 0))), tuple(e + Vector((.0100, 0, 0))), .0036, seg=16))
    T.cast(key, P, a, RAW, voxel=.0012, it=3, cut=cut)
    T.bolt(key + "_24A", tuple(e0 + w * (el - .0001)), tuple(w), .0130, a, "zinc_yellow", shank=.0039, L=bl, washer=.0072)
    return a


def rods():
    g = groot()
    r34, r12, _ = RODS
    a = T_asm("rod34", "Third and fourth selector rod", g, None, FWD)
    lib.cyl("rd14", C(X(-.0350), *r34), C(X(.1900), *r34), .0075, seg=32, edge=.0010, mat=STEEL, asm=a)
    finger(a, "rd15", .0880, r34, (.0350, -.0120), -.1950)
    fork("fork34", "Third and fourth shift fork", mm(S43), (0, ZM), r34, .0428, a, turn=math.radians(-47), flip=1, bl=.0145, el=.0080)
    a = T_asm("rod12", "First and second selector rod", g, None, FWD)
    lib.cyl("rd12", C(X(-.0350), *r12), C(X(.1900), *r12), .0075, seg=32, edge=.0010, mat=STEEL, asm=a)
    lib.lathe("rd12_b", [(0, .0420), (.0092, .0420), (.0092, .0880), (0, .0880)], origin=C(XF, *r12), axis=FWD, seg=32, mat=RAW, asm=a)
    lugs(a, "rd12", .0600, r12, (.0520, -.0230))
    fork("fork12", "First and second shift fork", mm(S12), (0, ZP), r12, .0428, a, turn=-math.pi / 2, flip=-1, bl=.0190)
    a = T_asm("rod5r", "Fifth and reverse selector rod", g, None, FWD)
    lib.cyl("rd19", C(X(.0450), *ROD5), C(X(.2600), *ROD5), .0075, seg=32, edge=.0010, mat=STEEL, asm=a)
    lugs(a, "rd19", .0600, ROD5, (.0640, -.0385))
    lib.cyl("rd20", C(X(.0850), ROD5[0] - .0100, ROD5[1]), C(X(.0850), ROD5[0] + .0100, ROD5[1]), .0019, seg=12, mat=STEEL, asm=a)
    T.clip_ring("rd21", C(X(.2566), *ROD5), FWD, .0076, a, STEEL)
    fork("fork5r", "Fifth and reverse shift fork", .2436, (0, ZP), ROD5, .0431, a, span=78, thick=.0046, tail=1, turn=math.radians(-56), flip=-1, bl=.0190)
    # inner shift rod 1 with its finger 2
    a = T_asm("shift_rod", "Inner shift rod", g, None, FWD)
    y2, z2 = RODS[2]
    lib.cyl("sr_front", C(-.5800, Y_ROD, Z_ROD), C(-.3000, Y_ROD, Z_ROD), .0074, seg=32, edge=.0010, mat=STEEL, asm=a)
    ym, zm = (Y_ROD + y2) / 2, (Z_ROD + z2) / 2
    secs = [(-.3020, Y_ROD, Z_ROD, .0085, .0068), (-.2920, Y_ROD, Z_ROD, .0095, .0060), (-.2320, Y_ROD, Z_ROD, .0095, .0060), (-.2150, ym, zm, .0085, .0068), (-.2060, y2, z2, .0070, .0070), (-.2012, y2, z2, .0072, .0072), (-.2010, y2, z2, .0088, .0105),
            (-.1890, y2, z2, .0088, .0105), (-.1888, y2, z2, .0072, .0072), (-.1800, y2, z2, .0074, .0074)]
    lib.loft("sr_body", [[C(x, y + w * math.copysign(abs(math.cos(q)) ** .7, math.cos(q)), z + h * math.copysign(abs(math.sin(q)) ** .7, math.sin(q))) for q in np.linspace(0, 2 * math.pi, 28, endpoint=False)] for x, y, z, w, h in secs], mat=RAW, asm=a, smooth=50)
    lib.cyl("sr_rear", C(-.1815, y2, z2), C(-.1140, y2, z2), .0074, seg=32, edge=.0010, mat=STEEL, asm=a)
    zl = Z_ROD - .0135
    lib.tube("sr_arm", [C(X_LEVER + .0120, Y_ROD - .0040, Z_ROD - .0030), C(X_LEVER + .0120, -.0070, zl + .0080), C(X_LEVER + .0120, -.0140, zl + .0080), C(X_LEVER, -.0215, zl + .0080), C(X_LEVER, -.0215, zl - .0020)], .0035, seg=14, fillet=.0040, mat=RAW, asm=a)
    b = T_asm("shift_finger", "Shift finger", a, None, (0, 1, 1))
    o, tip = Vector(C(-.1950, y2, z2)), Vector(C(-.1950, .0530, -.0230))
    d = (tip - o).normalized()
    n = Vector((0, -d.z, d.y))
    for k, e in enumerate((-.0116, .0066)):                                              # two eyes round the rod
        ob = lib.loft(f"sf_leg{k}", [[tuple(o + d * t + n * f * w + Vector((e + h, 0, 0))) for f, h in ((-1, 0), (1, 0), (1, .0050), (-1, .0050))] for t, w in ((-.0125, .0060), (-.0070, .0115), (.0060, .0120), (.0240, .0070))], mat=RAW, asm=b, bevel=.0008)
        T.safe_cut(ob, [lib.cyl(f"sf_eye{k}", tuple(o - Vector((.0200, 0, 0))), tuple(o + Vector((.0200, 0, 0))), .0078, seg=36)])
    lib.loft("sf_stem", [[tuple(o + d * t + n * f * w + Vector((h * v, 0, 0))) for f, h in ((-1, -1), (1, -1), (1, 1), (-1, 1))] for t, w, v in ((.0180, .0072, .0120), (.0300, .0070, .0075), (.0520, .0048, .0052), (.0600, .0060, .0062), ((tip - o).length + .0040, .0055, .0058))], mat=RAW, asm=b, bevel=.0012)
    lib.cyl("sf_bolt", tuple(o - n * .0001 + Vector((-.0165, 0, 0)) + d * .0165), tuple(o + Vector((.0165, 0, 0)) + d * .0165), .0036, seg=18, edge=.0006, mat="zinc", asm=b)
    T.cotter("sf_cot", tuple(o + Vector((.0145, 0, 0)) + d * .0165), (1, 0, 0), tuple(n), .0036, b)
    # reverse lever 25 on bolt 9 [S: figure 304-00; E: place]
    b = T_asm("reverse_shift_lever", "Reverse shift lever", g, None, (0, 0, -1))
    xl = X_LEVER
    ob = lib.loft("rl_25", [[C(xl + f * w, y, z + e * .0028) for f, e in ((-1, -1), (1, -1), (1, 1), (-1, 1))] for y, w, z in ((-.0280, .0045, zl), (-.0260, .0064, zl), (-.0200, .0070, zl), (-.0155, .0060, zl), (-.0100, .0076, zl), (-.0020, .0066, zl), (.0160, .0045, zl), (.0280, .0045, zl + .0010),
                                                                                                                    (.0420, .0046, zl + .0095), (.0500, .0060, zl + .0118), (.0570, .0068, zl + .0122), (.0630, .0055, zl + .0122))], mat=RAW, asm=b, bevel=.0007, smooth=40)
    T.safe_cut(ob, [lib.cyl(f"rl_h{k}", C(xl, y, -.1300), C(xl, y, -.0400), r, seg=20) for k, (y, r) in enumerate(((.0570, .0032), (-.0100, .0032), (-.0215, .0043)))])
    z = zl + .0122
    lib.cyl("rl_27", C(xl, .0570, z - .0040), C(xl, .0570, -.0650), .0030, seg=18, edge=.0005, mat="zinc", asm=b)
    lib.cyl("rl_27h", C(xl, .0570, z - .0056), C(xl, .0570, z - .0030), .0052, seg=20, edge=.0005, mat="zinc", asm=b)
    T.cotter("rl_28", C(xl, .0570, -.0700), (0, 1, 0), (1, 0, 0), .0030, b)
    b = T_asm("reverse_shift_lever_bolt", "Reverse lever bolt", g, None, (0, -1, 0))
    lib.cyl("rb_9", C(xl, -.0870, -.0760), C(xl, -.0170, -.0760), .0040, seg=20, mat="zinc_yellow", asm=b)
    lib.box("rb_tip", XD + xl - .0045, XD + xl + .0045, -.0180, -.0050, ZD - .0785, ZD - .0748, mat="zinc_yellow", asm=b, bevel=.0006)
    lib.cyl("rb_pin", C(xl, -.0100, zl - .0045), C(xl, -.0100, -.0746), .0030, seg=16, mat=STEEL, asm=b)
    T.bolt("rb_head", C(xl, -.0852, -.0760), (0, -1, 0), .0130, b, "zinc_yellow", washer=.0072)
    # lock of the reverse gear on top of the housing: 14-20
    b = T_asm("reverse_lock", "Reverse gear lock", g, None, (0, 0, 1))
    x, y = -.3000, .0420
    v = lambda n, prof, m=STEEL: lib.lathe(n, prof, origin=C(x, y, 0), axis=(0, 0, 1), seg=30, mat=m, asm=b)      # noqa: E731
    v("lk_16", [(0, .0560), (.0040, .0560), (.0055, .0580), (.0055, .0700), (.0068, .0700), (.0068, .0790), (.0045, .0800), (.0045, .0820), (0, .0820)])
    lib.spring("lk_14", C(x, y, .0800), .0058, .0012, .0200, 5, axis=(0, 0, 1), mat=STEEL, asm=b)
    lib.lathe("lk_17", ringp(.0053, .0085, .1010, .1260), origin=C(x, y, 0), axis=(0, 0, 1), seg=30, closed=True, mat=STEEL, asm=b)
    v("lk_15", [(0, .1015), (.0050, .1015), (.0050, .1245), (.0040, .1255), (0, .1255)])
    lib.cyl("lk_18", C(x, y - .0084, .1080), C(x, y + .0084, .1080), .0017, seg=12, mat=STEEL, asm=b)
    v("lk_20", [(0, .1256), (.0084, .1256), (.0084, .1290), (.0110, .1291), (.0115, .1300), (.0105, .1335), (.0060, .1350), (0, .1350)], "zinc_yellow")


def finger(a, p, s, rod, tip, xg):
    """Clamped finger 15: boss with bolt 24 and lock ring 16, two claws set over to the gate at x = xg [S 304-00/15]."""
    o, t = Vector(C(X(s), *rod)), Vector(C(X(s), *tip))
    d = (t - o).normalized()
    n = Vector((0, -d.z, d.y))
    P = [lib.cyl(p + "_boss", C(X(s) - .0100, *rod), C(X(s) + .0100, *rod), .0128, seg=32)]
    L = (t - o).length
    x0, x1 = X(s) - .0100, xg + .0135
    q = lambda x, k, f: tuple(Vector(C(x, *rod)) + d * k + n * f)                        # noqa: E731
    P.append(lib.loft(p + "_arm", [[q(x0, k, -w), q(x0, k, w), q(X(s) + .0100, k, w), q(X(s) + .0100, k, -w)] for k, w in ((.0060, .0090), (.0275, .0042))]))
    P.append(lib.loft(p + "_bridge", [[q(x, .0222, -.0042), q(x, .0222, .0042), q(x, .0278, .0042), q(x, .0278, -.0042)] for x in (x0, x1)]))
    for k, x in enumerate((xg - .0125, xg + .0085)):
        P.append(lib.loft(f"{p}_claw{k}", [[q(x, r, -.0052), q(x, r, .0052), q(x + .0050, r, .0052), q(x + .0050, r, -.0052)] for r in (.0225, L + .0045)]))
    e0, h = o + Vector((0, 0, .0120)), Vector((0, 1, 0))
    P.append(lib.cyl(p + "_ear", tuple(e0 - h * .0095), tuple(e0 + h * .0095), .0078, seg=26))
    cut = [lib.cyl(p + "_c0", C(X(s) - .0200, *rod), C(X(s) + .0200, *rod), .0076, seg=28), lib.cyl(p + "_c1", tuple(e0 - h * .0200), tuple(e0 + h * .0200), .0042, seg=16)]
    T.cast(p + "_finger", P, a, RAW, voxel=.0011, it=3, cut=cut)
    T.bolt(p + "_24", tuple(e0 - h * .0094), tuple(-h), .0130, a, "zinc_yellow", shank=.0039, L=.0190, washer=.0072)


def lugs(a, p, s, rod, tip):
    """Two lugs on a rod that the shift finger reaches between."""
    o, t = Vector(C(X(s), *rod)), Vector(C(X(s), *tip))
    d = (t - o).normalized()
    n = Vector((0, -d.z, d.y))
    for k, e in enumerate((-.0130, .0078)):
        lib.loft(f"{p}_lug{k}", [[tuple(o + d * q + n * f * w + Vector((e + h, 0, 0))) for f, h in ((-1, 0), (1, 0), (1, .0052), (-1, .0052))] for q, w in ((.0040, .0070), ((t - o).length + .0030, .0052))], mat=RAW, asm=a, bevel=.0010)


# --------------------------------------------------------------------------------------------------- differential 305-00
PHASE = .17


def differential():
    g = groot()
    a = T_asm("differential", "Differential housing", g, {"Bearings": "50 x 80 x 20 mm"}, (0, -1, 0))
    prof = [(.0175, -.0805), (.0249, -.0805), (.0249, -.0602), (.0330, -.0600), (.0885, -.0600), (.0885, -.0478), (.0589, -.0478), (.0589, -.0420), (.0500, -.0390), (.0485, .0270), (.0370, .0290), (.0370, .0390), (.0330, .0440), (.0330, .0538), (.0249, .0540),
            (.0249, .0745), (.0175, .0745), (.0175, .0400), (.0330, .0340), (.0395, .0220), (.0400, -.0300), (.0330, -.0400), (.0175, -.0460)]
    ob = lib.lathe("df_case", prof, origin=C(0, 0, 0), axis=(0, 1, 0), seg=96, closed=True, mat=RAW, asm=a, smooth=35)
    cut = [lib.cyl(f"dfc_h{k}", C(.0730 * math.cos(q), -.0700, .0730 * math.sin(q)), C(.0730 * math.cos(q), -.0400, .0730 * math.sin(q)), .0063, seg=20) for k, q in enumerate(2 * math.pi * (i + .5) / 12 for i in range(12))]
    cut += [lib.cyl(f"dfc_w{k}", C(s * .0200, .0010 - .0060, s * .0001), C(s * .0700, .0010 - .0060, s * .0001), .0225, seg=40) for k, s in enumerate((-1, 1))]
    cut += [lib.cyl("dfc_pin", C(0, -.0050, -.0700), C(0, -.0050, .0700), .0086, seg=28)]
    T.safe_cut(ob, cut)
    for sd, y, d in ((-1, -.0602, -1), (1, .0541, 1)):
        for k, (r, t) in enumerate(((.0325, .0004),)):
            lib.ring(f"df_shim{sd}", C(0, y, 0), C(0, y + d * .0008, 0), .0325, .0251, seg=48, mat=STEEL, asm=a)
    lib.lathe("df_disc15", [(.0372, .0300), (.0415, .0300), (.0415, .0385), (.0372, .0385)], origin=C(0, 0, 0), axis=(0, 1, 0), seg=72, closed=True, mat="steel_dark", asm=a)
    lib.cyl("df_pin14", C(.0368, .0250, 0), C(.0368, .0380, 0), .0020, seg=14, mat=STEEL, asm=a)
    for sd, y in ((-1, -.0611), (1, .0550)):
        b = T_asm("diff_bearing_" + ("L" if sd < 0 else "R"), "Differential bearing, " + ("left" if sd < 0 else "right"), g, {"Size": "50 x 80 x 20 mm"}, (0, sd, 0))
        T.bearing("db" + ("L" if sd < 0 else "R"), C(0, y + sd * .0192, 0), (0, -sd, 0), .0250, .0399, .0192, b, n=20)
    # ring gear with its twelve bolts
    b = T_asm("ring_gear", "Ring gear", g, {"Teeth": "31"}, (0, 1, 0))
    fr = lambda r, y, q: C(r * math.cos(q), y, r * math.sin(q))                          # noqa: E731
    st = []
    for k in range(9):
        t = k / 8
        r = .0885 - .0255 * t
        yt = -.0262 + .0072 * t
        st.append((r, yt, r, yt - .0075 + .0008 * t, -.30 * t))
    bevel("rg_teeth", st, 31, b, GEAR, fr, closed=[(.0592, -.0290), (.0592, -.0474), (.0860, -.0474), (.0885, -.0440)])
    for k in range(12):
        q = 2 * math.pi * (k + .5) / 12
        T.bolt(f"rg_bolt{k}", C(.0730 * math.cos(q), -.0608, .0730 * math.sin(q)), (0, -1, 0), .0170, a, "steel_dark", h=.0072, shank=.0058, L=.0250)
    for k in range(6):                                                                   # tab washers, one for two bolts
        q = 2 * math.pi * (2 * k + 1) / 12
        th = np.linspace(q - .42, q + .42, 14)
        lib.prism(f"rg_tab{k}", [(XD + r * math.cos(t), ZD + r * math.sin(t)) for r, t in [(.0830, t) for t in th] + [(.0628, t) for t in th[::-1]]], "XZ", -.0607, -.0601, mat="zinc", asm=a)
    # bevel gears
    b = T_asm("diff_gears", "Differential bevel gears", a, None, (0, -1, 0))
    for sd in (-1, 1):                                                                   # side gears about the axis of the wheels
        f2 = lambda r, y, q, s=sd: C(r * math.cos(q), -.0050 + s * y, r * math.sin(q))   # noqa: E731
        bevel(f"dg_side{sd}", [(.0305, .0165, .0290, .0215, 0), (.0190, .0100, .0185, .0130, 0)], 16, b, GEAR, f2, closed=[(.0166, .0130), (.0166, .0330 if sd > 0 else .0370), (.0170 + .0050, .0330 if sd > 0 else .0370), (.0290, .0240)], turn0=0)
        lib.lathe(f"dg_nut3{sd}", ringp(.0050, .0160, .0060, .0125), origin=C(0, -.0050, 0), axis=(0, sd, 0), seg=30, closed=True, mat=STEEL, asm=b)
        f3 = lambda r, z, q, s=sd: C(r * math.cos(q), -.0050 + r * math.sin(q), s * z)   # noqa: E731
        bevel(f"dg_pin{sd}", [(.0205, .0290, .0160, .0300, 0), (.0125, .0185, .0100, .0190, 0)], 10, b, GEAR, f3, closed=[(.0088, .0190), (.0088, .0385), (.0140, .0385), (.0165, .0330)], turn0=math.pi / 10)
    lib.cyl("dg_pin4", C(0, -.0050, -.0480), C(0, -.0050, .0480), .0084, seg=30, edge=.0008, mat=STEEL, asm=b)
    lib.cyl("dg_pin5", C(-.0120, -.0050, .0440), C(.0120, -.0050, .0440), .0016, seg=12, mat=STEEL, asm=b)
    # output flanges
    for sd, n in ((-1, "L"), (1, "R")):
        b = T_asm("output_flange_" + n, "Output flange, " + ("left" if sd < 0 else "right"), g, {"Bolts": "6 x M8 on 86 mm"}, (0, sd, 0))
        o = [(.0080, .1100), (.0360, .1100), (.0375, .1180), (.0492, .1180), (.0500, .1172), (.0500, .1092), (.0490, .1082), (.0370, .1080), (.0300, .1062), (.0200, .1055), (.0200, .0830), (.0172, .0815), (.0172, .0600), (.0165, .0590), (.0165, .0420), (.0150, .0410), (.0080, .0410)]
        ob = lib.lathe("of_" + n, o, origin=C(0, 0, 0), axis=(0, sd, 0), seg=96, closed=True, mat=RAW, asm=b, smooth=35)
        T.safe_cut(ob, [lib.cyl(f"ofc{n}{k}", C(.0430 * math.cos(q), sd * .1000, .0430 * math.sin(q)), C(.0430 * math.cos(q), sd * .1300, .0430 * math.sin(q)), .0041, seg=18) for k, q in enumerate(2 * math.pi * i / 6 for i in range(6))])
        T.splined(f"of_sp{n}", C(0, sd * .0560, 0), C(0, sd * .0170, 0), .0165, 24, b, RAW, .0012)
        T.bolt(f"of_13{n}", C(0, sd * .1117, 0), (0, sd, 0), .0170, b, "zinc_yellow", h=.0064, shank=.0049, L=.0950, washer=.0130)


def build():
    main_shaft()
    bearings()
    pinion_shaft()
    idler()
    rods()
    differential()
