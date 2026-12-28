"""Porsche 911 SC (1983): steering gear, tie rods, steering shaft with the coupling, intermediate shaft with its cover.

Catalogue section 403-00. The upper column and the wheel (403-05) belong to the interior. The rack's place comes from the
tie rods on photo 249; the pinion stands in the middle of the housing, as the catalogue draws it.
"""
import math
import numpy as np
from mathutils import Vector
from carkit import lib
from carkit.lib import Asm
from . import spec as C
from . import kit as T
from .kit import Y3
from .front_axle import TIE_END
from .bootfloor import shelf0, shelf, pan

SIDES = (("L", -1, "left"), ("R", 1, "right"))
RX, RZ = C.P_RACK
A = math.radians(C.PINION_ANGLE)
D = Vector((math.cos(A), 0, math.sin(A)))                    # along the pinion and the steering shaft, up and back
N = Vector((-math.sin(A), 0, math.cos(A)))
O = Vector((RX, 0, RZ))
J1 = Vector(C.P_STEER_J1)                                    # joints of the intermediate shaft
J2 = Vector(C.P_STEER_J2)
COLUMN = Vector((math.cos(math.radians(C.COLUMN_TILT)), 0, math.sin(math.radians(C.COLUMN_TILT))))       # [F] axis of the upper column


def P(t, e=0.0, n=0.0):
    """Point at t along the pinion's axis, e across the car, n square to both."""
    return O + D * t + Vector((0, e, 0)) + N * n


def rack():
    a = Asm("steering_rack", "Rack-and-pinion steering gear", "chassis", info={"Type": "ZF rack and pinion"}, out=(0, 0, -1))
    ax = (0, 1, 0)
    obs = [lib.cyl("r1", (RX, -.1200, RZ), (RX, .1200, RZ), .0245, seg=40)]
    for s in (-1, 1):
        obs.append(lib.cyl("r2", (RX, s * .0900, RZ), (RX, s * .1190, RZ), .0290, seg=40))
        # feet on the raised bosses of the auxiliary support
        obs.append(lib.cyl("r3", (.009, s * .095, .2622), (.009, s * .095, .2800), .0165, seg=28))
        obs.append(lib.box("r4", .004, .034, *sorted((s * .089, s * .101)), .2640, .2840, bevel=0))
        obs.append(T.spine("r5", [((RX, s * .020, RZ + .004), .0070, .0230), ((RX, s * .075, RZ + .004), .0040, .0225)], n=5))                          # rib to the tower
    obs.append(lib.cyl("r6", tuple(P(-.0360)), tuple(P(.0440)), .0285, seg=40))
    obs.append(lib.cyl("r7", tuple(P(.0360)), tuple(P(.0500)), .0345, seg=44))
    cut = []
    for s in (-1, 1):
        cut.append(lib.lathe("rc1", [(.0268, .1105), (.0320, .1105), (.0320, .1165), (.0268, .1165)], origin=(RX, 0, RZ), axis=(0, s, 0), seg=40, closed=True))
        cut.append(lib.cyl("rc2", (.009, s * .095, .250), (.009, s * .095, .2775), .0051, seg=20))
        cut.append(lib.cyl("rc3", (RX, s * .1050, RZ), (RX, s * .1300, RZ), .0165, seg=32))
    cut.append(lib.box("rc4", -.030, .030, -.130, .130, .2400, .2622, bevel=0))
    cut.append(lib.cyl("rc5", tuple(P(.0350)), tuple(P(.0600)), .0225, seg=32))
    T.cast("rack_housing", obs, a, "alu_cast", voxel=.0013, it=11, cut=cut)
    # cover of the lower bearing: long hexagon with two bolts
    hexa = [(-.0400, -.0120), (-.0400, .0120), (-.0230, .0270), (.0230, .0270), (.0400, .0120), (.0400, -.0120), (.0230, -.0270), (-.0230, -.0270)]
    T.pl("rack_cover", hexa, P(-.0360), (0, 1, 0), N, -.0060, 0, r=.006, n=D, holes=[(-.0300, 0, .0042), (.0300, 0, .0042)], mat="alu_cast", asm=a, bevel=.0010)
    lib.cyl("rack_cover_plug", tuple(P(-.0420)), tuple(P(-.0450)), .0135, seg=36, edge=.0010, mat="steel", asm=a)
    for e in (-.0300, .0300):
        T.bolt(f"rack_cover_bolt{e:+.2f}", P(-.0420, e), -D, .013, a, h=.0053, washer=.0075, shank=.0038, L=.012)
    # rack bar, its ends slotted for the lock of the inner joints; pinion with the flange of the coupling
    lib.cyl("rack_bar", (RX, -.1500, RZ), (RX, .1500, RZ), .0125, seg=28, mat="steel_brushed", asm=a)
    for s in (-1, 1):
        e = lib.ring(f"rack_end{s}", (RX, s * .1460, RZ), (RX, s * .1900, RZ), .0155, .0080, seg=36, mat="steel", asm=a, bevel=.0008)
        lib.boolean_cut(e, [lib.box("slot", RX - .003, RX + .003, *sorted((s * .1740, s * .1950)), RZ + .004, RZ + .030, bevel=0)])
    lib.lathe("rack_seal", [(.0112, 0), (.0222, 0), (.0222, .0045), (.0190, .0060), (.0112, .0050)], origin=P(.0430), axis=D, seg=40, closed=True, mat="rubber", asm=a)
    lib.cyl("rack_pinion", tuple(P(.0100)), tuple(P(.0560)), .0108, seg=28, mat="steel_brushed", asm=a)
    T.pl("rack_flange", [(-.0400, -.0100), (-.0400, .0100), (-.0140, .0210), (.0140, .0210), (.0400, .0100), (.0400, -.0100), (.0140, -.0210), (-.0140, -.0210)], P(.0560), (0, 1, 0), N, 0, .0060, r=.007,
         n=D, holes=[(-.0280, 0, .0042), (.0280, 0, .0042)], mat="steel", asm=a)
    # 7, 8: two bolts M10 x 45 from below through the auxiliary support
    for s in (-1, 1):
        T.bolt(f"rack_bolt{s}", (.009, s * .095, .2298), (0, 0, -1), .017, a, h=.0066, washer=.0090, shank=.0049, L=.0450)
    # 4 bellows, 5 and 6 springs, 2 supports
    for sd, s, _ in SIDES:
        T.bellows("rack_bellows_" + sd, (RX, s * .1080, RZ), (RX, s * .1950, RZ), .0400, .0430, 8, a, depth=.24, wall=.0030, ends=(.007, .007))
        clip = lambda n, y, r: T.clip_ring(n + sd, (RX, s * y, RZ), (0, s, 0), r, a)                       # noqa: E731
        clip("bellows_spring_i_", .1125, .0315)
        clip("bellows_spring_o_", .1915, .0342)
        lib.lathe("bellows_support_" + sd, [(.0085, .1905), (.0200, .1905), (.0215, .1880), (.0290, .1880), (.0325, .1900), (.0325, .1935), (.0350, .1945), (.0350, .1975), (.0230, .1975), (.0200, .1945), (.0085, .1945)],
                  origin=(RX, 0, RZ), axis=(0, s, 0), seg=48, closed=True, mat="zinc", asm=a)
    return a


def tie_rod(sd, s, nm):
    a = Asm("tie_rod_" + sd, "Tie rod, " + nm, "axles", out=(0, s, -.2))
    H, E = Vector(Y3(C.P_TIE_IN, s)), Vector(Y3(TIE_END, s))
    L = (E - H).length
    t = (E - H).normalized()
    e = Vector((1, 0, 0))
    e = (e - t * t.x).normalized()                                                                        # hinge bolt, fore and aft
    n = t.cross(e).normalized()
    q = lambda u, v=0.0, w=0.0: H + t * u + e * v + n * w                                                  # noqa: E731
    yy = Vector((0, s, 0))
    # 3 articulated bush, screwed into the rack through the support
    T.thread("tie_bush_stud_" + sd, tuple(H - yy * .0600), tuple(H - yy * .0390), .0070, a, "steel")
    lib.cyl("tie_bush_neck_" + sd, tuple(H - yy * .0400), tuple(H - yy * .0140), .0100, seg=28, edge=.001, mat="steel", asm=a)
    lib.ring("tie_bush_eye_" + sd, tuple(H - e * .0140), tuple(H + e * .0140), .0175, .0135, seg=40, mat="steel", asm=a, bevel=.0008)
    lib.ring("tie_bush_rubber_" + sd, tuple(H - e * .0145), tuple(H + e * .0145), .0136, .0080, seg=36, mat="rubber", asm=a)
    lib.ring("tie_bush_sleeve_" + sd, tuple(H - e * .0150), tuple(H + e * .0150), .0082, .0052, seg=28, mat="steel", asm=a)
    # 9 joint fork with 10, 11, 12
    for v in (-1, 1):
        pts = [(.0105 * math.cos(x), .0105 * math.sin(x)) for x in np.linspace(math.pi / 2, 3 * math.pi / 2, 12)] + [(.0300, -.0110), (.0300, .0110)]
        T.pl(f"tie_fork_{sd}{v}", pts, q(0, v * .0152), t, n, 0, v * .0050, holes=[(0, 0, .0052)], n=e, mat="steel", asm=a)
    lib.loft("tie_fork_base_" + sd, [[tuple(q(u, x, y)) for x, y in T.rounded(aa, bb, 5, 24)] for u, aa, bb in ((.0260, .0202, .0110), (.0330, .0200, .0110), (.0390, .0110, .0100))], mat="steel", asm=a, bevel=.001)
    T.thread("tie_fork_thread_" + sd, tuple(q(.0380)), tuple(q(.0920)), .0070, a, "steel")
    T.bolt("tie_hinge_bolt_" + sd, tuple(q(0, .0202)), e, .017, a, h=.0066, washer=.0088, shank=.0050, L=.0520)
    T.cotter("tie_hinge_cotter_" + sd, tuple(q(0, -.0285)), tuple(n), tuple(-e), .0050, a)
    lib.ring("tie_hinge_washer_" + sd, tuple(q(0, -.0202)), tuple(q(0, -.0222)), .0090, .0050, seg=28, mat="zinc", asm=a)
    # 13 tie rod with its lock nuts, 14 ball joint
    R = .017 / math.sqrt(3)
    hexn = lambda nmx, u0, u1: lib.lathe(nmx + sd, [(.0068, 0), (R * .94, 0), (R, .0008), (R, u1 - u0 - .0008), (R * .94, u1 - u0), (.0068, u1 - u0)], origin=q(u0), axis=t, seg=6, closed=True, smooth=25, mat="steel", asm=a)     # noqa: E731
    hexn("tie_nut_i_", .0820, .0900)
    lib.loft("tie_tube_" + sd, [[tuple(q(u, x, y)) for x, y in T.rounded(ra, rb, 2.0 if ra == rb else 3.0, 28)]
                                for u, ra, rb in ((.0900, .0098, .0098), (.1300, .0098, .0098), (.1330, .0098, .0078), (.1490, .0098, .0078), (.1520, .0098, .0098), (L - .1000, .0098, .0098))], mat=BLACK, asm=a, bevel=.0008)
    hexn("tie_nut_o_", L - .1000, L - .0910)
    T.thread("tie_ball_thread_" + sd, tuple(q(L - .0915)), tuple(q(L - .0600)), .0072, a, "steel")
    up = Vector((0, 0, 1))
    lib.loft("tie_ball_arm_" + sd, [[tuple(H + t * u + e * x + n * y) for x, y in T.rounded(aa, bb, 2.4, 28)] for u, aa, bb in ((L - .0620, .0080, .0080), (L - .0400, .0085, .0085), (L - .0200, .0105, .0095), (L - .0080, .0130, .0085))],
             mat=BLACK, asm=a)
    lib.lathe("tie_ball_housing_" + sd, [(0, -.0125), (.0095, -.0125), (.0110, -.0105), (.0150, -.0095), (.0162, -.0070), (.0162, .0050), (.0140, .0085), (0, .0085)], origin=E, axis=up, seg=44, mat=BLACK, asm=a)
    lib.lathe("tie_ball_boot_" + sd, [(0, .0082), (.0138, .0084), (.0150, .0105), (.0128, .0130), (.0132, .0150), (.0105, .0170), (.0098, .0200), (0, .0205)], origin=E, axis=up, seg=36, mat="rubber", asm=a)
    lib.cyl("tie_ball_pin_" + sd, tuple(E + up * .0190), tuple(E + up * .0440), .0068, seg=24, mat="steel_brushed", asm=a)
    T.castle("tie_ball_nut_" + sd, tuple(E + up * .0437), tuple(up), .017, a, h=.0115, bore=.0050)
    return a


BLACK = "black_paint"


def ujoint(a, name, J, d0, d1):
    """Universal joint 29: two forged forks with split hubs, the cross with four caps, bolts 30 and nuts 31."""
    J, d0, d1 = Vector(J), Vector(d0).normalized(), Vector(d1).normalized()
    e0 = d0.cross(d1).normalized()
    for k, (d, e) in enumerate(((d0, e0), (d1, None))):
        if e is None:
            e = (e0.cross(d1)).normalized()
        b = d.cross(e).normalized()
        obs = [lib.cyl("u1", tuple(J + d * .0270), tuple(J + d * .0560), .0158, seg=32)]
        for v in (-1, 1):
            obs.append(T.spine(f"u2{v}", [(tuple(J + d * .0340 + e * v * .0110), .0095, .0060), (tuple(J + d * .0200 + e * v * .0178), .0105, .0040), (tuple(J - d * .0040 + e * v * .0180), .0100, .0036)], n=4, up=tuple(e), smooth_pts=4))
            obs.append(lib.cyl(f"u3{v}", tuple(J + e * v * .0142), tuple(J + e * v * .0218), .0108, seg=28))
            # ears of the clamp
            c = J + d * .0450 + b * .0175 + e * v * .0062
            obs.append(lib.cyl(f"u4{v}", tuple(c - e * .0045), tuple(c + e * .0045), .0088, seg=24))
        cut = [lib.cyl("uc1", tuple(J + d * .0250), tuple(J + d * .0600), .0104, seg=28)]
        c = J + d * .0450 + b * .0190
        cut.append(T.pl("uc2", [(-.0135, -.0100), (.0140, -.0100), (.0140, .0140), (-.0135, .0140)], c, d, b, -.0012, .0012, n=e))
        T.cast(f"{name}_fork{k}", obs, a, "steel_dark", voxel=.0016, it=4, cut=cut)
        c = J + d * .0450 + b * .0195
        T.bolt(f"{name}_bolt{k}", tuple(c + e * .0108), e, .013, a, h=.0053, shank=.0039, L=.0260)
        T.nut(f"{name}_nut{k}", tuple(c - e * .0108), -e, .013, a, h=.0070, bore=.0040, nyloc=True, stud=.003)
        lib.cyl(f"{name}_cross{k}", tuple(J - e * .0225), tuple(J + e * .0225), .0062, seg=24, edge=.0008, mat="steel_brushed", asm=a)


def shaft():
    a = Asm("steering_shaft", "Steering shaft with coupling", "chassis", out=tuple(D))
    # 18 flexible coupling, 19 stop bushes, 20 tab washers, 21 bolts
    q = [(-.0400, -.0220), (-.0400, .0220), (-.0220, .0400), (.0220, .0400), (.0400, .0220), (.0400, -.0220), (.0220, -.0400), (-.0220, -.0400)]
    T.pl("coupling", q, P(.0625), (0, 1, 0), N, 0, .0190, r=.012, n=D, holes=[(0, 0, .0125), (0, .0280, .0071), (0, -.0280, .0071)], mat="rubber", asm=a, bevel=.0010)
    T.pl("shaft_flange", [(-.0100, -.0400), (.0100, -.0400), (.0210, -.0140), (.0210, .0140), (.0100, .0400), (-.0100, .0400), (-.0210, .0140), (-.0210, -.0140)], P(.0820), (0, 1, 0), N, 0, .0060, r=.007, n=D,
         holes=[(0, .0280, .0042), (0, -.0280, .0042)], mat="steel_dark", asm=a)
    for k, (e, n, t0, t1, d) in enumerate(((-.0280, 0, .0555, .0560, -1), (.0280, 0, .0555, .0560, -1), (0, .0280, .0885, .0885, 1), (0, -.0280, .0885, .0885, 1))):
        c = P(t0 if d < 0 else .0885, e, n)
        if d < 0:
            c = P(.0820, e, n)
            T.bolt(f"coupling_bolt{k}", c, D, .013, a, h=.0053, washer=.0085, shank=.0039, L=.0330)
        else:
            T.bolt(f"coupling_bolt{k}", c, D, .013, a, h=.0053, shank=.0039, L=.0330)
            lib.ring(f"stop_bush{k}", tuple(P(.0562, 0, n)), tuple(P(.0817, 0, n)), .0070, .0040, seg=28, mat="zinc", asm=a, bevel=.0005)
    # tab washer: an eye round the shaft with an ear under each bolt head [S]
    w = [(.0165 * math.cos(x), .0165 * math.sin(x)) for x in np.linspace(-.957, .957, 17)]
    w = [(-.0065, -.0385), (.0065, -.0385), (.0095, -.0355), *w, (.0095, .0355), (.0065, .0385), (-.0065, .0385), (-.0095, .0355), *[(-x, -y) for x, y in w], (-.0095, -.0355)]
    T.pl("coupling_tab", w, P(.0880), (0, 1, 0), N, 0, .0008, n=D, holes=[(0, 0, .0125), (0, .0280, .0042), (0, -.0280, .0042)], mat="zinc", asm=a, bevel=.0002)
    lib.cyl("shaft_lower", tuple(P(.0850)), tuple(P(.1990)), .0095, seg=28, mat="steel_dark", asm=a)
    lib.cone("shaft_flare", tuple(P(.0880)), tuple(P(.1000)), .0150, .0095, seg=28, mat="steel_dark", asm=a)
    lib.cyl("shaft_journal", tuple(P(.1990)), tuple(P(.3080)), .0110, seg=28, edge=.001, mat="steel_brushed", asm=a)
    T.splined("shaft_spline", P(.3080), P(.3210), .0102, 36, a, depth=.0007)
    return a


def bearing():
    a = Asm("steering_bearing", "Steering shaft bearing", "chassis", out=tuple(N))
    lib.lathe("shaft_bearing", [(.0112, 0), (.0172, 0), (.0185, .0012), (.0185, .0150), (.0168, .0170), (.0168, .0350), (.0185, .0370), (.0185, .0508), (.0172, .0520), (.0112, .0520)], origin=P(.1990), axis=D, seg=40,
              closed=True, mat="plastic_black", asm=a)
    lib.lathe("shaft_mount", [(.0186, 0), (.0215, 0), (.0215, .0060), (.0200, .0080), (.0200, .0290), (.0215, .0310), (.0215, .0370), (.0186, .0370)], origin=P(.2065), axis=D, seg=44, closed=True, mat="rubber", asm=a)
    o = [(.0240 * math.cos(x), .0240 * math.sin(x)) for x in np.linspace(.12, math.pi - .12, 21)]
    i = [(.0212 * math.cos(x), .0212 * math.sin(x)) for x in np.linspace(math.pi, 0, 21)]
    prof = [(.0405, 0), (.0405, .0048), (.0262, .0055)] + o + [(-.0262, .0055), (-.0405, .0048), (-.0405, 0)] + i
    T.pl("bearing_housing", prof, P(.2250), (0, 1, 0), N, -.0110, .0110, n=D, mat="alu_cast", asm=a, bevel=.0010)
    for e in (-.0330, .0330):
        T.bolt(f"bearing_screw{e:+.2f}", P(.2250, e, .0048), N, .013, a, h=.0053, washer=.0075, shank=.0039, L=.0170)
    return a


def boot():
    a = Asm("steering_boot", "Steering shaft bellows", "chassis", out=tuple(D))
    ring = lambda c, d, r: [tuple(Vector(c) + (T.basis(d)[0] * math.cos(x) + T.basis(d)[1] * math.sin(x)) * r) for x in np.linspace(0, 2 * math.pi, 48, endpoint=False)]     # noqa: E731
    # its foot sits on the collar of the hump, square to the shaft; the neck ends at the bearing
    out = [(P(.1183), D, .0500), (P(.1190), D, .0512), (P(.1290), D, .0512), (P(.1310), D, .0490), (P(.1400), D, .0400), (P(.1520), D, .0275)]
    for k in range(5):
        t = .1550 + k * .0068
        out += [(P(t), D, .0215), (P(t + .0024), D, .0180), (P(t + .0038), D, .0180), (P(t + .0060), D, .0215)]
    out += [(P(.1905), D, .0140), (P(.1950), D, .0140)]
    inn = [(c, d, r - .0026) for c, d, r in reversed(out)]
    secs = [ring(*q) for q in out + inn]
    secs.append(secs[0])
    lib.loft("steering_bellows", secs, cap=False, mat="rubber", asm=a, smooth=70)
    return a


def intermediate():
    a = Asm("steering_intermediate", "Intermediate steering shaft", "chassis", out=(0, 0, 1))
    d = (J2 - J1).normalized()
    lib.cyl("inter_shaft", tuple(J1 + d * .0480), tuple(J2 - d * .0480), .0105, seg=28, mat=BLACK, asm=a)
    T.splined("inter_spline_i", tuple(J1 + d * .0300), tuple(J1 + d * .0500), .0102, 36, a, depth=.0007)
    T.splined("inter_spline_o", tuple(J2 - d * .0500), tuple(J2 - d * .0300), .0102, 36, a, depth=.0007)
    ujoint(a, "ujoint_lower", J1, -D, d)
    ujoint(a, "ujoint_upper", J2, -d, COLUMN)
    return a


def cover():
    """Sheet cover 32 over the intermediate shaft: arched trough with flanges, a bulge over the upper joint."""
    a = Asm("steering_cover", "Steering shaft cover", "chassis", out=(0, 0, 1))
    d = J2 - J1
    L = d.length
    d.normalize()
    u = Vector((d.x, d.y, 0)).normalized()
    w = Vector((-u.y, u.x, 0))
    up = Vector((0, 0, 1))
    st = [(-.034, .036, .038, -.022), (-.024, .038, .040, -.021), (.020, .038, .040, -.018), (.150, .035, .033, -.018), (L - .110, .036, .034, -.018), (L - .070, .046, .046, -.018), (L - .010, .052, .056, -.018), (L + .022, .049, .061, -.018),
          (L + .036, .042, .058, -.018)]
    from .panel import Sheet
    S = np.array(st)
    tt = np.linspace(S[0, 0], S[-1, 0], 60)
    hw, hh, zb = (np.interp(tt, S[:, 0], S[:, k]) for k in (1, 2, 3))
    k3 = np.array([1, 2, 3, 2, 1]) / 9
    sm = lambda q: np.convolve(np.pad(q, 2, mode="edge"), k3, "valid")                                    # noqa: E731
    hw, hh = sm(hw), sm(hh)
    G, Ou = [], []
    for t, b, h, z in zip(tt, hw, hh, zb):
        c = J1 + d * t
        foot = lambda p: max(float(shelf0((c + w * p).x)), float(shelf((c + w * p).x, (c + w * p).y))) + .0014 - c.z                                         # noqa: E731, B023
        sec, o = [(-b - .016, foot(-b - .016)), (-b - .003, foot(-b - .003))], [(0, 1), (-.4, 1)]
        for x in np.linspace(math.pi, 0, 19):
            cx, sx = math.cos(x), math.sin(x)
            p, k = b * math.copysign(abs(cx) ** .7, cx), sx ** .7
            sec.append((p, (foot(p) + .003) * (1 - k) + h * k))
            o.append((cx, sx + .2))
        sec += [(b + .003, foot(b + .003)), (b + .016, foot(b + .016))]
        o += [(.4, 1), (0, 1)]
        G.append([tuple(c + w * p + up * q) for p, q in sec])
        Ou.append([tuple(w * p + up * q) for p, q in o])
    Sheet.patch(np.array(G), np.array(Ou)).cut(lambda P: P[:, 0] - C.X_FIREWALL_F + .0020).solid("steering_cover_sheet", "paint_inner", a, thick=.0010, flange=.0005, inner="paint_inner")
    # 33: two speed nuts on the studs of the luggage compartment
    for k, (t, v) in enumerate(((.060, 1), (L - .150, -1))):
        i = int(np.argmin(abs(tt - t)))
        c = J1 + d * tt[i] + w * v * (hw[i] + .0095)
        c.z = float(shelf0(c.x)) + .0030
        lib.box(f"cover_speed_nut{k}", c.x - .0080, c.x + .0080, c.y - .0080, c.y + .0080, c.z, c.z + .0022, mat="zinc", asm=a, bevel=.0006)
        lib.cyl(f"cover_stud{k}", (c.x, c.y, c.z - .0060), (c.x, c.y, c.z + .0070), .0024, seg=14, edge=.0004, mat="zinc", asm=a)
    return a


def body_side(shell):
    """What the body carries for this unit: collar of the floor's hole, bracket of the shaft bearing."""
    lib.ring("steer_collar", tuple(P(.1080)), tuple(P(.1275)), .0480, .0466, seg=56, mat="paint_inner", asm=shell)
    p0, p1 = P(.2130, 0, -.0002), P(.2370, 0, -.0002)
    q = [(p0.x, p0.z), (p1.x, p1.z), (p1.x + .005, .3700), (p1.x + .008, float(pan(p1.x + .008)) - .0008), (p0.x - .010, float(pan(p0.x - .010)) - .0008), (p0.x - .003, .3600)]
    for s in (-1, 1):
        lib.prism(f"steer_bracket{s}", q, "XZ", s * .0245, s * .0410, mat="paint_inner", asm=shell, bevel=.002)
    lib.box("steer_bracket_web", p0.x + .002, p1.x + .004, -.0245, .0245, float(pan(p1.x)) - .0008, p0.z - .0290, mat="paint_inner", asm=shell, bevel=.002)


def build():
    shell = next((x for x in lib.ASSEMBLIES if x.key == "body_shell"), None)
    rack()
    for sd, s, nm in SIDES:
        tie_rod(sd, s, nm)
    shaft()
    boot()
    bearing()
    intermediate()
    cover()
    if shell:
        body_side(shell)
