"""Porsche 911 SC (1983): rear axle - trailing arms, torsion bars with spring plates, hubs, half shafts, anti-roll bar, shocks.

Catalogue sections 501-00 and 502-00. The arm's outline in plan is read off photo 246 (scale: pivot, spring plate and shock
absorber eye), the bolts of the spring plate off photos 236, 237, the body points are the factory's dimensions (spec.py).
"""
import math
import numpy as np
from mathutils import Vector
from carkit import lib
from carkit.lib import Asm
from . import spec as C
from . import kit as T
from .kit import Y3
from .spec import X_DIFF, Z_DIFF, to_car

SIDES = (("L", -1, "left"), ("R", 1, "right"))
ARM_LUG, LUG_AXIS = (2.1120, .3930, .2960), (.450, .893, 0)      # hole for the end of the brake hose, photo 242 [F]
BLACK, GREEN, CAST = "black_paint", "bilstein", "arm_cast"
WX, WZ = C.WHEELBASE, C.Z_AXLE
TX, _, TZ = C.P_TORSION_R

# bolts of the spring plate, x and z (photos 236, 237) [F]
BA, BU = (2.118, .157), (2.1365, .229)                       # 27: lower and upper prong
BB, BC = (2.052, .222), (2.023, .232)                        # eccentrics 31 and 32
BD, BE = (1.921, .264), (1.875, .2845)                       # joint of the two-piece plate
U, N = (.885, -.465), (.465, .885)                           # axes of the plate: along it and square to it
Y_PLATE = (.5490, .5540)
CALLIPER = [math.radians(a) for a in (145, 199)]             # mounting ears of the calliper, seen from the left side: + is up, 180 front
R_EAR = .0880


def st(s, t):
    """Point of the spring plate at s along, t square to it, from the torsion bar."""
    return (TX + U[0] * s + N[0] * t, TZ + U[1] * s + N[1] * t)


def ear(k):
    return (WX + R_EAR * math.cos(CALLIPER[k]), WZ + R_EAR * math.sin(CALLIPER[k]))


# ------------------------------------------------------------------------------------------------ 501-00
def trailing_arm(sd, s, nm):
    a = Asm("trailing_arm_" + sd, "Rear trailing arm, " + nm, "axles", info={"Material": "Cast aluminium"}, out=(0, s * .4, -1))
    px, py, pz = C.P_ARM_PIVOT
    yc = lambda x, z, y0, y1, r, seg=32: lib.cyl("ta", (x, s * y0, z), (x, s * y1, z), r, seg=seg)            # noqa: E731
    # body: sections between the two edges seen from below; height from the side views
    st_ = [((1.8580, .2180), (1.8765, .1870), .332, .0190), ((1.8840, .2400), (1.9200, .2130), .314, .0260), ((1.912, .285), (1.968, .249), .285, .0320), ((1.948, .324), (2.007, .285), .259, .0355),
           ((1.983, .362), (2.048, .321), .238, .0385), ((2.004, .389), (2.093, .350), .223, .0410), ((2.019, .411), (2.134, .380), .212, .0430), ((2.028, .440), (2.180, .415), .204, .0445),
           ((2.034, .470), (2.222, .452), .199, .0450), ((2.037, .500), (2.262, .492), .197, .0450), ((2.040, .526), (2.285, .526), .197, .0440)]
    secs = []
    for (x0, y0), (x1, y1), zc, h in st_:
        n = 2.3 if x0 < 2.0 else 3.0
        c, d = Vector(((x0 + x1) / 2, s * (y0 + y1) / 2, zc)), Vector(((x1 - x0) / 2, s * (y1 - y0) / 2, 0))
        secs.append([tuple(c + d * u + Vector((0, 0, h * v))) for u, v in T.rounded(1, 1, n, 36)])
    obs = [lib.loft("ta0", secs)]
    # eye on the pivot bolt, which the factory's floor plan shows turned by 20.5 degrees
    O, et, ea = Vector((px, s * py, pz)), Vector((math.cos(C.ARM_SKEW), s * math.sin(C.ARM_SKEW), 0)), Vector((-math.sin(C.ARM_SKEW), s * math.cos(C.ARM_SKEW), 0))
    at = lambda u: tuple(O + ea * u)                                                                      # noqa: E731
    pc = lambda u0, u1, r, seg=40: lib.cyl("ta", at(u0), at(u1), r, seg=seg)                              # noqa: E731
    obs.append(pc(-.0245, .0245, .0200))
    # flange toward the spring plate, running back to the eye of the shock absorber
    out = [(2.010, .249), (2.030, .205), (2.092, .142), (2.120, .134), (2.150, .140), (2.250, .172), (2.335, .200), (2.360, .214), (2.361, .238), (2.340, .300), (2.330, .352), (2.295, .378), (2.245, .378), (2.212, .345),
           (2.190, .285), (2.160, .254), (2.120, .250), (2.060, .247), (2.030, .258)]
    obs.append(lib.prism("ta1", lib.fillet2d([(x, z, .010) for x, z in out], .010, 4), "XZ", s * .5200, s * .5360))
    for x, z in (BA, BU, BB, BC):
        obs.append(yc(x, z, .5200, .5488, .0175))
    # hub housing with its counterbore for the joint, ears of the calliper
    obs.append(yc(WX, WZ, .5180, .5680, .0670, 56))
    obs.append(yc(WX, WZ, .5600, .6168, .0580, 56))
    for k in (0, 1):
        x, z = ear(k)
        obs.append(yc(x, z, .5880, .6100, .0145))
        q = lib.fillet2d([(x + .0120 * math.sin(CALLIPER[k]), z - .0120 * math.cos(CALLIPER[k])), (x - .0120 * math.sin(CALLIPER[k]), z + .0120 * math.cos(CALLIPER[k])),
                          (WX + .040 * math.cos(CALLIPER[k] + .42), WZ + .040 * math.sin(CALLIPER[k] + .42)), (WX + .040 * math.cos(CALLIPER[k] - .42), WZ + .040 * math.sin(CALLIPER[k] - .42))], .002, 2)
        obs.append(lib.prism("ta2", q, "XZ", s * .5900, s * .6080))
    # shock absorber: boss with the thread for bolt 8
    x, _, z = C.P_SHOCK_LOW
    obs.append(yc(x, z, .4860, .5340, .0215))
    # ear of the anti-roll bar's link
    lx, ly, lz = LINK_TOP
    obs.append(yc(lx, lz, ly - .0320, ly - .0160, .0165))
    obs.append(T.spine("ta3", [((lx, s * (ly - .024), lz), .0080, .0140), ((lx + .030, s * (ly - .026), lz - .010), .0085, .0150), ((lx + .060, s * (ly - .030), lz - .025), .0090, .0150)], n=4, smooth_pts=3))
    # lug of the brake hose near the rear edge, on top
    L, w = Vector((ARM_LUG[0], s * ARM_LUG[1], ARM_LUG[2])), Vector((LUG_AXIS[0], s * LUG_AXIS[1], 0))
    obs.append(T.pl("ta4", [(-.0150, -.0600), (.0300, -.0600), (.0135, .0080), (.0080, .0135), (-.0080, .0135), (-.0135, .0080)], L, Vector((-w.y, w.x, 0)) * s, Vector((0, 0, 1)), -.0050, .0050, n=w, bevel=0))
    cut = [pc(-.0500, .0500, .0163), yc(WX, WZ, .510, .5665, .0552, 56), yc(WX, WZ, .560, .5715, .0330, 48), yc(WX, WZ, .5710, .630, .0400, 56)]
    cut += [yc(BA[0], BA[1], .4600, .5205, .0260), yc(BB[0], BB[1], .4700, .5205, .0190), yc(BU[0], BU[1], .4700, .5205, .0190), yc(BC[0], BC[1], .4900, .5205, .0180)]
    cut += [yc(q[0], q[1], .5000, .5600, r) for q, r in ((BA, .0064), (BU, .0064), (BB, .0150), (BC, .0120))]
    cut += [yc(*ear(k), .5700, .6200, .0062, 20) for k in (0, 1)]
    # room of the body's two ears, which stand 57 apart, and of the threaded tube between them
    q = [(-.0600, -.0430), (-.0020, -.0430)] + lib.arc2d(-.0020, -.0061, .0370, -89, 89, 20) + [(-.0020, .0310), (-.0600, .0310)]
    cut += [T.pl("tc3", q, tuple(O), tuple(et), (0, 0, 1), *sorted((k * .0252, k * .0400)), n=tuple(ea), bevel=0) for k in (-1, 1)]
    gx, gy, _ = C.P_GEARBOX_MOUNT
    cut.append(lib.cyl("tc4", (gx, s * gy, .27), (gx, s * gy, .37), .0108, seg=32))
    cut += [lib.cyl("tc1", (2.180, s * .5010, .120), (2.180, s * .5010, .205), .0165, seg=36), yc(x, z, .4700, .5250, .0071, 24), yc(lx, lz, .420, .480, .0062, 20),
            lib.cyl("tc2", L - w * .02, L + w * .02, .0060, seg=20)]
    T.cast("arm_casting_" + sd, obs, a, CAST, voxel=.0018, it=9, cut=cut)
    # 3 flange mounts with their washers, 5 pivot bolt, 6 nut
    for k in (-1, 1):
        lib.lathe(f"arm_mount_{sd}{k}", [(.0090, 0), (.0160, 0), (.0162, .0248), (.0194, .0250), (.0194, .0278), (.0090, .0278)], origin=(px, s * py, pz), axis=tuple(ea * k), seg=40, closed=True, mat="rubber", asm=a)
    lib.ring("arm_sleeve_" + sd, at(-.0284), at(.0284), .0090, .0072, seg=28, mat="steel", asm=a)
    T.bolt("arm_pivot_bolt_" + sd, at(-.0341), tuple(-ea), .022, a, h=.0088, washer=.0130, shank=.0069, L=.0900)
    T.nut("arm_pivot_nut_" + sd, at(.0341), tuple(ea), .022, a, h=.0110, bore=.0070, washer=.0130, nyloc=True, stud=.004)
    return a


def wheel_bearing(sd, s, nm, arm):
    a = Asm("wheel_bearing_" + sd, "Rear wheel bearing, " + nm, "axles", parent=arm, info={"Size": "42 x 80 x 42"}, out=(0, s, 0))
    o = (WX, s * .5725, WZ)
    lib.lathe("bearing_outer_" + sd, [(.0345, 0), (.0390, 0), (.0399, .001), (.0399, .041), (.0390, .042), (.0345, .042)], origin=o, axis=(0, s, 0), seg=60, closed=True, mat="steel_brushed", asm=a)
    lib.lathe("bearing_inner_" + sd, [(.0211, 0), (.0275, 0), (.0275, .042), (.0211, .042)], origin=o, axis=(0, s, 0), seg=48, closed=True, mat="steel_brushed", asm=a)
    for k, h in enumerate((.0015, .0385)):
        lib.ring(f"bearing_seal_{sd}{k}", (WX, s * (.5725 + h), WZ), (WX, s * (.5725 + h + .002), WZ), .0346, .0274, seg=48, mat="rubber", asm=a)
    # 8 bearing cover: ring with four ears, 9 bolts M8 x 22 with 10
    pts, hol = [], []
    for k in range(4):
        q = math.radians(45 + 90 * k)
        for t in np.linspace(-.785, .785, 13)[:-1]:
            w = max(0, 1 - abs(t) / .30)
            r = .0440 + .0095 * (w * w * (3 - 2 * w))
            pts.append((WX + r * math.cos(q + t), WZ + r * math.sin(q + t)))
        hol.append((WX + .0460 * math.cos(q), WZ + .0460 * math.sin(q)))
    lib.prism("bearing_cover_" + sd, pts, "XZ", s * .6170, s * .6200, holes=[lib.circle2d(WX, WZ, .0335, 48)] + [lib.circle2d(x, z, .0042, 16) for x, z in hol], mat="zinc_yellow", asm=a, bevel=.0005)
    for k, (x, z) in enumerate(hol):
        T.bolt(f"bearing_bolt_{sd}{k}", (x, s * .6223, z), (0, s, 0), .013, a, h=.0053, washer=.0068, shank=.0039, L=.0200, wt=.0012)
    return a


def hub(sd, s, nm):
    a = Asm("hub_rear_" + sd, "Rear hub, " + nm, "axles", out=(0, s, 0))
    y0 = C.Y_HUB_R - .0080
    o, ax = (WX, s * y0, WZ), (0, s, 0)
    lib.lathe("hub_r_" + sd, [(.0150, -.1190), (.0205, -.1190), (.0210, -.1180), (.0210, -.0885), (.0290, -.0870), (.0305, -.0400), (.0360, -.0260), (.0560, -.0170), (.0740, -.0150), (.0750, -.0140), (.0750, -.0008),
                              (.0742, 0), (.0452, 0), (.0447, .0010), (.0447, .0068), (.0438, .0078), (.0362, .0078), (.0355, .0090), (.0355, .0165), (.0343, .0178), (.0290, .0178), (.0275, .0165), (.0265, -.0060), (.0150, -.0080)],
              origin=o, axis=ax, seg=72, closed=True, mat="cast_iron", asm=a)
    for k in range(5):
        t = math.pi / 2 + 2 * math.pi * k / 5
        x, z = WX + .065 * math.cos(t), WZ + .065 * math.sin(t)
        T.thread(f"hub_r_stud_{sd}{k}", (x, s * (y0 - .0010), z), (x, s * (C.Y_HUB_R + .0300), z), .0070, a, "steel")
        lib.cyl(f"hub_r_studhead_{sd}{k}", (x, s * (y0 - .0195), z), (x, s * (y0 - .0150), z), .0095, seg=24, edge=.0008, mat="steel", asm=a)
    # 24 washer, 23 castle nut, 25 cotter 4 x 40
    lib.ring("hub_r_washer_" + sd, (WX, s * (y0 - .0078), WZ), (WX, s * (y0 - .0040), WZ), .0225, .0105, seg=36, mat="steel", asm=a)
    T.castle("hub_r_nut_" + sd, (WX, s * (y0 - .0039), WZ), (0, s, 0), .032, a, mat="steel_dark", h=.0210, bore=.0100, stud=0)
    return a


def bent(p0, d0, p1, d1, k=16):
    """Smooth centre line between two points with given directions."""
    p0, p1 = Vector(p0), Vector(p1)
    L = (p1 - p0).length
    m0, m1 = Vector(d0).normalized() * L, Vector(d1).normalized() * L
    out = []
    for t in np.linspace(0, 1, k):
        out.append(p0 * (2 * t ** 3 - 3 * t * t + 1) + m0 * (t ** 3 - 2 * t * t + t) + p1 * (-2 * t ** 3 + 3 * t * t) + m1 * (t ** 3 - t * t))
    return out


def cv_joint(a, name, c, d, sh, r=.0500):
    """Constant velocity joint 14A with cap 17, cup spring, boot 17A, clamps 18 and six bolts 20 with double washers 22.
    c - face of the joint against its flange, d - from the flange to the shaft, sh - direction of the shaft."""
    c, d, sh = Vector(c), Vector(d).normalized(), Vector(sh).normalized()
    u, v, _ = T.basis(d)
    lib.lathe(name + "_race", [(.0370, 0), (r - .0008, 0), (r, .0008), (r, .0305), (r - .0008, .0320), (.0370, .0320)], origin=c, axis=d, seg=60, closed=True, mat="steel_brushed", asm=a)
    lib.lathe(name + "_inner", [(.0120, .0020), (.0240, .0020), (.0265, .0100), (.0265, .0220), (.0240, .0300), (.0120, .0300)], origin=c, axis=d, seg=36, closed=True, mat="steel_brushed", asm=a)
    for k in range(6):
        t = 2 * math.pi * k / 6 + .26
        lib.sphere(f"{name}_ball{k}", tuple(c + d * .0160 + (u * math.cos(t) + v * math.sin(t)) * .0320), .0095, seg=20, rings=10, mat="chrome", asm=a)
    # gasket 19, wavy outline
    pts = [((r - .0010 - .0022 * (1 + math.cos(6 * t)) / 2) * math.cos(t), (r - .0010 - .0022 * (1 + math.cos(6 * t)) / 2) * math.sin(t)) for t in np.linspace(0, 2 * math.pi, 72, endpoint=False)]
    T.pl(name + "_gasket", pts, c, u, v, -.0008, 0, n=d, holes=[(0, 0, .0365)], mat="gasket", asm=a, bevel=0)
    # cap 17: flange with a neck for the boot
    lib.lathe(name + "_cap", [(.0360, .0322), (r + .0008, .0322), (r + .0010, .0326), (r + .0010, .0345), (.0400, .0350), (.0375, .0380), (.0370, .0500), (.0385, .0510), (.0385, .0525), (.0350, .0525), (.0350, .0350)], origin=c,
              axis=d, seg=56, closed=True, mat="zinc_yellow", asm=a)
    P = [c + d * .0490] + bent(c + d * .0560, d, c + d * .0560 + sh * .0760, sh, 18)
    rad = [.0402, .0405, .0420, .0425, .0360, .0305, .0360, .0385, .0320, .0265, .0315, .0335, .0275, .0225, .0268, .0282, .0225, .0178, .0172]
    n = len(P)
    ring = lambda k, q: [tuple(P[k] + (T.basis(ta[k])[0] * math.cos(x) + T.basis(ta[k])[1] * math.sin(x)) * q) for x in np.linspace(0, 2 * math.pi, 44, endpoint=False)]     # noqa: E731
    ta = [(P[min(k + 1, n - 1)] - P[max(k - 1, 0)]).normalized() for k in range(n)]
    secs = [ring(k, rad[k]) for k in range(n)] + [ring(k, max(rad[k] - .0022, .0146)) for k in reversed(range(n))]
    lib.loft(name + "_boot", secs + [secs[0]], cap=False, mat="rubber", asm=a, smooth=70)
    lib.lathe(name + "_clamp", [(.0404, 0), (.0416, 0), (.0416, .0060), (.0404, .0060)], origin=c + d * .0495, axis=d, seg=52, closed=True, mat="zinc", asm=a)
    lib.lathe(name + "_clamp2", [(.0174, 0), (.0186, 0), (.0186, .0050), (.0174, .0050)], origin=P[-1] - sh * .0045, axis=sh, seg=36, closed=True, mat="zinc", asm=a)
    for k in range(6):
        t = 2 * math.pi * k / 6
        p = c + (u * math.cos(t) + v * math.sin(t)) * .0430 + d * .0346
        T.allen(f"{name}_bolt{k}", tuple(p + d * .0016), d, .0064, a, mat="zinc_yellow", h=.0080, washer=0, L=.0460)
    for k in range(3):
        arc = [(.0490 * math.cos(x), .0490 * math.sin(x)) for x in np.linspace(-.17, math.pi / 3 + .17, 9)] + [(.0386 * math.cos(x), .0386 * math.sin(x)) for x in np.linspace(math.pi / 3 + .17, -.17, 9)]
        w = 2 * math.pi * k / 3
        T.pl(f"{name}_plate{k}", arc, c + d * .0346, u * math.cos(w) + v * math.sin(w), v * math.cos(w) - u * math.sin(w), 0, .0016, n=d, r=.0010, nseg=2, mat="zinc", asm=a, bevel=.0002)
    return P[-1]


SHAFT_IN = to_car((X_DIFF, .1180, Z_DIFF))                   # face of the inner joint on the gearbox's output flange: y [F] photo 246; x, z = axis of the differential


def half_shaft(sd, s, nm):
    a = Asm("half_shaft_" + sd, "Half shaft, " + nm, "axles", info={"Joints": "Lobro, 100 mm"}, out=(0, 0, -1))
    ax = (0, s, 0)
    # 13 stub axle: flange, splined shaft, thread
    lib.lathe("stub_" + sd, [(0, 0), (.0190, 0), (.0190, -.0040), (.0300, -.0040), (.0300, 0), (.0455, 0), (.0465, .0010), (.0465, .0100), (.0455, .0110), (.0290, .0120), (.0205, .0170), (.0205, .0230), (0, .0230)], origin=(WX, s * .5510, WZ),
              axis=ax, seg=60, mat="steel_dark", asm=a)
    T.splined("stub_spline_" + sd, (WX, s * .5735, WZ), (WX, s * .6900, WZ), .0148, 32, a, mat="steel_brushed", depth=.0010)
    T.thread("stub_thread_" + sd, (WX, s * .6895, WZ), (WX, s * .7180, WZ), .0099, a, "steel_brushed")
    p0, p1 = Vector((WX, s * .5500, WZ)), Vector(Y3(SHAFT_IN, s))
    c0, c1 = p0 - Vector(ax) * .0160, p1 + Vector(ax) * .0160
    sh = (c1 - c0).normalized()
    e0 = cv_joint(a, "cv_outer_" + sd, p0, Vector((0, -s, 0)), sh)
    e1 = cv_joint(a, "cv_inner_" + sd, p1, Vector((0, s, 0)), -sh)
    lib.cyl("half_shaft_bar_" + sd, tuple(c0), tuple(c1), .0143, seg=32, mat=BLACK, asm=a)
    for k, (c, d) in enumerate(((c0, -sh), (c1, sh))):                                                    # 15 circlips
        lib.ring(f"half_shaft_clip_{sd}{k}", tuple(c + d * .0145), tuple(c + d * .0158), .0170, .0135, seg=32, mat="steel", asm=a)
        lib.cyl(f"half_shaft_end_{sd}{k}", tuple(c), tuple(c + d * .0150), .0142, seg=28, mat="steel", asm=a)
    return a


def spring_plate(sd, s, nm):
    a = Asm("spring_plate_" + sd, "Spring plate, " + nm, "axles", out=(0, s, 0))
    y = lambda v: s * v                                                                                   # noqa: E731
    # hub with the splines, sheet lever welded to it
    lib.ring("plate_hub_" + sd, (TX, y(.5020), TZ), (TX, y(.5915), TZ), .0230, .0152, seg=44, mat="steel_dark", asm=a, bevel=.0008)
    lev = [(.0345 * math.cos(q), .0345 * math.sin(q)) for q in np.linspace(math.radians(62), math.radians(298), 22)] + [(.100, -.0400), (.188, -.0385), (.188, .0370), (.100, .0400)]
    lib.prism("plate_lever_" + sd, [st(*q) for q in lib.fillet2d([(u, v, .008 if u > .09 else .0) for u, v in lev], .008, 4)], "XZ", y(.5545), y(.5595), holes=[lib.circle2d(TX, TZ, .0232, 40)], mat=BLACK, asm=a, bevel=.0008)
    lib.lathe("plate_collar_" + sd, [(.0228, 0), (.0310, 0), (.0290, .0030), (.0240, .0060), (.0228, .0060)], origin=(TX, y(.5594), TZ), axis=(0, s, 0), seg=44, closed=True, mat=BLACK, asm=a)
    # the plate with its fork
    o = [(.0600, -.0360), (.1530, -.0440), (.3000, -.0360), (.3600, -.0215), (.4000, -.0190), (.4070, 0), (.4000, .0170), (.3450, .0190), (.3230, .0260), (.3190, .0370), (.3230, .0480), (.3450, .0540), (.4000, .0560), (.4070, .0730), (.4000, .0900),
         (.3400, .0920), (.3000, .0640), (.1530, .0420), (.0600, .0380)]
    q = lib.fillet2d([(u, v, .009) for u, v in o], .009, 4)
    hol = [lib.circle2d(*BA, .0064, 20), lib.circle2d(*BU, .0064, 20), lib.circle2d(*BB, .0085, 20), lib.circle2d(*BC, .0070, 20), lib.circle2d(*BD, .0075, 20), lib.circle2d(*BE, .0064, 20)]
    lib.prism("plate_sheet_" + sd, [st(*p) for p in q], "XZ", y(Y_PLATE[0]), y(Y_PLATE[1]), holes=hol, mat="zinc_yellow", asm=a, bevel=.0008)
    # rubber bushes: one in the end of the cross tube, one in the cover
    lib.lathe("plate_bush_i_" + sd, [(.0231, 0), (.0300, 0), (.0305, .003), (.0305, .0385), (.0312, .0394), (.0352, .0394), (.0352, .0420), (.0231, .0420)], origin=(TX, y(.5060), TZ), axis=(0, s, 0), seg=48, closed=True, mat="rubber", asm=a)
    lib.lathe("plate_bush_o_" + sd, [(.0246, .0052), (.0330, .0020), (.0338, .0030), (.0338, .0250), (.0320, .0280), (.0231, .0280), (.0231, .0062)], origin=(TX, y(.5600), TZ), axis=(0, s, 0), seg=48, closed=True, mat="rubber", asm=a)
    out, inn = (0, s, 0), (0, -s, 0)
    # 27 bolts, 28 nuts, 29 washers, 30 lock washers
    for k, (x, z) in enumerate((BA, BU)):
        T.bolt(f"plate_bolt_{sd}{k}", (x, y(.5541), z), out, .019, a, h=.0075, washer=.0120, shank=.0059, L=.0400, wt=.0032)
        T.nut(f"plate_nut_{sd}{k}", (x, y(.5199), z), inn, .019, a, h=.0100, bore=.0060, washer=.0120, stud=.003, wt=.0025)
    # 31, 32 eccentrics with nuts 33, 33A outside
    for k, (q, r, af, ra) in enumerate(((BB, .0168, .022, .0070), (BC, .0134, .019, .0060))):
        x, z = q
        T.nut(f"plate_ecc_nut_{sd}{k}", (x, y(.5541), z), out, af, a, h=af * .50, bore=ra, washer=r * .92, stud=.002, wt=.0030)
        lib.cyl(f"plate_ecc_shank_{sd}{k}", (x, y(.5200), z), (x, y(.5620), z), ra, seg=20, mat="zinc", asm=a)
        lib.cyl(f"plate_ecc_cam_{sd}{k}", (x + .003, y(.5205), z), (x + .003, y(.5470), z), {0: .0146, 1: .0116}[k], seg=32, mat="zinc", asm=a)
        T.bolt(f"plate_ecc_head_{sd}{k}", (x, y(.5204), z), inn, af, a, h=.0080)
    # joint of the lever and the plate: adjusting eccentric and lock bolt
    x, z = BD
    lib.prism("plate_adjust_guide_" + sd, [(x + u * U[0] + v * N[0], z + u * U[1] + v * N[1]) for u, v in lib.rect2d(-.0210, .0210, -.0180, .0180, .003)], "XZ", y(.5596), y(.5620), mat="zinc_yellow", asm=a, bevel=.0005)
    T.nut("plate_adjust_nut_" + sd, (x, y(.5621), z), out, .022, a, h=.0110, bore=.0080, washer=.0140, stud=.003)
    lib.cyl("plate_adjust_shank_" + sd, (x, y(.5470), z), (x, y(.5650), z), .0074, seg=20, mat="zinc", asm=a)
    T.bolt("plate_adjust_head_" + sd, (x, y(.5488), z), inn, .024, a, h=.0040)
    x, z = BE
    T.nut("plate_lock_nut_" + sd, (x, y(.5596), z), out, .019, a, h=.0100, bore=.0060, washer=.0120, stud=.003)
    lib.cyl("plate_lock_shank_" + sd, (x, y(.5470), z), (x, y(.5650), z), .0058, seg=20, mat="zinc", asm=a)
    T.bolt("plate_lock_head_" + sd, (x, y(.5488), z), inn, .019, a, h=.0040)
    return a


def plate_cover(sd, s, nm):
    a = Asm("spring_plate_cover_" + sd, "Torsion bar cover, " + nm, "axles", out=(0, s, 0))
    y0 = .5770                                                                                            # rear bolts stand on spacers 38, 33 long
    Q = lambda pts: [(TX + u, TZ + v) for u, v in pts]                                                    # noqa: E731
    out = [(-.0440, .0770, .010), (.0520, .0870, .010), (.0520, -.0850, .012), (.0100, -.0900, .012), (-.0460, -.0700, .016)]
    obs = [lib.prism("co0", Q(lib.fillet2d(out, .010, 5)), "XZ", s * y0, s * (y0 + .0065)),
           lib.cyl("co1", (TX, s * .5720, TZ), (TX, s * .6000, TZ), .0425, seg=48),
           # front wall down to the body
           lib.prism("co2", Q(lib.fillet2d([(-.0440, .0700), (-.0360, .0700), (-.0360, -.0740), (-.0460, -.0700)], .003, 3)), "XZ", s * .5530, s * y0)]
    for v in (.0560, -.0560):
        obs.append(lib.prism("co3", Q([(-.0060, v - .0040), (.0060, v - .0040), (.0060, v + .0040), (-.0060, v + .0040)]), "XZ", s * (y0 + .004), s * (y0 + .0130)))
    for u, v in C.COVER_BOLTS:
        obs.append(lib.cyl("co4", (TX + u, s * (y0 - (.0270 if u < 0 else 0)), TZ + v), (TX + u, s * (y0 + .0080), TZ + v), .0125, seg=28))
    cut = [lib.cyl("cc0", (TX, s * .5600, TZ), (TX, s * .5905, TZ), .0342, seg=48), lib.cyl("cc1", (TX, s * .5850, TZ), (TX, s * .6100, TZ), .0245, seg=44)]
    cut += [lib.cyl("cc2", (TX + u, s * .5300, TZ + v), (TX + u, s * .6000, TZ + v), .0053, seg=20) for u, v in C.COVER_BOLTS]
    T.cast("cover_casting_" + sd, obs, a, "zinc_yellow", voxel=.0015, it=10, cut=cut)
    lib.cyl("cover_cap_" + sd, (TX, s * .5925, TZ), (TX, s * .5965, TZ), .0243, seg=40, edge=.0010, mat="rubber", asm=a)
    for k, (u, v) in enumerate(C.COVER_BOLTS):
        T.bolt(f"cover_bolt_{sd}{k}", (TX + u, s * (y0 + .0080), TZ + v), (0, s, 0), .017, a, h=.0066, washer=.0105, shank=.0049, L=.0520 if u > 0 else .0300, wt=.0022)
        if u > 0:
            lib.lathe(f"cover_spacer_{sd}{k}", [(.0054, 0), (.0100, 0), (.0100, .0270), (.0160, .0280), (.0180, .0290), (.0180, .0328), (.0054, .0328)], origin=(TX + u, s * .5441, TZ + v), axis=(0, s, 0), seg=36, closed=True, mat="zinc", asm=a)
    return a


def torsion_bar(sd, s, nm):
    a = Asm("torsion_bar_r_" + sd, "Rear torsion bar, " + nm, "axles", info={"Diameter": "24.1 mm"}, out=(0, s, 0))
    P = lambda y: (TX, s * y, TZ)                                                                         # noqa: E731
    T.splined("torsion_r_i_" + sd, P(.0010), P(.0240), .0135, 40, a)
    lib.lathe("torsion_r_" + sd, [(.0132, 0), (.01205, .012), (.01205, .526), (.0147, .5400)], origin=P(.0235), axis=(0, s, 0), seg=32, mat="steel_dark", asm=a)
    T.splined("torsion_r_o_" + sd, P(.5630), P(.5900), .0150, 44, a)
    lib.lathe("torsion_r_mark_" + sd, [(.0123, 0), (.0123, .014)], origin=P(.3000), axis=(0, s, 0), seg=32, mat="mark_yellow", asm=a)
    return a


# ------------------------------------------------------------------------------------------------ 502-00
BAR = (1.8690, .1720)                                        # x, z of the bar: it lies in the channel of the gearbox carrier, 25 mm behind its rear studs [F: two cars from below and from behind]
Y_CLAMP = .4830
LINK_LOW, LINK_TOP = (2.0180, .4940, .1720), (2.0050, .4800, .2360)


def stabiliser():
    a = Asm("stabiliser_rear", "Rear anti-roll bar", "axles", info={"Diameter": "18 mm"}, out=(0, 0, -1))
    x, z = BAR
    lx, ly, lz = LINK_LOW
    half = [(x, .4200, z), (x, .5175, z), (1.9600, .5175, .1775)]
    full = [(p[0], -p[1], p[2]) for p in reversed(half)] + half
    lib.tube("stabiliser_r", lib.fillet3d(full, .024, 8), .0090, seg=22, mat=BLACK, asm=a)
    for sd, s, _ in SIDES:
        e = Vector((lx - 1.960, 0, lz - .1775)).normalized()
        up = Vector((0, 0, 1))
        c0 = Vector((1.9580, s * .5175, .1777))
        secs = []
        for u, b, h, n in ((0, .0090, .0090, 2), (.0180, .0075, .0110, 2.5), (.0360, .0052, .0150, 4), (.0560, .0050, .0160, 4), (.0700, .0050, .0145, 4), (.0780, .0048, .0070, 3)):
            secs.append([tuple(c0 + e * u + Vector((0, s * p, 0)) + up * q) for p, q in T.rounded(b, h, n, 28)])
        lib.loft("stab_end_" + sd, secs, mat=BLACK, asm=a)
        # 11 mounting, 13 retaining bar, 15 bolts with 14
        lib.loft("stab_r_rubber_" + sd, [[(x + p, s * (Y_CLAMP + v), z + .0030 + q) for p, q in T.rounded(w, w + .0015, 3, 32)] for v, w in ((-.0290, .0170), (-.0235, .0205), (-.0225, .0180), (.0225, .0180), (.0235, .0205), (.0290, .0170))],
                 mat="rubber", asm=a, bevel=.0010)
        arc = lambda r, k: [(x + r * math.cos(t), z + .0010 + r * math.sin(t)) for t in np.linspace(math.pi, 2 * math.pi, k)]            # noqa: E731
        o = [(x - .0325, z + .0165), (x - .0212, z + .0165)] + arc(.0212, 19) + [(x + .0212, z + .0165), (x + .0325, z + .0165)]
        i = [(x + .0325, z + .0187), (x + .0188, z + .0187)] + arc(.0188, 19)[::-1] + [(x - .0188, z + .0187), (x - .0325, z + .0187)]
        lib.prism("stab_r_clamp_" + sd, o + i, "XZ", s * (Y_CLAMP - .0215), s * (Y_CLAMP + .0215), mat=BLACK, asm=a, bevel=.0004)
        for u in (-.0265, .0265):
            T.bolt(f"stab_r_bolt_{sd}{u:+.2f}", (x + u, s * Y_CLAMP, z + .0164), (0, 0, -1), .013, a, h=.0053, washer=.0072, shank=.0039, L=.0180)
        # 12 link with its two rubber eyes, 17, 18, 19
        A, B = Vector(Y3(LINK_LOW, s)), Vector(Y3(LINK_TOP, s))
        d = (B - A).normalized()
        T.spine("stab_link_" + sd, [(tuple(A + d * .0160), .0075, .0060), (tuple((A + B) / 2), .0060, .0055), (tuple(B - d * .0160), .0075, .0060)], n=3, up=(1, 0, 0), smooth_pts=4, mat=BLACK, asm=a)
        for k, p in enumerate((A, B)):
            v = Vector((0, s, 0))
            lib.ring(f"stab_link_eye_{sd}{k}", tuple(p - v * .0120), tuple(p + v * .0120), .0205, .0178, seg=40, mat=BLACK, asm=a, bevel=.0008)
            lib.ring(f"stab_link_rubber_{sd}{k}", tuple(p - v * .0145), tuple(p + v * .0145), .0179, .0090, seg=36, mat="rubber", asm=a, bevel=.0010)
            lib.ring(f"stab_link_sleeve_{sd}{k}", tuple(p - v * .0158), tuple(p + v * .0158), .0092, .0062, seg=28, mat="zinc", asm=a)
        T.bolt("stab_r_bolt18_" + sd, (A.x, s * .5228, A.z), (0, s, 0), .019, a, h=.0075, washer=0, shank=.0060, L=.0600)
        T.nut("stab_r_nut18_" + sd, (A.x, s * (ly - .0160), A.z), (0, -s, 0), .019, a, h=.0100, bore=.0060, washer=.0115, nyloc=True)
        T.bolt("stab_r_bolt17_" + sd, (B.x, s * (LINK_TOP[1] + .0160), B.z), (0, s, 0), .019, a, h=.0075, washer=.0115, shank=.0060, L=.0600)
        T.nut("stab_r_nut17_" + sd, (B.x, s * (LINK_TOP[1] - .0322), B.z), (0, -s, 0), .019, a, h=.0100, bore=.0060, washer=.0115, nyloc=True, stud=.002)
    return a


def shock(sd, s, nm):
    a = Asm("shock_" + sd, "Bilstein shock absorber, " + nm, "axles", info={"Make": "Bilstein"}, out=(0, 0, -1))
    B, Tp = Vector(Y3(C.P_SHOCK_LOW, s)), Vector(Y3(C.P_SHOCK_TOP, s))
    d = (Tp - B).normalized()
    q = lambda t: tuple(B + d * t)                                                                        # noqa: E731
    v = Vector((0, s, 0))
    L = (Tp - B).length
    lib.ring("shock_eye_" + sd, tuple(B - v * .0230), tuple(B + v * .0230), .0215, .0162, seg=44, mat=GREEN, asm=a, bevel=.0010)
    lib.ring("shock_bush_" + sd, tuple(B - v * .0232), tuple(B + v * .0232), .0163, .0095, seg=36, mat="rubber", asm=a)
    lib.ring("shock_bush_sleeve_" + sd, tuple(B - v * .0240), tuple(B + v * .0240), .0096, .0072, seg=28, mat="zinc", asm=a)
    lib.lathe("shock_tube_" + sd, [(0, .0185), (.0150, .0185), (.0190, .0260), (.0262, .0330), (.0278, .0360), (.0278, .2300), (0, .2300)], origin=B, axis=d, seg=48, mat=GREEN, asm=a)
    for k, t in enumerate((.0620, .0720)):
        lib.lathe(f"shock_stripe_{sd}{k}", [(.0280, 0), (.0280, .0022)], origin=q(t), axis=d, seg=48, mat="decal_white", asm=a)
    lib.lathe("shock_sleeve_" + sd, [(.0288, 0), (.0312, 0), (.0318, .0008), (.0318, .2000), (.0300, .2030), (.0125, .2040), (.0125, .2020), (.0290, .2005)], origin=q(.2050), axis=d, seg=48, closed=True, mat=GREEN, asm=a)
    lib.cyl("shock_rod_" + sd, q(.2250), q(L - .0560), .0065, seg=24, mat="chrome", asm=a)
    # 2 additional spring, 3 ring, 5 bush inside the sleeve
    lib.lathe("shock_buffer_" + sd, [(.0068, 0), (.0190, 0), (.0215, .008), (.0180, .016), (.0220, .024), (.0185, .032), (.0225, .040), (.0195, .048), (.0245, .058), (.0260, .100), (.0068, .100)], origin=q(L - .1700), axis=d, seg=36, closed=True, mat="rubber",
              asm=a)
    lib.ring("shock_buffer_ring_" + sd, q(L - .0695), q(L - .0665), .0265, .0070, seg=36, mat="zinc", asm=a)
    lib.ring("shock_spacer_" + sd, q(L - .0660), q(L - .0370), .0110, .0066, seg=28, mat="zinc", asm=a)
    # 4 rubber mounts under and over the body's bracket, 6 washer, 7 nut
    lib.lathe("shock_mount_l_" + sd, [(.0062, -.0350), (.0205, -.0350), (.0215, -.0320), (.0200, -.0120), (.0180, -.0090), (.0105, -.0080), (.0105, .0020), (.0062, .0020)], origin=Tp, axis=d, seg=40, closed=True, mat="rubber", asm=a)
    lib.lathe("shock_mount_u_" + sd, [(.0062, .0080), (.0175, .0075), (.0205, .0110), (.0212, .0250), (.0200, .0290), (.0062, .0290)], origin=Tp, axis=d, seg=40, closed=True, mat="rubber", asm=a)
    lib.lathe("shock_washer_" + sd, [(.0055, .0292), (.0190, .0292), (.0215, .0270), (.0222, .0282), (.0195, .0312), (.0055, .0312)], origin=Tp, axis=d, seg=40, closed=True, mat="zinc", asm=a)
    lib.cyl("shock_rod_neck_" + sd, q(L - .0570), q(L + .0320), .0055, seg=20, mat="chrome", asm=a)
    T.nut("shock_nut_" + sd, q(L + .0313), d, .017, a, h=.0085, bore=.0050, stud=.0060, nyloc=True)
    # 8 bolt M14 x 1.5 x 85 from inside, 9 washers
    T.bolt("shock_bolt_" + sd, tuple(B - v * .0262), -v, .022, a, mat="zinc_yellow", h=.0088, washer=0, shank=.0069, L=.0850)
    lib.ring("shock_washer_i_" + sd, tuple(B - v * .0262), tuple(B - v * .0240), .0180, .0072, seg=36, mat="zinc", asm=a)
    lib.ring("shock_washer_o_" + sd, tuple(B + v * .0240), tuple(B + v * .0265), .0180, .0072, seg=36, mat="zinc", asm=a)
    return a


def body_side(shell):
    """502-00/16: bracket of the anti-roll bar, welded under the longitudinal."""
    x, z = BAR
    for sd, s, _ in SIDES:
        y0, y1 = s * (Y_CLAMP - .0220), s * (Y_CLAMP + .0220)
        lib.box("stab_r_bracket_plate_" + sd, x - .0400, x + .0400, *sorted((y0, y1)), z + .0245, z + .0275, mat=BLACK, asm=shell, bevel=.0010)
        for k, v in enumerate((y0, y1 - s * .0030)):
            q = [(x - .0400, z + .0250), (x + .0400, z + .0250), (x + .0420, .2550), (x + .0300, .2960), (x - .0350, .2720), (x - .0420, .2500)]
            lib.prism(f"stab_r_bracket_{sd}{k}", lib.fillet2d(q, .008, 4), "XZ", v, v + s * .0030, mat=BLACK, asm=shell, bevel=.0008)


def build():
    shell = next((o for o in lib.ASSEMBLIES if o.key == "body_shell"), None)
    for sd, s, nm in SIDES:
        arm = trailing_arm(sd, s, nm)
        wheel_bearing(sd, s, nm, arm)
        spring_plate(sd, s, nm)
        plate_cover(sd, s, nm)
        torsion_bar(sd, s, nm)
        hub(sd, s, nm)
        half_shaft(sd, s, nm)
        shock(sd, s, nm)
    stabiliser()
    if shell:
        body_side(shell)
