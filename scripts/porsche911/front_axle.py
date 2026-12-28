"""Porsche 911 SC (1983): front axle - auxiliary support, control arms with torsion bars, stabiliser, Bilstein struts, hubs.

Catalogue sections 401-00 (axle), 402-00 (struts and hubs). Mounting points are the factory's body dimensions (spec.py),
shapes are read off the catalogue pictures and photos 234, 235, 243, 247, 249 of BaT-162, sizes from
research/porsche911_sizes. The left strut and the left hub are the right ones mirrored, as on the car.
"""
import math
import numpy as np
from mathutils import Vector
from carkit import lib
from carkit.lib import Asm
from . import spec as C
from . import kit as T
from .kit import Y3

SIDES = (("L", -1, "left"), ("R", 1, "right"))
BLACK, GREEN = "black_paint", "bilstein"
WC = (0.0, 0.0, C.Z_AXLE)                                    # wheel centre in the XZ plane


def bar_axis(x):
    """Point on the axis of the right torsion bar at x: 3 degrees nose up, spreading toward the rear [D]."""
    x0, x1 = C.P_ARM_MOUNT[0], C.P_XMEMBER[0]
    t = (x - x0) / (x1 - x0)
    return (x, C.Y_TORSION_F[0] + (C.Y_TORSION_F[1] - C.Y_TORSION_F[0]) * t, C.Z_TORSION_F + (x1 - x) * math.tan(math.radians(3)))


# --------------------------------------------------------------------------------------------- 401-00
def crossmember():
    a = Asm("front_crossmember", "Front axle crossmember", "chassis", info={"Material": "Light alloy casting"}, out=(0, 0, -1))
    x, yb, zt = C.P_XMEMBER
    obs = []
    B = lambda *q: obs.append(lib.box(f"xm{len(obs)}", *q, bevel=0))                                       # noqa: E731
    B(-.012, .034, -.080, .080, .2170, .2295)                                                            # upper flange, lower between the rack's bosses
    for s in (-1, 1):
        B(-.012, .034, min(s * .070, s * .300), max(s * .070, s * .300), .2300, .2430)
        B(-.012, .034, min(s * .070, s * .082), max(s * .070, s * .082), .2170, .2430)
    B(-.012, .034, -.300, .300, .1720, .1840)                                                            # lower flange
    for y in (-.272, -.095, .095, .272):
        B(-.010, .032, y - .0075, y + .0075, .176, .240)
    for sd, s, _ in SIDES:
        obs.append(lib.cyl("xm_boss" + sd, (x, s * .095, .2300), (x, s * .095, .2630), .0170, seg=28))
        for z0, z1 in ((.2310, .2505), (.1680, .1765)):
            B(-.030, .044, min(s * .276, s * .395), max(s * .276, s * .395), z0, z1)
        for y0, y1, xf in ((.274, .2815, -.030), (.3390, .3880, -.0120)):
            B(xf, .044, min(s * y0, s * y1), max(s * y0, s * y1), .170, .2490)
        obs.append(lib.cyl("xm_col" + sd, (x, s * yb, .1685), (x, s * yb, .2505), .0230, seg=28))
    cut = []
    for sd, s, _ in SIDES:
        cut.append(lib.cyl("c1" + sd, (x, s * yb, .150), (x, s * yb, .270), .0064, seg=24))
        cut.append(lib.cyl("c2" + sd, (x, s * .095, .225), (x, s * .095, .275), .0053, seg=24))
        cut.append(lib.box("c3" + sd, -.040, -.010, *sorted((s * .345, s * .400)), .2445, .2600, bevel=0))    # seat of the strut
        cut.append(lib.cyl("c4" + sd, (-.020, s * .3800, .200), (-.020, s * .3800, .255), .0052, seg=20))
        cut.append(lib.cyl("c5" + sd, Y3(bar_axis(-.0450), s), Y3(bar_axis(.0600), s), .0278, seg=48))             # room of the arm's rear bush
        cut.append(lib.cyl("c6" + sd, (x, s * .095, .2050), (x, s * .095, .2302), .0112, seg=28))                    # spot face of the rack's bolt
    T.cast("aux_support", obs, a, "alu_cast", voxel=.0019, it=10, cut=cut)
    for sd, s, nm in SIDES:
        # sleeves 2, bolts 5 with washers 6
        lib.ring("aux_sleeve_" + sd, (x, s * yb, .2440), (x, s * yb, .2508), .0110, .0066, seg=28, mat="zinc", asm=a)
        T.bolt("aux_bolt_" + sd, (x, s * yb, .1665), (0, 0, -1), .019, a, h=.0075, washer=.0135, shank=.0060, L=.090, wt=.0022)
        # struts 3 to the body, bolt welded in, lock nut 4, screw 8
        p, q = Vector((-.020, s * .3800, .2447)), Vector((-.140, s * .3520, .2447))
        d = (p - q).normalized()
        lib.loft("aux_strut_" + sd, [[tuple(c + Vector((-d.y, d.x, 0)) * u + Vector((0, 0, w))) for u, w in ((-.0125, 0), (.0125, 0), (.0125, .0038), (-.0125, .0038))]
                                     for c in (q - d * .015, q + d * .010, p - d * .010, p + d * .014)], mat="zinc_yellow", asm=a, bevel=.0015)
        T.thread("aux_strut_bolt_" + sd, (p.x, p.y, .2490), (p.x, p.y, .2160), .0049, a)
        T.nut("aux_strut_nut_" + sd, (p.x, p.y, .2310), (0, 0, -1), .016, a, h=.0080, bore=.005, washer=.0100, nyloc=True)
        T.bolt("aux_strut_screw_" + sd, (q.x, q.y, .2445), (0, 0, -1), .017, a, h=.0064, washer=.0100, shank=.0048, L=.024)
        # bar adjusters: reverse lever 19, screw 20, gasket 21
        c = bar_axis(.050)
        e = Vector(bar_axis(.066)) - Vector(c)
        obs = [lib.cyl("lv1", Y3(c, s), Y3(tuple(Vector(c) + e), s), .0200, seg=36),
               T.spine("lv2", [((.058, s * .300, .2015), .0075, .0130), ((.058, s * .262, .2000), .0070, .0105), ((.058, s * .238, .1990), .0080, .0105)], smooth_pts=3),
               lib.cyl("lv3", (.058, s * .2340, .1890), (.058, s * .2340, .2090), .0115, seg=24)]
        T.cast("bar_lever_" + sd, obs, a, "cast_iron", voxel=.0015, it=8)
        lib.cyl("bar_lever_cap_" + sd, Y3(bar_axis(.0655), s), Y3(bar_axis(.0720), s), .0135, seg=32, edge=.002, mat="cast_iron", asm=a)
        T.thread("bar_screw_" + sd, (.058, s * .2340, .1880), (.058, s * .2340, .2290), .0055, a)
        lib.lathe("bar_screw_head_" + sd, [(0, 0), (.0080, 0), (.0080, .0065), (.0072, .0072), (0, .0072)], origin=(.058, s * .2340, .1885), axis=(0, 0, -1), seg=24, mat="zinc", asm=a)
        lib.lathe("bar_gasket_" + sd, [(.0150, 0), (.0225, 0), (.0232, .0020), (.0225, .0045), (.0150, .0045)], origin=Y3(bar_axis(.0445), s), axis=(1, 0, 0), seg=40, closed=True,
                  mat="rubber", asm=a)
    return a


def guard_plate():
    """Protective plate 7: two troughs pressed lengthwise, flanges at the front and rear edges, stepped at the rear."""
    a = Asm("steering_guard", "Steering guard plate", "chassis", info={"Bolts": "4"}, out=(0, 0, -1))
    W = .277
    y = np.unique(np.concatenate([np.linspace(-W, W, 59), [-.236, -.216, -.082, -.062, .062, .082, .216, .236]]))
    prof = [(-.0900, .1960), (-.0885, .1945), (-.0870, .1640), (-.0820, .1605)] + [(x, .1605) for x in np.linspace(-.070, .080, 31)] + [(.0930, .1605), (.0970, .1640)]
    rows = []
    for x, z in prof:
        d = np.clip((.0060 + .0110 * np.clip((np.abs(y) - .243) / .045, 0, 1) + .0090 - np.abs(x - .012)) / .0090, 0, 1) * np.clip((np.abs(y) - .232) / .008, 0, 1)
        rows.append([(x, v, z + .0068 * q) for v, q in zip(y, d)])
    # rear flange: high at the ends and in the middle, low between (picture 401-00/7)
    zr = np.interp(np.abs(y), [0, .062, .082, .216, .236, W], [.190, .190, .176, .176, .1985, .1985])
    rows.append([(.0985, v, q) for v, q in zip(y, zr)])
    from .panel import Sheet
    G = np.array(rows)
    out = np.zeros_like(G)
    out[..., 2] = -1
    out[-1, :, 0], out[0, :, 0] = 1, -1
    sh = Sheet.patch(G, out)
    for s in (-1, 1):
        sh = sh.without(lambda P, s=s: np.where(P[:, 2] < .1720, np.hypot(P[:, 0] - .012, P[:, 1] - s * .247) - .0062, 1.0))
    sh.solid("guard_plate", BLACK, a, thick=.0016, flange=.0008, inner=BLACK)
    for s in (-1, 1):
        # spacers to the auxiliary support at the rear, to the body's studs at the front edge
        T.bolt(f"guard_bolt_r{s}", (.012, s * .247, .1671), (0, 0, -1), .013, a, h=.0055, washer=.0110, shank=.0038, L=.022)
        T.bolt(f"guard_bolt_f{s}", (-.0903, s * .262, .1860), (-1, 0, 0), .013, a, h=.0055, washer=.0085, shank=.0038, L=.012)
    return a


def control_arm(sd, s, nm):
    a = Asm("control_arm_f_" + sd, "Front control arm, " + nm, "axles", info={"Springing": "Torsion bar inside the arm"}, out=(0, s * .5, -1))
    P = lambda x, dy=0, dz=0: (x, s * (bar_axis(x)[1] + dy), bar_axis(x)[2] + dz)                          # noqa: E731
    e = P_eye = C.P_BALL_F
    # tube with the arm, one black welded part
    obs = [lib.ring("wa1", P(-.5300), P(-.0300), .0225, .0165, seg=40)]
    obs += [T.spine("wa2", [((-.068, s * .302, .2045), .0290, .0190), ((-.056, s * .345, .2030), .0275, .0180), ((-.044, s * .400, .2010), .0255, .0165), ((-.034, s * .465, .1990), .0225, .0155),
                            ((-.027, s * .515, .1975), .0240, .0150), ((-.021, s * .555, .1960), .0395, .0150), ((-.017, s * .592, .1950), .0420, .0150)], n=6, smooth_pts=5)]
    obs += [lib.ring("wa3", (e[0], s * e[1], .1790), (e[0], s * e[1], .2120), .0400, .0280, seg=56)]
    obs += [lib.ring("wa3b", (e[0], s * e[1], .1770), (e[0], s * e[1], .1830), .0425, .0280, seg=56)]
    obs += [lib.ring("wa4", P(-.0860), P(-.0320), .0285, .0165, seg=40)]
    cut = [lib.cyl("wc1", (-.020, s * .517, .150), (-.020, s * .517, .260), .0050, seg=24),                  # drain hole near the eye
           T.spine("wc0", [((-.076, s * .322, .1840), .0040, .0060), ((-.056, s * .400, .1835), .0040, .0060), ((-.043, s * .465, .1825), .0036, .0055), ((-.036, s * .508, .1815), .0020, .0040)], n=2.5,
                   smooth_pts=4),                                                                         # groove along the underside
           lib.cyl("wc3", P(-.5400), P(-.0200), .0163, seg=40),                                                 # bore for the torsion bar
           lib.cyl("wc4", (-.0545, s * STAB_END[1], STAB_END[2]), (-.0155, s * STAB_END[1], STAB_END[2]), .0198, seg=40),
           lib.cyl("wc2", (e[0], s * e[1], .150), (e[0], s * e[1], .250), .0295, seg=56)]
    T.cast("control_arm_" + sd, obs, a, BLACK, voxel=.0016, it=10, cut=cut)
    # tube ends turned down for the bushes
    lib.ring("arm_tube_r_" + sd, P(-.0320), P(.0440), .0190, .0140, seg=36, mat=BLACK, asm=a)
    lib.ring("arm_collar_" + sd, P(-.4560), P(-.4500), .0275, .0220, seg=40, mat=BLACK, asm=a)
    # diagonal brace, both ends flattened
    p, q = Vector((-.038, s * .507, .2125)), Vector(P(-.340, .024, .002))
    d = (q - p).normalized()
    pts = [p, p + d * .025, p + d * .045, q - d * .040, q - d * .022, q]
    lib.loft("arm_brace_" + sd, [[tuple(c + T.basis(d)[0] * x * ax + T.basis(d)[1] * y * az) for x, y in T.rounded(1, 1, 2, 16)]
                                 for c, ax, az in zip(pts, (.0105, .0105, .0085, .0085, .0100, .0100), (.0035, .0040, .0085, .0085, .0040, .0035))], mat=BLACK, asm=a)
    # hook for the stabiliser on top of the arm
    hk = STAB_END
    prof = [(hk[1] + .0205 * math.cos(t), hk[2] + .0205 * math.sin(t)) for t in np.radians(np.linspace(-215, 28, 26))]
    prof += [(hk[1] + .0172 * math.cos(t), hk[2] + .0172 * math.sin(t)) for t in np.radians(np.linspace(28, -215, 26))]
    lib.prism("stab_hook_" + sd, [(s * u, v) for u, v in prof], "YZ", -.0480, -.0220, mat=BLACK, asm=a, bevel=.0008)
    # bushes, lid 15
    T.bellows("arm_bush_r_" + sd, P(-.0290), P(.0420), .0275, .0275, 5, a, depth=.12, wall=.0050, ends=(.004, .004))
    f0, f1 = P(-.5130), P(-.4620)
    lib.lathe("arm_bush_f_" + sd, [(.0227, 0), (.0275, 0), (.0290, .003), (.0290, .048), (.0275, .051), (.0227, .051)], origin=f0, axis=Vector(f1) - Vector(f0), seg=40, closed=True,
              mat="rubber", asm=a)
    lib.lathe("arm_lid_" + sd, [(0, 0), (.0155, 0), (.0170, .0008), (.0172, .0030), (.0150, .0046), (0, .0052)], origin=P(-.5298), axis=Vector(f0) - Vector(f1), seg=36, mat="zinc", asm=a)
    # clamp 16 with three bolts 17
    x0, y0, zf = C.P_ARM_MOUNT
    cz = bar_axis(x0)[2]
    secs = []
    for x, w, b, dep in ((-.4520, .036, .0300, 1), (-.4620, .052, .0300, 1), (-.4860, .054, .0300, 1), (-.5130, .052, .0300, 1), (-.5270, .040, .0290, .90), (-.5450, .030, .0220, .50), (-.5640, .024, .0140, .12),
                         (-.5800, .020, .0080, .02), (-.6000, .019, .0080, .02), (-.6080, .013, .0060, .02)):
        c = bar_axis(x)[1]
        top, bot = zf - .0002, zf - .0002 - (zf - cz + .0300) * dep
        o = [(-w, top), (-b - .002, top)]
        o += [(-b * math.cos(t), top - .004 * dep - (top - .004 * dep - bot) * math.sin(t) ** .55) for t in np.linspace(.02, math.pi - .02, 21)]
        o += [(b + .002, top), (w, top)]
        n = len(o)
        inn = [(u, v - .0036) for u, v in o]
        secs.append([(x, s * (c + u), v) for u, v in o] + [(x, s * (c + u), v) for u, v in inn[::-1]])
    lib.loft("arm_clamp_" + sd, secs, mat=BLACK, asm=a, smooth=50)
    for k, (x, dy) in enumerate(((x0, -.0420), (x0, .0420))):                                    # the third, front bolt also holds the bar 813-45/6 under the condenser: ac_condensers
        T.bolt(f"arm_clamp_bolt_{sd}{k}", (x, s * (bar_axis(x)[1] + dy), zf - .0040), (0, 0, -1), .017, a, h=.0066, washer=.0100, shank=.0049, L=.032 if k else .0135)         # the inner ones end under the edge of the fuel tank
    return a


def ball_joint(sd, s, nm, arm):
    a = Asm("ball_joint_" + sd, "Ball joint, " + nm, "axles", parent=arm, out=(0, 0, -1))
    x, y, z = C.P_BALL_F
    o, up = (x, s * y, 0), (0, 0, 1)
    ax = strut_axis(s)
    lib.lathe("ball_body_" + sd, [(0, .1690), (.0270, .1690), (.0288, .1710), (.0290, .2080), (.0310, .2085), (.0310, .2125), (.0270, .2145), (0, .2150)], origin=o, axis=up, seg=48, mat="steel_dark", asm=a)
    lib.lathe("ball_boot_" + sd, [(0, .2140), (.0245, .2142), (.0262, .2165), (.0240, .2190), (.0215, .2195), (.0225, .2220), (.0190, .2250), (.0150, .2262), (.0150, .2290), (.0100, .2296), (0, .2296)],
              origin=o, axis=up, seg=40, mat="rubber", asm=a)
    p = Vector((x, s * y, z))
    lib.cyl("ball_pin_" + sd, tuple(p + ax * .030), tuple(p + ax * .078), .0087, seg=24, edge=.001, mat="steel_brushed", asm=a)
    # grooved nut 17 (16 slots), tab washer 18, cotter 19
    n, r0, r1 = 16, .0345, .0372
    sec = []
    for k in range(n):
        for f, r in ((0, r1), (.56, r1), (.56, r0), (1 - 1e-3, r0)):
            t = 2 * math.pi * (k + f) / n
            sec.append((x + r * math.cos(t), s * y + r * math.sin(t)))
    lib.prism("ball_nut_" + sd, sec, "XY", .1625, .1755, holes=[lib.circle2d(x, s * y, .0255, 40)], mat="steel_dark", asm=a, bevel=.0006)
    sec = []
    for k in range(9):
        for f, r in ((0, .0318), (.5, .0318), (.5, .0275), (1 - 1e-3, .0275)):
            t = 2 * math.pi * (k + f) / 9
            sec.append((x + r * math.cos(t), s * y + r * math.sin(t)))
    lib.prism("ball_tab_washer_" + sd, sec, "XY", .1608, .1622, holes=[lib.rect2d(x - .0040, x + .0040, s * y - .0012, s * y + .0012)], mat="zinc", asm=a, bevel=.0003)
    T.cotter("ball_cotter_" + sd, (x, s * y, .1600), (1, 0, 0), (0, 0, 1), .012, a)
    return a


def torsion_bar(sd, s, nm):
    a = Asm("torsion_bar_f_" + sd, "Front torsion bar, " + nm, "axles", info={"Diameter": "18.8 mm"}, out=(-1, 0, 0))
    P = lambda x: Y3(bar_axis(x), s)                                                                      # noqa: E731
    x0, x1 = -.5240, .0650                                                                               # 611 long less what the lever covers
    T.splined("torsion_f_" + sd, P(x0), P(x0 + .032), .0130, 30, a)
    lib.lathe("torsion_f_bar_" + sd, [(.0125, 0), (.0094, .014), (.0094, .531), (.0125, .545)], origin=P(x0 + .024), axis=Vector(P(x1)) - Vector(P(x0)), seg=28, mat="steel_dark", asm=a)
    T.splined("torsion_f_end_" + sd, P(x1 - .032), P(x1), .0130, 30, a)
    lib.lathe("torsion_f_mark_" + sd, [(.0096, 0), (.0096, .012)], origin=P(-.300), axis=(1, 0, 0), seg=28, mat="mark_yellow", asm=a)
    return a


STAB_END = (-.0350, .4300, .2330)
STAB_MOUNT = (.1080, .2380, .2220)


def stabiliser():
    a = Asm("stabiliser_front", "Front anti-roll bar", "axles", info={"Diameter": "20 mm"}, out=(1, 0, -1))
    h = [(.1080, 0, .2050), (.1080, .1450, .2050), (.1080, .1800, .2220), (.1080, .3250, .2220), (.0980, .3720, .2230), (.0720, .4150, .2255), (.0400, .4290, .2300), (.0100, .4300, .2330), (-.0560, .4300, .2330)]
    P = T.smooth_path(h[1:], 1)
    full = [(x, -y, z) for x, y, z in reversed(h[1:])] + h[1:]
    lib.tube("stabiliser_f", lib.fillet3d(full, .055, 8), .0100, seg=20, mat=BLACK, asm=a)
    x, y, z = STAB_MOUNT
    for sd, s, _ in SIDES:
        # 24 in the clip 25 on the body, two bolts 11
        lib.loft("stab_rubber_m_" + sd, [[(x + u, s * (y + v), z + w) for u, w in T.rounded(.0195, .0180, 4, 28)] for v in (-.0190, -.0150, .0150, .0190)], mat="rubber", asm=a, bevel=.0015)
        arc = [(x + .0215 * math.cos(t), z - .0010 + .0210 * math.sin(t)) for t in np.linspace(math.pi, 2 * math.pi, 17)]
        o = [(x - .0400, z + .0165), (x - .0215, z + .0165)] + arc + [(x + .0215, z + .0165), (x + .0400, z + .0165)]
        i = [(x + .0400, z + .0142), (x + .0240, z + .0142)] + [(x + .0240 * math.cos(t), z - .0010 + .0235 * math.sin(t)) for t in np.linspace(2 * math.pi, math.pi, 17)] + [(x - .0240, z + .0142), (x - .0400, z + .0142)]
        lib.prism("stab_clip_" + sd, o + i, "XZ", s * (y - .0120), s * (y + .0120), mat="zinc_yellow", asm=a, bevel=.0004)
        for u in (-.0315, .0315):
            T.bolt(f"stab_clip_bolt_{sd}{u:+.2f}", (x + u, s * y, z + .0140), (0, 0, -1), .013, a, h=.0053, washer=.0080, shank=.0039, L=.022)
        # 24 at the arm's hook
        ex, ey, ez = STAB_END
        lib.lathe("stab_rubber_e_" + sd, [(.0101, 0), (.0195, 0), (.0195, .004), (.0170, .005), (.0170, .031), (.0195, .032), (.0195, .036), (.0101, .036)], origin=(ex - .0180, s * ey, ez), axis=(1, 0, 0),
                  seg=36, closed=True, mat="rubber", asm=a)
    return a


# --------------------------------------------------------------------------------------------- 402-00
def strut_axis(s):
    t, b = C.P_STRUT_TOP, C.P_BALL_F
    return Vector((t[0] - b[0], s * (t[1] - b[1]), t[2] - b[2])).normalized()


def strut(sd, s, nm):
    a = Asm("strut_" + sd, "Bilstein strut, " + nm, "axles", info={"Make": "Bilstein"}, out=(0, s, -.4))
    ax, B = strut_axis(s), Vector(Y3(C.P_BALL_F, s))
    q = lambda t: tuple(B + ax * t)                                                                       # noqa: E731
    D = .5976 - (Vector(C.P_STRUT_TOP) - Vector(C.P_BALL_F)).length                                        # rod, stop and sleeve hang on the mount
    wy = lambda y: (0.0, s * y, C.Z_AXLE)                                                                 # noqa: E731
    # knuckle: green casting with the calliper's ears ahead of the axle and the steering arm behind it
    obs = [lib.cyl("k1", q(.0750), q(.1950), .0300, seg=36), lib.cyl("k2", q(.0400), q(.0900), .0215, seg=36), lib.cyl("k3", q(.1850), q(.2050), .0272, seg=36)]
    obs += [lib.cone("k4", wy(.5850), wy(.6300), .0310, .0240)]
    for u in (-1, 1):
        obs.append(T.spine(f"k5{u}", [((-.012, s * .600, C.Z_AXLE + u * .010), .0110, .0200), ((-.045, s * .620, C.Z_AXLE + u * .030), .0075, .0150), ((-.082, s * .6320, C.Z_AXLE + u * .0440), .0075, .0140)], n=4, smooth_pts=5))
        obs.append(lib.cyl(f"k6{u}", (-.085, s * .6240, C.Z_AXLE + u * .0440), (-.085, s * .6390, C.Z_AXLE + u * .0440), .0135, seg=28))
    obs.append(lib.box("k7", -.090, -.072, *sorted((s * .6250, s * .6360)), C.Z_AXLE - .044, C.Z_AXLE + .044, bevel=0))
    obs.append(lib.lathe("k8", [(0, 0), (.0430, 0), (.0430, .008), (0, .008)], origin=wy(.6180), axis=(0, s, 0), seg=48))      # flange of the backing plate
    tx, ty, tz = TIE_END
    obs.append(T.spine("k9", [(q(.0880), .0170, .0170), ((.036, s * .596, .2790), .0130, .0110), ((.070, s * .582, .2790), .0100, .0085), ((tx - .010, s * (ty + .003), .2790), .0115, .0090)], n=3.2, smooth_pts=5))
    obs.append(lib.cyl("k10", (tx, s * ty, .2680), (tx, s * ty, .2905), .0165, seg=32))
    cut = [lib.cyl("kc1", tuple(B + ax * .020), q(.0800), .0092, seg=28), lib.cyl("kc2", (tx, s * ty, .250), (tx, s * ty, .300), .0070, seg=24)]
    cut += [lib.cyl(f"kc3{u}", (-.085, s * .600, C.Z_AXLE + u * .0440), (-.085, s * .650, C.Z_AXLE + u * .0440), .0062, seg=20) for u in (-1, 1)]
    cut.append(lib.box("kc4", -.0660, .0700, *sorted((s * .6256, s * .6600)), C.Z_AXLE - .070, C.Z_AXLE + .070, bevel=0))         # face of the backing plate
    T.cast("knuckle_" + sd, obs, a, GREEN, voxel=.0016, it=10, cut=cut)
    # wheel spindle, ground
    lib.lathe("spindle_" + sd, [(0, 0), (.0235, 0), (.0235, .010), (.0200, .013), (.01587, .0170), (.01587, .0420), (.0145, .0560), (.0105, .0700), (.00952, .0760), (.00952, .0920), (.0088, .0930), (.0088, .1060), (.0075, .1075), (0, .1075)],
              origin=wy(.6250), axis=(0, s, 0), seg=36, mat="steel_brushed", asm=a)
    # tube, outer sleeve, piston rod, stop 3, bush 6
    lib.lathe("strut_tube_" + sd, [(0, 0), (.0252, 0), (.0252, .200), (0, .200)], origin=q(.1950), axis=ax, seg=44, mat=GREEN, asm=a)
    lib.lathe("strut_sleeve_" + sd, [(.0268, 0), (.0305, 0), (.0318, .0015), (.0318, .200), (.0300, .2035), (.0130, .2045), (.0130, .2020), (.0290, .2010), (.0290, .0020)], origin=q(.3520 - D), axis=ax, seg=48,
              closed=True, mat=GREEN, asm=a)
    q2 = lambda t: q(t - .0078 - D)                                                                       # noqa: E731  the rod stands this much lower
    lib.cyl("strut_rod_" + sd, q(.3400), q2(.5870), .0110, seg=28, mat="chrome", asm=a)
    lib.cyl("strut_rod_neck_" + sd, q2(.5870), q2(.6185), .0080, seg=24, mat="chrome", asm=a)
    T.thread("strut_thread_" + sd, q2(.6180), q2(.6300), .0069, a)
    lib.lathe("strut_stop_" + sd, [(.0112, 0), (.0230, 0), (.0262, .008), (.0225, .016), (.0262, .024), (.0225, .032), (.0262, .040), (.0225, .048), (.0240, .056), (.0112, .058)], origin=q(.4900 - D), axis=ax, seg=36,
              closed=True, mat="rubber", asm=a)
    lib.ring("strut_bush_" + sd, q2(.5872), q2(.6164), .0135, .0082, seg=28, mat="zinc", asm=a)
    # threaded pin 20 clamps the ball joint, washer 21, nut 22; yellow mark of the workshop
    n = ax.cross(Vector((0, 1, 0))).normalized()
    c = Vector(q(.0540)) + ax.cross(n).normalized() * .0105
    lib.cyl("ball_clamp_pin_" + sd, tuple(c - n * .0250), tuple(c + n * .0250), .0045, seg=20, edge=.0008, mat="zinc", asm=a)
    T.nut("ball_clamp_nut_" + sd, tuple(c + n * .0195), n, .013, a, h=.0065, bore=.004, washer=.0080, stud=.004)
    # bracket of the brake hose, welded to the tube
    b = Vector(q(.2350))
    f = Vector((-1, 0, 0)) - ax * (Vector((-1, 0, 0)).dot(ax))
    f.normalize()
    w = ax.cross(f).normalized()
    T.pl("hose_bracket_strut_" + sd, [(.0230, -.0130), (.0530, -.0110), (.0530, .0110), (.0230, .0130)], b, f, w, -.0012, .0012, holes=[(.0405, 0, .0058)], r=.003, mat=GREEN, asm=a)
    return a


def mastic(sd, a, O, ex, ey, ax, p12, p13):
    """Black sealing compound spread over the plates by hand; only the screws and three corners of the plates look out of it [F BaT-165 nos. 405, 406].
    In front it ends before the shelf bends down (u -.091)."""
    from .panel import Sheet, poly_sdf
    from .bootfloor import step
    U, W = np.meshgrid(np.linspace(-.112, .098, 176), np.linspace(-.062, .046, 90), indexing="ij")
    P = np.stack([U, W], -1).reshape(-1, 2)
    sd2 = lambda q: poly_sdf(P, np.array([c[:2] for c in q], float)).reshape(U.shape)                                                  # noqa: E731
    n = .0010 * np.sin(U * 95 + 2 * np.sin(W * 80)) + .0006 * np.sin(W * 190 + 2 * np.sin(U * 130)) + .0003 * np.sin(U * 420 + W * 350)
    edge = sd2([(-.085, .034), (-.0865, -.034), (-.060, -.048), (.060, -.054), (.086, .010), (.080, .040), (.010, .0400)]) + 2.0 * n
    h = .0038 + .6 * n
    for q in (p12, p13):
        h = np.maximum(h, (.0074 + .5 * n) * step((.0045 - sd2(q)) / .0060))
    for x, y in C.STRUT_SCREWS:
        r = np.hypot(U - x, W - y)
        h = np.where(r < .0150, np.minimum(h, .0060 + .0020 * step((r - .0100) / .0050)), h)
    for x, y, u, v in ((-.0440, -.0190, .0100, .0068), (.0400, -.0375, .0080, .0062), (.0650, -.0320, .0055, .0050)):
        h = np.where(np.hypot((U - x) / u, (W - y) / v) < 1 + 90 * n, .0030, h)
    h = h * step(-edge / .0060) - .0008 * step((edge + .0030) / .0030)
    G = np.array(O)[None, None] + U[..., None] * np.array(ex) + W[..., None] * np.array(ey) + h[..., None] * np.array(ax)
    out = np.broadcast_to(np.array(ax), G.shape)
    sh = Sheet.patch(G, out)
    rel = lambda Q: Q - np.array(O)                                                                                               # noqa: E731
    rim = np.array([(-.089, .037), (-.0905, -.036), (-.060, -.052), (.063, -.057), (.090, .010), (.084, .044), (.010, .0435)])
    sh = sh.cut(lambda Q: poly_sdf(np.stack([rel(Q) @ np.array(ex), rel(Q) @ np.array(ey)], -1), rim))
    sh = sh.without(lambda Q: np.hypot(rel(Q) @ np.array(ex), rel(Q) @ np.array(ey)) - .0372)
    sh.obj("mount_mastic_" + sd, "mastic", a)


def strut_mount(sd, s, nm):
    a = Asm("strut_mount_" + sd, "Strut mount, " + nm, "axles", out=(0, 0, 1))
    ax, O = strut_axis(s), Vector(Y3(C.P_STRUT_TOP, s))
    ex = (Vector((1, 0, 0)) - ax * ax.x).normalized()
    ey = ax.cross(ex).normalized() * (1 if s > 0 else -1)
    if ey.y * s < 0:
        ey = -ey
    # supporting mount 8: triangular plate under the body, rubber-bonded boss through the opening
    # nuts under the body of the car: plate from below, plates 12 and 13 on top
    tri = [(-.0700, -.0140, .012), (.0020, -.0370, .030), (.0580, -.0375, .012), (.0670, 0, .060), (.0580, .0375, .012), (.0020, .0370, .030), (-.0700, .0140, .012)]
    lo = -.0018
    T.pl("mount_plate_" + sd, tri, O, ex, ey, lo - .0060, lo, holes=[(0, 0, .0300)] + [(x, y, .0046) for x, y in C.STRUT_SCREWS], r=.012, n=ax, mat="zinc_yellow", asm=a)
    lib.lathe("mount_boss_" + sd, [(.0260, -.012), (.0340, -.0075), (.0345, -.0015), (.0310, .0060), (.0288, .0120), (.0290, .0215), (.0270, .0230), (.0245, .0230), (.0245, -.012)], origin=O, axis=ax, seg=48,
              closed=True, mat="zinc_yellow", asm=a)
    lib.lathe("mount_rubber_" + sd, [(.0137, -.010), (.0244, -.010), (.0244, .0195), (.0172, .0104), (.0137, .0104)], origin=O, axis=ax, seg=40, closed=True, mat="rubber", asm=a)
    # washer 9 with a notch, tab washer 10, nut 11
    lib.lathe("mount_washer_" + sd, [(.0082, .0110), (.0170, .0110), (.0246, .0222), (.0278, .0234), (.0278, .0250), (.0240, .0238), (.0162, .0126), (.0082, .0126)], origin=O, axis=ax, seg=44, closed=True,
              mat="zinc", asm=a)
    lib.ring("mount_tab_washer_" + sd, tuple(O + ax * .0127), tuple(O + ax * .0141), .0150, .0072, seg=28, mat="zinc", asm=a)
    T.nut("mount_nut_" + sd, tuple(O + ax * .0142), ax, .022, a, h=.0085, bore=.0070)
    arc = lambda r, a0, a1, n: [(r * math.cos(t), r * math.sin(t)) for t in np.radians(np.linspace(a0, a1, n))]                       # noqa: E731
    up = .0006
    p12 = lib.fillet2d([(.0270, -.0350, .002), (.0330, -.0480, .005), (.0690, -.0390, .009), (.0740, 0, .060), (.0690, .0390, .009), (.0330, .0400, .005), (.0270, .0350, .002)], .004, 5) + arc(.0385, 62, -62, 17)
    T.pl("pressure_plate_2_" + sd, [q[:2] for q in p12], O, ex, ey, up, up + .0050, holes=[(x, y, .0052) for x, y in C.STRUT_SCREWS[:2]], n=ax, mat="zinc_yellow", asm=a, bevel=.0012)
    p13 = lib.fillet2d([(-.0300, .0290, .003), (-.0430, .0310, .006), (-.0700, .0130, .010), (-.0700, -.0130, .010), (-.0430, -.0310, .006), (-.0300, -.0290, .003)], .004, 5) + arc(.0385, 224, 136, 13)
    T.pl("pressure_plate_1_" + sd, p13, O, ex, ey, up, up + .0050, holes=[(*C.STRUT_SCREWS[2], .0052)], n=ax, mat="zinc_yellow", asm=a, bevel=.0012)
    for k, (x, y) in enumerate(C.STRUT_SCREWS):
        T.allen(f"mount_screw_{sd}{k}", tuple(O + ex * x + ey * y + ax * (up + .0051)), ax, .0078, a, mat="zinc", h=.0095, washer=.0092, L=.019)
    mastic(sd, a, O, ex, ey, ax, p12, p13)
    return a


def hub(sd, s, nm):
    a = Asm("hub_front_" + sd, "Front hub, " + nm, "axles", out=(0, s, 0))
    y0 = C.Y_HUB_F
    O = (0, 0, C.Z_AXLE)
    ax = (0, s, 0)
    # body with the flange; the bore is stepped for the two bearings
    lib.lathe("hub_f_" + sd, [(.0312, -.0830), (.0345, -.0830), (.0365, -.0800), (.0370, -.0330), (.0420, -.0220), (.0775, -.0200), (.0775, -.0145), (.0420, -.0130), (.0340, -.0100), (.0322, .0010), (.0318, .0200),
                              (.0300, .0220), (.0230, .0220), (.0230, -.0200), (.0205, -.0210), (.0205, -.0560), (.0297, -.0570), (.0297, -.0760), (.0312, -.0765)], origin=(0, s * y0, C.Z_AXLE), axis=ax, seg=80,
              closed=True, mat="cast_iron", asm=a)
    for k in range(5):
        t = math.pi / 2 + 2 * math.pi * k / 5
        # raised pad of the stud: machined face
        pts = [(.0400 * math.cos(t + u), .0400 * math.sin(t + u)) for u in np.linspace(-.26, .26, 5)] + [(.0780 * math.cos(t + u), .0780 * math.sin(t + u)) for u in np.linspace(.27, -.27, 9)]
        pad = T.pl(f"hub_pad_{sd}{k}", pts, (0, s * y0, C.Z_AXLE), (1, 0, 0), (0, 0, 1), -.0150, 0, n=ax, r=.004, mat="cast_iron", asm=a, bevel=.0010)
        lib.set_mat_faces(pad, "steel_brushed", lambda c, y0=y0, s=s: abs(c.y - s * y0) < .0002)
        c, d = math.cos(t), math.sin(t)
        T.thread(f"hub_stud_{sd}{k}", (.065 * c, s * (y0 - .001), C.Z_AXLE + .065 * d), (.065 * c, s * (y0 + .0300), C.Z_AXLE + .065 * d), .0070, a, "steel")
    # bearings 27, 28, seal 29, spacer ring 24, O-ring 23, thrust washer 30, clamping nut 31 with its screw 32
    T.bearing("bearing_fi_" + sd, (0, s * (y0 - .0572), C.Z_AXLE), (0, -s, 0), .01587, .02956, .01588, a)
    T.bearing("bearing_fo_" + sd, (0, s * (y0 - .0200), C.Z_AXLE), (0, s, 0), .00952, .02262, .01549, a, n=14)
    lib.lathe("hub_seal_" + sd, [(.0222, -.0835), (.0308, -.0835), (.0310, -.0760), (.0240, -.0760), (.0222, -.0790)], origin=(0, s * y0, C.Z_AXLE), axis=ax, seg=48, closed=True, mat="rubber", asm=a)
    lib.lathe("hub_spacer_" + sd, [(.0200, -.0945), (.0250, -.0945), (.0250, -.0880), (.0220, -.0865), (.0220, -.0740), (.0200, -.0735)], origin=(0, s * y0, C.Z_AXLE), axis=ax, seg=44, closed=True,
              mat="steel_brushed", asm=a)
    lib.lathe("hub_oring_" + sd, [(.0251 + .0012 * math.cos(t), -.0915 + .0012 * math.sin(t)) for t in np.linspace(0, 2 * math.pi, 8, endpoint=False)], origin=(0, s * y0, C.Z_AXLE), axis=ax, seg=40, closed=True,
              mat="rubber", asm=a)
    lib.ring("hub_washer_" + sd, (0, s * (y0 - .0043), C.Z_AXLE), (0, s * (y0 - .0012), C.Z_AXLE), .0165, .0092, seg=32, mat="steel", asm=a)
    lib.ring("hub_nut_" + sd, (0, s * (y0 - .0010), C.Z_AXLE), (0, s * (y0 + .0110), C.Z_AXLE), .0165, .0086, seg=32, mat="steel", asm=a, bevel=.0008)
    T.allen("hub_nut_screw_" + sd, (.0125, s * (y0 + .0050), C.Z_AXLE + .0118), (1, 0, 0), .0030, a, h=.0035, L=.010)
    return a


def hub_cap(sd, s, nm, parent):
    a = Asm("grease_cap_" + sd, "Grease cap, " + nm, "axles", parent=parent, out=(0, s, 0))
    # 33: pressed steel cap over the hub's nose
    lib.lathe("grease_cap_f_" + sd, [(.0318, .0040), (.0330, .0040), (.0330, .0060), (.0328, .0240), (.0310, .0300), (.0260, .0350), (.0140, .0372), (.0002, .0376), (.0002, .0362), (.0130, .0358), (.0245, .0336), (.0296, .0290),
                                     (.0317, .0235)], origin=(0, s * C.Y_HUB_F, C.Z_AXLE), axis=(0, s, 0), seg=56, closed=True, mat="steel", asm=a)
    return a


TIE_END = (.1050, .5620, .2470)                 # ball of the tie rod end; the steering arm lies above it


def build():
    shell = next((x for x in lib.ASSEMBLIES if x.key == "body_shell"), None)
    crossmember()
    guard_plate()
    stabiliser()
    for sd, s, nm in SIDES:
        arm = control_arm(sd, s, nm)
        ball_joint(sd, s, nm, arm)
        torsion_bar(sd, s, nm)
        strut(sd, s, nm)
        strut_mount(sd, s, nm)
        h = hub(sd, s, nm)
        hub_cap(sd, s, nm, h)
        if shell:
            # what the body adds for these parts: studs for the struts 3, brackets of the stabiliser
            lib.cyl("strut3_boss_" + sd, (-.140, s * .352, .2486), (-.140, s * .352, .2735), .0110, seg=24, mat="paint_inner", asm=shell)
            x, y, z = STAB_MOUNT
            lib.box("stab_bracket_" + sd, x - .0400, x + .0400, *sorted((s * (y - .0150), s * (y + .0150))), z + .0170, .3380, mat="paint_inner", asm=shell, bevel=.002)
