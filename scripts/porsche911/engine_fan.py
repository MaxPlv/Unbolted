"""Porsche 911 SC (1983, USA), engine 930/16: fan, alternator, air guide and engine tins, rear engine mount.

Catalogue sections 105-00, 105-05, 105-10, 109-00, 902-05/1. Shapes from the catalogue's figures and photos C, D, E of the
homologation sheet B-207; the heights follow from the belt (9.5 x 695 on pulleys of 85 and 114 mm).
"""
import math

import bmesh
import numpy as np
from mathutils import Vector

from carkit import lib
from . import kit as T
from .engine_case import T_asm, root, MOUNT, GROUND
from .spec import PALETTE, Z_CRANK as ZC, CYL_X, X_CASE_R, X_BELT, X_CHEST, FAN, FRONT_RAIL, FRONT_RAIL_Z, P_ENGINE_MOUNT, Z_INTER, to_engine, turn

ZF, RS = FAN
# fan housing, x: front rim, pad in the crankcase's cradle, edge of the last rib, outer edge of the lip, rear end [F: a removed 930.106.102 through a
# fitted camera, lip 87 mm behind the rim +-2; the crankcase's cradle is 2.888-2.950; BaT-165 no. 260: lip 11 mm in front of the impeller's plate]
XF, XPAD, XRIB, XLIP, XEND = 2.8930, 2.8886, 2.9485, 2.9820, 2.9870
RPAD, PAD = .1443, (209.0, 297.0)                            # the raised pad lies in the crankcase, shifted to the left
XG = (2.8720, 2.8840, 2.9030)                                # ring of the alternator: front, seat of the alternator's ears, rear
RSTUD = .0677
SHROUD = "shroud_red"                                        # GRP, orange red [F 198 upper edge; F Pelican CIS thread, whole left side]
SOCKET = "plastic_black"
from .wheels import text_mesh                               # noqa: E402


def polar(r, deg, x=None):
    t = math.radians(deg)
    p = (r * math.cos(t), ZF + r * math.sin(t))
    return p if x is None else (x, *p)


def sheet(name, G, t, mat, asm, up=None, smooth=40):
    """Pressed sheet through a grid of points G[i][j]; thickness t to the side of `up`."""
    G = np.array(G, float)
    n, m = G.shape[:2]
    du = np.gradient(G, axis=0)
    dv = np.gradient(G, axis=1)
    N = np.cross(du, dv)
    N /= np.linalg.norm(N, axis=2, keepdims=True) + 1e-12
    if up is not None:
        k = np.sign((N * np.array(up)).sum(2))
        s = 1 if k.sum() >= 0 else -1
        N *= s
    bm = bmesh.new()
    A = [[bm.verts.new(G[i, j]) for j in range(m)] for i in range(n)]
    B = [[bm.verts.new(G[i, j] + N[i, j] * t) for j in range(m)] for i in range(n)]
    for i in range(n - 1):
        for j in range(m - 1):
            bm.faces.new((A[i][j], A[i][j + 1], A[i + 1][j + 1], A[i + 1][j]))
            bm.faces.new((B[i][j], B[i + 1][j], B[i + 1][j + 1], B[i][j + 1]))
    for i in range(n - 1):
        for j in (0, m - 1):
            f = (A[i][j], A[i + 1][j], B[i + 1][j], B[i][j])
            bm.faces.new(f if j == 0 else f[::-1])
    for j in range(m - 1):
        for i in (0, n - 1):
            f = (A[i][j], B[i][j], B[i][j + 1], A[i][j + 1])
            bm.faces.new(f if i == 0 else f[::-1])
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    return lib.obj_from_bm(name, bm, mat=mat, asm=asm, smooth=smooth)


def resample(P, n):
    P = np.array(P, float)
    d = np.concatenate([[0], np.cumsum(np.linalg.norm(P[1:] - P[:-1], axis=1))])
    t = np.linspace(0, d[-1], n)
    return np.stack([np.interp(t, d, P[:, i]) for i in range(P.shape[1])], 1)


# --------------------------------------------------------------------------------------------------- fan housing
# plate of the ignition coil (cars with air conditioning): two studs on the ring side by side along x, coil 46 degrees to the horizontal [F 198 + 200 + 250];
# one on the front rim, one in the recess beside the lip, the strap 2 between them [F: removed housings 901 106 101 5R and 930.106.102 2R, 200]. "foot": the two studs of the plate for the feet of the coil's strap
COIL = dict(n=(-.6947, .7193), a=(.7193, .6947), s=-.0095, x=(2.8895, 2.9590), h=.1390, foot=-.0580, fx=(2.8835, 2.9685))


MOUTH, MOUTH_D = (2.8440, -.3340, .6240), (-.47, -.73, .49)         # round mouth of the hot air socket, towards the hose from the blower [F 198]


def coil_point(s, h, x=2.9290):
    n, a = COIL["n"], COIL["a"]
    return Vector((x, n[0] * h + a[0] * s, ZF + n[1] * h + a[1] * s))


def housing_profile(gap=0.0):
    """Outer outline (r, x) of the barrel from the front rim to the end of the lip; the crankcase is cut with it."""
    return [(.1365 + gap, XF - gap), (.1365 + gap, 2.8985), (.1350 + gap, 2.8990), (.1350 + gap, XRIB), (.1328 + gap, 2.9500), (.1326 + gap, 2.9700), (.1331 + gap, 2.9745), (.1345 + gap, 2.9772), (.1385 + gap, 2.9798), (.1422 + gap, 2.9812),
            (.1435 + gap, XLIP + .0006), (.1433 + gap, 2.9840), (.1415 + gap, 2.9858 + gap)]


def housing(e):
    """105-00/1: one casting: barrel with blind grooves under the strap, recess with the cast number, lip; ring of the alternator on four vanes."""
    a = T_asm("fan_housing", "Fan housing", e, {"Material": "light alloy"}, (1, 0, 0))
    O = (0, 0, ZF)
    M = "cyl_alu"
    out = [(.1268, XF), (.1294, XF), (.1298, XF + .0004), (.1300, XF + .0036), (.1332, XF + .0036), (.1335, XF + .0004), (.1339, XF), (.1361, XF), (.1365, XF + .0004), (.1365, 2.8984), (.1359, 2.8990)]
    for g0, g1 in ((2.8992, 2.9065), (2.9100, 2.9175), (2.9210, 2.9285), (2.9320, 2.9395)):      # four grooves between the ribs
        out += [(.1350, g0 - .0002), (.1346, g0 + .0004), (.1312, g0 + .0010), (.1308, g0 + .0018), (.1308, g1 - .0018), (.1312, g1 - .0010), (.1346, g1 - .0004), (.1350, g1)]
    out += [(r, x) for r, x in housing_profile() if x >= XRIB]
    out += [(.1380, XEND - .0002), (.1340, XEND), (.1300, 2.9860), (.1268, 2.9838), (.1250, 2.9800), (.1245, 2.9760), (.1245, 2.9440), (.1258, 2.9200)]
    lib.lathe("fan_ring", out, origin=O, axis=(1, 0, 0), seg=144, closed=True, mat=M, asm=a)
    sector = lambda r0, r1, t0, t1, n: [polar(r1, t) for t in np.linspace(t0, t1, n)] + [polar(r0, t) for t in np.linspace(t1, t0, n)]      # noqa: E731
    for k, t in enumerate((-36, -18, 3, 24, 45, 66, 87, 108, 129, 150, 171, 192)):               # cross bars of the grooves
        w = 1.5 if k > 1 else 4.0                           # beside the pad the grooves run out
        lib.prism(f"fan_bar{k}", sector(.1290, .1349, t - w, t + w, 5), "YZ", 2.8975, 2.9410, mat=M, asm=a, bevel=.0006)
    # smooth pad between two edges: the strap runs in it, the edges lie in the crankcase
    lib.prism("fan_pad", sector(.1275, RPAD - .0016, *PAD, 60), "YZ", XPAD, 2.9500, mat=M, asm=a, bevel=.0006)
    for k, (x0, x1) in enumerate(((XPAD, XPAD + .0050), (2.9462, 2.9500))):
        lib.prism(f"fan_pad_edge{k}", sector(.1300, RPAD, *PAD, 60), "YZ", x0 - .0002, x1 + .0002, mat=M, asm=a, bevel=.0006)
    # ring of the alternator: flange with six bolt eyes in front, skirt behind it
    ring = lib.lathe("fan_seat", [(.0650, XG[0]), (.0738, XG[0]), (.0752, XG[0] + .0008), (.0759, XG[0] + .0026), (.0802, 2.8890), (.0812, 2.8960), (.0812, XG[2] - .0006), (.0806, XG[2]), (.0766, XG[2]), (.0761, XG[2] - .0008), (.0754, XG[1] + .0010), (.0744, XG[1]), (.0650, XG[1])],
                     origin=O, axis=(1, 0, 0), seg=96, closed=True, mat=M, asm=a)
    T.safe_cut(ring, [lib.cyl(f"cut_fs{k}", polar(RSTUD, 30 + 60 * k, XG[0] - .004), polar(RSTUD, 30 + 60 * k, XG[1] + .004), .0034, seg=20) for k in range(6)])
    for k in range(6):
        c = polar(RSTUD, 30 + 60 * k)
        lib.prism(f"fan_lug{k}", [(c[0] + .0069 * math.cos(q), c[1] + .0069 * math.sin(q)) for q in np.linspace(0, 2 * math.pi, 25)[:-1]], "YZ", XG[0] + .0002, XG[1] - .0002, holes=[lib.circle2d(*c, .0034, 18)], mat=M, asm=a)
    # four broad twisted vanes: axial in front, against the swirl of the impeller behind
    for k, c in enumerate((-2, 87, 181, 270)):
        G = []
        for v in np.linspace(0, 1, 9):
            row = []
            for u in np.linspace(0, 1, 13):
                q = u ** 1.5
                r = (.0745 + .0540 * v) * (1 - u) + (.0800 + .0470 * v) * u
                x = (2.8750 + .0190 * v) * (1 - u) + (2.9012 + .0215 * v) * u
                row.append(polar(r, c + (-15 + 9 * v) * (1 - q) + (13 + 2 * v) * q, x))
            G.append(row)
        sheet(f"fan_vane{k}", G, .0030, M, a)
    # eyes for the screws of the air guide on the front rim, notch with a hole at the left
    for k, t in enumerate((50, 82, 115, 192)):
        q = math.radians(t)
        er, et = Vector((0, math.cos(q), math.sin(q))), Vector((0, -math.sin(q), math.cos(q)))
        T.pl(f"fan_eye{k}", lib.rect2d(-.0068, .0068, -.0070, .0070, .0025), Vector((2.8927, 0, ZF)) + er * .1290, (1, 0, 0), et, 0, .0092, holes=[(0, 0, .0031)], n=er, mat=M, asm=a, bevel=.0006)
    # 1A studs for the plate of the coil: square bosses on the front rim and in the recess
    n, ax, s = Vector((0, *COIL["n"])), Vector((0, *COIL["a"])), COIL["s"]
    for k, x in enumerate(COIL["x"]):
        T.pl(f"fan_boss{k}", lib.rect2d(-.0090, .0090, -.0095, .0095, .0022), coil_point(s, .1275, x), (1, 0, 0), ax, 0, COIL["h"] - .1275, n=n, mat=M, asm=a, bevel=.0009)
        T.thread(f"fan_stud{k}", coil_point(s, COIL["h"] - .004, x), coil_point(s, COIL["h"], x) + n * .0085, .0040, a, "zinc", seg=16)
    # cast number on its plate in the recess, foundry mark and date clock beside it [F BaT-165 no. 260, 261]
    XN = 2.9612
    face = lambda u, h, r: (h, r * math.sin(u / .1330), ZF + r * math.cos(u / .1330))              # noqa: E731  read from behind: left = left side of the car
    sheet("fan_number_plate", [[face(u, h, .1329) for h in (XN + .0052, XN, XN - .0052)] for u in np.linspace(-.0345, .0345, 25)], .0008, M, a, up=(0, 0, 1))
    v, f = text_mesh("930.106.102.0R", .0076)
    bm = bmesh.new()
    vs = [bm.verts.new(face(x, XN - z, .1344 if w > 0 else .1330)) for x, z, w in v]
    for q in f:
        try:
            bm.faces.new([vs[k] for k in q])
        except ValueError:
            pass
    lib.obj_from_bm("fan_number", bm, mat=M, asm=a, smooth=20)
    for k, u in enumerate((-.0440, .0440)):
        for j, r in enumerate((.0036, .0021)[:1 + k]):
            T.spine(f"fan_mark{k}{j}", [(Vector(face(u + r * math.cos(q), XN + r * math.sin(q), .1328)), .0004, .0004) for q in np.linspace(0, 2 * math.pi, 25)], up=(0, 0, 1), smooth_pts=0, k=6, mat=M, asm=a)
    strap(e)
    return a


def strap(e):
    """105-00/2 with its screw 2A: 50 mm wide sheet round the barrel, straight ends that narrow into boxes for the screw [F: new strap 964 106 251 20; BaT-165 no. 260, 261; 198]."""
    b = T_asm("fan_strap", "Fan housing strap", e, {"Width": "50 mm"}, (0, 0, 1))
    x0, x1, xm = 2.8994, 2.9460, 2.9227                     # between the edges of the pad
    g, half = 31.0, 6.5                                     # the ends meet at the upper right
    r0, rp = .1351, RPAD - .0015                            # on the ribs, in the pad
    # taut outline: the hull of barrel and pad, then straight on to the ends
    P = [np.array(polar(r0, t)) for t in np.linspace(g + 30, 360 + g - 30, 260) if not PAD[0] <= t <= PAD[1]] + [np.array(polar(rp, t)) for t in np.linspace(*PAD, 90)]
    ends = [np.array(polar(.1505, g + half)), np.array(polar(.1505, g - half))]
    P = np.array(P + ends)
    def hull(Q):
        Q = sorted(map(tuple, Q))
        def half_(R):
            H = []
            for p in R:
                while len(H) > 1 and (H[-1][0] - H[-2][0]) * (p[1] - H[-2][1]) - (H[-1][1] - H[-2][1]) * (p[0] - H[-2][0]) <= 0:
                    H.pop()
                H.append(p)
            return H
        return half_(Q)[:-1] + half_(Q[::-1])[:-1]
    H = hull(P)                                             # counter-clockwise; start at the end above the gap
    k0 = min(range(len(H)), key=lambda k: math.hypot(H[k][0] - ends[0][0], H[k][1] - ends[0][1]))
    H = np.array(H[k0:] + H[:k0])
    L = resample(H, 240)
    s = np.concatenate([[0], np.cumsum(np.linalg.norm(L[1:] - L[:-1], axis=1))])
    G = []
    for (y, z), d in zip(L, np.minimum(s, s[-1] - s)):
        w = float(np.interp(d, (0, .0100, .0520), (.0120, .0128, (x1 - x0) / 2)))              # half width: 24 mm at the box
        c = float(np.interp(d, (0, .0520), (xm, (x0 + x1) / 2)))
        G.append([(c + w * f, y, z) for f in np.linspace(-1, 1, 7)])
    sheet("strap_band", G, .0010, "strap_zinc", b, up=None)
    out = {}
    for m, (E0, E1) in ((1, (L[0], L[6])), (-1, (L[-1], L[-7]))):
        q = Vector((0, *(E0 - E1))).normalized()            # along the strap towards the gap
        r = Vector((0, E0[0], E0[1])) - Vector((0, 0, ZF))
        r = (r - q * r.dot(q)).normalized()
        O2 = Vector((xm, *E0))
        T.pl(f"altstrap_ear{m}", [(-.0120, -.0006), (.0120, -.0006), (.0120, .0170), (.0085, .0205), (-.0085, .0205), (-.0120, .0170)], O2, (1, 0, 0), r, 0, .0016, holes=[(0, .0105, .0044)], n=-q, mat="strap_zinc", asm=b, bevel=.0003)
        for k in (-1, 1):                                   # folded sides of the box
            T.pl(f"strap_gus{m}{k}", [(0, 0), (.0420, 0), (.0420, .0012), (.0050, .0170), (0, .0170)], O2 + Vector((k * .0116, 0, 0)), (-q + Vector((k * .22, 0, 0))).normalized(), r, -.0006, .0006, n=(1, 0, 0), mat="strap_zinc", asm=b, bevel=0)
        out[m] = O2 + r * .0105
    p1, p0 = out[1], out[-1]
    d = (p1 - p0).normalized()
    T.allen("strap_screw", p1 - d * .0002, d, .0065, b, h=.0080, washer=.0080)
    T.thread("strap_screw_thread", p1 - d * .0002, p0 - d * .0130, .0040, b, "zinc")
    T.nut("strap_nut", p0 - d * .0004, -d, .013, b, h=.0065, bore=.0040)


def fan(e):
    """6 impeller with 11 blades, 7 shims, 8 pulley half, 9 cap, 11 nut, 12 belt.

    Hub 166 mm, riveted plate 130 mm with six rivets and pulley 85 mm: ratios on BaT-162 no. 198 and BaT-165 no. 260 against the
    ring; the trade lists the pulley of the 245 mm impeller as 3.25 in (82.6 mm)."""
    a = T_asm("fan_impeller", "Cooling fan", e, {"Diameter": "245 mm", "Blades": "11"}, (1, 0, 0))
    O = (0, 0, ZF)
    lib.lathe("impeller_hub", [(.0815, 2.9430), (.0815, 2.9690), (.0808, 2.9756), (.0790, 2.9816), (.0758, 2.9866), (.0714, 2.9898), (.0668, 2.9913), (.0643, 2.9915), (.0639, 2.9908), (.0638, 2.9888), (.0480, 2.9888), (.0480, 2.9868),
                               (.0648, 2.9868), (.0708, 2.9856), (.0750, 2.9826), (.0777, 2.9788), (.0791, 2.9740), (.0793, 2.9690), (.0793, 2.9430)], origin=O, axis=(1, 0, 0), seg=96, closed=True, mat="magnesium", asm=a)
    for k in range(11):
        t = 360 * k / 11
        G = []
        for r, st in ((.0808, 45), (.0950, 50), (.1090, 55), (.1222, 58)):                      # it turns clockwise, seen from behind: the rear edge runs ahead [F 198, BaT-165 no. 260]
            row = []
            for f in np.linspace(-1, 1, 11):
                dx = f * .0200
                dt = -math.degrees(math.tan(math.radians(st)) * dx / r) + 3.0 * (1 - f * f)
                row.append(polar(r, t + dt, 2.9635 + dx))
            G.append(row)
        sheet(f"impeller_blade{k}", G, .0026, "magnesium", a)
    lib.lathe("impeller_plate", [(.0095, 2.9868), (.0145, 2.9868), (.0145, 2.9888), (.0634, 2.9888), (.0636, 2.9893), (.0636, 2.9908), (.0520, 2.9908), (.0508, 2.9914), (.0504, 2.9930), (.0494, 2.9936), (.0450, 2.9938), (.0432, 2.9946), (.0425, 2.9962), (.0425, 3.0014),
                                 (.0418, 3.0018), (.0335, 3.0045), (.0300, 3.0045), (.0290, 3.0010), (.0095, 3.0010)], origin=O, axis=(1, 0, 0), seg=96, closed=True, mat="strap_zinc", asm=a)
    for k in range(6):
        lib.lathe(f"impeller_rivet{k}", [(0, .0012), (.0022, .0011), (.0032, .0004), (.0033, 0), (0, 0)], origin=polar(.0572, 60 * k + 45, 2.9908), axis=(1, 0, 0), seg=18, mat="steel_brushed", asm=a)
    p = T_asm("fan_pulley", "Fan pulley half", e, {"Diameter": "85 mm", "Shims": "set the belt tension"}, (1, 0, 0))
    for k in range(3):
        lib.ring(f"fan_shim{k}", (3.0046 + .0008 * k, 0, ZF), (3.0053 + .0008 * k, 0, ZF), .0200, .0095, seg=48, mat="steel", asm=p)
    # deep cup, the nut stands on its floor [F 198; BaT-165 no. 260]
    disc = lib.lathe("fan_pulley_disc", [(.0095, 3.0072), (.0290, 3.0072), (.0305, 3.0080), (.0330, 3.0095), (.0418, 3.0122), (.0425, 3.0126), (.0425, 3.0152), (.0418, 3.0160), (.0392, 3.0164), (.0384, 3.0172), (.0380, 3.0192), (.0370, 3.0200), (.0356, 3.0196), (.0350, 3.0184), (.0346, 3.0110), (.0336, 3.0101), (.0300, 3.0100), (.0095, 3.0100)],
                     origin=O, axis=(1, 0, 0), seg=80, closed=True, mat="strap_zinc", asm=p)
    T.safe_cut(disc, [lib.cyl(f"cut_fp{k}", polar(.0235, 90 * k - 12, 3.00), polar(.0235, 90 * k - 12, 3.02), .0026, seg=16) for k in range(4)]
               + [lib.cyl(f"cut_fq{k}", polar(.0330, 180 * k + 73, 3.0140), polar(.0440, 180 * k + 73, 3.0140), .0028, seg=16) for k in range(2)])
    lib.ring("fan_shim_o", (3.0101, 0, ZF), (3.0108, 0, ZF), .0200, .0095, seg=40, mat="steel", asm=p)
    lib.lathe("fan_cap", [(.0088, 3.0109), (.0190, 3.0109), (.0190, 3.0118), (.0165, 3.0136), (.0125, 3.0142), (.0088, 3.0142)], origin=O, axis=(1, 0, 0), seg=48, closed=True, mat="steel_dark", asm=p)
    T.nut("fan_nut", (3.0142, 0, ZF), (1, 0, 0), .024, p, h=.0095, bore=.0083, stud=.003)
    # belt round both pulleys
    b = T_asm("fan_belt", "Fan belt", e, {"Size": "9.5 x 695"}, (1, 0, 0))
    r1, r2 = .0402, .0559                                   # outer face of the belt at the fan and at the crankshaft: 706 round, the catalogue's belt is 695
    c1, c2 = np.array((0.0, ZF)), np.array((0.0, ZC))
    s = math.asin((r2 - r1) / (ZF - ZC))
    loop = [c1 + r1 * np.array((math.cos(t), math.sin(t))) for t in np.linspace(-s, math.pi + s, 40)] + [c2 + r2 * np.array((math.cos(t), math.sin(t))) for t in np.linspace(math.pi + s, 2 * math.pi - s, 46)]
    loop = resample([*loop, loop[0]], 141)[:-1]
    G = []
    nrm = np.roll(loop, -1, 0) - np.roll(loop, 1, 0)
    nrm = np.stack([nrm[:, 1], -nrm[:, 0]], 1) / np.linalg.norm(nrm, axis=1, keepdims=True)
    for q, n in zip(loop, nrm):
        G.append([(X_BELT + dx, *(q + n * h)) for dx, h in ((-.0047, 0), (.0047, 0), (.0030, -.0080), (-.0030, -.0080))])
    bm = bmesh.new()
    V = [[bm.verts.new(v) for v in row] for row in G]
    for i in range(len(V)):
        A, B = V[i], V[(i + 1) % len(V)]
        for j in range(4):
            bm.faces.new((A[j], A[(j + 1) % 4], B[(j + 1) % 4], B[j]))
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    lib.obj_from_bm("belt_body", bm, mat="rubber", asm=b, smooth=30)


def duct(name, st, t, mat, asm, k=48):
    """Open duct through stations (centre, direction, half width, half height, exponent)."""
    G = []
    for c, d, hw, hh, n in st:
        d = Vector(d).normalized()
        u = d.cross(Vector((0, 0, 1))).normalized()
        v = u.cross(d)
        pts = T.rounded(hw, hh, n, k)
        G.append([tuple(Vector(c) + u * x + v * y) for x, y in [*pts, pts[0]]])
    return sheet(name, G, t, mat, asm)


def alternator(e):
    """902-05/1: slides into the housing's ring from behind until its ears lie on the flange; six long studs hold flange and duct 10 in front."""
    a = T_asm("alternator", "Alternator", e, {"Output": "14 V, 70 A"}, (1, 0, 0))
    O = (0, 0, ZF)
    L = lambda nm, prof, mat, sg=72: lib.lathe(nm, prof, origin=O, axis=(1, 0, 0), seg=sg, closed=True, mat=mat, asm=a)      # noqa: E731
    rear = L("alt_rear", [(.0110, 2.9790), (.0240, 2.9790), (.0260, 2.9770), (.0480, 2.9745), (.0590, 2.9700), (.0628, 2.9630), (.0636, 2.9550), (.0640, 2.9500), (.0640, 2.9092), (.0600, 2.9092), (.0600, 2.9540), (.0580, 2.9600), (.0520, 2.9670), (.0110, 2.9710)], "cyl_alu")
    T.safe_cut(rear, [lib.prism(f"cut_aw{k}", [polar(r, t) for r, t in [(.0290, 60 * k + q) for q in np.linspace(-17, 17, 5)] + [(.0490, 60 * k + q) for q in np.linspace(20, -20, 7)]], "YZ", 2.955, 2.99) for k in range(6)])
    L("alt_stator", [(.0480, 2.8892), (.0640, 2.8892), (.0640, 2.9090), (.0480, 2.9090)], "steel_dark")
    for k in range(6):
        L(f"alt_lam{k}", [(.0630, 2.8898 + .0032 * k), (.0645, 2.8898 + .0032 * k), (.0645, 2.8916 + .0032 * k), (.0630, 2.8916 + .0032 * k)], "steel_brushed")
    front = L("alt_front", [(.0140, 2.8715), (.0320, 2.8705), (.0540, 2.8708), (.0590, 2.8722), (.0602, 2.8745), (.0602, 2.8842), (.0640, 2.8842), (.0640, 2.8890), (.0565, 2.8890), (.0565, 2.8765), (.0140, 2.8760)], "cyl_alu")
    T.safe_cut(front, [lib.prism(f"cut_af{k}", [polar(r, t) for r, t in [(.0330, 45 * k + q) for q in np.linspace(-13, 13, 5)] + [(.0480, 45 * k + q) for q in np.linspace(15, -15, 7)]], "YZ", 2.86, 2.880) for k in range(8)])
    # winding, claw pole rotor, shaft, slip rings
    L("alt_winding", [(.0485, 2.8810), (.0540, 2.8785), (.0558, 2.8810), (.0558, 2.9560), (.0535, 2.9590), (.0485, 2.9560)], "copper")
    L("alt_rotor", [(.0090, 2.8810), (.0440, 2.8810), (.0462, 2.8835), (.0462, 2.9560), (.0440, 2.9585), (.0090, 2.9585)], "steel_dark")
    for k in range(6):
        t = 60 * k
        lib.prism(f"alt_claw{k}", [polar(.0440, t - 11), polar(.0474, t - 11), polar(.0474, t + 11), polar(.0440, t + 11)], "YZ", 2.8845, 2.9550, mat="steel_forged", asm=a, bevel=.0008)
    lib.cyl("alt_shaft", (2.8600, 0, ZF), (3.0200, 0, ZF), .0084, seg=32, mat="steel_brushed", asm=a)
    L("alt_shoulder", [(.0084, 2.9792), (.0150, 2.9792), (.0150, 2.9866), (.0084, 2.9866)], "steel_brushed", 36)
    for k in (0, 1):
        L(f"alt_slip{k}", [(.0084, 2.8615 + .0052 * k), (.0145, 2.8615 + .0052 * k), (.0145, 2.8655 + .0052 * k), (.0084, 2.8655 + .0052 * k)], "copper", 36)
    # through studs with slotted heads behind; nuts 5 on spring washers 4 in front
    n = T_asm("alternator_nuts", "Alternator nuts", a, {"Thread": "M6"}, (-1, 0, 0))
    for k in range(6):
        c = lambda x: polar(RSTUD, 30 + 60 * k, x)                                                        # noqa: B023,E731
        q = math.radians(30 + 60 * k)
        er, et = Vector((0, math.cos(q), math.sin(q))), Vector((0, -math.sin(q), math.cos(q)))
        for j, (x, h) in enumerate(((XG[1] + .0002, .0048), (2.9094, .0060))):                            # ears of the front and the rear frame
            T.pl(f"alt_lug{k}{j}", [(-.0085, -.0110), (.0020, -.0070), (.0058, -.0040), (.0072, 0), (.0058, .0040), (.0020, .0070), (-.0085, .0110)], c(x), er, et, 0, h, n=(1, 0, 0), mat="cyl_alu", asm=a, bevel=.0006)
        lib.cyl(f"alt_tube{k}", c(XG[1] + .0045), c(2.9098), .0032, seg=20, mat="steel", asm=a)
        T.thread(f"alt_stud{k}", c(XG[1]), c(2.8608), .0030, a, "zinc", seg=16)
        head = lib.lathe(f"alt_screw{k}", [(0, .0044), (.0032, .0044), (.0039, .0036), (.0039, 0), (0, 0)], origin=c(2.9154), axis=(1, 0, 0), seg=20, mat="steel", asm=a)
        q = c(2.9194)
        T.safe_cut(head, [lib.box(f"cut_as{k}", q[0] - .0010, q[0] + .0040, q[1] - .0060, q[1] + .0060, q[2] - .0006, q[2] + .0006)])
        T.nut(f"alt_nut{k}", c(XG[0] - .0012), (-1, 0, 0), .010, n, h=.0050, bore=.0030, washer=.0058, stud=0)
    # regulator with brushes, terminals and the diode plate at the front, inside the duct
    r = T_asm("alternator_regulator", "Voltage regulator", a, None, (-1, 0, 0))
    lib.box("alt_reg", 2.8560, 2.8702, -.0260, .0160, ZF - .0480, ZF - .0190, mat="plastic_black", asm=r, bevel=.0020)
    lib.box("alt_reg_plate", 2.8542, 2.8562, -.0230, .0130, ZF - .0460, ZF - .0210, mat="steel", asm=r, bevel=.0006)
    for k in (-1, 1):
        T.allen(f"alt_reg_screw{k}", (2.8542, -.0050 + k * .0140, ZF - .0335), (-1, 0, 0), .0035, r, h=.0030)
        lib.box(f"alt_dist{k}", 2.8610, 2.8702, k * .0290 - .0085, k * .0290 + .0085, ZF + .0230, ZF + .0340, mat="plastic_black", asm=a, bevel=.0015)
        T.thread(f"alt_term{k}", (2.8720, k * .0130, ZF + .0400), (2.8520, k * .0130, ZF + .0400), .0030, a, "zinc", seg=14)
        T.nut(f"alt_term_nut{k}", (2.8702, k * .0130, ZF + .0400), (-1, 0, 0), .010, a, h=.0040, bore=.0030, washer=.0058)
    lib.cyl("alt_resistor", (2.8660, -.0100, ZF + .0220), (2.8660, .0100, ZF + .0220), .0030, seg=16, mat="tape_white" if "tape_white" in PALETTE else "steel", asm=a)
    sheet("alt_diodes", [[polar(r_, t, 2.8780) for r_ in (.0300, .0400, .0470)] for t in np.linspace(20, 200, 30)], .0018, "cyl_alu", a)
    # ground strap generator - crankcase
    g = T_asm("alternator_ground", "Ground strap", a, None, (0, 1, 0))
    gx, gy, gz = GROUND[0], GROUND[1], ZC + GROUND[2]
    P = T.smooth_path([(2.8546, .0480, .5850), (2.8580, .0600, .5680), (2.8580, .0600, .5450), (2.8520, .0460, .5290), (gx + .0020, gy + .0070, gz + .0016), (gx - .0010, gy - .0050, gz + .0013)], 6)
    T.spine("alt_ground_braid", [(p, .0060, .0012) for p in P], up=(0, .4, 1), smooth_pts=0, k=16, mat="mesh_steel", asm=g)
    T.bolt("alt_ground_bolt", (gx, gy, gz + .0026), (0, 0, 1), .010, g, h=.0045, washer=.0070, shank=.0030, L=.0100, wt=.0012)
    # 10 hub extension: funnel round the front of the alternator with six slotted ears, trough down to the left
    h = T_asm("fan_hub_extension", "Alternator air duct", e, {"Material": "sheet steel"}, (-1, 0, 0))
    duct("hubext_body", [((XG[0] - .0002, 0, ZF), (-1, 0, 0), .0738, .0738, 2), ((XG[0] - .0050, 0, ZF), (-1, 0, 0), .0738, .0738, 2), ((2.8580, -.0010, ZF - .0005), (-1, 0, 0), .0700, .0700, 2), ((2.8470, -.0060, ZF - .0030), (-1, -.15, -.10), .0610, .0590, 2.05), ((2.8340, -.0170, ZF - .0110), (-.85, -.40, -.30), .0500, .0440, 2.2),
                         ((2.8200, -.0370, ZF - .0240), (-.75, -.58, -.34), .0420, .0300, 2.6), ((2.7950, -.0560, ZF - .0370), (-.75, -.58, -.34), .0415, .0200, 3.2), ((2.7720, -.0730, ZF - .0480), (-.75, -.58, -.34), .0430, .0130, 3.6)], .0010, "black_paint", h)
    lib.ring("hubext_flange", (XG[0] - .0012, 0, ZF), (XG[0] - .0002, 0, ZF), .0752, .0728, seg=72, mat="black_paint", asm=h)
    for k in range(6):
        c = polar(RSTUD, 30 + 60 * k)
        t = math.radians(30 + 60 * k)
        ex, ey = Vector((0, math.cos(t), math.sin(t))), Vector((0, -math.sin(t), math.cos(t)))
        T.pl(f"hubext_ear{k}", [(-.0060, -.0062), (.0060, -.0075), (.0060, .0075), (-.0060, .0062), (-.0060, .0033), (.0010, .0033), (.0010, -.0033), (-.0060, -.0033)], (XG[0] - .0012, *c), ex, ey, 0, .0010, n=(1, 0, 0), mat="black_paint", asm=h, bevel=0)


# --------------------------------------------------------------------------------------------------- air guide, tins
XS = 2.6880                                                 # the hump ends in front of the breather and the thermostat
HUMP = ((2.6880, .5600, .0900, .5450), (2.6960, .5950, .0960, .5480), (2.7060, .6270, .1000, .5560), (2.7220, .6620, .1060, .5700), (2.7500, .6890, .1120, .5880), (2.8000, .6985, .1220, .6020), (2.8450, .7060, .1310, .6120), (2.8640, .7180, .1360, .6160), (2.8770, .7360, .1392, .6180), (2.8850, .7480, .1398, .6170), (2.8925, .7530, .1400, .6150), (2.9080, .7530, .1400, .6150))


def base(u):
    return float(np.interp(u, (.088, .110, .150, .175, .212, .262, .2735, .2845), (.5360, .5310, .5180, .5090, .5075, .5110, .5205, .5205)))


def hump(x):
    H = np.array(HUMP)
    return [float(np.interp(x, H[:, 0], H[:, i])) for i in (1, 2, 3)]


def section(x, sd, n=26, m=22):
    """(y, z) of the air guide from the top of the hump outwards to the head, on side sd."""
    zt, a, zc = hump(x)
    f = min(1.0, max(0.0, (x - XS) / .050))
    arch = [(a * math.sin(t), zc + (zt - zc) * math.cos(t)) for t in np.linspace(0, math.pi / 2, 24)]
    foot = max(a + .0010, .088)
    side = [(foot + .0060 * f * q, zc + (base(foot + .012) + .004 - zc) * q) for q in np.linspace(.15, 1, 8)]
    edge = side[-1][0] + .010
    out = [(u, base(u)) for u in np.linspace(edge, .2845, 16)]
    A = resample(arch + side, n)
    B = resample([tuple(A[-1])] + out, m)[1:]
    return [(x, sd * u, z) for u, z in np.vstack([A, B])]


def shroud(e):
    a = T_asm("air_guide", "Cooling air guide", e, {"Colour": "black"}, (0, 0, 1))
    xs1 = [XS, 2.692, 2.696, 2.701, 2.706, 2.714, 2.722, 2.735, 2.750, 2.775, 2.800, 2.822, 2.845, 2.856]
    xs2 = [2.856, 2.864, 2.870, 2.877, 2.881, 2.885, 2.889, 2.8925]
    obs = []
    G = [section(x, -1)[::-1] + section(x, 1)[1:] for x in xs1]
    obs.append(sheet("ag_main", G, .0020, SHROUD, a, up=(0, 0, 1)))
    G = []
    for x in xs2:                                           # behind the chain housing flange only over the fan's band and the right bank
        zt, r, zc = hump(x)
        left = [(x, -r * math.sin(t), zc + (zt - zc) * math.cos(t)) for t in np.linspace(math.radians(103), 0, 25)[:-1]]
        G.append(left + section(x, 1))
    obs.append(sheet("ag_rear", G, .0020, SHROUD, a, up=(0, 0, 1)))
    obs.append(sheet("ag_heel", [section(x, 1)[25:] for x in (2.8920, 2.8970, 2.9020, 2.9075)], .0020, SHROUD, a, up=(0, 0, 1)))      # the right bank goes on beside the housing
    # its rear edge ends on the front rim of the housing, in front of the strap; one tab reaches back over an eye of the rim [F BaT-165 no. 261, 198]
    q = math.radians(50)
    er, et = Vector((0, math.cos(q), math.sin(q))), Vector((0, -math.sin(q), math.cos(q)))
    T.pl("ag_tab", [(-.0060, -.0170), (.0010, -.0150), (.0075, -.0090), (.0085, 0), (.0075, .0090), (.0010, .0150), (-.0060, .0170)], Vector((2.8915, 0, ZF)) + er * .1384, (1, 0, 0), et, 0, .0024, holes=[(.0012, 0, .0032)], n=er, mat=SHROUD, asm=a, bevel=.0004)
    for sd, x0 in ((-1, 2.4870), (1, 2.5405)):
        X = np.linspace(x0, XS, 14)
        G = [[(x, sd * u, base(u) + .010 * max(0, (.100 - u) / .012)) for u0 in (.088 if sd < 0 or x > 2.5960 else .1205,) for u in np.concatenate([np.linspace(u0, u0 + .012, 6), np.linspace(u0 + .018, .2845, 18)])] for x in X]
        obs.append(sheet(f"ag_wing{sd}", G, .0020, SHROUD, a, up=(0, 0, 1)))
        # rail in front, down to the front tin
        obs.append(sheet(f"ag_front{sd}", [[(x0 + dx, sd * u, base(u) - h) for u in np.linspace(.1160 if sd < 0 else .1205, .2845, 14)] for dx, h in ((.0010, 0), (0, .0060), (0, .0180 if sd > 0 else .0110))], .0020, SHROUD, a))
    # wall between the hump and the chain housing on the left
    zt, r, zc = hump(2.856)
    T.pl("ag_wall", [(.0240, .5475), (.1330, .5870), (.1375, .5870), (.1400, .5600), (.1520, .5230), (.1300, .5230), (.1000, .5400), (.0240, .5400)], (2.8550, 0, 0), (0, -1, 0), (0, 0, 1), 0, .0020, n=(1, 0, 0), mat=SHROUD, asm=a)
    cut = {"ag_main": [], "ag_rear": [], "ag_wing-1": [], "ag_wing1": []}
    for sd, s in (("L", -1), ("R", 1)):
        for k, x in enumerate(CYL_X[sd]):
            pts = lib.rect2d(x - .0475, x + .0475, .2110, .2735, .022)
            for nm in ("ag_main", "ag_rear", f"ag_wing{s}"):
                lo, hi = {"ag_main": (XS, 2.856), "ag_rear": (2.856, 2.9075)}.get(nm, (2.4, XS))
                if x + .0475 > lo and x - .0475 < hi and not (nm == "ag_rear" and s < 0):
                    cut[nm].append(lib.prism(f"cut_{nm}{sd}{k}", [(p, s * q) for p, q in pts], "XY", .49, .54))
    cut["ag_rear"] += [lib.cyl(f"cut_agr{k}", coil_point(COIL["s"], .1200, x), coil_point(COIL["s"], .1600, x), .0142, seg=28) for k, x in enumerate(COIL["x"][:1])]
    cut["ag_rear"].append(lib.box("cut_ag_hot", 2.8610, 2.8890, -.1600, -.1050, .6120, .6930))      # air to the hot air socket
    cut.setdefault("ag_heel", []).append(lib.box("cut_ag_snd", 2.8990, 2.9200, .1300, .1780, .49, .56))      # clear of the block of the oil pressure sender
    cut["ag_heel"].append(lib.box("cut_ag_tee", 2.9035, 2.9300, .1700, .2250, .49, .56))      # clear of the T-piece of the camshaft oil line
    cut["ag_wing1"].append(lib.prism("cut_ag_cool", lib.rect2d(2.5560, 2.6180, .1390, .2060, .012), "XY", .48, .56))      # air to the oil cooler
    cut["ag_wing-1"].append(lib.cyl("cut_ag_wur", (2.5640, -.1180, .50), (2.5640, -.1180, .56), .0056, seg=20))      # long screw of the warm-up regulator
    for ob in obs:
        c = cut.get(ob.name)
        if c:
            T.safe_cut(ob, c)
    # 10 screws along the edges of the heads and at the fan ring, 9 stopper, 14, 15 sleeve and clip
    for sd, s in (("L", -1), ("R", 1)):
        xs = [(CYL_X[sd][k] + CYL_X[sd][k + 1]) / 2 for k in (0, 1)] + [CYL_X[sd][2] - .0535]
        for k, x in enumerate(xs):
            T.bolt(f"ag_screw_{sd}{k}", (x, s * .2620, base(.262) + .0022), (0, 0, 1), .010, a, h=.0045, washer=.0070, shank=.0030, L=.0100, wt=.0012)
    T.bolt("ag_screw_r0", Vector((2.8927, 0, ZF)) + er * .1409, er, .010, a, h=.0045, washer=.0070, shank=.0030, L=.0100, wt=.0012)
    for k, y in enumerate((-.1650, .1650)):                 # 16, 17
        T.nut(f"ag_nut{k}", (2.7000, y, base(.165) + .0022), (0, 0, 1), .010, a, h=.0050, bore=.0030, washer=.0070, stud=.004)
    lib.lathe("ag_stopper", [(0, 0), (.0092, 0), (.0092, .0022), (.0070, .0032), (0, .0032)], origin=(2.6000, -.1900, base(.19) + .0020), axis=(0, 0, 1), seg=26, mat="rubber", asm=a)
    lib.lathe("ag_sleeve", [(0, 0), (.0090, 0), (.0090, .0050), (.0065, .0062), (.0065, .0340), (0, .0340)], origin=(2.6620, .1500, base(.15) + .0020), axis=(0, 0, 1), seg=26, mat="plastic_black", asm=a)
    lib.ring("ag_clip", (2.6620, .1500, base(.15) + .0300), (2.6620, .1500, base(.15) + .0312), .0105, .0066, seg=24, mat="zinc", asm=a)
    # 3 guide to the oil cooler
    g = T_asm("air_guide_cooler", "Oil cooler air guide", a, None, (0, 0, 1))
    G = []
    for x in np.concatenate([np.linspace(2.4614, 2.4740, 9), np.linspace(2.4800, 2.5400, 9), np.linspace(2.5460, 2.6330, 14)]):      # from the opening in the wing forward, over the inner part of the cooler
        ya, yb = float(np.interp(x, (2.5360, 2.5700), (.1420, .1280))), float(np.interp(x, (2.5360, 2.5580), (.2840, .2080)))
        h = .0662 * min(1.0, max(0.0, 1 - max(0.0, (2.4740 - x) / .0126) ** 2.6)) ** (1 / 2.6) * (1 - max(0.0, min(1.0, (x - 2.5400) / .0930)) ** 2.2) + .0010
        foot = lambda y: float(np.interp(x, (2.5300, 2.5440), (.5325, base(y) + .0021)))                    # noqa: E731
        G.append([(x, y, foot(y) + h * max(0.0, 1 - abs(2 * v - 1) ** 3.2) ** .5) for v in np.linspace(0, 1, 33) for y in (ya + (yb - ya) * v,)])
    sheet("agc_body", G, .0014, "guide_grey", g, up=(0, 0, 1))
    sheet("agc_lip", [[(2.5262, y, .4985), (2.5290, y, .5010), (2.5385, y, min(base(y) - .0030, .5080)), (2.5400, y, base(y) - .0060)] for y in np.linspace(.1930, .2840, 16)], .0010, SHROUD, g, up=(0, 0, 1))      # closes the gap between the wing and the cooler
    for k, y in enumerate((.1450, .2000)):
        lib.box(f"agc_tab{k}", 2.6300, 2.6480, y - .0090, y + .0090, base(y) + .0021, base(y) + .0035, mat=SHROUD, asm=g, bevel=.0004)
        T.bolt(f"agc_screw{k}", (2.6400, y, base(y) + .0036), (0, 0, 1), .010, g, h=.0045, washer=.0070, shank=.0030, L=.0060, wt=.0012)


def hot_air(e):
    """105-05/4, 108-10/14 hot air socket on the left behind the fan's band; 6, 7 cover plates, 13 clamp."""
    a = T_asm("hot_air_socket", "Hot air socket", e, None, (0, -1, 0))
    G = []
    pts = T.rounded(1, 1, 4, 48)
    pts = [*pts, pts[0]]
    rim = [Vector(polar(.1425, 164.5 - 17.5 * b_, 2.8750 + .0155 * a_)) for a_, b_ in pts]        # behind the coil's plate [S 105-05/4, F 200]
    d = Vector(MOUTH_D).normalized()
    u = (Vector((1, 0, 0)) - d * d.x).normalized()
    v = u.cross(d)
    v = v if v.z > 0 else -v
    M = Vector(MOUTH)
    rn = [Vector((a_, b_)) for a_, b_ in pts]
    end = [M + (u * q.x + v * q.y) / q.length * .0360 for q in rn]
    for f in np.linspace(0, 1, 16):                          # concave edge on the fan's ring, round mouth at the left
        g_ = f * f * (3 - 2 * f) * .5 + f * .5
        G.append([tuple(p.lerp(q, g_) - Vector((0, 0, .006 * math.sin(math.pi * f)))) for p, q in zip(rim, end)])
    dk = sheet("has_duct", G, .0018, SOCKET, a)
    T.safe_cut(dk, [lib.cyl("cut_has", (2.8815, -.1090, .6625), (2.8815, -.1630, .6885), .0100, seg=28)], keep=.5)      # clear of the coil's stud and nut
    lib.ring("has_lip", M - d * .0010, M + d * .0060, .0386, .0358, seg=48, mat=SOCKET, asm=a)
    # grid under the duct
    for k in range(6):
        y = -.1720 - .0180 * k
        lib.box(f"has_gv{k}", 2.8580, 2.8602, y - .0011, y + .0011, .5240, .6140, mat=SOCKET, asm=a)
    for k, z in enumerate((.5240, .5460, .5700, .5930, .6140)):
        lib.box(f"has_gh{k}", 2.8580, 2.8602, -.2640, -.1700, z - .0012, z + .0012, mat=SOCKET, asm=a)
    lib.box("has_ear", 2.8580, 2.8605, -.2250, -.2070, .5130, .5250, mat=SOCKET, asm=a, bevel=.002)
    T.bolt("has_screw", (2.8606, -.2160, .5185), (1, 0, 0), .010, a, h=.0045, washer=.0070, shank=.0030, L=.0100, wt=.0012)
    c = T_asm("cover_plates_fan", "Cover plates beside the fan", e, None, (1, 0, 0))
    ring = [(math.sqrt(.1390 ** 2 - (z - ZF) ** 2), z) for z in np.linspace(.6420, .5520, 14)] + [(.1290, .5470), (.1290, .5280)]
    pl6 = T.pl("cpf_6", ring + [(.1345, .5280), (.1355, .4760), (.1525, .4760), (.1535, .5280), (.2030, .5280), (.2030, .5760), (.1860, .5820), (.1680, .5950), (.1550, .6150), (.1500, .6420)], (2.9430, 0, 0), (0, 1, 0), (0, 0, 1), 0, .0010, holes=[(.1440, .4830, .0034)], n=(1, 0, 0), mat="black_paint", asm=c, bevel=0)
    from .engine_intake import HOSE_19
    T.safe_cut(pl6, [lib.tube("cut_cpf", T.smooth_path(HOSE_19[5:-4], 8), .0300, seg=36)], keep=.2)      # the hose of the A/C version goes through under the compressor
    T.bolt("cpf_6s", (2.9441, .1440, .4830), (1, 0, 0), .010, c, h=.0045, washer=.0070, shank=.0030, L=.0100, wt=.0012)
    return a


def rail(name, P, w, h, asm, mat="black_paint", up=.0060):
    """Channel-shaped edge of the tins at the height of the body's seal: outline P (x, y) outside, w wide."""
    P = np.array(P, float)
    t = np.gradient(P, axis=0)
    t /= np.linalg.norm(t, axis=1, keepdims=True)
    n = np.stack([t[:, 1], -t[:, 0]], 1)
    if (n * (P - np.array((2.72, 0)))).sum() < 0:
        n = -n
    z = .4570
    prof = ((0, h * .35), (0, up), (-.0012 * 3, up + .0015), (-w * .35, up + .0015), (-w * .42, 0), (-w, 0))
    return sheet(name, [[(*(p + q * d), z + dz) for d, dz in prof] for p, q in zip(P, n)], .0010, mat, asm, up=(0, 0, 1))


TIN9, TIN8 = (2.9362, .4100), (2.9320, -.4085)              # where the two heater hoses pass


def tins(e):
    from .tub import BAY_X, BAY_XR, BAY_Y                   # the opening of the body, whose rubber lip lies on the rails
    from .spec import to_car
    car_x = lambda x: to_car((x, 0, .4685))[0]                # noqa: E731  the engine stands in the car with its nose down
    lip = lambda x: min(.4640, float(np.interp(car_x(x), BAY_X, BAY_Y)) - .0250)      # noqa: E731  outer edge of the rail less 10; inside the longitudinals
    XE, RE = BAY_XR - .0150 - (car_x(3.1) - 3.1), .0700                  # rear edge of the rails and the radius of their corners
    t = T_asm("engine_tins", "Engine cover plates", e, {"Colour": "black"}, (0, 0, 1))
    # 5 + 8 left, 7 + 9 right
    for sd, s, nm, x0, xm, x1 in (("L", -1, "5", 2.6640, 2.8900, 2.9960), ("R", 1, "7", 2.7060, 2.9040, 3.0080)):
        a = T_asm(f"tin_side_{sd}", f"Side cover plate, {'left' if s < 0 else 'right'}", t, None, (0, s, 0))
        G = []
        for x in np.linspace(x0, xm, 18):                   # rail, then a sheet sloping down past the upper valve cover
            y = lip(x) + .0100
            G.append([(x, s * u, z) for u, z in ((y, .4600), (y, .4672), (y - .0020, .4685), (y - .0120, .4685), (y - .0140, .4660), (y - .0150, .4595), (.4030, .4530), (.4008, .4515), (.4000, .4470))])
        sheet(f"tin{nm}", G, .0010, "black_paint", a, up=(0, 0, 1))
        for k, f in enumerate((.10, .50, .90)):             # three lugs on the inner edge
            x = x0 + f * (xm - x0)
            T.pl(f"tin{nm}_lug{k}", [(-.0110, .4006), (-.0060, .3890), (.0060, .3890), (.0110, .4006)], (x, 0, .4470), (1, 0, 0), (0, s, 0), 0, .0010, holes=[(0, .3945, .0034)], n=(0, 0, 1), mat="black_paint", asm=a, bevel=0)
            T.bolt(f"tin{nm}_screw{k}", (x, s * .3945, .4482), (0, 0, 1), .010, a, h=.0045, washer=.0054, shank=.0030, L=.0100, wt=.0010)
        n8 = 8 if s < 0 else 9
        b = T_asm(f"tin_corner_{sd}", f"Corner cover plate, {'left' if s < 0 else 'right'}", t, None, (0, s, 0))
        G = []
        for x in np.linspace(xm + .0010, x1, 14):
            y = lip(x) + .0100
            u1 = float(np.interp(x, (2.9040, 2.9100, 2.9140), (.3995, .3990, .3765))) if s > 0 else float(np.interp(x, (2.8900, 2.8950, 2.9050), (.3995, .3930, .3835)))      # past valve cover and chain housing
            G.append([(x, s * u, z) for u, z in ((y, .4600), (y, .4672), (y - .0020, .4685), (y - .0060, .4685), (y - .0080, .4660), (y - .0090, .4595), (u1 + .0006, .4590), (u1, .4540))])
        ob = sheet(f"tin{n8}", G, .0010, "black_paint", b, up=(0, 0, 1))
        c = TIN8 if s < 0 else TIN9                         # 9: hole for the heater hose 13, 8: a hollow for the hose 10
        T.safe_cut(ob, [lib.cyl(f"cut_tin{n8}", (c[0], c[1], .4300), (c[0], c[1], .4900), .0312, seg=48)])
        for k, x in enumerate((x1 - .0270, x1 - .0140)):
            u = lip(x) - .0080 if k else .3930
            T.bolt(f"tin{n8}_screw{k}", (x, s * u, .4612), (0, 0, 1), .010, b, h=.0045, washer=.0054, shank=.0030, L=.0100, wt=.0010)
    lib.lathe("tin5_cap", [(0, 0), (.0102, 0), (.0102, .0018), (.0080, .0034), (0, .0040)], origin=(2.7600, -(lip(2.76) + .0030), .4696), axis=(0, 0, 1), seg=26, mat="plastic_black", asm=lib.ASSEMBLIES[-1])
    # 3, 4 front: rails that rise in an arch over the bell, with upright plates towards the gearbox [S; F: engine from the flywheel side]
    ry, rx = [y for x, y in FRONT_RAIL], [x for x, y in FRONT_RAIL]
    top = lambda y: float(np.interp(abs(y), *zip(*FRONT_RAIL_Z)))                                           # noqa: E731
    PR = ((0, -.0085), (0, -.0013), (-.0020, 0), (-.0130, 0), (-.0150, -.0025), (-.0150, -.0085), (-.0170, -.0095))
    under = lambda x, y: top(y) + float(np.interp(-(x - float(np.interp(abs(y), ry, rx))), (-.0400, -.0170, -.0150, -.0148, -.0130, -.0020, 0), (-.0095, -.0095, -.0085, -.0025, 0, 0, -.0013))) - .0004      # noqa: E731
    RB = .1665                                              # clear of the bell and its ears
    for sd, s, nm in (("L", -1, "3"), ("R", 1, "4")):
        a = T_asm(f"tin_front_{sd}", f"Front cover plate, {'left' if s < 0 else 'right'}", t, None, (-1, 0, 0))
        arc = [(x, y) for x, y in FRONT_RAIL[::-1]]
        if s > 0:                                           # its rail runs on along the right side up to cover plate 7 and laps over the left one in the middle
            arc = [(2.7050, lip(2.7050) + .0100), (2.6850, lip(2.6850) + .0100)] + arc + [(2.4280, -.0140)]
        P = resample(np.array(T.smooth_path([(*p, 0) for p in arc], 6))[:, :2], 60)
        tt = np.gradient(P, axis=0)
        tt /= np.linalg.norm(tt, axis=1, keepdims=True)
        n = np.stack([tt[:, 1], -tt[:, 0]], 1)
        n = -n if n[-1][0] > 0 else n
        n[0] = n[1]
        xp = 2.4600 if s < 0 else 2.4586                    # the plates: 3 close to the head, 4 in front of the oil cooler
        G = []
        for p, q in zip(P, n):
            w = max(.0240, (xp + .0012 - p[0]) / max(.3, -q[0])) if p[1] < .3700 else .0240
            zt = top(p[1]) + (.0014 if s > 0 and p[1] < .0140 else 0)
            G.append([(p[0] + q[0] * d, s * (p[1] + q[1] * d), zt + z) for d, z in PR + ((-w, -.0095),)])
        sheet(f"tin{nm}_rail", G, .0010, "black_paint", a, up=(0, 0, 1))
        rb = lambda t: RB + (.0095 * max(0.0, math.cos((t - math.radians(35)) / math.radians(17) * math.pi / 2)) if s > 0 and abs(t - math.radians(35)) < math.radians(17) else 0)      # noqa: E731  room for the starter pinion's boss
        ring = [(rb(t) * math.cos(t), ZC + rb(t) * math.sin(t)) for y in np.linspace(.0160, .1630 if s < 0 else math.sqrt(RB ** 2 - (.5020 - ZC) ** 2), 26) for t in (math.acos(y / RB),)]
        ye = .3920 if s < 0 else .3520
        up_ = [(y, under(xp, y)) for y in np.linspace(ye, .0160, 40)]
        if s < 0:                                           # 3: plate with a raised outline, crossed ribs and a dished round field
            out = ring + [(.1640, .4000), (.1720, .3850), (.3680, .3700), (.3860, .3820)] + up_
            hol = [(.3490, .4110, .0190), (.1520, .5480, .0034), (.2500, .4600, .0034), (.1667, .5215, .0085)]      # the last: throttle rod 702-10/16
        else:                                               # 4: shallow plate over the cooler's edge
            out = ring + [(ring[-1][0] + .0010, .5020), (ye, .5020)] + up_
            hol = [(.1520, .5480, .0034), (.2430, .5087, .0034), (.2760, .5087, .0034)]
        T.pl(f"tin{nm}_panel", out, (xp, 0, 0), (0, s, 0), (0, 0, 1), 0, .0010, holes=hol, n=(1, 0, 0), mat="black_paint", asm=a, bevel=0)
        E = lambda y, z: (xp, s * y, z)                                                                     # noqa: E731
        if s < 0:
            lib.lathe("tin3_rodseal", [(.0044, -.0010), (.0118, -.0010), (.0118, .0000), (.0080, .0002), (.0080, .0008), (.0118, .0010), (.0118, .0022), (.0044, .0022)], origin=E(.1667, .5215), axis=(1, 0, 0), seg=36, closed=True, mat="rubber", asm=a)
            field = [(.1900, .4000), (.3560, .3850), (.3740, .3950), (.3800, .4900), (.3000, .5250), (.2000, .5480), (.1850, .5300), (.1850, .4100)]
            path = resample(np.array([*field, field[0]]), 90)
            T.spine("tin3_bead", [(E(y, z), .0024, .0011) for y, z in path], up=(-1, 0, 0), k=10, mat="black_paint", asm=a)
            for q in (-1, 1):
                T.spine(f"tin3_rib{q}", [(E(.2650 + u * .8, .4620 + u * .6 * q), w, h) for u, w, h in ((-.0520, .0020, .0008), (0, .0045, .0022), (.0520, .0020, .0008))], up=(-1, 0, 0), k=16, mat="black_paint", asm=a)
            T.pl("tin3_dish", lib.circle2d(0, 0, .0205, 48), E(.3490, .4110), (0, s, 0), (0, 0, 1), .0040, .0050, holes=[(-.0085, .0125, .0030), (.0085, .0125, .0030)], n=(-1, 0, 0), mat="black_paint", asm=a, bevel=0)      # pressed out over the plug of the cam housing
            lib.lathe("tin3_dishwall", [(.0236, -.0002), (.0236, .0010), (.0212, .0050), (.0202, .0050), (.0202, .0040), (.0222, .0006), (.0190, .0002), (.0190, -.0002)], origin=E(.3490, .4110), axis=(-1, 0, 0), seg=48, closed=True, mat="black_paint", asm=a)
            G = []                                          # the outer leg behind the rail, down to the cam housing
            for y in np.linspace(ye - .0010, .4470, 16):
                x = float(np.interp(y, (.3910, .4100, .4280, .4470), (xp + .0010, 2.4840, 2.4990, 2.5190)))
                zb = float(np.interp(y, (.3910, .4300, .4470), (.4380, .4380, .4620)))
                zu = top(y) - .0099
                G.append([(x, s * y, zb + (max(zu, zb + .0010) - zb) * f) for f in np.linspace(0, 1, 7)])
            lg = sheet("tin3_leg", G, .0010, "black_paint", a, up=(1, 0, 0))
            h = Vector((2.4880, s * .4150, .4460))
            d = Vector((-.62, -.60, 0)).normalized()
            T.safe_cut(lg, [lib.cyl("cut_leg3", h - d * .0140, h + d * .0140, .0033, seg=18)], keep=.3)
            T.bolt("tin3_screw9", h + d * .0008, d, .010, a, h=.0045, washer=.0062, shank=.0030, L=.0080, wt=.0010)
            sc = [(.1520, .5480), (.2500, .4600), (.3620, .3780)]
        else:                                               # the outer leg behind the rail with a quarter round cut out of it
            G, cx = [], .3520
            for y in [*np.linspace(ye - .0010, .3915, 16), .3930, *np.linspace(.3960, .4470, 12)]:
                x = float(np.interp(y, (.3510, .3700, .3920, .4100, .4280, .4470), (xp, 2.4720, 2.4880, 2.4980, 2.5110, 2.5290)))
                zb = .4620 + math.sqrt(max(0.0, .0400 ** 2 - (y - cx) ** 2)) if y < .3920 else float(np.interp(y, (.3930, .4280, .4470), (.4400, .4400, .4640)))
                zu = top(y) - .0099
                G.append([(x, s * y, zb + (max(zu, zb + .0010) - zb) * f) for f in np.linspace(0, 1, 7)])
            lg = sheet("tin4_leg", G, .0010, "black_paint", a, up=(1, 0, 0))
            T.spine("tin4_bead", [((float(np.interp(cx + .0430 * math.sin(t), (.3510, .3700, .3920, .4100), (xp, 2.4720, 2.4880, 2.4980))), s * (cx + .0430 * math.sin(t)), .4620 + .0430 * math.cos(t)), .0018, .0011) for t in np.linspace(.35, 1.62, 16)], up=(-1, 0, 0), k=10, mat="black_paint", asm=a)
            h = Vector((2.4990, s * .4110, .4520))
            d = Vector((-.62, .60, 0)).normalized()
            T.safe_cut(lg, [lib.cyl(f"cut_leg{k}", h + Vector((0, 0, dz)) - d * .0140, h + Vector((0, 0, dz)) + d * .0140, .0033, seg=18) for k, dz in enumerate((0, .0210))], keep=.3)
            T.bolt("tin4_screw9", h + d * .0008, d, .010, a, h=.0045, washer=.0062, shank=.0030, L=.0080, wt=.0010)
            sc = [(.1520, .5480), (.2430, .5087), (.2760, .5087)]
        for k, (u, z) in enumerate(sc):
            T.bolt(f"tin{nm}_screw{k}", (xp - .0001, s * u, z), (-1, 0, 0), .010, a, h=.0045, washer=.0062, shank=.0030, L=.0036 if (str(nm), k) == ("3", 2) else .0080, wt=.0010)
    # 10 rear, across the car behind the pulley, its ends turned forward round the corners
    a = T_asm("tin_rear", "Rear cover plate", t, None, (1, 0, 0))
    XE, e10 = XE - .0014, .0086                             # clear of the seal's foot and of the lip of the bay
    yc = lip(XE - RE) + e10 - RE
    def half(s, x0, inner):                                 # outer edge and the inner edge that goes with it, from the front end to the middle
        o = [(x, lip(x) + e10) for x in np.linspace(x0, XE - RE, 6)[:-1]] + [(XE - RE + RE * math.sin(q), yc + RE * math.cos(q)) for q in np.radians(np.linspace(0, 90, 13))]
        o += [(XE, v) for v in (.3000, .2080, .2000, .1500, .1340, .0600, 0)]
        n = len(o)
        q = np.array(inner, float)
        k = np.interp(np.arange(n), (0, 5, 11, 17, 18, 19, 20, 21, 22, 23, 24), np.arange(len(q)))
        return [(x, s * y) for x, y in o], [(float(np.interp(v, np.arange(len(q)), q[:, 0])), s * float(np.interp(v, np.arange(len(q)), q[:, 1]))) for v in k]
    oL, iL = half(-1, 2.9970, [(2.9970, .3850), (2.9870, .3830), (2.9760, .3780), (2.9750, .3500), (2.9750, .3000), (2.9750, .2080), (3.0000, .1970), (3.0000, .1500), (3.0400, .1340), (3.0400, .0600), (3.0400, 0)])
    oR, iR = half(1, 3.0090, [(3.0090, .3800), (3.0200, .3800), (3.0285, .3780), (3.0285, .3500), (3.0285, .3000), (3.0285, .2080), (3.0285, .2000), (3.0285, .1500), (3.0400, .1340), (3.0400, .0600), (3.0400, 0)])
    O_, I_ = np.array(oL + oR[-2::-1]), np.array(iL + iR[-2::-1])
    G = []
    dd = np.gradient(O_, axis=0)
    for (x, y), (u, v), q in zip(O_, I_, dd):
        n = np.array((q[1], -q[0])) / np.hypot(*q)
        n = n if n @ (np.array((3.0000, 0)) - (x, y)) > 0 else -n
        sec = [(x + n[0] * w, y + n[1] * w, z) for w, z in ((0, .4560), (0, .4672), (.0020, .4685), (.0120, .4685), (.0140, .4660), (.0150, .4595))]
        G.append(sec + [(u, v, .4590), (u + (x - u) * .004, v + (y - v) * .004, .4530)])
    sheet("tin10", G, .0010, "black_paint", a, up=(0, 0, 1))
    # the flat tab standing on its inner edge on the left [S]
    T.pl("tin10_tab", [(-.3150, .4560), (-.2090, .4560), (-.2170, .4800), (-.2600, .4860), (-.3000, .4800)], (2.9752, 0, 0), (0, 1, 0), (0, 0, 1), 0, .0010, n=(1, 0, 0), mat="black_paint", asm=a, bevel=0)
    for k, y in enumerate((-.3300, -.1750, .1750, .3300)):
        T.bolt(f"tin10_screw{k}", (3.0600 if y > 0 else 3.0100, y, .4612), (0, 0, 1), .010, a, h=.0045, washer=.0062, shank=.0030, L=.0100, wt=.0010)


def baffles(e):
    """105-10/14, 15, 16 baffle plates under the cylinders with the springs 17; 18 corrugated plates between the exhaust ports."""
    for sd, s in (("L", -1), ("R", 1)):
        a = T_asm(f"air_baffles_{sd}", f"Air baffles, {'left' if s < 0 else 'right'} bank", e, {"Material": "sheet aluminium"}, (0, 0, -1))
        X = CYL_X[sd]
        mids = [(X[0] + X[1]) / 2, (X[1] + X[2]) / 2]
        R = .0668                                       # outside the head studs
        def curl(c, side, a0, a1, n=12):                                                                  # noqa: E306
            return [(c + side * R * math.sin(math.radians(t)), ZC - R * math.cos(math.radians(t))) for t in np.linspace(a0, a1, n)]
        for k, xm in enumerate(mids):                       # W-shaped plates between two cylinders
            hi, lo = X[k], X[k + 1]
            prof = curl(hi, -1, 14, 57) + [(xm + .0012, ZC - .0180)] + [(xm + .0012, ZC + .0500)]
            prof2 = [(xm - .0012, ZC + .0500), (xm - .0012, ZC - .0180)] + curl(lo, 1, 57, 14)
            line = resample(prof, 14).tolist() + resample(prof2, 14).tolist()
            q = sheet(f"baffle14_{sd}{k}", [[(x, s * u, z) for x, z in line] for u in np.linspace(.1360, .1960, 7)], .0007, "cyl_alu", a)
            T.safe_cut(q, [lib.box(f"cut_b14{sd}{k}", xm - .01, xm + .01, *sorted((s * .1600, s * .1690)), ZC + .0330, ZC + .0420)])
        ends = ((X[0], 1, "15" if s < 0 else "16"), (X[2], -1, "16" if s < 0 else "15"))
        for c, side, nm in ends:
            line = [(min(x, X_CHEST[sd][0] - .0048), z) for x, z in resample(curl(c, side, 14, 86) + [(c + side * R, ZC + .0520)], 24).tolist()]      # in front of the chain housing's flange
            q = sheet(f"baffle{nm}_{sd}{side}", [[(x, s * u, z) for x, z in line] for u in np.linspace(.1360 if side > 0 else .1560, .1960, 7)], .0007, "cyl_alu", a)
            T.safe_cut(q, [lib.box(f"cut_b{nm}{sd}{side}", c + side * R - .01, c + side * R + .01, *sorted((s * .1640, s * .1730)), ZC + .0350, ZC + .0440)])
        for k, c in enumerate(X):
            q = R * math.sin(math.radians(14)) + .0040
            z = ZC - R * math.cos(math.radians(14)) - .0016
            T.spine(f"baffle_spring_{sd}{k}", [((c - q - .008, s * .160, z + .0040), .0040, .0005), ((c - q, s * .160, z), .0040, .0005), ((c, s * .160, z - .0040), .0040, .0005), ((c + q, s * .160, z), .0040, .0005), ((c + q + .008, s * .160, z + .0040), .0040, .0005)], up=(0, 0, 1), k=12, mat="steel", asm=a)
        b = T_asm(f"cover_strip_{sd}", f"Cover plate, {'left' if s < 0 else 'right'} heads", e, {"Material": "sheet aluminium"}, (0, 0, -1))
        x0, x1 = X[2] - .0590, X[0] + .0590
        xs = np.linspace(x0, x1, 73)
        zz = [ZC - .0868 + .0074 * (1 - math.cos(2 * math.pi * (x - X[0]) / .118)) / 2 + .0040 * math.exp(-(min(abs(x - c) for c in X) / .034) ** 6) for x in xs]          # over the exhaust flanges
        sheet(f"strip18_{sd}", [[(x, s * u, z) for x, z in zip(xs, zz)] for u in np.linspace(.2030, .2140, 4)], .0008, "cyl_alu", b)
        for k, xm in enumerate(mids):
            lib.box(f"strip18_t{sd}{k}", xm - .0120, xm + .0120, *sorted((s * .2150, s * .2700)), ZC - .0910, ZC - .0902, mat="cyl_alu", asm=b)


# --------------------------------------------------------------------------------------------------- engine mount
def mount(e):
    """109-00: 1 bracket on the crankcase, 4 cross member, 6 rubber mounts, 10 seats, 11 bolts."""
    zc = .5180                                              # middle of the oval window, between the two pulleys [S]
    a = T_asm("engine_bracket", "Engine bracket", e, {"Bolts": "8 x M10"}, (1, 0, 0))
    X1 = 3.0300                                             # upper part stands behind the pulley, the lower one touches the case; the step between them is an arc round the pulley [S]
    x2 = X_CASE_R + .0032
    win = [(u, zc + w) for u, w in lib.rect2d(-.0520, .0520, -.0265, .0265, .026)]
    RA = .0645                                              # room for the belt of the compressor [E, figure +-4 mm]
    q0 = math.asin((ZC - .4340) / RA)                       # the step stays at its measured height
    arc = lambda r: [(r * math.cos(t), ZC + r * math.sin(t)) for t in np.linspace(math.pi + q0, 2 * math.pi - q0, 33)]      # noqa: E731
    T.pl("ebr_plate", [(.1135, .5720), (-.0950, .5720), (-.0950, .4340)] + arc(RA) + [(.0950, .4340), (.0950, .4600), (.1135, .4880)], (X1, 0, 0), (0, 1, 0), (0, 0, 1), 0, .0030, holes=[win, lib.circle2d(0, ZC, .0190, 28)] + [(u, zc + w, .0055) for u in (-.0785, .0785) for w in (-.0285, .0285)] + [(s * .0720, .4500, .0040) for s in (-1, 1)], n=(1, 0, 0), mat="black_paint", asm=a, bevel=.0003)
    collar = sheet("ebr_arc", [[(x, y, z) for y, z in arc(RA)] for x in np.linspace(x2 + .0010, X1 + .0010, 6)], .0028, "black_paint", a, up=(0, 0, 1))
    gap = [(r * math.cos(t), ZC + r * math.sin(t)) for r, k in ((.0500, 1), (.0720, -1)) for t in np.radians(np.linspace(-48, -5, 10))[::k]]
    T.safe_cut(collar, [T.pl("ebr_gap", gap, (3.0112, 0, 0), (0, 1, 0), (0, 0, 1), 0, .0174, n=(1, 0, 0))], keep=.5)       # way out for the belt of the compressor
    for s in (-1, 1):
        lib.box(f"ebr_step{s}", x2, X1 + .0010, *sorted((s * .0600, s * .0950)), .4312, .4340, mat="black_paint", asm=a, bevel=.0004)
    low = [(-.0950, .4330)] + arc(RA + .0002) + [(.0950, .4330), (.0950, .3950), (.0700, .2500), (-.0700, .2500), (-.0950, .3950)]
    T.pl("ebr_low", low, (x2, 0, 0), (0, 1, 0), (0, 0, 1), 0, .0030, holes=[(s * u, ZC + w, .0054) for s in (-1, 1) for u, w in MOUNT] + [(0, Z_INTER, .0368)], n=(1, 0, 0), mat="black_paint", asm=a, bevel=.0003)
    for s in (-1, 1):                                       # flanged edges of the upper part and of the taper
        O = Vector((0, s * (.0950 if s < 0 else .1135), 0))
        zl = .4312 if s < 0 else .4860
        T.pl(f"ebr_side{s}", [(X1 + .0030, .5720), (X1 + .0030, zl), (X1 - .0190, zl), (X1 - .0190, .5720)], O, (1, 0, 0), (0, 0, 1), -.0030 if s > 0 else 0, 0 if s > 0 else .0030, n=(0, 1, 0), mat="black_paint", asm=a, bevel=.0003)
        A, B = Vector((x2, s * .0950, .3950)), Vector((x2, s * .0760, .2720))
        d = (B - A).normalized()
        T.pl(f"ebr_rim{s}", [(0, 0), ((B - A).length, 0), ((B - A).length, .0140), (0, .0200)], A, d, (1, 0, 0), -.0014, .0014, mat="black_paint", asm=a, bevel=.0003)
        T.pl(f"ebr_rimu{s}", [(.4330, 0), (.3945, 0), (.3945, .0200), (.4330, .0400)] if s < 0 else [(.4330, 0), (.3945, 0), (.3945, .0200), (.4060, .0225), (.4300, .0225), (.4330, .0400)], (x2, s * .0936, 0), (0, 0, 1), (1, 0, 0), -.0014, .0014, mat="black_paint", asm=a, bevel=.0003)
        if s < 0:
            T.pl("ebr_ear-1", [(0, 0), (.0330, .0030), (.0330, .0270), (0, .0330)], (x2 + .0060, -.0950, .4560), (0, -1, 0), (1, 0, 0), -.0030, 0, holes=[(.0190, .0150, .0034)], n=(0, 0, 1), mat="black_paint", asm=a)
        for k, (u, w) in enumerate(MOUNT):
            T.nut(f"ebr_nut{s}{k}", (x2 + .0030, s * u, ZC + w), (1, 0, 0), .017, a, h=.0080, bore=.0050, washer=.0092, stud=0)
    # right side of the version for the compressor [S 813-30/1]: wing with the two holes of the strut, shelf over the belt with a hook, tab under it
    xw = 3.0020
    wing = [(.1080, .4830), (.1080, .4440), (.0950, .4360), (.0936, .3960), (.0775, .2900), (.0850, .2905), (.1060, .2960), (.1105, .3100), (.1130, .3600), (.1290, .4020), (.1570, .4180), (.1640, .4360), (.1560, .4830)]
    T.pl("ebr_wing", wing, (xw, 0, 0), (0, 1, 0), (0, 0, 1), 0, .0030, holes=[(.1464, .4320, .0053), (.0916, .3100, .0053)], n=(1, 0, 0), r=.004, mat="black_paint", asm=a, bevel=.0003)
    path = [(.1121, .4865), (.1165, .4820), (.1250, .4815), (.1560, .4815)]
    sheet("ebr_shelf", [[(x, y, z) for y, z in resample(np.array(T.smooth_path([(0, *q) for q in path], 6))[:, 1:], 26)] for x in np.linspace(xw, X1 - .0010, 5)], .0028, "black_paint", a, up=(0, 0, 1))
    hook = [(.1525, .4815)] + [(.1400 + .0125 * math.cos(t), .4950 + .0125 * math.sin(t)) for t in np.radians(np.linspace(0, 215, 22))]
    sheet("ebr_hook", [[(x, y, z) for y, z in hook] for x in np.linspace(xw, xw + .0085, 4)], .0026, "black_paint", a, up=(0, 1, 0))
    T.pl("ebr_ear1", [(3.0045, .0960), (3.0115, .0960), (3.0115, .1260), (3.0070, .1310), (3.0045, .1310)], (0, 0, .4250), (1, 0, 0), (0, 1, 0), -.0030, 0, n=(0, 0, 1), r=.001, mat="black_paint", asm=a, bevel=.0002)
    # 4 cross member
    c = T_asm("engine_crossmember", "Engine cross member", e, None, (1, 0, 0))
    xm, ye, zt = to_engine(P_ENGINE_MOUNT)       # the body's point seen from the engine frame
    ztu = (zt - .0880, zt - .0240)
    X2 = X1 + .0032
    cen = [(-.0980, zc - .0440), (.0980, zc - .0440), (.0980, zc + .0460), (-.0980, zc + .0460)]
    T.pl("ecm_mid", cen, (X2, 0, 0), (0, 1, 0), (0, 0, 1), 0, .0040, holes=[win] + [(u, zc + w, .0055) for u in (-.0785, .0785) for w in (-.0285, .0285)], n=(1, 0, 0), mat="black_paint", asm=c, bevel=.0005)
    zb, zt_ = lambda y: float(np.interp(y, (.0975, ye), (zc - .0440, ztu[0] + .0040))), lambda y: float(np.interp(y, (.0975, ye), (zc + .0460, ztu[1] - .0040)))
    for s in (-1, 1):
        path = [(X2 + .0040, .0970), (X2 - .0010 + (.0035 if s > 0 else .0010), .2300), (xm + .0175, .3600), (xm + .0170, .3700)]
        sheet(f"ecm_arm{s}", [[(x, s * y, z) for z in np.linspace(zb(y), zt_(y), 5)] for x, y in resample(np.array(path), 28)], .0040, "black_paint", c, up=(-1, 0, 0))
        lib.ring(f"ecm_tube{s}", (xm, s * ye, ztu[0]), (xm, s * ye, ztu[1]), .0150, .0064, seg=36, mat="black_paint", asm=c)
    for k, (u, w) in enumerate([(u, w) for u in (-.0785, .0785) for w in (-.0285, .0285)]):
        T.bolt(f"ecm_bolt{k}", (X2 + .0040, u, zc + w), (1, 0, 0), .017, c, h=.0070, shank=.0050, L=.0220)
        T.nut(f"ecm_nut{k}", (X1, u, zc + w), (-1, 0, 0), .017, c, h=.0080, bore=.0050, washer=.0092)
    # 6 rubber mounts with 7, 8, 9; 10 seats; 11 bolts with the thread in the tube's plate
    for s, sd in ((-1, "L"), (1, "R")):
        m = T_asm(f"engine_mount_{sd}", f"Engine mount, {'left' if s < 0 else 'right'}", e, {"Bolt": "M12 x 95"}, (0, 0, 1))
        P = Vector((xm, s * ye, 0))
        O = (xm, s * ye, zt)
        fl = lib.fillet2d([(-.0575, -.0140), (-.0250, -.0425), (.0250, -.0425), (.0575, -.0140), (.0575, .0140), (.0250, .0425), (-.0250, .0425), (-.0575, .0140)], .010)
        T.pl(f"emt_flange_{sd}", fl, O, (1, 0, 0), (0, 1, 0), -.0040, -.0010, holes=[(-.0450, 0, .0045), (.0450, 0, .0045), (0, 0, .0270)], mat="zinc_yellow", asm=m)
        lib.lathe(f"emt_rubber_{sd}", [(.0120, -.0210), (.0225, -.0210), (.0290, -.0100), (.0300, -.0041), (.0330, -.0039), (.0330, -.0010), (.0310, .0010), (.0270, .0130), (.0215, .0210), (.0120, .0210)], origin=O, axis=(0, 0, 1), seg=52, closed=True, mat="rubber", asm=m)
        lib.ring(f"emt_core_{sd}", (xm, s * ye, zt - .0215), (xm, s * ye, zt + .0225), .0120, .0064, seg=32, mat="steel", asm=m)
        for z0, z1 in ((zt - .0238, zt - .0216), (zt + .0226, zt + .0248)):
            lib.lathe(f"emt_seat_{sd}{z0:.3f}", [(.0064, 0), (.0275, 0), (.0295, .0008), (.0295, .0022), (.0064, .0022)], origin=(xm, s * ye, z0), axis=(0, 0, 1), seg=44, closed=True, mat="zinc", asm=m)
        T.bolt(f"emt_bolt_{sd}", (xm, s * ye, zt + .0249), (0, 0, 1), .019, m, h=.0080, washer=.0120, shank=.0060, L=.0950)
        for q in (-1, 1):
            T.bolt(f"emt_fs_{sd}{q}", (xm + q * .0450, s * ye, zt - .0041), (0, 0, -1), .013, m, h=.0055, washer=.0080, shank=.0040, L=.0120)
            T.nut(f"emt_fn_{sd}{q}", (xm + q * .0450, s * ye, zt + .0030), (0, 0, 1), .013, m, h=.0065, bore=.0040, washer=.0080, stud=.004)
        for ob in m.parts:                                  # the flange lies on the level seat of the body, core and bolt lean with the engine, the rubber gives
            k0 = 1.0 if ob.name.startswith(("emt_flange", "emt_fs", "emt_fn")) else 0.0
            if not k0 and not ob.name.startswith("emt_rubber"):
                continue
            for vt in ob.data.vertices:
                p = vt.co - Vector(O)
                k = k0 or min(1.0, max(0.0, (math.hypot(p.x, p.y) - .0150) / .0140))
                vt.co = Vector(O) + p.lerp(Vector(turn(p, back=True)), k)


def build():
    e = root()
    housing(e)
    fan(e)
    alternator(e)
    shroud(e)
    hot_air(e)
    tins(e)
    baffles(e)
    mount(e)
