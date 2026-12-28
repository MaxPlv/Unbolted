"""Porsche 911 SC (1983, USA), engine 930/16: dry sump lubrication - pump, oil cooler on the case, tank with filter in the right rear wheel
housing, regulator, pipes along the sill and the cooling coil behind the right headlamp.

Catalogue sections 104-00 and 104-05, coil 13 of 104-05 (see the note at coil()). The pump and the cooler are written in the engine frame like
the other engine modules; everything that is fixed to the body is written in the car frame (asm.in_car) and stays there when the engine comes out.
Size bases: [P] published, [K] catalogue, [S] measured on the diagram, [F] photo, [E] estimate.
"""
import math

import bmesh
import numpy as np
from mathutils import Vector

from carkit import lib
from . import kit as T
from . import spec as C
from .engine_case import T_asm, root, PUMP_STUDS, PUMP_WAYS, Y_PUMP, COOL_STUDS, COOL_WAYS, Y_COOL
from .engine_intake import worm, lbox
from .spec import Z_CRANK as ZC, Z_INTER
from .wheels import text_mesh

ALU, PAINT = "case_alu", "black_paint"
NX, NY, NZ = Vector((1, 0, 0)), Vector((0, 1, 0)), Vector((0, 0, 1))


def body_asm(key, label, parent=None, info=None, out=None):
    """Assembly that belongs to the body: its coordinates are those of the car."""
    a = T_asm(key, label, parent, info, out)
    a.in_car = True
    return a


def printed(name, f, body, size, h, mat, asm):
    """Lettering laid on a surface: f(x, y, height) gives the point for the text's own axes."""
    V, F = text_mesh(body, size)
    bm = bmesh.new()
    vs = [bm.verts.new(f(x, y, h if z > 0 else -h)) for x, y, z in V]
    for q in F:
        try:
            bm.faces.new([vs[i] for i in q])
        except ValueError:
            pass
    return lib.obj_from_bm(name, bm, mat=mat, asm=asm, smooth=None)


def tab_washer(name, p, d, r, bore, asm, n=3, t=.0010, mat="zinc"):
    """104-00/4: washer with bent teeth."""
    u, v, w = T.basis(d, (0, 0, 1))
    pts = []
    for k in range(n):
        a = 2 * math.pi * k / n
        for q in np.linspace(a + .28, a + 2 * math.pi / n - .28, 7):
            pts.append((r * math.cos(q), r * math.sin(q)))
        b = a + 2 * math.pi / n
        pts += [(r * 1.38 * math.cos(b - .20), r * 1.38 * math.sin(b - .20)), (r * 1.38 * math.cos(b + .20), r * 1.38 * math.sin(b + .20))]
    return T.pl(name, pts, p, u, v, 0, t, holes=[(0, 0, bore)], n=w, mat=mat, asm=asm, bevel=.0002)


# --------------------------------------------------------------------------------------------------- 104-00/1-6 pump
def pump(e):
    """The pump hangs on three studs of the right half in the joint, its two ways open to the left; the suction pipe turns down into the strainer [F: two photographs of the opened engine]."""
    a = T_asm("oil_pump", "Oil pump", e, {"Stages": "Pressure and return"}, (0, -1, 0))
    zc, ys, zs = ZC - .1203, -.0120, ZC - .1235             # middle of the body; suction pipe
    B = lambda n, x0, x1, dy, dz, e_=.94: T.spine(n, [((x, 0, zc), (.0300 + dy) * k, (.0312 + dz) * k) for x, k in ((x0, e_), (x0 + .0025, 1), (x1 - .0025, 1), (x1, e_))], n=4.5, up=NZ, smooth_pts=0)      # noqa: E731
    P = [B("op_body", 2.4945, 2.6690, 0, 0),
         B("op_seam0", 2.5400, 2.5500, .0014, .0014), B("op_seam1", 2.5960, 2.6050, .0014, .0014), B("op_seam2", 2.6400, 2.6460, .0014, .0010),
         lib.box("op_pad", 2.4980, 2.5850, -Y_PUMP, -.0150, ZC - .1355, ZC - .0995),
         lib.box("op_foot", 2.5700, 2.5940, -.0250, .0200, zc - .0385, zc - .0200),
         lib.cyl("op_shaftboss", (2.6600, 0, Z_INTER), (2.6760, 0, Z_INTER), .0142, seg=30),
         lib.cyl("op_suction", (2.6600, ys, zs), (2.6800, ys, zs), .0138, seg=30)]
    P += [lib.box(f"op_lug{k}", x - .0085, x + .0085, -.0312, -.0200, z - .0065, z + .0065) for k, (x, z) in enumerate(((2.5450, zc + .0240), (2.6005, zc - .0240), (2.6430, zc + .0225)))]
    for k, (x, z) in enumerate(PUMP_STUDS):                 # three ears on the joint
        w = Vector((min(max(x, 2.5060), 2.6100), -.0080, ZC + (-.0935 if z > -.1 else -.1470)))
        P.append(lib.cyl(f"op_ear{k}", (x, -.0002, ZC + z), (x, -.0130, ZC + z), .0098, seg=26))
        P.append(T.spine(f"op_arm{k}", [((x, -.0068, ZC + z), .0090, .0064), (w, .0125, .0075)], up=NY, n=4))
    cut = [lib.cyl(f"cut_ops{k}", (x, -.0400, ZC + z), (x, .0100, ZC + z), .0044, seg=18) for k, (x, z) in enumerate(PUMP_STUDS)]
    cut += [lib.cyl(f"cut_opf{k}", (x, -.0130, ZC + z), (x, -.0400, ZC + z), .0099, seg=24) for k, (x, z) in enumerate(PUMP_STUDS)]
    cut += [lib.cyl(f"cut_opw{k}", (x, -.0500, ZC + z), (x, -.0140, ZC + z), .0080, seg=24) for k, (x, z) in enumerate(PUMP_WAYS)]
    cut += [lib.cyl(f"cut_opr{k}", (x, -.0500, ZC + z), (x, -Y_PUMP + .0014, ZC + z), .0106, seg=28) for k, (x, z) in enumerate(PUMP_WAYS)]
    cut += [lib.cyl("cut_op_bore", (2.6600, 0, Z_INTER), (2.6900, 0, Z_INTER), .0088, seg=30), lib.cyl("cut_op_suc", (2.6640, ys, zs), (2.6900, ys, zs), .0102, seg=30),
            lib.box("cut_op_face", 2.48, 2.70, -.0600, -Y_PUMP + .0002, .20, .36), lib.box("cut_op_seat", 2.49, 2.62, -.0001, .0200, ZC - .1760, ZC - .1540), lib.box("cut_op_seat2", 2.49, 2.53, -.0001, .0200, ZC - .0840, ZC - .0600)]
    T.cast("op_case", P, a, ALU, voxel=.0012, it=5, cut=cut)
    T.splined("op_splines", (2.6610, 0, Z_INTER), (2.6750, 0, Z_INTER), .0085, 18, a, mat="steel_dark", depth=.0008)
    for k, (x, z) in enumerate(((2.5450, zc + .0240), (2.6005, zc - .0240), (2.6430, zc + .0225))):        # screws holding the sections together
        T.bolt(f"op_bolt{k}", (x, -.0302, z), (0, -1, 0), .010, a, h=.0040, shank=.0030, L=.006)
    lib.tube("op_pipe", [(2.6650, ys, zs), (2.6900, ys, zs), (2.7180, 0, zs), (2.7180, 0, ZC - .1700)], .0100, seg=26, fillet=.0190, fillet_n=8, cap=False, mat="steel_brushed", asm=a)
    lib.ring("op_pipe_end", (2.7180, 0, ZC - .1680), (2.7180, 0, ZC - .1702), .0102, .0088, seg=26, mat="steel_brushed", asm=a)
    s = T_asm("oil_pump_seals", "Oil pump sealing rings", a, {"Quantity": "2"}, (0, -1, 0))                  # 3
    for k, (x, z) in enumerate(PUMP_WAYS):
        lib.ring(f"op_seal{k}", (x, -Y_PUMP, ZC + z), (x, -Y_PUMP + .0014, ZC + z), .0103, .0082, seg=30, mat="seal_red", asm=s)
    n = T_asm("oil_pump_nuts", "Oil pump nuts and tab washers", a, {"Size": "M 8"}, (0, -1, 0))              # 4, 5
    for k, (x, z) in enumerate(PUMP_STUDS):
        tab_washer(f"op_tab{k}", (x, -.0130, ZC + z), (0, -1, 0), .0082, .0042, n)
        T.nut(f"op_nut{k}", (x, -.0140, ZC + z), (0, -1, 0), .013, n, h=.0062, bore=.0041)
    # 6: splined into the pump in front, a sleeve over the splines of the intermediate shaft behind
    w = T_asm("oil_pump_shaft", "Oil pump connecting shaft", e, {"Drive": "From the intermediate shaft"}, (0, -1, 0))
    X = lambda x: (x, 0, Z_INTER)                                                                         # noqa: E731
    lib.lathe("ops_body", [(0, 0), (.0078, 0), (.0092, .0012), (.0092, .0700), (.0102, .0715), (.0102, .1025), (.0092, .1035), (.0079, .1035), (.0079, .0865), (0, .0865)], origin=X(2.6780), axis=(1, 0, 0), seg=36, mat="steel_brushed", asm=w)
    T.splined("ops_front", X(2.6620), X(2.6782), .0082, 18, w, mat="steel_brushed", depth=.0007)


# --------------------------------------------------------------------------------------------------- 104-00/8 cooler
def cooler(e):
    """Oil cooler on the right half of the case. The air falls through it from the guide 105-05/3: upright flat tubes with folded fins between them,
    closed sheets in front and behind [F: Rose Passion P14849 from four sides, 287 from below]."""
    a = T_asm("oil_cooler", "Engine oil cooler", e, {"Cooling": "Fan air"}, (0, 1, .15))
    y0 = Y_COOL + .0004
    y1 = y0 + .0080                                         # flange
    y2 = .1905                                              # header, from here on the flat tubes
    YE, ZB, ZT, ZTT = .3480, .3060, .5000, .5310            # outer end, underside, top of the fins, top of the front sheet
    XF, XR = 2.4622, 2.5168                                 # depth limited by the end of the camshaft housing
    xp, zp = COOL_WAYS[2]
    q = [math.radians(t) for t in np.linspace(192, 348, 15)]
    out = [(2.4655, ZTT), (2.4620, .5295), (2.4605, .5260), (2.4605, .2915), (2.4625, .2866), (2.4675, .2845)] + [(xp + .0170 * math.cos(t), zp + .0170 * math.sin(t)) for t in q]
    out += [(2.5205, .2845), (2.5255, .2866), (2.5275, .2915), (2.5275, .5260), (2.5260, .5295), (2.5225, ZTT)]
    win = lib.rect2d(2.4655, XR - .0026, .3180, .4680, .002)
    T.pl("oc_flange", out, (0, y0, 0), NX, NZ, 0, .0080, holes=[lib.circle2d(x, z, .0044, 18) for x, z in COOL_STUDS] + [lib.circle2d(x, z, .0077 if k < 2 else .0125, 26) for k, (x, z) in enumerate(COOL_WAYS)] + [win], n=NY, mat=ALU, asm=a, bevel=.0008)
    hb = lib.box("oc_header", XF + .0014, XR - .0006, y1 - .0002, y2, .3130, .5050, mat=ALU, asm=a, bevel=.0016)
    T.safe_cut(hb, [lib.box("cut_oc_h", 2.4656, XR - .0027, y0, y0 + .0110, .3181, .4679)])
    for k, x in enumerate((2.4870, 2.5010)):                # two gussets between the upper nuts
        lib.prism(f"oc_gus{k}", [(y1 - .0003, .5045), (y1 - .0003, .5290), (y1 + .0008, .5290), (y2 - .0010, .5050), (y2 - .0010, .5045)], "YZ", x - .0011, x + .0011, mat=ALU, asm=a, bevel=.0003)
    # sheets in front and behind
    R = .0580
    corner = [(YE - R + R * math.sin(t), ZTT - R + R * math.cos(t)) for t in np.linspace(math.pi / 2, 0, 16)]
    lib.prism("oc_front", [(y2 - .0060, ZB), (YE, ZB)] + corner + [(.2000, ZTT), (.1960, .5290), (.1920, .5080), (y2 - .0060, .5060)], "YZ", XF, XF + .0014, mat=ALU, asm=a, bevel=.0004)
    lib.prism("oc_back", [(y2 - .0060, ZB), (YE, ZB), (YE, ZT), (y2 - .0060, ZT)], "YZ", XR - .0014, XR, mat=ALU, asm=a, bevel=.0004)
    for k in range(3):                                      # three beads
        z = .3920 + .0100 * k
        T.spine(f"oc_bead{k}", [((XR, .2080, z), .0014, .0004), ((XR, .2130, z), .0022, .0010), ((XR, .2560, z), .0022, .0010), ((XR, .2610, z), .0014, .0004)], up=(1, 0, 0), k=14, mat=ALU, asm=a)
    lib.prism("oc_rib", lib.rect2d(YE - .0230, YE - .0070, .3180, .4920, .0078, 8), "YZ", XR - .0002, XR + .0020, mat=ALU, asm=a, bevel=.0010)
    # tubes and fins
    n = 6
    th = .0022
    xa, xb = XF + .0014, XR - .0014
    g = (xb - xa - (n - 1) * th) / n
    bm = bmesh.new()
    for k in range(n):
        x = xa + k * (g + th)
        if k:
            lib.box(f"oc_tube{k}", x - th, x, y2 - .0010, YE - .0060, ZB + .0010, ZT - .0010, mat="cyl_alu", asm=a, bevel=.0005)
        A = []
        m = 68
        for i in range(m + 1):
            y = y2 + .0004 + (YE - .0085 - y2) * i / m
            u = x + .0002 if i % 2 else x + g - .0002
            A.append((bm.verts.new((u, y, ZB + .0022)), bm.verts.new((u, y, ZT - .0022))))
        for i in range(m):
            bm.faces.new((A[i][0], A[i][1], A[i + 1][1], A[i + 1][0]))
    lib.obj_from_bm("oc_fins", bm, mat="cyl_alu", asm=a, smooth=None)
    # outer end with its flat emboss, the rounded cover that spreads the air over the outer fins
    lib.box("oc_tank", XF + .0004, XR + .0004, YE - .0080, YE + .0010, ZB, ZT, mat=ALU, asm=a, bevel=.0020)
    lib.prism("oc_stamp", lib.rect2d(2.4850, 2.5030, .3700, .4060, .0020), "XZ", YE + .0008, YE + .0018, mat=ALU, asm=a, bevel=.0004)
    arc = [(YE + .0004, .4700)] + [(p + .0004, w + .0004) for p, w in corner] + [(.2780, ZTT + .0004)]
    inn = [(YE - .0010, .4700)] + [(YE - R + (R - .0014) * math.sin(t), ZTT - R + (R - .0014) * math.cos(t)) for t in np.linspace(math.pi / 2, 0, 16)] + [(.2780, ZTT - .0010)]
    lib.prism("oc_cover", arc + inn[::-1], "YZ", XF + .0002, XR + .0002, mat=ALU, asm=a, bevel=.0003)
    q0 = math.acos((.4960 - ZTT + R) / (R - .0014))                                            # where the sheet passes the lower edge of the side
    side = [(YE - R + (R - .0014) * math.sin(q0), .4960), *[(p, w) for p, w in inn[2:-1] if w > .4962], (.2780, ZTT - .0010), (.2780, .5080), (.2850, .5060), (.2930, .5010), (.2970, .4960)]
    lib.prism("oc_cover_side", side, "YZ", XR - .0002, XR + .0010, mat=ALU, asm=a, bevel=.0003)
    clip = lambda k, p: (lib.box(f"oc_clip{k}", p[0] - .0020, p[0] + .0022, p[1] - .0060, p[1] + .0060, p[2] - .0085, p[2] + .0024, mat="zinc", asm=a, bevel=.0004), lib.ring(f"oc_clipn{k}", (p[0] + .0020, p[1], p[2] - .0038), (p[0] + .0050, p[1], p[2] - .0038), .0040, .0026, seg=18, mat="zinc", asm=a))      # noqa: E731
    for k, (y, z) in enumerate(((.2430, ZTT), (.2860, ZTT))):      # spring nuts for the screws of cover plate 4
        clip(k, (XF + .0007, y, z))
    # return pipe with the beaded stub of hose 33, held in the eye of the outer end
    rp = .0148
    lib.lathe("oc_pipe", [(.0125, .0004), (rp, .0060), (rp, .1840), (.0140, .1860), (.0140, .1930), (.0152, .1950), (.0152, .1975), (.0140, .1995), (.0140, .2090), (.0120, .2090), (.0120, .0300), (.0090, .0004)],
              origin=(xp, y0, zp), axis=(0, 1, 0), seg=40, closed=True, mat=ALU, asm=a)
    lib.lathe("oc_collar", [(rp - .0002, 0), (.0168, 0), (.0168, .0070), (rp + .0008, .0100), (rp - .0002, .0100)], origin=(xp, y1 - .0002, zp), axis=(0, 1, 0), seg=40, closed=True, mat=ALU, asm=a)
    lib.ring("oc_eye", (xp, YE - .0080, zp), (xp, YE + .0008, zp), .0182, rp - .0002, seg=40, mat=ALU, asm=a)
    for q_ in (-1, 1):
        lib.prism(f"oc_web{q_}", [(xp + q_ * .0176, zp + .0020), (xp + q_ * .0110, zp + .0140), (xp + q_ * .0110, ZB + .0040), (xp + q_ * .0300, ZB + .0040)], "XZ", YE - .0070, YE, mat=ALU, asm=a, bevel=.0004)
    s = T_asm("oil_cooler_seals", "Oil cooler sealing rings", a, {"Quantity": "3"}, (0, -1, 0))              # 2, 3
    for k, (x, z) in enumerate(COOL_WAYS):
        r = .0078 if k < 2 else .0089
        lib.ring(f"oc_seal{k}", (x, Y_COOL - .0008, z), (x, y0 + .0002, z), r + .0026, r, seg=30, mat="seal_red", asm=s)
    n = T_asm("oil_cooler_nuts", "Oil cooler nuts", a, {"Size": "M 8", "Quantity": "4"}, (0, 1, 0))          # 5, 9
    for k, (x, z) in enumerate(COOL_STUDS):
        lib.ring(f"oc_spring{k}", (x, y1, z), (x, y1 + .0016, z), .0070, .0042, seg=24, mat="zinc", asm=n)
        T.nut(f"oc_nut{k}", (x, y1 + .0017, z), (0, 1, 0), .013, n, h=.0062, bore=.0041)


# --------------------------------------------------------------------------------------------------- 104-00/7-16 tank
RIM = [(2.484, .748), (2.600, .757), (2.700, .722), (2.800, .668), (2.880, .612), (2.905, .572), (2.905, .322), (2.880, .305), (2.700, .305), (2.688, .318), (2.680, .385), (2.650, .455), (2.582, .560)]
Y_RIM = .6460
CEN = np.array((2.7800, .5000))
NECK = Vector(C.OIL_CAP) - Vector(C.OIL_ROOT)
NECK_L, NECK = NECK.length, NECK.normalized()
_a1 = (NX - NECK * NX.dot(NECK)).normalized()
_a2 = NECK.cross(_a1)
STUB35_D = Vector((-.72, -.45, .50)).normalized()                                               # breather stub: an elbow out of the neck, its hose leaves inboard past the cap [F 256, 262]
STUB35 = Vector((2.6460, .5260, .7800)) + STUB35_D * .0300                                     # its mouth
STUB33 = Vector((2.8580, .5660, .3390))                                                        # suction hose to the engine
DRAIN = Vector((2.8000, .6090, .3050))                                                         # underside of the tank at the plug [F 287]
BOSS10 = Vector((2.6400, .5980, .4350))                                                        # return from the regulator


def sm(a, b, x):
    t = np.clip((np.asarray(x, float) - a) / (b - a), 0, 1)
    return t * t * (3 - 2 * t)


def y_inner(x, z):
    """Inner face of the tank: the lower part stands further out to the engine, the rear edge slopes away [S]."""
    u = sm(.452, .490, z)
    x = np.asarray(x, float)
    return .5530 + .0290 * u + .0230 * u * np.clip((x - 2.842) / .063, 0, 1) + .0480 * (1 - u) * sm(2.775, 2.880, x)      # lower part slopes away to the rear: stub and plug by photo 287


def tank(e):
    a = body_asm("oil_tank", "Oil tank", None, {"Oil": "13 litres in the system"}, (0, 1, -.6))
    P = np.array(lib.fillet2d(RIM, .020, 6))
    P = np.vstack([P, P[:1]])
    s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))]
    N = 220
    q = np.linspace(0, s[-1], N, endpoint=False)
    O = np.stack([np.interp(q, s, P[:, k]) for k in (0, 1)], 1)
    A, B = O, np.roll(O, -1, 0)

    def dist(p):
        ab = B - A
        t = np.clip(((p[:, None] - A) * ab).sum(2) / (ab * ab).sum(1), 0, 1)
        return np.linalg.norm(p[:, None] - (A + ab * t[..., None]), axis=2).min(1)

    def ring_at(d):                                         # points on the rays to the middle, d away from the outline
        lo, hi = np.zeros(N), np.full(N, .75)
        for _ in range(26):
            m = (lo + hi) / 2
            k = dist(O + (CEN - O) * m[:, None]) < d
            lo, hi = np.where(k, m, lo), np.where(k, hi, m)
        return O + (CEN - O) * lo[:, None]
    R = .0170
    prof = [(.0088, .05, 0), (.0096, .35, 0), (.0108, .70, 0), (.0120, 1.0, 0)] + [(.0120 + R * (1 - math.cos(t)), 1.0, math.sin(t)) for t in np.radians((18, 36, 54, 72, 90))]
    rings = [(ring_at(d), w, c) for d, w, c in prof]
    last = rings[-1][0]
    for f in np.linspace(.95, .05, 19):
        rings.append((CEN + (last - CEN) * f, 1.0, 1.0))
    face = {-1: y_inner, 1: lambda x, z: np.full(len(x), .6770)}

    def shell(name, t):
        bm = bmesh.new()
        mk = lambda p, y: [bm.verts.new((float(u), float(yy), float(v))) for (u, v), yy in zip(p, np.broadcast_to(y, len(p)))]      # noqa: E731
        lip = ring_at(.0075)
        for side in (-1, 1):
            loops = [mk(O, Y_RIM + side * .0013), mk(lip, Y_RIM + side * .0013)] if not t else [mk(rings[0][0], Y_RIM)]
            for p, w, c in rings:
                pp = CEN + (p - CEN) * (1 - 2 * t)
                D = np.abs(face[side](p[:, 0], p[:, 1]) - Y_RIM) - t
                loops.append(mk(pp, Y_RIM + side * ((D - R) * w + R * c)))
            for L0, L1 in zip(loops, loops[1:]):
                for i in range(N):
                    j = (i + 1) % N
                    bm.faces.new((L0[i], L0[j], L1[j], L1[i]))
            c = bm.verts.new((CEN[0], float(Y_RIM + side * (np.abs(face[side](CEN[:1], CEN[1:]) - Y_RIM)[0] - t)), CEN[1]))
            for i in range(N):
                bm.faces.new((loops[-1][i], loops[-1][(i + 1) % N], c))
            if side < 0:
                first = loops[0]
        if not t:
            for i in range(N):
                j = (i + 1) % N
                bm.faces.new((first[i], first[j], loops[0][j], loops[0][i]))
        return bm
    ob = lib.obj_from_bm("ot_shell", shell("ot", 0), mat=PAINT, asm=a, smooth=32)
    inner = lib.obj_from_bm("cut_ot_in", shell("in", .0016), smooth=None)
    root_ = Vector(C.OIL_ROOT)
    fx, fz = C.OIL_FILTER
    gx, gz = 2.6000, .6900
    u_, v_, _ = T.basis(NECK, NY)                           # mouth of the filler neck: an oblique cylinder that ends just behind the inner face
    ring_ = [root_ + (u_ * math.cos(q) + v_ * math.sin(q)) * .0243 for q in np.linspace(0, 2 * math.pi, 48, endpoint=False)]
    mouth = lib.loft("cut_ot_neck", [[tuple(p + NECK * .0100) for p in ring_], [tuple(p + NECK * ((.5880 - p.y) / NECK.y)) for p in ring_]], cap=True)
    # one operation: a second one would turn the inner skin of the hollow body inside out
    T.safe_cut(ob, [inner, mouth, lib.cyl("cut_ot_fil", (fx, .5700, fz), (fx, .6050, fz), .0452, seg=48),
                    lib.cyl("cut_ot_stub", (C.OIL_STUB[0], .5700, C.OIL_STUB[1]), (C.OIL_STUB[0], .6050, C.OIL_STUB[1]), .0110, seg=28),
                    lib.cyl("cut_ot_33", (STUB33.x, .5600, STUB33.z), (STUB33.x, .6250, STUB33.z), .0122, seg=28),
                    lib.cyl("cut_ot_10", (2.6500, BOSS10.y, BOSS10.z), (2.7100, BOSS10.y, BOSS10.z), .0100, seg=28),
                    lib.cyl("cut_ot_g", (gx, .6600, gz), (gx, .6900, gz), .0215, seg=40)], keep=.02)
    # filler neck with its bayonet collar
    p1 = root_ + NECK * (NECK_L - .0060)
    nk = lib.ring("ot_neck", root_ - NECK * .0800, p1 - NECK * .0020, .0257, .0243, seg=52, mat=PAINT, asm=a)
    T.safe_cut(nk, [lib.box("cut_nk", 2.48, 2.68, .5870, .6900, .52, .74)], keep=.2)      # its foot follows the wall of the tank
    lib.lathe("ot_collar", [(.0243, 0), (.0275, 0), (.0275, .0045), (.0300, .0055), (.0300, .0090), (.0280, .0100), (.0280, .0165), (.0258, .0180), (.0243, .0180)], origin=p1 - NECK * .0180, axis=NECK, seg=52, closed=True, mat=PAINT, asm=a)
    # 35: stub of the breather hose, an elbow out of the neck
    q0 = root_ + NECK * .0560
    q1 = STUB35 - STUB35_D * .0400
    st = lib.tube("ot_stub35", [tuple(q0), tuple(q1), tuple(STUB35)], .0135, seg=30, fillet=.0170, fillet_n=8, cap=True, mat=PAINT, asm=a)
    T.safe_cut(st, [lib.cyl("cut_st35n", root_ - NECK * .02, root_ + NECK * .20, .0250, seg=40), lib.cyl("cut_st35", STUB35 - STUB35_D * .0260, STUB35 + STUB35_D * .01, .0118, seg=28)], keep=.1)
    lib.lathe("ot_stub35_bead", [(.0130, -.0100), (.0136, -.0100), (.0136, -.0060), (.0142, -.0045), (.0142, -.0025), (.0136, 0), (.0130, 0)], origin=STUB35, axis=STUB35_D, seg=32, closed=True, mat=PAINT, asm=a)
    # stub behind the small opening of the wall
    sx, sz = C.OIL_STUB
    lib.lathe("ot_stub19", [(.0108, 0), (.0125, 0), (.0125, .0480), (.0136, .0495), (.0136, .0515), (.0125, .0530), (.0108, .0530)], origin=(sx, .5880, sz), axis=(0, -1, 0), seg=32, closed=True, mat=PAINT, asm=a)
    # seat of the filter: ring of holes round the threaded pipe
    con = T.pl("ot_seat", lib.circle2d(0, 0, .0500, 60), (fx, .5822, fz), NX, NZ, -.0010, .0067, holes=[(.0375 * math.cos(2 * math.pi * k / 14), .0375 * math.sin(2 * math.pi * k / 14), .0034) for k in range(14)] + [(0, 0, .0240)],
               n=-NY, mat=PAINT, asm=a, bevel=.0008)
    con.name = "ot_seat"
    lib.lathe("ot_seat_cup", [(.0245, 0), (.0238, 0), (.0225, .0150), (.0142, .0165), (.0142, .0180), (.0236, .0168), (.0250, .0010)], origin=(fx, .5765, fz), axis=(0, 1, 0), seg=44, closed=True, mat=PAINT, asm=a)
    lib.ring("ot_nipple", (fx, .5920, fz), (fx, .5660, fz), .0138, .0100, seg=36, mat="steel_brushed", asm=a)
    for k in range(5):
        lib.ring(f"ot_nipple_t{k}", (fx, .5668 + .0016 * k, fz), (fx, .5676 + .0016 * k, fz), .0144, .0136, seg=36, mat="steel_brushed", asm=a)
    # 33: stub of the suction hose
    y3 = float(y_inner(STUB33.x, STUB33.z))
    lib.lathe("ot_stub33", [(.0122, 0), (.0170, 0), (.0150, .0030), (.0140, .0050), (.0140, y3 - STUB33.y - .0080), (.0152, y3 - STUB33.y - .0062), (.0152, y3 - STUB33.y - .0040), (.0140, y3 - STUB33.y - .0022), (.0140, y3 - STUB33.y), (.0122, y3 - STUB33.y)],
              origin=(STUB33.x, y3 + .0005, STUB33.z), axis=(0, -1, 0), seg=36, closed=True, mat=PAINT, asm=a)
    # 10: union on the front edge
    T.nut("ot_boss10", (2.6720, BOSS10.y, BOSS10.z), (-1, 0, 0), .036, a, mat=PAINT, h=.0120, bore=.0104)
    lib.ring("ot_boss10_t", (2.6600, BOSS10.y, BOSS10.z), tuple(BOSS10), .0128, .0100, seg=32, mat="steel_brushed", asm=a)
    for k in range(8):
        lib.ring(f"ot_boss10_t{k}", (2.6420 + .0021 * k, BOSS10.y, BOSS10.z), (2.6431 + .0021 * k, BOSS10.y, BOSS10.z), .0134, .0126, seg=32, mat="steel_brushed", asm=a)
    # studs of the two suspensions in their welded brackets
    for k, (x, z) in enumerate(C.OIL_STUDS):
        t = 1 if k == 0 else -1
        T.pl(f"ot_br{k}", lib.rect2d(-.0150, .0150, -.0150, .0150, .003), (x, .5625, z), NX, NZ, 0, .0020, holes=[(0, 0, .0041)], n=NY, mat=PAINT, asm=a)
        for i, w in enumerate((-1, 1)):
            lib.box(f"ot_brl{k}{i}", *sorted((x + w * .0150, x + w * .0132)), .5630, (.5840 if k == 0 else (.6330 if w < 0 else .5960)), z - .0140, z + .0140, mat=PAINT, asm=a, bevel=.0005)
        T.thread(f"ot_stud{k}", (x, .5640, z), (x, .5170, z), .0040, a, "zinc", pitch=.00125)
        lib.cyl(f"ot_studh{k}", (x, .5640, z), (x, .5680, z), .0065, seg=6, mat="zinc", asm=a)
    lib.ring("ot_drain", (DRAIN.x, DRAIN.y, DRAIN.z + .0180), (DRAIN.x, DRAIN.y, DRAIN.z + .0045), .0165, .0110, seg=32, mat=PAINT, asm=a)
    f = body_asm("oil_tank_fixing", "Oil tank rubber mounts", a, {"Quantity": "2"}, (0, -1, 0))               # 25-29
    for k, (x, z) in enumerate(C.OIL_STUDS):
        o = lambda y: (x, y, z)                                                                           # noqa: E731, B023
        lib.lathe(f"otf_bush{k}", [(.0042, 0), (.0120, 0), (.0120, .0110), (.0085, .0120), (.0062, .0125), (.0062, .0180), (.0042, .0180)], origin=o(.5622), axis=(0, -1, 0), seg=30, closed=True, mat="rubber", asm=f)
        lib.ring(f"otf_sp{k}", o(.5438), o(.5385), .0110, .0042, seg=28, mat="rubber", asm=f)
        lib.lathe(f"otf_rub{k}", [(.0042, 0), (.0140, 0), (.0148, .0010), (.0148, .0050), (.0140, .0060), (.0042, .0060)], origin=o(.5384), axis=(0, -1, 0), seg=32, closed=True, mat="rubber", asm=f)
        lib.ring(f"otf_w{k}", o(.5323), o(.5307), .0125, .0042, seg=30, mat="zinc", asm=f)
        T.nut(f"otf_nut{k}", o(.5306), (0, -1, 0), .013, f, h=.0075, bore=.0041, nyloc=True)
    d = body_asm("oil_drain_plug", "Oil tank drain plug", a, {"Seal": "22 x 27"}, (0, 0, -1))                 # 11, 12
    lib.ring("od_seal", (DRAIN.x, DRAIN.y, DRAIN.z + .0044), (DRAIN.x, DRAIN.y, DRAIN.z + .0028), .0135, .0110, seg=32, mat="copper", asm=d)
    T.bolt("od_plug", (DRAIN.x, DRAIN.y, DRAIN.z + .0027), (0, 0, -1), .019, d, mat="zinc", h=.0085, washer=.0150, shank=.0109, L=.0150, wt=.0030)
    g = body_asm("oil_level_sender", "Oil level sender", a, None, (0, 1, 0))                                 # 21-24
    o = lambda y: (gx, y, gz)                                                                             # noqa: E731
    lib.ring("og_gasket", o(.6771), o(.6783), .0350, .0215, seg=48, mat="gasket", asm=g)
    lib.lathe("og_flange", [(0, 0), (.0350, 0), (.0350, .0022), (.0225, .0022), (.0200, .0050), (.0120, .0058), (0, .0058)], origin=o(.6783), axis=(0, 1, 0), seg=48, mat="zinc", asm=g)
    for k in range(5):
        t = 2 * math.pi * k / 5 + .5
        p = Vector((gx + .0285 * math.cos(t), .6805, gz + .0285 * math.sin(t)))
        T.nut(f"og_nut{k}", p, (0, 1, 0), .008, g, h=.0040, bore=.0026, washer=.0050, stud=.0030, wt=.0010)
    lib.cyl("og_isol", o(.6838), o(.6890), .0090, seg=26, mat="bakelite", asm=g)
    lib.box("og_blade", gx - .0032, gx + .0032, .6885, .6985, gz - .0004, gz + .0004, mat="brass", asm=g, bevel=.0002)
    c = body_asm("oil_sender_cap", "Sender rubber cap", g, None, (0, 1, 0))                                  # 23A
    lib.lathe("ogc_cap", [(0, .0150), (.0085, .0145), (.0096, .0125), (.0096, 0), (.0110, 0), (.0110, .0130), (.0095, .0160), (0, .0165)], origin=o(.6850), axis=(0, 1, 0), seg=30, mat="rubber", asm=c)
    fl = [o(.6785), (gx, .6560, gz), (gx + .0150, .6300, gz - .0150), (gx + .0600, .6300, gz - .1100)]
    lib.tube("og_arm", fl, .0016, seg=10, fillet=.006, mat="steel_brushed", asm=g)
    lib.lathe("og_float", [(0, 0), (.0150, 0), (.0170, .0020), (.0170, .0250), (.0158, .0262), (.0158, .0278), (.0170, .0290), (.0170, .0520), (.0150, .0540), (0, .0540)], origin=(gx + .0600, .6300, gz - .0830), axis=(0, 0, -1), seg=36, mat="bakelite", asm=g)


def filler(e, par):
    """13-15 dipstick, cap, seal; 16 foam seal between tank and wall; 7 filter; 10A restrictor."""
    p1 = Vector(C.OIL_ROOT) + NECK * (NECK_L - .0060)
    u, v = _a1, _a2
    c = body_asm("oil_filler_cap", "Oil filler cap", par, None, tuple(NECK))
    lib.lathe("ofc_lid", [(0, .0100), (.0262, .0100), (.0290, .0110), (.0318, .0098), (.0345, .0072), (.0350, .0045), (.0350, -.0100), (.0338, -.0100), (.0336, .0040), (.0320, .0065), (.0265, .0075), (0, .0075)], origin=p1, axis=NECK, seg=64, mat="gold_zinc", asm=c)
    for k in range(3):                                      # cams of the bayonet
        t = 2 * math.pi * k / 3 + .4
        q = u * math.cos(t) + v * math.sin(t)
        lbox(f"ofc_cam{k}", p1 - NECK * .0092 + q * .0325, NECK.cross(q), q, (-.0070, .0070), (-.0018, .0014), (-.0010, .0010), n=NECK, mat="gold_zinc", asm=c)
    H = [p1 + u * x + NECK * z for x, z in ((-.0275, .0100), (-.0265, .0150), (-.0235, .0225), (-.0130, .0262), (.0130, .0262), (.0235, .0225), (.0265, .0150), (.0275, .0100))]
    T.spine("ofc_handle", [(p, .0042, .0036) for p in H], up=NECK, n=2.4, mat="gold_zinc", asm=c)
    for k, s in enumerate((-1, 1)):
        printed(f"ofc_oil{k}", lambda x, y, h, s=s: p1 + u * (x * s) + v * (s * (.0125 + y)) + NECK * (.0100 + h), "OIL", .0090, .0006, "gold_zinc", c)
    s = body_asm("oil_cap_seal", "Filler cap seal", c, None, tuple(-NECK))
    lib.ring("ofs_seal", p1 + NECK * .0002, p1 + NECK * .0072, .0300, .0215, seg=52, mat="rubber", asm=s)
    d = body_asm("dipstick", "Oil dipstick", par, None, tuple(NECK))
    R0 = Vector(C.OIL_ROOT)
    L = [p1 - NECK * .0080 - v * .0120, p1 - NECK * .0120 + v * .0020, p1 - NECK * .0280 - v * .0060, R0 + NECK * .0200 - v * .0060, R0 - NECK * .0250 - v * .0020 , (2.6000, .6180, .6300), (2.6700, .6180, .4900), (2.7300, .6180, .3900)]
    T.spine("dip_blade", [(p, .0030, .0005) for p in T.smooth_path(L, 8)], up=_a1, n=6, smooth_pts=0, mat="steel_brushed", asm=d)
    # 16
    g = body_asm("oil_tank_seal", "Oil tank foam seal", par, None, (0, -1, 0))
    out = [(2.5180, .7180), (2.5280, .7350), (2.5700, .7420), (2.6500, .7330), (2.7350, .7060), (2.7560, .6800), (2.7560, .6250), (2.7300, .5930), (2.6900, .5880), (2.6450, .6060), (2.5900, .6480), (2.5240, .6780)]
    fo = lib.prism("ots_foam", lib.fillet2d(out, .020, 5), "XZ", .5512, .5812, mat="foam", asm=g, bevel=.0020)
    T.safe_cut(fo, [lib.cyl("cut_f0", (C.OIL_STUB[0], .5400, C.OIL_STUB[1]), (C.OIL_STUB[0], .5900, C.OIL_STUB[1]), .0130, seg=30), lib.cyl("cut_f1", R0 - NECK * .0800, R0 + NECK * .0800, .0262, seg=44),
                    lib.cyl("cut_f2", (C.OIL_FILTER[0], .5400, C.OIL_FILTER[1]), (C.OIL_FILTER[0], .5900, C.OIL_FILTER[1]), .0512, seg=56)], keep=.1)
    # 7
    f = body_asm("oil_filter", "Oil filter", par, {"Size": "94 x 142 mm", "Fitting": "Screwed on"}, (0, -1, 0))
    fx, fz = C.OIL_FILTER
    prof = [(.0148, .0010), (.0300, .0010), (.0308, .0025), (.0368, .0025), (.0376, .0006), (.0440, .0006), (.0466, .0018), (.0470, .0050), (.0466, .0078), (.0452, .0092), (.0452, .1270), (.0440, .1335), (.0405, .1378), (.0340, .1400), (.0210, .1408), (.0160, .1420), (0, .1420)]
    lib.lathe("of_can", [(0, .0200), (.0148, .0200)] + prof, origin=(fx, .5745, fz), axis=(0, -1, 0), seg=72, mat="enamel_black", asm=f)
    lib.ring("of_seal", (fx, .5753, fz), (fx, .5718, fz), .0362, .0312, seg=56, mat="rubber", asm=f)
    from .engine_fan import sheet
    for k in range(12):                                     # grip pads at the end [S]
        t = np.linspace(2 * math.pi * k / 12 - .115, 2 * math.pi * k / 12 + .115, 7)
        sheet(f"of_pad{k}", [[(fx + .0454 * math.cos(q), y, fz + .0454 * math.sin(q)) for q in t] for y in np.linspace(.4520, .4640, 4)], .0010, "enamel_black", f,
              up=(math.cos(t[3]), 0, math.sin(t[3])))
    def on(x, y, h, r=.0452):                                                                             # noqa: E306
        t = math.radians(100) - x / r
        return Vector((fx + (r + h) * math.cos(t), .5050 - y, fz + (r + h) * math.sin(t)))
    printed("of_text", lambda x, y, h: on(x, -y, h * .4), "OC 54", .0200, .0003, "tape_white", f)
    printed("of_text2", lambda x, y, h: on(x, -y + .0200, h * .4), "OIL FILTER", .0085, .0003, "tape_white", f)
    # 10A
    r = body_asm("oil_restrictor", "Breather restrictor", par, None, (0, -1, 0))
    lib.lathe("or_body", [(.0045, 0), (.0104, 0), (.0104, .0130), (.0140, .0140), (.0140, .0200), (.0120, .0212), (.0120, .0250), (.0092, .0262), (.0092, .0370), (.0102, .0385), (.0088, .0430), (.0045, .0430)], origin=(C.OIL_STUB[0], .5480, C.OIL_STUB[1]), axis=(0, -1, 0), seg=36, closed=True,
              mat="plastic_black", asm=r)


# --------------------------------------------------------------------------------------------------- 104-05/1-8 regulator
RX, RZ = 1.9290, .4280                                      # axis of the cross bore, between the arch and the tyre [E: place from the pipes' ends]
U9, U10 = Vector((1.9680, .5665, .4530)), Vector((1.9680, .5665, .4080))
U12, U11 = Vector((RX, .6000, .3440)), Vector((RX, .6420, .3280))


def regulator(e):
    a = body_asm("oil_thermostat_regulator", "Oil cooler thermostat", None, {"Task": "Sends hot oil to the front cooler"}, (0, 1, -.4))
    y0, y1 = .5570, .6820
    P = [lib.lathe("rg_h", [(0, 0), (.0230, 0), (.0262, .0030), (.0262, .0180), (.0245, .0190), (.0245, y1 - y0 - .0160), (.0275, y1 - y0 - .0145), (.0275, y1 - y0), (0, y1 - y0)], origin=(RX, y0, RZ), axis=(0, 1, 0), seg=56),
         lib.cyl("rg_v", (RX, .6420, .3520), (RX, .6420, .4560), .0205, seg=44), lib.cyl("rg_vb", (RX, .6420, .3520), (RX, .6420, .3660), .0225, seg=44),
         lib.cyl("rg_u12", (RX, .6000, .3650), (RX, .6000, .4200), .0155, seg=34),
         lib.box("rg_w0", RX - .0060, RX + .0060, .6000, .6420, .3680, .4200), lib.box("rg_w1", RX + .0050, 1.9500, .5560, .5800, .3930, .4680),
         lib.cyl("rg_u9", (1.9300, .5665, .4530), (1.9540, .5665, .4530), .0155, seg=34), lib.cyl("rg_u10", (1.9300, .5665, .4080), (1.9540, .5665, .4080), .0155, seg=34)]
    cut = [lib.cyl("cut_rg_h", (RX, .5780, RZ), (RX, .7000, RZ), .0208, seg=44), lib.cyl("cut_rg_v", (RX, .6420, .3400), (RX, .6420, .4080), .0162, seg=40),
           lib.cyl("cut_rg_12", (RX, .6000, .3500), (RX, .6000, .4200), .0095, seg=28)]
    cut += [lib.cyl(f"cut_rg_{k}", (1.9300, .5665, z), (1.9700, .5665, z), .0095, seg=28) for k, z in enumerate((.4530, .4080))]
    T.cast("rg_body", P, a, ALU, voxel=.0014, it=5, cut=cut)
    for k, (p, d) in enumerate(((Vector((1.9540, .5665, .4530)), NX), (Vector((1.9540, .5665, .4080)), NX), (Vector((RX, .6000, .3650)), -NZ))):
        L = .0140 if k < 2 else .0210
        lib.ring(f"rg_th{k}", p - d * .0040, p + d * L, .0128, .0094, seg=32, mat=ALU, asm=a)
        for i in range(int(L / .0021)):
            lib.ring(f"rg_th{k}_{i}", p + d * (.0010 + .0021 * i), p + d * (.0020 + .0021 * i), .0134, .0126, seg=32, mat=ALU, asm=a)
    b = body_asm("regulator_insert", "Thermostat insert", a, None, (0, 1, 0))                                # 2-4
    lib.lathe("ri_drum", [(0, 0), (.0110, 0), (.0110, .0040), (.0200, .0060), (.0200, .0230), (.0140, .0245), (.0140, .0300), (.0200, .0315), (.0200, .0500), (.0120, .0520), (.0070, .0560), (.0070, .0750), (0, .0750)], origin=(RX, .5850, RZ), axis=(0, 1, 0), seg=44, mat="brass", asm=b)
    lib.spring("ri_spring", (RX, .6480, RZ), .0095, .0008, .0270, turns=5, axis=(0, 1, 0), mat="steel_brushed", asm=b)
    lib.ring("ri_seal", (RX, y1, RZ), (RX, y1 + .0014, RZ), .0245, .0210, seg=48, mat="copper", asm=b)
    lib.lathe("ri_plug", [(0, .0022), (.0165, .0022), (.0165, -.0060), (.0205, -.0060), (.0205, 0), (.0268, 0), (.0275, .0010), (.0275, .0060), (.0262, .0072), (.0180, .0072), (.0165, .0100), (0, .0100)], origin=(RX, y1 + .0014, RZ), axis=(0, 1, 0), seg=52, mat="zinc", asm=b)
    T.bolt("ri_hex", (RX, y1 + .0114, RZ), (0, 1, 0), .019, b, h=.0070)
    c = body_asm("regulator_valve", "Regulator piston and spring", a, None, (0, 0, -1))                      # 5-8
    lib.lathe("rv_piston", [(0, .0360), (.0085, .0360), (.0085, 0), (.0158, 0), (.0158, .0060), (.0140, .0070), (.0140, .0330), (.0158, .0340), (.0158, .0400), (0, .0400)], origin=(RX, .6420, .3660), axis=(0, 0, 1), seg=40, mat="steel_brushed", asm=c)
    lib.spring("rv_spring", (RX, .6420, .3610), .0062, .0008, .0390, turns=7, axis=(0, 0, 1), mat="steel_brushed", asm=c)
    lib.ring("rv_seal", (RX, .6420, .3520), (RX, .6420, .3506), .0190, .0161, seg=44, mat="copper", asm=c)
    lib.lathe("rv_plug", [(.0080, .0090), (.0160, .0090), (.0160, -.0006), (.0205, -.0006), (.0205, -.0016), (.0080, -.0016)], origin=(RX, .6420, .3512), axis=(0, 0, 1), seg=44, closed=True, mat="zinc", asm=c)
    T.nut("rv_hex", (RX, .6420, .3496), (0, 0, -1), .036, c, h=.0075, bore=.0080)
    lib.ring("rv_nip", (RX, .6420, .3425), tuple(U11), .0128, .0080, seg=32, mat="zinc", asm=c)
    for i in range(6):
        lib.ring(f"rv_nip{i}", (RX, .6420, .3290 + .0021 * i), (RX, .6420, .3300 + .0021 * i), .0134, .0126, seg=32, mat="zinc", asm=c)


# --------------------------------------------------------------------------------------------------- 104-05/13 coil
E13 = (Vector((-.2400, .5900, .6900)), Vector((-.2400, .6560, .6900)))      # its two ends, pointing back


def coil(e):
    """Cooling coil ("trombone") behind the right headlamp. The catalogue gives it until 1979 and the finned cooler 13A from 1980, but the stock
    one-owner 1983 US car of the reference photographs (305, 307, 281) carries the two smooth loops with their clip, and parts sellers list it for
    1978-83; the finned one was an option. So 13, 14-17 are built and 11A, 12A, 13A-D are left out."""
    a = body_asm("oil_coil", "Front oil cooler coil", None, {"Pipe": "22 mm"}, (-1, .4, -.3))
    r, yc, w = .0110, .6235, .0780                          # [S] 490 high, 178 wide outside
    zt, zb = .7510 - w, .2830 + w
    X = (-.3980, -.4360)                                    # clear of the rolled crest of the wheel arch wall

    def arc(up, x0, x1, back=False):
        t = np.linspace(0, math.pi, 17)
        s = 1 if up else -1
        y = yc + w * np.cos(t) * (1 if not back else -1)
        z = (zt if up else zb) + s * w * np.sin(t)
        f = (1 - np.cos(t)) / 2
        return [(x0 + (x1 - x0) * k, a_, b_) for k, a_, b_ in zip(f, y, z)]
    yi, yo = yc - w, yc + w
    A = [tuple(E13[0]), (-.3000, .5860, .6900)]
    A += [(-.3000 - .1080 * math.sin(q) * 1.0, .5860 + (yi - .5860) * math.sin(q) ** 2, .6900 - .0600 * (1 - math.cos(q))) for q in np.linspace(.12, math.pi / 2, 10)]
    A += [(X[0], yi, .5000)]
    A += arc(False, X[0], X[0], back=True) + [(X[0], yo, .5000)] + arc(True, X[0], X[1]) + [(X[1], yi, .5000)] + arc(False, X[1], X[1], back=True) + [(X[1], yo, .5000)]
    yb = yo - .0260
    A += [(X[1], yo, .5700)] + [(-.3000 - .1340 * math.cos(q), yo + (yb - yo) * math.sin(q) ** .8, .6000 + .0900 * math.sin(q)) for q in np.linspace(.10, math.pi / 2, 12)]
    A += [(-.2700, .6660, .6900), tuple(E13[1])]
    lib.tube("ocl_pipe", A, r, seg=26, mat="steel_brushed", asm=a, smooth=70)
    for k, p in enumerate(E13):                             # union nuts of the ends
        pipe_nut(f"ocl_nut{k}", p, NX, r, a)
    c = body_asm("oil_coil_clip", "Coil clamp", a, {"Screw": "M 8 x 20"}, (0, -1, -.3))                      # 14-17: two halves round one leg and a slotted tab
    from .engine_fan import sheet
    x0, z0 = X[0], .4000
    prof = [(-.0255, .0010), (-.0140, .0010)] + [(.0121 * math.cos(b), .0121 * math.sin(b)) for b in np.linspace(math.pi - .22, .22, 15)] + [(.0140, .0010), (.0255, .0010)]
    for k, s in enumerate((1, -1)):
        sheet(f"occ_half{k}", [[(x0 + x, yi + s * h, z0 + z) for z in (-.0085, 0, .0085)] for x, h in prof], .0016, "zinc", c, up=(0, s, 0))
    for k, x in enumerate((-.0195, .0195)):
        T.bolt(f"occ_screw{k}", (x0 + x, yi + .0026, z0), (0, 1, 0), .010, c, shank=.0029, L=.0100, h=.0040)
        T.nut(f"occ_nut{k}", (x0 + x, yi - .0026, z0), (0, -1, 0), .010, c, h=.0050, bore=.0031)
    yt = COIL_FACE
    x1 = -.3600                                             # the tab hangs beside the leg, on the bracket of the arch wall
    T.pl("occ_tab", [(-.0140, .0070), (.0125, .0070), (.0125, -.0560), (-.0140, -.0560)], (x1, yt, z0), NX, NZ, 0, .0018, holes=[lib.rect2d(-.0075, .0075, -.0440, -.0350, .0044, 5)], r=.0040, n=NY, mat="zinc", asm=c, bevel=.0004)
    lib.box("occ_step", x0 + .0110, x1 + .0080, yt + .0002, yi - .0010, z0 - .0100, z0 - .0082, mat="zinc", asm=c, bevel=.0004)
    T.bolt("occ_bolt", (x1, yt + .0018, z0 - .0395), (0, 1, 0), .013, c, washer=.0080, shank=.0040, L=.0180, h=.0053, wt=.0030)


COIL_FACE = .5310                                           # the welded bracket of the luggage wall, see tub.py


def pipe_nut(name, p, d, r, asm, af=.032, mat="zinc", L=.0190):
    """Union nut at the end p of a pipe; d points out of the pipe, the nut covers the union beyond p."""
    p, d = Vector(p), Vector(d).normalized()
    q = p - d * .0060
    R = af / math.sqrt(3)
    lib.lathe(name, [(r + .0002, 0), (R * .80, 0), (R * .97, .0022), (R, .0040), (R, L - .0010), (R * .93, L), (.0137, L), (.0137, .0060), (r + .0002, .0060)], origin=q, axis=d, seg=6, closed=True, mat=mat, asm=asm, smooth=25)


def build():
    e = root()
    pump(e)
    cooler(e)
    tank(e)
    a = [x for x in lib.ASSEMBLIES if x.key == "oil_tank"][0]
    filler(e, a)
    regulator(e)
    coil(e)
