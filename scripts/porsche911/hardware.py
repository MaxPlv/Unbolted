"""Porsche 911 SC (1983, USA): hinges, gas springs, locks and stops of the front hood and the engine lid.

Catalogue sections 803-00 and 803-05. Overall sizes of the parts are measured on the diagrams [S]
(research/porsche911_sizes/), the places on the car follow the free space of the body [E]: the diagrams give no coordinates.
"""
import math
import bmesh
import bpy
import numpy as np
from mathutils import Matrix, Vector
from carkit import lib
from carkit.lib import Asm
from . import kit as T
from . import skins as K
from .body import SIDES, INNER, _pt, hexhead, screw

STEEL = "zinc"


def under(src, x, y, d):
    """z of the inner frame of a lid at (x, y): the skin moved in by d along its normal."""
    p, n = _pt(src, x, abs(y), "XY")
    return float(p[2] - d / n[2])


def web(name, pts, y0, y1, asm, holes=(), r=.006, mat=INNER):
    """Flat pressed plate in the XZ plane between y0 and y1."""
    lib.prism(name, lib.fillet2d(pts, r, 5), "XZ", min(y0, y1), max(y0, y1), holes=holes, mat=mat, asm=asm, bevel=.0008)


def gas_spring(key, label, p0, p1, sg, parent=None, out=(0, 0, 1), body=None):
    """803-00/10 body 18 mm, rod 8 mm, flat eyes, pins with clips. p0 - the cylinder end, p1 - the rod end; pins along y."""
    a = Asm(key, label, "body", parent=parent, out=out)
    p0, p1 = np.array(p0, float), np.array(p1, float)
    L = np.linalg.norm(p1 - p0)
    d = (p1 - p0) / L
    at = lambda u: tuple(p0 + d * u)                                                         # noqa: E731
    e = .022 + (body or (L - .044) * .60)
    lib.cyl(key + "_body", at(.022), at(e), .009, seg=28, edge=.0015, mat="enamel_black", asm=a)
    lib.cyl(key + "_rod", at(e), at(L - .020), .004, seg=20, mat="steel", asm=a)
    for k, (c, w) in enumerate(((p0, 1), (p1, -1))):
        lib.ring(f"{key}_eye{k}", tuple(c - [0, .004, 0]), tuple(c + [0, .004, 0]), .0085, .0042, seg=24, mat=STEEL, asm=a)
        lib.cyl(f"{key}_neck{k}", tuple(c + d * w * .008), tuple(c + d * w * .024), .0050, seg=16, mat=STEEL, asm=a)
        # pin 803-00/11 and spring clip 803-00/13
        lib.cyl(f"{key}_pin{k}", tuple(c - [0, .0075, 0]), tuple(c + [0, .0075, 0]), .0040, seg=16, edge=.0008, mat=STEEL, asm=a)
        lib.ring(f"{key}_clip{k}", tuple(c - [0, sg * .0070, 0]), tuple(c - [0, sg * .0055, 0]), .0070, .0040, seg=20, mat=STEEL, asm=a)
    return a


# ------------------------------------------------------------------------------------------------ front hood
PIVOT = (.4880, .8560)                                       # hinge pivot, behind the cowl rail [F BaT-165 nos. 241, 242]
ARM = (.5115, .0022, .5310)                                  # |y| of the arm's web, its thickness, |y| of the turned edge
# offsets from the pivot, millimetres forward and down, hood closed [F pictures of 901 511 031 20 / 032 20]
ARM_LOW = [(1, 15.5), (-9, 14), (-15.5, 5), (-15.5, 20), (-15, 50), (-12, 78), (4, 100), (22, 107), (40, 105), (62, 97), (80, 80), (92, 63), (110, 52)]
ARM_UP = [(113, .5), (102, 5), (88, 23), (72, 44), (53, 63), (38, 69), (27, 62), (20, 46), (16.5, 25), (15.5, 5), (9, -13)]
SPRING_PIN = (114, 27)
BOLTS = [(138.2, 47.5), (64.4, 45.8), (76.7, 118.6)]         # three M8 of the bracket; the angle of the bracket on the wall is [E]


def smooth_closed(P, n=4):
    """Closed Catmull-Rom curve through the points."""
    P = np.array(P, float)
    out = []
    for i in range(len(P)):
        a, b, c, d = P[i - 1], P[i], P[(i + 1) % len(P)], P[(i + 2) % len(P)]
        for k in range(n):
            t = k / n
            out.append(.5 * (2 * b + (c - a) * t + (2 * a - 5 * b + 4 * c - d) * t * t + (3 * b - a - 3 * c + d) * t ** 3))
    return np.array(out)


def hull(P):
    P = sorted(map(tuple, P))
    def half_(Q):
        h = []
        for p in Q:
            while len(h) > 1 and (h[-1][0] - h[-2][0]) * (p[1] - h[-2][1]) - (h[-1][1] - h[-2][1]) * (p[0] - h[-2][0]) <= 0:
                h.pop()
            h.append(p)
        return h[:-1]
    return half_(P) + half_(P[::-1])


def tray(name, P, t, y0, y1, mat, asm):
    """Pressed channel in the XZ plane: web with the outline P between y0 and y0 + t, turned edge all round as far as y1 (a number or f(P) -> one per point)."""
    import bmesh
    P = np.array(P, float)
    if np.sum(P[:, 0] * np.roll(P[:, 1], -1) - np.roll(P[:, 0], -1) * P[:, 1]) < 0:
        P = P[::-1]
    Y1 = np.broadcast_to(y1(P) if callable(y1) else y1, len(P))
    y1 = Y1[np.argmax(abs(Y1 - y0))]
    d = np.roll(P, -1, 0) - P
    d /= np.linalg.norm(d, axis=1, keepdims=True)
    n = np.stack([-d[:, 1], d[:, 0]], 1)
    m = n + np.roll(n, 1, 0)
    m /= np.linalg.norm(m, axis=1, keepdims=True)
    I = P + m * t / np.clip(np.sum(m * n, 1), .5, 1)[:, None]
    bm = bmesh.new()
    R = [[bm.verts.new((x, y, z)) for (x, z), y in zip(Q, Y)] for Q, Y in ((P, [y0] * len(P)), (P, Y1), (I, Y1), (I, [y0 + math.copysign(t, y1 - y0)] * len(P)))]
    N = len(P)
    for a, b in zip(R[:-1], R[1:]):
        for i in range(N):
            bm.faces.new((a[i], a[(i + 1) % N], b[(i + 1) % N], b[i]))
    # both faces of the web share one triangulation: the inset outline may cross itself in a tight neck
    from mathutils.geometry import tessellate_polygon
    for t3 in tessellate_polygon([[(x, z, 0) for x, z in P]]):
        for ring in (R[0], R[-1]):
            bm.faces.new([ring[i] for i in t3])
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    return lib.obj_from_bm(name, bm, mat=mat, asm=asm, bevel=.0006, bevel_seg=2, smooth=40)


def on_floor(x, y, z0=.80):
    """Height of the luggage compartment sheet below (x, y)."""
    from mathutils.bvhtree import BVHTree
    o = bpy.data.objects["luggage_floor"]
    t = BVHTree.FromPolygons([o.matrix_world @ v.co for v in o.data.vertices], [tuple(p.vertices) for p in o.data.polygons])
    return t.ray_cast(Vector((x, y, z0)), Vector((0, 0, -1)))[0].z


def hood_hinges(hood):
    """803-00/4: triangular bracket with three M8 bolts on the wall of the pocket, gooseneck arm, two M8 screws into the hood."""
    src = K.skin("B", True)
    body = next(x for x in lib.ASSEMBLIES if x.key == "body_shell")
    w = lambda q: (PIVOT[0] - q[0] / 1000, PIVOT[1] - q[1] / 1000)                            # noqa: E731
    top = lambda x: under(src, x, .5285, .0172) - .0004                                       # noqa: E731
    X = lambda f: PIVOT[0] - f / 1000                                                        # noqa: E731
    # lands under the frame: rear one, a lowered one between them, front one
    LAND = [(X(111), 0), (X(145), 0), (X(153), -.0065), (X(186), -.0065), (X(194), 0), (X(241), 0)]
    LAND = [(x, top(x) + e) for x, e in LAND]
    for sd, s, nm in SIDES:
        a = Asm("hood_hinge_" + sd, f"Hood hinge, {nm}", "body", parent=hood, info={"Fixed with": "2 screws M8 to the hood, 3 bolts M8 to the body"}, out=(0, 0, -1))
        yw, t, ye = ARM
        # gooseneck arm: smooth web on the inside, edges turned outwards
        low = [w(q) for q in ARM_LOW] + [w((155, 44)), w((200, 38)), w((236, 31)), w((243, 25))]
        up = [(x, z - .0010) for x, z in LAND[::-1]]
        neck = smooth_closed(low + up + [w(q) for q in ARM_UP[1:]], 4)
        # the lands stay straight: points of the curve above them are pulled down
        for i, (x, z) in enumerate(neck):
            if x < X(108):
                neck[i][1] = min(z, float(np.interp(x, [p[0] for p in LAND[::-1]], [p[1] for p in LAND[::-1]])) - .0010)
        tray("hood_hinge_web_" + sd, neck, t, s * yw, s * ye, INNER, a)
        sec = [[(x, s * yw, z), (x, s * .5415, z), (x, s * .5415, z - .0024), (x, s * yw, z - .0024)] for x, z in LAND]
        fl = lib.loft("hood_hinge_flange_" + sd, sec, mat=INNER, asm=a)
        cut = []
        for f, r in ((127, .0100), (217, .0100)):
            q = [(X(f) - .0045, s * .5285), (X(f) + .0045, s * .5285)]
            cut.append(lib.prism("k", lib.fillet2d([(q[0][0] - .0045, q[0][1] - .0045), (q[1][0] + .0045, q[0][1] - .0045), (q[1][0] + .0045, q[0][1] + .0045), (q[0][0] - .0045, q[0][1] + .0045)], .0044, 5), "XY", .80, .90, bevel=0))
        cut.append(lib.cyl("k", (X(169.5), s * .5285, .80), (X(169.5), s * .5285, .90), .0050, seg=20))
        for c in cut:
            lib.boolean_cut(fl, [c])
        for k, f in enumerate((127, 217)):                                                    # 803-00/5: M8 x 20 with washer and lock ring
            z = top(X(f)) - .0024
            hexhead(f"hood_hinge_screw_{sd}{k}", (X(f), s * .5285, z), (0, 0, -1), .013, a, washer=.0085, lug=0 if k else .0010)     # ground strap
            lib.cyl(f"hood_hinge_shank_{sd}{k}", (X(f), s * .5285, z), (X(f), s * .5285, z + .0125), .0039, seg=16, mat=STEEL, asm=a)
        # sheet cap round the arm: the pin of the gas spring sits in it
        yc = .4845
        C = [w(q) for q in ((82, 40), (90, 17), (102, 7.0), (150, 7.5), (147, 42), (128, 45), (110, 38))]
        web("hood_hinge_cap_" + sd, C, s * yc, s * (yc + .0018), a, r=.004)
        lib.loft("hood_hinge_cap_top_" + sd, [[(x, s * y, z), (x, s * y, z - .0018)] + [(x, s * y1, z1 - .0018), (x, s * y1, z1)] for x, z, y, z1, y1 in
                 ((X(f), w((0, 7.2))[1], yc, w((0, 6.2))[1], yw + .0010) for f in (103, 118, 134, 149))], mat=INNER, asm=a)
        px, pz = w(SPRING_PIN)
        # bracket: pressed triangle with a raised field, flat on the wall of the pocket
        ring_ = lambda q, r: [(q[0] + r * math.cos(i * math.pi / 12), q[1] + r * math.sin(i * math.pi / 12)) for i in range(24)]  # noqa: E731
        H = hull(ring_((0, 0), 14.5) + sum([ring_(q, 13) for q in BOLTS], []))
        web("hood_bracket_" + sd, [w(q) for q in H], s * .5443, s * .5465, a, holes=[[w(p) for p in ring_(q, 5.2)] for q in BOLTS], r=0)
        c = np.array([94, 80.])
        F = [c + r * np.array([math.cos(u), math.sin(u)]) for u, r in ((-.65, 30), (.55, 27), (1.75, 22), (2.75, 26), (3.95, 22), (4.75, 22))]
        T.pl("hood_bracket_field_" + sd, [w(q) for q in F], (0, s * .5443, 0), (1, 0, 0), (0, 0, 1), -.0005, .0030, r=.006, n=(0, -s, 0), mat=INNER, asm=a, bevel=.0018)
        lib.box("hood_bracket_stop_" + sd, w((24, 0))[0], w((12, 0))[0], *sorted((s * .5330, s * .5445)), w((0, -12))[1] - .0020, w((0, -12))[1], mat=INNER, asm=a, bevel=.0006)
        lib.lathe("hood_hinge_pin_" + sd, [(0, 0), (.0078, 0), (.0090, .0012), (.0090, .0030), (.0060, .0040), (.0060, .0370), (.0085, .0370), (.0085, .0385), (0, .0385)],
                  origin=(PIVOT[0], s * (yw - .0040), PIVOT[1]), axis=(0, s, 0), seg=28, mat=STEEL, asm=a)
        for k, q in enumerate(BOLTS):                                                         # 803-00/9: M8 x 20
            x, z = w(q)
            hexhead(f"hood_bracket_bolt_{sd}{k}", (x, s * .5443, z), (0, -s, 0), .013, a, washer=.0085, lug=0 if k else .0010)
            lib.cyl(f"hood_bracket_shank_{sd}{k}", (x, s * .5443, z), (x, s * .5590, z), .0039, seg=16, mat=STEEL, asm=a)
        # gas spring 803-00/10: cylinder at the hinge, rod on a small bracket at the foot of the pocket [F BaT-162 nos. 157, 162]
        ys = .4985
        fx = .3300
        fz = on_floor(fx, s * ys) + .0190
        g = gas_spring("hood_spring_" + sd, f"Hood gas spring, {nm}", (px, s * ys, pz), (fx, s * ys, fz), -s, parent=hood, out=(0, -s, 0), body=.190)
        lib.cyl("hood_spring_pin_" + sd, (px, s * .4822, pz), (px, s * .5190, pz), .0040, seg=16, edge=.0008, mat=STEEL, asm=g)                       # 803-00/11
        lib.ring("hood_spring_spacer_" + sd, (px, s * .5030, pz), (px, s * .5110, pz), .0100, .0041, seg=24, mat=STEEL, asm=g)                       # 803-00/12
        T.pl("hood_spring_lock_" + sd, [(-.0070, -.0070), (.0070, -.0070), (.0070, .0070), (-.0070, .0070)], (px, s * .4843, pz), (1, 0, .3), (-.3, 0, 1), .0002, .0012, r=.0015,
             holes=[(0, 0, .0041)], n=(0, -s, 0), mat="zinc_yellow", asm=g)
        P = [(fx - .020, on_floor(fx - .020, s * .5070) - .0010), (fx + .020, on_floor(fx + .020, s * .5070) - .0010), (fx + .010, fz + .0060), (fx, fz + .0110), (fx - .010, fz + .0060)]
        web("hood_spring_bracket_" + sd, P, s * .5055, s * .5080, body, r=.003)


def hood_lock(hood):
    """803-00/15 upper part, /19 lower part, /21 cover, /22 plugs, /14 rubber stops: places from BaT-165 nos. 236, 238, 243, 244,
    shapes from pictures of 911 511 051 02 and 911 511 052 [F]."""
    from . import tub as U
    from .panel import Sheet, region, round_poly
    src = K.skin("B", True)
    body = next(x for x in lib.ASSEMBLIES if x.key == "body_shell")
    # ---- upper part: plate across the car in the pressed field of the hood frame
    a = Asm("hood_lock_upper", "Hood lock, upper part", "body", parent=hood, info={"Parts": "Striker pin and safety hook"}, out=(0, 0, -1))
    x0 = -.7000
    z0 = min(under(src, x0 + d * .889, y, .0142) - d * .458 for d in (-.016, 0, .016) for y in (-.030, .030, .095)) - .0004
    ey = np.array([.889, 0, .458])                                                            # up the hood
    n = np.array([.458, 0, -.889])                                                            # away from the hood
    O = np.array([x0, 0, z0])
    at = lambda y, e, t: tuple(O + ey * e + n * t + [0, y, 0])                                # noqa: E731
    P = [(.0980, -.0160), (.0980, .0160)] + [(-.0190 - .0160 * math.sin(u), .0160 * math.cos(u)) for u in np.linspace(0, math.pi, 13)]
    ax = dict(n=n, mat="zinc_yellow", asm=a)
    T.pl("hood_lock_plate", P, O, (0, 1, 0), ey, 0, .0025, holes=[(-.0160, 0, .0060), (.0570, 0, .0060)], **ax)
    for s in (-1, 1):
        T.pl(f"hood_lock_side{s:+d}", [(-.0190, s * .0160), (.0700, s * .0160), (.0700, s * .0136), (-.0190, s * .0136)], O, (0, 1, 0), ey, .0020, .0085, **ax)
        # ear with the striker pin between them
        E = [(-.0180, .0010), (.0220, .0010), (.0130, .0330), (.0105, .0480), (.0100, .0560), (.0060, .0620), (-.0020, .0620), (-.0060, .0560), (-.0065, .0480), (-.0080, .0330)]
        T.pl(f"hood_lock_ear{s:+d}", E, O + ey * s * .0148, (0, 1, 0), n, -.0012, .0012, r=.004, n=ey, mat="zinc_yellow", asm=a)
    lib.cyl("hood_lock_striker", at(.0020, -.0180, .0550), at(.0020, .0180, .0550), .0045, seg=24, edge=.0008, mat=STEEL, asm=a)
    for k, y in enumerate((-.0160, .0570)):                                                   # 803-00/16...18 on the studs of the hood
        hexhead(f"hood_lock_nut{k}", at(y, 0, .0025), n, .010, a, washer=.0080)
        lib.cyl(f"hood_lock_stud{k}", at(y, 0, -.0020), at(y, 0, .0115), .0030, seg=14, mat=STEEL, asm=a)
    # safety hook on a rivet in the folded end of the plate
    for k, e in enumerate((-.0160, -.0050)):
        T.pl(f"hood_lock_lug{k}", [(.0760, .0015), (.0980, .0015), (.0950, .0112), (.0790, .0112)], O + ey * e, (0, 1, 0), n, -.0009, .0009, r=.003, n=ey, mat="zinc_yellow", asm=a)
    lib.cyl("hood_lock_hook_pin", at(.0860, -.0185, .0076), at(.0860, -.0035, .0076), .0030, seg=16, edge=.0006, mat=STEEL, asm=a)
    lib.spring("hood_lock_hook_spring", at(.0860, -.0085, .0076), .0046, .0006, .0030, turns=3, axis=tuple(ey), mat=STEEL, asm=a)
    h0 = np.array(at(0, -.0110, .0085))
    path = [h0 + [0, .0800, .0060], h0 + [0, .0860, 0], h0 + [-.0060, .0890, -.0070], h0 + [-.0085, .0910, -.0160], h0 + [-.0085, .0915, -.0400], h0 + [-.0085, .0935, -.0570]]
    wd = (.0060, .0068, .0066, .0060, .0056, .0066)
    lib.loft("hood_lock_hook", [[tuple(p + [d, v, 0]) for d, v in ((-.0015, -b), (.0015, -b), (.0015, b), (-.0015, b))] for p, b in zip(path, wd)], mat="zinc_yellow", asm=a)
    q = h0 + [-.0085, 0, 0]
    lib.prism("hood_lock_hook_tip", lib.fillet2d([(.0870, -.0560), (.1000, -.0545), (.1060, -.0560), (.1090, -.0470), (.1150, -.0480), (.1140, -.0620), (.1060, -.0700), (.0940, -.0690)], .0025, 4),
              "YZ", -.0015, .0015, mat="zinc_yellow", asm=a, bevel=.0005).data.transform(Matrix.Translation(Vector(q)))
    # ---- lower part: two plates with a slot for the striker, the catch between them, 803-00/19 and screws M6 x 30 /20
    b = Asm("hood_lock_lower", "Hood lock, lower part", "body", info={"Released by": "Cable to the dashboard"}, out=(0, 0, 1))
    yc, zc = .0020, at(0, 0, .0550)[2]
    xs = at(0, 0, .0550)[0]
    P = [(-.048, -.0350), (.048, -.0350), (.048, .0040), (.0380, .0190), (.0150, .0190), (.0105, .0140), (.0105, -.0060), (.0060, -.0110), (-.0060, -.0110), (-.0105, -.0060), (-.0105, .0140), (-.0150, .0190), (-.0380, .0190), (-.048, .0040)]
    P = [(yc + u, zc + v) for u, v in P]
    xp = (xs - .0085, xs + .0063)
    for k, x in enumerate(xp):
        lib.prism(f"hood_latch_plate{k}", lib.fillet2d(P, .003, 4), "YZ", x, x + .0022, mat="zinc_yellow", asm=b, bevel=.0005)
    xw = U.nose_x(0) + .0012
    for s in (-1, 1):
        y, z = yc + s * .0340, zc - .0230
        lib.ring(f"hood_latch_spacer{s:+d}", (xw, y, z), (xp[1], y, z), .0075, .0032, seg=24, mat=STEEL, asm=b)
        hexhead(f"hood_latch_bolt{s:+d}", (xp[1] + .0022, y, z), (1, 0, 0), .010, b, washer=.0075)
        lib.cyl(f"hood_latch_shank{s:+d}", (xw - .0070, y, z), (xp[1] + .0022, y, z), .0030, seg=14, mat=STEEL, asm=b)
    xm = (xp[0] + .0022 + xp[1]) / 2
    J = [(-.0230, -.0150), (-.0170, -.0170), (.0060, -.0085), (.0160, -.0060), (.0170, .0060), (.0115, .0090), (.0090, -.0005), (.0045, -.0052), (-.0045, -.0052), (-.0085, .0010), (-.0110, .0150), (-.0190, .0165), (-.0240, .0040)]
    lib.prism("hood_latch_catch", lib.fillet2d([(yc + u, zc + v) for u, v in J], .002, 4), "YZ", xm - .0020, xm + .0020, mat=STEEL, asm=b, bevel=.0005)
    lib.cyl("hood_latch_pin", (xp[0] - .0010, yc - .0190, zc - .0110), (xp[1] + .0035, yc - .0190, zc - .0110), .0035, seg=16, edge=.0006, mat=STEEL, asm=b)
    lib.spring("hood_latch_spring", (xm, yc - .0060, zc - .0270), .0033, .0007, .0330, turns=9, axis=(0, 1, 0), mat=STEEL, asm=b)
    # cable to the T-handle under the dashboard (its cabin end: dash_fit.hood_pull): along the nose panel, over the battery and along the left wall
    lib.tube("hood_cable_sheath", [(xm, yc - .0480, zc - .0230), (xm, -.1300, zc - .0300), (-.6780, -.2600, .5300), (-.6740, -.3600, .5560), (-.6560, -.4350, .5620), (-.6150, -.4760, .5650), (-.5500, -.4805, .5650), (-.4500, -.4805, .5650)], .0025, seg=12,
             fillet=.03, mat="plastic_black", asm=b)
    # ---- cover 803-00/21: grained plastic from the seal to the wall over the full width
    c = Asm("hood_lock_cover", "Hood lock cover", "body", out=(0, 0, 1))
    G = U.ledge_grid()
    G = G[[i for i in range(len(G)) if abs(G[i, 11, 1]) < .4290 and G[i, 1, 0] < -.700]]
    un = np.r_[0, np.linspace(.12, 1, 10)]
    st = lambda v: np.clip(v, 0, 1) ** 2 * (3 - 2 * np.clip(v, 0, 1))                         # noqa: E731
    u = np.r_[np.linspace(.03, .30, 10), np.linspace(.34, 1.0, 12)]
    A = np.stack([[np.interp(u, un, g[1:12, k]) for k in range(3)] for g in G]).transpose(0, 2, 1)
    W = np.linalg.norm(G[:, 11, :2] - G[:, 1, :2], axis=1)[:, None]
    y = A[..., 1]
    hump = st((y + .0560) / .0100) * st((.0520 - y) / .0100) * st((A[..., 0] + .7330) / .0080)
    A[..., 2] += .0032 + .0016 * st((u[None] * W - .0070) / .0050) + .0028 * hump
    e = A[:, -1:]
    A = np.concatenate([A, e + [.0030, 0, -.0006], e + [.0046, 0, -.0028], e + [.0052, 0, -.0060], e + [.0054, 0, -.0100]], axis=1)
    out = np.zeros_like(A)
    out[..., 0], out[..., 2] = -.45, .89
    out[:, -2:] = (1, 0, 0)
    cv = Sheet.patch(A, out)
    cv = cv.without(region(round_poly([(x + d, y_) for (x, y_), d in zip(U.HOOK_HOLE, (-.001, -.001, .002, .002))], .002, 3), "XY"))
    cv = cv.without(region(round_poly([(-.7230, -.0455), (-.7230, .0255), (-.6300, .0255), (-.6300, -.0455)], .003, 3), "XY"))
    for s in (-1, 1):
        cv = cv.without(lambda P, s=s: np.hypot(P[:, 0] - U.STOP[0], P[:, 1] - s * U.STOP[1]) - .0118)
    cv.solid("hood_cover_strip", "plastic_black", c, thick=.0018, flange=.0006)
    for s in (-1, 1):
        x = U.nose_x(.170)
        lib.cyl(f"hood_plug{s:+d}", (x - .0030, s * .1700, .5100), (x + .0014, s * .1700, .5100), .0150, seg=32, edge=.0014, mat="rubber", asm=body)               # 803-00/22
        # rubber stop 803-00/14: dome over the cover, ribbed stem through the ledge
        p = np.array([U.STOP[0], s * U.STOP[1], U.ledge_z(*U.STOP)])
        k = np.array([-.458, 0, .889])
        lib.lathe(f"hood_stop{s:+d}", [(0, 0), (.0068, 0), (.0068, .0040), (.0088, .0046), (.0092, .0075), (.0080, .0104), (.0050, .0119), (0, .0123)], origin=tuple(p + k * .0002), axis=tuple(k), seg=36, mat="rubber", asm=body)
        rib = [(0, 0)] + [q for i in range(6) for q in ((.0050, .0004 + i * .0030), (.0064, .0010 + i * .0030), (.0050, .0024 + i * .0030))] + [(0, .0185)]
        lib.lathe(f"hood_stop_stem{s:+d}", rib, origin=tuple(p - k * .0197), axis=tuple(k), seg=28, mat="rubber", asm=body)


# ------------------------------------------------------------------------------------------------ engine lid
LID_PIVOT = (2.5270, .9120)                                 # axis of the engine lid: ahead of the gap, under the cowl [F BaT-165 nos. 248-255]; found by turning the lid to 60 deg without touching the body


def lid_hinges(lid):
    """803-05/13, 14: pressed V-shaped arms, the V reaches under the gutter of the body [S, F BaT-165 nos. 248-255]. The flange lies outboard on the side rail of the lid,
    two M6 screws; the left arm carries in front of the axis the lug of the gas spring 803-05/26, which runs forward under the roof of the engine bay."""
    src = K.skin("B")
    body = next(x for x in lib.ASSEMBLIES if x.key == "body_shell")
    y, t = .4418, .0025                                                                      # middle of the web; the edge is turned inboard, the flange outboard
    px, pz = piv = LID_PIVOT
    top = lambda x, y_=y: under(src, x, y_, .0190)                                           # noqa: E731  face of the lid's side rail
    x0, x1 = 2.6580, 2.8000                                                                  # front screw 15-20 mm behind the front edge of the lid [F BaT-165 no. 249]
    U = [(x, top(x)) for x in np.linspace(x0, x1, 9)]
    at = lambda q: [(px + a / 1000, pz + b / 1000) for a, b in q]                            # noqa: E731  millimetres from the axis
    FORM = {"L": at([(-6, 14), (6, 14), (13, 6), (13, -10), (33, -110), (50, -120), (67, -109), (90, -91), (110, -65), (122, -36)]) + U
            + at([(277, -80), (271, -92), (218, -113), (150, -127), (98, -141), (66, -148), (48, -143), (-41, -61), (-56, -58), (-60, -46), (-54, -34), (-14, 5)]),
            "R": at([(-6, 14), (6, 14), (13, 6), (14, -10), (34, -110), (50, -120), (67, -109), (90, -91), (110, -65), (122, -36)]) + U
            + at([(277, -80), (271, -92), (218, -100), (158, -92), (112, -92), (68, -129), (50, -138), (30, -134), (15, -120), (-14, -6), (-13, 6)])}
    for sd, s, nm in SIDES:
        a = Asm("lid_hinge_" + sd, f"Engine lid hinge, {nm}", "body", parent=lid, out=(0, 0, -1))
        P = np.array(lib.fillet2d(FORM[sd], .0070, 4))
        rim = lambda Q: np.where((Q[:, 0] > x0 + .004) & (Q[:, 0] < x1 + .001) & (Q[:, 1] > np.array([top(x) for x in Q[:, 0]]) - .0015), s * (y - t / 2 - .0015), s * (y - .0100))      # noqa: E731,B023
        w = tray("lid_hinge_web_" + sd, P, t, s * (y + t / 2), rim, INNER, a)
        hole = lambda q, r: lib.prism("k", lib.fillet2d(at(q), r, 5), "XZ", *sorted((s * (y - .02), s * (y + .02))), bevel=0)                                # noqa: E731,B023
        wide = [(146, -32), (214, -63), (210, -90), (150, -90)] if sd == "L" else [(145, -30), (214, -63), (206, -80), (150, -70)]
        cut = [hole(wide, .008), lib.cyl("k", (px, s * (y - .02), pz), (px, s * (y + .02), pz), .0052, seg=24)]
        if sd == "L":
            cut += [hole([(-9, -34), (5, -34), (19, -90), (5, -90)], .0068), lib.cyl("k", (px - .047, -y - .02, pz - .047), (px - .047, -y + .02, pz - .047), .0043, seg=20)]
        T.safe_cut(w, cut)
        # flange on the lid, two M6 socket screws 803-05/20 with washers
        yo = lambda x: .4600 - .0040 * np.clip((x - 2.74) / .05, 0, 1)                      # noqa: E731
        fl = lib.loft("lid_hinge_flange_" + sd, [[(x, s * (y + t / 2 - .0006), z), (x, s * yo(x), top(x, yo(x))), (x, s * yo(x), top(x, yo(x)) - t), (x, s * (y + t / 2 - .0006), z - t)] for x, z in U],
                      mat=INNER, asm=a)
        yb = .4510
        for k, x in enumerate((2.6720, 2.7840)):
            n = Vector((-(top(x + .004, yb) - top(x - .004, yb)) / .008, 0, 1)).normalized()
            p = Vector((x, s * yb, top(x, yb)))
            T.safe_cut(fl, [lib.cyl("k", p - n * .02, p + n * .01, .0032, seg=16)], keep=.3)
            q = p - n * (t + .0002)
            T.allen(f"lid_hinge_screw_{sd}{k}", q, -n, .0050, a, mat=STEEL, h=.0060, washer=.0078, L=.0110)
        lib.ring("lid_hinge_eye_" + sd, (px, s * (y - .005), pz), (px, s * (y + .005), pz), .0110, .0050, seg=24, mat=INNER, asm=a)
        lib.cyl("lid_hinge_bolt_" + sd, (px, s * (y - .0085), pz), (px, s * (y + .0125), pz), .0050, seg=16, mat=STEEL, asm=a)
        hexhead("lid_hinge_nut_" + sd, (px, s * (y - .0085), pz), (0, -s, 0), .013, a, washer=.0085)
        web("lid_bracket_" + sd, at([(-32, 15), (48, 18), (20, -12), (9, -20), (-9, -20), (-19, -12)]), s * (y + .0070), s * (y + .0095), body, r=.004,
            holes=[[(px + .0052 * math.cos(q), pz + .0052 * math.sin(q)) for q in np.linspace(0, 2 * math.pi, 20, endpoint=False)]])
        # 803-05/26. For cars with the condenser on the lid the table gives two springs 911 512 331 02, but no mount for the second: plate 15 for the right arm belongs to the
        # rear spoiler (M473), and where the mirrored spring would run stands the carbon canister. One is built, like on the figure.
        if sd == "L":
            ys = y + .0140                                                                   # the spring stands outboard of the arm, spacer 803-05/28 between them
            q0, q1 = (px - .0470, s * ys, pz - .0470), (2.3030, s * ys, .8420)
            g = gas_spring("lid_spring", "Engine lid gas spring", q0, q1, -s, parent=lid, out=(0, 0, -1), body=.1250)
            lib.ring("lid_spring_spacer", (q0[0], s * (y + .0016), q0[2]), (q0[0], s * (ys - .0042), q0[2]), .0130, .0042, seg=24, mat=STEEL, asm=g)
            lib.cyl("lid_spring_shank", (q0[0], s * (y - .0048), q0[2]), (q0[0], s * (ys - .0070), q0[2]), .0040, seg=16, edge=.0008, mat=STEEL, asm=g)
            web("lid_spring_bracket", [(2.2785, .8380), (2.2885, .8580), (2.3055, .8835), (2.3165, .8500), (2.3135, .8320), (2.3000, .8290)], s * (ys - .0070), s * (ys - .0045), body, r=.005,
                holes=[[(q1[0] + .0042 * math.cos(q), q1[2] + .0042 * math.sin(q)) for q in np.linspace(0, 2 * math.pi, 16, endpoint=False)]])
        lid_drain(lid, sd, s, nm, fl, top)


def lid_drain(lid, sd, s, nm, flange, top):
    """Flat black hose on a stub in the lid's side rail, ahead of the rear screw; outboard of the arm, through its window and down into the gutter
    [F BaT-162 nos. 215-217, BaT-165 nos. 268, 280, both sides]. Not in the catalogue; size after the screw head beside it, lower end [E]."""
    from .fuel_tank import fine
    a = Asm("lid_drain_" + sd, f"Engine lid drain hose, {nm}", "body", parent=lid, out=(0, s * .2, -1))
    x, y = 2.7610, .4488
    z = top(x, y)
    d = Vector((-.47, 0, -.88)).normalized()
    p = Vector((x, s * y, z))
    T.safe_cut(flange, [lib.cyl("k", p - d * .012, p + d * .012, .0043, seg=20)], keep=.3)
    lib.ring(f"lid_drain_{sd}_stub", p + d * .0004, p + d * .0130, .0040, .0031, seg=24, mat=STEEL, asm=a)
    K = [(p + d * .0045, .0053, .0053), (p + d * .0120, .0053, .0053), ((2.7480, .4484, .8385), .0080, .0038), ((2.7330, .4482, .8400), .0100, .0024), ((2.7160, .4478, .8490), .0100, .0022),
         ((2.6990, .4418, .8560), .0100, .0022), ((2.6830, .4300, .8605), .0100, .0022), ((2.6600, .4150, .8640), .0100, .0022), ((2.6300, .4010, .8600), .0100, .0022), ((2.6020, .3890, .8420), .0100, .0022)]
    P = [np.array(q[0], float) * ((1, 1, 1) if i < 2 else (1, s, 1)) for i, q in enumerate(K)]
    C = np.array(fine([Vector(q) for q in P], .003, 2))
    u = np.r_[0, np.cumsum(np.linalg.norm(np.diff(C, axis=0), axis=1))]
    uk = [u[int(np.argmin(np.linalg.norm(C - q, axis=1)))] for q in P]
    hw, ht = np.interp(u, uk, [q[1] for q in K]), np.interp(u, uk, [q[2] for q in K])
    D = np.gradient(C, u, axis=0)
    D /= np.linalg.norm(D, axis=1)[:, None]
    rows = {0: [], 1: []}
    lean = np.interp(u, (uk[1], uk[3]), (0, 1))[:, None]                                     # the flat side turns from the stub to upright
    for c, e, w, h, k in zip(C, D, hw, ht, (1 - lean) * np.array((.88, 0, -.47)) + lean * np.array((0, 0, -1.))):
        k = k - e * (k @ e)
        k /= np.linalg.norm(k)
        m = np.cross(e, k)
        for i, g in ((0, 0.), (1, .0013)):
            r, f = max(h - g, .0004), w - h
            Q = [(math.copysign(f, math.cos(q)) * (abs(math.cos(q)) > 1e-6) + r * math.cos(q), r * math.sin(q)) for q in np.linspace(0, 2 * math.pi, 28, endpoint=False) + math.pi / 28]
            rows[i].append([tuple(c + k * b0 + m * b1) for b0, b1 in Q])
    ob = lib.loft(f"lid_drain_{sd}_hose", rows[0] + rows[1][::-1] + rows[0][:1], mat="rubber", asm=a, cap=False)
    bm = bmesh.new()
    bm.from_mesh(ob.data)
    bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=1e-6)
    bm.to_mesh(ob.data)
    bm.free()


def lid_lock(lid):
    """803-05/31 upper part (L65 H75) and /35 lower part (103 x 70 x 30) with the return spring /38; buffers /30."""
    src = K.skin("B")
    body = next(x for x in lib.ASSEMBLIES if x.key == "body_shell")
    a = Asm("lid_lock_upper", "Engine lid lock, upper part", "body", parent=lid, out=(0, 0, -1))
    # both parts stand square to the lock panel: the lid swings in along this line
    from .tub import LOCK, LOCK_TILT
    x, z0 = 0.0, 0.0
    old = set(bpy.data.objects)
    n = Vector((math.sin(LOCK_TILT), 0, math.cos(LOCK_TILT)))
    fr = []
    for d, e in ((-.0125, 0), (.0125, 0), (0, .031), (0, -.031)):                           # distance to the lid's inner frame along the pin
        t = .02
        for _ in range(8):
            q = Vector(LOCK) + n * t + Vector((math.cos(LOCK_TILT) * d, e, -math.sin(LOCK_TILT) * d))
            t += (under(src, q.x, q.y, .0185) - q.z) * math.cos(LOCK_TILT)
        fr.append(t)
    zf = min(fr) - .0010
    P = lib.fillet2d([(x - .013, -.0325), (x + .013, -.0325), (x + .013, .0325), (x - .013, .0325)], .0125, 6)
    lib.prism("lid_lock_flange", P, "XY", zf - .0030, zf, mat=STEEL, asm=a, bevel=.0006)
    lib.cyl("lid_lock_pin", (x, 0, -.0160), (x, 0, zf - .003), .0060, seg=20, edge=.002, mat=STEEL, asm=a)
    lib.cyl("lid_lock_collar", (x, 0, .0080), (x, 0, .0120), .0110, seg=24, edge=.001, mat=STEEL, asm=a)
    lib.spring("lid_lock_spring", (x, 0, .0120), .0095, .0011, zf - .0030 - .0120, turns=5, mat=STEEL, asm=a)
    for s in (-1, 1):
        hexhead(f"lid_lock_bolt{s:+d}", (x, s * .0230, zf - .0030), (0, 0, -1), .010, a, washer=.0068)
    b = Asm("lid_lock_lower", "Engine lid lock, lower part", "body", out=(0, 0, 1))
    P = lib.fillet2d([(x - .044, -.0515), (x + .026, -.0515), (x + .026, .0515), (x - .044, .0515)], .006, 5)
    lib.prism("lid_latch_plate", P, "XY", -.0060, -.0040, holes=[lib.circle2d(x, 0, .0170)[::-1]], mat=STEEL, asm=b, bevel=.0005)
    lib.lathe("lid_latch_ring", [(.0125, -.0010), (.0150, .0030), (.0200, .0044), (.0236, .0030), (.0246, -.0010), (.0246, -.0041), (.0230, -.0041), (.0225, 0), (.0200, .0026), (.0160, .0012), (.0140, -.0030), (.0140, -.0100), (.0125, -.0100)], origin=(x, 0, 0), axis=(0, 0, 1), seg=44, closed=True, mat="zinc_yellow", asm=b)
    lib.box("lid_latch_slide", x - .040, x + .004, -.0300, .0300, -.0145, -.0105, mat=STEEL, asm=b, bevel=.0006)
    lib.boolean_cut(b.parts[-1], [lib.cyl("k", (x + .0008, 0, -.03), (x + .0008, 0, .0), .0068, seg=24, bevel=0)])
    for s in (-1, 1):
        hexhead(f"lid_latch_bolt{s:+d}", (x, s * .0400, .0002), (0, 0, 1), .010, b, washer=.0068)
        lib.cyl(f"lid_latch_shank{s:+d}", (x, s * .0400, .0004), (x, s * .0400, -.0110), .0030, seg=14, mat=STEEL, asm=b)
        lib.box(f"lid_latch_guide{s:+d}", x - .036, x + .010, s * .0318 - .0014, s * .0318 + .0014, -.0160, -.0058, mat=STEEL, asm=b, bevel=.0004)
    lib.spring("lid_latch_spring", (x - .030, .0360, -.0125), .0040, .0008, .045, turns=14, axis=(0, 1, 0), mat=STEEL, asm=b)
    M = Matrix.Translation(LOCK) @ Matrix.Rotation(LOCK_TILT, 4, "Y")
    for o in set(bpy.data.objects) - old:
        if o.type == "MESH":
            o.data.transform(M)
    for s in (-1, 1):
        # hollow rubber buffer 26 x 31, grooved at its upper end [803-05/30], through the inner sheet in the rear corners of the lid [place F: BaT-165 nos. 252, 268];
        # drawn pressed: 11 mm to the body below the closed lid and 12 of the 13 mm between the sheets [E]
        n = np.array([-.614, -.231 * s, -.755])
        n /= np.linalg.norm(n)
        p = np.array([3.1250, s * .3820, .6513]) + n * .0008
        lib.lathe(f"lid_buffer{s:+d}", [(.0060, 0), (.0130, 0), (.0130, .0022), (.0124, .0028), (.0130, .0034), (.0130, .0092), (.0118, .0106), (0, .0106), (0, .0080), (.0060, .0080)], origin=tuple(p), axis=tuple(n), seg=40, mat="rubber", asm=a)
        lib.lathe(f"lid_buffer{s:+d}_pass", [(.0060, .0002), (.0118, .0002), (.0118, -.0032), (.0128, -.0036), (.0128, -.0056), (.0121, -.0062), (.0128, -.0068), (.0128, -.0104), (.0118, -.0116), (.0060, -.0116)], origin=tuple(p), axis=tuple(n), seg=40, closed=True, mat="rubber", asm=a)
    # nuts of the grille 803-05/8...12 on their rubber bases, inside the lid frame: two at each end [F BaT-162 no. 217, BaT-165 no. 279], one in the middle of
    # the front edge [F no. 279], the sixth out of sight behind bracket 813-55/4 [E]; the end ones also hold the cover plates 813-55/9
    for k, (gx, gy) in enumerate(((2.7300, -.382), (2.6795, 0), (2.7300, .382), (2.8880, -.379), (2.9250, 0), (2.8880, .379))):
        p, n = _pt(src, gx, abs(gy), "XY")
        n = n * [1, 1 if gy >= 0 else -1, 1]
        p = np.array([gx, gy, p[2]]) - n * (.0193 if gy else .0182)
        lib.cyl(f"grille_base{k}", tuple(p), tuple(p - n * .0034), .0085, seg=24, edge=.001, mat="rubber", asm=lid)
        hexhead(f"grille_nut{k}", p - n * .0034, -n, .008, lid, washer=.0075)


def build():
    by = {a.key: a for a in lib.ASSEMBLIES}
    hood_hinges(by["hood"])
    hood_lock(by["hood"])
    lid_hinges(by["engine_lid"])
    lid_lock(by["engine_lid"])
