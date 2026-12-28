"""Porsche 911 SC (1983): forged alloy wheels 6J x 16 and 7J x 16, tyres 205/55 and 225/50, nuts, hub caps, folding spare, compressor.

Catalogue section 601-00. Outline of the face is measured on straight side photos (rim flange = 445 mm): black centre 340, nuts on 130,
spokes 13.5 degrees to each side, windows between radii 95 and 159. Depths follow from the rim offsets (36 and 23.3 mm).
A wheel is described in its own axes: r, angle, h - along the axis outward from the tyre's middle plane.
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
from .body import crest

BLACK, LIP = "fuchs_black", "fuchs_lip"
R_LIP = .2225
STUDS = [math.pi / 2 + 2 * math.pi * k / 5 for k in range(5)]
TD = .0075                                                   # depth of the tread


def ss(t):
    t = np.clip(t, 0, 1)
    return t * t * (3 - 2 * t)


# ------------------------------------------------------------------------------------------------ rim
def face_height(r, th):
    """Height of the spokes' face over the mounting face."""
    d = np.mod(th - math.pi / 2 - math.pi / 5, 2 * math.pi / 5)
    d = np.minimum(d, 2 * math.pi / 5 - d)
    v = r * np.sin(d)
    F = np.interp(r, [.0355, .0455, .0525, .085, .096, .158, .165, .172], [.0330, .0330, .0190, .0190, .0165, .0165, .0145, .0145])
    Q = np.interp(r, [.0355, .0460, .0600, .1480, .1535, .1630], [.0330, .0335, .0345, .0372, .0360, .0145])
    vt = r * math.sin(math.radians(13.5))
    bw = np.interp(r, [.046, .10, .15], [.0050, .0090, .0135])
    m = ss(1 - (v - vt) / bw)
    dish = .0024 * (1 - np.clip(v / vt, 0, 1) ** 4) * ss((r - .055) / .03) * ss((.152 - r) / .02)
    return F + (np.maximum(Q, F) - dish - F) * m


def spider(name, P, M, asm):
    """Forged centre: front and back surfaces, five windows, seats of the nuts; hub ring and five machined pads behind."""
    r = np.concatenate([np.linspace(.0358, .0550, 10)[:-1], np.linspace(.0550, .1400, 26)[:-1], np.linspace(.1400, .1712, 17)])
    th = np.linspace(0, 2 * math.pi, 420, endpoint=False)
    R, A = np.meshgrid(r, th, indexing="ij")
    h = face_height(R, A)
    bm = bmesh.new()
    g = [[[bm.verts.new(P(R[i, j], A[i, j], M + h[i, j] - q)) for j in range(len(th))] for i in range(len(r))] for q in (0, .0068)]
    n, m = len(r), len(th)
    for i in range(n - 1):
        for j in range(m):
            k = (j + 1) % m
            bm.faces.new((g[0][i][j], g[0][i + 1][j], g[0][i + 1][k], g[0][i][k]))
            bm.faces.new((g[1][i][k], g[1][i + 1][k], g[1][i + 1][j], g[1][i][j]))
    for i in (0, n - 1):
        for j in range(m):
            k = (j + 1) % m
            bm.faces.new((g[0][i][j], g[0][i][k], g[1][i][k], g[1][i][j]))
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    ob = lib.obj_from_bm(name, bm, mat=BLACK, asm=asm, smooth=50)
    cut = []
    ax = Vector(P(0, 0, 1)) - Vector(P(0, 0, 0))
    for t in STUDS:
        ex, ey = Vector(P(1, t, 0)) - Vector(P(0, t, 0)), Vector(P(1, t + math.pi / 2, 0)) - Vector(P(0, 0, 0))
        w = [(.0965, -.0095, .0085)] + [(.1590 * math.cos(q), .1590 * math.sin(q), .0125 if abs(abs(q) - .245) < 1e-6 else 0) for q in np.linspace(-.245, .245, 11)] + [(.0965, .0095, .0085)]
        cut.append(T.pl("cw", lib.fillet2d(w, .010, 6), P(0, 0, M), ex, ey, -.02, .06, n=ax, bevel=0))
        cut.append(lib.lathe("ch", [(0, -.01), (.0080, -.01), (.0080, .0125), (.0145, .0185), (.0145, .05), (0, .05)], origin=P(.065, t, M), axis=ax, seg=32))
        q = [(.0420, -.0135, .003), (.0790, -.0205, .010), (.0850, 0, .012), (.0790, .0205, .010), (.0420, .0135, .003)]
        T.pl(name + f"_pad{t:.1f}", lib.fillet2d(q, .008, 5), P(0, 0, M), ex, ey, 0, .0140, n=ax, holes=[(.065, 0, .0080)], mat="alu", asm=asm, bevel=.0010)
    lib.boolean_cut(ob, cut)
    lib.lathe(name + "_hub", [(.0358, 0), (.0480, 0), (.0510, .004), (.0510, .0170), (.0458, .0310), (.0358, .0310)], origin=P(0, 0, M), axis=ax, seg=72, closed=True, mat="alu", asm=asm)
    return ob


def rim(name, P, M, HW, asm):
    a = M + .0145
    prof = [(.1698, a - .0012), (.1716, a - .0012), (.1718, a + .0030), (.1728, a + .0040), (.1742, a + .0040), (.1752, a + .0034), (.1775, a + .0055),
            (.2025, HW - .0085), (.2040, HW - .0066), (.2050, HW - .0040), (.2085, HW - .0005), (.2135, HW + .0050), (.2165, HW + .0086), (.2195, HW + .0098), (.2218, HW + .0090), (R_LIP, HW + .0070), (R_LIP, HW + .0050),
            (.2195, HW + .0020), (.2120, HW), (.2055, HW - .0008), (.2036, HW - .0040), (.2022, HW - .0230), (.1990, HW - .0265), (.1895, min(HW - .0380, a - .004)), (.1885, a - .012),
            (.1885, -HW + .046), (.2005, -HW + .0270), (.2022, -HW + .0220), (.2036, -HW + .0040), (.2055, -HW + .0008), (.2120, -HW), (.2195, -HW - .0020), (R_LIP, -HW - .0050), (R_LIP, -HW - .0070), (.2210, -HW - .0088),
            (.2165, -HW - .0080), (.2095, -HW + .0010), (.2010, -HW + .0060), (.1975, -HW + .0240), (.1850, -HW + .0430), (.1840, -HW + .0500), (.1838, a - .0180), (.1800, a - .0105), (.1698, a - .0085)]
    ob = lib.lathe(name, prof, origin=P(0, 0, 0), axis=Vector(P(0, 0, 1)) - Vector(P(0, 0, 0)), seg=180, closed=True, mat=BLACK, asm=asm, smooth=32)
    o, d = Vector(P(0, 0, 0)), (Vector(P(0, 0, 1)) - Vector(P(0, 0, 0))).normalized()
    lib.set_mat_faces(ob, LIP, lambda c: (c - o).dot(d) > a + .0036 and (c - o - d * (c - o).dot(d)).length > .1741)
    return ob


# ------------------------------------------------------------------------------------------------ tyre
def tyre_half(R, W, HW):
    e, w = HW + .0105, W / 2
    return [(.2036, HW - .0225), (.2040, HW - .0060), (.2070, HW - .0022), (.2120, HW - .0012), (.2195, HW + .0006), (.2232, HW + .0040), (.2262, e - .0010), (.2300, e + .0004), (.2335, e - .0003), (.2420, e + .52 * (w - e)),
            (.2550, e + .90 * (w - e)), (.2670, w), (.2810, w - .0010), (.2920, w - .0042), (.3000, w - .0088), (R - .0110, w - .0135), (R - .0088, w - .0220), (R - TD - .0004, w - .0460), (R - TD, 0)]


def wall_h(H, r):
    k = next(i for i, q in enumerate(H) if q[0] > .24)
    return float(np.interp(r, [q[0] for q in H[k - 1:-4]], [q[1] for q in H[k - 1:-4]]))


def text_mesh(body, size, cache={}):
    if (body, size) not in cache:
        cu = bpy.data.curves.new("wheel_text", "FONT")
        cu.body, cu.size, cu.extrude, cu.align_x, cu.resolution_u = body, size, .5, "CENTER", 3
        ob = bpy.data.objects.new("wheel_text", cu)
        bpy.context.scene.collection.objects.link(ob)
        dg = bpy.context.evaluated_depsgraph_get()
        dg.update()
        me = bpy.data.meshes.new_from_object(ob.evaluated_get(dg))
        cache[body, size] = [tuple(v.co) for v in me.vertices], [tuple(p.vertices) for p in me.polygons]
        bpy.data.objects.remove(ob)
        bpy.data.curves.remove(cu)
        bpy.data.meshes.remove(me)
    return cache[body, size]


def lettering(bm, P, H, body, size, r0, phi, turn, up=.0011):
    """Raised letters on the outer sidewall, readable from outside; turn = 1 or -1 is the direction of reading in the wheel's angle."""
    V, F = text_mesh(body, size)
    new = []
    for x, y, z in V:
        r = r0 + y
        new.append(bm.verts.new(P(r, phi + turn * x / (r0 + size * .36), wall_h(H, r) + (up if z > 0 else -.0010))))
    for f in F:
        try:
            bm.faces.new([new[i] for i in f])
        except ValueError:
            pass


def tyre(name, P, R, W, HW, asm, size, turn, letters=True):
    H = tyre_half(R, W, HW)
    o, d = P(0, 0, 0), Vector(P(0, 0, 1)) - Vector(P(0, 0, 0))
    lib.lathe(name, [(r, -h) for r, h in H] + [(r, h) for r, h in reversed(H[:-1])], origin=o, axis=d, seg=180, closed=True, mat="tyre", asm=asm, smooth=50)
    k = W / .205
    cr = lambda h: float(np.interp(abs(h), [q[1] for q in reversed(H[-8:])], [q[0] for q in reversed(H[-8:])]))         # noqa: E731
    w = W / 2
    depth = lambda h: TD * (1 - .80 * float(ss((abs(h) - w + .030) / .022)))                                          # noqa: E731
    bm = bmesh.new()

    def block(s0, h0, h1, wd, slant, n):
        """Tread block: s0 - place along the circumference, from h0 to h1 across, wd long, edges slanted."""
        rings = []
        for h in np.linspace(h0, h1, n):
            s = s0 + slant * (h - h0)
            rb, rt = cr(h) - .0012, cr(h) + depth(h)
            rings.append([bm.verts.new(P(q, (s + e) / R, h)) for q, e in ((rb, -wd / 2), (rb, wd / 2), (rt, wd / 2 - .0004), (rt, 0), (rt, -wd / 2 + .0004))])
        for A, B in zip(rings[:-1], rings[1:]):
            for i in range(5):
                j = (i + 1) % 5
                bm.faces.new((A[i], A[j], B[j], B[i]))
        bm.faces.new(rings[0])
        bm.faces.new(rings[-1])
    N = 58
    p = 2 * math.pi * R / N
    for i in range(N):
        for sg in (-1, 1):
            block(i * p + (0 if sg > 0 else p / 2), sg * .0225 * k, sg * .0490 * k, p - .0036, .42, 4)
            block(i * p + (p * .3 if sg > 0 else p * .8), sg * .0580 * k, sg * (w - .0092), p - .0042, .16, 8)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    lib.obj_from_bm(name + "_tread", bm, mat="tyre", asm=asm, smooth=35)
    r0 = R - TD - .001
    lib.lathe(name + "_rib", [(r0, -.0140 * k), (R - .0004, -.0134 * k), (R, -.0126 * k), (R, .0126 * k), (R - .0004, .0134 * k), (r0, .0140 * k)], origin=o, axis=d, seg=180, closed=True, mat="tyre", asm=asm, smooth=40)
    for sg in (-1, 1):
        for q0, q1, up in ((.2405, .2415, .0006), (.2440, .2448, .0005), (.2880, .2890, .0006), (.2960, .2972, .0007)):
            lib.lathe(f"{name}_line{sg}{q0:.3f}", [(q0, sg * (wall_h(H, q0) - .001)), (q0, sg * (wall_h(H, q0) + up)), (q1, sg * (wall_h(H, q1) + up)), (q1, sg * (wall_h(H, q1) - .001))], origin=o, axis=d, seg=180, closed=True, mat="tyre",
                      asm=asm, smooth=40)
    if letters:
        bm = bmesh.new()
        lettering(bm, P, H, "ROKKO", .0270, .2560, math.pi / 2, turn)
        lettering(bm, P, H, "STRADA 55" if "55" in size else "STRADA 50", .0200, .2590, -math.pi / 2, turn)
        lettering(bm, P, H, size, .0110, .2630, math.radians(12), turn)
        lettering(bm, P, H, "RADIAL  TUBELESS", .0085, .2640, math.radians(168), turn)
        lettering(bm, P, H, size, .0110, .2630, math.radians(206), turn)
        lettering(bm, P, H, "STEEL BELTED", .0085, .2640, math.radians(-26), turn)
        bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
        lib.obj_from_bm(name + "_letters", bm, mat="tyre", asm=asm, smooth=30)


def valve(name, p, d, asm, L=.034):
    lib.lathe(name, [(0, -.008), (.0082, -.008), (.0092, -.0010), (.0088, .0010), (.0066, .0030), (.0058, .0060), (.0053, L * .60), (.0050, L * .62), (0, L * .62)], origin=p, axis=d, seg=24, mat="rubber", asm=asm)
    lib.cyl(name + "_cap", T.along(p, d, L * .60), T.along(p, d, L), .0046, seg=18, edge=.0010, mat="plastic_black", asm=asm)


# ------------------------------------------------------------------------------------------------ road wheels
def road_wheel(pos, xc, y_hub, spec, R, W, size, nm, k_valve):
    s = -1 if pos[1] == "L" else 1
    M = spec["et"]
    HW = spec["j"] * .0254 / 2
    yc = y_hub - M
    P = lambda r, t, h: (xc + r * math.cos(t), s * (yc + h), C.Z_AXLE + r * math.sin(t))                                 # noqa: E731
    ax = Vector((0, s, 0))
    a = Asm("wheel_" + pos, f"Alloy wheel {spec['j']:g}J x 16, {nm}", "wheels", info={"Tyre": size, "Offset": f"{M * 1000:g} mm"}, out=(0, s, 0))
    spider("spider_" + pos, P, M, a)
    rim("rim_" + pos, P, M, HW, a)
    tyre("tyre_" + pos, P, R, W, HW, a, size, s)
    # rubber valve in the polished part, balance weight inside
    t = STUDS[k_valve]
    h0, h1 = M + .0200, HW - .0085
    q = np.interp(.189, [.1775, .2025], [h0, h1])
    n = Vector((-(h1 - h0), .0250)).normalized()                                                              # r, h
    d = Vector(P(1, t, 0)) - Vector(P(0, t, 0))
    valve("valve_" + pos, P(.189, t, q), d * n.x + ax * n.y, a)
    arc = [(.1836 * math.cos(x), .1836 * math.sin(x)) for x in np.linspace(-.30, .30, 15)] + [(.1802 * math.cos(x), .1802 * math.sin(x)) for x in np.linspace(.30, -.30, 15)]
    T.pl("weight_" + pos, arc, P(0, 0, -.034), Vector(P(1, 2.2, 0)) - Vector(P(0, 0, 0)), Vector(P(1, 2.2 + math.pi / 2, 0)) - Vector(P(0, 0, 0)), -.0095, .0095, n=ax, mat="zinc", asm=a, bevel=.0008)
    # 5 hub cap: clips, dished face, coat of arms
    c = Asm("hub_cap_" + pos, "Hub cap, " + nm, "wheels", parent=a, out=(0, s, 0))
    o = P(0, 0, M)
    lib.lathe("cap_" + pos, [(0, .0382), (.0300, .0380), (.0318, .0384), (.0326, .0396), (.0340, .0400), (.0370, .0398), (.0392, .0385), (.0400, .0362), (.0400, .0338), (.0350, .0336), (.0350, .0200), (.0335, .0200), (.0335, .0355), (0, .0355)], origin=o, axis=ax,
              seg=72, mat=BLACK, asm=c)
    crest(c, np.array(P(0, 0, M + .0381)), np.array([s, 0, 0.]), np.array([0, 0, 1.]), np.array([0, s, 0.]), .0215, .0160, pre=f"cap_{pos}_", k0=.45, pad=False)
    # 4 wheel nuts: ball seat, closed hexagon
    b = Asm("wheel_nuts_" + pos, "Wheel nuts, " + nm, "wheels", parent=a, info={"Quantity": "5", "Size": "M 14 x 1.5"}, out=(0, s, 0))
    for k, t in enumerate(STUDS):
        o = P(.065, t, M)
        lib.lathe(f"nut_seat_{pos}{k}", [(.0074, .0105), (.0092, .0112), (.0125, .0142), (.0142, .0178), (.0142, .0198), (.0074, .0198)], origin=o, axis=ax, seg=36, closed=True, mat=BLACK, asm=b)
        lib.cyl(f"nut_hex_{pos}{k}", T.along(o, ax, .0197), T.along(o, ax, .0392), .0110, seg=6, edge=.0012, mat=BLACK, asm=b)
        lib.lathe(f"nut_dome_{pos}{k}", [(.0088, .0390), (.0080, .0406), (.0052, .0420), (0, .0425)], origin=o, axis=ax, seg=28, mat=BLACK, asm=b)
    return a


# ------------------------------------------------------------------------------------------------ 7 emergency wheel, 8 compressor
SPARE = (-.3950, .1565, .4300)
TILT = math.radians(8)


def spare():
    a = Asm("spare_wheel", "Folding spare wheel", "wheels", info={"Size": "165-15"}, out=(-.2, 0, 1))
    o = Vector(SPARE)
    ax = Vector((-math.sin(TILT), 0, math.cos(TILT)))
    ex, ey = Vector((math.cos(TILT), 0, math.sin(TILT))), Vector((0, 1, 0))
    P = lambda r, t, h: tuple(o + (ex * math.cos(t) + ey * math.sin(t)) * r + ax * h)                                # noqa: E731
    HW = 5.5 * .0254 / 2
    SV = "wheel_silver"
    prof = [(.1500, .0180), (.1640, .0200), (.1720, .0280), (.1760, .0420), (.1800, HW - .0220), (.1862, HW - .0120), (.1880, HW - .0030), (.1960, HW + .0010), (.2010, HW + .0060), (.2040, HW + .0078), (.2075, HW + .0072), (.2080, HW + .0050),
            (.2050, HW + .0020), (.1970, HW - .0020), (.1905, HW - .0040), (.1890, HW - .0200), (.1790, .0250), (.1700, .0050), (.1700, -.0300), (.1890, -HW + .0200), (.1905, -HW + .0040), (.1970, -HW + .0020), (.2050, -HW - .0020), (.2080, -HW - .0050),
            (.2075, -HW - .0072), (.2040, -HW - .0078), (.1960, -HW - .0010), (.1880, -HW + .0030), (.1862, -HW + .0220), (.1672, -.0290), (.1672, .0080), (.1620, .0165), (.1500, .0150)]
    lib.lathe("spare_rim", prof, origin=o, axis=ax, seg=144, closed=True, mat=SV, asm=a, smooth=35)
    disc = [(.0370, .0070), (.0420, .0060), (.0500, .0052), (.0830, .0052), (.0880, .0070), (.0930, .0170), (.0990, .0230), (.1060, .0245), (.1290, .0232), (.1350, .0205), (.1420, .0185), (.1520, .0183)]
    dk = lib.lathe("spare_disc", disc + [(r, h - .0032) for r, h in reversed(disc)], origin=o, axis=ax, seg=144, closed=True, mat=SV, asm=a, smooth=35)
    cut = []
    for k in range(10):
        t = 2 * math.pi * (k + .5) / 10
        u, v = ex * math.cos(t) + ey * math.sin(t), ey * math.cos(t) - ex * math.sin(t)
        cut.append(T.pl("sc", lib.fillet2d([(.1105, -.0240, .0068), (.1245, -.0240, .0068), (.1245, .0240, .0068), (.1105, .0240, .0068)], .0068, 6), o, u, v, -.01, .05, n=ax, bevel=0))
    for t in STUDS:
        cut.append(lib.cyl("sh", P(.065, t, -.02), P(.065, t, .03), .0098, seg=28))
    lib.boolean_cut(dk, cut)
    for k, t in enumerate(STUDS):
        lib.lathe(f"spare_seat{k}", [(.0076, .0030), (.0098, .0045), (.0122, .0066), (.0122, .0052), (.0098, .0020), (.0076, .0015)], origin=P(.065, t, 0), axis=ax, seg=28, closed=True, mat=SV, asm=a)
    # tyre folded onto the rim
    half = [(.1900, HW - .0190), (.1912, HW - .0060), (.1980, HW - .0028), (.2060, HW + .0008), (.2110, HW + .0055), (.2150, HW + .0080), (.2210, HW + .0060), (.2280, HW - .0010), (.2345, HW - .0110), (.2390, HW - .0230), (.2425, HW - .0360), (.2440, .0160), (.2440, 0)]
    lib.lathe("spare_tyre", [(r, -h) for r, h in half] + [(r, h) for r, h in reversed(half[:-1])], origin=o, axis=ax, seg=160, closed=True, mat="tyre", asm=a, smooth=50)
    for k, h in enumerate((-.036, -.018, 0, .018, .036)):
        r = float(np.interp(abs(h), [.016, HW - .036, HW - .023], [.2440, .2425, .2390]))
        lib.lathe(f"spare_tread{k}", [(r - .002, h - .0070), (r + .0026, h - .0062), (r + .0026, h + .0062), (r - .002, h + .0070)], origin=o, axis=ax, seg=144, closed=True, mat="tyre", asm=a)
    H = [(.2110, HW + .0055), (.2150, HW + .0080), (.2210, HW + .0060), (.2280, HW - .0010), (.2345, HW - .0110)]
    bm = bmesh.new()
    V, F = text_mesh("165-15", .0170)
    new = []
    for x, y, z in V:
        r = .2165 + y
        new.append(bm.verts.new(P(r, math.radians(30) - x / .222, float(np.interp(r, [q[0] for q in H], [q[1] for q in H])) + (.0008 if z > 0 else -.001))))
    for f in F:
        bm.faces.new([new[i] for i in f])
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    lib.obj_from_bm("spare_letters", bm, mat="tyre", asm=a, smooth=30)
    # yellow warning stripe on the rim, valve
    for k, (t0, t1) in enumerate(((math.radians(198), math.radians(226)), (math.radians(150), math.radians(176)))):
        bm = bmesh.new()
        rows = [[bm.verts.new(P(r, t, h)) for t in np.linspace(t0, t1, 24)] for r, h in ((.1762, .0428), (.1800, HW - .0215), (.1836, HW - .0162))]
        for A, B in zip(rows[:-1], rows[1:]):
            for i in range(23):
                bm.faces.new((A[i], A[i + 1], B[i + 1], B[i]))
        bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
        bmesh.ops.solidify(bm, geom=bm.faces[:], thickness=.0006)
        lib.obj_from_bm(f"spare_stripe{k}", bm, mat="mark_yellow", asm=a, smooth=50)
    t = math.radians(188)
    valve("spare_valve", P(.1600, t, .0200), ax * .92 - (ex * math.cos(t) + ey * math.sin(t)) * .38, a)
    # 10 clamping bow, 11 wing screw, 12, 13 washers
    b = Asm("spare_clamp", "Spare wheel clamp", "wheels", parent=a, out=(0, 0, 1))
    q = math.radians(-52)
    u, v = ex * math.cos(q) + ey * math.sin(q), ey * math.cos(q) - ex * math.sin(q)
    pr = [(-.0480, .0062), (-.0430, .0062), (-.0370, .0130), (.0370, .0130), (.0430, .0062), (.0480, .0062)]
    bow = pr + [(x, h + .0024) for x, h in reversed(pr)]
    T.pl("spare_bow", [(x, h) for x, h in bow], tuple(o), u, ax, -.0140, .0140, n=v, mat="zinc_yellow", asm=b, bevel=.0004)
    top = o + ax * .0156
    lib.ring("spare_washer12", tuple(top), tuple(top + ax * .0016), .0085, .0043, seg=28, mat="zinc", asm=b)
    lib.ring("spare_washer13", tuple(o + ax * .0085), tuple(o + ax * .0128), .0100, .0043, seg=28, mat="rubber", asm=b)
    lib.cyl("spare_screw", tuple(top - ax * .0300), tuple(top + ax * .0100), .0039, seg=20, mat="zinc", asm=b)
    lib.cyl("spare_screw_hub", tuple(top + ax * .0016), tuple(top + ax * .0125), .0072, seg=24, edge=.0012, mat="zinc", asm=b)
    for k in (-1, 1):
        T.pl(f"spare_wing{k}", lib.fillet2d([(k * .0050, .0030), (k * .0050, .0110), (k * .0170, .0240), (k * .0215, .0220), (k * .0200, .0110), (k * .0120, .0030)][::k], .003, 4), tuple(top), v, ax, -.0014, .0014, n=u, mat="zinc", asm=b, bevel=.0006)
    return a


def compressor():
    """8: small electric compressor for the folding tyre; lies on the carpet behind the spare wheel, right side [E]: the box under the lid is taken by the evaporator."""
    a = Asm("compressor", "Tyre compressor, 12 V", "wheels", out=(0, 0, 1))
    x, y, z = -.0950, .2690, .4681
    PB = "plastic_black"
    # housing with an open bay for the cylinder, louvres beside it (figure)
    ob = lib.loft("compressor_case", [[(x + p, y + q, z + h) for p, q in T.rounded(a0, b0, 7, 40)] for h, a0, b0 in ((.0050, .0380, .0560), (.0070, .0400, .0580), (.0640, .0390, .0570), (.0820, .0350, .0530), (.0850, .0320, .0500))], mat=PB, asm=a, bevel=.0010)
    cut = [lib.box("k", x - .06, x - .0060, y - .0290, y + .0190, z - .01, z + .0500, bevel=0)]
    cut += [lib.box("k", x - .06, x - .0350, y + .0265, y + .0500, z + .0140 + k * .0070, z + .0175 + k * .0070, bevel=0) for k in range(7)]
    lib.boolean_cut(ob, cut)
    lib.cyl("compressor_cylinder", (x - .0220, y - .0050, z + .0060), (x - .0220, y - .0050, z + .0500), .0125, seg=32, mat="alu", asm=a)
    for k in range(6):
        lib.cyl(f"compressor_fin{k}", (x - .0220, y - .0050, z + .0120 + k * .0060), (x - .0220, y - .0050, z + .0142 + k * .0060), .0155, seg=32, edge=.0003, mat="alu", asm=a)
    lib.cyl("compressor_motor", (x - .0060, y - .0050, z + .0220), (x + .0100, y - .0050, z + .0220), .0160, seg=32, mat="steel_dark", asm=a)
    for i in (-1, 1):
        for j in (-1, 1):
            lib.cyl(f"compressor_foot{i}{j}", (x + i * .0290, y + j * .0450, z - (.0027 if j > 0 else 0)), (x + i * .0290, y + j * .0450, z + .0062), .0065, seg=20, edge=.001, mat="rubber", asm=a)
    # air hose with its chuck, cable with the plug for the cigar lighter: coiled beside the case
    for k, (yc, r, n) in enumerate(((y + .0930, .0034, 3), (y - .0990, .0026, 4))):
        g = -1 if k else 1
        pts = [(x, y + g * .0560, z + .0300), (x + .010, y + g * .0660, z + .0200)]
        for t in np.linspace(0, 2 * math.pi * n, 26 * n):
            q = .0300 + .0012 * t / math.pi
            pts.append((x + .012 + q * math.cos(t - g * 1.57), yc + q * math.sin(t - g * 1.57), z + r + .0006 - .0026 * (1 - k) + .0050 * t / (2 * math.pi)))
        lib.tube(f"compressor_lead{k}", T.smooth_path(pts[:3], 6)[:-1] + pts[2:], r, seg=12, mat="rubber_hose", asm=a)
        e, f = Vector(pts[-1]), (Vector(pts[-1]) - Vector(pts[-2])).normalized()
        lib.lathe(f"compressor_end{k}", [(0, 0), (.0060, 0), (.0068, .0060), (.0095, .0120), (.0095, .0380), (.0070, .0420), (.0050, .0500), (0, .0500)], origin=e - f * .004, axis=f, seg=24, mat=PB if k else "zinc", asm=a)
    return a


def build():
    for pos, nm, k in (("FL", "front left", 0), ("FR", "front right", 1), ("RL", "rear left", 3), ("RR", "rear right", 2)):
        if pos[0] == "F":
            road_wheel(pos, 0.0, C.Y_HUB_F, C.WHEEL_F, C.TYRE_F["r"], C.TYRE_F["w"], "205/55 VR 16", nm, k)
        else:
            road_wheel(pos, C.WHEELBASE, C.Y_HUB_R, C.WHEEL_R, C.TYRE_R["r"], C.TYRE_R["w"], "225/50 VR 16", nm, k)
    spare()
    compressor()
