"""Bodyshell of the Defender 90 station wagon (IPC p.447, 461-501, 519-521; blueprint in refs/).
Rewritten 23 December 2026 after the check in research/defender_audit.md; the shape used by the
first film is kept in scripts/defender_v1.

Aluminium panels on a steel bulkhead: bonnet, front wings, grille panel, bulkhead with
footwells, windscreen, front doors, sills, rear tub, upper body sides, roof, rear door.
"""
import math
import os
import bmesh
import bpy
from mathutils import Matrix, Vector

from . import lib, mats, spec as S
from .lib import Asm

mats.PALETTE.setdefault("glass_tint", dict(color=(0.02, 0.03, 0.03), roughness=0.02, coat=1.0))
mats.PALETTE.setdefault("mirror", dict(color=(0.9, 0.9, 0.9), metallic=1.0, roughness=0.01))
mats.PALETTE.setdefault("badge_green", dict(color=(0.006, 0.075, 0.030), roughness=0.22, coat=1.0))
mats.PALETTE.setdefault("badge_gold", dict(color=(0.82, 0.74, 0.42), metallic=0.2, roughness=0.30))

mats.PALETTE.setdefault("badge_silver", dict(color=(0.78, 0.78, 0.76), metallic=1.0, roughness=0.28))

BADGE = True                    # False: plain green oval without lettering (debadged render)

BODY = "paint_body"
G = "body"
SK = 0.004                      # sheet thickness used for skins

# Shapes and places below are read off the 4-view drawing in refs/blueprints (235 px = 1 m) and checked on
# photographs of three unmodified left-hand-drive 300Tdi station wagons (1995, 1997, 1998).
Z_LEDGE = 1.150                 # flat top of the wings, the same line runs along the doors and the rear body
R_SH = 0.045                    # radius of the shoulder between that ledge and the side
Z_SHOULDER = Z_LEDGE - R_SH
Z_CASTLE = 1.268                # top of the bulkhead's flat front; above it the scuttle leans back
Z_SCUTTLE = 1.385               # top of the scuttle = base of the windscreen frame
Z_UP0 = 1.225                   # where the upper body starts (top of the waist capping)
Z_SILL_W = 1.262                # sill of the door window
TUMBLE = (S.Y_UPPER_WAIST - S.Y_UPPER_GUTTER) / (S.Z_GUTTER - Z_UP0)
RAKE = 0.40                     # windscreen: metres back per metre up
X_SCREEN0 = 0.692 + (Z_SCUTTLE - Z_CASTLE) * RAKE
SIDES = ((-1, "L", "left", "left", "left"), (1, "R", "right", "right", "right"))


def lerp(a, b, t):
    return a + (b - a) * t


def interp(x, table):
    """Piecewise linear value from [(x, value), ...]."""
    if x <= table[0][0]:
        return table[0][1]
    for (xa, a), (xb, b) in zip(table[:-1], table[1:]):
        if x <= xb:
            return lerp(a, b, (x - xa) / (xb - xa))
    return table[-1][1]


def x_screen(z):
    """Front face of the scuttle and of the windscreen frame at height z."""
    return X_SCREEN0 + (z - Z_SCUTTLE) * RAKE


def y_bonnet(x):
    """Half width of the bonnet: it widens toward the windscreen."""
    return interp(x, [(-0.505, 0.412), (0.632, 0.694)])


def z_bonnet(x):
    """Top of the bonnet on the centre line."""
    return interp(x, [(-0.535, 1.098), (-0.538, 1.120), (-0.528, 1.150), (-0.508, 1.172), (-0.47, 1.190),
                      (-0.38, 1.205), (-0.15, 1.222), (0.15, 1.243), (0.45, 1.262), (0.632, 1.268)])


def y_upper(z):
    """Half width of the upper body (tumblehome) at height z."""
    return S.Y_UPPER_WAIST - (z - Z_UP0) * TUMBLE


def side_profile(sy, z0, y_in, off=0.0, z_up=None, n=7):
    """Closed (y, z) section of a side skin: straight side, shoulder, flat ledge to y_in and, with z_up, a
    vertical strip above the ledge. off moves the whole outer face inward (rounding of the ends)."""
    yo, zt, r = S.Y_BODY - off, Z_LEDGE - off, R_SH
    yc, zc = yo - r, zt - r
    arc = [(yc + r * math.cos(math.radians(90 * k / n)), zc + r * math.sin(math.radians(90 * k / n)))
           for k in range(n + 1)]
    ri = r - SK
    arci = [(yc + ri * math.cos(math.radians(90 * k / n)), zc + ri * math.sin(math.radians(90 * k / n)))
            for k in range(n + 1)]
    if z_up is None:
        pts = [(yo, z0)] + arc + [(y_in, zt), (y_in, zt - SK)] + arci[::-1] + [(yo - SK, z0)]
    else:
        pts = [(yo, z0)] + arc + [(y_in, zt), (y_in, z_up), (y_in - SK, z_up), (y_in - SK, zt - SK)] + \
            arci[::-1] + [(yo - SK, z0)]
    return [(sy * y, z) for y, z in pts]


def sheet(name, grid, thick=SK, **kw):
    """Curved panel from a grid of points [row][column] with real thickness (offset along the normals)."""
    R, C = len(grid), len(grid[0])
    P = [[Vector(p) for p in row] for row in grid]
    N = []
    for i in range(R):
        row = []
        for j in range(C):
            a = P[min(i + 1, R - 1)][j] - P[max(i - 1, 0)][j]
            b = P[i][min(j + 1, C - 1)] - P[i][max(j - 1, 0)]
            v = a.cross(b)
            row.append(v.normalized() if v.length > 1e-12 else Vector((0, 0, 1)))
        N.append(row)
    if N[R // 2][C // 2].z < 0:
        N = [[-v for v in row] for row in N]
    bm = bmesh.new()
    top = [[bm.verts.new(p) for p in row] for row in P]
    bot = [[bm.verts.new(P[i][j] - N[i][j] * thick) for j in range(C)] for i in range(R)]
    for i in range(R - 1):
        for j in range(C - 1):
            bm.faces.new((top[i][j], top[i][j + 1], top[i + 1][j + 1], top[i + 1][j]))
            bm.faces.new((bot[i][j], bot[i + 1][j], bot[i + 1][j + 1], bot[i][j + 1]))
    rim = [(0, j) for j in range(C)] + [(i, C - 1) for i in range(1, R)] + \
        [(R - 1, j) for j in range(C - 2, -1, -1)] + [(i, 0) for i in range(R - 2, 0, -1)]
    for (i, j), (k, m) in zip(rim, rim[1:] + rim[:1]):
        bm.faces.new((top[i][j], top[k][m], bot[k][m], bot[i][j]))
    return lib.obj_from_bm(name, bm, **kw)


def heads(name, pts, axis, r=0.0065, h=0.004, mat=BODY, asm=None, hexagon=False):
    """Row of bolt, screw or rivet heads as one object."""
    obs = [lib.lathe("hd", [(r, 0), (r * 0.96, h * 0.5), (r * 0.6, h * 0.95), (0, h)], origin=p, axis=axis,
                     seg=6 if hexagon else 14, mat=mat, smooth=None if hexagon else 50) for p in pts]
    return lib.join(name, obs, asm=asm)


def frange(a, b, n):
    return [lerp(a, b, k / (n - 1)) for k in range(n)]


def warp(ob, fn):
    for v in ob.data.vertices:
        v.co = Vector(fn(v.co.x, v.co.y, v.co.z))
    return ob


def tilt(ob, sy):
    """Lean a part built vertical at the waist width inward like the upper body."""
    return warp(ob, lambda x, y, z: (x, y - sy * max(z - Z_UP0, 0.0) * TUMBLE, z))


def rake(ob):
    """Lean a part built vertical at X_SCREEN0 back like the windscreen."""
    return warp(ob, lambda x, y, z: (x + (z - Z_SCUTTLE) * RAKE, y, z))


def arch(cx, zf=0.60, zr=0.60):
    """Wheel-arch opening (flat top, large radii, sloping legs) as (x, z) points front->rear."""
    pts = [(cx - 0.470, 0, zf), (cx - 0.292, 0, 0.880), (cx + 0.282, 0, 0.880), (cx + 0.470, 0, zr)]
    return [(p.x, p.z) for p in lib.fillet3d(pts, 0.215, 12)]


def arch_rivets(name, ar, sy, n, asm):
    """Plastic rivets that hold the eyebrow, seen from inside the arch."""
    cx = (ar[0][0] + ar[-1][0]) / 2
    pts = [Vector((p[0], 0, p[1])) for p in ar]
    L = [0.0]
    for p, q in zip(pts[:-1], pts[1:]):
        L.append(L[-1] + (q - p).length)
    obs = []
    for d in frange(0.05, L[-1] - 0.05, n):
        k = next(i for i in range(1, len(L)) if L[i] >= d)
        p = pts[k - 1].lerp(pts[k], (d - L[k - 1]) / (L[k] - L[k - 1]))
        inw = Vector((cx - p.x, 0, 0.45 - p.z)).normalized()
        obs.append(lib.lathe("hd", [(0.007, 0), (0.0065, 0.002), (0.0, 0.0035)], origin=(p.x, sy * 0.853, p.z), axis=inw,
                             seg=12, mat="plastic_black"))
    return lib.join(name, obs, asm=asm)


# wheel-arch eyebrow: (distance out from the arch, |y|); a wide moulding that flares toward the wheel
def eyebrow_ring(sy):
    return [(0.0, sy * 0.846), (0.086, sy * 0.846), (0.085, sy * 0.853), (0.055, sy * 0.873),
            (0.016, sy * S.Y_FLARE), (0.0, sy * S.Y_FLARE)]


def strip_along(name, pts, ring_fn, **kw):
    """Loft a small cross-section along an (x, z) polyline.
    ring_fn(n_offset, y) pairs are placed with n = outward normal of the polyline."""
    cx = sum(p[0] for p in pts) / len(pts)
    secs = []
    for i, (x, z) in enumerate(pts):
        a = pts[max(i - 1, 0)]
        b = pts[min(i + 1, len(pts) - 1)]
        t = Vector((b[0] - a[0], b[1] - a[1])).normalized()
        n = Vector((-t.y, t.x))
        if n.dot(Vector((x - cx, z - 0.40))) < 0:
            n = -n
        secs.append([(x + n.x * off, y, z + n.y * off) for off, y in ring_fn])
    return lib.loft(name, secs, **kw)


def lamp(name, c, axis, r, lens_mat, asm, base_mat="rubber", depth=0.030):
    """Small round lamp: rubber plinth, deep lens with a ribbed side and rings pressed in its face, two screws."""
    c, ax = Vector(c), Vector(axis).normalized()
    lib.lathe(name + "_base", [(r + 0.006, 0), (r + 0.006, 0.007), (r + 0.003, 0.010), (r - 0.002, 0.010), (r - 0.002, 0)],
              origin=c, axis=axis, seg=40, closed=True, mat=base_mat, asm=asm)
    lib.lathe(name + "_reflector", [(r - 0.003, 0.004), (r - 0.006, 0.0065), (0.010, 0.0065), (0.0, 0.0065)], origin=c, axis=axis,
              seg=32, mat="plastic_white", asm=asm)
    lib.sphere(name + "_bulb", c + ax * 0.018, 0.008, seg=14, rings=8, mat="lamp_clear", asm=asm)
    h = 0.010 + depth
    prof = [(r, 0.006), (r, 0.010 + depth * 0.55), (r * 0.97, 0.010 + depth * 0.80), (r * 0.90, h - 0.002), (r * 0.84, h)]
    for k in range(8):                                  # stepped rings
        q = 0.80 - 0.10 * k
        prof += [(r * q, h + 0.0004 * k - 0.0012), (r * (q - 0.05), h + 0.0004 * k + 0.0003)]
    prof += [(0, h + 0.003)]
    lens = lib.lathe(name + "_lens", prof, origin=c, axis=axis, seg=96, mat=lens_mat, asm=asm, smooth=60)
    for v in lens.data.vertices:                        # fine ribs round the side
        d = v.co - c
        ha = d.dot(ax)
        rad = d - ax * ha
        if rad.length > r * 0.985 and ha > 0.009:
            u = rad.normalized()
            w = math.atan2(u.z, u.y if abs(ax.x) > 0.5 else u.x)
            v.co += u * (0.0005 * (1 if int(round(w / (2 * math.pi / 96))) % 2 else -1))
    side = Vector((0, 1, 0)) if abs(ax.x) > 0.5 else Vector((1, 0, 0))
    heads(name + "_screws", [c + ax * (h - 0.0012) + side * (q * r * 0.80) for q in (-1, 1)], axis, 0.0036, 0.0022,
          mat="zinc", asm=asm)


# --------------------------------------------------------------------------
def build_bonnet():
    a = Asm("body_bonnet", "Bonnet", G, out=(-0.2, 0, 1), info={
        "Material": "Aluminium alloy",
        "Hinges": "Two, at windscreen end",
    })
    rows = [(-0.531, 1.096, 0.014), (-0.537, 1.112, 0.012), (-0.537, 1.130, 0.010), (-0.531, 1.149, 0.008),
            (-0.519, 1.164, 0.006), (-0.502, 1.177, 0.004), (-0.475, 1.188, 0.002), (-0.430, 1.198, 0.0)]
    rows += [(x, z_bonnet(x), 0.0) for x in (-0.36, -0.25, -0.12, 0.02, 0.17, 0.32, 0.47, 0.56, 0.632)]
    zlow = Z_LEDGE + 0.004                              # the sides stand just clear of the wing tops
    grid = []
    for x, zd, tuck in rows:
        yb = y_bonnet(x) - tuck
        zb = min(zlow, zd - 0.001)
        h = zd - zb
        yc = lerp(0.300, 0.470, (x + 0.5) / 1.13)       # crease that runs back from the nose
        lift = 0.009 * min(max((x + 0.50) / 0.25, 0.0), 1.0)
        half = [(yb, zb), (yb, zb + 0.45 * h), (yb - 0.004, zb + 0.70 * h), (yb - 0.014, zb + 0.88 * h),
                (yb - 0.032, zd - 0.003), (yb - 0.060, zd - 0.0005)]
        half += [(yc + 0.022, zd), (yc + 0.008, zd + lift * 0.35), (yc - 0.006, zd + lift * 0.8),
                 (yc - 0.022, zd + lift), (yc * 0.5, zd + lift + 0.002)]
        sec = [(-y, z) for y, z in half] + [(0.0, zd + lift + 0.0025)] + half[::-1]
        dx = 0.016 if x < -0.43 else 0.0                # plan view: the nose corners are rounded
        grid.append([(x + dx * (abs(y) / y_bonnet(x)) ** 6, y, z) for y, z in sec])
    sheet("bonnet_skin", grid, mat=BODY, asm=a, smooth=35)
    # inner stiffening frame: a hoop round the edge and two diagonals
    def under(x):
        return z_bonnet(x) - 0.007
    def rail(name, pts, w=0.022, h=0.016):
        secs = []
        for i, (x, y) in enumerate(pts):
            p, q = pts[max(i - 1, 0)], pts[min(i + 1, len(pts) - 1)]
            t = Vector((q[0] - p[0], q[1] - p[1])).normalized()
            n = Vector((-t.y, t.x)) * w
            z = under(x)
            secs.append([(x - n.x, y - n.y, z), (x - n.x * 0.6, y - n.y * 0.6, z - h),
                         (x + n.x * 0.6, y + n.y * 0.6, z - h), (x + n.x, y + n.y, z)])
        lib.loft(name, secs, mat=BODY, asm=a, smooth=30)
    for sy in (-1, 1):
        rail(f"bonnet_side_rail_{sy}", [(x, sy * (y_bonnet(x) - 0.085)) for x in frange(-0.42, 0.60, 7)])
        rail(f"bonnet_brace_{sy}", [(x, sy * lerp(0.03, 0.40, (x + 0.40) / 0.95)) for x in frange(-0.40, 0.55, 7)])
    rail("bonnet_front_rail", [(-0.435, y) for y in frange(-0.33, 0.33, 7)])
    rail("bonnet_rear_rail", [(0.595, y) for y in frange(-0.62, 0.62, 7)])
    h = Asm("body_bonnet_hinges", "Bonnet hinges", G, parent=a, out=(0, 0, 1))
    for sy in (-1, 1):
        yh, zt = sy * 0.450, 1.2685
        lib.prism(f"bonnet_hinge_leaf_{sy}", lib.fillet2d([(0.545, yh, 0.012), (0.612, yh - 0.040, 0.008),
                                                           (0.640, yh - 0.026, 0.002), (0.640, yh + 0.026, 0.002),
                                                           (0.612, yh + 0.040, 0.008)], n=4),
                  "XY", zt, zt + 0.004, mat=BODY, asm=h, bevel=0.001)
        heads(f"bonnet_hinge_bolts_{sy}", [(0.568, yh, zt + 0.004), (0.606, yh - 0.024, zt + 0.004),
                                           (0.606, yh + 0.024, zt + 0.004)], (0, 0, 1), 0.007, 0.005,
              mat="zinc", asm=h, hexagon=True)
        lib.loft(f"bonnet_hinge_rib_{sy}", [[(x, yh - w, zt + 0.003), (x, yh - w * 0.7, zt + 0.003 + q),
                                             (x, yh + w * 0.7, zt + 0.003 + q), (x, yh + w, zt + 0.003)]
                                            for x, w, q in ((0.582, 0.004, 0.0012), (0.610, 0.008, 0.007),
                                                            (0.638, 0.011, 0.009))], mat=BODY, asm=h, smooth=40, bevel=0.001)
        lib.cyl(f"bonnet_hinge_pin_{sy}", (0.646, yh - 0.030, zt + 0.005), (0.646, yh + 0.030, zt + 0.005),
                0.007, seg=16, mat=BODY, asm=h)
    # striker pin with its spring and the hook of the safety catch beside it (IPC p.465, items 8 and 9)
    lib.cyl("bonnet_striker", (-0.455, 0, 1.180), (-0.455, 0, 1.080), 0.0055, seg=14, mat="zinc", asm=a)
    lib.cone("bonnet_striker_tip", (-0.455, 0, 1.080), (-0.455, 0, 1.070), 0.0085, 0.004, seg=14, mat="zinc", asm=a)
    lib.cyl("bonnet_striker_plate", (-0.455, 0, 1.184), (-0.455, 0, 1.177), 0.024, seg=20, mat="zinc", asm=a)
    lib.spring("bonnet_striker_spring", (-0.455, 0, 1.105), 0.013, 0.0016, 0.072, 6, mat="steel_dark", asm=a)
    lib.loft("bonnet_safety_hook", [[(-0.462 + x - w, -0.052 + d, z), (-0.462 + x + w, -0.052 + d, z),
                                     (-0.462 + x + w, -0.049 + d, z), (-0.462 + x - w, -0.049 + d, z)]
                                    for x, z, w, d in ((0, 1.186, 0.014, 0), (0, 1.140, 0.010, 0), (0.003, 1.112, 0.008, 0),
                                                       (-0.010, 1.102, 0.005, 0))], mat="zinc", asm=a, bevel=0.0008)
    for sy in (-1, 1):                                  # rubber buffers at the rear corners
        lib.cyl(f"bonnet_buffer_rear_{sy}", (0.560, sy * 0.600, under(0.56) - 0.014), (0.560, sy * 0.600, under(0.56) - 0.002),
                0.013, seg=18, mat="rubber", asm=a, edge=0.003)
    build_bonnet_stay(a)


STAY_Y = y_bonnet(-0.36) - 0.052                       # plane of the folding bonnet stay, right-hand side of the car
STAY = ((-0.360, 1.112), (0.100, 1.136), (-0.300, 1.166))   # lower pivot, middle joint, upper pivot (bonnet shut)


def build_bonnet_stay(bonnet):
    """Two flat links with a joint between them (photographs of 300Tdi engine bays; MUC4208 up to WA159806)."""
    a = Asm("body_bonnet_stay", "Bonnet stay", G, parent=bonnet, out=(0, 0, -1), info={
        "Type": "Two folding links", "Side": "Right-hand side of the engine bay"})
    p0, pj, p2 = STAY

    def link(name, p, q, y, w=0.0095):
        d = Vector((q[0] - p[0], q[1] - p[1])).normalized()
        g = math.atan2(d.y, d.x)
        pts = [(q[0] + w * math.cos(g + k), q[1] + w * math.sin(g + k)) for k in frange(-math.pi / 2, math.pi / 2, 9)]
        pts += [(p[0] + w * math.cos(g + k), p[1] + w * math.sin(g + k)) for k in frange(math.pi / 2, math.pi * 1.5, 9)]
        lib.prism(name, pts, "XZ", y, y + 0.0028, mat="zinc", asm=a, bevel=0.0006)
    link("bonnet_stay_lower", p0, pj, STAY_Y)
    link("bonnet_stay_upper", p2, pj, STAY_Y - 0.0042)
    for n, (x, z) in zip(("low", "mid", "top"), STAY):
        lib.cyl(f"bonnet_stay_pin_{n}", (x, STAY_Y - 0.0075, z), (x, STAY_Y + 0.0065, z), 0.0055, seg=16, mat="zinc", asm=a)
    zt = z_bonnet(p2[0]) - 0.0065
    lib.prism("bonnet_stay_bracket", lib.fillet2d([(p2[0] - 0.012, p2[1] - 0.011, 0.008), (p2[0] + 0.012, p2[1] - 0.011, 0.008),
                                                   (p2[0] + 0.026, zt, 0.0), (p2[0] - 0.026, zt, 0.0)], n=4), "XZ",
              STAY_Y - 0.0085, STAY_Y - 0.0050, mat="zinc", asm=a, bevel=0.0006)


def build_wing(sy, sn, ru_n, ru_f, ru_m):
    a = Asm(f"body_wing_{sn}", f"Front wing, {ru_n}", G, out=(-0.3, sy, 0.2), info={
        "Material": "Aluminium alloy",
        "Fixing": "Bolts and rivets to bulkhead and radiator grille panel",
    })
    xn, xr = S.X_NOSE, S.X_BULKHEAD - 0.004
    yo = S.Y_BODY
    m = lambda pts: [(sy * y, z) for y, z in pts]
    ar = arch(0.0, zf=0.640, zr=0.600)
    # side, shoulder and flat top in one piece; the front edge is rolled into the nose panel
    st = [(xn, 0.016), (xn + 0.002, 0.010), (xn + 0.006, 0.005), (xn + 0.012, 0.0015), (xn + 0.020, 0.0),
          (xr, 0.0)]
    skin = lib.loft_yz(f"wing_skin_{sn}", [(x, side_profile(sy, 0.590, 0.380, off)) for x, off in st],
                       mat=BODY, asm=a, smooth=35)
    cut = [lib.prism("cut", [(xn - 0.05, 0.640)] + [(x, z) for x, z in ar] +
                     [(0.470, 0.50), (xr + 0.05, 0.50), (xr + 0.05, 0.40), (xn - 0.05, 0.40)], "XZ",
                     sy * 0.70, sy * 0.90, bevel=0.0),
           lib.prism("cut", [(-0.70, 0.0), (0.80, 0.0), (0.80, sy * (y_bonnet(0.80) - 0.014)),
                               (-0.40, sy * (y_bonnet(-0.40) - 0.014)), (-0.46, sy * 0.384), (-0.70, sy * 0.384)],
                     "XY", 1.05, 1.25, bevel=0.0)]
    # air intake on top of the wing
    tv = [(-0.217, 0.592), (0.050, 0.650), (0.050, 0.706), (-0.217, 0.712)]
    cut.append(lib.prism("cut", [(x, sy * y) for x, y in lib.fillet2d(tv, 0.012, 4)], "XY", 1.10, 1.20, bevel=0.0))
    if sy > 0:                                          # and, on the heater side only, in the wing's flank
        sv = [(0.365, 0.955), (0.520, 0.955), (0.505, 1.075), (0.380, 1.075)]
        cut.append(lib.prism("cut", lib.fillet2d(sv, 0.022, 5), "XZ", sy * 0.80, sy * 0.90, bevel=0.0))
    cut.append(lib.cyl("cut", (-0.300, sy * 0.80, 1.020), (-0.300, sy * 0.90, 1.020), 0.014, seg=20))
    lib.boolean_cut(skin, cut)
    # nose (headlamp) panel
    zt = Z_LEDGE - 0.016
    HL, SL, IN = (0.574, 0.898), (0.752, 0.985), (0.752, 0.785)
    nose = lib.fillet2d([(0.4285, 0.640, 0), (yo - 0.016, 0.640, 0.01), (yo - 0.016, zt, R_SH), (0.384, zt, 0), (0.384, 1.0915, 0), (0.4285, 1.0915, 0)], n=7)
    holes = [lib.circle2d(HL[0], HL[1], 0.104, 40), lib.circle2d(SL[0], SL[1], 0.030, 20),
             lib.circle2d(IN[0], IN[1], 0.030, 20)]
    lib.prism(f"wing_nose_{sn}", m(nose), "YZ", xn - 0.0005, xn + SK, holes=[m(h) for h in holes],
              mat=BODY, asm=a, bevel=0.0015)
    # inner wing (engine-bay side wall) and the mud shield over the wheel
    # The wall only closes the wheel well: above the arch the bay is open to the wing's outer skin (IPC p.469, photos)
    lug = [(0.134 * -math.cos(q), 0.880 + 0.134 * math.sin(q)) for q in (math.pi * j / 14 for j in range(15))]
    leg = [(x, z - 0.001) for x, z in ar if z > 0.700]
    wall = [(leg[0][0], 0.700)] + [p for p in leg if p[0] < -0.140] + lug + [p for p in leg if p[0] > 0.140] + [(leg[-1][0], 0.700)]
    dome = lambda k, g=0.0: [(-0.118 * k - g, 0.752)] + [((0.118 * k + g) * -math.cos(q), 0.880 + (0.118 * k + g) * math.sin(q))
                                                         for q in (math.pi * j / 14 for j in range(15))] + [(0.118 * k + g, 0.752)]
    lib.prism(f"wing_inner_{sn}", wall, "XZ", sy * 0.556, sy * 0.560, holes=[[(-0.112, 0.752), (-0.112, 0.866), (0.112, 0.866), (0.112, 0.752)]], mat=BODY, asm=a)
    tc = Asm(f"body_turret_cover_{sn}", f"Damper turret cover, {ru_n}", G, parent=a, out=(0, -sy, 0.2), info={
        "Covers": "Opening in the wheelarch over the damper turret"})
    sheet(f"turret_cover_{sn}", [[(x, sy * y, z) for x, z in dome(k)] for y, k in
                                 ((0.5530, 1.0), (0.500, 0.995), (0.450, 0.96), (0.415, 0.88), (0.396, 0.74), (0.388, 0.50), (0.386, 0.05))],
          thick=0.003, mat="plastic_black", asm=tc, smooth=50)
    lib.prism(f"turret_cover_flange_{sn}", dome(1.0, 0.016), "XZ", sy * 0.5530, sy * 0.5555, holes=[dome(0.985)],
              mat="plastic_black", asm=tc, bevel=0.0008)
    heads(f"turret_cover_screws_{sn}", [((0.126) * -math.cos(q), sy * 0.5530, 0.880 + 0.126 * math.sin(q))
                                        for q in (math.pi * j / 6 for j in range(7))] +
          [(s_ * 0.126, sy * 0.5530, z) for s_ in (-1, 1) for z in (0.772, 0.826)], (0, -sy, 0), 0.0055, 0.003, mat="zinc", asm=tc)
    strip_along(f"wing_mudshield_{sn}", ar,
                [(0.0, sy * 0.560), (0.0, sy * (yo - SK)), (0.004, sy * (yo - SK)), (0.004, sy * 0.560)],
                mat=BODY, asm=a)
    # stiffening flange where the shield meets the inner wing, with its bolts (IPC p.469)
    for tag, leg in (("f", [p for p in ar if p[0] < -0.140]), ("r", [p for p in ar if p[0] > 0.140])):
        strip_along(f"wing_shield_flange_{sn}_{tag}", leg, [(0.004, sy * 0.548), (0.030, sy * 0.548), (0.030, sy * 0.556), (0.004, sy * 0.556)],
                    mat=BODY, asm=a)
    # bolts along the top edge (to the inner wing) and down the front of the door pillar
    heads(f"wing_top_bolts_{sn}", [(x, sy * (y_bonnet(x) + 0.022), Z_LEDGE) for x in frange(-0.42, 0.56, 5)],
          (0, 0, 1), asm=a)
    heads(f"wing_side_bolts_{sn}", [(xr - 0.022, sy * yo, z) for z in (0.66, 0.80, 0.94, 1.07)], (0, sy, 0), asm=a)

    # --- sub-assemblies
    eb = Asm(f"body_wing_eyebrow_{sn}", f"Wheel arch eyebrow, front {ru_m}", G, parent=a,
             out=(0, sy, 0), info={"Material": "Black plastic"})
    strip_along(f"eyebrow_F_{sn}", ar, eyebrow_ring(sy), mat="plastic_black", asm=eb, smooth=50)
    arch_rivets(f"eyebrow_F_rivets_{sn}", ar, sy, 8, eb)

    # an air intake on the right; the left one is closed by a finisher of the same outline (IPC p.467, photos)
    vg = Asm(f"body_wing_vent_{sn}", f"Wing-top air intake {'grille' if sy > 0 else 'finisher'}, {ru_f}", G, parent=a,
             out=(0, 0, 1))
    _mesh_grille(f"wingtop_vent_{sn}", [(x, sy * y) for x, y in tv], 0.014, lambda u, v, w: (u, v, Z_LEDGE + w),
                 (0, 0, 1), vg, solid=sy < 0)
    if sy > 0:
        vs = Asm("body_wing_side_vent", "Heater air intake grille", G, parent=a, out=(0, sy, 0))
        _mesh_grille("wing_side_vent", sv, 0.016, lambda u, v, w: (u, sy * (yo + w), v), (0, sy, 0), vs)

    lc = Asm(f"body_lamps_F_{sn}", f"Front lamps, {ru_f}", G, parent=a, out=(-1, 0, 0), info={
        "Headlamp": "Round, 7 in",
        "Alongside": "Side lamp and direction indicator lamp",
    })
    ax = (-1, 0, 0)
    xs = xn - 0.012                                     # face of the moulded surround
    lib.prism(f"headlamp_surround_{sn}", m(lib.fillet2d([(0.442, 0.708, 0.014), (0.808, 0.708, 0.030),
                                                         (0.808, 1.044, 0.034), (0.442, 1.044, 0.014)], n=6)),
              "YZ", xs, xn, holes=[m(lib.circle2d(HL[0], HL[1], 0.099, 48)), m(lib.circle2d(SL[0], SL[1], 0.029, 20)),
                                   m(lib.circle2d(IN[0], IN[1], 0.029, 20))],
              mat="plastic_black", asm=lc, bevel=0.004, bevel_seg=3)
    heads(f"surround_screws_{sn}", [(xs, sy * y, z) for y, z in ((0.462, 0.735), (0.462, 1.018), (0.700, 0.728),
                                                                (0.690, 1.024))], ax, 0.005, 0.002,
          mat="plastic_black", asm=lc)
    c = Vector((xs + 0.004, sy * HL[0], HL[1]))
    lib.lathe(f"headlamp_bowl_{sn}", [(0.0, -0.085), (0.060, -0.068), (0.090, -0.018), (0.090, -0.002),
                                      (0.084, -0.002), (0.084, -0.014), (0.055, -0.060), (0.0, -0.076)],
              origin=c, axis=ax, seg=40, closed=True, mat="reflector", asm=lc, smooth=60)
    lib.sphere(f"headlamp_bulb_{sn}", c + Vector((0.045, 0, 0)), 0.014, seg=16, rings=8,
               mat="lamp_clear", asm=lc)
    dome = [(0.086, 0.002), (0.082, 0.0055), (0.076, 0.009), (0.070, 0.0118), (0.062, 0.0145), (0.054, 0.0168),
            (0.046, 0.0186), (0.038, 0.0201), (0.030, 0.0213), (0.022, 0.0222), (0.014, 0.0228), (0.007, 0.0231),
            (0.0, 0.0232)]
    lens = lib.lathe(f"headlamp_lens_{sn}", [(0.086, -0.004)] + dome +
                     [(0.0, 0.0195), (0.040, 0.0160), (0.068, 0.0085), (0.082, -0.004)],
                     origin=c, axis=ax, seg=180, closed=True, mat="lamp_clear", asm=lc, smooth=60)
    for v in lens.data.vertices:                        # vertical flutes and a cross band pressed in the glass
        d = v.co - c
        rr = math.hypot(d.y, d.z)
        if rr < 0.080 and -d.x > interp(rr, sorted(dome)) - 0.0012:
            v.co.x -= 0.0007 * math.cos(2 * math.pi * d.y / 0.0085) + (0.0008 if abs(d.z + 0.012) < 0.014 else 0.0)
    lib.ring(f"headlamp_rim_{sn}", c + Vector((0.004, 0, 0)), c + Vector((-0.010, 0, 0)), 0.0965, 0.0855,
             seg=48, mat="plastic_black", asm=lc, bevel=0.003)
    heads(f"headlamp_rim_screws_{sn}", [c + Vector((-0.010, 0.091 * math.cos(q), 0.091 * math.sin(q)))
                                        for q in (math.pi / 2, math.pi * 7 / 6, math.pi * 11 / 6)], ax, 0.0032, 0.002,
          mat="zinc", asm=lc)
    lamp(f"sidelamp_{sn}", (xs, sy * SL[0], SL[1]), ax, 0.034, "lamp_clear", lc)
    lamp(f"indicator_F_{sn}", (xs, sy * IN[0], IN[1]), ax, 0.034, "lamp_amber", lc)
    rp = Asm(f"body_repeater_{sn}", f"Side repeater lamp, {ru_f}", G, parent=a, out=(0, sy, 0))
    lib.prism(f"repeater_base_{sn}", lib.rect2d(-0.323, -0.277, 1.002, 1.038, 0.006), "XZ", sy * yo, sy * (yo + 0.004),
              mat="plastic_black", asm=rp, bevel=0.001)
    lib.prism(f"repeater_lens_{sn}", lib.rect2d(-0.320, -0.280, 1.005, 1.035, 0.006), "XZ", sy * (yo + 0.004),
              sy * (yo + 0.016), mat="lamp_amber", asm=rp, bevel=0.004, bevel_seg=3)

    mf = Asm(f"body_mudflap_F_{sn}", f"Mudflap, front {ru_m}", G, parent=a, out=(0, 0, -1))
    lib.box(f"mudflap_F_{sn}", 0.4765, 0.4845, sy * 0.60, sy * 0.850, 0.34, 0.61, mat="rubber", asm=mf,
            bevel=0.002)


def _mesh_grille(name, outline, rim, place, axis, asm, solid=False):
    """Black moulded intake grille: rounded rim, square mesh behind it, screws in the corners.
    outline is in panel coordinates (u, v); place(u, v, w) puts it on the panel, w = outward."""
    cu, cv = sum(p[0] for p in outline) / 4, sum(p[1] for p in outline) / 4
    grow = lambda d: [(u + math.copysign(d, u - cu), v + math.copysign(d, v - cv)) for u, v in outline]

    def put(ob):
        return warp(ob, place)
    put(lib.prism(name + "_rim", lib.fillet2d(grow(rim * 0.8), 0.028, 7), "XY", 0.0005, 0.007,
                  holes=[lib.fillet2d(grow(-0.004), 0.018, 6)], mat="plastic_black", asm=asm, bevel=0.002))
    us, vs = [p[0] for p in outline], [p[1] for p in outline]
    bars = []

    def inside(u, v):
        s = None
        for (ua, va), (ub, vb) in zip(outline, outline[1:] + outline[:1]):
            c = (ub - ua) * (v - va) - (vb - va) * (u - ua)
            if s is None:
                s = c > 0
            elif (c > 0) != s:
                return False
        return True

    def run(fixed, lo, hi, along_u):
        t = [lo + (hi - lo) * k / 120 for k in range(121)]
        ok = [q for q in t if (inside(q, fixed) if along_u else inside(fixed, q))]
        if len(ok) > 4:
            p, q = ok[0], ok[-1]
            bars.append(lib.box("b", *((p, q, fixed - 0.0012, fixed + 0.0012) if along_u else
                                       (fixed - 0.0012, fixed + 0.0012, p, q)), -0.001, 0.003,
                                mat="plastic_black", bevel=0.0))
    step = 0.0105
    k = min(us) + step / 2
    while k < max(us):
        run(k, min(vs), max(vs), False)
        k += step
    k = min(vs) + step / 2
    while k < max(vs):
        run(k, min(us), max(us), True)
        k += step
    put(lib.join(name + "_mesh", bars, asm=asm))
    if solid:
        put(lib.prism(name + "_plate", lib.fillet2d(grow(-0.002), 0.018, 6), "XY", -0.0015, 0.0016, mat="plastic_black",
                      asm=asm, bevel=0.0))
    pts = [Vector(place(u, v, 0.006)) for u, v in grow(rim * 0.25)]
    heads(name + "_screws", pts, axis, 0.0045, 0.0025, mat="plastic_black", asm=asm)


def build_grille():
    a = Asm("body_grille_panel", "Radiator grille panel", G, out=(-1, 0, 0), info={
        "Function": "Carries grille and radiator, ties front wings together",
    })
    xn = S.X_NOSE
    zt = 1.090
    frame = [(-0.428, 0.662), (0.428, 0.662), (0.428, zt), (-0.428, zt)]
    hole = lib.rect2d(-0.372, 0.372, 0.740, 1.040, 0.012)
    lib.prism("grille_panel_frame", frame, "YZ", xn, xn + SK, holes=[hole], mat=BODY, asm=a)
    hc = lib.circle2d(xn + 0.050, 0.0, 0.026, 28)
    lib.prism("grille_panel_top", [(xn, -0.428), (xn + 0.095, -0.428), (xn + 0.095, 0.428), (xn, 0.428)], "XY", zt - 0.004, zt,
              holes=[hc], mat=BODY, asm=a)
    lib.box("grille_panel_top_flange", xn + 0.091, xn + 0.095, -0.404, 0.404, zt - 0.022, zt - 0.003, mat=BODY, asm=a)
    # bonnet lock platform: plate with a dished cup for the striker, catch and lever below (IPC p.463)
    cc = lib.circle2d(xn + 0.050, 0.0, 0.0125, 24)
    lib.prism("bonnet_catch", lib.fillet2d([(xn + 0.012, -0.055), (xn + 0.090, -0.055), (xn + 0.090, 0.055),
                                            (xn + 0.012, 0.055)], 0.008, 4), "XY", zt + 0.0002, zt + 0.0035, holes=[cc],
              mat="zinc", asm=a, bevel=0.0008)
    lib.lathe("bonnet_catch_cup", [(0.030, 0.0), (0.028, 0.007), (0.0235, 0.009), (0.0125, 0.001), (0.0125, 0.0)],
              origin=(xn + 0.050, 0, zt + 0.0035), axis=(0, 0, 1), seg=36, closed=True, mat="zinc", asm=a, smooth=50)
    heads("bonnet_catch_bolts", [(xn + 0.050, y, zt + 0.0035) for y in (-0.043, 0.043)], (0, 0, 1), 0.0065, 0.004, mat="zinc",
          asm=a, hexagon=True)
    lib.box("bonnet_latch", xn + 0.022, xn + 0.082, -0.060, 0.060, zt - 0.024, zt - 0.006, mat="zinc", asm=a, bevel=0.003)
    lib.box("bonnet_latch_lever", xn + 0.040, xn + 0.056, 0.058, 0.120, zt - 0.018, zt - 0.012, mat="zinc", asm=a, bevel=0.002)
    for sy in (-1, 1):                                  # braces from the lock platform down to the lower corners
        p, q = Vector((xn + 0.080, sy * 0.050, zt - 0.010)), Vector((xn + 0.017, sy * 0.232, 0.690))
        lib.tube(f"grille_panel_brace_{sy}", [p, q], 0.006, seg=10, mat=BODY, asm=a)
        for w, e in ((p, "t"), (q, "b")):
            lib.box(f"grille_panel_brace_end_{sy}_{e}", w.x - 0.004, w.x + 0.004, w.y - 0.012, w.y + 0.012, w.z - 0.014,
                    w.z + 0.014, mat=BODY, asm=a, bevel=0.002)
    for y in (-0.30, 0.30):
        lib.cone(f"bonnet_buffer_{y}", (xn + 0.05, y, zt), (xn + 0.05, y, zt + 0.02), 0.012, 0.009,
                 seg=12, mat="rubber", asm=a)
    # safety catch beside the lock: folded plate and its return spring (IPC p.464)
    lib.box("bonnet_safety_plate", xn + 0.030, xn + 0.066, -0.120, -0.074, zt + 0.0002, zt + 0.0030, mat="zinc", asm=a, bevel=0.0008)
    lib.box("bonnet_safety_plate_lip", xn + 0.030, xn + 0.066, -0.0765, -0.074, zt + 0.0028, zt + 0.014, mat="zinc", asm=a, bevel=0.0008)
    heads("bonnet_safety_bolt", [(xn + 0.048, -0.102, zt + 0.0030)], (0, 0, 1), 0.0055, 0.004, mat="zinc", asm=a, hexagon=True)
    lib.spring("bonnet_safety_spring", (xn + 0.048, -0.170, zt - 0.040), 0.006, 0.0011, 0.030, 9, mat="steel_dark", asm=a)
    heads("grille_panel_top_screws", [(xn - 0.0005, y, zt - 0.012) for y in (-0.33, -0.15, 0.15, 0.33)], (-1, 0, 0), 0.0045, 0.0022,
          asm=a)
    heads("grille_panel_bolts", [(xn + 0.080, y, zt) for y in (-0.36, -0.20, 0.20, 0.36)], (0, 0, 1), mat="zinc",
          asm=a, hexagon=True)

    g = Asm("body_grille", "Radiator grille", G, parent=a, out=(-1, 0, 0), info={
        "Material": "Black plastic",
    })
    x0 = xn - 0.020
    z0, z1, yg = 0.716, 1.052, 0.427
    n = 10                                              # broad slats in front, thin ribs behind (photo)
    pitch = (z1 - z0) / n
    parts = []
    for k in range(n + 1):
        z = min(max(z0 + k * pitch, z0 + 0.007), z1 - 0.007)
        parts.append(lib.loft("gs", [[(x0, y, z + 0.0065), (x0 - 0.003, y, z), (x0, y, z - 0.0065),
                                      (xn - 0.004, y, z - 0.0095), (xn - 0.004, y, z + 0.0095)]
                                     for y in (-yg, yg)], mat="plastic_black", smooth=40))
    for k in range(17):
        y = -yg + 0.004 + k * (2 * yg - 0.008) / 16
        w = 0.004 if k in (0, 16) else (0.0035 if k in (4, 8, 12) else 0.0016)
        parts.append(lib.box("gv", x0 + 0.007, xn - 0.003, y - w, y + w, z0 + 0.002, z1 - 0.002,
                             mat="plastic_black", bevel=0.0))
    lib.join("grille_mesh", parts, asm=g)
    heads("grille_screws", [(xn - 0.004, y, z) for y in (-0.418, 0.418) for z in (0.766, 0.845, 0.923, 1.001)], (-1, 0, 0), 0.0055,
          0.004, mat="plastic_black", asm=g)
    build_badge(g, x0 - 0.002, -0.255, 0.800)
    if BADGE:                                           # the model name on the painted strip above the grille
        b = Asm("body_bonnet_badge", "Model name plate", G, parent=a, out=(-1, 0, 0))
        xf, zc = xn, 1.0715
        lib.box("bonnet_badge_strip", xf - 0.0012, xf, -0.125, 0.125, zc - 0.0165, zc + 0.0165,
                mat="plastic_black", asm=b, bevel=0.0006)
        bm = _text_bm("DEFENDER", 0.0325, 0.0010, _font("Arial Bold.ttf", "LiberationSans-Bold.ttf"), 1.05)
        us = [v.co.x for v in bm.verts]                 # letters fill nine tenths of the plate, silver line round it
        k, mid = 0.226 / (max(us) - min(us)), (max(us) + min(us)) / 2
        bm.transform(Matrix(((0, 0, -1, xf - 0.0012), (-k, 0, 0, k * mid), (0, 1, 0, zc), (0, 0, 0, 1))))
        lib.prism("bonnet_badge_border", lib.rect2d(-0.1235, 0.1235, zc - 0.0160, zc + 0.0160, 0.0025, 3), "YZ", xf - 0.0018,
                  xf - 0.0010, holes=[lib.rect2d(-0.1218, 0.1218, zc - 0.0143, zc + 0.0143, 0.0015, 3)], mat="badge_silver",
                  asm=b, bevel=0.0)
        lib.obj_from_bm("bonnet_badge_letters", bm, mat="badge_silver", asm=b, smooth=30)


def _font(*names):
    for n in names:
        for d in ("/System/Library/Fonts/Supplemental/", "/Library/Fonts/", "/usr/share/fonts/truetype/liberation/"):
            if os.path.exists(d + n):
                return bpy.data.fonts.load(d + n, check_existing=True)
    return None


def _text_bm(body, size, depth, font=None, spacing=1.0):
    """Raised lettering as a bmesh lying in the XY plane, centred on the origin."""
    cu = bpy.data.curves.new("body_txt", "FONT")
    if font is not None:
        cu.font = font
    cu.space_character = spacing
    cu.body = body
    cu.size = size
    cu.extrude = depth / 2
    cu.align_x = "CENTER"
    cu.align_y = "CENTER"
    ob = bpy.data.objects.new("body_txt", cu)
    bpy.context.scene.collection.objects.link(ob)
    dg = bpy.context.evaluated_depsgraph_get()
    dg.update()
    me = bpy.data.meshes.new_from_object(ob.evaluated_get(dg))
    bpy.data.objects.remove(ob)
    bpy.data.curves.remove(cu)
    bm = bmesh.new()
    bm.from_mesh(me)
    bpy.data.meshes.remove(me)
    return bm


def build_badge(parent, x0, yc, zc, a=0.050, b=0.026, key="body_badge", label="Grille badge", rear=False):
    """The maker's oval on the grille: cream rim, dark green field, thin inner line and
    cream lettering - two staggered words in heavy slanted capitals with a flag-shaped mark
    after the first and before the second. Built from primitives and a system font, not
    traced from artwork. It is one assembly with its own materials, so a debadged render only needs
    BADGE = False.
    """
    if rear:                                            # drawn for the nose at full size, then turned round and scaled
        n0 = len(lib.ASSEMBLIES)
        k = a / 0.050
        build_badge(parent, 0.0, 0.0, 0.0, key=key, label=label)
        for x in lib.ASSEMBLIES[n0:]:
            x.out = (1, 0, 0)
            for ob in x.parts:
                warp(ob, lambda px, py, pz: (x0 - px * 0.6, yc - py * k, zc + pz * k))
        return
    asm = Asm(key, label, G, parent=parent, out=(-1, 0, 0), info={
        "Material": "Plastic, green with gold lettering",
    })
    if not BADGE:
        lib.prism(key + "_oval", _ellipse(yc, zc, a, b), "YZ", x0 - 0.004, x0 + 0.001,
                  mat="badge_green", bevel=0.001, asm=asm)
        return
    # layers, front to back: lettering and inner line, green field, cream rim
    xr = x0 - 0.0036                                    # face of the cream rim
    xf = x0 - 0.0042                                    # face of the green field
    lib.prism(key + "_rim", _ellipse(yc, zc, a, b), "YZ", xr, x0 + 0.001, mat="badge_gold",
              bevel=0.0008, asm=asm)
    lib.prism(key + "_oval", _ellipse(yc, zc, a - 0.0024, b - 0.0024), "YZ", xf, xr + 0.0002,
              mat="badge_green", bevel=0.0, asm=asm)
    xt = xf - 0.0005                                    # face of the lettering
    parts = [lib.prism("bl", _ellipse(yc, zc, a - 0.0040, b - 0.0040), "YZ", xt, xf + 0.0003,
                       holes=[_ellipse(yc, zc, a - 0.0047, b - 0.0047)], mat="badge_gold", bevel=0.0)]

    def poly(pts):                                      # u to the viewer's right, v up
        parts.append(lib.prism("bs", [(yc - u, zc + v) for u, v in pts], "YZ", xt, xf + 0.0003,
                               mat="badge_gold", bevel=0.0))

    font = _font("Arial Black.ttf", "Arial Bold.ttf", "LiberationSans-Bold.ttf")
    size, slant = 0.0215, 0.20
    words = (("LAND", -0.0045, 0.0070), ("ROVER", 0.0030, -0.0076))
    for word, u, v in words:
        bm = _text_bm(word, size, 0.0010, font)
        for vert in bm.verts:
            vert.co.x += slant * vert.co.y              # upright face sheared into an italic
        bm.transform(Matrix(((0, 0, -1, xt + 0.0005), (-1, 0, 0, yc - u), (0, 1, 0, zc + v), (0, 0, 0, 1))))
        parts.append(lib.obj_from_bm("bt", bm, mat="badge_gold", smooth=30))
    # the two marks are what is left of the old "Z" stroke that joined the words: a short bar
    # after the first word with a shallow wedge folding back under it from its far end, and
    # the same turned half a turn before the second word. Clear of the letters, on the
    # centre line of each word.
    shape = ((0.0004, 0.0011), (0.0064, 0.0011), (0.0060, -0.0011), (0.0003, -0.0033),
             (0.0032, -0.0011), (0.0, -0.0011))
    for sgn, (u0, v0) in ((1, (0.0202, 0.0076)), (-1, (-0.0290, -0.0082))):
        poly([(u0 + sgn * du, v0 + sgn * dv) for du, dv in shape])
    lib.join(key + "_lettering", parts, asm=asm)


def _ellipse(cy, cz, a, b, n=56):
    return [(cy + a * math.cos(2 * math.pi * k / n), cz + b * math.sin(2 * math.pi * k / n))
            for k in range(n)]


def build_bulkhead():
    a = Asm("body_bulkhead", "Bulkhead", G, out=(0, 0, 1), info={
        "Material": "Steel",
        "Function": "Carries doors, steering column, pedals, windscreen",
    })
    xb = S.X_BULKHEAD
    yc = S.P_STEER_COLUMN_BULKHEAD[1]
    openings = [[(yc + 0.0280 * math.cos(t), 0.9865 + 0.0350 * math.sin(t)) for t in (2 * math.pi * k / 28 for k in range(28))],
                lib.circle2d(-0.486, 1.090, 0.022, 20), lib.circle2d(-0.620, 1.080, 0.020, 20),      # brake, clutch pushrods
                lib.circle2d(-0.322, 1.030, 0.007, 14),                                              # accelerator cable
                lib.rect2d(0.285, 0.455, 0.978, 1.165, 0.010, 4)]                                    # heater outlet
    lib.prism("bulkhead_panel", [(-0.800, 0.950), (0.800, 0.950), (0.800, Z_CASTLE), (-0.800, Z_CASTLE)],
              "YZ", xb, xb + 0.005, holes=openings, mat=BODY, asm=a)
    # arched opening over the gearbox, with a flange round it (IPC p.447)
    yi, za0, zat = 0.236, 0.690, 0.905
    ap = [(p.x, p.z) for p in lib.fillet3d([(-yi, 0, za0), (-yi + 0.030, 0, zat), (yi - 0.030, 0, zat), (yi, 0, za0)], 0.110, 9)]
    lib.prism("bulkhead_tunnel", [(-0.284, za0), (-0.284, 0.953), (0.284, 0.953), (0.284, za0)] + ap[::-1], "YZ", xb, xb + 0.004,
              mat=BODY, asm=a, bevel=0.0)
    grown = [(y * 1.0, z) for y, z in ap]
    lib.loft("bulkhead_tunnel_flange", [[(xb + 0.004, y, z), (xb + 0.022, y, z), (xb + 0.022, y * 0.985, z - 0.003),
                                         (xb + 0.004, y * 0.985, z - 0.003)] for y, z in grown], mat=BODY, asm=a, smooth=40)
    lib.box("bulkhead_ledge", xb, x_screen(Z_CASTLE) + 0.004, -0.800, 0.800, Z_CASTLE - 0.004, Z_CASTLE,
            mat=BODY, asm=a, bevel=0.0015)
    # scuttle: leans back in line with the windscreen and carries the two long vent flaps
    y0, y1, zf0, zf1 = 0.045, 0.675, 1.286, 1.366
    lean = lambda ob: warp(ob, lambda x, y, z: (x + (z - Z_CASTLE) * RAKE, y, z))
    xs = x_screen(Z_CASTLE)
    vents = [lib.rect2d(min(sy * (y0 + 0.012), sy * (y1 - 0.012)), max(sy * (y0 + 0.012), sy * (y1 - 0.012)),
                        zf0 + 0.010, zf1 - 0.010, 0.010) for sy in (-1, 1)]
    lean(lib.prism("scuttle_face", [(-0.800, Z_CASTLE), (0.800, Z_CASTLE), (y_upper(Z_SCUTTLE), Z_SCUTTLE),
                                    (-y_upper(Z_SCUTTLE), Z_SCUTTLE)], "YZ", xs, xs + 0.005, holes=vents,
                   mat=BODY, asm=a, bevel=0.0))
    xt = x_screen(Z_SCUTTLE)
    yt = y_upper(Z_SCUTTLE)
    lib.box("scuttle_top", xt, xt + 0.045, -yt, yt, Z_SCUTTLE - 0.005, Z_SCUTTLE, mat=BODY, asm=a)
    for sy, sn, *_ in SIDES:
        # door (A) pillar: up to the ledge at full width, above it in line with the windscreen
        face = [(sy * 0.786, 0.600)] + side_profile(sy, 0.600, 0.786)[:9] + [(sy * 0.786, Z_LEDGE)]
        lib.prism(f"a_post_{sn}", face, "YZ", xb, xb + 0.022, mat=BODY, asm=a, bevel=0.0015)
        lib.prism(f"a_post_inner_{sn}", [(xb + 0.022, 0.600), (xb + 0.054, 0.600), (xb + 0.054, Z_LEDGE - 0.007), (xb + 0.022, Z_LEDGE - 0.007)], "XZ",
                  sy * 0.786, sy * 0.796, holes=[lib.rect2d(xb + 0.028, xb + 0.050, z, z + 0.050, 0.005, 3) for z in (0.655, 0.880, 1.010)],
                  mat=BODY, asm=a, bevel=0.001)
        zs = [Z_LEDGE - 0.004, Z_CASTLE, Z_SCUTTLE]
        up = [(xb, zs[0]), (x_screen(zs[0]) + 0.026, zs[0]), (x_screen(zs[2]) + 0.026, zs[2]), (xt, zs[2]),
              (xs, Z_CASTLE), (xb, Z_CASTLE)]
        tilt(lib.prism(f"scuttle_end_{sn}", up, "XZ", sy * 0.774, sy * 0.800, mat=BODY, asm=a, bevel=0.003), sy)
        # footwell (toe box)
        shell = [(0.640, 0.950), (0.424, 0.930), (0.424, 0.760), (0.470, 0.690),
                 (0.474, 0.690), (0.428, 0.761), (0.428, 0.926), (0.640, 0.946)]
        lib.prism(f"footwell_{sn}", shell, "XZ", sy * 0.280, sy * 0.800, mat=BODY, asm=a)
        # toe panel swages
        for q in (0.40, 0.54, 0.68):
            lib.box(f"footwell_swage_{sn}_{q}", 0.4215, 0.4245, sy * (q - 0.030), sy * (q + 0.030), 0.775, 0.910, mat=BODY,
                    asm=a, bevel=0.0012)
        side = [(0.640, 0.950), (0.424, 0.930), (0.424, 0.760), (0.470, 0.690), (0.640, 0.690)]
        lib.prism(f"footwell_inner_{sn}", side, "XZ", sy * 0.280, sy * 0.284, mat=BODY, asm=a)
        lib.prism(f"footwell_outer_{sn}", side, "XZ", sy * 0.796, sy * 0.800, mat=BODY, asm=a)
        # door check: bracket on the pillar and a rod that slides through it (IPC p.473)
        lib.box(f"door_check_bracket_{sn}", xb + 0.022, xb + 0.054, sy * 0.752, sy * 0.789, 0.800, 0.840, mat="zinc", asm=a, bevel=0.002)
        lib.tube(f"door_check_rod_{sn}", [(xb + 0.050, sy * 0.766, 0.820), (xb + 0.120, sy * 0.762, 0.820), (xb + 0.200, sy * 0.770, 0.820)],
                 0.005, fillet=0.02, seg=10, mat="zinc", asm=a)
        # seal round the door opening
        ds = Asm(f"body_door_seal_{sn}", f"Door aperture seal, {sn == 'L' and 'left' or 'right'}", G, parent=a,
                 out=(0, sy, 0))
        zt = S.Z_SCREEN_TOP - 0.016
        xr_ = S.X_DOOR_REAR - 0.020
        up = lambda z: sy * (y_upper(z) - 0.031)
        lib.tube(f"door_seal_{sn}", [(xb + 0.030, sy * 0.792, 0.615), (xb + 0.030, sy * 0.792, 1.120),
                                     (x_screen(1.170) + 0.047, up(1.170), 1.170), (x_screen(zt) + 0.047, up(zt), zt),
                                     (xr_, up(zt), zt), (xr_, up(1.170), 1.170), (xr_, sy * 0.792, 1.120), (xr_, sy * 0.792, 0.615)],
                 0.005, fillet=0.018, seg=8, mat="rubber", asm=ds)
        lib.box(f"door_seal_lower_{sn}", S.X_DOOR_FRONT + 0.030, xr_ - 0.012, sy * 0.7935, sy * 0.7975, 0.598, 0.640,
                mat="rubber", asm=ds, bevel=0.001)
        heads(f"door_seal_rivets_{sn}", [(x, sy * 0.7935, 0.628) for x in frange(0.72, 1.50, 10)], (0, -sy, 0), 0.0045, 0.0025,
              mat="zinc", asm=ds)
        v = Asm(f"body_vent_flap_{sn}", f"Bulkhead vent flap, {sn == 'L' and 'left' or 'right'}", G,
                parent=a, out=(-1, 0, 0.3), info={"Function": "Fresh air supply to vehicle interior"})
        ya, yb = sorted((sy * y0, sy * y1))
        lean(lib.prism(f"vent_flap_{sn}", lib.rect2d(ya, yb, zf0, zf1, 0.014), "YZ", xs - 0.0075, xs - 0.0025,
                       mat=BODY, asm=v, bevel=0.0015))
        lean(lib.prism(f"vent_flap_swage_{sn}", lib.rect2d(ya + 0.030, yb - 0.030, zf0 + 0.018, zf1 - 0.018, 0.012),
                       "YZ", xs - 0.0095, xs - 0.0070, mat=BODY, asm=v, bevel=0.002))
        lean(lib.prism(f"vent_seal_{sn}", lib.rect2d(ya + 0.004, yb - 0.004, zf0 + 0.004, zf1 - 0.004, 0.012),
                       "YZ", xs - 0.0025, xs - 0.0003,
                       holes=[lib.rect2d(ya + 0.012, yb - 0.012, zf0 + 0.010, zf1 - 0.010, 0.010)],
                       mat="rubber", asm=v, bevel=0.0))
        for k, y in enumerate((0.115, 0.605)):          # two strap hinges near the ends of each flap
            lean(lib.prism(f"vent_hinge_{sn}_{k}", lib.fillet2d([(sy * y - 0.019, zf1 - 0.046, 0.010), (sy * y + 0.019, zf1 - 0.046, 0.010),
                                                                 (sy * y + 0.023, zf1 + 0.004, 0.0), (sy * y - 0.023, zf1 + 0.004, 0.0)],
                                                                n=4), "YZ", xs - 0.0115, xs - 0.0090, mat=BODY, asm=v, bevel=0.0008))
            lean(lib.cyl(f"vent_hinge_pin_{sn}_{k}", (xs - 0.0085, sy * y - 0.024, zf1 + 0.005),
                         (xs - 0.0085, sy * y + 0.024, zf1 + 0.005), 0.0042, seg=14, mat=BODY, asm=v))
    lib.tube("bulkhead_tunnel_edge", [(xb + 0.023, y * 0.99, z - 0.001) for y, z in grown], 0.0035, seg=8, mat="rubber", asm=a)
    lib.box("scuttle_drain_seal", xb - 0.007, xb - 0.0003, -0.640, 0.640, Z_CASTLE - 0.030, Z_CASTLE - 0.012, mat="rubber", asm=a,
            bevel=0.002)
    lib.cyl("screen_washer_jet", (x_screen(1.374) + 0.002, 0, 1.374), (x_screen(1.374) - 0.012, 0, 1.382), 0.008,
            seg=14, mat="plastic_black", asm=a)


def build_windscreen():
    a = Asm("body_windscreen", "Windscreen frame", G, out=(-0.3, 0, 1), info={
        "Glass": "Flat, laminated",
        "Fixing": "Hinged to bulkhead",
    })
    z0, z1 = Z_SCUTTLE + 0.006, S.Z_SCREEN_TOP + 0.02
    yb, yt = y_upper(z0), y_upper(z1)
    outer = lib.fillet2d([(-yb, z0, 0.01), (yb, z0, 0.01), (yt, z1, 0.035), (-yt, z1, 0.035)], n=6)
    gb, gt = yb - 0.052, yt - 0.052
    hole = lib.fillet2d([(-gb, z0 + 0.046), (gb, z0 + 0.046), (gt, z1 - 0.046), (-gt, z1 - 0.046)], 0.060, 8)
    rake(lib.prism("screen_frame", outer, "YZ", X_SCREEN0, X_SCREEN0 + 0.028, holes=[hole],
                   mat=BODY, asm=a, bevel=0.004))
    for sy in (-1, 1):                                  # hinge arms at the lower corners, bolted to the scuttle
        y = sy * (yb - 0.022)
        rake(lib.prism(f"screen_hinge_arm_{sy}", lib.fillet2d([(y - 0.020, 1.296), (y + 0.020, 1.296),
                                                               (y + 0.020, 1.446), (y - 0.020, 1.446)], 0.016, 5),
                       "YZ", X_SCREEN0 - 0.022, X_SCREEN0 - 0.001, mat=BODY, asm=a, bevel=0.008, bevel_seg=4))
    for sy, sn, *_ in SIDES:                            # finishers on the inside of the pillars (IPC p.470, item 13)
        fz0, fz1 = z0 + 0.055, z1 - 0.060
        rake(lib.prism(f"screen_finisher_{sn}", lib.fillet2d([(sy * (y_upper(fz0) - 0.046), fz0), (sy * (y_upper(fz0) - 0.014), fz0),
                                                             (sy * (y_upper(fz1) - 0.014), fz1), (sy * (y_upper(fz1) - 0.046), fz1)],
                                                            0.008, 3), "YZ", X_SCREEN0 + 0.0282, X_SCREEN0 + 0.0345,
                       mat="plastic_grey", asm=a, bevel=0.002))
        rake(lib.prism(f"screen_hinge_gasket_{sn}", lib.rect2d(min(sy * (yb - 0.043), sy * (yb - 0.001)), max(sy * (yb - 0.043), sy * (yb - 0.001)),
                                                              1.2945, 1.372, 0.012, 4), "YZ", X_SCREEN0 - 0.0012, X_SCREEN0 - 0.0002,
                       mat="rubber", asm=a, bevel=0.0))
    sl = Asm("body_windscreen_seals", "Windscreen frame seals", G, parent=a, out=(0, 0, -1), info={
        "Between": "Frame and bulkhead, frame and roof",
    })
    lib.box("screen_base_seal", X_SCREEN0 - 0.002, X_SCREEN0 + 0.034, -yb, yb, Z_SCUTTLE, z0 + 0.002, mat="rubber",
            asm=sl, bevel=0.002)
    lib.box("screen_top_seal", x_screen(z1) - 0.003, x_screen(z1) + 0.032, -yt + 0.01, yt - 0.01, z1 - 0.001,
            z1 + 0.006, mat="rubber", asm=sl, bevel=0.002)
    g = Asm("body_windscreen_glass", "Windscreen glass", G, parent=a, out=(-1, 0, 0.3))

    def ring(d, r):
        return lib.fillet2d([(-gb - d, z0 + 0.046 - d), (gb + d, z0 + 0.046 - d), (gt + d, z1 - 0.046 + d),
                             (-gt - d, z1 - 0.046 + d)], r, 8)
    rake(lib.prism("screen_glass", ring(-0.004, 0.056), "YZ", X_SCREEN0 + 0.008, X_SCREEN0 + 0.014, mat="glass",
                   asm=g, bevel=0.0))
    rake(lib.prism("screen_seal", ring(0.014, 0.072), "YZ", X_SCREEN0 - 0.006, X_SCREEN0 + 0.0075,
                   holes=[ring(-0.014, 0.048)], mat="rubber", asm=g, bevel=0.003, bevel_seg=3))
    im = Asm("body_interior_mirror", "Interior mirror", G, parent=a, out=(1, 0, -0.2))
    xm, zm = x_screen(1.735) + 0.030, 1.735
    lib.cyl("mirror_foot", (xm - 0.001, 0, zm), (xm + 0.010, 0, zm), 0.018, seg=20, mat="plastic_black", asm=im)
    lib.tube("mirror_stem", [(xm + 0.010, 0, zm), (xm + 0.045, 0, zm - 0.030), (xm + 0.075, 0, zm - 0.055)], 0.006,
             fillet=0.02, seg=10, mat="plastic_black", asm=im)
    lib.box("mirror_shell", xm + 0.066, xm + 0.088, -0.115, 0.115, zm - 0.088, zm - 0.032, mat="plastic_black",
            asm=im, bevel=0.012, bevel_seg=4)
    lib.box("mirror_face", xm + 0.0875, xm + 0.0890, -0.106, 0.106, zm - 0.080, zm - 0.040, mat="mirror", asm=im,
            bevel=0.0)
    for sy, sn, ru_n, *_ in SIDES:
        sv = Asm(f"body_sun_visor_{sn}", f"Sun visor, {ru_n}", G, parent=a, out=(1, 0, -0.3))
        xv, zv = x_screen(1.770) + 0.050, 1.770
        lib.tube(f"visor_rod_{sn}", [(xv, sy * 0.170, zv), (xv, sy * 0.620, zv)], 0.004, seg=8, mat="zinc", asm=sv)
        lib.box(f"visor_pad_{sn}", xv + 0.002, xv + 0.150, sy * 0.185, sy * 0.600, zv - 0.007, zv + 0.007,
                rot=("Y", 8.0), mat="plastic_grey", asm=sv, bevel=0.006, bevel_seg=3)
        lib.box(f"visor_bracket_{sn}", x_screen(zv) + 0.0305, xv + 0.006, sy * 0.160, sy * 0.182, zv - 0.010, zv + 0.010,
                mat="plastic_black", asm=sv, bevel=0.003)
    w = Asm("body_wipers", "Wipers", G, parent=a, out=(-1, 0, 0.5))
    zp = 1.376                                          # spindles pass through the scuttle just under the frame
    for k, y in enumerate((-0.390, 0.190)):
        base = Vector((x_screen(zp), y, zp))
        nrm = Vector((-1, 0, RAKE)).normalized()
        lib.cyl(f"wiper_spindle_{k}", base, base + nrm * 0.024, 0.009, seg=16, mat="plastic_black", asm=w)
        lib.cyl(f"wiper_boss_{k}", base, base + nrm * 0.008, 0.014, seg=20, mat="rubber", asm=w)
        at = lambda yy, z, d: Vector((x_screen(z), yy, z)) + nrm * d
        tip = at(y + 0.250, 1.462, 0.024)
        lib.tube(f"wiper_arm_{k}", [base + nrm * 0.022, at(y + 0.06, 1.396, 0.030), tip],
                 0.0040, fillet=0.02, seg=10, mat="plastic_black", asm=w)
        d = Vector((0, 0.985, 0.17)).normalized()       # blades lie along the bottom of the glass
        d = Vector((d.z * RAKE, d.y, d.z)).normalized()
        c0, c1 = tip - d * 0.205, tip + d * 0.205
        lib.tube(f"wiper_blade_back_{k}", [c0 - nrm * 0.004, c1 - nrm * 0.004], 0.0035, seg=8, mat="plastic_black",
                 asm=w)
        secs = []
        for c in (c0, c1):
            u = nrm.cross(d).normalized() * 0.003
            secs.append([c - nrm * 0.006 - u, c - nrm * 0.006 + u, c - nrm * 0.0150 + u * 0.3,
                         c - nrm * 0.0150 - u * 0.3])
        lib.loft(f"wiper_blade_{k}", secs, mat="rubber", asm=w)


def build_door(sy, sn, ru_n, ru_f, ru_m):
    a = Asm(f"body_door_{sn}", f"Front door, {ru_f}", G, out=(0, sy, 0), info={
        "Construction": "Steel frame, aluminium skin",
        "Hinges": "External, on bulkhead door pillar",
    })
    x0, x1 = S.X_DOOR_FRONT + 0.006, S.X_DOOR_REAR - 0.006
    zb = 0.606
    yo = S.Y_BODY
    yd = S.Y_UPPER_WAIST
    xf = lambda z: x_screen(z) + 0.032                  # front edge above the ledge: behind the windscreen pillar
    # skin with the shoulder, a hole behind the outside handle
    skin = lib.prism(f"door_skin_{sn}", side_profile(sy, zb, yd - 0.004), "YZ", x0, x1, mat=BODY, asm=a, bevel=0.0,
                     smooth=35)
    lib.boolean_cut(skin, [
        lib.prism("cut", lib.fillet2d([(1.350, 0.972), (1.462, 0.972), (1.462, 0.998), (1.440, 1.026), (1.372, 1.026),
                                       (1.350, 0.998)], 0.010, 4), "XZ", sy * 0.82, sy * 0.86, bevel=0.0)])
    fr = lib.box(f"door_frame_{sn}", x0 + 0.004, x1 - 0.004, sy * 0.800, sy * 0.822, zb + 0.004, Z_SHOULDER - 0.004,
                 mat=BODY, asm=a, bevel=0.004)
    slot = lambda: lib.box("cut", x1 - 0.022, x1 + 0.020, sy * 0.760, sy * 0.8145, 0.9815, 0.9985, bevel=0.0)   # striker pin enters here
    lib.boolean_cut(fr, [slot(), lib.box("cut", x1 - 0.0455, x1 + 0.020, sy * 0.760, sy * 0.8205, 0.9395, 1.0405, bevel=0.0)])
    lib.loft(f"handle_dish_{sn}", [[(x, sy * y, z) for x, z in lib.fillet2d(
        [(1.406 - 0.058 * k, 0.970 + 0.02 * (1 - k)), (1.406 + 0.058 * k, 0.970 + 0.02 * (1 - k)),
         (1.406 + 0.036 * k, 1.030 - 0.02 * (1 - k)), (1.406 - 0.036 * k, 1.030 - 0.02 * (1 - k))], 0.012 * k, 4)]
        for y, k in ((yo - SK, 1.0), (yo - 0.014, 0.85), (yo - 0.021, 0.55))], mat=BODY, asm=a, smooth=60)
    upper = [(xf(Z_LEDGE - 0.004), Z_LEDGE - 0.004), (x1, Z_LEDGE - 0.004), (x1, Z_SILL_W), (xf(Z_SILL_W), Z_SILL_W)]
    lib.prism(f"door_waist_{sn}", upper, "XZ", sy * (yd - 0.024), sy * yd, mat=BODY, asm=a, bevel=0.003)
    lib.box(f"door_waist_strip_{sn}", xf(Z_SILL_W) + 0.050, x1 - 0.052, sy * (yd - 0.004), sy * (yd + 0.004),
            Z_SILL_W - 0.004, Z_SILL_W + 0.012, mat="rubber", asm=a, bevel=0.002)

    # window frame, leaning in with the upper body
    # one welded piece with the door on this car (the military catalogue has a separate top)
    zt0, zt1 = Z_SILL_W, S.Z_SCREEN_TOP - 0.002
    outer = lib.fillet2d([(xf(zt0), zt0, 0), (x1, zt0, 0), (x1, zt1, 0.02), (xf(zt1), zt1, 0.03)], n=5)

    def light(d, r):                                    # window opening, d = grow outward
        return lib.fillet2d([(xf(zt0) + 0.046 - d, zt0 + 0.012 - d), (x1 - 0.056 + d, zt0 + 0.012 - d),
                             (x1 - 0.056 + d, zt1 - 0.046 + d), (xf(zt1) + 0.050 - d, zt1 - 0.046 + d)], r, 6)
    tf = tilt(lib.prism(f"door_top_frame_{sn}", outer, "XZ", sy * (yd - 0.024), sy * yd,
                        holes=[light(0.0, 0.030)], mat=BODY, asm=a, bevel=0.003), sy)
    lib.boolean_cut(tf, [tilt(lib.prism("cut", light(0.0065, 0.0365), "XZ", sy * (yd - 0.030), sy * (yd - 0.0018), bevel=0.0), sy)])
    gl = Asm(f"body_door_glass_{sn}", f"Door glass, {ru_n}", G, parent=a, out=(0, sy * 0.3, 1))
    tilt(lib.prism(f"door_glass_{sn}", light(0.006, 0.036), "XZ", sy * (yd - 0.014), sy * (yd - 0.009),
                   mat="glass", asm=gl, bevel=0.0), sy)
    tilt(lib.prism(f"door_glass_channel_{sn}", light(0.004, 0.034), "XZ", sy * (yd - 0.0085), sy * (yd - 0.002),
                   holes=[light(-0.008, 0.024)], mat="rubber", asm=gl, bevel=0.001), sy)

    tilt(lib.prism(f"door_glass_retainer_{sn}", light(0.016, 0.044), "XZ", sy * (yd - 0.0262), sy * (yd - 0.0243),
                   holes=[light(-0.004, 0.028)], mat=BODY, asm=gl, bevel=0.0005), sy)
    rx0, rx1, rz0, rz1 = xf(zt0) + 0.040, x1 - 0.050, zt0 + 0.006, zt1 - 0.040
    rs = [(lerp(xf(rz1) + 0.075, rx1 - 0.03, k / 4), rz1) for k in range(5)] + [(rx1, lerp(rz0 + 0.08, rz1 - 0.06, k / 2)) for k in range(3)]
    rs += [(lerp(xf(rz0) + 0.085, rx1 - 0.03, k / 3), rz0) for k in range(4)]
    rs += [(xf(z) + 0.043, z) for z in (lerp(rz0 + 0.08, rz1 - 0.08, k / 2) for k in range(3))]
    tilt(lib.join(f"door_glass_retainer_screws_{sn}", [lib.cyl("s", (x, sy * (yd - 0.0262), z), (x, sy * (yd - 0.0284), z), 0.0042, seg=10,
                                                              mat="zinc") for x, z in rs], asm=gl), sy)
    tr = Asm(f"body_door_trim_{sn}", f"Door trim casing, {ru_f}", G, parent=a, out=(0, -sy, 0))
    yt = 0.776                                          # inner face of the casing
    PG = "plastic_grey"
    lib.prism(f"door_card_{sn}", lib.fillet2d([(x0 + 0.032, zb + 0.036), (x1 - 0.020, zb + 0.036), (x1 - 0.020, 1.245),
                                               (xf(1.245) + 0.012, 1.245), (x0 + 0.032, 1.120)], 0.018, 4),
              "XZ", sy * yt, sy * (yt + 0.022), mat=PG, asm=tr, bevel=0.005, bevel_seg=3)
    rim = lib.fillet2d([(0.760, 1.010), (1.440, 1.010), (1.440, 1.180), (0.800, 1.180)], 0.030, 5)
    lib.prism(f"door_card_panel_{sn}", rim, "XZ", sy * (yt - 0.007), sy * (yt + 0.002), mat=PG, asm=tr, bevel=0.005,
              bevel_seg=3)                              # raised field that carries the pull and the release
    for k, z in enumerate((0.740, 0.900, 0.975)):       # the three moulded steps across the casing
        lib.box(f"door_card_step_{sn}_{k}", x0 + 0.030, x1 - 0.028, sy * (yt - 0.0025), sy * (yt + 0.002), z - 0.004,
                z + 0.004, mat=PG, asm=tr, bevel=0.002)
    lib.tube(f"door_pull_{sn}", [(1.040, sy * (yt - 0.004), 1.120), (1.052, sy * (yt - 0.036), 1.124),
                                 (1.208, sy * (yt - 0.036), 1.124), (1.220, sy * (yt - 0.004), 1.120)], 0.012,
             fillet=0.022, seg=12, mat="plastic_black", asm=tr)
    # release lever in its recess, at the front, below the window
    lib.prism(f"door_release_bezel_{sn}", lib.rect2d(0.800, 0.905, 1.075, 1.135, 0.008), "XZ", sy * (yt - 0.012),
              sy * (yt - 0.005), holes=[lib.rect2d(0.812, 0.893, 1.087, 1.123, 0.005)], mat="plastic_black", asm=tr,
              bevel=0.002)
    lib.box(f"door_release_{sn}", 0.815, 0.862, sy * (yt - 0.015), sy * (yt - 0.007), 1.090, 1.120,
            mat="plastic_black", asm=tr, bevel=0.003)
    # sill-button recess at the rear top corner
    lib.prism(f"door_lock_bezel_{sn}", lib.rect2d(1.472, 1.512, 1.160, 1.232, 0.006), "XZ", sy * (yt - 0.004),
              sy * (yt + 0.003), holes=[lib.rect2d(1.479, 1.505, 1.168, 1.224, 0.004)], mat="plastic_black", asm=tr,
              bevel=0.0015)
    lib.box(f"door_lock_lever_{sn}", 1.483, 1.501, sy * (yt - 0.008), sy * (yt + 0.002), 1.196, 1.222,
            mat="plastic_black", asm=tr, bevel=0.003)
    # window winder: boss, cranked arm, knob
    w0 = (0.880, 0.930)
    lib.cyl(f"window_winder_{sn}", (w0[0], sy * yt, w0[1]), (w0[0], sy * (yt - 0.018), w0[1]), 0.020, seg=20,
            mat="plastic_black", asm=tr, edge=0.003)
    lib.loft(f"window_winder_arm_{sn}", [[(x + dx, sy * y, z + dz) for dx, dz in ((-hw, 0), (0, -hw), (hw, 0), (0, hw))]
                                         for x, y, z, hw in ((w0[0], yt - 0.015, w0[1], 0.012),
                                                             (w0[0] + 0.028, yt - 0.024, w0[1] - 0.040, 0.009),
                                                             (w0[0] + 0.052, yt - 0.027, w0[1] - 0.080, 0.008))],
             mat="plastic_black", asm=tr, smooth=60, bevel=0.002)
    lib.cyl(f"window_winder_knob_{sn}", (w0[0] + 0.052, sy * (yt - 0.022), w0[1] - 0.080),
            (w0[0] + 0.052, sy * (yt - 0.052), w0[1] - 0.080), 0.012, seg=18, edge=0.003, mat="plastic_black", asm=tr)

    # flush black handle across the dish: grip, push button, lock (height from the drawing, z 0.99)
    hd = Asm(f"body_door_handle_{sn}", f"Door handle, {ru_f}", G, parent=a, out=(0, sy, 0))
    lib.prism(f"handle_bar_{sn}", lib.fillet2d([(1.330, 0.968), (1.492, 0.968), (1.492, 0.996), (1.480, 1.002),
                                                (1.345, 1.002), (1.330, 0.996)], 0.006, 4), "XZ",
              sy * (yo + 0.0005), sy * (yo + 0.016), mat="plastic_black", asm=hd, bevel=0.004, bevel_seg=3)
    lib.box(f"handle_flap_{sn}", 1.385, 1.440, sy * (yo + 0.012), sy * (yo + 0.018), 0.973, 0.996,
            mat="plastic_black", asm=hd, bevel=0.002)
    lib.cyl(f"door_lock_{sn}", (1.350, sy * (yo + 0.014), 0.985), (1.350, sy * (yo + 0.018), 0.985), 0.0095,
            seg=20, mat="chrome", asm=hd)
    la = lib.box(f"door_latch_{sn}", x1 - 0.045, x1 + 0.001, sy * 0.7985, sy * 0.820, 0.940, 1.040,
                 mat="zinc", asm=hd, bevel=0.002)
    lib.boolean_cut(la, [slot()])

    hg = Asm(f"body_door_hinges_{sn}", f"Door hinges, {ru_f}", G, parent=a, out=(-0.5, sy, 0))
    xh = S.X_DOOR_FRONT + 0.001
    for k, (z, yh) in enumerate(((0.694, yo), (1.196, yd))):
        dx = x_screen(z) + 0.028 - xh if k else 0.0     # the upper one sits on the leaning pillar
        ys = yh + 0.0008
        for tag, u0, u1 in (("door", 0.003, 0.064), ("post", -0.038, -0.003)):    # thick cast leaves (IPC p.473)
            lib.prism(f"hinge_leaf_{tag}_{sn}_{k}", lib.fillet2d([(xh + dx + u0, z - 0.034), (xh + dx + u1, z - 0.034),
                                                                  (xh + dx + u1, z + 0.034), (xh + dx + u0, z + 0.034)],
                                                                 0.009, 4), "XZ", sy * ys, sy * (ys + 0.013), mat=BODY,
                      asm=hg, bevel=0.0035, bevel_seg=3)
        for tag, za, zb_ in (("a", -0.038, -0.014), ("b", -0.013, 0.013), ("c", 0.014, 0.038)):
            lib.cyl(f"hinge_knuckle_{tag}_{sn}_{k}", (xh + dx, sy * (ys + 0.012), z + za), (xh + dx, sy * (ys + 0.012), z + zb_),
                    0.0105, seg=22, mat=BODY, asm=hg, edge=0.0015)
        lib.cyl(f"hinge_pin_{sn}_{k}", (xh + dx, sy * (ys + 0.012), z - 0.041), (xh + dx, sy * (ys + 0.012), z + (0.0376 if k else 0.041)),
                0.0050, seg=14, mat="zinc", asm=hg)
        for q in (0.042, -0.022):                       # countersunk screws, two in each leaf
            for v_ in (-0.019, 0.019):
                p = Vector((xh + dx + q, sy * (ys + 0.0128), z + v_))
                lib.lathe(f"hinge_screw_{sn}_{k}_{q}_{v_}", [(0.0075, 0.0), (0.0072, 0.0012), (0.0030, 0.0012), (0.0030, -0.001),
                                                            (0.0, -0.001)], origin=p, axis=(0, sy, 0), seg=18, mat="zinc", asm=hg)

    # mirror on a short black arm clamped to the upper hinge
    mi = Asm(f"body_mirror_{sn}", f"Door mirror, {ru_n}", G, parent=a, out=(0, sy, 0.3))
    xq = xh + x_screen(1.196) + 0.028 - xh
    p0 = Vector((xq + 0.020, sy * (yd + 0.018), 1.243))
    p1 = Vector((xq + 0.075, sy * 0.905, 1.252))
    lib.box(f"mirror_base_{sn}", xq - 0.016, xq + 0.040, sy * (yd + 0.0005), sy * (yd + 0.012), 1.2345, 1.2645,
            mat="plastic_black", asm=mi, bevel=0.004, bevel_seg=3)
    # pivot barrel, tapered cast arm, ball joint under the head (photo of a 1998 car)
    pv = Vector((xq + 0.012, sy * (yd + 0.024), 0))
    lib.cyl(f"mirror_pivot_{sn}", (pv.x, pv.y, 1.2345), (pv.x, pv.y, 1.2740), 0.0145, seg=24, mat="plastic_black", asm=mi,
            edge=0.004)
    d_ = Vector((p1.x - pv.x, p1.y - pv.y, 0)).normalized()
    s_ = Vector((-d_.y, d_.x, 0))
    secs = []
    for q, hw, hh in ((0.0, 0.0085, 0.017), (0.35, 0.0085, 0.0155), (0.75, 0.0078, 0.0115), (1.0, 0.0075, 0.0100)):
        m_ = Vector((pv.x, pv.y, 1.244)).lerp(Vector((p1.x, p1.y, 1.250)), q)
        secs.append([m_ + s_ * (hw * math.cos(b)) + Vector((0, 0, hh * math.sin(b))) for b in
                     [2 * math.pi * j / 16 for j in range(16)]])
    lib.loft(f"mirror_arm_{sn}", secs, mat="plastic_black", asm=mi, smooth=60)
    lib.cyl(f"mirror_knuckle_{sn}", p1 + Vector((0, 0, -0.016)), p1 + Vector((0, 0, 0.020)), 0.0125, seg=22, mat="plastic_black",
            asm=mi, edge=0.004)
    lib.cyl(f"mirror_stem_{sn}", p1 + Vector((0, 0, 0.018)), p1 + Vector((0.002, sy * 0.002, 0.050)), 0.0080, seg=16,
            mat="plastic_black", asm=mi)
    hc = p1 + Vector((0.004, sy * 0.004, 0.142))
    ov = lambda w, h, r_: [(sy * hc.y + u, hc.z + v_) for u, v_ in lib.rect2d(-w, w, -h, h, r_, 7)]
    lib.loft(f"mirror_head_{sn}", [[(hc.x + dx_, sy * y, z) for y, z in ov(w, h, r_)] for dx_, w, h, r_ in
                                   ((-0.030, 0.036, 0.068, 0.020), (-0.027, 0.050, 0.083, 0.026), (-0.018, 0.060, 0.094, 0.028),
                                    (-0.004, 0.0655, 0.0995, 0.028), (0.012, 0.067, 0.101, 0.028), (0.016, 0.0655, 0.0995, 0.027))],
             mat="plastic_black", asm=mi, smooth=50)
    lib.prism(f"mirror_glass_{sn}", [(sy * y, z) for y, z in ov(0.059, 0.093, 0.021)], "YZ", hc.x + 0.0162, hc.x + 0.0172,
              mat="mirror", asm=mi, bevel=0.0)

    s = Asm(f"body_sill_{sn}", f"Sill panel, {ru_m}", G, out=(0, sy, -0.5), info={"Material": "Aluminium section"})
    # two pieces that meet under the rear edge of the door; the rear one is cut off at a slant to the arch (IPC p.455)
    zs0, zs1 = 0.523, 0.596
    for tag, pts, xsc in (("front", [(0.486, zs0), (1.566, zs0), (1.566, zs1), (0.486, zs1)], frange(0.56, 1.50, 6)),
                          ("rear", [(1.572, zs0), (1.832, zs0), (1.882, zs1), (1.572, zs1)], (1.61, 1.72, 1.83))):
        lib.prism(f"sill_{tag}_{sn}", pts, "XZ", sy * 0.800, sy * (yo - 0.002), mat=BODY, asm=s, bevel=0.005, bevel_seg=3)
        heads(f"sill_screws_{tag}_{sn}", [(x, sy * (yo - 0.002), 0.582) for x in xsc], (0, sy, 0), 0.006, 0.003, mat=BODY, asm=s)


def build_tub():
    a = Asm("body_tub", "Rear body tub", G, out=(0.3, 0, 1), info={
        "Material": "Aluminium alloy on steel reinforcements",
        "Comprises": "Side panels, floor, wheel boxes, rear posts",
    })
    x0, x1 = S.X_DOOR_REAR, S.X_BODY_REAR
    yo, yu = S.Y_BODY, S.Y_UPPER_WAIST
    ar = arch(S.X_REAR_AXLE, zf=0.600, zr=0.630)
    FX, FZ = (1.742, 1.866), (0.812, 0.984)             # fuel filler opening, ahead of the right rear arch
    YB = 0.470                                          # inner wall of the wheel boxes
    ZB = 1.000                                          # their top, which the benches stand on
    # sill of the rear door opening: seal with the strip that holds it, 7 screws (IPC p.480, items 8-10)
    lib.box("tub_door_seal_low", x1 - 0.034, x1 - 0.020, -0.440, 0.440, S.Z_TUB_FLOOR + 0.0045, S.Z_TUB_FLOOR + 0.016, mat="rubber", asm=a,
            bevel=0.003)
    lib.box("tub_door_seal_retainer", x1 - 0.062, x1 - 0.0345, -0.440, 0.440, S.Z_TUB_FLOOR + 0.0045, S.Z_TUB_FLOOR + 0.0075, mat="zinc",
            asm=a, bevel=0.0008)
    heads("tub_door_seal_screws", [(x1 - 0.048, y, S.Z_TUB_FLOOR + 0.0075) for y in frange(-0.40, 0.40, 7)], (0, 0, 1), 0.005, 0.0025,
          mat="zinc", asm=a)
    for sy, sn, ru_n, ru_f, ru_m in SIDES:
        st = [(x0, 0.0), (x1 - 0.020, 0.0), (x1 - 0.012, 0.0015), (x1 - 0.006, 0.005), (x1 - 0.002, 0.010),
              (x1, 0.016)]
        skin = lib.loft_yz(f"tub_side_{sn}", [(x, side_profile(sy, 0.560, yu - 0.004, off)) for x, off in st],
                           mat=BODY, asm=a, smooth=35)
        cut = [lib.prism("cut", [(x0 - 0.05, 0.600)] + ar + [(x1 + 0.05, 0.630),
                                                                              (x1 + 0.05, 0.40), (x0 - 0.05, 0.40)],
                         "XZ", sy * 0.70, sy * 0.90, bevel=0.0)]
        if sy > 0:
            cut.append(lib.prism("cut", lib.rect2d(*FX, *FZ, 0.022, 5), "XZ", 0.80, 0.90, bevel=0.0))
        lib.boolean_cut(skin, cut)
        # waist capping: the vertical strip the upper body stands on
        lib.box(f"tub_capping_{sn}", x0, x1 - 0.002, sy * (yu - 0.022), sy * (yu + 0.002), Z_LEDGE - 0.006,
                Z_UP0 - 0.003, mat=BODY, asm=a, bevel=0.003)
        heads(f"tub_capping_bolts_{sn}", [(x, sy * (yu + 0.002), 1.190) for x in frange(x0 + 0.07, x1 - 0.07, 8)],
              (0, sy, 0), asm=a)
        # wheel box: runs the whole length of the load space, flat top, closed ends
        sec = [(YB, S.Z_TUB_FLOOR), (YB, ZB), (yo - 0.006, ZB), (yo - 0.006, ZB - SK), (YB + SK, ZB - SK),
               (YB + SK, S.Z_TUB_FLOOR)]
        if sy > 0:                                      # it steps round the filler funnel
            lib.prism(f"wheelbox_{sn}", [(sy * y, z) for y, z in sec], "YZ", 1.890, x1 - 0.008, mat=BODY, asm=a)
            n = [(YB, S.Z_TUB_FLOOR), (YB, ZB), (0.752, ZB), (0.752, ZB - SK), (YB + SK, ZB - SK),
                 (YB + SK, S.Z_TUB_FLOOR)]
            lib.prism(f"wheelbox_front_{sn}", [(sy * y, z) for y, z in n], "YZ", x0 + 0.006, 1.890, mat=BODY, asm=a)
        else:
            lib.prism(f"wheelbox_{sn}", [(sy * y, z) for y, z in sec], "YZ", x0 + 0.006, x1 - 0.008, mat=BODY, asm=a)
        heads(f"wheelbox_rivets_{sn}", [(x, sy * YB, 0.745) for x in frange(x0 + 0.08, x1 - 0.08, 15)], (0, -sy, 0),
              0.005, 0.0025, asm=a)
        # rear end (lamp) panel, the corner strip that carries the lamps, screws round it
        m = lambda pts: [(sy * y, z) for y, z in pts]
        LX = dict(stop=(0.786, 1.066), ind=(0.786, 0.833), rect=(0.648, 0.826))
        holes = [m(lib.circle2d(*LX["stop"], 0.030, 20)), m(lib.circle2d(*LX["ind"], 0.030, 20)),
                 m(lib.rect2d(LX["rect"][0] - 0.050, LX["rect"][0] + 0.050, LX["rect"][1] - 0.030, LX["rect"][1] + 0.030,
                              0.006))]
        pan = lib.fillet2d([(0.462, 0.700, 0), (yo - 0.016, 0.632, 0.004), (yo - 0.016, Z_LEDGE - 0.016, R_SH),
                            (0.462, Z_LEDGE - 0.016, 0)], n=7)
        lib.prism(f"tub_rear_panel_{sn}", m(pan), "YZ", x1 - SK, x1 + 0.0005, holes=holes, mat=BODY, asm=a, bevel=0.001)
        strip = lib.fillet2d([(0.735, 0.706), (yo - 0.022, 0.706), (yo - 0.022, 1.108), (0.735, 1.108), (0.735, 0.955),
                              (0.735, 0.955)][:4], 0.018, 5)
        lib.prism(f"tub_corner_strip_{sn}", m(strip), "YZ", x1, x1 + 0.0018, holes=[m(lib.circle2d(*LX["stop"], 0.030, 20)),
                                                                                  m(lib.circle2d(*LX["ind"], 0.030, 20))],
                  mat=BODY, asm=a, bevel=0.0006)
        lib.box(f"tub_rear_capping_{sn}", x1 - 0.022, x1 + 0.002, sy * 0.466, sy * yu, Z_LEDGE - 0.018, Z_UP0 - 0.003,
                mat=BODY, asm=a, bevel=0.003)
        heads(f"tub_rear_rivets_{sn}", [(x1 + 0.002, sy * y, 1.190) for y in (0.50, 0.60, 0.70, 0.78)] +
              [(x1 + 0.0018, sy * 0.812, z) for z in (0.725, 0.950, 1.000)] +
              [(x1 + 0.0018, sy * 0.747, z) for z in (0.725, 0.900, 1.094)], (1, 0, 0), 0.006, 0.0035, asm=a)
        lib.box(f"tub_rear_post_{sn}", x1 - 0.05, x1 - 0.001, sy * 0.466, sy * 0.478, 0.705, Z_UP0 - 0.004, mat=BODY, asm=a)
        lib.box(f"tub_rear_post_flange_{sn}", x1 - 0.05, x1 - 0.0185, sy * 0.444, sy * 0.468, 0.734, Z_UP0 - 0.004, mat=BODY, asm=a)
        # gusset at the head of the door post
        lib.prism(f"tub_post_gusset_{sn}", m([(0.470, 1.128), (0.545, 1.128), (0.532, 1.040), (0.505, 1.028),
                                              (0.470, 1.028)]), "YZ", x1, x1 + 0.0015, mat=BODY, asm=a, bevel=0.0005)
        heads(f"tub_post_gusset_rivets_{sn}", [(x1 + 0.0015, sy * y, z) for y, z in ((0.486, 1.112), (0.528, 1.112),
                                                                                    (0.520, 1.046), (0.486, 1.046))],
              (1, 0, 0), 0.0045, 0.0025, asm=a)

        eb = Asm(f"body_tub_eyebrow_{sn}", f"Wheel arch eyebrow, rear {ru_m}", G, parent=a,
                 out=(0, sy, 0), info={"Material": "Black plastic"})
        strip_along(f"eyebrow_R_{sn}", ar, eyebrow_ring(sy), mat="plastic_black", asm=eb, smooth=50)
        arch_rivets(f"eyebrow_R_rivets_{sn}", ar, sy, 12, eb)
        # door striker on the post behind the door
        lib.box(f"striker_plate_{sn}", x0 - 0.0035, x0 + 0.0005, sy * 0.786, sy * 0.826, 0.945, 1.035, mat="zinc", asm=a, bevel=0.001)
        lib.cyl(f"striker_pin_{sn}", (x0 - 0.0035, sy * 0.806, 0.990), (x0 - 0.016, sy * 0.806, 0.990), 0.0065, seg=16, mat="zinc",
                asm=a)
        heads(f"striker_screws_{sn}", [(x0 - 0.0035, sy * 0.806, z) for z in (0.958, 1.022)], (-1, 0, 0), 0.0055, 0.0025, mat="zinc",
              asm=a)
        # cover over the backs of the rear lamps, inside the load space (IPC p.497)
        cp = Asm(f"body_lamp_cover_{sn}", f"Rear lamp cover panel, {ru_f}", G, parent=a, out=(-1, 0, 0.3))
        lib.prism(f"lamp_cover_{sn}", m([(0.500, 1.002), (0.768, 1.002), (0.768, 1.132), (0.500, 1.132)]), "YZ", x1 - 0.082,
                  x1 - 0.079, mat=BODY, asm=cp, bevel=0.0008)
        lib.prism(f"lamp_cover_side_{sn}", [(x1 - 0.082, 1.002), (x1 - 0.054, 1.002), (x1 - 0.054, 1.132), (x1 - 0.082, 1.132)], "XZ",
                  sy * 0.497, sy * 0.500, mat=BODY, asm=cp, bevel=0.0)
        heads(f"lamp_cover_screws_{sn}", [(x1 - 0.082, sy * y, z) for y in (0.520, 0.634, 0.748) for z in (1.016, 1.118)],
              (-1, 0, 0), 0.0045, 0.0025, mat="zinc", asm=cp)
        lc = Asm(f"body_lamps_R_{sn}", f"Rear lamps, {ru_f}", G, parent=a, out=(1, 0, 0))
        ax, xl = (1, 0, 0), x1 + 0.0018
        lamp(f"stoptail_{sn}", (xl, sy * LX["stop"][0], LX["stop"][1]), ax, 0.036, "lamp_red", lc)
        lamp(f"indicator_R_{sn}", (xl, sy * LX["ind"][0], LX["ind"][1]), ax, 0.036, "lamp_amber", lc)
        # rectangular lamp inboard: rear fog on the left, reversing on the right
        fy, fz = LX["rect"]
        kind = "foglamp" if sy < 0 else "reversing_lamp"
        lib.prism(f"{kind}_body", m(lib.rect2d(fy - 0.062, fy + 0.062, fz - 0.045, fz + 0.045, 0.010)), "YZ",
                  x1 + 0.001, x1 + 0.026, mat="plastic_black", asm=lc, bevel=0.004, bevel_seg=3)
        lib.prism(f"{kind}_reflector", m(lib.rect2d(fy - 0.052, fy + 0.052, fz - 0.035, fz + 0.035, 0.005)), "YZ", x1 + 0.0255,
                  x1 + 0.0268, mat="plastic_white", asm=lc, bevel=0.0)
        lib.prism(f"{kind}_lens", m(lib.rect2d(fy - 0.056, fy + 0.056, fz - 0.039, fz + 0.039, 0.007)), "YZ",
                  x1 + 0.0270, x1 + 0.040, mat="lamp_red" if sy < 0 else "lamp_clear", asm=lc, bevel=0.004,
                  bevel_seg=3)
        heads(f"{kind}_screws", [(x1 + 0.040, sy * (fy + q), fz) for q in (-0.050, 0.050)], ax, 0.0035, 0.002,
              mat="zinc", asm=lc)
        lib.prism(f"reflector_R_{sn}", m([(0.742, 0.754), (0.754, 0.737), (0.818, 0.737), (0.826, 0.754),
                                          (0.818, 0.771), (0.754, 0.771)]), "YZ", xl, xl + 0.008,
                  mat="lamp_red", asm=lc, bevel=0.002)
        mf = Asm(f"body_mudflap_R_{sn}", f"Mudflap, rear {ru_m}", G, parent=a, out=(0, 0, -1))
        lib.box(f"mudflap_R_{sn}", 2.842, 2.850, sy * 0.60, sy * 0.87, 0.34, 0.62, mat="rubber", asm=mf,
                bevel=0.002)
        lib.box(f"mudflap_R_bracket_{sn}", 2.838, 2.854, sy * 0.60, sy * 0.835, 0.595, 0.630, mat="paint_chassis", asm=mf)
    # number-plate lamp beside the door and the maker's oval on the other side
    pl = Asm("body_plate_lamp", "Number plate lamp", G, parent=a, out=(1, 0, 0))
    lib.box("plate_lamp_plinth", x1, x1 + 0.008, -0.722, -0.572, 1.088, 1.130, mat="rubber", asm=pl, bevel=0.003)
    lib.loft("plate_lamp_body", [[(x1 + 0.008 + d, y, z) for y, z in lib.rect2d(-0.720 + q, -0.574 - q, 1.090 + v,
                                                                                1.130 - u, 0.010, 4)]
                                 for d, q, u, v in ((0.0, 0.0, 0.0, 0.0), (0.030, 0.004, 0.004, 0.0), (0.048, 0.012, 0.012, 0.0))],
             mat="plastic_black", asm=pl, smooth=50, bevel=0.002)
    lib.box("plate_lamp_lens", x1 + 0.014, x1 + 0.046, -0.700, -0.594, 1.0855, 1.0905, mat="lamp_clear", asm=pl, bevel=0.001)
    heads("plate_lamp_screw", [(x1 + 0.056, -0.647, 1.104)], (1, 0, 0), 0.004, 0.002, mat="zinc", asm=pl)
    build_badge(a, x1, 0.628, 0.985, a=0.036, b=0.018, key="body_badge_rear", label="Maker's oval, rear", rear=True)

    # hole on the right for the fuel filler and breather hoses
    lib.prism("tub_floor", lib.rect2d(x0 + 0.006, x1 - 0.004, -(yo - 0.008), yo - 0.008, 0.001, 1), "XY", S.Z_TUB_FLOOR - 0.005,
              S.Z_TUB_FLOOR, holes=[lib.rect2d(1.700, 1.800, 0.615, 0.725, 0.020, 4)], mat=BODY, asm=a)
    ribs = [lib.box("r", x0 + 0.10, x1 - 0.06, y - 0.012, y + 0.012, S.Z_TUB_FLOOR, S.Z_TUB_FLOOR + 0.003,
                    mat=BODY, bevel=0.0) for y in (-0.40, -0.30, -0.20, -0.10, 0.0, 0.10, 0.20, 0.30, 0.40)]
    lib.join("tub_floor_ribs", ribs, asm=a)
    # bulkhead behind the front seats: tall, with a top rail, a horizontal swage and rows of rivets (IPC p.489)
    half = [(y, z) for y, z in side_profile(1, 0.660, 0.780, off=0.0045)[:9]]
    lib.prism("tub_front_panel", [(-y, z) for y, z in half[::-1]] + half, "YZ", x0, x0 + SK, mat=BODY, asm=a, bevel=0.0)
    lib.box("tub_front_rail", x0, x0 + 0.030, -(yu - 0.024), yu - 0.024, Z_LEDGE - 0.010, Z_UP0 - 0.010, mat=BODY, asm=a,
            bevel=0.004)
    lib.box("tub_front_swage", x0 - 0.010, x0, -0.78, 0.78, 0.985, 1.010, mat=BODY, asm=a, bevel=0.005)
    for sy in (-1, 1):                                  # cover plates over the belt anchorages
        lib.box(f"tub_front_cover_{sy}", x0 - 0.002, x0, sy * 0.40, sy * 0.60, 0.800, 0.920, mat=BODY, asm=a, bevel=0.001)
        heads(f"tub_front_cover_screws_{sy}", [(x0 - 0.002, sy * y, z) for y in (0.415, 0.585) for z in (0.815, 0.905)],
              (-1, 0, 0), 0.005, 0.0025, mat="zinc", asm=a)
    heads("tub_front_rivets", [(x0, y, 1.120) for y in frange(-0.76, 0.76, 17)] +
          [(x0, y, 0.690) for y in frange(-0.76, 0.76, 17)], (-1, 0, 0), 0.0045, 0.0025, asm=a)
    lib.box("tub_rear_sill", x1 - 0.034, x1 + 0.002, -0.461, 0.461, 0.700, 0.732, mat="alu", asm=a,
            bevel=0.004)
    fc = Asm("body_fuel_cap", "Fuel filler cap", G, parent=a, out=(0, 1, 0))
    # square funnel, painted with the body; the cap sits deep in it, tilted up
    fcx, fcz = sum(FX) / 2, sum(FZ) / 2
    out_ = lib.rect2d(FX[0] - 0.006, FX[1] + 0.006, FZ[0] - 0.006, FZ[1] + 0.006, 0.026, 5)
    rings = []
    for y, k in ((yo + 0.0015, 1.0), (yo - 0.004, 0.97), (yo - 0.070, 0.72)):
        rings.append([(fcx + (x - fcx) * k, y, fcz + (z - fcz) * k) for x, z in out_])
    back = [(fcx + (x - fcx) * 0.69, yo - 0.073, fcz + (z - fcz) * 0.70) for x, z in out_]
    back2 = [(fcx + (x - fcx) * 0.94, yo - 0.003, fcz + (z - fcz) * 0.94) for x, z in out_]
    lib.loft("filler_cup", [back] + rings[::-1] + [back2, [(p[0], p[1] + 0.004, p[2]) for p in back]], mat=BODY, asm=a,
             smooth=40)
    lib.cyl("filler_neck", (fcx, yo - 0.070, fcz + 0.008), (fcx, yo - 0.050, fcz + 0.010), 0.034, seg=28, mat="plastic_black",
            asm=a)
    lib.cyl("filler_cap", (fcx, yo - 0.050, fcz + 0.010), (fcx, yo - 0.030, fcz + 0.012), 0.037, seg=32,
            edge=0.004, mat="plastic_black", asm=fc)
    lib.box("filler_cap_grip", fcx - 0.032, fcx + 0.032, yo - 0.030, yo - 0.016, fcz + 0.004, fcz + 0.020,
            mat="plastic_black", asm=fc, bevel=0.004)
    lib.cyl("filler_cap_lock", (fcx, yo - 0.016, fcz + 0.012), (fcx, yo - 0.0145, fcz + 0.012), 0.007, seg=16,
            mat="chrome", asm=fc)
    lib.box("filler_label", fcx - 0.036, fcx + 0.036, yo - 0.0705, yo - 0.0690, fcz - 0.054, fcz - 0.034, mat="paint_yellow",
            asm=a, bevel=0.0)


def build_upper_sides():
    x0, x1 = S.X_DOOR_REAR + 0.005, S.X_BODY_REAR - 0.004
    z0, z1 = Z_UP0 + 0.002, S.Z_GUTTER - 0.012
    yw = S.Y_UPPER_WAIST
    for sy, sn, ru_n, ru_f, ru_m in SIDES:
        a = Asm(f"body_side_{sn}", f"Upper body side, {ru_f}", G, out=(0, sy, 0.3), info={
            "Material": "Aluminium alloy",
            "Window": "Sliding",
        })
        W = (1.772, 2.849, 1.309, 1.730)                # opening, from the drawing
        win = lib.rect2d(*W, 0.050, 7)
        tilt(lib.prism(f"side_panel_{sn}", [(x0, z0), (x1 - 0.004, z0), (x1 - 0.004, z1), (x0, z1)], "XZ",
                       sy * (yw - 0.018), sy * yw, holes=[win], mat=BODY, asm=a, bevel=0.002), sy)
        # body post behind the door, and the inside flange of the panel
        tilt(lib.box(f"side_b_post_{sn}", x0, x0 + 0.045, sy * (yw - 0.045), sy * (yw - 0.018), z0, z1, mat=BODY, asm=a,
                     bevel=0.003), sy)
        # rear end upper panel with the tall quarter light
        yg = y_upper(z1)
        q = lib.rect2d(0.514, 0.688, 1.359, 1.716, 0.042, 6)
        m = lambda pts: [(sy * y, z) for y, z in pts]
        lib.prism(f"rear_upper_panel_{sn}", m([(0.470, z0), (yw, z0), (yg, z1), (0.470, z1)]),
                  "YZ", x1 - 0.014, x1 + 0.004, holes=[m(q)], mat=BODY, asm=a, bevel=0.003)
        # door post behind it: the flange the door seal closes on
        lib.box(f"side_rear_post_{sn}", x1 - 0.050, x1 - 0.0145, sy * 0.444, sy * 0.480, z0, z1, mat=BODY, asm=a, bevel=0.002)
        heads(f"side_rear_screws_{sn}", [(x1 + 0.004, sy * y, 1.262) for y in (0.50, 0.62, 0.755)] +
              [(x1 + 0.004, sy * y, 1.783) for y in (0.50, 0.535)], (1, 0, 0), 0.0055, 0.003, asm=a)
        tilt(heads(f"side_lower_screws_{sn}", [(x, sy * yw, 1.262) for x in frange(x0 + 0.05, x1 - 0.05, 7)], (0, sy, 0),
                   0.0055, 0.003, asm=a), sy)
        sl = Asm(f"body_side_seals_{sn}", f"Upper body seals, {ru_n}", G, parent=a, out=(0, 0, -1), info={
            "Between": "Upper side, rear body and roof",
        })
        lib.box(f"side_base_seal_{sn}", x0, x1 + 0.002, sy * (yw - 0.022), sy * (yw + 0.0015), Z_UP0 - 0.003, z0,
                mat="rubber", asm=sl, bevel=0.0005)
        lib.box(f"side_rear_base_seal_{sn}", x1 - 0.016, x1 + 0.0055, sy * 0.470, sy * (yw - 0.022), Z_UP0 - 0.003, z0,
                mat="rubber", asm=sl, bevel=0.0005)
        lib.box(f"side_top_seal_{sn}", x0, x1 + 0.002, sy * (yg - 0.020), sy * (yg + 0.002), z1, z1 + 0.006, mat="rubber",
                asm=sl, bevel=0.001)
        lib.box(f"side_rear_top_seal_{sn}", x1 - 0.016, x1 + 0.005, sy * 0.472, sy * (yg - 0.02), z1, z1 + 0.006,
                mat="rubber", asm=sl, bevel=0.001)
        w = Asm(f"body_side_window_{sn}", f"Sliding side window, {ru_n}", G, parent=a, out=(0, sy, 0))

        def r_(d, r):
            return lib.rect2d(W[0] - d, W[1] + d, W[2] - d, W[3] + d, r, 7)
        tilt(lib.prism(f"side_window_seal_{sn}", r_(0.015, 0.064), "XZ", sy * (yw + 0.0003), sy * (yw + 0.0055),
                       holes=[r_(-0.006, 0.045)], mat="rubber", asm=w, bevel=0.002, bevel_seg=3), sy)
        tilt(lib.prism(f"side_window_frame_{sn}", r_(-0.001, 0.049), "XZ", sy * (yw - 0.020), sy * (yw + 0.002),
                       holes=[r_(-0.016, 0.036)], mat="plastic_black", asm=w, bevel=0.001), sy)
        xm = (W[0] + W[1]) / 2
        tilt(lib.prism(f"side_glass_front_{sn}", lib.fillet2d([(W[0] + 0.010, W[2] + 0.010, 0.040), (xm + 0.012, W[2] + 0.010, 0),
                                                               (xm + 0.012, W[3] - 0.010, 0), (W[0] + 0.010, W[3] - 0.010, 0.040)],
                                                              n=6), "XZ", sy * (yw - 0.016), sy * (yw - 0.012),
                       mat="glass", asm=w, bevel=0.0), sy)
        tilt(lib.prism(f"side_glass_rear_{sn}", lib.fillet2d([(xm - 0.012, W[2] + 0.010, 0), (W[1] - 0.010, W[2] + 0.010, 0.040),
                                                              (W[1] - 0.010, W[3] - 0.010, 0.040), (xm - 0.012, W[3] - 0.010, 0)],
                                                             n=6), "XZ", sy * (yw - 0.008), sy * (yw - 0.004),
                       mat="glass", asm=w, bevel=0.0), sy)
        tilt(lib.box(f"side_window_divider_{sn}", xm - 0.011, xm + 0.011, sy * (yw - 0.018), sy * (yw + 0.001),
                     W[2] + 0.012, W[3] - 0.012, mat="plastic_black", asm=w, bevel=0.002), sy)
        tilt(lib.box(f"side_window_catch_{sn}", xm - 0.010, xm + 0.030, sy * (yw - 0.034), sy * (yw - 0.018),
                     1.500, 1.530, mat="plastic_black", asm=w, bevel=0.004), sy)
        qg = Asm(f"body_quarter_glass_{sn}", f"Rear quarter glass, {ru_n}", G, parent=a, out=(1, 0, 0))
        lib.prism(f"quarter_glass_{sn}", m(lib.rect2d(0.520, 0.682, 1.365, 1.710, 0.037, 6)), "YZ",
                  x1 - 0.008, x1 - 0.003, mat="glass", asm=qg, bevel=0.0)
        lib.prism(f"quarter_seal_{sn}", m(lib.rect2d(0.499, 0.703, 1.344, 1.731, 0.056, 6)), "YZ",
                  x1 + 0.0043, x1 + 0.012, holes=[m(lib.rect2d(0.527, 0.675, 1.372, 1.703, 0.031, 6))],
                  mat="rubber", asm=qg, bevel=0.003, bevel_seg=3)
        lib.prism(f"quarter_seal_core_{sn}", m(lib.rect2d(0.515, 0.687, 1.360, 1.715, 0.041, 6)), "YZ",
                  x1 - 0.012, x1 + 0.0045, holes=[m(lib.rect2d(0.519, 0.683, 1.364, 1.711, 0.037, 6))],
                  mat="rubber", asm=qg, bevel=0.0)


def roof_section(k):
    """Half profile (y, z) of the roof from the centre to the gutter: nearly flat top, tight shoulder and a flat
    leaning side in which the alpine light sits. k squashes the crown toward the front edge."""
    zg = S.Z_GUTTER
    half = [(0.0, 1.976), (0.250, 1.976), (0.460, 1.974), (0.580, 1.971), (0.622, 1.966), (0.651, 1.957), (0.671, 1.945),
            (0.683, 1.930), (0.738, 1.814), (0.746, zg + 0.006), (0.770, zg + 0.004), (0.770, zg + 0.012)]
    return [(y, zg + (z - zg) * (k if i < 9 else 1.0)) for i, (y, z) in enumerate(half)]


def roof_ring(k, inset=0.0, thick=0.005):
    h = roof_section(k)
    if inset:
        h = [(max(y - inset, 0.0) if y else 0.0, z - inset) for y, z in h[:9]] + \
            [(h[8][0] - inset, S.Z_GUTTER - 0.004)] * 3
    outer = [(-y, z) for y, z in reversed(h[1:])] + h
    inner = [(y * (1 - thick / 0.75), z - thick) for y, z in reversed(outer)]
    return outer + inner


def build_roof():
    a = Asm("body_roof", "Roof", G, out=(0, 0, 1), info={
        "Material": "Aluminium alloy",
        "Feature": "Alpine lights in roof sides",
    })
    PR = "paint_roof"
    zg, xe = S.Z_GUTTER, S.X_BODY_REAR + 0.012
    KR = [(0.876, 0.03), (0.884, 0.16), (0.898, 0.29), (0.918, 0.38), (0.946, 0.43), (1.20, 0.60), (1.45, 0.79), (1.690, 0.98),
          (1.715, 0.993), (1.745, 1.0), (xe - 0.014, 1.0), (xe - 0.004, 0.985), (xe, 0.965)]
    k_of = lambda x: interp(x, KR)
    skin = lib.loft_yz("roof_skin", [(x, roof_ring(k)) for x, k in KR], mat=PR, asm=a, bevel=0.0, smooth=35, cap=False)

    # flat side plane of the roof: s = 0 at its lower edge, 1 at the shoulder
    (ya, za), (yb, zb) = roof_section(1.0)[8], roof_section(1.0)[7]
    along = Vector((yb - ya, zb - za))
    LS = along.length
    along.normalize()
    nrm = Vector((along.y, -along.x))                   # outward (toward +y, up)

    def on_side(sy):
        """Map (x, s in metres up the plane, w outward) to the car."""
        return lambda x, s, w: (x, sy * (ya + along.x * s + nrm.x * w), za + along.y * s + nrm.y * w)

    def pill(d, xa=1.885, xb=2.745, s0=0.006, s1=None):
        s1 = LS - 0.004 if s1 is None else s1
        r = (s1 - s0) / 2 - d
        return lib.fillet2d([(xa + d, s0 + d), (xb - d, s0 + d), (xb - d, s1 - d), (xa + d, s1 - d)], r * 0.985, 9)
    cutters = [warp(lib.prism("cut", pill(0.010), "XY", -0.05, 0.05, bevel=0.0), on_side(sy)) for sy in (-1, 1)]
    # the rear door reaches up into the roof
    ya_, zt_ = 0.471, 1.886
    door = lib.fillet2d([(-ya_, 1.70, 0), (ya_, 1.70, 0), (ya_, zt_, 0.072), (-ya_, zt_, 0.072)], n=8)
    cutters.append(lib.prism("cut", door, "YZ", xe - 0.045, xe + 0.05, bevel=0.0))
    end = roof_section(1.0)[:10]
    pts = [(-y, z - 0.004) for y, z in reversed(end[1:])] + [(y, z - 0.004) for y, z in end]
    pts += [(end[-1][0], zg - 0.006), (-end[-1][0], zg - 0.006)]
    pts = [(y, min(z, 1.968)) for y, z in pts]
    rear = lib.prism("roof_rear_end", pts, "YZ", xe - 0.014, xe - 0.0025, mat=PR, asm=a, bevel=0.0)
    lib.boolean_cut(rear, [lib.prism("cut", door, "YZ", xe - 0.045, xe + 0.05, bevel=0.0)])
    lib.boolean_cut(skin, cutters)
    # drip rails
    for sy, sn, *_ in SIDES:
        lib.box(f"roof_gutter_{sn}", 0.905, xe + 0.001, sy * 0.738, sy * 0.772, zg - 0.006, zg + 0.005, mat=PR, asm=a,
                bevel=0.003)
        lib.box(f"roof_rear_gutter_{sn}", xe - 0.016, xe + 0.006, sy * 0.474, sy * 0.742, zg - 0.006, zg + 0.004,
                mat=PR, asm=a, bevel=0.003)
    # front edge that closes on the windscreen
    lib.prism("roof_front_end", [(-0.738, zg), (0.738, zg), (0.738, zg + 0.0055), (-0.738, zg + 0.0055)],
              "YZ", 0.876, 0.930, mat=PR, asm=a, bevel=0.002)
    # shallow pressed ribs on the rear, flat part
    def roof_z(y, k):
        h = roof_section(k)
        for (y0, z0), (y1, z1) in zip(h[:-1], h[1:]):
            if y0 <= abs(y) <= y1:
                return z0 + (z1 - z0) * (abs(y) - y0) / (y1 - y0)
        return h[0][1]
    for y in (-0.42, -0.14, 0.14, 0.42):
        secs = []
        for x, hg in [(1.80, 0.0), (1.84, 0.0032), (2.90, 0.0032), (2.94, 0.0)]:
            secs.append([(x, y - 0.026, roof_z(y - 0.026, 1.0) - 0.002), (x, y - 0.012, roof_z(y, 1.0) + hg),
                         (x, y + 0.012, roof_z(y, 1.0) + hg), (x, y + 0.026, roof_z(y + 0.026, 1.0) - 0.002)])
        lib.loft(f"roof_rib_{y}", secs, mat=PR, asm=a, smooth=60)
    # screws: along the front edge into the windscreen frame, and at the rear corners (IPC p.521)
    heads("roof_rear_screws", [(xe + 0.0005, sy * y, z) for sy in (-1, 1) for y, z in ((0.520, 1.835), (0.620, 1.835), (0.690, 1.835))],
          (1, 0, 0), 0.0055, 0.003, mat=PR, asm=a)
    lib.cyl("roof_rear_washer_jet", (xe - 0.004, 0, 1.932), (xe + 0.014, 0, 1.932), 0.008, seg=16, mat="plastic_black", asm=a)
    for sy, sn, ru_n, ru_f, ru_m in SIDES:
        al = Asm(f"body_alpine_light_{sn}", f"Alpine light, {ru_n}", G, parent=a, out=(0, sy, 1))
        put = on_side(sy)
        warp(lib.prism(f"alpine_glass_{sn}", pill(0.0125), "XY", -0.006, -0.001, mat="glass", asm=al, bevel=0.0), put)
        warp(lib.prism(f"alpine_seal_{sn}", pill(0.0), "XY", 0.0003, 0.0075, holes=[pill(0.0185)], mat="rubber", asm=al,
                       bevel=0.003, bevel_seg=3), put)
        warp(lib.prism(f"alpine_seal_core_{sn}", pill(0.0104), "XY", -0.010, 0.0005, holes=[pill(0.0122)], mat="rubber",
                       asm=al, bevel=0.0), put)
    hl = Asm("body_headlining", "Headlining", G, parent=a, out=(0, 0, -1))
    lin = lib.loft_yz("headlining", [(x, roof_ring(k_of(x), inset=0.026, thick=0.004)) for x in
                                     (0.985, 1.20, 1.45, 1.70, 1.76, xe - 0.050)], mat="plastic_grey", asm=hl, smooth=50)
    lib.boolean_cut(lin, [warp(lib.prism("cut", pill(0.000), "XY", -0.09, 0.02, bevel=0.0), on_side(sy)) for sy in (-1, 1)])
    il = Asm("body_interior_lamp", "Interior lamp", G, parent=hl, out=(0, 0, -1))
    zl = roof_z(0, k_of(1.62)) - 0.026 - 0.004
    lib.box("interior_lamp_base", 1.575, 1.675, -0.040, 0.040, zl - 0.010, zl - 0.0005, mat="plastic_black", asm=il, bevel=0.003)
    lib.box("interior_lamp_lens", 1.580, 1.650, -0.035, 0.035, zl - 0.024, zl - 0.010, mat="plastic_white", asm=il, bevel=0.005,
            bevel_seg=3)
    lib.box("interior_lamp_switch", 1.656, 1.668, -0.010, 0.010, zl - 0.015, zl - 0.009, mat="plastic_black", asm=il, bevel=0.001)


def build_rear_door():
    a = Asm("body_rear_door", "Rear door", G, out=(1, 0, 0), info={
        "Opening": "Side-hinged, hinges on right",
        "On Door": "Spare wheel carrier",
    })
    x0, x1 = S.X_BODY_REAR - 0.006, S.X_BODY_REAR + 0.022
    yh = 0.458
    z0, z1 = 0.740, 1.876
    corner = 0.066

    def outline(d):
        return lib.fillet2d([(-yh + d, z0 + d, 0.006), (yh - d, z0 + d, 0.006), (yh - d, z1 - d, max(corner - d, 0.01)),
                             (-yh + d, z1 - d, max(corner - d, 0.01))], n=8)

    def light(d, r=0.055):
        return lib.rect2d(-0.386 - d, 0.386 + d, 1.350 - d, 1.808 + d, r + d, 7)
    REC = lib.rect2d(-0.420, -0.345, 1.052, 1.158, 0.008, 3)    # handle recess: tall, near the latch side
    # frame of the upper half, and a skin over the lower half (its top edge shows as a step under the glass)
    lib.prism("rear_door_panel", outline(0.0), "YZ", x0, x1, holes=[light(0.0), REC], mat=BODY, asm=a, bevel=0.004)
    low = lib.fillet2d([(-yh + 0.003, z0 + 0.003), (yh - 0.003, z0 + 0.003), (yh - 0.003, 1.226), (-yh + 0.003, 1.226)], 0.004, 3)
    lib.prism("rear_door_skin", low, "YZ", x1, x1 + 0.0015, holes=[REC], mat=BODY, asm=a, bevel=0.0005)
    heads("rear_door_rivets", [(x1 + 0.0015, y, 1.212) for y in frange(-0.42, 0.42, 9)], (1, 0, 0), 0.0045, 0.0025, asm=a)
    ds = Asm("body_rear_door_seal", "Rear door seal", G, parent=a, out=(-1, 0, 0))
    lib.prism("rear_door_seal_ring", outline(0.006), "YZ", x0 - 0.010, x0 - 0.0005, holes=[outline(0.020)], mat="rubber",
              asm=ds, bevel=0.003)
    g = Asm("body_rear_door_glass", "Rear door glass", G, parent=a, out=(1, 0, 0.3))
    lib.prism("rear_door_glass", light(0.012), "YZ", x1 + 0.001, x1 + 0.005, mat="glass", asm=g, bevel=0.0)
    lib.prism("rear_door_glass_seal", light(0.020), "YZ", x1 + 0.0002, x1 + 0.0075, holes=[light(-0.004, 0.051)],
              mat="rubber", asm=g, bevel=0.0025, bevel_seg=3)
    # heating wires on the inside of the glass
    wires = [lib.box("w", x1 + 0.0002, x1 + 0.0008, -0.345, 0.345, z - 0.0003, z + 0.0003, mat="copper", bevel=0.0)
             for z in frange(1.400, 1.760, 13)]
    wires += [lib.box("w", x1 + 0.0002, x1 + 0.0008, y - 0.003, y + 0.003, 1.400, 1.760, mat="copper", bevel=0.0)
              for y in (-0.345, 0.345)]
    lib.join("rear_door_glass_wires", wires, asm=g)
    tr = Asm("body_rear_door_trim", "Rear door trim casing", G, parent=a, out=(-1, 0, 0))
    # flat casing with two pressed frames, studs round the edge, grab bar, covers (photo of a 1998 car, door open)
    lib.prism("rear_door_card", lib.rect2d(-0.440, 0.440, 0.768, 1.332, 0.014, 4), "YZ", x0 - 0.007, x0 - 0.0005,
              mat="plastic_grey", asm=tr, bevel=0.002, bevel_seg=2)
    for k, (yl, yr, zl, zu) in enumerate(((-0.245, 0.310, 1.134, 1.247), (-0.280, 0.310, 0.866, 1.063), (-0.245, 0.275, 0.896, 1.033))):
        lib.prism(f"rear_door_card_press_{k}", lib.rect2d(yl, yr, zl, zu, 0.018, 5), "YZ", x0 - 0.0095, x0 - 0.0065,
                  holes=[lib.rect2d(yl + 0.007, yr - 0.007, zl + 0.007, zu - 0.007, 0.012, 5)], mat="plastic_grey", asm=tr,
                  bevel=0.0012)
    heads("rear_door_card_studs", [(x0 - 0.007, y, z) for y in (-0.425, 0.425) for z in (0.80, 0.93, 1.05, 1.31)] +
          [(x0 - 0.007, y, 0.782) for y in (-0.28, -0.14, 0.0, 0.14, 0.28)] +
          [(x0 - 0.007, y, 1.318) for y in (-0.33, -0.12, 0.33)], (-1, 0, 0), 0.007, 0.003, mat="plastic_black", asm=tr)
    lib.tube("rear_door_grab", [(x0 - 0.012, -0.240, 1.300), (x0 - 0.050, -0.236, 1.365), (x0 - 0.056, 0.0, 1.372),
                                (x0 - 0.050, 0.236, 1.365), (x0 - 0.012, 0.240, 1.300)], 0.0095, fillet=0.030, seg=14,
             mat="plastic_black", asm=tr)
    for y in (-0.240, 0.240):
        lib.prism(f"rear_door_grab_foot_{y}", lib.rect2d(y - 0.014, y + 0.014, 1.270, 1.325, 0.010, 4), "YZ", x0 - 0.016, x0 - 0.0072,
                  mat="plastic_black", asm=tr, bevel=0.003)
        heads(f"rear_door_grab_screw_{y}", [(x0 - 0.016, y, 1.282)], (-1, 0, 0), 0.005, 0.0025, mat="zinc", asm=tr)
    lib.box("rear_latch_cover", x0 - 0.034, x0 - 0.0072, -0.436, -0.335, 1.092, 1.226, mat="plastic_grey", asm=tr, bevel=0.007,
            bevel_seg=3)
    lib.prism("rear_latch_lever", [(-0.330, 1.140), (-0.392, 1.130), (-0.392, 1.146), (-0.330, 1.152)], "YZ", x0 - 0.044, x0 - 0.036,
              mat="plastic_black", asm=tr, bevel=0.003)
    lib.cyl("rear_latch_lever_pin", (x0 - 0.037, -0.384, 1.138), (x0 - 0.033, -0.384, 1.138), 0.008, seg=16, mat="plastic_black", asm=tr)
    lib.box("rear_stay_cover", x0 - 0.030, x0 - 0.0072, 0.270, 0.440, 0.806, 0.846, mat="plastic_grey", asm=tr, bevel=0.006, bevel_seg=3)
    # check strap from the hinge-side post to the door (IPC p.479), and the seal strips of the opening (p.480)
    st = Asm("body_rear_door_stay", "Rear door check strap", G, parent=a, out=(-1, 0, 0), info={"Function": "Holds the door open"})
    lib.prism("rear_stay_strap", lib.fillet2d([(x0 - 0.120, 0.424, 0.010), (x0 - 0.095, 0.424, 0.010), (x0 - 0.062, 0.330, 0.02),
                                              (x0 - 0.036, 0.290, 0.010), (x0 - 0.036, 0.262, 0.010), (x0 - 0.058, 0.262, 0.010),
                                              (x0 - 0.088, 0.322, 0.02)], n=5), "XY", 0.786, 0.790, mat="zinc", asm=st, bevel=0.0008)
    lib.box("rear_stay_bracket", x0 - 0.122, x0 - 0.092, 0.404, 0.442, 0.792, 0.796, mat="zinc", asm=st, bevel=0.0008)
    lib.box("rear_stay_bracket_foot", x0 - 0.122, x0 - 0.092, 0.438, 0.442, 0.752, 0.796, mat="zinc", asm=st, bevel=0.0008)
    lib.cyl("rear_stay_bolt", (x0 - 0.107, 0.416, 0.781), (x0 - 0.107, 0.416, 0.803), 0.0055, seg=14, mat="zinc", asm=st)
    lib.cyl("rear_stay_roller", (x0 - 0.047, 0.273, 0.7905), (x0 - 0.047, 0.273, 0.808), 0.0095, seg=18, mat="rubber", asm=st, edge=0.002)
    lib.tube("rear_stay_rod", [(x0 - 0.047, 0.273, 0.776), (x0 - 0.047, 0.273, 0.822), (x0 - 0.020, 0.273, 0.822)], 0.0045, fillet=0.008,
             seg=10, mat="zinc", asm=st)
    # rear wiper: motor under a cover inside, arm and blade parked along the foot of the glass outside
    rw = Asm("body_rear_wiper", "Rear wiper", G, parent=a, out=(1, 0, 0.2))
    zw, yw_ = 1.300, 0.115
    lib.box("rear_wiper_cover", x0 - 0.062, x0 - 0.0075, 0.006, 0.206, 1.086, 1.352, mat="plastic_grey", asm=tr, bevel=0.014,
            bevel_seg=4)
    lib.cyl("rear_wiper_boss", (x1 + 0.0016, yw_, zw), (x1 + 0.012, yw_, zw), 0.0145, seg=22, mat="rubber", asm=rw, edge=0.002)
    lib.cyl("rear_wiper_spindle", (x1 + 0.012, yw_, zw), (x1 + 0.030, yw_, zw), 0.0100, seg=18, mat="plastic_black", asm=rw, edge=0.002)
    lib.tube("rear_wiper_arm", [(x1 + 0.026, yw_, zw), (x1 + 0.018, yw_ - 0.080, zw + 0.032), (x1 + 0.0165, yw_ - 0.205, zw + 0.075)],
             0.0042, fillet=0.03, seg=10, mat="plastic_black", asm=rw)
    lib.tube("rear_wiper_blade_back", [(x1 + 0.0155, yw_ - 0.385, zw + 0.078), (x1 + 0.016, yw_ - 0.205, zw + 0.076),
                                       (x1 + 0.0155, yw_ - 0.025, zw + 0.074)], 0.0034, fillet=0.05, seg=8, mat="plastic_black", asm=rw)
    lib.box("rear_wiper_blade", x1 + 0.0056, x1 + 0.0150, yw_ - 0.385, yw_ - 0.025, zw + 0.0745, zw + 0.0775, mat="rubber", asm=rw,
            bevel=0.0008)
    hd = Asm("body_rear_door_handle", "Rear door handle", G, parent=a, out=(1, 0, 0))
    lib.prism("rear_handle_bezel", lib.rect2d(-0.426, -0.339, 1.046, 1.164, 0.012, 4), "YZ", x1 + 0.0016,
              x1 + 0.0036, holes=[lib.rect2d(-0.417, -0.348, 1.055, 1.155, 0.007, 3)], mat=BODY,
              asm=hd, bevel=0.0008)
    lib.prism("rear_handle_cup", lib.rect2d(-0.419, -0.346, 1.053, 1.157, 0.008, 3), "YZ", x1 - 0.026, x1 - 0.022,
              mat="plastic_black", asm=hd, bevel=0.0)
    lib.prism("rear_handle_cup_wall", lib.rect2d(-0.419, -0.346, 1.053, 1.157, 0.008, 3), "YZ", x1 - 0.022, x1 + 0.0015,
              holes=[lib.rect2d(-0.4165, -0.3485, 1.0555, 1.1545, 0.007, 3)], mat="plastic_black", asm=hd, bevel=0.0)
    lib.box("rear_handle_flap", x1 - 0.020, x1 - 0.002, -0.410, -0.355, 1.072, 1.098, rot=("Y", -20), mat="zinc",
            asm=hd, bevel=0.004)
    lib.cyl("rear_lock", (x1 - 0.022, -0.392, 1.132), (x1 - 0.004, -0.392, 1.132), 0.011, seg=20, mat="chrome", asm=hd)
    lib.box("rear_latch", x0 + 0.005, x0 + 0.024, -0.4612, -0.4583, 1.060, 1.140, mat="zinc", asm=hd, bevel=0.0008)
    hg = Asm("body_rear_door_hinges", "Rear door hinges", G, parent=a, out=(1, 0.5, 0))
    for k, z in enumerate((0.815, 1.115, 1.755)):       # castings with rounded two-lobed leaves (photo of a 1998 car)
        x = x1 + 0.0018
        yp = 0.464
        for tag, d in (("leaf", -1), ("post", 1)):
            xb = x if d < 0 else S.X_BODY_REAR + 0.0022
            if k == 2 and d > 0:                        # the top one has a long curved arm, its bolts side by side
                pts = [(yp + 0.004, z - 0.016, 0.004), (yp + 0.030, z - 0.022, 0.012), (yp + 0.120, z - 0.021, 0.022),
                       (yp + 0.150, z + 0.006, 0.022), (yp + 0.118, z + 0.032, 0.02), (yp + 0.066, z + 0.020, 0.02),
                       (yp + 0.004, z + 0.016, 0.004)]
                bolts = [(yp + 0.050, z - 0.001), (yp + 0.118, z + 0.005)]
            else:
                pts = [(yp + d * 0.004, z - 0.013, 0.002), (yp + d * 0.018, z - 0.020, 0.008), (yp + d * 0.022, z - 0.038, 0.012),
                       (yp + d * 0.050, z - 0.038, 0.014), (yp + d * 0.050, z + 0.038, 0.014), (yp + d * 0.022, z + 0.038, 0.012),
                       (yp + d * 0.018, z + 0.020, 0.008), (yp + d * 0.004, z + 0.013, 0.002)]
                bolts = [(yp + d * 0.036, z + q) for q in (-0.023, 0.023)]
            if k == 2 and d > 0:                        # it sits on the upper body, which stands 2 mm further out
                xb = S.X_BODY_REAR + 0.0002
            lib.prism(f"rear_hinge_{tag}_{k}", lib.fillet2d(pts, n=5), "YZ", xb, xb + 0.012, mat=BODY, asm=hg, bevel=0.0035,
                      bevel_seg=3)
            lib.box(f"rear_hinge_arm_{tag}_{k}", xb + 0.008, x + 0.027, yp - 0.001 if d > 0 else yp - 0.026,
                    yp + 0.026 if d > 0 else yp + 0.001, z - 0.015, z + 0.015, mat=BODY, asm=hg, bevel=0.005, bevel_seg=3)
            heads(f"rear_hinge_washers_{tag}_{k}", [(xb + 0.012, y, w) for y, w in bolts], (1, 0, 0), 0.0105, 0.0016, mat="zinc",
                  asm=hg)
            heads(f"rear_hinge_bolts_{tag}_{k}", [(xb + 0.0134, y, w) for y, w in bolts], (1, 0, 0), 0.0078, 0.007, mat="chrome",
                  asm=hg)
        lib.cyl(f"rear_hinge_pin_{k}", (x + 0.022, yp, z - 0.026), (x + 0.022, yp, z + 0.026), 0.0110, seg=22, mat=BODY,
                asm=hg, edge=0.002)
    sc = Asm("body_spare_carrier", "Spare wheel carrier", G, parent=a, out=(1, 0, 0), info={
        "Wheel Fixing": "3 studs",
    })
    cx, cy, cz = S.SPARE_CENTER
    face = cx + 0.041
    xs = x1 + 0.002
    lib.box("carrier_plate", xs, xs + 0.006, cy - 0.16, cy + 0.16, cz - 0.16, min(cz + 0.16, 1.222), mat=BODY, asm=sc,
            bevel=0.004)
    lib.cone("carrier_cone", (xs + 0.006, cy, cz), (face - 0.006, cy, cz), 0.080, 0.080, seg=40, mat=BODY,
             asm=sc)
    lib.cyl("carrier_face", (face - 0.006, cy, cz), (face, cy, cz), 0.112, seg=40, mat=BODY, asm=sc)
    for k in (0, 2, 3):                                 # three of the five wheel holes are used (photo): one above, two below
        q = math.radians(90 + 72 * k)
        p = Vector((face, cy + S.STUD_PCD_R * math.cos(q), cz + S.STUD_PCD_R * math.sin(q)))
        lib.cyl(f"carrier_stud_{k}", p - Vector((0.004, 0, 0)), p + Vector((0.034, 0, 0)), 0.007, seg=16, mat="zinc", asm=sc)


def build():
    build_bonnet()
    for s in SIDES:
        build_wing(*s)
    build_grille()
    build_bulkhead()
    build_windscreen()
    for s in SIDES:
        build_door(*s)
    build_tub()
    build_upper_sides()
    build_roof()
    build_rear_door()
