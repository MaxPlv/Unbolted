"""Driveline of the Toyota Land Cruiser FJ40 (1976-78): bell housing with the clutch, H42
four-speed gearbox, two-speed part-time transfer case with the drum parking brake on its
rear output, both levers and both propeller shafts.

Layout (world, metres):
    gearbox main axis   : X, at Y = 0, Z = S.Z_CRANK (0.66)
    countershaft        : 82 mm below the main axis
    transfer output axis: X, at Y = 0.13 (to the RIGHT), Z = 0.50
    transfer idler      : solved from the gear pitch radii (below and between the two)
Casings are real shells (their open ends are closed by the neighbouring casting), the gear
trains sit inside them as separate objects and every shaft leaves through a real bore.

The whole unit is shorter than the real one (spec: flange to flange 1.00 .. 1.33), so the front
output housing lies INSIDE the length of the transfer case: the case is stepped, a narrow neck
round the gearbox mainshaft (X 1.00 .. 1.105) and the full gear chamber behind it.

Interfaces other modules build on (do not move without telling them):
  clutch hose   : threaded inlet port on top of the slave cylinder, mouth at (0.556, 0.198, 0.679),
                  the hose arrives from above (ancillaries.py). The slave is on the RIGHT.
  handbrake     : abutment plate for the outer cable at X 1.150..1.154, hole at Y 0.228, Z 0.570;
                  the wire runs back along X to the front face of the clevis at X 1.2365
                  (interior.py owns the cable).
  engine mounts : rubbers stand on the frame brackets at S.P_ENGINE_MOUNT_R and its mirror, the
                  bolt goes 14 mm down through a hole in the bracket (chassis.py).
  pinion flanges: square, four holes at +-0.031, face square to the line from the axle centre
                  to S.P_PINION_* (axles.py); the propshaft flange yokes copy that.
"""
import math
import bmesh
from mathutils import Vector, Matrix

from carkit import lib, mats
from carkit.lib import Asm
from . import spec as S

mats.PALETTE.setdefault("trn_gear", dict(color=(0.47, 0.46, 0.44), metallic=1.0, roughness=0.27))
mats.PALETTE.setdefault("trn_iron", dict(color=(0.115, 0.115, 0.12), metallic=0.85, roughness=0.56,
                                         bump=(0.35, 220)))
mats.PALETTE.setdefault("trn_lining", dict(color=(0.10, 0.085, 0.07), roughness=0.92,
                                           bump=(0.3, 500)))
mats.PALETTE.setdefault("trn_friction", dict(color=(0.21, 0.16, 0.11), roughness=0.9,
                                             bump=(0.3, 600)))

GRP = "powertrain"
IRON, ALU, ST, STD, BRG, GEAR = "trn_iron", "alu_cast", "steel", "steel_dark", "steel_brushed", "trn_gear"
AX = (1.0, 0.0, 0.0)

ZC = S.Z_CRANK                 # main (input) axis height
ZL = ZC - 0.082                # countershaft axis height
YO, ZO = S.P_TRANSFER_OUT_F[1], S.P_TRANSFER_OUT_F[2]   # transfer output axis
X0, XB, XG, XT = S.X_ENGINE_REAR, S.X_BELLHOUSING_REAR, S.X_GEARBOX_REAR, S.X_TRANSFER_REAR

# H42 gear-train stations along X ---------------------------------------------------
X_IN = (0.684, 0.710)          # input (constant-mesh) gear; 4th is direct drive
XS34 = 0.737                   # 3rd/4th synchro centre
X_3 = (0.764, 0.790)
X_2 = (0.797, 0.825)
XS12 = 0.852
X_1 = (0.879, 0.909)
X_R = (0.950, 0.972)
M_G = 0.164 / 62               # transverse module: teeth of every forward pair add up to 62
M_R = 0.003                    # reverse train (spur)
HX = 0.40                      # helix angle, rad
# 20/42 constant mesh; 39/23, 32/30, 25/37 -> 3.56, 2.24, 1.42, 1.00; reverse 28/14 -> 4.2

# gearbox casing: U-shaped tube open at the top (the top cover closes it)
P_GB = [(-0.100, 0.748), (0.100, 0.748), (0.100, 0.600), (0.062, 0.508), (-0.062, 0.508),
        (-0.100, 0.600)]
P_GBW = [(-0.108, 0.748), (0.108, 0.748), (0.108, 0.598), (0.067, 0.505), (-0.067, 0.505),
         (-0.108, 0.598)]      # end walls / flanges
Z_RAIL = 0.766                 # shift rails in the top cover
Y_RAILS = (-0.036, 0.0, 0.036)  # reverse, 1st/2nd, 3rd/4th

# transfer case ----------------------------------------------------------------------
P_TR = [(-0.072, 0.720), (0.072, 0.720), (0.112, 0.650), (0.212, 0.585), (0.212, 0.440),
        (0.195, 0.418), (0.050, 0.418), (-0.035, 0.452), (-0.072, 0.500)]   # gear chamber
P_TF = [(-0.072, 0.720), (0.072, 0.720), (0.072, 0.590), (-0.072, 0.590)]   # neck
X_STEP = (1.105, 1.117)        # wall between the neck and the gear chamber
X_TLOW = (1.130, 1.158)
X_THUB = 1.174
X_THIGH = (1.190, 1.216)
TC_A = 0.118                   # centre distance input-idler and idler-output
TC_M1 = 2 * TC_A / (25 + 42)   # input 25 / idler 42 / high 25  -> 1.00
TC_M2 = 2 * TC_A / (30 + 35)   # idler 30 / low 35              -> 1.96
TC_HX = 0.30
R_RANGE = (0.100, 0.600)       # high/low shift rail (y, z)
A_FD = math.radians(40)
R_FD = (YO + 0.046 * math.cos(A_FD), ZO + 0.046 * math.sin(A_FD))   # front-drive shift rail


# ======================================================================================
# generic helpers
# ======================================================================================
def _area(p):
    n = len(p)
    return 0.5 * sum(p[i][0] * p[(i + 1) % n][1] - p[(i + 1) % n][0] * p[i][1] for i in range(n))


def offset_poly(pts, d):
    """Offset a simple polygon outward (d > 0) or inward (d < 0), mitred corners."""
    n = len(pts)
    s = 1.0 if _area(pts) > 0 else -1.0
    lines = []
    for i in range(n):
        ax, ay = pts[i][:2]
        bx, by = pts[(i + 1) % n][:2]
        ex, ey = bx - ax, by - ay
        ln = math.hypot(ex, ey)
        ex, ey = ex / ln, ey / ln
        nx, ny = ey * s, -ex * s
        lines.append((ax + nx * d, ay + ny * d, ex, ey))
    out = []
    for i in range(n):
        x1, y1, dx1, dy1 = lines[i - 1]
        x2, y2, dx2, dy2 = lines[i]
        den = dx1 * dy2 - dy1 * dx2
        if abs(den) < 1e-9:
            out.append((x2, y2))
            continue
        t = ((x2 - x1) * dy2 - (y2 - y1) * dx2) / den
        out.append((x1 + dx1 * t, y1 + dy1 * t))
    return out


def prof(corners, off=0.0, r=0.018, n=6):
    """Filleted casing outline, optionally offset."""
    p = offset_poly(corners, off) if abs(off) > 1e-9 else [c[:2] for c in corners]
    return lib.fillet2d(p, max(r + off, 0.004), n)


def circ(y, z, r, n=32):
    return lib.circle2d(y, z, r, n)


def sec(cy, cz, r, p=2.0, n=48, rz=None):
    """Super-ellipse section (p=2 circle, larger p = squarer)."""
    rz = rz or r
    out = []
    for k in range(n):
        a = 2 * math.pi * k / n
        c, s = math.cos(a), math.sin(a)
        f = (abs(c) ** p + abs(s) ** p) ** (-1.0 / p)
        out.append((cy + r * f * c, cz + rz * f * s))
    return out


def xlathe(name, pr, y=0.0, z=ZC, seg=48, **kw):
    """Lathe about an X axis; profile = (radius, world X)."""
    return lib.lathe(name, pr, origin=(0, y, z), axis=AX, seg=seg, **kw)


def xring(name, xa, xb, ro, ri, y=0.0, z=ZC, seg=40, **kw):
    return lib.ring(name, (min(xa, xb), y, z), (max(xa, xb), y, z), ro, ri, seg=seg, **kw)


def shaft(name, steps, y=0.0, z=ZC, ch=0.0008, seg=32, **kw):
    """Stepped solid shaft. steps = [(x0, x1, r), ...] in order."""
    pr = [(0.0, steps[0][0])]
    for x0, x1, r in steps:
        pr += [(r - ch, x0), (r, x0 + ch), (r, x1 - ch), (r - ch, x1)]
    pr.append((0.0, steps[-1][1]))
    return xlathe(name, pr, y, z, seg=seg, **kw)


def _tf(ob, M):
    ob.data.transform(M)
    return ob


def _rotx(ob, deg, y=0.0, z=ZC):
    M = (Matrix.Translation((0, y, z)) @ Matrix.Rotation(math.radians(deg), 4, "X")
         @ Matrix.Translation((0, -y, -z)))
    return _tf(ob, M)


def _frame(C, zdir, xdir):
    z = Vector(zdir).normalized()
    x = Vector(xdir)
    x = (x - z * x.dot(z)).normalized()
    y = z.cross(x)
    M = Matrix((x, y, z)).transposed().to_4x4()
    M.translation = Vector(C)
    return M


def bolts(name, pts, axis, r=0.006, h=0.006, washer=True, mat="zinc", asm=None):
    """Hex heads (with washers) at arbitrary points, one object."""
    q = Vector((0, 0, 1)).rotation_difference(Vector(axis).normalized()).to_matrix().to_4x4()
    bm = bmesh.new()
    for i, p in enumerate(pts):
        M = Matrix.Translation(Vector(p)) @ q @ Matrix.Rotation(0.5 * i, 4, "Z")
        res = bmesh.ops.create_cone(bm, cap_ends=True, segments=6, radius1=r, radius2=r, depth=h)
        bmesh.ops.transform(bm, matrix=M @ Matrix.Translation((0, 0, h / 2)), verts=res["verts"])
        if washer:
            res = bmesh.ops.create_cone(bm, cap_ends=True, segments=14, radius1=r * 1.45,
                                        radius2=r * 1.45, depth=h * 0.3)
            bmesh.ops.transform(bm, matrix=M @ Matrix.Translation((0, 0, h * 0.15)),
                                verts=res["verts"])
    return lib.obj_from_bm(name, bm, mat=mat, asm=asm, smooth=None)


def ring_pts(x, y, z, r, n, phase=0.0):
    """n points on a circle in the YZ plane."""
    return [(x, y + r * math.cos(phase + 2 * math.pi * k / n),
             z + r * math.sin(phase + 2 * math.pi * k / n)) for k in range(n)]


def rib_x(name, x0, x1, y, z, ny, nz, h=0.007, t=0.006, **kw):
    """Straight rib along X standing on a casing face at (y, z) with outward normal (ny, nz)."""
    ln = math.hypot(ny, nz)
    ny, nz = ny / ln, nz / ln
    ty, tz = -nz, ny
    by, bz = y - ny * 0.003, z - nz * 0.003
    hh = h + 0.003
    pts = [(by - ty * t / 2, bz - tz * t / 2), (by + ty * t / 2, bz + tz * t / 2),
           (by + ty * t / 2 + ny * hh, bz + tz * t / 2 + nz * hh),
           (by - ty * t / 2 + ny * hh, bz - tz * t / 2 + nz * hh)]
    kw.setdefault("bevel", 0.0015)
    return lib.prism(name, pts, "YZ", x0, x1, **kw)


def circ_x(c1, r1, c2, r2):
    """Both intersection points of two circles in a plane."""
    c1, c2 = Vector(c1), Vector(c2)
    d = (c2 - c1).length
    a = (r1 * r1 - r2 * r2 + d * d) / (2 * d)
    h = math.sqrt(max(r1 * r1 - a * a, 0.0))
    u = (c2 - c1) / d
    p = c1 + u * a
    n = Vector((-u.y, u.x))
    return tuple(p + n * h), tuple(p - n * h)


def bar_eye(name, p0, p1, w, y0, y1, hole=0.0, **kw):
    """Flat bar in an XZ plane between two points with round ends (and a hole at p1)."""
    a, b = Vector((p0[0], p0[1])), Vector((p1[0], p1[1]))
    d = (b - a).normalized()
    ang = math.degrees(math.atan2(d.y, d.x))
    pts = lib.arc2d(b.x, b.y, w, ang - 90, ang + 90, 8) + lib.arc2d(a.x, a.y, w, ang + 90,
                                                                    ang + 270, 8)
    holes = [lib.circle2d(b.x, b.y, hole, 14)] if hole > 0 else []
    kw.setdefault("bevel", 0.0008)
    return lib.prism(name, pts, "XZ", y0, y1, holes=holes, **kw)


# ======================================================================================
# gears, splines, bearings
# ======================================================================================
def toothed(name, origin, axis, w, zt, rr, ra, r_in=0.0, rp=None, helix=0.0, phase=0.0,
            taper=1.0, square=False, slices=None, **kw):
    """Toothed ring (gear rim, spline, dog teeth) along `axis` from `origin`, width w.

    zt teeth, root radius rr, tip radius ra, bore r_in (0 = solid). helix in radians,
    phase in tooth pitches, taper = radius scale at the far end.
    """
    rp = rp or (rr + ra) / 2
    tau = 2 * math.pi / zt
    if square:
        pf = [(-0.29, rr), (-0.24, ra), (0.24, ra), (0.29, rr)]
    else:
        pf = [(-0.335, rr), (-0.25, rp), (-0.12, ra), (0.12, ra), (0.25, rp), (0.335, rr)]
    if slices is None:
        slices = 4 if abs(helix) > 1e-6 else (2 if taper != 1.0 else 1)
    bm = bmesh.new()
    rings = []
    for k in range(slices + 1):
        t = k / slices
        zz = w * t
        sc = 1.0 + (taper - 1.0) * t
        tw = math.tan(helix) * (zz - w / 2) / rp
        ring = []
        for i in range(zt):
            for f, r in pf:
                a = (i + f + phase) * tau + tw
                ring.append(bm.verts.new((r * sc * math.cos(a), r * sc * math.sin(a), zz)))
        rings.append(ring)
    n = len(rings[0])
    for A, B in zip(rings[:-1], rings[1:]):
        for j in range(n):
            j2 = (j + 1) % n
            bm.faces.new((A[j], A[j2], B[j2], B[j]))
    inner = []
    for ring, sc in ((rings[0], 1.0), (rings[-1], taper)):
        if r_in > 0:
            inn = []
            for v in ring:
                ln = math.hypot(v.co.x, v.co.y)
                inn.append(bm.verts.new((v.co.x / ln * r_in * sc, v.co.y / ln * r_in * sc, v.co.z)))
            for j in range(n):
                j2 = (j + 1) % n
                bm.faces.new((ring[j], ring[j2], inn[j2], inn[j]))
            inner.append(inn)
        else:
            bm.faces.new(ring)
    if r_in > 0:
        A, B = inner
        for j in range(n):
            j2 = (j + 1) % n
            bm.faces.new((A[j], A[j2], B[j2], B[j]))
    bm.transform(lib._axis_matrix(origin, axis))
    kw.setdefault("smooth", 35)
    return lib.obj_from_bm(name, bm, **kw)


def _ang(dy, dz):
    """Local angle (frame of an X-axis lathe/gear) of a world YZ direction."""
    return math.atan2(dy, -dz)


def mesh_phase(z1, ph1, c1, z2, c2):
    """Phase for gear 2 (z2 teeth at c2) so that it meshes with gear 1 (z1, ph1, at c1)."""
    th = _ang(c2[0] - c1[0], c2[1] - c1[1])
    t1, t2 = 2 * math.pi / z1, 2 * math.pi / z2
    d = (th / t1 - ph1) % 1.0
    return ((th + math.pi) / t2 + d - 0.5) % 1.0


def gear(name, x0, x1, y, z, zt, m, helix=0.0, bore=0.012, phase=0.0, mat=GEAR, asm=None,
         recess=0.0022, hub_r=None):
    """Spur / helical gear on an X axis. Pitch radius = zt * m / 2."""
    rp = zt * m / 2
    rr, ra = rp - 1.15 * m, rp + 0.9 * m
    r_web = rr - 0.8 * m
    if r_web - bore < 0.014:
        return toothed(name, (x0, y, z), AX, x1 - x0, zt, rr, ra, r_in=bore, rp=rp,
                       helix=helix, phase=phase, mat=mat, asm=asm)
    rim = toothed(name + "_t", (x0, y, z), AX, x1 - x0, zt, rr, ra, r_in=r_web, rp=rp,
                  helix=helix, phase=phase, mat=mat)
    hub_r = hub_r or bore + 0.007
    pr = [(r_web + 0.0004, x0 + 0.0002), (r_web - 0.0025, x0 + recess),
          (hub_r + 0.0025, x0 + recess), (hub_r, x0), (bore, x0), (bore, x1), (hub_r, x1),
          (hub_r + 0.0025, x1 - recess), (r_web - 0.0025, x1 - recess),
          (r_web + 0.0004, x1 - 0.0002)]
    body = xlathe(name + "_b", pr, y, z, closed=True, seg=48, mat=mat)
    return lib.join(name, [rim, body], asm=asm)


def dog_teeth(name, x0, x1, r, r_in, y=0.0, z=ZC, pitch=0.0042, **kw):
    """Ring of small square clutch (dog) teeth / splines."""
    zt = max(8, int(2 * math.pi * r / pitch))
    kw.setdefault("mat", GEAR)
    return toothed(name, (min(x0, x1), y, z), AX, abs(x1 - x0), zt, r - 0.0022, r, r_in=r_in,
                   square=True, **kw)


def speed_gear(name, xr, zt, m, helix, bore, side, r_dog, asm, phase=0.0, y=0.0, z=ZC):
    """Free-running speed gear with its dog-tooth ring and synchro cone on `side` (+1 / -1)."""
    x0, x1 = xr
    g = gear(name + "_g", x0, x1, y, z, zt, m, helix=helix, bore=bore, phase=phase)
    xe = x1 if side > 0 else x0
    d0, d1, c1 = xe + side * 0.0015, xe + side * 0.0085, xe + side * 0.0145
    dog = dog_teeth(name + "_dog", d0, d1, r_dog, bore, y, z)
    neck = xring(name + "_neck", xe - side * 0.001, d0 + side * 0.001, r_dog - 0.0035, bore, y, z,
                 mat=GEAR)
    xa, xb = (d1, c1) if side > 0 else (c1, d1)
    ra_, rb_ = (r_dog - 0.0062, r_dog - 0.0085) if side > 0 else (r_dog - 0.0085, r_dog - 0.0062)
    cone = xlathe(name + "_cone", [(bore, xa), (ra_, xa), (rb_, xb), (bore, xb)], y, z, closed=True,
                  seg=40, mat=GEAR)
    return lib.join(name, [g, dog, neck, cone], asm=asm)


def synchro(key, label, parent, xc, r_hub, r_shaft, out):
    """Synchro unit: splined hub, sliding sleeve with fork groove, two brass baulk rings."""
    a = Asm(key, label, GRP, parent=parent, out=out)
    zt = max(8, int(2 * math.pi * r_hub / 0.0042))
    toothed(key + "_hub", (xc - 0.009, 0, ZC), AX, 0.018, zt, r_hub - 0.0022, r_hub,
            r_in=r_shaft, square=True, mat=ST, asm=a)
    ro = r_hub + 0.010
    sl = [(r_hub + 0.0002, xc - 0.014), (ro - 0.001, xc - 0.014), (ro, xc - 0.013),
          (ro, xc - 0.0045), (ro - 0.0045, xc - 0.0045), (ro - 0.0045, xc + 0.0045),
          (ro, xc + 0.0045), (ro, xc + 0.013), (ro - 0.001, xc + 0.014), (r_hub + 0.0002, xc + 0.014)]
    xlathe(key + "_sleeve", sl, closed=True, seg=56, mat=GEAR, asm=a)
    for s, nm in ((-1, "a"), (1, "b")):
        xa = xc + s * 0.0095
        xb = xc + s * 0.0155
        toothed(key + "_baulk_" + nm, (min(xa, xb), 0, ZC), AX, 0.006, zt, r_hub - 0.0022, r_hub,
                r_in=r_hub - 0.0072, square=True, mat="brass", asm=a)
    return a


def bearing(name, x0, x1, y, z, ro, ri, roller=False, asm=None, origin=None, axis=AX):
    """Rolling bearing: two races, rolling elements and a cage, one object."""
    w = abs(x1 - x0)
    o = origin or (min(x0, x1), y, z)
    t = (ro - ri) * 0.27
    outer = lib.lathe(name + "_o", [(ro - t, 0), (ro, 0), (ro, w), (ro - t, w)], origin=o,
                      axis=axis, seg=40, closed=True, mat=BRG)
    inner = lib.lathe(name + "_i", [(ri, 0), (ri + t, 0), (ri + t, w), (ri, w)], origin=o,
                      axis=axis, seg=40, closed=True, mat=BRG)
    rm = (ro + ri) / 2
    rb = (ro - ri) / 2 - t * 0.8
    n = max(7, int(2 * math.pi * rm / (2.7 * rb)))
    bm = bmesh.new()
    for k in range(n):
        a = 2 * math.pi * k / n
        if roller:
            res = bmesh.ops.create_cone(bm, cap_ends=True, segments=10, radius1=rb, radius2=rb,
                                        depth=w * 0.74)
        else:
            res = bmesh.ops.create_uvsphere(bm, u_segments=10, v_segments=6, radius=rb)
        bmesh.ops.transform(bm, matrix=Matrix.Translation((rm * math.cos(a), rm * math.sin(a),
                                                           w / 2)), verts=res["verts"])
    bm.transform(lib._axis_matrix(o, axis))
    balls = lib.obj_from_bm(name + "_b", bm, mat=ST)
    cage = lib.lathe(name + "_c", [(rm - 0.0007, w * 0.22), (rm + 0.0007, w * 0.22),
                                   (rm + 0.0007, w * 0.78), (rm - 0.0007, w * 0.78)], origin=o,
                     axis=axis, seg=40, closed=True, mat="brass")
    return lib.join(name, [outer, inner, balls, cage], asm=asm)


def fork(name, xc, r_s, rail, c=(0.0, ZC), span=75, t=0.007, asm=None, hub=0.013):
    """Selector fork: arc riding in a sleeve groove (radius r_s) hung from a rail at `rail`."""
    cy, cz = c
    d = Vector((rail[0] - cy, rail[1] - cz))
    d.normalize()
    am = math.degrees(math.atan2(d.y, d.x))
    ro, ri = r_s + 0.006, r_s - 0.0035
    arc = lib.arc2d(cy, cz, ro, am - span, am + span, 22) + lib.arc2d(cy, cz, ri, am + span,
                                                                    am - span, 22)
    band = lib.prism(name + "_band", arc, "YZ", xc - t / 2, xc + t / 2, mat=ST, bevel=0.001)
    tv = Vector((-d.y, d.x))
    b = Vector((cy, cz)) + d * (ro - 0.004)
    rp_ = Vector(rail)
    wb = min(0.017, ro * 0.55)
    neck = lib.prism(name + "_neck", [tuple(b - tv * wb), tuple(b + tv * wb),
                                      tuple(rp_ + tv * 0.011), tuple(rp_ - tv * 0.011)],
                     "YZ", xc - t / 2, xc + t / 2, mat=ST, bevel=0.001)
    hb = xring(name + "_hub", xc - hub, xc + hub, 0.0135, 0.0072, rail[0], rail[1], seg=24,
               mat=ST)
    return lib.join(name, [band, neck, hb], asm=asm)


# ======================================================================================
# bell housing with the two rear engine mountings
# ======================================================================================
def _bellhousing(gb):
    a = Asm("trn_bellhousing", "Bell housing", GRP, parent=gb, out=(-1, 0, 0), info={
        "Purpose": "encloses the flywheel and the clutch",
        "Also Carries": "the two rear engine mountings",
    })
    x0, x1 = X0, XB
    pr = [(0.190, x0), (0.190, x0 + 0.012), (0.180, x0 + 0.014), (0.180, 0.548), (0.172, 0.580),
          (0.150, 0.615), (0.118, 0.640), (0.105, 0.648), (0.105, x1), (0.060, x1), (0.060, 0.650),
          (0.098, 0.650), (0.110, 0.632), (0.142, 0.608), (0.164, 0.578), (0.173, 0.548),
          (0.173, x0)]
    bell = xlathe("bh_bell", pr, closed=True, seg=72, mat=IRON)
    # chimney round the window the release fork comes out of (right side)
    lib.boolean_cut(bell, [lib.box("bh_frame", 0.609, 0.648, 0.108, 0.152, ZC - 0.036, ZC + 0.036,
                                   bevel=0.0)], op="UNION")
    lib.boolean_cut(bell, [
        lib.box("cut_w", 0.615, 0.642, 0.085, 0.200, ZC - 0.030, ZC + 0.030, bevel=0.0),
        # open bottom in front of the flywheel, closed by the pressed dust cover
        lib.box("cut_b", 0.490, 0.560, -0.125, 0.125, 0.400, 0.503, bevel=0.0)])
    obs = [bell]
    # stiffening fins along the cone
    fin = [(0.562, 0.176), (0.580, 0.170), (0.615, 0.148), (0.640, 0.116), (0.655, 0.104),
           (0.655, 0.112), (0.640, 0.125), (0.615, 0.157), (0.580, 0.179), (0.562, 0.184)]
    for k, th in enumerate((45, 90, 135, 225, 270, 315)):
        f = lib.prism(f"bh_fin{k}", [(x, ZC + r) for x, r in fin], "XZ", -0.003, 0.003,
                      mat=IRON, bevel=0.001)
        obs.append(_rotx(f, th - 90))
    # bolt bosses on the engine flange
    angs = [math.radians(v) for v in (22.5, 67.5, 112.5, 157.5, 202.5, 337.5)]
    for k, an in enumerate(angs):
        y, z = 0.189 * math.cos(an), ZC + 0.189 * math.sin(an)
        obs.append(lib.cyl(f"bh_boss{k}", (x0 + 0.002, y, z), (x0 + 0.020, y, z), 0.0090, seg=16,
                           mat=IRON))
    # the two arms that reach out to the rear engine mountings
    mx, my, mz = S.P_ENGINE_MOUNT_R
    for s in (-1, 1):
        obs.append(lib.prism(f"bh_arm{s}", [(s * 0.150, 0.655), (s * 0.150, 0.580),
                                            (s * 0.222, mz + 0.0285), (s * 0.222, mz + 0.047)],
                             "YZ", mx - 0.027, mx + 0.027, mat=IRON, bevel=0.002))
        obs.append(lib.prism(f"bh_pad{s}", lib.fillet2d(
            [(mx - 0.027, s * 0.215), (mx + 0.027, s * 0.215), (mx + 0.027, s * 0.281),
             (mx - 0.027, s * 0.281)], 0.010, 4), "XY", mz + 0.0285, mz + 0.047,
            holes=[lib.circle2d(mx, s * my, 0.0056, 16)], mat=IRON, bevel=0.002))
    # lug the clutch slave cylinder bolts to (right side, ahead of the fork window)
    obs.append(lib.prism("bh_slave_lug", lib.fillet2d([(0.150, ZC - 0.032), (0.218, ZC - 0.032),
                                                       (0.218, ZC + 0.032), (0.150, ZC + 0.032)],
                                                      0.006, 4), "YZ", 0.590, 0.598,
                         holes=[circ(0.198, ZC, 0.0125, 20)], mat=IRON, bevel=0.0015))
    lib.join("bell_housing", obs, asm=a)
    bolts("bell_housing_bolts", [(x0 + 0.020, 0.189 * math.cos(an), ZC + 0.189 * math.sin(an))
                                 for an in angs], (1, 0, 0), r=0.0068, h=0.006, washer=False,
          asm=a)
    bolts("bell_housing_to_gearbox_bolts", ring_pts(0.650, 0, ZC, 0.080, 4, math.radians(45)),
          (-1, 0, 0), r=0.0075, h=0.006, asm=a)
    # pressed-steel dust cover under the flywheel
    u = [(-0.092, 0.503), (-0.092, 0.5005), (-0.078, 0.5005), (-0.074, 0.474), (0.074, 0.474),
         (0.078, 0.5005), (0.092, 0.5005), (0.092, 0.503), (0.0755, 0.503), (0.0715, 0.4765),
         (-0.0715, 0.4765), (-0.0755, 0.503)]
    lib.prism("flywheel_dust_cover", u, "YZ", x0 + 0.003, 0.560, mat=STD, asm=a, bevel=0.0006)
    bolts("flywheel_dust_cover_bolts", [(x, s * 0.085, 0.5005) for x in (0.515, 0.548)
                                        for s in (-1, 1)], (0, 0, -1), r=0.005, h=0.004, asm=a)

    # rear engine mountings: rubber between the arm and the frame bracket (chassis.py)
    for s, sn, nm in ((-1, "L", "left"), (1, "R", "right")):
        m = Asm(f"trn_mount_{sn}", f"Rear engine mounting, {nm}", GRP, parent=a, out=(0, 0, -1),
                info={"Type": "rubber cushion", "Seats On": "a bracket of the frame side rail"})
        y = s * my
        lib.lathe(f"engine_mount_rubber_{sn}", [(0.0058, mz + 0.0025), (0.021, mz + 0.0025),
                                                (0.0240, mz + 0.008), (0.0240, mz + 0.012),
                                                (0.0205, mz + 0.015), (0.0240, mz + 0.018),
                                                (0.0240, mz + 0.022), (0.021, mz + 0.0265),
                                                (0.0058, mz + 0.0265)],
                  origin=(mx, y, 0), axis=(0, 0, 1), seg=32, closed=True, mat="rubber", asm=m)
        p0 = lib.ring(f"em_plate0_{sn}", (mx, y, mz), (mx, y, mz + 0.0025), 0.0245, 0.0056, seg=28,
                      mat="zinc")
        p1 = lib.ring(f"em_plate1_{sn}", (mx, y, mz + 0.0265), (mx, y, mz + 0.0285), 0.0245, 0.0056,
                      seg=28, mat="zinc")
        lib.join(f"engine_mount_plates_{sn}", [p0, p1], asm=m)
        sh = lib.cyl(f"em_shank_{sn}", (mx, y, mz - 0.014), (mx, y, mz + 0.047), 0.005, seg=10,
                     mat="zinc")
        hd = bolts(f"em_head_{sn}", [(mx, y, mz + 0.047)], (0, 0, 1), r=0.0085, h=0.007)
        lib.join(f"engine_mount_bolt_{sn}", [sh, hd], asm=m)
    return a


# ======================================================================================
# clutch: cover with pressure plate, driven plate, release mechanism, slave cylinder
# ======================================================================================
def _diaphragm(name, n=18):
    """Diaphragm spring: a coned ring with radial fingers, built about the local Z axis."""
    r0, r1, r2 = 0.027, 0.090, 0.126

    def xz(r):
        return 0.577 + (r2 - r) / (r2 - r0) * 0.020
    th = 0.002
    bm = bmesh.new()
    gap = 0.11
    for k in range(n):
        a0 = (k + gap) * 2 * math.pi / n
        a1 = (k + 1 - gap) * 2 * math.pi / n
        vs = []
        for dz in (0.0, th):
            for r, aa in ((r1 + 0.002, a0), (r1 + 0.002, a1), (r0, a1 - 0.05), (r0, a0 + 0.05)):
                vs.append(bm.verts.new((r * math.cos(aa), r * math.sin(aa), xz(r) + dz)))
        for f in ((0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6),
                  (3, 0, 4, 7)):
            bm.faces.new([vs[i] for i in f])
    bm.transform(lib._axis_matrix((0, 0, ZC), AX))
    fingers = lib.obj_from_bm(name + "_f", bm, mat=ST, smooth=None)
    rim = xlathe(name + "_r", [(r1, xz(r1)), (r2, xz(r2)), (r2, xz(r2) + th), (r1, xz(r1) + th)],
                 closed=True, seg=72, mat=ST)
    return lib.join(name, [rim, fingers])


def _clutch(gb):
    cl = Asm("trn_clutch", "Clutch", GRP, parent=gb, out=(-1, 0, 0), info={
        "Type": "single dry plate",
        "Operation": "hydraulic",
    })
    # --- cover assembly, bolted to the flywheel ---------------------------------------
    cv = Asm("trn_clutch_cover", "Clutch cover and pressure plate", GRP, parent=cl,
             out=(1, 0, 0), info={"Fixing": "bolted to the flywheel"})
    xlathe("clutch_cover", [(0.1445, 0.5455), (0.160, 0.5455), (0.160, 0.548), (0.1465, 0.548),
                            (0.1465, 0.580), (0.138, 0.590), (0.085, 0.590), (0.085, 0.588),
                            (0.1372, 0.588), (0.1445, 0.5795)], closed=True, seg=72, mat=STD,
           asm=cv)
    xlathe("clutch_pressure_plate", [(0.092, 0.555), (0.140, 0.555), (0.140, 0.570),
                                     (0.125, 0.572), (0.124, 0.5768), (0.118, 0.5768),
                                     (0.117, 0.572), (0.092, 0.572)], closed=True, seg=72,
           mat="cast_iron", asm=cv)
    d = _diaphragm("clutch_diaphragm_spring")
    cv.add(d)
    bolts("clutch_cover_bolts", ring_pts(0.548, 0, ZC, 0.1545, 6, 0.3), (1, 0, 0), r=0.0052,
          h=0.0045, washer=False, asm=cv)
    lib.bolt_circle("clutch_cover_rivets", (0.590, 0, ZC), AX, 0.094, 9, 0.004, 0.0018,
                    hexagon=False, mat=ST, asm=cv)

    # --- driven plate ------------------------------------------------------------------
    dp = Asm("trn_clutch_disc", "Clutch driven plate", GRP, parent=cl, out=(1, 0, 0),
             info={"Hub": "splined to the gearbox input shaft", "Damper": "coil springs in the hub"})
    xring("clutch_lining_front", 0.5458, 0.5492, 0.1375, 0.0975, seg=72, mat="trn_friction", asm=dp)
    xring("clutch_lining_rear", 0.5516, 0.5550, 0.1375, 0.0975, seg=72, mat="trn_friction", asm=dp)
    xring("clutch_disc_plate", 0.5492, 0.5516, 0.1375, 0.0622, seg=72, mat=ST, asm=dp)
    hub = xring("cd_hub", 0.546, 0.572, 0.0225, 0.0138, seg=48, mat=STD)
    wins = []
    for k in range(6):
        an = 2 * math.pi * k / 6
        c, sn = math.cos(an), math.sin(an)
        wins.append([(0.044 * c + u * c - t * sn, ZC + 0.044 * sn + u * sn + t * c)
                     for u, t in ((-0.0052, -0.0098), (0.0052, -0.0098), (0.0052, 0.0098),
                                  (-0.0052, 0.0098))])
    web = lib.prism("cd_web", circ(0, ZC, 0.062, 60), "YZ", 0.5475, 0.5535,
                    holes=[circ(0, ZC, 0.020, 32)] + wins, mat=STD, bevel=0.0006)
    spl = toothed("cd_spl", (0.546, 0, ZC), AX, 0.026, 21, 0.0124, 0.0139, r_in=0.0138,
                  square=True, mat=STD)
    lib.join("clutch_disc_hub", [hub, spl, web], asm=dp)
    bm = bmesh.new()
    for k in range(6):
        an = 2 * math.pi * k / 6
        res = bmesh.ops.create_cone(bm, cap_ends=True, segments=12, radius1=0.0046,
                                    radius2=0.0046, depth=0.018)
        M = (Matrix.Rotation(an + math.pi / 2, 4, "Z") @ Matrix.Translation((0.044, 0, 0.5505))
             @ Matrix.Rotation(math.pi / 2, 4, "X"))
        bmesh.ops.transform(bm, matrix=M, verts=res["verts"])
    bm.transform(lib._axis_matrix((0, 0, ZC), AX))
    lib.obj_from_bm("clutch_damper_springs", bm, mat=ST, asm=dp)

    # --- release bearing and fork -----------------------------------------------------
    rl = Asm("trn_clutch_release", "Release bearing and fork", GRP, parent=cl, out=(0, 1, 0),
             info={"Fork": "pivots on a ball stud, leaves the housing on the right"})
    bearing("release_bearing", 0.600, 0.616, 0, ZC, 0.036, 0.024, asm=rl)
    xlathe("release_bearing_hub", [(0.0165, 0.602), (0.024, 0.602), (0.024, 0.616), (0.040, 0.616),
                                   (0.040, 0.622), (0.0225, 0.622), (0.0225, 0.640),
                                   (0.0165, 0.640)], closed=True, seg=40, mat=STD, asm=rl)
    out = ([(-0.030, ZC + 0.037), (0.040, ZC + 0.037), (0.075, ZC + 0.022), (0.207, ZC + 0.012),
            (0.207, ZC - 0.012), (0.075, ZC - 0.022), (0.040, ZC - 0.037), (-0.030, ZC - 0.037),
            (-0.030, ZC - 0.0245)]
           + lib.arc2d(0, ZC, 0.0245, -90, 90, 14) + [(-0.030, ZC + 0.0245)])
    out = out[::-1]
    lever = lib.prism("rf_plate", out, "YZ", 0.6255, 0.6295, mat=STD, bevel=0.0008)
    pads = [lib.box(f"rf_pad{s}", 0.6222, 0.6258, -0.010, 0.010, ZC + s * 0.031 - 0.0055,
                    ZC + s * 0.031 + 0.0055, mat=STD, bevel=0.001) for s in (-1, 1)]
    rib = lib.box("rf_rib", 0.6225, 0.6258, 0.050, 0.148, ZC - 0.004, ZC + 0.004, mat=STD,
                  bevel=0.001)
    lib.join("release_fork", [lever] + pads + [rib], asm=rl)
    ball = lib.sphere("rf_ball", (0.6362, 0.085, ZC), 0.0068, seg=16, rings=8, mat=ST)
    stem = lib.cyl("rf_stem", (0.6362, 0.085, ZC), (0.6500, 0.085, ZC), 0.0048, seg=12, mat=ST)
    hexn = lib.cyl("rf_hex", (0.6450, 0.085, ZC), (0.6500, 0.085, ZC), 0.0085, seg=6, mat=ST,
                   smooth=None)
    lib.join("release_fork_pivot", [ball, stem, hexn], asm=rl)
    lib.prism("release_fork_boot", lib.fillet2d([(0.609, ZC - 0.036), (0.648, ZC - 0.036),
                                                 (0.648, ZC + 0.036), (0.609, ZC + 0.036)],
                                                0.006, 4), "XZ", 0.152, 0.164,
              holes=[lib.rect2d(0.6245, 0.6305, ZC - 0.021, ZC + 0.021)], mat="rubber", asm=rl,
              bevel=0.002)

    # --- slave cylinder on the right of the bell housing --------------------------------
    sl = Asm("trn_clutch_slave", "Clutch slave cylinder", GRP, parent=cl, out=(0, 1, 0),
             info={"Location": "right side of the bell housing"})
    ys = 0.198
    body = xlathe("sl_body", [(0, 0.530), (0.0125, 0.530), (0.0155, 0.533), (0.0155, 0.5865),
                              (0.0105, 0.5865), (0.0105, 0.545), (0, 0.545)], ys, ZC, seg=32,
                  mat=ALU)
    fl = lib.prism("sl_flange", lib.fillet2d([(0.178, ZC + 0.008), (0.178, ZC + 0.030),
                                              (0.192, ZC + 0.030), (0.218, ZC - 0.008),
                                              (0.218, ZC - 0.030), (0.204, ZC - 0.030)], 0.005, 4),
                   "YZ", 0.5865, 0.590, holes=[circ(ys, ZC, 0.0095, 16)], mat=ALU, bevel=0.0008)
    b1 = lib.cyl("sl_boss1", (0.538, ys, ZC + 0.012), (0.538, ys, ZC + 0.019), 0.006, seg=12,
                 mat=ALU)
    # inlet port: the hose from the clutch master cylinder (ancillaries.py) screws in here
    b2 = lib.ring("sl_boss2", (0.556, ys, ZC + 0.012), (0.556, ys, ZC + 0.019), 0.007, 0.0032,
                  seg=14, mat=ALU)
    lib.join("clutch_slave_cylinder", [body, fl, b1, b2], asm=sl)
    bolts("clutch_slave_bolts", [(0.5865, 0.184, ZC + 0.022), (0.5865, 0.212, ZC - 0.022)],
          (-1, 0, 0), r=0.005, h=0.0045, asm=sl)
    rod = lib.cyl("sl_rod", (0.562, ys, ZC), (0.6215, ys, ZC), 0.0035, seg=12, mat=ST)
    pst = lib.cyl("sl_piston", (0.552, ys, ZC), (0.566, ys, ZC), 0.0102, seg=20, mat=ST)
    tip = lib.sphere("sl_rod_tip", (0.6213, ys, ZC), 0.0042, seg=12, rings=6, mat=ST)
    nut = lib.cyl("sl_rod_nut", (0.612, ys, ZC), (0.617, ys, ZC), 0.006, seg=6, mat=ST, smooth=None)
    lib.join("clutch_slave_pushrod", [rod, tip, nut, pst], asm=sl)
    lib.lathe("clutch_slave_boot", [(0.0040, 0.0), (0.0118, 0.0), (0.0118, 0.006), (0.0085, 0.010),
                                    (0.0105, 0.014), (0.0062, 0.020), (0.0040, 0.020)],
              origin=(0.5903, ys, ZC), axis=AX, seg=24, closed=True, mat="rubber", asm=sl)
    bl = lib.cyl("sl_bleed_hex", (0.538, ys, ZC + 0.019), (0.538, ys, ZC + 0.025), 0.0048, seg=6,
                 mat="zinc", smooth=None)
    bn = lib.cyl("sl_bleed_nip", (0.538, ys, ZC + 0.025), (0.538, ys, ZC + 0.033), 0.0026, seg=10,
                 mat="zinc")
    lib.join("clutch_slave_bleed_nipple", [bl, bn], asm=sl)
    return cl


# ======================================================================================
# H42 gear case
# ======================================================================================
def _rev_idler_axis():
    """Reverse idler centre: meshes with the mainshaft (28) and countershaft (14) gears."""
    pa, pb = circ_x((0.0, ZC), (28 + 17) * M_R / 2, (0.0, ZL), (14 + 17) * M_R / 2)
    return pa if pa[0] < 0 else pb


def _gearcase(gb, ci):
    a = Asm("trn_gearcase", "Gear case", GRP, parent=gb, out=(0, 0, -1), info={
        "Contains": "input shaft, mainshaft, countershaft and reverse idler",
        "Rear Face": "the transfer case bolts straight on to it",
    })
    xa, xb = XB, XG
    r, r2 = 0.014, 0.008
    u = [(-0.100, 0.748, 0), (-0.100, 0.600, r), (-0.062, 0.508, r), (0.062, 0.508, r),
         (0.100, 0.600, r), (0.100, 0.748, 0), (0.091, 0.748, 0), (0.091, 0.602, r2),
         (0.0565, 0.5165, r2), (-0.0565, 0.5165, r2), (-0.091, 0.602, r2), (-0.091, 0.748, 0)]
    tube = lib.prism("gc_tube", lib.fillet2d(u, r, 5), "YZ", xa + 0.010, xb - 0.010, mat=IRON,
                     bevel=0.002)
    # power take-off window in the right-hand wall
    lib.boolean_cut(tube, [lib.box("cut_pto", 0.795, 0.865, 0.080, 0.120, 0.618, 0.690, bevel=0.0)])
    obs = [tube]
    wall = lib.fillet2d([(p[0], p[1], 0 if p[1] > 0.74 else 0.014) for p in P_GBW], 0.014, 5)
    obs.append(lib.prism("gc_front", wall, "YZ", xa, xa + 0.012,
                         holes=[circ(0, ZC, 0.036, 40), circ(0, ZL, 0.0116, 24)], mat=IRON,
                         bevel=0.002))
    obs.append(lib.prism("gc_rear", wall, "YZ", xb - 0.012, xb,
                         holes=[circ(0, ZC, 0.040, 40), circ(0, ZL, 0.0116, 24),
                                circ(ci[0], ci[1], 0.0086, 20)], mat=IRON, bevel=0.002))
    for s in (-1, 1):
        obs.append(lib.box(f"gc_lip{s}", xa + 0.010, xb - 0.010, min(s * 0.092, s * 0.108),
                           max(s * 0.092, s * 0.108), 0.738, 0.748, mat=IRON, bevel=0.002))
        for i, x in enumerate((0.730, 0.900)):
            obs.append(lib.prism(f"gc_rib{s}{i}", [(s * 0.098, 0.740), (s * 0.107, 0.740),
                                                   (s * 0.107, 0.602), (s * 0.068, 0.508),
                                                   (s * 0.060, 0.510), (s * 0.098, 0.602)],
                                 "YZ", x - 0.004, x + 0.004, mat=IRON, bevel=0.0015))
    obs.append(rib_x("gc_keel", xa + 0.010, xb - 0.010, 0.0, 0.508, 0, -1, h=0.004, t=0.030,
                     mat=IRON))
    # internal web that carries the front end of the reverse idler shaft
    obs.append(lib.prism("gc_idler_web", [(-0.094, 0.602), (-0.094, ci[1] + 0.034),
                                          (ci[0], ci[1] + 0.019), (ci[0] + 0.017, ci[1]),
                                          (ci[0], ci[1] - 0.019), (-0.086, 0.580)], "YZ", 0.914, 0.926,
                         holes=[circ(ci[0], ci[1], 0.0086, 20)], mat=IRON, bevel=0.0015))
    obs.append(xring("gc_cs_boss", xb - 0.016, xb - 0.011, 0.020, 0.0116, 0, ZL, mat=IRON))
    obs.append(lib.cyl("gc_fill_boss", (0.770, -0.098, 0.640), (0.770, -0.106, 0.640), 0.015,
                       seg=20, mat=IRON))
    lib.join("gear_case", obs, asm=a)
    lib.cyl("gear_case_drain_plug", (0.790, 0, 0.5045), (0.790, 0, 0.5005), 0.010, seg=6,
            mat="zinc", asm=a, smooth=None)
    lib.cyl("gear_case_filler_plug", (0.770, -0.106, 0.640), (0.770, -0.112, 0.640), 0.010, seg=6,
            mat="zinc", asm=a, smooth=None)

    pc = Asm("trn_pto_cover", "Power take-off cover", GRP, parent=a, out=(0, 1, 0),
             info={"Purpose": "closes the opening a power take-off can be driven through"})
    lib.box("pto_cover_plate", 0.782, 0.878, 0.100, 0.105, 0.605, 0.703, mat=STD, asm=pc,
            bevel=0.002)
    bolts("pto_cover_bolts", [(x, 0.105, z) for x in (0.789, 0.830, 0.871) for z in (0.611, 0.697)],
          (0, 1, 0), r=0.0052, h=0.0045, asm=pc)

    fr = Asm("trn_front_retainer", "Front bearing retainer", GRP, parent=a, out=(-1, 0, 0),
             info={"Sleeve": "the clutch release bearing slides on it"})
    xlathe("front_bearing_retainer", [(0.0125, 0.590), (0.016, 0.590), (0.016, 0.646),
                                      (0.020, 0.650), (0.052, 0.650), (0.052, xa), (0.026, xa),
                                      (0.026, 0.653), (0.0125, 0.653)], closed=True, seg=48,
           mat=IRON, asm=fr)
    bolts("front_bearing_retainer_bolts", ring_pts(0.650, 0, ZC, 0.043, 4, 0.0), (-1, 0, 0),
          r=0.0052, h=0.0045, asm=fr)
    xring("input_shaft_oil_seal", 0.6535, 0.6595, 0.026, 0.0117, mat="rubber", asm=fr)
    return a


# ======================================================================================
# H42 gear train
# ======================================================================================
def _mainshaft(gb):
    a = Asm("trn_mainshaft", "Input shaft and mainshaft", GRP, parent=gb, out=(0, 0, 1), info={
        "Gears": "1st, 2nd and 3rd run free on the shaft, 4th is direct drive",
        "Synchromesh": "on all four forward gears",
    })
    fx, rx = (-1, 0, 0), (1, 0, 0)
    # input shaft ------------------------------------------------------------------------
    ins = Asm("trn_input_shaft", "Input shaft", GRP, parent=a, out=fx, info={
        "Splines": "carry the clutch driven plate",
        "Gear": "drives the countershaft",
    })
    core = shaft("in_core", [(0.547, 0.585, 0.0118), (0.585, 0.660, 0.0115),
                             (0.660, 0.682, 0.0180), (0.682, X_IN[1] + 0.0025, 0.0215)], mat=ST)
    spl = toothed("in_spline", (0.548, 0, ZC), AX, 0.036, 21, 0.0116, 0.0135, r_in=0.0110,
                  square=True, mat=ST)
    g = gear("in_gear", X_IN[0], X_IN[1], 0, ZC, 20, M_G, helix=HX, bore=0.0200)
    disc = xring("in_disc", X_IN[1] - 0.001, X_IN[1] + 0.0025, 0.0265, 0.011, mat=GEAR)
    dog = dog_teeth("in_dog", X_IN[1] + 0.0015, X_IN[1] + 0.0085, 0.030, 0.011)
    cone = xlathe("in_cone", [(0.011, X_IN[1] + 0.0085), (0.0232, X_IN[1] + 0.0085),
                              (0.0210, X_IN[1] + 0.0145), (0.011, X_IN[1] + 0.0145)],
                  closed=True, seg=40, mat=GEAR)
    lib.join("input_shaft", [core, spl, g, disc, dog, cone], asm=ins)
    bearing("input_shaft_bearing", 0.660, 0.676, 0, ZC, 0.036, 0.018, asm=ins)

    # mainshaft --------------------------------------------------------------------------
    core = shaft("ms_core", [
        (X_IN[1] + 0.016, 0.748, 0.0150), (0.748, 0.790, 0.0168), (0.790, 0.797, 0.0250),
        (0.797, 0.8395, 0.0188), (0.8395, 0.8645, 0.0200), (0.8645, 0.909, 0.0188),
        (0.909, 0.914, 0.0260), (0.914, 0.980, 0.0175), (0.980, 1.000, 0.0200),
        (1.000, 1.186, 0.0165), (1.186, 1.2185, 0.0150), (1.2185, 1.236, 0.0128),
        (1.236, 1.2495, 0.0120)], mat=ST)
    spl = [toothed("ms_spl34", (XS34 - 0.0095, 0, ZC), AX, 0.019, 20, 0.0148, 0.0165, r_in=0.014,
                   square=True, mat=ST),
           toothed("ms_spl12", (XS12 - 0.0095, 0, ZC), AX, 0.019, 26, 0.0198, 0.0215, r_in=0.019,
                   square=True, mat=ST),
           toothed("ms_spl_r", (X_R[0], 0, ZC), AX, X_R[1] - X_R[0], 22, 0.0172, 0.0188,
                   r_in=0.0165, square=True, mat=ST),
           toothed("ms_spl_out", (1.188, 0, ZC), AX, 0.030, 22, 0.0148, 0.0166, r_in=0.014,
                   square=True, mat=ST)]
    lib.join("mainshaft", [core] + spl, asm=a)
    bearing("mainshaft_rear_bearing", 0.980, 0.998, 0, ZC, 0.040, 0.020, asm=a)

    synchro("trn_synchro_34", "3rd/4th synchromesh", a, XS34, 0.030, 0.0165, fx)
    g3 = Asm("trn_gear_3", "3rd speed gear", GRP, parent=a, out=fx)
    speed_gear("gear_3rd", X_3, 25, M_G, HX, 0.0170, -1, 0.030, g3)
    g2 = Asm("trn_gear_2", "2nd speed gear", GRP, parent=a, out=fx)
    speed_gear("gear_2nd", X_2, 32, M_G, HX, 0.0190, +1, 0.038, g2)
    synchro("trn_synchro_12", "1st/2nd synchromesh", a, XS12, 0.038, 0.0215, fx)
    g1 = Asm("trn_gear_1", "1st speed gear", GRP, parent=a, out=rx, info={"Ratio": "3.555:1"})
    speed_gear("gear_1st", X_1, 39, M_G, HX, 0.0190, -1, 0.038, g1)
    gr = Asm("trn_gear_rev", "Reverse gear", GRP, parent=a, out=rx)
    gear("gear_reverse", X_R[0], X_R[1], 0, ZC, 28, M_R, bore=0.0188, asm=gr)
    xring("gear_reverse_spacer", X_R[1] + 0.0005, 0.9795, 0.0245, 0.0177, mat=BRG, asm=gr)
    return a


def _countershaft(gb, ci):
    a = Asm("trn_countershaft", "Countershaft", GRP, parent=gb, out=(0, 0, -1), info={
        "Construction": "five gears in one piece",
        "Bearings": "needle rollers on a fixed shaft",
    })
    cm, cl = (0.0, ZC), (0.0, ZL)
    obs = [xlathe("cs_barrel", [(0.0145, 0.676), (0.024, 0.676), (0.024, 0.926), (0.0172, 0.930),
                                (0.0172, 0.980), (0.0145, 0.980)], 0, ZL, closed=True, seg=40,
                  mat=GEAR)]
    for nm, xr, zm, zl in (("c", X_IN, 20, 42), ("3", X_3, 25, 37), ("2", X_2, 32, 30),
                           ("1", X_1, 39, 23)):
        obs.append(gear("cs_gear_" + nm, xr[0], xr[1], 0, ZL, zl, M_G, helix=-HX, bore=0.0235,
                        phase=mesh_phase(zm, 0.0, cm, zl, cl)))
    ph_i = mesh_phase(28, 0.0, cm, 17, ci)
    obs.append(gear("cs_gear_r", X_R[0], X_R[1], 0, ZL, 14, M_R, bore=0.0165,
                    phase=mesh_phase(17, ph_i, ci, 14, cl)))
    lib.join("countershaft_gear_cluster", obs, asm=a)
    lib.cyl("countershaft", (0.662, 0, ZL), (0.998, 0, ZL), 0.0115, seg=24, edge=0.001, mat=BRG,
            asm=a)
    bearing("countershaft_needle_bearing_front", 0.680, 0.702, 0, ZL, 0.0145, 0.0115, roller=True,
            asm=a)
    bearing("countershaft_needle_bearing_rear", 0.954, 0.976, 0, ZL, 0.0145, 0.0115, roller=True,
            asm=a)
    xring("countershaft_thrust_washer_front", 0.6725, 0.6755, 0.026, 0.0118, 0, ZL, mat="brass",
          asm=a)
    xring("countershaft_thrust_washer_rear", 0.9805, 0.9838, 0.020, 0.0118, 0, ZL, mat="brass",
          asm=a)

    ri = Asm("trn_reverse_idler", "Reverse idler gear", GRP, parent=gb, out=(0, -1, 0),
             info={"Purpose": "turns the mainshaft the other way for reverse"})
    g = gear("ri_gear", X_R[0] - 0.002, X_R[1] + 0.002, ci[0], ci[1], 17, M_R, bore=0.0085,
             phase=ph_i)
    col = xlathe("ri_collar", [(0.0085, 0.934), (0.021, 0.934), (0.021, 0.9375), (0.0146, 0.9375),
                               (0.0146, 0.9465), (0.021, 0.9465), (0.021, X_R[0] - 0.0015),
                               (0.0085, X_R[0] - 0.0015)], ci[0], ci[1], closed=True, seg=32,
                 mat=GEAR)
    lib.join("reverse_idler_gear", [g, col], asm=ri)
    lib.cyl("reverse_idler_shaft", (0.915, ci[0], ci[1]), (0.997, ci[0], ci[1]), 0.0083, seg=20,
            edge=0.001, mat=BRG, asm=ri)
    xring("reverse_idler_spacer", X_R[1] + 0.0025, XG - 0.0125, 0.015, 0.0086, ci[0], ci[1],
          mat="brass", asm=ri)
    return a


def _top_cover(gb, ci):
    a = Asm("trn_top_cover", "Top cover with shift rails and forks", GRP, parent=gb,
            out=(0, 0, 1), info={
                "Rails": "three: 1st/2nd, 3rd/4th and reverse",
                "Tower": "carries the gear lever",
            })
    px, py, _ = S.P_GEAR_LEVER
    xa, xb = XB + 0.004, XG - 0.004
    yw = 0.084
    rim = lib.prism("tc_rim", lib.rect2d(xa, xb, -0.100, 0.100, 0.010), "XY", 0.748, 0.755,
                    holes=[lib.rect2d(xa + 0.012, xb - 0.012, -0.074, 0.074)], mat=ALU, bevel=0.0015)
    obs = [rim]
    for s in (-1, 1):
        obs.append(lib.box(f"tc_side{s}", xa, xb, min(s * 0.074, s * yw), max(s * 0.074, s * yw),
                           0.754, 0.792, mat=ALU, bevel=0.002))
    holes = [circ(y, Z_RAIL, 0.0072, 16) for y in Y_RAILS]
    for i, (x0, x1) in enumerate(((xa, xa + 0.012), (xb - 0.012, xb))):
        obs.append(lib.prism(f"tc_end{i}", lib.rect2d(-yw, yw, 0.754, 0.792), "YZ", x0, x1,
                             holes=holes, mat=ALU, bevel=0.002))
    obs.append(lib.prism("tc_top", lib.rect2d(xa, xb, -yw, yw, 0.012), "XY", 0.786, 0.794,
                         holes=[lib.circle2d(px, py, 0.021, 28)], mat=ALU, bevel=0.002))
    obs.append(lib.lathe("tc_tower", [(0.021, 0.793), (0.038, 0.793), (0.038, 0.812),
                                      (0.031, 0.826), (0.031, 0.852), (0.0168, 0.852),
                                      (0.0168, 0.832), (0.011, 0.827), (0.011, 0.822),
                                      (0.021, 0.812)], origin=(px, py, 0), axis=(0, 0, 1), seg=40,
                         closed=True, mat=ALU))
    for i, x in enumerate((0.720, 0.880, 0.950)):
        obs.append(lib.box(f"tc_rib{i}", x - 0.003, x + 0.003, -yw + 0.004, yw - 0.004, 0.793,
                           0.799, mat=ALU, bevel=0.0015))
    for s in (-1, 1):
        obs.append(lib.prism(f"tc_web{s}", [(px + s * 0.036, 0.793), (px + s * 0.070, 0.793),
                                            (px + s * 0.036, 0.812)], "XZ", -0.004, 0.004, mat=ALU,
                             bevel=0.001))
    lib.join("top_cover", obs, asm=a)
    bolts("top_cover_bolts", [(x, s * 0.0925, 0.755) for x in (0.674, 0.752, 0.830, 0.908, 0.986)
                              for s in (-1, 1)], (0, 0, 1), r=0.0048, h=0.0045, asm=a)
    lib.cyl("gearbox_breather", (0.960, 0.050, 0.794), (0.960, 0.050, 0.806), 0.005, seg=6,
            mat="zinc", asm=a, smooth=None)

    # rails with their gates, forks ------------------------------------------------------
    rl = Asm("trn_shift_rails", "Shift rails and forks", GRP, parent=a, out=(0, 0, -1))
    names = ("reverse", "1st_2nd", "3rd_4th")
    for y, nm in zip(Y_RAILS, names):
        rail = lib.cyl(f"rail_{nm}", (xa + 0.001, y, Z_RAIL), (xb - 0.001, y, Z_RAIL), 0.007,
                       seg=18, edge=0.0008, mat=BRG)
        ya, yb = (-0.009, 0.009) if y == 0 else sorted((math.copysign(0.011, y),
                                                        math.copysign(0.045, y)))
        gate = [lib.box(f"gate_{nm}{k}", x0, x1, ya, yb, Z_RAIL + 0.004, Z_RAIL + 0.019, mat=ST,
                        bevel=0.001)
                for k, (x0, x1) in enumerate(((px - 0.0130, px - 0.0075), (px + 0.0075, px + 0.0130)))]
        lib.join(f"shift_rail_{nm}", [rail] + gate, asm=rl)
    fork("shift_fork_3rd_4th", XS34, 0.040, (Y_RAILS[2], Z_RAIL), asm=rl)
    fork("shift_fork_1st_2nd", XS12, 0.048, (Y_RAILS[1], Z_RAIL), asm=rl)
    fork("shift_fork_reverse", 0.942, 0.0183, (Y_RAILS[0], Z_RAIL), c=ci, span=80, t=0.006,
         asm=rl)
    return a


def _gear_lever(gb):
    px, py, pz = S.P_GEAR_LEVER
    a = Asm("trn_gear_lever", "Gear lever", GRP, parent=gb, out=(0, 0, 1),
            info={"Position": "on the floor, straight into the gearbox top cover"})
    ball = lib.sphere("gl_ball", (px, py, pz), 0.015, seg=24, rings=12, mat=ST)
    low = lib.cyl("gl_lower", (px, py, Z_RAIL + 0.013), (px, py, pz), 0.0068, seg=14, mat=ST)
    tip = lib.sphere("gl_tip", (px, py, Z_RAIL + 0.0125), 0.0052, seg=14, rings=8, mat=ST)
    end = Vector((0.9285, py, 1.060))
    d = (end - Vector((0.900, py, 1.020))).normalized()
    rod = lib.tube("gl_rod", [(px, py, pz), (px, py, 0.955), (0.900, py, 1.020), tuple(end)],
                   0.0075, seg=14, fillet=0.05, fillet_n=8, mat=ST)
    lib.join("gear_lever", [rod, ball, low, tip], asm=a)
    lib.lathe("gear_lever_knob", [(0.0077, -0.014), (0.0105, -0.014), (0.012, -0.004),
                                  (0.020, 0.006), (0.0245, 0.018), (0.0235, 0.030), (0.017, 0.039),
                                  (0.008, 0.043), (0, 0.044), (0, 0.004), (0.0077, 0.004)],
              origin=tuple(end), axis=tuple(d), seg=32, closed=True, mat="plastic_black", asm=a)
    lib.lathe("gear_lever_retainer_cap", [(0.012, 0.8525), (0.012, 0.858), (0.034, 0.858),
                                          (0.034, 0.838), (0.0315, 0.838), (0.0315, 0.8525)],
              origin=(px, py, 0), axis=(0, 0, 1), seg=40, closed=True, mat="zinc", asm=a)
    # rubber boot: a real shell round the lever, standing on the cap
    outer = [(0.037, 0.8585), (0.037, 0.864)]
    nf = 4
    for k in range(nf):
        z = 0.866 + 0.046 * k / nf
        r = 0.030 - 0.017 * k / nf
        outer += [(r, z), (r + 0.006, z + 0.007)]
    outer += [(0.0125, 0.915), (0.0125, 0.925)]
    inner = [(max(r - 0.0022, 0.0078), z) for r, z in outer]
    inner[0] = (0.028, 0.8585)
    inner[-1] = (0.0078, 0.925)
    lib.lathe("gear_lever_boot", outer + inner[::-1], origin=(px, py, 0), axis=(0, 0, 1), seg=40,
              closed=True, mat="rubber", asm=a, smooth=60)
    return a


# ======================================================================================
# transfer case
# ======================================================================================

def _tc_case(tc, ci):
    a = Asm("trn_tc_case", "Transfer case", GRP, parent=tc, out=(0, 0, 1), info={
        "Contains": "input gear, idler gear, output shaft with high and low gears",
        "Layout": "output shaft to the right of and below the gearbox",
    })
    x0, x1 = XG, XT
    xs0, xs1 = X_STEP
    rr = 0.020
    fin = prof(P_TF, -0.008, rr)
    wall = lib.fillet2d([(p[0], p[1], 0 if p[1] > 0.74 else 0.014) for p in P_GBW], 0.014, 5)
    obs = [lib.prism("tcc_flange", wall, "YZ", x0, x0 + 0.012, holes=[circ(0, ZC, 0.046, 40)],
                     mat=IRON, bevel=0.002)]
    obs.append(lib.prism("tcc_neck", prof(P_TF, 0, rr), "YZ", x0 + 0.010, xs0 + 0.002, holes=[fin],
                         mat=IRON, bevel=0.002))
    obs.append(lib.prism("tcc_step", prof(P_TR, 0, rr), "YZ", xs0, xs1,
                         holes=[fin, circ(YO, ZO, 0.042, 44), circ(ci[0], ci[1], 0.0151, 24),
                                circ(R_RANGE[0], R_RANGE[1], 0.0082, 16)], mat=IRON, bevel=0.002))
    tube = lib.prism("tcc_tube", prof(P_TR, 0, rr), "YZ", xs1 - 0.002, x1 - 0.010,
                     holes=[prof(P_TR, -0.008, rr)], mat=IRON, bevel=0.002)
    lib.boolean_cut(tube, [
        # side opening for a power take-off (left wall) and the speedometer drive (right wall)
        lib.box("cut_pto", 1.150, 1.215, -0.090, -0.050, 0.575, 0.665, bevel=0.0),
        lib.cyl("cut_speedo", (1.2255, 0.190, 0.476), (1.2255, 0.230, 0.476), 0.0092, seg=20)])
    obs.append(tube)
    obs.append(lib.prism("tcc_rear", prof(P_TR, 0, rr), "YZ", x1 - 0.012, x1,
                         holes=[circ(0, ZC, 0.030, 36), circ(YO, ZO, 0.040, 44),
                                circ(ci[0], ci[1], 0.0151, 24),
                                circ(R_RANGE[0], R_RANGE[1], 0.0082, 16)], mat=IRON, bevel=0.002))
    # ribs: along the flanks, and webs from the neck down to the step
    for i, (y, z, ny, nz) in enumerate(((-0.072, 0.530, -1, 0), (0.212, 0.535, 1, 0),
                                        (0.162, 0.6175, 0.545, 0.838), (0.110, 0.418, 0, -1))):
        obs.append(rib_x(f"tcc_rib{i}", xs0 + 0.004, x1 - 0.015, y, z, ny, nz, h=0.006, mat=IRON))
    for i, y in enumerate((-0.040, 0.040)):
        obs.append(lib.prism(f"tcc_web{i}", [(x0 + 0.010, 0.592), (xs0 + 0.002, 0.592),
                                             (xs0 + 0.002, 0.550), (x0 + 0.010, 0.580)], "XZ",
                             y - 0.004, y + 0.004, mat=IRON, bevel=0.001))
    obs.append(lib.cyl("tcc_drain_boss", (1.180, 0.115, 0.420), (1.180, 0.115, 0.414), 0.015,
                       seg=20, mat=IRON))
    obs.append(lib.cyl("tcc_fill_boss", (x1 - 0.002, -0.045, 0.600), (x1 + 0.004, -0.045, 0.600),
                       0.015, seg=20, mat=IRON))
    lib.join("transfer_case", obs, asm=a)
    lib.cyl("transfer_drain_plug", (1.180, 0.115, 0.414), (1.180, 0.115, 0.4075), 0.010, seg=6,
            mat="zinc", asm=a, smooth=None)
    lib.cyl("transfer_filler_plug", (x1 + 0.004, -0.045, 0.600), (x1 + 0.0105, -0.045, 0.600),
            0.010, seg=6, mat="zinc", asm=a, smooth=None)
    bolts("transfer_to_gearbox_bolts", [(x0 + 0.012, s * 0.090, z) for s in (-1, 1)
                                        for z in (0.615, 0.728)]
          + [(x0 + 0.012, -0.040, 0.530), (x0 + 0.012, 0.040, 0.530)], (1, 0, 0), r=0.0068,
          h=0.006, asm=a)

    pc = Asm("trn_tc_side_cover", "Side cover (power take-off opening)", GRP, parent=a,
             out=(0, -1, 0))
    lib.box("transfer_side_cover", 1.138, 1.227, -0.0775, -0.072, 0.563, 0.677, mat=STD, asm=pc,
            bevel=0.002)
    bolts("transfer_side_cover_bolts", [(x, -0.0775, z) for x in (1.145, 1.1825, 1.220)
                                        for z in (0.570, 0.670)], (0, -1, 0), r=0.0052, h=0.0045,
          asm=pc)

    rc = Asm("trn_tc_rear_cover", "Rear bearing cover", GRP, parent=a, out=(1, 0, 0),
             info={"Covers": "the bearing at the end of the gearbox mainshaft"})
    xlathe("transfer_rear_bearing_cover", [(0, x1), (0.043, x1), (0.043, x1 + 0.006),
                                           (0.028, x1 + 0.006), (0.025, x1 + 0.012),
                                           (0, x1 + 0.012)], seg=40, mat=IRON, asm=rc)
    bolts("transfer_rear_bearing_cover_bolts", ring_pts(x1 + 0.006, 0, ZC, 0.036, 4, 0.785),
          (1, 0, 0), r=0.005, h=0.0045, asm=rc)
    return a


def _tc_gears(tc, ci):
    cin, co = (0.0, ZC), (YO, ZO)
    # input gear on the end of the gearbox mainshaft ---------------------------------------
    a = Asm("trn_tc_input_gear", "Transfer input gear", GRP, parent=tc, out=(1, 0, 0),
            info={"Fitting": "splined to the end of the gearbox mainshaft"})
    gear("transfer_input_gear", X_THIGH[0], X_THIGH[1], 0, ZC, 25, TC_M1, helix=TC_HX,
         bore=0.0168, asm=a)
    xring("transfer_input_spacer", 1.0015, X_THIGH[0] - 0.0005, 0.0215, 0.0168, mat=BRG, asm=a)
    lib.ring("transfer_input_nut", (1.2188, 0, ZC), (1.2285, 0, ZC), 0.0195, 0.0129, seg=6,
             mat="zinc", asm=a, smooth=None)
    bearing("mainshaft_end_bearing", 1.236, 1.2495, 0, ZC, 0.030, 0.012, asm=a)

    # idler ------------------------------------------------------------------------------
    b = Asm("trn_tc_idler", "Idler gear and shaft", GRP, parent=tc, out=(0, 0, -1), info={
        "Construction": "two gears in one piece",
        "Bearings": "needle rollers on a fixed shaft",
    })
    y, z = ci
    ph_b = mesh_phase(25, 0.0, cin, 42, ci)
    big = gear("tid_big", X_THIGH[0], X_THIGH[1], y, z, 42, TC_M1, helix=-TC_HX, bore=0.031,
               phase=ph_b)
    small = gear("tid_small", X_TLOW[0], X_TLOW[1], y, z, 30, TC_M2, helix=-TC_HX, bore=0.031)
    body = xlathe("tid_body", [(0.019, 1.1215), (0.032, 1.1215), (0.032, 1.2345),
                               (0.019, 1.2345)], y, z, closed=True, seg=40, mat=GEAR)
    lib.join("transfer_idler_gear", [body, big, small], asm=b)
    lib.cyl("transfer_idler_shaft", (X_STEP[0] + 0.001, y, z), (XT - 0.0005, y, z), 0.015, seg=24,
            edge=0.001, mat=BRG, asm=b)
    bearing("transfer_idler_bearing_front", 1.126, 1.154, y, z, 0.019, 0.015, roller=True, asm=b)
    bearing("transfer_idler_bearing_rear", 1.200, 1.228, y, z, 0.019, 0.015, roller=True, asm=b)
    xring("transfer_idler_thrust_washer_front", 1.1178, 1.1208, 0.030, 0.0153, y, z, mat="brass",
          asm=b)
    xring("transfer_idler_thrust_washer_rear", 1.2350, 1.2375, 0.030, 0.0153, y, z, mat="brass",
          asm=b)
    pl = lib.prism("tid_lock", lib.fillet2d([(y - 0.036, z + 0.008), (y + 0.010, z + 0.008),
                                             (y + 0.010, z - 0.008), (y - 0.036, z - 0.008)],
                                            0.004, 3), "YZ", XT, XT + 0.003, mat="zinc",
                   bevel=0.0006)
    pb = bolts("tid_lock_bolt", [(XT + 0.003, y - 0.027, z)], (1, 0, 0), r=0.005, h=0.0042)
    lib.join("transfer_idler_shaft_lock_plate", [pl, pb], asm=b)

    # output shaft -------------------------------------------------------------------------
    o = Asm("trn_tc_output", "Output shaft with high and low gears", GRP, parent=tc,
            out=(0, 0, -1), info={
                "Rear End": "always drives the rear axle",
                "Front End": "drives the front axle through a sliding clutch sleeve",
            })
    core = shaft("tos_core", [(1.082, 1.103, 0.0195), (1.103, 1.121, 0.0220),
                              (1.121, 1.129, 0.0290), (1.129, 1.218, 0.0235),
                              (1.218, 1.232, 0.0160), (1.232, 1.2515, 0.0200),
                              (1.2515, 1.3195, 0.0150), (1.3195, 1.3285, 0.0105)], YO, ZO, mat=ST)
    s1 = toothed("tos_spl_f", (1.083, YO, ZO), AX, 0.019, 26, 0.0192, 0.0211, r_in=0.0185,
                 square=True, mat=ST)
    s2 = toothed("tos_spl_h", (X_THUB - 0.009, YO, ZO), AX, 0.018, 32, 0.0237, 0.0256,
                 r_in=0.0228, square=True, mat=ST)
    s3 = toothed("tos_spl_r", (1.254, YO, ZO), AX, 0.064, 20, 0.0140, 0.0158, r_in=0.0135,
                 square=True, mat=ST)
    lib.join("transfer_output_shaft", [core, s1, s2, s3], asm=o)
    bearing("transfer_output_bearing_front", X_STEP[0] - 0.002, X_STEP[1] + 0.004, YO, ZO, 0.042,
            0.022, asm=o)
    bearing("transfer_output_bearing_rear", 1.232, 1.250, YO, ZO, 0.040, 0.020, asm=o)
    toothed("speedometer_drive_gear", (1.2195, YO, ZO), AX, 0.012, 6, 0.0168, 0.0200, r_in=0.016,
            helix=1.1, slices=6, mat="brass", asm=o)

    lo = Asm("trn_tc_low_gear", "Low range gear", GRP, parent=o, out=(-1, 0, 0),
             info={"Ratio": "1.96:1"})
    g = gear("tlow_g", X_TLOW[0], X_TLOW[1], YO, ZO, 35, TC_M2, helix=TC_HX, bore=0.0237,
             phase=mesh_phase(30, 0.0, ci, 35, co), hub_r=0.038)
    d = dog_teeth("tlow_dog", X_TLOW[1] - 0.001, X_TLOW[1] + 0.006, 0.040, 0.0237, YO, ZO)
    lib.join("transfer_low_gear", [g, d], asm=lo)
    hi = Asm("trn_tc_high_gear", "High range gear", GRP, parent=o, out=(1, 0, 0),
             info={"Ratio": "1.00:1"})
    g = gear("thigh_g", X_THIGH[0], X_THIGH[1], YO, ZO, 25, TC_M1, helix=TC_HX, bore=0.0237,
             phase=mesh_phase(42, ph_b, ci, 25, co))
    d = dog_teeth("thigh_dog", X_THIGH[0] - 0.006, X_THIGH[0] + 0.001, 0.040, 0.0237, YO, ZO)
    lib.join("transfer_high_gear", [g, d], asm=hi)

    rs = Asm("trn_tc_range_sleeve", "High/low clutch sleeve", GRP, parent=o, out=(0, 0, 1),
             info={"Positions": "high - neutral - low"})
    dog_teeth("transfer_range_hub", X_THUB - 0.008, X_THUB + 0.008, 0.040, 0.0256, YO, ZO, mat=ST,
              asm=rs)
    ro = 0.050
    xlathe("transfer_range_sleeve", [(0.0402, X_THUB - 0.008), (ro, X_THUB - 0.008),
                                     (ro, X_THUB - 0.0035), (ro - 0.004, X_THUB - 0.0035),
                                     (ro - 0.004, X_THUB + 0.0035), (ro, X_THUB + 0.0035),
                                     (ro, X_THUB + 0.008), (0.0402, X_THUB + 0.008)], YO, ZO,
           closed=True, seg=56, mat=GEAR, asm=rs)

    fs = Asm("trn_tc_front_sleeve", "Front-drive clutch sleeve", GRP, parent=o, out=(-1, 0, 0),
             info={"Purpose": "couples the front output shaft for four-wheel drive"})
    xf = 1.091
    xlathe("front_drive_clutch_sleeve", [(0.0212, xf - 0.009), (0.033, xf - 0.009),
                                         (0.033, xf - 0.003), (0.029, xf - 0.003),
                                         (0.029, xf + 0.003), (0.033, xf + 0.003),
                                         (0.033, xf + 0.009), (0.0212, xf + 0.009)], YO, ZO,
           closed=True, seg=48, mat=GEAR, asm=fs)

    # shift forks and rails ----------------------------------------------------------------
    sf = Asm("trn_tc_shift_forks", "Transfer shift forks and rails", GRP, parent=tc, out=(0, 0, 1))
    fork("transfer_range_fork", X_THUB, ro, R_RANGE, c=co, span=58, t=0.006, asm=sf)
    ry, rz = R_RANGE
    rail = lib.cyl("trr_rail", (1.074, ry, rz), (XT - 0.004, ry, rz), 0.0078, seg=18, edge=0.001,
                   mat=BRG)
    head = lib.prism("trr_head", lib.fillet2d([(1.054, rz - 0.011), (1.076, rz - 0.011),
                                               (1.076, rz + 0.024), (1.054, rz + 0.024)], 0.004, 3),
                     "XZ", ry - 0.0045, ry + 0.0085, holes=[lib.circle2d(1.0655, rz + 0.014,
                                                                         0.0037, 12)],
                     mat=ST, bevel=0.0008)
    lib.join("transfer_range_shift_rail", [rail, head], asm=sf)
    fork("front_drive_fork", xf, 0.033, R_FD, c=co, span=60, t=0.006, asm=sf, hub=0.011)
    fy, fz = R_FD
    rail = lib.cyl("tfd_rail", (1.030, fy, fz), (1.102, fy, fz), 0.0068, seg=16, edge=0.0008,
                   mat=BRG)
    blk = lib.cyl("tfd_block", (1.027, fy, fz), (1.037, fy, fz), 0.0075, seg=16, edge=0.001,
                  mat=ST)
    stud = lib.cyl("tfd_stud", (1.032, fy, fz + 0.006), (1.032, fy, fz + 0.016), 0.003, seg=8,
                   mat=ST)
    lib.join("front_drive_shift_rail", [rail, blk, stud], asm=sf)
    return ph_b


def _tc_front(tc):
    # housing -----------------------------------------------------------------------------
    a = Asm("trn_tc_front_housing", "Front output housing", GRP, parent=tc, out=(-1, 0, 0),
            info={"Contains": "front output shaft, its bearing and the front-drive clutch"})
    xs = X_STEP[0]
    snout = xring("tfh_snout", 1.018, 1.064, 0.038, 0.032, YO, ZO, seg=48, mat=ALU)
    collar = lib.prism("tfh_collar", circ(YO, ZO, 0.070, 56), "YZ", 1.062, 1.076,
                       holes=[circ(YO, ZO, 0.026, 36), circ(R_FD[0], R_FD[1], 0.0071, 14)],
                       mat=ALU, bevel=0.0015)
    shell = xring("tfh_shell", 1.074, xs, 0.070, 0.062, YO, ZO, seg=56, mat=ALU)
    fl = lib.prism("tfh_flange", sec(YO, ZO, 0.082, 4.0, 64), "YZ", xs - 0.010, xs,
                   holes=[circ(YO, ZO, 0.062, 56)], mat=ALU, bevel=0.0015)
    obs = [collar, snout, shell, fl]
    for i, an in enumerate((100, 190, 260, 330)):
        f = lib.prism(f"tfh_rib{i}", [(1.022, ZO + 0.036), (1.062, ZO + 0.036),
                                      (1.062, ZO + 0.066), (1.050, ZO + 0.047),
                                      (1.022, ZO + 0.042)], "XZ", YO - 0.003, YO + 0.003, mat=ALU,
                      bevel=0.001)
        obs.append(_rotx(f, an - 90, YO, ZO))
    lib.join("transfer_front_output_housing", obs, asm=a)
    bolts("transfer_front_housing_bolts",
          [(xs - 0.010, YO + sy * 0.058, ZO + sz * 0.058) for sy in (-1, 1) for sz in (-1, 1)],
          (-1, 0, 0), r=0.0055, h=0.005, asm=a)
    xring("transfer_front_oil_seal", 1.0215, 1.0295, 0.032, 0.0222, YO, ZO, mat="rubber", asm=a)

    # front output shaft + flange -----------------------------------------------------------
    o = Asm("trn_tc_front_output", "Front output shaft and flange", GRP, parent=tc,
            out=(-1, 0, 0))
    P = S.P_TRANSFER_OUT_F
    core = shaft("tfo_core", [(P[0] + 0.0012, 1.010, 0.0100), (1.010, 1.040, 0.0125),
                              (1.040, 1.056, 0.0150), (1.056, 1.0805, 0.0190)], YO, ZO, mat=ST)
    dg = dog_teeth("tfo_dog", 1.068, 1.0805, 0.0211, 0.0185, YO, ZO, mat=ST)
    sp = toothed("tfo_spl", (1.011, YO, ZO), AX, 0.027, 18, 0.0118, 0.0134, r_in=0.0115,
                 square=True, mat=ST)
    lib.join("transfer_front_output_shaft", [core, dg, sp], asm=o)
    xlathe("transfer_front_flange", [(0.0136, P[0] + 0.006), (0.022, P[0] + 0.006), (0.022, P[0]),
                                     (0.045, P[0]), (0.045, P[0] + 0.010), (0.029, P[0] + 0.010),
                                     (0.022, P[0] + 0.017), (0.022, 1.0385), (0.0136, 1.0385)],
           YO, ZO, closed=True, seg=48, mat=ST, asm=o)
    lib.ring("transfer_front_flange_nut", (P[0] + 0.0022, YO, ZO), (P[0] + 0.006, YO, ZO), 0.0135,
             0.0101, seg=6, mat="zinc", asm=o, smooth=None)
    bolts("transfer_front_flange_bolts", ring_pts(P[0] + 0.010, YO, ZO, 0.0365, 4, 0.785),
          (1, 0, 0), r=0.0062, h=0.0055, washer=False, asm=o)
    bearing("transfer_front_output_bearing", 1.040, 1.056, YO, ZO, 0.032, 0.015, asm=o)
    return a


def _speedo(tc):
    a = Asm("trn_tc_speedo", "Speedometer drive", GRP, parent=tc, out=(0, 1, 0),
            info={"Drive": "from a worm on the transfer output shaft"})
    x, z = 1.2255, 0.476
    pin = toothed("spd_pinion", (x, YO - 0.012, z), (0, 1, 0), 0.024, 9, 0.0040, 0.0058, mat=ST)
    sh = lib.cyl("spd_shaft", (x, YO + 0.012, z), (x, 0.232, z), 0.0030, seg=10, mat=ST)
    lib.join("speedometer_driven_gear", [pin, sh], asm=a)
    sl = lib.ring("spd_sleeve", (x, 0.196, z), (x, 0.226, z), 0.0090, 0.0034, seg=24, mat="brass")
    hx = lib.ring("spd_hex", (x, 0.2125, z), (x, 0.220, z), 0.0125, 0.0088, seg=6, mat="brass",
                  smooth=None)
    un = lib.ring("spd_union", (x, 0.226, z), (x, 0.238, z), 0.0068, 0.0034, seg=16, mat="brass")
    lib.join("speedometer_drive_sleeve", [sl, hx, un], asm=a)
    return a


def _brake(tc):
    a = Asm("trn_brake", "Parking brake", GRP, parent=tc, out=(1, 0, 0), info={
        "Type": "drum, on the rear output of the transfer case",
        "Operation": "mechanical, by cable from the handbrake",
    })
    x1 = XT
    P = S.P_TRANSFER_OUT_R
    # bearing retainer between the case and the backing plate
    xlathe("transfer_rear_bearing_retainer", [(0.027, x1), (0.058, x1), (0.058, x1 + 0.008),
                                              (0.027, x1 + 0.008)], YO, ZO, closed=True, seg=48,
           mat=IRON, asm=a)
    xring("transfer_rear_oil_seal", x1 + 0.001, x1 + 0.007, 0.027, 0.0222, YO, ZO, mat="rubber",
          asm=a)
    yc = YO + 0.090                    # operating cam shaft, outboard of the case wall
    xp = x1 + 0.008
    lib.prism("brake_backing_plate", circ(YO, ZO, 0.1005, 72), "YZ", xp, xp + 0.0035,
              holes=[circ(YO, ZO, 0.030, 36), circ(yc, ZO, 0.0052, 12)], mat=STD, asm=a,
              bevel=0.0008)
    bolts("brake_backing_plate_bolts", ring_pts(xp + 0.0035, YO, ZO, 0.047, 4, 0.785), (1, 0, 0),
          r=0.0055, h=0.0045, asm=a)
    xa, xb = 1.270, 1.312
    xm = (xa + xb) / 2
    sh = Asm("trn_brake_shoes", "Brake shoes", GRP, parent=a, out=(1, 0, 0), info={"Quantity": "2"})
    for nm, a0, a1 in (("upper", 12, 168), ("lower", 192, 348)):
        rim = lib.prism(f"shoe_rim_{nm}", lib.arc2d(YO, ZO, 0.0895, a0, a1, 28)
                        + lib.arc2d(YO, ZO, 0.0868, a1, a0, 28), "YZ", xa, xb, mat=STD,
                        bevel=0.0006)
        lin = lib.prism(f"shoe_lining_{nm}", lib.arc2d(YO, ZO, 0.0934, a0 + 6, a1 - 6, 28)
                        + lib.arc2d(YO, ZO, 0.0893, a1 - 6, a0 + 6, 28), "YZ", xa + 0.002,
                        xb - 0.002, mat="trn_lining", bevel=0.0006)
        web = lib.prism(f"shoe_web_{nm}", lib.arc2d(YO, ZO, 0.0872, a0 - 3, a1 + 3, 28)
                        + lib.arc2d(YO, ZO, 0.064, a1 + 3, a0 - 3, 28), "YZ", xm - 0.002,
                        xm + 0.002, mat=STD, bevel=0.0006)
        lib.join(f"brake_shoe_{nm}", [rim, lin, web], asm=sh)
    for i, dy in enumerate((0.056, -0.056)):
        lib.spring(f"brake_shoe_spring_{i}", (xm + 0.007, YO + dy, ZO - 0.040), 0.0042, 0.0011,
                   0.080, turns=15, seg=6, per_turn=12, axis=(0, 0, 1), mat=ST, asm=sh)
    ex = lib.box("bex_body", xp + 0.0035, 1.300, YO + 0.070, YO + 0.0925, ZO - 0.012, ZO + 0.012,
                 mat=STD, bevel=0.002)
    # wedge expander: a plunger through the backing plate spreads the shoes when it is pushed in
    es = lib.cyl("bex_plunger", (x1 - 0.0055, yc, ZO), (xp + 0.004, yc, ZO), 0.0045, seg=12, mat=ST)
    eb = lib.cyl("bex_button", (x1 - 0.008, yc, ZO), (x1 - 0.0055, yc, ZO), 0.0070, seg=16, mat=ST)
    lib.join("brake_expander", [ex, es, eb], asm=a)
    # operating lever beside the case: it rocks on a stud in the case wall. The cable
    # (interior.py) comes from the front through the abutment plate and pulls the top of the
    # lever forward, the toe pushes the plunger of the expander in.
    ey, ez = yc + 0.008, ZO + 0.070                  # line of the cable (Y, Z)
    yl0, yl1 = yc + 0.0045, yc + 0.0085              # the lever plate
    ym = (yl0 + yl1) / 2
    xe, xv, zv = x1 - 0.0035, x1 - 0.0075, ZO + 0.033  # clevis pin; pivot stud
    lv = lib.prism("blv_arm", lib.fillet2d([
        (x1 - 0.0080, ZO - 0.007), (x1 - 0.0080, ZO + 0.010), (xv + 0.0062, zv),
        (xe + 0.0060, ez), (xe + 0.0060, ez + 0.0065), (xe - 0.0060, ez + 0.0065),
        (xe - 0.0060, ez), (xv - 0.0062, zv), (x1 - 0.0150, ZO + 0.010),
        (x1 - 0.0150, ZO - 0.007)], 0.003, 3), "XZ", yl0, yl1,
        holes=[lib.circle2d(xe, ez, 0.0032, 12), lib.circle2d(xv, zv, 0.0034, 12)],
        mat="zinc", bevel=0.0006)
    lib.join("brake_operating_lever", [lv], asm=a)
    pv = [lib.cyl("blp_shoulder", (xv, 0.2122, zv), (xv, yl0 - 0.0003, zv), 0.0060, seg=14, mat=ST),
          lib.cyl("blp_pin", (xv, yl0 - 0.0003, zv), (xv, yl1 + 0.0045, zv), 0.0032, seg=12, mat=ST),
          lib.ring("blp_clip", (xv, yl1 + 0.0004, zv), (xv, yl1 + 0.0030, zv), 0.0058, 0.0032,
                   seg=6, mat="zinc", smooth=None)]
    lib.join("brake_lever_pivot", pv, asm=a)
    # clevis on the end of the cable: its front face (X = XT - 0.0135) is where the wire ends
    xc0 = x1 - 0.0135
    cp = lib.cyl("bcl_pin", (xe, yl0 - 0.0040, ez), (xe, yl1 + 0.0040, ez), 0.0030, seg=10, mat=ST)
    cv = [lib.box(f"bcl_cheek{i}", xc0, xe + 0.0055, y, y + 0.0018, ez - 0.006, ez + 0.006,
                  mat="zinc", bevel=0.0008) for i, y in enumerate((yl0 - 0.0025, yl1 + 0.0007))]
    cb = lib.box("bcl_bridge", xc0, xc0 + 0.002, yl0 - 0.0025, yl1 + 0.0025, ez - 0.006, ez + 0.006,
                 mat="zinc", bevel=0.0006)
    lib.join("brake_cable_clevis", [cp] + cv + [cb], asm=a)
    # abutment for the outer cable on the side of the case
    xa_b = 1.150
    br = lib.prism("bab_plate", lib.fillet2d([(0.212, ez - 0.020), (ey + 0.012, ez - 0.020),
                                              (ey + 0.012, ez + 0.012), (0.212, ez + 0.012)],
                                             0.004, 3), "YZ", xa_b, xa_b + 0.004,
                   holes=[circ(ey, ez, 0.0045, 14)], mat=STD, bevel=0.0008)
    ft = lib.box("bab_foot", xa_b, xa_b + 0.030, 0.212, 0.2155, ez - 0.020, ez + 0.006,
                 mat=STD, bevel=0.0008)
    bb = bolts("bab_bolts", [(xa_b + 0.018, 0.2155, ez - 0.007)], (0, 1, 0), r=0.005, h=0.004)
    lib.join("handbrake_cable_abutment", [br, ft, bb], asm=a)
    ad = lib.box("bad_body", xp + 0.0035, 1.300, YO - 0.0865, YO - 0.070, ZO - 0.011, ZO + 0.011,
                 mat=STD, bevel=0.002)
    ab = lib.cyl("bad_bolt", (xp - 0.006, YO - 0.079, ZO), (xp + 0.004, YO - 0.079, ZO), 0.0048,
                 seg=4, mat="zinc", smooth=None)
    lib.join("brake_adjuster", [ad, ab], asm=a)

    dr = Asm("trn_brake_drum", "Brake drum and output flange", GRP, parent=a, out=(1, 0, 0),
             info={"Mounting": "on the rear output flange, the propeller shaft bolts to its face"})
    xe = P[0]
    xf = xe - 0.010
    xlathe("brake_drum", [(0.094, 1.2635), (0.1005, 1.2635), (0.102, 1.266), (0.102, 1.272),
                          (0.0995, 1.274), (0.0995, xe - 0.012), (0.102, xe - 0.010),
                          (0.102, xe - 0.003), (0.099, xe), (0.030, xe), (0.030, xf),
                          (0.094, xf)], YO, ZO, closed=True, seg=72, mat="cast_iron", asm=dr)
    xlathe("transfer_rear_flange", [(0.0158, x1 + 0.0025), (0.022, x1 + 0.0025),
                                    (0.022, xf - 0.017), (0.029, xf - 0.010), (0.047, xf - 0.010),
                                    (0.047, xf), (0.0158, xf)], YO, ZO, closed=True, seg=48,
           mat=ST, asm=dr)
    lib.ring("transfer_rear_flange_nut", (xf + 0.0003, YO, ZO), (xf + 0.0075, YO, ZO), 0.0135,
             0.0106, seg=6, mat="zinc", asm=dr, smooth=None)
    bolts("transfer_rear_flange_bolts", ring_pts(xf - 0.010, YO, ZO, 0.0365, 4, 0.785),
          (-1, 0, 0), r=0.0062, h=0.0055, washer=False, asm=dr)
    lib.bolt_circle("brake_drum_screws", (xe - 0.0006, YO, ZO), AX, 0.060, 2, 0.005, 0.002,
                    hexagon=False, mat="zinc", asm=dr)
    return a


def _transfer_lever(tc):
    px, py, pz = S.P_TRANSFER_LEVER
    a = Asm("trn_transfer_lever", "Transfer lever", GRP, parent=tc, out=(0, 0, 1), info={
        "Selects": "two- or four-wheel drive, high or low range",
        "Position": "on the floor, to the right of the gear lever",
    })
    yb = 0.072                         # right-hand wall of the case neck
    pl = lib.prism("tlb_plate", lib.fillet2d([(px - 0.026, pz - 0.046), (px + 0.026, pz - 0.046),
                                              (px + 0.014, pz + 0.014), (px - 0.014, pz + 0.014)],
                                             0.006, 4), "XZ", yb, yb + 0.0045,
                   holes=[lib.circle2d(px, pz, 0.0048, 12)], mat=STD, bevel=0.0008)
    bs = lib.ring("tlb_boss", (px, yb + 0.0045, pz), (px, yb + 0.0105, pz), 0.011, 0.0048, seg=20,
                  mat=STD)
    lib.join("transfer_lever_bracket", [pl, bs], asm=a)
    bolts("transfer_lever_bracket_bolts", [(px - 0.016, yb + 0.0045, pz - 0.034),
                                           (px + 0.016, yb + 0.0045, pz - 0.034)], (0, 1, 0),
          r=0.005, h=0.0045, asm=a)
    pv = lib.cyl("tlp_pin", (px, yb + 0.001, pz), (px, yb + 0.034, pz), 0.0046, seg=12, mat="zinc")
    pn = lib.ring("tlp_nut", (px, yb + 0.027, pz), (px, yb + 0.033, pz), 0.008, 0.0045, seg=6,
                  mat="zinc", smooth=None)
    lib.join("transfer_lever_pivot_bolt", [pv, pn], asm=a)
    # lever: hub on the pivot, rod up to the knob, flat arm down to the two shift rails
    y0, y1 = yb + 0.012, yb + 0.026
    ym = (y0 + y1) / 2
    hub = lib.ring("tl_hub", (px, y0, pz), (px, y1, pz), 0.012, 0.0048, seg=24, mat=STD)
    end = Vector((1.014, 0.112, 0.964))
    d = (end - Vector((1.022, 0.094, 0.900))).normalized()
    rod = lib.tube("tl_rod", [(px, ym, pz + 0.010), (1.048, ym - 0.002, 0.800),
                              (1.022, 0.094, 0.900), tuple(end)], 0.0065, seg=12, fillet=0.04,
                   mat=STD)
    ry, rz = R_RANGE
    low = bar_eye("tl_low", (px + 0.0005, pz - 0.0135), (1.0655, rz + 0.014), 0.0075, ym - 0.0035,
                  ym + 0.0035, hole=0.0037, mat=STD)
    lib.join("transfer_lever_arm", [rod, hub, low], asm=a)
    lib.lathe("transfer_lever_knob", [(0.0067, -0.012), (0.0095, -0.012), (0.011, -0.004),
                                      (0.017, 0.004), (0.0205, 0.014), (0.0195, 0.024),
                                      (0.013, 0.031), (0, 0.033), (0, 0.004), (0.0067, 0.004)],
              origin=tuple(end), axis=tuple(d), seg=28, closed=True, mat="plastic_black", asm=a)
    # pin into the head of the high/low rail, link down to the front-drive rail
    lib.cyl("transfer_lever_pin", (1.0655, ym - 0.0055, rz + 0.014), (1.0655, ry + 0.0085, rz + 0.014),
            0.0035, seg=10, mat=ST, asm=a)
    fy, fz = R_FD
    zs = pz - 0.062
    xs_ = px + (1.0655 - px) * (pz - zs) / (pz - rz - 0.014)
    p0 = (xs_, ym + 0.0125, zs)
    p1 = (1.032, fy, fz + 0.018)
    st = lib.cyl("tll_stud", (xs_, ym + 0.003, zs), p0, 0.003, seg=8, mat="zinc")
    lk = lib.tube("tll_rod", [p0, p1], 0.0035, seg=10, mat="zinc")
    e0 = lib.sphere("tll_e0", p0, 0.0062, seg=12, rings=6, mat="zinc")
    e1 = lib.sphere("tll_e1", p1, 0.0062, seg=12, rings=6, mat="zinc")
    lib.join("front_drive_link_rod", [lk, e0, e1, st], asm=a)
    return a


# ======================================================================================
# propeller shafts
# ======================================================================================
UJ = 0.042          # flange face -> universal-joint centre
TUBE_R = 0.0255
CUP_R = 0.0132


def _yoke(name, C, zdir, xdir, kind, asm, mat="paint_chassis"):
    """U-joint yoke. Local Z points from the joint centre towards the yoke's own shaft/flange,
    the two ears (bored for the bearing cups) sit on the local X axis."""
    M = _frame(C, zdir, xdir)
    hw = 0.0165
    pr = [(hw, 0.026), (-hw, 0.026)] + lib.arc2d(0, 0, hw, 180, 360, 12)
    obs = []
    for s in (-1, 1):
        obs.append(lib.prism(f"{name}_ear{s}", pr, "YZ", s * 0.0275, s * 0.0395,
                             holes=[lib.circle2d(0, 0, CUP_R + 0.0002, 20)], mat=mat,
                             bevel=0.0015))
    obs.append(lib.box(name + "_bridge", -0.0395, 0.0395, -hw, hw, 0.021, 0.032, mat=mat,
                       bevel=0.003))
    if kind == "flange_sq":         # companion of the axle pinion flange: square, 4 holes
        obs.append(lib.lathe(name + "_neck", [(0, 0.028), (0.025, 0.028), (0.029, UJ - 0.009),
                                              (0.029, UJ - 0.004), (0, UJ - 0.004)],
                             axis=(0, 0, 1), seg=44, mat=mat))
        obs.append(lib.prism(name + "_fl", lib.rect2d(-0.045, 0.045, -0.045, 0.045, r=0.017),
                             "XY", UJ - 0.008, UJ, mat=mat, bevel=0.0008,
                             holes=[lib.circle2d(0, 0, 0.018, 28)]
                             + [lib.circle2d(sa * 0.031, sb * 0.031, 0.0052, 12)
                                for sa in (-1, 1) for sb in (-1, 1)]))
    elif kind == "flange":
        obs.append(lib.lathe(name + "_fl", [(0, 0.028), (0.025, 0.028), (0.029, UJ - 0.009),
                                            (0.047, UJ - 0.008), (0.047, UJ), (0.018, UJ),
                                            (0.018, UJ - 0.004), (0, UJ - 0.004)], axis=(0, 0, 1),
                             seg=44, mat=mat))
    elif kind == "weld":
        obs.append(lib.lathe(name + "_neck", [(0, 0.028), (0.0285, 0.028), (0.0285, 0.044),
                                              (TUBE_R + 0.001, 0.050), (TUBE_R + 0.001, 0.058),
                                              (0, 0.058)], axis=(0, 0, 1), seg=40, mat=mat))
    else:  # slip yoke: long sleeve with an internal spline
        obs.append(lib.lathe(name + "_sleeve", [(0, 0.028), (0.0265, 0.028), (0.0265, 0.042),
                                                (0.0215, 0.048), (0.0215, 0.108), (0.0225, 0.108),
                                                (0.0225, 0.120), (0.0172, 0.120), (0.0172, 0.062),
                                                (0, 0.062)], axis=(0, 0, 1), seg=40, mat=mat))
    for o in obs:
        _tf(o, M)
    return lib.join(name, obs, asm=asm)


def _ujoint(key, sfx, ru, C, a1, a2, parent):
    """Spider with its four bearing cups and circlips, as separate parts."""
    ua = Asm(f"{key}_uj_{sfx}", f"Universal joint, {ru}", GRP, parent=parent, out=(0, -1, 0),
             info={"Bearings": "4 needle-roller cups, held by circlips"})
    C = Vector(C)
    axes = (Vector(a1).normalized(), Vector(a2).normalized())
    obs = [lib.sphere(f"{key}_sp_c_{sfx}", tuple(C), 0.0150, seg=16, rings=8, mat=ST)]
    for i, ax in enumerate(axes):
        obs.append(lib.cyl(f"{key}_sp_arm{i}_{sfx}", tuple(C - ax * 0.0262), tuple(C + ax * 0.0262),
                           0.0092, seg=16, mat=ST))
    lib.join(f"{key}_spider_{sfx}", obs, asm=ua)
    clips = []
    k = 0
    for ax in axes:
        for s in (-1, 1):
            k += 1
            lib.cyl(f"{key}_bearing_cup_{sfx}{k}", tuple(C + ax * s * 0.0264),
                    tuple(C + ax * s * 0.0395), CUP_R, seg=20, edge=0.0008, mat=BRG, asm=ua)
            clips.append(lib.ring(f"{key}_clip_{sfx}{k}", tuple(C + ax * s * 0.0397),
                                  tuple(C + ax * s * 0.0409), 0.0150, 0.0098, seg=20, mat=STD))
    lib.join(f"{key}_circlips_{sfx}", clips, asm=ua)
    return ua


def _propshaft(key, label, P0, n0, P1, n1, info):
    """P0/P1: flange faces (transfer case / axle pinion); n0/n1: unit vectors from each flange
    face towards the shaft. The sliding joint is at the transfer end."""
    top = Asm(key, label, GRP, out=(0, 0, -1), info=info)
    P0, P1, n0, n1 = Vector(P0), Vector(P1), Vector(n0), Vector(n1)
    A, B = P0 + n0 * UJ, P1 + n1 * UJ
    side, up = Vector((0, 1, 0)), Vector((0, 0, 1))
    v = (B - A).normalized()
    L = (B - A).length
    w = v.cross(side).normalized()
    for E, n, sfx, ru, kind, rb in ((A, n0, "tc", "transfer end", "flange", 0.0365),
                                    (B, n1, "ax", "axle end", "flange_sq", 0.031 * math.sqrt(2))):
        fa = Asm(f"{key}_flange_{sfx}", f"Flange yoke, {ru}", GRP, parent=top, out=tuple(-n))
        _yoke(f"{key}_flange_yoke_{sfx}", E, -n, up, kind, fa)
        fp = _frame(E - n * UJ, -n, up)
        pts = [fp @ Vector((rb * math.cos(math.radians(45 + 90 * k)),
                            rb * math.sin(math.radians(45 + 90 * k)), -0.008))
               for k in range(4)]
        bolts(f"{key}_flange_nuts_{sfx}", pts, tuple(n), r=0.0072, h=0.0065, washer=False, asm=fa)
        _ujoint(key, sfx, ru, E, side, (up - n * up.dot(n)).normalized(), top)
    # sliding joint
    sj = Asm(f"{key}_slip", "Sliding yoke", GRP, parent=top, out=tuple(-v),
             info={"Purpose": "lets the shaft change length as the axle moves"})
    _yoke(f"{key}_slip_yoke", A, v, side, "slip", sj)
    nb = lib.cyl(f"{key}_gn_b", tuple(A + side * 0.021 + v * 0.072),
                 tuple(A + side * 0.0245 + v * 0.072), 0.0036, seg=6, mat="zinc", smooth=None)
    nn = lib.cyl(f"{key}_gn_n", tuple(A + side * 0.0245 + v * 0.072),
                 tuple(A + side * 0.0285 + v * 0.072), 0.0022, seg=8, mat="zinc")
    lib.join(f"{key}_grease_nipple", [nb, nn], asm=sj)
    lib.lathe(f"{key}_dust_cap", [(0.0174, 0.1275), (0.0268, 0.1275), (0.0268, 0.110),
                                  (0.0229, 0.110), (0.0229, 0.1205), (0.0174, 0.1205)],
              origin=tuple(A), axis=tuple(v), seg=40, closed=True, mat="zinc", asm=sj)
    # shaft: splined stub + tube + weld yoke
    tube = lib.lathe(f"{key}_tube_body", [(0, 0.064), (0.0150, 0.064), (0.0150, 0.170),
                                          (0.0200, 0.174), (0.0235, 0.180), (TUBE_R, 0.186),
                                          (TUBE_R, L - 0.058), (0, L - 0.058)], origin=tuple(A),
                     axis=tuple(v), seg=40, mat="paint_chassis")
    spl = toothed(f"{key}_tube_spl", tuple(A + v * 0.066), tuple(v), 0.092, 16, 0.0148, 0.0170,
                  r_in=0.0140, square=True, mat=ST)
    wy = _yoke(f"{key}_weld_yoke", B, -v, side, "weld", None)
    bal = lib.box(f"{key}_balance", 0.0, 0.03, -0.008, 0.008, TUBE_R - 0.0005, TUBE_R + 0.002,
                  mat="paint_chassis", bevel=0.0005)
    _tf(bal, _frame(A + v * (L * 0.55), w, v))
    lib.join(f"{key}_tube", [tube, spl, wy, bal], asm=top)
    return top


# ======================================================================================
def build():
    gb = Asm("trn_gearbox", "H42 four-speed gearbox", GRP, out=(0, 0, -1), info={
        "Type": "manual, 4 forward speeds and reverse",
        "Synchromesh": "on all forward gears",
        "1st Gear": "3.555:1",
        "Gear Change": "floor lever",
    })
    ci = _rev_idler_axis()
    _bellhousing(gb)
    _clutch(gb)
    _gearcase(gb, ci)
    _mainshaft(gb)
    _countershaft(gb, ci)
    _top_cover(gb, ci)
    _gear_lever(gb)

    tc = Asm("trn_transfer", "Transfer case", GRP, out=(0, 0, 1), info={   # up: a cross-member runs under it
        "Type": "two-speed, part-time four-wheel drive",
        "High Range": "1.00:1",
        "Low Range": "1.96:1",
        "Parking Brake": "drum on the rear output",
    })
    # idler axis from the pitch circles: same centre distance to the input and to the output
    pa, pb = circ_x((0.0, ZC), TC_A, (YO, ZO), TC_A)
    ti = pa if pa[1] < pb[1] else pb
    _tc_case(tc, ti)
    _tc_gears(tc, ti)
    _tc_front(tc)
    _speedo(tc)
    _brake(tc)
    _transfer_lever(tc)

    info = {"Joints": "two universal joints", "Sliding Joint": "splined, with a grease nipple"}
    # the pinion flanges (axles.py) are square to the line from the axle centre to P_PINION_*
    nf = Vector(S.P_PINION_F) - Vector((S.X_FRONT_AXLE, S.Y_DIFF, S.Z_AXLE))
    nr = Vector(S.P_PINION_R) - Vector((S.X_REAR_AXLE, S.Y_DIFF, S.Z_AXLE))
    _propshaft("trn_propshaft_F", "Front propeller shaft", S.P_TRANSFER_OUT_F, (-1, 0, 0),
               S.P_PINION_F, nf.normalized(), dict(info))
    _propshaft("trn_propshaft_R", "Rear propeller shaft", S.P_TRANSFER_OUT_R, (1, 0, 0),
               S.P_PINION_R, nr.normalized(), dict(info))
