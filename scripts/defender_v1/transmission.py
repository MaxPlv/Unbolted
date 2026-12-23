"""Transmission of the Defender 90 300Tdi: bell housing + clutch release, R380 five-speed
gearbox, LT230 transfer box, transmission brake, levers, mounts and both propshafts.

IPC p.173-188 (R380), 190-204 (LT230), 206-207 (propshafts), 441 (mountings).

Layout (world, metres):
    gearbox main axis   : X, at Y = 0, Z = S.Z_CRANK (0.69)
    layshaft            : 77 mm below the main axis
    LT230 output axis   : X, at Y = S.Y_DIFF (0.14), Z = 0.54
    LT230 intermediate  : solved from the gear pitch radii (between input and output)
Casings are real shells (open ends closed by the neighbouring casting), so the
gear trains sit inside them as separate objects.
"""
import math
import bmesh
from mathutils import Vector, Matrix

from . import lib, mats, spec as S
from .lib import Asm

mats.PALETTE.setdefault("steel_gear", dict(color=(0.47, 0.46, 0.44), metallic=1.0, roughness=0.27))
mats.PALETTE.setdefault("brake_lining", dict(color=(0.10, 0.085, 0.07), roughness=0.92,
                                             bump=(0.3, 500)))

GRP = "powertrain"
ALU, ST, STD, BRG, GEAR = "alu_cast", "steel", "steel_dark", "steel_brushed", "steel_gear"
AX = (1.0, 0.0, 0.0)

ZC = S.Z_CRANK                 # main (input) axis height
ZL = ZC - 0.077                # layshaft axis height
YO, ZO = S.Y_DIFF, S.P_TRANSFER_OUT_F[2]   # transfer-box output axis

# R380 gear-train stations along X ------------------------------------------------
X_IN = (0.627, 0.651)          # input (4th / constant-mesh) gear
XS34 = 0.6755                  # 3rd/4th synchro centre
X_3 = (0.700, 0.725)
X_2 = (0.731, 0.757)
XS12 = 0.7815
X_1 = (0.806, 0.834)
X_CP = (0.846, 0.870)          # centre plate
X_R = (0.878, 0.900)
XS5R = 0.9245
X_5 = (0.949, 0.971)
X_EW = (1.018, 1.030)          # rear wall of the wide part of the extension case
M_C = 0.154 / 57               # transverse module, constant-mesh pair (22 + 35 teeth)
M_G = 0.154 / 58               # speed-gear pairs (teeth always add up to 58)
M_R = 0.0027                   # reverse train
HX = 0.42                      # helix angle, rad

# casing outlines (y, z), sharp corners; filleted by prof()
P_MAIN = [(-0.082, 0.805), (0.082, 0.805), (0.100, 0.782), (0.100, 0.640),
          (0.074, 0.538), (-0.074, 0.538), (-0.100, 0.640), (-0.100, 0.782)]
P_TC = [(-0.075, 0.772), (0.100, 0.772), (0.240, 0.650), (0.240, 0.470),
        (0.205, 0.436), (0.060, 0.436), (-0.050, 0.520), (-0.075, 0.600)]

# LT230 stations ---------------------------------------------------------------------
X_TC = (1.165, 1.360)          # main casing (front wall .. rear wall)
XD = 1.205                     # centre of the differential
X_LOW = (1.254, 1.282)
X_HUB = (1.284, 1.310)
X_HIGH = (1.312, 1.338)
X_TIN = (1.288, 1.310)         # input gear
TC_M1 = 0.112 / 36             # input 27 / intermediate 36 / high 38
TC_M2 = 0.2304 / 56            # intermediate 16 / low 40
TC_HX = 0.35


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


def along(poly, n, start=0.0):
    """n evenly spaced points on a closed 2D polyline."""
    P = [Vector(p[:2]) for p in poly]
    segs = [(P[i], P[(i + 1) % len(P)]) for i in range(len(P))]
    lens = [(b - a).length for a, b in segs]
    tot = sum(lens)
    out = []
    for k in range(n):
        d = ((k + start) / n * tot) % tot
        for (a, b), ln in zip(segs, lens):
            if d <= ln:
                out.append(tuple(a + (b - a) * (d / ln if ln else 0)))
                break
            d -= ln
    return out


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


def shell_loft(name, stations, wall=0.008, **kw):
    """Hollow loft along X, open at both ends. stations = [(x, [(y, z), ...]), ...]."""
    outer, inner = [], []
    for x, s in stations:
        cy = sum(p[0] for p in s) / len(s)
        cz = sum(p[1] for p in s) / len(s)
        rm = sum(math.hypot(p[0] - cy, p[1] - cz) for p in s) / len(s)
        k = max(0.2, 1.0 - wall / rm)
        outer.append([(x, y, z) for y, z in s])
        inner.append([(x, cy + (y - cy) * k, cz + (z - cz) * k) for y, z in s])
    return lib.loft(name, outer + inner[::-1] + [outer[0]], cap=False, **kw)


def xlathe(name, pr, y=0.0, z=ZC, seg=48, **kw):
    """Lathe about an X axis; profile = (radius, world X)."""
    return lib.lathe(name, pr, origin=(0, y, z), axis=AX, seg=seg, **kw)


def xring(name, xa, xb, ro, ri, y=0.0, z=ZC, seg=40, **kw):
    return lib.ring(name, (min(xa, xb), y, z), (max(xa, xb), y, z), ro, ri, seg=seg, **kw)


def xcyl(name, xa, xb, r, y=0.0, z=ZC, **kw):
    return lib.cyl(name, (xa, y, z), (xb, y, z), r, **kw)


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


# ======================================================================================
# gears, splines, bearings
# ======================================================================================
def toothed(name, origin, axis, w, zt, rr, ra, r_in=0.0, rp=None, helix=0.0, phase=0.0,
            taper=1.0, square=False, slices=None, **kw):
    """Toothed ring (gear rim, spline, dog teeth) along `axis` from `origin`, width w.

    zt teeth, root radius rr, tip radius ra, bore r_in (0 = solid). helix in radians,
    phase in tooth pitches, taper = radius scale at the far end (bevel gears).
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
                r_in=r_hub - 0.0075, square=True, mat="brass", asm=a)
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


def fork(name, xc, r_s, rail, c=(0.0, ZC), span=75, t=0.007, asm=None):
    """Selector fork: arc riding in a sleeve groove (radius r_s) hung from a rail at `rail`."""
    cy, cz = c
    d = Vector((rail[0] - cy, rail[1] - cz))
    dist = d.length
    d.normalize()
    am = math.degrees(math.atan2(d.y, d.x))
    ro, ri = r_s + 0.006, r_s - 0.0035
    arc = lib.arc2d(cy, cz, ro, am - span, am + span, 22) + lib.arc2d(cy, cz, ri, am + span,
                                                                    am - span, 22)
    band = lib.prism(name + "_band", arc, "YZ", xc - t / 2, xc + t / 2, mat=ST, bevel=0.001)
    tv = Vector((-d.y, d.x))
    b = Vector((cy, cz)) + d * (ro - 0.004)
    rp_ = Vector(rail)
    neck = lib.prism(name + "_neck", [tuple(b - tv * 0.017), tuple(b + tv * 0.017),
                                      tuple(rp_ + tv * 0.011), tuple(rp_ - tv * 0.011)],
                     "YZ", xc - t / 2, xc + t / 2, mat=ST, bevel=0.001)
    hub = xring(name + "_hub", xc - 0.013, xc + 0.013, 0.0135, 0.0078, rail[0], rail[1], seg=24,
                mat=ST)
    return lib.join(name, [band, neck, hub], asm=asm)


# ======================================================================================
# bell housing + clutch release (IPC p.174, 179)
# ======================================================================================
def _bellhousing(gb):
    a = Asm("trn_bellhousing", "Bell housing", GRP, parent=gb, out=(-1, 0, 0), info={
        "Material": "aluminium alloy",
        "Purpose": "encloses flywheel and clutch, joins gearbox to engine",
    })
    x0, x1 = S.X_ENGINE_REAR, S.X_BELLHOUSING_REAR
    pr = [(0.166, x0), (0.166, x0 + 0.011), (0.164, x0 + 0.020), (0.160, 0.558), (0.146, 0.578),
          (0.118, 0.591), (0.052, 0.591), (0.052, x1), (0.126, x1), (0.126, 0.594),
          (0.153, 0.581), (0.167, 0.558), (0.171, x0 + 0.022), (0.174, x0 + 0.012),
          (0.190, x0 + 0.012), (0.190, x0)]
    obs = [xlathe("bh_bell", pr, closed=True, seg=72, mat=ALU)]
    obs.append(lib.prism("bh_rear_flange", prof(P_MAIN, 0.006), "YZ", 0.592, x1,
                         holes=[circ(0, ZC, 0.052, 40)], mat=ALU, bevel=0.0015))
    # radial stiffening ribs
    fin = [(0.432, 0.170), (0.432, 0.190), (0.447, 0.190), (0.468, 0.181), (0.556, 0.177),
           (0.584, 0.1615), (0.5985, 0.134), (0.5985, 0.120), (0.580, 0.150), (0.556, 0.163)]
    for k in range(16):
        th = 11.25 + 22.5 * k
        f = lib.prism(f"bh_rib{k}", [(x, ZC + r) for x, r in fin], "XZ", -0.003, 0.003,
                      mat=ALU, bevel=0.001)
        obs.append(_rotx(f, th - 90))
    # bolt bosses on the engine flange
    nb = 10
    for k in range(nb):
        an = math.radians(18 + 36 * k)
        y, z = 0.179 * math.cos(an), ZC + 0.179 * math.sin(an)
        obs.append(lib.cyl(f"bh_boss{k}", (x0 + 0.010, y, z), (x0 + 0.026, y, z), 0.0105, seg=16,
                           mat=ALU))
    # slave cylinder boss and wading-plug boss
    obs.append(lib.ring("bh_slave_boss", (0.583, 0.130, ZC), (0.606, 0.130, ZC), 0.024, 0.008,
                        seg=28, mat=ALU))
    obs.append(lib.cyl("bh_plug_boss", (0.530, 0, ZC - 0.168), (0.530, 0, ZC - 0.178), 0.014,
                       seg=20, mat=ALU))
    lib.join("bell_housing", obs, asm=a)
    bolts("bell_housing_bolts", ring_pts(x0 + 0.026, 0, ZC, 0.179, nb, math.radians(18)),
          (1, 0, 0), r=0.0075, h=0.007, asm=a)
    lib.cyl("bell_housing_wading_plug", (0.530, 0, ZC - 0.178), (0.530, 0, ZC - 0.184), 0.008,
            seg=6, mat="brass", asm=a, smooth=None)
    return a


def _clutch_release(gb):
    a = Asm("trn_clutch_release", "Clutch release mechanism", GRP, parent=gb, out=(-1, 0, 0),
            info={"Operation": "hydraulic", "Type": "fork with release bearing"})
    # release bearing with its carrier
    rb = Asm("trn_release_bearing", "Release bearing", GRP, parent=a, out=(-1, 0, 0))
    b = bearing("rel_brg", 0.560, 0.573, 0, ZC, 0.034, 0.0235)
    car = xlathe("rel_carrier", [(0.0208, 0.5615), (0.0235, 0.5615), (0.0235, 0.5725),
                                 (0.039, 0.5725), (0.039, 0.5755), (0.0208, 0.5755)],
                 closed=True, seg=40, mat=STD)
    lib.join("release_bearing", [b, car], asm=rb)
    # release lever (pressed steel) pivoting on a ball post on the left
    fk = Asm("trn_release_fork", "Clutch release fork", GRP, parent=a, out=(-1, 0, 0))
    out = lib.fillet2d([(-0.090, ZC - 0.013), (-0.040, ZC - 0.036), (0.040, ZC - 0.036),
                        (0.140, ZC - 0.012), (0.140, ZC + 0.012), (0.040, ZC + 0.036),
                        (-0.040, ZC + 0.036), (-0.090, ZC + 0.013)], 0.009, 5)
    lever = lib.prism("rel_lever", out, "YZ", 0.5765, 0.5800, holes=[circ(0, ZC, 0.0255, 32)],
                      mat=STD, bevel=0.0008)
    ribs = [lib.box(f"rel_lever_rib{s}", 0.5800, 0.5825, 0.045 * s - 0.0, 0.125 * s,
                    ZC - 0.004, ZC + 0.004, mat=STD, bevel=0.001) for s in (1,)]
    ribs.append(lib.box("rel_lever_rib_l", 0.5800, 0.5825, -0.080, -0.045, ZC - 0.004, ZC + 0.004,
                        mat=STD, bevel=0.001))
    pads = [lib.box(f"rel_pad{s}", 0.5745, 0.5770, -0.006, 0.006, ZC + s * 0.031 - 0.005,
                    ZC + s * 0.031 + 0.005, mat="brass", bevel=0.001) for s in (-1, 1)]
    lib.join("release_fork", [lever] + ribs + pads, asm=fk)
    post = lib.cyl("rel_pivot_stem", (0.5915, -0.078, ZC), (0.5830, -0.078, ZC), 0.0055, seg=14,
                   mat=ST)
    ball = lib.sphere("rel_pivot_ball", (0.5835, -0.078, ZC), 0.0075, seg=16, rings=8, mat=ST)
    lib.join("release_fork_pivot", [post, ball], asm=fk)
    lib.tube("release_fork_clip", [(0.5805, -0.092, ZC + 0.006), (0.5850, -0.092, ZC + 0.006),
                                   (0.5850, -0.092, ZC - 0.006), (0.5805, -0.092, ZC - 0.006)],
             0.0012, seg=6, mat=ST, asm=fk)
    # slave cylinder outside the bell housing, alongside the gearcase
    sl = Asm("trn_clutch_slave", "Clutch slave cylinder", GRP, parent=a, out=(1, 0, 0),
             info={"Location": "outside the bell housing"})
    y = 0.130
    body = xlathe("slave_body", [(0, 0.612), (0.0195, 0.612), (0.0195, 0.676), (0.017, 0.681),
                                 (0.011, 0.684), (0.011, 0.690), (0, 0.690)], y, ZC, seg=32, mat=ALU)
    fl = lib.prism("slave_flange", lib.fillet2d([(y, ZC - 0.038), (y + 0.022, ZC - 0.012),
                                                 (y + 0.022, ZC + 0.012), (y, ZC + 0.038),
                                                 (y - 0.022, ZC + 0.012), (y - 0.022, ZC - 0.012)],
                                                0.008, 4), "YZ", 0.606, 0.613, mat=ALU, bevel=0.001)
    lib.join("slave_cylinder", [body, fl], asm=sl)
    bolts("slave_cylinder_bolts", [(0.613, y, ZC - 0.028), (0.613, y, ZC + 0.028)], (1, 0, 0),
          r=0.0055, h=0.005, asm=sl)
    lib.cyl("slave_pushrod", (0.5805, y, ZC), (0.620, y, ZC), 0.0035, seg=12, mat=ST, asm=sl)
    lib.cone("slave_dust_cap", (0.5830, y, ZC), (0.5990, y, ZC), 0.006, 0.0165, seg=24, mat="rubber",
             asm=sl)
    bl = lib.cyl("slave_bleed", (0.672, y, ZC + 0.018), (0.672, y, ZC + 0.036), 0.004, seg=6,
                 mat="zinc", smooth=None)
    un = lib.cyl("slave_union", (0.690, y, ZC), (0.700, y, ZC), 0.0065, seg=6, mat="zinc",
                 smooth=None)
    lib.join("slave_bleed_and_union", [bl, un], asm=sl)
    return a


# ======================================================================================
# R380 casings (IPC p.175-180)
# ======================================================================================
def _case_ribs(pfx, x0, x1, obs, top=True):
    """Longitudinal ribs on a casing with the P_MAIN section."""
    for s in (-1, 1):
        for i, z in enumerate((0.752, 0.700, 0.648)):
            obs.append(rib_x(f"{pfx}_ribs{s}{i}", x0, x1, s * 0.100, z, s, 0, mat=ALU))
        obs.append(rib_x(f"{pfx}_ribl{s}", x0, x1, s * 0.087, 0.589, s * 0.969, -0.247, mat=ALU))
        obs.append(rib_x(f"{pfx}_ribb{s}", x0, x1, s * 0.040, 0.538, 0, -1, h=0.006, mat=ALU))
        if top:
            obs.append(rib_x(f"{pfx}_rail{s}", x0, x1, s * 0.048, 0.805, 0, 1, h=0.008, t=0.022,
                             mat=ALU))


def _lug_pts():
    """Bolt positions of the gearcase / centre plate / extension case joint."""
    return along(prof(P_MAIN, 0.004), 10, 0.3)


def _gearcase(gb):
    a = Asm("trn_gearcase", "Main gear case", GRP, parent=gb, out=(-1, 0, 0), info={
        "Material": "aluminium alloy",
        "Contains": "input shaft, mainshaft and layshaft, 1st-4th gears",
    })
    xa, xb = S.X_BELLHOUSING_REAR, X_CP[0]
    inner = prof(P_MAIN, -0.008)
    obs = [lib.prism("gc_tube", prof(P_MAIN), "YZ", xa + 0.012, xb, holes=[inner], mat=ALU,
                     bevel=0.002)]
    obs.append(lib.prism("gc_front", prof(P_MAIN, 0.007), "YZ", xa, xa + 0.014,
                         holes=[circ(0, ZC, 0.0363, 40), circ(0, ZL, 0.0273, 32)], mat=ALU,
                         bevel=0.002))
    obs.append(lib.prism("gc_rear_flange", prof(P_MAIN, 0.010), "YZ", xb - 0.012, xb,
                         holes=[inner], mat=ALU, bevel=0.002))
    for i, x in enumerate((0.668, 0.728, 0.788)):
        obs.append(lib.prism(f"gc_rib{i}", prof(P_MAIN, 0.006), "YZ", x - 0.003, x + 0.003,
                             holes=[prof(P_MAIN, -0.004)], mat=ALU, bevel=0.0015))
    _case_ribs("gc", xa + 0.012, xb - 0.010, obs)
    for i, (y, z) in enumerate(_lug_pts()):
        obs.append(lib.cyl(f"gc_lug{i}", (xb - 0.024, y, z), (xb - 0.0006, y, z), 0.009, seg=14,
                           mat=ALU))
    # plug bosses
    obs.append(lib.cyl("gc_drain_boss", (0.760, 0, 0.540), (0.760, 0, 0.531), 0.016, seg=20,
                       mat=ALU))
    obs.append(lib.cyl("gc_fill_boss", (0.760, -0.098, 0.672), (0.760, -0.109, 0.672), 0.016,
                       seg=20, mat=ALU))
    lib.join("gearcase", obs, asm=a)
    lib.cyl("gearcase_drain_plug", (0.760, 0, 0.531), (0.760, 0, 0.523), 0.010, seg=6, mat="zinc",
            asm=a, smooth=None)
    lib.cyl("gearcase_filler_plug", (0.760, -0.109, 0.672), (0.760, -0.116, 0.672), 0.010, seg=6,
            mat="zinc", asm=a, smooth=None)
    # front cover with the release-bearing guide sleeve (inside the bell housing)
    xlathe("gearcase_front_cover", [(0.0165, 0.560), (0.0205, 0.560), (0.0205, 0.588),
                                    (0.024, 0.5915), (0.050, 0.5915), (0.050, xa), (0.0165, xa)],
           closed=True, seg=40, mat=ALU, asm=a)
    bolts("gearcase_front_cover_bolts", ring_pts(0.5915, 0, ZC, 0.041, 6, 0.5), (-1, 0, 0),
          r=0.005, h=0.004, asm=a)
    return a


def _centre_plate(gb):
    a = Asm("trn_centre_plate", "Centre plate", GRP, parent=gb, out=(0, 0, -1), info={
        "Purpose": "carries the mainshaft and layshaft bearings",
    })
    lib.prism("centre_plate", prof(P_MAIN, 0.011), "YZ", X_CP[0], X_CP[1],
              holes=[circ(0, ZC, 0.0403, 40), circ(0, ZL, 0.0313, 36), circ(0, 0.776, 0.0086, 20)],
              mat=ALU, asm=a, bevel=0.002)
    lugs = [lib.cyl(f"cp_lug{i}", (X_CP[0] + 0.0006, y, z), (X_CP[1] - 0.0006, y, z), 0.009, seg=14,
                    mat=ALU)
            for i, (y, z) in enumerate(_lug_pts())]
    lib.join("centre_plate_lugs", lugs, asm=a)
    lib.cyl("centre_plate_dowels", (X_CP[0] - 0.004, 0.090, 0.795), (X_CP[1] + 0.004, 0.090, 0.795),
            0.005, seg=12, mat=ST, asm=a)
    return a


def _ext_case(gb):
    a = Asm("trn_ext_case", "Extension case", GRP, parent=gb, out=(1, 0, 0), info={
        "Contains": "5th and reverse gears, oil pump",
        "Rear": "transfer box mounting flange",
    })
    xa, xw0, xw1, xe = X_CP[1], X_EW[0], X_EW[1], S.X_GEARBOX_REAR
    inner = prof(P_MAIN, -0.008)
    obs = [lib.prism("ec_tube", prof(P_MAIN), "YZ", xa + 0.010, xw0, holes=[inner], mat=ALU,
                     bevel=0.002)]
    obs.append(lib.prism("ec_front_flange", prof(P_MAIN, 0.010), "YZ", xa, xa + 0.012,
                         holes=[inner], mat=ALU, bevel=0.002))
    obs.append(lib.prism("ec_wall", prof(P_MAIN), "YZ", xw0, xw1,
                         holes=[circ(0, ZC, 0.050, 36), circ(0, ZL, 0.0243, 28)], mat=ALU,
                         bevel=0.002))
    obs.append(lib.prism("ec_rib0", prof(P_MAIN, 0.006), "YZ", 0.947, 0.953,
                         holes=[prof(P_MAIN, -0.004)], mat=ALU, bevel=0.0015))
    _case_ribs("ec", xa + 0.010, xw1, obs, top=False)
    for i, (y, z) in enumerate(_lug_pts()):
        obs.append(lib.cyl(f"ec_lug{i}", (xa + 0.0006, y, z), (xa + 0.018, y, z), 0.009, seg=14,
                           mat=ALU))
    # tail tube around the mainshaft with the transfer-box flange
    obs.append(xlathe("ec_tail", [(0.050, xw0), (0.066, xw1 - 0.002), (0.066, xw1), (0.063, 1.112),
                                  (0.066, 1.117), (0.084, 1.118), (0.084, xe), (0.050, xe)],
                      closed=True, seg=56, mat=ALU))
    fin = [(xw1 - 0.002, 0.062), (xw1 - 0.002, 0.092), (1.060, 0.074), (1.117, 0.080),
           (1.117, 0.060)]
    for k, th in enumerate((40, 90, 140, 215, 325)):
        f = lib.prism(f"ec_fin{k}", [(x, ZC + r) for x, r in fin], "XZ", -0.003, 0.003, mat=ALU,
                      bevel=0.001)
        obs.append(_rotx(f, th - 90))
    # bosses: reverse-light switch, breather
    obs.append(lib.cyl("ec_sw_boss", (0.925, 0.098, 0.752), (0.925, 0.110, 0.752), 0.013, seg=18,
                       mat=ALU))
    lib.join("extension_case", obs, asm=a)
    bolts("extension_case_bolts", [(xa + 0.018, y, z) for y, z in _lug_pts()], (1, 0, 0),
          r=0.006, h=0.006, asm=a)
    bolts("extension_case_flange_bolts", ring_pts(1.118, 0, ZC, 0.075, 6, 0.52), (-1, 0, 0),
          r=0.0065, h=0.006, asm=a)
    sw = lib.cyl("ec_switch_hex", (0.925, 0.110, 0.752), (0.925, 0.118, 0.752), 0.009, seg=6,
                 mat="brass", smooth=None)
    sb = lib.cyl("ec_switch_body", (0.925, 0.118, 0.752), (0.925, 0.136, 0.752), 0.0065, seg=14,
                 mat="plastic_black")
    lib.join("reverse_light_switch", [sw, sb], asm=a)
    lib.tube("gearbox_breather", [(1.000, -0.060, 0.800), (1.000, -0.060, 0.835),
                                  (1.020, -0.075, 0.845), (1.060, -0.075, 0.845)], 0.003, seg=8,
             fillet=0.012, mat="zinc", asm=a)
    # oil pump on the rear wall, driven by the layshaft
    op = Asm("trn_oil_pump", "Oil pump", GRP, parent=a, out=(1, 0, 0), info={
        "Drive": "from the layshaft",
    })
    xlathe("oil_pump_body", [(0, xw1 - 0.002), (0.038, xw1 - 0.002), (0.038, xw1 + 0.014),
                             (0.034, xw1 + 0.018), (0.014, xw1 + 0.018), (0.012, xw1 + 0.022),
                             (0, xw1 + 0.022)], 0, ZL, seg=40, mat=ALU, asm=op)
    bolts("oil_pump_screws", ring_pts(xw1 + 0.018, 0, ZL, 0.027, 3, -0.6), (1, 0, 0), r=0.004,
          h=0.004, asm=op)
    toothed("oil_pump_rotor", (xw1 - 0.010, 0, ZL), AX, 0.008, 6, 0.012, 0.019, r_in=0.006,
            mat=ST, asm=op)
    st = lib.cyl("oil_strainer_gauze", (0.976, -0.050, 0.562), (1.014, -0.050, 0.562), 0.009, seg=16,
                 mat="zinc")
    sp = lib.tube("oil_strainer_pipe", [(1.014, -0.050, 0.562), (1.022, -0.050, 0.562),
                                        (1.026, -0.030, 0.585)], 0.004, seg=8, mat=ST)
    lib.join("oil_strainer", [st, sp], asm=op)
    return a


# ======================================================================================
# R380 gear train (IPC p.181-186)
# ======================================================================================
def _input_shaft(gb):
    a = Asm("trn_input_shaft", "Input shaft (primary pinion)", GRP, parent=gb, out=(-1, 0, 0), info={
        "Splines": "for the clutch driven plate",
        "Gear": "constant mesh (4th is direct drive)",
    })
    core = shaft("in_core", [(0.446, 0.470, 0.0080), (0.470, 0.548, 0.0128),
                             (0.548, 0.600, 0.0150), (0.600, 0.625, 0.0200),
                             (0.625, 0.6525, 0.0240)], mat=ST)
    spl = toothed("in_spline", (0.472, 0, ZC), AX, 0.074, 10, 0.0125, 0.0150, r_in=0.0120,
                  square=True, mat=ST)
    g = gear("in_gear", X_IN[0], X_IN[1], 0, ZC, 22, M_C, helix=HX, bore=0.0230)
    disc = xring("in_disc", X_IN[1] - 0.001, X_IN[1] + 0.0025, 0.0325, 0.011, mat=GEAR)
    dog = dog_teeth("in_dog", X_IN[1] + 0.0015, X_IN[1] + 0.0085, 0.036, 0.011)
    cone = xlathe("in_cone", [(0.011, X_IN[1] + 0.0085), (0.0298, X_IN[1] + 0.0085),
                              (0.0275, X_IN[1] + 0.0145), (0.011, X_IN[1] + 0.0145)],
                  closed=True, seg=40, mat=GEAR)
    lib.join("input_shaft", [core, spl, g, disc, dog, cone], asm=a)
    bearing("input_shaft_bearing", 0.601, 0.623, 0, ZC, 0.036, 0.020, roller=True, asm=a)
    xring("input_shaft_oil_seal", 0.5935, 0.6000, 0.0255, 0.0150, mat="rubber", asm=a)
    return a


def _mainshaft(gb):
    a = Asm("trn_mainshaft", "Mainshaft", GRP, parent=gb, out=(0, 0, 1), info={
        "Gears": "1st, 2nd, 3rd, 5th and reverse, running on bearings",
        "Synchromesh": "three: 1st/2nd, 3rd/4th and 5th/reverse",
    })
    fx, rx = (-1, 0, 0), (1, 0, 0)
    core = shaft("ms_core", [
        (0.640, 0.664, 0.0095), (0.664, 0.688, 0.0165), (0.688, 0.725, 0.0190),
        (0.725, 0.731, 0.0270), (0.731, 0.757, 0.0210), (0.757, 0.806, 0.0220),
        (0.806, 0.834, 0.0210), (0.834, 0.846, 0.0260), (0.846, 0.870, 0.0210),
        (0.870, 0.901, 0.0190), (0.901, 0.949, 0.0180), (0.949, 0.972, 0.0160),
        (0.972, 1.126, 0.0155), (1.126, 1.302, 0.0132)], mat=ST)
    spl = [toothed("ms_spl34", (XS34 - 0.0095, 0, ZC), AX, 0.019, 22, 0.0160, 0.0177, r_in=0.015,
                   square=True, mat=ST),
           toothed("ms_spl12", (XS12 - 0.0095, 0, ZC), AX, 0.019, 28, 0.0215, 0.0232, r_in=0.020,
                   square=True, mat=ST),
           toothed("ms_spl5r", (XS5R - 0.0095, 0, ZC), AX, 0.019, 24, 0.0175, 0.0192, r_in=0.016,
                   square=True, mat=ST),
           toothed("ms_spl_out", (1.134, 0, ZC), AX, 0.166, 24, 0.0130, 0.0150, r_in=0.0125,
                   square=True, mat=ST)]
    lib.join("mainshaft", [core] + spl, asm=a)
    bearing("mainshaft_centre_bearing", 0.848, 0.868, 0, ZC, 0.040, 0.021, roller=True, asm=a)
    xring("mainshaft_oil_seal_collar", 1.098, 1.124, 0.0225, 0.0155, mat=BRG, asm=a)
    xring("mainshaft_oil_seal", 1.104, 1.112, 0.034, 0.0225, mat="rubber", asm=a)

    s34 = synchro("trn_synchro_34", "3rd/4th synchromesh", a, XS34, 0.036, 0.0177, fx)
    g3 = Asm("trn_gear_3", "3rd speed gear", GRP, parent=a, out=fx)
    speed_gear("gear_3rd", X_3, 27, M_G, HX, 0.0190, -1, 0.036, g3)
    g2 = Asm("trn_gear_2", "2nd speed gear", GRP, parent=a, out=fx)
    speed_gear("gear_2nd", X_2, 33, M_G, HX, 0.0210, +1, 0.044, g2)
    s12 = synchro("trn_synchro_12", "1st/2nd synchromesh", a, XS12, 0.044, 0.0232, fx)
    g1 = Asm("trn_gear_1", "1st speed gear", GRP, parent=a, out=fx)
    speed_gear("gear_1st", X_1, 39, M_G, HX, 0.0210, -1, 0.044, g1)
    xring("gear_1st_bush", X_1[1] + 0.0005, X_CP[0] + 0.0015, 0.0285, 0.0262, mat=BRG, asm=g1)
    gr = Asm("trn_gear_rev", "Reverse gear", GRP, parent=a, out=rx)
    speed_gear("gear_reverse", X_R, 30, M_R, 0.0, 0.0190, +1, 0.034, gr)
    s5 = synchro("trn_synchro_5r", "5th/reverse synchromesh", a, XS5R, 0.034,
                 0.0192, rx)
    g5 = Asm("trn_gear_5", "5th speed gear", GRP, parent=a, out=rx)
    speed_gear("gear_5th", X_5, 19, M_G, HX, 0.0160, -1, 0.034, g5)
    xring("gear_5th_thrust_collar", X_5[1] + 0.001, X_5[1] + 0.009, 0.024, 0.0155, mat=BRG, asm=g5)
    return a


def _layshaft(gb):
    a = Asm("trn_layshaft", "Layshaft", GRP, parent=gb, out=(0, 0, -1), info={
        "Construction": "gear cluster in one piece with the shaft",
        "Removable": "5th and reverse gears",
    })
    cm, cl = (0.0, ZC), (0.0, ZL)
    core = shaft("ls_core", [(0.602, 0.627, 0.0140), (0.627, 0.834, 0.0195),
                             (0.834, 0.846, 0.0220), (0.846, 0.872, 0.0170),
                             (0.872, 0.905, 0.0110), (0.905, 0.975, 0.0148),
                             (0.975, 0.990, 0.0110), (0.990, 1.034, 0.0100)], z=ZL, mat=ST)
    obs = [core]
    for nm, xr, zm, zl, m in (("c", X_IN, 22, 35, M_C), ("3", X_3, 27, 31, M_G),
                              ("2", X_2, 33, 25, M_G), ("1", X_1, 39, 19, M_G)):
        obs.append(gear("ls_gear_" + nm, xr[0], xr[1], 0, ZL, zl, m, helix=-HX, bore=0.0185,
                        phase=mesh_phase(zm, 0.0, cm, zl, cl)))
    lib.join("layshaft_cluster", obs, asm=a)
    gear("layshaft_5th_gear", X_5[0], X_5[1], 0, ZL, 39, M_G, helix=-HX, bore=0.0146,
         phase=mesh_phase(19, 0.0, cm, 39, cl), asm=a)
    # reverse: mainshaft 30 -> idler 13 -> layshaft 14
    r_m, r_i, r_l = 30 * M_R / 2, 13 * M_R / 2, 14 * M_R / 2
    pa, pb = circ_x(cm, r_m + r_i, cl, r_l + r_i)
    ci = pa if pa[0] < 0 else pb
    ph_i = mesh_phase(30, 0.0, cm, 13, ci)
    gear("layshaft_reverse_gear", X_R[0], X_R[1], 0, ZL, 14, M_R, bore=0.0108,
         phase=mesh_phase(13, ph_i, ci, 14, cl), asm=a)
    lib.cyl("layshaft_5th_nut", (0.9725, 0, ZL), (0.9850, 0, ZL), 0.018, seg=6, mat="zinc", asm=a,
            smooth=None)
    bearing("layshaft_front_bearing", 0.602, 0.620, 0, ZL, 0.027, 0.014, roller=True, asm=a)
    bearing("layshaft_centre_bearing", 0.848, 0.868, 0, ZL, 0.031, 0.017, roller=True, asm=a)
    bearing("layshaft_rear_bearing", 1.018, 1.030, 0, ZL, 0.024, 0.010, roller=True, asm=a)

    ri = Asm("trn_rev_idler", "Reverse idler gear", GRP, parent=gb,
             out=(0, -1, 0), info={"Purpose": "reverses the rotation of the mainshaft"})
    gear("reverse_idler_gear", X_R[0] - 0.002, X_R[1] + 0.002, ci[0], ci[1], 13, M_R, bore=0.0085,
         phase=ph_i, asm=ri)
    lib.cyl("reverse_idler_shaft", (X_CP[0] + 0.004, ci[0], ci[1]), (X_R[1] + 0.012, ci[0], ci[1]),
            0.0083, seg=20, edge=0.001, mat=ST, asm=ri)
    xring("reverse_idler_spacer", X_R[1] + 0.0025, X_R[1] + 0.006, 0.014, 0.0085, ci[0], ci[1],
          mat=BRG, asm=ri)
    return a


def _selectors(gb):
    a = Asm("trn_selectors", "Selector shaft and forks", GRP, parent=gb, out=(0, 0, 1), info={
        "Shaft": "single, shared by all three forks",
        "Forks": "1st/2nd, 3rd/4th and 5th/reverse",
    })
    rail = (0.0, 0.776)
    lib.cyl("selector_rail", (0.618, rail[0], rail[1]), (1.014, rail[0], rail[1]), 0.0078, seg=20,
            edge=0.001, mat=BRG, asm=a)
    fork("selector_fork_34", XS34, 0.046, rail, asm=a)
    fork("selector_fork_12", XS12, 0.054, rail, asm=a)
    fork("selector_fork_5r", XS5R, 0.044, rail, asm=a)
    yk = lib.box("sel_yoke_body", 0.968, 0.992, -0.013, 0.013, 0.764, 0.794, mat=ST, bevel=0.002)
    lib.boolean_cut(yk, [lib.box("cut", 0.974, 0.986, -0.02, 0.02, 0.784, 0.80, bevel=0.0)])
    yk.name = "selector_yoke"
    a.add(yk)
    xring("selector_interlock_spool", 0.820, 0.838, 0.0125, 0.0078, rail[0], rail[1], seg=24,
          mat=ST, asm=a)
    return a


# ======================================================================================
# gear lever (IPC p.188) and gearbox mounts (p.441)
# ======================================================================================
def _gear_lever(gb):
    px, py, pz = S.P_GEAR_LEVER
    h = Asm("trn_lever_housing", "Gear change housing", GRP, parent=gb, out=(0, 0, 1),
            info={"Location": "on top of the extension case"})
    base = lib.prism("lh_base", lib.fillet2d([(0.912, -0.058), (1.016, -0.058), (1.016, 0.058),
                                              (0.912, 0.058)], 0.012, 5), "XY", 0.804, 0.822,
                     mat=ALU, bevel=0.002)
    tower = lib.lathe("lh_tower", [(0.012, 0.862), (0.027, 0.862), (0.031, 0.856), (0.036, 0.842),
                                   (0.038, 0.822), (0.012, 0.822)], origin=(px, py, 0), axis=(0, 0, 1),
                      seg=40, closed=True, mat=ALU)
    spr = lib.cyl("lh_spring_tube", (px, -0.062, 0.838), (px, 0.062, 0.838), 0.011, seg=20,
                  edge=0.002, mat=ALU)
    web = lib.box("lh_web", 0.925, 0.945, -0.022, 0.022, 0.820, 0.840, mat=ALU, bevel=0.003)
    lib.join("gear_lever_housing", [base, tower, spr, web], asm=h)
    bolts("gear_lever_housing_bolts", [(x, y, 0.822) for x in (0.922, 1.006) for y in (-0.046, 0.046)],
          (0, 0, 1), r=0.0055, h=0.005, asm=h)
    lib.cone("gear_lever_grommet", (px, py, 0.860), (px, py, 0.884), 0.029, 0.013, seg=28,
             mat="rubber", asm=h)

    kx, ky, kz = 0.900, -0.030, 1.120
    lv = Asm("trn_gear_lever", "Gear lever", GRP, parent=h, out=(0, 0, 1))
    ball = lib.sphere("gl_ball", (px, py, pz), 0.0135, seg=20, rings=10, mat=ST)
    low = lib.cyl("gl_lower", (px, py, 0.790), (px, py, 0.915), 0.0065, seg=14, mat=ST)
    tip = lib.sphere("gl_tip", (px, py, 0.790), 0.0075, seg=14, rings=8, mat=ST)
    pin = lib.cyl("gl_pin", (px, py - 0.02, pz), (px, py + 0.02, pz), 0.003, seg=8, mat=ST)
    lib.join("gear_lever_lower", [ball, low, tip, pin], asm=lv)
    d = (Vector((kx, ky, kz)) - Vector((px, py, 0.93))).normalized()
    end = Vector((kx, ky, kz)) - d * 0.012
    clamp = lib.box("gl_clamp", px - 0.011, px + 0.011, py - 0.011, py + 0.011, 0.888, 0.922,
                    mat=STD, bevel=0.003)
    rod = lib.tube("gl_rod", [(px, py, 0.915), (px, py, 0.950), tuple(end - d * 0.05), tuple(end)],
                   0.0075, seg=14, fillet=0.05, fillet_n=8, mat=STD)
    lib.join("gear_lever_upper", [rod, clamp], asm=lv)
    bolts("gear_lever_clamp_bolt", [(px + 0.011, py, 0.905)], (1, 0, 0), r=0.005, h=0.005, asm=lv)
    lib.lathe("gear_lever_knob", [(0, -0.016), (0.012, -0.016), (0.0135, -0.006), (0.021, 0.004),
                                  (0.0245, 0.014), (0.0235, 0.024), (0.018, 0.032), (0.009, 0.036),
                                  (0, 0.037)], origin=tuple(end), axis=tuple(d), seg=32,
              mat="plastic_black", asm=lv)
    return h


def _mounts(gb):
    mx, my, mz = S.P_GEARBOX_MOUNT
    for s, sn, nm in ((-1, "L", "left"), (1, "R", "right")):
        a = Asm(f"trn_mount_{sn}", f"Gearbox mounting, {nm}", GRP, parent=gb, out=(0, 0, -1),
                info={"Type": "bonded rubber", "Seats On": "removable chassis crossmember"})
        y = s * my
        z0 = mz + 0.003
        lib.lathe(f"mount_rubber_{sn}", [(0, z0 + 0.002), (0.022, z0 + 0.002), (0.0265, z0 + 0.008),
                                         (0.0265, z0 + 0.012), (0.022, z0 + 0.015),
                                         (0.0265, z0 + 0.018), (0.0265, z0 + 0.022),
                                         (0.022, z0 + 0.028), (0, z0 + 0.028)],
                  origin=(mx, y, 0), axis=(0, 0, 1), seg=32, mat="rubber", asm=a)
        p0 = lib.cyl(f"mount_plate0_{sn}", (mx, y, z0), (mx, y, z0 + 0.0025), 0.026, seg=28, mat="zinc")
        p1 = lib.cyl(f"mount_plate1_{sn}", (mx, y, z0 + 0.0275), (mx, y, z0 + 0.030), 0.026, seg=28,
                     mat="zinc")
        stud = lib.cyl(f"mount_stud_{sn}", (mx, y, mz - 0.012), (mx, y, z0 + 0.044), 0.005, seg=10,
                       mat="zinc")
        nut = lib.cyl(f"mount_nut_{sn}", (mx, y, z0 + 0.036), (mx, y, z0 + 0.043), 0.0085, seg=6,
                      mat="zinc", smooth=None)
        lib.join(f"mount_plates_{sn}", [p0, p1, stud, nut], asm=a)
        # gearbox-side foot: plate over the rubber, two webs up to the case
        zt = z0 + 0.030
        ya, yb = sorted((s * 0.030, s * 0.096))
        foot = lib.box(f"mount_foot_{sn}", mx - 0.036, mx + 0.030, ya, yb, zt, zt + 0.006, mat=STD,
                       bevel=0.002)
        webs = []
        for i, x in enumerate((mx - 0.031, mx + 0.019)):
            pts = [(s * 0.030, zt + 0.004), (s * 0.090, zt + 0.004), (s * 0.090, 0.585),
                   (s * 0.076, 0.548), (s * 0.030, 0.543)]
            webs.append(lib.prism(f"mount_web_{sn}{i}", pts, "YZ", x, x + 0.006, mat=STD,
                                  bevel=0.001))
        lib.join(f"mount_bracket_{sn}", [foot] + webs, asm=a)
        bolts(f"mount_bracket_bolts_{sn}", [(mx - 0.006, s * 0.050, zt + 0.006)], (0, 0, 1),
              r=0.006, h=0.005, asm=a)


# ======================================================================================
# LT230 transfer box (IPC p.190-204)
# ======================================================================================
def _tc_casing(tc, ci):
    a = Asm("trn_tc_casing", "Transfer box main casing", GRP, parent=tc, out=(0, 0, 1),
            info={"Material": "aluminium alloy",
                  "Contains": "input gear, intermediate cluster, differential with gears"})
    x0, x1 = X_TC
    inner = prof(P_TC, -0.008, r=0.024)
    obs = [lib.prism("tcc_tube", prof(P_TC, 0, r=0.024), "YZ", x0 + 0.010, x1 - 0.010,
                     holes=[inner], mat=ALU, bevel=0.002)]
    obs.append(lib.prism("tcc_front", prof(P_TC, 0.004, r=0.024), "YZ", x0, x0 + 0.012,
                         holes=[circ(0, ZC, 0.0405, 40), circ(YO, ZO, 0.068, 48),
                                circ(ci[0], ci[1], 0.0168, 24)], mat=ALU, bevel=0.002))
    obs.append(lib.prism("tcc_rear", prof(P_TC, 0.004, r=0.024), "YZ", x1 - 0.012, x1,
                         holes=[circ(0, ZC, 0.0405, 40), circ(YO, ZO, 0.0425, 40),
                                circ(ci[0], ci[1], 0.0168, 24)], mat=ALU, bevel=0.002))
    for i, x in enumerate((1.226, 1.290)):
        obs.append(lib.prism(f"tcc_rib{i}", prof(P_TC, 0.006, r=0.024), "YZ", x - 0.003, x + 0.003,
                             holes=[prof(P_TC, -0.004, r=0.024)], mat=ALU, bevel=0.0015))
    xa, xb = x0 + 0.010, x1 - 0.010
    for i, (y, z, ny, nz) in enumerate(((-0.075, 0.730, -1, 0), (-0.075, 0.660, -1, 0),
                                        (0.240, 0.610, 1, 0), (0.240, 0.520, 1, 0),
                                        (0.170, 0.711, 0.657, 0.754), (0.005, 0.478, -0.607, -0.795),
                                        (-0.0625, 0.560, -0.954, -0.298))):
        obs.append(rib_x(f"tcc_lrib{i}", xa, xb, y, z, ny, nz, mat=ALU))
    # neck that spigots on to the gearbox extension case
    obs.append(xlathe("tcc_neck", [(0.058, 1.130), (0.084, 1.130), (0.084, 1.142), (0.075, 1.146),
                                   (0.075, x0 + 0.002), (0.058, x0 + 0.002)], closed=True, seg=56,
                      mat=ALU))
    # raised seats for the top and bottom covers, level-plug boss
    obs.append(lib.box("tcc_top_seat", 1.186, 1.340, -0.064, 0.090, 0.768, 0.776, mat=ALU,
                       bevel=0.003))
    obs.append(lib.box("tcc_bottom_seat", 1.186, 1.340, 0.066, 0.200, 0.432, 0.440, mat=ALU,
                       bevel=0.003))
    obs.append(lib.cyl("tcc_level_boss", (x1 - 0.002, -0.030, 0.560), (x1 + 0.006, -0.030, 0.560),
                       0.015, seg=20, mat=ALU))
    # cast webs on the rear face, radiating from the two bearing bosses
    k = 0
    for (cy, cz), r0, spokes in (((0.0, ZC), 0.058, ((70, 0.085), (110, 0.085), (150, 0.090),
                                                      (200, 0.085), (20, 0.110), (-15, 0.150))),
                                 ((YO, ZO), 0.072, ((60, 0.125), (25, 0.118), (-20, 0.108),
                                                    (-60, 0.118), (-110, 0.112), (-150, 0.125)))):
        for an, r1 in spokes:
            c, sn = math.cos(math.radians(an)), math.sin(math.radians(an))
            ty, tz = -sn * 0.003, c * 0.003
            pts = [(cy + c * r0 - ty, cz + sn * r0 - tz), (cy + c * r0 + ty, cz + sn * r0 + tz),
                   (cy + c * r1 + ty, cz + sn * r1 + tz), (cy + c * r1 - ty, cz + sn * r1 - tz)]
            obs.append(lib.prism(f"tcc_web{k}", pts, "YZ", x1 - 0.002, x1 + 0.005, mat=ALU,
                                 bevel=0.001))
            k += 1
    obs.append(xring("tcc_int_boss", x1 - 0.002, x1 + 0.004, 0.024, 0.0168, ci[0], ci[1], mat=ALU))
    lib.join("transfer_casing", obs, asm=a)
    lib.cyl("transfer_level_plug", (x1 + 0.006, -0.030, 0.560), (x1 + 0.013, -0.030, 0.560), 0.0095,
            seg=6, mat="zinc", asm=a, smooth=None)

    top = Asm("trn_tc_top_cover", "Top cover", GRP, parent=tc,
              out=(0, 0, 1))
    lib.box("transfer_top_cover", 1.190, 1.336, -0.060, 0.086, 0.776, 0.783, mat=ALU, asm=top,
            bevel=0.003)
    bolts("transfer_top_cover_bolts",
          [(x, y, 0.783) for x in (1.200, 1.263, 1.326) for y in (-0.050, 0.076)]
          + [(1.200, 0.013, 0.783), (1.326, 0.013, 0.783)], (0, 0, 1), r=0.0055, h=0.005, asm=top)
    bot = Asm("trn_tc_bottom_cover", "Bottom cover", GRP, parent=tc,
              out=(0, 0, -1))
    lib.box("transfer_bottom_cover", 1.190, 1.336, 0.070, 0.196, 0.4255, 0.432, mat=ALU, asm=bot,
            bevel=0.003)
    bolts("transfer_bottom_cover_bolts",
          [(x, y, 0.4255) for x in (1.199, 1.245, 1.291, 1.327) for y in (0.079, 0.187)]
          + [(1.199, 0.133, 0.4255), (1.327, 0.133, 0.4255)], (0, 0, -1), r=0.0055, h=0.0045,
          asm=bot)
    lib.cyl("transfer_drain_plug", (1.265, 0.133, 0.4255), (1.265, 0.133, 0.4185), 0.010, seg=6,
            mat="zinc", asm=bot, smooth=None)

    pto = Asm("trn_tc_rear_cover", "Rear cover (input gear bearing housing)", GRP, parent=tc,
              out=(1, 0, 0))
    xlathe("transfer_rear_bearing_housing", [(0, x1 - 0.001), (0.060, x1 - 0.001), (0.060, x1 + 0.010),
                                             (0.054, x1 + 0.014), (0.036, x1 + 0.016),
                                             (0.034, x1 + 0.022), (0, x1 + 0.022)], seg=48, mat=ALU,
           asm=pto)
    bolts("transfer_rear_cover_bolts", ring_pts(x1 + 0.010, 0, ZC, 0.050, 6, 0.3), (1, 0, 0),
          r=0.006, h=0.005, asm=pto)
    return a


def _tc_input(tc, ci):
    a = Asm("trn_tc_input_gear", "Input gear", GRP, parent=tc,
            out=(1, 0, 0), info={"Fitting": "splined to the gearbox mainshaft"})
    hub = xlathe("tin_hub", [(0.0152, 1.176), (0.022, 1.176), (0.022, 1.197), (0.027, 1.199),
                             (0.027, X_TIN[0]), (0.027, X_TIN[1]), (0.027, 1.334), (0.022, 1.336),
                             (0.022, 1.356), (0.0152, 1.356)], closed=True, seg=40, mat=GEAR)
    g = gear("tin_gear", X_TIN[0], X_TIN[1], 0, ZC, 27, TC_M1, helix=TC_HX, bore=0.0265)
    lib.join("transfer_input_gear", [hub, g], asm=a)
    bearing("transfer_input_bearing_front", 1.176, 1.196, 0, ZC, 0.040, 0.022, roller=True, asm=a)
    bearing("transfer_input_bearing_rear", 1.336, 1.356, 0, ZC, 0.040, 0.022, roller=True, asm=a)
    xring("transfer_input_oil_seal", 1.166, 1.174, 0.040, 0.027, mat="rubber", asm=a)

    b = Asm("trn_tc_intermediate", "Intermediate gear cluster", GRP, parent=tc, out=(0, -1, 0),
            info={"Construction": "three gears on one hub", "Bearings": "two taper roller bearings"})
    y, z = ci
    ph2 = mesh_phase(27, 0.0, (0, ZC), 36, ci)
    low = gear("tim_low", 1.252, 1.284, y, z, 16, TC_M2, helix=-TC_HX, bore=0.0215)
    g2 = gear("tim_in", 1.288, 1.310, y, z, 36, TC_M1, helix=-TC_HX, bore=0.0300, phase=ph2)
    g3 = gear("tim_high", 1.312, 1.340, y, z, 36, TC_M1, helix=-TC_HX, bore=0.0300, phase=ph2)
    body = xlathe("tim_body", [(0.0215, 1.252), (0.026, 1.252), (0.026, 1.284), (0.048, 1.285),
                               (0.048, 1.340), (0.031, 1.340), (0.031, 1.312), (0.0215, 1.308)],
                  y, z, closed=True, seg=40, mat=GEAR)
    lib.join("transfer_intermediate_gear", [low, g2, g3, body], asm=b)
    sh = shaft("tim_shaft", [(X_TC[0] - 0.004, X_TC[0] + 0.004, 0.0190),
                             (X_TC[0] + 0.004, X_TC[1] - 0.004, 0.0163),
                             (X_TC[1] - 0.004, X_TC[1] + 0.003, 0.0120)], y, z, mat=ST)
    b.add(sh)
    sh.name = "transfer_intermediate_shaft"
    bearing("transfer_intermediate_bearing_front", 1.253, 1.269, y, z, 0.0215, 0.0163, roller=True,
            asm=b)
    bearing("transfer_intermediate_bearing_rear", 1.318, 1.338, y, z, 0.031, 0.0163, roller=True,
            asm=b)
    xring("transfer_intermediate_spacer", 1.270, 1.317, 0.0195, 0.0166, y, z, mat=BRG, asm=b)
    pl = lib.prism("tim_plate", lib.fillet2d([(y - 0.012, z - 0.012), (y + 0.012, z - 0.012),
                                              (y + 0.012, z + 0.012), (y - 0.008, z + 0.030),
                                              (y - 0.022, z + 0.022)], 0.005, 4),
                   "YZ", X_TC[0] - 0.007, X_TC[0] - 0.004, mat="zinc", bevel=0.0008)
    pb = bolts("tim_plate_bolt", [(X_TC[0] - 0.007, y - 0.013, z + 0.022)], (-1, 0, 0), r=0.005,
               h=0.004)
    lib.join("transfer_intermediate_retaining_plate", [pl, pb], asm=b)
    lib.cyl("transfer_intermediate_nut", (X_TC[1] + 0.001, y, z), (X_TC[1] + 0.010, y, z), 0.016,
            seg=6, mat="zinc", asm=b, smooth=None)
    return ph2


def _tc_diff(tc, ci, ph_int):
    a = Asm("trn_tc_diff", "Centre differential", GRP, parent=tc, out=(0, 0, -1), info={
        "Type": "bevel gear, symmetrical",
        "Purpose": "splits torque between front and rear axles",
        "Lock": "manual, by dog clutch",
    })
    xc = XD
    # rear half of the case with the long hollow shaft that carries the range gears
    rear = xlathe("diff_rear", [(0.078, xc), (0.078, xc + 0.009), (0.064, xc + 0.009),
                                (0.064, xc + 0.029), (0.050, xc + 0.043), (0.030, xc + 0.045),
                                (0.0235, xc + 0.048), (0.0235, 1.362), (0.0165, 1.362),
                                (0.0165, xc + 0.037), (0.046, xc + 0.035), (0.055, xc + 0.025),
                                (0.055, xc)], YO, ZO, closed=True, seg=56, mat=GEAR)
    spl = toothed("diff_rear_spl", (X_HUB[0], YO, ZO), AX, X_HUB[1] - X_HUB[0], 30, 0.0232, 0.0252,
                  r_in=0.0225, square=True, mat=GEAR)
    lib.join("diff_case_rear", [rear, spl], asm=a)
    f = Asm("trn_tc_diff_case_F", "Differential case, front half", GRP, parent=a,
            out=(-1, 0, 0))
    front = xlathe("diff_front", [(0.0165, 1.132), (0.028, 1.132), (0.028, xc - 0.045),
                                  (0.050, xc - 0.043), (0.064, xc - 0.029), (0.064, xc - 0.009),
                                  (0.078, xc - 0.009), (0.078, xc), (0.055, xc), (0.055, xc - 0.025),
                                  (0.046, xc - 0.035), (0.0165, xc - 0.037)], YO, ZO, closed=True,
                   seg=56, mat=GEAR)
    dg = toothed("diff_front_dogs", (1.132, YO, ZO), AX, 0.007, 14, 0.0275, 0.0315, r_in=0.027,
                 square=True, mat=GEAR)
    lib.join("diff_case_front", [front, dg], asm=f)
    bolts("diff_case_bolts", ring_pts(xc - 0.009, YO, ZO, 0.071, 8, 0.2), (-1, 0, 0), r=0.0052,
          h=0.005, washer=False, mat=STD, asm=f)
    # bevel gears
    gs = Asm("trn_tc_diff_gears", "Differential gears", GRP, parent=a, out=(0, 0, 1), info={
        "Comprises": "2 side gears, 4 planet gears, 2 cross shafts"})
    c = Vector((xc, YO, ZO))
    for s, nm in ((-1, "front"), (1, "rear")):
        t = toothed(f"dsg_t_{nm}", (xc + s * 0.024, YO, ZO), (-s, 0, 0), 0.0096, 18, 0.0318,
                    0.0392, r_in=0.0165, rp=0.036, taper=0.6, mat=GEAR)
        xa, xb = sorted((xc + s * 0.0235, xc + s * 0.036))
        ra_, rb_ = (0.024, 0.033) if s < 0 else (0.033, 0.024)
        hb = xlathe(f"dsg_h_{nm}", [(0.0147, xa), (ra_, xa), (rb_, xb), (0.0147, xb)], YO, ZO,
                    closed=True, seg=36, mat=GEAR)
        lib.join(f"diff_side_gear_{nm}", [t, hb], asm=gs)
    for i, d in enumerate(((0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1))):
        d = Vector(d)
        t = toothed(f"dpl_t{i}", tuple(c + d * 0.036), tuple(-d), 0.0144, 12, 0.0198, 0.0272,
                    r_in=0.0082, rp=0.024, taper=0.6, mat=GEAR)
        bk = lib.lathe(f"dpl_b{i}", [(0.0082, 0), (0.0235, 0), (0.019, 0.006), (0.0082, 0.006)],
                       origin=tuple(c + d * 0.0355), axis=tuple(d), seg=28, closed=True, mat=GEAR)
        lib.join(f"diff_planet_gear_{i}", [t, bk], asm=gs)
    for i, d in enumerate(((0, 1, 0), (0, 0, 1))):
        d = Vector(d)
        lib.cyl(f"diff_cross_shaft_{i}", tuple(c - d * 0.0605), tuple(c + d * 0.0605), 0.008,
                seg=18, edge=0.001, mat=BRG, asm=gs)
    for s, nm in ((-1, "front"), (1, "rear")):
        xa, xb = sorted((xc + s * 0.0362, xc + s * 0.0372))
        xring(f"diff_thrust_washer_{nm}", xa, xb, 0.031, 0.0165, YO, ZO, mat="brass", asm=gs)
    bearing("diff_bearing_front", 1.142, XD - 0.045, YO, ZO, 0.042, 0.028, roller=True, asm=a)
    bearing("diff_bearing_rear", 1.342, 1.360, YO, ZO, 0.042, 0.0235, roller=True, asm=a)
    xring("diff_bearing_nut", 1.3605, 1.3665, 0.031, 0.0168, YO, ZO, seg=8, mat=ST, asm=a,
          smooth=None)

    # range gears and the high/low selector ------------------------------------------------
    co = (YO, ZO)
    lo = Asm("trn_tc_low_gear", "Low range gear", GRP, parent=tc, out=(1, 0, 0),
             info={"Ratio": "3.32:1"})
    g = gear("tlow_g", X_LOW[0], X_LOW[1], YO, ZO, 40, TC_M2, helix=TC_HX, bore=0.0237,
             phase=mesh_phase(16, 0.0, ci, 40, co), hub_r=0.040)
    d = dog_teeth("tlow_dog", X_LOW[1] - 0.001, X_LOW[1] + 0.006, 0.045, 0.0237, YO, ZO)
    lib.join("transfer_low_gear", [g, d], asm=lo)
    hi = Asm("trn_tc_high_gear", "High range gear", GRP, parent=tc, out=(1, 0, 0),
             info={"Ratio": "1.41:1"})
    g = gear("thigh_g", X_HIGH[0], X_HIGH[1], YO, ZO, 38, TC_M1, helix=TC_HX, bore=0.0237,
             phase=mesh_phase(36, ph_int, ci, 38, co), hub_r=0.036)
    d = dog_teeth("thigh_dog", X_HIGH[0] - 0.006, X_HIGH[0] + 0.001, 0.045, 0.0237, YO, ZO)
    lib.join("transfer_high_gear", [g, d], asm=hi)
    xring("transfer_high_gear_bush", X_HIGH[1] + 0.0005, 1.3418, 0.034, 0.0237, YO, ZO, mat="brass",
          asm=hi)

    hb = Asm("trn_tc_range_selector", "High/low selector fork and sleeve", GRP, parent=tc,
             out=(0, 1, 0), info={"Positions": "high - neutral - low"})
    xm = (X_HUB[0] + X_HUB[1]) / 2
    dog_teeth("transfer_range_hub", X_HUB[0] + 0.007, X_HUB[1] - 0.007, 0.045, 0.0252, YO, ZO,
              mat=ST, asm=hb)
    ro = 0.054
    xlathe("transfer_range_sleeve", [(0.0452, xm - 0.008), (ro, xm - 0.008), (ro, xm - 0.0037),
                                     (ro - 0.004, xm - 0.0037), (ro - 0.004, xm + 0.0037),
                                     (ro, xm + 0.0037), (ro, xm + 0.008), (0.0452, xm + 0.008)],
           YO, ZO, closed=True, seg=56, mat=GEAR, asm=hb)
    rail = (0.190, 0.628)
    fork("transfer_range_fork", xm, ro - 0.001, rail, c=co, span=62, t=0.006, asm=hb)
    lib.cyl("transfer_range_selector_shaft", (1.118, rail[0], rail[1]), (1.330, rail[0], rail[1]),
            0.0078, seg=18, edge=0.001, mat=BRG, asm=hb)
    return a


def _tc_front(tc):
    # housing ---------------------------------------------------------------------------
    a = Asm("trn_tc_front_housing", "Front output housing", GRP, parent=tc, out=(-1, 0, 0),
            info={"Contains": "front output shaft and differential lock dog clutch"})
    xf = X_TC[0]
    body = shell_loft("tfh_body", [(1.086, sec(YO, ZO, 0.043)), (1.108, sec(YO, ZO, 0.046)),
                                   (1.120, sec(YO, ZO, 0.060, 3.0)),
                                   (xf - 0.010, sec(YO, ZO, 0.070, 4.0))], wall=0.008, mat=ALU)
    fl = lib.prism("tfh_flange", sec(YO, ZO, 0.082, 5.0, 64), "YZ", xf - 0.012, xf,
                   holes=[circ(YO, ZO, 0.064, 48)], mat=ALU, bevel=0.0015)
    tower = lib.box("tfh_tower", 1.112, xf - 0.004, 0.097, 0.212, 0.585, 0.646, mat=ALU,
                    bevel=0.006)
    obs = [body, fl, tower]
    for i, an in enumerate((200, 250, 290, 340)):
        f = lib.prism(f"tfh_rib{i}", [(1.090, ZO + 0.040), (1.120, ZO + 0.058),
                                      (xf - 0.010, ZO + 0.080), (xf - 0.010, ZO + 0.060),
                                      (1.120, ZO + 0.044), (1.090, ZO + 0.036)], "XZ",
                      YO - 0.003, YO + 0.003, mat=ALU, bevel=0.001)
        obs.append(_rotx(f, an - 90, YO, ZO))
    # diff-lock actuator boss on the outboard side
    obs.append(lib.cyl("tfh_dl_boss", (1.128, 0.200, 0.560), (1.128, 0.236, 0.560), 0.019, seg=24,
                       mat=ALU))
    lib.join("transfer_front_output_housing", obs, asm=a)
    bolts("transfer_front_housing_bolts",
          [(xf - 0.012, YO + sy * 0.071, ZO + sz * 0.071) for sy in (-1, 1) for sz in (-1, 1)]
          + [(xf - 0.012, YO + 0.079, ZO), (xf - 0.012, YO, ZO - 0.079), (xf - 0.012, YO - 0.079, ZO)],
          (-1, 0, 0), r=0.006, h=0.006, asm=a)
    # high/low cross-shaft housing on top of the tower
    cs = lib.box("tcs_body", 1.114, xf - 0.006, 0.100, 0.208, 0.646, 0.674, mat=ALU, bevel=0.005)
    cb = lib.cyl("tcs_boss", (1.136, 0.150, 0.672), (1.136, 0.150, 0.686), 0.015, seg=22, mat=ALU)
    lib.join("transfer_cross_shaft_housing", [cs, cb], asm=a)
    bolts("transfer_cross_shaft_housing_bolts",
          [(x, y, 0.674) for x in (1.121, xf - 0.013) for y in (0.108, 0.200)], (0, 0, 1),
          r=0.0052, h=0.005, asm=a)
    # diff-lock actuator: plunger housing + warning-lamp switch
    dl = lib.cyl("tdl_cap", (1.128, 0.236, 0.560), (1.128, 0.244, 0.560), 0.015, seg=6, mat="zinc",
                 smooth=None)
    ds = lib.cyl("tdl_switch", (1.108, 0.205, 0.585), (1.108, 0.238, 0.600), 0.007, seg=12,
                 mat="brass")
    dp = lib.cyl("tdl_plug", (1.106, YO, ZO + 0.058), (1.1125, YO, ZO + 0.058), 0.011, seg=6,
                 mat="zinc", smooth=None)
    lib.join("transfer_difflock_actuator", [dl, ds, dp], asm=a)

    # front output shaft + flange -----------------------------------------------------------
    o = Asm("trn_tc_front_output", "Front output shaft and flange", GRP, parent=tc,
            out=(-1, 0, 0))
    core = shaft("tfo_core", [(1.064, 1.090, 0.0128), (1.090, 1.107, 0.0170),
                              (1.107, 1.134, 0.0132), (1.134, XD - 0.039, 0.0140),
                              (XD - 0.039, XD - 0.012, 0.0132)], YO, ZO, mat=ST)
    s1 = toothed("tfo_spl1", (1.108, YO, ZO), AX, 0.025, 22, 0.0130, 0.0148, r_in=0.0125,
                 square=True, mat=ST)
    s2 = toothed("tfo_spl2", (XD - 0.038, YO, ZO), AX, 0.025, 22, 0.0130, 0.0146, r_in=0.0125,
                 square=True, mat=ST)
    lib.join("transfer_front_output_shaft", [core, s1, s2], asm=o)
    P = S.P_TRANSFER_OUT_F
    xlathe("transfer_front_flange", [(0.0130, P[0] + 0.006), (0.022, P[0] + 0.006), (0.022, P[0]),
                                     (0.047, P[0]), (0.047, P[0] + 0.010), (0.031, P[0] + 0.012),
                                     (0.027, P[0] + 0.016), (0.027, 1.089), (0.0130, 1.089)],
           YO, ZO, closed=True, seg=48, mat=ST, asm=o)
    lib.cyl("transfer_front_flange_nut", (P[0] + 0.0005, YO, ZO), (P[0] + 0.006, YO, ZO), 0.0135,
            seg=6, mat="zinc", asm=o, smooth=None)
    xlathe("transfer_front_mud_shield", [(0.027, 1.080), (0.042, 1.080), (0.043, 1.086),
                                         (0.0415, 1.086), (0.041, 1.0815), (0.027, 1.0815)],
           YO, ZO, closed=True, seg=40, mat="zinc", asm=o)
    bolts("transfer_front_flange_bolts", ring_pts(P[0] + 0.010, YO, ZO, 0.0375, 4, 0.785),
          (1, 0, 0), r=0.0068, h=0.006, washer=False, asm=o)
    bearing("transfer_front_output_bearing", 1.090, 1.107, YO, ZO, 0.035, 0.017, asm=o)
    xring("transfer_front_oil_seal", 1.0865, 1.0895, 0.035, 0.027, YO, ZO, mat="rubber", asm=o)

    # diff lock ---------------------------------------------------------------------------
    d = Asm("trn_tc_difflock", "Differential lock", GRP, parent=tc,
            out=(0, 0, 1), info={
                "Principle": "locks the front output shaft to the differential case"})
    sl = xlathe("tdl_sleeve", [(0.0150, 1.110), (0.034, 1.110), (0.034, 1.1145), (0.0295, 1.1145),
                               (0.0295, 1.1215), (0.034, 1.1215), (0.034, 1.1265), (0.0150, 1.1265)],
                YO, ZO, closed=True, seg=40, mat=GEAR)
    dg = toothed("tdl_dogs", (1.1265, YO, ZO), AX, 0.004, 14, 0.0275, 0.0315, r_in=0.016,
                 square=True, phase=0.5, mat=GEAR)
    lib.join("difflock_dog_sleeve", [sl, dg], asm=d)
    fork("difflock_fork", 1.118, 0.033, (YO + 0.0, ZO + 0.058), c=(YO, ZO), span=70, t=0.006, asm=d)
    lib.cyl("difflock_selector_shaft", (1.1135, YO, ZO + 0.058), (1.160, YO, ZO + 0.058), 0.0078,
            seg=16, edge=0.001, mat=BRG, asm=d)
    lib.spring("difflock_spring", (1.133, YO, ZO + 0.058), 0.0105, 0.0013, 0.024, turns=6, seg=6,
               per_turn=14, axis=(1, 0, 0), mat=ST, asm=d)
    return a


def _tc_rear(tc):
    x1 = X_TC[1]
    a = Asm("trn_tc_rear_housing", "Rear output housing (speedometer drive)", GRP, parent=tc,
            out=(1, 0, 0), info={"Contains": "rear output shaft bearing and speedometer drive worm"})
    body = shell_loft("trh_body", [(x1, sec(YO, ZO, 0.060)), (x1 + 0.026, sec(YO, ZO, 0.052)),
                                   (1.416, sec(YO, ZO, 0.048))], wall=0.008, mat=ALU)
    fl = lib.prism("trh_flange", sec(YO, ZO, 0.074, 3.0, 56), "YZ", x1, x1 + 0.010,
                   holes=[circ(YO, ZO, 0.050, 40)], mat=ALU, bevel=0.0015)
    sp = lib.cyl("trh_speedo_boss", (x1 + 0.033, YO - 0.028, ZO - 0.030),
                 (x1 + 0.033, YO - 0.070, ZO - 0.074), 0.014, seg=22, mat=ALU)
    obs = [body, fl, sp]
    for i, an in enumerate((45, 135, 315)):
        f = lib.prism(f"trh_rib{i}", [(x1 + 0.008, ZO + 0.056), (x1 + 0.008, ZO + 0.070),
                                      (1.414, ZO + 0.052), (1.414, ZO + 0.044)], "XZ",
                      YO - 0.003, YO + 0.003, mat=ALU, bevel=0.001)
        obs.append(_rotx(f, an - 90, YO, ZO))
    lib.join("transfer_rear_output_housing", obs, asm=a)
    bolts("transfer_rear_housing_bolts", ring_pts(x1 + 0.010, YO, ZO, 0.066, 6, 0.26), (1, 0, 0),
          r=0.006, h=0.006, asm=a)
    lib.cyl("speedo_drive_pinion", (x1 + 0.033, YO - 0.070, ZO - 0.074),
            (x1 + 0.033, YO - 0.082, ZO - 0.0866), 0.009, seg=6, mat="brass", asm=a, smooth=None)

    o = Asm("trn_tc_rear_output", "Rear output shaft and flange", GRP, parent=tc,
            out=(1, 0, 0))
    core = shaft("tro_core", [(XD + 0.012, 1.362, 0.0140), (1.362, 1.368, 0.0190),
                              (1.368, 1.404, 0.0170), (1.404, 1.4935, 0.0128)], YO, ZO, mat=ST)
    s1 = toothed("tro_spl", (XD + 0.013, YO, ZO), AX, 0.025, 22, 0.0138, 0.0152, r_in=0.013,
                 square=True, mat=ST)
    lib.join("transfer_rear_output_shaft", [core, s1], asm=o)
    P = S.P_TRANSFER_OUT_R
    xf = P[0] - 0.010          # the drum centre (10 mm) is sandwiched behind this flange
    xlathe("transfer_rear_flange", [(0.0130, 1.404), (0.027, 1.404), (0.027, xf - 0.016),
                                    (0.031, xf - 0.012), (0.050, xf - 0.012), (0.050, xf),
                                    (0.022, xf), (0.022, xf - 0.006), (0.0130, xf - 0.006)],
           YO, ZO, closed=True, seg=48, mat=ST, asm=o)
    lib.cyl("transfer_rear_flange_nut", (xf - 0.006, YO, ZO), (xf + 0.002, YO, ZO), 0.0135, seg=6,
            mat="zinc", asm=o, smooth=None)
    bolts("transfer_rear_flange_bolts", ring_pts(xf - 0.012, YO, ZO, 0.0375, 4, 0.785),
          (-1, 0, 0), r=0.0068, h=0.006, washer=False, asm=o)
    bearing("transfer_rear_output_bearing", 1.368, 1.386, YO, ZO, 0.038, 0.017, asm=o)
    toothed("speedo_worm", (1.388, YO, ZO), AX, 0.013, 6, 0.0195, 0.0235, r_in=0.017, helix=1.1,
            slices=6, mat="brass", asm=o)
    xring("transfer_rear_oil_seal", 1.405, 1.414, 0.040, 0.027, YO, ZO, mat="rubber", asm=o)
    return a


def _brake(tc):
    a = Asm("trn_brake", "Transmission brake (handbrake)", GRP, parent=tc, out=(1, 0, 0),
            info={"Type": "drum, on the transfer box rear output shaft",
                  "Operation": "mechanical, by handbrake lever"})
    xb = 1.416
    xlathe("brake_backplate", [(0.047, xb), (0.103, xb), (0.108, xb + 0.004), (0.110, xb + 0.0095),
                               (0.108, xb + 0.0095), (0.1045, xb + 0.0035), (0.047, xb + 0.0035)],
           YO, ZO, closed=True, seg=64, mat=STD, asm=a)
    bolts("brake_backplate_bolts", ring_pts(xb + 0.0035, YO, ZO, 0.056, 4, 0.785), (1, 0, 0),
          r=0.006, h=0.005, asm=a)
    xs0, xs1 = 1.428, 1.468
    xm = (xs0 + xs1) / 2
    sh = Asm("trn_brake_shoes", "Brake shoes", GRP, parent=a, out=(1, 0, 0),
             info={"Quantity": "2"})
    for nm, a0, a1 in (("R", -68, 68), ("L", 112, 248)):
        rim = lib.prism(f"shoe_rim_{nm}", lib.arc2d(YO, ZO, 0.1005, a0, a1, 28)
                        + lib.arc2d(YO, ZO, 0.0975, a1, a0, 28), "YZ", xs0, xs1, mat=STD,
                        bevel=0.0006)
        lin = lib.prism(f"shoe_lining_{nm}", lib.arc2d(YO, ZO, 0.1045, a0 + 5, a1 - 5, 28)
                        + lib.arc2d(YO, ZO, 0.1003, a1 - 5, a0 + 5, 28), "YZ", xs0 + 0.002,
                        xs1 - 0.002, mat="brake_lining", bevel=0.0006)
        web = lib.prism(f"shoe_web_{nm}", lib.arc2d(YO, ZO, 0.098, a0 - 4, a1 + 4, 28)
                        + lib.arc2d(YO, ZO, 0.072, a1 + 4, a0 - 4, 28), "YZ", xm - 0.002,
                        xm + 0.002, mat=STD, bevel=0.0006)
        lib.join(f"brake_shoe_{nm}", [rim, lin, web], asm=sh)
    for i, dz in enumerate((0.052, -0.052)):
        lib.spring(f"brake_spring_{i}", (xm + 0.008, YO - 0.050, ZO + dz), 0.0045, 0.0011, 0.100,
                   turns=16, seg=6, per_turn=12, axis=(0, 1, 0), mat=ST, asm=sh)
    ex = lib.box("bex_body", xb + 0.003, xs1 - 0.006, YO - 0.016, YO + 0.016, ZO + 0.074,
                 ZO + 0.098, mat=STD, bevel=0.002)
    el = lib.box("bex_lever", xb - 0.016, xb + 0.004, YO - 0.006, YO + 0.006, ZO + 0.060,
                 ZO + 0.100, mat="zinc", bevel=0.002)
    lib.join("brake_expander", [ex, el], asm=a)
    ad = lib.box("bad_body", xb + 0.003, xs1 - 0.006, YO - 0.018, YO + 0.018, ZO - 0.098,
                 ZO - 0.076, mat=STD, bevel=0.002)
    ab = lib.cyl("bad_bolt", (xb - 0.012, YO, ZO - 0.087), (xb + 0.004, YO, ZO - 0.087), 0.005,
                 seg=4, mat="zinc", smooth=None)
    lib.join("brake_adjuster", [ad, ab], asm=a)
    dr = Asm("trn_brake_drum", "Brake drum", GRP, parent=a, out=(1, 0, 0),
             info={"Material": "cast iron", "Mounting": "on the rear output shaft flange"})
    xe = S.P_TRANSFER_OUT_R[0]
    xlathe("brake_drum", [(0.105, 1.427), (0.1135, 1.427), (0.115, 1.4295), (0.115, 1.436),
                          (0.1125, 1.438), (0.1125, xe - 0.012), (0.115, xe - 0.010),
                          (0.115, xe - 0.003), (0.112, xe), (0.030, xe), (0.030, xe - 0.010),
                          (0.105, xe - 0.010)], YO, ZO, closed=True, seg=72, mat="cast_iron", asm=dr)
    lib.cyl("brake_drum_screw", (xe - 0.001, YO + 0.058, ZO + 0.030), (xe + 0.0015, YO + 0.058, ZO + 0.030),
            0.006, seg=14, mat="zinc", asm=dr)
    return a


def _transfer_lever(tc):
    px, py, pz = S.P_TRANSFER_LEVER
    a = Asm("trn_transfer_lever", "Transfer gear lever", GRP, parent=tc, out=(0, 0, 1), info={
        "Fore-Aft": "high / neutral / low",
        "Left-Right": "centre differential lock",
    })
    ped = lib.prism("tl_ped", [(1.104, 0.742), (1.150, 0.742), (1.136, pz + 0.004),
                               (1.106, pz + 0.004)], "XZ", 0.034, 0.039, mat=STD, bevel=0.001)
    ped2 = lib.prism("tl_ped2", [(1.108, 0.742), (1.146, 0.742), (1.132, pz + 0.004),
                                 (1.110, pz + 0.004)], "XZ", 0.081, 0.086, mat=STD, bevel=0.001)
    pv = lib.cyl("tl_pivot", (px, 0.032, pz), (px, 0.088, pz), 0.0065, seg=14, mat="zinc")
    ft = lib.box("tl_foot", 1.104, 1.150, 0.034, 0.086, 0.770, 0.775, mat=STD, bevel=0.001)
    lib.join("transfer_lever_bracket", [ped, ped2, pv, ft], asm=a)
    kx, ky, kz = 1.080, 0.080, 1.020
    d = (Vector((kx, ky, kz)) - Vector((px, py, pz + 0.05))).normalized()
    end = Vector((kx, ky, kz)) - d * 0.010
    hub = lib.cyl("tl_hub", (px, py - 0.012, pz), (px, py + 0.012, pz), 0.012, seg=20, mat=STD)
    rod = lib.tube("tl_rod", [(px + 0.004, py + 0.004, 0.800), (px, py, pz), (px, py, pz + 0.045),
                              tuple(end)], 0.006, seg=12, fillet=0.03, mat=STD)
    lib.join("transfer_lever_arm", [rod, hub], asm=a)
    lib.lathe("transfer_lever_knob", [(0, -0.012), (0.010, -0.012), (0.0115, -0.004), (0.017, 0.004),
                                      (0.0195, 0.012), (0.0185, 0.021), (0.013, 0.027), (0, 0.029)],
              origin=tuple(end), axis=tuple(d), seg=28, mat="plastic_black", asm=a)
    # link rod down to the operating arm on the cross-shaft housing
    lk = lib.tube("tl_link", [(px + 0.004, py + 0.004, 0.802), (1.133, 0.108, 0.694)], 0.004,
                  seg=10, mat="zinc")
    e0 = lib.sphere("tl_link_e0", (px + 0.004, py + 0.004, 0.802), 0.007, seg=12, rings=6, mat="zinc")
    e1 = lib.sphere("tl_link_e1", (1.133, 0.108, 0.694), 0.007, seg=12, rings=6, mat="zinc")
    lib.join("transfer_lever_link", [lk, e0, e1], asm=a)
    arm = lib.prism("tl_arm", lib.fillet2d([(1.127, 0.100), (1.145, 0.100), (1.145, 0.160),
                                            (1.127, 0.160)], 0.008, 4), "XY", 0.686, 0.690,
                    mat="zinc", bevel=0.0008)
    nut = lib.cyl("tl_arm_nut", (1.136, 0.150, 0.690), (1.136, 0.150, 0.696), 0.008, seg=6,
                  mat="zinc", smooth=None)
    lib.join("transfer_operating_arm", [arm, nut], asm=a)
    return a


# ======================================================================================
# propshafts (IPC p.206-207)
# ======================================================================================
UJ = 0.042          # flange face -> universal-joint centre
TUBE_R = 0.0255


def _yoke(name, C, zdir, xdir, kind, asm, mat="paint_chassis"):
    """U-joint yoke. Local Z points from the joint centre towards the yoke's own shaft/flange,
    the two ears sit on the local X axis."""
    M = _frame(C, zdir, xdir)
    hw = 0.0165
    pr = [(hw, 0.026), (-hw, 0.026)] + lib.arc2d(0, 0, hw, 180, 360, 12)
    obs = []
    for s in (-1, 1):
        obs.append(lib.prism(f"{name}_ear{s}", pr, "YZ", s * 0.0275, s * 0.0395, mat=mat,
                             bevel=0.0015))
    obs.append(lib.box(name + "_bridge", -0.0395, 0.0395, -hw, hw, 0.021, 0.032, mat=mat,
                       bevel=0.003))
    if kind == "flange":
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
                                                (0.0215, 0.048), (0.0215, 0.112), (0.0225, 0.112),
                                                (0.0225, 0.120), (0.0172, 0.120), (0.0172, 0.062),
                                                (0, 0.062)], axis=(0, 0, 1), seg=40, mat=mat))
        obs.append(lib.cyl(name + "_nipple", (0.0, 0.020, 0.070), (0.0, 0.028, 0.070), 0.003, seg=6,
                           mat=mat))
    for o in obs:
        _tf(o, M)
    return lib.join(name, obs, asm=asm)


def _spider(name, C, a1, a2, asm):
    C = Vector(C)
    obs = []
    for i, ax in enumerate((Vector(a1).normalized(), Vector(a2).normalized())):
        obs.append(lib.cyl(f"{name}_arm{i}", tuple(C - ax * 0.028), tuple(C + ax * 0.028), 0.0095,
                           seg=16, mat=ST))
        for s in (-1, 1):
            obs.append(lib.cyl(f"{name}_cup{i}{s}", tuple(C + ax * s * 0.0265),
                               tuple(C + ax * s * 0.0410), 0.0132, seg=20, edge=0.001, mat=BRG))
    obs.append(lib.sphere(name + "_c", tuple(C), 0.0145, seg=16, rings=8, mat=ST))
    return lib.join(name, obs, asm=asm)


def _propshaft(key, label, P0, n0, P1, n1, slip, info):
    """P0/P1: flange faces (transfer box / axle pinion); n0/n1: unit vectors from each
    flange face towards the shaft. slip = 'a' (sliding joint at P0) or 'b' (at P1)."""
    top = Asm(key, label, GRP, out=(0, 0, -1), info=info)
    P0, P1, n0, n1 = Vector(P0), Vector(P1), Vector(n0), Vector(n1)
    A, B = P0 + n0 * UJ, P1 + n1 * UJ
    side = Vector((0, 1, 0))
    ends = {"a": (A, n0, "transfer"), "b": (B, n1, "axle")}
    Es, ns, _ = ends[slip]
    Ew, nw, _ = ends["b" if slip == "a" else "a"]
    v = (Ew - Es).normalized()
    L = (Ew - Es).length
    w = v.cross(side).normalized()
    names = {"a": ("transfer box end", "tc"), "b": ("axle end", "ax")}
    for E, n, tag in ((A, n0, "a"), (B, n1, "b")):
        ru, sfx = names[tag]
        fa = Asm(f"{key}_flange_{sfx}", f"Flange yoke, {ru}", GRP, parent=top, out=tuple(-n))
        _yoke(f"{key}_flange_yoke_{sfx}", E, -n, side, "flange", fa)
        fp = _frame(E - n * UJ, -n, side)
        pts = [fp @ Vector((0.0375 * math.cos(math.radians(45 + 90 * k)),
                            0.0375 * math.sin(math.radians(45 + 90 * k)), -0.008))
               for k in range(4)]
        bolts(f"{key}_flange_nuts_{sfx}", pts, tuple(n), r=0.0075, h=0.007, washer=False, asm=fa)
        ua = Asm(f"{key}_uj_{sfx}", f"Universal joint spider, {ru}", GRP, parent=top,
                 out=(0, -1, 0), info={"Bearings": "4 needle roller, in cups"})
        _spider(f"{key}_spider_{sfx}", E, side, w, ua)
    # sliding joint
    sj = Asm(f"{key}_slip", "Sliding joint", GRP, parent=top, out=tuple(-v),
             info={"Purpose": "takes up shaft length changes with suspension travel"})
    _yoke(f"{key}_slip_yoke", Es, v, w, "slip", sj)
    gt = Asm(f"{key}_gaiter", "Sliding joint gaiter", GRP, parent=top,
             out=(0, 0, -1))
    pr = [(0.0170, 0.100), (0.0245, 0.100), (0.0245, 0.110)]
    nf = 5
    for k in range(nf):
        z = 0.112 + (0.166 - 0.112) * k / nf
        dz = (0.166 - 0.112) / nf
        pr += [(0.027, z), (0.0355, z + dz * 0.5)]
    pr += [(0.027, 0.166), (0.0225, 0.168), (0.0225, 0.178), (0.0160, 0.178)]
    lib.lathe(f"{key}_gaiter_boot", pr, origin=tuple(Es), axis=tuple(v), seg=40, mat="rubber",
              asm=gt, smooth=60)
    c0 = lib.lathe(f"{key}_clip0", [(0.0245, 0.102), (0.0255, 0.102), (0.0255, 0.108),
                                    (0.0245, 0.108)], origin=tuple(Es), axis=tuple(v), seg=32,
                   closed=True, mat="zinc")
    c1 = lib.lathe(f"{key}_clip1", [(0.0225, 0.170), (0.0235, 0.170), (0.0235, 0.176),
                                    (0.0225, 0.176)], origin=tuple(Es), axis=tuple(v), seg=32,
                   closed=True, mat="zinc")
    lib.join(f"{key}_gaiter_clips", [c0, c1], asm=gt)
    # shaft: splined stub + tube + weld yoke
    tube = lib.lathe(f"{key}_tube_body", [(0, 0.064), (0.0150, 0.064), (0.0150, 0.170),
                                          (0.0200, 0.174), (0.0235, 0.180), (TUBE_R, 0.186),
                                          (TUBE_R, L - 0.058), (0, L - 0.058)], origin=tuple(Es),
                     axis=tuple(v), seg=40, mat="paint_chassis")
    spl = toothed(f"{key}_tube_spl", tuple(Es + v * 0.066), tuple(v), 0.092, 16, 0.0148, 0.0170,
                  r_in=0.0140, square=True, mat=ST)
    wy = _yoke(f"{key}_weld_yoke", Ew, -v, w, "weld", None)
    bal = lib.box(f"{key}_balance", 0.0, 0.03, -0.008, 0.008, TUBE_R - 0.0005, TUBE_R + 0.002,
                  mat="paint_chassis", bevel=0.0005)
    _tf(bal, _frame(Es + v * (L * 0.55), w, v))
    lib.join(f"{key}_tube", [tube, spl, wy, bal], asm=top)
    return top


# ======================================================================================
def build():
    gb = Asm("trn_gearbox", "R380 gearbox", GRP, out=(0, 0, -1), info={
        "Type": "manual, 5 forward speeds and reverse",
        "Synchromesh": "on all gears",
        "Casing": "aluminium alloy",
    })
    _bellhousing(gb)
    _clutch_release(gb)
    _gearcase(gb)
    _centre_plate(gb)
    _ext_case(gb)
    _input_shaft(gb)
    _mainshaft(gb)
    _layshaft(gb)
    _selectors(gb)
    _gear_lever(gb)
    _mounts(gb)

    tc = Asm("trn_transfer", "LT230 transfer box", GRP, out=(0, 0, -1), info={
        "Type": "two-speed, permanent four-wheel drive",
        "Centre Differential": "manually lockable",
        "High Range": "1.41:1",
        "Low Range": "3.32:1",
    })
    # intermediate shaft axis from the pitch circles (input 27 / intermediate 36 / high 38)
    r_in, r_i, r_h = 27 * TC_M1 / 2, 36 * TC_M1 / 2, 38 * TC_M1 / 2
    pa, pb = circ_x((0.0, ZC), r_in + r_i, (YO, ZO), r_i + r_h)
    ci = pa if pa[1] < pb[1] else pb
    _tc_casing(tc, ci)
    ph = _tc_input(tc, ci)
    _tc_diff(tc, ci, ph)
    _tc_front(tc)
    _tc_rear(tc)
    _brake(tc)
    _transfer_lever(tc)

    _propshaft("trn_propshaft_F", "Front propeller shaft", S.P_TRANSFER_OUT_F, (-1, 0, 0),
               S.P_PINION_F, (1, 0, 0), "b", {
                   "Joints": "two universal joints (spider type)",
                   "Sliding Joint": "splined, under a rubber gaiter",
               })
    _propshaft("trn_propshaft_R", "Rear propeller shaft", S.P_TRANSFER_OUT_R, (1, 0, 0),
               S.P_PINION_R, (-1, 0, 0), "a", {
                   "Joints": "two universal joints (spider type)",
                   "Sliding Joint": "splined, under a rubber gaiter",
               })
