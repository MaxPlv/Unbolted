"""Transmission of the Defender 90 300Tdi: bell housing + clutch release, R380 five-speed
gearbox, LT230 transfer box, transmission brake, levers, mounts and both propshafts.

IPC p.173-188 (R380), 190-204 (LT230), 206-207 (propshafts), 441 (mountings).

Layout (world, metres):
    gearbox main axis   : X, at Y = 0, Z = S.Z_CRANK (0.69)
    layshaft            : 77 mm below the main axis
    LT230 output axis   : X, at Y = S.Y_DIFF (0.14), Z = 0.54
    LT230 intermediate  : solved from the gear pitch radii (between input and output)
    The transfer box functions (_tc_*, _brake) work in "bench" X coordinates, in which the
    rear output flange is at X = 1.500; build() moves the finished box by TC_DX.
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
mats.PALETTE.setdefault("trn_strainer", dict(color=(0.74, 0.68, 0.52), roughness=0.55))   # nylon
mats.PALETTE.setdefault("trn_blue", dict(color=(0.03, 0.11, 0.42), roughness=0.45))       # speedo pinion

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
X_EW = (1.056, 1.068)          # rear wall of the extension case (oil pump and seal sit on it)
M_C = 0.154 / 57               # transverse module, constant-mesh pair (22 + 35 teeth)
M_G = 0.154 / 58               # speed-gear pairs (teeth always add up to 58)
M_R = 0.0027                   # reverse train
HR = 0.30                      # helix of the reverse train (IPC p.184, 186: helical)
HX = 0.42                      # helix angle, rad

# casing outlines (y, z), sharp corners; filleted by prof()
P_MAIN = [(-0.082, 0.805), (0.082, 0.805), (0.100, 0.782), (0.100, 0.640),
          (0.074, 0.538), (-0.074, 0.538), (-0.100, 0.640), (-0.100, 0.782)]
# extension case: rear mating flange, and the case behind it without / with the raised roof
P_EF = [(-0.092, 0.786), (0.042, 0.786), (0.058, 0.748), (0.090, 0.712), (0.090, 0.642),
        (0.054, 0.626), (0.052, 0.548), (-0.062, 0.548), (-0.104, 0.625), (-0.104, 0.760)]
# transfer box casing: front plate and rear end
P_TC = [(-0.100, 0.785), (0.048, 0.790), (0.130, 0.735), (0.240, 0.640), (0.240, 0.470),
        (0.205, 0.436), (0.060, 0.436), (-0.060, 0.520), (-0.104, 0.610)]
P_TCR = [(-0.080, 0.765), (0.060, 0.775), (0.150, 0.715), (0.237, 0.630), (0.237, 0.473),
         (0.203, 0.439), (0.062, 0.439), (-0.045, 0.520), (-0.080, 0.600)]

# LT230 stations ---------------------------------------------------------------------
X_TC = (1.165, 1.360)          # main casing (front wall .. rear wall)
XD = 1.205                     # centre of the differential
TC_DX = S.P_TRANSFER_OUT_R[0] - 1.500      # bench -> car
XB_F = S.P_TRANSFER_OUT_F[0] - TC_DX       # front output flange face, bench
XB_R = 1.500                               # rear output flange face, bench
X_LOW = (1.254, 1.282)
X_HUB = (1.284, 1.310)
X_HIGH = (1.315, 1.338)
X_TIN = (1.256, 1.307)         # input gear: rim about a third of its length (IPC p.195)
X_TIM = (1.286, 1.307)         # the intermediate gear it drives; clear groove; second big gear
X_TIH = (1.315, 1.340)
Z_TIN = 26                     # teeth (IPC p.195)
TC_M1 = 0.112 / 36             # input 26 / intermediate 36 / high 38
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


def bolts(name, pts, axis, r=0.006, h=0.006, washer=True, mat="zinc", asm=None, shank=0.0,
          sr=0.0039):
    """Hex heads (with washers) at arbitrary points, one object. shank: visible length of the
    screw below the head (radius sr)."""
    q = Vector((0, 0, 1)).rotation_difference(Vector(axis).normalized()).to_matrix().to_4x4()
    bm = bmesh.new()
    for i, p in enumerate(pts):
        M = Matrix.Translation(Vector(p)) @ q @ Matrix.Rotation(0.5 * i, 4, "Z")
        res = bmesh.ops.create_cone(bm, cap_ends=True, segments=6, radius1=r, radius2=r, depth=h)
        bmesh.ops.transform(bm, matrix=M @ Matrix.Translation((0, 0, h / 2)), verts=res["verts"])
        if shank > 0:
            res = bmesh.ops.create_cone(bm, cap_ends=True, segments=12, radius1=sr, radius2=sr,
                                        depth=shank)
            bmesh.ops.transform(bm, matrix=M @ Matrix.Translation((0, 0, -shank / 2 + 0.0002)),
                                verts=res["verts"])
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


def polar(poly, cy, cz, n=96):
    """Radii of a star-shaped closed outline seen from (cy, cz) at n even angles from +Y."""
    out = []
    m = len(poly)
    for k in range(n):
        a = 2 * math.pi * k / n
        c, s = math.cos(a), math.sin(a)
        best = 0.0
        for i in range(m):
            ay, az = poly[i][0] - cy, poly[i][1] - cz
            by, bz = poly[(i + 1) % m][0] - cy, poly[(i + 1) % m][1] - cz
            ey, ez = by - ay, bz - az
            den = c * ez - s * ey
            if abs(den) < 1e-12:
                continue
            t = (ay * ez - az * ey) / den
            u = (ay * s - az * c) / den
            if t > best and -1e-6 <= u <= 1 + 1e-6:
                best = t
        out.append(best)
    return out


def smooth_ring(r, passes=2):
    n = len(r)
    for _ in range(passes):
        r = [(r[i - 1] + 2 * r[i] + r[(i + 1) % n]) / 4 for i in range(n)]
    return r


class Skin:
    """Cast casing wall lofted along X between polar outlines; also carries its ribs."""

    def __init__(self, cy, cz, stations):
        self.c = (cy, cz)
        self.st = stations              # [(x, [radii])], x rising
        self.n = len(stations[0][1])

    def radii(self, x):
        st = self.st
        if x <= st[0][0]:
            return st[0][1]
        for (xa, ra), (xb, rb) in zip(st[:-1], st[1:]):
            if x <= xb:
                t = (x - xa) / (xb - xa)
                return [p + (q - p) * t for p, q in zip(ra, rb)]
        return st[-1][1]

    def r(self, x, deg):
        rr = self.radii(x)
        f = (deg % 360.0) / 360.0 * self.n
        i = int(f) % self.n
        return rr[i] + (rr[(i + 1) % self.n] - rr[i]) * (f - int(f))

    def pt(self, x, deg, h=0.0):
        a, r = math.radians(deg), self.r(x, deg) + h
        return Vector((x, self.c[0] + r * math.cos(a), self.c[1] + r * math.sin(a)))

    def ring(self, x, h=0.0):
        cy, cz = self.c
        return [(x, cy + (r + h) * math.cos(2 * math.pi * k / self.n),
                 cz + (r + h) * math.sin(2 * math.pi * k / self.n))
                for k, r in enumerate(self.radii(x))]

    def outline(self, x, h=0.0):
        return [(p[1], p[2]) for p in self.ring(x, h)]

    def shell(self, name, wall=0.007, **kw):
        xs = [s[0] for s in self.st]
        o = [self.ring(x) for x in xs]
        i = [self.ring(x, -wall) for x in xs]
        return lib.loft(name, o + i[::-1] + [o[0]], cap=False, **kw)

    def hoop(self, name, x, h=0.006, t=0.006, **kw):
        kw.setdefault("mat", ALU)
        a, b = x - t / 2, x + t / 2
        q = [self.ring(a, -0.003), self.ring(a, h - 0.001), self.ring(a + 0.001, h),
             self.ring(b - 0.001, h), self.ring(b, h - 0.001), self.ring(b, -0.003)]
        return lib.loft(name, q + [q[0]], cap=False, **kw)

    def rib(self, name, path, h=0.007, t=0.006, **kw):
        """Rib standing on the wall; path = [(x, deg[, height])], followed along the surface."""
        kw.setdefault("mat", ALU)
        kw.setdefault("bevel", 0.0012)
        pp = []
        for (p, q) in zip(path[:-1], path[1:]):
            k = max(2, int(abs(q[0] - p[0]) / 0.012 + abs(q[1] - p[1]) / 5.0) + 1)
            for j in range(k):
                f = j / k
                hp, hq = (p[2] if len(p) > 2 else h), (q[2] if len(q) > 2 else h)
                pp.append((p[0] + (q[0] - p[0]) * f, p[1] + (q[1] - p[1]) * f, hp + (hq - hp) * f))
        e = path[-1]
        pp.append((e[0], e[1], e[2] if len(e) > 2 else h))
        C = [self.pt(x, d) for x, d, _ in pp]
        secs = []
        for i, (x, d, hh) in enumerate(pp):
            tg = (C[min(i + 1, len(C) - 1)] - C[max(i - 1, 0)]).normalized()
            a = math.radians(d)
            nr = Vector((0, math.cos(a), math.sin(a)))
            sd = tg.cross(nr).normalized()
            lo, hi = C[i] - nr * 0.004, C[i] + nr * hh
            secs.append([tuple(lo - sd * t / 2), tuple(lo + sd * t / 2),
                         tuple(hi + sd * t * 0.4), tuple(hi - sd * t * 0.4)])
        return lib.loft(name, secs, **kw)


def gear_shift(ph, helix, dx, zt, m):
    """Phase that a helical gear must have at its own mid plane to run in line with the same
    teeth given at a plane dx further on."""
    rp = zt * m / 2
    return ph - math.tan(helix) * dx / rp / (2 * math.pi / zt)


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


def speed_gear(name, xr, zt, m, helix, bore, side, r_dog, asm, phase=0.0, y=0.0, z=ZC,
               triple=False):
    """Free-running speed gear with its dog-tooth ring and synchro cone on `side` (+1 / -1).
    triple: slimmer cone, under the three rings of a multi-cone synchroniser."""
    x0, x1 = xr
    g = gear(name + "_g", x0, x1, y, z, zt, m, helix=helix, bore=bore, phase=phase)
    xe = x1 if side > 0 else x0
    d0, d1, c1 = xe + side * 0.0015, xe + side * 0.0085, xe + side * 0.0145
    dog = dog_teeth(name + "_dog", d0, d1, r_dog, bore, y, z)
    neck = xring(name + "_neck", xe - side * 0.001, d0 + side * 0.001, r_dog - 0.0035, bore, y, z,
                 mat=GEAR)
    xa, xb = (d1, c1) if side > 0 else (c1, d1)
    ca, cb = (0.0128, 0.0145) if triple else (0.0077, 0.0092)
    ra_, rb_ = (r_dog - ca, r_dog - cb) if side > 0 else (r_dog - cb, r_dog - ca)
    cone = xlathe(name + "_cone", [(bore, xa), (ra_, xa), (rb_, xb), (bore, xb)], y, z, closed=True,
                  seg=40, mat=GEAR)
    return lib.join(name, [g, dog, neck, cone], asm=asm)


def synchro(key, label, parent, xc, r_hub, r_shaft, out, triple=(), rev_teeth=False):
    """Synchro unit: splined hub with three shift plates, sliding sleeve with fork groove, brass
    baulk rings. triple: sides (-1 / +1) with a middle and an inner ring as well (IPC p.182-183);
    rev_teeth: the 1st/2nd sleeve, helical reverse teeth on one half and the groove on the other."""
    a = Asm(key, label, GRP, parent=parent, out=out)
    zt = max(8, int(2 * math.pi * r_hub / 0.0042))
    hub = toothed(key + "_h", (xc - 0.009, 0, ZC), AX, 0.018, zt, r_hub - 0.0022, r_hub,
                  r_in=r_shaft, square=True, mat=ST)
    sp = []
    for k in range(3):
        b = lib.box(f"{key}_p{k}", xc - 0.0095, xc + 0.0095, -0.0035, 0.0035, ZC + r_hub - 0.004,
                    ZC + r_hub + 0.0001, mat=BRG, bevel=0.0006)
        sp.append(_rotx(b, 30 + 120 * k))
    lib.join(key + "_hub", [hub] + sp, asm=a)
    ro, rb = r_hub + 0.010, r_hub + 0.0002
    if rev_teeth:
        sl = [(rb, xc - 0.014), (ro - 0.001, xc - 0.014), (ro, xc - 0.013), (ro, xc - 0.0105),
              (ro - 0.0045, xc - 0.0105), (ro - 0.0045, xc - 0.0045), (ro, xc - 0.0045),
              (ro, xc - 0.0005), (rb + 0.0045, xc), (rb + 0.0045, xc + 0.0135), (rb, xc + 0.014)]
        s0 = xlathe(key + "_s", sl, closed=True, seg=56, mat=GEAR)
        s1 = toothed(key + "_rt", (xc - 0.0002, 0, ZC), AX, 0.0140, 38, r_hub + 0.0060,
                     r_hub + 0.0125, r_in=rb + 0.004, helix=HR, mat=GEAR)
        lib.join(key + "_sleeve", [s0, s1], asm=a)
    else:
        sl = [(rb, xc - 0.014), (ro - 0.001, xc - 0.014), (ro, xc - 0.013),
              (ro, xc - 0.0045), (ro - 0.0045, xc - 0.0045), (ro - 0.0045, xc + 0.0045),
              (ro, xc + 0.0045), (ro, xc + 0.013), (ro - 0.001, xc + 0.014), (rb, xc + 0.014)]
        xlathe(key + "_sleeve", sl, closed=True, seg=56, mat=GEAR, asm=a)
    for s, nm in ((-1, "a"), (1, "b")):
        xa = xc + s * 0.0095
        xb = xc + s * 0.0155
        toothed(key + "_baulk_" + nm, (min(xa, xb), 0, ZC), AX, 0.006, zt, r_hub - 0.0022, r_hub,
                r_in=r_hub - 0.0075, square=True, mat="brass", asm=a)
        if s in triple:
            xring(f"{key}_middle_ring_{nm}", xc + s * 0.0098, xc + s * 0.0158, r_hub - 0.0077,
                  r_hub - 0.0100, mat=BRG, asm=a)
            xring(f"{key}_inner_ring_{nm}", xc + s * 0.0101, xc + s * 0.0155, r_hub - 0.0102,
                  r_hub - 0.0126, mat="brass", asm=a)
    return a


def needle_cage(name, x0, x1, r_in, r_out, y=0.0, z=ZC, asm=None):
    """Caged needle roller: two end rings and the needles between them."""
    w = 0.0022
    rm, rr = (r_in + r_out) / 2, (r_out - r_in) / 2
    obs = [xring(name + "_a", x0, x0 + w, r_out - 0.0002, r_in + 0.0002, y, z, mat=STD),
           xring(name + "_b", x1 - w, x1, r_out - 0.0002, r_in + 0.0002, y, z, mat=STD)]
    n = int(2 * math.pi * rm / (rr * 3.4))
    for k in range(n):
        a = 2 * math.pi * k / n
        obs.append(xcyl(f"{name}_n{k}", x0 + w * 0.8, x1 - w * 0.8, rr, y + rm * math.cos(a),
                        z + rm * math.sin(a), seg=8, mat=BRG))
    return lib.join(name, obs, asm=asm)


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
P_STARTER = (0.165, 0.655)                 # lobe of the flange, car's right (p.173, 179)
P_PINION = (-0.165, 0.655)                 # starter nose of engine.py, car's left (p.171)
P_SLAVE = (-0.183, 0.598)                  # slave cylinder axis: low on the car's left (p.173, 179)
_dl = math.hypot(P_SLAVE[0], P_SLAVE[1] - ZC)
D_FORK = (P_SLAVE[0] / _dl, (P_SLAVE[1] - ZC) / _dl)      # bearing -> push rod
P_FCOVER = [(-0.028, ZC + 0.047), (0.028, ZC + 0.047), (0.048, ZC + 0.026), (0.049, ZC - 0.030),
            (0.044, ZL - 0.006), (0.028, ZL - 0.036), (-0.028, ZL - 0.036), (-0.044, ZL - 0.006),
            (-0.049, ZC - 0.030), (-0.048, ZC + 0.026)]


def _fk(u, v):
    """Fork frame (u along the lever from the bearing, v across) -> (y, z)."""
    dy, dz = D_FORK
    return (dy * u - dz * v, ZC + dz * u + dy * v)


def _bell_ring(R, lobe, flat, n=144):
    """Circle with the starter lobe (radius lobe, 0 = none) and a flat bottom."""
    sy, sz = P_STARTER[0], P_STARTER[1] - ZC
    out = []
    for k in range(n):
        a = 2 * math.pi * k / n
        c, s = math.cos(a), math.sin(a)
        r = R
        if s < -1e-6:
            r = min(r, flat / -s)
        if lobe > 0:
            b = sy * c + sz * s
            q = b * b - (sy * sy + sz * sz - lobe * lobe)
            if q > 0 and b > 0:
                r = max(r, b + math.sqrt(q))
        out.append(r)
    return smooth_ring(out, 3)


def _bellhousing(gb):
    a = Asm("trn_bellhousing", "Bell housing", GRP, parent=gb, out=(-1, 0, 0), info={
        "Material": "aluminium alloy",
        "Purpose": "encloses flywheel and clutch, joins gearbox to engine",
    })
    x0, x1 = S.X_ENGINE_REAR, S.X_BELLHOUSING_REAR
    n = 144
    rear = polar(prof(P_MAIN, 0.004), 0, ZC, n)
    mid = [0.62 * p + 0.38 * q for p, q in zip(_bell_ring(0.168, 0, 0.166), rear)]
    sk = Skin(0, ZC, [(x0 + 0.0008, _bell_ring(0.177, 0.045, 0.172)),
                      (0.462, _bell_ring(0.171, 0.043, 0.170)),
                      (0.476, _bell_ring(0.168, 0.030, 0.168)),
                      (0.492, _bell_ring(0.165, 0, 0.167)),
                      (0.550, mid), (0.590, rear)])
    wall = sk.shell("bh_wall", 0.0075, mat=ALU)
    sy, sz = P_SLAVE
    window = lib.prism("cut", [_fk(0.095, -0.024), _fk(0.232, -0.0155), _fk(0.232, 0.0155),
                               _fk(0.095, 0.024)], "YZ", 0.515, 0.553)
    lib.boolean_cut(wall, [window])
    obs = [wall]
    # engine flange: circle with the starter lobe and the flat bottom
    fo = Skin(0, ZC, [(x0, _bell_ring(0.190, 0.055, 0.181))])
    obs.append(lib.prism("bh_flange", fo.outline(x0), "YZ", x0, x0 + 0.012,
                         holes=[sk.outline(x0 + 0.0008, -0.0068)], mat=ALU, bevel=0.0015))
    # rear wall, open for the front cover of the gearbox
    obs.append(lib.prism("bh_rear", prof(P_MAIN, 0.006), "YZ", 0.589, x1,
                         holes=[prof(P_FCOVER, 0.0025, r=0.010)], mat=ALU, bevel=0.0015))
    # ribs: long ones, diagonals that make the triangular pockets, short stubs, hoops
    xe = 0.588
    for k, d in enumerate((38, 64, 92, 122, 148, 172, 232, 250, 290, 312, 338, 12)):
        xs = 0.480 if d in (338, 12) else x0 + 0.010
        obs.append(sk.rib(f"bh_long{k}", [(xs, d, 0.0100), (0.500, d, 0.0085), (xe, d, 0.0055)],
                          t=0.0065))
    for k, (p, q) in enumerate((((0.432, 64), (0.540, 38)), ((0.540, 64), (xe, 92)),
                                ((0.432, 122), (0.545, 92)), ((0.440, 148), (0.560, 122)),
                                ((0.560, 148), (xe, 172)), ((0.440, 172), (0.530, 148)),
                                ((0.440, 312), (0.550, 338)), ((0.432, 312), (0.540, 290)),
                                ((0.500, 12), (0.575, 38)))):
        obs.append(sk.rib(f"bh_diag{k}", [(p[0], p[1], 0.008), (q[0], q[1], 0.006)], t=0.0055))
    for k, (x, d0, d1) in enumerate(((0.545, 38, 172), (0.500, 64, 122), (0.545, 232, 338))):
        obs.append(sk.rib(f"bh_arc{k}", [(x, d0, 0.007), (x, d1, 0.007)], t=0.0055))
    # ribs inside, seen when the engine is off
    for k, d in enumerate((50, 80, 110, 135, 160, 180, 235, 255, 285, 305, 330)):
        p0, p1 = sk.pt(0.478, d, -0.0085), sk.pt(0.586, d, -0.0085)
        obs.append(lib.tube(f"bh_in{k}", [tuple(p0), tuple(p1)], 0.0048, seg=10, mat=ALU))
    # flange bosses under the nuts
    angs = [26, 48, 70, 92, 114, 136, 160, 184, 230, 252, 288, 310, 347]
    pts = [fo.pt(x0 + 0.012, d, -0.0100) for d in angs]
    for k, p in enumerate(pts):
        obs.append(lib.cyl(f"bh_boss{k}", (x0 + 0.004, p.y, p.z), (x0 + 0.017, p.y, p.z), 0.0118,
                           seg=20, edge=0.001, mat=ALU))
    # domed boss on top, foot at the bottom left, drain boss
    t = sk.pt(0.566, 92)
    obs.append(lib.sphere("bh_dome", (0.566, t.y, t.z - 0.004), 0.017, seg=24, rings=12, mat=ALU))
    obs.append(lib.box("bh_foot", x0, x0 + 0.022, -0.086, -0.040, ZC - 0.188, ZC - 0.160, mat=ALU,
                       bevel=0.003))
    zb = ZC - 0.167
    obs.append(lib.cyl("bh_plug_boss", (0.505, 0.012, zb + 0.004), (0.505, 0.012, zb - 0.007), 0.012,
                       seg=20, mat=ALU))
    # slave-cylinder boss: a tube on the left side with a two-bolt face towards the engine
    bs = xring("bh_slave_tube", 0.4995, 0.5630, 0.0265, 0.0200, sy, sz, seg=40, mat=ALU)
    lib.boolean_cut(bs, [lib.prism("cut", [_fk(0.150, -0.0155), _fk(0.205, -0.0155),
                                           _fk(0.205, 0.0155), _fk(0.150, 0.0155)], "YZ", 0.515,
                                   0.553)])
    obs.append(bs)
    obs.append(lib.sphere("bh_slave_end", (0.5600, sy, sz), 0.0258, seg=28, rings=12,
                          scale=(0.45, 1, 1), mat=ALU))
    fv = [(sy, sz + 0.040, 0.011), (sy + 0.027, sz + 0.012, 0.012), (sy + 0.027, sz - 0.012, 0.012),
          (sy, sz - 0.040, 0.011), (sy - 0.027, sz - 0.012, 0.012), (sy - 0.027, sz + 0.012, 0.012)]
    obs.append(lib.prism("bh_slave_face", lib.fillet2d(fv, 0.011, 5), "YZ", 0.4990, 0.5110,
                         holes=[circ(sy, sz, 0.0200, 28)], mat=ALU, bevel=0.0012))
    for k, (v, w) in enumerate(((0.018, 0.5), (-0.018, 0.5))):
        q0, q1 = _fk(0.150, v), _fk(0.195, v)
        ty, tz = -D_FORK[1] * 0.003, D_FORK[0] * 0.003
        obs.append(lib.prism(f"bh_slave_web{k}", [(q0[0] - ty, q0[1] - tz), (q0[0] + ty, q0[1] + tz),
                                                  (q1[0] + ty, q1[1] + tz), (q1[0] - ty, q1[1] - tz)],
                             "YZ", 0.505, 0.560, mat=ALU, bevel=0.001, bevel_seg=1))
    # pocket for the starter nose, which reaches past the flywheel housing (engine.py)
    ny, nz = P_PINION

    def nose():
        return lib.cyl("cut", (0.400, ny, nz), (0.4355, ny, nz), 0.0190, seg=32)

    lib.boolean_cut(wall, [nose()])
    lib.boolean_cut(obs[1], [nose()])
    pk = lib.cyl("bh_nose", (0.4240, ny, nz), (0.4395, ny, nz), 0.0245, seg=36, edge=0.0025, mat=ALU)
    lib.boolean_cut(pk, [nose(), lib.cyl("cut", (0.400, 0, ZC), (0.470, 0, ZC), 0.1680, seg=96)])
    obs.append(pk)
    lib.join("bell_housing", obs, asm=a)
    N = [tuple(p + Vector((0.005, 0, 0))) for p in pts]
    bolts("bell_housing_nuts", [N[k] for k in (0, 1, 2, 3, 4, 5, 6, 7, 12)], (1, 0, 0), r=0.0082,
          h=0.0085, asm=a)
    bolts("bell_housing_bolts", [N[k] for k in (8, 9, 10, 11)], (1, 0, 0), r=0.0078, h=0.0065, asm=a)
    # six M12 screws from inside, bell housing to gear case
    bolts("bell_housing_inner_bolts",
          [(0.589, s * y, z) for s in (-1, 1) for y, z in ((0.074, 0.772), (0.086, 0.700),
                                                            (0.056, 0.556))],
          (-1, 0, 0), r=0.0088, h=0.0075, asm=a)
    lib.cyl("bell_housing_wading_plug", (0.505, 0.012, zb - 0.007), (0.505, 0.012, zb - 0.013),
            0.0075, seg=6, mat="brass", asm=a, smooth=None)
    for k, d in enumerate((60, 240)):
        p = fo.pt(x0, d, -0.0085)
        lib.cyl(f"bell_housing_dowel_{k}", (x0 - 0.0015, p.y, p.z), (x0 + 0.010, p.y, p.z), 0.0045,
                seg=14, edge=0.0008, mat=ST, asm=a)
    return a


def _clutch_release(gb):
    a = Asm("trn_clutch_release", "Clutch release mechanism", GRP, parent=gb, out=(-1, 0, 0),
            info={"Operation": "hydraulic", "Type": "fork with release bearing"})
    # sleeve, arm and ball post are one casting (IPC p.174 pos.1)
    gd = Asm("trn_release_guide", "Release bearing sleeve", GRP, parent=a, out=(-1, 0, 0), info={
        "Construction": "one casting with the pivot post of the fork"})
    tb = xlathe("rg_tube", [(0.0165, 0.516), (0.0205, 0.516), (0.0205, 0.574), (0.0245, 0.579),
                            (0.0245, 0.5885), (0.0165, 0.5885)], closed=True, seg=40, mat=ALU)
    arm = lib.prism("rg_arm", [_fk(0.018, -0.014), _fk(0.070, -0.0105), _fk(0.094, -0.007),
                               _fk(0.094, 0.007), _fk(0.070, 0.0105), _fk(0.018, 0.014)], "YZ",
                    0.571, 0.5835, mat=ALU, bevel=0.002)
    rb = lib.prism("rg_arm_rib", [_fk(0.022, -0.003), _fk(0.084, -0.003), _fk(0.084, 0.003),
                                  _fk(0.022, 0.003)], "YZ", 0.561, 0.573, mat=ALU, bevel=0.0015)
    ears = lib.prism("rg_ears", lib.fillet2d([(*_fk(0.012, -0.045), 0.009), (*_fk(0.012, 0.045), 0.009),
                                              (*_fk(-0.012, 0.045), 0.009),
                                              (*_fk(-0.012, -0.045), 0.009)], 0.009, 5), "YZ", 0.5815,
                     0.5885, holes=[circ(0, ZC, 0.0200, 32)], mat=ALU, bevel=0.001, bevel_seg=1)
    py, pz = _fk(0.082, 0)
    post = lib.cyl("rg_post", (0.575, py, pz), (0.5405, py, pz), 0.0065, seg=20, mat=ALU)
    lib.join("release_guide_casting", [tb, arm, rb, ears, post], asm=gd)
    lib.sphere("release_fork_pivot", (0.5370, py, pz), 0.0072, seg=20, rings=10, mat=ST, asm=gd)
    bolts("release_guide_bolts", [(0.5815, *_fk(0, s * 0.036)) for s in (-1, 1)], (-1, 0, 0),
          r=0.0058, h=0.0055, asm=gd)
    # release bearing with its squared carrier
    rbg = Asm("trn_release_bearing", "Release bearing", GRP, parent=a, out=(-1, 0, 0))
    b = bearing("rel_brg", 0.5085, 0.5215, 0, ZC, 0.034, 0.0235)
    car = xlathe("rel_carrier", [(0.0208, 0.5100), (0.0235, 0.5100), (0.0235, 0.5210),
                                 (0.0380, 0.5210), (0.0380, 0.5240), (0.0250, 0.5240),
                                 (0.0250, 0.5380), (0.0208, 0.5380)], closed=True, seg=40, mat=STD)
    ck = [lib.prism(f"rel_cheek{s}", [_fk(-0.014, s * 0.0235), _fk(0.014, s * 0.0235),
                                      _fk(0.014, s * 0.0262), _fk(-0.014, s * 0.0262)], "YZ", 0.5235,
                    0.5370, mat=STD, bevel=0.0006, bevel_seg=1) for s in (-1, 1)]
    lib.join("release_bearing", [b, car] + ck, asm=rbg)
    # pressed lever: forked end on the bearing, ball socket in the middle, narrow push-rod end
    fk = Asm("trn_release_fork", "Clutch release fork", GRP, parent=a, out=(-1, 0, 0),
             info={"Construction": "steel pressing"})
    up = [(-0.020, -0.0420), (0.022, -0.0430), (0.062, -0.030), (0.186, -0.0115), (0.212, -0.0105),
          (0.212, 0.0105), (0.186, 0.0115), (0.062, 0.030), (0.022, 0.0430), (-0.020, 0.0420),
          (-0.020, 0.0275)] + lib.arc2d(0, 0, 0.0275, 118, -118, 24) + [(-0.020, -0.0275)]
    out = [_fk(u, v) for u, v in up]
    lever = lib.prism("rel_lever", out, "YZ", 0.5275, 0.5305,
                      holes=[circ(*_fk(0.140, 0), 0.0065, 20), circ(py, pz, 0.0050, 20)],
                      mat=STD, bevel=0.0008, bevel_seg=1)
    outer = [_fk(u, v) for u, v in up[:10]]
    inner = [_fk(u, v) for u, v in ((-0.030, 0.0390), (0.020, 0.0398), (0.060, 0.0268),
                                    (0.186, 0.0085), (0.2090, 0.0078), (0.2090, -0.0078),
                                    (0.186, -0.0085), (0.060, -0.0268), (0.020, -0.0398),
                                    (-0.030, -0.0390))]
    inner[0], inner[-1] = _fk(-0.020, 0.0390), _fk(-0.020, -0.0390)
    rim = lib.prism("rel_rim", outer + inner, "YZ", 0.5290, 0.5400, mat=STD, bevel=0.0007, bevel_seg=1)
    sock = xlathe("rel_socket", [(0.0085, 0.5300), (0.0125, 0.5300), (0.0100, 0.5400),
                                 (0.0076, 0.5400)], py, pz, seg=28, closed=True, mat=STD)
    lib.join("release_fork", [lever, rim, sock], asm=fk)
    pads = []
    for s in (-1, 1):
        y, z = _fk(0, s * 0.0325)
        pads.append(lib.cyl(f"rel_pin{s}", (0.5262, y, z), (0.5345, y, z), 0.0050, seg=16, mat=ST))
        q = [_fk(-0.009, s * 0.0275), _fk(0.009, s * 0.0275), _fk(0.009, s * 0.0375),
             _fk(-0.009, s * 0.0375)]
        pads.append(lib.prism(f"rel_pad{s}", q, "YZ", 0.5243, 0.5273, mat="brass", bevel=0.001, bevel_seg=1))
    lib.join("release_fork_slipper_pads", pads, asm=fk)
    st = [(0.5405, *_fk(0.066, 0.014)), (0.5425, *_fk(0.074, 0.0095)), (0.5425, *_fk(0.090, 0.0095)),
          (0.5425, *_fk(0.0965, 0.0)), (0.5425, *_fk(0.090, -0.0095)), (0.5425, *_fk(0.074, -0.0095)),
          (0.5405, *_fk(0.066, -0.014))]
    lib.tube("release_fork_staple", st, 0.0013, seg=8, fillet=0.004, fillet_n=4, mat=ST, asm=fk)
    sy, sz = P_SLAVE
    lib.prism("release_fork_pushrod_clip",
              [_fk(0.198, -0.007), _fk(0.2095, -0.007), _fk(0.2095, 0.007), _fk(0.198, 0.007)], "YZ",
              0.5305, 0.5318, mat=ST, bevel=0.0004, bevel_seg=1, asm=fk)
    # slave cylinder in front of the boss, push rod towards the rear (IPC p.174, 179)
    sl = Asm("trn_clutch_slave", "Clutch slave cylinder", GRP, parent=a, out=(-1, -0.6, 0),
             info={"Location": "outside the bell housing, low on the left"})
    body = xlathe("slave_body", [(0, 0.4385), (0.0150, 0.4385), (0.0175, 0.4410), (0.0195, 0.4470),
                                 (0.0195, 0.4900), (0.0205, 0.4915), (0.0205, 0.4990),
                                 (0.0195, 0.4990), (0.0195, 0.5090), (0.0130, 0.5090),
                                 (0.0130, 0.4800), (0, 0.4800)], sy, sz, seg=36, mat=ALU)
    fl = lib.prism("slave_flange", lib.fillet2d([(sy, sz - 0.040, 0.010), (sy + 0.024, sz - 0.011),
                                                 (sy + 0.024, sz + 0.011), (sy, sz + 0.040, 0.010),
                                                 (sy - 0.024, sz + 0.011), (sy - 0.024, sz - 0.011)],
                                                0.010, 5), "YZ", 0.4915, 0.4988, mat=ALU, bevel=0.0012)
    bb = lib.cyl("slave_bleed_boss", (0.4500, sy, sz + 0.012), (0.4500, sy, sz + 0.0235), 0.0072,
                 seg=18, mat=ALU)
    ub = lib.cyl("slave_union_boss", (0.4500, sy - 0.010, sz), (0.4500, sy - 0.0235, sz), 0.0085,
                 seg=18, mat=ALU)
    lib.join("slave_cylinder", [body, fl, bb, ub], asm=sl)
    bolts("slave_cylinder_bolts", [(0.4915, sy, sz - 0.029), (0.4915, sy, sz + 0.029)], (-1, 0, 0),
          r=0.0062, h=0.0060, asm=sl)
    rod = lib.cyl("slave_rod", (0.4840, sy, sz), (0.5265, sy, sz), 0.0038, seg=14, mat=ST)
    tip = lib.sphere("slave_rod_ball", (0.5268, sy, sz), 0.0056, seg=16, rings=8, mat=ST)
    lib.join("slave_pushrod", [rod, tip], asm=sl)
    lib.lathe("slave_dust_cover", [(0.0040, 0.0), (0.0062, 0.0), (0.0068, 0.004), (0.0110, 0.006),
                                   (0.0090, 0.009), (0.0135, 0.011), (0.0135, 0.0155), (0.0040, 0.0155)],
              origin=(0.5160, sy, sz), axis=(-1, 0, 0), seg=28, closed=True, mat="rubber", asm=sl)
    lib.cyl("slave_bleed_screw", (0.4500, sy, sz + 0.0230), (0.4500, sy, sz + 0.0330), 0.0040, seg=6,
            mat="zinc", smooth=None, asm=sl)
    lib.cyl("slave_bleed_cap", (0.4500, sy, sz + 0.0305), (0.4500, sy, sz + 0.0400), 0.0052, seg=16,
            edge=0.0012, mat="rubber", asm=sl)
    lib.cyl("slave_union", (0.4500, sy - 0.0235, sz), (0.4500, sy - 0.0345, sz), 0.0062, seg=6,
            mat="zinc", smooth=None, asm=sl)
    return a


# ======================================================================================
# R380 casings (IPC p.175-181)
# ======================================================================================
def _lug_pts():
    """Bolt positions of the gearcase / centre plate / extension case joint."""
    return along(prof(P_MAIN, 0.004), 10, 0.3)


def _gearcase(gb):
    a = Asm("trn_gearcase", "Main gear case", GRP, parent=gb, out=(-1, 0, 0), info={
        "Material": "aluminium alloy",
        "Contains": "input shaft, mainshaft and layshaft, 1st-4th gears",
    })
    xa, xb = S.X_BELLHOUSING_REAR, X_CP[0]
    n = 120
    half = [(0.0, 0.819), (0.050, 0.8135), (0.086, 0.792), (0.103, 0.735), (0.105, 0.665),
            (0.092, 0.590), (0.076, 0.546), (0.052, 0.533)]
    barrel = half + [(-y, z) for y, z in half[:0:-1]]
    rb = smooth_ring(polar(barrel, 0, 0.675, n), 8)
    re = polar(prof(P_MAIN), 0, 0.675, n)
    rs = [max(p, q) if 200 < 3 * k < 340 else p for k, (p, q) in enumerate(zip(rb, re))]
    sk = Skin(0, 0.675, [(xa + 0.010, [min(p, q + 0.002) for p, q in zip(rs, re)]), (xa + 0.045, rs),
                         (xb - 0.040, rs), (xb - 0.008, [q + 0.001 for q in re])])
    obs = [sk.shell("gc_barrel", 0.0075, mat=ALU)]
    obs.append(lib.prism("gc_front", prof(P_MAIN, 0.007), "YZ", xa, xa + 0.013,
                         holes=[circ(0, ZC, 0.0363, 40), circ(0, ZL, 0.0273, 32)], mat=ALU,
                         bevel=0.002))
    obs.append(lib.prism("gc_rear_flange", prof(P_MAIN, 0.010), "YZ", xb - 0.012, xb,
                         holes=[prof(P_MAIN, -0.008)], mat=ALU, bevel=0.002))
    # grid of ribs: hoops and longitudinals
    for i, x in enumerate((0.652, 0.700, 0.750, 0.798)):
        obs.append(sk.hoop(f"gc_hoop{i}", x, 0.0065, 0.0055))
    for i, d in enumerate((18, 38, 142, 162, 200, 218, 322, 340, 0, 180, 238, 302)):
        obs.append(sk.rib(f"gc_long{i}", [(xa + 0.011, d), (xb - 0.010, d)], h=0.0065, t=0.0055))
    # two machined pads across the top, with cored pockets
    for i, (p0, p1) in enumerate(((0.634, 0.670), (0.786, 0.822))):
        pad = lib.box(f"gc_pad{i}", p0, p1, -0.062, 0.062, 0.796, 0.8255, mat=ALU, bevel=0.002)
        cuts = [lib.box("cut", p0 + 0.006, p1 - 0.006, y0, y1, 0.8165, 0.84, bevel=0.0)
                for y0, y1 in ((-0.054, -0.023), (-0.017, 0.017), (0.023, 0.054))]
        obs.append(lib.boolean_cut(pad, cuts))
    obs.append(lib.cyl("gc_top_boss", (0.728, 0, 0.812), (0.728, 0, 0.8265), 0.012, seg=22, edge=0.001,
                       mat=ALU))
    for i, (y, z) in enumerate(_lug_pts()):
        obs.append(lib.cyl(f"gc_lug{i}", (xb - 0.026, y, z), (xb - 0.0006, y, z), 0.0095, seg=18,
                           edge=0.0008, mat=ALU))
        obs.append(lib.cyl(f"gc_flug{i}", (xa + 0.0006, y, z), (xa + 0.020, y, z), 0.0090, seg=18,
                           mat=ALU))
    # plug bosses
    obs.append(lib.cyl("gc_drain_boss", (0.725, 0, 0.545), (0.725, 0, 0.5265), 0.0165, seg=24,
                       mat=ALU))
    obs.append(lib.cyl("gc_fill_boss", (0.725, -0.098, 0.672), (0.725, -0.1135, 0.672), 0.0165,
                       seg=24, mat=ALU))
    lib.join("gearcase", obs, asm=a)
    for nm, p, q in (("drain", (0.725, 0, 0.5265), (0, 0, -1)), ("filler", (0.725, -0.1135, 0.672),
                                                                (0, -1, 0))):
        p, q = Vector(p), Vector(q)
        w = lib.cyl("pl_w", p, p + q * 0.0018, 0.0140, seg=24, mat="copper")
        h = lib.cyl("pl_h", p + q * 0.0018, p + q * 0.0100, 0.0105, seg=6, mat="zinc", smooth=None)
        t = lib.cyl("pl_t", p - q * 0.0100, p, 0.0085, seg=18, mat="zinc")
        lib.join(f"gearcase_{nm}_plug", [w, h, t], asm=a)
    # front cover: tall plate over the input and the layshaft bores, six M8 screws (IPC p.181)
    fc = Asm("trn_front_cover", "Gearbox front cover", GRP, parent=a, out=(-1, 0, 0), info={
        "Covers": "input shaft and layshaft bearings"})
    pl = lib.prism("fc_plate", prof(P_FCOVER, 0, r=0.010), "YZ", 0.5900, xa,
                   holes=[circ(0, ZC, 0.0257, 40)], mat=ALU, bevel=0.0012)
    lip = xring("fc_lip", 0.5888, 0.5925, 0.0290, 0.0172, mat=ALU)
    cap = xcyl("fc_cap", 0.5885, 0.5905, 0.0260, 0, ZL, seg=36, edge=0.0006, mat=ALU)
    lib.join("gearcase_front_cover", [pl, lip, cap], asm=fc)
    bolts("gearcase_front_cover_bolts",
          [(0.5900, s * y, z) for s in (-1, 1) for y, z in ((0.0335, ZC + 0.0335), (0.0415, ZC - 0.030),
                                                            (0.0265, ZL - 0.0275))],
          (-1, 0, 0), r=0.0053, h=0.0048, asm=fc)
    xring("input_shaft_oil_seal", 0.5930, 0.5998, 0.0255, 0.0152, mat="rubber", asm=fc)
    return a


def _centre_plate(gb):
    a = Asm("trn_centre_plate", "Centre plate", GRP, parent=gb, out=(0, 0, -1), info={
        "Purpose": "carries the mainshaft and layshaft bearings",
    })
    ci = _rev_centre()
    pl = lib.prism("cp_plate", prof(P_MAIN, 0.011), "YZ", X_CP[0], X_CP[1],
                   holes=[circ(0, ZC, 0.0403, 40), circ(0, ZL, 0.0313, 36), circ(0, 0.776, 0.0086, 20),
                          circ(ci[0], ci[1], 0.0050, 20)], mat=ALU, bevel=0.002)
    lugs = [lib.cyl(f"cp_lug{i}", (X_CP[0] + 0.0006, y, z), (X_CP[1] - 0.0006, y, z), 0.0095, seg=18,
                    mat=ALU) for i, (y, z) in enumerate(_lug_pts())]
    bs = lib.cyl("cp_boss", (0.858, -0.040, 0.806), (0.858, -0.040, 0.8195), 0.0095, seg=20, mat=ALU)
    lib.join("centre_plate", [pl, bs] + lugs, asm=a)
    for k, (y, z) in enumerate(((0.090, 0.795), (-0.078, 0.546))):
        lib.cyl(f"centre_plate_dowel_{k}", (X_CP[0] - 0.0035, y, z), (X_CP[1] + 0.0035, y, z), 0.0038,
                seg=12, edge=0.0006, mat=ST, asm=a)
    lib.cyl("centre_plate_detent_plug", (0.858, -0.040, 0.8195), (0.858, -0.040, 0.8250), 0.0070,
            seg=6, mat="zinc", smooth=None, asm=a)
    # oil baffle on the front face, two M6 screws (IPC p.175)
    bf = lib.prism("cp_baffle", lib.fillet2d([(0.046, 0.640), (0.080, 0.640), (0.080, 0.735),
                                              (0.050, 0.735)], 0.006, 4), "YZ", X_CP[0] - 0.0014,
                   X_CP[0] + 0.0002, mat="zinc", bevel=0.0003, bevel_seg=1)
    sc = bolts("cp_baffle_s", [(X_CP[0] - 0.0014, 0.068, 0.650), (X_CP[0] - 0.0014, 0.068, 0.725)],
               (-1, 0, 0), r=0.0045, h=0.0035)
    lib.join("centre_plate_baffle", [bf, sc], asm=a)
    return a


OPEN = (0.930, 1.008, -0.036, 0.034)       # opening in the roof of the extension case


def _ext_case(gb):
    a = Asm("trn_ext_case", "Extension case", GRP, parent=gb, out=(1, 0, 0), info={
        "Contains": "5th and reverse gears, oil pump",
        "Rear": "flat face for the transfer box",
    })
    xa, xw0, xw1, xe = X_CP[1], X_EW[0], X_EW[1], S.X_GEARBOX_REAR
    n = 144
    c = (-0.004, 0.668)
    B = offset_poly(P_EF, -0.012)
    C = [(y, 0.805) if i < 2 else (y, z) for i, (y, z) in enumerate(B)]
    rA = polar(prof(P_MAIN), *c, n)
    rB, rC = polar(prof(B, 0, r=0.012), *c, n), polar(prof(C, 0, r=0.012), *c, n)
    sk = Skin(*c, [(xa + 0.010, rA), (0.982, rA), (1.022, rC), (1.032, rC), (1.046, rB), (xe - 0.010, rB)])
    x0, x1, y0, y1 = OPEN
    wall = sk.shell("ec_wall", 0.0065, mat=ALU)
    lib.boolean_cut(wall, [lib.box("cut", x0, x1, y0, y1, 0.770, 0.830, bevel=0.0)])
    obs = [wall]
    obs.append(lib.prism("ec_front_flange", prof(P_MAIN, 0.010), "YZ", xa, xa + 0.012,
                         holes=[prof(P_MAIN, -0.008)], mat=ALU, bevel=0.002))
    obs.append(lib.prism("ec_rear_wall", sk.outline(1.060, -0.004), "YZ", xw0, xw1,
                         holes=[circ(0, ZC, 0.0345, 36), circ(0, ZL, 0.0243, 28)], mat=ALU))
    obs.append(xring("ec_seal_boss", xw1 - 0.002, xw1 + 0.016, 0.0410, 0.0343, mat=ALU))
    # mating flange of irregular outline, open in the middle
    obs.append(lib.prism("ec_rear_flange", prof(P_EF, 0, r=0.011), "YZ", xe - 0.012, xe,
                         holes=[sk.outline(1.08, -0.0065)], mat=ALU, bevel=0.0015))
    # rim of the opening in the roof
    obs.append(lib.prism("ec_rim", lib.rect2d(0.902, 1.031, -0.058, 0.046, 0.010), "XY", 0.7975,
                         0.8070, holes=[lib.rect2d(x0, x1, y0, y1, 0.004)], mat=ALU, bevel=0.0012))
    for y in (-0.029, 0.027):
        s = 1 if y > 0 else -1
        obs.append(lib.box(f"ec_ledge{s}", x0 - 0.004, x0 + 0.020, min(y - 0.008, y + s * 0.012),
                           max(y + 0.008, y + s * 0.012), 0.783, 0.7948, mat=ALU, bevel=0.001, bevel_seg=1))
    # ribs
    for i, (x, h) in enumerate(((0.915, 0.0060), (0.965, 0.0060))):
        obs.append(sk.rib(f"ec_hoop{i}", [(x, 152, h), (x, 388, h)], t=0.0055))
    for i, d in enumerate((8, 22, 158, 172, 190, 208, 222, 318, 335, 350)):
        obs.append(sk.rib(f"ec_long{i}", [(xa + 0.011, d), (xe - 0.011, d)], h=0.0055, t=0.0055))
    for i, (d0, d1) in enumerate(((158, 190), (190, 222), (318, 350))):
        obs.append(sk.rib(f"ec_diag{i}", [(0.985, d0), (xe - 0.012, d1)], h=0.0050, t=0.0050))
    L = _lug_pts()
    for i, (y, z) in enumerate(L):
        obs.append(lib.cyl(f"ec_lug{i}", (xa + 0.0006, y, z), (xa + 0.020, y, z), 0.0095, seg=18,
                           edge=0.0008, mat=ALU))
    # bosses of the joint to the transfer box: 2 studs, 1 + 3 bolts (IPC p.193)
    J = [(-0.080, 0.774), (0.030, 0.774), (0.079, 0.702), (0.079, 0.652), (0.041, 0.559),
         (-0.092, 0.632)]
    for i, (y, z) in enumerate(J):
        obs.append(lib.cyl(f"ec_jlug{i}", (xe - 0.018, y, z), (xe - 0.001, y, z), 0.0105, seg=20,
                           edge=0.0008, mat=ALU))
    # reverse-light switch boss, high on the left
    sx, sy, sz = 0.940, -0.100, 0.768
    obs.append(lib.cyl("ec_sw_boss", (sx, sy + 0.006, sz), (sx, sy - 0.010, sz), 0.0130, seg=22,
                       mat=ALU))
    bz = sk.pt(1.052, 128)
    obs.append(lib.cyl("ec_br_boss", (1.052, -0.050, 0.760), (1.052, -0.050, 0.7885), 0.0085, seg=18,
                       mat=ALU))
    lib.join("extension_case", obs, asm=a)
    bolts("extension_case_bolts", [(xa + 0.020, y, z) for y, z in L], (1, 0, 0), r=0.0062, h=0.0060,
          asm=a)
    bolts("transfer_joint_bolts", [(xe - 0.018, y, z) for y, z in (J[1], J[2], J[3], J[5])],
          (-1, 0, 0), r=0.0080, h=0.0070, asm=a)
    bolts("transfer_joint_stud_nuts", [(xe - 0.018, y, z) for y, z in (J[0], J[4])], (-1, 0, 0),
          r=0.0080, h=0.0090, asm=a)
    # reverse-light switch with its lead and connector (IPC p.180, photo)
    sw = lib.cyl("ec_switch_hex", (sx, sy - 0.010, sz), (sx, sy - 0.019, sz), 0.0095, seg=6,
                 mat="brass", smooth=None)
    sb = lib.cyl("ec_switch_body", (sx, sy - 0.019, sz), (sx, sy - 0.034, sz), 0.0070, seg=18,
                 edge=0.001, mat="plastic_black")
    w1 = lib.tube("ec_switch_wire1", [(sx, sy - 0.032, sz + 0.0018), (sx - 0.006, sy - 0.046, sz + 0.006),
                                      (sx - 0.030, sy - 0.036, sz + 0.036), (sx - 0.052, -0.080, 0.826),
                                      (sx - 0.066, -0.076, 0.826)], 0.0015, seg=8, fillet=0.012,
                  mat="paint_body")
    w2 = lib.tube("ec_switch_wire2", [(sx, sy - 0.032, sz - 0.0018), (sx - 0.004, sy - 0.049, sz + 0.003),
                                      (sx - 0.028, sy - 0.040, sz + 0.034), (sx - 0.052, -0.080, 0.8225),
                                      (sx - 0.066, -0.076, 0.8225)], 0.0015, seg=8, fillet=0.012,
                  mat="plastic_black")
    cn = lib.box("ec_switch_conn", sx - 0.092, sx - 0.064, -0.084, -0.068, 0.8185, 0.8300,
                 mat="plastic_black", bevel=0.0015)
    lib.join("reverse_light_switch", [sw, sb, w1, w2, cn], asm=a)
    # breather: banjo on the case, pipe with a hooked end (IPC p.180)
    bj = [lib.cyl("br_banjo", (1.052, -0.050, 0.7885), (1.052, -0.050, 0.7965), 0.0078, seg=20,
                  mat="zinc"),
          lib.cyl("br_bolt", (1.052, -0.050, 0.7965), (1.052, -0.050, 0.8015), 0.0065, seg=6,
                  mat="zinc", smooth=None),
          lib.tube("br_pipe", [(1.046, -0.052, 0.7925), (1.032, -0.066, 0.7925), (1.014, -0.074, 0.812),
                               (0.985, -0.074, 0.838), (0.965, -0.074, 0.838), (0.960, -0.074, 0.822)],
                   0.0030, seg=10, fillet=0.008, mat="zinc")]
    lib.join("gearbox_breather", bj, asm=a)
    # gate plate in the opening and the reverse inhibitor beside it (IPC p.180 pos.4, 23-25)
    gp = Asm("trn_gate_plate", "Gear change gate plate", GRP, parent=a, out=(0, 0, 1), info={
        "Purpose": "guides the selector finger"})
    slot = [(0.958, -0.017), (0.998, -0.017), (0.998, 0.017), (0.958, 0.017)]
    lib.prism("gate_plate", lib.rect2d(x0 + 0.002, x1 - 0.002, y0 + 0.002, y1 - 0.002, 0.005), "XY",
              0.7950, 0.7985, holes=[lib.fillet2d(slot, 0.004, 4)], mat=STD, bevel=0.0005, bevel_seg=1, asm=gp)
    bolts("gate_plate_bolts", [(0.943, -0.026, 0.7985), (0.943, 0.024, 0.7985)], (0, 0, 1), r=0.0056,
          h=0.0050, asm=gp)
    ih = lib.cyl("inh_shaft", (1.0015, y0 - 0.002, 0.7890), (1.0015, y1 + 0.002, 0.7890), 0.0026,
                 seg=12, mat=BRG)
    cam = lib.prism("inh_cam", lib.fillet2d([(0.9965, 0.7850), (1.0045, 0.7850), (1.0045, 0.7935),
                                             (0.9900, 0.7935), (0.9900, 0.7905)], 0.0015, 3), "XZ",
                    -0.026, -0.021, mat=STD, bevel=0.0004, bevel_seg=1)
    spg = lib.spring("inh_spring", (1.0015, -0.0205, 0.7890), 0.0038, 0.0006, 0.048, turns=14, seg=6,
                     per_turn=12, axis=(0, 1, 0), mat=ST)
    lib.join("reverse_inhibitor", [ih, cam, spg], asm=gp)
    # rear bearing and oil seal of the mainshaft
    xring("mainshaft_oil_seal", xw1 + 0.003, xw1 + 0.012, 0.0342, 0.0228, mat="rubber", asm=a)
    # oil pump on the rear wall, driven by the layshaft: black, three screws, square drive
    op = Asm("trn_oil_pump", "Oil pump", GRP, parent=a, out=(1, 0, 0), info={
        "Drive": "from the layshaft",
    })
    d = lib.prism("oil_pump_b", circ(0, ZL, 0.0310, 48), "YZ", xw1, xw1 + 0.010,
                  holes=[lib.rect2d(-0.0065, 0.0065, ZL - 0.0035, ZL + 0.0035)], mat="plastic_black",
                  bevel=0.0012)
    e = lib.prism("oil_pump_e", circ(0, ZL, 0.0200, 36), "YZ", xw1 + 0.009, xw1 + 0.014,
                  holes=[lib.rect2d(-0.0065, 0.0065, ZL - 0.0035, ZL + 0.0035)], mat="plastic_black",
                  bevel=0.0012)
    lib.join("oil_pump_body", [d, e], asm=op)
    bolts("oil_pump_screws", ring_pts(xw1 + 0.010, 0, ZL, 0.0255, 3, -0.6), (1, 0, 0), r=0.0040,
          h=0.0035, asm=op)
    st = lib.cyl("oil_strainer_gauze", (0.984, -0.050, 0.566), (1.022, -0.050, 0.566), 0.0090, seg=20,
                 mat="trn_strainer")
    sr = [lib.ring(f"oil_strainer_r{k}", (x, -0.050, 0.566), (x + 0.002, -0.050, 0.566), 0.0102,
                   0.0085, seg=20, mat="trn_strainer") for k, x in enumerate((0.984, 0.994, 1.004, 1.014))]
    sp = lib.tube("oil_strainer_pipe", [(1.022, -0.050, 0.566), (1.040, -0.050, 0.566),
                                        (1.0555, -0.043, 0.578)], 0.0045, seg=12, fillet=0.006,
                  mat="trn_strainer")
    lib.join("oil_strainer", [st] + sr + [sp], asm=op)
    return a


# ======================================================================================
# R380 gear train (IPC p.181-187)
# ======================================================================================
def _rev_centre():
    """Axis of the reverse idler: mainshaft 30 -> idler 13 -> layshaft 14."""
    r_m, r_i, r_l = 30 * M_R / 2, 13 * M_R / 2, 14 * M_R / 2
    pa, pb = circ_x((0.0, ZC), r_m + r_i, (0.0, ZL), r_l + r_i)
    return pa if pa[0] < 0 else pb


def _input_shaft(gb):
    a = Asm("trn_input_shaft", "Input shaft (primary pinion)", GRP, parent=gb, out=(-1, 0, 0), info={
        "Splines": "for the clutch driven plate",
        "Gear": "constant mesh (4th is direct drive)",
    })
    core = shaft("in_core", [(0.446, 0.470, 0.0080), (0.470, 0.548, 0.0128),
                             (0.548, 0.600, 0.0150), (0.600, 0.625, 0.0200),
                             (0.625, 0.636, 0.0240)], mat=ST)
    sock = xring("in_socket", 0.6355, 0.6525, 0.0240, 0.0112, mat=ST)
    spl = toothed("in_spline", (0.472, 0, ZC), AX, 0.074, 10, 0.0125, 0.0150, r_in=0.0120,
                  square=True, mat=ST)
    g = gear("in_gear", X_IN[0], X_IN[1], 0, ZC, 22, M_C, helix=HX, bore=0.0230)
    disc = xring("in_disc", X_IN[1] - 0.001, X_IN[1] + 0.0025, 0.0325, 0.0112, mat=GEAR)
    dog = dog_teeth("in_dog", X_IN[1] + 0.0015, X_IN[1] + 0.0085, 0.036, 0.0112)
    cone = xlathe("in_cone", [(0.0112, X_IN[1] + 0.0085), (0.0283, X_IN[1] + 0.0085),
                              (0.0268, X_IN[1] + 0.0145), (0.0112, X_IN[1] + 0.0145)],
                  closed=True, seg=40, mat=GEAR)
    lib.join("input_shaft", [core, sock, spl, g, disc, dog, cone], asm=a)
    bearing("input_shaft_bearing", 0.601, 0.623, 0, ZC, 0.036, 0.020, roller=True, asm=a)
    return a


def _mainshaft(gb):
    a = Asm("trn_mainshaft", "Mainshaft", GRP, parent=gb, out=(0, 0, 1), info={
        "Gears": "1st, 2nd, 3rd, 5th and reverse, running on bearings",
        "Synchromesh": "three: 1st/2nd, 3rd/4th and 5th/reverse",
    })
    fx, rx = (-1, 0, 0), (1, 0, 0)
    xe = S.X_GEARBOX_REAR
    xo = 1.352 + TC_DX                    # end of the splines in the transfer box input gear
    core = shaft("ms_core", [
        (0.640, 0.6665, 0.0095), (0.6665, 0.688, 0.0165), (0.688, 0.725, 0.0168),
        (0.725, 0.731, 0.0270), (0.731, 0.757, 0.0188), (0.757, 0.806, 0.0220),
        (0.806, 0.834, 0.0188), (0.834, 0.846, 0.0260), (0.846, 0.870, 0.0210),
        (0.870, 0.901, 0.0168), (0.901, 0.9342, 0.0180), (0.9342, 0.972, 0.0138),
        (0.972, xe - 0.004, 0.0155), (xe - 0.004, xo, 0.0132)], mat=ST)
    spl = [toothed("ms_spl34", (XS34 - 0.0095, 0, ZC), AX, 0.019, 22, 0.0160, 0.0177, r_in=0.015,
                   square=True, mat=ST),
           toothed("ms_spl12", (XS12 - 0.0095, 0, ZC), AX, 0.019, 28, 0.0215, 0.0232, r_in=0.020,
                   square=True, mat=ST),
           toothed("ms_spl5r", (XS5R - 0.0095, 0, ZC), AX, 0.019, 24, 0.0175, 0.0192, r_in=0.016,
                   square=True, mat=ST),
           toothed("ms_spl_out", (1.185 + TC_DX, 0, ZC), AX, 0.160, 24, 0.0130, 0.0150, r_in=0.0125,
                   square=True, mat=ST)]
    lib.join("mainshaft", [core] + spl, asm=a)
    bearing("mainshaft_centre_bearing", 0.848, 0.868, 0, ZC, 0.040, 0.021, roller=True, asm=a)
    # rear bearing in the back wall of the extension case and the collar the oil seal runs on
    bearing("mainshaft_rear_bearing", X_EW[0] + 0.0005, X_EW[1] - 0.0005, 0, ZC, 0.0343, 0.0155,
            roller=True, asm=a)
    xring("mainshaft_oil_seal_collar", X_EW[1], xe - 0.008, 0.0225, 0.0155, mat=BRG, asm=a)

    synchro("trn_synchro_34", "3rd/4th synchromesh", a, XS34, 0.036, 0.0177, fx, triple=(1,))
    g3 = Asm("trn_gear_3", "3rd speed gear", GRP, parent=a, out=fx)
    speed_gear("gear_3rd", X_3, 27, M_G, HX, 0.0190, -1, 0.036, g3, triple=True)
    needle_cage("gear_3rd_needle_bearing", X_3[0] - 0.010, X_3[1] - 0.001, 0.0168, 0.0190, asm=g3)
    g2 = Asm("trn_gear_2", "2nd speed gear", GRP, parent=a, out=fx)
    speed_gear("gear_2nd", X_2, 33, M_G, HX, 0.0210, +1, 0.044, g2, triple=True)
    needle_cage("gear_2nd_needle_bearing", X_2[0] + 0.001, X_2[1] - 0.001, 0.0188, 0.0210, asm=g2)
    synchro("trn_synchro_12", "1st/2nd synchromesh", a, XS12, 0.044, 0.0232, fx, triple=(-1, 1),
            rev_teeth=True)
    g1 = Asm("trn_gear_1", "1st speed gear", GRP, parent=a, out=fx)
    speed_gear("gear_1st", X_1, 39, M_G, HX, 0.0210, -1, 0.044, g1, triple=True)
    needle_cage("gear_1st_needle_bearing", X_1[0] + 0.001, X_1[1] - 0.001, 0.0188, 0.0210, asm=g1)
    xring("gear_1st_bush", X_1[1] + 0.0005, X_CP[0] + 0.0015, 0.0285, 0.0262, mat=BRG, asm=g1)
    gr = Asm("trn_gear_rev", "Reverse gear", GRP, parent=a, out=rx)
    speed_gear("gear_reverse", X_R, 30, M_R, HR, 0.0190, +1, 0.034, gr)
    needle_cage("gear_reverse_needle_bearing", X_R[0] + 0.001, X_R[1] - 0.001, 0.0168, 0.0190, asm=gr)
    synchro("trn_synchro_5r", "5th/reverse synchromesh", a, XS5R, 0.034, 0.0192, rx)
    g5 = Asm("trn_gear_5", "5th speed gear", GRP, parent=a, out=rx)
    speed_gear("gear_5th", X_5, 19, M_G, HX, 0.0160, -1, 0.034, g5)
    needle_cage("gear_5th_needle_bearing", X_5[0] + 0.001, X_5[1] - 0.001, 0.0138, 0.0160, asm=g5)
    xring("gear_5th_thrust_collar", X_5[1] + 0.001, X_5[1] + 0.009, 0.024, 0.0155, mat=BRG, asm=g5)
    return a


def _layshaft(gb):
    a = Asm("trn_layshaft", "Layshaft", GRP, parent=gb, out=(0, 0, -1), info={
        "Construction": "gear cluster in one piece with the shaft",
        "Removable": "5th and reverse gears",
    })
    cm, cl = (0.0, ZC), (0.0, ZL)
    x0, x1 = X_EW
    core = shaft("ls_core", [(0.602, 0.627, 0.0140), (0.627, 0.834, 0.0195),
                             (0.834, 0.846, 0.0220), (0.846, 0.872, 0.0170),
                             (0.872, 0.905, 0.0110), (0.905, 0.975, 0.0148),
                             (0.975, 0.998, 0.0110), (0.998, x1 - 0.001, 0.0100)], z=ZL, mat=ST)
    key = lib.box("ls_pump_drive", x1 - 0.002, x1 + 0.0135, -0.0060, 0.0060, ZL - 0.0030, ZL + 0.0030,
                  mat=ST, bevel=0.0008, bevel_seg=1)
    obs = [core, key]
    for nm, xr, zm, zl, m in (("c", X_IN, 22, 35, M_C), ("3", X_3, 27, 31, M_G),
                              ("2", X_2, 33, 25, M_G), ("1", X_1, 39, 19, M_G)):
        obs.append(gear("ls_gear_" + nm, xr[0], xr[1], 0, ZL, zl, m, helix=-HX, bore=0.0185,
                        phase=mesh_phase(zm, 0.0, cm, zl, cl)))
    lib.join("layshaft_cluster", obs, asm=a)
    g5 = gear("l5_g", X_5[0], X_5[1], 0, ZL, 39, M_G, helix=-HX, bore=0.0146,
              phase=mesh_phase(19, 0.0, cm, 39, cl))
    h5 = xring("l5_h", X_5[0] - 0.014, X_5[0] + 0.001, 0.0230, 0.0149, z=ZL, mat=GEAR)
    lib.join("layshaft_5th_gear", [g5, h5], asm=a)
    ci = _rev_centre()
    ph_i = mesh_phase(30, 0.0, cm, 13, ci)
    gear("layshaft_reverse_gear", X_R[0], X_R[1], 0, ZL, 14, M_R, helix=HR, bore=0.0108,
         phase=mesh_phase(13, ph_i, ci, 14, cl), asm=a)
    # split collar behind the centre bearing, nut behind 5th gear (IPC p.186)
    for k in (0, 1):
        b = lib.arc2d(0, ZL, 0.0165, 4 + 180 * k, 176 + 180 * k, 14)
        c = lib.arc2d(0, ZL, 0.0112, 176 + 180 * k, 4 + 180 * k, 14)
        lib.prism(f"layshaft_split_collar_{k}", b + c, "YZ", X_CP[1] + 0.0030, X_R[0] - 0.0005, mat=BRG,
                  asm=a)
    n0 = lib.cyl("ln0", (0.9760, 0, ZL), (0.9885, 0, ZL), 0.0190, seg=6, mat="zinc", smooth=None)
    n1 = xring("ln1", 0.9730, 0.9765, 0.0215, 0.0113, z=ZL, mat="zinc")
    lib.join("layshaft_5th_nut", [n1, n0], asm=a)
    bearing("layshaft_front_bearing", 0.602, 0.620, 0, ZL, 0.027, 0.014, roller=True, asm=a)
    bearing("layshaft_centre_bearing", 0.848, 0.868, 0, ZL, 0.031, 0.017, roller=True, asm=a)
    bearing("layshaft_rear_bearing", x0 + 0.0005, x1 - 0.0005, 0, ZL, 0.0241, 0.010, roller=True, asm=a)

    ri = Asm("trn_rev_idler", "Reverse idler gear", GRP, parent=gb,
             out=(0, -1, 0), info={"Purpose": "reverses the rotation of the mainshaft"})
    gear("reverse_idler_gear", X_R[0] - 0.002, X_R[1] + 0.002, ci[0], ci[1], 13, M_R, helix=-HR,
         bore=0.0085, phase=ph_i, asm=ri)
    shaft("reverse_idler_shaft", [(X_CP[1] - 0.0120, X_CP[1] + 0.0008, 0.0048),
                                  (X_CP[1] + 0.0008, X_R[1] + 0.0065, 0.0083),
                                  (X_R[1] + 0.0065, X_R[1] + 0.0115, 0.0155),
                                  (X_R[1] + 0.0115, X_R[1] + 0.0180, 0.0070)], ci[0], ci[1], seg=24,
          mat=ST, asm=ri)
    xring("reverse_idler_spacer", X_R[1] + 0.0025, X_R[1] + 0.006, 0.0135, 0.0085, ci[0], ci[1],
          mat=BRG, asm=ri)
    return a


RAIL = (0.0, 0.776)
REM = (0.0, 0.8310)                        # remote selector shaft, above the gear case


def _selectors(gb):
    a = Asm("trn_selectors", "Selector shaft and forks", GRP, parent=gb, out=(0, 0, 1), info={
        "Shaft": "single, shared by all three forks",
        "Forks": "1st/2nd, 3rd/4th and 5th/reverse",
    })
    rail = RAIL
    sh = lib.cyl("selector_rail", (0.618, rail[0], rail[1]), (1.014, rail[0], rail[1]), 0.0078, seg=24,
                 edge=0.001, mat=BRG)
    # detent grooves under the plug of the centre plate, flat for the yoke
    lib.boolean_cut(sh, [lib.ring("cut", (x - 0.0012, *rail), (x + 0.0012, *rail), 0.0100, 0.0066)
                         for x in (0.850, 0.858, 0.866)])
    a.add(sh)
    sh.name = "selector_rail"
    fork("selector_fork_34", XS34, 0.046, rail, asm=a)
    fork("selector_fork_12", XS12 - 0.0075, 0.054, rail, t=0.0055, asm=a)
    fork("selector_fork_5r", XS5R, 0.044, rail, asm=a)
    yk = lib.box("sel_yoke_body", 0.968, 0.992, -0.013, 0.013, 0.764, 0.7935, mat=ST, bevel=0.002)
    lib.boolean_cut(yk, [lib.box("cut", 0.9735, 0.9865, -0.02, 0.02, 0.7855, 0.80, bevel=0.0)])
    yk.name = "selector_yoke"
    a.add(yk)
    xring("selector_interlock_spool", 0.820, 0.838, 0.0125, 0.0078, rail[0], rail[1], seg=24,
          mat=ST, asm=a)
    return a


# ======================================================================================
# gear lever: remote housing, lever housing, lever (IPC p.173, 187, 188)
# ======================================================================================
def _remote_housing(gb):
    r = Asm("trn_remote_housing", "Gear change remote housing", GRP, parent=gb, out=(0, 0, 1), info={
        "Material": "aluminium alloy",
        "Purpose": "carries the gear lever ahead of the extension case",
    })
    z0 = 0.8072
    yc = -0.006
    obs = [lib.prism("rh_flange", lib.rect2d(0.902, 1.031, -0.058, 0.046, 0.010), "XY", z0, z0 + 0.008,
                     holes=[lib.rect2d(0.920, 1.010, -0.036, 0.024, 0.006)], mat=ALU, bevel=0.0015)]
    # closed humped rear over the opening: an arch section lofted along X
    def arch(x, w, h, wall):
        o = [(yc - w - 0.004, z0 + 0.002), (yc - w, h - 0.014, 0.010), (yc - w + 0.012, h, 0.008),
             (yc + w - 0.012, h, 0.008), (yc + w, h - 0.014, 0.010), (yc + w + 0.004, z0 + 0.002)]
        def full(q):
            out = []
            for i, p in enumerate(q):
                if len(p) == 2:
                    out.append(p)
                else:
                    A, P, B = (Vector(q[k][:2]) for k in (i - 1, i, i + 1))
                    d0, d1 = (A - P).normalized(), (B - P).normalized()
                    d = min(p[2], (A - P).length * 0.45, (B - P).length * 0.45)
                    s, e = P + d0 * d, P + d1 * d
                    for j in range(5):
                        t = j / 4
                        out.append(tuple((1 - t) ** 2 * s + 2 * t * (1 - t) * P + t * t * e))
            return out
        i_ = [(yc - w - 0.004 + wall, z0 + 0.002), (yc - w + wall, h - 0.014 - wall * 0.4, 0.007),
              (yc - w + 0.012 + wall * 0.4, h - wall, 0.005), (yc + w - 0.012 - wall * 0.4, h - wall, 0.005),
              (yc + w - wall, h - 0.014 - wall * 0.4, 0.007), (yc + w + 0.004 - wall, z0 + 0.002)]
        return [(x, y, z) for y, z in full(o) + full(i_)[::-1]]
    obs.append(lib.loft("rh_hump", [arch(0.910, 0.036, 0.8480, 0.0055), arch(0.935, 0.038, 0.8540, 0.0055),
                                    arch(0.990, 0.038, 0.8540, 0.0055), arch(1.018, 0.033, 0.8400, 0.0055)],
                        mat=ALU))
    back = [(yc - 0.034, z0 + 0.002), (yc - 0.032, 0.8270), (yc - 0.021, 0.8390), (yc + 0.021, 0.8390),
            (yc + 0.032, 0.8270), (yc + 0.034, z0 + 0.002)]
    obs.append(lib.prism("rh_back", back, "YZ", 1.013, 1.0190, mat=ALU, bevel=0.0015))
    # open front frame: two rails, cross pieces, seat of the lever housing
    zt = 0.8385
    for s in (-1, 1):
        obs.append(lib.prism(f"rh_rail{s}", [(0.803, 0.8285), (0.894, 0.8285), (0.905, z0 + 0.001),
                                             (0.932, z0 + 0.001), (0.932, 0.8300), (0.915, 0.8460),
                                             (0.901, zt), (0.803, zt)], "XZ",
                             min(s * 0.031, s * 0.044), max(s * 0.031, s * 0.044), mat=ALU,
                             bevel=0.0018))
    obs.append(lib.box("rh_front", 0.803, 0.813, -0.040, 0.040, 0.8285, zt, mat=ALU, bevel=0.0018))
    obs.append(lib.prism("rh_seat", lib.rect2d(0.803, 0.899, -0.046, 0.046, 0.009), "XY", 0.8340, zt,
                         holes=[lib.rect2d(0.822, 0.882, -0.026, 0.026, 0.008)], mat=ALU, bevel=0.0012))
    # bearing of the remote shaft where the hump begins
    br = lib.prism("rh_bearing", [(-0.034, z0 + 0.004), (0.026, z0 + 0.004), (0.026, 0.8440),
                                  (-0.034, 0.8440)], "YZ", 0.909, 0.921,
                   holes=[circ(REM[0], REM[1], 0.0078, 24)], mat=ALU, bevel=0.001, bevel_seg=1)
    obs.append(br)
    cor = [(0.914, -0.048), (0.914, 0.036), (1.0205, -0.048), (1.0205, 0.036)]
    for i, (x, y) in enumerate(cor):
        h = 0.835 if i == 3 else z0 + 0.013
        obs.append(lib.cyl(f"rh_lug{i}", (x, y, z0 + 0.0005), (x, y, h), 0.0090, seg=20, edge=0.0008,
                           mat=ALU))
    obs.append(lib.cyl("rh_grub_boss", (0.962, yc - 0.034, 0.834), (0.962, yc - 0.047, 0.834), 0.0080,
                       seg=20, mat=ALU))
    lib.join("gear_change_remote_housing", obs, asm=r)
    bolts("remote_housing_bolts", [(x, y, z0 + 0.013) for x, y in cor[:3]], (0, 0, 1), r=0.0062,
          h=0.0060, shank=0.0, asm=r)
    bolts("remote_housing_long_bolt", [(*cor[3], 0.835)], (0, 0, 1), r=0.0062, h=0.0060, asm=r)
    g = lib.cyl("rg0", (0.962, yc - 0.040, 0.834), (0.962, yc - 0.0585, 0.834), 0.0038, seg=14, mat=STD)
    q = lib.cyl("rg1", (0.962, yc - 0.047, 0.834), (0.962, yc - 0.0525, 0.834), 0.0075, seg=6,
                mat="zinc", smooth=None)
    lib.join("remote_housing_adjusting_screw", [g, q], asm=r)
    xcyl("remote_housing_cup_plug", 1.0180, 1.0205, 0.0085, 0.0, 0.8270, seg=24, edge=0.0008,
         mat="zinc", asm=r)

    # remote selector shaft: quadrant under the lever, yoke down into the gate (IPC p.187)
    s = Asm("trn_remote_shaft", "Remote selector shaft", GRP, parent=r, out=(-1, 0, 0), info={
        "Purpose": "passes the lever movement to the selector shaft"})
    sh = lib.cyl("rs_bar", (0.8290, *REM), (1.0040, *REM), 0.0070, seg=24, edge=0.001, mat=BRG)
    qd = lib.box("rs_quad", 0.840, 0.860, -0.0125, 0.0125, 0.8265, 0.8475, mat=ST, bevel=0.0015)
    lib.boolean_cut(qd, [lib.box("cut", 0.8435, 0.8565, -0.0075, 0.0075, 0.8375, 0.86, bevel=0.0)])
    cl = lib.cyl("rs_clamp", (0.850, 0.0125, 0.8320), (0.850, 0.0165, 0.8320), 0.0045, seg=6, mat="zinc",
                 smooth=None)
    yk = xring("rs_hub", 0.970, 0.990, 0.0125, 0.0070, *REM, seg=28, mat=ST)
    fg = lib.prism("rs_finger", [(0.9755, 0.8260), (0.9845, 0.8260), (0.9835, 0.7900), (0.9800, 0.7870),
                                 (0.9765, 0.7900)], "XZ", -0.0075, 0.0075, mat=ST, bevel=0.0015)
    yb = lib.cyl("rs_bolt", (0.980, -0.0120, REM[1]), (0.980, -0.0170, REM[1]), 0.0045, seg=6,
                 mat="zinc", smooth=None)
    lib.join("remote_selector_shaft", [sh, qd, cl, yk, fg, yb], asm=s)
    xring("remote_selector_bush", 0.9085, 0.9215, 0.0077, 0.0070, *REM, seg=24, mat="brass", asm=s)
    return r


def _gear_lever(gb):
    rem = _remote_housing(gb)
    px, py, pz = S.P_GEAR_LEVER
    h = Asm("trn_lever_housing", "Gear lever housing", GRP, parent=rem, out=(0, 0, 1),
            info={"Location": "front end of the remote housing"})
    zb = 0.8387
    zt = 0.8860
    base = lib.prism("lh_base", lib.rect2d(0.803, 0.899, -0.046, 0.046, 0.011), "XY", zb, zb + 0.0075,
                     holes=[lib.circle2d(px, py, 0.0220, 32)], mat=ALU, bevel=0.0015)
    cup = lib.lathe("lh_cup", [(0.0225, zb + 0.001), (0.0340, zb + 0.001), (0.0340, zb + 0.008),
                               (0.0300, zb + 0.013), (0.0285, zt - 0.006), (0.0300, zt - 0.004),
                               (0.0300, zt), (0.0225, zt)], origin=(px, py, 0), axis=(0, 0, 1),
                    seg=48, closed=True, mat=ALU)
    lib.boolean_cut(cup, [lib.box("cut", px - 0.0045, px + 0.0045, -0.05, 0.05, 0.8575, 0.90, bevel=0.0)])
    obs = [base, cup]
    for i, (x, y) in enumerate(((0.8125, -0.0365), (0.8125, 0.0365), (0.8895, -0.0365),
                                (0.8895, 0.0365))):
        obs.append(lib.cyl(f"lh_lug{i}", (x, y, zb + 0.002), (x, y, zb + 0.0125), 0.0092, seg=20,
                           edge=0.0008, mat=ALU))
    for s in (-1, 1):        # ears of the spring pin and of the adjusting screws
        obs.append(lib.prism(f"lh_ear{s}", [(0.866, zb + 0.006), (0.888, zb + 0.006), (0.884, 0.8760),
                                            (0.878, 0.8800), (0.872, 0.8780)], "XZ",
                             min(s * 0.0235, s * 0.0285), max(s * 0.0235, s * 0.0285), mat=ALU,
                             bevel=0.0012))
        obs.append(lib.box(f"lh_adj{s}", 0.8135, 0.8270, min(s * 0.0110, s * 0.0250),
                           max(s * 0.0110, s * 0.0250), zb + 0.006, 0.8650, mat=ALU, bevel=0.0018))
    lib.join("gear_lever_housing", obs, asm=h)
    bolts("gear_lever_housing_bolts", [(x, y, zb + 0.0125) for x in (0.8125, 0.8895)
                                       for y in (-0.0365, 0.0365)], (0, 0, 1), r=0.0058, h=0.0055,
          asm=h)
    ad = []
    for s in (-1, 1):
        y = s * 0.0180
        ad.append(lib.cyl(f"la0{s}", (0.8202, y, 0.8600), (0.8202, y, 0.8775), 0.0028, seg=14, mat="zinc"))
        ad.append(lib.cyl(f"la1{s}", (0.8202, y, 0.8652), (0.8202, y, 0.8692), 0.0052, seg=6, mat="zinc",
                          smooth=None))
    lib.join("gear_lever_bias_screws", ad, asm=h)
    # torsion spring: a coil on each side, joined across the back, legs forward over the pin
    zc_, xc_ = 0.8730, 0.8780
    pts = [(px - 0.030, -0.0335, 0.8740)]
    for s in (-1, 1):
        coil = []
        nt = 3
        for k in range(nt * 16 + 1):
            t = k / (nt * 16)
            an = 2 * math.pi * nt * t + math.pi / 2
            y = -0.0335 - 0.0100 * t if s < 0 else 0.0435 - 0.0100 * t
            coil.append((xc_ + 0.0092 * math.cos(an), y, zc_ + 0.0092 * math.sin(an)))
        pts += coil
        if s < 0:
            pts += [(xc_ + 0.0150, -0.0435, zc_ + 0.0092), (xc_ + 0.0150, 0.0435, zc_ + 0.0092)]
    pts.append((px - 0.030, 0.0335, 0.8740))
    lib.tube("gear_lever_bias_spring", pts, 0.0013, seg=8, mat=STD, asm=h)
    pn = [lib.cyl("lp0", (xc_, -0.0470, zc_), (xc_, 0.0470, zc_), 0.0045, seg=16, edge=0.0006, mat=BRG)]
    pn += [lib.cyl(f"lp{s}", (xc_, s * 0.0455, zc_), (xc_, s * 0.0475, zc_), 0.0068, seg=18, mat=BRG)
           for s in (-1, 1)]
    lib.join("gear_lever_spring_pin", pn, asm=h)
    # fat rubber grommet with its cable tie
    lib.lathe("gear_lever_grommet", [(0.0312, 0.8750), (0.0342, 0.8750), (0.0350, 0.8830),
                                     (0.0335, 0.8900), (0.0270, 0.8960), (0.0180, 0.9000),
                                     (0.0150, 0.9060), (0.0125, 0.9060), (0.0125, 0.8990),
                                     (0.0250, 0.8920), (0.0312, 0.8865)], origin=(px, py, 0),
              axis=(0, 0, 1), seg=40, closed=True, mat="rubber", asm=h)
    tie = lib.ring("lt0", (px, py, 0.9010), (px, py, 0.9045), 0.0165, 0.0148, seg=36, mat="plastic_black")
    tb = lib.box("lt1", px - 0.021, px - 0.0155, py - 0.0025, py + 0.0025, 0.9005, 0.9050,
                 mat="plastic_black", bevel=0.0006, bevel_seg=1)
    lib.join("gear_lever_grommet_tie", [tie, tb], asm=h)

    kx, ky, kz = 0.900, -0.030, 1.120
    lv = Asm("trn_gear_lever", "Gear lever", GRP, parent=h, out=(0, 0, 1))
    d = (Vector((kx, ky, kz)) - Vector((px, py, pz))).normalized()
    ztop = 0.9300
    ball = lib.sphere("gl_ball", (px, py, pz + 0.0075), 0.0165, seg=28, rings=14, mat=ST)
    low = lib.lathe("gl_low", [(0, 0.8445), (0.0060, 0.8445), (0.0060, 0.8560), (0.0085, 0.8780),
                               (0.0085, 0.9120), (0.0110, 0.9120), (0.0110, 0.9150), (0.0050, 0.9150),
                               (0.0050, ztop + 0.0060), (0, ztop + 0.0060)], origin=(px, py, 0),
                    axis=(0, 0, 1), seg=24, mat=ST)
    tip = lib.sphere("gl_tip", (px, py, 0.8450), 0.0068, seg=16, rings=8, mat=ST)
    pin = lib.cyl("gl_pin", (px, py - 0.0272, pz + 0.0075), (px, py + 0.0272, pz + 0.0075), 0.0036,
                  seg=14, mat=ST)
    lib.join("gear_lever_lower", [ball, low, tip, pin], asm=lv)
    # upper lever: eye clamped on the lower one, thick sleeve, thin rod
    end = Vector((kx, ky, kz)) - d * 0.012
    eye = lib.ring("gl_eye", (px, py, 0.9152), (px, py, 0.9232), 0.0125, 0.0052, seg=32, mat=STD)
    foot = Vector((px + 0.0170, py - 0.0060, 0.9175))
    web = lib.prism("gl_web", [(px + 0.008, py - 0.0095), (foot.x, foot.y - 0.0075),
                               (foot.x, foot.y + 0.0075), (px + 0.008, py + 0.0075)], "XY", 0.9155,
                    0.9229, mat=STD, bevel=0.001, bevel_seg=1)
    knee = Vector((px, py, pz)) + d * 0.115
    sl = lib.tube("gl_sleeve", [tuple(foot - Vector((0, 0, 0.003))), tuple(foot + Vector((0, 0, 0.016))),
                                tuple(knee), tuple(knee + d * 0.055)], 0.0092, seg=20, fillet=0.020,
                  fillet_n=6, mat=STD)
    rod = lib.cyl("gl_rod", tuple(knee + d * 0.045), tuple(end), 0.0060, seg=18, mat=STD)
    lib.join("gear_lever_upper", [eye, web, sl, rod], asm=lv)
    nt = lib.cyl("gn0", (px, py, 0.9233), (px, py, 0.9305), 0.0092, seg=6, mat="zinc", smooth=None)
    n2 = lib.cyl("gn1", (px, py, 0.9300), (px, py, 0.9325), 0.0072, seg=20, mat="zinc")
    lib.join("gear_lever_clamp_nut", [nt, n2], asm=lv)
    kn = lib.lathe("gk0", [(0, -0.0160), (0.0105, -0.0160), (0.0125, -0.0140), (0.0135, -0.0050),
                           (0.0185, 0.0000), (0.0210, 0.0040), (0.0218, 0.0100), (0.0218, 0.0240),
                           (0.0205, 0.0300), (0.0170, 0.0335), (0, 0.0342)], origin=tuple(end),
                   axis=tuple(d), seg=44, mat="plastic_black")
    kc = lib.lathe("gk1", [(0, 0.0335), (0.0135, 0.0335), (0.0135, 0.0346), (0.0128, 0.0350),
                           (0, 0.0354)], origin=tuple(end), axis=tuple(d), seg=36, mat="plastic_grey")
    lib.join("gear_lever_knob", [kn, kc], asm=lv)
    return h


# ======================================================================================
# gearbox mountings (IPC p.441 layout; rubbers ANR3200 / ANR3201, trade photo mounts_p094)
# ======================================================================================
Y_RAIL_I, Y_RAIL_O = 0.3325, 0.4075        # chassis rail, inner and outer face (chassis.py)
MOUNT_R = (1.125, 0.291, 0.602)            # underside centre of each rubber
MOUNT_L = (1.195, -0.244, 0.545)


def _rubber(sn, c, hw, h, wedge, asm):
    """Square bonded rubber between two plates, a stud at each end; the right one has an
    aluminium wedge on top."""
    x, y, z = c
    t = 0.0022
    rb = lib.loft(f"mount_rubber_{sn}", [
        [(x + sx * w, y + sy * w, zz) for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
        for zz, w in ((z + t, hw), (z + h * 0.30, hw - 0.0030), (z + h * 0.62, hw - 0.0030),
                      (z + h - t, hw))], mat="rubber", bevel=0.0025, asm=asm)
    p0 = lib.box("mp0", x - hw - 0.002, x + hw + 0.002, y - hw, y + hw, z, z + t, mat=STD, bevel=0.0006, bevel_seg=1)
    p1 = lib.box("mp1", x - hw - 0.002, x + hw + 0.002, y - hw, y + hw, z + h - t, z + h, mat=STD,
                 bevel=0.0006, bevel_seg=1)
    s0 = lib.cyl("ms0", (x, y, z - 0.0220), (x, y, z + 0.001), 0.0050, seg=16, mat="zinc")
    top = z + h
    obs = [p0, p1, s0]
    if wedge:
        w = lib.prism(f"mount_wedge_{sn}", [(y - hw, top), (y + hw, top), (y + hw * 0.62, top + wedge),
                                            (y - hw * 0.62, top + wedge)], "YZ", x - hw, x + hw, mat="alu",
                      bevel=0.0015, asm=asm)
        top += wedge
    obs.append(lib.cyl("ms1", (x, y, top - 0.001), (x, y, top + 0.0240), 0.0050, seg=16, mat="zinc"))
    lib.join(f"mount_plates_{sn}", obs, asm=asm)
    return top


def _flange_nut(name, p, s):
    p = Vector(p)
    z = Vector((0, 0, s))
    return [lib.cyl(name + "f", p, p + z * 0.0020, 0.0115, seg=24, mat="zinc"),
            lib.cyl(name + "n", p + z * 0.0018, p + z * 0.0105, 0.0084, seg=6, mat="zinc", smooth=None)]


def _mounts(gb):
    # right: gusseted plate on the rail with a shelf under the rubber, flat plate on the casing
    a = Asm("trn_mount_R", "Gearbox mounting, right", GRP, parent=gb, out=(0, 1, -0.3),
            info={"Type": "bonded rubber", "Bracket": "bolted through the chassis rail"})
    x, y, z = MOUNT_R
    hw, h = 0.0215, 0.0300
    top = _rubber("R", MOUNT_R, hw, h, 0.0100, a)
    t = 0.0040
    yi = Y_RAIL_I
    x0, x1 = 1.093, 1.156
    pl = lib.prism("mb_plate", lib.fillet2d([(1.066, 0.598, 0.010), (1.156, 0.585, 0.003), (1.156, 0.652),
                                             (1.066, 0.652)], 0.008, 4), "XZ", yi - t, yi, mat=STD,
                   bevel=0.0008, bevel_seg=1)
    sh = lib.box("mb_shelf", x0, x1, 0.2655, yi - 0.001, z - t, z, mat=STD, bevel=0.001, bevel_seg=1)
    g = [lib.prism(f"mb_g{k}", [(yi - 0.002, z - 0.001), (0.2660, z - 0.001), (0.2660, z + 0.008),
                                (yi - 0.002, z + 0.047)], "YZ", xx, xx + 0.0030, mat=STD, bevel=0.0008, bevel_seg=1)
         for k, xx in enumerate((x0, x1 - 0.0030))]
    lib.join("mount_bracket_R", [pl, sh] + g, asm=a)
    P = [(1.0765, 0.612), (1.0765, 0.641), (1.125, 0.6435)]
    bolts("mount_rail_bolts_R", [(px, yi - t, pz) for px, pz in P], (0, -1, 0), r=0.0062, h=0.0055,
          shank=0.092, asm=a)
    bolts("mount_rail_nuts_R", [(px, Y_RAIL_O, pz) for px, pz in P], (0, 1, 0), r=0.0062, h=0.0070,
          asm=a)
    yc = 0.2480                            # faced bosses of the casing
    ap = lib.prism("ma_plate", lib.fillet2d([(1.106, 0.486), (1.268, 0.486), (1.268, 0.640),
                                             (1.160, 0.648), (1.094, 0.648), (1.094, 0.560)], 0.012, 5),
                   "XZ", yc, yc + 0.006, mat=STD, bevel=0.001, bevel_seg=1)
    ash = lib.box("ma_shelf", 1.094, 1.156, yc, 0.3170, top, top + 0.006, mat=STD, bevel=0.001, bevel_seg=1)
    ag = [lib.prism(f"ma_g{k}", [(yc + 0.003, top + 0.003), (0.3150, top + 0.003), (0.3150, top + 0.010),
                                 (yc + 0.003, top + 0.020)], "YZ", xx, xx + 0.004, mat=STD,
                    bevel=0.0008, bevel_seg=1) for k, xx in enumerate((1.094, 1.152))]
    up = lib.box("ma_up", 1.094, 1.156, yc, yc + 0.006, 0.640, top + 0.020, mat=STD, bevel=0.001, bevel_seg=1)
    lib.join("mount_adaptor_R", [ap, ash, up] + ag, asm=a)
    bolts("mount_adaptor_bolts_R", [(px, yc + 0.006, pz) for px, pz in
                                    ((1.130, 0.506), (1.248, 0.506), (1.180, 0.616), (1.250, 0.616))],
          (0, 1, 0), r=0.0088, h=0.0075, shank=0.012, sr=0.0055, asm=a)
    lib.join("mount_nuts_R", _flange_nut("mn0", (x, y, top + 0.006), 1)
             + _flange_nut("mn1", (x, y, z - t), -1), asm=a)

    # left: cup on the rail, pressed channel on the casing
    a = Asm("trn_mount_L", "Gearbox mounting, left", GRP, parent=gb, out=(0, -1, -0.3),
            info={"Type": "bonded rubber", "Bracket": "bolted through the chassis rail"})
    x, y, z = MOUNT_L
    hw, h = 0.0250, 0.0400
    top = _rubber("L", MOUNT_L, hw, h, 0.0, a)
    yi = -Y_RAIL_I
    ear = lib.prism("mb_ear", lib.fillet2d([(1.124, 0.586), (1.266, 0.586), (1.266, 0.622), (1.124, 0.622)],
                                           0.012, 5), "XZ", yi, yi + t, mat=STD, bevel=0.0008, bevel_seg=1)
    # trapezoidal cup: narrow floor under the rubber, widening up to the rail
    fl = lib.prism("mb_floor", lib.fillet2d([(x - 0.040, yi + 0.001), (x + 0.040, yi + 0.001),
                                             (x + 0.029, y + 0.030), (x - 0.029, y + 0.030)], 0.008, 4),
                   "XY", z - t, z, mat=STD, bevel=0.001, bevel_seg=1)
    bk = lib.prism("mb_back", [(x - 0.040, z - t), (x + 0.040, z - t), (x + 0.050, 0.590), (x - 0.050, 0.590)],
                   "XZ", yi, yi + t, mat=STD, bevel=0.0008, bevel_seg=1)
    sd = [lib.loft(f"mb_side{s}", [[(x + s * q, yi + 0.001, z - t + 0.001), (x + s * (q - t), yi + 0.001, z - t + 0.001),
                                    (x + s * (w - t), yi + 0.001, 0.592), (x + s * w, yi + 0.001, 0.592)],
                                   [(x + s * q1, y + 0.029, z - t + 0.001), (x + s * (q1 - 0.003), y + 0.029, z - t + 0.001),
                                    (x + s * (q1 - 0.003), y + 0.029, z + 0.007), (x + s * q1, y + 0.029, z + 0.007)]],
                   mat=STD, bevel=0.0006, bevel_seg=1)
          for s, q, w, q1 in ((-1, 0.040, 0.050, 0.0295), (1, 0.040, 0.050, 0.0295))]
    lib.join("mount_bracket_L", [ear, fl, bk] + sd, asm=a)
    P = [(1.138, 0.605), (1.195, 0.605), (1.252, 0.605)]
    bolts("mount_rail_bolts_L", [(px, yi + t, pz) for px, pz in P], (0, 1, 0), r=0.0062, h=0.0055,
          shank=0.092, asm=a)
    bolts("mount_rail_nuts_L", [(px, -Y_RAIL_O, pz) for px, pz in P], (0, -1, 0), r=0.0062, h=0.0070,
          asm=a)
    yc = -0.1160                           # faced blocks of the casing
    ch = lib.prism("ma_chan", lib.fillet2d([(1.112, 0.640), (1.160, top), (1.230, top), (1.276, 0.640),
                                            (1.276, 0.752), (1.112, 0.752)], 0.010, 5), "XZ", yc - 0.005,
                   yc, mat=STD, bevel=0.001, bevel_seg=1)
    sh = lib.prism("ma_shelf", lib.fillet2d([(1.158, yc), (1.232, yc), (1.226, y - 0.030), (1.164, y - 0.030)],
                                            0.008, 4), "XY", top, top + 0.005, mat=STD, bevel=0.001, bevel_seg=1)
    g = [lib.prism(f"ma_g{k}", [(yc - 0.002, top + 0.002), (y - 0.026, top + 0.002), (y - 0.026, top + 0.011),
                                (yc - 0.040, top + 0.030), (yc - 0.002, 0.700)], "YZ", xx, xx + 0.004,
                   mat=STD, bevel=0.0008, bevel_seg=1) for k, xx in enumerate((1.160, 1.226))]
    lib.join("mount_adaptor_L", [ch, sh] + g, asm=a)
    bolts("mount_adaptor_bolts_L", [(px, yc - 0.005, pz) for px, pz in BLK_L], (0, -1, 0), r=0.0088,
          h=0.0075, shank=0.012, sr=0.0055, asm=a)
    lib.join("mount_nuts_L", _flange_nut("mn0", (x, y, top + 0.005), 1)
             + _flange_nut("mn1", (x, y, z - t), -1), asm=a)


BLK_L = [(1.130, 0.734), (1.258, 0.734), (1.130, 0.662), (1.258, 0.662)]   # blocks on the casing, left


# ======================================================================================
# LT230 transfer box (IPC p.190-204), in bench coordinates (see TC_DX)
# ======================================================================================
C_TC = (0.085, 0.605)
RANGE_RAIL = (0.190, 0.628)
ROD_LO = (1.1060, 0.6830)                 # (x, z) of the lower clevis pin of the lever's connecting rod


def A_ROD_IN(dx, dz):
    return ROD_LO[0] + dx, ROD_LO[1] + dz


def _tc_casing(tc, ci):
    a = Asm("trn_tc_casing", "Transfer box main casing", GRP, parent=tc, out=(0, 0, 1),
            info={"Material": "aluminium alloy",
                  "Contains": "input gear, intermediate cluster, differential with gears"})
    x0, x1 = X_TC
    n = 144
    rf, rr_ = polar(prof(P_TC, 0, r=0.022), *C_TC, n), polar(prof(P_TCR, 0, r=0.026), *C_TC, n)
    sk = Skin(*C_TC, [(x0 + 0.009, rf), (1.235, [p * 0.6 + q * 0.4 for p, q in zip(rf, rr_)]),
                      (1.310, rr_), (x1 - 0.009, rr_)])
    quad = [(1.183, 0.050), (1.346, 0.078), (1.346, 0.206), (1.183, 0.194)]
    wall = sk.shell("tcc_wall", 0.0075, mat=ALU)
    qi = offset_poly(quad, -0.015)
    lib.boolean_cut(wall, [lib.prism("cut", qi, "XY", 0.40, 0.470)])
    obs = [wall]
    obs.append(lib.prism("tcc_front", prof(P_TC, 0.003, r=0.018), "YZ", x0, x0 + 0.012,
                         holes=[circ(0, ZC, 0.0405, 40), circ(YO, ZO, 0.068, 48),
                                circ(ci[0], ci[1], 0.0166, 24), circ(*RANGE_RAIL, 0.0082, 20)],
                         mat=ALU, bevel=0.002))
    obs.append(lib.prism("tcc_rear", prof(P_TCR, 0.004, r=0.024), "YZ", x1 - 0.012, x1,
                         holes=[circ(0, ZC, 0.0405, 40), circ(YO, ZO, 0.0425, 40),
                                circ(ci[0], ci[1], 0.0166, 24)], mat=ALU, bevel=0.002))
    obs.append(lib.prism("tcc_seat", quad, "XY", 0.4285, 0.4475, holes=[qi], mat=ALU, bevel=0.0015))
    # ribs of the casting: two hoops over the sides, long ones, no bolted lid on top
    for i, (x, d0, d1) in enumerate(((1.215, -48, 62), (1.285, -48, 62), (1.262, 122, 222))):
        obs.append(sk.rib(f"tcc_hoop{i}", [(x, d0, 0.006), (x, d1, 0.006)], t=0.0065))
    for i, d in enumerate((-28, 4, 30, 160, 196, 226)):
        obs.append(sk.rib(f"tcc_long{i}", [(x0 + 0.010, d), (x1 - 0.010, d)], h=0.0060, t=0.0060))
    obs.append(sk.rib("tcc_top0", [(x0 + 0.010, 92, 0.003), (1.255, 100, 0.006), (x1 - 0.010, 92, 0.003)],
                      t=0.0065))
    obs.append(sk.rib("tcc_top1", [(x0 + 0.010, 58, 0.004), (x1 - 0.010, 72, 0.004)], t=0.0065))
    # blocks for the mounting adaptors: left four, right four faced bosses
    for k, (x, z) in enumerate(BLK_L):
        obs.append(lib.box(f"tcc_blk{k}", x - TC_DX - 0.015, x - TC_DX + 0.015, -0.1160, -0.070,
                           z - 0.014, z + 0.014, mat=ALU, bevel=0.002))
    for k, (x, z) in enumerate(((1.130, 0.506), (1.248, 0.506), (1.180, 0.616), (1.250, 0.616))):
        obs.append(lib.cyl(f"tcc_bos{k}", (x - TC_DX, 0.225, z), (x - TC_DX, 0.2480, z), 0.0150, seg=24,
                           edge=0.001, mat=ALU))
    # level plug at the back, drain boss on the slanting underside
    obs.append(lib.cyl("tcc_level_boss", (x1 - 0.002, -0.022, 0.560), (x1 + 0.006, -0.022, 0.560),
                       0.0155, seg=24, mat=ALU))
    nd = Vector((0, -0.574, -0.819))
    pd = sk.pt(1.225, math.degrees(math.atan2(0.489 - C_TC[1], -0.010 - C_TC[0])))
    obs.append(lib.cyl("tcc_drain_boss", pd - nd * 0.006, pd + nd * 0.010, 0.0170, seg=24, mat=ALU))
    # cast webs on the rear face, radiating from the two bearing bosses
    k = 0
    for (cy, cz), r0, spokes in (((0.0, ZC), 0.0625, ((70, 0.082), (110, 0.080), (150, 0.086),
                                                      (200, 0.080), (20, 0.100), (-15, 0.150))),
                                 ((YO, ZO), 0.0850, ((60, 0.118), (25, 0.098), (-20, 0.098),
                                                    (-60, 0.104), (-110, 0.100), (-150, 0.118)))):
        for an, r1 in spokes:
            c, sn = math.cos(math.radians(an)), math.sin(math.radians(an))
            ty, tz = -sn * 0.003, c * 0.003
            pts = [(cy + c * r0 - ty, cz + sn * r0 - tz), (cy + c * r0 + ty, cz + sn * r0 + tz),
                   (cy + c * r1 + ty, cz + sn * r1 + tz), (cy + c * r1 - ty, cz + sn * r1 - tz)]
            obs.append(lib.prism(f"tcc_web{k}", pts, "YZ", x1 - 0.002, x1 + 0.005, mat=ALU,
                                 bevel=0.001, bevel_seg=1))
            k += 1
    obs.append(xring("tcc_int_boss", x1 - 0.002, x1 + 0.004, 0.0240, 0.0166, ci[0], ci[1], mat=ALU))
    lib.join("transfer_casing", obs, asm=a)
    w = lib.cyl("lp0", (x1 + 0.006, -0.022, 0.560), (x1 + 0.0078, -0.022, 0.560), 0.0130, seg=24,
                mat="copper")
    q = lib.cyl("lp1", (x1 + 0.0078, -0.022, 0.560), (x1 + 0.015, -0.022, 0.560), 0.0095,
                seg=6, mat="zinc", smooth=None)
    lib.join("transfer_level_plug", [w, q], asm=a)
    w = lib.cyl("dp0", pd + nd * 0.010, pd + nd * 0.0118, 0.0145, seg=24, mat="copper")
    q = lib.cyl("dp1", pd + nd * 0.0118, pd + nd * 0.0200, 0.0105, seg=6, mat="zinc", smooth=None)
    lib.join("transfer_drain_plug", [w, q], asm=a)
    # core plugs in the front face and in the top
    xcyl("transfer_core_plug", x0 - 0.0012, x0 + 0.004, 0.0120, 0.0, 0.5225, seg=28, edge=0.001,
         mat="zinc", asm=a)
    xcyl("transfer_small_plug", x0 - 0.0010, x0 + 0.004, 0.0060, 0.0300, 0.5060, seg=20, edge=0.0008,
         mat="zinc", asm=a)
    t = sk.pt(1.200, 108)
    lib.cyl("transfer_top_plug", (t.x, t.y, t.z - 0.004), (t.x, t.y, t.z + 0.0012), 0.0080, seg=20,
            edge=0.0008, mat="zinc", asm=a)

    bot = Asm("trn_tc_bottom_cover", "Bottom cover", GRP, parent=tc,
              out=(0, 0, -1))
    cv = [lib.prism("tbc", lib.fillet2d(offset_poly(quad, 0.001), 0.010, 5), "XY", 0.4215, 0.4285, mat=ALU,
                    bevel=0.0018)]
    # shallow stiffening frame of the casting
    fr = offset_poly(quad, -0.021)
    cv.append(lib.prism("tbf", lib.fillet2d(fr, 0.010, 5), "XY", 0.4180, 0.4225,
                        holes=[lib.fillet2d(offset_poly(quad, -0.027), 0.006, 5)], mat=ALU, bevel=0.0012))
    lib.join("transfer_bottom_cover", cv, asm=bot)
    q8 = offset_poly(quad, -0.0085)
    bp = []
    for (p, q), m in zip(zip(q8, q8[1:] + q8[:1]), (3, 2, 3, 2)):
        for j in range(m):
            bp.append((p[0] + (q[0] - p[0]) * j / m, p[1] + (q[1] - p[1]) * j / m, 0.4215))
    bolts("transfer_bottom_cover_bolts", bp, (0, 0, -1), r=0.0058, h=0.0050, asm=bot)

    pto = Asm("trn_tc_rear_cover", "Rear cover (input gear bearing housing)", GRP, parent=tc,
              out=(1, 0, 0))
    b = xlathe("rcv", [(0, x1 + 0.0175), (0.0290, x1 + 0.0175), (0.0290, x1 + 0.0010), (0.0600, x1 + 0.0002),
                       (0.0600, x1 + 0.0095), (0.0560, x1 + 0.0130), (0.0385, x1 + 0.0150),
                       (0.0350, x1 + 0.0230), (0.0320, x1 + 0.0245), (0.0300, x1 + 0.0220),
                       (0, x1 + 0.0220)], seg=56, mat=ALU)
    RC = ring_pts(x1 + 0.012, 0, ZC, 0.0505, 6, 0.3)
    lg = [xcyl(f"rl{k}", x1 + 0.0004, x1 + 0.012, 0.0110, y, z, seg=20, edge=0.0008, mat=ALU)
          for k, (_, y, z) in enumerate(RC)]
    lib.join("transfer_rear_bearing_housing", [b] + lg, asm=pto)
    bolts("transfer_rear_cover_bolts", RC[:4] + RC[5:], (1, 0, 0), r=0.0075, h=0.0065, asm=pto)
    # the sixth fixing is a stud: it also holds the handbrake cable bracket and the heat shield
    _, y, z = RC[4]
    xs = x1 + 0.012
    sd = xcyl("st0", xs - 0.004, xs + 0.020, 0.0050, y, z, seg=16, mat="zinc")
    sn = xcyl("st1", xs + 0.0045, xs + 0.0130, 0.0082, y, z, seg=6, mat="zinc", smooth=None)
    lib.join("transfer_rear_cover_stud", [sd, sn], asm=pto)
    lk = lib.prism("cb0", lib.arc2d(y, z, 0.0125, 20, 200, 12) + lib.arc2d(y - 0.010, z - 0.038, 0.0110,
                                                                          200, 380, 12), "YZ", xs,
                   xs + 0.0022, holes=[circ(y, z, 0.0056, 18), circ(y - 0.010, z - 0.038, 0.0060, 18)],
                   mat="zinc", bevel=0.0004, bevel_seg=1)
    lk.name = "handbrake_cable_bracket"
    pto.add(lk)
    hs = [lib.prism("hs0", lib.fillet2d([(y - 0.014, z - 0.012), (y + 0.016, z - 0.012), (y + 0.022, z + 0.013),
                                         (y - 0.014, z + 0.013)], 0.004, 4), "YZ", xs + 0.0024, xs + 0.0042,
                    holes=[circ(y, z, 0.0056, 18)], mat="zinc", bevel=0.0004, bevel_seg=1),
          lib.prism("hs1", lib.fillet2d([(xs + 0.0024, z - 0.012), (xs + 0.052, z - 0.020), (xs + 0.052, z + 0.022),
                                         (xs + 0.0024, z + 0.013)], 0.005, 4), "XZ", y - 0.0155, y - 0.0137,
                    mat="zinc", bevel=0.0004, bevel_seg=1)]
    lib.join("handbrake_cable_heat_shield", hs, asm=pto)
    return a


def _tc_input(tc, ci):
    a = Asm("trn_tc_input_gear", "Input gear", GRP, parent=tc,
            out=(1, 0, 0), info={"Fitting": "splined to the gearbox mainshaft"})
    x0, x1 = X_TIN
    hub = xlathe("tin_hub", [(0.0152, 1.170), (0.022, 1.170), (0.022, 1.197), (0.027, 1.199),
                             (0.0295, x0 - 0.004), (0.0295, x1 + 0.004), (0.027, 1.334), (0.022, 1.336),
                             (0.022, 1.3575), (0.0200, 1.3580), (0.0200, 1.3745), (0.0152, 1.3745)],
                 closed=True, seg=40, mat=GEAR)
    # the rim is given so that its teeth are in line with the intermediate gear in that gear's plane
    xm = (X_TIM[0] + X_TIM[1]) / 2
    ph = gear_shift(0.0, TC_HX, xm - (x0 + x1) / 2, Z_TIN, TC_M1)
    g = gear("tin_gear", x0, x1, 0, ZC, Z_TIN, TC_M1, helix=TC_HX, bore=0.0290, phase=ph)
    # splined tail behind the rear bearing
    t = toothed("tin_tail", (1.3585, 0, ZC), AX, 0.0155, 26, 0.0198, 0.0218, r_in=0.0190, square=True,
                mat=GEAR)
    lib.join("transfer_input_gear", [hub, g, t], asm=a)
    bearing("transfer_input_bearing_front", 1.176, 1.196, 0, ZC, 0.040, 0.022, roller=True, asm=a)
    bearing("transfer_input_bearing_rear", 1.336, 1.356, 0, ZC, 0.040, 0.022, roller=True, asm=a)
    xring("transfer_input_oil_seal", 1.1665, 1.1745, 0.040, 0.0222, mat="rubber", asm=a)

    b = Asm("trn_tc_intermediate", "Intermediate gear cluster", GRP, parent=tc, out=(0, -1, 0),
            info={"Construction": "three gears on one hub", "Bearings": "two taper roller bearings"})
    y, z = ci
    ph2 = mesh_phase(Z_TIN, 0.0, (0, ZC), 36, ci)
    xh = (X_TIH[0] + X_TIH[1]) / 2
    low = gear("tim_low", 1.252, 1.281, y, z, 16, TC_M2, helix=-TC_HX, bore=0.0215)
    g2 = gear("tim_in", X_TIM[0], X_TIM[1], y, z, 36, TC_M1, helix=-TC_HX, bore=0.0300, phase=ph2)
    g3 = gear("tim_high", X_TIH[0], X_TIH[1], y, z, 36, TC_M1, helix=-TC_HX, bore=0.0300, phase=ph2)
    body = xlathe("tim_body", [(0.0215, 1.252), (0.026, 1.252), (0.026, X_TIM[0]), (0.044, X_TIM[0] + 0.001),
                               (0.044, X_TIM[1] - 0.001), (0.038, X_TIM[1]), (0.038, X_TIH[0]),
                               (0.044, X_TIH[0] + 0.001), (0.044, X_TIH[1] - 0.001), (0.0314, X_TIH[1]),
                               (0.0314, 1.3165), (0.0215, 1.313)], y, z, closed=True, seg=40, mat=GEAR)
    lib.join("transfer_intermediate_gear", [low, g2, g3, body], asm=b)
    sh = shaft("tim_shaft", [(X_TC[0] + 0.0004, X_TC[1] + 0.0030, 0.0163),
                             (X_TC[1] + 0.0030, X_TC[1] + 0.0225, 0.0110)], y, z, mat=ST)
    b.add(sh)
    sh.name = "transfer_intermediate_shaft"
    bearing("transfer_intermediate_bearing_front", 1.253, 1.269, y, z, 0.0215, 0.0163, roller=True,
            asm=b)
    bearing("transfer_intermediate_bearing_rear", 1.319, 1.338, y, z, 0.031, 0.0163, roller=True,
            asm=b)
    xring("transfer_intermediate_spacer", 1.270, 1.318, 0.0195, 0.0166, y, z, mat=BRG, asm=b)
    for k, x in enumerate((1.2700, 1.3170)):
        xring(f"transfer_intermediate_circlip_{k}", x - 0.0008, x + 0.0004, 0.0213, 0.0197, y, z,
              mat=ST, asm=b)
    # anti-rotation plate with its bolt, and the big nut: all at the rear end (IPC p.196)
    xp = X_TC[1] + 0.0042
    pl = lib.prism("tim_plate", lib.fillet2d([(y - 0.019, z - 0.017), (y + 0.017, z - 0.019),
                                              (y + 0.021, z + 0.008), (y + 0.012, z + 0.030),
                                              (y - 0.006, z + 0.036), (y - 0.021, z + 0.014)], 0.006, 4),
                   "YZ", xp, xp + 0.0035, holes=[circ(y, z, 0.0114, 24)], mat="zinc", bevel=0.0008, bevel_seg=1)
    pb = bolts("tim_plate_bolt", [(xp + 0.0035, y + 0.0030, z + 0.0280)], (1, 0, 0), r=0.0058,
               h=0.0050)
    lib.join("transfer_intermediate_retaining_plate", [pl, pb], asm=b)
    n0 = xring("tn0", xp + 0.0035, xp + 0.0060, 0.0185, 0.0112, y, z, mat="zinc")
    n1 = lib.cyl("tn1", (xp + 0.0058, y, z), (xp + 0.0160, y, z), 0.0165, seg=6, mat="zinc", smooth=None)
    lib.join("transfer_intermediate_nut", [n0, n1], asm=b)
    return ph2


def _tc_diff(tc, ci, ph_int):
    a = Asm("trn_tc_diff", "Centre differential", GRP, parent=tc, out=(0, 0, -1), info={
        "Type": "bevel gear, symmetrical",
        "Purpose": "splits torque between front and rear axles",
        "Lock": "manual, by dog clutch",
    })
    xc = XD
    # rear half of the case with the long hollow shaft that carries the range gears
    rear = xlathe("diff_rear", [(0.078, xc), (0.078, xc + 0.012), (0.066, xc + 0.014),
                                (0.064, xc + 0.029), (0.050, xc + 0.043), (0.030, xc + 0.045),
                                (0.0235, xc + 0.048), (0.0235, 1.362), (0.0165, 1.362),
                                (0.0165, xc + 0.037), (0.046, xc + 0.035), (0.055, xc + 0.025),
                                (0.055, xc + 0.003), (0.0636, xc + 0.0012), (0.0636, xc)], YO, ZO,
                  closed=True, seg=64, mat=GEAR)
    spl = toothed("diff_rear_spl", (1.2885, YO, ZO), AX, 0.0200, 30, 0.0232, 0.0252,
                  r_in=0.0225, square=True, mat=GEAR)
    CSH = [lambda: lib.cyl("cut", (xc, YO - 0.0632, ZO), (xc, YO + 0.0632, ZO), 0.0082, seg=24),
           lambda: lib.cyl("cut", (xc, YO, ZO - 0.0632), (xc, YO, ZO + 0.0632), 0.0082, seg=24)]
    lib.boolean_cut(rear, [q() for q in CSH])
    lib.join("diff_case_rear", [rear, spl], asm=a)
    f = Asm("trn_tc_diff_case_F", "Differential case, front half", GRP, parent=a,
            out=(-1, 0, 0))
    front = xlathe("diff_front", [(0.0165, 1.132), (0.028, 1.132), (0.028, xc - 0.045),
                                  (0.050, xc - 0.043), (0.066, xc - 0.030), (0.0765, xc - 0.022),
                                  (0.078, xc - 0.019), (0.078, xc), (0.0636, xc), (0.0636, xc - 0.0012),
                                  (0.055, xc - 0.003), (0.055, xc - 0.025),
                                  (0.046, xc - 0.035), (0.0165, xc - 0.037)], YO, ZO, closed=True,
                   seg=64, mat=GEAR)
    # eight big bolts, each in its own pocket (IPC p.194)
    H = ring_pts(xc - 0.0085, YO, ZO, 0.0690, 8, 0.2)
    lib.boolean_cut(front, [xcyl("cut", xc - 0.060, xc - 0.0085, 0.0102, y, z, seg=24) for _, y, z in H]
                    + [q() for q in CSH])
    dg = toothed("diff_front_dogs", (1.132, YO, ZO), AX, 0.007, 24, 0.0275, 0.0315, r_in=0.027,
                 square=True, mat=GEAR)
    lib.join("diff_case_front", [front, dg], asm=f)
    bolts("diff_case_bolts", H, (-1, 0, 0), r=0.0078, h=0.0085, washer=False, mat=STD, asm=f)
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
        # dished thrust washer behind each planet
        lib.lathe(f"diff_planet_washer_{i}", [(0.0083, 0.0063), (0.0188, 0.0063), (0.0242, -0.0002),
                                              (0.0252, 0.0004), (0.0194, 0.0075), (0.0083, 0.0075)],
                  origin=tuple(c + d * 0.0355), axis=tuple(d), seg=36, closed=True, mat="brass", asm=gs)
    for i, d in enumerate(((0, 1, 0), (0, 0, 1))):
        d = Vector(d)
        sh = lib.cyl(f"dcs{i}", tuple(c - d * 0.0600), tuple(c + d * 0.0600), 0.008, seg=20, edge=0.001,
                     mat=BRG)
        # the two shafts are halved where they cross
        s = 1 if i else -1
        lib.boolean_cut(sh, [lib.box("cut", xc - 0.02 if s < 0 else xc, xc if s < 0 else xc + 0.02,
                                     YO - 0.0085, YO + 0.0085, ZO - 0.0085, ZO + 0.0085, bevel=0.0)])
        gs.add(sh)
        sh.name = f"diff_cross_shaft_{i}"
    xring("diff_cross_shaft_retaining_ring", xc - 0.0010, xc + 0.0010, 0.0632, 0.0603, YO, ZO, seg=56,
          mat=ST, asm=gs)
    for s, nm in ((-1, "front"), (1, "rear")):
        xa, xb = sorted((xc + s * 0.0362, xc + s * 0.0372))
        xring(f"diff_thrust_washer_{nm}", xa, xb, 0.031, 0.0165, YO, ZO, mat="brass", asm=gs)
    bearing("diff_bearing_front", 1.142, XD - 0.045, YO, ZO, 0.042, 0.028, roller=True, asm=a)
    bearing("diff_bearing_rear", 1.342, 1.3595, YO, ZO, 0.042, 0.0235, roller=True, asm=a)
    lib.prism("diff_bearing_nut", circ(YO, ZO, 0.031, 8), "YZ", 1.3600, 1.3660,
              holes=[circ(YO, ZO, 0.0168, 28)], mat=ST, bevel=0.0006, bevel_seg=1, asm=a)

    # range gears and the high/low selector ------------------------------------------------
    co = (YO, ZO)
    lo = Asm("trn_tc_low_gear", "Low range gear", GRP, parent=tc, out=(1, 0, 0),
             info={"Ratio": "3.32:1"})
    xl = (X_LOW[0] + X_LOW[1]) / 2
    ph_l = gear_shift(mesh_phase(16, 0.0, ci, 40, co), TC_HX, (1.252 + 1.281) / 2 - xl, 40, TC_M2)
    g = gear("tlow_g", X_LOW[0], X_LOW[1], YO, ZO, 40, TC_M2, helix=TC_HX, bore=0.0237,
             phase=ph_l, hub_r=0.040, recess=0.0070)
    d = dog_teeth("tlow_dog", X_LOW[1] - 0.001, X_LOW[1] + 0.006, 0.045, 0.0237, YO, ZO)
    lib.join("transfer_low_gear", [g, d], asm=lo)
    hi = Asm("trn_tc_high_gear", "High range gear", GRP, parent=tc, out=(1, 0, 0),
             info={"Ratio": "1.41:1"})
    xh = (X_HIGH[0] + X_HIGH[1]) / 2
    ph_h = gear_shift(mesh_phase(36, ph_int, ci, 38, co), TC_HX, (X_TIH[0] + X_TIH[1]) / 2 - xh, 38, TC_M1)
    g = gear("thigh_g", X_HIGH[0], X_HIGH[1], YO, ZO, 38, TC_M1, helix=TC_HX, bore=0.0237,
             phase=ph_h, hub_r=0.036)
    d = dog_teeth("thigh_dog", X_HIGH[0] - 0.006, X_HIGH[0] + 0.001, 0.045, 0.0237, YO, ZO)
    lib.join("transfer_high_gear", [g, d], asm=hi)
    xring("transfer_high_gear_bush", X_HIGH[1] + 0.0005, 1.3418, 0.034, 0.0237, YO, ZO, mat="brass",
          asm=hi)

    hb = Asm("trn_tc_range_selector", "High/low selector fork and sleeve", GRP, parent=tc,
             out=(0, 1, 0), info={"Positions": "high - neutral - low"})
    xm = 1.2985
    dog_teeth("transfer_range_hub", xm - 0.0085, xm + 0.0085, 0.045, 0.0252, YO, ZO, mat=ST, asm=hb)
    ro = 0.054
    # sleeve with three grooves, the fork rides in the middle one (IPC p.201)
    xlathe("transfer_range_sleeve", [(0.0452, xm - 0.0085), (ro - 0.001, xm - 0.0085), (ro - 0.001, xm - 0.0070),
                                     (ro - 0.0025, xm - 0.0068), (ro - 0.0025, xm - 0.0058),
                                     (ro, xm - 0.0055), (ro, xm - 0.0037),
                                     (ro - 0.004, xm - 0.0037), (ro - 0.004, xm + 0.0037),
                                     (ro, xm + 0.0037), (ro, xm + 0.0055), (ro - 0.0025, xm + 0.0058),
                                     (ro - 0.0025, xm + 0.0068), (ro - 0.001, xm + 0.0070),
                                     (ro - 0.001, xm + 0.0085), (0.0452, xm + 0.0085)],
           YO, ZO, closed=True, seg=56, mat=GEAR, asm=hb)
    rail = RANGE_RAIL
    fork("transfer_range_fork", xm, ro - 0.001, rail, c=co, span=62, t=0.006, asm=hb)
    sh = lib.cyl("trs", (1.1312, *rail), (1.334, *rail), 0.0078, seg=24, edge=0.001, mat=BRG)
    lib.boolean_cut(sh, [lib.ring("cut", (x - 0.0013, *rail), (x + 0.0013, *rail), 0.0100, 0.0064)
                         for x in (1.206, 1.217, 1.228)])
    hb.add(sh)
    sh.name = "transfer_range_selector_shaft"
    return a


def _tc_front(tc):
    # housing ---------------------------------------------------------------------------
    a = Asm("trn_tc_front_housing", "Front output housing", GRP, parent=tc, out=(-1, 0, 0),
            info={"Contains": "front output shaft and differential lock dog clutch"})
    xf = X_TC[0]
    n = 96
    cc = (YO, ZO)
    c0, c1 = [0.0430] * n, [0.0465] * n
    q0 = polar(prof(lib.rect2d(0.0690, 0.2120, 0.4680, 0.6140), 0, r=0.022), *cc, n)
    q1 = polar(prof(lib.rect2d(0.0680, 0.2130, 0.4670, 0.6150), 0, r=0.018), *cc, n)
    sk = Skin(*cc, [(XB_F + 0.026, c0), (XB_F + 0.043, c1), (1.0790, q0), (xf - 0.010, q1)])
    wall = sk.shell("tfh_wall", 0.0075, mat=ALU)
    lib.boolean_cut(wall, [lib.box("cut", 1.0960, 1.1340, 0.060, 0.082, 0.4900, 0.5820, bevel=0.0)])
    fl = lib.prism("tfh_flange", sec(YO, ZO, 0.082, 5.0, 64), "YZ", xf - 0.012, xf,
                   holes=[circ(YO, ZO, 0.064, 48)], mat=ALU, bevel=0.0015)
    # raised part over the range selector shaft, hollow behind
    tw = lib.box("tfh_tower", 1.1240, xf - 0.0002, 0.0965, 0.2160, 0.6080, 0.6460, mat=ALU, bevel=0.003)
    lib.boolean_cut(tw, [lib.box("cut", 1.1300, xf + 0.01, 0.1030, 0.2095, 0.6165, 0.6400, bevel=0.0)])
    obs = [wall, fl, tw]
    for i, (an, x0) in enumerate(((180, 1.086), (0, 1.090), (-22, 1.090), (270, 1.090), (300, 1.090),
                                  (240, 1.090), (22, 1.090))):
        if an == 180:
            continue
        obs.append(sk.rib(f"tfh_rib{i}", [(1.060, an, 0.004), (1.082, an, 0.005), (xf - 0.011, an, 0.005)],
                          t=0.0055))
    obs.append(lib.cyl("tfh_lug", (1.1300, 0.2225, 0.6320), (xf - 0.0004, 0.2225, 0.6320), 0.0085, seg=20,
                       edge=0.0008, mat=ALU))
    obs.append(xring("tfh_collar", XB_F + 0.0262, XB_F + 0.0340, 0.0475, 0.0360, YO, ZO, seg=48, mat=ALU))
    # bosses: detent and warning-lamp switch on the outer side
    obs.append(lib.cyl("tfh_b0", (1.100, 0.205, 0.5920), (1.100, 0.2190, 0.5920), 0.0110, seg=22, mat=ALU))
    obs.append(lib.cyl("tfh_b1", (1.128, 0.205, 0.5920), (1.128, 0.2190, 0.5920), 0.0110, seg=22, mat=ALU))
    lib.join("transfer_front_output_housing", obs, asm=a)
    bolts("transfer_front_housing_bolts",
          [(xf - 0.012, YO + sy * 0.0745, ZO + sz * 0.0745) for sy in (-1, 1) for sz in (-1, 1)]
          + [(xf - 0.012, YO + 0.0785, ZO), (xf - 0.012, YO, ZO - 0.0785), (xf - 0.012, YO - 0.0785, ZO)],
          (-1, 0, 0), r=0.0058, h=0.0060, washer=False, asm=a)
    bolts("transfer_front_housing_long_bolt", [(1.1300, 0.2225, 0.6320)], (-1, 0, 0), r=0.0058, h=0.0060,
          washer=False, asm=a)
    # side cover towards the gearbox: stepped outline, ribs, seven M8 screws (IPC p.191)
    sc = Asm("trn_tc_side_cover", "Front output housing side cover", GRP, parent=a, out=(0, -1, 0))
    o = [(1.0850, 0.4800), (1.1450, 0.4800), (1.1450, 0.6010), (1.1080, 0.6010), (1.1040, 0.5900),
         (1.0850, 0.5830)]
    y1, y0 = 0.0676, 0.0616
    cv = [lib.prism("sc0", lib.fillet2d(o, 0.007, 4), "XZ", y0, y1, mat=ALU, bevel=0.0012)]
    for k, (x0_, x1_, z0_, z1_) in enumerate(((1.0970, 1.1350, 0.5180, 0.5220), (1.0970, 1.1350, 0.5580, 0.5620),
                                             (1.1135, 1.1170, 0.4920, 0.5900), (1.0955, 1.0990, 0.4920, 0.5760),
                                             (1.1335, 1.1365, 0.4920, 0.5900))):
        cv.append(lib.box(f"sc{k + 1}", x0_, x1_, y0 - 0.0028, y0 + 0.001, z0_, z1_, mat=ALU, bevel=0.0010, bevel_seg=1))
    lib.join("transfer_side_cover", cv, asm=sc)
    bolts("transfer_side_cover_bolts", [(x, y0, z) for x, z in
                                        ((1.0905, 0.4860), (1.1150, 0.4860), (1.1395, 0.4860),
                                         (1.0905, 0.5300), (1.1395, 0.5400), (1.0905, 0.5760),
                                         (1.1395, 0.5950))], (0, -1, 0), r=0.0052, h=0.0052,
          washer=False, asm=sc)
    # humped cross-shaft housing on top, six M8 x 55 (IPC p.191)
    cs = Asm("trn_tc_cross_housing", "Cross shaft housing", GRP, parent=a, out=(0, 0, 1), info={
        "Contains": "high/low cross shaft"})
    zt = 0.6462
    hp = [lib.prism("ch0", lib.rect2d(1.1235, 1.1645, 0.0965, 0.2160, 0.005), "XY", zt, zt + 0.0075, mat=ALU,
                    bevel=0.0012),
          lib.box("ch1", 1.1290, 1.1590, 0.1135, 0.1490, zt + 0.004, 0.6900, mat=ALU, bevel=0.002)]
    prf = lambda w, h: [(1.1440 - w, zt + 0.005), (1.1440 - w, h - 0.008), (1.1440 - w * 0.55, h),
                        (1.1440 + w * 0.55, h), (1.1440 + w, h - 0.008), (1.1440 + w, zt + 0.005)]
    hp.append(lib.loft("ch2", [[(x, y, z) for x, z in prf(w, h)] for y, w, h in
                               ((0.1450, 0.0095, 0.6860), (0.1650, 0.0085, 0.6840), (0.1950, 0.0085, 0.6820),
                                (0.2120, 0.0085, 0.6700))], mat=ALU, bevel=0.002))
    hp.append(lib.cyl("ch3", (1.1440, 0.0985, 0.6660), (1.1440, 0.1150, 0.6660), 0.0110, seg=24, mat=ALU))
    CB = [(x, y) for x in (1.1292, 1.1588) for y in (0.1045, 0.1620, 0.2080)]
    for k, (x, y) in enumerate(CB):
        hp.append(lib.cyl(f"ch_l{k}", (x, y, zt + 0.001), (x, y, zt + 0.0140), 0.0066, seg=18, edge=0.0006,
                          mat=ALU))
    lib.join("transfer_cross_shaft_housing", hp, asm=cs)
    bolts("transfer_cross_shaft_housing_bolts", [(x, y, zt + 0.0140) for x, y in CB], (0, 0, 1), r=0.0054,
          h=0.0055, washer=False, asm=cs)
    lib.cyl("transfer_cross_shaft_cup_plug", (1.1440, 0.2100, 0.6620), (1.1440, 0.2132, 0.6620), 0.0065,
            seg=24, edge=0.0008, mat="zinc", asm=cs)
    # cross shaft; its arm is on the gearbox side and takes the connecting rod of the lever (IPC p.191, 203)
    ax = [lib.cyl("ca0", (1.1440, 0.0915, 0.6660), (1.1440, 0.1960, 0.6660), 0.0065, seg=22, mat=ST),
          lib.prism("ca1", lib.fillet2d([(1.1535, 0.6570), (1.1540, 0.6745), (*A_ROD_IN(0.0065, 0.0075),),
                                         (*A_ROD_IN(-0.0075, -0.0010),)], 0.005, 5), "XZ", 0.0920, 0.0965,
                    mat=STD, bevel=0.0006, bevel_seg=1)]
    lib.join("transfer_cross_shaft", ax, asm=cs)
    # breather: banjo bolt and pipe with a hooked end
    by = 0.2010
    br = [lib.cyl("tb0", (1.1440, by, 0.6775), (1.1440, by, 0.6870), 0.0072, seg=20, mat="zinc"),
          lib.cyl("tb1", (1.1440, by, 0.6870), (1.1440, by, 0.6915), 0.0060, seg=6, mat="zinc", smooth=None),
          lib.tube("tb2", [(1.1480, by + 0.004, 0.6830), (1.1540, by + 0.022, 0.6830),
                           (1.1600, by + 0.028, 0.7050), (1.1750, by + 0.020, 0.7420),
                           (1.1950, by + 0.006, 0.7420), (1.1990, by + 0.004, 0.7290)], 0.0028, seg=10,
                   fillet=0.008, mat="zinc")]
    lib.join("transfer_breather", br, asm=cs)

    # front output shaft + flange -----------------------------------------------------------
    o = Asm("trn_tc_front_output", "Front output shaft and flange", GRP, parent=tc,
            out=(-1, 0, 0))
    P = XB_F
    core = shaft("tfo_core", [(P + 0.0020, P + 0.0300, 0.0128), (P + 0.0300, P + 0.0490, 0.0170),
                              (P + 0.0490, 1.1070, 0.0142), (1.1070, 1.1340, 0.0132),
                              (1.1340, XD - 0.039, 0.0140), (XD - 0.039, XD - 0.0240, 0.0132)], YO, ZO,
                 mat=ST)
    # toothed belt half way along the shaft (IPC p.200 pos.1)
    s0 = toothed("tfo_belt", (1.0850, YO, ZO), AX, 0.0125, 12, 0.0180, 0.0225, r_in=0.0135, square=True,
                 mat=ST)
    s1 = toothed("tfo_spl1", (1.1000, YO, ZO), AX, 0.0330, 22, 0.0130, 0.0148, r_in=0.0125,
                 square=True, mat=ST)
    s2 = toothed("tfo_spl2", (XD - 0.038, YO, ZO), AX, 0.0140, 22, 0.0130, 0.0146, r_in=0.0125,
                 square=True, mat=ST)
    lib.join("transfer_front_output_shaft", [core, s0, s1, s2], asm=o)
    xlathe("transfer_front_flange", [(0.0130, P + 0.0130), (0.0220, P + 0.0130), (0.0220, P),
                                     (0.0470, P), (0.0470, P + 0.0100), (0.0310, P + 0.0120),
                                     (0.0270, P + 0.0160), (0.0270, P + 0.0295), (0.0130, P + 0.0295)],
           YO, ZO, closed=True, seg=56, mat=ST, asm=o)
    nt = [lib.cyl("fn0", (P + 0.0010, YO, ZO), (P + 0.0110, YO, ZO), 0.0160, seg=6, mat="zinc", smooth=None),
          xring("fn1", P + 0.0108, P + 0.0130, 0.0190, 0.0129, YO, ZO, mat="zinc")]
    lib.join("transfer_front_flange_nut", nt, asm=o)
    xlathe("transfer_front_mud_shield", [(0.027, P + 0.0195), (0.0440, P + 0.0195), (0.0470, P + 0.0225),
                                         (0.0470, P + 0.0255), (0.0455, P + 0.0255), (0.0432, P + 0.0210),
                                         (0.027, P + 0.0210)],
           YO, ZO, closed=True, seg=44, mat="zinc", asm=o)
    # four studs for the propeller shaft
    st = []
    for k, (x, y, z) in enumerate(ring_pts(P, YO, ZO, 0.0375, 4, math.pi / 4)):
        st.append(lib.cyl(f"fs{k}", (P - 0.0185, y, z), (P + 0.0125, y, z), 0.0046, seg=16, edge=0.0006,
                          mat="zinc"))
        st.append(lib.cyl(f"fh{k}", (P + 0.0098, y, z), (P + 0.0145, y, z), 0.0072, seg=20, mat="zinc"))
    lib.join("transfer_front_flange_studs", st, asm=o)
    bearing("transfer_front_output_bearing", P + 0.0310, P + 0.0480, YO, ZO, 0.0350, 0.017, asm=o)
    xring("transfer_front_oil_seal", P + 0.0262, P + 0.0302, 0.0350, 0.027, YO, ZO, mat="rubber", asm=o)

    # diff lock ---------------------------------------------------------------------------
    d = Asm("trn_tc_difflock", "Differential lock", GRP, parent=tc,
            out=(0, 0, 1), info={
                "Principle": "locks the front output shaft to the differential case"})
    sl = xlathe("tdl_sleeve", [(0.0150, 1.1050), (0.0335, 1.1050), (0.0335, 1.1070), (0.0312, 1.1075),
                               (0.0312, 1.1090), (0.034, 1.1095), (0.034, 1.1145), (0.0295, 1.1145),
                               (0.0295, 1.1215), (0.034, 1.1215), (0.034, 1.1265), (0.0150, 1.1265)],
                YO, ZO, closed=True, seg=40, mat=GEAR)
    dg = toothed("tdl_dogs", (1.1265, YO, ZO), AX, 0.004, 24, 0.0275, 0.0315, r_in=0.016,
                 square=True, phase=0.5, mat=GEAR)
    lib.join("difflock_dog_sleeve", [sl, dg], asm=d)
    zr = ZO + 0.0535
    # U-shaped fork with two ears on the long selector shaft
    f0 = fork("dlf", 1.118, 0.033, (YO, zr), c=(YO, ZO), span=88, t=0.006)
    e1 = xring("dle", 1.0885, 1.0935, 0.0125, 0.0078, YO, zr, seg=24, mat=ST)
    br_ = lib.box("dlb", 1.0890, 1.1100, YO - 0.0105, YO - 0.0075, zr - 0.0085, zr + 0.0085, mat=ST,
                  bevel=0.0008, bevel_seg=1)
    lib.join("difflock_fork", [f0, e1, br_], asm=d)
    sh = lib.cyl("dls", (1.0810, YO, zr), (1.1602, YO, zr), 0.0076, seg=24, edge=0.001, mat=BRG)
    lib.boolean_cut(sh, [lib.box("cut", 1.0960, 1.1030, YO + 0.0050, YO + 0.02, zr - 0.02, zr + 0.02, bevel=0.0),
                         lib.box("cut", 1.0820, 1.0860, YO - 0.02, YO + 0.02, zr + 0.0055, zr + 0.02, bevel=0.0)])
    d.add(sh)
    sh.name = "difflock_selector_shaft"
    lib.spring("difflock_spring", (1.1345, YO, zr), 0.0100, 0.0012, 0.0215, turns=6, seg=6,
               per_turn=14, axis=(1, 0, 0), mat=ST, asm=d)
    for k, x in enumerate((1.1330, 1.1580)):
        xring(f"difflock_spring_clip_{k}", x - 0.0006, x + 0.0006, 0.0118, 0.0072, YO, zr, seg=28, mat=STD,
              asm=d)
    # round cover on top with three bolts, arm, nut and the U-shaped link (IPC p.200 pos.9-16)
    lc = Asm("trn_tc_difflock_cover", "Differential lock operating housing", GRP, parent=a, out=(0, 0, 1))
    lx, ly, z0 = 1.0985, 0.1560, 0.6148
    base = lib.cyl("lc0", (lx, ly, z0), (lx, ly, z0 + 0.0065), 0.0180, seg=36, edge=0.001, mat=ALU)
    neck = lib.cyl("lc1", (lx, ly, z0 + 0.006), (lx, ly, z0 + 0.0125), 0.0100, seg=28, edge=0.001, mat=ALU)
    ob = [base, neck]
    LP = [(lx + 0.0215 * math.cos(q), ly + 0.0215 * math.sin(q)) for q in (math.radians(d_) for d_ in
                                                                           (-35, 85, 205))]
    for k, (x, y) in enumerate(LP):
        ob.append(lib.cyl(f"lc_e{k}", (x, y, z0), (x, y, z0 + 0.0065), 0.0070, seg=20, edge=0.0008, mat=ALU))
    lib.join("difflock_cover", ob, asm=lc)
    bolts("difflock_cover_bolts", [(x, y, z0 + 0.0065) for x, y in LP], (0, 0, 1), r=0.0052, h=0.0050,
          washer=False, asm=lc)
    ps = lib.cyl("lp0", (lx, ly, zr - 0.006), (lx, ly, z0 + 0.0250), 0.0050, seg=20, mat=ST)
    pa = lib.box("lp1", lx - 0.0040, lx + 0.0040, ly - 0.0125, ly + 0.001, zr - 0.0050, zr + 0.0050, mat=ST,
                 bevel=0.0010, bevel_seg=1)
    lib.join("difflock_pivot_shaft", [ps, pa], asm=lc)
    ex, ey = lx + 0.0060, ly + 0.0280
    am = lib.prism("la0", lib.fillet2d([(lx - 0.0105, ly - 0.0095), (lx + 0.0105, ly - 0.0095),
                                        (ex + 0.0075, ey + 0.0075), (ex - 0.0070, ey + 0.0075)], 0.0055, 5),
                   "XY", z0 + 0.0127, z0 + 0.0157, holes=[lib.circle2d(ex, ey, 0.0027, 16)], mat="zinc",
                   bevel=0.0005, bevel_seg=1)
    nn = lib.cyl("la1", (lx, ly, z0 + 0.0158), (lx, ly, z0 + 0.0232), 0.0078, seg=6, mat="zinc", smooth=None)
    lib.join("difflock_arm", [am, nn], asm=lc)
    fy = ey + 0.0200
    lib.tube("difflock_link", [(ex, ey, z0 + 0.0095), (ex, ey, z0 + 0.0330), (ex, fy, z0 + 0.0330),
                               (ex, fy, z0 + 0.0170)], 0.0024, seg=10, fillet=0.006, mat="zinc", asm=lc)
    # detent plug and warning-lamp switch
    dp = lib.cyl("dt0", (1.128, 0.2190, 0.5920), (1.128, 0.2225, 0.5920), 0.0075, seg=6, mat="zinc", smooth=None)
    s0 = lib.cyl("dt1", (1.100, 0.2190, 0.5920), (1.100, 0.2250, 0.5920), 0.0098, seg=6, mat="zinc", smooth=None)
    s1 = lib.cyl("dt2", (1.100, 0.2250, 0.5920), (1.100, 0.2370, 0.5920), 0.0070, seg=18, edge=0.001,
                 mat="plastic_black")
    s2 = [lib.box(f"dt3{k}", 1.0975 + 0.004 * k, 1.0985 + 0.004 * k, 0.2365, 0.2430, 0.5895, 0.5945,
                  mat="brass", bevel=0.0) for k in (0, 1)]
    lib.join("difflock_detent_plug_and_switch", [dp, s0, s1] + s2, asm=a)
    return a


def _tc_rear(tc):
    x1 = X_TC[1]
    a = Asm("trn_tc_rear_housing", "Rear output housing (speedometer drive)", GRP, parent=tc,
            out=(1, 0, 0), info={"Contains": "rear output shaft bearing and speedometer drive worm"})
    n = 96
    cc = (YO, ZO)
    sk = Skin(*cc, [(x1 + 0.004, [0.0560] * n), (x1 + 0.024, [0.0510] * n), (1.4155, [0.0470] * n)])
    fl = lib.prism("trh_flange", sec(YO, ZO, 0.0750, 3.0, 56), "YZ", x1, x1 + 0.010,
                   holes=[circ(YO, ZO, 0.0480, 40)], mat=ALU, bevel=0.0015)
    obs = [sk.shell("trh_wall", 0.0085, mat=ALU), fl]
    for i, an in enumerate((45, 105, 165, 285, 345)):
        obs.append(sk.rib(f"trh_rib{i}", [(x1 + 0.009, an, 0.013), (1.396, an, 0.004), (1.4145, an, 0.002)],
                          t=0.0055))
    for k, (_, y, z) in enumerate(ring_pts(0, YO, ZO, 0.0560, 4, math.pi / 4)):
        obs.append(lib.cyl(f"trh_bl{k}", (1.3920, y, z), (1.4158, y, z), 0.0090, seg=20, edge=0.0008, mat=ALU))
    # speedometer pinion boss, low on the inner side, across the worm
    xs = 1.3760
    u = Vector((0, -0.690, -0.724)).normalized()
    c = Vector((xs, YO, ZO)) + Vector((0, u.z, -u.y)) * 0.0
    obs.append(lib.cyl("trh_sb", c + u * 0.0420, c + u * 0.0820, 0.0150, seg=28, edge=0.001, mat=ALU))
    lib.boolean_cut(obs[-1], [lib.cyl("cut", c + u * 0.0300, c + u * 0.0900, 0.0099, seg=28)])
    lib.boolean_cut(obs[0], [lib.cyl("cut", c + u * 0.0300, c + u * 0.0900, 0.0100, seg=28)])
    lib.join("transfer_rear_output_housing", obs, asm=a)
    bolts("transfer_rear_housing_bolts", ring_pts(x1 + 0.010, YO, ZO, 0.0668, 6, 0.26), (1, 0, 0),
          r=0.0068, h=0.0065, washer=False, asm=a)
    # speedometer drive: blue plastic pinion in a turned housing under a spring plate (IPC p.198)
    sp = Asm("trn_speedo_drive", "Speedometer drive pinion", GRP, parent=a, out=tuple(u))
    hs = lib.lathe("sd0", [(0.0050, 0.0), (0.0098, 0.0), (0.0098, 0.0170), (0.0135, 0.0170), (0.0135, 0.0210),
                           (0.0090, 0.0210), (0.0090, 0.0300), (0.0076, 0.0310), (0.0076, 0.0400),
                           (0.0050, 0.0400)], origin=tuple(c + u * 0.0650), axis=tuple(u), seg=32, closed=True,
                   mat="alu")
    sp.add(hs)
    hs.name = "speedo_pinion_housing"
    pg = toothed("sd1", tuple(c + u * 0.0300), tuple(u), 0.0190, 14, 0.0052, 0.0078, helix=0.35,
                 mat="trn_blue")
    ps = lib.cyl("sd2", c + u * 0.0480, c + u * 0.0900, 0.0046, seg=16, mat="trn_blue")
    lib.join("speedo_drive_pinion", [pg, ps], asm=sp)
    M = _frame(c + u * 0.0862, u, (1, 0, 0))
    rp = lib.prism("sd3", lib.fillet2d([(-0.0115, -0.0105), (0.0115, -0.0105), (0.0115, 0.0105),
                                        (0.0040, 0.0235), (-0.0040, 0.0235), (-0.0115, 0.0105)], 0.003, 4),
                   "XY", 0.0, 0.0014, holes=[lib.circle2d(0, 0, 0.0092, 24)], mat="zinc", bevel=0.0003, bevel_seg=1)
    _tf(rp, M)
    rb = bolts("sd4", [(0, 0.0190, 0.0014)], (0, 0, 1), r=0.0042, h=0.0038, shank=0.010, sr=0.0025)
    _tf(rb, M)
    lib.join("speedo_pinion_retainer", [rp, rb], asm=sp)

    o = Asm("trn_tc_rear_output", "Rear output shaft and flange", GRP, parent=tc,
            out=(1, 0, 0))
    core = shaft("tro_core", [(XD + 0.0240, 1.3664, 0.0140), (1.3664, 1.3676, 0.0200),
                              (1.3675, 1.4050, 0.0170), (1.4050, 1.4920, 0.0128)], YO, ZO, mat=ST)
    s1 = toothed("tro_spl", (XD + 0.0240, YO, ZO), AX, 0.0140, 22, 0.0138, 0.0152, r_in=0.013,
                 square=True, mat=ST)
    lib.join("transfer_rear_output_shaft", [core, s1], asm=o)
    P = XB_R
    xf = P - 0.010          # the drum centre (10 mm) is sandwiched behind this flange
    fg = xlathe("trf", [(0.0130, 1.4058), (0.0270, 1.4058), (0.0270, xf - 0.016),
                        (0.0310, xf - 0.012), (0.0500, xf - 0.012), (0.0500, xf),
                        (0.0225, xf), (0.0225, xf - 0.0120), (0.0130, xf - 0.0120)],
                YO, ZO, closed=True, seg=56, mat=ST)
    H = ring_pts(0, YO, ZO, 0.0375, 4, math.pi / 4)
    lib.boolean_cut(fg, [xcyl("cut", xf - 0.03, xf + 0.01, 0.0052, y, z, seg=20) for _, y, z in H])
    o.add(fg)
    fg.name = "transfer_rear_flange"
    nt = [lib.cyl("rn0", (xf - 0.0100, YO, ZO), (xf + 0.0020, YO, ZO), 0.0165, seg=6, mat="zinc", smooth=None),
          xring("rn1", xf - 0.0120, xf - 0.0098, 0.0195, 0.0129, YO, ZO, mat="zinc")]
    lib.join("transfer_rear_flange_nut", nt, asm=o)
    bolts("transfer_rear_flange_bolts", [(xf - 0.012, y, z) for _, y, z in H],
          (-1, 0, 0), r=0.0068, h=0.006, washer=False, shank=0.041, sr=0.0046, asm=o)
    # from the front: worm, spacer, bearing, circlip, seal, mud shield (IPC p.198)
    toothed("speedo_worm", (1.3680, YO, ZO), AX, 0.0140, 6, 0.0195, 0.0235, r_in=0.0172, helix=1.1,
            slices=8, mat=ST, asm=o)
    xring("transfer_rear_spacer", 1.3822, 1.3868, 0.0225, 0.0172, YO, ZO, mat=BRG, asm=o)
    bearing("transfer_rear_output_bearing", 1.3870, 1.4035, YO, ZO, 0.0382, 0.017, asm=o)
    cr = lib.prism("transfer_rear_circlip", lib.arc2d(YO, ZO, 0.0392, 100, 440, 48)
                   + lib.arc2d(YO, ZO, 0.0345, 440, 100, 48), "YZ", 1.4037, 1.4050, mat=STD, asm=o)
    xring("transfer_rear_oil_seal", 1.4060, 1.4140, 0.0385, 0.027, YO, ZO, mat="rubber", asm=o)
    xlathe("transfer_rear_mud_shield", [(0.0270, 1.4230), (0.0410, 1.4230), (0.0440, 1.4200),
                                        (0.0452, 1.4205), (0.0418, 1.4245), (0.0270, 1.4245)], YO, ZO,
           closed=True, seg=44, mat="zinc", asm=o)
    return a


# ======================================================================================
# transmission brake (IPC p.204)
# ======================================================================================
def _brake(tc):
    a = Asm("trn_brake", "Transmission brake (handbrake)", GRP, parent=tc, out=(1, 0, 0),
            info={"Type": "drum, on the transfer box rear output shaft",
                  "Operation": "mechanical, by handbrake lever"})
    xb = 1.416
    xlathe("brake_backplate", [(0.0470, xb), (0.0660, xb), (0.0690, xb - 0.0040), (0.0900, xb - 0.0040),
                               (0.0930, xb), (0.1040, xb), (0.1075, xb + 0.0040), (0.1100, xb + 0.0095),
                               (0.1080, xb + 0.0095), (0.1050, xb + 0.0045), (0.1035, xb + 0.0030),
                               (0.0920, xb + 0.0030), (0.0890, xb - 0.0010), (0.0700, xb - 0.0010),
                               (0.0670, xb + 0.0030), (0.0470, xb + 0.0030)],
           YO, ZO, closed=True, seg=72, mat=STD, asm=a)
    bolts("brake_backplate_bolts", ring_pts(xb + 0.0030, YO, ZO, 0.056, 4, 0.785), (1, 0, 0),
          r=0.0072, h=0.0060, asm=a)
    xs0, xs1 = 1.428, 1.468
    xm = (xs0 + xs1) / 2
    sh = Asm("trn_brake_shoes", "Brake shoes", GRP, parent=a, out=(1, 0, 0),
             info={"Quantity": "2"})
    for nm, a0, a1 in (("R", -68, 68), ("L", 112, 248)):
        rim = lib.prism(f"shoe_rim_{nm}", lib.arc2d(YO, ZO, 0.1005, a0, a1, 28)
                        + lib.arc2d(YO, ZO, 0.0975, a1, a0, 28), "YZ", xs0, xs1, mat=STD,
                        bevel=0.0006, bevel_seg=1)
        lin = lib.prism(f"shoe_lining_{nm}", lib.arc2d(YO, ZO, 0.1045, a0 + 5, a1 - 5, 28)
                        + lib.arc2d(YO, ZO, 0.1003, a1 - 5, a0 + 5, 28), "YZ", xs0 + 0.002,
                        xs1 - 0.002, mat="brake_lining", bevel=0.0006, bevel_seg=1)
        web = lib.prism(f"shoe_web_{nm}", lib.arc2d(YO, ZO, 0.098, a0 - 4, a1 + 4, 28)
                        + lib.arc2d(YO, ZO, 0.072, a1 + 4, a0 - 4, 28), "YZ", xm - 0.002,
                        xm + 0.002, mat=STD, bevel=0.0006, bevel_seg=1)
        lib.join(f"brake_shoe_{nm}", [rim, lin, web], asm=sh)
    # return springs: a short one at the top, a long double one with a plain middle at the bottom
    xsp = xm - 0.0090

    def spring_y(nm, z, coils, y0, y1):
        o = []
        for k, (c0, c1) in enumerate(coils):
            o.append(lib.spring(f"{nm}c{k}", (xsp, YO + c0, ZO + z), 0.0044, 0.0010, c1 - c0,
                                turns=max(6, int((c1 - c0) / 0.0026)), seg=6, per_turn=12, axis=(0, 1, 0),
                                mat=ST))
        ends = [y0] + [v for c in coils for v in c] + [y1]
        for k in range(0, len(ends), 2):
            p, q = ends[k], ends[k + 1]
            pts = [(xsp, YO + p, ZO + z), (xsp, YO + q, ZO + z)]
            if k == 0:
                pts = [(xm + 0.003, YO + p, ZO + z)] + pts
            if k == len(ends) - 2:
                pts = pts + [(xm + 0.003, YO + q, ZO + z)]
            o.append(lib.tube(f"{nm}w{k}", pts, 0.0010, seg=6, fillet=0.002, mat=ST))
        return lib.join(nm, o, asm=sh)
    spring_y("brake_spring_upper", 0.0840, [(-0.0170, 0.0170)], -0.0330, 0.0330)
    spring_y("brake_spring_lower", -0.0640, [(-0.0330, -0.0110), (0.0110, 0.0330)], -0.0460, 0.0460)
    # shoe hold-downs: pin through the backplate, cup, spring
    hd = []
    for k, an in enumerate((0.0, 197.0)):
        y, z = YO + 0.0850 * math.cos(math.radians(an)), ZO + 0.0850 * math.sin(math.radians(an))
        hd.append(xcyl(f"hd0{k}", 1.4105, 1.4640, 0.0019, y, z, seg=12, mat="zinc"))
        hd.append(xcyl(f"hd1{k}", 1.4095, 1.4118, 0.0050, y, z, seg=18, mat="zinc"))
        hd.append(lib.spring(f"hd2{k}", (xm + 0.0025, y, z), 0.0052, 0.0008, 0.0090, turns=4, seg=6,
                             per_turn=14, axis=(1, 0, 0), mat=ST))
        hd.append(xlathe(f"hd3{k}", [(0.0019, 1.4610), (0.0072, 1.4595), (0.0078, 1.4600), (0.0072, 1.4622),
                                     (0.0019, 1.4630)], y, z, closed=True, seg=22, mat="zinc"))
    lib.join("brake_shoe_hold_downs", hd, asm=sh)
    # handbrake lever on one shoe and the strut to the other
    lv = lib.prism("bl0", lib.arc2d(YO, ZO, 0.0925, 103, 172, 20)
                   + [(YO - 0.0850, ZO - 0.0010), (YO - 0.0705, ZO + 0.0010)]
                   + lib.arc2d(YO, ZO, 0.0770, 168, 103, 20), "YZ", xm + 0.0028, xm + 0.0058, mat="zinc",
                   bevel=0.0006, bevel_seg=1)
    y, z = YO + 0.0850 * math.cos(math.radians(107)), ZO + 0.0850 * math.sin(math.radians(107))
    lp = xcyl("bl1", xm - 0.0050, xm + 0.0085, 0.0045, y, z, seg=20, edge=0.0006, mat="zinc")
    lib.join("brake_shoe_lever", [lv, lp], asm=sh)
    stp = [(1.4425, YO - 0.0430), (1.4455, YO - 0.0430), (1.4455, YO - 0.0360), (1.4545, YO - 0.0360),
           (1.4545, YO - 0.0430), (1.4590, YO - 0.0430), (1.4590, YO - 0.0200), (1.4555, YO - 0.0140),
           (1.4555, YO + 0.0140), (1.4590, YO + 0.0200), (1.4590, YO + 0.0430), (1.4505, YO + 0.0430),
           (1.4505, YO + 0.0360), (1.4455, YO + 0.0360), (1.4455, YO + 0.0430), (1.4425, YO + 0.0430)]
    lib.prism("brake_shoe_strut", stp, "XY", ZO + 0.0600, ZO + 0.0635, mat="zinc", bevel=0.0005, bevel_seg=1, asm=sh)
    # adjuster at the bottom: housing with a stepped foot, two wedges, squared bolt through the backplate
    ad = [lib.box("ad0", xb + 0.0031, 1.4600, YO - 0.0165, YO + 0.0165, ZO - 0.0960, ZO - 0.0740, mat=STD,
                  bevel=0.002),
          lib.prism("ad1", lib.fillet2d([(YO - 0.0245, ZO - 0.0990), (YO + 0.0245, ZO - 0.0990),
                                         (YO + 0.0185, ZO - 0.0700), (YO - 0.0185, ZO - 0.0700)], 0.004, 4),
                    "YZ", xb + 0.0030, xb + 0.0070, mat=STD, bevel=0.0008, bevel_seg=1)]
    for s in (-1, 1):
        w = lib.cyl(f"ad2{s}", (xm, YO + s * 0.0150, ZO - 0.0850), (xm, YO + s * 0.0255, ZO - 0.0850), 0.0062,
                    seg=20, edge=0.0006, mat=ST)
        lib.boolean_cut(w, [lib.box("cut", xm - 0.0023, xm + 0.0023, *sorted((YO + s * 0.0205, YO + s * 0.03)),
                                    ZO - 0.095, ZO - 0.075, bevel=0.0)])
        ad.append(w)
    ad.append(lib.cyl("ad3", (xb - 0.0140, YO, ZO - 0.0850), (xb + 0.0035, YO, ZO - 0.0850), 0.0052, seg=4,
                      mat="zinc", smooth=None))
    ad.append(lib.cyl("ad4", (xb - 0.0040, YO, ZO - 0.0850), (xb + 0.0035, YO, ZO - 0.0850), 0.0085, seg=24,
                      mat=STD))
    lib.join("brake_adjuster", ad, asm=a)

    dr = Asm("trn_brake_drum", "Brake drum", GRP, parent=a, out=(1, 0, 0),
             info={"Material": "cast iron", "Mounting": "on the rear output shaft flange"})
    xe = XB_R
    dm = xlathe("brake_drum", [(0.1055, 1.4275), (0.1135, 1.4275), (0.1150, 1.4295), (0.1150, 1.4360),
                               (0.1125, 1.4380), (0.1125, 1.4765), (0.1100, 1.4805), (0.0985, 1.4825),
                               (0.0955, 1.4895), (0.0920, 1.4920), (0.0580, 1.4920), (0.0545, 1.4940),
                               (0.0525, xe), (0.0236, xe), (0.0236, xe - 0.0099), (0.0520, xe - 0.0099),
                               (0.0540, 1.4850), (0.0880, 1.4850), (0.0915, 1.4820), (0.0935, 1.4755),
                               (0.1055, 1.4735)], YO, ZO, closed=True, seg=80, mat="cast_iron")
    H = ring_pts(0, YO, ZO, 0.0375, 4, math.pi / 4)
    lib.boolean_cut(dm, [xcyl("cut", 1.47, 1.51, 0.0053, y, z, seg=20) for _, y, z in H]
                    + [lib.cone("cut", (xe - 0.0062, YO, ZO - 0.0375), (xe + 0.0010, YO, ZO - 0.0375), 0.0042,
                                0.0096, seg=24)])
    dr.add(dm)
    dm.name = "brake_drum"
    sc = lib.cone("sc0", (xe - 0.0062, YO, ZO - 0.0375), (xe - 0.0006, YO, ZO - 0.0375), 0.0038, 0.0082,
                  seg=24, mat="zinc")
    lib.boolean_cut(sc, [lib.box("cut", xe - 0.0024, xe + 0.001, YO - 0.0009, YO + 0.0009, ZO - 0.0450,
                                 ZO - 0.0300, bevel=0.0)])
    dr.add(sc)
    sc.name = "brake_drum_screw"
    return a


# ======================================================================================
# transfer gear lever: cast unit on the front output housing (IPC p.190, 202, 203)
# ======================================================================================
def _rr(hx, hy, p=6.0, n=40):
    out = []
    for k in range(n):
        t = 2 * math.pi * k / n
        c, s = math.cos(t), math.sin(t)
        out.append((math.copysign(abs(c) ** (2 / p), c) * hx, math.copysign(abs(s) ** (2 / p), s) * hy))
    return out


def _transfer_lever(tc):
    px, py, pz = S.P_TRANSFER_LEVER
    px -= TC_DX
    a = Asm("trn_transfer_lever", "Transfer gear lever", GRP, parent=tc, out=(0, 0, 1), info={
        "Fore-Aft": "high / neutral / low",
        "Left-Right": "centre differential lock",
    })
    hx, y0, y1, z0, z1 = 0.0215, 0.0580, 0.1140, 0.7500, 0.8000
    yc = (y0 + y1) / 2
    hy = (y1 - y0) / 2
    # --- casting: open box on a stem, with a foot for four bolts
    walls = lib.prism("tb0", lib.rect2d(px - hx, px + hx, y0, y1, 0.005), "XY", z0, z1,
                      holes=[lib.rect2d(px - hx + 0.0055, px + hx - 0.0055, y0 + 0.0055, y1 - 0.0055, 0.004)],
                      mat=ALU, bevel=0.0015)
    floor = lib.box("tb1", px - hx + 0.002, px + hx - 0.002, y0 + 0.002, y1 - 0.002, z0, z0 + 0.0055, mat=ALU,
                    bevel=0.001, bevel_seg=1)
    stem = lib.prism("tb2", lib.fillet2d([(0.1120, 0.6965), (0.1480, 0.6965), (0.1320, 0.7180), (0.1130, 0.7620),
                                          (0.0800, 0.7560), (0.0980, 0.7300)], 0.006, 4), "YZ", px - 0.0150,
                     px + 0.0180, mat=ALU, bevel=0.0025)
    fx0, fx1, fy0, fy1 = 1.1175, 1.1600, 0.1010, 0.1590
    zf = 0.6904
    foot = lib.prism("tb3", lib.rect2d(fx0, fx1, fy0, fy1, 0.007), "XY", zf, zf + 0.0075, mat=ALU, bevel=0.0012)
    obs = [walls, floor, stem, foot]
    F = [(fx0 + 0.0075, fy0 + 0.0075), (fx1 - 0.0075, fy0 + 0.0075), (fx0 + 0.0075, fy1 - 0.0075),
         (fx1 - 0.0075, fy1 - 0.0075)]
    hh = (0.0230, 0.0230, 0.0110, 0.0110)        # two long bolts through tall bosses, two short ones
    for k, ((x, y), h) in enumerate(zip(F, hh)):
        obs.append(lib.cyl(f"tb4{k}", (x, y, zf + 0.0005), (x, y, zf + h), 0.0074, seg=20, edge=0.0008, mat=ALU))
    ZS = 0.7740                                  # cross shaft
    for y_, s in ((y0, -1), (y1, 1)):
        obs.append(lib.cyl(f"tb5{s}", (px, y_ - s * 0.002, ZS), (px, y_ + s * 0.0030, ZS), 0.0165, seg=32,
                           edge=0.0008, mat=ALU))
    lib.join("transfer_lever_housing", obs, asm=a)
    bolts("transfer_lever_housing_bolts", [(x, y, zf + h) for (x, y), h in zip(F, hh)], (0, 0, 1), r=0.0056,
          h=0.0055, washer=False, asm=a)
    # oval end cover with two countersunk screws, towards the gearbox
    ye = y0 - 0.0030
    ov = [lib.prism("te0", lib.arc2d(px + 0.0125, ZS - 0.0080, 0.0070, -100, 40, 10)
                    + lib.arc2d(px, ZS, 0.0135, 15, 100, 10) + lib.arc2d(px - 0.0125, ZS + 0.0080, 0.0070, 80, 220, 10)
                    + lib.arc2d(px, ZS, 0.0135, 195, 280, 10), "XZ", ye - 0.0050, ye, mat=ALU, bevel=0.0010, bevel_seg=1),
          lib.cyl("te1", (px, ye - 0.0075, ZS), (px, ye - 0.0045, ZS), 0.0075, seg=24, edge=0.0008, mat=ALU)]
    lib.join("transfer_lever_end_cover", ov, asm=a)
    sc = []
    for k, s in enumerate((-1, 1)):
        x, z = px + s * 0.0125, ZS - s * 0.0080
        w = lib.cyl(f"ts{k}", (x, ye - 0.0062, z), (x, ye - 0.0040, z), 0.0042, seg=20, edge=0.0008, mat="zinc")
        lib.boolean_cut(w, [lib.box("cut", x - 0.0032, x + 0.0032, ye - 0.0070, ye - 0.0054, z - 0.0005,
                                    z + 0.0005, bevel=0.0),
                            lib.box("cut", x - 0.0005, x + 0.0005, ye - 0.0070, ye - 0.0054, z - 0.0032,
                                    z + 0.0032, bevel=0.0)])
        sc.append(w)
    lib.join("transfer_lever_cover_screws", sc, asm=a)
    # --- top: rubber grommet under a pressed frame, four M6 screws, cable tie round its neck
    def S_(h, p, z, n=40):
        return [(px + x, yc + y, z) for x, y in _rr(h[0], h[1], p, n)]
    dy = py - yc                                 # the neck follows the lever
    sec_ = [S_((hx - 0.0005, hy - 0.0005), 9, z1 + 0.0002), S_((hx - 0.0005, hy - 0.0005), 9, z1 + 0.0032),
            S_((0.0122, 0.0165), 7, z1 + 0.0034), S_((0.0122, 0.0165), 7, z1 + 0.0085)]
    for r, z, p in ((0.0195, 0.0120, 3.0), (0.0200, 0.0150, 2.6), (0.0125, 0.0180, 2.2), (0.0118, 0.0205, 2),
                    (0.0165, 0.0235, 2), (0.0168, 0.0265, 2), (0.0098, 0.0300, 2), (0.0092, 0.0330, 2),
                    (0.0092, 0.0410, 2), (0.0100, 0.0420, 2), (0.0100, 0.0445, 2), (0.0066, 0.0450, 2)):
        f = min(1.0, (z - 0.0085) / 0.012)
        sec_.append([(x, y + dy * f, zz) for x, y, zz in S_((r, r), p, z1 + z)])
    lib.loft("transfer_lever_grommet", sec_, mat="rubber", asm=a)
    lib.prism("transfer_lever_grommet_plate", lib.rect2d(px - hx, px + hx, y0, y1, 0.005), "XY", z1 + 0.0034,
              z1 + 0.0056, holes=[lib.rect2d(px - 0.0128, px + 0.0128, yc - 0.0172, yc + 0.0172, 0.004)],
              mat="zinc", bevel=0.0005, bevel_seg=1, asm=a)
    bolts("transfer_lever_grommet_bolts", [(px + sx * (hx - 0.0045), yc + sy * (hy - 0.0050), z1 + 0.0056)
                                           for sx in (-1, 1) for sy in (-1, 1)], (0, 0, 1), r=0.0042, h=0.0042,
          asm=a)
    zt = z1 + 0.0370
    t0 = lib.ring("tt0", (px, py, zt - 0.0020), (px, py, zt + 0.0020), 0.0103, 0.0092, seg=30, mat="plastic_black")
    t1 = lib.box("tt1", px - 0.0140, px - 0.0098, py - 0.0025, py + 0.0025, zt - 0.0025, zt + 0.0025,
                 mat="plastic_black", bevel=0.0005, bevel_seg=1)
    t2 = lib.box("tt2", px - 0.0132, px - 0.0121, py - 0.0020, py + 0.0020, zt - 0.0200, zt - 0.0020,
                 mat="plastic_black", bevel=0.0003, bevel_seg=1)
    lib.join("transfer_lever_grommet_tie", [t0, t1, t2], asm=a)
    # --- cross shaft with the seat of the lever, operating arm on its outer end
    cs = [lib.cyl("tc0", (px, y0 + 0.0010, ZS), (px, y1 + 0.0110, ZS), 0.0070, seg=22, mat=ST),
          lib.ring("tc1", (px, py, ZS - 0.0065), (px, py, ZS + 0.0065), 0.0125, 0.0080, seg=28, mat=ST)]
    lib.join("transfer_lever_cross_shaft", cs, asm=a)
    BX, BZ = px - 0.0330, 0.7600                 # upper pin of the connecting rod
    ya = y1 + 0.0036
    ar = lib.prism("to0", lib.arc2d(px, ZS, 0.0125, -75, 105, 14) + lib.arc2d(BX, BZ, 0.0062, 110, 290, 10),
                   "XZ", ya, ya + 0.0060, holes=[lib.circle2d(px, ZS, 0.0070, 20)], mat=STD, bevel=0.0010, bevel_seg=1)
    ck = lib.cyl("to1", (px + 0.0145, ya + 0.0030, ZS - 0.0110), (px + 0.0145, ya + 0.0030, ZS + 0.0120), 0.0032,
                 seg=6, mat="zinc", smooth=None)
    ce = lib.box("to2", px + 0.0090, px + 0.0185, ya, ya + 0.0060, ZS - 0.0085, ZS + 0.0085, mat=STD,
                 bevel=0.0010, bevel_seg=1)
    lib.join("transfer_operating_arm", [ar, ck, ce], asm=a)
    # --- lever and knob
    kx, ky, kz = 1.080 - TC_DX, 0.080, 1.020
    P = Vector((px, py, pz))
    d = (Vector((kx, ky, kz)) - P).normalized()
    end = Vector((kx, ky, kz)) - d * 0.010
    rod = lib.cyl("tl_rod", tuple(P - d * 0.0120), tuple(end), 0.0060, seg=18, mat=STD)
    bl = lib.sphere("tl_ball", tuple(P), 0.0088, seg=20, rings=10, mat=ST)
    lib.join("transfer_lever_arm", [rod, bl], asm=a)
    lib.lathe("transfer_lever_knob", [(0, -0.0130), (0.0085, -0.0130), (0.0100, -0.0115), (0.0135, -0.0030),
                                      (0.0185, 0.0060), (0.0205, 0.0090), (0.0208, 0.0120), (0.0198, 0.0130),
                                      (0.0200, 0.0150), (0.0185, 0.0215), (0.0145, 0.0265), (0.0080, 0.0290),
                                      (0, 0.0295)],
              origin=tuple(end), axis=tuple(d), seg=40, mat="plastic_black", asm=a)
    # --- connecting rod: clevis at each end, cranked in the middle
    lx, lz = ROD_LO
    yb = ya + 0.0030
    yl = 0.0942
    rv = (Vector((lx, yl, lz)) - Vector((BX, yb, BZ))).normalized()
    ob = []

    def clevis(nm, x, y, z, sgn, t):
        """fork over a flat arm t thick; sgn: the body lies this way along z"""
        o = []
        for s in (-1, 1):
            ys = sorted((y + s * (t / 2 + 0.0004), y + s * (t / 2 + 0.0030)))
            o.append(lib.prism(f"{nm}e{s}", lib.arc2d(x, z, 0.0056, 0 if sgn < 0 else 180, 180 if sgn < 0 else 360, 10)
                               + [(x - 0.0056, z + sgn * 0.0170), (x + 0.0056, z + sgn * 0.0170)], "XZ", *ys,
                               mat="zinc", bevel=0.0005, bevel_seg=1))
        zz = sorted((z + sgn * 0.0100, z + sgn * 0.0200))
        o.append(lib.box(nm + "b", x - 0.0056, x + 0.0056, y - t / 2 - 0.0030, y + t / 2 + 0.0030, *zz,
                         mat="zinc", bevel=0.0010, bevel_seg=1))
        return o
    ob += clevis("ct", BX, yb, BZ, -1, 0.0060)
    ob += clevis("cb", lx, yl, lz, 1, 0.0045)
    za, zb_ = BZ - 0.0195, lz + 0.0195
    ob.append(lib.tube("cr", [(BX, yb, za), (BX, yb, za - 0.0065), (lx, yl, zb_ + 0.0110), (lx, yl, zb_)], 0.0036,
                       seg=12, fillet=0.006, mat="zinc"))
    ob.append(lib.cyl("cn", (lx, yl, zb_ + 0.0005), (lx, yl, zb_ + 0.0060), 0.0066, seg=6, mat="zinc", smooth=None))
    lib.join("transfer_connecting_rod", ob, asm=a)
    pn = []
    for k, (x, y, z, t) in enumerate(((BX, yb, BZ, 0.0060), (lx, yl, lz, 0.0045))):
        w = t / 2 + 0.0030
        pn.append(lib.cyl(f"cp{k}", (x, y - w - 0.0016, z), (x, y + w + 0.0020, z), 0.0026, seg=16, mat=ST))
        pn.append(lib.cyl(f"ch{k}", (x, y + w, z), (x, y + w + 0.0018, z), 0.0046, seg=18, mat=ST))
        pn.append(lib.box(f"cc{k}", x - 0.0050, x + 0.0050, y - w - 0.0014, y - w - 0.0004, z - 0.0042,
                          z + 0.0042, mat=STD, bevel=0.0003, bevel_seg=1))
    lib.join("transfer_clevis_pins", pn, asm=a)
    # --- differential-lock arm: flat pressing on a pivot pin, hooked under the link of the lock
    dl = Asm("trn_difflock_arm", "Differential lock operating arm", GRP, parent=a, out=(-1, 0, 0))
    X = px - hx - 0.0210                         # its plane, ahead of the connecting rod
    ZH = 0.6440
    mid = [(0.0760, 0.7900), (0.0800, 0.7680), (0.1080, 0.7300), (0.1440, 0.7000), (0.1940, 0.6700),
           (0.1940, ZH)]
    w = 0.0060
    L_, R_ = [], []
    for i, p in enumerate(mid):
        p0 = Vector(mid[max(i - 1, 0)])
        p1 = Vector(mid[min(i + 1, len(mid) - 1)])
        t = (p1 - p0).normalized()
        n = Vector((-t.y, t.x))
        L_.append(tuple(Vector(p) + n * w))
        R_.append(tuple(Vector(p) - n * w))
    st = lib.prism("da0", lib.fillet2d(L_ + R_[::-1], 0.005, 4), "YZ", X - 0.0025, X, mat="zinc", bevel=0.0004, bevel_seg=1)
    hk = lib.prism("da1", lib.rect2d(X - 0.0025, 1.1105, 0.1880, 0.2000, 0.002), "XY", ZH - 0.0010, ZH + 0.0015,
                   mat="zinc", bevel=0.0004, bevel_seg=1)
    lib.boolean_cut(hk, [lib.box("cut", 1.1010, 1.1080, 0.1890, 0.1990, ZH - 0.01, ZH + 0.01, bevel=0.0)])
    lib.join("difflock_operating_arm", [st, hk], asm=dl)
    qy, qz = 0.0800, 0.7680
    pv = [lib.cyl("dp0", (X - 0.0060, qy, qz), (px - hx + 0.002, qy, qz), 0.0038, seg=16, mat="zinc"),
          lib.cyl("dp1", (px - hx - 0.0060, qy, qz), (px - hx, qy, qz), 0.0066, seg=6, mat="zinc", smooth=None),
          lib.cyl("dp2", (X, qy, qz), (X + 0.0030, qy, qz), 0.0080, seg=22, mat="plastic_black"),
          lib.cyl("dp3", (X - 0.0050, qy, qz), (X - 0.0025, qy, qz), 0.0080, seg=22, mat="plastic_black"),
          lib.box("dp4", X - 0.0064, X - 0.0050, qy - 0.0050, qy + 0.0050, qz - 0.0045, qz + 0.0045, mat=STD,
                  bevel=0.0003, bevel_seg=1)]
    lib.join("difflock_arm_pivot", pv, asm=dl)
    bolts("difflock_arm_top_bolt", [(X, 0.0765, 0.7850)], (1, 0, 0), r=0.0042, h=0.0040, asm=dl)
    return a


# ======================================================================================
# propshafts (IPC p.206-207, trade photos propshaft_p098/p099)
# ======================================================================================
UJ = 0.042          # flange face -> universal-joint centre
TUBE_R = 0.0255
EAR_I, EAR_O, EAR_W = 0.0270, 0.0398, 0.0170


def _yoke(name, C, zdir, xdir, kind, asm, mat="paint_chassis"):
    """Forged U-joint yoke. Local Z points from the joint centre towards the yoke's own shaft or
    flange, the two ears sit on the local X axis, each with a bored hole for its bearing cup."""
    M = _frame(C, zdir, xdir)
    zb = 0.0325
    u = lib.fillet2d([(-EAR_O, -0.022, 0.0), (-EAR_O, zb - 0.004, 0.012), (-0.022, zb, 0.006), (0.022, zb, 0.006),
                      (EAR_O, zb - 0.004, 0.012), (EAR_O, -0.022, 0.0), (EAR_I, -0.022, 0.0),
                      (EAR_I, 0.0215, 0.010), (-EAR_I, 0.0215, 0.010), (-EAR_I, -0.022, 0.0)], 0.0, 6)
    body = lib.prism(name + "_u", u, "XZ", -EAR_W, EAR_W, mat=mat)
    cut = [lib.cyl("cut", (-0.06, 0, 0), (0.06, 0, 0), 0.0134, seg=32)]
    for s in (-1, 1):           # round the ends of the ears, waist them towards the root
        cut.append(lib.prism("cut", [(s * (EAR_W + 0.01), -EAR_W * math.sin(0.12))]
                             + [(s * EAR_W * math.cos(q), -EAR_W * math.sin(q))
                                for q in (0.12 + (math.pi / 2 - 0.12) * k / 8 for k in range(9))]
                             + [(-s * 0.0004, -EAR_W), (-s * 0.0004, -0.032), (s * (EAR_W + 0.01), -0.032)], "YZ", -0.06, 0.06))
    lib.boolean_cut(body, cut)
    obs = [body]
    if kind == "flange":
        fl = lib.lathe(name + "_fl", [(0, 0.0290), (0.0200, 0.0290), (0.0250, UJ - 0.0095), (0.0470, UJ - 0.0080),
                                      (0.0470, UJ), (0.0185, UJ), (0.0185, UJ - 0.0040), (0, UJ - 0.0040)],
                       axis=(0, 0, 1), seg=56, mat=mat)
        lib.boolean_cut(fl, [lib.cyl("cut", (0.0375 * math.cos(q), 0.0375 * math.sin(q), UJ - 0.02),
                                     (0.0375 * math.cos(q), 0.0375 * math.sin(q), UJ + 0.01), 0.0054, seg=18)
                             for q in (math.pi / 4 + math.pi / 2 * k for k in range(4))])
        obs.append(fl)
    elif kind == "weld":
        obs.append(lib.lathe(name + "_neck", [(0, 0.0280), (0.0205, 0.0280), (0.0230, 0.0400), (0.0265, 0.0450),
                                              (0.0285, 0.0490), (0.0285, 0.0540), (TUBE_R + 0.0008, 0.0560),
                                              (TUBE_R + 0.0008, 0.0620), (0, 0.0620)], axis=(0, 0, 1), seg=44,
                             mat=mat))
    else:  # sliding yoke: long sleeve with an internal spline
        obs.append(lib.lathe(name + "_sleeve", [(0, 0.0280), (0.0205, 0.0280), (0.0225, 0.0400), (0.0225, 0.0560),
                                                (0.0215, 0.0580), (0.0215, 0.1120), (0.0172, 0.1120),
                                                (0.0172, 0.0560), (0, 0.0560)], axis=(0, 0, 1), seg=40, mat=mat))
        obs.append(_nipple(name + "_nipple", (0.0, 0.0205, 0.0480), (0, 1, 0)))
    for o in obs:
        _tf(o, M)
    return lib.join(name, obs, asm=asm)


def _nipple(name, p, d):
    """Grease nipple: hexagon and a small ball tip."""
    return lib.join(name, [
        lib.lathe(name + "0", [(0, 0), (0.0036, 0), (0.0036, 0.0045), (0.0022, 0.0055), (0.0017, 0.0080),
                               (0.0023, 0.0090), (0.0022, 0.0100), (0.0010, 0.0108), (0, 0.0108)], origin=p,
                  axis=d, seg=12, mat="zinc")])


def _spider(name, C, a1, a2, asm):
    C = Vector(C)
    ax = [Vector(a1).normalized(), Vector(a2).normalized()]
    obs, clips = [], []
    for i, v in enumerate(ax):
        obs.append(lib.cyl(f"{name}_arm{i}", tuple(C - v * 0.0280), tuple(C + v * 0.0280), 0.0088,
                           seg=20, mat=ST))
        o = ax[1 - i]
        for s in (-1, 1):
            obs.append(lib.lathe(f"{name}_cup{i}{s}", [(0, 0.0245), (0.0108, 0.0245), (0.0112, 0.0262),
                                                       (0.0132, 0.0266), (0.0132, 0.0372), (0.0124, 0.0380),
                                                       (0, 0.0380)], origin=tuple(C), axis=tuple(v * s), seg=28,
                                 mat=BRG))
            ring_ = lib.prism(f"{name}_clip{i}{s}", lib.arc2d(0, 0, 0.0133, 25, 335, 28)
                              + lib.arc2d(0, 0, 0.0112, 335, 25, 28), "XY", 0.0382, 0.0392, mat=STD)
            clips.append(_tf(ring_, _frame(C, v * s, o)))
    obs.append(lib.sphere(name + "_c", tuple(C), 0.0135, seg=20, rings=10, mat=ST))
    e = (ax[0] + ax[1]).normalized()
    obs.append(_nipple(name + "_nipple", tuple(C + e * 0.0125), tuple(e)))
    lib.join(name + "_circlips", clips, asm=asm)
    return lib.join(name, obs, asm=asm)


def _propshaft(key, label, P0, n0, P1, n1, slip, info):
    """P0/P1: flange faces (transfer box / axle pinion); n0/n1: unit vectors from each
    flange face towards the shaft. slip = 'a' (sliding joint at P0) or 'b' (at P1).
    The bolts at the transfer box belong to its flanges; here they only get their nuts."""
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
                            0.0375 * math.sin(math.radians(45 + 90 * k)), -0.0080))
               for k in range(4)]
        bolts(f"{key}_flange_nuts_{sfx}", pts, tuple(n), r=0.0070, h=0.0080, washer=False, asm=fa)
        if tag == "b":          # four bolts through the pinion flange of the axle, heads behind it
            bolts(f"{key}_flange_bolts_{sfx}", [q - n * 0.0161 for q in pts], tuple(-n), r=0.0070,
                  h=0.0058, washer=False, shank=0.0270, sr=0.0046, asm=fa)
        ua = Asm(f"{key}_uj_{sfx}", f"Universal joint spider, {ru}", GRP, parent=top,
                 out=(0, -1, 0), info={"Bearings": "4 needle roller, in cups"})
        _spider(f"{key}_spider_{sfx}", E, side, w, ua)
    # sliding joint
    sj = Asm(f"{key}_slip", "Sliding joint", GRP, parent=top, out=tuple(-v),
             info={"Purpose": "takes up shaft length changes with suspension travel"})
    _yoke(f"{key}_slip_yoke", Es, v, w, "slip", sj)
    # short black cup over the end of the splined sleeve; no clips (STC2955)
    gt = Asm(f"{key}_gaiter", "Sliding joint gaiter", GRP, parent=top,
             out=(0, 0, -1))
    lib.lathe(f"{key}_gaiter_boot", [(0.0217, 0.0760), (0.0262, 0.0760), (0.0268, 0.0775), (0.0268, 0.0830),
                                     (0.0300, 0.0850), (0.0322, 0.0900), (0.0322, 0.0960), (0.0300, 0.1010),
                                     (0.0292, 0.1040), (0.0292, 0.1190), (0.0284, 0.1200), (0.0278, 0.1190),
                                     (0.0278, 0.1050), (0.0296, 0.0960), (0.0296, 0.0905), (0.0280, 0.0875),
                                     (0.0217, 0.0850)], origin=tuple(Es), axis=tuple(v), seg=48, closed=True,
              mat="rubber", asm=gt, smooth=60)
    # shaft: splined stub in a collared sleeve + tube + welded yoke
    tube = lib.lathe(f"{key}_tube_body", [(0, 0.0620), (0.0148, 0.0620), (0.0148, 0.1140), (0.0265, 0.1145),
                                          (0.0275, 0.1155), (0.0275, 0.1700), (0.0300, 0.1715), (0.0300, 0.1785),
                                          (0.0270, 0.1800), (TUBE_R, 0.1840), (TUBE_R, L - 0.0600),
                                          (0, L - 0.0600)], origin=tuple(Es),
                     axis=tuple(v), seg=48, mat="paint_chassis")
    spl = toothed(f"{key}_tube_spl", tuple(Es + v * 0.0640), tuple(v), 0.0480, 16, 0.0146, 0.0170,
                  r_in=0.0140, square=True, mat=ST)
    wy = _yoke(f"{key}_weld_yoke", Ew, -v, w, "weld", None)
    bal = lib.box(f"{key}_balance", 0.0, 0.028, -0.009, 0.009, TUBE_R - 0.0008, TUBE_R + 0.0018,
                  mat="paint_chassis", bevel=0.0005, bevel_seg=1)
    _tf(bal, _frame(Es + v * (L * 0.55), w, v))
    lib.join(f"{key}_tube", [tube, spl, wy, bal], asm=top)
    return top


# ======================================================================================
def _tree(root):
    out, k = [root], 0
    while k < len(out):
        out += out[k].children()
        k += 1
    return out


def _handbrake_cable(tc):
    """From the lever's bracket on the seat box, over the box, down its left rear corner, through the bracket on the
    rear cover to the brake backplate (IPC p.275; the route between the ends is by eye). Car coordinates."""
    a = Asm("trn_handbrake_cable", "Handbrake cable", GRP, parent=tc, out=(0.3, -1, 0.3))
    y = -0.120
    route = [(1.030, y, 0.915), (1.150, -0.140, 0.913), (1.300, -0.150, 0.834), (1.334, -0.110, 0.640), (1.330, -0.030, 0.602),
             (1.322, 0.030, 0.585), (1.336, 0.0545, 0.562), (1.3455, 0.0545, 0.560)]
    lib.tube("handbrake_cable_outer", route, 0.0042, seg=14, fillet=0.045, fillet_n=8, mat="plastic_black", asm=a)
    lib.tube("handbrake_cable_sleeve", [(1.110, -0.1335, 0.9137), (1.150, -0.140, 0.913), (1.262, -0.1475, 0.854)], 0.0066, seg=16,
             fillet=0.045, fillet_n=8, mat="rubber", asm=a)
    X = (1, 0, 0)
    lib.join("handbrake_cable_front_end", [
        lib.lathe("f", [(0.0, 0.0), (0.0052, 0.0), (0.0052, 0.004), (0.0062, 0.005), (0.0062, 0.016), (0.0095, 0.0165), (0.0095, 0.0195),
                        (0.0062, 0.020), (0.0062, 0.030), (0.0, 0.030)], origin=(0.9870, y, 0.9200), axis=(1, 0, -0.10), seg=24, mat="zinc"),
        lib.cyl("f", (1.0045, y, 0.9182), (1.0115, y, 0.9176), 0.0088, seg=6, mat="zinc", smooth=None),
        lib.cyl("f", (1.0150, y, 0.9172), (1.0400, y, 0.9145), 0.0058, seg=20, edge=0.0008, mat="zinc")], asm=a)
    lib.join("handbrake_cable_rear_end", [
        lib.lathe("r", [(0.0, 0.0), (0.0062, 0.0), (0.0062, 0.010), (0.0075, 0.0105), (0.0075, 0.0125), (0.0, 0.0125)],
                  origin=(1.3340, 0.0545, 0.560), axis=X, seg=22, mat="zinc")], asm=a)
    lib.cyl("handbrake_cable_clip", (1.3215, -0.021, 0.603), (1.3040, -0.021, 0.603), 0.0055, seg=16, edge=0.001, mat="plastic_black", asm=a)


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
    # intermediate shaft axis from the pitch circles (input 26 / intermediate 36 / high 38)
    r_in, r_i, r_h = Z_TIN * TC_M1 / 2, 36 * TC_M1 / 2, 38 * TC_M1 / 2
    pa, pb = circ_x((0.0, ZC), r_in + r_i, (YO, ZO), r_i + r_h)
    ci = pa if pa[1] < pb[1] else pb
    _tc_casing(tc, ci)
    ph = _tc_input(tc, ci)
    _tc_diff(tc, ci, ph)
    _tc_front(tc)
    _tc_rear(tc)
    _brake(tc)
    _transfer_lever(tc)
    # the box is modelled in bench coordinates; bolt it to the gearbox
    for a in _tree(tc):
        for ob in a.parts:
            ob.data.transform(Matrix.Translation((TC_DX, 0, 0)))

    _handbrake_cable(tc)

    # the pinion flanges look along the line axle centre -> flange (axles.py), 2 degrees up
    nf, nr = ((Vector(p) - Vector((x, S.Y_DIFF, S.Z_AXLE))).normalized()
              for p, x in ((S.P_PINION_F, S.X_FRONT_AXLE), (S.P_PINION_R, S.X_REAR_AXLE)))
    _propshaft("trn_propshaft_F", "Front propeller shaft", S.P_TRANSFER_OUT_F, (-1, 0, 0),
               S.P_PINION_F, nf, "a", {
                   "Joints": "two universal joints (spider type)",
                   "Sliding Joint": "splined, under a rubber gaiter",
               })
    _propshaft("trn_propshaft_R", "Rear propeller shaft", S.P_TRANSFER_OUT_R, (1, 0, 0),
               S.P_PINION_R, nr, "a", {
                   "Joints": "two universal joints (spider type)",
                   "Sliding Joint": "splined, under a rubber gaiter",
               })
