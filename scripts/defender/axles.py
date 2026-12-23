"""Live axles, hubs, disc brakes, coil-spring suspension and steering linkage of the
Defender 90 (IPC p.210-228, 233-241, 245-252, 271-272).

Everything that exists once per side is modelled on the car's RIGHT (+Y) and mirrored.
Lateral stations are given as |Y|; angles around the axle are measured from +X (rearward)
toward +Z (up).
"""
import math
import bmesh
from mathutils import Vector, Matrix

from . import lib, mats, spec as S
from .lib import Asm

mats.PALETTE.setdefault("friction", dict(color=(0.050, 0.044, 0.038), roughness=0.92,
                                         bump=(0.30, 500)))

G = "axles"
BLK = "paint_chassis"
ZA = S.Z_AXLE

# lateral stations (|Y|) -------------------------------------------------------
Y_KP = 0.605          # swivel (king) pin axis
Y_CASE_F = 0.540      # outer face of the front casing end flange
Y_FACE = 0.668        # face the stub axle bolts to (swivel housing / rear casing flange)
Y_DISC = 0.700        # brake disc centre plane
TH_CAL_F = 22.0       # caliper position around the axle, front (behind the axle, slightly up)
TH_CAL_R = 38.0       # rear

FM = {"F": ("Front", "Front"), "R": ("Rear", "Rear")}
SD = {-1: ("left", "left"), 1: ("right", "right")}


# ==============================================================================
# small helpers
# ==============================================================================
def _mirror(obs):
    """Mirror finished mesh objects to the car's left side (Y -> -Y)."""
    M = Matrix.Diagonal((1.0, -1.0, 1.0, 1.0))
    for ob in obs:
        ob.data.transform(M)
        ob.data.flip_normals()


def _place(ob, M):
    ob.data.transform(M)
    if M.determinant() < 0:
        ob.data.flip_normals()
    return ob


def _ly(name, prof, x, z, **kw):
    """Lathe about the axle (Y) axis through (x, z); prof = [(radius, world Y)]."""
    return lib.lathe(name, prof, origin=(x, 0, z), axis=(0, 1, 0), **kw)


def _pol(x0, r, deg, y=0.0, z0=ZA):
    a = math.radians(deg)
    return Vector((x0 + r * math.cos(a), y, z0 + r * math.sin(a)))


def _arc(R, h0, h1, n, hc=0.0):
    """(radius, height) points on a sphere of radius R centred at height hc."""
    out = []
    for k in range(n + 1):
        h = h0 + (h1 - h0) * k / n
        out.append((math.sqrt(max(R * R - h * h, 0.0)), hc + h))
    return out


def _sector(name, prof, a0, a1, x0, z0=ZA, seg=None, **kw):
    """Revolve a closed (radius, Y) loop about the axle axis from angle a0 to a1 (deg)."""
    n = seg or max(2, int(abs(a1 - a0) / 6))
    bm = bmesh.new()
    rings = []
    for k in range(n + 1):
        a = math.radians(a0 + (a1 - a0) * k / n)
        rings.append([bm.verts.new((x0 + r * math.cos(a), y, z0 + r * math.sin(a)))
                      for r, y in prof])
    m = len(prof)
    for A, B in zip(rings[:-1], rings[1:]):
        for j in range(m):
            j2 = (j + 1) % m
            bm.faces.new((A[j], A[j2], B[j2], B[j]))
    bm.faces.new(rings[0])
    bm.faces.new(rings[-1])
    kw.setdefault("bevel", 0.002)
    return lib.obj_from_bm(name, bm, **kw)


def _bar(name, pts, w, h, up=(0, 0, 1), fillet=0.0, **kw):
    """Rectangular bar swept through 3D points: w = width across, h = height along `up`."""
    P = lib.fillet3d(pts, fillet, 5) if fillet > 0 else [Vector(p) for p in pts]
    n = len(P)
    up = Vector(up)

    def per(v, i):
        if isinstance(v, (list, tuple)):
            return v[0] + (v[-1] - v[0]) * i / max(n - 1, 1)
        return v
    secs = []
    for i in range(n):
        t = (P[min(i + 1, n - 1)] - P[max(i - 1, 0)]).normalized()
        side = up.cross(t).normalized()
        u2 = t.cross(side).normalized()
        ww, hh = per(w, i) / 2, per(h, i) / 2
        secs.append([P[i] + side * a * ww + u2 * b * hh
                     for a, b in ((-1, -1), (1, -1), (1, 1), (-1, 1))])
    kw.setdefault("bevel", 0.004)
    return lib.loft(name, secs, **kw)


def _hull(pts):
    pts = sorted(set((round(x, 6), round(y, 6)) for x, y in pts))

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lo, up = [], []
    for p in pts:
        while len(lo) >= 2 and cross(lo[-2], lo[-1], p) <= 0:
            lo.pop()
        lo.append(p)
    for p in reversed(pts):
        while len(up) >= 2 and cross(up[-2], up[-1], p) <= 0:
            up.pop()
        up.append(p)
    return lo[:-1] + up[:-1]


def _hex(name, p0, p1, r, **kw):
    kw.setdefault("smooth", None)
    kw.setdefault("mat", "zinc")
    return lib.cyl(name, p0, p1, r, seg=6, **kw)


def _bolt(name, p0, p1, r=0.006, asm=None, nut=True, mat="zinc"):
    """Bolt whose head sits on p0 and whose shank runs to p1 (nut beyond p1)."""
    p0, p1 = Vector(p0), Vector(p1)
    d = (p1 - p0).normalized()
    parts = [lib.cyl(name + "_s", p0, p1 + d * (r * 2.6 if nut else 0.0), r, seg=12, mat=mat),
             _hex(name + "_h", p0 - d * r * 1.3, p0, r * 1.8, mat=mat)]
    if nut:
        parts.append(_hex(name + "_n", p1, p1 + d * r * 1.6, r * 1.8, mat=mat))
    return lib.join(name, parts, asm=asm)


def _bush(name, c, axis, r, width, asm, bore=0.008):
    """Rubber bush with its steel inner sleeve."""
    c, a = Vector(c), Vector(axis).normalized()
    rub = lib.ring(name + "_r", c - a * width / 2, c + a * width / 2, r, bore + 0.003,
                   seg=24, mat="rubber")
    slv = lib.ring(name + "_s", c - a * (width / 2 + 0.002), c + a * (width / 2 + 0.002),
                   bore + 0.003, bore, seg=16, mat="steel")
    return lib.join(name, [rub, slv], asm=asm)


def _bearing(name, origin, axis, h0, h1, r_in, r_out, asm=None, mat="steel"):
    """Taper-roller bearing as a ring with recessed cage faces."""
    g = (h1 - h0) * 0.22
    a = r_in + (r_out - r_in) * 0.30
    b = r_in + (r_out - r_in) * 0.70
    prof = [(r_in, h0), (a, h0), (a, h0 + g), (b, h0 + g), (b, h0), (r_out, h0),
            (r_out, h1), (b, h1), (b, h1 - g), (a, h1 - g), (a, h1), (r_in, h1)]
    return lib.lathe(name, prof, origin=origin, axis=axis, seg=32, closed=True, mat=mat,
                     asm=asm, bevel=0.0008, bevel_seg=1)


def _splined(name, p0, p1, r, n=20, depth=0.0012, **kw):
    """Splined shaft end."""
    p0, p1 = Vector(p0), Vector(p1)
    M = lib._axis_matrix(p0, p1 - p0)
    L = (p1 - p0).length
    secs = []
    for z in (0.0, L):
        secs.append([M @ Vector(((r - (k % 2) * depth) * math.cos(math.pi * k / n),
                                 (r - (k % 2) * depth) * math.sin(math.pi * k / n), z))
                     for k in range(2 * n)])
    kw.setdefault("smooth", 20)
    return lib.loft(name, secs, **kw)


def _bevel_gear(name, apex, axis, pitch, d_in, d_out, teeth, back=0.008, bore=0.0,
                spiral=0.0, ns=4, **kw):
    """Bevel gear: pitch-cone apex at `apex`, teeth between cone distances d_in..d_out,
    body extending `back` behind the heel. bore > 0 makes a ring gear (crown wheel)."""
    g = math.radians(pitch)
    p = 2 * math.pi * d_out * math.sin(g) / teeth
    add_a = math.atan(0.30 * p / d_out)
    ded_a = math.atan(0.38 * p / d_out)
    fr = (0.0, 0.15, 0.39, 0.54)
    M = lib._axis_matrix(apex, axis)
    N = 4 * teeth

    def angs(tw):
        return [2 * math.pi * (k + f) / teeth + tw for k in range(teeth) for f in fr]

    def circ(r, z, tw):
        return [Vector((r * math.cos(t), r * math.sin(t), z)) for t in angs(tw)]

    def toothed(d, tw):
        out = []
        for i, t in enumerate(angs(tw)):
            ph = g + add_a if i % 4 in (1, 2) else g - ded_a
            out.append(Vector((d * math.sin(ph) * math.cos(t), d * math.sin(ph) * math.sin(t),
                               d * math.cos(ph))))
        return out
    rr_in, z_in = d_in * math.sin(g - ded_a), d_in * math.cos(g - ded_a)
    rr_out, z_out = d_out * math.sin(g - ded_a), d_out * math.cos(g - ded_a)
    rings = [circ(bore if bore > 0 else rr_in * 0.45, z_in, 0.0), circ(rr_in * 0.985, z_in, 0.0)]
    for k in range(ns):
        f = k / (ns - 1)
        rings.append(toothed(d_in + (d_out - d_in) * f, spiral * f))
    rings.append(circ(rr_out * 0.995, z_out, spiral))
    rings.append(circ(rr_out, z_out + back, spiral))
    if bore > 0:
        rings.append(circ(bore, z_out + back, spiral))
    bm = bmesh.new()
    V = [[bm.verts.new(M @ q) for q in ring] for ring in rings]
    pairs = list(zip(V[:-1], V[1:]))
    if bore > 0:
        pairs.append((V[-1], V[0]))
    for A, B in pairs:
        for j in range(N):
            j2 = (j + 1) % N
            bm.faces.new((A[j], A[j2], B[j2], B[j]))
    if bore <= 0:
        bm.faces.new(V[0])
        bm.faces.new(V[-1])
    kw.setdefault("smooth", 28)
    kw.setdefault("mat", "steel")
    return lib.obj_from_bm(name, bm, **kw)


def _castle(name, p0, axis, r=0.0118, h=0.0125, pin_r=0.0014):
    """Castle nut with its split pin; p0 = seat."""
    p0, d = Vector(p0), Vector(axis).normalized()
    M = lib._axis_matrix(p0, d)
    obs = [lib.lathe("n", [(0.0055, 0.0), (r, 0.0), (r, h * 0.62), (0.0055, h * 0.62)], origin=p0, axis=d, seg=6,
                     closed=True, mat="zinc", smooth=None)]
    for k in range(6):
        b = lib.box("t", 0.0058, r * 0.80, -0.0021, 0.0021, h * 0.55, h, mat="zinc", bevel=0.0)
        b.data.transform(M @ Matrix.Rotation(math.pi * (k + 0.5) / 3, 4, "Z"))
        obs.append(b)
    q = d * h * 0.80
    side = M.to_3x3() @ Vector((1, 0, 0))
    obs.append(lib.cyl("p", p0 + q - side * r * 1.02, p0 + q + side * r * 1.15, pin_r, seg=8, mat="steel"))
    obs.append(lib.cyl("e", p0 + q - side * r * 1.32 - d * pin_r * 1.6, p0 + q - side * r * 1.32 + d * pin_r * 1.6, pin_r * 2.6,
                       seg=10, mat="steel"))
    obs.append(lib.cyl("l", p0 + q + side * r * 1.10, p0 + q + side * r * 1.05 - d * h * 0.6, pin_r * 0.8, seg=8, mat="steel"))
    return lib.join(name, obs)


def _ibar(name, pts, w, h, tf=0.008, tw=0.008, up=(0, 0, 1), fillet=0.0, asm=None):
    """Fluted (H-section) forging: two flanges and a thin web, swept through 3D points.
    w, h = [start, end] width across and height along `up`."""
    up = Vector(up)
    P = [Vector(p) for p in pts]
    n = len(P)
    L = [0.0]
    for a, b in zip(P[:-1], P[1:]):
        L.append(L[-1] + (b - a).length)
    hh = [h[0] + (h[-1] - h[0]) * q / L[-1] for q in L]
    hi = [P[i] + up * (hh[i] - tf) / 2 for i in range(n)]
    lo = [P[i] - up * (hh[i] - tf) / 2 for i in range(n)]
    obs = [_bar("a", hi, w, tf, fillet=fillet, mat=BLK, bevel=0.002),
           _bar("b", lo, w, tf, fillet=fillet, mat=BLK, bevel=0.002),
           _bar("w", P, tw, [q - tf for q in (h[0], h[-1])], fillet=fillet, mat=BLK, bevel=0.002)]
    return lib.join(name, obs, asm=asm)


def _ball_joint(pfx, c, pin, rod, asm, shank=0.060, body=True, body_mat=BLK):
    """Track-rod end. c = ball centre (on the rod axis), pin = taper-pin direction,
    rod = direction of the threaded shank. The mating eye sits 0.028-0.048 along pin.
    Returns the (unregistered) body when body=False is not requested."""
    c, pin = Vector(c), Vector(pin).normalized()
    made = []
    if body:
        rod = Vector(rod).normalized()
        b = lib.lathe(pfx + "_b", [(0.0, -0.019), (0.012, -0.019), (0.020, -0.012), (0.022, 0.0),
                                   (0.021, 0.009), (0.015, 0.013), (0.0, 0.013)],
                      origin=c, axis=pin, seg=24, mat=body_mat)
        s = lib.lathe(pfx + "_s", [(0.013, 0.012), (0.013, 0.032), (0.0105, 0.036),
                                   (0.0105, 0.014 + shank)], origin=c, axis=rod, seg=16,
                      mat=body_mat)
        made.append(lib.join(pfx + "_body", [b, s], asm=asm))
    made.append(lib.lathe(pfx + "_boot", [(0.015, 0.010), (0.019, 0.015), (0.019, 0.021),
                                          (0.013, 0.0275), (0.008, 0.0275)],
                          origin=c, axis=pin, seg=24, mat="rubber", asm=asm))
    p = lib.lathe(pfx + "_p", [(0.0085, 0.018), (0.0070, 0.048), (0.0058, 0.049),
                               (0.0058, 0.064)], origin=c, axis=pin, seg=16, mat="zinc")
    nt = _castle(pfx + "_n", c + pin * 0.0485, pin)
    made.append(lib.join(pfx + "_pin", [p, nt], asm=asm))
    return made


def _damper(pfx, p0, p1, asm, body_r=0.025, cover_r=0.0295, top_gap=0.0, bot_gap=0.0,
            rod_ext=0.03):
    """Telescopic damper with stud fixings. p0 = lower seat face, p1 = upper seat face.
    top_gap / bot_gap = thickness of the bracket the stud passes through (0 = hidden)."""
    p0, p1 = Vector(p0), Vector(p1)
    d = (p1 - p0).normalized()
    L = (p1 - p0).length
    lb = L * 0.56
    lib.lathe(pfx + "_body", [(0.009, 0.019), (body_r - 0.005, 0.019), (body_r, 0.025),
                              (body_r, lb - 0.006), (body_r - 0.007, lb), (0.009, lb)],
              origin=p0, axis=d, seg=32, mat=BLK, asm=asm, bevel=0.0015)
    lib.cyl(pfx + "_rod", p0 + d * (lb - 0.01), p1 + d * (top_gap + rod_ext), 0.0065, seg=16,
            mat="steel_brushed", asm=asm)
    a, b = L * 0.43, L - 0.021
    lib.lathe(pfx + "_cover", [(cover_r, a), (cover_r, b - 0.008), (cover_r - 0.008, b),
                               (0.008, b), (0.008, b - 0.003), (cover_r - 0.004, b - 0.003),
                               (cover_r - 0.0025, b - 0.010), (cover_r - 0.0025, a)],
              origin=p0, axis=d, seg=32, closed=True, mat=BLK, asm=asm)
    bush_prof = [(0.007, 0.0), (0.017, 0.0), (0.020, 0.004), (0.020, 0.011), (0.016, 0.015),
                 (0.007, 0.015)]
    rub, zn = [], []
    rub.append(lib.lathe(pfx + "_bl", bush_prof, origin=p0 + d * 0.002, axis=d, seg=20,
                         mat="rubber"))
    zn.append(lib.cyl(pfx + "_wl", p0 + d * 0.017, p0 + d * 0.0195, 0.021, seg=20, mat="zinc"))
    rub.append(lib.lathe(pfx + "_bt", bush_prof, origin=p1 - d * 0.002, axis=-d, seg=20,
                         mat="rubber"))
    zn.append(lib.cyl(pfx + "_wt", p1 - d * 0.0195, p1 - d * 0.017, 0.021, seg=20, mat="zinc"))
    if top_gap > 0:
        q = p1 + d * top_gap
        rub.append(lib.lathe(pfx + "_bt2", bush_prof, origin=q + d * 0.002, axis=d, seg=20,
                             mat="rubber"))
        zn.append(lib.cyl(pfx + "_wt2", q + d * 0.017, q + d * 0.0195, 0.021, seg=20, mat="zinc"))
        zn.append(_hex(pfx + "_nt", q + d * 0.0195, q + d * 0.0285, 0.011))
    if bot_gap > 0:
        q = p0 - d * bot_gap
        rub.append(lib.lathe(pfx + "_bl2", bush_prof, origin=q - d * 0.002, axis=-d, seg=20,
                             mat="rubber"))
        zn.append(lib.cyl(pfx + "_wl2", q - d * 0.0195, q - d * 0.017, 0.021, seg=20, mat="zinc"))
        zn.append(_hex(pfx + "_nl", q - d * 0.0285, q - d * 0.0195, 0.011))
        zn.append(lib.cyl(pfx + "_sl", q - d * 0.036, p0 + d * 0.02, 0.006, seg=12, mat="zinc"))
    lib.join(pfx + "_bushes", rub, asm=asm)
    lib.join(pfx + "_fixings", zn, asm=asm)


def _ujoint(pfx, c, da, db, asm, mat="steel_dark"):
    """Hooke joint centred at c; da / db = directions toward the two shafts."""
    c = Vector(c)
    yokes = []
    for i, d in enumerate((Vector(da).normalized(), Vector(db).normalized())):
        M = lib._axis_matrix(c, d) @ Matrix.Rotation(math.radians(90 * i), 4, "Z")
        obs = [lib.box("y", -0.020, 0.020, -0.010, 0.010, 0.017, 0.026, mat=mat, bevel=0.002)]
        for sx in (-1, 1):
            obs.append(lib.box("e", sx * 0.0135, sx * 0.020, -0.010, 0.010, -0.009, 0.020,
                               mat=mat, bevel=0.002))
            obs.append(lib.cyl("c", (sx * 0.0195, 0, 0), (sx * 0.0225, 0, 0), 0.0075, seg=16,
                               mat="zinc"))
        obs.append(lib.cyl("n", (0, 0, 0.024), (0, 0, 0.050), 0.0145, seg=20, edge=0.002,
                           mat=mat))
        obs.append(lib.cyl("b", (-0.018, 0.012, 0.040), (0.018, 0.012, 0.040), 0.004, seg=10,
                           mat="zinc"))
        y = lib.join(f"{pfx}_yoke_{'ab'[i]}", obs, asm=asm)
        _place(y, M)
        yokes.append(y)
    M = lib._axis_matrix(c, Vector(da).normalized())
    cr = lib.join(pfx + "_cross", [
        lib.cyl("a", (-0.0135, 0, 0), (0.0135, 0, 0), 0.0065, seg=14, mat="steel"),
        lib.cyl("b", (0, -0.0135, 0), (0, 0.0135, 0), 0.0065, seg=14, mat="steel"),
        lib.box("c", -0.007, 0.007, -0.007, 0.007, -0.007, 0.007, mat="steel", bevel=0.002)],
        asm=asm)
    _place(cr, M)
    return yokes


# ==============================================================================
# axle casing + differential (shared by front and rear)
# ==============================================================================
def _casing(tag, C, n, y_end, asm):
    """Banjo casing: hollow diff housing (lathed about the pinion axis n) + two tubes."""
    R = S.DIFF_R
    Rs, xc = 0.1675, 0.0615           # cover dome: sphere radius and centre along n
    outer = [(rho, xc - math.sqrt(Rs * Rs - rho * rho))
             for rho in (0.0, 0.03, 0.06, 0.09, 0.11, 0.125)]
    outer += [(0.131, -0.050), (0.131, -0.044), (0.143, -0.040), (R, -0.026), (R, 0.052),
              (0.112, 0.052)]
    Ri = Rs - 0.005
    inner = [(rho, xc - math.sqrt(Ri * Ri - rho * rho)) for rho in (0.112, 0.09, 0.06, 0.03, 0.0)]
    banjo = lib.lathe(f"ax_{tag}_banjo", outer + inner, origin=C, axis=n, seg=72, closed=True,
                      mat=BLK, bevel=0.002)
    tubes = []
    rt = S.AXLE_TUBE_R
    for sg in (-1, 1):
        y0 = C.y + sg * 0.118
        prof = [(0.070, y0), (0.066, C.y + sg * 0.150), (0.046, C.y + sg * 0.215),
                (rt, C.y + sg * 0.245), (rt, sg * (y_end - 0.010)), (0.058, sg * (y_end - 0.010)),
                (0.058, sg * y_end), (0.034, sg * y_end)]
        tubes.append(_ly(f"ax_{tag}_tube{sg}", prof, C.x, C.z, seg=48, mat=BLK))
    # pressed seam around the banjo (weld line between the two half pressings)
    seam = lib.lathe(f"ax_{tag}_seam", [(R - 0.002, -0.003), (R + 0.003, -0.003),
                                        (R + 0.003, 0.003), (R - 0.002, 0.003)],
                     origin=C - n * 0.024, axis=n, seg=72, closed=True, mat=BLK)
    # broad vertical crease pressed into the cover (p.211; photos of the 1998 car, both axles)
    up = Vector((0, 1, 0)).cross(n).normalized()
    if up.z < 0:
        up = -up
    band = []
    for yy, e in ((-0.024, 0.0), (-0.019, 0.0028), (0.019, 0.0028), (0.024, 0.0)):
        loop = []
        for R_, sg in ((Rs + e, 1), (Rs - 0.004, -1)):
            for k in range(15):
                rho = sg * (-0.120 + 0.240 * k / 14)
                loop.append(C + n * (xc - math.sqrt(R_ * R_ - rho * rho - yy * yy)) + up * rho + Vector((0, yy, 0)))
        band.append(loop)
    crease = lib.loft("cr", band, mat=BLK)
    cas = lib.join(f"ax_{tag}_casing", [banjo] + tubes + [seam, crease], asm=asm)
    # filler / level plug with a square socket on the cover, a second plug low down, drain plug underneath
    for nm, dy, dz in (("filler_plug", 0.040, -0.030),) + ((("cover_plug", -0.046, -0.076),) if tag == "F" else ()):
        q = Vector((0, dy, dz))
        rho2 = dy * dy + dz * dz
        pf = C + n * (xc - math.sqrt(Rs * Rs - rho2)) + q
        nq = (pf - (C + n * xc)).normalized()
        boss = lib.cyl("b", pf - nq * 0.006, pf + nq * 0.004, 0.0165, seg=28, edge=0.0015, mat=BLK)
        lip = lib.lathe("l", [(0.0062, 0.002), (0.0062, 0.0095), (0.0125, 0.0095), (0.0125, 0.003), (0.0, 0.003), (0.0, 0.002)],
                        origin=pf, axis=nq, seg=4 if nm == "x" else 24, mat="zinc")
        lib.join(f"ax_{tag}_{nm}", [boss, lip], asm=asm)
    _hex(f"ax_{tag}_drain_plug", C + Vector((0, 0, -R + 0.002)) + n * 0.005,
         C + Vector((0, 0, -R - 0.007)) + n * 0.005, 0.011, asm=asm)
    # breather on top of the long (left) tube
    lib.lathe(f"ax_{tag}_breather", [(0.007, 0.0), (0.007, 0.010), (0.0045, 0.012),
                                     (0.0045, 0.020), (0.008, 0.021), (0.008, 0.028),
                                     (0.0, 0.029)],
              origin=(C.x, -0.16, C.z + rt - 0.002), axis=(0, 0, 1), seg=14, mat="brass", asm=asm)
    return cas


def _diff(tag, word, C, P, axle):
    """Bolt-in differential carrier with crown wheel, pinion and differential gears."""
    n = (P - C).normalized()
    sx = 1.0 if n.x > 0 else -1.0
    Mn = lib._axis_matrix(C, n)
    d = Asm(f"ax_{tag}_diff", f"{word} differential", G, parent=axle, out=tuple(n), info={
        "Final Drive Ratio": "3.54:1",
        "Gears": "Spiral bevel",
    })
    # --- carrier ("third member") -------------------------------------------
    prof = [(0.104, 0.052), (S.DIFF_R, 0.052), (S.DIFF_R, 0.064), (0.118, 0.064), (0.103, 0.074),
            (0.061, 0.165), (0.056, 0.195), (0.052, 0.205), (0.052, 0.236), (0.042, 0.236),
            (0.042, 0.243), (0.030, 0.243), (0.030, 0.212), (0.0345, 0.210), (0.0345, 0.184),
            (0.046, 0.170), (0.084, 0.085), (0.092, 0.070)]
    obs = [lib.lathe("b", prof, origin=C, axis=n, seg=64, closed=True, mat=BLK, bevel=0.002)]
    for k in range(5):                                   # few wide webs with deep pockets between them
        a = math.radians(90 + 72 * k)
        ca, sa = math.cos(a), math.sin(a)
        t = Vector((-sa, ca, 0))
        loop = [Vector((r * ca, r * sa, x)) for r, x in
                ((0.126, 0.062), (0.126, 0.070), (0.111, 0.086), (0.070, 0.196), (0.050, 0.206), (0.050, 0.180),
                 (0.090, 0.066))]
        obs.append(lib.loft("r", [[Mn @ (q - t * 0.0085) for q in loop], [Mn @ (q + t * 0.0085) for q in loop]],
                            mat=BLK, bevel=0.003))
    obs.append(lib.ring("w", C + n * 0.098, C + n * 0.112, 0.074, 0.0385, mat=BLK))
    zb = []
    for y0, y1, yr in ((-0.083, -0.061, -0.0945), (0.054, 0.076, 0.0755)):    # diff bearing saddles + caps
        obs.append(lib.ring("cap", (C.x, C.y + y0, C.z), (C.x, C.y + y1, C.z), 0.053, 0.0405,
                            mat=BLK))
        ym = C.y + (y0 + y1) / 2
        for sz in (-1, 1):
            obs.append(lib.box("leg", C.x - sx * 0.016, C.x + sx * 0.100, C.y + y0, C.y + y1,
                               *sorted((C.z + sz * 0.041, C.z + sz * 0.062)), mat=BLK, bevel=0.002))
            # two big bolts per cap, heads on the crown-wheel side
            q = Vector((C.x - sx * 0.016, ym, C.z + sz * 0.053))
            zb += [lib.cyl("w", q, q - Vector((sx * 0.0025, 0, 0)), 0.0105, seg=20, mat="steel_dark"),
                   _hex("h", q - Vector((sx * 0.0025, 0, 0)), q - Vector((sx * 0.012, 0, 0)), 0.0095, mat="steel_dark")]
        # castellated lock ring of the side bearing (FTC4210, 12 notches)
        cr = []
        for k in range(12):
            for f, r_ in ((0.0, 0.0395), (0.55, 0.0395), (0.55, 0.0345), (1.0, 0.0345)):
                a = 2 * math.pi * (k + f) / 12
                cr.append((C.x + r_ * math.cos(a), C.z + r_ * math.sin(a)))
        zb.append(lib.prism("lr", cr, "XZ", C.y + yr, C.y + yr + 0.012, holes=[lib.circle2d(C.x, C.z, 0.0265, 32)],
                            mat="steel", bevel=0.0))
    lib.join(f"ax_{tag}_diff_cap_bolts", zb, asm=d)
    lib.join(f"ax_{tag}_diff_carrier", obs, asm=d)
    lib.bolt_circle(f"ax_{tag}_diff_nuts", C + n * 0.064, n, 0.136, 10, 0.0075, 0.007,
                    mat="zinc", asm=d)

    # --- pinion ------------------------------------------------------------
    pn = Asm(f"ax_{tag}_pinion", "Final drive pinion", G, parent=d,
             out=tuple(n), info={"Bearings": "Two taper roller bearings"})
    gear = _bevel_gear("g", C, n, 15.8, 0.0635, 0.0915, 13, back=0.004, spiral=0.55)
    shaft = lib.lathe("s", [(0.020, 0.090), (0.020, 0.120), (0.016, 0.124), (0.016, 0.180),
                            (0.0175, 0.183), (0.0175, 0.210), (0.014, 0.213), (0.014, 0.2595),
                            (0.0, 0.2595)], origin=C, axis=n, seg=24, mat="steel")
    lib.join(f"ax_{tag}_pinion_gear", [gear, shaft], asm=pn)
    _bearing(f"ax_{tag}_pinion_bearing_head", C, n, 0.094, 0.116, 0.020, 0.038, asm=pn)
    _bearing(f"ax_{tag}_pinion_bearing_tail", C, n, 0.186, 0.206, 0.0175, 0.034, asm=pn)
    hub = lib.lathe("h", [(0.016, 0.226), (0.027, 0.226), (0.027, 0.256), (0.029, 0.2640),
                          (0.019, 0.2640), (0.016, 0.2600)], origin=C, axis=n, seg=32,
                    mat="steel_dark")
    # square flange with hollow sides, four bolt holes and the nut in a recess (p.213, trade photo TBB000270)
    out = []
    for k in range(4):
        for t in range(-6, 7):
            a = math.pi / 4 + k * math.pi / 2 + math.radians(45) * t / 6.5
            f = abs(t) / 6.5
            r_ = 0.0505 - 0.0135 * (0.5 - 0.5 * math.cos(math.pi * min(1.0, max(0.0, f * 1.5 - 0.35))))
            out.append((r_ * math.cos(a), r_ * math.sin(a)))
    bh = [lib.circle2d(0.0375 * math.cos(math.pi / 4 + k * math.pi / 2), 0.0375 * math.sin(math.pi / 4 + k * math.pi / 2),
                       0.0056, 16) for k in range(4)]
    fl = lib.prism("f", out, "XY", 0.2622, (P - C).length, holes=bh + [lib.circle2d(0, 0, 0.0195, 32)], mat="steel_dark")
    _place(fl, Mn)
    shield = lib.lathe("m", [(0.027, 0.238), (0.046, 0.238), (0.046, 0.246), (0.044, 0.246),
                             (0.044, 0.240), (0.027, 0.240)], origin=C, axis=n, seg=32,
                       closed=True, mat="steel_dark")
    lib.join(f"ax_{tag}_pinion_flange", [hub, fl, shield], asm=pn)
    lib.join(f"ax_{tag}_pinion_nut", [lib.cyl("w", C + n * 0.2595, C + n * 0.2615, 0.0175, seg=24, mat="zinc"),
                                      _hex("n", C + n * 0.2615, C + n * 0.2690, 0.0135)], asm=pn)

    # --- crown wheel + differential ----------------------------------------
    dc = Asm(f"ax_{tag}_diffcase", "Differential and crown wheel", G, parent=d,
             out=tuple(-n), info={"Type": "Bevel gear, symmetrical",
                                  "Planet Gears": "2, on a common cross shaft"})
    ay = Vector((0, 1, 0))
    _bevel_gear(f"ax_{tag}_crown_wheel", C, -ay, 74.2, 0.0635, 0.0915, 46, back=0.020,
                bore=0.0525, spiral=-0.16, asm=dc)
    case = lib.lathe(f"ax_{tag}_diffcase_body", [
        (0.022, -0.085), (0.022, -0.062), (0.030, -0.060), (0.068, -0.058), (0.068, -0.049),
        (0.052, -0.049), (0.052, 0.040), (0.030, 0.054), (0.022, 0.054), (0.022, 0.085),
        (0.0165, 0.085), (0.0165, 0.047), (0.046, 0.036), (0.046, -0.040), (0.0165, -0.050),
        (0.0165, -0.085)], origin=C, axis=ay, seg=48, closed=True, mat="cast_iron", asm=dc)
    cut = lib.box("cut", C.x - 0.1, C.x + 0.1, C.y - 0.034, C.y + 0.030, C.z - 0.029,
                  C.z + 0.029, bevel=0.0)
    lib.boolean_cut(case, [cut])
    lib.bolt_circle(f"ax_{tag}_crown_bolts", C + Vector((0, -0.058, 0)), -ay, 0.060, 10,
                    0.006, 0.006, mat="steel_dark", asm=dc)
    for sg in (-1, 1):
        gr = _bevel_gear("g", C, ay * sg, 55.5, 0.024, 0.040, 16, back=0.006)
        hb = lib.cyl("h", C + ay * sg * 0.028, C + ay * sg * 0.060, 0.0155, seg=24, mat="steel")
        lib.join(f"ax_{tag}_side_gear_{'LR'[(sg + 1) // 2]}", [gr, hb], asm=dc)
        _bevel_gear(f"ax_{tag}_planet_gear_{'ab'[(sg + 1) // 2]}", C, Vector((0, 0, sg)), 34.5,
                    0.024, 0.040, 11, back=0.008, asm=dc)
    lib.cyl(f"ax_{tag}_cross_pin", C - Vector((0, 0, 0.0495)), C + Vector((0, 0, 0.0495)),
            0.0075, seg=16, mat="steel_brushed", asm=dc, edge=0.001)
    _bearing(f"ax_{tag}_diff_bearing_L", C, ay, -0.082, -0.062, 0.022, 0.040, asm=dc)
    _bearing(f"ax_{tag}_diff_bearing_R", C, ay, 0.055, 0.075, 0.022, 0.040, asm=dc)
    return d


def _spring_seat(tag, x, s, yc, asm):
    """Folded spring bracket welded over the axle tube and, bolted on top of it, the separate round
    dished seat (trade photos ANR3578 / NRC9700; p.211, p.221)."""
    sn = "L" if s < 0 else "R"
    z = S.Z_SPRING_BOTTOM
    ya, yb = yc - 0.052, yc + 0.034                     # the outer edge stays clear of the swivel flange bolts
    top = lib.prism("t", lib.rect2d(x - 0.058, x + 0.058, ya, yb, 0.012, 4), "XY", z - 0.0145, z - 0.0090,
                    holes=[lib.circle2d(x, yc - 0.008, 0.018, 24)], mat=BLK, bevel=0.0015)
    obs = [top]
    for sx in (-1, 1):
        obs.append(lib.prism("w", lib.fillet2d([(ya + 0.004, z - 0.010), (yb - 0.004, z - 0.010), (yb - 0.012, ZA + 0.004),
                                                (ya + 0.012, ZA - 0.006)], 0.006), "YZ",
                             *sorted((x + sx * 0.053, x + sx * 0.058)), mat=BLK, bevel=0.0015))
    for y in (ya + 0.001, yb - 0.006):
        obs.append(lib.prism("e", [(x - 0.053, z - 0.011), (x + 0.053, z - 0.011), (x + 0.038, ZA + 0.018),
                                   (x - 0.038, ZA + 0.018)], "XZ", y, y + 0.005, mat=BLK, bevel=0.001))
    b = lib.join(f"ax_{tag}_spring_bracket_{sn}", obs, asm=asm)
    seat = lib.lathe(f"ax_{tag}_spring_seat_{sn}", [
        (0.020, z - 0.0085), (0.077, z - 0.0085), (0.0815, z - 0.003), (0.0815, z + 0.005), (0.0775, z + 0.005),
        (0.0745, z), (0.050, z), (0.043, z + 0.010), (0.034, z + 0.012), (0.020, z + 0.012)],
        origin=(x, yc, 0), axis=(0, 0, 1), seg=48, closed=True, mat=BLK, bevel=0.0012, asm=asm)
    zt = z + 0.012 if tag == "F" else z + 0.0175
    bolts = lib.join(f"ax_{tag}_spring_seat_bolts_{sn}", [
        o for dx in (-0.027, 0.027) for o in (
            lib.cyl("w", (x + dx, yc - 0.012, zt), (x + dx, yc - 0.012, zt + 0.002), 0.0095, seg=20, mat="zinc"),
            _hex("h", (x + dx, yc - 0.012, zt + 0.002), (x + dx, yc - 0.012, zt + 0.0075), 0.0078),
            lib.cyl("s", (x + dx, yc - 0.012, z - 0.022), (x + dx, yc - 0.012, zt + 0.003), 0.0045, seg=10, mat="zinc"))], asm=asm)
    made = [b, seat, bolts]
    if tag == "R":                                       # strip that holds the end of the lower coil (NTC6106)
        made.append(lib.prism(f"ax_R_spring_retainer_{sn}", lib.fillet2d([
            (x - 0.040, yc - 0.026), (x + 0.040, yc - 0.026), (x + 0.064, yc - 0.012), (x + 0.064, yc + 0.012),
            (x + 0.036, yc + 0.012), (x - 0.040, yc + 0.004)], 0.008), "XY", z + 0.0150, z + 0.0175, mat="zinc", asm=asm, bevel=0.0008))
    if s < 0:
        _mirror(made)


def _bump_pad(tag, x, s, h, asm):
    """Channel wrapped over the axle tube for the rubber stop."""
    sn = "L" if s < 0 else "R"
    sec = lib.fillet2d([(x - 0.044, ZA + 0.004, 0), (x - 0.036, ZA + h, 0.010), (x + 0.036, ZA + h, 0.010), (x + 0.044, ZA + 0.004, 0),
                        (x + 0.039, ZA + 0.004, 0), (x + 0.0315, ZA + h - 0.005, 0.006), (x - 0.0315, ZA + h - 0.005, 0.006),
                        (x - 0.039, ZA + 0.004, 0)], n=5)
    lib.prism(f"ax_{tag}_bumpstop_pad_{sn}", sec, "XZ", *sorted((s * 0.330, s * 0.408)), mat=BLK, asm=asm, bevel=0.0012)


# ==============================================================================
# wheel end: stub axle, hub, disc, caliper (built on +Y)
# ==============================================================================
def _ear_plate(name, x0, th, lug_a, y0, y1, r_core):
    pts = lib.circle2d(x0, ZA, r_core, 40)
    for da in (-lug_a, lug_a):
        c = _pol(x0, 0.092, th + da)
        pts += lib.circle2d(c.x, c.z, 0.017, 16)
    return lib.prism(name, _hull(pts), "XZ", y0, y1, mat=BLK, bevel=0.002)


def _hub(tag, x0, f, s, parent, front, flange_asm=None):
    """Stub axle + hub + bearings + drive flange. Returns (hub Asm, disc Asm)."""
    m_, f_ = FM[f]
    hub = Asm(f"ax_hub_{tag}", f"{f_} hub, {SD[s][1]}", G, parent=parent, out=(0, s, 0), info={
        "Bearings": "Two taper roller bearings",
        "Wheel Fixing": "5 studs",
    })
    p = f"ax_{tag}"
    _ly(p + "_stub_axle", [
        (0.058, 0.668), (0.058, 0.678), (0.034, 0.678), (0.034, 0.697), (0.0265, 0.697),
        (0.0265, 0.724), (0.024, 0.726), (0.024, 0.812), (0.022, 0.813), (0.022, 0.831),
        (0.0165, 0.831), (0.0165, 0.668)], x0, ZA, seg=40, closed=True, mat="steel", asm=hub,
        bevel=0.001, bevel_seg=1)
    th = TH_CAL_F if front else TH_CAL_R
    if front:
        # narrow C-shaped strip of flat folded panels, open for a third of the circle, one end drawn out
        # into a straight tail, on two small brackets (p.271/3, trade photo FTC4838, bracket FRC7202)
        a0, a1 = th + 62, th - 62 + 360
        sh = [_sector("b", [(0.107, 0.6785), (0.150, 0.6785), (0.160, 0.683), (0.160, 0.6845), (0.1495, 0.680), (0.107, 0.680)],
                      a0, a1, x0, seg=8, mat=BLK, bevel=0.0)]
        e, t_ = _pol(x0, 1.0, a1) - Vector((x0, 0, ZA)), None
        t_ = Vector((-e.z, 0, e.x))
        o = Vector((x0, 0, ZA))
        tail = [o + e * 0.108 - t_ * 0.004, o + e * 0.158 - t_ * 0.004, o + e * 0.156 + t_ * 0.050, o + e * 0.128 + t_ * 0.050]
        sh.append(lib.prism("t", [(q.x, q.z) for q in tail], "XZ", 0.6785, 0.680, mat=BLK, bevel=0.0))
        for deg in (th + 118, th + 242):
            q0, q1 = _pol(x0, 0.040, deg), _pol(x0, 0.118, deg)
            sh.append(_bar("k", [(q0.x, 0.6795, q0.z), (q1.x, 0.6815, q1.z)], 0.016, 0.002, up=(0, 1, 0), mat=BLK, bevel=0.0))
            q = _pol(x0, 0.113, deg)
            sh.append(_hex("h", (q.x, 0.682, q.z), (q.x, 0.6845, q.z), 0.0055))
        sh.append(_ly("a", [(0.036, 0.678), (0.056, 0.678), (0.056, 0.680), (0.036, 0.680)], x0, ZA, seg=40, closed=True, mat=BLK))
    else:
        # black dished plate over about two thirds of the circle, pressed ribs, stepped cut-out (LR017960)
        sh = [_ly("a", [(0.036, 0.678), (0.092, 0.678), (0.092, 0.680), (0.036, 0.680)], x0, ZA,
                  seg=48, closed=True, mat=BLK),
              _sector("m", [(0.090, 0.678), (0.122, 0.678), (0.122, 0.680), (0.090, 0.680)], th + 42, th - 42 + 360, x0, seg=40,
                      mat=BLK, bevel=0.0),
              _sector("b", [(0.120, 0.678), (0.150, 0.678), (0.160, 0.684), (0.160, 0.691),
                            (0.158, 0.691), (0.158, 0.685), (0.149, 0.680), (0.120, 0.680)],
                      th + 58, th - 58 + 360, x0, seg=40, mat=BLK, bevel=0.0)]
        for k in range(5):
            deg = th + 180 + 46 * (k - 2)
            q0, q1 = _pol(x0, 0.066, deg), _pol(x0, 0.146, deg)
            sh.append(_bar("r", [(q0.x, 0.6765, q0.z), (q1.x, 0.6765, q1.z)], [0.013, 0.020], 0.005, up=(0, 1, 0), mat=BLK,
                           bevel=0.002))
    lib.join(p + "_mud_shield", sh, asm=hub)
    lib.bolt_circle(p + "_stub_bolts", (x0, 0.680, ZA), (0, 1, 0), 0.047, 6, 0.0065, 0.005,
                    mat="zinc", asm=hub, phase=0.3)
    _ly(p + "_hub_seal", [(0.034, 0.688), (0.0398, 0.688), (0.0398, 0.696), (0.034, 0.696)],
        x0, ZA, seg=32, closed=True, mat="rubber", asm=hub)
    _bearing(p + "_hub_bearing_inner", (x0, 0, ZA), (0, 1, 0), 0.698, 0.720, 0.0265, 0.036,
             asm=hub)
    _bearing(p + "_hub_bearing_outer", (x0, 0, ZA), (0, 1, 0), 0.790, 0.812, 0.024, 0.036,
             asm=hub)
    _ly(p + "_hub", [
        (0.044, 0.686), (0.048, 0.690), (0.048, 0.742), (0.062, 0.760), (0.062, 0.772),
        (0.105, 0.772), (0.105, S.Y_HUB_FACE), (0.052, S.Y_HUB_FACE), (0.052, 0.832),
        (0.0362, 0.832), (0.0362, 0.789), (0.031, 0.789), (0.031, 0.721), (0.0362, 0.721),
        (0.0362, 0.697), (0.040, 0.697), (0.040, 0.686)], x0, ZA, seg=64, closed=True, mat=BLK,
        asm=hub, bevel=0.0015)
    lib.bolt_circle(p + "_wheel_studs", (x0, 0.764, ZA), (0, 1, 0), S.STUD_PCD_R, 5, 0.008,
                    S.Y_HUB_FACE + 0.030 - 0.764, hexagon=False, mat="zinc", asm=hub, smooth=40,
                    phase=0.0)
    nuts = [lib.ring("n1", (x0, 0.814, ZA), (x0, 0.821, ZA), 0.031, 0.022, seg=6, mat="zinc",
                     smooth=None),
            lib.ring("w", (x0, 0.821, ZA), (x0, 0.823, ZA), 0.033, 0.022, seg=24, mat="zinc"),
            lib.ring("n2", (x0, 0.823, ZA), (x0, 0.830, ZA), 0.031, 0.022, seg=6, mat="zinc",
                     smooth=None)]
    lib.join(p + "_hub_nuts", nuts, asm=hub)
    fa = flange_asm or hub
    # five-lobed star with a bolted boss on each lobe, raised centre, plain tapered cup for a cap
    # (p.217/10, p.228/1; trade photos RUC105200, FTC5414)
    ph = -0.628
    out = []
    for k in range(5):
        for t in range(-8, 8):
            f = abs(t) / 8.0
            a = ph - 2 * math.pi * k / 5 - 2 * math.pi / 5 * t / 16
            r_ = 0.0525 - 0.0125 * (0.5 - 0.5 * math.cos(math.pi * min(1.0, max(0.0, f * 1.35 - 0.30))))
            out.append((x0 + r_ * math.cos(a), ZA + r_ * math.sin(a)))
    obs = [_ly("c", [(0.0, 0.8462), (0.0150, 0.8462), (0.0150, 0.8325), (0.0335, 0.8325), (0.0335, 0.8425), (0.0300, 0.8450), (0.0290, 0.8520), (0.0, 0.8520)],
               x0, ZA, seg=40, mat=BLK, bevel=0.001),
           lib.prism("s", out, "XZ", 0.8325, 0.8400, mat=BLK, bevel=0.002)]
    for k in range(5):
        a = ph - 2 * math.pi * k / 5
        q = (x0 + 0.042 * math.cos(a), ZA + 0.042 * math.sin(a))
        obs.append(lib.cyl("b", (q[0], 0.836, q[1]), (q[0], 0.8425, q[1]), 0.0100, seg=20, edge=0.001, mat=BLK))
    fl = lib.join(p + "_drive_flange", obs, asm=None if flange_asm else hub)
    lib.bolt_circle(p + "_drive_flange_bolts", (x0, 0.8425, ZA), (0, 1, 0), 0.042, 5, 0.0072,
                    0.0055, mat="zinc", asm=fa, phase=0.628)
    _ly(p + "_hub_cap", [(0.0235, 0.8480), (0.0265, 0.8490), (0.0262, 0.8530), (0.0248, 0.8540), (0.0225, 0.8700), (0.0205, 0.8725),
                         (0.0, 0.8730)], x0, ZA, seg=36, mat="plastic_black", asm=fa)

    # brake disc, bolted to the back of the hub flange -----------------------------
    da = Asm(f"ax_disc_{tag}", f"{m_} brake disc, {SD[s][0]}", G, parent=hub, out=(0, s, 0),
             info={"Type": "Cast iron disc",
                   "Diameter": "298 mm" if front else "290 mm"})
    yd = Y_DISC
    if front:
        ro = 0.149
        parts = [_ly("o", [(0.100, yd + 0.004), (ro, yd + 0.004), (ro, yd + 0.012),
                           (0.094, yd + 0.012), (0.094, 0.772), (0.063, 0.772), (0.063, 0.764),
                           (0.086, 0.764), (0.086, yd + 0.004)], x0, ZA, seg=72, closed=True,
                     mat="steel_brushed", bevel=0.0008, bevel_seg=1),
                 _ly("i", [(0.100, yd - 0.012), (ro, yd - 0.012), (ro, yd - 0.004),
                           (0.100, yd - 0.004)], x0, ZA, seg=72, closed=True,
                     mat="steel_brushed")]
        bm = bmesh.new()
        nv = 36
        for k in range(nv):
            a = 2 * math.pi * k / nv
            res = bmesh.ops.create_cube(bm, size=1.0)
            M = (Matrix.Translation((x0, yd, ZA)) @ Matrix.Rotation(a, 4, "Y")
                 @ Matrix.Rotation(0.35, 4, "Y") @ Matrix.Translation((0.124, 0, 0))
                 @ Matrix.Diagonal((0.044, 0.0085, 0.004, 1)))
            bmesh.ops.transform(bm, matrix=M, verts=res["verts"])
        parts.append(lib.obj_from_bm("v", bm, mat="steel_brushed", smooth=None))
    else:
        ro = 0.145
        parts = [_ly("o", [(0.100, yd - 0.00625), (ro, yd - 0.00625), (ro, yd + 0.00625),
                           (0.094, yd + 0.00625), (0.094, 0.772), (0.063, 0.772), (0.063, 0.764),
                           (0.086, 0.764), (0.086, yd - 0.00625)], x0, ZA, seg=72, closed=True,
                     mat="steel_brushed", bevel=0.0008, bevel_seg=1)]
    disc = lib.join(p + "_brake_disc", parts, asm=da)
    lib.set_mat_faces(disc, "cast_iron",
                      lambda c: math.hypot(c.x - x0, c.z - ZA) < 0.0985 or
                      (abs(c.y - yd) < 0.0035 and front))
    lib.bolt_circle(p + "_disc_bolts", (x0, 0.757, ZA), (0, 1, 0), 0.074, 5, 0.007, 0.007,
                    mat="zinc", asm=da, phase=0.628)
    return hub, da, fl


def _caliper(tag, x0, f, s, parent, front):
    m_, f_ = FM[f]
    cal = Asm(f"ax_caliper_{tag}", f"{m_} brake caliper, {SD[s][0]}", G, parent=parent,
              out=(0.7 * math.cos(math.radians(TH_CAL_F if front else TH_CAL_R)), 0.25 * s,
                   0.7 * math.sin(math.radians(TH_CAL_F if front else TH_CAL_R))),
              info={"Type": "Fixed caliper",
                    "Pistons": "4" if front else "2"})
    p = f"ax_{tag}"
    th = TH_CAL_F if front else TH_CAL_R
    yd = Y_DISC
    gi, hw, span, lug_a = (0.029, 0.050, 32, 27) if front else (0.0215, 0.042, 25, 21)
    pist = (-13, 13) if front else (0,)
    pr = 0.0195 if front else 0.0215
    CI = "paint_grey"
    obs = []
    for sg in (-1, 1):
        ya, yb = yd + sg * gi, yd + sg * hw
        obs.append(_sector("h", [(0.099, ya), (0.172, ya), (0.172, yb - sg * 0.007),
                                 (0.164, yb), (0.099, yb)], th - span, th + span, x0, seg=14,
                           mat=CI, bevel=0.003))
        for da in pist:
            c = _pol(x0, 0.128, th + da)
            obs.append(lib.cyl("p", (c.x, yb - sg * 0.006, c.z), (c.x, yb + sg * 0.004, c.z),
                               pr + 0.0055, seg=28, edge=0.002, mat=CI))
    for a0, a1 in ((th - span, th - span + 12), (th + span - 12, th + span)):
        obs.append(_sector("br", [(0.153, yd - gi - 0.002), (0.172, yd - gi - 0.002),
                                  (0.172, yd + gi + 0.002), (0.153, yd + gi + 0.002)],
                           a0, a1, x0, seg=4, mat=CI, bevel=0.003))
    for da in (-lug_a, lug_a):
        c = _pol(x0, 0.092, th + da)
        obs.append(lib.cyl("l", (c.x, yd - hw, c.z), (c.x, yd - gi, c.z), 0.016, seg=20,
                           mat=CI))
    lib.join(p + "_caliper_body", obs, asm=cal)
    k = 0
    for sg in (-1, 1):
        for da in pist:
            c = _pol(x0, 0.128, th + da)
            k += 1
            lib.lathe(f"{p}_caliper_piston_{k}", [
                (0.0, 0.0), (pr - 0.004, 0.0), (pr - 0.004, 0.003), (pr, 0.003), (pr, hw - gi - 0.008),
                (0.0, hw - gi - 0.008)], origin=(c.x, yd + sg * (gi + 0.0004), c.z),
                axis=(0, sg, 0), seg=28, mat="steel_brushed", asm=cal)
        nm = "inner" if sg < 0 else "outer"
        y_f, y_b, y_p = yd + sg * (0.0125 if front else 0.007), yd + sg * (gi - 0.0045), \
            yd + sg * (gi - 0.0005)
        pw = 15 if front else 12
        fr = _sector("f", [(0.104, y_f), (0.148, y_f), (0.148, y_b), (0.104, y_b)], th - pw,
                     th + pw, x0, seg=8, mat="friction", bevel=0.001)
        bk = _sector("b", [(0.102, y_b), (0.152, y_b), (0.152, y_p), (0.102, y_p)],
                     th - pw - 1.5, th + pw + 1.5, x0, seg=8, mat="steel_dark", bevel=0.0)
        lib.join(f"{p}_brake_pad_{nm}", [fr, bk], asm=cal)
    pins = []
    for da in ((-9, 9) if front else (-7, 7)):
        c = _pol(x0, 0.1625, th + da)
        pins.append(lib.cyl("pin", (c.x, yd - hw + 0.004, c.z), (c.x, yd + hw - 0.004, c.z),
                            0.0028, seg=10, mat="steel"))
    lib.join(p + "_pad_pins", pins, asm=cal)
    bl = []
    for da in (-lug_a, lug_a):
        c = _pol(x0, 0.092, th + da)
        bl.append(_bolt("b", (c.x, yd - hw - 0.012, c.z), (c.x, yd - hw + 0.010, c.z), 0.006,
                        nut=False))
    lib.join(p + "_caliper_bolts", bl, asm=cal)
    c0 = _pol(x0, 0.170, th + span - 9, y=yd - hw + 0.011)
    c1 = _pol(x0, 0.186, th + span - 9, y=yd - hw + 0.011)
    lib.lathe(p + "_bleed_nipple", [(0.0055, 0.0), (0.0055, 0.006), (0.003, 0.008),
                                    (0.003, 0.014), (0.0, 0.014)], origin=c0, axis=c1 - c0,
              seg=6, mat="zinc", asm=cal, smooth=None)
    # rubber cap of the bleed nipple and the wire springs that press on the pads (trade photos, brakes_p042/43)
    dn = (c1 - c0).normalized()
    lib.lathe(p + "_bleed_cap", [(0.0036, 0.008), (0.0052, 0.0085), (0.0052, 0.0165), (0.0034, 0.0185), (0.0, 0.0188)],
              origin=c0, axis=dn, seg=14, mat="rubber", asm=cal)
    wires = []
    w_ = 13 if front else 10
    for sg in (-1, 1):
        y = yd + sg * (gi - 0.0085)
        path = [_pol(x0, r_, th + a, y=y) for a, r_ in ((-w_, 0.1545), (-w_ * 0.72, 0.1670), (-w_ * 0.45, 0.1660), (0, 0.1545),
                                                       (w_ * 0.45, 0.1660), (w_ * 0.72, 0.1670), (w_, 0.1545))]
        wires.append(lib.tube("w", path, 0.0011, seg=8, fillet=0.004, fillet_n=3, mat="steel"))
    lib.join(p + "_pad_springs", wires, asm=cal)
    return cal


def _front_corner(tag, s, axle):
    """Swivel ball, swivel pin housing, CV-jointed half shaft, hub and brake (front)."""
    x0 = S.X_FRONT_AXLE
    K = Y_KP
    p = f"ax_{tag}"
    asms = []
    # --- chrome swivel ball bolted to the casing ---------------------------------
    sb = Asm(f"ax_swivel_ball_{tag}", f"Swivel ball, {SD[s][0]}", G, parent=axle,
             out=(0, s, 0), info={"Finish": "Chrome", "Fixing": "Flange to axle casing"})
    asms.append(sb)
    prof = [(0.033, Y_CASE_F), (0.058, Y_CASE_F), (0.058, Y_CASE_F + 0.012),
            (0.045, Y_CASE_F + 0.012)]
    prof += _arc(0.068, -0.052, 0.040, 16, K)
    prof += _arc(0.061, 0.040, -0.046, 14, K)
    prof += [(0.033, K - 0.046)]
    ball = _ly(p + "_swivel_ball", prof, x0, ZA, seg=64, closed=True, mat="chrome", asm=sb)
    lib.boolean_cut(ball, [lib.cyl("c", (x0, K, ZA + sz * 0.044), (x0, K, ZA + sz * 0.080), 0.0212, seg=32) for sz in (-1, 1)])
    lib.bolt_circle(p + "_swivel_ball_bolts", (x0, Y_CASE_F - 0.010, ZA), (0, -1, 0), 0.049, 7,
                    0.0065, 0.006, mat="zinc", asm=sb)

    # --- swivel pin housing ---------------------------------------------------------
    sw = Asm(f"ax_swivel_{tag}", f"Swivel housing, {SD[s][0]}", G, parent=axle, out=(0, s, 0),
             info={"Swivel Pins": "Upper and lower, on bearings",
                   "Lubrication": "Shared cavity with CV joint"})
    asms.append(sw)
    prof = [(0.070, K - 0.010)] + _arc(0.084, -0.010, 0.045, 12, K)
    prof += [(0.064, K + 0.047), (0.064, Y_FACE), (0.030, Y_FACE), (0.030, K + 0.056)]
    prof += _arc(0.071, 0.045, -0.010, 12, K)
    obs = [_ly("h", prof, x0, ZA, seg=64, closed=True, mat=BLK, bevel=0.0015)]
    for sz in (-1, 1):                                   # swivel pin bosses
        obs.append(lib.cyl("boss", (x0, K, ZA + sz * 0.066), (x0, K, ZA + sz * 0.097), 0.032,
                           seg=32, edge=0.003, mat=BLK))
    obs.append(_ear_plate("ear", x0, TH_CAL_F, 27, Y_DISC - 0.050 - 0.012, Y_DISC - 0.050, 0.070))
    # track-rod arm (behind the axle, low); the rod end sits on top of its eye, pin down
    et = Vector((X_TRACK, K - 0.030, Z_TRACK - 0.038))
    obs.append(_bar("ta", [(x0 + 0.045, K + 0.002, ZA - 0.076), (et.x - 0.014, et.y + 0.001, et.z + 0.001)], [0.038, 0.026],
                    [0.024, 0.018], mat=BLK, bevel=0.005))
    obs.append(lib.cyl("tr", (x0 + 0.045, K + 0.002, ZA - 0.089), (x0 + 0.045, K + 0.002, ZA - 0.062), 0.0205, seg=28, edge=0.004, mat=BLK))
    obs.append(lib.ring("te", et - Vector((0, 0, 0.010)), et + Vector((0, 0, 0.010)),
                        0.0195, 0.0075, seg=24, mat=BLK))
    if s > 0:                                            # drag-link arm: RH housing only (LHD)
        ed = P_DRAG_R - Vector((0, 0, 0.038))
        obs.append(_bar("da", [(x0 - 0.062, K + 0.012, ZA + 0.052), (ed.x + 0.014, ed.y, ed.z)], [0.038, 0.026], [0.024, 0.018],
                        mat=BLK, bevel=0.005))
        obs.append(lib.cyl("dr", (x0 - 0.062, K + 0.012, ZA + 0.037), (x0 - 0.062, K + 0.012, ZA + 0.066), 0.0205, seg=28, edge=0.004,
                           mat=BLK))
        obs.append(lib.ring("de", ed - Vector((0, 0, 0.010)), ed + Vector((0, 0, 0.010)),
                            0.0195, 0.0075, seg=24, mat=BLK))
    seal_deg = [90 + 60 * k for k in range(6)]
    for deg in seal_deg:                                 # lugs behind the tabs of the seal retainer
        q = _pol(x0, 0.086, deg)
        obs.append(lib.cyl("sl", (q.x, K - 0.0100, q.z), (q.x, K + 0.006, q.z), 0.0098, seg=18, mat=BLK))
    ql = _pol(x0, 0.088, 207)                            # lug of the lock-stop bolt
    obs.append(lib.cyl("ls", (ql.x, K - 0.008, ql.z), (ql.x, K + 0.020, ql.z), 0.0115, seg=20, edge=0.0015, mat=BLK))
    lib.join(p + "_swivel_housing", obs, asm=sw)
    # retainer of the big oil seal: ring with six rounded tabs, six small bolts (p.216, swivel_p103)
    out = []
    for k in range(120):
        deg = 360 * k / 120
        dd = min(abs((deg - q + 180) % 360 - 180) for q in seal_deg)
        t = math.radians(dd) * 0.086
        r_ = 0.0800
        if t < 0.0098:
            r_ = max(r_, 0.086 + math.sqrt(0.0098 ** 2 - t * t) - 0.0004)
        q = _pol(x0, r_, deg)
        out.append((q.x, q.z))
    lib.prism(p + "_swivel_seal_retainer", out, "XZ", K - 0.0135, K - 0.0102, holes=[lib.circle2d(x0, ZA, 0.0690, 64)],
              mat="zinc", asm=sw, bevel=0.0006)
    lib.join(p + "_swivel_seal_bolts", [
        _hex("b", (q.x, K - 0.0135, q.z), (q.x, K - 0.0175, q.z), 0.0062)
        for q in (_pol(x0, 0.086, deg) for deg in seal_deg)], asm=sw)
    # lock-stop bolt with its lock nut
    lib.join(p + "_lock_stop", [
        lib.cyl("s", (ql.x, K - 0.040, ql.z), (ql.x, K + 0.024, ql.z), 0.0050, seg=14, mat="zinc"),
        _hex("h", (ql.x, K - 0.047, ql.z), (ql.x, K - 0.040, ql.z), 0.0088),
        _hex("n", (ql.x, K - 0.016, ql.z), (ql.x, K - 0.0085, ql.z), 0.0088)], asm=sw)
    # black angled strip under the lower swivel pin that carries the brake hose (FRC3725)
    zl = ZA - 0.105
    lib.join(p + "_brake_hose_strip", [
        lib.prism("a", lib.rect2d(x0 - 0.092, x0 + 0.031, K - 0.016, K + 0.016, 0.010, 4), "XY", zl - 0.0025, zl, mat=BLK, bevel=0.0008),
        lib.box("b", x0 - 0.092, x0 - 0.0895, K - 0.016, K + 0.016, zl - 0.0025, zl + 0.062, mat=BLK, bevel=0.0008)], asm=sw)
    for sz, nm in ((1, "top"), (-1, "bottom")):
        z0 = ZA + sz * 0.097
        pl = lib.prism("pl", lib.rect2d(x0 - 0.031, x0 + 0.031, K - 0.025, K + 0.025, r=0.012),
                       "XY", z0, z0 + sz * 0.008, mat="steel")
        pin = lib.cyl("pin", (x0, K, ZA + sz * 0.047), (x0, K, z0), 0.0125, seg=20, mat="steel")
        zz = 0.008 if sz > 0 else 0.0106                 # the lower bolts also hold the brake-hose strip
        bl = [_hex("b", (x0 + dx, K, z0 + sz * zz), (x0 + dx, K, z0 + sz * (zz + 0.006)), 0.0085)
              for dx in (-0.021, 0.021)]
        lib.join(f"{p}_swivel_pin_{nm}", [pl, pin] + bl, asm=sw)
        _bearing(f"{p}_swivel_pin_bearing_{nm}", (x0, K, ZA), (0, 0, sz), 0.050, 0.064, 0.0125,
                 0.021, asm=sw)
    c = _pol(x0, 0.083, 150, y=K + 0.006)
    _hex(p + "_swivel_filler_plug", c, _pol(x0, 0.091, 150, y=K + 0.006), 0.009, asm=sw)

    # --- half shaft with CV joint -----------------------------------------------------
    hs = Asm(f"ax_halfshaft_{tag}", f"Front half shaft and CV joint, {SD[s][1]}", G, parent=axle,
             out=(0, s, 0), info={"Joint": "Constant velocity, ball type"})
    asms.append(hs)
    y_in = S.Y_DIFF * s + 0.028          # inner end at the diff side gear (in +Y build space)
    sh = [lib.cyl("s", (x0, y_in + 0.03, ZA), (x0, K - 0.004, ZA), 0.0155, seg=24, mat="steel"),
          _splined("sp", (x0, y_in, ZA), (x0, y_in + 0.032, ZA), 0.0148, mat="steel")]
    lib.join(p + "_halfshaft_inner", sh, asm=hs)
    bell = _ly("bell", [(0.0, 0.826), (0.0145, 0.826), (0.0145, K + 0.062), (0.0185, K + 0.060), (0.0185, K + 0.050),
                        (0.0240, K + 0.048), (0.0240, K + 0.040), (0.0350, K + 0.034), (0.0420, K + 0.022), (0.044, K), (0.042, K - 0.018), (0.039, K - 0.026),
                        (0.035, K - 0.026), (0.037, K - 0.010), (0.037, K + 0.006),
                        (0.026, K + 0.018), (0.0, K + 0.020)], x0, ZA, seg=40, mat="steel")
    spl = _splined("sp", (x0, 0.824, ZA), (x0, 0.846, ZA), 0.0148, mat="steel")
    lib.join(p + "_cv_joint_outer", [bell, spl], asm=hs)
    _ly(p + "_cv_inner_race", [(0.0158, K - 0.013)] + _arc(0.027, -0.013, 0.012, 8, K) +
        [(0.0158, K + 0.012)], x0, ZA, seg=32, closed=True, mat="steel_dark", asm=hs)
    _ly(p + "_cv_cage", [(0.0295, K - 0.011), (0.033, K - 0.011), (0.0345, K), (0.033, K + 0.011),
                         (0.0295, K + 0.011), (0.031, K)], x0, ZA, seg=32, closed=True,
        mat="steel_brushed", asm=hs)
    bm = bmesh.new()
    for k in range(6):
        a = math.pi * k / 3
        bmesh.ops.create_uvsphere(bm, u_segments=14, v_segments=8, radius=0.0075,
                                  matrix=Matrix.Translation((x0 + 0.031 * math.cos(a), K,
                                                             ZA + 0.031 * math.sin(a))))
    lib.obj_from_bm(p + "_cv_balls", bm, mat="chrome", asm=hs)

    # --- hub, disc, caliper ---------------------------------------------------------------
    hub, disc, _ = _hub(tag, x0, "F", s, sw, True)
    cal = _caliper(tag, x0, "F", s, sw, True)
    asms += [hub, disc, cal]
    if s < 0:
        _mirror([o for a in asms for o in a.parts])


def _rear_corner(tag, s, axle):
    x0 = S.X_REAR_AXLE
    p = f"ax_{tag}"
    hs = Asm(f"ax_halfshaft_{tag}", f"Rear half shaft, {SD[s][1]}", G, parent=axle, out=(0, s, 0),
             info={"Type": "Fully floating", "Flange": "Integral with shaft, 5 bolts"})
    hub, disc, fl = _hub(tag, x0, "R", s, axle, False, flange_asm=hs)
    cal = _caliper(tag, x0, "R", s, axle, False)
    y_in = S.Y_DIFF * s + 0.028
    sh = [lib.cyl("s", (x0, y_in + 0.03, ZA), (x0, 0.846, ZA), 0.0155, seg=24, mat="steel"),
          _splined("sp", (x0, y_in, ZA), (x0, y_in + 0.032, ZA), 0.0148, mat="steel"), fl]
    lib.join(p + "_halfshaft", sh, asm=hs)
    # caliper carrier ears welded to the casing end flange
    ear = _ear_plate(p + "_caliper_bracket", x0, TH_CAL_R, 21, Y_DISC - 0.042 - 0.012,
                     Y_DISC - 0.042, 0.060)
    axle.add(ear)
    obs = [o for a in (hs, hub, disc, cal) for o in a.parts] + [ear]
    if s < 0:
        _mirror(obs)


# ==============================================================================
# axles
# ==============================================================================
def _front_axle():
    x0 = S.X_FRONT_AXLE
    C = Vector((x0, S.Y_DIFF, ZA))
    P = Vector(S.P_PINION_F)
    n = (P - C).normalized()
    ax = Asm("ax_front_axle", "Front axle", G, out=(0, 0, -1), info={
        "Type": "Live beam axle",
        "Final Drive Ratio": "3.54:1",
        "Brakes": "Discs, 298 mm",
        "Drive": "Permanent four-wheel drive",
    })
    _casing("F", C, n, Y_CASE_F, ax)
    _diff("front", "Front", C, P, ax)
    for s, sn in ((-1, "L"), (1, "R")):
        _spring_seat("F", x0, s, S.Y_SPRING_F, ax)
        # radius-arm brackets: two pairs of plates hanging in front of and behind the tube
        obs = []
        for sx in (-1, 1):
            poly = [(sx * 0.030, ZA + 0.036), (sx * 0.104, ZA + 0.030), (sx * 0.116, ZA + 0.002),
                    (sx * 0.112, ZA - 0.034), (sx * 0.086, ZA - 0.046), (sx * 0.034, ZA - 0.036)]
            for dy in (-0.031, 0.031):
                yy = s * 0.420 + dy
                obs.append(lib.prism("pl", poly, "XZ", yy - 0.003, yy + 0.003, mat=BLK))
        lib.join(f"ax_F_radius_arm_brackets_{sn}", obs, asm=ax)
        _bump_pad("F", x0, s, 0.060, ax)
    # Panhard rod bracket (right-hand end of the casing, ahead of the tube)
    px, py, pz = S.P_PANHARD_AXLE
    obs = []
    for dx in (-0.029, 0.029):
        obs.append(lib.prism("p", lib.fillet2d([(py - 0.031, pz - 0.040), (py - 0.031, pz + 0.036),
                                                (py + 0.044, pz + 0.036), (py + 0.044, pz - 0.050)],
                                               0.010), "YZ", px + dx - 0.003, px + dx + 0.003,
                             mat=BLK))
    obs.append(lib.prism("g", [(px - 0.032, pz - 0.050), (px - 0.032, pz + 0.036),
                               (-0.036, pz + 0.008), (-0.030, pz - 0.052)], "XZ", py + 0.038,
                         py + 0.044, mat=BLK))
    obs.append(lib.prism("t", [(px - 0.032, py - 0.031), (px - 0.032, py + 0.044),
                               (px + 0.032, py + 0.044), (px + 0.032, py - 0.031)],
                         "XY", pz + 0.032, pz + 0.037, mat=BLK))
    lib.join("ax_F_panhard_bracket", obs, asm=ax)
    _front_corner("FL", -1, ax)
    _front_corner("FR", 1, ax)
    return ax


def _rear_axle():
    x0 = S.X_REAR_AXLE
    C = Vector((x0, S.Y_DIFF, ZA))
    P = Vector(S.P_PINION_R)
    n = (P - C).normalized()
    ax = Asm("ax_rear_axle", "Rear axle", G, out=(0, 0, -1), info={
        "Type": "Live beam axle",
        "Half Shafts": "Fully floating",
        "Brakes": "Discs, 290 mm",
        "Final Drive Ratio": "3.54:1",
    })
    _casing("R", C, n, Y_FACE, ax)
    _diff("rear", "Rear", C, P, ax)
    for s, sn in ((-1, "L"), (1, "R")):
        _spring_seat("R", x0, s, S.Y_SPRING_R, ax)
        _bump_pad("R", x0, s, 0.076, ax)
        # lower-link bracket under the tube + damper bracket behind it
        obs = []
        for yy in (0.404, 0.466):
            obs.append(lib.prism("l", lib.fillet2d([(x0 - 0.062, ZA), (x0 + 0.030, ZA),
                                                    (x0 + 0.022, 0.318), (x0 - 0.004, 0.290),
                                                    (x0 - 0.036, 0.290), (x0 - 0.058, 0.318)],
                                                   0.012), "XZ", s * yy - 0.003, s * yy + 0.003,
                                 mat=BLK))
        for yy in (0.405, 0.475):
            obs.append(lib.prism("d", [(x0 + 0.020, ZA + 0.022), (x0 + 0.042, ZA + 0.024),
                                       (x0 + 0.142, 0.348), (x0 + 0.142, 0.335),
                                       (x0 + 0.020, 0.335)], "XZ", s * yy - 0.003,
                                 s * yy + 0.003, mat=BLK))
        obs.append(lib.box("dp", x0 + 0.030, x0 + 0.142, s * 0.402, s * 0.478, 0.335, 0.341,
                           mat=BLK, bevel=0.001))
        lib.join(f"ax_R_link_brackets_{sn}", obs, asm=ax)
    # A-frame tower on top of the casing (car centreline): closed box with a round boss for the ball pin (p.221);
    # the hole in its rear wall lets a spanner reach the nut
    ax_, ay_, az_ = S.P_AFRAME_AXLE
    zt = az_ - 0.050
    y0, y1 = ay_ - 0.050, ay_ + 0.046
    wall = [(y0 - 0.010, ZA + 0.012), (y1 + 0.006, ZA + 0.012), (y1, zt - 0.002), (y0, zt - 0.002)]
    obs = [lib.prism("f", wall, "YZ", ax_ - 0.050, ax_ - 0.045, mat=BLK, bevel=0.001),
           lib.prism("r", wall, "YZ", ax_ + 0.045, ax_ + 0.050, holes=[lib.circle2d(ay_ - 0.004, az_ - 0.076, 0.0185, 28)], mat=BLK,
                     bevel=0.001),
           lib.prism("t", lib.rect2d(ax_ - 0.052, ax_ + 0.052, y0 - 0.002, y1 + 0.002, 0.008, 4), "XY", zt - 0.008, zt - 0.003,
                     holes=[lib.circle2d(ax_, ay_, 0.0125, 24)], mat=BLK, bevel=0.0015),
           lib.ring("b", (ax_, ay_, zt - 0.0095), (ax_, ay_, zt), 0.0260, 0.0125, seg=36, mat=BLK, bevel=0.0015)]
    for y in (y0 - 0.002, y1 - 0.003):
        obs.append(lib.box("s", ax_ - 0.050, ax_ + 0.050, y, y + 0.005, ZA + 0.016, zt - 0.003, mat=BLK, bevel=0.001))
    lib.join("ax_R_aframe_bracket", obs, asm=ax)
    _rear_corner("RL", -1, ax)
    _rear_corner("RR", 1, ax)
    return ax


# ==============================================================================
# suspension
# ==============================================================================
def _springs_dampers():
    wire = 0.0072
    # rear: the spec radius would cut 7 mm into the chassis rail (outer face |Y| = 0.4075),
    # so the rear coils are slightly slimmer; the front ones stop under the turret securing ring
    for f, x0, ys, top, rs in (("F", S.X_FRONT_AXLE, S.Y_SPRING_F, S.Z_SPRING_TOP - 0.004, S.SPRING_R),
                               ("R", S.X_REAR_AXLE, S.Y_SPRING_R, S.Z_SPRING_TOP_R, 0.0550)):
        for s, sn in ((-1, "L"), (1, "R")):
            tag = f + sn
            sp = Asm(f"ax_spring_{tag}", f"{FM[f][1]} coil spring, {SD[s][1]}", G, out=(0, s, 0),
                     info={"Type": "Cylindrical coil spring",
                           "Seats": "Seat on axle and seat on chassis"})
            z0 = S.Z_SPRING_BOTTOM + wire
            lib.spring(f"ax_spring_{tag}_coil", (x0, s * ys, z0), rs, wire,
                       top - wire - z0, turns=7.6 if f == "F" else 7.0, seg=12, per_turn=32,
                       mat=BLK, asm=sp)
            sh = Asm(f"ax_shock_{tag}", f"{FM[f][0]} damper, {SD[s][0]}", G,
                     out=(0, 0, 1) if f == "F" else (0.5, s, 0),
                     info={"Type": "Telescopic hydraulic, long travel",
                           "Location": "Inside coil spring" if f == "F" else "Behind axle"})
            if f == "F":
                _damper(f"ax_shock_{tag}", (x0, s * ys, S.Z_SPRING_BOTTOM + 0.012),
                        (x0, s * ys, S.Z_SHOCK_TOP_F - 0.014), sh, top_gap=0.008)
            else:
                _damper_rear(f"ax_shock_{tag}", s, sh)
                _damper_bracket(tag, s)


def _damper_rear(pfx, s, asm):
    """Rear damper: stem with cushion rubbers at the bottom, transverse eye with bush at the top (p.241, STC3767)."""
    p0 = Vector((S.X_REAR_AXLE + 0.110, 0.440, 0.341))
    e = Vector(S.P_SHOCK_TOP_R)
    d = (e - p0).normalized()
    L = (e - p0).length
    lb = L * 0.60
    made = [lib.lathe(pfx + "_body", [(0.009, 0.019), (0.020, 0.019), (0.025, 0.025), (0.025, lb - 0.006), (0.018, lb), (0.009, lb)],
                      origin=p0, axis=d, seg=32, mat=BLK, asm=asm, bevel=0.0015),
            lib.cyl(pfx + "_rod", p0 + d * (lb - 0.01), p0 + d * (L - 0.030), 0.0065, seg=16, mat="steel_brushed", asm=asm)]
    a, b, cr = L * 0.44, L - 0.057, 0.0295
    made.append(lib.lathe(pfx + "_cover", [(cr, a), (cr, b - 0.008), (cr - 0.008, b), (0.008, b), (0.008, b - 0.003), (cr - 0.004, b - 0.003),
                                           (cr - 0.0025, b - 0.010), (cr - 0.0025, a)], origin=p0, axis=d, seg=32, closed=True, mat=BLK,
                          asm=asm))
    Y = Vector((0, 1, 0))
    made.append(lib.join(pfx + "_eye", [lib.ring("e", e - Y * 0.0125, e + Y * 0.0125, 0.0185, 0.0140, seg=32, mat=BLK),
                                        lib.cyl("n", e - d * 0.060, e - d * 0.016, 0.0095, seg=20, mat=BLK)], asm=asm))
    made.append(lib.lathe(pfx + "_eye_bush", [(0.0066, -0.0155), (0.0125, -0.0155), (0.0150, -0.0130), (0.0140, -0.0120), (0.0140, 0.0120),
                                              (0.0150, 0.0130), (0.0125, 0.0155), (0.0066, 0.0155)], origin=e, axis=Y, seg=24, closed=True,
                          mat="rubber", asm=asm))
    ret = [lib.lathe("w", [(0.0064, 0.0), (0.0150, 0.0), (0.0185, -0.0030), (0.0195, -0.0022), (0.0156, 0.0018), (0.0064, 0.0018)],
                     origin=e + Y * (sg * 0.0157), axis=Y * sg, seg=28, closed=True, mat="zinc") for sg in (-1, 1)]
    ret.append(_hex("n", e + Y * 0.0177, e + Y * 0.0262, 0.0100))
    made.append(lib.join(pfx + "_eye_fixings", ret, asm=asm))
    bush = [(0.007, 0.0), (0.017, 0.0), (0.020, 0.004), (0.020, 0.011), (0.016, 0.015), (0.007, 0.015)]
    q = p0 - d * 0.006
    made.append(lib.join(pfx + "_bushes", [lib.lathe("a", bush, origin=p0 + d * 0.002, axis=d, seg=20, mat="rubber"),
                                           lib.lathe("b", bush, origin=q - d * 0.002, axis=-d, seg=20, mat="rubber")], asm=asm))
    made.append(lib.join(pfx + "_fixings", [
        lib.cyl("w", p0 + d * 0.017, p0 + d * 0.0195, 0.021, seg=20, mat="zinc"),
        lib.cyl("w", q - d * 0.0195, q - d * 0.017, 0.021, seg=20, mat="zinc"),
        _hex("n", q - d * 0.0285, q - d * 0.0195, 0.011),
        lib.cyl("s", q - d * 0.036, p0 + d * 0.02, 0.006, seg=12, mat="zinc")], asm=asm))
    if s < 0:
        _mirror(made)


def _damper_bracket(tag, s):
    """Triangular casting NRC7981 with the stud for the damper eye, three long bolts through the rail (p.241)."""
    a = Asm(f"ax_shock_bracket_{tag}", f"Rear damper upper bracket, {SD[s][0]}", G, out=(0, s, 0),
            info={"Fixing": "3 M10 bolts through the chassis side member"})
    e = Vector(S.P_SHOCK_TOP_R)
    yo, yi = S.Y_RAIL + S.RAIL_W / 2, S.Y_RAIL - S.RAIL_W / 2
    bolts = [(e.x - 0.031, 0.688), (e.x + 0.046, 0.688), (e.x + 0.012, 0.623)]
    pts = _hull([q for c in bolts for q in lib.circle2d(c[0], c[1], 0.0112, 16)])
    obs = [lib.prism("p", pts, "XZ", yo + 0.0005, yo + 0.0085, mat=BLK, bevel=0.002),
           lib.lathe("b", [(0.0, 0.0), (0.0220, 0.0), (0.0165, 0.010), (0.0150, e.y - 0.0185 - yo - 0.006), (0.0, e.y - 0.0185 - yo - 0.006)],
                     origin=(e.x, yo + 0.006, e.z), axis=(0, 1, 0), seg=28, mat=BLK)]
    made = [lib.join(f"ax_shock_bracket_{tag}_casting", obs, asm=a),
            lib.cyl(f"ax_shock_bracket_{tag}_stud", (e.x, yo + 0.010, e.z), (e.x, e.y + 0.0300, e.z), 0.0064, seg=16, mat="zinc", asm=a),
            lib.join(f"ax_shock_bracket_{tag}_bolts", [
                _bolt("b", (x, yo + 0.0085, z), (x, yi, z), 0.0050) for x, z in bolts], asm=a)]
    if s < 0:
        _mirror(made)


def _radius_arm(sn, s):
    """Front radius arm NTC2705: C-shaped fork with two eyes at the axle, fluted arm, stepped threaded stem that runs
    through the frame bracket between two rubbers and two dished washers (p.233)."""
    a = Asm(f"ax_radius_arm_{sn}", f"Front radius arm, {SD[s][0]}", G,
            out=(0, 0, -1), info={"Function": "Fore-and-aft location of front axle",
                                  "Fixing": "Two bushes at axle, threaded stem at chassis"})
    p = f"ax_radius_arm_{sn}"
    E_ = Vector(S.P_RADIUS_ARM)
    yA = 0.420
    Fx, Rx, Ez = -0.0885, 0.0885, ZA - 0.010
    xe = 0.782                                           # shoulder where the stem begins
    A = Vector((0.100, yA, 0.376))
    d = (E_ - A).normalized()
    ze = A.z + (xe - A.x) / d.x * d.z

    def yoff(x):
        return yA + min(max(x - A.x, 0.0), 1.0) / d.x * d.y
    forg = [_sector("c", [(0.052, -0.015), (0.081, -0.015), (0.081, 0.015), (0.052, 0.015)],
                    186, 354, 0.0, seg=28, mat=BLK, bevel=0.004),
            lib.prism("w", [(0.050, 0.336), (0.100, 0.420), (xe, ze + 0.017), (xe, ze - 0.017)], "XZ", -0.006, 0.006, mat=BLK),
            _bar("t", [(0.080, 0, 0.417), (xe, 0, ze + 0.0155)], 0.030, 0.012, mat=BLK),
            _bar("b", [(0.040, 0, 0.330), (xe, 0, ze - 0.0155)], 0.030, 0.012, mat=BLK)]
    for ob in forg:
        for v in ob.data.vertices:
            v.co.y += yoff(v.co.x)
    forg.append(lib.ring("ef", (Fx, yA - 0.025, Ez), (Fx, yA + 0.025, Ez), 0.033, 0.024, mat=BLK))
    forg.append(lib.ring("er", (Rx, yA - 0.025, Ez), (Rx, yA + 0.025, Ez), 0.033, 0.024, mat=BLK))
    t0 = -(E_.x - xe) / d.x
    forg.append(lib.lathe("st", [(0.0, t0 - 0.030), (0.0200, t0 - 0.012), (0.0215, t0), (0.0190, t0 + 0.014), (0.0135, t0 + 0.022),
                                 (0.0135, -0.0375), (0.0092, -0.0365), (0.0092, 0.030)], origin=E_, axis=d, seg=24, mat=BLK))
    lib.join(p + "_forging", forg, asm=a)
    lib.lathe(p + "_stem_thread", [(0.0088, 0.028)] + [(0.0092 if k % 2 else 0.0084, 0.030 + 0.0016 * k) for k in range(22)] +
              [(0.0070, 0.0660), (0.0, 0.0665)], origin=E_, axis=d, seg=16, mat="zinc", asm=a)
    rub = [(0.0092, 0.0032), (0.0135, 0.0032), (0.0210, 0.0036), (0.0275, 0.0080), (0.0275, 0.0230), (0.0235, 0.0290), (0.0092, 0.0290)]
    lib.join(p + "_chassis_bushes", [lib.lathe("r", rub, origin=E_, axis=d * k, seg=28, closed=True, mat="rubber") for k in (-1, 1)],
             asm=a)
    dish = [(0.0092, 0.0292), (0.0230, 0.0292), (0.0290, 0.0245), (0.0305, 0.0258), (0.0242, 0.0322), (0.0092, 0.0322)]
    lib.join(p + "_chassis_washers", [lib.lathe("w", dish, origin=E_, axis=d * k, seg=32, closed=True, mat="zinc") for k in (-1, 1)],
             asm=a)
    _hex(p + "_chassis_nut", E_ + d * 0.0324, E_ + d * 0.0480, 0.0170, asm=a)
    for nm, c, r, w, hl in (("axle_front", (Fx, yA, Ez), 0.024, 0.0515, 0.037),
                            ("axle_rear", (Rx, yA, Ez), 0.024, 0.0515, 0.037)):
        _bush(f"{p}_bush_{nm}", c, (0, 1, 0), r, w, a)
        _bolt(f"{p}_bolt_{nm}", (c[0], c[1] + hl, c[2]), (c[0], c[1] - hl, c[2]), 0.0075, asm=a)
    if s < 0:
        _mirror(a.parts)


def _trailing_arm(sn, s):
    """Rear lower link LR049068: eye at the axle only; the front end is a threaded stem in a round rubber mounting
    STC618 with a three-cornered flange, three bolts, plain washer and nut (p.238)."""
    a = Asm(f"ax_trailing_arm_{sn}", f"Rear trailing link, {SD[s][0]}", G,
            out=(0, 0, -1), info={"Function": "Fore-and-aft location of rear axle",
                                  "Fixing": "Rubber mounting at chassis, bush below axle casing"})
    p = f"ax_trailing_arm_{sn}"
    c0 = Vector(S.P_TRAILING_ARM)
    c1 = Vector((S.X_REAR_AXLE - 0.020, S.Y_TRAILING_AXLE, 0.326))
    d = (c1 - c0).normalized()
    L = (c1 - c0).length
    obs = [lib.lathe("t", [(0.0, -0.030), (0.0100, -0.030), (0.0100, 0.0375), (0.0145, 0.0385), (0.0145, 0.052), (0.0170, 0.062),
                           (0.0170, L - 0.060), (0.0135, L - 0.022), (0.0, L)], origin=c0, axis=d, seg=24, mat=BLK),
           lib.ring("e", (c1.x, c1.y - 0.026, c1.z), (c1.x, c1.y + 0.026, c1.z), 0.028, 0.020, mat=BLK)]
    lib.join(p + "_link", obs, asm=a)
    _bush(f"{p}_bush_axle", c1, (0, 1, 0), 0.020, 0.0505, a)
    _bolt(f"{p}_bolt_axle", (c1.x, c1.y + 0.038, c1.z), (c1.x, c1.y - 0.038, c1.z), 0.0075, asm=a)
    # mounting: rubber through the plate, flange on its front face
    M = Matrix((Vector((0, 1, 0)), d.cross(Vector((0, 1, 0))), d)).transposed().to_4x4()
    M.translation = c0
    lib.lathe(p + "_mounting_rubber", [(0.0102, -0.0330), (0.0240, -0.0330), (0.0285, -0.0280), (0.0300, -0.0050), (0.0300, 0.0300),
                                       (0.0270, 0.0360), (0.0102, 0.0365)], origin=c0, axis=d, seg=36, closed=True, mat="rubber", asm=a)
    cs = [(0.0430 * math.cos(q), 0.0430 * math.sin(q)) for q in (math.radians(v) for v in (90, 210, 330))]
    fl = lib.prism(p + "_mounting_flange", _hull([q for c in cs for q in lib.circle2d(c[0], c[1], 0.0100, 14)] + lib.circle2d(0, 0, 0.0355, 40)),
                   "XY", -0.0045, -0.0004, holes=[lib.circle2d(0, 0, 0.0303, 36)], mat=BLK, asm=a, bevel=0.0008)
    _place(fl, M)
    bl = []
    for c in cs:
        q = M @ Vector((c[0], c[1], 0))
        bl.append(_bolt("b", q - d * 0.0045, q + d * 0.0052, 0.0042))
    lib.join(p + "_mounting_bolts", bl, asm=a)
    lib.join(p + "_stem_nut", [lib.cyl("w", c0 - d * 0.0360, c0 - d * 0.0332, 0.0225, seg=28, mat="zinc"),
                               _hex("n", c0 - d * 0.0510, c0 - d * 0.0360, 0.0165),
                               lib.cyl("s", c0 - d * 0.0590, c0 - d * 0.0290, 0.0095, seg=16, mat="zinc")], asm=a)
    if s < 0:
        _mirror(a.parts)


def _aframe():
    a = Asm("ax_aframe", "Rear A-frame (upper link)", G, out=(0, 0, 1), info={
        "Function": "Lateral location of rear axle",
        "Construction": "Two upper links converging on a ball joint on the axle",
    })
    bx, by, bz = S.P_AFRAME_AXLE
    cx, cy, cz = S.P_AFRAME_CHASSIS
    zt = bz + 0.005                   # level of the two clamp bolts
    for s, sn in ((-1, "L"), (1, "R")):
        # forged, fluted (H-section), straight but for one shallow crank before the fulcrum (LR045324)
        k0 = Vector((cx + 0.024, cy - 0.003, cz - 0.004))
        k1 = Vector((bx - 0.178, 0.077, zt + 0.006))
        arm = [_ibar("a", [k0, k1], [0.030, 0.026], [0.040, 0.034]),
               _bar("b", [(k1.x - 0.010, k1.y + 0.007, k1.z), k1, (bx - 0.128, 0.0480, zt), (bx - 0.022, 0.048, zt)], [0.024, 0.022],
                    [0.034, 0.030], mat=BLK),
               lib.ring("e", (cx, cy - 0.025, cz), (cx, cy + 0.025, cz), 0.0265, 0.019, mat=BLK)]
        o1 = lib.join(f"ax_aframe_arm_{sn}", arm, asm=a)
        o2 = _bush(f"ax_aframe_bush_{sn}", (cx, cy, cz), (0, 1, 0), 0.019, 0.0495, a)
        o3 = _bolt(f"ax_aframe_pivot_bolt_{sn}", (cx, cy - 0.034, cz), (cx, cy + 0.030, cz),
                   0.0075, asm=a, nut=False)
        if s < 0:
            _mirror([o1, o2, o3])
    for k, dx in enumerate((0.050, 0.095)):
        _bolt(f"ax_aframe_clamp_bolt_{k}", (bx - dx, 0.060, zt), (bx - dx, -0.060, zt), 0.0075,
              asm=a)
    # fulcrum bracket + ball joint
    fj = Asm("ax_aframe_balljoint", "A-frame ball joint", G, parent=a,
             out=(0, 0, 1), info={"Fixing": "Taper pin in bracket on axle casing"})
    obs = [lib.cyl("r", (bx, by, bz - 0.015), (bx, by, bz + 0.028), 0.037, seg=40, edge=0.003,
                   mat=BLK),
           lib.box("w", bx - 0.118, bx - 0.020, -0.030, 0.030, zt - 0.016, zt + 0.016, mat=BLK,
                   bevel=0.005)]
    for dx in (0.050, 0.095):
        obs.append(lib.cyl("t", (bx - dx, -0.036, zt), (bx - dx, 0.036, zt), 0.019, seg=24,
                           mat=BLK))
    lib.join("ax_aframe_fulcrum_bracket", obs, asm=fj)
    body = [lib.lathe("b", [(0.0, bz - 0.040), (0.020, bz - 0.040), (0.026, bz - 0.030),
                            (0.026, bz + 0.026), (0.022, bz + 0.032), (0.0, bz + 0.033)],
                      origin=(bx, by, 0), axis=(0, 0, 1), seg=32, mat="steel_dark"),
            lib.prism("f", lib.fillet2d([(bx - 0.024, by - 0.050), (bx + 0.024, by - 0.050),
                                         (bx + 0.024, by + 0.050), (bx - 0.024, by + 0.050)],
                                        0.022), "XY", bz - 0.023, bz - 0.015, mat="steel_dark")]
    lib.join("ax_aframe_balljoint_body", body, asm=fj)
    lib.join("ax_aframe_balljoint_bolts", [
        _hex("h", (bx, by + sy * 0.039, bz - 0.031), (bx, by + sy * 0.039, bz - 0.023), 0.008)
        for sy in (-1, 1)], asm=fj)
    lib.lathe("ax_aframe_balljoint_boot", [(0.021, bz - 0.0495), (0.026, bz - 0.046),
                                           (0.026, bz - 0.040), (0.021, bz - 0.036),
                                           (0.026, bz - 0.032), (0.024, bz - 0.026),
                                           (0.010, bz - 0.026), (0.010, bz - 0.0495)],
              origin=(bx, by, 0), axis=(0, 0, 1), seg=28, closed=True, mat="rubber", asm=fj)
    pin = [lib.lathe("p", [(0.0, bz - 0.079), (0.008, bz - 0.079), (0.008, bz - 0.062),
                           (0.012, bz - 0.050), (0.012, bz - 0.030), (0.0, bz - 0.030)],
                     origin=(bx, by, 0), axis=(0, 0, 1), seg=16, mat="zinc"),
           _hex("n", (bx, by, bz - 0.0745), (bx, by, bz - 0.064), 0.014),
           lib.cyl("w", (bx, by, bz - 0.064), (bx, by, bz - 0.0605), 0.019, seg=20, mat="zinc")]
    lib.join("ax_aframe_balljoint_pin", pin, asm=fj)


def _panhard():
    a = Asm("ax_panhard", "Panhard rod", G, out=(-1, 0, 0), info={
        "Function": "Lateral location of front axle",
        "Fixing": "Bushes at left chassis side member and axle casing",
    })
    c0, c1 = Vector(S.P_PANHARD_CHASSIS), Vector(S.P_PANHARD_AXLE)
    ax_x = Vector((1, 0, 0))
    obs = [lib.tube("t", [c0 + Vector((0, 0.022, 0)), c0 + Vector((0, 0.075, 0.0)),
                          c0 + Vector((-0.012, 0.16, -0.004)), c1 + Vector((-0.012, -0.19, 0.004)),
                          c1 + Vector((0, -0.075, 0)), c1 + Vector((0, -0.022, 0))], 0.0135,
                    seg=20, fillet=0.06, mat=BLK)]
    for c in (c0, c1):
        obs.append(lib.ring("e", c - ax_x * 0.024, c + ax_x * 0.024, 0.026, 0.0185, mat=BLK))
    lib.join("ax_panhard_rod", obs, asm=a)
    for nm, c in (("chassis", c0), ("axle", c1)):
        _bush(f"ax_panhard_bush_{nm}", c, ax_x, 0.0185, 0.0495, a)
        _bolt(f"ax_panhard_bolt_{nm}", c + ax_x * 0.036, c - ax_x * 0.036, 0.007, asm=a)
    # cast arm on the inside of the left rail, two long bolts through it, forked at the rod eye (p.233/17)
    b = Asm("ax_panhard_bracket", "Panhard rod chassis bracket", G, out=(0, 1, -0.3), info={
        "Construction": "Casting bolted to the left chassis side member", "Fixing": "2 long bolts"})
    yi, yo = S.Y_RAIL - S.RAIL_W / 2, S.Y_RAIL + S.RAIL_W / 2
    pl = lib.fillet2d([(c0.x - 0.066, 0.630, 0.014), (c0.x + 0.030, 0.630, 0.014), (c0.x + 0.036, 0.540, 0.02), (c0.x + 0.035, 0.524, 0.004),
                       (c0.x - 0.035, 0.524, 0.004), (c0.x - 0.066, 0.575, 0.02)], 0.01)
    obs = [lib.prism("p", pl, "XZ", -yi + 0.0005, -yi + 0.016, mat=BLK, bevel=0.003)]
    for dx in (-0.0365, 0.0255):
        ch = lib.fillet2d([(-yi + 0.016, 0.560, 0.004), (-yi + 0.016, 0.512, 0.010), (c0.y + 0.026, 0.486, 0.014), (c0.y - 0.004, 0.476, 0.016),
                           (c0.y - 0.027, 0.490, 0.016), (c0.y - 0.027, 0.532, 0.006), (-yi + 0.0005, 0.532, 0.001), (-yi + 0.0005, 0.560, 0.001)], 0.01)
        obs.append(lib.prism("c", ch, "YZ", c0.x + dx, c0.x + dx + 0.011, mat=BLK, bevel=0.0025))
    obs.append(lib.prism("r", [(-yi + 0.014, 0.622), (-yi + 0.024, 0.560), (-yi + 0.016, 0.522), (-yi + 0.010, 0.522)], "YZ", c0.x - 0.022,
                         c0.x - 0.012, mat=BLK, bevel=0.002))
    q = Vector((c0.x - 0.0365, -yi + 0.006, 0.5185))       # boss for the stud of the steering box tie bar
    obs.append(lib.cyl("s", q - ax_x * 0.004, q + ax_x * 0.020, 0.0115, seg=20, edge=0.001, mat=BLK))
    lib.join("ax_panhard_bracket_casting", obs, asm=b)
    lib.join("ax_panhard_bracket_bolts", [_bolt("b", (x, -yi + 0.016, 0.603), (x, -yo, 0.603), 0.0065)
                                          for x in (c0.x - 0.046, c0.x + 0.012)], asm=b)


# ==============================================================================
# steering
# ==============================================================================
P_DROP_BALL = Vector((-0.186, -0.470, 0.446))     # ball centre in the drop arm, pin up into the drag link eye
P_DRAG_R = Vector((-0.205, Y_KP - 0.040, 0.468))  # drag-link ball joint above the RH swivel arm, pin down
X_TRACK, Z_TRACK = 0.165, 0.302                   # track-rod axis; pins down into the swivel arms


def _steering_box():
    a = Asm("ax_steering_box", "Power steering box", G, out=(0, -1, 0), info={
        "Type": "Worm, rack piston and sector shaft",
        "Assistance": "Hydraulic, integral",
        "Fixing": "Outside left chassis side member",
    })
    I = Vector(S.P_STEER_BOX_INPUT)
    u = Vector((1, 0, 0.14)).normalized()         # worm / input shaft axis
    bx, _, _ = S.P_STEERING_BOX
    yS = -(S.Y_RAIL + S.RAIL_W / 2 + 0.008) - 0.040   # sector shaft axis, clear of the mounting plate
    AL = "paint_engine"                           # cast body painted black (trade photo STC8383)
    zc = I.z + (bx - I.x) / u.x * u.z             # worm axis height at the sector shaft
    side = u.cross(Vector((0, 0, 1))).normalized()        # toward the car's left when it points to -Y
    if side.y > 0:
        side = -side
    vup = side.cross(u).normalized()
    if vup.z < 0:
        vup = -vup
    zf = 0.726                                    # top flange of the sector housing
    end = -0.150                                  # open recessed end of the big cylinder, along u
    obs = [lib.lathe("s", [(0.0, 0.515), (0.022, 0.515), (0.026, 0.519), (0.028, 0.545), (0.034, 0.566), (0.037, 0.600),
                           (0.037, zf), (0.0, zf)], origin=(bx, yS, 0), axis=(0, 0, 1), seg=40, mat=AL, bevel=0.002),
           lib.box("sf", bx - 0.041, bx + 0.041, yS - 0.041, yS + 0.041, zf - 0.004, zf + 0.010, mat=AL, bevel=0.009, bevel_seg=3),
           lib.box("bl", bx - 0.048, bx + 0.040, yS - 0.004, I.y + 0.010, zc - 0.044, zc + 0.030, mat=AL, bevel=0.012,
                   bevel_seg=3),
           # big cylinder across the body, its end open and recessed
           lib.lathe("c", [(0.0, end + 0.012), (0.0310, end + 0.012), (0.0310, end), (0.0365, end), (0.0380, end + 0.003),
                           (0.0380, end + 0.016), (0.0365, end + 0.020), (0.0365, -0.046), (0.0350, -0.036), (0.0290, -0.030),
                           (0.0, -0.030)], origin=I, axis=u, seg=44, mat=AL, bevel=0.0012),
           lib.cyl("v", I - u * 0.032, I - u * 0.008, 0.028, seg=32, edge=0.003, mat=AL),
           lib.box("m", bx - 0.075, bx + 0.075, yS + 0.0397, yS + 0.027, 0.548, 0.652, mat=AL,
                   bevel=0.004),
           # boss of the round slotted adjuster, on the outside of the body
           lib.cyl("ab", (bx + 0.012, yS - 0.020, 0.640), (bx + 0.012, yS - 0.046, 0.640), 0.0215, seg=30, edge=0.002, mat=AL),
           # lug under the box for the tie bar
           lib.prism("l", lib.fillet2d([(bx - 0.074, yS - 0.012), (bx - 0.010, yS - 0.014), (bx - 0.010, yS + 0.034),
                                        (bx - 0.074, yS + 0.034)], 0.012), "XY", 0.5165, 0.5300, mat=AL, bevel=0.002)]
    for k in range(4):
        ang = math.radians(-150 + 40 * k)
        obs.append(lib.box("rib", bx + 0.034 * math.cos(ang) - 0.003, bx + 0.034 * math.cos(ang) + 0.003,
                           yS + 0.034 * math.sin(ang) - 0.005, yS + 0.034 * math.sin(ang) + 0.005, 0.585, zf, mat=AL, bevel=0.002))
    lib.join("ax_steer_box_body", obs, asm=a)
    # square top cover: four corner bolts, domed centre with the adjuster and its lock nut, bleed screw
    zt = zf + 0.0105
    lib.join("ax_steer_box_top_cover", [
        lib.box("c", bx - 0.041, bx + 0.041, yS - 0.041, yS + 0.041, zt, zt + 0.009, mat=AL, bevel=0.007, bevel_seg=3),
        lib.lathe("d", [(0.0240, 0.006), (0.0220, 0.0125), (0.0120, 0.0190), (0.0, 0.0190)], origin=(bx, yS, zt), axis=(0, 0, 1),
                  seg=32, mat=AL)], asm=a)
    lib.join("ax_steer_box_cover_bolts", [o for sx in (-1, 1) for sy in (-1, 1) for o in (
        lib.cyl("w", (bx + sx * 0.030, yS + sy * 0.030, zt + 0.009), (bx + sx * 0.030, yS + sy * 0.030, zt + 0.0105), 0.0105, seg=20,
                mat="steel_dark"),
        _hex("h", (bx + sx * 0.030, yS + sy * 0.030, zt + 0.0105), (bx + sx * 0.030, yS + sy * 0.030, zt + 0.0180), 0.0088,
             mat="steel_dark"))] + [
        _hex("n", (bx, yS, zt + 0.0190), (bx, yS, zt + 0.0260), 0.0090, mat="steel_dark"),
        lib.cyl("a", (bx, yS, zt + 0.0190), (bx, yS, zt + 0.0340), 0.0048, seg=12, mat="steel_dark"),
        _hex("bh", (bx - 0.018, yS - 0.034, zt + 0.009), (bx - 0.018, yS - 0.034, zt + 0.0150), 0.0052, mat="steel_dark"),
        lib.cyl("bs", (bx - 0.018, yS - 0.034, zt + 0.0150), (bx - 0.018, yS - 0.034, zt + 0.0210), 0.0030, seg=10, mat="steel_dark")],
        asm=a)
    # end plug with a hexagon recess inside the open cylinder end
    q = I + u * (end + 0.012)
    M = lib._axis_matrix(q, -u)
    plug = lib.prism("p", lib.circle2d(0, 0, 0.0170, 32), "XY", -0.001, 0.0075, mat="steel_dark", bevel=0.0008,
                     holes=[[(0.0085 * math.cos(math.pi * k / 3), 0.0085 * math.sin(math.pi * k / 3)) for k in range(6)]])
    _place(plug, M)
    snap = lib.ring("s", q - u * 0.0095, q - u * 0.0080, 0.0312, 0.0285, seg=40, mat="steel")
    lib.join("ax_steer_box_end_cap", [plug, snap], asm=a)
    # round adjuster plug with a screwdriver slot
    sl = lib.cyl("ax_steer_box_adjuster_plug", (bx + 0.012, yS - 0.040, 0.640), (bx + 0.012, yS - 0.0515, 0.640), 0.0165, seg=32,
                 mat="steel_dark", asm=a, edge=0.001)
    lib.boolean_cut(sl, [lib.box("c", bx - 0.010, bx + 0.034, yS - 0.060, yS - 0.0475, 0.6382, 0.6418, bevel=0.0)])
    # thin transfer pipe over the outside of the body (RTC4401)
    qa = I + u * (end + 0.030) + side * 0.0300 + vup * 0.0240
    na = (side * 0.0300 + vup * 0.0240).normalized()
    qb = I - u * 0.0200 + side * 0.0275
    lib.tube("ax_steer_box_transfer_pipe", [qa, qa + na * 0.020, qa + na * 0.022 + u * 0.030, (bx + 0.050, yS + 0.026, zt + 0.004),
                                            qb + side * 0.022 - u * 0.016, qb + side * 0.020, qb], 0.0031, seg=12, fillet=0.012,
             fillet_n=5, mat="steel_dark", asm=a)
    lib.join("ax_steer_box_pipe_unions", [_hex("a", qa - na * 0.004, qa + na * 0.010, 0.0062, mat="steel_dark"),
                                          _hex("b", qb - side * 0.002, qb + side * 0.010, 0.0062, mat="steel_dark")], asm=a)
    lib.join("ax_steer_box_mount_bolts", [
        _hex("b", (bx + dx, yS + 0.027, z), (bx + dx, yS + 0.019, z), 0.010)
        for dx in (-0.060, 0.060) for z in (0.565, 0.635)], asm=a)
    ports = []
    for t, r in ((-0.021, 0.0075), (-0.075, 0.0075)):
        q = I + u * t + Vector((0, 0, 0.026 if t > -0.03 else 0.035))
        ports.append(_hex("p", q, q + Vector((0, 0, 0.016)), r + 0.003))
        ports.append(lib.cyl("p2", q + Vector((0, 0, 0.016)), q + Vector((0, 0, 0.024)), 0.005,
                             seg=10, mat="zinc"))
    lib.join("ax_steer_box_ports", ports, asm=a)
    # internals -------------------------------------------------------------------
    sec = [lib.lathe("s", [(0.0, 0.468), (0.011, 0.468), (0.011, 0.489), (0.016, 0.492),
                           (0.016, 0.730), (0.0, 0.730)], origin=(bx, yS, 0), axis=(0, 0, 1),
                     seg=24, mat="steel"),
           _splined("sp", (bx, yS, 0.489), (bx, yS, 0.513), 0.0145, mat="steel")]
    fan = [(bx, yS - 0.012)]
    for k in range(13):
        ang = math.radians(52 + 76 * k / 12)
        rr = 0.054 if k % 2 == 0 else 0.047
        fan.append((bx + rr * math.cos(ang), yS + rr * math.sin(ang)))
    sec.append(lib.prism("f", fan, "XY", zc - 0.013, zc + 0.013, mat="steel", bevel=0.001))
    lib.join("ax_steer_box_sector_shaft", sec, asm=a)
    lib.lathe("ax_steer_box_piston", [(0.012, -0.112), (0.031, -0.112), (0.031, -0.098),
                                      (0.029, -0.096), (0.029, -0.090), (0.031, -0.088),
                                      (0.031, -0.046), (0.012, -0.046)], origin=I, axis=u,
              seg=32, closed=True, mat="steel_brushed", asm=a)
    worm = [lib.lathe("w", [(0.0, -0.116), (0.008, -0.116), (0.008, -0.104), (0.0115, -0.102),
                            (0.0115, -0.048), (0.008, -0.046), (0.008, -0.036), (0.021, -0.034),
                            (0.021, -0.012), (0.009, -0.010), (0.009, -0.004)], origin=I, axis=u,
                      seg=24, mat="steel"),
            _splined("sp", I - u * 0.006, I + u * 0.014, 0.0092, n=16, depth=0.0009, mat="steel")]
    lib.join("ax_steer_box_worm_input_shaft", worm, asm=a)

    # drop arm ---------------------------------------------------------------------
    da = Asm("ax_drop_arm", "Drop arm", G, parent=a, out=(0, 0, -1),
             info={"Fixing": "Splined to sector shaft", "Joint": "Ball pin for drag link"})
    c = P_DROP_BALL
    arm = [lib.lathe("b", [(0.012, 0.4895), (0.027, 0.4895), (0.0285, 0.493), (0.027, 0.5125), (0.012, 0.5125)], origin=(bx, yS, 0),
                     axis=(0, 0, 1), seg=32, closed=True, mat=BLK, bevel=0.0015),
           _bar("a", [(bx + 0.016, yS, 0.501), (bx + 0.060, yS - 0.005, 0.496), (c.x - 0.050, c.y + 0.001, 0.468),
                      (c.x - 0.012, c.y, c.z + 0.001)], [0.042, 0.027], [0.021, 0.017], fillet=0.035, mat=BLK, bevel=0.005),
           lib.lathe("h", [(0.0, -0.019), (0.012, -0.019), (0.021, -0.012), (0.023, 0.0),
                           (0.022, 0.009), (0.016, 0.013), (0.0, 0.013)], origin=c,
                     axis=(0, 0, 1), seg=24, mat=BLK)]
    lib.join("ax_drop_arm_forging", arm, asm=da)
    lib.join("ax_drop_arm_nut", [
        lib.cyl("w", (bx, yS, 0.487), (bx, yS, 0.490), 0.022, seg=24, mat="zinc"),
        _hex("n", (bx, yS, 0.473), (bx, yS, 0.487), 0.019)], asm=da)
    _ball_joint("ax_drop_arm_ball", c, (0, 0, 1), None, da, body=False)

    # tie bar ANR2994 (p.248/9): forged, cranked; two bolts under the box, threaded stud through the boss of the
    # Panhard bracket (photo of the 1998 car from below)
    tb = Asm("ax_steer_tie_bar", "Steering box tie bar", G, parent=a, out=(0, 0, -1),
             info={"Connects": "Steering box to Panhard rod bracket"})
    st = Vector((S.P_PANHARD_CHASSIS[0] - 0.0365, -(S.Y_RAIL - S.RAIL_W / 2) + 0.006, 0.5185))
    b0, b1 = (bx - 0.059, yS + 0.008), (bx - 0.024, yS + 0.030)
    zb = 0.5090
    bar = [_bar("f", [(b0[0] - 0.014, b0[1] - 0.009, zb), (b1[0] + 0.016, b1[1] + 0.010, zb)], 0.026, 0.0125, mat=BLK, bevel=0.004),
           lib.tube("k", [(b1[0] + 0.006, b1[1] + 0.004, zb), (b1[0] + 0.030, b1[1] + 0.024, zb - 0.001), (st.x - 0.070, st.y - 0.012, 0.5110),
                          (st.x - 0.042, st.y, 0.5180), (st.x - 0.0175, st.y, st.z)], 0.0082, seg=16, fillet=0.018, mat=BLK),
           lib.cyl("s", st - Vector((0.020, 0, 0)), st + Vector((0.036, 0, 0)), 0.0060, seg=14, mat="zinc"),
           _hex("n1", st - Vector((0.0135, 0, 0)), st - Vector((0.0045, 0, 0)), 0.0100),
           _hex("n2", st + Vector((0.0205, 0, 0)), st + Vector((0.0295, 0, 0)), 0.0100)]
    lib.join("ax_steer_tie_bar_forging", bar, asm=tb)
    lib.join("ax_steer_tie_bar_bolts", [_bolt("b", (q[0], q[1], zb - 0.0065), (q[0], q[1], zb + 0.0115), 0.0055, nut=False)
                                        for q in (b0, b1)], asm=tb)
    return a


def _steering_shaft():
    a = Asm("ax_steering_shaft", "Lower steering shaft", G, out=(0, -1, 0.5), info={
        "Construction": "Intermediate shaft with two universal joints",
        "Connects": "Steering column to steering box",
    })
    I = Vector(S.P_STEER_BOX_INPUT)
    B = Vector(S.P_STEER_COLUMN_BULKHEAD)
    u = Vector((1, 0, 0.14)).normalized()
    w = (Vector(S.P_STEERING_WHEEL) - B).normalized()
    j1 = I + u * 0.050
    j2 = B - w * 0.050
    d = (j2 - j1).normalized()
    _ujoint("ax_steer_uj_lower", j1, -u, d, a)
    _ujoint("ax_steer_uj_upper", j2, -d, w, a)
    L = (j2 - j1).length
    lib.lathe("ax_steer_lower_shaft", [(0.0, 0.045), (0.0095, 0.045), (0.0095, L * 0.48),
                                       (0.013, L * 0.50), (0.013, L - 0.045), (0.0, L - 0.045)],
              origin=j1, axis=d, seg=20, mat="steel_dark", asm=a)
    lib.lathe("ax_steer_shaft_gaiter", [(0.0105, L * 0.42), (0.016, L * 0.43), (0.013, L * 0.445),
                                        (0.016, L * 0.46), (0.013, L * 0.475), (0.016, L * 0.49),
                                        (0.0135, L * 0.505)], origin=j1, axis=d, seg=20,
              mat="rubber", asm=a)


def _rod_clamp(name, c, axis, r_rod):
    c, ax_ = Vector(c), Vector(axis).normalized()
    side = ax_.cross(Vector((0, 0, 1))).normalized()
    obs = [lib.ring("r", c - ax_ * 0.007, c + ax_ * 0.007, r_rod + 0.0045, r_rod - 0.001, seg=20,
                    mat="zinc"),
           lib.box("e", -0.006, 0.006, -0.007, 0.007, -0.006, 0.006, mat="zinc", bevel=0.001)]
    q = c - Vector((0, 0, r_rod + 0.008))
    obs[1].data.transform(Matrix.Translation(q))
    obs.append(_bolt("b", q - side * 0.011, q + side * 0.009, 0.003))
    return obs


def _linkage():
    # --- drag link: drop arm -> RH swivel housing -----------------------------------
    a = Asm("ax_drag_link", "Drag link", G, out=(-1, 0, 0),
            info={"Connects": "Drop arm to right swivel housing arm",
                  "Ends": "Ball joints, adjustable"})
    e = Vector((P_DROP_BALL.x, P_DROP_BALL.y, P_DROP_BALL.z + 0.038))   # eye on the drop-arm pin
    r_ = P_DRAG_R
    dx, dy, dz = S.P_STEER_DAMPER
    ye = -0.352                                                         # damper eye station
    g0 = Vector((e.x, e.y + 0.100, 0.4625))                             # below the goose-neck, on the rod axis
    ax_d = (r_ - g0).normalized()
    end = [lib.ring("e", e - Vector((0, 0, 0.010)), e + Vector((0, 0, 0.010)), 0.0215, 0.0075,
                    seg=28, mat=BLK, bevel=0.0015),
           lib.tube("s", [e + Vector((0, 0.016, 0)), e + Vector((0, 0.046, -0.001)), g0 + ax_d * -0.022, g0 + ax_d * 0.036],
                    0.0135, seg=20, fillet=0.030, mat=BLK),
           lib.cyl("t", g0 + ax_d * 0.030, g0 + ax_d * 0.066, 0.0100, seg=16, mat=BLK)]
    # forged fork with two ears for the damper bolt (ANR2859)
    end.append(_bar("n", [(g0.x - 0.004, ye - 0.006, 0.4660), (dx + 0.022, ye - 0.012, dz - 0.004)], [0.024, 0.020], [0.020, 0.018],
                    mat=BLK, bevel=0.003))
    end.append(lib.box("y", dx - 0.0175, dx + 0.0245, ye - 0.030, ye - 0.0195, dz - 0.012, dz + 0.012, mat=BLK, bevel=0.003))
    for x_ in (-0.0175, 0.0120):
        end.append(lib.prism("ear", lib.fillet2d([(ye - 0.028, dz - 0.012), (ye + 0.013, dz - 0.012), (ye + 0.013, dz + 0.012),
                                                  (ye - 0.028, dz + 0.012)], 0.009), "YZ", dx + x_, dx + x_ + 0.0055, mat=BLK,
                             bevel=0.0012))
    lib.join("ax_drag_link_eye_end", end, asm=a)
    lib.cyl("ax_drag_link_tube", g0 + ax_d * 0.044, r_ - ax_d * 0.062, 0.0128, seg=24, mat=BLK, asm=a)
    cl = _rod_clamp("c1", g0 + ax_d * 0.058, ax_d, 0.0128)
    cl += _rod_clamp("c2", r_ - ax_d * 0.074, ax_d, 0.0128)
    lib.join("ax_drag_link_clamps", cl, asm=a)
    _ball_joint("ax_drag_link_end", r_, (0, 0, -1), -ax_d, a)

    # --- track rod behind the axle ------------------------------------------------------
    t = Asm("ax_track_rod", "Track rod", G, out=(1, 0, -0.3), info={
        "Connects": "Left and right swivel housing arms",
        "Location": "Behind front axle casing",
    })
    yt = Y_KP - 0.030
    lib.cyl("ax_track_rod_tube", (X_TRACK, -yt + 0.062, Z_TRACK), (X_TRACK, yt - 0.062, Z_TRACK),
            0.0128, seg=24, mat=BLK, asm=t)
    cl = []
    for s, sn in ((-1, "L"), (1, "R")):
        _ball_joint(f"ax_track_rod_end_{sn}", (X_TRACK, s * yt, Z_TRACK), (0, 0, -1), (0, -s, 0), t)
        cl += _rod_clamp("c", (X_TRACK, s * (yt - 0.074), Z_TRACK), (0, 1, 0), 0.0128)
    lib.join("ax_track_rod_clamps", cl, asm=t)

    # --- steering damper: fork on the drag link -> bracket under the right rail ------------------
    dm = Asm("ax_steering_damper", "Steering damper", G, out=(-1, 0, -0.4), info={
        "Type": "Hydraulic telescopic",
        "Mounting": "Parallel to drag link",
    })
    x, z, y0, yb = dx, dz, ye, dy
    X = Vector((1, 0, 0))
    lib.join("ax_steering_damper_body", [
        lib.lathe("b", [(0.0, 0.014), (0.0085, 0.014), (0.0085, 0.022), (0.017, 0.026), (0.021, 0.032), (0.021, 0.352),
                        (0.016, 0.358), (0.0, 0.358)], origin=(x, y0, z), axis=(0, 1, 0), seg=32, mat=BLK),
        lib.ring("e", (x - 0.0095, y0, z), (x + 0.0095, y0, z), 0.0155, 0.0090, seg=28, mat=BLK)], asm=dm)
    _bush("ax_steering_damper_eye_bush", (x, y0, z), X, 0.0090, 0.0195, dm, bore=0.0050)
    _bolt("ax_steering_damper_eye_bolt", (x - 0.0176, y0, z), (x + 0.0176, y0, z), 0.0048, asm=dm)
    lib.cyl("ax_steering_damper_rod", (x, y0 + 0.350, z), (x, yb + 0.040, z), 0.0060, seg=14,
            mat="steel_brushed", asm=dm)
    lib.lathe("ax_steering_damper_sleeve", [(0.0255, y0 + 0.325), (0.0255, yb - 0.038),
                                            (0.020, yb - 0.030), (0.007, yb - 0.030),
                                            (0.007, yb - 0.033), (0.019, yb - 0.033),
                                            (0.0235, yb - 0.040), (0.0235, y0 + 0.325)],
              origin=(x, 0, z), axis=(0, 1, 0), seg=32, closed=True, mat=BLK, asm=dm)
    bp = [(0.007, 0.0), (0.014, 0.0), (0.017, 0.004), (0.017, 0.011), (0.013, 0.015),
          (0.007, 0.015)]
    lib.join("ax_steering_damper_bushes", [
        lib.lathe("b1", bp, origin=(x, yb - 0.0002, z), axis=(0, -1, 0), seg=18, mat="rubber"),
        lib.lathe("b2", bp, origin=(x, yb + 0.0062, z), axis=(0, 1, 0), seg=18, mat="rubber")],
        asm=dm)
    lib.join("ax_steering_damper_fixings", [
        lib.cyl("w1", (x, yb - 0.0177, z), (x, yb - 0.0152, z), 0.018, seg=18, mat="zinc"),
        lib.cyl("w2", (x, yb + 0.0212, z), (x, yb + 0.0237, z), 0.018, seg=18, mat="zinc"),
        _hex("n", (x, yb + 0.0237, z), (x, yb + 0.0317, z), 0.010)], asm=dm)


def _breathers():
    """Axle breather tubes: thin looped plastic tube from the stub on the casing up to a clip on the left rail (p.230)."""
    yi = -(S.Y_RAIL - S.RAIL_W / 2)
    z = ZA + S.AXLE_TUBE_R + 0.016
    for nm, word, x0, xe, ze in (("front", "Front", S.X_FRONT_AXLE, -0.045, 0.640), ("rear", "Rear", S.X_REAR_AXLE, S.X_REAR_AXLE - 0.050, 0.672)):
        a = Asm(f"ax_breather_{nm}", f"{word} axle breather tube", G, out=(0, 0.4, 1), info={"Function": "Vents the axle casing"})
        sg = 1 if xe > x0 else -1
        lib.tube(f"ax_breather_{nm}_tube", [
            (x0, -0.160, z), (x0, -0.160, z + 0.040), (x0 + sg * 0.030, -0.200, z + 0.068), (x0 + sg * 0.012, -0.262, z + 0.040),
            (xe, -0.306, z + 0.060), (xe, yi + 0.0085, ze - 0.055), (xe, yi + 0.0085, ze), (xe + sg * 0.030, yi + 0.0085, ze + 0.012),
            (xe + sg * 0.040, yi + 0.0085, ze - 0.008)], 0.0036, seg=10, fillet=0.022, fillet_n=6, mat="plastic_black", asm=a)
        lib.join(f"ax_breather_{nm}_clip", [
            lib.ring("r", (xe, yi + 0.0085, ze - 0.030), (xe, yi + 0.0085, ze - 0.020), 0.0058, 0.0034, seg=16, mat="zinc"),
            lib.box("p", xe + 0.003, xe + 0.020, yi + 0.0004, yi + 0.0020, ze - 0.030, ze - 0.020, mat="zinc", bevel=0.0004),
            _hex("s", (xe + 0.0145, yi + 0.0020, ze - 0.025), (xe + 0.0145, yi + 0.0050, ze - 0.025), 0.0042)], asm=a)


# ==============================================================================
def build():
    _front_axle()
    _rear_axle()
    _springs_dampers()
    for s, sn in ((-1, "L"), (1, "R")):
        _radius_arm(sn, s)
        _trailing_arm(sn, s)
    _aframe()
    _panhard()
    _steering_box()
    _steering_shaft()
    _linkage()
    _breathers()
