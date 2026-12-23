"""Axles, leaf springs, dampers, brakes and steering linkage of the Land Cruiser FJ40
(1976-78: closed-knuckle front axle with Birfield joints, disc brakes and free-wheel hubs,
semi-floating rear axle with drums, semi-elliptic springs under the axles, manual
recirculating-ball steering with a centre arm).

Everything that exists once per side is modelled on the car's RIGHT (+Y) and mirrored.
Lateral stations are given as |Y|; angles around an axle are measured from +X (rearward)
toward +Z (up).
"""
import math
import bmesh
from mathutils import Vector, Matrix

from carkit import lib, mats
from carkit.lib import Asm
from . import spec as S

mats.PALETTE.setdefault("ax_friction", dict(color=(0.050, 0.044, 0.038), roughness=0.92,
                                            bump=(0.30, 500)))
mats.PALETTE.setdefault("ax_leaf", dict(color=(0.020, 0.020, 0.022), metallic=0.5, roughness=0.50,
                                        bump=(0.12, 160)))
mats.PALETTE.setdefault("ax_dial", dict(color=(0.55, 0.05, 0.04), roughness=0.40, coat=0.4))

G = "axles"
BLK = "paint_chassis"
ZA = S.Z_AXLE
YS = S.Y_SPRING
SW = S.SPRING_W
Z_SEAT = S.Z_SPRING_SEAT           # top of the spring pack = underside of the perch on the axle

# front wheel end, lateral stations (|Y|) --------------------------------------------
K = 0.560             # king-pin axis = centre of the ball end and of the Birfield joint
R_BALL = 0.060        # ball end of the housing
Y_KFACE = 0.628       # outer face of the knuckle (dust shield and spindle bolt on here)
Y_DISC = 0.686        # brake disc centre plane
TH_CAL = 5.0          # caliper position around the axle: straight behind it
CAL_RO = 0.165        # caliper outer radius (must turn inside the 15 in rim)

# leaf springs ---------------------------------------------------------------------------
N_LEAF = 7
T_LEAF = 0.0064
Z_PLATE = Z_SEAT - N_LEAF * T_LEAF   # underside of the pack = top of the U-bolt plate
R_EYE = 0.0165                       # spring eye / bush outer radius
R_PIN = 0.0085                       # shackle pins and eye bolts
SHACKLE_L = 0.075
SHACKLE_LEAN = math.radians(12.0)

SD = {-1: "left", 1: "right"}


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


def _arc(R, h0, h1, n, hc=0.0, sg=1.0):
    """(radius, height) points on a sphere of radius R centred at height hc."""
    out = []
    for k in range(n + 1):
        h = h0 + (h1 - h0) * k / n
        out.append((math.sqrt(max(R * R - h * h, 0.0)), sg * (hc + h)))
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


def _weld(ob):
    """Weld the coincident vertices a boolean can leave behind: zero-length edges and open seams
    make the bevel modifier throw vertices to infinity."""
    bm = bmesh.new()
    bm.from_mesh(ob.data)
    bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=2e-5)
    bmesh.ops.dissolve_degenerate(bm, edges=bm.edges, dist=1e-6)
    bm.to_mesh(ob.data)
    bm.free()
    return ob


def _cut(ob, cutters):
    lib.boolean_cut(ob, cutters)
    return _weld(ob)


def _union(name, obs, asm=None):
    """Fuse overlapping solids into ONE closed solid, so that holes can be cut into it."""
    base = lib.join(name, obs[:1], asm=asm)
    lib.boolean_cut(base, obs[1:], op="UNION")
    return _weld(base)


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


def _half_bush(name, c, axis, asm, r=R_EYE, bore=R_PIN, depth=0.033, flange=0.003):
    """Flanged rubber half bush pushed into an eye from the face at c, along -axis."""
    a = Vector(axis).normalized()
    return lib.lathe(name, [(bore, 0.0), (r + 0.0045, 0.0), (r + 0.0045, flange), (r, flange),
                            (r, flange + depth), (bore, flange + depth)],
                     origin=Vector(c) + a * flange, axis=-a, seg=24, closed=True, mat="rubber",
                     asm=asm)


def _bearing(name, origin, axis, h0, h1, r_in, r_out, asm=None, mat="steel"):
    """Taper-roller bearing as a ring with recessed cage faces."""
    g = (h1 - h0) * 0.22
    a = r_in + (r_out - r_in) * 0.30
    b = r_in + (r_out - r_in) * 0.70
    prof = [(r_in, h0), (a, h0), (a, h0 + g), (b, h0 + g), (b, h0), (r_out, h0),
            (r_out, h1), (b, h1), (b, h1 - g), (a, h1 - g), (a, h1), (r_in, h1)]
    return lib.lathe(name, prof, origin=origin, axis=axis, seg=32, closed=True, mat=mat,
                     asm=asm, bevel=0.0008, bevel_seg=1)


def _splined(name, p0, p1, r, n=20, depth=0.0012, bore=0.0, **kw):
    """Splined shaft end; bore > 0 makes a splined ring."""
    p0, p1 = Vector(p0), Vector(p1)
    M = lib._axis_matrix(p0, p1 - p0)
    L = (p1 - p0).length

    def sec(z, inner):
        return [M @ Vector(((bore if inner else r - (k % 2) * depth) * math.cos(math.pi * k / n),
                            (bore if inner else r - (k % 2) * depth) * math.sin(math.pi * k / n), z))
                for k in range(2 * n)]
    kw.setdefault("smooth", 20)
    if bore <= 0:
        return lib.loft(name, [sec(0.0, False), sec(L, False)], **kw)
    bm = bmesh.new()
    V = [[bm.verts.new(q) for q in ring] for ring in (sec(0.0, True), sec(0.0, False),
                                                      sec(L, False), sec(L, True))]
    for i in range(4):
        A, B = V[i], V[(i + 1) % 4]
        for j in range(2 * n):
            j2 = (j + 1) % (2 * n)
            bm.faces.new((A[j], A[j2], B[j2], B[j]))
    return lib.obj_from_bm(name, bm, **kw)


def _bevel_gear(name, apex, axis, pitch, d_in, d_out, teeth, back=0.008, bore=0.0,
                spiral=0.0, ns=4, **kw):
    """Bevel gear: pitch-cone apex at `apex`, teeth between cone distances d_in..d_out,
    body extending `back` behind the heel. bore > 0 leaves a hole through the gear."""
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


def _ball_joint(pfx, c, pin, rod, asm, shank=0.060, body_mat=BLK):
    """Tie-rod end. c = ball centre (on the rod axis), pin = direction of the taper pin,
    rod = direction of the threaded shank. The mating eye sits 0.028-0.048 along pin."""
    c, pin = Vector(c), Vector(pin).normalized()
    rod = Vector(rod).normalized()
    b = lib.lathe(pfx + "_b", [(0.0, -0.019), (0.012, -0.019), (0.020, -0.012), (0.022, 0.0),
                               (0.021, 0.009), (0.015, 0.013), (0.0, 0.013)],
                  origin=c, axis=pin, seg=24, mat=body_mat)
    s = lib.lathe(pfx + "_s", [(0.013, 0.012), (0.013, 0.032), (0.0105, 0.036),
                               (0.0105, 0.014 + shank)], origin=c, axis=rod, seg=16,
                  mat=body_mat)
    lib.join(pfx + "_body", [b, s], asm=asm)
    lib.lathe(pfx + "_boot", [(0.015, 0.010), (0.019, 0.015), (0.019, 0.021),
                              (0.013, 0.0275), (0.008, 0.0275)],
              origin=c, axis=pin, seg=24, mat="rubber", asm=asm)
    p = lib.lathe(pfx + "_p", [(0.0085, 0.018), (0.0070, 0.048), (0.0058, 0.049),
                               (0.0058, 0.064)], origin=c, axis=pin, seg=16, mat="zinc")
    nt = _hex(pfx + "_n", c + pin * 0.049, c + pin * 0.060, 0.0115)
    lib.join(pfx + "_pin", [p, nt], asm=asm)


def _ujoint(pfx, c, da, db, asm, mat="steel_dark"):
    """Hooke joint centred at c; da / db = directions toward the two shafts."""
    c = Vector(c)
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
    M = lib._axis_matrix(c, Vector(da).normalized())
    cr = lib.join(pfx + "_cross", [
        lib.cyl("a", (-0.0135, 0, 0), (0.0135, 0, 0), 0.0065, seg=14, mat="steel"),
        lib.cyl("b", (0, -0.0135, 0), (0, 0.0135, 0), 0.0065, seg=14, mat="steel"),
        lib.box("c", -0.007, 0.007, -0.007, 0.007, -0.007, 0.007, mat="steel", bevel=0.002)],
        asm=asm)
    _place(cr, M)


def _dome(ta, rb, tb):
    """Sphere through the apex (0, ta) and the rim (rb, tb): returns (centre, radius)."""
    xc = (ta * ta - rb * rb - tb * tb) / (2 * (ta - tb))
    return xc, xc - ta


# ==============================================================================
# axle housing + third member (shared by front and rear)
# ==============================================================================
def _housing(tag, C, n, asm, front):
    """Banjo housing: bowl lathed about the pinion axis n, two tubes, spring perches."""
    R = S.DIFF_R
    rt = S.AXLE_TUBE_R
    x0, z0 = C.x, C.z
    Rb = R - 0.003                                  # the seam of the two pressings stands proud
    zb = -0.040 if front else -0.052                # back face: dome weld / cover joint
    ring_out = [(0.134, zb), (0.134, zb + 0.006), (0.143, zb + 0.010), (Rb, -0.018), (Rb, 0.050),
                (R, 0.050), (R, 0.052), (0.118, 0.052)]
    if front:
        # welded dome on the side away from the pinion
        xc, Rs = _dome(-0.130, 0.128, -0.040)
        Ri = Rs - 0.005
        prof = [(rho, xc - math.sqrt(Rs * Rs - rho * rho))
                for rho in (0.0, 0.03, 0.06, 0.09, 0.11, 0.122, 0.128)]
        prof += ring_out
        prof += [(rho, xc - math.sqrt(Ri * Ri - rho * rho)) for rho in (0.118, 0.09, 0.06, 0.03, 0.0)]
    else:
        # open at the back: the inspection cover bolts on
        prof = [(0.110, zb)] + ring_out + [(0.118, zb + 0.010), (0.110, zb + 0.006)]
    banjo = lib.lathe("banjo", prof, origin=C, axis=n, seg=72, closed=True, mat=BLK, bevel=0.002)
    # the axle shafts leave the bowl through the tubes
    _cut(banjo, [lib.cyl("c", (x0, C.y - 0.2, z0), (x0, C.y + 0.2, z0), 0.031, seg=32)])
    obs = [banjo]
    obs.append(lib.lathe("seam", [(Rb - 0.002, -0.003), (R, -0.003), (R, 0.003),
                                  (Rb - 0.002, 0.003)], origin=C + n * 0.016, axis=n, seg=72,
                         closed=True, mat=BLK))
    for sg in (-1, 1):
        root = C.y + sg * 0.118
        prof = [(0.052, root), (0.050, C.y + sg * 0.135), (0.044, C.y + sg * 0.165),
                (rt, C.y + sg * 0.180)]
        if front:
            # ball end: the closed knuckle swivels on it
            prof += [(rt, sg * 0.503), (0.0418, sg * (K - 0.043))]
            prof += _arc(R_BALL, -0.043, 0.034, 14, K, sg)
            prof += _arc(R_BALL - 0.008, 0.034, -0.040, 12, K, sg)
            prof += [(0.031, sg * (K - 0.048))]
        else:
            # bearing housing and the flange the brake backing plate bolts to
            prof += [(rt, sg * 0.606), (0.048, sg * 0.614), (0.048, sg * 0.640),
                     (0.062, sg * 0.640), (0.062, sg * 0.652), (0.0362, sg * 0.652),
                     (0.0362, sg * 0.612), (0.031, sg * 0.608)]
        prof += [(0.031, root)]
        tube = _ly("tube", prof, x0, z0, seg=56, closed=True, mat=BLK)
        if front:
            # seats of the king-pin bearings in the top and bottom of the ball
            cut = [lib.cyl("c", (x0, sg * K, z0 + sz * 0.040), (x0, sg * K, z0 + sz * 0.075),
                           0.0215, seg=28) for sz in (-1, 1)]
            _cut(tube, cut)
        obs.append(tube)
        # spring perch under the tube (hole for the head of the centre bolt), bump pad on top
        ys = sg * YS
        obs.append(lib.prism("perch", lib.rect2d(x0 - 0.046, x0 + 0.046, ys - SW / 2, ys + SW / 2,
                                                 r=0.004),
                             "XY", Z_SEAT, Z_SEAT + 0.026, mat=BLK,
                             holes=[lib.circle2d(x0, ys, 0.0105, 16)]))
        obs.append(lib.box("pad", x0 - 0.030, x0 + 0.030, ys - 0.029, ys + 0.029, z0 + 0.034,
                           z0 + 0.046, mat=BLK, bevel=0.003))
    cas = lib.join(f"ax_{tag}_axle_housing", obs, asm=asm)
    if front:
        lib.set_mat_faces(cas, "steel_brushed", lambda c: abs(c.y) > K - 0.041 and abs(
            (Vector((c.x, abs(c.y), c.z)) - Vector((x0, K, z0))).length - R_BALL) < 0.0025)
    else:
        xc, Rs = _dome(zb - 0.082, 0.116, zb - 0.005)
        Ri = Rs - 0.004
        prof = [(rho, xc - math.sqrt(Rs * Rs - rho * rho)) for rho in (0.0, 0.03, 0.06, 0.085, 0.10, 0.110, 0.116)]
        prof += [(0.132, zb - 0.005), (0.132, zb), (0.110, zb)]
        prof += [(rho, xc - math.sqrt(Ri * Ri - rho * rho)) for rho in (0.110, 0.085, 0.06, 0.03, 0.0)]
        lib.lathe(f"ax_{tag}_axle_cover", prof, origin=C, axis=n, seg=64, closed=True, mat=BLK,
                  bevel=0.0015, asm=asm)
        lib.bolt_circle(f"ax_{tag}_axle_cover_bolts", C + n * (zb - 0.005), -n, 0.124, 10, 0.006, 0.005,
                        mat="zinc", asm=asm, phase=0.31)
    # filler / level plug on the dome, drain plug underneath
    rho_f = 0.055
    tf = xc - math.sqrt(Rs * Rs - rho_f * rho_f)
    side = Vector((0, 0.55, -0.835)) * rho_f
    pf = C + n * tf + side
    _hex(f"ax_{tag}_filler_plug", pf + n * 0.002, pf - n * 0.008, 0.011, asm=asm)
    _hex(f"ax_{tag}_drain_plug", C + Vector((0, 0, -R + 0.002)) + n * 0.020,
         C + Vector((0, 0, -R - 0.007)) + n * 0.020, 0.011, asm=asm)
    # breather on top of the long (left) tube
    lib.lathe(f"ax_{tag}_breather", [(0.007, 0.0), (0.007, 0.010), (0.0045, 0.012),
                                     (0.0045, 0.020), (0.008, 0.021), (0.008, 0.028),
                                     (0.0, 0.029)],
              origin=(x0, -0.140, z0 + rt - 0.002), axis=(0, 0, 1), seg=14, mat="brass", asm=asm)
    return cas


def _diff(tag, word, C, P, axle, sy):
    """Third member: carrier with pinion, ring gear and differential. sy = side of the ring
    gear (+1 = car's right). The same unit is turned round between front and rear axle."""
    n = (P - C).normalized()
    L = (P - C).length
    sx = 1.0 if n.x > 0 else -1.0
    Mn = lib._axis_matrix(C, n)
    e = Vector((0, sy, 0))
    d = Asm(f"ax_{tag}_diff", f"{word} differential", G, parent=axle, out=tuple(n), info={
        "Final Drive Ratio": "4.11:1 (37 / 9 teeth)",
        "Ring Gear": "9.5 in",
        "Type": "Removable carrier (third member)",
    })
    R = S.DIFF_R
    # --- carrier ---------------------------------------------------------------
    prof = [(0.110, 0.052), (R, 0.052), (R, 0.064), (0.122, 0.064), (0.114, 0.076),
            (0.072, 0.182), (0.058, 0.216), (0.054, 0.226), (0.054, 0.262), (0.044, 0.262),
            (0.044, 0.270), (0.031, 0.270), (0.031, 0.240), (0.0365, 0.238), (0.0365, 0.206),
            (0.048, 0.190), (0.092, 0.090), (0.104, 0.070)]
    obs = [lib.lathe("b", prof, origin=C, axis=n, seg=64, closed=True, mat=BLK, bevel=0.002)]
    for k in range(6):                                   # stiffening ribs on the nose
        a = math.radians(30 + 60 * k)
        ca, sa = math.cos(a), math.sin(a)
        t = Vector((-sa, ca, 0)) * 0.005
        loop = [Vector((r * ca, r * sa, x)) for r, x in
                ((0.124, 0.064), (0.118, 0.078), (0.066, 0.226), (0.052, 0.226), (0.052, 0.196),
                 (0.108, 0.070))]
        obs.append(lib.loft("r", [[Mn @ (q - t) for q in loop], [Mn @ (q + t) for q in loop]],
                            mat=BLK, bevel=0.0015))
    obs.append(lib.ring("w", C + n * 0.112, C + n * 0.142, 0.070, 0.0432, mat=BLK))
    for h0, h1 in ((0.069, 0.093), (-0.089, -0.065)):    # side-bearing saddles + caps
        y0, y1 = C.y + sy * h0, C.y + sy * h1
        obs.append(lib.ring("cap", (C.x, y0, C.z), (C.x, y1, C.z), 0.060, 0.0465, mat=BLK))
        for sz in (-1, 1):
            obs.append(lib.box("leg", C.x, C.x + sx * 0.078, y0, y1, C.z + sz * 0.0465,
                               C.z + sz * 0.060, mat=BLK, bevel=0.002))
    lib.join(f"ax_{tag}_diff_carrier", obs, asm=d)
    lib.bolt_circle(f"ax_{tag}_diff_nuts", C + n * 0.064, n, 0.136, 10, 0.0075, 0.007,
                    mat="zinc", asm=d, phase=0.314)

    # --- pinion ------------------------------------------------------------
    pn = Asm(f"ax_{tag}_pinion", "Drive pinion", G, parent=d, out=tuple(n),
             info={"Teeth": "9", "Bearings": "Two taper roller bearings"})
    gear = _bevel_gear("g", C, n, 13.7, 0.080, 0.108, 9, back=0.004, spiral=0.60)
    shaft = lib.lathe("s", [(0.022, 0.106), (0.022, 0.142), (0.018, 0.146), (0.018, 0.206),
                            (0.0185, 0.208), (0.0185, 0.236), (0.015, 0.239), (0.015, 0.322),
                            (0.0, 0.322)], origin=C, axis=n, seg=24, mat="steel")
    lib.join(f"ax_{tag}_pinion_gear", [gear, shaft], asm=pn)
    _bearing(f"ax_{tag}_pinion_bearing_head", C, n, 0.114, 0.140, 0.022, 0.043, asm=pn)
    _bearing(f"ax_{tag}_pinion_bearing_tail", C, n, 0.210, 0.234, 0.0185, 0.0362, asm=pn)
    lib.ring(f"ax_{tag}_pinion_oil_seal", C + n * 0.258, C + n * 0.268, 0.0308, 0.0272, seg=32,
             mat="rubber", asm=pn)
    hub = lib.lathe("h", [(0.0152, 0.244), (0.027, 0.244), (0.027, 0.300), (0.040, 0.310),
                          (0.040, L - 0.012), (0.0152, L - 0.012)], origin=C, axis=n, seg=32,
                    mat="steel_dark")
    fl = lib.prism("f", lib.rect2d(-0.045, 0.045, -0.045, 0.045, r=0.017), "XY", L - 0.012, L,
                   mat="steel_dark",
                   holes=[lib.circle2d(sa * 0.031, sb * 0.031, 0.0052, 12)
                          for sa in (-1, 1) for sb in (-1, 1)])
    _place(fl, Mn)
    shield = lib.lathe("m", [(0.027, 0.276), (0.050, 0.276), (0.050, 0.284), (0.048, 0.284),
                             (0.048, 0.278), (0.027, 0.278)], origin=C, axis=n, seg=32,
                       closed=True, mat="steel_dark")
    lib.join(f"ax_{tag}_pinion_flange", [hub, fl, shield], asm=pn)

    # --- ring gear + differential ------------------------------------------
    dc = Asm(f"ax_{tag}_diffcase", "Differential and ring gear", G, parent=d,
             out=tuple(-n), info={"Ring Gear Teeth": "37",
                                  "Pinion Gears": "2, on a cross shaft"})
    _bevel_gear(f"ax_{tag}_ring_gear", C, e, 76.3, 0.080, 0.108, 37, back=0.016,
                bore=0.066, spiral=-0.16 * sy, asm=dc)
    hb = 0.0481                                          # back face of the ring gear
    case = lib.lathe(f"ax_{tag}_diffcase_body", [
        (0.026, 0.100), (0.026, 0.066), (0.034, 0.064), (0.080, hb + 0.010), (0.080, hb),
        (0.060, hb), (0.060, -0.046), (0.034, -0.062), (0.026, -0.062), (0.026, -0.100),
        (0.019, -0.100), (0.019, -0.054), (0.053, -0.041), (0.053, 0.044), (0.019, 0.056),
        (0.019, 0.100)], origin=C, axis=e, seg=48, closed=True, mat="cast_iron", asm=dc)
    cut = lib.box("cut", C.x - 0.1, C.x + 0.1, C.y - 0.036, C.y + 0.036, C.z - 0.034,
                  C.z + 0.034, bevel=0.0)
    _cut(case, [cut])
    lib.bolt_circle(f"ax_{tag}_ring_gear_bolts", C + e * (hb + 0.010), e, 0.072, 10, 0.006, 0.006,
                    mat="steel_dark", asm=dc)
    for sg in (-1, 1):
        gr = _bevel_gear("g", C, e * sg, 55.5, 0.028, 0.047, 16, back=0.006, bore=0.0152)
        hb = lib.ring("h", C + e * sg * 0.031, C + e * sg * 0.052, 0.0185, 0.0152, seg=24,
                      mat="steel")
        lib.join(f"ax_{tag}_side_gear_{'ab'[(sg + 1) // 2]}", [gr, hb], asm=dc)
        _bevel_gear(f"ax_{tag}_pinion_gear_{'ab'[(sg + 1) // 2]}", C, Vector((0, 0, sg)), 34.5,
                    0.028, 0.047, 11, back=0.008, asm=dc)
    lib.cyl(f"ax_{tag}_cross_shaft", C - Vector((0, 0, 0.0595)), C + Vector((0, 0, 0.0595)),
            0.008, seg=16, mat="steel_brushed", asm=dc, edge=0.001)
    _bearing(f"ax_{tag}_diff_bearing_a", C, e, 0.070, 0.092, 0.026, 0.046, asm=dc)
    _bearing(f"ax_{tag}_diff_bearing_b", C, e, -0.088, -0.066, 0.026, 0.046, asm=dc)
    return d


# ==============================================================================
# front wheel end (built on +Y, x0 = 0)
# ==============================================================================
def _caliper(tag, s, parent):
    x0 = S.X_FRONT_AXLE
    th = TH_CAL
    cal = Asm(f"ax_caliper_{tag}", f"Front brake caliper, {SD[s]}", G, parent=parent,
              out=(0.8, 0.25 * s, 0.15), info={"Type": "Fixed caliper", "Pistons": "4"})
    p = f"ax_{tag}"
    yd = Y_DISC
    gi, hw, span, lug_a = 0.020, 0.050, 32, 27
    pist, pr, rp = (-13, 13), 0.019, 0.122
    CI = "paint_grey"
    obs = []
    for sg in (-1, 1):
        ya, yb = yd + sg * gi, yd + sg * hw
        obs.append(_sector("h", [(0.099, ya), (CAL_RO, ya), (CAL_RO, yb - sg * 0.007),
                                 (CAL_RO - 0.008, yb), (0.099, yb)], th - span, th + span, x0,
                           seg=14, mat=CI, bevel=0.003))
        for da in pist:
            c = _pol(x0, rp, th + da)
            obs.append(lib.cyl("p", (c.x, yb - sg * 0.006, c.z), (c.x, yb + sg * 0.003, c.z),
                               pr + 0.0055, seg=28, edge=0.002, mat=CI))
    for a0, a1 in ((th - span, th - span + 12), (th + span - 12, th + span)):
        obs.append(_sector("br", [(0.147, yd - gi - 0.002), (CAL_RO, yd - gi - 0.002),
                                  (CAL_RO, yd + gi + 0.002), (0.147, yd + gi + 0.002)],
                           a0, a1, x0, seg=4, mat=CI, bevel=0.003))
    for da in (-lug_a, lug_a):
        c = _pol(x0, 0.092, th + da)
        obs.append(lib.cyl("l", (c.x, Y_KFACE, c.z), (c.x, yd - gi, c.z), 0.016, seg=20, mat=CI))
    body = _union(p + "_caliper_body", obs, asm=cal)
    cuts = []                                  # piston bores, pad-pin and fixing-bolt holes
    for sg in (-1, 1):
        for da in pist:
            c = _pol(x0, rp, th + da)
            cuts.append(lib.cyl("c", (c.x, yd + sg * (gi - 0.002), c.z),
                                (c.x, yd + sg * (hw - 0.006), c.z), pr + 0.0006, seg=28))
    for da in (-9, 9):
        c = _pol(x0, 0.155, th + da)
        cuts.append(lib.cyl("c", (c.x, yd - hw - 0.01, c.z), (c.x, yd + hw + 0.01, c.z), 0.0032,
                            seg=10))
    for da in (-lug_a, lug_a):
        c = _pol(x0, 0.092, th + da)
        cuts.append(lib.cyl("c", (c.x, Y_KFACE - 0.002, c.z), (c.x, Y_KFACE + 0.014, c.z), 0.0062,
                            seg=12))
    _cut(body, cuts)
    k = 0
    for sg in (-1, 1):
        for da in pist:
            c = _pol(x0, rp, th + da)
            k += 1
            lib.lathe(f"{p}_caliper_piston_{k}", [
                (0.0, 0.0), (pr - 0.004, 0.0), (pr - 0.004, 0.003), (pr, 0.003),
                (pr, hw - gi - 0.008), (0.0, hw - gi - 0.008)],
                origin=(c.x, yd + sg * (gi + 0.0004), c.z), axis=(0, sg, 0), seg=28,
                mat="steel_brushed", asm=cal)
        nm = "inner" if sg < 0 else "outer"
        y_f, y_b, y_p = yd + sg * 0.0102, yd + sg * (gi - 0.0045), yd + sg * (gi - 0.0005)
        fr = _sector("f", [(0.102, y_f), (0.141, y_f), (0.141, y_b), (0.102, y_b)], th - 15,
                     th + 15, x0, seg=8, mat="ax_friction", bevel=0.001)
        bk = _sector("b", [(0.100, y_b), (0.145, y_b), (0.145, y_p), (0.100, y_p)],
                     th - 16.5, th + 16.5, x0, seg=8, mat="steel_dark", bevel=0.0)
        lib.join(f"{p}_brake_pad_{nm}", [fr, bk], asm=cal)
    pins = []
    for da in (-9, 9):
        c = _pol(x0, 0.155, th + da)
        pins.append(lib.cyl("pin", (c.x, yd - hw + 0.004, c.z), (c.x, yd + hw - 0.004, c.z),
                            0.0028, seg=10, mat="steel"))
    lib.join(p + "_pad_pins", pins, asm=cal)
    bl = []
    for da in (-lug_a, lug_a):
        c = _pol(x0, 0.092, th + da)
        bl.append(_bolt("b", (c.x, Y_KFACE - 0.016, c.z), (c.x, Y_KFACE + 0.012, c.z), 0.006,
                        nut=False))
    lib.join(p + "_caliper_bolts", bl, asm=cal)
    c0 = _pol(x0, 0.152, th + span - 7, y=yd - hw)
    lib.lathe(p + "_bleed_nipple", [(0.0055, 0.0), (0.0055, 0.006), (0.003, 0.008),
                                    (0.003, 0.014), (0.0, 0.014)], origin=c0, axis=(0, -1, 0),
              seg=6, mat="zinc", asm=cal, smooth=None)
    # inlet union on the back of the inner half + rigid pipe to the hose union on the knuckle
    ci = _pol(x0, 0.146, th, y=yd - hw)
    un = [_hex("u", ci, ci + Vector((0, -0.010, 0)), 0.0065, mat="brass"),
          lib.tube("t", [ci + Vector((0, -0.008, 0)), ci + Vector((0, -0.020, 0)),
                         (0.128, 0.616, 0.438), (0.078, 0.622, 0.459), (0.060, 0.622, 0.450),
                         (0.060, 0.609, 0.450)], 0.0024, seg=8, fillet=0.008, mat="steel")]
    lib.join(p + "_caliper_pipe", un, asm=cal)
    return cal


def _front_corner(tag, s, axle):
    """Closed knuckle, spindle, Birfield shaft, hub, disc, caliper and free-wheel hub."""
    x0 = S.X_FRONT_AXLE
    p = f"ax_{tag}"
    side = SD[s]
    asms = []
    # --- steering knuckle ------------------------------------------------------------
    kn = Asm(f"ax_knuckle_{tag}", f"Steering knuckle, {side}", G, parent=axle, out=(0, s, 0),
             info={"Type": "Closed knuckle on the ball end of the housing",
                   "Pivot": "Upper and lower taper roller bearings"})
    asms.append(kn)
    prof = _arc(0.076, -0.036, 0.048, 16, K)
    prof += [(0.062, K + 0.050), (0.062, Y_KFACE), (0.046, Y_KFACE), (0.046, K + 0.050)]
    prof += _arc(0.066, 0.046, -0.036, 14, K)
    obs = [_ly("h", prof, x0, ZA, seg=64, closed=True, mat=BLK, bevel=0.0015)]
    for sz in (-1, 1):                                   # pads for the king-pin caps
        za, zb_ = sorted((ZA + sz * 0.064, ZA + sz * 0.086))
        obs.append(lib.prism("boss", lib.rect2d(x0 - 0.034, x0 + 0.034, K - 0.034, K + 0.034,
                                                r=0.010), "XY", za, zb_, mat=BLK, bevel=0.0))
    body = _union("k", obs)
    _cut(body, [lib.cyl("c", (x0, K, ZA + sz * 0.058), (x0, K, ZA + sz * 0.090),
                                   0.0128, seg=20) for sz in (-1, 1)])
    obs = [body]
    for sa in (-1, 1):                                   # studs of the knuckle arm
        for sb in (-1, 1):
            obs.append(lib.cyl("st", (x0 + sa * 0.024, K + sb * 0.024, ZA + 0.084),
                               (x0 + sa * 0.024, K + sb * 0.024, ZA + 0.1175), 0.005, seg=10,
                               mat="zinc"))
    # caliper ears (behind the axle)
    pts = lib.circle2d(x0, ZA, 0.062, 40)
    holes = []
    for da in (-27, 27):
        c = _pol(x0, 0.092, TH_CAL + da)
        pts += lib.circle2d(c.x, c.z, 0.017, 16)
        holes.append(lib.circle2d(c.x, c.z, 0.0062, 12))
    holes.append(lib.circle2d(x0, ZA, 0.046, 32))
    obs.append(lib.prism("ear", _hull(pts), "XZ", Y_KFACE - 0.016, Y_KFACE, mat=BLK,
                         holes=holes))
    lib.join(p + "_knuckle", obs, asm=kn)
    # knuckle (steering) arm = upper bearing cap, on four studs with cone washers
    zc = ZA + 0.095
    eye_t = Vector((x0 - 0.150, 0.500, zc))              # tie-rod eye
    eye_r = Vector((x0 - 0.215, 0.470, zc))              # relay-rod eye (right arm only)
    arm = [lib.prism("cap", lib.rect2d(x0 - 0.034, x0 + 0.034, K - 0.034, K + 0.034, r=0.010),
                     "XY", ZA + 0.086, ZA + 0.105, mat=BLK,
                     holes=[lib.circle2d(x0 + sa * 0.024, K + sb * 0.024, 0.0056, 10)
                            for sa in (-1, 1) for sb in (-1, 1)]),
           lib.cyl("pin", (x0, K, ZA + 0.046), (x0, K, ZA + 0.087), 0.0125, seg=20, mat=BLK)]
    v = (eye_t - Vector((x0 - 0.060, K - 0.012, zc))).normalized()
    arm.append(_bar("a", [(x0 - 0.031, K, zc), (x0 - 0.060, K - 0.012, zc), eye_t - v * 0.012],
                    [0.050, 0.032], 0.020, mat=BLK))
    arm.append(lib.ring("et", eye_t - Vector((0, 0, 0.010)), eye_t + Vector((0, 0, 0.010)),
                        0.020, 0.0075, seg=24, mat=BLK))
    if s > 0:
        v = (eye_r - eye_t).normalized()
        arm.append(_bar("a2", [eye_t + v * 0.012, eye_r - v * 0.012], 0.030, 0.020, mat=BLK))
        arm.append(lib.ring("er", eye_r - Vector((0, 0, 0.010)), eye_r + Vector((0, 0, 0.010)),
                            0.020, 0.0075, seg=24, mat=BLK))
    lib.join(p + "_knuckle_arm", arm, asm=kn)
    lib.join(p + "_knuckle_arm_nuts", [
        ob for sa in (-1, 1) for sb in (-1, 1) for ob in (
            lib.cone("w", (x0 + sa * 0.024, K + sb * 0.024, ZA + 0.105),
                     (x0 + sa * 0.024, K + sb * 0.024, ZA + 0.108), 0.009, 0.007, seg=14,
                     mat="zinc"),
            _hex("n", (x0 + sa * 0.024, K + sb * 0.024, ZA + 0.108),
                 (x0 + sa * 0.024, K + sb * 0.024, ZA + 0.116), 0.0085))], asm=kn)
    cap = [lib.prism("cap", lib.rect2d(x0 - 0.034, x0 + 0.034, K - 0.034, K + 0.034, r=0.010),
                     "XY", ZA - 0.096, ZA - 0.086, mat=BLK),
           lib.cyl("pin", (x0, K, ZA - 0.087), (x0, K, ZA - 0.046), 0.0125, seg=20, mat=BLK)]
    cap += [_hex("b", (x0 + sa * 0.024, K + sb * 0.024, ZA - 0.103),
                 (x0 + sa * 0.024, K + sb * 0.024, ZA - 0.096), 0.0085)
            for sa in (-1, 1) for sb in (-1, 1)]
    lib.join(p + "_knuckle_lower_cap", cap, asm=kn)
    for sz, nm in ((1, "upper"), (-1, "lower")):
        _bearing(f"{p}_kingpin_bearing_{nm}", (x0, K, ZA), (0, 0, sz), 0.046, 0.060, 0.0125,
                 0.021, asm=kn)
    # wiper seal on the ball: felt and rubber ring under a steel retainer
    lib.ring(p + "_knuckle_wiper_seal", (x0, K - 0.040, ZA), (x0, K - 0.036, ZA), 0.0665, 0.0490,
             seg=64, mat="rubber", asm=kn)
    lib.ring(p + "_knuckle_seal_retainer", (x0, K - 0.043, ZA), (x0, K - 0.040, ZA), 0.0690,
             0.0500, seg=64, mat="zinc", asm=kn)
    lib.bolt_circle(p + "_knuckle_seal_bolts", (x0, K - 0.043, ZA), (0, -1, 0), 0.0605, 8, 0.0040,
                    0.004, mat="zinc", asm=kn, phase=0.39)
    c = _pol(x0, 0.0745, 138, y=K + 0.008)
    lib.cyl(p + "_knuckle_filler_plug", c, _pol(x0, 0.083, 138, y=K + 0.008), 0.0085, seg=4,
            mat="zinc", smooth=None, asm=kn)
    # brake hose union on a tab bolted under an arm stud
    PU = Vector((0.060, 0.600, 0.450))
    br = [_bar("s", [(x0 + 0.016, K + 0.020, ZA + 0.1062), (PU.x, PU.y, ZA + 0.1062)], 0.022,
               0.0025, mat="zinc", bevel=0.0),
          lib.prism("t", lib.rect2d(PU.x - 0.014, PU.x + 0.014, PU.z - 0.017, ZA + 0.1075, r=0.004),
                    "XZ", PU.y - 0.0015, PU.y + 0.0015, mat="zinc", bevel=0.0,
                    holes=[lib.circle2d(PU.x, PU.z, 0.0055, 12)])]
    lib.join(p + "_brake_hose_bracket", br, asm=kn)
    lib.join(p + "_brake_hose_union", [
        _hex("u", PU - Vector((0, 0.010, 0)), PU + Vector((0, 0.010, 0)), 0.0075, mat="brass"),
        _hex("n", PU + Vector((0, 0.0015, 0)), PU + Vector((0, 0.006, 0)), 0.010, mat="zinc")],
        asm=kn)

    # --- spindle with dust shield ---------------------------------------------------------
    spn = Asm(f"ax_spindle_{tag}", f"Spindle, {side}", G, parent=axle, out=(0, s, 0),
              info={"Function": "Carries the two hub bearings",
                    "Fixing": "Bolted to the knuckle"})
    asms.append(spn)
    yf = Y_KFACE + 0.002
    _ly(p + "_spindle", [
        (0.062, yf), (0.062, yf + 0.010), (0.036, yf + 0.010), (0.036, 0.652), (0.0275, 0.652),
        (0.0275, 0.690), (0.024, 0.692), (0.024, 0.757), (0.022, 0.758), (0.022, 0.772),
        (0.0165, 0.772), (0.0165, yf)], x0, ZA, seg=40, closed=True, mat="steel", asm=spn,
        bevel=0.001, bevel_seg=1)
    sh = [_ly("a", [(0.046, Y_KFACE), (0.074, Y_KFACE), (0.074, yf), (0.046, yf)], x0, ZA,
              seg=48, closed=True, mat=BLK),
          _sector("b", [(0.072, Y_KFACE), (0.082, Y_KFACE), (0.102, 0.658), (0.149, 0.660),
                        (0.152, 0.664), (0.152, 0.672), (0.150, 0.672), (0.150, 0.665),
                        (0.148, 0.662), (0.101, 0.660), (0.081, yf), (0.072, yf)],
                  TH_CAL + 38, TH_CAL - 38 + 360, x0, seg=44, mat=BLK, bevel=0.0)]
    lib.join(p + "_dust_shield", sh, asm=spn)
    lib.bolt_circle(p + "_spindle_bolts", (x0, yf + 0.010, ZA), (0, 1, 0), 0.052, 8, 0.0062,
                    0.005, mat="zinc", asm=spn, phase=0.39)
    lib.ring(p + "_spindle_bush", (x0, yf + 0.002, ZA), (x0, yf + 0.030, ZA), 0.0165, 0.0153,
             seg=24, mat="brass", asm=spn)

    # --- axle shaft with Birfield joint -----------------------------------------------------
    hs = Asm(f"ax_halfshaft_{tag}", f"Front axle shaft and Birfield joint, {side}", G,
             parent=axle, out=(0, s, 0),
             info={"Joint": "Birfield constant velocity, 6 balls",
                   "Runs In": "Grease inside the closed knuckle"})
    asms.append(hs)
    y_in = S.Y_DIFF * s + 0.020          # inner end in the diff side gear (+Y build space)
    sh = [lib.cyl("s", (x0, y_in + 0.03, ZA), (x0, K - 0.004, ZA), 0.0152, seg=24, mat="steel"),
          _splined("sp", (x0, y_in, ZA), (x0, y_in + 0.032, ZA), 0.0148, mat="steel")]
    lib.join(p + "_axle_shaft_inner", sh, asm=hs)
    bell = _ly("bell", [(0.0, 0.774), (0.0148, 0.774), (0.0148, K + 0.050), (0.028, K + 0.040),
                        (0.042, K + 0.022), (0.044, K), (0.042, K - 0.018), (0.039, K - 0.026),
                        (0.035, K - 0.026), (0.037, K - 0.010), (0.037, K + 0.006),
                        (0.026, K + 0.018), (0.0, K + 0.020)], x0, ZA, seg=40, mat="steel")
    spl = _splined("sp", (x0, 0.772, ZA), (x0, 0.7945, ZA), 0.0148, mat="steel")
    lib.join(p + "_birfield_outer", [bell, spl], asm=hs)
    _ly(p + "_birfield_inner_race", [(0.0158, K - 0.013)] + _arc(0.027, -0.013, 0.012, 8, K) +
        [(0.0158, K + 0.012)], x0, ZA, seg=32, closed=True, mat="steel_dark", asm=hs)
    _ly(p + "_birfield_cage", [(0.0295, K - 0.011), (0.033, K - 0.011), (0.0345, K),
                               (0.033, K + 0.011), (0.0295, K + 0.011), (0.031, K)], x0, ZA,
        seg=32, closed=True, mat="steel_brushed", asm=hs)
    bm = bmesh.new()
    for k in range(6):
        a = math.pi * k / 3
        bmesh.ops.create_uvsphere(bm, u_segments=14, v_segments=8, radius=0.0075,
                                  matrix=Matrix.Translation((x0 + 0.031 * math.cos(a), K,
                                                             ZA + 0.031 * math.sin(a))))
    lib.obj_from_bm(p + "_birfield_balls", bm, mat="chrome", asm=hs)

    # --- hub ------------------------------------------------------------------------------
    hub = Asm(f"ax_hub_{tag}", f"Front hub, {side}", G, parent=axle, out=(0, s, 0), info={
        "Bearings": "Two taper roller bearings",
        "Wheel Fixing": "6 studs on a 139.7 mm circle",
    })
    asms.append(hub)
    YH = S.Y_HUB_FACE
    _ly(p + "_hub", [
        (0.043, 0.648), (0.049, 0.652), (0.049, 0.700), (0.060, 0.722), (0.060, YH - 0.012),
        (0.092, YH - 0.012), (0.092, YH), (0.050, YH), (0.050, YH + 0.030), (0.0362, YH + 0.030),
        (0.0362, 0.734), (0.031, 0.734), (0.031, 0.677), (0.0392, 0.677), (0.0392, 0.653),
        (0.041, 0.653), (0.041, 0.648)], x0, ZA, seg=64, closed=True, mat=BLK, asm=hub,
        bevel=0.0015)
    lib.bolt_circle(p + "_wheel_studs", (x0, YH - 0.024, ZA), (0, 1, 0), S.STUD_PCD_R, 6, 0.006,
                    0.054, hexagon=False, mat="zinc", asm=hub, smooth=40)
    lib.bolt_circle(p + "_freewheel_studs", (x0, YH + 0.026, ZA), (0, 1, 0), 0.0445, 6, 0.004,
                    0.022, hexagon=False, mat="zinc", asm=hub, smooth=40, phase=math.pi / 6)
    _ly(p + "_hub_seal", [(0.036, 0.644), (0.0405, 0.644), (0.0405, 0.652), (0.036, 0.652)],
        x0, ZA, seg=32, closed=True, mat="rubber", asm=hub)
    _bearing(p + "_hub_bearing_inner", (x0, 0, ZA), (0, 1, 0), 0.654, 0.676, 0.0275, 0.039,
             asm=hub)
    _bearing(p + "_hub_bearing_outer", (x0, 0, ZA), (0, 1, 0), 0.735, 0.757, 0.024, 0.036,
             asm=hub)
    nuts = [lib.ring("n1", (x0, 0.758, ZA), (x0, 0.764, ZA), 0.031, 0.022, seg=6, mat="zinc",
                     smooth=None),
            lib.ring("w", (x0, 0.764, ZA), (x0, 0.766, ZA), 0.033, 0.022, seg=24, mat="zinc"),
            lib.ring("n2", (x0, 0.766, ZA), (x0, 0.772, ZA), 0.031, 0.022, seg=6, mat="zinc",
                     smooth=None)]
    lib.join(p + "_hub_lock_nuts", nuts, asm=hub)

    # brake disc, bolted to the back of the hub flange ---------------------------------------
    da = Asm(f"ax_disc_{tag}", f"Front brake disc, {side}", G, parent=hub, out=(0, -s, 0),
             info={"Type": "Ventilated cast iron disc", "Thickness": "20 mm"})
    asms.append(da)
    yd, ro = Y_DISC, 0.142
    yh0, yh1 = YH - 0.020, YH - 0.012                    # hat face behind the hub flange
    parts = [_ly("o", [(0.100, yd + 0.004), (ro, yd + 0.004), (ro, yd + 0.010),
                       (0.096, yd + 0.010), (0.096, yh1), (0.088, yh1), (0.088, yd + 0.004)],
                 x0, ZA, seg=72, closed=True, mat="steel_brushed", bevel=0.0008, bevel_seg=1),
             _ly("i", [(0.100, yd - 0.010), (ro, yd - 0.010), (ro, yd - 0.004),
                       (0.100, yd - 0.004)], x0, ZA, seg=72, closed=True, mat="steel_brushed")]
    hl = [lib.circle2d(x0, ZA, 0.062, 40)]
    for k in range(6):
        a = math.pi * k / 3
        hl.append(lib.circle2d(x0 + S.STUD_PCD_R * math.cos(a), ZA + S.STUD_PCD_R * math.sin(a),
                               0.0066, 12))
    parts.append(lib.prism("f", lib.circle2d(x0, ZA, 0.094, 72), "XZ", yh0, yh1,
                           mat="steel_brushed", holes=hl, bevel=0.0))
    bm = bmesh.new()
    nv = 36
    for k in range(nv):
        a = 2 * math.pi * k / nv
        res = bmesh.ops.create_cube(bm, size=1.0)
        M = (Matrix.Translation((x0, yd, ZA)) @ Matrix.Rotation(a, 4, "Y")
             @ Matrix.Rotation(0.35, 4, "Y") @ Matrix.Translation((0.120, 0, 0))
             @ Matrix.Diagonal((0.040, 0.0085, 0.004, 1)))
        bmesh.ops.transform(bm, matrix=M, verts=res["verts"])
    parts.append(lib.obj_from_bm("v", bm, mat="steel_brushed", smooth=None))
    disc = lib.join(p + "_brake_disc", parts, asm=da)
    lib.set_mat_faces(disc, "cast_iron",
                      lambda c: math.hypot(c.x - x0, c.z - ZA) < 0.0985 or abs(c.y - yd) < 0.0035)
    lib.bolt_circle(p + "_disc_bolts", (x0, yh0 - 0.006, ZA), (0, 1, 0), 0.080, 6, 0.006, 0.006,
                    mat="zinc", asm=da, phase=math.pi / 6)

    # --- caliper ---------------------------------------------------------------------------
    asms.append(_caliper(tag, s, axle))

    # --- free-wheel hub ------------------------------------------------------------------------
    fw = Asm(f"ax_freewheel_{tag}", f"Free-wheel hub, {side}", G, parent=axle, out=(0, s, 0),
             info={"Operation": "Manual, by the dial",
                   "Positions": "FREE and LOCK",
                   "Function": "Disconnects the wheel from the axle shaft"})
    asms.append(fw)
    y0 = YH + 0.030
    body = _ly("b", [(0.052, y0), (0.052, y0 + 0.008), (0.038, y0 + 0.008), (0.0375, y0 + 0.040),
                     (0.035, y0 + 0.044), (0.024, y0 + 0.044), (0.024, y0 + 0.036),
                     (0.033, y0 + 0.034), (0.033, y0)], x0, ZA, seg=48, closed=True,
               mat="alu_cast", bevel=0.001)
    lib.join(p + "_freewheel_body", [body], asm=fw)
    knob = [_ly("k", [(0.0, y0 + 0.030), (0.0235, y0 + 0.030), (0.0235, y0 + 0.046),
                      (0.021, y0 + 0.048), (0.0, y0 + 0.048)], x0, ZA, seg=32, mat="alu"),
            lib.box("g", x0 - 0.019, x0 + 0.019, y0 + 0.047, y0 + 0.053, ZA - 0.0055, ZA + 0.0055,
                    mat="alu", bevel=0.002),
            lib.box("m", x0 + 0.010, x0 + 0.018, y0 + 0.0525, y0 + 0.0535, ZA - 0.003, ZA + 0.003,
                    mat="ax_dial", bevel=0.0)]
    lib.join(p + "_freewheel_dial", knob, asm=fw)
    lib.bolt_circle(p + "_freewheel_nuts", (x0, y0 + 0.008, ZA), (0, 1, 0), 0.0445, 6, 0.0062,
                    0.006, mat="zinc", asm=fw, phase=math.pi / 6)
    _splined(p + "_freewheel_clutch", (x0, y0 + 0.002, ZA), (x0, y0 + 0.018, ZA), 0.0318, n=24,
             depth=0.0018, bore=0.0152, mat="steel_dark", asm=fw)
    lib.ring(p + "_freewheel_snap_ring", (x0, y0 + 0.0185, ZA), (x0, y0 + 0.020, ZA), 0.0195,
             0.0135, seg=20, mat="steel_dark", asm=fw)
    lib.spring(p + "_freewheel_spring", (x0, y0 + 0.021, ZA), 0.017, 0.0011, 0.008, turns=3,
               seg=6, per_turn=16, axis=(0, 1, 0), mat="steel", asm=fw)
    if s < 0:
        _mirror([o for a in asms for o in a.parts])


# ==============================================================================
# rear wheel end (built on +Y)
# ==============================================================================
A_CYL_T, A_CYL_B = 110.0, 290.0       # the two wheel cylinders: upper front, lower rear
R_CYL = 0.112


def _wheel_cylinder(name, x0, ang, flip, asm):
    """Single-piston wheel cylinder; its closed end carries the adjuster of the other shoe."""
    c = _pol(x0, R_CYL, ang, y=0.690)
    t = Vector((-math.sin(math.radians(ang)), 0, math.cos(math.radians(ang)))) * flip
    obs = [lib.cyl("b", c - t * 0.028, c + t * 0.028, 0.0155, seg=24, edge=0.002, mat="cast_iron"),
           lib.cyl("f", (c.x, 0.6555, c.z), (c.x, 0.690, c.z), 0.012, seg=16, mat="cast_iron"),
           lib.lathe("boot", [(0.0135, 0.028), (0.0135, 0.034), (0.009, 0.038), (0.005, 0.038),
                              (0.005, 0.046), (0.0, 0.046)], origin=c, axis=t, seg=20,
                     mat="rubber"),
           lib.cyl("star", c - t * 0.034, c - t * 0.029, 0.0165, seg=12, mat="zinc", smooth=None),
           lib.cyl("scr", c - t * 0.046, c - t * 0.028, 0.006, seg=12, mat="zinc")]
    return lib.join(name, obs, asm=asm)


def _rear_corner(tag, s, axle):
    x0 = S.X_REAR_AXLE
    p = f"ax_{tag}"
    side = SD[s]
    YH = S.Y_HUB_FACE
    # --- axle shaft: its flange is the hub -----------------------------------------------
    hs = Asm(f"ax_halfshaft_{tag}", f"Rear axle shaft, {side}", G, parent=axle, out=(0, s, 0),
             info={"Type": "Semi-floating",
                   "Wheel Fixing": "6 studs in the shaft flange"})
    y_in = S.Y_DIFF * s + 0.011           # through the side gear: the C-clip sits on its end
    yf0, yf1 = YH - 0.016, YH - 0.008                    # flange behind the drum face
    sh = [lib.lathe("s", [(0.0150, y_in + 0.03), (0.0150, y_in + 0.046), (0.0165, y_in + 0.080), (0.0165, 0.585),
                          (0.020, 0.600), (0.020, 0.660), (0.026, 0.700), (0.036, yf0 - 0.004),
                          (0.036, YH + 0.006), (0.034, YH + 0.008), (0.0, YH + 0.008)],
                    origin=(x0, 0, ZA), axis=(0, 1, 0), seg=32, mat="steel"),
          _splined("sp", (x0, y_in, ZA), (x0, y_in + 0.032, ZA), 0.0148, mat="steel")]
    hl = [lib.circle2d(x0 + S.STUD_PCD_R * math.cos(math.pi * k / 3),
                       ZA + S.STUD_PCD_R * math.sin(math.pi * k / 3), 0.0062, 12) for k in range(6)]
    sh.append(lib.prism("f", lib.circle2d(x0, ZA, 0.088, 64), "XZ", yf0, yf1, mat="steel",
                        holes=hl, bevel=0.001))
    lib.join(p + "_axle_shaft", sh, asm=hs)
    lib.bolt_circle(p + "_wheel_studs", (x0, yf0 - 0.004, ZA), (0, 1, 0), S.STUD_PCD_R, 6, 0.006,
                    YH + 0.030 - (yf0 - 0.004), hexagon=False, mat="zinc", asm=hs, smooth=40)
    _bearing(p + "_axle_bearing", (x0, 0, ZA), (0, 1, 0), 0.624, 0.648, 0.020, 0.036, asm=hs)
    lib.ring(p + "_axle_oil_seal", (x0, 0.614, ZA), (x0, 0.622, ZA), 0.036, 0.0202, seg=32,
             mat="rubber", asm=hs)
    lib.ring(p + "_axle_c_clip", (x0, y_in + 0.001, ZA), (x0, y_in + 0.004, ZA), 0.0190, 0.0125,
             seg=20, mat="steel_dark", asm=hs)

    # --- drum -------------------------------------------------------------------------------
    dr = Asm(f"ax_drum_{tag}", f"Rear brake drum, {side}", G, parent=axle, out=(0, s, 0),
             info={"Type": "Cast iron drum", "Fixing": "Over the wheel studs"})
    rim = _ly("r", [(0.110, YH), (0.132, YH), (0.146, YH - 0.008), (0.160, YH - 0.014),
                    (0.160, 0.722), (0.163, 0.722),
                    (0.163, 0.716), (0.160, 0.716), (0.160, 0.702), (0.163, 0.702),
                    (0.163, 0.696), (0.160, 0.696), (0.160, 0.690), (0.154, 0.684),
                    (0.154, 0.660), (0.1475, 0.660), (0.1475, YH - 0.021), (0.128, YH - 0.008),
                    (0.110, YH - 0.008)],
              x0, ZA, seg=72, closed=True, mat="cast_iron", bevel=0.001, bevel_seg=1)
    hl = [lib.circle2d(x0, ZA, 0.0375, 40)]
    for k in range(6):
        a = math.pi * k / 3
        hl.append(lib.circle2d(x0 + S.STUD_PCD_R * math.cos(a), ZA + S.STUD_PCD_R * math.sin(a),
                               0.0068, 12))
    for a in (math.pi / 6, math.pi * 7 / 6):
        hl.append(lib.circle2d(x0 + 0.066 * math.cos(a), ZA + 0.066 * math.sin(a), 0.004, 10))
    face = lib.prism("f", lib.circle2d(x0, ZA, 0.112, 72), "XZ", YH - 0.008, YH, mat="cast_iron",
                     holes=hl, bevel=0.0)
    lib.join(p + "_brake_drum", [rim, face], asm=dr)
    lib.join(p + "_drum_screws", [
        lib.cone("s", (x0 + 0.066 * math.cos(a), YH - 0.008, ZA + 0.066 * math.sin(a)),
                 (x0 + 0.066 * math.cos(a), YH - 0.0005, ZA + 0.066 * math.sin(a)), 0.0038,
                 0.0055, seg=12, mat="zinc") for a in (math.pi / 6, math.pi * 7 / 6)], asm=dr)

    # --- backing plate, shoes, two wheel cylinders ----------------------------------------------
    bk = Asm(f"ax_brake_{tag}", f"Rear brake, {side}", G, parent=axle, out=(0, s, 0),
             info={"Type": "Drum brake, two shoes",
                   "Wheel Cylinders": "2 per wheel"})
    _ly(p + "_backing_plate", [(0.046, 0.652), (0.070, 0.652), (0.074, 0.649), (0.082, 0.649),
                               (0.086, 0.652), (0.128, 0.652), (0.132, 0.649), (0.140, 0.649),
                               (0.144, 0.652), (0.150, 0.652), (0.1565, 0.657), (0.159, 0.657),
                               (0.159, 0.670), (0.1565, 0.670), (0.1565, 0.660), (0.149, 0.6555),
                               (0.046, 0.6555)], x0, ZA, seg=72, closed=True, mat=BLK, asm=bk)
    lib.bolt_circle(p + "_backing_plate_bolts", (x0, 0.6555, ZA), (0, 1, 0), 0.054, 4, 0.0065,
                    0.005, mat="zinc", asm=bk, phase=math.pi / 4)
    cu = _wheel_cylinder(p + "_wheel_cylinder_upper", x0, A_CYL_T, 1, bk)
    cl = _wheel_cylinder(p + "_wheel_cylinder_lower", x0, A_CYL_B, 1, bk)
    for nm, a0, a1 in (("front", A_CYL_T + 21, A_CYL_B - 21), ("rear", A_CYL_B + 21 - 360,
                                                              A_CYL_T - 21)):
        obs = [_sector("l", [(0.1395, 0.669), (0.1455, 0.669), (0.1455, 0.722), (0.1395, 0.722)],
                       a0 + 6, a1 - 6, x0, mat="ax_friction", bevel=0.0008),
               _sector("r", [(0.1365, 0.668), (0.1395, 0.668), (0.1395, 0.723), (0.1365, 0.723)],
                       a0, a1, x0, mat="steel_dark", bevel=0.0),
               _sector("w", [(0.108, 0.694), (0.1365, 0.694), (0.1365, 0.698), (0.108, 0.698)],
                       a0, a1, x0, mat="steel_dark", bevel=0.0)]
        lib.join(f"{p}_brake_shoe_{nm}", obs, asm=bk)
    for nm, a0, a1 in (("upper", 152, 68), ("lower", 332, 248)):
        q0, q1 = _pol(x0, 0.114, a0, y=0.704), _pol(x0, 0.114, a1, y=0.704)
        v = (q1 - q0).normalized()
        sp = [lib.spring("c", q0 + v * 0.012, 0.0052, 0.0011, (q1 - q0).length - 0.024, turns=24,
                         seg=6, per_turn=12, axis=v, mat="steel_dark")]
        for q, d in ((q0, v), (q1, -v)):
            sp.append(lib.tube("h", [q + Vector((0, -0.006, 0)), q, q + d * 0.012], 0.0011, seg=6,
                               mat="steel_dark"))
        lib.join(f"{p}_shoe_return_spring_{nm}", sp, asm=bk)
    hd = []
    for a in ((A_CYL_T + A_CYL_B) / 2, (A_CYL_T + A_CYL_B) / 2 - 180):
        c = _pol(x0, 0.122, a)
        hd.append(lib.cyl("p", (c.x, 0.6555, c.z), (c.x, 0.708, c.z), 0.0018, seg=8, mat="zinc"))
        hd.append(lib.cone("c", (c.x, 0.698, c.z), (c.x, 0.708, c.z), 0.005, 0.009, seg=14,
                           mat="zinc"))
    lib.join(p + "_shoe_hold_down_pins", hd, asm=bk)
    # behind the plate: feed union on the lower cylinder, bridge pipe to the upper one, bleeder
    pf = _pol(x0, R_CYL, A_CYL_B + 6, y=0.652)
    pb = _pol(x0, R_CYL, A_CYL_B - 6, y=0.652)
    pt = _pol(x0, R_CYL, A_CYL_T + 5, y=0.652)
    pn = _pol(x0, R_CYL, A_CYL_T - 6, y=0.652)
    dy = Vector((0, -1, 0))
    _hex(p + "_wheel_cylinder_union", pf, pf + dy * 0.012, 0.0065, mat="brass", asm=bk)
    pts = [pb + dy * 0.002, pb + dy * 0.008]
    pts += [_pol(x0, 0.100, a, y=0.644) for a in range(268, 131, -8)]
    pts += [pt + dy * 0.008, pt + dy * 0.002]
    br = [lib.tube("t", pts, 0.0024, seg=8, fillet=0.006, mat="steel"),
          _hex("a", pb, pb + dy * 0.006, 0.005, mat="brass"),
          _hex("b", pt, pt + dy * 0.006, 0.005, mat="brass")]
    lib.join(p + "_wheel_cylinder_bridge_pipe", br, asm=bk)
    lib.lathe(p + "_bleed_nipple", [(0.0055, 0.0), (0.0055, 0.006), (0.003, 0.008),
                                    (0.003, 0.014), (0.0, 0.014)], origin=pn, axis=dy, seg=6,
              mat="zinc", asm=bk, smooth=None)
    obs = [o for a in (hs, dr, bk) for o in a.parts]
    if s < 0:
        _mirror(obs)
    return pf


# ==============================================================================
# axles
# ==============================================================================
def _front_axle():
    x0 = S.X_FRONT_AXLE
    C = Vector((x0, S.Y_DIFF, ZA))
    P = Vector(S.P_PINION_F)
    n = (P - C).normalized()
    ax = Asm("ax_front_axle", "Front axle", G, out=(0, 0, -1), info={
        "Type": "Live axle, closed steering knuckles",
        "Final Drive Ratio": "4.11:1",
        "Brakes": "Discs",
        "Drive": "Part-time, through free-wheel hubs",
    })
    _housing("front", C, n, ax, True)
    _diff("front", "Front", C, P, ax, 1)
    _front_corner("FL", -1, ax)
    _front_corner("FR", 1, ax)
    return ax


def _rear_axle():
    x0 = S.X_REAR_AXLE
    C = Vector((x0, S.Y_DIFF, ZA))
    P = Vector(S.P_PINION_R)
    n = (P - C).normalized()
    ax = Asm("ax_rear_axle", "Rear axle", G, out=(0, 0, -1), info={
        "Type": "Live axle, semi-floating shafts",
        "Final Drive Ratio": "4.11:1",
        "Brakes": "Drums",
    })
    _housing("rear", C, n, ax, False)
    _diff("rear", "Rear", C, P, ax, -1)
    _rear_corner("RL", -1, ax)
    pf = _rear_corner("RR", 1, ax)

    # brake T-piece on the housing and the two pipes to the wheel cylinders -------------------
    T = Vector((x0, -0.050, 0.420))
    rt = S.AXLE_TUBE_R

    def Q(y):                                   # on the tube, upper rear quarter
        return Vector((x0 + 0.030, y, ZA + 0.030))

    def H(y):                                   # lifted over a U-bolt
        return Vector((x0 + 0.048, y, ZA + 0.048))
    tp = [lib.box("b", T.x - 0.011, T.x + 0.011, T.y - 0.011, T.y + 0.011, ZA + rt, T.z + 0.009,
                  mat="brass", bevel=0.002),
          _hex("l", T + Vector((0, -0.011, 0)), T + Vector((0, -0.019, 0)), 0.005, mat="brass"),
          _hex("r", T + Vector((0, 0.011, 0)), T + Vector((0, 0.019, 0)), 0.005, mat="brass"),
          _hex("h", T + Vector((0, 0, 0.009)), T + Vector((0, 0, 0.021)), 0.0065, mat="brass"),
          _hex("s", T + Vector((0.006, 0.006, 0.009)), T + Vector((0.006, 0.006, 0.013)), 0.004)]
    lib.join("ax_rear_brake_tee", tp, asm=ax)
    clips = []
    for sg, nm in ((-1, "left"), (1, "right")):
        pts = [T + Vector((0, sg * 0.017, 0)), T + Vector((0, sg * 0.030, 0))]
        if sg < 0:
            pts += [Q(-0.110), Q(-YS + 0.075)]
        else:
            # over the top of the bowl, behind the cover flange
            xa, ra = x0 + 0.068, 0.119
            pts += [Vector((xa, -0.004, 0.428))]
            pts += [Vector((xa, S.Y_DIFF + ra * math.cos(math.radians(a)),
                            ZA + ra * math.sin(math.radians(a)))) for a in (150, 125, 100, 75, 50, 30)]
            pts += [Vector((x0 + 0.056, 0.268, ZA + 0.046))]
        pts += [H(sg * (YS - 0.058)), H(sg * (YS + 0.058)), Q(sg * (YS + 0.080)), Q(sg * 0.596)]
        pts += [Vector((x0 + 0.062, sg * 0.622, ZA + 0.012)),
                Vector((x0 + 0.070, sg * 0.630, ZA - 0.060)),
                Vector((pf.x, sg * 0.630, pf.z)), Vector((pf.x, sg * 0.641, pf.z))]
        lib.tube(f"ax_rear_brake_pipe_{nm}", pts, 0.0024, seg=8, fillet=0.012, mat="steel", asm=ax)
        for y in (sg * (YS + 0.130), sg * 0.560) + ((-0.180,) if sg < 0 else ()):
            q = Q(y)
            clips.append(lib.box("c", q.x - 0.005, q.x + 0.005, y - 0.005, y + 0.005, q.z - 0.004,
                                 q.z + 0.0045, mat="zinc", bevel=0.001, rot=("Y", -45)))
    lib.join("ax_rear_brake_pipe_clips", clips, asm=ax)
    return ax


# ==============================================================================
# leaf springs, U-bolts, shackles
# ==============================================================================
def _spring_set(tag, s, front):
    """One leaf spring with its U-bolt set and shackle, built on +Y."""
    if front:
        xa = S.X_FRONT_AXLE
        piv = Vector(S.P_SPRING_F_SHACKLE)
        fix = Vector(S.P_SPRING_F_FIXED)
        ex = Vector((piv.x - SHACKLE_L * math.sin(SHACKLE_LEAN), YS,
                     piv.z - SHACKLE_L * math.cos(SHACKLE_LEAN)))
        ea, eb = ex, fix                       # front eye, rear eye
        pin = Vector(S.P_SHOCK_F_LOW)
        word = "front"
    else:
        xa = S.X_REAR_AXLE
        piv = Vector(S.P_SPRING_R_SHACKLE)
        fix = Vector(S.P_SPRING_R_FIXED)
        ex = Vector((piv.x + SHACKLE_L * math.sin(SHACKLE_LEAN), YS,
                     piv.z - SHACKLE_L * math.cos(SHACKLE_LEAN)))
        ea, eb = fix, ex
        pin = Vector(S.P_SHOCK_R_LOW)
        word = "rear"
    side = SD[s]
    p = f"ax_spring_{tag}"
    sp = Asm(p, f"Leaf spring, {word} {side}", G, out=(0, 0, -1), info={
        "Type": "Semi-elliptic leaf spring",
        "Position": "Under the axle",
        "Shackle": "At the front eye" if front else "At the rear eye",
    })
    y0, y1 = YS - SW / 2, YS + SW / 2
    flat = 0.045
    La, Lb = xa - ea.x, eb.x - xa
    ha, hb = ea.z - R_EYE - Z_SEAT, eb.z - R_EYE - Z_SEAT

    def zf(x):
        dx = x - xa
        L, h = (La, ha) if dx < 0 else (Lb, hb)
        u = max(abs(dx) - flat, 0.0) / (L - flat)
        return Z_SEAT + h * u * u, (1 if dx > 0 else -1) * 2 * h * u / (L - flat)

    def strip(k, xl, xr, taper):
        top, bot = [], []
        nseg = 44
        for i in range(nseg + 1):
            x = xl + (xr - xl) * i / nseg
            z, dz = zf(x)
            q = math.hypot(1.0, dz)
            nx, nz = -dz / q, 1.0 / q
            a, b = k * T_LEAF, (k + 1) * T_LEAF - 0.0005
            if taper:
                e = min(x - xl, xr - x)
                if e < 0.040:
                    b = a + (b - a) * (0.35 + 0.65 * e / 0.040)
            top.append((x - nx * a, z - nz * a))
            bot.append((x - nx * b, z - nz * b))
        return top + bot[::-1]
    FR = (1.0, 0.94, 0.80, 0.665, 0.53, 0.395, 0.26)
    for k in range(N_LEAF):
        xl, xr = xa - La * FR[k], xa + Lb * FR[k]
        lf = lib.prism("l", strip(k, xl, xr, k > 0), "XZ", y0, y1, mat="ax_leaf", bevel=0.0012)
        cut = lib.cyl("c", (xa, YS, Z_SEAT - (k + 1) * T_LEAF - 0.004),
                      (xa, YS, Z_SEAT - k * T_LEAF + 0.004), 0.0052, seg=12)
        _cut(lf, [cut])
        obs = [lf]
        if k == 0:
            for e_ in (ea, eb):
                obs.append(lib.ring("e", (e_.x, y0, e_.z), (e_.x, y1, e_.z), R_EYE + T_LEAF,
                                    R_EYE, seg=32, mat="ax_leaf"))
        lib.join(f"{p}_leaf_{k + 1}", obs, asm=sp)
    # centre bolt: head up in the perch, nut in the hole of the U-bolt plate
    lib.join(p + "_centre_bolt", [
        lib.cyl("h", (xa, YS, Z_SEAT), (xa, YS, Z_SEAT + 0.006), 0.009, seg=16, mat="zinc"),
        lib.cyl("s", (xa, YS, Z_PLATE - 0.009), (xa, YS, Z_SEAT), 0.0048, seg=10, mat="zinc"),
        _hex("n", (xa, YS, Z_PLATE - 0.008), (xa, YS, Z_PLATE), 0.0085)], asm=sp)
    # rebound clips round the upper five leaves
    hw_, b_ = SW / 2 + 0.001, 0.004
    zb, zt = -5 * T_LEAF - 0.001, 0.011
    for i, xc_ in enumerate((xa - La * 0.47, xa + Lb * 0.47)):
        z, dz = zf(xc_)
        u_ = [(-hw_ - b_, zb - b_), (hw_ + b_, zb - b_), (hw_ + b_, zt), (hw_, zt), (hw_, zb),
              (-hw_, zb), (-hw_, zt), (-hw_ - b_, zt)]
        obs = [lib.prism("u", u_, "YZ", -0.012, 0.012, mat="ax_leaf", bevel=0.001),
               lib.cyl("b", (0, -hw_ - b_ - 0.004, 0.0065), (0, hw_ + b_ + 0.006, 0.0065), 0.003,
                       seg=10, mat="zinc"),
               lib.ring("t", (0, -hw_, 0.0065), (0, hw_, 0.0065), 0.005, 0.003, seg=12, mat="zinc"),
               _hex("n", (0, hw_ + b_, 0.0065), (0, hw_ + b_ + 0.004, 0.0065), 0.0055)]
        cl = lib.join(f"{p}_clip_{'ab'[i]}", obs, asm=sp)
        _place(cl, Matrix.Translation((xc_, YS, z)) @ Matrix.Rotation(-math.atan(dz), 4, "Y"))
    # fixed eye: two half bushes and the bolt through the hanger on the frame
    for sg, nm in ((-1, "inner"), (1, "outer")):
        _half_bush(f"{p}_eye_bush_{nm}", (fix.x, YS + sg * SW / 2, fix.z), (0, sg, 0), sp)
    _bolt(p + "_eye_bolt", (fix.x, YS - 0.044, fix.z), (fix.x, YS + 0.044, fix.z), R_PIN - 0.0005,
          asm=sp)

    # --- shackle -----------------------------------------------------------------------------
    sk = Asm(f"ax_shackle_{tag}", f"Spring shackle, {word} {side}", G, parent=sp,
             out=(-1 if front else 1, 0, 0),
             info={"Function": "Lets the spring lengthen as it flattens",
                   "Construction": "Two plates, two pins, rubber bushes"})
    out = _hull(lib.circle2d(piv.x, piv.z, 0.021, 28) + lib.circle2d(ex.x, ex.z, 0.022, 28))
    yi0, yi1 = y0 - 0.009, y0 - 0.003
    yo0, yo1 = y1 + 0.003, y1 + 0.009
    obs = [lib.prism("pl", out, "XZ", yi0, yi1, mat=BLK)]
    for c in (piv, ex):
        obs.append(lib.cyl("pin", (c.x, yi0 - 0.002, c.z), (c.x, yo1 + 0.014, c.z), R_PIN - 0.0005,
                           seg=16, mat=BLK))
        obs.append(lib.cyl("hd", (c.x, yi0 - 0.004, c.z), (c.x, yi0, c.z), 0.013, seg=16, mat=BLK))
    lib.join(f"ax_shackle_{tag}_pin_plate", obs, asm=sk)
    lib.prism(f"ax_shackle_{tag}_side_plate", out, "XZ", yo0, yo1, mat=BLK, asm=sk,
              holes=[lib.circle2d(c.x, c.z, R_PIN, 14) for c in (piv, ex)])
    lib.join(f"ax_shackle_{tag}_nuts", [
        ob for c in (piv, ex) for ob in (
            lib.cyl("w", (c.x, yo1, c.z), (c.x, yo1 + 0.002, c.z), 0.014, seg=18, mat="zinc"),
            _hex("n", (c.x, yo1 + 0.002, c.z), (c.x, yo1 + 0.011, c.z), 0.0125))], asm=sk)
    for c, nm in ((piv, "frame"), (ex, "eye")):
        for sg, nn in ((-1, "inner"), (1, "outer")):
            _half_bush(f"ax_shackle_{tag}_bush_{nm}_{nn}", (c.x, YS + sg * SW / 2, c.z),
                       (0, sg, 0), sk)

    # --- U-bolts, plate with the damper pin ----------------------------------------------------
    ub = Asm(f"ax_ubolts_{tag}", f"U-bolts and spring plate, {word} {side}", G, parent=sp,
             out=(0, 0, -1), info={"Function": "Clamp the spring pack under the axle",
                                   "Carries": "Lower pin of the damper"})
    zp0 = Z_PLATE - 0.010
    nuts, holes = [], [lib.circle2d(xa, YS, 0.011, 16)]
    for nm, yu, ri in (("inner", YS - SW / 2 - 0.010, 0.048 if s > 0 else 0.041),
                       ("outer", YS + SW / 2 + 0.010, 0.041)):
        rc = ri + 0.007
        pts = [(xa - rc, yu, zp0 - 0.021)]
        pts += [(xa - rc * math.cos(math.radians(a)), yu, ZA + rc * math.sin(math.radians(a)))
                for a in range(0, 181, 12)]
        pts += [(xa + rc, yu, zp0 - 0.021)]
        lib.tube(f"ax_ubolts_{tag}_ubolt_{nm}", pts, 0.007, seg=14, mat="zinc", asm=ub)
        for sx in (-1, 1):
            holes.append(lib.circle2d(xa + sx * rc, yu, 0.0082, 14))
            nuts.append(lib.cyl("w", (xa + sx * rc, yu, zp0 - 0.002), (xa + sx * rc, yu, zp0),
                                0.0125, seg=16, mat="zinc"))
            nuts.append(_hex("n", (xa + sx * rc, yu, zp0 - 0.013), (xa + sx * rc, yu, zp0 - 0.002),
                             0.0115))
    lib.join(f"ax_ubolts_{tag}_nuts", nuts, asm=ub)
    # plate: clamps the pack, carries the lug with the damper pin at one rear corner
    oy = 1 if front else -1                       # front damper outboard, rear damper inboard
    lug_y = YS + oy * (SW / 2 + 0.019) if front else YS - SW / 2 - 0.009
    ye = YS + oy * 0.064
    poly = [(xa - 0.076, YS - 0.064), (xa + 0.076, YS - 0.064), (xa + 0.076, YS + 0.064),
            (xa - 0.076, YS + 0.064)]
    ya_, yb_ = (ye - 0.040, ye) if front else (lug_y - 0.006, ye + 0.040)
    ext = [(xa + 0.070, ya_), (pin.x + 0.026, ya_), (pin.x + 0.026, yb_), (xa + 0.070, yb_)]
    obs = [lib.prism("pl", lib.fillet2d(poly, 0.008), "XY", zp0, Z_PLATE, mat=BLK, holes=holes),
           lib.prism("ex", lib.fillet2d(ext, 0.006), "XY", zp0, Z_PLATE, mat=BLK),
           lib.prism("lug", lib.fillet2d([(pin.x - 0.022, zp0 + 0.004), (pin.x + 0.024, zp0 + 0.004),
                                          (pin.x + 0.024, pin.z + 0.012), (pin.x + 0.010, pin.z + 0.026),
                                          (pin.x - 0.010, pin.z + 0.026), (pin.x - 0.022, pin.z + 0.012)],
                                         0.006), "XZ", lug_y - 0.004, lug_y + 0.004, mat=BLK)]
    if front:
        obs.append(lib.cyl("sh", (pin.x, lug_y, pin.z), (pin.x, pin.y - 0.019, pin.z), 0.012,
                           seg=18, mat=BLK))
        obs.append(lib.cyl("pin", (pin.x, pin.y - 0.020, pin.z), (pin.x, pin.y + 0.034, pin.z),
                           0.008, seg=14, mat="zinc"))
    else:
        obs.append(lib.cyl("pin", (pin.x, pin.y - 0.034, pin.z), (pin.x, lug_y, pin.z), 0.008,
                           seg=14, mat="zinc"))
    lib.join(f"ax_ubolts_{tag}_plate", obs, asm=ub)
    if s < 0:
        _mirror([o for a in (sp, sk, ub) for o in a.parts])


# ==============================================================================
# dampers
# ==============================================================================
def _shock(tag, s, front):
    side = SD[s]
    word = "front" if front else "rear"
    p0 = Vector(S.P_SHOCK_F_LOW if front else S.P_SHOCK_R_LOW)
    p1 = Vector(S.P_SHOCK_F_TOP if front else S.P_SHOCK_R_TOP)
    nd = 1.0 if front else -1.0                  # side the pin nuts are on
    a = Asm(f"ax_shock_{tag}", f"Damper, {word} {side}", G,
            out=(0.2, 1.0 * s, 0.2) if front else (0.3, -0.6 * s, -0.5),
            info={"Type": "Telescopic hydraulic",
                  "Location": "Behind the axle, outside the frame" if front
                  else "Behind the axle, inside the frame"})
    p = f"ax_shock_{tag}"
    d = (p1 - p0).normalized()
    L = (p1 - p0).length
    ey = Vector((0, 0.015, 0))
    body = [lib.ring("e", p0 - ey, p0 + ey, 0.0195, 0.0145, seg=28, mat=BLK),
            lib.lathe("b", [(0.0, 0.017), (0.012, 0.017), (0.016, 0.026), (0.024, 0.040),
                            (0.024, L * 0.56 - 0.006), (0.017, L * 0.56), (0.0072, L * 0.56),
                            (0.0072, L * 0.56 - 0.030), (0.0, L * 0.56 - 0.030)],
                      origin=p0, axis=d, seg=32, mat=BLK, bevel=0.0015)]
    lib.join(p + "_body", body, asm=a)
    lib.cyl(p + "_rod", p0 + d * (L * 0.56 - 0.01), p1 - d * 0.018, 0.0065, seg=16,
            mat="steel_brushed", asm=a)
    c0, c1, cr = L * 0.42, L - 0.024, 0.0275
    cov = [lib.ring("e", p1 - ey, p1 + ey, 0.0195, 0.0145, seg=28, mat=BLK),
           lib.lathe("c", [(cr, c0), (cr, c1 - 0.008), (cr - 0.008, c1), (0.0, c1 + 0.006),
                           (0.0, c1 - 0.003), (cr - 0.004, c1 - 0.003), (cr - 0.0025, c1 - 0.010),
                           (cr - 0.0025, c0)], origin=p0, axis=d, seg=32, closed=True, mat=BLK)]
    lib.join(p + "_dust_cover", cov, asm=a)
    for q, nm in ((p0, "lower"), (p1, "upper")):
        lib.ring(f"{p}_bush_{nm}", q - ey * 1.14, q + ey * 1.14, 0.0145, 0.008, seg=24,
                 mat="rubber", asm=a)
        lib.join(f"{p}_pin_nut_{nm}", [
            lib.cyl("w", q + ey * (1.14 * nd), q + ey * (1.30 * nd), 0.016, seg=20, mat="zinc"),
            _hex("n", q + ey * (1.30 * nd), q + ey * (1.90 * nd), 0.011)], asm=a)
    if s < 0:
        _mirror(a.parts)


# ==============================================================================
# steering
# ==============================================================================
P_IN = Vector(S.P_STEER_BOX_INPUT)                 # tip of the box input shaft
P_FW = Vector(S.P_STEER_COLUMN_FIREWALL)
W_COL = (Vector(S.P_STEERING_WHEEL) - P_FW).normalized()
P_UJ = P_FW - W_COL * 0.050                         # universal joint under the firewall
U_IN = (P_UJ - P_IN).normalized()                  # worm / lower shaft axis
X_SEC = -0.310                                     # sector shaft (vertical)
Y_SEC = P_IN.y - 0.043
Z_ARM = 0.500                                      # drop arm centre plane
P_DROP = Vector((X_SEC - 0.125, Y_SEC, Z_ARM - 0.038))      # drag-link ball under the drop arm
P_CA = Vector((-0.450, -0.100, 0.520))             # centre arm pivot (bracket on cross-member #1)
Z_CA = 0.455                                       # centre arm plane
Z_BOSS0, Z_BOSS1 = 0.545, 0.574                    # pivot boss of the chassis bracket (bore r 0.011)
P_CA_DRAG = Vector((P_CA.x + 0.080, P_CA.y, Z_CA - 0.038))  # ball centres under the centre arm
P_CA_RELAY = Vector((P_CA.x + 0.160, P_CA.y, Z_CA - 0.038))
P_CA_DAMP = Vector((P_CA.x + 0.120, P_CA.y, Z_CA + 0.024))  # damper eye on top of the arm
Z_KARM = ZA + 0.095
P_TIE = Vector((S.X_FRONT_AXLE - 0.150, 0.500, Z_KARM - 0.038))     # mirrored for the left end
P_RELAY_K = Vector((S.X_FRONT_AXLE - 0.215, 0.470, Z_KARM - 0.038))


def _steering_box():
    a = Asm("ax_steering_box", "Steering box", G, out=(0, -1, 0.3), info={
        "Type": "Recirculating ball",
        "Assistance": "None, manual steering",
        "Fixing": "Left frame rail",
    })
    I, u = P_IN, U_IN
    xs, ys = X_SEC, Y_SEC
    ts = (I.x - xs) / u.x
    zc = I.z - ts * u.z                                  # worm axis height at the sector shaft
    yr = -(S.Y_RAIL + S.RAIL_W / 2)                      # outer face of the rail
    CI = "cast_iron"
    obs = [lib.lathe("s", [(0.0, 0.540), (0.021, 0.540), (0.024, 0.546), (0.026, 0.560),
                           (0.037, 0.572), (0.037, 0.712), (0.0, 0.712)], origin=(xs, ys, 0),
                     axis=(0, 0, 1), seg=40, mat=CI, bevel=0.002),
           lib.cyl("c", I - u * 0.152, I - u * 0.040, 0.033, seg=40, edge=0.003, mat=CI),
           lib.cyl("v", I - u * 0.044, I - u * 0.020, 0.021, seg=32, edge=0.003, mat=CI),
           lib.box("bl", xs - 0.034, xs + 0.034, ys, I.y + 0.004, zc - 0.036, zc + 0.034, mat=CI,
                   bevel=0.008),
           lib.box("m", xs - 0.078, xs + 0.078, yr - 0.010, yr, 0.512, 0.612, mat=CI, bevel=0.004),
           lib.box("wb", xs - 0.032, xs + 0.032, ys + 0.010, yr - 0.005, 0.552, 0.604, mat=CI,
                   bevel=0.006)]
    body = _union("ax_steer_box_body", obs, asm=a)
    # the box is hollow: worm bore (closed by the end cover), sector bore (closed by the top cover)
    _cut(body, [
        lib.cyl("c", I - u * 0.156, I - u * 0.047, 0.0275, seg=32),
        lib.cyl("c", I - u * 0.050, I - u * 0.015, 0.0105, seg=20),
        lib.cyl("c", (xs, ys, 0.577), (xs, ys, 0.716), 0.031, seg=32),
        lib.cyl("c", (xs, ys, 0.530), (xs, ys, 0.580), 0.0165, seg=24)])
    cov = [lib.cyl("c", (xs, ys, 0.712), (xs, ys, 0.722), 0.041, seg=40, edge=0.002, mat=CI),
           lib.bolt_circle("b", (xs, ys, 0.722), (0, 0, 1), 0.032, 4, 0.0065, 0.005, mat="zinc",
                           phase=0.785),
           lib.cyl("a", (xs, ys, 0.722), (xs, ys, 0.737), 0.005, seg=10, mat="zinc"),
           _hex("n", (xs, ys, 0.722), (xs, ys, 0.729), 0.009)]
    lib.join("ax_steer_box_top_cover", cov, asm=a)
    cap = [lib.lathe("c", [(0.0, 0.162), (0.020, 0.162), (0.031, 0.158), (0.031, 0.152),
                           (0.0, 0.152)], origin=I, axis=-u, seg=32, mat="steel_dark"),
           lib.bolt_circle("b", I - u * 0.158, -u, 0.025, 4, 0.005, 0.004, mat="zinc")]
    lib.join("ax_steer_box_end_cover", cap, asm=a)
    lib.join("ax_steer_box_mount_bolts", [
        _hex("b", (x, yr - 0.010, z), (x, yr - 0.018, z), 0.010)
        for x in (xs - 0.062, xs + 0.062) for z in (0.530, 0.594)], asm=a)
    q = I - u * 0.100 + Vector((0, 0, 0.031))
    _hex("ax_steer_box_filler_plug", q, q + Vector((0, 0, 0.010)), 0.009, asm=a)
    lib.ring("ax_steer_box_sector_seal", (xs, ys, 0.534), (xs, ys, 0.540), 0.021, 0.016, seg=24,
             mat="rubber", asm=a)
    # internals -------------------------------------------------------------------
    sec = [lib.lathe("s", [(0.0, 0.472), (0.010, 0.472), (0.010, 0.489), (0.016, 0.515),
                           (0.016, 0.708), (0.0, 0.708)], origin=(xs, ys, 0), axis=(0, 0, 1),
                     seg=24, mat="steel"),
           _splined("sp", (xs, ys, 0.489), (xs, ys, 0.513), 0.0145, mat="steel")]
    fan = [(xs, ys - 0.012)]
    for k in range(13):
        ang = math.radians(52 + 76 * k / 12)
        rr = 0.036 if k % 2 == 0 else 0.030
        fan.append((xs + rr * math.cos(ang), ys + rr * math.sin(ang)))
    sec.append(lib.prism("f", fan, "XY", zc - 0.013, zc + 0.013, mat="steel", bevel=0.001))
    lib.join("ax_steer_box_sector_shaft", sec, asm=a)
    lib.lathe("ax_steer_box_ball_nut", [(0.012, 0.128), (0.026, 0.128), (0.026, 0.062),
                                        (0.012, 0.062)], origin=I, axis=-u, seg=4, closed=True,
              mat="steel_brushed", asm=a, smooth=None)
    worm = [lib.lathe("w", [(0.0, -0.148), (0.008, -0.148), (0.008, -0.136), (0.0115, -0.134),
                            (0.0115, -0.058), (0.008, -0.056), (0.008, -0.046), (0.0095, -0.044),
                            (0.0095, -0.020)], origin=I, axis=u, seg=24, mat="steel"),
            _splined("sp", I - u * 0.022, I, 0.0092, n=16, depth=0.0009, mat="steel")]
    lib.join("ax_steer_box_worm_shaft", worm, asm=a)

    # drop arm ---------------------------------------------------------------------
    da = Asm("ax_drop_arm", "Drop arm", G, parent=a, out=(0, 0, -1),
             info={"Fixing": "Splined to the sector shaft",
                   "Moves": "Drag link to the centre arm"})
    tip = Vector((P_DROP.x, P_DROP.y, Z_ARM))
    arm = [lib.ring("b", (xs, ys, 0.490), (xs, ys, 0.512), 0.028, 0.0125, seg=32, mat=BLK),
           _bar("a", [(xs - 0.024, ys, 0.501), (tip.x + 0.040, ys, Z_ARM), (tip.x + 0.014, ys, Z_ARM)],
                [0.042, 0.030], 0.019, mat=BLK),
           lib.ring("e", tip - Vector((0, 0, 0.010)), tip + Vector((0, 0, 0.010)), 0.020, 0.0075,
                    seg=24, mat=BLK)]
    lib.join("ax_drop_arm_forging", arm, asm=da)
    lib.join("ax_drop_arm_nut", [
        lib.cyl("w", (xs, ys, 0.487), (xs, ys, 0.490), 0.021, seg=24, mat="zinc"),
        _hex("n", (xs, ys, 0.474), (xs, ys, 0.487), 0.018)], asm=da)
    return a


def _steering_shaft():
    a = Asm("ax_steering_shaft", "Lower steering shaft", G, out=(0, -1, 0.5), info={
        "Connects": "Steering column to steering box",
        "Coupling": "Flexible rubber disc at the box",
    })
    I, u = P_IN, U_IN
    Mu = lib._axis_matrix(I, u)
    # rubber disc coupling on the box input shaft
    lo = [lib.ring("h", I - u * 0.018, I + u * 0.003, 0.0165, 0.0092, seg=24, mat="steel_dark"),
          lib.ring("f", I + u * 0.003, I + u * 0.008, 0.036, 0.0092, seg=32, mat="steel_dark")]
    pb = _bolt("b", Vector((-0.020, 0.0135, -0.009)), Vector((0.020, 0.0135, -0.009)), 0.0035)
    _place(pb, Mu)
    eb = lib.box("e", -0.012, 0.012, 0.006, 0.021, -0.016, -0.002, mat="steel_dark", bevel=0.002)
    _place(eb, Mu)
    lib.join("ax_steer_coupling_flange_lower", lo + [eb, pb], asm=a)
    lib.ring("ax_steer_coupling_disc", I + u * 0.008, I + u * 0.022, 0.040, 0.011, seg=36,
             mat="rubber", asm=a)
    lib.ring("ax_steer_coupling_flange_upper", I + u * 0.022, I + u * 0.027, 0.036, 0.0105, seg=32,
             mat="steel_dark", asm=a)
    lib.bolt_circle("ax_steer_coupling_bolts", I - u * 0.002, u, 0.028, 4, 0.0055, 0.034,
                    mat="zinc", asm=a, phase=0.785)
    L = (P_UJ - I).length
    lib.lathe("ax_steer_lower_shaft", [(0.0, 0.010), (0.0105, 0.010), (0.0105, 0.040),
                                       (0.012, 0.046), (0.012, L - 0.060), (0.0105, L - 0.054),
                                       (0.0105, L - 0.040), (0.0, L - 0.040)],
              origin=I, axis=u, seg=20, mat="steel_dark", asm=a)
    _ujoint("ax_steer_uj", P_UJ, -u, W_COL, a)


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


def _rod(a, pfx, c0, c1, names, r=0.0125):
    """Steering rod between two ball joints whose pins point up into the arms."""
    d = (c1 - c0).normalized()
    lib.ring(pfx + "_tube", c0 + d * 0.060, c1 - d * 0.060, r, 0.0106, seg=24, mat=BLK, asm=a)
    cl = _rod_clamp("c1", c0 + d * 0.072, d, r) + _rod_clamp("c2", c1 - d * 0.072, d, r)
    lib.join(pfx + "_clamps", cl, asm=a)
    _ball_joint(f"{pfx}_end_{names[0]}", c0, (0, 0, 1), d, a)
    _ball_joint(f"{pfx}_end_{names[1]}", c1, (0, 0, 1), -d, a)


def _linkage():
    # --- drag link: drop arm -> centre arm -------------------------------------------------
    a = Asm("ax_drag_link", "Drag link", G, out=(-0.6, -0.4, -0.7),
            info={"Connects": "Drop arm to centre arm", "Ends": "Ball joints, adjustable"})
    _rod(a, "ax_drag_link", P_DROP, P_CA_DRAG, ("box", "centre"))

    # --- centre arm on its pivot --------------------------------------------------------------
    ca = Asm("ax_centre_arm", "Steering centre arm", G, out=(0, 0, -1), info={
        "Function": "Relays the drag link to the relay rod",
        "Pivot": "On the front cross-member",
    })
    px, py = P_CA.x, P_CA.y
    eyes = ((P_CA_DRAG.x, py, 0.021), (P_CA_RELAY.x, py, 0.020))
    out = lib.circle2d(px, py, 0.027, 28)
    for ex_, ey_, er in eyes:
        out += lib.circle2d(ex_, ey_, er, 24)
    arm = [lib.prism("a", _hull(out), "XY", Z_CA - 0.010, Z_CA + 0.010, mat=BLK, bevel=0.003,
                     holes=[lib.circle2d(px, py, 0.0125, 16)] +
                     [lib.circle2d(ex_, ey_, 0.0075, 14) for ex_, ey_, er in eyes]),
           lib.ring("h", (px, py, Z_CA - 0.010), (px, py, Z_BOSS0 - 0.003), 0.024, 0.0125, seg=32,
                    mat=BLK)]
    lib.join("ax_centre_arm_forging", arm, asm=ca)
    lib.lathe("ax_centre_arm_shaft", [(0.0, Z_CA - 0.016), (0.017, Z_CA - 0.016),
                                      (0.017, Z_CA - 0.010), (0.0125, Z_CA - 0.010),
                                      (0.0125, Z_BOSS0 - 0.004), (0.011, Z_BOSS0 - 0.002),
                                      (0.011, Z_BOSS1 + 0.018), (0.0, Z_BOSS1 + 0.018)],
              origin=(px, py, 0), axis=(0, 0, 1), seg=20, mat="steel", asm=ca)
    lib.ring("ax_centre_arm_thrust_washer", (px, py, Z_BOSS0 - 0.003), (px, py, Z_BOSS0), 0.022,
             0.0112, seg=24, mat="brass", asm=ca)
    lib.join("ax_centre_arm_nut", [
        lib.cyl("w", (px, py, Z_BOSS1), (px, py, Z_BOSS1 + 0.003), 0.019, seg=20, mat="zinc"),
        _hex("n", (px, py, Z_BOSS1 + 0.003), (px, py, Z_BOSS1 + 0.014), 0.016)], asm=ca)
    cd = P_CA_DAMP
    lib.lathe("ax_centre_arm_damper_stud", [(0.0, Z_CA + 0.008), (0.010, Z_CA + 0.008),
                                            (0.010, Z_CA + 0.012), (0.0058, Z_CA + 0.012),
                                            (0.0058, Z_CA + 0.046), (0.0, Z_CA + 0.046)],
              origin=(cd.x, cd.y, 0), axis=(0, 0, 1), seg=14, mat="zinc", asm=ca)

    # --- relay rod: centre arm -> right knuckle arm -----------------------------------------------
    r = Asm("ax_relay_rod", "Relay rod", G, out=(-0.7, 0.3, -0.6),
            info={"Connects": "Centre arm to right knuckle arm", "Ends": "Ball joints, adjustable"})
    _rod(r, "ax_relay_rod", P_CA_RELAY, P_RELAY_K, ("centre", "knuckle"))

    # --- tie rod between the two knuckle arms -------------------------------------------------------
    t = Asm("ax_track_rod", "Tie rod", G, out=(-1, 0, -0.4), info={
        "Connects": "Left and right knuckle arms",
        "Ends": "Ball joints, adjustable",
    })
    _rod(t, "ax_track_rod", Vector((P_TIE.x, -P_TIE.y, P_TIE.z)), P_TIE, ("left", "right"), r=0.014)

    # --- steering damper: centre arm -> bracket on the right rail -----------------------------------
    dm = Asm("ax_steering_damper", "Steering damper", G, out=(-0.5, 0, -1), info={
        "Type": "Hydraulic telescopic",
        "Mounting": "Between centre arm and frame",
    })
    yb = S.Y_RAIL - S.RAIL_W / 2                       # inner face of the right rail
    yt0 = yb - 0.006                                   # bracket plate yt0..yb
    x, z = cd.x, cd.z
    body = [lib.ring("e", (x, cd.y, z - 0.011), (x, cd.y, z + 0.011), 0.0165, 0.0115, seg=24,
                     mat=BLK),
            lib.lathe("b", [(0.0, 0.015), (0.010, 0.015), (0.010, 0.022), (0.017, 0.026),
                            (0.0195, 0.032), (0.0195, 0.212), (0.014, 0.218), (0.0062, 0.218),
                            (0.0062, 0.190), (0.0, 0.190)],
                      origin=cd, axis=(0, 1, 0), seg=28, mat=BLK)]
    lib.join("ax_steering_damper_body", body, asm=dm)
    lib.ring("ax_steering_damper_eye_bush", (x, cd.y, z - 0.012), (x, cd.y, z + 0.012), 0.0115,
             0.0058, seg=20, mat="rubber", asm=dm)
    lib.cyl("ax_steering_damper_rod", (x, cd.y + 0.210, z), (x, yb + 0.029, z), 0.0055, seg=14,
            mat="steel_brushed", asm=dm)
    lib.lathe("ax_steering_damper_sleeve", [(0.0235, cd.y + 0.190), (0.0235, yt0 - 0.040),
                                            (0.018, yt0 - 0.034), (0.007, yt0 - 0.034),
                                            (0.007, yt0 - 0.037), (0.017, yt0 - 0.037),
                                            (0.0215, yt0 - 0.042), (0.0215, cd.y + 0.190)],
              origin=(x, 0, z), axis=(0, 1, 0), seg=28, closed=True, mat=BLK, asm=dm)
    bp = [(0.006, 0.0), (0.012, 0.0), (0.015, 0.004), (0.015, 0.010), (0.011, 0.014),
          (0.006, 0.014)]
    lib.join("ax_steering_damper_bushes", [
        lib.lathe("b1", bp, origin=(x, yt0, z), axis=(0, -1, 0), seg=18, mat="rubber"),
        lib.lathe("b2", bp, origin=(x, yb, z), axis=(0, 1, 0), seg=18, mat="rubber")], asm=dm)
    lib.join("ax_steering_damper_fixings", [
        lib.cyl("w1", (x, yt0 - 0.0165, z), (x, yt0 - 0.014, z), 0.015, seg=18, mat="zinc"),
        lib.cyl("w2", (x, yb + 0.014, z), (x, yb + 0.0165, z), 0.015, seg=18, mat="zinc"),
        _hex("n", (x, yb + 0.0165, z), (x, yb + 0.0245, z), 0.009),
        lib.cyl("w3", (x, cd.y, z + 0.012), (x, cd.y, z + 0.014), 0.012, seg=18, mat="zinc"),
        _hex("n2", (x, cd.y, z + 0.014), (x, cd.y, z + 0.021), 0.009)], asm=dm)
    br = [lib.prism("p", lib.fillet2d([(x - 0.036, z - 0.024), (x + 0.036, z - 0.024),
                                       (x + 0.036, 0.588), (x - 0.036, 0.588)], 0.010), "XZ",
                    yt0, yb, mat=BLK, holes=[lib.circle2d(x, z, 0.0065, 14)])]
    br += [_hex("b", (x + dx, yt0, 0.552), (x + dx, yt0 - 0.007, 0.552), 0.0095)
           for dx in (-0.022, 0.022)]
    lib.join("ax_steering_damper_bracket", br, asm=dm)


# ==============================================================================
def build():
    _front_axle()
    _rear_axle()
    for tag, s, front in (("FL", -1, True), ("FR", 1, True), ("RL", -1, False), ("RR", 1, False)):
        _spring_set(tag, s, front)
    for tag, s, front in (("FL", -1, True), ("FR", 1, True), ("RL", -1, False), ("RR", 1, False)):
        _shock(tag, s, front)
    _steering_box()
    _steering_shaft()
    _linkage()
