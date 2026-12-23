"""Engine-bay ancillaries of the Defender 90 300Tdi (LHD).

Cooling pack + hoses (IPC p.301-309), air intake (p.288-292), exhaust (p.295, 297),
battery (p.358-359), brake servo / master cylinder (p.264), brake pipes and hoses,
clutch master cylinder with its pipe to the slave cylinder (p.261), heater (p.310-316),
fuel filter and fuel lines (p.284), washer bottle (p.429), PAS reservoir (p.253),
horn (p.406).

No pipe, hose or cable ends in mid-air: every end sits on a union / port of another
part or passes through a grommet. TUBES lists every tube path for an end audit.

All coordinates are world coordinates in metres (see spec.py).
"""
import math
import bmesh
from mathutils import Vector, Matrix

from . import lib, mats, spec as S
from .lib import Asm

G = "ancillaries"

mats.PALETTE.setdefault("anc_black_steel", dict(color=(0.014, 0.014, 0.015), roughness=0.40,
                                                coat=0.3, coat_rough=0.3))
mats.PALETTE.setdefault("anc_gold_zinc", dict(color=(0.66, 0.52, 0.24), metallic=1.0,
                                              roughness=0.38, bump=(0.06, 80)))
mats.PALETTE.setdefault("anc_paper", dict(color=(0.78, 0.68, 0.40), roughness=0.9))
mats.PALETTE.setdefault("anc_lead", dict(color=(0.40, 0.41, 0.43), metallic=1.0, roughness=0.5))
mats.PALETTE.setdefault("anc_braid", dict(color=(0.52, 0.53, 0.54), metallic=1.0,
                                          roughness=0.42, bump=(0.5, 900)))
mats.PALETTE.setdefault("anc_red", dict(color=(0.50, 0.02, 0.02), roughness=0.5))
mats.PALETTE.setdefault("anc_label", dict(color=(0.80, 0.62, 0.05), roughness=0.5))

BS = "anc_black_steel"

# every pipe / hose / cable built by pipe(): (name, path, radius). Used by the free-end audit.
TUBES = []

# brake junction valve on top of the LH footwell: x0, x1, y centre, z0, z1
JX0, JX1, JY, JZ0, JZ1 = 0.440, 0.480, -0.515, 0.941, 0.967

# fan of the engine: the cowl follows the fan axis used by engine.py
def _fan_axis():
    try:
        from . import engine as _eng
        y, z = float(_eng.A_FAN[0]), float(_eng.A_FAN[1])
        return (-y if getattr(_eng, "MIRROR", False) else y), z
    except Exception:
        return 0.020, 0.925


FAN_Y, FAN_Z = _fan_axis()
FAN_R = 0.177                      # blade tip circle of the fan (engine.py)


# --------------------------------------------------------------------------
# local helpers
# --------------------------------------------------------------------------
def fpath(pts, r=0.04, n=8):
    """Polyline with true-arc fillets. Items are (x, y, z) or (x, y, z, r_override).
    Unlike lib.fillet3d a fillet may use a whole leg when the neighbour corner allows."""
    P = [Vector(p[:3]) for p in pts]
    R = [(p[3] if len(p) > 3 else r) for p in pts]
    N = len(P)
    T = [0.0] * N
    A = [0.0] * N
    for i in range(1, N - 1):
        d1 = (P[i - 1] - P[i]).normalized()
        d2 = (P[i + 1] - P[i]).normalized()
        ang = math.acos(max(-1.0, min(1.0, d1.dot(d2))))
        if R[i] <= 0 or ang < 1e-3 or abs(ang - math.pi) < 1e-3:
            continue
        T[i] = R[i] / math.tan(ang / 2)
        A[i] = ang
    for i in range(N - 1):
        L = (P[i + 1] - P[i]).length
        s = T[i] + T[i + 1]
        if s > L * 0.98:
            k = L * 0.98 / s
            T[i] *= k
            T[i + 1] *= k
    out = [P[0]]
    for i in range(1, N - 1):
        if T[i] < 1e-6:
            out.append(P[i])
            continue
        d1 = (P[i - 1] - P[i]).normalized()
        d2 = (P[i + 1] - P[i]).normalized()
        rr = T[i] * math.tan(A[i] / 2)
        c = P[i] + (d1 + d2).normalized() * (rr / math.sin(A[i] / 2))
        vs = P[i] + d1 * T[i] - c
        ve = P[i] + d2 * T[i] - c
        tot = vs.angle(ve)
        axis = vs.cross(ve).normalized()
        steps = max(3, int(n * tot / (math.pi / 2)) + 1)
        for k in range(steps + 1):
            out.append(c + Matrix.Rotation(tot * k / steps, 3, axis) @ vs)
    out.append(P[-1])
    Q = [out[0]]
    for p in out[1:]:
        if (p - Q[-1]).length > 1e-6:
            Q.append(p)
    return Q


def resample(P, step):
    """Points every `step` metres along a polyline; returns (points, arc lengths)."""
    L = [0.0]
    for a, b in zip(P[:-1], P[1:]):
        L.append(L[-1] + (b - a).length)
    tot = L[-1]
    n = max(2, int(round(tot / step)))
    out, ss = [], []
    j = 0
    for k in range(n + 1):
        s = tot * k / n
        while j < len(P) - 2 and L[j + 1] < s:
            j += 1
        seg = L[j + 1] - L[j]
        t = (s - L[j]) / seg if seg > 1e-9 else 0.0
        out.append(P[j].lerp(P[j + 1], t))
        ss.append(s)
    return out, ss


def _frames(P):
    n = len(P)
    tang = [(P[min(i + 1, n - 1)] - P[max(i - 1, 0)]).normalized() for i in range(n)]
    up = Vector((0, 0, 1))
    if abs(tang[0].dot(up)) > 0.9:
        up = Vector((0, 1, 0))
    nrm = (up - tang[0] * up.dot(tang[0])).normalized()
    out = []
    for i in range(n):
        if i > 0:
            ax = tang[i - 1].cross(tang[i])
            if ax.length > 1e-8:
                nrm = Matrix.Rotation(tang[i - 1].angle(tang[i]), 3, ax.normalized()) @ nrm
            nrm = (nrm - tang[i] * nrm.dot(tang[i])).normalized()
        out.append((P[i], nrm.copy(), tang[i].cross(nrm), tang[i]))
    return out


def pipe(name, pts, r, wall=0.003, seg=20, fillet=0.0, n=8, inner_step=1, slash=None, **kw):
    """Hollow tube through points (wall <= 0: solid bar). r may be a per-point list
    (then pts must already be the final path). slash = (direction, amount) shears the
    last ring for an angled cut."""
    if isinstance(r, (list, tuple)):
        P = [Vector(p[:3]) for p in pts]
        rs = list(r)
    else:
        P = fpath(pts, fillet, n) if fillet > 0 else [Vector(p[:3]) for p in pts]
        rs = [r] * len(P)
    N = len(P)
    TUBES.append((name, [tuple(p) for p in P], max(rs)))
    fr = _frames(P)
    bm = bmesh.new()

    def mk(i, rad, sl=False):
        p, nm, bi, t = fr[i]
        vs = []
        for j in range(seg):
            a = 2 * math.pi * j / seg
            off = (nm * math.cos(a) + bi * math.sin(a)) * rad
            q = p + off
            if sl and slash:
                q = q + t * (off.dot(Vector(slash[0]).normalized()) * slash[1])
            vs.append(bm.verts.new(q))
        return vs

    def skin(rings):
        for A_, B_ in zip(rings[:-1], rings[1:]):
            for j in range(seg):
                j2 = (j + 1) % seg
                try:
                    bm.faces.new((A_[j], A_[j2], B_[j2], B_[j]))
                except ValueError:
                    pass

    O = [mk(i, rs[i], i == N - 1) for i in range(N)]
    skin(O)
    if wall > 0:
        rin = min(rs) - wall
        idx = list(range(0, N, inner_step))
        if idx[-1] != N - 1:
            idx.append(N - 1)
        I = [mk(i, rin, i == N - 1) for i in idx]
        skin(I)
        for a_, b_ in ((O[0], I[0]), (O[-1], I[-1])):
            for j in range(seg):
                j2 = (j + 1) % seg
                bm.faces.new((a_[j], a_[j2], b_[j2], b_[j]))
    else:
        bm.faces.new(O[0])
        bm.faces.new(O[-1])
    return lib.obj_from_bm(name, bm, **kw)


def _bm_lathe(bm, prof, M, seg=24, closed=False):
    rings = []
    for r, h in prof:
        if r < 1e-7:
            v = bm.verts.new(M @ Vector((0, 0, h)))
            rings.append([v] * seg)
        else:
            rings.append([bm.verts.new(M @ Vector((r * math.cos(2 * math.pi * j / seg),
                                                   r * math.sin(2 * math.pi * j / seg), h)))
                          for j in range(seg)])
    n = len(rings)
    for i in (range(n) if closed else range(n - 1)):
        A_, B_ = rings[i], rings[(i + 1) % n]
        for j in range(seg):
            j2 = (j + 1) % seg
            vs = []
            for v in (A_[j], A_[j2], B_[j2], B_[j]):
                if v not in vs:
                    vs.append(v)
            if len(vs) >= 3:
                try:
                    bm.faces.new(vs)
                except ValueError:
                    pass
    if not closed:
        for ring_ in (rings[0], rings[-1]):
            if ring_[0] is not ring_[1]:
                try:
                    bm.faces.new(ring_)
                except ValueError:
                    pass


def _bm_box(bm, M, size):
    res = bmesh.ops.create_cube(bm, size=1.0)
    bmesh.ops.transform(bm, matrix=M @ Matrix.Diagonal((*size, 1)), verts=res["verts"])


def _bm_cyl(bm, M, r, depth, seg=6):
    res = bmesh.ops.create_cone(bm, cap_ends=True, segments=seg, radius1=r, radius2=r,
                                depth=depth)
    bmesh.ops.transform(bm, matrix=M, verts=res["verts"])


def clips(name, items, asm, w=0.009):
    """Worm-drive (jubilee) clips. items = [(position, axis, hose radius[, facing]), ...];
    facing = world direction the screw housing should point to (optional)."""
    bm = bmesh.new()
    for k, it in enumerate(items):
        pos, axis, r = it[0], it[1], it[2]
        M0 = lib._axis_matrix(pos, axis)
        ang = 1.1 + 2.3 * k
        if len(it) > 3 and it[3] is not None:
            R3 = M0.to_3x3()
            t = Vector(it[3])
            ang = math.atan2(t.dot(R3 @ Vector((0, 1, 0))), t.dot(R3 @ Vector((1, 0, 0))))
        M = M0 @ Matrix.Rotation(ang, 4, "Z")
        _bm_lathe(bm, [(r - 0.001, -w / 2), (r + 0.0013, -w / 2), (r + 0.0013, w / 2),
                       (r - 0.001, w / 2)], M, 28, closed=True)
        _bm_box(bm, M @ Matrix.Translation((r + 0.0042, 0, 0)), (0.0075, 0.013, w + 0.002))
        _bm_cyl(bm, M @ Matrix.Translation((r + 0.0042, 0.0105, 0))
                @ Matrix.Rotation(math.pi / 2, 4, "X"), 0.0034, 0.008, 6)
    return lib.obj_from_bm(name, bm, mat="zinc", asm=asm, smooth=30)


def hose(name, pts, r, asm, fillet=0.05, mat="rubber_hose", wall=0.004, clip=(1, 1),
         seg=20, off=0.014, clip_face=(None, None)):
    """Smooth rubber hose with a clip at each end."""
    P = fpath(pts, fillet, 10)
    pipe(name, P, r, wall=wall, seg=seg, mat=mat, asm=asm)
    items = []
    if clip[0]:
        d = (P[1] - P[0]).normalized()
        items.append((P[0] + d * off, d, r, clip_face[0]))
    if clip[1]:
        d = (P[-2] - P[-1]).normalized()
        items.append((P[-1] + d * off, d, r, clip_face[1]))
    if items:
        clips(name + "_clips", items, asm, w=0.009 if r > 0.012 else 0.007)
    return P


def corr_hose(name, pts, r, asm, fillet=0.06, pitch=0.014, depth=0.0045, cuff=0.035,
              wall=0.003, seg=22, mat="rubber_hose", clip=(1, 1)):
    """Corrugated (convoluted) hose with plain cuffs and clips at both ends."""
    P0 = fpath(pts, fillet, 12)
    P, ss = resample(P0, pitch / 5)
    L = ss[-1]
    rs = []
    for s in ss:
        if s < cuff or s > L - cuff:
            rs.append(r)
        else:
            rs.append(r - depth * (0.5 - 0.5 * math.cos(2 * math.pi * (s - cuff) / pitch)))
    pipe(name, P, rs, wall=wall, seg=seg, inner_step=4, mat=mat, asm=asm, smooth=80)
    items = []
    if clip[0]:
        d = (P[1] - P[0]).normalized()
        items.append((P[0] + d * 0.015, d, r))
    if clip[1]:
        d = (P[-2] - P[-1]).normalized()
        items.append((P[-1] + d * 0.015, d, r))
    if items:
        clips(name + "_clips", items, asm, w=0.010)
    return P


def stub(name, p0, p1, r, wall=0.003, **kw):
    """Hollow hose spigot with a retaining bead near the free end (p1)."""
    p0, p1 = Vector(p0), Vector(p1)
    L = (p1 - p0).length
    b = min(0.0025, r * 0.18)
    prof = [(r - wall, 0), (r, 0), (r, L - 0.010), (r + b, L - 0.008), (r + b, L - 0.004),
            (r, L - 0.002), (r, L), (r - wall, L)]
    return lib.lathe(name, prof, origin=p0, axis=(p1 - p0), seg=24, closed=True, **kw)


def plate(name, pts, origin, axis, t, holes=(), **kw):
    """Flat plate with outline pts (local x, y), extruded t along `axis` from origin."""
    bm = bmesh.new()
    edges = []
    for loop in [pts] + list(holes):
        vs = [bm.verts.new((p[0], p[1], 0.0)) for p in loop]
        edges += [bm.edges.new((vs[i], vs[(i + 1) % len(vs)])) for i in range(len(vs))]
    bmesh.ops.triangle_fill(bm, use_beauty=True, use_dissolve=False, edges=edges)
    res = bmesh.ops.extrude_face_region(bm, geom=bm.faces[:])
    top = [e for e in res["geom"] if isinstance(e, bmesh.types.BMVert)]
    bmesh.ops.translate(bm, vec=(0, 0, t), verts=top)
    bm.transform(lib._axis_matrix(origin, axis))
    kw.setdefault("bevel", 0.001)
    return lib.obj_from_bm(name, bm, **kw)


def hexhead(name, p, axis, r=0.006, h=0.005, **kw):
    p = Vector(p)
    kw.setdefault("mat", "zinc")
    kw.setdefault("smooth", None)
    return lib.cyl(name, p, p + Vector(axis).normalized() * h, r, seg=6, **kw)


def hexes(name, items, asm, mat="zinc"):
    """Several hex heads / nuts as one part. items = [(pos, axis, r, h), ...]"""
    bm = bmesh.new()
    for pos, axis, r, h in items:
        M = lib._axis_matrix(pos, axis) @ Matrix.Translation((0, 0, h / 2))
        _bm_cyl(bm, M, r, h, 6)
    return lib.obj_from_bm(name, bm, mat=mat, asm=asm, smooth=None)


def line(name, pts, r, asm, mat="rubber_hose", fillet=0.03, seg=10, ferrule=(1, 1), fl=0.014):
    """Solid flexible line (fuel / brake hose) with a crimped metal ferrule at each end."""
    P = fpath(pts, fillet, 10)
    pipe(name, P, r, wall=0, seg=seg, mat=mat, asm=asm)
    bm = bmesh.new()
    for on, a, b in ((ferrule[0], P[0], P[1]), (ferrule[1], P[-1], P[-2])):
        if on:
            d = (b - a).normalized()
            _bm_cyl(bm, lib._axis_matrix(a + d * (fl / 2), d), r + 0.0016, fl, 12)
    if bm.verts:
        lib.obj_from_bm(name + "_ferrules", bm, mat="zinc", asm=asm, smooth=40)
    else:
        bm.free()
    return P


def saddles(name, items, asm, w=0.010, mat="zinc"):
    """P-clips holding a pipe on a panel. items = [(position on the pipe, pipe axis, pipe
    radius, vector from the pipe centre to the panel surface), ...]"""
    bm = bmesh.new()
    for pos, axis, r, to in items:
        pos, ax, to = Vector(pos), Vector(axis).normalized(), Vector(to)
        n = to.normalized()
        d = to.length - 0.0003                  # stop just short of the panel face
        s = ax.cross(n).normalized()
        M = Matrix.Translation(pos) @ Matrix((s, ax, n)).transposed().to_4x4()
        h0 = -(r + 0.0012)
        _bm_box(bm, M @ Matrix.Translation((0, 0, (h0 + d) / 2)), (2 * r + 0.0024, w, d - h0))
        _bm_box(bm, M @ Matrix.Translation((r + 0.006, 0, d - 0.00075)), (0.012, w, 0.0015))
        _bm_cyl(bm, M @ Matrix.Translation((r + 0.0075, 0, d - 0.0025)), 0.003, 0.002, 6)
    return lib.obj_from_bm(name, bm, mat=mat, asm=asm, smooth=None)


def fin_core(name, x0, x1, y0, y1, z0, z1, tubes="Y", tube_pitch=0.0105, fin_pitch=0.0032,
             **kw):
    """Tube-and-fin heat-exchanger matrix: flat tubes + thin fin plates, one mesh."""
    bm = bmesh.new()

    def bx(a0, a1, b0, b1, c0, c1):
        _bm_box(bm, Matrix.Translation(((a0 + a1) / 2, (b0 + b1) / 2, (c0 + c1) / 2)),
                (a1 - a0, b1 - b0, c1 - c0))

    if tubes == "Y":      # tubes run across the car, fins are vertical
        n = max(1, int((z1 - z0) / tube_pitch))
        for k in range(n + 1):
            z = z0 + (z1 - z0) * k / n
            bx(x0 + 0.003, x1 - 0.003, y0, y1, z - 0.0011, z + 0.0011)
        m = max(1, int((y1 - y0) / fin_pitch))
        for k in range(m + 1):
            y = y0 + (y1 - y0) * k / m
            bx(x0, x1, y - 0.0002, y + 0.0002, z0, z1)
    else:                 # tubes vertical, fins horizontal
        n = max(1, int((y1 - y0) / tube_pitch))
        for k in range(n + 1):
            y = y0 + (y1 - y0) * k / n
            bx(x0 + 0.003, x1 - 0.003, y - 0.0011, y + 0.0011, z0, z1)
        m = max(1, int((z1 - z0) / fin_pitch))
        for k in range(m + 1):
            z = z0 + (z1 - z0) * k / m
            bx(x0, x1, y0, y1, z - 0.0002, z + 0.0002)
    kw.setdefault("smooth", None)
    kw.setdefault("mat", "alu")
    return lib.obj_from_bm(name, bm, **kw)


def ellipse(a, b, n=40, cx=0.0, cy=0.0, power=2.0):
    out = []
    for k in range(n):
        t = 2 * math.pi * k / n
        c, s = math.cos(t), math.sin(t)
        out.append((cx + a * math.copysign(abs(c) ** (2 / power), c),
                    cy + b * math.copysign(abs(s) ** (2 / power), s)))
    return out


def star(r0, r1, n, cx=0.0, cy=0.0):
    out = []
    for k in range(2 * n):
        t = math.pi * k / n
        r = r0 if k % 2 == 0 else r1
        out.append((cx + r * math.cos(t), cy + r * math.sin(t)))
    return out


# --------------------------------------------------------------------------
# cooling pack, hoses, expansion tank
# --------------------------------------------------------------------------
def _cooling():
    pack = Asm("anc_cooling_pack", "Cooling pack", G, out=(0, 0, 1), info={
        "Contents": "Radiator, intercooler, oil cooler",
        "Frame": "One common frame",
        "Mounting": "Rubber bushes at bottom and top",
    })
    YT = -0.279          # left radiator tank (both coolant hoses)
    YI = 0.294           # intercooler stubs

    # ---- frame (IPC p.301: 4-7, 12-17) ---------------------------------------
    fr = Asm("anc_rad_frame", "Radiator frame", G, parent=pack, out=(-1, 0, 0),
             info={"Construction": "Top, bottom and two side members",
                  "Material": "Steel"})
    top = lib.prism("rad_frame_top", [(-0.485, 1.064), (-0.485, 1.090), (-0.405, 1.090),
                                      (-0.405, 1.064), (-0.408, 1.064), (-0.408, 1.087),
                                      (-0.482, 1.087), (-0.482, 1.064)],
                    "XZ", -0.360, 0.360, mat=BS, asm=fr, bevel=0.0006)
    lib.boolean_cut(top, [lib.cyl("cut", (-0.445, YT, 1.07), (-0.445, YT, 1.10), 0.017),
                          lib.cyl("cut", (-0.445, -0.08, 1.07), (-0.445, -0.08, 1.10), 0.012),
                          lib.cyl("cut", (-0.445, 0.10, 1.07), (-0.445, 0.10, 1.10), 0.012),
                          # notch for the bonnet striker pin (body.py)
                          lib.box("cut", -0.490, -0.462, -0.014, 0.014, 1.060, 1.100, bevel=0.0)])
    # the bottom member sits between the chassis rails, on the front cross-member
    lib.prism("rad_frame_bottom", [(-0.485, 0.637), (-0.405, 0.637), (-0.405, 0.640),
                                   (-0.482, 0.640), (-0.482, 0.660), (-0.485, 0.660)],
              "XZ", -0.326, 0.326, mat=BS, asm=fr, bevel=0.0006)
    for sy, sn in ((-1, "L"), (1, "R")):
        pts = [(-0.485, sy * 0.345), (-0.485, sy * 0.360), (-0.405, sy * 0.360),
               (-0.405, sy * 0.345), (-0.408, sy * 0.345), (-0.408, sy * 0.357),
               (-0.482, sy * 0.357), (-0.482, sy * 0.345)]
        sd = [lib.prism("s", pts, "XY", 0.661, 1.087, mat=BS, bevel=0.0006),
              lib.box("s", -0.485, -0.405, sy * 0.326, sy * 0.360, 0.6585, 0.6615, mat=BS,
                      bevel=0.0),
              lib.box("s", -0.485, -0.405, sy * 0.326, sy * 0.329, 0.637, 0.6615, mat=BS,
                      bevel=0.0)]
        lib.join(f"rad_frame_side_{sn}", sd, asm=fr)
        # bottom rubber bush + peg, standing on the chassis cross-member
        lib.cyl(f"rad_bush_bottom_{sn}", (-0.465, sy * 0.22, 0.6252), (-0.465, sy * 0.22, 0.637),
                0.018, edge=0.003, mat="rubber", asm=fr)
        # top bracket to the body with rubber bush (13/14/15)
        b1 = lib.box("b", -0.475, -0.415, sy * 0.376, sy * 0.379, 1.020, 1.094, mat=BS,
                     bevel=0.0006)
        b2 = lib.box("b", -0.475, -0.415, sy * 0.376, sy * 0.425, 1.091, 1.094, mat=BS,
                     bevel=0.0006)
        lib.join(f"rad_bracket_top_{sn}", [b1, b2], asm=fr)
        lib.ring(f"rad_bush_top_{sn}", (-0.445, sy * 0.362, 1.050), (-0.445, sy * 0.392, 1.050),
                 0.017, 0.006, mat="rubber", asm=fr)
    hx = []
    for sy in (-1, 1):
        for x in (-0.462, -0.428):
            hx.append(((x, sy * 0.340, 1.090), (0, 0, 1), 0.0055, 0.004))
        hx.append(((-0.445, sy * 0.392, 1.050), (0, sy, 0), 0.006, 0.005))
        for x in (-0.460, -0.430):
            hx.append(((x, sy * 0.405, 1.091), (0, 0, -1), 0.0055, 0.004))
    hexes("rad_frame_screws", hx, fr)

    # ---- radiator (plastic side tanks, both hoses on the left tank) -----------------
    rad = Asm("anc_radiator", "Radiator", G, parent=pack, out=(0, -0.3, 1),
              info={"Top Hose": "From the thermostat housing",
                    "Bottom Hose": "To the water pump"})
    fin_core("radiator_core", -0.470, -0.422, -0.258, 0.196, 0.660, 1.066, tubes="Y", asm=rad)
    tl = [lib.box("t", -0.480, -0.410, -0.298, -0.260, 0.656, 1.070, mat="plastic_black",
                  bevel=0.006, bevel_seg=3)]
    for k in range(6):
        z = 0.745 + 0.045 * k
        tl.append(lib.box("t", -0.412, -0.4075, -0.296, -0.262, z - 0.002, z + 0.002,
                          mat="plastic_black", bevel=0.0))
    tl.append(stub("t", (-0.412, YT, 1.034), (-0.372, YT, 1.034), 0.018, mat="plastic_black"))
    tl.append(stub("t", (-0.412, YT, 0.690), (-0.372, YT, 0.690), 0.0165, wall=0.0025,
                   mat="plastic_black"))
    tl.append(lib.cyl("t", (-0.445, YT, 1.066), (-0.445, YT, 1.074), 0.014,
                      mat="plastic_black"))
    lib.join("radiator_tank_L", tl, asm=rad)
    tr = [lib.box("t", -0.480, -0.410, 0.198, 0.236, 0.656, 1.070, mat="plastic_black",
                  bevel=0.006, bevel_seg=3)]
    for k in range(6):
        z = 0.760 + 0.045 * k
        tr.append(lib.box("t", -0.412, -0.4075, 0.200, 0.234, z - 0.002, z + 0.002,
                          mat="plastic_black", bevel=0.0))
    p_bleed = Vector((-0.412, 0.222, 1.050))
    p_feed = Vector((-0.412, 0.217, 0.712))
    tr.append(stub("t", p_bleed, p_bleed + Vector((0.026, 0, 0)), 0.0055, wall=0.002,
                   mat="plastic_black"))
    tr.append(stub("t", p_feed, p_feed + Vector((0.032, 0, 0)), 0.008, wall=0.002,
                   mat="plastic_black"))
    lib.join("radiator_tank_R", tr, asm=rad)
    hd = [lib.box("h", -0.477, -0.415, -0.2615, -0.257, 0.657, 1.069, mat="alu", bevel=0.001),
          lib.box("h", -0.477, -0.415, 0.195, 0.1995, 0.657, 1.069, mat="alu", bevel=0.001),
          lib.box("h", -0.467, -0.420, -0.258, 0.196, 1.066, 1.0685, mat="alu", bevel=0.0),
          lib.box("h", -0.472, -0.420, -0.258, 0.196, 0.6575, 0.660, mat="alu", bevel=0.0)]
    lib.join("radiator_headers", hd, asm=rad)
    pl = [lib.cyl("p", (-0.445, YT, 1.072), (-0.445, YT, 1.088), 0.011, mat="plastic_black"),
          lib.cyl("p", (-0.445, YT, 1.086), (-0.445, YT, 1.094), 0.0135, seg=6,
                  mat="plastic_black")]
    lib.join("radiator_plug", pl, asm=rad)

    # ---- intercooler (on the manifold / turbocharger side of this engine) -----------
    ic = Asm("anc_intercooler", "Intercooler", G, parent=pack, out=(0, 1, 0.3),
             info={"Type": "Air-to-air",
                   "Purpose": "Cools charge air from the turbo"})
    fin_core("intercooler_core", -0.470, -0.422, 0.245, 0.343, 0.722, 1.003, tubes="Z",
             tube_pitch=0.0115, fin_pitch=0.0036, asm=ic)
    for nm, z0, z1, zs, rs in (("top", 1.003, 1.066, 1.030, 0.026),
                               ("bottom", 0.662, 0.722, 0.692, 0.0185)):
        t = [lib.box("t", -0.480, -0.412, 0.240, 0.348, z0, z1, mat="alu_cast", bevel=0.009,
                     bevel_seg=3),
             stub("t", (-0.414, YI, zs), (-0.372, YI, zs), rs, mat="alu_cast")]
        lib.join(f"intercooler_tank_{nm}", t, asm=ic)
    sp = [lib.box("s", -0.473, -0.419, 0.2415, 0.245, 0.720, 1.005, mat="alu", bevel=0.0),
          lib.box("s", -0.473, -0.419, 0.343, 0.3465, 0.720, 1.005, mat="alu", bevel=0.0)]
    lib.join("intercooler_side_plates", sp, asm=ic)

    # ---- engine oil cooler (on the oil-filter side of this engine) --------------------
    oc = Asm("anc_oil_cooler", "Engine oil cooler", G, parent=pack, out=(0, -1, 0.3),
             info={"Pipes": "Two, to the oil filter adaptor"})
    fin_core("oil_cooler_core", -0.468, -0.424, -0.343, -0.305, 0.730, 1.030, tubes="Z",
             tube_pitch=0.0105, fin_pitch=0.0040, asm=oc)
    t = [lib.box("t", -0.476, -0.416, -0.346, -0.302, 1.030, 1.066, mat="alu", bevel=0.005),
         lib.box("t", -0.476, -0.416, -0.346, -0.302, 0.662, 0.730, mat="alu", bevel=0.005)]
    lib.join("oil_cooler_tanks", t, asm=oc)
    YO = -0.324
    hexes("oil_cooler_unions", [((-0.416, YO, 0.712), (1, 0, 0), 0.0105, 0.014),
                                ((-0.416, YO, 0.680), (1, 0, 0), 0.0105, 0.014)], oc)

    # ---- fan cowl: ring round the engine fan, clipped to the height of the pack ---------
    cw = Asm("anc_fan_cowl", "Fan cowl", G, parent=pack, out=(0.4, 0, 1),
             info={"Purpose": "Ducts radiator air to the fan"})
    rh = FAN_R + 0.014
    outline = lib.fillet2d([(-0.250, 0.652), (0.196, 0.652), (0.196, 1.070), (-0.250, 1.070)],
                           r=0.010, n=4)
    cp = lib.prism("cowl_plate", outline, "YZ", -0.405, -0.4015, mat="plastic_black",
                   bevel=0.0)
    lib.boolean_cut(cp, [lib.cyl("cut", (-0.42, FAN_Y, FAN_Z), (-0.39, FAN_Y, FAN_Z), rh,
                                 seg=96)])
    cr = lib.ring("cowl_ring", (-0.405, FAN_Y, FAN_Z), (-0.347, FAN_Y, FAN_Z), rh + 0.0035, rh,
                  seg=96, mat="plastic_black")
    lib.boolean_cut(cr, [lib.box("cut", -0.42, -0.33, -0.40, 0.40, 0.50, 0.652, bevel=0.0),
                         lib.box("cut", -0.42, -0.33, -0.40, 0.40, 1.098, 1.30, bevel=0.0)])
    ribs = [lib.box("r", -0.4015, -0.392, -0.250, -0.246, 0.662, 1.060, mat="plastic_black",
                    bevel=0.0),
            lib.box("r", -0.4015, -0.392, -0.240, 0.186, 0.652, 0.656, mat="plastic_black",
                    bevel=0.0)]
    lib.join("fan_cowl", [cp, cr] + ribs, asm=cw)
    ck = bmesh.new()
    for y in (-0.20, -0.03, 0.14):
        _bm_box(ck, Matrix.Translation((-0.404, y, 0.654)), (0.008, 0.018, 0.010))
    lib.obj_from_bm("cowl_edge_clips", ck, mat="zinc", asm=cw, smooth=None)

    # ---- coolant hoses --------------------------------------------------------------
    hs = Asm("anc_cooling_hoses", "Coolant and intercooler hoses", G, out=(0, 0, 1))
    a = Asm("anc_hose_top", "Radiator top hose", G, parent=hs, out=(0, 0, 1),
            info={"Connects": "Thermostat housing to radiator"})
    te = Vector(S.P_THERMOSTAT_OUT) + Vector((0.002, 0.002, 0.001))     # end of the elbow
    td = Vector((-0.593, -0.805, -0.064)).normalized()                  # its direction
    hose("hose_rad_top", [tuple(te - td * 0.024), (-0.287, -0.066, 1.086),
                          (-0.304, -0.135, 1.098), (-0.325, -0.190, 1.083),
                          (-0.348, YT, 1.034), (-0.405, YT, 1.034)], 0.022, a, fillet=0.045,
         clip_face=(None, (0, -1, 0)))
    a = Asm("anc_hose_bottom", "Radiator bottom hose", G, parent=hs, out=(0, -0.3, -1),
            info={"Connects": "Radiator to water pump"})
    we = Vector(S.P_WATER_PUMP_IN) + Vector((-0.004, 0.0, 0.002))       # end of the pump inlet
    wd = Vector((0.0, -0.045, -0.053)).normalized()
    # leaves the pump inlet, turns forward through the open part of the belt loop and
    # runs down to the left tank in the gap between the fan blades and the belt
    q1 = we + wd * 0.030
    hose("hose_rad_bottom", [(-0.405, YT, 0.690), (-0.301, YT, 0.690, 0.045),
                             (-0.301, q1.y, q1.z, 0.040), (q1.x, q1.y, q1.z, 0.031),
                             tuple(we - wd * 0.022)], 0.0195, a, fillet=0.04, wall=0.003,
         clip_face=((0, -1, 0), (-1, 0, 0)))

    # ---- charge-air plumbing ----------------------------------------------------------
    a = Asm("anc_hose_ic_out", "Intercooler hose, intercooler to inlet manifold", G, parent=hs,
            out=(0, 0.3, 1))
    mx, my, mz = S.P_INLET_MANIFOLD
    hose("hose_ic_manifold", [(-0.405, YI, 1.030), (-0.335, YI, 1.030),
                              (-0.215, my + 0.0025, mz + 0.008),
                              (mx + 0.030, my + 0.0025, mz + 0.008)], 0.030, a, fillet=0.06,
         seg=24)

    a = Asm("anc_ic_pipe", "Intercooler pipe, turbocharger to intercooler", G, parent=hs,
            out=(0, 1, 0), info={"Construction": "Metal pipe with rubber hoses"})
    ce = Vector(S.P_TURBO_AIR_OUT)                                      # compressor outlet
    cd = Vector((-0.80, 0.55, 0.05)).normalized()
    hose("hose_ic_turbo", [tuple(ce - cd * 0.004), tuple(ce + cd * 0.062)], 0.0215, a,
         wall=0.0025, seg=24, off=0.008, clip_face=((0.3, 1, 0.6), None))
    ipts = [tuple(ce + cd * 0.028), tuple(ce + cd * 0.146), (-0.085, 0.340, 0.965),
            (-0.300, YI, 0.692), (-0.352, YI, 0.692)]
    pipe("ic_pipe", ipts, 0.0185, wall=0.002, seg=24, fillet=0.045, n=10, mat="alu", asm=a)
    hose("hose_ic_lower", [(-0.405, YI, 0.692), (-0.326, YI, 0.692)], 0.0225, a, seg=24)
    # P-clip on a strip standing on the right chassis rail
    pa, pb = Vector(ipts[2]), Vector(ipts[3])
    pc = pa.lerp(pb, 0.62)
    pd = (pb - pa).normalized()
    br = [lib.ring("b", pc - pd * 0.008, pc + pd * 0.008, 0.0215, 0.0183, seg=28, mat="rubber"),
          lib.ring("b", pc - pd * 0.007, pc + pd * 0.007, 0.0230, 0.0213, seg=28, mat="zinc"),
          lib.box("b", pc.x - 0.008, pc.x + 0.008, pc.y + 0.020, 0.3385, pc.z - 0.0015,
                  pc.z + 0.0015, mat="zinc", bevel=0.0),
          lib.box("b", pc.x - 0.008, pc.x + 0.008, 0.3355, 0.3385, 0.6555, pc.z + 0.0015,
                  mat="zinc", bevel=0.0),
          lib.box("b", pc.x - 0.008, pc.x + 0.008, 0.3355, 0.372, 0.6555, 0.6585, mat="zinc",
                  bevel=0.0),
          hexhead("b", (pc.x, 0.358, 0.6585), (0, 0, 1), 0.0065, 0.005)]
    lib.join("ic_pipe_bracket", br, asm=a)

    # ---- oil cooler pipes to the oil-filter adaptor -----------------------------------
    a = Asm("anc_oil_pipes", "Oil cooler pipes", G, parent=hs, out=(0, -1, -0.4),
            info={"Connect": "Oil filter adaptor to the cooler"})
    # the adaptor unions sit in a pocket between the adaptor and the front flange of the
    # block: the pipes come in from the left side and end on the union tips
    # (kept inboard of the steering box)
    runs = (("feed", [(-0.402, YO, 0.712), (-0.376, YO, 0.712, 0.012),
                      (-0.340, -0.306, 0.742, 0.015), (-0.089, -0.306, 0.742, 0.020),
                      (-0.089, -0.148, 0.742)], -0.306, 0.742),
            ("return", [(-0.402, YO, 0.680), (-0.376, YO, 0.680, 0.012),
                        (-0.340, -0.314, 0.700, 0.015), (-0.100, -0.314, 0.700, 0.020),
                        (-0.100, -0.160, 0.700, 0.012), (-0.090, -0.135, 0.722, 0.008),
                        (-0.089, -0.125, 0.733)], -0.314, 0.700))
    for nm, pts, yy, zz in runs:
        pipe(f"oil_pipe_{nm}", pts, 0.0055, wall=0, seg=12, fillet=0.03, mat="steel", asm=a)
        pe, pq = Vector(pts[-1][:3]), Vector(pts[-2][:3])
        pn = (pq - pe).normalized()
        fl = [lib.cyl("f", (-0.255, yy, zz), (-0.160, yy, zz), 0.0098, seg=16,
                      mat="rubber_hose"),
              lib.cyl("f", (-0.262, yy, zz), (-0.246, yy, zz), 0.0112, seg=16, mat="zinc"),
              lib.cyl("f", (-0.169, yy, zz), (-0.153, yy, zz), 0.0112, seg=16, mat="zinc"),
              lib.cyl("f", pe + pn * 0.004, pe + pn * 0.012, 0.0080, seg=6, mat="zinc")]
        lib.join(f"oil_pipe_flex_{nm}", fl, asm=a)

    # ---- expansion tank (IPC p.309) -----------------------------------------------
    et = Asm("anc_expansion_tank", "Expansion tank", G, out=(0, -0.3, 1), info={
        "Cap Valve": "15 psi (≈1 bar)",
        "Location": "Engine bay inner wing, RH",
    })
    tx = -0.140                                      # front face of the tank
    tk = [lib.box("t", tx, tx + 0.200, 0.442, 0.552, 0.958, 1.075, mat="plastic_white",
                  bevel=0.016, bevel_seg=4),
          lib.box("t", tx - 0.004, tx + 0.204, 0.439, 0.5522, 1.012, 1.018,
                  mat="plastic_white", bevel=0.001),
          lib.cyl("t", (tx + 0.145, 0.497, 1.070), (tx + 0.145, 0.497, 1.096), 0.022,
                  mat="plastic_white"),
          stub("t", (tx + 0.003, 0.502, 1.050), (tx - 0.024, 0.502, 1.050), 0.0055, wall=0.002,
               mat="plastic_white"),
          stub("t", (tx + 0.003, 0.512, 0.976), (tx - 0.028, 0.512, 0.976), 0.008, wall=0.002,
               mat="plastic_white")]
    lib.join("expansion_tank", tk, asm=et)
    cap = Asm("anc_expansion_cap", "Expansion tank cap", G, parent=et, out=(0, 0, 1))
    lib.prism("expansion_cap", star(0.029, 0.0265, 10, tx + 0.145, 0.497), "XY", 1.090, 1.114,
              mat="plastic_black", asm=cap, bevel=0.002)
    bk = [lib.box("b", tx + 0.150, tx + 0.180, 0.5525, 0.5555, 0.940, 1.012, mat=BS, bevel=0.0),
          lib.box("b", tx + 0.065, tx + 0.195, 0.5525, 0.5555, 0.990, 1.012, mat=BS, bevel=0.0),
          hexhead("b", (tx + 0.165, 0.5525, 0.948), (0, -1, 0), 0.006, 0.004)]
    lib.join("expansion_bracket", bk, asm=et)
    a = Asm("anc_exp_hose_bleed", "Radiator bleed hose", G, parent=et, out=(0, 0, 1))
    hose("hose_exp_bleed", [tuple(p_bleed + Vector((0.004, 0, 0))), (-0.374, 0.222, 1.050),
                            (-0.345, 0.238, 1.086), (-0.300, 0.400, 1.086),
                            (-0.240, 0.502, 1.050), (tx - 0.001, 0.502, 1.050)], 0.0085, a,
         fillet=0.03, wall=0.003, seg=12, off=0.009)
    a = Asm("anc_exp_hose_feed", "Expansion tank feed hose", G, parent=et, out=(0, 0.5, 0.6))
    # over the lower intercooler hose, then outboard of the intercooler pipe
    hose("hose_exp_feed", [tuple(p_feed + Vector((0.006, 0, 0))), (-0.374, 0.217, 0.712, 0.014),
                           (-0.366, 0.252, 0.747, 0.018), (-0.366, 0.352, 0.747, 0.022),
                           (-0.300, 0.388, 0.750), (-0.235, 0.420, 0.760),
                           (-0.215, 0.512, 0.900, 0.030), (-0.215, 0.512, 0.976, 0.025),
                           (tx - 0.001, 0.512, 0.976)], 0.0115, a, fillet=0.04, wall=0.0035,
         seg=14, off=0.010)


# --------------------------------------------------------------------------
# air cleaner and its hoses
# --------------------------------------------------------------------------
def _air():
    # 300Tdi layout: canister on the RH inner wing behind the expansion tank, lid forward,
    # raw air from the RH wing, outlet spigot on the inboard side facing the turbocharger
    cx, cy, cz = 0.268, 0.455, 1.005
    R = 0.085
    x0, x1 = cx - 0.150, cx + 0.150
    ac = Asm("anc_air_cleaner", "Air cleaner", G, out=(0, 0.2, 1), info={
        "Type": "Dry, replaceable paper element",
        "Location": "Engine bay, RH side",
    })
    # canister body, closed at the rear, with the outlet spigot on its inboard side
    body = Asm("anc_ac_canister", "Air cleaner body", G, parent=ac, out=(1, 0, 0))
    xb = x0 + 0.060
    Lb = x1 - xb
    xs_out, zs_out = x1 - 0.045, cz - 0.020           # outlet spigot axis (along Y)
    ys_out = cy - R - 0.032                           # its free end
    prof = [(R, 0), (R, Lb - 0.010), (R - 0.010, Lb), (0.0, Lb), (0.0, Lb - 0.003),
            (R - 0.012, Lb - 0.003), (R - 0.003, Lb - 0.012), (R - 0.003, 0)]
    spig = lib.lathe("c", [(0.0280, 0.0), (0.0310, 0.0), (0.0310, 0.004), (0.0335, 0.006),
                           (0.0335, 0.010), (0.0310, 0.012), (0.0310, 0.047), (0.0280, 0.047)],
                     origin=(xs_out, ys_out, zs_out), axis=(0, 1, 0), seg=32, closed=True,
                     mat=BS)
    b = [lib.lathe("c", prof, origin=(xb, cy, cz), axis=(1, 0, 0), seg=64, closed=True, mat=BS),
         spig,
         stub("c", (xb + 0.035, cy + 0.055, cz + 0.053), (xb + 0.035, cy + 0.086, cz + 0.053),
              0.030, mat=BS)]
    lib.join("ac_canister", b, asm=body)
    # lid with wing nut, clips and dump valve
    lid = Asm("anc_ac_lid", "Air cleaner cover", G, parent=ac, out=(-1, 0, 0),
              info={"Fixing": "Clips and wing nut"})
    lp = [(0, 0.006), (0.050, 0.006), (0.064, 0.0), (R - 0.006, 0.0), (R + 0.003, 0.008),
          (R + 0.003, 0.072), (R + 0.0006, 0.072), (R + 0.0006, 0.010), (0.060, 0.004),
          (0, 0.010)]
    lib.lathe("ac_lid", lp, origin=(x0, cy, cz), axis=(1, 0, 0), seg=64, closed=True, mat=BS,
              asm=lid)
    wn = [lib.cyl("w", (x0 - 0.004, cy, cz), (x0 + 0.008, cy, cz), 0.007, seg=12, mat="zinc"),
          lib.box("w", x0 - 0.010, x0 + 0.002, cy - 0.019, cy + 0.019, cz - 0.0015, cz + 0.0015,
                  mat="zinc", bevel=0.0008)]
    lib.join("ac_wing_nut", wn, asm=lid)
    ck = bmesh.new()
    for ang in (90, 210, 330):
        M = (Matrix.Translation((x0 + 0.072, cy, cz)) @ Matrix.Rotation(math.radians(ang), 4, "X")
             @ Matrix.Translation((0, R + 0.005, 0)))
        _bm_box(ck, M @ Matrix.Translation((0.0, 0, 0)), (0.046, 0.004, 0.016))
        _bm_box(ck, M @ Matrix.Translation((-0.020, -0.002, 0)), (0.006, 0.008, 0.020))
        _bm_box(ck, M @ Matrix.Translation((0.020, -0.002, 0)), (0.008, 0.008, 0.022))
    lib.obj_from_bm("ac_lid_clips", ck, mat="zinc", asm=lid, bevel=0.0008, bevel_seg=1)
    lib.cone("ac_dump_valve", (x0 + 0.032, cy, cz - R), (x0 + 0.032, cy, cz - R - 0.030), 0.013,
             0.008, seg=16, mat="rubber", asm=lid)
    # paper element
    el = Asm("anc_ac_element", "Air cleaner element", G, parent=ac, out=(-1, 0, 0),
             info={"Material": "Pleated paper"})
    lib.prism("ac_element_paper", star(0.069, 0.060, 54, cy, cz), "YZ", xb + 0.022, x1 - 0.022,
              holes=[lib.circle2d(cy, cz, 0.040, 32)], mat="anc_paper", asm=el, bevel=0.0,
              smooth=None)
    ec = [lib.ring("e", (xb + 0.016, cy, cz), (xb + 0.024, cy, cz), 0.071, 0.038, seg=48,
                   mat="rubber"),
          lib.ring("e", (x1 - 0.024, cy, cz), (x1 - 0.016, cy, cz), 0.071, 0.030, seg=48,
                   mat="rubber")]
    lib.join("ac_element_end_caps", ec, asm=el)
    # cradle on the inner wing + two straps (IPC p.292)
    cr = Asm("anc_ac_cradle", "Air cleaner bracket and clamps", G, parent=ac,
             out=(0, 1, 0))
    lib.box("ac_cradle_plate", cx - 0.015, cx + 0.080, 0.5525, 0.5555, 0.935, 1.060, mat=BS,
            asm=cr, bevel=0.0008)
    rb = []
    for k, xs in enumerate((cx, cx + 0.062)):
        st = [lib.ring("s", (xs - 0.010, cy, cz), (xs + 0.010, cy, cz), R + 0.0022, R + 0.0003,
                       seg=64, mat="zinc"),
              lib.box("s", xs - 0.010, xs + 0.010, cy + 0.004, cy + 0.007, cz + R, cz + R + 0.018,
                      mat="zinc", bevel=0.0),
              lib.box("s", xs - 0.010, xs + 0.010, cy - 0.007, cy - 0.004, cz + R, cz + R + 0.018,
                      mat="zinc", bevel=0.0),
              hexhead("s", (xs, cy + 0.007, cz + R + 0.010), (0, 1, 0), 0.005, 0.004)]
        lib.join(f"ac_strap_{k + 1}", st, asm=cr)
        for dz in (-0.030, 0.030):
            rb.append(lib.cyl("r", (xs, 0.5525, cz + dz),
                              (xs, cy + math.sqrt(R * R - dz * dz) - 0.001, cz + dz), 0.011,
                              seg=16, mat="rubber"))
    lib.join("ac_mount_rubbers", rb, asm=cr)
    # raw-air hose to the intake in the side of the RH wing
    a = Asm("anc_ac_hose_raw", "Air intake hose", G, parent=ac, out=(0, 1, 0.3),
            info={"Source": "Side of the RH wing"})
    corr_hose("hose_air_raw", [(xb + 0.035, cy + 0.066, cz + 0.053),
                               (xb + 0.035, 0.5545, cz + 0.053)], 0.034, a, cuff=0.012,
              pitch=0.008, clip=(1, 0))
    # clean-air hose: leaves the compressor inlet rearwards and turns out to the canister
    a = Asm("anc_ac_hose_clean", "Corrugated hose to turbocharger", G, parent=ac,
            out=(0.3, 0, 1))
    ti = Vector(S.P_TURBO_AIR_IN)                    # compressor inlet neck (engine.py)
    tn = (Vector((0.38, 0.25, 0.975)) - ti).normalized()
    tc = ti + tn * ((xs_out - ti.x) / tn.x)          # where the neck axis meets the spigot's X
    corr_hose("hose_air_clean", [tuple(ti - tn * 0.010), (xs_out, tc.y, tc.z + 0.004),
                                 (xs_out, ys_out + 0.016, zs_out)], 0.034, a, fillet=0.050,
              depth=0.004)


# --------------------------------------------------------------------------
# exhaust
# --------------------------------------------------------------------------
PIPE_R = 0.025


def _oval_flange(name, x, y, z, t, asm):
    """2-bolt flange facing +X at x (plate spans x .. x+t)."""
    return plate(name, ellipse(0.055, 0.033, 40, power=2.3), (x, y, z), (1, 0, 0), t,
                 holes=[lib.circle2d(0, 0, 0.0235, 24), lib.circle2d(0.041, 0, 0.0055, 10),
                        lib.circle2d(-0.041, 0, 0.0055, 10)], mat="exhaust", asm=asm)


def _joint(tag, x, y, z, asm_front, asm_rear):
    _oval_flange(f"exh_flange_{tag}_front", x - 0.008, y, z, 0.008, asm_front)
    _oval_flange(f"exh_flange_{tag}_rear", x, y, z, 0.008, asm_rear)
    hx = []
    for dz in (-0.041, 0.041):
        hx.append(((x - 0.008, y, z + dz), (-1, 0, 0), 0.0075, 0.006))
        hx.append(((x + 0.008, y, z + dz), (1, 0, 0), 0.0075, 0.007))
        hx.append(((x + 0.008, y, z + dz), (1, 0, 0), 0.004, 0.013))
    hexes(f"exh_joint_bolts_{tag}", hx, asm_rear)


def _rubber_block(name, x0, x1, yc, zc, asm):
    out = lib.rect2d(yc - 0.018, yc + 0.018, zc - 0.029, zc + 0.029, r=0.009, n=4)
    return lib.prism(name, out, "YZ", x0, x1,
                     holes=[lib.circle2d(yc, zc + 0.014, 0.0055, 12),
                            lib.circle2d(yc, zc - 0.014, 0.0055, 12)],
                     mat="rubber", asm=asm, bevel=0.002)


EXH_FL = Vector(S.P_TURBO_EXH_OUT) + Vector((-0.002, 0.002, 0.003))   # turbo elbow flange face
EXH_DN = Vector((0.023, 0.0, -0.042)).normalized()                     # and its axis (engine.py)
EXH_DOWN = [tuple(EXH_FL + EXH_DN * 0.0034), tuple(EXH_FL + EXH_DN * 0.095),
            (0.445, 0.290, 0.530), (0.800, 0.290, 0.530)]
EXH_INTER = [(0.800, 0.290, 0.530), (1.250, 0.290, 0.530), (1.450, 0.290, 0.500),
             (1.515, 0.290, 0.500)]
EXH_SIL = dict(x0=1.560, x1=1.980, y=0.260, z=0.490, a=0.065, b=0.0525)
EXH_TAIL = [(2.020, 0.262, 0.490), (2.100, 0.265, 0.497), (2.240, 0.270, 0.630),
            (2.500, 0.270, 0.630), (2.680, 0.290, 0.500), (2.800, 0.330, 0.480),
            (2.878, 0.420, 0.480), (2.878, 0.800, 0.480)]      # out behind the mudflap


def _exhaust():
    ex = Asm("anc_exhaust", "Exhaust system", G, out=(0, 0, -1), info={
        "Routing": "Along the RH side",
        "Mounting": "Rubber mountings",
    })
    # ---- downpipe ---------------------------------------------------------------
    dp = Asm("anc_exh_downpipe", "Front pipe (downpipe)", G, parent=ex, out=(0, 0, -1),
             info={"Fixing": "3-stud flange to the turbocharger",
                   "Feature": "Flexible corrugated section"})
    E0, a0 = EXH_FL, EXH_DN
    pipe("exh_downpipe", EXH_DOWN, PIPE_R, wall=0.002, seg=24, fillet=0.07, n=10,
         mat="exhaust", asm=dp)
    lobes = [math.radians(a) for a in (0, 120, 240)]          # as the studs of the turbo elbow
    tri = lib.fillet2d([(0.060 * math.cos(a), 0.060 * math.sin(a)) for a in lobes], r=0.014, n=5)
    studs = [lib.circle2d(0.031 * math.cos(a), 0.031 * math.sin(a), 0.0048, 10) for a in lobes]
    plate("exh_gasket_turbo", tri, E0 + a0 * 0.0022, a0, 0.0012,
          holes=[lib.circle2d(0, 0, 0.0215, 24)] + studs, mat="copper", asm=dp, bevel=0.0)
    plate("exh_flange_turbo", tri, E0 + a0 * 0.0034, a0, 0.007,
          holes=[lib.circle2d(0, 0, 0.0235, 24)] + studs, mat="exhaust", asm=dp)
    lib.bolt_circle("exh_flange_nuts", E0 + a0 * 0.0104, a0, 0.031, 3, 0.0065, 0.0055,
                    phase=0.0, mat="copper", asm=dp)
    fp = [(0.0245, 0), (0.0290, 0), (0.0290, 0.016)]
    nb = 14
    for k in range(nb):
        h = 0.018 + 0.008 * k
        fp += [(0.0300, h), (0.0345, h + 0.002), (0.0345, h + 0.005), (0.0300, h + 0.007)]
    hL = 0.018 + 0.008 * nb
    fp += [(0.0290, hL + 0.002), (0.0290, hL + 0.018), (0.0245, hL + 0.018)]
    lib.lathe("exh_flex_section", fp, origin=(0.515, 0.290, 0.530), axis=(1, 0, 0), seg=40,
              closed=True, mat="anc_braid", asm=dp, smooth=80)
    # ---- intermediate pipe --------------------------------------------------------
    ip = Asm("anc_exh_inter", "Intermediate pipe", G, parent=ex, out=(0, 0, -1))
    pipe("exh_inter_pipe", EXH_INTER, PIPE_R, wall=0.002, seg=24, fillet=0.12, n=10,
         mat="exhaust", asm=ip)
    _joint("A", 0.800, 0.290, 0.530, dp, ip)
    # ---- silencer -------------------------------------------------------------------
    sl = Asm("anc_exh_silencer", "Silencer", G, parent=ex, out=(0, 0, -1),
             info={"Shape": "Oval, flanged inlet and outlet"})
    s = EXH_SIL

    def ov(x, k):
        return [(x, s["y"] + y, s["z"] + z) for (y, z) in ellipse(s["a"] * k, s["b"] * k, 44,
                                                                  power=2.5)]
    x0, x1 = s["x0"], s["x1"]
    secs = [ov(x0, 0.40), ov(x0 + 0.004, 0.78), ov(x0 + 0.011, 0.955), ov(x0 + 0.013, 1.035),
            ov(x0 + 0.021, 1.035), ov(x0 + 0.022, 1.0), ov(x1 - 0.022, 1.0),
            ov(x1 - 0.021, 1.035), ov(x1 - 0.013, 1.035), ov(x1 - 0.011, 0.955),
            ov(x1 - 0.004, 0.78), ov(x1, 0.40)]
    sb = [lib.loft("s", secs, cap=True, mat="exhaust"),
          lib.box("s", x0 + 0.022, x1 - 0.022, s["y"] - 0.005, s["y"] + 0.005,
                  s["z"] + s["b"] - 0.001, s["z"] + s["b"] + 0.004, mat="exhaust", bevel=0.001),
          pipe("s", [(1.515, 0.290, 0.500), (x0 + 0.012, 0.290, 0.500)], PIPE_R, wall=0.002,
               seg=24, mat="exhaust"),
          pipe("s", [(x1 - 0.012, 0.262, 0.490), (2.020, 0.262, 0.490)], PIPE_R, wall=0.002,
               seg=24, mat="exhaust")]
    lib.join("exh_silencer", sb, asm=sl)
    _joint("B", 1.515, 0.290, 0.500, ip, sl)
    # ---- tail pipe ------------------------------------------------------------------
    tp = Asm("anc_exh_tailpipe", "Tail pipe", G, parent=ex, out=(0, 0.3, -1),
             info={"Routing": "Over the rear axle",
                   "Outlet": "Behind the RH rear wheel"})
    pipe("exh_tailpipe", EXH_TAIL, PIPE_R, wall=0.002, seg=24, fillet=0.08, n=10,
         slash=((1, 0, 0), 0.9), mat="exhaust", asm=tp)
    _joint("C", 2.020, 0.262, 0.490, sl, tp)

    # ---- hangers ----------------------------------------------------------------------
    yi = S.Y_RAIL - S.RAIL_W / 2
    # 1: intermediate pipe to the inside of the right rail
    h = Asm("anc_exh_hanger_1", "Exhaust hanger, intermediate pipe", G, parent=ex, out=(0, -0.3, 1),
            info={"Type": "Rubber mounting on two pins"})
    b = [lib.box("b", 1.160, 1.240, yi - 0.0045, yi - 0.0005, 0.575, 0.645, mat="paint_chassis",
                 bevel=0.001),
         lib.box("b", 1.222, 1.228, 0.290, yi - 0.003, 0.603, 0.615, mat="paint_chassis",
                 bevel=0.001),
         lib.cyl("b", (1.170, 0.290, 0.609), (1.228, 0.290, 0.609), 0.005, seg=12,
                 mat="paint_chassis")]
    lib.join("exh_hanger1_bracket", b, asm=h)
    hexes("exh_hanger1_bolts", [((1.180, yi - 0.0045, 0.625), (0, -1, 0), 0.007, 0.005),
                                ((1.205, yi - 0.0045, 0.590), (0, -1, 0), 0.007, 0.005)], h)
    _rubber_block("exh_hanger1_rubber", 1.189, 1.211, 0.290, 0.595, h)
    lib.tube("exh_hanger1_rod", [(1.216, 0.290, 0.581), (1.168, 0.290, 0.581),
                                 (1.168, 0.290, 0.553)], 0.005, seg=12, fillet=0.010,
             mat="exhaust", asm=h)
    # 2: tail pipe just behind the silencer, to the inside of the right rail
    h = Asm("anc_exh_hanger_2", "Exhaust hanger, silencer", G, parent=ex, out=(0, -0.3, 1),
            info={"Type": "Rubber mounting on two pins"})
    b = [lib.box("b", 2.030, 2.110, yi - 0.0045, yi - 0.0005, 0.600, 0.670, mat="paint_chassis",
                 bevel=0.001),
         lib.box("b", 2.092, 2.098, 0.296, yi - 0.004, 0.616, 0.628, mat="paint_chassis",
                 bevel=0.001),
         lib.cyl("b", (2.040, 0.296, 0.622), (2.098, 0.296, 0.622), 0.005, seg=12,
                 mat="paint_chassis")]
    lib.join("exh_hanger2_bracket", b, asm=h)
    hexes("exh_hanger2_bolts", [((2.050, yi - 0.0045, 0.652), (0, -1, 0), 0.007, 0.005),
                                ((2.075, yi - 0.0045, 0.614), (0, -1, 0), 0.007, 0.005)], h)
    _rubber_block("exh_hanger2_rubber", 2.059, 2.081, 0.296, 0.608, h)
    lib.tube("exh_hanger2_rod", [(2.086, 0.296, 0.594), (2.046, 0.296, 0.594),
                                 (2.046, 0.270, 0.515)], 0.005, seg=12, fillet=0.010,
             mat="exhaust", asm=h)
    # 3: tail pipe under the right rail behind the axle
    h = Asm("anc_exh_hanger_3", "Exhaust hanger, tail pipe", G, parent=ex, out=(0, 0, 1),
            info={"Type": "Rubber mounting on two pins"})
    b = [lib.box("b", 2.720, 2.800, 0.345, 0.395, 0.5735, 0.5795, mat="paint_chassis",
                 bevel=0.001),
         lib.box("b", 2.781, 2.786, 0.355, 0.383, 0.546, 0.575, mat="paint_chassis",
                 bevel=0.001),
         lib.cyl("b", (2.740, 0.369, 0.559), (2.786, 0.369, 0.559), 0.005, seg=12,
                 mat="paint_chassis")]
    lib.join("exh_hanger3_bracket", b, asm=h)
    hexes("exh_hanger3_bolts", [((2.735, 0.370, 0.574), (0, 0, -1), 0.007, 0.005)], h)
    _rubber_block("exh_hanger3_rubber", 2.749, 2.771, 0.369, 0.545, h)
    lib.tube("exh_hanger3_rod", [(2.776, 0.369, 0.531), (2.734, 0.369, 0.531),
                                 (2.734, 0.330, 0.5055)], 0.005, seg=12, fillet=0.010,
             mat="exhaust", asm=h)


# --------------------------------------------------------------------------
# battery
# --------------------------------------------------------------------------
def _battery():
    bx, by, bz = S.P_BATTERY
    x0, x1 = bx - 0.150, bx + 0.150
    y0, y1 = by - 0.0875, by + 0.0875
    z0 = bz - 0.100
    bt = Asm("anc_battery", "Battery", G, out=(0, 0, 1), info={
        "Voltage": "12 V",
        "Location": "Under the LH seat",
    })
    c = [lib.box("c", x0, x1, y0, y1, z0, z0 + 0.172, mat="plastic_black", bevel=0.005,
                 bevel_seg=3),
         lib.box("c", x0 - 0.002, x1 + 0.002, y0 - 0.002, y1 + 0.002, z0 + 0.168, z0 + 0.190,
                 mat="plastic_black", bevel=0.004, bevel_seg=3),
         lib.box("c", x0 + 0.02, x1 - 0.02, by - 0.030, by + 0.030, z0 + 0.188, z0 + 0.194,
                 mat="plastic_black", bevel=0.002)]
    for k in range(5):
        x = x0 + 0.05 * (k + 1)
        c.append(lib.box("c", x - 0.0015, x + 0.0015, y0 - 0.0015, y1 + 0.0015, z0 + 0.02,
                         z0 + 0.160, mat="plastic_black", bevel=0.0))
    lib.join("battery_case", c, asm=bt)
    lib.box("battery_label", bx - 0.09, bx + 0.09, y0 - 0.0006, y0 + 0.001, z0 + 0.06, z0 + 0.13,
            mat="anc_label", asm=bt, bevel=0.0)
    cb = bmesh.new()
    for k in range(6):
        x = bx + 0.045 * (k - 2.5)
        _bm_cyl(cb, Matrix.Translation((x, by, z0 + 0.197)), 0.0105, 0.008, 20)
        _bm_box(cb, Matrix.Translation((x, by, z0 + 0.2015)), (0.012, 0.003, 0.002))
    lib.obj_from_bm("battery_caps", cb, mat="plastic_white", asm=bt, smooth=40)
    ty = by + 0.055
    tpos = {"pos": (x0 + 0.035, ty), "neg": (x1 - 0.035, ty)}
    for nm, (tx, tyy) in tpos.items():
        lib.cone(f"battery_terminal_{nm}", (tx, tyy, z0 + 0.188), (tx, tyy, z0 + 0.210),
                 0.0098 if nm == "pos" else 0.009, 0.0088 if nm == "pos" else 0.008, seg=20,
                 mat="anc_lead", asm=bt)
    # tray, clamp bar, J-bolts
    tr = Asm("anc_battery_tray", "Battery tray", G, parent=bt, out=(0, 0, -1))
    t = [lib.box("t", x0 - 0.010, x1 + 0.010, y0 - 0.010, y1 + 0.010, z0 - 0.004, z0, mat=BS,
                 bevel=0.001),
         lib.box("t", x0 - 0.010, x0 - 0.007, y0 - 0.010, y1 + 0.010, z0 - 0.004, z0 + 0.016,
                 mat=BS, bevel=0.0),
         lib.box("t", x1 + 0.007, x1 + 0.010, y0 - 0.010, y1 + 0.010, z0 - 0.004, z0 + 0.016,
                 mat=BS, bevel=0.0),
         lib.box("t", x0 + 0.030, x0 + 0.055, y0 - 0.010, y1 + 0.010, z0 - 0.015, z0 - 0.004,
                 mat=BS, bevel=0.001),
         lib.box("t", x1 - 0.055, x1 - 0.030, y0 - 0.010, y1 + 0.010, z0 - 0.015, z0 - 0.004,
                 mat=BS, bevel=0.001)]
    lib.join("battery_tray", t, asm=tr)
    cl = Asm("anc_battery_clamp", "Battery clamp", G, parent=bt, out=(0, 0, 1),
             info={"Fixing": "Two J-bolts with nuts"})
    zb = z0 + 0.194
    lib.prism("battery_clamp_bar", [(y0 - 0.022, zb), (y0 - 0.022, zb + 0.012),
                                    (y1 + 0.022, zb + 0.012), (y1 + 0.022, zb),
                                    (y1 + 0.019, zb), (y1 + 0.019, zb + 0.009),
                                    (y0 - 0.019, zb + 0.009), (y0 - 0.019, zb)],
              "YZ", bx - 0.008, bx + 0.008, mat=BS, asm=cl, bevel=0.0006)
    hx = []
    for k, yy in enumerate((y0 - 0.013, y1 + 0.013)):
        sgn = -1 if k == 0 else 1
        lib.tube(f"battery_jbolt_{k + 1}", [(bx, yy, zb + 0.026), (bx, yy, z0 - 0.009),
                                           (bx, yy - sgn * 0.014, z0 - 0.009),
                                           (bx, yy - sgn * 0.014, z0 - 0.004)], 0.003, seg=10,
                 fillet=0.006, mat="zinc", asm=cl)
        hx.append(((bx, yy, zb + 0.012), (0, 0, 1), 0.0065, 0.006))
    hexes("battery_clamp_nuts", hx, cl)
    # terminal clamps and first lengths of the cables
    for nm, lab, col in (("pos", "Battery lead, positive (+)", "anc_red"),
                         ("neg", "Battery lead, negative (earth)", "rubber_hose")):
        tx, tyy = tpos[nm]
        ca = Asm(f"anc_battery_cable_{nm}", lab, G, parent=bt, out=(0, 0.6, 1))
        k = [lib.ring("k", (tx, tyy, z0 + 0.192), (tx, tyy, z0 + 0.206), 0.0145, 0.0085, seg=20,
                      mat="anc_lead"),
             lib.box("k", tx - 0.006, tx + 0.006, tyy + 0.012, tyy + 0.030, z0 + 0.193,
                     z0 + 0.205, mat="anc_lead", bevel=0.001),
             hexhead("k", (tx + 0.006, tyy + 0.022, z0 + 0.199), (1, 0, 0), 0.005, 0.004)]
        lib.join(f"battery_clamp_{nm}", k, asm=ca)
        if nm == "pos":
            # to the starter: through a grommet in the inner wall of the battery compartment
            yw = -0.2685                                  # compartment side of the wall
            pipe("battery_cable_pos", [(tx, tyy + 0.028, z0 + 0.199), (tx, tyy + 0.105, z0 + 0.199),
                                       (tx - 0.015, -0.360, z0 + 0.150),
                                       (tx - 0.015, yw - 0.0005, z0 + 0.150)], 0.007, wall=0,
                 seg=12, fillet=0.03, mat=col, asm=ca)
            lib.ring("battery_cable_grommet", (tx - 0.015, yw - 0.005, z0 + 0.150),
                     (tx - 0.015, yw - 0.0003, z0 + 0.150), 0.013, 0.0068, seg=20, mat="rubber",
                     asm=ca)
        else:
            # earth lead: lug bolted to the floor of the battery compartment
            ex, ey, ez = tx + 0.055, -0.400, 0.6948
            pipe("battery_cable_neg", [(tx, tyy + 0.028, z0 + 0.199), (tx, tyy + 0.105, z0 + 0.199),
                                       (ex, ey - 0.022, z0 + 0.140), (ex, ey - 0.022, ez + 0.022)],
                 0.007, wall=0, seg=12, fillet=0.03, mat=col, asm=ca)
            lug = [lib.cyl("e", (ex, ey - 0.022, ez + 0.003), (ex, ey - 0.022, ez + 0.026), 0.0085,
                           seg=12, mat="anc_lead"),
                   lib.box("e", ex - 0.009, ex + 0.009, ey - 0.030, ey + 0.010, ez, ez + 0.003,
                           mat="anc_lead", bevel=0.0008),
                   hexhead("e", (ex, ey, ez + 0.003), (0, 0, 1), 0.0065, 0.005)]
            lib.join("battery_earth_lug", lug, asm=ca)


# --------------------------------------------------------------------------
# brake servo + master cylinder, clutch master cylinder
# --------------------------------------------------------------------------
def _brakes():
    sy_, sz = -0.420, 1.090
    xb = S.X_BULKHEAD
    sv = Asm("anc_brake_servo", "Brake servo and master cylinder", G,
             out=(-1, 0, 0.3), info={"Location": "Bulkhead, LH side (LHD car)"})
    s = Asm("anc_servo", "Brake servo", G, parent=sv, out=(1, 0, 0),
            info={"Type": "Vacuum", "Vacuum Source": "Engine vacuum pump"})
    prof = [(0.030, 0.0), (0.058, 0.004), (0.090, 0.014), (0.099, 0.026), (0.100, 0.040),
            (0.1035, 0.041), (0.1035, 0.049), (0.100, 0.050), (0.099, 0.060), (0.092, 0.076),
            (0.074, 0.089), (0.045, 0.095), (0.036, 0.096), (0.036, 0.101), (0.0, 0.101)]
    lib.lathe("servo_body", prof, origin=(xb - 0.006, sy_, sz), axis=(-1, 0, 0), seg=72,
              mat="anc_gold_zinc", asm=s, smooth=50)
    lib.bolt_circle("servo_studs", (xb - 0.012, sy_, sz), (1, 0, 0), 0.042, 4, 0.004, 0.0115,
                    hexagon=False, phase=math.pi / 4, mat="zinc", asm=s)
    v = [lib.cyl("v", (0.556, sy_ + 0.050, sz + 0.058), (0.538, sy_ + 0.050, sz + 0.066), 0.009,
                 seg=16, mat="plastic_white"),
         lib.cyl("v", (0.540, sy_ + 0.050, sz + 0.065), (0.518, sy_ + 0.060, sz + 0.068), 0.005,
                 seg=12, mat="plastic_white")]
    lib.join("servo_check_valve", v, asm=s)
    a = Asm("anc_servo_hose", "Brake servo vacuum hose", G, parent=sv, out=(0, 0.5, 1))
    # to the outlet pipe of the vacuum pump on the left of the block (engine.py)
    hose("hose_servo_vacuum", [(0.528, sy_ + 0.0555, sz + 0.0667), (0.480, sy_ + 0.077, sz + 0.073),
                               (0.400, -0.300, 1.120), (0.250, -0.285, 1.050),
                               (0.200, -0.250, 0.975), (0.1775, -0.178, 0.925),
                               (0.1775, -0.178, 0.882)],
         0.0085, a, fillet=0.03, wall=0.0035, seg=12, clip=(1, 1), off=0.008)
    # tandem master cylinder
    m = Asm("anc_master_cylinder", "Brake master cylinder", G, parent=sv, out=(-1, 0, 0),
            info={"Type": "Tandem, two circuits"})
    xs = xb - 0.107            # front face of the servo
    mc = [lib.cyl("m", (xs, sy_, sz), (xs - 0.118, sy_, sz), 0.019, edge=0.003, mat="alu_cast"),
          plate("m", ellipse(0.040, 0.026, 32, power=2.4), (xs - 0.010, sy_, sz), (1, 0, 0),
                0.010, mat="alu_cast"),
          lib.cyl("m", (xs - 0.036, sy_, sz + 0.012), (xs - 0.036, sy_, sz + 0.030), 0.011,
                  seg=16, mat="alu_cast"),
          lib.cyl("m", (xs - 0.086, sy_, sz + 0.012), (xs - 0.086, sy_, sz + 0.030), 0.011,
                  seg=16, mat="alu_cast")]
    lib.join("master_cylinder_body", mc, asm=m)
    hexes("master_cylinder_nuts", [((xs - 0.010, sy_, sz + 0.031), (-1, 0, 0), 0.0065, 0.006),
                                   ((xs - 0.010, sy_, sz - 0.031), (-1, 0, 0), 0.0065, 0.006)], m)
    hx = []
    # two short pipes down to the junction valve on the footwell (see _brake_lines)
    for k, (xp, xj) in enumerate(((xs - 0.050, JX1 - 0.011), (xs - 0.098, JX0 + 0.011))):
        hx.append(((xp, sy_ - 0.017, sz - 0.004), (0, -1, 0), 0.006, 0.011))
        pipe(f"brake_pipe_{k + 1}", [(xp, sy_ - 0.028, sz - 0.004), (xp, JY, sz - 0.004),
                                     (xj, JY, sz - 0.050), (xj, JY, JZ1 + 0.0083)], 0.0024, wall=0,
             seg=8, fillet=0.015, mat="steel", asm=m)
    hexes("brake_pipe_unions", hx, m)
    r = Asm("anc_brake_reservoir", "Brake fluid reservoir", G, parent=sv, out=(0, 0, 1))
    rv = [lib.box("r", xs - 0.110, xs - 0.012, sy_ - 0.036, sy_ + 0.036, sz + 0.028, sz + 0.078,
                  mat="plastic_white", bevel=0.008, bevel_seg=3),
          lib.box("r", xs - 0.112, xs - 0.010, sy_ - 0.038, sy_ + 0.038, sz + 0.050, sz + 0.054,
                  mat="plastic_white", bevel=0.001),
          lib.cyl("r", (xs - 0.045, sy_, sz + 0.074), (xs - 0.045, sy_, sz + 0.088), 0.021,
                  mat="plastic_white")]
    lib.join("brake_reservoir", rv, asm=r)
    c = [lib.prism("c", star(0.0255, 0.0235, 14, xs - 0.045, sy_), "XY", sz + 0.082, sz + 0.098,
                   mat="plastic_black", bevel=0.0015),
         lib.box("c", xs - 0.053, xs - 0.037, sy_ - 0.006, sy_ + 0.006, sz + 0.097, sz + 0.103,
                 mat="plastic_black", bevel=0.001)]
    lib.join("brake_reservoir_cap", c, asm=r)

    # ---- clutch master cylinder (IPC p.261) -----------------------------------------
    cy, cz = -0.250, 1.080
    cm = Asm("anc_clutch_master", "Clutch master cylinder", G, out=(-1, 0, 0.3),
             info={"Operation": "Hydraulic"})
    b = [lib.cyl("b", (xb - 0.008, cy, cz), (xb - 0.098, cy, cz), 0.0165, edge=0.003,
                 mat="alu_cast"),
         plate("b", ellipse(0.036, 0.021, 32, power=2.4), (xb - 0.008, cy, cz), (1, 0, 0), 0.0075,
               mat="alu_cast"),
         lib.cone("b", (xb - 0.052, cy, cz + 0.008), (xb - 0.046, cy, cz + 0.030), 0.014, 0.024,
                  seg=24, mat="alu_cast"),
         lib.cyl("b", (xb - 0.046, cy, cz + 0.030), (xb - 0.040, cy, cz + 0.076), 0.024,
                 edge=0.002, mat="alu_cast")]
    lib.join("clutch_master_body", b, asm=cm)
    lib.cyl("clutch_master_cap", (xb - 0.0405, cy, cz + 0.073), (xb - 0.0385, cy, cz + 0.089),
            0.027, edge=0.003, mat="plastic_black", asm=cm)
    hexes("clutch_master_nuts", [((xb - 0.008, cy, cz + 0.028), (-1, 0, 0), 0.0065, 0.006),
                                 ((xb - 0.008, cy, cz - 0.028), (-1, 0, 0), 0.0065, 0.006),
                                 ((xb - 0.098, cy, cz), (-1, 0, 0), 0.007, 0.010)], cm)
    # steel pipe down and across above the bell housing, then a flexible hose through the
    # mouth of the gearbox tunnel to the slave cylinder on the RH side (transmission.py)
    zx, ys, zs, zh = 0.905, 0.130, S.Z_CRANK, 0.866
    pipe("clutch_pipe", [(xb - 0.108, cy, cz), (0.516, cy, cz), (0.516, cy, zx),
                         (0.516, 0.050, zx, 0.030), (0.516, ys, zh), (0.562, ys, zh)], 0.0028,
         wall=0, seg=8, fillet=0.015, mat="steel", asm=cm)
    line("clutch_hose", [(0.572, ys, zh), (0.745, ys, zh), (0.745, ys, zs, 0.018),
                         (0.7085, ys, zs)], 0.005, cm, fillet=0.028, seg=10)
    hexes("clutch_unions", [((0.562, ys, zh), (1, 0, 0), 0.006, 0.010),
                            ((0.7005, ys, zs), (1, 0, 0), 0.006, 0.008)], cm)


# --------------------------------------------------------------------------
# brake pipes and hoses on the bulkhead, chassis and axles
# --------------------------------------------------------------------------
def _brake_lines():
    bp = Asm("anc_brake_pipes", "Brake pipes and hoses", G, out=(0, -1, -0.3), info={
        "Circuits": "Two, front and rear",
        "Pipe": "Steel, 4.75 mm",
        "Hoses": "Two front, one to the rear axle",
    })
    R = 0.0024
    xb = S.X_BULKHEAD
    yi = S.Y_RAIL - S.RAIL_W / 2                   # inner face of a side member (|Y|)
    yo = S.Y_RAIL + S.RAIL_W / 2                   # outer face
    hx = []                                        # all pipe unions (pos, axis, r, h)

    def un(p, axis, h=0.008):
        hx.append((tuple(p), axis, 0.0045, h))

    def steel(name, pts, fillet=0.015):
        pipe(name, pts, R, wall=0, seg=8, fillet=fillet, mat="steel", asm=bp)

    # junction valve on a bracket on top of the LH footwell; the two pipes of the master
    # cylinder come down into its top
    def zt(x):
        return 0.930 + (x - 0.424) * 0.0926 + 0.0004   # top skin of the footwell (body.py)
    j = [lib.box("j", JX0, JX1, JY - 0.016, JY + 0.016, JZ0, JZ1, mat="brass", bevel=0.002),
         lib.prism("j", [(JX0 - 0.004, zt(JX0 - 0.004)), (JX1 + 0.004, zt(JX1 + 0.004)),
                         (JX1 + 0.004, JZ0), (JX0 - 0.004, JZ0)], "XZ", JY - 0.012, JY + 0.012,
                   mat=BS, bevel=0.0)]
    lib.join("brake_junction", j, asm=bp)
    un((JX1 - 0.011, JY, JZ1), (0, 0, 1))
    un((JX0 + 0.011, JY, JZ1), (0, 0, 1))
    zj = 0.954
    yfl, yre = JY - 0.008, JY + 0.008
    un((JX0, yfl, zj), (-1, 0, 0))
    un((JX0, yre, zj), (-1, 0, 0))
    un((JX1, JY, zj), (1, 0, 0))

    # front lines: down to the side member and forward to a hose bracket behind the wheel
    def tail(s, xd, yd):
        return [(xd, yd, 0.700), (xd, s * 0.480, 0.640), (0.385, s * (yo + 0.0055), 0.615),
                (0.270, s * (yo + 0.0055), 0.615, 0.010), (0.255, s * 0.422, 0.615, 0.010),
                (0.2335, s * 0.422, 0.615)]

    xv = 0.415                                      # in front of the LH footwell
    steel("brake_line_FL", [(JX0 - 0.008, yfl, zj), (xv, yfl, zj, 0.010)] + tail(-1, xv, yfl))
    # front right: across the bulkhead and down the RH inner wing
    xf, yw, zc = xb - 0.0055, 0.549, 1.190
    steel("brake_line_FR", [(JX1 + 0.008, JY, zj), (xf, JY, 0.962), (xf, JY, zc), (xf, yw, zc),
                            (0.412, yw, zc)] + tail(1, 0.412, yw))
    # rear line: over the LH side member and back along its inner face
    yr = -(yi - 0.006)
    steel("brake_line_rear", [(JX0 - 0.008, yre, zj), (xv, yre, zj, 0.010), (xv, yre, 0.700),
                              (xv, -0.450, 0.6625), (xv, -0.322, 0.6625, 0.008),
                              (xv, -0.322, 0.642, 0.008), (0.450, yr, 0.642, 0.010),
                              (1.700, yr, 0.642, 0.040), (1.820, yr, 0.590, 0.040),
                              (2.000, yr, 0.590, 0.040), (2.050, yr, 0.620, 0.020),
                              (2.075, -0.318, 0.620, 0.010), (2.0905, -0.318, 0.620)])
    # hose brackets on the side members with their unions
    br = []
    for s in (-1, 1):
        br.append(lib.box("b", 0.2225, 0.2255, min(s * (yo + 0.0003), s * 0.438),
                          max(s * (yo + 0.0003), s * 0.438), 0.598, 0.632, mat=BS, bevel=0.0))
        un((0.2255, s * 0.422, 0.615), (1, 0, 0))
        un((0.2225, s * 0.422, 0.615), (-1, 0, 0))
    br.append(lib.box("b", 2.0985, 2.1015, -(yi - 0.0003), -0.304, 0.602, 0.638, mat=BS,
                      bevel=0.0))
    un((2.0985, -0.318, 0.620), (-1, 0, 0))
    un((2.1015, -0.318, 0.620), (1, 0, 0))
    lib.join("brake_hose_brackets", br, asm=bp)

    # flexible hoses to the front calipers (union on the upper piston boss, axles.py)
    for s, tag in ((-1, "FL"), (1, "FR")):
        c = Vector((0.1049, s * 0.646, 0.4734))
        un(c + Vector((0, -s * 0.0004, 0)), (0, -s, 0), 0.0096)
        line(f"brake_hose_{tag}", [(0.2145, s * 0.422, 0.615), (0.182, s * 0.422, 0.615),
                                   (0.150, s * 0.520, 0.585), (c.x, s * 0.604, 0.545),
                                   (c.x, s * 0.604, c.z, 0.016), (c.x, s * 0.636, c.z)], 0.005,
             bp, fillet=0.035, seg=10)

    # rear axle: hose to a tee on the casing, a pipe to each caliper
    tx, ty, tz = 2.360, -0.240, 0.4485
    lib.box("brake_tee_rear", tx - 0.011, tx + 0.011, ty - 0.012, ty + 0.012, 0.4405, 0.4572,
            mat="brass", asm=bp, bevel=0.0015)
    un((tx - 0.011, ty, tz), (-1, 0, 0))
    un((tx, ty - 0.012, tz), (0, -1, 0))
    un((tx, ty + 0.012, tz), (0, 1, 0))
    line("brake_hose_rear", [(2.1095, -0.318, 0.620), (2.150, -0.318, 0.620),
                             (2.215, -0.290, 0.500), (2.290, ty, tz), (tx - 0.019, ty, tz)],
         0.005, bp, fillet=0.035, seg=10)
    cr = Vector((2.4609, 0.654, 0.4788))          # piston boss of a rear caliper (RH)

    def to_caliper(s):
        un((cr.x, s * (cr.y - 0.0004), cr.z), (0, -s, 0), 0.0101)
        return [(2.272, s * 0.340, 0.455), (2.272, s * 0.560, 0.455), (2.300, s * 0.622, 0.470),
                (cr.x, s * 0.622, cr.z, 0.008), (cr.x, s * 0.6435, cr.z)]

    steel("brake_pipe_axle_L", [(tx, ty - 0.020, tz), (tx, -0.300, tz)] + to_caliper(-1),
          fillet=0.018)
    # right: behind the differential housing, over the axle tube, then as on the left
    steel("brake_pipe_axle_R", [(tx, ty + 0.020, tz), (tx, -0.205, tz), (2.388, -0.185, 0.4385),
                                (2.388, -0.130, 0.4385), (2.470, -0.070, 0.4375),
                                (2.470, 0.275, 0.4375), (2.440, 0.318, 0.466),
                                (2.290, 0.318, 0.466)] + to_caliper(1), fillet=0.018)
    hexes("brake_pipe_unions_chassis", hx, bp)

    # clips: rear line on the side member every 0.4 m, front lines, bulkhead run
    cl = [((x, yr, 0.642), (1, 0, 0), R, (0, -0.006, 0)) for x in (0.60, 1.00, 1.40, 1.66)]
    cl.append(((1.900, yr, 0.590), (1, 0, 0), R, (0, -0.006, 0)))
    for s in (-1, 1):
        cl.append(((0.330, s * (yo + 0.0055), 0.615), (1, 0, 0), R, (0, -s * 0.0055, 0)))
    for z in (0.790, 0.880):                       # on the front face of the LH footwell
        cl.append(((xv, yfl, z), (0, 0, -1), R, (0.424 - xv, 0, 0)))
        cl.append(((xv, yre, z), (0, 0, 1), R, (0.424 - xv, 0, 0)))
    cl.append(((0.412, yw, 0.840), (0, 0, -1), R, (0.424 - 0.412, 0, 0)))
    cl.append(((xf, JY, 1.080), (0, 0, 1), R, (xb - xf, 0, 0)))
    for y in (-0.300, -0.050, 0.240, 0.500):
        cl.append(((xf, y, zc), (0, 1, 0), R, (xb - xf, 0, 0)))
    saddles("brake_pipe_clips", cl, bp, w=0.009)


# --------------------------------------------------------------------------
# heater
# --------------------------------------------------------------------------
def _heater():
    xb = S.X_BULKHEAD
    ht = Asm("anc_heater", "Heater", G, out=(-1, 0.2, 0.3), info={
        "Contents": "Matrix and blower",
        "Location": "Bulkhead, RH side of engine bay",
    })
    # casing
    cs = Asm("anc_heater_casing", "Heater casing", G, parent=ht, out=(0, -0.3, 1))
    prof = [(0.470, 1.030), (0.470, 1.170), (xb - 0.005, 1.170), (xb - 0.005, 0.970),
            (0.530, 0.970)]
    c = [lib.prism("c", prof, "XZ", 0.280, 0.460, mat=BS, bevel=0.004),
         lib.prism("c", [(x + (0.553 - x) * -0.03, z + (1.08 - z) * -0.03) for x, z in prof], "XZ",
                   0.368, 0.372, mat=BS, bevel=0.0),
         lib.box("c", 0.4685, 0.470, 0.300, 0.440, 1.050, 1.155, mat=BS, bevel=0.0)]
    lib.join("heater_casing", c, asm=cs)
    hx = []
    for y in (0.305, 0.435):
        for z in (1.045, 1.160):
            hx.append(((0.4685, y, z), (-1, 0, 0), 0.0045, 0.003))
    for x in (0.50, 0.60):
        hx.append(((x, 0.300, 1.170), (0, 0, 1), 0.0045, 0.003))
        hx.append(((x, 0.440, 1.170), (0, 0, 1), 0.0045, 0.003))
    hexes("heater_casing_screws", hx, cs)
    lib.box("heater_bulkhead_seal", xb - 0.005, xb - 0.0005, 0.285, 0.455, 0.978, 1.165, mat="felt",
            asm=cs, bevel=0.001)
    # matrix
    mx = Asm("anc_heater_matrix", "Heater matrix", G, parent=ht, out=(0, -1, 0))
    fin_core("heater_matrix_core", 0.495, 0.605, 0.310, 0.430, 1.050, 1.150, tubes="Y",
             tube_pitch=0.010, fin_pitch=0.003, mat="brass", asm=mx)
    t = [lib.box("t", 0.492, 0.608, 0.298, 0.311, 1.046, 1.154, mat="brass", bevel=0.003),
         lib.box("t", 0.492, 0.608, 0.429, 0.442, 1.046, 1.154, mat="brass", bevel=0.003),
         stub("t", (0.515, 0.300, 1.115), (0.515, 0.248, 1.115), 0.008, wall=0.0015,
              mat="copper"),
         stub("t", (0.515, 0.300, 1.065), (0.515, 0.248, 1.065), 0.008, wall=0.0015,
              mat="copper")]
    lib.join("heater_matrix_tanks", t, asm=mx)
    # blower
    bl = Asm("anc_heater_blower", "Heater blower", G, parent=ht, out=(0, 1, 0),
             info={"Type": "Centrifugal, scroll housing", "Drive": "Electric motor"})
    cx, cz = 0.545, 1.062
    spiral = []
    for k in range(37):
        a = math.radians(90 + 270 * k / 36)
        r = 0.066 + 0.022 * k / 36
        spiral.append((cx + r * math.cos(a), cz + r * math.sin(a)))
    spiral += [(cx + 0.088, cz + 0.088), (cx + 0.022, cz + 0.088)]
    cc = (cx + 0.012, cz + 0.012)
    inner = [(cc[0] + (x - cc[0]) * 0.93, cc[1] + (z - cc[1]) * 0.93) for x, z in spiral]
    hsg = [lib.prism("h", spiral, "XZ", 0.462, 0.530, holes=[inner], mat="plastic_black",
                     bevel=0.0),
           lib.prism("h", spiral, "XZ", 0.462, 0.465, mat="plastic_black", bevel=0.0),
           lib.prism("h", spiral, "XZ", 0.527, 0.530, holes=[lib.circle2d(cx, cz, 0.050, 40)],
                     mat="plastic_black", bevel=0.0),
           lib.ring("h", (cx, 0.529, cz), (cx, 0.553, cz), 0.056, 0.050, seg=48,
                    mat="plastic_black")]
    lib.join("heater_blower_housing", hsg, asm=bl)
    wh = [lib.prism("w", star(0.0625, 0.0575, 40, cx, cz), "XZ", 0.472, 0.522,
                    holes=[lib.circle2d(cx, cz, 0.048, 40)], mat="plastic_grey", bevel=0.0,
                    smooth=None),
          lib.cyl("w", (cx, 0.469, cz), (cx, 0.474, cz), 0.060, seg=40, mat="plastic_grey")]
    lib.join("heater_blower_wheel", wh, asm=bl)
    mt = [lib.cyl("m", (cx, 0.474, cz), (cx, 0.548, cz), 0.031, edge=0.004, mat="steel_dark"),
          lib.cyl("m", (cx, 0.548, cz), (cx, 0.553, cz), 0.010, seg=16, mat="steel")]
    lib.join("heater_blower_motor", mt, asm=bl)
    # hoses to the engine
    a = Asm("anc_heater_hose_in", "Heater hose, feed", G, parent=ht, out=(-0.5, -0.5, 1))
    # both hoses run to the rear face of the cylinder head
    hose("hose_heater_in", [(0.515, 0.272, 1.115), (0.515, 0.085, 1.115), (0.455, 0.035, 1.045),
                            (0.409, 0.035, 1.045)], 0.0125, a, fillet=0.035, seg=14, off=0.010)
    a = Asm("anc_heater_hose_out", "Heater hose, return", G, parent=ht, out=(-0.5, -0.5, 1))
    hose("hose_heater_out", [(0.515, 0.272, 1.065), (0.515, 0.125, 1.065), (0.455, 0.075, 1.045),
                             (0.409, 0.075, 1.045)], 0.0125, a, fillet=0.035, seg=14, off=0.010)


# --------------------------------------------------------------------------
# small units
# --------------------------------------------------------------------------
def _fuel_filter():
    xb = S.X_BULKHEAD
    fx, fy = 0.590, 0.160
    ff = Asm("anc_fuel_filter", "Fuel filter", G, out=(-1, 0, 0.3), info={
        "Type": "With replaceable filter element",
        "Location": "On the bulkhead",
    })
    b = [lib.box("b", xb - 0.0045, xb - 0.0005, fy - 0.050, fy + 0.050, 1.040, 1.150, mat=BS,
                 bevel=0.001),
         lib.box("b", fx + 0.020, xb - 0.003, fy - 0.030, fy + 0.030, 1.124, 1.128, mat=BS,
                 bevel=0.0)]
    lib.join("fuel_filter_bracket", b, asm=ff)
    h = [lib.box("h", fx - 0.036, fx + 0.036, fy - 0.036, fy + 0.036, 1.092, 1.124,
                 mat="alu_cast", bevel=0.007, bevel_seg=3),
         lib.cyl("h", (fx, fy, 1.086), (fx, fy, 1.094), 0.043, mat="alu_cast")]
    lib.join("fuel_filter_head", h, asm=ff)
    el = Asm("anc_fuel_filter_element", "Fuel filter element", G, parent=ff,
             out=(0, 0, -1))
    c = [lib.lathe("c", [(0.0, 0.0), (0.030, 0.0), (0.041, 0.006), (0.042, 0.012), (0.042, 0.094),
                         (0.040, 0.098), (0.0, 0.098)], origin=(fx, fy, 0.988), axis=(0, 0, 1),
                   seg=48, mat="paint_white"),
         lib.cyl("c", (fx, fy, 0.988), (fx, fy, 0.974), 0.013, seg=10, mat="plastic_black")]
    lib.join("fuel_filter_element", c, asm=el)
    hx = [((fx - 0.015, fy + 0.015, 1.124), (0, 0, 1), 0.005, 0.006)]
    for xp in (fx - 0.016, fx + 0.016):
        hx.append(((xp, fy - 0.036, 1.108), (0, -1, 0), 0.008, 0.012))
    hexes("fuel_filter_unions", hx, ff)

    # ---- fuel lines: tank -> lift pump -> filter -> injection pump ---------------------
    fl = Asm("anc_fuel_lines", "Fuel lines", G, out=(0, 0, 1), info={
        "Route": "Tank, lift pump, filter, pump",
        "Engine End": "Flexible hoses, crimped ends",
        "Chassis": "Steel pipe on the RH side member",
    })
    yu, zu = fy - 0.0483, 1.108               # tips of the two unions on the filter head
    # ports of the engine (engine.py): lift pump unions (point up), injection pump inlet
    lp_out = Vector((0.213, -0.174, 0.860))
    lp_in = Vector((0.239, -0.174, 0.858))
    ip_in = Vector((-0.045, -0.2505, 0.943))
    line("fuel_hose_pump_filter", [(fx + 0.016, yu, zu), (fx + 0.016, -0.165, zu),
                                   (0.515, -0.248, 1.104), (0.340, -0.248, 1.100),
                                   (0.290, -0.246, 1.085), (0.235, -0.225, 0.985),
                                   (lp_out.x, lp_out.y, 0.925, 0.020), tuple(lp_out)], 0.005, fl)
    line("fuel_hose_filter_injection", [(fx - 0.016, yu, zu), (fx - 0.016, -0.150, zu),
                                        (0.500, -0.232, 1.104), (ip_in.x, -0.232, 1.100),
                                        (ip_in.x, -0.290, 1.040), (ip_in.x, -0.290, ip_in.z, 0.020),
                                        tuple(ip_in)], 0.005, fl)
    # feed from the tank sender: steel pipe on top of the RH side member, up behind the
    # engine, then a hose across above the bell housing to the lift pump
    bj = Vector((0.975, 0.600, 0.6643))       # banjo on top of the tank sender unit
    xr, yr, zr = 0.470, 0.235, 0.662
    lib.cyl("fuel_tank_banjo", bj, bj + Vector((0, 0, 0.012)), 0.008, seg=16, mat="zinc", asm=fl)
    pipe("fuel_feed_pipe", [(bj.x - 0.007, bj.y - 0.004, bj.z + 0.006), (0.900, 0.560, 0.670),
                            (0.850, 0.470, 0.668), (0.800, 0.372, zr), (xr, 0.372, zr),
                            (xr, yr, zr), (xr, yr, 0.840)], 0.004, wall=0, seg=10, fillet=0.025,
         mat="steel", asm=fl)
    hexes("fuel_feed_union", [((xr, yr, 0.840), (0, 0, 1), 0.0065, 0.010)], fl)
    line("fuel_feed_hose", [(xr, yr, 0.850), (xr, yr, 0.905), (xr, -0.215, 0.905),
                            (0.300, -0.215, 0.905), (lp_in.x, lp_in.y, 0.905, 0.020),
                            tuple(lp_in)], 0.005, fl)
    saddles("fuel_feed_clips", [((0.560, 0.372, zr), (1, 0, 0), 0.004, (0, 0, S.Z_RAIL_TOP - zr)),
                                ((0.720, 0.372, zr), (1, 0, 0), 0.004, (0, 0, S.Z_RAIL_TOP - zr))],
            fl)


def _washer():
    w = Asm("anc_washer_bottle", "Windscreen washer bottle", G, out=(0, -0.3, 1), info={
        "Location": "Engine bay inner wing, LH",
    })
    b = [lib.box("b", -0.335, -0.205, -0.535, -0.450, 0.885, 1.055, mat="plastic_white",
                 bevel=0.014, bevel_seg=4),
         lib.cyl("b", (-0.245, -0.492, 1.050), (-0.245, -0.492, 1.070), 0.026,
                 mat="plastic_white"),
         lib.box("b", -0.320, -0.220, -0.4515, -0.4485, 0.930, 1.010, mat="plastic_white",
                 bevel=0.001)]
    lib.join("washer_bottle", b, asm=w)
    lib.prism("washer_cap", star(0.031, 0.0285, 12, -0.245, -0.492), "XY", 1.064, 1.080,
              mat="plastic_black", asm=w, bevel=0.002)
    p = [lib.cyl("p", (-0.290, -0.436, 0.895), (-0.290, -0.436, 0.950), 0.013, edge=0.002,
                 mat="plastic_black"),
         lib.cyl("p", (-0.290, -0.448, 0.905), (-0.290, -0.436, 0.905), 0.007, seg=12,
                 mat="plastic_black"),
         lib.cyl("p", (-0.290, -0.436, 0.950), (-0.290, -0.436, 0.960), 0.004, seg=10,
                 mat="plastic_black")]
    pm = Asm("anc_washer_pump", "Windscreen washer pump", G, parent=w, out=(0, 1, 0))
    lib.join("washer_pump", p, asm=pm)
    # tube over the bottle, back along the inner wing and through a grommet in the bulkhead
    # (the jets are fed from behind the scuttle)
    xg = S.X_BULKHEAD
    pipe("washer_tube", [(-0.290, -0.436, 0.957), (-0.290, -0.436, 1.073),
                         (-0.290, -0.530, 1.076), (-0.255, -0.549, 1.080),
                         (0.590, -0.549, 1.163), (0.615, -0.540, 1.166),
                         (xg - 0.0015, -0.540, 1.166)], 0.003, wall=0, seg=8, fillet=0.02,
         mat="rubber_hose", asm=pm)
    lib.ring("washer_tube_grommet", (xg - 0.0045, -0.540, 1.166), (xg - 0.0003, -0.540, 1.166),
             0.008, 0.0028, seg=16, mat="rubber", asm=pm)
    k = [lib.box("k", -0.325, -0.215, -0.5555, -0.5525, 0.880, 1.000, mat=BS, bevel=0.0),
         lib.box("k", -0.325, -0.215, -0.5525, -0.455, 0.880, 0.883, mat=BS, bevel=0.0)]
    lib.join("washer_bracket", k, asm=w)


def _pas():
    px, py, z0 = -0.135, -0.495, 0.990
    p = Asm("anc_pas_reservoir", "Power steering reservoir", G, out=(0, -0.3, 1), info={
        "Purpose": "Holds the reserve of PAS fluid",
    })
    prof = [(0.0, 0.0), (0.030, 0.0), (0.040, 0.008), (0.040, 0.060), (0.044, 0.064),
            (0.044, 0.070), (0.041, 0.074), (0.041, 0.094), (0.030, 0.102), (0.030, 0.108),
            (0.0, 0.108)]
    fs = Vector((px, py + 0.036, z0 + 0.018))            # feed spigot on the side of the body
    rs = Vector((px - 0.014, py - 0.010, z0 + 0.002))    # return spigot underneath
    b = [lib.lathe("b", prof, origin=(px, py, z0), axis=(0, 0, 1), seg=48,
                   mat="plastic_black"),
         stub("b", fs, fs + Vector((0, 0.034, 0)), 0.012, wall=0.002, mat="plastic_black"),
         stub("b", rs, rs + Vector((0, 0, -0.030)), 0.0065, wall=0.002, mat="plastic_black")]
    lib.join("pas_reservoir", b, asm=p)
    lib.prism("pas_cap", star(0.036, 0.029, 7, px, py), "XY", z0 + 0.106, z0 + 0.126,
              mat="plastic_black", asm=p, bevel=0.003)
    k = [lib.ring("k", (px, py, z0 + 0.038), (px, py, z0 + 0.056), 0.0425, 0.0402, seg=48,
                  mat="zinc"),
         lib.box("k", px - 0.022, px + 0.022, -0.5555, -0.5525, z0 + 0.027, z0 + 0.067,
                 mat="zinc", bevel=0.0),
         lib.box("k", px - 0.009, px + 0.009, -0.5525, py - 0.040, z0 + 0.038, z0 + 0.056,
                 mat="zinc", bevel=0.0),
         hexhead("k", (px + 0.016, -0.5525, z0 + 0.047), (0, 1, 0), 0.0055, 0.004),
         hexhead("k", (px - 0.016, -0.5525, z0 + 0.047), (0, 1, 0), 0.0055, 0.004)]
    lib.join("pas_bracket", k, asm=p)
    # ports of the pump (engine.py) and of the steering box (axles.py)
    pin = Vector((-0.196, -0.2285, 1.102))               # pump inlet, points up
    pout = Vector((-0.184, -0.287, 1.028))               # pump pressure union, points outboard
    bi = Vector(S.P_STEER_BOX_INPUT)
    bu = Vector((1, 0, 0.14)).normalized()
    q_hp = bi + bu * (-0.021) + Vector((0, 0, 0.050))    # top of the pressure port
    q_ret = bi + bu * (-0.075) + Vector((0, 0, 0.059))   # top of the return port
    a = Asm("anc_pas_hose_feed", "Power steering hose, feed to pump", G, parent=p,
            out=(0, 0.5, 0.5))
    hose("hose_pas_feed", [tuple(fs + Vector((0, 0.006, 0))), (px - 0.005, -0.392, z0 + 0.018),
                           (pin.x, -0.322, 1.112), (pin.x, pin.y, 1.112),
                           (pin.x, pin.y, 1.088)], 0.0155, a, fillet=0.03, wall=0.0035, seg=14,
         off=0.010)
    a = Asm("anc_pas_hose_return", "Power steering hose, return from steering box", G, parent=p,
            out=(0, 0.3, -0.6))
    hose("hose_pas_return", [tuple(q_ret + Vector((0, 0, -0.007))), (q_ret.x, q_ret.y, 0.830),
                             (-0.230, -0.425, 0.840), (rs.x, rs.y, 0.905),
                             (rs.x, rs.y, z0 - 0.005)], 0.0095, a, fillet=0.035, wall=0.003,
         seg=12, off=0.008)
    a = Asm("anc_pas_hose_pressure", "Power steering hose, pump to steering box", G, parent=p,
            out=(0, 0.3, -0.6))
    hose("hose_pas_pressure", [tuple(pout + Vector((0, -0.004, 0))), (pout.x, -0.335, pout.z),
                               (-0.215, -0.372, 0.930), (q_hp.x, q_hp.y, 0.850),
                               (q_hp.x, q_hp.y, q_hp.z + 0.004)], 0.0065, a, fillet=0.03,
         wall=0.0025, seg=12, clip=(0, 0))
    hexes("pas_pressure_unions", [(tuple(pout), (0, -1, 0), 0.0085, 0.012),
                                  (tuple(q_hp + Vector((0, 0, -0.006))), (0, 0, 1), 0.0085,
                                   0.012)], a)


def _horn():
    hx_, hy, hz = -0.440, -0.420, 0.820
    h = Asm("anc_horn", "Horn", G, out=(-1, -0.3, 0), info={
        "Location": "Behind the grille, LH side",
    })
    prof = [(0.0, 0.0), (0.014, 0.0), (0.030, 0.004), (0.047, 0.012), (0.052, 0.020),
            (0.052, 0.030), (0.048, 0.034), (0.043, 0.031), (0.030, 0.029), (0.016, 0.031),
            (0.0, 0.031)]
    lib.lathe("horn_body", prof, origin=(hx_, hy, hz), axis=(-1, 0, 0), seg=48,
              mat="plastic_black", asm=h)
    lib.cyl("horn_diaphragm_nut", (hx_ - 0.030, hy, hz), (hx_ - 0.036, hy, hz), 0.007, seg=6,
            mat="zinc", asm=h, smooth=None)
    # strap up the back of the horn, forward over it and bolted to the grille panel
    xp = S.X_NOSE + 0.0045                               # rear face of the grille panel + gap
    b = [lib.box("b", hx_ + 0.001, hx_ + 0.004, hy - 0.012, hy + 0.012, hz - 0.012, hz + 0.095,
                 mat="zinc", bevel=0.0),
         lib.box("b", xp, hx_ + 0.004, hy - 0.012, hy + 0.012, hz + 0.092, hz + 0.095,
                 mat="zinc", bevel=0.0),
         lib.box("b", xp, xp + 0.003, hy - 0.012, hy + 0.012, hz + 0.085, hz + 0.125,
                 mat="zinc", bevel=0.0),
         hexhead("b", (hx_ + 0.004, hy, hz), (1, 0, 0), 0.0065, 0.005),
         hexhead("b", (xp + 0.003, hy, hz + 0.112), (1, 0, 0), 0.0055, 0.004)]
    lib.join("horn_bracket", b, asm=h)


def build():
    TUBES.clear()
    _cooling()
    _air()
    _exhaust()
    _battery()
    _brakes()
    _brake_lines()
    _heater()
    _fuel_filter()
    _washer()
    _pas()
    _horn()
