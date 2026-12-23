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
from .engine import text_bm, P_BREATHER_AC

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
mats.PALETTE.setdefault("anc_gloss_black", dict(color=(0.012, 0.012, 0.013), roughness=0.24, coat=0.6, coat_rough=0.12))
mats.PALETTE.setdefault("anc_reservoir", dict(color=(0.74, 0.72, 0.60), roughness=0.38))
mats.PALETTE.setdefault("anc_cap_yellow", dict(color=(0.80, 0.60, 0.04), roughness=0.42))
mats.PALETTE.setdefault("anc_yellow_label", dict(color=(0.86, 0.62, 0.02), roughness=0.45))
mats.PALETTE.setdefault("anc_blue_cap", dict(color=(0.03, 0.17, 0.42), roughness=0.42))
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
    XF, XR = -0.4075, -0.3625      # front and rear face of the pack: right behind the lock platform of the body
    YT = -0.211                    # stubs of the radiator, both on its left tank (IPC p.301)
    YI = -0.277                    # intercooler stubs, left end of the pack
    ZT0, ZT1 = 1.0990, 1.1015      # top plate

    # ---- frame (IPC p.301; 1997 engine-bay photos) ---------------------------------
    fr = Asm("anc_rad_frame", "Radiator frame", G, parent=pack, out=(-1, 0, 0),
             info={"Construction": "Top, bottom and two side members",
                  "Material": "Steel"})
    yf = 0.366
    top = lib.prism("rad_frame_top", [(XF - 0.001, 1.066), (XF - 0.001, ZT1), (XR + 0.002, ZT1), (XR + 0.002, ZT0),
                                      (XF + 0.0015, ZT0), (XF + 0.0015, 1.066)],
                    "XZ", -yf, yf, mat=BS, asm=fr, bevel=0.0010)
    xm = (XF + XR) / 2
    lib.boolean_cut(top, [lib.cyl("cut", (xm, YT, 1.080), (xm, YT, 1.12), 0.0175, seg=36)])
    lib.ring("rad_plug_grommet", (xm, YT, ZT0 - 0.0015), (xm, YT, ZT1 + 0.0012), 0.0190, 0.0165, seg=36, mat="rubber", asm=fr)
    lib.prism("rad_frame_bottom", [(XF, 0.6385), (XR, 0.6385), (XR, 0.6415), (XF + 0.003, 0.6415), (XF + 0.003, 0.664),
                                   (XF, 0.664)], "XZ", -0.3285, 0.3285, mat=BS, asm=fr, bevel=0.0006)
    for sy, sn in ((-1, "L"), (1, "R")):
        yo = 0.3285
        pts = [(XF, sy * (yo - 0.014)), (XF, sy * yo), (XR, sy * yo), (XR, sy * (yo - 0.014)), (XR - 0.0025, sy * (yo - 0.014)),
               (XR - 0.0025, sy * (yo - 0.0025)), (XF + 0.0025, sy * (yo - 0.0025)), (XF + 0.0025, sy * (yo - 0.014))]
        sd = [lib.prism("s", pts, "XY", 0.6415, ZT0, mat=BS, bevel=0.0006),
              # wing of the top corner out to the end screws of the plate
              lib.prism("s", [(sy * yo, 1.040), (sy * yo, ZT0), (sy * (yf - 0.002), ZT0), (sy * (yf - 0.002), 1.080)], "YZ",
                        XR - 0.0025, XR, mat=BS, bevel=0.0)]
        lib.join(f"rad_frame_side_{sn}", sd, asm=fr)
        # foot on the chassis cross-member with its rubber bush
        ft = [lib.box("f", -0.482, XF + 0.012, sy * 0.22 - 0.017, sy * 0.22 + 0.017, 0.6355, 0.6385, mat=BS, bevel=0.0008),
              lib.cyl("f", (-0.462, sy * 0.22, 0.6385), (-0.462, sy * 0.22, 0.6445), 0.007, seg=6, mat="zinc")]
        lib.join(f"rad_foot_{sn}", ft, asm=fr)
        lib.cyl(f"rad_bush_bottom_{sn}", (-0.462, sy * 0.22, 0.6252), (-0.462, sy * 0.22, 0.6355),
                0.017, edge=0.003, mat="rubber", asm=fr)
        # mounting arm from the plate forward to the lock platform of the body: round eye, step, square foot
        ya = sy * 0.250
        eye = [(xm + 0.019 * math.cos(math.radians(a)), ya + 0.019 * math.sin(math.radians(a))) for a in range(-80, 81, 16)]
        za = ZT1 + 0.0055
        ar = [lib.prism("a", eye + [(XF - 0.006, ya + 0.021), (XF - 0.006, ya - 0.021)], "XY", za, za + 0.0025, mat=BS, bevel=0.0006),
              lib.loft("a", [[(XF - 0.0055, ya - 0.021, za), (XF - 0.0055, ya + 0.021, za), (XF - 0.0055, ya + 0.021, za + 0.0025),
                              (XF - 0.0055, ya - 0.021, za + 0.0025)],
                             [(XF - 0.018, ya - 0.022, 1.0905), (XF - 0.018, ya + 0.022, 1.0905), (XF - 0.018, ya + 0.022, 1.0930),
                              (XF - 0.018, ya - 0.022, 1.0930)]], mat=BS),
              lib.box("a", -0.474, XF - 0.0175, ya - 0.022, ya + 0.022, 1.0905, 1.0930, mat=BS, bevel=0.0006)]
        lib.join(f"rad_arm_{sn}", ar, asm=fr)
        rb = [lib.lathe("r", [(0.0, 0.0), (0.0145, 0.0), (0.0155, 0.0015), (0.0145, 0.0053), (0.0, 0.0053)],
                        origin=(xm, ya, ZT1 + 0.0001), axis=(0, 0, 1), seg=28, mat="rubber")]
        lib.join(f"rad_bush_top_{sn}", rb, asm=fr)
        hexes(f"rad_arm_bolts_{sn}", [((xm, ya, za + 0.0025), (0, 0, 1), 0.0068, 0.0055), ((-0.462, ya - 0.0125, 1.0930), (0, 0, 1), 0.0055, 0.0045),
                                      ((-0.462, ya + 0.0125, 1.0930), (0, 0, 1), 0.0055, 0.0045)], fr)
    # end screws of the plate (gold), rubber-bushed studs of the radiator and the intercooler
    hx = [((xm + dx, sy * 0.345, ZT1), (0, 0, 1), 0.0058, 0.0042) for sy in (-1, 1) for dx in (-0.012, 0.012)]
    hexes("rad_frame_screws", hx, fr, mat="anc_gold_zinc")
    st = []
    for y, h in ((-0.317, 0.004), (0.215, 0.012), (-0.155, 0.016), (-0.2385, 0.004)):
        st += [lib.lathe("s", [(0.0, 0.0), (0.0095, 0.0), (0.0095, 0.002), (0.0070, 0.0035), (0.0, 0.0035)], origin=(xm, y, ZT1 + 0.0001),
                         axis=(0, 0, 1), seg=20, mat="rubber"),
               lib.cyl("s", (xm, y, ZT1 + 0.003), (xm, y, ZT1 + 0.0035 + h), 0.0030, seg=10, mat="zinc")]
        if h > 0.008:
            st.append(lib.cyl("s", (xm, y, ZT1 + 0.0035), (xm, y, ZT1 + 0.0095), 0.0052, seg=6, mat="zinc", smooth=None))
    lib.join("rad_frame_studs", st, asm=fr)
    label("rad_label_antifreeze", ["LAND ROVER PARTS", "ANTIFREEZE", "DO NOT DRAIN"], (xm + 0.004, 0.005, ZT1 + 0.0001), (0, -1, 0), (1, 0, 0), fr,
          size=(0.046, 0.021), text=0.0044)
    label("rad_label_plug", ["THIS PLUG", "MUST NOT", "BE REMOVED", "WHEN ENGINE", "IS HOT"], (XF - 0.0012, YT, 1.0830), (0, -1, 0), (0, 0, 1),
          fr, size=(0.048, 0.029), fg="anc_red", text=0.0044)

    # ---- radiator (plastic side tanks, both hoses on the left tank) -----------------
    rad = Asm("anc_radiator", "Radiator", G, parent=pack, out=(0, -0.3, 1),
              info={"Top Hose": "From the thermostat housing",
                    "Bottom Hose": "To the water pump"})
    YA, YB = -0.190, 0.262         # core between the tanks
    ZR0, ZR1 = 0.655, 1.074
    fin_core("radiator_core", -0.402, -0.3675, YA, YB, 0.660, 1.070, tubes="Y", asm=rad)
    p_bleed = Vector((XR, 0.281, 1.052))
    p_feed = Vector((XR, 0.281, 0.690))

    def tank(ya, yb, extra, name):
        t = [lib.box("t", XF + 0.001, XR - 0.001, ya, yb, ZR0, ZR1, mat="plastic_black", bevel=0.006, bevel_seg=3)]
        if ya > 0:                                      # holes for the two unions of the oil cooler inside this tank
            lib.boolean_cut(t[0], [lib.box("c", XF + 0.003, XR - 0.003, ya + 0.002, yb - 0.002, ZR0 + 0.003, ZR1 - 0.003, bevel=0)] +
                            [lib.cyl("c", (XR - 0.012, 0.281, z), (XR + 0.004, 0.281, z), 0.0078, seg=20) for z in (0.985, 0.760)])
        for k in range(8):
            z = 0.725 + 0.040 * k
            t.append(lib.box("t", XR - 0.002, XR + 0.0012, ya + 0.003, yb - 0.003, z - 0.0015, z + 0.0015, mat="plastic_black", bevel=0.0))
        lib.join(name, t + extra, asm=rad)
    tank(-0.231, -0.192, [stub("t", (XR - 0.003, YT, 1.032), (-0.326, YT, 1.032), 0.0190, mat="plastic_black"),
                          stub("t", (XR - 0.003, YT, 0.690), (-0.326, YT, 0.690), 0.0165, wall=0.0025, mat="plastic_black"),
                          lib.cyl("t", (xm, YT, ZR1 - 0.002), (xm, YT, ZR1 + 0.012), 0.0145, mat="plastic_black")], "radiator_tank_L")
    tank(0.264, 0.301, [stub("t", p_bleed - Vector((0.003, 0, 0)), p_bleed + Vector((0.026, 0, 0)), 0.0055, wall=0.002, mat="plastic_black"),
                        stub("t", p_feed - Vector((0.003, 0, 0)), p_feed + Vector((0.030, 0, 0)), 0.008, wall=0.002, mat="plastic_black")],
         "radiator_tank_R")
    hd = [lib.box("h", XF + 0.0035, XR - 0.0035, YA - 0.0025, YA + 0.0015, 0.657, 1.072, mat="alu", bevel=0.001),
          lib.box("h", XF + 0.0035, XR - 0.0035, YB - 0.0015, YB + 0.0025, 0.657, 1.072, mat="alu", bevel=0.001),
          lib.box("h", -0.4015, -0.368, YA, YB, 1.070, 1.0725, mat="alu", bevel=0.0),
          lib.box("h", -0.4015, -0.368, YA, YB, 0.6575, 0.660, mat="alu", bevel=0.0)]
    lib.join("radiator_headers", hd, asm=rad)
    # filler plug seen through the hole of the top plate: tan disc with a hexagon socket
    lib.lathe("radiator_plug", [(0.0, -0.012), (0.0105, -0.012), (0.0105, 0.0), (0.0140, 0.0), (0.0145, 0.0012), (0.0145, 0.0062),
                                     (0.0130, 0.0076), (0.0065, 0.0076)], origin=(xm, YT, ZR1 + 0.0122), axis=(0, 0, 1), seg=32,
                   mat="brass", asm=rad)
    lib.cyl("radiator_plug_socket", (xm, YT, ZR1 + 0.0140), (xm, YT, ZR1 + 0.0150), 0.0066, seg=6, mat="steel_dark", asm=rad, smooth=None)

    # ---- intercooler, left end of the pack (IPC p.301 "frame side LH", photos) ---------
    ic = Asm("anc_intercooler", "Intercooler", G, parent=pack, out=(0, -1, 0.3),
             info={"Type": "Air-to-air",
                   "Purpose": "Cools charge air from the turbo"})
    I0, I1 = -0.3235, -0.2345
    fin_core("intercooler_core", -0.402, -0.3675, I0 + 0.005, I1 - 0.004, 0.722, 1.003, tubes="Z",
             tube_pitch=0.0115, fin_pitch=0.0036, asm=ic)
    for nm, z0, z1, zs, rs in (("top", 1.003, 1.074, 1.034, 0.0265), ("bottom", 0.650, 0.722, 0.690, 0.0185)):
        t = [lib.box("t", XF + 0.001, XR - 0.001, I0, I1, z0, z1, mat="alu_cast", bevel=0.009, bevel_seg=3),
             stub("t", (XR - 0.003, YI, zs), (-0.322, YI, zs), rs, mat="alu_cast")]
        lib.join(f"intercooler_tank_{nm}", t, asm=ic)
    sp = [lib.box("s", -0.4035, -0.3665, I0 + 0.0012, I0 + 0.005, 0.720, 1.005, mat="alu", bevel=0.0),
          lib.box("s", -0.4035, -0.3665, I1 - 0.004, I1 - 0.0005, 0.720, 1.005, mat="alu", bevel=0.0)]
    lib.join("intercooler_side_plates", sp, asm=ic)

    # ---- engine oil cooler: a core inside the right tank of the radiator, two unions outside (IPC p.301) ----
    oc = Asm("anc_oil_cooler", "Engine oil cooler", G, parent=pack, out=(0.6, 0.6, 0.3),
             info={"Location": "Inside the radiator end tank", "Pipes": "Two, to the oil filter adaptor"})
    YO, ZO = 0.281, (0.985, 0.760)
    oo = [lib.cyl("o", (xm, YO, ZO[1] - 0.030), (xm, YO, ZO[0] + 0.030), 0.0125, seg=24, edge=0.004, mat="brass")]
    for k in range(9):
        z = ZO[1] + 0.025 * k + 0.012
        oo.append(lib.cyl("o", (xm, YO, z - 0.001), (xm, YO, z + 0.001), 0.0142, seg=24, mat="brass"))
    lib.join("oil_cooler_core", oo, asm=oc)
    un = []
    for z in ZO:
        un += [lib.cyl("u", (xm, YO, z), (XR + 0.010, YO, z), 0.0068, seg=16, mat="brass"),
               lib.cyl("u", (XR + 0.0005, YO, z), (XR + 0.0055, YO, z), 0.0112, seg=6, mat="brass", smooth=None)]
    lib.join("oil_cooler_unions", un, asm=oc)

    # ---- fan cowl: plate behind the core, sloping arch and a ring round the fan (photos) ------
    cw = Asm("anc_fan_cowl", "Fan cowl", G, parent=pack, out=(0.4, 0, 1),
             info={"Purpose": "Ducts radiator air to the fan"})
    ZC = FAN_Z + 0.008
    r0, r1 = 0.1835, 0.2130
    x0, x1, x2 = -0.3612, -0.3340, -0.2960
    outline = lib.fillet2d([(-0.186, 0.650), (0.262, 0.650), (0.262, 1.0985), (-0.186, 1.0985)], r=0.010, n=4)
    cp = lib.prism("cowl_plate", outline, "YZ", x0, x0 + 0.0022, mat="plastic_black", bevel=0.0)
    lib.boolean_cut(cp, [lib.cyl("cut", (-0.38, FAN_Y, ZC), (-0.33, FAN_Y, ZC), r0, seg=96)])
    cr = lib.lathe("cowl_ring", [(r0 - 0.0003, 0.0), (r0 + 0.0030, 0.0008), (r1 - 0.004, x1 - x0 - 0.003), (r1, x1 - x0 + 0.003),
                                 (r1 + 0.0005, x2 - x0), (r1 - 0.0025, x2 - x0), (r1 - 0.0028, x1 - x0 + 0.004),
                                 (r1 - 0.0070, x1 - x0 - 0.001), (r0 - 0.0003, 0.0035)],
                   origin=(x0, FAN_Y, ZC), axis=(1, 0, 0), seg=120, closed=True, mat="plastic_black", smooth=40)
    lib.join("fan_cowl", [cp, cr], asm=cw)
    ck = bmesh.new()
    for y in (-0.15, 0.03, 0.21):
        _bm_box(ck, Matrix.Translation((x0 + 0.001, y, 0.6505)), (0.006, 0.018, 0.010))
    lib.obj_from_bm("cowl_edge_clips", ck, mat="zinc", asm=cw, smooth=None)
    # moulded oval on the front slope, warning label on the crown right of centre
    sl = Vector((x1 - x0, 0, r1 - r0)).normalized()
    nn = Vector((-sl.z, 0, sl.x))
    pc = Vector(((x0 + x1) / 2 + 0.001, FAN_Y, ZC + (r0 + r1) / 2 + 0.0005))
    M = Matrix.Translation(pc) @ Matrix((Vector((0, -1, 0)), sl, nn)).transposed().to_4x4()
    ov = bmesh.new()
    vs = [ov.verts.new(M @ Vector((x, y, 0.0))) for x, y in ellipse(0.0230, 0.0115, 40)]
    vt = [ov.verts.new(M @ Vector((x, y, 0.0022))) for x, y in ellipse(0.0222, 0.0108, 40)]
    ov.faces.new(vt)
    for i in range(40):
        ov.faces.new((vs[i], vs[(i + 1) % 40], vt[(i + 1) % 40], vt[i]))
    ovs = [lib.obj_from_bm("ov", ov, mat="plastic_grey", smooth=30)]
    lib.join("cowl_oval", ovs, asm=cw)
    label("cowl_oval_text", ["LAND-", "-ROVER"], pc + nn * 0.0022, (0, -1, 0), tuple(sl), cw, bg=None, fg="plastic_black", text=0.0085, t=0.0002)
    # yellow label bent round the crown
    ang0 = math.radians(4)
    wa, rr = 0.092, r1 + 0.0008
    lb = bmesh.new()
    xa, xb = x1 + 0.0055, x2 - 0.003
    strip = []
    for k in range(13):
        th = ang0 + (wa / rr) * k / 12
        y, z = FAN_Y + rr * math.sin(th), ZC + rr * math.cos(th)
        strip.append((lb.verts.new((xa, y, z)), lb.verts.new((xb, y, z))))
    for a, b in zip(strip[:-1], strip[1:]):
        lb.faces.new((a[0], a[1], b[1], b[0]))
    lbo = [lib.obj_from_bm("lb", lb, mat="anc_yellow_label", smooth=30)]

    def on(u, v):                  # label plane (u to the car's left = reading direction, v rearward) -> crown
        th = ang0 + (wa / 2 - u) / rr
        r_ = rr + 0.0003
        return ((xa + xb) / 2 + v, FAN_Y + r_ * math.sin(th), ZC + r_ * math.cos(th))
    H = (xb - xa) / 2 - 0.0030

    def fig(loop, holes=()):
        bm = bmesh.new()
        ed = []
        for lp in [loop] + list(holes):
            vv = [bm.verts.new((u, v, 0)) for u, v in lp]
            ed += [bm.edges.new((vv[i], vv[(i + 1) % len(vv)])) for i in range(len(vv))]
        bmesh.ops.triangle_fill(bm, use_beauty=True, use_dissolve=False, edges=ed)
        for q in bm.verts:
            q.co = Vector(on(q.co.x, q.co.y))
        lbo.append(lib.obj_from_bm("lb", bm, mat="plastic_black", smooth=None))

    def circ(cu, r, n=28):
        return [(cu + r * math.cos(2 * math.pi * k / n), r * math.sin(2 * math.pi * k / n)) for k in range(n)]
    fig(circ(0.0, H), [circ(0.0, H * 0.86)])                                   # fan in a ring
    for k in range(4):
        a = math.pi / 2 * k + 0.3
        fig([(H * f * math.cos(a + d), H * f * math.sin(a + d)) for f, d in ((0.12, -0.6), (0.45, -0.55), (0.74, -0.25), (0.70, 0.25),
                                                                             (0.40, 0.15), (0.14, 0.5))])
    tr = [(-0.036, -H * 0.05), (-0.020, -H * 0.05), (-0.028, H)]                # warning triangle over a book
    fig(tr, [[(-0.0335, H * 0.09), (-0.0225, H * 0.09), (-0.028, H * 0.78)]])
    fig([(-0.0286, H * 0.18), (-0.0274, H * 0.18), (-0.0272, H * 0.55), (-0.0288, H * 0.55)])
    fig([(-0.037, -H), (-0.0285, -H * 0.85), (-0.0285, -H * 0.25), (-0.037, -H * 0.38)])
    fig([(-0.019, -H), (-0.0275, -H * 0.85), (-0.0275, -H * 0.25), (-0.019, -H * 0.38)])
    fig([(0.0245, -H), (0.031, -H), (0.032, -H * 0.2), (0.0335, H * 0.8), (0.0305, H * 0.8), (0.030, H * 0.1), (0.0288, H * 0.9),
         (0.0265, H * 0.9), (0.0268, H * 0.1), (0.0245, H * 0.7), (0.0228, H * 0.6), (0.0235, -H * 0.3)])      # hand
    for s in (-1, 1):                                                           # crossed out
        fig([(0.0190, -s * H), (0.0205, -s * H), (0.0375, s * H), (0.0360, s * H)][::1])
    lib.join("cowl_warning_label", lbo, asm=cw)

    # ---- coolant hoses --------------------------------------------------------------
    hs = Asm("anc_cooling_hoses", "Coolant and intercooler hoses", G, out=(0, 0, 1))
    a = Asm("anc_hose_top", "Radiator top hose", G, parent=hs, out=(0, 0, 1),
            info={"Connects": "Thermostat housing to radiator"})
    te = Vector(S.P_THERMOSTAT_OUT)
    td = Vector((-0.25, -1.0, -0.06)).normalized()
    p1 = te + td * 0.062
    hose("hose_rad_top", [tuple(te - td * 0.007), tuple(p1), (-0.264, -0.160, 1.052), (-0.283, YT, 1.034), (-0.359, YT, 1.032)], 0.0245, a,
         fillet=0.045, wall=0.0045, seg=26, off=0.010, clip_face=((0, 0, 1), (0, -0.3, 1)))
    a = Asm("anc_hose_bottom", "Radiator bottom hose", G, parent=hs, out=(0, -0.3, -1),
            info={"Connects": "Radiator to water pump"})
    we = Vector(S.P_WATER_PUMP_IN)
    # leaves the pump bracket toward the left, turns forward past the belt and drops to the foot of the left tank
    hose("hose_rad_bottom", [(we.x, we.y + 0.012, we.z), (we.x, -0.232, we.z, 0.036), (-0.306, -0.246, 0.880, 0.040),
                             (-0.309, YT, 0.690, 0.040), (-0.359, YT, 0.690)], 0.0195, a, fillet=0.04, wall=0.003,
         off=0.009, clip_face=((0, 0, 1), (0, -0.5, 1)))

    # ---- charge-air plumbing ----------------------------------------------------------
    a = Asm("anc_hose_ic_out", "Intercooler hose, intercooler to inlet manifold", G, parent=hs,
            out=(0, -0.3, 1))
    mx, my, mz = S.P_INLET_MANIFOLD
    # ribbed cuff on the manifold neck, smooth elbow, ribbed length down to the intercooler (photos)
    P0 = fpath([(mx + 0.017, my, mz), (mx - 0.045, my, mz), (-0.205, my - 0.020, mz + 0.016), (-0.262, YI + 0.006, mz + 0.012),
                (-0.359, YI, 1.034)], 0.055, 12)
    P, ss = resample(P0, 0.0016)
    L = ss[-1]
    rs = []
    for s in ss:
        rib = 0.016 < s < 0.052 or L - 0.108 < s < L - 0.022
        rs.append(0.0305 + (0.0008 * math.cos(2 * math.pi * s / 0.0062) + 0.0008 if rib else 0.0))
    pipe("hose_ic_manifold", P, rs, wall=0.0040, seg=32, inner_step=4, mat="rubber_hose", asm=a, smooth=60)

    def at(s):
        k = min(range(len(ss)), key=lambda i: abs(ss[i] - s))
        return P[k], (P[min(k + 1, len(P) - 1)] - P[max(k - 1, 0)]).normalized()
    clips("hose_ic_manifold_clips", [at(0.011) + (0.0308, (0, 0, 1)), at(0.058) + (0.0308, (0, 0.3, 1)),
                                     at(L - 0.114) + (0.0308, (0, 0.6, 1)), at(L - 0.016) + (0.0308, (0, -0.4, 1))], a, w=0.011)

    a = Asm("anc_ic_pipe", "Intercooler pipe, turbocharger to intercooler", G, parent=hs,
            out=(0, -1, 0), info={"Construction": "Metal pipe with rubber hoses"})
    ce = Vector(S.P_TURBO_AIR_OUT)                                      # compressor outlet
    cd = Vector((-0.80, -0.55, 0.05)).normalized()
    hose("hose_ic_turbo", [tuple(ce - cd * 0.004), tuple(ce + cd * 0.062)], 0.0215, a,
         wall=0.0025, seg=24, off=0.008, clip_face=((0.3, -1, 0.6), None))
    ipts = [tuple(ce + cd * 0.028), tuple(ce + cd * 0.146), (-0.085, -0.340, 0.965),
            (-0.268, YI - 0.006, 0.692), (-0.318, YI, 0.690)]
    pipe("ic_pipe", ipts, 0.0185, wall=0.002, seg=24, fillet=0.045, n=10, mat="alu", asm=a)
    hose("hose_ic_lower", [(-0.359, YI, 0.690), (-0.290, YI - 0.002, 0.691)], 0.0225, a, seg=24, clip_face=((0, -0.5, 1), (0, -0.5, 1)))
    # P-clip on a strip standing on the left chassis rail
    pa, pb = Vector(ipts[2]), Vector(ipts[3])
    pc = pa.lerp(pb, 0.62)
    pd = (pb - pa).normalized()
    br = [lib.ring("b", pc - pd * 0.008, pc + pd * 0.008, 0.0215, 0.0183, seg=28, mat="rubber"),
          lib.ring("b", pc - pd * 0.007, pc + pd * 0.007, 0.0230, 0.0213, seg=28, mat="zinc"),
          lib.box("b", pc.x - 0.008, pc.x + 0.008, -0.3385, pc.y - 0.020, pc.z - 0.0015,
                  pc.z + 0.0015, mat="zinc", bevel=0.0),
          lib.box("b", pc.x - 0.008, pc.x + 0.008, -0.3385, -0.3355, 0.6555, pc.z + 0.0015,
                  mat="zinc", bevel=0.0),
          lib.box("b", pc.x - 0.008, pc.x + 0.008, -0.372, -0.3355, 0.6555, 0.6585, mat="zinc",
                  bevel=0.0),
          hexhead("b", (pc.x, -0.358, 0.6585), (0, 0, 1), 0.0065, 0.005)]
    lib.join("ic_pipe_bracket", br, asm=a)

    # ---- oil cooler pipes to the oil-filter adaptor (IPC p.305) --------------------------
    a = Asm("anc_oil_pipes", "Oil cooler pipes", G, parent=hs, out=(0, 1, -0.4),
            info={"Connect": "Oil filter adaptor to the cooler"})
    # along the right of the engine above the PAS pump, then down behind the timing case to the adaptor unions
    runs = (("feed", [(XR + 0.004, YO, ZO[0]), (-0.334, YO, ZO[0], 0.012), (-0.318, 0.300, 0.842, 0.020), (-0.108, 0.300, 0.842, 0.018),
                      (-0.106, 0.236, 0.806, 0.014), (-0.099, 0.154, 0.757, 0.006), (-0.0845, 0.154, 0.755)], 0.300),
            ("return", [(XR + 0.004, YO, ZO[1]), (-0.334, YO, ZO[1], 0.012), (-0.322, 0.314, 0.826, 0.020), (-0.112, 0.314, 0.826, 0.018),
                        (-0.108, 0.236, 0.782, 0.014), (-0.100, 0.154, 0.735, 0.006), (-0.0845, 0.154, 0.733)], 0.314))
    for nm, pts, yy in runs:
        zz = pts[2][2]
        pipe(f"oil_pipe_{nm}", pts, 0.0050, wall=0, seg=12, fillet=0.02, mat="steel", asm=a)
        fl = [lib.cyl("f", (-0.262, yy, zz), (-0.178, yy, zz), 0.0072, seg=16, mat="rubber_hose"),
              lib.cyl("f", (-0.268, yy, zz), (-0.254, yy, zz), 0.0080, seg=16, mat="zinc"),
              lib.cyl("f", (-0.186, yy, zz), (-0.172, yy, zz), 0.0080, seg=16, mat="zinc"),
              lib.cyl("f", (XR + 0.0058, YO, pts[0][2]), (XR + 0.015, YO, pts[0][2]), 0.0086, seg=6, mat="brass", smooth=None)]
        lib.join(f"oil_pipe_flex_{nm}", fl, asm=a)
    yc, zc = 0.307, 0.834                   # double saddle that ties the two pipes together
    sd = [lib.ring("s", (-0.149, 0.300, 0.842), (-0.137, 0.300, 0.842), 0.0066, 0.0048, seg=20, mat="zinc"),
          lib.ring("s", (-0.149, 0.314, 0.826), (-0.137, 0.314, 0.826), 0.0066, 0.0048, seg=20, mat="zinc"),
          lib.cyl("s", (-0.143, yc, zc + 0.006), (-0.143, yc, zc - 0.006), 0.0030, seg=8, mat="zinc")]
    lib.join("oil_pipe_clip", sd, asm=a)

    # ---- expansion tank (IPC p.309; photos: over the damper turret, cap at the rear inner corner) ------
    et = Asm("anc_expansion_tank", "Expansion tank", G, out=(0, 0.3, 1), info={
        "Cap Valve": "15 psi (≈1 bar)",
        "Location": "Engine bay inner wing, RH",
    })
    ex0, ex1, ey0, ey1 = -0.3180, -0.0900, 0.4080, 0.5480
    zw = 1.0360                                       # moulded waist flange

    def ztop(x, y):                                   # the lid falls toward the front and outboard
        return 1.0980 - 0.036 * (ex1 - x) / (ex1 - ex0) - 0.006 * (y - ey0) / (ey1 - ey0)

    def sec(g, z, r=0.022):
        q = lib.fillet2d([(ex0 + g, ey0 + g), (ex1 - g, ey0 + g), (ex1 - g, ey1 - g), (ex0 + g, ey1 - g)], r=max(0.004, r - g * 0.5), n=5)
        return [(x, y, z(x, y) if callable(z) else z) for x, y in q]

    def zbot(k):                                      # deep front half, shallow rear half above the turret cover
        return lambda x, y: (0.944 if x < -0.156 else 0.944 + min(1.0, (x + 0.156) / 0.018) * 0.070) + k
    tk = [lib.loft("t", [sec(0.012, zbot(0.0)), sec(0.004, zbot(0.007)), sec(0.0025, lambda x, y: zw - 0.004)], mat="plastic_black", smooth=45),
          lib.loft("t", [sec(-0.002, zw - 0.004), sec(-0.002, zw + 0.003)], mat="plastic_black", smooth=30),
          lib.loft("t", [sec(0.0025, zw + 0.003), sec(0.0045, lambda x, y: ztop(x, y) - 0.016), sec(0.009, lambda x, y: ztop(x, y) - 0.008),
                         sec(0.018, lambda x, y: ztop(x, y) - 0.0015), sec(0.028, ztop)], mat="plastic_black", smooth=60)]
    cxx, cyy = ex1 - 0.040, ey0 + 0.040
    zn = ztop(cxx, cyy)
    tk.append(lib.cyl("t", (cxx, cyy, zn - 0.010), (cxx, cyy, zn + 0.012), 0.0215, mat="plastic_black", seg=36))
    tk.append(lib.ring("t", (cxx, cyy, zn + 0.0015), (cxx, cyy, zn + 0.0045), 0.0255, 0.020, seg=36, mat="plastic_black"))
    # round sight dimple ahead of the cap
    dx, dy = -0.218, 0.470
    tk.append(lib.lathe("t", [(0.0175, 0.0), (0.0155, 0.0030), (0.0135, 0.0030), (0.0120, 0.0008), (0.0, 0.0006)],
                        origin=(dx, dy, ztop(dx, dy) - 0.0005), axis=(-0.158, -0.04, 1), seg=30, mat="plastic_black"))
    q_bleed = Vector((-0.292, ey0 + 0.003, 1.046))     # upper spigot, inboard front corner
    q_feed = Vector((-0.292, 0.440, 0.947))            # lower spigot
    tk += [stub("t", q_bleed, q_bleed + Vector((0, -0.026, 0)), 0.0055, wall=0.002, mat="plastic_black"),
           stub("t", q_feed, q_feed + Vector((0, 0, -0.030)), 0.0080, wall=0.002, mat="plastic_black")]
    # ears: one outboard at the rear, one inboard at the front (screws of the brackets)
    tk += [lib.box("t", ex1 - 0.004, ex1 + 0.020, 0.500, 0.530, zw - 0.0025, zw + 0.0020, mat="plastic_black", bevel=0.002),
           lib.box("t", ex0 - 0.018, ex0 + 0.004, 0.515, 0.543, zw - 0.0025, zw + 0.0020, mat="plastic_black", bevel=0.002)]
    lib.join("expansion_tank", tk, asm=et)
    cap = Asm("anc_expansion_cap", "Expansion tank cap", G, parent=et, out=(0, 0, 1))
    cq = star(0.0290, 0.0262, 9, cxx, cyy)
    lib.prism("expansion_cap", cq, "XY", zn + 0.0055, zn + 0.0300, mat="plastic_black", asm=cap, bevel=0.002)
    lib.cyl("expansion_cap_top", (cxx, cyy, zn + 0.0298), (cxx, cyy, zn + 0.0318), 0.0190, seg=32, mat="plastic_black", asm=cap, edge=0.001)
    label("expansion_tank_print", ["COOLANT", "ONLY"], (-0.268, 0.470, ztop(-0.268, 0.470) + 0.0004), (0, -1, 0.043), (1, 0, 0.158), et, bg=None,
          fg="plastic_grey", text=0.0085, t=0.0)
    bk = [lib.box("b", ex1 + 0.004, ex1 + 0.020, 0.500, 0.5555, zw - 0.0050, zw - 0.0026, mat=BS, bevel=0.0),
          lib.box("b", ex1 + 0.004, ex1 + 0.020, 0.5530, 0.5555, 1.0145, zw - 0.0026, mat=BS, bevel=0.0),
          lib.box("b", ex0 - 0.018, ex0 - 0.002, 0.515, 0.5555, zw - 0.0050, zw - 0.0026, mat=BS, bevel=0.0),
          # the strap leg down the inner wing (p.309, 3)
          lib.box("b", ex0 - 0.018, ex0 - 0.002, 0.5530, 0.5555, 0.920, zw - 0.0026, mat=BS, bevel=0.0)]
    lib.join("expansion_bracket", bk, asm=et)
    hexes("expansion_screws", [((ex1 + 0.012, 0.515, zw + 0.0020), (0, 0, 1), 0.0050, 0.0040), ((ex0 - 0.010, 0.529, zw + 0.0020), (0, 0, 1), 0.0050, 0.0040),
                               ((ex0 - 0.010, 0.5530, 0.935), (0, -1, 0), 0.0050, 0.0040), ((ex0 - 0.010, 0.5530, 0.990), (0, -1, 0), 0.0050, 0.0040)], et)

    # bleed hose with its tee (p.309, 4): tank, radiator, thermostat housing
    a = Asm("anc_exp_hose_bleed", "Bleed hose with tee", G, parent=et, out=(0, 0, 1),
            info={"Connects": "Expansion tank, radiator, thermostat housing"})
    te = Vector((-0.270, 0.318, 1.060))
    lib.lathe("exp_bleed_tee", [(0.0, -0.013), (0.0105, -0.0125), (0.0140, -0.006), (0.0140, 0.006), (0.0105, 0.0125), (0.0, 0.013)],
              origin=te, axis=(0, 1, 0), seg=24, mat="rubber", asm=a)
    hose("hose_exp_bleed", [tuple(te + Vector((-0.004, 0.006, 0))), (-0.280, 0.345, 1.056), (q_bleed.x, 0.372, 1.046), (q_bleed.x, q_bleed.y - 0.001, 1.046)],
         0.0095, a, fillet=0.016, wall=0.003, seg=14, clip=(0, 1), off=0.008, clip_face=(None, (0, 0, 1)))
    hose("hose_exp_bleed_radiator", [tuple(te + Vector((-0.004, -0.004, 0))), (-0.292, 0.300, 1.058), (-0.312, 0.281, 1.053), tuple(p_bleed + Vector((0.004, 0, 0)))],
         0.0095, a, fillet=0.016, wall=0.003, seg=14, clip=(0, 1), off=0.008, clip_face=(None, (0, 0, 1)))
    tp = Vector((-0.176, 0.0245, 1.084))               # bleed stub of the thermostat housing (engine.py)
    pipe("exp_bleed_pipe", [tuple(te + Vector((0.004, -0.006, 0))), (-0.240, 0.270, 1.050), (-0.205, 0.180, 1.038)], 0.0045, wall=0.001, seg=12,
         fillet=0.02, mat="steel", asm=a)
    hose("hose_exp_bleed_engine", [(-0.215, 0.206, 1.0408), (-0.196, 0.157, 1.0345), (-0.180, 0.090, 1.056), (tp.x, 0.066, tp.z), tuple(tp)],
         0.0085, a, fillet=0.020, wall=0.003, seg=14, clip=(0, 1), off=0.007, clip_face=(None, (0, 0, 1)))
    d = Vector((0.0166, -0.0427, -0.0055)).normalized()
    c0 = Vector((-0.213, 0.2009, 1.0402))
    lib.ring("exp_bleed_white_clip", c0 - d * 0.005, c0 + d * 0.005, 0.0100, 0.0083, seg=20, mat="plastic_white", asm=a)
    a = Asm("anc_exp_hose_feed", "Expansion tank feed hose", G, parent=et, out=(0, 0.5, 0.6))
    hose("hose_exp_feed", [tuple(p_feed + Vector((0.002, 0, 0))), (-0.312, 0.281, 0.690, 0.020), (-0.305, 0.300, 0.780, 0.03),
                           (-0.292, 0.362, 0.850, 0.03), (-0.292, 0.440, 0.880, 0.03), (q_feed.x, q_feed.y, q_feed.z - 0.004)], 0.0115, a,
         fillet=0.03, wall=0.0035, seg=14, off=0.009)


# --------------------------------------------------------------------------
# air cleaner and its hoses
# --------------------------------------------------------------------------
def _air():
    # photos: long black canister lying fore-and-aft beside the engine, cover with the wing nut facing
    # forward, two strap bands on a tray (IPC p.292), ribbed hose from its rear end behind the engine to the turbo
    cx, cy, cz = 0.250, 0.336, 1.060
    R = 0.085
    x0, x1 = 0.106, 0.396
    ac = Asm("anc_air_cleaner", "Air cleaner", G, out=(0, 0.2, 1), info={
        "Type": "Dry, replaceable paper element",
        "Location": "Engine bay, RH side",
    })
    body = Asm("anc_ac_canister", "Air cleaner body", G, parent=ac, out=(1, 0, 0))
    xb = x0 + 0.090
    Lb = x1 - xb
    prof = [(R, 0), (R, Lb * 0.5 - 0.003), (R + 0.0018, Lb * 0.5), (R, Lb * 0.5 + 0.003), (R, Lb - 0.022), (R - 0.008, Lb - 0.008), (R - 0.024, Lb),
            (0.0300, Lb), (0.0300, Lb - 0.003), (R - 0.026, Lb - 0.003), (R - 0.011, Lb - 0.010), (R - 0.003, Lb - 0.024), (R - 0.003, 0)]
    b = [lib.lathe("c", prof, origin=(xb, cy, cz), axis=(1, 0, 0), seg=72, closed=True, mat="anc_gloss_black"),
         stub("c", (x1 - 0.004, cy, cz), (x1 + 0.024, cy, cz), 0.0330, mat="anc_gloss_black"),
         stub("c", (0.230, cy + 0.030, cz - R + 0.012), (0.230, cy + 0.030, cz - R - 0.012), 0.0265, mat="anc_gloss_black")]
    lib.join("ac_canister", b, asm=body)
    # white label on top, slightly inboard
    n = 10
    bm = bmesh.new()
    prev = None
    for k in range(n + 1):
        th = math.radians(-14 + 42 * k / n)
        q = [Vector((x, cy - (R + 0.0006) * math.sin(th), cz + (R + 0.0006) * math.cos(th))) for x in (xb + 0.030, xb + 0.078)]
        vv = [bm.verts.new(p) for p in q]
        if prev:
            bm.faces.new((prev[0], prev[1], vv[1], vv[0]))
        prev = vv
    lib.obj_from_bm("ac_label", bm, mat="paint_white", asm=body, smooth=40)
    # cover with a dished boss and the wing nut
    lid = Asm("anc_ac_lid", "Air cleaner cover", G, parent=ac, out=(-1, 0, 0),
              info={"Fixing": "Clips and wing nut"})
    lp = [(0.0, 0.0170), (0.022, 0.0165), (0.030, 0.0135), (0.034, 0.0060), (0.040, 0.0035), (0.058, 0.0020), (0.072, 0.0055), (R - 0.004, 0.0145),
          (R + 0.0025, 0.0260), (R + 0.0025, 0.094), (R + 0.0040, 0.0955), (R + 0.0040, 0.0985), (R + 0.0006, 0.0985), (R + 0.0006, 0.028), (R - 0.006, 0.0175),
          (0.070, 0.0080), (0.040, 0.0060), (0.030, 0.0170), (0.0, 0.0200)]
    lib.lathe("ac_lid", lp, origin=(x0 - 0.002, cy, cz), axis=(1, 0, 0), seg=72, closed=True, mat="anc_gloss_black", asm=lid, smooth=50)
    wn = [lib.cyl("w", (x0 - 0.004, cy, cz), (x0 + 0.016, cy, cz), 0.0032, seg=12, mat="zinc"),
          lib.cyl("w", (x0 + 0.004, cy, cz), (x0 + 0.0145, cy, cz), 0.0070, seg=20, mat="zinc", edge=0.001)]
    for s in (-1, 1):
        wn.append(lib.prism("w", lib.fillet2d([(cy + s * 0.004, cz - 0.0045), (cy + s * 0.004, cz + 0.0045), (cy + s * 0.0200, cz + 0.0090),
                                               (cy + s * 0.0230, cz + 0.0020), (cy + s * 0.0190, cz - 0.0045)][::s], 0.002, 3), "YZ",
                            x0 + 0.0005, x0 + 0.0065, mat="zinc", bevel=0.0010))
    lib.join("ac_wing_nut", wn, asm=lid)
    # paper element
    el = Asm("anc_ac_element", "Air cleaner element", G, parent=ac, out=(-1, 0, 0),
             info={"Material": "Pleated paper"})
    e0, e1 = x0 + 0.030, x1 - 0.028
    lib.prism("ac_element_paper", star(0.069, 0.060, 54, cy, cz), "YZ", e0 + 0.006, e1 - 0.006,
              holes=[lib.circle2d(cy, cz, 0.040, 32)], mat="anc_paper", asm=el, bevel=0.0, smooth=None)
    ec = [lib.ring("e", (e0, cy, cz), (e0 + 0.008, cy, cz), 0.071, 0.012, seg=48, mat="rubber"),
          lib.ring("e", (e1 - 0.008, cy, cz), (e1, cy, cz), 0.071, 0.034, seg=48, mat="rubber")]
    lib.join("ac_element_end_caps", ec, asm=el)
    # tray with a window and two ears, front strut, strap bands on rubber feet (IPC p.292)
    cr = Asm("anc_ac_cradle", "Air cleaner bracket and clamps", G, parent=ac,
             out=(0, 0.3, -1))
    zt, ty0, ty1 = 0.9230, 0.282, 0.404
    tray = lib.prism("t", lib.fillet2d([(0.262, ty0), (0.4175, ty0), (0.4175, ty1), (0.262, ty1)], 0.010, 4), "XY", zt, zt + 0.0025,
                     holes=[lib.rect2d(0.305, 0.362, ty0 + 0.032, ty1 - 0.032, 0.008, 4)], mat=BS, bevel=0.0006)
    pr = [tray,
          lib.box("t", 0.4150, 0.4175, ty0, ty1, zt, 0.9420, mat=BS, bevel=0.0)]
    for y in (ty0 + 0.016, ty1 - 0.016):
        pr.append(lib.prism("t", [(0.4150, 0.9395), (0.4560, 0.9420 + 0.0006), (0.4560, 0.9445 + 0.0006), (0.4150, 0.9420)], "XZ", y - 0.014, y + 0.014,
                            mat=BS, bevel=0.0))
    # strut from the front of the tray out to the inner wing
    pr += [lib.prism("t", [(0.268, 0.390), (0.296, 0.390), (0.296, 0.5460), (0.268, 0.5460)], "XY", zt - 0.0190, zt - 0.0165, mat=BS, bevel=0.0),
           lib.box("t", 0.268, 0.296, 0.390, 0.3925, zt - 0.0190, zt, mat=BS, bevel=0.0),
           lib.box("t", 0.268, 0.296, 0.5435, 0.5460, 0.872, zt - 0.0165, mat=BS, bevel=0.0)]
    lib.join("ac_cradle_plate", pr, asm=cr)
    rb, hx = [], []
    for y in (ty0 + 0.016, ty1 - 0.016):
        hx.append(((0.444, y, 0.9448), (0, 0, 1), 0.0060, 0.0050))
    hx.append(((0.282, 0.5435, 0.888), (0, -1, 0), 0.0060, 0.0050))
    for k, xs in enumerate((0.284, 0.380)):
        st = [lib.ring("s", (xs - 0.0095, cy, cz), (xs + 0.0095, cy, cz), R + 0.0024, R + 0.0003, seg=72, mat=BS)]
        # over-centre latch on the upper inboard side
        th = math.radians(38)
        n_ = Vector((0, -math.sin(th), math.cos(th)))
        t_ = Vector((0, math.cos(th), math.sin(th)))
        c_ = Vector((xs, cy, cz)) + n_ * (R + 0.0024)
        M = Matrix.Translation(c_) @ Matrix((Vector((1, 0, 0)), t_, n_)).transposed().to_4x4()
        bm = bmesh.new()
        _bm_box(bm, M @ Matrix.Translation((0, 0.012, 0.0045)), (0.0150, 0.050, 0.0016))
        _bm_box(bm, M @ Matrix.Translation((-0.0075, 0.012, 0.0028)), (0.0014, 0.044, 0.0056))
        _bm_box(bm, M @ Matrix.Translation((0.0075, 0.012, 0.0028)), (0.0014, 0.044, 0.0056))
        _bm_box(bm, M @ Matrix.Translation((0, 0.040, 0.0085)), (0.0150, 0.012, 0.0016))
        _bm_box(bm, M @ Matrix.Translation((0, -0.020, 0.0035)), (0.0170, 0.010, 0.0060))
        st.append(lib.obj_from_bm("s", bm, mat="zinc", smooth=None))
        # foot of the band
        st.append(lib.box("s", xs - 0.0095, xs + 0.0095, cy - 0.046, cy + 0.046, cz - R - 0.0050, cz - R - 0.0025, mat=BS, bevel=0.0))
        for s in (-1, 1):
            y = cy + s * 0.040
            st.append(lib.box("s", xs - 0.0095, xs + 0.0095, min(y, y + s * 0.0022), max(y, y + s * 0.0022), cz - R - 0.004, cz - math.sqrt(R * R - 0.040 ** 2) - 0.0005,
                              mat=BS, bevel=0.0))
        lib.join(f"ac_strap_{k + 1}", st, asm=cr)
        for s in (-1, 1):
            y = cy + s * 0.030
            rb.append(lib.lathe("r", [(0.0, 0.0), (0.0110, 0.0), (0.0110, 0.006), (0.0090, 0.0215), (0.0110, 0.038), (0.0110, 0.0440), (0.0, 0.0440)],
                                origin=(xs, y, zt + 0.0026), axis=(0, 0, 1), seg=20, mat="rubber"))
            hx.append(((xs, y, zt), (0, 0, -1), 0.0055, 0.0045))
    lib.join("ac_mount_rubbers", rb, asm=cr)
    hexes("ac_cradle_bolts", hx, cr)
    # raw air: duct under the wing-top grille, elbow over the inner wing, long hose to the cover end of the canister
    a = Asm("anc_ac_hose_raw", "Air intake duct and hose", G, parent=ac, out=(0, 1, 0.3),
            info={"Source": "Grille on top of the RH wing"})
    ix, iy = 0.230, cy + 0.030
    corr_hose("hose_air_raw", [(ix, iy, cz - R - 0.002), (ix, iy, 0.905), (0.178, 0.440, 0.900), (0.169, 0.507, 0.945), (0.169, 0.507, 1.070),
                               (0.150, 0.560, 1.092), (0.075, 0.640, 1.092), (0.038, 0.648, 1.092)], 0.0290, a, fillet=0.040, pitch=0.010, depth=0.003,
              cuff=0.020)
    du = [lib.loft("d", [[(x, y, z) for x, y in lib.rect2d(-0.205 + g, 0.034 - g, 0.602 + g, 0.700 - g, 0.014, 4)]
                         for z, g in ((1.0620, 0.012), (1.0680, 0.004), (1.1400, 0.0))], mat="plastic_black", smooth=40),
          stub("d", (0.030, 0.648, 1.0925), (0.062, 0.648, 1.0925), 0.0258, mat="plastic_black"),
          lib.ring("d", (-0.0855, 0.651, 1.060), (-0.0855, 0.651, 1.040), 0.008, 0.005, seg=16, mat="rubber")]
    lib.join("ac_intake_duct", du, asm=a)
    # clean air
    a = Asm("anc_ac_hose_clean", "Corrugated hose to turbocharger", G, parent=ac,
            out=(0.3, 0, 1))
    ti = Vector(S.P_TURBO_AIR_IN)                    # compressor inlet neck (engine.py)
    tn = (Vector((0.38, -0.25, 0.975)) - ti).normalized()
    corr_hose("hose_air_clean", [tuple(ti - tn * 0.010), tuple(ti + tn * 0.215), (0.506, -0.205, 1.004), (0.506, 0.180, 1.052), (0.496, cy, cz), (x1 + 0.003, cy, cz)],
              0.0365, a, fillet=0.075, depth=0.004, cuff=0.030)
    # moulded branch for the breather hose (photos: braided hose rises to it from below)
    bp = Vector(P_BREATHER_AC)
    bd = (Vector((bp.x, cy, cz)) - bp).normalized()
    stub("hose_air_clean_branch", bp + bd * 0.0215, bp - bd * 0.012, 0.0088, wall=0.002, mat="rubber_hose", asm=a)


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


EXH_FL = Vector(S.P_TURBO_EXH_OUT) + Vector((-0.002, -0.002, 0.003))   # turbo elbow flange face
EXH_DN = Vector((0.023, 0.0, -0.042)).normalized()                     # and its axis (engine.py)
EXH_DOWN = [tuple(EXH_FL + EXH_DN * 0.0034), tuple(EXH_FL + EXH_DN * 0.095),
            (0.445, -0.290, 0.530), (0.800, -0.290, 0.530)]
EXH_INTER = [(0.800, -0.290, 0.530), (1.250, -0.290, 0.530), (1.450, -0.290, 0.500),
             (1.515, -0.290, 0.500)]
EXH_SIL = dict(x0=1.560, x1=1.980, y=-0.260, z=0.490, a=0.065, b=0.0525)
EXH_TAIL = [(2.020, -0.262, 0.490), (2.100, -0.265, 0.497), (2.240, -0.270, 0.630),
            (2.500, -0.270, 0.630), (2.680, -0.290, 0.500), (2.800, -0.330, 0.480),
            (2.878, -0.420, 0.480), (2.878, -0.800, 0.480)]      # out behind the mudflap


def _exhaust():
    ex = Asm("anc_exhaust", "Exhaust system", G, out=(0, 0, -1), info={
        "Routing": "Along the LH side",
        "Mounting": "Rubber mountings",
    })
    # ---- downpipe ---------------------------------------------------------------
    dp = Asm("anc_exh_downpipe", "Front pipe (downpipe)", G, parent=ex, out=(0, 0, -1),
             info={"Fixing": "3-stud flange to the turbocharger",
                   "Feature": "Flexible braided section"})
    E0, a0 = EXH_FL, EXH_DN
    pipe("exh_downpipe", EXH_DOWN, PIPE_R, wall=0.002, seg=24, fillet=0.07, n=10,
         mat="exhaust", asm=dp)
    # the flange follows the three studs of the turbo elbow, which engine.py lays out in its mirrored frame
    lobes = [math.radians(a) for a in (0, 120, 240)]
    fx = lib._axis_matrix((0, 0, 0), a0).to_3x3()
    mir = Matrix.Diagonal((1, -1, 1))

    def loc(a, r):
        p = fx.inverted() @ (mir @ (fx @ Vector((r * math.cos(a), r * math.sin(a), 0))))
        return p.x, p.y
    tri = lib.fillet2d([loc(a, 0.060) for a in lobes], r=0.014, n=5)
    studs = [lib.circle2d(*loc(a, 0.031), 0.0048, 10) for a in lobes]
    plate("exh_gasket_turbo", tri, E0 + a0 * 0.0022, a0, 0.0012,
          holes=[lib.circle2d(0, 0, 0.0215, 24)] + studs, mat="copper", asm=dp, bevel=0.0)
    plate("exh_flange_turbo", tri, E0 + a0 * 0.0034, a0, 0.007,
          holes=[lib.circle2d(0, 0, 0.0235, 24)] + studs, mat="exhaust", asm=dp)
    hexes("exh_flange_nuts", [(tuple(E0 + a0 * 0.0104 + fx @ Vector((*loc(a, 0.031), 0))), tuple(a0), 0.0065, 0.0055) for a in lobes], dp,
          mat="copper")
    fp = [(0.0245, 0), (0.0290, 0), (0.0290, 0.016)]
    nb = 14
    for k in range(nb):
        h = 0.018 + 0.008 * k
        fp += [(0.0300, h), (0.0345, h + 0.002), (0.0345, h + 0.005), (0.0300, h + 0.007)]
    hL = 0.018 + 0.008 * nb
    fp += [(0.0290, hL + 0.002), (0.0290, hL + 0.018), (0.0245, hL + 0.018)]
    lib.lathe("exh_flex_section", fp, origin=(0.515, -0.290, 0.530), axis=(1, 0, 0), seg=40,
              closed=True, mat="anc_braid", asm=dp, smooth=80)
    # ---- intermediate pipe --------------------------------------------------------
    ip = Asm("anc_exh_inter", "Intermediate pipe", G, parent=ex, out=(0, 0, -1))
    pipe("exh_inter_pipe", EXH_INTER, PIPE_R, wall=0.002, seg=24, fillet=0.12, n=10,
         mat="exhaust", asm=ip)
    _joint("A", 0.800, -0.290, 0.530, dp, ip)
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
          pipe("s", [(1.515, -0.290, 0.500), (x0 + 0.012, -0.290, 0.500)], PIPE_R, wall=0.002,
               seg=24, mat="exhaust"),
          pipe("s", [(x1 - 0.012, -0.262, 0.490), (2.020, -0.262, 0.490)], PIPE_R, wall=0.002,
               seg=24, mat="exhaust")]
    lib.join("exh_silencer", sb, asm=sl)
    _joint("B", 1.515, -0.290, 0.500, ip, sl)
    # ---- tail pipe ------------------------------------------------------------------
    tp = Asm("anc_exh_tailpipe", "Tail pipe", G, parent=ex, out=(0, -0.3, -1),
             info={"Routing": "Over the rear axle",
                   "Outlet": "Behind the LH rear wheel"})
    pipe("exh_tailpipe", EXH_TAIL, PIPE_R, wall=0.002, seg=24, fillet=0.08, n=10,
         slash=((1, 0, 0), 0.9), mat="exhaust", asm=tp)
    _joint("C", 2.020, -0.262, 0.490, sl, tp)

    # ---- hangers: bracket with a peg, round slotted rubber, peg welded to the pipe -----------
    yi = -(S.Y_RAIL - S.RAIL_W / 2)          # inner face of the left side member
    # front: folded plate on the inner face of the rail, long bolt as the peg (IPC p.295, 4-8)
    h = Asm("anc_exh_bracket_front", "Downpipe bracket", G, parent=ex, out=(0, 0.3, 1),
            info={"Type": "Folded bracket with a rubber mounting"})
    xh, yh, zh = 0.705, -0.290, 0.606
    b = [lib.box("b", xh - 0.030, xh + 0.036, yi + 0.0005, yi + 0.0035, 0.548, 0.630, mat="paint_chassis", bevel=0.001),
         lib.prism("b", lib.fillet2d([(yi + 0.0005, 0.560), (yh + 0.016, 0.608), (yh + 0.016, 0.638), (yi + 0.0005, 0.630)], 0.006, 4), "YZ",
                   xh + 0.0330, xh + 0.0360, mat="paint_chassis", bevel=0.0008)]
    lib.join("exh_bracket_front_plate", b, asm=h)
    pz = zh + 0.016
    b = [lib.cyl("p", (xh - 0.036, yh, pz), (xh + 0.040, yh, pz), 0.0050, seg=14, mat="zinc"),
         lib.cyl("p", (xh - 0.036, yh, pz), (xh - 0.0295, yh, pz), 0.0085, seg=6, mat="zinc", smooth=None),
         lib.cyl("p", (xh - 0.0297, yh, pz), (xh - 0.0280, yh, pz), 0.0105, seg=20, mat="zinc"),
         lib.cyl("p", (xh + 0.0360, yh, pz), (xh + 0.0430, yh, pz), 0.0085, seg=6, mat="zinc", smooth=None)]
    lib.join("exh_bracket_front_bolt", b, asm=h)
    hexes("exh_bracket_front_bolts", [((xh - 0.018, yi + 0.0035, 0.618), (0, 1, 0), 0.007, 0.005), ((xh + 0.022, yi + 0.0035, 0.562), (0, 1, 0), 0.007, 0.005)], h)
    _rubber_disc("exh_bracket_front_rubber", xh - 0.013, xh + 0.013, yh, zh, h)
    pz = zh - 0.016
    lib.tube("exh_bracket_front_rod", [(xh + 0.022, yh, pz), (xh - 0.026, yh, pz), (xh - 0.026, yh, 0.5535)], 0.005, seg=12, fillet=0.010,
             mat="exhaust", asm=h)

    def hanger(k, label_, x, y, z, plate_box, bolts, arm, rod):
        h = Asm(f"anc_exh_hanger_{k}", label_, G, parent=ex, out=(0, 0.3, 1) if k < 3 else (0, 0, 1),
                info={"Type": "Round rubber mounting on two pins"})
        b = [lib.box("b", *plate_box, mat="paint_chassis", bevel=0.001), arm] + _pin_arm(x - 0.022, x + 0.026, y, z + 0.016)
        lib.join(f"exh_hanger{k}_bracket", b, asm=h)
        hexes(f"exh_hanger{k}_bolts", bolts, h)
        _rubber_disc(f"exh_hanger{k}_rubber", x - 0.013, x + 0.013, y, z, h)
        r = [lib.tube("r", [(x - 0.022, y, z - 0.016), (x + 0.024, y, z - 0.016)] + rod, 0.005, seg=12, fillet=0.010, mat="exhaust"),
             lib.cone("r", (x - 0.021, y, z - 0.016), (x - 0.029, y, z - 0.016), 0.0074, 0.0035, seg=14, mat="exhaust")]
        lib.join(f"exh_hanger{k}_rod", r, asm=h)
    # 1: intermediate pipe, 2: behind the silencer, 3: tail pipe under the rail
    hanger(1, "Exhaust hanger, intermediate pipe", 1.385, -0.290, 0.577, (1.345, 1.425, yi + 0.0005, yi + 0.0045, 0.545, 0.612),
           [((1.361, yi + 0.0045, 0.598), (0, 1, 0), 0.007, 0.005), ((1.393, yi + 0.0045, 0.558), (0, 1, 0), 0.007, 0.005)],
           lib.box("b", 1.407, 1.413, yi + 0.003, -0.284, 0.586, 0.600, mat="paint_chassis", bevel=0.001), [(1.409, -0.290, 0.531)])
    hanger(2, "Exhaust hanger, silencer", 2.050, -0.285, 0.625, (2.020, 2.084, yi + 0.0005, yi + 0.0045, 0.630, 0.688),
           [((2.032, yi + 0.0045, 0.676), (0, 1, 0), 0.007, 0.005), ((2.058, yi + 0.0045, 0.676), (0, 1, 0), 0.007, 0.005)],
           lib.box("b", 2.072, 2.078, yi + 0.003, -0.279, 0.634, 0.648, mat="paint_chassis", bevel=0.001), [(2.074, -0.282, 0.560), (2.066, -0.268, 0.514)])
    hanger(3, "Exhaust hanger, tail pipe", 2.755, -0.369, 0.535, (2.720, 2.800, -0.395, -0.345, 0.5735, 0.5795),
           [((2.735, -0.370, 0.5735), (0, 0, -1), 0.007, 0.005)],
           lib.box("b", 2.778, 2.784, -0.383, -0.355, 0.545, 0.575, mat="paint_chassis", bevel=0.001), [(2.779, -0.345, 0.5045)])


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
    sy_, sz = -0.486, 1.090                   # line of the brake pedal (interior.py)
    xb = S.X_BULKHEAD
    sv = Asm("anc_brake_servo", "Brake servo and master cylinder", G,
             out=(-1, 0, 0.3), info={"Location": "Bulkhead, LH side (LHD car)"})
    # ---- brake pedal box, IPC p.260: sheet-metal box on the bulkhead, the servo bolts to its front -----
    xp = 0.5640                               # front face of the box
    pb = Asm("anc_brake_pedal_box", "Brake pedal box", G, parent=sv, out=(1, 0, 0),
             info={"Fixing": "Six screws to the bulkhead", "Carries": "Brake servo"})
    side = [(xb - 0.0045, 0.988), (xb - 0.0045, 1.170), (xp + 0.018, 1.170), (xp, 1.146), (xp, 1.034), (xp + 0.030, 1.000)]
    o = lib.prism("b", side, "XZ", sy_ - 0.043, sy_ + 0.043, mat=BS, bevel=0.002)
    lib.boolean_cut(o, [lib.box("cut", xp + 0.0025, xb + 0.01, sy_ - 0.0405, sy_ + 0.0405, 1.0025, 1.1675),
                        lib.cyl("cut", (xp - 0.01, sy_, sz), (xp + 0.01, sy_, sz), 0.022, seg=32)])
    fl = [lib.prism("b", lib.rect2d(sy_ - 0.0515, sy_ + 0.0515, 0.984, 1.176, 0.008, 4), "YZ", xb - 0.0045, xb - 0.0020,
                    holes=[lib.rect2d(sy_ - 0.0405, sy_ + 0.0405, 1.0025, 1.1675, 0.004, 3)], mat=BS, bevel=0.0006),
          lib.prism("b", lib.rect2d(sy_ - 0.0520, sy_ + 0.0520, 0.983, 1.177, 0.008, 4), "YZ", xb - 0.0020, xb - 0.0004,
                    holes=[lib.rect2d(sy_ - 0.0400, sy_ + 0.0400, 1.003, 1.167, 0.004, 3)], mat="felt", bevel=0.0)]
    for s in (-1, 1):                         # plugged holes in the sides
        for x, z, r in ((0.600, 1.122, 0.0150), (0.602, 1.052, 0.0110)):
            fl.append(lib.cyl("b", (x, sy_ + s * 0.0425, z), (x, sy_ + s * 0.0450, z), r, seg=28, mat="rubber", edge=0.0008))
    lib.join("brake_pedal_box", [o] + fl, asm=pb)
    hexes("brake_pedal_box_screws", [((xb - 0.0045, sy_ + s * 0.0465, z), (-1, 0, 0), 0.0048, 0.0045) for s in (-1, 1) for z in (1.000, 1.080, 1.160)], pb)
    # ---- servo: black pressed drum -----------------------------------------------------------------
    s = Asm("anc_servo", "Brake servo", G, parent=sv, out=(-1, 0, 0),
            info={"Type": "Vacuum", "Vacuum Source": "Engine vacuum pump"})
    prof = [(0.0, 0.0), (0.050, 0.0), (0.066, 0.006), (0.092, 0.014), (0.1010, 0.024), (0.1030, 0.036),
            (0.1075, 0.0375), (0.1085, 0.0410), (0.1085, 0.0455), (0.1075, 0.0480), (0.1025, 0.0490), (0.1010, 0.058), (0.0950, 0.074),
            (0.0860, 0.0815), (0.0720, 0.0835), (0.0690, 0.0800), (0.0640, 0.0800), (0.0600, 0.0850),
            (0.0480, 0.0905), (0.0450, 0.0960), (0.0360, 0.0970), (0.0, 0.0970)]
    lib.lathe("servo_body", prof, origin=(xp - 0.0004, sy_, sz), axis=(-1, 0, 0), seg=88,
              mat="anc_gloss_black", asm=s, smooth=50)
    lib.cyl("servo_pushrod", (xp - 0.001, sy_, sz), (xb + 0.004, sy_, sz), 0.0060, seg=16, mat="zinc", asm=s)
    lib.lathe("servo_boot", [(0.0062, 0.0), (0.0200, 0.0), (0.0200, 0.003), (0.0150, 0.007), (0.0190, 0.011), (0.0140, 0.015), (0.0180, 0.019),
                             (0.0130, 0.023), (0.0160, 0.027), (0.0110, 0.032), (0.0062, 0.032)], origin=(xp + 0.0005, sy_, sz), axis=(1, 0, 0), seg=32,
              closed=True, mat="rubber", asm=s)
    vy, vz = sy_ + 0.052, sz + 0.044
    xv = xp - 0.0815
    v = [lib.cyl("v", (xv + 0.004, vy, vz), (xv - 0.006, vy, vz), 0.0130, seg=24, mat="rubber", edge=0.002),
         lib.cyl("v", (xv - 0.004, vy, vz), (xv - 0.018, vy, vz), 0.0085, seg=20, mat="plastic_white", edge=0.001),
         lib.tube("v", [(xv - 0.013, vy, vz), (xv - 0.018, vy + 0.020, vz + 0.012), (xv - 0.022, vy + 0.040, vz + 0.018)], 0.0050, seg=14, fillet=0.012,
                  mat="plastic_white")]
    lib.join("servo_check_valve", v, asm=s)
    a = Asm("anc_servo_hose", "Brake servo vacuum hose", G, parent=sv, out=(0, 0.5, 1))
    # from the outlet of the vacuum pump on the right of the block (engine.py), round the back of the engine
    hose("hose_servo_vacuum", [(xv - 0.0195, vy + 0.024, vz + 0.0138), (xv - 0.026, vy + 0.062, vz + 0.022), (0.450, -0.318, 1.085), (0.470, -0.300, 0.950),
                               (0.447, -0.150, 0.925), (0.447, 0.100, 0.932), (0.425, 0.178, 0.955), (0.300, 0.200, 0.925), (0.1775, 0.182, 0.945, 0.03),
                               (0.1775, 0.178, 0.882)],
         0.0085, a, fillet=0.045, wall=0.0035, seg=14, clip=(1, 1), off=0.008)
    # ---- tandem master cylinder: silver casting hanging under the reservoir ----------------------------
    m = Asm("anc_master_cylinder", "Brake master cylinder", G, parent=sv, out=(-1, 0, 0),
            info={"Type": "Tandem, two circuits"})
    xs = xp - 0.0978           # front face of the servo
    mc = [lib.lathe("m", [(0.0, 0.0), (0.0190, 0.0), (0.0190, 0.052), (0.0175, 0.055), (0.0175, 0.106), (0.0155, 0.110), (0.0155, 0.117), (0.0, 0.117)],
                    origin=(xs, sy_, sz), axis=(-1, 0, 0), seg=32, mat="alu_cast"),
          plate("m", ellipse(0.0400, 0.0230, 36, power=2.0), (xs - 0.009, sy_, sz), (1, 0, 0),
                0.009, mat="alu_cast"),
          lib.cyl("m", (xs - 0.030, sy_, sz + 0.012), (xs - 0.030, sy_, sz + 0.0275), 0.0120, seg=20, mat="alu_cast"),
          lib.cyl("m", (xs - 0.082, sy_, sz + 0.012), (xs - 0.082, sy_, sz + 0.0275), 0.0120, seg=20, mat="alu_cast")]
    ports = ((xs - 0.046, -1), (xs - 0.096, -1), (xs - 0.096, 1))       # two to the valve, one straight to the LH front brake
    for x, sd in ports:
        mc.append(lib.cyl("m", (x, sy_ + sd * 0.012, sz - 0.004), (x, sy_ + sd * 0.0225, sz - 0.004), 0.0085, seg=18, mat="alu_cast", edge=0.001))
    lib.join("master_cylinder_body", mc, asm=m)
    lib.join("master_cylinder_grommets", [lib.cyl("g", (xs - q, sy_, sz + 0.0265), (xs - q, sy_, sz + 0.0330), 0.0135, seg=20, mat="rubber", edge=0.001)
                                          for q in (0.030, 0.082)], asm=m)
    hexes("master_cylinder_nuts", [((xs - 0.009, sy_, sz + 0.031), (-1, 0, 0), 0.0065, 0.006),
                                   ((xs - 0.009, sy_, sz - 0.031), (-1, 0, 0), 0.0065, 0.006)], m)
    hexes("brake_pipe_unions", [((x, sy_ + sd * 0.0225, sz - 0.004), (0, sd, 0), 0.0055, 0.009) for x, sd in ports], m)
    zp = sz - 0.004
    for k, ((xp_, sd), xj) in enumerate(zip(ports[:2], (JX1 - 0.013, JX0 + 0.013))):
        yq = JY - 0.004 - 0.009 * k
        pipe(f"brake_pipe_{k + 1}", [(xp_, sy_ - 0.030, zp), (xp_, yq - 0.004, zp), (xp_, yq - 0.004, 0.992 - 0.0065 * k), (xj, yq - 0.002, 0.992 - 0.0065 * k, 0.010),
                                     (xj, JY, 0.984 - 0.002 * k, 0.004), (xj, JY, 0.9745)], 0.0024, wall=0, seg=8, fillet=0.012, mat="steel", asm=m)
    # ---- reservoir: cream trapezoid tub with a waist, yellow cap with the level switch -------------------
    r = Asm("anc_brake_reservoir", "Brake fluid reservoir", G, parent=sv, out=(0, 0, 1))
    rx0, rx1 = xs - 0.112, xs - 0.004

    def sec(g, z, rad=0.010):
        return [(x, y, z) for x, y in lib.rect2d(rx0 + g, rx1 - g, sy_ - 0.0400 + g, sy_ + 0.0400 - g, rad, 5)]
    cxr = xs - 0.056
    rv = [lib.loft("r", [sec(0.0140, sz + 0.0325), sec(0.0110, sz + 0.0350), sec(0.0035, sz + 0.0620), sec(0.0030, sz + 0.0640), sec(0.0, sz + 0.0645),
                         sec(0.0, sz + 0.0700), sec(0.0030, sz + 0.0705), sec(0.0050, sz + 0.0810), sec(0.0090, sz + 0.0850), sec(0.0160, sz + 0.0865)],
                   mat="anc_reservoir", smooth=45),
          lib.cyl("r", (cxr, sy_, sz + 0.0855), (cxr, sy_, sz + 0.0935), 0.0205, seg=36, mat="anc_reservoir")]
    lib.join("brake_reservoir", rv, asm=r)
    zc = sz + 0.0900
    c = [lib.prism("c", star(0.0265, 0.0250, 22, cxr, sy_), "XY", zc, zc + 0.0125, mat="anc_cap_yellow", bevel=0.0012),
         lib.cyl("c", (cxr, sy_, zc + 0.012), (cxr, sy_, zc + 0.0165), 0.0180, seg=32, mat="anc_reservoir", edge=0.001),
         # flat wing with the two-pin socket of the level switch, pointing to the engine
         lib.prism("c", lib.fillet2d([(cxr - 0.010, sy_ + 0.012), (cxr + 0.010, sy_ + 0.012), (cxr + 0.0075, sy_ + 0.047), (cxr - 0.0075, sy_ + 0.047)], 0.002, 3),
                   "XY", zc + 0.0085, zc + 0.0125, mat="anc_cap_yellow", bevel=0.0006),
         lib.box("c", cxr - 0.0075, cxr + 0.0075, sy_ + 0.034, sy_ + 0.050, zc + 0.0045, zc + 0.0160, mat="anc_cap_yellow", bevel=0.0012),
         lib.box("c", cxr - 0.0065, cxr + 0.0065, sy_ + 0.0495, sy_ + 0.0620, zc + 0.0055, zc + 0.0150, mat="plastic_black", bevel=0.0012)]
    lib.join("brake_reservoir_cap", c, asm=r)
    pipe("brake_level_lead", [(cxr, sy_ + 0.0610, zc + 0.0100), (cxr + 0.004, sy_ + 0.0800, zc + 0.0080), (0.490, -0.340, 1.170), (0.610, -0.330, 1.196),
                              (xb - 0.0010, -0.330, 1.200)], 0.0030, wall=0, seg=8, fillet=0.03, mat="rubber_hose", asm=r)
    lib.ring("brake_level_lead_grommet", (xb - 0.0045, -0.330, 1.200), (xb - 0.0003, -0.330, 1.200), 0.0080, 0.0028, seg=16, mat="rubber", asm=r)

    # ---- clutch pedal box and master cylinder (IPC p.259, 261) -----------------------------------------
    cy, cz = -0.620, 1.080
    cm = Asm("anc_clutch_master", "Clutch master cylinder", G, out=(-1, 0, 0.3),
             info={"Operation": "Hydraulic"})
    cb = Asm("anc_clutch_pedal_box", "Clutch pedal box", G, parent=cm, out=(1, 0, 0),
             info={"Fixing": "Six screws to the bulkhead", "Carries": "Clutch master cylinder"})
    xc = 0.5760
    side = [(xb - 0.0045, 0.988), (xb - 0.0045, 1.140), (xc + 0.012, 1.140), (xc, 1.130), (xc, 1.034), (xc + 0.026, 1.000)]
    y0, y1 = cy - 0.0400, cy + 0.0360
    o = lib.prism("b", side, "XZ", y0, y1, mat=BS, bevel=0.002)
    lib.boolean_cut(o, [lib.box("cut", xc + 0.0025, xb + 0.01, y0 + 0.0025, y1 - 0.0025, 1.0025, 1.1375),
                        lib.cyl("cut", (xc - 0.01, cy, cz), (xc + 0.01, cy, cz), 0.020, seg=32)])
    fl = [lib.prism("b", lib.rect2d(y0 - 0.0080, y1 + 0.0080, 0.984, 1.146, 0.008, 4), "YZ", xb - 0.0045, xb - 0.0020,
                    holes=[lib.rect2d(y0 + 0.0025, y1 - 0.0025, 1.0025, 1.1375, 0.004, 3)], mat=BS, bevel=0.0006),
          lib.prism("b", lib.rect2d(y0 - 0.0085, y1 + 0.0085, 0.983, 1.147, 0.008, 4), "YZ", xb - 0.0020, xb - 0.0004,
                    holes=[lib.rect2d(y0 + 0.0030, y1 - 0.0030, 1.003, 1.137, 0.004, 3)], mat="felt", bevel=0.0),
          lib.box("b", xc + 0.014, xb - 0.006, y0 + 0.003, y1 - 0.003, 1.1402, 1.1424, mat=BS, bevel=0.0006)]
    lib.join("clutch_pedal_box", [o] + fl, asm=cb)
    hexes("clutch_pedal_box_screws", [((xb - 0.0045, y, z), (-1, 0, 0), 0.0045, 0.0042) for y in (y0 - 0.0038, y1 + 0.0038) for z in (1.000, 1.066, 1.132)]
          + [((x, y, 1.1424), (0, 0, 1), 0.0034, 0.0024) for x in (xc + 0.020, xc + 0.052) for y in (y0 + 0.010, y1 - 0.010)], cb)
    b = [lib.lathe("b", [(0.0, 0.0), (0.0165, 0.0), (0.0165, 0.040), (0.0150, 0.043), (0.0150, 0.080), (0.0125, 0.084), (0.0125, 0.090), (0.0, 0.090)],
                   origin=(xc - 0.0006, cy, cz), axis=(-1, 0, 0), seg=32, mat="alu_cast"),
         plate("b", ellipse(0.036, 0.0200, 32, power=2.0), (xc - 0.0080, cy, cz), (1, 0, 0), 0.0074, mat="alu_cast"),
         lib.cone("b", (xc - 0.046, cy, cz + 0.008), (xc - 0.044, cy, cz + 0.024), 0.0135, 0.0225, seg=32, mat="alu_cast"),
         lib.cyl("b", (xc - 0.044, cy, cz + 0.0235), (xc - 0.044, cy, cz + 0.052), 0.0225, edge=0.001, seg=36, mat="alu_cast")]
    lib.join("clutch_master_body", b, asm=cm)
    lib.prism("clutch_master_cap", star(0.0252, 0.0238, 24, xc - 0.044, cy), "XY", cz + 0.0500, cz + 0.0640, mat="plastic_black", asm=cm, bevel=0.002)
    lib.cyl("clutch_master_pushrod", (xc - 0.001, cy, cz), (xb + 0.004, cy, cz), 0.0045, seg=14, mat="zinc", asm=cm)
    xf = xc - 0.0906
    hexes("clutch_master_nuts", [((xc - 0.0080, cy, cz + 0.028), (-1, 0, 0), 0.0065, 0.006),
                                 ((xc - 0.0080, cy, cz - 0.028), (-1, 0, 0), 0.0065, 0.006),
                                 ((xf, cy, cz), (-1, 0, 0), 0.0085, 0.013),                 # adaptor (p.261, 10)
                                 ((xf - 0.013, cy, cz), (-1, 0, 0), 0.0060, 0.009)], cm)
    # steel pipe: down in front of the pedal boxes, across the bulkhead over the steering column, then to the
    # flexible hose along the bell housing to the slave cylinder, low on the left (P_SLAVE in transmission.py)
    yh, zh = -0.2620, 0.7960
    su = (0.450, -0.2175, 0.598)                     # hose union of the slave cylinder, points -Y
    pipe("clutch_pipe", [(xf - 0.020, cy, cz), (xf - 0.034, cy, cz), (xf - 0.034, cy, 0.9665), (0.620, cy, 0.9665), (0.6280, -0.560, 0.9665), (0.6280, -0.436, 0.9665, 0.010),
                         (0.6280, -0.430, 1.0140, 0.010), (0.6280, -0.352, 1.0140, 0.010), (0.6280, -0.346, 0.9700, 0.010), (0.6280, yh, 0.9620), (0.6280, yh, zh + 0.004)], 0.0028,
         wall=0, seg=8, fillet=0.012, mat="steel", asm=cm)
    line("clutch_hose", [(0.6280, yh, zh - 0.0095), (0.6280, yh, 0.735), (0.540, -0.246, 0.668), (0.450, -0.2420, 0.655), (0.450, -0.2420, 0.598, 0.013),
                         su], 0.005, cm, fillet=0.030, seg=12)
    lib.box("clutch_hose_bracket", 0.6170, xb - 0.0003, yh - 0.012, yh + 0.012, zh - 0.0015, zh + 0.0015, mat="zinc", asm=cm, bevel=0.0006)
    hexes("clutch_unions", [((0.6280, yh, zh + 0.0015), (0, 0, 1), 0.0065, 0.009), ((0.6280, yh, zh - 0.0015), (0, 0, -1), 0.0070, 0.008)], cm)
    saddles("clutch_pipe_clips", [((0.6280, yh, 0.880), (0, 0, 1), 0.0028, (xb - 0.6280, 0, 0))], cm)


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
    # differential valve: turned body lying fore-and-aft, end plug, boss with the two inlet ports (IPC p.266, 10)
    j = [lib.cyl("j", (JX0, JY, 0.9535), (JX1, JY, 0.9535), 0.0110, seg=28, mat="brass", edge=0.0015),
         lib.cyl("j", (JX1 - 0.001, JY, 0.9535), (JX1 + 0.006, JY, 0.9535), 0.0105, seg=6, mat="brass", smooth=None),
         lib.box("j", JX0 + 0.004, JX1 - 0.004, JY - 0.0100, JY + 0.0100, 0.9540, JZ1, mat="brass", bevel=0.002),
         lib.box("j", JX0 + 0.001, JX0 + 0.015, JY - 0.0100, JY + 0.0100, 0.9450, 0.9600, mat="brass", bevel=0.0015),
         lib.prism("j", [(JX0 - 0.004, zt(JX0 - 0.004)), (JX1 + 0.004, zt(JX1 + 0.004)),
                         (JX1 + 0.004, JZ0), (JX0 - 0.004, JZ0)], "XZ", JY - 0.012, JY + 0.012,
                   mat=BS, bevel=0.0)]
    lib.join("brake_junction", j, asm=bp)
    un((JX1 - 0.013, JY, JZ1), (0, 0, 1))
    un((JX0 + 0.013, JY, JZ1), (0, 0, 1))
    zj = 0.954
    yfl, yre = -0.470, JY              # LH front pipe comes straight from the master cylinder (IPC p.265, 3)
    un((JX0, yre, zj), (-1, 0, 0))
    un((JX1 + 0.006, JY, zj), (1, 0, 0))

    # front lines: down to the side member and forward to a hose bracket behind the wheel
    def tail(s, xd, yd):
        return [(xd, yd, 0.700), (xd, s * 0.480, 0.640), (0.385, s * (yo + 0.0055), 0.615),
                (0.270, s * (yo + 0.0055), 0.615, 0.010), (0.255, s * 0.422, 0.615, 0.010),
                (0.2335, s * 0.422, 0.615)]

    xv = 0.415                                      # in front of the LH footwell
    xp3 = 0.5640 - 0.0978 - 0.096              # third port of the master cylinder, inboard side
    xfl = 0.404                                    # a pipe's width ahead of the rear line
    steel("brake_line_FL", [(xp3, -0.4560, 1.086), (xp3, -0.4400, 1.086, 0.008), (xp3, -0.4400, 1.000), (xfl, yfl, 0.930)] + tail(-1, xfl, yfl))
    # front right: across the bulkhead and down the RH inner wing
    xf, yw, zc = xb - 0.0055, 0.549, 1.190
    YV = -0.5545                                    # riser between the two pedal boxes
    steel("brake_line_FR", [(JX1 + 0.013, JY, zj), (0.560, JY, zj + 0.001), (0.590, YV, zj + 0.001), (xf, YV, zj + 0.001), (xf, YV, zc), (xf, yw, zc),
                            (0.412, yw, zc), (0.412, yw, 0.775, 0.010), (0.412, 0.532, 0.745, 0.010)] + tail(1, 0.412, 0.532))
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
    tx, ty, tz = 2.360, -0.240, 0.4530
    lib.box("brake_tee_rear", tx - 0.011, tx + 0.011, ty - 0.012, ty + 0.012, 0.4445, 0.4615,
            mat="brass", asm=bp, bevel=0.0015)
    # bracket under the tee and its bolt (IPC p.268, 14 and 6)
    lib.box("brake_tee_bracket", tx - 0.016, tx + 0.018, ty - 0.017, ty + 0.017, 0.4412, 0.4443, mat=BS, asm=bp, bevel=0.0006)
    hexes("brake_tee_bolt", [((tx, ty, 0.4615), (0, 0, 1), 0.0060, 0.0045)], bp)
    un((tx - 0.011, ty, tz), (-1, 0, 0))
    un((tx, ty - 0.012, tz), (0, -1, 0))
    un((tx, ty + 0.012, tz), (0, 1, 0))
    line("brake_hose_rear", [(2.1095, -0.318, 0.620), (2.150, -0.318, 0.620),
                             (2.225, -0.318, 0.510), (2.290, -0.262, tz + 0.002), (2.312, ty, tz), (tx - 0.019, ty, tz)],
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
        cl.append(((xfl, yfl, z), (0, 0, -1), R, (0.424 - xfl, 0, 0)))
        cl.append(((xv, yre, z), (0, 0, 1), R, (0.424 - xv, 0, 0)))
    cl.append(((0.412, yw, 0.840), (0, 0, -1), R, (0.424 - 0.412, 0, 0)))
    cl.append(((xf, YV, 1.080), (0, 0, 1), R, (xb - xf, 0, 0)))
    for y in (-0.300, -0.050, 0.240, 0.500):
        cl.append(((xf, y, zc), (0, 1, 0), R, (xb - xf, 0, 0)))
    saddles("brake_pipe_clips", cl, bp, w=0.009)


# --------------------------------------------------------------------------
# heater
# --------------------------------------------------------------------------
def _heater():
    # photos: tall black box on the bulkhead between the air cleaner and the right wing, white label on its front;
    # the outlet into the cab (y 0.285..0.455 in the bulkhead) is covered by a shallow hood behind the air hose
    xb = S.X_BULKHEAD
    ht = Asm("anc_heater", "Heater", G, out=(-1, 0.2, 0.3), info={
        "Contents": "Matrix and blower",
        "Location": "Bulkhead, RH side of engine bay",
    })
    cs = Asm("anc_heater_casing", "Heater casing", G, parent=ht, out=(0, -0.3, 1))
    Y0, Y1, zt = 0.3800, 0.5650, 1.1560
    prof = [(0.4700, 1.020), (0.4700, zt), (xb - 0.0050, zt), (xb - 0.0050, 0.9700), (0.5300, 0.9700)]
    c = lib.prism("c", prof, "XZ", Y0, Y1, mat=BS, bevel=0.0035)
    inner = [(0.4730, 1.0215), (0.4730, zt - 0.003), (xb + 0.01, zt - 0.003), (xb + 0.01, 0.9730), (0.5310, 0.9730)]
    lib.boolean_cut(c, [lib.prism("cut", inner, "XZ", Y0 + 0.003, Y1 - 0.003),
                        lib.box("cut", 0.4950, 0.5900, Y0 - 0.01, Y0 + 0.01, 1.0420, 1.1450)])
    hood = lib.prism("c", [(0.6000, 0.9900), (0.6000, 1.1500), (0.6120, 1.1660), (xb - 0.0050, 1.1660), (xb - 0.0050, 0.9740), (0.6120, 0.9740)],
                     "XZ", 0.2820, Y0 + 0.0008, mat=BS, bevel=0.003)
    ob = [c, hood,
          lib.prism("c", lib.rect2d(0.2760, Y1 + 0.006, 0.9660, 1.1680, 0.006, 3), "YZ", xb - 0.0055, xb - 0.0040, mat=BS, bevel=0.0,
                    holes=[lib.rect2d(0.3000, 0.4500, 0.9850, 1.1500, 0.006, 3)]),
          lib.box("c", 0.4685, 0.4702, Y0 + 0.012, Y1 - 0.012, 1.0320, zt - 0.012, mat=BS, bevel=0.0),
          lib.box("c", 0.4800, 0.6250, Y0 + 0.088, Y0 + 0.092, zt - 0.0005, zt + 0.0025, mat=BS, bevel=0.0008)]
    lib.join("heater_casing", ob, asm=cs)
    label("heater_label", ["LAND ROVER", "HEATER", "12 VOLT", "NEGATIVE", "EARTH"], (0.4684, 0.4240, 1.0780), (0, -1, 0), (0, 0, 1), cs, size=(0.044, 0.066), text=0.0052)
    hx = [((0.4685, y, z), (-1, 0, 0), 0.0045, 0.003) for y in (Y0 + 0.018, Y1 - 0.018) for z in (1.0400, zt - 0.018)]
    hx += [((x, y, zt), (0, 0, 1), 0.0045, 0.003) for x in (0.500, 0.605) for y in (Y0 + 0.016, Y1 - 0.016)]
    hexes("heater_casing_screws", hx, cs)
    lib.prism("heater_bulkhead_seal", lib.rect2d(0.2790, Y1 + 0.003, 0.9690, 1.1660, 0.004, 3), "YZ", xb - 0.0040, xb - 0.0003, mat="felt",
              holes=[lib.rect2d(0.3000, 0.4500, 0.9850, 1.1500, 0.006, 3)], asm=cs, bevel=0.0)
    # matrix slides in from the inboard side
    mx = Asm("anc_heater_matrix", "Heater matrix", G, parent=ht, out=(0, -1, 0))
    fin_core("heater_matrix_core", 0.497, 0.588, 0.396, 0.528, 1.045, 1.142, tubes="Y",
             tube_pitch=0.010, fin_pitch=0.003, mat="brass", asm=mx)
    HX, HZ1, HZ2 = 0.5760, 1.1300, 1.0680
    t = [lib.box("t", 0.4965, 0.5885, 0.3835, 0.3965, 1.0435, 1.1435, mat="brass", bevel=0.003),
         lib.box("t", 0.4965, 0.5885, 0.5275, 0.5405, 1.0435, 1.1435, mat="brass", bevel=0.003),
         lib.box("t", 0.4900, 0.5940, Y0 - 0.0030, Y0 - 0.0005, 1.0370, 1.1500, mat=BS, bevel=0.0008),
         stub("t", (HX, 0.3850, HZ1), (HX, 0.3380, HZ1), 0.0080, wall=0.0015, mat="copper"),
         stub("t", (HX, 0.3850, HZ2), (HX, 0.3380, HZ2), 0.0080, wall=0.0015, mat="copper")]
    lib.join("heater_matrix_tanks", t, asm=mx)
    # blower on the outboard side; its intake duct opens at the grille in the side of the right wing
    bl = Asm("anc_heater_blower", "Heater blower", G, parent=ht, out=(0, 1, 0),
             info={"Type": "Centrifugal, scroll housing", "Drive": "Electric motor"})
    cx, cz, yb = 0.545, 1.046, Y1 + 0.0010
    spiral = []
    for k in range(37):
        a = math.radians(90 + 270 * k / 36)
        r = 0.066 + 0.022 * k / 36
        spiral.append((cx + r * math.cos(a), cz + r * math.sin(a)))
    spiral += [(cx + 0.088, cz + 0.088), (cx + 0.022, cz + 0.088)]
    cc = (cx + 0.012, cz + 0.012)
    inner = [(cc[0] + (x - cc[0]) * 0.93, cc[1] + (z - cc[1]) * 0.93) for x, z in spiral]
    hsg = [lib.prism("h", spiral, "XZ", yb, yb + 0.068, holes=[inner], mat="plastic_black", bevel=0.0),
           lib.prism("h", spiral, "XZ", yb, yb + 0.003, mat="plastic_black", bevel=0.0),
           lib.prism("h", spiral, "XZ", yb + 0.065, yb + 0.068, holes=[lib.circle2d(cx, cz, 0.050, 40)],
                     mat="plastic_black", bevel=0.0),
           lib.ring("h", (cx, yb + 0.067, cz), (cx, yb + 0.091, cz), 0.056, 0.050, seg=48, mat="plastic_black")]
    lib.join("heater_blower_housing", hsg, asm=bl)
    wh = [lib.prism("w", star(0.0625, 0.0575, 40, cx, cz), "XZ", yb + 0.010, yb + 0.060,
                    holes=[lib.circle2d(cx, cz, 0.048, 40)], mat="plastic_grey", bevel=0.0, smooth=None),
          lib.cyl("w", (cx, yb + 0.007, cz), (cx, yb + 0.012, cz), 0.060, seg=40, mat="plastic_grey")]
    lib.join("heater_blower_wheel", wh, asm=bl)
    mt = [lib.cyl("m", (cx, yb + 0.012, cz), (cx, yb + 0.080, cz), 0.031, edge=0.004, mat="steel_dark"),
          lib.cyl("m", (cx, yb + 0.080, cz), (cx, yb + 0.088, cz), 0.010, seg=16, mat="steel")]
    lib.join("heater_blower_motor", mt, asm=bl)
    n = 40
    ring_ = [(cx + 0.0575 * math.cos(2 * math.pi * k / n), cz + 0.0575 * math.sin(2 * math.pi * k / n)) for k in range(n)]

    def sq(k):                                 # the same 40 directions on the rectangle behind the wing grille
        c_, s_ = math.cos(2 * math.pi * k / n), math.sin(2 * math.pi * k / n)
        f = min(0.0700 / max(1e-6, abs(c_)), 0.0530 / max(1e-6, abs(s_)))
        return 0.4430 + c_ * f, 1.0150 + s_ * f
    ya, yz = yb + 0.080, 0.8330
    lib.loft("heater_intake_duct", [[(x, ya, z) for x, z in ring_], [(x, ya + 0.022, z) for x, z in ring_], [(*(lambda q: (q[0], yz - 0.030, q[1]))(sq(k)),) for k in range(n)],
                                    [(*(lambda q: (q[0], yz, q[1]))(sq(k)),) for k in range(n)]], cap=False, mat="plastic_black", asm=bl, smooth=40)
    # hoses: up over the clean-air hose and down to the two unions in the rear face of the head
    a = Asm("anc_heater_hose_in", "Heater hose, feed", G, parent=ht, out=(-0.5, -0.5, 1))
    hose("hose_heater_in", [(HX, 0.3540, HZ1), (HX, 0.1300, 1.1420), (0.5160, 0.0420, 1.1420), (0.4430, 0.0350, 1.1360), (0.4430, 0.0350, 1.0180, 0.018),
                            (0.4120, 0.0350, 1.0180)], 0.0125, a, fillet=0.030, seg=16, off=0.009)
    a = Asm("anc_heater_hose_out", "Heater hose, return", G, parent=ht, out=(-0.5, -0.5, 1))
    hose("hose_heater_out", [(HX, 0.3540, HZ2), (HX, 0.2700, 1.0860), (HX, 0.1800, 1.1080), (0.5200, 0.0880, 1.1100), (0.4430, 0.0750, 1.1060),
                             (0.4430, 0.0750, 1.0180, 0.018), (0.4120, 0.0750, 1.0180)], 0.0125, a, fillet=0.030, seg=16, off=0.009)


# --------------------------------------------------------------------------
# small units
# --------------------------------------------------------------------------
def _fuel_filter():
    # photos: aluminium head at the front of the right inner wing, ahead of and below the expansion tank;
    # IPC p.284: cast head with a two-bolt ear, narrow bracket with a clamp ring, twin steel pipe with one loop
    fx, fy, zh = -0.3780, 0.4580, 1.0480
    ff = Asm("anc_fuel_filter", "Fuel filter", G, out=(-0.3, 0.3, 1), info={
        "Type": "With replaceable filter element",
        "Location": "Front of the RH inner wing",
    })
    yb = 0.5080
    b = [lib.prism("b", lib.fillet2d([(fx - 0.034, 1.006), (fx + 0.034, 1.006), (fx + 0.034, 1.082), (fx + 0.012, 1.092), (fx - 0.012, 1.092),
                                      (fx - 0.034, 1.082)], 0.006, 4), "XZ", yb, yb + 0.0025, mat="anc_gold_zinc", bevel=0.0006),
         lib.box("b", fx - 0.0125, fx + 0.0125, yb, yb + 0.0025, 0.862, 1.010, mat="anc_gold_zinc", bevel=0.0006),
         lib.box("b", fx - 0.0360, fx + 0.0360, yb - 0.0095, yb + 0.0025, 0.972, 0.9745, mat="anc_gold_zinc", bevel=0.0006),
         lib.box("b", fx - 0.0125, fx + 0.0125, yb, 0.5470, 0.8595, 0.8620, mat="anc_gold_zinc", bevel=0.0006),
         lib.box("b", fx - 0.0125, fx + 0.0125, 0.5445, 0.5470, 0.8310, 0.8620, mat="anc_gold_zinc", bevel=0.0006),
         lib.ring("b", (fx, fy, 0.962), (fx, fy, 0.986), 0.0442, 0.0424, seg=48, mat="anc_gold_zinc")]
    for s in (-1, 1):
        b.append(lib.box("b", fx + s * 0.030 - 0.006, fx + s * 0.030 + 0.006, fy + 0.030, yb + 0.001, 0.962, 0.964, mat="anc_gold_zinc", bevel=0.0))
    lib.join("fuel_filter_bracket", b, asm=ff)
    # head: round casting, boss with the bleed screw, ribbed ear outboard
    h = [lib.lathe("h", [(0.0, 0.0), (0.0425, 0.0), (0.0435, 0.003), (0.0435, 0.010), (0.0400, 0.016), (0.0300, 0.026), (0.0180, 0.031), (0.0, 0.031)],
                   origin=(fx, fy, zh - 0.012), axis=(0, 0, 1), seg=48, mat="alu_cast"),
         lib.cyl("h", (fx - 0.012, fy - 0.004, zh + 0.008), (fx - 0.012, fy - 0.004, zh + 0.026), 0.0100, seg=20, mat="alu_cast", edge=0.0015),
         lib.cyl("h", (fx + 0.014, fy + 0.002, zh + 0.008), (fx + 0.014, fy + 0.002, zh + 0.021), 0.0085, seg=20, mat="alu_cast", edge=0.0015),
         lib.cyl("h", (fx + 0.010, fy, zh + 0.004), (fx + 0.010, fy - 0.0440, zh + 0.004), 0.0105, seg=20, mat="alu_cast", edge=0.0015),
         lib.prism("h", lib.fillet2d([(fx - 0.031, zh - 0.006), (fx + 0.031, zh - 0.006), (fx + 0.031, zh + 0.030), (fx - 0.031, zh + 0.030)], 0.010, 5),
                   "XZ", yb - 0.0085, yb - 0.0003, mat="alu_cast", bevel=0.0015)]
    for x in (-0.018, 0.0, 0.018):
        h.append(lib.prism("h", [(fy + 0.012, zh + 0.004), (yb - 0.008, zh + 0.026), (yb - 0.008, zh - 0.004), (fy + 0.030, zh - 0.004)], "YZ",
                           fx + x - 0.0022, fx + x + 0.0022, mat="alu_cast", bevel=0.0006))
    lib.join("fuel_filter_head", h, asm=ff)
    el = Asm("anc_fuel_filter_element", "Fuel filter element", G, parent=ff,
             out=(0, 0, -1))
    prof = [(0.0, -0.002), (0.020, -0.002), (0.034, 0.004), (0.0400, 0.012), (0.0415, 0.020), (0.0415, 0.106), (0.0428, 0.108), (0.0428, 0.114),
            (0.0405, 0.1165), (0.0, 0.1165)]
    c = [lib.lathe("c", prof, origin=(fx, fy, zh - 0.0130 - 0.1165), axis=(0, 0, 1), seg=48, mat="paint_white"),
         lib.cyl("c", (fx, fy, zh - 0.1310), (fx, fy, zh - 0.1470), 0.0150, seg=10, mat="plastic_black", smooth=None),
         lib.cyl("c", (fx, fy, zh - 0.1465), (fx, fy, zh - 0.1580), 0.0060, seg=12, mat="plastic_black")]
    lib.join("fuel_filter_element", c, asm=el)
    hexes("fuel_filter_screws", [((fx + 0.014, fy + 0.002, zh + 0.021), (0, 0, 1), 0.0058, 0.0055),                       # bleed screw
                                 ((fx - 0.022, yb - 0.0085, zh + 0.019), (0, -1, 0), 0.0070, 0.0060), ((fx + 0.022, yb - 0.0085, zh + 0.019), (0, -1, 0), 0.0070, 0.0060),
                                 ((fx, 0.5445, 0.845), (0, -1, 0), 0.0062, 0.0050)], ff)
    # banjo joints of the twin pipe: one on top of the head, one on its inboard side
    j1 = Vector((fx - 0.012, fy - 0.004, zh + 0.0262))
    j2 = Vector((fx + 0.010, fy - 0.0442, zh + 0.004))

    # ---- fuel lines: tank -> lift pump -> filter -> injection pump ---------------------
    fl = Asm("anc_fuel_lines", "Fuel lines", G, out=(0, 0.4, 1), info={
        "Route": "Tank, lift pump, filter, pump",
        "Engine Bay": "Twin steel pipe with banjo ends",
        "Chassis": "Steel pipes on the RH side member",
    })
    lp_out = Vector((0.213, 0.174, 0.860))                # lift pump unions (engine.py), point up
    lp_in = Vector((0.239, 0.174, 0.858))
    ip_in = Vector((-0.045, 0.2495, 0.913))               # injection pump inlet union, points outboard

    def banjo(j, ax):
        ax = Vector(ax)
        return [lib.cyl("j", j, j + ax * 0.0012, 0.0080, seg=20, mat="copper"), lib.cyl("j", j + ax * 0.0012, j + ax * 0.0100, 0.0090, seg=24, mat="zinc", edge=0.001),
                lib.cyl("j", j + ax * 0.0100, j + ax * 0.0112, 0.0080, seg=20, mat="copper"), lib.cyl("j", j + ax * 0.0112, j + ax * 0.0172, 0.0078, seg=6, mat="zinc", smooth=None)]
    lib.join("fuel_banjos", banjo(j1, (0, 0, 1)) + banjo(j2, (0, -1, 0)), asm=fl)
    c1, c2 = j1 + Vector((0, 0, 0.0056)), j2 + Vector((0, -0.0056, 0))

    def loop(c, r, n=20):                                 # one full turn lying in the X-Z plane
        return [(c[0] + r * math.sin(2 * math.pi * k / n), c[1] - 0.0075 * k / n, c[2] - r * math.cos(2 * math.pi * k / n)) for k in range(n + 1)]
    LC = (-0.296, 0.3760, 0.930)
    pa = [tuple(c1 + Vector((0.004, -0.008, 0))), (fx + 0.004, fy - 0.030, c1.z), (-0.352, 0.3990, 1.060), (-0.344, 0.3790, 0.990), (-0.330, 0.3760, 0.908)]
    pa += loop(LC, 0.024) + [(-0.200, 0.366, 0.906), (-0.150, 0.352, 0.906), (-0.080, 0.330, 0.905), (-0.052, 0.300, 0.910), (ip_in.x, 0.276, ip_in.z), (ip_in.x, ip_in.y + 0.002, ip_in.z)]
    pb = [tuple(c2 + Vector((0.008, 0, -0.003))), (-0.350, 0.405, 1.030), (-0.340, 0.3860, 0.980), (-0.326, 0.3845, 0.9005)]
    pb += [(x, y + 0.0085, z - 0.0005) for x, y, z in loop(LC, 0.0315)] + [(-0.200, 0.3735, 0.8985), (-0.150, 0.3595, 0.8985), (-0.078, 0.3375, 0.8975), (0.060, 0.292, 0.888),
                                                                      (0.150, 0.262, 0.886), (lp_out.x, 0.232, 0.900), (lp_out.x, lp_out.y, 0.900, 0.014), tuple(lp_out + Vector((0, 0, -0.001)))]
    for nm, pts in (("injection", pa), ("lift", pb)):
        pipe(f"fuel_pipe_{nm}", pts, 0.0032, wall=0, seg=10, fillet=0.012, n=6, mat="steel", asm=fl)
    hexes("fuel_pipe_nuts", [((ip_in.x, ip_in.y + 0.001, ip_in.z), (0, 1, 0), 0.0066, 0.011), (tuple(lp_out), (0, 0, 1), 0.0066, 0.011),
                             (tuple(lp_in), (0, 0, 1), 0.0066, 0.011)], fl)
    cl = []                                               # double clips that tie the twin pipe together
    for q in ((-0.205, 0.3710, 0.9023), (-0.120, 0.3465, 0.9020)):
        cl.append(lib.box("c", q[0] - 0.006, q[0] + 0.006, q[1] - 0.0085, q[1] + 0.0085, q[2] - 0.0088, q[2] + 0.0088, mat="plastic_black", bevel=0.002))
    lib.join("fuel_pipe_clips", cl, asm=fl)
    # feed from the tank sender: steel pipe on top of the RH side member, then a hose up to the lift pump
    bj = Vector((0.975, 0.600, 0.6643))       # banjo on top of the tank sender unit (chassis.py)
    zr = 0.662
    lib.cyl("fuel_tank_banjo", bj, bj + Vector((0, 0, 0.012)), 0.008, seg=16, mat="zinc", asm=fl)
    e = Vector((0.316, 0.262, 0.735))
    d = Vector((-0.002, -0.038, 0.045)).normalized()
    pipe("fuel_feed_pipe", [(bj.x - 0.007, bj.y - 0.004, bj.z + 0.006), (0.900, 0.560, 0.670),
                            (0.850, 0.470, 0.668), (0.800, 0.376, zr), (0.345, 0.376, zr), (0.318, 0.300, 0.690), tuple(e)], 0.004, wall=0, seg=10, fillet=0.025,
         mat="steel", asm=fl)
    hexes("fuel_feed_union", [(tuple(e - d * 0.004), tuple(d), 0.0065, 0.012)], fl)
    line("fuel_feed_hose", [tuple(e + d * 0.006), (0.310, 0.222, 0.790), (0.292, 0.212, 0.880), (0.262, 0.200, 0.905), (lp_in.x, lp_in.y, 0.903, 0.018), tuple(lp_in + Vector((0, 0, 0.007)))],
         0.005, fl, fillet=0.025)
    saddles("fuel_feed_clips", [((x, 0.376, zr), (1, 0, 0), 0.004, (0, 0, S.Z_RAIL_TOP - zr)) for x in (0.420, 0.580, 0.740)], fl)


def _washer():
    # photos: milky bottle between the expansion tank and the heater, outboard of the air cleaner, blue cap
    w = Asm("anc_washer_bottle", "Windscreen washer bottle", G, out=(0, 0.3, 1), info={
        "Location": "Engine bay inner wing, RH",
    })
    x0, x1, y0, y1 = 0.2080, 0.3980, 0.4340, 0.5400

    def sec(g, z, r=0.020):
        return [(x, y, z) for x, y in lib.rect2d(x0 + g, x1 - g, y0 + g, y1 - g, max(0.005, r - g * 0.6), 5)]
    b = [lib.loft("b", [sec(0.012, 0.926), sec(0.003, 0.933), sec(0.0, 0.942), sec(0.0, 1.022), sec(0.0025, 1.0245), sec(0.0025, 1.0285), sec(0.0, 1.031),
                        sec(0.0, 1.072), sec(0.005, 1.086), sec(0.016, 1.0925)], mat="anc_reservoir", smooth=50)]
    cx, cy = 0.300, 0.4860
    b.append(lib.cyl("b", (cx, cy, 1.090), (cx, cy, 1.106), 0.0245, mat="anc_reservoir", seg=40))
    lib.join("washer_bottle", b, asm=w)
    lib.prism("washer_cap", star(0.0300, 0.0282, 20, cx, cy), "XY", 1.0985, 1.1160, mat="anc_blue_cap", asm=w, bevel=0.002)
    lib.box("washer_cap_grip", cx - 0.017, cx + 0.017, cy - 0.0035, cy + 0.0035, 1.1155, 1.1220, mat="anc_blue_cap", asm=w, bevel=0.0015)
    pm = Asm("anc_washer_pump", "Windscreen washer pump", G, parent=w, out=(-1, 0, 0))
    px, py = 0.352, 0.4210                             # pump in the inboard wall, low, under the air cleaner
    p = [lib.cyl("p", (px, py, 0.934), (px, py, 0.972), 0.0115, edge=0.002, mat="plastic_black"),
         lib.cyl("p", (px, py + 0.016, 0.944), (px, py, 0.944), 0.0065, seg=12, mat="rubber"),
         lib.cyl("p", (px, py, 0.972), (px, py, 0.980), 0.0038, seg=10, mat="plastic_black")]
    lib.join("washer_pump", p, asm=pm)
    xg = S.X_BULKHEAD
    # tube up between bottle and air cleaner, back over the heater and through a grommet in the bulkhead
    pipe("washer_tube", [(px, py, 0.977), (px, 0.4270, 1.000), (px, 0.4280, 1.100), (0.420, 0.4280, 1.166),
                         (0.590, 0.4280, 1.178), (xg - 0.0015, 0.4280, 1.178)], 0.003, wall=0, seg=8, fillet=0.015,
         mat="rubber_hose", asm=pm)
    lib.ring("washer_tube_grommet", (xg - 0.0045, 0.4280, 1.178), (xg - 0.0003, 0.4280, 1.178),
             0.008, 0.0028, seg=16, mat="rubber", asm=pm)
    k = [lib.box("k", x0 + 0.004, x1 - 0.004, y0 + 0.008, 0.5470, 0.9225, 0.9255, mat=BS, bevel=0.0),
         lib.box("k", x0 + 0.004, x1 - 0.004, 0.5445, 0.5470, 0.8950, 0.9255, mat=BS, bevel=0.0),
         lib.box("k", x0 + 0.004, x1 - 0.004, y0 + 0.008, y0 + 0.0105, 0.9225, 0.9330, mat=BS, bevel=0.0)]
    lib.join("washer_bracket", k, asm=w)
    hexes("washer_bracket_screws", [((x, 0.5445, 0.9060), (0, -1, 0), 0.0048, 0.0035) for x in (x0 + 0.020, x1 - 0.020)], w)


def _pas():
    px, py, z0 = -0.2000, -0.4950, 0.9850
    p = Asm("anc_pas_reservoir", "Power steering reservoir", G, out=(0, -0.3, 1), info={
        "Purpose": "Holds the reserve of PAS fluid",
    })
    prof = [(0.0, 0.0), (0.026, 0.0), (0.034, 0.004), (0.0375, 0.012), (0.0385, 0.050), (0.0430, 0.053), (0.0430, 0.057), (0.0410, 0.058), (0.0410, 0.061),
            (0.0430, 0.062), (0.0430, 0.066), (0.0415, 0.069), (0.0400, 0.078), (0.0330, 0.089), (0.0250, 0.094), (0.0235, 0.104), (0.0, 0.104)]
    fs = Vector((px + 0.018, py + 0.006, z0 + 0.003))         # suction spigot, both spigots underneath (IPC p.253)
    rs = Vector((px - 0.016, py - 0.008, z0 + 0.003))         # return spigot
    b = [lib.lathe("b", prof, origin=(px, py, z0), axis=(0, 0, 1), seg=56, mat="plastic_black", smooth=45),
         stub("b", fs, fs + Vector((0, 0, -0.030)), 0.0088, wall=0.002, mat="plastic_black"),
         stub("b", rs, rs + Vector((0, 0, -0.030)), 0.0068, wall=0.002, mat="plastic_black")]
    lib.join("pas_reservoir", b, asm=p)
    # cap: dished disc with eight lugs, vent spigot and vent tube
    zc = z0 + 0.0985
    lug = []
    for k in range(8):
        a = math.pi / 4 * k
        for d, r in ((-0.265, 0.0245), (-0.175, 0.0370), (0.175, 0.0370), (0.265, 0.0245)):
            lug.append((px + r * math.cos(a + d), py + r * math.sin(a + d)))
    c = [lib.prism("c", lug, "XY", zc, zc + 0.0165, mat="plastic_black", bevel=0.0018),
         lib.lathe("c", [(0.0, 0.0210), (0.010, 0.0212), (0.0185, 0.0195), (0.0230, 0.0160), (0.0230, 0.0), (0.0, 0.0)], origin=(px, py, zc), axis=(0, 0, 1), seg=40,
                   mat="plastic_black"),
         lib.cyl("c", (px, py - 0.020, zc + 0.0070), (px, py - 0.0405, zc + 0.0070), 0.0030, seg=12, mat="plastic_black")]
    lib.join("pas_cap", c, asm=p)
    pipe("pas_vent_hose", [(px, py - 0.0385, zc + 0.0070), (px, py - 0.0495, zc + 0.0065), (px, py - 0.0500, 0.930), (px, py - 0.0480, 0.860)], 0.0040, wall=0.001, seg=12,
         fillet=0.010, mat="rubber_hose", asm=p)
    # clamp ring with its tongue bolted to the inner wing
    zk = z0 + 0.022
    k = [lib.ring("k", (px, py, zk), (px, py, zk + 0.020), 0.0402, 0.0384, seg=56, mat=BS),
         lib.box("k", px + 0.0385, px + 0.0560, py - 0.0060, py - 0.0040, zk, zk + 0.020, mat=BS, bevel=0.0),
         lib.box("k", px + 0.0385, px + 0.0560, py + 0.0040, py + 0.0060, zk, zk + 0.020, mat=BS, bevel=0.0),
         lib.cyl("k", (px + 0.049, py - 0.012, zk + 0.010), (px + 0.049, py + 0.012, zk + 0.010), 0.0028, seg=10, mat="zinc"),
         lib.cyl("k", (px + 0.049, py + 0.006, zk + 0.010), (px + 0.049, py + 0.0105, zk + 0.010), 0.0052, seg=6, mat="zinc", smooth=None),
         lib.box("k", px - 0.034, px - 0.018, -0.5555, py - 0.030, zk + 0.002, zk + 0.004, mat=BS, bevel=0.0),
         lib.box("k", px - 0.040, px - 0.012, -0.5555, -0.5530, 0.965, zk + 0.004, mat=BS, bevel=0.0)]
    lib.join("pas_bracket", k, asm=p)
    hexes("pas_bracket_nuts", [((px - 0.026, -0.5530, 0.978), (0, 1, 0), 0.0052, 0.0042), ((px - 0.026, -0.5530, 0.996), (0, 1, 0), 0.0052, 0.0042)], p)
    # ports of the pump on the right of the engine (engine.py) and of the steering box (axles.py)
    pin = Vector((-0.184, 0.232, 0.760))                 # pump inlet, points up
    pout = Vector((-0.184, 0.286, 0.680))                # pump pressure union, points outboard
    bi = Vector(S.P_STEER_BOX_INPUT)
    bu = Vector((1, 0, 0.14)).normalized()
    q_hp = bi + bu * (-0.021) + Vector((0, 0, 0.050))    # top of the pressure port
    q_ret = bi + bu * (-0.075) + Vector((0, 0, 0.059))   # top of the return port
    zx = 0.5840                                           # both lines cross under the crank pulley as steel pipes
    a = Asm("anc_pas_hose_feed", "Power steering hose, reservoir to pump", G, parent=p,
            out=(0, 0.3, -1))
    s0 = (-0.1080, -0.2950)
    s1 = (-0.1560, 0.3020)
    hose("hose_pas_feed", [tuple(fs + Vector((0, 0, -0.005))), (fs.x, fs.y, 0.905, 0.030), (-0.156, -0.415, 0.846, 0.030), (-0.110, -0.300, 0.842, 0.030),
                           (*s0, 0.690)], 0.0118, a, fillet=0.03, wall=0.003, seg=16, off=0.009)
    pipe("pas_feed_pipe", [(*s0, 0.705), (*s0, zx, 0.022), (-0.1560, -0.180, zx, 0.03), (-0.1660, 0.200, zx, 0.03), (*s1, zx + 0.004, 0.022),
                           (*s1, 0.690)], 0.0088, wall=0.0012, seg=16, fillet=0.02, mat="steel", asm=a)
    hose("hose_pas_feed_pump", [(*s1, 0.672), (*s1, 0.778, 0.018), (-0.166, 0.290, 0.7885, 0.016), (pin.x, 0.238, 0.7885, 0.018), (pin.x, pin.y, 0.785, 0.010),
                                (pin.x, pin.y, 0.7485)], 0.0112, a, fillet=0.02, wall=0.0024, seg=16, off=0.008)
    a = Asm("anc_pas_hose_return", "Power steering hose, return from steering box", G, parent=p,
            out=(0, -0.3, -0.6))
    hose("hose_pas_return", [tuple(q_ret + Vector((0, 0, -0.007))), (q_ret.x, q_ret.y, 0.815), (-0.310, -0.440, 0.850), (rs.x, rs.y, 0.875),
                             (rs.x, rs.y, rs.z - 0.007)], 0.0095, a, fillet=0.032, wall=0.0028,
         seg=14, off=0.008)
    a = Asm("anc_pas_hose_pressure", "Power steering pipe, pump to steering box", G, parent=p,
            out=(0, 0.3, -1))
    hose("hose_pas_pressure_pump", [tuple(pout + Vector((0, 0.004, 0))), (pout.x - 0.002, 0.3130, pout.z, 0.012), (pout.x - 0.004, 0.3130, 0.625)], 0.0062, a,
         fillet=0.012, wall=0.002, seg=12, clip=(0, 0))
    pipe("pas_pressure_pipe", [(pout.x - 0.004, 0.3130, 0.640), (pout.x - 0.004, 0.3120, zx - 0.002, 0.018), (-0.1920, 0.200, zx, 0.03), (-0.1840, -0.180, zx, 0.03),
                               (-0.0820, -0.2960, zx + 0.004, 0.020), (-0.0820, -0.2960, 0.700)], 0.0045, wall=0, seg=12, fillet=0.02, mat="steel", asm=a)
    hose("hose_pas_pressure", [(-0.0820, -0.2960, 0.690), (-0.0820, -0.2980, 0.806, 0.028), (-0.1500, -0.3520, 0.822, 0.030), (-0.245, -0.4140, 0.822, 0.030), (q_hp.x, q_hp.y, 0.816, 0.020),
                               (q_hp.x, q_hp.y, q_hp.z + 0.004)], 0.0065, a, fillet=0.03,
         wall=0.0022, seg=12, clip=(0, 0))
    hexes("pas_pressure_unions", [(tuple(pout), (0, 1, 0), 0.0085, 0.010),
                                  (tuple(q_hp + Vector((0, 0, 0.0003))), (0, 0, 1), 0.0085, 0.010),
                                  ((pout.x - 0.004, 0.3130, 0.6400), (0, 0, -1), 0.0078, 0.014), ((-0.0820, -0.2960, 0.6860), (0, 0, 1), 0.0078, 0.014)], a)
    # P-clips of the two pipes on a tab under the timing cover
    k = [lib.ring("k", (-0.1735, 0.046, zx), (-0.1735, 0.058, zx), 0.0104, 0.0086, seg=20, mat="zinc"),
         lib.ring("k", (-0.1885, 0.046, zx), (-0.1885, 0.058, zx), 0.0062, 0.0043, seg=20, mat="zinc"),
         lib.box("k", -0.2000, -0.1580, 0.046, 0.058, zx + 0.0095, zx + 0.0110, mat="zinc", bevel=0.0),
         lib.box("k", -0.1995, -0.1980, 0.046, 0.058, zx + 0.0095, 0.6225, mat="zinc", bevel=0.0)]
    lib.join("pas_pipe_clips", k, asm=a)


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


def label(name, lines, c, right, up, asm, size=(0.05, 0.02), bg="paint_white", fg="plastic_black", text=0.005, t=0.0004,
          lift=0.0):
    """Printed sticker: thin plate with raised print. right / up = reading directions on the car."""
    c, u, v = Vector(c), Vector(right).normalized(), Vector(up).normalized()
    n = u.cross(v).normalized()
    M = Matrix.Translation(c + n * lift) @ Matrix((u, v, n)).transposed().to_4x4()
    obs = []
    if bg:
        bm = bmesh.new()
        _bm_box(bm, M @ Matrix.Translation((0, 0, t / 2)), (size[0], size[1], t))
        obs.append(lib.obj_from_bm("lb", bm, mat=bg, smooth=None))
    k = len(lines)
    for i, s in enumerate(lines):
        try:
            tb = text_bm(s, text, 0.0004)
        except Exception as e:
            print("[ancillaries] WARNING no text:", e)
            break
        tb.transform(M @ Matrix.Translation((0, ((k - 1) / 2 - i) * text * 1.25, t + 0.0001)))
        obs.append(lib.obj_from_bm("lb", tb, mat=fg, smooth=None))
    return lib.join(name, obs, asm=asm)


def _rubber_disc(name, x0, x1, yc, zc, asm):
    """Round exhaust mounting rubber: disc with a waist, two pin holes and two slots (IPC p.295, 297)."""
    def slot(s):
        q = [(yc + s * 0.0205 * math.cos(math.radians(a)), zc + 0.0205 * math.sin(math.radians(a))) for a in range(-34, 35, 17)]
        return q + [(yc + s * 0.0135 * math.cos(math.radians(a)), zc + 0.0135 * math.sin(math.radians(a))) for a in range(34, -35, -17)]
    holes = [lib.circle2d(yc, zc + 0.0160, 0.0052, 12), lib.circle2d(yc, zc - 0.0160, 0.0052, 12), slot(1), slot(-1)]
    xm, w = (x0 + x1) / 2, (x1 - x0) / 2
    o = [lib.prism("r", lib.circle2d(yc, zc, 0.0290, 36), "YZ", x0, x1, holes=holes, mat="rubber", bevel=0.0012)]
    for x in (xm - w * 0.62, xm + w * 0.62):
        o.append(lib.ring("r", (x - w * 0.22, yc, zc), (x + w * 0.22, yc, zc), 0.0312, 0.0285, seg=36, mat="rubber"))
    return lib.join(name, o, asm=asm)


def _pin_arm(x, xa, y, z, r=0.0050):
    """Peg with a retaining head: slides into the mounting rubber."""
    d = 1 if x > xa else -1
    return [lib.cyl("p", (xa, y, z), (x, y, z), r, seg=14, mat="steel_dark"),
            lib.cone("p", (x - d * 0.001, y, z), (x + d * 0.007, y, z), 0.0074, 0.0035, seg=14, mat="steel_dark")]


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
