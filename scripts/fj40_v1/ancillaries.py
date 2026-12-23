"""Engine-bay and under-floor ancillaries of the Toyota Land Cruiser FJ40 (2F, 1976-78, LHD).

Radiator with fan shroud, coolant and heater hoses, air cleaner and its duct to the
carburettor, exhaust system, battery with tray and cables, brake booster with the tandem
master cylinder, clutch master cylinder with its line to the slave cylinder, brake pipes and
flexible hoses, fuel line with in-line filter, ignition coil, voltage regulator, horn,
washer bottle, wiper motor, accelerator rod.

No pipe, hose or cable ends in mid-air: every end sits on a stub, union, grommet or bracket
of this module, or on an interface point of another module (EXTERNAL: the P_* of spec.py and
the points listed below, which were measured on engine.py, transmission.py, axles.py and
interior.py). A hose that slides onto a neighbour's stub ends up to 18 mm behind its tip.
TUBES lists every tube path; audit() measures both ends of each against the rest of the module.

All coordinates are world coordinates in metres (see spec.py).
"""
import math
import bmesh
from mathutils import Vector, Matrix

from carkit import lib, mats
from carkit.lib import Asm
from . import spec as S

G = "ancillaries"

mats.PALETTE.setdefault("anc_black_steel", dict(color=(0.014, 0.014, 0.015), roughness=0.40,
                                                coat=0.3, coat_rough=0.3))
mats.PALETTE.setdefault("anc_rad_brass", dict(color=(0.66, 0.47, 0.17), metallic=1.0,
                                              roughness=0.40, bump=(0.06, 70)))
mats.PALETTE.setdefault("anc_rad_core", dict(color=(0.58, 0.29, 0.15), metallic=1.0,
                                             roughness=0.48))
mats.PALETTE.setdefault("anc_paper", dict(color=(0.80, 0.70, 0.42), roughness=0.9))
mats.PALETTE.setdefault("anc_lead", dict(color=(0.40, 0.41, 0.43), metallic=1.0, roughness=0.5))
mats.PALETTE.setdefault("anc_red", dict(color=(0.50, 0.02, 0.02), roughness=0.5))
mats.PALETTE.setdefault("anc_label", dict(color=(0.80, 0.62, 0.05), roughness=0.5))
mats.PALETTE.setdefault("anc_bakelite", dict(color=(0.045, 0.020, 0.012), roughness=0.35))
mats.PALETTE.setdefault("anc_fluid", dict(color=(0.80, 0.76, 0.60), roughness=0.35,
                                          transmission=0.35))

BS = "anc_black_steel"
BRASS = "anc_rad_brass"

YI = S.Y_RAIL - S.RAIL_W / 2          # inner face of a frame rail (|Y|)
YO = S.Y_RAIL + S.RAIL_W / 2          # outer face
ZT = S.Z_RAIL_TOP                     # top of the rails
XF = S.X_FIREWALL                     # firewall, engine side
YW = S.Y_INNER_WING                   # inner wing walls

# every pipe / hose / cable built by pipe(): (name, path, radius). Used by audit().
TUBES = []
# ends that are open by design: (tube name, 0 = first point | 1 = last point)
OPEN_ENDS = {("air_cleaner_snorkel", 1), ("exh_tailpipe", 1), ("radiator_overflow_tube", 1)}

# interface points that belong to other modules (their stub / union / port is AT the point)
P_CALIPER_L = (0.060, -0.590, 0.450)       # front brake unions on the knuckle tabs (axles.py):
P_CALIPER_R = (0.060, 0.590, 0.450)        # inboard face, the union's axis is Y
P_REAR_TEE = (2.285, -0.050, 0.441)        # top port of the T-piece on the rear axle (axles.py)
P_CLUTCH_SLAVE = (0.556, 0.198, 0.679)     # mouth of the inlet boss on top of the slave cylinder,
                                           # RIGHT of the bell housing (transmission.py)
P_STARTER_TERM = (0.347, 0.2165, 0.742)    # tip of the outboard solenoid terminal (engine.py);
                                           # the stud lies along X, the solenoid is behind it
P_ACCEL_FIREWALL = (0.600, -0.287, 0.905)  # accelerator rod comes through the firewall here
P_THROTTLE_EYE = (0.090, -0.2545, 0.916)   # eye of the carburettor's throttle lever (engine.py)
P_VACUUM_UNION = (0.184, -0.280, 0.945)    # vacuum take-off: union on a bracket modelled HERE
P_COIL_TOWER = (0.2445, 0.2306, 0.9255)    # tip of the distributor cap's centre tower (engine.py:
D_COIL_TOWER = (0.0, 0.4226, 0.9063)       # P_COIL_TOWER); its axis, pointing away from the cap
EXTERNAL = [S.P_EXH_OUT, S.P_CARB_TOP, S.P_THERMOSTAT_OUT, S.P_WATER_PUMP_IN, S.P_HEATER_OUT,
            S.P_HEATER_RETURN, S.P_FUEL_PUMP_IN, S.P_FUEL_TANK_OUT, P_CALIPER_L, P_CALIPER_R,
            P_REAR_TEE, P_CLUTCH_SLAVE, P_ACCEL_FIREWALL, P_COIL_TOWER]

AC_X, AC_Y, AC_Z = S.P_AIR_CLEANER          # drum of the air cleaner, as in the spec
AC_R = 0.110
BOOST_Y = S.P_BRAKE_BOOSTER[1]
BOOST_R = 0.092                             # spec: 0.100, which would touch the inner wing

# fan of the engine (engine.py): X -0.356..-0.326, blade tips at FAN_R round (FAN_Y, FAN_Z)
FAN_Y, FAN_Z, FAN_R = 0.0, 0.830, 0.165

# radiator. body.py's support stands ahead of X = RX0: two uprights with the holes for the
# mounting bolts at |Y| RAD_BOLT_Y, heights RAD_BOLT_Z.
RX0, RX1 = -0.459, -0.415             # tanks, front and rear face
RY = 0.277                            # half width of the tanks
Z_BT0, Z_BT1 = 0.620, 0.695           # bottom tank
Z_TT0, Z_TT1 = 0.966, 1.060           # top tank
RAD_BOLT_Y, RAD_BOLT_Z = 0.317, (0.740, 0.834, 0.928)
_a = math.radians(25)
RAD_TOP_DIR = Vector((math.cos(_a), 0.0, math.sin(_a)))    # top stub points rearward and up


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


def bx(name, x0, x1, y0, y1, z0, z1, **kw):
    """lib.box with a bevel that never exceeds a quarter of the thinnest side."""
    d = min(abs(x1 - x0), abs(y1 - y0), abs(z1 - z0))
    kw.setdefault("bevel", min(0.003, d * 0.25))
    return lib.box(name, x0, x1, y0, y1, z0, z1, **kw)


def clips(name, items, asm, w=0.009):
    """Worm-drive hose clips. items = [(position, axis, hose radius[, facing]), ...];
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
        items.append((P[0] + d * 0.012, d, r))
    if clip[1]:
        d = (P[-2] - P[-1]).normalized()
        items.append((P[-1] + d * 0.012, d, r))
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
    radius, vector from the pipe centre to the panel surface), ...]. The screw tab lies on
    the side (axis x to)."""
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


def fin_core(name, x0, x1, y0, y1, z0, z1, tube_pitch=0.0105, fin_pitch=0.0032, **kw):
    """Down-flow radiator matrix: flat vertical tubes and thin horizontal fins, one mesh."""
    bm = bmesh.new()

    def b(a0, a1, b0, b1, c0, c1):
        _bm_box(bm, Matrix.Translation(((a0 + a1) / 2, (b0 + b1) / 2, (c0 + c1) / 2)),
                (a1 - a0, b1 - b0, c1 - c0))

    n = max(1, int((y1 - y0) / tube_pitch))
    for k in range(n + 1):
        y = y0 + (y1 - y0) * k / n
        b(x0 + 0.003, x1 - 0.003, y - 0.0011, y + 0.0011, z0, z1)
    m = max(1, int((z1 - z0) / fin_pitch))
    for k in range(m + 1):
        z = z0 + (z1 - z0) * k / m
        b(x0, x1, y0, y1, z - 0.0002, z + 0.0002)
    kw.setdefault("smooth", None)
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


def hull2d(circles, n=24):
    """Convex outline round circles [(x, y, r), ...], counter-clockwise."""
    pts = sorted(set((round(cx + r * math.cos(2 * math.pi * k / n), 6),
                      round(cy + r * math.sin(2 * math.pi * k / n), 6))
                     for cx, cy, r in circles for k in range(n)))

    def half(seq):
        out = []
        for q in seq:
            while len(out) >= 2 and ((out[-1][0] - out[-2][0]) * (q[1] - out[-2][1])
                                     - (out[-1][1] - out[-2][1]) * (q[0] - out[-2][0])) <= 0:
                out.pop()
            out.append(q)
        return out[:-1]
    return half(pts) + half(pts[::-1])


def _clip_circle(r, cy, cz, zcut, n=96):
    """Circle (y, z) with everything below zcut cut off flat."""
    a0 = math.asin(max(-1.0, (zcut - cz) / r))
    return [(cy + r * math.cos(a0 + (math.pi - 2 * a0) * k / n),
             cz + r * math.sin(a0 + (math.pi - 2 * a0) * k / n)) for k in range(n + 1)]


def union_nut(p, d, r=0.0048, h=0.009):
    """hexes() item for a pipe union whose free face is at p, body reaching back along -d."""
    p, d = Vector(p), Vector(d).normalized()
    return (tuple(p - d * h), tuple(d), r, h)


# --------------------------------------------------------------------------
# radiator and fan shroud
# --------------------------------------------------------------------------
def _radiator():
    rad = Asm("anc_radiator", "Radiator", G, out=(0, 0, 1), info={
        "Type": "Down-flow, tube and fin",
        "Material": "Brass tanks, copper core",
        "Fan": "Engine-driven, in a steel shroud",
    })
    fx, fy = -0.437, -0.070                       # filler neck
    zn = Z_TT1
    p_top = Vector(S.P_RAD_TOP)
    p_bot = Vector(S.P_RAD_BOTTOM)
    yd, zd = 0.200, 0.640                         # drain tap, rear face of the bottom tank

    fin_core("radiator_core", -0.455, -0.420, -0.272, 0.272, Z_BT1, Z_TT0, mat="anc_rad_core",
             asm=rad)
    # top tank with filler neck and the top hose stub
    tt = lib.prism("t", lib.fillet2d([(RX0, Z_TT0, 0.003), (RX1, Z_TT0, 0.003),
                                      (RX1, Z_TT1, 0.016), (RX0, Z_TT1, 0.016)], n=6),
                   "XZ", -RY, RY, mat=BRASS, bevel=0.0015)
    lib.boolean_cut(tt, [lib.cyl("cut", (fx, fy, zn - 0.030), (fx, fy, zn + 0.010), 0.0165)])
    lib.join("radiator_top_tank", [
        tt,
        bx("t", RX0 - 0.0015, RX1 + 0.0005, -RY, RY, Z_TT0 - 0.004, Z_TT0 + 0.003, mat=BRASS,
           bevel=0.0008),
        lib.ring("t", (fx, fy, zn - 0.003), (fx, fy, zn + 0.0125), 0.021, 0.0165, mat=BRASS),
        lib.ring("t", (fx, fy, zn + 0.010), (fx, fy, zn + 0.013), 0.0245, 0.0165, mat=BRASS),
        stub("t", p_top - RAD_TOP_DIR * 0.030, p_top, 0.019, mat=BRASS),
    ], asm=rad)
    # bottom tank with the bottom hose stub and the drain boss
    bt = lib.prism("t", lib.fillet2d([(RX0, Z_BT0, 0.014), (RX1, Z_BT0, 0.014),
                                      (RX1, Z_BT1, 0.003), (RX0, Z_BT1, 0.003)], n=6),
                   "XZ", -RY, RY, mat=BRASS, bevel=0.0015)
    lib.boolean_cut(bt, [lib.cyl("cut", (RX1 - 0.012, yd, zd), (RX1 + 0.01, yd, zd), 0.004,
                                 seg=16)])
    lib.join("radiator_bottom_tank", [
        bt,
        bx("t", RX0 - 0.0015, RX1 + 0.0005, -RY, RY, Z_BT1 - 0.003, Z_BT1 + 0.004, mat=BRASS,
           bevel=0.0008),
        stub("t", (RX1 - 0.002, p_bot.y, p_bot.z), p_bot, 0.0175, mat=BRASS),
        lib.ring("t", (RX1 - 0.001, yd, zd), (RX1 + 0.004, yd, zd), 0.010, 0.004, seg=20,
                 mat=BRASS),
    ], asm=rad)
    # side brackets: channel soldered to the tanks; the front flange bolts to the uprights of
    # the bib's radiator support (body.py), the rear flange carries the fan shroud
    hx = []
    for s, sn in ((-1, "L"), (1, "R")):
        ya, yb = s * RY, s * (RY + 0.003)
        holes = [lib.circle2d(s * RAD_BOLT_Y, z, 0.0045, 12) for z in RAD_BOLT_Z]
        lib.join(f"radiator_side_bracket_{sn}", [
            bx("b", RX0, RX1, ya, yb, Z_BT0 + 0.004, Z_TT1 - 0.004, mat=BS, bevel=0.0006),
            bx("b", RX1 - 0.003, RX1, ya, s * 0.315, 0.700, 0.964, mat=BS, bevel=0.0006),
            lib.prism("b", lib.rect2d(min(ya, s * 0.335), max(ya, s * 0.335), 0.700, 0.964,
                                      r=0.006), "YZ", RX0, RX0 + 0.003, holes=holes, mat=BS,
                      bevel=0.0006),
        ], asm=rad)
        for z in RAD_BOLT_Z:
            hx.append(((RX0 + 0.003, s * RAD_BOLT_Y, z), (1, 0, 0), 0.0065, 0.005))
            hx.append(((RX0 + 0.003, s * RAD_BOLT_Y, z), (-1, 0, 0), 0.0035, 0.012))
    hexes("radiator_mount_bolts", hx, rad)
    # overflow tube: from the filler neck down inside the left side channel
    yt = -(RY + 0.003 + 0.0045)
    pipe("radiator_overflow_tube", [(fx, fy - 0.019, zn + 0.007), (fx, yt, zn + 0.007),
                                    (fx, yt, 0.650)],
         0.003, wall=0.001, seg=10, fillet=0.012, slash=((1, 0, 0), 0.7), mat=BRASS, asm=rad)
    saddles("radiator_overflow_clips", [((fx, yt, z), (0, 0, 1), 0.003, (0, 0.0045, 0))
                                        for z in (0.940, 0.672)], rad, w=0.008, mat=BRASS)

    # ---- pressure cap ---------------------------------------------------------------
    cap = Asm("anc_rad_cap", "Radiator cap", G, parent=rad, out=(0, 0, 1),
              info={"Type": "Pressure cap, bayonet"})
    zc = zn + 0.0131
    lib.join("radiator_cap", [
        lib.lathe("c", [(0.0, 0.0), (0.0285, 0.0), (0.0295, 0.002), (0.0295, 0.006),
                        (0.0240, 0.0095), (0.0120, 0.0115), (0.0, 0.0115)],
                  origin=(fx, fy, zc), axis=(0, 0, 1), seg=40, mat="steel"),
        bx("c", fx - 0.036, fx + 0.036, fy - 0.006, fy + 0.006, zc, zc + 0.006, mat="steel",
           bevel=0.0015),
    ], asm=cap)
    lib.ring("radiator_cap_seal", (fx, fy, zc - 0.005), (fx, fy, zc), 0.016, 0.009, seg=28,
             mat="rubber", asm=cap)

    # ---- drain tap --------------------------------------------------------------------
    dr = Asm("anc_rad_drain", "Radiator drain tap", G, parent=rad, out=(1, 0, -0.3))
    lib.join("radiator_drain_tap", [
        lib.cyl("d", (RX1 - 0.010, yd, zd), (RX1 + 0.006, yd, zd), 0.0038, seg=14, mat="brass"),
        lib.cyl("d", (RX1 + 0.004, yd, zd), (RX1 + 0.011, yd, zd), 0.0075, seg=6, mat="brass",
                smooth=None),
        lib.cyl("d", (RX1 + 0.011, yd, zd), (RX1 + 0.022, yd, zd), 0.0055, seg=14, mat="brass"),
        lib.cyl("d", (RX1 + 0.017, yd, zd), (RX1 + 0.017, yd, zd - 0.012), 0.003, seg=10,
                mat="brass"),
    ], asm=dr)
    bx("radiator_drain_handle", RX1 + 0.022, RX1 + 0.025, yd - 0.012, yd + 0.012, zd - 0.004,
       zd + 0.004, mat="brass", asm=dr)

    # ---- fan shroud: ring round the engine's fan with a gap where the top hose passes, two
    #      wings bolted to the rear flanges of the side brackets ---------------------------------
    sh = Asm("anc_fan_shroud", "Fan shroud", G, parent=rad, out=(0.6, 0, 1),
             info={"Material": "Pressed steel",
                   "Purpose": "Makes the fan draw through the whole core"})
    ro, ri = FAN_R + 0.0235, FAN_R + 0.0220
    xs0, xs1 = RX1 + 0.0005, -0.340
    g0 = math.acos((p_top.y + 0.036) / ro)        # the gap: 36 mm either side of the hose
    g1 = math.acos((p_top.y - 0.036) / ro)
    n = 96
    ang = [g1 + (2 * math.pi - (g1 - g0)) * k / n for k in range(n + 1)]
    ringp = ([(FAN_Y + ro * math.cos(t), FAN_Z + ro * math.sin(t)) for t in ang]
             + [(FAN_Y + ri * math.cos(t), FAN_Z + ri * math.sin(t)) for t in reversed(ang)])
    parts = [lib.prism("s", ringp, "YZ", xs0, xs1, mat=BS, bevel=0.0)]
    a1 = math.asin((0.964 - FAN_Z) / ro)
    a0 = math.asin((0.700 - FAN_Z) / ro)
    zsb = (0.760, 0.834, 0.908)
    for s in (-1, 1):
        arc = [(s * ro * math.cos(a1 + (a0 - a1) * k / 24), FAN_Z + ro * math.sin(a1 + (a0 - a1) * k / 24))
               for k in range(25)]
        holes = [lib.circle2d(s * 0.297, z, 0.004, 10) for z in zsb]
        parts.append(lib.prism("s", [(s * 0.312, 0.700), (s * 0.312, 0.964)] + arc, "YZ",
                               xs0, xs0 + 0.0015, holes=holes, mat=BS, bevel=0.0))
    sh.add(lib.join("fan_shroud", parts))
    hexes("fan_shroud_bolts", [((xs0 + 0.0015, s * 0.297, z), (1, 0, 0), 0.0055, 0.004)
                               for s in (-1, 1) for z in zsb], sh)


# --------------------------------------------------------------------------
# coolant hoses, heater hoses
# --------------------------------------------------------------------------
def _hoses():
    hs = Asm("anc_cooling_hoses", "Radiator hoses", G, out=(0, 0, 1), info={
        "Top Hose": "Thermostat housing to top tank",
        "Bottom Hose": "Bottom tank to water pump",
    })
    p_top = Vector(S.P_RAD_TOP)
    a = Asm("anc_hose_top", "Radiator top hose", G, parent=hs, out=(0, 0, 1))
    # leaves the stub rising, over the fan; slides 15 mm onto the thermostat housing's stub
    pt = Vector(S.P_THERMOSTAT_OUT)
    hose("hose_rad_top", [tuple(p_top - RAD_TOP_DIR * 0.014), tuple(p_top + RAD_TOP_DIR * 0.070),
                          (-0.262, pt.y, pt.z), (pt.x + 0.015, pt.y, pt.z)], 0.0235, a,
         fillet=0.040, wall=0.0042, off=0.010, clip_face=((0, 0, 1), (0, 0, 1)))
    a = Asm("anc_hose_bottom", "Radiator bottom hose", G, parent=hs, out=(0, -0.3, -1))
    pw = Vector(S.P_WATER_PUMP_IN)
    dw = Vector((-0.35, -0.75, -0.55)).normalized()       # the way the pump's inlet stub points
    pb = S.P_RAD_BOTTOM
    hose("hose_rad_bottom", [(pb[0] - 0.018, pb[1], pb[2]), (-0.330, pb[1], pb[2]),
                             tuple(pw + dw * 0.085), tuple(pw - dw * 0.014)], 0.0218, a,
         fillet=0.040, wall=0.0042, off=0.010, clip_face=((0, -1, 0), (0, -1, 0)))

    # ---- heater hoses: feed from the rear of the head, return to the water pump -----------
    ht = Asm("anc_heater_hoses", "Heater hoses", G, out=(0, 0.3, 1), info={
        "Feed": "From the rear of the cylinder head",
        "Return": "To the water pump",
        "Heater": "In the cab, behind the firewall",
    })
    g_feed, g_ret = (Vector(p) for p in S.P_HEATER_FIREWALL)
    R = 0.0118
    a = Asm("anc_heater_hose_feed", "Heater feed hose", G, parent=ht, out=(0, 0.3, 1))
    po = Vector(S.P_HEATER_OUT)
    hd = Vector((0.6, 0.8, 0.0)).normalized()             # the way the union on the head points
    hose("hose_heater_feed", [tuple(po), tuple(po + hd * 0.045),
                              (0.528, g_feed.y, g_feed.z + 0.002), tuple(g_feed)], R, a,
         fillet=0.035, wall=0.003, clip=(1, 0), seg=14, off=0.007, clip_face=((0, 0, 1), None))
    a = Asm("anc_heater_hose_return", "Heater return pipe and hoses", G, parent=ht,
            out=(0, 1, 0.5))
    pr = S.P_HEATER_RETURN
    yr, zr = 0.322, pr[2]
    yc = 0.150                                            # between the block and the alternator
    hose("hose_heater_return_front", [(pr[0], pr[1] - 0.013, zr), (pr[0], yc, zr),
                                      (-0.150, yc, zr)], R, a, fillet=0.032, wall=0.003, seg=14,
         off=0.008, clip_face=((0, 0, 1), (0, 0, 1)))
    pipe("heater_return_pipe", [(-0.172, yc, zr), (-0.097, yc, zr), (-0.097, yr, zr),
                                (0.462, yr, zr)], 0.008, wall=0.0012, seg=14, fillet=0.022,
         mat="zinc", asm=a)
    hose("hose_heater_return_rear", [(0.435, yr, zr), (0.500, yr, zr), (0.545, g_ret.y, g_ret.z),
                                     tuple(g_ret)], R, a, fillet=0.035, wall=0.003, clip=(1, 0),
         seg=14, off=0.010)
    # grommets in the firewall (the holes are body.py's)
    for nm, g in (("feed", g_feed), ("return", g_ret)):
        lib.lathe(f"heater_grommet_{nm}", [(R, 0.0), (0.018, 0.0), (0.018, 0.004), (0.015, 0.0065),
                                           (R, 0.0065)], origin=(XF - 0.0068, g.y, g.z),
                  axis=(1, 0, 0), seg=28, closed=True, mat="rubber", asm=ht)


# --------------------------------------------------------------------------
# air cleaner
# --------------------------------------------------------------------------
def _air_cleaner():
    cx, cy, cz = AC_X, AC_Y, AC_Z
    R = AC_R
    z0 = cz - 0.060                                 # floor of the drum
    pc = Vector(S.P_CARB_TOP)
    # axis of the duct: from the drum axis, rising a little, to the axis of the carburettor
    A = Vector((cx, cy, cz))
    B = Vector((pc.x, pc.y, pc.z + 0.036))
    dist = math.hypot(B.x - A.x, B.y - A.y)         # drum axis to carburettor axis, in plan
    w = (B - A) / dist                              # advance per metre of plan distance
    u = Vector((w.x, w.y, 0.0)).normalized()

    def on(d):
        return A + w * d

    ac = Asm("anc_air_cleaner", "Air cleaner", G, out=(0, -0.2, 1), info={
        "Type": "Dry paper element",
        "Location": "Left of the engine, on the inner wing",
        "Feeds": "Two-barrel downdraught carburettor",
    })
    # ---- drum ---------------------------------------------------------------------------
    body = Asm("anc_ac_body", "Air cleaner body", G, parent=ac, out=(0, 0, -1))
    drum = lib.lathe("d", [(0.0, 0.0), (R - 0.005, 0.0), (R, 0.005), (R, 0.108),
                           (R - 0.002, 0.108), (R - 0.002, 0.007), (R - 0.006, 0.003),
                           (0.0, 0.003)],
                     origin=(cx, cy, z0), axis=(0, 0, 1), seg=72, closed=True, mat=BS)
    lib.boolean_cut(drum, [lib.cyl("cut", on(R - 0.020), on(R + 0.015), 0.0202, seg=32),
                           lib.cyl("cut", (cx - R - 0.015, cy, cz), (cx - R + 0.020, cy, cz),
                                   0.0282, seg=32)])
    lib.join("air_cleaner_drum", [
        drum,
        lib.ring("d", on(R - 0.003), on(R + 0.026), 0.0215, 0.0202, mat=BS),
        lib.ring("d", (cx - R + 0.004, cy, cz), (cx - R - 0.012, cy, cz), 0.0305, 0.0285, mat=BS),
        lib.cyl("d", (cx, cy, z0 + 0.002), (cx, cy, z0 + 0.128), 0.003, seg=12, mat="zinc"),
        lib.cyl("d", (cx, cy, z0 + 0.003), (cx, cy, z0 + 0.010), 0.012, seg=20, mat=BS),
    ], asm=body)
    # ---- lid and wing nut -----------------------------------------------------------------
    lid = Asm("anc_ac_lid", "Air cleaner lid", G, parent=ac, out=(0, 0, 1),
              info={"Fixing": "One wing nut"})
    lib.lathe("air_cleaner_lid", [(0.0035, 0.1175), (0.030, 0.1175), (R - 0.015, 0.1125),
                                  (R + 0.003, 0.1105), (R + 0.003, 0.101), (R + 0.0015, 0.101),
                                  (R + 0.0015, 0.109), (R - 0.015, 0.111), (0.030, 0.116),
                                  (0.0035, 0.116)], origin=(cx, cy, z0), axis=(0, 0, 1), seg=72,
              closed=True, mat=BS, asm=lid)
    wn = Asm("anc_ac_wing_nut", "Wing nut", G, parent=ac, out=(0, 0, 1))
    zn = z0 + 0.1175
    lib.join("air_cleaner_wing_nut", [
        lib.cyl("w", (cx, cy, zn), (cx, cy, zn + 0.0015), 0.011, seg=20, mat="zinc"),
        lib.cyl("w", (cx, cy, zn + 0.0015), (cx, cy, zn + 0.010), 0.0065, seg=16, mat="zinc"),
        lib.prism("w", [(cx + dx, zn + dz) for dx, dz in (
            (-0.019, 0.004), (-0.021, 0.016), (-0.015, 0.017), (-0.006, 0.008), (0.006, 0.008),
            (0.015, 0.017), (0.021, 0.016), (0.019, 0.004))], "XZ", cy - 0.0016, cy + 0.0016,
                  mat="zinc", bevel=0.0006),
    ], asm=wn)
    # ---- paper element ----------------------------------------------------------------------
    el = Asm("anc_ac_element", "Air cleaner element", G, parent=ac, out=(0, 0, 1),
             info={"Type": "Pleated paper, replaceable"})
    lib.prism("air_cleaner_element", star(R - 0.020, R - 0.027, 48, cx, cy), "XY", z0 + 0.008,
              z0 + 0.100, holes=[lib.circle2d(cx, cy, R - 0.044, 40)], mat="anc_paper", asm=el,
              bevel=0.0, smooth=None)
    for nm, za, zb in (("bottom", z0 + 0.0045, z0 + 0.008), ("top", z0 + 0.100, z0 + 0.1035)):
        lib.ring(f"air_cleaner_element_cap_{nm}", (cx, cy, za), (cx, cy, zb), R - 0.018,
                 R - 0.046, seg=56, mat="rubber", asm=el)
    lib.ring("air_cleaner_element_mesh", (cx, cy, z0 + 0.008), (cx, cy, z0 + 0.100), R - 0.0443,
             R - 0.0452, seg=40, mat="zinc", asm=el)
    # ---- intake snorkel ---------------------------------------------------------------------
    sn = Asm("anc_ac_snorkel", "Intake snorkel", G, parent=ac, out=(-1, 0, 0))
    pipe("air_cleaner_snorkel", [(cx - R + 0.002, cy, cz), (cx - R - 0.135, cy, cz)], 0.0282,
         wall=0.0015, seg=28, slash=((0, 0, 1), -0.7), mat=BS, asm=sn)
    clips("air_cleaner_snorkel_clip", [((cx - R - 0.005, cy, cz), (1, 0, 0), 0.0305, (0, -1, 0))],
          sn)
    # ---- bracket on the inner wing --------------------------------------------------------------
    br = Asm("anc_ac_bracket", "Air cleaner bracket", G, parent=ac, out=(0, -0.3, -1),
             info={"Mounting": "Bolted to the left inner wing"})
    yw = -(YW - 0.002)
    b = [bx("b", cx - 0.075, cx + 0.075, yw, cy + 0.030, z0 - 0.0035, z0 - 0.0005, mat=BS,
            bevel=0.0006),
         bx("b", cx - 0.075, cx + 0.075, yw, yw + 0.003, z0 - 0.085, z0 - 0.0005, mat=BS,
            bevel=0.0006)]
    for x in (cx - 0.075, cx + 0.072):
        b.append(lib.prism("b", [(yw + 0.003, z0 - 0.0035), (cy - 0.020, z0 - 0.0035),
                                 (yw + 0.003, z0 - 0.075)], "YZ", x, x + 0.003, mat=BS,
                           bevel=0.0005))
    lib.join("air_cleaner_bracket", b, asm=br)
    hexes("air_cleaner_bracket_bolts",
          [((x, yw + 0.003, z0 - 0.050), (0, 1, 0), 0.0065, 0.005) for x in (cx - 0.045, cx + 0.045)]
          + [((x, cy - 0.030, z0 - 0.0035), (0, 0, -1), 0.006, 0.005) for x in (cx - 0.040, cx + 0.040)],
          br)
    # ---- duct to the carburettor: elbow sitting on the air horn, corrugated hose ----------------
    du = Asm("anc_ac_duct", "Air duct to the carburettor", G, parent=ac, out=(0, 0.3, 1),
             info={"Connects": "Air cleaner to the carburettor air horn"})
    elbow = lib.lathe("e", [(0.0420, -0.015), (0.0445, -0.015), (0.0445, 0.060), (0.0375, 0.070),
                            (0.0, 0.072), (0.0, 0.0695), (0.0365, 0.0675), (0.0420, 0.0590)],
                      origin=tuple(pc), axis=(0, 0, 1), seg=48, closed=True, mat="alu_cast")
    lib.boolean_cut(elbow, [lib.cyl("cut", on(dist - 0.052), on(dist - 0.030), 0.0202, seg=32)])
    lib.join("air_duct_elbow", [
        elbow,
        lib.ring("e", on(dist - 0.072), on(dist - 0.042), 0.0215, 0.0202, mat="alu_cast"),
    ], asm=du)
    clips("air_duct_elbow_clip", [((pc.x, pc.y, pc.z - 0.008), (0, 0, 1), 0.0447, tuple(-u))], du)
    corr_hose("air_duct_hose", [tuple(on(R + 0.003)), tuple(on(dist - 0.047))], 0.026, du,
              fillet=0.0, pitch=0.008, depth=0.003, cuff=0.020, wall=0.0045)


# --------------------------------------------------------------------------
# exhaust
# --------------------------------------------------------------------------
PIPE_R = 0.025
SOCK_R = 0.0285                       # slip-joint sockets
EY, EZ = -0.250, 0.470                # front pipe inside the left rail
SY, SZ = -0.190, 0.500                # silencer axis
TZ = 0.485                            # tail pipe under the cross-members

Z_EXH_JOINT = S.P_EXH_OUT[2] - 0.0012  # under the gasket
EXH_DOWN = [(S.P_EXH_OUT[0], S.P_EXH_OUT[1], Z_EXH_JOINT), (0.300, -0.245, 0.450, 0.085), (0.660, EY, 0.450), (0.760, EY, EZ),
            (0.835, EY, EZ)]
EXH_FRONT = [(0.835, EY, EZ), (1.260, EY, EZ), (1.440, SY, SZ), (1.495, SY, SZ)]
EXH_TAIL = [(1.980, SY, TZ), (2.110, SY, TZ), (2.220, SY, 0.560), (2.350, SY, 0.560),
            (2.600, SY, 0.487), (2.800, SY, 0.487), (2.960, -0.240, 0.430), (3.100, -0.240, 0.430)]


def _clamp(tag, x, y, z, asm, label):
    """U-bolt clamp round a slip joint at (x, y, z), pipe axis along X."""
    cl = Asm(f"anc_exh_clamp_{tag}", label, G, parent=asm, out=(0, 0.3, -1))
    R = SOCK_R + 0.004
    zb = z - SOCK_R - 0.012
    arc = [(x, y - R * math.cos(math.pi * k / 16), z + R * math.sin(math.pi * k / 16))
           for k in range(17)]
    lib.tube(f"exh_clamp_ubolt_{tag}", [(x, y - R, zb - 0.010)] + arc + [(x, y + R, zb - 0.010)],
             0.004, seg=10, mat="zinc", asm=cl)
    a1 = math.asin(0.008 / (SOCK_R + 0.0003))
    cut = [(y + (SOCK_R + 0.0003) * math.cos(-a1 - (math.pi - 2 * a1) * k / 16),
            z + (SOCK_R + 0.0003) * math.sin(-a1 - (math.pi - 2 * a1) * k / 16)) for k in range(17)]
    lib.prism(f"exh_clamp_saddle_{tag}", [(y - R - 0.009, zb), (y + R + 0.009, zb),
                                          (y + R + 0.009, z - 0.008)] + cut
              + [(y - R - 0.009, z - 0.008)], "YZ", x - 0.005, x + 0.005, mat="zinc", asm=cl,
              bevel=0.0008)
    hexes(f"exh_clamp_nuts_{tag}", [((x, y + s * R, zb), (0, 0, -1), 0.0065, 0.006)
                                    for s in (-1, 1)], cl)


def _rubber_block(name, x0, x1, yc, zc, asm):
    out = lib.rect2d(yc - 0.018, yc + 0.018, zc - 0.029, zc + 0.029, r=0.009, n=4)
    return lib.prism(name, out, "YZ", x0, x1,
                     holes=[lib.circle2d(yc, zc + 0.014, 0.0055, 12),
                            lib.circle2d(yc, zc - 0.014, 0.0055, 12)],
                     mat="rubber", asm=asm, bevel=0.002)


def _exhaust():
    ex = Asm("anc_exhaust", "Exhaust system", G, out=(0, 0, -1), info={
        "Routing": "Inside the left frame rail",
        "Silencer": "One, ahead of the rear axle",
        "Outlet": "Under the rear cross-member, left",
    })
    # ---- downpipe -------------------------------------------------------------------------
    dp = Asm("anc_exh_downpipe", "Exhaust downpipe", G, parent=ex, out=(0, 0, -1),
             info={"Fixing": "Flange under the exhaust manifold"})
    E0 = Vector(S.P_EXH_OUT)
    dn = Vector((0, 0, -1))
    pipe("exh_downpipe", EXH_DOWN, PIPE_R, wall=0.002, seg=24, fillet=0.080, n=10,
         mat="exhaust", asm=dp)
    # three-stud flange: same outline and stud circle as the manifold's (engine.py)
    lobes = [(E0.x + 0.041 * math.cos(a), E0.y + 0.041 * math.sin(a))
             for a in (math.radians(v) for v in (90, 210, 330))]
    tri = hull2d([(E0.x, E0.y, 0.036)] + [(lx, ly, 0.011) for lx, ly in lobes], n=32)
    studs = [lib.circle2d(lx, ly, 0.0046, 10) for lx, ly in lobes]
    lib.prism("exh_gasket", tri, "XY", Z_EXH_JOINT, E0.z,
              holes=[lib.circle2d(E0.x, E0.y, 0.0195, 24)] + studs, mat="copper", asm=dp,
              bevel=0.0)
    lib.prism("exh_flange", tri, "XY", Z_EXH_JOINT - 0.008, Z_EXH_JOINT,
              holes=[lib.circle2d(E0.x, E0.y, 0.0253, 24)] + studs, mat="exhaust", asm=dp,
              bevel=0.001)
    hexes("exh_flange_nuts", [((lx, ly, Z_EXH_JOINT - 0.008), (0, 0, -1), 0.0068, 0.006)
                              for lx, ly in lobes], dp, mat="brass")
    # ---- front pipe ---------------------------------------------------------------------------
    fp = Asm("anc_exh_front_pipe", "Front pipe", G, parent=ex, out=(0, 0, -1),
             info={"Routing": "Beside the gearbox, under cross-member No. 2"})
    lib.join("exh_front_pipe", [
        pipe("p", EXH_FRONT, PIPE_R, wall=0.002, seg=24, fillet=0.120, n=10, mat="exhaust"),
        lib.ring("p", (0.792, EY, EZ), (0.840, EY, EZ), SOCK_R, PIPE_R + 0.0003, mat="exhaust"),
        lib.cone("p", (0.840, EY, EZ), (0.848, EY, EZ), SOCK_R, PIPE_R + 0.0002, mat="exhaust"),
    ], asm=fp)
    TUBES[-1] = ("exh_front_pipe",) + TUBES[-1][1:]
    _clamp("A", 0.812, EY, EZ, ex, "Exhaust clamp, downpipe joint")
    # ---- silencer -----------------------------------------------------------------------------
    sl = Asm("anc_exh_silencer", "Silencer", G, parent=ex, out=(0, 0, -1),
             info={"Shape": "Round, welded end caps",
                   "Position": "Between cross-members No. 2 and No. 3"})
    x0, x1 = 1.500, 1.980
    L = x1 - x0
    prof = [(0.030, 0.0), (0.060, 0.004), (0.068, 0.010), (0.0715, 0.012), (0.0715, 0.020),
            (0.070, 0.021), (0.070, L - 0.021), (0.0715, L - 0.020), (0.0715, L - 0.012),
            (0.068, L - 0.010), (0.060, L - 0.004), (0.030, L)]
    lib.join("exh_silencer", [
        lib.lathe("s", prof, origin=(x0, SY, SZ), axis=(1, 0, 0), seg=56, mat="exhaust"),
        bx("s", x0 + 0.021, x1 - 0.021, SY - 0.005, SY + 0.005, SZ + 0.069, SZ + 0.074,
           mat="exhaust", bevel=0.001),
        lib.ring("s", (1.463, SY, SZ), (x0 + 0.012, SY, SZ), SOCK_R, PIPE_R + 0.0003,
                 mat="exhaust"),
        lib.ring("s", (x1 - 0.012, SY, TZ), (2.013, SY, TZ), SOCK_R, PIPE_R + 0.0003,
                 mat="exhaust"),
    ], asm=sl)
    _clamp("B", 1.479, SY, SZ, ex, "Exhaust clamp, silencer inlet")
    # ---- tail pipe ----------------------------------------------------------------------------
    tp = Asm("anc_exh_tailpipe", "Tail pipe", G, parent=ex, out=(0, 0.3, -1),
             info={"Routing": "Over the rear axle",
                   "Outlet": "Behind the rear cross-member"})
    pipe("exh_tailpipe", EXH_TAIL, PIPE_R, wall=0.002, seg=24, fillet=0.080, n=10,
         slash=((0, 0, 1), -0.6), mat="exhaust", asm=tp)
    _clamp("C", 1.998, SY, TZ, ex, "Exhaust clamp, silencer outlet")

    # ---- hangers --------------------------------------------------------------------------------
    # 1: front pipe to the inner face of the left rail
    h = Asm("anc_exh_hanger_1", "Exhaust hanger, front pipe", G, parent=ex, out=(0, 0.3, 1),
            info={"Type": "Rubber block on two pins", "Fixed To": "Left frame rail"})
    lib.join("exh_hanger1_bracket", [
        bx("b", 0.950, 1.030, -YI + 0.0003, -YI + 0.0043, 0.520, 0.594, mat="paint_chassis",
           bevel=0.001),
        bx("b", 1.012, 1.018, -YI + 0.004, EY, 0.559, 0.571, mat="paint_chassis", bevel=0.001),
        lib.cyl("b", (0.960, EY, 0.565), (1.018, EY, 0.565), 0.005, seg=12, mat="paint_chassis"),
    ], asm=h)
    hexes("exh_hanger1_bolts", [((0.966, -YI + 0.0043, 0.580), (0, 1, 0), 0.007, 0.005),
                                ((0.996, -YI + 0.0043, 0.534), (0, 1, 0), 0.007, 0.005)], h)
    _rubber_block("exh_hanger1_rubber", 0.979, 1.001, EY, 0.551, h)
    lib.tube("exh_hanger1_rod", [(1.006, EY, 0.537), (0.958, EY, 0.537), (0.958, EY, EZ + 0.024)],
             0.005, seg=12, fillet=0.010, mat="exhaust", asm=h)
    # 2: tail pipe to the rear face of cross-member No. 3
    h = Asm("anc_exh_hanger_2", "Exhaust hanger, silencer outlet", G, parent=ex, out=(0.5, 0, 1),
            info={"Type": "Rubber block on two pins", "Fixed To": "Cross-member No. 3"})
    xc = 2.080
    lib.join("exh_hanger2_bracket", [
        bx("b", xc + 0.0003, xc + 0.0043, SY - 0.025, SY + 0.025, 0.532, 0.582,
           mat="paint_chassis", bevel=0.001),
        lib.cyl("b", (xc + 0.004, SY, 0.565), (xc + 0.038, SY, 0.565), 0.005, seg=12,
                mat="paint_chassis"),
    ], asm=h)
    hexes("exh_hanger2_bolts", [((xc + 0.0043, SY + s * 0.016, 0.541), (1, 0, 0), 0.0065, 0.0045)
                                for s in (-1, 1)], h)
    _rubber_block("exh_hanger2_rubber", xc + 0.012, xc + 0.034, SY, 0.551, h)
    lib.tube("exh_hanger2_rod", [(xc + 0.008, SY, 0.537), (xc + 0.058, SY, 0.537),
                                 (xc + 0.058, SY, 0.5285)], 0.005, seg=12, fillet=0.006,
             mat="exhaust", asm=h)
    # 3: tail pipe to the front face of the rear cross-member
    h = Asm("anc_exh_hanger_3", "Exhaust hanger, tail pipe", G, parent=ex, out=(-0.5, 0, 1),
            info={"Type": "Rubber block on two pins", "Fixed To": "Rear cross-member"})
    xr, yt = 3.000, -0.240
    lib.join("exh_hanger3_bracket", [
        bx("b", xr - 0.0043, xr - 0.0003, yt - 0.025, yt + 0.025, 0.478, 0.548,
           mat="paint_chassis", bevel=0.001),
        lib.cyl("b", (xr - 0.004, yt, 0.531), (xr - 0.048, yt, 0.531), 0.005, seg=12,
                mat="paint_chassis"),
    ], asm=h)
    hexes("exh_hanger3_bolts", [((xr - 0.0043, yt + s * 0.016, 0.487), (-1, 0, 0), 0.0065, 0.0045)
                                for s in (-1, 1)], h)
    _rubber_block("exh_hanger3_rubber", xr - 0.042, xr - 0.020, yt, 0.517, h)
    lib.tube("exh_hanger3_rod", [(xr - 0.014, yt, 0.503), (xr - 0.060, yt, 0.503),
                                 (xr - 0.060, -0.237, 0.461)], 0.005, seg=12, fillet=0.010,
             mat="exhaust", asm=h)


# --------------------------------------------------------------------------
# battery
# --------------------------------------------------------------------------
def _battery():
    bxc, byc, bzc = S.P_BATTERY
    x0, x1 = bxc - 0.130, bxc + 0.130
    y0, y1 = byc - 0.085, byc + 0.085
    z0 = bzc - 0.100
    zl = z0 + 0.182                                # top of the lid
    bt = Asm("anc_battery", "Battery", G, out=(0, 0, 1), info={
        "Voltage": "12 V",
        "Earth": "Negative",
        "Location": "Front right of the engine bay",
    })
    c = [bx("c", x0, x1, y0, y1, z0, z0 + 0.164, mat="plastic_black", bevel=0.005, bevel_seg=3),
         bx("c", x0 - 0.002, x1 + 0.002, y0 - 0.002, y1 + 0.002, z0 + 0.160, zl,
            mat="plastic_black", bevel=0.004, bevel_seg=3)]
    for k in range(5):
        x = x0 + (x1 - x0) * (k + 1) / 6
        c.append(lib.box("c", x - 0.0015, x + 0.0015, y0 - 0.0015, y1 + 0.0015, z0 + 0.020,
                         z0 + 0.152, mat="plastic_black", bevel=0.0))
    lib.join("battery_case", c, asm=bt)
    lib.box("battery_label", bxc - 0.080, bxc + 0.080, y0 - 0.0008, y0 + 0.001, z0 + 0.055,
            z0 + 0.125, mat="anc_label", asm=bt, bevel=0.0)
    cb = bmesh.new()
    for k in range(6):
        x = x0 + (x1 - x0) * (k + 0.5) / 6
        _bm_cyl(cb, Matrix.Translation((x, byc + 0.020, zl + 0.003)), 0.0105, 0.006, 20)
        _bm_box(cb, Matrix.Translation((x, byc + 0.020, zl + 0.007)), (0.012, 0.003, 0.002))
    lib.obj_from_bm("battery_caps", cb, mat="plastic_white", asm=bt, smooth=40)
    ty = y0 + 0.035
    tpos = {"pos": (x1 - 0.035, ty), "neg": (x0 + 0.035, ty)}
    for nm, (tx, tyy) in tpos.items():
        lib.cone(f"battery_terminal_{nm}", (tx, tyy, zl - 0.002), (tx, tyy, zl + 0.022),
                 0.0098 if nm == "pos" else 0.009, 0.0088 if nm == "pos" else 0.008, seg=20,
                 mat="anc_lead", asm=bt)

    # ---- tray on the right inner wing ------------------------------------------------------
    tr = Asm("anc_battery_tray", "Battery tray", G, parent=bt, out=(0, 0, -1),
             info={"Mounting": "Bolted to the right inner wing"})
    xa, xb_ = x0 - 0.008, x1 + 0.008
    ya, yb = y0 - 0.008, y1 + 0.008
    yw = YW - 0.002
    t = [bx("t", xa, xb_, ya, yb, z0 - 0.003, z0, mat=BS, bevel=0.0006),
         bx("t", xa, xa + 0.003, ya, yb, z0 - 0.003, z0 + 0.016, mat=BS, bevel=0.0006),
         bx("t", xb_ - 0.003, xb_, ya, yb, z0 - 0.003, z0 + 0.016, mat=BS, bevel=0.0006),
         bx("t", xa, xb_, ya, ya + 0.003, z0 - 0.003, z0 + 0.016, mat=BS, bevel=0.0006),
         bx("t", xa, xb_, yb - 0.003, yb, z0 - 0.003, z0 + 0.016, mat=BS, bevel=0.0006),
         # web and flange on the inner wing
         bx("t", x0 + 0.020, x1 - 0.020, yb, yw, z0 - 0.003, z0, mat=BS, bevel=0.0006),
         bx("t", x0 + 0.020, x1 - 0.020, yw - 0.003, yw, z0 - 0.085, z0 + 0.050, mat=BS,
            bevel=0.0006)]
    for x in (x0 + 0.020, x1 - 0.023):
        t.append(lib.prism("t", [(yw - 0.003, z0 - 0.003), (ya + 0.015, z0 - 0.003),
                                 (yw - 0.003, z0 - 0.080)], "YZ", x, x + 0.003, mat=BS,
                           bevel=0.0005))
    lib.join("battery_tray", t, asm=tr)
    hexes("battery_tray_bolts", [((x, yw - 0.003, z0 - 0.060), (0, -1, 0), 0.0065, 0.005)
                                 for x in (x0 + 0.060, x1 - 0.060)], tr)

    # ---- hold-down frame and J-bolts -------------------------------------------------------
    cl = Asm("anc_battery_clamp", "Battery hold-down", G, parent=bt, out=(0, 0, 1),
             info={"Fixing": "Frame and two J-bolts"})
    f = [lib.prism("f", lib.rect2d(x0 - 0.004, x1 + 0.004, y0 - 0.004, y1 + 0.004, r=0.006),
                   "XY", zl, zl + 0.004,
                   holes=[lib.rect2d(x0 + 0.008, x1 - 0.008, y0 + 0.008, y1 - 0.008, r=0.004)],
                   mat=BS, bevel=0.0008)]
    xj = (x0 - 0.0125, x1 + 0.0125)
    for x in xj:
        f.append(bx("f", x - 0.0085, x + 0.0085, byc - 0.010, byc + 0.010, zl + 0.001,
                    zl + 0.004, mat=BS, bevel=0.0008))
    lib.join("battery_clamp_frame", f, asm=cl)
    hx = []
    for k, x in enumerate(xj):
        sg = 1 if k == 0 else -1                    # hook points under the tray
        lib.tube(f"battery_jbolt_{k + 1}", [(x, byc, zl + 0.016), (x, byc, z0 - 0.0125),
                                           (x + sg * 0.014, byc, z0 - 0.0125),
                                           (x + sg * 0.014, byc, z0 - 0.006)], 0.003, seg=10,
                 fillet=0.006, mat="zinc", asm=cl)
        hx.append(((x, byc, zl + 0.004), (0, 0, 1), 0.0062, 0.006))
    hexes("battery_clamp_nuts", hx, cl)

    # ---- positive cable to the starter ---------------------------------------------------------
    zc = zl + 0.013                                 # height of the cable clamps on the posts
    ca = Asm("anc_battery_cable_pos", "Battery cable, positive", G, parent=bt, out=(0.3, 0, 1),
             info={"Runs To": "Starter motor terminal"})
    tx, tyy = tpos["pos"]
    lib.join("battery_clamp_pos", [
        lib.ring("k", (tx, tyy, zc - 0.007), (tx, tyy, zc + 0.007), 0.0145, 0.0088, seg=20,
                 mat="anc_lead"),
        bx("k", tx + 0.010, tx + 0.030, tyy - 0.007, tyy + 0.007, zc - 0.007, zc + 0.007,
           mat="anc_lead", bevel=0.001),
        hexhead("k", (tx + 0.019, tyy + 0.007, zc), (0, 1, 0), 0.005, 0.004),
    ], asm=ca)
    # along the top of the right rail, then up to the solenoid terminal of the starter
    ry = S.Y_RAIL
    zr = ZT + 0.0085
    c = Vector(P_STARTER_TERM) + Vector((0.001, 0, 0))       # centre of the ring terminal
    u = Vector((0.0, ry - c.y, zr - c.z)).normalized()       # from the stud down to the rail
    cend = c + u * 0.034
    pipe("battery_cable_pos", [(tx + 0.028, tyy, zc), (bxc + 0.165, tyy, zc),
                               (bxc + 0.165, 0.360, 0.800), (bxc + 0.165, ry, zr),
                               (c.x, ry, zr), tuple(cend)],
         0.007, wall=0, seg=12, fillet=0.020, mat="anc_red", asm=ca)
    lib.join("battery_lug_starter", [
        lib.ring("l", c - Vector((0.001, 0, 0)), c + Vector((0.001, 0, 0)), 0.0085, 0.0042,
                 seg=20, mat="copper"),
        lib.cyl("l", c + u * 0.0095, c + u * 0.038, 0.0078, seg=16, mat="copper"),
    ], asm=ca)
    saddles("battery_cable_clips", [((x, ry, zr), (1, 0, 0), 0.007, (0, 0, -0.0085))
                                    for x in (-0.050, 0.120, 0.270)], ca, w=0.012)

    # ---- earth cable to the frame rail -----------------------------------------------------------
    ce = Asm("anc_battery_cable_neg", "Battery cable, earth", G, parent=bt, out=(0, -0.4, 1),
             info={"Runs To": "Right frame rail"})
    tx, tyy = tpos["neg"]
    lib.join("battery_clamp_neg", [
        lib.ring("k", (tx, tyy, zc - 0.007), (tx, tyy, zc + 0.007), 0.0138, 0.0080, seg=20,
                 mat="anc_lead"),
        bx("k", tx - 0.007, tx + 0.007, tyy - 0.030, tyy - 0.010, zc - 0.007, zc + 0.007,
           mat="anc_lead", bevel=0.001),
        hexhead("k", (tx + 0.007, tyy - 0.019, zc), (1, 0, 0), 0.005, 0.004),
    ], asm=ce)
    ye = 0.326
    pipe("battery_cable_neg", [(tx, tyy - 0.028, zc), (tx, ye, zc), (tx, ye, ZT + 0.012)],
         0.007, wall=0, seg=12, fillet=0.018, mat="rubber_hose", asm=ce)
    lib.join("battery_earth_lug", [
        lib.cyl("e", (tx, ye, ZT + 0.003), (tx, ye, ZT + 0.028), 0.0085, seg=14, mat="copper"),
        bx("e", tx - 0.009, tx + 0.009, ye - 0.008, ye + 0.028, ZT + 0.0003, ZT + 0.003,
           mat="copper", bevel=0.0006),
    ], asm=ce)
    hexes("battery_earth_bolt", [((tx, ye + 0.018, ZT + 0.003), (0, 0, 1), 0.0065, 0.005)], ce)


# --------------------------------------------------------------------------
# brake booster + master cylinder, clutch master cylinder
# --------------------------------------------------------------------------
MC_PORTS = (0.365, 0.425)             # X of the two outlet unions under the master cylinder
TEE = (0.592, -0.518, 0.920)          # front-circuit T-piece on the firewall
Y_REAR_DROP = -0.488                  # rear-circuit pipe on the firewall
Z_CROSS = 0.920                       # height of the pipe that crosses the firewall


def _brakes():
    by, bz = BOOST_Y, S.P_BRAKE_BOOSTER[2]
    R = BOOST_R
    sv = Asm("anc_brake_servo", "Brake booster and master cylinder", G, out=(-1, 0, 0.3), info={
        "Booster": "Vacuum, from the inlet manifold",
        "Master Cylinder": "Tandem, two circuits",
        "Front Brakes": "Discs",
        "Rear Brakes": "Drums",
    })
    # ---- booster ------------------------------------------------------------------------------
    s = Asm("anc_servo", "Brake booster", G, parent=sv, out=(1, 0, 0),
            info={"Type": "Single diaphragm, vacuum"})
    prof = [(0.030, 0.0), (0.035, 0.001), (0.035, 0.020), (0.060, 0.022), (R - 0.008, 0.030),
            (R - 0.0015, 0.045), (R - 0.0005, 0.060), (R + 0.0025, 0.061), (R + 0.0025, 0.069),
            (R - 0.0005, 0.070), (R - 0.0015, 0.085), (R - 0.008, 0.103), (0.060, 0.115),
            (0.036, 0.120), (0.030, 0.121), (0.030, 0.126), (0.0, 0.126)]
    xb0 = XF - 0.0015
    lib.lathe("servo_body", prof, origin=(xb0, by, bz), axis=(-1, 0, 0), seg=72, mat=BS, asm=s,
              smooth=50)
    xfr = xb0 - 0.126                               # front face of the booster
    lib.bolt_circle("servo_studs", (xb0 - 0.022, by, bz), (1, 0, 0), 0.046, 4, 0.004, 0.0215,
                    hexagon=False, phase=math.pi / 4, mat="zinc", asm=s)
    # check valve on the front shell, inboard and up
    va = math.radians(30)
    vy, vz = by + 0.060 * math.cos(va), bz + 0.060 * math.sin(va)
    xv = xb0 - 0.113
    lib.join("servo_check_valve", [
        lib.cyl("v", (xv, vy, vz), (xv - 0.008, vy, vz), 0.011, seg=20, mat="rubber"),
        lib.cyl("v", (xv - 0.006, vy, vz), (xv - 0.022, vy, vz), 0.0085, seg=16,
                mat="plastic_white"),
        lib.cyl("v", (xv - 0.022, vy, vz), (xv - 0.046, vy, vz), 0.0048, seg=12,
                mat="plastic_white"),
    ], asm=s)
    # ---- vacuum hose to the union on the inlet-manifold side -----------------------------------
    a = Asm("anc_servo_hose", "Booster vacuum hose", G, parent=sv, out=(0, 0.4, 1),
            info={"Connects": "Booster check valve to the inlet manifold"})
    ux, uy, uz = P_VACUUM_UNION
    hose("hose_servo_vacuum", [(xv - 0.026, vy, vz), (0.400, vy, vz), (0.300, -0.300, 0.990),
                               (0.250, uy, uz), (ux + 0.007, uy, uz)],
         0.0085, a, fillet=0.030, wall=0.0035, seg=12, off=0.008)
    lib.join("vacuum_union", [
        lib.cyl("u", (ux, uy, uz), (ux + 0.006, uy, uz), 0.0085, seg=6, mat="brass", smooth=None),
        lib.cyl("u", (ux - 0.012, uy, uz), (ux + 0.028, uy, uz), 0.0048, seg=12, mat="brass"),
        lib.cyl("u", (ux - 0.0025, uy, uz), (ux - 0.008, uy, uz), 0.0085, seg=6, mat="brass",
                smooth=None),
    ], asm=a)
    # its bracket stands against the rear face of the carburettor body
    yb_ = -0.222
    lib.join("vacuum_union_bracket", [
        lib.prism("b", lib.rect2d(uy - 0.018, yb_ + 0.0065, uz - 0.015, uz + 0.015, r=0.004),
                  "YZ", ux - 0.0025, ux, holes=[lib.circle2d(uy, uz, 0.0052, 12),
                                                lib.circle2d(yb_, uz, 0.0032, 10)],
                  mat="zinc", bevel=0.0005),
        hexhead("b", (ux, yb_, uz), (1, 0, 0), 0.0055, 0.004),
    ], asm=a)
    # ---- tandem master cylinder -----------------------------------------------------------------
    m = Asm("anc_master_cylinder", "Brake master cylinder", G, parent=sv, out=(-1, 0, 0),
            info={"Type": "Tandem", "Reservoirs": "Two, one per circuit"})
    xm = xfr - 0.135                                # front end of the cylinder
    mc = [lib.cyl("m", (xfr, by, bz), (xm, by, bz), 0.021, edge=0.003, mat="cast_iron"),
          plate("m", ellipse(0.042, 0.027, 32, power=2.4), (xfr - 0.010, by, bz), (1, 0, 0),
                0.010, mat="cast_iron"),
          lib.cyl("m", (xm, by, bz), (xm - 0.007, by, bz), 0.012, seg=6, mat="zinc",
                  smooth=None)]
    for x in MC_PORTS:
        mc.append(lib.cyl("m", (x, by, bz + 0.012), (x, by, bz + 0.031), 0.014, seg=20,
                          mat="cast_iron"))
        mc.append(lib.cyl("m", (x, by, bz - 0.012), (x, by, bz - 0.024), 0.009, seg=16,
                          mat="cast_iron"))
    lib.join("master_cylinder_body", mc, asm=m)
    hexes("master_cylinder_nuts", [((xfr - 0.010, by, bz + sz * 0.033), (-1, 0, 0), 0.0065, 0.006)
                                   for sz in (-1, 1)], m)
    for k, x in enumerate(MC_PORTS):
        r = Asm(f"anc_brake_reservoir_{k + 1}", "Brake fluid reservoir, "
                + ("front circuit" if k == 0 else "rear circuit"), G, parent=sv, out=(0, 0, 1))
        lib.lathe(f"brake_reservoir_{k + 1}", [(0.0, 0.0), (0.012, 0.0), (0.022, 0.006),
                                               (0.024, 0.010), (0.024, 0.032), (0.0195, 0.034),
                                               (0.0195, 0.042), (0.0, 0.042)],
                  origin=(x, by, bz + 0.029), axis=(0, 0, 1), seg=36, mat="anc_fluid", asm=r)
        lib.join(f"brake_reservoir_cap_{k + 1}", [
            lib.prism("c", star(0.0235, 0.0220, 16, x, by), "XY", bz + 0.066, bz + 0.078,
                      mat="plastic_black", bevel=0.001),
            lib.cyl("c", (x, by, bz + 0.078), (x, by, bz + 0.080), 0.012, seg=20,
                    mat="plastic_black"),
        ], asm=r)

    # ---- clutch master cylinder ---------------------------------------------------------------
    cx, cy, cz = S.P_CLUTCH_MASTER
    cm = Asm("anc_clutch_master", "Clutch master cylinder", G, out=(-1, 0, 0.3), info={
        "Operation": "Hydraulic",
        "Line": "Steel pipe across the firewall, hose to the slave cylinder",
    })
    xr_ = cx - 0.018                                # reservoir axis
    lib.join("clutch_master_body", [
        lib.cyl("b", (XF - 0.008, cy, cz), (XF - 0.094, cy, cz), 0.0165, edge=0.003,
                mat="alu_cast"),
        plate("b", ellipse(0.036, 0.021, 32, power=2.4), (XF - 0.0085, cy, cz), (1, 0, 0), 0.008,
              mat="alu_cast"),
        lib.cone("b", (xr_, cy, cz + 0.010), (xr_, cy, cz + 0.028), 0.011, 0.019, seg=24,
                 mat="alu_cast"),
        lib.cyl("b", (cx - 0.030, cy + 0.014, cz), (cx - 0.030, cy + 0.022, cz), 0.008, seg=16,
                mat="alu_cast"),
    ], asm=cm)
    lib.lathe("clutch_reservoir", [(0.0, 0.0), (0.019, 0.0), (0.022, 0.004), (0.022, 0.038),
                                   (0.018, 0.040), (0.018, 0.046), (0.0, 0.046)],
              origin=(xr_, cy, cz + 0.027), axis=(0, 0, 1), seg=36, mat="anc_fluid", asm=cm)
    lib.prism("clutch_reservoir_cap", star(0.0215, 0.0200, 16, xr_, cy), "XY", cz + 0.068,
              cz + 0.080, mat="plastic_black", asm=cm, bevel=0.001)
    hexes("clutch_master_nuts", [((XF - 0.0085, cy, cz + s * 0.028), (-1, 0, 0), 0.0062, 0.006)
                                 for s in (-1, 1)], cm)
    # steel pipe: down the firewall, across it above the gearbox arch to a bracket on the right;
    # from there a flexible hose drops onto the slave cylinder (right of the bell housing)
    xp = XF - 0.0065                                # the run on the firewall
    xd = XF - 0.018                                 # the drop: clear of the brake pipe it crosses
    yv, zx = cy + 0.060, 0.895                      # where it drops, height of the crossing
    xh, yh, zb = 0.566, 0.232, 0.862                # bulkhead union on the hose bracket
    pipe("clutch_pipe", [(cx - 0.030, cy + 0.027, cz), (cx - 0.030, yv, cz), (xd, yv, cz),
                         (xd, yv, zx), (xp, yv + 0.030, zx), (xp, yh, zx), (xh, yh, zx),
                         (xh, yh, zb + 0.004)],
         0.0028, wall=0, seg=8, fillet=0.012, mat="steel", asm=cm)
    lib.join("clutch_hose_bracket", [
        lib.prism("b", lib.rect2d(xh - 0.014, XF - 0.0005, yh - 0.014, yh + 0.014, r=0.004),
                  "XY", zb - 0.0015, zb + 0.0015, holes=[lib.circle2d(xh, yh, 0.0045, 12)],
                  mat="zinc", bevel=0.0005),
        bx("b", XF - 0.0035, XF - 0.0005, yh - 0.014, yh + 0.014, zb - 0.034, zb - 0.0015,
           mat="zinc", bevel=0.0005),
        hexhead("b", (XF - 0.0035, yh, zb - 0.020), (-1, 0, 0), 0.006, 0.005),
    ], asm=cm)
    ps = Vector(P_CLUTCH_SLAVE)
    line("clutch_hose", [(xh, yh, zb - 0.008), (xh, yh, 0.800), (ps.x, ps.y, 0.745),
                         (ps.x, ps.y, ps.z + 0.010)], 0.005, cm, fillet=0.022, seg=10)
    hexes("clutch_unions", [((cx - 0.030, cy + 0.022, cz), (0, 1, 0), 0.0055, 0.009),
                            ((xh, yh, zb + 0.0015), (0, 0, 1), 0.006, 0.008),
                            ((xh, yh, zb - 0.0015), (0, 0, -1), 0.006, 0.008),
                            (tuple(ps), (0, 0, 1), 0.006, 0.010)], cm)
    saddles("clutch_pipe_clips", [((xd, yv, 0.965), (0, 0, 1), 0.0028, (XF - xd, 0, 0))]
            + [((xp, y, zx), (0, 1, 0), 0.0028, (XF - xp, 0, 0)) for y in (-0.080, 0.110)],
            cm, w=0.009)


# --------------------------------------------------------------------------
# brake pipes and flexible hoses
# --------------------------------------------------------------------------
def _brake_pipes():
    bp = Asm("anc_brake_pipes", "Brake pipes and hoses", G, out=(0, -1, -0.3), info={
        "Circuits": "Two: front and rear",
        "Pipes": "Steel, clipped to the frame",
        "Hoses": "One to each front caliper, one to the rear axle",
    })
    R = 0.0024
    by, bz = BOOST_Y, S.P_BRAKE_BOOSTER[2]
    zp = bz - 0.024                                 # face of the ports under the master cylinder
    tx, ty, tz = TEE
    hx = []                                         # all pipe unions

    def un(p, d, h=0.009):
        hx.append(union_nut(p, d, 0.0048, h))

    def steel(name, pts, asm, fillet=0.012):
        pipe(name, pts, R, wall=0, seg=8, fillet=fillet, mat="steel", asm=asm)

    # ---- front circuit: master cylinder -> T-piece on the firewall -> both sides -------------
    te = Asm("anc_brake_tee", "Brake T-piece, front circuit", G, parent=bp, out=(-1, 0, 0),
             info={"Splits": "Front circuit to the left and right wheel"})
    lib.join("brake_tee", [
        bx("t", tx - 0.0075, XF - 0.0005, ty - 0.012, ty + 0.012, tz - 0.012, tz + 0.012,
           mat="brass", bevel=0.002),
    ], asm=te)
    hexes("brake_tee_bolt", [((tx - 0.0075, ty - 0.006, tz + 0.006), (-1, 0, 0), 0.005, 0.004)],
          te)
    fr = Asm("anc_brake_pipes_front", "Brake pipes, front circuit", G, parent=bp,
             out=(0, 0, -1))
    x1 = MC_PORTS[0]
    un((x1, by, zp), (0, 0, 1), 0.010)
    un((tx - 0.0075, ty, tz), (1, 0, 0))
    steel("brake_pipe_front_feed", [(x1, by, zp - 0.006), (x1, by, tz), (x1, ty, tz),
                                    (tx - 0.013, ty, tz)], fr)
    yb_ = YO + 0.0055                               # run on the outer face of a rail
    zr = 0.585
    xk, yk = 0.300, 0.390                           # hose brackets on the rails

    def to_bracket(s):
        return [(0.500, s * yb_, zr), (0.360, s * yb_, zr), (0.335, s * yk, zr),
                (xk + 0.0065, s * yk, zr)]

    un((tx, ty, tz - 0.012), (0, 0, 1))
    steel("brake_pipe_front_left", [(tx, ty, tz - 0.017), (tx, ty, 0.700)] + to_bracket(-1), fr)
    yd = 0.440                                      # right-hand drop on the firewall
    un((tx, ty + 0.012, tz), (0, -1, 0))
    steel("brake_pipe_front_right", [(tx, ty + 0.017, tz), (tx, yd, Z_CROSS), (tx, yd, 0.700)]
          + to_bracket(1), fr)

    # ---- rear circuit: down the firewall, over the left rail, back along its inner face,
    #      across the rear face of cross-member No. 3 to the hose bracket ---------------------
    x2 = MC_PORTS[1]
    yr = -(YI - 0.006)
    zi = 0.606
    xq, zq, yq = 2.0875, 0.592, -0.088              # run on cross-member No. 3, bracket
    un((x2, by, zp), (0, 0, 1), 0.010)
    re = Asm("anc_brake_pipe_rear", "Brake pipe, rear circuit", G, parent=bp, out=(0, 0.3, -1))
    steel("brake_pipe_rear", [(x2, by, zp - 0.006), (x2, by, 0.900), (x2, Y_REAR_DROP, 0.900),
                              (tx, Y_REAR_DROP, 0.900), (tx, Y_REAR_DROP, 0.700),
                              (0.505, -0.400, ZT + 0.0095, 0.020), (0.505, yr, ZT + 0.0095, 0.008),
                              (0.505, yr, zi, 0.008), (xq, yr, zi), (xq, -0.250, zq, 0.020),
                              (xq, yq - 0.0065, zq)], re)

    # ---- hose brackets -------------------------------------------------------------------------
    for s, tag, pc in ((-1, "L", P_CALIPER_L), (1, "R", P_CALIPER_R)):
        hs = Asm(f"anc_brake_hose_F{tag}", "Brake hose, front " + ("left" if s < 0 else "right"),
                 G, parent=bp, out=(0, s, -0.3))
        ya, yb2 = sorted((s * (YO + 0.0003), s * (yk + 0.020)))
        lib.prism(f"brake_hose_bracket_F{tag}", lib.rect2d(ya, yb2, zr - 0.020, zr + 0.020),
                  "YZ", xk, xk + 0.003, holes=[lib.circle2d(s * yk, zr, 0.004, 10)], mat=BS,
                  asm=hs, bevel=0.0005)
        un((xk + 0.003, s * yk, zr), (-1, 0, 0))
        un((xk, s * yk, zr), (1, 0, 0))
        pc = Vector(pc)
        # round the back of the damper, then outboard into the union on the knuckle
        pts = [(xk - 0.006, s * yk, zr), (0.235, s * 0.400, zr), (0.190, s * 0.490, 0.545),
               (pc.x, s * 0.530, pc.z), tuple(pc)]
        line(f"brake_hose_F{tag}", pts, 0.005, hs, fillet=0.030, seg=10)
        un(pc, (0, s, 0), 0.010)
    hs = Asm("anc_brake_hose_rear", "Brake hose, rear axle", G, parent=bp, out=(0, 0, -1))
    lib.prism("brake_hose_bracket_rear", lib.rect2d(2.0803, 2.106, zq - 0.016, zq + 0.014),
              "XZ", yq, yq + 0.003, holes=[lib.circle2d(xq, zq, 0.004, 10)], mat=BS, asm=hs,
              bevel=0.0005)
    un((xq, yq, zq), (0, 1, 0))
    un((xq, yq + 0.003, zq), (0, -1, 0))
    pt = Vector(P_REAR_TEE)
    line("brake_hose_rear", [(xq, yq + 0.009, zq), (xq, -0.040, zq), (2.160, -0.030, 0.560),
                             (pt.x, pt.y, 0.510), tuple(pt)], 0.005, hs, fillet=0.030, seg=10)
    un(pt, (0, 0, -1), 0.010)
    hexes("brake_pipe_unions", hx, bp)

    # ---- clips -----------------------------------------------------------------------------------
    cl = [((x, yr, zi), (1, 0, 0), R, (0, -0.006, 0)) for x in (0.720, 1.160, 1.580, 1.940)]
    cl.append(((xq, -0.130, zq), (0, -1, 0), R, (2.080 - xq, 0, 0)))
    for s in (-1, 1):
        cl.append(((0.420, s * yb_, zr), (1, 0, 0), R, (0, -s * 0.0055, 0)))
    cl.append(((tx, ty, 0.800), (0, 0, 1), R, (XF - tx, 0, 0)))
    cl.append(((tx, Y_REAR_DROP, 0.800), (0, 0, 1), R, (XF - tx, 0, 0)))
    cl.append(((tx, yd, 0.800), (0, 0, 1), R, (XF - tx, 0, 0)))
    for y in (-0.340, -0.120, 0.090, 0.360):
        cl.append(((tx, y, Z_CROSS), (0, 1, 0), R, (XF - tx, 0, 0)))
    saddles("brake_pipe_clips", cl, bp, w=0.009)


# --------------------------------------------------------------------------
# fuel line with the in-line filter
# --------------------------------------------------------------------------
def _fuel():
    fl = Asm("anc_fuel_lines", "Fuel line and filter", G, out=(0, 0.3, -1), info={
        "Tank": "62 litres, under the passenger seat",
        "Pump": "Mechanical, driven by the engine",
        "Filter": "In-line, ahead of the pump",
    })
    R, RH = 0.004, 0.008                            # pipe; hoses (bore 5.1 mm: the pump's stub)
    yf, zf = YI - 0.012, 0.590                      # run on the inner face of the right rail
    xu = 0.050                                      # where the pipe turns up
    xc, yc, zc = -0.030, 0.533, 0.785               # filter: axis position, bottom nipple
    yw = YW - 0.002
    pt = S.P_FUEL_TANK_OUT
    pp = S.P_FUEL_PUMP_IN
    pipe("fuel_pipe", [(1.000, yf, zf), (xu, yf, zf), (xu, yf, ZT + 0.018)], R, wall=0.001,
         seg=10, fillet=0.020, mat="steel", asm=fl)
    saddles("fuel_pipe_clips", [((x, yf, zf), (1, 0, 0), R, (0, YI - yf, 0))
                                for x in (0.200, 0.420, 0.760, 0.950)], fl, w=0.010)
    a = Asm("anc_fuel_hose_tank", "Fuel hose, tank outlet", G, parent=fl, out=(0, 0, -1))
    hose("fuel_hose_tank", [(0.980, yf, zf), (pt[0], yf, zf), (pt[0], yf + 0.0005, 0.635),
                            (pt[0], pt[1], pt[2] + 0.010)], RH, a, fillet=0.028, wall=0.0029, clip=(1, 0), seg=12,
         off=0.008, clip_face=((0, -1, 0), None))
    # in-line filter in a clip on the right inner wing
    f = Asm("anc_fuel_filter", "Fuel filter", G, parent=fl, out=(0, -0.5, 1),
            info={"Type": "In-line, disposable", "Location": "Right inner wing"})
    lib.lathe("fuel_filter", [(0.0025, 0.0), (0.004, 0.0), (0.004, 0.012), (0.012, 0.013),
                              (0.019, 0.017), (0.020, 0.019), (0.020, 0.059), (0.019, 0.061),
                              (0.012, 0.065), (0.004, 0.066), (0.004, 0.078), (0.0025, 0.078)],
              origin=(xc, yc, zc), axis=(0, 0, 1), seg=32, closed=True, mat="zinc", asm=f)
    zs = zc + 0.039
    lib.join("fuel_filter_clip", [
        lib.ring("s", (xc, yc, zs - 0.007), (xc, yc, zs + 0.007), 0.0215, 0.0202, seg=32,
                 mat="zinc"),
        bx("s", xc - 0.007, xc + 0.007, yc + 0.019, yw - 0.002, zs - 0.007, zs + 0.007,
           mat="zinc", bevel=0.0006),
        bx("s", xc - 0.016, xc + 0.016, yw - 0.003, yw, zs - 0.022, zs + 0.022, mat="zinc",
           bevel=0.0006),
        hexhead("s", (xc, yw - 0.003, zs + 0.014), (0, -1, 0), 0.0055, 0.004),
    ], asm=f)
    a = Asm("anc_fuel_hose_filter", "Fuel hoses, filter", G, parent=fl, out=(0, -0.5, 0.5))
    # up from the rail, over it, to the bottom of the filter
    hose("fuel_hose_filter_in", [(xu, yf, ZT - 0.003), (xu, yf, 0.665), (0.000, 0.450, 0.725),
                                 (xc, yc, 0.760), (xc, yc, zc + 0.010)], RH, a, fillet=0.030,
         wall=0.0029, seg=12, off=0.007, clip_face=((0, -1, 0), (0, -1, 0)))
    # from the top of the filter over and down to the pump on the block
    hose("fuel_hose_pump", [(xc, yc, zc + 0.068), (xc, yc, 0.915, 0.030), (-0.015, 0.400, 0.840),
                            (0.000, 0.330, 0.700), (pp[0], 0.262, pp[2], 0.035),
                            (pp[0], pp[1] - 0.006, pp[2])],
         RH, a, fillet=0.030, wall=0.0029, seg=12, off=0.0045,
         clip_face=((0, -1, 0), (0, 0, 1)))


# --------------------------------------------------------------------------
# ignition coil, voltage regulator, horn, washer bottle, wiper motor
# --------------------------------------------------------------------------
def _coil():
    x0, cy, cz = 0.030, 0.515, 0.930
    yw = YW - 0.002
    co = Asm("anc_coil", "Ignition coil", G, out=(0, -0.5, 1), info={
        "System": "12 V coil ignition",
        "Location": "Right inner wing",
    })
    lib.lathe("coil_body", [(0.0, 0.0), (0.024, 0.0), (0.027, 0.003), (0.027, 0.104),
                            (0.0255, 0.106), (0.0, 0.106)], origin=(x0, cy, cz), axis=(1, 0, 0),
              seg=40, mat=BS, asm=co)
    lib.lathe("coil_cap", [(0.004, 0.106), (0.0255, 0.106), (0.0255, 0.114), (0.013, 0.122),
                           (0.0095, 0.142), (0.0062, 0.142), (0.0062, 0.124), (0.004, 0.124)],
              origin=(x0, cy, cz), axis=(1, 0, 0), seg=40, closed=True, mat="anc_bakelite",
              asm=co)
    lib.ring("coil_ht_terminal", (x0 + 0.124, cy, cz), (x0 + 0.139, cy, cz), 0.0058, 0.0036,
             seg=20, mat="brass", asm=co)
    lt = []
    for s in (-1, 1):
        lt.append(lib.cyl("t", (x0 + 0.116, cy, cz + s * 0.018), (x0 + 0.130, cy, cz + s * 0.018),
                          0.0022, seg=10, mat="brass"))
        lt.append(hexhead("t", (x0 + 0.118, cy, cz + s * 0.018), (1, 0, 0), 0.0045, 0.004,
                          mat="brass"))
    lib.join("coil_lt_terminals", lt, asm=co)
    lib.join("coil_bracket", [
        lib.ring("b", (x0 + 0.040, cy, cz), (x0 + 0.060, cy, cz), 0.0288, 0.0272, seg=40,
                 mat="zinc"),
        bx("b", x0 + 0.040, x0 + 0.060, cy + 0.026, yw - 0.002, cz - 0.008, cz + 0.008,
           mat="zinc", bevel=0.0008),
        bx("b", x0 + 0.020, x0 + 0.080, yw - 0.003, yw, cz - 0.028, cz + 0.028, mat="zinc",
           bevel=0.0006),
    ], asm=co)
    hexes("coil_bracket_bolts", [((x0 + 0.050, yw - 0.003, cz + s * 0.019), (0, -1, 0), 0.0055,
                                  0.004) for s in (-1, 1)], co)
    # HT lead to the centre tower of the distributor cap (engine.py): out of the coil's nose,
    # in an arch over to the engine, the last 2 cm straight down the tower's axis into its
    # socket. Plug lead no. 1 crosses that axis 43 mm above the tower, so the lead cannot stay
    # on the axis any longer: above the boot it leans inboard and rearward, climbs past lead 1
    # and arches back out over it (measured: 12 mm of air to the nearest plug lead).
    pt = Vector(P_COIL_TOWER)
    du = Vector(D_COIL_TOWER).normalized()
    pk = pt + du * 0.026
    pipe("coil_ht_lead", [(x0 + 0.130, cy, cz), (x0 + 0.185, cy, cz, 0.025),
                          (0.250, 0.420, 0.960, 0.040), (0.260, 0.280, 1.015, 0.040),
                          tuple(pk + Vector((0.008, -0.012, 0.030))) + (0.022,),
                          tuple(pk) + (0.010,), tuple(pt + du * 0.0003)], 0.0035, wall=0,
         seg=10, fillet=0.020, mat="rubber_hose", asm=co)
    lib.join("coil_ht_boots", [
        lib.lathe("b", [(0.0108, 0.136), (0.0122, 0.136), (0.0122, 0.147), (0.0058, 0.164),
                        (0.0037, 0.164), (0.0037, 0.1435), (0.0108, 0.1435)],
                  origin=(x0, cy, cz), axis=(1, 0, 0), seg=24, closed=True, mat="rubber"),
        lib.lathe("b", [(0.0083, -0.012), (0.0096, -0.012), (0.0096, 0.002), (0.0052, 0.020),
                        (0.0037, 0.020), (0.0037, 0.0008), (0.0083, 0.0008)],
                  origin=tuple(pt), axis=tuple(du), seg=24, closed=True, mat="rubber"),
    ], asm=co)


def _regulator():
    yw = YW - 0.002
    x0, x1, z0, z1 = 0.235, 0.325, 0.855, 0.945
    vr = Asm("anc_voltage_regulator", "Voltage regulator", G, out=(0, -0.5, 1), info={
        "Type": "Electro-mechanical, separate from the alternator",
        "Location": "Right inner wing",
    })
    lib.prism("regulator_base", lib.rect2d(x0, x1, z0, z1, r=0.006), "XZ", yw - 0.003, yw,
              holes=[lib.circle2d(x0 + 0.008, (z0 + z1) / 2, 0.003, 10),
                     lib.circle2d(x1 - 0.008, (z0 + z1) / 2, 0.003, 10)], mat="zinc", asm=vr,
              bevel=0.0005)
    lib.join("regulator_cover", [
        bx("c", x0 + 0.016, x1 - 0.016, yw - 0.045, yw - 0.003, z0 + 0.014, z1 - 0.008, mat=BS,
           bevel=0.006, bevel_seg=3),
        bx("c", x0 + 0.014, x1 - 0.014, yw - 0.006, yw - 0.003, z0 + 0.012, z1 - 0.006, mat=BS,
           bevel=0.0006),
    ], asm=vr)
    lib.join("regulator_terminal_block", [
        bx("t", x0 + 0.022, x1 - 0.022, yw - 0.030, yw - 0.003, z0 + 0.002, z0 + 0.014,
           mat="anc_bakelite", bevel=0.001),
    ] + [lib.cyl("t", (x0 + 0.030 + 0.015 * k, yw - 0.017, z0 + 0.002),
                 (x0 + 0.030 + 0.015 * k, yw - 0.017, z0 - 0.002), 0.0035, seg=10, mat="brass")
         for k in range(3)], asm=vr)
    hexes("regulator_screws", [((x, yw - 0.003, (z0 + z1) / 2), (0, -1, 0), 0.0045, 0.003)
                               for x in (x0 + 0.008, x1 - 0.008)], vr)


def _horn():
    hx_, hy, hz = -0.330, -0.490, 0.850
    yw = -(YW - 0.002)
    h = Asm("anc_horn", "Horn", G, out=(-0.5, 0.5, 0.5), info={
        "Type": "Electric, diaphragm",
        "Location": "Left inner wing, behind the bib",
    })
    prof = [(0.0, 0.0), (0.014, 0.0), (0.030, 0.004), (0.047, 0.012), (0.052, 0.020),
            (0.052, 0.030), (0.048, 0.034), (0.043, 0.031), (0.030, 0.029), (0.016, 0.031),
            (0.0, 0.031)]
    lib.lathe("horn_body", prof, origin=(hx_, hy, hz), axis=(-1, 0, 0), seg=48, mat=BS, asm=h)
    lib.cyl("horn_diaphragm_nut", (hx_ - 0.030, hy, hz), (hx_ - 0.036, hy, hz), 0.007, seg=6,
            mat="zinc", asm=h, smooth=None)
    lib.join("horn_bracket", [
        bx("b", hx_ + 0.0005, hx_ + 0.0035, yw, hy + 0.012, hz - 0.012, hz + 0.012, mat="zinc",
           bevel=0.0006),
        bx("b", hx_ + 0.0005, hx_ + 0.040, yw, yw + 0.003, hz - 0.012, hz + 0.012, mat="zinc",
           bevel=0.0006),
        hexhead("b", (hx_ + 0.0035, hy, hz), (1, 0, 0), 0.0065, 0.005),
        hexhead("b", (hx_ + 0.026, yw + 0.003, hz), (0, 1, 0), 0.0055, 0.004),
    ], asm=h)
    bx("horn_terminal", hx_ + 0.0035, hx_ + 0.016, hy + 0.022, hy + 0.028, hz + 0.018, hz + 0.0188,
       mat="brass", asm=h, bevel=0.0)


def _washer():
    yw = YW - 0.002
    x0, x1, y0, y1, z0, z1 = 0.390, 0.530, 0.430, 0.530, 0.790, 0.930
    w = Asm("anc_washer_bottle", "Windscreen washer bottle", G, out=(0, -0.5, 1), info={
        "Pump": "Electric, on the bottle",
        "Location": "Right inner wing, by the firewall",
    })
    xn, yn = x0 + 0.040, (y0 + y1) / 2
    lib.join("washer_bottle", [
        bx("w", x0, x1, y0, y1, z0, z1, mat="plastic_white", bevel=0.012, bevel_seg=4),
        lib.cyl("w", (xn, yn, z1 - 0.002), (xn, yn, z1 + 0.012), 0.019, seg=28,
                mat="plastic_white"),
    ], asm=w)
    lib.prism("washer_bottle_cap", star(0.0225, 0.0210, 18, xn, yn), "XY", z1 + 0.008, z1 + 0.022,
              mat="plastic_black", asm=w, bevel=0.001)
    xp = x1 - 0.035
    lib.join("washer_pump", [
        lib.cyl("p", (xp, yn, z1 - 0.002), (xp, yn, z1 + 0.028), 0.015, edge=0.002, seg=24,
                mat="plastic_black"),
        lib.cyl("p", (xp, yn - 0.013, z1 + 0.008), (xp, yn - 0.030, z1 + 0.008), 0.003, seg=10,
                mat="plastic_black"),
        bx("p", xp + 0.012, xp + 0.022, yn - 0.006, yn + 0.006, z1 + 0.012, z1 + 0.024,
           mat="plastic_black", bevel=0.001),
    ], asm=w)
    lib.join("washer_bottle_bracket", [
        lib.prism("b", lib.rect2d(x0 - 0.002, x1 + 0.002, y0 - 0.002, y1 + 0.002, r=0.013),
                  "XY", z0 + 0.060, z0 + 0.078,
                  holes=[lib.rect2d(x0 - 0.0003, x1 + 0.0003, y0 - 0.0003, y1 + 0.0003, r=0.012)],
                  mat=BS, bevel=0.0),
        bx("b", x0 + 0.040, x1 - 0.040, y1 + 0.001, yw, z0 + 0.060, z0 + 0.078, mat=BS,
           bevel=0.0006),
        bx("b", x0 + 0.030, x1 - 0.030, yw - 0.003, yw, z0 + 0.030, z0 + 0.108, mat=BS,
           bevel=0.0006),
        bx("b", x0 + 0.030, x1 - 0.030, y0 + 0.020, yw, z0 - 0.0035, z0 - 0.0005, mat=BS,
           bevel=0.0006),
        bx("b", x0 + 0.030, x1 - 0.030, yw - 0.003, yw, z0 - 0.030, z0 - 0.0005, mat=BS,
           bevel=0.0006),
    ], asm=w)
    hexes("washer_bracket_bolts", [((x, yw - 0.003, z), (0, -1, 0), 0.0055, 0.004)
                                   for x, z in (((x0 + x1) / 2, z0 + 0.096),
                                                ((x0 + x1) / 2, z0 - 0.018))], w)


def _wiper_motor():
    yc, zc = -0.020, 1.105
    wm = Asm("anc_wiper_motor", "Wiper motor", G, out=(-1, 0, 0.5), info={
        "Type": "Electric, worm-gear drive",
        "Location": "Top of the firewall, engine side",
    })
    xp = XF - 0.0005
    lib.prism("wiper_motor_plate", lib.fillet2d([(yc - 0.075, zc - 0.045), (yc + 0.060, zc - 0.045),
                                                 (yc + 0.060, zc + 0.040), (yc - 0.075, zc + 0.040)],
                                                r=0.010, n=4), "YZ", xp - 0.003, xp, mat="zinc",
              asm=wm, bevel=0.0005)
    lib.join("wiper_motor_gearbox", [
        lib.cyl("g", (xp - 0.003, yc + 0.012, zc), (xp - 0.034, yc + 0.012, zc), 0.032, edge=0.003,
                seg=40, mat="alu_cast"),
        bx("g", xp - 0.060, xp - 0.020, yc - 0.022, yc + 0.012, zc - 0.045, zc - 0.006,
           mat="alu_cast", bevel=0.004),
    ], asm=wm)
    ym = yc - 0.020
    lib.lathe("wiper_motor_body", [(0.0, 0.0), (0.024, 0.0), (0.027, 0.003), (0.027, 0.082),
                                   (0.0, 0.082)], origin=(xp - 0.040, ym, zc - 0.026),
              axis=(0, -1, 0), seg=36, mat=BS, asm=wm)
    lib.join("wiper_motor_end_cap", [
        lib.lathe("e", [(0.0, 0.082), (0.0275, 0.082), (0.0275, 0.090), (0.020, 0.098),
                        (0.0, 0.098)], origin=(xp - 0.040, ym, zc - 0.026), axis=(0, -1, 0),
                  seg=36, mat="zinc"),
        bx("e", xp - 0.050, xp - 0.030, ym - 0.106, ym - 0.096, zc - 0.034, zc - 0.018,
           mat="plastic_black", bevel=0.001),
    ], asm=wm)
    hexes("wiper_motor_bolts", [((xp - 0.003, yc - 0.064, zc + 0.030), (-1, 0, 0), 0.0055, 0.004),
                                ((xp - 0.003, yc + 0.050, zc + 0.030), (-1, 0, 0), 0.0055, 0.004),
                                ((xp - 0.003, yc + 0.050, zc - 0.036), (-1, 0, 0), 0.0055, 0.004)],
          wm)


# --------------------------------------------------------------------------
# accelerator rod: from the firewall (the pedal's rod ends there, interior.py) to the
# throttle lever of the carburettor
# --------------------------------------------------------------------------
def _throttle():
    th = Asm("anc_throttle_rod", "Accelerator rod", G, out=(0, -0.5, 1), info={
        "Connects": "Pedal linkage to the carburettor",
        "Passes": "Through a boot in the firewall",
    })
    p0 = Vector(P_ACCEL_FIREWALL)
    eye = Vector(P_THROTTLE_EYE)
    pin = eye + Vector((0, -0.008, 0))              # trunnion on the outboard side of the lever
    pipe("accel_rod", [tuple(p0), tuple(pin + (p0 - pin).normalized() * 0.003)], 0.003, wall=0,
         seg=10, mat="steel", asm=th)
    lib.join("accel_trunnion", [
        lib.cyl("t", pin + Vector((0, -0.0045, 0)), pin + Vector((0, 0.0045, 0)), 0.0048, seg=14,
                mat="zinc"),
        lib.cyl("t", pin + Vector((0, 0.0045, 0)), eye + Vector((0, 0.006, 0)), 0.0017, seg=8,
                mat="zinc"),
    ], asm=th)
    lib.lathe("accel_boot", [(0.0032, 0.0), (0.007, 0.0), (0.011, 0.008), (0.011, 0.010),
                             (0.0032, 0.010)], origin=(XF - 0.010, p0.y, p0.z), axis=(1, 0, 0),
              seg=20, closed=True, mat="rubber", asm=th)


# --------------------------------------------------------------------------
# audit
# --------------------------------------------------------------------------
def audit(tol=0.004, verbose=True):
    """Free-end check: both ends of every tube in TUBES must sit on an interface point of
    another module (EXTERNAL) or within tol of the surface of another part of this module.
    Returns the list of (tube, end index, gap in metres) that fail."""
    import bpy
    from mathutils.bvhtree import BVHTree
    bpy.context.view_layer.update()
    obs = [ob for a in lib.ASSEMBLIES if a.group == G for ob in a.parts]
    trees = {}
    for ob in obs:
        mw = ob.matrix_world
        vs = [mw @ v.co for v in ob.data.vertices]
        ps = [tuple(p.vertices) for p in ob.data.polygons]
        if ps:
            trees[ob.name] = BVHTree.FromPolygons(vs, ps)
    ext = [Vector(p) for p in EXTERNAL]
    bad = []
    for name, path, r in TUBES:
        for k, p in ((0, Vector(path[0])), (1, Vector(path[-1]))):
            if (name, k) in OPEN_ENDS:
                continue
            if min((p - e).length for e in ext) < 0.019:       # at the point, or slid on
                continue
            best = 1e9
            for on, t in trees.items():
                if on == name or on.startswith(name + "_"):
                    continue
                hit = t.find_nearest(p, r + tol + 0.05)
                if hit[0] is not None:
                    best = min(best, hit[3])
            if best > r + tol:
                bad.append((name, k, round(best - r, 4)))
    if verbose:
        print(f"[ancillaries] audit: {len(TUBES)} tubes, {len(bad)} loose ends", bad)
    return bad


def build():
    TUBES.clear()
    _radiator()
    _hoses()
    _air_cleaner()
    _exhaust()
    _battery()
    _brakes()
    _brake_pipes()
    _fuel()
    _coil()
    _regulator()
    _horn()
    _washer()
    _wiper_motor()
    _throttle()
