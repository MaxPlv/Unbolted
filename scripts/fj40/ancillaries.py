"""Engine-bay and under-floor ancillaries of the Toyota Land Cruiser FJ40 (2F, North America 1976-78, LHD).

Radiator with fan shroud and coolant recovery tank, coolant and heater hoses, heater blower,
air cleaner with its long lid over the carburettor, exhaust system, battery with tray and
cables, brake booster with the tandem master cylinder, clutch master cylinder with its line
to the slave cylinder, brake pipes and flexible hoses, fuel line with in-line filter,
ignition coil, voltage regulator, horn, washer tank, wiper motor, accelerator rod.

Checked against the Toyota parts catalogue FJ40LV-KCJA 1977 and photos of a 1978 truck:
research/fj40_audit_engine.md lists every assembly and what is still unconfirmed.

No pipe, hose or cable ends in mid-air: every end sits on a stub, union, grommet or bracket
of this module, or on an interface point of another module. Points on the engine are imported
from engine.py through ENG.W() (engine frame -> world), the height of the frame rails comes
from chassis.rail_z(). A hose that slides onto a neighbour's stub ends up to 18 mm behind its
tip. TUBES lists every tube path; audit() measures both ends against the rest of the module.

All coordinates are world coordinates in metres (see spec.py).
"""
import math
import bmesh
from mathutils import Vector, Matrix

from carkit import lib, mats
from carkit.lib import Asm
from . import spec as S
from . import engine as ENG
from .chassis import rail_z, yi as rail_yi, yo as rail_yo, P_FUEL_RETURN, X_TUBE_R, Z_TUBE_R

G = "ancillaries"

mats.PALETTE.setdefault("anc_black_steel", dict(color=(0.014, 0.014, 0.015), roughness=0.40,
                                                coat=0.3, coat_rough=0.3))
mats.PALETTE.setdefault("anc_rad_brass", dict(color=(0.66, 0.47, 0.17), metallic=1.0,
                                              roughness=0.40, bump=(0.06, 70)))
mats.PALETTE.setdefault("anc_rad_core", dict(color=(0.010, 0.010, 0.011), roughness=0.62))
mats.PALETTE.setdefault("anc_rad_paint", dict(color=(0.011, 0.011, 0.012), roughness=0.30, coat=0.5, coat_rough=0.2))
mats.PALETTE.setdefault("anc_cad", dict(color=(0.66, 0.57, 0.36), metallic=1.0, roughness=0.34, bump=(0.05, 60)))
mats.PALETTE.setdefault("anc_hot_hose", dict(color=(0.30, 0.29, 0.27), metallic=0.5, roughness=0.55))
mats.PALETTE.setdefault("anc_valve_grey", dict(color=(0.33, 0.33, 0.32), metallic=0.7, roughness=0.5))
mats.PALETTE.setdefault("anc_tank", dict(color=(0.84, 0.84, 0.80), roughness=0.42))
mats.PALETTE.setdefault("anc_tank_blue", dict(color=(0.50, 0.66, 0.74), roughness=0.38, transmission=0.2))
mats.PALETTE.setdefault("anc_paper", dict(color=(0.80, 0.70, 0.42), roughness=0.9))
mats.PALETTE.setdefault("anc_lead", dict(color=(0.40, 0.41, 0.43), metallic=1.0, roughness=0.5))
mats.PALETTE.setdefault("anc_red", dict(color=(0.50, 0.02, 0.02), roughness=0.5))
mats.PALETTE.setdefault("anc_label", dict(color=(0.80, 0.62, 0.05), roughness=0.5))
mats.PALETTE.setdefault("anc_bakelite", dict(color=(0.045, 0.020, 0.012), roughness=0.35))
mats.PALETTE.setdefault("anc_fluid", dict(color=(0.80, 0.76, 0.60), roughness=0.35,
                                          transmission=0.35))

BS = "anc_black_steel"
BRASS = "anc_rad_brass"

YI, YO = S.rail_y(0.0)                # inner / outer face of a frame rail (|Y|) ahead of X 0.60; behind it rail_yi(x) / rail_yo(x)
rzt = lambda x: rail_z(x)[1]          # top and bottom of a rail at x (factory drawing, spec.rail_z)
rzb = lambda x: rail_z(x)[0]
XF = S.X_FIREWALL                     # firewall, engine side
YW = S.Y_INNER_WING                   # inner wing walls

# every pipe / hose / cable built by pipe(): (name, path, radius). Used by audit().
TUBES = []
# ends that are open by design: (tube name, 0 = first point | 1 = last point)
OPEN_ENDS = {("air_cleaner_snorkel", 1), ("exh_tailpipe", 1), ("radiator_overflow_tube", 1)}

# interface points that belong to other modules (their stub / union / port is AT the point).
# Those of the engine come from engine.py, which keeps its own frame: W() gives world coordinates.
_W = ENG.W
TH_OUT, WP_IN, WP_IN_D = _W(ENG.TH_OUT), _W(ENG.WP_IN), ENG.WP_IN_D     # thermostat outlet (left), pump inlet (right)
HEAT_RET = _W(ENG.HEAT_RET)                # heater return stub on the water pump (right)
VAC_PORT = _W(ENG.VAC_PORT)                # booster nipple on the inlet manifold, pointing left
P_THROTTLE_EYE = tuple(_W(ENG.THROTTLE_EYE))   # eye of the carburettor's throttle lever
P_CALIPER_L = (0.060, -0.590, 0.450)       # front brake unions on the knuckle tabs (axles.py):
P_CALIPER_R = (0.060, 0.590, 0.450)        # inboard face, the union's axis is Y
P_REAR_TEE = (2.285, -0.050, 0.441)        # top port of the T-piece on the rear axle (axles.py)
P_CLUTCH_SLAVE = (0.639, 0.198 + S.Y_POWER, 0.679)     # mouth of the inlet boss on top of the slave cylinder,
                                           # RIGHT of the bell housing (transmission.py)
P_STARTER_TERM = tuple(_W(ENG.STARTER_TERM))            # tip of the solenoid's battery stud, left of the block (engine.py);
                                           # the stud lies along X, the solenoid is behind it
P_ACCEL_FIREWALL = (0.683, -0.287, 0.905)  # accelerator rod comes through the firewall here
P_COIL_TOWER = (0.3275, 0.2306 + S.Y_POWER, 0.9255)    # tip of the distributor cap's centre tower (engine.py:
D_COIL_TOWER = (0.0, 0.4226, 0.9063)       # P_COIL_TOWER); its axis, pointing away from the cap
P_FUEL_PUMP_IN = (S.P_FUEL_PUMP_IN[0], S.P_FUEL_PUMP_IN[1] + S.Y_POWER, S.P_FUEL_PUMP_IN[2])
P_FUEL_RET = tuple(_W(ENG.FUEL_RET))       # lower end of the engine's return pipe, pointing right
P_FUEL_TANK_RET = P_FUEL_RETURN            # foot of the tank's return pipe (chassis.py)
P_CHOKE_FIREWALL = (-0.160, 1.135)        # (Y, Z) of the choke cable's grommet in the firewall
P_HEATER_OUT = _W(ENG.HEATER_OUT)          # union at the left rear corner of the head, pointing up
CHECK_V_IN = _W((ENG.CHECK_V.x, ENG.CHECK_V.y, 0.930))     # check valve of the air injection, inlet pointing down
EXTERNAL = [_W(ENG.EXH_OUT), _W(ENG.CARB_TOP), TH_OUT, WP_IN, P_HEATER_OUT, HEAT_RET, VAC_PORT, P_FUEL_RET, P_FUEL_TANK_RET,
            _W(ENG.PUMP_IN), _W(ENG.PUMP_OUT), CHECK_V_IN, _W(ENG.STOVE), _W(ENG.VC_OUT), _W(ENG.GF_PORT), _W(ENG.TP_PORT), _W(ENG.CHOKE_EYE),
            P_FUEL_PUMP_IN, S.P_FUEL_TANK_OUT, P_CALIPER_L, P_CALIPER_R,
            P_REAR_TEE, P_CLUTCH_SLAVE, P_ACCEL_FIREWALL, P_COIL_TOWER]
# points set HERE, different from spec.py (photos of 1977-78 US cars, catalogue):
P_CLUTCH_MASTER = (0.643, -0.600, 1.020)   # clutch master cylinder: OUTBOARD of the booster
HEATER_DUCT = (0.470, 0.850)               # (Y, Z) of the heater blower's outlet through the firewall
P_RAD_TOP = Vector((-0.302, -0.200, 1.000))      # radiator stubs: both on the LEFT, facing rearward
P_RAD_BOTTOM = Vector((-0.307, -0.200, 0.634))

BOOST_Y = S.P_BRAKE_BOOSTER[1]
BOOST_R = 0.112

# fan of the engine (engine.py): X -0.286..-0.243, blade tips at FAN_R round (FAN_Y, FAN_Z)
FAN_Y, FAN_Z, FAN_R = S.Y_POWER, 0.830, 0.164

# radiator. body.py's support stands ahead of X = RX0: two uprights with the holes for the
# mounting bolts at |Y| RAD_BOLT_Y, heights RAD_BOLT_Z.
RX0, RX1 = -0.376, -0.332             # tanks, front and rear face
RY = 0.277                            # half width of the tanks
Z_BT0, Z_BT1 = 0.617, 0.695           # bottom tank
Z_TT0, Z_TT1 = 0.966, 1.060           # top tank
RAD_BOLT_Y, RAD_BOLT_Z = 0.317, (0.740, 0.834, 0.928)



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


def wall(x):
    """Inner face of the body side (|Y|) at x, below the crease (body.py: yb(x) less the sheet)."""
    t = max(0.0, min(1.0, (x - S.X_NOSE) / (S.X_TAPER - S.X_NOSE)))
    return S.Y_NOSE + (S.Y_BODY - S.Y_NOSE) * t - 0.0045


def wall_tab(name, x0, x1, z0, z1, s=1, t=0.0025, **kw):
    """Flat tab lying against the tapering body side."""
    kw.setdefault("mat", BS)
    kw.setdefault("bevel", 0.0006)
    return lib.prism(name, [(x0, s * wall(x0)), (x1, s * wall(x1)), (x1, s * (wall(x1) - t)),
                            (x0, s * (wall(x0) - t))], "XY", z0, z1, **kw)


# --------------------------------------------------------------------------
# radiator and fan shroud
# --------------------------------------------------------------------------
def _radiator():
    rad = Asm("anc_radiator", "Radiator", G, out=(0, 0, 1), info={
        "Type": "Down-flow, tube and fin",
        "Finish": "Painted black",
        "Fan": "Engine-driven, in a steel shroud",
    })
    fx, fy = -0.354, 0.130                        # filler neck, right of centre
    zn = Z_TT1
    p_top, p_bot = P_RAD_TOP, P_RAD_BOTTOM
    yd, zd = 0.225, 0.640                         # drain tap, rear face of the bottom tank
    TK = "anc_rad_paint"

    fin_core("radiator_core", RX0 + 0.004, RX1 - 0.005, -0.272, 0.272, Z_BT1, Z_TT0, mat="anc_rad_core",
             asm=rad)
    # top tank with filler neck, pressed ribs and the top hose stub
    tt = lib.prism("t", lib.fillet2d([(RX0, Z_TT0, 0.003), (RX1, Z_TT0, 0.003),
                                      (RX1, Z_TT1, 0.016), (RX0, Z_TT1, 0.016)], n=6),
                   "XZ", -RY, RY, mat=TK, bevel=0.0015)
    lib.boolean_cut(tt, [lib.cyl("cut", (fx, fy, zn - 0.030), (fx, fy, zn + 0.010), 0.0165)])
    rib = []
    for k in range(9):                            # raised panels with narrow grooves between them
        y = -0.236 + 0.059 * k
        o = lib.prism("t", lib.fillet2d([(RX0 - 0.0022, Z_TT0 + 0.012, 0.002), (RX1 + 0.0022, Z_TT0 + 0.012, 0.002),
                                         (RX1 + 0.0022, Z_TT1 + 0.0022, 0.0175), (RX0 - 0.0022, Z_TT1 + 0.0022, 0.0175)], n=6),
                      "XZ", y - 0.0245, y + 0.0245, mat=TK, bevel=0.0020, bevel_seg=3)
        if abs(y - fy) < 0.050:
            lib.boolean_cut(o, [lib.cyl("cut", (fx, fy, zn - 0.030), (fx, fy, zn + 0.010), 0.0168)])
        rib.append(o)
    lib.join("radiator_top_tank", [
        tt, *rib,
        bx("t", RX0 - 0.0015, RX1 + 0.0005, -RY, RY, Z_TT0 - 0.004, Z_TT0 + 0.003, mat=TK,
           bevel=0.0008),
        lib.ring("t", (fx, fy, zn - 0.003), (fx, fy, zn + 0.0125), 0.021, 0.0165, mat=TK),
        lib.ring("t", (fx, fy, zn + 0.010), (fx, fy, zn + 0.013), 0.0245, 0.0165, mat=TK),
        stub("t", (RX1 - 0.002, p_top.y, p_top.z), p_top, 0.019, mat=TK),
    ], asm=rad)
    # bottom tank with the bottom hose stub and the drain boss
    bt = lib.prism("t", lib.fillet2d([(RX0, Z_BT0, 0.014), (RX1, Z_BT0, 0.014),
                                      (RX1, Z_BT1, 0.003), (RX0, Z_BT1, 0.003)], n=6),
                   "XZ", -RY, RY, mat=TK, bevel=0.0015)
    lib.boolean_cut(bt, [lib.cyl("cut", (RX1 - 0.012, yd, zd), (RX1 + 0.01, yd, zd), 0.004,
                                 seg=16)])
    lib.join("radiator_bottom_tank", [
        bt,
        bx("t", RX0 - 0.0015, RX1 + 0.0005, -RY, RY, Z_BT1 - 0.003, Z_BT1 + 0.004, mat=TK,
           bevel=0.0008),
        stub("t", (RX1 - 0.002, p_bot.y, p_bot.z), p_bot, 0.0175, mat=TK),
        lib.ring("t", (RX1 - 0.001, yd, zd), (RX1 + 0.004, yd, zd), 0.010, 0.004, seg=20,
                 mat=TK),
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
    # overflow: short spigot on the filler neck, hose to the coolant recovery tank
    pipe("radiator_overflow_spigot", [(fx, fy + 0.019, zn + 0.007), (fx, fy + 0.044, zn + 0.007)],
         0.0032, wall=0.001, seg=12, mat=TK, asm=rad)

    # ---- pressure cap ---------------------------------------------------------------
    cap = Asm("anc_rad_cap", "Radiator cap", G, parent=rad, out=(0, 0, 1),
              info={"Type": "Pressure cap, bayonet"})
    zc = zn + 0.0131
    lib.join("radiator_cap", [
        lib.lathe("c", [(0.0, 0.0), (0.0285, 0.0), (0.0295, 0.002), (0.0295, 0.008),
                        (0.0265, 0.0112), (0.0240, 0.0115), (0.0, 0.0115)],
                  origin=(fx, fy, zc), axis=(0, 0, 1), seg=40, mat="steel"),
        bx("c", fx - 0.006, fx + 0.006, fy - 0.036, fy + 0.036, zc, zc + 0.006, mat="steel",
           bevel=0.0015),
    ], asm=cap)
    # printed disc: yellow with black bands
    lib.cyl("radiator_cap_print", (fx, fy, zc + 0.0110), (fx, fy, zc + 0.0118), 0.0245, seg=40, mat="anc_label", asm=cap)
    lib.join("radiator_cap_print_black", [
        lib.ring("c", (fx, fy, zc + 0.0112), (fx, fy, zc + 0.0121), 0.0245, 0.0225, seg=40, mat="plastic_black"),
        lib.box("c", fx - 0.0155, fx - 0.0100, fy - 0.0125, fy + 0.0125, zc + 0.0112, zc + 0.0121, mat="plastic_black", bevel=0.0),
        lib.box("c", fx - 0.0020, fx + 0.0005, fy - 0.0150, fy + 0.0150, zc + 0.0112, zc + 0.0121, mat="plastic_black", bevel=0.0),
        lib.box("c", fx + 0.0050, fx + 0.0075, fy - 0.0140, fy + 0.0140, zc + 0.0112, zc + 0.0121, mat="plastic_black", bevel=0.0),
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

    # ---- fan shroud: ring round the engine's fan, open at the bottom where the water pipe
    #      crosses, two wings bolted to the rear flanges of the side brackets -------------------
    sh = Asm("anc_fan_shroud", "Fan shroud", G, parent=rad, out=(0.6, 0, 1),
             info={"Material": "Pressed steel",
                   "Purpose": "Makes the fan draw through the whole core"})
    ro, ri = FAN_R + 0.0235, FAN_R + 0.0220
    xs0, xs1 = RX1 + 0.0005, -0.262
    g0, g1 = math.radians(-128), math.radians(-52)        # the gap at the bottom
    n = 96
    ang = [g1 + (2 * math.pi - (g1 - g0)) * k / n for k in range(n + 1)]

    def sector(r1, r0, a, b):
        return lib.prism("s", [(FAN_Y + r1 * math.cos(t), FAN_Z + r1 * math.sin(t)) for t in ang]
                         + [(FAN_Y + r0 * math.cos(t), FAN_Z + r0 * math.sin(t)) for t in reversed(ang)],
                         "YZ", a, b, mat="anc_cad", bevel=0.0)

    parts = [sector(ro, ri, xs0, xs1), sector(ro + 0.008, ri, xs1 - 0.0015, xs1)]   # ring and its rolled lip
    a1 = math.asin((0.964 - FAN_Z) / ro)
    rb = ro + 0.0125                                      # raised bead pressed round the arch
    a0 = math.asin((0.700 - FAN_Z) / ro)
    zsb = (0.760, 0.834, 0.908)
    for s in (-1, 1):
        arc = [(FAN_Y + s * ro * math.cos(a1 + (a0 - a1) * k / 24), FAN_Z + ro * math.sin(a1 + (a0 - a1) * k / 24))
               for k in range(25)]
        holes = [lib.circle2d(s * 0.297, z, 0.004, 10) for z in zsb]
        parts.append(lib.prism("s", [(s * 0.312, 0.700), (s * 0.312, 0.964)] + arc, "YZ",
                               xs0, xs0 + 0.0015, holes=holes, mat="anc_cad", bevel=0.0))
        b1, b0 = math.asin((0.957 - FAN_Z) / rb), math.asin((0.707 - FAN_Z) / rb)
        parts.append(lib.tube("s", [(xs0 + 0.0012, FAN_Y + s * rb * math.cos(b1 + (b0 - b1) * k / 24), FAN_Z + rb * math.sin(b1 + (b0 - b1) * k / 24))
                                    for k in range(25)], 0.0030, seg=12, mat="anc_cad"))
        parts.append(lib.tube("s", [(xs0 + 0.0012, s * 0.284, 0.712), (xs0 + 0.0012, s * 0.284, 0.952)], 0.0022, seg=10, mat="anc_cad"))
    sh.add(lib.join("fan_shroud", parts))
    hexes("fan_shroud_bolts", [((xs0 + 0.0015, s * 0.297, z), (1, 0, 0), 0.0055, 0.004)
                               for s in (-1, 1) for z in zsb], sh)

    # ---- coolant recovery tank, right front ------------------------------------------------
    ct = Asm("anc_coolant_tank", "Coolant recovery tank", G, parent=rad, out=(0, 0.6, 1),
             info={"Purpose": "Takes the overflow and gives it back", "Fitted": "From 1975"})
    cx, cy, z0, z1 = -0.222, 0.452, 0.830, 0.990
    lib.join("coolant_tank", [
        lib.lathe("c", [(0.0, 0.0), (0.040, 0.0), (0.047, 0.005), (0.048, 0.012), (0.048, z1 - z0 - 0.022),
                        (0.045, z1 - z0 - 0.010), (0.034, z1 - z0), (0.023, z1 - z0 + 0.003), (0.023, z1 - z0 + 0.014),
                        (0.0, z1 - z0 + 0.014)], origin=(cx, cy, z0), axis=(0, 0, 1), seg=48, mat="anc_tank")]
        + [lib.ring("c", (cx, cy, z0 + h), (cx, cy, z0 + h + 0.003), 0.0492, 0.0470, seg=48, mat="anc_tank")
           for h in (0.045, 0.100)], asm=ct)
    zt = z1 + 0.010
    lib.join("coolant_tank_cap", [
        lib.prism("c", star(0.0265, 0.0250, 20, cx, cy), "XY", zt, zt + 0.014, mat="plastic_black", bevel=0.001),
        lib.cyl("c", (cx - 0.008, cy, zt + 0.012), (cx - 0.008, cy, zt + 0.024), 0.0045, seg=12, mat="plastic_black"),
    ], asm=ct)
    lib.join("coolant_tank_bracket", [
        lib.ring("b", (cx, cy, z0 + 0.066), (cx, cy, z0 + 0.082), 0.0500, 0.0482, seg=48, mat=BS),
        bx("b", cx - 0.012, cx + 0.012, cy + 0.0485, wall(cx - 0.012) - 0.002, z0 + 0.066, z0 + 0.082, mat=BS),
        wall_tab("b", cx - 0.020, cx + 0.020, z0 + 0.045, z0 + 0.105),
        lib.cyl("b", (cx, cy, z0 - 0.0025), (cx, cy, z0 - 0.0003), 0.040, seg=40, mat=BS),
        bx("b", cx - 0.012, cx + 0.012, cy + 0.030, wall(cx - 0.012) - 0.002, z0 - 0.0025, z0 - 0.0003, mat=BS),
        wall_tab("b", cx - 0.014, cx + 0.014, z0 - 0.030, z0 - 0.0003),
    ], asm=ct)
    hexes("coolant_tank_bolts", [((cx, wall(cx) - 0.0025, z0 + h), (0, -1, 0), 0.0055, 0.004)
                                 for h in (0.053, 0.097, -0.018)], ct)
    z_ = zn + 0.007
    hose("radiator_overflow_hose", [(fx, fy + 0.030, z_), (fx, 0.300, z_), (-0.300, 0.400, 1.070), (cx - 0.008, cy - 0.010, 1.085),
                                    (cx - 0.008, cy, 1.060), (cx - 0.008, cy, zt + 0.014)], 0.0056, ct, fillet=0.018,
         wall=0.0020, seg=12, off=0.007)


# --------------------------------------------------------------------------
# coolant hoses, heater hoses
# --------------------------------------------------------------------------
def _hoses():
    hs = Asm("anc_cooling_hoses", "Radiator hoses", G, out=(0, 0, 1), info={
        "Top Hose": "Thermostat housing to top tank",
        "Bottom Hose": "Bottom tank to water pump, through a steel pipe",
    })
    a = Asm("anc_hose_top", "Radiator top hose", G, parent=hs, out=(0, 0, 1))
    pt, pr = TH_OUT, P_RAD_TOP
    knurl_hose("hose_rad_top", [(pt.x, pt.y + 0.014, pt.z), (pt.x, pr.y, pt.z + 0.002), (pr.x - 0.016, pr.y, pr.z)], 0.0238, a, fillet=0.072,
               cuff=0.030, wall=0.0045)
    a = Asm("anc_hose_bottom", "Radiator bottom hoses and pipe", G, parent=hs, out=(0, -0.3, -1),
            info={"Steel Pipe": "Crosses in front of the crankshaft pulley"})
    pb, z = P_RAD_BOTTOM, P_RAD_BOTTOM.z
    xp, yr = -0.269, 0.105
    hose("hose_rad_bottom", [(pb.x - 0.016, pb.y, z), (xp, pb.y, z), (xp, pb.y + 0.056, z)], 0.0213, a,
         fillet=0.037, wall=0.0036, off=0.009, clip_face=((0, 0, 1), (0, 0, 1)))
    xu, rp = -0.1765, 0.0150                               # it rises between the fan belt and the timing cover
    pipe("radiator_water_pipe", [(xp, pb.y + 0.034, z), (xp, yr, z), (xu, yr, z), (xu, yr, 0.776)], rp, wall=0.0015, seg=24, fillet=0.032, mat=BS, asm=a)
    lib.join("radiator_water_pipe_bracket", [      # strap to the front face of the timing cover's bolts is hidden: a tab to the tank
        lib.ring("b", (xp, 0.040, z), (xp, 0.052, z), 0.0166, 0.0151, seg=28, mat=BS),
        bx("b", RX1 - 0.0005, xp - 0.0156, 0.040, 0.052, z - 0.0015, z + 0.0015, mat=BS, bevel=0.0005),
    ], asm=a)
    pw, dw = WP_IN, WP_IN_D
    hose("hose_rad_pump", [tuple(pw - dw * 0.014), tuple(pw + dw * 0.020), (-0.1655, yr - 0.004, 0.832), (-0.1692, yr, 0.804, 0.015), (xu, yr, 0.784, 0.015), (xu, yr, 0.750)], 0.0168, a, fillet=0.020, wall=0.0019, off=0.008)

    # ---- heater hoses: feed from the rear of the head, return to the water pump -----------
    ht = Asm("anc_heater_hoses", "Heater hoses", G, out=(0, 0.3, 1), info={
        "Feed": "From the rear of the cylinder head, through a tap",
        "Return": "Steel pipe along the engine to the water pump",
        "Heater": "In the cab, behind the firewall",
    })
    g_feed, g_ret = (Vector(p) for p in S.P_HEATER_FIREWALL)
    R = 0.0118
    a = Asm("anc_heater_hose_feed", "Heater feed hose", G, parent=ht, out=(0, 0.3, 1))
    po = Vector(P_HEATER_OUT)
    v = Vector((0.6520, 0.0430, 1.026))                    # heater tap on the firewall: inlet on the left, outlet below
    zh = 1.142
    hose("hose_heater_feed", [tuple(po - Vector((0, 0, 0.014))), (po.x, po.y, zh), (po.x + 0.006, -0.055, zh + 0.002), (v.x, v.y - 0.052, 1.085), (v.x, v.y - 0.052, v.z),
                              (v.x, v.y - 0.022, v.z)], R, a, fillet=0.040, wall=0.003, seg=16, off=0.007, clip_face=((-1, 0, 0), (-1, 0, 0)))
    xc_ = po.x + 0.0025
    lib.join("heater_hose_strap", [
        lib.ring("s", (xc_, -0.092, zh + 0.0005), (xc_, -0.078, zh + 0.0005), R + 0.0017, R + 0.0002, seg=32, mat="zinc"),
        bx("s", xc_ + R + 0.0012, XF - 0.0004, -0.092, -0.078, zh + 0.0010, zh + 0.0026, mat="zinc", bevel=0.0004),
        bx("s", XF - 0.0020, XF - 0.0004, -0.092, -0.078, zh - 0.022, zh + 0.0026, mat="zinc", bevel=0.0004)], asm=a)
    hexes("heater_hose_strap_screw", [((XF - 0.0020, -0.085, zh - 0.013), (-1, 0, 0), 0.0050, 0.0035)], a)
    vt = Asm("anc_heater_valve", "Heater tap", G, parent=ht, out=(-0.6, 0, 0.6), info={"Works": "Cable from the heater control on the dashboard"})
    lib.join("heater_valve_body", [
        lib.cyl("v", (v.x - 0.018, v.y, v.z), (v.x + 0.016, v.y, v.z), 0.0165, seg=32, edge=0.002, mat="anc_valve_grey"),
        lib.cyl("v", (v.x, v.y - 0.012, v.z), (v.x, v.y - 0.018, v.z), 0.0115, seg=24, mat="anc_valve_grey"),
        stub("v", (v.x, v.y - 0.016, v.z), (v.x, v.y - 0.038, v.z), 0.0088, wall=0.002, mat="anc_valve_grey"),
        lib.cyl("v", (v.x, v.y, v.z - 0.012), (v.x, v.y, v.z - 0.018), 0.0115, seg=24, mat="anc_valve_grey"),
        stub("v", (v.x, v.y, v.z - 0.016), (v.x, v.y, v.z - 0.038), 0.0088, wall=0.002, mat="anc_valve_grey"),
        lib.prism("v", lib.rect2d(v.y - 0.028, v.y + 0.028, v.z - 0.011, v.z + 0.011, 0.006), "YZ", XF - 0.0150, XF - 0.0004, mat="anc_valve_grey", bevel=0.001),
        lib.cyl("v", (v.x - 0.018, v.y, v.z), (v.x - 0.026, v.y, v.z), 0.0055, seg=16, mat="zinc")], asm=vt)
    hexes("heater_valve_screws", [((XF - 0.0150, v.y + s * 0.0215, v.z), (-1, 0, 0), 0.0045, 0.0035) for s in (-1, 1)], vt)
    xl = v.x - 0.0245
    lib.join("heater_valve_lever", [
        lib.prism("l", hull2d([(v.y, v.z, 0.0075), (v.y + 0.010, v.z + 0.032, 0.0048)]), "YZ", xl - 0.0008, xl + 0.0008, mat="zinc", bevel=0.0003),
        lib.cyl("l", (xl - 0.004, v.y + 0.010, v.z + 0.032), (xl + 0.006, v.y + 0.010, v.z + 0.032), 0.0032, seg=12, mat="zinc")], asm=vt)
    g = Vector((XF, 0.0300, 1.0980))                         # its cable goes through a grommet into the cab
    lib.tube("heater_valve_cable", [(xl + 0.004, v.y + 0.010, v.z + 0.032), (xl + 0.004, v.y + 0.006, v.z + 0.060), (XF - 0.026, g.y, g.z), (XF - 0.0030, g.y, g.z)], 0.0022,
             seg=8, fillet=0.014, mat="rubber_hose", asm=vt)
    lib.lathe("heater_valve_cable_grommet", [(0.0020, 0.0), (0.0060, 0.0), (0.0090, 0.004), (0.0090, 0.0066), (0.0020, 0.0066)], origin=(XF - 0.0068, g.y, g.z), axis=(1, 0, 0),
              seg=20, closed=True, mat="rubber", asm=vt)
    hose("hose_heater_feed_rear", [(v.x, v.y, v.z - 0.024), (v.x, v.y + 0.002, g_feed.z + 0.006), (0.630, 0.085, g_feed.z - 0.004), (0.630, 0.168, g_feed.z - 0.004), (0.652, g_feed.y, g_feed.z), tuple(g_feed)],
         R, a, fillet=0.024, wall=0.003, clip=(1, 0), seg=16, off=0.007, clip_face=((-1, 0, 0), None))
    a = Asm("anc_heater_hose_return", "Heater return pipe and hoses", G, parent=ht,
            out=(0, 1, 0.5))
    pr = HEAT_RET
    yr, zr, yc, zu = 0.272, 0.880, 0.098, 0.968           # outside the alternator; over it, close to the engine
    hose("hose_heater_return_front", [(pr.x, pr.y - 0.013, pr.z), (pr.x, yc, pr.z), (pr.x, yc, 0.955)], R, a, fillet=0.024, wall=0.003, seg=14,
         off=0.007, clip_face=((0, 0, 1), (-1, 0, 0)))
    pipe("heater_return_pipe", [(pr.x, yc, 0.937), (pr.x, yc, zu), (-0.034, yc + 0.004, zu), (-0.034, yr, zu), (0.030, yr, zr), (0.545, yr, zr)], 0.008, wall=0.0012, seg=14,
         fillet=0.018, mat="zinc", asm=a)
    hose("hose_heater_return_rear", [(0.518, yr, zr), (0.580, yr, zr), (0.630, g_ret.y, g_ret.z),
                                     tuple(g_ret)], R, a, fillet=0.035, wall=0.003, clip=(1, 0),
         seg=14, off=0.010)
    # grommets in the firewall (the holes are body.py's)
    for nm, g in (("feed", g_feed), ("return", g_ret)):
        lib.lathe(f"heater_grommet_{nm}", [(R, 0.0), (0.018, 0.0), (0.018, 0.004), (0.015, 0.0065),
                                           (R, 0.0065)], origin=(XF - 0.0068, g.y, g.z),
                  axis=(1, 0, 0), seg=28, closed=True, mat="rubber", asm=ht)


def _heater_blower():
    """Blower of the front heater: black housing on the engine side of the firewall."""
    bl = Asm("anc_heater_blower", "Heater blower", G, out=(-0.3, 0.6, 1), info={
        "Drive": "Electric motor, 12 V",
        "Blows": "Through the firewall into the heater"})
    cx, cy = 0.588, 0.468
    z0, z1, R = 0.747, 0.912, 0.076
    lib.join("heater_blower_housing", [
        lib.lathe("h", [(0.0, 0.0), (R - 0.016, 0.0), (R - 0.004, 0.005), (R, 0.014), (R + 0.001, 0.086), (R + 0.0035, 0.087),
                        (R + 0.0035, 0.092), (R + 0.001, 0.093), (R - 0.002, 0.150), (R - 0.007, 0.159), (R - 0.018, 0.165), (0.034, 0.165),
                        (0.034, 0.169), (0.0, 0.169)], origin=(cx, cy, z0), axis=(0, 0, 1), seg=64, mat=BS),
        # square case round the lower half, lugs where the two halves are screwed together
        lib.prism("h", lib.rect2d(cx - R - 0.001, cx + R - 0.002, cy - R - 0.001, cy + R - 0.004, 0.020), "XY", z0 + 0.003, z0 + 0.064, mat=BS, bevel=0.005, bevel_seg=3),
        *[lib.prism("h", hull2d([(cx + (R - 0.004) * math.cos(a), cy + (R - 0.004) * math.sin(a), 0.010), (cx + (R + 0.0075) * math.cos(a), cy + (R + 0.0075) * math.sin(a), 0.0062)], 20),
                    "XY", z0 + 0.0845, z0 + 0.0945, mat=BS, bevel=0.0012) for a in (0.9 + math.pi * k / 3 for k in range(6))],
        # outlet duct to the firewall, with its flange
        lib.cyl("h", (cx + 0.030, HEATER_DUCT[0], HEATER_DUCT[1]), (XF - 0.046, HEATER_DUCT[0], HEATER_DUCT[1]), 0.0430, seg=40, mat=BS),
        lib.prism("h", lib.rect2d(HEATER_DUCT[0] - 0.054, HEATER_DUCT[0] + 0.054, HEATER_DUCT[1] - 0.054, HEATER_DUCT[1] + 0.054, 0.012),
                  "YZ", XF - 0.0045, XF - 0.0005, holes=[lib.circle2d(*HEATER_DUCT, 0.0436, 40)], mat=BS, bevel=0.0),
        lib.ring("h", (XF - 0.047, *HEATER_DUCT), (XF - 0.0022, *HEATER_DUCT), 0.0440, 0.0405, seg=40, mat=BS),
    ], asm=bl)
    lib.join("heater_blower_motor", [
        lib.lathe("m", [(0.0, 0.0), (0.029, 0.0), (0.030, 0.002), (0.030, 0.038), (0.026, 0.044), (0.011, 0.046), (0.011, 0.051),
                        (0.0, 0.051)], origin=(cx, cy, z1 + 0.0042), axis=(0, 0, 1), seg=40, mat="zinc"),
        lib.lathe("m", [(0.030, 0.0), (0.043, 0.0), (0.043, 0.002), (0.030, 0.002)], origin=(cx, cy, z1 + 0.0042), axis=(0, 0, 1),
                  seg=40, closed=True, mat="zinc"),
        bx("m", cx - 0.040, cx - 0.026, cy - 0.008, cy + 0.008, z1 + 0.010, z1 + 0.022, mat="plastic_black")], asm=bl)
    lib.bolt_circle("heater_blower_motor_screws", (cx, cy, z1 + 0.0062), (0, 0, 1), 0.0365, 3, 0.0042, 0.004, mat="zinc", asm=bl, phase=0.5)
    lib.bolt_circle("heater_blower_rim_screws", (cx, cy, z0 + 0.0960), (0, 0, 1), R + 0.0070, 6, 0.0038, 0.0032, mat="zinc", asm=bl, phase=0.9)
    hexes("heater_blower_bolts", [((XF - 0.0045, HEATER_DUCT[0] + a * 0.047, HEATER_DUCT[1] + b * 0.047), (-1, 0, 0), 0.0050, 0.004)
                                  for a in (-1, 1) for b in (-1, 1)], bl)
    # two leads from the motor to a plug on the firewall
    xq, yq, zq = XF - 0.0005, 0.375, 0.985
    lib.join("heater_blower_plug", [bx("p", xq - 0.016, xq, yq - 0.011, yq + 0.011, zq - 0.008, zq + 0.008, mat="plastic_white", bevel=0.001)], asm=bl)
    for k in (0, 1):
        lib.tube(f"heater_blower_lead_{k + 1}", [(cx - 0.038, cy - 0.004 + 0.007 * k, z1 + 0.020), (cx - 0.038, cy - 0.004 + 0.007 * k, z1 + 0.060), (cx - 0.010, 0.412 + 0.005 * k, z1 + 0.074),
                                                 (xq - 0.040, yq + 0.004 * k - 0.002, zq), (xq - 0.015, yq + 0.004 * k - 0.002, zq)], 0.0018, seg=8, fillet=0.014, mat="rubber_hose", asm=bl)


# --------------------------------------------------------------------------
# air cleaner
# --------------------------------------------------------------------------
def knurl_hose(name, pts, r, asm, fillet=0.06, depth=0.0016, cuff=0.032, nu=26, seg=156, wall=0.003):
    """Rubber hose with a moulded diamond pattern, plain cuffs, double-wire clamps at both ends."""
    P0 = fpath(pts, fillet, 12)
    step = 2 * math.pi * r / nu / 6.0
    P, ss = resample(P0, step)
    L = ss[-1]
    pitch = 2 * math.pi * r / nu * 1.5
    ob = lib.tube(name, [tuple(p) for p in P], r, seg=seg, cap=False, mat="rubber_hose")
    me, n = ob.data, len(P)
    assert len(me.vertices) == n * seg, (len(me.vertices), n, seg)
    for i in range(n):
        s = ss[i]
        f = max(0.0, min(1.0, (s - cuff) / 0.006, (L - cuff - s) / 0.006))
        if f <= 0.0:
            continue
        c = P[i]
        for k in range(seg):
            v = me.vertices[i * seg + k]
            a, b = nu * k / seg + s / pitch, nu * k / seg - s / pitch
            g = min(abs(a - round(a)), abs(b - round(b))) * 2.0          # 0 in a groove, 1 on a diamond
            v.co = c + (v.co - c) * (1.0 - f * depth * max(0.0, 1.0 - g / 0.45) / r)
    TUBES.append((name, [tuple(p) for p in P], r))
    asm.add(ob)
    ends = []
    for p, q in ((P[0], P[4]), (P[-1], P[-5])):
        d = (q - p).normalized()
        ends.append(lib.ring("e", p, p + d * 0.004, r - 0.0002, r - wall, seg=48, mat="rubber_hose"))
        ends.append(lib.ring("e", p, p + d * 0.050, r - wall + 0.0004, r - wall, seg=48, mat="rubber_hose"))
    lib.join(name + "_ends", ends, asm=asm)
    cl = []
    for p, q in ((P[0], P[4]), (P[-1], P[-5])):
        d = (q - p).normalized()
        for o in (0.0115, 0.0165):
            cl.append(lib.lathe("w", [(r - 0.0002, -0.0011), (r + 0.0018, -0.0011), (r + 0.0018, 0.0011), (r - 0.0002, 0.0011)], origin=p + d * o, axis=d, seg=48,
                                closed=True, mat="zinc"))
        up = Vector((0, 0, 1)) - d * d.z
        up.normalize()
        c = p + d * 0.014 + up * (r + 0.0045)
        t = d.cross(up)
        cl.append(lib.cyl("w", c - t * 0.013, c + t * 0.013, 0.0022, seg=10, mat="zinc"))
        cl += [lib.cyl("w", c + t * a - up * 0.004, c + t * a + up * 0.0030, 0.0046, seg=14, mat="zinc") for a in (-0.007, 0.007)]
        cl.append(lib.cyl("w", c + t * 0.013, c + t * 0.016, 0.0045, seg=6, mat="zinc", smooth=None))
    lib.join(name + "_clamps", cl, asm=asm)
    return P


def band_clamp(name, p, d, r, w=0.010):
    """Two flat gold bands with their screw lug, round a hose at p."""
    p, d = Vector(p), Vector(d).normalized()
    up = Vector((0, 0, 1)) - d * d.z
    up.normalize()
    t = d.cross(up)
    o = [lib.ring(name, p - d * (w / 2), p + d * (w / 2), r + 0.0012, r - 0.0003, seg=44, mat="anc_cad")]
    for s in (-1, 1):
        q = p + up * (r + 0.0005) + t * (s * 0.005)
        o.append(lib.cyl(name, q, q + up * 0.011, 0.0042, seg=4, mat="anc_cad", smooth=None))
    q = p + up * (r + 0.0075)
    o.append(lib.cyl(name, q - t * 0.013, q + t * 0.013, 0.0020, seg=8, mat="anc_cad"))
    return o


AC_C, AC_A, AC_B, AC_N = (-0.020, -0.312), 0.140, 0.120, 2.3     # drum of the air cleaner: centre, half axes, exponent
AC_FLOOR, AC_RIM = 1.040, 1.142
AC_ARM = (0.400, -0.232, 0.055)                                   # rear end of the lid's arm, beside the brake reservoirs: centre, radius
AC_FRONT = Vector((-0.040, -0.262, 1.012))                        # stub under the drum for the air pump's intake hose, pointing down
AC_REAR = Vector((0.478, -0.232, 1.166))                          # stub at the rear end of the arm for the breather hose, pointing rearward
HORN_D = Vector((-0.55, -0.20, -0.81)).normalized()
HORN = Vector((-0.229, -0.461, 1.050))                            # round outlet of the snorkel, pointing forward and down
HOT_TAP = Vector((-0.150, -0.408, 1.026))                         # hot-air inlet under the snorkel, pointing down
FLAP_M = Vector((-0.150, -0.408, 1.1188))                         # vacuum motor of the heat flap, on top of the snorkel
FLAP_D = Vector((-0.425, 0.905, 0.0)).normalized()                # ... and its vacuum nipple
AC_Z0, AC_ZT = AC_RIM + 0.0004, 1.198                             # foot and crown of the lid's arm where the bonnet leaves room
# underside of the closed bonnet over the cleaner (skin and the cross brace at X 0.07..0.13), ray-cast on body.py's
# model 20.12.2026, in mm: rows X -0.150..0.325 every 0.025, columns Y -0.46..-0.18 every 0.02. The arm's crown is
# pressed down under it with 8 mm to spare (ac_zmap), as the real one follows the bonnet.
BON = ((1150, 1154, 1157, 1160, 1162, 1169, 1181, 1193, 1198, 1199, 1200, 1201, 1202, 1202, 1203),
       (1153, 1157, 1160, 1163, 1165, 1171, 1183, 1194, 1201, 1202, 1203, 1203, 1204, 1205, 1205),
       (1156, 1160, 1163, 1166, 1168, 1174, 1185, 1195, 1202, 1204, 1205, 1206, 1206, 1207, 1207),
       (1159, 1163, 1166, 1169, 1171, 1177, 1187, 1197, 1204, 1206, 1207, 1208, 1208, 1209, 1209),
       (1162, 1166, 1169, 1172, 1175, 1180, 1189, 1198, 1205, 1208, 1209, 1210, 1210, 1211, 1211),
       (1166, 1169, 1172, 1175, 1178, 1183, 1191, 1200, 1207, 1210, 1211, 1212, 1212, 1213, 1213),
       (1169, 1172, 1175, 1178, 1181, 1186, 1194, 1202, 1208, 1212, 1213, 1214, 1214, 1215, 1215),
       (1172, 1175, 1178, 1181, 1184, 1189, 1196, 1203, 1210, 1214, 1215, 1216, 1216, 1217, 1217),
       (1175, 1178, 1181, 1184, 1187, 1192, 1198, 1205, 1211, 1215, 1217, 1217, 1218, 1219, 1219),
       (1178, 1162, 1164, 1166, 1170, 1175, 1180, 1185, 1191, 1196, 1197, 1198, 1199, 1199, 1200),
       (1181, 1163, 1165, 1168, 1171, 1177, 1182, 1187, 1192, 1196, 1198, 1199, 1200, 1200, 1201),
       (1184, 1166, 1168, 1171, 1174, 1179, 1184, 1189, 1193, 1198, 1199, 1201, 1202, 1202, 1203),
       (1187, 1190, 1194, 1196, 1199, 1203, 1208, 1213, 1218, 1221, 1224, 1225, 1225, 1226, 1226),
       (1190, 1194, 1197, 1199, 1202, 1206, 1210, 1215, 1219, 1223, 1225, 1226, 1227, 1228, 1228),
       (1193, 1197, 1200, 1202, 1205, 1209, 1213, 1217, 1221, 1225, 1227, 1228, 1229, 1229, 1230),
       (1196, 1200, 1203, 1205, 1208, 1212, 1215, 1219, 1223, 1226, 1229, 1230, 1231, 1231, 1232),
       (1199, 1203, 1206, 1208, 1211, 1214, 1218, 1222, 1225, 1228, 1230, 1232, 1232, 1233, 1233),
       (1202, 1206, 1209, 1211, 1214, 1217, 1221, 1224, 1227, 1230, 1232, 1233, 1234, 1235, 1235),
       (1206, 1209, 1212, 1214, 1217, 1220, 1223, 1226, 1229, 1232, 1234, 1235, 1236, 1237, 1237),
       (1209, 1212, 1215, 1217, 1220, 1223, 1226, 1229, 1231, 1234, 1236, 1237, 1238, 1239, 1239))


def bonnet_under(x, y):
    fi = min(max((x + 0.150) / 0.025, 0.0), len(BON) - 1.0001)
    fj = min(max((y + 0.460) / 0.020, 0.0), len(BON[0]) - 1.0001)
    i, j = int(fi), int(fj)
    u, v = fi - i, fj - j
    return 0.001 * ((BON[i][j] * (1 - v) + BON[i][j + 1] * v) * (1 - u) + (BON[i + 1][j] * (1 - v) + BON[i + 1][j + 1] * v) * u)


AC_BEND = (0.150, 0.180)                                         # where the arm steps up behind the bonnet's cross brace, along the arm


def ac_zmap(x, y, z):
    """Height z of the lid's arm, pressed down where the bonnet comes lower than its crown: one flat slope over the drum
    and one level behind the bonnet's brace, both 8 mm or more under BON, with a soft step between them."""
    zb = AC_Z0 + 0.006
    if z <= zb:
        return z
    ux, uy = AC_ARM[0] - AC_C[0], AC_ARM[1] - AC_C[1]
    n = math.hypot(ux, uy)
    dx, dy = x - AC_C[0], y - AC_C[1]
    a, b = (dx * ux + dy * uy) / n, (dy * ux - dx * uy) / n
    t = min(1.0, max(0.0, (a - AC_BEND[0]) / (AC_BEND[1] - AC_BEND[0])))
    t = t * t * (3 - 2 * t)
    top = (1.1710 + 0.0440 * a + 0.1715 * b) * (1 - t) + 1.1950 * t
    return zb + (z - zb) * (top - zb) / (AC_ZT - zb)


def _ac_press(ob, shift=None):
    if shift is None:                                      # long flat faces get points to bend at, only where the step is
        ux, uy = AC_ARM[0] - AC_C[0], AC_ARM[1] - AC_C[1]
        n = math.hypot(ux, uy)
        bm = bmesh.new()
        bm.from_mesh(ob.data)
        for k in range(13):
            a = AC_BEND[0] + (AC_BEND[1] - AC_BEND[0]) * k / 12
            bmesh.ops.bisect_plane(bm, geom=bm.verts[:] + bm.edges[:] + bm.faces[:], dist=1e-6,
                                   plane_co=(AC_C[0] + ux / n * a, AC_C[1] + uy / n * a, 0.0), plane_no=(ux / n, uy / n, 0.0))
        bm.to_mesh(ob.data)
        bm.free()
    for v in ob.data.vertices:
        if shift is None:
            v.co.z = ac_zmap(v.co.x, v.co.y, v.co.z)
        else:
            v.co.z += ac_zmap(v.co.x, v.co.y, shift) - shift


def _air_cleaner():
    """Dry-type cleaner beside the valve cover on the LEFT (carburettor side): a round-oval drum at the front with the
    element, a long ribbed lid arm running back from it over the carburettor, the snorkel out of the drum to the front
    and down. Rebuilt to the 1978 49-state truck (rkmotors photos 570395, 570397, 570431: the valve cover and its filler
    cap stay uncovered along their whole length) and catalogue MA1578H / MA3651C (17700 cleaner, 17705 cap, 17801
    element, 17700A wing nut, 17700F stud, 17882 hose, 17751 inlet)."""
    pc = Vector(_W(ENG.CARB_TOP))
    ccx, ccy = AC_C
    M = "anc_rad_paint"
    ac = Asm("anc_air_cleaner", "Air cleaner", G, out=(0, 0, 1), info={
        "Type": "Dry paper element",
        "Location": "Left of the valve cover, over the carburettor",
        "Lid": "A long arm carries the air back to the carburettor",
    })

    def ov(off=0.0, n=96):
        return ellipse(AC_A + off, AC_B + off, n, ccx, ccy, AC_N)

    body = Asm("anc_ac_body", "Air cleaner body", G, parent=ac, out=(0, 0, -1))
    zf, zr = AC_FLOOR, AC_RIM
    T = 0.0016

    def L3(pts, z):
        return [(x, y, z) for x, y in pts]
    bowl = lib.loft("d", [L3(ov(-0.012), zf), L3(ov(-0.004), zf + 0.002), L3(ov(0.0), zf + 0.008), L3(ov(0.0), zr)], cap=True, mat=M, smooth=40)
    lib.boolean_cut(bowl, [lib.loft("cut", [L3(ov(-0.012), zf + T), L3(ov(-T), zf + 0.010), L3(ov(-T), zr + 0.01)], cap=True)])

    # snorkel: rectangular trunk out of the drum's front-left wall, bending down into a round outlet
    def sec(c, d, hw, hh, rr):
        d = Vector(d).normalized()
        s = Vector((-d.y, d.x, 0.0)).normalized()
        u = d.cross(s)
        if u.z < 0:
            u, s = -u, -s
        return [tuple(Vector(c) + s * a + u * b) for a, b in lib.rect2d(-hw, hw, -hh, hh, rr, 6)]
    d0 = Vector((-0.80, -0.60, 0.0))
    st = [((-0.080, -0.356, 1.097), d0, 0.042, 0.024, 0.010), ((-0.130, -0.394, 1.095), d0, 0.042, 0.024, 0.010),
          ((-0.174, -0.427, 1.093), d0, 0.042, 0.024, 0.011), ((-0.186, -0.436, 1.090), (-0.80, -0.50, -0.30), 0.040, 0.026, 0.016),
          (HORN - HORN_D * 0.048, HORN_D, 0.0310, 0.0310, 0.0308), (HORN, HORN_D, 0.0310, 0.0310, 0.0308)]     # round spigot for the hose
    sn = lib.loft("d", [sec(*s) for s in st], cap=True, mat=M, smooth=50)
    core = [(c, d, hw - T, hh - T, max(0.004, rr - T)) for c, d, hw, hh, rr in st]
    core[0] = (Vector(st[0][0]) - d0 * 0.03, *core[0][1:])
    core[-1] = (HORN + HORN_D * 0.006, *core[-1][1:])
    cutter = lambda: lib.loft("cut", [sec(*s) for s in core], cap=True)
    lib.boolean_cut(sn, [lib.loft("cut", [L3(ov(-0.0004), zf - 0.02), L3(ov(-0.0004), zr + 0.02)], cap=True)])
    lib.boolean_cut(sn, [cutter()])
    lib.boolean_cut(sn, [lib.cyl("cut", (HOT_TAP.x, HOT_TAP.y, 1.058), (HOT_TAP.x, HOT_TAP.y, 1.082), 0.0160, seg=36)])
    lib.boolean_cut(bowl, [cutter()])
    lib.boolean_cut(bowl, [lib.cyl("cut", (AC_FRONT.x, AC_FRONT.y, zf - 0.01), (AC_FRONT.x, AC_FRONT.y, zf + 0.01), 0.0066, seg=20)])
    bead = [(x, y, 0.5 * (zf + zr)) for x, y in ov(0.0008)]
    lib.join("air_cleaner_bowl", [
        bowl, lib.tube("d", bead + bead[:2], 0.0022, seg=10, mat=M),
        stub("d", (AC_FRONT.x, AC_FRONT.y, zf + 0.0015), AC_FRONT, 0.0080, wall=0.0016, mat=M)], asm=body)
    lib.join("air_cleaner_studs", [lib.cyl("d", (ccx, ccy, zf), (ccx, ccy, ac_zmap(ccx, ccy, AC_ZT - 0.006)), 0.003, seg=12, mat="zinc")], asm=body)
    snk = Asm("anc_ac_snorkel", "Intake snorkel with heat flap", G, parent=ac, out=(-0.6, -0.6, 0), info={
        "Flap": "Mixes warm air from the exhaust manifold in cold weather"})
    lib.join("air_cleaner_snorkel", [
        sn, lib.ring("d", (HOT_TAP.x, HOT_TAP.y, HOT_TAP.z), (HOT_TAP.x, HOT_TAP.y, 1.0712), 0.0176, 0.0160, seg=36, mat=M)], asm=snk)
    fm = FLAP_M
    lib.join("air_cleaner_flap_motor", [
        lib.lathe("f", [(0.0, 0.0), (0.0130, 0.0), (0.0130, 0.004), (0.0215, 0.0055), (0.0240, 0.007), (0.0240, 0.0105), (0.0215, 0.0118), (0.0180, 0.0175),
                        (0.0060, 0.0195), (0.0, 0.0195)], origin=fm - Vector((0, 0, 0.0008)), axis=(0, 0, 1), seg=40, mat="anc_cad"),
        lib.cyl("f", fm + Vector((0, 0, 0.0155)), fm + FLAP_D * 0.040 + Vector((0, 0, 0.0155)), 0.0022, seg=10, mat="anc_cad")], asm=snk)

    el = Asm("anc_ac_element", "Paper element", G, parent=ac, out=(0, 0, 1))
    z0e, z1e = zf + 0.0035, zr - 0.0060
    n, pl = 170, []
    for k in range(2 * n):
        t = 2 * math.pi * k / (2 * n)
        off = -0.024 if k % 2 == 0 else -0.040
        c, s = math.cos(t), math.sin(t)
        pl.append((ccx + (AC_A + off) * math.copysign(abs(c) ** (2 / AC_N), c), ccy + (AC_B + off) * math.copysign(abs(s) ** (2 / AC_N), s)))
    inner = [(ccx + (x - ccx) * 0.985, ccy + (y - ccy) * 0.985) for x, y in pl]
    lib.prism("air_cleaner_element", pl, "XY", z0e + 0.004, z1e - 0.004, holes=[inner], mat="plastic_white", asm=el, bevel=0.0, smooth=None)
    for nm, a, b in (("bottom", z0e, z0e + 0.0042), ("top", z1e - 0.0042, z1e)):
        lib.prism(f"air_cleaner_element_cap_{nm}", ov(-0.020), "XY", a, b, holes=[ov(-0.046)], mat="rubber", asm=el, bevel=0.001)

    # ---- lid: flat cap on the drum and the long hollow arm from it back over the carburettor --------------
    lid = Asm("anc_ac_lid", "Air cleaner lid", G, parent=ac, out=(0, 0, 1))
    lidp = [lib.prism("l", ov(0.0045), "XY", zr + 0.0002, zr + 0.0016, mat=M, bevel=0.0),
            lib.prism("l", ov(0.0045), "XY", zr - 0.0060, zr + 0.0004, holes=[ov(0.0031)], mat=M, bevel=0.0),
            lib.prism("l", ov(-0.0060), "XY", zr + 0.0014, zr + 0.0034, holes=[ov(-0.0100)], mat=M, bevel=0.0009)]

    def tri(off):
        return hull2d([(ccx, ccy, 0.090 + off), (AC_ARM[0], AC_ARM[1], AC_ARM[2] + off)], 64)

    def ring3(off, z, n=150):                              # the same number of points on every outline
        q = tri(off)
        Ls = [0.0]
        for i in range(len(q)):
            a, b = q[i], q[(i + 1) % len(q)]
            Ls.append(Ls[-1] + math.hypot(b[0] - a[0], b[1] - a[1]))
        out, j = [], 0
        for k in range(n):
            s = Ls[-1] * k / n
            while Ls[j + 1] < s:
                j += 1
            a, b = q[j], q[(j + 1) % len(q)]
            f = (s - Ls[j]) / max(1e-9, Ls[j + 1] - Ls[j])
            out.append((a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f, z))
        return out
    zt, z0 = AC_ZT, AC_Z0
    hood = lib.loft("l", [ring3(0.005, z0), ring3(0.005, z0 + 0.0018), ring3(0.001, z0 + 0.0032), ring3(-0.0005, z0 + 0.0070), ring3(-0.002, zt - 0.012),
                          ring3(-0.005, zt - 0.0042), ring3(-0.0125, zt)], cap=True, mat=M, smooth=50)
    m0 = Vector((ccx, ccy, 0.0))
    uu = Vector((AC_ARM[0], AC_ARM[1], 0.0)) - m0
    LA = uu.length
    uu.normalize()
    vv = Vector((-uu.y, uu.x, 0.0))
    pr = m0 + uu * LA                                      # stud at the rear end of the arm
    wells = [(ccx, ccy, 0.0145, 0.0330), (pr.x, pr.y, 0.0100, 0.0210)]
    lib.boolean_cut(hood, [lib.cone("cut", (x, y, zt - 0.0175), (x, y, zt + 0.001), a, b, seg=48) for x, y, a, b in wells]
                    + [lib.cyl("cut", (x, y, zt - 0.030), (x, y, zt - 0.015), 0.0036, seg=16) for x, y, a, b in wells])
    lib.boolean_cut(hood, [lib.loft("cut", [ring3(-0.0025, z0 + 0.0016), ring3(-0.0035, zt - 0.0200), ring3(-0.008, zt - 0.0190)], cap=True)])
    lib.boolean_cut(hood, [lib.cyl("cut", (pc.x, pc.y, z0 - 0.003), (pc.x, pc.y, z0 + 0.004), 0.0455, seg=56),
                           lib.cyl("cut", (ccx, ccy, z0 - 0.003), (ccx, ccy, z0 + 0.004), 0.0800, seg=56),
                           lib.cyl("cut", (AC_ARM[0] + 0.040, AC_REAR.y, AC_REAR.z), (AC_REAR.x, AC_REAR.y, AC_REAR.z), 0.0066, seg=20)])
    # ribbed top: two long recessed panels either side of the centre line, the label between the ribs
    P = lambda a, b: ((m0 + uu * a + vv * b).x, (m0 + uu * a + vv * b).y)
    pan = []
    w = lambda a: 0.090 - 0.035 * a / LA - 0.016            # outer edge of a panel
    for a0, a1 in ((0.052, 0.214), (0.296, 0.390)):
        for s in (-1, 1):
            q = [P(a0, s * 0.010), P(a1, s * 0.010), P(a1, s * w(a1)), P(a0, s * w(a0))]
            pan.append((lib.fillet2d(q if s > 0 else q[::-1], r=0.009, n=5)))
    npan = len(pan)
    for a0 in (0.078, 0.112, 0.146, 0.180, 0.318, 0.352):                 # cross ribs left standing in the panels
        for s in (-1, 1):
            pan.append(lib.fillet2d([P(a0, s * 0.016), P(a0 + 0.022, s * 0.016), P(a0 + 0.022, s * 0.040), P(a0, s * 0.040)][::(1 if s > 0 else -1)], r=0.004, n=3))
    lib.boolean_cut(hood, [lib.prism("cut", q, "XY", zt - 0.0024, zt + 0.004, bevel=0.0) for q in pan[:npan]])
    lidp.append(hood)
    lidp += [lib.prism("l", q, "XY", zt - 0.0026, zt - 0.0004, mat=M, bevel=0.0006) for q in pan[npan:]]
    for q in pan[:npan]:                                      # raised bead round each panel
        lidp.append(lib.tube("l", [(p[0], p[1], zt - 0.0002) for p in q] + [(q[0][0], q[0][1], zt - 0.0002), (q[1][0], q[1][1], zt - 0.0002)], 0.0011, seg=8, mat=M))
    # the drum's cap is open under the arm, so that the air gets from the element to the carburettor
    lib.boolean_cut(lidp[0], [lib.loft("cut", [ring3(-0.004, zr - 0.004), ring3(-0.004, zr + 0.006)], cap=True)])
    lidp.append(lib.ring("l", (pc.x, pc.y, pc.z - 0.0065), (pc.x, pc.y, z0 + 0.0020), 0.0478, 0.0462, seg=56, mat=M))
    lidp.append(stub("l", (AC_ARM[0] + AC_ARM[2] - 0.004, AC_REAR.y, AC_REAR.z), AC_REAR, 0.0080, wall=0.0016, mat=M))
    _ac_press(lib.join("air_cleaner_cap", lidp, asm=lid))
    lib.ring("air_cleaner_cap_seal", (pc.x, pc.y, pc.z - 0.0034), (pc.x, pc.y, pc.z + 0.0040), 0.0460, 0.0415, seg=48, mat="rubber", asm=lid)
    # label "DRY TYPE AIR CLEANER" on the flat strip along the centre line
    Rl = Matrix.Translation((m0.x, m0.y, 0)) @ Matrix.Rotation(math.atan2(uu.y, uu.x), 4, "Z")
    o = [lib.box("l", 0.066, 0.138, -0.0075, 0.0075, zt - 0.0002, zt + 0.0008, mat="steel_brushed", bevel=0.0)]
    o += [lib.box("l", 0.070 + 0.0115 * k, 0.0785 + 0.0115 * k, -0.005 + 0.001 * (k % 2), 0.005 - 0.0015 * (k % 3), zt + 0.0007, zt + 0.0011, mat="plastic_black", bevel=0.0)
          for k in range(6)]
    for b in o:
        b.data.transform(Rl)
    _ac_press(lib.join("air_cleaner_label", o, asm=lid))
    wn = Asm("anc_ac_wing_nut", "Wing nut and stud nut", G, parent=ac, out=(0, 0, 1))
    z = zt - 0.0172
    o = [lib.cyl("w", (ccx, ccy, z), (ccx, ccy, z + 0.0015), 0.0125, seg=24, mat="zinc"),
         lib.cyl("w", (ccx, ccy, z + 0.0015), (ccx, ccy, z + 0.010), 0.0065, seg=16, mat="zinc"),
         lib.prism("w", [(ccx + dx, z + dz) for dx, dz in (
             (-0.017, 0.004), (-0.019, 0.018), (-0.013, 0.019), (-0.006, 0.008), (0.006, 0.008),
             (0.013, 0.019), (0.019, 0.018), (0.017, 0.004))], "XZ", ccy - 0.0016, ccy + 0.0016, mat="zinc", bevel=0.0006)]
    o.append(lib.cyl("w", (pr.x, pr.y, z0 + 0.0010), (pr.x, pr.y, zt - 0.006), 0.003, seg=12, mat="zinc"))        # stud 17700F at the rear end
    o.append(lib.cyl("w", (pr.x, pr.y, zt - 0.0162), (pr.x, pr.y, zt - 0.0097), 0.0068, seg=6, mat="zinc", smooth=None))
    o.append(lib.cyl("w", (pr.x, pr.y, zt - 0.0172), (pr.x, pr.y, zt - 0.0162), 0.0090, seg=24, mat="zinc"))
    _ac_press(lib.join("air_cleaner_wing_nuts", o, asm=wn), shift=zt - 0.0172)
    # wire-loop spring clips round the rim, clear of the arm and the snorkel
    sc = []
    for deg in (95, 150, 265, 305):
        t = math.radians(deg)
        c, s = math.cos(t), math.sin(t)
        e = 2 / AC_N
        x, y = ccx + AC_A * math.copysign(abs(c) ** e, c), ccy + AC_B * math.copysign(abs(s) ** e, s)
        nv = Vector((math.copysign(abs((x - ccx) / AC_A) ** (AC_N - 1), c) / AC_A, math.copysign(abs((y - ccy) / AC_B) ** (AC_N - 1), s) / AC_B, 0)).normalized()
        Mx = Matrix.Translation((x, y, zr)) @ Matrix.Rotation(math.atan2(nv.y, nv.x), 4, "Z")
        loop = [(0.0035, -0.010, -0.022), (0.0100, -0.011, -0.014), (0.0105, -0.011, -0.002), (0.0070, -0.0095, 0.0046), (0.0005, -0.0080, 0.0042)]
        loop = loop + [(a, -b, z_) for a, b, z_ in reversed(loop)]
        for b in (lib.box("k", 0.0002, 0.0020, -0.0085, 0.0085, -0.033, -0.016, mat="zinc", bevel=0.0005),
                  lib.cyl("k", (0.0035, -0.0105, -0.022), (0.0035, 0.0105, -0.022), 0.0028, seg=12, mat="zinc"),
                  lib.tube("k", loop, 0.0012, seg=8, fillet=0.003, fillet_n=4, mat="zinc")):
            b.data.transform(Mx)
            sc.append(b)
    lib.join("air_cleaner_clips", sc, asm=lid)

    # stay from the floor of the drum down to the inlet manifold
    br = Asm("anc_ac_bracket", "Air cleaner stay", G, parent=ac, out=(0, 0.3, -1), info={"Mounting": "Bolted to the inlet manifold"})
    xs, ys, zm = 0.052, -0.2360, 0.9695
    lib.join("air_cleaner_bracket", [
        bx("b", xs - 0.012, xs + 0.012, ys - 0.016, ys + 0.0025, zm, zm + 0.0025, mat=BS, bevel=0.0006),
        bx("b", xs - 0.009, xs + 0.009, ys, ys + 0.0025, zm + 0.002, zf - 0.0004, mat=BS, bevel=0.0006),
        bx("b", xs - 0.012, xs + 0.012, ys - 0.020, ys + 0.0025, zf - 0.0026, zf - 0.0004, mat=BS, bevel=0.0006)], asm=br)
    hexes("air_cleaner_bracket_bolts", [((xs, ys - 0.0085, zm + 0.0025), (0, 0, 1), 0.0055, 0.0045)], br)

    # ---- cool-air hose 17882 from the snorkel down to the inlet 17751 beside the radiator, hot-air hose from the stove
    ch = Asm("anc_ac_cool_air", "Cool-air inlet and hose", G, parent=ac, out=(-0.6, -0.4, 0.3), info={
        "Takes Air": "Beside the radiator, outside the hot engine bay"})
    x0, x1, y0, y1, z0_, z1_ = -0.338, -0.215, -0.514, -0.424, 0.925, 1.000
    qd = -HORN_D
    a = HORN - HORN_D * 0.016                             # the hose slides 16 mm over the snorkel's spigot
    b = HORN + HORN_D * 0.062
    q = b - qd * 0.004
    duct = lib.loft("d", [[(x, y, z) for y, z in lib.rect2d(y0 + o, y1 - o, z0_ + o, z1_ - o, 0.010, 5)] for x, o in
                          ((x0, -0.004), (x0 + 0.003, -0.004), (x0 + 0.0035, 0.0), (x1 - 0.014, 0.0), (x1, 0.010))], cap=True, mat=M, smooth=40)
    lib.boolean_cut(duct, [lib.prism("cut", lib.rect2d(y0 + 0.0018, y1 - 0.0018, z0_ + 0.0018, z1_ - 0.0018, 0.0085), "YZ", x0 - 0.01, x1 - 0.013, bevel=0.0),
                           lib.cyl("cut", q - qd * 0.040, q + qd * 0.005, 0.0312, seg=40)])
    neck = lib.ring("d", q - qd * 0.022, q + qd * 0.020, 0.0330, 0.0314, seg=48, mat=M)
    tb = [bx("d", RX1 + 0.0024, RX1 + 0.0046, y1 - 0.002, y1 + 0.106, 0.934, 0.960, mat=M, bevel=0.0005)]     # tab to the radiator's side bracket
    lib.join("air_duct", [duct, neck] + tb, asm=ch)
    hexes("air_duct_bolts", [((RX1 + 0.0046, y1 + 0.096, 0.947), (1, 0, 0), 0.0055, 0.0045)], ch)
    corr_hose("cool_air_hose", [tuple(a), tuple(a + HORN_D * 0.022), tuple(b - HORN_D * 0.022), tuple(b)], 0.0385, ch, fillet=0.010, pitch=0.0118, depth=0.0048,
              cuff=0.020, wall=0.0022, seg=44, clip=(0, 0))
    lib.join("cool_air_hose_cuffs", [lib.ring("c", a, a + HORN_D * 0.020, 0.0378, 0.0331, seg=44, mat="rubber_hose"),
                                     lib.ring("c", b, b + qd * 0.020, 0.0378, 0.0331, seg=44, mat="rubber_hose")], asm=ch)
    lib.join("cool_air_hose_clamps", band_clamp("c", a + HORN_D * 0.011, HORN_D, 0.0385) + band_clamp("c", b + qd * 0.011, qd, 0.0385), asm=ch)

    hh = Asm("anc_ac_hot_air", "Hot-air hose", G, parent=ac, out=(-0.3, -0.8, 0), info={
        "Runs From": "The sheet-metal shroud on the exhaust manifold"})
    sv, sd = _W(ENG.STOVE), ENG.STOVE_D
    t = HOT_TAP
    corr_hose("hot_air_hose", [(t.x, t.y, t.z + 0.014), (t.x, t.y, t.z - 0.040), (-0.095, -0.372, 0.984), (0.000, -0.322, 0.975), (sv.x, -0.304, 0.905),
                               tuple(sv + sd * 0.045), tuple(sv - sd * 0.012)], 0.0215, hh,
              fillet=0.024, pitch=0.0062, depth=0.0020, cuff=0.014, wall=0.0020, seg=32, mat="anc_hot_hose", clip=(0, 0))
    lib.join("hot_air_hose_clamps", band_clamp("c", (t.x, t.y, t.z + 0.004), (0, 0, -1), 0.0215, 0.007) + band_clamp("c", sv - sd * 0.003, sd, 0.0215, 0.007), asm=hh)

    # ---- breather hose from the valve cover, back over its rear end to the arm --------------------------------
    bh = Asm("anc_ac_breather", "Breather hose", G, parent=ac, out=(0.5, 0.3, 0.5), info={"Connects": "Valve cover to the air cleaner"})
    vo, vd = _W(ENG.VC_OUT), ENG.VC_OUT_D
    r_ = AC_REAR
    hose("breather_hose", [tuple(vo - vd * 0.011), tuple(vo + vd * 0.026), (0.585, 0.034, 1.140), (0.555, -0.030, 1.168), (0.540, -0.190, 1.168), (0.515, r_.y, r_.z),
                           (r_.x - 0.009, r_.y, r_.z)], 0.0120, bh, fillet=0.022, wall=0.0030, seg=16, off=0.005, clip=(1, 1))


PIPE_R = 0.025
EY = -0.245                           # front and centre pipe inside the left rail
ZE = 0.430                            # level run inside the left rail, through the holes in the walls of cross-member No. 2
# 1978 49-state truck (hood label NON-CATALYST), catalogue FJ40LV-KCJA, exhaust sheet MA1914C (7501-): front pipe 17410-61050,
# three-bolt joint (gasket 17451) with bracket 17420A / cushion 17420B / clamp 17420C, centre pipe 17420-61031 kicking up over
# the rear axle, two-bolt flange (17451), then "tail pipe assy" 17405-61022 (Jul 1977 - Jan 1979) = silencer lying ACROSS the
# car behind the axle with its tail pipe, out behind the RIGHT rear wheel (also IH8MUD "stock rear muffler 1978 2F").
# NO converter: 17400 (sheet MA3845C) is listed only from 01.1979 (USA and California).
# The rkmotors truck (photos 570437 / 570440 / 570441) carries a non-original system: a silver flat can ahead of the axle on
# the left and a tail pipe out behind the LEFT wheel, no Toyota part number fits it. EXH_PHOTO = True builds that one instead.
EXH_PHOTO = False
FLX = 1.640                           # three-bolt joint (1) behind cross-member No. 2: front pipe -> centre pipe
X_H1, Z_H1, Y_H1 = 0.640, 0.523, -0.215   # front pipe bracket 17410C: bolted under the bell housing (its underside, ray-cast on the model)
MX, MZ, MR = 2.700, 0.548, 0.0720     # silencer: round drum lying ACROSS the car behind the axle
MY0, MY1 = -0.105, 0.235
OUT_R = 0.0222                        # outlet pipe
Z_EXH_JOINT = ENG.EXH_OUT.z - 0.0012  # under the gasket
_E = ENG.W(ENG.EXH_OUT)
EXH_DOWN = [(_E.x, _E.y, Z_EXH_JOINT), (_E.x, _E.y, 0.540), (_E.x + 0.110, EY, ZE), (0.690, EY, ZE), (1.300, EY, ZE), (FLX, EY, ZE)]
# centre pipe: over the rear axle OUTBOARD of the left damper (it leans inboard to the tube's stud at |Y| 0.220), then across
EXH_CENTRE = [(FLX, EY, ZE), (2.110, EY, ZE + 0.010), (2.200, -0.300, 0.560), (2.330, -0.335, 0.640, 0.15), (2.385, -0.335, 0.640, 0.06), (2.450, -0.335, 0.610, 0.06),
              (2.518, -0.318, 0.588, 0.0), (2.590, -0.300, 0.565, 0.10), (MX, -0.262, MZ), (MX, MY0 - 0.034, MZ)]
# out to the right between the spring and the rail, which has splayed out over it here, to behind the right rear wheel
EXH_TAIL = [(MX, MY1 + 0.004, MZ), (MX, 0.360, MZ), (MX + 0.015, 0.430, 0.500), (MX + 0.030, 0.560, 0.495), (MX + 0.120, 0.660, 0.490), (MX + 0.205, 0.730, 0.475)]
# photo variant (EXH_PHOTO): joint further forward, flat can ahead of the axle, tail pipe over the axle and out on the left
P_FLX, P_FLS = 1.150, 1.672           # three-bolt joint, two-bolt flange at the can
SX0, SX1 = 1.700, 2.060               # can shell
SW, SH = 0.090, 0.058                 # its half width (Y) and half height (Z)
P_TAIL = [(SX1 + 0.010, EY, ZE), (SX1 + 0.060, EY, ZE), (2.130, EY, ZE + 0.014), (2.200, -0.300, 0.560), (2.330, -0.335, 0.640, 0.15),
          (2.385, -0.335, 0.640, 0.06), (2.450, -0.335, 0.610, 0.06), (2.518, -0.318, 0.588, 0.0), (2.590, -0.330, 0.560, 0.06),
          (2.680, -0.450, 0.505, 0.06), (2.740, -0.575, 0.492, 0.05), (2.860, -0.590, 0.486), (2.932, -0.598, 0.478)]


def _hanger(n, label, asm, c, ax, hook, parts, bolts_, fixed):
    """Round rubber ring at c (its axis ax) between a hook on the car and an eye on the exhaust. hook = tube path
    from the bracket to the ring's upper hole, the eye hangs on the lower one."""
    h = Asm(f"anc_exh_hanger_{n}", label, G, parent=asm, out=(0, 0.3, 1), info={"Type": "Rubber ring", "Fixed To": fixed})
    c, ax = Vector(c), Vector(ax).normalized()
    up = Vector((0, 0, 1))
    side = ax.cross(up)
    lib.join(f"exh_hanger{n}_bracket", parts + [lib.tube("b", hook, 0.0050, seg=12, fillet=0.010, mat=BS)], asm=h)
    if bolts_:
        hexes(f"exh_hanger{n}_bolts", bolts_, h)
    o = plate(f"exh_hanger{n}_rubber", lib.circle2d(0, 0, 0.0300, 44), c - ax * 0.010, ax, 0.020, mat="rubber", asm=h, bevel=0.004, bevel_seg=3)
    lib.boolean_cut(o, [lib.cyl("cut", c + up * s * 0.0150 - ax * 0.03, c + up * s * 0.0150 + ax * 0.03, 0.0051, seg=16) for s in (-1, 1)])
    return h


def _rod(name, pts, asm):
    return lib.tube(name, pts, 0.0050, seg=12, fillet=0.010, mat="exhaust", asm=asm)


def _exhaust():
    photo = EXH_PHOTO
    ex = Asm("anc_exhaust", "Exhaust system", G, out=(0, 0, -1), info={
        "Version": "49-state, no catalytic converter",
        "Routing": "Inside the left frame rail, over the rear axle",
        "Silencer": "One, flat oval, ahead of the rear axle" if photo else "One, crosswise behind the rear axle",
        "Outlet": "Behind the left rear wheel" if photo else "Behind the right rear wheel",
    })
    flx = P_FLX if photo else FLX
    dp = Asm("anc_exh_downpipe", "Front exhaust pipe", G, parent=ex, out=(0, 0, -1),
             info={"Part": "17410", "Fixing": "Flange under the exhaust manifold", "Ends": "At a three-bolt joint " + ("ahead of" if photo else "behind") + " cross-member No. 2"})
    E0 = _E
    down = [p for p in EXH_DOWN[:-1] if p[0] < flx - 0.05] + [(flx, EY, ZE)]
    pipe("exh_downpipe", down, PIPE_R, wall=0.002, seg=28, fillet=0.085, n=12, mat="exhaust", asm=dp)
    lobes = [(E0.x + 0.041 * math.cos(a), E0.y + 0.041 * math.sin(a)) for a in (math.radians(v) for v in (90, 210, 330))]
    tri = hull2d([(E0.x, E0.y, 0.036)] + [(lx, ly, 0.011) for lx, ly in lobes], n=32)
    studs = [lib.circle2d(lx, ly, 0.0046, 10) for lx, ly in lobes]
    lib.prism("exh_gasket", tri, "XY", Z_EXH_JOINT, E0.z, holes=[lib.circle2d(E0.x, E0.y, 0.0195, 24)] + studs, mat="copper", asm=dp, bevel=0.0)
    lib.prism("exh_flange", tri, "XY", Z_EXH_JOINT - 0.008, Z_EXH_JOINT, holes=[lib.circle2d(E0.x, E0.y, 0.0253, 24)] + studs, mat="exhaust", asm=dp, bevel=0.001)
    hexes("exh_flange_nuts", [((lx, ly, Z_EXH_JOINT - 0.008), (0, 0, -1), 0.0068, 0.006) for lx, ly in lobes], dp, mat="brass")

    fp = Asm("anc_exh_front_pipe", "Centre exhaust pipe", G, parent=ex, out=(0, 0, -1),
             info={"Part": "17420", "Routing": "Back to the silencer ahead of the axle" if photo else "Over the rear axle, then across to the silencer"})
    sl = Asm("anc_exh_silencer", "Silencer", G, parent=ex, out=(0, 0, -1),
             info={"Part": "Non-original" if photo else "17405 (silencer and tail pipe in one piece)",
                   "Shape": "Flat oval, rolled end seams" if photo else "Round, rolled end seams",
                   "Position": "Ahead of the rear axle, inside the left rail" if photo else "Crosswise, behind the rear axle"})

    def joint(xj, a_front, a_rear, tag, angles, rl=0.040, hw=0.0335):
        """Bolted flange pair with a gasket between, in a plane across the pipe at X xj."""
        y, z = EY, ZE
        fl = [(y + rl * math.cos(a), z + rl * math.sin(a)) for a in (math.radians(v) for v in angles)]
        out = hull2d([(y, z, hw)] + [(a, b, 0.0105) for a, b in fl], n=32)
        hol = [lib.circle2d(a, b, 0.0043, 10) for a, b in fl]
        lib.prism(f"exh_{tag}_flange_front", out, "YZ", xj - 0.0095, xj - 0.0010, holes=[lib.circle2d(y, z, 0.0253, 28)] + hol, mat="exhaust", asm=a_front, bevel=0.001)
        lib.prism(f"exh_{tag}_gasket", out, "YZ", xj - 0.0010, xj + 0.0005, holes=[lib.circle2d(y, z, 0.0235, 28)] + hol, mat="copper", asm=a_rear, bevel=0.0)
        lib.prism(f"exh_{tag}_flange_rear", out, "YZ", xj + 0.0005, xj + 0.0090, holes=[lib.circle2d(y, z, 0.0253, 28)] + hol, mat="exhaust", asm=a_rear, bevel=0.001)
        hexes(f"exh_{tag}_bolts", [((xj + 0.0100, a, b), (1, 0, 0), 0.0064, 0.0055) for a, b in fl] + [((xj - 0.0105, a, b), (-1, 0, 0), 0.0064, 0.0060) for a, b in fl], a_rear)
    joint(flx, dp, fp, "joint", (90, 210, 330))                  # three bolts, gasket 17451

    if photo:
        joint(P_FLS, fp, sl, "joint2", (0, 180), rl=0.045, hw=0.0330)
        pipe("exh_front_pipe", [(flx + 0.0006, EY, ZE), (P_FLS - 0.0006, EY, ZE)], PIPE_R, wall=0.002, seg=28, n=12, mat="exhaust", asm=fp)
        sec = lambda x, hy, hz, r: [(x, EY + u, ZE + v) for u, v in lib.rect2d(-hy, hy, -hz, hz, r=r, n=10)]
        rs = SH - 0.004
        secs = [sec(P_FLS + 0.0095, 0.0252, 0.0252, 0.0251), sec(SX0 - 0.016, 0.0262, 0.0262, 0.0261), sec(SX0 - 0.004, SW - 0.012, SH - 0.010, SH - 0.016),
                sec(SX0, SW - 0.004, SH - 0.004, rs - 0.004), sec(SX0 + 0.002, SW, SH, rs), sec(SX1 - 0.002, SW, SH, rs), sec(SX1, SW - 0.004, SH - 0.004, rs - 0.004),
                sec(SX1 + 0.004, SW - 0.012, SH - 0.010, SH - 0.016), sec(SX1 + 0.012, 0.0262, 0.0262, 0.0261), sec(SX1 + 0.030, 0.0262, 0.0262, 0.0261)]
        obs = [lib.loft("c", secs, cap=False, mat="exhaust", smooth=40)]      # open necks: the pipes slide in
        for xs_ in (SX0 + 0.004, SX1 - 0.004):
            obs.append(lib.loft("s", [sec(xs_ - 0.004, SW + 0.0035, SH + 0.0035, rs + 0.0035), sec(xs_ + 0.004, SW + 0.0035, SH + 0.0035, rs + 0.0035)], cap=True,
                                mat="exhaust", smooth=40))
        for xb in (SX0 + 0.090, SX0 + 0.180, SX0 + 0.270):
            obs.append(lib.loft("b", [sec(xb - 0.003, SW + 0.0015, SH + 0.0015, rs + 0.0015), sec(xb + 0.003, SW + 0.0015, SH + 0.0015, rs + 0.0015)], cap=True,
                                mat="exhaust", smooth=40))
        lib.join("exh_silencer", obs, asm=sl)
        tp = Asm("anc_exh_tailpipe", "Tail pipe", G, parent=ex, out=(0, -0.6, -0.6),
                 info={"Routing": "Over the rear axle, under the left rail", "Outlet": "Behind the left rear wheel"})
        pipe("exh_tailpipe", P_TAIL, PIPE_R, wall=0.002, seg=28, fillet=0.060, n=12, mat="exhaust", asm=tp)
        rod2_asm, zp2 = tp, 0.588
    else:
        pipe("exh_front_pipe", [(flx + 0.0006, EY, ZE)] + EXH_CENTRE[1:], PIPE_R, wall=0.002, seg=28, fillet=0.095, n=12, mat="exhaust", asm=fp)
        ym = MY0 - 0.034
        lib.prism("exh_silencer_flange_pipe", lib.rect2d(MX - 0.052, MX + 0.052, MZ - 0.031, MZ + 0.031, 0.026), "XZ", ym - 0.0070, ym, holes=[
            lib.circle2d(MX, MZ, 0.0253, 28)] + [lib.circle2d(MX + s * 0.040, MZ, 0.0043, 10) for s in (-1, 1)], mat="exhaust", asm=fp, bevel=0.001)
        L = MY1 - MY0
        prof = [(PIPE_R + 0.001, 0.004), (MR - 0.014, 0.006), (MR - 0.006, 0.0025), (MR - 0.003, 0.0), (MR + 0.0022, 0.0), (MR + 0.0034, 0.0025), (MR + 0.0034, 0.0080),
                (MR + 0.0020, 0.0105), (MR, 0.0115), (MR, 0.020)]
        prof += [(r, L - h) for r, h in reversed(prof)]
        lib.join("exh_silencer", [
            lib.lathe("s", prof, origin=(MX, MY0, MZ), axis=(0, 1, 0), seg=72, mat="exhaust", smooth=35),
            lib.prism("s", lib.rect2d(MX - 0.0045, MX + 0.0045, MZ + MR - 0.0025, MZ + MR + 0.0016, 0.001), "XZ", MY0 + 0.013, MY1 - 0.013, mat="exhaust", bevel=0.0),
            lib.ring("s", (MX, ym + 0.0015, MZ), (MX, MY0 + 0.006, MZ), PIPE_R + 0.0015, PIPE_R - 0.002, seg=32, mat="exhaust"),
            lib.prism("s", lib.rect2d(MX - 0.052, MX + 0.052, MZ - 0.031, MZ + 0.031, 0.026), "XZ", ym + 0.0015, ym + 0.0085, holes=[
                lib.circle2d(MX, MZ, 0.0240, 28)] + [lib.circle2d(MX + s * 0.040, MZ, 0.0043, 10) for s in (-1, 1)], mat="exhaust", bevel=0.001),
            lib.ring("s", (MX, MY1 - 0.006, MZ), (MX, MY1 + 0.020, MZ), OUT_R + 0.0030, OUT_R + 0.0003, seg=32, mat="exhaust")], asm=sl)
        lib.prism("exh_silencer_gasket", lib.rect2d(MX - 0.052, MX + 0.052, MZ - 0.031, MZ + 0.031, 0.026), "XZ", ym, ym + 0.0015, holes=[
            lib.circle2d(MX, MZ, 0.0240, 28)] + [lib.circle2d(MX + s * 0.040, MZ, 0.0043, 10) for s in (-1, 1)], mat="copper", asm=sl, bevel=0.0)
        hexes("exh_silencer_flange_bolts", [((MX + s * 0.040, ym - 0.0070, MZ), (0, -1, 0), 0.0064, 0.0055) for s in (-1, 1)]
              + [((MX + s * 0.040, ym + 0.0085, MZ), (0, 1, 0), 0.0064, 0.0060) for s in (-1, 1)], sl)
        tp = Asm("anc_exh_tailpipe", "Outlet pipe", G, parent=ex, out=(0, 0.6, -0.6),
                 info={"Routing": "Under the right frame rail, over the spring", "Outlet": "Behind the right rear wheel"})
        pipe("exh_tailpipe", EXH_TAIL, OUT_R, wall=0.002, seg=24, fillet=0.055, n=10, mat="exhaust", asm=tp)
        rod2_asm, zp2 = fp, 0.588

    # ---- hangers ------------------------------------------------------------------------------------------
    # 1: bracket 17410C: a strap from two bolts under the bell housing down to a clamp round the front pipe
    h1 = Asm("anc_exh_hanger_1", "Exhaust pipe bracket, front", G, parent=ex, out=(0, 0.3, 1), info={"Part": "17410C", "Fixed To": "Bell housing"})
    xh = X_H1
    lib.join("exh_hanger1_bracket", [
        lib.ring("c", (xh - 0.010, EY, ZE), (xh + 0.010, EY, ZE), PIPE_R + 0.004, PIPE_R + 0.0002, seg=32, mat=BS),
        lib.prism("s", [(EY - 0.004, ZE + PIPE_R + 0.002), (EY + 0.004, ZE + PIPE_R + 0.002), (Y_H1 + 0.004, Z_H1 - 0.004), (Y_H1 - 0.004, Z_H1 - 0.004)],
                  "YZ", xh - 0.010, xh + 0.010, mat=BS, bevel=0.001),
        lib.box("f", xh - 0.022, xh + 0.022, Y_H1 - 0.018, Y_H1 + 0.012, Z_H1 - 0.004, Z_H1 - 0.0003, mat=BS, bevel=0.001)], asm=h1)
    hexes("exh_hanger1_bolts", [((xh + s_ * 0.013, Y_H1, Z_H1 - 0.004), (0, 0, -1), 0.0068, 0.005) for s_ in (-1, 1)], h1)
    # 2: rubber hanger behind the tubular cross-member No. 3, over the axle (17430F/G)
    xt, zt_, rt = X_TUBE_R, Z_TUBE_R, 0.022
    y2 = -0.318
    c2 = (xt + 0.066, y2, 0.645)
    _hanger(2, "Exhaust hanger, over the axle", ex, c2, (1, 0, 0),
            [(xt + 0.046, y2, c2[2] + 0.0150), (xt + 0.084, y2, c2[2] + 0.0150)],
            [lib.prism("b", [(xt + rt * 0.99, zt_ - 0.012), (xt + rt * 0.99, zt_ + 0.012), (xt + 0.052, zt_ + 0.004), (xt + 0.052, c2[2] + 0.007), (xt + 0.046, c2[2] + 0.007),
                             (xt + 0.046, zt_ - 0.006)], "XZ", y2 - 0.012, y2 + 0.012, mat=BS, bevel=0.001)],
            [], "Tubular cross-member")
    _rod("exh_hanger2_rod", [(c2[0] - 0.014, y2, c2[2] - 0.0150), (c2[0] + 0.022, y2, c2[2] - 0.0150), (c2[0] + 0.022, y2, zp2 + PIPE_R - 0.001)], rod2_asm)
    # 3: rubber hanger at the outlet (17420G)
    if photo:
        yo3 = -rail_yo(2.755) - 0.0003
        c3 = (2.760, -0.581, 0.548)
        zp3 = 0.492 + (0.486 - 0.492) * (c3[0] + 0.022 - 2.740) / 0.120
        _hanger(3, "Exhaust hanger, outlet", ex, c3, (1, 0, 0),
                [(c3[0] - 0.017, yo3 - 0.004, 0.598), (c3[0] - 0.017, c3[1], 0.598), (c3[0] - 0.017, c3[1], c3[2] + 0.0150), (c3[0] + 0.016, c3[1], c3[2] + 0.0150)],
                [bx("b", c3[0] - 0.040, c3[0] + 0.006, yo3 - 0.004, yo3, 0.575, 0.625, mat=BS, bevel=0.001)],
                [((c3[0] - 0.030, yo3 - 0.004, 0.612), (0, -1, 0), 0.0068, 0.005)], "Left frame rail, outside")
        _rod("exh_hanger3_rod", [(c3[0] - 0.016, c3[1], c3[2] - 0.0150), (c3[0] + 0.022, c3[1], c3[2] - 0.0150), (c3[0] + 0.022, c3[1], zp3 + PIPE_R - 0.001)], tp)
    else:
        x3 = MX - 0.050
        yr3 = rail_yi(x3 - 0.034) - 0.0003
        c3 = (MX - 0.020, 0.402, 0.600)
        zp3 = MZ + (0.500 - MZ) * (0.385 - 0.360) / (0.430 - 0.360)          # the outlet pipe's centre at Y 0.385
        _hanger(3, "Exhaust hanger, outlet", ex, c3, (1, 0, 0),
                [(x3 + 0.006, c3[1], c3[2] + 0.0150), (c3[0] + 0.016, c3[1], c3[2] + 0.0150)],
                [bx("b", x3 - 0.034, x3 + 0.010, yr3 - 0.004, yr3, c3[2] - 0.004, c3[2] + 0.036, mat=BS, bevel=0.001),
                 bx("b", x3 + 0.006, x3 + 0.010, c3[1] - 0.010, yr3 - 0.003, c3[2] + 0.004, c3[2] + 0.026, mat=BS, bevel=0.001)],
                [((x3 - 0.022, yr3 - 0.004, c3[2] + 0.016), (0, -1, 0), 0.0068, 0.005)], "Right frame rail, inside")
        _rod("exh_hanger3_rod", [(c3[0] - 0.016, c3[1], c3[2] - 0.0150), (c3[0] + 0.020, c3[1], c3[2] - 0.0150), (MX, 0.385, zp3 + OUT_R - 0.001)], tp)
    # 4: centre pipe bracket (1): 17420A bracket, 17420B cushion, 17420C clamp, on the inner face of the left rail just behind the joint
    h4 = Asm("anc_exh_hanger_4", "Exhaust pipe bracket, centre", G, parent=ex, out=(0, 0.3, 1),
             info={"Part": "17420A bracket, 17420B cushion, 17420C clamp", "Fixed To": "Left frame rail, inside"})
    x4 = flx + 0.210 if photo else flx + 0.060
    yi4 = -rail_yi(x4 - 0.022) + 0.0008                          # the rail's inner face runs outboard going back: clear of it at the front end
    zr0 = rail_z(x4 - 0.022)[0]
    yc = EY - PIPE_R - 0.0040                                    # outer edge of the clamp
    zb = max(0.405, zr0 + 0.006)
    lib.join("exh_hanger4_bracket", [
        bx("b", x4 - 0.022, x4 + 0.022, yi4, yi4 + 0.004, zb - 0.002, 0.452, mat=BS, bevel=0.001),
        bx("b", x4 - 0.014, x4 + 0.014, yi4 + 0.003, yc - 0.020, zb - 0.002, zb + 0.002, mat=BS, bevel=0.001),
        bx("b", x4 - 0.014, x4 + 0.014, yc - 0.024, yc - 0.020, zb - 0.002, 0.455, mat=BS, bevel=0.001)], asm=h4)
    bx("exh_hanger4_cushion", x4 - 0.013, x4 + 0.013, yc - 0.020, yc - 0.006, 0.412, 0.448, mat="rubber", asm=h4, bevel=0.002)
    lib.join("exh_hanger4_clamp", [
        lib.ring("c", (x4 - 0.008, EY, ZE), (x4 + 0.008, EY, ZE), PIPE_R + 0.004, PIPE_R + 0.0002, seg=32, mat=BS),
        bx("c", x4 - 0.008, x4 + 0.008, yc - 0.006, EY - PIPE_R, 0.420, 0.440, mat=BS, bevel=0.0008)], asm=h4)
    hexes("exh_hanger4_bolts", [((x4 + s_ * 0.013, yi4 + 0.004, 0.438), (0, 1, 0), 0.0068, 0.005) for s_ in (-1, 1)]
          + [((x4, yc - 0.024, 0.430), (0, -1, 0), 0.0058, 0.0045)], h4)


# --------------------------------------------------------------------------
# battery
# --------------------------------------------------------------------------
def _battery():
    bxc, byc, bzc = 0.130, 0.4225, 0.900
    x0, x1 = bxc - 0.130, bxc + 0.130
    y0, y1 = byc - 0.0825, byc + 0.0825
    z0 = bzc - 0.100
    zl = z0 + 0.185                                # top of the lid
    bt = Asm("anc_battery", "Battery", G, out=(0, 0, 1), info={
        "Voltage": "12 V",
        "Earth": "Negative",
        "Location": "Right of the engine",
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
         bx("t", x0 + 0.020, x1 - 0.020, yb + 0.012, yw, z0 - 0.003, z0, mat=BS, bevel=0.0006),
         bx("t", x0 + 0.020, bxc - 0.012, yb, yb + 0.0125, z0 - 0.003, z0, mat=BS, bevel=0.0006),
         bx("t", bxc + 0.012, x1 - 0.020, yb, yb + 0.0125, z0 - 0.003, z0, mat=BS, bevel=0.0006),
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
             info={"Fixing": "Strap and two hooked rods"})
    xs_ = bxc
    ys_ = (y0 - 0.0125, y1 + 0.0125)
    f = [bx("f", xs_ - 0.011, xs_ + 0.011, ys_[0] - 0.009, ys_[1] + 0.009, zl + 0.0075, zl + 0.0105, mat=BS, bevel=0.0008),
         bx("f", xs_ - 0.011, xs_ - 0.0085, ys_[0] - 0.009, ys_[1] + 0.009, zl + 0.0003, zl + 0.0080, mat=BS, bevel=0.0006),
         bx("f", xs_ + 0.0085, xs_ + 0.011, ys_[0] - 0.009, ys_[1] + 0.009, zl + 0.0003, zl + 0.0080, mat=BS, bevel=0.0006)]
    lib.join("battery_clamp_frame", f, asm=cl)
    hx = []
    for k, y in enumerate(ys_):
        sg = 1 if k == 0 else -1
        lib.tube(f"battery_jbolt_{k + 1}", [(xs_, y, zl + 0.030), (xs_, y, z0 - 0.0125), (xs_, y + sg * 0.014, z0 - 0.0125), (xs_, y + sg * 0.014, z0 - 0.006)],
                 0.003, seg=10, fillet=0.006, mat="zinc", asm=cl)
        hx += [((xs_, y, zl + 0.0105), (0, 0, 1), 0.0095, 0.0012), ((xs_, y, zl + 0.0117), (0, 0, 1), 0.0062, 0.006)]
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
    # down behind the battery, across over the bell housing, then down to the solenoid on the left
    c = Vector(P_STARTER_TERM) + Vector((0.004, 0, 0))       # centre of the ring terminal
    u = Vector((0.0, -0.94, 0.34)).normalized()
    cend = c + u * 0.034
    xc, zc2 = 0.6060, 0.8880
    XBLK = ENG.XR + S.POWER_DX
    pipe("battery_cable_pos", [(tx + 0.028, tyy, zc), (bxc + 0.165, tyy, zc), (bxc + 0.185, 0.330, 0.930), (0.500, 0.250, 0.914), (xc, 0.160, zc2),
                               (xc, -0.200, zc2), (0.560, -0.283, 0.815), (0.520, -0.284, 0.690), (c.x, -0.284, 0.672), tuple(cend)],
         0.007, wall=0, seg=12, fillet=0.020, mat="anc_red", asm=ca)
    lib.join("battery_lug_starter", [
        lib.ring("l", c - Vector((0.001, 0, 0)), c + Vector((0.001, 0, 0)), 0.0085, 0.0039,
                 seg=20, mat="copper"),
        lib.cyl("l", c + u * 0.0095, c + u * 0.038, 0.0078, seg=16, mat="copper"),
    ], asm=ca)
    saddles("battery_cable_clips", [((xc, y, zc2), (0, 1, 0), 0.007, (XBLK - xc, 0, 0)) for y in (-0.005, -0.105)], ca, w=0.012)   # on the rear face of the block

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
    ye = 0.3225
    zt_ = rail_z(tx)[1] + 0.0015                    # top of the rail here (the loft rounds the hump by ~1.5 mm)
    pipe("battery_cable_neg", [(tx, tyy - 0.028, zc), (tx, ye, zc), (tx, ye, zt_ + 0.012)],
         0.007, wall=0, seg=12, fillet=0.018, mat="rubber_hose", asm=ce)
    lib.join("battery_earth_lug", [
        lib.cyl("e", (tx, ye, zt_ + 0.003), (tx, ye, zt_ + 0.028), 0.0085, seg=14, mat="copper"),
        bx("e", tx - 0.009, tx + 0.009, ye - 0.008, ye + 0.028, zt_ + 0.0003, zt_ + 0.003,
           mat="copper", bevel=0.0006),
    ], asm=ce)
    hexes("battery_earth_bolt", [((tx, ye + 0.018, zt_ + 0.003), (0, 0, 1), 0.0065, 0.005)], ce)


# --------------------------------------------------------------------------
# brake booster + master cylinder, clutch master cylinder
# --------------------------------------------------------------------------
MC_PORTS = (0.448, 0.508)             # X of the two outlet unions under the master cylinder
TEE = (0.675, -0.518, 0.908)          # front-circuit T-piece on the firewall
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
            info={"Type": "Single diaphragm, vacuum", "Finish": "Cadmium plated"})
    prof = [(0.030, 0.0), (0.035, 0.001), (0.035, 0.020), (0.060, 0.022), (R - 0.008, 0.030),
            (R - 0.0015, 0.045), (R - 0.0005, 0.060), (R + 0.0025, 0.061), (R + 0.0025, 0.069),
            (R - 0.0005, 0.070), (R - 0.0015, 0.085), (R - 0.008, 0.103), (0.060, 0.115),
            (0.036, 0.120), (0.030, 0.121), (0.030, 0.126), (0.0, 0.126)]
    xb0 = XF - 0.0015
    lib.lathe("servo_body", prof, origin=(xb0, by, bz), axis=(-1, 0, 0), seg=72, mat="anc_cad", asm=s,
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
    q = VAC_PORT
    hose("hose_servo_vacuum", [(xv - 0.026, vy, vz), (0.455, vy, vz), (0.375, -0.398, 1.010), (0.262, -0.388, 0.925),
                               (q.x, -0.372, q.z - 0.008), (q.x, q.y + 0.012, q.z)],
         0.0082, a, fillet=0.030, wall=0.0032, seg=14, off=0.008)
    # ---- tandem master cylinder -----------------------------------------------------------------
    m = Asm("anc_master_cylinder", "Brake master cylinder", G, parent=sv, out=(-1, 0, 0),
            info={"Type": "Tandem", "Reservoirs": "Two, the front one larger"})
    xm = xfr - 0.135                                # front end of the cylinder
    mc = [lib.cyl("m", (xfr, by, bz), (xm, by, bz), 0.021, edge=0.003, mat="cast_iron"),
          plate("m", ellipse(0.042, 0.027, 32, power=2.4), (xfr - 0.010, by, bz), (1, 0, 0),
                0.010, mat="cast_iron"),
          lib.cyl("m", (xm, by, bz), (xm - 0.007, by, bz), 0.012, seg=6, mat="zinc",
                  smooth=None)]
    for x in MC_PORTS:
        mc.append(lib.cyl("m", (x, by, bz + 0.012), (x, by, bz + 0.031), 0.014, seg=20,
                          mat="cast_iron"))
        mc.append(lib.cyl("m", (x, by - 0.010, bz), (x, by - 0.030, bz), 0.0125, seg=20, mat="cast_iron"))   # outlet bosses, outboard
        mc.append(lib.cyl("m", (x, by - 0.030, bz), (x, by - 0.038, bz), 0.0115, seg=6, mat="zinc", smooth=None))
    lib.join("master_cylinder_body", mc, asm=m)
    hexes("master_cylinder_nuts", [((xfr - 0.010, by, bz + sz * 0.033), (-1, 0, 0), 0.0065, 0.006)
                                   for sz in (-1, 1)], m)
    for k, x in enumerate(MC_PORTS):
        r = Asm(f"anc_brake_reservoir_{k + 1}", "Brake fluid reservoir, "
                + ("front circuit" if k == 0 else "rear circuit"), G, parent=sv, out=(0, 0, 1))
        q, hh = ((0.0340, 0.074), (0.0240, 0.060))[k]        # radius, height
        xr0 = x - (0.012 if k == 0 else 0.0)
        lib.lathe(f"brake_reservoir_{k + 1}", [(0.0, 0.0), (0.012, 0.0), (0.013, 0.006), (q - 0.003, 0.010),
                                               (q, 0.014), (q, hh * 0.55), (q + 0.0012, hh * 0.55 + 0.001), (q + 0.0012, hh * 0.55 + 0.003),
                                               (q, hh * 0.55 + 0.004), (q, hh - 0.006), (q - 0.004, hh), (0.0, hh)],
                  origin=(xr0, by, bz + 0.029), axis=(0, 0, 1), seg=44, mat="anc_tank", asm=r)
        zc_ = bz + 0.029 + hh
        lib.join(f"brake_reservoir_cap_{k + 1}", [
            lib.prism("c", star(q + 0.0035, q + 0.0022, 26, xr0, by), "XY", zc_ - 0.002, zc_ + 0.007,
                      mat="plastic_black", bevel=0.001),
            lib.lathe("c", [(0.0, 0.0), (q * 0.75, 0.0), (q * 0.60, 0.004), (0.0075, 0.005), (0.0075, 0.010), (0.0, 0.010)],
                      origin=(xr0, by, zc_ + 0.007), axis=(0, 0, 1), seg=28, mat="plastic_black"),
        ], asm=r)

    # ---- clutch master cylinder ---------------------------------------------------------------
    cx, cy, cz = P_CLUTCH_MASTER
    cm = Asm("anc_clutch_master", "Clutch master cylinder", G, out=(-1, 0, 0.3), info={
        "Operation": "Hydraulic",
        "Location": "Left of the brake booster",
        "Line": "Steel pipe across the firewall, hose to the slave cylinder",
    })
    xr_ = cx - 0.018                                # reservoir axis
    lib.join("clutch_master_body", [
        lib.cyl("b", (XF - 0.008, cy, cz), (XF - 0.094, cy, cz), 0.0165, edge=0.003,
                mat="cast_iron"),
        plate("b", ellipse(0.036, 0.021, 32, power=2.4), (XF - 0.0085, cy, cz), (1, 0, 0), 0.008,
              mat="cast_iron"),
        lib.cone("b", (xr_, cy, cz + 0.010), (xr_, cy, cz + 0.028), 0.011, 0.019, seg=24,
                 mat="cast_iron"),
        lib.cyl("b", (XF - 0.094, cy, cz), (XF - 0.101, cy, cz), 0.0090, seg=16,
                mat="cast_iron"),
    ], asm=cm)
    lib.lathe("clutch_reservoir", [(0.0, 0.0), (0.019, 0.0), (0.025, 0.005), (0.026, 0.008), (0.026, 0.052),
                                   (0.023, 0.056), (0.0, 0.056)],
              origin=(xr_, cy, cz + 0.027), axis=(0, 0, 1), seg=36, mat="anc_tank_blue", asm=cm)
    lib.prism("clutch_reservoir_cap", star(0.0295, 0.0283, 22, xr_, cy), "XY", cz + 0.080,
              cz + 0.091, mat="plastic_black", asm=cm, bevel=0.001)
    hexes("clutch_master_nuts", [((XF - 0.0085, cy, cz + s * 0.028), (-1, 0, 0), 0.0062, 0.006)
                                 for s in (-1, 1)], cm)
    # steel pipe: down the firewall, across it above the gearbox arch to a bracket on the right;
    # from there a flexible hose drops onto the slave cylinder (right of the bell housing)
    xp = XF - 0.0065                                # the run on the firewall
    xd = XF - 0.018                                 # the drop: clear of the brake pipe it crosses
    yv, zx = cy, 0.974                              # where it drops, height of the crossing
    xh, yh, zb = 0.649, 0.163, 0.862                # bulkhead union on the hose bracket
    xd = XF - 0.112
    pipe("clutch_pipe", [(XF - 0.104, cy, cz), (xd, cy, cz), (xd, cy, zx), (xp, cy + 0.004, zx), (xp, cy + 0.034, zx),
                         (xp, yh, zx), (xh, yh, zx), (xh, yh, zb + 0.004)],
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
    hexes("clutch_unions", [((XF - 0.101, cy, cz), (-1, 0, 0), 0.0055, 0.007),
                            ((xh, yh, zb + 0.0015), (0, 0, 1), 0.006, 0.008),
                            ((xh, yh, zb - 0.0015), (0, 0, -1), 0.006, 0.008),
                            (tuple(ps), (0, 0, 1), 0.006, 0.010)], cm)
    saddles("clutch_pipe_clips", [((xp, y, zx), (0, 1, 0), 0.0028, (XF - xp, 0, 0)) for y in (-0.220, -0.080, 0.085)],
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
    yp = by - 0.038                                 # face of the outlet plugs on the outboard side of the cylinder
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
    un((x1, yp, bz), (0, 1, 0), 0.010)
    un((tx - 0.0075, ty, tz), (1, 0, 0))
    steel("brake_pipe_front_feed", [(x1, yp - 0.006, bz), (x1, ty, bz), (x1, ty, tz),
                                    (tx - 0.013, ty, tz)], fr)
    yb_ = YO + 0.0055                               # run on the outer face of a rail, 30 mm under its top
    zp = lambda x: rzt(x) - 0.030
    xk, yk = 0.300, 0.390                           # hose brackets on the rails
    zr = zp(xk)

    def to_bracket(s):
        return [(0.630, 0.392, 0.640) if s > 0 else (0.600, -0.440, 0.580), (0.540, s * yb_, zp(0.540)), (0.360, s * yb_, zp(0.360)), (0.335, s * yk, zr),
                (xk + 0.0065, s * yk, zr)]

    un((tx, ty, tz - 0.012), (0, 0, 1))
    steel("brake_pipe_front_left", [(tx, ty, tz - 0.017), (tx, ty, 0.700)] + to_bracket(-1), fr)
    yd = 0.345                                      # right-hand drop on the firewall
    un((tx, ty + 0.012, tz), (0, -1, 0))
    steel("brake_pipe_front_right", [(tx, ty + 0.017, tz), (tx, -0.445, tz), (tx, -0.425, Z_CROSS), (tx, yd, Z_CROSS), (tx, yd, 0.700)]
          + to_bracket(1), fr)

    # ---- rear circuit: down the firewall, over the left rail, back along its inner face,
    #      across the rear face of cross-member No. 3 to the hose bracket ---------------------
    x2 = MC_PORTS[1]
    yr_ = lambda x: -(rail_yi(x) - 0.008)
    zi_ = lambda x: rzt(x) - 0.006                  # along the inner face of the left rail, just under its top
    xq, zq, yq = 2.170, 0.655, -0.272              # bracket of the axle hose, on the rail over the axle
    yr = yr_(xq)
    un((x2, yp, bz), (0, 1, 0), 0.010)
    re = Asm("anc_brake_pipe_rear", "Brake pipe, rear circuit", G, parent=bp, out=(0, 0.3, -1))
    steel("brake_pipe_rear", [(x2, yp - 0.006, bz), (x2, yp - 0.008, bz, 0.004), (x2, yp - 0.008, 0.897), (x2 + 0.030, Y_REAR_DROP, 0.897),
                              (tx, Y_REAR_DROP, 0.897), (tx, Y_REAR_DROP, 0.700),
                              (0.588, -0.400, rzt(0.588) + 0.0110, 0.020), (0.588, yr_(0.588), rzt(0.588) + 0.0095, 0.008),
                              (0.588, yr_(0.588), zi_(0.588), 0.008)] + [(x, yr_(x), zi_(x), 0.04) for x in (0.700, 0.900, 1.300, 1.600, 1.700, 1.800, 1.900, 2.000)]
          + [(xq - 0.040, yr_(xq - 0.040), zi_(xq - 0.040), 0.010), (xq - 0.0065, yr + 0.0005, zq)], re)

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
    ya = -rail_yi(xq) + 0.0003
    lib.join("brake_hose_bracket_rear", [
        lib.prism("b", lib.rect2d(ya, yr + 0.014, zq - 0.013, zq + 0.013), "YZ", xq, xq + 0.003,
                  holes=[lib.circle2d(yr, zq, 0.004, 10)], mat=BS, bevel=0.0005),
        bx("b", xq, xq + 0.030, ya, ya + 0.0025, zq - 0.013, zq + 0.013, mat=BS, bevel=0.0005),
        hexhead("b", (xq + 0.018, ya + 0.0025, zq), (0, 1, 0), 0.0058, 0.0045)], asm=hs)
    un((xq, yr, zq), (1, 0, 0))
    un((xq + 0.003, yr, zq), (-1, 0, 0))
    pt = Vector(P_REAR_TEE)
    line("brake_hose_rear", [(xq + 0.009, yr, zq), (xq + 0.032, yr + 0.004, zq + 0.002), (xq + 0.070, -0.215, 0.640), (2.262, -0.110, 0.590),
                             (pt.x, pt.y, 0.530), tuple(pt)], 0.005, hs, fillet=0.030, seg=10)
    un(pt, (0, 0, -1), 0.010)
    hexes("brake_pipe_unions", hx, bp)

    # ---- clips -----------------------------------------------------------------------------------
    cl = [((x, yr_(x), zi_(x)), (1, 0, 0), R, (0, -0.006, 0)) for x in (0.760, 1.160, 1.400, 2.080)]
    cl = [(c, a, r, (0, -0.008, 0)) for c, a, r, _ in cl]
    for s in (-1, 1):
        cl.append(((0.420, s * yb_, zp(0.420)), (1, 0, 0), R, (0, -s * 0.0055, 0)))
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
    yf_ = lambda x: rail_yi(x) - 0.012              # run on the inner face of the right rail, low: over the cheeks of the spring hanger
    zf_ = lambda x: rzb(x) + 0.066
    zr__ = lambda x: rzb(x) + 0.050                 # the return pipe under the feed
    yf, zf = yf_(1.0), zf_(1.0)
    xu = 0.245                                      # where the pipe turns up
    xc, yc, zc = 0.291, 0.533, 0.690               # filter: axis position, bottom nipple
    yw = YW - 0.002
    pt = S.P_FUEL_TANK_OUT
    zr_, xr_ = zr__(1.0), 0.135                     # return pipe under the feed, clipped in pairs
    XS = (0.330, 0.450, 0.560, 0.640, 0.720, 0.850)
    pp = P_FUEL_PUMP_IN
    pipe("fuel_pipe", [(1.000, yf, zf)] + [(x, yf_(x), zf_(x)) for x in reversed(XS)] + [(xu, yf_(xu), zf_(xu)), (xu, yf_(xu), 0.633)], R, wall=0.001,
         seg=10, fillet=0.020, mat="steel", asm=fl)
    saddles("fuel_pipe_clips", [((x, yf_(x), zf_(x)), (1, 0, 0), R, (0, 0.012, 0)) for x in (0.330, 0.700, 0.860, 0.960)]
            + [((x, yf_(x), zr__(x)), (1, 0, 0), R, (0, 0.012, 0)) for x in (0.330, 0.700, 0.860, 0.960)], fl, w=0.012)
    a = Asm("anc_fuel_hose_tank", "Fuel hose, tank outlet", G, parent=fl, out=(0, 0, -1))
    hose("fuel_hose_tank", [(0.980, yf_(0.980), zf_(0.980)), (pt[0], yf_(pt[0]), zf_(pt[0])), (pt[0], pt[1], 0.500),
                            (pt[0], pt[1], pt[2] + 0.010)], RH, a, fillet=0.028, wall=0.0029, clip=(1, 0), seg=12,
         off=0.008, clip_face=((0, -1, 0), None))
    # return: steel pipe along the rail, hoses at both ends (77277, 77277A); both hoses go up through one oval grommet
    pipe("fuel_return_pipe", [(0.972, yf_(0.972), zr__(0.972))] + [(x, yf_(x), zr__(x)) for x in reversed(XS)] + [(xr_, yf_(xr_), zr__(xr_))], R, wall=0.001,
         seg=10, fillet=0.020, mat="steel", asm=fl)
    a = Asm("anc_fuel_hose_return", "Fuel return hoses", G, parent=fl, out=(0, 0, -1), info={"Carries": "Surplus petrol back to the tank"})
    tr_ = P_FUEL_TANK_RET
    hose("fuel_hose_return_tank", [(0.952, yf_(0.952), zr__(0.952)), (1.050, yf_(1.050), zr__(1.050)), (tr_[0] - 0.004, 0.278, 0.460), (tr_[0], tr_[1], 0.505),
                                   (tr_[0], tr_[1], tr_[2] + 0.010)], RH, a,
         fillet=0.016, wall=0.0029, clip=(1, 0), seg=12, off=0.008, clip_face=((0, -1, 0), None))
    fr = Vector(P_FUEL_RET)
    hose("fuel_hose_return_engine", [(xr_ + 0.020, yf_(xr_ + 0.020), zr__(xr_ + 0.020)), (xr_ - 0.045, yf_(xr_ - 0.045), zr__(xr_ - 0.045) + 0.010), (0.045, 0.262, 0.598), (fr.x, 0.232, fr.z), (fr.x, fr.y - 0.012, fr.z)], RH, a,
         fillet=0.028, wall=0.0029, seg=12, off=0.006, clip_face=((0, -1, 0), (0, 0, 1)))
    xg, yg, zg = (pt[0] + tr_[0]) / 2, pt[1], S.Z_TANK_PAN          # through the platform under the tank, inside the seat box (body.py)
    ho = [lib.circle2d(xx, yg - 0.0003, RH + 0.0003, 20) for xx in (pt[0], tr_[0])]
    lib.join("fuel_floor_grommet", [
        lib.prism("g", hull2d([(tr_[0], yg, 0.0190), (pt[0], yg, 0.0190)], 32), "XY", zg + 0.0004, zg + 0.0050, holes=ho, mat="rubber", bevel=0.001),
        lib.prism("g", hull2d([(tr_[0], yg, 0.0143), (pt[0], yg, 0.0143)], 32), "XY", zg - 0.0056, zg + 0.0006, holes=ho, mat="rubber", bevel=0.0),
        lib.prism("g", hull2d([(tr_[0], yg, 0.0190), (pt[0], yg, 0.0190)], 32), "XY", zg - 0.0100, zg - 0.0054, holes=ho, mat="rubber", bevel=0.001)], asm=a)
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
    hose("fuel_hose_filter_in", [(xu, yf_(xu), 0.612), (xu, yf_(xu), 0.662), (xu + 0.008, 0.425, 0.664),
                                 (xc, yc, 0.660, 0.020), (xc, yc, zc + 0.010)], RH, a, fillet=0.030,
         wall=0.0029, seg=12, off=0.007, clip_face=((0, -1, 0), (0, -1, 0)))
    # from the top of the filter over and down to the pump on the block
    hose("fuel_hose_pump", [(xc, yc, zc + 0.068), (xc, yc, 0.803, 0.016), (0.283, 0.478, 0.790, 0.020), (0.232, 0.395, 0.720),
                            (0.205, 0.290, 0.668), (0.125, 0.235, 0.634), (pp[0], 0.210, pp[2], 0.030),
                            (pp[0], pp[1] - 0.006, pp[2])],
         RH, a, fillet=0.030, wall=0.0029, seg=12, off=0.0045,
         clip_face=((0, -1, 0), (0, 0, 1)))


# --------------------------------------------------------------------------
# ignition coil, voltage regulator, horn, washer bottle, wiper motor
# --------------------------------------------------------------------------
def _coil():
    x0, cy, cz = 0.028, 0.548, 0.936
    co = Asm("anc_coil", "Ignition coil", G, out=(0, -0.5, 1), info={
        "System": "12 V coil ignition",
        "Location": "On the right wing ledge",
    })
    lib.lathe("coil_body", [(0.0, 0.0), (0.024, 0.0), (0.027, 0.003), (0.027, 0.104),
                            (0.0255, 0.106), (0.0, 0.106)], origin=(x0, cy, cz), axis=(1, 0, 0),
              seg=40, mat="steel_brushed", asm=co)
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
        bx("b", x0 + 0.040, x0 + 0.060, cy + 0.001, cy + 0.004, 0.8985, cz - 0.0265, mat="zinc", bevel=0.0008),
        bx("b", x0 + 0.030, x0 + 0.070, cy + 0.001, cy + 0.027, 0.8953, 0.8985, mat="zinc", bevel=0.0006),
    ], asm=co)
    hexes("coil_bracket_bolts", [((x0 + d, cy + 0.017, 0.8985), (0, 0, 1), 0.0050, 0.004) for d in (0.036, 0.064)], co)
    lib.join("coil_resistor", [
        bx("r", x0 + 0.018, x0 + 0.084, cy - 0.010, cy + 0.004, cz + 0.0320, cz + 0.0440, mat="plastic_white", bevel=0.002),
        bx("r", x0 + 0.044, x0 + 0.056, cy - 0.0115, cy + 0.0055, cz + 0.0285, cz + 0.0452, mat="zinc", bevel=0.0004),
        bx("r", x0 + 0.010, x0 + 0.019, cy - 0.006, cy, cz + 0.0375, cz + 0.0388, mat="brass", bevel=0.0),
        bx("r", x0 + 0.083, x0 + 0.092, cy - 0.006, cy, cz + 0.0375, cz + 0.0388, mat="brass", bevel=0.0)], asm=co)
    lib.tube("coil_resistor_lead", [(x0 + 0.089, cy - 0.003, cz + 0.0389), (x0 + 0.104, cy - 0.003, cz + 0.044), (x0 + 0.134, cy, cz + 0.036), (x0 + 0.1285, cy, cz + 0.0185)],
             0.0017, seg=8, fillet=0.008, mat="rubber_hose", asm=co)
    # HT lead to the centre tower of the distributor cap (engine.py): out of the coil's nose,
    # in an arch over to the engine, the last 2 cm straight down the tower's axis into its
    # socket. Plug lead no. 1 crosses that axis 43 mm above the tower, so the lead cannot stay
    # on the axis any longer: above the boot it leans inboard and rearward, climbs past lead 1
    # and arches back out over it (measured: 12 mm of air to the nearest plug lead).
    pt = Vector(P_COIL_TOWER)
    du = Vector(D_COIL_TOWER).normalized()
    pk = pt + du * 0.026
    pipe("coil_ht_lead", [(x0 + 0.130, cy, cz), (x0 + 0.185, cy, cz, 0.025),
                          (0.290, 0.480, 1.040, 0.040), (0.343, 0.262, 1.020, 0.040),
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
    x0, x1, z0, z1 = 0.330, 0.420, 0.792, 0.882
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
    h = Asm("anc_horn", "Horns", G, out=(-0.5, 0.5, 0.5), info={
        "Type": "Electric, spiral trumpet",
        "Quantity": "2: high and low note",
        "Location": "Right of the radiator",
    })
    hx_, hy = -0.289, 0.428
    br, bo = [], []
    for k, (hz, sc) in enumerate(((0.7850, 1.0), (0.7030, 0.92))):
        # spiral trumpet: the duct winds once round the diaphragm housing and opens forward and down
        R0, n = 0.0300 * sc, 40
        pts, rs = [], []
        for i in range(n + 1):
            t = i / n
            a = math.radians(95 + 300 * t)
            q = R0 + 0.004 * t
            pts.append((hx_ - 0.012 - 0.004 * t, hy + q * math.cos(a), hz + q * math.sin(a)))
            rs.append((0.0065 + 0.0085 * t) * sc)
        m = Vector(pts[-1])
        for i, (dx, dy, dz, r_) in enumerate(((-0.010, 0.006, 0.010, 0.0165), (-0.024, 0.008, 0.014, 0.0200), (-0.036, 0.008, 0.014, 0.0260), (-0.040, 0.008, 0.014, 0.0285))):
            pts.append((m.x + dx * sc, m.y + dy * sc, m.z + dz * sc))
            rs.append(r_ * sc)
        tag = ("high", "low")[k]
        tr_ = lib.tube("h", pts, rs, seg=28, mat="plastic_black")
        d = (Vector(pts[-1]) - Vector(pts[-3])).normalized()
        e = Vector(pts[-1])
        lib.boolean_cut(tr_, [lib.cone("cut", e - d * 0.030 * sc, e + d * 0.001, 0.010 * sc, 0.0268 * sc, seg=36)])
        lib.join(f"horn_trumpet_{tag}", [tr_], asm=h)
        lib.lathe(f"horn_body_{tag}", [(0.0, -0.016), (0.016, -0.016), (0.024, -0.012), (0.0285, -0.003), (0.0310, -0.002), (0.0310, 0.002), (0.0285, 0.003), (0.0270, 0.013),
                                      (0.0150, 0.016), (0.0130, 0.020), (0.0, 0.020)], origin=(hx_ + 0.004, hy, hz), axis=(1, 0, 0), seg=44, mat="zinc", asm=h)
        x1 = hx_ + 0.0242
        hexes(f"horn_nut_{tag}", [((x1 + 0.0022, hy, hz), (1, 0, 0), 0.0070, 0.005)], h)
        lib.join(f"horn_terminals_{tag}", [bx("t", x1 - 0.004, x1 + 0.010, hy - 0.024 + s, hy - 0.018 + s, hz + 0.0095, hz + 0.0103, mat="brass", bevel=0.0) for s in (0.0, 0.0105)]
                 + [bx("t", x1 - 0.0075, x1 - 0.002, hy - 0.027, hy - 0.004, hz + 0.0060, hz + 0.0140, mat="plastic_black", bevel=0.0008)], asm=h)
        # strap bracket to the body side
        yw_ = wall(x1)
        br += [bx("b", x1 + 0.0002, x1 + 0.0020, hy - 0.010, yw_ - 0.003, hz - 0.0095, hz + 0.0050, mat=BS, bevel=0.0005),
               wall_tab("b", x1 + 0.0002, x1 + 0.034, hz - 0.0095, hz + 0.0050)]
        bo.append(((x1 + 0.020, wall(x1 + 0.020) - 0.0025, hz - 0.002), (0, -1, 0), 0.0055, 0.004))
    lib.join("horn_bracket", br, asm=h)
    hexes("horn_bracket_bolts", bo, h)


def _washer():
    """White tank behind the coolant recovery tank, at the right front."""
    x0, x1, y0, y1, z0, z1 = -0.158, -0.030, 0.428, 0.528, 0.832, 0.992
    w = Asm("anc_washer_bottle", "Windscreen washer tank", G, out=(0, -0.5, 1), info={
        "Pump": "Electric, on the tank",
        "Location": "Right front of the engine bay",
    })
    xn, yn = x0 + 0.044, (y0 + y1) / 2
    lib.join("washer_bottle", [
        bx("w", x0, x1, y0, y1, z0, z1, mat="anc_tank", bevel=0.014, bevel_seg=4),
        bx("w", x0 - 0.0012, x1 + 0.0012, y0 - 0.0012, y1 + 0.0012, z0 + 0.108, z0 + 0.111, mat="anc_tank", bevel=0.0010),
        lib.cyl("w", (xn, yn, z1 - 0.002), (xn, yn, z1 + 0.012), 0.024, seg=32,
                mat="anc_tank"),
    ], asm=w)
    lib.prism("washer_bottle_cap", star(0.0285, 0.0270, 22, xn, yn), "XY", z1 + 0.008, z1 + 0.022,
              mat="plastic_black", asm=w, bevel=0.001)
    xp = x1 - 0.028
    lib.join("washer_pump", [
        lib.cyl("p", (xp, yn, z1 - 0.002), (xp, yn, z1 + 0.034), 0.0155, edge=0.002, seg=24,
                mat="plastic_black"),
        lib.cyl("p", (xp, yn - 0.013, z1 + 0.008), (xp, yn - 0.030, z1 + 0.008), 0.003, seg=10,
                mat="plastic_black"),
        bx("p", xp + 0.012, xp + 0.022, yn - 0.006, yn + 0.006, z1 + 0.018, z1 + 0.030,
           mat="plastic_black", bevel=0.001),
    ], asm=w)
    xm = (x0 + x1) / 2
    yw_ = wall(x0 + 0.030)
    lib.join("washer_bottle_bracket", [
        lib.prism("b", lib.rect2d(x0 - 0.0022, x1 + 0.0022, y0 - 0.0022, y1 + 0.0022, r=0.015),
                  "XY", z0 + 0.052, z0 + 0.068,
                  holes=[lib.rect2d(x0 - 0.0003, x1 + 0.0003, y0 - 0.0003, y1 + 0.0003, r=0.014)],
                  mat=BS, bevel=0.0),
        bx("b", xm - 0.016, xm + 0.016, y1 + 0.0015, wall(xm - 0.016) - 0.0015, z0 + 0.052, z0 + 0.068, mat=BS),
        wall_tab("b", xm - 0.024, xm + 0.024, z0 + 0.062, z0 + 0.110),
        bx("b", x0 + 0.030, x1 - 0.030, y0 + 0.010, yw_ - 0.002, z0 - 0.0030, z0 - 0.0005, mat=BS),
        wall_tab("b", x0 + 0.030, x1 - 0.030, z0 - 0.030, z0 - 0.0005),
    ], asm=w)
    hexes("washer_bracket_bolts", [((xm, wall(xm) - 0.0025, z), (0, -1, 0), 0.0055, 0.004)
                                   for z in (z0 + 0.094, z0 - 0.018)], w)

def _wiper_motor():
    """Motor with its gearbox on the windscreen frame, under the cover on the passenger side (catalogue 8501:
    motor 85110, plate and four screws; cover 85291 is body.py's). Leans back with the frame."""
    X_SCR, Z0, RK = 0.875, S.Z_COWL, 0.208                 # front face of the frame at its foot, rake (body.py)
    wm = Asm("anc_wiper_motor", "Wiper motor", G, out=(-1, 0, 0.5), info={
        "Type": "Electric, worm-gear drive",
        "Location": "On the windscreen frame, under its own cover",
    })
    z0 = Z0 + 0.048
    xp = X_SCR - 0.0062

    def lean(o):
        for v in o.data.vertices:
            v.co.x += (v.co.z - Z0) * RK
        return o
    yc = 0.385
    lean(lib.prism("wiper_motor_plate", lib.rect2d(yc - 0.040, yc + 0.040, z0 - 0.034, z0 + 0.034, 0.006), "YZ", xp - 0.0025, xp, mat="zinc", asm=wm, bevel=0.0005))
    lean(lib.join("wiper_motor_gearbox", [
        lib.cyl("g", (xp - 0.0025, yc - 0.004, z0), (xp - 0.0260, yc - 0.004, z0), 0.0290, edge=0.003, seg=44, mat="alu_cast"),
        bx("g", xp - 0.0420, xp - 0.0120, yc - 0.016, yc + 0.034, z0 - 0.018, z0 + 0.018, mat="alu_cast", bevel=0.004),
        lib.cyl("g", (xp - 0.0260, yc - 0.004, z0), (xp - 0.0290, yc - 0.004, z0), 0.0230, edge=0.001, seg=40, mat="zinc")], asm=wm))
    xm = xp - 0.0275
    lean(lib.lathe("wiper_motor_body", [(0.0, 0.0), (0.0215, 0.0), (0.0235, 0.002), (0.0235, 0.078), (0.0215, 0.083), (0.0090, 0.085), (0.0090, 0.089), (0.0, 0.089)],
                   origin=(xm, yc + 0.034, z0), axis=(0, 1, 0), seg=40, mat=BS, asm=wm))
    lean(lib.join("wiper_motor_plug", [bx("e", xm - 0.016, xm + 0.004, yc - 0.028, yc - 0.0165, z0 - 0.012, z0 + 0.006, mat="plastic_white", bevel=0.001)], asm=wm))
    lean(hexes("wiper_motor_bolts", [((xp - 0.0025, yc + a * 0.0335, z0 + b * 0.0275), (-1, 0, 0), 0.0045, 0.0035) for a in (-1, 1) for b in (-1, 1)], wm))


def _emission_lines():
    """Air injection and vacuum control parts on the left inner wing (catalogue MA1582E, MA2363E; US cars 1976-78)."""
    em = Asm("anc_emission", "Emission control valves and hoses", G, out=(-0.2, -0.8, 0.8), info={
        "Fitted": "Cars for the USA",
        "Air Pump Hoses": "Air cleaner to pump, pump to bypass valve, valve to exhaust ports"})
    yw = -YW + 0.0003
    # ---- air bypass valve on its gold bracket
    bv = Asm("anc_air_bypass_valve", "Air bypass valve", G, parent=em, out=(0, -0.3, 1), info={"Function": "Lets pump air out when the throttle snaps shut"})
    vx, vy, vz = 0.022, -0.508, 0.938
    lib.join("air_bypass_valve_body", [
        lib.lathe("v", [(0.0, -0.030), (0.0150, -0.030), (0.0170, -0.027), (0.0170, -0.010), (0.0275, -0.007), (0.0290, -0.004), (0.0290, 0.010), (0.0315, 0.0115),
                        (0.0315, 0.0150), (0.0290, 0.0165), (0.0270, 0.030), (0.0230, 0.0345), (0.0, 0.0355)], origin=(vx, vy, vz), axis=(0, 0, 1), seg=48, mat="alu_cast"),
        lib.box("v", vx - 0.0220, vx + 0.0220, vy - 0.0018, vy + 0.0018, vz + 0.033, vz + 0.0385, mat="alu_cast", bevel=0.0008),
        lib.box("v", vx - 0.0018, vx + 0.0018, vy - 0.0220, vy + 0.0220, vz + 0.033, vz + 0.0385, mat="alu_cast", bevel=0.0008),
        stub("v", (vx, vy, vz - 0.028), (vx, vy, vz - 0.052), 0.0082, wall=0.0018, mat="alu_cast"),
        stub("v", (vx - 0.014, vy, vz - 0.018), (vx - 0.042, vy, vz - 0.018), 0.0082, wall=0.0018, mat="alu_cast"),
        lib.cyl("v", (vx + 0.024, vy, vz + 0.022), (vx + 0.042, vy, vz + 0.022), 0.0021, seg=10, mat="brass")], asm=bv)
    lib.join("air_bypass_valve_bracket", [
        bx("b", vx - 0.020, vx + 0.020, yw, yw + 0.0025, 0.842, vz + 0.006, mat="anc_cad", bevel=0.0006),
        bx("b", vx + 0.006, vx + 0.020, yw + 0.0020, vy - 0.0278, vz + 0.0010, vz + 0.0060, mat="anc_cad", bevel=0.0006),
        bx("b", vx - 0.020, vx - 0.006, yw + 0.0020, vy - 0.0278, vz + 0.0010, vz + 0.0060, mat="anc_cad", bevel=0.0006),
        lib.ring("b", (vx, vy, vz + 0.0005), (vx, vy, vz + 0.0065), 0.0306, 0.0291, seg=48, mat="anc_cad")], asm=bv)
    hexes("air_bypass_valve_bolts", [((vx + s * 0.011, yw + 0.0025, 0.858), (0, 1, 0), 0.0058, 0.0045) for s in (-1, 1)], bv)

    R = 0.0112
    ah = Asm("anc_air_pump_hoses", "Air pump hoses", G, parent=em, out=(-0.4, -0.4, 1))
    pd = ENG.PUMP_D
    pi, po = _W(ENG.PUMP_IN), _W(ENG.PUMP_OUT)
    f = AC_FRONT
    hose("air_pump_hose_intake", [(f.x, f.y, f.z + 0.011), (f.x, f.y, f.z - 0.020), (f.x - 0.002, f.y, 0.962), tuple(pi + pd * 0.030), tuple(pi - pd * 0.012)],
         R, ah, fillet=0.030, wall=0.0030, seg=16, off=0.006)
    hose("air_pump_hose_outlet", [tuple(po - pd * 0.012), tuple(po + pd * 0.022), (po.x - 0.002, po.y - 0.030, 0.888), (-0.022, -0.420, 0.882), (vx, vy + 0.050, 0.852), (vx, vy, 0.848),
                                  (vx, vy, vz - 0.040)], R, ah, fillet=0.030, wall=0.0030, seg=16, off=0.006)
    c = CHECK_V_IN
    hose("air_pump_hose_check_valve", [(vx - 0.030, vy, vz - 0.018), (vx - 0.062, vy, vz - 0.018), (-0.092, -0.440, 0.905), (c.x - 0.002, -0.330, 0.884), (c.x, c.y - 0.006, 0.880),
                                       (c.x, c.y, c.z - 0.006), (c.x, c.y, c.z + 0.008)], R, ah, fillet=0.030, wall=0.0030, seg=16, off=0.006)

    # ---- vacuum surge tank and two vacuum switching valves
    vs = Asm("anc_vacuum_tank", "Vacuum tank and switching valves", G, parent=em, out=(0, -0.3, 1), info={"Holds": "Vacuum for the emission controls", "Valves": "2, electric"})
    tx0, tx1, ty, tz = 0.130, 0.252, -0.512, 0.852
    rt = 0.0360
    lib.join("vacuum_tank_body", [
        lib.lathe("t", [(0.0, 0.0), (0.020, 0.001), (rt - 0.006, 0.005), (rt, 0.014), (rt, tx1 - tx0 - 0.014), (rt - 0.006, tx1 - tx0 - 0.005), (0.020, tx1 - tx0 - 0.001),
                        (0.0, tx1 - tx0)], origin=(tx0, ty, tz), axis=(1, 0, 0), seg=48, mat="anc_cad"),
        lib.ring("t", ((tx0 + tx1) / 2 - 0.0015, ty, tz), ((tx0 + tx1) / 2 + 0.0015, ty, tz), rt + 0.0012, rt - 0.001, seg=48, mat="anc_cad"),
        lib.cyl("t", (tx0 + 0.024, ty, tz + rt - 0.002), (tx0 + 0.024, ty, tz + rt + 0.016), 0.0021, seg=10, mat="anc_cad"),
        lib.cyl("t", (tx0 + 0.044, ty, tz + rt - 0.002), (tx0 + 0.044, ty, tz + rt + 0.016), 0.0021, seg=10, mat="anc_cad")], asm=vs)
    lib.join("vacuum_tank_brackets", [o for x in (tx0 + 0.018, tx1 - 0.030) for o in (
        bx("b", x, x + 0.012, yw, yw + 0.0020, tz - 0.030, tz + 0.030, mat="anc_cad", bevel=0.0004),
        bx("b", x, x + 0.012, yw + 0.0015, ty - rt + 0.0008, tz - 0.006, tz + 0.006, mat="anc_cad", bevel=0.0004))], asm=vs)
    hexes("vacuum_tank_bolts", [((x + 0.006, yw + 0.0020, tz + 0.022), (0, 1, 0), 0.0048, 0.004) for x in (tx0 + 0.018, tx1 - 0.030)], vs)
    sx = (0.300, 0.342)
    zs = 0.862
    ys = -0.5300
    lib.join("vacuum_switching_valves", [o for x in sx for o in (
        bx("s", x - 0.015, x + 0.015, ys - 0.013, ys + 0.013, zs - 0.020, zs + 0.016, mat="plastic_black", bevel=0.002),
        lib.cyl("s", (x, ys, zs + 0.015), (x, ys, zs + 0.026), 0.0105, seg=24, edge=0.0015, mat="plastic_black"),
        lib.cyl("s", (x - 0.007, ys + 0.012, zs - 0.004), (x - 0.007, ys + 0.028, zs - 0.004), 0.0021, seg=10, mat="plastic_black"),
        lib.cyl("s", (x + 0.007, ys + 0.012, zs + 0.006), (x + 0.007, ys + 0.028, zs + 0.006), 0.0021, seg=10, mat="plastic_black"))], asm=vs)
    lib.join("vacuum_switching_valve_bracket", [bx("b", sx[0] - 0.018, sx[1] + 0.018, yw, yw + 0.0020, zs - 0.034, zs + 0.012, mat="anc_cad", bevel=0.0005),
                                                bx("b", sx[0] - 0.018, sx[1] + 0.018, yw + 0.0015, ys + 0.010, zs - 0.0222, zs - 0.0202, mat="anc_cad", bevel=0.0005)], asm=vs)
    hexes("vacuum_switching_valve_bolts", [((x, yw + 0.0020, zs - 0.0285), (0, 1, 0), 0.0045, 0.0035) for x in sx], vs)
    lib.join("vacuum_switching_valve_plugs", [bx("p", x - 0.007, x + 0.007, ys - 0.006, ys + 0.006, zs + 0.0262, zs + 0.0440, mat="eng_plug_green", bevel=0.001) for x in sx], asm=vs)
    gl = Vector(((sx[0] + sx[1]) / 2, -0.583, 0.8952))      # both leads go through one grommet in the wing ledge
    for k, x in enumerate(sx):
        s_ = 1 if k else -1
        lib.tube(f"vacuum_switching_valve_lead_{k + 1}", [(x, ys, zs + 0.042), (x, ys, zs + 0.060), (gl.x + s_ * 0.0022, gl.y, gl.z + 0.036), (gl.x + s_ * 0.0022, gl.y, gl.z + 0.002)],
                 0.0020, seg=8, fillet=0.012, mat="rubber_hose", asm=vs)
    lib.lathe("vacuum_switching_valve_grommet", [(0.0, 0.0), (0.0100, 0.0), (0.0100, 0.002), (0.0065, 0.0060), (0.0, 0.0060)], origin=gl, axis=(0, 0, 1), seg=24, mat="rubber", asm=vs)

    # ---- small vacuum hoses
    vh = Asm("anc_vacuum_hoses", "Vacuum hoses, wing to engine", G, parent=em, out=(0, -0.4, 1))
    r = 0.0032

    def vac(name, pts, f_=0.014):
        pipe(name, pts, r, wall=0, seg=10, fillet=f_, mat="rubber_hose", asm=vh)
    g = _W(ENG.GF_PORT)
    tp = _W(ENG.TP_PORT)
    e = g + Vector((0, 0, 0.0100))                          # T-piece on the manifold's filter
    lib.join("vacuum_tee_manifold", [lib.cyl("t", g - Vector((0, 0, 0.008)), e, 0.0046, seg=14, mat="plastic_black"),
                                     lib.cyl("t", e + Vector((0, -0.011, 0)), e + Vector((0, 0.011, 0)), 0.0038, seg=14, mat="plastic_black"),
                                     lib.cyl("t", e - Vector((0, 0, 0.0005)), e + Vector((0, 0, 0.0038)), 0.0046, seg=14, mat="plastic_black")], asm=vh)
    vac("vacuum_hose_tank", [(e.x, e.y - 0.006, e.z), (e.x - 0.004, -0.300, e.z + 0.002), (0.104, -0.400, 0.985), (tx0 + 0.024, ty + 0.004, 0.945), (tx0 + 0.024, ty, 0.925),
                             (tx0 + 0.024, ty, tz + rt + 0.003)], 0.020)
    fm, up = FLAP_M, Vector((0, 0, 0.0155))                # under the drum of the air cleaner, up beside its snorkel to the flap motor
    vac("vacuum_hose_flap", [(e.x, e.y + 0.006, e.z), (e.x - 0.010, e.y + 0.010, 1.024), (-0.060, -0.300, 1.025), (-0.125, -0.335, 1.022), (-0.176, -0.362, 1.030),
                             (-0.178, -0.364, 1.105), tuple(fm + FLAP_D * 0.046 + up), tuple(fm + FLAP_D * 0.0257 + up)], 0.008)
    vac("vacuum_hose_tank_valve", [(tx0 + 0.044, ty, tz + rt + 0.003), (tx0 + 0.044, ty, 0.918), (0.232, ty + 0.006, 0.918), (sx[0] - 0.007, -0.492, 0.905), (sx[0] - 0.007, -0.486, zs - 0.004),
                                   (sx[0] - 0.007, ys + 0.016, zs - 0.004)], 0.010)
    vac("vacuum_hose_valves", [(sx[0] + 0.007, ys + 0.016, zs + 0.006), (sx[0] + 0.007, -0.488, zs + 0.006), (sx[1] - 0.007, -0.488, zs - 0.004), (sx[1] - 0.007, ys + 0.016, zs - 0.004)], 0.007)
    vac("vacuum_hose_positioner", [(sx[1] + 0.007, ys + 0.016, zs + 0.006), (sx[1] + 0.007, -0.470, zs + 0.010), (0.335, -0.435, 0.965), (0.330, -0.360, tp.z + 0.004), (0.327, tp.y, tp.z),
                                   tuple(tp - Vector((0.008, 0, 0)))], 0.012)
    vac("vacuum_hose_bypass", [(vx + 0.033, vy, vz + 0.022), (vx + 0.060, vy, vz + 0.022), (0.100, ty + 0.012, 0.952), (0.200, ty + 0.016, 0.944), (0.262, -0.496, 0.925),
                               (sx[0] + 0.0005, -0.489, 0.8650)], 0.014)


def _choke():
    """Choke cable: from a grommet high on the firewall across the valve cover to the carburettor."""
    ck = Asm("anc_choke_cable", "Choke cable", G, out=(0.2, -0.2, 1), info={"Runs": "From the knob on the dashboard to the carburettor"})
    g = Vector((XF, P_CHOKE_FIREWALL[0], P_CHOKE_FIREWALL[1]))
    e = _W(ENG.CHOKE_EYE)
    lib.lathe("choke_grommet", [(0.0030, 0.0), (0.0085, 0.0), (0.0135, 0.005), (0.0135, 0.0078), (0.0030, 0.0078)], origin=(XF - 0.0080, g.y, g.z), axis=(1, 0, 0), seg=28,
              closed=True, mat="rubber", asm=ck)
    q = e + Vector((0.052, 0.004, 0.0))                     # clamp that holds the cable's sleeve
    pipe("choke_cable", [(XF - 0.002, g.y, g.z), (XF - 0.050, g.y, g.z), (0.520, -0.150, 1.085), (0.400, -0.190, e.z + 0.002), tuple(q)], 0.0030, wall=0, seg=10, fillet=0.050,
         mat="rubber_hose", asm=ck)
    lib.tube("choke_wire", [tuple(q + Vector((0.004, 0, 0))), tuple(e + Vector((0.001, 0, 0)))], 0.0009, seg=8, mat="steel", asm=ck)
    zb = _W((0, 0, ENG.CARB_TOP.z - 0.030)).z
    lib.join("choke_cable_clamp", [
        lib.ring("c", q - Vector((0.004, 0, 0)), q + Vector((0.004, 0, 0)), 0.0045, 0.0029, seg=20, mat="zinc"),
        bx("c", q.x - 0.004, q.x + 0.004, q.y - 0.0012, q.y + 0.0012, q.z - 0.016, q.z - 0.0040, mat="zinc", bevel=0.0003),
        bx("c", e.x + 0.0105, q.x + 0.004, q.y - 0.0050, q.y + 0.0012, q.z - 0.0165, q.z - 0.0150, mat="zinc", bevel=0.0003)], asm=ck)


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
    _heater_blower()
    _emission_lines()
    _choke()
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
