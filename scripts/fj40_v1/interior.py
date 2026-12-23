"""Cab interior of the Toyota Land Cruiser FJ40 (US hardtop of 1976-78, left-hand drive).

Painted steel everywhere: a flat bolt-in dashboard with the instrument cluster in the middle
(the same pressing serves left- and right-hand drive), pendant pedals, an under-dash pull
handle for the transfer-case parking brake, two vinyl front seats (the passenger's stands on
the cover of the fuel tank), a removable transmission tunnel, a hot-water heater under the
dash, a padded roll bar and two folding jump seats over the rear wheel boxes.

Everything is built in world coordinates (see spec.py). Things mounted in the dash are
modelled in the dash frame (u = car Y, v = Z, w = out of the panel towards the cab) and moved
with _T(ob, M_D); things on the steering column in the column frame M_COL (z along the axis).

Departures from spec.py, all inside this module's zone:
  * steering wheel centre raised (see WHEEL_C): at the spec point the lower rim is inside
    the driver's seat cushion;
  * roll bar hoop at X 1.685 instead of 1.62: keeps the right leg clear of the fuel filler
    neck that leaves the body side at X 1.62;
  * the fuel-tank cover begins at Y 0.224, beside the tunnel: chassis.py builds the tank from
    Y 0.240, not from the Y 0.12 of the brief;
  * parking brake: the cable leaves the handle, crosses the tunnel top at the firewall, runs
    down its right-hand wall and through a grommet (HB_GROMMET), then down through the floor
    opening to the abutment transmission.py puts on the right of the transfer case
    (HB_ABUTMENT); its inner wire ends on the clevis of the brake lever.

What the neighbours give this module (checked against their geometry, not only the spec):
  body.py         firewall X 0.600..0.604 with holes for column, heater pipes and both pushrods
                  (none for the accelerator rod: it ends in a boot on the cab face); A post wall
                  at |Y| 0.700 ahead of X 0.686; sill riser at |Y| 0.720; door trim at |Y| 0.728;
                  body side inner face |Y| 0.776 with a top rail at Z 1.196; floor ribs 2.5 mm
                  high behind X 1.75; windscreen frame cab face (see SCR_RAKE)
  chassis.py      tank and filler hose (through the corner relief of the tank cover)
  transmission.py gear lever boot and transfer lever through the two r 0.05 holes
  axles.py        universal-joint yoke ends at P_STEER_COLUMN_FIREWALL on the SPEC column line;
                  the column shaft here is cut flush to that end face
"""
import math
import bpy
import bmesh
from mathutils import Vector, Matrix

from carkit import lib, mats
from carkit.lib import Asm
from . import spec as S

G = "interior"
PB = "paint_body"
BLK = "paint_chassis"

mats.PALETTE.setdefault("int_vinyl", dict(color=(0.030, 0.030, 0.033), roughness=0.48,
                                          bump=(0.22, 420)))
mats.PALETTE.setdefault("int_webbing", dict(color=(0.035, 0.035, 0.040), roughness=0.85, sheen=0.4,
                                            bump=(0.30, 1600)))
mats.PALETTE.setdefault("int_needle", dict(color=(0.95, 0.30, 0.03), roughness=0.40))
mats.PALETTE.setdefault("int_red", dict(color=(0.60, 0.02, 0.02), roughness=0.35))
mats.PALETTE.setdefault("int_knob", dict(color=(0.020, 0.020, 0.022), roughness=0.22))
mats.PALETTE.setdefault("int_fascia", dict(color=(0.022, 0.022, 0.024), roughness=0.42))
mats.PALETTE.setdefault("int_foam", dict(color=(0.022, 0.022, 0.024), roughness=0.80,
                                         bump=(0.25, 260)))
mats.PALETTE.setdefault("int_fibre", dict(color=(0.050, 0.045, 0.040), roughness=0.95))
mats.PALETTE.setdefault("int_canvas", dict(color=(0.20, 0.18, 0.11), roughness=0.95, sheen=0.3,
                                           bump=(0.40, 900)))
mats.PALETTE.setdefault("int_lamp_green", dict(color=(0.02, 0.55, 0.08), roughness=0.10,
                                               transmission=0.8, ior=1.45))
mats.PALETTE.setdefault("int_lamp_blue", dict(color=(0.03, 0.12, 0.75), roughness=0.10,
                                              transmission=0.8, ior=1.45))
mats.PALETTE.setdefault("int_lamp_red", dict(color=(0.75, 0.03, 0.02), roughness=0.10,
                                             transmission=0.8, ior=1.45))

# ----------------------------------------------------------------------------------------
# hard points
# ----------------------------------------------------------------------------------------
TH = 0.002                                    # sheet-metal thickness
SHEET = dict(bevel=0.0008, bevel_seg=1)
ZF = S.Z_FLOOR                                # top of the floor sheet
X_FW = S.X_FIREWALL + 0.004                   # cab-side face of the firewall
X_DASH = S.X_COWL_REAR                        # front face of the dash sheet
XD = X_DASH + TH                              # its cab-side face
DASH_Y, DASH_Z0, DASH_Z1 = 0.722, 0.980, 1.214   # the doors' trim panels start at |Y| 0.728

# fuel tank (chassis.py): X 1.035..1.470, Y 0.240..0.690, Z 0.672..0.884, straps 4.6 mm outside.
# The cover over it:
TANK_Y0 = 0.232
TC_X0, TC_X1 = 1.022, 1.508
TC_Y0, TC_Y1 = TANK_Y0 - 0.008, 0.708
TC_Z1 = 0.908

TUN_W, TUN_WT, TUN_ZT, TUN_RS = 0.218, 0.200, 0.860, 0.050
TUN_X0, TUN_XS, TUN_X1 = X_FW + 0.002, 0.985, 1.360

COL_B = Vector(S.P_STEER_COLUMN_FIREWALL)
# NOTE: at the spec wheel centre (1.04, -0.39, 1.13) the lower rim (X 1.15, Z 0.94) is inside the
# driver's cushion (top Z ~1.00). The wheel is moved 0.04 forward and 0.12 up, on a steeper column
# from the same firewall point; the top of the rim then stands above the dash, as on the truck.
WHEEL_C = Vector((S.P_STEERING_WHEEL[0] - 0.040, S.P_STEERING_WHEEL[1],
                  S.P_STEERING_WHEEL[2] + 0.120))
COL_A = (WHEEL_C - COL_B).normalized()        # column axis, pointing at the driver
COL_LEN = (WHEEL_C - COL_B).length

Y_SEAT = 0.390
Z_PAN = 0.922                                 # top of both seat pans
X_RB, Y_RB, R_RB = 1.685, 0.675, 0.0255       # roll bar hoop
Y_HB = -0.190                                 # parking-brake handle

# instrument cluster (dash frame)
CL_U0, CL_U1, CL_V0, CL_V1 = -0.272, 0.032, 1.052, 1.192
SP_U, CG_U, G_V, G_R = -0.196, -0.044, 1.122, 0.054
FAS_T = 0.003
GB_U0, GB_U1, GB_V0, GB_V1 = 0.335, 0.685, 1.022, 1.150     # glovebox door
KNOBS = (  # key, label, u, v, hole r, kind, info
    ("int_sw_lights", "Headlamp switch", -0.655, 1.115, 0.0068, "pull",
     {"Type": "pull switch, left of the steering column"}),
    ("int_sw_wiper", "Wiper and washer switch", -0.565, 1.115, 0.0068, "pull", {}),
    ("int_sw_choke", "Choke knob", 0.105, 1.170, 0.0068, "pull",
     {"Operation": "cable to the carburettor"}),
    ("int_sw_hazard", "Hazard warning switch", 0.175, 1.170, 0.0068, "red", {}),
    ("int_lighter", "Cigarette lighter", 0.245, 1.170, 0.0115, "lighter", {}),
)


def _frame(origin, xdir, zdir):
    """4x4 matrix: local z -> zdir, local x -> xdir (made perpendicular), y = z cross x."""
    z = Vector(zdir).normalized()
    x = Vector(xdir)
    x = (x - z * x.dot(z)).normalized()
    y = z.cross(x)
    M = Matrix.Identity(4)
    for r in range(3):
        M[r][0], M[r][1], M[r][2], M[r][3] = x[r], y[r], z[r], origin[r]
    return M


M_D = _frame((XD, 0, 0), (0, 1, 0), (1, 0, 0))        # (u, v, w) -> (XD + w, u, v)
M_COL = _frame(COL_B, (0, 1, 0), COL_A)               # x = car right, y = up-forward, z = axis
M_WHEEL = _frame(WHEEL_C, (0, 1, 0), COL_A)


def _T(ob, M):
    ob.data.transform(M)
    ob.data.update()
    return ob


def _col_pt(s, dx=0.0, dy=0.0):
    return M_COL @ Vector((dx, dy, s))


# ----------------------------------------------------------------------------------------
# helpers
# ----------------------------------------------------------------------------------------
def _ticks(h, r, k, n):
    a = [-h + r * i / k for i in range(k)]
    b = [-(h - r) + 2 * (h - r) * i / n for i in range(n + 1)]
    c = [h - r + r * (i + 1) / k for i in range(k)]
    return a + b + c


def _pad(name, L, W, T, r, M=None, mat="int_vinyl", crown=0.0, k=4, n=(5, 5, 1),
         offset=(0, 0, 0), deform=None, asm=None):
    """Soft rounded pad (rounded box L x W x T, bottom at z=0, centred in x/y).

    crown bulges the top; offset + deform(Vector) are applied in pad coordinates, then M.
    """
    hx, hy, hz = L / 2, W / 2, T / 2
    r = min(r, hx * 0.97, hy * 0.97, hz * 0.97)
    tx, ty, tz = _ticks(hx, r, k, n[0]), _ticks(hy, r, k, n[1]), _ticks(hz, r, k, n[2])
    off = Vector(offset)
    bm = bmesh.new()
    cache = {}

    def vert(i, j, l):
        key = (i, j, l)
        v = cache.get(key)
        if v is None:
            p = Vector((tx[i], ty[j], tz[l]))
            q = Vector((max(-hx + r, min(hx - r, p.x)), max(-hy + r, min(hy - r, p.y)),
                        max(-hz + r, min(hz - r, p.z))))
            d = p - q
            if d.length > 1e-9:
                p = q + d.normalized() * r
            if crown:
                w = (p.z + hz) / T
                p.z += crown * w * (1 - (p.x / hx) ** 2) * (1 - (p.y / hy) ** 2)
            p.z += hz
            p = p + off
            if deform:
                p = deform(p)
            v = cache[key] = bm.verts.new(p)
        return v

    nx, ny, nz = len(tx) - 1, len(ty) - 1, len(tz) - 1

    def quad(*ks):
        vs = []
        for kk in ks:
            v = vert(*kk)
            if v not in vs:
                vs.append(v)
        if len(vs) >= 3:
            try:
                bm.faces.new(vs)
            except ValueError:
                pass

    for l in (0, nz):
        for i in range(nx):
            for j in range(ny):
                quad((i, j, l), (i + 1, j, l), (i + 1, j + 1, l), (i, j + 1, l))
    for j in (0, ny):
        for i in range(nx):
            for l in range(nz):
                quad((i, j, l), (i + 1, j, l), (i + 1, j, l + 1), (i, j, l + 1))
    for i in (0, nx):
        for j in range(ny):
            for l in range(nz):
                quad((i, j, l), (i, j + 1, l), (i, j + 1, l + 1), (i, j, l + 1))
    ob = lib.obj_from_bm(name, bm, mat=mat, smooth=50, asm=asm)
    if M is not None:
        _T(ob, M)
    return ob


def _sweep(name, pts, w, t, wdir=None, ndir=None, fillet=0.0, ell=0, **kw):
    """Flat strap (ell=0) or oval bar (ell=number of section points) along a 3D path.

    w, t: width / thickness, numbers or functions of the normalised arc length.
    wdir: direction of the width; or ndir: direction of the thickness (flat side normal).
    """
    P = lib.fillet3d(pts, fillet, 6) if fillet > 0 and len(pts) > 2 else [Vector(p) for p in pts]
    Q = [P[0]]
    for p in P[1:]:
        if (p - Q[-1]).length > 1e-6:
            Q.append(p)
    P = Q
    n = len(P)
    acc = [0.0]
    for i in range(1, n):
        acc.append(acc[-1] + (P[i] - P[i - 1]).length)
    tot = acc[-1] or 1.0
    secs = []
    for i in range(n):
        tg = (P[min(i + 1, n - 1)] - P[max(i - 1, 0)]).normalized()
        if ndir is not None:
            wv = Vector(ndir).cross(tg)
        else:
            wv = Vector(wdir) - tg * Vector(wdir).dot(tg)
        wv.normalize()
        nv = tg.cross(wv)
        u = acc[i] / tot
        ww = (w(u) if callable(w) else w) / 2
        tt = (t(u) if callable(t) else t) / 2
        if ell:
            secs.append([P[i] + wv * ww * math.cos(2 * math.pi * j / ell)
                         + nv * tt * math.sin(2 * math.pi * j / ell) for j in range(ell)])
        else:
            secs.append([P[i] + wv * ww + nv * tt, P[i] - wv * ww + nv * tt,
                         P[i] - wv * ww - nv * tt, P[i] + wv * ww - nv * tt])
    return lib.loft(name, secs, **kw)


def _bellows(name, p0, p1, r0, r1, nconv, depth=0.007, wall=0.003, hole=0.020, seg=32,
             nrm=(0, 0, 1), **kw):
    """Hollow rubber gaiter: rings (perpendicular to nrm) stacked along p0 -> p1."""
    p0, p1 = Vector(p0), Vector(p1)
    R = Vector((0, 0, 1)).rotation_difference(Vector(nrm).normalized()).to_matrix()
    m = nconv * 8
    prof = []
    for i in range(m + 1):
        t = i / m
        prof.append((t, r0 + (r1 - r0) * t + depth * 0.5 * (1 - math.cos(2 * math.pi * nconv * t))))
    full = prof + [(t, max(r - wall, hole)) for t, r in reversed(prof)]
    rings = []
    for t, r in full:
        c = p0.lerp(p1, t)
        rings.append([c + R @ Vector((r * math.cos(2 * math.pi * j / seg),
                                      r * math.sin(2 * math.pi * j / seg), 0)) for j in range(seg)])
    rings.append(rings[0])
    kw.setdefault("mat", "rubber")
    kw.setdefault("smooth", 70)
    return lib.loft(name, rings, cap=False, **kw)


def _heads(name, pts, axis=(0, 0, 1), r=0.005, h=0.003, hexa=False, **kw):
    """Screw / bolt heads as one object."""
    bm = bmesh.new()
    for p in pts:
        M = lib._axis_matrix(p, axis)
        res = bmesh.ops.create_cone(bm, cap_ends=True, segments=6 if hexa else 12,
                                    radius1=r, radius2=r if hexa else r * 0.75, depth=h)
        bmesh.ops.transform(bm, matrix=M @ Matrix.Translation((0, 0, h / 2)), verts=res["verts"])
    kw.setdefault("mat", "zinc")
    kw.setdefault("smooth", None if hexa else 35)
    return lib.obj_from_bm(name, bm, **kw)


def _boxes(name, specs, M=None, **kw):
    """Several axis-aligned boxes (x0, x1, y0, y1, z0, z1) as one object."""
    bm = bmesh.new()
    for s in specs:
        x0, x1, y0, y1, z0, z1 = s[:6]
        res = bmesh.ops.create_cube(bm, size=1.0)
        Tm = (Matrix.Translation(((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2))
              @ Matrix.Diagonal((abs(x1 - x0), abs(y1 - y0), abs(z1 - z0), 1)))
        bmesh.ops.transform(bm, matrix=Tm, verts=res["verts"])
    kw.setdefault("bevel", 0.0)
    kw.setdefault("smooth", 30)
    ob = lib.obj_from_bm(name, bm, **kw)
    if M is not None:
        _T(ob, M)
    return ob


def _text(name, txt, size, mat="decal_white", depth=0.00025):
    """Flat lettering in the local XY plane, centred on the origin (mesh object)."""
    cu = bpy.data.curves.new(name + "_cu", "FONT")
    cu.body = txt
    cu.size = size
    cu.align_x, cu.align_y = "CENTER", "CENTER"
    cu.extrude = depth
    cu.resolution_u = 2
    tmp = bpy.data.objects.new(name + "_tmp", cu)
    col = lib.get_col(lib.COLLECTION)
    col.objects.link(tmp)
    dg = bpy.context.evaluated_depsgraph_get()
    dg.update()
    me = bpy.data.meshes.new_from_object(tmp.evaluated_get(dg))
    bpy.data.objects.remove(tmp)
    bpy.data.curves.remove(cu)
    me.materials.clear()
    me.materials.append(mats.get(mat))
    ob = bpy.data.objects.new(name, me)
    col.objects.link(ob)
    return ob


def _smooth2d(pts, r, n=5):
    return [(p.x, p.z) for p in lib.fillet3d([(x, 0, z) for x, z in pts], r, n)]


def _strip2d(cl, w0, w1=None):
    """Closed polygon: a 2D centre line thickened to width w0 (tapering to w1)."""
    P = [Vector(p) for p in cl]
    n = len(P)
    w1 = w0 if w1 is None else w1
    L, R = [], []
    for i in range(n):
        t = (P[min(i + 1, n - 1)] - P[max(i - 1, 0)]).normalized()
        nr = Vector((-t.y, t.x))
        ww = w0 + (w1 - w0) * i / (n - 1)
        L.append(P[i] + nr * ww / 2)
        R.append(P[i] - nr * ww / 2)
    return [(p.x, p.y) for p in L] + [(p.x, p.y) for p in reversed(R)]


def _loop_pts(hx, hy, r, z, n=6):
    """Rounded-rectangle loop in the plane z, starting in the middle of the -y edge."""
    p = lib.fillet2d([(0.0, -hy, 0), (hx, -hy, r), (hx, hy, r), (-hx, hy, r), (-hx, -hy, r)], n=n)
    p.append(p[0])
    return [Vector((x, y, z)) for x, y in p]


def _ellipse2d(cx, cy, a, b, n=28):
    return [(cx + a * math.cos(2 * math.pi * k / n), cy + b * math.sin(2 * math.pi * k / n))
            for k in range(n)]


def _dbox(name, u0, u1, v0, v1, w0, w1, **kw):
    return _T(lib.box(name, u0, u1, v0, v1, w0, w1, **kw), M_D)


def _dprism(name, pts, w0, w1, holes=(), **kw):
    return _T(lib.prism(name, pts, "XY", w0, w1, holes=holes, **kw), M_D)


def _dcyl(name, u, v, w0, w1, r, **kw):
    return _T(lib.cyl(name, (u, v, w0), (u, v, w1), r, **kw), M_D)


def _sleeve(name, pts, r_out, r_in, fillet, **kw):
    """Foam sleeve around a tube: hollow, with flat end rings (the ends must be straight runs)."""
    a = lib.tube(name + "_o", pts, r_out, seg=20, fillet=fillet, fillet_n=10, cap=False, **kw)
    b = lib.tube(name + "_i", pts, r_in, seg=20, fillet=fillet, fillet_n=10, cap=False, **kw)
    ends = []
    for k, (p, q) in enumerate(((pts[0], pts[1]), (pts[-1], pts[-2]))):
        p, q = Vector(p), Vector(q)
        d = (q - p).normalized()
        ends.append(lib.ring(f"{name}_e{k}", p, p + d * 0.002, r_out, r_in, seg=20, **kw))
    return lib.join(name, [a, b] + ends)


def _seat_pad(name, L, W, T, r, M, pleats, insert_w, pl_len, pl_off=0.0, crown=0.006, asm=None):
    """Vinyl seat pad: body, heat-pressed pleats running along the local x axis, piping."""
    obs = [_pad(name + "_body", L, W, T, r, crown=crown, k=5, n=(6, 6, 1))]
    pw = insert_w / pleats
    for i in range(pleats):
        y = -insert_w / 2 + pw * (i + 0.5)
        lift = crown * (1 - (y / (W / 2)) ** 2)
        obs.append(_pad(f"{name}_pleat_{i}", pl_len, pw - 0.0015, 0.026, 0.011, k=3, n=(5, 2, 1),
                        offset=(pl_off, y, T - 0.020 + lift)))
    loop = _loop_pts(L / 2 + 0.0005, W / 2 + 0.0005, r, T * 0.62)
    obs.append(lib.tube(name + "_piping", loop, 0.0032, seg=8, cap=False, mat="int_vinyl"))
    ob = lib.join(name, obs, asm=asm)
    _T(ob, M)
    return ob


# ----------------------------------------------------------------------------------------
# transmission tunnel
# ----------------------------------------------------------------------------------------
def _arch(w, wt, zt, rs, z0, n=8):
    """Open polyline (y, z) of a tunnel section, left foot -> over the top -> right foot."""
    return lib.fillet2d([(-w, z0, 0), (-wt, zt, rs), (wt, zt, rs), (w, z0, 0)], n=n)


def _tun_wall(z):
    """Half width of the tunnel's outer face at height z (straight part of the wall)."""
    return TUN_W - (TUN_W - TUN_WT) * (z - ZF) / (TUN_ZT - ZF)


# parking-brake cable: through the right-hand wall of the tunnel, then on to the abutment that
# transmission.py puts on the transfer case (plate at X 1.150, hole at Y 0.228, Z 0.570)
HB_GROMMET = Vector((0.900, _tun_wall(0.700), 0.700))
HB_ABUTMENT = Vector((1.150, S.P_TRANSFER_OUT_F[1] + 0.098, S.P_TRANSFER_OUT_F[2] + 0.070))
HB_CLEVIS_X = 1.2365                                       # front face of the clevis on the brake lever
Z_MAT_R = ZF + 0.0030                                      # load-floor mat lies on the floor ribs (2.5 mm)


def _tunnel():
    tun = Asm("int_tunnel", "Transmission tunnel cover", G, out=(0.2, 0, 1), info={
        "Covers": "gearbox and transfer case",
        "Fixing": "screwed to the floor, removable",
    })
    z0 = ZF + 0.0004
    outer = _arch(TUN_W, TUN_WT, TUN_ZT, TUN_RS, z0)
    inner = _arch(TUN_W - TH, TUN_WT - TH, TUN_ZT - TH, TUN_RS - TH, z0)
    sec = outer + inner[::-1]

    # front half: bell housing and gearbox, hole for the gear lever
    shell = lib.loft_yz("tunnel_front_shell", [(x, sec) for x in (TUN_X0, 0.80, TUN_XS)],
                        mat=PB, **SHEET)
    gx, gy = S.P_GEAR_LEVER[0], S.P_GEAR_LEVER[1]
    lib.boolean_cut(shell, [
        lib.cyl("cut", (gx, gy, 0.78), (gx, gy, 0.92), 0.050, seg=40),
        lib.cyl("cut", (HB_GROMMET.x, HB_GROMMET.y - 0.03, HB_GROMMET.z),
                (HB_GROMMET.x, HB_GROMMET.y + 0.03, HB_GROMMET.z), 0.0085, seg=20)])
    obs = [shell]
    for k, x in enumerate((0.665, 0.925)):
        obs.append(lib.tube(f"tunnel_bead_{k}", [(x, y, z - 0.0025) for y, z in outer[1:-1]],
                            0.005, seg=8, mat=PB))
    for sy in (-1, 1):
        obs.append(lib.box(f"tunnel_flange_{sy}", TUN_X0 + 0.01, TUN_XS, sy * (TUN_W - 0.001),
                           sy * 0.243, z0, z0 + TH, mat=PB, **SHEET))
    lib.join("tunnel_front_panel", obs, asm=tun)
    scr = [(x, sy * 0.232, z0 + TH) for sy in (-1, 1) for x in (0.66, 0.76, 0.86, 0.96)]
    _heads("tunnel_front_screws", scr, r=0.0055, h=0.003, asm=tun)
    lib.tube("tunnel_firewall_seal", [(TUN_X0 + 0.003, y, z + 0.0035) for y, z in outer], 0.0045,
             seg=8, mat="rubber", asm=tun)

    # rear half: transfer case. Behind X 1.022 the fuel-tank cover stands right beside it.
    tr = Asm("int_tunnel_rear", "Transfer case cover", G, parent=tun, out=(0.3, -0.2, 1), info={
        "Covers": "transfer case and parking-brake drum",
    })

    def tank_cut():
        return lib.box("cut", TC_X0 - 0.0005, TUN_X1 + 0.05, TC_Y0 - 0.0015, 0.40, 0.60, 0.95,
                       bevel=0.0)

    rear = lib.loft_yz("tunnel_rear_shell", [(x, sec) for x in (TUN_XS + 0.0006, 1.20, TUN_X1)],
                       mat=PB, **SHEET)
    tx, ty = S.P_TRANSFER_LEVER[0], S.P_TRANSFER_LEVER[1]
    lib.boolean_cut(rear, [
        tank_cut(),
        lib.cyl("cut", (tx, ty, 0.78), (tx, ty, 0.92), 0.050, seg=40)])
    cap = lib.prism("tunnel_rear_cap", outer, "YZ", TUN_X1 - TH, TUN_X1, mat=PB, **SHEET)
    lib.boolean_cut(cap, [tank_cut()])
    obs = [rear, cap,
           lib.box("tunnel_rear_flange", TUN_XS + 0.001, TUN_X1, -0.243, -(TUN_W - 0.001), z0,
                   z0 + TH, mat=PB, **SHEET),
           lib.box("tunnel_rear_flange_b", TUN_X1, TUN_X1 + 0.022, -TUN_W, TC_Y0 - 0.002, z0,
                   z0 + TH, mat=PB, **SHEET),
           lib.tube("tunnel_rear_bead", [(TUN_XS + 0.006, y, z - 0.0025) for y, z in outer[1:-1]],
                    0.005, seg=8, mat=PB)]
    lib.join("tunnel_rear_panel", obs, asm=tr)
    scr = [(x, -0.232, z0 + TH) for x in (1.03, 1.13, 1.23, 1.33)]
    scr += [(TUN_X1 + 0.012, y, z0 + TH) for y in (-0.15, -0.02)]
    _heads("tunnel_rear_screws", scr, r=0.0055, h=0.003, asm=tr)


# ----------------------------------------------------------------------------------------
# rubber mats
# ----------------------------------------------------------------------------------------
def _ribbed_mat(name, outline, rib_boxes, z0, asm):
    base = lib.prism(name + "_base", outline, "XY", z0, z0 + 0.004, mat="rubber_mat",
                     bevel=0.0012, bevel_seg=1)
    rb = _boxes(name + "_ribs", [(a, b, c, d, z0 + 0.0035, z0 + 0.0064) for a, b, c, d in rib_boxes],
                mat="rubber_mat")
    return lib.join(name, [base, rb], asm=asm)


def _mats():
    z0 = ZF + 0.0005
    a = Asm("int_mat_F", "Front floor mats", G, out=(0.3, 0, 1), info={"Material": "ribbed rubber"})
    for sy, sn, x1 in ((-1, "L", 1.030), (1, "R", 0.998)):
        ribs = []
        x = 0.640
        while x < x1 - 0.03:
            ribs.append((x, x + 0.008, sy * 0.275, sy * 0.676))
            x += 0.018
        ya, yb = sorted((sy * 0.252, sy * 0.696))      # inside the A post and the sill
        _ribbed_mat(f"mat_F_{sn}", lib.rect2d(0.612, x1, ya, yb, 0.025),
                    [(p, q, min(c, d), max(c, d)) for p, q, c, d in ribs], z0, a)

    a = Asm("int_mat_R", "Load floor mat", G, out=(0.6, 0, 1), info={"Material": "ribbed rubber"})
    z0 = Z_MAT_R
    yw, yi, yf = 0.735, 0.488, 0.600
    pts = lib.fillet2d([(1.545, -yf), (1.850, -yf), (1.850, -yi), (2.722, -yi), (2.722, -yw),
                        (2.996, -yw), (2.996, yw), (2.722, yw), (2.722, yi), (1.850, yi),
                        (1.850, yf), (1.545, yf)], 0.012)
    ribs = []
    y = -0.46
    while y < 0.461:
        ribs.append((1.565, 2.976, y - 0.004, y + 0.004))
        y += 0.020
    for sy in (-1, 1):
        y = 0.50
        while y < 0.715:
            ya, yb = sorted((sy * y - 0.004, sy * y + 0.004))
            ribs.append((2.742, 2.976, ya, yb))
            if y < 0.585:
                ribs.append((1.565, 1.830, ya, yb))
            y += 0.020
    _ribbed_mat("mat_R", pts, ribs, z0, a)


# ----------------------------------------------------------------------------------------
# fuel tank cover and front seats
# ----------------------------------------------------------------------------------------
def _tank_cover():
    tc = Asm("int_tank_cover", "Fuel tank cover", G, out=(0, 0.3, 1), info={
        "Covers": "fuel tank under the passenger seat",
        "Tank": "62 litres",
        "Fixing": "screwed to the floor",
    })
    x0, x1, y0, y1, z1 = TC_X0, TC_X1, TC_Y0, TC_Y1, TC_Z1
    zf = ZF + 0.0004
    nx, ny, nz = 1.425, 0.585, 0.860            # corner relief: the filler neck leaves here
    obs = [
        lib.prism("tank_cover_top", [(x0, y0), (x1, y0), (x1, ny), (nx, ny), (nx, y1), (x0, y1)],
                  "XY", z1 - TH, z1, mat=PB, **SHEET),
        lib.box("tank_cover_front", x0, x0 + TH, y0, y1, zf, z1, mat=PB, **SHEET),
        lib.box("tank_cover_inner", x0, x1, y0, y0 + TH, zf, z1, mat=PB, **SHEET),
        lib.prism("tank_cover_rear", [(y0, zf), (y1, zf), (y1, nz), (ny, nz), (ny, z1), (y0, z1)],
                  "YZ", x1 - TH, x1, mat=PB, **SHEET),
        lib.prism("tank_cover_outer", [(x0, zf), (x1, zf), (x1, nz), (nx, nz), (nx, z1), (x0, z1)],
                  "XZ", y1 - TH, y1, mat=PB, **SHEET),
        lib.box("tank_cover_fl_f", x0 - 0.020, x0, 0.225, y1, zf, zf + TH, mat=PB, **SHEET),
        lib.box("tank_cover_fl_r", x1, x1 + 0.020, y0, y1, zf, zf + TH, mat=PB, **SHEET),
    ]
    for k, y in enumerate((0.300, 0.390, 0.480)):
        obs.append(lib.prism(f"tank_cover_rib_{k}", lib.rect2d(1.075, 1.400, y - 0.014, y + 0.014, 0.013),
                             "XY", z1 - 0.0004, z1 + 0.0028, mat=PB, bevel=0.0015))
    lib.join("tank_cover_shell", obs, asm=tc)
    scr = [(x0 - 0.010, y, zf + TH) for y in (0.25, 0.38, 0.52, 0.65)]
    scr += [(x1 + 0.010, y, zf + TH) for y in (0.27, 0.40, 0.53, 0.66)]
    _heads("tank_cover_screws", scr, r=0.0055, h=0.003, asm=tc)


def _seat(key, label, sy, info):
    yc = sy * Y_SEAT
    k = key[4:]
    seat = Asm(key, label, G, out=(0, sy * 0.5, 0.9), info=info)
    hw = 0.220

    if sy < 0:
        # driver: tube pedestal on the floor, slide adjusters on top ---------------------------
        ba = Asm(key + "_base", "Seat pedestal", G, parent=seat, out=(0, 0, -1),
                 info={"Construction": "welded steel tube, bolted to the floor"})
        ys = (-0.600, -0.285)
        obs = []
        for i, y in enumerate(ys):
            obs.append(lib.tube(f"{k}_ped_side_{i}", [(1.060, y, ZF + 0.004), (1.060, y, 0.874),
                                                      (1.480, y, 0.874), (1.480, y, ZF + 0.004)],
                                0.011, seg=12, fillet=0.045, mat=BLK))
            for j, x in enumerate((1.060, 1.480)):
                obs.append(lib.box(f"{k}_ped_foot_{i}{j}", x - 0.026, x + 0.026, y - 0.020, y + 0.020,
                                   ZF + 0.0004, ZF + 0.0044, mat=BLK, bevel=0.001))
        for j, x in enumerate((1.125, 1.415)):
            obs.append(lib.cyl(f"{k}_ped_cross_{j}", (x, ys[0], 0.874), (x, ys[1], 0.874), 0.009,
                               seg=12, mat=BLK))
        lib.join(f"{k}_pedestal", obs, asm=ba)
        _heads(f"{k}_ped_bolts", [(x + dx, y, ZF + 0.0044) for y in ys for x in (1.060, 1.480)
                                  for dx in (-0.017, 0.017)], r=0.006, h=0.004, hexa=True, asm=ba)

        sl = Asm(key + "_sliders", "Seat slide adjusters", G, parent=seat, out=(0, 0, -0.6),
                 info={"Adjustment": "fore and aft"})
        for i, y in enumerate(ys):
            lib.box(f"{k}_slide_fixed_{i}", 1.050, 1.490, y - 0.015, y + 0.015, 0.885, 0.899,
                    mat="zinc", bevel=0.002, asm=sl)
            lib.box(f"{k}_slide_moving_{i}", 1.062, 1.478, y - 0.011, y + 0.011, 0.899, Z_PAN - 0.007,
                    mat="steel_dark", bevel=0.002, asm=sl)
        lib.tube(f"{k}_slide_lever", [(1.110, ys[0] + 0.019, 0.905), (1.036, ys[0] + 0.019, 0.905),
                                      (1.036, ys[0] + 0.100, 0.905)], 0.0045, seg=10, fillet=0.02,
                 mat="steel", asm=sl)
    else:
        # passenger: flat hinge frame screwed to the tank cover --------------------------------
        ba = Asm(key + "_base", "Seat mounting frame", G, parent=seat, out=(0, 0, -0.6),
                 info={"Mounting": "on the fuel tank cover"})
        obs = []
        for i, dy in enumerate((-0.130, 0.170)):
            y = yc + dy
            obs.append(lib.box(f"{k}_bar_{i}", 1.030, 1.490, y - 0.016, y + 0.016, TC_Z1,
                               Z_PAN - 0.007, mat=BLK, bevel=0.0015))
            obs.append(lib.cyl(f"{k}_hinge_{i}", (1.0305, y - 0.020, TC_Z1 + 0.0066),
                               (1.0305, y + 0.020, TC_Z1 + 0.0066), 0.0065, seg=14, mat=BLK))
        lib.join(f"{k}_mount_frame", obs, asm=ba)
        _heads(f"{k}_mount_bolts", [(x, yc + dy + 0.022 * sg, TC_Z1) for dy, sg in ((-0.130, -1), (0.170, -1))
                                    for x in (1.10, 1.44)], r=0.006, h=0.004, hexa=True, asm=ba)
        _boxes(f"{k}_rests", [(1.455, 1.485, yc + dy - 0.012, yc + dy + 0.012, TC_Z1, Z_PAN - 0.007)
                              for dy in (-0.105, 0.105)], mat="rubber", asm=ba)

    # frame ----------------------------------------------------------------------------------
    rec = math.radians(9.0)
    u = Vector((math.sin(rec), 0, math.cos(rec)))          # up the back
    nrm = Vector((-math.cos(rec), 0, math.sin(rec)))       # its front face
    Ls, Ts = 0.490, 0.085
    Ob = Vector((1.560, yc, 1.025))                        # bottom of the rear face
    Ms = _frame(Ob + u * (Ls / 2), u, nrm)

    fr = Asm(key + "_frame", "Seat frame", G, parent=seat, out=(0, 0, -0.4),
             info={"Construction": "steel pan and tube hoop"})
    pan = lib.box(f"{k}_pan", 1.040, 1.500, yc - 0.213, yc + 0.213, Z_PAN - 0.007, Z_PAN,
                  mat=BLK, bevel=0.003)
    hoop = _T(lib.tube(f"{k}_back_hoop", [(-Ls / 2 + 0.020, -0.185, 0.040), (Ls / 2 - 0.045, -0.185, 0.040),
                                          (Ls / 2 - 0.045, 0.185, 0.040), (-Ls / 2 + 0.020, 0.185, 0.040)],
                       0.010, seg=10, fillet=0.05, mat=BLK), Ms)
    lib.join(f"{k}_frame", [pan, hoop], asm=fr)
    side = lib.fillet2d([(1.415, Z_PAN - 0.008), (1.505, Z_PAN - 0.008), (1.550, 1.020),
                         (1.578, 1.150), (1.548, 1.156), (1.515, 1.030)], 0.012)
    for i, s2 in enumerate((-1, 1)):
        ya, yb = sorted((yc + s2 * (hw + 0.0042), yc + s2 * (hw + 0.0082)))
        lib.prism(f"{k}_side_plate_{i}", side, "XZ", ya, yb, mat=BLK, asm=fr, bevel=0.0012)

    # cushion and back ------------------------------------------------------------------------
    cu = Asm(key + "_cushion", "Seat cushion", G, parent=seat, out=(-0.3, 0, 1),
             info={"Trim": "pleated vinyl"})
    Mc = Matrix.Translation((1.260, yc, Z_PAN + 0.010)) @ Matrix.Rotation(math.radians(2.5), 4, "Y")
    _seat_pad(f"{k}_cushion_pad", 0.470, 2 * hw, 0.085, 0.030, Mc, 6, 0.300, 0.350, asm=cu)

    bk = Asm(key + "_back", "Seat back", G, parent=seat, out=(0.5, 0, 0.8),
             info={"Trim": "pleated vinyl"})
    _seat_pad(f"{k}_back_pad", Ls, 2 * hw - 0.010, Ts, 0.032, Ms, 6, 0.290, 0.370, pl_off=-0.010,
              asm=bk)

    hr = Asm(key + "_headrest", "Head restraint", G, parent=seat, out=(0, 0, 1))
    _pad(f"{k}_headrest_pad", 0.150, 0.250, 0.078, 0.034, M=Ms, crown=0.004, k=5, n=(4, 6, 1),
         offset=(Ls / 2 + 0.105, 0, 0.004), asm=hr)
    st = [_T(lib.cyl(f"{k}_headrest_stalk_{i}", (Ls / 2 - 0.060, dy, 0.044),
                     (Ls / 2 + 0.050, dy, 0.044), 0.006, seg=14, mat="chrome"), Ms)
          for i, dy in enumerate((-0.058, 0.058))]
    lib.join(f"{k}_headrest_stalks", st, asm=hr)
    return seat


def _seats():
    _seat("int_seat_FL", "Driver's seat", -1, {
        "Trim": "vinyl",
        "Adjustment": "fore and aft, on slides",
        "Mounting": "tube pedestal on the floor",
    })
    _seat("int_seat_FR", "Front passenger seat", 1, {
        "Trim": "vinyl",
        "Mounting": "on the cover of the fuel tank",
    })


# ----------------------------------------------------------------------------------------
# dashboard
# ----------------------------------------------------------------------------------------
def _knob(key, label, parent, u, v, hole_r, kind, info):
    a = Asm(key, label, G, parent=parent, out=(1, 0, 0), info=info)
    n = key[4:]
    if kind == "lighter":
        sock = _dcyl(n + "_socket", u, v, -0.042, 0.0, hole_r - 0.0012, seg=24, mat="zinc")
        bez = _T(lib.ring(n + "_bezel", (u, v, 0.0), (u, v, 0.003), hole_r + 0.004, hole_r - 0.003,
                          seg=28, mat="chrome"), M_D)
        lib.join(n + "_body", [sock, bez], asm=a)
        _T(lib.lathe(n + "_knob", [(0.0, 0.0005), (hole_r - 0.0035, 0.0005), (hole_r - 0.0035, 0.004),
                                   (hole_r + 0.001, 0.006), (hole_r + 0.001, 0.014),
                                   (hole_r - 0.002, 0.017), (0.0, 0.0175)],
                     origin=(u, v, 0), axis=(0, 0, 1), seg=28, mat="int_knob", asm=a), M_D)
        return a
    body = _dcyl(n + "_body_can", u, v, -0.038, 0.0045, hole_r - 0.0008, seg=20, mat="zinc")
    term = _T(_heads(n + "_terminals", [(u + dx, v, -0.038) for dx in (-0.003, 0.003)],
                     axis=(0, 0, -1), r=0.0016, h=0.007, mat="brass"), M_D)
    lib.join(n + "_body", [body, term], asm=a)
    _T(lib.cyl(n + "_nut", (u, v, 0.0), (u, v, 0.0035), 0.0098, seg=6, mat="chrome", smooth=None,
               asm=a), M_D)
    stem = _dcyl(n + "_stem", u, v, 0.0045, 0.018, 0.0030, seg=12, mat="steel")
    head = _T(lib.lathe(n + "_head", [(0.0, 0.014), (0.0050, 0.014), (0.0055, 0.018), (0.0118, 0.021),
                                      (0.0128, 0.026), (0.0118, 0.031), (0.0, 0.0322)],
                        origin=(u, v, 0), axis=(0, 0, 1), seg=28,
                        mat="int_red" if kind == "red" else "int_knob"), M_D)
    lib.join(n + "_knob", [stem, head], asm=a)
    return a


def _dash():
    da = Asm("int_dash", "Dashboard", G, out=(1, 0, 0.15), info={
        "Construction": "pressed steel, painted body colour",
        "Instruments": "in the middle of the dash",
        "Fixing": "bolted to the cowl",
    })
    # panel with every opening ------------------------------------------------------------------
    ncy, ncz, ncr = COL_B.y, 0.985, 0.034                 # notch for the steering column
    arc = lib.arc2d(ncy, ncz, ncr, 180, 0, 12)
    outline = lib.fillet2d(
        [(-DASH_Y, DASH_Z0, 0.012), (ncy - ncr, DASH_Z0, 0)] + [(p[0], p[1], 0) for p in arc]
        + [(ncy + ncr, DASH_Z0, 0), (DASH_Y, DASH_Z0, 0.012), (DASH_Y, DASH_Z1, 0.012),
           (-DASH_Y, DASH_Z1, 0.012)], n=4)
    holes = [
        lib.rect2d(CL_U0 + 0.010, CL_U1 - 0.010, CL_V0 + 0.010, CL_V1 - 0.010, 0.010),
        lib.rect2d(GB_U0 + 0.007, GB_U1 - 0.007, GB_V0 + 0.006, GB_V1 - 0.006, 0.012),
        lib.rect2d(0.097, 0.259, 1.085, 1.137),           # heater control unit
        lib.rect2d(0.118, 0.232, 1.008, 1.042, 0.004),    # ash tray
        lib.rect2d(0.047, 0.069, 1.162, 1.178),           # warning lamp
    ]
    for kn in KNOBS:
        holes.append(lib.circle2d(kn[2], kn[3], kn[4], 20))
    # no bevel modifier on the big sheet: its weighted normals would shade the long cap triangles
    obs = [lib.prism("dash_sheet", outline, "YZ", X_DASH, XD, holes=holes, mat=PB, bevel=0.0)]
    # folded lower edge (interrupted at the column) and top flange under the cowl
    for i, (ya, yb) in enumerate(((-DASH_Y + 0.004, ncy - ncr - 0.006), (ncy + ncr + 0.006, DASH_Y - 0.004))):
        obs.append(lib.box(f"dash_lip_{i}", 0.700, XD, ya, yb, DASH_Z0, DASH_Z0 + TH, mat=PB, **SHEET))
    obs.append(lib.box("dash_top_flange", 0.702, XD, -DASH_Y + 0.004, DASH_Y - 0.004, DASH_Z1 - TH,
                       DASH_Z1, mat=PB, **SHEET))
    for sy in (-1, 1):
        ya, yb = sorted((sy * (DASH_Y - TH), sy * DASH_Y))
        obs.append(lib.box(f"dash_end_{sy}", 0.702, XD, ya, yb, DASH_Z0 + 0.012, DASH_Z1 - 0.012,
                           mat=PB, **SHEET))
    lib.join("dash_panel", obs, asm=da)
    b1 = _heads("dash_bolts_lip", [(0.711, y, DASH_Z0) for y in (-0.30, -0.08, 0.10, 0.26)],
                axis=(0, 0, -1), r=0.006, h=0.004, hexa=True)
    b2 = _heads("dash_bolts_face", [(XD, sy * (DASH_Y - 0.0135), z) for sy in (-1, 1) for z in (1.050, 1.160)],
                axis=(1, 0, 0), r=0.006, h=0.004, hexa=True)
    lib.join("dash_bolts", [b1, b2], asm=da)

    # padded top roll and the two lower pads -------------------------------------------------------
    tp = Asm("int_dash_pad", "Dash top pad", G, parent=da, out=(0.5, 0, 1),
             info={"Material": "foam under black vinyl"})
    prof = lib.fillet2d([(0.698, 1.2225, 0.003), (XD + 0.0012, 1.2225, 0.0), (XD + 0.0012, 1.199, 0.004),
                         (0.760, 1.199, 0.010), (0.771, 1.216, 0.012), (0.762, 1.243, 0.012),
                         (0.735, 1.252, 0.014), (0.698, 1.246, 0.008)], n=5)
    lib.prism("dash_pad_top", prof, "XZ", -DASH_Y + 0.002, DASH_Y - 0.002, mat="int_vinyl", asm=tp,
              bevel=0.004, bevel_seg=3)
    low = lib.fillet2d([(XD + 0.0012, 1.000, 0.003), (0.748, 1.000, 0.010), (0.757, 0.984, 0.010),
                        (0.748, 0.966, 0.010), (0.700, 0.966, 0.004), (0.700, 0.9785, 0.0),
                        (XD + 0.0012, 0.9785, 0.0)], n=5)
    for sn, nm, ya, yb in (("L", "left", -DASH_Y + 0.002, -0.462), ("R", "right", 0.300, DASH_Y - 0.002)):
        lp = Asm(f"int_dash_pad_lower_{sn}", f"Dash lower pad, {nm}", G, parent=da, out=(0.6, 0, -0.6))
        lib.prism(f"dash_pad_lower_{sn}", low, "XZ", ya, yb, mat="int_vinyl", asm=lp, bevel=0.003,
                  bevel_seg=3)

    # knobs and switches -------------------------------------------------------------------------
    for key, label, u, v, hr, kind, info in KNOBS:
        _knob(key, label, da, u, v, hr, kind, info)

    wl = Asm("int_dash_warning_lamp", "Brake warning lamp", G, parent=da, out=(1, 0, 0))
    _dbox("warning_lamp_holder", 0.0485, 0.0675, 1.1635, 1.1765, -0.030, 0.0, mat="plastic_black",
          bevel=0.001, asm=wl)
    bez = _dprism("warning_lamp_bezel", lib.rect2d(0.044, 0.072, 1.159, 1.181, 0.003), 0.0, 0.003,
                  holes=[lib.rect2d(0.0485, 0.0675, 1.1635, 1.1765)], mat="chrome", bevel=0.0006)
    lens = _dbox("warning_lamp_glass", 0.0485, 0.0675, 1.1635, 1.1765, 0.0002, 0.0022,
                 mat="int_lamp_red", bevel=0.0)
    lib.join("warning_lamp_lens", [bez, lens], asm=wl)

    # heater control unit ---------------------------------------------------------------------------
    hc = Asm("int_heater_control", "Heater control unit", G, parent=da, out=(1, 0, 0),
             info={"Controls": "three slide levers and the fan switch"})
    slots = (1.127, 1.111, 1.095)
    _dprism("heater_ctrl_plate", lib.rect2d(0.088, 0.268, 1.080, 1.142, 0.006), 0.0, 0.0022,
            holes=[lib.rect2d(0.104, 0.226, v - 0.0026, v + 0.0026, 0.002) for v in slots]
            + [lib.circle2d(0.248, 1.111, 0.0042, 14)],
            mat="int_fascia", bevel=0.0006, bevel_seg=1, asm=hc)
    _dbox("heater_ctrl_box", 0.100, 0.256, 1.087, 1.135, -0.040, -0.006, mat="zinc", bevel=0.002,
          asm=hc)
    _boxes("heater_ctrl_marks", [(0.104 + 0.0305 * i, 0.1052 + 0.0305 * i, v + 0.0042, v + 0.0066,
                                  0.0022, 0.0026) for v in slots for i in range(5)],
           M=M_D, mat="decal_white", asm=hc)
    for i, (v, u) in enumerate(zip(slots, (0.132, 0.196, 0.160))):
        blade = lib.box(f"heater_lever_{i}_blade", u - 0.0045, u + 0.0045, v - 0.0009, v + 0.0009,
                        -0.0058, 0.014, mat="steel", bevel=0.0)
        grip = lib.box(f"heater_lever_{i}_grip", u - 0.0075, u + 0.0075, v - 0.0055, v + 0.0055,
                       0.012, 0.024, mat="int_knob", bevel=0.0025)
        _T(lib.join(f"heater_lever_{i}", [blade, grip], asm=hc), M_D)
    stem = lib.cyl("fan_knob_stem", (0.248, 1.111, -0.0058), (0.248, 1.111, 0.008), 0.003, seg=12,
                   mat="steel")
    head = lib.lathe("fan_knob_head", [(0.0, 0.006), (0.0115, 0.006), (0.0125, 0.008), (0.0105, 0.019),
                                       (0.0, 0.020)], origin=(0.248, 1.111, 0), axis=(0, 0, 1),
                     seg=20, mat="int_knob", smooth=30)
    _T(lib.join("fan_knob", [stem, head], asm=hc), M_D)

    # ash tray ----------------------------------------------------------------------------------------
    ash = Asm("int_ashtray", "Ash tray", G, parent=da, out=(1, 0, 0))
    a0, a1, b0, b1 = 0.1195, 0.2305, 1.0095, 1.0405
    tray = [lib.box("ashtray_bottom", a0, a1, b0, b0 + 0.0015, -0.058, -0.001, mat="zinc", bevel=0.0),
            lib.box("ashtray_back", a0, a1, b0, b1, -0.058, -0.0565, mat="zinc", bevel=0.0),
            lib.box("ashtray_side_a", a0, a0 + 0.0015, b0, b1, -0.058, -0.001, mat="zinc", bevel=0.0),
            lib.box("ashtray_side_b", a1 - 0.0015, a1, b0, b1, -0.058, -0.001, mat="zinc", bevel=0.0)]
    _T(lib.join("ashtray_tray", tray, asm=ash), M_D)
    face = lib.prism("ashtray_face", lib.rect2d(0.113, 0.237, 1.003, 1.047, 0.005), "XY", 0.0002, 0.0027,
                     mat=PB, **SHEET)
    lip = lib.box("ashtray_lip", 0.150, 0.200, 1.037, 1.043, 0.0027, 0.009, mat="chrome", bevel=0.0015)
    _T(lib.join("ashtray_front", [face, lip], asm=ash), M_D)

    # glovebox -------------------------------------------------------------------------------------------
    gb = Asm("int_glovebox", "Glovebox door", G, parent=da, out=(1, 0, -0.2),
             info={"Hinge": "along the lower edge", "Lock": "push button"})
    door = lib.prism("glovebox_skin", lib.rect2d(GB_U0, GB_U1, GB_V0, GB_V1, 0.016), "XY", 0.0004, 0.0029,
                     mat=PB, **SHEET)
    inner = lib.prism("glovebox_inner", lib.rect2d(GB_U0 + 0.014, GB_U1 - 0.014, GB_V0 + 0.014,
                                                   GB_V1 - 0.014, 0.008), "XY", -0.006, 0.0006,
                      mat=PB, **SHEET)
    swage = lib.prism("glovebox_swage", lib.rect2d(GB_U0 + 0.030, GB_U1 - 0.030, GB_V0 + 0.026,
                                                   GB_V1 - 0.034, 0.012), "XY", 0.0027, 0.0045,
                      mat=PB, bevel=0.0012)
    _T(lib.join("glovebox_door", [door, inner, swage], asm=gb), M_D)
    uc = (GB_U0 + GB_U1) / 2
    lock = lib.lathe("glovebox_lock_btn", [(0.0, 0.0029), (0.0105, 0.0029), (0.0105, 0.006), (0.008, 0.008),
                                           (0.008, 0.0105), (0.0, 0.011)], origin=(uc, GB_V1 - 0.018, 0),
                     axis=(0, 0, 1), seg=24, mat="chrome")
    _T(lock, M_D)
    gb.add(lock)
    _T(lib.cyl("glovebox_hinge", (GB_U0 + 0.03, GB_V0 + 0.001, 0.0045), (GB_U1 - 0.03, GB_V0 + 0.001, 0.0045),
               0.0028, seg=10, mat="zinc", asm=gb), M_D)

    bn = Asm("int_glovebox_bin", "Glovebox liner", G, parent=da, out=(-1, 0, 0),
             info={"Material": "moulded fibreboard"})
    u0, u1, v0, v1, wb = GB_U0 + 0.009, GB_U1 - 0.009, GB_V0 + 0.008, GB_V1 - 0.008, -0.066
    t = 0.003
    walls = [lib.box("bin_bottom", u0, u1, v0, v0 + t, wb, -TH - 0.0005, mat="int_fibre", bevel=0.0),
             lib.box("bin_top", u0, u1, v1 - t, v1, wb, -TH - 0.0005, mat="int_fibre", bevel=0.0),
             lib.box("bin_side_a", u0, u0 + t, v0, v1, wb, -TH - 0.0005, mat="int_fibre", bevel=0.0),
             lib.box("bin_side_b", u1 - t, u1, v0, v1, wb, -TH - 0.0005, mat="int_fibre", bevel=0.0),
             lib.box("bin_back", u0, u1, v0, v1, wb, wb + t, mat="int_fibre", bevel=0.0)]
    _T(lib.join("glovebox_bin", walls, asm=bn), M_D)

    # grab handle in front of the passenger -----------------------------------------------------------------
    gh = Asm("int_grab_handle", "Grab handle", G, parent=da, out=(1, 0, 0.2))
    gv = 1.176
    bar = lib.tube("grab_bar", [(0.410, gv, 0.002), (0.410, gv, 0.040), (0.610, gv, 0.040),
                                (0.610, gv, 0.002)], 0.0085, seg=14, fillet=0.020, mat="int_vinyl")
    _T(bar, M_D)
    gh.add(bar)
    feet = [lib.cyl(f"grab_foot_{i}", (uu, gv, 0.0), (uu, gv, 0.005), 0.0125, seg=20, edge=0.0015,
                    mat="chrome") for i, uu in enumerate((0.410, 0.610))]
    _T(lib.join("grab_feet", feet, asm=gh), M_D)
    return da


# ----------------------------------------------------------------------------------------
# instrument cluster
# ----------------------------------------------------------------------------------------
def _tick_marks(name, r0, r1, angs, wid, piv=(0.0, 0.0), z=0.0018, mat="decal_white"):
    bm = bmesh.new()
    for ang in angs:
        res = bmesh.ops.create_cube(bm, size=1.0)
        Mx = (Matrix.Translation((piv[0], piv[1], 0)) @ Matrix.Rotation(math.radians(ang), 4, "Z")
              @ Matrix.Translation(((r0 + r1) / 2, 0, z)) @ Matrix.Diagonal((r1 - r0, wid, 0.0005, 1)))
        bmesh.ops.transform(bm, matrix=Mx, verts=res["verts"])
    return lib.obj_from_bm(name, bm, mat=mat, smooth=None)


def _label(name, txt, x, y, size, mat="decal_white"):
    t = _text(name, txt, size, mat)
    t.data.transform(Matrix.Translation((x, y, 0.00185)))
    return t


def _gauge(key, label, parent, u, v, r, depth, info, face_extra, needles):
    """Round instrument in a fascia hole. needles = [(pivot x, pivot y, angle deg, length)]."""
    a = Asm(key, label, G, parent=parent, out=(1, 0, 0.1), info=info)
    M = M_D @ Matrix.Translation((u, v, FAS_T))
    can = lib.cyl(key + "_can", (0, 0, -depth), (0, 0, -0.0005), r - 0.003, seg=40, edge=0.002,
                  mat="zinc")
    term = _heads(key + "_terminals", [(dx, 0.3 * r, -depth) for dx in (-0.4 * r, 0, 0.4 * r)],
                  axis=(0, 0, -1), r=0.003, h=0.007, mat="brass")
    _T(lib.join(key + "_body", [can, term], asm=a), M)
    _T(lib.lathe(key + "_bezel", [(r - 0.0035, 0.0), (r + 0.004, 0.0), (r + 0.004, 0.004),
                                  (r + 0.001, 0.0075), (r - 0.0035, 0.0075)],
                 axis=(0, 0, 1), seg=64, closed=True, mat="int_fascia", smooth=50, asm=a), M)
    _T(lib.lathe(key + "_trim", [(r - 0.005, 0.002), (r - 0.0035, 0.002), (r - 0.0035, 0.0068),
                                 (r - 0.005, 0.0055)], axis=(0, 0, 1), seg=64, closed=True,
                 mat="chrome", smooth=50, asm=a), M)
    face = lib.cyl(key + "_dial", (0, 0, 0.0), (0, 0, 0.0016), r - 0.004, seg=64, mat="dial_face")
    _T(lib.join(key + "_face", [face] + face_extra, asm=a), M)
    for i, (px, py, ang, L) in enumerate(needles):
        nd = lib.prism(f"{key}_needle_{i}_blade", [(-0.18 * L, -0.0012), (L, -0.0004), (L, 0.0004),
                                                   (-0.18 * L, 0.0012)], "XY", 0.0030, 0.0037,
                       mat="int_needle", bevel=0.0)
        hub = lib.cyl(f"{key}_needle_{i}_hub", (0, 0, 0.0016), (0, 0, 0.0046), max(0.0032, L * 0.13),
                      seg=20, edge=0.0006, mat="plastic_black")
        nj = lib.join(f"{key}_needle_{i}" if len(needles) > 1 else key + "_needle", [nd, hub], asm=a)
        _T(nj, M @ Matrix.Translation((px, py, 0)) @ Matrix.Rotation(math.radians(ang), 4, "Z"))
    _T(lib.cyl(key + "_glass", (0, 0, 0.0054), (0, 0, 0.0066), r - 0.0036, seg=64, mat="glass",
               asm=a), M)
    return a


def _instrument_panel():
    ip = Asm("int_instrument_panel", "Instrument cluster", G, out=(1, 0, 0.15), info={
        "Instruments": "speedometer and four-in-one combination gauge",
        "Location": "centre of the dash",
    })
    rh = G_R - 0.0015
    lamps_v = (G_V + 0.030, G_V, G_V - 0.030)
    lu = (SP_U + CG_U) / 2
    holes = [lib.circle2d(SP_U, G_V, rh, 56), lib.circle2d(CG_U, G_V, rh, 56)]
    holes += [lib.circle2d(lu, v, 0.0062, 16) for v in lamps_v]
    _dprism("ip_fascia", lib.rect2d(CL_U0, CL_U1, CL_V0, CL_V1, 0.014), 0.0, FAS_T, holes=holes,
            mat="int_fascia", bevel=0.0008, bevel_seg=1, asm=ip)
    # sheet-metal housing behind the fascia, open at the front
    hu0, hu1, hv0, hv1, hw = CL_U0 + 0.014, CL_U1 - 0.014, CL_V0 + 0.014, CL_V1 - 0.014, -0.054
    walls = lib.prism("ip_housing_walls", lib.rect2d(hu0, hu1, hv0, hv1, 0.008), "XY", hw, -0.0002,
                      holes=[lib.rect2d(hu0 + 0.0015, hu1 - 0.0015, hv0 + 0.0015, hv1 - 0.0015, 0.0065)],
                      mat="zinc", bevel=0.0)
    back = lib.prism("ip_housing_back", lib.rect2d(hu0, hu1, hv0, hv1, 0.008), "XY", hw, hw + 0.0015,
                     mat="zinc", bevel=0.0)
    _T(lib.join("ip_housing", [walls, back], asm=ip), M_D)
    _T(_heads("ip_screws", [(uu, vv, FAS_T) for uu in (CL_U0 + 0.009, CL_U1 - 0.009)
                            for vv in (CL_V0 + 0.012, CL_V1 - 0.012)], r=0.0036, h=0.0018,
              mat="chrome", asm=ip), M_D)

    # speedometer: 0-100 mph over 270 degrees -------------------------------------------------------------
    r = G_R
    rr = r - 0.004
    extra = [_tick_marks("speedo_major", rr * 0.80, rr * 0.95, [225 - 27 * i for i in range(11)], 0.0016),
             _tick_marks("speedo_minor", rr * 0.87, rr * 0.95, [225 - 13.5 - 27 * i for i in range(10)],
                         0.0009)]
    for i in range(11):
        ang = math.radians(225 - 27 * i)
        extra.append(_label("speedo_num", str(10 * i), rr * 0.62 * math.cos(ang), rr * 0.62 * math.sin(ang),
                            0.0064))
    extra.append(_label("speedo_mph", "MPH", 0.0, 0.0175, 0.0042))
    extra.append(lib.box("speedo_odo", -0.016, 0.016, -0.027, -0.018, 0.0014, 0.0021,
                         mat="plastic_grey", bevel=0.0))
    extra.append(_boxes("speedo_odo_digits", [(-0.014 + 0.0058 * i, -0.014 + 0.0058 * i + 0.0036,
                                               -0.0255, -0.0195, 0.0019, 0.0024) for i in range(5)],
                        mat="decal_white"))
    _gauge("int_ip_speedo", "Speedometer", ip, SP_U, G_V, r, 0.046,
           {"Scale": "miles per hour", "Drive": "flexible cable from the transfer case",
            "Odometer": "total distance"}, extra, [(0.0, 0.0, 225, rr * 0.86)])

    # combination gauge: four small movements in one dial -------------------------------------------------
    extra, needles = [], []
    subs = (("FUEL", -0.023, 0.007, 1, 0.70, ("E", "F")), ("TEMP", 0.023, 0.007, 1, 0.42, ("C", "H")),
            ("OIL", -0.023, -0.007, -1, 0.50, None), ("AMP", 0.023, -0.007, -1, 0.50, ("-", "+")))
    for name, px, py, sg, at, ends in subs:
        a0, a1 = (135, 45) if sg > 0 else (225, 315)
        angs = [a0 + (a1 - a0) * i / 4 for i in range(5)]
        extra.append(_tick_marks(f"combo_{name}_ticks", 0.0195, 0.0240, angs, 0.0011, piv=(px, py)))
        extra.append(_tick_marks(f"combo_{name}_arc", 0.0238, 0.0246,
                                 [a0 + (a1 - a0) * i / 24 for i in range(25)], 0.0018, piv=(px, py)))
        extra.append(_label(f"combo_{name}_txt", name, px, py + sg * 0.0122, 0.0036))
        if ends:
            for txt, ang in zip(ends, (a0, a1)):
                ar = math.radians(ang + (8 if (ang in (135, 315)) else -8))
                extra.append(_label(f"combo_{name}_end", txt, px + 0.0160 * math.cos(ar),
                                    py + 0.0160 * math.sin(ar), 0.0032))
        needles.append((px, py, a0 + (a1 - a0) * at, 0.0215))
    _gauge("int_ip_combo", "Combination gauge", ip, CG_U, G_V, r, 0.046,
           {"Gauges": "fuel, water temperature, oil pressure, ammeter"}, extra, needles)

    # indicator lamps between the dials -----------------------------------------------------------------
    il = Asm("int_ip_lamps", "Indicator lamps", G, parent=ip, out=(1, 0, 0.1))
    _dbox("ip_lamp_holder", lu - 0.0058, lu + 0.0058, lamps_v[2] - 0.0058, lamps_v[0] + 0.0058, -0.028,
          0.0, mat="plastic_black", bevel=0.0, asm=il)
    lens = []
    for v, m in zip(lamps_v, ("int_lamp_green", "int_lamp_blue", "int_lamp_red")):
        lens.append(lib.lathe("ip_lamp_lens", [(0.0, 0.0005), (0.0056, 0.0005), (0.0056, 0.0030),
                                               (0.0072, 0.0030), (0.0072, 0.0042), (0.004, 0.0056),
                                               (0.0, 0.0060)], origin=(lu, v, 0), axis=(0, 0, 1),
                              seg=16, mat=m))
    _T(lib.join("ip_lamp_lenses", lens, asm=il), M_D)


# ----------------------------------------------------------------------------------------
# steering wheel and column
# ----------------------------------------------------------------------------------------
def _steering():
    co = Asm("int_steering_column", "Steering column", G, out=tuple(COL_A * 0.8 + Vector((0, 0, 0.3))),
             info={"Construction": "shaft in a tube, clamped under the dash",
                   "Switches": "turn-signal stalk and ignition lock"})
    s_tube0, s_tube1 = 0.032, COL_LEN - 0.118
    _T(lib.ring("column_tube", (0, 0, s_tube0), (0, 0, s_tube1), 0.0210, 0.0180, seg=28,
                mat=BLK, asm=co), M_COL)
    shaft = lib.cyl("column_shaft_bar", (0, 0, -0.015), (0, 0, COL_LEN - 0.030), 0.0095, seg=20,
                    mat="steel")
    # the shaft ends in the firewall hole, flush on the end face of the universal-joint yoke that
    # axles.py brings up to P_STEER_COLUMN_FIREWALL along the spec's column line
    w_spec = (Vector(S.P_STEERING_WHEEL) - COL_B).normalized()
    lib.boolean_cut(_T(shaft, M_COL), [_T(lib.box("cut", -0.05, 0.05, -0.05, 0.05, -0.10, 0.0, bevel=0.0),
                                          _frame(COL_B, (0, 1, 0), w_spec))])
    _T(shaft, M_COL.inverted())
    thr = lib.cyl("column_shaft_thread", (0, 0, COL_LEN - 0.030), (0, 0, COL_LEN - 0.012), 0.0065,
                  seg=16, mat="steel")
    _T(lib.join("column_shaft", [shaft, thr], asm=co), M_COL)

    # plate on the firewall with an oblique socket for the tube ------------------------------------
    fp = Asm("int_column_firewall_plate", "Column firewall plate", G, parent=co, out=(1, 0, 0))
    pc = _col_pt((X_FW + 0.002 - COL_B.x) / COL_A.x)
    plate = lib.prism("column_plate_sheet", lib.rect2d(COL_B.y - 0.056, COL_B.y + 0.056, pc.z - 0.062,
                                                       pc.z + 0.068, 0.012), "YZ", X_FW, X_FW + 0.004,
                      holes=[_ellipse2d(COL_B.y, pc.z, 0.0175, 0.0175 / COL_A.x + 0.003)],
                      mat=BLK, bevel=0.001)
    cup = _T(lib.ring("column_plate_cup", (0, 0, -0.030), (0, 0, 0.058), 0.0265, 0.0214, seg=28,
                      mat=BLK), M_COL)
    lib.boolean_cut(cup, [lib.box("cut", 0.45, X_FW + 0.0035, COL_B.y - 0.1, COL_B.y + 0.1, 0.70, 1.00,
                                  bevel=0.0)])
    lib.join("column_plate", [plate, cup], asm=fp)
    _T(lib.ring("column_plate_seal", (0, 0, 0.058), (0, 0, 0.066), 0.0290, 0.0212, seg=28,
                mat="rubber", asm=fp), M_COL)
    _heads("column_plate_bolts", [(X_FW + 0.004, COL_B.y + sy * 0.044, pc.z + dz) for sy in (-1, 1)
                                  for dz in (-0.050, 0.056)], axis=(1, 0, 0), r=0.006, h=0.004,
           hexa=True, asm=fp)

    # clamp under the dash ----------------------------------------------------------------------------
    cl = Asm("int_column_clamp", "Column dash clamp", G, parent=co, out=(0, 0, -1),
             info={"Location": "in the notch of the dash lower edge"})
    s_c = (0.972 - COL_B.z) / COL_A.z
    strap = _T(lib.prism("column_clamp_strap",
                         lib.arc2d(0, 0, 0.0245, 180, 360, 14) + lib.arc2d(0, 0, 0.0215, 360, 180, 14),
                         "XY", s_c - 0.011, s_c + 0.011, mat=BLK, bevel=0.0006), M_COL)
    c = _col_pt(s_c)
    ears = [lib.box(f"column_clamp_ear_{i}", c.x - 0.011, c.x + 0.011, min(ya, yb), max(ya, yb),
                    DASH_Z0 - 0.006, DASH_Z0 - 0.0003, mat=BLK, bevel=0.0008)
            for i, (ya, yb) in enumerate(((COL_B.y - 0.066, COL_B.y - 0.0215),
                                          (COL_B.y + 0.0215, COL_B.y + 0.066)))]
    lib.join("column_clamp", [strap] + ears, asm=cl)
    _heads("column_clamp_bolts", [(c.x, COL_B.y + sy * 0.053, DASH_Z0 - 0.006) for sy in (-1, 1)],
           axis=(0, 0, -1), r=0.006, h=0.004, hexa=True, asm=cl)

    # switch housing with the turn-signal stalk ------------------------------------------------------
    s0 = s_tube1
    sw = Asm("int_column_switch", "Turn-signal switch", G, parent=co, out=tuple(COL_A),
             info={"Stalk": "direction indicators"})
    _T(lib.lathe("column_switch_housing", [(0.0215, s0), (0.034, s0 + 0.008), (0.037, s0 + 0.030),
                                           (0.037, s0 + 0.058), (0.031, s0 + 0.066),
                                           (0.0105, s0 + 0.066), (0.0105, s0)],
                 axis=(0, 0, 1), seg=36, closed=True, mat="int_fascia", smooth=50, asm=sw), M_COL)
    ss = s0 + 0.040
    arm = lib.tube("column_stalk_arm", [(-0.034, 0.004, ss), (-0.085, 0.008, ss + 0.008),
                                        (-0.135, 0.010, ss + 0.014)], 0.0038, seg=12, mat="chrome")
    tip = lib.lathe("column_stalk_knob", [(0.0, 0.0), (0.006, 0.001), (0.0085, 0.010), (0.0085, 0.026),
                                          (0.006, 0.032), (0.0, 0.033)], origin=(-0.132, 0.0098, ss + 0.0136),
                    axis=(-0.99, 0.02, 0.12), seg=18, mat="int_knob")
    _T(lib.join("column_stalk", [arm, tip], asm=sw), M_COL)

    ig = Asm("int_ignition_switch", "Ignition switch", G, parent=co, out=(0, 0.8, 0.3),
             info={"Location": "on the steering column", "Functions": "ignition, starter, steering lock"})
    p0 = Vector((0.030, -0.014, s0 + 0.026))
    p1 = Vector((0.072, -0.034, s0 + 0.040))
    dd = (p1 - p0).normalized()
    _T(lib.cyl("ignition_barrel", p0, p1, 0.0150, seg=24, edge=0.002, mat="int_fascia", asm=ig), M_COL)
    _T(lib.ring("ignition_face", p1, p1 + dd * 0.003, 0.0125, 0.0035, seg=24, mat="chrome", asm=ig),
       M_COL)
    key_b = _sweep("ignition_key_blade", [p1, p1 + dd * 0.020], 0.007, 0.002, wdir=(0, 1, 0), mat="steel")
    key_h = _sweep("ignition_key_head", [p1 + dd * 0.018, p1 + dd * 0.042], 0.022, 0.0045,
                   wdir=(0, 1, 0), mat="plastic_black", bevel=0.002)
    _T(lib.join("ignition_key", [key_b, key_h], asm=ig), M_COL)

    # steering wheel ---------------------------------------------------------------------------------
    wh = Asm("int_steering_wheel", "Steering wheel", G, out=tuple(COL_A), info={
        "Type": "three-spoke, thin hard rim",
        "Fixing": "splined to the shaft, single nut",
    })
    Rr, rr = 0.210 - 0.0115, 0.0115
    prof = [(Rr + rr * math.cos(2 * math.pi * i / 16), rr * math.sin(2 * math.pi * i / 16))
            for i in range(16)]
    _T(lib.lathe("wheel_rim", prof, axis=(0, 0, 1), seg=96, closed=True, mat="int_knob", smooth=60,
                 asm=wh), M_WHEEL)
    obs = [lib.lathe("wheel_hub", [(0.0105, -0.052), (0.030, -0.052), (0.037, -0.046), (0.046, -0.024),
                                   (0.046, -0.016), (0.0105, -0.016)], axis=(0, 0, 1), seg=36,
                     closed=True, mat="int_fascia")]
    for i, ang in enumerate((0, 180, 270)):
        ca, sa = math.cos(math.radians(ang)), math.sin(math.radians(ang))
        pts = [(ca * 0.034, sa * 0.034, -0.034), (ca * 0.090, sa * 0.090, -0.026),
               (ca * 0.150, sa * 0.150, -0.010), (ca * 0.196, sa * 0.196, -0.002)]
        obs.append(_sweep(f"wheel_spoke_{i}", pts, lambda t: 0.036 - 0.012 * t, 0.0085,
                          wdir=(-sa, ca, 0), fillet=0.05, ell=14, mat="int_fascia", smooth=60))
    _T(lib.join("wheel_spider", obs, asm=wh), M_WHEEL)
    _T(_heads("wheel_nut", [(0, 0, -0.016)], r=0.0115, h=0.007, hexa=True, asm=wh), M_WHEEL)
    hb = Asm("int_horn_button", "Horn button", G, parent=wh, out=tuple(COL_A))
    btn = lib.lathe("horn_button_cap", [(0.0, -0.0025), (0.030, -0.0025), (0.038, -0.004), (0.042, -0.010),
                                        (0.042, -0.016), (0.039, -0.016), (0.039, -0.010),
                                        (0.030, -0.0055), (0.0, -0.0055)], axis=(0, 0, 1), seg=40,
                    mat="int_knob", smooth=50)
    txt = _text("horn_button_txt", "TOYOTA", 0.0085, "decal_white")
    txt.data.transform(Matrix.Translation((0, 0, -0.00245)))
    _T(lib.join("horn_button", [btn, txt], asm=hb), M_WHEEL)
    _T(lib.ring("horn_button_ring", (0, 0, -0.0160), (0, 0, -0.0130), 0.0445, 0.0422, seg=40,
                mat="chrome", asm=hb), M_WHEEL)


# ----------------------------------------------------------------------------------------
# pedals
# ----------------------------------------------------------------------------------------
PED_X, PED_Z = 0.648, 1.095                    # pedal shaft axis
PED_ARM = [(PED_X, PED_Z), (0.656, 1.020), (0.680, 0.940), (0.735, 0.865), (0.792, 0.826)]
Z_ROD = 1.020                                  # height of both master-cylinder pushrods


def _pad_rubber(key, Mp, w, h, asm):
    pad = _pad(key + "_pad_body", w, h, 0.010, 0.004, mat="rubber", k=2, n=(2, 2, 1),
               offset=(0, 0, -0.007))
    nr = max(3, int(h / 0.012))
    ridges = _boxes(key + "_pad_ridges",
                    [(-w / 2 + 0.004, w / 2 - 0.004, -h / 2 + 0.006 + i * (h - 0.012) / nr,
                      -h / 2 + 0.006 + i * (h - 0.012) / nr + 0.005, 0.002, 0.0052)
                     for i in range(nr + 1)], mat="rubber")
    return _T(lib.join(key + "_pad", [pad, ridges], asm=asm), Mp)


def _pushrod(key, y, x_arm, asm):
    rod = lib.cyl(key + "_rod_bar", (x_arm, y, Z_ROD), (X_FW - 0.001, y, Z_ROD), 0.0048, seg=14,
                  mat="zinc")
    clv = lib.box(key + "_rod_clevis", x_arm - 0.007, x_arm + 0.009, y - 0.0085, y + 0.0085,
                  Z_ROD - 0.008, Z_ROD + 0.008, mat="zinc", bevel=0.0015)
    lib.join(key + "_pushrod", [rod, clv], asm=asm)
    lib.lathe(key + "_boot", [(0.0055, 0.030), (0.0100, 0.026), (0.0200, 0.006), (0.0220, 0.0),
                              (0.0055, 0.0)], origin=(X_FW, y, Z_ROD), axis=(1, 0, 0), seg=24,
              closed=True, mat="rubber", smooth=50, asm=asm)


def _hung_pedal(key, label, parent, y_arm, y_pad, info):
    a = Asm(key, label, G, parent=parent, out=(1, 0, -0.2), info=info)
    line = _smooth2d(PED_ARM, 0.05)
    arm = lib.prism(key + "_arm_bar", _strip2d(line, 0.022, 0.015), "XZ", y_arm - 0.004, y_arm + 0.004,
                    mat=BLK, bevel=0.0012, bevel_seg=1)
    boss = lib.ring(key + "_arm_boss", (PED_X, y_arm - 0.012, PED_Z), (PED_X, y_arm + 0.012, PED_Z),
                    0.0135, 0.0082, seg=24, mat=BLK)
    pad_n = Vector((0.80, 0, 0.60)).normalized()
    pad_c = Vector((PED_ARM[-1][0], y_pad, PED_ARM[-1][1])) + pad_n * 0.010
    Mp = _frame(pad_c, (0, 1, 0), pad_n)
    plate = _T(lib.box(key + "_arm_plate", -0.030, 0.030, -0.023, 0.023, -0.0105, -0.0065, mat=BLK,
                       bevel=0.001), Mp)
    pin = lib.cyl(key + "_arm_pin", (0.659, y_arm, 1.046), (0.659, y_arm + 0.019, 1.046), 0.003,
                  seg=10, mat=BLK)
    lib.join(key + "_arm", [arm, boss, plate, pin], asm=a)
    _pad_rubber(key, Mp, 0.066, 0.052, a)
    lib.spring(key + "_spring", (X_FW + 0.004, y_arm + 0.014, 1.060), 0.0045, 0.0010, 0.048,
               turns=14, seg=6, per_turn=10, axis=(1, 0, -0.27), mat="steel", asm=a)
    return a


def _pedals():
    pd = Asm("int_pedals", "Pedal assembly", G, out=(1, 0, -0.2), info={
        "Layout": "pendant clutch and brake pedals on one shaft",
        "Brakes": "hydraulic, vacuum booster",
        "Clutch": "hydraulic",
    })
    yb, yc_arm, yc_lev = S.P_BRAKE_BOOSTER[1], -0.585, S.P_CLUTCH_MASTER[1]
    y0, y1 = -0.622, yc_lev + 0.030
    back = lib.box("pedal_bracket_back", X_FW, X_FW + 0.003, y0, y1, 1.045, 1.150, mat=BLK,
                   bevel=0.001)
    cheek = lib.fillet2d([(X_FW + 0.003, 1.050), (X_FW + 0.003, 1.146), (PED_X + 0.006, 1.116),
                          (PED_X + 0.018, PED_Z), (PED_X + 0.006, 1.074)], 0.006)
    obs = [back]
    for i, y in enumerate((y0, y1 - 0.003)):
        obs.append(lib.prism(f"pedal_bracket_cheek_{i}", cheek, "XZ", y, y + 0.003, mat=BLK,
                             bevel=0.0008))
    lib.join("pedal_bracket", obs, asm=pd)
    lib.cyl("pedal_shaft", (PED_X, y0 - 0.006, PED_Z), (PED_X, y1 + 0.006, PED_Z), 0.0080, seg=16,
            edge=0.001, mat="zinc", asm=pd)
    _heads("pedal_bracket_bolts", [(X_FW + 0.003, y, z) for y in (y0 + 0.03, -0.52, -0.33, y1 - 0.03)
                                   for z in (1.138,)], axis=(1, 0, 0), r=0.006, h=0.004, hexa=True,
           asm=pd)
    sw = lib.cyl("stop_lamp_switch_body", (X_FW + 0.003, yb - 0.020, 1.062), (0.636, yb - 0.020, 1.062),
                 0.0065, seg=14, mat="plastic_black")
    pl = lib.cyl("stop_lamp_switch_plunger", (0.636, yb - 0.020, 1.062), (0.6415, yb - 0.020, 1.062),
                 0.0025, seg=10, mat="steel")
    lib.join("stop_lamp_switch", [sw, pl], asm=pd)

    br = _hung_pedal("int_pedal_brake", "Brake pedal", pd, yb, yb - 0.010, {})
    # tab on the arm that works the stop-lamp switch
    lib.box("int_pedal_brake_tab", 0.6415, 0.6445, yb - 0.030, yb - 0.004, 1.052, 1.072, mat=BLK,
            bevel=0.0006, asm=br)
    _pushrod("int_pedal_brake", yb, 0.656, br)

    cp = _hung_pedal("int_pedal_clutch", "Clutch pedal", pd, yc_arm, yc_arm - 0.015, {
        "Linkage": "cross shaft to the master cylinder",
    })
    lever = lib.prism("int_pedal_clutch_lever_bar", _strip2d([(PED_X, PED_Z), (0.652, 1.055), (0.656, Z_ROD - 0.006)],
                                                             0.022, 0.016), "XZ", yc_lev - 0.004,
                      yc_lev + 0.004, mat=BLK, bevel=0.0012, bevel_seg=1)
    lboss = lib.ring("int_pedal_clutch_lever_boss", (PED_X, yc_lev - 0.012, PED_Z), (PED_X, yc_lev + 0.012, PED_Z),
                     0.0135, 0.0082, seg=24, mat=BLK)
    lib.join("int_pedal_clutch_lever", [lever, lboss], asm=cp)
    _pushrod("int_pedal_clutch", yc_lev, 0.656, cp)

    # accelerator: pendant lever on its own bracket, push rod through the firewall --------------------
    ya = -0.295
    ac = Asm("int_pedal_accel", "Accelerator pedal", G, parent=pd, out=(1, 0, -0.2),
             info={"Linkage": "rod through the firewall to the carburettor"})
    apx, apz = 0.640, 0.958
    aline = [(apx, apz), (0.648, 0.905), (0.690, 0.855), (0.750, 0.818), (0.790, 0.802)]
    obs = [lib.box("accel_bracket_back", X_FW, X_FW + 0.003, ya - 0.024, ya + 0.024, 0.930, 0.986,
                   mat=BLK, bevel=0.001)]
    ck = lib.fillet2d([(X_FW + 0.003, 0.934), (X_FW + 0.003, 0.982), (apx + 0.004, 0.972),
                       (apx + 0.012, apz), (apx + 0.004, 0.944)], 0.005)
    for i, dy in enumerate((-0.012, 0.009)):
        obs.append(lib.prism(f"accel_bracket_cheek_{i}", ck, "XZ", ya + dy, ya + dy + 0.003, mat=BLK,
                             bevel=0.0008))
    lib.join("accel_bracket", obs, asm=ac)
    lib.cyl("accel_pivot", (apx, ya - 0.016, apz), (apx, ya + 0.016, apz), 0.0045, seg=12, edge=0.001,
            mat="zinc", asm=ac)
    arm = lib.prism("accel_arm_bar", _strip2d(_smooth2d(aline, 0.04), 0.016, 0.011), "XZ", ya - 0.003,
                    ya + 0.003, mat=BLK, bevel=0.001, bevel_seg=1)
    pad_n = Vector((0.72, 0, 0.69)).normalized()
    pad_c = Vector((aline[-1][0], ya, aline[-1][1])) + pad_n * 0.010
    Mp = _frame(pad_c, (0, 1, 0), pad_n)
    plate = _T(lib.box("accel_arm_plate", -0.019, 0.019, -0.040, 0.040, -0.0105, -0.0065, mat=BLK,
                       bevel=0.001), Mp)
    lib.join("accel_arm", [arm, plate], asm=ac)
    _pad_rubber("accel", Mp, 0.044, 0.088, ac)
    zr = 0.905
    rod = lib.cyl("accel_rod_bar", (0.648, ya + 0.008, zr), (X_FW + 0.0005, ya + 0.008, zr), 0.0035,
                  seg=12, mat="zinc")
    eye = lib.cyl("accel_rod_eye", (0.648, ya + 0.003, zr), (0.648, ya + 0.012, zr), 0.0060, seg=14,
                  mat="zinc")
    lib.join("accel_rod", [rod, eye], asm=ac)
    lib.ring("accel_rod_grommet", (X_FW, ya + 0.008, zr), (X_FW + 0.006, ya + 0.008, zr), 0.011,
             0.0038, seg=18, mat="rubber", asm=ac)


# ----------------------------------------------------------------------------------------
# parking brake: pull handle under the dash
# ----------------------------------------------------------------------------------------
def _handbrake():
    hb = Asm("int_handbrake", "Parking brake handle", G, out=(1, 0, -0.3), info={
        "Type": "pull handle under the dash",
        "Acts On": "drum brake on the transfer case output",
        "Operation": "cable",
    })
    A = Vector((0.640, Y_HB, 0.905))
    B = Vector((0.775, Y_HB, 0.965))
    d = (B - A).normalized()
    lib.ring("hb_guide_tube", A, B, 0.0110, 0.0068, seg=20, mat=BLK, asm=hb)
    # hanger from the dash lower edge and a stay to the firewall
    obs = [lib.box("hb_hanger_top", 0.700, XD, Y_HB - 0.026, Y_HB + 0.026, DASH_Z0 - 0.003,
                   DASH_Z0 - 0.0003, mat=BLK, bevel=0.0008)]
    hang = [(0.702, DASH_Z0 - 0.003), (0.720, DASH_Z0 - 0.003), (0.724, 0.930), (0.706, 0.922)]
    for i, dy in enumerate((-0.0145, 0.0115)):
        obs.append(lib.prism(f"hb_hanger_cheek_{i}", hang, "XZ", Y_HB + dy, Y_HB + dy + 0.003, mat=BLK,
                             bevel=0.0008))
    obs.append(lib.box("hb_stay", X_FW, A.x + 0.012, Y_HB + 0.0115, Y_HB + 0.0145, 0.893, 0.915,
                       mat=BLK, bevel=0.0008))
    obs.append(lib.box("hb_stay_foot", X_FW, X_FW + 0.003, Y_HB + 0.0115, Y_HB + 0.040, 0.889, 0.919,
                       mat=BLK, bevel=0.0008))
    lib.join("hb_bracket", obs, asm=hb)
    pts = [(0.711, Y_HB + sy * 0.021, DASH_Z0 - 0.003) for sy in (-1, 1)]
    bl = _heads("hb_bolts_a", pts, axis=(0, 0, -1), r=0.0055, h=0.004, hexa=True)
    bl2 = _heads("hb_bolts_b", [(X_FW + 0.003, Y_HB + 0.030, 0.904)], axis=(1, 0, 0), r=0.0055, h=0.004,
                 hexa=True)
    lib.join("hb_bolts", [bl, bl2], asm=hb)

    hd = Asm("int_handbrake_handle", "Pull handle and ratchet rod", G, parent=hb, out=tuple(d),
             info={"Release": "twist and push"})
    rod = lib.cyl("hb_rod_bar", A + d * 0.010, B + d * 0.046, 0.0060, seg=16, mat="zinc")
    teeth = lib.lathe("hb_rod_teeth", [(0.0060, 0.0)] + [p for i in range(8)
                                                         for p in ((0.0066, i * 0.005 + 0.001),
                                                                   (0.0060, i * 0.005 + 0.005))],
                      origin=B + d * 0.002, axis=d, seg=16, mat="zinc", smooth=None)
    lib.join("hb_rod", [rod, teeth], asm=hd)
    g = B + d * 0.050
    grip = lib.lathe("hb_grip", [(0.0, -0.050), (0.0105, -0.049), (0.0125, -0.040), (0.0110, -0.012),
                                 (0.0125, 0.0), (0.0110, 0.012), (0.0125, 0.040), (0.0105, 0.049),
                                 (0.0, 0.050)], origin=g, axis=(0, 1, 0), seg=24, mat="int_knob", smooth=50)
    hd.add(grip)

    cb = Asm("int_handbrake_cable", "Parking brake cable", G, parent=hb, out=(0.2, 0.5, 0.6),
             info={"Runs To": "the lever of the transfer-case drum brake"})
    w74 = _tun_wall(0.740) + 0.0058
    wg = _tun_wall(0.705) + 0.0058
    zt = TUN_ZT + 0.0058                                   # lying on the top of the tunnel
    G_ = HB_GROMMET
    E = HB_ABUTMENT
    path = [tuple(A + d * 0.006), tuple(A - d * 0.016), (0.628, Y_HB + 0.006, 0.876),
            (0.636, Y_HB + 0.050, zt), (0.636, 0.150, zt), (0.640, _tun_wall(zt) + 0.0058, zt),
            (0.660, w74, 0.780), (0.720, w74, 0.742), (0.830, w74, 0.740),
            (G_.x - 0.030, wg, 0.708), (G_.x - 0.004, wg + 0.001, 0.701),
            (G_.x + 0.003, G_.y - 0.0100, 0.699),          # through the wall
            # down through the floor opening ahead of the transfer case, then back under the floor
            # beside the case
            (G_.x + 0.025, 0.2030, 0.672), (G_.x + 0.055, 0.2050, 0.640), (0.990, E.y, 0.622),
            (E.x - 0.060, E.y, E.z), (E.x - 0.0002, E.y, E.z)]
    lib.tube("hb_cable_sheath", path, 0.0045, seg=12, fillet=0.030, fillet_n=6, mat="rubber_hose",
             asm=cb)
    gd = (Vector(path[11]) - Vector(path[10])).normalized()
    lib.lathe("hb_cable_grommet", [(0.0046, -0.016), (0.0075, -0.014), (0.0090, -0.004), (0.0125, -0.002),
                                   (0.0125, 0.001), (0.0046, 0.004)], origin=G_, axis=gd,
              seg=18, closed=True, mat="rubber", smooth=50, asm=cb)
    lib.ring("hb_cable_ferrule", A - d * 0.010, A + d * 0.004, 0.0068, 0.0046, seg=14, mat="zinc", asm=cb)
    # far end: ferrule against the abutment on the transfer case, inner wire on to the lever's clevis
    end = [lib.ring("hb_cable_end_ferrule", (E.x - 0.014, E.y, E.z), (E.x - 0.0002, E.y, E.z), 0.0064, 0.0046,
                    seg=14, mat="zinc"),
           lib.cyl("hb_cable_wire", (E.x - 0.004, E.y, E.z), (HB_CLEVIS_X - 0.0003, E.y, E.z), 0.0014,
                   seg=8, mat="steel")]
    lib.join("hb_cable_inner", end, asm=cb)
    clips = []
    for i, x in enumerate((0.740, 0.820)):
        clips.append(lib.ring(f"hb_cable_clip_{i}", (x - 0.006, w74, 0.741), (x + 0.006, w74, 0.741),
                              0.0062, 0.0046, seg=14, mat="zinc"))
        clips.append(lib.box(f"hb_cable_clip_tab_{i}", x - 0.006, x + 0.006, w74 - 0.0056,
                             w74 - 0.002, 0.741, 0.760, mat="zinc", bevel=0.0005))
    lib.join("hb_cable_clips", clips, asm=cb)


# ----------------------------------------------------------------------------------------
# heater
# ----------------------------------------------------------------------------------------
def _heater():
    ht = Asm("int_heater", "Heater", G, out=(0.8, 0.3, -0.4), info={
        "Type": "hot-water heater with electric blower",
        "Location": "under the dash, passenger side",
    })
    x0, x1, y0, y1, z0, z1 = 0.628, 0.785, 0.300, 0.566, 0.775, 0.955
    case = lib.box("heater_case_box", x0, x1, y0, y1, z0, z1, mat=BLK, bevel=0.010, bevel_seg=3)
    cuts = [lib.box("cut", x1 - 0.022, x1 + 0.02, ya, ya + 0.095, 0.790, 0.842, bevel=0.0)
            for ya in (0.318, 0.448)]
    cuts.append(lib.cyl("cut", (0.705, y1 - 0.004, 0.868), (0.705, y1 + 0.01, 0.868), 0.060, seg=32))
    lib.boolean_cut(case, cuts)
    by, bz, bx = y1, 0.868, 0.705
    scroll = lib.ring("heater_scroll", (bx, by - 0.002, bz), (bx, by + 0.075, bz), 0.074, 0.068, seg=40,
                      mat=BLK)
    feet = [lib.box(f"heater_foot_{i}", X_FW, x0 + 0.004, yy - 0.018, yy + 0.018, 0.925, 0.929,
                    mat=BLK, bevel=0.0008) for i, yy in enumerate((0.36, 0.52))]
    feet += [lib.box(f"heater_foot_up_{i}", X_FW, X_FW + 0.003, yy - 0.018, yy + 0.018, 0.929, 0.965,
                     mat=BLK, bevel=0.0008) for i, yy in enumerate((0.36, 0.52))]
    stubs = [lib.ring(f"heater_stub_{i}", (xx, y0 - 0.012, 0.930), (xx, y0 + 0.002, 0.930), 0.0105,
                      0.0082, seg=16, mat="brass") for i, xx in enumerate((0.655, 0.700))]
    necks = [lib.ring(f"heater_neck_{i}", (0.652, yy, z1 - 0.002), (0.652, yy, z1 + 0.014), 0.0185,
                      0.0165, seg=24, mat=BLK) for i, yy in enumerate((0.330, 0.420))]
    lib.join("heater_case", [case, scroll] + feet + stubs + necks, asm=ht)
    _heads("heater_bolts", [(X_FW + 0.003, yy, 0.950) for yy in (0.36, 0.52)], axis=(1, 0, 0),
           r=0.0055, h=0.004, hexa=True, asm=ht)
    flaps = []
    for i, ya in enumerate((0.318, 0.448)):
        f = lib.box(f"heater_flap_{i}", x1 - 0.0185, x1 - 0.0165, ya + 0.003, ya + 0.092, 0.793, 0.839,
                    mat="zinc", bevel=0.0, rot=("Y", 22))
        flaps.append(f)
    lib.join("heater_outlet_flaps", flaps, asm=ht)

    bl = Asm("int_heater_blower", "Blower motor and fan", G, parent=ht, out=(0, 1, 0),
             info={"Fan": "centrifugal, in the housing at the end of the heater"})
    motor = lib.cyl("blower_motor_can", (bx, by + 0.050, bz), (bx, by + 0.126, bz), 0.034, seg=28,
                    edge=0.004, mat="zinc")
    flange = lib.cyl("blower_motor_flange", (bx, by + 0.075, bz), (bx, by + 0.078, bz), 0.0745, seg=40,
                     mat=BLK)
    lib.join("blower_motor", [motor, flange], asm=bl)
    bm = bmesh.new()
    for i in range(26):
        res = bmesh.ops.create_cube(bm, size=1.0)
        Mx = (Matrix.Rotation(2 * math.pi * i / 26, 4, "Z") @ Matrix.Translation((0.055, 0, 0.026))
              @ Matrix.Rotation(math.radians(28), 4, "Z") @ Matrix.Diagonal((0.012, 0.0012, 0.040, 1)))
        bmesh.ops.transform(bm, matrix=Mx, verts=res["verts"])
    blades = lib.obj_from_bm("blower_wheel_blades", bm, mat="zinc", smooth=None)
    r0 = lib.ring("blower_wheel_ring_a", (0, 0, 0.004), (0, 0, 0.007), 0.062, 0.048, seg=32, mat="zinc")
    r1 = lib.cyl("blower_wheel_disc", (0, 0, 0.045), (0, 0, 0.048), 0.062, seg=32, mat="zinc")
    wheel = lib.join("blower_wheel", [blades, r0, r1], asm=bl)
    _T(wheel, _frame((bx, by + 0.002, bz), (1, 0, 0), (0, 1, 0)))
    _heads("blower_screws", [(bx + 0.071 * math.cos(a), by + 0.078, bz + 0.071 * math.sin(a))
                             for a in (0.5, 2.07, 3.64, 5.21)], axis=(0, 1, 0), r=0.0035, h=0.002, asm=bl)

    # water pipes from the two firewall grommets ----------------------------------------------------
    pp = Asm("int_heater_pipes", "Heater water pipes", G, parent=ht, out=(0.6, -0.6, 0.3),
             info={"Circuit": "engine coolant, feed and return"})
    (fa, fb) = sorted(S.P_HEATER_FIREWALL, key=lambda p: -p[1])      # fa: the one nearer the heater
    lib.tube("heater_pipe_a", [(fa[0] + 0.001, fa[1], fa[2]), (0.626, fa[1], fa[2]),
                               (0.655, fa[1] + 0.002, 0.930), (0.655, y0 - 0.002, 0.930)],
             0.0080, seg=14, fillet=0.014, mat="copper", asm=pp)
    lib.tube("heater_pipe_b", [(fb[0] + 0.001, fb[1], fb[2]), (0.664, fb[1], fb[2]),
                               (0.700, fb[1] + 0.015, 0.930), (0.700, y0 - 0.002, 0.930)],
             0.0080, seg=14, fillet=0.018, mat="copper", asm=pp)
    gr = [lib.ring(f"heater_grommet_{i}", (X_FW - 0.0015, p[1], p[2]), (X_FW + 0.007, p[1], p[2]), 0.0165,
                   0.0082, seg=20, mat="rubber") for i, p in enumerate((fa, fb))]
    lib.join("heater_grommets", gr, asm=pp)

    # demister ducts up to the nozzles under the cowl ---------------------------------------------------
    for sn, nm, path, yn in (
            ("R", "right", [(0.652, 0.420, z1 + 0.004), (0.652, 0.420, 0.982), (0.630, 0.420, 1.010),
                            (0.630, 0.420, 1.182)], 0.420),
            ("L", "left", [(0.652, 0.330, z1 + 0.004), (0.652, 0.330, 0.975), (0.634, 0.285, 1.000),
                           (0.634, -0.075, 1.000), (0.634, -0.120, 1.035), (0.634, -0.120, 1.182)],
             -0.120)):
        du = Asm(f"int_heater_duct_{sn}", f"Demister duct, {nm}", G, parent=ht, out=(0.5, 0, 0.6),
                 info={"Purpose": "warm air to the windscreen"})
        lib.tube(f"heater_duct_{sn}_hose", path, 0.0195, seg=18, fillet=0.024, fillet_n=6,
                 mat="rubber_hose", asm=du)
        xn = path[-1][0]
        noz = [lib.prism(f"heater_nozzle_{sn}_body", [(yn - 0.024, 1.180), (yn + 0.024, 1.180),
                                                      (yn + 0.105, 1.206), (yn - 0.105, 1.206)], "YZ",
                         xn - 0.020, xn + 0.020, mat="plastic_black", bevel=0.003),
               lib.box(f"heater_nozzle_{sn}_tab", xn - 0.008, xn + 0.008, yn - 0.118, yn + 0.118, 1.2035,
                       1.2060, mat="plastic_black", bevel=0.0006)]
        lib.join(f"heater_nozzle_{sn}", noz, asm=du)


# ----------------------------------------------------------------------------------------
# roll bar
# ----------------------------------------------------------------------------------------
def _roll_bar():
    rb = Asm("int_roll_bar", "Roll bar", G, out=(0, 0, 1), info={
        "Construction": "steel tube hoop with two rear stays",
        "Padding": "foam sleeve over the top",
        "Fixing": "bolted to the floor and the wheel boxes",
    })
    zt = 1.800
    hoop_pts = [(X_RB, -Y_RB, ZF + 0.005), (X_RB, -Y_RB, zt), (X_RB, Y_RB, zt), (X_RB, Y_RB, ZF + 0.005)]
    obs = [lib.tube("roll_hoop_tube", hoop_pts, R_RB, seg=24, fillet=0.160, fillet_n=14, mat=BLK)]
    for sy in (-1, 1):
        obs.append(lib.box(f"roll_foot_{sy}", X_RB - 0.052, X_RB + 0.052, sy * Y_RB - 0.045,
                           sy * Y_RB + 0.045, ZF + 0.0004, ZF + 0.0054, mat=BLK, bevel=0.0015))
        obs.append(lib.prism(f"roll_gusset_{sy}", [(X_RB - 0.050, ZF + 0.005), (X_RB - R_RB + 0.002, ZF + 0.005),
                                                   (X_RB - R_RB + 0.002, ZF + 0.075)], "XZ",
                             sy * Y_RB - 0.002, sy * Y_RB + 0.002, mat=BLK, bevel=0.0006))
    lib.join("roll_hoop", obs, asm=rb)
    _heads("roll_foot_bolts", [(X_RB + dx, sy * Y_RB + dy, ZF + 0.0054) for sy in (-1, 1)
                               for dx in (-0.038, 0.038) for dy in (-0.032, 0.032)], r=0.0075, h=0.006,
           hexa=True, asm=rb)

    pa = Asm("int_roll_bar_pad", "Roll bar padding", G, parent=rb, out=(0, 0, 1),
             info={"Material": "foam under black vinyl"})
    zp = 1.555
    pts = [(X_RB, -Y_RB, zp), (X_RB, -Y_RB, zt), (X_RB, Y_RB, zt), (X_RB, Y_RB, zp)]
    pa.add(_sleeve("roll_pad", pts, 0.043, R_RB + 0.0008, 0.160, mat="int_foam"))

    for sy, sn, nm in ((-1, "L", "left"), (1, "R", "right")):
        st = Asm(f"int_roll_bar_stay_{sn}", f"Roll bar rear stay, {nm}", G, parent=rb,
                 out=(0.6, 0, 0.5), info={"Runs To": "the top of the wheel box"})
        top = Vector((X_RB + R_RB - 0.004, sy * Y_RB, 1.240))
        bot = Vector((1.925, sy * 0.640, 0.906))
        dd = (bot - top).normalized()
        obs = [lib.cyl(f"roll_stay_{sn}_tube", top, bot - dd * 0.004, 0.0170, seg=18, mat=BLK),
               lib.box(f"roll_stay_{sn}_foot", 1.882, 1.968, sy * 0.640 - 0.046, sy * 0.640 + 0.046,
                       0.9004, 0.9054, mat=BLK, bevel=0.0012),
               lib.ring(f"roll_stay_{sn}_clamp", (X_RB, sy * Y_RB, 1.215), (X_RB, sy * Y_RB, 1.265),
                        R_RB + 0.0045, R_RB + 0.0002, seg=24, mat=BLK)]
        lib.join(f"roll_stay_{sn}", obs, asm=st)
        _heads(f"roll_stay_{sn}_bolts", [(1.925 + dx, sy * 0.640 + dy, 0.9054)
                                         for dx, dy in ((-0.030, -0.032), (-0.030, 0.032),
                                                        (0.032, -0.032), (0.032, 0.032))],
               r=0.0065, h=0.005, hexa=True, asm=st)


# ----------------------------------------------------------------------------------------
# seat belts
# ----------------------------------------------------------------------------------------
def _buckle(key, M, asm):
    body = lib.box(key + "_case", -0.024, 0.024, -0.0095, 0.0095, 0.0, 0.056, mat="steel_brushed",
                   bevel=0.004)
    btn = lib.box(key + "_button", -0.015, 0.015, -0.0100, -0.0050, 0.014, 0.042,
                  mat="int_red", bevel=0.0015)
    return _T(lib.join(key, [body, btn], asm=asm), M)


def _belts():
    for sy, sn, nm in ((-1, "L", "Driver's"), (1, "R", "Front passenger")):
        a = Asm(f"int_belt_F{sn}", f"{nm} seat belt", G, out=(0.3, sy * 0.5, 0.6), info={
            "Type": "lap and shoulder belt",
            "Anchors": "floor and roll bar",
        })
        k = f"belt_F{sn}"
        yw = sy * (Y_RB - 0.006)
        up = Vector((X_RB - R_RB - 0.026, yw, 1.500))
        lo = Vector((1.600, sy * 0.690, ZF + 0.0064))
        tg = Vector((1.630, yw, 1.000))
        web = _sweep(k + "_webbing", [up + Vector((0, 0, -0.004)), up + Vector((-0.004, 0, -0.20)),
                                      tg, (1.615, sy * 0.682, 0.800), lo + Vector((0, 0, 0.010))],
                     0.046, 0.0014, wdir=(1, 0, 0), fillet=0.06, mat="int_webbing")
        a.add(web)
        t1 = _sweep(k + "_tongue_plate", [tg + Vector((0.0, -sy * 0.004, 0.012)),
                                          tg + Vector((-0.012, -sy * 0.006, -0.050))],
                    0.027, 0.003, wdir=(1, 0, 0), mat="steel", bevel=0.0008)
        t2 = _sweep(k + "_tongue_slide", [tg + Vector((0.001, -sy * 0.003, 0.026)),
                                          tg + Vector((-0.002, -sy * 0.003, -0.012))],
                    0.058, 0.007, wdir=(1, 0, 0), mat="steel_brushed", bevel=0.002)
        lib.join(k + "_tongue", [t1, t2], asm=a)
        # upper anchor: bracket bolted to the front of the roll-bar leg
        br = lib.prism(k + "_upper_plate", lib.rect2d(-0.032, 0.0, -0.020, 0.024, 0.008), "XZ", -0.002, 0.002,
                       holes=[lib.rect2d(-0.0275, -0.0045, -0.012, -0.004, 0.003)], mat="zinc",
                       bevel=0.0008)
        br.data.transform(Matrix.Translation((X_RB - R_RB + 0.0015, yw + sy * 0.003, 1.500)))
        bolt = _heads(k + "_upper_bolt", [(X_RB - R_RB - 0.0145, yw + sy * 0.001, 1.512)],
                      axis=(0, -sy, 0), r=0.008, h=0.006, hexa=True)
        lib.join(k + "_upper_anchor", [br, bolt], asm=a)
        an = lib.box(k + "_lower_plate", lo.x - 0.020, lo.x + 0.020, lo.y - 0.017, lo.y + 0.017,
                     ZF + 0.0004, ZF + 0.0044, mat="zinc", bevel=0.001)
        ab = _heads(k + "_lower_bolt", [(lo.x, lo.y, ZF + 0.0044)], r=0.009, h=0.007, hexa=True)
        lib.join(k + "_lower_anchor", [an, ab], asm=a)

        # buckle on a stiff strap, inboard of the seat
        bk = Asm(f"int_belt_F{sn}_buckle", "Belt buckle", G, parent=a, out=(0, -sy * 0.4, 1),
                 info={"Location": "inboard of the seat"})
        if sy < 0:
            base = Vector((1.440, -0.165, ZF + 0.0044))
            path = [base + Vector((0, 0, 0.004)), (1.434, -0.158, 0.800), (1.426, -0.1475, 0.952)]
        else:
            base = Vector((1.440, 0.092, ZF + 0.0044))
            path = [base + Vector((0, 0, 0.004)), (1.436, 0.094, 0.905), (1.432, 0.140, 0.928),
                    (1.428, 0.146, 0.966)]
        lib.join(k + "_buckle_strap", [_sweep(k + "_strap", path, 0.030, 0.006, wdir=(1, 0, 0),
                                              fillet=0.04, mat="int_webbing")], asm=bk)
        pl = lib.box(k + "_buckle_plate", base.x - 0.018, base.x + 0.018, base.y - 0.016, base.y + 0.016,
                     ZF + 0.0004, ZF + 0.0044, mat="zinc", bevel=0.001)
        pb = _heads(k + "_buckle_bolt", [(base.x, base.y, ZF + 0.0044)], r=0.009, h=0.007, hexa=True)
        lib.join(k + "_buckle_anchor", [pl, pb], asm=bk)
        e = Vector(path[-1])
        dd = (e - Vector(path[-2])).normalized()
        _buckle(k + "_buckle", _frame(e - dd * 0.004, (1, 0, 0), dd), bk)


# ----------------------------------------------------------------------------------------
# jump seats over the rear wheel boxes
# ----------------------------------------------------------------------------------------
def _jump_seats():
    x0, x1 = 2.030, 2.650
    xc = (x0 + x1) / 2
    zf = 0.955
    for sy, sn, nm in ((-1, "L", "left"), (1, "R", "right")):
        js = Asm(f"int_jump_seat_{sn}", f"Jump seat, {nm}", G, out=(0, -sy * 0.7, 0.6), info={
            "Type": "folding, facing inward",
            "Location": "over the rear wheel box",
            "Trim": "vinyl",
        })
        k = f"jump_{sn}"
        yi, yo = sy * 0.375, sy * 0.735
        ym = (yi + yo) / 2
        fr = Asm(f"int_jump_seat_{sn}_frame", "Jump seat frame", G, parent=js, out=(0, 0, -0.5),
                 info={"Construction": "steel tube, hinged on the body side"})
        loop = [Vector((xc + p.x, ym + p.y, zf)) for p in _loop_pts((x1 - x0) / 2, abs(yo - yi) / 2, 0.045, 0)]
        obs = [lib.tube(k + "_frame_loop", loop, 0.0105, seg=12, cap=False, mat=BLK)]
        for i, xx in enumerate((x0 + 0.20, x1 - 0.20)):
            obs.append(lib.cyl(f"{k}_frame_slat_{i}", (xx, yi, zf), (xx, yo, zf), 0.0075, seg=10, mat=BLK))
        obs.append(_boxes(k + "_frame_base", [(x0 + 0.03, x1 - 0.03, min(yi, yo) + 0.012, max(yi, yo) - 0.012,
                                               zf + 0.0075, zf + 0.0105)], mat=BLK))
        lib.join(k + "_frame", obs, asm=fr)
        _boxes(k + "_bumpers", [(xx - 0.016, xx + 0.016, sy * 0.640 - 0.016, sy * 0.640 + 0.016, 0.9003,
                                 zf - 0.0075) for xx in (x0 + 0.20, x1 - 0.20)], mat="rubber", asm=fr)
        hinge = []
        for i, xx in enumerate((x0 + 0.11, x1 - 0.11)):
            ya, yb = sorted((sy * 0.746, sy * 0.7755))        # on the body side
            hinge.append(lib.box(f"{k}_hinge_{i}", xx - 0.020, xx + 0.020, ya, yb, zf - 0.035, zf + 0.030,
                                 mat="zinc", bevel=0.0015))
            hinge.append(lib.cyl(f"{k}_hinge_pin_{i}", (xx - 0.024, sy * 0.7455, zf), (xx + 0.024, sy * 0.7455, zf),
                                 0.0050, seg=10, mat="zinc"))
        lib.join(k + "_hinges", hinge, asm=fr)

        lg = Asm(f"int_jump_seat_{sn}_leg", "Folding leg", G, parent=js, out=(0, -sy * 0.3, -1))
        zl = ZF + 0.0235
        yl = yi + sy * 0.012
        leg = lib.tube(k + "_leg_tube", [(x0 + 0.075, yl, zf - 0.0105), (x0 + 0.075, yl, zl), (x1 - 0.075, yl, zl),
                                         (x1 - 0.075, yl, zf - 0.0105)], 0.0090, seg=12, fillet=0.04, mat=BLK)
        lugs = [lib.box(f"{k}_leg_lug_{i}", xx - 0.013, xx + 0.013, yl - 0.0035, yl + 0.0035, zf - 0.030,
                        zf - 0.0100, mat=BLK, bevel=0.0008)
                for i, xx in enumerate((x0 + 0.075 - 0.022, x1 - 0.075 + 0.022))]
        lib.join(k + "_leg", [leg] + lugs, asm=lg)
        _boxes(k + "_leg_feet", [(xx - 0.020, xx + 0.020, yl - 0.012, yl + 0.012, Z_MAT_R + 0.0066, zl - 0.0088)
                                 for xx in (x0 + 0.22, x1 - 0.22)], mat="rubber", asm=lg)

        cu = Asm(f"int_jump_seat_{sn}_cushion", "Jump seat cushion", G, parent=js, out=(0, 0, 1),
                 info={"Trim": "vinyl"})
        obs = [_pad(k + "_cushion_body", x1 - x0 - 0.010, abs(yo - yi) - 0.012, 0.062, 0.022, crown=0.004,
                    k=4, n=(10, 5, 1))]
        obs.append(lib.tube(k + "_cushion_piping", _loop_pts((x1 - x0) / 2 - 0.0045, abs(yo - yi) / 2 - 0.0055,
                                                             0.022, 0.040), 0.003, seg=8, cap=False,
                            mat="int_vinyl"))
        _T(lib.join(k + "_cushion", obs, asm=cu), Matrix.Translation((xc, ym, zf + 0.0105)))

        bk = Asm(f"int_jump_seat_{sn}_back", "Jump seat backrest", G, parent=js, out=(0, -sy, 0.3),
                 info={"Trim": "vinyl"})
        Mb = _frame((xc, sy * 0.752, 1.112), (1, 0, 0), (0, -sy, 0))
        _pad(k + "_back_pad", x1 - x0 - 0.06, 0.140, 0.042, 0.018, M=Mb, crown=0.004, k=4, n=(10, 3, 1),
             asm=bk)
        ya, yb = sorted((sy * 0.752, sy * 0.7755))             # to the body side, under its top rail
        _boxes(k + "_back_brackets", [(xx - 0.015, xx + 0.015, ya, yb, 1.040, 1.186)
                                      for xx in (x0 + 0.14, x1 - 0.14)], mat=BLK, asm=bk)


# ----------------------------------------------------------------------------------------
# mirror, sun visors, tool kit
# ----------------------------------------------------------------------------------------
# body.py: the windscreen frame is 35 mm thick and leans back; its cab face is at
# X = 0.655 + (Z - 1.22) * RAKE, and the top bar of the frame runs from Z 1.724 to 1.760.
SCR_RAKE = (S.X_SCREEN_TOP - 0.620) / (S.Z_SCREEN_TOP - S.Z_COWL)
SCR_N = Vector((1.0, 0.0, -SCR_RAKE)).normalized()          # out of the frame's cab face


def _scr_face(y, z):
    return Vector((0.655 + (z - S.Z_COWL) * SCR_RAKE, y, z))


MIRROR_MOUNT = _scr_face(0.0, 1.742)           # middle of the top bar of the windscreen frame


def _mirror_visors():
    mi = Asm("int_mirror", "Interior mirror", G, out=(0.8, 0, -0.3), info={
        "Mounting": "on the top bar of the windscreen frame",
    })
    m = MIRROR_MOUNT
    Mf = _frame(m, (0, 1, 0), SCR_N)
    _T(lib.box("mirror_foot", -0.022, 0.022, -0.013, 0.013, 0.0, 0.006, mat="chrome", bevel=0.002,
               asm=mi), Mf)
    ball = Vector((0.806, 0.0, 1.708))
    stem = lib.tube("mirror_stem_rod", [tuple(m + SCR_N * 0.005), tuple(m + SCR_N * 0.016), tuple(ball)],
                    0.0045, seg=12, fillet=0.01, mat="chrome")
    bl = lib.sphere("mirror_stem_ball", ball, 0.0075, seg=16, rings=10, mat="chrome")
    lib.join("mirror_stem", [stem, bl], asm=mi)
    nd = Vector((1.0, 0, -0.10)).normalized()              # the glass looks rearward, slightly down
    Mm = _frame(ball + nd * 0.004, (0, 1, 0), nd)
    _T(lib.prism("mirror_case", lib.rect2d(-0.105, 0.105, -0.029, 0.029, 0.012), "XY", 0.0, 0.014,
                 mat="int_fascia", bevel=0.003, asm=mi), Mm)
    _T(lib.prism("mirror_glass", lib.rect2d(-0.100, 0.100, -0.024, 0.024, 0.009), "XY", 0.014, 0.0152,
                 mat="reflector", bevel=0.0, asm=mi), Mm)

    for sy, sn, nm in ((-1, "L", "left"), (1, "R", "right")):
        va = Asm(f"int_sun_visor_{sn}", f"Sun visor, {nm}", G, out=(0.6, 0, -0.6),
                 info={"Mounting": "pivot rod on the windscreen frame"})
        ya, yb = sy * 0.150, sy * 0.570
        yc = (ya + yb) / 2
        zr = 1.742
        fo = _scr_face(sy * 0.622, zr)                     # rod foot, outboard
        co = _scr_face(sy * 0.136, zr)                     # clip, inboard
        xr = fo.x + 0.019                                  # the rod runs here, clear of the frame
        nv = Vector((-0.125, 0, 0.992)).normalized()       # stowed, up under the roof
        Mv = _frame((xr + 0.065, yc, zr + 0.001), (1, 0, 0), nv)
        _pad(f"visor_{sn}_pad", 0.120, abs(yb - ya), 0.014, 0.0065, M=Mv, k=3, n=(4, 8, 1), asm=va)
        rod = lib.tube(f"visor_{sn}_rod_bar", [(xr, sy * 0.142, zr), (xr, sy * 0.605, zr),
                                               tuple(fo + SCR_N * 0.007)], 0.0035, seg=10, fillet=0.01,
                       mat="chrome")
        ft = _T(lib.box(f"visor_{sn}_rod_foot", -0.018, 0.018, -0.012, 0.012, 0.0, 0.008, mat="chrome",
                        bevel=0.002), _frame(fo, (0, 1, 0), SCR_N))
        lib.join(f"visor_{sn}_rod", [rod, ft], asm=va)
        _T(lib.box(f"visor_{sn}_clip", -0.006, 0.006, -0.007, 0.007, 0.0, 0.026, mat="plastic_black",
                   bevel=0.002, asm=va), _frame(co, (0, 1, 0), SCR_N))


def _tools():
    tk = Asm("int_tools", "Tool kit and jack", G, out=(0.5, -0.3, 0.8), info={
        "Stowage": "behind the driver's seat",
    })
    zm = Z_MAT_R + 0.0066                          # top of the load-floor mat ribs
    tr = Asm("int_tool_roll", "Tool roll", G, parent=tk, out=(0, 0, 1),
             info={"Material": "canvas"})
    xr, rr = 1.605, 0.043
    prof = [(0.0, 0.0), (rr * 0.80, 0.002), (rr, 0.014), (rr * 0.97, 0.150), (rr, 0.286),
            (rr * 0.80, 0.298), (0.0, 0.300)]
    zr_ = zm + rr + 0.002                          # the straps stand 1.5 mm proud of the canvas
    lib.lathe("tool_roll_canvas", prof, origin=(xr, -0.540, zr_), axis=(0, 1, 0), seg=28,
              mat="int_canvas", smooth=60, asm=tr)
    straps = [lib.ring(f"tool_roll_strap_{i}", (xr, y - 0.010, zr_), (xr, y + 0.010, zr_),
                       rr + 0.0015, rr - 0.001, seg=28, mat="int_webbing")
              for i, y in enumerate((-0.460, -0.320))]
    lib.join("tool_roll_straps", straps, asm=tr)

    jk = Asm("int_jack", "Bottle jack", G, parent=tk, out=(0, 0, 1), info={"Type": "screw bottle jack"})
    jx, jy = 1.610, -0.110
    base = lib.box("jack_base", jx - 0.050, jx + 0.050, jy - 0.045, jy + 0.045, zm, zm + 0.012, mat=BLK,
                   bevel=0.003)
    body = lib.lathe("jack_barrel", [(0.0, 0.012), (0.040, 0.012), (0.040, 0.022), (0.033, 0.030),
                                     (0.033, 0.150), (0.026, 0.160), (0.0, 0.160)], origin=(jx, jy, zm),
                     axis=(0, 0, 1), seg=28, mat=BLK)
    gear = lib.cyl("jack_drive", (jx - 0.060, jy, zm + 0.046), (jx - 0.030, jy, zm + 0.046), 0.011, seg=6,
                   mat=BLK, smooth=None)
    lib.join("jack_body", [base, body, gear], asm=jk)
    ram = lib.cyl("jack_ram_screw", (jx, jy, zm + 0.160), (jx, jy, zm + 0.186), 0.014, seg=20, mat="steel")
    sad = lib.cyl("jack_ram_saddle", (jx, jy, zm + 0.186), (jx, jy, zm + 0.196), 0.024, seg=20, edge=0.003,
                  mat="steel")
    lib.join("jack_ram", [ram, sad], asm=jk)
    hz = zm + 0.0072
    lib.cyl("jack_handle", (1.700, -0.080, hz), (1.700, -0.520, hz), 0.0070, seg=12, edge=0.002,
            mat="zinc", asm=jk)


# ----------------------------------------------------------------------------------------
def build():
    _tunnel()
    _mats()
    _tank_cover()
    _seats()
    _dash()
    _instrument_panel()
    _steering()
    _pedals()
    _handbrake()
    _heater()
    _roll_bar()
    _belts()
    _jump_seats()
    _mirror_visors()
    _tools()
