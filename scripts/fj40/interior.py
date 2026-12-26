"""Cab interior of the Toyota Land Cruiser FJ40 (US hardtop FJ40LV-KCJA, 1977, left-hand drive).

Sources: Toyota parts catalogue, body section (5551 dash, 5851 tunnel cover, 5854 mats, 7151 seats,
7152 belts, 7451 visors, 7453 roll bar, 8301 cluster), 8711/8712 heater, 4501 column, 4601 parking
brake; interior photos of a 1978 US car. What was checked against what: research/fj40_audit_interior.md.

Painted dash between the windscreen posts, with a silver D-shaped cluster straight ahead of the driver,
two rows of round pull knobs, a silver ash tray and a silver glovebox lid; black padded roll above,
black lower pads below; moulded tunnel cover, pendant pedals, T-handle parking brake, pleated black
bucket seats with head restraints, folding jump seats over the wheel boxes, factory roll bar.

Everything is built in world coordinates (see spec.py). Things mounted in the dash are modelled in the
dash frame (u = car Y, v = Z, w = out of the panel towards the cab) and moved with _T(ob, M_D); things
on the steering column in the column frame M_COL (z along the axis).

Departures from spec.py, all inside this module:
  * dash sheet at X 0.8985..0.9005 (not X_COWL_REAR): it hangs from the cowl lip under the windscreen,
    between the A posts (|Y| < 0.61);
  * steering wheel centre at X 1.340 on the spec's column line (one straight line with the lower shaft and
    the steering box of axles.py), dia 0.45: on a square side photo the top of the rim is at X 1.23, Z 1.50;
  * clutch pushrod at Y -0.600 (outboard of the brake booster, photo), not P_CLUTCH_MASTER;
  * roll-bar hoop on the front of the wheel boxes, X 2.020, |Y| 0.7235; its rear feet at X 2.731 (owner's measurements, see _roll_bar).

What the neighbours give this module:
  body.py         firewall face X 0.687 with holes for the column, both pushrods, accelerator rod, two
                  heater pipes and the blower duct (0.470, 0.850); front floor S.Z_FLOOR 0.585 to X 1.460 (left) /
                  1.700 (right), load floor 0.745; tunnel opening to Y 0.278 on the right; wheel boxes from X 1.862, top 0.900
  chassis.py      the tank 77100-60042 on pads on the platform S.Z_TANK_PAN 0.660 of body.py inside the tank box: X 1.140..1.690,
                  Y 0.179..0.662 at the front, 0.054..0.735 at the rear, Z 0.672..0.876; the box is built around it 6 mm off
                  (TC_YI, TC_YO); the filler hose leaves through the relief in the box's rear corner
  transmission.py levers through the two holes of the tunnel cover; outer end of the parking-brake cable
  ancillaries.py  master cylinders, heater hoses, accelerator linkage and the heater blower on the engine side
"""
import math
import bpy
import bmesh
from mathutils import Vector, Matrix

from carkit import lib, mats
from carkit.lib import Asm
from . import spec as S
from . import transmission as T

G = "interior"
PB = "paint_body"
BLK = "paint_chassis"

mats.PALETTE.setdefault("int_vinyl", dict(color=(0.026, 0.026, 0.028), roughness=0.42, bump=(0.16, 420)))
mats.PALETTE.setdefault("int_webbing", dict(color=(0.035, 0.035, 0.040), roughness=0.85, sheen=0.4, bump=(0.30, 1600)))
mats.PALETTE.setdefault("int_needle", dict(color=(0.95, 0.17, 0.02), roughness=0.40))
mats.PALETTE.setdefault("int_dial_grey", dict(color=(0.55, 0.55, 0.53), roughness=0.5))
mats.PALETTE.setdefault("int_lamp_off", dict(color=(0.035, 0.045, 0.035), roughness=0.3))
mats.PALETTE.setdefault("int_red", dict(color=(0.60, 0.02, 0.02), roughness=0.35))
mats.PALETTE.setdefault("int_knob", dict(color=(0.020, 0.020, 0.022), roughness=0.22))
mats.PALETTE.setdefault("int_fascia", dict(color=(0.022, 0.022, 0.024), roughness=0.42))
mats.PALETTE.setdefault("int_foam", dict(color=(0.022, 0.022, 0.024), roughness=0.80, bump=(0.25, 260)))
mats.PALETTE.setdefault("int_fibre", dict(color=(0.050, 0.045, 0.040), roughness=0.95))
mats.PALETTE.setdefault("int_canvas", dict(color=(0.20, 0.18, 0.11), roughness=0.95, sheen=0.3, bump=(0.40, 900)))
mats.PALETTE.setdefault("int_emblem", dict(color=(0.010, 0.045, 0.21), roughness=0.22))
mats.PALETTE.setdefault("int_lamp_blue", dict(color=(0.012, 0.04, 0.42), roughness=0.10, transmission=0.5, ior=1.45))
mats.PALETTE.setdefault("int_lamp_red", dict(color=(0.085, 0.004, 0.010), roughness=0.12, transmission=0.4, ior=1.45))
mats.PALETTE.setdefault("int_silver", dict(color=(0.46, 0.47, 0.49), metallic=0.55, roughness=0.42, bump=(0.05, 700)))
mats.PALETTE.setdefault("int_mat", dict(color=(0.040, 0.041, 0.044), roughness=0.80, bump=(0.75, 420)))   # speckled rubber
mats.PALETTE.setdefault("int_grey_tube", dict(color=(0.50, 0.50, 0.50), metallic=0.45, roughness=0.45))

# ----------------------------------------------------------------------------------------
# hard points
# ----------------------------------------------------------------------------------------
TH = 0.002                                    # sheet-metal thickness
SHEET = dict(bevel=0.0008, bevel_seg=1)
ZF = S.Z_FLOOR                                # top of the front floor
ZR = S.Z_FLOOR_REAR                           # top of the load floor
X_FW = S.X_FIREWALL + 0.004                   # cab-side face of the firewall
XD = 0.9005                                   # cab-side face of the dash sheet
X_DASH = XD - TH
DASH_Y, DASH_Z0, DASH_Z1 = 0.608, 1.010, 1.258

# cover over the fuel tank of chassis.py, built around the tank 77100-60042 (chassis.py TANK_*) about 6 mm off it: front wall ahead of
# the pipe grommet (X 1.092), inner wall on the slant of the tank's inner end, lid 30 mm over its top
TC_X0, TC_X1 = 1.086, 1.704
TC_Z1 = 0.908
TC_YI = lambda x: 0.1655 - 0.2173 * (x - 1.140)     # tunnel-side face of the inner wall: its tank side 1 mm off the tank's pipe unions
                                                    # (Y 0.162 at X 1.17), 6 mm off the tank's rear inner corner
TC_YO = lambda x: 0.6685 + 0.132 * (x - 1.145)      # outside face of the outer wall

# tunnel cover: wide, with a flat top that carries both levers, from the left footwell to the passenger's (photos 570418, 570429:
# the top runs flat from about Y -0.19 to +0.17 and rolls down on the right to the footwell at about +0.27; diagram 5851). Its right
# foot is at Y 0.290, 20 mm out from the photo estimate: the vacuum actuator of the transfer case (transmission.py) reaches Y 0.277 at
# Z 0.58..0.66 (X 0.98..1.08). Behind the tank box's front wall (TC_X0) the cover's right side ends against the box's inner wall,
# which stands on the tank platform (body.py) over the transfer case: there the top is narrower and ends in a short lip.
TUN_ZT, TUN_LEAN, TUN_RS_L, TUN_RS_R = 0.832, 0.012, 0.040, 0.075
TUN_LEAN_R = 0.002                            # the right wall is nearly upright
TUN_X0, TUN_X1 = X_FW + 0.002, 1.450
TUN_L = ((0.600, -0.240), (1.250, -0.240), (1.447, -0.205))       # outer faces at the floor: (X, Y)
TUN_R = ((0.600, 0.290), (1.447, 0.290))


def tun_y(x, right):
    """Y of the tunnel cover's outer face at the floor."""
    p = TUN_R if right else TUN_L
    for (xa, ya), (xb, yb) in zip(p, p[1:]):
        if x <= xb:
            return ya + (yb - ya) * max(0.0, (x - xa) / (xb - xa))
    return p[-1][1]

COL_B = Vector(S.P_STEER_COLUMN_FIREWALL)
WHEEL_R = 0.225
COL_A = (Vector(S.P_STEERING_WHEEL) - COL_B).normalized()   # column axis, pointing at the driver
WHEEL_C = Vector(S.P_STEERING_WHEEL)
COL_LEN = (WHEEL_C - COL_B).length

Y_SEAT = 0.382
HW_SEAT = 0.225
Z_PAN = 0.936                                 # top of both seat pans
X_RB, Y_RB, R_RB = 2.020, 0.7235, 0.0260      # roll bar hoop: 59 in across the legs, 2 in tube
Y_HB = -0.190                                 # parking-brake handle
Y_CLUTCH = -0.600                             # clutch pushrod (ancillaries.py puts the master cylinder there)
HEAT_DUCT = (0.470, 0.850, 0.045)             # blower duct through the firewall: Y, Z, r of the hole

CL_U = -0.362                                 # centre of the instrument cluster
CL_V = 1.0478                                 # its lower edge
SP_PIV = (CL_U - 0.001, CL_V + 0.0902)         # pivot of the speedometer needle (Y, Z)
# screw fitting for the speedometer cable on the back of the cluster: end face of the threaded stub, dia 15 mm;
# the cable (transmission.py) arrives along +X
SPEEDO_CABLE_END = (XD - 0.060, SP_PIV[0], SP_PIV[1])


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


def _seat_pad(name, L, W, T, r, M, pleats, insert_w, pl_len, pl_off=0.0, crown=0.006, taper=0.0, rc=0.07, seams=(), asm=None, welt=None, rc_back=None):
    """Vinyl seat pad: body rounded in plan, heat-pressed pleats along the local x axis, piping.

    taper narrows the +x end; rc = corner radius in plan (rc_back: at the -x end); seams = x positions of cross seams;
    welt = height of the piping.
    """
    obs = [_pad(name + "_body", L, W, T, r, crown=crown, k=5, n=(12, 10, 1))]
    pw = insert_w / max(pleats, 1)
    for i in range(pleats):
        y = -insert_w / 2 + pw * (i + 0.5)
        lift = crown * (1 - (y / (W / 2)) ** 2)
        obs.append(_pad(f"{name}_pleat_{i}", pl_len, pw - 0.0012, 0.026, 0.0115, k=4, n=(8, 2, 1),
                        offset=(pl_off, y, T - 0.0215 + lift)))
    loop = _loop_pts(L / 2 + 0.0005, W / 2 + 0.0005, r, welt or T * 0.62, n=8)
    P = []
    for a, b in zip(loop, loop[1:]):                       # extra points: the outline is bent below
        m = max(1, int((b - a).length / 0.02))
        P += [a.lerp(b, i / m) for i in range(m)]
    P.append(P[0])
    obs.append(lib.tube(name + "_piping", P, 0.0030, seg=8, cap=False, mat="int_vinyl"))
    for i, x in enumerate(seams):
        pts = []
        for j in range(25):
            y = (W / 2 - r * 0.35) * (-1 + j / 12)
            pts.append((x, y, T + crown * (1 - (2 * x / L) ** 2) * (1 - (2 * y / W) ** 2) - 0.0008 - (0.004 if j in (0, 24) else 0)))
        obs.append(lib.tube(f"{name}_seam_{i}", pts, 0.0022, seg=8, mat="int_vinyl"))
    ob = lib.join(name, obs, asm=asm)
    for v in ob.data.vertices:
        x, y, z = v.co
        f = 1.0 - taper * (x / L + 0.5)
        rr = rc if x > 0 or rc_back is None else rc_back
        d = max(0.0, abs(x) - (L / 2 - rr))
        f *= (W / 2 - rr + math.sqrt(max(0.0, rr * rr - min(d, rr) ** 2))) / (W / 2)
        v.co = (x, y * max(f, 0.02), z)
    _T(ob, M)
    return ob


def _grow2d(pts, d):
    """Scale an outline about the centre of its box so that it grows by d on every side."""
    xs, ys = [p[0] for p in pts], [p[1] for p in pts]
    cx, cy = (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2
    hx, hy = (max(xs) - min(xs)) / 2, (max(ys) - min(ys)) / 2
    return [(cx + (p[0] - cx) * (hx + d) / hx, cy + (p[1] - cy) * (hy + d) / hy) for p in pts]


def _hose(name, pts, r, pitch=0.009, depth=0.0035, fillet=0.05, seg=18, **kw):
    """Corrugated hose through 3D points."""
    P = lib.fillet3d(pts, fillet, 10)
    Q, carry = [P[0]], 0.0
    st = pitch / 4
    for a, b in zip(P, P[1:]):
        L = (b - a).length
        if L < 1e-9:
            continue
        s = st - carry
        while s <= L:
            Q.append(a.lerp(b, s / L))
            s += st
        carry = L - (s - st)
    rr = [r - depth * (0.0, 0.5, 1.0, 0.5)[i % 4] for i in range(len(Q))]
    kw.setdefault("mat", "rubber_hose")
    return lib.tube(name, Q, rr, seg=seg, **kw)


# ----------------------------------------------------------------------------------------
# tunnel cover, mats, tank cover
# ----------------------------------------------------------------------------------------
def _tun_sec(x, t, z0, n=10):
    """Open polyline (y, z) of the tunnel section at x, left foot -> over the top -> right foot; t: inset of the inner face."""
    ya, yb, zt = tun_y(x, False) + t, tun_y(x, True) - t, TUN_ZT - t
    return lib.fillet2d([(ya, z0, 0), (ya + TUN_LEAN, zt, TUN_RS_L - t), (yb - TUN_LEAN_R, zt, TUN_RS_R - t), (yb, z0, 0)], n=n)


TUN_LIP = TUN_ZT - 0.030                       # lower end of the lip against the tank box


def _tun_sec_box(x, t, z0, n=10):
    """Section behind the tank box's front wall: the top ends in a short lip against the box's inner wall (TC_YI)."""
    ya, yr, zt = tun_y(x, False) + t, TC_YI(x) - 0.0008 - t, TUN_ZT - t
    return lib.fillet2d([(ya, z0, 0), (ya + TUN_LEAN, zt, TUN_RS_L - t), (yr, zt, 0.010 - t), (yr, TUN_LIP, 0)], n=n)


def _tun_wall(z):
    """|Y| of the tunnel's left outer face at height z (straight part of the wall, ahead of X 1.25)."""
    return -tun_y(0.9, False) - TUN_LEAN * (z - ZF) / (TUN_ZT - ZF)


HB_AX = Vector((0.447, 0.894, 0.0)).normalized()           # direction of the cable through the wall
HB_GROMMET = Vector((0.990, -_tun_wall(0.712), 0.712))     # the parking-brake cable goes in here
Z_MAT_R = ZR + 0.0034                                      # the load-floor mat lies on the floor ribs


def _tunnel():
    """5851: one moulded cover 58260 from the firewall to the load floor, boots of both levers."""
    tun = Asm("int_tunnel", "Transmission tunnel cover", G, out=(0.2, 0, 1), info={
        "Covers": "gearbox and transfer case",
        "Construction": "one moulded piece, screwed to the floor",
    })
    z0 = ZF + 0.0004
    t = 0.003
    sec = lambda x: _tun_sec(x, 0.0, z0) + _tun_sec(x, t, z0)[::-1]
    secb = lambda x: _tun_sec_box(x, 0.0, z0) + _tun_sec_box(x, t, z0)[::-1]
    # two lofts meeting at the box's front wall: ahead of it the full width, behind it the narrower top over the tank platform
    fa = lib.loft_yz("tunnel_cover", [(x, sec(x)) for x in (TUN_X0, 0.95, 1.030, 1.060, TC_X0 - 0.0003)], mat="int_mat", **SHEET)
    fb = lib.loft_yz("tunnel_cover_b", [(x, secb(x)) for x in (TC_X0 - 0.0003, 1.145, 1.20, 1.25, 1.35, TUN_X1 - t)], mat="int_mat", **SHEET)
    gx, gy = S.P_GEAR_LEVER[0], S.P_GEAR_LEVER[1] + S.Y_POWER
    tx, ty = S.P_TRANSFER_LEVER[0], S.P_TRANSFER_LEVER[1] + S.Y_POWER
    gr = HB_GROMMET
    lib.boolean_cut(fa, [
        lib.cyl("cut", (gx, gy, 0.77), (gx, gy, 0.89), 0.050, seg=48),
        lib.cyl("cut", gr - HB_AX * 0.03, gr + HB_AX * 0.03, 0.0112, seg=24)])
    lib.boolean_cut(fb, [lib.prism("cut", lib.rect2d(tx - 0.050, tx + 0.040, ty - 0.034, ty + 0.034, 0.020), "XY", 0.77, 0.89, bevel=0.0)])
    shell = lib.join("tunnel_cover", [fa, fb])
    yr = TC_YI(TUN_X1 - t) - 0.0008
    cap = lib.prism("tunnel_cover_end", _tun_sec_box(TUN_X1 - t, 0.0, z0) + [(yr, z0)], "YZ", TUN_X1 - t, TUN_X1, mat="int_mat", **SHEET)
    fl = []
    xa = TUN_X0 + 0.004
    fl.append(lib.prism("tunnel_flange_L", [(xa, -0.239), (xa, -0.265), (TUN_X1, -0.265), (TUN_X1, tun_y(TUN_X1, False) + 0.001), (1.250, -0.239)], "XY", z0, z0 + t,
                        mat="int_mat", **SHEET))
    fl.append(lib.box("tunnel_flange_R", xa, TC_X0 - 0.024, 0.289, 0.3135, z0, z0 + t, mat="int_mat", **SHEET))   # stops at the tank box
    lib.join("tunnel_cover_shell", [shell, cap] + fl, asm=tun)
    scr = [(x, -0.2535, z0 + t) for x in (0.74, 0.92, 1.10, 1.34, 1.43)] + [(x, 0.3020, z0 + t) for x in (0.74, 0.90, 1.04)]
    _heads("tunnel_screws", scr, r=0.0055, h=0.003, asm=tun)
    lib.tube("tunnel_firewall_seal", [(TUN_X0 + 0.003, y, z + 0.0035) for y, z in _tun_sec(TUN_X0, 0.0, z0)], 0.0045, seg=8, mat="rubber", asm=tun)
    # 58280 + 58283: conical dust boot of the gear lever with its ring
    bt = Asm("int_tunnel_boot_gear", "Gear lever boot", G, parent=tun, out=(0, 0, 1), info={"Material": "rubber"})
    zt = TUN_ZT + 0.0003
    prof = [(0.0440, 0.0), (0.0580, 0.0), (0.0600, 0.003), (0.0600, 0.0075), (0.0565, 0.0105), (0.0505, 0.0110), (0.0480, 0.0145),
            (0.0500, 0.0190), (0.0470, 0.0240), (0.0240, 0.0500), (0.0165, 0.0555), (0.0150, 0.0590), (0.0170, 0.0615), (0.0165, 0.0645), (0.0102, 0.0655),
            (0.0102, 0.0590), (0.0155, 0.0535), (0.0215, 0.0480), (0.0435, 0.0230), (0.0450, 0.0120)]
    prof = [(p, q * 1.6 if q > 0.0146 else q) for p, q in prof]           # 105 mm high (photos 48 and 54)
    gb = lib.lathe("gear_boot", prof, origin=(gx, gy, zt), axis=(0, 0, 1), seg=56, closed=True, mat="rubber", smooth=50, asm=bt)
    for v in gb.data.vertices:                               # the neck follows the lever, which leans back
        v.co.x += 0.0030 * max(0.0, v.co.z - zt - 0.030) / 0.075
    _heads("gear_boot_screws", [(gx + 0.0560 * math.cos(a), gy + 0.0560 * math.sin(a), zt + 0.0098) for a in (0.8, 2.4, 3.9, 5.5)], r=0.0035, h=0.002,
           asm=bt)
    # 58286 + 58287: soft boot of the transfer lever, held by a retainer plate
    tb = Asm("int_tunnel_boot_transfer", "Transfer lever boot", G, parent=tun, out=(0, 0, 1), info={"Material": "rubber"})
    cx = tx - 0.005
    R0 = lib.rect2d(cx - 0.060, cx + 0.050, ty - 0.046, ty + 0.046, 0.022)
    lib.prism("transfer_boot_retainer", R0, "XY", zt, zt + 0.0035, holes=[_grow2d(R0, -0.012)], mat="rubber", bevel=0.001, asm=tb)
    _heads("transfer_boot_screws", [(cx + sx, ty + sy * 0.039, zt + 0.0035) for sx in (-0.046, 0.036) for sy in (-1, 1)], r=0.0038, h=0.0022, asm=tb)
    secs = []
    for f, g, z, dx, dy in ((1.0, 0.85, 0.0030, 0, 0), (0.93, 0.88, 0.0130, -0.001, 0.0), (0.62, 0.62, 0.0480, -0.0090, 0.006),
                            (0.38, 0.42, 0.0820, -0.0180, 0.0120), (0.31, 0.36, 0.0960, -0.0235, 0.0150)):
        base = _loop_pts(0.047, 0.036, 0.018, 0.0)[:-1]
        secs.append([Vector((cx + dx + p.x * f, ty + dy + p.y * g, zt + z)) for p in base])
    ins = [[Vector((sum(q.x for q in s) / len(s), sum(q.y for q in s) / len(s), s[0].z)) for _ in s] for s in secs]
    inn = [[p.lerp(c, 0.12) for p, c in zip(s, k)] for s, k in zip(secs, ins)]
    inn[-1] = [p.lerp(c, 0.25) for p, c in zip(secs[-1], ins[-1])]
    lib.loft("transfer_boot", secs + inn[::-1] + [secs[0]], cap=False, mat="rubber", smooth=60, asm=tb)


def _mats():
    """5854: moulded front mat 58511 (its two footwells) and the rear mat 58551."""
    z0 = ZF + 0.0005
    a = Asm("int_mat_F", "Front floor mats", G, out=(0.3, 0, 1), info={"Material": "moulded rubber"})
    yo = lambda x: S.Y_NOSE + (S.Y_BODY - S.Y_NOSE) * (x - S.X_NOSE) / (S.X_TAPER - S.X_NOSE) - 0.092
    for sy, sn, x1, yi in ((-1, "L", 1.448, 0.2665), (1, "R", TC_X0 - 0.024, 0.3175)):
        pts = lib.fillet2d([(0.700, sy * yi, 0.004), (x1, sy * yi, 0.02), (x1, sy * yo(x1), 0.03), (0.700, sy * yo(0.700), 0.004)], n=6)
        fl = lib.prism(f"mat_F_{sn}_floor", pts, "XY", z0, z0 + 0.005, mat="int_mat", bevel=0.0015, bevel_seg=2)
        # the mat climbs the toe board
        prof = lib.fillet2d([(0.7005, z0, 0.0), (0.7005, z0 + 0.005, 0.004), (0.6925, 0.700, 0.02), (0.6925, 0.796, 0.002), (0.6878, 0.796, 0.0), (0.6878, 0.690, 0.02),
                             (0.6920, z0, 0.004)], n=5)
        ya, yb = sorted((sy * yi, sy * yo(0.700)))
        up = lib.prism(f"mat_F_{sn}_toe", prof, "XZ", ya, yb, mat="int_mat", bevel=0.0008, bevel_seg=1)
        lib.join(f"mat_F_{sn}", [fl, up], asm=a)
    a = Asm("int_mat_R", "Load floor mat", G, out=(0.6, 0, 1), info={"Material": "rubber"})
    lib.prism("mat_R", lib.rect2d(1.880, 2.925, -0.488, 0.488, 0.015), "XY", Z_MAT_R, Z_MAT_R + 0.0045, mat="int_mat", bevel=0.0015, bevel_seg=2, asm=a)


def _tank_cover():
    tc = Asm("int_tank_cover", "Fuel tank cover", G, out=(0, 0.3, 1), info={
        "Covers": "fuel tank under the passenger seat",
        "Tank": "62 litres",
        "Fixing": "screwed to the floor",
    })
    # a box built around the tank 77100-60042 (photo 570421): the outer wall runs with the door and carries pressed diagonal ribs; the
    # inner wall follows the slant of the tank's inner end and stands on the tank platform of body.py (S.Z_TANK_PAN) over the transfer
    # case, from the tunnel cover's rear end (XE) down to the floor; the front wall stands on the floor right of the tunnel cover
    x0, x1, z1 = TC_X0, TC_X1, TC_Z1
    xe = TUN_X1 - 0.003
    xs = S.X_FLOOR_STEP - 0.0055                # ahead of the riser; the rear wall stands on the load floor
    zf, zr, zp = ZF + 0.0004, ZR + 0.0004, S.Z_TANK_PAN + 0.0004
    yo, yi = TC_YO, TC_YI
    yt = TUN_R[-1][1]                           # the front wall reaches the floor right of the tunnel cover's foot
    nx, ny, nz = 1.612, 0.545, 0.835            # corner relief: the filler hose, the breather and the vents leave here

    def wall_(nm, pts, fn, d):
        ob = lib.prism(nm, pts, "XZ", 0.0, TH, mat=PB, bevel=0.0)
        for v in ob.data.vertices:
            v.co.y += fn(v.co.x) + d
        return ob
    obs = [
        lib.prism("tank_cover_top", [(x0, yi(x0)), (x1, yi(x1)), (x1, ny), (nx, ny), (nx, yo(nx)), (x0, yo(x0))], "XY", z1 - TH, z1, mat=PB,
                  bevel=0.0),
        lib.prism("tank_cover_front", [(yi(x0), zp), (yt, zp), (yt, zf), (yo(x0), zf), (yo(x0), z1), (yi(x0), z1)], "YZ", x0, x0 + TH, mat=PB, bevel=0.0),
        wall_("tank_cover_inner", [(x0 + TH, zp), (xe, zp), (xe, zf), (xs, zf), (xs, zr), (x1, zr), (x1, z1), (x0 + TH, z1)], yi, 0.0),
        wall_("tank_cover_outer", [(x0, zf), (xs, zf), (xs, zr), (x1, zr), (x1, nz), (nx, nz), (nx, z1), (x0, z1)], yo, -TH),
        lib.prism("tank_cover_rear", [(yi(x1), zr), (yo(x1), zr), (yo(x1), nz), (ny, nz), (ny, z1), (yi(x1), z1)], "YZ", x1 - TH, x1, mat=PB, bevel=0.0),
        lib.box("tank_cover_fl_f", x0 - 0.020, x0, 0.340, 0.616, zf, zf + TH, mat=PB, **SHEET),
        lib.box("tank_cover_fl_r", x1, x1 + 0.020, yi(x1), yo(x1) - 0.062, zr, zr + TH, mat=PB, **SHEET),
    ]
    za, zb = zf + 0.080, z1 - 0.090                 # seven pressed ribs on the outer wall, leaning forward as they rise (570421)
    for k in range(7):
        xb_ = 1.215 + 0.062 * k
        rib = lib.prism(f"tank_cover_rib_{k}", lib.fillet2d([(xb_ - 0.012, za, 0.008), (xb_ + 0.012, za, 0.008), (xb_ - 0.048, zb, 0.008), (xb_ - 0.072, zb, 0.008)], n=4),
                        "XZ", -0.0005, 0.0030, mat=PB, bevel=0.0012, bevel_seg=2)
        for v in rib.data.vertices:
            v.co.y += yo(v.co.x)
        obs.append(rib)
    lib.join("tank_cover_shell", obs, asm=tc)
    scr = [(x0 - 0.010, y, zf + TH) for y in (0.36, 0.43, 0.51, 0.59)] + [(x1 + 0.010, y, zr + TH) for y in (0.09, 0.23, 0.37, 0.51, 0.65)]
    _heads("tank_cover_screws", scr, r=0.0055, h=0.003, asm=tc)


# ----------------------------------------------------------------------------------------
# front seats (7151)
# ----------------------------------------------------------------------------------------
def _seat(key, label, sy, info):
    yc = sy * Y_SEAT
    k = key[4:]
    seat = Asm(key, label, G, out=(0, sy * 0.5, 0.9), info=info)
    ys = (yc - 0.150, yc + 0.118) if sy < 0 else (0.322, 0.560)   # the driver's inner rail keeps clear of the tunnel cover; the passenger's stand on the tank box
    zt0 = 0.9125                                           # underside of the slide rails
    ba = Asm(key + "_base", "Seat brackets", G, parent=seat, out=(0, 0, -1), info={"Construction": "pressed steel brackets"})
    obs, bl = [], []
    if sy < 0:
        # 71131-71134: pressed triangular brackets, front pair on the floor, rear pair on the raised load floor
        for i, y in enumerate(ys):
            for j, (zb, xa, xb, xt) in enumerate(((ZF + 0.0058, 1.165, 1.275, 1.215), (ZR + 0.0004, 1.500, 1.600, 1.535))):
                tri = lib.fillet2d([(xa, zb), (xb, zb), (xt + 0.030, zt0), (xa + 0.004, zt0)], 0.008, 4)
                cxy = ((xa + xb) / 2 - 0.018, zb + (zt0 - zb) * 0.40)
                hole = [(cxy[0] + u * (0.62 if j else 1.0), cxy[1] + v * (0.45 if j else 1.0)) for u, v in lib.rect2d(-0.026, 0.026, -0.055, 0.055, 0.014)]
                for d in (-0.018, 0.0155):
                    obs.append(lib.prism(f"{k}_br", tri, "XZ", y + d, y + d + 0.0025, holes=[hole], mat=BLK, bevel=0.0008))
                obs.append(lib.box(f"{k}_br", xa, xa + 0.0025, y - 0.018, y + 0.018, zb, zt0, mat=BLK, bevel=0.0008))
                obs.append(lib.box(f"{k}_br", xa - 0.012, xb + 0.006, y - 0.026, y + (0.0205 if i else 0.026), zb, zb + 0.003, mat=BLK, bevel=0.0008))
                obs.append(lib.box(f"{k}_br", xa, xt + 0.030, y - 0.018, y + 0.018, zt0 - 0.003, zt0, mat=BLK, bevel=0.0008))
                bl += [(xa - 0.006, y - (0.012 if i else 0.0215), zb + 0.003), (xb - 0.004, y + (-0.0215 if i else 0.0215), zb + 0.003)]
    else:
        for i, y in enumerate(ys):                         # on the tank cover: two flat carriers, bolted in front
            obs.append(lib.box(f"{k}_bar_{i}", 1.112, 1.600, y - 0.020, y + 0.020, TC_Z1 + 0.0006, zt0, mat=BLK, bevel=0.0005))
            bl.append((1.126, y, zt0))
    lib.join(f"{k}_brackets", obs, asm=ba)
    _heads(f"{k}_bracket_bolts", bl, r=0.0060, h=0.0045, hexa=True, asm=ba)

    sl = Asm(key + "_sliders", "Seat slide adjusters", G, parent=seat, out=(0, 0, -0.6), info={"Adjustment": "fore and aft"})
    for i, y in enumerate(ys):
        x1 = 1.610
        lib.box(f"{k}_slide_fixed_{i}", 1.150, x1, y - 0.016, y + 0.016, zt0 + 0.0002, 0.9205, mat=BLK, bevel=0.002, asm=sl)
        lib.box(f"{k}_slide_moving_{i}", 1.165, x1 - 0.012, y - 0.011, y + 0.011, 0.9207, Z_PAN - 0.0072, mat="steel_dark", bevel=0.0015, asm=sl)
    lib.tube(f"{k}_slide_lever", [(1.200, ys[0] - 0.021, 0.925), (1.128, ys[0] - 0.021, 0.925), (1.118, ys[0] + 0.060, 0.927)], 0.0042, seg=10, fillet=0.02,
             mat=BLK, asm=sl)

    rec = math.radians(10.5)
    u = Vector((math.sin(rec), 0, math.cos(rec)))          # up the back
    nrm = Vector((-math.cos(rec), 0, math.sin(rec)))       # its front face
    Ls, Ts = 0.520, 0.092
    Ob = Vector((1.662, yc, 1.000))                        # bottom of the rear face
    Ms = _frame(Ob + u * (Ls / 2), u, nrm)
    fr = Asm(key + "_frame", "Seat frame", G, parent=seat, out=(0, 0, -0.4), info={"Construction": "steel pan and tube hoop"})
    ny = HW_SEAT - 0.030
    pan = lib.prism(f"{k}_pan", lib.rect2d(1.160, 1.600, yc - ny, yc + ny, 0.030), "XY", Z_PAN - 0.007, Z_PAN, mat=BLK, bevel=0.002)
    hoop = _T(lib.tube(f"{k}_back_hoop", [(-Ls / 2 + 0.030, -0.170, 0.030), (Ls / 2 - 0.060, -0.165, 0.030), (Ls / 2 - 0.060, 0.165, 0.030),
                                          (-Ls / 2 + 0.030, 0.170, 0.030)], 0.010, seg=10, fillet=0.06, mat=BLK), Ms)
    lib.join(f"{k}_frame", [pan, hoop], asm=fr)
    # recliner (72501/72502) on the left side of each seat, plain hinge plate on the right
    for s2 in (-1, 1):
        ya = yc + s2 * (HW_SEAT + 0.0035)
        yb = yc + s2 * (HW_SEAT + 0.0075)
        hp = Vector((1.600, 0, 1.005))
        zp = Z_PAN - 0.006
        pl = lib.prism(f"{k}_hinge_plate_{s2}", lib.fillet2d([(1.510, zp), (1.615, zp), (1.632, 1.005), (1.668, 1.130), (1.638, 1.137),
                                                              (1.585, 1.020), (1.560, max(0.965, zp + 0.012))], 0.006), "XZ", min(ya, yb), max(ya, yb), mat=BLK, bevel=0.0012)
        oo = [pl]
        if zp < 0.95:
            oo.append(lib.box(f"{k}_hinge_foot_{s2}", 1.510, 1.590, min(yc + s2 * (ny - 0.004), yb), max(yc + s2 * (ny - 0.004), yb), Z_PAN - 0.0105,
                              Z_PAN - 0.0072, mat=BLK, bevel=0.0006))
        if s2 < 0:
            oo.append(lib.cyl("r", (hp.x, yb, hp.z), (hp.x, yb - 0.010, hp.z), 0.026, seg=32, edge=0.003, mat=BLK))
            oo.append(lib.cyl("r", (hp.x, yb - 0.010, hp.z), (hp.x, yb - 0.013, hp.z), 0.010, seg=20, edge=0.001, mat="zinc"))
            oo.append(_sweep("r", [(hp.x - 0.010, yb - 0.007, hp.z - 0.004), (1.520, yb - 0.007, 0.990), (1.455, yb - 0.008, 1.010)], lambda t: 0.020 - 0.004 * t, 0.010,
                             wdir=(0, 0, 1), fillet=0.03, ell=12, mat="int_knob", smooth=60))
        lib.join(f"{k}_hinge_{'L' if s2 < 0 else 'R'}", oo, asm=fr)

    cu = Asm(key + "_cushion", "Seat cushion", G, parent=seat, out=(-0.3, 0, 1), info={"Trim": "pleated vinyl"})
    Mc = Matrix.Translation((1.368, yc, Z_PAN + 0.0128)) @ Matrix.Rotation(math.radians(3.0), 4, "Y")
    _seat_pad(f"{k}_cushion_pad", 0.470, 2 * HW_SEAT, 0.092, 0.036, Mc, 9, 0.262, 0.330, pl_off=0.045, crown=0.008, rc=0.085, seams=(-0.128,), asm=cu)
    bk = Asm(key + "_back", "Seat back", G, parent=seat, out=(0.5, 0, 0.8), info={"Trim": "pleated vinyl"})
    _seat_pad(f"{k}_back_pad", Ls, 2 * HW_SEAT - 0.004, Ts, 0.036, Ms, 9, 0.250, 0.350, pl_off=-0.045, crown=0.008, taper=0.16, rc=0.090, seams=(0.138,), asm=bk)
    _T(lib.tube(f"{k}_back_welt", [(-0.105, dy, -0.0004 - 0.002 * (abs(dy) < 0.15)) for dy in (-0.196, -0.10, 0.0, 0.10, 0.196)], 0.0022, seg=8, mat="int_vinyl", asm=bk), Ms)
    hr = Asm(key + "_headrest", "Head restraint", G, parent=seat, out=(0, 0, 1))
    _seat_pad(f"{k}_headrest_pad", 0.165, 0.262, 0.092, 0.040, Ms @ Matrix.Translation((Ls / 2 + 0.100, 0, 0.0)), 0, 0.10, 0.06, crown=0.006, rc=0.062, asm=hr)
    st = [_T(lib.cyl(f"{k}_headrest_stalk_{i}", (Ls / 2 - 0.060, dy, 0.046), (Ls / 2 + 0.045, dy, 0.046), 0.0062, seg=16, mat="chrome"), Ms)
          for i, dy in enumerate((-0.052, 0.052))]
    sk = [_T(lib.ring(f"{k}_headrest_guide_{i}", (Ls / 2 - 0.004, dy, 0.046), (Ls / 2 + 0.006, dy, 0.046), 0.0110, 0.0064, seg=20, mat="plastic_black"), Ms)
          for i, dy in enumerate((-0.052, 0.052))]
    lib.join(f"{k}_headrest_stalks", st + sk, asm=hr)
    return seat


def _seats():
    _seat("int_seat_FL", "Driver's seat", -1, {"Trim": "black vinyl, pleated", "Adjustment": "fore and aft, on slides", "Head Restraint": "on two posts"})
    _seat("int_seat_FR", "Front passenger seat", 1, {"Trim": "black vinyl, pleated", "Mounting": "over the fuel tank", "Head Restraint": "on two posts"})


# ----------------------------------------------------------------------------------------
# dashboard (5551)
# ----------------------------------------------------------------------------------------
# Places, sizes and lettering follow five US cars in IH8MUD thread 473477 (2/75, 10/75, 4/78, 5/78, 12/78): the choke knob and its
# neighbours sit 57 mm apart, the rows 51 mm.  kind: "switch" = switch body with its own plug, "cable" = sleeve of a pull cable
KNOBS = (  # key, label, u, v, kind, head radius, text on the knob, info
    ("int_sw_lights", "Headlamp switch", -0.553, 1.111, "switch", 0.0132, "LIGHTS", {"Type": "pull switch, left of the cluster"}),
    ("int_sw_choke", "Choke knob", -0.121, 1.1415, "cable", 0.0132, "CHOKE", {"Operation": "cable to the carburettor"}),
    ("int_sw_hazard", "Hazard warning switch", -0.064, 1.1415, "switch", 0.0132, "HAZARD", {"Flashes": "all four turn signals"}),
    ("int_lighter", "Cigarette lighter", -0.007, 1.1415, "lighter", 0.0125, "", {}),
    ("int_sw_wiper", "Wiper and washer switch", -0.121, 1.0905, "switch", 0.0132, "WIPE\nWASH", {"Pull": "wipers", "Turn": "washer"}),
    ("int_sw_fan", "Heater fan switch", -0.064, 1.0905, "switch", 0.0109, "FAN\nPULL", {"Switches": "the heater blower"}),
    ("int_sw_fresh", "Fresh air knob", -0.026, 1.0905, "cable", 0.0109, "FRESH\nPULL", {"Operation": "cable to the heater's air flap"}),
    ("int_sw_warm", "Warm air knob", 0.012, 1.0905, "cable", 0.0109, "WARM\nPULL", {"Operation": "cable to the heater's water valve"}),
)
KNOB_HOLE, LIGHTER_HOLE = 0.0068, 0.0110
BRK = (-0.216, -0.160, 1.129, 1.155)                       # BRAKE | FASTEN BELTS warning lamp (81850, from 09/1977)
HLAMP = (-0.108, -0.022, 1.1925, 1.2005)                   # heater lamp 81930 (upper), set into the black strip
PLUGS = ((0.043, 1.142), (-0.183, 1.0955))                 # rubber plugs in the two holes without a control
RAD = (-0.1335, 0.0115, 1.0205, 1.0605)                    # radio opening with its cover 55453
ASH = (0.061, 0.203, 1.0685, 1.1210)                       # ash tray
GBV = lambda v: 1.046 + (v - 1.054) * 1.085
# glovebox lid: wide at the bottom, arched top corners
GB = lib.fillet2d([(0.212, GBV(1.054), 0.014), (0.466, GBV(1.054), 0.014), (0.462, GBV(1.110), 0.04), (0.434, GBV(1.184), 0.032), (0.244, GBV(1.184), 0.032), (0.216, GBV(1.110), 0.04)], n=7)
# instrument cluster: flat bottom with a notch for the column, arched top corners
KV = 1.10
CLO = [(CL_U + u, CL_V + v) for u, v in lib.fillet2d([
    (-0.112, 0.0, 0.014), (-0.040, 0.0, 0.006), (-0.029, 0.018 * KV, 0.012), (0.029, 0.018 * KV, 0.012), (0.040, 0.0, 0.006), (0.112, 0.0, 0.014),
    (0.1235, 0.034 * KV, 0.022), (0.094, 0.126 * KV, 0.038), (-0.094, 0.126 * KV, 0.038), (-0.1235, 0.034 * KV, 0.022)], n=8)]
# ends of the three pull cables (car coordinates): the choke's grommet in the firewall (anc_choke_cable goes on from there), the
# lever of the air flap on the blower duct, the heater tap's grommet (anc_heater_valve goes on from there). The halves meet inside the grommets
CHOKE_FW = (-0.160, 1.135)
TAP_FW = (0.030, 1.098)
CABLES = {
    "sw_choke": [(0.832, -0.124, 1.1560), (0.770, -0.150, 1.1600), (0.705, CHOKE_FW[0], CHOKE_FW[1]), (X_FW - 0.0058, CHOKE_FW[0], CHOKE_FW[1])],
    "sw_fresh": [(0.836, -0.016, 1.0720), (0.828, 0.060, 1.0200), (0.800, 0.170, 0.9800), (0.742, 0.2300, 0.9300)],
    "sw_warm": [(0.826, 0.013, 1.0930), (0.780, 0.022, 1.1010), (0.712, TAP_FW[0], TAP_FW[1]), (X_FW - 0.0068, TAP_FW[0], TAP_FW[1])],
}


def _plug_end(n, p, d, wires=2):
    """Short bundle of wires that leaves a switch at p (local frame, w < 0 is behind the dash) and ends in its own plug."""
    q = [p, (p[0], p[1], p[2] - 0.012), (p[0] + d[0] * 0.5, p[1] + d[1] * 0.5, p[2] - 0.016), (p[0] + d[0], p[1] + d[1], p[2] - 0.014)]
    e = Vector(q[-1])
    return [lib.tube(n, q, 0.0030, seg=10, fillet=0.010, mat="rubber"),
            lib.box(n, e.x - 0.0085, e.x + 0.0085, e.y - 0.020, e.y + 0.001, e.z - 0.0055, e.z + 0.0055, mat="plastic_white", bevel=0.001),
            lib.box(n, e.x - 0.0100, e.x + 0.0100, e.y - 0.0235, e.y - 0.0195, e.z - 0.0070, e.z + 0.0070, mat="plastic_white", bevel=0.001)]


def _knob(key, label, parent, u, v, kind, rh, text, info):
    a = Asm(key, label, G, parent=parent, out=(1, 0, 0), info=info)
    n = key[4:]
    M = M_D @ Matrix.Translation((u, v, 0))
    top = 0.0302
    if kind == "lighter":
        h = LIGHTER_HOLE
        sock = lib.cyl(n + "_socket", (0, 0, -0.042), (0, 0, 0.0), h - 0.0010, seg=24, mat="zinc")
        bez = lib.ring(n + "_bezel", (0, 0, 0.0002), (0, 0, 0.003), h + 0.0035, h - 0.003, seg=28, mat="chrome")
        _T(lib.join(n + "_body", [sock, bez] + _plug_end("w", (0, 0, -0.0415), (0.004, -0.018)), asm=a), M)
        prof = [(0.0, 0.0005), (h - 0.0035, 0.0005), (h - 0.0035, 0.006), (h + 0.0005, 0.009), (rh, 0.016), (rh, 0.0215), (rh - 0.0012, 0.0232), (rh - 0.003, 0.0240), (0.0, 0.0242)]
        top = 0.0242
        obs = [lib.lathe(n + "_head", prof, axis=(0, 0, 1), seg=36, mat="int_knob", smooth=40)]
        z = top - 0.0001                                     # white outline of a cigarette with its smoke
        sg = [((-0.0072, -0.0030), (0.0060, -0.0030)), ((0.0060, -0.0030), (0.0060, 0.0)), ((0.0060, 0.0), (-0.0072, 0.0)), ((-0.0072, 0.0), (-0.0072, -0.0030)), ((0.0030, -0.0030), (0.0030, 0.0)),
              ((0.0052, 0.0012), (0.0022, 0.0028)), ((0.0022, 0.0028), (0.0040, 0.0046)), ((0.0040, 0.0046), (0.0066, 0.0056)), ((0.0066, 0.0056), (0.0062, 0.0074))]
        marks = [_stroke("i", p, q, 0.0008, z) for p, q in sg]
    else:
        h = KNOB_HOLE
        if kind == "switch":                                 # 84-11: flat block behind the sheet, plug on a short tail
            body = [lib.box("b", -0.0120, 0.0120, -0.0085, 0.0085, -0.044, -0.0062, mat="plastic_black", bevel=0.0012),
                    lib.box("b", -0.0125, 0.0125, -0.0090, 0.0090, -0.0095, -0.0040, mat="zinc", bevel=0.0008),
                    lib.cyl("b", (0, 0, -0.0045), (0, 0, 0.0045), h - 0.0008, seg=20, mat="zinc")] + _plug_end("w", (0, 0, -0.0435), (0.006, -0.016))
        else:                                                # threaded sleeve with a nut; the cable starts in it
            body = [lib.cyl("b", (0, 0, -0.030), (0, 0, 0.0045), h - 0.0008, seg=20, mat="zinc"), lib.cyl("b", (0, 0, -0.0072), (0, 0, -0.0026), 0.0105, seg=6, mat="zinc", smooth=None),
                    lib.cyl("b", (0, 0, -0.040), (0, 0, -0.029), 0.0042, seg=16, mat="zinc")]
        _T(lib.join(n + "_body", body, asm=a), M)
        _T(lib.ring(n + "_nut", (0, 0, 0.0002), (0, 0, 0.0034), 0.0100, h - 0.0006, seg=24, mat="chrome", asm=a), M)
        rs = 0.0060 if kind == "switch" else 0.0036
        obs = [lib.cyl(n + "_stem", (0, 0, 0.0046), (0, 0, 0.018), rs, seg=20, mat="int_knob" if kind == "switch" else "chrome"),
               lib.lathe(n + "_head", [(0.0, 0.013), (rs + 0.0012, 0.013), (rs + 0.0018, 0.016), (rh - 0.0012, 0.0195), (rh, 0.0225), (rh, 0.0270), (rh - 0.0010, 0.0286),
                                       (rh - 0.0022, 0.0290), (rh - 0.0030, 0.0284), (0.0, 0.0284)], axis=(0, 0, 1), seg=40, mat="int_knob", smooth=40)]
        rows = text.split("\n")
        hh = 0.0046 if len(rows) > 1 else 0.0037
        red = "int_red" if text == "HAZARD" else "decal_white"
        marks = [_fit("t", t, 0.0, (len(rows) - 1) * 0.0032 - i * 0.0064, hh * rh / 0.0132, {6: 0.72, 5: 0.80}.get(len(t), 0.92), red, 0.0284) for i, t in enumerate(rows)]
    _T(lib.join(n + "_knob", obs + marks, asm=a), M)
    if n in CABLES:
        st = M @ Vector((0, 0, -0.038))
        pts = [tuple(st), (st.x - 0.012, st.y, st.z)] + CABLES[n]
        lib.tube(n + "_cable", pts, 0.0021 if n == "sw_warm" else 0.0026, seg=10, fillet=0.045, mat="rubber", asm=a)
        if n != "sw_fresh":                                  # through the firewall: rubber grommet on the cab side, ferrule behind it
            e, ri = Vector((X_FW, pts[-1][1], pts[-1][2])), 0.0022 if n == "sw_warm" else 0.0027
            lib.lathe(n + "_grommet", [(ri, -0.0036), (0.0038, -0.0036), (0.0038, 0.0002), (0.0088, 0.0002), (0.0084, 0.0024), (0.0052, 0.0052), (ri, 0.0052)], origin=e, axis=(1, 0, 0),
                      seg=24, closed=True, mat="rubber", asm=a)
            lib.ring(n + "_ferrule", e + Vector((0.0053, 0, 0)), e + Vector((0.0165, 0, 0)), 0.0040, ri, seg=16, mat="zinc", asm=a)
        else:                                  # bare end of the wire, hooked into the lever it moves
            e = Vector(pts[-1])
            d = (e - Vector(pts[-2])).normalized()
            lib.join(n + "_wire", [lib.tube("w", [tuple(e - d * 0.002), tuple(e + d * 0.014)], 0.0008, seg=8, mat="steel"), lib.cyl("w", e + d * 0.014 - Vector((0.004, 0, 0)), e + d * 0.014 + Vector((0.004, 0, 0)), 0.0024, seg=14, mat="zinc")], asm=a)
    return a


def _inset(r, d):
    return r[0] + d, r[1] - d, r[2] + d, r[3] - d


def _prism_raw(name, pts, w0, w1, mat):
    return lib.prism(name, pts, "XY", w0, w1, mat=mat, bevel=0.0)


def _dash():
    da = Asm("int_dash", "Dashboard", G, out=(1, 0, 0.15), info={
        "Construction": "pressed steel, painted body colour",
        "Instruments": "in front of the driver",
        "Fixing": "bolted between the windscreen posts",
    })
    cz = COL_B.z + (XD - COL_B.x) * COL_A.z / COL_A.x       # the column crosses the dash sheet here
    cy = COL_B.y + (XD - COL_B.x) * COL_A.y / COL_A.x
    ncr = 0.036
    arc = [(y, z) for y, z in lib.arc2d(cy, cz, ncr, 180, 0, 24) if z > DASH_Z0 + 0.001]
    nl, nr = (arc[0][0], arc[-1][0]) if arc else (cy, cy)
    outline = lib.fillet2d([(-DASH_Y, DASH_Z0, 0.010), (nl, DASH_Z0, 0)] + [(p[0], p[1], 0) for p in arc] + [(nr, DASH_Z0, 0), (DASH_Y, DASH_Z0, 0.010),
                            (DASH_Y, DASH_Z1, 0.012), (-DASH_Y, DASH_Z1, 0.012)], n=4)
    holes = [_grow2d(CLO, -0.007), _grow2d(GB, -0.006), lib.rect2d(*RAD, 0.004), lib.rect2d(ASH[0] + 0.005, ASH[1] - 0.005, ASH[2] + 0.005, ASH[3] - 0.005, 0.008),
             lib.rect2d(BRK[0] + 0.004, BRK[1] - 0.004, BRK[2] + 0.004, BRK[3] - 0.004, 0.003), lib.rect2d(*HLAMP, 0.002)]
    holes += [lib.circle2d(u, v, 0.0058, 20) for u, v in PLUGS]
    holes += [lib.circle2d(k[2], k[3], LIGHTER_HOLE if k[4] == "lighter" else KNOB_HOLE, 20) for k in KNOBS]
    # no bevel modifier on the big sheet: its weighted normals would shade the long cap triangles
    obs = [lib.prism("dash_sheet", outline, "YZ", X_DASH, XD, holes=holes, mat=PB, bevel=0.0)]
    for i, (ya, yb) in enumerate(((-DASH_Y + 0.004, cy - ncr - 0.004), (cy + ncr + 0.004, DASH_Y - 0.004))):
        obs.append(lib.box(f"dash_lip_{i}", 0.866, XD, ya, yb, DASH_Z0, DASH_Z0 + TH, mat=PB, **SHEET))
    for sy in (-1, 1):                                     # returned ends with the fixing tabs
        ya, yb = sorted((sy * (DASH_Y - TH), sy * DASH_Y))
        obs.append(lib.box(f"dash_end_{sy}", 0.862, XD, ya, yb, DASH_Z0 + 0.010, DASH_Z1 - 0.010, mat=PB, **SHEET))
    for o in (CLO, GB):                                    # the sheet is raised round the cluster and the glovebox
        obs.append(_T(lib.prism("dash_rim", _grow2d(o, 0.0085), "XY", -0.0010, 0.0042, holes=[_grow2d(o, 0.0010)], mat=PB, bevel=0.0020, bevel_seg=3), M_D))
    lib.join("dash_panel", obs, asm=da)
    _heads("dash_bolts", [(0.880, y, DASH_Z0) for y in (-0.52, -0.06, 0.16, 0.36, 0.54)], axis=(0, 0, -1), r=0.006, h=0.004, hexa=True, asm=da)

    # 55404 safety pad: the long roll, with the recessed strip under it ------------------------------------
    tp = Asm("int_dash_pad", "Dash top pad", G, parent=da, out=(0.5, 0, 1), info={"Material": "foam under black vinyl"})
    x0 = XD + 0.0012
    prof = lib.fillet2d([(x0, 1.2855, 0.002), (0.946, 1.2850, 0.018), (0.990, 1.2600, 0.014), (0.984, 1.2280, 0.012), (0.948, 1.2160, 0.012), (0.9115, 1.2110, 0.002), (x0, 1.2110, 0.0)], n=6)
    lib.prism("dash_pad_top", prof, "XZ", -0.6085, 0.6085, mat="int_vinyl", asm=tp, bevel=0.005, bevel_seg=3)
    edge = [(-0.6085, 1.1630, 0.0)]                         # the strip below the roll arches over the cluster and the glovebox
    for o in (CLO, GB):
        up = sorted(p for p in _grow2d(o, 0.0125) if p[1] > 1.1645)
        edge += [(up[0][0] - 0.004, 1.1630, 0.008)] + [(p[0], p[1], 0.0) for p in up] + [(up[-1][0] + 0.004, 1.1630, 0.008)]
    edge += [(0.6085, 1.1630, 0.0), (0.6085, 1.2125, 0.0), (-0.6085, 1.2125, 0.0)]
    _T(lib.prism("dash_pad_strip", lib.fillet2d(edge, n=5), "XY", 0.0012, 0.0078, holes=[lib.rect2d(*HLAMP, 0.002)], mat="int_vinyl", bevel=0.0018, bevel_seg=2, asm=tp), M_D)
    _T(_heads("dash_pad_screws", [(u, 1.1750, 0.0078) for u in (-0.508, -0.196, -0.010, 0.187, 0.500)], r=0.0062, h=0.0030, mat="int_fascia", asm=tp), M_D)
    hl = Asm("int_dash_heater_lamp", "Heater control lamp", G, parent=da, out=(1, 0, 0.2), info={"Lights": "the knobs below it"})      # 81930 (upper)
    hb = lib.rect2d(*_inset(HLAMP, 0.0004), 0.0018)
    tail = [(-0.050, 1.1965, -0.021), (-0.050, 1.1965, -0.030), (-0.040, 1.1850, -0.034), (-0.036, 1.1780, -0.034)]
    _T(lib.join("heater_lamp", [_prism_raw("l", hb, -0.022, 0.0070, "int_fascia"), _prism_raw("l", lib.rect2d(*_inset(HLAMP, 0.0018), 0.001), 0.0069, 0.0074, "plastic_grey"),
                                lib.tube("l", tail, 0.0024, seg=10, fillet=0.006, mat="rubber"), lib.box("l", -0.0415, -0.0305, 1.1600, 1.1785, -0.0390, -0.0290, mat="plastic_white", bevel=0.001)], asm=hl), M_D)

    # 56409: handles of the two windscreen bolts, at the ends of the recessed strip
    hn = Asm("int_dash_handles", "Windscreen bolt handles", G, parent=da, out=(1, 0, 0.3), info={"Location": "both ends of the dash"})
    for sy, sn in ((-1, "L"), (1, "R")):
        c = M_D @ Vector((sy * 0.590, 1.1850, 0.0))
        obs = [lib.cyl("h", c + Vector((0.0100, 0, 0)), c + Vector((0.0240, 0, 0)), 0.0060, seg=18, mat="zinc"), lib.cyl("h", c + Vector((0.0235, 0, 0)), c + Vector((0.0360, 0, 0)), 0.0095, seg=24, edge=0.002,
                                                                                                                      mat="int_knob")]
        for a in (90, 210, 330):
            d = Vector((0, math.cos(math.radians(a)), math.sin(math.radians(a))))
            obs.append(lib.cyl("h", c + Vector((0.0250, 0, 0)) + d * 0.0110, c + Vector((0.0350, 0, 0)) + d * 0.0110, 0.0055, seg=16, edge=0.002, mat="int_knob"))
        lib.join(f"dash_handle_{sn}", obs, asm=hn)

    # lower pads 55493 (left of the column), 55494 (between column and radio), 55492 (the long one) -------------
    def pad(name, steps, asm):
        return _T(lib.prism(name, lib.fillet2d(steps, 0.008, 4), "XY", 0.0012, 0.0340, mat="int_vinyl", bevel=0.009, bevel_seg=4, asm=asm), M_D)

    zb = 1.006
    l1 = Asm("int_dash_pad_lower_L", "Dash lower pad, left", G, parent=da, out=(0.6, 0, -0.6))
    pad("dash_pad_lower_L", [(-0.606, zb), (cy - 0.047, zb), (cy - 0.047, 1.036), (-0.492, 1.036), (-0.508, 1.066), (-0.606, 1.066)], l1)
    l2 = Asm("int_dash_pad_lower_M", "Dash lower pad, middle", G, parent=da, out=(0.6, 0, -0.6))
    pad("dash_pad_lower_M", [(cy + 0.047, zb), (RAD[0] - 0.005, zb), (RAD[0] - 0.005, 1.064), (-0.213, 1.064), (-0.232, 1.036), (cy + 0.047, 1.036)], l2)
    l3 = Asm("int_dash_pad_lower_R", "Dash lower pad, right", G, parent=da, out=(0.6, 0, -0.6))
    pad("dash_pad_lower_R", [(RAD[1] + 0.005, zb), (0.606, zb), (0.606, 1.074), (0.494, 1.074), (0.474, 1.034), (0.212, 1.034), (0.192, 1.064), (RAD[1] + 0.005, 1.064)], l3)

    for k in KNOBS:
        _knob(k[0], k[1], da, *k[2:])

    # 81850: BRAKE | FASTEN BELTS, two red windows in one black frame -------------------------------------------------
    wl = Asm("int_dash_warning_lamp", "Brake and seat-belt lamp", G, parent=da, out=(1, 0, 0), info={"Left": "parking brake, brake fluid", "Right": "fasten seat belts"})
    b = BRK
    um = (b[0] + b[1]) / 2
    wins = [lib.rect2d(b[0] + 0.0055, um - 0.0006, b[2] + 0.0058, b[3] - 0.0058, 0.0012), lib.rect2d(um + 0.0006, b[1] - 0.0055, b[2] + 0.0058, b[3] - 0.0058, 0.0012)]
    obs = [_dprism("w", lib.rect2d(*b, 0.0055), 0.0002, 0.0100, holes=wins, mat="int_fascia", bevel=0.0018),
           _dbox("w", b[0] + 0.005, b[1] - 0.005, b[2] + 0.005, b[3] - 0.005, -0.030, 0.0004, mat="plastic_black", bevel=0.0005)]
    vm = (b[2] + b[3]) / 2
    for w_, rows in zip(wins, (("BRAKE",), ("FASTEN", "BELTS"))):
        obs.append(_dprism("w", _grow2d(w_, -0.0002), 0.0006, 0.0080, mat="int_lamp_red", bevel=0.0008))
        uc = sum(p[0] for p in w_) / len(w_)
        for i, t in enumerate(rows):
            obs.append(_T(_fit("w", t, uc, vm + (len(rows) - 1) * 0.0026 - i * 0.0052, 0.0034, 0.95, "decal_white", 0.0081), M_D))
    tail = [_T(o, M_D @ Matrix.Translation((um, vm, 0))) for o in _plug_end("w", (0, 0, -0.0295), (0.0, -0.014))]
    lib.join("warning_lamp", obs + tail, asm=wl)
    pl = Asm("int_dash_plugs", "Blanking plugs", G, parent=da, out=(1, 0, 0), info={"Material": "rubber", "Close": "the holes of controls this car does not have"})
    for i, (u, v) in enumerate(PLUGS):
        _T(lib.lathe(f"dash_plug_{i}", [(0.0, -0.0050), (0.0050, -0.0050), (0.0064, -0.0035), (0.0055, -0.0022), (0.0055, 0.0003), (0.0082, 0.0003), (0.0082, 0.0026), (0.0070, 0.0040), (0.0052, 0.0040),
                                        (0.0042, 0.0022), (0.0, 0.0018)], origin=(u, v, 0), axis=(0, 0, 1), seg=32, mat="rubber", smooth=40, asm=pl), M_D)
    st = Asm("int_dash_fuel_label", "Unleaded fuel label", G, parent=da, out=(1, 0, 0), info={"Reads": "UNLEADED FUEL ONLY"})
    u, v = -0.510, 1.1265
    _T(lib.join("fuel_label", [lib.prism("l", lib.rect2d(u - 0.0185, u + 0.0185, v - 0.0090, v + 0.0090, 0.001), "XY", 0.0001, 0.0006, mat="decal_white", bevel=0.0),
                               lib.prism("l", lib.rect2d(u - 0.0178, u + 0.0178, v - 0.0083, v + 0.0083, 0.001), "XY", 0.0005, 0.0008, mat="int_fascia", bevel=0.0),
                               _fit("l", "UNLEADED", u, v + 0.0033, 0.0040, 0.92, "decal_white", 0.0008), _fit("l", "FUEL ONLY", u, v - 0.0033, 0.0040, 0.92, "decal_white", 0.0008)], asm=st), M_D)

    # 55453: ribbed cover over the radio opening --------------------------------------------------------------------
    rc = Asm("int_radio_cover", "Radio opening cover", G, parent=da, out=(1, 0, 0), info={"Covers": "the opening for the optional radio"})
    ra = lib.rect2d(RAD[0] - 0.0030, RAD[1] + 0.0030, RAD[2] - 0.0030, RAD[3] + 0.0030, 0.004)
    um, vm = (RAD[0] + RAD[1]) / 2, (RAD[2] + RAD[3]) / 2
    obs = [_dprism("r", ra, 0.0002, 0.0050, mat="int_fascia", bevel=0.0012),
           _dprism("r", _grow2d(ra, -0.0016), 0.0048, 0.0054, holes=[_grow2d(ra, -0.0025)], mat="int_silver", bevel=0.0)]      # photo of the 10/75 car
    hexa = [(um - 0.0070, vm - 0.0188), (um + 0.0070, vm - 0.0188), (um + 0.0105, vm), (um + 0.0070, vm + 0.0188), (um - 0.0070, vm + 0.0188), (um - 0.0105, vm)]
    obs.append(_dprism("r", hexa, 0.0048, 0.0062, mat="int_fascia", bevel=0.0))
    obs.append(_dprism("r", hexa, 0.0060, 0.0066, holes=[_grow2d(hexa, -0.0008)], mat="int_silver", bevel=0.0))
    obs += [_T(_stroke("r", p, q, w_, 0.0061, "int_silver", h=0.0005), M_D) for p, q, w_ in (((um, vm - 0.0135), (um, vm + 0.0120), 0.0030), ((um - 0.0062, vm + 0.0130), (um + 0.0062, vm + 0.0130), 0.0030),
                                                                              ((um - 0.0030, vm - 0.0138), (um + 0.0030, vm - 0.0138), 0.0014))]
    for dv in (-0.0055, 0.0055):
        for a_, b_ in ((RAD[0] + 0.001, um - 0.0125), (um + 0.0125, RAD[1] - 0.001)):
            obs.append(_T(_stroke("r", (a_, vm + dv), (b_, vm + dv), 0.0007, 0.0049, "int_silver", h=0.0005), M_D))
    lib.join("radio_cover", obs, asm=rc)

    # ash tray: silver lid with a black pull ---------------------------------------------------------------------------
    ash = Asm("int_ashtray", "Ash tray", G, parent=da, out=(1, 0, 0))
    a0, a1, b0, b1 = ASH[0] + 0.0065, ASH[1] - 0.0065, ASH[2] + 0.0065, ASH[3] - 0.0065
    tray = [lib.box("t", a0, a1, b0, b0 + 0.0015, -0.046, 0.0, mat="zinc", bevel=0.0), lib.box("t", a0, a1, b0, b1, -0.046, -0.0445, mat="zinc", bevel=0.0),
            lib.box("t", a0, a0 + 0.0015, b0, b1, -0.046, 0.0, mat="zinc", bevel=0.0), lib.box("t", a1 - 0.0015, a1, b0, b1, -0.046, 0.0, mat="zinc", bevel=0.0)]
    _T(lib.join("ashtray_tray", tray, asm=ash), M_D)
    fo = lib.fillet2d([(ASH[0] + 0.006, ASH[2], 0.010), (ASH[1], ASH[2], 0.010), (ASH[1], ASH[3], 0.012), (ASH[0], ASH[3], 0.012)], n=6)
    face = lib.prism("f", fo, "XY", 0.0002, 0.0046, mat="int_silver", bevel=0.0018, bevel_seg=3)
    rim = lib.prism("f", _grow2d(fo, -0.0015), "XY", 0.0044, 0.0058, holes=[_grow2d(fo, -0.0045)], mat="int_silver", bevel=0.0006)
    pull = lib.prism("f", lib.rect2d(0.5 * (ASH[0] + ASH[1]) - 0.011, 0.5 * (ASH[0] + ASH[1]) + 0.025, 1.1065, 1.1165, 0.0049), "XY", 0.0044, 0.0135, mat="int_knob", bevel=0.0025,
                     bevel_seg=3)
    _T(lib.join("ashtray_front", [face, rim, pull], asm=ash), M_D)

    # glovebox: silver D-shaped lid, POCKET knob, lock, shift-pattern plate --------------------------------------------
    gb = Asm("int_glovebox", "Glovebox door", G, parent=da, out=(1, 0, -0.2), info={"Finish": "silver, with the shift-pattern plate"})
    obs = [lib.prism("g", GB, "XY", 0.0028, 0.0060, mat="int_silver", bevel=0.0014, bevel_seg=3),
           lib.prism("g", _grow2d(GB, -0.0015), "XY", 0.0058, 0.0080, holes=[_grow2d(GB, -0.0060)], mat="int_silver", bevel=0.0009)]
    _T(lib.join("glovebox_door", obs, asm=gb), M_D)
    _T(lib.prism("glovebox_packing", _grow2d(GB, 0.0012), "XY", 0.0002, 0.0027, holes=[_grow2d(GB, -0.0065)], mat="rubber", bevel=0.0, asm=gb), M_D)
    uc = 0.339
    kn = [lib.prism("k", lib.rect2d(uc - 0.015, uc + 0.035, 1.1585, 1.1695, 0.0054), "XY", 0.0058, 0.0130, mat="int_knob", bevel=0.0022, bevel_seg=3)]
    t = _text("k", "POCKET", 0.0058, "decal_white")
    t.data.transform(Matrix.Translation((uc + 0.010, 1.1640, 0.0130)))
    _T(lib.join("glovebox_knob", kn + [t], asm=gb), M_D)
    pu0, pu1, pv0, pv1 = uc - 0.083, uc + 0.083, 1.0820, 1.1480
    pl = [lib.prism("p", lib.rect2d(pu0, pu1, pv0, pv1, 0.002), "XY", 0.0060, 0.0070, mat="int_fascia", bevel=0.0)]
    Pu, Pv = (lambda f: pu0 + f * (pu1 - pu0)), (lambda f: pv1 - f * (pv1 - pv0))          # laid out after photo 52
    z = 0.0070
    ln = [((0.013, 0.30), (0.475, 0.30)), ((0.288, 0.19), (0.288, 0.96)), ((0.475, 0.19), (0.475, 0.96)),
          ((0.052, 0.60), (0.165, 0.60)), ((0.225, 0.60), (0.255, 0.60)), ((0.052, 0.60), (0.052, 0.74)), ((0.140, 0.47), (0.140, 0.74)), ((0.255, 0.47), (0.255, 0.74)),
          ((0.325, 0.47), (0.325, 0.74)), ((0.347, 0.80), (0.363, 0.80)), ((0.403, 0.80), (0.416, 0.80))]
    for p, q in ln:
        pl.append(_stroke("p", (Pu(p[0]), Pv(p[1])), (Pu(q[0]), Pv(q[1])), 0.0005, z))
    for t, f, g in (("1", 0.140, 0.40), ("3", 0.255, 0.40), ("N", 0.195, 0.60), ("R", 0.052, 0.80), ("2", 0.140, 0.80), ("4", 0.255, 0.80), ("H2", 0.325, 0.40), ("H4", 0.325, 0.80), ("N", 0.383, 0.80),
                    ("L4", 0.437, 0.80)):
        pl.append(lib.ring("p", (Pu(f), Pv(g), z), (Pu(f), Pv(g), z + 0.0003), 0.0034, 0.0030, seg=24, mat="decal_white"))
        pl.append(_fit("p", t, Pu(f), Pv(g), 0.0026, 0.62 if len(t) > 1 else 0.9, "decal_white", z))
    for t, f, g, hh in (("TRANSMISSION", 0.150, 0.240, 0.0026), ("TRANSFER", 0.381, 0.240, 0.0026), ("LEVER", 0.425, 0.39, 0.0022)):
        pl.append(_fit("p", t, Pu(f), Pv(g), hh, 0.80, "decal_white", z))
    for k, (f, t) in enumerate(((0.490, "H2 (HIGH RANGE AND 4X2): FOR ON-THE ROAD."), (0.490, "H4 (HIGH RANGE AND 4X4): FOR OFF-THE ROAD."), (0.530, ";SANDY, SNOWY OR SLIPPERY ROAD"), (0.530, "(FRONT DRIVE WILL BE ENGAGED)"),
                                (0.490, "L4 (LOW RANGE AND 4X4): FOR THE MAXIMUM"), (0.530, "TRACTION. (FRONT DRIVE WILL BE"), (0.530, "ENGAGED AUTOMATICALLY.)"))):
        o = _fit("p", t, 0.0, Pv(0.255 + 0.104 * k), 0.0024, 0.74, "decal_white", z)
        x0 = min(v.co.x for v in o.data.vertices)
        for v in o.data.vertices:
            v.co.x += Pu(f) - x0
        pl.append(o)
    pl.append(lib.prism("p", lib.rect2d(pu0 + 0.0012, pu1 - 0.0012, pv1 - 0.0125, pv1 - 0.0012, 0.0015), "XY", 0.0069, 0.0072, mat="int_silver", bevel=0.0))
    t = _text("p", "GEAR SHIFTING INSTRUCTIONS", 0.0070, "int_fascia")
    t.data.transform(Matrix.Translation(((pu0 + pu1) / 2, pv1 - 0.0068, 0.0072)))
    pl.append(t)
    pl.append(_heads("p", [(x, y, 0.0069) for x in (pu0 + 0.005, pu1 - 0.005) for y in (pv0 + 0.005, pv1 - 0.004)], r=0.0020, h=0.0010, mat="alu"))
    _T(lib.join("glovebox_shift_plate", pl, asm=gb), M_D)

    bn = Asm("int_glovebox_bin", "Glovebox liner", G, parent=da, out=(-1, 0, 0), info={"Material": "moulded fibreboard"})
    inn = _grow2d(GB, -0.0070)
    w0, w1, t_ = -0.077, -TH - 0.0005, 0.0025
    _T(lib.join("glovebox_bin", [lib.prism("b", inn, "XY", w0, w1, holes=[_grow2d(inn, -t_)], mat="int_fibre", bevel=0.0),
                                 lib.prism("b", inn, "XY", w0 - t_, w0, mat="int_fibre", bevel=0.0)], asm=bn), M_D)

    # demister outlets: two black strips at the foot of the windscreen ----------------------------------------------------
    dm = Asm("int_demister_outlets", "Demister outlets", G, parent=da, out=(0.6, 0, 0.8), info={"Purpose": "warm air to the windscreen"})
    for sy, sn in ((-1, "L"), (1, "R")):
        ya, yb = sorted((sy * 0.036, sy * 0.470))
        o = lib.prism("o", lib.rect2d(ya, yb, 1.3020, 1.3440, 0.014), "YZ", 0.0, 0.0140, mat="int_vinyl", bevel=0.006, bevel_seg=4)
        slot = lib.box("s", 0.0040, 0.0100, ya + 0.03, yb - 0.03, 1.3430, 1.3444, mat="int_fascia", bevel=0.0)
        o = lib.join(f"demister_strip_{sn}", [o, slot], asm=dm)
        for v in o.data.vertices:                           # lean back with the windscreen frame
            v.co.x += 0.9113 + (v.co.z - 1.292) * 0.208
    return da


# ----------------------------------------------------------------------------------------
# instrument cluster (8301)
# ----------------------------------------------------------------------------------------
def _fit(name, txt, x, y, h, cond=1.0, mat="decal_white", z=0.0):
    """Lettering of exactly the height h, its box centred on (x, y); cond narrows it."""
    t = _text(name, txt, 0.01, mat)
    vs = t.data.vertices
    x0, x1, y0, y1 = min(v.co.x for v in vs), max(v.co.x for v in vs), min(v.co.y for v in vs), max(v.co.y for v in vs)
    k = h / (y1 - y0)
    for v in vs:
        v.co = ((v.co.x - (x0 + x1) / 2) * k * cond + x, (v.co.y - (y0 + y1) / 2) * k + y, v.co.z + z)
    return t


def _stroke(name, p, q, w, z, mat="decal_white", w1=None, h=0.0003):
    """Flat stroke from p to q, width w (w1 at q)."""
    p, q = Vector(p), Vector(q)
    d = (q - p).normalized()
    n = Vector((-d.y, d.x))
    e = w if w1 is None else w1
    return lib.prism(name, [tuple(p - n * w / 2), tuple(q - n * e / 2), tuple(q + n * e / 2), tuple(p + n * w / 2)], "XY", z, z + h, mat=mat, bevel=0.0)


def _instrument_panel():
    ip = Asm("int_instrument_panel", "Instrument cluster", G, out=(1, 0, 0.15), info={
        "Instruments": "speedometer, oil pressure, fuel, water temperature, ammeter",
        "Finish": "silver plate",
        "Location": "straight ahead of the driver",
    })
    cu, cv = CL_U, CL_V
    pt = lambda L: [(cu + u, cv + v * KV) for u, v in L]
    win = pt(lib.fillet2d([(-0.0660, 0.0525, 0.009), (0.0660, 0.0525, 0.009), (0.0665, 0.078, 0.022), (0.0484, 0.1165, 0.033), (-0.0484, 0.1165, 0.033), (-0.0665, 0.078, 0.022)], n=8))
    wl = pt(lib.fillet2d([(-0.1075, 0.0190), (-0.0295, 0.0190), (-0.0250, 0.0455), (-0.1040, 0.0455)], 0.0045, 5))
    wr = pt(lib.fillet2d([(0.0295, 0.0190), (0.1075, 0.0190), (0.1040, 0.0455), (0.0250, 0.0455)], 0.0045, 5))
    lamp = pt(lib.fillet2d([(-0.0100, 0.0320), (0.0100, 0.0320), (0.0085, 0.0405), (-0.0085, 0.0405)], 0.0015, 4))
    scr = [(cu + s * 0.0880, cv + 0.0885 * KV) for s in (-1, 1)]
    P0, P1 = 0.0002, 0.0062                                  # the silver plate
    holes = [win, wl, wr, lamp] + [lib.circle2d(u, v, 0.0090, 28) for u, v in scr]
    plate = [lib.prism("p", CLO, "XY", P0, P1, holes=holes, mat="int_silver", bevel=0.0022, bevel_seg=3),
             lib.prism("p", _grow2d(CLO, -0.0015), "XY", P1 - 0.0004, P1 + 0.0016, holes=[_grow2d(CLO, -0.0062)], mat="int_silver", bevel=0.0007)]
    for w, g0, g1 in ((win, 0.0002, 0.0026), (wl, 0.0002, 0.0022), (wr, 0.0002, 0.0022), (lamp, 0.0002, 0.0018)):      # raised bead round every opening
        plate.append(lib.prism("p", _grow2d(w, g1), "XY", P1 - 0.0004, P1 + 0.0011, holes=[_grow2d(w, g0)], mat="int_silver", bevel=0.0005))
    _T(lib.join("ip_plate", plate, asm=ip), M_D)
    ho = pt(lib.fillet2d([(-0.1092, 0.0130), (-0.0285, 0.0130), (-0.0230, 0.0270), (0.0230, 0.0270), (0.0285, 0.0130), (0.1092, 0.0130), (0.1095, 0.0500), (0.0840, 0.1185), (-0.0840, 0.1185),
                          (-0.1095, 0.0500)], 0.006, 5))     # housing behind the plate, open at the front
    hw = -0.040
    walls = lib.prism("h", ho, "XY", hw, -0.0002, holes=[_grow2d(ho, -0.0014)], mat="plastic_white", bevel=0.0)
    back = lib.prism("h", ho, "XY", hw - 0.0015, hw, mat="plastic_white", bevel=0.0)
    conn = lib.box("h", cu + 0.030, cu + 0.062, cv + 0.060, cv + 0.080, hw - 0.010, hw - 0.001, mat="plastic_black", bevel=0.001)
    _T(lib.join("ip_housing", [walls, back, conn], asm=ip), M_D)

    il = Asm("int_ip_lamps", "Indicator lamps", G, parent=ip, out=(1, 0, 0.1), info={"Blue": "high beam"})
    obs = []
    for u, v in scr:                                         # round recess with a cross-slotted centre
        obs.append(lib.lathe("l", [(0.0062, -0.006), (0.0088, -0.006), (0.0088, 0.0064), (0.0106, 0.0068), (0.0104, 0.0078), (0.0082, 0.0080), (0.0070, 0.0064), (0.0062, 0.0010)],
                             origin=(u, v, 0), axis=(0, 0, 1), seg=32, closed=True, mat="int_silver", smooth=40))
        obs.append(lib.lathe("l", [(0.0, -0.005), (0.0062, -0.005), (0.0062, 0.0020), (0.0035, 0.0034), (0.0, 0.0036)], origin=(u, v, 0), axis=(0, 0, 1), seg=24, mat="zinc"))
        obs.append(_boxes("l", [(u - 0.0042, u + 0.0042, v - 0.0006, v + 0.0006, 0.0034, 0.0038), (u - 0.0006, u + 0.0006, v - 0.0042, v + 0.0042, 0.0034, 0.0038)], mat="int_fascia"))
    obs.append(lib.prism("l", _grow2d(lamp, -0.0003), "XY", -0.006, 0.0048, mat="int_lamp_blue", bevel=0.0008))
    _T(lib.join("ip_lamp_lenses", obs, asm=il), M_D)

    # speedometer 83100-60072 (02/1976 - 01/1979), laid out after frontal photos of a US one: large mph numerals outside a white
    # outline, small km/h numerals inside it, odometer under the hub; the needle rests on 0 -----------------------------------
    sp = Asm("int_ip_speedo", "Speedometer", G, parent=ip, out=(1, 0, 0.1), info={
        "Scale": "0 to 100 mph, km/h inside", "Drive": "flexible cable from the transfer case", "Odometer": "total distance"})
    zd = -0.0085                                             # plane of the dial
    Md = M_D @ Matrix.Translation((SP_PIV[0], SP_PIV[1], zd))
    shade = lib.prism("b", _grow2d(win, 0.0015), "XY", zd, -0.0004, holes=[_grow2d(win, -0.0002)], mat="int_fascia", bevel=0.0)
    can = lib.cyl("b", (*SP_PIV, -0.036), (*SP_PIV, zd - 0.0005), 0.030, seg=36, edge=0.002, mat="zinc")
    _T(lib.join("int_ip_speedo_body", [shade, can], asm=sp), M_D)
    zs = SPEEDO_CABLE_END[0] - XD                          # a threaded stub, open at the end: the cable's core sits in it
    _T(lib.lathe("int_ip_speedo_drive", [(0.0, -0.0418), (0.0075, -0.0418), (0.0075, zs), (0.0046, zs), (0.0046, zs + 0.0090), (0.0, zs + 0.0090)], origin=(*SP_PIV, 0.0),
                 axis=(0, 0, 1), seg=24, mat="zinc", asm=sp), M_D)
    K = 0.1325 / 1355                                        # metres per pixel of the photo, its window = x 50..1405, y 35..755
    px = lambda x, y: (cu + (x - 727.5) * K, cv + 0.0525 * KV + (755 - y) * K)
    Md = M_D @ Matrix.Translation((0, 0, zd))
    GREY = "int_dial_grey"
    ex = [lib.prism("d", _grow2d(win, 0.0012), "XY", 0.0, 0.0016, mat="dial_face", bevel=0.0)]
    zf = 0.0017
    band = [px(x, y) for x, y in lib.fillet2d([(366, 730, 22), (392, 455, 60), (434, 318, 55), (600, 272, 150), (757, 260, 300), (912, 270, 150), (1066, 314, 55), (1096, 455, 60),
                                               (1130, 730, 22)], n=8)]
    ex.append(lib.prism("i", band, "XY", zf, zf + 0.0004, holes=[_grow2d(band, -16 * K)], mat="decal_white", bevel=0.0))
    for x, y, a, big in ((380, 592, 180, 1), (395, 440, 176, 0), (432, 324, 140, 1), (535, 288, 102, 0), (642, 268, 95, 1), (757, 262, 90, 0), (872, 268, 86, 1), (975, 287, 78, 0),
                         (1066, 322, 42, 1), (1094, 440, 4, 0), (1113, 568, 0, 1)):      # every 10 mph, pointing outwards
        c, d, L = math.cos(math.radians(a)), math.sin(math.radians(a)), 34 if big else 24
        ex.append(_stroke("t", px(x, y), px(x + c * L, y - d * L), (15 if big else 9) * K, zf))
    for t, x, y in (("0", 297, 592), ("20", 345, 262), ("40", 632, 172), ("60", 877, 177), ("80", 1150, 262), ("100", 1226, 568)):
        ex.append(_fit("n", t, *px(x, y), 108 * K, 0.60, GREY, zf))
    ex.append(_fit("m", "mph", *px(205, 690), 58 * K, 0.85, GREY, zf))
    for t, x, y in (("0", 486, 530), ("20", 503, 428), ("40", 595, 384), ("60", 680, 364), ("80", 755, 360), ("100", 832, 364), ("120", 918, 384), ("140", 990, 436), ("160", 1010, 556)):
        ex.append(_fit("k", t, *px(x, y), 40 * K, 0.66, GREY, zf))
    for x, y in ((435, 530), (455, 412), (580, 328), (683, 312), (755, 309), (828, 313), (925, 330), (1040, 408), (1062, 553)):
        ex.append(_stroke("k", px(x - 7, y), px(x + 7, y), 14 * K, zf, GREY))
    ex.append(_fit("m", "km/h", *px(500, 628), 36 * K, 0.85, GREY, zf))
    ex.append(_stroke("m", px(665, 44), px(848, 44), 15 * K, zf))
    for s, x in ((-1, 150), (1, 1303)):                      # unlit turn-signal arrows
        ex.append(lib.prism("a", [px(x, 466), px(x - s * 62, 420), px(x - s * 62, 512)], "XY", zf, zf + 0.0003, mat="int_lamp_off", bevel=0.0))
    (x0, y0), (x1, y1) = px(598, 606), px(902, 530)
    ex.append(lib.box("o", x0, x1, y0, y1, 0.0014, 0.0021, mat="plastic_black", bevel=0.0))
    w = (x1 - x0) / 6
    for i, d in enumerate("072615"):
        ex.append(lib.box("od", x0 + w * i + 0.0002, x0 + w * (i + 1) - 0.0002, y0 + 0.0004, y1 - 0.0004, 0.0020, 0.0024, mat="decal_white" if i == 5 else "int_fascia", bevel=0.0))
        ex.append(_fit("od", d, x0 + w * (i + 0.5), (y0 + y1) / 2, 46 * K, 0.8, "int_fascia" if i == 5 else "decal_white", 0.0025))
    for x, y in ((642, 452), (866, 452)):                    # screws of the dial
        ex.append(lib.cyl("sc", (*px(x, y), 0.0016), (*px(x, y), 0.0024), 17 * K, seg=16, mat="plastic_black"))
    _T(lib.join("int_ip_speedo_face", ex, asm=sp), Md)
    piv, tip = px(770, 463), px(402, 552)
    nd = [_stroke("n", piv, tip, 22 * K, 0.0046, "int_needle", 9 * K, 0.0008), lib.cyl("n", (*piv, 0.0030), (*piv, 0.0068), 66 * K, seg=32, edge=0.0005, mat="plastic_black")]
    _T(lib.join("int_ip_speedo_needle", nd, asm=sp), Md)
    _T(lib.prism("int_ip_speedo_glass", _grow2d(win, -0.0004), "XY", 0.0006, 0.0018, mat="glass", bevel=0.0, asm=sp), M_D)

    # the two wide windows, two gauges in each (same photos): flat white scales with both ends bent up. Engine off: oil, fuel and
    # temperature rest at the left end, the ammeter stands upright in the middle ----------------------------------------------
    cg = Asm("int_ip_combo", "Oil, fuel, temperature and ammeter gauges", G, parent=ip, out=(1, 0, 0.1), info={"Left": "oil pressure, fuel", "Right": "water temperature, ammeter"})
    zd = -0.0050
    body, face, glass, needles = [], [], [], []
    for w, names in ((wl, (("OIL", "L", "H", (0.5, 0.86)), ("FUEL", "E", "F", (0.5,)))), (wr, (("TEMP", "C", "H", (0.33, 0.67)), ("AMP", "\u221230", "30+", (0.5,))))):
        body.append(lib.prism("b", _grow2d(w, 0.0015), "XY", zd, -0.0004, holes=[_grow2d(w, -0.0002)], mat="int_fascia", bevel=0.0))
        body.append(lib.prism("b", _grow2d(w, -0.002), "XY", -0.030, zd - 0.0004, mat="zinc", bevel=0.001))
        face.append(lib.prism("f", _grow2d(w, 0.0012), "XY", zd, zd + 0.0012, mat="int_fascia", bevel=0.0))
        glass.append(lib.prism("g", _grow2d(w, -0.0004), "XY", 0.0006, 0.0018, mat="glass", bevel=0.0))
        uu = [p[0] for p in w]
        um = (min(uu) + max(uu)) / 2
        zf = zd + 0.0021
        for s, (nm, lo, hi, tk) in zip((-1, 1), names):
            x, yb = um + s * 0.0191, cv + 0.0300 * KV
            face.append(lib.prism("f", lib.rect2d(x - 0.0184, x + 0.0184, cv + 0.0278 * KV, cv + 0.0450 * KV, 0.0012), "XY", zd + 0.0010, zf, mat="dial_face", bevel=0.0003))
            face.append(_fit("n", nm, x, cv + 0.0233 * KV, 0.0044, 0.95, GREY, zd + 0.0013))
            line = [(x - 0.0122, yb + 0.0058), (x - 0.0088, yb), (x + 0.0088, yb), (x + 0.0122, yb + 0.0058)]
            for p, q in zip(line, line[1:]):
                face.append(_stroke("n", p, q, 0.0010, zf))
            for f in tk:
                xt = x - 0.0088 + 0.0176 * f
                face.append(_stroke("n", (xt, yb), (xt, yb + 0.0030), 0.0009, zf))
            for t, dx in ((lo, -1), (hi, 1)):
                face.append(_fit("n", t, x + dx * 0.0118, yb + 0.0082, 0.0030, 0.85, GREY, zf))
            if nm == "AMP":
                face.append(_fit("n", "A", x, yb + 0.0094, 0.0024, 0.9, GREY, zf))
                needles.append((nm.lower(), (x, yb - 0.0010), (x, yb + 0.0085)))
            else:
                needles.append((nm.lower(), (x - 0.0103, yb - 0.0004), (x - 0.0141, yb + 0.0062)))
    _T(lib.join("int_ip_combo_body", body, asm=cg), M_D)
    _T(lib.join("int_ip_combo_face", face, asm=cg), M_D)
    for nm, p, q in needles:
        _T(_stroke(f"int_ip_combo_needle_{nm}", p, q, 0.0014, zd + 0.0034, "int_needle", 0.0008, 0.0007), M_D)
        cg.add(bpy.data.objects[f"int_ip_combo_needle_{nm}"])
    _T(lib.join("int_ip_combo_glass", glass, asm=cg), M_D)


# ----------------------------------------------------------------------------------------
# steering column (4501) and wheel
# ----------------------------------------------------------------------------------------
def _rrect(hx, hy, r, z, n=5):
    return [Vector((x, y, z)) for x, y in lib.rect2d(-hx, hx, -hy, hy, r, n)]


def _steering():
    co = Asm("int_steering_column", "Steering column", G, out=tuple(COL_A * 0.8 + Vector((0, 0, 0.3))),
             info={"Construction": "shaft in a tube, clamped under the dash", "Switches": "turn-signal stalk and ignition lock"})
    s_tube0, s_tube1 = 0.032, COL_LEN - 0.120
    _T(lib.ring("column_tube", (0, 0, s_tube0), (0, 0, s_tube1), 0.0210, 0.0180, seg=28, mat=BLK, asm=co), M_COL)
    # the shaft starts in the firewall hole, end to end with the lower shaft of axles.py on the same line
    shaft = lib.cyl("column_shaft_bar", (0, 0, 0.0002), (0, 0, COL_LEN - 0.030), 0.0095, seg=20, mat="steel")
    thr = lib.cyl("column_shaft_thread", (0, 0, COL_LEN - 0.030), (0, 0, COL_LEN - 0.012), 0.0065, seg=16, mat="steel")
    _T(lib.join("column_shaft", [shaft, thr], asm=co), M_COL)

    # 45253: cover plate on the firewall with an oblique socket for the tube --------------------------------
    fp = Asm("int_column_firewall_plate", "Column firewall plate", G, parent=co, out=(1, 0, 0))
    pc = _col_pt((X_FW + 0.002 - COL_B.x) / COL_A.x)
    plate = lib.prism("column_plate_sheet", lib.rect2d(pc.y - 0.056, pc.y + 0.056, pc.z - 0.062, pc.z + 0.068, 0.012), "YZ", X_FW, X_FW + 0.004,
                      holes=[_ellipse2d(pc.y, pc.z, 0.0175, 0.0175 / COL_A.x + 0.003)], mat=BLK, bevel=0.001)
    cup = _T(lib.ring("column_plate_cup", (0, 0, -0.030), (0, 0, 0.058), 0.0265, 0.0214, seg=28, mat=BLK), M_COL)
    lib.boolean_cut(cup, [lib.box("cut", 0.45, X_FW + 0.0035, COL_B.y - 0.1, COL_B.y + 0.1, 0.70, 1.00, bevel=0.0)])
    lib.join("column_plate", [plate, cup], asm=fp)
    _T(lib.ring("column_plate_seal", (0, 0, 0.058), (0, 0, 0.066), 0.0290, 0.0212, seg=28, mat="rubber", asm=fp), M_COL)
    _heads("column_plate_bolts", [(X_FW + 0.004, pc.y + sy * 0.044, pc.z + dz) for sy in (-1, 1) for dz in (-0.050, 0.056)], axis=(1, 0, 0), r=0.006, h=0.004, hexa=True,
           asm=fp)

    # 45807: clamp under the lower edge of the dash ------------------------------------------------------------
    cl = Asm("int_column_clamp", "Column dash clamp", G, parent=co, out=(0, 0, -1), info={"Location": "in the notch of the dash lower edge"})
    s_c = (0.884 - COL_B.x) / COL_A.x
    c = _col_pt(s_c)
    strap = _T(lib.ring("column_clamp_strap", (0, 0, s_c - 0.012), (0, 0, s_c + 0.012), 0.0268, 0.0236, seg=32, mat=BLK), M_COL)
    liner = _T(lib.ring("column_clamp_liner", (0, 0, s_c - 0.014), (0, 0, s_c + 0.014), 0.0235, 0.0212, seg=28, mat="rubber"), M_COL)
    ears = []
    for sg in (-1, 1):
        ya, yb = sorted((c.y + sg * 0.0255, c.y + sg * 0.066))
        ears.append(lib.box("e", c.x - 0.011, c.x + 0.011, ya, yb, DASH_Z0 - 0.0045, DASH_Z0 - 0.0004, mat=BLK, bevel=0.0008))
    lib.join("column_clamp", [strap, liner] + ears, asm=cl)
    _heads("column_clamp_bolts", [(c.x, c.y + sg * 0.053, DASH_Z0 - 0.0045) for sg in (-1, 1)], axis=(0, 0, -1), r=0.006, h=0.004, hexa=True, asm=cl)

    # 45281: two-half housing round the top of the column, stalk on its left, lock on its right ---------------------
    s0, s1 = COL_LEN - 0.268, COL_LEN - 0.060
    sw = Asm("int_column_switch", "Column housing and turn-signal switch", G, parent=co, out=tuple(COL_A), info={"Stalk": "direction indicators"})
    st = ((s0, 0.0285, 0.0265, 0.010), (s0 + 0.010, 0.0330, 0.0310, 0.012), (s0 + 0.105, 0.0385, 0.0370, 0.014), (s1 - 0.012, 0.0430, 0.0420, 0.016), (s1, 0.0400, 0.0390, 0.016))
    out = [_rrect(hx, hy, r, z) for z, hx, hy, r in st]
    inn = [_rrect(max(hx - 0.0025, 0.022), max(hy - 0.0025, 0.022), r, z) for z, hx, hy, r in st]
    sh = lib.loft("column_housing", out + inn[::-1] + [out[0]], cap=False, mat="int_fascia", smooth=40)
    core = lib.ring("column_switch_core", (0, 0, s1 - 0.052), (0, 0, s1 - 0.002), 0.0360, 0.0110, seg=32, mat="plastic_black")
    _T(lib.join("column_housing", [sh, core], asm=sw), M_COL)
    ss = s1 - 0.034
    arm = lib.tube("column_stalk_arm", [(-0.036, 0.004, ss), (-0.090, 0.010, ss + 0.010), (-0.150, 0.014, ss + 0.020)], 0.0042, seg=14, fillet=0.03, mat="chrome")
    tip = lib.lathe("column_stalk_knob", [(0.0, 0.0), (0.0055, 0.001), (0.0080, 0.010), (0.0090, 0.028), (0.0065, 0.036), (0.0, 0.037)], origin=(-0.144, 0.0136, ss + 0.0190),
                    axis=(-0.985, 0.06, 0.16), seg=20, mat="int_knob")
    _T(lib.join("column_stalk", [arm, tip], asm=sw), M_COL)

    ig = Asm("int_ignition_switch", "Ignition switch", G, parent=co, out=(0, 0.8, 0.3),
             info={"Location": "on the right of the steering column", "Functions": "ignition, starter, steering lock"})
    p0, p1 = Vector((0.036, -0.012, s0 + 0.110)), Vector((0.074, -0.026, s0 + 0.126))
    dd = (p1 - p0).normalized()
    _T(lib.cyl("ignition_barrel", p0, p1, 0.0165, seg=28, edge=0.002, mat="int_fascia", asm=ig), M_COL)
    _T(lib.ring("ignition_face", p1, p1 + dd * 0.003, 0.0130, 0.0035, seg=24, mat="chrome", asm=ig), M_COL)
    key_b = _sweep("ignition_key_blade", [p1, p1 + dd * 0.020], 0.007, 0.002, wdir=(0, 1, 0), mat="steel")
    kc, kn = p1 + dd * 0.030, dd.cross(Vector((0, 1, 0))).normalized()
    key_h = lib.ring("ignition_key_head", kc - kn * 0.0013, kc + kn * 0.0013, 0.0125, 0.0030, seg=32, mat="steel")
    _T(lib.join("ignition_key", [key_b, key_h], asm=ig), M_COL)

    # steering wheel: thin black rim, three flat spokes with silver slotted plates, black padded hub ------------------------
    wh = Asm("int_steering_wheel", "Steering wheel", G, out=tuple(COL_A), info={"Type": "three-spoke, thin black rim", "Fixing": "splined to the shaft, single nut"})
    rr = 0.0118
    Rr = WHEEL_R - rr
    prof = [(Rr + rr * math.cos(2 * math.pi * i / 18), rr * math.sin(2 * math.pi * i / 18)) for i in range(18)]
    rim = lib.lathe("wheel_rim", prof, axis=(0, 0, 1), seg=120, closed=True, mat="int_knob", smooth=60)
    bm = bmesh.new()                                        # finger grips on the back of the rim
    for i in range(72):
        a = 2 * math.pi * i / 72
        res = bmesh.ops.create_uvsphere(bm, u_segments=8, v_segments=6, radius=0.0046)
        bmesh.ops.transform(bm, matrix=Matrix.Translation((math.cos(a) * (Rr + 0.002), math.sin(a) * (Rr + 0.002), -rr * 0.82)), verts=res["verts"])
    grips = lib.obj_from_bm("wheel_rim_grips", bm, mat="int_knob", smooth=60)
    _T(lib.join("wheel_rim", [rim, grips], asm=wh), M_WHEEL)
    obs = [lib.lathe("wheel_hub", [(0.0105, -0.056), (0.030, -0.056), (0.040, -0.048), (0.047, -0.036), (0.047, -0.024), (0.0105, -0.024)], axis=(0, 0, 1), seg=40, closed=True,
                     mat="int_fascia")]
    horn = []
    for i, ang in enumerate((-4, 184, 270)):
        ca, sa = math.cos(math.radians(ang)), math.sin(math.radians(ang))
        P = lambda q, z: (ca * q, sa * q, z)
        pts = [P(0.030, -0.032), P(0.075, -0.027), P(0.140, -0.013), P(WHEEL_R - 0.0155, -0.002)]
        obs.append(_sweep(f"wheel_spoke_{i}", pts, lambda t: 0.040 - 0.010 * t, 0.0075, wdir=(-sa, ca, 0), fillet=0.05, ell=16, mat="int_fascia", smooth=60))
        a, b = Vector(P(0.083, -0.0218)), Vector(P(0.146, -0.0083))
        d = (b - a).normalized()
        n_ = Vector((-sa, ca, 0)).cross(d)
        n_ = n_ if n_.z > 0 else -n_
        obs.append(_sweep(f"wheel_spoke_plate_{i}", [a, b], 0.0200, 0.0030, wdir=(-sa, ca, 0), mat="int_fascia", bevel=0.0008))
        obs.append(_sweep(f"wheel_spoke_slot_{i}", [a + d * 0.012 + n_ * 0.0012, b - d * 0.012 + n_ * 0.0012], 0.0060, 0.0012, wdir=(-sa, ca, 0), mat="int_knob"))
        # 45129 / 45131 / 45189 (fig. 45-04): one oblong horn button near the outer end of every spoke, with a horn on it
        o_ = a + (b - a) * 0.70 + n_ * 0.0012
        v_ = Vector((-sa, ca, 0))
        F_ = Matrix(((d.x, v_.x, n_.x, o_.x), (d.y, v_.y, n_.y, o_.y), (d.z, v_.z, n_.z, o_.z), (0, 0, 0, 1)))
        horn.append(_T(lib.prism("h", lib.rect2d(-0.0125, 0.0125, -0.0070, 0.0070, 0.0066, 6), "XY", 0.0002, 0.0034, mat="int_knob", bevel=0.0010), F_))
        horn.append(_T(lib.prism("h", [(-0.0040, -0.0010), (0.0015, -0.0010), (0.0068, -0.0040), (0.0068, 0.0040), (0.0015, 0.0010), (-0.0040, 0.0010)], "XY", 0.0034, 0.0037, mat="int_silver", bevel=0.0), F_))
        horn.append(_T(lib.prism("h", lib.circle2d(-0.0058, 0.0, 0.0023, 16), "XY", 0.0034, 0.0037, mat="int_silver", bevel=0.0), F_))
    _T(lib.join("wheel_spider", obs, asm=wh), M_WHEEL)
    _T(_heads("wheel_nut", [(0, 0, -0.0238)], r=0.0115, h=0.0085, hexa=True, asm=wh), M_WHEEL)
    hs = Asm("int_horn_switches", "Horn buttons", G, parent=wh, out=tuple(COL_A), info={"Quantity": "3, one on each spoke"})
    _T(lib.join("horn_switches", horn, asm=hs), M_WHEEL)
    hb = Asm("int_horn_button", "Steering wheel pad", G, parent=wh, out=tuple(COL_A), info={"Material": "soft black rubber"})
    _T(lib.lathe("horn_button", [(0.0, -0.0060), (0.0250, -0.0060), (0.0400, -0.0100), (0.0400, -0.0230), (0.0450, -0.0230), (0.0480, -0.0100), (0.0475, 0.0010), (0.0430, 0.0085),
                                 (0.0350, 0.0115), (0.0280, 0.0090), (0.0240, 0.0030), (0.0180, -0.0010), (0.0, -0.0020)], axis=(0, 0, 1), seg=56, mat="int_foam", smooth=60, asm=hb), M_WHEEL)
    # blue emblem in the middle, as on the US cars of 10/75, 5/78 and 12/78
    em = [lib.cyl("e", (0, 0, -0.0030), (0, 0, 0.0002), 0.0172, seg=40, mat="int_emblem"), lib.ring("e", (0, 0, -0.0020), (0, 0, 0.0010), 0.0184, 0.0168, seg=40, mat="chrome")]
    for p, q, w, w1 in (((-0.0105, 0.0052), (0.0105, 0.0052), 0.0024, None), ((-0.0105, 0.0052), (-0.0020, -0.0015), 0.0022, 0.0014), ((0.0105, 0.0052), (0.0020, -0.0015), 0.0022, 0.0014),
                        ((0.0, 0.0050), (0.0, -0.0115), 0.0026, 0.0048)):
        em.append(_stroke("e", p, q, w, 0.0001, "int_silver", w1, 0.0007))
    _T(lib.join("horn_emblem", em, asm=hb), M_WHEEL)


# ----------------------------------------------------------------------------------------
# pedals
# ----------------------------------------------------------------------------------------
PED_X, PED_Z = 0.731, 1.095                    # pedal shaft axis
# the cab floor is at S.Z_FLOOR 0.585 (was 0.660): the arms reach 75 mm lower and keep the pads 0.14 m over the floor
PED_ARM = [(PED_X, PED_Z), (0.739, 1.020), (0.757, 0.930), (0.790, 0.840), (0.836, 0.765), (0.878, 0.727)]
Z_ROD = S.P_BRAKE_BOOSTER[2]                   # height of both master-cylinder pushrods


def _pad_rubber(key, Mp, w, h, asm, oval=False):
    """Pedal rubber; oval = the big ribbed pads of the clutch and brake."""
    if oval:
        rc = h * 0.36
        pad = lib.prism(key + "_pad_body", lib.rect2d(-w / 2, w / 2, -h / 2, h / 2, rc, 8), "XY", -0.0060, 0.0030, mat="rubber", bevel=0.0015, bevel_seg=2)
        nr = int(w / 0.0085)
        specs = []
        for i in range(nr):
            x = -w / 2 + 0.007 + i * (w - 0.014) / (nr - 1)
            d = max(0.0, abs(x) - (w / 2 - rc))
            hy = h / 2 - 0.002 - (rc - math.sqrt(max(0.0, rc ** 2 - d * d)))
            specs.append((x - 0.0024, x + 0.0024, -hy, hy, 0.0028, 0.0068))
        ridges = _boxes(key + "_pad_ridges", specs, mat="rubber")
    else:
        pad = lib.prism(key + "_pad_body", lib.rect2d(-w / 2, w / 2, -h / 2, h / 2, 0.007, 5), "XY", -0.0060, 0.0030, mat="rubber", bevel=0.0015, bevel_seg=2)
        rings = []
        for d in (0.006, 0.0125):
            o = lib.rect2d(-w / 2 + d, w / 2 - d, -h / 2 + d * 1.25, h / 2 - d * 1.25, max(0.003, w / 2 - d - 0.0005), 7)
            rings.append(lib.prism("r", o, "XY", 0.0028, 0.0050, holes=[_grow2d(o, -0.0022)], mat="rubber", bevel=0.0))
        ridges = lib.join("r", rings)
    return _T(lib.join(key + "_pad", [pad, ridges], asm=asm), Mp)


def _pushrod(key, y, x_arm, asm):
    rod = lib.cyl(key + "_rod_bar", (x_arm - 0.0100, y, Z_ROD), (X_FW - 0.001, y, Z_ROD), 0.0048, seg=14, mat="zinc")
    clv = [lib.box("c", x_arm - 0.009, x_arm + 0.008, y + d - 0.0011, y + d + 0.0011, Z_ROD - 0.008, Z_ROD + 0.008, mat="zinc", bevel=0.0006) for d in (-0.0068, 0.0068)]
    clv.append(lib.box("c", x_arm - 0.016, x_arm - 0.0125, y - 0.0079, y + 0.0079, Z_ROD - 0.008, Z_ROD + 0.008, mat="zinc", bevel=0.0006))
    clv += [lib.box("c", x_arm - 0.013, x_arm - 0.008, y + d - 0.0011, y + d + 0.0011, Z_ROD - 0.008, Z_ROD + 0.008, mat="zinc", bevel=0.0) for d in (-0.0068, 0.0068)]
    lib.join(key + "_pushrod", [rod] + clv, asm=asm)
    lib.lathe(key + "_boot", [(0.0055, 0.026), (0.0100, 0.023), (0.0200, 0.006), (0.0220, 0.0), (0.0055, 0.0)], origin=(X_FW, y, Z_ROD), axis=(1, 0, 0), seg=24, closed=True,
              mat="rubber", smooth=50, asm=asm)


def _hung_pedal(key, label, parent, y_arm, y_pad, info):
    a = Asm(key, label, G, parent=parent, out=(1, 0, -0.2), info=info)
    line = _smooth2d(PED_ARM, 0.05)
    arm = lib.prism(key + "_arm_bar", _strip2d(line, 0.022, 0.015), "XZ", y_arm - 0.0045, y_arm + 0.0045, mat=BLK, bevel=0.0012, bevel_seg=1)
    for v in arm.data.vertices:                             # the arm is set over towards its pad below the pushrod
        t = min(1.0, max(0.0, (0.985 - v.co.z) / 0.15))
        v.co.y += (y_pad - y_arm) * t * t * (3 - 2 * t)
    boss = lib.ring(key + "_arm_boss", (PED_X, y_arm - 0.012, PED_Z), (PED_X, y_arm + 0.012, PED_Z), 0.0135, 0.0082, seg=24, mat=BLK)
    pad_n = Vector((0.74, 0, 0.67)).normalized()
    pad_c = Vector((PED_ARM[-1][0], y_pad, PED_ARM[-1][1])) + pad_n * 0.010
    Mp = _frame(pad_c, (0, 1, 0), pad_n)
    plate = _T(lib.box(key + "_arm_plate", -0.028, 0.028, -0.022, 0.022, -0.0105, -0.0062, mat=BLK, bevel=0.001), Mp)
    pin = lib.cyl(key + "_arm_pin", (0.742, y_arm - 0.019, 1.046), (0.742, y_arm + 0.001, 1.046), 0.003, seg=10, mat=BLK)
    rpin = lib.cyl(key + "_rod_pin", (0.739, y_arm - 0.0100, Z_ROD), (0.739, y_arm + 0.0100, Z_ROD), 0.0035, seg=12, mat="zinc")
    lib.join(key + "_arm", [arm, boss, plate, pin, rpin], asm=a)
    _pad_rubber(key, Mp, 0.078, 0.054, a, oval=True)
    lib.spring(key + "_spring", (X_FW + 0.004, y_arm - 0.0155, 1.060), 0.0045, 0.0010, 0.048, turns=14, seg=6, per_turn=10, axis=(1, 0, -0.27), mat="steel", asm=a)
    return a


def _pedals():
    pd = Asm("int_pedals", "Pedal assembly", G, out=(1, 0, -0.2), info={
        "Layout": "pendant clutch and brake pedals on one shaft",
        "Brakes": "hydraulic, vacuum booster",
        "Clutch": "hydraulic",
    })
    yb = S.P_BRAKE_BOOSTER[1]
    y0, y1 = -0.634, -0.425
    # 47123 for the tandem master cylinder (fig. 47-01): a pressed hood that slopes down from the firewall, an oval opening in its top, a raised
    # seat over the shaft, feet turned out at the four corners
    back = lib.box("pedal_bracket_back", X_FW, X_FW + 0.003, y0, y1, 1.045, 1.150, mat=BLK, bevel=0.001)
    cheek = lib.fillet2d([(X_FW + 0.003, 1.050), (X_FW + 0.003, 1.149), (PED_X + 0.012, 1.118), (PED_X + 0.018, PED_Z), (PED_X + 0.006, 1.074)], 0.006)
    obs = [back]
    for i, y in enumerate((y0, y1 - 0.003)):
        obs.append(lib.prism(f"pedal_bracket_cheek_{i}", cheek, "XZ", y, y + 0.003, mat=BLK, bevel=0.0008))
    a0, a1 = Vector((X_FW + 0.001, 0, 1.1500)), Vector((PED_X + 0.013, 0, 1.1190))
    ax_ = (a1 - a0).normalized()
    top = lib.prism("pedal_bracket_top", lib.rect2d(0.0, (a1 - a0).length, y0, y1, 0.004), "XY", -0.0025, 0.0, holes=[lib.rect2d(0.010, 0.040, -0.556, -0.494, 0.0148, 8)], mat=BLK, bevel=0.0006)
    obs.append(_T(top, Matrix.Translation(a0) @ Matrix((ax_, (0, 1, 0), ax_.cross(Vector((0, 1, 0))))).transposed().to_4x4()))
    obs.append(lib.prism("pedal_bracket_lip", lib.rect2d(y0, y1, 1.104, 1.120, 0.003), "YZ", PED_X + 0.0115, PED_X + 0.0140, mat=BLK, bevel=0.0006))
    feet = [(s_ * 1.0, z) for s_ in (-1, 1) for z in (1.062, 1.136)]
    for s_, z in feet:
        ya_, yb__ = sorted(((y0 if s_ < 0 else y1) - s_ * 0.002, (y0 if s_ < 0 else y1) + s_ * 0.022))
        obs.append(lib.prism("pedal_bracket_foot", lib.rect2d(ya_, yb__, z - 0.011, z + 0.011, 0.005), "YZ", X_FW + 0.0001, X_FW + 0.003, mat=BLK, bevel=0.0006))
    lib.join("pedal_bracket", obs, asm=pd)
    _heads("pedal_bracket_foot_bolts", [(X_FW + 0.003, (y0 if s_ < 0 else y1) + s_ * 0.012, z) for s_, z in feet], axis=(1, 0, 0), r=0.0055, h=0.004, hexa=True, asm=pd)
    lib.cyl("pedal_shaft", (PED_X, y0 - 0.006, PED_Z), (PED_X, y1 + 0.006, PED_Z), 0.0080, seg=16, edge=0.001, mat="zinc", asm=pd)
    _heads("pedal_bracket_bolts", [(X_FW + 0.003, y, 1.138) for y in (y0 + 0.022, -0.53, y1 - 0.022)], axis=(1, 0, 0), r=0.006, h=0.004, hexa=True, asm=pd)
    ysw = yb + 0.018
    sw = lib.cyl("stop_lamp_switch_body", (X_FW + 0.003, ysw, 1.062), (0.719, ysw, 1.062), 0.0065, seg=14, mat="plastic_black")
    pl = lib.cyl("stop_lamp_switch_plunger", (0.719, ysw, 1.062), (0.7245, ysw, 1.062), 0.0025, seg=10, mat="steel")
    lib.join("stop_lamp_switch", [sw, pl], asm=pd)

    br = _hung_pedal("int_pedal_brake", "Brake pedal", pd, yb, yb + 0.010, {})
    lib.box("int_pedal_brake_tab", 0.7246, 0.7276, yb + 0.003, yb + 0.028, 1.052, 1.072, mat=BLK, bevel=0.0006, asm=br)   # works the stop-lamp switch
    _pushrod("int_pedal_brake", yb, 0.739, br)
    cp = _hung_pedal("int_pedal_clutch", "Clutch pedal", pd, Y_CLUTCH, -0.566, {"Linkage": "pushrod straight to the master cylinder"})
    _pushrod("int_pedal_clutch", Y_CLUTCH, 0.739, cp)

    # accelerator: pendant lever on its own bracket, push rod through the firewall --------------------
    ya = -0.295
    ac = Asm("int_pedal_accel", "Accelerator pedal", G, parent=pd, out=(1, 0, -0.2), info={"Linkage": "rod through the firewall to the carburettor"})
    apx, apz = 0.723, 0.958
    aline = [(apx, apz), (0.731, 0.905), (0.760, 0.835), (0.800, 0.770), (0.838, 0.722), (0.864, 0.695)]
    obs = [lib.box("accel_bracket_back", X_FW, X_FW + 0.003, ya - 0.024, ya + 0.024, 0.930, 0.986, mat=BLK, bevel=0.001)]
    ck = lib.fillet2d([(X_FW + 0.003, 0.934), (X_FW + 0.003, 0.982), (apx + 0.004, 0.972), (apx + 0.012, apz), (apx + 0.004, 0.944)], 0.005)
    for i, dy in enumerate((-0.012, 0.009)):
        obs.append(lib.prism(f"accel_bracket_cheek_{i}", ck, "XZ", ya + dy, ya + dy + 0.003, mat=BLK, bevel=0.0008))
    lib.join("accel_bracket", obs, asm=ac)
    lib.cyl("accel_pivot", (apx, ya - 0.016, apz), (apx, ya + 0.016, apz), 0.0045, seg=12, edge=0.001, mat="zinc", asm=ac)
    arm = lib.prism("accel_arm_bar", _strip2d(_smooth2d(aline, 0.04), 0.016, 0.011), "XZ", ya - 0.003, ya + 0.003, mat=BLK, bevel=0.001, bevel_seg=1)
    pad_n = Vector((0.72, 0, 0.69)).normalized()
    pad_c = Vector((aline[-1][0], ya, aline[-1][1])) + pad_n * 0.010
    Mp = _frame(pad_c, (0, 1, 0), pad_n)
    plate = _T(lib.box("accel_arm_plate", -0.018, 0.018, -0.030, 0.030, -0.0105, -0.0062, mat=BLK, bevel=0.001), Mp)
    lib.join("accel_arm", [arm, plate], asm=ac)
    _pad_rubber("accel", Mp, 0.046, 0.074, ac)
    zr = 0.905
    rod = lib.cyl("accel_rod_bar", (0.731, ya + 0.008, zr), (X_FW + 0.0005, ya + 0.008, zr), 0.0035, seg=12, mat="zinc")
    eye = lib.cyl("accel_rod_eye", (0.731, ya + 0.0033, zr), (0.731, ya + 0.012, zr), 0.0060, seg=14, mat="zinc")
    lib.join("accel_rod", [rod, eye], asm=ac)
    lib.ring("accel_rod_grommet", (X_FW, ya + 0.008, zr), (X_FW + 0.006, ya + 0.008, zr), 0.011, 0.0038, seg=18, mat="rubber", asm=ac)


# ----------------------------------------------------------------------------------------
# parking brake (4601): T-handle under the dash, right of the column
# ----------------------------------------------------------------------------------------
HB_END = Vector(T.HB_END)                      # end of the outer cable in the brake backing plate
HB_DIR = Vector(T.HB_DIR).normalized()


def _handbrake():
    hb = Asm("int_handbrake", "Parking brake handle", G, out=(1, 0, -0.3), info={
        "Type": "T-handle under the dash",
        "Acts On": "drum brake on the transfer case output",
        "Operation": "cable",
    })
    A, B = Vector((0.712, Y_HB, 0.922)), Vector((0.905, Y_HB, 0.966))
    d = (B - A).normalized()
    lib.ring("hb_guide_tube", A, B, 0.0110, 0.0068, seg=20, mat=BLK, asm=hb)
    obs = [lib.box("h", 0.866, 0.896, Y_HB - 0.027, Y_HB + 0.027, DASH_Z0 - 0.0033, DASH_Z0 - 0.0004, mat=BLK, bevel=0.0008)]
    hang = [(0.868, DASH_Z0 - 0.003), (0.894, DASH_Z0 - 0.003), (0.892, 0.944), (0.872, 0.940)]
    for dy in (-0.0145, 0.0115):
        obs.append(lib.prism("h", hang, "XZ", Y_HB + dy, Y_HB + dy + 0.003, mat=BLK, bevel=0.0008))
    obs.append(lib.box("h", X_FW + 0.0003, 0.726, Y_HB + 0.0115, Y_HB + 0.0145, 0.910, 0.934, mat=BLK, bevel=0.0008))
    obs.append(lib.box("h", X_FW + 0.0003, X_FW + 0.0033, Y_HB + 0.0115, Y_HB + 0.040, 0.906, 0.938, mat=BLK, bevel=0.0008))
    lib.join("hb_bracket", obs, asm=hb)
    b1 = _heads("hb_bolts_a", [(0.881, Y_HB + sg * 0.021, DASH_Z0 - 0.0033) for sg in (-1, 1)], axis=(0, 0, -1), r=0.0050, h=0.004, hexa=True)
    b2 = _heads("hb_bolts_b", [(X_FW + 0.0033, Y_HB + 0.030, 0.922)], axis=(1, 0, 0), r=0.0055, h=0.004, hexa=True)
    lib.join("hb_bolts", [b1, b2], asm=hb)

    hd = Asm("int_handbrake_handle", "Pull handle and ratchet rod", G, parent=hb, out=tuple(d), info={"Release": "twist and push"})
    rod = lib.cyl("hb_rod_bar", A + d * 0.010, B + d * 0.046, 0.0060, seg=16, mat="zinc")
    teeth = lib.lathe("hb_rod_teeth", [(0.0060, 0.0)] + [p for i in range(8) for p in ((0.0066, i * 0.005 + 0.001), (0.0060, i * 0.005 + 0.005))],
                      origin=B + d * 0.002, axis=d, seg=16, mat="zinc", smooth=None)
    lib.join("hb_rod", [rod, teeth], asm=hd)
    lib.lathe("hb_grip", [(0.0, -0.050), (0.0105, -0.049), (0.0125, -0.040), (0.0110, -0.012), (0.0125, 0.0), (0.0110, 0.012), (0.0125, 0.040), (0.0105, 0.049), (0.0, 0.050)],
              origin=B + d * 0.050, axis=(0, 1, 0), seg=24, mat="int_knob", smooth=50, asm=hd)

    cb = Asm("int_handbrake_cable", "Parking brake cable", G, parent=hb, out=(0.2, -0.5, 0.6), info={"Runs To": "the drum brake behind the transfer case"})
    g = HB_GROMMET
    w = lambda z: -(_tun_wall(z) + 0.0062)
    E, D = HB_END, HB_DIR
    path = [tuple(A + d * 0.006), (0.703, Y_HB - 0.002, 0.9185), (0.7035, Y_HB - 0.016, 0.885), (0.7035, w(0.78) - 0.004, 0.780), (0.712, w(0.725) - 0.001, 0.735), (0.760, w(0.715), 0.718),
            (g.x - 0.055, w(0.712) - 0.002, 0.712), tuple(g - HB_AX * 0.018), tuple(g + HB_AX * 0.030), (g.x + 0.075, -0.212, 0.655), (1.130, -0.205, 0.560), (1.230, -0.145, 0.428),
            tuple(E - D * 0.055), tuple(E - D * 0.0005)]
    lib.tube("hb_cable_sheath", path, 0.0045, seg=12, fillet=0.035, fillet_n=6, mat="rubber_hose", asm=cb)
    lib.lathe("hb_cable_grommet", [(0.0052, -0.0140), (0.0130, -0.0130), (0.0140, -0.0110), (0.0140, -0.0085), (0.0108, -0.0078), (0.0108, 0.0070), (0.0052, 0.0080)], origin=g,
              axis=HB_AX, seg=24, closed=True, mat="rubber", smooth=50, asm=cb)
    lib.ring("hb_cable_ferrule", A - d * 0.004, A + d * 0.004, 0.0068, 0.0046, seg=14, mat="zinc", asm=cb)
    clips = []
    for x in (0.800, 0.890):
        y = w(0.714)
        clips.append(lib.ring("c", (x - 0.006, y, 0.7145), (x + 0.006, y, 0.7145), 0.0062, 0.0046, seg=14, mat="zinc"))
        clips.append(lib.box("c", x - 0.006, x + 0.006, y - 0.0005, y + 0.0020, 0.7200, 0.7340, mat="zinc", bevel=0.0005))
    lib.join("hb_cable_clips", clips, asm=cb)


# ----------------------------------------------------------------------------------------
# heater (8712 / 8715)
# ----------------------------------------------------------------------------------------
def _heater():
    ht = Asm("int_heater", "Heater", G, out=(0.8, 0.3, -0.4), info={
        "Type": "hot-water heater, the blower sits on the engine side",
        "Location": "under the middle of the dash",
    })
    # widths and the place across the car measured on photo 48, heights fitted between the tunnel cover and the dash: a narrow case, a
    # flanged lid with the grille hood on it, two groups of louvres below between bright lines, a round outlet at either end
    x0, x1, y0, y1, z0, zl, z1 = 0.704, 0.821, -0.122, 0.062, 0.838, 0.934, 0.943
    ym = (y0 + y1) / 2
    obs = [lib.prism("h", lib.fillet2d([(x0, z0), (x1 - 0.008, z0), (x1, z0 + 0.022), (x1, zl), (x0, zl)], 0.007, 4), "XZ", y0, y1, mat=BLK, bevel=0.003, bevel_seg=3),
           lib.prism("h", lib.rect2d(x0 - 0.003, x1 + 0.007, y0 - 0.017, y1 + 0.017, 0.010), "XY", zl, z1, mat=BLK, bevel=0.002)]
    # hood: a frame with seven openings
    hx0, hx1, hz = 0.790, 0.838, 0.9925
    obs.append(lib.prism("h", [(hx0, z1 - 0.001), (hx1 - 0.004, z1 - 0.001), (hx1, hz), (hx0, hz)], "XZ", y0 + 0.004, y1 - 0.004, mat="int_fascia", bevel=0.0))
    fr = lib.rect2d(y0, y1, z1, hz, 0.004)
    obs.append(lib.prism("h", fr, "YZ", hx1 - 0.010, hx1 + 0.008, holes=[lib.rect2d(y0 + 0.006, y1 - 0.006, z1 + 0.005, hz - 0.005, 0.002)], mat=BLK, bevel=0.0012))
    p = (y1 - y0 - 0.012) / 7
    obs.append(_boxes("h", [(hx1 - 0.002, hx1 + 0.006, y - 0.0012, y + 0.0012, z1 + 0.004, hz - 0.004) for y in [y0 + 0.006 + p * i for i in range(1, 7)]], mat=BLK))
    for ya in (-0.1095, -0.0195):                            # seven slanted louvres in each group
        for i in range(7):
            y = ya + 0.0108 * i
            obs.append(lib.prism("h", [(y - 0.0035, 0.8595), (y + 0.0005, 0.8595), (y + 0.0060, 0.8800), (y + 0.0010, 0.8800)], "YZ", x1 - 0.0005, x1 + 0.0028, mat=BLK, bevel=0.0008))
    for z in (0.8550, 0.8850):                               # edges worn bright
        obs.append(lib.box("h", x1 - 0.0003, x1 + 0.0004, y0 + 0.012, y1 - 0.012, z - 0.0005, z + 0.0005, mat="alu", bevel=0.0))
    for sg, y in ((-1, y0), (1, y1)):                        # round outlets for the feet
        obs.append(lib.ring("h", (0.789, y - sg * 0.004, 0.8670), (0.789, y + sg * 0.045, 0.8670), 0.0235, 0.0205, seg=32, mat=BLK))
        obs.append(lib.cyl("h", (0.789, y + sg * 0.018, 0.8670), (0.789, y + sg * 0.019, 0.8670), 0.0206, seg=32, mat="int_fascia"))
    for y in (-0.100, 0.034):                                # brackets to the firewall
        obs.append(lib.box("h", X_FW + 0.0003, x0 + 0.002, y - 0.014, y + 0.014, z1 - 0.004, z1 - 0.001, mat=BLK, bevel=0.0006))
        obs.append(lib.box("h", X_FW + 0.0003, X_FW + 0.0030, y - 0.014, y + 0.014, z1 - 0.004, 0.985, mat=BLK, bevel=0.0006))
    YH = (-0.090, 0.030)
    for y in YH:                                             # necks of the demister hoses
        obs.append(lib.ring("h", (0.762, y, z1 - 0.003), (0.762, y, z1 + 0.018), 0.0235, 0.0210, seg=32, mat=BLK))
    lib.join("heater_case", obs, asm=ht)
    yp, zp = ym + 0.004, 0.9110
    plate = [lib.box("p", x1 + 0.0002, x1 + 0.0010, yp - 0.0200, yp + 0.0200, zp - 0.0070, zp + 0.0070, mat="int_silver", bevel=0.0003),
             lib.box("p", x1 + 0.0009, x1 + 0.0012, yp - 0.0190, yp + 0.0190, zp - 0.0060, zp + 0.0060, mat="int_fascia", bevel=0.0),
             _boxes("p", [(x1 + 0.0011, x1 + 0.0014, yp - 0.0070, yp + 0.0165 - 0.004 * (i % 2), z, z + 0.0013) for i, z in enumerate((zp - 0.0042, zp - 0.0007, zp + 0.0028))]
                    + [(x1 + 0.0011, x1 + 0.0014, yp - 0.0170, yp - 0.0095, zp - 0.0035, zp + 0.0035)], mat="alu")]
    lib.join("heater_name_plate", plate, asm=ht)
    _heads("heater_screws", [(x1 + 0.0070, y, zl + 0.0045) for y in (-0.098, 0.034)] + [(X_FW + 0.0030, y, 0.970) for y in (-0.100, 0.034)], axis=(1, 0, 0), r=0.0038,
           h=0.0022, asm=ht)

    # 87201: duct from the blower, through the firewall --------------------------------------------------------------
    du = Asm("int_heater_duct", "Blower duct", G, parent=ht, out=(0.6, 0.4, -0.2), info={"From": "the blower on the engine side of the firewall"})
    yd, zd, rd = HEAT_DUCT
    prof = lib.fillet2d([(y1 + 0.0005, 0.8460, 0.0), (0.330, 0.8460, 0.04), (0.400, 0.7980, 0.03), (0.522, 0.7980, 0.016), (0.522, 0.9030, 0.030), (0.420, 0.9150, 0.04), (0.300, 0.9020, 0.05),
                         (y1 + 0.0005, 0.9000, 0.0)], n=8)
    lib.join("heater_duct", [lib.prism("d", prof, "YZ", 0.6975, 0.7600, mat=BLK, bevel=0.005, bevel_seg=3),
                             lib.ring("d", (X_FW + 0.0002, yd, zd), (0.6980, yd, zd), rd + 0.0050, rd + 0.0002, seg=40, mat="rubber")], asm=du)

    # water pipes from the two firewall grommets, brass fittings beside the case (photos 48 and 54) -----------------------------
    pp = Asm("int_heater_pipes", "Heater water pipes", G, parent=ht, out=(0.6, 0.6, 0.3), info={"Circuit": "engine coolant, feed and return"})
    fa, fb = sorted(S.P_HEATER_FIREWALL, key=lambda p: p[1])
    zc = 0.9170
    obs = [lib.tube("w", [(fa[0] + 0.001, fa[1], fa[2]), (0.734, fa[1], fa[2]), (0.734, 0.150, fa[2]), (0.734, 0.118, zc), (0.734, y1 - 0.002, zc)], 0.0080, seg=14, fillet=0.018, mat="copper"),
           lib.tube("w", [(fb[0] + 0.001, fb[1], fb[2]), (0.790, fb[1], fb[2] + 0.0010), (0.790, 0.205, fb[2] + 0.0010), (0.790, 0.172, zc), (0.790, y1 - 0.002, zc)], 0.0080, seg=14, fillet=0.018,
                    mat="copper")]
    lib.join("heater_pipes", obs, asm=pp)
    obs = [lib.cyl("v", (0.734, 0.082, zc), (0.734, 0.102, zc), 0.0115, seg=6, mat="brass", smooth=None)]
    for x, y in ((0.790, 0.090), (0.790, 0.146)):
        obs.append(lib.cyl("v", (x, y - 0.0105, zc), (x, y + 0.0105, zc), 0.0120, seg=6, mat="brass", smooth=None))
        obs.append(lib.cyl("v", (x, y, zc + 0.008), (x, y, zc + 0.026), 0.0070, seg=20, mat="brass", edge=0.001))
        obs.append(lib.cyl("v", (x, y, zc + 0.017), (x, y, zc + 0.023), 0.0090, seg=6, mat="brass", smooth=None))
    lib.join("heater_valve", obs, asm=pp)
    gr = [lib.ring("g", (X_FW - 0.0015, p[1], p[2]), (X_FW + 0.007, p[1], p[2]), 0.0165, 0.0082, seg=20, mat="rubber") for p in (fa, fb)]
    lib.join("heater_grommets", gr, asm=pp)

    # lever the FRESH cable ends on: the air flap on the blower duct (the WARM cable goes through the firewall to the tap, ancillaries.py)
    lib.join("heater_flap_lever", [lib.cyl("f", (0.729, 0.246, 0.898), (0.729, 0.246, 0.9185), 0.0042, seg=16, mat="zinc"),
                                   _sweep("f", [(0.729, 0.246, 0.9190), (0.735, 0.2365, 0.9215)], 0.0075, 0.0016, wdir=(0.8, 0.6, 0), mat="zinc")], asm=du)
    # lever VENT / HEAT / DEF on the left of the grille (photo of the 12/78 car)
    lv = Asm("int_heater_lever", "Heater lever", G, parent=ht, out=(0.8, -0.3, 0), info={"Positions": "VENT, HEAT, DEF"})
    xl, ya, yb = hx1 - 0.004, y0 - 0.0165, y0 - 0.0015
    obs = [lib.box("l", xl - 0.0020, xl, ya, yb, z1 + 0.0004, z1 + 0.0340, mat="int_fascia", bevel=0.0008),
           lib.box("l", hx0, xl - 0.0015, yb - 0.0030, yb - 0.0015, z1 + 0.0004, z1 + 0.0300, mat=BLK, bevel=0.0005),
           _sweep("l", [(xl - 0.018, ya - 0.0020, z1 + 0.006), (xl - 0.004, ya - 0.0020, z1 + 0.030), (xl + 0.014, ya - 0.0040, z1 + 0.036)], 0.0050, 0.0014, wdir=(0, 1, 0), mat="steel"),
           lib.cyl("l", (xl - 0.018, ya - 0.0045, z1 + 0.006), (xl - 0.018, yb - 0.0015, z1 + 0.006), 0.0022, seg=12, mat="zinc"),
           lib.ball("l", (xl + 0.018, ya - 0.0045, z1 + 0.0370), 0.0062, mat="int_knob") if hasattr(lib, "ball") else
           lib.lathe("l", [(0.0, 0.0), (0.0040, 0.0008), (0.0062, 0.0050), (0.0062, 0.0080), (0.0040, 0.0118), (0.0, 0.0126)], origin=(xl + 0.012, ya - 0.0042, z1 + 0.0355), axis=(0.95, 0, 0.3), seg=20, mat="int_knob")]
    Mv = _frame((xl, (ya + yb) / 2, 0), (0, 1, 0), (1, 0, 0))
    for i, t in enumerate(("VENT", "HEAT", "DEF")):
        obs.append(_T(_fit("l", t, 0.0, z1 + 0.0275 - i * 0.0100, 0.0034, 0.85, "decal_white", 0.0001), Mv))
    lib.join("heater_lever", obs, asm=lv)

    # 87231 / 87232: corrugated hoses up to the windscreen ducts 55810 / 55820 -------------------------------------------------
    for sn, nm, y, yn in (("L", "left", YH[0], -0.270), ("R", "right", YH[1], 0.270)):
        dk = Asm(f"int_heater_duct_{sn}", f"Demister hose, {nm}", G, parent=ht, out=(0.5, 0, 0.6), info={"Purpose": "warm air to the windscreen"})
        _hose(f"heater_hose_{sn}", [(0.762, y, z1 + 0.004), (0.762, y, 1.065), (0.780, (y + yn) / 2, 1.105), (0.786, yn, 1.150), (0.786, yn, 1.196)], 0.0285, pitch=0.010, depth=0.004, fillet=0.05,
              seg=24, asm=dk)
        lib.loft(f"heater_nozzle_{sn}", [[Vector((0.786 + p.x, yn + p.y, p.z)) for p in _rrect(hx, hy, r, z)] for z, hx, hy, r in (
            (1.190, 0.026, 0.026, 0.0255), (1.212, 0.026, 0.030, 0.022), (1.236, 0.022, 0.100, 0.015), (1.250, 0.018, 0.120, 0.012))], mat="plastic_black", asm=dk)


# ----------------------------------------------------------------------------------------
# roll bar (7453, 7309-7901)
# ----------------------------------------------------------------------------------------
# Owner's measurements of a 1977 US car (IH8MUD thread 1387414, post 45), inches: rear leg 21 straight + 7 of bend, side tube 19
# straight + 7 of bend, hoop bend 9.5 high above the bracket and 11 wide, 59 across the legs. Tube 2 in (thread 1217429). The feet:
# photos of 1977 floors, the front plate sits over the first rib of the wheel box, the rear one on the flat between the last two.
# Bracket and pads: catalogue figure 74-53 and a 1975 car (Land Cruiser Heritage Museum). Position along the car: about +-1 cm.
Z_RB = 1.8220                                  # axis of the cross tube, just under the headlining
Z_RBB = 1.5850                                 # axis of the side tubes: top edge 28 in above the wheel box
X_RBF = 2.7310                                 # rear legs
RB_BEND = 0.170                                # their bend
RB_EY, RB_EZ = 0.253, 0.195                    # corner of the hoop: width and height of the bend
Z_WB = 0.9000                                  # top of the wheel boxes (body.py), their ribs 3.5 mm higher


def _foot(x, y, rib, asm_bolts):
    """Four-bolt plate of the roll bar; over a rib it is pressed up in the middle."""
    z0, z1, h = Z_WB + 0.0004, Z_WB + 0.0060, 0.0600
    pl = lib.prism("f", lib.rect2d(x - h, x + h, y - h, y + h, 0.018, 5), "XY", z0, z1, mat=BLK, bevel=0.0012)
    obs = [pl]
    if rib:
        lib.boolean_cut(pl, [lib.box("c", x - 0.0180, x + 0.0180, y - h - 0.01, y + h + 0.01, z0 - 0.01, Z_WB + 0.0039, bevel=0.0)])
        obs.append(lib.box("f", x - 0.0230, x + 0.0230, y - h + 0.0004, y + h - 0.0004, Z_WB + 0.0045, Z_WB + 0.0092, mat=BLK, bevel=0.0022))
        z1 = Z_WB + 0.0092
    obs.append(lib.cone("f", (x, y, z1 - 0.0005), (x, y, z1 + 0.0065), R_RB + 0.0065, R_RB + 0.0004, seg=32, mat=BLK))       # the weld
    asm_bolts += [(x + dx, y + dy, Z_WB + 0.0060) for dx in (-0.0425, 0.0425) for dy in (-0.0425, 0.0425)]
    return obs


def _foot_bolts(name, pts, asm):
    """91651-61025: M10, 17 mm across the flats, with a captive washer."""
    lib.join(name, [_heads("b", pts, r=0.0112, h=0.0016), _heads("b", [(x, y, z + 0.0014) for x, y, z in pts], r=0.0097, h=0.0062, hexa=True)], asm=asm)


def _u_pad(name, P, back, **kw):
    """Moulded U-shaped pad along the path P: closed on the side `back`, open on the other, round the tube inside."""
    P, back = [Vector(p) for p in P], Vector(back)
    w, h, d, ri, r = 0.0355, 0.0375, 0.0170, R_RB + 0.0003, 0.0095
    out = [(-w, -d)] + [(-w + r - r * math.cos(t), h - r + r * math.sin(t)) for t in (math.pi / 2 * k / 5 for k in range(6))]
    out += [(-m, n) for m, n in reversed(out)]
    inn = [(ri, -d)] + [(ri * math.cos(t), ri * math.sin(t)) for t in (math.pi * k / 16 for k in range(17))] + [(-ri, -d)]
    secs = []
    for i, p in enumerate(P):
        t = (P[min(i + 1, len(P) - 1)] - P[max(i - 1, 0)]).normalized()
        m = back.cross(t).normalized()
        secs.append([p + m * u + back * v for u, v in out + inn])
    return lib.loft(name, secs, mat="int_foam", smooth=50, **kw)


def _roll_bar():
    rb = Asm("int_roll_bar", "Roll bar", G, out=(0, 0, 1), info={
        "Construction": "steel tube hoop with two side frames",
        "Tube": "about 52 mm",
        "Fixing": "four-bolt feet on the rear wheel boxes",
    })
    def hoop(t):                                             # 0 at the bend's lower end, pi/2 at the cross tube
        return Y_RB - RB_EY + RB_EY * math.cos(t), Z_RB - RB_EZ + RB_EZ * math.sin(t)
    arc = [hoop(math.pi / 2 * k / 20) for k in range(21)]
    half = [(Y_RB, Z_WB + 0.0070)] + arc
    path = [(X_RB, -y, z) for y, z in half] + [(X_RB, y, z) for y, z in reversed(half)]
    obs, fb = [lib.tube("r", path, R_RB, seg=32, mat=BLK)], []
    for sy in (-1, 1):
        obs += _foot(X_RB, sy * Y_RB, True, fb)
    lib.join("roll_hoop", obs, asm=rb)
    _foot_bolts("roll_foot_bolts", fb, rb)

    pa = Asm("int_roll_bar_pad", "Roll bar padding", G, parent=rb, out=(0, 0, 1), info={"Material": "moulded foam, open at the front, screwed on"})
    for sy, sn in ((-1, "L"), (1, "R")):                     # 74820A: on the corners of the hoop, towards the rear seats
        t0 = 0.12
        pts = [(X_RB, sy * y, z) for y, z in [hoop(t0 + (math.pi / 2 - t0) * k / 20) for k in range(21)] + [(0.440, Z_RB), (0.405, Z_RB)]]
        pad = _u_pad("p", pts, (1, 0, 0))
        scr = [(X_RB + 0.0372, sy * y, z) for y, z in (hoop(0.32), hoop(0.95), (0.430, Z_RB))]
        lib.join(f"roll_pad_{sn}", [pad, _heads("p", scr, axis=(1, 0, 0), r=0.0052, h=0.0020)], asm=pa)

    for sy, sn, nm in ((-1, "L", "left"), (1, "R", "right")):
        y = sy * Y_RB
        st = Asm(f"int_roll_bar_stay_{sn}", f"Roll bar side frame, {nm}", G, parent=rb, out=(0.6, 0, 0.5), info={"Runs To": "the top of the wheel box"})
        fb = []
        tube = lib.tube("s", [(X_RB + 0.044, y, Z_RBB), (X_RBF, y, Z_RBB), (X_RBF, y, Z_WB + 0.0040)], R_RB, seg=32, fillet=RB_BEND, fillet_n=18, mat=BLK)
        lib.join(f"roll_stay_{sn}", [tube] + _foot(X_RBF, y, False, fb), asm=st)
        _foot_bolts(f"roll_stay_{sn}_bolts", fb, st)
        x0, x1 = 2.222, 2.508                                # 74301A: on the inboard side of the side tube
        pad = _u_pad("p", [(x0 + (x1 - x0) * k / 6, y, Z_RBB) for k in range(7)], (0, -sy, 0))
        lib.join(f"roll_stay_{sn}_pad", [pad, _heads("p", [(x, y - sy * 0.0372, Z_RBB) for x in (2.296, 2.434)], axis=(0, -sy, 0), r=0.0052, h=0.0020)], asm=st)

        # 74814: two pressed halves clamped round the hoop, flanges ahead of it, ears round the front end of the side tube
        br = Asm(f"int_roll_bar_bracket_{sn}", f"Roll bar bracket, {nm}", G, parent=rb, out=(-0.6, 0, 0.3), info={"Fixing": "joins the side frame to the hoop"})
        ro, ri = R_RB + 0.0036, R_RB + 0.0002
        zb0, zb1 = Z_RBB - 0.0660, Z_RBB + 0.0400
        obs = [lib.ring("b", (X_RB, y, zb0), (X_RB, y, zb1), ro, ri, seg=36, mat=BLK),
               lib.ring("b", (X_RB + 0.0300, y, Z_RBB), (X_RB + 0.1150, y, Z_RBB), ro, ri, seg=36, mat=BLK)]
        for k in (-1, 1):
            u0, u1 = sorted((y + k * 0.0004, y + k * 0.0036))
            obs.append(lib.prism("b", lib.fillet2d([(X_RB - 0.0720, zb0, 0.011), (X_RB - 0.0275, zb0, 0), (X_RB - 0.0275, zb1, 0), (X_RB - 0.0720, zb1, 0.011)], n=5), "XZ", u0, u1, mat=BLK, bevel=0.0008))
        obs.append(lib.prism("b", lib.fillet2d([(X_RB + 0.0280, zb0 + 0.004, 0), (X_RB + 0.0420, Z_RBB - 0.040, 0.012), (X_RB + 0.0800, Z_RBB - 0.0285, 0), (X_RB + 0.0280, Z_RBB - 0.0285, 0)], n=5), "XZ",
                             y - 0.0036, y + 0.0036, mat=BLK, bevel=0.0008))
        lib.join(f"roll_bracket_{sn}", obs, asm=br)
        bl = []
        for k in (-1, 1):                                    # bolt heads inboard, nuts outboard
            bl.append(_heads("b", [(X_RB - 0.0520, y + k * 0.0036, Z_RBB + dz) for dz in (-0.0400, 0.0070)], axis=(0, k, 0), r=0.0092, h=0.0062, hexa=True))
            bl.append(_heads("b", [(X_RB + 0.0800, y + k * (ro - 0.0010), Z_RBB)], axis=(0, k, 0), r=0.0098, h=0.0066, hexa=True))
        lib.join(f"roll_bracket_{sn}_bolts", bl, asm=br)


# ----------------------------------------------------------------------------------------
# seat belts (7152, three-point)
# ----------------------------------------------------------------------------------------
def _buckle(key, M, asm):
    body = lib.box(key + "_case", -0.024, 0.024, -0.0095, 0.0095, 0.0, 0.056, mat="plastic_black", bevel=0.004)
    btn = lib.box(key + "_button", -0.015, 0.015, -0.0100, -0.0050, 0.014, 0.042, mat="int_red", bevel=0.0015)
    return _T(lib.join(key, [body, btn], asm=asm), M)


def _belts():
    for sy, sn, nm in ((-1, "L", "Driver's"), (1, "R", "Front passenger")):
        a = Asm(f"int_belt_F{sn}", f"{nm} seat belt", G, out=(0.3, sy * 0.5, 0.6), info={"Type": "three-point, with an inertia reel", "Anchors": "door post and floor"})
        k = f"belt_F{sn}"
        xb = 1.772
        yw = sy * 0.7240
        zt = 1.640
        # the webbing goes up from the reel, through the loop on the door post and hangs down to the floor anchor
        up = [(xb, yw + sy * 0.0040, 0.872), (xb, yw + sy * 0.0030, 1.250), (xb, yw + sy * 0.0030, zt)]
        dn = [(xb - 0.002, yw - sy * 0.0035, zt), (xb - 0.010, yw - sy * 0.0060, 1.250), (xb - 0.012, yw - sy * 0.0060, 0.900), (1.735, yw - sy * 0.0060, ZR + 0.024)]
        w1 = _sweep("w", up, 0.046, 0.0013, wdir=(1, 0, 0), fillet=0.04, mat="int_webbing")
        w2 = _sweep("w", dn, 0.046, 0.0013, wdir=(1, 0, 0), fillet=0.06, mat="int_webbing")
        w3 = lib.cyl("w", (xb - 0.0235, yw, zt + 0.001), (xb + 0.0225, yw, zt + 0.001), 0.0040, seg=14, mat="int_webbing")
        lib.join(k + "_webbing", [w1, w2, w3], asm=a)
        tg = Vector((xb - 0.0105, yw - sy * 0.0060, 1.120))
        t1 = _sweep("t", [tg + Vector((0, 0, 0.010)), tg + Vector((0, -sy * 0.002, -0.052))], 0.027, 0.0026, wdir=(1, 0, 0), mat="steel", bevel=0.0008)
        t2 = _sweep("t", [tg + Vector((0, 0, 0.028)), tg + Vector((0, 0, -0.010))], 0.058, 0.0080, wdir=(1, 0, 0), mat="plastic_black", bevel=0.002)
        lib.join(k + "_tongue", [t1, t2], asm=a)
        rail = sy * 0.7560                                  # chrome loop on its pivot plate
        lp = lib.tube("l", [Vector((xb + u, yw, zt + 0.010 + v)) for u, v in ((0, -0.0085), (0.030, -0.0085), (0.030, 0.012), (0.012, 0.034), (-0.012, 0.034), (-0.030, 0.012), (-0.030, -0.0085),
                                                                                (0, -0.0085))], 0.0032, seg=12, fillet=0.008, cap=False, mat="chrome")
        pin = lib.cyl("l", (xb, yw - sy * 0.005, zt + 0.0400), (xb, rail, zt + 0.0400), 0.0085, seg=6, mat="zinc", smooth=None)
        pl = lib.box("l", xb - 0.013, xb + 0.013, yw - 0.0020, yw + 0.0020, zt + 0.030, zt + 0.054, mat="chrome", bevel=0.001)
        lib.join(k + "_loop", [lp, pin, pl], asm=a)
        yr0, yr1 = sorted((yw - sy * 0.012, yw + sy * 0.030))   # reel on the foot of the post
        reel = [lib.box("e", xb - 0.032, xb + 0.026, yr0, yr1, 0.790, 0.872, mat="plastic_black", bevel=0.006, bevel_seg=3),
                lib.box("e", xb - 0.012, xb + 0.014, *sorted((yw - sy * 0.001, yw + sy * 0.004)), ZR + 0.0005, 0.800, mat="zinc", bevel=0.001),
                lib.box("e", xb - 0.012, xb + 0.014, *sorted((yw - sy * 0.001, yw + sy * 0.030)), ZR + 0.0005, ZR + 0.0035, mat="zinc", bevel=0.0008)]
        lib.join(k + "_reel", reel, asm=a)
        lo = Vector((1.735, yw - sy * 0.0060, ZR))
        an = [lib.box("n", lo.x - 0.021, lo.x + 0.021, lo.y - 0.0015, lo.y + 0.0015, ZR + 0.0040, ZR + 0.034, mat="zinc", bevel=0.0006),
              lib.box("n", lo.x - 0.021, lo.x + 0.021, *sorted((lo.y - sy * 0.030, lo.y + sy * 0.0015)), ZR + 0.0005, ZR + 0.0040, mat="zinc", bevel=0.0008),
              _heads("n", [(lo.x, lo.y - sy * 0.0165, ZR + 0.0040)], r=0.0085, h=0.006, hexa=True)]
        lib.join(k + "_lower_anchor", an, asm=a)

        bk = Asm(f"int_belt_F{sn}_buckle", "Belt buckle", G, parent=a, out=(0, -sy * 0.4, 1), info={"Location": "inboard of the seat"})
        base, tip = (Vector((1.500, -0.105, ZR)), Vector((1.462, -0.1255, 0.985))) if sy < 0 else (Vector((1.500, 0.002, ZR)), Vector((1.462, 0.1030, 0.985)))
        lib.join(k + "_buckle_strap", [_sweep("s", [base + Vector((0, 0, 0.006)), base + Vector((0, 0, 0.06)), tip], 0.026, 0.006, wdir=(1, 0, 0), fillet=0.04, mat="plastic_black"),
                                       lib.box("s", base.x - 0.020, base.x + 0.020, base.y - 0.020, base.y + 0.020, ZR + 0.0005, ZR + 0.0040, mat="zinc", bevel=0.001),
                                       _heads("s", [(base.x, base.y - sy * 0.0118, ZR + 0.0040)], r=0.0070, h=0.005, hexa=True)], asm=bk)
        dd = (tip - (base + Vector((0, 0, 0.06)))).normalized()
        _buckle(k + "_buckle", _frame(tip - dd * 0.004, (1, 0, 0), dd), bk)


# ----------------------------------------------------------------------------------------
# folding jump seats over the rear wheel boxes
# ----------------------------------------------------------------------------------------
def _jump_seats():
    """7151 (70020, 70021-70024, bumper 71844): the short seat that US cars with the factory roll bar had, between its legs. Until early
    1978 it had no folding leg: two rubber bumpers under the pan rest on the wheel box. Shape: photos of three owners' seats and a 1975
    car (Land Cruiser Heritage Museum); size: scaled from the two floor bolts and the distance between the legs, about +-2 cm.
    Left out: the strap 71609 that holds the seat folded."""
    x0, x1 = 2.048, 2.680
    xc, W = (x0 + x1) / 2, x1 - x0
    zp = 0.9300                                             # underside of the pan
    yi, yo = 0.262, 0.690
    ym, D = (yi + yo) / 2, yo - yi
    xps, xfs = (2.108, 2.620), (2.134, 2.587)               # posts of the backrest, bolts of their feet
    for sy, sn, nm in ((-1, "L", "left"), (1, "R", "right")):
        js = Asm(f"int_jump_seat_{sn}", f"Jump seat, {nm}", G, out=(0, -sy * 0.7, 0.6), info={
            "Type": "short type, for cars with the roll bar", "Location": "over the rear wheel box", "Trim": "black vinyl"})
        k = f"jump_{sn}"
        fr = Asm(f"int_jump_seat_{sn}_frame", "Jump seat pan", G, parent=js, out=(0, 0, -0.5), info={
            "Construction": "pressed steel pan, folds up on two posts", "Rests On": "two rubber bumpers on the wheel box"})
        def ol(g, rf, rb):                                  # outline of the pan: large round corners in front, square ones at the hinge
            q = lib.fillet2d([(x0 + g, yi + g, rf), (x1 - g, yi + g, rf), (x1 - g, yo - g * 0.8, rb), (x0 + g, yo - g * 0.8, rb)], n=8)
            return [(x, sy * y) for x, y in q]
        pan = [lib.prism("f", ol(0.012, 0.094, 0.010), "XY", zp, zp + 0.0030, mat=BLK, bevel=0.0)]
        pan.append(lib.prism("f", ol(0.005, 0.100, 0.012), "XY", zp - 0.0050, zp + 0.0070, holes=[ol(0.042, 0.064, 0.006)], mat="int_vinyl", bevel=0.0016))      # the cover, folded over the rim
        for dx in (-0.107, 0.107):                          # two long pressings
            pan.append(lib.prism("f", [(u, sy * v) for u, v in lib.rect2d(xc + dx - 0.028, xc + dx + 0.028, yi + 0.062, yo - 0.052, 0.0275, 8)], "XY", zp - 0.0034, zp + 0.0005, mat=BLK, bevel=0.0024))
        g = 0.024
        scr = [(xc + dx, yi + g) for dx in (-0.19, -0.095, 0.0, 0.095, 0.19)] + [(xc + dx, yo - g * 0.8) for dx in (-0.25, -0.125, 0.0, 0.125, 0.25)]
        scr += [(x, y) for x in (x0 + g, x1 - g) for y in (yi + 0.130, yi + 0.235, yi + 0.340)]
        pan.append(_heads("f", [(x, sy * y, zp - 0.0050) for x, y in scr], axis=(0, 0, -1), r=0.0048, h=0.0020))
        pan.append(lib.lathe("f", [(0.0, 0.0), (0.0095, 0.0), (0.0095, 0.0015), (0.0040, 0.0020), (0.0040, 0.0070), (0.0062, 0.0080), (0.0062, 0.0100), (0.0, 0.0105)], origin=(xc, sy * (yi + 0.066), zp),
                             axis=(0, 0, -1), seg=20, mat="zinc"))                                    # stud of the strap
        lib.join(k + "_pan", pan, asm=fr)
        bp = []
        for x in (x0 + 0.075, x1 - 0.075):
            o = (x, sy * 0.582, Z_WB + 0.0004)
            hb = zp - Z_WB - 0.0004
            bp.append(lib.lathe("r", [(0.0, 0.0), (0.0130, 0.0), (0.0165, 0.0030), (0.0175, hb - 0.006), (0.0175, hb - 0.0045), (0.0, hb - 0.0045)], origin=o, axis=(0, 0, 1), seg=28, mat="rubber"))
            bp.append(lib.box("r", x - 0.024, x + 0.024, *sorted((sy * 0.558, sy * 0.606)), zp - 0.0046, zp + 0.0004, mat=BLK, bevel=0.0010))
        lib.join(k + "_bumpers", bp, asm=fr)

        H, tl = 0.290, math.radians(5.0)
        zb = 1.130                                          # lower edge of the backrest
        up, n_ = Vector((0, sy * math.sin(tl), math.cos(tl))), Vector((0, -sy * math.cos(tl), math.sin(tl)))
        hg = []
        yp = 0.7112                                         # posts: foot on the wheel box, pivot of the pan, stay to the body rail, backrest
        for x, xf in zip(xps, xfs):
            e = 1 if xf > x else -1
            foot = sorted((x - e * 0.013, xf + e * 0.020))
            hg.append(lib.prism("g", lib.rect2d(*foot, *sorted((sy * 0.7060, sy * 0.7560)), 0.008), "XY", Z_WB + 0.0004, Z_WB + 0.0042, mat=BLK, bevel=0.0008))
            hg.append(_heads("g", [(xf, sy * 0.7360, Z_WB + 0.0042)], r=0.0085, h=0.0058, hexa=True))
            top = Vector((x, sy * yp, zb)) + up * (H - 0.055)
            hg.append(_sweep("g", [(x, sy * yp, Z_WB + 0.0030), (x, sy * yp, zb - 0.004), top], 0.026, 0.0076, wdir=(1, 0, 0), mat=BLK, bevel=0.0012))
            hg.append(lib.box("g", x - 0.013, x + 0.013, *sorted((sy * (yp + 0.002), sy * 0.7840)), 1.1256, 1.1286, mat=BLK, bevel=0.0006))
            for u in (-1, 1):                               # ears of the pan on both sides of the post
                hg.append(lib.prism("g", [(sy * y, z) for y, z in lib.fillet2d([(0.640, zp - 0.0064, 0), (0.7200, zp - 0.0064, 0.010), (0.7200, 1.0120, 0.010), (0.6960, 1.0120, 0.006), (0.6930, zp - 0.0010, 0.004),
                                                                                (0.640, zp - 0.0010, 0)], n=4)], "YZ", *sorted((x + u * 0.0136, x + u * 0.0166)), mat=BLK, bevel=0.0006))
                hg.append(_heads("g", [(x + u * 0.0164, sy * 0.7080, 0.9990)], axis=(u, 0, 0), r=0.0080, h=0.0050, hexa=True))
        lib.join(k + "_hinges", hg, asm=fr)

        cu = Asm(f"int_jump_seat_{sn}_cushion", "Jump seat cushion", G, parent=js, out=(0, 0, 1), info={"Trim": "smooth black vinyl"})
        # pad frame: local x = from the body side towards the middle of the car, y along the car
        T = 0.082
        Mc = _frame((xc, sy * ym, zp + 0.0074), (0, -sy, 0), (0, 0, 1))
        _seat_pad(k + "_cushion_pad", D, W, T, 0.015, Mc, 0, 0.170, 0.1, crown=0.012, rc=0.105, rc_back=0.022, welt=T - 0.0095, asm=cu)

        bk = Asm(f"int_jump_seat_{sn}_back", "Jump seat backrest", G, parent=js, out=(0, -sy, 0.3), info={"Trim": "smooth black vinyl"})
        Mb = _frame(Vector((xc, sy * 0.7020, zb)) + up * (H / 2), up, n_)
        Wb = W - 0.020
        _seat_pad(k + "_back_pad", H, Wb, 0.054, 0.014, Mb, 0, 0.170, 0.1, crown=0.008, rc=0.060, rc_back=0.040, welt=0.054 - 0.0085, asm=bk)
        sh = _T(lib.prism("b", lib.rect2d(-H / 2 + 0.008, H / 2 - 0.008, -Wb / 2 + 0.008, Wb / 2 - 0.008, 0.045), "XY", -0.0035, -0.0003, mat=BLK, bevel=0.001), Mb)
        lib.join(k + "_back_shell", [sh], asm=bk)


# ----------------------------------------------------------------------------------------
# mirror, sun visors (7451), tool kit
# ----------------------------------------------------------------------------------------
def _scr_face(y, z):
    """Cab face of the windscreen frame of body.py."""
    return Vector((0.9100 + (z - 1.292) * 0.208, y, z))


SCR_N = Vector((1.0, 0.0, -0.208)).normalized()


def _hdr_screws(name, ys):
    """Pan heads with a cross slot on the top rail of the screen frame (93230-16012, 93239-15012)."""
    obs = []
    for y in ys:
        h = lib.lathe("s", [(0.0, 0.0032), (0.0030, 0.0030), (0.0048, 0.0019), (0.0056, 0.0), (0.0, 0.0)], axis=(0, 0, 1), seg=20, mat="zinc")
        lib.boolean_cut(h, [lib.box("c", -a, a, -b, b, 0.0014, 0.0050, bevel=0.0) for a, b in ((0.0030, 0.0006), (0.0006, 0.0030))])
        obs.append(_T(h, _frame(_scr_face(y, S.Z_HDR_SCREW) + SCR_N * 0.0037, (0, 1, 0), SCR_N)))
    return obs


def _cushion(name, pts, th, r, n=6, **kw):
    """Flat pad with a round edge of radius r from a convex counter-clockwise outline (its corners rounder than r)."""
    m, nrm = len(pts), []
    for i in range(m):
        a, b = Vector(pts[i - 1]), Vector(pts[(i + 1) % m])
        d = (b - a).normalized()
        nrm.append(Vector((d.y, -d.x)))
    secs = []
    for side in (-1, 1):
        for k in range(n + 1):
            f = math.pi / 2 * (k / n if side > 0 else 1 - k / n)
            z = side * (th / 2 - r + r * math.sin(f))
            secs.append([Vector((p[0] - q.x * r * (1 - math.cos(f)), p[1] - q.y * r * (1 - math.cos(f)), z)) for p, q in zip(pts, nrm)])
    kw.setdefault("smooth", 40)
    return lib.loft(name, secs, **kw)


def _mirror_visors():
    """8701 (87810, up to 9.1977): an oblong foot with two screws and a flat, tapering stem; the grey square cover (87834) came with
    9.1977. 7451 (74310, 74320): each visor hangs on ONE bracket at its outer corner, two screws each. Shapes: product photos of
    74310/20-90301 and a 1977 car (IH8MUD thread 1257944). Sizes are scaled on the screw heads, about +-8 %."""
    mi = Asm("int_mirror", "Interior mirror", G, out=(0.8, 0, -0.3), info={"Mounting": "Two screws in the top rail of the windshield frame"})
    base = _scr_face(0.0, S.Z_HDR_SCREW) + SCR_N * 0.0004
    Mf = _frame(base, (0, 1, 0), SCR_N)
    foot = [_T(lib.prism("m", lib.rect2d(-0.0275, 0.0275, -0.0118, 0.0118, 0.0112, 6), "XY", 0.0, 0.0032, mat="int_silver", bevel=0.0010), Mf),
            _T(lib.prism("m", lib.rect2d(-0.0118, 0.0118, -0.0092, 0.0092, 0.0070, 6), "XY", 0.0030, 0.0092, mat="int_silver", bevel=0.0025, bevel_seg=3), Mf)]
    ball = Vector((1.0760, 0.0, 1.7120))                     # both photos: the glass starts about 75 mm under the rail
    p0 = base + SCR_N * 0.0046
    stem = _sweep("m", [p0 + Vector((0, 0, -0.003)), p0 + Vector((0.005, 0, -0.022)), Vector((1.0480, 0, 1.7135)), ball], lambda u: 0.0180 - 0.0085 * min(1.0, u * 1.25),
                  0.0052, wdir=(0, 1, 0), fillet=0.012, mat="int_silver", bevel=0.0012)
    nd = Vector((1.0, -0.12, -0.16)).normalized()           # the glass looks rearward, at the driver
    clamp = lib.cyl("m", ball - nd * 0.0060, ball + nd * 0.0070, 0.0105, seg=24, edge=0.0025, mat="int_dial_grey")
    lib.join("mirror_stem", foot + [stem, lib.sphere("m", ball - nd * 0.0060, 0.0066, seg=18, rings=10, mat="int_silver"), clamp]
             + _hdr_screws("m", (-S.MIRROR_SCREW, S.MIRROR_SCREW)), asm=mi)
    Mm = _frame(ball + nd * 0.0060, (0, 1, 0), nd)
    _T(lib.prism("mirror_case", lib.rect2d(-0.098, 0.098, -0.029, 0.029, 0.013), "XY", 0.0, 0.0150, mat="int_dial_grey", bevel=0.0040, bevel_seg=3, asm=mi), Mm)
    _T(lib.prism("mirror_glass", lib.rect2d(-0.0945, 0.0945, -0.0255, 0.0255, 0.010), "XY", 0.0150, 0.0160, mat="reflector", bevel=0.0, asm=mi), Mm)

    down = Vector((-0.208, 0, -1.0)).normalized()            # along the leaning frame
    for sy, sn, nm in ((-1, "L", "left"), (1, "R", "right")):
        va = Asm(f"int_sun_visor_{sn}", f"Sun visor, {nm}", G, out=(0.6, 0, -0.6), info={
            "Mounting": "One bracket at the outer corner, two screws", "Trim": "Padded black vinyl", "Position": "Folded up"})
        ax = _scr_face(sy * S.Y_VISOR, S.Z_HDR_SCREW) + SCR_N * 0.0100            # axis of the socket the rod turns in
        Mb = _frame(_scr_face(sy * S.Y_VISOR, S.Z_HDR_SCREW) + SCR_N * 0.0004, (0, 1, 0), SCR_N)
        w, h = 0.0290, 0.0118                                # the cast foot: two pointed ears
        ears = lib.fillet2d([(-w, -0.0055, 0.003), (-0.0150, -h, 0.004), (0.0150, -h, 0.004), (w, -0.0055, 0.003), (w, 0.0055, 0.003), (0.0150, h, 0.004), (-0.0150, h, 0.004),
                             (-w, 0.0055, 0.003)], n=4)
        obs = [_T(lib.prism("v", ears, "XY", 0.0, 0.0034, mat="alu_cast", bevel=0.0010), Mb),
               lib.cone("v", ax - down * 0.0110, ax + down * 0.0250, 0.0078, 0.0064, seg=24, mat="alu_cast"),
               _T(lib.box("v", -0.0076, 0.0076, -h, 0.0110, 0.0006, 0.0100, mat="alu_cast", bevel=0.0010), Mb)]
        c = ax + down * 0.0720                               # the bend: from here the rod runs along the visor
        obs.append(lib.tube("v", [ax + down * 0.0200, c, c + Vector((0, -sy * 0.105, 0))], 0.0040, seg=16, fillet=0.0110, mat="zinc"))
        lib.join(f"visor_{sn}_rod", obs + _hdr_screws("v", [sy * S.Y_VISOR + d * S.VISOR_SCREW for d in (-1, 1)]), asm=va)
        ca, sa = math.cos(math.radians(24)), math.sin(math.radians(24))           # folded up under the roof, as on both cars in the photos
        Mv = _frame(Vector((c.x, 0, c.z)), (0, 1, 0), (sa, 0, -ca))                # local y = away from the rod, z = down
        # outline: straight edge on the rod, the outer corner cut away around the bracket
        out = lib.fillet2d([(sy * y, w_, r) for y, w_, r in ((0.236, -0.012, 0.014), (0.556, -0.012, 0.010), (0.602, 0.018, 0.030), (0.651, 0.058, 0.030), (0.648, 0.106, 0.016),
                                                            (0.236, 0.106, 0.032))], n=7)
        if sy < 0:                                           # keep the outline counter-clockwise on both sides
            out = out[::-1]
        pad = _T(_cushion("p", out, 0.0180, 0.0085, mat="int_vinyl"), Mv)
        rivet = _T(_heads("p", [(sy * 0.545, 0.004, 0.0088)], r=0.0042, h=0.0014, mat="zinc"), Mv)
        lib.join(f"visor_{sn}_pad", [pad, rivet], asm=va)


def _tools():
    """0901 (09110 jack, 09120 tool bag): stowed on the floor under the driver's seat (owner of a 1977/78 FJ40, IH8MUD thread
    238164): the bottle jack lies with its base against the riser to the load floor and its head in a bracket bolted to the floor
    nearer the centre; the tool bag lies nearer the door, held by a rubber strap to a latch under the seat rail. The jack handle
    09113 clips on the right rear wheel house (7554, 7309-7901); here the jump seat sits there and the handle is left out."""
    tk = Asm("int_tools", "Tool kit and jack", G, out=(0.5, -0.3, 0.8), info={"Stowage": "under the driver's seat"})
    zm = ZF + 0.0055                                    # on the front mat
    tr = Asm("int_tool_roll", "Tool bag", G, parent=tk, out=(0, 0, 1), info={"Material": "canvas", "Contents": "pliers, screwdriver, spanners, monkey wrench, hub nut and plug wrenches"})
    rr, yt, xa, xb = 0.042, -0.455, 1.150, 1.450
    prof = [(0.0, 0.0), (rr * 0.80, 0.002), (rr, 0.014), (rr * 0.97, (xb - xa) / 2), (rr, xb - xa - 0.014), (rr * 0.80, xb - xa - 0.002), (0.0, xb - xa)]
    zr_ = zm + rr + 0.0022
    bag = lib.lathe("tool_roll_canvas", prof, origin=(xa, yt, zr_), axis=(1, 0, 0), seg=28, mat="int_canvas", smooth=60)
    for v in bag.data.vertices:                         # a soft bag, flattened under its own weight
        v.co.z = zr_ + (v.co.z - zr_) * 0.80 - 0.20 * max(0.0, zr_ - v.co.z)
    tr.add(bag)
    xs = 1.300
    strap = lib.ring("s", (xs - 0.012, yt, zr_), (xs + 0.012, yt, zr_), rr + 0.0015, rr - 0.001, seg=28, mat="rubber")
    for v in strap.data.vertices:
        v.co.z = zr_ + (v.co.z - zr_) * 0.80 - 0.20 * max(0.0, zr_ - v.co.z)
    tail = lib.box("s", xs - 0.010, xs + 0.010, yt - rr - 0.002, -0.522, zm + 0.0004, zm + 0.004, mat="rubber", bevel=0.001)
    lib.join("tool_roll_straps", [strap, tail], asm=tr)
    lib.join("tool_roll_latch", [lib.box("l", xs - 0.014, xs + 0.014, -0.540, -0.520, zm + 0.0002, zm + 0.003, mat="zinc", bevel=0.001),
                                 lib.box("l", xs - 0.006, xs + 0.006, -0.536, -0.524, zm + 0.003, zm + 0.016, mat="zinc", bevel=0.001)], asm=tr)
    # 09110: screw bottle jack, built upright about the origin, then laid down head forward with its base on the riser (X 1.456)
    jk = Asm("int_jack", "Bottle jack", G, parent=tk, out=(0, 0, 1), info={"Type": "screw bottle jack", "Stowage": "lying, base against the riser"})
    jx0, jy, jz = 1.4555, -0.345, zm + 0.0455
    R = Matrix.Translation((jx0, jy, jz)) @ Matrix.Rotation(math.radians(-90), 4, "Y")
    base = lib.box("jack_base", -0.045, 0.045, -0.045, 0.045, 0.0, 0.012, mat=BLK, bevel=0.003)
    body = lib.lathe("jack_barrel", [(0.0, 0.012), (0.040, 0.012), (0.040, 0.022), (0.033, 0.030), (0.033, 0.135), (0.026, 0.145), (0.0, 0.145)], origin=(0, 0, 0),
                     axis=(0, 0, 1), seg=28, mat=BLK)
    gear = lib.cyl("jack_drive", (0.0, 0.030, 0.046), (0.0, 0.052, 0.046), 0.011, seg=6, mat=BLK, smooth=None)
    obs = [base, body, gear]
    ram = lib.cyl("jack_ram_screw", (0, 0, 0.145), (0, 0, 0.158), 0.014, seg=20, mat="steel")
    sad = lib.cyl("jack_ram_saddle", (0, 0, 0.158), (0, 0, 0.168), 0.024, seg=20, edge=0.003, mat="steel")
    for o in obs + [ram, sad]:
        o.data.transform(R)
    lib.join("jack_body", obs, asm=jk)
    lib.join("jack_ram", [ram, sad], asm=jk)
    xh = jx0 - 0.168 - 0.002                            # the head sits in an angle bracket bolted to the floor
    lib.join("jack_bracket", [lib.box("b", xh - 0.026, xh, jy - 0.028, jy + 0.028, zm + 0.0002, zm + 0.003, mat=BLK, bevel=0.0006),
                              lib.box("b", xh - 0.003, xh, jy - 0.028, jy + 0.028, zm + 0.0002, jz + 0.030, mat=BLK, bevel=0.0006)], asm=jk)
    _heads("jack_bracket_bolts", [(xh - 0.016, jy + d, zm + 0.003) for d in (-0.016, 0.016)], r=0.0050, h=0.0035, hexa=True, asm=jk)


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
