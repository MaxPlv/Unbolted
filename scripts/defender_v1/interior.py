"""Cab and load-area interior of the Defender 90 station wagon (LHD, 300Tdi era).

IPC pages: 449 tunnel, 450 floor plates, 451/453 seat base, 560-566 facia, 408 instruments,
245-247 steering wheel / column, 257-260 pedals, 274 handbrake, 575-577 seats, 581 belts.

Everything is built in world coordinates (see spec.py). Units that sit at an angle (seat
squab, instrument panel, steering wheel, column, pedal pads) are modelled in a local frame
and moved into place with _T(ob, M).
"""
import math
import bpy
import bmesh
from mathutils import Vector, Matrix

from . import lib, mats, spec as S
from .lib import Asm

G = "interior"
PB = "paint_body"

mats.PALETTE.setdefault("webbing", dict(color=(0.030, 0.030, 0.034), roughness=0.85, sheen=0.4,
                                        bump=(0.30, 1600)))
mats.PALETTE.setdefault("needle_red", dict(color=(0.90, 0.10, 0.02), roughness=0.40))
mats.PALETTE.setdefault("button_red", dict(color=(0.60, 0.02, 0.02), roughness=0.35))
mats.PALETTE.setdefault("rocker_black", dict(color=(0.035, 0.035, 0.038), roughness=0.36))
mats.PALETTE.setdefault("decal_blue", dict(color=(0.10, 0.32, 0.95), roughness=0.5))
mats.PALETTE.setdefault("lamp_green", dict(color=(0.02, 0.55, 0.08), roughness=0.10,
                                           transmission=0.8, ior=1.45))
mats.PALETTE.setdefault("lamp_blue", dict(color=(0.03, 0.12, 0.75), roughness=0.10,
                                          transmission=0.8, ior=1.45))

# ----------------------------------------------------------------------------------------
# hard points
# ----------------------------------------------------------------------------------------
TH = 0.0025                                   # sheet-metal thickness
SHEET = dict(bevel=0.0008, bevel_seg=1)

SB_X0, SB_X1 = 1.000, 1.520                   # seat box
SB_Y = 0.770                                  # half width (door trim is at 0.79)
SB_Z0, SB_Z1 = S.Z_FLOOR, 0.950
NOTCH_Y0, NOTCH_Y1, NOTCH_X1 = -0.045, 0.175, 1.190   # recess for the transfer lever
ARCH_Y, ARCH_Z = 0.262, 0.908                 # tunnel arch in the seat-box front
Y_SEAT = 0.420

TUN_W, TUN_WT, TUN_ZT, TUN_RS = 0.250, 0.185, 0.900, 0.075
TUN_X0, TUN_X1 = 0.622, 1.210

COL_B = Vector(S.P_STEER_COLUMN_BULKHEAD)
# NOTE: the spec wheel centre (1.03, -0.40, 1.18) puts the lower rim inside the driver's
# cushion (rim bottom would be at Z 0.99, the seat box top is 0.95). The wheel is moved
# 0.03 forward and 0.10 up, on a steeper column from the same bulkhead point.
WHEEL_C = Vector((S.P_STEERING_WHEEL[0] - 0.030, S.P_STEERING_WHEEL[1],
                  S.P_STEERING_WHEEL[2] + 0.100))
COL_A = (WHEEL_C - COL_B).normalized()        # column axis, pointing at the driver
COL_LEN = (WHEEL_C - COL_B).length

IP_C = Vector((0.866, -0.400, 1.255))         # instrument panel centre
IP_N = Vector((0.988, 0.0, 0.155)).normalized()   # panel normal (towards the driver)
IP_W, IP_H = 0.500, 0.150
BIN_Y0, BIN_Y1 = -0.662, -0.138               # binnacle (cowl) outer faces
X_BH = 0.646                                  # cab-side face of the bulkhead steel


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


M_COL = _frame(COL_B, (0, 1, 0), COL_A)       # x = car right, y = up-forward, z = along column
M_WHEEL = _frame(WHEEL_C, (0, 1, 0), COL_A)
M_IP = _frame(IP_C, (0, 1, 0), IP_N)          # x = driver's right, y = up the panel


def _T(ob, M):
    ob.data.transform(M)
    ob.data.update()
    return ob


# ----------------------------------------------------------------------------------------
# helpers
# ----------------------------------------------------------------------------------------
def _ticks(h, r, k, n):
    a = [-h + r * i / k for i in range(k)]
    b = [-(h - r) + 2 * (h - r) * i / n for i in range(n + 1)]
    c = [h - r + r * (i + 1) / k for i in range(k)]
    return a + b + c


def _pad(name, L, W, T, r, M=None, mat="fabric_grey", side_mat=None, side_z=None, crown=0.0,
         k=4, n=(5, 5, 1), offset=(0, 0, 0), deform=None, asm=None):
    """Soft rounded pad (rounded box L x W x T, bottom at z=0, centred in x/y).

    crown bulges the top; offset + deform(Vector) are applied in pad coordinates, then M.
    side_mat is given to faces whose centre is below side_z.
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
    if side_mat:
        lib.set_mat_faces(ob, side_mat, lambda c: c.z < side_z)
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
    col = lib.get_col("Defender")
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


def _arch(w, wt, zt, rs, z0=0.6905, n=8):
    """Open polyline (y, z) of a tunnel section, left foot -> over the top -> right foot."""
    return lib.fillet2d([(-w, z0, 0), (-wt, zt, rs), (wt, zt, rs), (w, z0, 0)], n=n)


def _loop_pts(hx, hy, r, z, n=6):
    """Rounded-rectangle loop in the plane z, starting in the middle of the -y edge."""
    p = lib.fillet2d([(0.0, -hy, 0), (hx, -hy, r), (hx, hy, r), (-hx, hy, r), (-hx, -hy, r)], n=n)
    p.append(p[0])
    return [Vector((x, y, z)) for x, y in p]


# ----------------------------------------------------------------------------------------
# floor plates and mats
# ----------------------------------------------------------------------------------------
def _floor():
    for sy, sn, nm in ((-1, "L", "left"), (1, "R", "right")):
        a = Asm(f"int_floor_{sn}", f"Front floor plate, {nm}", G, out=(0, sy * 0.6, 0.8), info={
            "Material": "aluminium sheet with stiffening ribs",
            "Fixing": "screws around the edge, removable",
        })
        pts = lib.fillet2d([(0.462, sy * 0.285), (0.462, sy * 0.786), (0.998, sy * 0.786),
                            (0.998, sy * 0.285)], 0.012)
        obs = [lib.prism(f"floor_plate_{sn}_sheet", pts, "XY", 0.6865, 0.690, mat=PB, **SHEET)]
        for k, y in enumerate((0.350, 0.443, 0.536, 0.629, 0.722)):
            obs.append(lib.prism(f"floor_rib_{sn}_{k}",
                                 lib.rect2d(0.505, 0.945, sy * y - 0.013, sy * y + 0.013, 0.012),
                                 "XY", 0.6895, 0.6932, mat=PB, **SHEET))
        lib.join(f"floor_plate_{sn}", obs, asm=a)
        scr = [(0.482, sy * y, 0.690) for y in (0.32, 0.47, 0.62, 0.760)]
        scr += [(x, sy * 0.776, 0.690) for x in (0.56, 0.70, 0.84, 0.955)]
        _heads(f"floor_screws_{sn}", scr, r=0.0065, h=0.003, asm=a)


def _mats():
    for sy, sn, nm in ((-1, "L", "left"), (1, "R", "right")):
        a = Asm(f"int_mat_F{sn}", f"Front rubber mat, {nm}", G, out=(0, sy * 0.8, 0.6),
                info={"Material": "moulded rubber"})
        z0 = 0.6934
        base = lib.prism(f"mat_F{sn}_base",
                         lib.rect2d(0.495, 0.968, sy * 0.312, sy * 0.765, 0.03), "XY",
                         z0, z0 + 0.0045, mat="rubber_mat", bevel=0.0012, bevel_seg=1)
        ribs = []
        x = 0.520
        while x < 0.945:
            ribs.append((x, x + 0.009, sy * 0.335, sy * 0.742, z0 + 0.004, z0 + 0.0072))
            x += 0.020
        rb = _boxes(f"mat_F{sn}_ribs", ribs, mat="rubber_mat")
        lib.join(f"mat_F{sn}", [base, rb], asm=a)

    a = Asm("int_mat_load", "Load space mat", G, out=(1, 0, 0.3),
            info={"Material": "ribbed rubber"})
    z0 = S.Z_TUB_FLOOR + 0.0032                     # lies on the tub-floor ribs (3 mm high)
    yw, yi = 0.775, 0.485
    pts = lib.fillet2d([(1.585, -yw), (1.885, -yw), (1.885, -yi), (2.865, -yi), (2.865, -yw),
                        (2.965, -yw), (2.965, yw), (2.865, yw), (2.865, yi), (1.885, yi),
                        (1.885, yw), (1.585, yw)], 0.012)
    base = lib.prism("mat_load_base", pts, "XY", z0, z0 + 0.005, mat="rubber_mat",
                     bevel=0.0012, bevel_seg=1)
    ribs = []
    y = -0.46
    while y < 0.461:
        ribs.append((1.605, 2.945, y - 0.0045, y + 0.0045, z0 + 0.0045, z0 + 0.0078))
        y += 0.020
    for sy in (-1, 1):
        y = 0.50
        while y < 0.761:
            ribs.append((1.605, 1.865, sy * y - 0.0045, sy * y + 0.0045, z0 + 0.0045, z0 + 0.0078))
            ribs.append((2.885, 2.945, sy * y - 0.0045, sy * y + 0.0045, z0 + 0.0045, z0 + 0.0078))
            y += 0.020
    rb = _boxes("mat_load_ribs", ribs, mat="rubber_mat")
    lib.join("mat_load", [base, rb], asm=a)


# ----------------------------------------------------------------------------------------
# gearbox tunnel, diaphragm, lever gaiters
# ----------------------------------------------------------------------------------------
def _lever_pt(p0, p1, z):
    p0, p1 = Vector(p0), Vector(p1)
    return p0 + (p1 - p0) * ((z - p0.z) / (p1.z - p0.z))


GEAR_KNOB = (0.90, -0.03, 1.12)
TRANS_KNOB = (1.08, 0.08, 1.02)


def _tunnel():
    tun = Asm("int_tunnel", "Gearbox tunnel cover", G, out=(0.25, 0, 1), info={
        "Purpose": "covers the gearbox and transfer box",
        "Fixing": "screws to the floor plates and seat base, removable",
    })
    outer = _arch(TUN_W, TUN_WT, TUN_ZT, TUN_RS)
    inner = _arch(TUN_W - TH, TUN_WT - TH, TUN_ZT - TH, TUN_RS - TH)
    sec = outer + inner[::-1]
    shell = lib.loft_yz("tunnel_shell", [(x, sec) for x in (TUN_X0, 0.80, 1.00, TUN_X1)],
                        mat=PB, **SHEET)
    g0 = _lever_pt(S.P_GEAR_LEVER, GEAR_KNOB, TUN_ZT)
    t0 = _lever_pt(S.P_TRANSFER_LEVER, TRANS_KNOB, TUN_ZT)
    lib.boolean_cut(shell, [
        lib.cyl("cut", (g0.x, g0.y, 0.86), (g0.x, g0.y, 0.94), 0.042, seg=32),
        lib.cyl("cut", (t0.x, t0.y, 0.86), (t0.x, t0.y, 0.94), 0.034, seg=32)])
    obs = [shell]
    # swage beads over the arch and the floor flanges
    for k, x in enumerate((0.70, 0.84)):
        obs.append(lib.tube(f"tunnel_bead_{k}", [(x, y, z - 0.002) for y, z in outer[1:-1]],
                            0.006, seg=8, mat=PB))
    for sy in (-1, 1):
        obs.append(lib.box(f"tunnel_flange_{sy}", 0.650, 0.998, sy * 0.246, sy * 0.302,
                           0.6902, 0.6927, mat=PB, **SHEET))
    lib.join("tunnel_panel", obs, asm=tun)
    scr = [(x, sy * 0.286, 0.6927) for sy in (-1, 1) for x in (0.70, 0.80, 0.90, 0.975)]
    _heads("tunnel_screws", scr, r=0.006, h=0.003, asm=tun)

    # diaphragm: flat panel that seals the tunnel to the bulkhead opening
    dia = Asm("int_tunnel_diaphragm", "Tunnel diaphragm panel", G, parent=tun, out=(1, 0, 0), info={
        "Purpose": "seals the tunnel to the bulkhead aperture",
    })
    do = _arch(0.292, 0.235, 0.966, 0.085)
    di = _arch(TUN_W + 0.001, TUN_WT + 0.001, TUN_ZT + 0.001, TUN_RS + 0.001)
    lib.prism("diaphragm_panel", do + di[::-1], "YZ", X_BH, X_BH + TH, mat=PB, asm=dia, **SHEET)
    mid = _arch(0.272, 0.212, 0.9455, 0.080, n=3)
    _heads("diaphragm_screws", [(X_BH + TH, y, z) for y, z in mid[1:-1]] +
           [(X_BH + TH, sy * 0.271, zz) for sy in (-1, 1) for zz in (0.74, 0.82)],
           axis=(1, 0, 0), r=0.006, h=0.003, asm=dia)

    # gaiters ------------------------------------------------------------------------------
    for key, label, p0, p1, zt, r0, r1, ncv, info in (
            ("int_gaiter_gear", "Gear lever gaiter", S.P_GEAR_LEVER, GEAR_KNOB,
             1.035, 0.054, 0.026, 4, {"Gearbox": "R380, 5-speed"}),
            ("int_gaiter_transfer", "Transfer lever gaiter", S.P_TRANSFER_LEVER,
             TRANS_KNOB, 0.965, 0.042, 0.026, 2,
             {"Transfer Box": "LT230",
              "Lever": "low range and centre differential lock"})):
        a = Asm(key, label, G, parent=tun, out=(0, 0, 1), info=info)
        zb = TUN_ZT + 0.0035
        b0, b1 = _lever_pt(p0, p1, zb), _lever_pt(p0, p1, zt)
        ax = (Vector(p1) - Vector(p0)).normalized()
        bel = _bellows(key + "_bellows", b0, b1, r0, r1, ncv, depth=0.008 if ncv > 2 else 0.006)
        fl = lib.ring(key + "_flange", (b0.x, b0.y, TUN_ZT + 0.0005), (b0.x, b0.y, zb + 0.0005),
                      r0 + 0.013, r0 - 0.010, mat="rubber", seg=40)
        col = lib.ring(key + "_collar", b1 - ax * 0.006, b1 + ax * 0.016, 0.0255, 0.0205,
                       mat="rubber", seg=32)
        lib.join(key + "_rubber", [bel, fl, col], asm=a)
        rr = Asm(key + "_ring", "Gaiter retaining ring", G, parent=a, out=(0, 0, 1))
        lib.ring(key + "_ring_plate", (b0.x, b0.y, zb + 0.0005), (b0.x, b0.y, zb + 0.0025),
                 r0 + 0.016, r0 + 0.003, mat="zinc", seg=40, asm=rr)
        lib.bolt_circle(key + "_ring_screws", (b0.x, b0.y, zb + 0.0025), (0, 0, 1), r0 + 0.0095,
                        6 if ncv > 2 else 4, 0.0035, 0.002, hexagon=False, mat="steel_dark",
                        asm=rr, phase=0.4)


# ----------------------------------------------------------------------------------------
# seat box (seat base)
# ----------------------------------------------------------------------------------------
LIDS = (  # key suffix, label, x0, x1, y0, y1, info
    ("L", "Battery box lid", 1.065, 1.465, -0.725, -0.305,
     {"Under Lid": "battery (under the driver's seat)"}),
    ("C", "Centre access lid", 1.235, 1.465, -0.200, 0.200,
     {"Under Lid": "access to the transfer box"}),
    ("R", "Right-hand compartment lid", 1.065, 1.465, 0.305, 0.725,
     {"Under Lid": "fuel tank"}),
)


def _seat_base():
    sb = Asm("int_seat_base", "Seat base", G, out=(0, 0, 1), info={
        "Construction": "sheet-metal box with three access openings",
        "Left": "battery compartment",
        "Right": "above the fuel tank",
    })
    x0, x1, y, z0, z1 = SB_X0, SB_X1, SB_Y, SB_Z0, SB_Z1
    top = lib.prism("seatbox_top", [(x0, -y), (x1, -y), (x1, y), (x0, y), (x0, NOTCH_Y1),
                                    (NOTCH_X1, NOTCH_Y1), (NOTCH_X1, NOTCH_Y0), (x0, NOTCH_Y0)],
                    "XY", z1 - TH, z1, mat=PB,
                    holes=[lib.rect2d(l[2], l[3], l[4], l[5], 0.02) for l in LIDS], **SHEET)
    obs = [top]
    # rear wall with a notch for the fuel filler hose
    obs.append(lib.prism("seatbox_rear", lib.fillet2d(
        [(-y, z0, 0), (0.625, z0, 0), (0.625, 0.865, 0.03), (0.755, 0.865, 0.03), (0.755, z0, 0),
         (y, z0, 0), (y, z1, 0), (-y, z1, 0)], 0.0), "YZ", x1 - TH, x1, mat=PB, **SHEET))
    for sy in (-1, 1):
        obs.append(lib.box(f"seatbox_end_{sy}", x0, x1, sy * (y - TH), sy * y, z0, z1, mat=PB,
                           **SHEET))
        obs.append(lib.box(f"seatbox_div_{sy}", x0 + TH, x1 - TH, sy * 0.266, sy * (0.266 + TH),
                           z0, z1 - TH, mat=PB, **SHEET))
        # floor flange in front of the box
        obs.append(lib.box(f"seatbox_flange_{sy}", x0 - 0.026, x0, sy * ARCH_Y, sy * y,
                           z0 + 0.0002, z0 + 0.0027, mat=PB, **SHEET))
    # walls of the lever recess
    zr = TUN_ZT + 0.0008
    obs.append(lib.box("seatbox_recess_a", x0, NOTCH_X1, NOTCH_Y0 - TH, NOTCH_Y0, zr, z1,
                       mat=PB, **SHEET))
    obs.append(lib.box("seatbox_recess_b", x0, NOTCH_X1, NOTCH_Y1, NOTCH_Y1 + TH, zr, z1,
                       mat=PB, **SHEET))
    obs.append(lib.box("seatbox_recess_c", NOTCH_X1, NOTCH_X1 + TH, NOTCH_Y0 - TH, NOTCH_Y1 + TH,
                       zr, z1, mat=PB, **SHEET))
    # battery tray floor (left bay); the right bay is open to the fuel tank
    obs.append(lib.box("seatbox_tray", x0 + TH, x1 - TH, -y + TH, -0.266 - TH, z0 + 0.002,
                       z0 + 0.0045, mat=PB, **SHEET))
    lib.join("seatbox_carcass", obs, asm=sb)
    riv = [(x, sy * yy, z1) for sy in (-1, 1) for yy in (0.285, 0.752) for x in (1.03, 1.26, 1.49)]
    riv += [(1.495, yy, z1) for yy in (-0.62, -0.42, 0.42, 0.62)]
    _heads("seatbox_rivets", riv, r=0.0045, h=0.0015, mat="alu", asm=sb)

    # front panel: two pressings left and right of the tunnel arch
    fp = Asm("int_seat_base_front", "Seat base front panel", G, parent=sb,
             out=(-1, 0, 0), info={"Cut-out": "arch for the gearbox tunnel"})
    lib.prism("seatbox_front_L", lib.fillet2d(
        [(-y, z0, 0), (-ARCH_Y, z0, 0), (-ARCH_Y, ARCH_Z, 0.07), (NOTCH_Y0, ARCH_Z, 0),
         (NOTCH_Y0, z1, 0), (-y, z1, 0)], 0.0), "YZ", x0, x0 + TH, mat=PB, asm=fp, **SHEET)
    lib.prism("seatbox_front_R", lib.fillet2d(
        [(ARCH_Y, z0, 0), (y, z0, 0), (y, z1, 0), (NOTCH_Y1, z1, 0), (NOTCH_Y1, ARCH_Z, 0),
         (ARCH_Y, ARCH_Z, 0.045)], 0.0), "YZ", x0, x0 + TH, mat=PB, asm=fp, **SHEET)
    for sy in (-1, 1):
        lib.prism(f"seatbox_front_swage_{sy}", lib.rect2d(sy * 0.330, sy * 0.715, 0.842, 0.872, 0.014),
                  "YZ", x0 - 0.004, x0 + 0.001, mat=PB, asm=fp, bevel=0.002)
    _heads("seatbox_front_plugs", [(x0, sy * yy, 0.80) for sy in (-1, 1) for yy in (0.40, 0.52)],
           axis=(-1, 0, 0), r=0.0085, h=0.003, mat="plastic_black", asm=fp)
    _heads("seatbox_front_screws",
           [(x0 - 0.013, sy * yy, z0 + 0.0027) for sy in (-1, 1) for yy in (0.32, 0.46, 0.60, 0.74)],
           r=0.006, h=0.003, asm=fp)

    # lids -----------------------------------------------------------------------------------
    for sn, label, lx0, lx1, ly0, ly1, info in LIDS:
        la = Asm(f"int_seat_base_lid_{sn}", label, G, parent=sb, out=(0, 0, 1), info=info)
        o = 0.013
        plate = lib.prism(f"lid_{sn}_plate", lib.rect2d(lx0 - o, lx1 + o, ly0 - o, ly1 + o, 0.022),
                          "XY", z1, z1 + TH, mat=PB, **SHEET)
        press = lib.prism(f"lid_{sn}_pressing",
                          lib.rect2d(lx0 + 0.035, lx1 - 0.035, ly0 + 0.035, ly1 - 0.035, 0.03),
                          "XY", z1 + TH - 0.0003, z1 + TH + 0.0022, mat=PB, **SHEET)
        yc = (ly0 + ly1) / 2
        tab = lib.box(f"lid_{sn}_tab", lx0 - o - 0.012, lx0 - o + 0.004, yc - 0.03, yc + 0.03,
                      z1 + 0.0002, z1 + TH, mat=PB, **SHEET)
        lib.join(f"lid_{sn}", [plate, press, tab], asm=la)
        if sn != "C":
            # over-centre catch on the front face of the box
            lib.box(f"lid_{sn}_catch", x0 - 0.011, x0, yc - 0.014, yc + 0.014, 0.895, 0.948,
                    mat="zinc", asm=la, bevel=0.003)
            lib.tube(f"lid_{sn}_catch_loop", [(x0 - 0.008, yc - 0.010, 0.935),
                                              (x0 - 0.008, yc - 0.010, 0.958),
                                              (x0 - 0.008, yc + 0.010, 0.958),
                                              (x0 - 0.008, yc + 0.010, 0.935)], 0.002, seg=8,
                     fillet=0.005, mat="steel", asm=la)
        else:
            _heads(f"lid_{sn}_screws", [(xx, yy, z1 + TH) for xx in (lx0 + 0.005, lx1 - 0.005)
                                        for yy in (ly0 + 0.03, ly1 - 0.03)], r=0.006, h=0.003,
                   asm=la)


# ----------------------------------------------------------------------------------------
# handbrake lever
# ----------------------------------------------------------------------------------------
def _handbrake():
    hb = Asm("int_handbrake", "Handbrake lever", G, out=(-0.6, 0, 0.8), info={
        "Acts On": "transmission drum brake behind the transfer box",
        "Operation": "mechanical",
    })
    y = -0.120
    P = Vector((0.976, y, 0.931))
    ang = math.radians(15)
    d = Vector((-math.cos(ang), 0, math.sin(ang)))
    up = Vector((math.sin(ang), 0, math.cos(ang)))
    # bracket on the seat-box front face
    br = Asm("int_handbrake_bracket", "Handbrake lever bracket", G, parent=hb, out=(0, 0, -1))
    cheek = lib.fillet2d([(1.000, 0.909), (1.000, 0.949), (0.968, 0.949), (0.956, 0.931),
                          (0.966, 0.912)], 0.006)
    obs = [lib.box("hb_base", 0.9945, 1.000, y - 0.034, y + 0.034, 0.909, 0.949, mat="steel_dark",
                   bevel=0.001)]
    for k, dy in enumerate((-0.0125, 0.0095)):
        obs.append(lib.prism(f"hb_cheek_{k}", cheek, "XZ", y + dy, y + dy + 0.003,
                             mat="steel_dark", bevel=0.0008))
    lib.join("hb_bracket", obs, asm=br)
    lib.cyl("hb_pivot", (P.x, y - 0.017, P.z), (P.x, y + 0.017, P.z), 0.005, seg=16, edge=0.001,
            mat="zinc", asm=br)
    _heads("hb_bolts", [(0.9945, y + dy, 0.929) for dy in (-0.026, 0.026)], axis=(-1, 0, 0),
           r=0.007, h=0.005, hexa=True, asm=br)
    # ratchet sector between the cheeks
    lib.prism("hb_ratchet", [(0.994, 0.912), (0.994, 0.926), (0.962, 0.921), (0.966, 0.911)],
              "XZ", y - 0.0015, y + 0.0015, mat="steel", asm=br, bevel=0.0)

    # lever: flat root + round bar
    root = _sweep("hb_lever_root", [P - d * 0.020, P + d * 0.085], 0.020, 0.006,
                  wdir=up, mat="steel_dark", bevel=0.001)
    bar = lib.cyl("hb_lever_bar", P + d * 0.075, P + d * 0.250, 0.0085, seg=20, mat="steel_dark")
    lib.join("hb_lever", [root, bar], asm=hb)
    # grip with finger ridges
    prof = [(0.009, 0.0), (0.0155, 0.004)]
    for k in range(5):
        h = 0.012 + k * 0.020
        prof += [(0.0165, h), (0.0165, h + 0.010), (0.0150, h + 0.013), (0.0150, h + 0.017)]
    prof += [(0.0165, 0.112), (0.0165, 0.118), (0.013, 0.124), (0.006, 0.126)]
    gr = Asm("int_handbrake_grip", "Handbrake lever grip", G, parent=hb, out=tuple(d))
    lib.lathe("hb_grip", prof, origin=P + d * 0.140, axis=d, seg=28, mat="rubber", smooth=50,
              asm=gr)
    lib.cyl("hb_button", P + d * 0.262, P + d * 0.276, 0.0058, seg=16, edge=0.0015,
            mat="plastic_black", asm=gr)
    # gaiter
    ga = Asm("int_handbrake_gaiter", "Handbrake lever gaiter", G, parent=hb,
             out=tuple(d))
    bel = _bellows("hb_gaiter_bellows", P + d * 0.028, P + d * 0.110, 0.030, 0.014, 3,
                   depth=0.006, hole=0.0095, wall=0.0025, seg=24, nrm=d)
    base = lib.ring("hb_gaiter_base", P + d * 0.020, P + d * 0.030, 0.034, 0.012, mat="rubber",
                    seg=24)
    lib.join("hb_gaiter", [bel, base], asm=ga)


# ----------------------------------------------------------------------------------------
# pedals
# ----------------------------------------------------------------------------------------
def _pedal(key, label, parent, y_arm, y_pad, cl, pad_c, pad_n, pad_w, pad_h, w0, w1, info,
           spring=True):
    a = Asm(key, label, G, parent=parent, out=(1, 0, 0), info=info)
    px, pz = cl[0]
    # pivot bracket on the bulkhead
    br = [lib.box(key + "_br_back", X_BH, 0.665, y_arm - 0.028, y_arm + 0.028, pz - 0.035,
                  pz + 0.035, mat="steel_dark", bevel=0.001)]
    for k, dy in enumerate((-0.016, 0.013)):
        br.append(lib.prism(key + f"_br_cheek_{k}", lib.fillet2d(
            [(0.664, pz - 0.030), (0.664, pz + 0.030), (px + 0.004, pz + 0.018),
             (px + 0.014, pz), (px + 0.004, pz - 0.018)], 0.006),
            "XZ", y_arm + dy, y_arm + dy + 0.003, mat="steel_dark", bevel=0.0008))
    lib.join(key + "_bracket", br, asm=a)
    lib.cyl(key + "_pivot", (px, y_arm - 0.021, pz), (px, y_arm + 0.021, pz), 0.006, seg=16,
            edge=0.001, mat="zinc", asm=a)
    # arm
    line = _smooth2d(cl, 0.05)
    arm = lib.prism(key + "_arm_bar", _strip2d(line, w0, w1), "XZ", y_arm - 0.004, y_arm + 0.004,
                    mat="paint_chassis", bevel=0.0012, bevel_seg=1)
    boss = lib.cyl(key + "_arm_boss", (px, y_arm - 0.011, pz), (px, y_arm + 0.011, pz), 0.013,
                   seg=24, edge=0.002, mat="paint_chassis")
    Mp = _frame(pad_c, (0, 1, 0), pad_n)
    Mp = Mp @ Matrix.Translation((y_pad - pad_c[1], 0, 0))
    plate = _T(lib.box(key + "_arm_plate", -pad_w / 2 + 0.003, pad_w / 2 - 0.003,
                       -pad_h / 2 + 0.003, pad_h / 2 - 0.003, -0.010, -0.006, mat="paint_chassis",
                       bevel=0.001), Mp)
    lib.join(key + "_arm", [arm, boss, plate], asm=a)
    # rubber pad with ridges
    pad = _pad(key + "_pad_body", pad_w, pad_h, 0.010, 0.004, mat="rubber", k=2, n=(2, 2, 1),
               offset=(0, 0, -0.007))
    nr = max(3, int(pad_h / 0.012))
    ridges = _boxes(key + "_pad_ridges",
                    [(-pad_w / 2 + 0.004, pad_w / 2 - 0.004,
                      -pad_h / 2 + 0.006 + i * (pad_h - 0.012) / nr,
                      -pad_h / 2 + 0.006 + i * (pad_h - 0.012) / nr + 0.005, 0.002, 0.0052)
                     for i in range(nr + 1)], mat="rubber")
    pj = lib.join(key + "_pad", [pad, ridges], asm=a)
    _T(pj, Mp)
    if spring:
        lib.spring(key + "_spring", (px + 0.020, y_arm + 0.012, pz - 0.062), 0.005, 0.0011,
                   0.075, turns=16, seg=6, per_turn=10, axis=(-0.20, 0, 1), mat="steel", asm=a)
    return a


def _pedals():
    pd = Asm("int_pedals", "Pedal box", G, out=(1, 0, 0.2), info={
        "Pedals": "clutch, brake, accelerator",
        "Location": "left-hand footwell (left-hand drive)",
    })
    _pedal("int_pedal_clutch", "Clutch pedal", pd, -0.605, -0.620,
           [(0.678, 1.050), (0.700, 0.990), (0.708, 0.930), (0.694, 0.880), (0.676, 0.858)],
           (0.670, -0.620, 0.850), (0.82, 0, 0.57), 0.068, 0.052, 0.024, 0.016,
           {"Clutch Operation": "hydraulic"})
    _pedal("int_pedal_brake", "Brake pedal", pd, -0.455, -0.470,
           [(0.678, 1.050), (0.700, 0.990), (0.708, 0.930), (0.694, 0.880), (0.676, 0.858)],
           (0.670, -0.470, 0.850), (0.82, 0, 0.57), 0.068, 0.052, 0.024, 0.016,
           {"Brake Operation": "hydraulic with vacuum servo"})
    _pedal("int_pedal_accel", "Accelerator pedal", pd, -0.330, -0.338,
           [(0.676, 1.040), (0.692, 0.985), (0.699, 0.930), (0.697, 0.880)],
           (0.688, -0.338, 0.850), (0.90, 0, 0.44), 0.040, 0.100, 0.016, 0.012,
           {"Operation": "cable"}, spring=False)


# ----------------------------------------------------------------------------------------
# front seats
# ----------------------------------------------------------------------------------------
def _upholstery(name, L, W, T, r, M, flutes, bolster, roll, taper=0.0, crown=0.005, asm=None):
    """Seat pad: body + fluted centre panel + side bolsters + end roll + piping, one object.

    flutes  = (x0, x1, count, width)        rolls lying across, along the local x axis
    bolster = (xc, length, y_centre, width, height above the body top)
    roll    = (xc, length, width, height above the body top)
    Local frame: x = length, y = width, z = thickness (top face at z = T).
    """
    def deform(p):
        if taper:
            p = p.copy()
            p.y *= 1 - taper * (p.x / L + 0.5)
        return p

    zs = T * 0.55
    obs = [_pad(name + "_body", L, W, T, r, crown=crown, k=5, n=(6, 6, 1), side_mat="vinyl_black",
                side_z=zs, deform=deform)]
    fx0, fx1, nf, fw = flutes
    fl = (fx1 - fx0) / nf
    for i in range(nf):
        obs.append(_pad(f"{name}_flute_{i}", fl - 0.002, fw, 0.030, 0.013, k=3, n=(2, 4, 1),
                        offset=(fx0 + fl * (i + 0.5), 0, T - 0.022), deform=deform))
    bx, bl, by, bw, bh = bolster
    for sy in (-1, 1):
        obs.append(_pad(f"{name}_bolster_{sy}", bl, bw, 0.050, 0.024, k=4, n=(6, 2, 1),
                        offset=(bx, sy * by, T - 0.050 + bh), deform=deform))
    rx, rl, rw, rh = roll
    obs.append(_pad(f"{name}_roll", rl, rw, 0.040, 0.018, k=3, n=(2, 4, 1),
                    offset=(rx, 0, T - 0.040 + rh), deform=deform))
    # piping on the seam between the cloth face and the vinyl border
    loop = [deform(p) for p in _loop_pts(L / 2 + 0.0005, W / 2 + 0.0005, r, zs)]
    obs.append(lib.tube(name + "_piping", loop, 0.0032, seg=8, cap=False, mat="vinyl_black"))
    for sy in (-1, 1):
        yy = sy * (by - bw / 2 - 0.002)
        obs.append(lib.tube(f"{name}_seam_{sy}",
                            [deform(Vector((fx0 - 0.01, yy, T + 0.001))),
                             deform(Vector(((fx0 + fx1) / 2, yy, T + 0.003))),
                             deform(Vector((fx1 + 0.01, yy, T + 0.001)))],
                            0.0028, seg=8, mat="vinyl_black"))
    ob = lib.join(name, obs, asm=asm)
    _T(ob, M)
    return ob


def _seat(key, label, sy, info):
    yc = sy * Y_SEAT
    seat = Asm(key, label, G, out=(0, sy * 0.9, 0.45), info=info)
    zt = SB_Z1 + TH                      # top of the lids
    hw = 0.245                           # half width of the seat

    # runners --------------------------------------------------------------------------------
    ru = Asm(key + "_runners", "Seat runners", G, parent=seat, out=(0, 0, -1),
             info={"Adjustment": "fore and aft"})
    for dy, tg in ((-0.190, "a"), (0.190, "b")):
        y = yc + dy
        fixed = [lib.box(f"{key}_rail_{tg}", 1.030, 1.500, y - 0.015, y + 0.015, zt + 0.005,
                         zt + 0.015, mat="zinc", bevel=0.002)]
        for k, xx in enumerate((1.030, 1.480)):
            fixed.append(lib.box(f"{key}_foot_{tg}{k}", xx, xx + 0.022, y - 0.020, y + 0.020,
                                 SB_Z1, zt + 0.006, mat="zinc", bevel=0.001))
        lib.join(f"{key}_runner_fixed_{tg}", fixed, asm=ru)
        lib.box(f"{key}_runner_slide_{tg}", 1.045, 1.455, y - 0.011, y + 0.011, zt + 0.015,
                zt + 0.026, mat="steel_dark", asm=ru, bevel=0.002)
        _heads(f"{key}_runner_bolts_{tg}", [(1.041, y, zt + 0.006), (1.491, y, zt + 0.006)],
               r=0.0065, h=0.005, hexa=True, asm=ru)
    lib.tube(f"{key}_slide_handle", [(1.075, yc - 0.190, zt + 0.021), (1.022, yc - 0.190, zt + 0.021),
                                     (1.022, yc + 0.190, zt + 0.021), (1.075, yc + 0.190, zt + 0.021)],
             0.005, seg=10, fillet=0.03, mat="steel", asm=ru)

    # frame ----------------------------------------------------------------------------------
    fr = Asm(key + "_frame", "Seat frame", G, parent=seat, out=(0, 0, -0.6),
             info={"Construction": "welded from steel tubes and pressings"})
    zf = zt + 0.034
    pan = lib.box(f"{key}_pan", 1.030, 1.440, yc - 0.215, yc + 0.215, zf - 0.006, zf + 0.001,
                  mat="paint_chassis", bevel=0.004)
    loop = lib.tube(f"{key}_frame_loop", [Vector((1.235 + p.x, yc + p.y, zf - 0.002))
                                          for p in _loop_pts(0.212, 0.222, 0.035, 0)],
                    0.008, seg=10, cap=False, mat="paint_chassis")
    lib.join(f"{key}_subframe", [pan, loop], asm=fr)
    hinge = lib.fillet2d([(1.395, zf - 0.008), (1.495, zf - 0.008), (1.512, 1.060), (1.500, 1.150),
                          (1.462, 1.150), (1.440, 1.060)], 0.014)
    for k, s2 in enumerate((-1, 1)):
        lib.prism(f"{key}_hinge_{k}", hinge, "XZ", yc + s2 * (hw + 0.002),
                  yc + s2 * (hw + 0.008), mat="plastic_black", asm=fr, bevel=0.002)

    # cushion --------------------------------------------------------------------------------
    cu = Asm(key + "_cushion", "Seat cushion", G, parent=seat, out=(-0.3, 0, 1),
             info={"Trim": "cloth, vinyl sides"})
    Lc, Tc = 0.440, 0.080
    Mc = Matrix.Translation((1.230, yc, zf)) @ Matrix.Rotation(math.radians(2.0), 4, "Y")
    _upholstery(f"{key}_cushion_pad", Lc, 2 * hw, Tc, 0.032, Mc,
                flutes=(-0.135, 0.195, 5, 0.270), bolster=(-0.010, 0.400, 0.190, 0.094, 0.016),
                roll=(-0.176, 0.075, 0.272, 0.010), asm=cu)

    # squab ----------------------------------------------------------------------------------
    rec = math.radians(6.0)
    u = Vector((math.sin(rec), 0, math.cos(rec)))          # up the squab
    nrm = Vector((-math.cos(rec), 0, math.sin(rec)))       # its front face
    Ls, Ts = 0.530, 0.100
    Ob = Vector((1.490, yc, 1.055))                        # bottom of the back face
    Ms = _frame(Ob + u * (Ls / 2), u, nrm)
    sq = Asm(key + "_squab", "Seat squab", G, parent=seat, out=(0.6, 0, 0.8),
             info={"Adjustment": "squab recline"})
    _upholstery(f"{key}_squab_pad", Ls, 2 * hw - 0.010, Ts, 0.036, Ms,
                flutes=(-0.215, 0.130, 5, 0.262), bolster=(-0.020, 0.440, 0.186, 0.090, 0.022),
                roll=(0.188, 0.100, 0.270, 0.008), taper=0.08, crown=0.006, asm=sq)
    hoop = lib.tube(f"{key}_squab_hoop", [(-0.290, -0.185, 0.045), (0.200, -0.185, 0.045),
                                          (0.200, 0.185, 0.045), (-0.290, 0.185, 0.045)],
                    0.010, seg=10, fillet=0.06, mat="paint_chassis", asm=fr)
    _T(hoop, Ms)

    # head restraint -------------------------------------------------------------------------
    hr = Asm(key + "_headrest", "Head restraint", G, parent=seat, out=(0, 0, 1))
    _pad(f"{key}_headrest_pad", 0.160, 0.250, 0.085, 0.038, M=Ms, crown=0.004, k=5, n=(4, 6, 1),
         side_mat="vinyl_black", side_z=0.045, offset=(Ls / 2 + 0.110, 0, 0.012), asm=hr)
    for k, dy in enumerate((-0.062, 0.062)):
        st = lib.cyl(f"{key}_headrest_stalk_{k}", (Ls / 2 - 0.060, dy, 0.052),
                     (Ls / 2 + 0.060, dy, 0.052), 0.006, seg=14, mat="chrome", asm=hr)
        _T(st, Ms)

    # recline handwheel on the door side -------------------------------------------------------
    kn = Asm(key + "_recline", "Squab recline knob", G, parent=seat, out=(0, sy, 0))
    yk = yc + sy * (hw + 0.008)
    prof = [(0.012, 0.0), (0.030, 0.0), (0.032, 0.003), (0.032, 0.016), (0.028, 0.022),
            (0.012, 0.024)]
    lib.lathe(f"{key}_recline_knob", prof, origin=(1.468, yk, 1.045), axis=(0, sy, 0), seg=14,
              mat="plastic_black", smooth=25, asm=kn)
    return seat


def _seats():
    _seat("int_seat_FL", "Driver's seat", -1, {
        "Trim": "cloth with vinyl sides",
        "Adjustments": "fore and aft, squab recline",
        "Mounting": "on runners, on the seat base",
    })
    _seat("int_seat_FR", "Front passenger seat", 1, {
        "Trim": "cloth with vinyl sides",
        "Adjustments": "fore and aft, squab recline",
    })


# ----------------------------------------------------------------------------------------
# facia
# ----------------------------------------------------------------------------------------
def _crash_profile(full=True):
    if full:
        return lib.fillet2d([(X_BH, 1.214, 0.003), (X_BH, 1.267, 0.003), (0.846, 1.281, 0.024),
                             (0.839, 1.208, 0.028), (0.700, 1.204, 0.006)], n=8)
    return [(X_BH, 1.214), (X_BH, 1.267), (0.790, 1.2775), (0.790, 1.206), (0.700, 1.206)]


def _rocker(key, M, asm, lens="decal_white", tilt=7.0):
    """Rocker switch in a local frame: x right, y up, z out of the panel."""
    body = lib.box(key + "_case", -0.0115, 0.0115, -0.018, 0.018, -0.030, 0.0, mat="plastic_black",
                   bevel=0.001)
    bez = lib.prism(key + "_bezel", lib.rect2d(-0.0135, 0.0135, -0.020, 0.020, 0.002), "XY",
                    0.0, 0.003, holes=[lib.rect2d(-0.0105, 0.0105, -0.017, 0.017)],
                    mat="plastic_black", bevel=0.0006, bevel_seg=1)
    _T(lib.join(key + "_body", [body, bez], asm=asm), M)
    R = Matrix.Rotation(math.radians(tilt), 4, "X")
    rk = lib.box(key + "_paddle", -0.0098, 0.0098, -0.0162, 0.0162, -0.002, 0.0062,
                 mat="rocker_black", bevel=0.0015)
    sym = lib.box(key + "_lens", -0.006, 0.006, 0.004, 0.012, 0.0060, 0.0068, mat=lens, bevel=0.0)
    _T(lib.join(key + "_rocker", [rk, sym], asm=asm), M @ R)


def _col_cutter():
    c = lib.box("cut", -0.0505, 0.0505, -0.090, 0.0315, 0.18, 0.47, bevel=0.0)
    return _T(c, M_COL)


def _facia():
    fa = Asm("int_facia", "Facia (dashboard)", G, out=(1, 0, 0.25), info={
        "Construction": "padded crash pad, open shelf and lower heater duct",
        "Fixing": "to the bulkhead",
    })
    # crash pad ------------------------------------------------------------------------------
    cp = Asm("int_crash_pad", "Crash pad", G, parent=fa, out=(0.6, 0, 0.8),
             info={"Purpose": "safety padding below the windscreen"})
    full, red = _crash_profile(True), _crash_profile(False)
    obs = [lib.prism("crash_pad_a", full, "XZ", -0.780, BIN_Y0 - 0.002, mat="vinyl_black",
                     bevel=0.004, bevel_seg=3),
           lib.prism("crash_pad_b", red, "XZ", BIN_Y0 - 0.002, BIN_Y1 + 0.002, mat="vinyl_black",
                     bevel=0.004, bevel_seg=3),
           lib.prism("crash_pad_c", full, "XZ", BIN_Y1 + 0.002, 0.780, mat="vinyl_black",
                     bevel=0.004, bevel_seg=3)]
    lib.join("crash_pad", obs, asm=cp)
    endp = lib.fillet2d([(X_BH, 1.198, 0.003), (X_BH, 1.272, 0.003), (0.851, 1.286, 0.026),
                         (0.844, 1.202, 0.030), (0.700, 1.198, 0.006)], n=8)
    for sy in (-1, 1):
        lib.prism(f"crash_pad_end_{sy}", endp, "XZ", sy * 0.780, sy * 0.787, mat="plastic_black",
                  asm=cp, bevel=0.002)

    # demister outlets -----------------------------------------------------------------------
    for sy, sn, nm in ((-1, "L", "left"), (1, "R", "right")):
        da = Asm(f"int_demister_{sn}", f"Demister vent, {nm}", G, parent=fa,
                 out=(0, 0, 1))
        yc, zc = sy * 0.36, 1.2695
        fr = lib.prism(f"demister_{sn}_frame", lib.rect2d(0.670, 0.706, yc - 0.090, yc + 0.090, 0.006),
                       "XY", zc, zc + 0.006, holes=[lib.rect2d(0.677, 0.699, yc - 0.082, yc + 0.082)],
                       mat="plastic_black", bevel=0.001)
        vn = _boxes(f"demister_{sn}_vanes",
                    [(0.6835, 0.6850, yc - 0.082, yc + 0.082, zc, zc + 0.005),
                     (0.6910, 0.6925, yc - 0.082, yc + 0.082, zc, zc + 0.005),
                     (0.677, 0.699, yc - 0.001, yc + 0.001, zc, zc + 0.005)], mat="plastic_black")
        bk = lib.box(f"demister_{sn}_throat", 0.677, 0.699, yc - 0.082, yc + 0.082, zc - 0.002,
                     zc + 0.0015, mat="dial_face", bevel=0.0)
        lib.join(f"demister_{sn}", [fr, vn, bk], asm=da)

    # fresh-air flap levers --------------------------------------------------------------------
    for sn, yc, nm in (("L", -0.095, "left"), ("R", 0.115, "right")):
        va = Asm(f"int_vent_lever_{sn}", f"Vent flap control lever, {nm}", G, parent=fa,
                 out=(0.3, 0, 1), info={"Controls": "fresh-air flap below the windscreen"})
        lib.box(f"vent_{sn}_quadrant", 0.708, 0.762, yc - 0.011, yc + 0.011, 1.2725, 1.2775,
                mat="steel_dark", asm=va, bevel=0.001)
        _sweep(f"vent_{sn}_lever", [(0.722, yc, 1.274), (0.737, yc, 1.296), (0.757, yc, 1.312)],
               0.011, 0.003, wdir=(0, 1, 0), mat="zinc", asm=va, bevel=0.0006)
        lib.sphere(f"vent_{sn}_knob", (0.759, yc, 1.3135), 0.0095, seg=16, rings=10,
                   scale=(1.25, 1.0, 0.8), mat="plastic_black", asm=va)

    # parcel shelf + lower rail (heater duct) --------------------------------------------------
    ps = Asm("int_parcel_shelf", "Parcel shelf and lower facia rail", G, parent=fa, out=(1, 0, -0.2),
             info={"Lower Rail": "heater duct with padded roll"})
    rail = lib.fillet2d([(0.700, 1.050, 0.004), (0.835, 1.045, 0.012), (0.852, 1.085, 0.022),
                         (0.848, 1.122, 0.012), (0.800, 1.128, 0.010), (0.795, 1.094, 0.0),
                         (0.700, 1.094, 0.0)], 0.0, n=5)
    lib.prism("lower_rail", rail, "XZ", BIN_Y1 + 0.002, 0.776, mat="vinyl_black", asm=ps,
              bevel=0.003)
    lib.prism("lower_rail_stub", rail, "XZ", -0.776, BIN_Y0 - 0.002, mat="vinyl_black", asm=ps,
              bevel=0.003)
    lib.box("parcel_tray", X_BH, 0.800, BIN_Y1 + 0.004, 0.776, 1.094, 1.098, mat="plastic_grey",
            asm=ps, bevel=0.001)
    endw = lib.fillet2d([(X_BH, 1.050), (0.851, 1.046), (0.851, 1.204), (X_BH, 1.204)], 0.012)
    lib.prism("parcel_end_R", endw, "XZ", 0.776, 0.782, mat="plastic_black", asm=ps, bevel=0.001)
    lib.prism("parcel_end_L", [(X_BH, 1.098), (0.794, 1.098), (0.794, 1.204), (X_BH, 1.204)],
              "XZ", BIN_Y1 + 0.0005, BIN_Y1 + 0.004, mat="plastic_black", asm=ps, bevel=0.0005)
    # heater outlets in the rail face
    for k, yc in enumerate((0.20, 0.56)):
        lib.prism(f"rail_vent_{k}", lib.rect2d(yc - 0.045, yc + 0.045, 1.062, 1.084, 0.004), "YZ",
                  0.8445, 0.8475, holes=[lib.rect2d(yc - 0.040, yc + 0.040, 1.066, 1.080)],
                  mat="plastic_black", asm=ps, bevel=0.0006)

    # grab handle ----------------------------------------------------------------------------
    gh = Asm("int_grab_handle", "Grab handle", G, parent=fa, out=(1, 0, 0))
    bar = lib.tube("grab_bar", [(0.846, 0.390, 1.106), (0.888, 0.390, 1.106),
                                (0.888, 0.630, 1.106), (0.846, 0.630, 1.106)], 0.0095, seg=14,
                   fillet=0.022, mat="plastic_black")
    feet = [lib.cyl(f"grab_foot_{k}", (0.846, yy, 1.106), (0.853, yy, 1.106), 0.016, seg=20,
                    edge=0.002, mat="plastic_black") for k, yy in enumerate((0.390, 0.630))]
    lib.join("grab_handle", [bar] + feet, asm=gh)

    # centre switch panel ---------------------------------------------------------------------
    ce = Asm("int_centre_panel", "Centre switch panel", G, parent=fa,
             out=(1, 0, -0.3))
    lib.box("centre_panel_case", 0.795, 0.853, -0.086, 0.136, 0.990, 1.046, mat="plastic_black",
            asm=ce, bevel=0.004)
    for k, (yy, lens) in enumerate(((-0.058, "lamp_red"), (-0.024, "lamp_amber"))):
        _rocker(f"centre_switch_{k}", _frame((0.853, yy, 1.018), (0, 1, 0), (1, 0, 0)), ce, lens)
    Ml = _frame((0.853, 0.014, 1.018), (0, 1, 0), (1, 0, 0))
    _T(lib.ring("lighter_ring", (0, 0, 0), (0, 0, 0.004), 0.0135, 0.0095, seg=28, mat="chrome",
                asm=ce), Ml)
    _T(lib.lathe("lighter_knob", [(0.0, -0.03), (0.0092, -0.03), (0.0092, 0.006), (0.012, 0.008),
                                  (0.012, 0.013), (0.0, 0.014)], axis=(0, 0, 1), seg=24,
                 mat="plastic_black", asm=ce), Ml)
    ash = Asm("int_ashtray", "Ashtray", G, parent=ce, out=(1, 0, 0))
    lib.box("ashtray_drawer", 0.800, 0.858, 0.044, 0.126, 0.998, 1.038, mat="plastic_black",
            asm=ash, bevel=0.003)
    lib.box("ashtray_lip", 0.856, 0.862, 0.060, 0.110, 1.030, 1.036, mat="chrome", asm=ash,
            bevel=0.0015)

    # instrument binnacle (cowl) --------------------------------------------------------------
    bn = Asm("int_binnacle", "Instrument binnacle", G, parent=fa, out=(0.7, 0, 0.7),
             info={"Location": "in front of the driver, above the steering column"})
    bot = IP_C - Vector(M_IP.col[1][:3]) * (IP_H / 2)       # lower edge of the panel
    top = IP_C + Vector(M_IP.col[1][:3]) * (IP_H / 2)
    xa, za = 0.722, 1.292                                   # front edge of the cowl top
    xv = 0.902                                              # visor tip
    zv = za + (xv - xa) * 0.300
    tp = lib.prism("binnacle_top", [(xa, za), (xv, zv), (xv, zv + 0.007), (xa, za + 0.006)], "XZ",
                   BIN_Y0, BIN_Y1, mat="vinyl_black", bevel=0.002)
    cheek = [(xa, za), (xv, zv), (bot.x + 0.006, bot.z), (0.872, 1.070), (0.795, 1.070),
             (0.795, 1.286), (xa, 1.286)]
    obs = [tp]
    for k, (ya, yb) in enumerate(((BIN_Y0, BIN_Y0 + 0.007), (BIN_Y1 - 0.007, BIN_Y1))):
        obs.append(lib.prism(f"binnacle_cheek_{k}", cheek, "XZ", ya, yb, mat="vinyl_black",
                             bevel=0.002))
    obs.append(lib.box("binnacle_floor", 0.795, 0.872, BIN_Y0 + 0.007, BIN_Y1 - 0.007, 1.066,
                       1.070, mat="vinyl_black", bevel=0.001))
    lib.join("binnacle_cowl", obs, asm=bn)
    val = lib.prism("binnacle_valance", [(bot.x, bot.z), (bot.x + 0.004, bot.z + 0.0006),
                                         (0.872, 1.070), (0.868, 1.070)], "XZ",
                    BIN_Y0 + 0.007, BIN_Y1 - 0.007, mat="plastic_black", bevel=0.0008,
                    bevel_seg=1)
    lib.boolean_cut(val, [_col_cutter()])
    bn.add(val)
    _heads("binnacle_screws", [(0.83, yy, 1.066) for yy in (-0.60, -0.20)], axis=(0, 0, -1),
           r=0.005, h=0.003, asm=bn)
    return fa


# ----------------------------------------------------------------------------------------
# instrument panel
# ----------------------------------------------------------------------------------------
def _gauge(key, label, parent, u, v, r, depth, sweep, n_ticks, needle_at, info, pivot_dy=0.0,
           labels=(), zones=()):
    a = Asm(key, label, G, parent=parent, out=(1, 0, 0.16), info=info)
    M = M_IP @ Matrix.Translation((u, v, 0))
    can = lib.cyl(key + "_can", (0, 0, -depth), (0, 0, -0.0005), r - 0.002, seg=40, edge=0.002,
                  mat="zinc")
    term = _heads(key + "_terminals", [(dx, 0.3 * r, -depth) for dx in (-0.4 * r, 0, 0.4 * r)],
                  axis=(0, 0, -1), r=0.0035, h=0.008, mat="brass")
    _T(lib.join(key + "_body", [can, term], asm=a), M)
    bez = lib.lathe(key + "_bezel", [(r - 0.0035, 0.0), (r + 0.0045, 0.0), (r + 0.0045, 0.004),
                                     (r + 0.0015, 0.0075), (r - 0.0035, 0.0075)],
                    axis=(0, 0, 1), seg=64, closed=True, mat="plastic_black", smooth=50, asm=a)
    _T(bez, M)
    trim = lib.lathe(key + "_trim", [(r - 0.005, 0.002), (r - 0.0035, 0.002), (r - 0.0035, 0.0068),
                                     (r - 0.005, 0.0055)], axis=(0, 0, 1), seg=64, closed=True,
                     mat="chrome", smooth=50, asm=a)
    _T(trim, M)
    face = lib.cyl(key + "_dial", (0, 0, 0.0), (0, 0, 0.0016), r - 0.004, seg=64, mat="dial_face")
    a0, a1 = sweep
    bm = bmesh.new()
    rr = r - 0.004
    for i in range(n_ticks):
        ang = math.radians(a0 + (a1 - a0) * i / (n_ticks - 1))
        major = (i % 2 == 0)
        r0 = rr * (0.74 if major else 0.82)
        res = bmesh.ops.create_cube(bm, size=1.0)
        Mx = (Matrix.Translation((0, pivot_dy, 0)) @ Matrix.Rotation(ang, 4, "Z")
              @ Matrix.Translation(((r0 + rr * 0.93) / 2, 0, 0.0018))
              @ Matrix.Diagonal((rr * 0.93 - r0, 0.0016 if major else 0.0009, 0.0005, 1)))
        bmesh.ops.transform(bm, matrix=Mx, verts=res["verts"])
    marks = lib.obj_from_bm(key + "_marks", bm, mat="decal_white", smooth=None)
    extra = []
    for txt, tx, ty, ts, tm in labels:
        t = _text(key + "_txt", txt, ts, tm)
        t.data.transform(Matrix.Translation((tx, ty, 0.00185)))
        extra.append(t)
    for col, c0, c1 in zones:   # coloured band at the end of the scale
        zb = bmesh.new()
        for j in range(7):
            ang = math.radians(c0 + (c1 - c0) * j / 6)
            res = bmesh.ops.create_cube(zb, size=1.0)
            Mx = (Matrix.Translation((0, pivot_dy, 0)) @ Matrix.Rotation(ang, 4, "Z")
                  @ Matrix.Translation((rr * 0.965, 0, 0.0018))
                  @ Matrix.Diagonal((rr * 0.07, rr * abs(math.radians(c1 - c0)) / 5.5, 0.0005, 1)))
            bmesh.ops.transform(zb, matrix=Mx, verts=res["verts"])
        extra.append(lib.obj_from_bm(key + "_zone", zb, mat=col, smooth=None))
    if r > 0.04:   # odometer window on the speedometer
        extra.append(lib.box(key + "_odo", -0.016, 0.016, -0.026, -0.017, 0.0014, 0.0021,
                             mat="plastic_grey", bevel=0.0))
        extra.append(_boxes(key + "_odo_digits", [(-0.014 + 0.0058 * i, -0.014 + 0.0058 * i + 0.0036,
                                                   -0.0245, -0.0185, 0.0019, 0.0024)
                                                  for i in range(5)], mat="decal_white"))
    _T(lib.join(key + "_face", [face, marks] + extra, asm=a), M)
    ang = math.radians(a0 + (a1 - a0) * needle_at)
    L = (r - 0.004) * 0.86
    nd = lib.prism(key + "_needle_blade", [(-0.2 * L, -0.0013), (L, -0.0005), (L, 0.0005),
                                           (-0.2 * L, 0.0013)], "XY", 0.0030, 0.0038,
                   mat="needle_red", bevel=0.0)
    hub = lib.cyl(key + "_needle_hub", (0, 0, 0.0016), (0, 0, 0.0048), max(0.0045, r * 0.13),
                  seg=20, edge=0.0008, mat="plastic_black")
    nj = lib.join(key + "_needle", [nd, hub], asm=a)
    _T(nj, M @ Matrix.Translation((0, pivot_dy, 0)) @ Matrix.Rotation(ang, 4, "Z"))
    gl = lib.cyl(key + "_glass", (0, 0, 0.0056), (0, 0, 0.0068), r - 0.0036, seg=64, mat="glass",
                 asm=a)
    _T(gl, M)
    return a


SW_COLS, SW_ROWS = (0.106, 0.146), (0.045, 0.0, -0.045)
SL_HEAT, SL_FAN = (0.204, 0.228), (-0.222,)


def _slider(key, u, v, asm):
    blade = lib.box(key + "_blade", u - 0.001, u + 0.001, v - 0.004, v + 0.004, -0.004, 0.020,
                    mat="steel", bevel=0.0)
    grip = lib.box(key + "_grip", u - 0.006, u + 0.006, v - 0.009, v + 0.009, 0.014, 0.027,
                   mat="plastic_black", bevel=0.0025)
    _T(lib.join(key, [blade, grip], asm=asm), M_IP)


def _instrument_panel():
    ip = Asm("int_instrument_panel", "Instrument panel", G, out=(1, 0, 0.3), info={
        "Instruments": "speedometer, fuel and temperature gauges",
        "Cluster": "warning lights below the gauges",
    })
    hw, hh = IP_W / 2, IP_H / 2
    holes = [lib.circle2d(-0.125, 0.012, 0.0505, 48), lib.circle2d(-0.035, 0.036, 0.0275, 32),
             lib.circle2d(0.030, 0.036, 0.0275, 32),
             lib.rect2d(-0.060, 0.064, -0.032, -0.006)]
    for u in SW_COLS:
        for v in SW_ROWS:
            holes.append(lib.rect2d(u - 0.0118, u + 0.0118, v - 0.0183, v + 0.0183))
    for u in SL_HEAT + SL_FAN:
        holes.append(lib.rect2d(u - 0.003, u + 0.003, -0.048, 0.048))
    plate = lib.prism("ip_plate", lib.rect2d(-hw, hw, -hh, hh, 0.008), "XY", -0.004, 0.0,
                      holes=holes, mat="plastic_black", bevel=0.0006, bevel_seg=1)
    rim = lib.prism("ip_rim", lib.rect2d(-hw, hw, -hh, hh, 0.008), "XY", -0.001, 0.005,
                    holes=[lib.rect2d(-hw + 0.007, hw - 0.007, -hh + 0.007, hh - 0.007, 0.004)],
                    mat="plastic_black", bevel=0.0015)
    for ob in (plate, rim):
        lib.boolean_cut(_T(ob, M_IP), [_col_cutter()])
    lib.join("ip_panel", [plate, rim], asm=ip)
    _T(_heads("ip_screws", [(sx * (hw - 0.0035), sy * (hh - 0.02), 0.005) for sx in (-1, 1)
                            for sy in (-1, 1)], r=0.0032, h=0.0015, mat="steel_dark", asm=ip), M_IP)

    rs = 0.046 * 0.60
    nums = [(str(20 * i), rs * math.cos(math.radians(225 - 27 * i)),
             rs * math.sin(math.radians(225 - 27 * i)), 0.0062, "decal_white") for i in range(11)]
    nums.append(("km/h", 0.0, 0.0155, 0.0042, "decal_white"))
    _gauge("int_ip_speedo", "Speedometer", ip, -0.125, 0.012, 0.050, 0.050, (225, -45), 21, 0.0,
           {"Drive": "flexible cable from the transfer box", "Odometer": "total distance"},
           labels=nums)
    _gauge("int_ip_fuel", "Fuel gauge", ip, -0.035, 0.036, 0.027, 0.045,
           (140, 40), 5, 0.6, {"Sender": "float type, in the fuel tank"}, pivot_dy=-0.006,
           labels=[("0", -0.0105, -0.0005, 0.0042, "decal_white"),
                   ("1", 0.0105, -0.0005, 0.0042, "decal_white")],
           zones=[("needle_red", 140, 122)])
    _gauge("int_ip_temp", "Coolant temperature gauge", ip, 0.030, 0.036, 0.027,
           0.045, (140, 40), 5, 0.45, {"Sender": "in the cylinder head"}, pivot_dy=-0.006,
           labels=[("C", -0.0105, -0.0005, 0.0042, "decal_blue"),
                   ("H", 0.0105, -0.0005, 0.0042, "needle_red")],
           zones=[("decal_blue", 140, 122), ("needle_red", 58, 40)])

    # warning light block ----------------------------------------------------------------------
    wl = Asm("int_ip_warning", "Warning light cluster", G, parent=ip, out=(1, 0, 0.16), info={
        "Lights": "charge, oil pressure, glow plugs, brakes, main beam, indicators",
    })
    _T(lib.box("warn_case", -0.059, 0.063, -0.031, -0.007, -0.028, 0.0012, mat="plastic_black",
               bevel=0.001, asm=wl), M_IP)
    cols = ("lamp_red", "lamp_amber", "lamp_green", "lamp_red", "lamp_blue", "lamp_amber",
            "lamp_amber", "lamp_red", "lamp_green", "lamp_amber", "lamp_red", "lamp_green")
    lens = []
    for i in range(12):
        cu = -0.0565 + (i % 6) * 0.0200
        cv = -0.0185 if i < 6 else -0.0295
        lens.append(lib.box(f"warn_lens_{i}", cu, cu + 0.0175, cv, cv + 0.0095, 0.0012, 0.0026,
                            mat=cols[i], bevel=0.0))
    _T(lib.join("warn_lenses", lens, asm=wl), M_IP)

    # rocker switches --------------------------------------------------------------------------
    sw = Asm("int_ip_switches", "Rocker switches", G, parent=ip, out=(1, 0, 0.16), info={
        "Quantity": "6 rockers on the panel",
    })
    lenses = ("lamp_red", "decal_white", "lamp_amber", "decal_white", "lamp_green", "decal_white")
    k = 0
    for u in SW_COLS:
        for v in SW_ROWS:
            _rocker(f"ip_switch_{k}", M_IP @ Matrix.Translation((u, v, 0)), sw, lenses[k])
            k += 1

    # heater controls --------------------------------------------------------------------------
    ht = Asm("int_ip_heater_ctrl", "Heater controls", G, parent=ip,
             out=(1, 0, 0.16), info={"Levers": "temperature and air distribution"})
    obs = [lib.box("heater_graphic", 0.190, 0.242, -0.060, 0.060, 0.0, 0.0012, mat="rocker_black",
                   bevel=0.0)]
    for u in SL_HEAT:
        obs.append(lib.box("heater_slot", u - 0.0028, u + 0.0028, -0.048, 0.048, 0.0008, 0.0016,
                           mat="dial_face", bevel=0.0))
    obs.append(lib.box("heater_mark_hot", 0.1925, 0.1975, 0.004, 0.048, 0.0012, 0.0017,
                       mat="paint_red", bevel=0.0))
    obs.append(lib.box("heater_mark_cold", 0.1925, 0.1975, -0.048, -0.004, 0.0012, 0.0017,
                       mat="paint_blue", bevel=0.0))
    obs.append(_boxes("heater_marks", [(0.2345, 0.2395, -0.045 + 0.022 * i, -0.039 + 0.022 * i,
                                        0.0012, 0.0017) for i in range(5)], mat="decal_white"))
    _T(lib.join("heater_plate", obs, asm=ht), M_IP)
    _slider("heater_lever_temp", SL_HEAT[0], 0.026, ht)
    _slider("heater_lever_dist", SL_HEAT[1], -0.014, ht)

    fn = Asm("int_ip_fan_ctrl", "Heater fan control", G, parent=ip, out=(1, 0, 0.16),
             info={"Lever": "fan speed"})
    obs = [lib.box("fan_graphic", -0.240, -0.204, -0.060, 0.060, 0.0, 0.0012, mat="rocker_black",
                   bevel=0.0),
           lib.box("fan_slot", SL_FAN[0] - 0.0028, SL_FAN[0] + 0.0028, -0.048, 0.048, 0.0008,
                   0.0016, mat="dial_face", bevel=0.0),
           _boxes("fan_marks", [(-0.213, -0.208, -0.044 + 0.029 * i, -0.044 + 0.029 * i + 0.004,
                                 0.0012, 0.0017) for i in range(4)], mat="decal_white")]
    _T(lib.join("fan_plate", obs, asm=fn), M_IP)
    _slider("fan_lever", SL_FAN[0], -0.030, fn)


# ----------------------------------------------------------------------------------------
# steering wheel and column
# ----------------------------------------------------------------------------------------
def _half_sec(hw, h, th, sign, n=5):
    """C-shaped half-shell section (x, y) of the column shroud; sign +1 upper, -1 lower."""
    def outline(a, b, rc):
        return ([(a, 0.0)] + lib.arc2d(a - rc, b - rc, rc, 0, 90, n)
                + lib.arc2d(-a + rc, b - rc, rc, 90, 180, n) + [(-a, 0.0)])
    rc = min(0.024, h * 0.7)
    pts = outline(hw, h, rc) + outline(hw - th, h - th, max(rc - th, 0.003))[::-1]
    return [(x, sign * y) for x, y in pts]


def _steering():
    # column ---------------------------------------------------------------------------------
    co = Asm("int_steering_column", "Steering column", G, out=tuple(COL_A * 0.8 + Vector((0, 0, 0.3))),
             info={"Construction": "shaft in a tube, two-piece shroud",
                   "Switches": "two column stalks, ignition lock"})
    s_tube = COL_LEN - 0.062
    _T(lib.cyl("column_tube", (0, 0, -0.004), (0, 0, s_tube), 0.021, seg=28, edge=0.002,
               mat="paint_chassis", asm=co), M_COL)
    shaft = lib.cyl("column_shaft_bar", (0, 0, s_tube - 0.01), (0, 0, COL_LEN - 0.030), 0.010,
                    seg=20, edge=0.001, mat="steel")
    spl = lib.cyl("column_shaft_thread", (0, 0, COL_LEN - 0.030), (0, 0, COL_LEN - 0.016), 0.007,
                  seg=16, mat="steel")
    _T(lib.join("column_shaft", [shaft, spl], asm=co), M_COL)
    # flange on the bulkhead and the top support clamp
    fl = lib.box("column_flange", X_BH, X_BH + 0.004, COL_B.y - 0.060, COL_B.y + 0.060, 0.930, 1.045,
                 mat="steel_dark", bevel=0.001)
    sl = _T(lib.ring("column_seal", (0, 0, 0.026), (0, 0, 0.040), 0.031, 0.0212, seg=28,
                     mat="rubber"), M_COL)
    lib.join("column_bulkhead_plate", [fl, sl], asm=co)
    _heads("column_flange_bolts", [(X_BH + 0.004, COL_B.y + sy * 0.048, zz) for sy in (-1, 1)
                                   for zz in (0.945, 1.030)], axis=(1, 0, 0), r=0.0065, h=0.005,
           hexa=True, asm=co)
    s_c = 0.150
    clamp = _T(lib.ring("column_clamp_ring", (0, 0, s_c - 0.012), (0, 0, s_c + 0.012), 0.0245,
                        0.0212, seg=28, mat="paint_chassis"), M_COL)
    pc = COL_B + COL_A * s_c
    stay = lib.prism("column_clamp_stay", [(pc.x - 0.010, pc.z + 0.018), (pc.x + 0.010, pc.z + 0.026),
                                           (X_BH + 0.006, pc.z + 0.092), (X_BH, pc.z + 0.092),
                                           (X_BH, pc.z + 0.066)],
                     "XZ", COL_B.y - 0.014, COL_B.y + 0.014, mat="paint_chassis", bevel=0.001)
    lib.join("column_top_support", [clamp, stay], asm=co)

    # shroud ---------------------------------------------------------------------------------
    sh = Asm("int_column_shroud", "Column shroud", G, parent=co, out=(0, 0, 0.3),
             info={"Construction": "upper and lower halves, screwed together"})
    stations = ((0.262, 0.045, 0.026, 0.046), (0.330, 0.050, 0.032, 0.050),
                (0.380, 0.053, 0.040, 0.054), (COL_LEN - 0.066, 0.053, 0.040, 0.054))
    e = Vector(M_COL.col[1][:3])
    ha = None
    for nm, label, sign, idx, out in (("upper", "Column shroud, upper half", 1, 2, e),
                                      ("lower", "Column shroud, lower half", -1, 3, -e)):
        ha = Asm(f"int_column_shroud_{nm}", label, G, parent=sh, out=tuple(out))
        secs = [[(x, y, st[0]) for x, y in _half_sec(st[1], st[idx], 0.003, sign)]
                for st in stations]
        _T(lib.loft(f"shroud_{nm}", secs, mat="plastic_black", smooth=50, bevel=0.0012,
                    bevel_seg=2, asm=ha), M_COL)
    _T(_heads("shroud_screws", [(sx * 0.030, -0.049, s) for sx in (-1, 1) for s in (0.34, 0.41)],
              axis=(0, -1, 0), r=0.004, h=0.002, mat="steel_dark", asm=ha), M_COL)

    # stalks ---------------------------------------------------------------------------------
    st = Asm("int_column_stalks", "Column stalk switches", G, parent=co, out=(0, 0, 0.3),
             info={"Left Stalk": "direction indicators, headlamps, horn",
                   "Right Stalk": "wiper and washer"})
    s_st = COL_LEN - 0.100
    for sx, nm in ((-1, "L"), (1, "R")):
        pts = [(sx * 0.035, 0.006, s_st), (sx * 0.095, 0.010, s_st + 0.008),
               (sx * 0.168, 0.012, s_st + 0.016)]
        arm = _sweep(f"stalk_{nm}_arm", pts, lambda u: 0.013 + 0.004 * u,
                     lambda u: 0.009 + 0.002 * u, wdir=(0, 0, 1), ell=12, mat="plastic_black")
        tip = _pad(f"stalk_{nm}_tip", 0.040, 0.022, 0.016, 0.0075, mat="plastic_black", k=3,
                   n=(2, 1, 1), offset=(sx * 0.165, 0.004, s_st + 0.008))
        _T(lib.join(f"stalk_{nm}", [arm, tip], asm=st), M_COL)

    # ignition lock ---------------------------------------------------------------------------
    ig = Asm("int_ignition_lock", "Ignition/steering lock", G, parent=co, out=(0, -0.7, 0.3),
             info={"Functions": "ignition, starter, steering shaft lock"})
    p0 = Vector((-0.030, -0.018, COL_LEN - 0.135))
    p1 = Vector((-0.078, -0.040, COL_LEN - 0.122))
    dd = (p1 - p0).normalized()
    _T(lib.cyl("ignition_barrel", p0, p1, 0.0155, seg=24, edge=0.002, mat="plastic_black",
               asm=ig), M_COL)
    _T(lib.ring("ignition_face", p1, p1 + dd * 0.003, 0.0125, 0.0035, seg=24, mat="chrome",
                asm=ig), M_COL)
    key_b = _sweep("ignition_key_blade", [p1, p1 + dd * 0.022], 0.007, 0.002, wdir=(0, 1, 0),
                   mat="steel")
    key_h = _sweep("ignition_key_head", [p1 + dd * 0.020, p1 + dd * 0.046], 0.024, 0.005,
                   wdir=(0, 1, 0), mat="plastic_black", bevel=0.002)
    _T(lib.join("ignition_key", [key_b, key_h], asm=ig), M_COL)

    # steering wheel -------------------------------------------------------------------------
    wh = Asm("int_steering_wheel", "Steering wheel", G, out=tuple(COL_A), info={
        "Type": "four-spoke, with padded centre pad",
        "Fixing": "splined to the shaft, single nut",
    })
    Rr, rr = 0.196, 0.0140
    prof = [(Rr + rr * math.cos(2 * math.pi * k / 16), 1.1 * rr * math.sin(2 * math.pi * k / 16))
            for k in range(16)]
    _T(lib.lathe("wheel_rim", prof, axis=(0, 0, 1), seg=96, closed=True, mat="plastic_black",
                 smooth=60, asm=wh), M_WHEEL)
    obs = [lib.lathe("wheel_boss", [(0.0, -0.074), (0.034, -0.074), (0.040, -0.066), (0.050, -0.040),
                                    (0.046, -0.030), (0.0, -0.030)], axis=(0, 0, 1), seg=32,
                     mat="plastic_black")]
    for k, ang in enumerate((10, 170, -40, 220)):
        ca, sa = math.cos(math.radians(ang)), math.sin(math.radians(ang))
        pts = [(ca * 0.030, sa * 0.030, -0.046), (ca * 0.085, sa * 0.085, -0.036),
               (ca * 0.150, sa * 0.150, -0.014), (ca * 0.192, sa * 0.192, -0.002)]
        obs.append(_sweep(f"wheel_spoke_{k}", pts, lambda u: 0.040 - 0.012 * u,
                          lambda u: 0.018 - 0.004 * u, wdir=(-sa, ca, 0), fillet=0.05, ell=14,
                          mat="plastic_black", smooth=60))
    _T(lib.join("wheel_spider", obs, asm=wh), M_WHEEL)
    pad = Asm("int_steering_wheel_pad", "Steering wheel centre pad", G, parent=wh, out=tuple(COL_A))
    _pad("wheel_pad", 0.150, 0.108, 0.042, 0.020, M=M_WHEEL, mat="vinyl_black", crown=0.004, k=5,
         n=(5, 4, 1), offset=(0, -0.010, -0.058),
         deform=lambda p: Vector((p.x * (1 + 2.2 * (p.y + 0.010)), p.y, p.z)), asm=pad)
    bd = lib.cyl("wheel_badge", (0, 0, 0), (0, 0, 0.0022), 0.020, seg=40, edge=0.0006, mat=PB)
    bd.data.transform(Matrix.Translation((0, -0.008, -0.0125)) @ Matrix.Diagonal((1.35, 0.72, 1, 1)))
    br = lib.ring("wheel_badge_rim", (0, 0, 0), (0, 0, 0.0026), 0.0212, 0.0196, seg=40, mat="chrome")
    br.data.transform(Matrix.Translation((0, -0.008, -0.0127)) @ Matrix.Diagonal((1.35, 0.72, 1, 1)))
    _T(lib.join("wheel_badge_oval", [bd, br], asm=pad), M_WHEEL)
    _T(_heads("wheel_nut", [(0, 0, -0.030)], r=0.013, h=0.010, hexa=True, asm=wh), M_WHEEL)


# ----------------------------------------------------------------------------------------
# seat belts
# ----------------------------------------------------------------------------------------
def _buckle(key, M, asm):
    body = lib.box(key + "_case", -0.023, 0.023, -0.011, 0.011, 0.0, 0.058, mat="plastic_black",
                   bevel=0.004)
    btn = lib.box(key + "_button", -0.016, 0.016, -0.0075, 0.0075, 0.050, 0.0605,
                  mat="button_red", bevel=0.0015)
    return _T(lib.join(key, [body, btn], asm=asm), M)


def _belts_front():
    for sy, sn, nm in ((-1, "L", "Driver's"), (1, "R", "Front passenger")):
        a = Asm(f"int_belt_F{sn}", f"{nm} seat belt", G, out=(0.4, sy * 0.9, 0.2), info={
            "Type": "three-point, inertia reel",
            "Buckle": "on a stalk beside the seat base",
        })
        k = f"belt_F{sn}"
        yr = sy * 0.795
        # reel on the tub floor behind the seat box
        reel = Asm(f"int_belt_F{sn}_reel", "Inertia reel", G, parent=a, out=(1, 0, 0))
        case = lib.box(k + "_reel_case", 1.578, 1.636, yr - 0.030, yr + 0.030, 0.7215, 0.800,
                       mat="plastic_black", bevel=0.006)
        drum = lib.cyl(k + "_reel_drum", (1.607, yr - 0.036, 0.762), (1.607, yr + 0.036, 0.762),
                       0.029, seg=28, edge=0.003, mat="plastic_black")
        lib.join(k + "_reel", [case, drum], asm=reel)
        _heads(k + "_reel_bolt", [(1.607, yr - sy * 0.036, 0.735)], axis=(0, -sy, 0), r=0.008, h=0.006,
               hexa=True, asm=reel)
        # webbing: reel -> D-loop on the B-post -> lower anchor on the seat box
        yl = sy * 0.736
        loop_c = Vector((1.600, yl, 1.585))
        run_a = _sweep(k + "_web_a", [(1.607, yr, 0.800), (1.604, sy * 0.762, 1.20),
                                      (1.602, yl + sy * 0.004, 1.578)], 0.047, 0.0014,
                       wdir=(1, 0, 0), mat="webbing")
        run_b = _sweep(k + "_web_b", [(1.597, yl - sy * 0.004, 1.578), (1.562, sy * 0.728, 1.30),
                                      (1.503, sy * 0.738, 0.985), (1.494, sy * 0.740, 0.958)],
                       0.047, 0.0014, wdir=(1, 0, 0), fillet=0.03, mat="webbing")
        lib.join(k + "_webbing", [run_a, run_b], asm=a)
        ring = lib.prism(k + "_dloop_ring", lib.rect2d(-0.034, 0.034, -0.016, 0.022, 0.012), "XZ",
                         -0.002, 0.002, holes=[lib.rect2d(-0.026, 0.026, -0.010, 0.000, 0.004)],
                         mat="chrome", bevel=0.001)
        ring.data.transform(Matrix.Translation(loop_c))
        cap = lib.cyl(k + "_dloop_cap", (loop_c.x, yl - sy * 0.003, loop_c.z + 0.013),
                      (loop_c.x, yl - sy * 0.014, loop_c.z + 0.013), 0.011, seg=20, edge=0.003,
                      mat="plastic_black")
        lib.join(k + "_dloop", [ring, cap], asm=a)
        # tongue on the diagonal run
        tg = _sweep(k + "_tongue_plate", [(1.557, sy * 0.722, 1.292), (1.550, sy * 0.722, 1.245)],
                    0.028, 0.003, wdir=(1, 0, 0), mat="steel", bevel=0.0008)
        ts = _sweep(k + "_tongue_sleeve", [(1.566, sy * 0.7275, 1.330), (1.558, sy * 0.7275, 1.288)],
                    0.058, 0.008, wdir=(1, 0, 0), mat="plastic_black", bevel=0.002)
        lib.join(k + "_tongue", [tg, ts], asm=a)
        an = lib.box(k + "_anchor_plate", 1.478, 1.512, sy * 0.722, sy * 0.758, SB_Z1, SB_Z1 + 0.004,
                     mat="zinc", bevel=0.001)
        ab = _heads(k + "_anchor_bolt", [(1.497, sy * 0.746, SB_Z1 + 0.004)], r=0.009, h=0.007,
                    hexa=True)
        lib.join(k + "_anchor", [an, ab], asm=a)
        # buckle on a stalk, inboard of the seat
        bk = Asm(f"int_belt_F{sn}_buckle", "Belt buckle", G, parent=a, out=(0, -sy * 0.5, 1))
        yb = sy * 0.147
        lib.tube(k + "_buckle_stalk", [(1.492, yb, SB_Z1 + 0.003), (1.470, yb, 1.000),
                                       (1.452, yb, 1.045)], 0.0075, seg=12, fillet=0.03,
                 mat="plastic_black", asm=bk)
        _heads(k + "_buckle_bolt", [(1.492, yb, SB_Z1)], r=0.009, h=0.007, hexa=True, asm=bk)
        d = Vector((-0.37, 0, 0.93)).normalized()
        _buckle(k + "_buckle", _frame(Vector((1.454, yb, 1.040)), (1, 0, 0), d), bk)


# ----------------------------------------------------------------------------------------
# load area: inward-facing benches and lap belts
# ----------------------------------------------------------------------------------------
def _rear():
    x0, x1 = 1.955, 2.795
    xc = (x0 + x1) / 2
    for sy, sn, nm in ((-1, "L", "left"), (1, "R", "right")):
        b = Asm(f"int_bench_{sn}", f"Inward-facing rear bench seat, {nm}", G, out=(0, -sy * 0.7, 0.7), info={
            "Location": "on the wheel box, facing the centre of the body",
            "Seats": "2",
        })
        k = f"bench_{sn}"
        fr = Asm(f"int_bench_{sn}_frame", "Bench seat frame", G, parent=b, out=(0, 0, -1))
        board = lib.box(k + "_board", x0, x1, sy * 0.525, sy * 0.778, 1.004, 1.012,
                        mat="paint_chassis", bevel=0.002)
        obs = [board]
        for i, xx in enumerate((x0 + 0.10, x1 - 0.10)):
            obs.append(lib.tube(f"{k}_upright_{i}", [(xx, sy * 0.770, 1.008), (xx, sy * 0.782, 1.060),
                                                     (xx, sy * 0.782, 1.185)], 0.007, seg=10,
                                mat="paint_chassis"))
        obs.append(lib.box(k + "_backboard", x0 + 0.01, x1 - 0.01, sy * 0.781, sy * 0.787, 1.078,
                           1.192, mat="paint_chassis", bevel=0.002))
        lib.join(k + "_frame", obs, asm=fr)
        for i, xx in enumerate((x0 + 0.16, x1 - 0.16)):
            lib.box(f"{k}_anchorage_{i}", xx - 0.022, xx + 0.022, sy * 0.503, sy * 0.772, 1.0002,
                    1.004, mat="zinc", asm=fr, bevel=0.001)
        _heads(k + "_anchor_bolts", [(xx, sy * 0.513, 1.004) for xx in (x0 + 0.16, x1 - 0.16)],
               r=0.006, h=0.004, hexa=True, asm=fr)
        cu = Asm(f"int_bench_{sn}_cushion", "Bench seat cushion", G, parent=b, out=(0, 0, 1),
                 info={"Trim": "vinyl"})
        _pad(k + "_cushion", x1 - x0, 0.258, 0.060, 0.022, M=Matrix.Translation((xc, sy * 0.651, 1.012)),
             mat="vinyl_black", crown=0.004, k=4, n=(10, 4, 1), asm=cu)
        lib.tube(k + "_cushion_piping", [Vector((xc, sy * 0.651, 1.012)) + p
                                         for p in _loop_pts((x1 - x0) / 2 + 0.0005, 0.1295, 0.022, 0.040)],
                 0.003, seg=8, cap=False, mat="plastic_grey", asm=cu)
        bk = Asm(f"int_bench_{sn}_back", "Bench seat backrest", G, parent=b, out=(0, -sy, 0.4),
                 info={"Trim": "vinyl"})
        Mb = _frame((xc, sy * 0.781, 1.135), (1, 0, 0), (0, -sy, 0))
        _pad(k + "_back_pad", x1 - x0 - 0.01, 0.125, 0.036, 0.016, M=Mb, mat="vinyl_black",
             crown=0.004, k=4, n=(10, 3, 1), asm=bk)
        # two lap belts per bench
        for i, xs in enumerate((x0 + 0.215, x1 - 0.215)):
            la = Asm(f"int_belt_R{sn}{i + 1}", f"Rear lap belt, {nm} bench, seat {i + 1}",
                     G, out=(0, -sy * 0.5, 1), info={"Type": "lap, two-point"})
            kk = f"belt_R{sn}{i + 1}"
            zb = 1.0775
            ya, ym = sy * 0.741, sy * 0.615
            webs = []
            for j, sx in enumerate((-1, 1)):
                webs.append(_sweep(f"{kk}_web_{j}", [(xs + sx * 0.185, ya, zb + 0.004),
                                                     (xs + sx * 0.170, sy * 0.705, zb),
                                                     (xs + sx * 0.040, ym, zb)],
                                   0.046, 0.0014, ndir=(0, 0, 1), fillet=0.02, mat="webbing"))
            lib.join(kk + "_webbing", webs, asm=la)
            Mk = _frame(Vector((xs + 0.045, ym, zb + 0.0005)), (0, 1, 0),
                        Vector((-1, 0, 0.0)))
            _buckle(kk + "_buckle", Mk @ Matrix.Translation((0, 0.011, 0)), la)
            lib.box(kk + "_tongue", xs - 0.050, xs - 0.008, ym - 0.013, ym + 0.013, zb + 0.0005,
                    zb + 0.0035, mat="steel", asm=la, bevel=0.001)
            pl = [lib.box(f"{kk}_anchor_{j}", xs + sx * 0.185 - 0.016, xs + sx * 0.185 + 0.016,
                          ya - 0.004 if sy > 0 else ya - 0.012, ya + 0.012 if sy > 0 else ya + 0.004,
                          zb + 0.001, zb + 0.005, mat="zinc", bevel=0.001)
                  for j, sx in enumerate((-1, 1))]
            pl.append(_heads(kk + "_anchor_bolts", [(xs + sx * 0.185, ya + sy * 0.004, zb + 0.005)
                                                    for sx in (-1, 1)], r=0.007, h=0.005, hexa=True))
            lib.join(kk + "_anchors", pl, asm=la)


# ----------------------------------------------------------------------------------------
def build():
    _floor()
    _tunnel()
    _seat_base()
    _handbrake()
    _pedals()
    _seats()
    _facia()
    _instrument_panel()
    _steering()
    _belts_front()
    _rear()
    _mats()
