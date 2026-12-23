"""Cab and load-area interior of the Defender 90 station wagon (LHD, 300Tdi, 1998).

The facia, the instruments, the trim and the seats follow photographs of an unmodified 1998 left-hand-drive car;
the factory parts catalogue (IPC) shows right-hand drive and military trim, it gives the parts and the fixings:
449 tunnel, 450 floor plates, 451/453 seat base, 560-566 facia, 367 fuses, 408 instruments, 245-247 steering
wheel / column, 257-260 pedals, 274 handbrake, 572 floor trim, 575-577 seats, 581-587 belts.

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

for _n, _p in dict(
        webbing=dict(color=(0.030, 0.030, 0.034), roughness=0.85, sheen=0.4, bump=(0.30, 1600)),
        needle_white=dict(color=(0.85, 0.83, 0.70), roughness=0.40),
        button_red=dict(color=(0.60, 0.02, 0.02), roughness=0.35),
        rocker_black=dict(color=(0.030, 0.030, 0.033), roughness=0.36),
        decal_red=dict(color=(0.62, 0.03, 0.02), roughness=0.5),
        decal_blue=dict(color=(0.06, 0.24, 0.62), roughness=0.5),
        decal_yellow=dict(color=(0.80, 0.42, 0.03), roughness=0.5),
        decal_orange=dict(color=(0.85, 0.20, 0.02), roughness=0.5),
        decal_cream=dict(color=(0.75, 0.66, 0.40), roughness=0.5),
        clock_face=dict(color=(0.46, 0.41, 0.42), roughness=0.45),
        vinyl_grey=dict(color=(0.050, 0.058, 0.066), roughness=0.46, bump=(0.10, 700)),
        facia_grey=dict(color=(0.090, 0.091, 0.094), roughness=0.55, bump=(0.10, 500)),
        facia_black=dict(color=(0.017, 0.017, 0.018), roughness=0.50, bump=(0.18, 420)),
        rubber_grey=dict(color=(0.125, 0.128, 0.13), roughness=0.80, bump=(0.08, 300)),
        fuse_red=dict(color=(0.65, 0.02, 0.02), roughness=0.25),
        fuse_blue=dict(color=(0.03, 0.22, 0.65), roughness=0.25),
        fuse_yellow=dict(color=(0.85, 0.62, 0.03), roughness=0.25),
        fuse_green=dict(color=(0.03, 0.42, 0.10), roughness=0.25),
        fuse_tan=dict(color=(0.48, 0.30, 0.13), roughness=0.25)).items():
    mats.PALETTE.setdefault(_n, _p)

# ----------------------------------------------------------------------------------------
# hard points
# ----------------------------------------------------------------------------------------
TH = 0.0025                                   # sheet-metal thickness
SHEET = dict(bevel=0.0008, bevel_seg=1)

SB_X0, SB_X1 = 1.000, 1.520                   # seat box
SB_Y = 0.770                                  # half width (door casing is at 0.776)
SB_Z0, SB_Z1 = S.Z_FLOOR, 0.950
NOTCH_Y0, NOTCH_Y1, NOTCH_X1 = -0.085, 0.138, 1.190   # recess for the two gear levers
ARCH_Y, ARCH_Z = 0.262, 0.908                 # tunnel arch in the seat-box front
Y_SEAT = 0.420

TUN_W, TUN_WT, TUN_ZT, TUN_RS = 0.250, 0.185, 0.900, 0.075
TUN_X0, TUN_X1 = 0.622, 1.210

COL_B = Vector(S.P_STEER_COLUMN_BULKHEAD)
WHEEL_C = Vector(S.P_STEERING_WHEEL)
COL_A = (WHEEL_C - COL_B).normalized()        # column axis, pointing at the driver
COL_LEN = (WHEEL_C - COL_B).length

# instrument panel: u to the driver's right, v up the panel, w out of it (toward the driver)
IP_C = Vector((0.828, -0.460, 1.302))
IP_N = Vector((0.988, 0.0, 0.155)).normalized()
IP_U0, IP_U1, IP_V0, IP_V1 = -0.205, 0.165, -0.0725, 0.0675      # the flat face between the cheeks
BIN_Y0, BIN_Y1 = -0.692, -0.249               # binnacle, outer faces
X_BH = 0.646                                  # cab-side face of the bulkhead steel
Y_END = 0.755                                 # outer ends of the facia (door casings start at 0.764)
Y_POST = 0.672                                # inner faces of its two moulded end pieces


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
         k=4, n=(5, 5, 1), offset=(0, 0, 0), deform=None, xt=(), yt=(), asm=None):
    """Soft rounded pad (rounded box L x W x T, bottom at z=0, centred in x/y).

    crown bulges the top; offset + deform(Vector) are applied in pad coordinates, then M.
    side_mat is given to faces whose centre is below side_z. xt, yt: extra mesh lines (for seams).
    """
    hx, hy, hz = L / 2, W / 2, T / 2
    r = min(r, hx * 0.97, hy * 0.97, hz * 0.97)
    tx, ty, tz = _ticks(hx, r, k, n[0]), _ticks(hy, r, k, n[1]), _ticks(hz, r, k, n[2])
    tx = sorted(tx + [v for v in xt if min(abs(v - q) for q in tx) > 5e-4])
    ty = sorted(ty + [v for v in yt if min(abs(v - q) for q in ty) > 5e-4])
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
    m = nconv * 7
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



# --- printed symbols: real thin geometry, never textures ------------------------------------------
def _ink(name, lines=(), polys=(), w=0.0008, z0=0.0, z1=0.00025, mat="decal_white", M=None, asm=None):
    """Strokes (polylines of width w) and filled outlines in the local XY plane."""
    bm = bmesh.new()

    def slab(pts):
        lo = [bm.verts.new((x, y, z0)) for x, y in pts]
        hi = [bm.verts.new((x, y, z1)) for x, y in pts]
        n = len(pts)
        bm.faces.new(hi)
        bm.faces.new(lo[::-1])
        for i in range(n):
            bm.faces.new((lo[i], lo[(i + 1) % n], hi[(i + 1) % n], hi[i]))

    for ln in lines:
        P = [Vector(p) for p in ln]
        for i in range(len(P) - 1):
            a, b = P[i], P[i + 1]
            if (b - a).length < 1e-6:
                continue
            t = (b - a).normalized()
            n = Vector((-t.y, t.x)) * w / 2
            a, b = a - t * w * 0.35, b + t * w * 0.35
            slab([tuple(a - n), tuple(b - n), tuple(b + n), tuple(a + n)])
    for pl in polys:
        slab(pl)
    ob = lib.obj_from_bm(name, bm, mat=mat, smooth=None, asm=asm)
    if M is not None:
        _T(ob, M)
    return ob


def _circ(cx, cy, r, a0=0.0, a1=360.0, n=20):
    return lib.arc2d(cx, cy, r, a0, a1, n)


def _wave(x0, x1, y, amp, n=12, turns=1.0, vert=False):
    p = [(x0 + (x1 - x0) * i / n, y + amp * math.sin(2 * math.pi * turns * i / n)) for i in range(n + 1)]
    return [(b, a) for a, b in p] if vert else p


def _symbol(kind):
    """(strokes, filled outlines) in a box of -1..1."""
    D = [(0.05, -0.55), (0.05, 0.55)] + _circ(0.05, 0.0, 0.55, 90, -90, 10)[1:]       # lamp seen from the side
    if kind == "trailer":
        return [[(-0.45, -0.25), (-0.45, 0.45), (0.95, 0.45), (0.95, -0.25), (0.42, -0.25)], [(-0.02, -0.25), (-1, -0.25)],
                _circ(0.2, -0.32, 0.22)], []
    if kind in ("left", "right"):
        s = -1 if kind == "left" else 1
        return [], [[(s * 0.95, 0), (s * 0.1, 0.62), (s * 0.1, 0.25), (-s * 0.8, 0.25), (-s * 0.8, -0.25),
                     (s * 0.1, -0.25), (s * 0.1, -0.62)][::s]]
    if kind == "main":
        return [[(x + 0.25, y) for x, y in D]] + [[(-0.9, y), (0.05, y)] for y in (-0.48, -0.16, 0.16, 0.48)], []
    if kind == "coil":
        pts = []
        for i in range(61):
            t = i / 60
            a = 2 * math.pi * 3 * t - math.pi / 2
            pts.append((-0.62 + 1.24 * t - 0.26 * math.cos(a) * (1 if 0.02 < t < 0.98 else 0.3), 0.05 + 0.42 * math.sin(a)))
        return [[(-1, -0.38)] + pts + [(1, -0.38)]], []
    if kind == "battery":
        return [[(-0.9, 0.4), (-0.9, -0.6), (0.9, -0.6), (0.9, 0.4), (-0.9, 0.4)], [(-0.62, 0.55), (-0.3, 0.55)],
                [(0.3, 0.55), (0.62, 0.55)], [(-0.65, -0.1), (-0.25, -0.1)], [(0.25, -0.1), (0.65, -0.1)],
                [(0.45, 0.1), (0.45, -0.3)]], []
    if kind == "hazard":
        t = lambda k: [(-0.95 * k, -0.62 * k), (0, 0.98 * k), (0.95 * k, -0.62 * k), (-0.95 * k, -0.62 * k)]
        return [t(1.0), t(0.5)], []
    if kind == "rearheat":
        return [[(-0.95, -0.4), (-0.95, 0.65), (0.95, 0.65), (0.95, -0.4), (0.62, -0.4)], [(-0.62, -0.4), (-0.95, -0.4)]] + \
            [_wave(-0.75, 0.45, x, 0.13, 10, 1.0, True) for x in (-0.38, 0.0, 0.38)] + \
            [[(x - 0.14, 0.28), (x, 0.47), (x + 0.14, 0.28)] for x in (-0.38, 0.0, 0.38)], []
    if kind == "rearfog":
        d = [(-x - 0.15, y) for x, y in D]
        return [d] + [[(0.05, y), (0.95, y)] for y in (-0.4, 0.0, 0.4)] + [_wave(-0.7, 0.7, 0.5, 0.10, 10, 1.0, True)], []
    if kind == "side":
        k = 0.62
        a = [(-0.18 - x * k, y * k) for x, y in D]
        b = [(0.18 + x * k, y * k) for x, y in D]
        r = [[(s * 0.62, y), (s * 1.0, y + y * 0.5)] for s in (-1, 1) for y in (-0.28, 0.0, 0.28)]
        return [a, b] + r, []
    if kind in ("brake", "park"):
        arcs = [_circ(0, 0, 0.88, -50, 50, 8), _circ(0, 0, 0.88, 130, 230, 8), _circ(0, 0, 0.60)]
        if kind == "brake":
            return arcs + [[(0, 0.36), (0, -0.12)], [(0, -0.28), (0, -0.36)]], []
        return arcs + [[(-0.15, -0.36), (-0.15, 0.36), (0.08, 0.36), (0.2, 0.26), (0.2, 0.08), (0.08, -0.02), (-0.15, -0.02)]], []
    if kind == "oil":
        return [[(-0.55, 0.2), (0.35, 0.2), (0.85, 0.42), (0.38, -0.42), (-0.55, -0.42), (-0.55, 0.2), (-0.95, 0.38)],
                [(-0.2, 0.2), (-0.2, 0.42)], [(-0.4, 0.42), (0.0, 0.42)]], [_circ(0.95, 0.12, 0.09, 0, 324, 9)]
    if kind == "difflock":
        r = [[(s * 0.85, -0.6), (s * 0.85, 0.6)] for s in (-1, 1)]
        return r + [[(-0.85, 0.0), (-0.3, 0.0)], [(0.3, 0.0), (0.85, 0.0)], _circ(0, 0, 0.3), [(-0.2, -0.2), (0.2, 0.2)],
                    [(-0.2, 0.2), (0.2, -0.2)]], []
    if kind == "temp":
        return [[(0, -0.1), (0, 0.85)], [(0, 0.75), (0.28, 0.75)], [(0, 0.48), (0.28, 0.48)], _wave(-0.8, 0.8, -0.45, 0.10, 14, 2),
                _wave(-0.8, 0.8, -0.80, 0.10, 14, 2)], [_circ(0, -0.18, 0.17, 0, 324, 9)]
    if kind == "pump":
        return [[(-0.6, -0.8), (-0.6, 0.8), (0.25, 0.8), (0.25, -0.8)], [(-0.8, -0.8), (0.45, -0.8)],
                [(-0.4, 0.55), (0.05, 0.55), (0.05, 0.15), (-0.4, 0.15), (-0.4, 0.55)],
                [(0.25, -0.1), (0.5, -0.1), (0.5, -0.5), (0.75, -0.5), (0.75, 0.35), (0.45, 0.62)]], []
    if kind == "fan":
        r = []
        for k in range(4):
            a = math.radians(90 * k + 20)
            r.append([(0, 0)] + [(0.95 * math.cos(a + d) * m, 0.95 * math.sin(a + d) * m)
                                 for d, m in ((-0.15, 0.6), (0.05, 1.0), (0.55, 1.0), (0.6, 0.55))])
        return [], r
    if kind == "washwipe":
        return [[(-0.8, 0.5), (-0.55, -0.55), (0.55, -0.55), (0.8, 0.5)], _circ(0, -0.9, 1.6, 60, 120, 10), [(0.0, -0.55), (-0.35, 0.35)],
                [(0, 0.75), (0, 1.0)], [(0.25, 0.75), (0.4, 0.95)], [(-0.25, 0.75), (-0.4, 0.95)]], []
    if kind == "arrows":
        a, _ = [], 0
        for s in (-1, 1):
            a += [[(s * 0.95, 0), (s * 0.5, 0.4), (s * 0.5, 0.17), (s * 0.12, 0.17), (s * 0.12, -0.17), (s * 0.5, -0.17),
                   (s * 0.5, -0.4), (s * 0.95, 0)]]
        return a, []
    if kind == "horn":
        return [[(-0.8, 0.12), (-0.2, 0.12), (0.6, 0.55), (0.6, -0.55), (-0.2, -0.12), (-0.8, -0.12), (-0.8, 0.12)]], []
    raise KeyError(kind)


def _symbols(name, items, w, z0, z1, mat="decal_white", M=None, asm=None):
    """items = [(kind, cx, cy, half size)] printed as one object."""
    L, P = [], []
    for kind, cx, cy, s in items:
        ls, ps = _symbol(kind)
        L += [[(cx + x * s, cy + y * s) for x, y in l] for l in ls]
        P += [[(cx + x * s, cy + y * s) for x, y in p] for p in ps]
    return _ink(name, L, P, w, z0, z1, mat, M, asm)


def _cross_heads(name, pts, r=0.0042, h=0.0022, mat="steel_dark", M=None, asm=None):
    """Cross-recessed pan heads on the local XY plane."""
    obs = []
    for i, (x, y, z) in enumerate(pts):
        hd = lib.lathe(f"{name}_{i}", [(0, 0), (r, 0), (r, h * 0.45), (r * 0.72, h * 0.92), (0, h)], origin=(x, y, z),
                       axis=(0, 0, 1), seg=18, mat=mat)
        a = 0.5 + i
        cr = _ink(f"{name}_x{i}", [[(x - r * 0.55 * math.cos(a), y - r * 0.55 * math.sin(a)),
                                    (x + r * 0.55 * math.cos(a), y + r * 0.55 * math.sin(a))],
                                   [(x + r * 0.55 * math.sin(a), y - r * 0.55 * math.cos(a)),
                                    (x - r * 0.55 * math.sin(a), y + r * 0.55 * math.cos(a))]], w=r * 0.24,
                  z0=z + h * 0.6, z1=z + h * 1.01, mat="dial_face")
        obs += [hd, cr]
    ob = lib.join(name, obs, asm=asm)
    if M is not None:
        _T(ob, M)
    return ob


def _smooth01(t):
    t = max(0.0, min(1.0, t))
    return t * t * (3 - 2 * t)


# ----------------------------------------------------------------------------------------
# floor plates and carpets
# ----------------------------------------------------------------------------------------
def _floor():
    for sy, sn, nm in ((-1, "L", "left"), (1, "R", "right")):
        a = Asm(f"int_floor_{sn}", f"Front floor plate, {nm}", G, out=(0, sy * 0.6, 0.8), info={
            "Material": "aluminium sheet",
            "Fixing": "screws around the edge, removable",
        })
        pts = lib.fillet2d([(0.462, sy * 0.285), (0.462, sy * 0.774), (0.998, sy * 0.774),
                            (0.998, sy * 0.285)], 0.012)
        lib.prism(f"floor_plate_{sn}", pts, "XY", 0.6865, 0.690, mat=PB, asm=a, **SHEET)
        scr = [(0.482, sy * y, 0.690) for y in (0.32, 0.47, 0.62, 0.750)]
        scr += [(x, sy * 0.764, 0.690) for x in (0.56, 0.70, 0.84, 0.955)]
        _heads(f"floor_screws_{sn}", scr, r=0.0065, h=0.003, asm=a)


def _mats():
    # footwell carpets: over the floor plate and up the toe board, with a bound edge
    for sy, sn, nm in ((-1, "L", "left"), (1, "R", "right")):
        a = Asm(f"int_mat_F{sn}", f"Front footwell carpet, {nm}", G, out=(0, sy * 0.8, 0.6),
                info={"Covers": "floor plate and toe board"})
        z0, t = 0.6935, 0.0055
        pts = lib.fillet3d([(0.988, 0, z0), (0.481, 0, z0), (0.434, 0, 0.766), (0.434, 0, 0.912)], 0.018, 5)
        cl = [(p.x, p.z) for p in pts]
        ys = (sy * 0.306, sy * 0.768)
        up = [(x + (0 if i == 0 else 0), z) for i, (x, z) in enumerate(cl)]
        nr = []
        for i, p in enumerate(up):
            q0, q1 = Vector(up[max(i - 1, 0)]), Vector(up[min(i + 1, len(up) - 1)])
            d = (q1 - q0).normalized()
            nr.append((p[0] + d.y * t, p[1] - d.x * t))
        sec = up + nr[::-1]
        body = lib.prism(f"mat_F{sn}_body", sec, "XZ", min(ys), max(ys), mat="carpet", bevel=0.0015, bevel_seg=1)
        mid = [((p[0] + q[0]) / 2, (p[1] + q[1]) / 2) for p, q in zip(up, nr)]
        edge = [Vector((x, ys[0], z)) for x, z in mid] + [Vector((x, ys[1], z)) for x, z in reversed(mid)]
        bind = lib.tube(f"mat_F{sn}_binding", edge + [edge[0]], 0.0036, seg=8, mat="webbing")
        lib.join(f"mat_F{sn}", [body, bind], asm=a)

    a = Asm("int_mat_load", "Load space mat", G, out=(1, 0, 0.3), info={"Material": "ribbed rubber"})
    z0 = S.Z_TUB_FLOOR + 0.0032                     # lies on the tub-floor ribs (3 mm high), between the wheel boxes
    base = lib.prism("mat_load_base", lib.rect2d(1.582, 2.962, -0.462, 0.462, 0.012), "XY", z0, z0 + 0.005,
                     mat="rubber_mat", bevel=0.0012, bevel_seg=1)
    ribs = []
    y = -0.44
    while y < 0.441:
        ribs.append((1.600, 2.944, y - 0.0045, y + 0.0045, z0 + 0.0045, z0 + 0.0078))
        y += 0.020
    lib.join("mat_load", [base, _boxes("mat_load_ribs", ribs, mat="rubber_mat")], asm=a)
    wl = Asm("int_mat_wall", "Load space front wall carpet", G, out=(1, 0, 0.5))
    lib.prism("mat_wall", lib.rect2d(-0.463, 0.463, 0.731, 1.134, 0.008), "YZ", 1.5755, 1.5800, mat="carpet", asm=wl,
              bevel=0.0012, bevel_seg=1)


# ----------------------------------------------------------------------------------------
# gearbox tunnel, diaphragm, lever gaiter
# ----------------------------------------------------------------------------------------
def _lever_pt(p0, p1, z):
    """Centre of a lever rod at height z: upright from its pivot, then cranked towards the knob (as built in transmission.py)."""
    path = ((0.850, 0.000, 0.862), (0.850, 0.000, 0.9145), (0.867, -0.006, 0.9335), (0.900, -0.030, 1.120)) \
        if tuple(p0) == tuple(S.P_GEAR_LEVER) else ((1.066, 0.076, 0.775), (1.080, 0.080, 1.020))
    for a, b in zip(path[:-1], path[1:]):
        if z <= b[2]:
            break
    return Vector(a).lerp(Vector(b), (z - a[2]) / (b[2] - a[2]))


GEAR_KNOB = (0.90, -0.03, 1.12)
TRANS_KNOB = (1.08, 0.08, 1.02)
GB = (0.797, 1.134, -0.078, 0.140)            # common base of the two bellows, on the tunnel top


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
    for k, x in enumerate((0.70, 0.785)):
        obs.append(lib.tube(f"tunnel_bead_{k}", [(x, y, z - 0.0035) for y, z in outer[1:-1]],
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

    # carpet over the tunnel, open under the lever base
    cv = Asm("int_tunnel_carpet", "Tunnel carpet", G, parent=tun, out=(0, 0, 1), info={
        "Cut-out": "for the two gear levers"})
    co = _arch(TUN_W + 0.0085, TUN_WT + 0.0085, TUN_ZT + 0.0075, TUN_RS + 0.0085, z0=0.6965)
    ci = _arch(TUN_W + 0.0030, TUN_WT + 0.0030, TUN_ZT + 0.0028, TUN_RS + 0.0030, z0=0.6965)
    car = lib.loft_yz("tunnel_carpet", [(x, co + ci[::-1]) for x in (0.656, 0.80, 0.9965)], mat="carpet",
                      bevel=0.0012, bevel_seg=1)
    gx, gy = (GB[0] + GB[1]) / 2, (GB[2] + GB[3]) / 2          # opening 10 mm inside the gaiter's own outline
    go = [(GB[0], GB[2] + 0.006), (1.30, GB[2] + 0.006), (1.30, GB[3]), (GB[0] + 0.05, GB[3]), (GB[0], GB[3] - 0.045)]
    go = [(x + (0.010 if x < 1.0 else 0.0) + (0.004 if y == GB[3] and x < 1.0 else 0.0), y + (0.010 if y < gy else -0.010)) for x, y in go]
    lib.boolean_cut(car, [lib.prism("cut", go, "XY", 0.86, 0.95, bevel=0.0)])
    cv.add(car)

    # one moulded gaiter for both levers: flat base, tall bellows, low bellows
    a = Asm("int_gaiter_gear", "Gear lever gaiter", G, parent=tun, out=(0, 0, 1), info={
        "Moulding": "one piece for the main and the transfer lever"})
    zb = TUN_ZT + 0.0085
    x0, x1, y0, y1 = GB
    out = lib.fillet2d([(x0, y0 + 0.006), (x1, y0 + 0.030), (x1, y1), (x0 + 0.05, y1), (x0, y1 - 0.045)], 0.026, 6)
    holes = []
    for p0, p1, r in ((S.P_GEAR_LEVER, GEAR_KNOB, 0.046), (S.P_TRANSFER_LEVER, TRANS_KNOB, 0.032)):
        c = _lever_pt(p0, p1, zb)
        holes.append(lib.circle2d(c.x, c.y, r, 32))
    base = lib.prism("gaiter_base", out, "XY", TUN_ZT + 0.0005, zb + 0.004, holes=holes, mat="rubber", bevel=0.003,
                     bevel_seg=3)
    cen = Vector(((x0 + x1) / 2, (y0 + y1) / 2))
    inn = [tuple(cen + (Vector(p) - cen) * 0.93) for p in out]
    rim = lib.prism("gaiter_rim", inn, "XY", zb + 0.003, zb + 0.0062, mat="rubber", bevel=0.0012, bevel_seg=2,
                    holes=[[tuple(cen + (Vector(p) - cen) * 0.88) for p in out]])
    lib.join("gaiter_base_plate", [base, rim], asm=a)
    obs = []
    for tag, p0, p1, zt, zs, r0, r1, rs, ncv, dep in (
            ("gear", S.P_GEAR_LEVER, GEAR_KNOB, 0.990, 1.030, 0.052, 0.029, 0.0115, 6, 0.0075),
            ("transfer", S.P_TRANSFER_LEVER, TRANS_KNOB, 0.934, 0.948, 0.036, 0.020, 0.0100, 2, 0.006)):
        b0, b1, b2 = (_lever_pt(p0, p1, z) for z in (zb + 0.003, zt, zs))
        ax = (b2 - b1).normalized()
        obs.append(_bellows(f"gaiter_{tag}_bellows", b0, b1, r0, r1, ncv, depth=dep, hole=0.0105, seg=32))
        # neck: level rings like the bellows, so that the two meet all round
        h = (b2 - b1).length
        nk = [(-0.002, r1 + 0.001), (0.004, r1 - 0.002), (h - 0.005, rs + 0.003), (h, rs + 0.0005), (h, rs - 0.0022), (h - 0.005, rs - 0.0022), (0.002, r1 - 0.005), (-0.002, r1 - 0.004)]
        rg = [[b1 + ax * d + Vector((r * math.cos(2 * math.pi * q / 32), r * math.sin(2 * math.pi * q / 32), 0)) for q in range(32)] for d, r in nk]
        obs.append(lib.loft(f"gaiter_{tag}_neck", rg + [rg[0]], cap=False, mat="rubber", smooth=60))
    lib.join("int_gaiter_gear_rubber", obs, asm=a)
    _heads("gaiter_screws", [(x, y, zb + 0.0040) for x, y in ((x0 + 0.075, y0 + 0.017), (x1 - 0.012, y0 + 0.042),
                                                              (x1 - 0.012, y1 - 0.013), (x0 + 0.090, y1 - 0.012))],
           r=0.0045, h=0.0022, mat="steel_dark", asm=a)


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
    ca = Asm("int_seat_base_carpet", "Seat base carpet", G, parent=sb, out=(-1, 0, 0.2))
    for sy, pts in ((-1, [(-0.764, 0.6985, 0), (-ARCH_Y - 0.004, 0.6985, 0), (-ARCH_Y - 0.004, 0.888, 0.05),
                          (-0.258, 0.888, 0), (-0.258, 0.944, 0), (-0.764, 0.944, 0)]),
                    (1, [(0.764, 0.6985, 0), (ARCH_Y + 0.004, 0.6985, 0), (ARCH_Y + 0.004, 0.888, 0.05),
                         (0.200, 0.905, 0.01), (0.200, 0.944, 0), (0.764, 0.944, 0)])):
        lib.prism(f"seatbox_carpet_{sy}", lib.fillet2d(pts, 0.0), "YZ", x0 - 0.0085, x0 - 0.0045, mat="carpet", asm=ca,
                  bevel=0.001, bevel_seg=1)
        lib.box(f"seatbox_carpet_end_{sy}", x0 + 0.004, x1 - 0.004, sy * 0.7705, sy * 0.7738, 0.6985, 0.944, mat="carpet",
                asm=ca, bevel=0.0008, bevel_seg=1)
    # top carpets with cut-outs for the seat-runner feet and the belt anchorage
    for sy in (-1, 1):
        h = []
        for yy in (Y_SEAT + 0.200,):
            for xx in (1.030, 1.480):
                h.append(lib.fillet2d([(xx - 0.004, sy * (yy - 0.023)), (xx + 0.026, sy * (yy - 0.023)), (xx + 0.026, sy * (yy + 0.023)), (xx - 0.004, sy * (yy + 0.023))], 0.003, 3))
        o = [(1.001, sy * 0.262), (1.517, sy * 0.262), (1.517, sy * 0.712), (1.464, sy * 0.712), (1.464, sy * 0.768), (1.001, sy * 0.768)]
        c0 = lib.prism("c", lib.fillet2d(o, 0.006, 4), "XY", 0.9549, 0.9572, holes=h, mat="carpet", bevel=0.0006, bevel_seg=1)
        ro = [Vector((x, y, 0.9557)) for x, y in lib.fillet2d(o, 0.006, 4)]
        b0 = lib.tube("b", ro + [ro[0]], 0.0022, seg=8, mat="webbing")
        lib.join(f"seatbox_carpet_top_{sy}", [c0, b0], asm=ca)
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
            lib.box(f"lid_{sn}_catch", x0 - 0.0135, x0 - 0.0087, yc - 0.014, yc + 0.014, 0.895, 0.948,
                    mat="brass", asm=la, bevel=0.002)
            lib.tube(f"lid_{sn}_catch_loop", [(x0 - 0.011, yc - 0.010, 0.935),
                                              (x0 - 0.011, yc - 0.010, 0.958),
                                              (x0 - 0.011, yc + 0.010, 0.958),
                                              (x0 - 0.011, yc + 0.010, 0.935)], 0.002, seg=8,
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
    P = Vector((0.976, y, 0.931))                                # pivot (why.py turns the lever about it)
    ang = math.radians(15)
    d = Vector((-math.cos(ang), 0, math.sin(ang)))
    up = Vector((math.sin(ang), 0, math.cos(ang)))
    # bracket on the seat-box front face
    br = Asm("int_handbrake_bracket", "Handbrake lever bracket", G, parent=hb, out=(0, 0, -1))
    cheek = lib.fillet2d([(1.000, 0.9105), (1.000, 0.949), (0.968, 0.949), (0.956, 0.931), (0.966, 0.9125)], 0.006)
    obs = [lib.box("hb_base", 0.9945, 0.9998, y - 0.030, y + 0.030, 0.9105, 0.949, mat="steel_dark", bevel=0.001)]
    for k, dy in enumerate((-0.0125, 0.0095)):
        obs.append(lib.prism(f"hb_cheek_{k}", cheek, "XZ", y + dy, y + dy + 0.003, mat="steel_dark", bevel=0.0008))
    lib.join("hb_bracket", obs, asm=br)
    lib.cyl("hb_pivot", (P.x, y - 0.017, P.z), (P.x, y + 0.017, P.z), 0.005, seg=16, edge=0.001, mat="zinc", asm=br)
    _heads("hb_bolts", [(0.9945, y + dy, 0.930) for dy in (-0.0225, 0.0225)], axis=(-1, 0, 0), r=0.0062, h=0.0045, hexa=True, asm=br)
    teeth = [(0.994, 0.9125), (0.994, 0.927)]
    for i in range(7):
        a = math.radians(196 + i * 9)
        for r in (0.0205, 0.0175):
            teeth.append((P.x + r * math.cos(a), P.z + r * math.sin(a)))
    lib.prism("hb_ratchet", teeth, "XZ", y - 0.0068, y - 0.0040, mat="steel", asm=br, bevel=0.0)

    # lever: flat root, tapered plastic shank running into the smooth grip
    root = _sweep("hb_lever_root", [P - d * 0.012, P + d * 0.085], 0.020, 0.006, wdir=up, mat="steel_dark", bevel=0.001)
    bar = lib.cyl("hb_lever_bar", P + d * 0.075, P + d * 0.180, 0.0085, seg=20, mat="steel_dark")
    lib.join("hb_lever", [root, bar], asm=hb)
    gr = Asm("int_handbrake_grip", "Handbrake lever grip", G, parent=hb, out=tuple(d))
    lib.lathe("hb_grip", [(0.0086, 0.0), (0.0140, 0.0), (0.0150, 0.0015), (0.0150, 0.004), (0.0142, 0.006), (0.0148, 0.030), (0.0158, 0.060), (0.0166, 0.090), (0.0166, 0.125),
                          (0.0150, 0.137), (0.0110, 0.143), (0.0066, 0.1445), (0.0066, 0.120), (0.0086, 0.120)], origin=P + d * 0.128, axis=d, seg=36, closed=True,
              mat="plastic_black", smooth=50, asm=gr)
    lib.cyl("hb_button", P + d * 0.250, P + d * 0.279, 0.0060, seg=20, edge=0.0015, mat="plastic_black", asm=gr)
    # boot: folded box shape that narrows onto the lever
    ga = Asm("int_handbrake_gaiter", "Handbrake lever gaiter", G, parent=hb, out=tuple(d))
    secs = []

    def rsec(s, hy, hz, dz=0.0):
        c = P + d * s + Vector((0, 0, dz))
        r = min(hy, hz) * 0.55
        pts = lib.fillet2d([(-hy, -hz), (hy, -hz), (hy, hz), (-hy, hz)], r, 5)
        # tilt the rings from the upright seat-box face to square with the lever
        t = _smooth01(s / 0.10)
        zz = (Vector((0, 0, 1)) * (1 - t) + up * t).normalized()
        return [c + Vector((0, a, 0)) + zz * b for a, b in pts]
    prf = [(-0.0165, 0.036, 0.0185, 0.0025), (0.004, 0.036, 0.0190, 0.003), (0.020, 0.034, 0.0200, 0.003), (0.030, 0.026, 0.0160, 0.001), (0.036, 0.0245, 0.0155, 0.001),
           (0.045, 0.030, 0.0195, 0.0015), (0.053, 0.0215, 0.0150, 0), (0.060, 0.0205, 0.0145, 0), (0.069, 0.0255, 0.0185, 0), (0.077, 0.0180, 0.0140, 0), (0.084, 0.0175, 0.0135, 0),
           (0.093, 0.0215, 0.0165, 0), (0.101, 0.0150, 0.0130, 0), (0.108, 0.0142, 0.0126, 0), (0.118, 0.0136, 0.0124, 0)]
    out = [rsec(*q) for q in prf]
    inn = [rsec(s, max(hy - 0.0028, 0.0098), max(hz - 0.0028, 0.0106), dz) for s, hy, hz, dz in prf[::-1]]
    lib.loft("hb_gaiter", out + inn + [out[0]], cap=False, mat="rubber", smooth=60, asm=ga)


# ----------------------------------------------------------------------------------------
# pedals
# ----------------------------------------------------------------------------------------
def _pedal(key, label, parent, y_arm, y_pad, cl, pad_c, pad_n, pad_w, pad_h, w0, w1, info, spring):
    """Hanging pedal. The arm (centre line cl in XZ) ends in the plate under the rubber pad."""
    a = Asm(key, label, G, parent=parent, out=(1, 0, 0), info=info)
    px, pz = cl[0]
    n = Vector((pad_n[0], 0, pad_n[2])).normalized()
    # pivot bracket on the bulkhead
    br = [lib.box(key + "_br_back", X_BH + 0.0002, X_BH + 0.004, y_arm - 0.030, y_arm + 0.030, pz - 0.034, pz + 0.034, mat="steel_dark", bevel=0.001)]
    for dy in (-0.0215, 0.0185):
        br.append(lib.prism(key + "_br_cheek", lib.fillet2d([(X_BH + 0.003, pz - 0.028), (X_BH + 0.003, pz + 0.030), (px + 0.004, pz + 0.014), (px + 0.013, pz), (px + 0.004, pz - 0.013)],
                                                            0.006), "XZ", y_arm + dy, y_arm + dy + 0.003, mat="steel_dark", bevel=0.0008))
    lib.join(key + "_bracket", br, asm=a)
    lib.cyl(key + "_pivot", (px, y_arm - 0.026, pz), (px, y_arm + 0.026, pz), 0.0060, seg=20, edge=0.001, mat="zinc", asm=a)
    _heads(key + "_bracket_bolts", [(X_BH + 0.004, y_arm + sy * 0.0258, pz + sz * 0.027) for sy in (-1, 1) for sz in (-1, 1)], axis=(1, 0, 0), r=0.0042, h=0.0035, hexa=True, asm=a)
    # arm: square bar cranked sideways to the pad
    pc = Vector((pad_c[0], y_pad, pad_c[2]))
    foot = pc - n * 0.0085
    pts = [Vector((px, y_arm, pz))] + [Vector((x, y_arm + (y_pad - y_arm) * _smooth01((pz - z) / (pz - 0.880)), z)) for x, z in cl[1:]] + [foot]
    arm = _sweep(key + "_arm_bar", pts, lambda u: w0 + (w1 - w0) * u, 0.0085, ndir=(0, 1, 0), fillet=0.035, mat="paint_chassis", bevel=0.0016)
    boss = lib.cyl(key + "_arm_boss", (px, y_arm - 0.0105, pz), (px, y_arm + 0.0105, pz), 0.0125, seg=28, edge=0.002, mat="paint_chassis")
    Mp = _frame(pc, (0, 1, 0), n)
    plate = _T(lib.prism(key + "_arm_plate", lib.rect2d(-pad_w / 2 + 0.003, pad_w / 2 - 0.003, -pad_h / 2 + 0.003, pad_h / 2 - 0.003, 0.004), "XY", -0.0110, -0.0070, mat="paint_chassis",
                         bevel=0.001), Mp)
    lib.join(key + "_arm", [arm, boss, plate], asm=a)
    # grey rubber pad: wraps round the plate, ribs run up the pad
    pad = lib.prism(key + "_pad_body", lib.rect2d(-pad_w / 2, pad_w / 2, -pad_h / 2, pad_h / 2, 0.0065), "XY", -0.0068, 0.0, mat="rubber_grey", bevel=0.0022, bevel_seg=3)
    skirt = lib.prism(key + "_pad_skirt", lib.rect2d(-pad_w / 2, pad_w / 2, -pad_h / 2, pad_h / 2, 0.0065), "XY", -0.0135, -0.0060,
                      holes=[lib.rect2d(-pad_w / 2 + 0.0028, pad_w / 2 - 0.0028, -pad_h / 2 + 0.0028, pad_h / 2 - 0.0028, 0.0040)], mat="rubber_grey", bevel=0.001)
    nr = max(3, round((pad_w - 0.010) / 0.0062))
    st = (pad_w - 0.010) / nr
    ribs = [lib.box("rb", -pad_w / 2 + 0.005 + st * i + st * 0.18, -pad_w / 2 + 0.005 + st * i + st * 0.82, -pad_h / 2 + 0.005, pad_h / 2 - 0.005, -0.001, 0.0024, mat="rubber_grey",
                    bevel=0.0008, bevel_seg=1) for i in range(nr)]
    _T(lib.join(key + "_pad", [pad, skirt], asm=a), Mp)
    _T(lib.join(key + "_pad_ribs", ribs, asm=a), Mp)
    if spring == "torsion":                 # double torsion spring around the pivot, bridge pressing on the arm
        R, w = 0.0112, 0.0013
        y1, y2 = y_arm - 0.0175, y_arm + 0.0175
        p = [Vector((X_BH + 0.0055, y1, pz - 0.018))]
        p += [Vector((px + R * math.cos(t), y1 + 0.0062 * i / 40, pz + R * math.sin(t))) for i in range(41) for t in (-math.pi / 2 - 2 * math.pi * 2 * i / 40,)]
        p += [Vector((px + 0.013, y1 + 0.0078, pz - 0.030)), Vector((px + 0.013, y2 - 0.0078, pz - 0.030))]
        p += [Vector((px + R * math.cos(t), y2 - 0.0062 * (1 - i / 40), pz + R * math.sin(t))) for i in range(41) for t in (-math.pi / 2 + 2 * math.pi * 2 * i / 40,)]
        p += [Vector((X_BH + 0.0055, y2, pz - 0.018))]
        lib.tube(key + "_spring", p, w, seg=8, mat="steel", asm=a)
    elif spring == "pull":                  # two long return springs to the bulkhead
        for sy in (-1, 1):
            q0 = Vector((px + 0.010, y_arm + sy * 0.0095, pz - 0.050))
            q1 = Vector((X_BH + 0.006, y_arm + sy * 0.0095, pz - 0.118))
            dv = q0 - q1
            lib.spring(f"{key}_spring_{sy}", q1 + dv * 0.12, 0.0048, 0.0010, dv.length * 0.76, turns=18, seg=5, per_turn=9, axis=tuple(dv.normalized()), mat="steel", asm=a)
            hk = [lib.tube("h", [q1, q1 + dv * 0.13], 0.0010, seg=8, mat="steel"), lib.tube("h", [q0 - dv * 0.13, q0], 0.0010, seg=8, mat="steel"),
                  lib.cyl("p", (q0.x, y_arm + sy * 0.003, q0.z), (q0.x, y_arm + sy * 0.0125, q0.z), 0.0022, seg=12, mat="zinc"),
                  lib.cyl("p", (X_BH + 0.0002, q1.y, q1.z), (X_BH + 0.0085, q1.y, q1.z), 0.0026, seg=12, mat="zinc")]
            lib.join(f"{key}_spring_hooks_{sy}", hk, asm=a)
    return a


def _pedals():
    pd = Asm("int_pedals", "Pedals", G, out=(1, 0, 0.2), info={
        "Pedals": "clutch, brake, accelerator",
        "Location": "left-hand footwell (left-hand drive)",
    })
    _pedal("int_pedal_clutch", "Clutch pedal", pd, -0.612, -0.622,
           [(0.678, 1.050), (0.684, 0.990), (0.672, 0.930), (0.646, 0.888), (0.645, 0.852)],
           (0.690, -0.620, 0.838), (0.86, 0, 0.51), 0.062, 0.070, 0.022, 0.015, {"Clutch Operation": "hydraulic"}, "torsion")
    _pedal("int_pedal_brake", "Brake pedal", pd, -0.486, -0.482,
           [(0.678, 1.050), (0.684, 0.990), (0.672, 0.930), (0.646, 0.888), (0.645, 0.852)],
           (0.690, -0.480, 0.838), (0.86, 0, 0.51), 0.062, 0.070, 0.022, 0.015, {"Brake Operation": "hydraulic with vacuum servo"}, "pull")
    ac = _pedal("int_pedal_accel", "Accelerator pedal", pd, -0.322, -0.326,
                [(0.676, 1.030), (0.682, 0.985), (0.674, 0.938), (0.652, 0.905), (0.650, 0.876)],
                (0.688, -0.335, 0.862), (0.92, 0, 0.39), 0.036, 0.062, 0.014, 0.011, {"Operation": "cable to the injection pump"}, "torsion")


# ----------------------------------------------------------------------------------------
# front seats
# ----------------------------------------------------------------------------------------
def _groove(d, w):
    return math.exp(-(d / w) ** 2)


def _trim_pad(name, L, W, T, r, M, shape, flutes, yseam, xseams=(), taper=lambda t: 1.0, mat="vinyl_grey", n=(7, 8, 1), asm=None):
    """Upholstered vinyl pad in one skin: cross flutes in the centre panel, two long seams, soft side bolsters.

    x = length, y = width, z = thickness. shape(x, y) -> extra height of the top face.
    flutes = x positions of the pressed seams between -yseam and yseam.
    """
    xt = [f + o for f in flutes for o in (-0.009, -0.0035, -0.0015, 0.0, 0.0015, 0.0035, 0.009)]
    xt += [s + o for s in xseams for o in (-0.006, -0.003, -0.0012, 0.0, 0.0012, 0.003, 0.006)]
    xt = [v for v in sorted(xt) if abs(v) < L / 2 - r]
    yt = [s * yseam + o for s in (-1, 1) for o in (-0.006, -0.0022, 0.0, 0.0022, 0.006)]

    def deform(p):
        q = p.copy()
        ty = p.y
        k = max(0.0, min(1.0, (p.z / T - 0.5) * 2.2))
        z = shape(p.x, ty)
        inside = 1 - _smooth01((abs(ty) - yseam + 0.004) / 0.005)
        for f in flutes:
            z -= 0.0062 * _groove(p.x - f, 0.0032) * inside
            z -= 0.0030 * _groove(p.x - f, 0.0110) * inside
        for s in xseams:
            z -= 0.0032 * _groove(p.x - s, 0.0020) * inside
        z -= 0.0036 * _groove(abs(ty) - yseam, 0.0020) * (1 - _smooth01((abs(p.x) - L / 2 + 0.035) / 0.02))
        q.z += z * k
        q.y *= taper(p.x / L + 0.5)
        return q
    body = _pad(name, L, W, T, r, crown=0.004, k=4, n=n, deform=deform, xt=xt, yt=yt, mat=mat)
    body.data.shade_smooth()
    # border piping
    loop = [deform(p) for p in _loop_pts(L / 2 + 0.0004, W / 2 + 0.0004, r, T * 0.42)]
    pipe = lib.tube(name + "_piping", loop, 0.0027, seg=8, cap=False, mat=mat)
    ob = lib.join(name, [body, pipe], asm=asm)
    ob.data.shade_smooth()
    return _T(ob, M)


def _seat(key, label, sy, info):
    yc = sy * Y_SEAT
    seat = Asm(key, label, G, out=(0, sy * 0.9, 0.45), info=info)
    zt = SB_Z1 + TH                      # top of the lids
    hw = 0.243                           # half width of the seat

    # runners --------------------------------------------------------------------------------
    ru = Asm(key + "_runners", "Seat runners", G, parent=seat, out=(0, 0, -1), info={"Adjustment": "fore and aft"})
    for dy, tg in ((-0.200, "a"), (0.200, "b")):
        y = yc + dy
        ch = [(-0.0155, 0.0), (0.0155, 0.0), (0.0155, 0.0115), (0.0095, 0.0115), (0.0095, 0.0095), (0.0133, 0.0095), (0.0133, 0.0022), (-0.0133, 0.0022), (-0.0133, 0.0095),
              (-0.0095, 0.0095), (-0.0095, 0.0115), (-0.0155, 0.0115)]
        fixed = [lib.prism(f"{key}_rail_{tg}", [(y + a, zt + 0.005 + b) for a, b in ch], "YZ", 1.030, 1.500, mat="paint_chassis", bevel=0.0006, bevel_seg=1)]
        for k, xx in enumerate((1.030, 1.480)):
            fixed.append(lib.box(f"{key}_foot_{tg}{k}", xx, xx + 0.022, y - 0.020, y + 0.020, SB_Z1 + 0.0003, zt + 0.0055, mat="paint_chassis", bevel=0.001))
        lib.join(f"{key}_runner_fixed_{tg}", fixed, asm=ru)
        lib.box(f"{key}_runner_slide_{tg}", 1.045, 1.455, y - 0.0090, y + 0.0090, zt + 0.0085, zt + 0.0275, mat="steel_dark", asm=ru, bevel=0.002)
        _heads(f"{key}_runner_bolts_{tg}", [(1.036, y, zt + 0.0072), (1.491, y, zt + 0.0072)], r=0.0058, h=0.004, hexa=True, asm=ru)
    lib.tube(f"{key}_slide_handle", [(1.090, yc - 0.183, zt + 0.0205), (1.020, yc - 0.183, zt + 0.0205), (1.004, yc - 0.120, zt + 0.0205), (1.004, yc + 0.120, zt + 0.0205),
                                     (1.020, yc + 0.183, zt + 0.0205), (1.090, yc + 0.183, zt + 0.0205)], 0.005, seg=12, fillet=0.03, mat="paint_chassis", asm=ru)
    # frame ----------------------------------------------------------------------------------
    fr = Asm(key + "_frame", "Seat frame", G, parent=seat, out=(0, 0, -0.6), info={"Construction": "welded from steel tubes and pressings"})
    zf = zt + 0.036
    pan = lib.box(f"{key}_pan", 1.040, 1.430, yc - 0.213, yc + 0.213, zf - 0.0075, zf - 0.0005, mat="paint_chassis", bevel=0.003)
    loop = lib.tube(f"{key}_frame_loop", [Vector((1.235 + p.x, yc + p.y, zf - 0.004)) for p in _loop_pts(0.207, 0.217, 0.045, 0)], 0.0075, seg=10, cap=False, mat="paint_chassis")
    lib.join(f"{key}_subframe", [pan, loop], asm=fr)

    # cushion --------------------------------------------------------------------------------
    cu = Asm(key + "_cushion", "Seat cushion", G, parent=seat, out=(-0.3, 0, 1), info={"Trim": "vinyl, fluted centre panel"})
    Lc, Tc = 0.450, 0.086
    Mc = Matrix.Translation((1.226, yc, zf)) @ Matrix.Rotation(math.radians(2.0), 4, "Y")
    fl = [-0.060 + 0.0405 * i for i in range(6)]

    def cshape(x, y):
        z = 0.016 * _smooth01((abs(y) - 0.125) / 0.07) * (1 - 0.5 * _smooth01((abs(y) - 0.200) / 0.04))
        z -= 0.020 * _smooth01((-x - 0.120) / 0.105) ** 2          # rounded front edge
        z += 0.004 * _smooth01((-x - 0.02) / 0.08)
        return z
    _trim_pad(f"{key}_cushion_pad", Lc, 2 * hw, Tc, 0.036, Mc, cshape, fl, 0.138, asm=cu, taper=lambda t: 0.90 + 0.10 * _smooth01(t / 0.28))

    # squab ----------------------------------------------------------------------------------
    rec = math.radians(7.0)
    u = Vector((math.sin(rec), 0, math.cos(rec)))          # up the squab
    nrm = Vector((-math.cos(rec), 0, math.sin(rec)))       # its front face
    Ls, Ts = 0.560, 0.098
    Ob = Vector((1.4865, yc, 1.079))                       # bottom of the back face
    Ms = _frame(Ob + u * (Ls / 2), u, nrm)
    sq = Asm(key + "_squab", "Seat squab", G, parent=seat, out=(0.6, 0, 0.8), info={"Trim": "vinyl, fluted centre panel", "Adjustment": "squab recline"})
    fq = [-0.200 + 0.0445 * i for i in range(8)]

    def sshape(x, y):
        z = 0.022 * _smooth01((abs(y) - 0.120) / 0.07) * (1 - 0.45 * _smooth01((abs(y) - 0.195) / 0.04)) * (1 - 0.7 * _smooth01((x - 0.10) / 0.16))
        z -= 0.018 * _smooth01((x - 0.17) / 0.11) ** 2
        z += 0.008 * _groove(x + 0.14, 0.09)                      # lumbar swell
        return z
    _trim_pad(f"{key}_squab_pad", Ls, 2 * hw - 0.006, Ts, 0.036, Ms, sshape, fq, 0.132, asm=sq,
              taper=lambda t: 1 - 0.20 * _smooth01((t - 0.45) / 0.55), n=(7, 8, 1))

    # recline mechanism, covers and lever ------------------------------------------------------------
    M2 = Ms.inverted()
    for k, s2 in enumerate((-1, 1)):
        ya = yc + s2 * (hw + 0.0045)
        yb = ya + s2 * 0.004
        hinge = lib.fillet2d([(1.380, zf - 0.012), (1.470, zf - 0.012), (1.496, 1.052), (1.512, 1.170), (1.476, 1.176), (1.448, 1.070), (1.380, zf + 0.018)], 0.010)
        h = lib.prism(f"{key}_hinge_{k}", hinge, "XZ", min(ya, yb), max(ya, yb), mat="paint_chassis", bevel=0.0012)
        tie = [lib.cyl("t", (1.400, yc + s2 * 0.205, zf - 0.004), (1.400, ya, zf - 0.004), 0.007, seg=14, mat="paint_chassis"),
               lib.cyl("t", (1.493, yc + s2 * (hw - 0.030), 1.150), (1.493, ya, 1.150), 0.007, seg=14, mat="paint_chassis")]
        lib.join(f"{key}_hinge_{k}", [h] + tie, asm=fr)
    for k, s2 in enumerate((-1, 1)):
        outer = s2 == sy
        kn = Asm(key + ("_recline" if outer else "_hinge_cover"), "Squab recline lever and cover" if outer else "Recline cover, inner", G, parent=seat, out=(0, s2, 0))
        y0 = yc + s2 * (hw + 0.0090)
        cov = lib.fillet2d([(1.374, zf - 0.014), (1.474, zf - 0.014), (1.504, 1.050), (1.515, 1.130), (1.470, 1.134), (1.446, 1.066), (1.374, zf + 0.024)], 0.007)
        wd = 0.020 if outer else 0.011
        ya, yb = sorted((y0, y0 + s2 * wd))
        cv = lib.prism(f"{key}_cover_{k}", cov, "XZ", ya, yb, mat="plastic_black", bevel=0.004, bevel_seg=2)
        kn.add(cv)
        _heads(f"{key}_cover_screw_{k}", [(1.456, y0 + s2 * wd, zf + 0.012)], axis=(0, s2, 0), r=0.0045, h=0.0018, mat="steel_dark", asm=kn)
        if outer:
            yy = y0 + s2 * (wd + 0.0085)
            hub = lib.cyl("h", (1.474, y0 + s2 * (wd - 0.002), 1.052), (1.474, y0 + s2 * (wd + 0.016), 1.052), 0.0145, seg=28, edge=0.002, mat="plastic_black")
            lv = _sweep(f"{key}_recline_lever", [(1.476, yy, 1.056), (1.430, yy, 1.036), (1.385, yy, 1.020), (1.348, yy, 1.016)], lambda u: 0.022 - 0.004 * u, 0.0125, wdir=(0, 0, 1),
                        fillet=0.02, mat="plastic_black", bevel=0.0035)
            lib.join(f"{key}_recline_lever", [lv, hub], asm=kn)

    # head restraint -------------------------------------------------------------------------
    hr = Asm(key + "_headrest", "Head restraint", G, parent=seat, out=(0, 0, 1))
    Lh = 0.186

    def hdef(p):
        t = (p.x - (Ls / 2 + 0.014)) / Lh
        q = p.copy()
        q.y *= 1 - 0.14 * _smooth01((t - 0.35) / 0.65)
        q.z -= 0.010 * _smooth01((t - 0.5) / 0.5)
        return q
    hp = _pad(f"{key}_headrest_pad", Lh, 0.262, 0.078, 0.034, crown=0.005, k=6, n=(6, 8, 2), mat="vinyl_grey", offset=(Ls / 2 + 0.014 + Lh / 2, 0, 0.008), deform=hdef)
    pp = lib.tube("pp", [hdef(p + Vector((Ls / 2 + 0.014 + Lh / 2, 0, 0.008))) for p in _loop_pts(Lh / 2 + 0.0004, 0.1314, 0.034, 0.033)], 0.0025, seg=8, cap=False, mat="vinyl_grey")
    _T(lib.join(f"{key}_headrest_pad", [hp, pp], asm=hr), Ms)
    # one wide flat post, sunk in both pads; socket trim on the squab
    st = lib.box(f"{key}_headrest_post", Ls / 2 - 0.050, Ls / 2 + 0.060, -0.032, 0.032, 0.036, 0.044, mat="plastic_black", bevel=0.002, asm=hr)
    _T(st, Ms)
    bz = lib.prism(f"{key}_headrest_socket", lib.rect2d(-0.042, 0.042, 0.028, 0.052, 0.005), "YZ", Ls / 2 + 0.0002, Ls / 2 + 0.0045,
                   holes=[lib.rect2d(-0.0325, 0.0325, 0.0355, 0.0445, 0.002)], mat="plastic_black", bevel=0.0012, asm=sq)
    _T(bz, Ms)
    return seat


def _seats():
    _seat("int_seat_FL", "Driver's seat", -1, {
        "Trim": "vinyl, fluted centre panels",
        "Adjustments": "fore and aft, squab recline",
        "Mounting": "on runners, on the seat base",
    })
    _seat("int_seat_FR", "Front passenger seat", 1, {
        "Trim": "vinyl, fluted centre panels",
        "Adjustments": "fore and aft, squab recline",
    })


def _cubby():
    cb = Asm("int_cubby_box", "Cubby box", G, out=(0, 0, 1), info={"Location": "between the front seats", "Contains": "storage under the lid, two cup holders"})
    hw = 0.122
    z0 = SB_Z1 + TH + 0.0070
    side = [(1.212, z0, 0.003), (1.505, z0, 0.004), (1.505, 1.196, 0.003), (1.375, 1.196, 0.006), (1.310, 1.062, 0.010), (1.212, 1.046, 0.006)]
    body = lib.prism("cubby_body", lib.fillet2d(side, 0.0, 5), "XZ", -hw, hw, mat="facia_grey", bevel=0.004, bevel_seg=3)
    # storage well and the cup recesses
    ux = Vector((1.310 - 1.212, 0, 0.016)).normalized()
    Mt = _frame(Vector((1.259, 0, 1.0537)), (0, 1, 0), Vector((-ux.z, 0, ux.x)))
    cups = [_T(lib.cyl("cut", (s * 0.053, 0, -0.048), (s * 0.053, 0, 0.02), 0.0375, seg=48), Mt) for s in (-1, 1)]
    slot = _T(lib.box("cut", -0.045, 0.045, -0.0125, 0.0125, -0.034, 0.02, bevel=0.0), Mt)
    well = lib.box("cut", 1.388, 1.497, -hw + 0.008, hw - 0.008, z0 + 0.006, 1.25, bevel=0.0)
    lib.boolean_cut(body, cups + [slot, well])
    cb.add(body)
    # tray insert edge
    ins = lib.prism("cubby_cup_tray", lib.rect2d(-hw + 0.012, hw - 0.012, -0.043, 0.043, 0.006), "XY", -0.0004, 0.0016,
                    holes=[[(math.copysign(1, 1) * p[0], p[1]) for p in _cup_outline()]], mat="plastic_black", bevel=0.0006, bevel_seg=1)
    _T(ins, Mt)
    cb.add(ins)
    ld = Asm("int_cubby_lid", "Cubby box lid", G, parent=cb, out=(0, 0, 1))
    _pad("cubby_lid", 0.140, 2 * hw + 0.004, 0.030, 0.011, M=Matrix.Translation((1.4385, 0, 1.1970)), mat="vinyl_grey", crown=0.003, k=5, n=(4, 6, 1), asm=ld)
    lib.tube("cubby_lid_piping", [Vector((1.4385, 0, 1.2065)) + p for p in _loop_pts(0.0704, hw + 0.0024, 0.011, 0)], 0.0022, seg=8, cap=False, mat="vinyl_grey", asm=ld)
    for s in (-1, 1):
        lib.cyl(f"cubby_hinge_{s}", (1.5085, s * 0.075 - 0.018, 1.190), (1.5085, s * 0.075 + 0.018, 1.190), 0.0032, seg=14, mat="steel_dark", asm=ld)


def _cup_outline(n=28):
    """Two circles joined by a slot, one closed outline."""
    R, c, h = 0.0378, 0.053, 0.0128
    a = math.degrees(math.asin(h / R))
    return lib.arc2d(c, 0, R, -180 + a, 180 - a, n) + lib.arc2d(-c, 0, R, a, 360 - a, n)


# ----------------------------------------------------------------------------------------
# facia
# ----------------------------------------------------------------------------------------
def _mvec(M, v):
    return (M.to_3x3() @ Vector(v)).normalized()


def _y_out(z):
    """Outer end of the facia: vertical beside the door casing, then leaning in with the door window."""
    return 0.752 - max(0.0, z - 1.250) * 0.27


def _stadium(cu, cv, hl, hh, n=10):
    r = hh
    return (lib.arc2d(cu + hl - r, cv, r, -90, 90, n) + lib.arc2d(cu - hl + r, cv, r, 90, 270, n))


W0, W1 = Vector((0.709, 0, 1.226)), Vector((0.766, 0, 1.351))      # back wall of the shelf, cab face, y = 0
WALL_U = (W1 - W0).normalized()
WALL_N = Vector((WALL_U.z, 0, -WALL_U.x))
M_WALL = _frame(W0, (0, 1, 0), WALL_N)        # x = car right, y = up the wall, z = into the cab
BX = 0.858                                    # front face of the lower facia


def _wall(y, v, w=0.0):
    return M_WALL @ Vector((y, v, w))


def _beam_top(y):
    return 1.200 + 0.022 * (1 - _smooth01((y - 0.205) / 0.030))


def _beam_bottom(y):
    a = abs(y + 0.02)
    return 1.080 - 0.066 * _smooth01((a - 0.16) / 0.42)


def _lower_facia(fa):
    lf = Asm("int_lower_facia", "Lower facia panel", G, parent=fa, out=(1, 0, -0.3), info={
        "Material": "moulded plastic", "Openings": "switch panels, steering column"})
    R = 0.055
    path = [(0.664, Y_END - 0.003), (0.72, Y_END - 0.003), (BX - R - 0.02, Y_END - 0.003)]
    cx, cy = BX - R, Y_END - 0.003 - R
    path += [(cx + R * math.sin(math.radians(a)), cy + R * math.cos(math.radians(a))) for a in range(0, 91, 10)]
    ys = [0.66, 0.60, 0.54, 0.48, 0.42, 0.36, 0.30, 0.250, 0.238, 0.229, 0.220, 0.211, 0.202, 0.15, 0.08, 0.02, -0.03]
    ys += [-0.09, -0.16, -0.24, -0.32, -0.40, -0.46, -0.52, -0.58, -0.64]
    path += [(BX, y) for y in ys]
    path += [(x, -y) for x, y in path[12::-1]]
    P = [Vector(p) for p in path]
    secs = []
    t = 0.0035
    for i, p in enumerate(P):
        d = (P[min(i + 1, len(P) - 1)] - P[max(i - 1, 0)]).normalized()
        n = Vector((d.y, -d.x))                                   # toward the inside of the panel
        if n.dot(Vector((0.70, 0.0)) - p) < 0:
            n = -n
        zt, zb = _beam_top(p.y), _beam_bottom(p.y)
        h = zt - zb
        o = [(0.020, zt), (0.0035, zt), (0.0, zt - 0.0035), (0.0, zt - 0.017), (0.0045, zt - 0.0205),
             (0.0040, zt - h * 0.45), (0.0065, zt - h * 0.66), (0.0125, zt - h * 0.80), (0.0215, zt - h * 0.905),
             (0.0335, zt - h * 0.970), (0.046, zb)]
        inn = [(0.046, zb + t), (0.0345, zt - h * 0.970 + t), (0.0240, zt - h * 0.905 + t), (0.0157, zt - h * 0.80 + 0.002),
               (0.0102, zt - h * 0.66), (0.0076, zt - h * 0.45), (0.0080, zt - 0.0205), (0.0060, zt - 0.0165), (0.020, zt - t)]
        secs.append([(p.x + n.x * a, p.y + n.y * a, z) for a, z in o + inn])
    body = lib.loft("lower_facia", secs, mat="facia_black", smooth=38)
    lib.boolean_cut(body, [
        _T(lib.prism("cut", lib.fillet2d([(-0.060, -0.080), (0.060, -0.080), (0.060, 0.2), (-0.060, 0.2)], 0.012), "XY", 0.12, 0.40), M_COL),
        lib.prism("cut", _stadium(AUX_Y, AUX_Z, 0.1005, 0.0275), "YZ", 0.80, 0.90),
        lib.prism("cut", lib.rect2d(ROCK_Y - 0.052, ROCK_Y + 0.052, ROCK_Z - 0.0245, ROCK_Z + 0.0245, 0.005), "YZ", 0.80, 0.90)])
    lf.add(body)
    # bottom end fixings, on the A-post side
    for sy in (-1, 1):
        lib.cyl(f"lower_facia_boss_{sy}", (0.690, sy * (Y_END - 0.0035), 1.130), (0.690, sy * (Y_END + 0.0005), 1.130), 0.010, seg=24,
                edge=0.0015, mat="facia_black", asm=lf)
        _heads(f"lower_facia_screw_{sy}", [(0.690, sy * (Y_END + 0.0005), 1.130)], axis=(0, sy, 0), r=0.0055, h=0.0025, mat="steel_dark",
               asm=lf)
    # tray floor, black, with its finisher strip
    fl = lib.box("shelf_floor", 0.7065, BX - 0.0085, -0.246, Y_POST - 0.002, 1.1885, 1.1915, mat="facia_black", bevel=0.0008,
                 bevel_seg=1)
    st = lib.box("shelf_floor_rib", BX - 0.0185, BX - 0.0165, -0.246, Y_POST - 0.004, 1.1905, 1.1965, mat="facia_black", bevel=0.0006,
                 bevel_seg=1)
    lib.join("lower_facia_floor", [fl, st], asm=lf)
    # kick trims at the foot of the A-posts
    for sy, sn, nm in ((-1, "L", "left"), (1, "R", "right")):
        a = Asm(f"int_post_trim_{sn}", f"A-post foot trim, {nm}", G, parent=lf, out=(0.3, -sy * 0.3, -1))
        out = lib.fillet2d([(0.6485, 0.905), (0.742, 0.905), (0.742, 0.932), (0.716, 0.940), (0.712, 0.998), (0.6485, 0.998)], 0.006)
        ya, yb = sorted((sy * 0.742, sy * 0.768))
        pl = lib.prism(f"post_trim_{sn}_plate", out, "XZ", ya, yb, mat="facia_black", bevel=0.003, bevel_seg=2)
        ya, yb = sorted((sy * 0.655, sy * 0.745))
        led = lib.prism(f"post_trim_{sn}_ledge", lib.fillet2d([(0.6485, 0.905), (0.738, 0.905), (0.738, 0.926), (0.700, 0.936),
                                                              (0.6485, 0.936)], 0.005), "XZ", ya, yb, mat="facia_black", bevel=0.003)
        lib.join(f"post_trim_{sn}", [pl, led], asm=a)
        _heads(f"post_trim_{sn}_screw", [(0.690, sy * 0.742, 0.972)], axis=(0, -sy, 0), r=0.0065, h=0.0028, mat="steel_dark", asm=a)
    return lf


AUX_Y, AUX_Z = 0.092, 1.165
ROCK_Y, ROCK_Z = -0.562, 1.142


def _parcel_shelf(fa):
    ps = Asm("int_parcel_shelf", "Parcel shelf back panel", G, parent=fa, out=(1, 0, 0.2), info={
        "Openings": "air grilles behind the vent flaps", "Hump": "heater duct"})
    yl, yr = -0.246, Y_POST - 0.002
    top = (W1 - W0).length
    holes = []

    def column(y0, y1, slant=0.0, v0=0.032, n=9, dv=0.0080):
        for i in range(n):
            v = v0 + i * dv
            s = slant * (i / (n - 1))
            holes.append(lib.fillet2d([(y0 + s, v), (y1 + s, v), (y1 + s, v + 0.0040), (y0 + s, v + 0.0040)], 0.0015, 3))

    column(-0.176, -0.121)
    column(-0.113, -0.058)
    column(0.052, 0.104, -0.018)
    column(0.114, 0.166, -0.018)
    column(0.452, 0.538, 0.0)
    column(0.548, 0.634, 0.0)
    levers = (-0.214, 0.212)
    for yc in levers:
        holes.append(lib.fillet2d([(yc - 0.015, 0.012), (yc + 0.015, 0.012), (yc + 0.015, 0.080), (yc - 0.015, 0.080)], 0.0135, 6))
    wall = _T(lib.prism("shelf_wall", lib.rect2d(yl, yr, 0.0, top), "XY", -0.0028, 0.0, holes=holes, mat="facia_grey", bevel=0.0), M_WALL)
    # louvre fins: each slot is hooded from above
    fins = []
    for h in holes[:-2]:
        a0, a1 = min(p[0] for p in h), max(p[0] for p in h)
        v = max(p[1] for p in h)
        fins.append((a0, a1, v - 0.0006, v + 0.0008, -0.0005, 0.0022))
    fin = _boxes("shelf_fins", fins, M=M_WALL, mat="facia_grey")
    # arches around the two levers
    arcs = []
    for yc in levers:
        arc = [(yc - 0.0165, 0.012)] + lib.arc2d(yc, 0.068, 0.0165, 180, 0, 10) + [(yc + 0.0165, 0.012)]
        t = lib.tube("arch", [(a, b, 0.0008) for a, b in arc], 0.0024, seg=8, mat="facia_grey")
        arcs.append(_T(t, M_WALL))
    # flat strip under the wall, screwed to the bulkhead
    strip = lib.prism("shelf_strip", [(0.7066, 1.1915), (0.7096, 1.1915), (0.7096, 1.2266), (0.7066, 1.2266)], "XZ", yl, yr, mat="facia_grey",
                      bevel=0.0004, bevel_seg=1)
    # duct hump
    secs = []
    for z, xf in ((1.1915, 0.792), (1.235, 0.789), (1.275, 0.784), (1.310, 0.780), (1.336, 0.777)):
        xb = W0.x + (z - W0.z) * WALL_U.x / WALL_U.z - 0.0012 if z > W0.z else W0.x
        pts = [(xb, 0.348 + 0.076, z)]
        for i in range(17):
            a = math.radians(90 - 180 * i / 16)
            pts.append((xb + max(0.0004, (xf - xb)) * max(0.02, math.cos(a)) ** 0.8, 0.348 + 0.072 * math.sin(a), z))
        pts.append((xb, 0.348 - 0.076, z))
        secs.append(pts)
    hump = lib.loft("shelf_hump", secs, mat="facia_grey", smooth=60)
    plug = _T(lib.cyl("shelf_plug", (-0.003, 0.058, 0.0), (-0.003, 0.058, 0.002), 0.009, seg=24, edge=0.0008, mat="facia_grey"), M_WALL)
    lib.join("parcel_shelf", [wall, fin, strip, hump, plug] + arcs, asm=ps)
    _heads("shelf_screws", [(0.7096, y, 1.2115) for y in (-0.15, 0.0, 0.13, 0.245, 0.47, 0.62)], axis=(1, 0, 0), r=0.0045, h=0.0022,
           mat="steel_dark", asm=ps)

    # vent flap levers: hooked black arms through the arches
    for sn, yc, nm in (("L", levers[0], "left"), ("R", levers[1], "right")):
        va = Asm(f"int_vent_lever_{sn}", f"Vent flap control lever, {nm}", G, parent=fa, out=(1, 0, 0.3),
                 info={"Controls": "fresh-air flap below the windscreen"})
        lib.cyl(f"vent_{sn}_pivot", _wall(yc - 0.0135, 0.066, -0.006), _wall(yc + 0.0135, 0.066, -0.006), 0.0035, seg=14, mat="steel_dark",
                asm=va)
        pts = [_wall(yc, 0.070, -0.010), _wall(yc, 0.060, 0.010), _wall(yc, 0.040, 0.019), _wall(yc, 0.016, 0.022)]
        _sweep(f"vent_{sn}_lever", pts, 0.012, 0.005, wdir=(0, 1, 0), fillet=0.012, mat="plastic_black", asm=va, bevel=0.0012)
        c = _wall(yc, 0.004, 0.0265)
        loop = [Vector((c.x + 0.013 * math.cos(a), yc, c.z + 0.013 * math.sin(a)))
                for a in (math.radians(q) for q in range(120, 391, 18))]
        _sweep(f"vent_{sn}_knob", loop, 0.013, 0.0048, wdir=(0, 1, 0), mat="plastic_black", asm=va, bevel=0.0012)
    return ps


def _crash_pad(fa):
    cp = Asm("int_crash_pad", "Crash pad", G, parent=fa, out=(0.6, 0, 0.8), info={"Purpose": "safety padding below the windscreen"})
    prof = lib.fillet2d([(0.7885, 1.345, 0.003), (0.7885, 1.4015, 0.004), (0.862, 1.4035, 0.014), (0.8835, 1.385, 0.012),
                         (0.8795, 1.349, 0.010), (0.858, 1.3385, 0.012)], 0.0, n=8)
    pad = lib.prism("crash_pad", prof, "XZ", BIN_Y1 + 0.0015, Y_POST - 0.0015, mat="facia_black", bevel=0.0025, bevel_seg=2, smooth=50)
    lib.boolean_cut(pad, [lib.box("cut", 0.8045, 0.8615, 0.0, 0.092, 1.368, 1.42, bevel=0.0),
                          lib.prism("cut", lib.rect2d(0.7955, 0.8125, 0.265, 0.455, 0.004), "XY", 1.372, 1.42)])
    cp.add(pad)
    _heads("crash_pad_screws", [(0.810, y, 1.3418) for y in (-0.215, -0.09, 0.03, 0.14, 0.26, 0.40, 0.53, 0.645)], axis=(-0.05, 0, -1), r=0.0045,
           h=0.0022, mat="steel_dark", asm=cp)

    # demister outlets: in the crash pad in front of the passenger, in the instrument hood in front of the driver
    for sn, nm, yc, zt in (("L", "left", -0.470, HOOD_Z), ("R", "right", 0.360, 1.4022)):
        da = Asm(f"int_demister_{sn}", f"Demister vent, {nm}", G, parent=fa, out=(0, 0, 1))
        z0 = zt + 0.0004
        fr = lib.prism(f"demister_{sn}_frame", lib.rect2d(0.7915, 0.8165, yc - 0.108, yc + 0.108, 0.005), "XY", z0, z0 + 0.0030,
                       holes=[lib.rect2d(0.7975, 0.8105, yc - 0.092, yc + 0.092, 0.003)], mat="plastic_black", bevel=0.0008)
        wl = [(0.7962, 0.7975, yc - 0.093, yc + 0.093, z0 - 0.016, z0 + 0.001), (0.8105, 0.8118, yc - 0.093, yc + 0.093, z0 - 0.016, z0 + 0.001)]
        wl += [(0.7965, 0.8115, yc - 0.092 + 0.0153 * i - 0.0007, yc - 0.092 + 0.0153 * i + 0.0007, z0 - 0.014, z0 + 0.0012) for i in range(13)]
        wl += [(0.8034, 0.8046, yc - 0.092, yc + 0.092, z0 - 0.014, z0 + 0.0012)]
        lib.join(f"demister_{sn}", [fr, _boxes("v", wl, mat="plastic_black")], asm=da)
        _heads(f"demister_{sn}_screws", [(0.804, yc + s * 0.100, z0 + 0.0030) for s in (-1, 1)], r=0.0035, h=0.0016, mat="steel_dark", asm=da)

    # ashtray, let into the top of the pad in the middle of the car
    ash = Asm("int_ashtray", "Ashtray", G, parent=fa, out=(0, 0, 1))
    y0, y1 = 0.002, 0.090
    cup = lib.box("ashtray_cup", 0.8060, 0.8600, y0, y1, 1.372, 1.4042, mat="plastic_black", bevel=0.0)
    lib.boolean_cut(cup, [lib.box("cut", 0.8075, 0.8585, y0 + 0.0015, y1 - 0.0015, 1.3735, 1.42, bevel=0.0)])
    rim = lib.prism("ashtray_rim", lib.rect2d(0.800, 0.866, y0 - 0.008, y1 + 0.008, 0.004), "XY", 1.4042, 1.4066,
                    holes=[lib.rect2d(0.8075, 0.8585, y0 + 0.0015, y1 - 0.0015, 0.002)], mat="plastic_black", bevel=0.0008)
    lib.join("ashtray_tray", [rim, cup], asm=ash)
    lid = lib.prism("ashtray_lid", lib.fillet2d([(0.803, 1.4070, 0.001), (0.8625, 1.4070, 0.001), (0.8605, 1.4105, 0.001), (0.846, 1.4128, 0.002),
                                                 (0.836, 1.4165, 0.003), (0.822, 1.4165, 0.003), (0.812, 1.4128, 0.002), (0.804, 1.4110, 0.001)], 0.0),
                    "XZ", y0 - 0.003, y1 + 0.003, mat="plastic_black", bevel=0.0012, bevel_seg=2)
    ash.add(lid)
    return cp


HOOD_Z = 1.4205


def _end_pieces(fa):
    """The two moulded ends: a grab handle in front of the passenger, a closed panel with the heater lever at the driver's door."""
    out = lib.fillet2d([(0.662, 1.2005, 0.004), (0.858, 1.2005, 0.008), (0.8855, 1.386, 0.010), (0.866, 1.4045, 0.012), (0.7885, 1.4025, 0.004),
                        (0.7885, 1.374, 0.003), (0.7565, 1.374, 0.004), (0.7085, 1.258, 0.004), (0.662, 1.250, 0.006)], 0.0, n=6)

    def lean(ob, sy, yi):
        bm = bmesh.new()
        bm.from_mesh(ob.data)
        # enough height divisions for the lean
        for z in (1.250, 1.30, 1.35):
            bmesh.ops.bisect_plane(bm, geom=bm.verts[:] + bm.edges[:] + bm.faces[:], plane_co=(0, 0, z), plane_no=(0, 0, 1))
        for v in bm.verts:
            k = (sy * v.co.y - yi) / (Y_END - yi)
            v.co.y = sy * (yi + k * (_y_out(v.co.z) - yi))
        bm.to_mesh(ob.data)
        bm.free()

    gh = Asm("int_grab_handle", "Facia end panel with grab handle", G, parent=fa, out=(0.6, 0.8, 0), info={
        "Purpose": "passenger grab handle", "Badge": "moulded oval"})
    tri = lib.fillet2d([(0.838, 1.352, 0.010), (0.8255, 1.2235, 0.012), (0.7255, 1.2235, 0.009)], 0.0, n=8)
    gp = lib.prism("grab_handle_panel", out, "XZ", Y_POST, Y_END, holes=[tri], mat="facia_black", bevel=0.0055, bevel_seg=3, smooth=45)
    lean(gp, 1, Y_POST)
    gh.add(gp)
    # moulded oval at the top of the outer face
    c = Vector((0.835, 0, 1.374))
    c.y = _y_out(c.z)
    nrm = Vector((0, 1, 0.27)).normalized()
    Mb = _frame(c, (-1, 0, 0), nrm)
    ov = lambda a, b: [(a * math.cos(2 * math.pi * i / 48), b * math.sin(2 * math.pi * i / 48)) for i in range(48)]
    rg = lib.prism("grab_oval", ov(0.0265, 0.0125), "XY", -0.0006, 0.0009, holes=[ov(0.0245, 0.0108)], mat="facia_black", bevel=0.0)
    tx = [_text("t1", "LAND", 0.0088, "facia_black", 0.0008), _text("t2", "ROVER", 0.0088, "facia_black", 0.0008)]
    tx[0].data.transform(Matrix.Translation((-0.005, 0.0040, 0)))
    tx[1].data.transform(Matrix.Translation((0.004, -0.0040, 0)))
    ob = lib.join("grab_oval_emboss", [rg] + tx, asm=gh)
    _T(ob, Mb)
    _heads("grab_handle_screws", [(x, Y_POST, z) for x, z in ((0.845, 1.212), (0.690, 1.212), (0.862, 1.372))], axis=(0, -1, 0), r=0.004, h=0.0015,
           mat="steel_dark", asm=gh)

    ep = Asm("int_facia_end_L", "Facia end trim panel, driver's side", G, parent=fa, out=(0.6, -0.8, 0), info={
        "Carries": "heater control lever"})
    out_l = [(x, max(z, 1.2228) if z < 1.24 else z) for x, z in out]
    e = lib.prism("facia_end_L", out_l, "XZ", -Y_END, BIN_Y0 - 0.0005, mat="facia_black", bevel=0.0055, bevel_seg=3, smooth=45)
    lean(e, -1, -BIN_Y0 + 0.0005)
    # recess for the lever plate, in the face that looks at the driver
    ez = Vector((0.0275, 0, 0.1855)).normalized()
    Mr = _frame(Vector((0.8705, -0.7090, 1.290)), (0, 1, 0), Vector((ez.z, 0, -ez.x)))
    cut = _T(lib.prism("cut", lib.rect2d(-0.0105, 0.0105, -0.060, 0.060, 0.003), "XY", -0.030, 0.02), Mr)
    lib.boolean_cut(e, [cut])
    ep.add(e)
    ht = Asm("int_ip_heater_ctrl", "Heater control lever", G, parent=ep, out=(1, 0, 0.16), info={"Lever": "temperature, red is hot, blue is cold"})
    _lever_unit("heater", Mr, ht, 0.018, 0.0100)
    return gh


def _lever_unit(key, M, asm, v, hw=0.0118):
    pl = lib.prism(key + "_plate", lib.rect2d(-hw, hw, -0.0593, 0.0593, 0.0025), "XY", -0.012, -0.0095,
                   holes=[lib.rect2d(-0.0022, 0.0022, -0.045, 0.045, 0.002)], mat="plastic_black", bevel=0.0006, bevel_seg=1)
    _T(pl, M)
    asm.add(pl)
    _cross_heads(key + "_plate_screws", [(0, s * 0.052, -0.0095) for s in (-1, 1)], r=0.0036, h=0.0018, M=M, asm=asm)
    blade = lib.box(key + "_blade", -0.0014, 0.0014, v - 0.006, v + 0.006, -0.026, 0.010, mat="steel_dark", bevel=0.0004, bevel_seg=1)
    grip = lib.prism(key + "_grip", lib.fillet2d([(v - 0.011, 0.006), (v + 0.006, 0.006), (v + 0.013, 0.013), (v + 0.013, 0.024), (v + 0.004, 0.024),
                                                  (v - 0.011, 0.012)], 0.0015), "YZ", -hw + 0.0028, hw - 0.0028, mat="plastic_black", bevel=0.0012)
    _T(lib.join(key + "_lever", [blade, grip], asm=asm), M)


def _fusebox(fa):
    fc = Asm("int_fusebox_cover", "Fusebox cover", G, parent=fa, out=(1, 0, -0.4), info={
        "Behind It": "20-way fuse block", "Fixing": "two knurled screws, no tools needed"})
    y0, y1, z0, z1 = -0.078, 0.150, 0.932, 1.098
    xf = 0.782

    def sec(x, d, dz):
        return [(x, y, z) for y, z in lib.fillet2d([(y0 - d, z0 - dz), (y1 + d, z0 - dz), (y1 + d * 0.6, z1), (y0 - d * 0.6, z1)], 0.010, 4)]
    o = lib.loft("fusebox_cover", [sec(0.668, 0.010, 0.010), sec(xf, 0.0, 0.0)], mat="facia_black", bevel=0.004, bevel_seg=3)
    i = lib.loft("cut", [[(x, y0 + 0.003 + (y - y0) * (y1 - y0 - 0.006) / (y1 - y0), z0 + 0.003 + (z - z0) * (z1 - z0 - 0.006) / (z1 - z0))
                          for x, y, z in s] for s in (sec(0.60, 0.012, 0.012), sec(xf - 0.003, 0.0, 0.0))])
    lib.boolean_cut(o, [i])
    fc.add(o)
    for k, y in enumerate((y0 + 0.024, y1 - 0.024)):
        kn = lib.lathe(f"fusebox_knob_{k}", [(0, 0), (0.0085, 0), (0.0085, 0.0085), (0.0070, 0.0100), (0, 0.0100)], origin=(xf, y, 0.968), axis=(1, 0, 0),
                       seg=26, mat="plastic_black", smooth=10)
        sl = lib.box("s", xf + 0.0096, xf + 0.0102, y - 0.0058, y + 0.0058, 0.9672, 0.9688, mat="dial_face", bevel=0.0)
        lib.join(f"fusebox_knob_{k}", [kn, sl], asm=fc)
    # yellow-on-black transfer lever plate, red heading
    pl = Asm("int_transfer_plate", "Transfer lever instruction plate", G, parent=fc, out=(1, 0, 0))
    Mp = _frame((xf + 0.0002, 0.030, 1.050), (0, 1, 0), (1, 0, 0))
    hw, hh = 0.064, 0.0235
    lines = []
    import random
    rng = random.Random(3)
    for r in range(8):
        v = 0.0125 - r * 0.0042
        for u0, u1 in ((-hw + 0.004, -0.003), (0.003, hw - 0.004)):
            u = u0
            while u < u1 - 0.004:
                w = min(rng.uniform(0.0025, 0.0085), u1 - u)
                lines.append([(u, v), (u + w, v)])
                u += w + 0.0014
    plate = lib.prism("transfer_plate", lib.rect2d(-hw, hw, -hh, hh, 0.002), "XY", 0, 0.0007, mat="dial_face", bevel=0.0)
    bd = lib.prism("b", lib.rect2d(-hw + 0.001, hw - 0.001, -hh + 0.001, hh - 0.001, 0.0015), "XY", 0.0006, 0.0010,
                   holes=[lib.rect2d(-hw + 0.0018, hw - 0.0018, -hh + 0.0018, hh - 0.0018, 0.001)], mat="decal_yellow", bevel=0.0)
    tx = _ink("t", lines, w=0.0021, z0=0.0006, z1=0.0010, mat="decal_yellow")
    hd = _text("h", "WARNING", 0.0062, "decal_red", 0.0003)
    hd.data.transform(Matrix.Translation((0, 0.0183, 0.0009)))
    _T(lib.join("transfer_plate_print", [plate, bd, tx, hd], asm=pl), Mp)

    # fuse block on its bracket, under the cover
    fb = Asm("int_fuse_block", "Fuse block, 20-way", G, parent=fa, out=(1, 0, 0), info={"Fuses": "blade type, 3 to 20 A"})
    br = lib.prism("fuse_bracket", lib.fillet2d([(-0.066, 0.946), (0.138, 0.946), (0.138, 1.072), (-0.066, 1.072)], 0.008), "YZ", 0.690, 0.6925, mat="zinc",
                   **SHEET)
    lg = [lib.box("l", X_BH + 0.0005, 0.6925, y - 0.012, y + 0.012, z, z + 0.0025, mat="zinc", bevel=0.0) for y in (-0.05, 0.122) for z in (0.946, 1.0695)]
    ft = [lib.box("f", X_BH + 0.0005, X_BH + 0.003, y - 0.012, y + 0.012, z, z + 0.016, mat="zinc", bevel=0.0)
          for y in (-0.05, 0.122) for z in (0.932, 1.0695)]
    lib.join("fuse_block_bracket", [br] + lg + ft, asm=fb)
    _heads("fuse_block_screws", [(0.6925, y, 1.008) for y in (-0.052, 0.124)], axis=(1, 0, 0), r=0.005, h=0.003, asm=fb)
    blk = lib.box("fuse_block_body", 0.6925, 0.712, -0.040, 0.112, 0.972, 1.044, mat="plastic_black", bevel=0.0015)
    fb.add(blk)
    cols = ["fuse_tan", "fuse_red", "fuse_red", "fuse_yellow", "fuse_blue", "fuse_blue", "fuse_red", "fuse_tan", "fuse_yellow", "fuse_green"]
    obs = []
    for r, zc in enumerate((1.026, 0.990)):
        for k in range(10):
            y = -0.031 + k * 0.01495
            c = cols[(k * 3 + r * 4) % 10]
            obs.append(lib.box("fz", 0.710, 0.7225, y - 0.0022, y + 0.0022, zc - 0.0092, zc + 0.0092, mat=c, bevel=0.0008, bevel_seg=1))
    lib.join("fuses", obs, asm=fb)


def _facia():
    fa = Asm("int_facia", "Facia (dashboard)", G, out=(1, 0, 0.25), info={
        "Construction": "crash pad, parcel shelf and lower panel between two moulded ends",
        "Fixing": "to the bulkhead",
    })
    _crash_pad(fa)
    _parcel_shelf(fa)
    _lower_facia(fa)
    _end_pieces(fa)
    _fusebox(fa)

    # auxiliary switch panel in the middle --------------------------------------------------------
    ce = Asm("int_centre_panel", "Auxiliary switch panel", G, parent=fa, out=(1, 0, -0.3), info={
        "Controls": "rear wash/wipe, heater fan, cigar lighter"})
    Mc = _frame((BX - 0.0075, AUX_Y, AUX_Z), (0, 1, 0), (1, 0, 0))
    pan = lib.prism("aux_panel", _stadium(0, 0, 0.0995, 0.0265), "XY", 0.0, 0.0030, mat="plastic_black", bevel=0.0008,
                    holes=[lib.circle2d(-0.050, 0, 0.0115, 28), lib.circle2d(0.050, 0, 0.0150, 32), lib.rect2d(-0.012, 0.012, -0.0125, 0.0125, 0.002)])
    rim = lib.prism("aux_rim", _stadium(0, 0, 0.0995, 0.0265), "XY", 0.0025, 0.0050, holes=[_stadium(0, 0, 0.0970, 0.0240)], mat="plastic_black",
                    bevel=0.0008)
    back = lib.box("aux_back", -0.074, 0.074, -0.020, 0.020, -0.022, -0.020, mat="plastic_black", bevel=0.0)
    _T(lib.join("aux_panel_plate", [pan, rim, back], asm=ce), Mc)
    _cross_heads("aux_panel_screws", [(s * 0.086, 0, 0.0030) for s in (-1, 1)], r=0.0048, h=0.0022, M=Mc, asm=ce)
    # rear wash/wipe push-turn knob
    kb = lib.lathe("aux_wipe_knob", [(0, -0.020), (0.0105, -0.020), (0.0105, 0.004), (0.0118, 0.005), (0.0118, 0.008), (0.0092, 0.0095), (0.0082, 0.019),
                                     (0.0068, 0.0205), (0, 0.0205)], origin=(-0.050, 0, 0), axis=(0, 0, 1), seg=32, mat="plastic_black")
    ks = _symbols("s", [("washwipe", -0.050, 0, 0.0045)], 0.0007, 0.0203, 0.0208)
    _T(lib.join("aux_wipe_knob", [kb, ks], asm=ce), Mc)
    # fan switch: rotary finger grip with four dots
    fb = lib.box("aux_fan_body", -0.0116, 0.0116, -0.0121, 0.0121, -0.020, 0.0022, mat="plastic_black", bevel=0.0008)
    fg = lib.cyl("g", (0, 0, 0.002), (0, 0, 0.0055), 0.0098, seg=28, edge=0.0008, mat="plastic_black")
    fh = lib.prism("h", lib.fillet2d([(-0.0032, -0.0115), (0.0032, -0.0115), (0.0026, 0.0115), (-0.0026, 0.0115)], 0.0012), "XY", 0.005, 0.0150,
                   mat="plastic_black", bevel=0.0010)
    hub = lib.join("aux_fan_switch", [fb, fg, fh], asm=ce)
    _T(hub, Mc)
    dots = [[(-0.0195 + p[0], -0.0085 + 0.0057 * i + p[1]) for p in _circ(0, 0, 0.0007 + 0.00022 * i, 0, 330, 11)] for i in range(4)]
    dt = _ink("aux_fan_dots", polys=dots, z0=0.0029, z1=0.0033, asm=ce)
    _T(dt, Mc)
    # cigar lighter socket and element
    sk = lib.lathe("aux_lighter_socket", [(0.0118, -0.020), (0.0148, -0.020), (0.0148, 0.003), (0.0166, 0.0032), (0.0166, 0.0050), (0.0150, 0.0062),
                                          (0.0118, 0.0062)], origin=(0.050, 0, 0), axis=(0, 0, 1), seg=40, closed=True, mat="chrome", smooth=45, asm=ce)
    _T(sk, Mc)
    lk = lib.lathe("aux_lighter", [(0, -0.018), (0.0108, -0.018), (0.0108, 0.0070), (0.0100, 0.0082), (0.0080, 0.0086), (0.0074, 0.0076), (0, 0.0076)],
                   origin=(0.050, 0, 0), axis=(0, 0, 1), seg=36, mat="plastic_black", asm=ce)
    _T(lk, Mc)

    # three rockers to the left of the column --------------------------------------------------------
    sw = Asm("int_ip_switches", "Rocker switches", G, parent=fa, out=(1, 0, 0), info={
        "Switches": "hazard lights, rear fog lamps, heated rear window"})
    Mr = _frame((BX - 0.0060, ROCK_Y, ROCK_Z), (0, 1, 0), (1, 0, 0))
    fr = lib.prism("rocker_frame", lib.rect2d(-0.0515, 0.0515, -0.0240, 0.0240, 0.0045), "XY", -0.004, 0.0035,
                   holes=[lib.rect2d(u - 0.0118, u + 0.0118, -0.0182, 0.0182, 0.001) for u in (-0.031, 0, 0.031)], mat="plastic_black", bevel=0.0010)
    _T(fr, Mr)
    sw.add(fr)
    for k, (u, sym) in enumerate(((-0.031, "hazard"), (0.0, "rearfog"), (0.031, "rearheat"))):
        _rocker(f"rocker_{k}", Mr @ Matrix.Translation((u, 0, 0)), sw, sym)

    _binnacle(fa)
    return fa


def _rocker(key, M, asm, sym):
    """Rocker switch in a local frame: x right, y up, z out of the panel."""
    body = lib.box(key + "_case", -0.0114, 0.0114, -0.0178, 0.0178, -0.034, -0.0035, mat="plastic_black", bevel=0.001)
    prof = lib.fillet2d([(-0.0172, -0.006), (0.0172, -0.006), (0.0172, 0.0068, 0.0015), (0.0040, 0.0022, 0.010), (-0.0172, 0.0040, 0.0015)], 0.0005, 5)
    rk = lib.prism(key + "_paddle", prof, "YZ", -0.0111, 0.0111, mat="rocker_black", bevel=0.0010)
    _T(lib.join(key + "_body", [body, rk], asm=asm), M)
    ang = math.atan2(0.0046, 0.0132)
    Ms = M @ Matrix.Translation((0, 0.0098, 0.00435)) @ Matrix.Rotation(ang, 4, "X")
    _symbols(key + "_symbol", [(sym, 0, 0, 0.0052)], 0.0008, -0.0003, 0.0003, M=Ms, asm=asm)


def _binnacle(fa):
    bn = Asm("int_binnacle", "Instrument binnacle", G, parent=fa, out=(0.7, 0, 0.7), info={
        "Location": "in front of the driver, above the steering column"})
    up = Vector(M_IP.col[1][:3])
    bot, top = IP_C + up * IP_V0, IP_C + up * IP_V1
    yL, yR = IP_C.y + IP_U0, IP_C.y + IP_U1                       # inner faces of the cheeks
    cheek = lib.fillet2d([(0.7885, 1.2255, 0.002), (0.862, 1.2255, 0.006), (0.8985, 1.400, 0.004), (0.890, HOOD_Z, 0.008), (0.795, HOOD_Z, 0.005),
                          (0.7885, 1.400, 0.003)], 0.0, n=5)
    cl = lib.prism("binnacle_cheek_L", cheek, "XZ", BIN_Y0, yL, mat="facia_black", bevel=0.0025, bevel_seg=2)
    cr = lib.prism("binnacle_cheek_R", cheek, "XZ", yR, BIN_Y1, mat="facia_black", bevel=0.0025, bevel_seg=2)
    # hood: roof plate, with the demister slot cut through
    roof = lib.prism("binnacle_roof", lib.fillet2d([(0.795, HOOD_Z - 0.006), (0.899, 1.3995), (0.8995, 1.4035), (0.890, HOOD_Z), (0.795, HOOD_Z)], 0.003), "XZ",
                     yL - 0.004, yR + 0.004, mat="facia_black", bevel=0.0015)
    lib.boolean_cut(roof, [lib.box("cut", 0.7955, 0.8125, -0.566, -0.374, 1.40, 1.43, bevel=0.0)])
    # soffit between the panel and the lip, with two rows of warm-air slots
    a, b = Vector((top.x + 0.0005, 0, top.z + 0.0015)), Vector((0.896, 0, 1.4005))
    un = (b - a).normalized()
    Ms = _frame(Vector((a.x, IP_C.y - 0.020, a.z)), (0, 1, 0), Vector((un.z, 0, -un.x)))
    L = (b - a).length
    hw = (yR - yL) / 2
    slots = [lib.rect2d(-0.115 + 0.0205 * i, -0.115 + 0.0205 * i + 0.013, v, v + 0.0026, 0.001) for i in range(12) for v in (0.022, 0.034)]
    sof = lib.prism("binnacle_soffit", lib.rect2d(-hw - 0.002, hw + 0.002, 0, L - 0.002), "XY", -0.0025, 0.0, holes=slots, mat="facia_black", bevel=0.0004,
                    bevel_seg=1)
    _T(sof, Ms)
    bn.add(sof)
    # ledge under the panel
    led = lib.prism("binnacle_ledge", [(0.800, 1.2255), (0.862, 1.2255), (0.8625, 1.2280), (bot.x + 0.001, bot.z - 0.0012), (0.800, bot.z - 0.0012)], "XZ",
                    yL - 0.002, yR + 0.002, mat="facia_black", bevel=0.0008, bevel_seg=1)
    # recess for the fan lever plate in the right cheek
    ez = Vector((0.0365, 0, 0.1745)).normalized()
    Mr = _frame(Vector((0.8725, (yR + BIN_Y1) / 2 + 0.001, 1.302)), (0, 1, 0), Vector((ez.z, 0, -ez.x)))
    lib.boolean_cut(cr, [_T(lib.prism("cut", lib.rect2d(-0.0125, 0.0125, -0.062, 0.062, 0.003), "XY", -0.030, 0.02), Mr)])
    lib.join("binnacle_cowl", [cl, cr, roof, led], asm=bn)
    _heads("binnacle_screws", [(0.850, BIN_Y1, z) for z in (1.245, 1.300, 1.355)], axis=(0, 1, 0), r=0.0045, h=0.0008, mat="steel_dark", asm=bn)
    fn = Asm("int_ip_fan_ctrl", "Heater distribution lever", G, parent=bn, out=(1, 0, 0.16), info={"Lever": "air to the windscreen or to the feet"})
    _lever_unit("fan", Mr, fn, -0.012)


# ----------------------------------------------------------------------------------------
# instrument panel
# ----------------------------------------------------------------------------------------
def _gauge(key, label, parent, u, v, r, depth, sweep, ticks, needle_at, info, labels=(), prints=None, zones=(), face_mat="dial_face",
           ink="decal_white", hands=None, needle_mat="needle_white", asm=None):
    """Round instrument let into the panel. ticks = (count, every n-th is long)."""
    a = Asm(key, label, G, parent=parent, out=(1, 0, 0.16), info=info)
    M = M_IP @ Matrix.Translation((u, v, 0))
    can = lib.lathe(key + "_can", [(0, -depth), (r * 0.86, -depth), (r * 0.90, -depth + 0.003), (r * 0.90, -0.012), (r - 0.0012, -0.010), (r - 0.0012, 0.0),
                                   (r - 0.0045, 0.0), (r - 0.0045, -0.0035), (0, -0.0035)], axis=(0, 0, 1), seg=48, mat="steel_dark", smooth=35)
    term = _heads(key + "_terminals", [(dx, 0.3 * r, -depth) for dx in (-0.4 * r, 0.4 * r)], axis=(0, 0, -1), r=0.0030, h=0.008, mat="brass")
    lh = lib.cyl(key + "_lamp", (0, -0.45 * r, -depth - 0.010), (0, -0.45 * r, -depth), 0.0055, seg=16, edge=0.001, mat="plastic_black")
    _T(lib.join(key + "_body", [can, term, lh], asm=a), M)
    bez = lib.lathe(key + "_bezel", [(r - 0.0030, -0.002), (r + 0.0002, -0.002), (r + 0.0002, 0.0004), (r + 0.0032, 0.0004), (r + 0.0032, 0.0040), (r + 0.0020, 0.0062),
                                     (r - 0.0012, 0.0062), (r - 0.0030, 0.0036)], axis=(0, 0, 1), seg=72, closed=True, mat="plastic_black", smooth=50, asm=a)
    _T(bez, M)
    rr = r - 0.0045
    face = lib.cyl(key + "_dial", (0, 0, -0.0034), (0, 0, -0.0024), rr, seg=64, mat=face_mat)
    a0, a1 = sweep
    n, big = ticks
    L = []
    for i in range(n):
        ang = math.radians(a0 + (a1 - a0) * i / (n - 1))
        r0 = rr * (0.78 if i % big == 0 else 0.86)
        L.append([(r0 * math.cos(ang), r0 * math.sin(ang)), (rr * 0.95 * math.cos(ang), rr * 0.95 * math.sin(ang))])
    zf = -0.0024
    extra = [_ink("m", L, w=r * 0.024, z0=zf, z1=zf + 0.00022, mat=ink)]
    for mt, c0, c1 in zones:
        extra.append(_ink("z", [[(rr * 0.90 * math.cos(math.radians(c0 + (c1 - c0) * j / 10)), rr * 0.90 * math.sin(math.radians(c0 + (c1 - c0) * j / 10)))
                                 for j in range(11)]], w=r * 0.075, z0=zf, z1=zf + 0.00016, mat=mt))
    for txt, tx, ty, ts, tm in labels:
        t = _text(key + "_txt", txt, ts, tm, 0.00012)
        t.data.transform(Matrix.Translation((tx, ty, zf + 0.0001)))
        extra.append(t)
    if prints:
        extra.append(_symbols("p", prints, r * 0.022, zf, zf + 0.00022, ink))
    if key.endswith("speedo"):                        # odometer and trip meter windows
        for y0, n_d, dg in ((-0.0165, 6, "041862"), (-0.0258, 4, "0327")):
            w = 0.0037
            extra.append(lib.box("odo", -n_d * w / 2 - 0.0007, n_d * w / 2 + 0.0007, y0 - 0.0033, y0 + 0.0033, zf - 0.0001, zf + 0.00012, mat="rocker_black", bevel=0.0))
            if n_d == 4:
                extra.append(lib.box("odo10", (n_d / 2 - 1) * w, n_d * w / 2 + 0.0004, y0 - 0.0031, y0 + 0.0031, zf, zf + 0.00018, mat="decal_white", bevel=0.0))
            for i, ch in enumerate(dg):
                t = _text("d", ch, 0.0052, "dial_face" if (n_d == 4 and i == 3) else "decal_white", 0.00012)
                t.data.transform(Matrix.Translation(((i - (n_d - 1) / 2) * w, y0, zf + 0.00022)))
                extra.append(t)
    _T(lib.join(key + "_face", [face] + extra, asm=a), M)
    if hands:                                         # clock
        obs = []
        for ang, ln, w, z in hands:
            h = _ink("h", [[(-0.12 * ln, 0), (ln, 0)]], w=w, z0=z, z1=z + 0.0004, mat="dial_face")
            h.data.transform(Matrix.Rotation(math.radians(ang), 4, "Z"))
            obs.append(h)
        obs.append(lib.cyl("hub", (0, 0, zf), (0, 0, 0.0006), 0.0022, seg=20, edge=0.0003, mat="dial_face"))
        _T(lib.join(key + "_hands", obs, asm=a), M)
        kn = lib.cyl(key + "_set_knob", (0, -r - 0.0005, 0.003), (0, -r - 0.0005, 0.009), 0.0026, seg=18, edge=0.0006, mat="plastic_black", asm=a)
        _T(kn, M)
    else:
        ang = math.radians(a0 + (a1 - a0) * needle_at)
        ln = rr * 0.86
        nd = lib.prism(key + "_needle_blade", [(-0.16 * ln, -0.0011), (ln, -0.0004), (ln, 0.0004), (-0.16 * ln, 0.0011)], "XY", 0.0002, 0.0008, mat=needle_mat)
        hub = lib.cyl(key + "_needle_hub", (0, 0, zf), (0, 0, 0.0018), max(0.0045, r * 0.13), seg=24, edge=0.0007, mat="plastic_black")
        nj = lib.join(key + "_needle", [nd, hub], asm=a)
        _T(nj, M @ Matrix.Rotation(ang, 4, "Z"))
    gl = lib.cyl(key + "_glass", (0, 0, 0.0026), (0, 0, 0.0036), r - 0.0028, seg=64, mat="glass", asm=a)
    _T(gl, M)
    return a


def _instrument_panel():
    ip = Asm("int_instrument_panel", "Instrument panel", G, out=(1, 0, 0.3), info={
        "Instruments": "clock, coolant temperature, fuel, speedometer",
        "Cluster": "warning lights below the gauges",
    })
    small = ((-0.1425, "clock"), (-0.0640, "temp"), (0.0130, "fuel"))
    rs, vs = 0.0335, 0.0270
    us, vsp, rsp = 0.0960, 0.0050, 0.0475
    su, sv, shw, shh = -0.0665, -0.0425, 0.1125, 0.0210          # warning strip
    holes = [lib.circle2d(u, vs, rs + 0.0004, 48) for u, _ in small] + [lib.circle2d(us, vsp, rsp + 0.0004, 64)]
    holes.append(lib.rect2d(su - shw + 0.010, su + shw - 0.010, sv - shh + 0.004, sv + shh - 0.004, 0.002))
    plate = lib.prism("ip_plate", lib.rect2d(IP_U0 + 0.0008, IP_U1 - 0.0008, IP_V0, IP_V1, 0.002), "XY", -0.0035, 0.0, holes=holes, mat="plastic_black",
                      bevel=0.0005, bevel_seg=1)
    lib.join("ip_panel", [_T(plate, M_IP)], asm=ip)
    _T(_heads("ip_side_screws", [(IP_U1 - 0.0060, IP_V0 + 0.006, 0), (IP_U0 + 0.0060, IP_V0 + 0.006, 0)], r=0.0032, h=0.0015, mat="steel_dark", asm=ip), M_IP)

    def dial(n, r, a0, da, txts, size, mat):
        return [(t, r * math.cos(math.radians(a0 + da * i)), r * math.sin(math.radians(a0 + da * i)), size, mat) for i, t in enumerate(txts)]

    nums = dial(8, 0.0265, 225, -270 / 7, [str(20 * i) for i in range(8)], 0.0084, "decal_white") + [("km/h", 0.0, 0.0125, 0.0055, "decal_white")]
    _gauge("int_ip_speedo", "Speedometer", ip, us, vsp, rsp, 0.055, (225, -45), (29, 4), 0.0,
           {"Drive": "flexible cable from the transfer box", "Scale": "0 to 140 km/h"}, labels=nums)
    ck = dial(4, 0.0185, 90, -90, ["12", "3", "6", "9"], 0.0072, "dial_face")
    _gauge("int_ip_clock", "Clock", ip, small[0][0], vs, rs, 0.035, (90, -240), (12, 3), 0, {"Type": "analogue"}, labels=ck, face_mat="clock_face", ink="dial_face",
           hands=((90 - 305, 0.0150, 0.0018, -0.0014), (90 - 60, 0.0215, 0.0013, -0.0006)))
    _gauge("int_ip_temp", "Coolant temperature gauge", ip, small[1][0], vs, rs, 0.040, (205, -25), (3, 1), 0.10, {"Sender": "in the cylinder head"},
           prints=[("temp", 0, -0.0140, 0.0052)], zones=[("decal_white", 180, 60), ("decal_red", 12, -25)])
    _gauge("int_ip_fuel", "Fuel gauge", ip, small[2][0], vs, rs, 0.040, (205, -25), (5, 2), 0.62, {"Sender": "float type, in the fuel tank"},
           prints=[("pump", 0, -0.0140, 0.0050)], labels=[("0", -0.0150, -0.0032, 0.0066, "decal_white"), ("1", 0.0150, -0.0032, 0.0066, "decal_white")],
           zones=[("decal_red", 205, 182)])

    # warning lamp strip: plain dark face, white symbols, unlit ------------------------------------
    wl = Asm("int_ip_warning", "Warning light strip", G, parent=ip, out=(1, 0, 0.16), info={"Fixing": "two screws"})
    Mw = M_IP @ Matrix.Translation((su, sv, 0))
    body = lib.prism("warning_strip", lib.rect2d(-shw, shw, -shh, shh, 0.0015), "XY", 0.0002, 0.0032, mat="rocker_black", bevel=0.0006)
    mod = lib.box("warning_module", -shw + 0.014, shw - 0.014, -shh + 0.006, shh - 0.006, -0.022, 0.0004, mat="plastic_grey", bevel=0.001)
    _T(lib.join("warning_strip", [body, mod], asm=wl), Mw)
    row1 = ("trailer", "left", "main", "coil", "battery", "right", "hazard", "rearheat")
    items = [(k, -0.0840 + 0.0240 * i, 0.0082, 0.0062) for i, k in enumerate(row1)]
    items += [(k, x, -0.0092, 0.0062) for k, x in (("rearfog", -0.0840), ("side", -0.0600), ("brake", -0.0360), ("oil", 0.0120), ("park", 0.0360), ("difflock", 0.0600))]
    _symbols("warning_symbols", items, 0.0009, 0.0031, 0.0035, M=Mw, asm=wl)
    _cross_heads("warning_strip_screws", [(s * (shw - 0.0075), 0, 0.0032) for s in (-1, 1)], r=0.0045, h=0.0022, M=Mw, asm=wl)

    # printed scales beside the two heater levers ------------------------------------------------------
    sc = Asm("int_ip_scales", "Heater control scales", G, parent=ip, out=(1, 0, 0.16))
    hu = -0.1935
    sp = lib.prism("scale_heat", lib.rect2d(hu - 0.0085, hu + 0.0085, -0.066, 0.061, 0.001), "XY", 0.0002, 0.0010, mat="dial_face", bevel=0.0)
    tap = lambda u, w0, w1, v0, v1: [(u - w0, v0), (u + w0, v0), (u + w1, v1), (u - w1, v1)]
    obs = [sp,
           _ink("c", polys=[tap(hu - 0.0035, 0.0010, 0.0024, -0.002, 0.040)], z0=0.0010, z1=0.0013, mat="decal_blue"),
           _ink("c2", polys=[tap(hu + 0.0035, 0.0009, 0.0021, -0.002, 0.040)], z0=0.0010, z1=0.0013, mat="decal_white"),
           _ink("h", polys=[tap(hu - 0.0035, 0.0024, 0.0010, -0.062, -0.008)], z0=0.0010, z1=0.0013, mat="decal_red"),
           _ink("h2", polys=[tap(hu + 0.0035, 0.0021, 0.0009, -0.062, -0.008)], z0=0.0010, z1=0.0013, mat="decal_white"),
           _symbols("s", [("washwipe", hu, 0.0510, 0.0056)], 0.0008, 0.0010, 0.0014)]
    _T(lib.join("scale_heat", obs, asm=sc), M_IP)
    fu = IP_U1 - 0.0085
    obs = [lib.prism("scale_fan", lib.rect2d(fu - 0.0070, fu + 0.0070, -0.056, 0.061, 0.001), "XY", 0.0002, 0.0010, mat="dial_face", bevel=0.0),
           _ink("f", [_circ(fu, 0.0530, 0.0030)], [tap(fu, 0.0008 + 0.0005 * i, 0.0011 + 0.0005 * i, 0.034 - 0.0135 * i, 0.044 - 0.0135 * i) for i in range(6)],
                w=0.0008, z0=0.0010, z1=0.0013),
           _symbols("s", [("fan", fu, -0.0480, 0.0050)], 0.0008, 0.0010, 0.0014)]
    _T(lib.join("scale_fan", obs, asm=sc), M_IP)


# ----------------------------------------------------------------------------------------
# steering wheel and column
# ----------------------------------------------------------------------------------------
def _steering():
    # column ---------------------------------------------------------------------------------
    co = Asm("int_steering_column", "Steering column", G, out=tuple(COL_A * 0.8 + Vector((0, 0, 0.3))),
             info={"Construction": "shaft in a tube, two-piece cowl",
                   "Switches": "two column stalks, ignition lock"})
    s_tube = COL_LEN - 0.074
    _T(lib.cyl("column_tube", (0, 0, 0.0045), (0, 0, s_tube), 0.021, seg=32, edge=0.002, mat="paint_chassis", asm=co), M_COL)
    shaft = lib.cyl("column_shaft_bar", (0, 0, s_tube - 0.01), (0, 0, COL_LEN - 0.0372), 0.010, seg=20, edge=0.001, mat="steel")
    spl = lib.cyl("column_shaft_thread", (0, 0, COL_LEN - 0.0374), (0, 0, COL_LEN - 0.0262), 0.007, seg=16, mat="steel")
    _T(lib.join("column_shaft", [shaft, spl], asm=co), M_COL)
    # flange on the bulkhead and the top support clamp
    fl = lib.prism("column_flange", lib.fillet2d([(COL_B.y - 0.042, 0.930), (COL_B.y + 0.042, 0.930), (COL_B.y + 0.042, 1.052), (COL_B.y - 0.042, 1.052)], 0.012),
                   "YZ", X_BH, X_BH + 0.004, holes=[[(COL_B.y + 0.026 * math.cos(a), 0.9865 + 0.033 * math.sin(a)) for a in (2 * math.pi * i / 32 for i in range(32))]],
                   mat="steel_dark", bevel=0.001)
    sl = _T(lib.ring("column_seal", (0, 0, 0.026), (0, 0, 0.040), 0.031, 0.0212, seg=28, mat="rubber"), M_COL)
    lib.join("column_bulkhead_plate", [fl, sl], asm=co)
    _heads("column_flange_bolts", [(X_BH + 0.004, COL_B.y + sy * 0.032, zz) for sy in (-1, 1) for zz in (0.942, 1.040)], axis=(1, 0, 0), r=0.0065, h=0.005,
           hexa=True, asm=co)
    s_c = 0.150
    clamp = _T(lib.ring("column_clamp_ring", (0, 0, s_c - 0.012), (0, 0, s_c + 0.012), 0.0245, 0.0212, seg=32, mat="paint_chassis"), M_COL)
    pc = COL_B + COL_A * s_c
    stay = lib.prism("column_clamp_stay", [(pc.x - 0.014, pc.z + 0.021), (pc.x + 0.010, pc.z + 0.034), (X_BH + 0.006, pc.z + 0.110), (X_BH + 0.0002, pc.z + 0.110),
                                           (X_BH + 0.0002, pc.z + 0.080)], "XZ", COL_B.y - 0.016, COL_B.y + 0.016, mat="paint_chassis", bevel=0.001)
    lib.join("column_top_support", [clamp, stay], asm=co)

    # cowl: flat-sided halves ----------------------------------------------------------------------
    sh = Asm("int_column_shroud", "Column cowl", G, parent=co, out=(0, 0, 0.3), info={"Construction": "upper and lower halves, screwed together"})
    e = Vector(M_COL.col[1][:3])
    s0, s1 = 0.262, COL_LEN - 0.072

    def half(s, hw, hu, hl, sign):
        h = hu if sign > 0 else hl
        c = 0.013 if sign > 0 else 0.018
        th = 0.0028
        o = [(hw, 0.0), (hw - 0.001, h - c), (hw - c, h), (-hw + c, h), (-hw + 0.001, h - c), (-hw, 0.0)]
        k = [(hw - th, 0.0), (hw - th - 0.001, h - c - th * 0.4), (hw - c - th * 0.4, h - th), (-hw + c + th * 0.4, h - th), (-hw + th + 0.001, h - c - th * 0.4), (-hw + th, 0.0)]
        return [(x, sign * y, s) for x, y in o + k[::-1]]
    st = ((s0, 0.036, 0.030, 0.034), (0.330, 0.040, 0.034, 0.042), (0.3305, 0.045, 0.038, 0.047), (0.392, 0.048, 0.043, 0.053), (0.3925, 0.052, 0.046, 0.057),
          (s1, 0.052, 0.046, 0.057))
    halves = {}
    p0, p1 = Vector((-0.036, -0.012, 0.424)), Vector((-0.078, -0.022, 0.448))          # ignition barrel
    for nm, label, sign, out in (("upper", "Column cowl, upper half", 1, e), ("lower", "Column cowl, lower half", -1, -e)):
        ha = Asm(f"int_column_shroud_{nm}", label, G, parent=sh, out=tuple(out))
        ob = lib.loft(f"shroud_{nm}", [half(*q, sign) for q in st], mat="plastic_black", smooth=25, bevel=0.0016, bevel_seg=2)
        cut = []
        if sign > 0:
            cut = [lib.box("cut", sx * 0.030, sx * 0.080, 0.010, 0.032, s1 - 0.034, s1 - 0.012, bevel=0.0) for sx in (-1, 1)]
        else:
            cut = [lib.cyl("cut", p0, p1, 0.0170, seg=28)]
        lib.boolean_cut(ob, cut)
        ha.add(_T(ob, M_COL))
        halves[nm] = ha
    _T(_heads("shroud_screws", [(sx * 0.026, -0.0565, s) for sx in (-1, 1) for s in (0.405, 0.455)], axis=(0, -1, 0), r=0.0042, h=0.0018, mat="steel_dark",
              asm=halves["lower"]), M_COL)

    # stalks: flat paddles with printed symbols ------------------------------------------------------
    sw = Asm("int_column_stalks", "Column stalk switches", G, parent=co, out=(0, 0, 0.3), info={
        "Left Stalk": "direction indicators, headlamps, horn", "Right Stalk": "wiper and washer"})
    s_st = s1 - 0.023
    for sx, nm, syms in ((-1, "L", ("arrows", "main", "horn")), (1, "R", ("washwipe", "fan"))):
        base = lib.box("b", sx * 0.022, sx * 0.047, 0.0125, 0.0295, s_st - 0.009, s_st + 0.009, mat="plastic_black", bevel=0.002)
        pts = [(sx * 0.040, 0.021, s_st), (sx * 0.085, 0.022, s_st + 0.006), (sx * 0.112, 0.023, s_st + 0.013), (sx * 0.186, 0.024, s_st + 0.020)]
        arm = _sweep("a", pts, lambda u: 0.013 + 0.009 * _smooth01((u - 0.35) / 0.25), lambda u: 0.0115 - 0.0030 * _smooth01((u - 0.35) / 0.25), wdir=(0, 1, 0),
                     fillet=0.02, ell=0, mat="plastic_black", bevel=0.0022)
        ob = lib.join(f"stalk_{nm}", [base, arm], asm=sw)
        _T(ob, M_COL)
        d = (Vector(pts[3]) - Vector(pts[2])).normalized()
        n = d.cross(Vector((0, 1, 0)))
        if n.z < 0:
            n = -n
        c = Vector(pts[2]).lerp(Vector(pts[3]), 0.55) + n * 0.0043
        Ms = _frame(c, (1, 0, 0), n)
        k = len(syms)
        ob = _symbols(f"stalk_{nm}_symbols", [(q, (i - (k - 1) / 2) * 0.0195, 0.0, 0.0062) for i, q in enumerate(syms)], 0.0009, -0.0002, 0.0002, M=M_COL @ Ms, asm=sw)

    # ignition lock and the second lock in its square grey plate -----------------------------------------
    ig = Asm("int_ignition_lock", "Ignition and steering lock", G, parent=co, out=(0, -0.7, 0.3), info={"Functions": "ignition, starter, steering shaft lock"})
    dd = (p1 - p0).normalized()
    _T(lib.cyl("ignition_barrel", p0 - dd * 0.004, p1, 0.0150, seg=32, edge=0.0015, mat="plastic_black", asm=ig), M_COL)
    clp = _T(lib.ring("ignition_clamp", (0, 0, 0.404), (0, 0, 0.440), 0.0265, 0.0212, seg=32, mat="alu"), M_COL)
    ig.add(clp)
    _T(lib.lathe("ignition_face", [(0.0035, 0.0), (0.0125, 0.0), (0.0125, 0.003), (0.0105, 0.0042), (0.0035, 0.0036)], origin=p1, axis=dd, seg=32, closed=True, mat="chrome",
                 asm=ig), M_COL)
    side = dd.cross(Vector((0, 1, 0))).normalized()
    kb = _sweep("k", [p1 - dd * 0.002, p1 + dd * 0.018], 0.0065, 0.0020, wdir=(0, 1, 0), mat="steel")
    kh = _sweep("h", [p1 + dd * 0.016, p1 + dd * 0.022, p1 + dd * 0.036, p1 + dd * 0.041], lambda u: 0.014 + 0.012 * math.sin(math.pi * min(1, max(0, u * 0.9 + 0.1))), 0.0060,
                wdir=(0, 1, 0), mat="plastic_black", bevel=0.0018)
    _T(lib.join("ignition_key", [kb, kh], asm=ig), M_COL)
    q = lib.box("lock_plate", -0.108, -0.053, -0.079, -0.026, 0.372, 0.404, mat="plastic_grey", bevel=0.0035, bevel_seg=3)
    arm = lib.box("lock_plate_arm", -0.0545, -0.0445, -0.052, -0.028, 0.376, 0.398, mat="plastic_grey", bevel=0.001)
    _T(lib.join("lock_plate", [q, arm], asm=ig), M_COL)
    c2 = Vector((-0.0805, -0.0525, 0.404))
    lk = lib.lathe("l", [(0, 0), (0.0125, 0), (0.0125, 0.0022), (0.0112, 0.0032), (0.0088, 0.0032), (0.0084, 0.0022), (0, 0.0022)], origin=c2, axis=(0, 0, 1), seg=36, mat="chrome")
    sl = lib.box("s", c2.x - 0.0008, c2.x + 0.0008, c2.y - 0.0048, c2.y + 0.0048, c2.z + 0.0018, c2.z + 0.0025, mat="dial_face", bevel=0.0)
    _T(lib.join("lock_cylinder", [lk, sl], asm=ig), M_COL)

    # steering wheel -------------------------------------------------------------------------
    wh = Asm("int_steering_wheel", "Steering wheel", G, out=tuple(COL_A), info={
        "Type": "two wide spokes under a padded centre", "Fixing": "splined to the shaft, single nut"})
    Rr, rr = 0.196, 0.0150
    prof = [(Rr + rr * math.cos(2 * math.pi * k / 20), 1.12 * rr * math.sin(2 * math.pi * k / 20)) for k in range(20)]
    rim = lib.lathe("wheel_rim", prof, axis=(0, 0, 1), seg=112, closed=True, mat="plastic_black", smooth=60)
    xs = [0.0, 0.03, 0.06, 0.085, 0.102, 0.114, 0.124, 0.133, 0.141, 0.148, 0.154, 0.161, 0.169, 0.177, 0.184, 0.1895, 0.1925]
    bot = lambda x: (-0.099 - 0.005 * _smooth01(x / 0.10) - 0.034 * max(0.0, (x - 0.100) / 0.048) ** 2) if x < 0.148 else -math.sqrt(max(0.0, Rr * Rr - x * x)) - 0.003
    topv = lambda x: -0.014 - 0.020 * _smooth01((x - 0.075) / 0.035) + 0.012 * _smooth01((x - 0.12) / 0.07)
    secs = []
    for x in [-v for v in xs[:0:-1]] + xs:
        ax = abs(x)
        t, b = topv(ax), bot(ax)
        if t - b < 0.006:
            b = t - 0.006
        zc = -0.0375 + 0.0375 * _smooth01((ax - 0.104) / 0.080)
        hd = 0.0135 - 0.0015 * _smooth01((ax - 0.05) / 0.12)
        hh = (t - b) / 2
        sec = []
        for k in range(28):
            a = 2 * math.pi * k / 28
            ca, sa = math.cos(a), math.sin(a)
            p = 2 / 4.5
            sec.append((x, (t + b) / 2 + hh * math.copysign(abs(ca) ** p, ca), zc + hd * math.copysign(abs(sa) ** p, sa)))
        secs.append(sec)
    sp = lib.loft("wheel_spokes", secs, mat="plastic_black", smooth=60)
    boss = lib.lathe("wheel_boss", [(0.0102, -0.070), (0.036, -0.070), (0.046, -0.062), (0.058, -0.038), (0.055, -0.0275), (0.019, -0.0275), (0.019, -0.0372), (0.0102, -0.0372)],
                     axis=(0, 0, 1), seg=40, closed=True, mat="plastic_black")
    _T(lib.join("wheel_rim", [rim, sp, boss], asm=wh), M_WHEEL)
    nut = lib.ring("wheel_nut", (0, 0, -0.0372), (0, 0, -0.0282), 0.0135, 0.0071, seg=6, mat="zinc", asm=wh)
    _T(nut, M_WHEEL)
    pad = Asm("int_steering_wheel_pad", "Steering wheel centre pad", G, parent=wh, out=tuple(COL_A), info={"Purpose": "padded centre, covers the wheel nut"})

    def pdef(p):
        k = (p.y + 0.004) / 0.090                      # -0.5 bottom .. 0.5 top
        q = Vector((p.x * (1.0 - 0.30 * _smooth01(k + 0.5)), p.y, p.z))
        q.y -= 0.010 * (p.x / 0.115) ** 2 * (k + 0.5)
        q.z -= 0.010 * (p.x / 0.115) ** 2 * min(1.0, max(0.0, (p.z + 0.0225) / 0.052))
        return q
    _pad("wheel_pad", 0.226, 0.092, 0.052, 0.020, M=M_WHEEL, mat="facia_black", crown=0.006, k=6, n=(12, 6, 2), offset=(0, 0.0125, -0.0225), deform=pdef, asm=pad)
    tx = [_text("t1", "LAND", 0.0085, "facia_black", 0.0008), _text("t2", "ROVER", 0.0085, "facia_black", 0.0008)]
    tx[0].data.transform(Matrix.Translation((-0.006, 0.0320, 0.0338)))
    tx[1].data.transform(Matrix.Translation((0.004, 0.0238, 0.0345)))
    _T(lib.join("wheel_pad_emboss", tx, asm=pad), M_WHEEL)


# ----------------------------------------------------------------------------------------
# seat belts
# ----------------------------------------------------------------------------------------
def _buckle(key, M, asm):
    body = lib.box(key + "_case", -0.023, 0.023, -0.011, 0.011, 0.0, 0.060, mat="plastic_black", bevel=0.004)
    btn = lib.box(key + "_button", -0.0165, 0.0165, -0.0078, 0.0078, 0.050, 0.0622, mat="button_red", bevel=0.0015)
    return _T(lib.join(key, [body, btn], asm=asm), M)


def _belts_front():
    for sy, sn, nm in ((-1, "L", "Driver's"), (1, "R", "Front passenger")):
        a = Asm(f"int_belt_F{sn}", f"{nm} seat belt", G, out=(0.4, sy * 0.9, 0.2), info={
            "Type": "three-point, inertia reel",
            "Buckle": "on a stalk beside the seat base",
        })
        k = f"belt_F{sn}"
        # reel on its bracket on top of the wheel box, straight below the pillar loop
        xr, yr = 1.632, sy * 0.707
        reel = Asm(f"int_belt_F{sn}_reel", "Inertia reel", G, parent=a, out=(1, 0, 0))
        zb = 1.0005
        brk = [lib.box("b", xr - 0.030, xr + 0.040, yr - 0.036, yr + 0.036, zb, zb + 0.003, mat="zinc", bevel=0.0008),
               lib.box("b", xr - 0.030, xr + 0.040, yr + sy * 0.033 - 0.0015, yr + sy * 0.033 + 0.0015, zb, zb + 0.068, mat="zinc", bevel=0.0008)]
        lib.join(k + "_reel_bracket", brk, asm=reel)
        case = lib.box(k + "_reel_case", xr - 0.027, xr + 0.027, yr - sy * 0.030, yr + sy * 0.031, zb + 0.0035, zb + 0.062, mat="plastic_black", bevel=0.007, bevel_seg=3)
        guide = lib.box("g", xr - 0.0265, xr + 0.0265, yr - 0.006, yr + 0.006, zb + 0.060, zb + 0.070, mat="plastic_black", bevel=0.002)
        cap = lib.cyl("c", (xr, yr - sy * 0.029, zb + 0.031), (xr, yr - sy * 0.036, zb + 0.031), 0.021, seg=32, edge=0.002, mat="plastic_black")
        lib.join(k + "_reel", [case, guide, cap], asm=reel)
        _heads(k + "_reel_bolt", [(xr + 0.0345, yr, zb + 0.003)], r=0.0075, h=0.005, hexa=True, asm=reel)
        # webbing: reel -> loop on the B-post -> lower anchor on the seat box
        yl = sy * 0.6900
        loop_c = Vector((1.600, yl, 1.585))
        run_a = _sweep(k + "_web_a", [(xr, yr, zb + 0.066), (xr, sy * 0.7045, 1.23), (1.603, yl + sy * 0.0035, 1.5785)], 0.046, 0.0014, wdir=(1, 0, 0), mat="webbing")
        over = _sweep("o", [(1.603, yl + sy * 0.0035, 1.5780), (1.602, yl + sy * 0.0030, 1.5835), (1.600, yl, 1.5862), (1.598, yl - sy * 0.0030, 1.5835), (1.597, yl - sy * 0.0035, 1.5780)],
                      0.046, 0.0014, wdir=(1, 0, 0), mat="webbing")
        run_b = _sweep(k + "_web_b", [(1.597, yl - sy * 0.0035, 1.5785), (1.5355, sy * 0.700, 1.215), (1.5035, sy * 0.732, 0.992), (1.4965, sy * 0.738, 0.9575)],
                       0.046, 0.0014, wdir=(1, 0, 0), fillet=0.03, mat="webbing")
        lib.join(k + "_webbing", [run_a, over, run_b], asm=a)
        ring = lib.prism(k + "_dloop_ring", lib.fillet2d([(-0.036, -0.014, 0.008), (0.036, -0.014, 0.008), (0.024, 0.026, 0.012), (-0.024, 0.026, 0.012)], 0.0), "XZ", -0.0014, 0.0014,
                         holes=[lib.fillet2d([(-0.0265, -0.0065), (0.0265, -0.0065), (0.0245, 0.0045), (-0.0245, 0.0045)], 0.003)], mat="steel", bevel=0.0008)
        ring.data.transform(Matrix.Translation(loop_c))
        bolt = lib.cyl("bt", (loop_c.x, yl - sy * 0.002, loop_c.z + 0.015), (loop_c.x, yl + sy * 0.0125, loop_c.z + 0.015), 0.0075, seg=20, mat="zinc")
        cap = lib.cyl(k + "_dloop_cap", (loop_c.x, yl - sy * 0.0014, loop_c.z + 0.015), (loop_c.x, yl - sy * 0.012, loop_c.z + 0.015), 0.0135, seg=28, edge=0.004, mat="plastic_black")
        lib.join(k + "_dloop", [ring, cap, bolt], asm=a)
        # tongue resting on the shoulder run
        p, q = Vector((1.5355, sy * 0.700, 1.215)), Vector((1.597, sy * 0.690, 1.5785))
        d = (q - p).normalized()
        c = p + d * 0.170
        inb = Vector((0, -sy, 0))
        ts = _sweep(k + "_tongue_sleeve", [c - d * 0.017, c + d * 0.017], 0.060, 0.010, wdir=(1, 0, 0), mat="plastic_black", bevel=0.003)
        tg = _sweep(k + "_tongue_plate", [c + inb * 0.0065 - d * 0.012, c + inb * 0.0085 - d * 0.052], 0.026, 0.0024, wdir=(1, 0, 0), mat="steel", bevel=0.0008)
        lib.join(k + "_tongue", [ts, tg], asm=a)
        an = lib.box(k + "_anchor_plate", 1.471, 1.518, sy * 0.722, sy * 0.758, SB_Z1 + 0.0002, SB_Z1 + 0.0042, mat="zinc", bevel=0.001)
        ab = _heads(k + "_anchor_bolt", [(1.484, sy * 0.750, SB_Z1 + 0.0042)], r=0.0085, h=0.006, hexa=True)
        lib.join(k + "_anchor", [an, ab], asm=a)
        # buckle on a stalk, inboard of the seat
        bk = Asm(f"int_belt_F{sn}_buckle", "Belt buckle", G, parent=a, out=(0, -sy * 0.5, 1))
        yb = sy * 0.1435
        lib.tube(k + "_buckle_stalk", [(1.500, yb, SB_Z1 + 0.009), (1.478, yb, 1.010), (1.452, yb, 1.066)], 0.0065, seg=12, fillet=0.03, mat="plastic_black", asm=bk)
        lib.box(k + "_buckle_foot", 1.486, 1.516, yb - 0.010, yb + 0.010, SB_Z1 + 0.0002, SB_Z1 + 0.0032, mat="zinc", asm=bk, bevel=0.0008)
        _heads(k + "_buckle_bolt", [(1.501, yb, SB_Z1 + 0.0032)], r=0.0085, h=0.0065, hexa=True, asm=bk)
        d = Vector((-0.40, 0, 0.92)).normalized()
        _buckle(k + "_buckle", _frame(Vector((1.455, yb, 1.060)), (1, 0, 0), d), bk)


# ----------------------------------------------------------------------------------------
# load area: inward-facing benches and lap belts
# ----------------------------------------------------------------------------------------
def _slab(name, L, W, T, M, asm, seam=0.007):
    """Square-edged vinyl cushion with a welted top and bottom edge."""
    b = _pad(name, L, W, T, 0.010, crown=0.007, k=4, n=(14, 6, 2), mat="vinyl_grey")
    obs = [b]
    for z in (seam, T - seam):
        obs.append(lib.tube("w", [p for p in _loop_pts(L / 2 - 0.0006, W / 2 - 0.0006, 0.010, z)], 0.0020, seg=8, cap=False, mat="vinyl_grey"))
    return _T(lib.join(name, obs, asm=asm), M)


def _rear():
    x0, x1 = 1.905, 2.850
    xc = (x0 + x1) / 2
    ZB = 1.000                                                    # top of the wheel boxes
    for sy, sn, nm in ((-1, "L", "left"), (1, "R", "right")):
        b = Asm(f"int_bench_{sn}", f"Inward-facing rear bench seat, {nm}", G, out=(0, -sy * 0.7, 0.7), info={
            "Location": "on the wheel box, facing the centre of the body",
            "Seats": "2", "Folding": "the cushion tips up, held by a strap"})
        k = f"bench_{sn}"
        fr = Asm(f"int_bench_{sn}_frame", "Bench seat frame", G, parent=b, out=(0, 0, -1))
        ya, yb = 0.448, 0.708                                     # cushion, inner and outer edge
        zc = 1.052                                                # underside of the cushion
        # anchorage channels riveted across the wheel box
        for i, xx in enumerate((x0 + 0.085, x1 - 0.085)):
            ch = [(xx - 0.021, ZB + 0.0003), (xx - 0.021, ZB + 0.022), (xx + 0.021, ZB + 0.022), (xx + 0.021, ZB + 0.0003), (xx + 0.0185, ZB + 0.0003), (xx + 0.0185, ZB + 0.0195),
                  (xx - 0.0185, ZB + 0.0195), (xx - 0.0185, ZB + 0.0003)]
            p, q = sorted((sy * 0.482, sy * 0.752))
            lib.prism(f"{k}_anchorage_{i}", ch, "XZ", p, q, mat="paint_chassis", asm=fr, bevel=0.0006, bevel_seg=1)
            _heads(f"{k}_anchor_bolts_{i}", [(xx, sy * y, ZB + 0.022) for y in (0.520, 0.690)], r=0.0055, h=0.004, hexa=True, asm=fr)
        # cushion pan and its folded edge, resting on the channels
        obs = [lib.box("p", x0 + 0.006, x1 - 0.006, sy * (ya + 0.006), sy * (yb - 0.006), zc - 0.0035, zc - 0.0005, mat="paint_chassis", bevel=0.001)]
        for i, xx in enumerate((x0 + 0.085, x1 - 0.085)):
            obs.append(lib.box("r", xx - 0.014, xx + 0.014, sy * 0.490, sy * 0.700, ZB + 0.0265, zc - 0.003, mat="paint_chassis", bevel=0.002))
        lib.join(k + "_pan", obs, asm=fr)
        # back posts with the hinge pins of the cushion
        for i, xx in enumerate((x0 - 0.006, x1 + 0.006)):
            s = -1 if i == 0 else 1
            foot = lib.box("f", xx - 0.0025 * 1, xx + 0.0025, sy * 0.690, sy * 0.752, ZB + 0.0003, ZB + 0.030, mat="paint_chassis", bevel=0.0008)
            tie = lib.box("t", min(xx, xx - s * 0.075), max(xx, xx - s * 0.075), sy * 0.722, sy * 0.750, ZB + 0.0225, ZB + 0.0255, mat="paint_chassis", bevel=0.0008)
            post = lib.prism("q", lib.fillet2d([(sy * 0.722, ZB + 0.006), (sy * 0.752, ZB + 0.006), (sy * 0.7615, 1.262), (sy * 0.7375, 1.262), (sy * 0.7255, 1.135), (sy * 0.716, 1.062)],
                                               0.006), "YZ", xx - 0.0025, xx + 0.0025, mat="paint_chassis", bevel=0.0008)
            lib.join(f"{k}_post_{i}", [post, foot, tie], asm=fr)
            lib.cyl(f"{k}_pin_{i}", (xx - s * 0.012, sy * 0.7375, 1.098), (xx + s * 0.010, sy * 0.7375, 1.098), 0.0050, seg=20, edge=0.001, mat="zinc", asm=fr)
            lib.cyl(f"{k}_pin_washer_{i}", (xx + s * 0.0027, sy * 0.7375, 1.098), (xx + s * 0.0045, sy * 0.7375, 1.098), 0.0095, seg=24, mat="zinc", asm=fr)
        board = lib.box(k + "_backboard", x0 + 0.004, x1 - 0.004, sy * 0.7590, sy * 0.7625, 1.150, 1.284, mat="paint_chassis", asm=fr, bevel=0.0015)
        # fold-up support strap hanging from the pan
        lib.join(k + "_strap", [_sweep("s", [(xc - 0.20, sy * 0.486, zc - 0.005), (xc - 0.202, sy * 0.452, zc - 0.022), (xc - 0.206, sy * 0.4445, 0.965), (xc - 0.212, sy * 0.4475, 0.905)],
                                        0.022, 0.0016, wdir=(1, 0, 0), fillet=0.02, mat="webbing"),
                                lib.box("h", xc - 0.225, xc - 0.199, sy * 0.4445, sy * 0.4495, 0.890, 0.910, mat="steel_dark", bevel=0.0015)], asm=fr)
        cu = Asm(f"int_bench_{sn}_cushion", "Bench seat cushion", G, parent=b, out=(0, 0, 1), info={"Trim": "vinyl"})
        _slab(k + "_cushion", x1 - x0, yb - ya, 0.062, Matrix.Translation((xc, sy * (ya + yb) / 2, zc)), cu)
        bk = Asm(f"int_bench_{sn}_back", "Bench seat backrest", G, parent=b, out=(0, -sy, 0.4), info={"Trim": "vinyl"})
        t = math.radians(2.0)
        Mb = _frame((xc, sy * 0.7565, 1.211), (1, 0, 0), (0, -sy * math.cos(t), math.sin(t) * 1.0))
        _slab(k + "_back_pad", x1 - x0, 0.158, 0.046, Mb, bk)
        # hook and strap that holds the folded seat, on top of the squab
        hk = _sweep("s", [(xc, sy * 0.7605, 1.270), (xc, sy * 0.7570, 1.2925), (xc, sy * 0.742, 1.2985), (xc, sy * 0.728, 1.2965)], 0.022, 0.0016, wdir=(1, 0, 0), fillet=0.008, mat="webbing")
        hc = lib.tube("h", [(xc - 0.009, sy * 0.729, 1.2975), (xc - 0.009, sy * 0.712, 1.2965), (xc - 0.009, sy * 0.7065, 1.289), (xc + 0.009, sy * 0.7065, 1.289),
                            (xc + 0.009, sy * 0.712, 1.2965), (xc + 0.009, sy * 0.729, 1.2975)], 0.0016, seg=8, fillet=0.004, mat="zinc")
        lib.join(k + "_hook_strap", [hk, hc], asm=bk)

        # two lap belts per bench: from the gap behind the cushion, laid across it
        for i, xs in enumerate((x0 + 0.245, x1 - 0.245)):
            la = Asm(f"int_belt_R{sn}{i + 1}", f"Rear lap belt, {nm} bench, seat {i + 1}", G, out=(0, -sy * 0.5, 1), info={"Type": "lap, two-point"})
            kk = f"belt_R{sn}{i + 1}"
            zt = zc + 0.062 + 0.0075
            yo, ym = sy * 0.7155, sy * 0.590
            webs = [_sweep(f"{kk}_web_{j}", [(xs + sx * 0.185, sy * 0.7165, ZB + 0.030), (xs + sx * 0.185, yo, zt - 0.004), (xs + sx * 0.183, sy * 0.7125, zt + 0.0045), (xs + sx * 0.170, sy * 0.688, zt + 0.0035),
                                             (xs + sx * 0.052, ym, zt + 0.0025)], 0.040, 0.0014, ndir=(0, -sy * 0.35, 1), fillet=0.012, mat="webbing")
                    for j, sx in enumerate((-1, 1))]
            lib.join(kk + "_webbing", webs, asm=la)
            Mk = _frame(Vector((xs + 0.052, ym, zt + 0.0125)), (0, 1, 0), Vector((-1, 0, 0.0)))
            _buckle(kk + "_buckle", Mk, la)
            lib.box(kk + "_tongue", xs - 0.052, xs - 0.006, ym - 0.013, ym + 0.013, zt + 0.0095, zt + 0.0120, mat="steel", asm=la, bevel=0.0008)
            lib.box(kk + "_adjuster", xs - 0.070, xs - 0.046, ym - 0.024, ym + 0.024, zt + 0.0015, zt + 0.0115, mat="plastic_black", asm=la, bevel=0.0025)
            pl = []
            for sx in (-1, 1):
                xa = xs + sx * 0.185
                pl.append(lib.box("a", xa - 0.022, xa + 0.022, sy * 0.7125, sy * 0.7205, ZB + 0.0003, ZB + 0.034, mat="zinc", bevel=0.001))
                pl.append(_heads("ab", [(xa, sy * 0.7125, ZB + 0.014)], axis=(0, -sy, 0), r=0.0085, h=0.006, hexa=True))
            lib.join(kk + "_anchors", pl, asm=la)


# ----------------------------------------------------------------------------------------
def build():
    _floor()
    _tunnel()
    _seat_base()
    _handbrake()
    for nm in ("seatbox_carcass", "seatbox_front_L", "hb_bracket"):      # the brake cable goes in here (transmission.py)
        lib.boolean_cut(bpy.data.objects[nm], [lib.cyl("cut", (0.990, -0.120, 0.9195), (1.012, -0.120, 0.9175), 0.0068, seg=24)])
    _pedals()
    _seats()
    _cubby()
    _facia()
    _instrument_panel()
    _steering()
    _belts_front()
    _rear()
    _mats()
