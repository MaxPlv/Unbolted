"""Land Rover 300Tdi diesel engine with internals (IPC p.132-171).

Factory handedness (IPC p.133, 140, 171, 301 and photos of 1998 cars): manifolds, turbocharger,
starter and alternator on the car's LEFT (-Y); injection pump, injectors, oil filter, vacuum
pump, lift pump, cyclone breather and power steering pump on the RIGHT (+Y).

The code below is written in a DESIGN frame, a mirror image of the car: crank axis along X at
Y = 0, Z = Z_CRANK, front toward -X, manifolds on +Y and injection pump on -Y.  build() turns
every part over at the end (Y -> -Y), so in this file "+Y" means the car's LEFT side.  Points of
spec.py are in car coordinates and come in through _d().  Lettering is made mirrored (text_on)
so that it reads correctly on the car.
"""
import math

import bmesh
import bpy
from mathutils import Vector, Matrix

from . import lib, mats, spec as S
from .lib import Asm

MIRROR = True          # the design frame is always turned over (ancillaries.py reads this)


def _d(p):
    """Car coordinates (spec.py) -> design frame of this module."""
    return (p[0], -p[1], p[2])


G = "powertrain"

mats.PALETTE.setdefault("eng_acoustic", dict(color=(0.022, 0.022, 0.023), roughness=0.62,
                                             bump=(0.08, 700)))
mats.PALETTE.setdefault("eng_badge_green", dict(color=(0.012, 0.115, 0.045), roughness=0.35, coat=0.5))
mats.PALETTE.setdefault("eng_cap_yellow", dict(color=(0.83, 0.62, 0.045), roughness=0.42))
mats.PALETTE.setdefault("eng_hot_iron", dict(color=(0.070, 0.042, 0.033), metallic=0.35,
                                             roughness=0.82, bump=(0.35, 220)))
mats.PALETTE.setdefault("eng_fan_black", dict(color=(0.018, 0.018, 0.019), roughness=0.5))
mats.PALETTE.setdefault("eng_braid_black", dict(color=(0.022, 0.022, 0.023), roughness=0.85))
mats.PALETTE.setdefault("eng_braid_strand", dict(color=(0.42, 0.42, 0.40), roughness=0.6))
mats.PALETTE.setdefault("eng_gasket", dict(color=(0.11, 0.08, 0.06), roughness=0.75))
mats.PALETTE.setdefault("eng_friction", dict(color=(0.17, 0.14, 0.11), roughness=0.9,
                                             bump=(0.2, 400)))
mats.PALETTE.setdefault("eng_nylon", dict(color=(0.80, 0.76, 0.62), roughness=0.5))
mats.PALETTE.setdefault("eng_forged", dict(color=(0.34, 0.34, 0.35), metallic=1.0,
                                           roughness=0.52, bump=(0.2, 150)))
mats.PALETTE.setdefault("eng_filter", dict(color=(0.86, 0.86, 0.83), roughness=0.4, coat=0.4))
mats.PALETTE.setdefault("eng_passivated", dict(color=(0.72, 0.60, 0.30), metallic=1.0,
                                               roughness=0.42))
mats.PALETTE.setdefault("eng_bore", dict(color=(0.004, 0.004, 0.004), roughness=1.0))
mats.PALETTE.setdefault("eng_bearing", dict(color=(0.55, 0.56, 0.55), metallic=1.0,
                                            roughness=0.35))

# ---------------------------------------------------------------------------
# hard points
# ---------------------------------------------------------------------------
ZC = S.Z_CRANK
XF = -0.125                     # front face of the block / head
XR = 0.408                      # rear face of the block (adaptor plate fills to 0.42)
Z_DECK = 0.965
Z_HEAD0 = 0.967
Z_FLOOR = 1.035                 # floor of the valve-gear well in the head
Z_HEAD1 = 1.060                 # rocker cover joint face
Z_RC = 1.118                    # top of the rocker cover body
CYL = [-0.045, 0.070, 0.185, 0.300]
MAINS = [-0.1025, 0.0125, 0.1275, 0.2425, 0.3575]
CRANK_R = 0.0485                # half the 97 mm stroke
ROD_L = 0.175
BORE_R = 0.04525
UP = [1, -1, -1, 1]             # pistons 1 and 4 at TDC, 2 and 3 at BDC
CAM_Y, CAM_Z = -0.085, ZC + 0.135
VX = [c + s * 0.027 for c in CYL for s in (-1, 1)]       # valve / pushrod stations
VTYPE = ["E", "I", "I", "E", "E", "I", "I", "E"]
VALVE_Y = 0.010
SHAFT_Y, SHAFT_Z = -0.030, 1.092                          # rocker shaft
PUSH_Y = -0.066
HEAD_YL, HEAD_YR = -0.118, 0.105

# timing drive (Y, Z, r)
T_CRANK = (0.0, ZC, 0.027)
T_CAM = (CAM_Y, CAM_Z, 0.054)
T_PUMP = (-0.200, ZC + 0.205, 0.054)
T_TENS = (0.012, 0.780, 0.025)
T_IDLER = (-0.140, 0.745, 0.025)
X_TB0, X_TB1 = -0.195, -0.168      # timing belt
X_CASE = -0.155                    # joint between inner case and outer cover
X_COVER = -0.212                   # front face of the outer cover

# auxiliary (serpentine) drive (Y, Z, r): crank -> alternator -> water pump -> tensioner (back of
# the belt) -> fan -> power steering pump; positions read off IPC p.143 and the photos
A_CRANK = (0.0, ZC, 0.078)
A_ALT = (0.200, 0.790, 0.030)
A_WP = (0.082, 0.955, 0.050)
A_TENS = (-0.008, 1.000, 0.028)
A_FAN = (-0.028, 0.905, 0.058)
A_PAS = (-0.232, 0.692, 0.055)
X_AB0, X_AB1 = -0.276, -0.252      # belt

# injectors: 25 deg to the vertical, through the head beside the rocker cover (IPC p.154, photos)
INJ_AX = Vector((0.0, -math.sin(math.radians(25)), math.cos(math.radians(25))))
INJ_L = 0.145
GP_AX = Vector((0, -0.97, 0.243))
XFILL = -0.065                     # oil filler
XBR = 0.020                        # breather stub of the rocker cover
XCY, YCY = 0.1275, -0.1500         # cyclone breather
P_BREATHER_AC = (0.430, 0.285, 1.030)   # branch of the air-cleaner hose (car coordinates; ancillaries.py)


def INJ_B(c):
    """Nozzle end of the injector of the cylinder at x = c."""
    return Vector((c, -0.042, 0.955))


def GP_B(c):
    return Vector((c + 0.040, HEAD_YL + 0.035, 0.984))


# turbocharger
# The compressor inlet is at S.P_TURBO_AIR_IN facing rearward (the air-cleaner hose comes
# round the back of the engine); the shaft runs forward and 30 deg nose-down so that the
# turbine clears the intercooler hose leaving S.P_TURBO_AIR_OUT.
TB_M = (Matrix.Translation(Vector(_d(S.P_TURBO_AIR_IN)) + Vector((-0.030, 0.004, -0.008)))
        @ Matrix.Rotation(math.radians(-30), 4, "Y") @ Matrix.Rotation(math.pi, 4, "Z"))
TB_R = 0.040                       # volute centre-line radius
TB_XC, TB_XB, TB_XT0, TB_XT = 0.035, 0.056, 0.096, 0.115   # stations along the shaft
TB_TAIL = 0.056                    # turbine inlet flange, distance from the shaft toward the engine


def TW(x, y, z):
    """Turbo design frame -> world."""
    return TB_M @ Vector((x, y, z))


# ---------------------------------------------------------------------------
# small modelling helpers
# ---------------------------------------------------------------------------
def xcyl(name, x0, x1, y, z, r, **kw):
    return lib.cyl(name, (x0, y, z), (x1, y, z), r, **kw)


def xlathe(name, prof, x, y, z, **kw):
    """prof = [(r, dx), ...] revolved about the X axis through (y, z); dx from x."""
    return lib.lathe(name, prof, origin=(x, y, z), axis=(1, 0, 0), **kw)


def zlathe(name, prof, x, y, z, **kw):
    return lib.lathe(name, prof, origin=(x, y, z), axis=(0, 0, 1), **kw)


def _rot_to(axis):
    a = Vector(axis).normalized()
    if a.z < -0.9999:
        return Matrix.Rotation(math.pi, 4, "X")
    return Vector((0, 0, 1)).rotation_difference(a).to_matrix().to_4x4()


def hexes(name, pts, axis, r=0.0065, h=0.006, washer=0.0, **kw):
    """Hex heads / nuts at arbitrary points, standing on the point along `axis`."""
    bm = bmesh.new()
    q = _rot_to(axis)
    for p in pts:
        M = Matrix.Translation(Vector(p)) @ q
        z0 = 0.0
        if washer > 0:
            res = bmesh.ops.create_cone(bm, cap_ends=True, segments=14, radius1=washer,
                                        radius2=washer, depth=0.0016)
            bmesh.ops.transform(bm, matrix=M @ Matrix.Translation((0, 0, 0.0008)),
                                verts=res["verts"])
            z0 = 0.0016
        res = bmesh.ops.create_cone(bm, cap_ends=True, segments=6, radius1=r, radius2=r,
                                    depth=h)
        bmesh.ops.transform(bm, matrix=M @ Matrix.Translation((0, 0, z0 + h / 2)),
                            verts=res["verts"])
    kw.setdefault("mat", "zinc")
    kw.setdefault("smooth", None)
    return lib.obj_from_bm(name, bm, **kw)


def hull(circles, extra=(), n=28):
    """Convex hull (CCW) of circles [(u, v, r)] and extra points."""
    pts = [(round(p[0], 6), round(p[1], 6)) for p in extra]
    for (cu, cv, r) in circles:
        for k in range(n):
            a = 2 * math.pi * k / n
            pts.append((round(cu + r * math.cos(a), 6), round(cv + r * math.sin(a), 6)))
    pts = sorted(set(pts))

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lo, up = [], []
    for p in pts:
        while len(lo) >= 2 and cross(lo[-2], lo[-1], p) <= 1e-12:
            lo.pop()
        lo.append(p)
    for p in reversed(pts):
        while len(up) >= 2 and cross(up[-2], up[-1], p) <= 1e-12:
            up.pop()
        up.append(p)
    return lo[:-1] + up[:-1]


def along(poly, n, inset=0.0, start=0.0):
    """n points evenly spaced along a closed CCW polygon, moved inward by `inset`."""
    P = [Vector(p) for p in poly]
    N = len(P)
    L = [(P[(i + 1) % N] - P[i]).length for i in range(N)]
    tot = sum(L)
    out = []
    for k in range(n):
        d = ((start + k / n) % 1.0) * tot
        i = 0
        while d > L[i] and i < N - 1:
            d -= L[i]
            i += 1
        a, b = P[i], P[(i + 1) % N]
        u = (b - a).normalized()
        p = a + u * d
        out.append((p.x - u.y * inset, p.y + u.x * inset))
    return out


def gear(cu, cv, r_root, r_tip, n, phase=0.0):
    pts = []
    for k in range(n):
        for f, r in ((0.0, r_root), (0.22, r_root), (0.34, r_tip), (0.66, r_tip),
                     (0.78, r_root)):
            a = phase + 2 * math.pi * (k + f) / n
            pts.append((cu + r * math.cos(a), cv + r * math.sin(a)))
    return pts


def belt_path(pulleys, t, step=0.004):
    """Inner face of a belt running CCW (in the Y-Z plane) round pulleys [(y, z, r, s)];
    s = +1: wrapped on the inside of the loop, s = -1: back-side idler."""
    n = len(pulleys)
    eff = [(Vector((y, z)), (r if s > 0 else r + t), s) for (y, z, r, s) in pulleys]
    tang = []
    for i in range(n):
        c1, r1, s1 = eff[i]
        c2, r2, s2 = eff[(i + 1) % n]
        d = c2 - c1
        R1, R2 = s1 * r1, s2 * r2
        a = math.atan2(d.y, d.x) - math.acos(max(-1.0, min(1.0, (R1 - R2) / d.length)))
        nv = Vector((math.cos(a), math.sin(a)))
        tang.append((c1 + R1 * nv, c2 + R2 * nv))
    pts = []
    for i in range(n):
        c, r, s = eff[i]
        pin, pout = tang[i - 1][1], tang[i][0]
        a0 = math.atan2(pin.y - c.y, pin.x - c.x)
        a1 = math.atan2(pout.y - c.y, pout.x - c.x)
        da = a1 - a0
        if s > 0:
            while da < 0:
                da += 2 * math.pi
        else:
            while da > 0:
                da -= 2 * math.pi
        m = max(2, int(abs(da) * r / step))
        for k in range(m + 1):
            aa = a0 + da * k / m
            pts.append(Vector((c.x + r * math.cos(aa), c.y + r * math.sin(aa))))
    return pts


def resample(P, ds, mult=1):
    N = len(P)
    seg = [(P[(i + 1) % N] - P[i]).length for i in range(N)]
    tot = sum(seg)
    m = max(8, int(round(tot / ds)))
    m -= m % mult
    out, i, acc = [], 0, 0.0
    for k in range(m):
        d = tot * k / m
        while acc + seg[i] < d and i < N - 1:
            acc += seg[i]
            i += 1
        f = (d - acc) / seg[i] if seg[i] > 1e-12 else 0.0
        out.append(P[i].lerp(P[(i + 1) % N], min(max(f, 0.0), 1.0)))
    return out


def belt(name, pulleys, x0, x1, t=0.0045, teeth=0.0, pitch=0.0095, ribs=0, **kw):
    pts = belt_path(pulleys, t)
    pts = resample(pts, pitch / 4, 4) if teeth > 0 else resample(pts, 0.004)
    N = len(pts)
    bm = bmesh.new()
    # cross-section (x, offset along the outward normal); ribbed inside for a poly-V belt
    if ribs:
        w = (x1 - x0) / ribs
        sec = [(x1, t), (x0, t), (x0, 0.0015)]
        for i in range(ribs):
            sec += [(x0 + w * (i + 0.5), 0.0), (x0 + w * (i + 1), 0.0015)]
    else:
        sec = [(x1, t), (x0, t), (x0, 0.0), (x1, 0.0)]
    rings = []
    for k in range(N):
        u = (pts[(k + 1) % N] - pts[k - 1]).normalized()
        nrm = Vector((u.y, -u.x))
        tooth = -teeth if (teeth > 0 and (k % 4) in (0, 1)) else 0.0
        ring = []
        for (x, o) in sec:
            oo = o + (tooth if o < t * 0.5 else 0.0)
            p = pts[k] + nrm * oo
            ring.append(bm.verts.new((x, p.x, p.y)))
        rings.append(ring)
    m = len(sec)
    for k in range(N):
        A, B = rings[k], rings[(k + 1) % N]
        for j in range(m):
            bm.faces.new((A[j], A[(j + 1) % m], B[(j + 1) % m], B[j]))
    kw.setdefault("mat", "rubber")
    kw.setdefault("smooth", 30)
    return lib.obj_from_bm(name, bm, **kw)


def vpulley(name, x0, x1, y, z, r, ribs=6, hub_r=0.018, bore=0.0, web=0.006, **kw):
    """Poly-V pulley: grooved rim + web + hub, revolved about X."""
    w = x1 - x0
    lip = 0.002
    prof = [(r + 0.003, 0.0), (r + 0.003, lip)]
    gw = (w - 2 * lip) / ribs
    for i in range(ribs):
        xa = lip + i * gw
        prof += [(r, xa), (r - 0.0028, xa + gw / 2)]
    prof += [(r, w - lip), (r + 0.003, w - lip), (r + 0.003, w)]
    ri, xm = r - 0.009, w * 0.55
    prof += [(ri, w), (ri, xm + web / 2), (hub_r, xm + web / 2), (hub_r, w), (bore, w),
             (bore, 0.0), (hub_r, 0.0), (hub_r, xm - web / 2), (ri, xm - web / 2), (ri, 0.0)]
    kw.setdefault("mat", "steel_dark")
    kw.setdefault("seg", 48)
    return xlathe(name, prof, x0, y, z, closed=True, **kw)


def volute(name, x, cy, cz, R, r0, r1, a0, sweep, tail=(), n=44, seg=16, **kw):
    """Snail: a tube spiralling in the Y-Z plane at X = x; the tube radius grows from r0
    to r1 over `sweep` degrees (negative = clockwise) and continues through `tail`."""
    pts, rs = [], []
    for k in range(n + 1):
        f = k / n
        a = math.radians(a0 + sweep * f)
        rr = r0 + (r1 - r0) * f
        Rk = R - (r1 - rr) * 0.6
        pts.append((x, cy + Rk * math.cos(a), cz + Rk * math.sin(a)))
        rs.append(rr)
    for p in tail:
        pts.append(p)
        rs.append(r1)
    return lib.tube(name, pts, rs, seg=seg, **kw)


def rrect_xz(x0, x1, z0, z1, y, r=0.006, n=3):
    return [(u, y, v) for (u, v) in lib.rect2d(x0, x1, z0, z1, r, n)]


def dup(ob, name, d, asm=None):
    new = ob.copy()
    new.data = ob.data.copy()
    new.name = name
    new.data.transform(Matrix.Translation(Vector(d)))
    lib.get_col("Defender").objects.link(new)
    if asm is not None:
        asm.add(new)
    return new


def text_bm(body, size, depth):
    """Raised lettering as a bmesh lying in the XY plane, centred on the origin."""
    cu = bpy.data.curves.new("eng_txt", "FONT")
    cu.body = body
    cu.size = size
    cu.extrude = depth / 2
    cu.align_x = "CENTER"
    cu.align_y = "CENTER"
    ob = bpy.data.objects.new("eng_txt", cu)
    bpy.context.scene.collection.objects.link(ob)
    dg = bpy.context.evaluated_depsgraph_get()
    dg.update()
    me = bpy.data.meshes.new_from_object(ob.evaluated_get(dg))
    bpy.data.objects.remove(ob)
    bpy.data.curves.remove(cu)
    bm = bmesh.new()
    bm.from_mesh(me)
    bpy.data.meshes.remove(me)
    return bm


def bore(p, axis, r, **kw):
    """Dark disc that reads as the open bore of a pipe end at p (axis points outward)."""
    a = Vector(axis).normalized()
    p = Vector(p)
    kw.setdefault("mat", "eng_bore")
    return lib.cyl("bore", p - a * 0.002, p + a * 0.0006, r, seg=20, **kw)


def J(name, obs, asm):
    return lib.join(name, [o for o in obs if o is not None], asm=asm)


# ---------------------------------------------------------------------------
# cylinder block, main caps, camshaft, tappets
# ---------------------------------------------------------------------------
def _block(E):
    B = Asm("eng_block", "Cylinder block", G, parent=E, info={
        "Material": "cast iron",
        "Cylinders": "4 in line, 90.47 mm bore",
        "Camshaft": "in the block, push-rod valve gear",
    })
    prof = lib.fillet2d([(-0.118, Z_DECK, 0), (-0.128, 0.915), (-0.128, 0.775),
                         (-0.112, 0.725), (-0.108, 0.638, 0), (0.108, 0.638, 0),
                         (0.108, 0.765), (0.090, 0.805), (0.090, Z_DECK, 0)], r=0.012, n=4)
    blk = lib.prism("eng_block_casting", prof, "YZ", XF, XR, mat="paint_engine", bevel=0.0025)
    cut = []
    for c in CYL:
        cut.append(lib.cyl("c", (c, 0, 0.775), (c, 0, Z_DECK + 0.01), BORE_R, seg=40))
    chamber = [(-0.094, 0.60), (0.094, 0.60)] + lib.arc2d(0, ZC, 0.096, 12, 168, 18)
    for i in range(4):
        cut.append(lib.prism("c", chamber, "YZ", MAINS[i] + 0.014, MAINS[i + 1] - 0.014,
                             bevel=0))
    cut.append(lib.box("c", MAINS[0] - 0.014, MAINS[4] + 0.014, -0.094, 0.094, 0.60, ZC,
                       bevel=0))
    cut.append(xcyl("c", XF - 0.01, XR + 0.01, 0, ZC, 0.0336, seg=40))
    cut.append(xcyl("c", MAINS[4] + 0.0135, XR + 0.01, 0, ZC, 0.050, seg=40))
    cut.append(xcyl("c", XF - 0.01, XR - 0.02, CAM_Y, CAM_Z, 0.0255, seg=32))
    for x in VX:
        cut.append(lib.cyl("c", (x, CAM_Y, CAM_Z), (x, CAM_Y, Z_DECK + 0.01), 0.0135, seg=20))
    lib.boolean_cut(blk, cut)
    B.add(blk)

    d = []
    # sump flange with the crankcase opening
    d.append(lib.prism("d", lib.rect2d(XF, XR, -0.118, 0.118, 0.008), "XY", 0.638, 0.648,
                       holes=[lib.rect2d(MAINS[0] - 0.014, MAINS[4] + 0.014, -0.094, 0.094)],
                       mat="paint_engine", bevel=0.002))
    for sy in (-1, 1):
        y0 = 0.108
        # triangulated stiffening ribs on the skirt (IPC p.135)
        for i in range(4):
            xa, xb = MAINS[i], MAINS[i + 1]
            for (p, q) in (((xa, 0.650), (xb, 0.725)), ((xb, 0.650), (xa, 0.725))):
                d.append(lib.tube("d", [(p[0], sy * y0, p[1]), (q[0], sy * y0, q[1])], 0.006,
                                  seg=8, mat="paint_engine"))
        for m in MAINS:
            d.append(lib.box("d", m - 0.007, m + 0.007, sy * 0.104, sy * 0.117, 0.648, 0.740,
                             mat="paint_engine", bevel=0.003))
        d.append(lib.box("d", XF, XR, sy * 0.104, sy * 0.114, 0.722, 0.738,
                         mat="paint_engine", bevel=0.004))
    # manifold side: jacket ribs + core plugs
    for m in MAINS[1:4]:
        d.append(lib.box("d", m - 0.006, m + 0.006, 0.084, 0.098, 0.800, 0.960,
                         mat="paint_engine", bevel=0.003))
    d.append(lib.box("d", XF, XR, 0.084, 0.096, 0.945, Z_DECK, mat="paint_engine", bevel=0.003))
    for cx in CYL:
        d.append(lib.ring("d", (cx, 0.089, 0.870), (cx, 0.0915, 0.870), 0.0205, 0.017, mat="paint_engine"))
    # camshaft side: gallery, tappet chest bulges
    d.append(xcyl("d", XF + 0.004, XR - 0.004, -0.126, 0.752, 0.011, mat="paint_engine", seg=16))
    for m in MAINS[1:4]:
        d.append(lib.box("d", m - 0.006, m + 0.006, -0.136, -0.122, 0.775, 0.960,
                         mat="paint_engine", bevel=0.003))
    d.append(lib.box("d", XF, XR, -0.134, -0.122, 0.945, Z_DECK, mat="paint_engine", bevel=0.003))
    # engine mounting bosses
    for sy in (-1, 1):
        d.append(lib.box("d", 0.045, 0.135, sy * 0.100, sy * 0.112, 0.660, 0.770,
                         mat="paint_engine", bevel=0.004))
    J("eng_block_details", d, B)
    plugs = [lib.lathe("p", [(0.0, 0.0), (0.017, 0.0), (0.017, 0.0010), (0.0150, 0.0012), (0.0140, -0.0010), (0.0, -0.0010)], origin=(c, 0.0905, 0.870),
                       axis=(0, 1, 0), seg=28, mat="steel") for c in CYL]
    J("eng_block_core_plugs", plugs, B)

    # main bearing caps -------------------------------------------------------
    MC = Asm("eng_main_caps", "Main bearing caps", G, parent=B, out=(0, 0, -1),
             info={"Quantity": "5", "Fixing": "2 bolts each"})
    cap = ([(-0.062, ZC), (-0.0336, ZC)] + lib.arc2d(0, ZC, 0.0336, 180, 360, 16)[1:-1]
           + [(0.0336, ZC), (0.062, ZC), (0.062, ZC - 0.050), (-0.062, ZC - 0.050)])
    for i, m in enumerate(MAINS):
        lib.prism(f"eng_main_cap_{i + 1}", cap, "YZ", m - 0.013, m + 0.013, mat="cast_iron",
                  asm=MC, bevel=0.003)
        hexes(f"eng_main_cap_bolts_{i + 1}", [(m, -0.049, ZC - 0.050), (m, 0.049, ZC - 0.050)],
              (0, 0, -1), r=0.0085, h=0.008, washer=0.011, mat="steel_dark", asm=MC)
        lib.ring(f"eng_main_bearing_{i + 1}", (m - 0.012, 0, ZC), (m + 0.012, 0, ZC), 0.0336,
                 0.0318, mat="eng_bearing", asm=MC, seg=40)

    # camshaft ----------------------------------------------------------------
    CM = Asm("eng_camshaft", "Camshaft", G, parent=B, out=(-1, 0, 0), info={
        "Location": "in the cylinder block",
        "Lobes": "8",
        "Drive": "toothed belt from the crankshaft",
    })
    p = [xcyl("c", X_TB0 - 0.004, XR - 0.03, CAM_Y, CAM_Z, 0.0125, mat="steel", seg=20)]
    for m in (MAINS[0], MAINS[1], MAINS[3], MAINS[4]):
        p.append(xcyl("c", m - 0.012, m + 0.012, CAM_Y, CAM_Z, 0.0235, mat="steel_brushed",
                      seg=32, edge=0.001))
    phases = [225, 315, 270, 180, 20, 200, 235, 315]
    for x, ph in zip(VX, phases):
        lobe = []
        for k in range(28):
            a = 2 * math.pi * k / 28
            r = 0.0165 + 0.0062 * max(0.0, math.cos(a - math.radians(ph))) ** 1.6
            lobe.append((CAM_Y + r * math.cos(a), CAM_Z + r * math.sin(a)))
        p.append(lib.prism("c", lobe, "YZ", x - 0.007, x + 0.007, mat="steel_brushed",
                           bevel=0.0008))
    p.append(lib.prism("c", gear(CAM_Y, CAM_Z, 0.0175, 0.0205, 14), "YZ", MAINS[2] - 0.011,
                       MAINS[2] + 0.011, mat="steel", bevel=0))
    J("eng_camshaft_shaft", p, CM)

    # tappets (roller followers in guides) -----------------------------------
    TP = Asm("eng_tappets", "Tappets (cam followers)", G, parent=B, out=(0, 0, 1), info={
        "Quantity": "8",
        "Type": "roller, in guides",
    })
    for i, x in enumerate(VX):
        a = lib.cyl("t", (x, CAM_Y, CAM_Z + 0.030), (x, CAM_Y, CAM_Z + 0.066), 0.0128,
                    mat="steel", seg=20, edge=0.0015)
        b = xcyl("t", x - 0.006, x + 0.006, CAM_Y, CAM_Z + 0.0245, 0.0078, mat="steel_brushed",
                 seg=16)
        J(f"eng_tappet_{i + 1}", [a, b], TP)
    return B


# ---------------------------------------------------------------------------
# crankshaft, pistons, connecting rods
# ---------------------------------------------------------------------------
def _crank(E):
    C = Asm("eng_crankshaft", "Crankshaft", G, parent=E, out=(0, 0, -1), info={
        "Bearings": "5 main journals",
        "Stroke": "97 mm",
        "Firing Order": "1-3-4-2",
    })
    p = []
    for m in MAINS:
        p.append(xcyl("k", m - 0.0145, m + 0.0145, 0, ZC, 0.0316, mat="steel_brushed", seg=40))
    for c, up in zip(CYL, UP):
        zp = ZC + up * CRANK_R
        p.append(xcyl("k", c - 0.0165, c + 0.0165, 0, zp, 0.0245, mat="steel_brushed", seg=36))
        opp = -90 if up > 0 else 90
        arc = lib.arc2d(0, ZC, 0.072, opp - 58, opp + 58, 16)
        web = hull([(0, zp, 0.032), (0, ZC, 0.041)], extra=arc)
        i = CYL.index(c)
        for (x0, x1) in ((MAINS[i] + 0.0150, c - 0.0160), (c + 0.0160, MAINS[i + 1] - 0.0150)):
            p.append(lib.prism("k", web, "YZ", x0, x1, mat="eng_forged", bevel=0.0025))
    # nose (timing sprocket, oil pump drive, pulley) and rear flange
    C_parts = p
    nose = lib.lathe("k", [(0.0225, 0), (0.0225, 0.055), (0.019, 0.058), (0.019, 0.150),
                           (0.017, 0.152), (0.017, 0.158)], origin=(MAINS[0] - 0.014, 0, ZC),
                     axis=(-1, 0, 0), seg=28, mat="steel")
    C_parts.append(nose)
    C_parts.append(xlathe("k", [(0.0316, 0), (0.046, 0.002), (0.046, 0.050), (0.044, 0.052)],
                          MAINS[4] + 0.0145, 0, ZC, mat="steel_brushed", seg=40))
    J("eng_crankshaft_forging", C_parts, C)
    return C


def _rod_outline(zb, zs, rb=0.032, rs=0.021, W=0.040, upper=True):
    """Con-rod in the Y-Z plane: big end centre (0, zb), small end centre (0, zs)."""
    ri = 0.0246
    if upper:
        a = math.degrees(math.asin(0.016 / rb))
        b = math.degrees(math.asin(0.011 / rs))
        pts = [(W, zb - 0.0), (W, zb + 0.012)]
        pts += lib.arc2d(0, zb, rb, 25, 90 - a, 6)
        pts += lib.arc2d(0, zs, rs, -90 + b, 270 - b, 20)
        pts += lib.arc2d(0, zb, rb, 90 + a, 155, 6)
        pts += [(-W, zb + 0.012), (-W, zb), (-ri, zb)]
        pts += lib.arc2d(0, zb, ri, 180, 0, 16)[1:-1]
        pts += [(ri, zb)]
        return pts
    pts = [(W, zb), (ri, zb)]
    pts += lib.arc2d(0, zb, ri, 0, -180, 16)[1:-1]
    pts += [(-ri, zb), (-W, zb), (-W, zb - 0.012)]
    pts += lib.arc2d(0, zb, rb, 205, 335, 12)
    pts += [(W, zb - 0.012)]
    return pts


def _pistons(E):
    crown = 0.0505           # gudgeon pin centre -> crown
    C = crown
    prof = [(0.0, C - 0.013), (0.010, C - 0.016), (0.019, C - 0.014), (0.0235, C - 0.006),
            (0.0245, C), (0.0432, C), (0.0448, C - 0.0016), (0.0448, C - 0.0065),
            (0.0418, C - 0.0065), (0.0418, C - 0.009), (0.0448, C - 0.009),
            (0.0448, C - 0.0125), (0.0418, C - 0.0125), (0.0418, C - 0.015),
            (0.0448, C - 0.015), (0.0448, C - 0.0195), (0.0418, C - 0.0195),
            (0.0418, C - 0.0235), (0.0448, C - 0.0235), (0.0448, -0.036), (0.0405, -0.036),
            (0.0405, C - 0.028), (0.0, C - 0.028)]
    rings = [(C - 0.009, C - 0.0065), (C - 0.015, C - 0.0125), (C - 0.0235, C - 0.0195)]
    master = None
    for n, (c, up) in enumerate(zip(CYL, UP), start=1):
        zb = ZC + up * CRANK_R          # crank pin
        zs = zb + ROD_L                 # gudgeon pin
        P = Asm(f"eng_piston_{n}", f"Piston and connecting rod, No. {n}", G, parent=E, out=(0, 0, 1), info={
            "Bore": "90.47 mm",
            "Combustion Chamber": "bowl in the piston crown",
            "Injection": "direct",
        })
        if master is None:
            body = zlathe("pb", prof, c, 0, zs, seg=48, mat="alu")
            lib.boolean_cut(body, [lib.cyl("c", (c, -0.06, zs), (c, 0.06, zs), 0.0152, seg=28)])
            bosses = [lib.ring("pb", (c, sy * 0.020, zs), (c, sy * 0.0405, zs), 0.0215, 0.0152,
                               mat="alu", seg=28) for sy in (-1, 1)]
            master = J(f"eng_piston_{n}_body", [body] + bosses, P)
            mz = zs
        else:
            ob = dup(master, f"eng_piston_{n}_body", (c - CYL[0], 0, zs - mz), asm=P)
        for k, (h0, h1) in enumerate(rings):
            lib.ring(f"eng_piston_{n}_ring_{k + 1}", (c, 0, zs + h0 + 0.0002),
                     (c, 0, zs + h1 - 0.0002), BORE_R - 0.0001, 0.0420,
                     mat="steel_dark" if k < 2 else "steel", asm=P, seg=48)
        lib.ring(f"eng_piston_{n}_pin", (c, -0.037, zs), (c, 0.037, zs), 0.0150, 0.0085,
                 mat="steel_brushed", asm=P, seg=28)
        R = Asm(f"eng_conrod_{n}", f"Connecting rod, No. {n}", G, parent=P, out=(0, 0, -1), info={
            "Section": "I-section, forged steel",
            "Big End": "split, 2 bolts",
        })
        rod = lib.prism("r", _rod_outline(zb, zs), "YZ", c - 0.013, c + 0.013,
                        holes=[lib.circle2d(0, zs, 0.0151, 24)], mat="eng_forged", bevel=0.002)
        # I-beam recess suggested by a raised rib on both faces
        webs = [lib.box("r", c + sx * 0.013 - 0.0015, c + sx * 0.013 + 0.0015, -0.004, 0.004,
                        zb + 0.040, zs - 0.026, mat="eng_forged", bevel=0.001)
                for sx in (-1, 1)]
        J(f"eng_conrod_{n}_rod", [rod] + webs, R)
        lib.prism(f"eng_conrod_{n}_cap", _rod_outline(zb, zs, upper=False), "YZ", c - 0.013,
                  c + 0.013, mat="eng_forged", bevel=0.002, asm=R)
        hexes(f"eng_conrod_{n}_nuts", [(c, -0.0335, zb - 0.012), (c, 0.0335, zb - 0.012)],
              (0, 0, -1), r=0.0058, h=0.006, mat="steel_dark", asm=R)
        lib.ring(f"eng_conrod_{n}_bearing", (c - 0.0125, 0, zb), (c + 0.0125, 0, zb), 0.0247,
                 0.0246 - 0.0002, mat="eng_bearing", asm=R, seg=36)


# ---------------------------------------------------------------------------
# sump, oil pick-up, dipstick
# ---------------------------------------------------------------------------
def _sump(E):
    SP = Asm("eng_sump", "Sump", G, parent=E, out=(0, 0, -1), info={
        "Material": "pressed steel",
        "Shape": "deep rear well, shallow at front",
    })
    x0, x1 = XF, 0.406
    outer = lib.fillet2d([(x0, 0.635, 0), (x1, 0.635, 0), (x1, 0.475, 0.03), (0.228, 0.475, 0.03),
                          (0.218, 0.592, 0.015), (x0, 0.592, 0.02)], n=5)
    inner = lib.fillet2d([(x0 + 0.003, 0.645, 0), (x1 - 0.003, 0.645, 0),
                          (x1 - 0.003, 0.478, 0.027), (0.231, 0.478, 0.027),
                          (0.221, 0.595, 0.012), (x0 + 0.003, 0.595, 0.017)], n=5)
    pan = lib.prism("s", outer, "XZ", -0.105, 0.105, mat="paint_engine", bevel=0.008,
                    bevel_seg=3)
    lib.boolean_cut(pan, [lib.prism("c", inner, "XZ", -0.102, 0.102, bevel=0)])
    fl = lib.prism("s", lib.rect2d(x0, x1, -0.117, 0.117, 0.008), "XY", 0.632, 0.638,
                   holes=[lib.rect2d(x0 + 0.006, x1 - 0.006, -0.100, 0.100, 0.004)],
                   mat="paint_engine", bevel=0.001)
    J("eng_sump_pan", [pan, fl], SP)
    pts = []
    for k in range(9):
        x = x0 + 0.02 + (x1 - x0 - 0.04) * k / 8
        pts += [(x, -0.111, 0.632), (x, 0.111, 0.632)]
    for y in (-0.06, 0.0, 0.06):
        pts += [(x0 + 0.006, y, 0.632), (x1 - 0.006, y, 0.632)]
    hexes("eng_sump_bolts", pts, (0, 0, -1), r=0.005, h=0.004, asm=SP)
    lib.cyl("eng_sump_drain_plug", (0.330, -0.105, 0.492), (0.330, -0.117, 0.492), 0.011,
            seg=6, mat="zinc", asm=SP, smooth=None)

    OP = Asm("eng_oil_pickup", "Oil pick-up pipe and strainer", G, parent=E, out=(0, 0, -1), info={
        "Purpose": "feeds sump oil to the oil pump",
    })
    zlathe("eng_oil_strainer", [(0.0, 0.0), (0.036, 0.0), (0.040, 0.004), (0.040, 0.012),
                                (0.014, 0.024), (0.0, 0.024)], 0.315, 0.0, 0.486, seg=28,
           mat="steel", asm=OP)
    lib.tube("eng_oil_pickup_pipe", [(0.315, 0.0, 0.505), (0.315, 0.0, 0.560),
                                     (0.250, 0.076, 0.612), (-0.100, 0.076, 0.612),
                                     (-0.118, 0.060, 0.640)], 0.008, seg=12, fillet=0.03,
             mat="steel", asm=OP)

    DS = Asm("eng_dipstick", "Dipstick", G, parent=E, out=(0, 0.3, 1), info={
        "Purpose": "checking the oil level in the sump",
    })
    path = [(-0.100, 0.106, 0.690), (-0.100, 0.122, 0.722), (-0.104, 0.1305, 0.800), (-0.104, 0.1305, 1.108)]
    lib.tube("eng_dipstick_tube", path, 0.0052, seg=12, fillet=0.02, mat="steel_dark", asm=DS)
    J("eng_dipstick_bracket", [lib.box("d", -0.1085, -0.1015, 0.104, 0.1270, 0.9990, 1.0020, mat="zinc", bevel=0.0006),
                               lib.ring("d", (-0.104, 0.1305, 0.996), (-0.104, 0.1305, 1.006), 0.0066, 0.0052, mat="zinc", seg=16),
                               hexes("d", [(-0.105, 0.110, 1.002)], (0, 0, 1), r=0.0045, h=0.004)], DS)
    lib.tube("eng_dipstick_blade", [(-0.104, 0.1305, 0.90), (-0.104, 0.1305, 1.115)], 0.0018,
             seg=6, mat="steel", asm=DS)
    # yellow T handle
    hd = lib.box("h", -0.110, -0.098, 0.1145, 0.1465, 1.128, 1.139, mat="eng_cap_yellow", bevel=0.0028, bevel_seg=3)
    hb = lib.box("h", -0.1085, -0.0995, 0.1250, 0.1360, 1.106, 1.130, mat="eng_cap_yellow", bevel=0.0022, bevel_seg=3)
    J("eng_dipstick_handle", [hd, hb], DS)


# ---------------------------------------------------------------------------
# timing case, timing drive, front cover, oil pump
# ---------------------------------------------------------------------------
def _case_outline(grow=0.0):
    return hull([(T_CRANK[0], T_CRANK[1], 0.062 + grow),
                 (T_CAM[0], T_CAM[1], T_CAM[2] + 0.022 + grow),
                 (T_PUMP[0], T_PUMP[1], T_PUMP[2] + 0.022 + grow),
                 (T_TENS[0], T_TENS[1], 0.046 + grow), (T_IDLER[0], T_IDLER[1], 0.046 + grow),
                 (A_FAN[0], A_FAN[1], 0.036 + grow),
                 (-0.098, 0.650, 0.014 + grow), (0.098, 0.650, 0.014 + grow)], n=40)


def _timing(E):
    # inner case (bolted to the block, carries the oil pump and the injection pump)
    TC = Asm("eng_timing_case", "Timing belt housing (rear cover)", G, parent=E,
             out=(-1, 0, 0), info={
                 "Material": "aluminium alloy",
                 "Contains": "oil pump, crank and cam oil seals",
             })
    o_in = _case_outline(0.003)
    case = lib.prism("tc", o_in, "YZ", X_CASE, XF, mat="alu_cast", bevel=0.003)
    rim = lib.prism("tc", _case_outline(0.007), "YZ", X_CASE + 0.006, X_CASE, mat="alu_cast",
                    bevel=0.0015, holes=[_case_outline(-0.012)])
    J("eng_timing_case_casting", [case, rim], TC)
    # seals visible on the front face once the drive is off
    for nm, (y, z, r) in (("crank", (0, ZC, 0.030)), ("cam", (CAM_Y, CAM_Z, 0.024))):
        lib.ring(f"eng_timing_case_seal_{nm}", (X_CASE - 0.004, y, z), (X_CASE + 0.002, y, z), r,
                 r - 0.008, mat="rubber", asm=TC, seg=28)

    OPU = Asm("eng_oil_pump", "Oil pump (rotor type)", G, parent=TC, out=(1, 0, 0), info={
        "Type": "gerotor, on the crankshaft nose",
        "Location": "in the timing belt housing",
    })
    x0, x1 = XF - 0.020, XF - 0.004
    lib.prism("eng_oil_pump_outer_rotor", lib.circle2d(0.004, ZC, 0.046, 40), "YZ", x0, x1,
              holes=[[(0.004 + 0.0335 * math.cos(a) * (1 + 0.10 * math.cos(5 * a)),
                       ZC + 0.0335 * math.sin(a) * (1 + 0.10 * math.cos(5 * a)))
                      for a in [2 * math.pi * k / 60 for k in range(60)]]],
              mat="steel", asm=OPU, bevel=0)
    lib.prism("eng_oil_pump_inner_rotor",
              [(0.026 * math.cos(a) * (1 + 0.14 * math.cos(4 * a)),
                ZC + 0.026 * math.sin(a) * (1 + 0.14 * math.cos(4 * a)))
               for a in [2 * math.pi * k / 48 for k in range(48)]], "YZ", x0, x1,
              holes=[lib.circle2d(0, ZC, 0.0192, 24)], mat="steel_brushed", asm=OPU, bevel=0)

    # belt drive ----------------------------------------------------------------
    TD = Asm("eng_timing", "Timing belt drive", G, parent=E, out=(-1, 0, 0), info={
        "Driven Shafts": "camshaft and injection pump",
        "Ratio": "2:1",
    })
    Bt = Asm("eng_timing_belt", "Timing belt", G, parent=TD, out=(-1, 0, 0), info={
        "Type": "toothed",
    })
    belt("eng_timing_belt_loop", [(*T_CRANK, 1), (*T_TENS, -1), (*T_CAM, 1), (*T_PUMP, 1),
                                  (*T_IDLER, -1)], X_TB0, X_TB1, t=0.004, teeth=0.0022, asm=Bt)
    xs0, xs1 = X_TB0 - 0.002, X_TB1 + 0.002

    def sprocket(key, label, c, n, info, hub_r):
        A = Asm(key, label, G, parent=TD, out=(-1, 0, 0), info=info)
        y, z, r = c
        holes = [lib.circle2d(y, z, hub_r, 20)]
        if r > 0.04:
            holes += [lib.circle2d(y + 0.031 * math.cos(a), z + 0.031 * math.sin(a), 0.0095, 14)
                      for a in [math.pi / 4 + k * math.pi / 2 for k in range(4)]]
        g = lib.prism("s", gear(y, z, r - 0.0022, r, n), "YZ", xs0, xs1, holes=holes,
                      mat="steel_dark", bevel=0)
        fl = [lib.ring("s", (x, y, z), (x + 0.0015, y, z), r + 0.003, r - 0.006,
                       mat="steel_dark", seg=48)
              for x in ((xs0 - 0.0015, xs1) if r < 0.04 else (xs1,))]
        hub = lib.ring("s", (xs0 - 0.004, y, z), (xs1 + 0.006, y, z), hub_r + 0.008, hub_r,
                       mat="steel", seg=24)
        J(key + "_wheel", [g] + fl + [hub], A)
        return A

    sprocket("eng_sprocket_crank", "Crankshaft timing gear", T_CRANK, 20, {"Teeth": "half as many as the driven pulleys"}, 0.019)
    a = sprocket("eng_sprocket_cam", "Camshaft pulley", T_CAM, 40, {"Rotation": "half crankshaft speed"}, 0.0125)
    hexes("eng_sprocket_cam_bolt", [(xs0 - 0.004, CAM_Y, CAM_Z)], (-1, 0, 0), r=0.009, h=0.0045,
          washer=0.016, mat="steel_dark", asm=a)
    a = sprocket("eng_sprocket_pump", "Injection pump pulley", T_PUMP, 40, {"Rotation": "half crankshaft speed"}, 0.0125)
    lib.bolt_circle("eng_sprocket_pump_bolts", (xs0 - 0.004, T_PUMP[0], T_PUMP[1]), (-1, 0, 0),
                    0.016, 3, 0.005, 0.005, mat="steel_dark", asm=a)
    for key, label, c in (("eng_timing_tensioner", "Timing belt tensioner", T_TENS),
                          ("eng_timing_idler", "Timing belt idler", T_IDLER)):
        A = Asm(key, label, G, parent=TD, out=(-1, 0, 0))
        y, z, r = c
        xlathe(key + "_roller", [(0.008, 0), (r - 0.002, 0), (r, 0.002), (r, 0.027),
                                 (r - 0.002, 0.029), (0.008, 0.029)], X_TB0 - 0.001, y, z,
               seg=32, closed=True, mat="steel", asm=A)
        hexes(key + "_bolt", [(X_TB0 - 0.001, y, z)], (-1, 0, 0), r=0.008, h=0.006, washer=0.012,
              mat="steel_dark", asm=A)
        if key.endswith("tensioner"):
            lib.prism(key + "_plate", hull([(y, z, 0.014), (y + 0.034, z + 0.012, 0.008)]),
                      "YZ", X_TB1 + 0.003, X_TB1 + 0.007, mat="zinc", asm=A, bevel=0.001)

    # outer cover ------------------------------------------------------------------
    FC = Asm("eng_timing_cover", "Front timing cover", G, parent=E, out=(-1, 0, 0), info={
        "Material": "aluminium alloy",
        "Feature": "carries the fan pulley bearing",
    })
    o_out = _case_outline(0.0)
    p = [lib.prism("fc", o_out, "YZ", X_COVER, X_COVER + 0.005, mat="alu_cast", bevel=0.0035, bevel_seg=3,
                   holes=[lib.circle2d(0, ZC, 0.031, 36)]),
         lib.prism("fc", o_out, "YZ", X_COVER + 0.004, X_CASE - 0.005, mat="alu_cast", bevel=0.001, holes=[_case_outline(-0.0055)]),
         lib.prism("fc", _case_outline(0.007), "YZ", X_CASE - 0.006, X_CASE, mat="alu_cast",
                   bevel=0.0015, holes=[_case_outline(-0.0055)])]
    # crank seal boss, fan bearing cone with its ribs
    p.append(xlathe("fc", [(0.050, 0), (0.046, -0.008), (0.031, -0.008), (0.031, 0)], X_COVER,
                    0, ZC, seg=36, closed=True, mat="alu_cast"))
    fy, fz = A_FAN[0], A_FAN[1]
    p.append(xlathe("fc", [(0.036, 0.002), (0.030, -0.012), (0.024, -0.028), (0.015, -0.028),
                           (0.015, 0.002)], X_COVER, fy, fz, seg=32, closed=True, mat="alu_cast"))
    for (y, z) in ((0.0, ZC + 0.05), (T_CAM[0] - 0.02, T_CAM[1] - 0.03), (T_PUMP[0] + 0.045, T_PUMP[1] + 0.030),
                   (T_PUMP[0] + 0.052, T_PUMP[1] - 0.020), (0.036, 0.800), (0.052, 0.750), (-0.075, 0.740)):
        a, b_ = Vector((fy, fz)), Vector((y, z))
        n = Vector((-(b_ - a).y, (b_ - a).x)).normalized() * 0.0028
        f_ = a + (b_ - a).normalized() * 0.022
        sec = lambda q, h: [(X_COVER + 0.002, q.x + n.x, q.y + n.y), (X_COVER - h, q.x + n.x * 0.6, q.y + n.y * 0.6),
                            (X_COVER - h, q.x - n.x * 0.6, q.y - n.y * 0.6), (X_COVER + 0.002, q.x - n.x, q.y - n.y)]
        p.append(lib.loft("fc", [sec(f_, 0.020), sec(b_, 0.003)], mat="alu_cast", smooth=20))
    bp = along(o_out, 14, 0.0085, 0.02)
    for (y, z) in bp:                                   # a pillar for every screw
        p.append(xcyl("fc", X_COVER - 0.0015, X_CASE - 0.004, y, z, 0.0098, seg=16, mat="alu_cast"))
    J("eng_timing_cover_casting", p, FC)
    hexes("eng_timing_cover_bolts", [(X_COVER - 0.0015, y, z) for (y, z) in bp],
          (-1, 0, 0), r=0.0055, h=0.005, washer=0.0085, asm=FC)
    # injection pump sprocket access plate
    py, pz = T_PUMP[0], T_PUMP[1]
    xlathe("eng_timing_cover_access_plate", [(0, 0), (0.040, 0), (0.040, -0.004), (0.036, -0.006),
                                             (0, -0.006)], X_COVER, py, pz, seg=36, mat="alu",
           asm=FC)
    lib.bolt_circle("eng_timing_cover_access_bolts", (X_COVER - 0.006, py, pz), (-1, 0, 0), 0.031,
                    3, 0.0045, 0.004, mat="zinc", asm=FC, phase=0.5)
    lib.ring("eng_timing_cover_seal", (X_COVER - 0.009, 0, ZC), (X_COVER - 0.003, 0, ZC), 0.031,
             0.024, mat="rubber", asm=FC, seg=28)
    return FC


# ---------------------------------------------------------------------------
# crank pulley, auxiliary belt, tensioner, fan, water pump, thermostat
# ---------------------------------------------------------------------------
def _front_drive(E):
    CP = Asm("eng_crank_pulley", "Crankshaft pulley and damper", G, parent=E, out=(-1, 0, 0),
             info={"Drives": "auxiliary belt", "Damper": "absorbs torsional vibration"})
    x0 = S.X_ENGINE_FRONT
    r = A_CRANK[2]
    prof = [(0.017, 0.008), (0.030, 0.008), (0.034, 0.012), (0.034, 0.020), (r - 0.010, 0.020),
            (r - 0.010, 0.0), (r + 0.003, 0.0), (r + 0.003, 0.004)]
    gw = (X_AB1 - X_AB0) / 6
    for i in range(6):
        xa = 0.004 + i * gw
        prof += [(r, xa), (r - 0.0034, xa + gw / 2)]
    prof += [(r, 0.028), (r + 0.003, 0.028), (r + 0.003, 0.031), (r + 0.0075, 0.031),
             (r + 0.0075, 0.045), (r - 0.004, 0.045), (r - 0.004, 0.040), (0.040, 0.040),
             (0.036, 0.046), (0.036, 0.066), (0.030, 0.070), (0.017, 0.070)]
    xlathe("eng_crank_pulley_body", prof, x0, 0, ZC, seg=56, closed=True, mat="steel_dark",
           asm=CP)
    lib.ring("eng_crank_pulley_damper_rubber", (x0 + 0.0315, 0, ZC), (x0 + 0.0445, 0, ZC),
             r + 0.0078, r + 0.004, mat="rubber", asm=CP, seg=56)
    hexes("eng_crank_pulley_bolt", [(x0 + 0.008, 0, ZC)], (-1, 0, 0), r=0.0135, h=0.008,
          washer=0.021, mat="steel_dark", asm=CP)

    AB = Asm("eng_aux_belt", "Auxiliary drive belt", G, parent=E, out=(-1, 0, 0), info={
        "Type": "multi-vee, single belt",
        "Drives": "alternator, water pump, fan, PAS",
    })
    belt("eng_aux_belt_loop", [(*A_CRANK, 1), (*A_ALT, 1), (*A_WP, 1), (*A_TENS, -1), (*A_FAN, 1),
                               (*A_PAS, 1)], X_AB0, X_AB1, t=0.0045, ribs=6, asm=AB)

    # tensioner: spring drum on the pump bracket, bright roller on the back of the belt (IPC p.143)
    AT = Asm("eng_aux_tensioner", "Automatic belt tensioner", G, parent=E,
             out=(-1, -0.2, 0.3), info={"Type": "spring-loaded drum with roller"})
    ty, tz, tr = A_TENS
    xlathe("eng_aux_tensioner_roller", [(0.009, 0.002), (0.013, 0.002), (0.013, 0.007), (tr - 0.006, 0.007),
                                        (tr - 0.004, 0.0), (tr, 0.0), (tr, 0.028), (tr - 0.004, 0.028),
                                        (tr - 0.006, 0.020), (0.009, 0.020)], X_AB0 - 0.002, ty,
           tz, seg=40, closed=True, mat="steel_brushed", asm=AT)
    rd = 0.036
    dp = [(0.0, 0.0), (0.014, 0.0), (0.016, -0.004), (0.016, 0.0), (rd - 0.003, 0.002), (rd, 0.005), (rd, 0.030),
          (rd - 0.0025, 0.031), (rd - 0.0025, 0.034), (rd, 0.035), (rd, 0.056), (rd - 0.003, 0.059), (0.024, 0.060),
          (0.024, 0.092), (0.0, 0.092)]
    dr = [xlathe("a", dp, X_AB1 + 0.006, ty, tz, seg=44, mat="alu_cast")]
    for k in range(5):                                # stop ribs on the drum
        a = 2 * math.pi * k / 5 + 0.5
        o = lib.box("a", X_AB1 + 0.012, X_AB1 + 0.034, ty + rd - 0.002, ty + rd + 0.0015, tz - 0.004, tz + 0.004,
                    mat="alu_cast", bevel=0.001)
        o.data.transform(Matrix.Translation((0, ty, tz)) @ Matrix.Rotation(a, 4, "X") @ Matrix.Translation((0, -ty, -tz)))
        dr.append(o)
    J("eng_aux_tensioner_arm", dr, AT)
    hexes("eng_aux_tensioner_bolts", [(X_AB0, ty, tz)], (-1, 0, 0), r=0.0085, h=0.007, washer=0.0125,
          mat="zinc", asm=AT)

    # fan (IPC p.147): plastic blades riveted to a steel disc, the disc screwed to the coupling
    FN = Asm("eng_fan", "Viscous fan", G, parent=E, out=(-1, 0, 0), info={
        "Blades": "11, plastic",
        "Drive": "belt pulley via viscous coupling",
    })
    fy, fz, fr = A_FAN
    FP = Asm("eng_fan_pulley", "Fan pulley", G, parent=FN, out=(1, 0, 0))
    vpulley("eng_fan_pulley_wheel", X_AB0 - 0.002, X_AB1 + 0.002, fy, fz, fr, hub_r=0.024,
            bore=0.012, asm=FP)
    xcyl("eng_fan_pulley_spindle", X_AB0 - 0.0015, X_COVER - 0.028, fy, fz, 0.0118, mat="steel",
         asm=FP, seg=20)
    lib.bolt_circle("eng_fan_pulley_bolts", (X_AB0 - 0.002 + 0.0115, fy, fz), (-1, 0, 0), 0.034, 4,
                    0.0045, 0.005, mat="zinc", asm=FP)
    VC = Asm("eng_fan_viscous", "Viscous coupling", G, parent=FN, out=(-1, 0, 0), info={
        "Purpose": "engages the fan when engine is hot",
    })
    xv = -0.344
    vis = xlathe("v", [(0.0, 0.004), (0.012, 0.004), (0.013, 0.007), (0.030, 0.007), (0.034, 0.008), (0.066, 0.009),
                       (0.070, 0.012), (0.070, 0.017), (0.0735, 0.018), (0.0735, 0.032), (0.068, 0.036), (0.030, 0.040),
                       (0.018, 0.046), (0.018, 0.053), (0.0, 0.053)], xv, fy, fz, seg=48, mat="alu_cast")
    fins = []
    for k in range(36):                     # cooling fins look forward, at the radiator
        a = 2 * math.pi * k / 36
        c, s = math.cos(a), math.sin(a)
        q = lambda x, rr, w: (x, fy + rr * c - w * s, fz + rr * s + w * c)
        fins.append(lib.loft("v", [[q(xv + 0.009, 0.032, -0.0013), q(xv + 0.009, 0.032, 0.0013), q(xv, 0.035, 0.0009), q(xv, 0.035, -0.0009)],
                                   [q(xv + 0.013, 0.069, -0.0013), q(xv + 0.013, 0.069, 0.0013), q(xv + 0.002, 0.066, 0.0009),
                                    q(xv + 0.002, 0.066, -0.0009)]], mat="alu_cast", smooth=None))
    fins.append(lib.tube("v", [(xv + 0.004, fy + 0.012 * math.cos(t) * (1 + t / 9), fz + 0.012 * math.sin(t) * (1 + t / 9))
                               for t in [0.35 * k for k in range(30)]], 0.0011, seg=5, mat="steel"))   # bimetal coil
    J("eng_fan_viscous_body", [vis] + fins, VC)
    hexes("eng_fan_viscous_nut", [(xv + 0.053, fy, fz)], (1, 0, 0), r=0.016, h=0.010,
          mat="steel", asm=VC)
    ri, ro = 0.078, 0.112
    xd = -0.345
    disc = lib.ring("f", (xd, fy, fz), (xd + 0.0025, fy, fz), ro, 0.075, mat="steel", seg=66)
    lip = lib.ring("f", (xd - 0.004, fy, fz), (xd + 0.0025, fy, fz), 0.0768, 0.0745, mat="steel", seg=48)
    J("eng_fan_disc", [disc, lip], FN)
    lib.bolt_circle("eng_fan_disc_screws", (xd, fy, fz), (-1, 0, 0), 0.0835, 4, 0.0045, 0.004, mat="zinc", asm=FN, phase=0.4)
    tabs = [lib.box("v", xd + 0.0027, xv + 0.030, fy + 0.066, fy + 0.090, fz - 0.007, fz + 0.007, mat="alu_cast", bevel=0.002)
            for k in range(4)]
    for k, o in enumerate(tabs):
        o.data.transform(Matrix.Translation((0, fy, fz)) @ Matrix.Rotation(0.4 + k * math.pi / 2, 4, "X") @ Matrix.Translation((0, -fy, -fz)))
    J("eng_fan_viscous_lugs", tabs, VC)
    blades, riv = [], []
    cx = xd + 0.004
    for k in range(11):
        ang = 2 * math.pi * k / 11 + 0.1
        er = Vector((0, math.cos(ang), math.sin(ang)))
        et = Vector((0, -math.sin(ang), math.cos(ang)))
        ex = Vector((1, 0, 0))
        foot = []                                   # flat foot riveted to the rear face of the disc
        for (rr, w) in ((0.092, 0.017), (ro + 0.004, 0.017)):
            c = Vector((xd + 0.0026, fy, fz)) + er * rr
            foot.append([c + et * w, c - et * w, c - et * w + ex * 0.004, c + et * w + ex * 0.004])
        blades.append(lib.loft("f", foot, mat="eng_fan_black", smooth=30))
        secs = []
        for f, pitch, chord, sw in ((0, 12, 0.040, 0.0), (0.2, 26, 0.060, 0.002), (0.6, 28, 0.080, 0.007), (1.0, 24, 0.084, 0.012)):
            rr = ro - 0.004 + (0.170 - ro + 0.004) * f          # tip r 0.170: clears the cowl and the bonnet ribs
            pa = math.radians(pitch)
            cd = et * math.cos(pa) + ex * math.sin(pa)
            nd = -et * math.sin(pa) + ex * math.cos(pa)
            c = Vector((cx + 0.002, fy, fz)) + er * rr + et * sw
            t = 0.0034 - 0.001 * f
            up_ = []
            lo_ = []
            for j in range(7):                       # cambered section
                u = j / 6 - 0.5
                cam = 0.006 * f ** 0.5 * (1 - (2 * u) ** 2)
                up_.append(c + cd * (chord * u) + nd * (cam + t / 2))
                lo_.append(c + cd * (chord * u) + nd * (cam - t / 2))
            secs.append(up_ + lo_[::-1])
        blades.append(lib.loft("f", secs, mat="eng_fan_black", smooth=50))
        for (rr, w) in ((0.098, 0.009), (0.098, -0.009)):
            riv.append(Vector((xd, fy, fz)) + er * rr + et * w)
    J("eng_fan_blades", blades, FN)
    J("eng_fan_rivets", [lib.cyl("r", p, p + Vector((-0.002, 0, 0)), 0.0038, seg=10, mat="steel", edge=0.0008) for p in riv], FN)

    # water pump on its cast bracket (IPC p.143) --------------------------------------
    WP = Asm("eng_water_pump", "Water pump", G, parent=E, out=(-1, 0.4, 0), info={
        "Type": "centrifugal",
        "Drive": "multi-vee belt",
    })
    wy, wz, wr = A_WP
    WB = Asm("eng_water_pump_bracket", "Water pump and tensioner bracket", G, parent=E, out=(-0.6, 0.5, 0), info={
        "Material": "aluminium alloy", "Also Carries": "belt tensioner"})
    xbk = XF - 0.012
    wx_, wy_, wz_ = _d(S.P_WATER_PUMP_IN)
    pw = Vector((wx_, wy_, wz_))
    b = [lib.prism("w", hull([(wy, wz, 0.046), (wy + 0.030, wz - 0.062, 0.014), (wy - 0.022, wz - 0.055, 0.014),
                              (wy + 0.040, wz + 0.020, 0.012), (wy - 0.036, wz + 0.034, 0.012)]), "YZ", xbk, XF,
                   mat="alu_cast", bevel=0.003),
         xlathe("w", [(0.0, 0.0), (0.047, 0.0), (0.049, 0.002), (0.049, 0.030), (0.040, 0.032), (0.0, 0.032)], xbk - 0.031, wy, wz,
                seg=44, mat="alu_cast"),
         # hose branch toward the car's left
         lib.tube("w", [(pw.x, wy + 0.034, wz - 0.022), (pw.x, wy + 0.044, wz - 0.029), pw], 0.0165, seg=22, fillet=0.012,
                  mat="alu_cast"),
         lib.lathe("w", [(0.0165, 0.0), (0.0185, 0.001), (0.0185, 0.005), (0.0165, 0.006)], origin=pw - Vector((0, 0.007, 0)),
                   axis=(0, 1, 0), seg=22, closed=True, mat="alu_cast"),
         bore(pw, (0, 1, 0), 0.0135),
         # by-pass stub on top
         lib.cyl("w", (-0.153, wy + 0.043, wz + 0.004), (-0.153, wy + 0.043, wz + 0.046), 0.0085, seg=16, mat="alu_cast"),
         lib.cyl("w", (-0.153, wy + 0.043, wz - 0.010), (-0.153, wy + 0.043, wz + 0.028), 0.0125, seg=16, mat="alu_cast", edge=0.003)]
    for (dy, dz) in ((0.030, -0.062), (-0.022, -0.055), (-0.036, 0.034)):      # screw pillars and webs
        b.append(xcyl("w", xbk - 0.010, xbk + 0.002, wy + dy, wz + dz, 0.0105, seg=16, mat="alu_cast"))
        b.append(lib.prism("w", hull([(wy + dy, wz + dz, 0.004), (wy, wz, 0.004)]), "YZ", xbk - 0.016, xbk + 0.002, mat="alu_cast", bevel=0.001))
    # pocket for the impeller, cut before joining: the exact solver loses bodies of a joined casting
    lib.boolean_cut(b[1], [xcyl("c", xbk - 0.034, xbk - 0.018, wy, wz, 0.033, seg=36)])
    J("eng_water_pump_bracket_casting", b, WB)
    hexes("eng_water_pump_bracket_bolts", [(xbk - 0.010, wy + dy, wz + dz) for dy, dz in ((0.030, -0.062), (-0.022, -0.055), (-0.036, 0.034))],
          (-1, 0, 0), r=0.0065, h=0.006, washer=0.010, asm=WB)
    xw = xbk - 0.032
    b = [xlathe("w", [(0.0, 0.0), (0.015, 0.0), (0.017, 0.003), (0.0175, 0.020), (0.024, 0.034), (0.030, 0.050), (0.040, 0.055), (0.0475, 0.057),
                      (0.0475, 0.0665), (0.0, 0.0665)], xw - 0.068, wy, wz, seg=44, mat="alu_cast")]
    for k in range(7):
        a = 2 * math.pi * k / 7
        c, s = math.cos(a), math.sin(a)
        b.append(xcyl("w", xw - 0.013, xw - 0.0015, wy + 0.043 * c, wz + 0.043 * s, 0.0078, seg=14, mat="alu_cast"))
    J("eng_water_pump_body", b, WP)
    lib.bolt_circle("eng_water_pump_bolts", (xw - 0.013, wy, wz), (-1, 0, 0), 0.043, 7, 0.0052, 0.005, mat="zinc", asm=WP)
    xlathe("eng_water_pump_gasket", [(0.030, 0.0), (0.0482, 0.0), (0.0482, 0.0013), (0.030, 0.0013)], xw - 0.0013, wy, wz, seg=44,
           closed=True, mat="eng_gasket", asm=WP)
    vpulley("eng_water_pump_pulley", X_AB0 - 0.002, X_AB1 + 0.002, wy, wz, wr, hub_r=0.02, asm=WP)
    lib.bolt_circle("eng_water_pump_pulley_bolts", (X_AB0 - 0.002, wy, wz), (-1, 0, 0),
                    0.0125, 3, 0.0045, 0.004, mat="zinc", asm=WP)
    imp = [xlathe("i", [(0.0, 0), (0.030, 0), (0.030, 0.003), (0.010, 0.006), (0.010, 0.012),
                        (0.0, 0.012)], xw, wy, wz, seg=28, mat="brass")]
    for k in range(7):
        a = 2 * math.pi * k / 7
        o = lib.box("i", xw + 0.002, xw + 0.012, wy + 0.010, wy + 0.029, wz - 0.0012, wz + 0.0012, mat="brass", bevel=0)
        o.data.transform(Matrix.Translation((0, wy, wz)) @ Matrix.Rotation(a, 4, "X") @ Matrix.Translation((0, -wy, -wz)))
        imp.append(o)
    J("eng_water_pump_impeller", imp, WP)

    # thermostat housing (IPC p.153, photos) -------------------------------------------
    TH = Asm("eng_thermostat", "Thermostat housing", G, parent=E, out=(-1, 0, 0.6), info={
        "Location": "front of the cylinder head",
        "Outlet": "top hose to the radiator",
    })
    y0, y1, z0, z1 = -0.004, 0.058, 1.041, 1.100
    hx0, hx1 = -0.192, -0.140
    yc = (y0 + y1) / 2
    h = [lib.box("t", hx0, hx1, y0, y1, z0, z1, mat="alu_cast", bevel=0.008, bevel_seg=3),
         lib.prism("t", lib.fillet2d([(y0 - 0.012, 1.0035), (y1 + 0.010, 1.0035), (y1 + 0.010, 1.058), (y0 - 0.012, 1.058)], 0.010, 4), "YZ",
                   XF - 0.010, XF, mat="alu_cast", bevel=0.002),
         lib.box("t", hx1 - 0.006, XF - 0.004, y0 + 0.006, y1 - 0.006, z0 + 0.004, 1.066, mat="alu_cast", bevel=0.005),
         zlathe("t", [(0.0, 0.0), (0.022, 0.0), (0.021, 0.006), (0.0, 0.006)], (hx0 + hx1) / 2, yc, z1 - 0.001, seg=32, mat="alu_cast"),
         # stubs: by-pass (left), heater / bleed (right)
         lib.cyl("t", (-0.166, y1 - 0.004, 1.078), (-0.166, y1 + 0.022, 1.078), 0.0095, seg=18, mat="alu_cast"),
         lib.ring("t", (-0.166, y1 + 0.017, 1.078), (-0.166, y1 + 0.021, 1.078), 0.0107, 0.009, seg=18, mat="alu_cast"),
         lib.cyl("t", (-0.176, y0 + 0.004, 1.084), (-0.176, y0 - 0.020, 1.084), 0.0055, seg=14, mat="alu_cast")]
    lib.boolean_cut(h[0], [lib.cyl("c", ((hx0 + hx1) / 2, yc, z0 + 0.008), ((hx0 + hx1) / 2, yc, z0 + 0.048), 0.0215, seg=32)])
    J("eng_thermostat_housing", h, TH)
    hexes("eng_thermostat_plug", [((hx0 + hx1) / 2, yc, z1 + 0.005)], (0, 0, 1), r=0.0135, h=0.011, washer=0.0185, mat="plastic_black", asm=TH)
    # temperature sender in the right-hand face
    hexes("eng_thermostat_sender", [(-0.156, y0 + 0.001, 1.062)], (0, -1, 0), r=0.0085, h=0.008, mat="brass", asm=TH)
    lib.cyl("eng_thermostat_sender_plug", (-0.156, y0 - 0.006, 1.062), (-0.156, y0 - 0.020, 1.062), 0.006, seg=14, mat="plastic_black", asm=TH)
    e = Vector(_d(S.P_THERMOSTAT_OUT))
    cap_c = Vector((-0.2005, 0.020, 1.066))
    d_e = Vector((-0.25, 1.0, -0.06)).normalized()
    cap = [xlathe("t", [(0.0, 0.0), (0.012, 0.001), (0.022, 0.006), (0.0275, 0.014), (0.029, 0.022), (0.029, 0.030), (0.0, 0.030)], -0.2225, cap_c.y,
                  cap_c.z, seg=36, mat="alu_cast"),
           lib.prism("t", hull([(cap_c.y, cap_c.z, 0.030), (cap_c.y - 0.030, cap_c.z + 0.016, 0.008), (cap_c.y + 0.030, cap_c.z + 0.016, 0.008),
                                (cap_c.y, cap_c.z - 0.014, 0.018)]), "YZ", -0.1995, -0.1925, mat="alu_cast", bevel=0.002),
           lib.tube("t", [cap_c + Vector((0.002, -0.002, 0)), cap_c + Vector((-0.018, 0.004, 0.003)), e - d_e * 0.012, e], [0.022], seg=26,
                    fillet=0.016, mat="alu_cast"),
           lib.lathe("t", [(0.022, 0.0), (0.024, 0.0015), (0.024, 0.005), (0.022, 0.007)], origin=e - d_e * 0.009, axis=d_e, seg=26,
                     closed=True, mat="alu_cast"),
           bore(e, d_e, 0.0185)]
    J("eng_thermostat_elbow", cap, TH)
    hexes("eng_thermostat_bolts", [(-0.1995, cap_c.y - 0.030, cap_c.z + 0.016), (-0.1995, cap_c.y + 0.030, cap_c.z + 0.016)], (-1, 0, 0),
          r=0.0052, h=0.005, washer=0.0072, asm=TH)
    hexes("eng_thermostat_flange_bolts", [(XF - 0.010, y0 - 0.006, z) for z in (1.012, 1.050)] +
          [(XF - 0.010, y1 + 0.004, z) for z in (1.012, 1.050)], (-1, 0, 0), r=0.0050, h=0.005, asm=TH)
    zlathe("eng_thermostat_valve", [(0.0, 0.0), (0.008, 0.0), (0.008, 0.016), (0.018, 0.018),
                                    (0.020, 0.020), (0.020, 0.022), (0.012, 0.026),
                                    (0.004, 0.034), (0.0, 0.034)], (hx0 + hx1) / 2, yc, z0 + 0.010,
           seg=28, mat="brass", asm=TH)
    # by-pass hose: S-bend from the housing down to the pump bracket, two clips
    BY = Asm("eng_bypass_hose", "Thermostat by-pass hose", G, parent=E, out=(-0.5, 0.8, 0.5))
    pts = [(-0.166, y1 + 0.004, 1.078), (-0.166, y1 + 0.040, 1.078), (-0.160, wy + 0.046, 1.062), (-0.153, wy + 0.043, wz + 0.058),
           (-0.153, wy + 0.043, wz + 0.030)]
    b = [lib.tube("b", pts, 0.0132, seg=18, fillet=0.020, mat="rubber_hose"),
         bore(pts[0], (0, -1, 0), 0.0097), bore(pts[-1], (0, 0, -1), 0.0097)]
    b += _worm_clip((-0.166, y1 + 0.013, 1.078), (0, 1, 0), 0.0132) + _worm_clip((-0.153, wy + 0.043, wz + 0.038), (0, 0, 1), 0.0132, (-1, 0.3, 0))
    J("eng_bypass_hose_tube", b, BY)

    # cast platform above the injection pump (blank mounting for an air-conditioning compressor)
    PB = Asm("eng_aux_platform", "Ribbed auxiliary bracket", G, parent=E, out=(-0.5, -0.6, 0.6), info={"Material": "aluminium alloy"})
    ya, yb, xa, xb, za, zb = -0.318, -0.128, -0.208, -0.140, 0.986, 1.004
    fr = 0.0055
    p = [lib.box("p", xa, xb, ya, yb, za, za + 0.004, mat="alu_cast", bevel=0.0012),
         lib.box("p", xa, xa + fr, ya, yb, za, zb, mat="alu_cast", bevel=0.0015), lib.box("p", xb - fr, xb, ya, yb, za, zb, mat="alu_cast", bevel=0.0015)]
    st = [ya + 0.022, (ya + yb) / 2, yb - 0.022]
    for y in st:
        p.append(lib.box("p", xa, xb, y - 0.0025, y + 0.0025, za, zb, mat="alu_cast", bevel=0.0012))
    for i in (0, 1):
        for s in (1, -1):
            a, c = (xa + 0.004, xb - 0.004)[::s]
            q0, q1 = Vector((a, st[i], 0)), Vector((c, st[i + 1], 0))
            n = Vector((-(q1 - q0).y, (q1 - q0).x, 0)).normalized() * 0.0021
            p.append(lib.loft("p", [[q0 + n + Vector((0, 0, z)) for z in (za, zb - 0.001)] + [q0 - n + Vector((0, 0, z)) for z in (zb - 0.001, za)],
                                   [q1 + n + Vector((0, 0, z)) for z in (za, zb - 0.001)] + [q1 - n + Vector((0, 0, z)) for z in (zb - 0.001, za)]],
                             mat="alu_cast"))
    for (y, s) in ((ya + 0.011, -1), (yb - 0.011, 1)):            # end pads with a slot and a round hole each
        slot = [(xa + 0.022 + 0.011 * math.cos(t) * 1.0 + (0.006 if math.cos(t) > 0 else -0.006), y + 0.0045 * math.sin(t))
                for t in [2 * math.pi * k / 20 + 0.01 for k in range(20)]]
        p.append(lib.prism("p", lib.rect2d(xa, xb, y - 0.011, y + 0.011, 0.005), "XY", zb - 0.007, zb, mat="alu_cast", bevel=0.001,
                           holes=[slot, lib.circle2d(xb - 0.014, y, 0.0048, 16)]))
    for (y, z) in ((-0.240, 0.966), (-0.165, 0.962)):             # legs to the timing case and the head
        p.append(lib.prism("p", [(y - 0.016, z), (y + 0.016, z), (y + 0.020, za + 0.002), (y - 0.020, za + 0.002)], "YZ", X_CASE - 0.004, xb, mat="alu_cast",
                           bevel=0.002))
    p.append(lib.box("p", xb - 0.014, XF - 0.0005, -0.150, -0.096, za - 0.016, za + 0.012, mat="alu_cast", bevel=0.003))
    J("eng_aux_platform_casting", p, PB)
    hexes("eng_aux_platform_bolts", [(X_CASE - 0.004, -0.240, 0.976), (X_CASE - 0.004, -0.165, 0.975), (xb - 0.014, -0.108, za - 0.002)], (-1, 0, 0), r=0.0065, h=0.006,
          washer=0.0095, asm=PB)


# ---------------------------------------------------------------------------
# cylinder head, gasket, valve gear, rocker cover
# ---------------------------------------------------------------------------
def _head(E):
    HG = Asm("eng_head_gasket", "Cylinder head gasket", G, parent=E, out=(0, 0, 1), info={
        "Type": "multi-layer",
        "Thickness": "selected by piston protrusion",
    })
    st = [c - 0.0575 for c in CYL] + [CYL[-1] + 0.0575]            # bolt stations between the cylinders
    holes = [lib.circle2d(c, 0, BORE_R + 0.0015, 40) for c in CYL]
    holes += [lib.circle2d(x, CAM_Y, 0.009, 12) for x in VX]
    holes += [lib.circle2d(x, y, 0.0065, 10) for x in st for y in (-0.064, 0.066)]
    lib.prism("eng_head_gasket_sheet", lib.rect2d(XF + 0.001, XR - 0.001, HEAD_YL + 0.001,
                                                  0.089, 0.004), "XY", Z_DECK + 0.0002,
              Z_HEAD0 - 0.0002, holes=holes, mat="eng_gasket", asm=HG, bevel=0)

    H = Asm("eng_head", "Cylinder head", G, parent=E, out=(0, 0, 1), info={
        "Material": "aluminium alloy",
        "Valves": "8, overhead (OHV), 2 per cylinder",
        "Injection": "direct",
    })
    body = lib.box("h", XF, XR, HEAD_YL, HEAD_YR, Z_HEAD0, Z_FLOOR, mat="alu_cast", bevel=0.003)
    cut = [lib.cyl("c", (x, HEAD_YR - 0.030, 1.005), (x, HEAD_YR + 0.02, 1.005),
                   0.0165 if t == "I" else 0.015, seg=24) for x, t in zip(VX, VTYPE)]
    cut += [lib.cyl("c", (x, CAM_Y, 0.95), (x, PUSH_Y - 0.006, Z_FLOOR + 0.02), 0.0085, seg=14) for x in VX]    # push rod holes
    cut += [lib.cyl("c", INJ_B(c) - INJ_AX * 0.002, INJ_B(c) + INJ_AX * 0.13, 0.0092, seg=20) for c in CYL]
    cut += [lib.cyl("c", GP_B(c) - GP_AX * 0.002, GP_B(c) + GP_AX * 0.10, 0.0053, seg=12) for c in CYL]
    lib.boolean_cut(body, cut)
    rim = lib.prism("h", lib.rect2d(XF, XR, HEAD_YL, HEAD_YR, 0.012), "XY", Z_FLOOR - 0.002,
                    Z_HEAD1, holes=[_outline(XF + 0.008, XR - 0.008, -0.090, 0.090, -0.0032)],
                    mat="alu_cast", bevel=0.0012)
    lib.boolean_cut(rim, [lib.cyl("c", INJ_B(c) + INJ_AX * 0.06, INJ_B(c) + INJ_AX * 0.16, 0.0132, seg=24) for c in CYL])
    d = [body, rim]
    for c in st:           # rocker shaft pedestals
        d.append(lib.box("h", c - 0.009, c + 0.009, SHAFT_Y - 0.014, SHAFT_Y + 0.014, Z_FLOOR - 0.002,
                         SHAFT_Z - 0.004, mat="alu_cast", bevel=0.002))
    for x in VX:            # valve guide bosses / spring seats
        d.append(lib.cyl("h", (x, VALVE_Y, Z_FLOOR - 0.002), (x, VALVE_Y, Z_FLOOR + 0.002), 0.017,
                         mat="alu_cast", seg=20))
    for c in CYL:           # bosses round the glow plugs and drain channels between them on the pump side
        d.append(lib.lathe("h", [(0.0056, 0.0), (0.012, 0.0), (0.011, 0.006), (0.0056, 0.006)], origin=GP_B(c) + GP_AX * 0.033, axis=GP_AX, seg=18, closed=True,
                           mat="alu_cast"))
        d.append(lib.cyl("h", (c, HEAD_YL + 0.004, 0.975), (c, HEAD_YL + 0.004, 1.050), 0.013, mat="alu_cast", seg=18, edge=0.003))
    for x in st[1:4]:       # vertical ribs, both sides
        d.append(lib.box("h", x - 0.004, x + 0.004, HEAD_YL - 0.004, HEAD_YL + 0.004, 0.972, 1.054, mat="alu_cast", bevel=0.002))
    # heater union on the rear face, core plugs
    for y in (-0.035, -0.075):
        d.append(xcyl("h", XR - 0.004, XR + 0.012, y, 1.018, 0.0125, seg=18, mat="alu_cast"))
    J("eng_head_casting", d, H)
    # lifting plates: a small one at the front, a large triangular one at the rear (IPC p.153)
    ey = [lib.prism("e", lib.fillet2d([(0.018, 0.985), (0.098, 0.985), (0.098, 1.020), (0.070, 1.112), (0.046, 1.112), (0.018, 1.020)], 0.009, 4), "YZ",
                    XR + 0.0005, XR + 0.0055, holes=[lib.circle2d(0.058, 1.086, 0.013, 24)], mat="zinc", bevel=0.001),
          lib.prism("e", lib.fillet2d([(-0.090, 0.990), (-0.058, 0.990), (-0.058, 1.074), (-0.090, 1.074)], 0.010, 4), "YZ",
                    XF - 0.0045, XF - 0.0005, holes=[lib.circle2d(-0.074, 1.060, 0.0075, 16)], mat="zinc", bevel=0.0008)]
    J("eng_head_lifting_eyes", ey, H)
    hexes("eng_head_lifting_bolts", [(XR + 0.0055, 0.034, 1.003), (XR + 0.0055, 0.082, 1.003)], (1, 0, 0), r=0.0075, h=0.007, washer=0.011, asm=H)
    hexes("eng_head_lifting_bolts_front", [(XF - 0.0045, -0.074, z) for z in (1.003, 1.031)], (-1, 0, 0), r=0.0062, h=0.006, asm=H)
    # 18 bolts: ten in the well, five on the pump side and three on the manifold side outside the cover
    hexes("eng_head_bolts", [(x, y, Z_FLOOR) for x in st for y in (-0.064, 0.066)], (0, 0, 1), r=0.0090, h=0.009, washer=0.0125,
          mat="steel_dark", asm=H)
    hexes("eng_head_bolts_outer", [(x, -0.1055, Z_HEAD1) for x in (st[0] + 0.012, st[1], st[2] - 0.022, st[3], st[4])] +
          [(x, 0.0985, Z_HEAD1) for x in st[1:4]], (0, 0, 1), r=0.0055, h=0.007, washer=0.0062, mat="steel_dark", asm=H)

    # valves ----------------------------------------------------------------------
    V = Asm("eng_valves", "Valves", G, parent=H, out=(0, 0, -1), info={
        "Quantity": "8 (4 inlet, 4 exhaust)",
        "Arrangement": "in line, vertical",
    })
    L = 1.089 - Z_HEAD0
    for i, (x, t) in enumerate(zip(VX, VTYPE)):
        rh = 0.0195 if t == "I" else 0.0172
        zlathe(f"eng_valve_{i + 1}", [(0.0, 0.0006), (rh, 0.0006), (rh, 0.002), (0.0065, 0.011),
                                      (0.004, 0.020), (0.004, L - 0.006), (0.0033, L - 0.005),
                                      (0.0033, L - 0.003), (0.004, L - 0.002), (0.004, L),
                                      (0.0, L)], x, VALVE_Y, Z_HEAD0, seg=24,
               mat="steel" if t == "I" else "steel_dark", asm=V)
    VS = Asm("eng_valve_springs", "Valve springs and caps", G, parent=H, out=(0, 0, 1),
             info={"Quantity": "8"})
    for i, x in enumerate(VX):
        lib.spring(f"eng_valve_spring_{i + 1}", (x, VALVE_Y, Z_FLOOR + 0.002), 0.0125, 0.0019,
                   0.039, turns=5.5, seg=7, per_turn=16, mat="steel_dark", asm=VS)
        zlathe(f"eng_valve_retainer_{i + 1}", [(0.0046, 0.0), (0.011, 0.0), (0.016, 0.004),
                                               (0.016, 0.0065), (0.0046, 0.0065)], x, VALVE_Y,
               Z_FLOOR + 0.039, seg=20, closed=True, mat="steel", asm=VS)

    # rocker shaft (IPC p.155): five pedestals, spring clips between the rockers -----------------
    RS = Asm("eng_rocker_shaft", "Rocker shaft and rockers", G, parent=H, out=(0, 0, 1),
             info={"Rockers": "8, with adjusting screws",
                   "Supports": "5 pedestals on the cylinder head"})
    xcyl("eng_rocker_shaft_tube", st[0] - 0.008, st[4] + 0.012, SHAFT_Y, SHAFT_Z, 0.0095,
         mat="steel_brushed", asm=RS, seg=20, edge=0.001)
    caps = []
    for c in st:
        caps.append(lib.box("r", c - 0.009, c + 0.009, SHAFT_Y - 0.014, SHAFT_Y + 0.014,
                            SHAFT_Z - 0.004, SHAFT_Z + 0.012, mat="alu_cast", bevel=0.003))
    J("eng_rocker_pedestal_caps", caps, RS)
    hexes("eng_rocker_pedestal_bolts", [(c, SHAFT_Y, SHAFT_Z + 0.012) for c in st], (0, 0, 1),
          r=0.0058, h=0.005, washer=0.0075, mat="steel_dark", asm=RS)
    rk = [(0.017, 1.0895), (0.017, 1.097), (0.002, 1.106), (-0.030, 1.1095), (-0.058, 1.104),
          (-0.073, 1.100), (-0.073, 1.091), (-0.058, 1.090), (-0.044, 1.081), (-0.030, 1.0765),
          (-0.016, 1.081), (0.003, 1.0895)]
    for i, x in enumerate(VX):
        a = lib.prism("r", rk, "YZ", x - 0.007, x + 0.007,
                      holes=[lib.circle2d(SHAFT_Y, SHAFT_Z, 0.0096, 18)], mat="eng_forged",
                      bevel=0.0015)
        s = lib.cyl("r", (x, PUSH_Y, 1.083), (x, PUSH_Y, 1.110), 0.0033, mat="steel", seg=10)
        nt = hexes("r", [(x, PUSH_Y, 1.100)], (0, 0, 1), r=0.0062, h=0.005, mat="steel")
        J(f"eng_rocker_{i + 1}", [a, s, nt], RS)
    for i, c in enumerate(CYL):                 # flat spring clips
        clip = [(SHAFT_Y + 0.0105 * math.cos(a), SHAFT_Z + 0.0105 * math.sin(a)) for a in [math.radians(200 - 220 * k / 14) for k in range(15)]]
        clip += [(SHAFT_Y + 0.0119 * math.cos(a), SHAFT_Z + 0.0119 * math.sin(a)) for a in [math.radians(-20 + 220 * k / 14) for k in range(15)]]
        lib.prism(f"eng_rocker_spacer_spring_{i + 1}", clip, "YZ", c - 0.019, c + 0.019, mat="steel", asm=RS, bevel=0)

    PR = Asm("eng_pushrods", "Push rods", G, parent=H, out=(0, 0, 1),
             info={"Quantity": "8", "Purpose": "carry cam motion to the rockers"})
    for i, x in enumerate(VX):
        z0, z1 = CAM_Z + 0.066, 1.083
        lib.tube(f"eng_pushrod_{i + 1}", [(x, CAM_Y, z0 - 0.004), (x, CAM_Y, z0 + 0.004),
                                          (x, PUSH_Y, z1 - 0.006), (x, PUSH_Y, z1)],
                 [0.005, 0.0036, 0.0036, 0.005], seg=10, mat="steel_brushed", asm=PR)
    return H


def _rocker_cover(E):
    RC = Asm("eng_rocker_cover", "Rocker cover", G, parent=E, out=(0, 0, 1), info={
        "Material": "cast aluminium, ribbed",
        "Fixing": "3 nuts",
    })
    x0, x1, yw = XF + 0.008, XR - 0.008, 0.090
    O = lambda g: _outline(x0, x1, -yw, yw, g)
    zb, tt = Z_HEAD1 + 0.002, 0.004
    rings = [(O(-0.010), Z_RC - tt), (O(-0.0055), Z_RC - tt - 0.002), (O(-0.0035), Z_RC - tt - 0.007), (O(-0.0032), zb),
             (O(0.0040), zb), (O(0.0040), zb + 0.007), (O(0.0030), zb + 0.008), (O(0.0), zb + 0.0085), (O(0.0), Z_RC - 0.012), (O(-0.0010), Z_RC - 0.007),
             (O(-0.0038), Z_RC - 0.0030), (O(-0.0085), Z_RC - 0.0008), (O(-0.0120), Z_RC)]
    body = _shell("rc", rings, mat="alu_cast", smooth=35)
    lib.boolean_cut(body, [lib.cyl("c", (XFILL, 0, Z_RC - 0.02), (XFILL, 0, Z_RC + 0.02), 0.0215, seg=32)])     # before the ribs are joined on
    p = [body]
    xb = [0.040, 0.158, x1 - 0.022]                    # fixing studs
    xfill = XFILL                                      # oil filler
    plq = (0.205, 0.325)                               # "Tdi" lettering in the rear half
    zt = Z_RC + 0.0045
    for k in range(-5, 6):                             # longitudinal ribs
        y = k * 0.0135
        segs = [(xfill + 0.040 if abs(y) < 0.034 else x0 + 0.030 + max(0, abs(y) - 0.055), plq[0] - 0.008)]
        if abs(y) > 0.026:
            segs.append((plq[0] - 0.008, x1 - 0.016))
        for (a, b) in segs:
            cutx = [(x - 0.017, x + 0.017) for x in xb if abs(y) < 0.016]
            if y < -0.046:                              # the ribs stop at the injector notches
                cutx += [(c - 0.024, c + 0.024) for c in CYL]
            runs = [(a, b)]
            for (u, v) in cutx:
                runs = [q for (m, n) in runs for q in ((m, min(n, u)), (max(m, v), n)) if q[1] - q[0] > 0.008]
            for (m, n) in runs:
                p.append(lib.box("rc", m, n, y - 0.0022, y + 0.0022, Z_RC - 0.002, zt, mat="alu_cast", bevel=0.0012))
    for x in xb:
        p.append(lib.cyl("rc", (x, 0, Z_RC - 0.004), (x, 0, Z_RC + 0.003), 0.013, mat="alu_cast",
                         seg=20, edge=0.001))
    p.append(lib.ring("rc", (xfill, 0, Z_RC - 0.002), (xfill, 0, Z_RC + 0.012), 0.029, 0.0215,
                      mat="alu_cast", seg=32))
    # breather stub (hose from the side cover) and the seat of the cyclone, both on the pump side
    p.append(lib.tube("rc", [(XBR, -yw + 0.002, 1.096), (XBR, -yw - 0.030, 1.096)], 0.0088, seg=16, mat="alu_cast"))
    p.append(lib.ring("rc", (XBR, -yw - 0.029, 1.096), (XBR, -yw - 0.025, 1.096), 0.0100, 0.0085, seg=16, mat="alu_cast"))
    p.append(lib.cyl("rc", (XCY, -yw + 0.002, 1.090), (XCY, -yw - 0.008, 1.090), 0.0135, seg=20, mat="alu_cast", edge=0.001))
    p.append(lib.cyl("rc", (XCY + 0.022, -yw + 0.002, 1.090), (XCY + 0.022, -yw - 0.008, 1.090), 0.0070, seg=14, mat="alu_cast"))
    J("eng_rocker_cover_casting", p, RC)
    _put_text("eng_rocker_cover_logo", "TDi", 0.050, 0.0045, (plq[0] + plq[1]) / 2, 0.0, Z_RC, "alu", RC)
    hexes("eng_rocker_cover_nuts", [(x, 0, Z_RC + 0.003) for x in xb], (0, 0, 1), r=0.0075,
          h=0.008, washer=0.011, mat="steel", asm=RC)
    lib.prism("eng_rocker_cover_gasket", O(0.0035), "XY", Z_HEAD1, Z_HEAD1 + 0.002, holes=[O(-0.0030)], mat="rubber", asm=RC, bevel=0)

    OC = Asm("eng_oil_cap", "Oil filler cap", G, parent=RC, out=(0, 0, 1))
    grip = []                                           # eight-lobed yellow cap
    for k in range(96):
        a = 2 * math.pi * k / 96
        rr = 0.0375 - 0.0042 * (0.5 - 0.5 * math.cos(8 * a)) ** 2.2
        grip.append((rr * math.cos(a), rr * math.sin(a)))
    sc = lambda f, z: [(xfill + f * u, f * v, z) for u, v in grip]
    z0 = Z_RC + 0.0225
    c1 = lib.loft("oc", [sc(0.93, z0), sc(0.99, z0 + 0.001), sc(1.0, z0 + 0.004), sc(1.0, z0 + 0.013), sc(0.985, z0 + 0.0155), sc(0.94, z0 + 0.017),
                         sc(0.80, z0 + 0.0172), sc(0.77, z0 + 0.0160), sc(0.40, z0 + 0.0163)], mat="eng_cap_yellow", smooth=35)
    c2 = lib.ring("oc", (xfill, 0, Z_RC + 0.0125), (xfill, 0, z0 + 0.002), 0.0275, 0.018, mat="eng_cap_yellow", seg=32)
    c3 = lib.cyl("oc", (xfill, 0, Z_RC - 0.004), (xfill, 0, Z_RC + 0.014), 0.0195, mat="eng_cap_yellow", seg=28)
    # oil can symbol
    sym = [lib.prism("oc", [(xfill - 0.010, 0.004), (xfill + 0.007, 0.004), (xfill + 0.009, -0.004), (xfill - 0.010, -0.004)], "XY", z0 + 0.0155, z0 + 0.0172,
                     mat="eng_cap_yellow", bevel=0.0004),
           lib.tube("oc", [(xfill - 0.010, -0.002, z0 + 0.0166), (xfill - 0.018, 0.005, z0 + 0.0166)], 0.0011, seg=6, mat="eng_cap_yellow"),
           lib.tube("oc", [(xfill + 0.008, 0.003, z0 + 0.0166), (xfill + 0.014, 0.002, z0 + 0.0166), (xfill + 0.009, -0.003, z0 + 0.0166)], 0.0009, seg=6,
                    mat="eng_cap_yellow")]
    J("eng_oil_cap_body", [c1, c2, c3] + sym, OC)
    return RC


# ---------------------------------------------------------------------------
# fuel system on the engine: injection pump, injectors, pipes, glow plugs, lift pump
# ---------------------------------------------------------------------------
def _fuel(E, H):
    py, pz = T_PUMP[0], T_PUMP[1]
    IP = Asm("eng_injection_pump", "Bosch VE injection pump", G, parent=E, out=(0, -1, 0), info={
        "Type": "rotary distributor pump",
        "Drive": "timing belt",
        "Compensator": "boost pressure",
    })
    b = [lib.prism("ip", hull([(py, pz, 0.050), (py + 0.045, pz + 0.045, 0.012),
                               (py - 0.045, pz - 0.045, 0.012), (py + 0.04, pz - 0.05, 0.012)]),
                   "YZ", XF, XF + 0.010, mat="alu_cast", bevel=0.002),
         xlathe("ip", [(0.0, 0.0), (0.043, 0.0), (0.043, 0.024), (0.040, 0.028), (0.0, 0.028)], XF + 0.008, py, pz, seg=36, mat="alu_cast"),
         lib.box("ip", XF + 0.026, XF + 0.100, py - 0.040, py + 0.040, pz - 0.044, pz + 0.038,
                 mat="alu_cast", bevel=0.009, bevel_seg=3),
         lib.box("ip", XF + 0.018, XF + 0.098, py - 0.036, py + 0.036, pz + 0.030, pz + 0.060,
                 mat="alu_cast", bevel=0.005, bevel_seg=3),
         xlathe("ip", [(0.0, 0.0), (0.036, 0.0), (0.036, 0.020), (0.030, 0.024), (0.030, 0.060),
                       (0.024, 0.064), (0.0, 0.064)], XF + 0.098, py, pz - 0.004, seg=36,
                mat="cast_iron")]
    for z in (pz - 0.028, pz - 0.010, pz + 0.010):               # casting ribs on the outboard face
        b.append(lib.box("ip", XF + 0.034, XF + 0.094, py - 0.0425, py - 0.038, z - 0.0018, z + 0.0018, mat="alu_cast", bevel=0.001))
    for sx in (XF + 0.024, XF + 0.092):                          # governor cover screw pillars
        for sy in (-1, 1):
            b.append(lib.cyl("ip", (sx, py + sy * 0.032, pz + 0.036), (sx, py + sy * 0.032, pz + 0.062), 0.0058, seg=12, mat="alu_cast"))
    J("eng_injection_pump_body", b, IP)
    hexes("eng_injection_pump_cover_screws", [(sx, py + sy * 0.032, pz + 0.062) for sx in (XF + 0.024, XF + 0.092) for sy in (-1, 1)], (0, 0, 1), r=0.0042,
          h=0.004, asm=IP)
    # boost compensator: round cast cap nearly as wide as the pump, four screws (IPC p.157)
    lx, ly, lz = XF + 0.050, py + 0.002, pz + 0.060
    cp = [zlathe("ip", [(0.0, 0.0), (0.0295, 0.0), (0.0315, 0.002), (0.0315, 0.008), (0.0325, 0.009), (0.0325, 0.013), (0.0310, 0.015), (0.022, 0.0225), (0.012, 0.0245), (0.0, 0.0245)],
                 lx, ly, lz, seg=44, mat="alu_cast")]
    qs = []
    for k in range(4):
        a = math.pi / 4 + k * math.pi / 2
        qs.append((lx + 0.0315 * math.cos(a), ly + 0.0315 * math.sin(a), lz + 0.015))
        cp.append(lib.cyl("ip", (qs[-1][0], qs[-1][1], lz + 0.001), qs[-1], 0.0062, seg=14, mat="alu_cast", edge=0.001))
    J("eng_injection_pump_boost_capsule", cp, IP)
    hexes("eng_injection_pump_boost_screws", qs, (0, 0, 1), r=0.0042, h=0.004, asm=IP)
    hexes("eng_injection_pump_boost_union", [(lx, ly, lz + 0.0243)], (0, 0, 1), r=0.0065, h=0.006, mat="brass", asm=IP)
    xr = XF + 0.162
    dv = [(xr, py + dy, pz - 0.004 + dz) for dy, dz in ((0.015, 0.015), (0.015, -0.015), (-0.015, 0.015), (-0.015, -0.015))]
    d = [lib.cyl("ip", (xr - 0.012, p[1], p[2]), (xr + 0.010, p[1], p[2]), 0.0072, seg=6,
                 mat="steel", smooth=None) for p in dv]
    d.append(lib.cyl("ip", (xr - 0.002, py, pz - 0.004), (xr + 0.005, py, pz - 0.004), 0.0070, seg=6, mat="steel", smooth=None))
    J("eng_injection_pump_delivery_valves", d, IP)
    # fuel cut-off solenoid with its lead
    so = [lib.cyl("ip", (XF + 0.124, py + 0.010, pz + 0.020), (XF + 0.124, py + 0.010, pz + 0.052), 0.0105, seg=20, mat="zinc", edge=0.002),
          lib.cyl("ip", (XF + 0.124, py + 0.010, pz + 0.052), (XF + 0.124, py + 0.010, pz + 0.062), 0.0062, seg=14, mat="plastic_black", edge=0.001)]
    J("eng_injection_pump_solenoid", so, IP)
    # throttle lever with its return spring and stop screws, outboard side of the cover
    ty = py - 0.0365
    tx = XF + 0.040
    lv = [lib.cyl("ip", (tx, ty + 0.006, pz + 0.046), (tx, ty - 0.016, pz + 0.046), 0.0060, seg=14, mat="steel"),
          lib.prism("ip", hull([(tx, pz + 0.046, 0.0095), (tx + 0.034, pz + 0.076, 0.0055)]), "XZ", ty - 0.0140, ty - 0.0110, mat="zinc", bevel=0.0006),
          lib.prism("ip", hull([(tx, pz + 0.046, 0.0090), (tx - 0.020, pz + 0.030, 0.0050)]), "XZ", ty - 0.0085, ty - 0.0060, mat="zinc", bevel=0.0006),
          lib.cyl("ip", (tx + 0.034, ty - 0.011, pz + 0.076), (tx + 0.034, ty - 0.022, pz + 0.076), 0.0045, seg=12, mat="steel"),
          lib.spring("ip", (tx + 0.028, ty - 0.0078, pz + 0.066), 0.0040, 0.0008, 0.042, turns=11, seg=5, per_turn=12, axis=(0.55, 0, -0.84), mat="steel"),
          lib.cyl("ip", (tx + 0.051, ty + 0.004, pz + 0.031), (tx + 0.051, ty - 0.0110, pz + 0.031), 0.0032, seg=10, mat="steel"),
          lib.spring("ip", (tx, ty - 0.0055, pz + 0.046), 0.0080, 0.0010, 0.0055, turns=3, seg=5, per_turn=16, axis=(0, 1, 0), mat="steel")]
    J("eng_injection_pump_throttle_lever", lv, IP)
    hexes("eng_injection_pump_lever_nut", [(tx, ty - 0.0160, pz + 0.046)], (0, -1, 0), r=0.0062, h=0.004, asm=IP)
    lib.bolt_circle("eng_injection_pump_nuts", (XF + 0.010, py, pz), (1, 0, 0), 0.052, 3, 0.0065,
                    0.006, mat="zinc", asm=IP, phase=0.6)
    # fuel inlet and return unions with banjos
    hexes("eng_injection_pump_inlet_union", [(XF + 0.080, py - 0.040, pz + 0.018)], (0, -1, 0),
          r=0.0075, h=0.0095, mat="brass", asm=IP)
    hexes("eng_injection_pump_return_union", [(XF + 0.089, py + 0.013, pz + 0.060)], (0, 0, 1), r=0.0065, h=0.012, mat="brass", asm=IP)
    # rear support bracket: triangular plate to the block (2 nuts, 2 screws)
    RB = Asm("eng_injection_pump_bracket", "Injection pump rear bracket", G, parent=IP, out=(1, -0.2, -0.4))
    xq = XF + 0.128
    br = [lib.prism("rb", hull([(py - 0.024, pz - 0.050, 0.009), (py + 0.024, pz - 0.050, 0.009), (-0.136, pz - 0.098, 0.009)]), "YZ", xq, xq + 0.005,
                    holes=[lib.circle2d(py + 0.034, pz - 0.066, 0.010, 18)], mat="zinc", bevel=0.001),
          lib.box("rb", xq, xq + 0.026, -0.1335, -0.1285, pz - 0.112, pz - 0.066, mat="zinc", bevel=0.001),
          lib.prism("rb", hull([(py - 0.022, pz - 0.050, 0.0085), (py + 0.022, pz - 0.050, 0.0085), (py - 0.020, pz - 0.034, 0.006), (py + 0.020, pz - 0.034, 0.006)]),
                    "YZ", xq - 0.006, xq, mat="cast_iron", bevel=0.001)]
    J("eng_injection_pump_bracket_plate", br, RB)
    hexes("eng_injection_pump_bracket_nuts", [(xq + 0.005, py - 0.022, pz - 0.050), (xq + 0.005, py + 0.022, pz - 0.050)], (1, 0, 0), r=0.0062, h=0.006, washer=0.009, asm=RB)
    hexes("eng_injection_pump_bracket_screws", [(xq + 0.016, -0.1335, pz - 0.100), (xq + 0.016, -0.1335, pz - 0.078)], (0, -1, 0), r=0.0060, h=0.006, washer=0.0085, asm=RB)

    # injectors -------------------------------------------------------------------
    INJ = Asm("eng_injectors", "Injectors", G, parent=H, out=(0, -0.45, 0.9), info={
        "Quantity": "4",
        "Injection": "direct, into the piston bowl",
    })
    ax = INJ_AX
    Lz = INJ_L
    tops = []
    for i, c in enumerate(CYL):
        base = INJ_B(c)
        lib.lathe(f"eng_injector_{i + 1}",
                  [(0.0, 0.0), (0.003, 0.0), (0.0042, 0.010), (0.0082, 0.014), (0.0082, 0.070),
                   (0.0112, 0.074), (0.0112, 0.100), (0.0120, 0.102), (0.0120, 0.118),
                   (0.0090, 0.121), (0.0075, 0.123), (0.0075, Lz - 0.012), (0.006, Lz - 0.010), (0.006, Lz),
                   (0.0, Lz)], origin=base, axis=ax, seg=24, mat="steel", asm=INJ)
        tops.append(base + ax * Lz)
        hexes(f"eng_injector_{i + 1}_nut", [base + ax * 0.103], ax, r=0.0126, h=0.012,
              mat="eng_passivated", asm=INJ)
    cl, ns, bj = [], [], []
    yc = -0.1070
    for c in CYL:                       # clamp fork, stud nut and dowel
        x = c + 0.0275
        cl.append(lib.prism("cl", lib.fillet2d([(c + 0.0138, yc + 0.0100), (x + 0.009, yc + 0.0100), (x + 0.009, yc - 0.0085), (c - 0.010, yc - 0.0085),
                                                (c - 0.010, yc - 0.0030), (c + 0.0060, yc - 0.0020)], 0.0030, 3), "XY", Z_HEAD1 + 0.0085, Z_HEAD1 + 0.0150, mat="steel_dark", bevel=0.001))
        cl.append(lib.cyl("cl", (x, yc, Z_HEAD1 - 0.001), (x, yc, Z_HEAD1 + 0.024), 0.0040, seg=12, mat="steel"))
        cl.append(lib.cyl("cl", (x + 0.0055, yc + 0.0052, Z_HEAD1 - 0.001), (x + 0.0055, yc + 0.0052, Z_HEAD1 + 0.010), 0.0022, seg=10, mat="steel"))
        ns.append((x, yc, Z_HEAD1 + 0.0150))
    J("eng_injector_clamps", cl, INJ)
    hexes("eng_injector_clamp_nuts", ns, (0, 0, 1), r=0.0062, h=0.006, washer=0.0080, asm=INJ)
    # spill return: banjo on every injector, hoses between them and a long tail (IPC p.159)
    SR = Asm("eng_spill_return", "Injector spill return hose", G, parent=E, out=(0, -1, 0.6), info={"Purpose": "returns excess fuel to the tank line"})
    bp = []
    for c in CYL:
        q = INJ_B(c) + ax * 0.1255
        o = Vector((0, -0.92, -0.39)).normalized()
        bj += [lib.lathe("bj", [(0.0077, 0.0), (0.0108, 0.0), (0.0108, 0.0060), (0.0077, 0.0060)], origin=q, axis=ax, seg=20, closed=True, mat="brass"),
               lib.cyl("bj", q + ax * 0.003 + o * 0.0095, q + ax * 0.003 + o * 0.0190, 0.0030, seg=10, mat="brass")]
        bp.append(q + ax * 0.003 + o * 0.0180)
    for a, b_ in zip(bp[:-1], bp[1:]):
        dn = Vector((0, -0.012, -0.010))
        bj.append(lib.tube("bj", [a, a + dn + Vector((0.006, 0, 0)), b_ + dn - Vector((0.006, 0, 0)), b_], 0.0033, seg=8, fillet=0.010, mat="rubber_hose"))
    t0 = Vector((XF + 0.089, py + 0.013, pz + 0.070))
    bj.append(lib.tube("bj", [bp[0], bp[0] + Vector((-0.012, -0.014, -0.006)), Vector((-0.052, -0.152, 1.020)), Vector((-0.032, -0.166, 0.990)), t0 + Vector((0.003, 0.010, 0.006)),
                              t0 + Vector((0, 0.002, 0.0))], 0.0033, seg=8, fillet=0.016, mat="rubber_hose"))
    bj.append(lib.lathe("bj", [(0.0038, -0.003), (0.0085, -0.003), (0.0085, 0.003), (0.0038, 0.003)], origin=t0, axis=(0, 0, 1), seg=18, closed=True, mat="brass"))
    J("eng_spill_return_hose", bj, SR)

    # high-pressure pipes (IPC p.159): out of the injectors, down the side of the block in two pairs,
    # then together to the pump, held by four- and two-pipe clamps
    HP = Asm("eng_injector_pipes", "High-pressure injector pipes", G, parent=E,
             out=(0, -1, 0.5), info={"Quantity": "4, equal length",
                                     "Material": "steel"})
    mid = [[(-0.032, -0.150, 1.082), (0.036, -0.155, 0.985), (0.070, -0.158, 0.950)],
           [(0.058, -0.155, 1.072), (0.060, -0.166, 0.990), (0.078, -0.170, 0.950)],
           [(0.187, -0.150, 1.075), (0.180, -0.160, 0.985), (0.120, -0.181, 0.950)],
           [(0.284, -0.150, 1.078), (0.194, -0.163, 0.985), (0.130, -0.194, 0.950)]]
    for i, c in enumerate(CYL):
        s = Vector(dv[i]) + Vector((0.010, 0, 0))
        t = tops[i]
        pts = [s, s + Vector((0.022, 0, 0.002))] + [Vector(q) for q in mid[i][::-1]] + [Vector((c, -0.1240, 1.1080)), t + ax * 0.016, t - ax * 0.002]
        lib.tube(f"eng_injector_pipe_{i + 1}", pts, 0.0030, seg=10, fillet=0.018, fillet_n=6, mat="steel_brushed", asm=HP)
    hexes("eng_injector_pipe_unions", [Vector(dv[k]) + Vector((0.009, 0, 0)) for k in range(4)],
          (1, 0, 0), r=0.0072, h=0.012, mat="eng_passivated", asm=HP)
    hexes("eng_injector_pipe_unions_top", [t - ax * 0.003 for t in tops], ax, r=0.0075, h=0.013,
          mat="eng_passivated", asm=HP)
    cp = []
    for (a, b_, x) in ((0, 1, None), (2, 3, None)):
        q0, q1 = (Vector(mid[a][1]) + Vector(mid[a][0])) / 2, (Vector(mid[b_][1]) + Vector(mid[b_][0])) / 2
        u = (q1 - q0).normalized()
        w = (Vector(mid[a][0]) - Vector(mid[a][1])).normalized()
        n = u.cross(w).normalized()
        c = (q0 + q1) / 2
        L = (q1 - q0).length / 2 + 0.006
        for s in (-1, 1):
            sec = [[c + u * (sx * L) + w * (wz * 0.0055) + n * (s * nn) for wz, nn in ((-1, 0.0024), (1, 0.0024), (1, 0.0044), (-1, 0.0044))] for sx in (-1, 1)]
            cp.append(lib.loft("cp", sec, mat="zinc"))
        cp.append(hexes("cp", [c + n * 0.0044], n, r=0.0045, h=0.005))
    J("eng_injector_pipe_clamps", cp, HP)

    # glow plugs -------------------------------------------------------------------
    GP = Asm("eng_glow_plugs", "Glow plugs", G, parent=H, out=(0, -1, 0.2), info={
        "Quantity": "4",
        "Purpose": "aid cold starting",
    })
    term, nut = [], []
    for i, c in enumerate(CYL):
        base = GP_B(c)
        lib.lathe(f"eng_glow_plug_{i + 1}", [(0.0, 0.0), (0.0025, 0.0), (0.0025, 0.025), (0.0048, 0.027), (0.0048, 0.040), (0.0070, 0.0402),
                                             (0.0070, 0.047), (0.0030, 0.048), (0.0030, 0.060), (0.0, 0.060)], origin=base, axis=GP_AX, seg=6,
                  mat="eng_passivated", asm=GP, smooth=None)
        term.append(base + GP_AX * 0.0515)
        nut.append(base + GP_AX * 0.0535)
    hexes("eng_glow_plug_nuts", nut, GP_AX, r=0.0045, h=0.0035, asm=GP)
    J("eng_glow_plug_eyelets", [lib.lathe("g", [(0.0031, 0.0), (0.0052, 0.0), (0.0052, 0.0012), (0.0031, 0.0012)], origin=t, axis=GP_AX, seg=14, closed=True, mat="copper")
                                for t in term], GP)
    dz = Vector((0, 0.002, -0.0045))
    wire = [term[0] + dz]
    for k in range(3):
        a, b_ = term[k] + dz, term[k + 1] + dz
        if k == 1:                                         # round the outside of the cyclone drain hose
            wire += [Vector((XCY - 0.012, a.y - 0.002, a.z - 0.006)), Vector((XCY - 0.004, -0.1600, a.z - 0.008)), Vector((XCY + 0.008, -0.1600, a.z - 0.008)),
                     Vector((XCY + 0.026, a.y - 0.002, a.z - 0.006)), b_]
        elif k == 0:                                       # behind the breather hose
            wire += [Vector((XBR - 0.016, -0.1220, a.z - 0.010)), Vector((XBR + 0.016, -0.1220, a.z - 0.010)), b_]
        else:
            wire += [(a + b_) / 2 + Vector((0, 0, -0.006)), b_]
    J("eng_glow_plug_lead", [lib.tube("g", wire, 0.0021, seg=8, fillet=0.006, mat="rubber_hose"),
                             lib.tube("g", [term[3] + dz, term[3] + Vector((0.022, 0, -0.010)), (0.390, -0.1250, 0.985), (0.4225, -0.1050, 1.000), (0.4225, -0.0980, 1.040)],
                                      0.0024, seg=8, fillet=0.010, mat="rubber_hose"),
                             lib.box("g", 0.4155, 0.4295, -0.106, -0.090, 1.036, 1.062, mat="plastic_black", bevel=0.002),
                             lib.box("g", XR, 0.4170, -0.103, -0.093, 1.0405, 1.0435, mat="zinc", bevel=0.0005)], GP)

    # lift pump --------------------------------------------------------------------
    LP = Asm("eng_lift_pump", "Fuel lift pump", G, parent=E, out=(0, -1, 0), info={
        "Type": "mechanical, diaphragm",
        "Drive": "from the camshaft",
    })
    lx, lz = 0.225, CAM_Z - 0.020
    yb = -0.128
    b = [lib.prism("lp", hull([(lx - 0.028, lz, 0.010), (lx + 0.028, lz, 0.010), (lx, lz, 0.020)]),
                   "XZ", yb - 0.008, yb, mat="alu_cast", bevel=0.0015),
         lib.cyl("lp", (lx, yb - 0.006, lz), (lx, yb - 0.040, lz + 0.004), 0.017, mat="alu_cast",
                 seg=20),
         zlathe("lp", [(0.0, -0.018), (0.016, -0.018), (0.022, -0.010), (0.024, 0.008),
                       (0.034, 0.012), (0.034, 0.020), (0.030, 0.022), (0.026, 0.036),
                       (0.012, 0.042), (0.0, 0.042)], lx, yb - 0.046, lz, seg=32, mat="alu_cast")]
    J("eng_lift_pump_body", b, LP)
    lib.bolt_circle("eng_lift_pump_screws", (lx, yb - 0.046, lz + 0.020), (0, 0, 1), 0.0300, 6, 0.0032, 0.0035, mat="zinc", asm=LP)
    hexes("eng_lift_pump_unions", [(lx - 0.012, yb - 0.046, lz + 0.040),
                                   (lx + 0.014, yb - 0.046, lz + 0.038)], (0, 0, 1), r=0.007,
          h=0.014, mat="brass", asm=LP)
    hexes("eng_lift_pump_bolts", [(lx - 0.028, yb - 0.008, lz), (lx + 0.028, yb - 0.008, lz)],
          (0, -1, 0), r=0.0055, h=0.005, asm=LP)
    lib.tube("eng_lift_pump_priming_lever", [(lx, yb - 0.046, lz - 0.016), (lx, yb - 0.050, lz - 0.030),
                                             (lx + 0.03, yb - 0.052, lz - 0.034)], 0.003, seg=8,
             mat="zinc", asm=LP)


# ---------------------------------------------------------------------------
# manifolds
# ---------------------------------------------------------------------------
def _manifolds(E):
    IM = Asm("eng_inlet_manifold", "Inlet manifold", G, parent=E, out=(0, 1, 0.4), info={
        "Material": "cast aluminium, ribbed",
        "Inlet": "charge air from the intercooler",
    })
    yp, zp = 0.2025, 1.038
    x0, x1 = -0.055, 0.325
    sec = lambda x, w, h, dz=0.0: [(x, y, z) for y, z in lib.rect2d(yp - w, yp + w, zp + dz - h, zp + dz + h, min(w, h) * 0.55, 6)]
    p = [lib.loft("im", [sec(x0 - 0.002, 0.024, 0.024), sec(x0 + 0.004, 0.031, 0.028), sec(x0 + 0.030, 0.041, 0.033), sec(x0 + 0.070, 0.043, 0.034),
                         sec(x1 - 0.060, 0.043, 0.034), sec(x1 - 0.020, 0.040, 0.032), sec(x1 - 0.004, 0.034, 0.026), sec(x1, 0.028, 0.020)], mat="alu_cast", smooth=35)]
    for k in range(-2, 3):
        y = yp + k * 0.0145
        for (a, b) in (((x0 + 0.012, 0.095), (0.180, x1 - 0.012)) if abs(k) < 2 else
                       ((x0 + 0.012, x1 - 0.012),)):
            p.append(lib.box("im", a, b, y - 0.0022, y + 0.0022, zp + 0.030, zp + 0.039,
                             mat="alu_cast", bevel=0.0012))
    p.append(lib.sphere("im", (0.1375, yp, zp + 0.034), 0.036, seg=28, rings=10,
                        scale=(1.0, 0.56, 0.10), mat="alu_cast"))
    ix, iy, iz = _d(S.P_INLET_MANIFOLD)
    p.append(lib.lathe("im", [(0.020, 0.0), (0.026, 0.0), (0.026, 0.030), (0.0275, 0.032),
                              (0.0275, 0.036), (0.026, 0.038), (0.026, x0 - ix),
                              (0.020, x0 - ix)], origin=(x0 + 0.004, yp, zp), axis=(-1, 0, 0),
                       seg=28, closed=True, mat="alu_cast"))
    pairs = [(VX[1], VX[2]), (VX[5], VX[6])]
    for (xa, xb) in pairs:
        for x in (xa, xb):                             # separate round runners (IPC p.160)
            p.append(lib.tube("im", [(x, HEAD_YR + 0.003, 1.005), (x, 0.128, 1.006), (x + (0.004 if x == xa else -0.004), 0.150, 1.020),
                                     (x + (0.004 if x == xa else -0.004), yp - 0.028, zp - 0.004)], 0.0198, seg=22, fillet=0.018, mat="alu_cast"))
        xm_ = (xa + xb) / 2
        p.append(lib.box("im", xm_ - 0.006, xm_ + 0.006, HEAD_YR + 0.004, yp - 0.036, 1.000, 1.024, mat="alu_cast", bevel=0.003))
        p.append(lib.prism("im", lib.fillet2d([(xa - 0.034, 1.018), (xa - 0.022, 1.032), (xb + 0.012, 1.032), (xb + 0.034, 0.996), (xb + 0.022, 0.980),
                                               (xa - 0.014, 0.980)], 0.007, 4), "XZ", HEAD_YR, HEAD_YR + 0.009, mat="alu_cast", bevel=0.0015))
    p.append(lib.cyl("im", (x1 - 0.045, yp + 0.036, zp), (x1 - 0.045, yp + 0.052, zp), 0.010, seg=16, mat="alu_cast", edge=0.002))
    J("eng_inlet_manifold_casting", p, IM)
    _put_text("eng_inlet_manifold_logo_1", "LAND-", 0.0135, 0.002, 0.1335, yp - 0.0060, zp + 0.0365, "alu", IM)
    _put_text("eng_inlet_manifold_logo_2", "-ROVER", 0.0135, 0.002, 0.1415, yp + 0.0060, zp + 0.0365, "alu", IM)
    pts = []
    for (xa, xb) in pairs:
        pts += [(xa - 0.026, HEAD_YR + 0.009, 1.021), (xb + 0.026, HEAD_YR + 0.009, 0.991)]
    hexes("eng_inlet_manifold_nuts", pts, (0, 1, 0), r=0.006, h=0.006, washer=0.008, asm=IM)

    EM = Asm("eng_exhaust_manifold", "Exhaust manifold", G, parent=E, out=(0, 1, 0), info={
        "Material": "cast iron",
        "Outlet": "turbocharger turbine flange",
    })
    MAT = "eng_hot_iron"
    yl, zl = 0.168, 0.952
    ex = [VX[0], VX[3], VX[4], VX[7]]
    p = [lib.tube("em", [(ex[0], HEAD_YR + 0.004, 1.005), (ex[0], 0.150, 1.000),
                         (ex[0] + 0.022, yl, zl), (ex[3] - 0.022, yl, zl),
                         (ex[3], 0.150, 1.000), (ex[3], HEAD_YR + 0.004, 1.005)], 0.0215, seg=18,
                  fillet=0.032, fillet_n=7, mat=MAT)]
    for x in ex[1:3]:
        p.append(lib.tube("em", [(x, HEAD_YR + 0.004, 1.005), (x, 0.146, 1.000), (x, yl, zl + 0.004)],
                          0.019, seg=16, fillet=0.03, fillet_n=6, mat=MAT))
    fl = [hull([(x, 1.005, 0.0225), (x - 0.026, 1.020, 0.009), (x + 0.026, 0.990, 0.009)]) for x in (ex[0], ex[3])]
    fl.append(hull([(ex[1], 1.005, 0.0225), (ex[2], 1.005, 0.0225), ((ex[1] + ex[2]) / 2, 0.977, 0.009)]))      # wide centre flange
    for o in fl:
        p.append(lib.prism("em", o, "XZ", HEAD_YR, HEAD_YR + 0.010, mat=MAT, bevel=0.0015))
    # take-off to the turbine
    ti = TW(TB_XT, TB_TAIL, TB_R + 0.001)
    p.append(lib.tube("em", [(ti.x, yl, zl + 0.002), (ti.x, (yl + ti.y) / 2 + 0.004, ti.z + 0.006),
                             (ti.x, ti.y - 0.006, ti.z)], 0.021, seg=16, fillet=0.02, mat=MAT))
    p.append(lib.prism("em", lib.rect2d(ti.x - 0.030, ti.x + 0.030, ti.z - 0.027, ti.z + 0.027,
                                        0.008), "XZ", ti.y - 0.008, ti.y, mat=MAT, bevel=0.0015))
    J("eng_exhaust_manifold_casting", p, EM)
    pts = []
    for x in (ex[0], ex[3]):
        pts += [(x - 0.026, HEAD_YR + 0.010, 1.020), (x + 0.026, HEAD_YR + 0.010, 0.990)]
    pts += [((ex[1] + ex[2]) / 2, HEAD_YR + 0.010, 1.018), ((ex[1] + ex[2]) / 2, HEAD_YR + 0.010, 0.977)]
    hexes("eng_exhaust_manifold_nuts", pts, (0, 1, 0), r=0.0062, h=0.008, washer=0.0085,
          mat="steel_dark", asm=EM)
    return IM, EM


# ---------------------------------------------------------------------------
# turbocharger
# ---------------------------------------------------------------------------
def _wheel(name, x0, x1, y, z, r_big, r_small, n, big_first, **kw):
    """Radial compressor / turbine wheel: conical hub + flat blades."""
    L = x1 - x0
    bm = bmesh.new()
    seg = 20
    prof = [(0.0, 0.0), (r_big * 0.96, 0.0), (r_big * 0.96, L * 0.06), (r_big * 0.55, L * 0.30),
            (r_small * 0.45, L * 0.75), (r_small * 0.40, L), (0.0, L)]

    def X(dx):
        return x0 + dx if big_first else x1 - dx

    rings = []
    for (r, dx) in prof:
        if r < 1e-7:
            v = bm.verts.new((X(dx), y, z))
            rings.append([v] * seg)
        else:
            rings.append([bm.verts.new((X(dx), y + r * math.cos(2 * math.pi * j / seg),
                                        z + r * math.sin(2 * math.pi * j / seg)))
                          for j in range(seg)])
    for A, B in zip(rings[:-1], rings[1:]):
        for j in range(seg):
            vs = []
            for v in (A[j], A[(j + 1) % seg], B[(j + 1) % seg], B[j]):
                if v not in vs:
                    vs.append(v)
            if len(vs) >= 3:
                bm.faces.new(vs)
    blade = [(0.0, r_big * 0.5), (0.0, r_big), (L * 0.22, r_big), (L * 0.55, r_small * 1.08),
             (L, r_small), (L, r_small * 0.40), (L * 0.6, r_small * 0.5)]
    for k in range(n):
        a0 = 2 * math.pi * k / n
        loops = []
        for side in (-1, 1):
            loop = []
            for (dx, r) in blade:
                a = a0 + 0.9 * dx / L + side * 0.0009 / max(r, 0.004)
                loop.append(bm.verts.new((X(dx), y + r * math.cos(a), z + r * math.sin(a))))
            loops.append(loop)
        m = len(blade)
        bm.faces.new(loops[0])
        bm.faces.new(loops[1])
        for j in range(m):
            bm.faces.new((loops[0][j], loops[0][(j + 1) % m], loops[1][(j + 1) % m], loops[1][j]))
    return lib.obj_from_bm(name, bm, **kw)


def _turbo(E):
    T = Asm("eng_turbo", "Garrett T25 turbocharger", G, parent=E, out=(0, 1, 0), info={
        "Boost Control": "wastegate with pneumatic actuator",
        "Charge Air": "intercooled",
        "Lubrication": "engine oil, plain bearings",
    })
    # Everything rotationally symmetric is built in a design frame (shaft along +X from the
    # compressor eye at the origin, +Y = toward the engine) and moved with TB_M; the
    # connecting necks / pipes are built directly in world coordinates.
    R = TB_R
    O = Vector(_d(S.P_TURBO_AIR_IN))
    ox, oy, oz = _d(S.P_TURBO_AIR_OUT)
    xb, xt0, xt = TB_XB, TB_XT0, TB_XT

    def tf(ob):
        ob.data.transform(TB_M)
        return ob

    # compressor housing ------------------------------------------------------------
    CH = Asm("eng_turbo_compressor", "Compressor housing", G, parent=T,
             out=(0.6, 0.5, 0.5), info={"Material": "aluminium alloy"})
    p = [tf(xlathe("tc", [(0.021, 0.0), (0.0285, 0.0), (0.0285, 0.004), (0.0265, 0.006),
                          (0.0265, 0.016), (0.046, 0.022), (0.050, TB_XC),
                          (0.050, xb), (0.021, xb)], 0.0, 0, 0, seg=40, closed=True,
                   mat="alu_cast")),
         tf(volute("tc", TB_XC, 0, 0, R, 0.009, 0.019, -320, 320,
                   tail=[(TB_XC, R, 0.012)], mat="alu_cast"))]
    # inlet neck up to the air-cleaner hose (faces the hose coming round the back)
    n_in = (Vector((0.38, 0.25, 0.975)) - O).normalized()
    p.append(lib.tube("tc", [O, O - n_in * 0.004, O + Vector((-0.024, 0.004, -0.004)),
                             TW(0.010, 0, 0)], 0.0275, seg=20, fillet=0.02, mat="alu_cast"))
    p.append(lib.lathe("tc", [(0.0275, 0.0), (0.0295, 0.001), (0.0295, 0.005), (0.0275, 0.006)],
                       origin=O - n_in * 0.007, axis=n_in, seg=20, closed=True, mat="alu_cast"))
    p.append(bore(O, n_in, 0.0235))
    # outlet horn to the intercooler hose
    e_out = Vector((ox, oy, oz))
    d_out = Vector((-0.80, 0.55, 0.05)).normalized()
    p.append(lib.tube("tc", [TW(TB_XC, R, 0.008), TW(TB_XC, R + 0.002, 0.034),
                             e_out - d_out * 0.022, e_out], 0.019, seg=18, fillet=0.022,
                      fillet_n=6, mat="alu_cast"))
    p.append(lib.lathe("tc", [(0.019, 0.0), (0.021, 0.001), (0.021, 0.006), (0.019, 0.007)],
                       origin=e_out - d_out * 0.008, axis=d_out, seg=18, closed=True,
                       mat="alu_cast"))
    p.append(bore(e_out, d_out, 0.0155))
    J("eng_turbo_compressor_housing", p, CH)
    # centre housing + rotating group ---------------------------------------------------
    CC = Asm("eng_turbo_core", "Centre housing and rotating assembly", G, parent=T,
             out=(0, 1, 0), info={"Bearings": "plain, lubricated by engine oil"})
    c = [xlathe("cc", [(0.0, 0.0), (0.052, 0.0), (0.052, 0.005), (0.030, 0.009), (0.027, 0.020),
                       (0.027, 0.030), (0.037, 0.034), (0.037, 0.040), (0.0, 0.040)], xb, 0, 0,
                seg=36, mat="cast_iron"),
         lib.box("cc", xb + 0.012, xb + 0.030, -0.012, 0.012, 0.020, 0.033, mat="cast_iron",
                 bevel=0.002),
         lib.box("cc", xb + 0.010, xb + 0.032, -0.016, 0.016, -0.036, -0.022, mat="cast_iron",
                 bevel=0.002)]
    tf(J("eng_turbo_centre_housing", c, CC))
    RT = Asm("eng_turbo_rotor", "Rotor: compressor and turbine wheels", G, parent=CC,
             out=(0, 1, 0), info={"Wheels": "on a common shaft"})
    w1 = _wheel("rt", 0.010, xb - 0.001, 0, 0, 0.030, 0.019, 12, False, mat="alu", smooth=35)
    w2 = _wheel("rt", xb + 0.041, xb + 0.071, 0, 0, 0.028, 0.021, 10, True, mat="eng_hot_iron",
                smooth=35)
    sh = xcyl("rt", 0.006, xb + 0.072, 0, 0, 0.004, mat="steel", seg=12)
    nt = hexes("rt", [(0.010, 0, 0)], (-1, 0, 0), r=0.005, h=0.004, mat="steel")
    tf(J("eng_turbo_rotor_assembly", [w1, w2, sh, nt], RT))
    # turbine housing -----------------------------------------------------------------
    TH = Asm("eng_turbo_turbine", "Turbine housing", G, parent=T,
             out=(-0.7, 0.5, -0.3), info={"Material": "heat-resistant cast iron"})
    ti = TW(xt, TB_TAIL, R + 0.001)                 # centre of the turbine inlet flange
    p = [tf(xlathe("tt", [(0.022, 0.0), (0.046, 0.0), (0.048, xt - xt0), (0.046, 0.040),
                          (0.029, 0.046), (0.029, 0.052), (0.022, 0.052)], xt0, 0, 0, seg=40,
                   closed=True, mat="eng_hot_iron")),
         tf(volute("tt", xt, 0, 0, R + 0.001, 0.009, 0.020, 90 + 315, -315,
                   tail=[(xt, 0.030, R + 0.001), (xt, TB_TAIL, R + 0.001)], mat="eng_hot_iron")),
         lib.prism("tt", lib.rect2d(ti.x - 0.030, ti.x + 0.030, ti.z - 0.027, ti.z + 0.027,
                                    0.008), "XZ", ti.y, ti.y + 0.008, mat="eng_hot_iron",
                   bevel=0.0015)]
    J("eng_turbo_turbine_housing", p, TH)
    hexes("eng_turbo_turbine_nuts", [(ti.x + sx * 0.024, ti.y + 0.008, ti.z + sz * 0.021)
                                     for sx in (-1, 1) for sz in (-1, 1)], (0, 1, 0), r=0.0058,
          h=0.007, mat="steel_dark", asm=TH)
    # outlet elbow: down, then back under the turbo to the downpipe flange ------------------
    EL = Asm("eng_turbo_elbow", "Turbine outlet elbow", G, parent=T, out=(0, 0.4, -1),
             info={"Connects": "turbine to exhaust front pipe"})
    ex, ey, ez = _d(S.P_TURBO_EXH_OUT)
    xe = xt0 + 0.052
    fl = Vector((ex - 0.002, ey + 0.002, ez + 0.003))          # centre of the outlet flange
    dn = Vector((0.023, 0.0, -0.042)).normalized()
    a0, a1 = TW(xe, 0, 0), TW(xe + 0.026, 0, 0)
    path = [a0, a1, Vector((a1.x - 0.018, a1.y - 0.006, 0.820)),
            Vector((ex - 0.030, ey + 0.004, 0.846)), fl]
    p = [lib.tube("el", path, 0.023, seg=18, fillet=0.034, fillet_n=8, mat="eng_hot_iron"),
         tf(xlathe("el", [(0.023, 0.0), (0.040, 0.0), (0.040, 0.007), (0.023, 0.007)], xe, 0, 0,
                   seg=28, closed=True, mat="eng_hot_iron")),
         lib.lathe("el", [(0.019, 0.0), (0.041, 0.0), (0.041, 0.008), (0.019, 0.008)],
                   origin=fl - dn * 0.008, axis=dn, seg=3, closed=True, mat="eng_hot_iron",
                   smooth=None),
         bore(fl, dn, 0.0195)]
    J("eng_turbo_elbow_casting", p, EL)
    lib.bolt_circle("eng_turbo_elbow_studs", fl - dn * 0.004, dn, 0.031, 3, 0.004, 0.016,
                    hexagon=False, mat="steel_dark", asm=EL, phase=0.0)   # at the flange lobes
    # wastegate actuator (outboard, below the compressor) ----------------------------------
    WG = Asm("eng_turbo_wastegate", "Wastegate actuator", G, parent=T,
             out=(0, 1, -0.3), info={"Type": "pneumatic", "Operated By": "boost pressure"})
    ay, az = -0.050, -0.062
    tf(xlathe("eng_turbo_wastegate_can", [(0.0, 0.0), (0.007, 0.0), (0.007, 0.006),
                                          (0.024, 0.008), (0.027, 0.011), (0.027, 0.026),
                                          (0.0295, 0.027), (0.0295, 0.031), (0.027, 0.032),
                                          (0.027, 0.044), (0.023, 0.048), (0.006, 0.049),
                                          (0.006, 0.054), (0.0, 0.054)], 0.012, ay, az, seg=28,
              mat="eng_passivated", asm=WG))
    tf(lib.tube("eng_turbo_wastegate_rod", [(0.064, ay, az), (xt0 + 0.014, ay + 0.004, az + 0.006)],
                0.0028, seg=8, mat="steel", asm=WG))
    arm = [lib.cyl("wg", (xt0 + 0.014, -0.030, -0.040), (xt0 + 0.014, -0.046, -0.050), 0.007,
                   seg=12, mat="eng_hot_iron"),
           lib.tube("wg", [(xt0 + 0.014, ay + 0.004, az + 0.006), (xt0 + 0.014, -0.042, -0.048)],
                    0.004, seg=8, mat="steel_dark")]
    tf(J("eng_turbo_wastegate_lever", arm, WG))
    tf(lib.prism("eng_turbo_wastegate_bracket", [(0.026, az + 0.026), (0.046, az + 0.026),
                                                 (0.046, -0.030), (0.026, -0.030)], "XZ",
                 ay + 0.006, ay + 0.010, mat="zinc", asm=WG, bevel=0.001))
    tf(lib.tube("eng_turbo_wastegate_hose", [(0.012, ay, az), (0.002, ay, az),
                                             (0.000, ay + 0.004, az + 0.030),
                                             (0.022, -0.036, -0.030)], 0.004, seg=8,
                fillet=0.008, mat="rubber_hose", asm=WG))
    # oil feed and drain ---------------------------------------------------------------------
    OL = Asm("eng_turbo_oil_pipes", "Turbo oil feed and drain pipes", G, parent=T, out=(0, 0.3, -1),
             info={"Feed": "under pressure from the block", "Drain": "by gravity to the crankcase"})
    od = TW(xb + 0.021, 0, -0.034)
    of = TW(xb + 0.021, 0, 0.033)
    lib.tube("eng_turbo_oil_drain", [od, od + Vector((0.004, -0.012, -0.016)),
                                     Vector((od.x + 0.006, 0.160, 0.826)),
                                     Vector((od.x + 0.006, 0.106, 0.808))], 0.008, seg=12,
             fillet=0.03, mat="steel_dark", asm=OL)
    lib.tube("eng_turbo_oil_feed", [of, of + Vector((-0.004, 0, 0.012)),
                                    Vector((of.x + 0.010, 0.225, 0.922)),
                                    Vector((0.165, 0.130, 0.884)), Vector((0.165, 0.090, 0.872))],
             0.0032, seg=8, fillet=0.012, mat="steel_brushed", asm=OL)
    # unions where the two pipes enter the block
    hexes("eng_turbo_oil_unions", [(od.x + 0.006, 0.1080, 0.808)], (0, 1, 0), r=0.0125, h=0.010, mat="zinc", asm=OL)
    hexes("eng_turbo_oil_feed_union", [(0.165, 0.0900, 0.872)], (0, 1, 0), r=0.0075, h=0.011, mat="brass", asm=OL)
    xa = [od + Vector((0.0, 0.0, -0.002))]
    J("eng_turbo_oil_drain_flange", [lib.box("f", xa[0].x - 0.017, xa[0].x + 0.017, xa[0].y - 0.009, xa[0].y + 0.009, xa[0].z - 0.004, xa[0].z + 0.001, mat="zinc", bevel=0.002),
                                     hexes("f", [xa[0] + Vector((sx * 0.012, 0, -0.004)) for sx in (-1, 1)], (0, 0, -1), r=0.0048, h=0.004)], OL)
    return T


# ---------------------------------------------------------------------------
# alternator, PAS pump, vacuum pump, oil filter, starter
# ---------------------------------------------------------------------------
def _ancillaries(E):
    AL = Asm("eng_alternator", "Alternator", G, parent=E, out=(-0.3, 1, 0), info={
        "Drive": "multi-vee belt",
        "Location": "at the front, on the manifold side",
    })
    ay, az, ar = A_ALT
    xa = X_AB1 + 0.010
    b = [xlathe("al", [(0.0, 0.0), (0.020, 0.0), (0.030, 0.004), (0.058, 0.010), (0.062, 0.016),
                       (0.062, 0.036)], xa, ay, az, seg=40, mat="alu_cast"),
         xlathe("al", [(0.062, 0.070), (0.062, 0.096), (0.056, 0.106), (0.040, 0.110),
                       (0.0, 0.110)], xa, ay, az, seg=40, mat="alu_cast")]
    for k in range(18):                       # cooling slots suggested by ribs
        a = 2 * math.pi * k / 18
        for (x0, x1, r0, r1) in ((xa + 0.004, xa + 0.016, 0.036, 0.060),
                                 (xa + 0.098, xa + 0.108, 0.044, 0.058)):
            o = lib.box("al", x0, x1, ay + r0, ay + r1, az - 0.003, az + 0.003, mat="alu_cast",
                        bevel=0.001)
            o.data.transform(Matrix.Translation((0, ay, az)) @ Matrix.Rotation(a, 4, "X")
                             @ Matrix.Translation((0, -ay, -az)))
            b.append(o)
    # mounting lugs
    b.append(lib.prism("al", hull([(ay, az, 0.030), (ay - 0.040, az - 0.066, 0.012)]), "YZ",
                       xa + 0.006, xa + 0.030, mat="alu_cast", bevel=0.002))
    b.append(lib.prism("al", hull([(ay, az, 0.030), (ay - 0.040, az - 0.066, 0.012)]), "YZ",
                       xa + 0.082, xa + 0.100, mat="alu_cast", bevel=0.002))
    b.append(lib.prism("al", hull([(ay, az, 0.030), (ay + 0.020, az + 0.074, 0.010)]), "YZ",
                       xa + 0.006, xa + 0.018, mat="alu_cast", bevel=0.002))
    J("eng_alternator_housing", b, AL)
    xlathe("eng_alternator_stator", [(0.050, 0.036), (0.0635, 0.036), (0.0635, 0.070),
                                     (0.050, 0.070)], xa, ay, az, seg=40, closed=True,
           mat="steel_dark", asm=AL)
    xlathe("eng_alternator_rear_cover", [(0.0, 0.110), (0.040, 0.110), (0.040, 0.122),
                                         (0.034, 0.128), (0.0, 0.128)], xa, ay, az, seg=32,
           mat="plastic_black", asm=AL)
    vpulley("eng_alternator_pulley", X_AB0 - 0.002, X_AB1 + 0.002, ay, az, ar, hub_r=0.012,
            web=0.03, asm=AL)
    xcyl("eng_alternator_fan", X_AB1 + 0.003, X_AB1 + 0.008, ay, az, 0.050, mat="zinc", asm=AL,
         seg=32)
    hexes("eng_alternator_nut", [(X_AB0 - 0.002, ay, az)], (-1, 0, 0), r=0.010, h=0.007,
          mat="zinc", asm=AL)
    # bracket to the block
    br = [lib.prism("ab", [(0.1095, 0.700), (0.1095, 0.765), (ay - 0.030, az - 0.050),
                           (ay - 0.030, az - 0.082), (0.130, 0.700)], "YZ", XF + 0.004,
                    XF + 0.014, mat="steel_dark", bevel=0.0015),
          xcyl("ab", xa + 0.004, xa + 0.104, ay - 0.040, az - 0.066, 0.006, mat="zinc", seg=10),
          lib.prism("ab", hull([(ay + 0.020, az + 0.074, 0.009), (0.112, 0.893, 0.009)]), "YZ",
                    xa + 0.018, xa + 0.022, mat="steel_dark", bevel=0.001),
          xcyl("ab", xa + 0.020, XF - 0.0285, 0.112, 0.893, 0.0075, mat="zinc", seg=14),      # spacer to the pump bracket
          lib.prism("ab", lib.rect2d(0.1085, 0.1125, 0.690, 0.775, 0.0015), "YZ", XF + 0.004, XF + 0.056, mat="steel_dark", bevel=0.001)]
    J("eng_alternator_bracket", br, AL)
    hexes("eng_alternator_bracket_bolts", [(xa + 0.004, ay - 0.040, az - 0.066),
                                           (xa + 0.006, ay + 0.020, az + 0.074), (xa + 0.018, 0.112, 0.893)], (-1, 0, 0),
          r=0.008, h=0.006, asm=AL)
    hexes("eng_alternator_bracket_screws", [(XF + 0.0435, 0.1125, z) for z in (0.704, 0.760)], (0, 1, 0), r=0.007, h=0.006, washer=0.010, asm=AL)

    PS = Asm("eng_pas_pump", "Power steering pump", G, parent=E, out=(-0.3, -1, 0.3), info={
        "Type": "vane",
        "Drive": "multi-vee belt",
    })
    py, pz, pr = A_PAS
    xp = X_AB1 + 0.006
    b = [xlathe("ps", [(0.0, 0.0), (0.016, 0.0), (0.020, 0.004), (0.022, 0.014), (0.032, 0.020), (0.034, 0.026), (0.034, 0.046), (0.0, 0.046)], xp, py, pz,
                seg=36, mat="cast_iron"),
         lib.prism("ps", lib.fillet2d([(py - 0.036, pz - 0.034), (py + 0.034, pz - 0.034), (py + 0.034, pz + 0.036), (py - 0.036, pz + 0.036)], 0.012, 5), "YZ",
                   xp + 0.044, xp + 0.082, mat="cast_iron", bevel=0.004, bevel_seg=3),
         xlathe("ps", [(0.0, 0.0), (0.031, 0.0), (0.031, 0.006), (0.024, 0.010), (0.0, 0.010)], xp + 0.081, py, pz, seg=32, mat="cast_iron"),
         lib.prism("ps", hull([(py, pz + 0.042, 0.009), (py - 0.038, pz - 0.026, 0.009), (py + 0.038, pz - 0.026, 0.009)]), "YZ", xp + 0.028, xp + 0.037,
                   mat="cast_iron", bevel=0.0015),
         lib.cyl("ps", (xp + 0.062, py, pz + 0.030), (xp + 0.062, py, pz + 0.050), 0.012, mat="cast_iron", seg=18),
         lib.cyl("ps", (xp + 0.062, py, pz + 0.048), (xp + 0.062, py, pz + 0.068), 0.0085, mat="steel", seg=18),        # suction stub
         lib.cyl("ps", (xp + 0.062, py - 0.034, pz - 0.012), (xp + 0.062, py - 0.054, pz - 0.012),
                 0.0095, mat="steel", seg=6, smooth=None)]                                                                # pressure union
    J("eng_pas_pump_body", b, PS)
    lib.bolt_circle("eng_pas_pump_cover_bolts", (xp + 0.082, py, pz), (1, 0, 0), 0.036, 4, 0.0045,
                    0.005, mat="zinc", asm=PS, phase=math.pi / 4)
    vpulley("eng_pas_pump_pulley", X_AB0 - 0.002, X_AB1 + 0.002, py, pz, pr, hub_r=0.02, asm=PS)
    lib.bolt_circle("eng_pas_pump_pulley_bolts", (X_AB0 - 0.002, py, pz), (-1, 0, 0), 0.0125, 3,
                    0.0045, 0.004, mat="zinc", asm=PS)
    # C-shaped bracket plate in front of the timing cover, on spacers (IPC p.163)
    fp = [(py, pz + 0.042), (py - 0.038, pz - 0.026), (py + 0.038, pz - 0.026)]
    plo = hull([(fp[0][0], fp[0][1], 0.013), (fp[1][0], fp[1][1], 0.013), (-0.112, 0.658, 0.012), (-0.140, 0.775, 0.012)])
    br = [lib.prism("pb", plo, "YZ", xp + 0.0225, xp + 0.0275, holes=[lib.circle2d(py, pz, 0.0265, 28), lib.circle2d(py + 0.075, pz + 0.018, 0.014, 20)],
                    mat="steel_dark", bevel=0.001)]
    sp = [(-0.112, 0.658), (-0.140, 0.775)]
    for (y, z) in sp:
        br.append(xcyl("pb", xp + 0.026, X_COVER, y, z, 0.0095, mat="steel_dark", seg=16))
    J("eng_pas_pump_bracket", br, PS)
    hexes("eng_pas_pump_bracket_bolts", [(xp + 0.0225, y, z) for y, z in fp + sp], (-1, 0, 0), r=0.0060, h=0.0045, asm=PS)

    VP = Asm("eng_vacuum_pump", "Brake vacuum pump", G, parent=E,
             out=(0, -1, 0), info={
                 "Drive": "from the camshaft",
                 "Purpose": "vacuum for the brake servo",
             })
    vx, vz, yb = MAINS[2], CAM_Z, -0.128
    b = [lib.prism("vp", lib.rect2d(vx - 0.044, vx + 0.044, vz - 0.040, vz + 0.040, 0.010), "XZ",
                   yb - 0.008, yb, mat="alu_cast", bevel=0.0015),
         lib.lathe("vp", [(0.0, 0.0), (0.030, 0.0), (0.030, 0.014), (0.040, 0.018), (0.040, 0.040),
                          (0.036, 0.046), (0.014, 0.050), (0.012, 0.060), (0.0, 0.060)],
                   origin=(vx, yb - 0.006, vz), axis=(0, -1, 0), seg=32, mat="alu_cast")]
    for k in range(6):
        a = math.pi / 6 + k * math.pi / 3
        b.append(lib.tube("vp", [(vx + 0.012 * math.cos(a), yb - 0.056, vz + 0.012 * math.sin(a)),
                                 (vx + 0.037 * math.cos(a), yb - 0.051, vz + 0.037 * math.sin(a))],
                          0.003, seg=6, mat="alu_cast"))
    b.append(lib.tube("vp", [(vx + 0.026, yb - 0.040, vz + 0.020), (vx + 0.050, yb - 0.050, vz + 0.046),
                             (vx + 0.050, yb - 0.050, vz + 0.070)], 0.007, seg=12, fillet=0.012,
                      mat="alu_cast"))
    J("eng_vacuum_pump_body", b, VP)
    hexes("eng_vacuum_pump_bolts", [(vx + sx * 0.035, yb - 0.008, vz + sz * 0.031)
                                    for sx in (-1, 1) for sz in (-1, 1)], (0, -1, 0), r=0.0055,
          h=0.005, asm=VP)
    lib.bolt_circle("eng_vacuum_pump_cover_screws", (vx, yb - 0.052, vz), (0, -1, 0), 0.0375, 6,
                    0.0035, 0.004, mat="zinc", asm=VP)

    OF = Asm("eng_oil_filter", "Oil filter", G, parent=E, out=(0, -1, -0.6), info={
        "Type": "full-flow, spin-on",
    })
    fx, fy = -0.040, -0.168
    zlathe("eng_oil_filter_canister", [(0.0, 0.0), (0.030, 0.0), (0.041, 0.005), (0.0455, 0.014),
                                       (0.0455, 0.108), (0.043, 0.112), (0.0, 0.112)], fx, fy,
           0.602, seg=40, mat="eng_filter", asm=OF)
    lib.prism("eng_oil_filter_grip", gear(fx, fy, 0.040, 0.0445, 14), "XY", 0.603, 0.622,
              mat="eng_filter", asm=OF, bevel=0.002)
    AD = Asm("eng_oil_filter_adaptor", "Oil filter adaptor", G, parent=OF,
             out=(0, 0, 1), info={"Switch": "oil pressure", "Unions": "to the oil cooler"})
    a = [zlathe("ad", [(0.0, 0.0), (0.046, 0.0), (0.046, 0.010), (0.034, 0.026), (0.0, 0.026)],
                fx, fy, 0.714, seg=32, mat="alu_cast"),
         lib.box("ad", fx - 0.026, fx + 0.026, fy + 0.010, -0.1300, 0.716, 0.762, mat="alu_cast",
                 bevel=0.006),
         lib.box("ad", fx - 0.040, fx + 0.040, -0.1375, -0.1295, 0.696, 0.774, mat="alu_cast", bevel=0.004),
         lib.box("ad", fx - 0.030, fx + 0.030, -0.1310, -0.1165, 0.700, 0.738, mat="alu_cast", bevel=0.002)]
    J("eng_oil_filter_adaptor_casting", a, AD)
    hexes("eng_oil_filter_adaptor_unions", [(fx - 0.028, fy + 0.014, 0.733), (fx - 0.028, fy + 0.014, 0.755)],
          (-1, 0, 0), r=0.008, h=0.012, mat="brass", asm=AD)
    hexes("eng_oil_filter_adaptor_bolts", [(fx + sx * 0.033, -0.1375, z) for sx in (-1, 1) for z in (0.730, 0.766)], (0, -1, 0), r=0.0055, h=0.005,
          washer=0.0065, asm=AD)
    lib.lathe("eng_oil_pressure_switch", [(0.0, 0.0), (0.008, 0.0), (0.008, 0.008), (0.011, 0.010),
                                          (0.011, 0.024), (0.004, 0.028), (0.004, 0.036),
                                          (0.0, 0.036)], origin=(fx + 0.012, fy - 0.030, 0.740),
              axis=(0, -1, 0.2), seg=6, mat="eng_passivated", asm=AD, smooth=None)


# ---------------------------------------------------------------------------
# flywheel housing plate, flywheel, clutch, starter
# ---------------------------------------------------------------------------
def _fingers(name, x_out, x_in, y, z, r_out, r_in, n=18, t=0.0022, **kw):
    bm = bmesh.new()
    for k in range(n):
        a0 = 2 * math.pi * (k + 0.07) / n
        a1 = 2 * math.pi * (k + 0.93) / n
        am = (a0 + a1) / 2
        vs = []
        for (x, r, w) in ((x_out, r_out, 1.0), (x_in, r_in, 0.75)):
            for a in (am + (a0 - am) * w, am + (a1 - am) * w):
                for dx in (0, t):
                    vs.append(bm.verts.new((x + dx, y + r * math.cos(a), z + r * math.sin(a))))
        for q in ((0, 2, 6, 4), (1, 5, 7, 3), (0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1),
                  (2, 3, 7, 6)):
            bm.faces.new([vs[i] for i in q])
    return lib.obj_from_bm(name, bm, **kw)


def _rear(E):
    FH = Asm("eng_flywheel_housing", "Flywheel housing adaptor plate", G, parent=E,
             out=(1, 0, 0), info={"Joint Face": "for the bell housing", "Also Carries": "starter motor"})
    sy, sz = 0.165, 0.655
    outline = hull([(0.0, ZC, 0.190), (sy, sz, 0.052)], n=56)
    lib.prism("eng_flywheel_housing_plate", outline, "YZ", XR, S.X_ENGINE_REAR,
              holes=[lib.circle2d(0, ZC, 0.062, 40), lib.circle2d(sy, sz, 0.021, 24)],
              mat="alu_cast", asm=FH, bevel=0.002)
    hexes("eng_flywheel_housing_bolts", [(XR, 0.150 * math.cos(a), ZC + 0.150 * math.sin(a))
                                         for a in [math.radians(d) for d in
                                                   (35, 65, 115, 145, 180, 215, 250, 290)]],
          (-1, 0, 0), r=0.007, h=0.006, washer=0.010, asm=FH)
    lib.ring("eng_crank_rear_seal", (XR + 0.001, 0, ZC), (XR + 0.011, 0, ZC), 0.062, 0.046,
             mat="rubber", asm=FH, seg=40)

    x0 = S.X_ENGINE_REAR + 0.004
    FW = Asm("eng_flywheel", "Flywheel and ring gear", G, parent=E, out=(1, 0, 0), info={
        "Ring Gear": "for the starter pinion",
        "Fixing": "bolted to the crankshaft flange",
    })
    xlathe("eng_flywheel_disc", [(0.022, 0.0), (0.060, 0.0), (0.064, 0.006), (0.120, 0.006),
                                 (0.126, 0.0), (0.1485, 0.0), (0.1485, 0.016), (0.146, 0.016),
                                 (0.146, 0.036), (0.126, 0.036), (0.124, 0.034), (0.070, 0.034),
                                 (0.066, 0.026), (0.022, 0.026)], x0, 0, ZC, seg=72, closed=True,
           mat="steel", asm=FW)
    lib.prism("eng_flywheel_ring_gear", gear(0, ZC, 0.1500, 0.1545, 104), "YZ", x0 + 0.001,
              x0 + 0.015, holes=[lib.circle2d(0, ZC, 0.1483, 72)], mat="steel_dark", asm=FW,
              bevel=0)
    lib.bolt_circle("eng_flywheel_bolts", (x0 + 0.026, 0, ZC), (1, 0, 0), 0.036, 8, 0.0075, 0.007,
                    mat="steel_dark", asm=FW)

    CL = Asm("eng_clutch", "Clutch", G, parent=E, out=(1, 0, 0), info={
        "Type": "dry single plate, diaphragm spring",
    })
    xd = x0 + 0.0365
    D = Asm("eng_clutch_disc", "Clutch driven plate", G, parent=CL, out=(-1, 0, 0), info={
        "Linings": "friction, on both sides",
        "Hub": "splined, with damper springs",
    })
    xlathe("eng_clutch_disc_linings", [(0.078, 0.0), (0.118, 0.0), (0.118, 0.0085), (0.078, 0.0085)],
           xd, 0, ZC, seg=64, closed=True, mat="eng_friction", asm=D)
    plate = xlathe("cd", [(0.018, 0.0030), (0.080, 0.0030), (0.080, 0.0055), (0.018, 0.0055)], xd,
                   0, ZC, seg=48, closed=True, mat="steel")
    # hub with ten real spline grooves for the gearbox input shaft (transmission.py, teeth r 0.0125 / 0.0150)
    sp = []
    for k in range(10):
        for f, r in ((-0.330, 0.0131), (-0.275, 0.0153), (0.275, 0.0153), (0.330, 0.0131)):
            t_ = 2 * math.pi * (k + 0.5 + f) / 10
            sp.append((r * math.cos(t_), ZC + r * math.sin(t_)))
    hub = lib.prism("cd", lib.circle2d(0, ZC, 0.0225, 40), "YZ", xd - 0.008, xd + 0.029, holes=[sp], mat="steel_dark", bevel=0)
    cover = lib.ring("cd", (xd + 0.0005, 0, ZC), (xd + 0.008, 0, ZC), 0.064, 0.024, mat="steel",
                     seg=40)
    J("eng_clutch_disc_hub", [plate, hub, cover], D)
    spr = []
    for k in range(6):
        a = 2 * math.pi * k / 6
        c = Vector((xd + 0.004, 0.046 * math.cos(a), ZC + 0.046 * math.sin(a)))
        t = Vector((0, -math.sin(a), math.cos(a)))
        spr.append(lib.cyl("cd", c - t * 0.013, c + t * 0.013, 0.0075, mat="steel_dark", seg=12))
    J("eng_clutch_disc_damper_springs", spr, D)
    rv = hexes("eng_clutch_disc_rivets", [(xd + 0.0085, 0.098 * math.cos(a), ZC + 0.098 * math.sin(a))
                                          for a in [2 * math.pi * k / 16 for k in range(16)]],
               (1, 0, 0), r=0.003, h=0.0006, mat="brass", asm=D)

    CV = Asm("eng_clutch_cover", "Clutch cover (pressure plate)", G, parent=CL,
             out=(1, 0, 0), info={"Spring": "diaphragm"})
    xc = xd + 0.0090
    xlathe("eng_clutch_pressure_plate", [(0.076, 0.0), (0.120, 0.0), (0.122, 0.004), (0.122, 0.014),
                                         (0.100, 0.018), (0.076, 0.012)], xc, 0, ZC, seg=64,
           closed=True, mat="cast_iron", asm=CV)
    xlathe("eng_clutch_cover_pressing", [(0.146, -0.0085), (0.146, -0.006), (0.134, -0.006),
                                         (0.131, 0.018), (0.112, 0.030), (0.070, 0.034),
                                         (0.066, 0.031), (0.110, 0.027), (0.128, 0.016),
                                         (0.131, -0.0085)], xc, 0, ZC, seg=64, closed=True,
           mat="steel_dark", asm=CV)
    _fingers("eng_clutch_diaphragm_spring", xc + 0.022, xc + 0.036, 0, ZC, 0.100, 0.024,
             mat="steel_dark", asm=CV, smooth=None)
    lib.bolt_circle("eng_clutch_cover_bolts", (xc - 0.006, 0, ZC), (1, 0, 0), 0.140, 6, 0.0055,
                    0.005, mat="zinc", asm=CV)
    lib.bolt_circle("eng_clutch_cover_rivets", (xc + 0.031, 0, ZC), (1, 0, 0), 0.092, 9, 0.005,
                    0.003, hexagon=False, mat="steel", asm=CV)

    ST = Asm("eng_starter", "Starter motor", G, parent=E, out=(-0.5, 1, 0), info={
        "Type": "with solenoid",
        "Engages": "flywheel ring gear",
    })
    xs = XR
    b = [lib.lathe("st", [(0.0, -0.022), (0.0135, -0.022), (0.016, -0.012), (0.021, 0.0),
                          (0.044, 0.0), (0.044, 0.010), (0.038, 0.046), (0.040, 0.050),
                          (0.040, 0.150), (0.038, 0.156), (0.034, 0.176), (0.014, 0.182),
                          (0.0, 0.182)], origin=(xs, sy, sz), axis=(-1, 0, 0), seg=36,
                   mat="steel_dark"),
         lib.prism("st", hull([(sy, sz, 0.044), (sy + 0.014, sz + 0.064, 0.027)]), "YZ", xs - 0.046,
                   xs - 0.010, mat="alu_cast", bevel=0.003)]
    J("eng_starter_motor", b, ST)
    lib.lathe("eng_starter_solenoid", [(0.0, 0.040), (0.025, 0.040), (0.026, 0.044), (0.026, 0.120),
                                       (0.022, 0.124), (0.016, 0.130), (0.0, 0.130)],
              origin=(xs, sy + 0.014, sz + 0.064), axis=(-1, 0, 0), seg=28, mat="zinc", asm=ST)
    hexes("eng_starter_terminals", [(xs - 0.130, sy + 0.014 + dy, sz + 0.064 + dz)
                                    for dy, dz in ((0.010, 0.008), (-0.010, 0.008), (0.0, -0.012))],
          (-1, 0, 0), r=0.004, h=0.012, mat="copper", asm=ST)
    lib.prism("eng_starter_pinion", gear(sy, sz, 0.0095, 0.0128, 9), "YZ",
              S.X_ENGINE_REAR + 0.0015, S.X_ENGINE_REAR + 0.0105, mat="steel", asm=ST, bevel=0)
    hexes("eng_starter_bolts", [(xs - 0.010, sy + 0.036 * math.cos(a), sz + 0.036 * math.sin(a))
                                for a in (math.radians(-40), math.radians(200))], (-1, 0, 0),
          r=0.007, h=0.006, asm=ST)


# ---------------------------------------------------------------------------
# engine mountings
# ---------------------------------------------------------------------------
def _mounts(E):
    mx, my, mz = S.P_ENGINE_MOUNT             # |Y| only
    for sy, sn, nm in ((1, "L", "left"), (-1, "R", "right")):      # design frame: +Y is the left side
        A = Asm(f"eng_mount_{sn}", f"Engine mounting, {nm}", G, parent=E, out=(0, sy, -0.3), info={
            "Consists Of": "cast bracket and rubber mounting",
            "Sits On": "chassis bracket",
        })
        o = 0.0 if sy > 0 else 0.0245          # the block is wider on the pump side
        t = 0.768 if sy > 0 else 0.758
        pr = [(0.112 + o, 0.662), (0.112 + o, t), (0.126 + o, t), (0.236, mz + 0.060),
              (0.2995, mz + 0.060), (0.2995, mz + 0.046), (0.232, mz + 0.046), (0.150 + o, 0.662)]
        br = [lib.prism("m", [(sy * y, z) for (y, z) in pr], "YZ", mx - 0.042, mx + 0.042,
                        mat="cast_iron", bevel=0.004)]
        for dx in (-0.038, 0.038):
            br.append(lib.prism("m", [(sy * (0.126 + o), t), (sy * 0.236, mz + 0.060),
                                      (sy * 0.236, mz + 0.085), (sy * (0.126 + o), t + 0.018)], "YZ",
                                mx + dx - 0.005, mx + dx + 0.005, mat="cast_iron", bevel=0.0015))
        J(f"eng_mount_{sn}_bracket", br, A)
        hexes(f"eng_mount_{sn}_bolts", [(mx + dx, sy * (0.126 + o), z) for dx in (-0.022, 0.022)
                                        for z in (0.700, 0.745)], (0, sy, 0), r=0.008, h=0.007,
              washer=0.011, asm=A)
        zlathe(f"eng_mount_{sn}_rubber", [(0.0, 0.006), (0.025, 0.006), (0.0285, 0.012),
                                          (0.0285, 0.020), (0.024, 0.026), (0.0285, 0.032),
                                          (0.0285, 0.040), (0.0, 0.040)], mx, sy * my, mz, seg=28,
               mat="rubber", asm=A)
        pl = [lib.cyl("m", (mx, sy * my, mz), (mx, sy * my, mz + 0.006), 0.0295, mat="zinc", seg=28),
              lib.cyl("m", (mx, sy * my, mz + 0.040), (mx, sy * my, mz + 0.046), 0.0295, mat="zinc",
                      seg=28),
              lib.cyl("m", (mx, sy * my, mz - 0.022), (mx, sy * my, mz + 0.074), 0.005,
                      mat="zinc", seg=10)]
        J(f"eng_mount_{sn}_plates", pl, A)
        hexes(f"eng_mount_{sn}_nut", [(mx, sy * my, mz + 0.060)], (0, 0, 1), r=0.009, h=0.008,
              washer=0.013, asm=A)


# ---------------------------------------------------------------------------
def _put_text(name, body, size, depth, x, y, z, mat, asm):
    """Raised lettering on a horizontal face, reading from front to rear, top toward the car's
    right; (x, y) is its centre in the design frame."""
    try:
        bm = text_bm(body, size, depth)
    except Exception as e:                      # no font available
        print("[engine] WARNING no text:", e)
        return None
    bm.transform(Matrix.Translation((x, y, z + depth / 2 - 0.0002)) @ Matrix.Scale(-1, 4, (0, 1, 0)))
    ob = lib.obj_from_bm(name, bm, mat=mat, asm=asm, smooth=30)
    ob.data.flip_normals()
    return ob


def _worm_clip(p, axis, r, face=(0, 0, 1), w=0.010):
    """Worm-drive hose clip: band, screw housing and hex screw."""
    a = Vector(axis).normalized()
    p = Vector(p)
    f = Vector(face)
    f = (f - a * f.dot(a)).normalized()
    t = a.cross(f)
    o = [lib.ring("clip", p - a * w / 2, p + a * w / 2, r + 0.0011, r - 0.0002, seg=32, mat="zinc")]
    c = p + f * (r + 0.004)
    o.append(lib.cyl("clip", c - t * 0.008, c + t * 0.007, 0.0044, seg=12, mat="zinc", edge=0.0008))
    o.append(hexes("clip", [c + t * 0.007], t, r=0.0042, h=0.005))
    return o


def _outline(x0, x1, yl, yr, g=0.0, w=0.0168, yn=-0.055, chamfer=0.026, r=0.012, n=4):
    """Rocker cover contour (IPC p.154): rectangle with chamfered front corners and a notch for
    each injector on the pump side, grown outward by g."""
    c = chamfer
    k = g * 0.41
    P = [(x0 - g, yr + g - c - k), (x0 - g, yl - g + c + k), (x0 - g + c + k, yl - g)]
    ww = w - g
    for cx in CYL:
        P += [(cx - ww, yl - g, 0.005), (cx - ww, yn - g, 0.009), (cx + ww, yn - g, 0.009), (cx + ww, yl - g, 0.005)]
    P += [(x1 + g, yl - g), (x1 + g, yr + g), (x0 - g + c + k, yr + g)]
    return lib.fillet2d(P, r, n)


def _shell(name, rings, **kw):
    """Closed hollow cover: rings = [(outline, z), ...] from the inner roof down the inside, over
    the rim and up the outside to the outer roof; both ends are capped."""
    return lib.loft(name, [[(u, v, z) for u, v in o] for o, z in rings], **kw)


def _acoustic_cover(E):
    """Black plastic cover over the rocker cover and the inlet manifold (photos of 1998 cars)."""
    A = Asm("eng_acoustic_cover", "Acoustic cover", G, parent=E, out=(0, 0, 1), info={
        "Material": "moulded plastic", "Purpose": "damps engine noise"})
    M = "eng_acoustic"
    xa, xm, xe = -0.131, -0.050, 0.405                 # front of the right half, front of the left half, rear
    yr, ys, yl = -0.101, 0.098, 0.250                  # right edge, step between the halves, left edge
    zt, zr, zl = 1.1505, 1.096, 1.096

    def O(g):
        P = [(xa - g, yr - g, 0.030), (xe + g, yr - g, 0.022), (xe + g, yl + g, 0.030), (xm - g, yl + g, 0.026), (xm - g, ys + g, 0.018),
             (xa - g, ys + g, 0.034)]
        return lib.fillet2d(P, 0.02, 8)
    rings = [(O(-0.020), zt - 0.0075), (O(-0.0110), zt - 0.0100), (O(-0.0060), zt - 0.0160), (O(-0.0042), zt - 0.026), (O(-0.0032), zr),
             (O(0.0), zr), (O(-0.0010), zt - 0.024), (O(-0.0030), zt - 0.013), (O(-0.0075), zt - 0.0050), (O(-0.0140), zt - 0.0012), (O(-0.020), zt)]
    sh = _shell("ac", rings, mat=M, smooth=40)
    cut = []
    for c in CYL:                                       # scallops round the injectors
        cut.append(lib.prism("c", lib.fillet2d([(c - 0.021, yr - 0.02), (c - 0.0165, -0.073), (c + 0.0165, -0.073), (c + 0.021, yr - 0.02)], 0.012, 5), "XY",
                             1.08, 1.17, bevel=0))
    cut.append(lib.cyl("c", (XBR, yr - 0.02, 1.096), (XBR, yr + 0.03, 1.096), 0.0165, seg=24))
    cut.append(lib.box("c", XCY - 0.018, XCY + 0.034, yr - 0.02, yr + 0.02, 1.08, 1.1155, bevel=0))
    cut.append(lib.cyl("c", (XFILL, 0, 1.12), (XFILL, 0, 1.17), 0.0500, seg=56))
    # sunk channel between the two ribbed pads, with the badge
    ch = lib.fillet2d([(XFILL + 0.02, 0.052), (0.30, 0.052), (0.30, 0.088), (-0.07, 0.088)], 0.010, 5)
    cut.append(lib.prism("c", ch, "XY", zt - 0.0030, zt + 0.02, bevel=0))
    lib.boolean_cut(sh, cut)
    p = [sh]
    p.append(zlathe("ac", [(0.0500, zt), (0.0530, zt - 0.0010), (0.0530, 1.1355), (0.0310, 1.1355), (0.0310, 1.1385), (0.0480, 1.1385), (0.0500, 1.1405)],
                    XFILL, 0, 0.0, seg=56, closed=True, mat=M))
    # ribs
    def rib(xs, xf, y, w=0.0032):
        p.append(lib.loft("ac", [[(x, y - w / 2, zt - 0.0012), (x, y - w / 2 + 0.0006, zt + 0.0022), (x, y + w / 2 - 0.0006, zt + 0.0022),
                                  (x, y + w / 2, zt - 0.0012)] for x in (xs, xf)], mat=M, smooth=20))
    n = 0
    y = -0.082
    while y < 0.050:
        runs = [(xa + 0.022 + (0.012 if y < -0.07 else 0), xe - 0.020)]
        w = math.sqrt(max(0.0, 0.056 ** 2 - y * y))
        cutx = [(XFILL - w, XFILL + w)] if w > 0 else []
        if y < -0.066:
            cutx += [(c - 0.026, c + 0.026) for c in CYL]
        if -0.050 < y < -0.008:
            cutx.append((0.215, 0.322))
        for (u, v) in cutx:
            runs = [q for (m, k) in runs for q in ((m, min(k, u)), (max(m, v), k)) if q[1] - q[0] > 0.010]
        for (a, b) in runs:
            rib(a, b, y)
        y += 0.0074
    y = 0.0945
    while y < 0.236:
        runs = [(xm + 0.020 if y > 0.105 else xa + 0.05, xe - 0.020)]
        if 0.170 < y < 0.207:
            runs = [(runs[0][0], 0.128), (0.334, runs[0][1])]
        for (a, b) in runs:
            rib(a, b, y)
        y += 0.0074
    for y in (0.0560, 0.0700, 0.0840):                  # the rear end of the channel is ribbed too
        rib(0.306, xe - 0.020, y)
    J("eng_acoustic_cover_moulding", p, A)
    _put_text("eng_acoustic_cover_tdi", "TDi", 0.046, 0.0026, 0.268, -0.029, zt, M, A)
    _put_text("eng_acoustic_cover_text_1", "TURBOCHARGED", 0.0150, 0.0024, 0.232, 0.180, zt, M, A)
    _put_text("eng_acoustic_cover_text_2", "DIRECT INJECTION", 0.0150, 0.0024, 0.232, 0.1965, zt, M, A)
    # green oval badge
    bx, by, bz = 0.150, 0.070, zt - 0.0032
    el = lambda a, b, n=40: [(bx + a * math.cos(2 * math.pi * k / n), by + b * math.sin(2 * math.pi * k / n)) for k in range(n)]
    lib.prism("eng_acoustic_cover_badge", el(0.0225, 0.0135), "XY", bz, bz + 0.0016, mat="eng_badge_green", asm=A, bevel=0.0004)
    lib.prism("eng_acoustic_cover_badge_rim", el(0.0218, 0.0128), "XY", bz + 0.0014, bz + 0.0021, holes=[el(0.0205, 0.0115)], mat="alu", asm=A, bevel=0)
    _put_text("eng_acoustic_cover_badge_text_1", "LAND-", 0.0085, 0.0006, bx - 0.003, by - 0.0043, bz + 0.0015, "alu", A)
    _put_text("eng_acoustic_cover_badge_text_2", "-ROVER", 0.0085, 0.0006, bx + 0.003, by + 0.0043, bz + 0.0015, "alu", A)
    return A


def _breather(E, RC):
    """Crankcase breathing (IPC p.151): side cover, hose to the rocker cover, cyclone, oil drain."""
    SC = Asm("eng_breather_cover", "Crankcase side cover", G, parent=E, out=(0, -1, 0), info={"Purpose": "crankcase breather outlet"})
    yb = -0.1285
    o = lib.fillet2d([(-0.046, 0.848), (0.062, 0.848), (0.062, 0.936), (-0.028, 0.936), (-0.046, 0.912)], 0.012, 4)
    i_ = lib.fillet2d([(-0.030, 0.862), (0.047, 0.862), (0.047, 0.922), (-0.018, 0.922), (-0.030, 0.905)], 0.010, 4)
    p = [lib.prism("sc", o, "XZ", yb - 0.0075, yb - 0.0008, mat="alu_cast", bevel=0.0015),
         lib.prism("sc", i_, "XZ", yb - 0.0135, yb - 0.006, mat="alu_cast", bevel=0.0035, bevel_seg=3),
         lib.cyl("sc", (XBR, yb - 0.0040, 0.905), (XBR, yb - 0.0040, 0.957), 0.0088, seg=16, mat="alu_cast"),
         lib.cyl("sc", (XBR, yb - 0.0040, 0.900), (XBR, yb - 0.0040, 0.938), 0.0110, seg=16, mat="alu_cast", edge=0.002)]
    pts = [(-0.037, 0.857), (0.053, 0.857), (0.053, 0.927)]
    for (x, z) in pts:
        p.append(lib.cyl("sc", (x, yb - 0.0015, z), (x, yb - 0.0100, z), 0.0085, seg=14, mat="alu_cast"))
    J("eng_breather_cover_casting", p, SC)
    lib.prism("eng_breather_cover_gasket", o, "XZ", yb - 0.0008, yb, mat="eng_gasket", asm=SC, bevel=0)
    hexes("eng_breather_cover_screws", [(x, yb - 0.0100, z) for x, z in pts], (0, -1, 0), r=0.0060, h=0.006, washer=0.0090, asm=SC)

    BH = Asm("eng_breather_hose", "Breather hose, side cover to rocker cover", G, parent=E, out=(0, -1, 0.6))
    b = [lib.tube("bh", [(XBR, yb - 0.0040, 0.940), (XBR, yb - 0.0040, 1.000), (XBR, -0.1335, 1.040), (XBR, -0.1335, 1.096), (XBR, -0.0965, 1.096)], 0.0118,
                  seg=18, fillet=0.018, mat="rubber_hose"),
         bore((XBR, yb - 0.0040, 0.940), (0, 0, -1), 0.0088), bore((XBR, -0.0965, 1.096), (0, 1, 0), 0.0088)]
    b += _worm_clip((XBR, yb - 0.0040, 0.950), (0, 0, 1), 0.0118, (0, -1, 0.0)) + _worm_clip((XBR, -0.1045, 1.096), (0, 1, 0), 0.0118, (-0.6, 0, 1))
    J("eng_breather_hose_tube", b, BH)

    CY = Asm("eng_cyclone", "Crankcase breather cyclone", G, parent=E, out=(0, -1, 0.6), info={
        "Purpose": "separates oil from the crankcase gases"})
    cx, cy = XCY, YCY
    p = [zlathe("cy", [(0.0, 1.020), (0.008, 1.020), (0.022, 1.026), (0.022, 1.028), (0.0295, 1.028), (0.0305, 1.030), (0.0305, 1.034), (0.0295, 1.036), (0.0245, 1.036),
                       (0.0250, 1.082), (0.0330, 1.085), (0.0345, 1.088), (0.0345, 1.104), (0.0325, 1.107), (0.0310, 1.107), (0.0290, 1.1035), (0.0, 1.1035)],
                cx, cy, 0.0, seg=44, mat="plastic_black"),
         lib.cyl("cy", (cx, cy, 1.006), (cx, cy, 1.022), 0.0062, seg=14, mat="plastic_black"),
         # spigot with its O-ring into the rocker cover, screw lug
         lib.cyl("cy", (cx, cy + 0.020, 1.090), (cx, -0.0982, 1.090), 0.0120, seg=18, mat="plastic_black"),
         lib.prism("cy", hull([(cx, 1.090, 0.0125), (cx + 0.022, 1.090, 0.0075)]), "XZ", -0.1020, -0.0983, mat="plastic_black", bevel=0.001),
         # outlet stub toward the front
         lib.cyl("cy", (cx - 0.020, cy - 0.012, 1.094), (cx - 0.052, cy - 0.022, 1.094), 0.0088, seg=16, mat="plastic_black")]
    J("eng_cyclone_body", p, CY)
    hexes("eng_cyclone_bolt", [(cx + 0.022, -0.1020, 1.090)], (0, -1, 0), r=0.0050, h=0.005, washer=0.0072, asm=CY)
    # braided hose from the cyclone to the air-cleaner hose: arches forward, drops and runs back
    BR = Asm("eng_breather_hose_braided", "Breather hose, cyclone to air cleaner", G, parent=E, out=(0, -1, 0.8))
    d0 = Vector((-0.032, -0.010, 0)).normalized()
    s = Vector((cx - 0.036, cy - 0.017, 1.094))
    e = Vector(_d(P_BREATHER_AC))
    pts = [s, s + d0 * 0.022, (0.062, -0.190, 1.090), (0.052, -0.215, 1.010), (0.100, -0.232, 0.940), (0.300, -0.240, 0.930),
           (0.420, -0.246, 0.952), (0.432, -0.256, 0.998), (e.x, e.y, e.z - 0.004)]
    _braided("eng_breather_hose_braided_tube", pts, 0.0118, 0.026, BR, sleeve=0.55)
    J("eng_breather_hose_braided_clips", _worm_clip(s + d0 * 0.007, d0, 0.0120, (0, -0.4, 1)), BR)
    # drain hose down to the block
    DR = Asm("eng_cyclone_drain_hose", "Cyclone oil drain hose", G, parent=E, out=(0, -1, 0))
    q = [(cx, cy, 1.014), (cx, cy, 0.990), (cx + 0.004, -0.1455, 0.955), (cx + 0.030, -0.1440, 0.928), (cx + 0.034, -0.1420, 0.9120)]
    _braided("eng_cyclone_drain_hose_tube", q, 0.0082, 0.018, DR, sleeve=0.6)
    J("eng_cyclone_drain_hose_clips", _worm_clip((cx, cy, 1.008), (0, 0, 1), 0.0084, (0.4, -1, 0), w=0.007) +
      _worm_clip((cx + 0.0342, -0.1418, 0.9175), (0, 0, 1), 0.0084, (0.6, -1, 0), w=0.007), DR)
    lib.tube("eng_block_drain_tube", [(cx + 0.034, -0.1420, 0.9200), (cx + 0.034, -0.1420, 0.9020), (cx + 0.034, -0.1260, 0.8960)], 0.0056, seg=12, fillet=0.007,
             mat="zinc", asm=[a for a in lib.ASSEMBLIES if a.key == "eng_block"][-1])


def _braided(name, pts, r, fillet, asm, sleeve=1.0):
    """Rubber hose with a braided sleeve over its first part: woven strands that stand proud."""
    P = lib.fillet3d([Vector(p) for p in pts], fillet, 7)
    # even spacing
    Q, acc = [P[0]], 0.0
    ds = 0.003
    for a, b in zip(P[:-1], P[1:]):
        L = (b - a).length
        d = ds - acc
        while d <= L:
            Q.append(a.lerp(b, d / L))
            d += ds
        acc = L - (d - ds)
    if (Q[-1] - P[-1]).length > 5e-4:
        Q.append(P[-1])
    n = len(Q)
    ob = [lib.tube("h", Q, r, seg=16, mat="eng_braid_black"),
          bore(Q[0], Q[0] - Q[1], r * 0.72), bore(Q[-1], Q[-1] - Q[-2], r * 0.72)]
    # parallel-transported frames
    T = [(Q[min(i + 1, n - 1)] - Q[max(i - 1, 0)]).normalized() for i in range(n)]
    N = [T[0].orthogonal().normalized()]
    for i in range(1, n):
        v = T[i - 1].rotation_difference(T[i]) @ N[-1]
        N.append((v - T[i] * v.dot(T[i])).normalized())
    m = max(6, int(n * sleeve))
    lead = 0.040
    for s in (1, -1):
        for k in range(7):
            q = []
            for i in range(m):
                a = s * 2 * math.pi * (i * ds) / lead + 2 * math.pi * k / 7
                rr = r + 0.0005 + 0.0005 * math.sin(7 * a * s + (0 if s > 0 else math.pi))
                q.append(Q[i] + (N[i] * math.cos(a) + T[i].cross(N[i]) * math.sin(a)) * rr)
            ob.append(lib.tube("h", q, 0.0009, seg=4, mat="eng_braid_strand"))
    return J(name, ob, asm)


def build():
    first = len(lib.ASSEMBLIES)
    E = Asm("eng_engine", "300Tdi engine", G, out=(0, 0, 1), info={
        "Type": "2495 cm³ 4-cylinder turbo diesel",
        "Power": "111 hp (83 kW) at 4000 rpm",
        "Torque": "265 Nm at 1800 rpm",
    })
    _block(E)
    _crank(E)
    _pistons(E)
    _sump(E)
    _timing(E)
    _front_drive(E)
    H = _head(E)
    RC = _rocker_cover(E)
    _fuel(E, H)
    _breather(E, RC)
    _manifolds(E)
    _turbo(E)
    _acoustic_cover(E)
    _ancillaries(E)
    _rear(E)
    _mounts(E)
    if MIRROR:                      # design frame -> car
        flip = Matrix.Scale(-1, 4, (0, 1, 0))
        for a in lib.ASSEMBLIES[first:]:
            if a.out is not None:
                a.out = (a.out[0], -a.out[1], a.out[2])
            for ob in a.parts:
                ob.data.transform(flip)
                ob.data.flip_normals()
