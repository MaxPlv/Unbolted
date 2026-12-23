"""Toyota 2F petrol six with internals (Land Cruiser FJ40, 1975-).

4,230 cm3, OHV with pushrods, camshaft in the block driven by a pair of gears, cast-iron
block and head, bore 94 x stroke 101.6 mm, FOUR main bearings (journals stepped 67 / 68.5 /
70 / 71.5 mm front to rear), firing order 1-5-3-6-2-4.

Layout in world coordinates (spec.py): crank axis along X at Y = 0, Z = Z_CRANK, front of
the engine toward -X.  Manifolds, carburettor and alternator on the LEFT (-Y); camshaft,
pushrods and side cover, spark plugs, distributor, oil filter, fuel pump, dipstick, air
injection pump and starter on the RIGHT (+Y).  Equipment is that of a 1977 US car (air
injection, EGR, two fuel pipes round the front of the cover).

All numbers in this file are in the ENGINE FRAME: the powertrain as it stood before spec.py
moved it rearward by POWER_DX and left by Y_POWER: the crank axis is Y = 0.  S below is spec.py with that shift taken out, and build()
moves everything into world coordinates at the end.  Other modules read the interface points
through W().

The block, head, sump, valve cover and timing cover are real shells: bores, crankcase bays,
cam tunnel, tappet chest, ports, plug holes and pushrod holes are cut, so everything that
comes out leaves its opening behind.
"""
import math

import bmesh
import bpy
from mathutils import Vector, Matrix

from carkit import lib, mats
from carkit.lib import Asm
from . import spec


class _EngineFrame:
    """spec.py seen from the engine frame: powertrain X positions less POWER_DX."""

    def __getattr__(self, name):
        v = getattr(spec, name)
        if name.startswith("X_"):
            return v - spec.POWER_DX
        if name.startswith("P_"):
            if isinstance(v[0], tuple):
                return tuple((p[0] - spec.POWER_DX,) + tuple(p[1:]) for p in v)
            return (v[0] - spec.POWER_DX,) + tuple(v[1:])
        return v


S = _EngineFrame()


def W(p):
    """Engine-frame point -> world coordinates (the unit stands 45 mm left of the car's centre line)."""
    return Vector(p) + Vector((spec.POWER_DX, spec.Y_POWER, 0.0))


G = "powertrain"

mats.PALETTE.setdefault("eng_gasket", dict(color=(0.11, 0.08, 0.06), roughness=0.75))
mats.PALETTE.setdefault("eng_forged", dict(color=(0.34, 0.34, 0.35), metallic=1.0,
                                           roughness=0.52, bump=(0.2, 150)))
mats.PALETTE.setdefault("eng_bore", dict(color=(0.004, 0.004, 0.004), roughness=1.0))
mats.PALETTE.setdefault("eng_bearing", dict(color=(0.55, 0.56, 0.55), metallic=1.0,
                                            roughness=0.35))
mats.PALETTE.setdefault("eng_passivated", dict(color=(0.72, 0.60, 0.30), metallic=1.0,
                                               roughness=0.42))
mats.PALETTE.setdefault("eng_sheet", dict(color=(0.020, 0.020, 0.022), roughness=0.36,
                                          coat=0.3, coat_rough=0.25))
mats.PALETTE.setdefault("eng_ceramic", dict(color=(0.86, 0.86, 0.82), roughness=0.25, coat=0.6))
mats.PALETTE.setdefault("eng_bakelite", dict(color=(0.035, 0.014, 0.010), roughness=0.28,
                                             coat=0.5, coat_rough=0.15))
mats.PALETTE.setdefault("eng_fibre", dict(color=(0.36, 0.25, 0.13), roughness=0.65))
mats.PALETTE.setdefault("eng_cover", dict(color=(0.60, 0.60, 0.585), metallic=1.0, roughness=0.36,
                                          bump=(0.10, 160)))
mats.PALETTE.setdefault("eng_carb_body", dict(color=(0.60, 0.585, 0.54), metallic=1.0, roughness=0.50,
                                              bump=(0.18, 220)))
mats.PALETTE.setdefault("eng_exh_iron", dict(color=(0.135, 0.120, 0.108), metallic=0.7, roughness=0.72,
                                             bump=(0.35, 200)))
mats.PALETTE.setdefault("eng_cast_raw", dict(color=(0.30, 0.285, 0.265), metallic=0.9, roughness=0.6,
                                             bump=(0.35, 260)))
mats.PALETTE.setdefault("eng_fan_nylon", dict(color=(0.74, 0.69, 0.55), roughness=0.5))
mats.PALETTE.setdefault("eng_decal_blue", dict(color=(0.004, 0.075, 0.42), roughness=0.3, coat=0.5))
mats.PALETTE.setdefault("eng_decal_white", dict(color=(0.86, 0.87, 0.88), roughness=0.35, coat=0.4))
mats.PALETTE.setdefault("eng_vtv_red", dict(color=(0.45, 0.03, 0.02), roughness=0.4))
mats.PALETTE.setdefault("eng_shroud", dict(color=(0.42, 0.42, 0.40), metallic=1.0, roughness=0.5))
mats.PALETTE.setdefault("eng_plug_green", dict(color=(0.02, 0.30, 0.10), roughness=0.4))
mats.PALETTE.setdefault("eng_can", dict(color=(0.03, 0.035, 0.05), roughness=0.35, coat=0.5))

# ---------------------------------------------------------------------------
# hard points
# ---------------------------------------------------------------------------
ZC = S.Z_CRANK
XF = -0.185                     # front face of the block and head
XR = 0.495                      # rear face of the block (rear end plate fills to X_ENGINE_REAR)
Z_RAIL = 0.632                  # sump joint face
Z_DECK = 0.940
Z_HEAD0 = 0.9415                # underside of the head (gasket between)
Z_FLOOR = 1.000                 # top face of the head (valve gear stands on it)
Z_HEAD1 = 1.010                 # valve cover joint face (rim on the head)
Z_VC = 1.090                    # top of the valve cover
BORE_R = 0.047
CRANK_R = 0.0508                # half the 101.6 mm stroke
ROD_L = 0.178
# cylinders in pairs: 98 mm inside a pair, 105.5 mm across a main bearing
CYL = [-0.120, -0.022, 0.0835, 0.1815, 0.287, 0.385]
THETA = [90, 210, 330, 330, 210, 90]            # crank pin angle in the Y-Z plane (deg)
MAINS = [-0.171, 0.03075, 0.23425, 0.438]
MAIN_J = [(-0.1805, -0.156), (0.014, 0.0475), (0.2175, 0.251), (0.421, 0.455)]
MAIN_R = [0.0335, 0.03425, 0.0350, 0.03575]
BULK = [(XF, -0.158), (0.0155, 0.046), (0.219, 0.2495), (0.4225, XR)]
BAYS = [(-0.158, 0.0155), (0.046, 0.219), (0.2495, 0.4225)]
PIN_HW = 0.014
CAM_Y, CAM_Z = 0.100, 0.726
BULGE = 0.134                   # right flank of the block round the cam tunnel
ARCH_R = 0.054                  # rear seal housing under the block (the sump arches round it)
ARCH_HW = math.sqrt(ARCH_R ** 2 - (ZC - Z_RAIL) ** 2)
CASE_HW, RAIL_HW = 0.110, 0.128   # half-width of the crankcase mouth / of the sump flange
# valve / pushrod / tappet / cam-lobe stations and what they are
VX, VTYPE = [], []
for _i, _c in enumerate(CYL):
    if _i % 2 == 0:
        VX += [_c - 0.0255, _c + 0.0195]
        VTYPE += ["E", "I"]
    else:
        VX += [_c - 0.0195, _c + 0.0255]
        VTYPE += ["I", "E"]
VALVE_Y = -0.012
SHAFT_Y, SHAFT_Z = 0.026, 1.050                 # rocker shaft
PUSH_Y = 0.066                                  # pushrod end of the rockers
HEAD_YL, HEAD_YR = -0.105, 0.092
ZP = 0.972                                      # port centre height
IN_X = [(VX[1] + VX[2]) / 2, (VX[5] + VX[6]) / 2, (VX[9] + VX[10]) / 2]
EX_X = [VX[0], (VX[3] + VX[4]) / 2, (VX[7] + VX[8]) / 2, VX[11]]
EX_R = [0.019, 0.022, 0.022, 0.019]
PLUG_A = Vector((0.0, math.cos(math.radians(35)), math.sin(math.radians(35))))
VC_X0, VC_X1, VC_Y0, VC_Y1 = -0.164, 0.460, -0.058, 0.088
PED_X = [c - 0.003 for c in CYL]                # rocker shaft pedestals
VC_STUDS = [PED_X[0], PED_X[2], PED_X[3], PED_X[5]]
VC_ZJ = Z_HEAD1 + 0.002                         # cover's seat on its gasket
VC_GROOVES = [0.03075, 0.1325, 0.23425, 0.336]  # waists between the raised bays of the cover
X_FILL = -0.080                                 # oil filler
# front end
X_PLATE = -0.190                # front face of the front end plate
X_TCOVER = -0.237               # front face of the timing cover
X_BELT0, X_BELT1 = -0.283, -0.271
WP_Y, WP_Z = 0.0, 0.830         # water pump / fan axis
WP_BC = 0.0415                  # its bolt circle
ALT_Y, ALT_Z = 0.230, 0.870     # alternator: high on the right (cars with the air pump)
ALT_PIV = (0.1912, 0.8023)
ALT_EAR = (0.2144, 0.9464)
AP_Y, AP_Z = -0.242, 0.765      # air injection pump: low on the left
AP_PIV = (-0.2032, 0.7040)
AP_EAR = (-0.2264, 0.8414)
X_PB0, X_PB1 = -0.311, -0.299   # its belt, ahead of the fan belt
TH_Y, TH_Z = 0.040, 0.990       # thermostat
# hose and pipe ends (engine frame; ancillaries.py takes the first group through W())
TH_OUT = Vector((-0.236, -0.052, TH_Z))         # thermostat outlet, pointing LEFT -> top hose
WP_IN = Vector((-0.232, 0.104, 0.845))          # water pump inlet, pointing RIGHT <- bottom hose
WP_IN_D = Vector((-0.30, 0.95, -0.10)).normalized()
HEAT_RET = Vector((-0.200, 0.100, 0.873))       # heater return stub on the water pump, pointing right
CARB_TOP = Vector((0.140, -0.210, 1.130))       # rim of the carburettor's air horn (spec's P_CARB_TOP is 150 mm too low)
Z_PAD = 0.985                                   # carburettor flange of the inlet manifold
EXH_OUT = Vector((0.205, -0.205, 0.620))        # flange under the exhaust manifold, facing down (behind the heat riser)
STARTER_TERM = Vector((XR - 0.148, -0.2085, 0.6375))   # tip of the battery stud on the solenoid, along X
HEATER_OUT = Vector((0.520, -0.090, 1.012))     # heater union, left rear corner of the head, pointing up
VC_OUT = Vector((0.4630, 0.0600, 1.0950))       # breather stub at the rear of the valve cover ...
VC_OUT_D = Vector((0.62, 0.42, 0.66)).normalized()   # ... and the way it points
VAC_PORT = Vector((0.106, -0.266, 0.933))       # brake booster nipple on the inlet manifold, pointing left
THROTTLE_EYE = Vector((0.186, -0.2950, 1.030))  # eye of the carburettor's throttle lever
PCV_PORT = Vector((0.178, -0.266, 0.933))       # PCV nipple on the inlet manifold, pointing left
BYP_OUT = Vector((-0.240, 0.092, 0.984))        # bypass: thermostat housing, pointing right
BYP_IN = Vector((-0.244, 0.050, 0.886))         # ... water pump, pointing up
PUMP_OUT = Vector((-0.112, -0.268, 0.824))      # air pump: outlet -> bypass valve on the left wing
PUMP_IN = Vector((-0.112, -0.222, 0.830))       # ... inlet <- clean side of the air cleaner
PUMP_D = Vector((0.55, 0.0, 0.835)).normalized()
CHECK_V = Vector((-0.190, -0.146, 0.930))       # check valve of the air injection
CARB_VAC_X = (0.170, 0.152, 0.134)              # its vacuum nipples on the engine side, height below
Z_CARB_VAC = 1.050
PCV_X, PCV_Z = 0.372, 0.872                      # PCV valve in the side cover
FUEL_IN = ((0.068, 1.106), (0.092, 1.092))      # fuel unions on the carburettor (x, z)
TP_PORT = Vector((0.225, -0.262, 1.046))        # throttle positioner's diaphragm, pointing rearward
GF_PORT = Vector((0.020, -0.205, 1.004))        # vacuum tap with its filter on the inlet manifold, pointing up
EGR_PORT = Vector((0.298, -0.250, 1.016))       # vacuum nipple of the EGR valve, pointing up
STOVE = Vector((-0.074, -0.2080, 0.8110))       # hot-air stub of the shroud on the exhaust manifold ...
STOVE_D = Vector((0.0, -0.906, 0.423))          # ... and the way it points
FUEL_RET = Vector((-0.072, 0.222, 0.640))       # lower end of the fuel return pipe, pointing right
CHOKE_EYE = Vector((0.196, -0.184, 1.118))      # swivel of the choke cable on the carburettor
P_WATER_TURN = 0.150                            # (Y) where the bottom hose drops from the water pump
# front engine mountings: stud points in the CAR's frame (chassis.py, photo of a 1978 car from below)
MOUNT_L, MOUNT_R = (-0.037, -0.335, 0.648), (-0.037, 0.245, 0.600)
# distributor: axis leans outboard 25 deg, driven by a skew gear on the camshaft
X_D = 0.2445
D_A = math.radians(25)
D_U = Vector((0.0, math.sin(D_A), math.cos(D_A)))
D_N = Vector((0.0, math.cos(D_A), -math.sin(D_A)))
D_O = Vector((X_D, CAM_Y, CAM_Z)) + D_N * 0.034
DM = Matrix.Translation(D_O) @ Matrix.Rotation(-D_A, 4, "X")
# starter
ST_Y, ST_Z = -0.1710, 0.706            # on the LEFT, under the exhaust manifold (catalogue diagram 32, photo from below)
X_FUEL = CYL[1]                 # fuel pump / its eccentric on the camshaft
FP_Y = 0.170


def DW(x, y, z):
    """Distributor frame (z along its shaft, origin at the gear mesh) -> world."""
    return DM @ Vector((x, y, z))


def pin_pos(i):
    a = math.radians(THETA[i])
    return CRANK_R * math.cos(a), ZC + CRANK_R * math.sin(a)


def gudgeon_z(i):
    y, z = pin_pos(i)
    return z + math.sqrt(ROD_L ** 2 - y * y)


def push_pt(x, z):
    """Point on the pushrod line (tappet cup -> rocker) at height z."""
    return Vector((x, CAM_Y + (PUSH_Y - CAM_Y) * (z - 0.812) / (1.040 - 0.812), z))


# ---------------------------------------------------------------------------
# small modelling helpers
# ---------------------------------------------------------------------------
def xcyl(name, x0, x1, y, z, r, **kw):
    return lib.cyl(name, (x0, y, z), (x1, y, z), r, **kw)


def xlathe(name, prof, x, y, z, **kw):
    """prof = [(r, dx), ...] revolved about the X axis through (y, z); dx rearward from x."""
    return lib.lathe(name, prof, origin=(x, y, z), axis=(1, 0, 0), **kw)


def nxlathe(name, prof, x, y, z, **kw):
    """Same, dx measured FORWARD (toward -X) from x."""
    return lib.lathe(name, prof, origin=(x, y, z), axis=(-1, 0, 0), **kw)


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
    """Inner face of a belt running CCW (in the Y-Z plane) round pulleys [(y, z, r, s)]."""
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


def resample(P, ds):
    N = len(P)
    seg = [(P[(i + 1) % N] - P[i]).length for i in range(N)]
    tot = sum(seg)
    m = max(8, int(round(tot / ds)))
    out, i, acc = [], 0, 0.0
    for k in range(m):
        d = tot * k / m
        while acc + seg[i] < d and i < N - 1:
            acc += seg[i]
            i += 1
        f = (d - acc) / seg[i] if seg[i] > 1e-12 else 0.0
        out.append(P[i].lerp(P[(i + 1) % N], min(max(f, 0.0), 1.0)))
    return out


def vbelt(name, pulleys, x0, x1, t=0.008, **kw):
    """V-belt: trapezoid section, narrow side inward."""
    pts = resample(belt_path(pulleys, t), 0.004)
    N = len(pts)
    bm = bmesh.new()
    sec = [(x1, t), (x0, t), (x0 + 0.0025, 0.0), (x1 - 0.0025, 0.0)]
    rings = []
    for k in range(N):
        u = (pts[(k + 1) % N] - pts[k - 1]).normalized()
        nrm = Vector((u.y, -u.x))
        ring = []
        for (x, o) in sec:
            p = pts[k] + nrm * o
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


def rrect_xz(x0, x1, z0, z1, y, r=0.006, n=3):
    return [(u, y, v) for (u, v) in lib.rect2d(x0, x1, z0, z1, r, n)]


def dup(ob, name, M, asm=None):
    """Copy of a master part, moved by matrix M."""
    new = ob.copy()
    new.data = ob.data.copy()
    new.name = name
    new.data.transform(M)
    lib.get_col(lib.COLLECTION).objects.link(new)
    if asm is not None:
        asm.add(new)
    return new


def kill(ob):
    d = ob.data
    bpy.data.objects.remove(ob)
    if d.users == 0:
        bpy.data.meshes.remove(d)


def tf(ob, M):
    ob.data.transform(M)
    return ob


def text_bm(body, size, depth):
    """Raised lettering as a bmesh lying in the XY plane, centred on the origin."""
    cu = bpy.data.curves.new("eng_txt", "FONT")
    cu.body = body
    cu.size = size
    cu.extrude = depth / 2
    cu.align_x = "CENTER"
    cu.align_y = "CENTER"
    cu.space_character = 1.15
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
    return lib.cyl("bore", p - a * 0.003, p + a * 0.0002, r, seg=20, **kw)


def stub(name, root, end, r, mat, bead=True, hollow=True):
    """Hose stub: tube from root to end with a bead near the tip and an open bore.
    The end face is centred exactly on `end`."""
    root, end = Vector(root), Vector(end)
    d = (end - root).normalized()
    p = [lib.cyl(name, root, end, r, seg=20, mat=mat)]
    if bead:
        p.append(lib.lathe(name, [(r, 0.0), (r + 0.0018, 0.0012), (r + 0.0018, 0.0045),
                                  (r, 0.0057)], origin=end - d * 0.009, axis=d, seg=20,
                           closed=True, mat=mat))
    if hollow:
        p.append(bore(end, d, r - 0.003))
    return p


def cast(obs, voxel=0.0022, it=10):
    """Parts of one casting melted together: the joints get the soft radii of a casting instead of the edge of a weld."""
    ob = lib.join("cast", obs)
    ob.modifiers.clear()
    me, slot = ob.data, ob.data.materials[0]
    m = ob.modifiers.new("R", "REMESH")
    m.mode, m.voxel_size, m.use_smooth_shade = "VOXEL", voxel, True
    q = ob.modifiers.new("S", "SMOOTH")
    q.factor, q.iterations = 0.5, it
    dg = bpy.context.evaluated_depsgraph_get()
    dg.update()
    new = bpy.data.meshes.new_from_object(ob.evaluated_get(dg))
    ob.modifiers.clear()
    ob.data = new
    bpy.data.meshes.remove(me)
    new.materials.clear()
    new.materials.append(slot)
    new.polygons.foreach_set("material_index", [0] * len(new.polygons))
    new.shade_smooth()
    return ob


def J(name, obs, asm):
    return lib.join(name, [o for o in obs if o is not None], asm=asm)


# ---------------------------------------------------------------------------
# cylinder block, end plates, main caps
# ---------------------------------------------------------------------------
def _block(E):
    prof = lib.fillet2d([(-0.095, Z_DECK, 0), (-0.095, 0.770), (-0.118, 0.715),
                         (-0.118, Z_RAIL, 0), (0.118, Z_RAIL, 0), (BULGE, 0.690),
                         (BULGE, 0.760), (0.118, 0.790), (0.118, Z_DECK, 0)], r=0.012, n=4)
    blk = lib.prism("eng_block_casting", prof, "YZ", XF, XR, mat="paint_engine", bevel=0.0025)
    cut = []
    for c in CYL:                                    # cylinder bores
        cut.append(lib.cyl("c", (c, 0, 0.735), (c, 0, Z_DECK + 0.01), BORE_R, seg=64))
    chamber = [(-0.100, 0.60), (0.100, 0.60)] + lib.arc2d(0, ZC, 0.100, 8, 172, 18)
    for (a, b) in BAYS:                              # crankcase bays between the bulkheads
        cut.append(lib.prism("c", chamber, "YZ", a, b, bevel=0))
    cut.append(lib.box("c", XF - 0.01, 0.4535, -0.100, 0.100, 0.60, ZC, bevel=0))
    for (a, b), r in zip(BULK, MAIN_R):              # main bearing bores, stepped
        cut.append(xcyl("c", a - 0.01, b + 0.004, 0, ZC, r + 0.002, seg=40))
    cut.append(xcyl("c", 0.4535, XR + 0.01, 0, ZC, 0.050, seg=40))
    cut.append(xcyl("c", XF - 0.01, 0.462, CAM_Y, CAM_Z, 0.0245, seg=32))      # cam tunnel
    for x in VX:                                     # tappet bores
        cut.append(lib.cyl("c", (x, CAM_Y, CAM_Z), (x, CAM_Y, 0.82), 0.0127, seg=20))
    cut.append(lib.box("c", -0.164, 0.431, 0.062, 0.140, 0.805, 0.925, bevel=0))   # tappet chest
    for x in VX:                                     # pushrod holes through the deck
        cut.append(lib.cyl("c", push_pt(x, 0.915), push_pt(x, 0.955), 0.0065, seg=14))
    cut.append(lib.cyl("c", DW(0, 0, -0.20), DW(0, 0, 0.09), 0.0145, seg=24))   # distributor drive
    cut.append(lib.box("c", X_FUEL - 0.008, X_FUEL + 0.008, 0.105, 0.14, 0.712, 0.740, bevel=0))
    cut.append(xcyl("c", XF - 0.01, XF + 0.010, WP_Y, WP_Z, 0.020, seg=24))     # water pump port
    plug_x = [-0.100, 0.060, 0.205, 0.365]
    for x in plug_x:                                 # core plug seats
        cut.append(lib.cyl("c", (x, -0.110, 0.855), (x, -0.091, 0.855), 0.019, seg=24))
    lib.boolean_cut(blk, cut)
    E.add(blk)

    d = []
    # sump flange with the crankcase opening
    # (notched at the rear where the crank flange and its seal hang below the joint face)
    for sy in (-1, 1):
        fo = [(XF, sy * RAIL_HW), (XR, sy * RAIL_HW), (XR, sy * ARCH_HW), (0.4535, sy * ARCH_HW),
              (0.4535, sy * CASE_HW), (XF, sy * CASE_HW)]
        rail = lib.prism("d", fo[::sy], "XY", Z_RAIL, Z_RAIL + 0.010, mat="paint_engine",
                         bevel=0.0015)
        if sy > 0:      # the oil pump spigot comes down through the edge of the rail
            lib.boolean_cut(rail, [lib.cyl("c", DW(0, 0, -0.20), DW(0, 0, 0.0), 0.0145, seg=24)])
        d.append(rail)
    d.append(lib.box("d", XF, XF + 0.003, -CASE_HW, CASE_HW, Z_RAIL, Z_RAIL + 0.005,
                     mat="paint_engine", bevel=0))
    # bell-housing flange at the rear
    ab = math.degrees(math.asin(0.138 * math.sin(math.radians(8)) / 0.060))
    fl = lib.arc2d(0, ZC, 0.138, -8, 188, 40) + lib.arc2d(0, ZC, 0.060, 180 + ab, -ab, 32)
    d.append(lib.prism("d", fl, "YZ", 0.477, XR, mat="paint_engine", bevel=0.002))
    # left flank: ribs at the bulkheads, a rail under the deck
    for (a, b) in BULK[1:3]:
        m = (a + b) / 2
        d.append(lib.box("d", m - 0.007, m + 0.007, -0.103, -0.093, 0.775, 0.935,
                         mat="paint_engine", bevel=0.003))
    d.append(lib.box("d", XF, XR, -0.101, -0.093, 0.922, Z_DECK, mat="paint_engine", bevel=0.003))
    for m in MAINS[1:3]:
        d.append(lib.box("d", m - 0.008, m + 0.008, -0.125, -0.114, Z_RAIL + 0.008, 0.712,
                         mat="paint_engine", bevel=0.003))
    # right flank: distributor boss, oil filter pad, fuel pump pad, dipstick boss
    # (the boss sleeves the bore from where it breaks out of the flank; trimmed to the flank)
    boss = lib.ring("d", DW(0, 0, -0.036), DW(0, 0, 0.075), 0.022, 0.0145, seg=28,
                    mat="paint_engine")
    lib.boolean_cut(boss, [lib.prism("c", prof, "YZ", X_D - 0.05, X_D + 0.05, bevel=0)])
    d.append(boss)
    d.append(lib.box("d", 0.048, 0.102, 0.132, 0.139, 0.702, 0.752, mat="paint_engine",
                     bevel=0.002))
    d.append(lib.prism("d", lib.rect2d(X_FUEL - 0.032, X_FUEL + 0.032, 0.698, 0.754, 0.008), "XZ",
                       0.132, 0.139, holes=[lib.rect2d(X_FUEL - 0.008, X_FUEL + 0.008, 0.712, 0.740)],
                       mat="paint_engine", bevel=0.0015))
    d.append(lib.ring("d", (0.1325, 0.128, 0.745), (0.1325, 0.1385, 0.7665), 0.0095, 0.0048,
                      seg=16, mat="paint_engine"))
    # oil gallery along the right flank
    for (a, b) in ((XF + 0.004, X_D - 0.022), (X_D + 0.022, XR - 0.02)):
        d.append(xcyl("d", a, b, 0.125, 0.662, 0.008, mat="paint_engine", seg=16))
    J("eng_block_details", d, E)
    plugs = [lib.lathe("p", [(0.0, 0.0), (0.0186, 0.0), (0.0186, 0.004), (0.016, 0.004),
                             (0.016, 0.0015), (0.0, 0.0015)], origin=(x, -0.0915, 0.855),
                       axis=(0, -1, 0), seg=24, mat="steel") for x in plug_x]
    J("eng_block_core_plugs", plugs, E)
    lib.lathe("eng_oil_pressure_sender", [(0.0, 0.0), (0.007, 0.0), (0.007, 0.008), (0.013, 0.010),
                                          (0.013, 0.026), (0.004, 0.030), (0.004, 0.038),
                                          (0.0, 0.038)], origin=(0.180, BULGE - 0.001, 0.705),
              axis=(0, 1, 0), seg=18, mat="eng_passivated", asm=E)

    # front end plate (between block and timing gears) -------------------------------
    fp = hull([(0, ZC, 0.063), (CAM_Y, CAM_Z, 0.094)],
              extra=[(-0.118, 0.636), (0.118, 0.636), (-0.118, 0.662)], n=48)
    lib.prism("eng_front_end_plate", fp, "YZ", X_PLATE, XF, mat="eng_sheet", asm=E, bevel=0.001,
              holes=[lib.circle2d(0, ZC, 0.030, 32), lib.circle2d(CAM_Y, CAM_Z, 0.027, 28)])
    # rear end plate (between block and bell housing): starter nose goes through it
    rp = hull([(0, ZC, 0.192), (ST_Y, ST_Z, 0.047)], n=64)
    lib.prism("eng_rear_end_plate", rp, "YZ", XR, S.X_ENGINE_REAR, mat="eng_sheet", asm=E,
              bevel=0.001, holes=[lib.circle2d(0, ZC, 0.052, 40),
                                  lib.circle2d(ST_Y, ST_Z, 0.0225, 24)])
    hexes("eng_rear_end_plate_bolts",
          [(0.477, 0.126 * math.cos(a), ZC + 0.126 * math.sin(a))
           for a in [math.radians(v) for v in (40, 90, 135, 178)]],
          (-1, 0, 0), r=0.007, h=0.006, washer=0.010, asm=E)
    lib.ring("eng_crank_rear_seal", (0.470, 0, ZC), (0.486, 0, ZC), 0.050, 0.0464, mat="rubber",
             asm=E, seg=40)
    # lower half of the rear seal housing: closes the arch under the block, the sump seals on it
    a0 = math.degrees(math.asin((ZC - Z_RAIL) / ARCH_R))
    a1 = math.degrees(math.asin((ZC - Z_RAIL) / 0.0502))
    ret = (lib.arc2d(0, ZC, ARCH_R, 180 + a0, 360 - a0, 24)
           + lib.arc2d(0, ZC, 0.0502, 360 - a1, 180 + a1, 24))
    lib.prism("eng_rear_seal_retainer", ret, "YZ", 0.456, XR, mat="alu_cast", asm=E, bevel=0)

    # main bearing caps ---------------------------------------------------------------
    MC = Asm("eng_main_caps", "Main bearing caps", G, parent=E, out=(0, 0, -1),
             info={"Quantity": "4", "Journals": "67 to 71.5 mm, larger toward the rear"})
    for i, (m, r) in enumerate(zip(MAINS, MAIN_R)):
        rb = r + 0.002
        cap = ([(-0.060, ZC), (-rb, ZC)] + lib.arc2d(0, ZC, rb, 180, 360, 16)[1:-1]
               + [(rb, ZC), (0.060, ZC), (0.060, ZC - 0.045), (-0.060, ZC - 0.045)])
        xa = max(m - 0.013, XF + 0.0045)
        lib.prism(f"eng_main_cap_{i + 1}", cap, "YZ", xa, m + 0.013, mat="cast_iron",
                  asm=MC, bevel=0.003)
        hexes(f"eng_main_cap_bolts_{i + 1}", [(m, -0.048, ZC - 0.045), (m, 0.048, ZC - 0.045)],
              (0, 0, -1), r=0.0085, h=0.007, washer=0.011, mat="steel_dark", asm=MC)
        lib.ring(f"eng_main_bearing_{i + 1}", (xa + 0.001, 0, ZC), (m + 0.012, 0, ZC), rb - 0.0001,
                 r + 0.0003, mat="eng_bearing", asm=MC, seg=40)


# ---------------------------------------------------------------------------
# crankshaft
# ---------------------------------------------------------------------------
def _crank(E):
    C = Asm("eng_crankshaft", "Crankshaft", G, parent=E, out=(0, 0, -1), info={
        "Main Bearings": "4",
        "Stroke": "101.6 mm",
        "Firing Order": "1-5-3-6-2-4",
    })
    p = []
    for (a, b), r in zip(MAIN_J, MAIN_R):
        p.append(xcyl("k", a, b, 0, ZC, r, mat="steel_brushed", seg=40))
    for i, c in enumerate(CYL):
        py, pz = pin_pos(i)
        p.append(xcyl("k", c - PIN_HW, c + PIN_HW, py, pz, 0.027, mat="steel_brushed", seg=36))
    # cheeks next to the main journals, each with a counterweight
    cheeks = [(0, MAIN_J[0][1], CYL[0] - PIN_HW), (1, CYL[1] + PIN_HW, MAIN_J[1][0]),
              (2, MAIN_J[1][1], CYL[2] - PIN_HW), (3, CYL[3] + PIN_HW, MAIN_J[2][0]),
              (4, MAIN_J[2][1], CYL[4] - PIN_HW), (5, CYL[5] + PIN_HW, MAIN_J[3][0])]
    for i, x0, x1 in cheeks:
        py, pz = pin_pos(i)
        opp = THETA[i] + 180
        web = hull([(py, pz, 0.036), (0, ZC, 0.042)],
                   extra=lib.arc2d(0, ZC, 0.080, opp - 52, opp + 52, 16))
        p.append(lib.prism("k", web, "YZ", x0, x1, mat="eng_forged", bevel=0.0025))
    # the long webs joining the two crank pins of a pair (no main bearing between them)
    for i in (0, 2, 4):
        ya, za = pin_pos(i)
        yb, zb = pin_pos(i + 1)
        x0, x1 = CYL[i] + PIN_HW, CYL[i + 1] - PIN_HW
        p.append(lib.prism("k", hull([(ya, za, 0.037), (yb, zb, 0.027)]), "YZ", x0, x0 + 0.022,
                           mat="eng_forged", bevel=0.0025))
        p.append(lib.prism("k", hull([(ya, za, 0.030), (yb, zb, 0.030)]), "YZ", x0 + 0.022,
                           x1 - 0.022, mat="eng_forged", bevel=0.0025))
        p.append(lib.prism("k", hull([(ya, za, 0.027), (yb, zb, 0.037)]), "YZ", x1 - 0.022, x1,
                           mat="eng_forged", bevel=0.0025))
    # nose (timing gear, pulley) and rear flange
    xn = MAIN_J[0][0]
    p.append(nxlathe("k", [(0.0225, 0.0), (0.0225, xn + 0.232), (0.016, xn + 0.234),
                           (0.016, xn + 0.292), (0.0, xn + 0.292)], xn, 0, ZC, seg=28, mat="steel"))
    p.append(xlathe("k", [(MAIN_R[3], 0.0), (0.046, 0.002), (0.046, 0.050), (0.0, 0.050)],
                    MAIN_J[3][1], 0, ZC, mat="steel_brushed", seg=40))
    J("eng_crankshaft_forging", p, C)
    lib.box("eng_crankshaft_key", -0.2135, -0.1965, -0.0025, 0.0025, ZC + 0.021, ZC + 0.0255,
            mat="steel", asm=C, bevel=0.0005)
    return C


def _rod_outline(zb, zs, rb, rs, W, ri, upper=True):
    """Con-rod in the Y-Z plane: big end centre (0, zb), small end centre (0, zs)."""
    if upper:
        a = math.degrees(math.asin(0.016 / rb))
        b = math.degrees(math.asin(0.011 / rs))
        pts = [(W, zb), (W, zb + 0.012)]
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
    C = 0.0505               # gudgeon pin centre -> crown
    prof = [(0.0, C - 0.0025), (0.028, C - 0.0025), (0.033, C), (0.0452, C), (0.0466, C - 0.0016),
            (0.0466, C - 0.0070), (0.0436, C - 0.0070), (0.0436, C - 0.0095), (0.0466, C - 0.0095),
            (0.0466, C - 0.0135), (0.0436, C - 0.0135), (0.0436, C - 0.0160),
            (0.0466, C - 0.0160), (0.0466, C - 0.0205), (0.0436, C - 0.0205),
            (0.0436, C - 0.0250), (0.0466, C - 0.0250), (0.0466, -0.040), (0.0425, -0.040),
            (0.0425, C - 0.030), (0.0, C - 0.030)]
    rings = [(C - 0.0095, C - 0.0070), (C - 0.0160, C - 0.0135), (C - 0.0250, C - 0.0205)]
    # masters, built round the gudgeon pin (piston) and round the crank pin (rod)
    body = zlathe("pb", prof, 0, 0, 0, seg=48, mat="alu")
    lib.boolean_cut(body, [xcyl("c", -0.06, 0.06, 0, 0, 0.0122, seg=24)])
    bosses = [lib.ring("pb", (sx * 0.016, 0, 0), (sx * 0.042, 0, 0), 0.019, 0.0122, mat="alu",
                       seg=24) for sx in (-1, 1)]
    m_body = J("m", [body] + bosses, None)
    m_rings = [lib.ring("m", (0, 0, h0 + 0.0002), (0, 0, h1 - 0.0002), BORE_R - 0.0002, 0.0438,
                        mat="steel_dark" if k < 2 else "steel", seg=48)
               for k, (h0, h1) in enumerate(rings)]
    m_pin = lib.ring("m", (-0.038, 0, 0), (0.038, 0, 0), 0.0120, 0.0075, mat="steel_brushed",
                     seg=24)
    rb, rs, W, ri = 0.037, 0.019, 0.042, 0.0287
    rod = lib.prism("r", _rod_outline(0, ROD_L, rb, rs, W, ri), "YZ", -0.0125, 0.0125,
                    holes=[lib.circle2d(0, ROD_L, 0.0121, 24)], mat="eng_forged", bevel=0.002)
    webs = [lib.box("r", sx * 0.0115 - 0.0015, sx * 0.0115 + 0.0015, -0.0075, 0.0075, 0.044,
                    ROD_L - 0.024, mat="eng_forged", bevel=0.001) for sx in (-1, 1)]
    m_rod = J("m", [rod] + webs, None)
    m_cap = lib.prism("m", _rod_outline(0, ROD_L, rb, rs, W, ri, upper=False), "YZ", -0.0125, 0.0125,
                      mat="eng_forged", bevel=0.002)
    m_nuts = hexes("m", [(0, -0.0355, -0.012), (0, 0.0355, -0.012)], (0, 0, -1), r=0.0058,
                   h=0.006, mat="steel_dark")
    m_brg = lib.ring("m", (-0.0125, 0, 0), (0.0125, 0, 0), ri - 0.0001, 0.0274, mat="eng_bearing",
                     seg=36)
    for n, c in enumerate(CYL, start=1):
        py, pz = pin_pos(n - 1)
        zs = gudgeon_z(n - 1)
        Mp = Matrix.Translation((c, 0, zs))
        Mr = Matrix.Translation((c, py, pz)) @ Matrix.Rotation(math.asin(py / ROD_L), 4, "X")
        P = Asm(f"eng_piston_{n}", f"Piston and connecting rod, No. {n}", G, parent=E,
                out=(0, 0, 1), info={
                    "Bore": "94 mm",
                    "Rings": "2 compression, 1 oil",
                    "Material": "aluminium alloy",
                })
        dup(m_body, f"eng_piston_{n}_body", Mp, P)
        for k, r in enumerate(m_rings):
            dup(r, f"eng_piston_{n}_ring_{k + 1}", Mp, P)
        dup(m_pin, f"eng_piston_{n}_pin", Mp, P)
        R = Asm(f"eng_conrod_{n}", f"Connecting rod, No. {n}", G, parent=P, out=(0, 0, -1), info={
            "Section": "I-section, forged steel",
            "Big End": "split, 2 bolts",
            "Crank Pin": "54 mm",
        })
        dup(m_rod, f"eng_conrod_{n}_rod", Mr, R)
        dup(m_cap, f"eng_conrod_{n}_cap", Mr, R)
        dup(m_nuts, f"eng_conrod_{n}_nuts", Mr, R)
        dup(m_brg, f"eng_conrod_{n}_bearing", Mr, R)
    for m in [m_body, m_pin, m_rod, m_cap, m_nuts, m_brg] + m_rings:
        kill(m)


# ---------------------------------------------------------------------------
# camshaft, tappets, pushrods, timing gears and cover
# ---------------------------------------------------------------------------
def _valve_train_low(E):
    CM = Asm("eng_camshaft", "Camshaft", G, parent=E, out=(-1, 0, 0), info={
        "Location": "in the cylinder block",
        "Lobes": "12",
        "Journals": "4, smaller toward the rear",
        "Drive": "gears from the crankshaft",
    })
    p = [xcyl("c", -0.218, 0.4525, CAM_Y, CAM_Z, 0.0125, mat="steel", seg=20)]
    cam_j = [(-0.184, -0.160), (0.0165, 0.045), (0.2195, 0.2395), (0.4245, 0.4525)]
    for (a, b), r in zip(cam_j, (0.0240, 0.02325, 0.0225, 0.02175)):
        p.append(xcyl("c", a, b, CAM_Y, CAM_Z, r, mat="steel_brushed", seg=32, edge=0.001))
    phases = [200, 310, 250, 180, 320, 230, 270, 190, 320, 240, 190, 300]
    for x, ph in zip(VX, phases):
        lobe = []
        for k in range(28):
            a = 2 * math.pi * k / 28
            r = 0.0165 + 0.0062 * max(0.0, math.cos(a - math.radians(ph))) ** 1.6
            lobe.append((CAM_Y + r * math.cos(a), CAM_Z + r * math.sin(a)))
        p.append(lib.prism("c", lobe, "YZ", x - 0.007, x + 0.007, mat="steel_brushed",
                           bevel=0.0008))
    # skew gear for the distributor / oil pump drive, eccentric for the fuel pump
    p.append(lib.prism("c", gear(CAM_Y, CAM_Z, 0.0185, 0.0212, 14), "YZ", X_D - 0.004,
                       X_D + 0.004, mat="steel", bevel=0))
    p.append(xcyl("c", X_FUEL - 0.006, X_FUEL + 0.006, CAM_Y + 0.0035, CAM_Z, 0.0185,
                  mat="steel_brushed", seg=28))
    J("eng_camshaft_shaft", p, CM)

    TP = Asm("eng_tappets", "Tappets (valve lifters)", G, parent=E, out=(0, 1, 0.3), info={
        "Quantity": "12",
        "Type": "solid, ride on the cam lobes",
    })
    m = zlathe("m", [(0.0, 0.0), (0.0122, 0.0), (0.0122, 0.0715), (0.008, 0.0715), (0.006, 0.066),
                     (0.0, 0.066)], 0, 0, 0, mat="steel", seg=20)
    for i, x in enumerate(VX):
        dup(m, f"eng_tappet_{i + 1}", Matrix.Translation((x, CAM_Y, CAM_Z + 0.0175)), TP)
    kill(m)

    PR = Asm("eng_pushrods", "Pushrods", G, parent=E, out=(0, 0, 1), info={
        "Quantity": "12",
        "Purpose": "carry the cam lift up to the rockers",
    })
    for i, x in enumerate(VX):
        lib.tube(f"eng_pushrod_{i + 1}", [push_pt(x, 0.8095), push_pt(x, 0.818),
                                          push_pt(x, 1.034), push_pt(x, 1.040)],
                 [0.005, 0.0036, 0.0036, 0.0045], seg=10, mat="steel_brushed", asm=PR)


def _cover_outline(grow=0.0):
    return hull([(0, ZC, 0.058 + grow), (CAM_Y, CAM_Z, 0.089 + grow)], n=48)


def _timing(E):
    TD = Asm("eng_timing", "Timing gears", G, parent=E, out=(-1, 0, 0), info={
        "Drive": "gear to gear, no chain or belt",
        "Ratio": "2 : 1",
    })
    x0, x1 = -0.214, -0.196
    g = lib.prism("t", gear(0, ZC, 0.0378, 0.0420, 24, phase=0.05), "YZ", x0, x1,
                  holes=[lib.circle2d(0, ZC, 0.0226, 24)], mat="steel", bevel=0)
    hub = lib.ring("t", (x0 - 0.002, 0, ZC), (x1, 0, ZC), 0.030, 0.0226, mat="steel", seg=28)
    J("eng_timing_gear_crank", [g, hub], TD)
    lh = [lib.circle2d(CAM_Y + 0.045 * math.cos(a), CAM_Z + 0.045 * math.sin(a), 0.014, 16)
          for a in [math.radians(18 + 72 * k) for k in range(5)]]
    g = lib.prism("t", gear(CAM_Y, CAM_Z, 0.0772, 0.0815, 48), "YZ", x0, x1,
                  holes=[lib.circle2d(CAM_Y, CAM_Z, 0.0126, 20)] + lh, mat="eng_fibre", bevel=0)
    hub = lib.ring("t", (x0 - 0.003, CAM_Y, CAM_Z), (x1, CAM_Y, CAM_Z), 0.024, 0.0126,
                   mat="steel", seg=24)
    J("eng_timing_gear_cam", [g, hub], TD)
    hexes("eng_timing_gear_cam_nut", [(x0 - 0.003, CAM_Y, CAM_Z)], (-1, 0, 0), r=0.013, h=0.008,
          washer=0.019, mat="steel_dark", asm=TD)
    tp = lib.prism("t", hull([(CAM_Y, CAM_Z, 0.030), (CAM_Y - 0.030, CAM_Z + 0.030, 0.009),
                              (CAM_Y + 0.030, CAM_Z - 0.030, 0.009)]), "YZ", -0.1955, X_PLATE,
                   holes=[lib.circle2d(CAM_Y, CAM_Z, 0.0130, 20)], mat="steel", bevel=0.0008)
    tb = hexes("t", [(-0.1955, CAM_Y - 0.030, CAM_Z + 0.030), (-0.1955, CAM_Y + 0.030, CAM_Z - 0.030)],
               (-1, 0, 0), r=0.0045, h=0.0005, mat="steel")
    J("eng_camshaft_thrust_plate", [tp, tb], TD)
    nxlathe("eng_crank_oil_slinger", [(0.0227, 0.0), (0.036, 0.0), (0.044, 0.004), (0.044, 0.005),
                                      (0.036, 0.0012), (0.0227, 0.0012)], x0 - 0.0025, 0, ZC,
            seg=36, closed=True, mat="steel", asm=TD)

    FC = Asm("eng_timing_cover", "Timing gear cover", G, parent=E, out=(-1, 0, 0), info={
        "Material": "pressed steel",
        "Seal": "crankshaft front oil seal",
    })
    cov = lib.prism("fc", _cover_outline(), "YZ", X_TCOVER, X_PLATE - 0.002, mat="eng_sheet",
                    bevel=0.008, bevel_seg=3)
    lib.boolean_cut(cov, [lib.prism("c", _cover_outline(-0.003), "YZ", X_TCOVER + 0.003, XF,
                                    bevel=0),
                          xcyl("c", X_TCOVER - 0.01, X_TCOVER + 0.01, 0, ZC, 0.030, seg=32)])
    fl = lib.prism("fc", _cover_outline(0.005), "YZ", X_PLATE - 0.003, X_PLATE, mat="eng_sheet",
                   bevel=0.0008, holes=[_cover_outline(-0.003)])
    nose = nxlathe("fc", [(0.030, 0.0), (0.040, 0.0), (0.038, 0.006), (0.030, 0.006)], X_TCOVER,
                   0, ZC, seg=32, closed=True, mat="eng_sheet")
    J("eng_timing_cover_pressing", [cov, fl, nose], FC)
    hexes("eng_timing_cover_bolts",
          [(X_PLATE - 0.003, y, z) for (y, z) in along(_cover_outline(0.005), 12, 0.004, 0.03)],
          (-1, 0, 0), r=0.004, h=0.004, washer=0.0, asm=FC)
    lib.ring("eng_crank_front_seal", (X_TCOVER - 0.004, 0, ZC), (X_TCOVER + 0.004, 0, ZC), 0.030,
             0.0222, mat="rubber", asm=FC, seg=32)
    # timing pointer above the crank pulley
    lib.prism("eng_timing_pointer", [(-0.006, ZC + 0.058), (0.006, ZC + 0.058), (0.004, ZC + 0.076),
                                     (0.0, ZC + 0.082), (-0.004, ZC + 0.076)], "YZ",
              X_TCOVER - 0.0015, X_TCOVER, mat="zinc", asm=FC, bevel=0)

    CP = Asm("eng_crank_pulley", "Crankshaft pulley", G, parent=E, out=(-1, 0, 0),
             info={"Drives": "fan, water pump, alternator and air pump by two V-belts"})
    x0 = S.X_ENGINE_FRONT
    xlathe("eng_crank_pulley_wheel",
           [(0.0162, 0.006), (0.040, 0.006), (0.046, -0.022), (0.076, -0.022), (0.080, -0.018),
            (0.080, -0.013), (0.071, -0.005), (0.080, 0.003),
            (0.080, 0.015), (0.071, 0.023), (0.080, 0.031), (0.080, 0.040), (0.076, 0.044),
            (0.050, 0.044), (0.046, 0.040), (0.034, 0.040), (0.034, 0.053), (0.022, 0.053),
            (0.022, 0.066), (0.0162, 0.066)], x0, 0, ZC, seg=56, closed=True, mat="eng_sheet",
           asm=CP)
    hexes("eng_crank_pulley_nut", [(x0 + 0.006, 0, ZC)], (-1, 0, 0), r=0.019, h=0.012,
          washer=0.026, mat="steel_dark", asm=CP)


# ---------------------------------------------------------------------------
# sump, oil pump, oil filter, dipstick
# ---------------------------------------------------------------------------
def _oil(E):
    SP = Asm("eng_sump", "Sump (oil pan)", G, parent=E, out=(0, 0, -1), info={
        "Material": "pressed steel",
        "Shape": "shallow at the front over the axle, deep well at the rear",
    })
    x0, x1 = XF, 0.480
    zt = Z_RAIL - 0.0015
    outer = lib.fillet2d([(x0, zt, 0), (x1, zt, 0), (x1, 0.470, 0.025), (0.202, 0.470, 0.025),
                          (0.202, 0.555, 0.012), (x0, 0.555, 0.020)], n=5)
    inner = lib.fillet2d([(x0 + 0.003, zt + 0.01, 0), (x1 - 0.003, zt + 0.01, 0),
                          (x1 - 0.003, 0.473, 0.022), (0.205, 0.473, 0.022),
                          (0.205, 0.558, 0.009), (x0 + 0.003, 0.558, 0.017)], n=5)
    pan = lib.prism("s", outer, "XZ", -CASE_HW - 0.005, CASE_HW + 0.005, mat="eng_sheet",
                    bevel=0.008, bevel_seg=3)
    def arch():
        return xcyl("c", 0.462, x1 + 0.01, 0, ZC, ARCH_R, seg=48)

    lib.boolean_cut(pan, [lib.prism("c", inner, "XZ", -CASE_HW - 0.002, CASE_HW + 0.002, bevel=0),
                          arch()])
    fl = lib.prism("s", lib.rect2d(x0, x1, -RAIL_HW, RAIL_HW, 0.008), "XY", zt - 0.005, zt,
                   holes=[lib.rect2d(x0 + 0.004, x1 - 0.006, -CASE_HW, CASE_HW, 0.003)],
                   mat="eng_sheet", bevel=0.001)
    lib.boolean_cut(fl, [arch()])
    J("eng_sump_pan", [pan, fl], SP)
    gk = lib.prism("eng_sump_gasket", lib.rect2d(x0, x1, -RAIL_HW, RAIL_HW, 0.008), "XY", zt, Z_RAIL,
                   holes=[lib.rect2d(x0 + 0.004, x1 - 0.008, -CASE_HW, CASE_HW, 0.003)],
                   mat="eng_gasket", asm=SP, bevel=0)
    lib.boolean_cut(gk, [arch()])
    pts = []
    for k in range(10):
        x = x0 + 0.02 + (x1 - x0 - 0.04) * k / 9
        pts += [(x, -RAIL_HW + 0.006, zt - 0.005), (x, RAIL_HW - 0.006, zt - 0.005)]
    hexes("eng_sump_bolts", pts, (0, 0, -1), r=0.005, h=0.004, asm=SP)
    hexes("eng_sump_drain_plug", [(0.400, -0.045, 0.470)], (0, 0, -1), r=0.011, h=0.007,
          washer=0.014, mat="zinc", asm=SP)

    # oil pump: hangs in the sump well, driven by the distributor shaft ------------------
    OP = Asm("eng_oil_pump", "Oil pump", G, parent=E, out=(0, 0, -1), info={
        "Type": "gear pump in the sump",
        "Drive": "from the camshaft, on the distributor shaft",
    })
    lib.lathe("eng_oil_pump_body", [(0.0075, 0.0), (0.0135, 0.0), (0.0135, 0.082), (0.022, 0.088),
                                    (0.022, 0.118), (0.0185, 0.118), (0.0185, 0.094),
                                    (0.0075, 0.090)], origin=DW(0, 0, -0.060), axis=-D_U, seg=28,
              closed=True, mat="alu_cast", asm=OP)
    lib.cyl("eng_oil_pump_drive_shaft", DW(0, 0, -0.176), DW(0, 0, -0.016), 0.006,
            mat="steel", asm=OP, seg=12)
    tf(lib.prism("eng_oil_pump_rotor", gear(0, 0, 0.0125, 0.0165, 9), "XY", -0.177, -0.156,
                 mat="steel", asm=OP, bevel=0), DM)
    lib.lathe("eng_oil_pump_cover", [(0.0, 0.0), (0.023, 0.0), (0.023, 0.005), (0.0, 0.005)],
              origin=DW(0, 0, -0.178), axis=-D_U, seg=28, mat="steel_dark", asm=OP)
    hexes("eng_oil_pump_bolts", [DW(0.0195 * math.cos(a), 0.0195 * math.sin(a), -0.183)
                                 for a in (0.6, 2.7, 4.8)], -D_U, r=0.0035, h=0.003, asm=OP)
    st = Vector((0.345, 0.0, 0.482))
    lib.tube("eng_oil_pickup_pipe", [DW(0, 0, -0.182), DW(0, 0, -0.198), st + Vector((-0.03, 0.01, 0.022)),
                                     st + Vector((0, 0, 0.022)), st + Vector((0, 0, 0.012))],
             0.007, seg=12, fillet=0.014, mat="steel", asm=OP)
    zlathe("eng_oil_strainer", [(0.0, 0.0), (0.030, 0.0), (0.034, 0.004), (0.034, 0.010),
                                (0.012, 0.016), (0.0, 0.016)], st.x, st.y, st.z, seg=28,
           mat="steel", asm=OP)

    # oil filter ----------------------------------------------------------------------------
    OF = Asm("eng_oil_filter", "Oil filter", G, parent=E, out=(0, 1, -0.4), info={
        "Type": "full-flow",
        "Location": "on a bracket, right of the block",
    })
    fx, fy = 0.075, 0.195
    a = [lib.box("of", 0.050, 0.100, 0.139, 0.176, 0.705, 0.750, mat="alu_cast", bevel=0.005),
         zlathe("of", [(0.0, 0.0), (0.030, 0.0), (0.040, 0.010), (0.047, 0.016), (0.047, 0.027), (0.0, 0.027)],
                fx, fy, 0.712, seg=36, mat="alu_cast")]
    J("eng_oil_filter_head", a, OF)
    zlathe("eng_oil_filter_canister", [(0.0, 0.0), (0.045, 0.0), (0.045, 0.102), (0.042, 0.112), (0.030, 0.118),
                                       (0.0, 0.118)], fx, fy, 0.741, seg=40, mat="eng_can", asm=OF)
    lib.ring("eng_oil_filter_seal", (fx, fy, 0.739), (fx, fy, 0.741), 0.0455, 0.040, mat="rubber",
             asm=OF, seg=40)
    hexes("eng_oil_filter_bolt", [(fx, fy, 0.859)], (0, 0, 1), r=0.010, h=0.008, washer=0.015,
          mat="zinc", asm=OF)
    hexes("eng_oil_filter_head_bolts", [(0.060, 0.176, 0.740), (0.090, 0.176, 0.740)], (0, 1, 0),
          r=0.0055, h=0.005, asm=OF)

    DS = Asm("eng_dipstick", "Dipstick", G, parent=E, out=(0, 0.3, 1), info={
        "Purpose": "checking the oil level in the sump",
    })
    path = [(0.1325, 0.1385, 0.7665), (0.1325, 0.150, 0.790), (0.1325, 0.150, 0.955)]
    lib.tube("eng_dipstick_tube", path, 0.0045, seg=10, fillet=0.02, mat="steel_dark", asm=DS)
    hd = [lib.cyl("h", (0.1325, 0.150, 0.955), (0.1325, 0.150, 0.966), 0.006, mat="steel", seg=12),
          lib.ring("h", (0.1305, 0.150, 0.978), (0.1345, 0.150, 0.978), 0.013, 0.0095,
                   mat="steel", seg=20),
          lib.tube("h", [(0.1325, 0.150, 0.80), (0.1325, 0.150, 0.966)], 0.0016, seg=6,
                   mat="steel")]
    J("eng_dipstick_stick", hd, DS)


# ---------------------------------------------------------------------------
# cylinder head, gasket, valve gear, valve cover, spark plugs, side cover
# ---------------------------------------------------------------------------
def _head(E):
    HG = Asm("eng_head_gasket", "Cylinder head gasket", G, parent=E, out=(0, 0, 1), info={
        "Seals": "six combustion chambers, water and oil passages",
    })
    holes = [lib.circle2d(c, 0, BORE_R + 0.0015, 40) for c in CYL]
    holes += [lib.circle2d(x, push_pt(x, Z_DECK).y, 0.0072, 12) for x in VX]
    lib.prism("eng_head_gasket_sheet", lib.rect2d(XF + 0.001, XR - 0.001, HEAD_YL + 0.001,
                                                  HEAD_YR - 0.001, 0.004), "XY", Z_DECK + 0.0001,
              Z_HEAD0 - 0.0001, holes=holes, mat="eng_gasket", asm=HG, bevel=0)

    H = Asm("eng_head", "Cylinder head", G, parent=E, out=(0, 0, 1), info={
        "Material": "cast iron",
        "Valves": "12, overhead, in line",
        "Valve Heads": "46 mm inlet, 37.5 mm exhaust",
    })
    body = lib.box("h", XF, XR, HEAD_YL, HEAD_YR, Z_HEAD0, Z_FLOOR, mat="paint_engine",
                   bevel=0.003)
    cut = []
    for x in IN_X:                                   # 3 siamesed inlet ports
        cut.append(lib.cyl("c", (x, HEAD_YL - 0.01, ZP), (x, HEAD_YL + 0.040, ZP), 0.0185, seg=24))
    for x, r in zip(EX_X, EX_R):                     # 4 exhaust ports
        cut.append(lib.cyl("c", (x, HEAD_YL - 0.01, ZP), (x, HEAD_YL + 0.040, ZP), r - 0.003,
                           seg=24))
    for i, c in enumerate(CYL):
        seat = Vector((c, HEAD_YR, 0.983))
        cut.append(lib.cyl("c", seat + PLUG_A * 0.01, seat - PLUG_A * 0.062, 0.0072, seg=16))
        s = -1 if i % 2 == 0 else 1                  # combustion chamber: both valves + plug side
        cut.append(lib.prism("c", hull([(c + s * 0.0255, VALVE_Y, 0.0205),
                                        (c - s * 0.0195, VALVE_Y, 0.0250),
                                        (c, 0.012, 0.018)]), "XY", Z_HEAD0 - 0.01, Z_HEAD0 + 0.011,
                             bevel=0))
    ty, tz = TH_Y, TH_Z
    cut.append(xcyl("c", XF - 0.01, XF + 0.0115, ty, tz, 0.0245, seg=28))      # thermostat recess
    for x in VX:
        cut.append(lib.cyl("c", push_pt(x, Z_HEAD0 - 0.012), push_pt(x, Z_FLOOR + 0.012), 0.0065,
                           seg=14))
        cut.append(lib.cyl("c", (x, VALVE_Y, Z_HEAD0), (x, VALVE_Y, Z_FLOOR + 0.01), 0.0046,
                           seg=12))
    lib.boolean_cut(body, cut)
    d = [body]
    # water outlet boss at the front (thermostat housing bolts to its face)
    tur = lib.box("h", XF, -0.170, ty - 0.042, ty + 0.042, Z_FLOOR - 0.004, tz + 0.033,
                  mat="paint_engine", bevel=0.003)
    lib.boolean_cut(tur, [xcyl("c", XF - 0.01, XF + 0.0115, ty, tz, 0.0245, seg=28)])
    d.append(tur)
    # valve cover rim
    d.append(lib.prism("h", lib.rect2d(VC_X0 - 0.005, VC_X1 + 0.005, VC_Y0 - 0.005, VC_Y1 + 0.004,
                                       0.022, 5), "XY", Z_FLOOR - 0.002, Z_HEAD1,
                       holes=[lib.rect2d(VC_X0 + 0.004, VC_X1 - 0.006, VC_Y0 + 0.006, VC_Y1 - 0.006,
                                         0.016, 5)], mat="paint_engine", bevel=0.001))
    for x in PED_X:         # rocker shaft pedestals
        d.append(lib.box("h", x - 0.008, x + 0.008, SHAFT_Y - 0.013, SHAFT_Y + 0.013,
                         Z_FLOOR - 0.002, SHAFT_Z - 0.003, mat="paint_engine", bevel=0.002))
    for x in VX:            # valve spring seats
        d.append(lib.ring("h", (x, VALVE_Y, Z_FLOOR - 0.002), (x, VALVE_Y, Z_FLOOR + 0.0015), 0.0142,
                          0.0046, mat="paint_engine", seg=20))
    for c in CYL:           # spark plug bosses
        seat = Vector((c, HEAD_YR, 0.983))
        d.append(lib.ring("h", seat - PLUG_A * 0.014, seat + PLUG_A * 0.004, 0.0125, 0.0072,
                          mat="paint_engine", seg=18))
    # heater feed union: elbow in the rear face of the head, left corner
    hp = HEATER_OUT
    d.append(xcyl("h", XR - 0.004, XR + 0.002, -0.078, 0.976, 0.0150, mat="paint_engine", seg=24))
    u = stub("hu", hp - Vector((0, 0, 0.022)), hp, 0.0085, "eng_passivated")
    u.append(lib.tube("hu", [(XR + 0.001, -0.078, 0.976), (hp.x, -0.080, 0.976), (hp.x, hp.y, hp.z - 0.020)], 0.0105, seg=18,
                      fillet=0.010, mat="eng_passivated"))
    u.append(hexes("hu", [(XR + 0.002, -0.078, 0.976)], (1, 0, 0), r=0.0135, h=0.007, mat="eng_passivated"))
    J("eng_head_heater_union", u, H)
    J("eng_head_casting", d, H)
    # head bolts: two rows under the valve cover, one row along the manifold side
    bx = [(CYL[i] + CYL[i + 1]) / 2 for i in range(5)] + [CYL[5] + 0.052]
    pts = [(x, -0.038, Z_FLOOR) for x in bx] + [(x, 0.052, Z_FLOOR) for x in bx]
    hexes("eng_head_bolts", pts, (0, 0, 1), r=0.0095, h=0.009, washer=0.0125, mat="steel_dark",
          asm=H)
    # water temperature sender beside the outlet
    lib.lathe("eng_head_temp_sender", [(0.0, 0.0), (0.0085, 0.0), (0.0085, 0.008), (0.006, 0.010),
                                       (0.006, 0.014), (0.0025, 0.015), (0.0025, 0.022),
                                       (0.0, 0.022)], origin=(XF, -0.062, 0.972),
              axis=(-1, 0, 0), seg=6, mat="eng_passivated", asm=H, smooth=None)

    # valves ----------------------------------------------------------------------
    V = Asm("eng_valves", "Valves", G, parent=H, out=(0, 0, -1), info={
        "Quantity": "12 (6 inlet, 6 exhaust)",
        "Stem": "8 mm",
    })
    zv = Z_HEAD0 + 0.003
    L = 1.050 - zv
    for i, (x, t) in enumerate(zip(VX, VTYPE)):
        rh = 0.0230 if t == "I" else 0.01875
        zlathe(f"eng_valve_{i + 1}", [(0.0, 0.0), (rh, 0.0), (rh, 0.0018), (0.0065, 0.0095),
                                      (0.004, 0.018), (0.004, L - 0.006), (0.0033, L - 0.005),
                                      (0.0033, L - 0.003), (0.004, L - 0.002), (0.004, L),
                                      (0.0, L)], x, VALVE_Y, zv, seg=24,
               mat="steel" if t == "I" else "steel_dark", asm=V)
    VS = Asm("eng_valve_springs", "Valve springs and retainers", G, parent=H, out=(0, 0, 1),
             info={"Quantity": "12"})
    ms = lib.spring("m", (0, 0, 0.0036), 0.0118, 0.0018, 0.0338, turns=5.5, seg=7, per_turn=16,
                    mat="steel_dark")
    mr = zlathe("m", [(0.0046, 0.0), (0.010, 0.0), (0.014, 0.003), (0.014, 0.0055),
                      (0.0046, 0.0055)], 0, 0, 0.038, seg=20, closed=True, mat="steel")
    for i, x in enumerate(VX):
        M = Matrix.Translation((x, VALVE_Y, Z_FLOOR))
        dup(ms, f"eng_valve_spring_{i + 1}", M, VS)
        dup(mr, f"eng_valve_retainer_{i + 1}", M, VS)
    kill(ms)
    kill(mr)

    # rocker shaft ----------------------------------------------------------------
    RS = Asm("eng_rocker_shaft", "Rocker shaft and rockers", G, parent=H, out=(0, 0, 1),
             info={"Rockers": "12, with adjusting screws",
                   "Supports": "6 pedestals on the cylinder head"})
    xcyl("eng_rocker_shaft_tube", VX[0] - 0.014, VX[-1] + 0.014, SHAFT_Y, SHAFT_Z, 0.0095,
         mat="steel_brushed", asm=RS, seg=20, edge=0.001)
    caps = []
    for x in PED_X:
        caps.append(lib.box("r", x - 0.008, x + 0.008, SHAFT_Y - 0.013, SHAFT_Y + 0.013,
                            SHAFT_Z - 0.003, SHAFT_Z + 0.014, mat="cast_iron", bevel=0.003))
    J("eng_rocker_pedestal_caps", caps, RS)
    hexes("eng_rocker_pedestal_bolts", [(x, SHAFT_Y, SHAFT_Z + 0.014) for x in PED_X
                                        if x not in VC_STUDS], (0, 0, 1), r=0.0065, h=0.006,
          washer=0.009, mat="steel_dark", asm=RS)
    st = [lib.cyl("s", (x, SHAFT_Y, SHAFT_Z + 0.014), (x, SHAFT_Y, Z_VC + 0.008), 0.0035,
                  mat="steel", seg=10) for x in VC_STUDS]
    st.append(hexes("s", [(x, SHAFT_Y, SHAFT_Z + 0.014) for x in VC_STUDS], (0, 0, 1), r=0.0065,
                    h=0.005, mat="steel"))
    J("eng_valve_cover_studs", st, RS)
    vy = VALVE_Y
    rk = [(vy - 0.008, 1.0510), (vy + 0.006, 1.0510), (0.012, 1.0375), (SHAFT_Y, 1.0335),
          (0.042, 1.0365), (0.058, 1.047), (0.074, 1.049), (0.074, 1.058), (0.058, 1.060),
          (0.040, 1.0655), (SHAFT_Y, 1.0675), (0.010, 1.0655), (vy + 0.006, 1.061),
          (vy - 0.008, 1.059)]
    a = lib.prism("r", rk, "YZ", -0.006, 0.006, holes=[lib.circle2d(SHAFT_Y, SHAFT_Z, 0.0096, 18)],
                  mat="eng_forged", bevel=0.0015)
    s = lib.cyl("r", (0, PUSH_Y, 1.040), (0, PUSH_Y, 1.072), 0.0033, mat="steel", seg=10)
    nt = hexes("r", [(0, PUSH_Y, 1.060)], (0, 0, 1), r=0.0062, h=0.005, mat="steel")
    mk = J("m", [a, s, nt], None)
    for i, x in enumerate(VX):
        dup(mk, f"eng_rocker_{i + 1}", Matrix.Translation((x, 0, 0)), RS)
    kill(mk)
    for i in range(5):      # spacer springs between the rockers of neighbouring cylinders
        xa, xb = VX[2 * i + 1] + 0.0065, VX[2 * i + 2] - 0.0065
        lib.spring(f"eng_rocker_spacer_spring_{i + 1}", (xa, SHAFT_Y, SHAFT_Z), 0.0125, 0.0012,
                   xb - xa, turns=6, seg=6, per_turn=16, axis=(1, 0, 0), mat="steel", asm=RS)
    return H


def vc_station(x, t=0.0):
    """Half width and height of the cover's dome at x, t inside its skin."""
    xa, xb = VC_X0 + t, VC_X1 - t
    r = 0.030 - t
    u = max(0.0, max(xa + r - x, x - (xb - r)) / r)
    u = min(u, 0.9995)
    a = (VC_Y1 - VC_Y0) / 2 - t - 0.024 * (1 - (1 - u ** 2.6) ** (1 / 2.6))
    h = (Z_VC - VC_ZJ - t) * (1 - u ** 3.0) ** (1 / 3.0)
    dip = 0.0
    for g in VC_GROOVES:
        d = abs(x - g)
        if d < 0.017:
            dip = max(dip, 0.5 + 0.5 * math.cos(math.pi * max(d - 0.003, 0.0) / 0.014))
    return a - 0.0040 * dip, h - 0.0055 * dip


def vc_loft(name, t, z0, **kw):
    yc = (VC_Y0 + VC_Y1) / 2
    xa, xb = VC_X0 + t, VC_X1 - t
    r = 0.030 - t
    A = (1.5, 8, 16, 26, 38, 52, 68, 84)
    xs = [xa + r * (1 - math.cos(math.radians(a))) for a in A]
    xs += [xa + r + (xb - xa - 2 * r) * k / 132 for k in range(1, 132)]
    xs += [xb - r * (1 - math.cos(math.radians(a))) for a in reversed(A)]
    secs, p = [], 3.0
    for x in xs:
        a, h = vc_station(x, t)
        ring = [(x, yc - a, z0)]
        for k in range(41):
            v = math.pi * (1 - k / 40)
            c, s = math.cos(v), math.sin(v)
            ring.append((x, yc + a * math.copysign(abs(c) ** (2 / p), c),
                         max(z0, VC_ZJ) + 0.0002 + h * abs(s) ** (2 / p)))
        ring.append((x, yc + a, z0))
        secs.append(ring)
    return lib.loft(name, secs, **kw)


def _bvh(ob):
    from mathutils.bvhtree import BVHTree
    return BVHTree.FromPolygons([v.co.copy() for v in ob.data.vertices],
                                [tuple(p.vertices) for p in ob.data.polygons])


def rhose(name, pts, r, asm, fillet=0.02, clip=(1, 1), off=0.007):
    """Rubber hose drawn over a stub at each end, with a wire-and-screw clip there."""
    P = lib.fillet3d([tuple(p) for p in pts], fillet, 7)
    o = [lib.tube("rh", P, r, seg=18, mat="rubber_hose")]
    P = [Vector(p) for p in P]
    for on, a, b in ((clip[0], P[0], P[1]), (clip[1], P[-1], P[-2])):
        if on:
            d = (b - a).normalized()
            c = a + d * off
            o.append(lib.ring("rh", c - d * 0.0035, c + d * 0.0035, r + 0.0012, r - 0.0012, seg=24, mat="zinc"))
            s = d.cross(Vector((0.3, 0.2, 1.0))).normalized()
            o.append(lib.cyl("rh", c + s * (r + 0.0002) - d.cross(s) * 0.006, c + s * (r + 0.0002) + d.cross(s) * 0.006,
                             0.0030, seg=8, mat="zinc"))
    return J(name, o, asm)


def _valve_cover(E):
    RC = Asm("eng_valve_cover", "Valve cover", G, parent=E, out=(0, 0, 1), info={
        "Finish": "bare metal",
        "Fixing": "4 cap nuts",
        "Carries": "oil filler cap, breather stub",
    })
    yc = (VC_Y0 + VC_Y1) / 2
    zj = VC_ZJ
    M = "eng_cover"

    def zt(x, y):
        a, h = vc_station(x)
        return zj + h * (1 - min(0.999, abs((y - yc) / a)) ** 3.0) ** (1 / 3.0)

    body = vc_loft("rc", 0.0, zj, mat=M, smooth=50)
    tree = _bvh(body)
    fy = yc + 0.026                                    # filler: near the front, right of centre
    cut = [vc_loft("c", 0.0028, zj - 0.01),
           lib.cyl("c", (X_FILL, fy, zj + 0.05), (X_FILL, fy, Z_VC + 0.03), 0.0165, seg=28),
           lib.cyl("c", VC_OUT - VC_OUT_D * 0.050, VC_OUT + VC_OUT_D * 0.01, 0.0065, seg=20)]
    for x in VC_STUDS:
        cut.append(lib.cyl("c", (x, SHAFT_Y, Z_VC - 0.02), (x, SHAFT_Y, Z_VC + 0.02), 0.0045,
                           seg=12))
    lib.boolean_cut(body, cut)
    flange = lib.prism("rc", lib.rect2d(VC_X0 - 0.005, VC_X1 + 0.005, VC_Y0 - 0.005, VC_Y1 + 0.004,
                                        0.028, 6), "XY", zj, zj + 0.0045,
                       holes=[lib.rect2d(VC_X0 + 0.003, VC_X1 - 0.003, VC_Y0 + 0.003, VC_Y1 - 0.003,
                                         0.023, 6)], mat=M, bevel=0.001)
    p = [body, flange]
    zf = zt(X_FILL, fy)
    p.append(lib.ring("rc", (X_FILL, fy, zf - 0.004), (X_FILL, fy, Z_VC + 0.006), 0.0225, 0.0165,
                      mat=M, seg=32))
    for x in VC_STUDS:
        p.append(lib.ring("rc", (x, SHAFT_Y, zt(x, SHAFT_Y) - 0.002), (x, SHAFT_Y, Z_VC + 0.0015),
                          0.0115, 0.0045, mat=M, seg=20))
    # breather stub cast on the rear right corner of the cover
    vo, vd = VC_OUT, VC_OUT_D
    p.append(lib.ring("rc", vo - vd * 0.030, vo - vd * 0.016, 0.0115, 0.0064, mat=M, seg=28))
    p.append(lib.lathe("rc", [(0.0064, 0.0), (0.0088, 0.0), (0.0088, 0.007), (0.0098, 0.009), (0.0098, 0.011), (0.0086, 0.0145), (0.0064, 0.0145)],
                       origin=vo - vd * 0.0145, axis=vd, seg=28, closed=True, mat=M))
    xm = -0.018                                        # small round foundry mark in the first bay
    p.append(lib.ring("rc", (xm, yc, zt(xm, yc) - 0.001), (xm, yc, zt(xm, yc) + 0.0012), 0.0105, 0.0088,
                      mat=M, seg=28))
    J("eng_valve_cover_casting", p, RC)
    acorn = [lib.lathe("n", [(0.0, 0.0), (0.0088, 0.0), (0.0088, 0.007), (0.0070, 0.0110),
                             (0.0036, 0.0145), (0.0, 0.0155)], origin=(x, SHAFT_Y, Z_VC + 0.0045),
                       axis=(0, 0, 1), seg=6, mat="eng_passivated", smooth=None) for x in VC_STUDS]
    acorn += [lib.cyl("n", (x, SHAFT_Y, Z_VC + 0.0015), (x, SHAFT_Y, Z_VC + 0.0045), 0.0115,
                      mat="zinc", seg=20) for x in VC_STUDS]
    J("eng_valve_cover_nuts", acorn, RC)
    lib.prism("eng_valve_cover_gasket", lib.rect2d(VC_X0 - 0.004, VC_X1 + 0.004, VC_Y0 - 0.004,
                                                   VC_Y1 + 0.003, 0.027, 6), "XY", Z_HEAD1, zj,
              holes=[lib.rect2d(VC_X0 + 0.004, VC_X1 - 0.005, VC_Y0 + 0.005, VC_Y1 - 0.005, 0.02, 6)],
              mat="eng_gasket", asm=RC, bevel=0)

    # blue "2F" sticker on the rounded front face: laid on the surface point by point
    y0, y1, z0, z1 = yc - 0.030, yc + 0.024, zj + 0.036, zj + 0.069

    def front(y, z, off):
        hit = tree.ray_cast(Vector((VC_X0 - 0.05, y, z)), Vector((1, 0, 0)))
        n = -hit[1] if hit[1].x > 0 else hit[1]
        return hit[0] + n * off

    def patch(name, a0, a1, b0, b1, off, mat):
        bm = bmesh.new()
        N, K = 18, 16
        g = [[bm.verts.new(front(a0 + (a1 - a0) * i / N, b0 + (b1 - b0) * k / K, off))
              for i in range(N + 1)] for k in range(K + 1)]
        for k in range(K):
            for i in range(N):
                bm.faces.new((g[k][i], g[k + 1][i], g[k + 1][i + 1], g[k][i + 1]))
        return lib.obj_from_bm(name, bm, mat=mat, asm=RC, smooth=60)

    patch("eng_valve_cover_sticker_border", y0, y1, z0, z1, 0.0005, "eng_decal_white")
    b = 0.0018
    patch("eng_valve_cover_sticker_blue", y0 + b, y1 - b, z0 + b, z1 - b, 0.0009, "eng_decal_blue")
    try:
        bm = text_bm("2F", 0.034, 0.0)
        bmesh.ops.triangulate(bm, faces=bm.faces[:])
        bmesh.ops.subdivide_edges(bm, edges=bm.edges[:], cuts=2)
        us = [v.co.x for v in bm.verts]
        vs = [v.co.y for v in bm.verts]
        um, vm = (min(us) + max(us)) / 2, (min(vs) + max(vs)) / 2
        ku, kv = 0.040 / (max(us) - min(us)), 0.023 / (max(vs) - min(vs))
        for v in bm.verts:                             # seen from the front, right is +Y... left is +Y
            v.co = front((y0 + y1) / 2 - (v.co.x - um) * ku, (z0 + z1) / 2 + (v.co.y - vm) * kv, 0.0014)
        lib.obj_from_bm("eng_valve_cover_sticker_2F", bm, mat="eng_decal_white", asm=RC, smooth=30)
    except Exception as e:
        print("[engine] WARNING no text:", e)

    OC = Asm("eng_oil_cap", "Oil filler cap", G, parent=RC, out=(0, 0, 1))
    grip = [(X_FILL + (0.0250 + 0.0020 * math.cos(8 * a)) * math.cos(a),
             fy + (0.0250 + 0.0020 * math.cos(8 * a)) * math.sin(a))
            for a in [2 * math.pi * k / 96 for k in range(96)]]
    c1 = lib.prism("oc", grip, "XY", Z_VC + 0.0064, Z_VC + 0.020, mat="eng_sheet", bevel=0.003)
    c2 = lib.cyl("oc", (X_FILL, fy, Z_VC - 0.004), (X_FILL, fy, Z_VC + 0.006), 0.016,
                 mat="eng_sheet", seg=24)
    J("eng_oil_cap_body", [c1, c2], OC)

    # PCV: valve in the plain rear panel of the side cover, hose up over the rear of the valve cover (held
    # by a clip under the last cap nut) and down to the inlet manifold
    PC = Asm("eng_pcv", "PCV valve and hose", G, parent=RC, out=(0, 0.3, 1), info={
        "Stands For": "positive crankcase ventilation",
        "Connects": "pushrod side cover to the inlet manifold"})
    yv = 0.118 + 0.0125 + 0.004
    lib.lathe("eng_pcv_grommet", [(0.0062, -0.004), (0.0088, -0.004), (0.0088, 0.0003), (0.0135, 0.0003),
                                  (0.0135, 0.005), (0.0062, 0.005)], origin=(PCV_X, yv, PCV_Z), axis=(0, 1, 0),
              seg=24, closed=True, mat="rubber", asm=PC)
    v = [lib.lathe("v", [(0.0, -0.006), (0.0060, -0.006), (0.0060, 0.007), (0.0090, 0.007), (0.0090, 0.018),
                         (0.0065, 0.021), (0.0065, 0.024), (0.0, 0.024)], origin=(PCV_X, yv, PCV_Z), axis=(0, 1, 0), seg=24, mat="eng_passivated"),
         hexes("v", [(PCV_X, yv + 0.009, PCV_Z)], (0, 1, 0), r=0.0105, h=0.007, mat="eng_passivated"),
         lib.tube("v", [(PCV_X, yv + 0.022, PCV_Z), (PCV_X, yv + 0.034, PCV_Z), (PCV_X, yv + 0.034, PCV_Z + 0.022)], 0.0056,
                  seg=14, fillet=0.008, mat="eng_passivated")]
    J("eng_pcv_valve", v, PC)
    q = PCV_PORT
    xc_, zc_ = 0.4180, 1.1080                            # where it crosses the cover
    rhose("eng_pcv_hose", [(PCV_X, yv + 0.034, PCV_Z + 0.008), (PCV_X, yv + 0.034, 0.945), (0.404, 0.150, 1.020), (xc_, 0.108, 1.085), (xc_, 0.050, zc_),
                           (xc_, -0.040, zc_), (0.412, -0.110, 1.062), (0.392, -0.178, 1.045), (0.346, -0.212, 1.036), (0.344, -0.300, 0.990),
                           (0.262, -0.334, 0.948), (q.x, -0.326, q.z), (q.x, q.y + 0.010, q.z)], 0.0092, PC, fillet=0.030)
    xn = VC_STUDS[-1]
    J("eng_pcv_hose_clip", [
        lib.ring("pk", (xc_ - 0.004, 0.018, zc_), (xc_ - 0.004, 0.030, zc_), 0.0106, 0.0090, seg=28, mat="zinc"),
        lib.prism("pk", lib.rect2d(xn - 0.011, xc_ - 0.0125, 0.018, 0.030, 0.003), "XY", Z_VC + 0.0046, Z_VC + 0.0062, mat="zinc", bevel=0.0004,
                  holes=[lib.circle2d(xn, SHAFT_Y, 0.0030, 12)])], PC)

    # lifting hooks on the head: front right, rear left
    for tag, hx, sy, ys in (("front", -0.160, 1, HEAD_YR + 0.0005), ("rear", 0.464, -1, HEAD_YL - 0.0005)):
        LH = Asm(f"eng_lifting_hook_{tag}", f"Lifting hook, {tag}", G, parent=E, out=(0, sy, 0.3),
                 info={"Purpose": "hoisting the engine out"} if tag == "front" else None)
        t = 0.006
        zc = 1.088 if tag == "front" else 1.048
        o_ = 1 if tag == "front" else -1        # front hook curls outward, rear one inward
        cy = ys + sy * t + o_ * sy * 0.016 if o_ < 0 else ys + sy * 0.016
        outer = [(cy - o_ * sy * 0.016 * math.cos(q_), zc + 0.016 * math.sin(q_)) for q_ in
                 [math.radians(v_) for v_ in range(0, 161, 16)]]
        inner = [(cy - o_ * sy * 0.010 * math.cos(q_), zc + 0.010 * math.sin(q_)) for q_ in
                 [math.radians(v_) for v_ in range(160, -1, -16)]]
        foot = [(ys + sy * t, 0.946), (ys, 0.946)]
        pr = foot[:1] + outer + inner + foot[1:] if o_ < 0 else foot[1:] + outer + inner + foot[:1]
        hk = lib.prism("h", pr, "YZ", hx - 0.0095, hx + 0.0095, mat="eng_cast_raw", bevel=0.0015)
        ft = lib.prism("h", hull([(hx - 0.012, 0.955, 0.012), (hx + 0.012, 0.955, 0.012),
                                  (hx, zc - 0.015, 0.009)]), "XZ", *sorted((ys, ys + sy * (t + 0.0012))),
                       mat="eng_cast_raw", bevel=0.0012)
        J(f"eng_lifting_hook_{tag}_casting", [hk, ft], LH)
        hexes(f"eng_lifting_hook_{tag}_bolts", [(hx, ys + sy * (t + 0.0012), 0.955), (hx, ys + sy * (t + 0.0012), 0.986)],
              (0, sy, 0), r=0.0060, h=0.0050, asm=LH)
    return RC


def plug_tip(i):
    return Vector((CYL[i], HEAD_YR, 0.983)) + PLUG_A * 0.064


def _plugs_side_cover(E):
    SPK = Asm("eng_spark_plugs", "Spark plugs", G, parent=E, out=(0, 0.82, 0.57), info={
        "Quantity": "6",
        "Gap": "0.8 mm",
    })
    o = PLUG_A * 0.004
    for i, c in enumerate(CYL):
        seat = Vector((c, HEAD_YR, 0.983)) + o
        q = [lib.lathe("sp", [(0.0, -0.024), (0.0045, -0.024), (0.0068, -0.021), (0.0068, 0.0),
                              (0.0098, 0.0), (0.0098, 0.0025), (0.0085, 0.0035), (0.0085, 0.016),
                              (0.0072, 0.018), (0.0, 0.018)], origin=seat, axis=PLUG_A, seg=16,
                       mat="zinc"),
             lib.lathe("sp", [(0.0, 0.018), (0.0062, 0.018), (0.0058, 0.040), (0.0045, 0.048),
                              (0.0, 0.048)], origin=seat, axis=PLUG_A, seg=16, mat="eng_ceramic"),
             lib.lathe("sp", [(0.0, 0.048), (0.003, 0.048), (0.003, 0.056), (0.0036, 0.057),
                              (0.0036, 0.060), (0.0, 0.060)], origin=seat, axis=PLUG_A, seg=12,
                       mat="steel"),
             hexes("sp", [seat + PLUG_A * 0.005], PLUG_A, r=0.0105, h=0.008, mat="zinc")]
        J(f"eng_spark_plug_{i + 1}", q, SPK)

    SC = Asm("eng_side_cover", "Pushrod side cover", G, parent=E, out=(0, 1, 0), info={
        "Form": "one long pressing with X-shaped ribs",
        "Covers": "tappets and pushrods",
    })
    x0, x1, z0, z1 = -0.176, 0.443, 0.793, 0.937
    y0 = 0.118
    lib.prism("eng_side_cover_gasket", lib.rect2d(x0, x1, z0, z1, 0.012), "XZ", y0, y0 + 0.0012,
              holes=[lib.rect2d(x0 + 0.012, x1 - 0.012, z0 + 0.012, z1 - 0.012, 0.006)],
              mat="eng_gasket", asm=SC, bevel=0)
    p = [lib.prism("sc", lib.rect2d(x0, x1, z0, z1, 0.012), "XZ", y0 + 0.0012, y0 + 0.0035,
                   mat="eng_sheet", bevel=0.0008),
         lib.prism("sc", lib.rect2d(x0 + 0.014, x1 - 0.014, z0 + 0.014, z1 - 0.014, 0.014), "XZ",
                   y0 + 0.003, y0 + 0.0125, mat="eng_sheet", bevel=0.005, bevel_seg=3)]
    # four X panels, the rear one is plain
    p += _x_panels(x0 + 0.014, x0 + 0.014 + 0.8 * (x1 - x0 - 0.028), z0 + 0.014, z1 - 0.014, y0 + 0.0125, 4, "eng_sheet")
    xv, yv = PCV_X, y0 + 0.0125                        # bung with the PCV valve in the plain panel
    p.append(lib.ring("sc", (xv, yv - 0.001, PCV_Z), (xv, yv + 0.004, PCV_Z), 0.0150, 0.0090, mat="eng_sheet", seg=28))
    J("eng_side_cover_pressing", p, SC)
    pts = []
    for k in range(6):
        x = x0 + 0.008 + (x1 - x0 - 0.016) * k / 5
        pts += [(x, y0 + 0.0035, z0 + 0.007), (x, y0 + 0.0035, z1 - 0.007)]
    hexes("eng_side_cover_bolts", pts, (0, 1, 0), r=0.0048, h=0.004, asm=SC)


# ---------------------------------------------------------------------------
# water pump, fan and belt, thermostat
# ---------------------------------------------------------------------------
def _x_panels(x0, x1, z0, z1, y, n, mat):
    """Pressed X-shaped stiffeners of the pushrod cover: n panels side by side."""
    out = []
    w = (x1 - x0) / n
    for k in range(n):
        a, b = x0 + w * k + 0.008, x0 + w * (k + 1) - 0.008
        c, d = z0 + 0.005, z1 - 0.005
        for (p, q) in (((a, c), (b, d)), ((a, d), (b, c))):
            P, Q = Vector(p), Vector(q)
            u = (Q - P).normalized()
            m = Vector((-u.y, u.x)) * 0.0052
            out.append(lib.prism("sc", [tuple(P + m), tuple(P - m), tuple(Q - m), tuple(Q + m)], "XZ",
                                 y - 0.001, y + 0.0045, mat=mat, bevel=0.0026, bevel_seg=3))
    return out


def _cooling(E):
    WP = Asm("eng_water_pump", "Water pump", G, parent=E, out=(-1, 0, 0), info={
        "Type": "centrifugal",
        "Drive": "V-belt, shares its shaft with the fan",
    })
    b = [nxlathe("w", [(0.031, 0.0), (0.047, 0.0), (0.047, 0.010), (0.035, 0.010), (0.035, 0.020),
                       (0.022, 0.040), (0.022, 0.077), (0.009, 0.077), (0.009, 0.018),
                       (0.031, 0.016)], XF, WP_Y, WP_Z, seg=40, closed=True, mat="alu_cast")]
    b.append(lib.tube("w", [(-0.212, 0.014, WP_Z + 0.006), (-0.226, 0.060, WP_IN.z), WP_IN - WP_IN_D * 0.014],
                      0.0168, seg=20, fillet=0.02, mat="alu_cast"))
    b += stub("w", WP_IN - WP_IN_D * 0.026, WP_IN, 0.017, "alu_cast")
    b.append(lib.cyl("w", (HEAT_RET.x, 0.020, WP_Z + 0.026), (HEAT_RET.x, 0.048, HEAT_RET.z), 0.0115, seg=20,
                     mat="alu_cast"))
    b += stub("w", (HEAT_RET.x, 0.040, HEAT_RET.z), HEAT_RET, 0.0085, "alu_cast")
    b += stub("w", BYP_IN - Vector((0, 0.018, 0.030)), BYP_IN, 0.0085, "alu_cast")      # bypass port
    J("eng_water_pump_body", b, WP)
    lib.prism("eng_water_pump_gasket", lib.circle2d(WP_Y, WP_Z, 0.047, 40), "YZ", XF - 0.0008, XF,
              holes=[lib.circle2d(WP_Y, WP_Z, 0.031, 32)], mat="eng_gasket", asm=WP, bevel=0)
    hexes("eng_water_pump_bolts", [(XF - 0.010, WP_Y + WP_BC * math.cos(a), WP_Z + WP_BC * math.sin(a))
                                   for a in [math.radians(v) for v in (225, 315)]],
          (-1, 0, 0), r=0.005, h=0.005, asm=WP)
    sh = [xcyl("i", -0.342, XF - 0.004, WP_Y, WP_Z, 0.0085, mat="steel", seg=16),
          nxlathe("i", [(0.0085, 0.0), (0.014, 0.0), (0.014, 0.018), (0.026, 0.018), (0.026, 0.024),
                        (0.0085, 0.024)], -0.268, WP_Y, WP_Z, seg=28, closed=True, mat="steel")]
    J("eng_water_pump_shaft", sh, WP)
    imp = [xlathe("i", [(0.0086, 0.0), (0.029, 0.0), (0.029, 0.003), (0.012, 0.005),
                        (0.012, 0.011), (0.0086, 0.011)], XF - 0.0145, WP_Y, WP_Z, seg=28,
                  closed=True, mat="brass")]
    for k in range(6):
        o = lib.box("i", XF - 0.0145, XF - 0.004, WP_Y + 0.012, WP_Y + 0.028, WP_Z - 0.0012,
                    WP_Z + 0.0012, mat="brass", bevel=0)
        tf(o, Matrix.Translation((0, WP_Y, WP_Z)) @ Matrix.Rotation(2 * math.pi * k / 6, 4, "X")
           @ Matrix.Translation((0, -WP_Y, -WP_Z)))
        imp.append(o)
    J("eng_water_pump_impeller", imp, WP)

    # fan, fluid coupling, pulley and belt -----------------------------------------------
    FN = Asm("eng_fan", "Cooling fan, coupling and belt", G, parent=E, out=(-1, 0, 0), info={
        "Fan": "8 blades, on a fluid coupling",
        "Drive": "V-belt from the crankshaft",
    })
    xlathe("eng_fan_pulley", [(0.0087, 0.0), (0.064, 0.0), (0.068, 0.004), (0.068, 0.012),
                              (0.059, 0.019), (0.068, 0.026), (0.068, 0.034), (0.056, 0.034),
                              (0.056, 0.004), (0.0087, 0.004)], -0.296, WP_Y, WP_Z, seg=56,
           closed=True, mat="eng_sheet", asm=FN)
    xlathe("eng_fan_spacer", [(0.0087, 0.0), (0.042, 0.0), (0.042, 0.004), (0.026, 0.006), (0.026, 0.0385),
                              (0.0087, 0.0385)], -0.3345, WP_Y, WP_Z, seg=36, closed=True, mat="alu_cast", asm=FN)
    # fluid coupling: finned aluminium drum, bimetal coil at the front
    fc = [xlathe("k", [(0.0, 0.0), (0.066, 0.0), (0.0725, 0.004), (0.0725, 0.020), (0.064, 0.0255),
                       (0.0087, 0.0255), (0.0087, 0.016), (0.0, 0.016)], -0.361, WP_Y, WP_Z, seg=48, mat="alu_cast")]
    for k in range(28):
        o = lib.box("k", -0.370, -0.360, WP_Y + 0.026, WP_Y + 0.066, WP_Z - 0.0011, WP_Z + 0.0011,
                    mat="alu_cast", bevel=0)
        tf(o, Matrix.Translation((0, WP_Y, WP_Z)) @ Matrix.Rotation(2 * math.pi * k / 28, 4, "X")
           @ Matrix.Translation((0, -WP_Y, -WP_Z)))
        fc.append(o)
    fc.append(lib.ring("k", (-0.369, WP_Y, WP_Z), (-0.360, WP_Y, WP_Z), 0.020, 0.010, mat="steel", seg=28))
    J("eng_fan_coupling", fc, FN)
    cx = -0.346
    blades = [xlathe("f", [(0.0730, -0.008), (0.079, -0.008), (0.079, 0.008), (0.0730, 0.008)], cx, WP_Y,
                     WP_Z, seg=56, closed=True, mat="eng_fan_nylon")]
    nb = 8
    for k in range(nb):
        ang = 2 * math.pi * k / nb + 0.15
        er = Vector((0, math.cos(ang), math.sin(ang)))
        et = Vector((0, -math.sin(ang), math.cos(ang)))
        ex = Vector((1, 0, 0))
        secs = []
        for f, pitch, chord, sw in ((0, 24, 0.044, 0.0), (0.22, 27, 0.056, 0.002),
                                    (0.6, 25, 0.068, 0.006), (1.0, 20, 0.070, 0.010)):
            rr = 0.077 + (0.164 - 0.077) * f
            pa = math.radians(pitch)
            cd = et * math.cos(pa) + ex * math.sin(pa)
            nd = -et * math.sin(pa) + ex * math.cos(pa)
            c = Vector((cx, WP_Y, WP_Z)) + er * rr + et * sw
            t = 0.0030
            secs.append([c + cd * (chord / 2) + nd * t / 4, c + nd * t / 2, c - cd * (chord / 2) + nd * t / 4,
                         c - cd * (chord / 2) - nd * t / 4, c - nd * t / 2, c + cd * (chord / 2) - nd * t / 4])
        blades.append(lib.loft("f", secs, mat="eng_fan_nylon", smooth=50))
    J("eng_fan_blades", blades, FN)
    lib.bolt_circle("eng_fan_bolts", (-0.3305, WP_Y, WP_Z), (1, 0, 0), 0.034, 4, 0.0048, 0.005,
                    mat="zinc", asm=FN, phase=0.4)
    vbelt("eng_fan_belt", [(0, ZC, 0.0752, 1), (ALT_Y, ALT_Z, 0.0336, 1), (WP_Y, WP_Z, 0.0638, 1)],
          X_BELT0, X_BELT1, asm=FN)

    # thermostat ------------------------------------------------------------------------
    TH = Asm("eng_thermostat", "Thermostat housing", G, parent=E, out=(-1, 0, 0.3), info={
        "Location": "front of the cylinder head",
        "Outlet": "to the left, top hose to the radiator",
    })
    ty, tz = TH_Y, TH_Z
    h = [lib.prism("t", hull([(ty, tz, 0.034), (ty - 0.036, tz - 0.022, 0.009),
                              (ty + 0.036, tz + 0.022, 0.009)], n=36), "YZ", XF - 0.009,
                   XF - 0.0008, mat="alu_cast", bevel=0.0015),
         nxlathe("t", [(0.0, 0.0), (0.033, 0.0), (0.033, 0.014), (0.030, 0.030), (0.026, 0.046),
                       (0.018, 0.058), (0.008, 0.063), (0.0, 0.064)], XF - 0.007, ty, tz, seg=36,
                 mat="alu_cast"),
         lib.tube("t", [(TH_OUT.x, ty - 0.004, tz), (TH_OUT.x, ty - 0.030, tz), (TH_OUT.x, TH_OUT.y + 0.024, tz)],
                  [0.027, 0.0245, 0.0205], seg=28, mat="alu_cast")]
    h += stub("t", (TH_OUT.x, TH_OUT.y + 0.030, tz), TH_OUT, 0.019, "alu_cast")
    h += stub("t", BYP_OUT - Vector((0, 0.034, -0.004)), BYP_OUT, 0.0085, "alu_cast")       # bypass outlet
    J("eng_thermostat_housing", h, TH)
    lib.prism("eng_thermostat_gasket", hull([(ty, tz, 0.034), (ty - 0.036, tz - 0.022, 0.009),
                                             (ty + 0.036, tz + 0.022, 0.009)], n=36), "YZ",
              XF - 0.0008, XF, holes=[lib.circle2d(ty, tz, 0.0245, 28)], mat="eng_gasket", asm=TH,
              bevel=0)
    hexes("eng_thermostat_bolts", [(XF - 0.009, ty - 0.036, tz - 0.022),
                                   (XF - 0.009, ty + 0.036, tz + 0.022)], (-1, 0, 0), r=0.0055,
          h=0.005, asm=TH)
    xlathe("eng_thermostat_valve", [(0.0, 0.0), (0.012, 0.0), (0.016, 0.002), (0.0238, 0.003),
                                    (0.0238, 0.005), (0.014, 0.006), (0.009, 0.009),
                                    (0.009, 0.012), (0.0, 0.012)], XF - 0.001, ty, tz, seg=28,
           mat="brass", asm=TH)
    BY = Asm("eng_bypass_hose", "Water bypass hose", G, parent=TH, out=(0, 1, 0), info={
        "Connects": "thermostat housing to the water pump"})
    rhose("eng_bypass_hose_rubber", [BYP_OUT - Vector((0, 0.013, 0)), BYP_OUT + Vector((0, 0.018, -0.002)),
                                     (BYP_IN.x, BYP_OUT.y + 0.016, 0.930), BYP_IN + Vector((0, 0.011, 0.020)),
                                     BYP_IN - Vector((0, 0.006, 0.010))], 0.0116, BY, fillet=0.020)


# ---------------------------------------------------------------------------
# manifolds and carburettor
# ---------------------------------------------------------------------------
def _coil(name, p0, p1, r, wire, turns, mat):
    """Coil spring between two points."""
    p0, p1 = Vector(p0), Vector(p1)
    return lib.spring(name, p0, r, wire, (p1 - p0).length, turns=turns, seg=6, per_turn=16, axis=(p1 - p0), mat=mat)


def _manifolds(E):
    cx, cy, cz = CARB_TOP
    IM = Asm("eng_inlet_manifold", "Inlet manifold", G, parent=E, out=(0, -1, 0.3), info={
        "Form": "one casting above the exhaust manifold",
        "Ports": "3, each feeding a pair of cylinders",
        "Carries": "the carburettor",
    })
    lz, zpad = 0.930, Z_PAD
    yf = HEAD_YL - 0.0012                  # gasket between
    MI = "alu_cast"
    barrels = [(cx - 0.019, cy), (cx + 0.019, cy)]
    pl = lib.prism("im", lib.rect2d(cx - 0.052, cx + 0.052, cy - 0.032, cy + 0.032, 0.016), "XY",
                   0.9035, zpad - 0.004, mat=MI, bevel=0.005, bevel_seg=3)
    pad = lib.prism("im", lib.rect2d(cx - 0.053, cx + 0.053, cy - 0.038, cy + 0.038, 0.012),
                    "XY", zpad - 0.010, zpad, mat=MI, bevel=0.0015)
    for o in (pl, pad):
        lib.boolean_cut(o, [lib.cyl("c", (bx, by, lz - 0.006), (bx, by, zpad + 0.02), 0.0165, seg=24)
                            for (bx, by) in barrels])
    p = [pl, pad]
    runs = [(0, [(cx - 0.036, cy + 0.004, lz), (0.000, -0.201, lz + 0.010), (IN_X[0], -0.184, lz + 0.026),
                 (IN_X[0], -0.142, ZP - 0.002), (IN_X[0], yf - 0.002, ZP)]),
            (1, [(IN_X[1], cy + 0.014, lz + 0.004), (IN_X[1], -0.156, lz + 0.010), (IN_X[1], -0.140, ZP - 0.008),
                 (IN_X[1], yf - 0.002, ZP)]),
            (2, [(cx + 0.036, cy + 0.004, lz), (0.265, -0.201, lz + 0.010), (IN_X[2], -0.184, lz + 0.026),
                 (IN_X[2], -0.142, ZP - 0.002), (IN_X[2], yf - 0.002, ZP)])]
    for k, path in runs:
        p.append(lib.tube("im", path, 0.0195, seg=20, fillet=0.045, fillet_n=8, mat=MI))
        x = IN_X[k]
        p.append(lib.prism("im", lib.rect2d(x - 0.027, x + 0.027, ZP - 0.027, ZP + 0.027, 0.010),
                           "XZ", yf - 0.010, yf, mat=MI, bevel=0.0015))
    p += stub("im", PCV_PORT + Vector((0, 0.024, 0)), PCV_PORT, 0.0055, MI)          # nipples outboard
    p += stub("im", VAC_PORT + Vector((0, 0.024, 0)), VAC_PORT, 0.0050, "brass")
    # vacuum tap with a gas filter on the front runner, foundry mark beside it
    g = GF_PORT
    p.append(lib.cyl("im", (g.x, g.y, 0.945), (g.x, g.y, 0.967), 0.0115, seg=24, mat=MI))
    p.append(lib.cyl("im", (-0.018, -0.2005, 0.952), (-0.018, -0.2005, 0.9625), 0.0145, seg=32, mat=MI))
    p.append(lib.ring("im", (-0.018, -0.2005, 0.962), (-0.018, -0.2005, 0.9636), 0.0130, 0.0112, seg=32, mat=MI))
    J("eng_inlet_manifold_casting", p, IM)
    J("eng_vacuum_gas_filter", [
        hexes("gf", [(g.x, g.y, 0.967)], (0, 0, 1), r=0.0085, h=0.007, mat="brass"),
        zlathe("gf", [(0.0, 0.0), (0.0110, 0.0), (0.0120, 0.002), (0.0120, 0.014), (0.0105, 0.0165), (0.0, 0.0165)], g.x, g.y, 0.974,
               seg=24, mat="plastic_black"),
        lib.cyl("gf", (g.x, g.y, 0.990), g, 0.0028, seg=10, mat="plastic_black")], IM)
    # one gasket and one row of nuts hold both manifolds to the head
    ports = [(x, 0.0185) for x in IN_X] + [(x, r - 0.003) for x, r in zip(EX_X, EX_R)]
    lib.prism("eng_manifold_gasket", lib.rect2d(EX_X[0] - 0.026, EX_X[3] + 0.026, ZP - 0.028,
                                                ZP + 0.0275, 0.008), "XZ", yf, HEAD_YL,
              holes=[lib.circle2d(x, ZP, r, 20) for (x, r) in ports], mat="eng_gasket", asm=IM,
              bevel=0)
    seq = sorted(IN_X + EX_X)
    nx = [(a + b) / 2 for a, b in zip(seq[:-1], seq[1:])]
    hexes("eng_manifold_nuts", [(x, yf - 0.010, ZP) for x in nx], (0, -1, 0), r=0.0068, h=0.007,
          washer=0.0135, mat="eng_passivated", asm=IM)

    EM = Asm("eng_exhaust_manifold", "Exhaust manifold", G, parent=E, out=(0, -1, -0.2), info={
        "Material": "cast iron, three pieces",
        "Ports": "4",
        "Heat Riser": "warms the inlet manifold under the carburettor",
    })
    MAT = "eng_exh_iron"
    ey, ez, er = -0.152, 0.785, 0.024
    ox, oy, oz = EXH_OUT
    c, p = [], []                                       # c: melted into one casting (three pieces in the car, 17104), p: machined faces and the slip joints
    c.append(lib.tube("em", [(EX_X[0], ey, ez), (EX_X[3], ey, ez)], er, seg=24, mat=MAT))
    for x, r in zip(EX_X, EX_R):
        c.append(lib.tube("em", [(x, yf - 0.002, ZP), (x, -0.134, ZP - 0.004), (x, ey, ZP - 0.036),
                                 (x, ey, ez)], r, seg=18, fillet=0.030, fillet_n=7, mat=MAT))
        c.append(lib.prism("em", lib.rect2d(x - r - 0.004, x + r + 0.004, ZP - 0.026, ZP + 0.026, 0.010), "XZ", yf - 0.013, yf - 0.002, mat=MAT, bevel=0.0))
        p.append(lib.prism("em", lib.rect2d(x - r - 0.005, x + r + 0.005, ZP - 0.027, ZP + 0.027,
                                            0.010), "XZ", yf - 0.010, yf, mat=MAT, bevel=0.0015))
    for x in (EX_X[0], EX_X[3]):
        c.append(lib.sphere("em", (x, ey, ez), er, seg=24, rings=12, mat=MAT))
    for x in (-0.062, 0.362):                       # slip joints between the three pieces
        p.append(lib.ring("em", (x - 0.013, ey, ez), (x + 0.013, ey, ez), 0.0295, er - 0.001, mat=MAT, seg=28))
    # heat riser box up to the underside of the inlet manifold
    c.append(lib.prism("em", lib.rect2d(cx - 0.046, cx + 0.046, cy - 0.028, ey + 0.012, 0.012), "XY", 0.776,
                       0.898, mat=MAT, bevel=0.004, bevel_seg=3))
    p.append(lib.prism("em", lib.rect2d(cx - 0.052, cx + 0.052, cy - 0.032, cy + 0.032, 0.012), "XY", 0.8915,
                       0.902, mat=MAT, bevel=0.0015))
    neck = lib.tube("em", [(ox, ey, ez), (ox, -0.196, 0.740), (ox, oy, 0.700), (ox, oy, oz + 0.001)],
                    0.025, seg=24, fillet=0.030, fillet_n=7, mat=MAT)
    c.append(neck)
    body = cast(c)
    lib.boolean_cut(body, [lib.cyl("c", (ox, oy, oz - 0.02), (ox, oy, oz + 0.065), 0.0195, seg=24)])
    p.append(body)
    lobes = [(ox + 0.041 * math.cos(a), oy + 0.041 * math.sin(a))
             for a in [math.radians(v) for v in (90, 210, 330)]]
    p.append(lib.prism("em", hull([(ox, oy, 0.036)] + [(lx, ly_, 0.011) for (lx, ly_) in lobes],
                                  n=32), "XY", oz, oz + 0.011,
                       holes=[lib.circle2d(ox, oy, 0.0195, 24)], mat=MAT, bevel=0.0015))
    J("eng_exhaust_manifold_casting", p, EM)
    lib.prism("eng_heat_riser_gasket", lib.rect2d(cx - 0.052, cx + 0.052, cy - 0.032, cy + 0.032, 0.014), "XY",
              0.902, 0.9035, mat="eng_gasket", asm=EM, bevel=0)
    st = [lib.cyl("s", (lx, ly_, oz - 0.016), (lx, ly_, oz + 0.014), 0.004, mat="steel_dark",
                  seg=10) for (lx, ly_) in lobes]
    J("eng_exhaust_manifold_studs", st, EM)
    # heat control valve: shaft, bimetal coil and counterweight at the front of the riser box
    xh, yh, zh = cx - 0.046, cy + 0.008, 0.800
    hc = [lib.cyl("hc", (xh - 0.030, yh, zh), (xh + 0.004, yh, zh), 0.0045, seg=12, mat="steel_dark"),
          lib.ring("hc", (xh - 0.010, yh, zh), (xh - 0.003, yh, zh), 0.017, 0.0046, seg=28, mat="steel"),
          lib.ring("hc", (xh - 0.0115, yh, zh), (xh - 0.010, yh, zh), 0.0135, 0.0090, seg=28, mat="steel_dark"),
          lib.prism("hc", hull([(yh, zh, 0.009), (yh - 0.030, zh - 0.018, 0.015)]), "YZ", xh - 0.027, xh - 0.017,
                    mat="cast_iron", bevel=0.0015)]
    J("eng_heat_control_valve", hc, EM)
    return IM, EM


def _stove(E):
    """Sheet-metal shroud on the front of the exhaust manifold: warm air for the air cleaner's hose."""
    ST = Asm("eng_hot_air_shroud", "Hot-air shroud", G, parent=E, out=(-0.2, -1, 0), info={"Feeds": "the warm-air hose of the air cleaner"})
    ey, ez, x0, x1 = -0.152, 0.785, -0.1230, -0.0430
    ro, ri = 0.0355, 0.0341
    a0, a1 = math.radians(72), math.radians(282)
    q = [(ey + r * math.cos(a0 + (a1 - a0) * k / 36), ez + r * math.sin(a0 + (a1 - a0) * k / 36)) for r, ks in ((ro, range(37)), (ri, range(36, -1, -1))) for k in ks]
    sh = lib.prism("sh", q, "YZ", x0, x1, mat="eng_sheet", bevel=0.0)
    c = Vector((STOVE.x, ey, ez))
    d = STOVE_D
    lib.boolean_cut(sh, [lib.cyl("cut", c + d * 0.025, c + d * 0.060, 0.0186, seg=36)])
    p = [sh, lib.ring("sh", c + d * 0.0300, STOVE, 0.0200, 0.0186, mat="eng_sheet", seg=40)]
    for x in (x0 + 0.0025, x1 - 0.0065):                    # its two end strips stand on the manifold
        for a in (a0 + 0.06, a1 - 0.06):
            b = Vector((0, math.cos(a), math.sin(a)))
            p.append(lib.cyl("sh", Vector((x + 0.002, ey, ez)) + b * 0.0236, Vector((x + 0.002, ey, ez)) + b * 0.0345, 0.0030, mat="zinc", seg=10))
    J("eng_hot_air_shroud_sheet", p, ST)


def _carb(E):
    cx, cy, cz = CARB_TOP
    CB = Asm("eng_carburettor", "Carburettor", G, parent=E, out=(0, -0.3, 1), info={
        "Type": "two-barrel, down-draught",
        "Sits On": "the inlet manifold",
        "Choke": "cable from the dashboard",
    })
    M, GD = "eng_carb_body", "eng_passivated"
    z0 = Z_PAD
    bar = [lib.circle2d(cx + s * 0.019, cy, 0.0165, 24) for s in (-1, 1)]
    lib.prism("eng_carb_insulator", lib.rect2d(cx - 0.052, cx + 0.052, cy - 0.037, cy + 0.037,
                                               0.010), "XY", z0, z0 + 0.012, holes=bar,
              mat="plastic_black", asm=CB, bevel=0)
    zs = cz - 0.030                                     # top of the main body
    ya, yb = cy - 0.048, cy + 0.0365                    # float bowl: wide, at the front
    b = [lib.prism("cb", lib.rect2d(cx - 0.049, cx + 0.049, cy - 0.035, cy + 0.035, 0.010), "XY",
                   z0 + 0.012, z0 + 0.034, holes=bar, mat=M, bevel=0.0015),
         lib.prism("cb", lib.rect2d(cx - 0.043, cx + 0.043, cy - 0.032, cy + 0.032, 0.012), "XY",
                   z0 + 0.0335, zs, holes=bar, mat=M, bevel=0.002),
         lib.box("cb", cx - 0.082, cx - 0.039, ya, yb, z0 + 0.040, zs, mat=M, bevel=0.005),
         lib.prism("cb", lib.rect2d(ya + 0.004, yb - 0.004, z0 + 0.043, zs - 0.004, 0.008), "YZ", cx - 0.0855,
                   cx - 0.081, mat=M, bevel=0.0012),
         lib.box("cb", cx - 0.0865, cx - 0.0850, ya + 0.030, ya + 0.052, z0 + 0.048, z0 + 0.054, mat=M, bevel=0.0006),
         # bosses of the two hexagon plugs on the front wall
         xcyl("cb", cx - 0.0875, cx - 0.080, ya + 0.016, z0 + 0.052, 0.0105, seg=24, mat=M),
         xcyl("cb", cx - 0.0875, cx - 0.080, yb - 0.016, z0 + 0.052, 0.0105, seg=24, mat=M),
         # accelerator pump tower, power-valve boss, passages
         lib.cyl("cb", (cx - 0.020, cy - 0.042, z0 + 0.046), (cx - 0.020, cy - 0.042, zs + 0.004), 0.010, mat=M, seg=18),
         lib.cyl("cb", (cx + 0.008, cy - 0.028, z0 + 0.052), (cx + 0.008, cy - 0.039, z0 + 0.052), 0.010, mat=M, seg=20),
         lib.cyl("cb", (cx - 0.036, cy + 0.031, z0 + 0.042), (cx + 0.036, cy + 0.031, z0 + 0.042), 0.0055, mat=M, seg=14),
         lib.cyl("cb", (cx - 0.030, cy + 0.031, zs - 0.012), (cx + 0.034, cy + 0.031, zs - 0.012), 0.0050, mat=M, seg=14),
         lib.cyl("cb", (cx + 0.044, cy + 0.010, z0 + 0.036), (cx + 0.044, cy + 0.010, zs - 0.004), 0.0065, mat=M, seg=14),
         lib.box("cb", cx + 0.040, cx + 0.052, cy - 0.052, cy - 0.020, z0 + 0.050, z0 + 0.078, mat=M, bevel=0.003)]
    J("eng_carb_body", b, CB)
    hexes("eng_carb_bowl_plugs", [(cx - 0.0875, y, z0 + 0.052) for y in (ya + 0.016, yb - 0.016)], (-1, 0, 0), r=0.0098, h=0.008,
          mat=GD, asm=CB)
    # air horn: cover with one oblong throat and the round neck the air cleaner sits on
    throat = hull([(cx - 0.019, cy, 0.0185), (cx + 0.019, cy, 0.0185)], n=28)
    t = [lib.prism("ah", lib.rect2d(cx - 0.086, cx + 0.046, ya - 0.003, cy + 0.037, 0.008), "XY",
                   zs, zs + 0.007, holes=[throat], mat=M, bevel=0.0015),
         lib.prism("ah", lib.rect2d(cx - 0.074, cx + 0.044, ya + 0.004, cy + 0.033, 0.012), "XY",
                   zs + 0.006, zs + 0.0125, holes=[throat], mat=M, bevel=0.002),
         lib.prism("ah", lib.circle2d(cx, cy, 0.0415, 48), "XY", zs + 0.008, cz,
                   holes=[lib.circle2d(cx, cy, 0.0375, 48)], mat=M, bevel=0.001),
         lib.lathe("ah", [(0.0380, 0.0), (0.0455, 0.0), (0.0455, 0.004), (0.0380, 0.004)], origin=(cx, cy, cz - 0.008),
                   axis=(0, 0, 1), seg=48, closed=True, mat=M),
         # inlet boss with the two banjo unions
         lib.box("ah", cx - 0.085, cx - 0.034, cy + 0.012, cy + 0.037, zs - 0.022, zs + 0.020, mat=M, bevel=0.003),
         # bridge for the air cleaner's stud
         lib.box("ah", cx - 0.004, cx + 0.004, cy - 0.039, cy + 0.039, cz - 0.010, cz - 0.003, mat=M, bevel=0.0015)]
    for x, y in ((cx - 0.078, ya + 0.004), (cx - 0.040, ya + 0.002), (cx + 0.038, cy - 0.032), (cx + 0.038, cy + 0.030)):
        t.append(lib.cyl("ah", (x, y, zs - 0.016), (x, y, zs + 0.006), 0.0058, mat=M, seg=16))       # screw bosses
    J("eng_carb_air_horn", t, CB)
    hexes("eng_carb_air_horn_screws", [(cx - 0.078, ya + 0.004, zs + 0.007), (cx - 0.040, ya + 0.002, zs + 0.007),
                                       (cx + 0.038, cy + 0.030, zs + 0.0125), (cx + 0.038, cy - 0.032, zs + 0.0125)],
          (0, 0, 1), r=0.0042, h=0.0038, mat="zinc", asm=CB)
    zk = cz - 0.026
    ck = lib.cyl("ck", (cx, cy, zk - 0.0006), (cx, cy, zk + 0.0006), 0.0178, mat="brass", seg=36)
    tf(ck, Matrix.Translation((cx, cy, zk)) @ Matrix.Rotation(math.radians(16), 4, "X")
       @ Matrix.Diagonal((2.0, 1.0, 1.0, 1.0)) @ Matrix.Translation((-cx, -cy, -zk)))
    sh = lib.cyl("ck", (cx - 0.044, cy, zk), (cx + 0.058, cy, zk), 0.0025, mat="steel", seg=8)
    J("eng_carb_choke_plate", [ck, sh], CB)
    # hand choke: lever on the rear end of the shaft with the swivel of the cable, its spring, and
    # the rod down to the fast-idle cam
    ce = CHOKE_EYE
    xl = cx + 0.054
    cam = Vector((xl, cy - 0.040, z0 + 0.082))
    q = [lib.prism("cq", hull([(cy, zk, 0.0080), (ce.y, ce.z, 0.0055)]), "YZ", xl - 0.0010, xl + 0.0010, mat=GD, bevel=0.0005),
         lib.prism("cq", hull([(cy, zk, 0.0080), (cy - 0.030, zk - 0.006, 0.0050)]), "YZ", xl - 0.0010, xl + 0.0010, mat=GD, bevel=0.0005),
         hexes("cq", [(xl + 0.001, cy, zk)], (1, 0, 0), r=0.0050, h=0.004, mat=GD),
         lib.cyl("cq", (xl - 0.001, ce.y, ce.z), (xl + 0.007, ce.y, ce.z), 0.0042, mat=GD, seg=14),
         _coil("cq", (cx + 0.047, cy, zk), (cx + 0.052, cy, zk), 0.0062, 0.0008, 3, "steel"),
         lib.tube("cq", [(xl + 0.0022, cy - 0.030, zk - 0.006), (xl + 0.0022, cy - 0.034, zk - 0.020), (xl + 0.0022, cam.y - 0.008, cam.z + 0.006)],
                  0.0013, seg=8, mat="steel")]
    J("eng_carb_choke_linkage", q, CB)
    # fast-idle cam: a spiral plate on its own pivot, spring behind it
    sp = [(cam.y + (0.0095 + 0.0060 * k / 30) * math.cos(2 * math.pi * k / 30 + 2.2),
           cam.z + (0.0095 + 0.0060 * k / 30) * math.sin(2 * math.pi * k / 30 + 2.2)) for k in range(31)]
    J("eng_carb_fast_idle_cam", [
        lib.prism("fc", sp, "YZ", xl - 0.0012, xl + 0.0012, mat=GD, bevel=0.0),
        xcyl("fc", cx + 0.050, xl + 0.004, cam.y, cam.z, 0.0030, mat="steel", seg=12),
        hexes("fc", [(xl + 0.0012, cam.y, cam.z)], (1, 0, 0), r=0.0048, h=0.0035, mat=GD)], CB)
    tp = []
    for s in (-1, 1):
        o = lib.cyl("tp", (cx + s * 0.019, cy, z0 + 0.0205), (cx + s * 0.019, cy, z0 + 0.0217),
                    0.0160, mat="brass", seg=24)
        tf(o, Matrix.Translation((cx + s * 0.019, cy, z0 + 0.021)) @ Matrix.Rotation(math.radians(12), 4, "Y")
           @ Matrix.Translation((-(cx + s * 0.019), -cy, -(z0 + 0.021))))
        tp.append(o)
    J("eng_carb_throttle_plates", tp, CB)
    # throttle linkage on the outboard side: the primary shaft runs out to the lever the accelerator
    # rod pulls on; a second lever opens the secondary barrel; return spring to the stop bracket
    e = THROTTLE_EYE
    xp, xq, zt = cx + 0.019, cx - 0.019, z0 + 0.021
    yl = e.y
    lk = [lib.cyl("lk", (xp, yl - 0.0035, zt), (xp, cy + 0.034, zt), 0.0032, mat="steel", seg=12),
          lib.cyl("lk", (xp, cy - 0.048, zt), (xp, cy - 0.034, zt), 0.0070, mat=M, seg=18),
          lib.cyl("lk", (xq, cy - 0.046, zt), (xq, cy + 0.034, zt), 0.0030, mat="steel", seg=10),
          lib.cyl("lk", (xq, cy - 0.042, zt), (xq, cy - 0.034, zt), 0.0065, mat=M, seg=18),
          lib.prism("lk", hull([(xp, zt, 0.0085), (e.x, e.z, 0.0055)]), "XZ", yl - 0.0010, yl + 0.0010, mat=GD, bevel=0.0005,
                    holes=[lib.circle2d(e.x, e.z, 0.0020, 8), lib.circle2d(xp, zt, 0.0032, 12)]),
          hexes("lk", [(xp, yl - 0.0010, zt)], (0, -1, 0), r=0.0062, h=0.0035, mat=GD),
          # second lever with the idle screw, and the link to the secondary shaft
          lib.prism("lk", hull([(xp, zt, 0.0085), (xp - 0.004, zt + 0.026, 0.0045)]), "XZ", cy - 0.0580, cy - 0.0562, mat=GD, bevel=0.0005),
          lib.prism("lk", hull([(xp, zt, 0.0085), (xp + 0.012, zt - 0.014, 0.0045)]), "XZ", cy - 0.0580, cy - 0.0562, mat=GD, bevel=0.0005),
          lib.prism("lk", hull([(xq, zt, 0.0075), (xq - 0.012, zt + 0.014, 0.0045)]), "XZ", cy - 0.0500, cy - 0.0484, mat=GD, bevel=0.0005),
          lib.tube("lk", [(xp - 0.004, cy - 0.0600, zt + 0.026), (xp - 0.004, cy - 0.0525, zt + 0.026), (xq - 0.012, cy - 0.0525, zt + 0.014),
                          (xq - 0.012, cy - 0.0470, zt + 0.014)], 0.0014, seg=8, mat="steel"),
          _coil("lk", (xp, cy - 0.0555, zt), (xp, cy - 0.0490, zt), 0.0095, 0.0009, 4, "steel"),
          _coil("lk", (xp, yl + 0.003, zt), (xp, cy - 0.0600, zt), 0.0070, 0.0008, 7, GD)]
    J("eng_carb_throttle_linkage", lk, CB)
    # gold stop bracket bolted under the rear carburettor nut: idle screw and end of the return spring
    J("eng_carb_stop_bracket", [
        lib.prism("sb", lib.rect2d(cx + 0.034, cx + 0.062, cy - 0.0555, cy - 0.022, 0.004), "XY", z0 + 0.0342, z0 + 0.0358, mat=GD, bevel=0.0004,
                  holes=[lib.circle2d(cx + 0.0455, cy - 0.030, 0.0045, 12)]),
        lib.prism("sb", lib.rect2d(cx + 0.036, cx + 0.062, z0 + 0.0342, z0 + 0.074, 0.005), "XZ", cy - 0.0570, cy - 0.0555, mat=GD, bevel=0.0004,
                  holes=[lib.circle2d(cx + 0.055, z0 + 0.066, 0.0030, 10)]),
        lib.cyl("sb", (cx + 0.041, cy - 0.066, z0 + 0.060), (cx + 0.041, cy - 0.050, z0 + 0.060), 0.0022, mat="zinc", seg=10),
        hexes("sb", [(cx + 0.041, cy - 0.066, z0 + 0.060)], (0, -1, 0), r=0.0040, h=0.003, mat="zinc")], CB)
    # large vacuum diaphragm of the secondary barrel: tilted, at the front outboard corner
    ax = Vector((-0.50, -0.74, -0.45)).normalized()
    dc = Vector((cx - 0.044, cy - 0.052, z0 + 0.083))
    dp = [lib.lathe("dp", [(0.0, 0.0), (0.012, 0.0), (0.012, 0.004), (0.026, 0.008), (0.0335, 0.012), (0.0360, 0.013), (0.0360, 0.0205),
                           (0.0330, 0.0215), (0.0300, 0.030), (0.0200, 0.037), (0.0, 0.039)], origin=dc, axis=ax, seg=48, mat=M),
          lib.cyl("dp", dc + ax * 0.036, dc + ax * 0.044, 0.0070, mat=M, seg=20)]
    J("eng_carb_secondary_diaphragm", dp, CB)
    lib.bolt_circle("eng_carb_diaphragm_screws", dc + ax * 0.0205, ax, 0.0325, 4, 0.0034, 0.0034, mat="zinc", asm=CB, phase=0.6)
    lib.tube("eng_carb_diaphragm_rod", [dc + Vector((0.016, -0.004, -0.014)), (xq - 0.012, cy - 0.0500, zt + 0.024), (xq - 0.012, cy - 0.0500, zt + 0.015)],
             0.0015, seg=8, mat="steel", asm=CB)
    # diaphragm of the throttle positioner, at the rear
    tpv = TP_PORT
    J("eng_carb_throttle_positioner", [
        xlathe("tv", [(0.0, 0.0), (0.0060, 0.0), (0.0060, 0.006), (0.0180, 0.008), (0.0210, 0.010), (0.0210, 0.0145), (0.0185, 0.0155),
                      (0.0150, 0.021), (0.0060, 0.0235), (0.0, 0.0235)], cx + 0.0525, tpv.y, tpv.z, seg=32, mat=GD),
        xcyl("tv", cx + 0.074, tpv.x, tpv.y, tpv.z, 0.0028, mat="brass", seg=10),
        lib.box("tv", cx + 0.0500, cx + 0.0530, tpv.y - 0.010, tpv.y + 0.010, z0 + 0.046, tpv.z + 0.010, mat=GD, bevel=0.0008)], CB)
    # oval brass cover with the sight glass on the float bowl, two screws
    yg, zg = (ya + yb) / 2 + 0.010, z0 + 0.088
    lib.prism("eng_carb_sight_glass_frame", hull([(yg, zg, 0.0115), (yg - 0.0150, zg, 0.0055), (yg + 0.0150, zg, 0.0055)]), "YZ",
              cx - 0.0872, cx - 0.0850, holes=[lib.circle2d(yg, zg, 0.0080, 24)], mat="brass", asm=CB, bevel=0.0005)
    xcyl("eng_carb_sight_glass", cx - 0.0862, cx - 0.0853, yg, zg, 0.0078, mat="glass", asm=CB, seg=24)
    lib.box("eng_carb_sight_glass_float", cx - 0.0853, cx - 0.0849, yg - 0.006, yg + 0.006, zg - 0.0012, zg + 0.0012, mat="plastic_black", asm=CB, bevel=0)
    hexes("eng_carb_sight_glass_screws", [(cx - 0.0872, yg + s * 0.0158, zg) for s in (-1, 1)], (-1, 0, 0), r=0.0030, h=0.0018, mat=GD, asm=CB)
    bj = []
    for x, z in FUEL_IN:
        bj += [lib.ring("bj", (x, cy + 0.037, z), (x, cy + 0.047, z), 0.0085, 0.0040, mat="brass", seg=20),
               hexes("bj", [(x, cy + 0.047, z)], (0, 1, 0), r=0.0070, h=0.007, mat="brass")]
    J("eng_carb_fuel_unions", bj, CB)
    # vacuum nipples on the engine side: distributor, EGR port, EGR cut port
    vu = []
    for x in CARB_VAC_X:
        vu += [hexes("vu", [(x, cy + 0.031, Z_CARB_VAC)], (0, 1, 0), r=0.0045, h=0.006, mat="brass"),
               lib.cyl("vu", (x, cy + 0.036, Z_CARB_VAC), (x, cy + 0.048, Z_CARB_VAC), 0.0021, mat="brass", seg=10)]
    J("eng_carb_vacuum_unions", vu, CB)
    # fuel cut solenoid, its lead ends in a green plug clipped to the throttle body
    sx, sy_ = cx + 0.030, cy - 0.046
    J("eng_carb_solenoid", [
        lib.cyl("so", (sx, sy_, z0 + 0.086), (sx, sy_, zs + 0.004), 0.0095, mat=GD, seg=24),
        lib.cyl("so", (sx, sy_, zs + 0.003), (sx, sy_, zs + 0.010), 0.0070, mat="plastic_black", seg=20),
        hexes("so", [(sx, sy_, z0 + 0.079)], (0, 0, 1), r=0.0090, h=0.008, mat="brass"),
        lib.box("so", sx - 0.008, sx + 0.008, sy_ - 0.004, cy - 0.028, z0 + 0.070, z0 + 0.080, mat=M, bevel=0.002)], CB)
    lib.tube("eng_carb_solenoid_lead", [(sx, sy_, zs + 0.008), (sx, sy_, zs + 0.016), (sx + 0.004, sy_ - 0.022, zs + 0.012),
                                        (sx - 0.030, sy_ - 0.026, zs - 0.010), (cx - 0.008, cy - 0.056, zs - 0.022)],
             0.0017, seg=8, fillet=0.010, mat="rubber_hose", asm=CB)
    lib.box("eng_carb_solenoid_plug", cx - 0.016, cx + 0.000, cy - 0.061, cy - 0.050, zs - 0.046, zs - 0.020,
            mat="eng_plug_green", asm=CB, bevel=0.0015)
    hexes("eng_carb_nuts", [(cx + sx_ * 0.0455, cy + sy * 0.030, z0 + 0.034 + (0.0018 if sy < 0 < sx_ else 0)) for sy in (-1, 1) for sx_ in (-1, 1)],
          (0, 0, 1), r=0.0055, h=0.005, washer=0.007, asm=CB)


# ---------------------------------------------------------------------------
# fuel pump and the pipe to the carburettor
# ---------------------------------------------------------------------------
def _fuel(E):
    cx, cy, cz = CARB_TOP
    FP = Asm("eng_fuel_pump", "Fuel pump", G, parent=E, out=(0, 1, 0), info={
        "Type": "mechanical, diaphragm",
        "Drive": "eccentric on the camshaft",
    })
    x = X_FUEL
    P = Vector(S.P_FUEL_PUMP_IN)
    b = [lib.prism("fp", lib.rect2d(x - 0.032, x + 0.032, 0.698, 0.754, 0.008), "XZ", 0.139, 0.146,
                   holes=[lib.rect2d(x - 0.007, x + 0.007, 0.714, 0.738)], mat="alu_cast",
                   bevel=0.0015),
         lib.box("fp", x - 0.013, x + 0.013, 0.145, FP_Y - 0.010, 0.690, 0.742, mat="alu_cast",
                 bevel=0.004),
         zlathe("fp", [(0.0, 0.0), (0.022, 0.0), (0.026, 0.004), (0.026, 0.048), (0.036, 0.050),
                       (0.036, 0.062), (0.030, 0.064), (0.028, 0.100), (0.018, 0.112),
                       (0.0, 0.112)], x, FP_Y, 0.600, seg=32, mat="alu_cast")]
    b += stub("fp", (P.x, FP_Y + 0.010, P.z), P, 0.005, "alu_cast", bead=False)
    J("eng_fuel_pump_body", b, FP)
    lib.bolt_circle("eng_fuel_pump_screws", (x, FP_Y, 0.662), (0, 0, 1), 0.032, 6, 0.0032, 0.003,
                    mat="zinc", asm=FP, phase=0.5)
    hexes("eng_fuel_pump_bolts", [(x - 0.024, 0.146, 0.726), (x + 0.024, 0.146, 0.726)], (0, 1, 0),
          r=0.0058, h=0.005, washer=0.008, asm=FP)
    lib.prism("eng_fuel_pump_gasket", lib.rect2d(x - 0.032, x + 0.032, 0.698, 0.754, 0.008), "XZ",
              0.139 - 0.0001, 0.139 + 0.0008, holes=[lib.rect2d(x - 0.008, x + 0.008, 0.712, 0.740)],
              mat="eng_gasket", asm=FP, bevel=0)
    lib.box("eng_fuel_pump_lever", x - 0.005, x + 0.005, CAM_Y + 0.0225, 0.150, 0.719, 0.733,
            mat="steel", asm=FP, bevel=0.002)
    xo = x - 0.026
    FL = Asm("eng_fuel_pipe", "Fuel pipes, pump to carburettor", G, parent=E, out=(-0.5, 0, 1),
             info={"Quantity": "2: feed and return",
                   "Run": "round the front of the valve cover"})
    yb = cy + 0.042
    ends = [(xo - 0.008, FP_Y, 0.625), None]
    hexes("eng_fuel_pump_outlet_union", [(xo, FP_Y, z) for z in (0.625,)], (-1, 0, 0), r=0.0065, h=0.010,
          mat="brass", asm=FP)
    for k in (0, 1):
        d = 0.0100 * k
        xu, zu = FUEL_IN[k]
        xr, yr, xf, yl, zl = -0.066 - d, 0.110 + d, -0.1775 - d, -0.078 - d, 1.034 + d
        path = [ends[k], (xr, FP_Y, 0.625), (xr, 0.162, 0.680), (xr, 0.150, 0.800), (xr, 0.150, 0.940),
                (xr, yr, 0.962), (xf, yr, 0.962), (xf, yr, zl), (xf, yl, zl), (xu, yl, zl), (xu, yb, zl),
                (xu, yb, zu - 0.006)]
        if k:                                           # the return pipe ends beside the pump: hose to the frame's tube
            path = [tuple(FUEL_RET), (FUEL_RET.x, 0.205, 0.660), (xr, 0.160, 0.710)] + path[3:]
        lib.tube(f"eng_fuel_pipe_{'feed' if k == 0 else 'return'}", path, 0.0036, seg=10, fillet=0.013,
                 fillet_n=6, mat="zinc", asm=FL)
    # clips standing on the head beside the valve cover
    cl = []
    for x in (-0.110, -0.006):
        cl += [lib.box("fl", x - 0.006, x + 0.006, -0.0825, -0.0735, Z_FLOOR + 0.0002, 1.0303, mat="zinc", bevel=0.0008),
               lib.box("fl", x - 0.006, x + 0.006, -0.0925, -0.0835, Z_FLOOR + 0.0002, 1.0403, mat="zinc", bevel=0.0008)]
    J("eng_fuel_pipe_clips", cl, FL)


# ---------------------------------------------------------------------------
# distributor, leads
# ---------------------------------------------------------------------------
TOWER_R, TOWER_T = 0.026, 0.236
LEAD_TOWER = {0: 60, 1: 120, 2: 180, 3: 240, 4: 300, 5: 0}      # plug index -> tower angle
P_COIL_TOWER = tuple(DW(0, 0, TOWER_T))      # tip of the centre (coil) tower, lead leaves along D_U


def _distributor(E):
    DI = Asm("eng_distributor", "Distributor", G, parent=E, out=tuple(D_U), info={
        "Ignition": "contact breaker",
        "Drive": "skew gear on the camshaft",
        "Advance": "centrifugal and vacuum",
    })
    sh = [lib.cyl("ds", DW(0, 0, -0.014), DW(0, 0, 0.165), 0.006, mat="steel", seg=12),
          tf(lib.prism("ds", gear(0, 0, 0.0108, 0.0132, 10), "XY", -0.011, 0.011, mat="steel",
                       bevel=0), DM)]
    J("eng_distributor_shaft", sh, DI)
    b = [lib.lathe("db", [(0.0065, 0.016), (0.0135, 0.016), (0.0135, 0.092), (0.026, 0.100),
                          (0.036, 0.110), (0.036, 0.158), (0.0335, 0.158), (0.0335, 0.114),
                          (0.0065, 0.108)], origin=D_O, axis=D_U, seg=36, closed=True,
                   mat="alu_cast")]
    J("eng_distributor_body", b, DI)
    # clamp plate on top of the block boss
    cl = [tf(lib.prism("dc", hull([(0, 0, 0.022), (-0.030, 0.012, 0.008)]), "XY", 0.0755, 0.0795,
                       holes=[lib.circle2d(0, 0, 0.0137, 20)], mat="zinc", bevel=0.0008), DM),
          hexes("dc", [DW(-0.030, 0.012, 0.0795)], D_U, r=0.006, h=0.005, mat="zinc")]
    J("eng_distributor_clamp", cl, DI)
    # breaker plate with points and condenser, rotor above it
    bp = [tf(lib.prism("bp", lib.circle2d(0, 0, 0.033, 32), "XY", 0.128, 0.130,
                       holes=[lib.circle2d(0, 0, 0.008, 12)], mat="zinc", bevel=0), DM),
          tf(lib.box("bp", -0.022, 0.004, 0.010, 0.024, 0.130, 0.138, mat="steel", bevel=0.001), DM),
          tf(lib.cyl("bp", (0.008, -0.024, 0.135), (0.026, -0.012, 0.135), 0.005, mat="alu",
                     seg=12), DM)]
    J("eng_distributor_breaker_plate", bp, DI)
    ro = [tf(lib.prism("ro", hull([(0, 0, 0.011), (0.024, 0, 0.006)]), "XY", 0.160, 0.172,
                       mat="eng_bakelite", bevel=0.001), DM),
          tf(lib.box("ro", 0.004, 0.0275, -0.003, 0.003, 0.172, 0.1735, mat="brass", bevel=0), DM)]
    J("eng_distributor_rotor", ro, DI)
    cap = [lib.lathe("cp", [(0.034, 0.158), (0.0385, 0.158), (0.0385, 0.186), (0.036, 0.200),
                            (0.028, 0.208), (0.0, 0.208), (0.0, 0.203), (0.026, 0.203),
                            (0.033, 0.197), (0.034, 0.186)], origin=D_O, axis=D_U, seg=40,
                     closed=True, mat="eng_bakelite")]
    tips = {}
    for k in range(6):
        a = math.radians(60 * k)
        c0 = DW(TOWER_R * math.cos(a), TOWER_R * math.sin(a), 0.204)
        cap.append(lib.lathe("cp", [(0.0, 0.0), (0.0085, 0.0), (0.0072, TOWER_T - 0.204),
                                    (0.0, TOWER_T - 0.204)], origin=c0, axis=D_U, seg=14,
                             mat="eng_bakelite"))
        tips[60 * k] = c0 + D_U * (TOWER_T - 0.204)
    cap.append(lib.lathe("cp", [(0.0, 0.0), (0.0090, 0.0), (0.0075, TOWER_T - 0.204),
                                (0.0, TOWER_T - 0.204)], origin=DW(0, 0, 0.204), axis=D_U, seg=14,
                         mat="eng_bakelite"))
    cap.append(bore(DW(0, 0, TOWER_T), D_U, 0.0042))        # socket for the coil lead
    J("eng_distributor_cap", cap, DI)
    clips = [tf(lib.box("cc", -0.004, 0.004, s * 0.0385, s * 0.0405, 0.146, 0.192, mat="steel",
                        bevel=0.0008), DM) for s in (-1, 1)]
    J("eng_distributor_cap_clips", clips, DI)
    # vacuum advance capsule, pointing rearward
    vc = [lib.lathe("va", [(0.0, 0.0), (0.008, 0.0), (0.008, 0.012), (0.024, 0.016), (0.027, 0.020),
                           (0.027, 0.028), (0.022, 0.036), (0.006, 0.038), (0.0, 0.038)],
                    origin=DW(0.034, 0, 0.134), axis=(1, 0, 0), seg=28, mat="eng_passivated"),
          lib.cyl("va", DW(0.070, 0, 0.134), DW(0.082, 0, 0.134), 0.003, mat="eng_passivated",
                  seg=10)]
    J("eng_distributor_vacuum_advance", vc, DI)

    # high-tension leads: cap tower -> spark plug, rubber boots on both ends
    HT = Asm("eng_ht_leads", "Spark plug leads", G, parent=DI, out=(0, 0.5, 1), info={
        "Quantity": "6",
        "Run": "from the distributor cap to the plugs",
    })
    lanes = {0: (0.224, 1.054), 1: (0.213, 1.046), 2: (0.202, 1.038), 5: (0.205, 1.040)}
    for i in range(6):
        tw = tips[LEAD_TOWER[i]]
        tip = plug_tip(i)
        ap = tip + PLUG_A * 0.046
        pts = [tw, tw + D_U * 0.030]
        if i in lanes:
            yb, zb = lanes[i]
            s = 1 if CYL[i] > X_D else -1
            pts += [Vector((X_D + s * 0.055, yb, zb)), Vector((CYL[i] - s * 0.040, yb, zb))]
        else:
            pts.append(Vector(((tw.x + tip.x) / 2, 0.196, 0.996)))
        pts += [ap, tip]
        q = [lib.tube("ht", pts, 0.0035, seg=10, fillet=0.028, fillet_n=6, mat="rubber_hose"),
             lib.lathe("ht", [(0.0, 0.0), (0.0065, 0.0), (0.0075, 0.004), (0.0075, 0.024),
                              (0.0045, 0.034), (0.0, 0.034)], origin=tip - PLUG_A * 0.014,
                       axis=PLUG_A, seg=14, mat="rubber"),
             lib.lathe("ht", [(0.0, 0.0), (0.0078, 0.0), (0.0078, 0.012), (0.0045, 0.022),
                              (0.0, 0.022)], origin=tw - D_U * 0.012, axis=D_U, seg=14,
                       mat="rubber")]
        J(f"eng_ht_lead_{i + 1}", q, HT)


# ---------------------------------------------------------------------------
# US emission equipment: air injection and exhaust-gas recirculation
# ---------------------------------------------------------------------------
def _emission(E):
    AP = Asm("eng_air_pump", "Air injection pump", G, parent=E, out=(-0.3, -1, 0.2), info={
        "Purpose": "blows fresh air into the exhaust ports",
        "Location": "low on the left of the engine",
        "Drive": "own V-belt from the crankshaft",
        "Fitted": "US emission equipment",
    })
    ay, az = AP_Y, AP_Z
    x0 = -0.256
    b = [xlathe("ap", [(0.0, 0.0), (0.020, 0.0), (0.024, 0.006), (0.050, 0.010), (0.053, 0.014), (0.053, 0.040),
                       (0.0, 0.040)], x0, ay, az, seg=40, mat="alu_cast")]
    for k in range(10):
        o = lib.box("ap", -0.252, -0.243, ay + 0.022, ay + 0.050, az - 0.002, az + 0.002, mat="alu_cast", bevel=0.0008)
        tf(o, Matrix.Translation((0, ay, az)) @ Matrix.Rotation(2 * math.pi * k / 10, 4, "X")
           @ Matrix.Translation((0, -ay, -az)))
        b.append(o)
    b.append(lib.prism("ap", hull([(ay, az, 0.030), (AP_PIV[0], AP_PIV[1], 0.012)]), "YZ", -0.246, -0.234, mat="alu_cast",
                       bevel=0.002, holes=[lib.circle2d(AP_PIV[0], AP_PIV[1], 0.0052, 12)]))
    b.append(lib.prism("ap", hull([(ay, az, 0.030), (AP_EAR[0], AP_EAR[1], 0.010)]), "YZ", -0.224, -0.2165,
                       mat="alu_cast", bevel=0.002))
    J("eng_air_pump_front_housing", b, AP)
    xlathe("eng_air_pump_body", [(0.0, 0.0405), (0.0505, 0.0405), (0.0505, 0.094), (0.0, 0.094)], x0, ay, az, seg=40,
           mat="alu", asm=AP)
    b = [xlathe("ap", [(0.0, 0.0945), (0.053, 0.0945), (0.053, 0.110), (0.048, 0.116), (0.0, 0.116)], x0, ay, az,
                seg=40, mat="alu_cast"),
         lib.prism("ap", hull([(ay, az, 0.030), (AP_PIV[0], AP_PIV[1], 0.012)]), "YZ", -0.155, -0.143, mat="alu_cast",
                   bevel=0.002, holes=[lib.circle2d(AP_PIV[0], AP_PIV[1], 0.0052, 12)])]
    for q in (PUMP_IN, PUMP_OUT):                       # two stubs on the rear cover, up and rearward
        b.append(lib.cyl("ap", q - PUMP_D * 0.050, q - PUMP_D * 0.030, 0.0125, seg=24, mat="alu_cast"))
        b += stub("ap", q - PUMP_D * 0.034, q, 0.0085, "alu_cast")
    J("eng_air_pump_rear_housing", b, AP)
    xlathe("eng_air_pump_pulley", [(0.0065, 0.0), (0.032, 0.0), (0.036, 0.004), (0.036, 0.007),
                                   (0.027, 0.012), (0.036, 0.017), (0.036, 0.020), (0.018, 0.024),
                                   (0.018, 0.030), (0.0065, 0.030)], -0.317, ay, az, seg=40,
           closed=True, mat="eng_sheet", asm=AP)
    xcyl("eng_air_pump_shaft", -0.320, x0, ay, az, 0.0064, mat="steel", seg=12, asm=AP)
    lib.bolt_circle("eng_air_pump_pulley_bolts", (-0.317, ay, az), (-1, 0, 0), 0.015, 3, 0.0045, 0.004, mat="zinc", asm=AP)
    vbelt("eng_air_pump_belt", [(0, ZC, 0.0752, 1), (ay, az, 0.0336, 1)], X_PB0, X_PB1, asm=AP)
    a45 = math.radians(135)
    accessory_mount(AP, "eng_air_pump", -1, AP_PIV, AP_EAR, (WP_Y + WP_BC * math.cos(a45), WP_Z + WP_BC * math.sin(a45)), XF - 0.010, -0.143)

    cv = CHECK_V
    AM = Asm("eng_air_injection", "Air injection manifold", G, parent=E, out=(0, -1, 0.5), info={
        "Outlets": "6, one for each exhaust valve",
        "Check Valve": "keeps exhaust gas out of the pump"})
    lib.lathe("eng_air_check_valve", [(0.0, 0.0), (0.0075, 0.0), (0.0075, 0.016), (0.0155, 0.020), (0.0165, 0.024),
                                      (0.0165, 0.032), (0.0155, 0.036), (0.0085, 0.041), (0.0085, 0.050), (0.0, 0.050)],
              origin=(cv.x, cv.y, 0.930), axis=(0, 0, 1), seg=28, mat="eng_passivated", asm=AM)
    xs = sorted([x for x, t in zip(VX, VTYPE) if t == "E"])
    zr, yr = 1.0090, -0.134
    r = [lib.tube("ar", [(cv.x, cv.y, 0.976), (cv.x, cv.y, 1.002), (cv.x + 0.022, yr, zr), (xs[-1] + 0.010, yr, zr)],
                  0.0060, seg=14, fillet=0.011, mat="steel")]
    for x in xs:
        r.append(lib.cyl("ar", (x, yr, zr), (x, yr, 0.980), 0.0040, seg=10, mat="steel"))
    J("eng_air_rail", r, AM)
    hexes("eng_air_rail_nuts", [(x, yr, 0.9855) for x in xs], (0, 0, 1), r=0.0068, h=0.009, mat="eng_passivated",
          asm=AM)

    # exhaust gas recirculation, behind the carburettor
    cx, cy, cz = CARB_TOP
    EG = Asm("eng_egr", "EGR valve and cooler", G, parent=E, out=(0.3, -0.8, 0.6), info={
        "Stands For": "exhaust gas recirculation",
        "Fitted": "US emission equipment"})
    ex, ey = 0.290, -0.250
    g = [zlathe("eg", [(0.0, 0.0), (0.015, 0.0), (0.015, 0.016), (0.010, 0.020), (0.010, 0.026), (0.026, 0.030),
                       (0.0285, 0.033), (0.0285, 0.038), (0.026, 0.041), (0.018, 0.049), (0.0, 0.050)], ex, ey, 0.952,
                seg=32, mat="eng_passivated"),
         lib.cyl("eg", (ex + 0.008, ey, 0.998), (ex + 0.008, ey, EGR_PORT.z), 0.0028, seg=10, mat="eng_passivated"),
         lib.prism("eg", lib.rect2d(ex - 0.024, ex + 0.024, ey - 0.016, ey + 0.016, 0.008), "XY", 0.9485, 0.9545,
                   mat="cast_iron", bevel=0.001)]
    J("eng_egr_valve", g, EG)
    hexes("eng_egr_valve_bolts", [(ex + s * 0.0190, ey, 0.9545) for s in (-1, 1)], (0, 0, 1), r=0.0046, h=0.004, asm=EG)
    cl = [lib.box("ec", ex - 0.018, ex + 0.018, ey - 0.013, ey + 0.013, 0.872, 0.9485, mat="cast_iron", bevel=0.002)]
    for k in range(9):
        z = 0.884 + 0.0066 * k
        cl.append(lib.box("ec", ex - 0.025, ex + 0.025, ey - 0.020, ey + 0.020, z, z + 0.0022, mat="cast_iron", bevel=0.0005))
    J("eng_egr_cooler", cl, EG)
    J("eng_egr_pipes", [
        lib.tube("ep", [(ex, ey, 0.874), (ex, ey, 0.795), (ex, -0.170, 0.787)], 0.0085, seg=16, fillet=0.020, mat="steel"),
        lib.tube("ep", [(ex - 0.010, ey + 0.004, 0.963), (0.250, -0.240, 0.963), (0.216, -0.236, 0.938),
                        (0.188, -0.234, 0.936)], 0.0060, seg=14, fillet=0.016, mat="steel")], EG)
    J("eng_egr_pipe_nuts", [
        hexes("en", [(0.205, -0.2352, 0.9373)], (-1, 0.1, 0), r=0.0095, h=0.010, mat="eng_passivated"),
        hexes("en", [(ex, -0.1745, 0.7875)], (0, -1, 0.1), r=0.0135, h=0.012, mat="eng_passivated")], EG)


def _vacuum(E):
    """Vacuum piping of a federal 1977 engine (catalogue MA2363E): carburettor, distributor, EGR valve and
    thermostatic switch meet at two vacuum control valves at the front right of the engine."""
    z = Z_CARB_VAC
    yc, yt = -0.101, CARB_TOP.y + 0.038                 # the bundle beside the valve cover; root of the nipples
    xf = -0.2005                                        # ... and across the front of it
    VP = Asm("eng_vacuum_pipe", "Vacuum pipes", G, parent=E, out=(-0.5, 0, 1), info={
        "Connect": "carburettor, distributor, EGR valve and control valves",
        "Purpose": "ignition advance and exhaust gas recirculation"})
    R = 0.0031

    def vh(name, pts, f=0.012):
        return lib.tube(name, pts, R, seg=10, fillet=f, fillet_n=5, mat="rubber_hose", asm=VP)

    n1 = DW(0.082, 0, 0.134)                            # tip of the nipple on the distributor's vacuum capsule
    xa, xb_, xd = CARB_VAC_X
    zA, zC, zB, zD = 1.0520, 1.0680, 1.0765, 1.0890
    v1, v2, zv = 0.146, 0.184, 1.0390                   # axes of the two valves, along X
    vh("eng_vacuum_hose_distributor", [
        (xa, yt + 0.0015, z), (xa, -0.125, z), (xa, yc, zA), (xf, yc, zA), (xf, 0.0935, zA), (xf, 0.0935, 0.944),
        (-0.160, 0.1145, 0.944), (0.360, 0.1145, 0.944), (0.360, n1.y, 0.946), (0.360, n1.y, n1.z), (n1.x - 0.006, n1.y, n1.z)], 0.010)
    vh("eng_vacuum_hose_egr_port", [
        (xb_, yt + 0.0015, z), (xb_, -0.130, z), (xb_, yc, zC), (xf, yc, zC), (xf, 0.084, zC), (-0.240, 0.112, zC), (-0.266, v1, 1.060),
        (-0.266, v1, zv), (-0.243, v1, zv)])
    vh("eng_vacuum_hose_cut_port", [
        (xd, yt + 0.0015, z), (xd, -0.135, z), (xd, yc - 0.006, zD), (0.080, yc, zD), (xf, yc, zD), (xf, v1, zD), (-0.162, v1, 1.080), (-0.162, v1, zv), (-0.182, v1, zv)])
    ep = EGR_PORT
    vh("eng_vacuum_hose_egr_valve", [
        (ep.x, ep.y, ep.z - 0.008), (ep.x, ep.y, 1.052), (0.274, -0.160, zB), (0.244, yc, zB), (xf, yc, zB), (xf, v2, zB), (-0.162, v2, 1.070), (-0.162, v2, zv),
        (-0.182, v2, zv)])
    # delay valve in the hose of the cut port: a small red disc
    xlathe("eng_vacuum_delay_valve", [(0.0, -0.010), (0.0040, -0.010), (0.0040, -0.004), (0.0092, -0.004), (0.0092, 0.004), (0.0040, 0.004),
                                      (0.0040, 0.010), (0.0, 0.010)], 0.046, yc, zD, seg=24, mat="eng_vtv_red", asm=VP)
    # clips that keep the four hoses in one bundle, on posts of the head
    cl = []
    for x in (0.112, -0.052, -0.150):
        cl += [lib.prism("vc", lib.rect2d(yc - 0.0060, yc + 0.0060, zA - 0.0050, zD + 0.0050, 0.004), "YZ", x - 0.004, x + 0.004, mat="plastic_black", bevel=0.0008,
                         holes=[lib.circle2d(yc, zz, R - 0.0001, 12) for zz in (zA, zC, zB, zD)])]
        if x < 0.0:
            cl.append(lib.box("vc", x - 0.003, x + 0.003, yc - 0.0010, yc + 0.0010, Z_FLOOR + 0.0002, zA - 0.0045, mat="zinc", bevel=0.0004))
    cl += [lib.box("vc", x - 0.005, x + 0.005, HEAD_YR, 0.1185, Z_HEAD0, 0.9500, mat="zinc", bevel=0.001) for x in (-0.070, 0.130, 0.335)]
    J("eng_vacuum_clips", cl, VP)

    VV = Asm("eng_vacuum_valves", "Vacuum control valves", G, parent=E, out=(-0.4, 0.4, 1), info={
        "Quantity": "2, on one bracket",
        "Fitted": "US emission equipment"})
    for k, y in enumerate((v1, v2)):
        J(f"eng_vacuum_control_valve_{k + 1}", [
            xlathe("cv", [(0.0, 0.0), (0.0125, 0.0), (0.0150, 0.002), (0.0150, 0.017), (0.0168, 0.0185), (0.0168, 0.0235), (0.0150, 0.025), (0.0150, 0.041),
                          (0.0115, 0.044), (0.0, 0.044)], -0.234, y, zv, seg=36, mat="zinc" if k else "eng_sheet"),
            xcyl("cv", -0.248, -0.233, y, zv, 0.0021, seg=10, mat="brass"), xcyl("cv", -0.191, -0.177, y, zv, 0.0021, seg=10, mat="brass")], VV)
    br = [lib.prism("vb", lib.fillet2d([(-0.170, 0.0990, 0.0), (-0.150, 0.0990, 0.0), (-0.150, v2 + 0.018), (-0.231, v2 + 0.018), (-0.231, 0.1275), (-0.170, 0.1275, 0.002)], r=0.004, n=4), "XY", 1.0183, 1.0205, mat="eng_passivated", bevel=0.0005),
          lib.box("vb", -0.1700, -0.1500, 0.0990, 0.1012, 1.0000, 1.0203, mat="eng_passivated", bevel=0.0005)]
    for y in (v1, v2):
        br.append(lib.ring("vb", (-0.227, y, zv), (-0.221, y, zv), 0.0166, 0.0151, seg=36, mat="eng_passivated"))
        br.append(lib.ring("vb", (-0.205, y, zv), (-0.199, y, zv), 0.0166, 0.0151, seg=36, mat="eng_passivated"))
        br += [lib.box("vb", x, x + 0.006, y - 0.005, y + 0.005, 1.0200, zv - 0.0155, mat="eng_passivated", bevel=0.0004) for x in (-0.227, -0.205)]
    J("eng_vacuum_valve_bracket", br, VV)
    hexes("eng_vacuum_valve_bracket_bolt", [(-0.160, 0.1012, 1.0125)], (0, 1, 0), r=0.0052, h=0.0045, asm=VV)
    # pressed cover over both, open at the ends where the hoses come in
    ya, yb, zt = v1 - 0.0215, v2 + 0.0215, 1.0590
    lib.prism("eng_vacuum_valve_cover", lib.fillet2d([(ya, 1.0207, 0), (ya, zt), (yb, zt), (yb, 1.0207, 0), (yb - 0.0012, 1.0207, 0), (yb - 0.0012, zt - 0.0012),
                                                      (ya + 0.0012, zt - 0.0012), (ya + 0.0012, 1.0207, 0)], r=0.006, n=5), "YZ", -0.232, -0.194, mat="eng_sheet",
              asm=VV, bevel=0.0)

    # thermostatic vacuum switch on the thermostat housing, two nipples
    TS = Asm("eng_vacuum_thermo_switch", "Thermostatic vacuum switch", G, parent=E, out=(-0.5, 0, 1), info={
        "Function": "keeps exhaust gas recirculation off while the engine is cold"})
    d = Vector((-0.45, 0.0, 0.893))
    o = Vector((-0.2180, TH_Y, 1.0115))
    n2 = o + d * 0.030
    J("eng_vacuum_thermo_switch_body", [
        lib.lathe("ts", [(0.0, -0.004), (0.0072, -0.004), (0.0072, 0.003), (0.0, 0.003)], origin=o, axis=d, seg=20, mat="brass"),
        hexes("ts", [o + d * 0.003], d, r=0.0098, h=0.008, mat="brass"),
        lib.lathe("ts", [(0.0, 0.011), (0.0082, 0.011), (0.0082, 0.036), (0.0065, 0.039), (0.0, 0.039)], origin=o, axis=d, seg=24, mat="eng_decal_blue"),
        lib.cyl("ts", n2 + Vector((0, -0.020, 0)), n2 + Vector((0, 0.020, 0)), 0.0021, seg=10, mat="eng_decal_blue")], TS)
    vh("eng_vacuum_hose_switch_valve", [n2 + Vector((0, 0.011, 0)), n2 + Vector((0, 0.030, 0.002)), (-0.272, 0.112, 1.070), (-0.280, v2, 1.064), (-0.272, v2, zv), (-0.243, v2, zv)])
    tee = Vector((xf, -0.034, zC))
    J("eng_vacuum_tee", [lib.cyl("tt", tee + Vector((0, -0.009, 0)), tee + Vector((0, 0.009, 0)), 0.0042, seg=14, mat="plastic_black"),
                         lib.cyl("tt", tee, tee + Vector((-0.013, 0, 0)), 0.0030, seg=12, mat="plastic_black")], VP)
    vh("eng_vacuum_hose_switch_tee", [n2 + Vector((0, -0.011, 0)), n2 + Vector((0, -0.034, 0.003)), (-0.232, -0.034, 1.0665), (tee.x - 0.008, -0.034, zC)], 0.010)


# ---------------------------------------------------------------------------
# alternator, starter
# ---------------------------------------------------------------------------
def accessory_mount(asm, tag, sy, piv, ear, anchor, x_anchor, x_rear):
    """Cast bracket on the block, pivot bolt and slotted adjusting link of a belt-driven unit.
    sy = side of the engine; anchor = (y, z) of the link's bolt, x_anchor = the face it screws into;
    x_rear = rear face of the unit's rear lug."""
    yb = BULGE if sy > 0 else -0.118
    if sy > 0:
        extra = [(yb, 0.744), (yb, 0.760), (0.1215, 0.784)]
        br = [lib.prism("ab", hull([(piv[0], piv[1], 0.013)], extra=extra), "YZ", -0.182, -0.166, mat="cast_iron",
                        bevel=0.002),
              lib.box("ab", -0.182, -0.134, yb, yb + 0.008, 0.744, 0.760, mat="cast_iron", bevel=0.002)]
        fb = hexes("ap", [(-0.143, yb + 0.008, 0.752)], (0, 1, 0), r=0.0055, h=0.004, mat="zinc")
    else:
        extra = [(yb, 0.690), (yb, 0.742)]
        br = [lib.prism("ab", hull([(piv[0], piv[1], 0.013)], extra=extra), "YZ", -0.1795, -0.1640, mat="cast_iron",
                        bevel=0.002),
              lib.box("ab", -0.1845, -0.1640, yb - 0.008, yb, 0.688, 0.746, mat="cast_iron", bevel=0.002)]
        fb = hexes("ap", [(-0.172, yb - 0.008, z) for z in (0.697, 0.737)], (0, -1, 0), r=0.0050, h=0.004, mat="zinc")
    xs = -0.1640 if sy < 0 else x_rear - 0.013
    br.append(lib.ring("ab", (-0.232, piv[0], piv[1]), (xs, piv[0], piv[1]), 0.0115, 0.0052, mat="cast_iron", seg=20))
    J(tag + "_bracket", br, asm)
    pb = [xcyl("ap", -0.250, x_rear + 0.009, piv[0], piv[1], 0.005, mat="zinc", seg=10),
          hexes("ap", [(-0.246, piv[0], piv[1])], (-1, 0, 0), r=0.008, h=0.006, mat="zinc"),
          hexes("ap", [(x_rear, piv[0], piv[1])], (1, 0, 0), r=0.008, h=0.006, mat="zinc"), fb]
    J(tag + "_bolts", pb, asm)
    lk0, er = Vector(anchor), Vector(ear)
    d = (er - lk0).normalized()
    s0, s1, q0 = er - d * 0.030, er + d * 0.012, er + d * 0.022
    slot = hull([(s0.x, s0.y, 0.0045), (s1.x, s1.y, 0.0045)], n=16)
    lk = [lib.prism("lk", hull([(lk0.x, lk0.y, 0.010), (q0.x, q0.y, 0.010)]), "YZ", -0.228, -0.224,
                    holes=[slot], mat="zinc", bevel=0.0008),
          lib.ring("lk", (-0.224, lk0.x, lk0.y), (x_anchor, lk0.x, lk0.y), 0.0062, 0.004,
                   mat="zinc", seg=14),
          hexes("lk", [(-0.228, lk0.x, lk0.y)], (-1, 0, 0), r=0.0065, h=0.005, mat="zinc"),
          xcyl("lk", -0.228, x_anchor + 0.006, lk0.x, lk0.y, 0.0038, mat="zinc", seg=8),
          hexes("lk", [(-0.228, ear[0], ear[1])], (-1, 0, 0), r=0.0065, h=0.005,
                washer=0.009, mat="zinc")]
    J(tag + "_adjusting_link", lk, asm)


def _starter(E):
    ST = Asm("eng_starter", "Starter motor", G, parent=E, out=(-0.6, -1, -0.2), info={
        "Type": "pre-engaged, with solenoid",
        "Engages": "the flywheel ring gear",
        "Location": "on the left, beside the exhaust pipe",
    })
    sy, sz = ST_Y, ST_Z
    vy, vz = sy - 0.0280, sz - 0.0635                # solenoid: below the motor, a little outboard
    xs = XR
    J("eng_starter_yoke", [
        nxlathe("y", [(0.0, 0.025), (0.036, 0.025), (0.036, 0.160), (0.0, 0.160)], xs, sy, sz, seg=44, mat="eng_can"),
        nxlathe("y", [(0.0355, 0.134), (0.0372, 0.134), (0.0372, 0.152), (0.0355, 0.152)], xs, sy, sz, seg=44, closed=True, mat="eng_can")], ST)
    n = [nxlathe("sn", [(0.0165, -0.004), (0.0215, -0.004), (0.0215, 0.0), (0.036, 0.008), (0.037, 0.025), (0.0165, 0.025)], xs, sy, sz,
                 seg=40, closed=True, mat="alu_cast"),
         lib.prism("sn", hull([(sy, sz, 0.030), (sy + 0.019, sz - 0.0440, 0.0105), (sy - 0.026, sz + 0.038, 0.0105)]), "YZ", xs - 0.010, xs,
                   holes=[lib.circle2d(sy, sz, 0.0166, 24)], mat="alu_cast", bevel=0.0015),
         lib.prism("sn", hull([(sy, sz, 0.030), (vy, vz, 0.0225)]), "YZ", xs - 0.050, xs - 0.012, mat="alu_cast", bevel=0.003)]
    J("eng_starter_drive_housing", n, ST)
    nxlathe("eng_starter_end_cap", [(0.0, 0.160), (0.036, 0.160), (0.0355, 0.172), (0.030, 0.1775), (0.014, 0.1785), (0.013, 0.184), (0.0, 0.184)],
            xs, sy, sz, seg=44, mat="alu_cast", asm=ST)
    J("eng_starter_through_bolts", [hexes("tb", [(xs - 0.1765, sy + s * 0.0215, sz - s * 0.0125) for s in (-1, 1)], (-1, 0, 0), r=0.0045, h=0.004,
                                          mat="zinc")], ST)
    nxlathe("eng_starter_solenoid", [(0.0, 0.045), (0.021, 0.045), (0.0215, 0.048), (0.0215, 0.112), (0.0, 0.112)], xs, vy, vz, seg=32,
            mat="zinc", asm=ST)
    nxlathe("eng_starter_solenoid_cap", [(0.0, 0.112), (0.0195, 0.112), (0.0190, 0.130), (0.0165, 0.134), (0.0, 0.134)], xs, vy, vz, seg=32,
            mat="plastic_black", asm=ST)
    stud = []
    for dy, dz in ((-0.0095, -0.005), (0.0095, 0.006)):     # battery stud and the one with the field lead
        stud += [xcyl("st", xs - 0.148, xs - 0.130, vy + dy, vz + dz, 0.0038, mat="copper", seg=12),
                 hexes("st", [(xs - 0.134, vy + dy, vz + dz)], (-1, 0, 0), r=0.0062, h=0.0035, mat="copper")]
    J("eng_starter_terminals", stud, ST)
    lib.tube("eng_starter_field_lead", [(xs - 0.1415, vy + 0.0095, vz + 0.006), (xs - 0.1440, vy + 0.0150, vz + 0.018), (xs - 0.1440, sy - 0.006, sz - 0.042),
                                        (xs - 0.1440, sy - 0.004, sz - 0.0350)], 0.0032, seg=12, fillet=0.008, mat="copper", asm=ST)
    pin = [lib.prism("pn", gear(sy, sz, 0.0095, 0.0128, 9), "YZ", xs - 0.004, S.X_ENGINE_REAR - 0.0005, mat="steel", bevel=0),
           xcyl("pn", xs - 0.024, xs - 0.004, sy, sz, 0.006, mat="steel", seg=10)]
    J("eng_starter_pinion", pin, ST)
    hexes("eng_starter_bolts", [(xs - 0.010, sy + 0.019, sz - 0.0440), (xs - 0.010, sy - 0.026, sz + 0.038)], (-1, 0, 0), r=0.007, h=0.006, asm=ST)

    # heat insulator between the starter and the exhaust (17435) on two small brackets (17586, 17587)
    HI = Asm("eng_starter_insulator", "Starter heat insulator", G, parent=ST, out=(0, -1, 0.2), info={
        "Purpose": "keeps the heat of the exhaust away from the starter"})
    yp, t = sy - 0.0500, 0.0010
    xa, xb, z0, z1 = xs - 0.172, xs - 0.016, sz - 0.0300, sz + 0.0560
    out = lib.fillet2d([(xa, z0 + 0.010, 0.010), (xa + 0.040, z0, 0.010), (xb, z0, 0.010), (xb, z1, 0.010), (xb - 0.052, z1, 0.010),
                        (xb - 0.062, z1 - 0.012, 0.006), (xa, z1 - 0.012, 0.012)], n=5)
    inn = lib.fillet2d([(xa + 0.003, z0 + 0.012, 0.008), (xa + 0.041, z0 + 0.003, 0.008), (xb - 0.003, z0 + 0.003, 0.008), (xb - 0.003, z1 - 0.003, 0.008),
                        (xb - 0.050, z1 - 0.003, 0.008), (xb - 0.060, z1 - 0.015, 0.005), (xa + 0.003, z1 - 0.015, 0.010)], n=5)
    xd, zd = xa + 0.047, sz + 0.004
    bolts = [(xa + 0.018, sz + 0.030), (xb - 0.030, sz + 0.044)]
    J("eng_starter_insulator_plate", [
        lib.prism("ip", out, "XZ", yp - t, yp, mat="eng_shroud", bevel=0.0, holes=[lib.circle2d(x, z, 0.0034, 12) for x, z in bolts]),
        lib.prism("ip", out, "XZ", yp - 0.0050, yp, holes=[inn], mat="eng_shroud", bevel=0.0006),
        lib.lathe("ip", [(0.0, 0.004), (0.010, 0.004), (0.014, 0.0005), (0.020, 0.0005), (0.020, 0.0), (0.0, 0.0)], origin=(xd, yp - t + 0.0003, zd), axis=(0, -1, 0),
                  seg=32, mat="eng_shroud")], HI)
    br = []
    for (x, z), (yc, zc_) in zip(bolts, ((sy - 0.014, sz + 0.0330), (sy - 0.026, sz + 0.0405))):
        dz = zc_ - z
        br += [lib.box("bk", x - 0.008, x + 0.008, yp, yp + 0.0016, min(z, zc_) - 0.007, max(z, zc_) + 0.007, mat="eng_passivated", bevel=0.0004),
               lib.box("bk", x - 0.008, x + 0.008, yp + 0.0004, yc + 0.006, zc_ - 0.0008 + 0.0022, zc_ + 0.0008 + 0.0022, mat="eng_passivated", bevel=0.0004)]
    J("eng_starter_insulator_brackets", br, HI)
    hexes("eng_starter_insulator_bolts", [(x, yp - t, z) for x, z in bolts], (0, -1, 0), r=0.005, h=0.004, asm=HI)


def _electrics(E):
    AL = Asm("eng_alternator", "Alternator", G, parent=E, out=(-0.3, 1, 0.2), info={
        "Drive": "V-belt from the crankshaft",
        "Location": "high on the right of the engine",
        "Adjustment": "slotted link",
    })
    ay, az = ALT_Y, ALT_Z
    xa = -0.250
    b = [xlathe("al", [(0.0, 0.0), (0.020, 0.0), (0.030, 0.004), (0.056, 0.010), (0.060, 0.016),
                       (0.060, 0.038), (0.0, 0.038)], xa, ay, az, seg=40, mat="alu_cast")]
    for k in range(16):                       # ventilation ribs
        o = lib.box("al", xa + 0.004, xa + 0.016, ay + 0.034, ay + 0.058, az - 0.003, az + 0.003,
                    mat="alu_cast", bevel=0.001)
        tf(o, Matrix.Translation((0, ay, az)) @ Matrix.Rotation(2 * math.pi * k / 16, 4, "X")
           @ Matrix.Translation((0, -ay, -az)))
        b.append(o)
    b.append(lib.prism("al", hull([(ay, az, 0.030), (ALT_PIV[0], ALT_PIV[1], 0.012)]), "YZ",
                       -0.246, -0.234, mat="alu_cast", bevel=0.002,
                       holes=[lib.circle2d(ALT_PIV[0], ALT_PIV[1], 0.0052, 12)]))
    b.append(lib.prism("al", hull([(ay, az, 0.030), (ALT_EAR[0], ALT_EAR[1], 0.010)]), "YZ",
                       -0.224, -0.213, mat="alu_cast", bevel=0.002))
    J("eng_alternator_front_housing", b, AL)
    xlathe("eng_alternator_stator", [(0.048, 0.038), (0.0615, 0.038), (0.0615, 0.072),
                                     (0.048, 0.072)], xa, ay, az, seg=40, closed=True,
           mat="steel_dark", asm=AL)
    b = [xlathe("al", [(0.0, 0.072), (0.060, 0.072), (0.060, 0.100), (0.054, 0.110),
                       (0.036, 0.114), (0.0, 0.114)], xa, ay, az, seg=40, mat="alu_cast"),
         lib.prism("al", hull([(ay, az, 0.030), (ALT_PIV[0], ALT_PIV[1], 0.012)]), "YZ", -0.1505,
                   -0.1385, mat="alu_cast", bevel=0.002,
                   holes=[lib.circle2d(ALT_PIV[0], ALT_PIV[1], 0.0052, 12)])]
    J("eng_alternator_rear_housing", b, AL)
    xlathe("eng_alternator_rear_cover", [(0.0, 0.114), (0.034, 0.114), (0.034, 0.120),
                                         (0.028, 0.124), (0.0, 0.124)], xa, ay, az, seg=32,
           mat="plastic_black", asm=AL)
    xlathe("eng_alternator_pulley", [(0.0065, 0.0), (0.032, 0.0), (0.036, 0.004), (0.036, 0.007),
                                     (0.027, 0.012), (0.036, 0.017), (0.036, 0.020), (0.018, 0.024),
                                     (0.018, 0.030), (0.0065, 0.030)], -0.289, ay, az, seg=40,
           closed=True, mat="steel_dark", asm=AL)
    fan = [xcyl("af", -0.2585, -0.257, ay, az, 0.050, mat="zinc", seg=32)]
    for k in range(12):
        o = lib.box("af", -0.257, -0.251, ay + 0.036, ay + 0.050, az - 0.0006, az + 0.0006,
                    mat="zinc", bevel=0)
        tf(o, Matrix.Translation((0, ay, az)) @ Matrix.Rotation(2 * math.pi * k / 12 + 0.3, 4, "X")
           @ Matrix.Translation((0, -ay, -az)))
        fan.append(o)
    J("eng_alternator_fan", fan, AL)
    sh = [xcyl("as", -0.297, -0.250, ay, az, 0.0064, mat="steel", seg=12),
          hexes("as", [(-0.289, ay, az)], (-1, 0, 0), r=0.010, h=0.006, mat="zinc")]
    J("eng_alternator_shaft_nut", sh, AL)
    hexes("eng_alternator_terminals", [(xa + 0.124, ay - 0.014, az + 0.010),
                                       (xa + 0.124, ay + 0.012, az - 0.008)], (1, 0, 0), r=0.0038,
          h=0.008, mat="copper", asm=AL)
    accessory_mount(AL, "eng_alternator", 1, ALT_PIV, ALT_EAR, (0.080, 0.950), XF - 0.0002, -0.1385)
    _starter(E)


# ---------------------------------------------------------------------------
# flywheel
# ---------------------------------------------------------------------------
def _flywheel(E):
    x0 = S.X_ENGINE_REAR + 0.005
    FW = Asm("eng_flywheel", "Flywheel and ring gear", G, parent=E, out=(1, 0, 0), info={
        "Ring Gear": "for the starter pinion",
        "Fixing": "bolted to the crankshaft flange",
        "Face": "friction surface for the clutch",
    })
    xlathe("eng_flywheel_disc", [(0.022, 0.0), (0.062, 0.0), (0.066, 0.006), (0.128, 0.006),
                                 (0.134, 0.0), (0.158, 0.0), (0.158, 0.016), (0.154, 0.016),
                                 (0.154, 0.036), (0.132, 0.036), (0.130, 0.034), (0.074, 0.034),
                                 (0.070, 0.026), (0.022, 0.026)], x0, 0, ZC, seg=72, closed=True,
           mat="steel", asm=FW)
    lib.prism("eng_flywheel_ring_gear", gear(0, ZC, 0.1605, 0.1655, 110), "YZ", x0 + 0.001,
              x0 + 0.015, holes=[lib.circle2d(0, ZC, 0.1578, 72)], mat="steel_dark", asm=FW,
              bevel=0)
    lib.bolt_circle("eng_flywheel_bolts", (x0 + 0.026, 0, ZC), (1, 0, 0), 0.036, 6, 0.0078, 0.007,
                    mat="steel_dark", asm=FW)
    lib.ring("eng_flywheel_pilot_bearing", (x0 + 0.004, 0, ZC), (x0 + 0.018, 0, ZC), 0.022, 0.009,
             mat="eng_bearing", asm=FW, seg=28)


# ---------------------------------------------------------------------------
# front engine mountings
# ---------------------------------------------------------------------------
def _mounts(E):
    MT = Asm("eng_mounts", "Front engine mountings", G, parent=E, out=(0, 0, -1), info={
        "Consists Of": "arm on each side of the block, rubber cushion",
        "Left Cushion": "stands on top of the frame rail",
        "Right Cushion": "on a bracket inside the frame rail",
    })
    for sn, sy, yb, P in (("L", -1, 0.118, MOUNT_L), ("R", 1, BULGE, MOUNT_R)):
        mx, my, mz = P[0] - spec.POWER_DX, sy * (P[1] - spec.Y_POWER), P[2]
        zb0 = 0.655 if sy < 0 else 0.690
        pr = [(yb, zb0), (yb, 0.742), (yb + 0.012, 0.742), (my - 0.025, mz + 0.068),
              (my + 0.035, mz + 0.060), (my + 0.035, mz + 0.046), (my - 0.035, mz + 0.046),
              (yb + 0.030, zb0)]
        br = [] if sy < 0 else [lib.prism("m", [(sy * y, z) for (y, z) in pr], "YZ", mx - 0.040, mx + 0.040,
                        mat="cast_iron", bevel=0.004)]
        for dx in (-0.036, 0.036) if sy > 0 else ():
            br.append(lib.prism("m", [(sy * (yb + 0.012), 0.742), (sy * (my - 0.025), mz + 0.068),
                                      (sy * (my - 0.025), mz + 0.079), (sy * (yb + 0.012), 0.752)],
                                "YZ", mx + dx - 0.004, mx + dx + 0.004, mat="cast_iron",
                                bevel=0.0015))
        if sy < 0:                                      # left: flat and low, it passes under the air pump
            zt = mz + 0.060
            br = [lib.prism("m", [(sy * yb, zb0), (sy * yb, zt + 0.002), (sy * (my - 0.030), zt), (sy * (my + 0.035), zt), (sy * (my + 0.035), mz + 0.046),
                                  (sy * (my - 0.040), mz + 0.046), (sy * (yb + 0.030), zb0)], "YZ", mx - 0.002, mx + 0.044, mat="cast_iron", bevel=0.003),
                  lib.prism("m", lib.rect2d(mx - 0.032, mx + 0.044, sy * (my + 0.035), sy * (my - 0.034), 0.014), "XY", mz + 0.046, zt, mat="cast_iron", bevel=0.003),
                  lib.prism("m", [(sy * yb, zb0 - 0.010), (sy * yb, zt + 0.018), (sy * (yb + 0.010), zt + 0.018), (sy * (yb + 0.012), zb0 - 0.010)], "YZ", mx - 0.002, mx + 0.070,
                            mat="cast_iron", bevel=0.002)]
        J(f"eng_mount_{sn}_arm", br, MT)
        hexes(f"eng_mount_{sn}_bolts", [(mx + dx, sy * (yb + 0.0108), z) for dx, z in (((0.057, 0.660), (0.057, 0.715), (0.020, 0.7185)) if sy < 0 else
                                        ((-0.022, 0.705), (0.022, 0.705), (-0.022, 0.730), (0.022, 0.730)))], (0, sy, 0), r=0.0075, h=0.006,
              washer=0.010, asm=MT)
        zlathe(f"eng_mount_{sn}_rubber", [(0.006, 0.005), (0.026, 0.005), (0.030, 0.011),
                                          (0.030, 0.019), (0.025, 0.023), (0.030, 0.028),
                                          (0.030, 0.036), (0.026, 0.041), (0.006, 0.041)], mx,
               sy * my, mz, seg=28, closed=True, mat="rubber", asm=MT)
        pl = [lib.ring("m", (mx, sy * my, mz), (mx, sy * my, mz + 0.005), 0.031, 0.0055, mat="zinc",
                       seg=28),
              lib.ring("m", (mx, sy * my, mz + 0.041), (mx, sy * my, mz + 0.046), 0.031, 0.0055,
                       mat="zinc", seg=28),
              lib.cyl("m", (mx, sy * my, mz - 0.018), (mx, sy * my, mz + 0.076), 0.005,
                      mat="zinc", seg=10)]
        J(f"eng_mount_{sn}_plates", pl, MT)
        hexes(f"eng_mount_{sn}_nut", [(mx, sy * my, mz + 0.062)], (0, 0, 1), r=0.009, h=0.008,
              washer=0.011, mat="zinc", asm=MT)


# ---------------------------------------------------------------------------
def build():
    n0 = len(lib.ASSEMBLIES)
    E = Asm("eng_engine", "Toyota 2F engine", G, out=(0, 0, 1), info={
        "Type": "4,230 cm³ inline six, petrol",
        "Bore × Stroke": "94 × 101.6 mm",
        "Valve Gear": "overhead valves, pushrods",
        "Compression": "7.8 : 1",
    })
    _block(E)
    _crank(E)
    _pistons(E)
    _valve_train_low(E)
    _timing(E)
    _oil(E)
    _head(E)
    _valve_cover(E)
    _plugs_side_cover(E)
    _cooling(E)
    _manifolds(E)
    _carb(E)
    _fuel(E)
    _distributor(E)
    _stove(E)
    _emission(E)
    _vacuum(E)
    _electrics(E)
    _flywheel(E)
    _mounts(E)
    # engine frame -> world
    M = Matrix.Translation((spec.POWER_DX, spec.Y_POWER, 0.0))
    done = set()
    for a in lib.ASSEMBLIES[n0:]:
        for ob in a.parts:
            if ob.data.name not in done:
                done.add(ob.data.name)
                ob.data.transform(M)
