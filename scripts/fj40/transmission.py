"""Driveline of the Toyota Land Cruiser FJ40 (US, 1977): bell housing with the clutch, H42
four-speed gearbox, one-piece two-speed transfer case with vacuum front-drive engagement and the
drum parking brake on its rear output, both levers and both propeller shafts.

Sources: Toyota parts catalogue FJ40LV-KCJA 1977, diagrams 3101, 3105, 3302, 3304, 3305, 3307,
3312, 3601, 3609, 3610, 3611, 3612, 3613, 3701, 4601; photos of a H42 and its transfer case from a
1976 FJ40 taken apart (IH8MUD thread 758634) and underside photos of a 1978 car. Which assembly
was checked against what: research/fj40_audit_transmission.md.

Layout (metres). Clutch, gearbox, transfer case, brake and levers are drawn in the UNIT's frame, gearbox
axis at Y = 0, and build() moves them by S.Y_POWER (45 mm to the left). Propshafts, speedometer cable and
vacuum pipes are drawn in the car's frame. Exported points (OUT_*, HB_END, *_PIVOT, SLAVE_PORT,
SPEEDO_HOLE) are in the CAR's frame: do not move them again. In the unit's frame:
    gearbox main axis   : X, at Y = 0, Z = S.Z_CRANK (0.66)
    countershaft        : 82 mm below the main axis
    transfer output axis: X, at Y = 0.190 (to the RIGHT), Z = 0.517: 143 mm below the gearbox axis.
                          Camera pose fitted to a rear photo of the 1976 unit (six-hole flange, input
                          bearing race, shaft tips, output flange, both cover planes; 0.7 px rms),
                          confirmed on a second, nearly square photo. 'Below' is measured square to the
                          gearbox top cover, scale from the 72 mm input bearing / the 190 mm offset.
    transfer idler      : solved from equal centre distances; photo fit (0.067, 0.551)
    transfer top cover  : leans 15.6 degrees down to the right (same fit)
    gearbox top cover   : joint 73 mm, upper face 110 mm above the main axis (same fit)
Casings are real shells (their open ends are closed by the neighbouring casting), the gear
trains sit inside them as separate objects and every shaft leaves through a real bore.

DEVIATIONS FROM spec.py (this file is the only user of those points):
  P_TRANSFER_OUT_F : the front flange really sits half way along the gearbox, not at its rear end:
                     OUT_F = (0.890, 0.145, 0.517) in the car, not X 1.083
  P_TRANSFER_OUT_R : OUT_R = (1.413, 0.145, 0.517) in the car
  X_TRANSFER_REAR  : the case ends at X_TC = 1.285; behind it stands the long rear retainer
  P_TRANSFER_LEVER : same X and Z, the pivot stands 16 mm further right, on the cover

  propshaft ends   : the pinion flanges come from axles.py (P_PINION_*, Y_DIFF), not from spec.py

Interfaces this module takes from others (read when building, so they follow):
  interior.SPEEDO_CABLE_END : threaded stub on the back of the speedometer
  ancillaries.BOOST_Y       : the booster hose, where the front-drive vacuum is tapped

Interfaces other modules build on (do not move without telling them):
  speedo cable  : SPEEDO_HOLE: grommet in the firewall, hole of r 0.0100 at (Y, Z) (body.py)
  clutch hose   : threaded inlet port on top of the slave cylinder, mouth at SLAVE_PORT,
                  the hose arrives from above (ancillaries.py). The slave is on the RIGHT.
  handbrake     : HB_END / HB_DIR below: the outer cable ends in the brake backing plate, low on the
                  LEFT of the output (photo). The inner cable from there on belongs to this module.
  engine mounts : two wings bolted to the bell housing. MOUNT_L: hole in a pad welded on the top of the
                  LEFT rail (chassis.MOUNT_R_L, Z 0.520), the lower insulator stands on it. MOUNT_R: hole (r 0.0170) of the L bracket inside the RIGHT rail,
                  upper face of its 6 mm plate (chassis.py). S.P_ENGINE_MOUNT_R is no longer used here.
  pinion flanges: square, four holes at +-0.031, face square to the line from the axle centre
                  to axles.P_PINION_*; the propshaft flange yokes copy that.
"""
import math
import bmesh
from mathutils import Vector, Matrix

from carkit import lib, mats
from carkit.lib import Asm
from . import spec as S

mats.PALETTE.setdefault("trn_gear", dict(color=(0.47, 0.46, 0.44), metallic=1.0, roughness=0.27))
mats.PALETTE.setdefault("trn_iron", dict(color=(0.150, 0.150, 0.152), metallic=0.75, roughness=0.55,
                                         bump=(0.16, 420)))
mats.PALETTE.setdefault("trn_alu", dict(color=(0.44, 0.44, 0.43), metallic=0.85, roughness=0.46,
                                        bump=(0.10, 480)))
mats.PALETTE.setdefault("trn_black", dict(color=(0.022, 0.022, 0.023), metallic=0.0, roughness=0.42,
                                          bump=(0.10, 420)))
mats.PALETTE.setdefault("trn_shoe", dict(color=(0.20, 0.145, 0.075), metallic=0.6, roughness=0.45))
mats.PALETTE.setdefault("trn_lining", dict(color=(0.10, 0.085, 0.07), roughness=0.92,
                                           bump=(0.3, 500)))
mats.PALETTE.setdefault("trn_friction", dict(color=(0.21, 0.16, 0.11), roughness=0.9,
                                             bump=(0.3, 600)))

GRP = "powertrain"
IRON, ALU, ST, STD, BRG, GEAR = "trn_iron", "trn_alu", "steel", "steel_dark", "steel_brushed", "trn_gear"
BLK = "trn_black"
AX = (1.0, 0.0, 0.0)

D = S.POWER_DX                 # the clutch is built at the old stations, then moved by this
ZC = S.Z_CRANK                 # main (input) axis height
ZL = ZC - 0.082                # countershaft axis height
X0, XB, XG = S.X_ENGINE_REAR, S.X_BELLHOUSING_REAR, S.X_GEARBOX_REAR
X_TC = 1.285                   # rear face of the transfer case itself
YP = S.Y_POWER                 # the unit stands this far to the side: everything is built about Y = 0, then moved (build)
YO, ZO = 0.190, 0.517          # transfer output axis in the unit's own frame
OUT_F = (0.890, YO + YP, ZO)   # CAR frame: front output flange face (faces forward)
OUT_R = (1.413, YO + YP, ZO)   # CAR frame: rear output, face of the brake drum

# H42 gear-train stations along X ---------------------------------------------------
X_IN = (0.770, 0.802)          # input (constant-mesh) gear; 4th is direct drive
XS34 = 0.830                   # 3rd/4th synchro centre
X_3 = (0.858, 0.890)
X_2 = (0.898, 0.934)
XS12 = 0.967
X_1 = (1.000, 1.040)
X_RT = (0.9475, 0.9660)        # reverse teeth on the 1st/2nd sleeve
X_R = (0.9690, 0.9845)         # reverse pinion of the countershaft, idler in neutral
Z_CM, Z_3, Z_2, Z_1 = (23, 36), (28, 31), (35, 24), (41, 18)     # mainshaft line, countershaft
Z_REV = (38, 14, 17)           # sleeve, countershaft, idler
# 36/23 x 41/18 = 3.57, x 35/24 = 2.28, x 28/31 = 1.41, 1.00; reverse 36/23 x 38/14 = 4.25
# (published 3.555 / 2.292 / 1.410 / 1.000 / 4.271; the tooth counts themselves are NOT sourced)
M_G = 0.164 / 59               # transverse module of the forward pairs
M_R = 0.003                    # reverse train (spur)
HX = 0.40                      # helix angle, rad

Z_CV, Z_RT = 0.733, 0.770      # top cover: joint with the case, joint with the lever retainer (photo: +73, +110 mm)
Z_RAIL = 0.754                 # shift rails in the top cover (their plugs on the photo: +92..96 mm)
Y_RAILS = (-0.038, 0.0, 0.038)  # reverse, 1st/2nd, 3rd/4th

# transfer case ----------------------------------------------------------------------
Y_TC, Z_TC = 0.062, 0.664      # a point on the plane of the top cover ...
TILT = 15.6                    # ... which leans down to the right by this angle (photo)
X_TWALL = (XG, XG + 0.012)     # front wall
X_PTO = (1.102, 1.124)         # gear for the power take-off, on the mainshaft
X_THIGH = (1.130, 1.164)
X_THUB = 1.184
X_TLOW = (1.204, 1.242)
TC_A = 0.128                   # centre distance input-idler and idler-output
TZ = (31, 52, 35, 41)          # input = high (31: published for 4/75-7/80), idler, idler small, low
TC_M1 = 2 * TC_A / (TZ[0] + TZ[1])       # 1.00
TC_M2 = 2 * TC_A / (TZ[2] + TZ[3])       # 52/31 x 41/35 = 1.965 (published 1.96; only the 31 is sourced)
TC_HX = 0.30
R_RL = (0.177, 0.633)          # high/low shift rail, in the frame of the top cover before it is leaned
A_FD = math.radians(20)        # the vacuum actuator sits up and outboard of the front housing
R_FD = (YO + 0.090 * math.cos(A_FD), ZO + 0.090 * math.sin(A_FD))   # front-drive shift rail
ACT_D = (0.281, 0.606)         # axis of the diaphragm: above the shift shaft, under the floor sheet, inside the rail
XF_S = 1.066                   # front-drive sleeve

# handbrake cable: end of the outer cable in the backing plate (low, on the left), its direction
X_BP = 1.341                   # front face of the backing plate
HB_L = (X_BP - 0.004, YO - 0.066, ZO - 0.034)         # in the unit's frame
HB_END = (HB_L[0], HB_L[1] + YP, HB_L[2])            # CAR frame, for interior.py
HB_DIR = (0.52, 0.83, 0.20)
SPEEDO_HOLE = (-0.310, 1.120)  # CAR frame: where the speedometer cable goes through the firewall (y, z)
# CAR frame: pivots of the two levers, mouth of the clutch slave cylinder's hose port
GEAR_PIVOT = (S.P_GEAR_LEVER[0], S.P_GEAR_LEVER[1] + YP, S.P_GEAR_LEVER[2])
TRANSFER_PIVOT = (S.P_TRANSFER_LEVER[0], S.P_TRANSFER_LEVER[1] + 0.016 + YP, S.P_TRANSFER_LEVER[2])
MOUNT_L = (0.640, -0.335, 0.520)   # rear engine mounting: centre of the hole in the pad on top of the left rail (chassis.MOUNT_R_L)
MOUNT_R = (0.640, 0.245, 0.520)    # ... and on the L bracket of the right rail
Y_WF = 0.180                       # pads of the bell housing for the two wings, from the unit's axis
SLAVE_PORT = (0.639, 0.198 + YP, 0.679)


def _tp(y, z):
    """Cover frame (drawn level at Z_TC) -> world."""
    c, s = math.cos(math.radians(TILT)), math.sin(math.radians(TILT))
    u, h = y - Y_TC, z - Z_TC
    return (Y_TC + u * c + h * s, Z_TC - u * s + h * c)


def _top(ob):
    return _rotx(ob, -TILT, Y_TC, Z_TC)


R_RANGE = _tp(*R_RL)
R_IC, R_OC = 0.091, 0.080                            # casting round the idler and round the output gears


def _ti():
    """Idler axis: same centre distance to the input and to the output, the lower solution."""
    return min(circ_x((0.0, ZC), TC_A, (YO, ZO), TC_A), key=lambda p: p[1])


def _tc_outline(off=0.0):
    """Transfer case seen from behind (Y, Z), after the photo fit: block behind the gearbox, slanting
    left flank for the power take-off cover, round belly about idler and output, leaning top."""
    iy, iz = _ti()
    d = math.hypot(SL_B[0] - iy, SL_B[1] - iz)                      # tangent from the foot of the flank
    t0 = math.atan2(SL_B[1] - iz, SL_B[0] - iy) + math.acos(min(1.0, R_IC / d))
    t1 = math.atan2(ZO - iz, YO - iy) - math.acos((R_IC - R_OC) / math.hypot(YO - iy, ZO - iz))
    g = lambda t: math.degrees(t) % 360
    zt = lambda y: Z_TC - (y - Y_TC) * math.tan(math.radians(TILT))
    p = [(-0.085, 0.722, 0.020), (-0.088, 0.701, 0.008), (*SL_A, 0.012), (*SL_B, 0.012)]
    p += [(*q, 0) for q in lib.arc2d(iy, iz, R_IC, g(t0), g(t1), 14)]
    p += [(*q, 0) for q in lib.arc2d(YO, ZO, R_OC, g(t1), 360, 22)]
    p += [(YO + R_OC, zt(YO + R_OC), 0.012), (0.079, zt(0.079), 0.005), (0.079, 0.722, 0.018)]
    p = lib.fillet2d(p, 0.01, 5)
    return offset_poly(_clean(p), off) if off else p


def _clean(p, eps=2e-4):
    out = [p[0][:2]]
    for q in p[1:]:
        if math.hypot(q[0] - out[-1][0], q[1] - out[-1][1]) > eps:
            out.append(q[:2])
    if math.hypot(out[0][0] - out[-1][0], out[0][1] - out[-1][1]) < eps:
        out.pop()
    return out


SL_A, SL_B = (-0.1055, 0.686), (-0.0495, 0.562)      # the slanting flank (photo fit)


def _slant(x):
    """Frame on the slanting flank: local x along the car, y up the flank, z out of it."""
    d = Vector((0, SL_B[0] - SL_A[0], SL_B[1] - SL_A[1])).normalized()
    n = Vector((0, d.z, -d.y))
    c = (Vector((x, *SL_A)) + Vector((x, *SL_B))) / 2
    return _frame(c, n, AX)


def hull(circles, n=40):
    """Convex outline round circles (y, z, r)."""
    pts = sorted({(round(y + r * math.cos(2 * math.pi * k / n), 6),
                   round(z + r * math.sin(2 * math.pi * k / n), 6))
                  for y, z, r in circles for k in range(n)})

    def half(ps):
        h = []
        for p in ps:
            while len(h) > 1 and ((h[-1][0] - h[-2][0]) * (p[1] - h[-2][1])
                                  - (h[-1][1] - h[-2][1]) * (p[0] - h[-2][0])) <= 1e-12:
                h.pop()
            h.append(p)
        return h[:-1]
    return half(pts) + half(pts[::-1])


def lobed(y, z, r, n, dr, w=0.30, phase=0.0, seg=144):
    """Round flange outline with n ears of height dr (half width w rad)."""
    out = []
    for k in range(seg):
        a = 2 * math.pi * k / seg
        t = ((a - phase) * n / (2 * math.pi) + 0.5) % 1.0 - 0.5
        u = abs(t) * 2 * math.pi / n / w
        e = 0.5 + 0.5 * math.cos(math.pi * min(u, 1.0))
        out.append((y + (r + dr * e) * math.cos(a), z + (r + dr * e) * math.sin(a)))
    return out


def _move(a0, dx, dy=0.0):
    """Shift the meshes of every assembly registered since index a0."""
    done = set()
    for a in lib.ASSEMBLIES[a0:]:
        for o in a.parts:
            if o.name not in done:
                done.add(o.name)
                o.data.transform(Matrix.Translation((dx, dy, 0)))


# ======================================================================================
# generic helpers
# ======================================================================================
def _area(p):
    n = len(p)
    return 0.5 * sum(p[i][0] * p[(i + 1) % n][1] - p[(i + 1) % n][0] * p[i][1] for i in range(n))


def offset_poly(pts, d):
    """Offset a simple polygon outward (d > 0) or inward (d < 0), mitred corners."""
    n = len(pts)
    s = 1.0 if _area(pts) > 0 else -1.0
    lines = []
    for i in range(n):
        ax, ay = pts[i][:2]
        bx, by = pts[(i + 1) % n][:2]
        ex, ey = bx - ax, by - ay
        ln = math.hypot(ex, ey)
        ex, ey = ex / ln, ey / ln
        nx, ny = ey * s, -ex * s
        lines.append((ax + nx * d, ay + ny * d, ex, ey))
    out = []
    for i in range(n):
        x1, y1, dx1, dy1 = lines[i - 1]
        x2, y2, dx2, dy2 = lines[i]
        den = dx1 * dy2 - dy1 * dx2
        if abs(den) < 1e-9:
            out.append((x2, y2))
            continue
        t = ((x2 - x1) * dy2 - (y2 - y1) * dx2) / den
        out.append((x1 + dx1 * t, y1 + dy1 * t))
    return out


def prof(corners, off=0.0, r=0.018, n=6):
    """Filleted casing outline, optionally offset."""
    p = offset_poly(corners, off) if abs(off) > 1e-9 else [c[:2] for c in corners]
    return lib.fillet2d(p, max(r + off, 0.004), n)


def circ(y, z, r, n=32):
    return lib.circle2d(y, z, r, n)


def sec(cy, cz, r, p=2.0, n=48, rz=None):
    """Super-ellipse section (p=2 circle, larger p = squarer)."""
    rz = rz or r
    out = []
    for k in range(n):
        a = 2 * math.pi * k / n
        c, s = math.cos(a), math.sin(a)
        f = (abs(c) ** p + abs(s) ** p) ** (-1.0 / p)
        out.append((cy + r * f * c, cz + rz * f * s))
    return out


def xlathe(name, pr, y=0.0, z=ZC, seg=48, **kw):
    """Lathe about an X axis; profile = (radius, world X)."""
    return lib.lathe(name, pr, origin=(0, y, z), axis=AX, seg=seg, **kw)


def xring(name, xa, xb, ro, ri, y=0.0, z=ZC, seg=40, **kw):
    return lib.ring(name, (min(xa, xb), y, z), (max(xa, xb), y, z), ro, ri, seg=seg, **kw)


def shaft(name, steps, y=0.0, z=ZC, ch=0.0008, seg=32, **kw):
    """Stepped solid shaft. steps = [(x0, x1, r), ...] in order."""
    pr = [(0.0, steps[0][0])]
    for x0, x1, r in steps:
        pr += [(r - ch, x0), (r, x0 + ch), (r, x1 - ch), (r - ch, x1)]
    pr.append((0.0, steps[-1][1]))
    return xlathe(name, pr, y, z, seg=seg, **kw)


def _tf(ob, M):
    ob.data.transform(M)
    return ob


def _rotx(ob, deg, y=0.0, z=ZC):
    M = (Matrix.Translation((0, y, z)) @ Matrix.Rotation(math.radians(deg), 4, "X")
         @ Matrix.Translation((0, -y, -z)))
    return _tf(ob, M)


def _frame(C, zdir, xdir):
    z = Vector(zdir).normalized()
    x = Vector(xdir)
    x = (x - z * x.dot(z)).normalized()
    y = z.cross(x)
    M = Matrix((x, y, z)).transposed().to_4x4()
    M.translation = Vector(C)
    return M


def bolts(name, pts, axis, r=0.006, h=0.006, washer=True, mat="zinc", asm=None):
    """Hex heads (with washers) at arbitrary points, one object."""
    q = Vector((0, 0, 1)).rotation_difference(Vector(axis).normalized()).to_matrix().to_4x4()
    bm = bmesh.new()
    for i, p in enumerate(pts):
        M = Matrix.Translation(Vector(p)) @ q @ Matrix.Rotation(0.5 * i, 4, "Z")
        res = bmesh.ops.create_cone(bm, cap_ends=True, segments=6, radius1=r, radius2=r, depth=h)
        bmesh.ops.transform(bm, matrix=M @ Matrix.Translation((0, 0, h / 2)), verts=res["verts"])
        if washer:
            res = bmesh.ops.create_cone(bm, cap_ends=True, segments=14, radius1=r * 1.45,
                                        radius2=r * 1.45, depth=h * 0.3)
            bmesh.ops.transform(bm, matrix=M @ Matrix.Translation((0, 0, h * 0.15)),
                                verts=res["verts"])
    return lib.obj_from_bm(name, bm, mat=mat, asm=asm, smooth=None)


def ring_pts(x, y, z, r, n, phase=0.0):
    """n points on a circle in the YZ plane."""
    return [(x, y + r * math.cos(phase + 2 * math.pi * k / n),
             z + r * math.sin(phase + 2 * math.pi * k / n)) for k in range(n)]


def rib_x(name, x0, x1, y, z, ny, nz, h=0.007, t=0.006, **kw):
    """Straight rib along X standing on a casing face at (y, z) with outward normal (ny, nz)."""
    ln = math.hypot(ny, nz)
    ny, nz = ny / ln, nz / ln
    ty, tz = -nz, ny
    by, bz = y - ny * 0.003, z - nz * 0.003
    hh = h + 0.003
    pts = [(by - ty * t / 2, bz - tz * t / 2), (by + ty * t / 2, bz + tz * t / 2),
           (by + ty * t / 2 + ny * hh, bz + tz * t / 2 + nz * hh),
           (by - ty * t / 2 + ny * hh, bz - tz * t / 2 + nz * hh)]
    kw.setdefault("bevel", 0.0015)
    return lib.prism(name, pts, "YZ", x0, x1, **kw)


def weld(ob, d=2e-6):
    """Merge the doubled vertices a boolean can leave along a seam."""
    bm = bmesh.new()
    bm.from_mesh(ob.data)
    bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=d)
    bm.to_mesh(ob.data)
    bm.free()
    return ob


def circ_x(c1, r1, c2, r2):
    """Both intersection points of two circles in a plane."""
    c1, c2 = Vector(c1), Vector(c2)
    d = (c2 - c1).length
    a = (r1 * r1 - r2 * r2 + d * d) / (2 * d)
    h = math.sqrt(max(r1 * r1 - a * a, 0.0))
    u = (c2 - c1) / d
    p = c1 + u * a
    n = Vector((-u.y, u.x))
    return tuple(p + n * h), tuple(p - n * h)


def bar_eye(name, p0, p1, w, y0, y1, hole=0.0, **kw):
    """Flat bar in an XZ plane between two points with round ends (and a hole at p1)."""
    a, b = Vector((p0[0], p0[1])), Vector((p1[0], p1[1]))
    d = (b - a).normalized()
    ang = math.degrees(math.atan2(d.y, d.x))
    pts = lib.arc2d(b.x, b.y, w, ang - 90, ang + 90, 8) + lib.arc2d(a.x, a.y, w, ang + 90,
                                                                    ang + 270, 8)
    holes = [lib.circle2d(b.x, b.y, hole, 14)] if hole > 0 else []
    kw.setdefault("bevel", 0.0008)
    return lib.prism(name, pts, "XZ", y0, y1, holes=holes, **kw)


# ======================================================================================
# gears, splines, bearings
# ======================================================================================
def toothed(name, origin, axis, w, zt, rr, ra, r_in=0.0, rp=None, helix=0.0, phase=0.0,
            taper=1.0, square=False, slices=None, **kw):
    """Toothed ring (gear rim, spline, dog teeth) along `axis` from `origin`, width w.

    zt teeth, root radius rr, tip radius ra, bore r_in (0 = solid). helix in radians,
    phase in tooth pitches, taper = radius scale at the far end.
    """
    rp = rp or (rr + ra) / 2
    tau = 2 * math.pi / zt
    if square:
        pf = [(-0.29, rr), (-0.24, ra), (0.24, ra), (0.29, rr)]
    else:
        pf = [(-0.335, rr), (-0.25, rp), (-0.12, ra), (0.12, ra), (0.25, rp), (0.335, rr)]
    if slices is None:
        slices = 4 if abs(helix) > 1e-6 else (2 if taper != 1.0 else 1)
    bm = bmesh.new()
    rings = []
    for k in range(slices + 1):
        t = k / slices
        zz = w * t
        sc = 1.0 + (taper - 1.0) * t
        tw = math.tan(helix) * (zz - w / 2) / rp
        ring = []
        for i in range(zt):
            for f, r in pf:
                a = (i + f + phase) * tau + tw
                ring.append(bm.verts.new((r * sc * math.cos(a), r * sc * math.sin(a), zz)))
        rings.append(ring)
    n = len(rings[0])
    for A, B in zip(rings[:-1], rings[1:]):
        for j in range(n):
            j2 = (j + 1) % n
            bm.faces.new((A[j], A[j2], B[j2], B[j]))
    inner = []
    for ring, sc in ((rings[0], 1.0), (rings[-1], taper)):
        if r_in > 0:
            inn = []
            for v in ring:
                ln = math.hypot(v.co.x, v.co.y)
                inn.append(bm.verts.new((v.co.x / ln * r_in * sc, v.co.y / ln * r_in * sc, v.co.z)))
            for j in range(n):
                j2 = (j + 1) % n
                bm.faces.new((ring[j], ring[j2], inn[j2], inn[j]))
            inner.append(inn)
        else:
            bm.faces.new(ring)
    if r_in > 0:
        A, B = inner
        for j in range(n):
            j2 = (j + 1) % n
            bm.faces.new((A[j], A[j2], B[j2], B[j]))
    bm.transform(lib._axis_matrix(origin, axis))
    kw.setdefault("smooth", 35)
    return lib.obj_from_bm(name, bm, **kw)


def _ang(dy, dz):
    """Local angle (frame of an X-axis lathe/gear) of a world YZ direction."""
    return math.atan2(dy, -dz)


def mesh_phase(z1, ph1, c1, z2, c2):
    """Phase for gear 2 (z2 teeth at c2) so that it meshes with gear 1 (z1, ph1, at c1)."""
    th = _ang(c2[0] - c1[0], c2[1] - c1[1])
    t1, t2 = 2 * math.pi / z1, 2 * math.pi / z2
    d = (th / t1 - ph1) % 1.0
    return ((th + math.pi) / t2 + d - 0.5) % 1.0


def gear(name, x0, x1, y, z, zt, m, helix=0.0, bore=0.012, phase=0.0, mat=GEAR, asm=None,
         recess=0.0022, hub_r=None):
    """Spur / helical gear on an X axis. Pitch radius = zt * m / 2."""
    rp = zt * m / 2
    rr, ra = rp - 1.15 * m, rp + 0.9 * m
    r_web = rr - 0.8 * m
    if r_web - bore < 0.014:
        return toothed(name, (x0, y, z), AX, x1 - x0, zt, rr, ra, r_in=bore, rp=rp,
                       helix=helix, phase=phase, mat=mat, asm=asm)
    rim = toothed(name + "_t", (x0, y, z), AX, x1 - x0, zt, rr, ra, r_in=r_web, rp=rp,
                  helix=helix, phase=phase, mat=mat)
    hub_r = hub_r or bore + 0.007
    pr = [(r_web + 0.0004, x0 + 0.0002), (r_web - 0.0025, x0 + recess),
          (hub_r + 0.0025, x0 + recess), (hub_r, x0), (bore, x0), (bore, x1), (hub_r, x1),
          (hub_r + 0.0025, x1 - recess), (r_web - 0.0025, x1 - recess),
          (r_web + 0.0004, x1 - 0.0002)]
    body = xlathe(name + "_b", pr, y, z, closed=True, seg=48, mat=mat)
    return lib.join(name, [rim, body], asm=asm)


def dog_teeth(name, x0, x1, r, r_in, y=0.0, z=ZC, pitch=0.0042, **kw):
    """Ring of small square clutch (dog) teeth / splines."""
    zt = max(8, int(2 * math.pi * r / pitch))
    kw.setdefault("mat", GEAR)
    return toothed(name, (min(x0, x1), y, z), AX, abs(x1 - x0), zt, r - 0.0022, r, r_in=r_in,
                   square=True, **kw)


def speed_gear(name, xr, zt, m, helix, bore, side, r_dog, asm, phase=0.0, y=0.0, z=ZC):
    """Free-running speed gear with its dog-tooth ring and synchro cone on `side` (+1 / -1)."""
    x0, x1 = xr
    g = gear(name + "_g", x0, x1, y, z, zt, m, helix=helix, bore=bore, phase=phase)
    xe = x1 if side > 0 else x0
    d0, d1, c1 = xe + side * 0.0015, xe + side * 0.0085, xe + side * 0.0145
    dog = dog_teeth(name + "_dog", d0, d1, r_dog, bore, y, z)
    neck = xring(name + "_neck", xe - side * 0.001, d0 + side * 0.001, r_dog - 0.0035, bore, y, z,
                 mat=GEAR)
    xa, xb = (d1, c1) if side > 0 else (c1, d1)
    ra_, rb_ = (r_dog - 0.0062, r_dog - 0.0085) if side > 0 else (r_dog - 0.0085, r_dog - 0.0062)
    cone = xlathe(name + "_cone", [(bore, xa), (ra_, xa), (rb_, xb), (bore, xb)], y, z, closed=True,
                  seg=40, mat=GEAR)
    return lib.join(name, [g, dog, neck, cone], asm=asm)


def synchro(key, label, parent, xc, r_hub, r_shaft, out):
    """Synchro unit: splined hub, sliding sleeve with fork groove, two brass baulk rings."""
    a = Asm(key, label, GRP, parent=parent, out=out)
    zt = max(8, int(2 * math.pi * r_hub / 0.0042))
    toothed(key + "_hub", (xc - 0.009, 0, ZC), AX, 0.018, zt, r_hub - 0.0022, r_hub,
            r_in=r_shaft, square=True, mat=ST, asm=a)
    ro = r_hub + 0.010
    sl = [(r_hub + 0.0002, xc - 0.014), (ro - 0.001, xc - 0.014), (ro, xc - 0.013),
          (ro, xc - 0.0045), (ro - 0.0045, xc - 0.0045), (ro - 0.0045, xc + 0.0045),
          (ro, xc + 0.0045), (ro, xc + 0.013), (ro - 0.001, xc + 0.014), (r_hub + 0.0002, xc + 0.014)]
    xlathe(key + "_sleeve", sl, closed=True, seg=56, mat=GEAR, asm=a)
    for s, nm in ((-1, "a"), (1, "b")):
        xa = xc + s * 0.0095
        xb = xc + s * 0.0155
        toothed(key + "_baulk_" + nm, (min(xa, xb), 0, ZC), AX, 0.006, zt, r_hub - 0.0022, r_hub,
                r_in=r_hub - 0.0072, square=True, mat="brass", asm=a)
    return a


def bearing(name, x0, x1, y, z, ro, ri, roller=False, asm=None, origin=None, axis=AX):
    """Rolling bearing: two races, rolling elements and a cage, one object."""
    w = abs(x1 - x0)
    o = origin or (min(x0, x1), y, z)
    t = (ro - ri) * 0.27
    outer = lib.lathe(name + "_o", [(ro - t, 0), (ro, 0), (ro, w), (ro - t, w)], origin=o,
                      axis=axis, seg=40, closed=True, mat=BRG)
    inner = lib.lathe(name + "_i", [(ri, 0), (ri + t, 0), (ri + t, w), (ri, w)], origin=o,
                      axis=axis, seg=40, closed=True, mat=BRG)
    rm = (ro + ri) / 2
    rb = (ro - ri) / 2 - t * 0.8
    n = max(7, int(2 * math.pi * rm / (2.7 * rb)))
    bm = bmesh.new()
    for k in range(n):
        a = 2 * math.pi * k / n
        if roller:
            res = bmesh.ops.create_cone(bm, cap_ends=True, segments=10, radius1=rb, radius2=rb,
                                        depth=w * 0.74)
        else:
            res = bmesh.ops.create_uvsphere(bm, u_segments=10, v_segments=6, radius=rb)
        bmesh.ops.transform(bm, matrix=Matrix.Translation((rm * math.cos(a), rm * math.sin(a),
                                                           w / 2)), verts=res["verts"])
    bm.transform(lib._axis_matrix(o, axis))
    balls = lib.obj_from_bm(name + "_b", bm, mat=ST)
    cage = lib.lathe(name + "_c", [(rm - 0.0007, w * 0.22), (rm + 0.0007, w * 0.22),
                                   (rm + 0.0007, w * 0.78), (rm - 0.0007, w * 0.78)], origin=o,
                     axis=axis, seg=40, closed=True, mat="brass")
    return lib.join(name, [outer, inner, balls, cage], asm=asm)


def fork(name, xc, r_s, rail, c=(0.0, ZC), span=75, t=0.007, asm=None, hub=0.013):
    """Selector fork: arc riding in a sleeve groove (radius r_s) hung from a rail at `rail`."""
    cy, cz = c
    d = Vector((rail[0] - cy, rail[1] - cz))
    d.normalize()
    am = math.degrees(math.atan2(d.y, d.x))
    ro, ri = r_s + 0.006, r_s - 0.0035
    arc = lib.arc2d(cy, cz, ro, am - span, am + span, 22) + lib.arc2d(cy, cz, ri, am + span,
                                                                    am - span, 22)
    band = lib.prism(name + "_band", arc, "YZ", xc - t / 2, xc + t / 2, mat=ST, bevel=0.001)
    tv = Vector((-d.y, d.x))
    b = Vector((cy, cz)) + d * (ro - 0.004)
    rp_ = Vector(rail)
    wb = min(0.017, ro * 0.55)
    neck = lib.prism(name + "_neck", [tuple(b - tv * wb), tuple(b + tv * wb),
                                      tuple(rp_ + tv * 0.011), tuple(rp_ - tv * 0.011)],
                     "YZ", xc - t / 2, xc + t / 2, mat=ST, bevel=0.001)
    hb = xring(name + "_hub", xc - hub, xc + hub, 0.0112, 0.0072, rail[0], rail[1], seg=24,
               mat=ST)
    return lib.join(name, [band, neck, hb], asm=asm)




# ======================================================================================
# bell housing with the two rear engine mountings
# ======================================================================================
# four ears that bolt the gear case to the bell housing (y, z)
EARS = [(-0.104, 0.712), (0.104, 0.712), (-0.097, 0.566), (0.097, 0.566)]


def _bellhousing(gb):
    a = Asm("trn_bellhousing", "Bell housing", GRP, parent=gb, out=(-1, 0, 0), info={
        "Purpose": "encloses the flywheel and the clutch",
        "Also Carries": "the two rear engine mountings",
    })
    x0, x1 = X0, XB
    pr = [(0.190, x0), (0.190, x0 + 0.012), (0.181, x0 + 0.015), (0.181, 0.650), (0.173, 0.676),
          (0.152, 0.700), (0.122, 0.722), (0.107, 0.731), (0.107, 0.735), (0.097, 0.735),
          (0.097, 0.729), (0.114, 0.715), (0.145, 0.692), (0.166, 0.671), (0.173, 0.648), (0.173, x0)]
    bell = xlathe("bh_bell", pr, closed=True, seg=72, mat=IRON)
    # flange on the engine: round the flywheel, with a shoulder for the starter up on the left
    rear = lib.prism("bh_rear", hull([(0, ZC, 0.106), (0, ZL, 0.070)] + [(y, z, 0.015) for y, z in EARS]),
                     "YZ", 0.731, x1, holes=[offset_poly(_fr_outline(), 0.002)]
                     + [circ(y, z, 0.0072, 14) for y, z in EARS], mat=IRON, bevel=0.003)
    lib.boolean_cut(bell, [lib.box("bh_frame", 0.692, 0.731, 0.108, 0.159, ZC - 0.036, ZC + 0.036,
                                   bevel=0.0),
                           lib.box("bh_frame_l", 0.612, 0.680, -0.183, -0.168, ZC - 0.030, ZC + 0.030,
                                   bevel=0.0)], op="UNION")
    cut = [lib.box("cut_w", 0.698, 0.725, 0.085, 0.200, ZC - 0.030, ZC + 0.030, bevel=0.0),
           # inspection window on the left, open bottom in front (closed by the pressed pan)
           lib.box("cut_i", 0.620, 0.672, -0.200, -0.140, ZC - 0.022, ZC + 0.022, bevel=0.0),
           lib.box("cut_b", 0.573, 0.654, -0.125, 0.125, 0.400, 0.503, bevel=0.0)]
    cut.append(lib.prism("cut_r", offset_poly(_fr_outline(), 0.002), "YZ", 0.700, 0.750, bevel=0))
    lib.boolean_cut(bell, cut)
    # shoulder of the engine flange that backs the starter (LEFT side: photo from below, 1978)
    sh = lib.prism("bh_sh", hull([(-0.171, 0.706, 0.045), (-0.108, 0.757, 0.045), (-0.135, 0.655, 0.045)]), "YZ",
                   x0, x0 + 0.012, mat=IRON, bevel=0.002)
    lib.boolean_cut(sh, [lib.cyl("shc", (x0 - 0.01, 0, ZC), (x0 + 0.03, 0, ZC), 0.1735, seg=72)])
    obs = [bell, rear, sh]
    # cast ribs along the cone, to the four ears and on top
    fin = [(0.612, 0.176), (0.645, 0.176), (0.672, 0.169), (0.698, 0.148), (0.722, 0.116), (0.736, 0.100),
           (0.736, 0.114), (0.722, 0.1285), (0.700, 0.1575), (0.677, 0.1785), (0.651, 0.1858), (0.612, 0.1813)]
    top = [(0.612, 0.176), (0.645, 0.176), (0.672, 0.169), (0.676, 0.1715), (0.664, 0.1800), (0.651, 0.1858), (0.612, 0.1813)]
    for k, th in enumerate((27, 62, 90, 118, 153, 222, 318)):       # the top one ends in front of the firewall
        obs.append(_rotx(lib.prism(f"bh_fin{k}", [(x, ZC + r) for x, r in (top if th == 90 else fin)], "XZ", -0.0045, 0.0045,
                                   mat=IRON, bevel=0.003), th - 90))
    angs = [math.radians(v) for v in (15, 40, 66, 90, 114, 140, 200, 338)]
    for k, an in enumerate(angs):
        y, z = 0.1935 * math.cos(an), ZC + 0.1935 * math.sin(an)
        obs.append(lib.cyl(f"bh_boss{k}", (x0, y, z), (x0 + 0.016, y, z), 0.0115, seg=18, mat=IRON,
                           edge=0.001))
    # machined pads low on both flanks for the bolted wings of the rear engine mountings
    for s in (-1, 1):
        arc = [(s * 0.1725 * math.cos(t), ZC - 0.1725 * math.sin(t)) for t in
               [math.asin((ZC - 0.613 + 0.0900 * k / 8) / 0.1725) for k in range(9)]]
        obs.append(lib.prism(f"bh_wpad{s}", arc + [(s * Y_WF, 0.5230), (s * Y_WF, 0.6130)], "YZ", MOUNT_R[0] - 0.032,
                             MOUNT_R[0] + 0.032, mat=IRON, bevel=0.0015))
    # pad the clutch slave cylinder bolts to (right side, ahead of the fork window)
    obs.append(lib.prism("bh_slave_pad", lib.rect2d(0.614, 0.672, ZC - 0.042, ZC - 0.018, 0.008), "XZ",
                         0.168, 0.1833, mat=IRON, bevel=0.002))
    lib.join("bell_housing", obs, asm=a)
    bolts("bell_housing_bolts", [(x0 + 0.016, 0.1935 * math.cos(an), ZC + 0.1935 * math.sin(an))
                                 for an in angs], (1, 0, 0), r=0.0075, h=0.0065, asm=a)
    # small inspection cover with four louvres on the left side (31121)
    sl = [lib.rect2d(0.6265 + 0.0108 * k, 0.6325 + 0.0108 * k, ZC - 0.013, ZC + 0.013, 0.0028, 3)
          for k in range(4)]
    lib.prism("bell_housing_inspection_cover", lib.rect2d(0.613, 0.679, ZC - 0.029, ZC + 0.029, 0.006),
              "XZ", -0.1855, -0.1833, holes=sl, mat=BLK, bevel=0.0005, asm=a)
    bolts("bell_housing_inspection_cover_bolts", [(x, -0.1855, ZC + z) for x in (0.6175, 0.6745)
                                                  for z in (-0.022, 0.022)], (0, -1, 0), r=0.0038,
          h=0.0035, asm=a)

    # pressed lower cover under the flywheel: a trapezoidal pan with a cross of ribs --------------
    lc = Asm("trn_lower_cover", "Lower cover of the bell housing", GRP, parent=a, out=(0, 0, -1),
             info={"Purpose": "closes the open bottom under the flywheel"})

    def ringxy(xa, xb, wa, wb, z):
        return [(xa, -wa, z), (xb, -wb, z), (xb, wb, z), (xa, wa, z)]
    out = lib.loft("lc_out", [ringxy(x0 + 0.001, 0.653, 0.100, 0.092, 0.5025),
                              ringxy(x0 + 0.004, 0.646, 0.092, 0.080, 0.472)], mat=BLK, bevel=0.0025)
    lib.boolean_cut(out, [lib.loft("lc_in", [ringxy(x0 + 0.003, 0.651, 0.098, 0.090, 0.510),
                                             ringxy(x0 + 0.003, 0.651, 0.098, 0.090, 0.5025),
                                             ringxy(x0 + 0.006, 0.644, 0.090, 0.078, 0.474)]),
                          lib.box("lc_slot", 0.609, 0.625, -0.004, 0.004, 0.46, 0.48, bevel=0.0)])
    obs = [out]
    za = 0.4722
    for k, (p, q) in enumerate((((0.594, -0.080), (0.640, 0.066)), ((0.594, 0.080), (0.640, -0.066)),
                                ((0.593, -0.084), (0.593, 0.084)), ((0.641, -0.070), (0.641, 0.070)))):
        mid = [((p[0] + q[0]) / 2, (p[1] + q[1]) / 2)]
        for j, (u, v) in enumerate(((p, (mid[0][0] + (p[0] - mid[0][0]) * 0.22, mid[0][1] + (p[1] - mid[0][1]) * 0.22)),
                                    (q, (mid[0][0] + (q[0] - mid[0][0]) * 0.22, mid[0][1] + (q[1] - mid[0][1]) * 0.22)))
                                   if k < 2 else ((p, q),)):
            obs.append(lib.tube(f"lc_rib{k}{j}", [(*u, za), (*v, za)], 0.0030, seg=8, mat=BLK))
    fl = [(x0 + 0.001, -0.122), (0.653, -0.116), (0.653, -0.0905), (x0 + 0.001, -0.0985)]
    for s in (1, -1):
        obs.append(lib.prism(f"lc_fl{s}", [(x, s * y) for x, y in fl], "XY", 0.5008, 0.5028, mat=BLK,
                             bevel=0.0004))
    lib.join("bell_housing_lower_cover", obs, asm=lc)
    bolts("bell_housing_lower_cover_bolts", [(x, s * 0.108, 0.5008) for x in (0.598, 0.641)
                                             for s in (-1, 1)], (0, 0, -1), r=0.0052, h=0.0045, asm=lc)

    # rear engine mountings (catalogue, "Mounting"): two different wings bolted to the housing, each held by
    # two round insulators. Left 12321 goes over the top of the rail; right 12322 stands on the L bracket
    xm = MOUNT_R[0]
    for s, sn, nm, P in ((-1, "L", "left", MOUNT_L), (1, "R", "right", MOUNT_R)):
        m = Asm(f"trn_mount_{sn}", f"Rear engine mounting, {nm}", GRP, parent=a, out=(0, 0, 1) if s < 0 else (0, 0, -1),
                info={"Type": "two rubber insulators on a wing of the bell housing",
                      "Seats On": "top of the frame side rail" if s < 0 else "an L bracket of the frame side rail"})
        y, z0 = P[1] - YP, P[2]
        yf = s * (Y_WF + 0.010)
        w = [lib.prism(f"emw_f{sn}", lib.fillet2d([(xm - 0.032, 0.5235), (xm + 0.032, 0.5235), (xm + 0.032, 0.6125),
                                                   (xm - 0.032, 0.6125)], 0.009, 5),
                       "XZ", *sorted((s * Y_WF, yf)), mat=BLK, bevel=0.0015)]
        if s > 0:
            za, zb = z0 + 0.0230, z0 + 0.0320
            w.append(lib.prism("emw_a", hull([(xm, y, 0.0300), (xm - 0.020, yf + 0.006, 0.010), (xm + 0.020, yf + 0.006, 0.010)]),
                               "XY", za, zb, holes=[lib.circle2d(xm, y, 0.0075, 20)], mat=BLK, bevel=0.0020))
            w.append(lib.prism("emw_r", [(yf - 0.002, zb - 0.002), (yf - 0.002, 0.6080), (yf + 0.008, 0.6040), (y - 0.026, zb + 0.003),
                                         (y - 0.024, zb - 0.002)], "YZ", xm - 0.0045, xm + 0.0045, mat=BLK, bevel=0.0015))
        else:
            za, zb = z0 + 0.0195, z0 + 0.0285
            # the rail top is level with the right-hand plate here (frame drawing 10-2): the arm runs out and down to its pad
            w.append(lib.prism("emw_a", lib.fillet2d([(yf + 0.002, 0.5450), (yf + 0.002, 0.5980), (y + 0.052, zb), (y + 0.030, zb),
                                                      (y + 0.030, za), (y + 0.052, za), (yf - 0.010, 0.5420)], 0.004, 4), "YZ",
                               xm - 0.0125, xm + 0.0125, mat=BLK, bevel=0.0020))
            w.append(lib.prism("emw_w", [(yf + 0.002, 0.5270), (yf + 0.002, 0.5600), (y + 0.046, za + 0.004), (y + 0.046, za)],
                               "YZ", xm - 0.0040, xm + 0.0040, mat=BLK, bevel=0.0015))
            w.append(lib.prism("emw_p", hull([(xm, y, 0.0310), (xm - 0.014, y + 0.040, 0.010), (xm + 0.014, y + 0.040, 0.010)]), "XY",
                               za, zb, holes=[lib.circle2d(xm, y, 0.0170, 28)], mat=BLK, bevel=0.0020))
        lib.join(f"engine_mount_wing_{sn}", w, asm=m)
        bolts(f"engine_mount_wing_bolts_{sn}", [(xm + dx, yf, z) for dx, z in ((-0.0225, 0.5330), (0.0225, 0.5330), (-0.0225, 0.6020),
                                                                                (0.0225, 0.6020))], (0, s, 0), r=0.0068, h=0.0060, asm=m)

        def cushion(n, z, up, h):
            """Insulator seated at z, its nose through the plate on the other side of z."""
            k = 1 if up else -1
            pr = [(0.0070, -0.0026), (0.0162, -0.0026), (0.0166, 0.0), (0.0300, 0.0), (0.0335, 0.0030), (0.0335, 0.0085),
                  (0.0250, h - 0.0030), (0.0240, h), (0.0070, h)]
            return lib.lathe(n, [(r, z + k * v) for r, v in pr], origin=(xm, y, 0), axis=(0, 0, 1), seg=40, closed=True,
                             mat="rubber")
        disc = lambda n, p, q: lib.ring(n, (xm, y, p), (xm, y, q), 0.0200, 0.0068, seg=32, mat="zinc")
        nut = lambda n, p, q: lib.cyl(n, (xm, y, p), (xm, y, q), 0.0110, seg=6, mat="zinc", smooth=None)
        pin = lambda z: lib.cyl("em_pin", (xm, y - 0.0130, z), (xm, y + 0.0130, z), 0.0012, seg=8, mat="zinc")
        if s > 0:
            rub = [cushion("em_r0", z0, True, 0.0230), cushion("em_r1", z0 - 0.0060, False, 0.0230)]
            zn = z0 - 0.0290
            pl = [disc("em_d0", zb, zb + 0.0020), disc("em_d1", zn - 0.0020, zn)]
            bl = [lib.cyl("em_s", (xm, y, zn - 0.0190), (xm, y, zb + 0.0040), 0.0064, seg=16, mat="zinc", edge=0.0008),
                  nut("em_h", zb + 0.0020, zb + 0.0100), nut("em_n", zn - 0.0130, zn - 0.0020), pin(zn - 0.0155)]
        else:
            low = lib.lathe("em_r0", [(r, z0 + v) for r, v in ((0.0070, 0.0), (0.0240, 0.0), (0.0250, 0.0030), (0.0335, 0.0110),
                                                                (0.0335, 0.0165), (0.0300, 0.0195), (0.0166, 0.0195),
                                                                (0.0162, 0.0221), (0.0070, 0.0221))], origin=(xm, y, 0),
                            axis=(0, 0, 1), seg=40, closed=True, mat="rubber")
            rub = [low, cushion("em_r1", zb, True, 0.0195)]
            zn = zb + 0.0195
            pl = [disc("em_d1", zn, zn + 0.0020)]
            bl = [lib.cyl("em_s", (xm, y, z0 - 0.0150), (xm, y, zn + 0.0190), 0.0064, seg=16, mat="zinc", edge=0.0008),
                  nut("em_n", zn + 0.0020, zn + 0.0130), pin(zn + 0.0155)]
        lib.join(f"engine_mount_rubber_{sn}", rub, asm=m)
        lib.join(f"engine_mount_plates_{sn}", pl, asm=m)
        lib.join(f"engine_mount_bolt_{sn}", bl, asm=m)
    return a


# ======================================================================================
# H42 gear case
# ======================================================================================
def _rev_idler_axis():
    """Reverse idler centre: in mesh with the countershaft pinion, clear to slide into the teeth
    on the 1st/2nd sleeve."""
    z_m, z_c, z_i = Z_REV
    pa, pb = circ_x((0.0, ZC), (z_m + z_i) * M_R / 2, (0.0, ZL), (z_c + z_i) * M_R / 2)
    return pa if pa[0] < 0 else pb


def _fr_outline():
    """Front bearing retainer: one plate over both bores."""
    return hull([(0, ZC, 0.052), (0, ZL, 0.043)])


def _gearcase(gb, ci):
    a = Asm("trn_gearcase", "Gear case", GRP, parent=gb, out=(0, 0, -1), info={
        "Contains": "input shaft, mainshaft, countershaft and reverse idler",
        "Rear Face": "the transfer case bolts straight on to it",
    })
    xa, xb = XB, XG
    r, r2 = 0.034, 0.027
    u = [(-0.096, Z_CV, 0), (-0.096, 0.628, 0.03), (-0.060, 0.508, r), (0.060, 0.508, r),
         (0.096, 0.628, 0.03), (0.096, Z_CV, 0), (0.088, Z_CV, 0), (0.088, 0.629, 0.03),
         (0.0540, 0.516, r2), (-0.0540, 0.516, r2), (-0.088, 0.629, 0.03), (-0.088, Z_CV, 0)]
    obs = [lib.prism("gc_tube", lib.fillet2d(u, r, 8), "YZ", xa + 0.010, xb - 0.010, mat=IRON, bevel=0.002)]
    core = [(0.0, ZC, 0.070), (0, ZL, 0.0705)]
    top = [(s * 0.098, Z_CV - 0.006, 0.006) for s in (-1, 1)]
    obs.append(lib.prism("gc_front", hull(core + top + [(y, z, 0.015) for y, z in EARS]), "YZ", xa,
                         xa + 0.012, holes=[circ(0, ZC, 0.036, 40), circ(0, ZL, 0.030, 36)]
                         + [circ(y, z, 0.0070, 14) for y, z in EARS], mat=IRON, bevel=0.003))
    rear = [(s * 0.094, Z_CV - 0.0155, 0.014) for s in (-1, 1)] + [(-0.084, 0.566, 0.014), (0.070, 0.552, 0.014)]
    obs.append(lib.prism("gc_rear", hull(core + top + rear), "YZ", xb - 0.012, xb,
                         holes=[circ(0, ZC, 0.040, 40), circ(0, ZL, 0.030, 36),
                                circ(ci[0], ci[1], 0.0086, 20)], mat=IRON, bevel=0.003))
    # flange round the top opening, cut corners
    for s in (-1, 1):
        obs.append(lib.box(f"gc_lip{s}", xa + 0.006, xb - 0.006, min(s * 0.084, s * 0.108),
                           max(s * 0.084, s * 0.108), Z_CV - 0.014, Z_CV, mat=IRON, bevel=0.003))
        for x in (xa + 0.020, xb - 0.020):
            obs.append(lib.prism(f"gc_corner{s}{x:.2f}", [(x - 0.010 if x < 0.9 else x + 0.010, s * 0.060),
                                                          (x - 0.010 if x < 0.9 else x + 0.010, s * 0.086),
                                                          (x + 0.016 if x < 0.9 else x - 0.016, s * 0.086)],
                                 "XY", Z_CV - 0.014, Z_CV, mat=IRON, bevel=0))
    # the cast swellings low on both flanks (photos): the left one over the reverse idler, the right one
    # with a round boss
    def swell(nm, s, x0, x1, top_):
        # a rounded-off block (superellipsoid), convex on every side like the casting
        ob = lib.sphere(nm, (0, 0, 0), 1.0, seg=96, rings=48, mat=IRON)
        f = lambda v, r, e: math.copysign(abs(v) ** e, v) * r
        for v in ob.data.vertices:
            x, y, z = v.co
            h = math.hypot(x, z) or 1e-9                      # |y| is the pole direction of the block
            t = h ** 0.55 / h
            v.co = ((x0 + x1) / 2 + f(x / h, (x1 - x0) / 2, 0.45) * h * t,
                    s * 0.040 + f(y, 0.0640 if s < 0 else 0.0605, 0.55),
                    (0.503 + top_) / 2 + f(z / h, (top_ - 0.503) / 2, 0.45) * h * t)
        ob.data.update()
        lib.boolean_cut(ob, [lib.prism("cv", lib.fillet2d([(-0.092, 0.760, 0), (-0.092, 0.6285, 0.03),
                                                           (-0.0570, 0.512, 0.03), (0.0570, 0.512, 0.03),
                                                           (0.092, 0.6285, 0.03), (0.092, 0.760, 0)], 0.03, 8), "YZ",
                                       x0 - 0.02, x1 + 0.02, bevel=0)])
        return ob
    obs += [swell("gc_swell_l", -1, 0.862, 1.003, 0.640), swell("gc_swell_r", 1, 0.905, 1.030, 0.642)]
    obs.append(lib.cyl("gc_boss_r", (0.965, 0.088, 0.572), (0.965, 0.1030, 0.572), 0.016, seg=28, mat=IRON,
                       edge=0.002))
    obs.append(lib.cyl("gc_fill_boss", (1.030, -0.090, 0.640), (1.030, -0.1015, 0.640), 0.015, seg=24,
                       mat=IRON, edge=0.0015))
    obs.append(lib.cyl("gc_sw_boss", (0.862, 0.090, 0.655), (0.862, 0.102, 0.655), 0.014, seg=24, mat=IRON,
                       edge=0.0015))
    obs.append(lib.cyl("gc_drain_boss", (0.800, 0, 0.510), (0.800, 0, 0.5045), 0.018, seg=24, mat=IRON,
                       edge=0.001))
    # internal web that carries the front end of the reverse idler shaft
    obs.append(lib.prism("gc_idler_web", hull([(ci[0], ci[1], 0.0150), (-0.086, 0.612, 0.004),
                                               (-0.078, 0.575, 0.004)]), "YZ", 0.936, 0.9455,
                         holes=[circ(ci[0], ci[1], 0.0086, 20)], mat=IRON, bevel=0.0015))
    lib.join("gear_case", obs, asm=a)
    sq = lib.box("dr_sq", 0.794, 0.806, -0.006, 0.006, 0.494, 0.4995, mat="zinc", bevel=0.001)
    hx = lib.cyl("dr_hx", (0.800, 0, 0.5045), (0.800, 0, 0.4995), 0.012, seg=6, mat="zinc", smooth=None)
    lib.join("gear_case_drain_plug", [sq, hx], asm=a)
    lib.cyl("gear_case_filler_plug", (1.030, -0.1015, 0.640), (1.030, -0.1075, 0.640), 0.011, seg=6,
            mat="zinc", asm=a, smooth=None)
    # reversing-lamp switch on the right flank
    lib.join("reversing_lamp_switch", [
        lib.cyl("rs_hex", (0.862, 0.102, 0.655), (0.862, 0.109, 0.655), 0.0115, seg=6, mat="zinc", smooth=None),
        lib.cyl("rs_body", (0.862, 0.109, 0.655), (0.862, 0.126, 0.655), 0.0078, seg=18, mat=STD, edge=0.001),
        lib.cyl("rs_cap", (0.862, 0.126, 0.655), (0.862, 0.132, 0.655), 0.0050, seg=14, mat="plastic_black",
                edge=0.001)], asm=a)
    bolts("bell_housing_to_gearbox_bolts", [(xa + 0.012, y, z) for y, z in EARS], (1, 0, 0), r=0.0085,
          h=0.0075, asm=a)

    fr = Asm("trn_front_retainer", "Front bearing retainer", GRP, parent=a, out=(-1, 0, 0),
             info={"Covers": "both front bearings", "Sleeve": "the clutch release bearing slides on it"})
    pl = lib.prism("fr_plate", _fr_outline(), "YZ", xa - 0.009, xa,
                   holes=[circ(0, ZC, 0.0255, 32)], mat=IRON, bevel=0.002)
    slv = xlathe("fr_sleeve", [(0.0125, 0.673), (0.016, 0.673), (0.016, 0.722), (0.022, 0.729),
                               (0.030, 0.7345), (0.026, 0.7345), (0.026, 0.736), (0.0125, 0.736)],
                 closed=True, seg=48, mat=IRON)
    dome = xlathe("fr_dome", [(0, xa - 0.0135), (0.021, xa - 0.0135), (0.028, xa - 0.0085), (0, xa - 0.0085)],
                  0, ZL, seg=40, mat=IRON)
    lib.join("front_bearing_retainer", [pl, slv, dome], asm=fr)
    pts = [(0.044 * math.cos(math.radians(v)), ZC + 0.044 * math.sin(math.radians(v)))
           for v in (90, 30, 150, 345, 195)]
    pts += [(0.036 * math.cos(math.radians(v)), ZL + 0.036 * math.sin(math.radians(v))) for v in (-40, 220)]
    bolts("front_bearing_retainer_bolts", [(xa - 0.009, *p) for p in pts], (-1, 0, 0), r=0.0052, h=0.0045,
          asm=fr)
    xring("input_shaft_oil_seal", 0.7365, 0.7425, 0.0252, 0.0117, mat="rubber", asm=fr)

    rr = Asm("trn_rear_retainer", "Rear bearing retainer", GRP, parent=a, out=(1, 0, 0),
             info={"Holds": "the mainshaft and countershaft rear bearings"})
    lib.prism("rear_bearing_retainer", hull([(0, ZC, 0.046), (-0.028, ZL - 0.016, 0.010),
                                             (0.028, ZL - 0.016, 0.010)]), "YZ", xb, xb + 0.004,
              holes=[circ(0, ZC, 0.030, 36)], mat=STD, bevel=0.0008, asm=rr)
    bolts("rear_bearing_retainer_bolts", [(xb + 0.004, *p) for p in
                                          ((-0.041, ZC - 0.004), (0.041, ZC - 0.004), (0, ZC + 0.0395),
                                           (-0.028, ZL - 0.016), (0.028, ZL - 0.016))], (1, 0, 0),
          r=0.0045, h=0.003, washer=False, asm=rr)
    return a


# ======================================================================================
# H42 gear train
# ======================================================================================
def _mainshaft(gb):
    a = Asm("trn_mainshaft", "Input shaft and mainshaft", GRP, parent=gb, out=(0, 0, 1), info={
        "Gears": "1st, 2nd and 3rd run free on the shaft, 4th is direct drive",
        "Synchromesh": "on all four forward gears",
    })
    fx, rx = (-1, 0, 0), (1, 0, 0)
    # input shaft ------------------------------------------------------------------------
    ins = Asm("trn_input_shaft", "Input shaft", GRP, parent=a, out=fx, info={
        "Splines": "carry the clutch driven plate",
        "Gear": "drives the countershaft",
    })
    xe = X_IN[1]
    core = shaft("in_core", [(0.604, 0.630, 0.0085), (0.630, 0.668, 0.0118), (0.668, 0.743, 0.0115),
                             (0.743, 0.768, 0.0180), (0.768, xe + 0.0025, 0.0215)], mat=ST)
    spl = toothed("in_spline", (0.631, 0, ZC), AX, 0.036, 21, 0.0116, 0.0135, r_in=0.0110,
                  square=True, mat=ST)
    g = gear("in_gear", X_IN[0], xe, 0, ZC, Z_CM[0], M_G, helix=HX, bore=0.0200)
    disc = xring("in_disc", xe - 0.001, xe + 0.0025, 0.0265, 0.011, mat=GEAR)
    dog = dog_teeth("in_dog", xe + 0.0015, xe + 0.0085, 0.030, 0.011)
    cone = xlathe("in_cone", [(0.011, xe + 0.0085), (0.0232, xe + 0.0085), (0.0210, xe + 0.0145),
                              (0.011, xe + 0.0145)], closed=True, seg=40, mat=GEAR)
    lib.join("input_shaft", [core, spl, g, disc, dog, cone], asm=ins)
    bearing("input_shaft_bearing", 0.743, 0.761, 0, ZC, 0.036, 0.018, asm=ins)
    xring("input_shaft_snap_ring", 0.7613, 0.7632, 0.0225, 0.0181, mat=ST, asm=ins)

    # mainshaft: one forging with the hub splines; the tail runs into the transfer case ---------
    core = shaft("ms_core", [
        (xe + 0.016, 0.842, 0.0150), (0.842, 0.890, 0.0168), (0.890, 0.898, 0.0270),
        (0.898, 0.953, 0.0188), (0.953, 0.981, 0.0200), (0.981, 1.040, 0.0188),
        (1.040, 1.045, 0.0260), (1.045, 1.083, 0.0200), (1.083, 1.101, 0.0180),
        (1.101, 1.166, 0.0165), (1.166, 1.2865, 0.0145), (1.2865, 1.3010, 0.0120)], mat=ST)
    spl = [toothed("ms_spl34", (XS34 - 0.0095, 0, ZC), AX, 0.019, 20, 0.0148, 0.0165, r_in=0.014,
                   square=True, mat=ST),
           toothed("ms_spl12", (XS12 - 0.014, 0, ZC), AX, 0.028, 26, 0.0198, 0.0215, r_in=0.019,
                   square=True, mat=ST),
           toothed("ms_spl_out", (1.1015, 0, ZC), AX, 0.065, 16, 0.0150, 0.0166, r_in=0.0145,
                   square=True, mat=ST)]
    lib.join("mainshaft", [core] + spl, asm=a)
    bearing("mainshaft_rear_bearing", 1.065, 1.083, 0, ZC, 0.040, 0.020, asm=a)
    xring("mainshaft_rear_spacer", 1.0455, 1.0645, 0.0255, 0.0202, mat=BRG, asm=a)

    synchro("trn_synchro_34", "3rd/4th synchromesh", a, XS34, 0.030, 0.0165, fx)
    g3 = Asm("trn_gear_3", "3rd speed gear", GRP, parent=a, out=fx)
    speed_gear("gear_3rd", X_3, Z_3[0], M_G, HX, 0.0170, -1, 0.030, g3)
    g2 = Asm("trn_gear_2", "2nd speed gear", GRP, parent=a, out=fx)
    speed_gear("gear_2nd", X_2, Z_2[0], M_G, HX, 0.0190, +1, 0.038, g2)
    _synchro_12(a, fx)
    g1 = Asm("trn_gear_1", "1st speed gear", GRP, parent=a, out=rx, info={"Ratio": "3.555:1"})
    speed_gear("gear_1st", X_1, Z_1[0], M_G, HX, 0.0190, -1, 0.038, g1)
    return a


def _synchro_12(parent, out):
    """1st/2nd synchro unit: its sleeve carries the spur teeth of reverse on the front half and the
    fork groove behind them (diagram 3305, photo of the open gearbox)."""
    key = "trn_synchro_12"
    a = Asm(key, "1st/2nd synchromesh with the reverse gear", GRP, parent=parent, out=out,
            info={"Sleeve": "its outer teeth are the reverse gear"})
    xc, rh = XS12, 0.038
    zt = max(8, int(2 * math.pi * rh / 0.0042))
    toothed(key + "_hub", (xc - 0.014, 0, ZC), AX, 0.028, zt, rh - 0.0022, rh, r_in=0.0215, square=True,
            mat=ST, asm=a)
    r = 0.0480
    body = xlathe(key + "_sl_b", [(rh + 0.0002, xc - 0.0195), (r, xc - 0.0195), (r, xc + 0.0055),
                                  (r - 0.0045, xc + 0.0055), (r - 0.0045, xc + 0.0145), (r, xc + 0.0145),
                                  (r, xc + 0.0185), (r - 0.001, xc + 0.0195), (rh + 0.0002, xc + 0.0195)],
                  closed=True, seg=56, mat=GEAR)
    rp = Z_REV[0] * M_R / 2
    tee = toothed(key + "_sl_t", (X_RT[0], 0, ZC), AX, X_RT[1] - X_RT[0], Z_REV[0], rp - 1.15 * M_R,
                  rp + 0.9 * M_R, r_in=r - 0.001, rp=rp, mat=GEAR)
    lib.join(key + "_sleeve", [body, tee], asm=a)
    for s, nm in ((-1, "a"), (1, "b")):
        xa, xb = xc + s * 0.0145, xc + s * 0.0205
        toothed(key + "_baulk_" + nm, (min(xa, xb), 0, ZC), AX, 0.006, zt, rh - 0.0022, rh,
                r_in=rh - 0.0072, square=True, mat="brass", asm=a)
    return a


def _countershaft(gb, ci):
    a = Asm("trn_countershaft", "Countershaft", GRP, parent=gb, out=(0, 0, -1), info={
        "Construction": "five gears in one piece with the shaft",
        "Bearings": "ball at the front, roller at the rear",
    })
    cm, cl = (0.0, ZC), (0.0, ZL)
    obs = [shaft("cs_core", [(0.743, 0.763, 0.0125), (0.763, X_IN[0], 0.020), (X_IN[0], X_2[1], 0.0245),
                             (X_2[1], X_1[0], 0.0165), (X_1[0], X_1[1] + 0.001, 0.0200),
                             (X_1[1] + 0.001, 1.065, 0.0185), (1.065, 1.083, 0.0125)], 0, ZL, mat=GEAR)]
    for nm, xr, (zm, zl), bore in (("c", X_IN, Z_CM, 0.024), ("3", X_3, Z_3, 0.024), ("2", X_2, Z_2, 0.024),
                                   ("1", X_1, Z_1, 0.0185)):
        obs.append(gear("cs_gear_" + nm, xr[0], xr[1], 0, ZL, zl, M_G, helix=-HX, bore=bore,
                        phase=mesh_phase(zm, 0.0, cm, zl, cl)))
    _, z_c, z_i = Z_REV
    ph_i = mesh_phase(Z_REV[0], 0.0, cm, z_i, ci)
    obs.append(gear("cs_gear_r", X_R[0], X_R[1], 0, ZL, z_c, M_R, bore=0.0160,
                    phase=mesh_phase(z_i, ph_i, ci, z_c, cl)))
    lib.join("countershaft_gear_cluster", obs, asm=a)
    bearing("countershaft_front_bearing", 0.743, 0.760, 0, ZL, 0.030, 0.0125, asm=a)
    bearing("countershaft_rear_bearing", 1.066, 1.083, 0, ZL, 0.030, 0.0125, roller=True, asm=a)

    ri = Asm("trn_reverse_idler", "Reverse idler gear", GRP, parent=gb, out=(0, -1, 0),
             info={"Purpose": "slides forward into the teeth of the 1st/2nd sleeve for reverse"})
    g = gear("ri_gear", X_R[0], X_R[1], ci[0], ci[1], z_i, M_R, bore=0.0107, phase=ph_i)
    x1 = X_R[1]
    col = xlathe("ri_collar", [(0.0107, x1 - 0.001), (0.0185, x1 - 0.001), (0.0185, x1 + 0.003),
                               (0.0145, x1 + 0.003), (0.0145, x1 + 0.0115), (0.0185, x1 + 0.0115),
                               (0.0185, x1 + 0.015), (0.0107, x1 + 0.015)], ci[0], ci[1], closed=True,
                 seg=32, mat=GEAR)
    lib.join("reverse_idler_gear", [g, col], asm=ri)
    xring("reverse_idler_bush", X_R[0] + 0.0005, x1 + 0.0145, 0.0106, 0.0084, ci[0], ci[1], mat="brass",
          asm=ri)
    lib.cyl("reverse_idler_shaft", (0.9365, ci[0], ci[1]), (1.082, ci[0], ci[1]), 0.0083, seg=20,
            edge=0.001, mat=BRG, asm=ri)
    return a


# ======================================================================================
# top cover with the shift mechanism, gear lever with its retainer
# ======================================================================================
WELL = (0.808, 0.962, -0.056, 0.056)     # opening under the lever retainer


def _ret_outline(off=0.0):
    """Scalloped flange of the lever retainer (photo): six bolt ears."""
    px = S.P_GEAR_LEVER[0]
    p = [(px - 0.088, -0.060), (px - 0.062, -0.073), (px - 0.030, -0.066), (px, -0.078),
         (px + 0.030, -0.066), (px + 0.062, -0.073), (px + 0.088, -0.060)]
    p = p + [(x, -y) for x, y in p[::-1]]
    p = lib.fillet2d(p, 0.013, 5)
    return offset_poly(_clean(p), off) if off else p


RET_BOLTS = [(S.P_GEAR_LEVER[0] + dx, s * dy) for dx, dy in ((-0.073, 0.0605), (0.0, 0.0675), (0.073, 0.0605))
             for s in (-1, 1)]


def _top_cover(gb, ci):
    a = Asm("trn_top_cover", "Top cover with shift rails and forks", GRP, parent=gb,
            out=(0, 0, 1), info={
                "Rails": "three: reverse, 1st/2nd, 3rd/4th",
                "Opening": "the gear lever retainer bolts over it",
            })
    xa, xb = XB + 0.005, XG - 0.005
    out = lib.fillet2d([(xa, -0.074), (xa + 0.030, -0.108), (xb - 0.030, -0.108), (xb, -0.074),
                        (xb, 0.074), (xb - 0.030, 0.108), (xa + 0.030, 0.108), (xa, 0.074)], 0.014, 5)
    x0, x1, y0, y1 = WELL
    zt = Z_RT
    yw = 0.088
    ins = lib.rect2d(xa + 0.026, xb - 0.020, -0.080, 0.080, 0.020)
    obs = [lib.prism("tc_rim", out, "XY", Z_CV, Z_CV + 0.011, holes=[ins], mat=IRON, bevel=0.0025)]
    # side and end walls
    body = lib.rect2d(xa + 0.0185, xb - 0.010, -yw, yw, 0.026, 6)
    well = lib.rect2d(x0, x1, y0, y1, 0.008)
    deck = lib.prism("tc_deck", body, "XY", Z_CV + 0.009, zt - 0.002, mat=IRON, bevel=0.004, bevel_seg=3)
    lib.boolean_cut(deck, [lib.prism("cav", lib.rect2d(xa + 0.0265, xb - 0.0205, -0.0795, 0.0795, 0.020), "XY",
                                     Z_CV, zt - 0.0044, bevel=0),
                           lib.prism("wl", well, "XY", zt - 0.02, zt + 0.01, bevel=0)])
    obs.append(deck)
    room = lambda n: lib.box(n, 0.950, 1.000, -0.056, 0.056, Z_CV, zt - 0.0044, bevel=0.0)   # over the fork hubs
    obs.append(lib.prism("tc_pad", _ret_outline(), "XY", zt - 0.008, zt, holes=[well], mat=IRON, bevel=0.0015))
    weld(lib.boolean_cut(obs[-1], [room("rm1")]) or obs[-1])
    # the well goes down as a shallow collar; the rear half is raised over the rails
    obs.append(lib.prism("tc_well", lib.rect2d(x0 - 0.007, x1 + 0.007, y0 - 0.007, y1 + 0.007, 0.012), "XY",
                         zt - 0.0105, zt - 0.006, holes=[well], mat=IRON, bevel=0.001))
    weld(lib.boolean_cut(obs[-1], [room("rm2")]) or obs[-1])
    hx0, hx1 = 0.976, xb - 0.012
    obs.append(lib.prism("tc_hump", lib.rect2d(hx0, hx1, -0.074, 0.074, 0.022, 6), "XY", zt - 0.0030,
                         zt + 0.006, mat=IRON, bevel=0.004, bevel_seg=3))
    for y in Y_RAILS:                                 # rail tunnels: bosses in the rear and front walls
        for i, (p, q) in enumerate(((xb - 0.040, xb + 0.002), (xa + 0.0125, xa + 0.036))):
            obs.append(xring(f"tc_tun{i}{y:.2f}", p, q, 0.0135, 0.0072, y, Z_RAIL, seg=24, mat=IRON))
    # side bosses with the detent plugs
    plug = [(0.800, 0.088), (0.975, 0.088), (1.020, 0.088)]
    for s in (-1, 1):
        for i, (x, y) in enumerate(plug):
            obs.append(lib.cyl(f"tc_db{s}{i}", (x, s * (y - 0.006), Z_RAIL), (x, s * (y + 0.004), Z_RAIL), 0.0100,
                               seg=20, mat=IRON, edge=0.001))
    obs.append(lib.cyl("tc_brb", (1.045, -0.048, zt + 0.004), (1.045, -0.048, zt + 0.016), 0.0090, seg=20,
                       mat=IRON, edge=0.001))
    lib.join("top_cover", obs, asm=a)
    pts = [(x, s * 0.099) for x in (0.790, 0.870, 0.955, 1.038) for s in (-1, 1)] + [
        (xa + 0.0085, -0.058), (xa + 0.0085, 0.058)]
    bolts("top_cover_bolts", [(x, y, Z_CV + 0.011) for x, y in pts], (0, 0, 1), r=0.0060, h=0.0055, asm=a)
    pl = [bolts(f"tc_plug{s}", [(x, s * (y + 0.004), Z_RAIL) for x, y in plug], (0, s, 0), r=0.0062, h=0.004,
                washer=False) for s in (-1, 1)]
    pl += [lib.cyl(f"tc_end{i}{y:.2f}", (x, y, Z_RAIL), (x + dx, y, Z_RAIL), 0.0105, seg=20, mat=STD, edge=0.001)
           for y in Y_RAILS for i, (x, dx) in enumerate(((xb + 0.002, 0.0025), (xa + 0.0125, -0.0025)))]
    lib.join("top_cover_plugs", pl, asm=a)
    br = [lib.cyl("br_s", (1.045, -0.048, zt + 0.016), (1.045, -0.048, zt + 0.022), 0.0045, seg=12, mat="zinc"),
          lib.cyl("br_c", (1.045, -0.048, zt + 0.021), (1.045, -0.048, zt + 0.030), 0.0085, seg=20, mat="zinc",
                  edge=0.0015)]
    lib.join("gearbox_breather", br, asm=a)

    # rails with their gates, forks ------------------------------------------------------
    rl = Asm("trn_shift_rails", "Shift rails and forks", GRP, parent=a, out=(0, 0, -1))
    px = S.P_GEAR_LEVER[0]
    for y, nm in zip(Y_RAILS, ("reverse", "1st_2nd", "3rd_4th")):
        rail = lib.cyl(f"rail_{nm}", (xa + 0.0130, y, Z_RAIL), (xb + 0.0015, y, Z_RAIL), 0.0069,
                       seg=18, edge=0.0008, mat=BRG)
        ya, yb = (-0.010, 0.010) if y == 0 else sorted((math.copysign(0.0115, y), math.copysign(0.048, y)))
        # shift head clamped on the rail, with the gate the lever drops into
        hd = lib.prism(f"head_{nm}", lib.fillet2d([(px - 0.018, Z_RAIL - 0.011), (px + 0.018, Z_RAIL - 0.011),
                                                   (px + 0.018, Z_RAIL + 0.0145), (px + 0.0080, Z_RAIL + 0.0145),
                                                   (px + 0.0080, Z_RAIL + 0.0050), (px - 0.0080, Z_RAIL + 0.0050),
                                                   (px - 0.0080, Z_RAIL + 0.0145), (px - 0.018, Z_RAIL + 0.0145)],
                                                  0.0015, 3), "XZ", ya, yb, mat=ST, bevel=0.001)
        pin = lib.cyl(f"pin_{nm}", (px + 0.012, y, Z_RAIL - 0.013), (px + 0.012, y, Z_RAIL + 0.0155), 0.0022,
                      seg=8, mat=ST)
        lib.join(f"shift_rail_{nm}", [rail, hd, pin], asm=rl)
    fork("shift_fork_3rd_4th", XS34, 0.040, (Y_RAILS[2], Z_RAIL), span=80, asm=rl)
    fork("shift_fork_1st_2nd", XS12 + 0.010, 0.048, (Y_RAILS[1], Z_RAIL), span=80, asm=rl)
    # reverse: an arm down the left wall with a shoe in the groove of the idler collar
    xr = X_R[1] + 0.0072
    wy, wz = Y_RAILS[0], Z_RAIL
    arm = lib.prism("ra_arm", lib.fillet2d([(wy - 0.010, wz), (wy + 0.010, wz - 0.010), (-0.062, 0.712),
                                            (-0.0640, 0.640), (ci[0] - 0.0060, ci[1] + 0.0170),
                                            (ci[0] - 0.0230, ci[1] + 0.0100), (-0.0750, 0.640), (-0.0750, 0.722)],
                                           0.006, 4), "YZ", xr - 0.003, xr + 0.003, mat=ST, bevel=0.001)
    hb = xring("ra_hub", xr - 0.010, xr + 0.010, 0.0112, 0.0070, wy, wz, seg=24, mat=ST)
    sh = lib.prism("ra_shoe", lib.arc2d(ci[0], ci[1], 0.0215, 75, 215, 14)
                   + lib.arc2d(ci[0], ci[1], 0.0152, 215, 75, 14), "YZ", xr - 0.003, xr + 0.003, mat="brass",
                   bevel=0.0008)
    lib.join("shift_arm_reverse", [arm, hb, sh], asm=rl)
    return a


def _gear_lever(gb):
    px, py, pz = S.P_GEAR_LEVER
    a = Asm("trn_gear_lever", "Gear lever", GRP, parent=gb, out=(0, 0, 1),
            info={"Position": "on the floor, straight into the top of the gearbox"})
    z0 = Z_RT
    # retainer: scalloped cast plate with a round tower
    rt = Asm("trn_lever_retainer", "Gear lever retainer", GRP, parent=a, out=(0, 0, -1),
             info={"Fixing": "six bolts on the top cover"})
    pl = lib.prism("lr_plate", _ret_outline(), "XY", z0, z0 + 0.0075,
                   holes=[lib.circle2d(px, py, 0.026, 36)], mat=IRON, bevel=0.002)
    tw = lib.lathe("lr_tower", [(0.0262, z0 + 0.0005), (0.0390, z0 + 0.0070), (0.0362, z0 + 0.0095),
                                (0.0350, z0 + 0.0130), (0.0350, 0.8535), (0.0290, 0.8535), (0.0290, 0.8420),
                                (0.0150, 0.8310), (0.0120, 0.8250), (0.0262, 0.8200)],
                   origin=(px, py, 0), axis=(0, 0, 1), seg=48, closed=True, mat=IRON)
    lib.join("gear_lever_retainer", [pl, tw], asm=rt)
    bolts("gear_lever_retainer_bolts", [(x, y, z0 + 0.0075) for x, y in RET_BOLTS], (0, 0, 1), r=0.0058,
          h=0.0055, asm=rt)
    ball = lib.sphere("gl_ball", (px, py, pz), 0.0155, seg=28, rings=14, mat=ST)
    low = lib.cyl("gl_lower", (px, py, Z_RAIL + 0.011), (px, py, pz), 0.0078, seg=16, mat=ST)
    tip = lib.sphere("gl_tip", (px, py, Z_RAIL + 0.0125), 0.0066, seg=16, rings=8, mat=ST)
    bend, end = (px, py, 0.936), Vector((1.018, py, 1.060))
    rod = lib.tube("gl_rod", [(px, py, pz), bend, tuple(end)], 0.0080, seg=16, fillet=0.030, fillet_n=8,
                   mat="paint_chassis")
    d = (end - Vector(bend)).normalized()
    lib.join("gear_lever", [rod, ball, low, tip], asm=a)
    # round ball knob
    R = 0.0215
    lib.lathe("gear_lever_knob", [(0.0082, -0.010), (0.0115, -0.010), (0.0125, 0.0)]
              + [(R * math.cos(math.radians(v)), 0.018 + R * math.sin(math.radians(v)))
                 for v in (-50, -35, -18, 0, 18, 36, 54, 72)] + [(0, 0.018 + R), (0, 0.004), (0.0082, 0.004)],
              origin=tuple(end), axis=tuple(d), seg=36, closed=True, mat="plastic_black", asm=a)
    # bayonet cap on the tower (slotted skirt), spring and seat under it
    cap = lib.lathe("gl_cap", [(0.0125, 0.8560), (0.0125, 0.8585), (0.0340, 0.8585), (0.0370, 0.8550),
                               (0.0370, 0.8380), (0.0353, 0.8380), (0.0353, 0.8540), (0.0330, 0.8560)],
                    origin=(px, py, 0), axis=(0, 0, 1), seg=48, closed=True, mat=STD)
    lib.boolean_cut(cap, [_tf(lib.box(f"cs{k}", 0.030, 0.045, -0.0032, 0.0032, 0.830, 0.847, bevel=0.0),
                              Matrix.Translation((px, py, 0)) @ Matrix.Rotation(2 * math.pi * k / 3, 4, "Z"))
                          for k in range(3)])
    a.add(cap)
    cap.name = "gear_lever_retainer_cap"
    # ribbed rubber boot standing on the cap
    outer = [(0.0332, 0.8588), (0.0332, 0.8635)]
    for k in range(5):
        z = 0.8650 + 0.044 * k / 5
        r = 0.0290 - 0.0150 * k / 5
        outer += [(r, z), (r + 0.0045, z + 0.0035), (r + 0.0035, z + 0.0060)]
    outer += [(0.0120, 0.9090), (0.0120, 0.9160)]
    inner = [(max(r - 0.0024, 0.0083), z) for r, z in outer]
    inner[0] = (0.0270, 0.8588)
    inner[-1] = (0.0083, 0.9160)
    lib.lathe("gear_lever_boot", outer + inner[::-1], origin=(px, py, 0), axis=(0, 0, 1), seg=44,
              closed=True, mat="rubber", asm=a, smooth=60)
    return a


# ======================================================================================
# clutch: cover with pressure plate, driven plate, release mechanism, slave cylinder
# ======================================================================================
def _diaphragm(name, n=18):
    """Diaphragm spring: a coned ring with radial fingers, built about the local Z axis."""
    r0, r1, r2 = 0.027, 0.090, 0.126

    def xz(r):
        return 0.577 + (r2 - r) / (r2 - r0) * 0.020
    th = 0.002
    bm = bmesh.new()
    gap = 0.11
    for k in range(n):
        a0 = (k + gap) * 2 * math.pi / n
        a1 = (k + 1 - gap) * 2 * math.pi / n
        vs = []
        for dz in (0.0, th):
            for r, aa in ((r1 + 0.002, a0), (r1 + 0.002, a1), (r0, a1 - 0.05), (r0, a0 + 0.05)):
                vs.append(bm.verts.new((r * math.cos(aa), r * math.sin(aa), xz(r) + dz)))
        for f in ((0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6),
                  (3, 0, 4, 7)):
            bm.faces.new([vs[i] for i in f])
    bm.transform(lib._axis_matrix((0, 0, ZC), AX))
    fingers = lib.obj_from_bm(name + "_f", bm, mat=ST, smooth=None)
    rim = xlathe(name + "_r", [(r1, xz(r1)), (r2, xz(r2)), (r2, xz(r2) + th), (r1, xz(r1) + th)],
                 closed=True, seg=72, mat=ST)
    return lib.join(name, [rim, fingers])


def _clutch(gb):
    """Built at the old stations (engine face at X 0.500); the caller moves it by D."""
    cl = Asm("trn_clutch", "Clutch", GRP, parent=gb, out=(-1, 0, 0), info={
        "Type": "single dry plate",
        "Operation": "hydraulic",
    })
    # --- cover assembly, bolted to the flywheel ---------------------------------------
    cv = Asm("trn_clutch_cover", "Clutch cover and pressure plate", GRP, parent=cl,
             out=(1, 0, 0), info={"Fixing": "bolted to the flywheel"})
    lugs = lib.prism("cc_lugs", lobed(0, ZC, 0.1490, 6, 0.0115, w=0.20, phase=0.3), "YZ", 0.5455, 0.548,
                     holes=[circ(0, ZC, 0.1445, 72)], mat=STD, bevel=0.0005)
    body = xlathe("cc_body", [(0.1445, 0.5455), (0.1465, 0.5455), (0.1465, 0.548),
                            (0.1465, 0.580), (0.138, 0.590), (0.085, 0.590), (0.085, 0.588),
                            (0.1372, 0.588), (0.1445, 0.5795)], closed=True, seg=72, mat=STD)
    # the skirt is cut away between the lugs: one sees the pressure plate through it
    cuts = []
    for k in range(6):
        w = lib.box(f"cut{k}", 0.5485, 0.569, -0.030, 0.030, ZC + 0.135, ZC + 0.160, bevel=0.0)
        cuts.append(_rotx(w, 60 * k + 30 + math.degrees(0.3) - 90))
    lib.boolean_cut(body, cuts)
    lib.join("clutch_cover", [body, lugs], asm=cv)
    xlathe("clutch_pressure_plate", [(0.092, 0.555), (0.140, 0.555), (0.140, 0.570),
                                     (0.125, 0.572), (0.124, 0.5768), (0.118, 0.5768),
                                     (0.117, 0.572), (0.092, 0.572)], closed=True, seg=72,
           mat="cast_iron", asm=cv)
    d = _diaphragm("clutch_diaphragm_spring")
    cv.add(d)
    bolts("clutch_cover_bolts", ring_pts(0.548, 0, ZC, 0.1545, 6, 0.3), (1, 0, 0), r=0.0052,
          h=0.0045, washer=False, asm=cv)
    lib.bolt_circle("clutch_cover_rivets", (0.590, 0, ZC), AX, 0.094, 9, 0.004, 0.0018,
                    hexagon=False, mat=ST, asm=cv)

    # --- driven plate ------------------------------------------------------------------
    dp = Asm("trn_clutch_disc", "Clutch driven plate", GRP, parent=cl, out=(1, 0, 0),
             info={"Hub": "splined to the gearbox input shaft", "Damper": "coil springs in the hub"})
    xring("clutch_lining_front", 0.5458, 0.5492, 0.1375, 0.0975, seg=72, mat="trn_friction", asm=dp)
    xring("clutch_lining_rear", 0.5516, 0.5550, 0.1375, 0.0975, seg=72, mat="trn_friction", asm=dp)
    xring("clutch_disc_plate", 0.5492, 0.5516, 0.1375, 0.0622, seg=72, mat=ST, asm=dp)
    hub = xring("cd_hub", 0.546, 0.572, 0.0225, 0.0138, seg=48, mat=STD)
    wins = []
    for k in range(6):
        an = 2 * math.pi * k / 6
        c, sn = math.cos(an), math.sin(an)
        wins.append([(0.044 * c + u * c - t * sn, ZC + 0.044 * sn + u * sn + t * c)
                     for u, t in ((-0.0052, -0.0098), (0.0052, -0.0098), (0.0052, 0.0098),
                                  (-0.0052, 0.0098))])
    web = lib.prism("cd_web", circ(0, ZC, 0.062, 60), "YZ", 0.5475, 0.5535,
                    holes=[circ(0, ZC, 0.020, 32)] + wins, mat=STD, bevel=0.0006)
    spl = toothed("cd_spl", (0.546, 0, ZC), AX, 0.026, 21, 0.0124, 0.0139, r_in=0.0138,
                  square=True, mat=STD)
    lib.join("clutch_disc_hub", [hub, spl, web], asm=dp)
    bm = bmesh.new()
    for k in range(6):
        an = 2 * math.pi * k / 6
        res = bmesh.ops.create_cone(bm, cap_ends=True, segments=12, radius1=0.0046,
                                    radius2=0.0046, depth=0.018)
        M = (Matrix.Rotation(an + math.pi / 2, 4, "Z") @ Matrix.Translation((0.044, 0, 0.5505))
             @ Matrix.Rotation(math.pi / 2, 4, "X"))
        bmesh.ops.transform(bm, matrix=M, verts=res["verts"])
    bm.transform(lib._axis_matrix((0, 0, ZC), AX))
    lib.obj_from_bm("clutch_damper_springs", bm, mat=ST, asm=dp)

    # --- release bearing and fork -----------------------------------------------------
    rl = Asm("trn_clutch_release", "Release bearing and fork", GRP, parent=cl, out=(0, 1, 0),
             info={"Fork": "pivots on a ball stud, leaves the housing on the right"})
    bearing("release_bearing", 0.600, 0.616, 0, ZC, 0.036, 0.024, asm=rl)
    xlathe("release_bearing_hub", [(0.0165, 0.602), (0.024, 0.602), (0.024, 0.616), (0.040, 0.616),
                                   (0.040, 0.622), (0.0225, 0.622), (0.0225, 0.640),
                                   (0.0165, 0.640)], closed=True, seg=40, mat=STD, asm=rl)
    out = ([(-0.030, ZC + 0.037), (0.040, ZC + 0.037), (0.075, ZC + 0.022), (0.207, ZC + 0.012),
            (0.207, ZC - 0.012), (0.075, ZC - 0.022), (0.040, ZC - 0.037), (-0.030, ZC - 0.037),
            (-0.030, ZC - 0.0245)]
           + lib.arc2d(0, ZC, 0.0245, -90, 90, 14) + [(-0.030, ZC + 0.0245)])
    out = out[::-1]
    lever = lib.prism("rf_plate", out, "YZ", 0.6255, 0.6295, mat=STD, bevel=0.0008)
    pads = [lib.box(f"rf_pad{s}", 0.6222, 0.6258, -0.010, 0.010, ZC + s * 0.031 - 0.0055,
                    ZC + s * 0.031 + 0.0055, mat=STD, bevel=0.001) for s in (-1, 1)]
    rib = lib.box("rf_rib", 0.6225, 0.6258, 0.050, 0.148, ZC - 0.004, ZC + 0.004, mat=STD,
                  bevel=0.001)
    lib.join("release_fork", [lever] + pads + [rib], asm=rl)
    ball = lib.sphere("rf_ball", (0.6362, 0.085, ZC), 0.0068, seg=16, rings=8, mat=ST)
    stem = lib.cyl("rf_stem", (0.6362, 0.085, ZC), (0.6500, 0.085, ZC), 0.0048, seg=12, mat=ST)
    hexn = lib.cyl("rf_hex", (0.6450, 0.085, ZC), (0.6500, 0.085, ZC), 0.0085, seg=6, mat=ST,
                   smooth=None)
    lib.join("release_fork_pivot", [ball, stem, hexn], asm=rl)
    lib.prism("release_fork_boot", lib.fillet2d([(0.609, ZC - 0.036), (0.648, ZC - 0.036),
                                                 (0.648, ZC + 0.036), (0.609, ZC + 0.036)],
                                                0.006, 4), "XZ", 0.1592, 0.1700,
              holes=[lib.rect2d(0.6245, 0.6305, ZC - 0.021, ZC + 0.021)], mat="rubber", asm=rl,
              bevel=0.002)

    # --- slave cylinder on the right of the bell housing --------------------------------
    sl = Asm("trn_clutch_slave", "Clutch slave cylinder", GRP, parent=cl, out=(0, 1, 0),
             info={"Location": "right side of the bell housing"})
    ys = 0.198
    body = xlathe("sl_body", [(0, 0.530), (0.0125, 0.530), (0.0155, 0.533), (0.0155, 0.5865),
                              (0.0105, 0.5865), (0.0105, 0.545), (0, 0.545)], ys, ZC, seg=32,
                  mat=IRON)
    ears = [lib.prism(f"sl_ear{k}", hull([(x, ZC - 0.030, 0.0095), (x - 0.006, ZC - 0.004, 0.006),
                                          (x + 0.006, ZC - 0.004, 0.006)]), "XZ", 0.1835, 0.1945,
                      holes=[lib.circle2d(x, ZC - 0.030, 0.0052, 14)], mat=IRON, bevel=0.0015)
            for k, x in enumerate((0.541, 0.577))]
    b1 = lib.cyl("sl_boss1", (0.538, ys, ZC + 0.012), (0.538, ys, ZC + 0.019), 0.006, seg=12,
                 mat=IRON)
    # inlet port: the hose from the clutch master cylinder (ancillaries.py) screws in here
    b2 = lib.ring("sl_boss2", (0.556, ys, ZC + 0.012), (0.556, ys, ZC + 0.019), 0.007, 0.0032,
                  seg=14, mat=IRON)
    lib.join("clutch_slave_cylinder", [body, b1, b2] + ears, asm=sl)
    bolts("clutch_slave_bolts", [(x, 0.1945, ZC - 0.030) for x in (0.541, 0.577)],
          (0, 1, 0), r=0.0065, h=0.0055, asm=sl)
    rod = lib.cyl("sl_rod", (0.562, ys, ZC), (0.6215, ys, ZC), 0.0035, seg=12, mat=ST)
    pst = lib.cyl("sl_piston", (0.552, ys, ZC), (0.566, ys, ZC), 0.0102, seg=20, mat=ST)
    tip = lib.sphere("sl_rod_tip", (0.6213, ys, ZC), 0.0042, seg=12, rings=6, mat=ST)
    nut = lib.cyl("sl_rod_nut", (0.612, ys, ZC), (0.617, ys, ZC), 0.006, seg=6, mat=ST, smooth=None)
    lib.join("clutch_slave_pushrod", [rod, tip, nut, pst], asm=sl)
    lib.lathe("clutch_slave_boot", [(0.0040, 0.0), (0.0118, 0.0), (0.0118, 0.006), (0.0085, 0.010),
                                    (0.0105, 0.014), (0.0062, 0.020), (0.0040, 0.020)],
              origin=(0.5871, ys, ZC), axis=AX, seg=24, closed=True, mat="rubber", asm=sl)
    bl = lib.cyl("sl_bleed_hex", (0.538, ys, ZC + 0.019), (0.538, ys, ZC + 0.025), 0.0048, seg=6,
                 mat="zinc", smooth=None)
    bn = lib.cyl("sl_bleed_nip", (0.538, ys, ZC + 0.025), (0.538, ys, ZC + 0.033), 0.0026, seg=10,
                 mat="zinc")
    lib.join("clutch_slave_bleed_nipple", [bl, bn], asm=sl)
    hg = lib.prism("rs_hanger", lib.fillet2d([(0.572, ZC - 0.036), (0.584, ZC - 0.036), (0.603, ZC - 0.036),
                                              (0.603, ZC - 0.042), (0.590, ZC - 0.042), (0.572, ZC - 0.042)],
                                             0.002, 3), "XZ", 0.2000, 0.2020, mat="zinc", bevel=0.0004)
    sp = lib.spring("rs_coil", (0.6035, 0.2010, ZC - 0.0350), 0.0034, 0.0008, 0.0200, turns=11, seg=6,
                    per_turn=12, axis=(0.0240, 0.0, 0.0275), mat=ST)
    h1 = lib.tube("rs_hook", [(0.5995, 0.2010, ZC - 0.0396), (0.6035, 0.2010, ZC - 0.0350)], 0.0009, seg=6, mat=ST)
    h2 = lib.tube("rs_hook2", [(0.6167, 0.2010, ZC - 0.0199), (0.6268, 0.2010, ZC - 0.0083)], 0.0009, seg=6,
                  mat=ST)
    lib.join("release_fork_return_spring", [hg, sp, h1, h2], asm=rl)
    return cl


# ======================================================================================
# transfer case
# ======================================================================================
def _ret_rear():
    return hull([(0, ZC, 0.046), (-0.028, ZL - 0.016, 0.010), (0.028, ZL - 0.016, 0.010)])


TCV = (1.102, 1.272, 0.086, 0.272)                    # top cover (x0, x1, y0, y1), in its own frame
H_CV = 0.0120                                         # its thickness
P_RS = (1.235, 0.208)                                 # shaft of the range shift (x, y), same frame


def _tc_case(tc, ci):
    a = Asm("trn_tc_case", "Transfer case", GRP, parent=tc, out=(0, 0, 1), info={
        "Construction": "one-piece casting",
        "Layout": "output shaft to the right of and below the gearbox",
    })
    x0, x1 = X_TWALL[0], X_TC
    P0, PI = _tc_outline(), _tc_outline(-0.0075)
    iy, iz = ci
    obs = [lib.prism("tcc_front", _tc_outline(0.0006), "YZ", x0, X_TWALL[1],
                     holes=[offset_poly(_ret_rear(), 0.0025), circ(YO, ZO, 0.042, 44), circ(iy, iz, 0.0151, 24)],
                     mat=ALU, bevel=0.002)]
    # flange on the gearbox: it also covers the gearbox's rear end where the case itself is narrower
    obs.append(lib.prism("tcc_flange", hull([(-0.088, 0.712, 0.014), (0.066, 0.712, 0.014), (-0.100, 0.660, 0.012),
                                             (-0.084, 0.566, 0.014), (-0.026, 0.522, 0.014), (0.0, 0.600, 0.010)]), "YZ", x0 + 0.0006,
                         x0 + 0.012, mat=ALU, bevel=0.002))
    lib.boolean_cut(obs[-1], [lib.prism("cut_rr", offset_poly(_ret_rear(), 0.0026), "YZ", x0 - 0.01, x0 + 0.03,
                                        bevel=0)])
    weld(obs[-1])
    tube = lib.prism("tcc_tube", P0, "YZ", X_TWALL[1] - 0.002, x1 - 0.010, holes=[PI], mat=ALU, bevel=0.0015)
    win = lib.prism("cut_pto", lib.rect2d(-0.054, 0.054, -0.050, 0.050, 0.012), "XY", -0.03, 0.03, bevel=0)
    _tf(win, _slant(1.172))
    lib.boolean_cut(tube, [win, _top(lib.box("cut_top", TCV[0] + 0.016, TCV[1] - 0.016, TCV[2] + 0.016, TCV[3] - 0.018,
                                             Z_TC - 0.020, Z_TC + 0.030, bevel=0.0))])
    weld(tube)
    obs.append(tube)
    obs.append(lib.prism("tcc_rear", _tc_outline(0.0006), "YZ", x1 - 0.012, x1,
                         holes=[circ(0, ZC, 0.040, 44), circ(YO, ZO, 0.042, 44), circ(iy, iz, 0.0151, 24)],
                         mat=ALU, bevel=0.003))
    # raised bosses round the rear bores, webs running out from the idler boss (photo of the rear face)
    obs.append(lib.prism("tcc_b1", lobed(0, ZC, 0.0515, 6, 0.0075, w=0.27, phase=0.0), "YZ", x1 - 0.002, x1 + 0.004,
                         holes=[circ(0, ZC, 0.040, 44)], mat=ALU, bevel=0.0012))
    obs.append(lib.prism("tcc_b2", circ(YO, ZO, 0.0600, 56), "YZ", x1 - 0.002, x1 + 0.004,
                         holes=[circ(YO, ZO, 0.042, 44)], mat=ALU, bevel=0.0012))
    obs.append(xring("tcc_b3", x1 - 0.002, x1 + 0.005, 0.0240, 0.0151, iy, iz, mat=ALU))
    for i, (p, q) in enumerate((((iy + 0.010, iz + 0.021), (0.112, 0.650)), ((0.053, 0.6255), (0.136, 0.5985)),
                                ((0.122, 0.645), (0.152, 0.566)), ((0.031, 0.6110), (iy - 0.012, iz + 0.020)),
                                ((iy - 0.022, iz + 0.004), (-0.026, 0.565)), ((iy + 0.023, iz + 0.002), (0.1345, 0.5490)),
                                ((iy, 0.489), (0.1365, 0.5005)), ((iy - 0.011, iz - 0.021), (0.053, 0.4700)),
                                ((0.262, 0.6040), (0.222, 0.5745)))):
        p, q = Vector(p), Vector(q)
        t = (q - p).normalized()
        n = Vector((-t.y, t.x)) * 0.0035
        obs.append(lib.prism(f"tcc_web{i}", [tuple(p + n), tuple(p - n), tuple(q - n), tuple(q + n)], "YZ",
                             x1 - 0.002, x1 + 0.0050 + 0.0005 * i, mat=ALU, bevel=0.0015))
    # ribs along the right flank and under the belly, rim of the two openings
    for i, (y, z, ny, nz) in enumerate(((YO + R_OC, ZO, 1, 0), (YO + 0.64 * R_OC, ZO - 0.77 * R_OC, 0.64, -0.77),
                                        (YO, ZO - R_OC, 0, -1), (iy - 0.18 * R_IC, iz - 0.98 * R_IC, -0.18, -0.98))):
        obs.append(rib_x(f"tcc_rib{i}", x0 + 0.010, x1 - 0.006, y, z, ny, nz, h=0.005, t=0.006, mat=ALU,
                         bevel=0.002))
    # half-round swellings along the block behind the gearbox, two of them for the long bolts (photo)
    thr = []
    for i, (y, z, r, head) in enumerate(((-0.0705, 0.7090, 0.0155, 1), (-0.0400, 0.7180, 0.0085, 0),
                                         (-0.0130, 0.7180, 0.0085, 0), (0.0140, 0.7180, 0.0085, 0),
                                         (0.0400, 0.7180, 0.0085, 0), (0.0640, 0.7090, 0.0150, 1),
                                         (0.2590, 0.5960, 0.0130, 0), (0.2000, 0.4430, 0.0110, 0))):
        obs.append(lib.cyl(f"tcc_col{i}", (X_TWALL[1] - 0.003, y, z), (x1 - (0.004 if head else 0.018), y, z), r, seg=28,
                           mat=ALU, edge=0.003))
        lib.boolean_cut(obs[-1], [lib.prism("cut_in", _tc_outline(-0.0060), "YZ", X_TWALL[1] - 0.006, x1 - 0.011,
                                            bevel=0)])
        weld(obs[-1])
        if head:
            thr.append((x1 - 0.004, y, z))
    rim = lib.prism("tcc_prim", lib.rect2d(-0.070, 0.070, -0.066, 0.066, 0.014), "XY", -0.002, 0.005,
                    holes=[lib.rect2d(-0.054, 0.054, -0.050, 0.050, 0.012)], mat=ALU, bevel=0.0012)
    obs.append(_tf(rim, _slant(1.172)))
    obs.append(lib.cyl("tcc_drain_boss", (1.190, 0.130, 0.4500), (1.190, 0.130, 0.4400), 0.017, seg=24, mat=ALU,
                       edge=0.001))
    obs.append(lib.cyl("tcc_fill_boss", (x1 - 0.002, -0.0230, 0.5410), (x1 + 0.005, -0.0230, 0.5410), 0.016, seg=24,
                       mat=ALU, edge=0.001))
    # cast pad with the part number on the outboard wall (photo)
    obs.append(lib.box("tcc_pad", 1.205, 1.250, YO + R_OC - 0.003, YO + R_OC + 0.0045, 0.536, 0.572, mat=ALU, bevel=0.0015))
    # cup plug of the high/low shift shaft in the front wall
    for i, (p, q) in enumerate(((x0 + 0.001, x0 - 0.006),)):
        obs.append(xring(f"tcc_cp{i}", p, q, 0.0175, 0.0115, *R_RANGE, seg=28, mat=ALU))
        obs.append(lib.cyl(f"tcc_cq{i}", (p, *R_RANGE), ((p + 2 * q) / 3, *R_RANGE), 0.0116, seg=24, mat="zinc"))
    lib.join("transfer_case", obs, asm=a)
    lib.cyl("transfer_drain_plug", (1.190, 0.130, 0.4400), (1.190, 0.130, 0.4330), 0.012, seg=6, mat="zinc", asm=a,
            smooth=None)
    lib.cyl("transfer_filler_plug", (x1 + 0.005, -0.0230, 0.5410), (x1 + 0.012, -0.0230, 0.5410), 0.012, seg=6,
            mat="zinc", asm=a, smooth=None)
    bolts("transfer_to_gearbox_bolts", [(x0 + 0.012, -0.0830, 0.568), (x0 + 0.012, -0.0330, 0.5190)], (1, 0, 0), r=0.0075, h=0.0065, asm=a)

    bolts("transfer_case_long_bolts", thr, (1, 0, 0), r=0.0080, h=0.0070, asm=a)

    # power take-off cover on the slanting left flank (36124)
    pc = Asm("trn_tc_side_cover", "Power take-off cover", GRP, parent=a, out=(0, -0.93, -0.36),
             info={"Purpose": "a winch drive can be bolted on in its place"})
    M = _slant(1.172)
    ol = lib.fillet2d([(-0.070, -0.066), (0.030, -0.066), (0.052, -0.052), (0.070, -0.050), (0.070, 0.050),
                       (0.052, 0.052), (0.030, 0.066), (-0.070, 0.066)], 0.010, 4)
    pk = [lib.prism("pt_pl", ol, "XY", 0.005, 0.0115, mat=ALU, bevel=0.0015),
          lib.prism("pt_dish", lib.rect2d(-0.048, 0.046, -0.042, 0.042, 0.012), "XY", 0.0105, 0.0150,
                    holes=[lib.rect2d(-0.041, 0.039, -0.035, 0.035, 0.008)], mat=ALU, bevel=0.0012)]
    for i, (p, q) in enumerate((((-0.040, -0.034), (0.038, 0.034)), ((-0.040, 0.034), (0.038, -0.034)))):
        p, q = Vector(p), Vector(q)
        t = (q - p).normalized()
        n = Vector((-t.y, t.x)) * 0.0025
        pk.append(lib.prism(f"pt_rib{i}", [tuple(p + n), tuple(p - n), tuple(q - n), tuple(q + n)], "XY", 0.0105,
                            0.0145, mat=ALU, bevel=0.0008))
    for o in pk:
        _tf(o, M)
    lib.join("transfer_pto_cover", pk, asm=pc)
    bolts("transfer_pto_cover_bolts", [tuple(M @ Vector((x, y, 0.0115))) for x, y in (
        (-0.060, -0.055), (0.004, -0.0575), (0.0605, -0.036), (0.0605, 0.036), (0.004, 0.0575), (-0.060, 0.055))],
          tuple(M.to_3x3() @ Vector((0, 0, 1))), r=0.0062, h=0.0055, asm=pc)

    # rear cover of the input bearing: a black dome with six bolts (36122)
    rc = Asm("trn_tc_rear_cover", "Input shaft rear cover", GRP, parent=a, out=(1, 0, 0),
             info={"Covers": "the bearing at the end of the gearbox mainshaft"})
    xr = x1 + 0.004
    fl = lib.prism("rcv_fl", lobed(0, ZC, 0.0500, 6, 0.0060, w=0.24, phase=0.0), "YZ", xr, xr + 0.0075,
                   holes=[circ(0, ZC, 0.036, 44)], mat=BLK, bevel=0.0015)
    dm = xlathe("rcv_dome", [(0.0365, xr + 0.0060), (0.0405, xr + 0.0070), (0.0385, xr + 0.0140),
                             (0.0270, xr + 0.0380), (0.0235, xr + 0.0415), (0, xr + 0.0415), (0, xr + 0.0375),
                             (0.0215, xr + 0.0375), (0.0240, xr + 0.0350), (0.0345, xr + 0.0130), (0.0345, xr + 0.0060)], closed=True, seg=48,
                mat=BLK)
    lib.join("transfer_input_rear_cover", [fl, dm], asm=rc)       # a plain cone (photo)
    bolts("transfer_input_rear_cover_bolts", ring_pts(xr + 0.0075, 0, ZC, 0.0485, 6), (1, 0, 0), r=0.0056, h=0.005,
          asm=rc)

    # top cover: ribbed plate with the bush of the range shift and the breather (36102)
    tv = Asm("trn_tc_top_cover", "Transfer case top cover", GRP, parent=a, out=(0, 0, 1),
             info={"Carries": "the high/low selector and the transfer lever"})
    cx0, cx1, cy0, cy1 = TCV
    z0 = Z_TC + H_CV - 0.0065
    pl = lib.prism("ttc_pl", lib.rect2d(cx0, cx1, cy0, cy1, 0.014), "XY", Z_TC, z0 + 0.0065, mat=ALU, bevel=0.0015,
                   holes=[lib.circle2d(*P_RS, 0.0090, 20)])
    ob = [pl]
    for i, (p, q) in enumerate((((cx0 + 0.016, 0.1700), (cx1 - 0.016, 0.1700)), ((cx0 + 0.016, 0.2330), (cx1 - 0.016, 0.2330)),
                                ((1.190, 0.1300), (1.190, 0.1700)))):
        hx = 0.0025 if p[0] == q[0] else 0.0
        hy = 0.0 if hx else 0.0025
        ob.append(lib.box(f"ttc_r{i}", p[0] - hx, q[0] + hx, p[1] - hy, q[1] + hy, z0 + 0.005, z0 + 0.0095, mat=ALU,
                          bevel=0.001))
    ob.append(lib.ring("ttc_bush", (*P_RS, z0 + 0.002), (*P_RS, z0 + 0.0095), 0.0160, 0.0088, seg=28, mat=ALU))
    _top(lib.join("transfer_top_cover", ob, asm=tv))
    # eight bolts: three along the front and the rear edge, one in the middle of each end (photo)
    _top(bolts("transfer_top_cover_bolts", [(x, y, z0 + 0.0065) for x in (cx0 + 0.008, cx1 - 0.008)
                                            for y in (cy0 + 0.020, 0.179, cy1 - 0.020)]
               + [(1.187, y, z0 + 0.0065) for y in (cy0 + 0.0085, cy1 - 0.0085)], (0, 0, 1), r=0.0056, h=0.005, asm=tv))
    by = 0.112
    _top(lib.join("transfer_breather", [
        lib.cyl("tb_s", (1.240, by, z0 + 0.006), (1.240, by, z0 + 0.0130), 0.0095, seg=6, mat="zinc"),
        lib.cyl("tb_c", (1.240, by, z0 + 0.012), (1.240, by, z0 + 0.0300), 0.0055, seg=20, mat="zinc",
                edge=0.0015)], asm=tv))
    return a


def _tc_gears(tc, ci):
    cin, co = (0.0, ZC), (YO, ZO)
    # input gears on the end of the gearbox mainshaft ----------------------------------------
    a = Asm("trn_tc_input_gear", "Transfer input gears", GRP, parent=tc, out=(1, 0, 0),
            info={"Fitting": "splined to the end of the gearbox mainshaft",
                  "Front Gear": "for the power take-off"})
    gear("transfer_input_gear", X_THIGH[0], X_THIGH[1], 0, ZC, TZ[0], TC_M1, helix=TC_HX, bore=0.0168, asm=a)
    gear("transfer_pto_gear", X_PTO[0], X_PTO[1], 0, ZC, 30, 0.0030, bore=0.0168, asm=a)
    xring("transfer_input_spacer", X_PTO[1] + 0.0005, X_THIGH[0] - 0.0005, 0.0240, 0.0168, mat=BRG, asm=a)
    xring("transfer_input_stopper", 1.0925, X_PTO[0] - 0.0005, 0.0270, 0.0182, mat=BRG, asm=a)
    xring("transfer_input_spacer_rear", X_THIGH[1] + 0.0025, 1.2665, 0.0205, 0.0148, mat=BRG, asm=a)
    bearing("mainshaft_end_bearing", 1.267, 1.285, 0, ZC, 0.040, 0.0146, asm=a)
    xring("transfer_input_lock_washer", 1.2852, 1.2868, 0.0220, 0.0146, mat=ST, asm=a)
    lib.ring("transfer_input_nut", (1.2870, 0, ZC), (1.2975, 0, ZC), 0.0200, 0.0121, seg=6,
             mat="zinc", asm=a, smooth=None)

    # idler ------------------------------------------------------------------------------
    b = Asm("trn_tc_idler", "Idler gear and shaft", GRP, parent=tc, out=(0, 0, -1), info={
        "Construction": "two gears in one piece",
        "Bearings": "needle rollers on a fixed shaft",
    })
    y, z = ci
    ph_b = mesh_phase(TZ[0], 0.0, cin, TZ[1], ci)
    big = gear("tid_big", X_THIGH[0], X_THIGH[1], y, z, TZ[1], TC_M1, helix=-TC_HX, bore=0.031, phase=ph_b)
    small = gear("tid_small", X_TLOW[0], X_TLOW[1], y, z, TZ[2], TC_M2, helix=-TC_HX, bore=0.031)
    body = xlathe("tid_body", [(0.019, 1.1000), (0.030, 1.1000), (0.032, 1.1020), (0.032, 1.2650),
                               (0.030, 1.2670), (0.019, 1.2670)], y, z, closed=True, seg=40, mat=GEAR)
    lib.join("transfer_idler_gear", [body, big, small], asm=b)
    lib.cyl("transfer_idler_shaft", (X_TWALL[0] + 0.0006, y, z), (X_TC + 0.004, y, z), 0.015, seg=24,
            edge=0.001, mat=BRG, asm=b)
    bearing("transfer_idler_bearing_front", 1.104, 1.140, y, z, 0.019, 0.015, roller=True, asm=b)
    bearing("transfer_idler_bearing_rear", 1.226, 1.262, y, z, 0.019, 0.015, roller=True, asm=b)
    xring("transfer_idler_spacer", 1.1405, 1.2255, 0.0188, 0.0152, y, z, mat=STD, asm=b)
    xring("transfer_idler_thrust_washer_front", 1.0955, 1.0995, 0.030, 0.0153, y, z, mat="brass", asm=b)
    xring("transfer_idler_thrust_washer_rear", 1.2675, 1.2725, 0.030, 0.0153, y, z, mat="brass", asm=b)
    xl = X_TC + 0.005
    pl = lib.prism("tid_lock", lib.fillet2d([(y - 0.007, z - 0.030), (y + 0.009, z - 0.030), (y + 0.009, z + 0.012),
                                             (y - 0.007, z + 0.012)], 0.005, 4), "YZ", xl, xl + 0.0035, mat="zinc",
                   bevel=0.0006)
    pb = bolts("tid_lock_bolt", [(xl + 0.0035, y + 0.001, z - 0.0220)], (1, 0, 0), r=0.005, h=0.0042)
    st = lib.cyl("tid_lock_stand", (X_TC + 0.001, y + 0.001, z - 0.0220), (xl, y + 0.001, z - 0.0220), 0.0062, seg=14,
                 mat="zinc")
    lib.join("transfer_idler_shaft_lock_plate", [pl, pb, st], asm=b)

    # output shaft -------------------------------------------------------------------------
    o = Asm("trn_tc_output", "Output shaft with high and low gears", GRP, parent=tc,
            out=(0, 0, -1), info={
                "Rear End": "always drives the rear axle",
                "Front End": "drives the front axle through a sliding clutch sleeve",
            })
    core = shaft("tos_core", [(1.0555, 1.0800, 0.0195), (1.0800, 1.1040, 0.0220), (1.1040, 1.1100, 0.0290),
                              (1.1100, 1.2450, 0.0235), (1.2450, 1.2900, 0.0215), (1.2900, 1.3330, 0.0180),
                              (1.3330, 1.3940, 0.0150), (1.3940, 1.4085, 0.0105)], YO, ZO, mat=ST)
    s1 = toothed("tos_spl_f", (1.0560, YO, ZO), AX, 0.022, 26, 0.0192, 0.0211, r_in=0.0185,
                 square=True, mat=ST)
    s2 = toothed("tos_spl_h", (X_THUB - 0.0095, YO, ZO), AX, 0.019, 32, 0.0237, 0.0256,
                 r_in=0.0228, square=True, mat=ST)
    s3 = toothed("tos_spl_r", (1.3350, YO, ZO), AX, 0.056, 10, 0.0140, 0.0158, r_in=0.0135,
                 square=True, mat=ST)
    lib.join("transfer_output_shaft", [core, s1, s2, s3], asm=o)
    bearing("transfer_output_bearing_front", 1.083, 1.101, YO, ZO, 0.042, 0.0221, asm=o)
    bearing("transfer_output_bearing_rear", 1.267, 1.285, YO, ZO, 0.042, 0.0216, asm=o)
    xring("transfer_output_washer_front", 1.1105, 1.1295, 0.0320, 0.0237, YO, ZO, mat=BRG, asm=o)
    xring("transfer_output_washer_rear", X_TLOW[1] + 0.0005, 1.2445, 0.0380, 0.0237, YO, ZO, mat="brass", asm=o)
    xring("transfer_output_spacer", 1.2455, 1.2665, 0.0300, 0.0217, YO, ZO, mat=BRG, asm=o)
    toothed("speedometer_drive_gear", (1.2960, YO, ZO), AX, 0.014, 6, 0.0192, 0.0225, r_in=0.0181,
            helix=1.1, slices=6, mat=ST, asm=o)

    lo = Asm("trn_tc_low_gear", "Low range gear", GRP, parent=o, out=(1, 0, 0), info={"Ratio": "1.96:1"})
    g = gear("tlow_g", X_TLOW[0], X_TLOW[1], YO, ZO, TZ[3], TC_M2, helix=TC_HX, bore=0.0257,
             phase=mesh_phase(TZ[2], 0.0, ci, TZ[3], co), hub_r=0.038)
    d = dog_teeth("tlow_dog", X_TLOW[0] - 0.0095, X_TLOW[0] + 0.001, 0.040, 0.0257, YO, ZO)
    lib.join("transfer_low_gear", [g, d], asm=lo)
    xring("transfer_low_gear_bush", X_TLOW[0] - 0.009, X_TLOW[1], 0.0256, 0.0236, YO, ZO, mat="brass", asm=lo)
    hi = Asm("trn_tc_high_gear", "High range gear", GRP, parent=o, out=(-1, 0, 0), info={"Ratio": "1.00:1"})
    g = gear("thigh_g", X_THIGH[0], X_THIGH[1], YO, ZO, TZ[0], TC_M1, helix=TC_HX, bore=0.0257,
             phase=mesh_phase(TZ[1], ph_b, ci, TZ[0], co))
    d = dog_teeth("thigh_dog", X_THIGH[1] - 0.001, X_THIGH[1] + 0.0095, 0.040, 0.0257, YO, ZO)
    lib.join("transfer_high_gear", [g, d], asm=hi)
    xring("transfer_high_gear_bush", X_THIGH[0], X_THIGH[1] + 0.009, 0.0256, 0.0236, YO, ZO, mat="brass", asm=hi)

    rs = Asm("trn_tc_range_sleeve", "High/low clutch sleeve", GRP, parent=o, out=(0, 0, 1),
             info={"Positions": "high - neutral - low"})
    dog_teeth("transfer_range_hub", X_THUB - 0.0095, X_THUB + 0.0095, 0.040, 0.0257, YO, ZO, mat=ST, asm=rs)
    ro, q = 0.050, X_THUB
    xlathe("transfer_range_sleeve", [(0.0402, q - 0.0098), (ro, q - 0.0098), (ro, q - 0.0038), (ro - 0.004, q - 0.0038),
                                     (ro - 0.004, q + 0.0038), (ro, q + 0.0038), (ro, q + 0.0098),
                                     (0.0402, q + 0.0098)], YO, ZO, closed=True, seg=56, mat=GEAR, asm=rs)

    fs = Asm("trn_tc_front_sleeve", "Front-drive clutch sleeve", GRP, parent=o, out=(-1, 0, 0),
             info={"Purpose": "couples the front output shaft for four-wheel drive"})
    xf = XF_S
    xlathe("front_drive_clutch_sleeve", [(0.0213, xf - 0.0100), (0.033, xf - 0.0100), (0.033, xf - 0.0035),
                                         (0.029, xf - 0.0035), (0.029, xf + 0.0035), (0.033, xf + 0.0035),
                                         (0.033, xf + 0.0085), (0.0213, xf + 0.0085)], YO, ZO, closed=True,
           seg=48, mat=GEAR, asm=fs)

    # high/low fork on its shaft, turned by the upright shaft in the top cover ----------------
    sf = Asm("trn_tc_shift_forks", "High/low shift fork and shaft", GRP, parent=tc, out=(0, 0, 1))
    fork("transfer_range_fork", X_THUB, ro, R_RANGE, c=co, span=72, t=0.0066, asm=sf)
    ry, rz = R_RANGE
    rail = lib.cyl("trr_rail", (X_TWALL[1] + 0.0005, ry, rz), (X_TC - 0.0125, ry, rz), 0.0071, seg=18, edge=0.001,
                   mat=BRG)
    px, py = P_RS
    blk = [_rotx(lib.box(f"trr_blk{k}", px + dx - 0.003, px + dx + 0.003, ry - 0.011, ry + 0.011, rz - 0.010, rz + 0.024,
                   mat=ST, bevel=0.001), -TILT, ry, rz) for k, dx in enumerate((-0.0105, 0.0105))]
    ry, rz = R_RL
    lib.join("transfer_range_shift_shaft", [rail] + blk, asm=sf)
    up = [lib.cyl("rsu_shaft", (px, py, rz + 0.012), (px, py, Z_TC + H_CV + 0.0105), 0.0086, seg=20, mat=ST, edge=0.001),
          lib.prism("rsu_arm", hull([(px, py, 0.0115), (px, ry, 0.0065)]), "XY", rz + 0.013, rz + 0.021, mat=ST,
                    bevel=0.001)]
    _top(lib.join("transfer_range_selector_shaft", up, asm=sf))
    return ph_b


def _act(ob):
    """The vacuum actuator is drawn standing on top of the output axis, then leaned outboard."""
    return _rotx(ob, math.degrees(A_FD) - 90, YO, ZO)


def _actp(x, u, v):
    """World point of actuator coordinates: u across, v away from the output axis."""
    s, c = math.sin(A_FD), math.cos(A_FD)
    return (x, YO + v * c + u * s, ZO + v * s - u * c)


def _tc_front(tc):
    # housing: a long cone with ribs along it, bolted to the front wall of the case (36115) -------
    a = Asm("trn_tc_front_housing", "Front output housing", GRP, parent=tc, out=(-1, 0, 0),
            info={"Contains": "front output shaft, its bearing and the front-drive clutch"})
    xf, xb = OUT_F[0] + 0.0185, X_TWALL[0]
    prof_ = [(0.0385, xf), (0.0400, xf + 0.0015), (0.0400, xf + 0.026), (0.0430, xf + 0.040), (0.0480, 0.990),
             (0.0600, 1.030), (0.0620, 1.045), (0.0620, xb - 0.006), (0.0540, xb - 0.006), (0.0540, 1.034),
             (0.0410, 0.990), (0.0360, 0.958), (0.0320, 0.9475), (0.0320, 0.931), (0.0280, 0.930),
             (0.0280, 0.9225), (0.0320, 0.9215), (0.0320, xf)]
    shell = xlathe("tfh_shell", prof_, YO, ZO, closed=True, seg=64, mat=ALU)
    fl = lib.prism("tfh_flange", circ(YO, ZO, 0.0655, 64), "YZ", xb - 0.011, xb,
                   holes=[circ(YO, ZO, 0.0540, 56)], mat=ALU, bevel=0.0015)
    # bolts all round except under the actuator
    fb = [(xb - 0.011, YO + 0.0670 * math.cos(A_FD + math.radians(v)), ZO + 0.0670 * math.sin(A_FD + math.radians(v)))
          for v in (40, 80, 120, 160, 200, 240, 280, 320)]
    ears = [lib.cyl(f"tfh_ear{i}", p, (xb, p[1], p[2]), 0.0105, seg=20, mat=ALU, edge=0.0012) for i, p in enumerate(fb)]
    hole = lambda n: _act(lib.box(n, 1.0605, 1.0715, YO - 0.0215, YO + 0.0215, ZO + 0.030, ZO + 0.080, bevel=0.0))
    lib.boolean_cut(shell, [hole("tfh_hole")])
    weld(shell)
    # raised frame of the window the fork reaches through: its foot follows the round housing
    foot = [(YO + 0.0575 * math.sin(math.radians(v)), ZO + 0.0575 * math.cos(math.radians(v))) for v in range(-30, 31, 4)]
    frame = lib.prism("tfh_win", foot + [(YO + 0.030, ZO + 0.0675), (YO - 0.030, ZO + 0.0675)], "YZ", 1.0337, 1.0728, mat=ALU,
                      bevel=0.0)
    _act(frame)
    lib.boolean_cut(frame, [hole("tfh_hole2")])
    weld(frame)
    obs = [shell, fl, frame] + ears
    for i, an in enumerate((90, 130, 170, 210, 250, 290, 330)):
        f = lib.prism(f"tfh_rib{i}", [(xf + 0.004, ZO + 0.037), (xf + 0.030, ZO + 0.037), (0.990, ZO + 0.044),
                                      (1.030, ZO + 0.056), (xb - 0.008, ZO + 0.058), (xb - 0.008, ZO + 0.0690),
                                      (1.030, ZO + 0.0670), (0.985, ZO + 0.0540), (xf + 0.024, ZO + 0.0460),
                                      (xf + 0.004, ZO + 0.0430)], "XZ", YO - 0.0030, YO + 0.0030, mat=ALU,
                      bevel=0.0015)
        obs.append(_rotx(f, an - 90, YO, ZO))
    lib.join("transfer_front_output_housing", obs, asm=a)
    bolts("transfer_front_housing_bolts", fb,
          (-1, 0, 0), r=0.0056, h=0.005, asm=a)
    xring("transfer_front_oil_seal", xf + 0.001, xf + 0.0105, 0.0318, 0.0222, YO, ZO, mat="rubber", asm=a)

    # front output shaft + flange ----------------------------------------------------------
    o = Asm("trn_tc_front_output", "Front output shaft and flange", GRP, parent=tc, out=(-1, 0, 0))
    P = (OUT_F[0], YO, ZO)
    core = shaft("tfo_core", [(P[0] + 0.0005, P[0] + 0.0115, 0.0100), (P[0] + 0.0115, P[0] + 0.0400, 0.0125),
                              (P[0] + 0.0400, 0.9490, 0.0150), (0.9490, 0.9540, 0.0210), (0.9540, 1.0350, 0.0165),
                              (1.0350, 1.0545, 0.0190)], YO, ZO, mat=ST)
    dg = dog_teeth("tfo_dog", 1.0400, 1.0545, 0.0211, 0.0185, YO, ZO, mat=ST)
    sp = toothed("tfo_spl", (P[0] + 0.012, YO, ZO), AX, 0.027, 18, 0.0118, 0.0134, r_in=0.0115,
                 square=True, mat=ST)
    lib.join("transfer_front_output_shaft", [core, dg, sp], asm=o)
    bearing("transfer_front_output_bearing", 0.9315, 0.9475, YO, ZO, 0.0320, 0.0150, asm=o)
    hub = xlathe("tff_hub", [(0.0136, P[0] + 0.0070), (0.0185, P[0] + 0.0070), (0.0185, P[0] + 0.0005),
                             (0.0300, P[0] + 0.0005), (0.0300, P[0] + 0.0100), (0.0220, P[0] + 0.0170),
                             (0.0220, P[0] + 0.0385), (0.0136, P[0] + 0.0385)], YO, ZO, closed=True, seg=48, mat=BLK)
    lib.join("transfer_front_flange", [hub, _sq_flange("tff_sq", P[0], P[0] + 0.0095)], asm=o)
    xring("transfer_front_dust_deflector", P[0] + 0.0115, P[0] + 0.0165, 0.0355, 0.0218, YO, ZO, mat=STD, asm=o)
    lib.ring("transfer_front_flange_nut", (P[0] + 0.0012, YO, ZO), (P[0] + 0.0068, YO, ZO), 0.0165,
             0.0101, seg=6, mat="zinc", asm=o, smooth=None)
    bolts("transfer_front_flange_bolts", [(P[0] + 0.0095, YO + a_ * 0.031, ZO + b_ * 0.031) for a_ in (-1, 1)
                                          for b_ in (-1, 1)], (1, 0, 0), r=0.0062, h=0.0055, washer=False, asm=o)
    return a


def _sq_flange(name, xa, xb, mat=BLK):
    """Four-eared square companion flange on an X axis at the transfer output."""
    p = lib.fillet2d([(-0.0420, -0.0420), (0, -0.0350), (0.0420, -0.0420), (0.0350, 0), (0.0420, 0.0420),
                      (0, 0.0350), (-0.0420, 0.0420), (-0.0350, 0)], 0.0105, 5)
    return lib.prism(name, [(YO + u, ZO + v) for u, v in p], "YZ", xa, xb,
                     holes=[circ(YO, ZO, 0.0185, 32)] + [circ(YO + a * 0.031, ZO + b * 0.031, 0.0052, 12)
                                                         for a in (-1, 1) for b in (-1, 1)], mat=mat, bevel=0.0012)


Y_VP = (0.1605, 0.1755)                               # the two unions on the support, in the cover's frame
X_VP, Z_VP = TCV[0] + 0.0185, Z_TC + H_CV + 0.0165


def _vacuum(tc):
    """Vacuum actuator of the front-wheel drive, on the outboard side of the front housing
    (3612: listed 6903-7709; place and posture after the photos of the 1976 case)."""
    a = Asm("trn_tc_vacuum", "Vacuum front-drive actuator", GRP, parent=tc, out=(0, 0.87, 0.5), info={
        "Purpose": "engages the front axle drive from the cab",
        "Operation": "manifold vacuum on either side of a diaphragm",
    })
    Z = ZO
    fv = 0.0675
    x0, x1 = 1.0330, 1.0770
    pl = lib.prism("va_pl", lib.rect2d(x0, x1, YO - 0.0320, YO + 0.0320, 0.008), "XY", Z + fv, Z + fv + 0.0075,
                   holes=[lib.rect2d(1.0600, 1.0720, YO - 0.0205, YO + 0.0205, 0.002)], mat=ALU, bevel=0.0012)
    ax = Z + 0.090
    bd = lib.prism("va_bd", hull([(YO, ax, 0.0165), (YO - 0.0150, Z + fv + 0.007, 0.004),
                                  (YO + 0.0150, Z + fv + 0.007, 0.004)]), "YZ", x0 + 0.004, x1 - 0.002,
                   holes=[circ(YO, ax, 0.0074, 20)], mat=ALU, bevel=0.002)
    lib.boolean_cut(bd, [lib.box("va_c", 1.0600, 1.0720, YO - 0.0120, YO + 0.0120, Z + 0.060, ax + 0.0105, bevel=0)])
    for o in (pl, bd):
        _act(o)
    # link box beside the window (shift shaft below, push rod of the diaphragm above), the diaphragm
    # housing behind it over the flange; its front is closed by a cover on four bolts
    YS, ZS = _actp(0, 0, 0.090)[1:]
    YD, ZD = ACT_D
    b0, b1 = 0.9850, 1.0345
    ol = hull([(YS, ZS - 0.004, 0.0190), (YS - 0.002, ZS + 0.014, 0.0190), (YD, ZD, 0.0165)])
    box = lib.prism("va_box", ol, "YZ", b0, b1, mat=ALU, bevel=0.0012)
    lib.boolean_cut(box, [lib.prism("va_bi", offset_poly(_clean(ol), -0.0035), "YZ", b0 - 0.01, b1 - 0.0040, bevel=0.0),
                          lib.cyl("va_b1", (b1 - 0.01, YS, ZS), (b1 + 0.01, YS, ZS), 0.0075, seg=24),
                          lib.cyl("va_b2", (b1 - 0.01, YD, ZD), (b1 + 0.01, YD, ZD), 0.0056, seg=24)])
    weld(box)
    R = 0.0375
    nk = xlathe("va_nk", [(0.0056, 1.0335), (0.0120, 1.0335), (0.0120, 1.0420), (0.0170, 1.0445), (R - 0.004, 1.0535), (R, 1.0570),
                          (R, 1.0600), (R + 0.0035, 1.0605), (R + 0.0035, 1.0630), (R - 0.0030, 1.0630), (R - 0.0060, 1.0570),
                          (0.0160, 1.0480), (0.0056, 1.0470)], YD, ZD, closed=True, seg=56, mat=ALU)
    ce = [(YS + 0.0110 * a, ZS + b) for a, b in ((-1, -0.0165), (1, -0.0165))] + [(YD - 0.0090, ZD + 0.0090), (YD + 0.0090, ZD + 0.0090)]
    ears = [lib.cyl(f"va_e{n}", (b0, y, z), (b0 + 0.0120, y, z), 0.0055, seg=16, mat=ALU, edge=0.0008) for n, (y, z) in enumerate(ce)]
    lib.join("vacuum_actuator_body", [pl, bd, box, nk] + ears, asm=a)
    cvp = lib.prism("vacuum_actuator_link_cover", ol, "YZ", b0 - 0.0035, b0, mat=ALU, bevel=0.0012, asm=a)
    bolts("vacuum_actuator_link_cover_bolts", [(b0 - 0.0035, y, z) for y, z in ce], (-1, 0, 0), r=0.0040, h=0.0035, asm=a)
    lib.lathe("vacuum_actuator_plug", [(0, -0.0010), (0.0070, -0.0010), (0.0070, 0.0020), (0.0050, 0.0030), (0, 0.0030)],
              origin=(1.0130, YD + 0.0165, ZD - 0.0040), axis=(0, 1, 0), seg=24, mat="zinc", asm=a)
    cv = [xlathe("va_cv", [(0, 1.0790), (0.0170, 1.0790), (0.0200, 1.0775), (0.0220, 1.0745), (R - 0.0040, 1.0715), (R, 1.0680),
                           (R, 1.0660), (R + 0.0035, 1.0655), (R + 0.0035, 1.0632), (R - 0.0030, 1.0632), (R - 0.0030, 1.0675),
                           (0.0200, 1.0715), (0.0180, 1.0765), (0, 1.0765)], YD, ZD, seg=56, mat=ALU)]
    for n in range(8):                                 # hook bolts round the joint (36414)
        an = math.radians(45 * n + 2)
        y, z = YD + (R + 0.0042) * math.cos(an), ZD + (R + 0.0042) * math.sin(an)
        cv.append(lib.cyl(f"va_hb{n}", (1.0585, y, z), (1.0705, y, z), 0.0018, seg=8, mat="zinc"))
        cv.append(lib.cyl(f"va_hn{n}", (1.0656, y, z), (1.0690, y, z), 0.0036, seg=6, mat="zinc", smooth=None))
        cv.append(lib.box(f"va_hh{n}", 1.0583, 1.0603, y - 0.0030, y + 0.0030, z - 0.0030, z + 0.0030, mat="zinc", bevel=0.0005))
    lib.join("vacuum_actuator_cover", cv, asm=a)
    xlathe("vacuum_actuator_diaphragm", [(0.0055, 1.0630), (0.0220, 1.0630), (0.0260, 1.0655), (0.0300, 1.0640), (0.0344, 1.0631),
                                         (0.0344, 1.0637), (0.0300, 1.0652), (0.0260, 1.0668), (0.0220, 1.0642), (0.0055, 1.0642)],
           YD, ZD, closed=True, seg=48, mat="rubber", asm=a)
    xm = 1.0030                                         # plane of the lever
    rod = lib.cyl("va_rod", (xm - 0.0070, YD, ZD), (1.0690, YD, ZD), 0.0052, seg=18, mat=BRG, edge=0.0008)
    pls = [xring(f"va_disc{n}", p, q, 0.0190, 0.0050, YD, ZD, mat="zinc") for n, (p, q) in enumerate(((1.0610, 1.0629), (1.0643, 1.0660)))]
    lib.join("vacuum_actuator_push_rod", [rod] + pls, asm=a)
    ym, zm = (YS + YD) / 2, (ZS + ZD) / 2
    lv = [lib.prism("fl_l", hull([(YS, ZS, 0.0060), (ym, zm, 0.0075), (YD, ZD, 0.0070)]), "YZ", xm - 0.0025, xm + 0.0025, mat=ST,
                    bevel=0.0008, holes=[]),
          lib.cyl("fl_p", (xm - 0.0060, ym, zm), (xm + 0.0060, ym, zm), 0.0035, seg=14, mat=ST)]
    lib.join("front_drive_shift_link_lever", lv, asm=a)
    _act(lib.cyl("front_drive_shift_shaft", (xm - 0.0090, YO, ax), (1.0740, YO, ax), 0.0070, seg=18, mat=BRG, edge=0.001, asm=a))
    # the fork hangs from the shaft through the window of the housing into the sleeve's groove
    xs = XF_S
    arc = lib.arc2d(YO, Z, 0.0385, 12, 168, 24) + lib.arc2d(YO, Z, 0.0298, 168, 12, 24)
    fk = [lib.prism("vf_band", arc, "YZ", xs - 0.0030, xs + 0.0030, mat=ST, bevel=0.0008),
          lib.prism("vf_neck", [(YO - 0.014, Z + 0.034), (YO + 0.014, Z + 0.034), (YO + 0.0105, ax - 0.004),
                                (YO - 0.0105, ax - 0.004)], "YZ", xs - 0.0030, xs + 0.0030, mat=ST, bevel=0.0008),
          xring("vf_hub", 1.0605, 1.0715, 0.0108, 0.0070, YO, ax, seg=24, mat=ST)]
    for o in fk:
        _act(o)
    lib.join("front_drive_fork", fk, asm=a)
    u = Vector(_actp(0, 0, 1)) - Vector(_actp(0, 0, 0))
    bolts("vacuum_actuator_bolts", [_actp(x, s * 0.0255, fv + 0.0075) for x in (x0 + 0.0060, x1 - 0.0060)
                                    for s in (-1, 1)], tuple(u), r=0.0052, h=0.0048, asm=a)
    # switch of the indicator lamp, screwed into the top of the link box (36410E)
    lib.lathe("front_drive_indicator_switch", [(0, 0.0), (0.0070, 0.0), (0.0070, 0.0030), (0.0090, 0.0030), (0.0090, 0.0075),
                                               (0.0065, 0.0080), (0.0060, 0.0170), (0.0045, 0.0185), (0, 0.0185)],
              origin=(1.0130, YD, ZD + 0.0155), axis=(0, 0, 1), seg=6 * 4, mat="plastic_black", asm=a)

    # two hoses up to the support on the transfer top cover (3613: 36409, 36409A)
    xbr, zb, zc = X_VP, Z_VP, Z_TC + H_CV
    pb = [lib.prism("vs_pl", lib.rect2d(0.1530, 0.1830, zc, zc + 0.0260, 0.005), "YZ", xbr, xbr + 0.0025,
                    holes=[circ(y, zb, 0.0046, 14) for y in Y_VP], mat="zinc", bevel=0.0005),
          lib.box("vs_ft", xbr, xbr + 0.016, 0.1530, 0.1700, zc, zc + 0.0025, mat="zinc", bevel=0.0005)]
    for i, (xc, y, r0) in enumerate(((1.0530, Y_VP[0], 0.0300), (1.0725, Y_VP[1], 0.0300))):
        nd = Vector((0.0, -0.94, 0.34))
        p = Vector((xc, YD, ZD)) + nd * r0
        q = p + nd * 0.0220
        sb = [lib.cyl(f"vs_s{i}", tuple(p), tuple(q), 0.0033, seg=12, mat="zinc")]
        lib.join(f"vacuum_stub_{i}", sb, asm=a)
        dr = (q - p).normalized()
        s = p + dr * 0.0050
        lib.tube(f"vacuum_hose_{i}", [tuple(s + dr * 0.0050), tuple(q + dr * 0.0150), (xc - 0.004, *_tp(y, zb)),
                                      (xbr - 0.0015, *_tp(y, zb))], 0.0052, seg=14, fillet=0.020,
                 fillet_n=14, mat="rubber", asm=a)
        pb.append(lib.cyl(f"vs_f{i}", (xbr - 0.0150, y, zb), (xbr + 0.0080, y, zb), 0.0034, seg=12, mat="zinc"))
        pb.append(lib.cyl(f"vs_h{i}", (xbr + 0.0026, y, zb), (xbr + 0.0090, y, zb), 0.0072, seg=6, mat="zinc",
                          smooth=None))
    pb.append(bolts("vs_b", [(xbr + 0.0110, 0.1615, zc + 0.0025)], (0, 0, 1), r=0.0050, h=0.0045))
    _top(lib.join("vacuum_pipe_support", pb, asm=a))
    return a


SPD = (1.303, YO - 0.0800, ZO + 0.0275)                # mouth of the speedometer cable union


def _speedo(tc):
    a = Asm("trn_tc_speedo", "Speedometer drive", GRP, parent=tc, out=(0, -1, 0),
            info={"Drive": "from a worm on the transfer output shaft"})
    x, z = SPD[0], SPD[2]                              # the sleeve points to the left (photo)
    pin = toothed("spd_pinion", (x, YO + 0.012, z), (0, -1, 0), 0.024, 9, 0.0040, 0.0060, mat=ST)
    sh = lib.cyl("spd_shaft", (x, YO - 0.012, z), (x, YO - 0.078, z), 0.0030, seg=10, mat=ST)
    lib.join("speedometer_driven_gear", [pin, sh], asm=a)
    sl = lib.ring("spd_sleeve", (x, YO - 0.0360, z), (x, YO - 0.0680, z), 0.0086, 0.0034, seg=24, mat="brass")
    un = lib.ring("spd_union", (x, YO - 0.0680, z), (x, YO - 0.0800, z), 0.0075, 0.0034, seg=18, mat="brass")
    lib.join("speedometer_drive_sleeve", [sl, un], asm=a)
    yk = YO - 0.0660
    cl = lib.prism("spd_clamp", lib.fillet2d([(x - 0.0060, z - 0.0070), (x + 0.0060, z - 0.0070),
                                              (x + 0.0060, z + 0.0240), (x - 0.0060, z + 0.0240)], 0.004, 4), "XZ", yk,
                   yk + 0.0025, holes=[lib.circle2d(x, z, 0.0030, 10)], mat="zinc", bevel=0.0005)
    lib.boolean_cut(cl, [lib.cyl("cut", (x, yk - 0.01, z), (x, yk + 0.01, z), 0.0087, seg=24)])
    bb = bolts("spd_bolt", [(x, yk, z + 0.0170)], (0, -1, 0), r=0.0045, h=0.004)
    lib.join("speedometer_sleeve_clamp", [cl, bb], asm=a)
    return a


# ======================================================================================
# what ties the transfer case to the body: speedometer cable, vacuum pipes of the front drive
# ======================================================================================
def _strap(name, x, y, yb, z=Z_CV + 0.0165):
    """Cable clip under a bolt of the gearbox top cover: flat strip with an eye round the cable(s)."""
    ys = y if isinstance(y, tuple) else (y,)
    s = 1 if yb > 0 else -1
    far = max(abs(v) for v in ys)
    ob = [lib.box(f"{name}_s", x - 0.0060, x + 0.0060, *sorted((yb - s * 0.007, s * (far + 0.004))), z, z + 0.0015, mat="zinc",
                  bevel=0.0004)]
    for i, v in enumerate(ys):
        ob.append(lib.ring(f"{name}_r{i}", (x - 0.0060, v, z + 0.0062), (x + 0.0060, v, z + 0.0062), 0.0058, 0.0034, seg=18,
                           mat="zinc"))
    ob.append(bolts(f"{name}_b", [(x, yb, z + 0.0015)], (0, 0, 1), r=0.0055, h=0.0040))
    return ob


def _speedo_cable():
    """83710, from 7608 on one cable: transfer case - over the gearbox - grommet in the firewall - cluster."""
    from . import interior as I
    a = Asm("trn_speedo_cable", "Speedometer cable", GRP, out=(0, -1, 0.4), info={
        "Runs": "from the transfer case to the speedometer", "Turned By": "a worm on the rear output shaft"})
    E = Vector(I.SPEEDO_CABLE_END)
    x, y, z = SPD[0], SPD[1] + YP, SPD[2]
    gy, gz = SPEEDO_HOLE
    xw = S.X_FIREWALL + 0.0020
    zg = Z_CV + 0.0227
    r = 0.0036
    lib.tube("speedometer_cable", [
        (x, y - 0.006, z), (x, YP + 0.045, z), (1.336, YP - 0.085, 0.618), (1.312, YP - 0.150, 0.705), (1.215, YP - 0.150, zg),
        (1.060, YP - 0.135, zg), (0.800, YP - 0.135, zg), (0.740, YP - 0.152, 0.772), (0.655, -0.214, 0.786), (0.630, -0.248, 0.960),
        (0.628, gy + 0.010, 1.085), (0.650, gy, gz), (xw + 0.030, gy, gz), (0.775, E.y + 0.010, E.z - 0.004),
        (E.x - 0.030, E.y, E.z), (E.x - 0.0003, E.y, E.z)], r, seg=12, fillet=0.16, fillet_n=14, mat="rubber_hose", asm=a)
    # knurled union nuts on both threaded stubs (r 0.0075), each with its ferrule on the cable
    for nm, p, d in (("transfer", (x, y, z), (0, 1, 0)), ("meter", tuple(E), (1, 0, 0))):
        k = toothed(f"scn_{nm}", tuple(Vector(p) - Vector(d) * 0.0060), d, 0.0150, 28, 0.0098, 0.0106, r_in=0.0077, mat="zinc")
        f = lib.lathe(f"scf_{nm}", [(0.0035, -0.0170), (0.0056, -0.0170), (0.0056, -0.0060), (0.0097, -0.0060), (0.0097, -0.0006),
                                    (0.0035, -0.0006)], origin=p, axis=d, seg=24, closed=True, mat="zinc")
        lib.join(f"speedometer_cable_nut_{nm}", [k, f], asm=a)
    lib.lathe("speedometer_cable_grommet", [
        (0.0035, -0.0100), (0.0070, -0.0100), (0.0130, -0.0050), (0.0135, -0.0024), (0.0098, -0.0021), (0.0098, 0.0021),
        (0.0135, 0.0024), (0.0130, 0.0045), (0.0070, 0.0070), (0.0035, 0.0070)], origin=(xw, gy, gz), axis=AX, seg=28,
        closed=True, mat="rubber", asm=a)
    lib.join("speedometer_cable_clips", [o for i, xx in enumerate((0.870, 1.038)) for o in _strap(f"scc{i}", xx, YP - 0.135, YP - 0.099)],
             asm=a)
    return a


def _vacuum_pipes():
    """3613: two steel pipes (36481, 36482) from the support on the transfer case to the solenoid valve on the
    body, and the hose that feeds the valve. The diagram gives the parts and their order, not the route."""
    from . import ancillaries as AN
    a = Asm("trn_vacuum_pipes", "Front-drive vacuum pipes", GRP, out=(0, 0.6, 1), info={
        "Runs": "from the valve on the firewall to the actuator on the transfer case"})
    v = Asm("trn_vacuum_valve", "Front-drive vacuum valve", GRP, parent=a, out=(-1, 0, 0.3), info={
        "Type": "two solenoid valves", "Purpose": "sends vacuum to one side of the diaphragm or the other"})
    XW = S.X_FIREWALL - 0.0003
    # valve: two solenoids side by side on a bracket
    yv, zv = (0.287, 0.325), 1.030                      # right of the heater tap and its hoses
    xs = XW - 0.0235
    br = [lib.prism("vv_pl", lib.rect2d(yv[0] - 0.0235, yv[1] + 0.0235, 1.008, 1.086, 0.006), "YZ", XW - 0.0020, XW, mat="zinc", bevel=0.0005),
          lib.box("vv_sh", xs - 0.0140, XW - 0.0010, yv[0] - 0.0195, yv[1] + 0.0195, zv - 0.0020, zv, mat="zinc", bevel=0.0005)]
    br.append(bolts("vv_b", [(XW - 0.0020, y, 1.078) for y in (yv[0] - 0.0165, yv[1] + 0.0165)], (-1, 0, 0), r=0.0050, h=0.0040))
    lib.join("vacuum_valve_bracket", br, asm=v)
    for i, y in enumerate(yv):
        s = [lib.cyl(f"vv_can{i}", (xs, y, zv), (xs, y, zv + 0.0360), 0.0155, seg=32, mat=BLK, edge=0.0015),
             lib.cyl(f"vv_cap{i}", (xs, y, zv + 0.0360), (xs, y, zv + 0.0420), 0.0110, seg=24, mat="zinc", edge=0.0010),
             lib.cyl(f"vv_low{i}", (xs, y, zv - 0.0130), (xs, y, zv - 0.0020), 0.0090, seg=20, mat="zinc", edge=0.0010),
             lib.cyl(f"vv_p{i}", (xs, y, zv - 0.0270), (xs, y, zv - 0.0125), 0.0032, seg=12, mat="brass"),
             lib.box(f"vv_c{i}", xs - 0.0215, xs - 0.0140, y - 0.0060, y + 0.0060, zv + 0.0100, zv + 0.0240, mat="plastic_black",
                     bevel=0.0010)]
        lib.join(f"vacuum_solenoid_{i}", s, asm=v)
    ym = sum(yv) / 2
    lib.join("vacuum_valve_manifold", [
        lib.cyl("vv_m", (xs, yv[0] - 0.004, zv + 0.0480), (xs, yv[1] + 0.004, zv + 0.0480), 0.0062, seg=18, mat="zinc", edge=0.0008),
        *[lib.cyl(f"vv_mp{i}", (xs, y, zv + 0.0415), (xs, y, zv + 0.0480), 0.0040, seg=14, mat="zinc") for i, y in enumerate(yv)],
        lib.cyl("vv_mn", (xs, ym, zv + 0.0500), (xs, ym, zv + 0.0700), 0.0034, seg=12, mat="brass")], asm=v)
    # pipes: rubber sleeve on the valve's nipple, down the firewall, back over the gearbox, a turn down into the support
    rp, zg = 0.0032, Z_CV + 0.0227
    yf = (0.114, 0.129)                                # under the arch of the firewall
    xl = XW - 0.0110                                   # along the foot of the firewall
    yg = (YP + 0.158, YP + 0.173)                      # along the gearbox
    nuts = []
    for i in (0, 1):
        ye, ze = _tp(Y_VP[i], Z_VP)
        ye, yb = ye + YP, yg[i]
        xt = X_VP + 0.040 + 0.011 * (1 - i)
        lib.tube(f"vacuum_pipe_{i}", [
            (xs, yv[i], zv - 0.0285), (xs, yv[i], 0.860), (xl, yv[i], 0.830), (xl, yv[i], 0.808 - 0.011 * i), (xl, yf[i], 0.808 - 0.011 * i),
            (0.715, yf[i], 0.784), (0.790, yb, zg), (1.060, yb, zg), (xt - 0.030, ye, zg - 0.002), (xt, ye, zg - 0.030),
            (xt, ye, ze), (X_VP + 0.0050, ye, ze)], rp, seg=12, fillet=0.024, fillet_n=8, mat="zinc", asm=a)
        lib.tube(f"vacuum_pipe_sleeve_{i}", [(xs, yv[i], zv - 0.0150), (xs, yv[i], zv - 0.0290 - 0.010)], 0.0054, seg=14,
                 mat="rubber", asm=a)
        nuts.append(lib.cyl(f"vpn{i}", (X_VP + 0.0092, ye, ze), (X_VP + 0.0165, ye, ze), 0.0064, seg=6, mat="zinc", smooth=None))
    lib.join("vacuum_pipe_nuts", nuts, asm=a)
    cl = _strap("vpc", 0.955, yg, YP + 0.099)
    cl += [lib.box("vpf", xs - 0.0015, XW, yv[0] - 0.0060, yv[1] + 0.0060, 0.938, 0.9395, mat="zinc", bevel=0.0004),
           lib.box("vpg", XW - 0.0015, XW, yv[0] - 0.0060, yv[1] + 0.0060, 0.9300, 0.9530, mat="zinc", bevel=0.0004)]
    for i, y in enumerate(yv):
        cl.append(lib.ring(f"vpr{i}", (xs, y, 0.9330), (xs, y, 0.9440), 0.0056, 0.0034, seg=18, mat="zinc"))
    cl.append(bolts("vpb", [(XW - 0.0015, sum(yv) / 2, 0.9470)], (-1, 0, 0), r=0.0045, h=0.0035))
    lib.join("vacuum_pipe_clips", cl, asm=a)
    # feed: tee on the booster's vacuum hose, a thin hose over the wiper motor to the valve
    by, bz = AN.BOOST_Y, S.P_BRAKE_BOOSTER[2]
    ty, tz, tx = by + 0.060 * math.cos(math.radians(30)), bz + 0.060 * math.sin(math.radians(30)), 0.500
    lib.join("vacuum_tee", [
        lib.ring("vt_r", (tx - 0.013, ty, tz), (tx + 0.013, ty, tz), 0.0108, 0.0080, seg=24, mat="plastic_black"),
        lib.cyl("vt_n", (tx, ty + 0.0090, tz), (tx, ty + 0.0280, tz), 0.0034, seg=12, mat="plastic_black")], asm=a)
    lib.tube("vacuum_feed_hose", [
        (tx, ty + 0.0130, tz), (tx + 0.004, ty + 0.050, tz + 0.012), (0.592, -0.270, 1.120), (0.640, -0.150, 1.168),
        (xs, 0.020, 1.176), (xs, ym - 0.040, 1.176), (xs, ym, 1.160), (xs, ym, zv + 0.0555)], 0.0052, seg=14, fillet=0.16, fillet_n=14, mat="rubber", asm=a)
    return a


# ======================================================================================
# parking brake on the rear output
# ======================================================================================
def _brake(tc):
    a = Asm("trn_brake", "Parking brake", GRP, parent=tc, out=(1, 0, 0), info={
        "Type": "drum, on the rear output of the transfer case",
        "Operation": "mechanical, by cable from the handbrake",
    })
    xc, xp = X_TC + 0.004, X_BP
    # the long rear output retainer (36132): bolted to the case, the backing plate to its rear end
    fl = lib.prism("rrt_fl", lobed(YO, ZO, 0.0530, 5, 0.0085, w=0.26, phase=math.radians(35)), "YZ", xc, xc + 0.010,
                   holes=[circ(YO, ZO, 0.0400, 48)], mat=BLK, bevel=0.0015)
    bd = xlathe("rrt_bd", [(0.0400, xc + 0.001), (0.0480, xc + 0.001), (0.0480, xc + 0.012), (0.0400, xc + 0.034),
                           (0.0400, xp - 0.0080), (0.0440, xp - 0.0075), (0.0440, xp), (0.0272, xp),
                           (0.0272, xp - 0.0130), (0.0330, xp - 0.0170), (0.0400, xc + 0.012)], YO, ZO, closed=True,
                seg=56, mat=BLK)
    xs, zs = SPD[0], SPD[2]                            # speedometer boss
    lib.boolean_cut(bd, [lib.cyl("bs", (xs, YO - 0.0200, zs), (xs, YO - 0.0630, zs), 0.0135, seg=28),
                         lib.cyl("bs2", (xs, YO - 0.0300, zs + 0.0170), (xs, YO - 0.0630, zs + 0.0170), 0.0065,
                                 seg=18)], op="UNION")
    lib.boolean_cut(bd, [xlathe("bsc", [(0, xc - 0.004), (0.0394, xc - 0.004), (0.0394, xc + 0.0123),
                                        (0.0326, xp - 0.0175), (0, xp - 0.0175)], YO, ZO, seg=48),
                         lib.cyl("bs3", (xs, YO - 0.0100, zs), (xs, YO - 0.0700, zs), 0.0088, seg=24)])
    ob = [fl, bd]
    for k in (0, 2, 3, 4):                             # the speedometer boss takes the place of the fifth
        ob.append(_rotx(lib.prism(f"rrt_rib{k}", [(xc + 0.008, ZO + 0.040), (xc + 0.008, ZO + 0.0530),
                                                  (xp - 0.004, ZO + 0.0435), (xp - 0.004, ZO + 0.0385)], "XZ",
                                  YO - 0.0025, YO + 0.0025, mat=BLK, bevel=0.001), 72 * k - 19, YO, ZO))
    lib.join("transfer_rear_output_retainer", ob, asm=a)
    bolts("transfer_rear_output_retainer_bolts", ring_pts(xc + 0.010, YO, ZO, 0.0555, 5, math.radians(35)), (1, 0, 0),
          r=0.0060, h=0.0055, asm=a)
    xring("transfer_rear_oil_seal", xp - 0.011, xp - 0.002, 0.0271, 0.0222, YO, ZO, mat="rubber", asm=a)

    # backing plate: dished, with a turned rim that the drum runs in
    R = 0.1005
    cy, cz = HB_L[1] - YO, HB_L[2] - ZO
    bp = lib.prism("bbp_pl", circ(YO, ZO, 0.0985, 72), "YZ", xp, xp + 0.0030,
                   holes=[circ(YO, ZO, 0.0300, 36), circ(HB_L[1], HB_L[2], 0.0078, 16)], mat=BLK, bevel=0.0006)
    rm = xlathe("bbp_rim", [(0.0975, xp), (0.1035, xp), (0.1060, xp + 0.0025), (0.1060, xp + 0.0100), (0.1040, xp + 0.0100),
                            (0.1040, xp + 0.0035), (0.0975, xp + 0.0030)], YO, ZO, closed=True, seg=72, mat=BLK)
    lib.join("brake_backing_plate", [bp, rm], asm=a)
    bolts("brake_backing_plate_bolts", ring_pts(xp + 0.0030, YO, ZO, 0.0365, 4, 0.785), (1, 0, 0), r=0.0055,
          h=0.0045, asm=a)

    xa, xb = 1.3520, 1.3880
    xm = (xa + xb) / 2
    sh = Asm("trn_brake_shoes", "Brake shoes", GRP, parent=a, out=(1, 0, 0), info={
        "Quantity": "2", "Opened By": "a lever and strut pulled by the cable"})
    for nm, a0, a1 in (("left", 102, 258), ("right", -78, 78)):
        rim = lib.prism(f"shoe_rim_{nm}", lib.arc2d(YO, ZO, 0.0895, a0, a1, 28)
                        + lib.arc2d(YO, ZO, 0.0868, a1, a0, 28), "YZ", xa, xb, mat="trn_shoe", bevel=0.0006)
        lin = lib.prism(f"shoe_lining_{nm}", lib.arc2d(YO, ZO, 0.0932, a0 + 10, a1 - 10, 28)
                        + lib.arc2d(YO, ZO, 0.0893, a1 - 10, a0 + 10, 28), "YZ", xa + 0.002, xb - 0.002,
                        mat="trn_lining", bevel=0.0006)
        web = lib.prism(f"shoe_web_{nm}", lib.arc2d(YO, ZO, 0.0872, a0 - 3, a1 + 3, 28)
                        + lib.arc2d(YO, ZO, 0.0665, a1 - 1, a0 + 1, 28), "YZ", xm - 0.0022, xm + 0.0022, mat="trn_shoe",
                        bevel=0.0006)
        lib.join(f"brake_shoe_{nm}", [rim, lin, web], asm=sh)
    # anchor pin at the top with the two return springs, hold-down cups at mid height
    anc = [lib.cyl("ban_pin", (xp + 0.003, YO, ZO + 0.0780), (xm + 0.0085, YO, ZO + 0.0780), 0.0075, seg=20, mat=ST),
           lib.cyl("ban_plate", (xm + 0.0035, YO, ZO + 0.0780), (xm + 0.0058, YO, ZO + 0.0780), 0.0135, seg=24, mat="zinc"),
           lib.cyl("ban_head", (xm + 0.0058, YO, ZO + 0.0780), (xm + 0.0105, YO, ZO + 0.0780), 0.0095, seg=6, mat=ST,
                   smooth=None)]
    lib.join("brake_anchor_pin", anc, asm=sh)
    for s, nm in ((-1, "left"), (1, "right")):
        p = Vector((xm + 0.0075, YO + s * 0.0120, ZO + 0.0745))
        q = Vector((xm + 0.0075, YO + s * 0.0560, ZO + 0.0500))
        e = (q - p).normalized()
        sp = lib.spring(f"bsp_{nm}", tuple(p + e * 0.016), 0.0038, 0.0009, 0.027, turns=13, seg=6, per_turn=12,
                        axis=tuple(e), mat=ST)
        hk = [lib.tube(f"bsh_{nm}{k}", [tuple(u), tuple(v)], 0.0009, seg=6, mat=ST)
              for k, (u, v) in enumerate(((p, p + e * 0.016), (p + e * 0.043, q)))]
        pn = lib.cyl(f"bsk_{nm}", (xm + 0.0015, q.y, q.z), (xm + 0.0085, q.y, q.z), 0.0016, seg=8, mat=ST)
        lib.join(f"brake_return_spring_{nm}", [sp, pn] + hk, asm=sh)
        hd = [lib.cyl(f"bhd_{nm}", (xm + 0.0022, YO + s * 0.0765, ZO - 0.006), (xm + 0.0085, YO + s * 0.0765, ZO - 0.006),
                      0.0068, seg=18, mat="zinc", edge=0.001),
              lib.cyl(f"bhp_{nm}", (xp + 0.003, YO + s * 0.0765, ZO - 0.006), (xm + 0.0105, YO + s * 0.0765, ZO - 0.006),
                      0.0018, seg=8, mat=ST)]
        lib.join(f"brake_shoe_hold_down_{nm}", hd, asm=sh)
    # adjuster with its star wheel at the bottom, spring above it
    za = ZO - 0.0775
    ad = [lib.cyl("bad_tube", (xm, YO - 0.0205, za), (xm, YO + 0.0205, za), 0.0052, seg=16, mat="zinc"),
          toothed("bad_star", (xm, YO - 0.0030, za), (0, 1, 0), 0.0060, 14, 0.0092, 0.0118, mat="zinc")]
    lib.join("brake_adjuster", ad, asm=sh)
    lib.spring("brake_lower_spring", (xm + 0.0060, YO - 0.0270, ZO - 0.0600), 0.0036, 0.0009, 0.054, turns=20, seg=6,
               per_turn=10, axis=(0, 1, 0), mat=ST, asm=sh)
    # lever on the right shoe, strut to the left one, inner cable from the plate to the lever's foot
    xl = xm - 0.0052
    foot = (YO + 0.0430, ZO - 0.0440)
    lv = lib.prism("blv", lib.fillet2d([(YO + 0.0440, ZO + 0.0640), (YO + 0.0340, ZO + 0.0520), (YO + 0.0420, ZO + 0.0400),
                                        (YO + 0.0500, ZO + 0.0100), (YO + 0.0490, ZO - 0.0250), (YO + 0.0380, ZO - 0.0430),
                                        (YO + 0.0420, ZO - 0.0510), (YO + 0.0520, ZO - 0.0450), (YO + 0.0620, ZO - 0.0250),
                                        (YO + 0.0640, ZO + 0.0100), (YO + 0.0580, ZO + 0.0500)], 0.005, 4), "YZ",
                   xl - 0.0016, xl + 0.0016, mat="zinc", bevel=0.0005)
    pv = lib.cyl("blv_pin", (xl - 0.0035, YO + 0.0475, ZO + 0.0520), (xm + 0.0026, YO + 0.0475, ZO + 0.0520), 0.0042,
                 seg=14, mat=ST)
    lib.join("brake_operating_lever", [lv, pv], asm=sh)
    lib.prism("brake_strut", lib.fillet2d([(YO - 0.0600, ZO + 0.0380), (YO + 0.0400, ZO + 0.0380), (YO + 0.0400, ZO + 0.0480),
                                           (YO - 0.0540, ZO + 0.0480)], 0.002, 3), "YZ", xl - 0.0050, xl - 0.0022,
              mat="zinc", bevel=0.0005, asm=sh)
    p0 = Vector((xp + 0.0060, HB_L[1] + 0.0075, HB_L[2] + 0.0005))
    p1 = Vector((xl, foot[0] - 0.0015, foot[1] + 0.0005))
    wire = [lib.tube("bcw", [tuple(p0), tuple(p1)], 0.0013, seg=8, mat=ST),
            lib.cyl("bce", (xl - 0.0045, foot[0], foot[1]), (xl + 0.0045, foot[0], foot[1]), 0.0036, seg=12, mat="zinc")]
    e = (p1 - p0).normalized()
    wire.append(lib.spring("bcs", tuple(p0 + e * 0.012), 0.0042, 0.0010, (p1 - p0).length - 0.026, turns=22, seg=6,
                           per_turn=10, axis=tuple(e), mat=ST))
    lib.join("brake_inner_cable", wire, asm=sh)
    d = Vector(HB_DIR).normalized()
    H = Vector(HB_L)
    lib.lathe("brake_cable_end_socket", [(0.0048, -0.004), (0.0100, -0.004), (0.0100, 0.002), (0.0072, 0.003),
                                         (0.0072, 0.0090), (0.0020, 0.0090), (0.0020, 0.0005), (0.0048, 0.0005)],
              origin=tuple(H), axis=tuple(d), seg=20, closed=True, mat="zinc", asm=a)

    dr = Asm("trn_brake_drum", "Brake drum and output flange", GRP, parent=a, out=(1, 0, 0),
             info={"Mounting": "on the rear output flange, the propeller shaft bolts to its face"})
    P = (OUT_R[0], YO, ZO)
    xe = P[0]
    xf = xe - 0.0085
    xlathe("brake_drum", [(0.0942, 1.3475), (0.1015, 1.3475), (0.1020, 1.3530), (0.0990, 1.3545), (0.0990, 1.3590),
                          (0.1020, 1.3605), (0.1020, 1.3670), (0.0985, 1.3690), (0.0985, xe - 0.0110),
                          (0.0960, xe - 0.0030), (0.0930, xe), (0.0240, xe), (0.0240, xf), (0.0942, xf)], YO, ZO,
           closed=True, seg=80, mat=BLK, asm=dr)
    xlathe("transfer_rear_flange", [(0.0160, 1.3335), (0.0220, 1.3335), (0.0220, xf - 0.0160), (0.0290, xf - 0.0095),
                                    (0.0510, xf - 0.0095), (0.0510, xf), (0.0160, xf)], YO, ZO, closed=True, seg=48,
           mat=STD, asm=dr)
    lib.ring("transfer_rear_flange_nut", (xf - 0.0035, YO, ZO), (xe - 0.0005, YO, ZO), 0.0155, 0.0106, seg=6,
             mat="zinc", asm=dr, smooth=None)
    bolts("transfer_rear_flange_bolts", [(xf - 0.0095, YO + a_ * 0.031, ZO + b_ * 0.031) for a_ in (-1, 1) for b_ in (-1, 1)],
          (-1, 0, 0), r=0.0064, h=0.0050, washer=False, asm=dr)
    # the four studs stay in the drum when the propeller shaft comes off (photo)
    lib.join("brake_drum_studs", [lib.cyl(f"bds{a_}{b_}", (xe - 0.006, YO + a_ * 0.031, ZO + b_ * 0.031),
                                          (xe + 0.0180, YO + a_ * 0.031, ZO + b_ * 0.031), 0.0045, seg=16, mat="zinc",
                                          edge=0.0008) for a_ in (-1, 1) for b_ in (-1, 1)], asm=dr)
    lib.bolt_circle("brake_drum_screws", (xe - 0.0006, YO, ZO), AX, 0.066, 2, 0.005, 0.0016, hexagon=False, mat="zinc",
                    asm=dr)
    return a


# ======================================================================================
# transfer lever (3611: bent rod, long lower arm, rod to the selector on the top cover)
# ======================================================================================
def _transfer_lever(tc):
    px, py, pz = S.P_TRANSFER_LEVER
    py += 0.016
    yl = Y_TC + (py - Y_TC) / math.cos(math.radians(TILT))   # the bracket's place in the cover's frame
    zp = _tp(yl, Z_TC + H_CV)[1]                              # top of the cover under the pivot
    a = Asm("trn_transfer_lever", "Transfer lever", GRP, parent=tc, out=(0, 0, 1), info={
        "Selects": "high range, neutral or low range",
        "Position": "on the floor, to the right of the gear lever",
    })
    obs = [_top(lib.box("tlb_base", px - 0.0200, px + 0.0200, yl - 0.0180, yl + 0.0290, Z_TC + H_CV, Z_TC + H_CV + 0.0030, mat=STD,
                        bevel=0.0008))]
    for s in (-1, 1):
        obs.append(lib.prism(f"tlb_ear{s}", hull([(px, pz, 0.0115), (px - 0.0180, zp - s * 0.0057 + 0.002, 0.002),
                                                  (px + 0.0180, zp - s * 0.0057 + 0.002, 0.002)]), "XZ", py + s * 0.0205 - 0.0015,
                             py + s * 0.0205 + 0.0015, holes=[lib.circle2d(px, pz, 0.0064, 14)], mat=STD, bevel=0.0006))
    lib.join("transfer_lever_bracket", obs, asm=a)
    _top(bolts("transfer_lever_bracket_bolts", [(px + s * 0.0145, yl + 0.004, Z_TC + H_CV + 0.0030) for s in (-1, 1)], (0, 0, 1),
               r=0.0048, h=0.004, asm=a))
    lib.join("transfer_lever_pivot_shaft", [
        lib.cyl("tlp_s", (px, py - 0.0270, pz), (px, py + 0.0270, pz), 0.0062, seg=16, mat="zinc", edge=0.0008),
        lib.ring("tlp_w", (px, py + 0.0222, pz), (px, py + 0.0238, pz), 0.0105, 0.0063, seg=20, mat="zinc")], asm=a)
    end, bend = Vector((1.088, 0.122, 0.985)), (px - 0.004, py - 0.012, 0.872)
    rod = lib.tube("tl_rod", [(px, py, pz + 0.008), bend, (1.116, 0.104, 0.925), tuple(end)], 0.0068, seg=14, fillet=0.035,
                   mat="paint_chassis")
    d = (end - Vector((1.116, 0.104, 0.925))).normalized()
    hub = lib.ring("tl_hub", (px, py - 0.0180, pz), (px, py + 0.0180, pz), 0.0125, 0.0064, seg=24, mat=BLK)
    sx, sy = P_RS
    ya = 0.137                                          # outer end of the selector arm, in the cover's frame
    zl = Z_TC + H_CV + 0.0055
    zr = _tp(ya, zl)[1] + 0.0145
    low = lib.prism("tl_low", hull([(px, pz - 0.0140, 0.0070), (px, zr, 0.0055)]), "XZ", py - 0.0035, py + 0.0035, mat=BLK,
                    bevel=0.0008)
    lib.join("transfer_lever_arm", [rod, hub, low], asm=a)
    # pear-shaped knob with the H2-H4-N-L4 disc on top
    lib.lathe("transfer_lever_knob", [(0.0070, -0.012), (0.0098, -0.012), (0.0110, -0.004), (0.0165, 0.006),
                                      (0.0200, 0.017), (0.0195, 0.027), (0.0160, 0.0345), (0.0125, 0.0365),
                                      (0.0120, 0.0355), (0, 0.0355), (0, 0.004), (0.0070, 0.004)],
              origin=tuple(end), axis=tuple(d), seg=32, closed=True, mat="plastic_black", asm=a)
    lib.lathe("transfer_lever_knob_disc", [(0, 0.0357), (0.0119, 0.0357), (0.0117, 0.0366), (0, 0.0366)], origin=tuple(end),
              axis=tuple(d), seg=28, mat="trn_alu", asm=a)
    # rod to the selector lever on the upright shaft
    _top(lib.join("transfer_selector_lever", [
        lib.prism("tsl_p", hull([(sx, sy, 0.0135), (sx, ya, 0.0080)]), "XY", zl - 0.0035, zl + 0.0025, mat=STD,
                  bevel=0.0008, holes=[lib.circle2d(sx, sy, 0.0087, 18)]),
        lib.cyl("tsl_b", (sx - 0.0145, sy + 0.004, zl), (sx - 0.0105, sy + 0.004, zl), 0.0036, seg=6, mat="zinc", smooth=None)],
        asm=a))
    yr, ye = py + 0.0120, _tp(ya, zl)[0]
    lib.join("transfer_lever_rod", [
        lib.tube("tlr_r", [(px, yr, zr), (px + 0.030, yr, zr), (sx - 0.020, ye, zr), (sx, ye, zr)], 0.0040, seg=12, mat="zinc"),
        lib.cyl("tlr_e0", (px, py + 0.0030, zr), (px, yr + 0.0040, zr), 0.0052, seg=14, mat="zinc", edge=0.0006),
        lib.cyl("tlr_n", (px + 0.016, yr, zr), (px + 0.024, yr, zr), 0.0068, seg=6, mat="zinc", smooth=None),
        lib.cyl("tlr_t", (sx, ye, zr - 0.0140), (sx, ye, zr), 0.0040, seg=12, mat="zinc"),
        lib.sphere("tlr_s", (sx, ye, zr), 0.0075, seg=16, rings=8, mat="zinc")], asm=a)
    return a


# ======================================================================================
# propeller shafts
# ======================================================================================
UJ = 0.042          # flange face -> universal-joint centre
TUBE_R = 0.0315
CUP_R = 0.0132


def _yoke(name, C, zdir, xdir, kind, asm, mat="paint_chassis"):
    """U-joint yoke. Local Z points from the joint centre towards the yoke's own shaft/flange,
    the two ears (bored for the bearing cups) sit on the local X axis."""
    M = _frame(C, zdir, xdir)
    hw = 0.0165
    pr = [(hw, 0.026), (-hw, 0.026)] + lib.arc2d(0, 0, hw, 180, 360, 12)
    obs = []
    for s in (-1, 1):
        obs.append(lib.prism(f"{name}_ear{s}", pr, "YZ", s * 0.0275, s * 0.0395,
                             holes=[lib.circle2d(0, 0, CUP_R + 0.0002, 20)], mat=mat,
                             bevel=0.0015))
    obs.append(lib.box(name + "_bridge", -0.0395, 0.0395, -hw, hw, 0.021, 0.032, mat=mat,
                       bevel=0.003))
    if kind == "flange_sq":         # four ears, like the companion flanges of both axles and the transfer
        obs.append(lib.lathe(name + "_neck", [(0, 0.028), (0.025, 0.028), (0.029, UJ - 0.009),
                                              (0.029, UJ - 0.004), (0, UJ - 0.004)],
                             axis=(0, 0, 1), seg=44, mat=mat))
        ol = lib.fillet2d([(-0.0430, -0.0430), (0, -0.0345), (0.0430, -0.0430), (0.0345, 0), (0.0430, 0.0430),
                           (0, 0.0345), (-0.0430, 0.0430), (-0.0345, 0)], 0.0110, 5)
        obs.append(lib.prism(name + "_fl", ol, "XY", UJ - 0.0095, UJ, mat=mat, bevel=0.0010,
                             holes=[lib.circle2d(0, 0, 0.0185, 28)]
                             + [lib.circle2d(sa * 0.031, sb * 0.031, 0.0052, 12)
                                for sa in (-1, 1) for sb in (-1, 1)]))
    elif kind == "weld":
        obs.append(lib.lathe(name + "_neck", [(0, 0.028), (0.0285, 0.028), (0.0295, 0.044),
                                              (TUBE_R - 0.0005, 0.049), (TUBE_R - 0.0005, 0.060),
                                              (0, 0.060)], axis=(0, 0, 1), seg=40, mat=mat))
    else:  # slip yoke: long sleeve with an internal spline
        obs.append(lib.lathe(name + "_sleeve", [(0, 0.028), (0.0265, 0.028), (0.0265, 0.042),
                                                (0.0215, 0.048), (0.0215, 0.108), (0.0225, 0.108),
                                                (0.0225, 0.120), (0.0172, 0.120), (0.0172, 0.062),
                                                (0, 0.062)], axis=(0, 0, 1), seg=40, mat=mat))
    for o in obs:
        _tf(o, M)
    return lib.join(name, obs, asm=asm)


def _ujoint(key, sfx, ru, C, a1, a2, parent):
    """Spider with its four bearing cups and circlips, as separate parts."""
    ua = Asm(f"{key}_uj_{sfx}", f"Universal joint, {ru}", GRP, parent=parent, out=(0, -1, 0),
             info={"Bearings": "4 needle-roller cups, held by circlips"})
    C = Vector(C)
    axes = (Vector(a1).normalized(), Vector(a2).normalized())
    obs = [lib.sphere(f"{key}_sp_c_{sfx}", tuple(C), 0.0150, seg=16, rings=8, mat=ST)]
    for i, ax in enumerate(axes):
        obs.append(lib.cyl(f"{key}_sp_arm{i}_{sfx}", tuple(C - ax * 0.0262), tuple(C + ax * 0.0262),
                           0.0092, seg=16, mat=ST))
    lib.join(f"{key}_spider_{sfx}", obs, asm=ua)
    clips = []
    k = 0
    for ax in axes:
        for s in (-1, 1):
            k += 1
            lib.cyl(f"{key}_bearing_cup_{sfx}{k}", tuple(C + ax * s * 0.0264),
                    tuple(C + ax * s * 0.0395), CUP_R, seg=20, edge=0.0008, mat=BRG, asm=ua)
            clips.append(lib.ring(f"{key}_clip_{sfx}{k}", tuple(C + ax * s * 0.0397),
                                  tuple(C + ax * s * 0.0409), 0.0150, 0.0098, seg=20, mat=STD))
    lib.join(f"{key}_circlips_{sfx}", clips, asm=ua)
    # grease nipple between two arms of the spider
    g = (axes[0] + axes[1]).normalized()
    nb = lib.cyl(f"{key}_spn_b{sfx}", tuple(C + g * 0.0130), tuple(C + g * 0.0185), 0.0036, seg=6, mat="zinc",
                 smooth=None)
    nn = lib.cyl(f"{key}_spn_n{sfx}", tuple(C + g * 0.0185), tuple(C + g * 0.0225), 0.0022, seg=8, mat="zinc")
    lib.join(f"{key}_spider_grease_nipple_{sfx}", [nb, nn], asm=ua)
    return ua


def _propshaft(key, label, P_tc, n_tc, P_ax, n_ax, info, slip="tc"):
    """P_*: flange faces (transfer case / axle pinion); n_*: unit vectors from each flange face towards
    the shaft. slip: the end that carries the sliding joint (photos: front shaft at the transfer case,
    rear shaft at the axle)."""
    top = Asm(key, label, GRP, out=(0, 0, -1), info=info)
    E = {"tc": (Vector(P_tc), Vector(n_tc)), "ax": (Vector(P_ax), Vector(n_ax))}
    side, up = Vector((0, 1, 0)), Vector((0, 0, 1))
    J = {k: p + n * UJ for k, (p, n) in E.items()}
    other = "ax" if slip == "tc" else "tc"
    A, B = J[slip], J[other]
    v = (B - A).normalized()
    L = (B - A).length
    w = v.cross(side).normalized()
    sd = (side - v * side.dot(v)).normalized()
    rb = 0.031 * math.sqrt(2)
    for sfx, ru in (("tc", "transfer end"), ("ax", "axle end")):
        n, C = E[sfx][1], J[sfx]
        fa = Asm(f"{key}_flange_{sfx}", f"Flange yoke, {ru}", GRP, parent=top, out=tuple(-n))
        _yoke(f"{key}_flange_yoke_{sfx}", C, -n, up, "flange_sq", fa)
        fp = _frame(C - n * UJ, -n, up)
        pts = [fp @ Vector((rb * math.cos(math.radians(45 + 90 * k)),
                            rb * math.sin(math.radians(45 + 90 * k)), -0.0095)) for k in range(4)]
        bolts(f"{key}_flange_nuts_{sfx}", pts, tuple(n), r=0.0072, h=0.0065, washer=False, asm=fa)
        _ujoint(key, sfx, ru, C, sd, (up - n * up.dot(n)).normalized(), top)
    # sliding joint
    sj = Asm(f"{key}_slip", "Sliding yoke", GRP, parent=top, out=tuple(-v),
             info={"Purpose": "lets the shaft change length as the axle moves"})
    _yoke(f"{key}_slip_yoke", A, v, sd, "slip", sj)
    nb = lib.cyl(f"{key}_gn_b", tuple(A + sd * 0.021 + v * 0.072),
                 tuple(A + sd * 0.0245 + v * 0.072), 0.0036, seg=6, mat="zinc", smooth=None)
    nn = lib.cyl(f"{key}_gn_n", tuple(A + sd * 0.0245 + v * 0.072),
                 tuple(A + sd * 0.0285 + v * 0.072), 0.0022, seg=8, mat="zinc")
    lib.join(f"{key}_grease_nipple", [nb, nn], asm=sj)
    lib.lathe(f"{key}_dust_cap", [(0.0174, 0.1275), (0.0268, 0.1275), (0.0268, 0.110),
                                  (0.0229, 0.110), (0.0229, 0.1205), (0.0174, 0.1205)],
              origin=tuple(A), axis=tuple(v), seg=40, closed=True, mat="zinc", asm=sj)
    # shaft: splined stub + large thin-walled tube + weld yoke, balance pieces spot-welded on
    tube = lib.lathe(f"{key}_tube_body", [(0, 0.064), (0.0150, 0.064), (0.0150, 0.164), (0.0205, 0.168),
                                          (0.0240, 0.176), (0.0300, 0.184), (TUBE_R - 0.0004, 0.188),
                                          (TUBE_R - 0.0004, 0.190), (TUBE_R, 0.191), (TUBE_R, L - 0.060),
                                          (TUBE_R - 0.0015, L - 0.058), (0, L - 0.058)], origin=tuple(A),
                     axis=tuple(v), seg=48, mat="paint_chassis")
    spl = toothed(f"{key}_tube_spl", tuple(A + v * 0.066), tuple(v), 0.092, 16, 0.0148, 0.0170,
                  r_in=0.0140, square=True, mat=ST)
    wy = _yoke(f"{key}_weld_yoke", B, -v, sd, "weld", None)
    obs = [tube, spl, wy]
    for k, (s, l1) in enumerate(((0.215, 0.034), (L - 0.110, 0.026))):
        b = lib.prism(f"{key}_bal{k}", lib.arc2d(0, 0, TUBE_R + 0.0018, 60 + 70 * k, 100 + 70 * k, 8)
                      + lib.arc2d(0, 0, TUBE_R - 0.0008, 100 + 70 * k, 60 + 70 * k, 8), "XY", s, s + l1,
                      mat="paint_chassis", bevel=0.0004)
        obs.append(_tf(b, _frame(A, v, w)))
    lib.join(f"{key}_tube", obs, asm=top)
    return top


# ======================================================================================
def build():
    first = len(lib.ASSEMBLIES)
    gb = Asm("trn_gearbox", "H42 four-speed gearbox", GRP, out=(0, 0, -1), info={
        "Type": "manual, 4 forward speeds and reverse",
        "Synchromesh": "on all forward gears",
        "1st Gear": "3.555:1",
        "Gear Change": "floor lever",
    })
    ci = _rev_idler_axis()
    _bellhousing(gb)
    n0 = len(lib.ASSEMBLIES)
    _clutch(gb)
    _move(n0, D)
    _gearcase(gb, ci)
    _mainshaft(gb)
    _countershaft(gb, ci)
    _top_cover(gb, ci)
    _gear_lever(gb)

    tc = Asm("trn_transfer", "Transfer case", GRP, out=(0, 0, 1), info={   # up: a cross-member runs under it
        "Type": "two-speed, part-time four-wheel drive",
        "High Range": "1.00:1",
        "Low Range": "1.96:1",
        "Parking Brake": "drum on the rear output",
    })
    # idler axis from the pitch circles: same centre distance to the input and to the output
    ti = _ti()
    _tc_case(tc, ti)
    _tc_gears(tc, ti)
    _tc_front(tc)
    _vacuum(tc)
    _speedo(tc)
    _brake(tc)
    _transfer_lever(tc)
    _move(first, 0.0, YP)                              # from the unit's frame into the car
    # from here on: the car's frame
    _speedo_cable()
    _vacuum_pipes()

    info = {"Joints": "two universal joints", "Sliding Joint": "splined, with a grease nipple"}
    # the pinion flanges (axles.py) are square to the line from the axle centre to P_PINION_*
    from . import axles as AXL
    nf = Vector(AXL.P_PINION_F) - Vector((S.X_FRONT_AXLE, AXL.Y_DIFF, S.Z_AXLE))
    nr = Vector(AXL.P_PINION_R) - Vector((S.X_REAR_AXLE, AXL.Y_DIFF, S.Z_AXLE))
    _propshaft("trn_propshaft_F", "Front propeller shaft", OUT_F, (-1, 0, 0),
               AXL.P_PINION_F, nf.normalized(), dict(info), slip="tc")
    _propshaft("trn_propshaft_R", "Rear propeller shaft", OUT_R, (1, 0, 0),
               AXL.P_PINION_R, nr.normalized(), dict(info), slip="ax")
