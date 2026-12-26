"""Ladder frame of the FJ40 with everything riveted to it, the front bumper, the rear bumperettes and
the fuel tank that sits in the cab under the passenger seat.

Form after the parts catalogue (FJ40LV-KCJA 1977: frame 5101 / MB7904D, covers and hooks MB8983B, body
mounts MB7973D, bumpers MB8986A and MB8988A, fuel tank MB7589F) and the underside photos 570432-570441 of a
1978 US car. The nose (X < -0.1), the spring pivots' stations and the front dampers follow the factory drawing "Important
dimension of frame, FJ40, BJ40 series" (manual page 10-2; its small scan gives +-9 mm where no figure is printed). The
heights of the rails under the cab and the bed do NOT follow it yet: see research/fj40_audit_chassis.md.

THE FRAME POINTS BELOW OVERRIDE those of spec.py with the same names (axles.py imports them from here).

What the neighbours meet here (all mirrored in Y unless one-sided):
  rails                   : outer/inner faces |Y| 0.3675 / 0.3025 from X -0.20 back; heights by rail_z(x)
  spring shackle hangers  : bush tube along Y at P_SPRING_F_SHACKLE / P_SPRING_R_SHACKLE, +-0.035,
                            outer r 0.022, bore r 0.0168 for the rubber half bushes (r 0.0165)
  fixed spring hangers    : two cheeks 0.0385..0.0435 either side of the spring, pin hole r 0.0085
  front damper            : pin r 0.0075 along Y at P_SHOCK_F_TOP, the eye sits at |Y| 0.432..0.468
  rear damper             : pin r 0.0075 along X at P_SHOCK_R_TOP, on the straight tube over the axle
  engine mounts           : MOUNT_F_L / _F_R / _R_L / _R_R below, in the car's coordinates
  steering box            : stands on top of the left rail, X 0.29..0.44; nothing of the frame is there
  centre steering arm     : its casting bolts to the front face of cross-member #1 (X -0.390) and to the
                            inner face of the left rail
  steering damper         : its bracket bolts under the bottom flange of cross-member #1 at Y 0.085
  body                    : rubber cushions, see BODY_MOUNTS for their places and heights
  fuel                    : union ends AT P_FUEL_TANK_OUT pointing straight down; the filler neck ends with
                            its cap inside the cup of the body side (body.py, body_fuel_lid)
"""
import math
import bmesh
from mathutils import Vector, Matrix

from carkit import lib, mats
from carkit.lib import Asm
from . import spec as S

mats.PALETTE.setdefault("ch_bumper", dict(color=(0.300, 0.298, 0.285), roughness=0.38, coat=0.7,
                                          coat_rough=0.10, wave=0.0003, edge=0.0015))
mats.PALETTE.setdefault("ch_tank", dict(color=(0.014, 0.014, 0.015), roughness=0.46, coat=0.25,
                                        coat_rough=0.30))

BLK = "paint_chassis"
rail_z = S.rail_z                 # (bottom, top) of a rail at x: the one source for every module
YI, YO = S.rail_y(0.0)            # inner / outer face of a rail ahead of X 0.60 (0.311 / 0.363)
YH = S.Y_RAIL                     # centre of the front horns
X_RAIL_F = S.X_CHASSIS_FRONT      # front ends of the rails (drawing 610); the bumper stays go on to 680


def rail_y(x):
    """(inner, outer) |Y| of a rail's faces at x (spec.rail_y)."""
    return S.rail_y(x)


def yi(x):
    return S.rail_y(x)[0]


def yo(x):
    return S.rail_y(x)[1]


def zb_(x):
    return rail_z(x)[0]


def zt_(x):
    return rail_z(x)[1]


# frame points: they replace the ones of spec.py. Factory drawing 10-2 (research/fj40_frame_drawing.jpg; heights +-4 mm)
Y_SPRING_R = 0.492                                   # [Drw] rear spring hangers 984 apart: the rails splay out over them
P_SPRING_F_SHACKLE = (-0.570, S.Y_SPRING, 0.421)     # [Drw] "570" ahead of the axle; hanger eye 45 mm under the rail
P_SPRING_F_FIXED = (0.500, S.Y_SPRING, 0.371)        # [Drw] "500"
P_SPRING_R_FIXED = (1.785, Y_SPRING_R, 0.378)        # [Drw] "500" ahead of the rear axle
P_SPRING_R_SHACKLE = (2.855, Y_SPRING_R, 0.516)      # [Drw] "570" behind it, just under the rail
P_SHOCK_F_LOW = S.P_SHOCK_F_LOW
P_SHOCK_F_TOP = (-0.070, 0.450, 0.775)               # [Drw] "70" AHEAD of the axle, tower ~185 above the rail
X_TUBE_R = 2.430                                     # [Drw] tube over the rear axle, "145" behind it, in the middle of the rails
Z_TUBE_R = 0.678
P_SHOCK_R_LOW = (2.390, 0.432, 0.300)                # pins along X on the U-bolt plates, the dampers lean inboard (570437)
P_SHOCK_R_TOP = (2.385, 0.220, Z_TUBE_R)             # [Drw] the two studs on the tube 440 apart
X_CM1 = (-0.390, -0.290)                             # front cross-member
Z_CM1 = (0.495, 0.577)                               # the foot of the radiator cover's hinge 53152 stands on its top flange
X_CM2, Z_CM2 = 1.510, 0.452                          # [Drw] "775" ahead of the rear axle. The drawing shows a tube; the 1978 truck has a
                                                     # wide pressed channel there (570434, 570438, 570441): built as in the photos, centred on X_CM2
X_CM2_SPAN = (1.415, 1.625)                          # its ends on the rails, ~210 wide (photo, against the rail's hole pitch: +-2 cm)
X_CMR = (2.935, S.X_CHASSIS_REAR)                    # [Drw] rear cross-member: 1542 wide, 65 deep, as high as the rail ends
Z_CMR = (0.546, 0.669)
Y_CMR = 0.771


# --------------------------------------------------------------------------
# small helpers
# --------------------------------------------------------------------------
def _rivets(name, items, asm, r=0.0058, mat=BLK):
    """Domed rivet heads, one mesh. items = [((x, y, z), (nx, ny, nz)), ...]"""
    bm = bmesh.new()
    for p, n in items:
        res = bmesh.ops.create_uvsphere(bm, u_segments=10, v_segments=6, radius=r)
        bmesh.ops.transform(bm, matrix=lib._axis_matrix(p, n) @ Matrix.Diagonal((1, 1, 0.6, 1)),
                            verts=res["verts"])
    return lib.obj_from_bm(name, bm, mat=mat, asm=asm, smooth=60)


def _strip(name, pts, wdir, w, t, fillet=0.0, **kw):
    """Flat steel strip along a 3D path: width w along wdir, thickness t."""
    P = lib.fillet3d(pts, fillet, 5) if fillet > 0 else [Vector(p) for p in pts]
    W = Vector(wdir).normalized()
    n = len(P)
    secs = []
    for i in range(n):
        tan = (P[min(i + 1, n - 1)] - P[max(i - 1, 0)]).normalized()
        nrm = tan.cross(W).normalized()
        secs.append([P[i] + W * w / 2 + nrm * t / 2, P[i] - W * w / 2 + nrm * t / 2,
                     P[i] - W * w / 2 - nrm * t / 2, P[i] + W * w / 2 - nrm * t / 2])
    return lib.loft(name, secs, **kw)


def _channel(name, x_face, sign, depth, zc, hz, t, stations, **kw):
    """Pressed-steel channel bar lying along Y. x_face = the flat outer face, the flanges run
    from it in the direction sign (+1 = toward +X). stations = [(y, kz, kx, dx), ...]: the
    section can shrink toward the ends (kz height, kx flange depth, dx sweep-back)."""
    ro, ri = 0.014, 0.014 - t
    base = lib.fillet2d([
        (depth, hz, 0.0012), (0.0, hz, ro), (0.0, -hz, ro), (depth, -hz, 0.0012),
        (depth, -hz + t, 0.0012), (t, -hz + t, ri), (t, hz - t, ri), (depth, hz - t, 0.0012)], n=4)
    secs = [[(x_face + sign * (dx + u * kx), y, zc + v * kz) for u, v in base]
            for y, kz, kx, dx in stations]
    return lib.loft(name, secs, **kw)


def _hex_bolts(name, pts, axis, r=0.008, h=0.006, **kw):
    """Hexagon bolt heads standing on the given points, one mesh."""
    bm = bmesh.new()
    for p in pts:
        res = bmesh.ops.create_cone(bm, cap_ends=True, segments=6, radius1=r, radius2=r, depth=h)
        bmesh.ops.transform(bm, matrix=lib._axis_matrix(p, axis) @ Matrix.Translation((0, 0, h / 2)),
                            verts=res["verts"])
    kw.setdefault("smooth", None)
    kw.setdefault("mat", "zinc")
    return lib.obj_from_bm(name, bm, **kw)


def _on_face(ob, sy, inner=False):
    """A part built with Y = distance from a rail's face (+ = away from the rail) is laid onto that face at each
    vertex's X: the faces splay out behind X 0.60, so plates and brackets follow them exactly."""
    k = -1 if inner else 1
    for v in ob.data.vertices:
        f = yi(v.co.x) if inner else yo(v.co.x)
        v.co.y = sy * (f + k * v.co.y)
    if sy * k < 0:
        ob.data.flip_normals()
    return ob


# --------------------------------------------------------------------------
# frame
# --------------------------------------------------------------------------
# engine mounts on the frame, in the CAR's coordinates (570433, 570434, 570438, catalogue "Mounting"). On the left
# both cushions stand on pads on the rail top, on the right on brackets inside the rail; the rear pair sit level
# (left pad top = right plate = 0.520: photo 570434 shows both under the bell housing at one height).
MOUNT_F_L = (-0.037, -0.335, 0.6480)           # pad 12 mm high on the rail top (0.636)
MOUNT_F_R = (-0.037, 0.245, 0.600)
MOUNT_R_L = (0.640, -0.335, 0.520)             # pad on the rail top (0.505 there)
MOUNT_R_R = (0.640, 0.245, 0.520)             # top of the plate; both as MOUNT_L / MOUNT_R in transmission.py
# the drawing's towers on the left rail at X 0.24-0.33 (top ~0.637) and 0.427 are the steering box's seat and its
# casting: the box (axles.py) stands on a level seat at Z_STEER_SEAT between X 0.29 and 0.44
Z_STEER_SEAT = 0.632

# body mounts [Drw]: (x, |y|, seat under the cushion, top of the washer = underside of the body there)
# #1 tip of the outrigger "905" (1190 over both), #2 bracket "1250" (891), #3 bracket "1855" (970), #4 perch "2177"
# (893), #5 on the rear cross-member "2992" (1180): put at X 2.968, the middle of its top, 24 mm ahead of the figure
BODY_MOUNTS = ((0.905, 0.595, 0.508, 0.535), (1.250, 0.4455, 0.510, 0.537), (1.855, 0.485, 0.582, 0.609),
               (2.177, 0.4465, 0.717, 0.7395), (2.968, 0.590, Z_CMR[1], 0.693))


def _rail(name, sy, asm):
    """Boxed side rail: lofted through its stations, with real lightening holes in both walls."""
    xs = [X_RAIL_F, X_RAIL_F + 0.003]
    while xs[-1] < 2.96:
        xs.append(round(xs[-1] + (0.030 if xs[-1] < 0.76 or xs[-1] > 1.58 else 0.12), 4))
    xs += [2.997, 3.000]
    secs = []
    for i, x in enumerate(xs):
        zb, zt = rail_z(x)
        a, b = rail_y(x)
        k = 0.003 if i in (0, len(xs) - 1) else 0.0
        if x < X_RAIL_F + 0.03:
            zb += 0.010 * (X_RAIL_F + 0.03 - x) / 0.03                  # the horn's lower corner is nipped off
        secs.append([(x, sy * y, z) for y, z in lib.rect2d(a + k, b - k, zb + k, zt - k, r=0.008, n=4)])
    ob = lib.loft(name, secs, mat=BLK, smooth=35)
    cut = []
    zm = lambda x, f=0.5: rail_z(x)[0] + (rail_z(x)[1] - rail_z(x)[0]) * f

    def hole(x, r, f=0.5, side=1, sx=1.0):
        """side +1: through the outer wall, -1: the inner one"""
        yc, z = sum(rail_y(x)) / 2, zm(x, f)
        a, b = {1: (yc - 0.020, yc + 0.06), -1: (yc - 0.06, yc + 0.020)}[side]
        pts = lib.circle2d(0, 0, r, 28)
        pts = [(x + u + (r * (sx - 1) if u > 0 else -r * (sx - 1)), z + v) for u, v in pts]
        cut.append(lib.prism("c", pts, "XZ", sy * a, sy * b, bevel=0.0))
    hole(-0.590, 0.007, 0.78)
    hole(-0.318, 0.027, 0.50)
    hole(0.600, 0.013, 0.30, sx=1.35)
    hole(1.060, 0.011, 0.30)
    hole(1.420, 0.011, 0.70)
    hole(2.680, 0.0125, 0.55, sx=1.4)
    for x, f in ((2.560, 0.75), (2.560, 0.30), (2.625, 0.52), (2.625, 0.25), (2.820, 0.85)):
        hole(x, 0.0048, f)
    for x, r, f in ((-0.215, 0.011, 0.35), (-0.170, 0.011, 0.35), (0.210, 0.013, 0.5), (1.100, 0.016, 0.45),
                    (1.400, 0.020, 0.5), (1.960, 0.017, 0.5), (2.600, 0.014, 0.5)):
        hole(x, r, f, -1)
    if sy < 0:                                                # the left engine mounts' studs go down through the top flange
        for x, y, z in (MOUNT_F_L, MOUNT_R_L):
            cut.append(lib.cyl("c", (x, y, zt_(x) - 0.030), (x, y, zt_(x) + 0.010), 0.0075, seg=20))
            cut.append(lib.cyl("c", (x, y, zb_(x) - 0.010), (x, y, zt_(x) - 0.004), 0.0170, seg=28))
    lib.boolean_cut(ob, cut)
    asm.add(ob)
    return ob


def _frame():
    ch = Asm("chassis", "Chassis frame", "chassis", info={
        "Type": "Ladder frame, boxed side rails",
        "Wheelbase": "2285 mm",
        "Construction": "Riveted cross-members and spring hangers",
    }, out=(0, 0, -1))
    rivets = []
    xf = X_RAIL_F
    for sy, sn in ((-1, "L"), (1, "R")):
        _rail(f"rail_{sn}", sy, ch)
        side = lambda x, d=0.0: sy * (yo(x) + d)                # outer face + d
        w = S.RAIL_W / 2
        # end plate of the horn
        lib.prism(f"horn_end_plate_{sn}",
                  lib.rect2d(sy * YH - 0.045, sy * YH + 0.045, zb_(xf) + 0.0005, zt_(xf) - 0.0005, r=0.008),
                  "YZ", xf - 0.006, xf, mat=BLK, asm=ch, bevel=0.0015)
        # doubler over the outside of the horn, its rear edge shows as a step
        zb, zt = rail_z(-0.52)
        lib.prism(f"horn_doubler_{sn}", lib.fillet2d([(xf, zb + 0.012, 0.004), (xf, zt - 0.006, 0.004),
                                                      (-0.495, zt - 0.006, 0.004), (-0.495, zb + 0.003, 0.004),
                                                      (xf + 0.03, zb + 0.003, 0.004)], n=3),
                  "XZ", sy * (YH + w - 0.002), sy * (YH + w + 0.0035), mat=BLK, asm=ch, bevel=0.0008,
                  holes=[lib.circle2d(-0.590, zb + (zt - zb) * 0.78, 0.0075, 16)])
        rivets += [((x, sy * (YH + w + 0.0035), z), (0, sy, 0)) for x, z in
                   ((-0.508, zb + 0.022), (-0.508, zt - 0.018), (-0.560, zb + 0.022))]

        # front shackle hanger: bush tube under the horn, a web running back along the horn
        px, py, pz = P_SPRING_F_SHACKLE
        zb = zb_(px)
        tube = lib.ring("t", (px, sy * (py - 0.035), pz), (px, sy * (py + 0.035), pz), 0.022, 0.0168, mat=BLK)
        web = lib.prism("w", [(px - 0.034, zb + 0.004), (px + 0.120, zb + 0.004), (px + 0.112, zb - 0.004),
                              (px + 0.021, pz - 0.010), (px - 0.019, pz - 0.004)],
                        "XZ", sy * (py - 0.030), sy * (py + 0.018), mat=BLK, bevel=0.002)
        lib.boolean_cut(web, [lib.cyl("cut", (px, sy * (py - 0.06), pz), (px, sy * (py + 0.06), pz), 0.019, seg=32)])
        lib.join(f"shackle_hanger_F_{sn}", [tube, web], asm=ch)
        # rear shackle hanger: the tube sits right under the rail, which has splayed out over the spring (drawing, 570437)
        px, py, pz = P_SPRING_R_SHACKLE
        zb = zb_(px)
        web = lib.prism("w", [(px - 0.056, zb + 0.004), (px + 0.050, zb + 0.004), (px + 0.040, zb - 0.002), (px + 0.020, pz),
                              (px - 0.020, pz), (px - 0.046, zb - 0.002)], "XZ", sy * (py - 0.030), sy * (py + 0.030), mat=BLK, bevel=0.002)
        lib.boolean_cut(web, [lib.cyl("cut", (px, sy * (py - 0.06), pz), (px, sy * (py + 0.06), pz), 0.019, seg=32)])
        lib.join(f"shackle_hanger_R_{sn}", [web, lib.ring("t", (px, sy * (py - 0.035), pz), (px, sy * (py + 0.035), pz), 0.022, 0.0168, mat=BLK)],
                 asm=ch)

        # fixed-eye hanger, front: two pressed cheeks either side of the spring, spacers against both rail walls
        px, py, pz = P_SPRING_F_FIXED
        xa, xb = px - 0.085, px + 0.075
        cheek = lib.fillet2d([(xa, zb_(xa) + 0.040, 0), (xb, zb_(xb) + 0.040, 0), (xb, zb_(xb) - 0.004, 0.010), (px + 0.028, pz - 0.028, 0.020),
                              (px - 0.028, pz - 0.028, 0.024), (xa, zb_(xa) - 0.006, 0.010)], n=5)
        obs = [lib.prism("c", cheek, "XZ", sy * (py + d0), sy * (py + d1), mat=BLK, bevel=0.0015,
                         holes=[lib.circle2d(px, pz, 0.0085, 16)])
               for d0, d1 in ((-0.0435, -0.0385), (0.0385, 0.0435))]
        sp = lambda e: [(xa + 0.007, zb_(xa + 0.007) + e), (xb - 0.007, zb_(xb - 0.007) + e)]
        for a, b in ((py - 0.0385, YI + 0.001), (YO - 0.001, py + 0.0385)):
            obs.append(lib.prism("s", sp(0.004) + sp(0.034)[::-1], "XZ", sy * a, sy * b, mat=BLK, bevel=0.001))
        obs.append(lib.prism("w", [(px - 0.020, zb_(px - 0.020) - 0.006), (px + 0.070, zb_(px + 0.070) - 0.006), (px + 0.070, zb_(px + 0.070) + 0.001),
                                   (px - 0.020, zb_(px - 0.020) + 0.001)], "XZ", sy * (py - 0.0435), sy * (py + 0.0435), mat=BLK, bevel=0.0015))
        lib.join(f"spring_hanger_F_{sn}", obs, asm=ch)
        rivets += [((px + dx, sy * (py + 0.0435 * k), zb_(px + dx) + 0.022), (0, sy * k, 0)) for k in (-1, 1) for dx in (-0.060, 0.000, 0.055)]
        # fixed-eye hanger, rear: outside the rail, the inner cheek riveted to it, the outer one tied over the eye
        px, py, pz = P_SPRING_R_FIXED
        xa, xb = px - 0.095, px + 0.090
        inner = lib.fillet2d([(xa, zb_(xa) + 0.060, 0.01), (xb, zb_(xb) + 0.060, 0.01), (xb, zb_(xb) - 0.004, 0.012), (px + 0.028, pz - 0.030, 0.022),
                              (px - 0.028, pz - 0.030, 0.022), (xa, zb_(xa) - 0.004, 0.012)], n=5)
        outer = lib.fillet2d([(px - 0.060, pz + 0.062, 0.012), (px + 0.060, pz + 0.062, 0.012),
                              (px + 0.028, pz - 0.030, 0.022), (px - 0.028, pz - 0.030, 0.022)], n=5)
        hole = [lib.circle2d(px, pz, 0.0085, 16)]
        yc0 = py - 0.0435
        obs = [lib.prism("c", inner, "XZ", sy * yc0, sy * (py - 0.0385), mat=BLK, bevel=0.0015, holes=hole),
               lib.prism("c", outer, "XZ", sy * (py + 0.0385), sy * (py + 0.0435), mat=BLK, bevel=0.0015, holes=hole),
               lib.box("t", px - 0.062, px + 0.062, sy * (py - 0.040), sy * (py + 0.0435), pz + 0.056, pz + 0.062, mat=BLK, bevel=0.0015),
               lib.prism("f", [(sy * (py - 0.040), pz + 0.058), (sy * (py + 0.0435), pz + 0.058),
                               (sy * (py + 0.0435), pz + 0.040), (sy * (py - 0.040), pz + 0.010)], "YZ", px - 0.064, px - 0.059, mat=BLK, bevel=0.0015)]
        # the rail's face runs out through the cheek's plane here: a filler between them where they part
        fl = lib.prism("s", [(xa + 0.004, zb_(xa) + 0.006), (xb - 0.004, zb_(xb) + 0.006), (xb - 0.004, zb_(xb) + 0.056), (xa + 0.004, zb_(xa) + 0.056)],
                       "XZ", -0.001, 0.0, mat=BLK, bevel=0.0)
        for v in fl.data.vertices:                         # from the rail's face to the cheek, whichever is further out
            v.co.y = sy * (yo(v.co.x) - 0.001 if v.co.y < -0.0005 else max(yc0 + 0.0005, yo(v.co.x) + 0.0005))
        if sy < 0:
            fl.data.flip_normals()
        obs.append(fl)
        lib.join(f"spring_hanger_R_{sn}", obs, asm=ch)
        rivets += [((px + dx, sy * (py - 0.0385), zb_(px + dx) + 0.030), (0, sy, 0)) for dx in (-0.075, 0.000, 0.070)]

        # front damper tower: a box on the outside of the rail that rises above it, eye pin outboard
        px, py, pz = P_SHOCK_F_TOP
        y0, y1 = sy * (YO + 0.004), sy * (YO + 0.009)                # 4.5 mm off the rail on a spacer: the left engine mount is close inside it
        tower = lib.fillet2d([(px - 0.052, 0.550, 0.006), (px + 0.052, 0.550, 0.006),
                              (px + 0.047, 0.645, 0.02), (px + 0.026, 0.705, 0.02), (px + 0.020, pz + 0.030, 0.015),
                              (px - 0.020, pz + 0.030, 0.015), (px - 0.026, 0.705, 0.02), (px - 0.047, 0.645, 0.02)], n=5)
        obs = [lib.prism("p", tower, "XZ", y0, y1, mat=BLK, bevel=0.0015)]
        for sx in (-1, 1):                                        # the two side walls lean toward the eye
            lo = [(px + sx * 0.0440, y, z) for y, z in ((y1, 0.590), (sy * (YO + 0.030), 0.640))]
            hi = [(px + sx * 0.0195, y, z) for y, z in ((y1, pz + 0.020), (sy * (YO + 0.030), pz + 0.004))]
            t = Vector((sx * 0.0045, 0, 0))
            q = [Vector(lo[0]), Vector(lo[1]), Vector(hi[1]), Vector(hi[0])]
            obs.append(lib.loft("f", [q, [v - t for v in q]], mat=BLK, bevel=0.001))
        obs.append(lib.cyl("b", (px, y1, pz), (px, sy * (py - 0.020), pz), 0.0165, mat=BLK, edge=0.002))
        if sy < 0:                                                # recess behind the plate for the tip of the left engine mount arm
            lib.boolean_cut(obs[0], [lib.box("c", px - 0.004, px + 0.040, -0.3705, -0.3600, 0.650, 0.732, bevel=0.0)])
        obs.append(lib.box("sp", px - 0.050, px + 0.050, sy * (YO - 0.0005), sy * (YO + 0.0042), 0.552, zt_(px) - 0.006, mat=BLK, bevel=0.0008))
        lib.join(f"damper_bracket_F_{sn}", obs, asm=ch)
        lib.cyl(f"damper_pin_F_{sn}", (px, sy * (py - 0.022), pz), (px, sy * (py + 0.032), pz), 0.0075,
                seg=16, mat="zinc", asm=ch, edge=0.0012)
        rivets += [((px + dx, y1, z), (0, sy, 0)) for dx in (-0.036, 0.036) for z in (0.564, 0.584)]

        if sy > 0:
            px, py, pz = MOUNT_F_R                             # front: pad with a stud hole on two gussets
            hw, reach = 0.045, 0.205
            obs = [lib.prism("pad", lib.rect2d(px - hw, px + hw, reach, YI + 0.001, r=0.006), "XY", pz - 0.006, pz,
                             mat=BLK, bevel=0.0015, holes=[lib.circle2d(px, py, 0.0075, 14)])]
            for d0, d1 in ((-hw, -hw + 0.005), (hw - 0.005, hw)):
                obs.append(lib.prism("g", [(YI + 0.001, 0.547), (YI + 0.001, pz - 0.006), (reach + 0.004, pz - 0.006), (reach + 0.004, pz - 0.016)],
                                     "YZ", px + d0, px + d1, mat=BLK, bevel=0.001))
            lib.join("engine_mount_bracket_F_R", obs, asm=ch)
            # rear: an angle on the inner face of the rail, its plate stands 15 mm above the rail; the cushions grip it
            px, py, pz = MOUNT_R_R
            hw, reach = 0.045, 0.205
            ye = yi(px) - 0.005
            obs = [lib.prism("pad", lib.fillet2d([(px - hw, ye + 0.006, 0.002), (px + hw, ye + 0.006, 0.002), (px + hw, reach, 0.026), (px - hw, reach, 0.026)], n=6),
                             "XY", pz - 0.006, pz, mat=BLK, bevel=0.0015, holes=[lib.circle2d(px, py, 0.0170, 24)]),
                   lib.prism("leg", lib.rect2d(px - hw, px + hw, 0.448, pz, r=0.008), "XZ", -0.001, 0.005, mat=BLK, bevel=0.0012)]
            _on_face(obs[1], 1, inner=True)
            for d0, d1 in ((-hw, -hw + 0.005), (hw - 0.005, hw)):
                obs.append(lib.prism("g", [(ye + 0.001, pz - 0.001), (reach + 0.030, pz - 0.001), (ye + 0.001, 0.470)], "YZ", px + d0, px + d1, mat=BLK, bevel=0.001))
            lib.join("engine_mount_bracket_R_R", obs, asm=ch)
            rivets += [((px + dx, yi(px + dx) - 0.005, 0.462), (0, -1, 0)) for dx in (-0.030, 0.030)]
        else:
            # pads on the rail top under the two left cushions; the steering box's seat
            for nm, (px, py, pz), hx in (("F", MOUNT_F_L, 0.036), ("R", MOUNT_R_L, 0.040)):
                xs_ = [px - hx + 0.008 * k for k in range(int(2 * hx / 0.008) + 1)]
                pad = lib.prism("p", [(x, zt_(x) - 0.002) for x in xs_] + [(px + hx, pz - 0.0005), (px - hx, pz - 0.0005)], "XZ", py - 0.0245, py + 0.0245, mat=BLK, bevel=0.0015)
                lib.boolean_cut(pad, [lib.cyl("c", (px, py, pz - 0.05), (px, py, pz + 0.01), 0.0075, seg=20)])
                lib.join(f"engine_mount_pad_{nm}_L", [pad], asm=ch)
            xs_ = [0.290 + 0.0095 * k for k in range(17)]
            seat = lib.prism("p", [(x, zt_(x) - 0.002) for x in xs_] + [(0.442, Z_STEER_SEAT), (0.290, Z_STEER_SEAT)], "XZ", -YO, -0.299, mat=BLK, bevel=0.002)
            lib.boolean_cut(seat, [lib.cyl("c", (x, -0.313, Z_STEER_SEAT - 0.05), (x, -0.313, Z_STEER_SEAT + 0.01), 0.0065, seg=16) for x in (0.310, 0.366, 0.422)])
            lib.join("steering_box_seat", [seat], asm=ch)

        # long tapered outrigger behind the engine: a channel open below, the cab stands on its tip (570434, 570438)
        mx, my, mz, _ = BODY_MOUNTS[0]
        t = 0.0045
        secs = []
        for d, hw, z0, z1 in ((-0.002, 0.066, zb_(mx) + 0.006, zt_(mx) + 0.004), (0.030, 0.058, 0.400, 0.502), (0.115, 0.046, 0.436, 0.505),
                              (my - 0.010 - yo(mx), 0.034, 0.470, mz), (my + 0.036 - yo(mx), 0.030, 0.476, mz)):
            sec = []
            for u, z in ((-hw, z0), (-hw, z1), (hw, z1), (hw, z0), (hw - t, z0), (hw - t, z1 - t), (-hw + t, z1 - t), (-hw + t, z0)):
                sec.append((mx + u, sy * ((yo(mx + u) if d < 0 else yo(mx)) + d), z))
            secs.append(sec)
        obs = [lib.loft("o", secs, mat=BLK, smooth=30, bevel=0.0015),
               lib.box("e", mx - 0.0255, mx + 0.0255, sy * (my + 0.0315), sy * (my + 0.036), 0.478, mz - 0.002, mat=BLK, bevel=0.001),
               _on_face(lib.prism("r", lib.rect2d(mx - 0.092, mx + 0.092, zb_(mx) + 0.008, zt_(mx) - 0.004, r=0.008), "XZ", -0.001, 0.0035,
                                  mat=BLK, bevel=0.001), sy)]
        lib.join(f"body_outrigger_{sn}", obs, asm=ch)
        rivets += [((mx + dx, side(mx + dx, 0.0035), z), (0, sy, 0)) for dx in (-0.083, 0.083) for z in (0.390, 0.470)]

        # body brackets #2 and #3: an angle outside the rail with two gussets under its pad
        for i in (1, 2):
            mx, my, mz, _ = BODY_MOUNTS[i]
            d = my - yo(mx)
            zl = zb_(mx) + 0.020
            obs = [lib.prism("p", lib.rect2d(mx - 0.036, mx + 0.036, -0.001, d + 0.034, r=0.010), "XY", mz - 0.005, mz, mat=BLK, bevel=0.001,
                             holes=[lib.circle2d(mx, d, 0.0090, 16)]),
                   lib.box("v", mx - 0.036, mx + 0.036, -0.001, 0.004, zl, mz - 0.002, mat=BLK, bevel=0.0015)]
            for dx in (-0.036, 0.0315):
                obs.append(lib.prism("g", [(0.002, mz - 0.004), (d + 0.028, mz - 0.004), (d + 0.028, mz - 0.014), (0.002, zl + 0.004)], "YZ",
                                     mx + dx, mx + dx + 0.0045, mat=BLK, bevel=0.001))
            lib.join(f"body_bracket_{sn}{i}", [_on_face(o, sy) for o in obs], asm=ch)
            rivets += [((mx + dx, side(mx + dx, 0.004), zl + 0.015), (0, sy, 0)) for dx in (-0.020, 0.020)]
        # body mount #4: a perch on the rail top behind the kick-up
        mx, my, mz, _ = BODY_MOUNTS[3]
        xs_ = [mx - 0.036 + 0.009 * k for k in range(9)]
        perch = lib.prism("p", [(x, zt_(x) - 0.003) for x in xs_] + [(mx + 0.036, mz), (mx - 0.036, mz)], "XZ", sy * (my - 0.036), sy * (my + 0.036),
                          mat=BLK, bevel=0.0015)
        lib.boolean_cut(perch, [lib.cyl("c", (mx, sy * my, mz - 0.025), (mx, sy * my, mz + 0.01), 0.0090, seg=16)])
        lib.join(f"body_mount_perch_{sn}", [perch], asm=ch)

        # bump-stop brackets: the front one under the rail, the rear one outside it over the spring
        bx = S.X_FRONT_AXLE
        lib.box(f"bump_stop_seat_F_{sn}", bx - 0.048, bx + 0.048, sy * (YI + 0.002), sy * (YO - 0.002),
                zb_(bx) - 0.006, zb_(bx) + 0.001, mat=BLK, asm=ch, bevel=0.0015)
        bx = S.X_REAR_AXLE
        zs = zb_(bx) - 0.004                                   # underside of its plate
        d = Y_SPRING_R + 0.030 - yo(bx)
        obs = [lib.box("p", bx - 0.040, bx + 0.040, -0.012, d, zs, zs + 0.005, mat=BLK, bevel=0.001),
               lib.box("v", bx - 0.040, bx + 0.040, -0.001, 0.004, zs, zt_(bx) - 0.010, mat=BLK, bevel=0.001)]
        for dx in (-0.040, 0.0355):
            obs.append(lib.prism("g", [(0.002, zs + 0.002), (d - 0.004, zs + 0.002), (d - 0.004, zs + 0.012), (0.002, zt_(bx) - 0.014)], "YZ",
                                 bx + dx, bx + dx + 0.0045, mat=BLK, bevel=0.001))
        lib.join(f"bump_stop_seat_R_{sn}", [_on_face(o, sy) for o in obs], asm=ch)

        # tail: diagonal channel from the rail to the rear cross-member, gusset out to its end (570437)
        xc = X_CMR[0] + 0.001
        for nm, pts, z in (("diagonal", [(2.700, yi(2.700) - 0.012), (2.700, yi(2.700) + 0.004), (2.800, yi(2.800) + 0.004), (xc, 0.375),
                                         (xc, 0.300)], 0.582),
                           ("gusset", [(2.860, yo(2.860) - 0.002), (xc, 0.706), (xc, 0.625), (2.905, yo(2.905) - 0.002)], 0.612)):       # over the tail lamp's splash guard
            P_ = [(x, sy * y) for x, y in pts]
            obs = [lib.prism("p", P_, "XY", z, z + 0.004, mat=BLK, bevel=0.001)]
            edges = ((2, 3), (4, 0)) if nm == "diagonal" else ((0, 1), (2, 3))
            for i, j in edges:                                    # the flanges make a channel of it
                a, b = Vector((*P_[i], 0)), Vector((*P_[j], 0))
                c = sum((Vector((*q, 0)) for q in P_), Vector()) / len(P_)
                n = Vector((-(b - a).y, (b - a).x, 0)).normalized() * 0.004
                if n.dot(c - a) < 0:
                    n = -n
                q = [a, b, b + n, a + n]
                obs.append(lib.prism("f", [(v.x, v.y) for v in q], "XY", z + 0.002, z + 0.040, mat=BLK, bevel=0.0008))
            lib.join(f"rear_{nm}_{sn}", obs, asm=ch)

        # cross-member joints: rivet groups on the outer face of the rail
        for cx in (-0.330, X_CM2, X_TUBE_R, 2.968):
            zb, zt = rail_z(cx)
            rivets += [((cx + dx, side(cx + dx), z), (0, sy, 0)) for dx in ((-0.045, 0.048) if cx < 0 else (-0.018, 0.018))
                       for z in (zb + 0.020, zt - 0.020)]

    # cross-member #1: a wide pressed channel, flat face to the front, two big oval holes
    x0, x1 = X_CM1
    (z0, z1), t = Z_CM1, 0.004
    ye = YI + 0.001
    base = lib.fillet2d([(x1, z1, 0.001), (x0, z1, 0.012), (x0, z0, 0.012), (x1, z0, 0.001), (x1, z0 + t, 0.001),
                         (x0 + t, z0 + t, 0.008), (x0 + t, z1 - t, 0.008), (x1, z1 - t, 0.001)], n=4)
    cm = lib.loft("crossmember_1", [[(x, y, z) for x, z in base] for y in (-ye, ye)], mat=BLK, smooth=35)

    def slot(y, z, r, half, name="c"):
        pts = [(y + u + (half if u > 0 else -half), z + v) for u, v in lib.circle2d(0, 0, r, 28)]
        return lib.prism(name, pts, "YZ", x0 - 0.02, x0 + 0.012, bevel=0.0)
    cut = [slot(0.0, 0.539, 0.0225, 0.018), slot(-0.139, 0.539, 0.0205, 0.005)]
    cut += [lib.cyl("c", (x0 - 0.02, y, z), (x0 + 0.012, y, z), 0.0052, seg=14)
            for y, z in ((-0.083, 0.531), (0.208, 0.565), (0.083, 0.531), (0.238, 0.561), (0.238, 0.517))]
    cut += [lib.cyl("c", (x0 + 0.030, y, z0 - 0.02), (x0 + 0.030, y, z0 + 0.02), 0.0052, seg=14)
            for y in (-0.19, -0.11, -0.03, 0.14, 0.21)]
    lib.boolean_cut(cm, cut)
    ch.add(cm)
    for sy, sn in ((-1, "L"), (1, "R")):                          # flanged ends riveted to the rails
        lib.prism(f"crossmember_1_gusset_{sn}", [(x0 + 0.006, sy * (ye + 0.001)), (x1 + 0.020, sy * (ye + 0.001)),
                                                 (x1 + 0.002, sy * (ye - 0.050)), (x0 + 0.006, sy * (ye - 0.050))],
                  "XY", z1 - 0.001, z1 + 0.003, mat=BLK, asm=ch, bevel=0.001)

    # cross-member #2: a wide pressed channel, open upwards, behind the transfer case (570434, 570438, 570441). Its web
    # lies at the rails' bottom at the ends and is raised in the middle under the rear propeller shaft; lightening holes;
    # the exhaust runs over the web through holes in its two walls. Ends bolted to the rails' inner faces.
    xf0, xr0 = X_CM2_SPAN
    e2 = yi(xf0) - 0.0005
    hw, tw = 0.040, 0.004
    st2 = [(-e2, xf0, xr0, 0.368), (-e2 + 0.045, xf0 + 0.006, xr0 - 0.006, 0.368), (-0.200, 1.440, 1.600, 0.368), (-0.110, 1.452, 1.588, 0.392),
           (-0.060, 1.456, 1.584, 0.405), (0.300, 1.456, 1.584, 0.405), (0.345, 1.448, 1.596, 0.385), (e2 - 0.045 + 0.016, xf0 + 0.006, xr0 - 0.006, 0.368),
           (e2 + 0.016, xf0, xr0, 0.368)]
    secs = []
    for y, xf, xr, zw in st2:
        sec = [(xf, zw + hw), (xf, zw), (xr, zw), (xr, zw + hw), (xr - tw, zw + hw), (xr - tw, zw + tw), (xf + tw, zw + tw), (xf + tw, zw + hw)]
        secs.append([(x, y, z) for x, z in sec])
    cm2 = lib.loft("cm", secs, mat=BLK, smooth=30)
    for v in cm2.data.vertices:                          # both ends follow the splayed inner faces of the rails
        if abs(v.co.y) > e2 - 0.002:
            v.co.y = math.copysign(yi(v.co.x) - 0.0005, v.co.y)
    pa, pb = Vector((1.413, 0.145, 0.517)), Vector((1.955, 0.145, 0.380))   # rear propeller shaft: transmission.OUT_R -> axles.P_PINION_R
    cuts = [lib.cyl("c", pa - (pb - pa).normalized() * 0.1, pb, 0.050, seg=32)]                      # clear of the rear propeller shaft
    cuts += [lib.cyl("c", (xf0 - 0.05, -0.245, 0.430), (xr0 + 0.05, -0.245, 0.430), 0.032, seg=24)]    # exhaust
    cuts += [lib.prism("c", lib.rect2d(1.488, 1.552, -0.050, 0.020, r=0.028), "XY", 0.30, 0.50, bevel=0.0)]  # lightening holes
    cuts += [lib.cyl("c", (1.520, yy, 0.30), (1.520, yy, 0.50), 0.022, seg=24) for yy in (0.215, -0.300)]
    lib.boolean_cut(cm2, cuts)
    lib.join("crossmember_2", [cm2], asm=ch)
    for sy, sn in ((-1, "L"), (1, "R")):                 # end plates against the rails, three bolts each
        pl = lib.prism("p", [(xf0 - 0.010, 0.368), (xr0 + 0.010, 0.368), (xr0 + 0.010, 0.420), (xr0 - 0.040, 0.452), (xf0 + 0.040, 0.452),
                             (xf0 - 0.010, 0.420)], "XZ", 0.0, 0.004, mat=BLK, bevel=0.001)
        _on_face(pl, sy, inner=True)
        lib.join(f"crossmember_2_flange_{sn}", [pl] + [_on_face(lib.cyl("b", (bx_, 0.003, 0.400 + dz), (bx_, 0.012, 0.400 + dz), 0.0085, seg=6, mat=BLK), sy, inner=True)
                                                    for bx_, dz in ((xf0 + 0.025, 0.0), (X_CM2 + 0.010, 0.025), (xr0 - 0.025, 0.0))], asm=ch)
    # straight tube over the rear axle: both rear dampers hang on its two studs
    e3 = yi(X_TUBE_R)
    lib.cyl("crossmember_3", (X_TUBE_R, -e3 + 0.002, Z_TUBE_R), (X_TUBE_R, e3 - 0.002, Z_TUBE_R), 0.022, mat=BLK, asm=ch)
    for sy, sn in ((-1, "L"), (1, "R")):
        # flared saddle that spreads the tube's load over the rail
        lib.lathe(f"crossmember_3_flange_{sn}", [(0.0215, -0.070), (0.0240, -0.070), (0.0260, -0.030), (0.0340, -0.005),
                                                 (0.0340, 0.001), (0.0215, 0.001)], origin=(X_TUBE_R, sy * e3, Z_TUBE_R),
                  axis=(0, sy, 0), closed=True, mat=BLK, asm=ch, smooth=50)
        px, py, pz = P_SHOCK_R_TOP
        lib.join(f"damper_bracket_R_{sn}", [
            lib.cyl("b", (px + 0.0175, sy * py, pz), (X_TUBE_R - 0.010, sy * py, pz), 0.014, mat=BLK, edge=0.001),
            lib.ring("r", (X_TUBE_R, sy * py - 0.016, pz), (X_TUBE_R, sy * py + 0.016, pz), 0.0245, 0.0215, mat=BLK)], asm=ch)
        lib.cyl(f"damper_pin_R_{sn}", (px + 0.020, sy * py, pz), (px - 0.033, sy * py, pz), 0.0075,
                seg=16, mat="zinc", asm=ch, edge=0.0012)

    # rear cross-member: full-width box, drilled in pairs all along
    (xr, X), (zr0, zr1) = X_CMR, Z_CMR
    holes = [lib.circle2d(y, z, 0.0062, 12) for y in (-0.045, 0.045) for z in HOOK_BOLT_Z]
    holes += [lib.circle2d(sy * (BUMPERETTE_Y + d), z, 0.0050, 12) for sy in (-1, 1) for d in (-BUMPERETTE_BOLT, BUMPERETTE_BOLT) for z in BUMPERETTE_BOLT_Z]
    holes += [lib.circle2d(sy * y, z, 0.0050, 12) for sy in (-1, 1) for y in (0.082, 0.124) for z in (0.5745, 0.6215)]
    holes += [lib.circle2d(0.0, 0.655, 0.009, 16)]
    cr = lib.prism("crossmember_rear", lib.rect2d(-Y_CMR, Y_CMR, zr0, zr1, r=0.010), "YZ", xr, X, mat=BLK, bevel=0.005, holes=holes)
    lib.boolean_cut(cr, [lib.cyl("c", (BODY_MOUNTS[4][0], sy * BODY_MOUNTS[4][1], zr1 - 0.03), (BODY_MOUNTS[4][0], sy * BODY_MOUNTS[4][1], zr1 + 0.01),
                                 0.0090, seg=16) for sy in (-1, 1)])
    # the front corners of its ends are cut back: the splash guards of the tail lamps slope round them (photo of a fitted guard, IH8MUD, 23 Dec 2026)
    lib.boolean_cut(cr, [lib.prism("c", [(xr - 0.02, sy * (Y_CMR - (X - 0.0010 - xr) - 0.02)), (xr - 0.02, sy * (Y_CMR + 0.02)), (X - 0.0010 + 0.02, sy * (Y_CMR + 0.02))], "XY", zr0 - 0.02, zr1 + 0.02, bevel=0.0)
                         for sy in (-1, 1)])
    ch.add(cr)
    h0, h1 = HOOK_BOLT_Z
    obs = [lib.prism("p", lib.rect2d(-0.066, 0.066, h0 - 0.016, h1 + 0.016, r=0.010), "YZ", X, X + 0.008, mat=BLK, bevel=0.0015,
                     holes=[lib.circle2d(y, z, 0.0062, 12) for y in (-0.045, 0.045) for z in HOOK_BOLT_Z]),
           lib.tube("h", [(X + 0.006, 0, h0 + 0.032), (X + 0.036, 0, h0 + 0.032), (X + 0.086, 0, h0 + 0.018), (X + 0.088, 0, h0 - 0.022),
                          (X + 0.052, 0, h0 - 0.032), (X + 0.034, 0, h0 - 0.020)], 0.0125, seg=18, fillet=0.024, mat=BLK)]
    lib.join("tow_hook_rear", obs, asm=ch)
    _hex_bolts("tow_hook_rear_bolts", [(X + 0.008, y, z) for y in (-0.045, 0.045) for z in HOOK_BOLT_Z], (1, 0, 0),
               r=0.0095, h=0.007, asm=ch)
    _rivets("frame_rivets", rivets, ch)

    # ---- what unbolts from the frame ------------------------------------------------
    th = Asm("chassis_tow_hooks", "Front tow hooks", "chassis", parent=ch, out=(-1, 0, 0.6),
             info={"Quantity": "2", "Fixing": "Two bolts each, on top of the frame horns"})
    for sy, sn in ((-1, "L"), (1, "R")):
        y, z, d = sy * YH, zt_(-0.5), -0.025
        P = lib.fillet3d([(d - 0.470, y, z + 0.016), (d - 0.506, y, z + 0.014), (d - 0.541, y, z + 0.022), (d - 0.541, y, z + 0.066),
                          (d - 0.502, y, z + 0.070), (d - 0.497, y, z + 0.062)], 0.026, 7)
        rr = [0.0135 if k < len(P) * 0.6 else 0.0135 - 0.0065 * (k / (len(P) - 1) - 0.6) / 0.4 for k in range(len(P))]
        hook = lib.tube("h", P, rr, seg=18, mat=BLK, smooth=60)
        base = lib.box("b", d - 0.492, d - 0.428, y - 0.019, y + 0.019, z, z + 0.027, mat=BLK, bevel=0.005)
        latch = _strip("l", [(d - 0.486, y, z + 0.0285), (d - 0.497, y, z + 0.0285), (d - 0.4965, y, z + 0.058), (d - 0.490, y, z + 0.078)],
                       (0, 1, 0), 0.014, 0.0016, fillet=0.003, mat="steel_dark")
        lib.join(f"tow_hook_{sn}", [hook, base], asm=th)
        lib.join(f"tow_hook_latch_{sn}", [latch], asm=th)
        _hex_bolts(f"tow_hook_bolts_{sn}", [(x, y, z + 0.027) for x in (d - 0.474, d - 0.443)], (0, 0, 1), r=0.0095, h=0.007, asm=th)

    bm_ = Asm("chassis_body_mounts", "Body mount cushions", "chassis", parent=ch, out=(0, 0, 1),
              info={"Material": "Rubber, steel washer on top", "Quantity": "10"})
    bs = Asm("chassis_bump_stops", "Bump stops", "chassis", parent=ch, out=(0, 0, -1),
             info={"Quantity": "4", "Position": "Above each axle, between spring and frame"})
    for sy, sn in ((-1, "L"), (1, "R")):
        for i, (mx, my, z0, ztop) in enumerate(BODY_MOUNTS):
            c, h = (mx, sy * my), ztop - 0.0045 - z0
            lib.lathe(f"body_mount_cushion_{sn}{i + 1}",
                      [(0.0095, 0.0), (0.025, 0.0), (0.028, h * 0.15), (0.028, h * 0.85), (0.024, h),
                       (0.0095, h)], origin=(*c, z0), axis=(0, 0, 1), seg=24, closed=True,
                      mat="rubber", asm=bm_, smooth=50)
            lib.ring(f"body_mount_washer_{sn}{i + 1}", (*c, ztop - 0.0045), (*c, ztop - 0.0008),
                     0.023, 0.0095, seg=24, mat="zinc", asm=bm_)
        for tag, bx, by, z in (("F", S.X_FRONT_AXLE, S.Y_RAIL, zb_(0.0) - 0.006), ("R", S.X_REAR_AXLE, Y_SPRING_R, zb_(S.X_REAR_AXLE) - 0.004)):
            obs = [lib.prism("r", lib.fillet2d([(bx - 0.034, z - 0.004, 0.002), (bx + 0.034, z - 0.004, 0.002),
                                                (bx + 0.030, z - 0.052, 0.014), (bx - 0.030, z - 0.052, 0.014)], n=5),
                             "XZ", sy * (by - 0.025), sy * (by + 0.025), mat="rubber", bevel=0.005),
                   lib.box("p", bx - 0.042, bx + 0.042, sy * (by - 0.027), sy * (by + 0.027), z - 0.005, z, mat=BLK, bevel=0.001)]
            lib.join(f"bump_stop_{tag}_{sn}", obs, asm=bs)
            _hex_bolts(f"bump_stop_bolts_{tag}_{sn}", [(bx + dx, sy * by, z - 0.005) for dx in (-0.0375, 0.0375)], (0, 0, -1),
                       r=0.0042, h=0.004, asm=bs)

    _engine_cover(ch)
    _engine_side_covers(ch)
    _transfer_cover(ch)
    return ch


def _transfer_cover(ch):
    """Pressed cover under the transfer case (51495): one big sheet bolted to the undersides of the rails."""
    sk = Asm("chassis_skid_plate", "Transfer case cover", "chassis", parent=ch, out=(0, 0, -1),
             info={"Type": "Pressed steel, one piece", "Fixing": "Bolted under both side rails"})
    ss = lambda a, b, v: (lambda t: t * t * (3 - 2 * t))(min(max((v - a) / (b - a), 0.0), 1.0))
    # the brake drum behind the case stays in full view (570437, 570441): the cover ends ahead of it. SH moves the whole pressing
    SH = -0.130
    X0, X1 = 1.030 + SH, 1.455 + SH
    ztop = zb_(1.100) - 0.0006                                # the rail bottoms are level here (0.366)

    def z(x, y):
        x = x - SH
        a = 1 - ss(yi(x + SH) - 0.054, yi(x + SH) - 0.032, abs(y))   # wall inside the rails
        deep = 0.012 * a                                         # general level: the exhaust passes just over it
        case = ss(-0.130, -0.060, y) * (1 - ss(0.240, 0.278, y)) * ss(1.030, 1.085, x) * (1 - ss(1.405, 1.455, x))
        deep += 0.022 * case * a
        rib = 0.0
        for yc in (-0.030, 0.095):                               # two pressed beads along the bowl
            rib += math.exp(-((y - yc) / 0.011) ** 2) * ss(1.080, 1.120, x) * (1 - ss(1.360, 1.400, x))
        # soft folds of the pressing: they fan out from the drain hole and leave the front edge wavy
        fan = math.atan2(y + 0.030, x - 1.165)
        dist = math.hypot(x - 1.165, y + 0.030)
        rib += 1.0 * (0.5 + 0.5 * math.cos(7 * fan)) * math.exp(-((dist - 0.085) / 0.040) ** 2) * a
        rib += 1.1 * (1 - ss(1.030, 1.105, x)) * (0.5 + 0.5 * math.cos((y - 0.02) * 2 * math.pi / 0.145)) * a
        rib += 1.3 * math.exp(-((x - 1.300) / 0.020) ** 2) * ss(-0.265, -0.200, y) * (1 - ss(0.120, 0.215, y))
        for xc, yc, r in ((1.085, -0.185, 0.050), (1.385, -0.165, 0.060), (1.385, 0.145, 0.060)):
            rib -= 1.3 * math.exp(-((x - xc) ** 2 + (y - yc) ** 2) / r ** 2 * 1.6) * a      # raised round bosses
        return ztop - deep - 0.006 * rib

    nx, ny, t, e = 64, 120, 0.0028, 1e-4
    bm = bmesh.new()
    up, lo = [], []
    for i in range(nx + 1):
        ru, rl = [], []
        Y1 = sum(rail_y(X0 + (X1 - X0) * i / nx)) / 2 + 0.022    # flanges out to the middle of the rails
        for j in range(ny + 1):
            # corners cut back, as on the pressing: the flanges are shorter than the middle
            y = -Y1 + 2 * Y1 * j / ny
            xa = X0 + 0.020 * math.exp(-((abs(y) - 0.205) / 0.045) ** 2) + 0.010 * math.exp(-((y - 0.02) / 0.04) ** 2)
            xb = X1 - 0.018 * math.exp(-((y - 0.05) / 0.07) ** 2) - 0.010 * math.exp(-((y + 0.20) / 0.04) ** 2)
            x = xa + (xb - xa) * i / nx
            p = Vector((x, y, z(x, y)))
            n = Vector((-(z(x + e, y) - p.z) / e, -(z(x, y + e) - p.z) / e, 1.0)).normalized()
            ru.append(bm.verts.new(p))
            rl.append(bm.verts.new(p - n * t))
        up.append(ru)
        lo.append(rl)
    for i in range(nx):
        for j in range(ny):
            bm.faces.new((up[i][j], up[i + 1][j], up[i + 1][j + 1], up[i][j + 1]))
            bm.faces.new((lo[i][j], lo[i][j + 1], lo[i + 1][j + 1], lo[i + 1][j]))
    for i in range(nx):
        for j in (0, ny):
            bm.faces.new((up[i][j], lo[i][j], lo[i + 1][j], up[i + 1][j]))
    for j in range(ny):
        for i in (0, nx):
            bm.faces.new((up[i][j], up[i][j + 1], lo[i][j + 1], lo[i][j]))
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    ob = lib.obj_from_bm("skid_plate", bm, mat=BLK, smooth=50)
    cut = [lib.cyl("c", (x + SH, y, 0.33), (x + SH, y, 0.47), r, seg=32) for x, y, r in
           ((1.085, -0.185, 0.020), (1.385, -0.165, 0.029), (1.385, 0.145, 0.029), (1.165, -0.030, 0.037))]
    cut += [lib.cyl("c", (x + SH, y, 0.33), (x + SH, y, 0.47), 0.006, seg=12) for x, y in ((1.250, 0.130), (1.240, -0.180))]
    lib.boolean_cut(ob, cut)
    sk.add(ob)
    pts = [(x + SH, sy * (sum(rail_y(x + SH)) / 2 + dy), ztop - t) for sy in (-1, 1) for x in (1.065, 1.240, 1.420) for dy in (-0.012, 0.012)]
    _hex_bolts("skid_plate_bolts", pts, (0, 0, -1), r=0.0075, h=0.0055, asm=sk)


Y_CRANK = S.Y_POWER               # the engine's axis: the bowl of the cover follows it


def _engine_cover(ch):
    """Cover 51441 (03.1969 - 01.1979) across the frame behind cross-member #1, with the bowl under the crank pulley."""
    ec = Asm("chassis_engine_cover", "Engine under cover, front", "chassis", parent=ch, out=(0, 0, -1),
             info={"Type": "Pressed steel", "Fixing": "Bolted between the side rails"})
    X0, X1, z0, t = -0.262, -0.122, 0.5450, 0.0022
    ss = lambda v: (lambda q: q * q * (3 - 2 * q))(min(max(v, 0.0), 1.0))
    ye = min(yi(X0), yi(X1)) - 0.0010

    def z(x, y):
        a = abs(y - Y_CRANK) / 0.118
        bowl = math.sqrt(max(1 - a * a, 0.0)) if a < 1 else 0.0
        lip = 0.004 * math.exp(-((x - X0) / 0.006) ** 2)                     # stiffening front edge
        bead = 0.0022 * math.exp(-((x + 0.228) / 0.006) ** 2) * ss((abs(y - Y_CRANK) - 0.125) / 0.02) * ss((ye - 0.030 - abs(y)) / 0.02)
        return z0 - 0.050 * bowl * ss((x - X0 - 0.012) / 0.060) + lip - bead

    nx, ny = 28, 150
    bm = bmesh.new()
    up, lo = [], []
    for i in range(nx + 1):
        x = X0 + (X1 - X0) * i / nx
        ys = [-ye + 2 * ye * j / ny for j in range(ny + 1)]
        up.append([bm.verts.new((x, y, z(x, y))) for y in ys])
        lo.append([bm.verts.new((x, y, z(x, y) - t)) for y in ys])
    for i in range(nx):
        for j in range(ny):
            bm.faces.new((up[i][j], up[i + 1][j], up[i + 1][j + 1], up[i][j + 1]))
            bm.faces.new((lo[i][j], lo[i][j + 1], lo[i + 1][j + 1], lo[i + 1][j]))
        for j in (0, ny):
            bm.faces.new((up[i][j], lo[i][j], lo[i + 1][j], up[i + 1][j]))
    for j in range(ny):
        for i in (0, nx):
            bm.faces.new((up[i][j], up[i][j + 1], lo[i][j + 1], lo[i][j]))
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    plate = lib.obj_from_bm("engine_cover_sheet", bm, mat=BLK, smooth=50)
    lib.boolean_cut(plate, [lib.prism("c", lib.rect2d(-0.212, -0.172, -0.247, -0.187, r=0.012), "XY", z0 - 0.02, z0 + 0.02, bevel=0.0)]
                    + [lib.cyl("c", (ESC_X, y, z0 - 0.02), (ESC_X, y, z0 + 0.02), 0.0046, seg=16) for y in ESC_Y])
    ec.add(plate)
    obs, pts = [], []
    for sy in (-1, 1):                                                        # turned-up ends with two bolts into each rail
        obs.append(lib.prism("f", lib.fillet2d([(X0 + 0.004, z0 - 0.002, 0.002), (X1 - 0.004, z0 - 0.002, 0.002), (X1 - 0.004, z0 + 0.034, 0.010),
                                                (X0 + 0.004, z0 + 0.034, 0.010)], n=4), "XZ", sy * (ye - 0.0022), sy * ye, mat=BLK, bevel=0.0006))
        pts += [(x, sy * (ye - 0.0022), z0 + 0.018) for x in (-0.225, -0.160)]
    lib.join("engine_cover_ends", obs, asm=ec)
    lib.join("engine_cover_bolts", [lib.cyl("b", p, (p[0], p[1] - math.copysign(0.006, p[1]), p[2]), 0.0070, seg=6, mat="zinc") for p in pts], asm=ec)
    # 51405: the small plate that closes the hole in it
    hp = [lib.prism("p", lib.rect2d(-0.222, -0.162, -0.257, -0.177, r=0.008), "XY", z0 - t - 0.0024, z0 - t - 0.0004, mat=BLK, bevel=0.0006)]
    hp += [lib.cyl("b", (-0.192, y, z0 - t - 0.0022), (-0.192, y, z0 - t - 0.0070), 0.0055, seg=6, mat="zinc") for y in (-0.252, -0.182)]
    lib.join("engine_cover_hole_plate", hp, asm=ec)


ESC_X, ESC_Y = -0.1335, (0.2350, -0.2350)     # bolts that hold the front edges of the side covers to cover 51441


def _engine_side_covers(ch):
    """Covers 51443 (right) and 51444 (left), fig. 51-52 (MB8983B, 6903 - 8007), asked for by the owner of a 1979 BJ40 (IH8MUD, 23 Dec 2026):
    shallow pans on both sides of the oil pan behind cover 51441. Outlines as in the figure, scaled by the width of 51441 (1.6 mm per pixel):
    the right one is longer and stepped on its outer side (clear of the engine mount bracket and the fuel hoses), the left one is a short
    wedge; a bolt 91651-40825 from above holds the raised rear end. Heights and the tabs on the rails are fitted to this model."""
    t, z0 = 0.0016, 0.5404                    # underside of the floor, level with cover 51441
    ss = lambda v: (lambda q: q * q * (3 - 2 * q))(min(max(v, 0.0), 1.0))
    x0 = -0.1500
    for sn, side_, sy, plan, xt, yb in (
            ("R", "right", 1, [(x0, 0.1960, 0.006), (x0, 0.3050, 0.003), (-0.0020, 0.3050, 0.010), (0.0200, 0.2380, 0.012), (0.1600, 0.2380, 0.012), (0.1720, 0.2860, 0.010),
                               (0.2480, 0.2860, 0.012), (0.2620, 0.1620, 0.012), (-0.1160, 0.1620, 0.012)], 0.2100, 0.2640),
            ("L", "left", -1, [(x0, 0.2060, 0.006), (x0, 0.3050, 0.003), (-0.0100, 0.3050, 0.020), (0.1420, 0.2820, 0.014), (0.1560, 0.1980, 0.014), (0.0300, 0.1840, 0.030),
                               (-0.1160, 0.1840, 0.012)], 0.1080, 0.2640)):
        sc = Asm(f"chassis_engine_side_cover_{sn}", f"Engine under cover, {side_} side", "chassis", parent=ch, out=(0, 0, -1),
                 info={"Type": "Pressed steel", "Location": "Beside the oil pan, behind the front cover", "Fixing": "Bolted to the front cover and to the side rail"})
        P = lib.fillet2d(plan, n=6)
        n = len(P)
        area = sum(P[i - 1][0] * P[i][1] - P[i][0] * P[i - 1][1] for i in range(n))
        sg = 1 if area > 0 else -1

        def off(d):                                                       # outline drawn in by d
            out = []
            for i in range(n):
                a, b, c = Vector(P[i - 1]), Vector(P[i]), Vector(P[(i + 1) % n])
                n1, n2 = (Vector((-(q - p).y, (q - p).x)).normalized() * sg for p, q in ((a, b), (b, c)))
                m = (n1 + n2).normalized()
                out.append(b + m * (d / max(m.dot(n1), 0.5)))
            return out

        def rim(x, y):                                                    # height of the turned-up edge: none where it lies on 51441, low under the mount bracket
            h = 0.0165 * ss((x + 0.112) / 0.030)
            if sn == "R":
                h = h * (1 - ss((y - 0.180) / 0.018) * (1 - ss((x - 0.012) / 0.018)))
            return h

        def lift(x):                                                      # the front lip lies on 51441, the rear end on the rail's tab
            return 0.0050 * (1 - ss((x + 0.1190) / 0.0110)) + 0.0114 * ss((x - (xt - 0.050)) / 0.022)

        r = 0.0045
        prof = [(r, 0.0, 0), (r * 0.293, r * 0.293, 0), (0.0, r, 0), (0.0, r, 1), (t, r, 1), (t, r, 0), (t + (r - t) * 0.293, t + (r - t) * 0.293, 0), (r, t, 0)]
        bm = bmesh.new()
        loops = []
        for d, z, top in prof:
            row = []
            for q, p in zip(off(d), P):
                h = rim(*p)
                zz = z + h * top if h > 0.004 else min(z, t) + h * top    # no rim: just the edge of the sheet
                row.append(bm.verts.new((q.x, q.y, z0 + zz)))
            loops.append(row)
        for A, B_ in zip(loops, loops[1:]):
            for j in range(n):
                k = (j + 1) % n
                bm.faces.new((A[j], A[k], B_[k], B_[j]))
        for lp in (loops[0], loops[-1]):
            es = [bm.edges.get((lp[j], lp[(j + 1) % n])) for j in range(n)]
            bmesh.ops.triangle_fill(bm, use_beauty=True, use_dissolve=False, edges=es)
        for x in [-0.1190 + 0.0022 * k for k in range(6)] + [xt - 0.050 + 0.0022 * k for k in range(11)]:
            bmesh.ops.bisect_plane(bm, geom=bm.verts[:] + bm.edges[:] + bm.faces[:], plane_co=(x, 0, 0), plane_no=(1, 0, 0), dist=1e-6)
        for v in bm.verts:
            v.co.z += lift(v.co.x)
            v.co.y *= sy
        pan = lib.obj_from_bm(f"engine_side_cover_{sn}", bm, mat=BLK, smooth=40)
        zr, zf = z0 + lift(xt) + t, z0 + lift(ESC_X) + t
        holes = [lib.cyl("c", (ESC_X, sy * ESC_Y[0], z0 - 0.01), (ESC_X, sy * ESC_Y[0], z0 + 0.02), 0.0046, seg=16), lib.cyl("c", (xt, sy * yb, zr - 0.01), (xt, sy * yb, zr + 0.01), 0.0046, seg=16)]
        holes += [lib.cyl("c", (x, sy * 0.2100, z0 - 0.01), (x, sy * 0.2100, z0 + 0.01), 0.0055, seg=18) for x in ((-0.060, 0.045) if sn == "R" else (-0.060, 0.010))]      # drain holes along the inner edge
        lib.boolean_cut(pan, holes)
        # the pad pressed round the bolt
        pad = lib.prism("p", lib.rect2d(xt - 0.018, xt + 0.018, *sorted((sy * (yb - 0.022), sy * (yb + 0.014))), 0.006, 5), "XY", zr - 0.0002, zr + 0.0014, mat=BLK, bevel=0.0010,
                        holes=[lib.circle2d(xt, sy * yb, 0.0046, 16)])
        pan = lib.join(f"engine_side_cover_{sn}", [pan, pad], asm=sc)
        pan.modifiers.new("WN", "WEIGHTED_NORMAL").keep_sharp = True       # the flat floor must read as flat
        bolt = lambda x, y, z, up: [lib.cyl("b", (x, y, z), (x, y, z + up * 0.0016), 0.0085, seg=20, mat="zinc"), lib.cyl("b", (x, y, z + up * 0.0014), (x, y, z + up * 0.0070), 0.0065, seg=6, mat="zinc", smooth=None),
                                    lib.cyl("b", (x, y, z), (x, y, z - up * 0.0160), 0.0039, seg=12, mat="zinc")]
        lib.join(f"engine_side_cover_bolts_{sn}", bolt(xt, sy * yb, zr + 0.0014, 1) + bolt(ESC_X, sy * ESC_Y[0], 0.5450 - 0.0022, -1), asm=sc)
        # tab on the inner face of the rail with a weld nut under it
        zt = zr - t - 0.0004
        lib.join(f"engine_cover_tab_{sn}", [
            lib.prism("p", lib.fillet2d([(xt - 0.018, sy * (YI + 0.001), 0), (xt + 0.018, sy * (YI + 0.001), 0), (xt + 0.014, sy * (yb - 0.012), 0.008), (xt - 0.014, sy * (yb - 0.012), 0.008)], n=5), "XY", zt - 0.0030, zt,
                      mat=BLK, bevel=0.0006, holes=[lib.circle2d(xt, sy * yb, 0.0044, 16)]),
            lib.box("p", xt - 0.018, xt + 0.018, sy * (YI - 0.0030), sy * (YI + 0.001), zt - 0.0030, zt + 0.0130, mat=BLK, bevel=0.0006),
            lib.ring("p", (xt, sy * yb, zt - 0.0085), (xt, sy * yb, zt - 0.0028), 0.0072, 0.0044, seg=6, mat=BLK)], asm=ch)


# --------------------------------------------------------------------------
# bumpers
# --------------------------------------------------------------------------
# rear bumperettes 52152 / 52153, fig. 52-53: a hat-shaped strip with a tab on the cross-member at BOTH ends, two M8 x 25 bolts (91611-40825) in
# each. hj 60 on IH8MUD, 24 Dec 2026: "the rear bumper 4 holes". Sizes: photos 570388, 570390 and 570400 of the 1978 car solved together
# (scale from the 1660 mm body, spread between photo sets 3 mm in width and height, 6 mm in depth); the side view 570383 agrees.
BUMPERETTE_Y = 0.3278                 # its middle
BUMPERETTE_BOLT = 0.1344              # bolts either side of the middle
BUMPERETTE_BOLT_Z = (0.568, 0.6315)
BUMPERETTE_D = 0.178                  # how far its face stands behind the cross-member
HOOK_BOLT_Z = (0.5735, 0.6215)        # tow hook, from the same photos


def _bumper_front():
    b = Asm("bumper_front", "Front bumper", "chassis", out=(-1, 0, 0), info={
        "Type": "Pressed steel channel",
        "Fixing": "Bolted to the frame horns, gusset plates above and below",
    })
    xf, zc, hz, t = S.X_BUMPER_FRONT, 0.525, 0.0535, 0.0045  # its face is plain: the bolts go through the flanges (570375)
    ends = [(0.600, 1.0, 1.0, 0.0), (0.690, 0.99, 1.0, 0.004), (0.728, 0.955, 0.98, 0.010), (0.746, 0.88, 0.90, 0.016),
            (0.756, 0.78, 0.80, 0.022), (0.760, 0.66, 0.70, 0.027)]
    stations = [(-y, kz, kx, dx) for y, kz, kx, dx in reversed(ends)] + ends
    beam = _channel("bumper_beam", xf, 1, 0.065, zc, hz, t, stations, mat="ch_bumper", smooth=35)
    b.add(beam)
    x_plate = X_RAIL_F - 0.006           # front face of the horn end plates
    for sy, sn in ((-1, "L"), (1, "R")):
        yc = sy * YH
        # box-section stay welded inside the channel, seats on the horn end plate
        lib.prism(f"bumper_standoff_{sn}", lib.rect2d(yc - 0.040, yc + 0.040, 0.4800, 0.5700, r=0.006), "YZ",
                  xf + t, x_plate, mat="ch_bumper", asm=b, bevel=0.001,
                  holes=[lib.rect2d(yc - 0.036, yc + 0.036, 0.4840, 0.5660, r=0.004)])
        # triangular gussets: one on top of the horn under the top flange, one under the horn
        for nm, z0, zf, up, xe in (("top", 0.5750, zc + hz, 1, -0.540), ("bottom", 0.4710, zc - hz, -1, -0.608)):
            g = lib.fillet2d([(xf + 0.015, sy * 0.225, 0.004), (xf + 0.015, sy * 0.450, 0.004),
                              (xf + 0.052, sy * 0.450, 0.010), (xe, sy * (YH + 0.028), 0.006),
                              (xe, sy * (YH - 0.028), 0.006), (xf + 0.052, sy * 0.225, 0.010)], n=4)
            lib.prism(f"bumper_gusset_{nm}_{sn}", g, "XY", z0 - 0.0003 * up, z0 + 0.004 - 0.0003 * up, mat="ch_bumper", asm=b, bevel=0.001)
            pts = [(xf + 0.036, sy * y, zf) for y in (0.258, 0.392, 0.434)]
            if up > 0:
                pts += [(-0.600, yc + dy, z0 + 0.004) for dy in (-0.018, 0.018)]
            _hex_bolts(f"bumper_gusset_bolts_{nm}_{sn}", pts, (0, 0, up), asm=b)
    # 52176, the guide of the crank handle, is in the catalogue but not on the 1978 car (570375, 570433): left out
    return b


def _bumper_rear():
    b = Asm("bumper_rear", "Rear bumperettes", "chassis", out=(1, 0, 0), info={
        "Type": "Two hat-shaped strips of pressed steel, a tab at each end",
        "Fixing": "Four bolts each, M8 x 25, to the rear cross-member",
    })
    X, t, D = S.X_CHASSIS_REAR + 0.0002, 0.0042, BUMPERETTE_D
    # half of the strip in plan, middle of the sheet: tab, wall leaning out a little, corner, face
    W = Vector((X + 0.110, 0.1075, 0))
    half = lib.fillet3d([(X + t / 2, 0.1530, 0), (X + t / 2, 0.0985, 0), W], 0.022, 9)[:-1]
    half += lib.fillet3d([W, (X + D - t / 2, 0.1125, 0), (X + D - t / 2, 0.0, 0)], 0.034, 12)
    half = [Vector(p) for p in half]
    plan = half + [Vector((p.x, -p.y, 0)) for p in reversed(half[:-1])]
    dense = []
    for a, c in zip(plan[:-1], plan[1:]):
        m = max(1, int((c - a).length / 0.008))
        dense += [a.lerp(c, k / m) for k in range(m)]
    dense.append(plan[-1])
    runs = [0.0]
    for a, c in zip(dense[:-1], dense[1:]):
        runs.append(runs[-1] + (c - a).length)
    for sy, sn in ((-1, "L"), (1, "R")):
        secs = []
        for i, p in enumerate(dense):
            d = (dense[min(i + 1, len(dense) - 1)] - dense[max(i - 1, 0)]).normalized()
            n = Vector((-d.y, d.x, 0)) * t / 2
            e = min(runs[i], runs[-1] - runs[i])                 # distance along the strip from the nearer end
            k = min(max((e - 0.055) / 0.145, 0.0), 1.0)
            zt_, zb_ = 0.652, 0.5475 - 0.0475 * k * k * (3 - 2 * k)      # top edge straight; the tabs are as deep as the cross-member
            c_ = 0.004 * (1 - math.sqrt(max(0.0, 1 - (1 - min(e / 0.004, 1.0)) ** 2)))      # rounded free corners
            y = lambda v: sy * (BUMPERETTE_Y + v)
            secs.append([(p.x + n.x, y(p.y + n.y), zt_ - c_), (p.x - n.x, y(p.y - n.y), zt_ - c_),
                         (p.x - n.x, y(p.y - n.y), zb_ + c_), (p.x + n.x, y(p.y + n.y), zb_ + c_)])
        bar = lib.loft(f"bumperette_{sn}", secs, mat="ch_bumper", smooth=35)
        bolts = [(sy * (BUMPERETTE_Y + d), z) for d in (-BUMPERETTE_BOLT, BUMPERETTE_BOLT) for z in BUMPERETTE_BOLT_Z]
        cut = [lib.cyl("cut", (X - 0.01, y, z), (X + 0.02, y, z), 0.0050, seg=16) for y, z in bolts]
        cut.append(lib.cyl("cut", (X + D - 0.02, sy * BUMPERETTE_Y, 0.573), (X + D + 0.02, sy * BUMPERETTE_Y, 0.573), 0.0100, seg=24))
        lib.boolean_cut(bar, cut)
        b.add(bar)
        for i, (y, z) in enumerate(bolts):
            c = Vector((X + t, y, z))
            lib.join(f"bumperette_bolt_{sn}{i + 1}", [
                lib.cyl("w", c + Vector((0.0002, 0, 0)), c + Vector((0.0018, 0, 0)), 0.0115, seg=24, mat="zinc"),
                lib.cyl("h", c + Vector((0.0018, 0, 0)), c + Vector((0.0073, 0, 0)), 0.0075, seg=6, mat="zinc", smooth=None),
                lib.cyl("s", c - Vector((0.0232, 0, 0)), c + Vector((0.0018, 0, 0)), 0.0040, seg=14, mat="zinc")], asm=b)
    return b


# --------------------------------------------------------------------------
# fuel tank (in the cab, under the passenger seat)
# --------------------------------------------------------------------------
# the neck ends inside the cup behind the lid of body.py (hole r 0.030 at X 1.888, Z 0.968)
FILLER_MOUTH = Vector((1.888, S.Y_BODY - 0.039, 0.968))


# The tank 77100-60042 (01.1975 - 01.1979): a wrapped shell with two flanged end plates, a trapezoid in plan. The outer
# end follows the door, the inner one runs away from the tunnel toward the rear. Plan corners (X, Y) of the shell:
# Real size (photos of a new 77100-60042, forum.ih8mud.com thread 1269094): 489 mm wide at the front, 686 at the rear, 204 high.
# It sets the seat box around it (interior.py / body.py, 570421) and stands on pads on the platform S.Z_TANK_PAN inside the box.
TANK_X = (1.140, 1.690)
TANK_Y_IN = (0.179, 0.054)        # inner end at the front and at the rear edge
TANK_Y_OUT = (0.6623, 0.735)       # outer end
TANK_Z = (S.Z_TANK_PAN + 0.012, S.Z_TANK_PAN + 0.216)
DZ_TANK = TANK_Z[1] - 0.876      # parts laid out on a top at 0.876 follow the top
P_FUEL_RETURN = (1.111, 0.300, S.Z_TANK_PAN + 0.040)      # foot of the return pipe, 22 mm ahead of P_FUEL_TANK_OUT: one oval grommet for both


def tank_y(x, outer):
    """Y of the tank's inner or outer end at x."""
    a, b = TANK_Y_OUT if outer else TANK_Y_IN
    return a + (b - a) * (x - TANK_X[0]) / (TANK_X[1] - TANK_X[0])


def _fuel_tank():
    ft = Asm("fuel_tank", "Fuel tank", "chassis", out=(0, 1, 0.5), info={
        "Capacity": "62 litres",
        "Location": "Inside the cab, under the passenger seat",
    })
    (xa, xb), (za, zb) = TANK_X, TANK_Z

    def outline(g, r=0.092):                                  # section of the shell, grown by g
        return lib.rect2d(xa - g, xb + g, za - g, zb + g, r=r + g, n=14)
    secs = []
    # recess of the inner end plate, its rolled seam, the shell, the outer seam, the outer recess
    for g, d, o in ((-0.0045, 0.012, 0), (-0.0035, 0.0, 0), (0.0016, 0.0, 0), (0.0022, 0.0015, 0), (0.0022, 0.009, 0), (0.0, 0.0115, 0),
                    (0.0, 0.0115, 1), (0.0022, 0.009, 1), (0.0022, 0.0015, 1), (0.0016, 0.0, 1), (-0.0035, 0.0, 1), (-0.0045, 0.012, 1)):
        secs.append([(x, tank_y(x, o) + (-d if o else d), z) for x, z in outline(g)])
    shell = lib.loft("tank_shell", secs, mat="ch_tank", smooth=35)
    bm = bmesh.new()
    bm.from_mesh(shell.data)
    print("[tank] %.1f litres" % abs(bm.calc_volume() * 1000))
    bm.free()
    sx, sy_ = 1.249, 0.526                                    # fuel gauge sender
    bx, by = 1.398, 0.472                                     # breather pipe
    T = Vector((1.655, 0.668, 0.843 + DZ_TANK))                         # filler stub: mouth of the tank and corner of the hose
    H = Vector((1.722, 0.682, 0.927))
    u0 = (H - T).normalized()
    dish = lambda x, y, r: lib.lathe("cut", [(0.0, -0.0060), (r * 0.80, -0.0060), (r * 0.90, -0.0045), (r, 0.0002), (r, 0.02), (0.0, 0.02)],
                                     origin=(x, y, zb), axis=(0, 0, 1), seg=36)
    lib.boolean_cut(shell, [dish(sx, sy_, 0.048), dish(bx, by, 0.036),
                            lib.cyl("cut", (sx, sy_, zb - 0.150), (sx, sy_, zb + 0.01), 0.024, seg=24),
                            lib.cyl("cut", T - u0 * 0.080, T + u0 * 0.060, 0.0215, seg=24),
                            lib.cyl("cut", (1.300, 0.470, za - 0.01), (1.300, 0.470, za + 0.004), 0.018, seg=24)])
    ft.add(shell)
    lib.ring("tank_filler_stub", T - u0 * 0.022, T + u0 * 0.040, 0.0245, 0.0215, mat="ch_tank", asm=ft)

    def on_end(ob, outer):                                    # a part built at y = 0 goes onto a leaning end plate
        for v in ob.data.vertices:
            v.co.y += tank_y(v.co.x, outer) + (-0.012 if outer else 0.012)
        return ob
    # pressings of the end plates: two long beads that run together toward the middle, a cartouche on the inner one
    obs = []
    xm, zm = (xa + xb) / 2, (za + zb) / 2
    for outer in (0, 1):
        sg = 1 if outer else -1
        y0, y1 = sorted((-0.001 * sg, 0.0028 * sg))
        for k in (-1, 1):
            tri = lambda e: lib.fillet2d([(xm + k * (0.070 + 2.2 * e), zm - 0.016 + e * 0.6, 0.010), (xm + k * (0.205 - e), zm - 0.066 + e, 0.030),
                                          (xm + k * (0.232 - e), zm, 0.05), (xm + k * (0.205 - e), zm + 0.066 - e, 0.030),
                                          (xm + k * (0.070 + 2.2 * e), zm + 0.016 - e * 0.6, 0.010)][::k], n=5)
            obs.append(on_end(lib.prism("o", tri(0.0), "XZ", y0, y1, holes=[tri(0.0085)], mat="ch_tank", bevel=0.0012), outer))
        if not outer:
            box = lambda e: lib.rect2d(xm - 0.060 + e, xm + 0.060 - e, zm - 0.062 + e, zm + 0.062 - e, r=0.016)
            obs.append(on_end(lib.prism("o", box(0.0), "XZ", y0, y1, holes=[box(0.0075)], mat="ch_tank", bevel=0.0012), outer))
    for x, y in ((1.300, 0.325), (1.395, 0.620), (1.520, 0.270), (1.520, 0.440)):             # shallow pips in the top
        obs.append(lib.lathe("d", [(0.011, -0.001), (0.0095, 0.0016), (0.0, 0.0022)], origin=(x, y, zb), axis=(0, 0, 1), seg=20, mat="ch_tank"))
    for x, y in ((1.355, 0.395), (1.485, 0.195)):                                             # two small wire clips
        obs.append(lib.box("k", x - 0.012, x + 0.012, y - 0.005, y + 0.005, zb - 0.0005, zb + 0.0015, mat="ch_tank", bevel=0.0005))
        obs.append(lib.box("k", x + 0.004, x + 0.006, y - 0.005, y + 0.005, zb + 0.001, zb + 0.009, mat="ch_tank", bevel=0.0005))
    # strip welded across the rounded front edge
    obs.append(lib.box("k", xa - 0.0065, xa + 0.002, tank_y(xa, 0) + 0.030, tank_y(xa, 1) - 0.030, zm - 0.011, zm + 0.011, mat="ch_tank", bevel=0.0015))
    lib.join("tank_pressings", obs, asm=ft)

    # it stands on three rubber cushions; the cover screwed over it holds it down, there are no straps
    for i, (x0, x1, y0, y1) in enumerate(((1.270, 1.600, 0.195, 0.245), (1.250, 1.310, 0.570, 0.630), (1.540, 1.600, 0.590, 0.650))):
        lib.box(f"tank_pad_{i + 1}", x0, x1, y0, y1, S.Z_TANK_PAN + 0.0005, za, mat="rubber", asm=ft, bevel=0.001)
    lib.join("tank_drain_plug", [
        lib.cyl("g", (1.300, 0.470, za + 0.0045), (1.300, 0.470, za + 0.0025), 0.0140, seg=24, mat="brass"),
        lib.cyl("h", (1.300, 0.470, za + 0.0026), (1.300, 0.470, za - 0.0035), 0.0095, seg=6, mat="zinc")], asm=ft)

    # pipes along the top: the breather of the filler and the three vents of the vapour separator
    rb, rv, zp = 0.0065, 0.0040, zb
    be = (1.655, 0.566, zb + 0.012)                           # where the breather pipe ends
    lib.tube("tank_breather_pipe", [(bx, by, zp - 0.012), (bx + 0.012, by + 0.006, zp + rb), (1.538, 0.546, zp + rb), (1.610, 0.560, zp + rb), be], rb, seg=14,
             fillet=0.014, mat="ch_tank", asm=ft)
    ends = [(1.668, 0.592 + 0.013 * k, zb + 0.013) for k in range(3)]
    va = [(1.222, 0.452, zp - 0.004), (1.233, 0.459, zp + rv), (1.362, 0.550, zp + rv), (1.481, 0.668, zp + rv), (1.575, 0.672, zp + rv),
          (1.625, ends[2][1] + 0.004, zp + rv + 0.002), ends[2]]
    vc = [(1.592, 0.190, zp - 0.004), (1.591, 0.202, zp + rv), (1.586, 0.530, zp + rv), (1.586, 0.541, zp + 2 * rb + 2 * rv - 0.001),
          (1.586, 0.566, zp + 2 * rb + 2 * rv - 0.001), (1.590, 0.580, zp + rv + 0.003), (1.612, ends[0][1], zp + rv + 0.002), ends[0]]
    vb = [(1.606, ends[1][1], zp - 0.004), (1.616, ends[1][1], zp + rv + 0.001), (1.640, ends[1][1], zp + rv + 0.004), ends[1]]
    lib.join("tank_vent_pipes", [lib.tube("v", q, rv, seg=12, fillet=0.008, mat="ch_tank") for q in (va, vb, vc)], asm=ft)
    cl = []
    for (x, y), rr, a in (((1.416, 0.6035), rv, 45), ((1.5884, 0.380), rv, 90), ((1.470, 0.5109), rb, 28)):
        c = lib.join("c", [lib.box("c", -0.005, 0.005, -rr - 0.010, rr + 0.010, -0.0004, 0.0012, mat="ch_tank", bevel=0.0004),
                           lib.box("c", -0.005, 0.005, -rr - 0.0015, rr + 0.0015, 0.0, 2 * rr + 0.0015, mat="ch_tank", bevel=0.0012)])
        R = Matrix.Translation((x, y, zb)) @ Matrix.Rotation(math.radians(a), 4, "Z")
        for v in c.data.vertices:
            v.co = R @ v.co
        cl.append(c)
    lib.join("tank_pipe_clips", cl, asm=ft)

    # two pipes leave the inner end (7751): the return 77277 in the middle of the cartouche, the main outlet 77241 low at the
    # rear corner. Both lie in the recess of the end plate, turn round its front corner and end over the floor's oval hole
    n_in = Vector((-(TANK_Y_IN[0] - TANK_Y_IN[1]) / (xb - xa), -1, 0)).normalized()
    yo = lambda x, d: tank_y(x, 0) + d
    for nm, xo, zo, P, xf in (("return", xm - 0.020, zm, P_FUEL_RETURN, P_FUEL_RETURN[0] + 0.0005), ("outlet", 1.618, za + 0.040, S.P_FUEL_TANK_OUT, S.P_FUEL_TANK_OUT[0] + 0.0005)):
        P = Vector(P)
        foot = Vector((xo, yo(xo, 0.012), zo))
        x1 = xa + (0.032 if zo < zm - 0.02 else 0.020)
        obs = [lib.cyl("u", foot - n_in * 0.001, foot + n_in * 0.0022, 0.013, seg=24, mat="brass"),
               lib.lathe("u", [(0.0, 0.0022), (0.0075, 0.0022), (0.0075, 0.0070), (0.0, 0.0070)], origin=foot, axis=n_in, seg=6, mat="brass", smooth=None),
               lib.tube("u", [foot + n_in * 0.0060, foot + n_in * 0.0074 + Vector((-0.006, 0, 0)), (x1 + 0.060, yo(x1 + 0.060, 0.0046), zo), (x1, yo(x1, -0.0058), zo),
                              (xf, yo(xf, -0.0058), zo - 0.004), (xf, max(P.y - 0.040, TANK_Y_IN[0] - 0.006), max(zo - 0.014, P.z + 0.026)), (P.x, P.y, P.z + 0.022), P],
                        0.0040, seg=12, fillet=0.009, fillet_n=5, mat="brass")]
        lib.join(f"tank_{nm}_union", obs, asm=ft)
    zb = zb - 0.006                                           # the sender sits in its dish

    # sender unit: flange with five screws, the float arm hangs into the tank
    sd_ = Asm("fuel_tank_sender", "Fuel gauge sender", "chassis", parent=ft, out=(0, 0, 1),
              info={"Fixing": "5 screws in the top of the tank"})
    lib.cyl("sender_flange", (sx, sy_, zb), (sx, sy_, zb + 0.004), 0.033, mat="zinc", asm=sd_, edge=0.001)
    lib.bolt_circle("sender_screws", (sx, sy_, zb + 0.004), (0, 0, 1), 0.027, 5, 0.0035, 0.0025,
                    hexagon=False, mat="steel", asm=sd_)
    lib.cyl("sender_terminal", (sx, sy_, zb + 0.004), (sx, sy_, zb + 0.011), 0.010, seg=20,
            mat="plastic_black", asm=sd_, edge=0.001)
    lib.cyl("sender_terminal_stud", (sx, sy_, zb + 0.011), (sx, sy_, zb + 0.0155), 0.0028, seg=10,
            mat="brass", asm=sd_)
    lib.box("sender_body", sx - 0.014, sx + 0.014, sy_ - 0.009, sy_ + 0.009, zb - 0.060, zb, mat="zinc",
            asm=sd_, bevel=0.002)
    lib.tube("sender_float_arm", [(sx, sy_, zb - 0.050), (sx + 0.006, sy_, zb - 0.085),
                                  (sx + 0.004, sy_, zb - 0.125)], 0.0016, seg=8, mat="steel", asm=sd_)
    lib.cyl("sender_float", (sx + 0.004, sy_ - 0.016, zb - 0.128), (sx + 0.004, sy_ + 0.016, zb - 0.128),
            0.011, seg=20, mat="brass", asm=sd_, edge=0.002)

    # filler: a bent rubber hose on the stub, then the steel neck runs back between the belt reel and the roll bar, turns
    # outboard and ends with its cap inside the cup of the body side. It falls all the way to the tank.
    fl = Asm("fuel_tank_filler", "Fuel filler neck and hose", "chassis", parent=ft, out=(0.3, 1, 0.4),
             info={"Location": "Right-hand body side, behind the door"})
    M = FILLER_MOUTH
    A = Vector((M.x, H.y, M.z - 0.004))                       # where the neck turns outboard
    u = (A - H).normalized()
    lib.tube("filler_neck", [H + u * 0.052, A, M], 0.0245, seg=28, fillet=0.055, fillet_n=10, mat="zinc", asm=fl)
    hose = lib.tube("filler_hose", [T + u0 * 0.012, H, H + u * 0.080], 0.0280, seg=28, fillet=0.040, fillet_n=10, mat="rubber_hose")
    lib.boolean_cut(hose, [lib.tube("cut", [T - u0 * 0.010, H, H + u * 0.100], 0.0246, seg=28, fillet=0.040, fillet_n=10)])
    fl.add(hose)
    for i, (p, d) in enumerate(((T + u0 * 0.019, u0), (H + u * 0.064, u))):
        q = p + d * 0.0045 + (Vector((0, -1, 0)) - d * d.dot(Vector((0, -1, 0)))).normalized() * 0.0330
        lib.join(f"filler_hose_clamp_{i + 1}", [
            lib.ring("r", p, p + d * 0.009, 0.0295, 0.0276, seg=28, mat="steel"),
            lib.cyl("s", q - d.cross(Vector((0, 1, 0))).normalized() * 0.010, q + d.cross(Vector((0, 1, 0))).normalized() * 0.010,
                    0.0042, seg=12, mat="steel")], asm=fl)
    # flange that screws to the back of the cup, and the breather hose that runs beside the neck
    lib.lathe("filler_neck_flange", [(0.0243, 0.0), (0.040, 0.0), (0.040, 0.0016), (0.0243, 0.0016)],
              origin=(M.x, S.Y_BODY - 0.0640, M.z), axis=(0, 1, 0), seg=32, closed=True, mat="zinc", asm=fl)
    # breather hose to a nipple on top of the neck, and the three vent hoses to the vapour separator above it
    xn = 1.826
    nz = H.z + u.z / u.x * (xn - H.x) + 0.0235
    lib.cyl("filler_breather_nipple", (xn, H.y, nz - 0.002), (xn, H.y, nz + 0.016), 0.0052, seg=14, mat="zinc", asm=fl)
    lib.tube("filler_breather_hose", [(be[0] - 0.014, be[1] - 0.0012, be[2] - 0.0015), be, (1.690, 0.580, 0.925), (1.745, 0.650, 1.000), (xn - 0.020, H.y, 1.0065),
                                      (xn, H.y, 1.0045), (xn, H.y, nz + 0.003)], 0.0082, seg=14, fillet=0.016, mat="rubber_hose", asm=fl)
    sp = Asm("fuel_vapor_separator", "Fuel vapour separator", "chassis", parent=ft, out=(0.3, 0.6, 1),
             info={"Location": "Right-hand body side, behind the filler neck", "Connects": "Three vents of the tank"})
    sx0, sx1, yc, z0, z1 = 1.933, 1.999, 0.786, 0.954, 1.048      # over the front of the wheel box, ahead of the leg of the roll bar
    body = lib.prism("s", lib.fillet2d([(sx0, z0), (sx1, z0), (sx1, z1 - 0.014), (sx1 - 0.026, z1 - 0.014), (sx1 - 0.034, z1), (sx0, z1)], 0.006, 4), "XZ",
                     yc - 0.016, yc + 0.016, mat="ch_tank", bevel=0.005, bevel_seg=3)
    obs = [body]
    for k in range(3):
        x = sx0 + 0.011 + 0.0215 * k
        obs.append(lib.box("b", x - 0.0045, x + 0.0045, yc - 0.0195, yc - 0.014, z0 + 0.012, z1 - 0.024, mat="ch_tank", bevel=0.0022))
        obs.append(lib.cyl("n", (x, yc, z0 + 0.002), (x, yc, z0 - 0.013), 0.0034, seg=12, mat="ch_tank"))
    obs.append(lib.cyl("n", (sx0 + 0.016, yc, z1 - 0.002), (sx0 + 0.016, yc, z1 + 0.014), 0.0034, seg=12, mat="ch_tank"))
    for x in (sx0 - 0.0005, sx1 - 0.0115):
        obs.append(lib.box("e", x, x + 0.012, yc + 0.015, S.Y_BODY - 0.0045, z1 - 0.034, z1 - 0.031, mat="ch_tank", bevel=0.0006))
    lib.join("vapor_separator", obs, asm=sp)
    hs = []
    for k in range(3):
        e, x = Vector(ends[k]), sx0 + 0.011 + 0.0215 * (2 - k)      # the outermost hose turns off first
        y = 0.655 + 0.013 * k
        hs.append(lib.tube("h", [e + Vector((-0.012, 0, -0.003)), e, (1.682, y - 0.030, 0.960), (1.735, y, 1.030), (x, y, 1.030), (x, 0.760, 1.030),
                                 (x, 0.760, 0.932), (x, yc, 0.932), (x, yc, z0 - 0.002)], 0.0054, seg=12, fillet=0.014, mat="rubber_hose"))
    # from the top of the separator down behind it, into the grommet where the pipe to the engine bay starts
    hs.append(lib.tube("h", [(sx0 + 0.016, yc, z1 + 0.003), (sx0 + 0.016, yc, z1 + 0.023), (2.046, 0.803, z1 + 0.020), (2.046, 0.803, 0.912)],
                       0.0054, seg=12, fillet=0.012, mat="rubber_hose"))
    hs.append(lib.lathe("g", [(0.0054, 0.0), (0.0120, 0.0), (0.0120, 0.003), (0.0080, 0.006), (0.0054, 0.006)], origin=(2.046, 0.803, 0.9038), axis=(0, 0, 1), seg=20,
                        closed=True, mat="rubber"))
    lib.join("vapor_separator_hoses", hs, asm=sp)
    lib.lathe("filler_cap", [(0.0, 0.0155), (0.020, 0.0155), (0.027, 0.0135), (0.0305, 0.0095), (0.0305, 0.0030),
                             (0.0285, 0.0005), (0.0, 0.0005)], origin=M, axis=(0, 1, 0), seg=32, mat="zinc",
              asm=fl, smooth=25)
    lib.box("filler_cap_grip", M.x - 0.024, M.x + 0.024, M.y + 0.0150, M.y + 0.0205, M.z - 0.0045, M.z + 0.0045, mat="zinc",
            asm=fl, bevel=0.002)
    return ft


def build():
    _frame()
    _bumper_front()
    _bumper_rear()
    _fuel_tank()
