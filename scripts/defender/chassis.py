"""Ladder chassis of the Defender 90 (IPC p.436, 440-443; trade photos chassis_p215-p217),
front bumper (p.442) and fuel tank with its hoses (p.277, 279).

Shapes follow photographs of real cars first, the catalogue second. Neither gives millimetres,
so every size without a source is scaled by eye from those pictures.
"""
import math
from mathutils import Vector, Matrix

from . import lib, spec as S
from .lib import Asm

BLK = "paint_chassis"
YI = S.Y_RAIL - S.RAIL_W / 2      # inner face of a rail
YO = S.Y_RAIL + S.RAIL_W / 2      # outer face of a rail
Z_SEAT_R = S.Z_SPRING_TOP_R       # underside of the rear spring seat pan


def rail_profile():
    """Side view (x, z) of a main rail, clockwise from the front top corner."""
    return lib.fillet2d([
        (S.X_CHASSIS_FRONT, S.Z_RAIL_TOP, 0), (1.835, S.Z_RAIL_TOP, 0.06),
        (1.905, S.Z_RAIL_TOP_REAR, 0.06), (2.935, S.Z_RAIL_TOP_REAR, 0),
        (2.935, 0.580, 0), (2.66, 0.580, 0.15), (2.56, 0.603, 0.15), (2.16, 0.603, 0.25),
        (1.93, 0.560, 0.25), (1.66, 0.475, 0.20),
        (0.55, 0.475, 0.30), (0.25, 0.535, 0.20), (-0.30, 0.535, 0.10), (-0.37, 0.517, 0.10),
        (S.X_CHASSIS_FRONT, 0.517, 0),
    ], n=8)


def _tag(sy):
    return "L" if sy < 0 else "R"


def _span(a, b):
    return (min(a, b), max(a, b))


def _bolt(name, p0, p1, r, asm=None, nut=True, mat="zinc", washer=True):
    """Bolt from the head seat p0 to the nut seat p1."""
    p0, p1 = Vector(p0), Vector(p1)
    d = (p1 - p0).normalized()
    t = r * 0.35 if washer else 0.0
    obs = [lib.cyl("s", p0 - d * t, p1 + d * (r * 2.8 if nut else 0.0), r, seg=12, mat=mat),
           lib.cyl("h", p0 - d * (t + r * 1.3), p0 - d * t, r * 1.8, seg=6, mat=mat, smooth=None)]
    if washer:
        obs.append(lib.cyl("w", p0 - d * t, p0, r * 2.2, seg=20, mat=mat))
    if nut:
        obs.append(lib.cyl("n", p1, p1 + d * r * 1.6, r * 1.8, seg=6, mat=mat, smooth=None))
    return lib.join(name, obs, asm=asm)


# ==============================================================================
def _rail(ch, sy):
    sn = _tag(sy)
    rail = lib.prism(f"rail_{sn}", rail_profile(), "XZ", sy * YI, sy * YO, mat=BLK, asm=ch, bevel=0.006)
    y = sy * S.Y_RAIL
    # round holes seen in the side and the underside of the front half of the rails (1998 car, from below)
    cut = [lib.cyl("c", (x, y, z0), (x, y, z0 + 0.05), r, seg=24)
           for x, z0, r in ((-0.43, 0.49, 0.013), (-0.20, 0.51, 0.010), (0.68, 0.45, 0.012), (1.02, 0.45, 0.012))]
    cut += [lib.cyl("c", (x, sy * (YO - 0.03), z), (x, sy * (YO + 0.03), z), r, seg=24)
            for x, z, r in ((0.40, 0.60, 0.011), (0.76, 0.545, 0.011), (1.24, 0.545, 0.011), (2.12, 0.655, 0.011),
                            (2.80, 0.645, 0.013))]
    lib.boolean_cut(rail, cut)
    # front end: the rail runs on into the bumper as a box with a big round hole in its end; the bumper
    # bolts drop through it. A second, shallower box is stacked underneath (trade photo STC8652)
    x0, x1 = -0.640, S.X_CHASSIS_FRONT + 0.004
    horn = lib.box(f"dumb_iron_{sn}", x0, x1, y - 0.046, y + 0.046, 0.5315, 0.6485, mat=BLK, asm=ch, bevel=0.004)
    cut = [lib.cyl("c", (x0 - 0.02, y, 0.590), (x0 + 0.055, y, 0.590), 0.036, seg=36)]
    cut += [lib.cyl("c", (-0.608, y + dy, 0.50), (-0.608, y + dy, 0.68), 0.0068, seg=14) for dy in (-0.032, 0.032)]
    lib.boolean_cut(horn, cut)
    lib.prism(f"dumb_iron_plate_{sn}", lib.fillet2d([(y - 0.062, 0.512), (y + 0.062, 0.512), (y + 0.062, 0.660),
                                                     (y - 0.062, 0.660)], 0.008), "YZ", -0.566, -0.560,
              mat=BLK, asm=ch)
    # towing ring bolted through the outside of the rail (p.443; photo of the 1998 car from below)
    lp = [(-0.500 + 0.020 * math.cos(a), 0.560 + 0.020 * math.sin(a)) for a in
          [math.radians(20 + 14 * k) for k in range(11)]]
    lp += [(-0.500 + 0.033 * math.cos(a), 0.492 + 0.033 * math.sin(a)) for a in
           [math.radians(190 + 16 * k) for k in range(11)]]
    lib.prism(f"lashing_eye_{sn}", lp, "XZ", sy * (YO + 0.001), sy * (YO + 0.015),
              holes=[lib.circle2d(-0.500, 0.490, 0.019, 24)], mat=BLK, asm=ch, bevel=0.004)
    _bolt(f"lashing_eye_bolt_{sn}", (-0.500, sy * (YO + 0.015), 0.560), (-0.500, sy * YI, 0.560), 0.007, asm=ch)


def _spring_seat(ch, sy, x, yc, z, tag, r_hole, h_ear):
    """Pan with a large round hole and side walls folded up into tall ears, welded to the rail
    (trade photos STC8608 front, STC8610 rear). z = underside of the pan."""
    sn = _tag(sy)
    t, w = 0.008, 0.092
    out = []
    for k in range(17):                                  # rounded outer edge
        a = math.radians(-90 + 180 * k / 16)
        out.append((x + w * math.sin(a), sy * (yc + 0.012 + (w - 0.012) * math.cos(a) * 0.92)))
    pan = [(x - w, sy * (YO - 0.004))] + out + [(x + w, sy * (YO - 0.004))]
    lib.prism(f"spring_seat_{tag}_{sn}", pan, "XY", z, z + t, holes=[lib.circle2d(x, sy * yc, r_hole, 40)],
              mat=BLK, asm=ch, bevel=0.002)
    zb = 0.565 if tag == "F" else 0.612
    for nm, d in (("a", -1), ("b", 1)):
        wall = [(sy * (YO - 0.002), zb), (sy * (YO - 0.002), z + h_ear), (sy * (YO + 0.022), z + h_ear),
                (sy * (yc + 0.020), z + t + (0.010 if tag == "F" else 0.0)), (sy * (yc + 0.030), z + t - 0.001), (sy * (yc + 0.022), z - 0.010)]
        lib.prism(f"spring_seat_{tag}_web_{sn}{nm}", lib.fillet2d(wall, 0.008), "YZ",
                  *_span(x + d * w, x + d * (w + 0.005)), mat=BLK, asm=ch, bevel=0.0015)


def _bump_stop(ch, sy, x, z, tag, h):
    """Rubber block on a steel base plate with a bolted ear at each end (trade photos ANR4188 / ANR4189)."""
    sn = _tag(sy)
    y = sy * S.Y_RAIL
    lib.prism(f"bumpstop_plate_{tag}_{sn}", lib.rect2d(x - 0.064, x + 0.064, y - 0.026, y + 0.026, 0.012, 5), "XY",
              z - 0.005, z, mat=BLK, asm=ch, bevel=0.001)

    def rc(zz, a, b):
        return [(p[0], p[1], zz) for p in lib.rect2d(x - a, x + a, y - b, y + b, 0.008, 4)]
    lib.loft(f"bumpstop_{tag}_{sn}", [rc(z - 0.005, 0.042, 0.024), rc(z - 0.013, 0.042, 0.024),
                                      rc(z - h + 0.005, 0.030, 0.021), rc(z - h, 0.026, 0.017)],
             mat="rubber", asm=ch, bevel=0.002)
    lib.join(f"bumpstop_bolts_{tag}_{sn}", [
        lib.cyl("b", (x + dx, y, z - 0.005), (x + dx, y, z - 0.0125), 0.0075, seg=6, mat="zinc", smooth=None)
        for dx in (-0.053, 0.053)], asm=ch)


def _link_brackets(ch, sy):
    sn = _tag(sy)
    # radius arm: folded box with a wall across the arm and a round hole for the stem (STC8604)
    rx, ry, rz = S.P_RADIUS_ARM
    hole = lib.circle2d(sy * ry, rz, 0.015, 24)
    wall = lib.fillet2d([(sy * (YI + 0.003), 0.482), (sy * (YO - 0.003), 0.482), (sy * (YO - 0.003), rz - 0.010),
                         (sy * (YO - 0.012), rz - 0.036), (sy * (YI + 0.012), rz - 0.036), (sy * (YI + 0.003), rz - 0.010)],
                        0.006)
    obs = [lib.prism("w", wall, "YZ", rx - 0.003, rx + 0.003, holes=[hole], mat=BLK, bevel=0.0015)]
    for y in (YI + 0.003, YO - 0.007):
        obs.append(lib.prism("g", [(rx - 0.002, 0.484), (rx - 0.002, rz - 0.012), (rx + 0.012, rz - 0.014),
                                   (rx + 0.095, 0.466), (rx + 0.105, 0.484)], "XZ", *_span(sy * y, sy * (y + 0.004)),
                             mat=BLK, bevel=0.0015))
    lib.join(f"radius_arm_bracket_{sn}", obs, asm=ch)
    # rear lower link: plate square to the link with one large round hole and a foot on the rail (STC8606)
    c0, d = trailing_mount()
    ux = Vector((0, 1, 0))
    uy = d.cross(ux) * -1.0                                # "up" in the plane of the plate
    if uy.z < 0:
        uy = -uy
    out = []
    for k in range(19):                                    # around the mounting
        a = math.radians(100 - 250 * k / 18)
        out.append((0.054 * math.cos(a), 0.054 * math.sin(a)))
    out += [(YI + 0.002 - c0.y, 0.030), (YI + 0.002 - c0.y, 0.052), (YO - c0.y - 0.002, 0.052),
            (YO - c0.y + 0.002, 0.110), (YO - c0.y + 0.016, 0.110)]
    holes = [lib.circle2d(0, 0, 0.031, 32)]
    pl = lib.prism("p", out, "XY", 0.0, 0.005, holes=holes, mat=BLK, bevel=0.0015)
    M = Matrix((ux, uy, d)).transposed().to_4x4()
    M.translation = c0
    pl.data.transform(M)
    if M.to_3x3().determinant() < 0:
        pl.data.flip_normals()
    foot = lib.prism("f", [(c0.x - 0.005, 0.480), (c0.x + 0.075, 0.500), (c0.x + 0.060, 0.536), (c0.x - 0.012, 0.536)],
                     "XZ", YO - 0.001, YO + 0.004, mat=BLK, bevel=0.0015)
    o = lib.join(f"trailing_arm_bracket_{sn}", [pl, foot], asm=ch)
    if sy < 0:
        o.data.transform(Matrix.Diagonal((1, -1, 1, 1)))
        o.data.flip_normals()


def trailing_mount():
    """(front face of the bracket plate at the link axis, unit vector along the link toward the axle), +Y side."""
    c0 = Vector(S.P_TRAILING_ARM)
    c1 = Vector((S.X_REAR_AXLE - 0.020, S.Y_TRAILING_AXLE, 0.326))
    return c0, (c1 - c0).normalized()


def _outriggers(ch, sy):
    sn = _tag(sy)
    ytip = 0.782                                 # just inside the A-post foot

    def zy(pts):
        return [(sy * a, b) for a, b in pts]
    # bulkhead outrigger (STC8354): long box, deep at the rail, fork-shaped foot under its inner half
    x0, x1 = 0.555, 0.640
    side = zy([(YO - 0.002, 0.520), (YO - 0.002, 0.650), (ytip, 0.650), (ytip, 0.612), (0.560, 0.560)])
    for x in (x0, x1 - 0.004):
        lib.prism(f"outrigger_bulkhead_{sn}_{x:.3f}", side, "YZ", x, x + 0.004, mat=BLK, asm=ch, bevel=0.0012)
    holes = [lib.circle2d((x0 + x1) / 2, sy * y, r, 20) for y, r in ((0.480, 0.013), (0.600, 0.010), (0.700, 0.010))]
    lib.prism(f"outrigger_bulkhead_top_{sn}", lib.rect2d(x0 - 0.003, x1 + 0.003, *_span(sy * (YO - 0.002), sy * ytip), 0.002, 2),
              "XY", 0.648, 0.653, holes=holes, mat=BLK, asm=ch, bevel=0.0012)
    lib.prism(f"outrigger_bulkhead_under_{sn}", zy([(YO - 0.002, 0.524), (0.560, 0.563), (ytip, 0.614), (ytip, 0.618),
                                                    (0.560, 0.567), (YO - 0.002, 0.528)]), "YZ", x0 + 0.003, x1 - 0.003,
              mat=BLK, asm=ch, bevel=0.0)
    for x in (x0 + 0.008, x1 - 0.013):
        foot = zy([(YO - 0.002, 0.482), (YO + 0.010, 0.482), (YO + 0.022, 0.505), (YO + 0.034, 0.482), (YO + 0.048, 0.484),
                   (YO + 0.070, 0.545), (YO - 0.002, 0.535)])
        lib.prism(f"outrigger_bulkhead_foot_{sn}_{x:.3f}", foot, "YZ", x, x + 0.005, mat=BLK, asm=ch, bevel=0.0012)
    lib.box(f"outrigger_bulkhead_pad_{sn}", x0 - 0.010, x1 + 0.010, *_span(sy * ytip, sy * 0.7855), 0.585, 0.665, mat=BLK, asm=ch)
    # rear outrigger of the 90 (STC8648): stepped round tube, collar, folded bracket with slotted face at the end
    xt, zt = 1.532, 0.577
    ytip = 0.772                                 # clear of the closed door
    lib.lathe(f"outrigger_tub_{sn}", [(0.029, 0.0), (0.029, 0.060), (0.0265, 0.066), (0.0265, 0.120), (0.0225, 0.128),
                                      (0.0225, 0.330)], origin=(xt, sy * (YO - 0.004), zt), axis=(0, sy, 0), seg=32,
              mat=BLK, asm=ch, bevel=0.0015)
    lib.ring(f"outrigger_tub_collar_{sn}", (xt, sy * 0.540, zt), (xt, sy * 0.560, zt), 0.0275, 0.022, seg=32, mat=BLK, asm=ch)
    slots = [lib.rect2d(xt - 0.022 + dx, xt - 0.012 + dx, 0.612, 0.646, 0.005, 5) for dx in (0.0, 0.034)]
    slots = [[(p[0], p[1]) for p in s] for s in slots]
    lib.prism(f"outrigger_tub_pad_{sn}", lib.rect2d(1.488, 1.576, 0.552, 0.658, 0.008, 4), "XZ",
              *_span(sy * ytip, sy * 0.775), holes=slots, mat=BLK, asm=ch, bevel=0.0012)
    for x in (1.488, 1.572):
        lib.prism(f"outrigger_tub_side_{sn}_{x:.3f}", zy([(0.710, 0.556), (ytip, 0.552), (ytip, 0.658), (0.758, 0.658),
                                                          (0.710, 0.606)]), "YZ", x, x + 0.004, mat=BLK, asm=ch, bevel=0.0012)
    lib.prism(f"outrigger_tub_floor_{sn}", lib.rect2d(1.488, 1.576, *_span(sy * 0.710, sy * ytip), 0.002, 2), "XY",
              0.5505, 0.5545, mat=BLK, asm=ch, bevel=0.0)


def _cross_members(ch):
    # front: deep box with a hem along its lower edge
    lib.box("xmember_front", -0.500, -0.430, -YI, YI, 0.518, 0.625, mat=BLK, asm=ch, bevel=0.008, bevel_seg=3)
    lib.box("xmember_front_hem", -0.512, -0.498, -YI, YI, 0.517, 0.5215, mat=BLK, asm=ch, bevel=0.001)
    lib.cyl("xmember_tube_mid", (1.600, -YI, 0.600), (1.600, YI, 0.600), 0.032, mat=BLK, asm=ch)
    # A-frame member at the step of the rails; the pivots sit behind it, so the arms run back freely
    ax, ay, az = S.P_AFRAME_CHASSIS
    lib.box("xmember_aframe", ax - 0.100, ax - 0.038, -YI, YI, 0.603, 0.658, mat=BLK, asm=ch, bevel=0.008, bevel_seg=3)
    for sy in (-1, 1):
        for dy in (-0.030, 0.030):
            lug = [(ax - 0.040, az - 0.034), (ax - 0.040, az + 0.018), (ax + 0.002, az + 0.026), (ax + 0.024, az + 0.012),
                   (ax + 0.024, az - 0.014), (ax + 0.002, az - 0.028)]
            y = sy * ay + dy
            lib.prism(f"aframe_lug_{sy}_{dy}", lib.fillet2d(lug, 0.010), "XZ", y - 0.003, y + 0.003, mat=BLK, asm=ch)


def _rear_beam(ch):
    """Hollow rear cross-member: deep in the middle, tapering to the body corners. Hole pattern and the
    five two-bolt body brackets from the photo of the real beam (rear_beam_brackets_mudflaps)."""
    x0, x1 = 2.935, S.X_CHASSIS_REAR
    rc = lib.fillet2d([(-0.80, 0.630, 0.01), (-0.80, 0.705, 0.01), (0.80, 0.705, 0.01),
                       (0.80, 0.630, 0.01), (0.47, 0.505, 0.06), (-0.47, 0.505, 0.06)], n=5)
    ri = lib.fillet2d([(-0.794, 0.634, 0.008), (-0.794, 0.700, 0.008), (0.794, 0.700, 0.008),
                       (0.794, 0.634, 0.008), (0.467, 0.510, 0.055), (-0.467, 0.510, 0.055)], n=5)
    pat = []
    for z, y in ((0.668, 0.062), (0.640, 0.048), (0.598, 0.039), (0.570, 0.036)):
        pat += [(-y, z, 0.0085), (y, z, 0.0085)]
    for sy in (-1, 1):
        pat += [(sy * y, z, r) for y, z, r in ((0.250, 0.672, 0.006), (0.300, 0.672, 0.006), (0.455, 0.672, 0.006),
                                               (0.520, 0.672, 0.006), (0.545, 0.612, 0.021), (0.620, 0.632, 0.007),
                                               (0.690, 0.650, 0.007))]
    face = lib.prism("f", rc, "YZ", x1 - 0.005, x1, holes=[lib.circle2d(y, z, r, 24) for y, z, r in pat], mat=BLK,
                     bevel=0.0015)
    shell = lib.prism("s", rc, "YZ", x0 + 0.004, x1 - 0.005, holes=[ri], mat=BLK, bevel=0.0)
    back = lib.prism("b", rc, "YZ", x0, x0 + 0.004, holes=[lib.circle2d(y, 0.612, 0.040, 32) for y in (-0.21, 0.21)],
                     mat=BLK, bevel=0.0)
    lib.join("xmember_rear", [face, shell, back], asm=ch)
    for k, y in enumerate((-0.680, -0.360, 0.0, 0.360, 0.680)):
        zt = 0.735 if abs(y) < 0.5 else 0.758
        pl = lib.fillet2d([(y - 0.047, 0.676, 0.003), (y + 0.047, 0.676, 0.003), (y + 0.047, zt, 0.006), (y - 0.047, zt, 0.006)],
                          0.004)
        lib.prism(f"rear_body_bracket_{k}", pl, "YZ", x1 + 0.0125, x1 + 0.0165, mat=BLK, asm=ch, bevel=0.001)
        lib.prism(f"rear_body_bracket_foot_{k}", pl[:0] + lib.rect2d(y - 0.047, y + 0.047, 0.676, 0.6965, 0.003, 3), "YZ",
                  x1 - 0.001, x1 + 0.013, mat=BLK, asm=ch, bevel=0.001)
        zb = 0.7185 if abs(y) < 0.5 else 0.738
        lib.join(f"rear_body_bolts_{k}", [o for dy in (-0.028, 0.028) for o in (
            lib.cyl("w", (x1 + 0.0165, y + dy, zb), (x1 + 0.0185, y + dy, zb), 0.0125, seg=20, mat="zinc"),
            lib.cyl("h", (x1 + 0.0185, y + dy, zb), (x1 + 0.0245, y + dy, zb), 0.0085, seg=6, mat="zinc", smooth=None))],
            asm=ch)


def _steering_brackets(ch):
    # steering box plate on the left rail
    bx, by, bz = S.P_STEERING_BOX
    lib.box("steering_box_plate", bx - 0.09, bx + 0.09, -YO - 0.008, -YO, bz - 0.07, bz + 0.07, mat=BLK, asm=ch)
    # steering damper bracket under the right rail (photo of the 1998 car from below)
    x, y, z = S.P_STEER_DAMPER
    obs = [lib.prism("p", lib.fillet2d([(x - 0.040, 0.534), (x + 0.040, 0.534), (x + 0.024, z - 0.014, 0.012),
                                        (x - 0.024, z - 0.014, 0.012)], 0.003), "XZ", y, y + 0.006,
                     holes=[lib.circle2d(x, z, 0.010, 20)], mat=BLK, bevel=0.0015),
           lib.box("f", x - 0.045, x + 0.045, y, YO - 0.006, 0.5295, 0.5355, mat=BLK, bevel=0.0015),
           lib.prism("g", [(y + 0.004, 0.531), (y + 0.004, z), (YO - 0.012, 0.531)], "YZ", x + 0.032, x + 0.036, mat=BLK,
                     bevel=0.001)]
    lib.join("steering_damper_bracket", obs, asm=ch)


def _gearbox_member(ch):
    """Detachable gearbox cross-member (KVB500060): bar with upright end plates."""
    gx = Asm("chassis_xmember_gearbox", "Gearbox crossmember (removable)", "chassis",
             parent=ch, out=(0, 0, -1), info={"Fixing": "4 M10 bolts"})
    lib.box("xmember_gearbox", 0.930, 1.010, -YI + 0.004, YI - 0.004, 0.435, 0.490, mat=BLK,
            asm=gx, bevel=0.006)
    lib.box("xmember_gearbox_lip", 0.912, 0.934, -YI + 0.004, YI - 0.004, 0.4355, 0.4395, mat=BLK, asm=gx, bevel=0.001)
    for sy in (-1, 1):
        y = sy * (YI - 0.002)
        lib.prism(f"xmember_gearbox_end_{sy}", lib.fillet2d([(0.905, 0.435, 0.004), (1.035, 0.435, 0.004), (1.035, 0.505, 0.02),
                                                             (1.012, 0.562, 0.016), (0.928, 0.562, 0.016), (0.905, 0.505, 0.02)],
                                                            0.01),
                  "XZ", *_span(y - 0.003, y + 0.003), mat=BLK, asm=gx, bevel=0.0015)
        lib.bolt_circle(f"xmember_gearbox_bolts_{sy}", (0.970, sy * (YI - 0.005), 0.530),
                        (0, -sy, 0), 0.028, 2, 0.008, 0.008, mat="zinc", asm=gx)
        mx, my, mz = S.P_GEARBOX_MOUNT
        lib.box(f"xmember_gearbox_pad_{sy}", mx - 0.035, mx + 0.035, sy * my - 0.035,
                sy * my + 0.035, mz - 0.002, mz + 0.003, mat=BLK, asm=gx)


def _turret(ch, sy):
    """Bolt-on front damper turret (NRC6372): closed tapered sheet tube with a round flange, on the
    securing ring 572087 whose four studs come up through the spring seat."""
    sn, nm = ("L", "left") if sy < 0 else ("R", "right")
    c = (0, sy * S.Y_SPRING_F)
    z0 = S.Z_SPRING_TOP + 0.008
    zt = S.Z_SHOCK_TOP_F
    t = Asm(f"shock_turret_{sn}", f"Front damper turret, {nm}", "chassis",
            parent=ch, out=(0, 0, 1), info={"Construction": "Tapered sheet-steel tube", "Fixing": "4 nuts to spring seat"})
    outer = [(0.084, z0), (0.084, z0 + 0.004), (0.061, z0 + 0.004), (0.0575, z0 + 0.009), (0.0565, z0 + 0.020), (0.0435, zt - 0.020),
             (0.0405, zt - 0.009), (0.034, zt - 0.006), (0.010, zt - 0.006)]
    inner = [(0.010, zt - 0.014), (0.0375, zt - 0.014), (0.0405, zt - 0.021), (0.0535, z0 + 0.020), (0.0545, z0)]
    lib.lathe(f"turret_shell_{sn}", outer + inner, origin=(*c, 0), axis=(0, 0, 1), seg=56, closed=True, mat=BLK, asm=t,
              bevel=0.0012)
    lib.bolt_circle(f"turret_nuts_{sn}", (*c, z0 + 0.004), (0, 0, 1), 0.0715, 4, 0.0085, 0.007, mat="zinc", asm=t,
                    phase=math.pi / 4)
    r = Asm(f"shock_turret_ring_{sn}", f"Turret securing ring, {nm}", "chassis", parent=t, out=(0, 0, -1),
            info={"Fixing": "4 studs through the spring seat"})
    lib.ring(f"turret_ring_{sn}", (*c, S.Z_SPRING_TOP - 0.004), (*c, S.Z_SPRING_TOP - 0.0002), 0.082, 0.046, seg=48, mat="zinc", asm=r)
    lib.bolt_circle(f"turret_ring_studs_{sn}", (*c, S.Z_SPRING_TOP - 0.002), (0, 0, 1), 0.0715, 4, 0.0048, 0.026,
                    hexagon=False, mat="zinc", asm=r, phase=math.pi / 4, smooth=40)


def _bumper():
    """Front bumper (IPC p.442): channel open to the rear, four long bolts dropped in from the top."""
    b = Asm("bumper_front", "Front bumper", "chassis", out=(-1, 0, 0), info={
        "Material": "Steel channel section",
        "Fixing": "4 bolts to chassis side members",
    })
    x0, x1, t = S.X_BUMPER_FRONT, S.X_CHASSIS_FRONT - 0.008, 0.004
    z0, z1 = 0.525, 0.655
    out = lib.fillet2d([(x1, z1, 0), (x0, z1, 0.010), (x0, z0, 0.010), (x1, z0, 0),
                        (x1, z0 + t, 0), (x0 + t, z0 + t, 0.006), (x0 + t, z1 - t, 0.006), (x1, z1 - t, 0)], n=4)
    lib.prism("bumper_beam", out, "XZ", -0.790, 0.790, mat=BLK, asm=b, bevel=0.0012)
    for sy in (-1, 1):
        lib.box(f"bumper_endcap_{sy}", x0 - 0.002, x1 + 0.002, sy * 0.790, sy * 0.812,
                z0 - 0.004, z1 + 0.004, mat="plastic_black", asm=b, bevel=0.008, bevel_seg=3)
        lib.join(f"bumper_bolts_{sy}", [
            _bolt("b", (-0.608, sy * S.Y_RAIL + dy, z1), (-0.608, sy * S.Y_RAIL + dy, z0), 0.006, mat="steel_dark")
            for dy in (-0.032, 0.032)], asm=b)
        lib.join(f"bumper_plugs_{sy}", [
            lib.lathe("p", [(0.0, 0.0), (0.0125, 0.0), (0.0115, 0.0025), (0.0, 0.0035)], origin=(-0.608, sy * y, z1 - 0.0002),
                      axis=(0, 0, 1), seg=24, mat="rubber") for y in (0.560, 0.720)], asm=b)


# ==============================================================================
# fuel tank
# ==============================================================================
def _clamp(name, c, axis, r, asm, w=0.010, lug=-1):
    """Worm-drive hose clip."""
    c, a = Vector(c), Vector(axis).normalized()
    side = a.cross(Vector((0, 0, 1)))
    if side.length < 0.1:
        side = Vector((1, 0, 0))
    side.normalize()
    up = side.cross(a).normalized()
    q = c + up * (lug * (r + 0.004))
    obs = [lib.ring("r", c - a * w / 2, c + a * w / 2, r + 0.0014, r - 0.0006, seg=32, mat="zinc"),
           lib.cyl("s", q - side * 0.009, q + side * 0.009, 0.0038, seg=12, mat="zinc"),
           lib.cyl("h", q + side * 0.009, q + side * 0.0125, 0.0048, seg=6, mat="zinc", smooth=None)]
    return lib.join(name, obs, asm=asm)


def _tank():
    """Side tank under the right-hand seat. Photo of a 1998 car from below: a wrapped lower shell with
    large rounded edges, inset end pressings with a U-shaped seam, a flat bottom with a round drain
    pressing and a flange high up. Fittings from IPC p.277 and 279, trade photo ESR2242."""
    ft = Asm("fuel_tank", "Fuel tank", "chassis", out=(0, 1, -0.4), info={
        "Capacity": "54.5 litres",
        "Location": "Under right-hand seat, outboard of chassis side member",
    })
    X0, X1, Y0, Y1 = 0.842, 1.458, 0.430, 0.790
    ZB, ZF = 0.425, 0.600                                 # bottom, seam flange

    def usec(x, e):
        """U-shaped section, inset by e."""
        R = max(0.082 - e * 0.6, 0.02)
        y0, y1, zb = Y0 + e, Y1 - e, ZB + e
        p = [(y0, ZF), (y1, ZF)]
        p += [(y1 - R + R * math.cos(a), zb + R - R * math.sin(a)) for a in [math.pi / 2 * k / 9 for k in range(10)]]
        p += [(y0 + R - R * math.sin(a), zb + R - R * math.cos(a)) for a in [math.pi / 2 * k / 9 for k in range(10)]]
        return x, p
    secs = [usec(X0, 0.045), usec(X0 + 0.004, 0.024), usec(X0 + 0.012, 0.011), usec(X0 + 0.022, 0.006),
            usec(X0 + 0.0225, -0.0025), usec(X0 + 0.0285, -0.0025), usec(X0 + 0.029, 0.0)]
    m = (X0 + X1) / 2
    secs += [(2 * m - x, p) for x, p in reversed(secs)]
    lower = lib.loft_yz("tank_shell", secs, mat=BLK, asm=ft, bevel=0.0)
    del lower

    def rr(z, x0, x1, e, r=0.045, dy=0.0):
        return [(p[0], p[1], z) for p in lib.rect2d(x0 + e, x1 - e, Y0 + 0.004 + e, Y1 - 0.004 - dy - e, r, 6)]
    # upper pressing: low shelf at the front, raised part behind it
    lib.loft("tank_top_shelf", [rr(ZF, X0, X1, 0.004), rr(0.612, X0, X1, 0.006), rr(0.619, X0, X1, 0.010), rr(0.622, X0, X1, 0.018)],
             mat=BLK, asm=ft)
    lib.loft("tank_top_raised", [rr(0.618, 0.930, X1, 0.004, dy=0.007), rr(0.646, 0.934, X1, 0.008, dy=0.007), rr(0.655, 0.936, X1, 0.012, dy=0.007),
                                 rr(0.660, 0.940, X1, 0.021, dy=0.007)], mat=BLK, asm=ft)
    lib.prism("tank_seam", lib.rect2d(X0 - 0.010, X1 + 0.010, Y0 - 0.010, Y1 + 0.009, 0.050, 7), "XY", ZF - 0.0015, ZF + 0.0015,
              mat=BLK, asm=ft, bevel=0.0008)
    lib.join("tank_ribs", [lib.box("r", x0, x1, y - 0.007, y + 0.007, 0.657, 0.6635, mat=BLK, bevel=0.003, bevel_seg=3)
                           for y, x0, x1 in ((0.480, 0.975, 1.415), (0.735, 0.975, 1.415), (0.610, 1.200, 1.350))], asm=ft)
    # drain pressing and brass plug (NRC62)
    lib.lathe("tank_drain_boss", [(0.046, 0.0), (0.040, -0.006), (0.018, -0.006), (0.0175, -0.010), (0.0, -0.010)],
              origin=(1.150, 0.610, ZB + 0.001), axis=(0, 0, 1), seg=36, mat=BLK, asm=ft)
    lib.join("tank_drain_plug", [
        lib.cyl("w", (1.150, 0.610, ZB - 0.009), (1.150, 0.610, ZB - 0.011), 0.0155, seg=24, mat="copper"),
        lib.cyl("h", (1.150, 0.610, ZB - 0.011), (1.150, 0.610, ZB - 0.018), 0.012, seg=6, mat="brass", smooth=None)], asm=ft)
    # level sender with its locking ring (559247)
    cs = (1.115, 0.610)
    lib.lathe("tank_sender", [(0.036, 0.6595), (0.036, 0.6655), (0.030, 0.668), (0.012, 0.668), (0.012, 0.672), (0.0, 0.672)],
              origin=(*cs, 0), axis=(0, 0, 1), seg=40, mat="zinc", asm=ft)
    ring = [lib.ring("r", (*cs, 0.6605), (*cs, 0.6640), 0.043, 0.035, seg=40, mat="steel_brushed")]
    for k in range(3):
        a = 2 * math.pi * k / 3 + 0.3
        b = lib.box("t", 0.037, 0.050, -0.006, 0.006, 0.6605, 0.6660, mat="steel_brushed", bevel=0.001)
        b.data.transform(Matrix.Translation((*cs, 0)) @ Matrix.Rotation(a, 4, "Z"))
        ring.append(b)
    lib.join("tank_sender_locking_ring", ring, asm=ft)
    lib.join("tank_sender_terminals", [lib.cyl("t", (cs[0] + dx, cs[1] + 0.018, 0.667), (cs[0] + dx, cs[1] + 0.018, 0.676), 0.0028,
                                               seg=10, mat="brass") for dx in (-0.010, 0.010)], asm=ft)
    # flange of the feed pipe: the banjo of the fuel line sits on it
    pf = (0.975, 0.600)
    lib.prism("tank_feed_flange", lib.fillet2d([(pf[0], pf[1] - 0.034, 0.010), (pf[0] + 0.018, pf[1] - 0.012, 0.012),
                                                (pf[0] + 0.018, pf[1] + 0.012, 0.012), (pf[0], pf[1] + 0.034, 0.010),
                                                (pf[0] - 0.018, pf[1] + 0.012, 0.012), (pf[0] - 0.018, pf[1] - 0.012, 0.012)],
                                               0.01, 5), "XY", 0.6595, 0.6640, mat="zinc", asm=ft, bevel=0.0008)
    lib.join("tank_feed_screws", [lib.cyl("s", (pf[0], pf[1] + dy, 0.6640), (pf[0], pf[1] + dy, 0.6672), 0.0045, seg=14, mat="zinc")
                                  for dy in (-0.026, 0.026)], asm=ft)
    # front mounting (ESR2611): folded arm on the frame, stepped bolt with two rubber bushes through a tongue
    bx, by = 0.808, 0.560
    lib.box("tank_tongue", bx - 0.022, X0 + 0.010, by - 0.022, by + 0.022, ZF - 0.002, ZF + 0.002, mat=BLK, asm=ft, bevel=0.001)
    fm = Asm("fuel_tank_bracket", "Fuel tank front mounting", "chassis", parent=ft, out=(-1, 0, 0),
             info={"Fixing": "Stepped bolt in rubber bushes"})
    lib.join("tank_bracket_arm", [
        lib.prism("a", lib.fillet2d([(bx - 0.026, YO + 0.004, 0.004), (bx + 0.026, YO + 0.004, 0.004), (bx + 0.022, by + 0.024, 0.016),
                                     (bx - 0.022, by + 0.024, 0.016)], 0.01), "XY", 0.6195, 0.6235, mat=BLK, bevel=0.0012),
        lib.box("f", bx - 0.026, bx + 0.026, YO, YO + 0.004, 0.560, 0.6235, mat=BLK, bevel=0.001),
        lib.prism("g", [(YO + 0.003, 0.6215), (YO + 0.003, 0.572), (by - 0.030, 0.6215)], "YZ", bx - 0.026, bx - 0.022, mat=BLK, bevel=0.001),
        *[lib.cyl("h", (bx + dx, YO + 0.004, 0.580), (bx + dx, YO + 0.010, 0.580), 0.008, seg=6, mat="zinc", smooth=None)
          for dx in (-0.012, 0.014)]], asm=fm)
    lib.join("tank_bracket_bushes", [
        lib.lathe("b", [(0.006, z0), (0.016, z0), (0.018, z0 + 0.004), (0.018, z1 - 0.004), (0.016, z1), (0.006, z1)],
                  origin=(bx, by, 0), axis=(0, 0, 1), seg=24, mat="rubber") for z0, z1 in ((0.602, 0.6193), (0.582, 0.598))], asm=fm)
    lib.join("tank_bracket_bolt", [
        lib.cyl("s", (bx, by, 0.572), (bx, by, 0.630), 0.0055, seg=14, mat="zinc"),
        lib.cyl("h", (bx, by, 0.6255), (bx, by, 0.633), 0.0095, seg=6, mat="zinc", smooth=None),
        lib.cyl("w", (bx, by, 0.6235), (bx, by, 0.6255), 0.015, seg=20, mat="zinc"),
        lib.cyl("w2", (bx, by, 0.5795), (bx, by, 0.5818), 0.018, seg=20, mat="zinc"),
        lib.cyl("n", (bx, by, 0.572), (bx, by, 0.5795), 0.0095, seg=6, mat="zinc", smooth=None)], asm=fm)
    # rear: two bolt plates (NRC9682) from the flange up to the tubular outrigger
    for k, y in enumerate((0.500, 0.735)):
        lib.box(f"tank_rear_tab_{k}", X1, 1.512, y - 0.018, y + 0.018, ZF - 0.0015, ZF + 0.0015, mat=BLK, asm=ft, bevel=0.0008)
        lib.join(f"tank_rear_bolt_{k}", [
            lib.cyl("s", (1.492, y, ZF - 0.012), (1.492, y, ZF + 0.014), 0.005, seg=12, mat="zinc"),
            lib.cyl("h", (1.492, y, ZF - 0.009), (1.492, y, ZF - 0.0015), 0.0088, seg=6, mat="zinc", smooth=None),
            lib.cyl("n", (1.492, y, ZF + 0.0055), (1.492, y, ZF + 0.012), 0.0088, seg=6, mat="zinc", smooth=None)], asm=ft)
    return ft


# hose axis, tank neck -> filler neck in the rear wing panel. It runs under the load floor, comes up
# inside the right wheel box ahead of the arch and turns outward behind the filler funnel.
HOSE = [(1.470, 0.655, 0.634), (1.560, 0.655, 0.629), (1.752, 0.655, 0.634), (1.762, 0.648, 0.780), (1.795, 0.655, 0.880),
        (1.804, 0.715, 0.900), (1.804, 0.769, 0.905)]


def _filler(ft):
    fh = Asm("fuel_filler_hose", "Fuel filler hose", "chassis", parent=ft, out=(0, 0.4, 1),
             info={"Connects": "Tank neck to filler neck", "Beside it": "Breather hose"})
    P = [Vector(p) for p in HOSE]
    lib.ring("tank_neck", (1.440, 0.655, 0.6355), (1.492, 0.655, 0.6330), 0.0235, 0.0205, seg=28, mat=BLK, asm=ft)
    lib.tube("tank_filler_hose", P, 0.0272, seg=24, fillet=0.055, fillet_n=8, mat="rubber_hose", asm=fh)
    _clamp("tank_filler_clip_low", P[0].lerp(P[1], 0.13), P[1] - P[0], 0.0272, fh)
    _clamp("tank_filler_clip_top", P[-1].lerp(P[-2], 0.22), P[-1] - P[-2], 0.0272, fh)
    # breather: from a spigot on the raised top, beside the filler hose, into a stub on its upper bend
    lib.tube("tank_breather_spigot", [(1.395, 0.690, 0.655), (1.395, 0.690, 0.669), (1.420, 0.692, 0.670)], 0.0050, seg=12, fillet=0.006,
             mat=BLK, asm=ft)
    lib.tube("tank_breather_hose", [(1.405, 0.691, 0.670), (1.465, 0.695, 0.668), (1.535, 0.700, 0.647), (1.722, 0.700, 0.649), (1.742, 0.700, 0.690),
                                    (1.735, 0.692, 0.830), (1.750, 0.692, 0.940), (1.798, 0.702, 0.944), (1.803, 0.712, 0.931)],
             0.0078, seg=14, fillet=0.022, mat="rubber_hose", asm=fh)
    lib.cyl("tank_breather_stub", (1.804, 0.716, 0.918), (1.8025, 0.711, 0.934), 0.0062, seg=12, mat="rubber_hose", asm=fh)
    _clamp("tank_breather_clip_low", (1.4125, 0.6915, 0.670), (1, 0, 0), 0.0078, fh, 0.006, lug=1)
    _clamp("tank_breather_clip_top", (1.8020, 0.7100, 0.9335), (0.09, 0.3, -0.95), 0.0078, fh, 0.006)


# ==============================================================================
def build():
    ch = Asm("chassis", "Chassis frame", "chassis", info={
        "Type": "Ladder type, box-section side members",
        "Material": "2 mm steel",
        "Wheelbase": "2360 mm (93 in)",
    }, out=(0, 0, -1))
    ex, ey, ez = S.P_ENGINE_MOUNT
    for sy in (-1, 1):
        sn = _tag(sy)
        _rail(ch, sy)
        _spring_seat(ch, sy, S.X_FRONT_AXLE, S.Y_SPRING_F, S.Z_SPRING_TOP, "F", 0.046, 0.075)
        _spring_seat(ch, sy, S.X_REAR_AXLE, S.Y_SPRING_R, Z_SEAT_R, "R", 0.040, 0.0075)
        _bump_stop(ch, sy, S.X_FRONT_AXLE, 0.535, "F", 0.046)
        _bump_stop(ch, sy, S.X_REAR_AXLE, 0.603, "R", 0.058)
        _link_brackets(ch, sy)
        _outriggers(ch, sy)
        # engine mounting bracket on the inside of the rail
        lib.prism(f"engine_mount_bracket_{sn}",
                  [(sy * YI, 0.545), (sy * YI, ez), (sy * (ey - 0.03), ez),
                   (sy * (ey - 0.03), ez - 0.02)], "YZ", ex - 0.05, ex + 0.05, mat=BLK, asm=ch)
    _cross_members(ch)
    _rear_beam(ch)
    _steering_brackets(ch)
    _gearbox_member(ch)
    for sy in (-1, 1):
        _turret(ch, sy)
    _bumper()
    _filler(_tank())
