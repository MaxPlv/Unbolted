"""Ladder frame of the FJ40 with everything welded or riveted to it, the front bumper, the rear
bumperettes and the 62-litre fuel tank that sits in the cab under the passenger seat.

What the neighbours meet here (all mirrored in Y unless one-sided):
  spring shackle hangers  : bush tube along Y at P_SPRING_F_SHACKLE / P_SPRING_R_SHACKLE,
                            |Y| 0.300..0.370, outer r 0.022, bore r 0.0168 for the rubber half bushes (r 0.0165)
  fixed spring hangers    : two cheeks at |Y| 0.2915..0.2965 and 0.3735..0.3785 with a pin hole
                            r 0.0085 at P_SPRING_F_FIXED / P_SPRING_R_FIXED (0.077 between the cheeks)
  front damper            : pin r 0.0075 along Y at P_SHOCK_F_TOP, the eye sits at |Y| 0.432..0.468
  rear damper             : pin r 0.0075 along Y at P_SHOCK_R_TOP, the eye sits at |Y| 0.252..0.288,
                            lug outboard of it (|Y| 0.292..0.298), the pin's free end inboard (|Y| 0.238)
  engine mounts           : pad top faces at P_ENGINE_MOUNT_F / _R with a hole r 0.007 for the stud
  steering box            : seats its own mounting pad on the outer face of the left rail (Y = -0.3675),
                            X -0.39..-0.23; nothing of the frame stands there
  centre steering arm     : boss with a bore for a shaft r 0.011 on the Z axis through (-0.45, -0.10),
                            Z 0.545..0.574
  body                    : rubber cushions on the rails, top face at Z 0.6545
  fuel                    : union ends AT P_FUEL_TANK_OUT pointing straight down; the filler neck
                            (r 0.0245) comes out of the body side through FILLER_HOLE (1.62, 0.78, 0.98)
                            along FILLER_AXIS, the same axis body.py cuts its hole and grommet on, and
                            carries the cap 46 mm outside the skin; the stub leaves the tank through the
                            relief in the rear outboard top corner of interior.py's tank cover
"""
import math
import bmesh
from mathutils import Vector, Matrix

from carkit import lib, mats
from carkit.lib import Asm
from . import spec as S

mats.PALETTE.setdefault("ch_bumper", dict(color=(0.23, 0.24, 0.25), roughness=0.38, coat=0.7,
                                          coat_rough=0.10, wave=0.0003, edge=0.0015))
mats.PALETTE.setdefault("ch_tank", dict(color=(0.014, 0.014, 0.015), roughness=0.46, coat=0.25,
                                        coat_rough=0.30))

BLK = "paint_chassis"
YI = S.Y_RAIL - S.RAIL_W / 2      # inner face of a rail (0.3025)
YO = S.Y_RAIL + S.RAIL_W / 2      # outer face of a rail (0.3675)
ZT, ZB = S.Z_RAIL_TOP, S.Z_RAIL_BOTTOM
Z_FLOOR_UNDER = 0.655             # underside of the body floor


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


def _carriage_bolt(name, p, axis, length, r=0.0055, head=0.012, **kw):
    """Round-headed bolt: the low dome stands on p and looks along -axis, the shank runs along axis."""
    p, ax = Vector(p), Vector(axis).normalized()
    prof = [(0.0, -0.0040), (head * 0.55, -0.0033), (head * 0.9, -0.0016), (head, 0.0),
            (r, 0.0), (r, length), (0.0, length)]
    return lib.lathe(name, prof, origin=p, axis=ax, seg=16, **kw)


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


# --------------------------------------------------------------------------
# frame
# --------------------------------------------------------------------------
def _frame():
    ch = Asm("chassis", "Chassis frame", "chassis", info={
        "Type": "Ladder frame, boxed side rails",
        "Wheelbase": "2285 mm",
        "Construction": "Riveted cross-members and spring hangers",
    }, out=(0, 0, -1))
    rivets = []

    # side rails: straight boxed members; the front horns carry the bumper and the spring shackles
    xf, xr = S.X_CHASSIS_FRONT, S.X_CHASSIS_REAR - 0.060
    rail = lib.fillet2d([(xf, ZT, 0), (xr, ZT, 0), (xr, ZB, 0), (xf + 0.018, ZB, 0.02),
                         (xf, ZB + 0.022, 0)], n=6)
    for sy, sn in ((-1, "L"), (1, "R")):
        lib.prism(f"rail_{sn}", rail, "XZ", sy * YI, sy * YO, mat=BLK, asm=ch, bevel=0.007)
        # end plate of the horn, two tapped holes for the bumper bolts
        lib.prism(f"horn_end_plate_{sn}",
                  lib.rect2d(sy * S.Y_RAIL - 0.045, sy * S.Y_RAIL + 0.045, 0.512, 0.612, r=0.008),
                  "YZ", xf - 0.006, xf, mat=BLK, asm=ch, bevel=0.0015,
                  holes=[lib.circle2d(sy * S.Y_RAIL, z, 0.0062, 14) for z in (0.540, 0.588)])

        # spring shackle hangers: a bush tube under the rail (the shackle plates go either side)
        for tag, (px, py, pz) in (("F", S.P_SPRING_F_SHACKLE), ("R", S.P_SPRING_R_SHACKLE)):
            tube = lib.ring("t", (px, sy * (py - 0.035), pz), (px, sy * (py + 0.035), pz),
                            0.022, 0.0168, mat=BLK)
            web = lib.prism("w", [(px - 0.036, ZB + 0.001), (px + 0.036, ZB + 0.001),
                                  (px + 0.019, pz + 0.006), (px - 0.019, pz + 0.006)],
                            "XZ", sy * (py - 0.030), sy * (py + 0.030), mat=BLK, bevel=0.002)
            lib.boolean_cut(web, [lib.cyl("cut", (px, sy * (py - 0.040), pz), (px, sy * (py + 0.040), pz),
                                          0.019, seg=32)])               # the web stops in the tube's wall
            lib.join(f"shackle_hanger_{tag}_{sn}", [tube, web], asm=ch)

        # fixed-eye hangers: pressed U bracket under the rail, the spring eye goes between the cheeks
        for tag, (px, py, pz) in (("F", S.P_SPRING_F_FIXED), ("R", S.P_SPRING_R_FIXED)):
            cheek = lib.fillet2d([(px - 0.066, ZB, 0), (px + 0.066, ZB, 0),
                                  (px + 0.030, pz - 0.026, 0.022), (px - 0.030, pz - 0.026, 0.022)], n=5)
            obs = [lib.prism("c", cheek, "XZ", sy * (py + d0), sy * (py + d1), mat=BLK, bevel=0.0015,
                             holes=[lib.circle2d(px, pz, 0.0085, 16)])
                   for d0, d1 in ((-0.0435, -0.0385), (0.0385, 0.0435))]
            obs.append(lib.box("w", px - 0.066, px + 0.066, sy * (py - 0.0435), sy * (py + 0.0435),
                               ZB - 0.005, ZB, mat=BLK, bevel=0.0015))
            lib.join(f"spring_hanger_{tag}_{sn}", obs, asm=ch)
            rivets += [((px + dx, sy * (py + 0.022 * k), ZB - 0.005), (0, 0, -1))
                       for dx in (-0.050, 0.050) for k in (-1, 1)]

        # bump-stop seats above both axles
        for tag, bx in (("F", S.X_FRONT_AXLE), ("R", S.X_REAR_AXLE)):
            lib.box(f"bump_stop_seat_{tag}_{sn}", bx - 0.045, bx + 0.045, sy * YI, sy * YO,
                    ZB - 0.005, ZB, mat=BLK, asm=ch, bevel=0.0015)

        # front damper bracket: a tower riveted to the outside of the rail, pin pointing outboard
        px, py, pz = S.P_SHOCK_F_TOP
        y0, y1 = sy * YO, sy * (YO + 0.006)
        tower = lib.fillet2d([(px - 0.058, 0.522, 0.006), (px + 0.058, 0.522, 0.006),
                              (px + 0.058, 0.640, 0.02), (px + 0.030, pz + 0.034, 0.02),
                              (px - 0.030, pz + 0.034, 0.02), (px - 0.058, 0.640, 0.02)], n=5)
        obs = [lib.prism("p", tower, "XZ", y0, y1, mat=BLK, bevel=0.0015)]
        for d0, d1 in ((-0.058, -0.053), (0.053, 0.058)):           # stiffening flanges
            obs.append(lib.prism("f", [(y1, 0.528), (sy * (YO + 0.034), 0.600), (sy * (YO + 0.034), 0.640),
                                       (y1, 0.640)], "YZ", px + d0, px + d1, mat=BLK, bevel=0.001))
        obs.append(lib.cyl("b", (px, y1, pz), (px, sy * (py - 0.020), pz), 0.014, mat=BLK, edge=0.002))
        lib.join(f"damper_bracket_F_{sn}", obs, asm=ch)
        lib.cyl(f"damper_pin_F_{sn}", (px, sy * (py - 0.022), pz), (px, sy * (py + 0.032), pz), 0.0075,
                seg=16, mat="zinc", asm=ch, edge=0.0012)
        rivets += [((px + dx, y1, z), (0, sy, 0)) for dx in (-0.040, 0.040) for z in (0.540, 0.590)]

        # rear damper bracket on the front face of cross-member #4: a lug between the damper and
        # the rail, pin pointing inboard. Its lower edge follows the damper's dust cover.
        px, py, pz = S.P_SHOCK_R_TOP
        lug = lib.fillet2d([(2.716, 0.531, 0), (2.716, 0.602, 0), (px + 0.014, pz + 0.024, 0.02),
                            (px - 0.020, pz + 0.016, 0.02), (px - 0.021, pz - 0.010, 0.012)], n=5)
        obs = [lib.prism("p", lug, "XZ", sy * (py + 0.022), sy * (py + 0.028), mat=BLK, bevel=0.0015),
               lib.box("f", 2.715, 2.720, sy * (py + 0.006), sy * YI, 0.526, 0.604, mat=BLK,
                       bevel=0.0015),
               lib.cyl("b", (px, sy * (py + 0.0185), pz), (px, sy * (py + 0.022), pz), 0.014, mat=BLK,
                       edge=0.0012)]
        lib.join(f"damper_bracket_R_{sn}", obs, asm=ch)
        lib.cyl(f"damper_pin_R_{sn}", (px, sy * (py + 0.026), pz), (px, sy * (py - 0.032), pz), 0.0075,
                seg=16, mat="zinc", asm=ch, edge=0.0012)

        # engine mounting brackets reaching in from the rail: pad with a stud hole on two gussets
        for tag, (px, py, pz), hw, reach, zlow in (("F", S.P_ENGINE_MOUNT_F, 0.045, 0.195, 0.520),
                                                   ("R", S.P_ENGINE_MOUNT_R, 0.040, 0.210, 0.502)):
            ya, yb = sorted((sy * reach, sy * YI))
            obs = [lib.prism("pad", lib.rect2d(px - hw, px + hw, ya, yb, r=0.006), "XY", pz - 0.006, pz,
                             mat=BLK, bevel=0.0015, holes=[lib.circle2d(px, sy * py, 0.007, 14)])]
            for d0, d1 in ((-hw, -hw + 0.005), (hw - 0.005, hw)):
                obs.append(lib.prism("g", [(sy * YI, zlow), (sy * YI, pz - 0.006),
                                           (sy * (reach + 0.004), pz - 0.006),
                                           (sy * (reach + 0.004), pz - 0.016)],
                                     "YZ", px + d0, px + d1, mat=BLK, bevel=0.001))
            lib.join(f"engine_mount_bracket_{tag}_{sn}", obs, asm=ch)

        # body mount perches on top of the rail (the rubber cushions are a separate assembly)
        for i, bx in enumerate(BODY_MOUNT_X):
            lib.box(f"body_mount_perch_{sn}{i + 1}", bx - 0.045, bx + 0.045, sy * (S.Y_RAIL - 0.042),
                    sy * (S.Y_RAIL + 0.042), ZT, ZT + 0.005, mat=BLK, asm=ch, bevel=0.0015)

        # cross-member joints: rivet groups on the outer face of the rail
        for cx in (-0.540, 1.430, 2.050, 2.750, 2.972):
            rivets += [((cx + dx, sy * YO, z), (0, sy, 0)) for dx in (-0.020, 0.020) for z in (0.535, 0.585)]

    # cross-member #1, under the radiator
    # (its ends step up 12 mm: the inner plates of the front shackles swing just below)
    lib.prism("crossmember_1", [(-YI, 0.512), (-0.274, 0.512), (-0.262, 0.500), (0.262, 0.500), (0.274, 0.512),
                                (YI, 0.512), (YI, 0.580), (-YI, 0.580)], "YZ", -0.570, -0.510, mat=BLK,
              asm=ch, bevel=0.005)
    # ... and on it the bracket of the steering centre arm: a shelf with a pivot boss, axis Z
    cx, cy = -0.450, -0.100
    shelf = lib.fillet2d([(-0.512, cy - 0.066, 0), (-0.512, cy + 0.066, 0), (cx - 0.012, cy + 0.066, 0.02),
                          (cx + 0.030, cy + 0.026, 0.02), (cx + 0.030, cy - 0.026, 0.02),
                          (cx - 0.012, cy - 0.066, 0.02)], n=5)
    obs = [lib.prism("s", shelf, "XY", 0.566, 0.574, mat=BLK, bevel=0.0015,
                     holes=[lib.circle2d(cx, cy, 0.0113, 24)]),
           lib.ring("b", (cx, cy, 0.545), (cx, cy, 0.5665), 0.024, 0.0113, mat=BLK)]
    for d in (-0.066, 0.061):
        obs.append(lib.prism("g", [(-0.512, 0.536), (-0.512, 0.567), (cx - 0.004, 0.567)], "XZ",
                             cy + d, cy + d + 0.005, mat=BLK, bevel=0.001))
    lib.join("centre_arm_bracket", obs, asm=ch)

    # cross-member #2: a tube behind the transfer case, flanged to the rails
    lib.cyl("crossmember_2", (1.430, -YI + 0.004, 0.560), (1.430, YI - 0.004, 0.560), 0.030, mat=BLK, asm=ch)
    for sy, sn in ((-1, "L"), (1, "R")):
        lib.cyl(f"crossmember_2_flange_{sn}", (1.430, sy * (YI - 0.005), 0.560), (1.430, sy * YI, 0.560),
                0.038, mat=BLK, asm=ch, edge=0.001)

    # cross-members #3 and #4: pressed channels open underneath, gusset plates onto the rails.
    # The gussets are underneath: the strip Z 0.600..0.615 along the inner faces of the rails
    # stays free for the pipes that ancillaries.py clips there.
    for n, x0 in ((3, 2.020), (4, 2.720)):
        x1 = x0 + 0.060
        hat = [(x0, 0.520), (x0, 0.600), (x1, 0.600), (x1, 0.520), (x1 - 0.005, 0.520),
               (x1 - 0.005, 0.595), (x0 + 0.005, 0.595), (x0 + 0.005, 0.520)]
        lib.prism(f"crossmember_{n}", hat, "XZ", -YI, YI, mat=BLK, asm=ch, bevel=0.002)
        for sy, sn in ((-1, "L"), (1, "R")):
            xg = x0 - 0.055 if n == 3 else x0      # #4 carries the damper brackets on its front face
            lib.prism(f"crossmember_{n}_gusset_{sn}",
                      [(xg, sy * YI), (x1 + 0.055, sy * YI), (x1, sy * (YI - 0.055)),
                       (x0, sy * (YI - 0.055))], "XY", 0.516, 0.520, mat=BLK, asm=ch, bevel=0.001)
            rivets += [((x, sy * (YI - 0.020), 0.516), (0, 0, -1)) for x in (x0 + 0.0025, x1 - 0.0025)]

    # rear cross-member: full-width channel, drilled for the tow plate and the bumperettes
    rear = lib.fillet2d([(-0.700, 0.520, 0.01), (-0.700, ZT, 0.01), (0.700, ZT, 0.01), (0.700, 0.520, 0.01),
                         (0.550, 0.470, 0.05), (-0.550, 0.470, 0.05)], n=5)
    holes = [lib.circle2d(y, z, 0.0062, 12) for y in (-0.045, 0.045) for z in (0.496, 0.546)]
    holes += [lib.circle2d(sy * y, BUMPERETTE_Z, 0.0062, 12) for sy in (-1, 1) for y in BUMPERETTE_BOLT_Y]
    lib.prism("crossmember_rear", rear, "YZ", xr, S.X_CHASSIS_REAR, mat=BLK, asm=ch, bevel=0.005,
              holes=holes)
    lib.prism("tow_plate", lib.rect2d(-0.075, 0.075, 0.474, 0.568, r=0.008), "YZ",
              S.X_CHASSIS_REAR, S.X_CHASSIS_REAR + 0.006, mat=BLK, asm=ch, bevel=0.0015,
              holes=[lib.circle2d(y, z, 0.0062, 12) for y in (-0.045, 0.045) for z in (0.496, 0.546)])

    _rivets("frame_rivets", rivets, ch)

    # ---- what unbolts from the frame ------------------------------------------------
    bm_ = Asm("chassis_body_mounts", "Body mount cushions", "chassis", parent=ch, out=(0, 0, 1),
              info={"Material": "Rubber, steel washer on top"})
    bs = Asm("chassis_bump_stops", "Bump stops", "chassis", parent=ch, out=(0, 0, -1),
             info={"Quantity": "4", "Position": "Under the rails, above each axle"})
    for sy, sn in ((-1, "L"), (1, "R")):
        for i, bx in enumerate(BODY_MOUNT_X):
            c = (bx, sy * S.Y_RAIL)
            lib.lathe(f"body_mount_cushion_{sn}{i + 1}",
                      [(0.0085, 0.0), (0.027, 0.0), (0.030, 0.004), (0.030, 0.024), (0.026, 0.028),
                       (0.0085, 0.028)], origin=(*c, ZT + 0.005), axis=(0, 0, 1), seg=24, closed=True,
                      mat="rubber", asm=bm_, smooth=50)
            lib.ring(f"body_mount_washer_{sn}{i + 1}", (*c, ZT + 0.033), (*c, Z_FLOOR_UNDER - 0.0005),
                     0.024, 0.0085, seg=24, mat="zinc", asm=bm_)
        for tag, bx in (("F", S.X_FRONT_AXLE), ("R", S.X_REAR_AXLE)):
            lib.lathe(f"bump_stop_{tag}_{sn}", [(0.030, 0.0), (0.030, 0.008), (0.026, 0.014), (0.019, 0.040),
                                                (0.012, 0.044), (0.0, 0.044)],
                      origin=(bx, sy * S.Y_RAIL, ZB - 0.005), axis=(0, 0, -1), seg=24, mat="rubber",
                      asm=bs, smooth=50)

    # skid plate under the transfer case, hung from the rails on two cross straps
    sk = Asm("chassis_skid_plate", "Transfer case skid plate", "chassis", parent=ch, out=(0, 0, -1),
             info={"Fixing": "Bolted to the frame side rails"})
    zs = 0.352                                    # centre of the strap under the plate
    plate = [(1.265, zs + 0.0025), (1.265, zs + 0.0075), (1.036, zs + 0.0075), (0.996, 0.3885),
             (0.9925, 0.3850), (1.034, zs + 0.0025)]
    lib.prism("skid_plate", plate, "XZ", -0.150, 0.285, mat=BLK, asm=sk, bevel=0.0015)
    for i, (x0, x1) in enumerate(((1.085, 1.105), (1.150, 1.170), (1.215, 1.235))):   # pressed ribs
        lib.box(f"skid_plate_rib_{i + 1}", x0, x1, -0.120, 0.255, zs + 0.0070, zs + 0.0115, mat=BLK,
                asm=sk, bevel=0.004)
    heads = []
    for i, x in enumerate((1.060, 1.250)):
        yv = YI - 0.0025
        _strip(f"skid_strap_{i + 1}",
               [(x, -yv, 0.556), (x, -yv, 0.402), (x, -0.165, zs), (x, 0.275, zs), (x, yv, 0.380),
                (x, yv, 0.556)], (1, 0, 0), 0.030, 0.005, fillet=0.02, mat=BLK, asm=sk, smooth=40)
        heads += [((x, sy * (yv - 0.0025), 0.535), (0, -sy, 0)) for sy in (-1, 1)]
    bm = bmesh.new()
    for p, n in heads:
        res = bmesh.ops.create_cone(bm, cap_ends=True, segments=6, radius1=0.008, radius2=0.008, depth=0.006)
        bmesh.ops.transform(bm, matrix=lib._axis_matrix(p, n) @ Matrix.Translation((0, 0, 0.003)),
                            verts=res["verts"])
    lib.obj_from_bm("skid_strap_bolts", bm, mat="zinc", asm=sk, smooth=None)
    return ch


# fuel filler: body.py cuts its hole and sets its grommet (bore r 0.0250) on exactly this axis
FILLER_HOLE = Vector((1.620, 0.780, 0.980))                  # centre of the hole in the body skin
FILLER_AXIS = (FILLER_HOLE - Vector((1.548, 0.640, 0.835))).normalized()   # outward, up and a little back
FILLER_BEND = Vector((1.578, 0.698, 0.940))                  # where the neck turns forward to the tank
BODY_MOUNT_X = (0.700, 1.280, 1.860, 2.440, 2.940)
BUMPERETTE_Z = 0.560
BUMPERETTE_BOLT_Y = (0.505, 0.625)


# --------------------------------------------------------------------------
# bumpers
# --------------------------------------------------------------------------
def _bumper_front():
    b = Asm("bumper_front", "Front bumper", "chassis", out=(-1, 0, 0), info={
        "Type": "Pressed steel channel",
        "Fixing": "Bolted to the frame horns, gusset plates on top",
    })
    xf, zc, hz, t = S.X_BUMPER_FRONT + 0.004, 0.560, 0.065, 0.0045   # the bolt heads reach X_BUMPER_FRONT
    ends = [(0.700, 1.0, 1.0, 0.0), (0.728, 0.955, 1.0, 0.002), (0.746, 0.86, 0.92, 0.006),
            (0.756, 0.74, 0.82, 0.011), (0.760, 0.60, 0.72, 0.016)]
    stations = [(-y, kz, kx, dx) for y, kz, kx, dx in reversed(ends)] + ends
    beam = _channel("bumper_beam", xf, 1, 0.065, zc, hz, t, stations, mat="ch_bumper", smooth=35)
    bolt_z = (0.540, 0.588)
    lib.boolean_cut(beam, [lib.cyl("cut", (xf - 0.01, sy * S.Y_RAIL, z), (xf + 0.02, sy * S.Y_RAIL, z),
                                   0.0062, seg=14) for sy in (-1, 1) for z in bolt_z])
    b.add(beam)
    x_plate = S.X_CHASSIS_FRONT - 0.006           # front face of the horn end plates
    for sy, sn in ((-1, "L"), (1, "R")):
        yc = sy * S.Y_RAIL
        # box-section stand-off welded inside the channel, seats on the horn end plate
        lib.prism(f"bumper_standoff_{sn}", lib.rect2d(yc - 0.040, yc + 0.040, 0.518, 0.606, r=0.006), "YZ",
                  xf + t, x_plate, mat="ch_bumper", asm=b, bevel=0.001,
                  holes=[lib.rect2d(yc - 0.036, yc + 0.036, 0.522, 0.602, r=0.004)])
        for i, z in enumerate(bolt_z):
            _carriage_bolt(f"bumper_bolt_{sn}{i + 1}", (xf, yc, z), (1, 0, 0), S.X_CHASSIS_FRONT - xf - 0.001,
                           mat="zinc", asm=b, smooth=40)
        # gusset plate: on top of the horn, under the top flange of the bumper
        g = lib.fillet2d([(xf + 0.008, sy * 0.262, 0.004), (xf + 0.008, sy * 0.470, 0.004),
                          (xf + 0.058, sy * 0.470, 0.012), (-0.492, sy * 0.375, 0.006),
                          (-0.492, sy * 0.295, 0.006), (xf + 0.058, sy * 0.262, 0.012)], n=4)
        lib.prism(f"bumper_gusset_{sn}", g, "XY", ZT, ZT + 0.0048, mat="ch_bumper", asm=b, bevel=0.001)
        _hex_bolts(f"bumper_gusset_bolts_{sn}",
                   [(-0.570, yc, ZT + 0.0048), (-0.520, yc, ZT + 0.0048),
                    (xf + 0.036, sy * 0.290, zc + hz), (xf + 0.036, sy * 0.440, zc + hz)],
                   (0, 0, 1), asm=b)
    return b


def _bumper_rear():
    b = Asm("bumper_rear", "Rear bumperettes", "chassis", out=(1, 0, 0), info={
        "Type": "Two pressed steel corner bumpers",
        "Fixing": "Bolted to the rear cross-member",
    })
    xr, zc, hz, t = 3.131, BUMPERETTE_Z, 0.050, 0.004
    for sy, sn in ((-1, "L"), (1, "R")):
        y0, y1 = 0.440, 0.690
        half = [(0.085, 1.0, 1.0, 0.0), (0.105, 0.95, 1.0, 0.002), (0.117, 0.84, 0.9, 0.006),
                (0.123, 0.70, 0.8, 0.011), (0.125, 0.56, 0.7, 0.016)]
        ym = sy * (y0 + y1) / 2
        stations = [(ym - d, kz, kx, dx) for d, kz, kx, dx in reversed(half)] + \
                   [(ym + d, kz, kx, dx) for d, kz, kx, dx in half]
        bar = _channel(f"bumperette_{sn}", xr, -1, 0.045, zc, hz, t, stations, mat="ch_bumper", smooth=35)
        lib.boolean_cut(bar, [lib.cyl("cut", (xr - 0.02, sy * y, zc), (xr + 0.01, sy * y, zc), 0.0062, seg=14)
                              for y in BUMPERETTE_BOLT_Y])
        b.add(bar)
        # stand-off between the bar and the cross-member
        lib.prism(f"bumperette_standoff_{sn}",
                  lib.rect2d(ym - 0.095, ym + 0.095, zc - 0.036, zc + 0.036, r=0.006), "YZ",
                  S.X_CHASSIS_REAR, xr - t, mat="ch_bumper", asm=b, bevel=0.001,
                  holes=[lib.rect2d(ym - 0.091, ym + 0.091, zc - 0.032, zc + 0.032, r=0.004)])
        for i, y in enumerate(BUMPERETTE_BOLT_Y):
            _carriage_bolt(f"bumperette_bolt_{sn}{i + 1}", (xr, sy * y, zc), (-1, 0, 0),
                           xr - S.X_CHASSIS_REAR + 0.050, mat="zinc", asm=b, smooth=40)
    return b


# --------------------------------------------------------------------------
# fuel tank (in the cab, under the passenger seat)
# --------------------------------------------------------------------------
def _fuel_tank():
    ft = Asm("fuel_tank", "Fuel tank", "chassis", out=(0, 1, 0.5), info={
        "Capacity": "62 litres",
        "Location": "Inside the cab, under the passenger seat",
    })
    # the tunnel hump reaches Y = 0.22, so the tank starts just outboard of it
    ya, yb = 0.240, 0.690
    xa, xb, za, zb = 1.035, 1.470, 0.672, 0.884
    slope_top, slope_bot = (xa, 0.757), (1.105, za)           # sloped lower front face
    shell = lib.prism("tank_shell",
                      lib.fillet2d([(xa, zb, 0.018), (xb, zb, 0.018), (xb, za, 0.018),
                                    (*slope_bot, 0.03), (*slope_top, 0.03)], n=5),
                      "XZ", ya, yb, mat="ch_tank", bevel=0.012, bevel_seg=3)
    # real openings: sender hole in the top; the filler stub leaves the rear outboard top corner at a
    # shallow angle, through the relief in interior.py's tank cover, and aims at the bend of the neck
    sx, sy_ = 1.290, 0.470
    T0 = Vector((1.456, 0.655, zb))                           # where the stub's axis leaves the tank top
    fs = (FILLER_BEND - T0).normalized()                      # axis of the stub, the hose and the neck's leg
    lib.boolean_cut(shell, [
        lib.cyl("cut", (sx, sy_, zb - 0.150), (sx, sy_, zb + 0.01), 0.024, seg=24),
        lib.cyl("cut", T0 - fs * 0.086, T0 + fs * 0.060, 0.0215, seg=24)])
    ft.add(shell)
    lib.prism("tank_seam", lib.rect2d(xa - 0.004, xb + 0.004, ya - 0.0035, yb + 0.0035, r=0.016), "XY",
              0.7985, 0.8015, mat="ch_tank", asm=ft, bevel=0.0,
              holes=[lib.rect2d(xa + 0.004, xb - 0.004, ya + 0.004, yb - 0.004, r=0.010)])
    lib.ring("tank_filler_stub", T0 - fs * 0.080, T0 + fs * 0.050, 0.0245, 0.0215, mat="ch_tank", asm=ft)
    for i, (x0, x1) in enumerate(((1.115, 1.155), (1.400, 1.440))):
        lib.box(f"tank_pad_{i + 1}", x0, x1, ya + 0.010, yb - 0.010, 0.6652, za, mat="rubber", asm=ft,
                bevel=0.001)
    for i, x in enumerate((1.200, 1.370)):
        y0, y1 = ya - 0.0046, yb + 0.0046
        _strip(f"tank_strap_{i + 1}",
               [(x, y0 + 0.028, 0.6665), (x, y0, 0.6665), (x, y0, zb + 0.0015), (x, y1, zb + 0.0015),
                (x, y1, 0.6665), (x, y1 - 0.028, 0.6665)], (1, 0, 0), 0.030, 0.002, fillet=0.012,
               mat="zinc", asm=ft, smooth=40)

    # outlet union: stands on the sloped front face, turns down and ends AT P_FUEL_TANK_OUT,
    # straight above the hole in the floor
    P = Vector(S.P_FUEL_TANK_OUT)
    sd = Vector((slope_bot[0] - slope_top[0], 0, slope_bot[1] - slope_top[1])).normalized()
    nrm = Vector((sd.z, 0, -sd.x))                            # out of the face: forward and down
    Q = P + Vector((0, 0, 0.014))                             # the elbow
    foot = Q - nrm * (Q - Vector((slope_top[0], P.y, slope_top[1]))).dot(nrm)
    obs = [lib.cyl("u", foot - nrm * 0.002, foot + nrm * 0.003, 0.012, seg=20, mat="brass"),
           lib.lathe("u", [(0.0, 0.003), (0.0085, 0.003), (0.0085, 0.010), (0.0, 0.010)], origin=foot,
                     axis=nrm, seg=6, mat="brass", smooth=None),
           lib.tube("u", [foot + nrm * 0.008, Q, P], 0.0042, seg=12, fillet=0.006, fillet_n=5, mat="brass")]
    lib.join("tank_outlet_union", obs, asm=ft)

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

    # filler: the steel neck comes in through the grommet in the body side along FILLER_AXIS, flattens,
    # turns forward behind the door post and meets the stub of the tank in a short rubber hose.
    # It falls all the way from the mouth to the tank.
    fl = Asm("fuel_tank_filler", "Fuel filler neck and hose", "chassis", parent=ft, out=(0.3, 1, 0.4),
             info={"Location": "Right-hand body side, behind the door"})
    e, A = FILLER_AXIS, FILLER_BEND
    mouth = FILLER_HOLE + e * 0.046                           # the cap stands clear of the grommet
    lib.tube("filler_neck", [A - fs * 0.045, A, FILLER_HOLE - e * 0.034, mouth], 0.0245, seg=24,
             fillet=0.045, fillet_n=8, mat="zinc", asm=fl)
    lib.ring("filler_hose", T0 + fs * 0.022, A - fs * 0.021, 0.0275, 0.0245, seg=24, mat="rubber_hose",
             asm=fl)
    lib.ring("filler_hose_clamp_1", T0 + fs * 0.030, T0 + fs * 0.039, 0.0295, 0.0270, seg=24, mat="steel",
             asm=fl)
    lib.ring("filler_hose_clamp_2", A - fs * 0.039, A - fs * 0.030, 0.0295, 0.0270, seg=24, mat="steel",
             asm=fl)
    lib.lathe("filler_cap", [(0.0, 0.0155), (0.020, 0.0155), (0.027, 0.0135), (0.0305, 0.0095), (0.0305, 0.0030),
                             (0.0285, 0.0005), (0.0, 0.0005)], origin=mouth, axis=e, seg=32, mat="chrome",
              asm=fl, smooth=25)
    return ft


def build():
    _frame()
    _bumper_front()
    _bumper_rear()
    _fuel_tank()
