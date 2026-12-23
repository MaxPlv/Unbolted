"""Ladder chassis of the Defender 90 (IPC p.436, 440-443) + front bumper + fuel tank."""
from . import lib, spec as S
from .lib import Asm

BLK = "paint_chassis"


def rail_profile():
    """Side view (x, z) of a main rail, clockwise from the front top corner."""
    return lib.fillet2d([
        (S.X_CHASSIS_FRONT, S.Z_RAIL_TOP, 0), (1.60, S.Z_RAIL_TOP, 0.25),
        (1.95, S.Z_RAIL_TOP_REAR, 0.25), (2.935, S.Z_RAIL_TOP_REAR, 0),
        (2.935, 0.580, 0), (1.95, 0.580, 0.20), (1.62, 0.475, 0.20),
        (0.55, 0.475, 0.30), (0.25, 0.535, 0.30), (S.X_CHASSIS_FRONT, 0.535, 0),
    ], n=8)


def build():
    ch = Asm("chassis", "Chassis frame", "chassis", info={
        "Type": "Ladder type, box-section side members",
        "Material": "2 mm steel",
        "Wheelbase": "2360 mm (93 in)",
    }, out=(0, 0, -1))
    yi = S.Y_RAIL - S.RAIL_W / 2      # inner face of a rail
    yo = S.Y_RAIL + S.RAIL_W / 2      # outer face of a rail
    prof = rail_profile()
    for sy, sn in ((-1, "L"), (1, "R")):
        lib.prism(f"rail_{sn}", prof, "XZ", sy * yi, sy * yo, mat=BLK, asm=ch, bevel=0.006)
        # bumper mounting plate on the dumb iron
        lib.box(f"dumb_iron_plate_{sn}", S.X_CHASSIS_FRONT - 0.006, S.X_CHASSIS_FRONT,
                sy * (S.Y_RAIL - 0.06), sy * (S.Y_RAIL + 0.06), 0.525, 0.665, mat=BLK, asm=ch)
        # body outriggers (bulkhead and front of the rear tub)
        for nm, x0, x1 in (("bulkhead", 0.555, 0.640), ("tub", 1.495, 1.570)):
            pts = [(sy * yo, 0.555), (sy * yo, 0.650), (sy * 0.80, 0.650), (sy * 0.80, 0.600)]
            lib.prism(f"outrigger_{nm}_{sn}", pts, "YZ", x0, x1, mat=BLK, asm=ch, bevel=0.004)
            lib.box(f"outrigger_{nm}_pad_{sn}", x0 - 0.01, x1 + 0.01, sy * 0.80, sy * 0.808,
                    0.585, 0.665, mat=BLK, asm=ch)
        # front spring seat (welded to the rail) -- turret bolts on top of it
        for tag, d0, d1 in (("a", -0.094, -0.082), ("b", 0.082, 0.094)):   # gussets either side of the coil
            lib.prism(f"spring_seat_F_web_{sn}{tag}",
                      [(sy * yo, 0.56), (sy * yo, 0.730), (sy * (S.Y_SPRING_F + 0.03), 0.730),
                       (sy * (S.Y_SPRING_F + 0.03), 0.705)],
                      "YZ", d0, d1, mat=BLK, asm=ch, bevel=0.003)
        lib.ring(f"spring_seat_F_{sn}", (0, sy * S.Y_SPRING_F, S.Z_SPRING_TOP),
                 (0, sy * S.Y_SPRING_F, S.Z_SPRING_TOP + 0.008), 0.092, 0.040, mat=BLK, asm=ch)
        # rear spring seat
        x = S.X_REAR_AXLE
        for tag, d0, d1 in (("a", x - 0.094, x - 0.082), ("b", x + 0.082, x + 0.094)):
            lib.prism(f"spring_seat_R_web_{sn}{tag}",
                      [(sy * yo, 0.60), (sy * yo, 0.738), (sy * (S.Y_SPRING_R + 0.09), 0.738),
                       (sy * (S.Y_SPRING_R + 0.09), 0.715)],
                      "YZ", d0, d1, mat=BLK, asm=ch, bevel=0.003)
        lib.box(f"spring_seat_R_top_{sn}", x - 0.094, x + 0.094, min(sy * yo, sy * (S.Y_SPRING_R + 0.09)),
                max(sy * yo, sy * (S.Y_SPRING_R + 0.09)), S.Z_SPRING_TOP, 0.738, mat=BLK, asm=ch)
        lib.ring(f"spring_seat_R_{sn}", (x, sy * S.Y_SPRING_R, S.Z_SPRING_TOP - 0.006),
                 (x, sy * S.Y_SPRING_R, S.Z_SPRING_TOP), 0.090, 0.030, mat=BLK, asm=ch)
        # bump stops
        for nm, bx, z1 in (("F", 0.0, 0.535), ("R", S.X_REAR_AXLE, 0.580)):
            lib.box(f"bumpstop_plate_{nm}_{sn}", bx - 0.04, bx + 0.04, sy * yi, sy * yo,
                    z1 - 0.006, z1, mat=BLK, asm=ch)
            lib.cone(f"bumpstop_{nm}_{sn}", (bx, sy * S.Y_RAIL, z1 - 0.006),
                     (bx, sy * S.Y_RAIL, z1 - 0.066), 0.030, 0.020, mat="rubber", asm=ch)
        # suspension link brackets
        rx, ry, rz = S.P_RADIUS_ARM
        for dy in (-0.036, 0.036):
            lib.prism(f"radius_arm_bracket_{sn}_{'i' if dy < 0 else 'o'}",
                      [(rx - 0.07, 0.480), (rx + 0.07, 0.480), (rx + 0.04, rz - 0.045),
                       (rx - 0.04, rz - 0.045)], "XZ", sy * (ry + dy) - 0.003,
                      sy * (ry + dy) + 0.003, mat=BLK, asm=ch)
        tx, ty, tz = S.P_TRAILING_ARM
        for dy in (-0.032, 0.032):
            lib.prism(f"trailing_arm_bracket_{sn}_{'i' if dy < 0 else 'o'}",
                      [(tx - 0.06, 0.540), (tx + 0.06, 0.540), (tx + 0.035, tz - 0.04),
                       (tx - 0.035, tz - 0.04)], "XZ", sy * (ty + dy) - 0.003,
                      sy * (ty + dy) + 0.003, mat=BLK, asm=ch)
        sx, sy_, sz = S.P_SHOCK_TOP_R
        lib.box(f"shock_mount_R_{sn}", sx - 0.035, sx + 0.035, sy * yo, sy * (sy_ + 0.03),
                0.690, sz + 0.035, mat=BLK, asm=ch)
        # engine mounting bracket on the inside of the rail
        ex, ey, ez = S.P_ENGINE_MOUNT
        lib.prism(f"engine_mount_bracket_{sn}",
                  [(sy * yi, 0.545), (sy * yi, ez), (sy * (ey - 0.03), ez),
                   (sy * (ey - 0.03), ez - 0.02)], "YZ", ex - 0.05, ex + 0.05, mat=BLK, asm=ch)
        # jacking / lashing eye on the dumb iron
        lib.ring(f"lashing_eye_{sn}", (-0.50, sy * (yo), 0.595), (-0.50, sy * (yo + 0.012), 0.595),
                 0.032, 0.016, mat=BLK, asm=ch)

    # cross-members ---------------------------------------------------------
    lib.box("xmember_front", -0.500, -0.430, -yi, yi, 0.545, 0.625, mat=BLK, asm=ch, bevel=0.006)
    lib.cyl("xmember_tube_mid", (1.60, -yi, 0.600), (1.60, yi, 0.600), 0.032, mat=BLK, asm=ch)
    ax, ay, az = S.P_AFRAME_CHASSIS
    lib.box("xmember_aframe", ax + 0.02, ax + 0.09, -yi, yi, az - 0.035, az + 0.045, mat=BLK,
            asm=ch, bevel=0.006)
    for sy in (-1, 1):
        for dy in (-0.03, 0.03):
            lib.box(f"aframe_lug_{sy}_{dy}", ax - 0.035, ax + 0.03, sy * ay + dy - 0.003,
                    sy * ay + dy + 0.003, az - 0.035, az + 0.035, mat=BLK, asm=ch)
    # rear cross-member: deep in the middle, tapering up to the body corners
    rc = lib.fillet2d([(-0.80, 0.630, 0.01), (-0.80, 0.705, 0.01), (0.80, 0.705, 0.01),
                       (0.80, 0.630, 0.01), (0.47, 0.505, 0.06), (-0.47, 0.505, 0.06)], n=5)
    lib.prism("xmember_rear", rc, "YZ", 2.935, S.X_CHASSIS_REAR, mat=BLK, asm=ch, bevel=0.006)
    lib.box("tow_plate", 2.95, S.X_CHASSIS_REAR + 0.008, -0.085, 0.085, 0.420, 0.540, mat=BLK,
            asm=ch)
    for sy in (-1, 1):
        lib.ring(f"rear_lashing_eye_{sy}", (S.X_CHASSIS_REAR, sy * 0.60, 0.60),
                 (S.X_CHASSIS_REAR + 0.014, sy * 0.60, 0.60), 0.034, 0.017, mat=BLK, asm=ch)
    px, py, pz = S.P_PANHARD_CHASSIS
    for dx in (-0.03, 0.03):
        lib.prism(f"panhard_bracket_{dx}", [(py - 0.06, 0.540), (py + 0.05, 0.540),
                                            (py + 0.035, pz - 0.04), (py - 0.035, pz - 0.04)],
                  "YZ", px + dx - 0.003, px + dx + 0.003, mat=BLK, asm=ch)
    # steering box mounting plate on the left dumb iron
    bx, by, bz = S.P_STEERING_BOX
    lib.box("steering_box_plate", bx - 0.09, bx + 0.09, -yo - 0.008, -yo, bz - 0.07, bz + 0.07,
            mat=BLK, asm=ch)

    # detachable gearbox cross-member (ANR4215) -------------------------------
    gx = Asm("chassis_xmember_gearbox", "Gearbox crossmember (removable)", "chassis",
             parent=ch, out=(0, 0, -1), info={"Fixing": "4 M10 bolts"})
    lib.box("xmember_gearbox", 0.930, 1.010, -yi + 0.004, yi - 0.004, 0.435, 0.490, mat=BLK,
            asm=gx, bevel=0.006)
    for sy in (-1, 1):
        lib.box(f"xmember_gearbox_end_{sy}", 0.905, 1.035, sy * (yi - 0.002) - 0.003,
                sy * (yi - 0.002) + 0.003, 0.435, 0.560, mat=BLK, asm=gx)
        lib.bolt_circle(f"xmember_gearbox_bolts_{sy}", (0.970, sy * (yi - 0.005), 0.525),
                        (0, -sy, 0), 0.045, 2, 0.008, 0.008, mat="zinc", asm=gx)
        mx, my, mz = S.P_GEARBOX_MOUNT
        lib.box(f"xmember_gearbox_pad_{sy}", mx - 0.035, mx + 0.035, sy * my - 0.035,
                sy * my + 0.035, mz - 0.002, mz + 0.003, mat=BLK, asm=gx)

    # bolt-on front shock turrets ---------------------------------------------
    for sy, sn, nm in ((-1, "L", "left"), (1, "R", "right")):
        t = Asm(f"shock_turret_{sn}", f"Front damper turret, {nm}", "chassis",
                parent=ch, out=(0, 0, 1), info={"Fixing": "4 nuts to spring seat"})
        c = (0, sy * S.Y_SPRING_F)
        z0 = S.Z_SPRING_TOP + 0.008
        lib.ring(f"turret_base_{sn}", (*c, z0), (*c, z0 + 0.005), 0.090, 0.055, mat=BLK, asm=t)
        # four legs converging on the top ring
        import math
        for k in range(4):
            a = math.pi / 4 + k * math.pi / 2
            p0 = (c[0] + 0.072 * math.cos(a), c[1] + 0.072 * math.sin(a), z0 + 0.004)
            p1 = (c[0] + 0.036 * math.cos(a), c[1] + 0.036 * math.sin(a), S.Z_SHOCK_TOP_F - 0.012)
            lib.tube(f"turret_leg_{sn}_{k}", [p0, p1], 0.008, seg=10, mat=BLK, asm=t)
        lib.ring(f"turret_top_{sn}", (*c, S.Z_SHOCK_TOP_F - 0.014), (*c, S.Z_SHOCK_TOP_F - 0.006),
                 0.046, 0.010, mat=BLK, asm=t)
        lib.bolt_circle(f"turret_nuts_{sn}", (*c, z0 + 0.005), (0, 0, 1), 0.074, 4, 0.008, 0.007,
                        mat="zinc", asm=t)

    # front bumper (IPC p.442) -----------------------------------------------
    b = Asm("bumper_front", "Front bumper", "chassis", out=(-1, 0, 0), info={
        "Material": "Steel channel section",
        "Fixing": "4 bolts to chassis side members",
    })
    x0, x1 = S.X_BUMPER_FRONT, S.X_CHASSIS_FRONT - 0.006
    lib.box("bumper_beam", x0, x1, -0.790, 0.790, 0.525, 0.655, mat=BLK, asm=b, bevel=0.010,
            bevel_seg=3)
    for sy in (-1, 1):
        lib.box(f"bumper_endcap_{sy}", x0 - 0.002, x1 + 0.002, sy * 0.790, sy * 0.812,
                0.521, 0.659, mat="plastic_black", asm=b, bevel=0.008, bevel_seg=3)
        lib.bolt_circle(f"bumper_bolts_{sy}", (x0, sy * S.Y_RAIL, 0.590), (-1, 0, 0), 0.040, 2,
                        0.011, 0.008, mat="zinc", asm=b, phase=1.5708)

    # fuel tank, side-mounted under the right-hand seat (IPC p.277, 279) ----------
    ft = Asm("fuel_tank", "Fuel tank", "chassis", out=(0, 1, -0.4), info={
        "Capacity": "54.5 litres",
        "Location": "Under right-hand seat, outboard of chassis side member",
    })
    tank = lib.box("tank_shell", 0.840, 1.460, 0.430, 0.790, 0.470, 0.650, mat="paint_chassis",
                   asm=ft, bevel=0.025, bevel_seg=4)
    lib.box("tank_seam", 0.832, 1.468, 0.422, 0.798, 0.556, 0.562, mat="paint_chassis", asm=ft,
            bevel=0.001)
    lib.cyl("tank_sender", (1.00, 0.61, 0.650), (1.00, 0.61, 0.664), 0.045, mat="zinc", asm=ft,
            edge=0.003)
    lib.tube("tank_filler_hose", [(1.36, 0.62, 0.650), (1.36, 0.62, 0.70), (1.60, 0.72, 0.84),
                                  (1.63, 0.80, 0.985), (1.63, 0.838, 1.000)], 0.026, fillet=0.06,
             mat="rubber_hose", asm=ft)
    for x in (0.93, 1.37):
        lib.box(f"tank_strap_{x}", x - 0.02, x + 0.02, 0.424, 0.796, 0.464, 0.468, mat="zinc",
                asm=ft, bevel=0.0)
