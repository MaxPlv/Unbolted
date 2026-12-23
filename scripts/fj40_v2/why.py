"""Scenes of the Land Cruiser FJ40's question Shorts, played on the stage of scripts/why.py.

Each function moves parts, camera and light on the narrator's words: s.t(line, "word").
Coordinates: metres, +X to the rear, -Y the car's left, +Z up; az 0 = camera behind the car, -90 = on its left,
90 = on its right, +-180 = in front. The words are in why_lines.py. The last line of each Short asks a new question:
the place of its answer gets a "?" and nothing more, the long video shows it.
"""
import math
from mathutils import Vector, Matrix, Quaternion
from defender.why import s_track, ease

AMBER, CYAN, RED = (1.0, 0.36, 0.02), (0.16, 0.62, 0.85), (1.0, 0.045, 0.02)
ICE = (0.80, 0.93, 1.0)                                     # what stands still
X_AX, Y_AX, Z_AX = (1, 0, 0), (0, 1, 0), (0, 0, 1)
R_W = 0.370
WHEELS = {"FL": (0.0, -0.705), "FR": (0.0, 0.705), "RL": (2.285, -0.705), "RR": (2.285, 0.705)}

SPLIT = {"needle": ("int_ip_speedo", ["int_ip_speedo_needle"]),
         "crown": ("ax_front_diff", ["ax_front_" + k for k in ("diffcase_body", "ring_gear", "ring_gear_bolts", "cross_shaft", "pinion_gear_a",
                                                               "pinion_gear_b", "side_gear_a", "side_gear_b")]),
         "pinion": ("ax_front_diff", ["ax_front_pinion_gear", "ax_front_pinion_flange"])}
for _c in ("FL", "FR"):
    SPLIT["dial_" + _c] = ("ax_freewheel_" + _c, [f"ax_{_c}_freewheel_dial"])
    SPLIT["clutch_" + _c] = ("ax_freewheel_" + _c, [f"ax_{_c}_freewheel_clutch"])
    SPLIT["bell_" + _c] = ("ax_halfshaft_" + _c, [f"ax_{_c}_birfield_outer"])
    SPLIT["cage_" + _c] = ("ax_halfshaft_" + _c, [f"ax_{_c}_birfield_cage", f"ax_{_c}_birfield_balls"])

BODY = ["body_bonnet", "body_wing_L", "body_wing_R", "body_bib", "body_tub", "body_windscreen", "body_door_L",
        "body_door_R", "body_hardtop_L", "body_hardtop_R", "body_roof", "body_rear_door_L", "body_rear_door_R",
        "body_spare_carrier", "wheel_spare", "bumper_front", "bumper_rear"]
CABIN = ["int_tunnel", "int_mat_F", "int_mat_R", "int_tank_cover", "int_seat_FL", "int_seat_FR", "int_dash",
         "int_instrument_panel", "int_steering_column", "int_steering_wheel", "int_pedals", "int_handbrake", "int_heater",
         "int_roll_bar", "int_belt_FL", "int_belt_FR", "int_jump_seat_L", "int_jump_seat_R", "int_mirror",
         "int_sun_visor_L", "int_sun_visor_R", "int_tools"]
UNDER_BONNET = ["eng_engine", "anc_radiator", "anc_cooling_hoses", "anc_heater_hoses", "anc_air_cleaner", "anc_battery",
                "anc_brake_servo", "anc_clutch_master", "anc_brake_pipes", "anc_fuel_lines", "anc_coil",
                "anc_voltage_regulator", "anc_horn", "anc_washer_bottle", "anc_wiper_motor", "anc_throttle_rod"]


def on_frame(x):
    """The time of a cut, a hair before a frame: a track that jumps from x - 0.01 to x is never caught half-way."""
    return math.ceil(x * 30) / 30 - 0.001


def curved(s, name, at, r, sg, t0, t1, turn, axis="Y", key=None, width=0.05, span=125, color=AMBER, head=26):
    """An arrow bent round an axle (Y) or a kingpin (Z); it turns with turn(t) and rides on a root node."""
    import bmesh
    bm, n = bmesh.new(), 40

    def q(a, rr, h):
        u, v = sg * rr * math.sin(math.radians(a)), rr * math.cos(math.radians(a))
        return bm.verts.new((u, h, v) if axis == "Y" else (-v, u, h))
    rows = [(-span / 2 + (span - head) * i / n) for i in range(n + 1)]
    lo = [[q(a, r - width / 2, -0.006), q(a, r + width / 2, -0.006), q(a, r + width / 2, 0.006), q(a, r - width / 2, 0.006)]
          for a in rows]
    for a, b in zip(lo, lo[1:]):
        for k in range(4):
            bm.faces.new((a[k], a[(k + 1) % 4], b[(k + 1) % 4], b[k]))
    bm.faces.new(lo[0])
    tri = [[q(rows[-1], r - width * 1.25, h), q(rows[-1], r + width * 1.25, h), q(rows[-1] + head, r, h)] for h in (-0.006, 0.006)]
    bm.faces.new(tri[0])
    bm.faces.new(tri[1])
    for k in range(3):
        bm.faces.new((tri[0][k], tri[0][(k + 1) % 3], tri[1][(k + 1) % 3], tri[1][k]))
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    ob = s.obj(name, bm, s.mark(color, 1.0))
    ob.visible_shadow = False

    def fn(tt):
        M = s.world_delta(key, tt) if key else s.gdelta(tt)
        return M @ Vector(at), M.to_quaternion() @ Quaternion(Y_AX if axis == "Y" else Z_AX, math.radians(turn(tt))), 1.0
    s.poses(ob, fn, t0, t1, fade=0.15)
    return ob


def brighten(s):
    """Chrome in a dark hall mirrors nothing but black: the hub caps and headlamps get a satin finish."""
    for c in WHEELS:
        for m in s.meshes("wheel_" + c + "_cap"):
            s.finish_of(m.name, 0.42, (0.62, 0.62, 0.64))


def wheels_roll(s, run, skip=()):
    """What turns with each wheel, for a car that has moved run(t) metres along X."""
    for c, (x, y) in WHEELS.items():
        keys = ["wheel_" + c]
        keys += ["ax_hub_" + c, "ax_freewheel_" + c] if c[0] == "F" else ["ax_drum_" + c, "ax_halfshaft_" + c]
        for k in keys:
            if k in s.nodes and k not in skip:
                s.spin(k, (x, y, R_W), Y_AX, lambda tt: math.degrees(run(tt) / R_W))


# ------------------------------------------------------------------------------------------------
def tank(s):
    """The petrol tank under the passenger seat: seat up, cover off, somebody on top of it, the filler, 1979."""
    from why_dummy import Dummy
    import bmesh
    t, end = s.t, s.dur
    brighten(s)
    HX, HY = 0.665, 0.785                                    # hinge line of the right-hand door

    # the door is already swinging in the first frame
    s.spin("body_door_R", (HX, HY, 0), Z_AX, s_track([(0, 46), (0.75, 78), (t(5, "car") - 0.2, 78), (t(5, "wheel") + 0.3, 0),
                                                      (end - 0.8, 0), (end, 46)]))
    roof = [(0.15, 0), (0.8, 1.0), (1.2, 2.0), (t(3) - 0.2, 2.0), (t(3) + 0.3, 1.0), (t(5) - 0.1, 1.0), (t(5) + 0.5, 1.0), (end - 1.0, 1.0),
            (end - 0.35, 0)]
    s.xray("roof", ["body_roof", "body_hardtop_R", "body_hardtop_L"], roof, k=0.8)
    # the seat jumps off its box
    up = t(0, "hiding") - 0.1
    sit = t(2, "cab") - 0.15                                 # it is back before somebody sits down on it
    for a, b, v, e in ((up, up + 0.55, 0.40, "back"), (sit - 0.45, sit, -0.40, "smoother")):
        s.slide("int_seat_FR", a, b, (0, 0, v), e)
    s.glow("seat", ["int_seat_FR"], [(0, 0.8), (t(0, end=True), 0.8), (t(1) + 0.15, 0), (end - 0.6, 0), (end, 0.8)], power=0.9)
    # ... and the lid off the box
    off = t(1, "not") - 0.05
    s.slide("int_tank_cover", off, off + 0.55, (0, 0.95, 0.10), "smoother")
    box = t(4, "moved") + 0.45                               # the seat keeps its box when the tank has gone
    s.hide(["int_tank_cover"], off + 0.50, box)
    s.xray("lid", ["int_tank_cover"], [(off + 0.1, 0), (off + 0.45, 2.0), (box, 2.0), (box + 0.4, 0), (t(5) - 0.05, 0), (t(5) + 0.5, 1.0),
                                       (end - 1.0, 1.0), (end - 0.35, 0)], k=0.7)
    s.slide("int_tank_cover", box - 0.20, box - 0.18, (0, -0.95, -0.10), "linear")
    fu = t(1, "fuel")
    s.paint("tank", ["fuel_tank"], [(fu - 0.35, 0), (fu + 0.15, 1), (t(5) + 0.1, 1), (t(5) + 0.6, 0)], (0.62, 0.030, 0.012), rough=0.40, low=0.85)
    s.glow("tankglow", ["fuel_tank"], [(fu - 0.3, 0), (fu + 0.1, 1.0), (fu + 0.8, 0.35), (t(4, "tank"), 0.35), (t(4, "tank") + 0.2, 1.0),
                                       (t(5), 0.6), (t(5) + 0.4, 0)], color=RED, power=0.8)
    s.tag("FUEL TANK", fu - 0.05, t(2) + 0.2, (1.25, 0.62, 0.89), key="fuel_tank", side="left", dy=-230)
    s.stamp("62 LITRES", t(2) - 0.02, t(2, "inside") + 0.05, "amber", "16 US GALLONS")
    d = Dummy(s, "rider", (1.31, 0.39, 1.075), (-1, 0, 0), foot=0.745, belt="chest", recline=10, reach=0.50, splay=0.11, side=-1)
    d.play(sit + 0.10, t(4) + 0.15, leave=2.0)
    s.arrow("under", (1.25, 1.18, 0.78), (1.25, 0.74, 0.78), t(2, "right") - 0.05, t(3) + 0.1, width=0.11, color=AMBER, up=(0, 0.2, 1))

    # the filler: from outside, through the side of the body, into the tank
    cap = t(3, "cap")
    s.xray("side", ["body_tub"], [(t(3, "pipe") - 0.35, 0), (t(3, "pipe") + 0.05, 1.0), (t(4) + 0.1, 1.0), (t(5) + 0.1, 1.0), (end - 1.0, 1.0),
                                  (end - 0.35, 0)], k=0.8)
    s.xray("wheelRR", ["wheel_RR"], [(t(4) - 0.1, 0), (t(4) + 0.4, 1.0), (end - 1.0, 1.0), (end - 0.35, 0)])
    s.paint("filler", ["mesh:filler_cap"], [(cap - 0.35, 0), (cap - 0.05, 1), (t(4), 1), (t(4) + 0.4, 0)], (0.62, 0.030, 0.012), rough=0.35)
    s.tag("FILLER CAP", cap - 0.1, t(3, "pipe") - 0.1, (1.64, 0.82, 1.02), side="right", dy=-200)
    s.flow("petrol", [(1.80, 1.02, 1.17), (1.65, 0.83, 1.08), (1.585, 0.735, 1.02), (1.50, 0.665, 0.975), (1.40, 0.58, 0.945),
                      (1.15, 0.44, 0.935)], t(3, "pipe") - 0.1, t(4) + 0.1, n=6, size=0.062, speed=0.60, color=AMBER, up=(0, 0.8, 0.6),
           strength=1.0)

    # 1979: down through the floor, between the rails
    go = t(4, "moved") - 0.05
    s.xray("leave", ["anc_exhaust", "fuel_tank_filler", "int_belt_FR", "trn_propshaft_R"], [(t(4) - 0.1, 0), (t(4) + 0.3, 2.0), (t(5) + 0.2, 2.0), (t(5) + 0.7, 0)])
    s.slide("fuel_tank", go, go + 0.85, (0.42, -0.45, -0.300))
    s.slide("fuel_tank", t(5) + 0.10, t(5) + 0.12, (-0.42, 0.45, 0.300), "linear")
    s.hide(["fuel_tank"], t(5) + 0.10, end - 0.9)
    s.xray("rail", ["chassis"], [(t(4) - 0.1, 0), (t(4) + 0.4, 1.0), (t(5) + 0.4, 0.6), (end - 1.0, 0.6), (end - 0.35, 0)])
    s.arrow("down", (1.60, 0.90, 1.10), (1.60, 0.90, 0.74), go - 0.1, t(5) - 0.05, width=0.12, color=AMBER, up=(0.3, 1, 0))
    line = bmesh.new()                                       # the floor of the cab, drawn as a line
    bmesh.ops.create_cube(line, size=1.0)
    line = s.obj("floorline", line, s.mark((0.9, 0.9, 0.9), 1.0))
    line.visible_shadow = False
    s.poses(line, lambda tt: (Vector((1.62, 0.79, 0.657)), Quaternion(), (1.75 * ease(tt, t(4, "tank") - 0.1, 0.35) + 0.001, 0.012, 0.016)),
            t(4, "tank") - 0.1, t(5), fade=0.12)
    s.tag("FLOOR", t(4, "under") - 0.1, t(5) - 0.1, (1.27, 0.80, 0.657), side="right", dy=190)
    s.stamp("1979", t(4) + 0.10, go + 0.1, "amber", "NEW BODY")

    # the next question: four brakes at the wheels, and somewhere there is one more
    seat_back = t(5) + 0.1
    brakes = ["ax_disc_FL", "ax_disc_FR", "ax_caliper_FL", "ax_caliper_FR", "ax_drum_RL", "ax_drum_RR"]
    q = t(5, "brake")
    s.xray("all", [k for k in BODY if k not in ("body_tub", "body_roof", "body_hardtop_L", "body_hardtop_R")] + UNDER_BONNET
           + [k for k in CABIN if k not in ("int_tank_cover", "int_belt_FR")],
           [(t(5) - 0.05, 0), (t(5) + 0.5, 1.0), (end - 1.0, 1.0), (end - 0.35, 0)], k=0.7)
    s.xray("tyres", ["wheel_FL", "wheel_FR", "wheel_RL"], [(t(5), 0), (t(5) + 0.5, 1.0), (end - 1.0, 1.0), (end - 0.35, 0)], k=0.8)
    s.glow("four", brakes, [(q - 0.2, 0), (q + 0.1, 1.3), (end - 1.3, 1.3), (end - 1.0, 0)], power=1.8)
    s.tag("4 WHEEL BRAKES", q - 0.05, t(5, "wheel") + 0.30, (0, 0.74, 0.40), side="left", dy=200)
    s.xray("gear", ["trn_transfer", "trn_gearbox", "trn_propshaft_F"],
           [(t(5), 0), (t(5) + 0.4, 1.6), (end - 1.0, 1.6), (end - 0.35, 0)])
    s.tag("?", t(5, "can") - 0.1, end - 0.5, (1.30, 0.0, 0.55), side="query")
    s.tag("5TH BRAKE", t(5, "can") - 0.1, end - 0.5, (1.30, 0.0, 0.55), side="right", dy=108)

    s.sfx("release", 0.05, size=0.5)
    s.sfx("whoosh", up, up + 0.5, size=0.7)
    s.sfx("whoosh", off, off + 0.5, size=0.7)
    s.sfx("land", fu, size=0.8)
    s.sfx("return", sit - 0.4, sit, size=0.6)
    s.sfx("land", sit + 0.38, size=0.6)
    s.sfx("release", cap, size=0.5)
    s.sfx("whoosh", t(3, "pipe"), t(3, "seat"), size=0.6)
    s.sfx("whoosh", go, go + 0.8, size=0.9)
    s.sfx("land", go + 0.85, size=0.9)
    for i in range(4):
        s.sfx("ratchet", q + 0.10 * i, size=0.4)
    s.sfx("sub", t(5, "can") - 0.1, t(5, "can") + 0.4, size=0.6)

    s.light = [(0, 0.45), (t(1), 0.35), (t(4), 0.35), (t(5) + 0.5, 0.22), (end - 1.0, 0.22), (end, 0.45)]
    s.cam(0.0, 133, 15, 7.2, (1.00, 0, 1.12))
    s.cam(0.9, 110, 18, 4.2, (1.28, 0.30, 1.28))
    s.cam(t(0, end=True), 100, 20, 3.5, (1.28, 0.36, 1.32))
    s.cam(fu + 0.2, 98, 26, 2.2, (1.28, 0.45, 0.93))
    s.cam(t(1, end=True), 96, 25, 2.1, (1.28, 0.45, 0.93))
    s.cam(sit + 0.3, 101, 12, 3.5, (1.28, 0.40, 1.08))
    s.cam(t(2, end=True), 97, 11, 3.3, (1.28, 0.40, 1.05))
    s.cam(cap + 0.05, 62, 17, 2.1, (1.55, 0.70, 0.98))
    s.cam(t(3, "pipe"), 84, 34, 1.85, (1.42, 0.62, 0.93))
    s.cam(t(3, end=True), 92, 37, 1.95, (1.36, 0.56, 0.90))
    s.cam(go, 70, 8, 4.2, (1.62, 0.10, 0.80))
    s.cam(t(4, end=True), 76, 3, 3.6, (1.66, 0.10, 0.70))
    s.cam(q + 0.15, 128, 30, 8.2, (1.10, 0, 0.80), y=0.43)
    s.cam(t(5, "can"), 141, 34, 7.8, (1.10, 0, 0.75), y=0.43)
    s.cam(end - 1.0, 146, 34, 7.4, (1.10, 0, 0.75), y=0.43)
    s.cam(end, 133, 15, 7.2, (1.00, 0, 1.12))


# ------------------------------------------------------------------------------------------------
def fit_brackets():
    """The rests for the folded windscreen as they are on cars from 1975 on (photos: ih8mud attachments 1438146, 1472073,
    785840): a wide stamped bracket with two windows, low in front, a thick rubber block on its high rear end. They stand
    where the top bar of the folded frame comes down. The model, and the long video made from it, have thin wire arches."""
    import bpy
    import bmesh
    ZT, TH, W = 1.2355, 0.0035, 0.033                         # underside of the frame, sheet, half width
    for k, y0 in ((0, -0.36), (1, 0.36)):
        zb = lambda x: 1.1727 + (x - 0.09) * 0.053  # noqa: E731
        seat = ZT - 0.020
        low = zb(0.0) + 0.034
        line = [(0.078, zb(0.078) + 0.002, 0), (0.101, zb(0.101) + 0.002, 0), (0.1035, zb(0.10) + 0.006, 0), (0.1035, seat - 0.005, 0),
                (0.100, seat, 0), (0.066, seat, 0), (0.060, seat - 0.003, 1), (0.046, low + 0.004, 1), (0.038, low, 0), (0.026, low, 0),
                (0.012, low, 1), (-0.004, low, 1), (-0.011, low - 0.005, 1), (-0.013, low - 0.013, 0), (-0.013, zb(-0.013) + 0.006, 0),
                (-0.010, zb(-0.01) + 0.002, 0), (0.012, zb(0.012) + 0.002, 0)]       # x, z, "a window starts here"
        bm = bmesh.new()
        ys = (-W, -0.017, 0.017, W)
        rows = [[bm.verts.new((x, y0 + y, z)) for y in ys] for x, z, _ in line]
        for i in range(len(line) - 1):
            for j in range(3):
                if j == 1 and line[i][2] and line[i + 1][2]:
                    continue
                bm.faces.new((rows[i][j], rows[i][j + 1], rows[i + 1][j + 1], rows[i + 1][j]))
        bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
        g = bmesh.ops.solidify(bm, geom=list(bm.faces), thickness=-TH)
        del g
        pad = bmesh.new()
        v = bmesh.ops.create_cube(pad, size=1.0)["verts"]
        bmesh.ops.transform(pad, matrix=Matrix.Translation((0.083, y0, ZT - 0.0115)) @ Matrix.Diagonal((0.042, 0.078, 0.022, 1)), verts=v)
        bmesh.ops.bevel(pad, geom=list(pad.edges), offset=0.004, segments=3, profile=0.6, affect="EDGES")
        for n, b in ((f"screen_rest_{k}", bm), (f"screen_rest_pad_{k}", pad)):
            ob = bpy.data.objects[n]
            me = bpy.data.meshes.new(n + "_why")
            b.transform(ob.matrix_world.inverted())
            b.to_mesh(me)
            b.free()
            for m in ob.data.materials:
                me.materials.append(m)
            ob.data = me


def hoops(s):
    """Two brackets on the bonnet: the roof goes, the windscreen folds down on them; the jeep's trick; what is the roof made of?"""
    t, end = s.t, s.dur
    brighten(s)
    fit_brackets()
    P = (0.611, 0, 1.230)
    rests = [f"mesh:screen_rest_{k}" for k in (0, 1)]          # red steel; the rubber stays black
    lift = t(2) - 0.05
    fold = t(2, "whole") - 0.05
    down = t(2, "glass") + 0.10                              # it touches
    cutj = on_frame(t(4) - 0.08)                             # a cut to the jeep's trick: olive, bare, the screen up ...
    fold2, down2 = t(4, "screen") - 0.05, t(4, "down") + 0.22  # ... and down on the word
    cutk = on_frame(t(5) - 0.08)                             # a cut back to the blue car; its roof comes down alone
    # the screen: a small bounce as it lands
    ang = s_track([(0, 0), (fold, 0), (down - 0.12, 88), (down, 103), (down + 0.10, 101.2), (down + 0.24, 103), (cutj - 0.01, 103), (cutj, 0), (fold2, 0),
                   (down2 - 0.10, 90), (down2, 103), (cutk - 0.01, 103), (cutk, 0), (end, 0)])
    tuck = s_track([(0, 0), (lift + 0.2, 0), (fold + 0.2, 92), (cutk - 0.01, 92), (cutk, 0), (end, 0)])
    for k in ("int_sun_visor_L", "int_sun_visor_R"):         # the sun visors fold against the glass first
        s.spin(k, (0.780, 0, 1.742), Y_AX, tuck)
    for k in ("body_windscreen", "int_mirror", "int_sun_visor_L", "int_sun_visor_R"):
        s.spin(k, P, Y_AX, lambda tt: -ang(tt))
    # the leaves screwed to the cowl do not fold
    s.slide("body_roof", lift, lift + 0.75, (0, 0, 1.15))
    s.slide("body_roof", lift + 0.60, lift + 1.30, (0.4, 0, 2.2))
    rb = cutk
    s.slide("body_roof", rb, rb + 0.75, (-0.4, 0, -2.92))
    s.slide("body_roof", end - 0.85, end - 0.15, (0, 0, -0.43))
    s.hide(["body_roof"], lift + 1.30, rb)

    s.glow("rests", rests, [(0, 1.0), (t(1, "windscreen"), 1.0), (t(2), 0.25), (t(3) - 0.2, 0.3), (t(3, "brackets"), 1.0), (t(4), 0.8), (t(4) + 0.5, 0),
                            (end - 0.4, 0), (end, 1.0)], color=RED, power=0.30)
    s.paint("restp", rests, [(0, 1), (end, 1)], (0.62, 0.012, 0.004), rough=0.4, low=0.9)
    for k, y in enumerate((-0.36, 0.36)):                    # in the first frame the arrows tell where to look
        s.arrow(f"look{k}", (0.06, y, 1.38), (0.06, y, 1.27), -0.5, t(0, "bonnet") + 0.15, width=0.045, color=AMBER, up=(0.35, 1, 0))
    s.glow("screen", ["mesh:screen_frame", "mesh:screen_pillar_L", "mesh:screen_pillar_R"],
           [(t(1, "windscreen") - 0.25, 0), (t(1, "windscreen"), 1.0), (t(2), 0.5), (t(2, "whole"), 0.55), (down, 0.5), (t(3) + 0.2, 0.12),
            (t(4), 0.12), (t(4, "lower") - 0.1, 0.3), (t(5), 0)], power=0.8)
    s.tag("WINDSCREEN", t(1, "windscreen") - 0.15, t(2) + 0.05, (0.72, -0.2, 1.74), side="left", dy=-190)
    curved(s, "fold", (0.611, -0.88, 1.230), 0.62, -1, fold + 0.0, down - 0.14, lambda tt: -0.55 * ang(tt) + 22, width=0.06, span=80)

    # the landing seen at the height of the bonnet: pads, and daylight between frame and bonnet
    s.tag("RUBBER PAD", t(3, "hold") - 0.15, t(3, "so") - 0.05, (0.07, -0.36, 1.226), side="right", dy=-230)
    s.tag("GAP", t(3, "never") - 0.10, cutj - 0.06, (0.06, -0.20, 1.222), side="right", dy=230)

    # the jeep's trick: olive paint, nothing tall, screen up in a tall crate; the screen folds, the lid comes down
    import bpy
    army = [f"mesh:{o.name}" for o in bpy.data.objects if o.type == "MESH" and "screen_rest" not in o.name and o.data.materials
            and o.data.materials[0] and o.data.materials[0].name.startswith("paint_body")]
    s.paint("army", army, [(cutj - 0.01, 0), (cutj, 1), (cutk - 0.01, 1), (cutk, 0)], (0.060, 0.068, 0.026), rough=0.75, low=0.9)
    s.xray("badge", ["body_bib_badge"], [(cutj - 0.01, 0), (cutj, 2), (cutk - 0.01, 2), (cutk, 0)])
    tall = ["body_hardtop_L", "body_hardtop_R", "body_door_L", "body_door_R", "int_roll_bar", "int_seat_FL", "int_seat_FR",
            "int_belt_FL", "int_belt_FR", "body_rear_door_L", "body_rear_door_R", "wheel_spare", "body_spare_carrier"]
    s.hide(tall, cutj, cutk)
    crate(s, cutj - 0.034, cutk, s_track([(0, 1.86), (down2 - 0.05, 1.86), (t(4, "lower") + 0.15, 1.43), (end, 1.43)]))
    s.stamp("IDEA FROM", cutj + 0.05, t(4, "down"), "amber", "1940s ARMY JEEPS")
    s.stamp("LOWER", t(4, "lower") - 0.1, cutk - 0.20, "amber", "AND EASIER TO SHIP")

    # the next question hangs over the car
    r0 = t(5, "roof") - 0.15
    s.glow("roofq", ["body_roof"], [(r0 - 0.2, 0), (r0 + 0.2, 0.7), (end - 1.0, 0.7), (end - 0.4, 0)], power=0.6)
    s.drift("body_roof", lambda tt: (0, 0, 0.05 * math.sin(2 * math.pi * (tt - rb) / 1.6) * ease(tt, rb + 0.6, 0.4) * (1 - ease(tt, end - 1.2, 0.3))))
    s.tag("?", t(5, "roof") + 0.45, t(5, "full") - 0.12, (1.30, 0, 1.93), key="body_roof", side="query")

    s.sfx("sub", 0.02, 0.4, size=0.5)
    s.sfx("release", t(1, "windscreen") - 0.1, size=0.5)
    s.sfx("whoosh", lift, lift + 0.9, size=0.9)
    s.sfx("whoosh", fold, down, size=0.8)
    s.sfx("land", down, size=1.0)
    s.sfx("release", t(3, "never"), size=0.5)
    s.sfx("whoosh", cutj - 0.1, cutj + 0.5, size=0.7)
    s.sfx("whoosh", fold2, down2, size=0.7)
    s.sfx("land", down2, size=0.8)
    s.sfx("ratchet", t(4, "wartime"), size=0.5)
    s.sfx("land", t(4, "lower") + 0.05, size=0.8)
    s.sfx("return", cutk, cutk + 0.75, size=0.8)
    s.sfx("sub", t(5, "steel") - 0.3, t(5, "steel") + 0.2, size=0.6)
    s.sfx("land", end - 0.15, size=0.6)

    s.light = [(0, 0.45), (t(3), 0.4), (t(4), 0.45), (t(5), 0.4), (end, 0.45)]
    s.cam(0.0, -150, 27, 4.3, (0.34, 0, 1.20))
    s.cam(0.9, -150, 24, 2.25, (0.06, -0.04, 1.23))
    s.cam(t(0, end=True), -142, 20, 1.15, (0.05, -0.30, 1.22))
    s.cam(t(1, "windscreen"), -140, 20, 3.8, (0.45, 0, 1.38))
    s.cam(lift + 0.5, -132, 15, 6.2, (0.85, 0, 1.42))
    s.cam(down, -116, 14, 4.6, (0.45, 0, 1.28))
    s.cam(t(3, "hold"), -156, 5, 0.95, (0.07, -0.31, 1.225))
    s.cam(t(3, "never"), -166, -2.6, 0.86, (0.07, -0.27, 1.212))
    s.cam(cutj - 0.02, -169, -3.2, 0.82, (0.07, -0.26, 1.212))
    s.cam(cutj, -128, 17, 8.6, (1.20, 0, 1.12), cut=True)
    s.cam(cutk - 0.02, -136, 17, 8.4, (1.20, 0, 1.10))
    s.cam(cutk, -139, 11, 9.4, (1.15, 0, 1.45), y=0.52, cut=True)
    s.cam(end - 1.0, -147, 9, 9.0, (1.15, 0, 1.45), y=0.52)
    s.cam(end, -150, 27, 4.3, (0.34, 0, 1.20))


def crate(s, t0, t1, top, x0=-0.80, x1=3.14, y=0.92):
    """The edges of a shipping crate round the car; its lid comes down with top(t)."""
    import bmesh
    wood = s.mark(AMBER, 0.9)
    w = 0.030

    def bar(name, size, at):
        bm = bmesh.new()
        bmesh.ops.create_cube(bm, size=1.0)
        ob = s.obj(name, bm, wood)
        ob.visible_shadow = False
        s.poses(ob, lambda tt: (Vector(at(tt)), Quaternion(), size(tt)), t0, t1, fade=0.02)
    xm, L = (x0 + x1) / 2, x1 - x0
    for i, sy in enumerate((-1, 1)):
        bar(f"crate_lo{i}", lambda tt: (L, w, w), lambda tt, sy=sy: (xm, sy * y, w / 2 + 0.002))
        bar(f"crate_hi{i}", lambda tt: (L, w, w), lambda tt, sy=sy: (xm, sy * y, top(tt)))
        for j, x in enumerate((x0, x1)):
            bar(f"crate_up{i}{j}", lambda tt: (w, w, max(0.05, top(tt) - w)), lambda tt, sy=sy, x=x: (x, sy * y, top(tt) / 2 + 0.002))
    for j, x in enumerate((x0, x1)):
        bar(f"crate_xl{j}", lambda tt: (w, 2 * y, w), lambda tt, x=x: (x, 0, w / 2 + 0.002))
        bar(f"crate_xh{j}", lambda tt: (w, 2 * y, w), lambda tt, x=x: (x, 0, top(tt)))


# ------------------------------------------------------------------------------------------------
def mud(s, t0, t1):
    """A puddle of mud ahead of the car."""
    import bmesh
    bm = bmesh.new()
    for cx, cy, rx, ry, ph in ((-1.85, -0.15, 0.80, 1.05, 0.4), (-1.15, 1.15, 0.26, 0.30, 1.9), (-2.75, -1.25, 0.28, 0.22, 3.0)):
        rim = []
        for i in range(72):
            a = 2 * math.pi * i / 72
            k = 1 + 0.11 * math.sin(3 * a + ph) + 0.07 * math.sin(5 * a + 2 * ph) + 0.03 * math.sin(11 * a)
            rim.append((cx + rx * k * math.cos(a), cy + ry * k * math.sin(a)))
        lo = [bm.verts.new((x, y, 0.001)) for x, y in rim]
        hi = [bm.verts.new((cx + (x - cx) * 0.96, cy + (y - cy) * 0.96, 0.014)) for x, y in rim]
        bm.faces.new(hi)
        for i in range(72):
            bm.faces.new((lo[i], lo[(i + 1) % 72], hi[(i + 1) % 72], hi[i]))
    ob = s.obj("mud", bm, s.mat("mud", (0.060, 0.030, 0.012), 0.22))
    s.poses(ob, lambda tt: (Vector(), Quaternion(), 1.0), t0, t1, fade=0.01)


def hubs(s):
    """The dial of the free-wheel hub: FREE, and the front shafts stand still; LOCK, both of them; and what moves the needle of the other dial?"""
    t, end = s.t, s.dur
    brighten(s)
    free = t(1, "turn")
    cut3 = on_frame(t(3) - 0.04)                                      # cuts: the car is back where it was, at rest
    cut4 = on_frame(t(4) - 0.04)
    cut5 = on_frame(t(5) - 0.04)
    back = on_frame(end - 0.50)
    run = s_track([(0, 0), (t(2) - 0.35, 0), (t(2) + 0.5, -0.30), (t(2, end=True), -2.30), (cut3, -2.45), (end, -2.45)])
    dx = lambda tt: run(tt) if tt < cut3 else 0.0  # noqa: E731
    s.all_move(lambda tt: (dx(tt), 0, 0))
    # line 4: the engine pulls; propshaft and crown wheel turn, and all of it goes to the shaft of the forgotten side
    slip = s_track([(0, 0), (cut4 + 0.25, 0), (t(4, "one"), -200), (t(4, end=True) + 0.1, -1150), (end, -1150)])
    sl = lambda tt: slip(tt) if cut4 <= tt < cut5 else 0.0  # noqa: E731
    s.spin("ax_halfshaft_FR", (0, 0, R_W), Y_AX, sl)
    s.spin("crown", (0, 0, R_W), Y_AX, lambda tt: sl(tt) / 2)
    s.spin("pinion", (0, 0.13, 0.3725), X_AX, lambda tt: -sl(tt) / 2 * 4.11)
    s.spin("trn_propshaft_F", (0.372, 0.13, 0.381), (0.613, 0, 0.119), lambda tt: -sl(tt) / 2 * 4.11)   # the crown wheel is on the right of the pinion
    for c, (x, y) in WHEELS.items():
        keys = ["wheel_" + c] + (["ax_hub_" + c, "ax_freewheel_" + c] if c[0] == "F" else ["ax_drum_" + c, "ax_halfshaft_" + c])
        for k in keys:
            s.spin(k, (x, y, R_W), Y_AX, (lambda tt: math.degrees(dx(tt) / R_W)) if c[0] == "F"
                   else (lambda tt: math.degrees(dx(tt) / R_W) + sl(tt) / 2))        # in mud the rear wheels spin as well
    # the dial: LOCK to FREE, later back on both sides, then one is forgotten
    cut3a = on_frame(t(3, "turn") - 0.14)                              # from the mud to the first dial ...
    cut3b = on_frame(t(3, "dials") - 0.05)                             # ... and round to the other side of the car
    lock, lock_r = cut3a + 0.08, cut3b + 0.08
    for c, sg in (("FL", 1), ("FR", -1)):
        at = lock if c == "FL" else lock_r
        tr = [(0, 0), (free, 0), (free + 0.45, 90), (at, 90), (at + 0.40, 0)]
        tr += [(cut4 - 0.01, 0), (cut4, 90), (cut5 - 0.01, 90), (cut5, 0)] if c == "FR" else []
        s.spin("dial_" + c, (0, WHEELS[c][1], R_W), Y_AX, s_track(tr + [(end, 0)]))
        s.paint("dialp_" + c, ["dial_" + c], [(0, 1), (end, 1)], (0.80, 0.030, 0.010), rough=0.35)
    off = t(1, "lets")
    s.slide("clutch_FL", off - 0.05, off + 0.35, (0, -0.016, 0))
    s.slide("clutch_FL", cut3, cut3 + 0.02, (0, 0.016, 0))

    # line 1, second half: the wheel comes off its shaft as the words say it
    s.slide("wheel_FL", off - 0.10, off + 0.55, (0, -0.52, 0), "back")
    s.slide("ax_freewheel_FL", off - 0.10, off + 0.55, (0, -0.52, 0), "back")
    for k in ("wheel_FL", "ax_freewheel_FL"):
        s.slide(k, t(2) - 0.30, t(2) + 0.15, (0, 0.52, 0))
    shafts = ["ax_halfshaft_FL", "ax_halfshaft_FR", "ax_front_diff", "crown", "pinion", "trn_propshaft_F"]
    still = [(t(2, "shafts") - 0.2, 0), (t(2, "shafts") + 0.1, 1.0), (cut3 - 0.01, 1.0), (cut3, 0)]
    s.glow("shaftL", ["ax_halfshaft_FL"], [(off - 0.1, 0), (off + 0.2, 1.0), (cut3 - 0.01, 1.0), (cut3, 0)], color=ICE, power=3.0)
    s.glow("drive", ["ax_front_diff", "crown", "pinion", "trn_propshaft_F", "ax_halfshaft_FR"], still, color=ICE, power=3.0)
    s.paint("slips", ["ax_halfshaft_FR", "crown", "pinion", "trn_propshaft_F"], [(cut4 - 0.01, 0), (cut4, 1), (cut5 - 0.01, 1), (cut5, 0)], (0.75, 0.03, 0.01), rough=0.35, low=0.35)
    off5 = cut5 - 0.01
    g2 = [(t(2) - 0.5, 0), (t(2) + 0.1, 1.0), (t(2, "shafts"), 1.0), (t(2, "stand"), 1.5), (cut3 - 0.01, 1.5), (cut3, 0), (cut4 - 0.01, 0), (cut4, 1.3), (off5, 1.3)]
    dash = ["int_instrument_panel", "int_dash", "int_steering_column", "int_steering_wheel"]
    front = ["int_seat_FL", "int_seat_FR", "int_belt_FL", "int_belt_FR", "int_roll_bar"]        # between the camera and the gauges
    s.xray("body", [k for k in BODY + CABIN + UNDER_BONNET + ["fuel_tank", "anc_exhaust"] if k not in dash + front], g2 + [(cut5, 1.4)] + [(back - 0.01, 1.4), (back, 0)], k=0.7)
    s.xray("dash", dash, g2 + [(cut5, 0)], k=0.7)
    s.xray("front_row", front, g2 + [(cut5, 2.0), (back - 0.01, 2.0), (back, 0)], k=0.7)
    s.xray("frame", ["chassis", "trn_gearbox", "trn_transfer", "ax_spring_FL", "ax_spring_FR", "ax_shock_FL", "ax_shock_FR", "ax_steering_box",
                     "ax_steering_shaft", "ax_drag_link", "ax_relay_rod", "ax_centre_arm", "ax_steering_damper"],
           [(t(2) - 0.5, 0), (t(2) + 0.1, 1.2), (cut3 - 0.01, 1.2), (cut3, 0), (cut4 - 0.01, 0), (cut4, 1.5), (cut5 - 0.01, 1.5), (cut5, 0)], k=0.7)
    s.xray("axle", ["ax_front_axle"], [(off - 0.2, 0), (off + 0.2, 1.0), (cut3 - 0.01, 1.0), (cut3, 0), (cut4 - 0.01, 0), (cut4, 1.0), (cut5 - 0.01, 1.0),
                                       (cut5, 0)], skip=shafts + ["ax_freewheel_FL", "ax_freewheel_FR"], k=0.9)
    s.xray("front", ["wheel_FL", "wheel_FR"], [(cut4 - 0.01, 0), (cut4, 0.55), (cut5 - 0.01, 0.55), (cut5, 0)], k=0.9)

    # names
    s.tag("DIAL", 0.35, t(1) + 0.1, (0, -0.83, R_W), side="right", dy=-330)
    s.stamp("FREE", free + 0.20, off + 0.1, "amber", "FRONT WHEEL DISCONNECTED")
    s.tag("AXLE SHAFT", off + 0.30, t(2) - 0.1, (0, -0.785, R_W), side="left", dy=260)
    s.tag("STANDS STILL", t(2, "stand") - 0.1, t(2, "less") + 0.1, (0.45, 0.13, 0.40), key="trn_propshaft_F", side="left", dy=-380)
    for c in ("FL", "RL"):
        x, y = WHEELS[c]
        curved(s, "roll_" + c, (x, y - 0.14, R_W), 0.47, -1, t(2) - 0.1, cut3 - 0.02, lambda tt: 0.16 * math.degrees(dx(tt) / R_W) + 34, width=0.04)
    # the mud ahead, the door opens, then both dials
    mud(s, cut3 - 0.034, cut3a - 0.01)
    s.tag("MUD", cut3 + 0.10, cut3a - 0.05, (-1.85, -0.25, 0.10), side="word")
    s.spin("body_door_L", (0.665, -0.785, 0), Z_AX, s_track([(0, 0), (t(3, "mud") - 0.05, 0), (t(3, "get") + 0.05, -66), (cut3b, -66), (cut3b + 0.02, 0), (end, 0)]))
    s.tag("LEFT WHEEL", cut3a + 0.02, cut3b - 0.03, (0, -0.83, R_W), side="right", dy=-330)
    s.tag("RIGHT WHEEL", cut3b, cut4 - 0.10, (0, 0.83, R_W), side="left", dy=-330)
    s.stamp("LOCK", t(3, "lock") - 0.15, cut4 - 0.20, "amber", "BOTH SIDES")
    # one forgotten
    s.tag("LOCK", cut4 + 0.15, cut5 - 0.06, (0, -0.83, R_W), side="right", dy=-250)
    s.tag("FREE", cut4 + 0.35, cut5 - 0.06, (0, 0.83, R_W), side="left", dy=-250)
    curved(s, "spins", (0, 0.40, R_W), 0.25, -1, t(4, "just"), cut5 - 0.03, lambda tt: -230 * (tt - cut4), width=0.065, span=270, head=40, color=RED)
    s.stamp("NO PULL", t(4, "neither") - 0.1, cut5 - 0.20, "red", "THE FREE SHAFT JUST SPINS")
    # the next question: the other dial of the car, and its needle moves
    wake = t(5, "needle") - 0.1
    s.spin("needle", (0.7285, -0.196, 1.122), X_AX, s_track([(0, 0), (wake, 0), (wake + 0.9, -120), (t(5, "what"), -95), (t(5, "full"), -135), (end - 0.5, -100), (end, 0)]))
    s.paint("needlep", ["needle"], [(cut5 - 0.01, 0), (cut5, 1), (end, 1)], (0.95, 0.10, 0.01), rough=0.4, low=0.95)
    s.glow("needleg", ["needle"], [(cut5 - 0.01, 0), (cut5, 1.0), (end - 0.5, 1.0), (end, 0)], color=AMBER, power=1.5)
    s.tag("?", t(5, "what") - 0.1, back - 0.06, (0.73, -0.272, 1.078), side="query")
    s.labels["tease_end"] = back
    s.xray("lens", ["mesh:int_ip_speedo_glass", "mesh:int_ip_combo_glass"], [(cut5 - 0.01, 0), (cut5, 2.0), (back - 0.01, 2.0), (back, 0)])

    s.sfx("sub", 0.02, 0.4, size=0.4)
    s.sfx("ratchet", free, size=0.8)
    s.sfx("ratchet", free + 0.3, size=0.6)
    s.sfx("whoosh", off - 0.1, off + 0.5, size=0.9)
    s.sfx("return", t(2) - 0.3, t(2) + 0.15, size=0.6)
    s.sfx("whoosh", t(2), t(2, "wheel") + 0.8, size=0.5)
    s.sfx("sub", t(2, "stand") - 0.1, t(2, "stand") + 0.3, size=0.6)
    s.sfx("ratchet", lock, size=0.8)
    s.sfx("ratchet", lock_r, size=0.8)
    s.sfx("land", t(3, "lock"), size=0.8)
    s.sfx("whoosh", t(4, "just"), cut5, size=0.9)
    s.sfx("land", t(4, "neither"), size=0.8)
    s.sfx("whoosh", cut5, cut5 + 0.7, size=0.6)
    s.sfx("ratchet", wake, size=0.5)
    s.sfx("sub", t(5, "what"), t(5, "what") + 0.4, size=0.6)

    s.light = [(0, 0.45), (off, 0.35), (t(2), 0.25), (cut3 - 0.01, 0.25), (cut3, 0.45), (cut4 - 0.01, 0.45), (cut4, 0.20), (cut5 - 0.01, 0.20), (cut5, 0.40),
               (end, 0.45)]
    s.cam(0.0, -132, 12, 4.6, (0.45, -0.3, 0.80))
    s.cam(0.9, -112, 7, 1.55, (0.02, -0.80, 0.42))
    s.cam(t(0, end=True), -106, 6, 1.00, (0.01, -0.81, 0.39))
    s.cam(free + 0.45, -101, 5, 0.85, (0.01, -0.82, 0.38))
    s.cam(off + 0.5, -166, 13, 3.1, (0.02, -0.98, 0.46))
    s.cam(t(1, end=True), -167, 14, 3.1, (0.02, -0.98, 0.46))
    s.cam(t(2) + 0.6, -128, 18, 5.6, (0.30, -0.1, 0.62))
    s.cam(t(2, "gears"), -124, 24, 4.7, (-1.00, 0.0, 0.48))
    s.cam(t(2, "stand"), -122, 25, 4.7, (-1.40, 0.0, 0.46))
    s.cam(cut3 - 0.02, -118, 26, 4.9, (-2.20, 0.0, 0.46))
    s.cam(cut3, -132, 17, 9.2, (-0.15, -0.4, 0.80), cut=True)
    s.cam(cut3a - 0.02, -126, 16, 8.6, (-0.05, -0.45, 0.80))
    s.cam(cut3a, -108, 6, 1.45, (0.01, -0.81, 0.42), cut=True)
    s.cam(cut3b - 0.02, -105, 6, 1.10, (0.01, -0.81, 0.41))
    s.cam(cut3b, 110, 7, 1.50, (0.01, 0.81, 0.44), cut=True)
    s.cam(cut4 - 0.02, 103, 6, 1.02, (0.01, 0.81, 0.41))
    s.cam(cut4, 160, 27, 4.5, (0.12, 0.02, 0.46), cut=True)
    s.cam(cut5 - 0.02, 154, 25, 4.1, (0.10, 0.05, 0.44))
    s.cam(cut5, 24, 16, 1.55, (0.72, -0.17, 1.10), y=0.50, cut=True)
    s.cam(t(5, "needle"), 10, 8, 0.62, (0.72, -0.21, 1.118), y=0.525)
    s.cam(back - 0.02, 4, 6, 0.50, (0.72, -0.212, 1.115), y=0.535)
    s.cam(back, -129, 12, 5.0, (0.45, -0.3, 0.80), cut=True)     # a cut, then the first frame again
    s.cam(end, -132, 12, 4.6, (0.45, -0.3, 0.80))


from . import why_wild  # noqa: E402  (it takes the helpers above)

SCENES = dict(tank=tank, hoops=hoops, hubs=hubs, **why_wild.SCENES)
