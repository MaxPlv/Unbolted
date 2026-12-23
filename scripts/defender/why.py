"""Scenes of the Defender's question Shorts, played on the stage of scripts/why.py.

Each function moves parts, camera and light on the narrator's words: s.t(line, "word").
Coordinates: metres, +X to the rear, -Y the car's left, +Z up; az 0 = camera behind the car, -90 = on its left,
+-180 = in front. The words are in why_lines.py.
"""
from mathutils import Vector

AMBER, CYAN, RED = (1.0, 0.36, 0.02), (0.16, 0.62, 0.85), (1.0, 0.045, 0.02)

SPLIT = {
    "cv_bell_FL": ("ax_halfshaft_FL", ["ax_FL_cv_joint_outer"]),
    "cv_cage_FL": ("ax_halfshaft_FL", ["ax_FL_cv_cage", "ax_FL_cv_balls"]),
    "shoe_R": ("trn_brake_shoes", ["brake_shoe_R"]),
    "shoe_L": ("trn_brake_shoes", ["brake_shoe_L"]),
    "vent_arm_L": ("int_vent_lever_L", ["vent_L_lever", "vent_L_knob"]),
    "vent_arm_R": ("int_vent_lever_R", ["vent_R_lever", "vent_R_knob"]),
    "brake_drum_only": ("trn_brake_drum", ["brake_drum", "brake_drum_screw"]),
    "tc_flange_R": ("trn_tc_rear_output", ["transfer_rear_output_shaft", "transfer_rear_flange",
                                           "transfer_rear_flange_nut", "transfer_rear_flange_bolts"]),
    "cv_bell_FR": ("ax_halfshaft_FR", ["ax_FR_cv_joint_outer"]),
    "cv_cage_FR": ("ax_halfshaft_FR", ["ax_FR_cv_cage", "ax_FR_cv_balls"]),
}
for _c in ("FL", "FR", "RL", "RR"):                          # what turns with the wheel; the stub axle does not
    SPLIT["hub_turn_" + _c] = ("ax_hub_" + _c, [f"ax_{_c}_{n}" for n in (
        "hub", "wheel_studs", "hub_cap", "hub_nuts", "drive_flange", "drive_flange_bolts")])

BODY = ["body_bonnet", "body_wing_L", "body_wing_R", "body_grille_panel", "body_bulkhead", "body_windscreen",
        "body_door_L", "body_sill_L", "body_door_R", "body_sill_R", "body_tub", "body_side_L", "body_side_R",
        "body_roof", "body_rear_door", "wheel_spare"]
CABIN = ["int_floor_L", "int_floor_R", "int_tunnel", "int_seat_base", "int_handbrake", "int_pedals", "int_seat_FL",
         "int_seat_FR", "int_facia", "int_instrument_panel", "int_steering_column", "int_steering_wheel",
         "int_belt_FL", "int_belt_FR", "int_bench_L", "int_bench_R", "int_belt_RL1", "int_belt_RL2",
         "int_belt_RR1", "int_belt_RR2", "int_mat_FL", "int_mat_FR", "int_mat_load"]
UNDER_BONNET = ["eng_engine", "anc_cooling_pack", "anc_cooling_hoses", "anc_expansion_tank", "anc_air_cleaner",
                "anc_battery", "anc_brake_servo", "anc_clutch_master", "anc_brake_pipes", "anc_heater",
                "anc_fuel_filter", "anc_fuel_lines", "anc_washer_bottle", "anc_pas_reservoir", "anc_horn"]
WHEELS = {"FL": (0.0, -0.745), "FR": (0.0, 0.745), "RL": (2.36, -0.745), "RR": (2.36, 0.745)}
Y_AX = (0, 1, 0)


# ------------------------------------------------------------------------------------------------
def seats(s):
    """Why the sideways rear seats went: four dummies face to face, a crash, the ban, two seats that face forward."""
    from why_dummy import Dummy
    import bmesh
    t = s.t
    end = s.dur
    benches = ["int_bench_L", "int_bench_R"]
    belts = ["int_belt_RL1", "int_belt_RL2", "int_belt_RR1", "int_belt_RR2"]

    # the roof is already on its way up in the first frame; it comes back at the very end
    s.slide("body_roof", -0.45, 1.5, (0, 0, 2.3))
    s.slide("body_roof", end - 1.30, end - 0.25, (0, 0, -2.3))
    s.hide(["body_roof"], t(1), end - 1.35)
    for k in ("body_rear_door", "wheel_spare"):
        s.slide(k, -0.4, 1.5, (2.6, 0.5, 0))
        s.slide(k, end - 1.30, end - 0.30, (-2.6, -0.5, 0))
    s.hide(["body_rear_door", "wheel_spare"], t(1), end - 1.35)
    s.xray("sides", ["body_side_L", "body_side_R"], [(0.25, 0), (0.9, 1), (t(1), 1), (t(1) + 0.5, 1.6), (end - 1.2, 1.6),
                                                     (end - 0.5, 0)])
    s.xray("near", ["body_tub"], [(t(1) - 0.1, 0), (t(1) + 0.4, 0.9), (end - 1.2, 0.9), (end - 0.5, 0)])
    s.hide(belts, t(1) + 0.1, end - 0.9)                     # the dummies wear their own

    # the benches jump out on "seats ... banned" and settle for the next line
    up = t(0, "seats") - 0.1
    for k in benches + belts:
        sy = -1 if "L" in k[-3:] else 1
        s.slide(k, up - 0.08, up + 0.14, (0.0, -sy * 0.17, 0.0))
        s.slide(k, up + 0.02, up + 0.46, (0.0, 0.0, 0.62), "back")
        s.slide(k, t(1) - 0.25, t(1) + 0.10, (0.0, 0.0, -0.62))
        s.slide(k, t(1) - 0.02, t(1) + 0.18, (0.0, sy * 0.17, 0.0))
    ban = t(4, "ban")
    gone = t(4, "gone")

    # the crash: the car runs forward and stops dead, its tail kicks up
    hit = t(3, "crash") + 0.12
    run = s_track([(t(3) - 0.15, 0.0), (hit - 0.16, -0.20), (hit, -0.42), (hit + 0.05, -0.43), (t(4) - 0.1, -0.43),
                   (t(4) + 0.9, 0.0), (end, 0.0)])
    s.all_turn((0, 0, 0), Y_AX, lambda tt: -2.4 * max(0.0, _bump(tt, hit - 0.03, 0.42)))
    s.all_move(lambda tt: (run(tt), 0, 0))
    for c, (x, y) in WHEELS.items():
        for k in ("wheel_" + c, "hub_turn_" + c, "ax_disc_" + c):
            s.spin(k, (x, y, 0.4), Y_AX, lambda tt: run(tt) / 0.4 * 57.3)

    # everybody goes on; the ones that sit forward hang in their belts, the sideways ones go over
    def throw(deg, lag):
        tr = s_track([(hit - 0.02 + lag, 0), (hit + 0.26 + lag, deg), (hit + 0.50 + lag, deg * 0.90), (t(3, "belt"), deg * 0.92),
                      (t(3, end=True) + 0.1, deg * 1.06), (end, deg * 1.06)])
        return tr
    w = t(1, "four")
    off = t(4) + 0.05
    for i, (x, deg, lag) in enumerate(((2.15, 41, 0.0), (2.60, 33, 0.03))):
        for j, sy in enumerate((-1, 1)):
            d = Dummy(s, f"rear{i}{j}", (x, sy * 0.60, 1.172), (0, -sy, 0), foot=0.795, belt="lap", reach=0.36)
            go = s_track([(hit + lag, 0), (hit + 0.26 + lag, 0.085), (end, 0.10)])
            d.play(w + 0.02 + 0.12 * (i * 2 + j), off + 0.06 * (i * 2 + j) + 0.15, lean=throw(deg, lag), slide=go)
            s.sfx("return", w + 0.12 + 0.12 * (i * 2 + j), w + 0.34 + 0.12 * (i * 2 + j), size=0.45)
    q = t(2, "six")
    for j, y in enumerate((-0.42, 0.42)):
        d = Dummy(s, f"front{j}", (1.25, y, 1.185), (-1, 0, 0), foot=0.80, belt="chest", splay=0.15, knee=-0.02,
                  hands=0.16 if y < 0 else 0.0, recline=9, reach=0.48)
        d.play(t(2) - 0.25 + 0.12 * j, end - 0.80, lean=throw(15, 0.0))
    # six of them, counted
    for i, (x, y, z) in enumerate(((1.28, -0.42, 2.10), (1.28, 0.42, 2.10), (2.15, -0.60, 2.08), (2.15, 0.60, 2.08),
                                   (2.60, -0.60, 2.08), (2.60, 0.60, 2.08))):
        s.tag(str(i + 1), q - 0.1 + 0.08 * i, t(2, end=True) + 0.1, (x, y, z), side="badge")
    s.arrow("force", (3.50, -1.30, 0.80), (2.30, -1.30, 0.80), hit + 0.02, t(3, "sit") + 0.35, width=0.19, color=RED, strength=0.9,
            up=(0, -0.8, 0.6))
    red = s.mat("dummy_belt")                                # the straps light up as they are named
    _pulse(red, [(0, 0.0), (t(3, "belt") - 0.15, 0.0), (t(3, "belt") + 0.12, 0.9), (t(4), 0.9), (t(4) + 0.3, 0.0)], s, (1, 0.01, 0.006))
    s.tag("LAP BELT", t(3, "belt") - 0.1, t(4) - 0.1, (2.12, -0.47, 1.25), side="left", dy=120)

    # voted out, then really gone: the benches redden and fly
    for k in benches + belts:
        s.slide(k, gone - 0.15, gone + 0.06, (0.0, 0.17 if "L" in k[-3:] else -0.17, 0.0))
        s.slide(k, gone - 0.05, gone + 0.75, (0.5, 0.0, 1.7), "into")
        s.slide(k, end - 0.95, end - 0.93, (-0.5, -0.17 if "L" in k[-3:] else 0.17, -1.7), "linear")
    s.hide(benches, gone + 0.75, end - 0.90)
    s.glow("ban", benches, [(up, 0), (up + 0.3, 0.6), (t(0, end=True), 0.6), (t(1) + 0.1, 0), (ban - 0.15, 0),
                            (ban + 0.15, 1.0), (gone + 0.7, 1.0), (end - 1.0, 0)], color=RED, power=1.3)
    s.stamp("2005", t(4, "2005") - 0.1, t(4, "by") - 0.05, "red", "EUROPE VOTES FOR A BAN")
    s.stamp("2007", t(4, "2007") - 0.1, t(4, end=True) + 0.15, "red", "GONE FROM NEW CARS")

    # what came instead: two real seats on the load floor, two dummies that look ahead
    h = t(5, "got") - 0.05
    iron = s.mat("seat_box", (0.03, 0.032, 0.035), 0.6)
    for j, y in enumerate((-0.262, 0.262)):
        a = h + 0.14 * j
        s.clone(f"rear_seat{j}", "int_seat_FL", a, end - 0.78, about=(1.25, -0.43, 0.95), to=(2.36, y, 0.865), scale=(1, 0.88, 1))
        bm = bmesh.new()
        bmesh.ops.create_cube(bm, size=1.0)
        for v in bm.verts:
            v.co = Vector((v.co.x * 0.42, v.co.y * 0.38, v.co.z * 0.132))
        bx = s.obj(f"seat_box{j}", bm, iron)
        s.poses(bx, lambda tt, y=y: (Vector((2.36, y, 0.798)), Vector((1, 0, 0)).to_track_quat("X", "Z"), 1.0), a, end - 0.78)
        d = Dummy(s, f"new{j}", (2.36, y, 1.10), (-1, 0, 0), foot=0.80, belt="chest", recline=9, reach=0.46)
        d.play(t(5, "seats") + 0.12 * j, end - 0.80)
        s.arrow(f"fwd{j}", (2.72, y, 2.22), (2.16, y, 2.22), t(5, "both") - 0.05, end - 1.0, width=0.12, color=AMBER)
    s.stamp("2 SEATS", t(5, "two") - 0.1, t(5, end=True) + 0.1, "amber", "BOTH FACING FORWARD")

    s.sfx("whoosh", 0.02, 0.8, size=0.9)
    s.sfx("release", up, size=0.7)
    s.sfx("whoosh", hit - 0.45, hit, size=0.8)
    s.sfx("land", hit, size=1.0)
    s.sfx("sub", t(3, "belt") - 0.1, t(3, "belt") + 0.4, size=0.5)
    s.sfx("whoosh", gone - 0.1, gone + 0.7, size=0.9)
    s.sfx("sub", h, h + 0.5, size=0.5)
    s.sfx("land", end - 0.28, size=0.9)

    s.light = [(0, 0.45), (t(1), 0.50), (t(3), 0.45), (end - 1.2, 0.5), (end, 0.45)]
    s.cam(0.0, -34, 24, 8.0, (1.75, 0, 1.15))
    s.cam(1.1, -32, 30, 6.6, (2.0, 0, 1.30))
    s.cam(t(1) + 0.5, -24, 40, 5.4, (2.25, 0, 1.30), lens=42)
    s.cam(t(1, end=True), -14, 42, 5.0, (2.25, 0, 1.30), lens=42)
    s.cam(t(2) + 0.7, -58, 30, 7.4, (1.35, 0, 1.15), lens=42)
    s.cam(t(2, end=True), -64, 29, 7.4, (1.35, 0, 1.15), lens=42)
    s.cam(hit, -62, 30, 5.6, (1.85, 0, 1.20), lens=42)
    s.cam(t(3, "sit"), -56, 31, 4.4, (2.05, -0.10, 1.25), lens=42)
    s.cam(t(3, "belt") + 0.1, -44, 33, 3.1, (2.02, -0.30, 1.28), lens=42)
    s.cam(t(3, end=True), -38, 33, 2.9, (2.02, -0.32, 1.28), lens=42)
    s.cam(t(4) + 0.7, -36, 31, 6.4, (2.1, 0, 1.35), lens=42, y=0.52)
    s.cam(t(4, end=True), -30, 31, 6.2, (2.1, 0, 1.40), lens=42, y=0.52)
    s.cam(t(5) + 0.7, -42, 30, 5.7, (2.05, 0, 1.40), lens=42, y=0.53)
    s.cam(t(5, end=True), -47, 29, 5.5, (2.02, 0, 1.40), lens=42, y=0.53)
    s.cam(end, -34, 24, 8.0, (1.75, 0, 1.15))


def _bump(t, t0, d):
    """Up fast and back, 0..1..0."""
    import math
    u = (t - t0) / d
    return math.sin(math.pi * u ** 0.6) if 0 < u < 1 else 0.0


def _pulse(mat, keys, s, color):
    """A strap that lights up: the emission of a plain material over time."""
    b = next(n for n in mat.node_tree.nodes if n.type == "BSDF_PRINCIPLED")
    b.inputs["Emission Color"].default_value = (*color, 1)
    s.key_value(b.inputs["Emission Strength"], s_track(keys), mat.node_tree)


# ------------------------------------------------------------------------------------------------
def handbrake(s):
    """The handbrake holds the propshaft, not the wheels; lift one wheel and the differential lets the car go."""
    import math
    t = s.t
    end = s.dur
    lock = t(3, "locks")
    speed = 190.0
    t_on = t(1) + 0.1

    def shaft(tt):                                           # it turns from line 1 until the shoes bite
        a = lambda x: speed * max(0.0, x - t_on - 0.2) if x > t_on + 0.4 else speed * 0.5 * max(0.0, x - t_on) ** 2 / 0.4  # noqa: E731
        if tt < lock - 0.15:
            return a(tt)
        return a(lock - 0.15) + speed * 0.15 * (1 - max(0.0, 1 - (tt - lock + 0.15) / 0.3) ** 2)

    # a trolley jack has wheels of its own: the car rolls away with one wheel still in the air
    up0, go = t(5) + 0.15, t(5, "lets") - 0.10
    back = t(6) - 0.05                                       # everything in its place again (a cut)
    run = s_track([(0, 0), (go, 0), (t(5, "spin"), -0.12), (t(5, "car"), -0.48), (t(5, "away"), -0.98), (back, -1.75), (end, -1.75)])
    JY, PY = 0.34, -0.745                                    # where the jack stands, the tyres the car tips on
    raise_ = s_track([(0, 0), (up0, 0), (t(5, "wheel") + 0.05, 1), (end, 1)])

    def dx(tt):
        return 0.0 if tt >= back else run(tt)

    def lean(tt):
        return 0.0 if tt >= back else 4.9 * raise_(tt)
    s.all_turn((0, PY, 0.0), (1, 0, 0), lean)
    s.all_move(lambda tt: (dx(tt), 0, 0))

    def wheel(free):
        def fn(tt):
            a = -(shaft(tt)) / 3.54
            return a + (-1 if free else 1) * math.degrees(dx(tt) / 0.4) 
        return fn
    # wheels come off the hubs a little as the voice says they are not touched
    w0 = t(0, "touch") - 0.45
    for c, (x, y) in WHEELS.items():
        sg = 1 if y > 0 else -1
        s.slide("wheel_" + c, w0, w0 + 0.55, (0, sg * 0.42, 0), "back")
        s.slide("wheel_" + c, t(4) - 0.6, t(4) + 0.1, (0, -sg * 0.42, 0))
        s.spin("wheel_" + c, (x, y, 0.4), Y_AX, wheel(c == "RR"))
        for k in ("hub_turn_" + c, "ax_disc_" + c) + (("ax_halfshaft_" + c,) if c[0] == "R" else ()):
            s.spin(k, (x, y, 0.4), Y_AX, wheel(c == "RR"))
    # propeller shaft: the flanges about the output and pinion axes, the tube about the line between the joints
    P0, P1 = Vector((1.542, 0.14, 0.54)), Vector((2.048, 0.14, 0.41))
    ax = (P1 - P0).normalized()
    s.spin("trn_propshaft_R_flange_tc", P0, (1, 0, 0), shaft)
    s.spin("trn_propshaft_R_flange_ax", P1, (1, 0, 0), shaft)
    for k in ("trn_propshaft_R_uj_tc", "trn_propshaft_R_slip", "trn_propshaft_R_gaiter"):
        s.spin(k, P0, ax, shaft)
    s.spin("trn_propshaft_R_uj_ax", P1, ax, shaft)
    s.spin("brake_drum_only", (1.45, 0.14, 0.54), (1, 0, 0), shaft)
    s.spin("tc_flange_R", (1.45, 0.14, 0.54), (1, 0, 0), shaft)

    # the lever is pulled in the first second, in full view: the body turns to glass at once
    for a, d in ((0.40, 10), (0.62, 9), (0.84, 9)):
        s.turn("int_handbrake", a, a + 0.16, (0.976, -0.12, 0.931), Y_AX, d, "out")
        s.sfx("ratchet", a + 0.04, size=0.45)
    s.turn("int_handbrake", end - 0.9, end - 0.5, (0.976, -0.12, 0.931), Y_AX, -28)
    s.paint("lever", ["mesh:hb_grip", "mesh:hb_lever", "mesh:hb_button"], [(0, 1.0), (t(1), 1.0), (t(1) + 0.5, 0), (end - 0.5, 0), (end, 1.0)], (0.50, 0.018, 0.012), rough=0.35)
    pk = t(4, "parked")
    ghost = [(0.0, 0.0), (0.06, 0.0), (0.42, 1.6), (1.35, 1.6), (2.0, 1.0), (t(1) + 0.1, 1.0), (t(1) + 0.9, 2.0), (t(4) - 0.2, 2.0), (t(4) + 0.6, 1.0),
             (pk - 0.1, 1.0), (pk + 0.5, 0.0), (t(5, "differential") - 0.45, 0.0), (t(5, "differential") + 0.1, 1.15),
             (back - 0.02, 1.15), (back - 0.01, 0.0), (end, 0.0)]
    # the seats and the floor stay round the lever for the first close-up, so that one sees where it is
    inside = [k for k in CABIN if k.startswith(("int_floor", "int_tunnel", "int_seat", "int_mat", "int_gear", "int_gaiter"))]
    s.xray("inside", inside, [(0, 0), (1.35, 0), (1.95, 1.0)] + ghost[5:], k=0.75)
    s.xray("body", BODY + [k for k in CABIN if k != "int_handbrake" and k not in inside] + UNDER_BONNET
           + ["fuel_tank", "anc_exhaust", "bumper_front"], ghost, k=0.75)
    s.xray("frame", ["chassis", "ax_aframe", "ax_trailing_arm_L", "ax_trailing_arm_R", "ax_shock_RR",
                     "ax_spring_RL", "ax_spring_RR"],
           [(0.06, 0), (0.42, 1.5), (1.35, 1.5), (2.0, 0), (t(1), 0), (t(1) + 0.5, 1.0), (t(1) + 1.0, 2.0), (t(4) - 0.2, 2.0),
            (t(4) + 0.5, 1.0), (pk - 0.1, 1.0), (pk + 0.5, 0.0), (t(5, "differential") - 0.45, 0.0),
            (t(5, "differential") + 0.1, 1.1), (back - 0.02, 1.1), (back - 0.01, 0.0), (end, 0.0)], k=0.8)
    s.xray("box", ["trn_gearbox", "trn_transfer", "trn_propshaft_F", "ax_radius_arm_L", "ax_radius_arm_R", "ax_drag_link", "ax_track_rod",
                   "ax_steering_box", "ax_steering_damper", "ax_steering_shaft"],
           [(0.06, 0), (0.42, 1.4), (1.35, 1.4), (2.0, 0), (end, 0)], k=0.8,
           skip=["trn_brake", "trn_tc_rear_output"])
    s.xray("left", ["wheel_FL", "wheel_RL", "ax_shock_RL"], [(t(1) - 0.15, 0), (t(1) + 0.3, 2.0), (t(4) - 0.1, 2.0), (t(4) + 0.4, 1.0),
                                              (pk - 0.1, 1.0), (pk + 0.4, 0)])
    # the drum
    s.glow("drum", ["trn_brake_drum"], [(t(2) - 0.05, 0), (t(2) + 0.2, 1.0), (t(3) - 0.1, 1.0), (t(3) + 0.2, 0)], power=2.2)
    s.tag("HANDBRAKE", 0.30, 1.75, (0.78, -0.12, 0.985), key="int_handbrake", side="right", dy=250)
    s.tag("TRANSMISSION BRAKE", t(2, "one") - 0.05, t(3) - 0.1, (1.455, 0.14 - 0.02, 0.655), side="right", dy=-120)
    s.xray("drumglass", ["trn_brake_drum", "trn_propshaft_R_flange_tc", "trn_propshaft_R_uj_tc"],
           [(t(3) - 0.1, 0), (t(3) + 0.35, 1.0), (lock + 0.55, 1.0), (lock + 0.9, 0.0)], k=1.3)
    press = t(3, "press")
    for k, sy in (("shoe_R", 1), ("shoe_L", -1)):            # drawn back further than in life, or nobody sees them move
        s.slide(k, -1.0, -0.5, (0, -sy * 0.0115, 0), "smooth")
        s.slide(k, press - 0.05, press + 0.45, (0, sy * 0.0115, 0), "smooth")
    s.glow("shoes", ["trn_brake_shoes"], [(press - 0.1, 0.06), (press + 0.45, 0.7), (lock - 0.2, 0.7), (lock, 1.5), (lock + 0.8, 0.9),
                                          (lock + 1.2, 0)], color=RED, power=2.4)
    s.tag("SHOES", t(3, "shoes") - 0.05, lock - 0.1, (1.45, 0.04, 0.54), side="left", dy=-70)
    # locked shaft, locked axle
    s.glow("shaft", ["trn_propshaft_R"], [(t(3, "shaft") - 0.1, 0), (t(3, "shaft") + 0.15, 0.9), (t(4, "axle") + 0.5, 0.9),
                                          (pk + 0.2, 0)], power=1.8)
    s.glow("axle", ["ax_rear_axle", "ax_rear_diff"], [(t(4, "axle") - 0.35, 0), (t(4, "axle"), 0.8), (pk, 0.8), (pk + 0.5, 0),
                                                      (t(5, "differential") - 0.15, 0), (t(5, "differential") + 0.15, 1.0),
                                                      (back - 0.02, 1.0), (back - 0.01, 0)], power=1.2)
    s.tag("DIFFERENTIAL", t(5, "differential") - 0.1, t(5, "now") + 0.1, (2.45, 0.14, 0.44), key="ax_rear_axle", side="left", dy=-330)
    # jacked up on the right: the lifted wheel turns one way, the one on the floor the other, and off they go
    trolley(s, JY, t(5) - 0.35, back - 0.01, lambda tt: 0.335 + (JY - PY) * math.sin(math.radians(lean(tt))), dx)
    for nm, y, sg in (("free", 0.745 + 0.15, 1), ("floor", -0.745, -1)):
        round_arrow(s, "turn_" + nm, (2.36, y, 0.4), 0.49, sg, t(5, "lets") - 0.15, back - 0.01,
                    lambda tt, sg=sg: (sg * 0.28 * math.degrees(-dx(tt) / 0.4) - sg * 30))
    # the last shot: a wedge on each side of a wheel that stays on the floor
    ck = t(6, "chock")
    for i, (x, sg) in enumerate(((-0.275, -1), (0.275, 1))):    # the wheel diagonally opposite the jack
        wedge(s, f"chock{i}", (x, -0.745, 0), sg, ck - 0.12 + 0.10 * i, end - 0.30, side=-1, out=end - 0.72)

    s.sfx("whoosh", w0, w0 + 0.5, size=0.9)
    s.sfx("whoosh", t(1), t(1) + 0.9, size=0.6)
    s.sfx("sub", t(3) - 0.1, t(3) + 0.3, size=0.4)
    s.sfx("land", lock, size=1.0)
    s.sfx("return", t(4) - 0.5, t(4) + 0.1, size=0.8)
    for i in range(3):
        s.sfx("ratchet", up0 + 0.16 * i, size=0.4)
    s.sfx("whoosh", go, back, size=0.9)
    s.sfx("land", ck + 0.2, size=0.5)

    s.light = [(0, 0.35), (t(1) + 0.8, 0.25), (t(3) + 0.5, 0.2), (t(4) + 1.0, 0.35), (t(5), 0.62), (back - 0.01, 0.62), (back, 0.45), (end, 0.4)]
    s.cam(0.0, -138, 18, 6.6, (1.0, 0, 1.0))
    s.cam(0.60, -120, 26, 1.9, (0.87, -0.12, 0.98))
    s.cam(1.25, -114, 26, 1.7, (0.87, -0.12, 0.98))
    s.cam(t(0, "touch"), -112, 22, 8.4, (1.2, 0, 0.8))
    s.cam(t(0, end=True), -104, 22, 8.4, (1.2, 0, 0.8))
    s.cam(t(1, end=True), -66, 24, 3.2, (1.45, 0.08, 0.6))
    s.cam(t(2) + 0.6, -50, 22, 1.75, (1.50, 0.13, 0.55))
    s.cam(t(2, end=True), -42, 22, 1.6, (1.50, 0.13, 0.55))
    s.cam(t(3) + 0.6, -24, 16, 1.15, (1.48, 0.14, 0.54))
    s.cam(lock, -16, 15, 1.05, (1.48, 0.14, 0.54))
    s.cam(t(4) + 0.3, -34, 20, 2.9, (1.85, 0.05, 0.5))
    s.cam(t(4, "axle") + 0.3, -30, 18, 4.6, (2.1, 0, 0.55))
    s.cam(t(4, end=True), -14, 11, 6.2, (2.2, 0, 0.80))
    s.cam(t(5, "up"), 36, 8, 4.6, (2.40, 0.25, 0.60))
    s.cam(t(5, "wheel"), 40, 7, 4.2, (2.40, 0.30, 0.55))
    s.cam(t(5, "differential") + 0.2, 43, 8, 5.0, (2.32, 0.05, 0.55))
    s.cam(t(5, "spin"), 44, 8, 5.1, (2.28, 0.05, 0.55))
    s.cam(t(5, "away"), 45, 9, 5.4, (1.85, 0.05, 0.58))
    s.cam(back - 0.02, 46, 9, 5.6, (1.45, 0.05, 0.60))
    s.cam(back, -124, 10, 4.7, (0.25, -0.50, 0.62), cut=True)
    s.cam(ck + 0.2, -114, 10, 3.8, (0.05, -0.62, 0.50))
    s.cam(t(6, end=True) + 0.12, -112, 11, 3.7, (0.05, -0.62, 0.50))
    s.cam(end, -138, 18, 6.6, (1.0, 0, 1.0))

def s_track(keys):
    import why_track
    return why_track.Track(keys)


def trolley(s, y, t0, t1, height, dx):
    """A trolley jack under the rear axle: it rolls in from behind, lifts, and travels with the car."""
    import bmesh
    import math
    from mathutils import Matrix, Quaternion
    red, steel = s.mat("jack_red", (0.50, 0.018, 0.012), 0.32), s.mat("jack_steel", (0.6, 0.6, 0.62), 0.3, 1.0)
    black = s.mat("jack_black", (0.02, 0.02, 0.022), 0.5)
    come = lambda tt: 0.9 * (1 - ease(tt, t0, 0.5))  # noqa: E731
    at = lambda tt: Vector((2.36 + dx(tt) + come(tt), y, 0))  # noqa: E731
    still = lambda tt: (at(tt), Quaternion(), 1.0)  # noqa: E731

    def box(bm, x0, x1, y0, y1, z0, z1):
        g = bmesh.ops.create_cube(bm, size=1.0)
        for v in g["verts"]:
            v.co = Vector((x0 + (v.co.x + 0.5) * (x1 - x0), y0 + (v.co.y + 0.5) * (y1 - y0), z0 + (v.co.z + 0.5) * (z1 - z0)))

    def rod(bm, a, b, r, seg=24):
        a, b = Vector(a), Vector(b)
        q = (b - a).to_track_quat("Z", "X").to_matrix().to_4x4()
        bmesh.ops.create_cone(bm, cap_ends=True, segments=seg, radius1=r, radius2=r, depth=(b - a).length,
                              matrix=Matrix.Translation((a + b) / 2) @ q)
    bm = bmesh.new()
    for sy in (-1, 1):                                       # cheeks, tapered to the front
        prof = [(-0.10, 0.045), (0.60, 0.045), (0.60, 0.165), (0.36, 0.165), (-0.10, 0.095)]
        a = [bm.verts.new((x, sy * 0.085 - 0.006, z)) for x, z in prof]
        b = [bm.verts.new((x, sy * 0.085 + 0.006, z)) for x, z in prof]
        bm.faces.new(a)
        bm.faces.new(b)
        for i in range(5):
            bm.faces.new((a[i], a[(i + 1) % 5], b[(i + 1) % 5], b[i]))
    box(bm, 0.38, 0.60, -0.08, 0.08, 0.06, 0.15)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    s.poses(s.obj("trolley_frame", bm, red), still, t0, t1, fade=0.06)
    bm = bmesh.new()
    for x, r in ((-0.07, 0.045), (0.54, 0.050)):
        for sy in (-1, 1):
            rod(bm, (x, sy * 0.100, r + 0.001), (x, sy * 0.135, r + 0.001), r, 36)
    rod(bm, (0.98, 0, 0.60), (1.10, 0, 0.73), 0.019)
    s.poses(s.obj("trolley_wheels", bm, black), still, t0, t1, fade=0.06)
    bm = bmesh.new()
    rod(bm, (-0.07, -0.10, 0.046), (-0.07, 0.10, 0.046), 0.012)
    rod(bm, (0.54, 0, 0.13), (0.99, 0, 0.61), 0.014)
    s.poses(s.obj("trolley_steel", bm, steel), still, t0, t1, fade=0.06)
    bm = bmesh.new()                                         # the arm, one metre long along +X, scaled to fit
    box(bm, 0.0, 1.0, -0.045, 0.045, -0.026, 0.026)
    piv = Vector((0.44, 0, 0.125))

    def arm(tt):
        d = Vector((0, 0, height(tt) - 0.045)) - piv
        return at(tt) + piv, Quaternion(Vector((0, 1, 0)), math.atan2(-d.z, d.x)), (d.length, 1, 1)
    s.poses(s.obj("trolley_arm", bm, red), arm, t0, t1, fade=0.06)
    bm = bmesh.new()
    rod(bm, (0, 0, -0.052), (0, 0, -0.004), 0.050, 40)
    s.poses(s.obj("trolley_saddle", bm, steel), lambda tt: (at(tt) + Vector((0, 0, height(tt))), Quaternion(), 1.0), t0, t1, fade=0.06)


def round_arrow(s, name, at, r, sg, t0, t1, turn, width=0.062, span=125, color=AMBER):
    """An arrow bent round a wheel; sg: +1 turns the top to the rear. It rides on the rear axle and turns with turn(t)."""
    import bmesh
    import math
    from mathutils import Matrix, Quaternion
    bm = bmesh.new()
    n, head = 40, 26
    rows = []
    for i in range(n + 1):
        a = -span / 2 + (span - head) * i / n
        rows.append((a, r - width / 2, r + width / 2))
    q = lambda a, rr, y: bm.verts.new((sg * rr * math.sin(math.radians(a)), y, rr * math.cos(math.radians(a))))  # noqa: E731
    lo = [[q(a, r0, -0.006), q(a, r1, -0.006), q(a, r1, 0.006), q(a, r0, 0.006)] for a, r0, r1 in rows]
    for a, b in zip(lo, lo[1:]):
        for k in range(4):
            bm.faces.new((a[k], a[(k + 1) % 4], b[(k + 1) % 4], b[k]))
    bm.faces.new(lo[0])
    a0 = rows[-1][0]
    tri = [[q(a0, r - width * 1.25, y), q(a0, r + width * 1.25, y), q(a0 + head, r, y)] for y in (-0.006, 0.006)]
    bm.faces.new(tri[0])
    bm.faces.new(tri[1])
    for k in range(3):
        bm.faces.new((tri[0][k], tri[0][(k + 1) % 3], tri[1][(k + 1) % 3], tri[1][k]))
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    ob = s.obj(name, bm, s.mark(color, 1.0))
    ob.visible_shadow = False

    def fn(tt):
        M = s.world_delta("ax_rear_axle", tt)
        return M @ Vector(at), M.to_quaternion() @ Quaternion(Vector((0, 1, 0)), math.radians(turn(tt))), 1.0
    s.poses(ob, fn, t0, t1, fade=0.15)


def wedge(s, name, at, sg, t0, t1, side=1, out=1e9):
    """A wheel chock that slides in under a tyre from the side."""
    import bmesh
    w, l, h = 0.16, 0.20, 0.13
    bm = bmesh.new()
    prof = [(0, 0), (l, 0), (l, 0.02), (0.03, h), (0, h)]
    prof = [(sg * (-x + l * 0.5) , z) for x, z in prof]
    a = [bm.verts.new((x, -w / 2, z)) for x, z in prof]
    b = [bm.verts.new((x, w / 2, z)) for x, z in prof]
    bm.faces.new(a)
    bm.faces.new(list(reversed(b)))
    for i in range(len(prof)):
        bm.faces.new((a[i], b[i], b[(i + 1) % 5], a[(i + 1) % 5]))
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    ob = s.obj(name, bm, s.mat("chock", (0.80, 0.42, 0.02), 0.45))
    from mathutils import Quaternion
    s.poses(ob, lambda tt: (Vector(at) + Vector((0, side * 0.55, 0)) * (1 - ease(tt, t0, 0.4) + ease(tt, out, 0.40)), Quaternion(), 1.0), t0, t1)


def ease(t, t0, d):
    u = min(1.0, max(0.0, (t - t0) / d))
    return u * u * (3 - 2 * u)


# ------------------------------------------------------------------------------------------------
def ball(s):
    """The swivel ball behind the front wheel: steer and drive at once."""
    import math
    t = s.t
    end = s.dur
    KP, KY = Vector((0, -0.605, 0.4)), -0.605
    s.finish_of("ax_FL_swivel_ball", 0.18, (0.62, 0.64, 0.67), metal=0.88)
    st, pl, sw, bend = t(1, "steer"), t(1, "pull"), t(2, "swivels"), t(3, "bends")
    chew, thr = t(5, "chews"), t(5, "through")
    away = ["ax_swivel_FL", "wheel_FL"]

    # the whole corner flies off in the first second: nothing but the ball is left on the axle
    fly = s_track([(-0.18, 0), (0.75, 1), (t(1) - 0.25, 1), (t(1) + 0.40, 0), (end, 0)])
    for k in away + ["ax_halfshaft_FL"]:
        s.drift(k, lambda tt: (-0.10 * fly(tt), -1.75 * fly(tt), 0.10 * fly(tt)))
    s.hide(away + ["ax_halfshaft_FL"], 0.72, t(1) - 0.22)

    steer = s_track([(0, 0), (t(1, "have") - 0.15, 0), (t(1, "two"), 13), (t(1, "jobs") + 0.05, -10), (st - 0.15, 0), (st + 0.2, 20), (st + 0.62, -18), (pl, 0), (t(2, "never"), 0),
                     (sw - 0.1, 20), (sw + 0.55, -20), (t(2, end=True) + 0.15, 0), (bend - 0.25, 0), (bend + 0.25, 20),
                     (t(3, "steer") + 0.1, -20), (t(4) + 0.1, 0), (chew - 0.2, 0), (chew + 0.1, 14), (chew + 0.45, -14),
                     (chew + 0.80, 10), (chew + 1.1, 0), (end, 0)])
    drive = s_track([(0, 0), (pl - 0.2, 0), (pl + 0.75, -330), (t(2) + 0.3, -400), (t(3) + 0.4, -400),
                     (t(4), -860), (t(4) + 1.2, -1020), (end, -1080)])
    out = s_track([(0, 0), (t(3) + 0.05, 0), (t(3) + 0.7, 1), (t(4, "and") - 0.02, 1), (t(4, "rubber") + 0.15, 0), (end, 0)])
    # steering: housing, hub and wheel about the swivel pins; the track rod follows the arm
    for c, y in (("FL", KY), ("FR", -KY)):
        s.spin("ax_swivel_" + c, (0, y, 0.4), (0, 0, 1), steer)
        for k in ("wheel_" + c, "hub_turn_" + c, "ax_disc_" + c):
            s.spin(k, (0, WHEELS[c][1], 0.4), Y_AX, drive)
        s.spin("wheel_" + c, (0, y, 0.4), (0, 0, 1), steer)

    def rod(x, y):
        def fn(tt):
            a = math.radians(steer(tt))
            return (x * math.cos(a) - y * math.sin(a) - x, x * math.sin(a) + y * math.cos(a) - y, 0)
        return fn
    s.drift("ax_track_rod", rod(0.165, 0.0))
    s.drift("ax_drag_link", rod(-0.205, -0.040))
    for k in away:                                           # the housing with hub and brake comes away from the ball
        s.drift(k, lambda tt: (0, -0.36 * out(tt), 0))
    # the joint: the bell follows the wheel, the cage halves the angle; the whole shaft turns as it drives
    for c, y in (("FL", KY), ("FR", -KY)):
        s.spin("ax_halfshaft_" + c, (0, y, 0.4), Y_AX, drive)
        _cv(s, c, (0, y, 0.4), steer, drive)
    # the flexible hoses would hang in the air once the caliper leaves
    s.xray("hose", ["mesh:brake_hose_FL", "mesh:brake_hose_FL_ferrules", "mesh:brake_hose_FR",
                    "mesh:brake_hose_FR_ferrules", "mesh:brake_pipe_unions_chassis"],
           [(0.05, 0), (0.3, 2), (end - 1.0, 2), (end - 0.5, 0)])

    gl = t(2) - 0.15
    s.xray("wheel", ["wheel_FL"], [(gl, 0), (gl + 0.45, 1), (t(3), 1), (t(3) + 0.6, 1.6), (t(4) - 0.2, 1.7), (t(4) + 0.2, 2.0),
                                   (end - 1.5, 2.0), (end - 1.0, 1), (end - 0.4, 0)], k=0.8)
    s.xray("housing", ["mesh:ax_FL_swivel_housing", "mesh:ax_FL_mud_shield", "ax_caliper_FL", "mesh:ax_FL_swivel_pin_top",
                       "mesh:ax_FL_swivel_pin_bottom", "mesh:ax_FL_swivel_seal_retainer", "mesh:ax_FL_swivel_seal_bolts",
                       "mesh:ax_FL_swivel_pin_bearing_top", "mesh:ax_FL_swivel_pin_bearing_bottom",
                       "mesh:ax_FL_swivel_filler_plug", "ax_disc_FL"],
           [(gl, 0), (gl + 0.45, 1), (t(3) + 0.1, 1), (t(3) + 0.6, 0)], k=1.1)
    s.xray("around", ["body_wing_L", "ax_steering_box", "ax_drag_link", "ax_steering_damper", "ax_steering_shaft",
                      "bumper_front", "anc_horn", "anc_pas_reservoir", "anc_washer_bottle", "ax_panhard"],
           [(0.15, 0), (0.45, 1), (0.75, 2.0), (t(1), 2.0), (t(1) + 0.5, 1), (t(3) + 0.1, 1), (t(3, "joint") + 0.2, 2.0), (end - 1.3, 2.0), (end - 0.9, 1), (end - 0.4, 0)], k=0.7)

    # the ball is sawn open towards the camera: an empty shell with the joint inside
    cam_n = (-0.50, -0.75, 0.43)
    g0, g1 = t(4, "joint") + 0.05, t(4, "grease") - 0.05
    co = KP + Vector(cam_n).normalized() * 0.006
    o0, o1 = t(3, "hides") - 0.15, t(4, "and") - 0.02
    s.cut("saw", ["mesh:ax_FL_swivel_ball"], co, cam_n, [(o0, 0), (o0 + 0.45, 2.0), (o1 - 0.01, 2.0), (o1, 0), (end, 0)], face=(0.80, 0.14, 0.03))
    s.glow("ball", ["ax_swivel_ball_FL"], [(0.25, 0), (0.7, 0.0), (t(0, "ball"), 0.0), (t(0, "ball") + 0.25, 0.07), (t(0, end=True), 0.0),
                                           (t(1) + 0.1, 0.0), (t(2) - 0.1, 0.0), (t(2) + 0.25, 0.9), (t(3, "joint"), 0.8),
                                           (t(4), 0.7), (g0, 0.0)], power=1.3)
    s.glow("shaft", ["ax_halfshaft_FL"], [(t(3, "driveshaft") - 0.35, 0), (t(3, "driveshaft"), 0.9), (t(3, end=True), 0.8),
                                          (t(4) + 0.5, 0.35), (t(4, "and"), 0)], color=(0.10, 0.55, 1.0), power=1.3)
    # it fills with grease
    lump = half_ball(s, "grease", KP, 0.0590, cam_n, co + Vector(cam_n).normalized() * 0.022, s.mat("grease", (0.62, 0.27, 0.015), 0.14))
    s.poses(lump, lambda tt: (KP, Vector((1, 0, 0)).to_track_quat("X", "Z"), 0.25 + 0.75 * ease(tt, g0, g1 - g0)), g0, o1 - 0.02, fade=0.02)
    s.tag("SWIVEL BALL", t(2) + 0.15, t(2, "wheel") - 0.15, (-0.055, -0.600, 0.425), side="left", dy=-170)
    s.tag("CV JOINT", t(3, "joint") - 0.1, t(4) - 0.05, (-0.030, -0.610, 0.425), side="right", dy=-190)
    s.tag("GREASE", t(4, "swims") + 0.1, t(4, "and"), (-0.045, -0.600, 0.383), side="left", dy=170)

    # the rubber ring round the ball, whole and then torn
    rub = s.mat("lip_rubber", (0.015, 0.015, 0.015), 0.6)
    y = KY + 0.0200
    whole, torn = arc_ring(s, "lip", y, rub, torn=False), arc_ring(s, "lip_torn", y, rub, torn=True)
    tear = thr + 0.10
    for ob in (whole, torn):
        s.mesh_g[ob.name] = "seal"
    s.mesh_g["ax_FL_swivel_seal_retainer"] = "none"
    s.g["none"] = ([(0, 0), (end, 0)], AMBER, 1.0)
    s.glow("seal", [], [(t(4, "one") - 0.25, 0), (t(4, "rubber"), 1.0), (t(5) - 0.1, 1.0), (chew, 0.55), (tear, 1.0), (end - 1.2, 1.0),
                        (end - 0.8, 0)], power=2.6)
    for ob, a, b in ((whole, 0.0, tear), (torn, tear, end - 0.9)):
        for f, v in ((1, a > 0), (max(1, _f(a)), False), (_f(b), True)) + (((_f(end - 0.9), False),) if a == 0 else ()):
            ob.hide_render = v
            ob.keyframe_insert("hide_render", frame=f)
    s.tag("RUBBER SEAL", t(4, "rubber") - 0.1, t(5) - 0.05, (0.0765 * math.cos(math.radians(128)), y, 0.4 + 0.0765 * math.sin(math.radians(128))),
          key="ax_swivel_FL", side="left", dy=-190)
    # rust, and drips
    s.paint("rust", ["mesh:ax_FL_swivel_ball"], [(t(5, "ball") - 0.1, 0), (t(5, "rusts") + 0.40, 0.62), (end - 1.1, 0.62),
                                                 (end - 0.6, 0)], (0.20, 0.062, 0.018))
    drips(s, (0.0, y + 0.004, 0.312), t(5, "and") - 0.1, end - 0.4)

    s.sfx("whoosh", 0.02, 0.7, size=0.9)
    s.sfx("return", t(1) - 0.2, t(1) + 0.4, size=0.7)
    s.sfx("whoosh", st - 0.1, st + 0.5, size=0.5)
    s.sfx("whoosh", sw - 0.2, sw + 0.5, size=0.5)
    s.sfx("release", t(3), size=0.5)
    s.sfx("sub", g0, g1, size=0.5)
    s.sfx("return", o1, t(4, "rubber"), size=0.6)
    s.sfx("release", tear - 0.05, size=0.9)
    s.sfx("return", end - 1.4, end - 0.8, size=0.6)

    s.light = [(0, 0.45), (0.8, 0.38), (t(1), 0.45), (t(2), 0.30), (t(3), 0.25), (o1 - 0.01, 0.25), (o1, 0.75), (t(5, "and"), 0.75), (end - 1.2, 0.5), (end, 0.45)]
    s.cam(0.0, -146, 10, 5.4, (0.55, -0.45, 0.72))
    s.cam(0.80, -164, 10, 0.95, (0.0, -0.600, 0.405))
    s.cam(t(0, "behind") + 0.2, -172, 9, 0.58, (0.0, -0.596, 0.402))
    s.cam(t(0, end=True) - 0.05, -173, 9, 0.60, (0.0, -0.598, 0.402))
    s.cam(t(1) + 0.35, -148, 14, 2.5, (0.0, -0.70, 0.43))
    s.cam(st, -140, 14, 2.9, (0.0, -0.72, 0.43))
    s.cam(t(1, end=True), -132, 14, 2.7, (0.0, -0.72, 0.43))
    s.cam(t(2) + 0.7, -152, 14, 1.55, (0.0, -0.66, 0.41))
    s.cam(t(2, end=True), -160, 16, 1.45, (0.0, -0.66, 0.41))
    s.cam(t(3, "hides") + 0.4, -154, 27, 0.90, (0.0, -0.685, 0.395))
    s.cam(t(3, end=True), -148, 29, 0.82, (0.0, -0.680, 0.395))
    s.cam(t(4, "and") - 0.2, -150, 28, 0.62, (0.0, -0.625, 0.398))
    s.cam(o1, -216, 9, 0.98, (0.0, -0.640, 0.395), cut=True)
    s.cam(t(4, "rubber") + 0.25, -222, 8, 0.80, (0.0, -0.590, 0.395))
    s.cam(t(4, end=True), -226, 8, 0.74, (0.0, -0.590, 0.395))
    s.cam(thr, -222, 5, 0.66, (0.0, -0.590, 0.375))
    s.cam(t(5, "and") + 0.1, -216, 6, 0.95, (0.0, -0.590, 0.225))
    s.cam(t(5, "drip") - 0.1, -190, 9, 1.35, (0.0, -0.590, 0.130))
    s.cam(end, -146, 10, 5.4, (0.55, -0.45, 0.72))


def _f(tt):
    return int(round(tt * 30)) + 1


def half_ball(s, name, at, r, no, co, mat):
    """A lump that fills a sawn ball: a sphere cut along the same plane, a little below the saw faces."""
    import bmesh
    import math
    bm = bmesh.new()
    bmesh.ops.create_uvsphere(bm, u_segments=96, v_segments=64, radius=r)
    n = Vector(no).normalized()
    c = (Vector(co) - Vector(at)) - n * 0.004
    q = bmesh.ops.bisect_plane(bm, geom=bm.verts[:] + bm.edges[:] + bm.faces[:], dist=1e-6, plane_co=c, plane_no=n, clear_outer=True)
    ed = [e for e in q["geom_cut"] if isinstance(e, bmesh.types.BMEdge)]
    # the surface: rings towards the middle, with a slow swirl in them
    loop, e0 = [], ed[0]
    nxt = {}
    for e in ed:
        for v in e.verts:
            nxt.setdefault(v, []).append(e.other_vert(v))
    v, prev = e0.verts[0], None
    while True:
        loop.append(v)
        w = [x for x in nxt[v] if x is not prev]
        prev, v = v, w[0]
        if v is loop[0]:
            break
    mid = sum((v.co for v in loop), Vector()) / len(loop)
    rings = [loop]
    u = (loop[0].co - mid).normalized()
    w = n.cross(u)
    for i in range(1, 22):
        k = 1 - i / 22
        row = []
        for v in loop:
            d = v.co - mid
            a = math.atan2(d.dot(w), d.dot(u))
            rr = d.length * k
            h = 0.0022 * math.sin(2 * a + rr * 130) * math.sin(math.pi * min(1, (1 - k) * 2.2) / 2) * min(1, k * 4)
            row.append(bm.verts.new(mid + d * k + n * h))
        rings.append(row)
    top = bm.verts.new(mid)
    m = len(loop)
    for a, b in zip(rings, rings[1:]):
        for i in range(m):
            bm.faces.new((a[i], a[(i + 1) % m], b[(i + 1) % m], b[i]))
    for i in range(m):
        bm.faces.new((rings[-1][i], rings[-1][(i + 1) % m], top))
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    return s.obj(name, bm, mat, smooth=True)


TEAR = 212.0                                                 # degrees in (x, z): the lower front, where the camera sees it


def arc_ring(s, name, y, mat, torn):
    """The lip seal in its own plane (x, z) about the ball; torn: split at TEAR, its inner edge in rags."""
    import bmesh
    import math
    import random
    rnd = random.Random(4)
    bm = bmesh.new()
    n, gap = 180, 11.0 if torn else 0.0
    rows = []
    rag = [rnd.random() for _ in range(n + 1)]
    for i in range(n + 1):
        a = TEAR + gap + (360 - 2 * gap) * i / n
        near = min(a - TEAR, TEAR + 360 - a)                          # degrees from the split
        r0, r1, lift = 0.0668, 0.0848, 0.0
        if torn:
            k = max(0.0, 1 - near / 62)
            r0 += k ** 0.7 * (0.0020 + 0.0090 * rag[i // 4 * 4] * (1 if i % 4 < 2 else 0.35))
            lift = 0.010 * max(0.0, 1 - near / 26) ** 2      # the ends curl away from the steel
        c, q = math.cos(math.radians(a)), math.sin(math.radians(a))
        rows.append([bm.verts.new((r * c, y + dy + lift, 0.4 + r * q)) for r, dy in ((r0, -0.004), (r1, -0.004), (r1, 0.0025), (r0, 0.0045))])
    for a, b in zip(rows, rows[1:]):
        for k in range(4):
            bm.faces.new((a[k], a[(k + 1) % 4], b[(k + 1) % 4], b[k]))
    if torn:
        bm.faces.new(rows[0])
        bm.faces.new(rows[-1])
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    return s.obj(name, bm, mat, parent="ax_swivel_FL")


def _cv(s, c, KP, steer, drive):
    """Bell = steer after spin; cage at half the angle. In the shaft's own frame both are undone by the spin."""
    from mathutils import Matrix
    import math

    def rel(frac):
        def fn(tt):
            a, d = math.radians(steer(tt) * frac), math.radians(drive(tt))
            p = Matrix.Translation(Vector(KP))
            R, D = Matrix.Rotation(a, 4, "Z"), Matrix.Rotation(d, 4, "Y")
            return p @ D.inverted() @ R @ D @ p.inverted()
        return fn
    s.matrix_op("cv_bell_" + c, rel(1.0))
    s.matrix_op("cv_cage_" + c, rel(0.5))


def drips(s, at, t0, t1):
    """Dark oil: drops fall from a point, a puddle grows under it."""
    import bmesh
    from mathutils import Quaternion
    oil = s.mat("oil", (0.36, 0.145, 0.010), 0.10)           # the same grease that filled the ball
    at = Vector(at)
    fall = (2 * at.z / 9.81) ** 0.5 * 1.35                    # a touch slower than real: it has to be seen
    for i in range(5):
        a = t0 + 0.42 * i
        if a + fall > t1:
            break
        bm = bmesh.new()
        bmesh.ops.create_uvsphere(bm, u_segments=20, v_segments=12, radius=0.012)
        ob = s.obj(f"drop{i}", bm, oil, smooth=True)

        def fn(tt, a=a):
            u = max(0.0, (tt - a) / fall)
            return at - Vector((0, 0, at.z * min(1, u * u))), Quaternion(), (0.9, 0.9, 1.25)
        s.poses(ob, fn, a - 0.25, a + fall, fade=0.06)
    bm = bmesh.new()
    bmesh.ops.create_cone(bm, cap_ends=True, segments=48, radius1=0.13, radius2=0.124, depth=0.003)
    for v in bm.verts:
        k = 1 + 0.16 * __import__("math").sin(3 * __import__("math").atan2(v.co.y, v.co.x) + 1)
        v.co.x *= k
        v.co.y *= k
    ob = s.obj("puddle", bm, oil)
    s.poses(ob, lambda tt: (Vector((at.x, at.y, 0.0022)), Quaternion(),
                            (0.25 + 0.75 * ease(tt, t0 + fall, 1.8),) * 2 + (1,)), t0 + fall, t1 + 0.3, fade=0.2)


# ------------------------------------------------------------------------------------------------
def flaps(s):
    """The fresh-air flaps under the windscreen, sawn through the middle of one, and the outline they left behind."""
    t = s.t
    end = s.dur
    HX, HZ, CY = 0.6365, 1.338, -0.37
    lev = t(1, "lever")
    opn = t(1, "opens")
    c1 = t(1) - 0.04                                         # a cut into the cab: closed flap, hand on the lever
    op = s_track([(-0.3, 0), (0.5, 42), (c1 - 0.01, 42), (c1, 0), (opn - 0.15, 0), (opn + 0.30, 44), (end, 44)])
    arm = s_track([(0, 1), (c1 - 0.01, 1), (c1, 0), (lev - 0.10, 0), (lev + 0.40, 1), (end, 1)])
    for sd, y in (("L", -0.37), ("R", 0.37)):
        s.spin("body_vent_flap_" + sd, (HX, y, HZ), Y_AX, op)
        ly = -0.095 if sd == "L" else 0.115
        s.spin("vent_arm_" + sd, (0.745, ly, 1.275), Y_AX, lambda tt: 7 + 38 * arm(tt))

    # the car is sawn lengthwise through the middle of the left flap
    c2 = t(2, "no") + 0.35                                   # whole again as the camera goes back to the front
    see = [(0, 0), (c1 - 0.01, 0), (c1, 2.0), (c2, 2.0), (c2 + 0.45, 0), (end, 0)]
    s.cut("saw", ["body_bulkhead", "int_facia", "int_parcel_shelf", "body_bonnet", "body_windscreen", "body_roof",
                  "body_vent_flap_L", "int_floor_L", "int_seat_base", "chassis", "body_grille_panel", "int_handbrake"],
          (0, CY, 0), (0, -1, 0), see, skip=["vent_arm_L", "vent_arm_R"], face=(0.80, 0.14, 0.03))
    s.xray("near", ["body_wing_L", "body_door_L", "body_side_L", "body_sill_L", "int_seat_FL", "int_steering_wheel",
                    "int_belt_FL", "int_pedals", "anc_battery", "anc_brake_servo", "anc_clutch_master"], see)
    s.glow("flaps", ["body_vent_flap_L", "body_vent_flap_R"],
           [(0, 0.9), (t(0, end=True), 0.9), (c1, 0.5), (opn - 0.1, 0.5), (opn + 0.2, 1.0), (t(2), 0.7), (t(2, "just"), 0),
            (t(2, "lid") - 0.2, 0), (t(2, "lid") + 0.05, 0.9), (t(4, "they"), 0.9), (end, 0.9)], power=0.85)
    s.glow("lever", ["int_vent_lever_L", "int_vent_lever_R"], [(c1 - 0.01, 0), (c1, 1.3), (t(1, "cab"), 1.0), (t(2), 0)], power=2.2)
    s.tag("VENT LEVER", c1 + 0.12, t(1, "flap") + 0.05, (0.760, -0.095, 1.315), key="vent_arm_L", side="right", dy=-170)
    s.tag("FLAP", opn - 0.1, t(1, "straight"), (0.625, CY, 1.300), key="body_vent_flap_L", side="left", dy=-170)
    # the wind, drawn on the section: under the flap, through the slot, over the dash into the cab
    s.flow("air", [(0.18, CY - 0.02, 1.335), (0.46, CY - 0.02, 1.312), (0.585, CY - 0.02, 1.300), (0.66, CY - 0.02, 1.302),
                   (0.735, CY - 0.02, 1.290), (0.83, CY - 0.02, 1.310), (0.93, CY - 0.02, 1.375), (1.06, CY - 0.02, 1.52), (1.14, CY - 0.02, 1.72)],
           t(1, "and") - 0.10, c2 + 0.1, n=18, size=0.028, speed=0.75, up=(0, -1, 0), strength=0.9)

    from why_dummy import Dummy                              # somebody to feel it
    d = Dummy(s, "rider", (1.25, 0.42, 1.185), (-1, 0, 0), foot=0.80, belt="chest", splay=0.12, knee=-0.02, recline=9, reach=0.48)
    d.play(c1, c2 + 0.35, lean=s_track([(0, 0), (t(1, "blows"), 0), (t(1, "blows") + 0.35, -7), (end, -7)]), drop=0.0)
    s.tag("OUTSIDE", t(1, "blows") + 0.05, t(2) + 0.15, (0.36, CY, 1.52), side="word")
    s.tag("CAB", t(1, "into") - 0.05, t(2) + 0.15, (0.93, CY, 1.66), side="word")

    # no fan, no ducts: the lids come off, one sees through
    of = s_track([(t(2, "hole") - 0.45, 0), (t(2, "hole") + 0.05, 1), (t(2, "lid") - 0.15, 1), (t(2, "lid") + 0.45, 0), (end, 0)])
    gone = t(4, "they") + 0.05
    up2 = s_track([(gone - 0.15, 0), (gone + 0.50, 1), (end, 1)])
    for sd in "LR":
        s.drift("body_vent_flap_" + sd, lambda tt: (-0.26 * of(tt) - 0.5 * up2(tt), 0, 0.22 * of(tt) + 0.75 * up2(tt)))
    # 2007: the flaps are gone, a blank panel with their outline stays, under the taller bonnet of the later car
    stay = end + 1.0                                         # past the last frame: at `end` they would pop back for one frame
    s.hide(["body_vent_flap_L", "body_vent_flap_R"], gone + 0.50, stay)
    for sd, y in (("L", -0.37), ("R", 0.37)):
        blank(s, sd, y, gone - 0.15, stay)
    later_bonnet(s, t(4, "then") + 0.2, end)             # it sinks back by itself before the loop
    s.stamp("2007", t(4, "2007") - 0.1, t(4, end=True) + 0.2, "amber", "FLAPS GONE")

    s.sfx("release", 0.05, size=0.5)
    s.sfx("ratchet", lev, size=0.6)
    s.sfx("release", opn - 0.1, size=0.6)
    s.sfx("whoosh", t(1, "wind") - 0.1, t(1, "cab") + 0.3, size=0.9)
    s.sfx("sub", t(2, "hole") - 0.3, t(2, "hole") + 0.2, size=0.5)
    s.sfx("release", gone - 0.1, size=0.6)
    s.sfx("whoosh", gone - 0.1, gone + 0.5, size=0.6)
    s.sfx("sub", t(5, "outline") - 0.1, t(5, "outline") + 0.3, size=0.4)

    s.light = [(0, 0.45), (c1 - 0.01, 0.45), (c1, 0.30), (t(2) + 0.6, 0.3), (t(3), 0.45), (t(5) + 0.6, 0.3), (end, 0.45)]
    s.cam(0.0, -152, 17, 6.4, (0.80, 0, 1.10))
    s.cam(0.9, -156, 18, 4.0, (0.66, 0, 1.28))
    s.cam(c1 - 0.02, -164, 19, 2.9, (0.62, -0.02, 1.31))
    s.cam(c1, -50, 28, 0.62, (0.738, -0.115, 1.285), cut=True)
    s.cam(lev + 0.35, -54, 27, 0.58, (0.735, -0.125, 1.285))
    s.cam(opn - 0.05, -84, 16, 0.66, (0.680, -0.32, 1.300))
    s.cam(t(1, "wind"), -86, 13, 0.74, (0.690, -0.35, 1.305))
    s.cam(t(1, "into") + 0.1, -88, 11, 1.72, (1.000, -0.35, 1.440))
    s.cam(t(1, end=True), -89, 11, 1.82, (1.010, -0.35, 1.450))
    s.cam(t(2) + 0.35, -97, 14, 1.80, (0.900, -0.34, 1.400))
    s.cam(t(2, "ducts"), -134, 14, 2.1, (0.64, -0.22, 1.32))
    s.cam(t(2, "hole"), -152, 9, 1.55, (0.62, -0.28, 1.32))
    s.cam(t(2, end=True), -158, 10, 1.65, (0.62, -0.28, 1.32))
    s.cam(t(3) + 0.8, -134, 13, 6.2, (1.0, 0, 1.0))
    s.cam(t(3, end=True), -138, 13, 6.2, (1.0, 0, 1.0))
    s.cam(t(4, "2007"), -158, 17, 2.9, (0.60, 0, 1.31))
    s.cam(t(4, end=True), -163, 17, 2.6, (0.60, 0, 1.31))
    s.cam(t(5, "later"), -158, 14, 1.6, (0.64, -0.30, 1.31))
    s.cam(t(5, "outline"), -150, 13, 1.2, (0.64, -0.35, 1.31))
    s.cam(t(5, end=True), -145, 13, 1.15, (0.64, -0.35, 1.31))
    s.cam(end, -152, 17, 6.4, (0.80, 0, 1.10))


def later_bonnet(s, t0, t1):
    """The 2007 bonnet: the same skin with a raised middle (for the taller engine)."""
    import bmesh
    import bpy
    src = bpy.data.objects["bonnet_skin"]
    # rebuilt as a fine grid that follows the outer skin
    mw = src.matrix_world
    pts = [mw @ v.co for v in src.data.vertices]
    x0, x1 = -0.505, 0.600

    def step(u):
        u = min(1.0, max(0.0, u))
        return u * u * (3 - 2 * u)
    dg = bpy.context.evaluated_depsgraph_get()
    ev = src.evaluated_get(dg)
    inv = mw.inverted()
    bm = bmesh.new()
    nx, ny = 70, 72
    rows = []
    for i in range(nx + 1):
        x = x0 + (x1 - x0) * i / nx
        row = []
        for j in range(ny + 1):
            y = -0.47 + 0.94 * j / ny
            ok, loc, nrm, _ = ev.ray_cast(inv @ Vector((x, y, 2.0)), inv.to_3x3() @ Vector((0, 0, -1)))
            z = (mw @ loc).z if ok else max(p.z for p in pts)
            k = step((0.455 - abs(y)) / 0.050) * step((x - x0) / 0.10) * step((x1 - x) / 0.07)
            row.append(bm.verts.new((x, y, z - 0.004 + 0.034 * k)))
        rows.append(row)
    for a, b in zip(rows, rows[1:]):
        for j in range(ny):
            bm.faces.new((a[j], b[j], b[j + 1], a[j + 1]))
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    if sum(f.normal.z for f in bm.faces) < 0:
        bmesh.ops.reverse_faces(bm, faces=bm.faces)
    ob = s.obj("bonnet_2007", bm, src.data.materials[0], smooth=True)
    from mathutils import Quaternion
    s.poses(ob, lambda tt: (Vector((0, 0, -0.05 * (1 - ease(tt, t0, 0.5)) - 0.05 * ease(tt, t1 - 0.55, 0.4))), Quaternion(), 1.0),
            t0, t1, fade=0.001)


def blank(s, sd, y, t0, t1):
    """The later bulkhead: the opening closed, the shape of the flap still pressed into the sheet."""
    import bmesh
    from mathutils import Quaternion
    body = __import__("bpy").data.objects["vent_flap_" + sd].data.materials[0]
    x = 0.640
    bm = bmesh.new()

    def rr(w, h, r, n=6):
        import math
        out = []
        for cx, cz, a0 in ((w - r, h - r, 0), (-w + r, h - r, 90), (-w + r, -h + r, 180), (w - r, -h + r, 270)):
            for k in range(n + 1):
                a = math.radians(a0 + 90 * k / n)
                out.append((cx + r * math.cos(a), cz + r * math.sin(a)))
        return out
    # from the outer edge in: flat sheet, step up, raised field
    loops = []
    for w, h, r, dx in ((0.232, 0.037, 0.010, 0.0), (0.222, 0.0335, 0.012, 0.0), (0.2185, 0.030, 0.011, -0.0035),
                        (0.205, 0.0205, 0.008, -0.0035), (0.201, 0.0175, 0.007, -0.0005)):
        loops.append([bm.verts.new((dx, p, q)) for p, q in rr(w, h, r)])
    for a, b in zip(loops, loops[1:]):
        n = len(a)
        for i in range(n):
            bm.faces.new((a[i], a[(i + 1) % n], b[(i + 1) % n], b[i]))
    bm.faces.new(loops[-1])
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    if sum(f.normal.x * f.calc_area() for f in bm.faces) > 0:
        bmesh.ops.reverse_faces(bm, faces=bm.faces)
    ob = s.obj("blank_" + sd, bm, body)
    s.poses(ob, lambda tt: (Vector((x - 0.0065, y, 1.306)), Quaternion(), 1.0), t0, t1, fade=0.01)
    bm = bmesh.new()                                         # its edge lights up on the word
    a, b = ([bm.verts.new((0, p, q)) for p, q in rr(w, h, r)] for w, h, r in ((0.2235, 0.0345, 0.012), (0.2165, 0.0285, 0.010)))
    for i in range(len(a)):
        bm.faces.new((a[i], a[(i + 1) % len(a)], b[(i + 1) % len(a)], b[i]))
    ln = s.obj("outline_" + sd, bm, s.mat("why_line", AMBER, 0.5, 0, 1.3))
    s.poses(ln, lambda tt: (Vector((x - 0.0105, y, 1.306)), Quaternion(), 1.0), s.t(5, "outline") - 0.1, t1 - 0.1, fade=0.01)


SCENES = dict(seats=seats, handbrake=handbrake, ball=ball, flaps=flaps)
