"""Vertical Shorts cut from the Defender 90 episode: which moments, how the 9:16 frame is
divided, timing. Pure data, no bpy (imported by shorts.py and shorts_overlay.py).

A short takes one moment of the tear-down and loops: the part comes out of the car, is shown
and taken apart in the upper half of the frame, then goes back, so the last frame is the first.
Everything removed earlier in the long video already lies on the floor, exactly as it does there.
"""

W, H = 1080, 1920
BRAND = "UNBOLTED"
CTA = "Watch the full teardown"
LENS = 45

# --- how the frame is divided (fractions of the frame; y is measured from the top) -----------
# YouTube covers the top ~10 %, the bottom ~20 % and a column of buttons on the right of the
# lower half, so type lives at 13-29 %, the part at 29-62 % and the car at 64-80 %.
CAR_OPEN = dict(y=0.565, w=0.88, h=0.34)    # first and last frame: the car fills the frame
CAR_SHOW = dict(y=0.69, w=0.72, h=0.17)     # while a part is on show the car sinks to the bottom (wheels
                                            # above the title band of the app, which starts at 80 %)
PART = dict(y=0.455, w=0.76, h=0.29)        # one unit on show
PART_EXPL = dict(y=0.455, w=0.74, h=0.32)   # ... taken apart
SUB = dict(y=0.455, w=0.60, h=0.24)         # one inner part brought forward
CAR_END = dict(y=0.60, w=0.90, h=0.36)      # reassembly: the finished car
FIN_TOP = dict(y=0.52, w=0.93, h=0.74)      # reassembly: top shot of everything on the floor

CAM_Z_MAX = 2.5      # the camera never stands higher than this (m)
CLEAR = 3.1          # a part on show stays this far in front of the camera-to-car distance (m)
TURN = 20.0          # degrees a part turns to either side while on show
GROW = 0.10          # and it comes this much closer over its show: the picture never stands still
SUB_TURN = 22.0      # degrees an inner part turns to either side while it is brought forward
SUB_ROLL = 30.0      # ... and rolls about its own long axis, so a crankshaft shows its throws
DRIFT_AZ = 2.5       # camera sways this many degrees over the short (one full period, so it loops)

# --- timing (seconds); tighter than the long video --------------------------------------------
T_PRE = 0.10         # still frame before anything moves
T_LIFT = 0.45
T_FLY = 0.80
T_HOLD = 0.40        # on show before it comes apart
T_HOLD_SOLO = 3.00   # on show when it does not come apart: two spec lines
T_EXPLODE = 0.75
T_HOLD_EXPL = 1.90   # name tags on the pieces: long enough to read four of them
T_SUB_FLY = 0.55
T_SUB_HOLD = 1.90    # a title and one spec line: ~3 s on screen with the flights
T_SUB_BACK = 0.60
T_IMPLODE = 0.55
T_HOME_FLY = 0.75
T_HOME_SEAT = 0.35
T_NEXT = 0.25        # in a sequence the next part starts this long after the one before leaves for home
T_PULL = 0.40        # a unit that sits in a housing slides out of it before it lifts (spec "pull")
T_POST = 0.50        # the button to the long video stays up ~3.5 s
T_FIN_TOP = 1.0     # finale: everything on the floor from above; the count title stays up into the flight
T_FIN_RE = 4.2
T_FIN_HOLD = 1.4    # the finished car; the end title comes up just before it closes

# --- the shorts ----------------------------------------------------------------------------------
# parts: TOP-LEVEL assembly keys, in the order they leave (the last one goes straight back into
#        the car, earlier ones wait on the floor and fly back at the end)
# sub:   inner parts brought forward one by one after the unit comes apart
# cam:   az as in director.py (0 = from behind, -90 = from the car's left, +-180 = from the front),
#        el = how high the camera stands above the car's centre, in degrees
# strip: False = shown whole, not taken apart; or {unit key: False} for some of the units
# start: where the loop opens: "burst" (default) = four frames before the first part
#        comes apart, so the busiest moment is the hook; "car" = on the car, before anything moves; or a frame number,
#        picked on the render: the part already moving and large in the frame (as it leaves the car
#        or as it flies apart). "burst" opened the published Shorts on a still part: 70 % swiped away
# pull:  {assembly key: [(dx, dy, dz), ...]} the way (metres from where it sits) it slides out of a
#        housing before it lifts: the engine's flywheel and clutch sit in the gearbox bell housing,
#        its sump over the front axle. Found with scripts/collide.py
# whole: True = nothing is on the floor yet, the car is complete
# spread: {assembly key: factor, or (dx, dy, dz) metres added} to how far that piece moves out
#        when its unit comes apart
# twist: {assembly key: ((x, y, z) axis, degrees)} a piece turns as it comes off, in its unit's frame
# sub_leave: {inner part key: [its piece keys]} pieces that stay in the pile while it is brought
#        forward (it comes forward whole otherwise)
# zone:  dict(w=..., x=...), or {unit key: dict(...)}: changes to the zone a unit is fitted into, whole and apart (x: its centre
#        across the frame): presented 3/4 on, a long axle has its near end much larger, and that end
#        swings out of the frame as it turns
# rows:  {assembly key: [spec names]} to pick the spec lines shown instead of the first ones (then
#        no part count is added: two lines are all a viewer reads while it is on show)
SHORTS = {
    "engine": dict(parts=["eng_engine"], cam=dict(az=-141, el=8.0),
                   sub=["eng_turbo", "eng_crankshaft", "eng_piston_1"],
                   rows={"eng_engine": ["Power"]}, pull={"eng_engine": [(-0.06, 0.0, 0.0), (-0.10, 0.0, 0.025)]},
                   # the turbo's oil pipes end in the air once the turbo leaves the engine
                   sub_leave={"eng_turbo": ["eng_turbo_oil_pipes"]}),
    "tub": dict(parts=["body_tub"], cam=dict(az=-52, el=9.0), start=23),
    "doors_roof": dict(parts=["body_door_L", "body_roof"], cam=dict(az=-122, el=9.0), whole=True,
                       rows={"body_door_L": ["Construction", "Hinges"], "body_roof": ["Material", "Feature"]},
                       # the roof is shown whole: taken apart from below the car park ceiling its
                       # headlining hangs into the cab and the Alpine light panes read as black slabs
                       strip={"body_roof": False},
                       # the window frame flies up behind the type
                       spread={"body_door_top_L": 0.6},
                       titles={"body_door_L": "Left front door"},
                       # the trim casing and the glass hide behind the skin from this side
                       tags={"body_door_L": {"body_door_top_L": "Window frame", "body_mirror_L": "Door mirror",
                                             "body_door_handle_L": "Door handle", "body_door_hinges_L": "Hinges"}}),
    # whole: the wheel comes off the complete car, not off the bare chassis of the long video at
    # that point: a viewer swiping past must see a Defender in the first frame
    "wheel": dict(parts=["wheel_FL"], cam=dict(az=-128, el=6.0), whole=True, start=23,
                  # the rim is named too; the tyre's tag points at its outer sidewall, not into the air
                  tags={"wheel_FL": {"wheel_FL_tyre": "Tyre", "wheel_FL": "Wheel Rim", "wheel_FL_nuts": "Wheel nuts"}},
                  tag_at={"wheel_FL_tyre": (0, -0.10, 0.30), "wheel_FL": (0, -0.08, 0.12)}),
    "gearbox": dict(parts=["trn_gearbox", "trn_transfer"], cam=dict(az=-108, el=7.0),
                    sub=["trn_mainshaft", "trn_tc_diff"], start=50,
                    # taken apart, the R380's bell housing end ran off the left edge of the frame
                    zone={"trn_gearbox": dict(w=0.66, x=0.57)},
                    # the film lowers them; with the engine gone they go up, the R380 first sliding
                    # forward off the transfer box input so its mainshaft does not cut through it
                    out={"trn_gearbox": (0, 0, 1), "trn_transfer": (0, 0, 1)},
                    pull={"trn_gearbox": [(-0.27, 0, 0)]}, seat_last=["trn_gearbox"]),
    "axle": dict(parts=["ax_front_axle"], cam=dict(az=-146, el=7.0),
                 sub=["ax_front_diff", "ax_swivel_FL", "ax_halfshaft_FL"], zone=dict(w=0.66, x=0.40), start=260,
                 # lowered a little, rolled forward out from under the chassis, then up; the radius arms
                 # swing down on their chassis bushes out of its way (dropped to the floor, it cut through them)
                 out={"ax_front_axle": (0, 0, 1)}, t_pull=1.0,
                 pull={"ax_front_axle": [(0, 0, -0.10), (-0.9, 0, -0.10)]},
                 swing={"ax_front_axle": [("ax_radius_arm_L", (0.85, -0.369, 0.447), (0, 1, 0), -18),
                                          ("ax_radius_arm_R", (0.85, 0.369, 0.447), (0, 1, 0), -18)]}),
    # loop: a still camera from the side (daz degrees round from cam, r times zoom), made into a seamless
    # forward-and-back loop by shorts_loop.py; without it, the top shot and a moving camera
    "reassembly": dict(kind="finale", cam=dict(az=-141, el=8.0), loop=dict(daz=-12.0, zoom=1.06)),
}
