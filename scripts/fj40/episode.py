"""Episode script for the Toyota Land Cruiser FJ40 tear-down: title, the hook, order of the acts,
axle stands. Timing, camera stations and the floor layout are the shared ones of director_base.py."""
from director_base import *  # noqa: F401,F403
from director_base import R

TITLE = "TOYOTA LAND CRUISER FJ40"
SUBTITLE = "2F   ·   1977   ·   COMPLETE TEAR-DOWN"    # vent panes, square mirrors: from 08/1976; cowl vent: gone in 1978
CAR = (1.20, 0.0, 0.95)          # what the camera looks at while the car is whole

# --- the hook: the first seconds, before any title. The car bursts into its units and snaps back.
HOOK = dict(
    t_start=0.50, t_out=0.80, t_hold=1.20, t_back=0.88, t_rest=0.55,   # out + hold + back = 5 beats of the track
    spread=2.2, spread_y=3.3, lift=1.7, push=0.25, inner=0.5,
    drift=0.14,      # the cloud keeps opening while it hangs
    rise=0.9,        # what sits near the floor comes up clear of the title
    offset={"wheel_FL": (0.0, 0.9, 0.55)},   # ... and the near front wheel moves out from behind it
    cam=[dict(az=-143, el=9.0, r=8.2, lens=40, tgt=CAR),
         dict(az=-134, el=17.0, r=12.2, lens=35, tgt=(1.2, 0.0, 1.30)),
         dict(az=-128, el=17.0, r=11.8, lens=35, tgt=(1.2, 0.0, 1.30)),
         dict(az=-121, el=9.5, r=8.6, lens=40, tgt=CAR)],
)

# --- the track (audio/fj40/seventh_mile.mp3), as measured: 104.07 BPM, bar 0's downbeat at 0.18 s,
# 72 bars, the closing chord on the downbeat of bar 71. The file fades in over its first 0.2 s and
# bars 4-7 drop to a breakdown, so the film starts on bar 8 (the full groove, a clear kick) with
# the end of bar 7 as a pickup, right on the burst. animate.py pads the chassis hold so that the
# car slams together on a downbeat and writes the plan for music_loop.py.
# loop: the bars repeated to fill the film - 16 and 56 because the band plays both downbeats the
# same 45 ms ahead of the average grid, so the jump adds no drift; tags: bars allowed between the
# slam and the closing hit.
MUSIC = dict(bar=2.30605, first=0.18, start_bar=8, hit_bar=71, loop=(16, 56), tags=(3,),
             t0=HOOK["t_start"])

EXPLODE_CLEAR = True     # exploded units are pushed apart until no part sits inside another

# --- intro: beauty shots of the complete car, shorter than the pilot's (the hook came first)
INTRO = [   # one shot: it ends where the first part is filmed from
    (3.4, dict(az=-165, el=20.0, r=8.5, lens=40, tgt=(1.20, 0.0, 0.90)),
          dict(az=-141, el=11.0, r=9.2, lens=40, tgt=CAR, shift=1.15)),
]
T_TITLE = (0.15, 2.7)
T_INTRO_OVERLAP = 0.9    # the bonnet starts to lift while the shot is still settling

# --- pace (what the second review asked for): flights slow enough to follow, the next part
# starts only when the last one is nearly down, shorter holds, and a part leaving in a group
# waits clear of the car with its name before it goes.
T_LIFT = 0.55
T_FLY = 1.25
T_FLOOR = 1.45
T_OVERLAP = 0.90
T_HOLD = 3.0
T_HOLD_STRIP = 2.0
T_HOLD_EXPL = 2.2
HOLD_FEW = 0.7
T_SUB_HOLD = 3.2
T_BATCH_TAIL = 1.5
T_BATCH_STAGGER = 0.33
T_BATCH_HOVER = 1.3
BATCH_FAR_RISE = 0.6

# --- staging (what the first draft's review asked for): the picture is never still while a part
# is on show, the camera takes its time over a long swing, small parts come nearer, leaders end
# on the part and a name tag shows only while its part is in view.
T_CAM_MOVE = 1.2
CAM_MOVE_RATE = 22.0
CAM_LIVE = dict(az=9.0, az_period=17.0, el=2.0, el_period=27.0, push=0.05, push_period=12.0)
SHOW_YAW = -12.0
SHOW_SWING = dict(amp=24.0, rate=12.0, period=5.0)
D_MIN_SHOW = 1.5
LABEL_ANCHOR = True
TAG_VIS = True
# --- the hall and the finish (review of the published frames, 21.12.2026): the pale car stood on a
# floor as light as itself (side 191 vs floor 170 of 255), the blotches read as dried puddles, the
# tubes lit the floor as much as the car and the paint had nothing to mirror. Darker even floor,
# softer blotches, dimmer ceiling and lines, weaker tubes near the car, two side panels for the paint.
# Chosen on stills against the old hall. No saturation boost: it turned the amber lamps red.
SCENE = dict(floor=dict(base=(0.034, 0.034, 0.0335), dark=(0.025, 0.025, 0.0245), r0=0.26, r1=0.36,
                        mix=0.15, ramp=(0.2, 0.85), spec=0.25, top=(0.115, 0.115, 0.113)),
             ceil=0.5, line=(0.50, 0.7), near_w=160.0,
             strips=dict(w=90.0, size=(8.0, 0.7), dy=7.5, z=2.0),
             show_w=160.0,                 # the lamp on the part on show: more turns black rubber grey
             top_w=(95.0, 50.0, 8.0))      # the shot from above: even light
SHOW_FACE = {"ax_halfshaft_*": (-1.0, 0.0, 0.0)}      # side on, not end on
LAY_FLAT = ("int_steering_wheel", "int_sun_visor_*")
STYLE = dict(shade=0.42, shade_flat=(0.50, 0.66), text_shadow=(0.8, 18), shade_bridge=45, shade_fade=16, tag_gap=90, edge_fade=True, fade_out=1.0)

# --- what the review of the whole draft asked for
CAPTION_LATE = 0.6       # the caption waits until the part is nearly at its show place: it used to lie on it
FLOOR_EASE = "smooth"    # shown parts cross to the floor without the burst of speed in the middle ...
FLY_OVER = "feature"     # ... and over what still stands, never through its outline
T_HOLD = 3.4
SHOW_FILL = 0.66         # parts on show a little bigger ...
SHOW_LONG = 0.77         # ... and long thin ones (springs, axles) bigger still
CAM_FOLLOW = dict(margin=0.09, wait=1.3, back=2.2, turn=0.45, zoom=1.15)   # heavy units land in front of the nose, out of frame: the camera looks that way
T_STAY = 3.6             # the bare frame and its caption get their time ...
STAY_PAD_MIN = 0.0       # ... and the bar alignment may only add to it
T_FINALE_CLEAN = 5.5     # the layout alone for longer before the count covers its bottom rows
# the track's closing chord can come 3, 4 or 5 bars after the slam; MUSIC allows only 3 (6.9 s), so
# that it sounds while the end title is up. The chassis hold stretches to make that so: when the
# film's length changes, trim these two until "added to the chassis hold" is a second or two
T_FINALE_HOLD = 13.7
T_REASSEMBLE = 9.6
FINALE_FILL = 0.84       # the push-in must not cut the outer rows
T_END_TITLE = 7.2        # the closing title is still up on the track's last chord
T_END_HOLD = 10.5
# the floor just beyond the car's nose stays empty: from the camera's side it is the backdrop of
# the part on show, and a white roof cap or a pale panel lying there swallows it
FIELDS = dict(FIELDS, R=(1.60, 10.40, 1.75, 11.60), X=(-8.40, 10.40, 11.90, 16.0))  # noqa: F405
STATIONS = dict(STATIONS, high_side=dict(az=-98, el=21.0, r=9.8, lens=40, shift=1.15),
                # the bare chassis is small: the camera comes closer for the running gear
                low_left=dict(az=-120, el=9.0, r=7.6, lens=40, shift=1.15),
                # the frame alone, well to the left of its caption
                chassis=dict(az=-128, el=12.0, r=7.4, lens=40, shift=-1.25))  # noqa: F405

# --- the acts, in order. Patterns are matched against TOP-LEVEL assembly keys. ---------------
# kind: feature = flies to the camera, caption with specs (strip=True: then comes apart)
#       batch   = everything matching leaves together, straight to the floor, name tags only
#       stay    = stays where it is (the chassis), caption, then settles onto the floor
ACTS = [
    # --- outside in: what hangs on the body
    # the camera works its way round the car in one direction and back, never across it; the
    # right-hand door and hardtop side wait until the cab is open, so that they are seen to leave
    R("body_bonnet", cam="front_left", strip=True),
    R("body_door_L", cam="left", strip=True),
    R("wheel_spare", cam="rear_left", strip=True),
    R(["body_spare_carrier", "bumper_rear"], "batch", cam="rear_left"),
    R("body_rear_door_L", cam="rear_left", strip=True),
    R("body_rear_door_R", "batch", cam="rear_left"),
    # the white cap lies behind the car, not behind the parts on show, and flies there over the car
    R("body_roof", cam="high_side", field="R", over=True, strip=True),
    # the belts hang from the hardtop sides: they leave first, or stand in the air
    R("int_belt_*", "batch", cam="left"),
    R("body_hardtop_L", cam="left", strip=True),
    R(["body_hardtop_R", "body_door_R"], "batch", cam="high_side"),
    # the wiper motor bolts under the cowl cover, which leaves with the windscreen
    # and the visors and the mirror are screwed to its frame
    R(["anc_wiper_motor", "int_sun_visor_*", "int_mirror"], "batch", cam="front_left"),
    R("body_windscreen", cam="front_left", strip=True, face=(-1.0, 0.0, 0.25)),
    # --- cab
    R("int_seat_FL", cam="left", strip=True),
    R(["int_seat_FR", "int_jump_seat_*", "int_mat_*", "int_roll_bar"], "batch", cam="left"),
    R("int_steering_wheel", cam="left", strip=True),
    R("int_instrument_panel", cam="left", strip=True, sub=["int_ip_speedo"]),
    R("int_dash", cam="left", strip=True),
    # the speedometer cable runs through the tub: it leaves before the shell does
    R(["int_steering_column", "int_pedals", "int_handbrake", "int_heater", "int_tunnel", "int_*", "trn_speedo_cable"],
      "batch", cam="left"),
    R("fuel_tank", cam="left"),
    # --- under the bonnet first: battery, air cleaner, coil and the rest sit on the inner wings,
    # and would hang in the air if the wings left before them
    R(["anc_cooling_hoses", "anc_heater_hoses", "anc_washer_bottle", "anc_horn", "anc_coil",
       "anc_voltage_regulator"], "batch", cam="high_left"),
    R("anc_air_cleaner", cam="high_left", strip=True),
    R(["anc_battery", "anc_brake_servo", "anc_clutch_master", "anc_throttle_rod"], "batch", cam="high_left"),
    # --- front end
    R("body_wing_L", cam="front_left", strip=True, sub=["body_lamps_F_L"]),
    R(["body_wing_R", "bumper_front", "ax_steering_shaft"], "batch", cam="front_left"),
    R("body_bib", cam="front", strip=True, sub=["body_headlamp_L"]),
    R("anc_radiator", cam="front", strip=True),
    # --- the welded shell comes off the frame in one piece, and goes to the floor over the frame
    R("body_tub", cam="left", strip=True, sub=["body_lamps_R_L"], over=True),
    # --- powertrain: what hangs on it and runs along the frame first, then the engine and the boxes
    R(["trn_propshaft_*", "trn_vacuum_pipes", "anc_*"], "batch", cam="left", keep=["anc_exhaust"]),
    R("anc_exhaust", cam="left", strip=True, follow=False),   # the engine leaves next: the camera stays with it
    R("eng_engine", cam="front_left", strip=True,
      stack=dict(clear=["eng_piston_*", "eng_pushrods"], up=["eng_head_gasket", "eng_head", "eng_valve_cover"],
                 down=["eng_crankshaft", ["eng_main_caps", "eng_oil_pump"], "eng_sump"]),
      sub=["eng_carburettor", "eng_head", "eng_crankshaft", "eng_piston_1", "eng_distributor"]),
    R("trn_gearbox", cam="left", strip=True, sub=["trn_mainshaft", "trn_clutch"]),
    R("trn_transfer", cam="left", strip=True, sub=["trn_brake"]),
    # --- running gear (the chassis goes onto stands before the wheels come off: STANDS_BEFORE)
    R("wheel_FL", cam="low_left", strip=True),
    R("wheel_*", "batch", cam="low_left"),
    R("ax_shock_*", "batch", cam="low_left"),
    R(["ax_steering_box", "ax_drag_link", "ax_centre_arm", "ax_relay_rod", "ax_track_rod",
       "ax_steering_damper"], "batch", cam="low_left"),
    R("ax_spring_FL", cam="low_left", strip=True),
    R("ax_spring_*", "batch", cam="low_left"),
    R("ax_front_axle", cam="low_left", strip=True, sub=["ax_front_diff", "ax_knuckle_FL", "ax_halfshaft_FL"]),
    R("ax_*", "batch", cam="low_left", keep=["ax_rear_axle"]),
    R("ax_rear_axle", cam="left", strip=True, sub=["ax_rear_diff", "ax_brake_RL"]),
    R("chassis", "stay", cam="chassis"),
]
# anything no rule catches is sent off in a batch just before this act
UNMATCHED_BEFORE = "trn_propshaft_*"

# --- axle stands: slide under the chassis before this act, leave when the chassis is set down.
# The leaf springs lie under the rails, so the stands go between the front and rear springs.
STANDS_BEFORE = "wheel_FL"
STANDS_AT = ((0.72, -0.335), (0.72, 0.335), (1.56, -0.335), (1.56, 0.335))   # x, y under the rails
STANDS_PARK = (0.55, 1.42, 0.40)       # where they wait: first x, y, spacing along x
