"""Episode script for the Defender 90 tear-down: title, order of the acts, axle stands.
Timing, camera stations and the floor layout are the shared ones of director_base.py."""
from director_base import *  # noqa: F401,F403
from director_base import R

TITLE = "LAND ROVER DEFENDER 90"
SUBTITLE = "300Tdi   ·   1994 – 1998   ·   COMPLETE TEAR-DOWN"
CAR = (1.25, 0.0, 0.95)          # what the camera looks at while the car is whole

# --- the acts, in order. Patterns are matched against TOP-LEVEL assembly keys. ---------------
# kind: feature = flies to the camera, caption with specs (strip=True: then comes apart)
#       batch   = everything matching leaves together, straight to the floor, name tags only
#       stay    = stays where it is (the chassis), caption, then settles onto the floor
ACTS = [
    # --- outside in: body
    R("wheel_spare", cam="rear_left", strip=True),
    R("body_bonnet", cam="front_left"),
    R("body_door_L", cam="left", strip=True),
    R(["body_door_R", "body_sill_*"], "batch", cam="left"),
    R("body_rear_door", cam="rear_left", strip=True),
    R("body_roof", cam="front_left"),
    R("body_side_*", "batch", cam="left"),
    R("body_windscreen", cam="front_left", strip=True),
    # --- cab
    R("int_seat_FL", cam="left", strip=True),
    R(["int_seat_FR", "int_belt_*", "int_bench_*", "int_mat_*"], "batch", cam="left"),
    R("int_steering_wheel", cam="left", strip=True),
    R("int_instrument_panel", cam="left", strip=True, sub=["int_ip_speedo"]),
    R("int_facia", cam="left"),
    R(["int_steering_column", "int_pedals", "int_handbrake", "int_tunnel", "int_seat_base", "int_floor_*",
       "int_*"], "batch", cam="left"),
    R("body_tub", cam="rear_left", strip=True),
    # --- front end
    R("body_wing_L", cam="front_left", strip=True, sub=["body_lamps_F_L"]),
    R(["body_wing_R", "bumper_front"], "batch", cam="front_left"),
    R("body_grille_panel", cam="front", strip=True),
    R("anc_cooling_pack", cam="front", strip=True, sub=["anc_radiator"]),
    R(["anc_cooling_hoses", "anc_expansion_tank", "anc_washer_bottle", "anc_pas_reservoir", "anc_horn",
       "anc_fuel_filter"], "batch", cam="front_left"),
    R("anc_air_cleaner", cam="front_left"),
    R(["anc_battery", "anc_heater", "anc_brake_servo", "anc_clutch_master", "anc_wiper*", "anc_*"],
      "batch", cam="front_left", keep=["anc_exhaust"]),
    R("body_bulkhead", cam="front_left", strip=True),
    # --- powertrain: what hangs on it first, then the engine and the boxes behind it
    R("trn_propshaft_*", "batch", cam="left"),
    R("anc_exhaust", cam="left", strip=True),
    R("eng_engine", cam="front_left", strip=True,
      sub=["eng_turbo", "eng_head", "eng_injection_pump", "eng_crankshaft", "eng_piston_1", "eng_timing"]),
    R("trn_gearbox", cam="left", strip=True, sub=["trn_mainshaft", "trn_bellhousing"]),
    R("trn_transfer", cam="left", strip=True, sub=["trn_tc_diff", "trn_brake"]),
    R(["fuel_tank"], "batch", cam="left"),
    # --- running gear (the chassis goes onto stands before the wheels come off: STANDS_BEFORE)
    R("wheel_FL", cam="low_left", strip=True),
    R("wheel_*", "batch", cam="low_left"),
    R(["ax_spring_*", "ax_shock_*"], "batch", cam="low_left"),
    R(["ax_steering_box", "ax_steering_shaft", "ax_drag_link", "ax_track_rod", "ax_steering_damper",
       "ax_panhard"], "batch", cam="low_left"),
    R("ax_front_axle", cam="low_left", strip=True, sub=["ax_front_diff", "ax_swivel_FL", "ax_halfshaft_FL"]),
    R(["ax_radius_arm_*", "ax_trailing_arm_*", "ax_aframe", "ax_*"], "batch", cam="low_left",
      keep=["ax_rear_axle"]),
    R("ax_rear_axle", cam="rear_left", strip=True, sub=["ax_hub_RL"]),
    R("chassis", "stay", cam="front_left"),
]
# anything no rule catches is sent off in a batch just before this act
UNMATCHED_BEFORE = "fuel_tank"

# --- axle stands: slide under the chassis before this act, leave when the chassis is set down
STANDS_BEFORE = "wheel_FL"
STANDS_AT = ((-0.62, -0.37), (-0.62, 0.37), (2.90, -0.37), (2.90, 0.37))   # x, y under the rails, ahead of the lashing eyes
STANDS_PARK = (0.55, 1.42, 0.40)       # where they wait: first x, y, spacing along x
