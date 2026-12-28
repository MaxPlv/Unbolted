"""How the interactive page groups the 911 and in what order it takes it apart. Plain data, no bpy (see webpage.py).

The model has 480 loose assemblies; in the film most of the small ones leave welded to the shell. On the page every one can be clicked, so
they are gathered in units a mechanic would name (a wiring loom, the refrigerant lines) and the shell, which has no chassis under it, stays to the end.
Patterns as in episode.py: "x" is a loose assembly, "engine/x" one that the model keeps inside the engine."""

BASE = "body_shell"             # what stays: this car has no frame

_BANK = ["cylinder_[{n}]", "piston_[{n}]", "rod_[{n}]", "head_[{n}]", "rocker_??_[{n}]", "cam_housing_{s}", "camshaft_{s}", "valve_cover_?_{s}", "chain_case_{s}", "chain_cover_{s}",
         "timing_chain_{s}", "chain_idler_{s}", "chain_tensioner_{s}", "chain_guides_{s}", "oil_return_{s}?", "cam_oil_line_{s}", "cam_oil_piece_{s}", "air_baffles_{s}", "cover_strip_{s}"]


def _bank(n, s):
    return ["engine/" + p.format(n=n, s=s) for p in _BANK]


def _u(key, *add, **kw):
    return dict(key=key, add=list(add), **kw)


def _made(key, label, group, out, *add, **info):
    return dict(key=key, label=label, group=group, out=out, info={}, add=list(add))


BUNDLES = [
    # --- the engine, in the systems it is built from; each of them can be opened on the page
    _u("exhaust_system", out=(0, 0, -1)),
    _made("injection", "Bosch K-Jetronic injection and intake", "powertrain", (-0.25, 0, 1), *["engine/" + k for k in (
        "air_filter*", "air_flow_sensor", "fuel_distributor", "intake_*", "throttle_*", "injection_lines", "cold_start_valve", "warm_up_regulator", "vacuum_*", "aux_air_*",
        "additional_air_valve", "fuel_lines_engine", "advance_hose", "brake_vacuum_hose")]),
    _made("cooling", "Cooling fan, alternator and engine tins", "powertrain", (1, 0, 0.35), *["engine/" + k for k in (
        "fan_*", "alternator", "air_guide", "engine_tins", "cover_plates_fan", "hot_air_socket", "heater_*", "blower_*")]),
    _made("ignition", "Ignition system", "powertrain", (-0.2, -0.8, 0.6), *["engine/" + k for k in ("distributor", "spark_plugs_*", "plug_connectors_*", "ignition_coil", "coil_lead", "leads_*")]),
    _u("ac_compressor", "engine/ac_*", out=(0.3, 0.6, 0.8)),
    _u("engine_bracket", "engine/engine_crossmember", "engine/engine_mount_*", out=(1, 0, 0)),
    _made("bank_L", "Left cylinder bank", "powertrain", (0, -1, 0), *_bank("123", "L")),
    _made("bank_R", "Right cylinder bank", "powertrain", (0, 1, 0), *_bank("456", "R")),
    _made("clutch", "Clutch", "transmission", (-1, 0, 0), "engine/clutch_disc", "engine/pressure_plate", "engine/starter_ring", "engine/release_bearing"),
    _u("engine", "injection", "cooling", "ignition", "ac_compressor", "engine_bracket", "bank_L", "bank_R", "clutch", "oil_suction_hose", "harness_engine", "ac_clutch_lead"),
    _u("gearbox", "speed_sender", "throttle_reverse_lever", "throttle_rod_engine", out=(-0.6, -0.2, 1)),

    # --- front
    _u("hood", "bonnet_ground_*", "harness_boot_lamp"),
    _u("boot_carpet", "boot_side_*"),
    _u("jack", "jack_strap"),
    _u("tool_bag", "tool_belt", "tool_tow_lug"),
    _u("battery", "battery_holddown", "battery_pole_cover", "battery_plus_clamp", "battery_ground"),
    _u("fuel_tank", "tank_ground"),
    _u("bumper_front", "bellows_front_*", "harness_turn_*", "lamp_washer_valve_*", "lamp_washer_hoses"),
    _u("front_apron", "front_spoiler"),
    _u("headlamp_L", "headlamp_ring_L", "headlamp_plug_L"),
    _u("headlamp_R", "headlamp_ring_R", "headlamp_plug_R"),
    _u("fender_L", "fender_seal_L", "front_side_L", "washer_lid"),
    _u("fender_R", "fender_seal_R", "front_side_R"),
    _u("washer_tank", "washer_tank_bracket", "lamp_washer_pump", "washer_fill_hose", "washer_pump", "washer_hoses", "washer_jet_*"),
    _u("ac_drier", "ac_hose_drier"),
    _u("filler_neck", "vent_tank"),
    _u("horn_L", "horn_bracket_L"),
    _u("horn_H", "horn_bracket_H"),
    _u("ac_condenser_front", "ac_condenser_blower", "ac_air_baffle"),
    _u("fresh_air_box", "fresh_air_[rmbs]*"),
    _made("heating", "Heating and defroster", "ancillaries", (-0.5, 0, 0.8), "heater_box_*", "defroster_nozzle_*", "defroster_sleeve_*", "hot_air_*", "fresh_air_hose_*", "fresh_air_drain",
          "vent_duct", "vent_duct_seal", "heater_cables", "heater_link_*", "heater_grommet", "heater_harness"),
    _u("brake_booster", "booster_bracket", "brake_push_rod", "connecting_lines", "harness_brake_fluid", "brake_switch_plugs"),
    _u("ac_evaporator", "ac_hose_evaporator", "ac_inlet", "ac_blower_resistor", "ac_harness_resistor", "ac_relay"),
    _made("ac_ducts", "Cold-air ducts", "ancillaries", (0.5, 0, 0.6), "ac_distributor*", "ac_connector", "ac_tee_*", "ac_hose_centre", "ac_hose_left", "ac_hose_right", "ac_bellows_*", "ac_warm_hose_*",
          "footwell_vent_*", "ac_footwell_outlet"),

    # --- cabin
    _u("windshield", "interior_mirror"),
    _u("sun_visor_L", "visor_block"),
    _u("door_L", "harness_door_L", "harness_mirror_L", "harness_window_motor_L", "mirror_cable_L"),
    _u("door_R", "harness_door_R", "harness_mirror_R", "harness_window_motor_R", "mirror_cable_R"),
    _u("rear_backrest_L", "rear_cushion_L", "belt_rear_L"),
    _u("rear_backrest_R", "rear_cushion_R", "belt_rear_R"),
    _u("gauge_cover", "gauge_*", "lamp_oxs"),
    _u("steering_column_tube", "column_cover_*", "steering_column_shaft", "switch_turn", "switch_wiper", "ignition_switch", "cruise_lever", "horn_contact", "key_contact", "harness_steering"),
    _u("dash_trim", "dash_cover_*", "knee_strip_*", "glove_*", "radio", "heater_control", "vent_centre", "vent_side_*", "defroster_[LR]", "switch_*", "ashtray*", "cigar_lighter", "warning_*",
       "harness_instruments", "wipe_interval_sender", "harness_hazard", "harness_light_switch", "ground_cable_ashtray", "sunroof_crank"),
    _u("centre_console", "ac_harness_console"),
    _u("pedal_bracket", "accelerator_pedal", "clutch_stop"),
    _u("belt_front_L", "belt_buckles"),
    _u("carpet_front_L", "pedal_board_L", "damping_mat_L", out=(0, -1, 0.25)),
    _u("carpet_front_R", "pedal_board_R", "damping_mat_R", out=(0, 1, 0.25)),
    _u("roof_lining", "interior_light_*", "harness_interior_lights"),
    _u("sunroof_gear", "sunroof_gear_support", "sunroof_motor", "sunroof_covers", "sunroof_pipes", "sunroof_cable_*", "sunroof_rail_*", "sunroof_deflector", "harness_sunroof", "sunroof_seal", "sunroof_drain_*"),
    _made("carpets_rear", "Carpets, tunnel, sills and rear", "interior", (0, 0, 1), "carpet_[krst]*"),

    # --- rear
    _u("engine_lid", "engine_lamp", "harness_engine_lamp"),
    _u("bumper_rear", "bellows_rear_*", "bumper_rear_seal", "guard_rear_*", "plate_mount", "license_nuts_*"),
    _u("tail_lamp_L", "tail_plug_L"),
    _u("tail_lamp_R", "tail_plug_R"),
    _u("rear_side_L", "side_stay_*_L"),
    _u("rear_side_R", "side_stay_*_R"),
    _u("air_cleaner_hose", "breather_hose"),
    _u("relay_plate", "relay_cover", "cdi_unit", "harness_rear_window_relay", out=(0.2, -0.3, 1)),
    _u("fuel_filter", "fuel_filter_*", "fuel_accumulator", "fuel_hose_*", out=(0.2, -0.2, 1)),
    _u("cruise_servo", "cruise_hoses", "cruise_cable"),

    # --- running gear
    _u("wheel_FL"), _u("wheel_FR"), _u("wheel_RL"), _u("wheel_RR"),
    _u("calliper_f_L", "calliper_line_f_L", "brake_hose_f_L"), _u("calliper_f_R", "calliper_line_f_R", "brake_hose_f_R"),
    _u("calliper_r_L", "calliper_line_r_L", "brake_hose_r_L"), _u("calliper_r_R", "calliper_line_r_R", "brake_hose_r_R"),
    _u("strut_L", "strut_mount_L"), _u("strut_R", "strut_mount_R"),
    _u("spring_plate_L", "spring_plate_cover_L"), _u("spring_plate_R", "spring_plate_cover_R"),
    _u("steering_rack", "steering_boot", "steering_bearing", "steering_shaft", "steering_intermediate", "steering_cover"),
    _u("front_crossmember", "steering_guard"),

    # --- lines, cables and wires that run through the whole car
    _made("brake_lines", "Brake lines", "ancillaries", (0, 0, -1), "brake_line_*", "front_distributor", "rear_distributor", "rear_brake_line", "rear_line_elbow", "overflow_pipe", "vacuum_line"),
    _made("fuel_lines", "Fuel pump and fuel lines", "ancillaries", (0, 0, -1), "fuel_line_*", "fuel_pump"),
    _made("oil_lines", "Oil lines to the front cooler", "powertrain", (0, 1, 0), "oil_pipe_*", "oil_thermostat_regulator"),
    _made("vapour_lines", "Fuel vapour lines", "ancillaries", (0, 0, -1), "vent_line", "vent_drain", "vent_box"),
    _made("ac_lines", "Refrigerant hoses", "ancillaries", (0, -1, 0), "ac_hose_liquid", "ac_hose_pressure", "ac_hose_suction", "ac_hose_valve"),
    _made("cables", "Control cables and rods", "ancillaries", (0, 0, 1), "clutch_cable", "hand_brake_cable_*", "heater_pull_*", "throttle_rod", "shift_rod_tunnel"),
    _made("cruise", "Cruise control electronics", "electrics", (0, 0, 1), "cruise_regulator", "cruise_cutoff", "harness_cruise", "harness_cruise_rear"),
    _u("fuse_panel"),
    _made("wiring", "Wiring harnesses", "electrics", (0, 0, 1), "harness_*", "ac_harness_*", "ac_sleeves", "ac_tie", "cable_starter", "door_contact_*", "headlamp_washer_relay", "lambda_unit"),

    # --- what is welded, glued or plugged into the shell stays on it
    _u("body_shell", "sunroof_tray", "dash_metal", "vent_fixings", "battery_carrier", "battery_ground_stud", "nose_valves", "floor_caps", "floor_sleeves", "sill_caps", "paint_plate", "stone_guard_*"),
]

PLAN = [      # the whole order, one list per step; the first of a step leaves first
    ["hood"], ["luggage_box_lid", "boot_board", "boot_carpet", "fuse_lid"], ["spare_wheel"], ["compressor", "jack", "tool_bag", "battery"], ["fuel_tank"],
    ["bumper_front"], ["fog_lamp_L", "fog_lamp_R", "front_apron", "ac_condenser_front", "horn_L", "horn_H"], ["headlamp_L", "headlamp_R"], ["fender_L", "fender_R"],
    ["washer_tank", "antenna", "oil_coil", "ac_drier", "filler_neck"], ["wiper_arm_L", "wiper_arm_R", "cowl_grille", "windshield"], ["wiper_drive", "fresh_air_box", "brake_booster", "ac_evaporator"],
    ["sunroof", "sun_visor_L", "sun_visor_R"], ["door_L"], ["door_R"], ["seat_cushion_L", "seat_cushion_R", "belt_front_L", "belt_front_R"], ["steering_wheel"], ["gauge_cover"], ["dash_trim"],
    ["steering_column_tube", "centre_console", "shift_bracket", "hand_brake", "pedal_bracket"], ["rear_backrest_L", "rear_backrest_R", "carpet_front_L", "carpet_front_R"],
    ["ac_ducts", "heating"], ["rear_window", "quarter_glass_L", "quarter_glass_R"], ["engine_lid"], ["bumper_rear"],
    ["tail_lamp_L", "tail_lamp_R", "rear_reflector", "rear_side_L", "rear_side_R", "rear_apron"], ["ac_lines", "air_cleaner_hose", "canister", "relay_plate", "fuel_filter", "cruise_servo"],
    ["scuff_plate_L", "scuff_plate_R", "side_trim_L", "side_trim_R", "lock_pillar_cover_L", "lock_pillar_cover_R", "a_pillar_lining_L", "a_pillar_lining_R", "b_pillar_lining_L", "b_pillar_lining_R", "coat_hook_L", "coat_hook_R"],
    ["back_wall_lining", "roof_lining"], ["sunroof_gear", "carpets_rear"], ["wheel_FL", "wheel_FR", "wheel_RL", "wheel_RR"], ["exhaust_system"], ["half_shaft_L", "half_shaft_R"], ["engine"], ["gearbox"],
    ["oil_tank", "oil_lines"], ["calliper_f_L", "calliper_f_R", "calliper_r_L", "calliper_r_R", "brake_disc_f_L", "brake_disc_f_R", "brake_disc_r_L", "brake_disc_r_R"],
    ["hub_rear_L", "hub_rear_R", "brake_plate_L", "brake_plate_R", "dust_shield_r_L", "dust_shield_r_R", "shock_L", "shock_R", "stabiliser_rear"],
    ["trailing_arm_L", "trailing_arm_R", "spring_plate_L", "spring_plate_R", "torsion_bar_r_L", "torsion_bar_r_R"],
    ["hub_front_L", "hub_front_R", "dust_shield_f_L", "dust_shield_f_R", "tie_rod_L", "tie_rod_R", "strut_L", "strut_R"],
    ["stabiliser_front", "torsion_bar_f_L", "torsion_bar_f_R", "control_arm_f_L", "control_arm_f_R", "front_crossmember", "steering_rack"],
    ["brake_lines", "fuel_lines", "vapour_lines"], ["cables"], ["cruise", "wiring", "fuse_panel"],
    ["door_seal_L", "door_seal_R", "hood_seal", "door_striker_L", "door_striker_R", "lid_release", "hood_release", "fuel_lid_release", "hood_lock_lower", "hood_lock_cover", "lid_lock_lower"],
    ["sill_moulding_L", "sill_moulding_R", "jack_plug_L", "jack_plug_R", "torsion_cover_L", "torsion_cover_R", "tunnel_lid"], ["body_shell"],
]
