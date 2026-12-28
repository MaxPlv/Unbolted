"""What the interactive page says about the FJ40: American names and Toyota part numbers. Plain data, no bpy.

NUMBERS: full part numbers from the parts lists of a US Toyota dealer (toyotapartsdeal.com), kept to what fits a US hardtop FJ40 with the 2F engine and
the four-speed, built Sep 1976 - Aug 1977. The whole list is research/fj40_parts_catalog.csv, how it was matched is in research/fj40_audit.md. Where the
list has two numbers and nothing to tell them apart, both stand with "or"; where the part changed during 1977, both stand with the month. Numbers listed
without a model that belong to the FJ55 wagon, and parts sold by the metre, are left out.
CODES, SIDES: five-digit codes read from the figures of Toyota's parts catalogue for the FJ40LV-KCJA (research/fj40_audit*.md): shown where there is no full
number, and always found by the search. A right-hand part has the odd code, its left-hand twin the next even one (53801 right fender, 53802 left).
TORQUE: tightening torques from Toyota books, see there.
SAME and WORDS are what owners type into the search box instead of the names on the page."""
import re

PAGE = dict(      # the page's own words (web/page/index.html, scripts/web_site.py)
    title="Toyota Land Cruiser FJ40 in 3D, part by part", desc="Rotate a 1977 Toyota Land Cruiser FJ40 in 3D, take it apart in {steps} steps, and click any of {parts} parts to see what it is, with Toyota part numbers and factory torque values.",
    aria="a Land Cruiser FJ40", h1="Land Cruiser FJ40, part by part", sub="1977, US market, 2F engine", full="Toyota Land Cruiser FJ40", short="FJ40", codes="part number", example="the 1977 US truck had six bolts here",
    told='<a href="https://forum.ih8mud.com/threads/1976-78-fj40-taken-apart-in-3d-what-did-i-get-wrong.1387414/" target="_blank" rel="noopener">in the IH8MUD thread</a> or <a href="https://youtu.be/hvc776yx-Ys" target="_blank" rel="noopener">under the video</a>',
    video="https://youtu.be/hvc776yx-Ys", maker="Toyota", cover="cover.jpg", cover_alt="A light blue FJ40 with its parts laid out on the floor around it",
    js=dict(code="Part number", shop="https://www.ebay.com/sch/i.html?_nkw=", shopwords="Toyota Land Cruiser FJ40", brand="Toyota", byNumber=True, source="Part numbers are from a US dealer's list for the 1977 FJ40. Check yours before ordering.",
            torque="Torque values are from Toyota's 1978 service specifications and its repair manuals for the FJ40 and the 2F engine. Check the manual for your year."),
)

TERMS = [      # British names of the model -> what American owners say; order matters
    (r"\bBib \(radiator surround\)", "Radiator bezel"), (r"\bthe bib\b", "the radiator bezel"),
    (r"Wing nut", "Wing_nut"), (r"\bon a wing of the bell housing", "on a lug of the bell housing"),
    (r"Vacuum hoses, wing to engine", "Vacuum hoses, fender to engine"),
    (r"\bFront wing\b", "Front fender"), (r"\bwing\b", "fender"), (r"Wing_nut", "Wing nut"),
    (r"\bBonnet\b", "Hood"), (r"\bbonnet\b", "hood"), (r"\bWindscreen\b", "Windshield"), (r"\bwindscreen\b", "windshield"),
    (r"^Damper, ", "Shock absorber, "), (r"Lower pin of the damper", "Lower pin of the shock absorber"),
    (r"\bpropeller shaft\b", "driveshaft"), (r"\bfour-speed gearbox\b", "four-speed transmission"), (r"\bgearbox\b", "transmission"),
    (r"\bGear lever\b", "Shift lever"), (r"\bgear lever\b", "shift lever"), (r"\bGear Change\b", "Shifter"), (r"\bTyre\b", "Tire"), (r"\btyre\b", "tire"),
    (r"\bCarburettor\b", "Carburetor"), (r"\bcarburettor\b", "carburetor"), (r"\bSilencer\b", "Muffler"), (r"\bsilencer\b", "muffler"),
    (r"Sump \(oil pan\)", "Oil pan"), (r"\bsump\b", "oil pan"), (r"\bInlet\b", "Intake"), (r"\binlet\b", "intake"),
    (r"\bLicence\b", "License"), (r"\bearth\b", "ground"), (r"\bEarth\b", "Ground"), (r"\bCentre\b", "Center"), (r"\bcentre\b", "center"),
    (r"\bColour\b", "Color"), (r"\bcolour\b", "color"), (r"\bGlass-fibre\b", "Fiberglass"), (r"\bfibreboard\b", "fiberboard"), (r"\bmoulded\b", "molded"),
    (r"\bvapour\b", "vapor"), (r"\bpetrol\b", "gasoline"), (r"\bDemister\b", "Defroster"), (r"\bGlovebox\b", "Glove box"),
    (r"\bspanners\b", "wrenches"), (r"\btap\b", "valve"), (r"\bdisc\b", "disc"), (r"\bCross-ply\b", "Bias-ply"), (r"\bcross-ply\b", "bias-ply"),
    (r"\blouvre\b", "louver"), (r"\bdown-draught\b", "down-draft"), (r"\bgearing\b", "gearing"), (r"Accelerator rod", "Accelerator rod"), (r"\bDrop arm\b", "Pitman arm"),
    (r"\bhandbrake\b", "parking brake"), (r"\bIndicator lamps\b", "Indicator lamps"), (r"\bdirection indicators?\b", "turn signals"), (r"\bEngine mountings\b", "Engine mounts"),
    (r"\bengine mountings?\b", "engine mounts"), (r"\bWindow winder\b", "Window crank"), (r"\bWind-up\b", "Roll-up"), (r"\bFree-wheel\b", "Free-wheeling"), (r"\bfree-wheel\b", "free-wheeling"),
    (r"\blitres\b", "liters"), (r"\bmetre\b", "meter"), (r"4,230 cm³ inline six, gasoline", "4,230 cc (258 cu in) inline six, gasoline"),
    # second pass, after an owner's-eye review of the page (23 Dec 2026)
    (r"^Road wheel, ", "Wheel, "), (r"^Spare wheel carrier$", "Spare tire carrier"), (r"^Spare wheel$", "Spare tire"), (r"^Wheel nuts$", "Lug nuts"), (r"\b6 nuts, PCD 139\.7 mm", "6 lug nuts, 5.5 in (139.7 mm) bolt circle"),
    (r"\b6 studs on a 139\.7 mm circle", "6 studs, 5.5 in (139.7 mm) bolt circle"), (r"\bHeadlamp", "Headlight"), (r"\bheadlamp", "headlight"), (r"\bTail lamp unit\b", "Tail light"), (r"\bTail lamp\b", "Tail light"),
    (r"^Interior lamp$", "Dome light"), (r"^Interior mirror$", "Rearview mirror"), (r"^Front lamp unit\b", "Front turn signal and parking light"), (r"Clear, parking lamp", "Clear, parking light"),
    (r"Amber indicator, red stop/tail, clear reverse", "Amber turn signal, red brake and tail light, clear backup light"), (r"^Indicator lamps$", "Indicator lights"), (r"^Heater control lamp$", "Heater control light"),
    (r"^Brake and seat-belt lamp$", "Brake and seat belt warning light"), (r"^License plate carrier and lamps$", "License plate bracket and lights"), (r"\bthe lamp's wiring", "the wiring of the light"),
    (r"^Brake pipe", "Brake line"), (r"^Pipes$", "Lines"), (r"^Brake T-piece\b", "Brake line tee"), (r"^Spark plug leads$", "Spark plug wires"), (r"\bcontact breaker\b", "breaker points"),
    (r"^Front brake disc\b", "Front brake rotor"), (r"Ventilated cast iron disc", "Vented cast iron rotor"), (r"^Clutch driven plate$", "Clutch disc"), (r"\bclutch driven plate\b", "clutch disc"), (r"\baluminium\b", "aluminum"),
    (r"\brubber bushes\b", "rubber bushings"), (r"\btaper roller\b", "tapered roller"), (r"\bgrease nipple\b", "grease fitting"), (r"\bcirclips\b", "snap rings"), (r"\bshoot bolts\b", "slide bolts"), (r"^Blanking plugs$", "Hole plugs"),
    (r"^Air cleaner stay$", "Air cleaner bracket"), (r"\bsills\b", "rocker panels"), (r"\bwheel box(es)?\b", lambda m: "wheel wells" if m[1] else "wheel well"), (r"\bFree-wheeling hub\b", "Locking hub"), (r"\bfree-wheeling hub", "locking hub"), (r"\bone long pressing\b", "one long stamping"),
    (r"^62 liters", "16.4 gallons (62 liters)"), (r"^2285 mm$", "90 in (2,285 mm)"), (r"^94 × 101\.6 mm$", "3.70 × 4.00 in (94 × 101.6 mm)"), (r"\bskew gear\b", "helical gear"), (r"^Load floor mat$", "Cargo floor mat"),
    (r"^Tappets \(valve lifters\)$", "Valve lifters (tappets)"), (r"\btappets and pushrods\b", "valve lifters and pushrods"), (r"^Rocker shaft and rockers$", "Rocker shaft and rocker arms"), (r"^Fixing$", "Mounting"), (r"^Wheel Fixing$", "Wheel Mounting"),
    (r"^Fixed To$", "Mounted To"),
]


def us(s):
    for a, b in TERMS:
        s = re.sub(a, b, s)
    return s


INFO = {      # added to what the model says, or put right after the owners' remarks on IH8MUD (Dec 2026)
    "body_windscreen": {"Folded Down": "Rests on rubber blocks on the hood"},
    **{k: {"Wheel": "One-piece steel rim, 15 × 5.5 in"} for k in ("wheel_FL", "wheel_FR", "wheel_RL", "wheel_RR", "wheel_spare")},
    "trn_brake": {"Operation": "mechanical, by a cable from the pull handle under the dash"},
}

LABELS = {"trn_tc_case": "Transfer case housing"}

NOTES = {     # what is not certain is said on the page
    "body_lamp_cap": "The shape follows photos of the part posted by an owner, and the sizes are approximate.",
    "body_roof_rail": "The shape follows photos of the part. Its own catalog number was not found, so the sizes are approximate.",
    "body_roof_rail_cover": "The shape follows photos of the part from a 1969 FJ40. Its own catalog number was not found, so the sizes are approximate.",
    "body_hardtop_packing": "One piece on this body. The separate rear corner rubbers (64834, 64835) belong to the version with a lift gate.",
    "body_hardtop_spacer": "The shape follows a photo of the part. The size is approximate.",
    "chassis_engine_side_cover": "The outline follows the catalog figure. The exact size and the tabs on the frame are approximate.",
    "body_splash_guard": "Outline and five screws follow the catalog figure. The exact size is approximate.",
    "bumper_rear": "The four bolts and the strip follow the catalog figure. The sizes are measured from photos of a 1978 truck, so they are approximate.",
    "body_bonnet_rests": "Shape and position follow photos of 1975 and 1978 trucks and one posted by an owner. The sizes are approximate.",
    "body_roof_bolts": "The count and sizes are from the catalog. The spacing is approximate.",
    "int_roll_bar": "The sizes follow an owner's measurements of a 1977 truck, the shape follows the catalog figure. The exact position is approximate.",
    "int_jump_seat": "This is the short seat that came with the factory roll bar. The shape follows photos from owners, and the sizes are approximate.",
    "body_hardtop_bolts": "The count and size are from the catalog. The spacing is approximate.",
    "eng_fan": "The parts list also has a 7-blade fan for the US truck, 16361-61010, and gives no dates.",
    "anc_fan_shroud": "The parts list has three shrouds for the US truck and gives no dates. This is the one for the larger fan.",
    **{f"ax_ubolts_{w}": "The parts list has U-bolts in several lengths, so only the number of the plate is given." for w in ("FL", "FR", "RL", "RR")},
    **{f"ax_shackle_{w}": "Toyota's 1975–83 manual gives no torque for these nuts. With new or polyurethane bushings, an owner's advice is to use the lower value: tightened harder, the bushing can squash and bind." for w in ("FL", "FR", "RL", "RR")},
}


def note(key):
    text = NOTES.get(key) or NOTES.get(re.sub(r"_(L|R)$", "", key), "")
    return " ".join(filter(None, (text, " or " in code(key) and "The parts list has two numbers for it and does not say which years they fit.")))


_WHEELS = ("FL", "FR", "RL", "RR", "spare")
NUMBERS = {
    # body
    "body_bonnet": "53301-90311", "body_bonnet_hinges": "53410-90300", "body_bonnet_latches": "53304-60020 (fastener), 53506-90300 (catch)", "body_bonnet_prop": "53403-90300", "body_bonnet_rests": "53334-90303 (block), 53337-90301 (cushion)",
    "body_door_R": "67001-90313", "body_door_L": "67002-90313", "body_door_check": "68980-90300", "body_door_glass": "68111-90304", "body_door_handle_R": "69210-90300", "body_door_handle_L": "69220-90300",
    "body_door_hinges_R": "68710-60012", "body_door_hinges_L": "68720-60012", "body_door_seal_R": "68108-90301", "body_door_seal_L": "68109-90301", "body_door_trim_R": "67610-90302", "body_door_trim_L": "67620-90302",
    "body_mirror_R": "87901-90303 (mirror), 87902-90301 (arm)", "body_mirror_L": "87901-90303 (mirror), 87905-90301 (arm)", "body_spare_carrier": "51900-90300 or 51900-90302",
    "body_rear_door_R": "64901-90313", "body_rear_door_L": "64902-90303", "body_rear_door_glass": "68131-90304", "body_rear_door_hinges_R": "68905-60030 (upper), 68095-60020 (lower)", "body_rear_door_hinges_L": "68906-60020 (upper), 68095-60020 (lower)",
    "body_rear_door_latch_L": "69709-60011 (lever), 69764-90301 (upper rod), 69765-90301 (lower rod)", "body_rear_door_latch_R": "69310-60031", "body_rear_door_handle": "69201-90901",
    "body_plate_lamp": "81270-60090 (light), 75102-90303 (bracket)", "body_roof": "63100-90305 or 63100-90311", "body_roof_packing": "63168-60011", "body_hardtop_R": "61501-90316", "body_hardtop_L": "61502-90317",
    "body_corner_glass_R": "62712-90301", "body_corner_glass_L": "62713-90301", "body_side_window": "62711-90304 (side glass), 62714-90301 (rear pane)", "body_hardtop_packing": "61534-60011", "body_hardtop_spacer": "65839-90300", "body_dome_lamp": "81240-90300",
    "body_windscreen": "56301-90319 or 56301-90339", "body_windscreen_glass": "56111-90303", "body_windscreen_hinges": "56306-90301 (right), 56307-90301 (left)", "body_windscreen_base_seal": "56211-90300", "body_windscreen_top_seal": "63161-60011",
    "body_wiper_cover": "85291-90300 or 85291-90301", "body_wipers": "85190-90303 (arm), 85220-90304 (blade)", "body_wing_R": "53810-90317", "body_wing_L": "53820-90343", "body_wing_panel_R": "53303-90302", "body_wing_panel_L": "53304-90302",
    "body_lamps_F_R": "81510-60230 (to 01/1977), 81510-69035 (from 01/1977)", "body_lamps_F_L": "81520-60100 (to 01/1977), 81520-69035 (from 01/1977)", "body_badge": "75343-90300", "body_badge_rear": "75450-60011 (TOYOTA), 75453-60012 (4 WHEEL DRIVE)", "body_bib": "53106-90303", "body_bezel": "53111-60010", "body_grille": "53011-90302",
    "body_headlamp": "81110-60081", "body_fuel_lid": "61802-90300", "body_lamps_R_R": "81550-60191", "body_lamps_R_L": "81560-60111", "body_lamp_cap_R": "75136-60010", "body_lamp_cap_L": "75138-60010",
    "body_marker_R_R": "81750-60030", "body_marker_R_L": "81760-60020", "body_reflectors": "81910-69025", "body_tub": "55701-90074 or 55701-90340 (cowl panel)",
    # wheels, frame, fuel tank
    **{f"wheel_{w}": "42601-60071" for w in _WHEELS}, **{f"wheel_{w}_nuts": "90942-01007" for w in _WHEELS}, **{f"wheel_{w}_cap": "42621-60020" if w[0] == "F" else "42621-60010" for w in _WHEELS},      # the front cap goes with the locking hub
    "bumper_rear": "52152-60011 (right), 52153-60011 (left)", "bumper_front": "52111-60030", "chassis": "51001-60046 (to 04/1977), 51001-60047 (from 04/1977)", "chassis_body_mounts": "52204-35010, 52202-30010, 52022-60010, 52023-60010, 52209-60010",
    "chassis_bump_stops": "48304-60010 (rear, front left), 48304-60020 (front right)", "chassis_engine_cover": "51408-60013 (cover), 51405-60012 (hole plate)", "chassis_engine_side_cover_R": "51453-60011", "chassis_engine_side_cover_L": "51454-60012",
    "chassis_skid_plate": "51495-60030", "chassis_tow_hooks": "51961-60010", "fuel_tank": "77100-60043", "fuel_tank_filler": "77201-60090 (pipe, to 01/1977), 77201-60091 (from 01/1977), 77217-60014 (hose), 77310-60051 (cap)", "fuel_tank_sender": "83320-60050", "fuel_vapor_separator": "77193-60012",
    # interior
    "int_belt_FL": "71801-90307", "int_belt_FR": "71801-90307", "int_belt_FL_buckle": "71802-90306", "int_belt_FR_buckle": "71802-90305", "int_sun_visor_R": "74310-90301", "int_sun_visor_L": "74320-90301", "int_mirror": "87810-60050 or 87810-90300",
    **{f"int_seat_{s}_cushion": "71410-90071 (to 03/1977), 71410-90073" for s in ("FL", "FR")}, "int_seat_FR_back": "71430-90074 (to 03/1977), 71430-90076", "int_seat_FL_back": "71440-90336 (to 03/1977), 71440-90338",
    "int_seat_FR_base": "71104-90321 (rear), 71131-90321 (outer)", "int_seat_FL_base": "71102-90321 (rear), 71134-90321 (outer)", "int_seat_FR_sliders": "72110-90325 (outer), 72130-90325 (inner)", "int_seat_FL_sliders": "72120-90325 (outer), 72140-90325 (inner)",
    "int_jump_seat": "71700-90075 or 71700-90078", **{f"int_jump_seat_{s}_{k}": c for s in "LR" for k, c in (("cushion", "71075-90345 (cover)"), ("back", "71077-90345 (cover)"))}, "int_mat_F": "58511-90270", "int_mat_R": "58501-90300",
    "int_roll_bar": "63201-90300", "int_roll_bar_bracket_R": "63222-90300", "int_roll_bar_bracket_L": "63232-90300", "int_roll_bar_pad": "63206-90300 (right), 63207-90300 (left), 63208-90300 (sides)", "int_roll_bar_stay_R": "63202-90300", "int_roll_bar_stay_L": "63203-90300",
    "int_steering_wheel": "45100-60044 or 45100-60050", "int_horn_button": "45125-60012", "int_horn_switches": "45131-60022", "int_instrument_panel": "83100-60072", "int_ip_combo": "83510-60012 (oil), 83310-60013 (fuel), 83410-60013 (temperature), 83610-60022 (ammeter)",
    "int_ip_lamps": "81810-60041", "int_ip_speedo": "83110-60062", "int_dash": "55301-90322", "int_ashtray": "74110-60010", "int_dash_fuel_label": "74559-20030", "int_dash_handles": "56409-60010", "int_dash_heater_lamp": "81930-20011", "int_dash_pad": "55404-90300",
    "int_dash_pad_lower_R": "55405-90300", "int_dash_pad_lower_L": "55406-90300", "int_dash_pad_lower_M": "55407-90300", "int_dash_warning_lamp": "81850-60020", "int_demister_outlets": "55956-90300 (right), 55957-90300 (left)", "int_glovebox": "55501-60041", "int_radio_cover": "55461-90351", "int_lighter": "85500-20042",
    "int_sw_choke": "78310-90310", "anc_choke_cable": "78310-90310", "int_sw_fan": "87290-60041 (switch), 55937-30032 (knob)", "int_sw_fresh": "87296-60032", "int_sw_warm": "87286-60100", "int_sw_hazard": "84332-60020 or 84332-60021 (switch)", "int_sw_lights": "84112-60010 (switch), 84111-20041 (knob)",
    "int_sw_wiper": "84652-60010 or 84652-27010 (switch), 84651-60030 (knob)", "int_steering_column": "45205-60041 (tube), 45201-60033 (shaft)", "int_column_clamp": "45280-60060 (to 01/1977), 45280-60061 (from 01/1977)", "int_column_firewall_plate": "45291-60020",
    "int_column_switch": "84310-21010 or 84310-60070 (switch)", "int_ignition_switch": "84450-60050 (switch), 69064-60061 (lock and key)", "int_pedals": "55106-60020 (bracket)", "int_pedal_accel": "78101-90306", "int_pedal_brake": "47101-60060", "int_pedal_clutch": "31301-60050",
    "int_handbrake": "46120-60050", "int_handbrake_handle": "46120-60050", "int_handbrake_cable": "46410-60091 or 46410-60092", "int_heater": "87150-60036", "int_heater_duct": "87211-60031", "int_heater_duct_R": "87231-60032", "int_heater_duct_L": "87231-60102",
    "int_heater_pipes": "87248-60102 (inlet), 87249-60102 (outlet)", "int_tunnel": "58262-90341", "int_tunnel_boot_gear": "33555-55011", "int_tunnel_boot_transfer": "36318-60010", "int_tank_cover": "77801-90300", "int_tools": "09101-60050 (tool set without the jack)", "int_jack": "09110-35011", "int_tool_roll": "09120-60050",
    # engine bay
    "anc_wiper_motor": "85120-90308", "anc_hose_top": "16571-61040", "anc_hose_bottom": "16571-61050 (hose), 16577-61040 (pipe)", "anc_heater_valve": "87240-60010", "anc_washer_bottle": "85330-10070 (tank), 85310-10060 (motor and pump)", "anc_horn": "86510-30100 (high), 86520-30100 (low)",
    "anc_coil": "90919-02077 or 90919-02083", "anc_voltage_regulator": "27700-60080 or 27700-60100", "anc_air_cleaner": "17700-61020", "anc_ac_lid": "17705-61020", "anc_ac_element": "17801-61010", "anc_ac_snorkel": "17751-61020", "anc_ac_cool_air": "17882-61010", "anc_ac_hot_air": "17881-61010", "anc_ac_bracket": "17754-61010", "anc_ac_wing_nut": "90175-06026",
    "anc_battery": "28800-30052 or 28800-30082", "anc_battery_cable_pos": "90982-01128", "anc_battery_cable_neg": "90982-02065", "anc_battery_clamp": "74404-60030", "anc_battery_tray": "74403-60011", "anc_servo": "44610-60040", "anc_servo_hose": "90445-17908", "anc_master_cylinder": "47201-60050",
    "anc_brake_reservoir_1": "47202-60010", "anc_brake_reservoir_2": "47202-60020", "anc_clutch_master": "31410-60040", "anc_throttle_rod": "78060-90301", "anc_radiator": "16400-61020", "anc_coolant_tank": "16470-47011", "anc_fan_shroud": "16711-61032", "anc_rad_cap": "16401-41020", "anc_rad_drain": "96431-03873",
    "anc_brake_hose_FL": "90947-02228", "anc_brake_hose_FR": "90947-02228", "anc_brake_hose_rear": "90947-02230", "anc_brake_tee": "90412-10004", "anc_brake_pipe_rear": "47329-60070, 47332-60041, 47334-60011, 47335-60011",
    "anc_brake_pipes_front": "47311-60252, 47313-60081, 47314-60101, 47315-60172, 47315-60240, 47316-60110, 47318-60052, 47319-60052", "anc_air_bypass_valve": "17670-61010", "anc_air_pump_hoses": "17341-61010, 17342-61010, 17343-61010", "anc_vacuum_tank": "25719-61020 (tank), 89570-60010 (valve)",
    "anc_fuel_filter": "23030-60030", "anc_fuel_hose_filter": "23820-61020", "anc_heater_blower": "87130-60033",
    "anc_exh_downpipe": "17410-61050", "anc_exh_front_pipe": "17420-61031", "anc_exh_silencer": "17405-61021 (to 07/1977), 17405-61022 (from 07/1977)", "anc_exh_hanger_1": "17571-61030", "anc_exh_hanger_2": "17573-61010", "anc_exh_hanger_3": "17562-60080", "anc_exh_hanger_4": "17506-61010 (bracket), 17591-45020 (cushion), 17561-61010 (clamp)",
    # engine
    "eng_engine": "11401-61011 (cylinder block)", "eng_air_injection": "17306-61010", "eng_air_pump": "17610-61010", "eng_alternator": "27020-61012", "eng_camshaft": "13511-61010", "eng_carburettor": "21100-61023", "eng_crank_pulley": "13470-60120", "eng_crankshaft": "13401-60015", "eng_dipstick": "15301-61010 or 15301-60031",
    "eng_distributor": "19100-61021", "eng_ht_leads": "90919-21148 or 90919-21038", "eng_egr": "25620-61021 (valve), 25681-61010 (cooler)", "eng_exhaust_manifold": "17100-61032 (with the intake manifold)", "eng_inlet_manifold": "17100-61032 (with the exhaust manifold)", "eng_hot_air_shroud": "17167-61011",
    "eng_fan": "16361-60101 (fan), 16210-61070 (coupling), 90916-02047 (belt)", "eng_flywheel": "13405-69015", "eng_fuel_pipe": "23801-61010, 23802-61010 (to 02/1977), 23811-61010, 23812-61010 (from 02/1977)", "eng_fuel_pump": "23100-61011", "eng_head": "11101-61031", "eng_head_gasket": "11115-61010",
    "eng_rocker_shaft": "13901-60022 (shaft), 13801-60021, 13802-60021 (rocker arms)", "eng_valve_springs": "13741-60030 (retainer)", "eng_valves": "13711-60021 (intake), 13715-61010 (exhaust)", "eng_lifting_hook_front": "12281-60030", "eng_lifting_hook_rear": "12282-61010",
    "eng_mounts": "12361-60022 (cushion), 12311-61010 (right arm), 12315-61010 (left arm)", "eng_oil_filter": "15600-41010 (filter), 15609-61020 (bracket)", "eng_oil_pump": "15100-60014 (to 12/1976), 15100-61010 (from 12/1976)", **{f"eng_piston_{i}": "13101-61020" for i in range(1, 7)}, **{f"eng_conrod_{i}": "13201-60011" for i in range(1, 7)}, "eng_pushrods": "13781-60020", "eng_side_cover": "11203-61010",
    "eng_spark_plugs": "90919-01050", "eng_starter": "28100-60061", "eng_starter_insulator": "17435-61011", "eng_sump": "12101-60063", "eng_tappets": "13751-61010", "eng_thermostat": "16331-61020 (housing), 16333-60070 (outlet), 90916-03014 (thermostat)", "eng_bypass_hose": "16261-60011", "eng_timing": "13521-60010 (crankshaft), 13523-60030 (camshaft)", "eng_timing_cover": "11302-60011",
    "eng_vacuum_thermo_switch": "90925-05017 (No. 1, light blue), 90925-05041 (No. 2, brown)", "eng_vacuum_valves": "90925-01006, 90925-03033", "eng_valve_cover": "11201-61010", "eng_oil_cap": "12181-31020", "eng_pcv": "12204-51012 (valve)", "eng_water_pump": "16100-61070",
    # driveline
    "trn_speedo_cable": "83710-60090", "trn_propshaft_F": "37140-60090", "trn_propshaft_R": "37110-60150", **{f"trn_propshaft_{s}_{k}": c for s in "FR" for k, c in (("flange_ax", "37315-36010"), ("flange_tc", "37315-36010"), ("slip", "37302-36010"), ("uj_ax", "04371-36021"), ("uj_tc", "04371-36021"))},
    "trn_vacuum_pipes": "36481-60060, 36482-60060, 36483-60015", "trn_vacuum_valve": "85440-60010", "trn_mount": "12371-60010 (cushion)", "trn_gearbox": "33120-60220", "trn_bellhousing": "11308-60062", "trn_lower_cover": "31104-60011", "trn_clutch_cover": "31210-60030", "trn_clutch_disc": "31250-55033 (to 02/1977), 31250-65010 (from 02/1977)",
    "trn_clutch_release": "31231-60031 (hub), 90363-52086 (bearing), 31204-60020 (fork)", "trn_clutch_slave": "31470-60071", "trn_countershaft": "33411-60040", "trn_gear_lever": "33541-60081 (lever), 33504-60030 (knob)", "trn_lever_retainer": "33506-60010", "trn_gearcase": "33111-60032", "trn_front_retainer": "33131-60020", "trn_rear_retainer": "33141-60011",
    "trn_mainshaft": "33321-60043 (mainshaft)", "trn_input_shaft": "33311-60041", "trn_gear_1": "33335-60010", "trn_gear_2": "33332-36012", "trn_gear_3": "33333-60020", "trn_synchro_12": "33306-36014 (ring)", "trn_synchro_34": "33362-36021 (hub), 33364-36051 (sleeve), 33368-20012 (rings)", "trn_reverse_idler": "33402-36021 (gear), 33451-36021 (shaft)",
    "trn_top_cover": "33121-60060", "trn_shift_rails": "33211-36011, 33212-60020, 33213-60030 (forks)", "trn_transfer": "36300-60928", "trn_brake": "46520-60902 (backing plate)", "trn_brake_drum": "46501-60012", "trn_brake_shoes": "46550-60011", "trn_tc_case": "36111-60031 or 36111-60032", "trn_tc_rear_cover": "36122-60020", "trn_tc_side_cover": "36124-60010",
    "trn_tc_top_cover": "36102-60020", "trn_tc_front_housing": "36115-60010", "trn_tc_front_output": "36234-60022 (shaft), 41204-35020 (flange)", "trn_tc_idler": "36221-60031 (gear), 36225-60020 (shaft)", "trn_tc_input_gear": "36212-60031 (input gear), 36215-60020 (power take-off gear)", "trn_tc_output": "36231-60012 (shaft)", "trn_tc_front_sleeve": "36236-60011",
    "trn_tc_high_gear": "36203-60011", "trn_tc_low_gear": "36204-60021", "trn_tc_range_sleeve": "36235-60011", "trn_tc_shift_forks": "36312-60020 (fork), 36314-60020 (shaft)", "trn_tc_speedo": "33481-60020 (drive gear), 33403-69065 (driven gear)", "trn_tc_vacuum": "36410-60011", "trn_transfer_lever": "36322-60041 (lever), 36303-60030 (knob)",
    # axles, springs, steering, brakes
    "ax_steering_shaft": "45220-60011 (shaft), 45230-36010 (coupling)", "ax_shock_FL": "48511-69035", "ax_shock_FR": "48511-69035", "ax_shock_RL": "48531-69046", "ax_shock_RR": "48531-69046", "ax_steering_box": "45310-60030", "ax_drop_arm": "45411-60033", "ax_drag_link": "45440-69025", "ax_centre_arm": "45421-60021", "ax_relay_rod": "45450-60012", "ax_track_rod": "45460-69035",
    "ax_steering_damper": "45700-60012 or 45700-60013", "ax_spring_FL": "48110-60060", "ax_spring_FR": "48110-60060", "ax_spring_RR": "48210-60120", "ax_spring_RL": "48210-60120 or 48210-60200", **{f"ax_shackle_{w}": "04481-60012 (kit)" for w in ("FL", "FR", "RL", "RR")},
    "ax_ubolts_FL": "48473-60011 (plate)", "ax_ubolts_FR": "48473-60011 (plate)", "ax_ubolts_RR": "48046-60031 or 48046-60032 (plate)", "ax_ubolts_RL": "48047-60031 or 48047-60032 (plate)",
    "ax_front_axle": "43110-60120 (housing)", "ax_caliper_FR": "47730-60021", "ax_caliper_FL": "47750-60021", "ax_freewheel": "43530-60012", "ax_front_diff": "41110-60015", "ax_front_diffcase": "41311-36010 (case), 41201-69049 (ring and pinion)", "ax_front_pinion": "41201-69049 (ring and pinion)", "ax_rear_diff": "41110-60015", "ax_rear_diffcase": "41311-36010 (case), 41201-69049 (ring and pinion)", "ax_rear_pinion": "41201-69049 (ring and pinion)",
    "ax_halfshaft_FR": "43411-60020 (inner), 43405-60013 (outer)", "ax_halfshaft_FL": "43412-60020 (inner), 43405-60013 (outer)", "ax_hub": "43511-60021", "ax_disc": "43512-60011", "ax_knuckle_FR": "43211-60031", "ax_knuckle_FL": "43212-60031", "ax_spindle": "43401-60012",
    "ax_stopper": "91651-40612",       # which bolt it is: figure 48-02
    "ax_rear_axle": "42110-60024 (housing)", "ax_brake_RR": "47043-60010 (backing plate), 04494-60010 (shoe kit), 47550-69045, 47560-69035 (cylinders)", "ax_brake_RL": "47043-60010 (backing plate), 04494-60010 (shoe kit), 47570-69035, 47580-69035 (cylinders)", "ax_drum": "43501-60010",
    "ax_halfshaft_RR": "42311-60022", "ax_halfshaft_RL": "42312-60012", "ax_rear_diff_cover": "42109-60020", "ax_rear_diff_cover_gasket": "42183-35010",
}


CODES = {
    "body_bonnet": "53301", "bumper_rear": "52152, 52153", "body_splash_guard": "53752, 53752A",
    "body_bib": "53160", "body_bezel": "53111", "body_grille": "53011", "body_tub": "55701", "body_reflectors": "81910", "body_cowl_vent": "55781", "body_windscreen": "56301", "body_windscreen_glass": "56111",
    "body_windscreen_hinges": "56306, 56307", "body_windscreen_base_seal": "56211, 56214", "body_windscreen_top_seal": "63161", "body_door_check": "69141", "body_roof": "63100", "body_roof_packing": "63162", "body_roof_bolts": "91666-40625, 91666-40630",
    "body_hardtop_packing": "61539", "body_hardtop_spacer": "65839", "chassis_engine_cover": "51441, 51405", "body_hardtop_bolts": "91665-40625", "body_dome_lamp": "81240", "body_rear_door": "67005",
    "body_spare_carrier": "51900", "int_dash": "55301", "int_dash_pad": "55404", "int_dash_pad_lower": "55492, 55493, 55494", "int_radio_cover": "55453", "int_glovebox": "55510",
    "int_dash_warning_lamp": "81850", "int_dash_heater_lamp": "81930", "int_heater": "87150", "int_tunnel": "58260", "int_mat_F": "58511", "int_mat_R": "58551",
    "int_roll_bar": "74820", "int_roll_bar_pad": "74820A", "int_roll_bar_bracket": "74814", "int_jump_seat": "70020",
    **{f"int_jump_seat_{s}_{k}": c for s in "LR" for k, c in (("cushion", "70021, 70023"), ("back", "70022, 70024"))},
    "int_jack": "09110", "int_horn_switches": "45129, 45131, 45189", "ax_rear_diff_cover": "42109", "ax_rear_diff_cover_gasket": "42183",
    "fuel_tank_sender": "83320-60050",       # not in figs. 77-51 and 83-01: a Toyota dealer lists it for the 1977 FJ40LV-KCJA (toyotapartsdeal.com)
}


SIDES = {     # right, left
    "body_wing": ("53801", "53802"), "body_wing_panel": ("53303", "53304"), "body_lamps_F": ("81510", "81520"), "body_lamps_R": ("81550", "81560"), "body_marker_R": ("81750", "81760"),
    "body_door": ("67001", "67002"), "body_door_trim": ("67601", "67602"), "body_door_seal": ("67861", "67862"), "body_hardtop": ("61510", "61520"), "int_sun_visor": ("74310", "74320"), "int_roll_bar_stay": ("74301", "74303"), "chassis_engine_side_cover": ("51443", "51444"),
}


def figure(key):      # the five-digit code printed in the catalogue figure
    if key[-2:] in ("_R", "_L") and key[:-2] in SIDES:
        return SIDES[key[:-2]][key[-1] == "L"]
    return CODES.get(key) or CODES.get(re.sub(r"_(FL|FR|RL|RR|L|R|M)$", "", key), "")


def code(key):
    own = NUMBERS.get(key) or NUMBERS.get(re.sub(r"_(FL|FR|RL|RR|L|R|M)$", "", key)) or figure(key)
    return own if "-" in own or not own else own + " (catalog figure code)"


def label(key, text):
    return LABELS.get(key) or us(text)


def facts(key, info):
    out = {us(k): us(str(v)) for k, v in info.items()}
    out.update(INFO.get(key, {}))
    if "Part" in out:                                     # the exhaust: its catalogue codes stand with the other codes
        CODES[key] = re.sub(r" \(.*\)$", "", out.pop("Part"))
    return out


# Tightening torques in kg-m, the unit of the books; torque() turns them into ft-lb and N·m. Read page by page from the scans, 27 Dec 2026:
#   A  Service Specifications for USA & Canada, 1978 (Pub. 98257), pp. 6-2 (2F engine), 13-2 and 13-3 (Land Cruiser chassis)
#   B  Land Cruiser Chassis & Body Repair Manual, 1975-83 (Pub. 98154), pp. 13-12 and 13-13
#   C  2F Engine Repair Manual, Aug 1980 (Pub. 36104E), p. 10-8
#   D  Land Cruiser Chassis & Body Repair Manual, Dec 1971, for 1970-74 (Pub. 98077), pp. 4-23 and 5-32: only for the springs, which A and B leave out
#      (U-bolts are the same in A and D); the years stand on the page; found through the IH8MUD thread
#   E  Land Cruiser Chassis & Body Repair Manual, 1958-70 (Pub. 98041), p. 8-14: only for the shackles, where nabbasi on IH8MUD goes by it. It prints
#      20-30 ft-lb and 2.8-4.5 kg-m, but 30 ft-lb is 4.1, and the other rows of that table convert exactly, so 4.1 stands here
# Where two books have the same joint they agree, but for the flywheel and the steering arm: there both values stand. Only joints that belong to this truck
# are here: four-speed, semi-floating rear axle, front discs, locking hubs, not the California engine. No value was found for the front shock
# absorbers, the steering damper, the body mounts, the seats and the roll bar. Left out because it is not clear which of our parts they mean: "thermo switch
# at cylinder head", "transmission and transfer support" (both A), the alternator pulley (C).
_BELL, _TC = ("To engine", 5.0, 8.0), ("To transfer case", 5.0, 8.0)                                                     # A; A B
_LUG, _LINK, _LOCK = ("Lug nuts", 9.0, 12.0), ("Ball joint castle nuts", 5.0, 7.0), ("Wheel bearing lock nut", 8.0, 10.0)      # A; A; A B
_ROD, _PIN = ("Rod cap nuts", 4.8, 7.6), ("Piston pin bolt", 5.4, 7.0)                                                   # A C
_TUBE, _HOSE = ("Tube nuts", 1.3, 1.8), ("Flexible hose", 2.0, 2.7)                                                      # A
_MANIFOLD, _FLANGE = ("Manifolds to cylinder head", 3.9, 5.1), ("Flange nut", 20, 24)                                    # A C; A B
TORQUE = {
    "eng_head": [("Head bolts", 11.5, 13.5)],                                                                            # A C
    "eng_rocker_shaft": [("Supports, 10 mm bolts", 3.0, 4.5), ("Supports, 8 mm bolts", 2.0, 3.0)],                       # A C
    "eng_exhaust_manifold": [_MANIFOLD], "eng_inlet_manifold": [_MANIFOLD],
    "eng_camshaft": [("Thrust plate bolts", 1.0, 1.6)],                                                                  # A C
    "eng_timing_cover": [("6 mm bolts", 0.6, 0.8), ("10 mm bolts", 1.6, 2.4)],                                           # C
    "eng_crank_pulley": [("Pulley to crankshaft", 16.0, 20.0)],                                                          # A C
    "eng_main_caps": [("Caps No. 1 to 3", 12.5, 15.0), ("Cap No. 4", 10.5, 13.0)],                                       # A C
    **{f"eng_piston_{i}": [_ROD, _PIN] for i in range(1, 7)}, **{f"eng_conrod_{i}": [_ROD, _PIN] for i in range(1, 7)},
    "eng_flywheel": [("Flywheel bolts, 1978 book", 8.1, 8.5), ("Flywheel bolts, 1980 book", 8.0, 11.0)],                 # A; C
    "eng_sump": [("Oil pan bolts", 0.6, 1.2)],                                                                           # A C
    "trn_gearbox": [_BELL, _TC], "trn_bellhousing": [_BELL, ("To transmission", 5.0, 8.0)],                              # A; A B
    "trn_clutch_cover": [("To flywheel", 1.5, 2.2)], "anc_clutch_master": [("Fluid reservoir", 2.0, 3.0)],               # A
    "trn_gearcase": [("To bell housing", 5.0, 8.0), _TC], "trn_top_cover": [("Cover bolts", 3.0, 4.5)],                  # A B
    "trn_front_retainer": [("Retainer bolts", 1.0, 1.6)], "trn_mainshaft": [("Rear nut", 11.0, 14.0)],                   # A; A B
    "trn_transfer": [("To transmission", 5.0, 8.0)], "trn_tc_front_output": [("Flange nut", 11.0, 14.0)],                # A B
    "trn_brake": [("Backing plate bolts", 2.0, 3.0)], "trn_brake_drum": [("Drum nut", 11.0, 14.0)],                      # A B (A p. 13-3 and B p. 3-66 print 3.9 kg-m, but 22 ft-lb, which is 3.0)
    "trn_propshaft_R": [("To differential", 6.0, 7.5)], "trn_propshaft_R_flange_ax": [("To differential", 6.0, 7.5)],    # A, named for the rear axle only
    "ax_front_pinion": [_FLANGE], "ax_rear_pinion": [_FLANGE],
    "ax_front_diffcase": [("Ring gear bolts", 10.5, 12.0)], "ax_rear_diffcase": [("Ring gear bolts", 10.5, 12.0)],       # A B
    "ax_front_diff": [("Side bearing caps", 9.0, 11.0)], "ax_rear_diff": [("Side bearing caps", 9.0, 11.0)],             # A B
    "ax_brake": [("Backing plate to axle housing", 4.0, 5.5)], "ax_ubolts": [("U-bolt nuts", 6.9, 9.7)],                 # A D
    "ax_shackle": [("Shackle nuts, 1958–70 book", 2.8, 4.1), ("Shackle nuts, weight on the springs, 1971–74 book", 5.0, 8.0)],   # E; D
    **{f"ax_shock_{w}": [("Upper and lower nuts, 1971–74 book", 3.5, 5.5)] for w in ("RL", "RR")},                       # D
    **{f"wheel_{w}{n}": [_LUG] for w in ("FL", "FR", "RL", "RR") for n in ("", "_nuts")},                                # not the spare: its nuts hold it to the carrier
    "ax_hub": [_LOCK], "ax_disc": [("Rotor to hub", 4.0, 5.5)], "ax_caliper": [("Caliper to knuckle", 7.5, 10.5)],       # A B
    "ax_spindle": [("Spindle to knuckle", 1.5, 2.2), _LOCK], "ax_freewheel": [("Hub body nuts", 2.5, 3.5), ("Cover bolts", 0.4, 0.7)],      # B
    "ax_knuckle": [("Steering arm, 1978 book", 6.0, 7.0), ("Steering arm, repair manual", 6.0, 7.5), ("Bearing cap", 6.0, 7.0)],            # A; B; A
    "int_steering_wheel": [("Steering wheel nut", 3.0, 4.0)], "int_column_clamp": [("Upper bracket bolts", 1.0, 1.6)],   # A
    "ax_steering_box": [("Box to bracket", 4.0, 5.5), ("End cover bolts", 3.0, 4.5), ("Sector shaft cover bolts", 3.0, 4.5)],               # A B
    "ax_drop_arm": [("Pitman arm nut", 16.5, 19.5)], "ax_centre_arm": [("Bracket bolts", 4.0, 5.5)],                     # A B; A
    "ax_drag_link": [_LINK], "ax_relay_rod": [_LINK], "ax_track_rod": [_LINK],
    "anc_brake_pipes": [_TUBE, _HOSE], "anc_brake_pipes_front": [_TUBE], "anc_brake_pipe_rear": [_TUBE], "anc_brake_tee": [_TUBE], "anc_brake_hose_FL": [_HOSE], "anc_brake_hose_FR": [_HOSE], "anc_brake_hose_rear": [_HOSE],
}


def torque(key):      # [joint, "83–98 ft-lb", "113–132 N·m, 11.5–13.5 kg-m"]
    def span(lo, hi, k, d=None):
        d = (1 if hi * k < 15 else 0) if d is None else d
        return f"{lo * k:.{d}f}–{hi * k:.{d}f}"
    return [[what, span(lo, hi, 7.23301) + " ft-lb", f"{span(lo, hi, 9.80665)} N·m, {span(lo, hi, 1, 1)} kg-m"] for what, lo, hi in TORQUE.get(key) or TORQUE.get(re.sub(r"_(FL|FR|RL|RR|L|R)$", "", key), [])]


SAME = {      # name on the page: what people type instead
    "headlight": "headlamp, head lamp, head light", "tail light": "tail lamp, taillight, rear light, rear lamp, brake light, stop light, stop lamp, backup light, reverse light",
    "turn signal": "blinker, indicator, direction indicator, turn light, parking light, marker light, flasher", "dome light": "interior light, cab light, courtesy light, roof light, dome lamp, interior lamp, overhead light",
    "rearview mirror": "rear view mirror, interior mirror, inside mirror", "door mirror": "side mirror, wing mirror, side view mirror",
    "brake rotor": "brake disc, brake disk, disc brake, disk brake, rotor", "lug nut": "wheel nut, lugnut, wheel stud, lug", "wheel": "rim, steelie, road wheel", "hub cap": "hubcap, wheel cover, dog dish",
    "spare tire": "spare wheel, spare", "spare tire carrier": "tire carrier, spare carrier, spare wheel carrier, swing out",
    "fuel tank": "gas tank, petrol tank", "fuel": "gas, gasoline, petrol", "fuel filler": "gas cap, fuel cap, gas door, fuel door, filler neck", "fuel gauge sender": "sending unit, fuel sender, fuel sending unit, gas gauge sender",
    "brake line": "brake pipe, hard line", "spark plug wire": "plug wire, ignition wire, ht lead, plug lead, spark plug lead, ignition lead", "spark plug": "sparkplug",
    "parking brake": "e brake, ebrake, handbrake, hand brake, emergency brake", "shift lever": "shifter, gear stick, gearstick, gear lever, shift knob, gear shift, stick shift",
    "transfer case": "t case, tcase, xfer case, transfer box, tc", "transfer lever": "transfer case lever, transfer shifter, t case shifter, 4wd lever, high low lever", "locking hub": "lockout hub, lock out hub, lockout, free wheeling hub, freewheel hub, warn hub, manual hub",
    "air injection pump": "smog pump, air pump", "distributor": "point, breaker point, condenser, dizzy, distributor cap, ignition point", "radiator bezel": "bib", "windshield": "windscreen, front glass, wind shield", "ignition switch": "key, ignition lock, ignition key, lock cylinder", "lower steering shaft": "rag joint, steering coupling, rubber coupling", "front brake caliper": "brake pad, pad, disc pad, front brake", "hood": "bonnet",
    "fender": "wing, front quarter", "tire": "tyre", "transmission": "gearbox, gear box, trans, tranny, h42", "driveshaft": "drive shaft, propshaft, prop shaft, propeller shaft, drive line, driveline",
    "shock absorber": "shock, damper", "steering damper": "steering stabilizer, stabilizer", "universal joint": "u joint, ujoint, uj", "birfield joint": "birfield, cv joint, birf, cv", "alternator": "generator",
    "crankshaft pulley": "harmonic balancer, crank pulley, balancer, damper pulley", "cooling fan": "fan belt, belt, fan clutch, radiator fan, v belt", "seat belt": "seatbelt, safety belt", "instrument cluster": "gauge cluster, gauge, instrument, dash gauge, cluster",
    "glove box": "glovebox, glove compartment", "radio": "stereo", "wiper": "wiper blade, wiper arm", "washer tank": "washer bottle, washer fluid, washer reservoir, washer", "power take off": "pto, winch",
    "roll bar": "roll cage, rollbar", "tie rod": "tie rod end, track rod", "ring gear": "ring and pinion, crown wheel", "axle shaft": "half shaft, halfshaft", "steering knuckle": "king pin, kingpin, trunnion", "front hub": "wheel bearing",
    "release bearing": "throwout bearing, throw out bearing, clutch fork", "clutch disc": "clutch plate, friction disc", "bell housing": "bellhousing", "engine mount": "motor mount", "engine": "motor, 2f, 2f motor", "starter motor": "starter",
    "wiper motor": "windshield wiper motor", "coolant recovery tank": "overflow tank, coolant tank, expansion tank, overflow bottle, coolant reservoir", "badge": "emblem, logo", "rear door": "ambulance door, barn door, tailgate, tail gate, back door",
    "floor mat": "carpet, rubber mat", "skid plate": "skidplate", "battery cable ground": "ground strap, ground cable", "headrest": "head restraint, head rest", "exhaust": "exhaust system, header", "muffler": "silencer", "carburetor": "carb, carburettor",
    "intake": "inlet", "lifting hook": "engine hook", "oil pan": "sump", "valve lifter": "lifter, tappet", "differential": "diff, third member, pumpkin", "chassis frame": "frame, crossmember, cross member, chassis", "dashboard": "dash panel, dash board",
    "steering wheel pad": "horn pad", "heater water pipe": "heater core", "u bolt": "ubolt", "dash top pad": "dash pad", "weatherstrip": "weather strip, door seal, rubber seal", "jump seat": "rear seat, back seat, side seat, rear bench", "roof cap": "hard top roof, top cap, fiberglass top",
    "hardtop": "hard top", "center arm": "bell crank, bellcrank, idler arm", "relay rod": "center link", "master cylinder": "brake master", "timing gear": "timing chain, timing belt", "tail pipe": "tailpipe",
}

FINE = r"^bib_slot_recess|(seat|jump)_\w+_pad|steering|horn_pad|horn_button|^wheel_(rim|spider|hub|pad)|horn_|insulator_plate|air_cleaner_cap$|exhaust_manifold_casting|headlamp_(rim|lens)|brake_drum|(window|windscreen|glass|door)\w*(seal|gasket|rubber)|bezel"      # meshes in plain sight that must stay smooth
WHOLE = r"^bib_panel$"      # not simplified at all: a flat panel whose points carry the shading
STEPS = [      # the page's own order: (part, the part whose step it joins); a list makes a step of its own before the named part
    (["trn_vacuum_pipes", "anc_choke_cable", "anc_heater_blower", "anc_fuel_lines"], "body_tub"),      # they hang on the firewall and the inner fenders: nothing may stay in the air
    ("int_mat_F", "int_pedals"), ("anc_cooling_hoses", "anc_radiator"),      # the pedals and levers stand on the mat, the hoses hang between radiator and engine
    ("anc_emission", "anc_battery"), ("ax_spring_FR", "ax_spring_FL"), ("ax_front_axle", "ax_spring_FL"), ("ax_spring_RL", "ax_rear_axle"), ("ax_spring_RR", "ax_rear_axle"),      # an axle has no hold without its springs
    ("trn_transfer", "trn_gearbox"),      # the transfer case is bolted to the transmission: alone it would hang in the air (web_float.py)
]
ORDER = {"anc_cooling_hoses": -1, "int_mat_F": 1, "int_mat_R": 1, "trn_transfer": -1}      # inside a step: -1 leaves first (hoses off, then the radiator), 1 leaves last (the pedals stand on the mat, the jump seats hang over it)
STANDS = ("wheel_FL", ((0.72, -0.335), (0.72, 0.335), (1.56, -0.335), (1.56, 0.335)))      # from this step on the frame rests on axle stands, as in the video

def _both(d):      # the same on the right-hand side
    return {**d, **{k.replace("_FL", "_FR").replace("_RL", "_RR"): (x, -y, z) for k, (x, y, z) in d.items()}}

SPREAD = {     # exploded views in the order in which the parts really come off
    **_both({"ax_halfshaft_FL": (0, -0.55, 0), "ax_knuckle_FL": (-0.03, -0.50, 0), "ax_spindle_FL": (0, -0.74, 0), "ax_caliper_FL": (0.30, -0.92, 0.04), "ax_hub_FL": (0, -1.04, 0), "ax_freewheel_FL": (0, -1.28, 0),
             "ax_brake_RL": (0.02, -0.36, 0), "ax_halfshaft_RL": (0.02, -0.80, 0), "ax_drum_RL": (0.02, -1.16, 0)}),
    "trn_gearcase": (-0.02, 0, -0.32), "trn_countershaft": (-0.01, 0, -0.02), "trn_mainshaft": (0, 0, 0.12), "trn_top_cover": (-0.01, 0, 0.36), "trn_gear_lever": (-0.01, 0, 0.56), "trn_reverse_idler": (0.05, -0.24, -0.04),
    "eng_inlet_manifold": (0.02, -0.52, 0.12), "eng_carburettor": (0.02, -0.56, 0.42), "eng_exhaust_manifold": (0.02, -0.60, -0.12), "eng_hot_air_shroud": (-0.10, -0.86, -0.12), "eng_air_injection": (0.01, -0.92, 0.26), "eng_egr": (0.42, -0.62, 0.22),
    "eng_vacuum_pipe": (-0.30, -1.00, 0.55), "eng_fuel_pipe": (-0.62, 0.10, 0.42), "eng_pushrods": (0.02, 0.36, 0.30), "eng_spark_plugs": (0.02, 0.62, 0.34), "eng_distributor": (0.02, 0.66, 0.30), "eng_side_cover": (0.02, 0.60, 0),
    "eng_tappets": (0.02, 0.42, 0.04), "eng_dipstick": (0.30, 0.72, 0.20), "eng_oil_filter": (0, 0.62, -0.10), "eng_fuel_pump": (-0.10, 0.52, -0.08), "eng_mounts": (-0.62, 0, -0.50), "eng_starter": (0.30, -0.42, -0.12),
}

WORDS = {     # more words for one part, by key
    "body_bonnet_rests": "windshield tie down hold down lock clamp latch hood bumper pad", "bumper_rear": "rear bumper bumperette",
    "body_tub": "rocker panel sill wheel well quarter panel floor firewall cowl body shell", "chassis": "cross member rail ladder", "chassis_skid_plate": "skid plate", "chassis_engine_cover": "skid plate splash pan", "chassis_engine_side_cover": "engine guard side guard splash pan skid plate", "body_lamp_cap": "splash guard mud guard lamp guard", "body_roof_rail": "drip rail door header upper support panel", "body_hardtop_spacer": "rubber pad locating pin centring pin", "trn_tc_side_cover": "winch",
    "eng_fan": "belt fan clutch", "ax_hub": "wheel bearing", "int_ip_combo": "gauges water temp oil pressure fuel amp meter", "int_ip_speedo": "gauge odometer", "body_lamps_F": "lens", "body_lamps_R": "lens", "body_side_window": "quarter glass sliding window",
    "int_seat_FL_headrest": "headrest", "int_seat_FR_headrest": "headrest", "anc_exh_tailpipe": "tail pipe", "body_wipers": "blade arm", "body_door_trim": "door panel card", "ax_steering_damper": "stabilizer", "trn_clutch_cover": "clutch", "eng_block": "short block",
    "eng_engine": "cylinder block long block", "body_cowl_vent": "air intake", "int_ip_lamps": "high beam", "body_bib": "grille surround front panel",
}


def words(key):      # a figure code that the part number does not begin with is still found
    own = WORDS.get(key) or WORDS.get(re.sub(r"_(FL|FR|RL|RR|L|R|M)$", "", key), "")
    return " ".join(filter(None, (own, *(c for c in figure(key).split(", ") if c[:5] not in code(key)))))
