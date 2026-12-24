"""What the interactive page says about the Defender 90: British names, Land Rover part numbers, the order in which the page takes it apart.
Plain data, no bpy.

CODES: genuine numbers from the Rimmer Bros catalogue (refs/catalogues/), looked up for this one car: 90 Station Wagon 300Tdi, left-hand drive,
VIN WA138480-WA159806 (model year 1998). A number that covers only one piece of an assembly says which. Doubtful numbers are left out."""
import json, os, re

PAGE = dict(      # the page's own words (web/page/index.html, scripts/web_site.py)
    title="Land Rover Defender 90 in 3D, part by part", desc="Rotate a 1998 Land Rover Defender 90 300Tdi in 3D, take it apart in {steps} steps, and click any of {parts} parts to see what it is.",
    aria="a Land Rover Defender 90", h1="Defender 90, part by part", sub="1998 Station Wagon, 300Tdi, left-hand drive", full="Land Rover Defender 90", short="Defender 90", codes="part number", example="the 1998 car had six bolts here",
    told='<a href="https://www.defender2.net/forum/post1101412.html" target="_blank" rel="noopener">in the Defender2 thread</a> or <a href="https://youtu.be/XXZ2e0kqYig" target="_blank" rel="noopener">under the video</a>',
    video="https://youtu.be/XXZ2e0kqYig", maker="Jaguar Land Rover", cover="cover_defender.jpg", cover_alt="A dark green Defender 90 with its parts laid out on the floor around it",
    js=dict(code="Part number", shop="https://www.ebay.co.uk/sch/i.html?_nkw=", shopwords="Land Rover Defender 300Tdi", brand="Land Rover", byNumber=True, groups=dict(chassis="Chassis, bumper and fuel tank")),
)

LABELS = {"body_bonnet_badge": "DEFENDER name plate, front", "eng_injection_pump": "Injection pump (Bosch VE)", "int_fuse_block": "Fusebox, 20-way", "body_badge_rear": "Land Rover oval badge, rear", "body_wing_side_vent": "Heater air intake grille, right wing"}
INFO = {      # added to what the model says, or put right
    **{k: {"Fixing": "Bolted to the bulkhead and the radiator grille panel"} for k in ("body_wing_L", "body_wing_R")}, "int_cubby_box": {"Contains": "Storage under the lid"},
    **{k: {"Wheel Rim": "Pressed steel, 16 in"} for k in ("wheel_FL", "wheel_FR", "wheel_RL", "wheel_RR")}, "wheel_spare": {"Wheel Rim": "Pressed steel, 16 in", "Fixing": "3 nuts on the rear door carrier"},
    **{k: {"Type": "Solid cast iron disc"} for k in ("ax_disc_FL", "ax_disc_FR")},      # LRL 0097: the 90 has solid front discs
}

NOTES = {     # what is not certain is said on the page (research/defender_audit.md, "Известные отличия")
    "eng_flywheel_housing": "Outline follows the catalogue figure. Its depth and ribs are approximate.",
    "eng_heat_shield": "Shape and size are approximate.",
    "eng_boost_pipe": "Its route behind the cylinder head is approximate.", "eng_heater_return_pipe": "Its route is approximate.", "anc_fuel_lines": "The route of the return line is approximate.",
    "anc_accelerator_cable": "Its route is approximate.", "trn_handbrake_cable": "Its route is approximate.",
    "trn_bellhousing": "Outline follows the catalogue figure. The exact size is approximate.", "trn_gearcase": "Outline follows the catalogue figure. The exact size is approximate.", "trn_ext_case": "Outline follows the catalogue figure. The exact size is approximate.",
    "int_transfer_plate": "The wording could not be read on the photos, so plain lines stand in for it.",
    "int_facia": "The wiring behind it is not shown.",
    "body_lamps_R_L": "The catalogue lists a rectangular fog lamp for this car. Some 1998 cars have a round one.", "body_lamps_R_R": "The catalogue lists a rectangular reversing lamp for this car. Some 1998 cars have a round one.",
    "body_tub": "The real car has more rivets along the waistline.",
    "chassis": "The rear crossmember follows a photo of a real car, which differs from the catalogue picture.",
}

CODES = {
    "shock_turret_ring_L": "RNJ500010", "shock_turret_ring_R": "RNJ500010", "bumper_front": "LR062058", "fuel_tank": "ESR2242", "wheel_FL_nuts": "RRD500010", "wheel_FR_nuts": "RRD500010",
    "wheel_RL_nuts": "RRD500010", "wheel_RR_nuts": "RRD500010", "wheel_spare_nuts": "RRD500010", "ax_aframe_balljoint": "RHF500110", "ax_spring_FL": "NRC9446", "ax_spring_FR": "NRC9447",
    "ax_spring_RL": "NRC9448", "ax_spring_RR": "NRC9449", "ax_shock_FL": "STC3766", "ax_shock_FR": "STC3766", "ax_shock_RL": "STC3767", "ax_shock_RR": "STC3767", "ax_shock_bracket_RL": "LR041260",
    "ax_shock_bracket_RR": "LR041260", "ax_radius_arm_L": "LR041266", "ax_radius_arm_R": "LR041266", "ax_trailing_arm_L": "LR049068", "ax_trailing_arm_R": "LR049068", "ax_panhard": "RBI500020",
    "ax_panhard_bracket": "NTC9461", "ax_aframe": "LR045324 (left link), NTC2706 (right link)", "ax_steer_tie_bar": "LR041261", "ax_disc_FL": "LR017951", "ax_disc_FR": "LR017951", "ax_disc_RL": "LR017953", "ax_disc_RR": "LR017953",
    "ax_caliper_RR": "SMC500110", "ax_caliper_RL": "SMC500240", "ax_drop_arm": "QFW000030", "ax_drag_link": "ANR2860 (tube)", "ax_track_rod": "LR041267", "ax_steering_damper": "RTC4472",
    "ax_swivel_ball_FL": "FTC5366", "ax_swivel_ball_FR": "FTC5366", "ax_swivel_FR": "FTC5298", "ax_swivel_FL": "FTC5297", "ax_breather_front": "FTC2177", "ax_halfshaft_FR": "TDB500280",
    "ax_halfshaft_FL": "TDB500290", "ax_halfshaft_RR": "FTC3270", "ax_halfshaft_RL": "FTC3271", "ax_hub_FL": "RUB500240", "ax_hub_FR": "RUB500240", "ax_hub_RL": "RUB500240", "ax_hub_RR": "RUB500240",
    "ax_front_diff": "FRC4112 (casing)", "ax_rear_diff": "FRC4112 (casing)", "ax_front_pinion": "LR027527 (crown wheel and pinion)", "ax_rear_pinion": "LR027527 (crown wheel and pinion)",
    "ax_front_diffcase": "STC1846 (gear set)", "ax_rear_diffcase": "STC1846 (gear set)", "eng_oil_filter": "ERR3340", "eng_oil_cap": "ERR5041", "eng_camshaft": "ERR3547",
    "eng_sprocket_cam": "ERR3545", "eng_cyclone": "ERR1471", "eng_cyclone_drain_hose": "LLH500190", "eng_breather_hose_braided": "LLH500200", "eng_head": "LDF500180",
    "eng_head_gasket": "LVB500200 (one hole, 1.30 mm)", "eng_valves": "ERR3777 (inlet), ERR1156 (exhaust)", "eng_valve_springs": "ERR4640 (spring), ETC4068 (cap)",
    "eng_rocker_shaft": "ERR4848 (shaft), ERR3343, ERR3342 (rockers)", "eng_tappets": "RTC6564 (tappet), ERR607 (slide), ERR561 (roller)", "eng_pushrods": "546799", "eng_timing_belt": "ERR1092",
    "eng_timing_tensioner": "LHP100860", "eng_timing_idler": "LHV100150", "eng_oil_pump": "STC3407 (gear set)", "eng_oil_filter_adaptor": "ERR2317", "eng_piston_1": "ERR2410 (piston)",
    "eng_piston_2": "ERR2410 (piston)", "eng_piston_3": "ERR2410 (piston)", "eng_piston_4": "ERR2410 (piston)", "eng_conrod_1": "LR007414", "eng_conrod_2": "LR007414", "eng_conrod_3": "LR007414",
    "eng_conrod_4": "LR007414", "eng_crankshaft": "ERR2112", "eng_timing_cover": "ERR7146", "eng_rear_seal_carrier": "LUF100430", "eng_sprocket_crank": "LHH100660", "eng_crank_pulley": "ERR2220",
    "eng_sump": "LSB102610", "eng_dipstick": "ERR3809, ERR4697 (tube)", "eng_oil_pickup": "ERR7002", "eng_mount_L": "NTC9415 (bracket), NTC9416 (rubber)",
    "eng_mount_R": "ANR2868 (bracket), NTC9416 (rubber)", "eng_vacuum_pump": "ERR3539", "eng_pas_pump": "ANR2157", "eng_thermostat": "ERR3479 (housing), ERR3291 (thermostat)",
    "eng_bypass_hose": "ERR5099", "eng_water_pump": "PEB500090", "eng_fan_pulley": "ERR3735", "eng_fan": "ERR2789", "eng_fan_viscous": "ERR2266",
    "eng_aux_belt": "ERR5911 (from engine 16L25165), ERR3287 (earlier)", "eng_aux_tensioner": "ERR4708", "eng_injection_pump": "ERR4419", "eng_injectors": "ERR3339",
    "eng_injector_pipes": "STC1694, STC1695, STC1696, STC1697 (cylinders 1 to 4)", "eng_spill_return": "MJN100910", "eng_glow_plugs": "ETC8847", "eng_lift_pump": "ERR5057",
    "eng_inlet_manifold": "ERR3481", "eng_turbo": "ERR4802", "eng_turbo_wastegate": "STC3084", "eng_turbo_oil_pipes": "ERR4894 (feed), ERR4895 (drain)", "eng_heat_shield": "ESR2422",
    "eng_alternator": "AMR4249", "eng_starter": "NAD500210", "eng_clutch": "LR009366", "eng_clutch_disc": "UQB000130 (heavy duty)", "eng_clutch_cover": "URB100760", "eng_flywheel": "ERR719",
    "trn_mount_R": "ANR3200", "trn_mount_L": "ANR3201", "trn_release_guide": "FTC5218", "trn_release_bearing": "FTC5200", "trn_release_fork": "FTC2957", "trn_clutch_slave": "FTC5202",
    "trn_transfer": "IAB100030E (exchange unit)", "trn_tc_diff": "FTC5207", "trn_tc_diff_gears": "STC2940", "trn_tc_difflock_cover": "FRC7686", "trn_tc_difflock": "FRC5440",
    "trn_tc_high_gear": "FTC1741", "trn_tc_low_gear": "FTC1084", "trn_tc_rear_output": "FRC5450", "trn_tc_front_output": "FRC5449", "trn_tc_range_selector": "FTC5099 (hub and sleeve)",
    "trn_propshaft_F": "TVB100610", "trn_propshaft_R": "FRC8393", "trn_propshaft_F_gaiter": "TVE100000", "trn_propshaft_R_gaiter": "TVE100000", "trn_propshaft_F_uj_tc": "RTC3458",
    "trn_propshaft_F_uj_ax": "RTC3458", "trn_propshaft_R_uj_tc": "RTC3458", "trn_propshaft_R_uj_ax": "RTC3458", "trn_oil_pump": "FTC4206", "trn_gear_lever": "FRC8724 (lower lever)",
    "trn_remote_shaft": "FRC7334", "trn_brake_drum": "LR025177", "trn_brake_shoes": "ICW500010", "trn_brake": "STC1533 (back plate)", "trn_handbrake_cable": "SPB500200", "anc_ac_element": "ESR2623",
    "anc_fuel_filter_element": "AEU2147L", "anc_fuel_filter": "WJN500180", "anc_washer_bottle": "PRC5744", "anc_master_cylinder": "LR013018", "anc_brake_reservoir": "SJJ100351",
    "anc_servo": "LR013488", "anc_brake_pipes": "NRC7874 (front hoses), NRC9455 (rear hose)", "anc_clutch_master": "STC500100", "anc_pas_hose_pressure": "ANR6656", "anc_pas_hose_return": "QEH102390",
    "anc_pas_hose_feed": "ANR2485", "anc_pas_reservoir": "QFX000030", "anc_expansion_cap": "NTC7161", "anc_hose_top": "ESR2298", "anc_hose_bottom": "PCH119060", "anc_exp_hose_bleed": "PCH117840",
    "anc_expansion_tank": "PCF101590", "anc_radiator": "PCC500170", "anc_intercooler": "FTP8030", "anc_cooling_pack": "PFI100041", "anc_fan_cowl": "ESR2308", "anc_oil_pipes": "PBP500190, PBP500200",
    "anc_hose_ic_out": "ESR2309", "anc_ic_pipe": "PNH102092, PNH102082 (hoses)", "anc_exh_downpipe": "ESR2297 (without catalyst)", "anc_exh_silencer": "ESR4526", "anc_exh_tailpipe": "ESR4527",
    "anc_exh_hanger_1": "ESR2087 (bracket), ESR3172 (rubber)", "anc_exh_hanger_2": "ESR3172 (rubber)", "anc_exh_hanger_3": "ESR3294 (bracket), ESR3172 (rubber)", "anc_heater_blower": "UTP1910",
    "anc_heater_hose_in": "BTR8396", "anc_heater_hose_out": "BTR8395", "anc_accelerator_cable": "NTC9359", "anc_fuel_lines": "ESR3132 (tank to lift pump)", "int_steering_column": "NTC9068",
    "int_column_shroud_upper": "LR048112", "int_ignition_lock": "LR077439", "int_column_stalks": "XPB101290 (left), AMR6106 (right)", "int_floor_L": "ALR1743", "int_floor_R": "ALR1742",
    "int_tunnel_diaphragm": "RTC6826", "int_gaiter_gear": "BTR1698", "int_handbrake_gaiter": "MRC9571", "int_seat_base_lid_L": "ALR5110", "int_fuse_block": "PRC4826", "int_ip_speedo": "PRC7374",
    "int_ip_fuel": "PRC7313", "int_ip_switches": "AFU4209L (hazard), YUE100530 (rear fog), YUF101500 (rear window)", "int_ip_heater_ctrl": "347586", "int_seat_FL_runners": "LR045272",
    "int_seat_FR_runners": "LR045271", "body_bonnet_hinges": "AHU710010", "body_bonnet_stay": "MUC4208", "body_wing_R": "ALR9936", "body_wing_L": "ALR9935", "body_turret_cover_L": "LR031509",
    "body_turret_cover_R": "LR031509", "body_wing_eyebrow_R": "MRC9378", "body_wing_eyebrow_L": "MRC9377", "body_tub_eyebrow_L": "ALO710010", "body_tub_eyebrow_R": "ALO710010",
    "body_wing_vent_R": "AWR2214", "body_wing_vent_L": "AWR2217", "body_wing_side_vent": "BTR6188", "body_lamps_F_L": "XBC104480 (headlamp), LR048189 (side lamp), LR048188 (indicator)",
    "body_lamps_F_R": "XBC104480 (headlamp), LR048189 (side lamp), LR048188 (indicator)", "body_repeater_L": "AHU2592", "body_repeater_R": "AHU2592",
    "body_lamps_R_L": "LR048200 (stop and tail), LR048187 (indicator), PRC7254 (fog)", "body_lamps_R_R": "LR048200 (stop and tail), LR048187 (indicator), PRC7263 (reverse)",
    "body_plate_lamp": "XFC100550", "body_interior_lamp": "AMR3155", "body_mudflap_F_R": "LR055323", "body_mudflap_F_L": "LR055333", "body_mudflap_R_R": "LR055332", "body_mudflap_R_L": "LR055340",
    "body_grille_panel": "ASJ710050", "body_grille": "LR038615", "body_badge": "DAS100150", "body_bonnet_badge": "BTR1045", "body_badge_rear": "DAH100680", "body_door_seal_R": "LR077687",
    "body_door_seal_L": "LR077686", "body_vent_flap_R": "ASR1154", "body_vent_flap_L": "ASR1153", "body_windscreen": "LR055318", "body_windscreen_seals": "LR055345 (lower), LR055344 (upper)",
    "body_windscreen_glass": "LR042760", "body_interior_mirror": "CTB500140", "body_sun_visor_R": "MXC1394LUH", "body_sun_visor_L": "MXC1395LUH", "body_wipers": "PRC4277 (arm), LR079891 (blade)",
    "body_door_R": "BDA710020", "body_door_L": "BDA710030", "body_door_glass_R": "ALR4773", "body_door_glass_L": "ALR4771", "body_door_handle_R": "MXC7652", "body_door_handle_L": "MXC7651",
    "body_door_hinges_R": "LR077708 (upper), LR074026 (lower)", "body_door_hinges_L": "LR077707 (upper), LR077690 (lower)", "body_mirror_L": "MTC5084 (head), MTC5083 (arm)",
    "body_mirror_R": "MTC5084 (head), MTC5083 (arm)", "body_sill_R": "RTC6205", "body_sill_L": "RTC6206", "body_lamp_cover_R": "MTC7878", "body_lamp_cover_L": "MTC7879", "body_fuel_cap": "STC4072", "body_spare_carrier": "ALR2378 (plate), ALR4125 (stud plate)",
    "body_side_R": "MWC9450", "body_side_L": "MWC9451", "body_side_seals_R": "MXC3684 (top), ALR5056 (lower)", "body_side_seals_L": "MXC3685 (top), ALR5056 (lower)", "body_side_window_R": "MWC4734",
    "body_side_window_L": "MWC4735", "body_quarter_glass_L": "MWC4715", "body_quarter_glass_R": "MWC4715", "body_alpine_light_L": "MWC4714", "body_alpine_light_R": "MWC4714",
    "body_roof": "AKA710750LYQ", "body_headlining": "LR033204 (front), LR033216 (rear)", "body_rear_door": "ALR6851", "body_rear_door_seal": "LR044314", "body_rear_door_glass": "MWC4713 (heated)",
    "body_rear_door_trim": "BTR9712LOY (dark granite)", "body_rear_door_stay": "LR016708", "body_rear_wiper": "LR033006 (arm), LR079891 (blade)",
    "body_rear_door_hinges": "LR082984 (upper), LR075817 (middle and lower)",
}


def note(key):
    return NOTES.get(key) or NOTES.get(re.sub(r"_(FL|FR|RL|RR|L|R)$", "", key), "")


def code(key):
    return CODES.get(key, "")


def label(key, text):
    return LABELS.get(key, text)


def facts(key, info):
    out = {**{k: str(v) for k, v in info.items()}, **INFO.get(key, {})}
    return {k: v.replace("LH side", "left-hand side").replace("RH side", "right-hand side").replace("LH ", "left-hand ").replace("RH ", "right-hand ") for k, v in out.items()}


def words(key):
    return WORDS.get(key) or WORDS.get(re.sub(r"_(FL|FR|RL|RR|L|R)$", "", key), "")



SAME = {      # name on the page: what people type instead
    "bonnet": "hood", "front wing": "front fender, front quarter", "wing": "fender", "windscreen": "windshield, wind shield, front glass", "wheel arch eyebrow": "fender flare, wheel arch flare, arch flare, arch trim, wheel arch, flare, spat",
    "lamp": "light", "headlamp": "headlight, head light, head lamp", "front lamp": "side light, sidelight, parking light, turn signal, blinker, indicator, direction indicator, front light", "rear lamp": "tail light, tail lamp, taillight, rear light, brake light, stop light, stop lamp, fog light, fog lamp, reverse light, reversing light, backup light",
    "side repeater lamp": "side marker, side indicator, repeater", "number plate lamp": "license plate light, licence plate light, number plate light, plate light", "interior lamp": "interior light, dome light, courtesy light, cab light, roof light",
    "interior mirror": "rear view mirror, rearview mirror, inside mirror", "door mirror": "side mirror, wing mirror, side view mirror", "alpine light": "alpine window, roof window, safari window, skylight", "sliding side window": "sliding window, side window",
    "rear door": "tailgate, tail gate, safari door, back door", "spare wheel carrier": "spare tire carrier, tire carrier, tyre carrier, spare carrier, swing out", "spare wheel": "spare tire, spare tyre, spare", "road wheel": "rim, wolf wheel, steel wheel, steelie", "wheel nut": "lug nut, lug, wheel stud, wheel bolt",
    "tyre": "tire", "bulkhead": "firewall, footwell", "rear body tub": "trunk, tub, rear tub, quarter panel, body shell, truck bed, load bed", "sill panel": "rocker panel, rocker, sill", "mudflap": "mud flap, mudguard, splash guard", "radiator grille": "grill, front grill", "badge": "emblem, logo, decal",
    "headlining": "headliner, head liner, roof lining", "door trim casing": "door card, door panel, door trim, inner door panel", "upper body side": "hard top side, hardtop side, side panel", "roof": "hard top, hardtop", "door aperture seal": "door seal, weatherstrip, weather strip, door rubber", "fuel filler cap": "gas cap, petrol cap, fuel cap, diesel cap",
    "fuel tank": "gas tank, petrol tank, diesel tank", "chassis frame": "frame, chassis, rear crossmember, outrigger", "damper turret": "shock tower, turret, shock turret, suspension turret", "damper": "shock absorber, shock", "coil spring": "coil", "steering damper": "steering stabilizer, steering stabiliser, stabilizer",
    "engine": "motor, 300tdi, tdi, 300 tdi", "gearbox": "transmission, gear box, trans, r380", "transfer box": "transfer case, t case, tcase, xfer case, lt230", "transfer gear lever": "hi lo lever, high low lever, transfer lever, low range lever, diff lock lever", "gear lever": "gear stick, gearstick, shifter, shift lever, stick shift, gear shift, gear knob",
    "propeller shaft": "driveshaft, drive shaft, propshaft, prop shaft, prop", "universal joint": "u joint, ujoint, uj", "sliding joint": "slip joint", "half shaft": "axle shaft, halfshaft", "cv joint": "cv, constant velocity joint", "crown wheel": "ring gear and pinion, ring and pinion", "differential": "diff, third member, pumpkin",
    "swivel housing": "steering knuckle, knuckle, hub carrier", "swivel ball": "chrome ball, swivel", "hub": "wheel bearing", "brake disc": "brake rotor, rotor, brake disk, disc brake", "brake caliper": "brake pad, pad", "transmission brake": "drum brake, handbrake drum, parking brake drum",
    "handbrake lever": "e brake, ebrake, emergency brake, parking brake, hand brake, handbrake", "track rod": "trackrod, tie rod, tie rod end, track rod end", "drag link": "relay rod, steering rod", "drop arm": "pitman arm, pitman", "panhard rod": "track bar, panhard", "radius arm": "leading arm, front arm", "trailing link": "trailing arm, rear arm",
    "a frame": "aframe, a arm, wishbone, upper link", "steering box": "steering gear, pas box, power steering box", "sump": "oil pan", "silencer": "muffler", "tail pipe": "tailpipe, exhaust tip", "front pipe": "downpipe, down pipe", "exhaust system": "exhaust", "turbocharger": "turbo, turbo charger",
    "rocker cover": "valve cover, cam cover", "tappet": "lifter, valve lifter, cam follower", "push rod": "pushrod", "crankshaft": "crank", "crankshaft pulley": "harmonic balancer, crank pulley, balancer", "auxiliary drive belt": "serpentine belt, fan belt, alternator belt, v belt, drive belt", "viscous fan": "cooling fan, radiator fan, fan clutch",
    "fan cowl": "fan shroud, shroud", "timing belt": "cam belt, cambelt, timing chain, timing kit", "engine mounting": "motor mount, engine mount", "gearbox mounting": "transmission mount, gearbox mount", "glow plug": "heater plug, glowplug, spark plug, sparkplug", "injection pump": "injector pump, ip, bosch pump, diesel pump, fuel pump, fip",
    "fuel lift pump": "lift pump, feed pump", "spill return hose": "leak off pipe, leak off, spill rail, spill pipe", "inlet manifold": "intake manifold, intake", "starter motor": "starter", "alternator": "generator", "acoustic cover": "engine cover, beauty cover", "power steering pump": "pas pump, ps pump",
    "clutch cover": "pressure plate", "clutch driven plate": "clutch disc, clutch disk, clutch plate, friction plate", "release bearing": "throwout bearing, throw out bearing", "bell housing": "bellhousing", "expansion tank": "coolant tank, header tank, overflow tank, coolant reservoir, overflow bottle", "coolant": "antifreeze, water hose",
    "air cleaner": "air filter, air box, airbox", "washer bottle": "washer tank, washer reservoir, washer fluid", "wiper": "wiper blade, wiper arm, windshield wiper, windscreen wiper", "brake servo": "brake booster, servo, booster", "master cylinder": "brake master", "battery lead": "battery cable, battery terminal, ground strap, earth strap",
    "accelerator cable": "throttle cable, gas cable", "accelerator pedal": "gas pedal, throttle pedal, throttle", "heater matrix": "heater core", "heater blower": "heater fan, blower motor, blower", "facia": "dashboard, dash, dash board, fascia, dash panel", "crash pad": "dash pad, dash top", "instrument panel": "gauge cluster, instrument cluster, gauge, instrument, cluster",
    "speedometer": "speedo, odometer", "warning light": "idiot light, telltale, dash light", "ignition and steering lock": "ignition switch, ignition, ignition key, key, ignition barrel, steering lock", "column stalk switch": "turn signal switch, indicator switch, wiper switch, headlight switch, stalk",
    "cubby box": "center console, centre console, console, armrest, arm rest, cup holder", "head restraint": "headrest, head rest", "seat squab": "seat back, backrest", "seat belt": "seatbelt, safety belt", "bench seat": "jump seat, rear seat, back seat, side seat, dickey seat, inward facing seat", "seat base": "seat box, seatbox",
    "floor plate": "floor panel, floor pan, floor", "gearbox tunnel cover": "transmission tunnel, tunnel", "mat": "floor mat, rubber mat, carpet", "grab handle": "oh shit handle, grab bar", "fusebox": "fuse box, fuse block, fuse", "front bumper": "bumper",
}

WORDS = {     # more words for one part, by key
    "chassis": "cross member crossmember rail ladder outrigger", "body_lamps_F": "headlamp headlight lens bulb", "body_lamps_R": "lens fog reversing indicator", "body_bulkhead": "firewall footwell", "body_wing_vent": "snorkel air intake", "body_wing_side_vent": "heater", "eng_engine": "300tdi long block",
    "eng_block": "short block", "trn_gearbox": "r380 manual", "trn_transfer": "lt230 diff lock", "trn_transfer_lever": "diff lock low range", "ax_halfshaft_FL": "cv", "ax_halfshaft_FR": "cv", "ax_caliper": "brake pads", "eng_turbo": "garrett t25", "anc_cooling_pack": "radiator intercooler", "wheel_FL": "rim", "wheel_FR": "rim",
    "wheel_RL": "rim", "wheel_RR": "rim", "int_ip_heater_ctrl": "heater knob slider", "int_ip_fan_ctrl": "heater knob slider", "body_rear_door": "safari door tailgate", "ax_panhard": "track bar", "int_seat_base": "seat box", "eng_injection_pump": "fuel pump bosch",
}

FINE = r"brake_drum|mud_shield|swivel_ball$|seat_\w+_(cushion|squab)|bench_\w+_(cushion|back)|steering_wheel|wheel_\w+_(rim|disc)|lamp|lens|grille|(door|side|windscreen|glass|window)\w*(seal|rubber|gasket)|badge|speedo|_ip_"

PLAN = [      # the whole order, one list per step; the first of a step leaves first
    ["wheel_spare"], ["body_bonnet"], ["body_door_L"], ["body_door_R"], ["body_door_seal_L", "body_door_seal_R"], ["body_rear_door"], ["body_roof"], ["int_belt_FL", "int_belt_FR"], ["body_side_L", "body_side_R"], ["body_windscreen"],
    ["int_seat_FL"], ["int_cubby_box", "int_seat_FR"], ["int_belt_RL1", "int_belt_RL2", "int_belt_RR1", "int_belt_RR2", "int_bench_L", "int_bench_R"],
    ["int_steering_wheel"], ["int_instrument_panel"], ["int_facia"], ["int_steering_column"], ["int_pedals", "int_mat_FL", "int_mat_FR"], ["int_mat_load", "int_mat_wall"],
    ["int_handbrake", "int_tunnel"], ["int_seat_base", "anc_battery"], ["int_floor_L", "int_floor_R", "trn_handbrake_cable"], ["body_sill_L", "body_sill_R"], ["body_tub"],
    ["bumper_front"], ["anc_air_cleaner"], ["anc_expansion_tank", "anc_washer_bottle"], ["body_wing_L", "body_wing_R", "anc_fuel_filter", "anc_fuel_lines"], ["body_grille_panel", "anc_horn"],
    ["anc_cooling_hoses", "anc_cooling_pack"], ["anc_heater"], ["anc_accelerator_cable", "anc_brake_servo", "anc_clutch_master", "anc_pas_reservoir", "anc_brake_pipes"], ["ax_steering_shaft"], ["body_bulkhead"],
    ["trn_propshaft_F", "trn_propshaft_R"], ["anc_exhaust"], ["fuel_tank"], ["eng_engine"], ["trn_transfer", "trn_gearbox"], ["wheel_FL", "wheel_FR", "wheel_RL", "wheel_RR"],
    ["ax_steering_damper", "ax_drag_link", "ax_track_rod", "ax_steering_box"], ["ax_shock_FL", "ax_shock_FR", "ax_shock_RL", "ax_shock_RR", "ax_shock_bracket_RL", "ax_shock_bracket_RR"],
    ["ax_breather_front", "ax_panhard", "ax_panhard_bracket", "ax_front_axle", "ax_spring_FL", "ax_spring_FR", "ax_radius_arm_L", "ax_radius_arm_R"],
    ["ax_breather_rear", "ax_aframe", "ax_rear_axle", "ax_spring_RL", "ax_spring_RR", "ax_trailing_arm_L", "ax_trailing_arm_R"], ["chassis"],
]
APART = ("body_door_seal_L", "body_door_seal_R", "trn_handbrake_cable")      # in the model they belong to the bulkhead; without roof and windscreen they would stand in the air, so they leave right after the doors; the cable belongs to the transfer box, and its front end would stick up in the air once the lever is off
# these would stand on edge on the floor
LAY_FLAT = ("body_side_L", "body_side_R", "body_side_seals_*", "body_mirror_*", "body_windscreen", "body_windscreen_glass",
            "body_windscreen_seals", "int_steering_wheel", "trn_handbrake_cable", "anc_pas_hose_return", "anc_horn",
            "body_alpine_light_*", "body_spare_carrier", "body_rear_door_handle")
# the catches are riveted to the seat box; hanging from the lids they held these above the floor
MOVE = {f"lid_{s}_{x}": ("int_seat_base", f"lid_{s}_catch_loop") for s in "LR" for x in ("catch", "catch_loop")}
STANDS = ("wheel_FL", ((-0.62, -0.37), (-0.62, 0.37), (2.90, -0.37), (2.90, 0.37)))      # from this step on the frame rests on axle stands, as in the video
