"""What the interactive page says about the FJ40: American names and Toyota catalogue codes. Plain data, no bpy.

CODES: five-digit codes read from the figures of Toyota's parts catalogue for the FJ40LV-KCJA (US, 1977-78); only those that were
actually seen in a figure (research/fj40_audit*.md). A right-hand part has the odd code, its left-hand twin the next even one
(53801 right fender, 53802 left): SIDES. SAME and WORDS are what owners type into the search box instead of the names on the page."""
import re

PAGE = dict(      # the page's own words (web/page/index.html, scripts/web_site.py)
    title="Toyota Land Cruiser FJ40 in 3D, part by part", desc="Rotate a 1977 Toyota Land Cruiser FJ40 in 3D, take it apart in {steps} steps, and click any of {parts} parts to see what it is.",
    aria="a Land Cruiser FJ40", h1="Land Cruiser FJ40, part by part", sub="1977, US market, 2F engine", full="Toyota Land Cruiser FJ40", short="FJ40", codes="Toyota code", example="the 1977 US truck had six bolts here",
    told='<a href="https://forum.ih8mud.com/threads/1976-78-fj40-taken-apart-in-3d-what-did-i-get-wrong.1387414/" target="_blank" rel="noopener">in the IH8MUD thread</a> or <a href="https://youtu.be/hvc776yx-Ys" target="_blank" rel="noopener">under the video</a>',
    video="https://youtu.be/hvc776yx-Ys", maker="Toyota", cover="cover.jpg", cover_alt="A light blue FJ40 with its parts laid out on the floor around it",
    js=dict(code="Toyota code", shop="https://www.ebay.com/sch/i.html?_nkw=", shopwords="Toyota Land Cruiser FJ40"),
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
    "body_lamp_cap": "The shape follows photos of the part posted by an owner. It was not found in the parts catalog, so the sizes are approximate.",
    "body_roof_rail": "The shape follows photos of the part. Its own catalog number was not found, so the sizes are approximate.",
    "body_roof_rail_cover": "The shape follows photos of the part from a 1969 FJ40. Its own catalog number was not found, so the sizes are approximate.",
    "body_hardtop_packing": "One piece on this body. The separate rear corner rubbers (64834, 64835) belong to the version with a lift gate.",
    "body_hardtop_spacer": "The shape follows a photo of the part. The size is approximate.",
    "chassis_engine_side_cover": "The outline follows the catalog figure. The exact size and the tabs on the frame are approximate.",
    "body_splash_guard": "Outline and five screws follow the catalog figure. The exact size is approximate.",
    "bumper_rear": "The four bolts and the strip follow the catalog figure. The sizes are measured from photos of a 1978 truck, so they are approximate.",
    "body_bonnet_rests": "Shape and position follow photos of 1975 and 1978 trucks and one posted by an owner. The catalog number is not confirmed, and the sizes are approximate.",
    "body_roof_bolts": "The count and sizes are from the catalog. The spacing is approximate.",
    "int_roll_bar": "The sizes follow an owner's measurements of a 1977 truck, the shape follows the catalog figure. The exact position is approximate.",
    "int_jump_seat": "This is the short seat that came with the factory roll bar. The shape follows photos from owners, and the sizes are approximate.",
    "body_hardtop_bolts": "The count and size are from the catalog. The spacing is approximate.",
}


def note(key):
    return NOTES.get(re.sub(r"_(L|R)$", "", key), "")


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


def code(key):
    if key[-2:] in ("_R", "_L") and key[:-2] in SIDES:
        return SIDES[key[:-2]][key[-1] == "L"]
    return CODES.get(key) or CODES.get(re.sub(r"_(FL|FR|RL|RR|L|R|M)$", "", key), "")


def label(key, text):
    return LABELS.get(key) or us(text)


def facts(key, info):
    out = {us(k): us(str(v)) for k, v in info.items()}
    out.update(INFO.get(key, {}))
    if "Part" in out:                                     # the exhaust: its catalogue codes stand with the other codes
        CODES[key] = re.sub(r" \(.*\)$", "", out.pop("Part"))
    return out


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


def words(key):
    return WORDS.get(key) or WORDS.get(re.sub(r"_(FL|FR|RL|RR|L|R|M)$", "", key), "")
