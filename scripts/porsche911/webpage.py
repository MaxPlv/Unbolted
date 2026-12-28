"""Words and order of the interactive page for the 1983 Porsche 911 SC (web/porsche911, unbolted.relaxgames.studio/porsche911/). Plain data, no bpy.

Units and the order of disassembly are in webpage_units.py, factory numbers in webpage_codes.py (written by scripts/web_codes_porsche.py)."""
import fnmatch
import re

from .webpage_units import BASE, BUNDLES, PLAN                                                                    # noqa: F401
try:
    from .webpage_codes import CODES
except ImportError:                                                                                              # the very first run of web_codes_porsche.py
    CODES = {}

CHANNEL = "https://www.youtube.com/@UnboltedCars"
PAGE = dict(      # the page's own words (web/page/index.html, scripts/web_site.py)
    title="Porsche 911 SC in 3D, part by part", desc="Rotate a 1983 Porsche 911 SC Coupe in 3D, take it apart in {steps} steps, and click any of {parts} parts to see what it is, with Porsche part numbers.",
    aria="a Porsche 911 SC", h1="Porsche 911 SC, part by part", sub="1983 Coupe, US market, 3.0 flat-six", full="Porsche 911 SC", short="911 SC", codes="part number", example="the 1983 US car had a different cover here",
    told=f'<a href="{CHANNEL}" target="_blank" rel="noopener">under any video on our YouTube channel</a>', video=CHANNEL, watch="Watch our videos", bared="bare shell",
    maker="Porsche", cover="cover_porsche911.jpg", cover_alt="A red Porsche 911 SC with its parts laid out on the floor around it",
    js=dict(code="Part number", shop="https://www.ebay.com/sch/i.html?_nkw=", shopwords="Porsche 911 SC", brand="Porsche", byNumber=True,
            groups=dict(electrics="Electrics and wiring", axles="Suspension and steering", wheels="Wheels and brakes", ancillaries="Fuel, controls, heating and A/C", powertrain="Engine, exhaust and transaxle"),
            source="Part numbers are from Porsche's parts catalog for the 1983 US 911 SC. Some have been superseded. Check yours before ordering."),
)
FILM = dict(      # settings of the film (episode.py) that the page does not share; web_export.py puts them into `director`
    BUNDLES=BUNDLES, LABELS={}, INFO={}, OUT={}, EXPLODE_CACHE="build/porsche911_web_explode.json", PACK_TIGHT=False, ZONES={}, PLOT_MAX=0.0, FIELDS={k: (-60.0, 60.0, 3.0 + 400 * i, 400.0 + 400 * i) for i, k in enumerate("RFBX")}, FIELDS_FAR_FIRST=(), GROUP_FIELDS={}, ACTS=[dict(match=list(s), kind="batch") for s in PLAN],
)

GROUP = {**dict.fromkeys(("front_crossmember", "steering_rack"), "axles"), **dict.fromkeys(("battery", "fuse_panel", "fuse_lid", "horn_L", "horn_H", "cruise_servo", "antenna", "wiper_drive", "wiper_arm_L", "wiper_arm_R", "relay_plate"), "electrics"),
         **dict.fromkeys(("brake_booster", "brake_lines"), "wheels")}      # the page's own shelves of the parts list, for whole units

LABELS = {
    "hood": "Hood", "mirror_L": "Mirror, left door", "mirror_R": "Mirror, right door", "ac_compressor": "A/C compressor",
    "wheel_FL": "Wheel, front left", "wheel_FR": "Wheel, front right", "wheel_RL": "Wheel, rear left", "wheel_RR": "Wheel, rear right",
    "seat_cushion_L": "Sports seat, left", "seat_cushion_R": "Sports seat, right", "engine": "3.0 flat-six engine", "gauge_tacho": "Tachometer", "gauge_cover": "Gauge panel with five gauges", "dash_trim": "Dashboard",
    "gearbox_carrier": "Transmission crossmember", "steering_column_tube": "Steering column", "pedal_bracket": "Pedals and pedal bracket", "exhaust_system": "Exhaust and heat exchangers", "hood_release": "Hood release",
    "sunroof_gear": "Sunroof drive", "pedal_board_L": "Pedal floor board", "pedal_board_R": "Toe board, right", "bumper_front": "Front bumper", "carpet_front_L": "Front carpet, left", "fuse_panel": "Fuse and relay panel, trunk",
    "vin_plate": "VIN plate", "door_L": "Door, left", "door_R": "Door, right", "battery_plus_clamp": "Battery positive terminal", "battery_pole_cover": "Positive terminal cover", "oil_return_L1": "Oil return tube, left front",
    "oil_return_L2": "Oil return tube, left rear", "oil_return_R1": "Oil return tube, right front", "oil_return_R2": "Oil return tube, right rear", "intake_boot": "Intake boot", "heater_hose_R2": "Heater hose, lower right",
    "ac_evaporator": "A/C evaporator", "ac_condenser_front": "Front A/C condenser", "ac_condenser_rear": "Rear A/C condenser", "ac_drier": "A/C receiver drier", "cooling": "Cooling fan, alternator and engine tins",
    "tool_spanner_17": "Double open-end wrench, 17 x 19", "tool_spanner_14": "Double open-end wrench, 14 x 15", "tool_spanner_12": "Double open-end wrench, 12 x 13", "tool_spanner_10": "Double open-end wrench, 10 x 11", "tool_spanner_8": "Double open-end wrench, 8 x 9",
    "heater_socket_R1": "Reducing socket",
    "horn_L": "Horn, low note", "horn_bracket_L": "Horn bracket, low note", "horn_bracket_H": "Horn bracket, high note",
    "fuse_block_rear": "Rear fuse box, 3 fuses", "horn_L_support": "Horn support, low note", "horn_H_support": "Horn support, high note", "window_switch_L0": "Window switch, driver's side", "window_switch_L1": "Window switch for the passenger's side",
    **{f"relay_front{i}": f"Relay {i + 1} in the trunk" for i in (0, 1, 3)}, **{f"relay_rear{i}": f"Relay {i + 1} in the engine compartment" for i in (0, 1)},
}
TERMS = [      # the model speaks half British; order matters
    (r"[Ww]indscreen", "windshield"), (r"\bbonnet\b", "hood"), (r"\bRev counter", "Tachometer"), (r"\bSilencer\b", "Muffler"), (r"\bsilencer\b", "muffler"), (r"\bbrake servo\b", "brake booster"),
    (r"^Front luggage compartment\b", "Trunk"), (r"\bluggage compartment\b", "trunk"), (r"Double open-end spanner", "Double open-end wrench"), (r"\bspanner\b", "wrench"), (r"\bGearbox\b", "Transmission"), (r"\bgearbox\b", "transmission"),
    (r"\bbulkhead\b", "firewall"), (r"\b([Ss])wivelling", r"\1wiveling"), (r"\btowards\b", "toward"), (r"\bLoudspeaker\b", "Speaker"), (r"\bloudspeaker\b", "speaker"), (r"\bWindow lifter", "Window regulator"), (r"\bwindow lifter", "window regulator"), (r"\bArm rest\b", "Armrest"), (r"\bfresh air nozzle\b", "vent"),
    (r"\bTie-wrap", "Cable tie"), (r"^Shift coupling cover", "Shift coupling cover"), (r"\bWire pull of the heater\b", "Heater pull cable"), (r"\bbonnet\b", "hood"), (r"\bFront lid\b", "Hood"), (r"\bbrake disc\b", "brake disc"), (r"\bfog headlamps\b", "fog lamps"), (r"\bnumber plate\b", "license plate"),
]
_SIDE = re.compile(r"_(?:(L)|(R)|(left)|(right))\d?$")


def _plain(text):
    for a, b in TERMS:
        text = re.sub(a, b, text)
    return text[:1].upper() + text[1:]


def label(key, text):
    if key in LABELS:
        return LABELS[key]
    text, m = _plain(text), _SIDE.search(key)
    if m and not re.search(r"\b(left|right|driver's|passenger's)\b", text, re.I):
        text += ", left" if m[1] or m[3] else ", right"
    return text


def facts(key, info):
    if re.fullmatch("wheel_[FR][LR]", key): info = {"Rim": "Forged alloy, 6J x 16" if key[6] == "F" else "Forged alloy, 7J x 16", **info}
    return {k: _plain(str(v)) if not str(v)[:1].isdigit() else str(v) for k, v in info.items() if k not in ("Part number", "Part")}


CODES_OWN = {k: "930.107.040.01" for k in ("oil_return_L1", "oil_return_L2", "oil_return_R1", "oil_return_R2")}      # corrections to what web_codes_porsche.py finds; "" takes a number away


def code(key):
    return CODES.get(key, "")


_ROUTE = "Its route is approximate."
_SHAPE = "Its shape follows the catalog figure. Its place in the car is approximate."
NOTES = [      # what is not certain is said on the page (research/porsche911_remaining.md); the first line that fits is used
    ("body_shell", "The heater pipes inside the rocker panels are not modeled. The underside is shown clean, without undercoating."),
    ("wiring", "The harnesses are the ones the catalog lists for this car. Their routes and wire colors are approximate, so do not use them as a wiring diagram."),
    ("harness_*", "Its route and wire colors are approximate. This is not a wiring diagram."), ("ac_harness_*", "Its route and wire colors are approximate. This is not a wiring diagram."), ("door_contact_wire_*", _ROUTE), ("cable_starter", _ROUTE),
    ("brake_line*", _ROUTE), ("rear_brake_line", _ROUTE), ("connecting_lines", _ROUTE), ("ac_lines", "The routes are approximate."), ("ac_hose_*", _ROUTE), ("washer_hoses", _ROUTE), ("washer_fill_hose", _ROUTE), ("lamp_washer_hoses", _ROUTE),
    ("clutch_cable", _ROUTE), ("hand_brake_cable_*", _ROUTE), ("heater_cables", _ROUTE), ("heater_link_*", _ROUTE), ("cruise_cable", _ROUTE), ("mirror_cable_*", _ROUTE), ("sunroof_cable_*", _ROUTE), ("cables", "The routes are approximate."),
    ("ac_evaporator", _SHAPE), ("ac_inlet", _SHAPE), ("ac_blower_resistor", _SHAPE), ("ac_relay", _SHAPE), ("ac_thermostat", _SHAPE), ("ac_distributor*", _SHAPE), ("ac_ducts", _SHAPE.replace("Its shape follows", "Their shape follows").replace("Its place", "Their place")),
    ("fuel_pump*", _SHAPE), ("fuel_line_*", _SHAPE), ("vent_tank", _SHAPE + " There is no more room behind the fender for a thicker one."), ("relay_plate", "Which relay sits where is approximate."), ("fuse_panel", "Which relay sits where is approximate."),
    ("crankcase_left", "The outer dimensions of the crankcase are approximate."), ("main_shaft", "The gear set is shown 6.5 % shorter than the real one."), ("pinion_shaft", "The gear set is shown 6.5 % shorter than the real one."),
    ("antenna", "The size of the drive is approximate."), ("radio", "The depth of the case is approximate."), ("door_lock_*", "The mechanism is simplified."), ("window_lifter_*", "The mechanism is simplified."), ("sunroof_gear", "The mechanism is simplified."),
    ("tool_*", "The sizes of the tools are approximate."), ("glove_lid", "Simplified."), ("floor_caps", "The catalog lists 24 plugs. The model has the 15 whose places are known."),
    ("bumper_front", "The fasteners inside the bumper are not modeled."), ("bumper_rear", "The fasteners inside the bumper are not modeled."),
]


def note(key):
    return next((t for p, t in NOTES if fnmatch.fnmatchcase(key, p)), "")


WORDS = {     # more words for one part, by key
    "body_shell": "unibody chassis frame tub floor pan rocker firewall", "engine": "930/16 3.0 motor boxer flat six long block", "gearbox": "915 transmission gear box", "wheel_FL": "fuchs rim tire", "wheel_FR": "fuchs rim tire", "wheel_RL": "fuchs rim tire", "wheel_RR": "fuchs rim tire",
    "injection": "cis k-jetronic fuel injection", "cooling": "engine fan shroud", "exhaust_system": "headers cat converter ssi", "spare_wheel": "spacesaver collapsible", "oil_tank": "dry sump", "chain_tensioner_L": "carrera tensioner", "chain_tensioner_R": "carrera tensioner",
    "strut_L": "shock macpherson", "strut_R": "shock macpherson", "engine_lid": "decklid grille", "trailing_arm_L": "banana arm", "trailing_arm_R": "banana arm", "half_shaft_L": "axle cv", "half_shaft_R": "axle cv", "air_filter_housing": "airbox pop-off valve",
    "bellows_front_L": "accordion", "bellows_front_R": "accordion", "bellows_rear_L": "accordion", "bellows_rear_R": "accordion", "rear_reflector": "porsche script heckblende", "cdi_unit": "bosch cd box", "relay_plate": "cdi", "fresh_air_box": "smugglers box blower",
    "guard_rear_L": "bumperette", "guard_rear_R": "bumperette", "gauge_cover": "instrument cluster speedometer tachometer clock", "heat_exchanger_L": "header", "heat_exchanger_R": "header", "oil_coil": "trombone cooler",
}


def words(key):
    return WORDS.get(key, "")


SAME = {      # name on the page: what people type instead
    "hood": "bonnet, front lid", "engine lid": "decklid, deck lid, rear lid, trunk lid, engine cover, engine hood", "fender": "wing, quarter", "body shell": "chassis, frame, unibody, tub, monocoque, floor pan, firewall, rocker, quarter panel", "trunk": "frunk, boot, luggage compartment",
    "windshield": "windscreen, front glass", "rear window": "rear windshield, back glass, rear glass", "rear side window": "quarter window, quarter glass, side glass", "bumper bellows": "accordion, bumper boot, bumper boots", "rear bumper guard": "bumperette, overrider",
    "front spoiler lip": "chin spoiler, air dam, spoiler", "apron": "valance", "rocker panel trim": "rocker cover, sill trim", "rear reflector panel": "reflector, center reflector, heckblende", "headlamp": "headlight, head light, head lamp", "tail light": "tail lamp, taillight, rear light, brake light, reverse light, backup light",
    "fog lamp": "fog light, driving light", "antenna": "aerial", "mirror": "side mirror, wing mirror, door mirror, rear view mirror", "sunroof": "sun roof, moonroof", "door trim panel": "door card, door panel", "window regulator": "window lifter, window winder", "door pocket": "map pocket",
    "wheel": "rim, fuchs, alloy, alloy wheel", "spare wheel": "spare tire, spare, spacesaver, space saver", "tire compressor": "air pump, air compressor, inflator", "headliner": "headlining, head liner, roof lining", "carpet": "floor mat, mat, rug", "seat": "recaro, bucket seat", "sun visor": "sunvisor", "seat belt": "seatbelt, safety belt",
    "dashboard": "dash, dash board, dash pad, facia, fascia", "gauge": "instrument, cluster, dial", "tachometer": "tach, rev counter, rpm", "speedometer": "speedo, odometer", "clock": "timepiece", "glove compartment": "glovebox, glove box", "center console": "centre console, console", "cassette radio": "stereo, blaupunkt, head unit",
    "parking brake": "handbrake, hand brake, e brake, ebrake, emergency brake", "gearshift": "shifter, gear lever, shift lever, stick, gear stick", "shift coupling": "shift coupler", "steering column": "column", "ignition switch": "ignition, ignition lock, key", "accelerator pedal": "gas pedal, throttle pedal", "steering gear": "steering rack, rack and pinion, rack",
    "steering shaft": "steering column u joint", "tie rod": "track rod, turbo tie rod, tie rod end", "control arm": "a arm, wishbone, a-arm", "strut": "shock, shock absorber, damper, macpherson", "shock absorber": "shock, damper", "anti-roll bar": "sway bar, stabilizer bar, stabilizer, roll bar", "trailing arm": "banana arm, semi trailing arm",
    "torsion bar": "spring, springs", "half shaft": "axle, axle shaft, driveshaft, cv axle, cv joint", "brake caliper": "calliper, brake pad, pads", "brake disc": "rotor, brake rotor, brake disk", "brake booster": "servo, brake servo, vacuum servo", "master cylinder": "brake master", "brake fluid reservoir": "brake reservoir",
    "fuel tank": "gas tank, petrol tank", "fuel filler": "gas cap, fuel cap, petrol cap, filler", "fuel accumulator": "accumulator", "fuel distributor": "fuel head, cis, metering unit, k jetronic", "air flow sensor": "airflow meter, air flow meter, sensor plate", "warm-up regulator": "wur, control pressure regulator", "air filter": "air cleaner, airbox, air box",
    "intake pipe": "intake runner, intake manifold, manifold", "injector": "fuel injector", "throttle body": "throttle", "carbon canister": "charcoal canister, evap canister", "oxygen sensor": "o2 sensor, lambda sensor, lambda", "catalytic converter": "cat, catalyst", "muffler": "silencer, exhaust box", "exhaust tip": "tailpipe, tail pipe",
    "heat exchanger": "heater box, header, exhaust manifold, ssi", "crankcase": "engine case, block, engine block", "crankshaft": "crank", "crankshaft pulley": "crank pulley", "cylinder head": "head", "valve cover": "rocker cover, cam cover", "camshaft": "cam", "camshaft housing": "cam tower, cam carrier", "timing chain": "cam chain",
    "chain tensioner": "timing chain tensioner", "connecting rod": "con rod, conrod, rod", "cylinder": "barrel, jug", "oil return tube": "push rod tube, oil tube", "oil strainer": "oil screen, sump screen", "cooling fan": "engine fan, blower fan", "fan housing": "fan shroud, shroud", "fan belt": "alternator belt, v belt", "alternator": "generator",
    "engine cover plate": "engine tin, tin, shroud", "distributor": "dizzy", "ignition wire": "plug wire, spark plug wire, ignition lead, spark plug lead", "ignition control unit": "cdi, cd box, cd unit, ignition module", "transaxle": "transmission, gearbox, gear box", "pressure plate": "clutch cover", "clutch disc": "clutch plate, clutch disk, friction plate",
    "release bearing": "throwout bearing, throw out bearing", "starter motor": "starter", "differential": "diff, final drive", "synchro": "synchronizer, synchro ring", "a/c compressor": "ac compressor, air conditioning compressor, york", "a/c": "ac, air con, aircon", "evaporator": "ac evaporator", "condenser": "ac condenser", "receiver drier": "receiver dryer, dryer",
    "washer fluid reservoir": "washer tank, washer bottle", "wiper": "windshield wiper, wiper blade", "wiring harness": "wiring, loom, wire", "fuse": "fuse box, fusebox, fuse block", "horn": "hooter", "cruise control": "tempostat", "battery": "accumulator battery", "jack": "car jack", "fresh-air blower": "heater fan, heater blower, blower motor", "oil cooler": "trombone cooler, front oil cooler",
}

FINE = r"seat_(cushion|backrest)|rear_(cushion|backrest)|steering_wheel|sw_|rim|star|lamp|lens|gauge|dial|needle|seal|badge|script|logo|crest|fan_impeller|valve_cover|knob"
LAY_FLAT = ("door_[LR]", "windshield", "rear_window", "quarter_glass_*", "side_trim_*", "back_wall_lining")
MOVE = {f"absorber_bracket_f_{s}": (f"absorber_front_{s}", None) for s in "LR"}      # the seat of the impact absorber leaves with it, or it hangs in the air
# a grommet leaves with the panel it sits in, not with the harness that ran through it: scripts/web_float.py finds the ones left in the air
_GROMMETS = {"boot_lamp": "hood", "airguide": "engine", "tin": "engine", **{f"{g}_{s}": to % s if "%" in to else to
             for g, to in (("turn", "bumper_front"), ("foglead", "front_apron"), ("D1", "door_%s"), ("D2", "door_%s")) for s in "LR"}}
MOVE.update({f"w_g_{g}_{x}": (to, None) for g, to in _GROMMETS.items() for x in ("collar0", "collar1", "pass")}, w_g_roof_pass=("sunroof_gear", None))
MOVE.update({f"w_bay_plug{x}": ("harness_engine", None) for x in ("", "_collar", *(f"_rib{i}" for i in range(5)))})
LIGHT = {"luggage_floor": 0.035, "bh_8|hhR_19|hhL_hose": 0.3, "ah44|ah41b|hhR_20|hfx_out": 0.4, "timing_chain_._links": 0.35, "sb_insert_.|rc_pad_.": 0.35, "distributor_gear": 0.5,
         "hb8_lever|defroster_._frame|sc_thread_.": 0.4, "jack_spindle|sw_seam|sealed_beam_pattern_.|tl_73": 0.5}      # share of the triangles that stays, by hand
MERGE = 0.2       # materials of one part that differ less than this are drawn as one (web_export.py)
STANDS = ("wheel_FL", ((0.45, -0.62), (0.45, 0.62), (1.65, -0.62), (1.65, 0.62)))      # from this step on the shell rests on axle stands under its sills
