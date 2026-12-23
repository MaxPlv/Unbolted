"""What the interactive page says about the FJ40: American names and Toyota catalogue codes. Plain data, no bpy.

CODES: five-digit codes read from the figures of Toyota's parts catalogue for the FJ40LV-KCJA (US, 1977-78); only those that were
actually seen in a figure (research/fj40_audit*.md). Left and right parts share an entry, the catalogue gives them a code each."""
import re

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
    (r"\blitres\b", "liters"), (r"\bmetre\b", "meter"), (r"\bcm³ inline six, gasoline", "cc inline six, gasoline"),
]


def us(s):
    for a, b in TERMS:
        s = re.sub(a, b, s)
    return s


INFO = {      # added to what the model says, or put right after the owners' remarks on IH8MUD (Dec 2026)
    "body_windscreen": {"Folded Down": "Rests on rubber blocks on the hood"},
    "wheel_FL": {"Wheel": "One-piece steel rim, 15 × 5.5 in"},
}

NOTES = {     # what is not certain is said on the page
    "body_lamp_cap": "Added from an owner's description. It was not found in the parts catalog, so its shape and place are approximate.",
    "body_roof_rail": "Shown as a separate part on an owner's advice. Its own catalog number was not found.",
    "body_splash_guard": "Outline and five screws follow the catalog figure. The exact size is approximate.",
    "body_roof_bolts": "The count and sizes are from the catalog. The spacing is approximate.",
    "body_hardtop_bolts": "The count and size are from the catalog. The spacing is approximate.",
}


def note(key):
    return NOTES.get(re.sub(r"_(L|R)$", "", key), "")


CODES = {
    "body_bonnet": "53301", "body_wing": "53801, 53802", "body_wing_panel": "53303, 53304", "body_splash_guard": "53752, 53752A",
    "body_lamps_F": "81510", "body_bib": "53160", "body_bezel": "53111", "body_grille": "53011", "body_tub": "55701", "body_lamps_R": "81550, 81560",
    "body_marker_R": "81750, 81760", "body_reflectors": "81910", "body_cowl_vent": "55781", "body_windscreen": "56301", "body_windscreen_glass": "56111",
    "body_windscreen_hinges": "56306, 56307", "body_windscreen_base_seal": "56211, 56214", "body_windscreen_top_seal": "63161", "body_door": "67001, 67002",
    "body_door_trim": "67601, 67602", "body_door_check": "69141", "body_door_seal": "67861, 67862", "body_roof": "63100", "body_roof_packing": "63162", "body_roof_bolts": "91666-40625, 91666-40630",
    "body_hardtop": "61510, 61520", "body_hardtop_packing": "61539", "body_hardtop_bolts": "91665-40625", "body_dome_lamp": "81240", "body_rear_door": "67005",
    "body_spare_carrier": "51900", "int_dash": "55301", "int_dash_pad": "55404", "int_dash_pad_lower": "55492, 55493, 55494", "int_radio_cover": "55453", "int_glovebox": "55510",
    "int_dash_warning_lamp": "81850", "int_dash_heater_lamp": "81930", "int_heater": "87150", "int_tunnel": "58260", "int_mat_F": "58511", "int_mat_R": "58551",
    "int_roll_bar": "74820", "int_sun_visor": "74310, 74320", "int_jack": "09110", "int_horn_switches": "45129, 45131, 45189", "ax_rear_diff_cover": "42109", "ax_rear_diff_cover_gasket": "42183",
}


def code(key):
    k = key
    if k not in CODES:
        k = re.sub(r"_(FL|FR|RL|RR|L|R|M)$", "", key)
    return CODES.get(k, "")
