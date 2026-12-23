"""What the published Toyota Land Cruiser FJ40 video says and shows outside the film itself:
the YouTube text (scripts/subtitles.py) and the thumbnails (scripts/thumbs.py, thumb_compose.py).
Plain data, no bpy: it is read by Blender and by the system Python alike."""

# --- titles of the film, as the subtitles give them -------------------------------------------
NAME = "Toyota Land Cruiser FJ40"
SPEC = "2F · 1977"

# --- the YouTube text, English. Chapters: start times in seconds (the first must be 0, each at
# least 10 s), taken from the acts in build/fj40_labels.json.
META = {
    "meta.title": ("Toyota Land Cruiser FJ40 (2F): Every Part, Taken Apart",
                   "video title, at most 100 characters; keep 'Toyota Land Cruiser FJ40 (2F)' as is"),
    "meta.p1": ("A Toyota Land Cruiser FJ40 with the 2F engine (US market, 1977), taken apart down to the last bolt "
                "and put back together. 2,091 parts in 437 assemblies, each one modelled in 3D and labelled "
                "as it comes off.",
                "description, first paragraph"),
    "meta.p2": ("No talking, just the car. Turn on subtitles (CC) to read the part names in your language.",
                "description: the video has no voice; subtitles carry the on-screen labels"),
    "meta.chapters": ("Chapters", "description: heading above the list of chapters"),
    "meta.p3": ("A new car every week. Subscribe to see which one comes apart next.",
                "description: call to subscribe"),
    "meta.disclaimer": ("Independent 3D animation. Not affiliated with or endorsed by Toyota Motor Corporation.",
                        "description: legal line; keep 'Toyota Motor Corporation' as is"),
}
CHAPTERS = [
    (0, "Toyota Land Cruiser FJ40"),
    (10, "Spare wheel, bonnet and doors"),
    (43, "Roof, hardtop and windscreen"),
    (75, "Seats, dashboard and fuel tank"),
    (131, "Everything under the bonnet"),
    (142, "Front wings, bib and headlamps"),
    (177, "Body tub"),
    (194, "Exhaust and the 2F engine"),
    (233, "H42 gearbox and transfer case"),
    (261, "Wheels, steering and leaf springs"),
    (293, "Front and rear axles"),
    (330, "Chassis frame and every part on the floor"),
    (350, "Back together"),
]
HASHTAGS = "#Toyota #LandCruiser #FJ40"
UI = {
    "ui.teardown": ("Complete tear-down",
                    "subtitle under the title 'Toyota Land Cruiser FJ40', after '2F · 1977 ·'"),
    "ui.count_title": ("2,091 parts", "big title: in the first seconds, when the car bursts apart, and at "
                                      "the end, when every part lies on the floor"),
    "ui.hook_sub": ("One Toyota Land Cruiser FJ40", "line under '2,091 parts' in the first seconds"),
    "ui.count_sub": ("437 assemblies · modelled one by one", "line under '2,091 parts' at the end"),
}
KEEP = ("Toyota", "Land Cruiser", "FJ40", "2F", "H42", "PCD", "Birfield")

# --- thumbnails: the exploded view, hand-placed for a raised camera on the left-front quarter.
# (dx, dy, dz[, rx, ry, rz degrees about the assembly centre]) in metres; "int_*" is a pattern, an
# exact key wins over it; assemblies not listed stay put (frame, axles, springs, gearbox, exhaust).
# The FJ40's tub is one welded shell from the firewall to the tail: it lifts off the frame with the
# whole cab in it, and what bolts to it (doors, windscreen, hardtop, roof) moves away from it.
_TUB = (0.45, 0, 0.68)      # at --spread 0.85 the floor still clears the gear lever
OFFSETS = {
    # the nose stays close to where it belongs: the white bib with its round lamps is what makes
    # the heap of panels an FJ40 at thumbnail size
    "body_bib": (-0.55, 0, 0),
    "anc_radiator": (-0.3, 0, 0.08),
    "bumper_front": (-0.25, 0, 0),
    "body_bonnet": (-0.45, 0, 0.85, 8, -10, 0),
    "body_wing_L": (-0.15, -0.5, 0.12, -5, 0, 0), "body_wing_R": (-0.15, 0.5, 0.12, 5, 0, 0),
    "body_tub": _TUB, "int_*": _TUB, "fuel_tank": _TUB,
    "anc_brake_servo": _TUB, "anc_clutch_master": _TUB, "anc_heater_blower": _TUB,
    "body_windscreen": (-0.05, 0, 1.3, 0, -12, 0),
    "body_door_L": (0.45, -1.2, 0.72, 0, 0, 18), "body_door_R": (0.45, 1.2, 0.72, 0, 0, -18),
    "body_hardtop_L": (0.65, -0.7, 1.15, -10, 0, 0), "body_hardtop_R": (0.65, 0.7, 1.15, 10, 0, 0),
    "body_roof": (0.5, 0, 1.72, 5, 6, 0),
    "body_rear_door_L": (0.95, -0.3, 0.68, 0, 0, -25), "body_rear_door_R": (0.95, 0.3, 0.68, 0, 0, 25),
    "body_spare_carrier": (1.55, -0.35, 0.6, 0, 0, -30),
    "wheel_spare": (2.1, -0.1, 0.6, 0, 0, -40),
    "bumper_rear": (0.35, 0, 0),
    "wheel_FL": (0, -1.0, 0), "wheel_RL": (0, -1.0, 0),
    "wheel_FR": (0, 1.0, 0), "wheel_RR": (0, 1.0, 0),
}
# the engine bay lifts out together so no lead or hose is left hanging
BAY = ["eng_engine", "anc_emission", "anc_air_cleaner", "anc_battery", "anc_coil", "anc_voltage_regulator", "anc_horn",
       "anc_washer_bottle"]
BAY_LIFT = (-0.1, 0, 0.38)
BARE_HIDE_GROUPS = {"body"}
# the radiator would hide the engine; the mirror and sun visors hang from the windscreen frame
BARE_HIDE_KEYS = {"wheel_spare", "anc_radiator", "anc_cooling_hoses", "int_mirror", "int_sun_visor_L",
                  "int_sun_visor_R", "int_belt_FL", "int_belt_FR"}
# the x-ray thumbnail keeps the face of the car solid: glass all over, an FJ40 is a box
BARE_KEEP_KEYS = {"body_bib"}
# lines that join assemblies which move apart: pulled apart they would hang open in the air
EXPLODED_HIDE = {"anc_cooling_hoses", "anc_heater_hoses", "anc_brake_pipes", "anc_fuel_lines",
                 "anc_throttle_rod", "ax_steering_shaft", "anc_choke_cable", "trn_speedo_cable",
                 "trn_vacuum_pipes", "anc_wiper_motor", "int_mirror", "int_sun_visor_L", "int_sun_visor_R",
                 "int_belt_FL", "int_belt_FR"}

# --- thumbnails: where the renders are and how they are cropped and graded (thumb_compose.py)
THUMB = dict(
    src="renders/thumbs/fj40_v2/fj40", knoll="renders/thumbs/fj40_v2/fj40_knoll.png", out="renders/thumbs/fj40_v2",
    count="2,091", duration="6:11",
    words={"A": ("NOW", "REBUILD IT", 810), "B": ("WHAT'S", "INSIDE?", 690), "C": ("1 CAR", "2,091 PARTS", 975)},
    A_BOX=(185, 205, 1830),         # crop of the exploded render: x, y, width (16:9)
    B_BOX=(150, 142, 1980),         # crop of the x-ray renders
    C_BOX=(234, 0, 2275),           # crop of the whole car for the split thumbnail
    knoll_gain=1.45, knoll_sat=1.35,  # top light greys glossy paint out: bring the car's colour back
    car_sat=1.15,                   # the film's own hall light keeps the blue rich
    bg_dark=0.70,                   # the new hall is dark already
    # x-ray: the tall hardtop has little behind its glass, so a ghost of the paint is left in it
    xray=dict(hall=0.42, ghost_in=0.16, ghost_out=0.30, cast=(1.0, 1.0, 1.0), sat=1.25),
)
