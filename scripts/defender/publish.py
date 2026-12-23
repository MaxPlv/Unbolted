"""What the published Land Rover Defender 90 video says and shows outside the film itself:
the YouTube text (scripts/subtitles.py) and the thumbnails (scripts/thumbs.py, thumb_compose.py).
Plain data, no bpy: it is read by Blender and by the system Python alike."""

# --- titles of the film, as the subtitles give them -------------------------------------------
NAME = "Land Rover Defender 90"
SPEC = "300Tdi · 1994–1998"

# --- the YouTube text, English. Chapters: start times in seconds (the first must be 0, each at least 10 s)
META = {
    "meta.title": ("Land Rover Defender 90 (300Tdi): Every Part, Taken Apart",
                   "video title, at most 100 characters; keep 'Land Rover Defender 90 (300Tdi)' as is"),
    "meta.p1": ("A Land Rover Defender 90 300Tdi (1994–1998), taken apart down to the last bolt and put back "
                "together. 1,524 parts in 408 assemblies, each one modelled in 3D and labelled as it comes off.",
                "description, first paragraph"),
    "meta.p2": ("No talking, just the car. Turn on subtitles (CC) to read the part names in your language.",
                "description: the video has no voice; subtitles carry the on-screen labels"),
    "meta.chapters": ("Chapters", "description: heading above the list of chapters"),
    "meta.p3": ("A new car every week. Subscribe to see which one comes apart next.",
                "description: call to subscribe"),
    "meta.disclaimer": ("Independent 3D animation. Not affiliated with or endorsed by Jaguar Land Rover.",
                        "description: legal line; keep 'Jaguar Land Rover' as is"),
}
CHAPTERS = [
    (0, "Land Rover Defender 90 300Tdi"),
    (10, "Body: bonnet, doors, roof and windscreen"),
    (51, "Interior and dashboard"),
    (87, "Rear body tub, front wings and grille"),
    (114, "Radiator, ancillaries and bulkhead"),
    (144, "Exhaust and the 300Tdi engine"),
    (183, "R380 gearbox and LT230 transfer box"),
    (214, "Fuel tank, wheels, steering and axles"),
    (262, "Chassis frame and every part on the floor"),
    (277, "Back together"),
]
HASHTAGS = "#LandRover #Defender #Teardown"
UI = {
    "ui.teardown": ("Complete tear-down", "subtitle under the title 'Land Rover Defender 90', after '300Tdi · 1994–1998 ·'"),
    "ui.count_title": ("1,524 parts", "big title when every part lies on the floor"),
    "ui.count_sub": ("408 assemblies · modelled one by one", "line under '1,524 parts'"),
}
KEEP = ("Land Rover", "Defender", "300Tdi", "R380", "LT230", "Garrett T25", "Bosch VE", "OHV", "PCD", "CV")

# --- thumbnails: the exploded view, hand-placed for a raised camera on the left-front quarter.
# Front parts move forward, rear parts back, side panels and wheels sideways across the floor,
# roof and glass rise. (dx, dy, dz[, rx, ry, rz degrees about the assembly centre]) in metres;
# assemblies not listed stay put.
OFFSETS = {
    "body_grille_panel": (-1.0, 0, 0.05, 0, 0, 30),
    "anc_cooling_pack": (-0.65, 0, 0.12),
    "bumper_front": (-0.45, 0, 0),
    "body_bonnet": (-1.05, 0, 1.15, 10, -14, 0),
    "body_wing_L": (-0.4, -0.75, 0.25, -8, 0, 0), "body_wing_R": (-0.4, 0.75, 0.25, 8, 0, 0),
    "body_windscreen": (-0.15, 0, 1.1, 0, -12, 0),
    "body_bulkhead": (0, 0, 0.6),
    "anc_brake_servo": (0, 0, 0.6), "anc_clutch_master": (0, 0, 0.6), "anc_heater": (0, 0, 0.6),
    "anc_fuel_filter": (0, 0, 0.6), "anc_washer_bottle": (0, 0, 0.6),
    "int_facia": (0, 0, 0.6), "int_instrument_panel": (0, 0, 0.6),
    "int_steering_column": (0, 0, 0.6), "int_steering_wheel": (0, 0, 0.6),
    "body_door_L": (0, -1.25, 0.1, 0, 0, 18), "body_door_R": (0, 1.25, 0.1, 0, 0, -18),
    "body_sill_L": (0, -0.55, 0), "body_sill_R": (0, 0.55, 0),
    "int_seat_FL": (0.25, 0, 0.3), "int_seat_FR": (0.25, 0, 0.3),
    "int_belt_FL": (0.25, 0, 0.3), "int_belt_FR": (0.25, 0, 0.3),
    "body_tub": (0.65, 0, 0.42),
    "int_bench_L": (0.65, 0, 0.42), "int_bench_R": (0.65, 0, 0.42), "int_mat_load": (0.65, 0, 0.42),
    "int_belt_RL1": (0.65, 0, 0.42), "int_belt_RL2": (0.65, 0, 0.42),
    "int_belt_RR1": (0.65, 0, 0.42), "int_belt_RR2": (0.65, 0, 0.42),
    "body_side_L": (0.65, -0.5, 0.8, -10, 0, 0), "body_side_R": (0.65, 0.5, 0.8, 10, 0, 0),
    "body_roof": (0.35, 0, 1.2, 5, 6, 0),
    "body_rear_door": (1.4, 0, 0.35, 0, 0, -15),
    "wheel_spare": (2.05, 0, 0.35, 0, 0, -40),
    "wheel_FL": (0, -1.25, 0), "wheel_RL": (0, -1.25, 0),
    "wheel_FR": (0, 1.25, 0), "wheel_RR": (0, 1.25, 0),
}
# the engine bay lifts out together so no hose or pipe is left hanging
BAY = ["eng_engine", "anc_cooling_hoses", "anc_expansion_tank", "anc_air_cleaner", "anc_pas_reservoir",
       "anc_horn"]
BAY_LIFT = (-0.15, 0, 0.42)
BARE_HIDE_GROUPS = {"body"}
BARE_HIDE_KEYS = {"wheel_spare", "anc_cooling_pack", "anc_cooling_hoses"}   # the radiator would hide the engine
EXPLODED_HIDE = {"anc_cooling_hoses", "anc_brake_pipes", "anc_fuel_lines"}

# --- thumbnails: how the renders are cropped and graded (thumb_compose.py)
THUMB = dict(
    src="renders/thumbs/defender", knoll="renders/thumbs/defender_knoll.png", out="renders/thumbs",
    count="1,524", duration="5:02",
    # the questions since 15 December 2026 (--words); the widest line, px
    words={"A": ("CAN YOU", "REBUILD IT?", 720), "B": ("WHAT'S UNDER", "THE SKIN?", 730), "C": ("HOW MANY", "PARTS?", 600)},
    A_BOX=(95, 200, 1838),          # crop of the exploded render: x, y, width (16:9)
    B_BOX=(150, 142, 1980),         # crop of the x-ray renders
    C_BOX=(0, 30, 2490),            # crop of the whole car for the split thumbnail
    knoll_gain=1.25, knoll_sat=2.6,  # top light greys glossy paint out: bring the car's colour back
)
