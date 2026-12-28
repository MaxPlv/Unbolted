"""Porsche 911 SC Coupe, 1983 model year, USA (left-hand drive), Guards Red: reference dimensions and the
contract between the modules, metres.

Coordinate system used by every module:
    origin : on the ground, under the centre of the front axle
    +X     : toward the REAR of the car
    -Y     : the car's LEFT side (driver)
    +Y     : the car's RIGHT side
    +Z     : up, ground is Z = 0.  NOTHING may reach below Z = 0.

Where a number comes from:
    [P] published (Porsche data, FIA forms, workshop manual, retailer)
    [F] read off the factory drawing of the 1979 SC or off photos of the 1983 car BaT-162, +-5..9 mm
    [K] printed in the parts catalogue
    [S] measured on a catalogue diagram, +-20..25 % (weak scale +-35 %)
    [E] estimate
A size that comes out of the mating part beats an [S] one. List of parts: research/porsche911_parts.csv,
sources: research/porsche911_audit.md, decisions per catalogue row: research/porsche911_model.csv.
"""
import math


COLLECTION = "Porsche911"
MODULES = ["body", "trim", "tub", "hardware", "front_axle", "steering", "rear_axle", "brakes", "hydraulics", "wheels",
           "engine_case", "engine_head", "engine_fan", "engine_ignition", "engine_intake", "engine_exhaust", "engine_oil", "engine_oil_lines", "ac_compressor",
           "gearbox_case", "gearbox_gears", "clutch", "gearbox_mount", "engine_place",
           "gauges", "dash", "dash_fit", "controls", "levers", "pedals", "cables", "seats", "rear_seats", "belts",
           "carpets", "trims", "headliner", "console", "door_trims", "door_mech", "sunroof_mech",
           "fuel_tank", "fuel_lines", "fuel_vent", "heating", "ac_air", "ac_unit", "ac_condensers", "ac_lines", "battery", "fuse_box", "elec_rear", "wipers", "horns", "washers", "cruise", "senders", "lamps", "harness", "ac_wiring", "heater_cables", "tools", "body_bits", "boot_trim", "ends", "drill"]

# Guards Red, colour code 027 [K]. No separate roof colour on this car.
PALETTE = {
    "paint_body":  dict(color=(0.42, 0.012, 0.010), roughness=0.33, spec=0.0, coat=1.0, coat_rough=0.03,
                        wave=0.0005, edge=0.0010),
    # the same paint where nobody polishes it: tub, luggage compartment, inner sides of the panels
    "paint_inner": dict(color=(0.36, 0.014, 0.012), roughness=0.45, spec=0.0, coat=0.5, coat_rough=0.15),
    # black anodised aluminium: window frames, drip rail, glass trims (1983: black, not bright) [F]
    "trim_black":  dict(color=(0.012, 0.012, 0.013), roughness=0.42, spec=0.12, coat=0.10, coat_rough=0.25),
    # PU bumper guards and moulding pads: dark grey, slightly glossy [F]
    "rubber_trim": dict(color=(0.022, 0.022, 0.024), roughness=0.52, bump=(0.05, 260)),
    "film_black":  dict(color=(0.020, 0.020, 0.022), roughness=0.42, bump=(0.06, 700)),
    # stone guard under the car and in the wheel housings, sprayed over in the body colour (photos 235, 237, 249) [F]
    "underseal":   dict(color=(0.33, 0.014, 0.012), roughness=0.42, spec=0.0, coat=0.45, coat_rough=0.22, bump=(0.55, 110)),
    "tank_coat":   dict(color=(0.215, 0.160, 0.106), roughness=0.46, coat=0.35, coat_rough=0.30, bump=(1.0, 115)),                  # stone-guard coating of the fuel tank [F 220..229, 249]
    "foil_gold":   dict(color=(0.62, 0.36, 0.08), metallic=0.8, roughness=0.34, bump=(0.10, 60)),                                      # label on the tank [F 225]
    "gauze":       dict(color=(0.34, 0.33, 0.30), metallic=0.8, roughness=0.60, bump=(0.8, 1400)),
    "mastic":      dict(color=(0.013, 0.013, 0.014), roughness=0.55, coat=0.25, coat_rough=0.35, bump=(0.45, 130)),   # over the strut mounts [F]
    "gasket":      dict(color=(0.115, 0.095, 0.070), roughness=0.88, bump=(0.10, 500)),
    "deflector_grey": dict(color=(0.050, 0.054, 0.060), metallic=0.6, roughness=0.42),
    "felt_black":  dict(color=(0.022, 0.022, 0.023), roughness=1.0, bump=(0.5, 420)),
    "foam":        dict(color=(0.030, 0.030, 0.030), roughness=1.0, bump=(0.4, 700)),
    "gold":        dict(color=(0.80, 0.56, 0.20), metallic=1.0, roughness=0.22),
    "enamel_red":  dict(color=(0.50, 0.010, 0.012), roughness=0.15, coat=1.0),
    "enamel_black": dict(color=(0.010, 0.010, 0.010), roughness=0.15, coat=1.0),
    # chassis [F]: photos 234..249 of BaT-162
    "bilstein":    dict(color=(0.006, 0.150, 0.052), roughness=0.36, coat=0.6, coat_rough=0.12),
    "black_paint": dict(color=(0.013, 0.013, 0.014), roughness=0.40, coat=0.35, coat_rough=0.25, bump=(0.05, 160)),
    "calliper":    dict(color=(0.018, 0.018, 0.019), roughness=0.52, metallic=0.25, bump=(0.22, 240)),
    "arm_cast":    dict(color=(0.25, 0.255, 0.255), metallic=1.0, roughness=0.50, bump=(0.16, 260)),
    "zinc_yellow": dict(color=(0.72, 0.58, 0.30), metallic=1.0, roughness=0.36, bump=(0.06, 90)),
    "lock_brass":  dict(color=(0.50, 0.35, 0.13), metallic=1.0, roughness=0.42, bump=(0.08, 90)),          # latch of the door lock [F BaT-165 no. 219]
    "disc_face":   dict(color=(0.38, 0.38, 0.38), metallic=1.0, roughness=0.24, bump=(0.05, 40)),
    "disc_raw":    dict(color=(0.20, 0.185, 0.17), metallic=0.8, roughness=0.60, bump=(0.25, 220)),
    "friction":    dict(color=(0.095, 0.085, 0.075), roughness=0.92, bump=(0.35, 500)),
    "tyre":        dict(color=(0.0165, 0.0165, 0.0175), roughness=0.74, bump=(0.10, 700)),
    "tape_white":  dict(color=(0.80, 0.77, 0.66), roughness=0.38, transmission=0.30),
    "fuchs_black": dict(color=(0.013, 0.013, 0.014), roughness=0.40, coat=0.45, coat_rough=0.18),
    "fuchs_lip":   dict(color=(0.78, 0.79, 0.80), metallic=1.0, roughness=0.16),
    "label_silver": dict(color=(0.36, 0.37, 0.38), metallic=0.6, roughness=0.45),              # foil label in the lock pillar [F BaT-165 no. 165]
    "wheel_silver": dict(color=(0.50, 0.51, 0.52), metallic=0.75, roughness=0.36, coat=0.3),
    "guide_grey": dict(color=(0.30, 0.30, 0.29), roughness=0.42, bump=(0.05, 300)),      # air guide over the oil cooler, light GRP [F: engine from the flywheel side]
    "door_foil":   dict(color=(0.74, 0.75, 0.72), roughness=0.30, transmission=0.55),                                # milky plastic sheet behind the door trims
    "tank_plastic": dict(color=(0.80, 0.80, 0.74), roughness=0.40, transmission=0.35),
    "mark_yellow": dict(color=(0.80, 0.56, 0.02), roughness=0.55),
    # engine and gearbox [F]: photos 198..208, 239..246 of BaT-162, FIA B-207
    "clutch_grey": dict(color=(0.43, 0.415, 0.39), metallic=1.0, roughness=0.48, bump=(0.06, 90)),      # weathered steel of the compressor clutch [F]
    # bare metal is kept well under its real reflectance: the hall lamps are strong, castings burned out to white in the film
    "steel":         dict(color=(0.36, 0.365, 0.375), metallic=1.0, roughness=0.32),
    "steel_brushed": dict(color=(0.36, 0.365, 0.37), metallic=1.0, roughness=0.26),
    "zinc":          dict(color=(0.42, 0.43, 0.44), metallic=1.0, roughness=0.42, bump=(0.08, 60)),
    "alu_cast":      dict(color=(0.215, 0.22, 0.22), metallic=1.0, roughness=0.60, bump=(0.30, 200)),
    "alu":           dict(color=(0.46, 0.465, 0.47), metallic=1.0, roughness=0.28),
    "zinc_dull":     dict(color=(0.15, 0.152, 0.155), metallic=1.0, roughness=0.55, bump=(0.08, 60)),    # big plain sheets: burn out in the hall's light otherwise
    "alu_dull":      dict(color=(0.17, 0.172, 0.175), metallic=1.0, roughness=0.42),
    "case_alu":    dict(color=(0.215, 0.22, 0.22), metallic=1.0, roughness=0.55, bump=(0.24, 220)),
    "cyl_alu":     dict(color=(0.28, 0.285, 0.285), metallic=1.0, roughness=0.45, bump=(0.10, 260)),
    "nikasil":     dict(color=(0.46, 0.45, 0.42), metallic=1.0, roughness=0.26, bump=(0.05, 300)),
    "steel_forged": dict(color=(0.27, 0.27, 0.28), metallic=1.0, roughness=0.50, bump=(0.14, 200)),
    "steel_gear":  dict(color=(0.20, 0.20, 0.21), metallic=1.0, roughness=0.34),
    "stud_dilavar": dict(color=(0.42, 0.36, 0.22), metallic=1.0, roughness=0.42),
    "bronze":      dict(color=(0.62, 0.42, 0.20), metallic=1.0, roughness=0.32),
    "bearing_shell": dict(color=(0.55, 0.54, 0.53), metallic=1.0, roughness=0.36),
    "mesh_steel":  dict(color=(0.34, 0.34, 0.34), metallic=1.0, roughness=0.55, bump=(0.60, 900)),
    "guide_black": dict(color=(0.030, 0.026, 0.022), roughness=0.45),
    "seal_red":    dict(color=(0.30, 0.045, 0.020), roughness=0.55),
    # exhaust and oil system [F]: photos 287..303 of BaT-165 (heat-stained aluminised steel; here a cleaner state of the same metal)
    "exh_steel":   dict(color=(0.20, 0.165, 0.140), metallic=1.0, roughness=0.56, bump=(0.20, 150)),
    "exh_shell":   dict(color=(0.27, 0.225, 0.180), metallic=1.0, roughness=0.55, bump=(0.22, 120)),
    "exh_dark":    dict(color=(0.115, 0.092, 0.078), metallic=1.0, roughness=0.58, bump=(0.22, 180)),
    "exh_shield":  dict(color=(0.35, 0.33, 0.295), metallic=1.0, roughness=0.48, bump=(0.16, 140)),
    "exh_strap":   dict(color=(0.56, 0.33, 0.16), metallic=1.0, roughness=0.40, bump=(0.08, 120)),
    "alu_flex":    dict(color=(0.34, 0.34, 0.335), metallic=1.0, roughness=0.38),
    "bakelite":    dict(color=(0.55, 0.075, 0.022), roughness=0.34, coat=0.3, coat_rough=0.2),          # distributor cap and rotor: orange brown [F 200]
    "braid":       dict(color=(0.24, 0.24, 0.235), metallic=0.85, roughness=0.50, bump=(0.65, 1100)),   # screening of the ignition leads ("geschirmt" in the catalogue)
    "lead":        dict(color=(0.30, 0.30, 0.31), metallic=0.9, roughness=0.55, bump=(0.10, 300)),                                       # battery posts
    "strap_black": dict(color=(0.020, 0.020, 0.021), roughness=0.75, bump=(0.4, 900)),
    "lead_dark":   dict(color=(0.032, 0.032, 0.034), roughness=0.50, bump=(0.25, 1100)),                # screened lead under its dark cover [F 200]
    "shroud_red":  dict(color=(0.62, 0.040, 0.012), roughness=0.34, coat=0.5, coat_rough=0.15, bump=(0.06, 60)),
    "label_yellow": dict(color=(0.74, 0.46, 0.0), roughness=0.55, coat=0.1),
    "label_cream": dict(color=(0.72, 0.66, 0.50), roughness=0.55, coat=0.1),                # tyre label on the lock panel [F BaT-162 no. 213]
    "label_gold":  dict(color=(0.58, 0.37, 0.09), metallic=0.5, roughness=0.42, coat=0.1),  # oil level [F BaT-162 no. 214]
    "label_pale":  dict(color=(0.66, 0.52, 0.24), metallic=0.4, roughness=0.42, coat=0.1),  # valve clearance [F no. 214]
    "cloth_teal":  dict(color=(0.010, 0.050, 0.055), roughness=0.95, bump=(0.4, 900)),      # inside of the tool bag [F BaT-165 no. 405]
    "cap_green":   dict(color=(0.030, 0.420, 0.080), roughness=0.45),                       # cap on the joint of the jack crank [F Pelican]
    "felt_grey":   dict(color=(0.110, 0.108, 0.100), roughness=1.0, bump=(0.6, 800)),
    "label_ink":   dict(color=(0.03, 0.025, 0.02), roughness=0.60),
    "hose_weave":  dict(color=(0.050, 0.047, 0.043), roughness=0.85, bump=(0.55, 1300)),                 # fuel vapour hoses with a woven cover [F BaT-162 no. 226]
    "hose_tan":    dict(color=(0.235, 0.118, 0.055), roughness=0.9, bump=(0.45, 900)),                  # fabric heater hose of the original car [F BaT-165 no. 250, 257]
    "strap_zinc":  dict(color=(0.56, 0.51, 0.38), metallic=1.0, roughness=0.42, bump=(0.10, 140)),      # yellow passivation, faded [F BaT-165 no. 260, 261]
    "magnesium":   dict(color=(0.52, 0.49, 0.41), metallic=1.0, roughness=0.50, bump=(0.20, 200)),      # bare impeller [F BaT-162 no. 198, BaT-165 no. 260]
    "label_red":   dict(color=(0.50, 0.012, 0.015), roughness=0.55),
    "hose_red":    dict(color=(0.42, 0.030, 0.022), roughness=0.60, bump=(0.35, 1200)),                 # braided vacuum hose [K 107-10: Red]
    "line_steel":  dict(color=(0.62, 0.60, 0.52), metallic=1.0, roughness=0.34),                       # injection lines, pale zinc [F 198]
    "clip_yellow": dict(color=(0.62, 0.42, 0.16), roughness=0.50),                                      # clips of the lines [F 198]
    "loom":        dict(color=(0.014, 0.014, 0.015), roughness=0.50, coat=0.15, coat_rough=0.35, bump=(0.15, 220)),   # harness wound with black tape [F]
    "wire_red":    dict(color=(0.42, 0.020, 0.016), roughness=0.42),
    "wire_yellow": dict(color=(0.60, 0.42, 0.030), roughness=0.42),
    "wire_green":  dict(color=(0.025, 0.20, 0.050), roughness=0.42),
    "wire_blue":   dict(color=(0.020, 0.075, 0.33), roughness=0.42),
    "wire_white":  dict(color=(0.62, 0.61, 0.57), roughness=0.42),
    "wire_brown":  dict(color=(0.115, 0.045, 0.018), roughness=0.42),
    "wire_grey":   dict(color=(0.20, 0.20, 0.20), roughness=0.42),
    "wire_black":  dict(color=(0.012, 0.012, 0.013), roughness=0.42),
    "sleeve_grey": dict(color=(0.45, 0.45, 0.42), roughness=0.45, transmission=0.15),                     # insulating sleeves of the receptacles [F]
    "plug_blue":   dict(color=(0.020, 0.170, 0.250), roughness=0.45),                                   # Bosch plugs [F]
    "gold_zinc":   dict(color=(0.60, 0.44, 0.17), metallic=1.0, roughness=0.32, bump=(0.05, 90)),
    "filter_paper": dict(color=(0.74, 0.66, 0.46), roughness=0.90),
    "filter_rim":  dict(color=(0.42, 0.105, 0.020), roughness=0.60),
    # interior [F]: BaT-165, black
    "switch_smoke": dict(color=(0.075, 0.060, 0.048), metallic=0.7, roughness=0.30, coat=0.4, coat_rough=0.1),        # rocker of the sunroof switch [F BaT-162 no. 125]
    "gauge_face":  dict(color=(0.012, 0.012, 0.013), roughness=0.62),
    "gauge_white": dict(color=(0.82, 0.82, 0.78), roughness=0.55),
    "gauge_red":   dict(color=(0.62, 0.030, 0.012), roughness=0.50),
    "gauge_needle": dict(color=(0.86, 0.115, 0.012), roughness=0.42),
    # printing on the controls [F BaT-165 nos 193-196]
    "print_green": dict(color=(0.190, 0.460, 0.040), roughness=0.55),
    "print_blue":  dict(color=(0.030, 0.230, 0.400), roughness=0.55),
    "print_cream": dict(color=(0.58, 0.61, 0.38), roughness=0.60),
    "print_gold":  dict(color=(0.62, 0.49, 0.26), roughness=0.50),
    "print_grey":  dict(color=(0.36, 0.36, 0.36), roughness=0.50),
    "tile_grey":   dict(color=(0.045, 0.047, 0.055), roughness=0.55),
    "gauge_green": dict(color=(0.020, 0.300, 0.075), roughness=0.35),
    "gauge_arrow": dict(color=(0.010, 0.026, 0.016), roughness=0.40),                                        # tell-tales that are not lit [F BaT-165 no. 183]
    "gauge_lamp":  dict(color=(0.150, 0.007, 0.011), roughness=0.40),
    "gauge_hub":   dict(color=(0.026, 0.026, 0.028), roughness=0.55),
    "gauge_blue":  dict(color=(0.020, 0.090, 0.420), roughness=0.35),
    # upholstery [F BaT-165]: black leather, black vinyl on the doors and rear trims, black carpet, light headlining
    "leather":     dict(color=(0.0190, 0.0185, 0.0180), roughness=0.44, coat=0.12, coat_rough=0.35, bump=(0.20, 520)),
    "leather_rim": dict(color=(0.0165, 0.0160, 0.0155), roughness=0.38, coat=0.18, coat_rough=0.30, bump=(0.12, 620)),
    "vinyl_black": dict(color=(0.0175, 0.0175, 0.0175), roughness=0.50, coat=0.08, coat_rough=0.4, bump=(0.26, 380)),
    "carpet_edge": dict(color=(0.060, 0.060, 0.062), roughness=0.80, bump=(0.35, 1100)),                       # bound edges, grey against the pile [F nos 166, 232]
    "felt":        dict(color=(0.050, 0.047, 0.044), roughness=1.0, bump=(0.8, 700)),
    "hole_black":  dict(color=(0.002, 0.002, 0.002), roughness=1.0),                                                 # depth of small perforations
    "strap_tan":   dict(color=(0.330, 0.150, 0.048), roughness=0.55, bump=(0.15, 520)),                          # brown leather of the backrest straps [F]
    "stitch":      dict(color=(0.0300, 0.0300, 0.0300), roughness=0.80),
    "carpet":      dict(color=(0.0170, 0.0170, 0.0175), roughness=1.0, bump=(1.0, 950)),
    "headliner":   dict(color=(0.60, 0.56, 0.47), roughness=0.78, bump=(0.10, 900)),
    "boot_felt":   dict(color=(0.0400, 0.0400, 0.0420), roughness=1.0, bump=(0.45, 780)),                        # charcoal needle felt of the luggage compartment [F BaT-165 nos 235-242]
    "board_black": dict(color=(0.022, 0.021, 0.020), roughness=0.85, bump=(0.35, 420)),                     # pressed board of the glove box, seat backs
    "webbing":     dict(color=(0.0160, 0.0160, 0.0165), roughness=0.72, bump=(0.45, 1500)),
    "buckle_red":  dict(color=(0.55, 0.018, 0.014), roughness=0.36, coat=0.3),
    "dash_vinyl":  dict(color=(0.0125, 0.0125, 0.0130), roughness=0.50, bump=(0.28, 620)),                 # grained black vinyl of the dashboard
    "dash_plastic": dict(color=(0.0145, 0.0145, 0.0150), roughness=0.46, bump=(0.10, 900)),
    "warn_dark":   dict(color=(0.080, 0.0230, 0.0360), roughness=0.25, coat=0.4),                           # warning lamps that are not lit
    "rosette_red": dict(color=(0.46, 0.018, 0.012), roughness=0.30, coat=0.4),
    "bezel_matt":  dict(color=(0.010, 0.010, 0.011), roughness=0.85),
    "bezel_black": dict(color=(0.014, 0.014, 0.015), roughness=0.34, coat=0.3, coat_rough=0.2),
    "ceramic":     dict(color=(0.80, 0.79, 0.76), roughness=0.22, coat=0.5),
}

# overall ------------------------------------------------------------------------------------------------
WHEELBASE = 2.272              # [P]
LENGTH, WIDTH, HEIGHT = 4.291, 1.652, 1.320          # [P] US car with the impact bumpers
X_FRONT_AXLE, X_REAR_AXLE = 0.0, WHEELBASE
X_NOSE = -0.932                # [P] front overhang
X_TAIL = 3.323                 # [F] face of the rear bumper; US guards stand 85 further back, 3.408 (photo 16).
#                                [P] gives 1087 = 3.359 behind the front axle: neither of the two, see the audit
TRACK_F, TRACK_R = 1.369, 1.379                      # [P] with the 6J and 7J x 16 wheels
WIDTH_F, WIDTH_R = 1.610, 1.652                      # [P] over the wheel arches (surface.FLARE_F, FLARE_R)
CLEARANCE = 0.130                                    # [P]

# wheels -------------------------------------------------------------------------------------------------
TYRE_F = dict(r=0.316, w=0.205)                      # [K] 205/55 VR 16, D632
TYRE_R = dict(r=0.3155, w=0.225)                     # [K] 225/50 VR 16, D631
Z_AXLE = 0.316

# outer skin: scripts/porsche911/surface.py holds the shape; the shut lines are in body.py ------------------
GAP = 0.0040                   # [F] shut line between two panels (photos: 3.5..4.5 mm)
Z_SEAM_F = 0.545               # [F] fender / side piece ahead of the front wheel, level with the bumper's top
Z_SEAM_R = 0.490               # [F] quarter panel / lower part behind the rear wheel
Z_SILL = 0.322                 # [F] doors, fenders and quarters end here, the rubbed strip covers the joint
Z_SILL_LOW = 0.214             # [F] lower edge of the door sill
X_DOOR_F, X_DOOR_R = 0.508, 1.704                    # [F] door at the belt line and its front edge
Z_BELT = 0.880                 # [F]
X_HOOD_R = 0.440               # [F] rear edge of the front lid
X_LID_F = 2.650                # [F] front edge of the engine lid
Z_LAMP_TOP = 0.592             # [F] upper edge of the rear lamps and of the reflector

# interface points for the modules that come later ---------------------------------------------------------
COLUMN_TILT = 21.7                                   # [D] upper steering column against the floor, degrees
BACK = 0.0300                                        # [F] the cabin was measured from photos taken inside; first they were tied to the body by an assumed point of the dashboard. Points of the
#                                                      body itself (lock button, vent post, corner of the vent window in side photo no. 9) and the rim's Ø380 put everything 26-34 mm further back, height within +-12
P_STEERING_WHEEL = (0.8800, -0.2710, 0.8114)         # [F] middle of the rim's plane, on the column's axis. Rim and pad fitted in two photos of BaT-165 (nos 187, 203): moved by BACK: x .882-.885 [D side view: .880; .829].
                                                     # Read off the drawings: x .88-.91. Lower edge of the rim .635: published 270 (cushion) + 165 (cushion to rim) gives .630-.635
# dashboard, section on the factory's dimension sheet floor_plan0_large.jpg: top .930 at x .52, hood of the gauges .970 at x .70, lower edge (.69, .685) [D, +-10 mm]
P_GAUGES = (0.716, -0.274, 0.866)                    # centre of the rev counter's face; the row of five stands round it [D height and depth, F place: the same adjustment]
GAUGE_TILT = 13.0                                    # [F] faces look up by this many degrees
P_H_POINT = (1.340, -0.310, 0.420)                   # [E] seat reference
X_FIREWALL_F = 0.612           # [F] front bulkhead between luggage compartment and cabin: the wiper shafts and the steering joint stand ahead of it
X_BULKHEAD_R = 2.240           # [E] rear seats' back wall / engine compartment
Z_FLOOR = 0.200                # [F] cabin floor (underside of the car 130 clear, sill edge 214)
P_FUEL_FILLER = (0.280, -0.640, 0.850)               # [F] under the flap in the left fender
FILLER_HOLE, FILLER_HOLE_N = (.3104, -.5489, .6808), (.1421, -.9174, .3717)        # the filler neck passes the wall of the luggage compartment behind the strut [F 226, place E]
FUEL_FLOOR = ((.2800, .0220), (.2800, .0560))                # fuel lines 201-00/33 and 38 through the floor of the luggage compartment [E]
FUEL_PASS = ((2.2850, -.2480), (2.2850, -.1990))             # fuel lines 201-05/1 and 3 through the cross member of the shock absorbers [E]
FUEL_STUDS = ((2.3740, .6640), (2.4690, .6640), (2.5640, .6640))      # rubber pieces of the filter bracket in the wall of the left wheel housing (x, z) [E]
FILTER_TOP = (2.5200, -.4930, .8480)                         # open face of the supply line's nut on the filter, 107-10/63 to 201-05/8 [E]
FUEL_RETURN = (2.4155, -.2220, .6120)                        # open face of the return pipe's nut on the engine, 107-10/62 to 201-05/4 [E]
# evaporative control 201-15: where its hoses pass the sheets; the sources do not show it, laid by the room [E]
VENT_WALL = (.3090, -.5455, .7470)                           # hose 9 with grommet 14 through the side wall of the luggage compartment
VENT_PIPE, VENT_PIPE_N = (.3450, -.4750, .5537), (.1000, .3500, .9310)      # pipe piece between the hoses 6 and 7 in the floor beside the footwell
VENT_FLOOR = (.2500, -.3550)                                 # drip hose 17 with grommet 18 through the floor of the steering housing
VENT_PASS = (2.2850, -.1500)                                 # hose 21 with grommet 23 through the cross member of the shock absorbers
VENT_AIR = (2.6000, -.0680, .7570)                           # nipple for the canister hose 24 on the left end of the air cleaner [F: hose at that end, place E]
WASH_GROMMETS = ((-.4930, .5720), (-.4685, .5720))                    # x and z in the left wall of the luggage compartment [E]
P_WASH_LID = (.2660, -.6700)                                # white filler cap of the washer tank in the well under the fuel flap [F BaT-165 no. 79]
WELL_DRAIN = .0525                                           # overflow socket 201-00/17 behind the filler cap, in the floor of the well

# chassis: mounting points ----------------------------------------------------------------------------------
# [D] = body dimension sheets of the factory manual (refs/porsche911/drawings/floor_*). Their "plane 0" is Z_PLANE0 here
# and their "line 0" stands 9 mm behind the centre of the front wheels. Left side = the same with -Y.
Z_PLANE0 = 0.374               # [D] sill flange is 160 below plane 0, the flange is at .214 here
# oil tank in the right rear arch, car frame: filter and filler cap triangulated from photos 198 and 250, the rest from 104-00 [F/S]
OIL_FILTER = (2.6920, .6520)                            # x, z of the filter's axis; it runs across the car
OIL_CAP = (2.6739, .4600, .7883)
OIL_ROOT = (2.6040, .5660, .6750)                       # filler neck where it leaves the foam gasket
OIL_STUB = (2.5480, .7020)                              # x, z of the stub for the breather hose
OIL_STUDS = ((2.7780, .5880), (2.6060, .5780))          # studs of the tank through the wall
OIL_HOLES = ((2.6920, .6520, .0500), (2.5480, .7020, .0205))
OIL_NECK_HOLE = (2.6174, .6967, .0445, .0290, 1.0160)   # x, z, half axes, tilt
# x, y [D]: spacing 985.6. Height [F] +-25: the sheet's 412 above plane 0 would press the nut into the closed hood; four signs in photos
# (opening in the wheel arch and sleeve in BaT-162 no. 233, box lid and hood seal in BaT-165 no. 405) agree on .71-.74
# cable of the filler lid, 801-30/17: from the knob over the door pillar's lining, through the pillar and the wall of the filler well to the latch [S 801-30; run E]
FUEL_CABLE = [(.6300, -.6060, .7915), (.5700, -.6230, .8050), (.5000, -.6350, .8120), (.4870, -.6390, .8124), (.4350, -.6560, .8139), (.4005, -.6748, .8154), (.3930, -.6761, .8158)]
Y_ABSORBER = .519                                                     # impact absorbers of the front bumper: middle of the front supports on the factory floor plan [F]
# front condenser 813-45 under the floor of the nose, its blower in the luggage compartment [F BaT-162 nos. 223, 224, 249; S: 1.0 mm/px]
NOSE_FLOOR = ([-.692, -.588, -.563, -.045], [.3235, .3215, .2725, .2725])     # floor ahead of the fuel tank, height by x
COND_BLOWER = (-.1700, .4105)                                           # axis of the blower, y and z
COND_MOUTH = (-.1580, .4345)                                            # middle of its mouth at the nose panel, y and z
COND_DUCT = [(-.6700, -.2300), (-.6130, -.2300), (-.6130, .0080), (-.6700, .0080)]             # opening of the floor under the baffle, x and y
COND_BOLTS = ((-.6690, .2450), (-.6300, .2480), (-.6120, -.2105))       # bolts 3, x and y
Z_COND_LUG, Z_COND_STRAP = .2995, .3078
P_BATTERY, BATTERY_TURN = (-.4980, -.3450, .3335), -28.0              # middle of the base, on the carrier plate over the sloping floor [F BaT-162 nos. 223, 228; the last cm by the room]
P_FUSEBOX = (-.3000, -.4142, .5530)                                  # front lower corner of the relay plate [F BaT-162 nos. 223, 228: lid from x -.27 +-.02, between y -.42 and -.50 at its top]
HEAT_EARS = ((.3950, .3895), (.4300, .2805))                       # screws of the control boxes through the toe board, x and |y| [E]
VENT_EARS = ((.4300, .3865), (.4000, .2835))                       # screws of the footwell vents [E]
HEAT_OVAL = (.4130, .3350, .0250, .0380)                      # outlets of the heater control boxes in the toe board: middle x, |y|, half the straight part, radius [D floor plan, sheet 0]
HOT_PORT, HOT_D, HOT_R = (.4250, .5220, .6080), (0, .7071, -.7071), .0325   # hot air into the control boxes: middle of the hole in the corner behind the wheel arch, direction down the duct, radius [F BaT-162 nos. 231, 232, +-20 mm]
# air conditioning 813-05, 813-10: the evaporator stands in the box under the lid, the cold air goes back through the wall and up through the shelf [E, no photo shows it]
AIR_F, AIR_OPEN = (.5050, .1300), (.0235, .0300)                # middle of the opening in the shelf between 813-10/7 and 10; half sizes along the slope and across
AIR_SCREWS = tuple((.0372 * _c, .0400 * _s) for _c, _s in ((-.94, -.34), (.94, -.34), (0, 1.045)))       # its three screws
AIR_STEM = (.5330, .4600, .0235)                                # hose 813-10/38 through the shelf on the right
AIR_LEFT = (-.5375, .7170, .0295, .0250)                         # hose 813-10/41 through the bulkhead on the left (y, z, half sizes)
AC_MOUTH = (.1480, .4235, .0336)                                # mouth of the evaporator housing through the wall behind the box (y, z, r)
AIR_SCOOP = (.3320, .1480, .0210, .0400)                         # hollow in the top edge of the toe board and its carpet for hose 813-10/17 (x, y, half sizes)
AC_INLET = ((.1050, .3340), (.2070, .3340), (.2120, .3000), (.1800, .2360), (.1300, .2360), (.1000, .3000))      # frame of the connection piece 813-05/9 on that wall
DRAIN_SHELF, DRAIN_WALL, DRAIN_FLOOR, DRAIN_R = (.4705, .0600), (.0880, .4090), (.2840, .0960), .0132       # drain hose 813-00/4 [route: Porsche Club GB, 911 SC register]
AC_NIPPLE = (.2750, .2630, .0056)                               # drain nipple of the evaporator through the floor of the box
AC_SUCTION, AC_LIQUID, AC_SLEEVE = (.2500, .3780), (.2450, -.2800), .0182           # the two refrigerant hoses in rubber sleeves 813-10/14


def hot_floor(u, v):
    """Surface of the luggage floor round the port, along HOT_D; u - backwards, v - inboard and down: fitted to the pressing of tub.py, +-2 mm."""
    return .0008 - .6652 * u - .4404 * v + .1917 * u * u - 3.463 * u * v - 6.559 * v * v + 36.5 * u ** 3 + 180.2 * u * u * v + 331.8 * u * v * v + 181.0 * v ** 3


P_WIPER = ((.4780, .1880), (.4780, -.1880))                          # wiper shafts on the cowl, x and y [F BaT-165 no. 68: 188 mm from the middle by the grille and the glass; K 904-00: 388 mm between them]
P_JET = ((.4700, .3000), (.4700, -.3000))                            # washer nozzles [F]
P_RELAY_PLATE = (2.7185, -.5450, .5950)                              # front lower corner of the relay plate's cover on the left wall of the engine compartment [F BaT-165 nos. 256, 266; BaT-162 no. 211]
P_GROUND = (-.6000, -.4843, .4600)                                    # ground stud on the left wall ahead of the battery [E]
PLUS_DIR = (.62, -.78, 0)                                             # the starter cable leaves the plus pole to the rear and outwards [F no. 228]
P_STRUT_TOP = (0.047, 0.4928, 0.735)
P_ARM_MOUNT = (-0.488, 0.28275, 0.264)               # [D] letter A 565.5: front clamp of the control arm, face on the body
ARM_MOUNT_2 = 0.105            # [D] second hole of that clamp, further forward
P_XMEMBER = (0.009, 0.363, 0.251)                    # [D] letter B 726: bolts of the auxiliary support, face on the body
SAI, CASTER = 10.92, 6.07      # [P] degrees, steering axis inclination and caster
Z_TORSION_F = 0.202            # [D] front torsion bars at the rear end, 172 below plane 0; 3 degrees nose up
Y_TORSION_F = (0.2828, 0.3100) # [D] at the front clamp; [F] at the auxiliary support
P_BALL_F = (-0.0104, 0.5970, 0.195)                  # on the steering axis through P_STRUT_TOP, level with the torsion bar
P_TORSION_R = (1.784, 0.5395, 0.332)                 # [D] cross tube: axis, end face
# flange of the hot air duct on the longitudinal, seat of the heater control box: opening (2.1275, .480, .5218) [D], the box leans back by photo 287 [F]
HEATER_D = (.3609, -.9273, -.1002)
P_HEATER = (2.1419, .4429, .5178)
HEATER_FLANGE = [(-.0560, .0100), (-.0560, -.0100), (-.0150, -.0505), (.0350, -.0465), (.0350, .0465), (-.0150, .0505)]
HEATER_STUDS = [(.0290, -.0370), (.0290, .0370), (-.0470, 0)]
P_ARM_PIVOT = (1.866, 0.2014, 0.332)                 # [D] inner pivot of the trailing arm: level with the cross tube, 82 behind it
ARM_SKEW = 0.3578                                    # [D] 20.5 degrees: the pivot bolt runs forward towards the wheel, on the line to the torsion bar
P_SHOCK_TOP = (2.297, 0.307, 0.6655)                 # [D] spacing 614
P_SHOCK_LOW = (2.338, 0.459, 0.225)                  # [F] photos 240, 246
P_GEARBOX_MOUNT = (1.837, 0.1906, 0.284)             # [D] P1, P2: the threaded tube of the body ends here
P_ENGINE_MOUNT = (2.981, 0.376, 0.5855)              # [D] P3, P4
WHEEL_F = dict(j=6, et=0.036)                        # [P] 6J x 16
WHEEL_R = dict(j=7, et=0.0233)                       # [P] 7J x 16
Y_HUB_F = TRACK_F / 2 + WHEEL_F["et"]                # wheel's seat on the hub: .7205
Y_HUB_R = TRACK_R / 2 + WHEEL_R["et"]                # .7128
DISC_F = dict(r=0.14125, t=0.0205, h=0.035)          # [P] 282.5 x 20.5
DISC_R = dict(r=0.145, t=0.020, h=0.083)             # [P] 290 x 20, drum of the parking brake inside, 180
STRUT_SCREWS = ((0.051, -0.021), (0.051, 0.021), (-0.055, 0.0))    # [F] BaT-165 photos 405, 406: the pair behind the strut, the single one ahead; from the strut's axis
P_RACK = (0.034, 0.285)        # x, z of the steering gear on the auxiliary support: x [F] from the tie rods' slope on photo 249, z [E]
P_TIE_IN = (0.034, 0.236, 0.285)                     # [F] inner hinge of the tie rod: with the catalogue's tie rod of 336
PINION_ANGLE = 40.0            # [E] the pinion leans back; with it the intermediate shaft comes out at the catalogue's length
P_STEER_J1 = (0.2983, 0.0, 0.5068)                   # lower joint: .345 along the pinion's axis
P_STEER_J2 = (0.605, -0.271, 0.702)                  # [F] upper joint: kink of the shaft on the factory's dimension sheet; y of the wheel's centre
COVER_BOLTS = ((-0.034, 0.066), (0.040, 0.066), (-0.034, -0.064), (0.040, -0.064))   # [S] spring plate cover, 177 x 96, from the tube's axis

# engine and gearbox: a frame of their own, everything below is written in it ------------------------------------------
# The underside photographs (BaT-165 295, 301, 287) were measured in this frame. engine_place.py puts it into the car.
# Heights: two factory section drawings of the 911 engine (crank, camshaft, rocker shafts, covers and exchanger in one view) scaled by the
# published bore, stroke and rod [D], and four FIA homologation photographs of the 3.0 SC refitted with the crank's height free: .409 +- .013 [F].
# The catalogue gives one rocker arm for all twelve valves (103-10/48): the camshaft lies almost level with the crank, 7 mm below it.
Z_CRANK = .4115
X_BELL = 2.4550                                      # joint gearbox / crankcase
X_CASE_R = 2.9850                                    # rear face of the crankcase: 530 long [S: 510 +-20 %; both chains have to fit behind bearing 7]
# Shift engine frame -> car, 40 mm forward and 25 mm up. Independent readings:
#   fan ring in photos 198 and 250, cameras fitted on the body alone: -.04 .. -.055, +.016 .. +.022 [F]
#   half-shaft flanges in photo 287 at 2.284-2.291 in this frame; see X_DIFF below [F]
#   engine cross member: its rubber mounts land on the body's points P3, P4 of the factory sheet (2.981) with straight arms [D]
#   height of the differential: .3725 in the car, 64 mm under the crank; read off the half shafts in the photos before the engine existed: .395 [F]
POWER_SHIFT = (-.0400, 0.0, .0250)
# Engine and gearbox do not stand level: the factory's dimension sheet draws their axis from (2.183, .4016) to (3.172, .4514), nose down; the lower
# edge of the engine bay runs parallel to it [D floor_plan0_rear.jpg]. Turned about the body's engine mounts, so P3 and P4 stay where they are. With the
# tilt the half-shaft flanges fall on photo 287 (2.247 in the car) and the fan ring on photos 198 and 250 [F].
POWER_TILT = .05035                                  # 2.885 degrees
POWER_PIVOT = (2.981, .5855)


def tilt(p, w=1.0, back=False):
    """Turn a point given in the car frame with a level engine into its place with the tilted engine (w: share of the movement; back: the inverse)."""
    c, s = math.cos(POWER_TILT), math.sin(POWER_TILT) * (-1 if back else 1)
    dx, dz = p[0] - POWER_PIVOT[0], p[2] - POWER_PIVOT[1]
    q = (POWER_PIVOT[0] + dx * c - dz * s, p[1], POWER_PIVOT[1] + dz * c + dx * s)
    return tuple(a + (b - a) * w for a, b in zip(p, q))


# connection 106-00/34 between the engine's vacuum hose and the body's one, 604-00/16B: place and direction downwards in the engine frame [E]
VAC34, VAC34_D = (2.3800, -.3100, .5250), (-.1000, -.1500, -.9836)


def to_car(p):
    return tilt(tuple(a + b for a, b in zip(p, POWER_SHIFT)))


def to_engine(p):
    return tuple(a - b for a, b in zip(tilt(p, back=True), POWER_SHIFT))


def turn(d, back=False):
    """The same for a direction."""
    c, s = math.cos(POWER_TILT), math.sin(POWER_TILT) * (-1 if back else 1)
    return (d[0] * c - d[2] * s, d[1], d[2] * c + d[0] * s)


# outer edge of the rails of the front cover plates 105-10/3, 4 in plan (x, |y|) and the height of their top over |y|, engine frame: they rise in an
# arch to the middle, 10 mm under the body's cross member [D: small rear section of the floor plan; F: engine from the flywheel side]
FRONT_RAIL = [(2.4280, 0), (2.4290, .1200), (2.4330, .2000), (2.4410, .2900), (2.4530, .3500), (2.4720, .4000), (2.4980, .4350), (2.5350, .4560), (2.5850, .4670), (2.6630, .4740)]
FRONT_RAIL_Z = [(0, .5920), (.0600, .5920), (.1100, .5885), (.1480, .5830), (.1860, .5765), (.2120, .5700), (.2370, .5630), (.2880, .5475), (.3390, .5280), (.3650, .5165), (.3900, .5045), (.4160, .4920), (.4350, .4840), (.4550, .4765), (.4670, .4710), (.4740, .4685)]
CYL_PITCH = .1180                                    # [P]
CYL_X = {"L": (2.7780, 2.6600, 2.5420), "R": (2.8370, 2.7190, 2.6010)}      # 1-2-3 and 4-5-6 from the pulley forward; the right bank sits 59 mm (one crank throw) to the rear [F]
Y_DECK, Y_TDC = .1165, .2021                         # cylinder foot [E]; crown at top dead centre: 35.2 + 127.8 + 39.1 [P]
Y_HEADTOP = .2850                                    # joint head / camshaft housing [E: valve length 110]
CAM = (.3223, .4044)                                 # |y|, z of the camshafts [D: section drawings]; chain of 98 links on 28 and 24 teeth [K]
Z_INTER = .3089                                      # intermediate shaft: 28 / 48 teeth, 102.6 mm under the crank [D]
X_CHAIN = {"L": 2.8720, "R": 2.9268}                 # chain planes, 54.8 mm apart [P]; one sprocket in front of the gear, one behind it [F: right half with the shafts, camera fitted, +-3]
X_CHEST = {"L": (2.8502, 2.9185), "R": (2.9050, 2.9733)}      # flanges of the chain housings: one gasket for both, so one width; the left stands ahead of the right [K, S 101-05; F BaT-165 No 295, 301: seams, +-8]
X_BELT = 3.0070                                      # plane of the V-belt [E: crankshaft 560 long]
# York compressor of the air conditioning, engine frame: camera of BaT-165 no. 253 solved from 14 known points; ring of the clutch, line of the belt and the four corner holes of the casing agree within 4 mm
X_AC_BELT = 3.0200                                   # second groove of the crankshaft pulley, behind the fan belt [S 102-00/12A: grooves side by side]
AC_SHAFT = (.2670, .6500)                            # y, z of the clutch
X_AC = 2.9425                                        # middle of the casing: the end of the shaft is 104.9 mm behind it [published drawing of the York 206/209/210]
FAN = (.6130, .1370)                                 # z of the fan axis, radius of the housing's seat in the crankcase [E]
Z_DIFF = .3475                                       # axis of the differential, 64 mm under the crank [S 302-00: bores of the main and the pinion shaft]
# gearbox 915/63, same frame. Scale of the photographs of a complete box: output flanges 100 mm with six M8 on 86 [P], shafts 77 mm apart [P: snippet], bore 62 of the bearing [P]
X_DIFF = 2.2760                                      # axis of the differential, 179 mm ahead of the joint with the crankcase [F: photo of a complete 915, 2.276; BaT-165 No 287: 2.284-2.291; S 302-00: 162-168 mm]
X_GCASE_F = 2.1410                                   # joint transmission case / gear housing [F]
X_GCOVER = 1.9410                                    # joint gear housing / front cover [F: housing 200 long; S 302-05 gives 244]
SHAFT_DIST = .0770                                   # main shaft (on the crank's axis) over the pinion shaft
Z_PINION = .3345                                     # so the pinion runs 13 mm under the axis of the crown wheel [E: hypoid offset not found in print]
