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

COLLECTION = "Porsche911"
MODULES = ["body", "trim", "tub", "hardware", "front_axle", "steering", "rear_axle", "brakes", "wheels"]   # to come: engine, transmission, interior ...

# Guards Red, colour code 027 [K]. No separate roof colour on this car.
PALETTE = {
    "paint_body":  dict(color=(0.42, 0.012, 0.010), roughness=0.33, coat=1.0, coat_rough=0.03,
                        wave=0.0005, edge=0.0010),
    # the same paint where nobody polishes it: tub, luggage compartment, inner sides of the panels
    "paint_inner": dict(color=(0.36, 0.014, 0.012), roughness=0.45, coat=0.5, coat_rough=0.15),
    # black anodised aluminium: window frames, drip rail, glass trims (1983: black, not bright) [F]
    "trim_black":  dict(color=(0.016, 0.016, 0.017), roughness=0.38, coat=0.35, coat_rough=0.2),
    # PU bumper guards and moulding pads: dark grey, slightly glossy [F]
    "rubber_trim": dict(color=(0.022, 0.022, 0.024), roughness=0.52, bump=(0.05, 260)),
    "film_black":  dict(color=(0.020, 0.020, 0.022), roughness=0.42, bump=(0.06, 700)),
    "underseal":   dict(color=(0.030, 0.029, 0.028), roughness=0.90, bump=(0.45, 160)),
    "foam":        dict(color=(0.030, 0.030, 0.030), roughness=1.0, bump=(0.4, 700)),
    "gold":        dict(color=(0.80, 0.56, 0.20), metallic=1.0, roughness=0.22),
    "enamel_red":  dict(color=(0.50, 0.010, 0.012), roughness=0.15, coat=1.0),
    "enamel_black": dict(color=(0.010, 0.010, 0.010), roughness=0.15, coat=1.0),
    # chassis [F]: photos 234..249 of BaT-162
    "bilstein":    dict(color=(0.006, 0.150, 0.052), roughness=0.36, coat=0.6, coat_rough=0.12),
    "black_paint": dict(color=(0.013, 0.013, 0.014), roughness=0.40, coat=0.35, coat_rough=0.25, bump=(0.05, 160)),
    "calliper":    dict(color=(0.018, 0.018, 0.019), roughness=0.52, metallic=0.25, bump=(0.22, 240)),
    "arm_cast":    dict(color=(0.56, 0.57, 0.57), metallic=1.0, roughness=0.50, bump=(0.16, 260)),
    "zinc_yellow": dict(color=(0.72, 0.58, 0.30), metallic=1.0, roughness=0.36, bump=(0.06, 90)),
    "disc_face":   dict(color=(0.64, 0.64, 0.64), metallic=1.0, roughness=0.24, bump=(0.05, 40)),
    "disc_raw":    dict(color=(0.20, 0.185, 0.17), metallic=0.8, roughness=0.60, bump=(0.25, 220)),
    "friction":    dict(color=(0.095, 0.085, 0.075), roughness=0.92, bump=(0.35, 500)),
    "fuchs_black": dict(color=(0.013, 0.013, 0.014), roughness=0.40, coat=0.45, coat_rough=0.18),
    "fuchs_lip":   dict(color=(0.78, 0.79, 0.80), metallic=1.0, roughness=0.16),
    "wheel_silver": dict(color=(0.50, 0.51, 0.52), metallic=0.75, roughness=0.36, coat=0.3),
    "tank_plastic": dict(color=(0.78, 0.74, 0.56), roughness=0.42, transmission=0.35),
    "mark_yellow": dict(color=(0.80, 0.56, 0.02), roughness=0.55),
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
P_STEERING_WHEEL = (0.930, -0.330, 0.760)            # [F] side view of the drawing (centre of the wheel)
P_H_POINT = (1.340, -0.340, 0.420)                   # [E] seat reference
X_FIREWALL_F = 0.470           # [E] front bulkhead between luggage compartment and cabin
X_BULKHEAD_R = 2.240           # [E] rear seats' back wall / engine compartment
Z_FLOOR = 0.200                # [F] cabin floor (underside of the car 130 clear, sill edge 214)
P_FUEL_FILLER = (0.280, -0.640, 0.850)               # [F] under the flap in the left fender

# chassis: mounting points ----------------------------------------------------------------------------------
# [D] = body dimension sheets of the factory manual (refs/porsche911/drawings/floor_*). Their "plane 0" is Z_PLANE0 here
# and their "line 0" stands 9 mm behind the centre of the front wheels. Left side = the same with -Y.
Z_PLANE0 = 0.374               # [D] sill flange is 160 below plane 0, the flange is at .214 here
P_STRUT_TOP = (0.047, 0.4928, 0.786)                 # [D] spacing 985.6, 412 above plane 0
P_ARM_MOUNT = (-0.488, 0.28275, 0.264)               # [D] letter A 565.5: front clamp of the control arm, face on the body
ARM_MOUNT_2 = 0.105            # [D] second hole of that clamp, further forward
P_XMEMBER = (0.009, 0.363, 0.251)                    # [D] letter B 726: bolts of the auxiliary support, face on the body
SAI, CASTER = 10.92, 6.07      # [P] degrees, steering axis inclination and caster
Z_TORSION_F = 0.202            # [D] front torsion bars at the rear end, 172 below plane 0; 3 degrees nose up
Y_TORSION_F = (0.2828, 0.3100) # [D] at the front clamp; [F] at the auxiliary support
P_BALL_F = (-0.0165, 0.6078, 0.195)                  # on the steering axis, level with the torsion bar
P_TORSION_R = (1.784, 0.5395, 0.332)                 # [D] cross tube: axis, end face
P_ARM_PIVOT = (1.862, 0.200, 0.320)                  # [F] inner pivot of the trailing arm (photo 246)
P_SHOCK_TOP = (2.297, 0.307, 0.6655)                 # [D] spacing 614
P_SHOCK_LOW = (2.338, 0.459, 0.225)                  # [F] photos 240, 246
P_GEARBOX_MOUNT = (1.837, 0.1906, 0.332)             # [D] P1, P2
P_ENGINE_MOUNT = (2.981, 0.376, 0.5855)              # [D] P3, P4
WHEEL_F = dict(j=6, et=0.036)                        # [P] 6J x 16
WHEEL_R = dict(j=7, et=0.0233)                       # [P] 7J x 16
Y_HUB_F = TRACK_F / 2 + WHEEL_F["et"]                # wheel's seat on the hub: .7205
Y_HUB_R = TRACK_R / 2 + WHEEL_R["et"]                # .7128
DISC_F = dict(r=0.14125, t=0.0205, h=0.035)          # [P] 282.5 x 20.5
DISC_R = dict(r=0.145, t=0.020, h=0.083)             # [P] 290 x 20, drum of the parking brake inside, 180
