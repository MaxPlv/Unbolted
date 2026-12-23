"""Toyota Land Cruiser FJ40 (2F petrol six, US-market hardtop of 1976-78, left-hand drive):
reference dimensions and the contract between the modules, metres.

Coordinate system used by every module:
    origin : on the ground, under the centre of the front axle
    +X     : toward the REAR of the car   (front bumper is at negative X)
    -Y     : the car's LEFT side (driver, this is a left-hand-drive car)
    +Y     : the car's RIGHT side
    +Z     : up, ground is Z = 0.  NOTHING may reach below Z = 0.

Factory figures: wheelbase 2285, length 3840, width 1665, height 1950 (hardtop), fuel tank
62 litres under the front passenger seat (1973-78). Everything else is laid out from
proportions; where a number is marked ~ it is a layout decision, not a factory figure.

Each module owns a ZONE (listed below). Stay inside your zone, meet the other modules only at
the P_* interface points, and the car goes together without parts running through each other.
"""

COLLECTION = "FJ40"
MODULES = ["chassis", "wheels", "axles", "engine", "transmission", "ancillaries", "interior", "body"]

# the car's own paint (overrides carkit.mats.PALETTE): Sky Blue body, white roof and bib,
# grey steel wheels, black frame
PALETTE = {
    "paint_body":  dict(color=(0.190, 0.360, 0.500), roughness=0.34, coat=1.0, coat_rough=0.04,
                        wave=0.0008, edge=0.0016),
    "paint_roof":  dict(color=(0.80, 0.80, 0.75), roughness=0.36, coat=0.9, coat_rough=0.07,
                        wave=0.0008, edge=0.0016),
    "paint_wheel": dict(color=(0.42, 0.43, 0.44), roughness=0.40, coat=0.6, coat_rough=0.12,
                        wave=0.0002, edge=0.0012),
}

# running gear ---------------------------------------------------------------
WHEELBASE = 2.285
X_FRONT_AXLE = 0.0
X_REAR_AXLE = WHEELBASE
TRACK = 1.410                  # ~ front 1415 / rear 1400 in the books; one figure used for both
Y_WHEEL = TRACK / 2            # wheel centre plane (0.705)
TYRE_R = 0.370                 # 7.00-15 cross-ply
TYRE_W = 0.200
RIM_R = 0.1905                 # 15 inch
Z_AXLE = 0.370                 # axle centreline height (= tyre radius: the tyre stands ON the floor)
Y_HUB_FACE = 0.745             # ~ wheel mounting face of the hub / brake drum (|Y|)
STUD_PCD_R = 0.06985           # 6 studs on 139.7 mm PCD
HUB_BORE_R = 0.054             # centre hole in the wheel (front: free-wheel hub pokes through it)
SPARE_CENTER = (3.250, -0.220, 1.020)    # spare wheel centre, axis = X, on a swing-out carrier
                                         # hinged at the LEFT rear corner of the frame/body

# chassis (ladder frame, boxed side rails, straight and parallel in this model) ----------
Y_RAIL = 0.335                 # ~ rail centreline, each side
RAIL_W = 0.065                 # rail width (Y): faces at |Y| 0.3025 and 0.3675
RAIL_H = 0.115
Z_RAIL_TOP = 0.615             # ~ top of rail, whole length (underside 0.500)
Z_RAIL_BOTTOM = Z_RAIL_TOP - RAIL_H
X_CHASSIS_FRONT = -0.600       # front ends of the rails (bumper bolts on here)
X_CHASSIS_REAR = 3.060         # rear face of the rear cross-member
X_BUMPER_FRONT = -0.705        # front face of the front bumper (overall length starts here)
# cross-members (chassis.py): #1 X -0.57..-0.51 (under the radiator, Z 0.50..0.58)
#                             #2 X  1.40..1.46  (tube behind the transfer case, Z 0.53..0.59: the rear
#                                                propshaft and the exhaust pass UNDER it)
#                             #3 X  2.02..2.08  (Z 0.52..0.60)
#                             #4 X  2.72..2.78  (Z 0.52..0.60, rear shock tops on brackets on its front face)
# there is NO cross-member under the engine or gearbox: the front propshaft runs there
#                             rear X 3.00..3.06 (Z 0.47..0.615, |Y| < 0.70)
# bumperettes / tow hooks behind the rear cross-member may reach X = 3.135

# leaf springs (axles.py): semi-elliptic, UNDER the axle and directly below the rails --------
Y_SPRING = Y_RAIL              # spring centreline, front and rear, each side
SPRING_W = 0.070
Z_SPRING_SEAT = Z_AXLE - 0.045 # top of the spring pack under the axle tube (pack ~0.045 thick)
# front spring: SHACKLE at the front eye, fixed pin at the rear eye
P_SPRING_F_SHACKLE = (-0.540, Y_SPRING, 0.480)   # shackle pivot on the frame horn (eye hangs ~0.075 below)
P_SPRING_F_FIXED = (0.570, Y_SPRING, 0.440)      # fixed eye in a hanger under the rail
# rear spring: fixed pin at the front eye, SHACKLE at the rear eye
P_SPRING_R_FIXED = (1.700, Y_SPRING, 0.440)
P_SPRING_R_SHACKLE = (2.900, Y_SPRING, 0.480)
# the hangers / shackle brackets are welded to the frame: chassis.py models them, axles.py the
# springs, shackles, U-bolts and pins.  (mirror all of these in Y)
# dampers
P_SHOCK_F_LOW = (0.100, 0.450, 0.300)    # front: behind the axle, outboard of the rail; stud on the U-bolt plate
P_SHOCK_F_TOP = (0.110, 0.450, 0.680)    # ... top eye on a bracket standing off the outside of the rail (chassis.py)
P_SHOCK_R_LOW = (2.370, 0.270, 0.300)    # rear: behind the axle, INBOARD of the rail (stud on the U-bolt plate)
P_SHOCK_R_TOP = (2.680, 0.270, 0.600)    # ... leaning rearward to a bracket on the front face of cross-member #4

# axles: banjo housings, both differentials offset to the RIGHT -------------------------------
Y_DIFF = 0.130                 # ~ diff centre, both axles; propshafts run at this Y
DIFF_R = 0.150                 # radius of the housing bowl in the XZ plane (width in Y: +-0.10)
AXLE_TUBE_R = 0.040
P_PINION_F = (0.330, 0.130, 0.380)        # front diff pinion flange face (faces rearward)
P_PINION_R = (1.955, 0.130, 0.380)        # rear diff pinion flange face (faces forward)
# front: closed steering knuckles (ball ends at |Y| ~0.56), disc brakes, free-wheel hubs
# rear : drum brakes
# steering (axles.py): box on the OUTSIDE of the left rail ahead of the axle, drop arm, drag link
# back/forward to the centre arm pivoting on cross-member #1 bracket, relay rod to the right knuckle
# arm, tie rod between the knuckle arms. Keep it all below Z = 0.70 and ahead of X = 0.20.
P_STEERING_BOX = (-0.280, -0.400, 0.600)        # box body centre (bolted to the rail's outer face)
P_STEER_BOX_INPUT = (-0.240, -0.390, 0.680)     # top of the box's input shaft, pointing up and back
P_STEER_COLUMN_FIREWALL = (0.600, -0.390, 0.860)  # flexible coupling at the firewall: the lower shaft
                                                  # (axles.py) ends here, the column (interior.py) starts
P_STEERING_WHEEL = (1.040, -0.390, 1.130)       # steering wheel centre (dia 0.42), column axis runs
                                                # from the firewall point to here

# driveline -------------------------------------------------------------------
# 2F engine: crank axis along X at Y = 0. MANIFOLDS, CARBURETTOR on the LEFT (-Y);
# distributor, spark plugs, oil filter, fuel pump, dipstick on the RIGHT (+Y).
X_ENGINE_FRONT = -0.300        # front face of the crank pulley (fan may reach X = -0.365)
X_ENGINE_REAR = 0.500          # rear face of the block = front face of the bell housing
Z_CRANK = 0.660                # crankshaft / gearbox input centreline height
# engine envelope (engine.py): X -0.365..0.50, |Y| <= 0.30, Z 0.40..1.10
#   sump: SHALLOW (bottom Z >= 0.55) ahead of X = 0.18 (the front diff lives under it),
#         deep well (down to Z 0.40) only for X 0.20..0.48
#   nothing of the engine below Z 0.50 at |Y| > 0.20 (exhaust and propshaft pass there)
X_BELLHOUSING_REAR = 0.660     # bell housing X 0.50..0.66 (r <= 0.20, nothing below Z 0.47), flywheel + clutch inside
X_GEARBOX_REAR = 1.000         # H42 four-speed main case X 0.66..1.00, |Y| <= 0.16, Z 0.50..0.84 (top cover + tower)
X_TRANSFER_REAR = 1.250        # transfer case X 1.00..1.25, Y -0.10..0.27, Z 0.38..0.72
#   parking brake drum (r 0.10) on the rear output, X 1.25..1.33
P_TRANSFER_OUT_F = (1.000, 0.130, 0.500)  # transfer front output flange face (faces forward)
P_TRANSFER_OUT_R = (1.330, 0.130, 0.500)  # rear output flange face, behind the parking-brake drum
# front propshaft: P_TRANSFER_OUT_F -> P_PINION_F ; rear: P_TRANSFER_OUT_R -> P_PINION_R (transmission.py)
P_ENGINE_MOUNT_F = (-0.120, 0.240, 0.600)  # front engine mount rubber on a frame bracket (mirror in Y)
P_ENGINE_MOUNT_R = (0.580, 0.255, 0.560)   # rear mount rubber: bell-housing arm on a bracket reaching in from the
                                           # rail (bracket: |Y| 0.21..0.3025, X 0.54..0.62, Z 0.50..0.56; mirror in Y)
P_GEAR_LEVER = (0.800, 0.000, 0.840)       # gear lever pivot on the gearbox tower; knob ~(0.93, 0.00, 1.08)
P_TRANSFER_LEVER = (1.060, 0.090, 0.720)   # transfer lever pivot; knob ~(1.02, 0.12, 0.98)
# the two levers belong to transmission.py and come up through the tunnel cover (interior.py leaves
# holes: r 0.05 around (0.80, 0.00) and (1.06, 0.09))

# engine-bay interface points (the part named first owns the stub/port AT the point; the hose,
# pipe or duct of ancillaries.py runs between two points and ends ON both) ----------------------
P_EXH_OUT = (0.300, -0.240, 0.620)        # exhaust manifold outlet flange, facing down -> downpipe
P_CARB_TOP = (0.140, -0.210, 0.980)       # carburettor air horn, facing up <- duct from the air cleaner
P_AIR_CLEANER = (0.050, -0.430, 1.000)    # centre of the air-cleaner drum (axis Z, r 0.11, height 0.12)
P_THERMOSTAT_OUT = (-0.220, 0.040, 1.020) # thermostat housing, facing forward -> top hose
P_WATER_PUMP_IN = (-0.240, -0.100, 0.800) # water pump inlet, facing forward/down <- bottom hose
P_RAD_TOP = (-0.390, 0.100, 1.000)        # radiator top tank stub, facing rearward
P_RAD_BOTTOM = (-0.390, -0.200, 0.660)    # radiator bottom tank stub, facing rearward
P_HEATER_OUT = (0.420, 0.100, 0.980)      # heater feed stub at the rear of the cylinder head, right side
P_HEATER_RETURN = (-0.200, 0.100, 0.840)  # heater return stub on the water pump
P_HEATER_FIREWALL = ((0.600, 0.200, 0.950), (0.600, 0.260, 0.950))  # two grommets in the firewall
P_FUEL_PUMP_IN = (0.000, 0.200, 0.620)    # mechanical fuel pump inlet, right side of the block
P_FUEL_TANK_OUT = (1.050, 0.300, 0.700)   # fuel outlet at the front of the tank, comes down through the floor
P_BATTERY = (-0.250, 0.440, 0.880)        # battery centre (0.26 x 0.17 x 0.20), front right of the engine bay
P_BRAKE_BOOSTER = (0.480, -0.460, 1.020)  # booster centre (axis X, r 0.10, X 0.36..0.60), master cylinder ahead of it
P_CLUTCH_MASTER = (0.560, -0.240, 1.020)  # clutch master cylinder on the firewall
# cooling: radiator core X -0.46..-0.39, |Y| < 0.28, Z 0.62..1.06, hung in the bib (ancillaries.py
#   models radiator, shroud, hoses; the bib is body.py). Fan + pulley belong to engine.py.
# exhaust (ancillaries.py): downpipe (r 0.025) from P_EXH_OUT runs back INSIDE the left rail at
#   Y ~ -0.25: under the rear engine-mount bracket (pipe centre Z 0.45 for X 0.50..0.66), then Z ~0.47,
#   under cross-member #2; silencer X 1.50..1.98, Y -0.19, Z 0.50 (r 0.07); tail pipe under
#   cross-member #3 (centre Z <= 0.49 there), up over the rear axle (Z 0.56 at X 2.285, Y -0.19),
#   under cross-member #4 and the rear cross-member, ending at X 3.10, Y -0.24, Z 0.43
# ancillaries zone in the engine bay: 0.31 < |Y| < 0.55, Z 0.75..1.08 (below that: rails, shocks,
#   steering), plus the firewall face (X 0.36..0.60) and the radiator slot

# body ---------------------------------------------------------------------
# the TUB is one welded unit: floor, firewall with cowl, door sills, rear body sides with wheel
# boxes. Bolted to it: bib (radiator surround), front wings, bonnet, windscreen frame, doors,
# hardtop sides, roof cap, two rear "ambulance" doors.
X_NOSE = -0.520                # front face of the bib and of the wings
X_FIREWALL = 0.600             # firewall, engine side (flat panel, Z 0.66..1.22)
X_COWL_REAR = 0.720            # rear edge of the cowl top = dashboard face
X_DOOR_FRONT = 0.690
X_DOOR_REAR = 1.560            # B-post / front edge of the rear body sides
X_BODY_REAR = 3.060            # rear face of the tub and of the closed rear doors

Y_BODY = 0.780                 # half width of the tub and doors (1.56 m)
Y_FENDER = 0.8325              # half width over the front wings (1.665 m overall)
Y_BONNET = 0.500               # half width of the bonnet; its side panels are vertical below it
Y_INNER_WING = 0.560           # engine-bay side walls (inner wing panels, body.py)
Y_ROOF_GUTTER = 0.745          # half width at the roof gutter (the upper body leans in from Y_BODY)

Z_SILL = 0.560                 # bottom edge of the tub sides
Z_FLOOR = 0.660                # top of the floor sheet (cab and load floor, one level)
Z_WING_TOP = 0.980             # flat top of the front wings
Z_BONNET_FRONT = 1.140         # bonnet top on the centreline at the nose (underside 0.03 lower)
Z_BONNET_REAR = 1.200          # ... at the cowl
Z_COWL = 1.220                 # cowl top = base of the windscreen frame
Z_WAIST = 1.200                # top of the tub sides and of the door lower halves
Z_SCREEN_TOP = 1.760
X_SCREEN_TOP = 0.740           # the screen leans back slightly: base at X 0.62, top at X 0.74
Z_GUTTER = 1.800
Z_ROOF = 1.950
ARCH_R = 0.440                 # rear wheel-arch opening radius; front wings have a squared arch

# cab ---------------------------------------------------------------------------------
# tunnel hump: |Y| < 0.22, up to Z = 0.86, from the firewall to X = 1.36 (interior.py, removable cover)
# front seats: cushions X 1.02..1.52, top ~Z 0.98; driver at Y -0.39, passenger at Y +0.39
# fuel tank (chassis.py, key 'fuel_tank'): box X 1.03..1.50, Y 0.12..0.70, Z 0.665..0.900, INSIDE
#   the cab under the passenger seat; filler neck goes out through the right body side at
#   (1.62, 0.78, 0.98)
# rear wheel boxes inside the tub (body.py): X 1.86..2.71, 0.50 < |Y| < 0.78, top at Z 0.90
# roll bar hoop (interior.py) at X 1.62; folding jump seats on the wheel boxes
# roof lining at Z = 1.90
