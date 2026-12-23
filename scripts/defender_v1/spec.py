"""Land Rover Defender 90 (300Tdi, 1994-98) reference dimensions, metres.

Coordinate system used by every module:
    origin : on the ground, under the centre of the front axle
    +X     : toward the REAR of the car   (front bumper is at negative X)
    -Y     : the car's LEFT side (driver, this is a left-hand-drive car)
    +Y     : the car's RIGHT side
    +Z     : up, ground is Z = 0

Numbers come from the factory figures (wheelbase 2360, track 1486, width 1790,
length 3883 with spare wheel, height ~1.97) and from the 4-view blueprint in
refs/blueprints (scaled by the wheelbase).
"""

# running gear ---------------------------------------------------------------
WHEELBASE = 2.360
X_FRONT_AXLE = 0.0
X_REAR_AXLE = WHEELBASE
TRACK = 1.486
Y_WHEEL = TRACK / 2            # wheel centre plane (0.743)
TYRE_R = 0.400                 # 235/85 R16
TYRE_W = 0.235
RIM_R = 0.203                  # 16 inch
Z_AXLE = 0.400                 # axle centreline height

# chassis (ladder frame, box-section rails) ------------------------------------
Y_RAIL = 0.370                 # rail centreline, each side
RAIL_W = 0.075                 # rail width (Y)
RAIL_H = 0.150                 # typical rail height
Z_RAIL_TOP = 0.655             # top of rail, front and middle sections
Z_RAIL_TOP_REAR = 0.700        # top of rail after the kick-up over the rear axle
X_CHASSIS_FRONT = -0.560       # dumb irons / bumper mounting face
X_CHASSIS_REAR = 3.010         # rear face of the rear cross-member
# rail underside: 0.535 ahead of X=0.25, 0.475 from X=0.55 to 1.60, 0.580 behind X=1.95

# suspension / steering hard points (shared by chassis.py and axles.py) -------
Y_SPRING_F = 0.490             # front coil spring axis, each side, at X = 0
Y_SPRING_R = 0.470             # rear coil spring axis, each side, at X = WHEELBASE
Z_SPRING_BOTTOM = 0.470        # spring seat on the axle (front and rear)
Z_SPRING_TOP = 0.730           # spring seat on the chassis (front and rear)
SPRING_R = 0.062               # coil mean radius
Z_SHOCK_TOP_F = 0.930          # top of the front shock turret (shock runs inside the spring)
P_RADIUS_ARM = (0.850, 0.370, 0.455)     # front radius-arm chassis bush (mirror in Y)
P_TRAILING_ARM = (1.560, 0.435, 0.470)   # rear lower-link chassis bush (mirror in Y)
P_AFRAME_CHASSIS = (1.900, 0.300, 0.640) # rear A-frame chassis pivots (mirror in Y)
P_AFRAME_AXLE = (2.360, 0.000, 0.560)    # A-frame ball joint on top of the rear diff
P_PANHARD_CHASSIS = (-0.130, -0.360, 0.500)  # Panhard rod, chassis end (left rail)
P_PANHARD_AXLE = (-0.130, 0.480, 0.455)      # Panhard rod, axle end (right side)
P_SHOCK_TOP_R = (2.500, 0.420, 0.760)    # rear shock upper mount (mirror in Y)
P_STEERING_BOX = (-0.330, -0.440, 0.600) # steering box on the outside of the left rail
P_ENGINE_MOUNT = (0.090, 0.270, 0.630)   # engine mount rubber seat on the chassis bracket (mirror in Y)
P_GEARBOX_MOUNT = (0.970, 0.075, 0.490)  # gearbox mount rubber seat on top of the detachable cross-member (mirror in Y)
# detachable cross-member: straight bar X 0.93..1.01, Z 0.435..0.490, hung on end plates
P_STEER_BOX_INPUT = (-0.260, -0.370, 0.720)      # steering box input shaft (top of the box)
P_STEER_COLUMN_BULKHEAD = (0.640, -0.400, 0.980) # where the column passes through the bulkhead
P_STEERING_WHEEL = (1.030, -0.400, 1.180)        # steering wheel centre (wheel dia 0.42)

# driveline (everything is offset to the RIGHT, +Y) -----------------------------
Y_DIFF = 0.140                 # diff centres, propshafts and transfer-box outputs
DIFF_R = 0.150                 # radius of the diff housing 'pumpkin'
AXLE_TUBE_R = 0.040
P_PINION_F = (0.270, 0.140, 0.410)        # front diff pinion flange face (faces rearward)
P_PINION_R = (2.090, 0.140, 0.410)        # rear diff pinion flange face (faces forward)
P_TRANSFER_OUT_F = (1.060, 0.140, 0.540)  # transfer box front output flange face (faces forward)
P_TRANSFER_OUT_R = (1.500, 0.140, 0.540)  # transfer box rear output flange face, behind the brake drum
P_GEAR_LEVER = (0.980, 0.000, 0.850)      # main gear lever pivot on top of the gearbox; knob ~(0.90, -0.03, 1.12)
P_TRANSFER_LEVER = (1.120, 0.060, 0.860)  # high/low + diff-lock lever pivot; knob ~(1.08, 0.08, 1.02)

# wheel mounting --------------------------------------------------------------
Y_HUB_FACE = 0.784             # wheel mounting face of the hub flange (|Y|)
STUD_PCD_R = 0.0826            # 5 studs on 165.1 mm PCD
HUB_BORE_R = 0.060             # centre hole in the wheel
SPARE_CENTER = (3.165, 0.080, 1.140)     # spare wheel centre on the rear door, axis = X

# body ---------------------------------------------------------------------
X_BUMPER_FRONT = -0.650        # front face of the front bumper
X_NOSE = -0.505                # front face of wings / grille panel
X_BULKHEAD = 0.640             # bulkhead (firewall) outer face = bonnet rear edge
X_DOOR_FRONT = 0.660
X_DOOR_REAR = 1.570            # B-post / front of the rear tub
X_BODY_REAR = 3.010            # rear face of the tub
X_WINDSCREEN_TOP = 0.900
X_ROOF_FRONT = 0.860

Y_BODY = 0.845                 # half width of lower body (1.69 m panels)
Y_FLARE = 0.895                # half width over wheel-arch eyebrows (1.79 m)
Y_UPPER_WAIST = 0.800          # half width just above the waist shoulder
Y_UPPER_GUTTER = 0.735         # half width at the roof gutter
Y_BONNET = 0.600               # half width of the bonnet

Z_SILL = 0.510                 # bottom edge of the body sides
Z_FLOOR = 0.690                # cab floor / seat-box base
Z_BONNET_FRONT = 1.145
Z_BONNET_REAR = 1.265
Z_WING_TOP_FRONT = 1.105
Z_WAIST = 1.220                # top of doors' lower half and of the rear tub capping
Z_SCREEN_BASE = 1.290
Z_SCREEN_TOP = 1.780
Z_GUTTER = 1.800
Z_ROOF = 1.965

ARCH_R = 0.475                 # wheel-arch opening radius (front and rear)

# powertrain envelope (300Tdi + R380 + LT230) -------------------------------
# engine sits longitudinally, crank axis along X at Y = 0
X_ENGINE_FRONT = -0.280        # front face of the crank pulley (fan may reach X = -0.37)
X_ENGINE_REAR = 0.420          # rear face of the block = front face of the bell housing
Z_CRANK = 0.690                # crankshaft / gearbox input centreline height (Y = 0)
X_BELLHOUSING_REAR = 0.600     # bell housing: X 0.42..0.60, flywheel + clutch inside (r <= 0.155)
X_GEARBOX_REAR = 1.130         # R380 main case X 0.60..1.13, then the LT230 transfer box
X_TRANSFER_REAR = 1.420        # transmission brake drum (r 0.115) sits at X 1.42..1.50 on Y_DIFF
# engine-bay interface points (approximate, +-3 cm is fine) ------------------------
P_TURBO_EXH_OUT = (0.300, 0.260, 0.800)   # turbine outlet flange -> exhaust downpipe (ancillaries)
P_TURBO_AIR_IN = (0.200, 0.300, 0.960)    # compressor inlet <- hose from the air cleaner
P_TURBO_AIR_OUT = (0.120, 0.274, 0.996)   # compressor outlet -> hose to the intercooler
P_INLET_MANIFOLD = (-0.100, 0.200, 1.030) # inlet manifold elbow <- hose from the intercooler
P_THERMOSTAT_OUT = (-0.200, 0.050, 1.080) # top hose -> radiator
P_WATER_PUMP_IN = (-0.230, -0.100, 0.830) # bottom hose <- radiator
P_AIR_CLEANER = (0.330, -0.430, 0.990)    # centre of the air-cleaner canister (axis X, r 0.085, len 0.30)
# cooling pack (radiator + intercooler + oil cooler): X -0.485..-0.405, |Y| < 0.36, Z 0.63..1.09
# engine bay limits: inner wings at |Y| = 0.55; bonnet underside Z = 1.12 at X=-0.45 rising to 1.22 at X=0.60
# bulkhead: flat panel at X = 0.64 above Z = 0.95; footwells (toe boxes) protrude forward to
#   X = 0.42 for 0.28 < |Y| < 0.80 between Z = 0.69 and 0.95; gearbox tunnel opening |Y| < 0.26

# cab / interior ------------------------------------------------------------------
Z_TUB_FLOOR = 0.720            # load floor of the rear tub (X 1.57..2.98)
# seat box (seat base): X 1.00..1.52, |Y| < 0.80, Z 0.69..0.95; battery under the LEFT seat
# gearbox tunnel inside the cab: |Y| < 0.25, up to Z = 0.90, from X = 0.62 to the seat box
# rear wheel boxes inside the tub: X 1.90..2.85, 0.50 < |Y| < 0.80, top at Z = 1.00
# door inner trim faces at |Y| = 0.79; roof lining at Z = 1.91
P_BATTERY = (1.270, -0.600, 0.810)        # battery centre, inside the seat box (0.30 x 0.175 x 0.20)
