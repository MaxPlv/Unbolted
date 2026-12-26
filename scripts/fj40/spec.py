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
    "paint_body":  dict(color=(0.105, 0.265, 0.430), roughness=0.34, coat=1.0, coat_rough=0.04,
                        wave=0.0008, edge=0.0016),
    "paint_roof":  dict(color=(0.66, 0.66, 0.615), roughness=0.36, coat=0.9, coat_rough=0.07,
                        wave=0.0008, edge=0.0016),
    "paint_wheel": dict(color=(0.42, 0.43, 0.44), roughness=0.40, coat=0.6, coat_rough=0.12,
                        wave=0.0002, edge=0.0012),
}

# CONTRACT CHANGE 20.12.2026: the whole powertrain, the radiator, the engine-bay points and the firewall
# moved 83 mm rearward (POWER_DX) so that the nose meets the factory drawing. Every P_* / X_* VALUE in this
# file is already the new one; the X ranges quoted inside comments below are the OLD ones: add POWER_DX to
# those of the engine, gearbox, transfer case, exhaust downpipe, radiator, engine bay and tunnel.
# Axles, springs, steering box, wheels and the frame's ends did NOT move.
POWER_DX = 0.083
# [P] The engine and the gearbox stand 45 mm LEFT of the car's centre line (underside photos of a 1978 car);
# check: transfer output 0.190 right of the gearbox axis - 0.045 = 0.145 = the differentials' offset (axles.py).
# The Y of every P_* point ON the engine, clutch, gearbox and transfer case below is still written in the ENGINE's
# frame (crank axis = 0): its place in the car is Y + Y_POWER. Points on the body, frame and axles are in the car's frame.
Y_POWER = -0.045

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
SPARE_CENTER = (3.185, -0.460, 1.085)    # spare wheel centre, axis = X, on a swing-out carrier.
                                         # Drawing: 470 left of centre, 1085 high; X from the side photo
                                         # hinged at the LEFT rear corner of the frame/body

# chassis (ladder frame, boxed side rails) -------------------------------------------------------------
# REBUILT 20.12.2026 to the factory drawing "Important dimension of frame, FJ40, BJ40 series" (repair manual
# p. 10-2, IH8MUD scan, 2.677 mm per px; research/fj40_frame_drawing.jpg; the scan is turned 0.17 deg, its own
# 3680 dimension line falls 5 px over the length: heights below are corrected for it, +-4 mm where the drawing
# prints no figure). Every module asks rail_z() / rail_y() for the rails; no single rail height any more.
Y_RAIL = 0.337                 # [Drw] rail centreline at the front: 726 over both outer faces, less half the width
RAIL_W = 0.052                 # [Drw] rail width (Y), scaled 19-20 px on the plan view
X_RAIL_SPLAY = 0.600           # [Drw] plan view: the rails run parallel to here, then straight out ...
Y_RAIL_REAR_OUT = 0.539        # [Drw] ... to 1078 over the outer faces at the rear end
X_CHASSIS_FRONT = -0.610       # [Drw] front ends of the rails ("610"); bumper stays reach 680
X_CHASSIS_REAR = 3.000         # [Drw] rear face of the rear cross-member ("715" behind the rear axle)
X_BUMPER_FRONT = -0.705        # front face of the front bumper (overall length starts here)
# (x, bottom, top) of a side rail, traced on the drawing's side view (rotation-corrected)
RAIL_Z = ((-0.610, 0.466, 0.575), (-0.350, 0.466, 0.577), (-0.260, 0.486, 0.597), (-0.165, 0.506, 0.617),
          (-0.070, 0.526, 0.636), (-0.015, 0.526, 0.636), (0.080, 0.506, 0.619), (0.220, 0.473, 0.591),
          (0.365, 0.437, 0.557), (0.510, 0.405, 0.528), (0.606, 0.381, 0.509), (0.680, 0.368, 0.497),
          (0.740, 0.366, 0.496), (1.620, 0.366, 0.498), (1.715, 0.393, 0.523), (1.811, 0.431, 0.556),
          (1.908, 0.470, 0.588), (2.004, 0.511, 0.625), (2.100, 0.548, 0.658), (2.197, 0.586, 0.690),
          (2.293, 0.617, 0.718), (2.389, 0.631, 0.731), (2.470, 0.627, 0.727), (2.534, 0.614, 0.716),
          (2.630, 0.580, 0.681), (2.700, 0.556, 0.660), (2.760, 0.547, 0.655), (3.000, 0.546, 0.655))


def rail_z(x):
    """(bottom, top) of a side rail at x: monotone cubic through RAIL_Z."""
    P = RAIL_Z
    x = min(max(x, P[0][0]), P[-1][0])
    i = max(k for k in range(len(P) - 1) if P[k][0] <= x)
    out = []
    for c in (1, 2):
        def sl(k):
            return (P[k + 1][c] - P[k][c]) / (P[k + 1][0] - P[k][0])

        def m(k):
            if k in (0, len(P) - 1):
                return 0.0
            a, b = sl(k - 1), sl(k)
            return 0.0 if a * b <= 0 else 2 * a * b / (a + b)
        h = P[i + 1][0] - P[i][0]
        t = (x - P[i][0]) / h
        out.append((2 * t ** 3 - 3 * t * t + 1) * P[i][c] + (t ** 3 - 2 * t * t + t) * h * m(i)
                   + (3 * t * t - 2 * t ** 3) * P[i + 1][c] + (t ** 3 - t * t) * h * m(i + 1))
    return tuple(out)


def rail_y(x):
    """(inner, outer) |Y| of a side rail's faces at x."""
    yo0 = Y_RAIL + RAIL_W / 2
    k = (Y_RAIL_REAR_OUT - yo0) / (X_CHASSIS_REAR - X_RAIL_SPLAY)
    yo = yo0 + k * max(0.0, min(x, X_CHASSIS_REAR) - X_RAIL_SPLAY)
    return (yo - RAIL_W, yo)


# cross-members (chassis.py): #1 X -0.39..-0.29 (channel under the radiator); #2 bent tube, ends at X 1.510
# (drawing "775" ahead of the rear axle), arched up and back over the rear propshaft (photo 570441); #3 tube
# X 2.430 ("145" behind the rear axle), the rear dampers hang on it; rear X 2.935..3.000, 1542 wide.
# The drawing also has a wide plate with holes under the rails at X 0.80..0.935: NOT on the 1978 car (underside
# photos 570434 and 570438 show the bell housing and the transfer cover there and nothing else): left out.

# leaf springs (axles.py): semi-elliptic, UNDER the axles --------
Y_SPRING = 0.343               # [Drw] front spring centreline: hangers 686 apart (the rear ones: chassis.Y_SPRING_R)
SPRING_W = 0.070
Z_SPRING_SEAT = Z_AXLE - 0.045 # top of the spring pack under the axle tube (pack ~0.045 thick)
# the spring and damper points are in chassis.py (P_SPRING_*, P_SHOCK_*): axles.py takes them from there
P_SHOCK_F_LOW = (0.100, 0.450, 0.300)    # front damper, lower pin on the U-bolt plate behind the axle (axles.py)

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
P_STEER_COLUMN_FIREWALL = (0.683, -0.390, 0.876)  # flexible coupling at the firewall: the lower shaft
                                                  # (axles.py) ends here, the column (interior.py) starts
# [P] rim top at X 1.23, Z 1.50 on the 1978 side photo; box, firewall point and wheel are one straight line
P_STEERING_WHEEL = (1.340, -0.360, 1.305)       # steering wheel centre (dia 0.42), column axis runs
                                                # from the firewall point to here

# driveline -------------------------------------------------------------------
# 2F engine: crank axis along X at Y = 0. MANIFOLDS, CARBURETTOR on the LEFT (-Y);
# distributor, spark plugs, oil filter, fuel pump, dipstick on the RIGHT (+Y).
X_ENGINE_FRONT = -0.217        # front face of the crank pulley (fan may reach X = -0.365)
X_ENGINE_REAR = 0.583          # rear face of the block = front face of the bell housing
Z_CRANK = 0.660                # crankshaft / gearbox input centreline height
# engine envelope (engine.py): X -0.365..0.50, |Y| <= 0.30, Z 0.40..1.10
#   sump: SHALLOW (bottom Z >= 0.55) ahead of X = 0.18 (the front diff lives under it),
#         deep well (down to Z 0.40) only for X 0.20..0.48
#   nothing of the engine below Z 0.50 at |Y| > 0.20 (exhaust and propshaft pass there)
X_BELLHOUSING_REAR = 0.743     # bell housing X 0.50..0.66 (r <= 0.20, nothing below Z 0.47), flywheel + clutch inside
X_GEARBOX_REAR = 1.083         # H42 four-speed main case X 0.66..1.00, |Y| <= 0.16, Z 0.50..0.84 (top cover + tower)
X_TRANSFER_REAR = 1.333        # transfer case X 1.00..1.25, Y -0.10..0.27, Z 0.38..0.72
#   parking brake drum (r 0.10) on the rear output, X 1.25..1.33
P_TRANSFER_OUT_F = (1.083, 0.130, 0.500)  # transfer front output flange face (faces forward)
P_TRANSFER_OUT_R = (1.413, 0.130, 0.500)  # rear output flange face, behind the parking-brake drum
# front propshaft: P_TRANSFER_OUT_F -> P_PINION_F ; rear: P_TRANSFER_OUT_R -> P_PINION_R (transmission.py)
# engine mountings: the four stud points are chassis.MOUNT_F_L / _F_R / _R_L / _R_R (engine.py, transmission.py)
P_GEAR_LEVER = (0.883, 0.000, 0.840)       # gear lever pivot on the gearbox tower; knob ~(0.93, 0.00, 1.08)
P_TRANSFER_LEVER = (1.143, 0.090, 0.720)   # transfer lever pivot; knob ~(1.02, 0.12, 0.98)
# the two levers belong to transmission.py and come up through the tunnel cover (interior.py leaves
# holes: r 0.05 around (0.80, 0.00) and (1.06, 0.09))

# engine-bay interface points (the part named first owns the stub/port AT the point; the hose,
# pipe or duct of ancillaries.py runs between two points and ends ON both) ----------------------
P_EXH_OUT = (0.383, -0.240, 0.620)        # exhaust manifold outlet flange, facing down -> downpipe
P_CARB_TOP = (0.223, -0.210, 0.980)       # carburettor air horn, facing up <- duct from the air cleaner
P_AIR_CLEANER = (0.133, -0.430, 1.000)    # centre of the air-cleaner drum (axis Z, r 0.11, height 0.12)
P_THERMOSTAT_OUT = (-0.137, 0.040, 1.020) # thermostat housing, facing forward -> top hose
P_WATER_PUMP_IN = (-0.157, -0.100, 0.800) # water pump inlet, facing forward/down <- bottom hose
P_RAD_TOP = (-0.307, 0.100, 1.000)        # radiator top tank stub, facing rearward
P_RAD_BOTTOM = (-0.307, -0.200, 0.660)    # radiator bottom tank stub, facing rearward
P_HEATER_OUT = (0.503, 0.100, 0.980)      # heater feed stub at the rear of the cylinder head, right side
P_HEATER_RETURN = (-0.117, 0.100, 0.840)  # heater return stub on the water pump
P_HEATER_FIREWALL = ((0.683, 0.200, 0.950), (0.683, 0.260, 0.950))  # two grommets in the firewall
P_FUEL_PUMP_IN = (0.083, 0.200, 0.620)    # mechanical fuel pump inlet, right side of the block
P_FUEL_TANK_OUT = (1.133, 0.300, 0.700)   # fuel outlet at the front of the tank, 40 mm over the raised pan: set again below Z_FLOOR
P_BATTERY = (-0.167, 0.440, 0.880)        # battery centre (0.26 x 0.17 x 0.20), front right of the engine bay
P_BRAKE_BOOSTER = (0.563, -0.460, 1.020)  # booster centre (axis X, r 0.10, X 0.36..0.60), master cylinder ahead of it
P_CLUTCH_MASTER = (0.643, -0.240, 1.020)  # clutch master cylinder on the firewall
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
# Sources of the body figures:
#   [D]  factory drawing "FJ40(L) Major dimensions (mm)" - an EARLY body, year not stated
#   [P]  measured on the photos of a 1978 US hardtop (side view, 3.0 mm per pixel from the wheelbase;
#        perspective leaves +-15 mm; that car has a suspension lift, so heights other than the
#        overall 1950 may be off by a further 30-40 mm), see research/fj40_audit.md
#   [E]  estimated by eye / layout decision, no source
X_NOSE = -0.395                # [D] front face of the bib, 395 ahead of the front axle
X_FIREWALL = 0.683             # [E] firewall, engine side (flat panel, Z 0.66..1.215), unchanged
X_COWL_REAR = 0.720            # [E] dashboard face (interior.py), unchanged; the cowl top ends at X_COWL_TOP
X_HOOD_REAR = 0.700            # [P] rear edge of the bonnet
X_COWL_TOP = 0.905             # [P] rear edge of the cowl top, under the windscreen frame
X_DOOR_FRONT = 0.925           # [P]
X_DOOR_REAR = 1.800            # [P] B-post / front edge of the rear body sides
X_BODY_REAR = 2.995            # [D] rear face of the body, 710 behind the rear axle

Y_BODY = 0.825                 # [D] 1660 over the widest point, less the hinges and lips: half width of the tub
Y_NOSE = 0.527                 # [P] half width at the bib (front view); the plan view of [D] scales to ~0.50
X_TAPER = 1.800                # [D] plan view: straight taper from the nose to the B-post, parallel behind it
Y_FENDER = 0.8325              # [D] 1665 overall
Y_INNER_WING = 0.560           # [E] engine-bay side walls (inner wing panels, body.py), unchanged
Y_ROOF_GUTTER = 0.805          # [P] half width at the roof gutter, rear view

Z_SILL = 0.510                 # [P] bottom edge of the body sides under the doors
Z_SILL_REAR = 0.638            # [P] ... and behind the rear wheels
Z_FLOOR = 0.585                # [D] top of the FRONT floor sheet (cab, X < X_FLOOR_STEP): factory frame drawing 10-2
                               # puts the cab rail top at ~0.49 and the mount pads at ~0.536; + body cross-member and sheet.
                               # Was 0.660 [E], which left a 120 mm gap over the frame that no catalogue part fills.
Z_FLOOR_REAR = 0.745           # [D] top of the LOAD floor, X > X_FLOOR_STEP
# The real tank 77100-60042 is 204 mm high and its inner end runs over the transfer case (top ~0.63 at Y < 0.23), so inside
# the seat box it stands on a flat platform 75 mm over the cab floor (body.py builds it; invisible behind the box).
Z_TANK_PAN = Z_FLOOR + 0.075
P_FUEL_TANK_OUT = (1.133, 0.300, Z_TANK_PAN + 0.040)   # fuel outlet at the front of the tank, through the platform
X_FLOOR_STEP = 1.700           # [E] riser between the two floors, behind the front seats
Z_WING_TOP = 0.965             # [P] top of the front wings, 0.11 below the bonnet seam; [D] scales to ~0.95
Z_BONNET_FRONT = 1.073         # [P] lower edge (seam) of the bonnet at the nose
Z_BONNET_REAR = 1.100          # [P] ... at the cowl; the crown is 1.20 over the axle and 1.28 at the cowl
Z_COWL = 1.292                 # [P] cowl top = base of the windscreen frame
Z_WAIST = 1.125                # [P] crease along the doors = top of the tub sides; the hardtop stands on it
Z_SCREEN_TOP = 1.845           # [P]
X_SCREEN_TOP = 1.000           # [P] the screen leans back: base at X 0.875, top at X 0.99
# what is screwed to the cab face of the frame's top rail (drawings 7451 and 8701; two photos of a 1977 car, IH8MUD thread 1257944):
# one bracket per sun visor at its outer corner, one foot for the mirror in the middle, two screws each
Z_HDR_SCREW = 1.832            # [P] middle of the visible rail (1.819 .. 1.845)
Y_VISOR = 0.586                # [P] visor bracket: about 62 mm inside the edge of the glass opening
VISOR_SCREW = 0.0195           # [P] half the screw spacing, scaled on the M6 screw heads
MIRROR_SCREW = 0.0185          # [Dg] half the screw spacing of the mirror foot, scaled on the drawing
Z_GUTTER = 1.850               # [P]
Z_ROOF = 1.950                 # [D] 1950; highest over the B-post, the crown falls toward the windscreen [P]

# cab ---------------------------------------------------------------------------------
# tunnel hump: |Y| < 0.22, up to Z = 0.86, from the firewall to X = 1.36 (interior.py, removable cover)
# front seats: cushions X 1.02..1.52, top ~Z 0.98; driver at Y -0.39, passenger at Y +0.39
# fuel tank (chassis.py, key 'fuel_tank'): box X 1.03..1.50, Y 0.12..0.70, Z 0.665..0.900, INSIDE
#   the cab under the passenger seat; filler neck goes out through the right body side at
#   (1.62, 0.78, 0.98): chassis.py is NOT updated yet, the lid in the body side is at (1.888, 0.825, 0.978)
# rear wheel boxes inside the tub (body.py): X 1.86..2.71, 0.50 < |Y| < 0.82, top at Z 0.90
# roll bar hoop (interior.py) at X 2.02 on the wheel boxes; short jump seats between its legs
# roof lining at Z = 1.90
