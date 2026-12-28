"""Porsche 911 SC (1983): floor of the luggage compartment behind the fuel tank, 801-05/7, 8, 9, 10.

Heights and contours are read off the factory's dimension sheet (refs/porsche911/drawings/floor_plan0_large.jpg, 4.574 mm per
pixel, its line 0 is 9 mm behind the front axle) [F], +-5 mm: a hump over the steering gear, above it a shelf that rises to
the rear by .22, between them the stowage box with a ribbed lid; behind the box the shelf becomes the toe board. The steering
shaft leaves the box through a trough at the rear left. The slanted edge of the lid stands 12 mm further forward than on the
sheet, so that the lid clears the shaft [E].
"""
import math
import numpy as np
from carkit import lib
from carkit.lib import Asm
from . import spec as C
from .panel import Sheet, region, grow, half, round_poly, poly_sdf, union

SLOPE = .220
X_STEP, X_WALL, X_TOE, X_BULK = .0125, .3065, .3660, .6120       # front edge of the shelf, wall of the footwell, toe board, bulkhead
INNER, UND = "paint_inner", "underseal"

_PAN = np.array([(-.030, .2725), (-.012, .300), (.008, .345), (.036, .374), (.062, .383), (.090, .385), (.119, .373), (.153, .328), (.176, .294), (.198, .264), (.212, .2535), (.230, .2505), (.330, .2505)])
_px = np.linspace(-.060, .330, 400)                         # smoothed below
_pz = np.interp(_px, _PAN[:, 0], _PAN[:, 1])
for _ in range(3):
    _k = np.ones(9) / 9
    _pz = np.convolve(np.pad(_pz, 4, mode="edge"), _k, "valid")


def pan(x):
    """Floor of the box: the hump over the steering gear and the flat part behind it."""
    return np.interp(x, _px, _pz)


def shelf0(x):
    """The shelf without its embossings; behind X_TOE it turns up, parallel to the intermediate steering shaft."""
    u = np.asarray(x) - X_TOE
    return .4328 + SLOPE * np.asarray(x) + .494 * (u + np.sqrt(u * u + .012 ** 2)) / 2


def wall_y(x):
    """Half width between the walls of the luggage compartment at the floor."""
    return np.interp(x, [-.64, -.40, 0, .30, .468, .620], [.392, .4085, .426, .428, .500, .575])


def heat_oval(P, grow=0.0):
    """Oval holes of the toe board under the heater control boxes, 126 x 76 in plan, long axis fore and aft [D floor plan, sheet 0]."""
    x, y, a, r = C.HEAT_OVAL
    return np.hypot(np.maximum(np.abs(P[:, 0] - x) - a, 0), np.abs(P[:, 1]) - y) - r - grow


def foot_y(x):
    """Half width of the footwell: behind the wheel it opens toward the sill (dotted line of the sheet)."""
    return np.interp(x, [X_WALL, .385, .430, .520, .600], [.424, .432, .540, .625, .640])


# contour of the lid's seat [F]: front edge 512, rear edge 300, the corner at the shaft cut
SEAT = round_poly([(.062, -.134), (.112, -.134), (.318, .096), (.318, .378), (.062, .378)], .036, 8)
OPEN = round_poly([(.089, -.106), (.112, -.106), (.264, .062), (.264, .350), (.089, .350)], .026, 8)
J1 = np.array(C.P_STEER_J1)
J2 = np.array(C.P_STEER_J2)


def shaft_dist(x, y):
    """Distance in plan from the line of the shaft, and the height of its axis there."""
    x, y = np.asarray(x, float), np.asarray(y, float)
    best, hz = np.full(np.broadcast(x, y).shape, 9.0), np.zeros(np.broadcast(x, y).shape)
    a0 = math.tan(math.radians(C.PINION_ANGLE))
    for p, q in ((np.array([.200, 0, J1[2] - (J1[0] - .200) * a0]), J1), (J1, J2)):
        d = (q - p)[:2]
        t = np.clip(((x - p[0]) * d[0] + (y - p[1]) * d[1]) / (d @ d), 0, 1)
        r = np.hypot(x - p[0] - t * d[0], y - p[1] - t * d[1])
        z = p[2] + t * (q[2] - p[2])
        hz = np.where(r < best, z, hz)
        best = np.minimum(best, r)
    return best, hz


# what passes through the shelf: vacuum nipple, lines 8 and 9, lever and support leg of the brake unit
Y_UNIT, X_UNIT = -.2880, .0990                               # axis of the brake unit; its x = 0 on the shelf [F]: photos 230-233 of one car and 235-237 of another, cameras solved
NIPPLE = (.2320, -.0850)
X_DROP, Y_DROP = X_WALL - .0048, (-.1115, -.1000)
OVERFLOW, OVERFLOW_OUT = (.2559, -.1440), (.2520, -.1700)     # pipe 604-00/8 through the shelf and out of the box [E]
_c = math.cos(math.atan(SLOPE))


HOOD_CABLE = (.4900, -.4650)                                 # grommet of the front lid's release cable, high up in the corner of the toe board [E]


def passages(P):
    x, y = P[:, 0], P[:, 1]
    d = [np.hypot(x - NIPPLE[0], y - NIPPLE[1]) - .0085, np.hypot(x - X_UNIT - .2780 * _c, y - Y_UNIT) - .0048]
    d.append(np.hypot(x - OVERFLOW[0], y - OVERFLOW[1]) - .0040)
    d += [np.hypot(x - X_DROP, y - v) - .0052 for v in Y_DROP]
    d.append(np.hypot((x - HOOD_CABLE[0]) / .82, y - HOOD_CABLE[1]) - .0056)
    d.append(np.maximum(np.abs(x - X_UNIT + .0120 * _c) - .0275, np.abs(y - Y_UNIT) - .0110))
    return np.min(d, 0)


def well_y(x):
    """Edge of the shelf over the tank well: straight across behind the tank, then round to the walls [F]."""
    return .3000 + .0950 * math.sin(math.acos(1 - min(max((X_STEP - x) / .1650, 0), 1)))


def step(u):
    u = np.clip(u, 0, 1)
    return u * u * (3 - 2 * u)


def shelf(x, y):
    x, y = np.broadcast_arrays(np.asarray(x, float), np.asarray(y, float))
    z = shelf0(x)
    d = poly_sdf(np.stack([x.ravel(), y.ravel()], 1), np.array(SEAT)).reshape(x.shape)
    z = z + .00225 * (1 + np.cos(math.pi * np.clip((d - .0078) / .0098, -1, 1))) - .0055 * step((.001 - d) / .005)
    r, h = shaft_dist(x, y)
    ch = h - .0310 + 1.7 * np.maximum(r - .024, 0)
    k = .006
    q = np.clip(.5 + .5 * (ch - z) / k, 0, 1)
    z = ch * (1 - q) + z * q - k * q * (1 - q)
    return z - .0013 * step((x - .375) / .01)                    # the walls' foot lies on top of it from here


def wall_top(y):
    """Upper edge of the wall between the box and the footwells: under the shelf, beside it under the floor of the luggage compartment."""
    y = np.asarray(y, float)
    return np.maximum(shelf(np.full(len(y), X_WALL), y) - .0016, np.interp(np.abs(y), [.3930, .3965, .4000, .4100, .4180, .4240], [.4800, .4930, .4996, .5080, .5172, .5242]))


def column_hole(P):
    """Passage of the steering column through the toe board and the bulkhead."""
    a = math.tan(math.radians(C.COLUMN_TILT))
    return np.where(P[:, 0] > .585, np.hypot(P[:, 1] - J2[1], (P[:, 2] - J2[2] - (P[:, 0] - J2[0]) * a)) - .034, 1.0)


def _field(xs, vs, W, f):
    X = np.repeat(xs[:, None], len(vs), 1)
    Y = vs[None] * W(xs)[:, None]
    G = np.stack([X, Y, f(X, Y)], -1)
    O = np.zeros_like(G)
    O[..., 2] = 1
    return Sheet.patch(G, O)


def build(a):
    """Panels of the shell: shelf with the toe board, floor of the box, walls."""
    # the bead round the seat of the box lid has flanks 3 mm wide: the net must be finer than that, or its corners come out as stairs
    xs = np.unique(np.concatenate([np.arange(X_STEP, .385, .0018), np.linspace(.385, X_BULK, 40)]))
    vs = np.linspace(-1, 1, 461)
    W = lambda x: np.where(x < X_WALL + .002, wall_y(x) - .0345, foot_y(x))                                   # noqa: E731
    sh = _field(xs, vs, W, shelf)
    mouth = lambda P: np.maximum(np.abs(P[:, 1]) - .0255, np.maximum(P[:, 0] - .2640, .2000 - P[:, 0]))          # noqa: E731
    sh = sh.without(union(region(OPEN, "XY"), mouth)).without(column_hole)
    sh = sh.without(heat_oval)                                  # outlets of the control boxes 813-00/18, 19 into the footwells
    sh = sh.without(air_shelf)                                  # air conditioning: 813-10/7 to 10, hose 38; drain of the blower
    sh.without(passages).solid("luggage_shelf", INNER, a, thick=.0011, flange=.0060, inner=UND, flange_if=lambda P: heat_oval(P) > .012)
    ys = np.linspace(-1, 1, 71)
    pn = _field(np.arange(X_STEP - .001, X_WALL + .001, .0045), ys, lambda x: np.full(len(x), .4250), lambda x, y: pan(x))
    t = np.array([math.cos(math.radians(C.PINION_ANGLE)), 0, math.sin(math.radians(C.PINION_ANGLE))])
    o = np.array([C.P_RACK[0], 0, C.P_RACK[1]])

    def hole(P):
        u = P - o
        k = u @ t
        return np.where(k > .06, np.linalg.norm(u - k[:, None] * t, axis=1) - .0455, 1.0)
    fuel = lambda P: np.minimum.reduce([np.hypot(P[:, 0] - x, P[:, 1] - y) for x, y in (*C.FUEL_FLOOR, C.VENT_FLOOR)]) - .0109       # noqa: E731
    pn.without(hole).without(lambda P: np.hypot(P[:, 0] - OVERFLOW_OUT[0], P[:, 1] - OVERFLOW_OUT[1]) - .0048).without(fuel).without(ac_floor).solid("steering_housing_panel", INNER, a, thick=.0011, flange=.0050, inner=UND)
    # wall between the box and the footwell, open into the tunnel for the lines
    y, k = np.linspace(-.4245, .4245, 119), np.linspace(0, 1, 26)
    top = wall_top(y)
    Z = .2140 + k[:, None] * (top - .2140)[None]
    G = np.stack([np.full_like(Z, X_WALL), np.repeat(y[None], len(k), 0), Z], -1)
    O = np.zeros_like(G)
    O[..., 0] = -1
    Sheet.patch(G, O).without(region(round_poly([(-.060, .2540), (.060, .2540), (.060, .3420), (-.060, .3420)], .018, 6), "YZ")).without(region(round_poly([(-.2460, .2980), (-.2090, .2980), (-.2090, .3440), (-.2460, .3440)], .016, 6), "YZ")).without(ac_wall).solid("footwell_front", INNER, a, thick=.0011, flange=.0050, inner=INNER)
    corners(a)
    # side walls: of the box over the hump, then of the footwell behind the wheel
    for sd, s in (("L", -1), ("R", 1)):
        for nm, x, w, lo in (("box", np.linspace(X_STEP, X_WALL, 60), lambda x: np.full(len(x), .4245), lambda x: pan(x) - .001), ("footwell", np.linspace(X_WALL, .600, 66), foot_y, lambda x: np.full(len(x), .2130))):
            zz = lo(x)[:, None] + np.linspace(0, 1, 16)[None] * (shelf0(x) - .0030 - lo(x))[:, None]
            G = np.stack([np.repeat(x[:, None], 16, 1), np.repeat((s * w(x))[:, None], 16, 1), zz], -1)
            O = np.zeros_like(G)
            O[..., 1] = -s
            Sheet.patch(G, O).solid(f"{nm}_side_{sd}", INNER, a, thick=.0011, flange=lambda P: np.where(P[:, 0] > .590, .0004, .0050), inner=UND)


def air_shelf(P, grow=0.0, flange=False):
    """Openings of the shelf for the air conditioning; flange - outline of the connecting piece under the shelf instead of the opening."""
    c = SLOPE_AIR
    u, v = (P[:, 0] - C.AIR_F[0]) / c, P[:, 1] - C.AIR_F[1]
    a, b = C.AIR_OPEN
    hole = lambda x, y, r: np.hypot((P[:, 0] - x) / c, P[:, 1] - y) - r - grow                       # noqa: E731
    D = [hole(*C.AIR_STEM), hole(*C.DRAIN_SHELF, C.DRAIN_R)]
    if flange:
        D += [np.hypot(u, v) - .0480 - grow]
    else:
        D += [((np.abs(u) / a) ** 2.4 + (np.abs(v) / b) ** 2.4) ** (1 / 2.4) * a - a - grow] + [np.hypot(u - p, v - q) - .0027 for p, q in C.AIR_SCREWS]
    return np.minimum.reduce(D)


SLOPE_AIR = .8190                                               # cosine of the shelf's slope there


def ac_wall(P, grow=0.0):
    y, z, r = C.AC_MOUTH
    m = np.array(C.AC_INLET)
    d = poly_sdf(P[:, 1:3], np.array(round_poly([tuple(q) for q in m], .0140, 6)))
    return np.minimum.reduce([np.hypot(P[:, 1] - y, P[:, 2] - z) - r - grow, np.hypot(P[:, 1] - C.DRAIN_WALL[0], (P[:, 2] - C.DRAIN_WALL[1]) / 1.25) - C.DRAIN_R - grow, d + .0165 - (grow and .0185)])


def ac_floor(P):
    return np.minimum.reduce([np.hypot(P[:, 0] - x, P[:, 1] - y) - r for x, y, r in ((*C.DRAIN_FLOOR, C.DRAIN_R), C.AC_NIPPLE, (*C.AC_SUCTION, C.AC_SLEEVE), (*C.AC_LIQUID, C.AC_SLEEVE))])


def corners(a):
    """Plates that close the box in front beside the tank well; the front brake lines pass through them."""
    y, k = np.linspace(.2960, .4245, 44), np.linspace(0, 1, 30)
    lo, hi = float(pan(X_STEP)) - .0010, float(shelf0(X_STEP)) - .0020
    for sd, s in (("L", -1), ("R", 1)):
        Z = np.repeat((lo + k * (hi - lo))[:, None], len(y), 1)
        G = np.stack([np.full_like(Z, X_STEP + .0016), np.repeat(s * y[None], len(k), 0), Z], -1)
        O = np.zeros_like(G)
        O[..., 0] = 1
        Sheet.patch(G, O).without(lambda P: np.hypot(np.abs(P[:, 1]) - .4040, P[:, 2] - .4082) - .0062).solid("box_corner_" + sd, INNER, a, thick=.0011, flange=.0020, inner=UND)


def screw(name, p, n, a, r=.0040, L=.0160):
    """Oval-head tapping screw B 4.2 x 16 with a cross slot."""
    from mathutils import Vector
    p, n = Vector(p), Vector(n).normalized()
    h = lib.lathe(name, [(0, -L), (.0008, -L), (.0021, -L + .003), (.0021, -.0016), (r, .0002), (r * .98, .0008), (r * .7, .0016), (0, .0021)], origin=tuple(p), axis=tuple(n), seg=24, mat="zinc", asm=a, smooth=40)
    u = n.orthogonal().normalized()
    v = n.cross(u)
    lib.boolean_cut(h, [lib.cyl("k", tuple(p + d * -.0026 + n * .0014), tuple(p + d * .0026 + n * .0014), .0006, seg=8) for d in (u, v)])


def lid():
    """801-05/8 ribbed lid of the stowage box, 10 its gasket, 9 four screws."""
    a = Asm("luggage_box_lid", "Luggage compartment cover", "body", out=(0, 0, 1))
    seat = region(SEAT, "XY")
    xs, ys = np.arange(.058, .3225, .0030), np.arange(-.138, .3825, .0030)

    def field(f):
        X, Y = np.meshgrid(xs, ys, indexing="ij")
        G = np.stack([X, Y, f(X, Y)], -1)
        O = np.zeros_like(G)
        O[..., 0], O[..., 2] = -SLOPE, 1
        return Sheet.patch(G, O)

    def top(x, y):
        d = poly_sdf(np.stack([x.ravel(), y.ravel()], 1), np.array(SEAT)).reshape(x.shape)
        z = shelf0(x) - .0021 - .0030 * step((-.0190 - d) / .006)
        rib = np.zeros_like(z)
        for c in np.arange(-.085, .345, .047):
            rib = np.maximum(rib, np.exp(-((y - c) / .0036) ** 2))
        return z + .0030 * rib * step((-.0300 - d) / .008)
    field(top).cut(grow(seat, -.0035)).solid("box_lid", INNER, a, thick=.0010, flange=.0010, inner=INNER)
    n = (-SLOPE, 0, 1)
    b = Asm("luggage_box_screws", "Cover screws", "body", parent=a, info={"Size": "B 4.2 x 16", "Quantity": "4"}, out=(0, 0, 1))
    for k, (x, y) in enumerate(((.0740, .3000), (.0740, -.0600), (.2985, .3000), (.2985, .1300))):
        screw(f"box_lid_screw{k}", (x, y, float(shelf0(x)) - .0019), n, b)
    g = Asm("luggage_box_gasket", "Cover gasket", "body", parent=a, out=(0, 0, 1))
    field(lambda x, y: shelf0(x) - .0033).cut(grow(seat, -.0042)).without(grow(seat, -.0245)).solid("box_lid_gasket", "rubber", g, thick=.0020, flange=.0001)
