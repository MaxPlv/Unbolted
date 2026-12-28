"""Porsche 911 SC (1983): inner structure of the unibody - floor pan with the tunnel, sills, luggage compartment, wheel
housings, engine compartment, door jambs, inner quarter panels. Catalogue sections 801-05, 801-10, 801-15, 801-20,
801-35. It is one welded shell, so everything goes into the "body_shell" assembly.

The shapes are read off the catalogue pictures 801-05/1, 7, 20, 801-10/14, 21, 801-20/7, 22 and the interior and
luggage compartment photos; heights that no source gives are estimates [E] tied to what must fit: tyres, tank D, seats.
"""
import math
import numpy as np
from mathutils import Vector
from carkit import lib
from . import skins as K
from . import surface as S
from . import kit as T
from . import stickers
from .body import SIDES, PAINT, INNER, HINGE, _st, door_line, flange_y, hexhead, jamb_depth, lip_frames, m_line, m_sheet
from . import bootfloor as B
from .panel import Sheet, bead, strip, edge_line, rect, region, grow, half, punch, round_poly
from . import spec as C
from .spec import WHEELBASE, Z_AXLE

UND = "underseal"


def lerp(q, x, y):
    return np.interp(q, x, y)


def smooth_line(pts, r, n=5):
    """open polyline with rounded inner corners, resampled."""
    from .trim import sec_
    return np.array(sec_([(p[0], p[1], r) if len(p) == 2 else p for p in pts], r, n), float)


def resamp(L, step):
    s = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(L, axis=0), axis=1))])
    q = np.unique(np.concatenate([np.linspace(0, s[-1], max(int(s[-1] / step), 2) + 1), s]))
    return np.stack([np.interp(q, s, L[:, k]) for k in range(L.shape[1])], 1)


# Stamping of the floor, seen from below on BaT-162 nos. 244 and 245 and from above on the factory's dimension sheet: the two pictures were fitted to the ribs of
# the sheet (3.5 px of 2048), what the dash hides on the sheet was read off them. A cell is pressed down, a rib stays up; the short ribs end 12 mm before the long one.
RIB_Y = (.1130, .2720, .2850, .3210, .3340)                  # cells begin beside the tunnel | end of the inner short ribs | long rib | end of the outer short ribs
RIBS = [(.671, .705, 0, .60, 0), (1.006, 1.097, 0, .60, 0), (1.358, 1.395, 0, .60, 0),                                      # across the whole half
        *[(x0, x1, 0, RIB_Y[1], 0) for x0, x1 in ((.508, .541), (.839, .875), (1.209, 1.248), (1.509, 1.546))],             # short ones from the tunnel
        *[(x0, x1, RIB_Y[4], .60, s) for x0, x1, s in ((.508, .541, -1), (.839, .875, 0), (1.209, 1.248, 0), (1.509, 1.546, 0))],         # and from the side; the first one only on the left
        *[(x0, x1, RIB_Y[2], RIB_Y[3], 0) for x0, x1 in ((.300, .659), (.717, 1.050), (1.050, 1.346), (1.407, 1.700))],     # along the car
        (.300, .4425, 0, .2640, -1),                                                                                        # seat of the pedal bracket [F no. 245: rear edge at .444; its outer end is hidden there, E]
        (.400, .659, .4150, .4500, 1)]                                                                                      # x from, to, |y| from, to, side (0 both): the last one stands only on the right
DISCS = [(.441, .160, 1)] + [(x, y, 0) for x in (.777, 1.155, 1.452) for y in (.1935, .4500)]                               # round pads 68 wide, pressed 5 deeper
DISC_R = .0340
RIM = [.335, .388, .479, .540, .600, .850, .925, 1.500, 1.555, 1.640], [.220, .295, .417, .500, .530, .532, .503, .503, .495, .400]        # outer edge of the cells


def floor_cells(x, y):
    """1 in a cell, 0 on a rib, 1.3 on a round pad; at the rear the outer corner is cut and the tunnel widens."""
    q = np.abs(y)
    f = lambda d: B.step(d / .010 + .5)                                                                                     # noqa: E731
    out = f(np.minimum(np.minimum(x - .372, 1.640 - x), q - RIB_Y[0] - np.interp(x, [1.395, 1.700], [0, .053])))
    s0, s1 = np.interp(x - .004, *RIM), np.interp(x + .004, *RIM)
    out = np.minimum(out, B.step((np.interp(x, *RIM) - q) / np.hypot(1, (s1 - s0) / .008) / .015 + .5))                     # true distance to the slanting edge
    for x0, x1, y0, y1, s in RIBS:
        u, v = np.abs(x - (x0 + x1) / 2) - (x1 - x0) / 2 + .008, np.abs(q - (y0 + y1) / 2) - (y1 - y0) / 2 + .008
        d = np.hypot(np.maximum(u, 0), np.maximum(v, 0)) + np.minimum(np.maximum(u, v), 0) - .008
        out = np.minimum(out, np.where((s == 0) | (y * s > 0), f(d), 1))
    for x0, y0, s in DISCS:
        out = out + .3 * f(DISC_R - np.hypot(x - x0, q - y0)) * ((s == 0) | (y * s > 0))
    return out


# rubber caps in the floor: six black ones 28 wide on the strips outside of the cells, nine small ones with a dimple along the tunnel [F the same pictures]
FLOOR_CAPS = [(x, s * y) for x, y in ((.880, .6000), (1.103, .5650), (1.600, .5550)) for s in (-1, 1)]
TUNNEL_CAPS = [(x, 0) for x in (.355, .459, .576, .742, .894, 1.121, 1.259, 1.417, 1.574)]


def floor_point(sh, x, y):
    """Point of the floor's or the tunnel panel's upper face over x, y and the normal there."""
    i = np.argsort(np.hypot(sh.V[:, 0] - x, sh.V[:, 1] - y))[:16]
    c = np.linalg.lstsq(np.c_[sh.V[i, :2] - [x, y], np.ones(len(i))], sh.V[i, 2], rcond=None)[0]
    n = np.array([-c[0], -c[1], 1.0])
    return np.array([x, y, c[2]]), n / np.linalg.norm(n)


# floor under the rear seats and the wall behind them, sections of the factory's dimension sheet (floor_plan0_rear.jpg, origin = axis of the
# cross tube) [D]: SEAT_C crest of the hump over the gearbox in the middle, SEAT_W through a seat bowl, SEAT_E outside of the bowls
SEAT_C = [(1.700, .395), (1.760, .4250), (1.850, .4641), (1.950, .5042), (2.020, .5322), (2.040, .5460), (2.061, .5690), (2.105, .5775), (2.215, .585)]
SEAT_E = [(1.700, .395), (1.760, .412), (1.840, .407), (1.930, .405), (2.001, .450), (2.022, .500), (2.050, .545), (2.095, .576), (2.215, .585)]
SEAT_FOOT = [1.74, 1.784, 1.820, 1.840, 1.900, 1.950, 2.000, 2.020, 2.033], [.076, .088, .110, .117, .128, .140, .157, .180, .220]      # x, |y| where the hump stands on the bowl [D, plan view]
SEAT_W = [(1.700, .395), (1.760, .408), (1.855, .360), (1.985, .352), (2.043, .395), (2.064, .481), (2.082, .540), (2.118, .574), (2.215, .585)]


def tun(x):
    """Top of the tunnel: falls from .3005 behind the toe board to .284 under the belts [D: dotted line of the side view]; in front it stands higher round the
    levers of the pedals [E]; level under the plate of the gear lever [E]."""
    return np.interp(x, [.306, .435, .480, .525, .560, .624, .634, .902, .914, .940, 1.370, 1.640], [.365, .362, .347, .314, .3003, .2992, .2972, .2972, .2949, .2940, .2845, .2790])


Z_HB = .2955                                                 # raised, level seat of the hand brake on the tunnel [D: place, E: height]


def cabin_sheet(flat=False):
    """Floor, tunnel, rear seat pan, back wall and parcel shelf as one sheet without openings; the carpets and seats stand on it too. flat: without the cells, for a carpet that
    lies on the ribs."""
    L = resamp(smooth_line([(B.X_WALL, .2125), (.740, .206), (1.100, .200), (1.560, .199), (1.640, .222), (1.700, .395), *SEAT_C[1:],
                            (2.234, .600), (2.234, .740), (2.290, .865), (2.330, .905), (2.560, .932), (2.612, .930)], .05, 6), .0085)
    q0, q1 = int(np.argmax(L[:, 0] > 1.655)), int(np.argmax(L[:, 0] > 2.075))                    # under the seats the rows stand at even distances: uneven ones ripple the bowls
    d = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(L[q0:q1 + 1], axis=0), axis=1))])
    e = np.linspace(0, d[-1], int(d[-1] / .0085) + 1)
    L = np.vstack([L[:q0], np.stack([np.interp(e, d, L[q0:q1 + 1, m]) for m in (0, 1)], 1), [p for k, p in enumerate(L[q1 + 1:]) if k % 2 == 0 or k == len(L) - q1 - 2]])
    # more rows where the cells begin and end and in front, where the floor widens and the net runs aslant: the flanks are 10 mm wide
    xk = np.concatenate([np.arange(.330, .530, .0024)] + [e + np.linspace(-.0075, .0075, 6) for q in RIBS for e in q[:2] if .53 < e < 1.60] + [np.arange(x - .0385, x + .0390, .0035) for x, _, _ in DISCS] + [np.arange(1.545, 1.650, .0024)])
    j = int(np.argmax(L[:, 0] > 1.652))
    xk = np.sort(np.concatenate([L[:j, 0], xk[(xk > L[0, 0]) & (xk < L[j - 1, 0])]]))
    xk = xk[np.concatenate([[True], np.diff(xk) > .0011])]
    L = np.vstack([np.stack([xk, np.interp(xk, L[:j, 0], L[:j, 1])], 1), L[j:]])
    # bowls of the two rear seats: how far the sheet moves from the line of the middle to the line through a bowl
    k = np.array([np.argmin(np.hypot(*(L - q).T)) for q in SEAT_C])
    d = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(L, axis=0), axis=1))])
    bowl, side = (np.stack([np.mean([np.interp(d + t, d[k], np.array(Q)[:, j] - np.array(SEAT_C)[:, j]) for t in np.linspace(-.022, .022, 23)], 0) for j in (0, 1)], 1) for Q in (SEAT_W, SEAT_E))
    y = np.unique(np.concatenate([np.linspace(0, .076, 11), np.linspace(.076, .520, 186), np.linspace(.520, .62, 14)]))
    y = np.concatenate([-y[:0:-1], y])
    G = np.zeros((len(L), len(y), 3))
    for i, (x, z) in enumerate(L):
        w = lerp(x, [B.X_WALL, .385, .430, .520, .600, 1.55, 1.697, 1.708, 2.0, 2.15, 2.28, 2.50, 2.56, 2.64], [.424, .432, .540, .625, .640, .640, .640, .5480, .5480, .590, .592, .535, .508, .470])
        if x > 1.80 and z < .728:
            w = min(w, .5445)                    # the longitudinal 801-20/22 stands here; the wheel housing's crown is at .712
        kn = min(.500, w - .035)                 # where the floor is narrow only the outermost lines crowd together: the ribs keep to straight lines of the net
        Y = np.sign(y) * np.interp(np.abs(y) / .62 * .64, [0, kn, .64], [0, kn, w]) if x < 1.697 else y / .62 * w
        # behind the tunnel the lines of the net follow the foot of the hump: across it a slanting edge came out in steps
        ft = float(np.mean(np.interp(x + np.linspace(-.022, .022, 9), *SEAT_FOOT)))
        fk = B.step((x - 1.640) / .060)
        kq = np.array([0, .060, .100, .115, .262, .420, .70])        # and ahead of it the flank of the cells beside the tunnel, which leans outwards
        k0 = kq + np.array([0, 0, 0, 1, 0, 0, 0]) * np.interp(x, [1.395, 1.700], [0, .053])
        Y = np.sign(Y) * np.interp(np.abs(Y), kq, k0 * (1 - fk) + np.interp(kq, [0, .060, .115, .420, .70], [0, ft - .038, ft + .014, .420, .70]) * fk)
        # tunnel: 190 wide, about 90 high over the floor [D]; ends in the slope of the seat pan
        top = float(tun(x))
        t = 1 - np.clip((np.abs(Y) - .076) / .022, 0, 1)
        t = t * t * (3 - 2 * t)
        Z = np.maximum(np.full(len(Y), z), z + (top - z) * t) if x < 1.8 and z < top + .05 else np.full(len(Y), z)
        # raised seat of the hand brake
        Z = Z + (Z_HB - top) * B.step((x - .9360) / .0150) * B.step((1.3410 - x) / .0150) * B.step((.0780 - np.abs(Y)) / .0100)
        # the floor is pressed into cells between ribs
        if x < 1.66:
            Z = Z + (.0170 * (1 - (0 if flat else floor_cells(np.full(len(Y), x), Y)))) * (1 - t) * np.clip((1.66 - x) / .05, 0, 1)
        # the hump stands steeply between the bowls of the two rear seats, which reach out to the longitudinals [D]
        b = B.step((np.abs(Y) - ft + .0110) / .0460 + .5)
        e = b * (1 - B.step((.468 - np.abs(Y)) / .025 + .5))
        b = b - e
        G[i] = np.stack([x + bowl[i, 0] * b + side[i, 0] * e, Y, Z + bowl[i, 1] * b + side[i, 1] * e - .0100 * B.step(np.abs(Y) / .140) * (1 - b - e) * np.clip((x - 1.72) / .05, 0, 1)], 1)
    out = np.zeros_like(G)
    out[..., 2] = 1
    out[L[:, 1] > .5, :, 0] = np.where(L[L[:, 1] > .5, 0] < 1, 1, -1)[:, None]
    return Sheet.patch(G, out)


def tunnel_panel():
    """The tunnel is a box: the floor pan closes it from below, lines enter under the toe board and leave ahead of the cross tube (photos 246, 249). The strip bulges
    downwards between straight ribs, which stand in line with those of the floor; behind the seats it is flatter (photos 244, 245)."""
    e = [q for q in ((.408, .443), (.508, .541), (.671, .705), (.839, .875), (1.006, 1.040), (1.209, 1.248), (1.358, 1.395), (1.509, 1.546))]
    xs = np.unique(np.round(np.concatenate([np.linspace(B.X_WALL + .002, 1.632, 200), *[v + np.linspace(-.006, .006, 6) for q in e for v in q], *[x + np.linspace(-.007, .007, 6) for x, _ in TUNNEL_CAPS]]), 4))
    xs, ys = xs[np.concatenate([[True], np.diff(xs) > .0009])], np.linspace(-.111, .111, 57)
    X, Y = np.meshgrid(xs, ys, indexing="ij")
    Z = np.interp(X, [B.X_WALL, .740, 1.100, 1.560, 1.640], [.2280, .2215, .2155, .2145, .2210])
    rib = np.max([(1 if q[0] < 1.5 else .5) * B.step((.5 * (q[1] - q[0]) - np.abs(X - .5 * (q[0] + q[1]))) / .010 + .5) for q in e], 0)      # the last one is low: the looms dip there under the cable of the hand brake
    deep = np.interp(X, [1.000, 1.100, 1.560, 1.610], [.0110, .0065, .0065, 0]) * B.step((X - .345) / .015)
    Z = Z - (.0030 + deep * np.clip(1 - (Y / .0740) ** 2, 0, 1)) * B.step((.0740 - np.abs(Y)) / .010 + .5) * (1 - rib) * (X < 1.625)
    O = np.zeros((*X.shape, 3))
    O[..., 2] = 1
    return Sheet.patch(np.stack([X, Y, Z], -1), O)


def cabin(a):
    """The stamped sheet of the floor (801-10/21, 801-20/18) with its openings, bulkhead 801-05/25."""
    sh = cabin_sheet()
    # openings on the factory's floor plan: the gear lever up to x .845, |y| < .033 (its front end is hidden there [E]); under the hand brake a raised seat x .936-1.341 with a
    # keyhole; in the tunnel's left wall the window behind the pedal bracket, for the clutch cable and the throttle rod [D, window F]
    top = lambda P: P[:, 2] > .262                                                                                # noqa: E731
    key = [(1.0700, -.012), (1.1300, -.012), (1.1700, -.0365), (1.2400, -.0365), (1.2400, .0365), (1.1700, .0365), (1.1300, .012), (1.0700, .012)]
    for q in (region(round_poly([(.7200, -.033), (.845, -.033), (.845, .033), (.7200, .033)], .012, 5), "XY", where=top), region(round_poly(key, .008, 4), "XY", where=top),
              region(round_poly([(.3300, .2400), (.4350, .2400), (.4350, .3530), (.3300, .3530)], .012, 5), "XZ", where=lambda P: (P[:, 1] < -.05) & (P[:, 1] > -.12) & (P[:, 0] > .32))):
        sh = sh.without(q)
    # opening over the coupling of the gear shift, closed by the lid 801-10/17; its edge is left plain, the pipes lie close under it
    lid = region(round_poly([(1.5920, -.0530), (1.6420, -.0530), (1.6420, .0380), (1.6160, .0400), (1.6080, .0560), (1.5920, .0560)], .006, 4), "XY", where=top)
    for x, y in FLOOR_CAPS:
        sh = sh.without(lambda P: np.where(P[:, 2] < .260, np.hypot(P[:, 0] - x, P[:, 1] - y), 1) - .0110)
    sh.without(lid).solid("floor_pan", INNER, a, thick=.0012, flange=.006, inner=UND, flange_if=lambda P: (lid(P) > .002) & (np.min([np.hypot(P[:, 0] - x, P[:, 1] - y) for x, y in FLOOR_CAPS], 0) > .0135))
    # bulkhead 801-05/25; ahead of it, under the cowl's edge, the rail that carries the brackets of the hood's hinges
    y, z = np.linspace(-.575, .575, 116), np.linspace(float(B.shelf0(B.X_BULK)) - .0020, .8800, 26)
    Z, Y = np.meshgrid(z, y, indexing="ij")
    O = np.zeros((*Z.shape, 3))
    O[..., 0] = -1
    Sheet.patch(np.stack([np.full_like(Y, B.X_BULK), Y, Z], -1), O).without(B.column_hole).without(region(round_poly([(.2370, .690), (.5370, .690), (.5370, .803), (.2370, .803)], .012, 5), "YZ")).without(region(round_poly([(-.1540, .682), (.2210, .682), (.2210, .764), (-.1540, .764)], .012, 5), "YZ")).without(lambda P: (np.hypot((P[:, 1] - C.AIR_LEFT[0]) / C.AIR_LEFT[2], (P[:, 2] - C.AIR_LEFT[1]) / C.AIR_LEFT[3]) - 1) * C.AIR_LEFT[3]).without(region(round_poly([(.0420, .8360), (.2310, .8360), (.2310, .9100), (.0420, .9100)], .012, 5), "YZ")).without(lambda P: np.maximum(.8715 - P[:, 2], .380 - np.abs(P[:, 1]))).solid("bulkhead", INNER, a, thick=.0012, flange=.006, inner=INNER)         # openings: glove box; radio and heater levers; notch for the air duct 813-00/24 [E]
    y = np.linspace(-.606, .606, 200)
    lo = np.full(len(y), .8320)
    Z = lo[None] + np.linspace(0, 1, 12)[:, None] * (.8600 - lo)[None]
    O = np.zeros((*Z.shape, 3))
    O[..., 0] = -1
    # it ends beside the hinges: between them the blower, the control boxes and the nozzles of the glass stand under the cowl [F BaT-162 nos. 230-232]
    rail = Sheet.patch(np.stack([np.full_like(Z, .4695), np.repeat(y[None], 12, 0), Z], -1), O).without(region(round_poly([(.4840, .80), (.5480, .80), (.5480, .90), (.4840, .90)], .002, 2), "YZ", sym=True))
    rail.without(lambda P: np.abs(P[:, 1]) - .4500).solid("cowl_rail", INNER, a, thick=.0025, flange=.0100, inner=INNER)
    sh = tunnel_panel()
    for x, y in TUNNEL_CAPS:
        sh = sh.without(lambda P: np.hypot(P[:, 0] - x, P[:, 1] - y) - .0050)
    sh.solid("tunnel_floor", INNER, a, thick=.0012, flange=.0005, inner=UND)


def sills(a):
    """Longitudinals 801-10/1 with the heater duct, front pillar 801-20/12."""
    for sd, s, _ in SIDES:
        # its upper outer edge is set back under the opening, whose lip with the door seal stands at .685
        sec, nar = (round_poly([(y, .1985), (.742, .1985), (.742, .3240), (.6830, .3240), (.6830, .340), (y, .340)], .0085, 6) for y in (.632, .655))        # behind x 1.72 the end of the rear torsion bar needs the room
        lib.loft("inner_sill_" + sd, [[(x, s * y, z) for y, z in (sec if x < 1.71 else nar)] for x in (.470, 1.000, 1.500, 1.700, 1.735, 1.875)], mat=INNER, asm=a)
        # recess ahead of the rear wheel housing, where the torsion bar's cover is bolted: its front wall, roof and inner cheek [E]
        path, y = np.array([(1.6985, 0), (1.6990, 1), (1.7030, .4540), (1.7160, .4600), (1.7600, .4605), (1.8300, .4610), (1.9000, .4620)]), np.concatenate([np.linspace(.5440, .6340, 10), np.linspace(.6360, .7370, 11)])
        X, Y = np.repeat(path[:, :1], len(y), 1), np.repeat(y[None], len(path), 0)
        Z = np.repeat(path[:, 1:], len(y), 1)
        Z[0], Z[1] = np.where(y < .635, .3860, .3370), .4400
        O = np.zeros((*X.shape, 3))
        O[:2, :, 0], O[2:, :, 2] = -1, 1
        m_sheet(Sheet.patch(np.stack([X, Y, Z], -1), O), s).solid("cover_recess_" + sd, INNER, a, thick=.0012, flange=.0005, inner=UND)
        lib.prism("cover_recess_cheek_" + sd, [(1.7000, .3860), (1.7700, .4170), (1.9000, .4080), (1.9000, .4620), (1.7160, .4600), (1.7000, .4500)], "XZ", *sorted((s * .5430, s * .5442)), mat=INNER, asm=a, bevel=0)
        sec = lib.rect2d(.412, .487, .600, .752, .014)
        post = lib.loft("hinge_pillar_" + sd, [[(x + e * (.487 - x) / .075, s * (y + d), z) for x, y in sec] for z, d, e in ((.330, 0, 0), (.600, 0, 0), (.740, -.008, 0), (.780, -.012, .023), (.838, -.052, .023))], mat=INNER, asm=a)
        T.safe_cut(post, [lib.cyl("cut_contact_" + sd, (.4400, s * .7120, .6070), (.4900, s * .7120, .6070), .0066, 24, 0)])        # seat of the door contact 903-05/42
        if s < 0:
            p, q = Vector(C.FUEL_CABLE[3]), Vector(C.FUEL_CABLE[4])
            T.safe_cut(post, [lib.cyl("cut_fuel_cable", tuple(p + (p - q) * .2), tuple(q + (q - p) * .2), .0052, 24, 0)])
        for k, z in enumerate((.735, .425)):
            # bolted half of the hinge: triangular plate with 3 bolts M8 over the shim 6, two eyes round the pin [F BaT-162 no. 164]
            tri = [(.7520, -.0400), (.7200, -.0400), (.6875, -.0130), (.6875, .0130), (.7200, .0400), (.7520, .0400)]
            hx, hy = HINGE
            for nm, t0, t1 in (("shim", 0, .0008), ("half", .0008, .0040)):
                T.pl(f"hinge_{nm}_{sd}{k}", tri, (.4872, 0, z), (0, s, 0), (0, 0, 1), t0, t1, n=(1, 0, 0), r=.007, mat=INNER if nm == "half" else "zinc", asm=a, bevel=.0004 if nm == "half" else 0)
            for u in (-1, 1):
                lib.ring(f"hinge_half_eye_{sd}{k}{u:+d}", (hx, s * hy, z + u * .0140), (hx, s * hy, z + u * .0310), .0092, .0052, seg=24, mat=INNER, asm=a)
                lib.box(f"hinge_half_arm_{sd}{k}{u:+d}", .4905, hx - .0040, s * (hy - .0070), s * (hy + .0020), z + min(u * .0145, u * .0305), z + max(u * .0145, u * .0305), mat=INNER, asm=a, bevel=.001)
            for i, (y, u) in enumerate(((.7230, -.0270), (.7230, .0270), (.7030, 0))):
                hexhead(f"hinge_shell_bolt_{sd}{k}{i}", (.4912, s * y, z + u), (1, 0, 0), .013, a, washer=.008, h=.0053)


CLAW = [(u * .94, v * .94) for u, v in [(0, .0215), (.0004, .0275), (.0030, .0325), (.0080, .0347), (.0200, .0340), (.0318, .0276), (.0388, .0170), (.0424, .0065), (.0430, -.0030), (.0430, -.0290), (.0400, -.0365), (.0340, -.0388), (.0280, -.0376), (.0082, -.0306), (.0030, -.0250), (.0020, -.0194),
        (.0053, -.0135), (.0118, -.0106), (.0160, -.0100), (.0205, -.0089), (.0245, -.0053), (.0260, 0), (.0245, .0053), (.0205, .0089), (.0160, .0102), (.0050, .0114), (.0012, .0138)]]                    # 38 x 69, bolts 50 apart, by the 28 mm label on the same photo [F BaT-165 no. 165]
CLAW_BOLTS = ((.0117, .0216), (.0315, -.0254))


def striker_frame(line, s):
    """Seat of the lock pin on the rear edge of the door opening: point on the wall, directions inboard, up along the edge, forward."""
    P, N, O = line
    i = int(np.argmin(np.abs(P[:, 2] - .622) + 9 * (P[:, 0] < 1.5)))
    p, n, o = P[i], N[i] / np.linalg.norm(N[i]), O[i]
    o = o - n * np.dot(o, n)
    o /= np.linalg.norm(o)
    t = np.cross(o, n)
    t *= np.sign(t[2])
    k = np.array([1, s, 1.0])
    return (p + o * .0030 - n * .0550) * k, -n * k, t * k, -o * k                                                  # height .62 and 55 inside the corner of the body: camera solutions of the open door and of the pillar [F BaT-165 no. 219, BaT-162 no. 170]


def striker(sd, s, line):
    """804-00/28, 29, 30: the C-shaped claw on the rear pillar, open to the outside, for the cam of the door lock [F BaT-165 no. 165, BaT-162 no. 170].
    Between its two plates white plastic lies in the upper finger and a brown block round the lower screw; the cam of the closed door turns between them round the pin of the lower finger."""
    a = lib.Asm(f"door_striker_{sd}", "Door lock striker", "body", info={"Fixed with": "2 screws M8"}, out=(-1, s * .3, 0))
    p0, ex, ey, ez = striker_frame(line, s)
    full = CLAW[:15] + [(-.0038, -.0188), (-.0038, .0188)]
    kw = dict(asm=a, n=tuple(ez))
    hs = [(u, v, .0042) for u, v in CLAW_BOLTS]
    pl = lambda nm, pts, h0, h1, mat, holes=hs, **k: T.pl(f"striker_{nm}_{sd}", pts, tuple(p0), tuple(ex), tuple(ey), h0, h1, mat=mat, holes=holes, **kw, **k)       # noqa: E731
    pl("pad", full, 0, .0018, "plastic_black", bevel=0)
    pl("base", full, .0018, .0040, "zinc_yellow")
    arc = [(.0150 + .0157 * math.cos(q), -.0003 + .0157 * math.sin(q)) for q in np.linspace(0, math.radians(112), 14)]
    inn = lambda P: [(u + (.0190 - u) * .03, v * .97) for u, v in P]                                                   # noqa: E731  a little behind the edge of the plate
    pl("spacer", inn(CLAW[1:9]) + [(.0392, -.0080), (.0312, -.0080)] + arc + [(.0012, .0150)], .0040, .0088, "plastic_white", holes=hs[:1], bevel=0)
    pl("block", [(.0266, -.0092), (.0392, -.0092)] + inn(CLAW[9:12]) + [(.0266, -.0345)], .0040, .0088, "bakelite", holes=hs[1:], bevel=0)
    pl("plate", CLAW, .0088, .0118, "zinc_yellow")
    at = lambda u, v, h: tuple(p0 + ex * u + ey * v + ez * h)                                                          # noqa: E731
    for j, (u, v) in enumerate(CLAW_BOLTS):                                                                            # countersunk heads, nearly flush
        T.allen(f"striker_screw_{sd}{j}", at(u, v, .0118), tuple(ez), .0066, a, mat="zinc_yellow", h=.0011, L=.022)
    lib.cyl(f"striker_pin_{sd}", at(.0120, -.0195, .0038), at(.0120, -.0195, .0122), .0030, seg=24, edge=.0003, mat="steel", asm=a)
    for j, (u, v) in enumerate(((.0291, .0144), (.0353, 0))):
        lib.cyl(f"striker_rivet_{sd}{j}", at(u, v, .0116), at(u, v, .0121), .0022, seg=20, edge=.0003, mat="zinc_yellow", asm=a)


DISH = (.7280, .7600, .0200, .0340, .0172)                   # stamped recess for the pull of the engine lid: middle, half axes, depth [F BaT-162 no. 167: over the striker; BaT-165 no. 165]
rect_dish = region([(1.680, .7200), (1.7360, .7200), (1.7360, .8000), (1.680, .8000)], "XZ")


def wall_plane(line, y, z, dy=.018, dz=.035):
    """Wall of the rear jamb near (y, z) as x = f(y, z), right side."""
    P, N, O = line
    Q = np.array([p + o * .0030 - n * v for p, n, o in zip(P, N, O) if p[0] > 1.60 and z - .06 < p[2] < z + .10 for v in np.linspace(.004, jamb_depth(p)[0] - .004, 9)])
    Q = Q[(np.abs(Q[:, 1] - y) < dy) & (np.abs(Q[:, 2] - z) < dz)]
    c = np.linalg.lstsq(np.stack([np.ones(len(Q)), Q[:, 1] - y, Q[:, 2] - z, (Q[:, 2] - z) ** 2], 1), Q[:, 0], rcond=None)[0]
    return lambda u, w: c[0] + c[1] * (u - y) + c[2] * (w - z) + c[3] * (w - z) ** 2


def lid_pull_recess(sd, s, line, jb, shell):
    """Recess in the lock pillar, stamped on both sides; on the left the pull of the engine lid sits in it [803-05/39..41; F BaT-162 no. 166, 167]."""
    y0, z0, a, b, dep = DISH
    f = wall_plane(line, y0, z0)
    P = lambda r, t, h=0.0: (f(y0 + a * r * math.cos(t), z0 + b * r * math.sin(t)) + dep * (1 - r ** 4) + h, s * (y0 + a * r * math.cos(t)), z0 + b * r * math.sin(t))        # noqa: E731
    ell = [(y0 + a * .985 * math.cos(t), z0 + b * .985 * math.sin(t)) for t in np.linspace(0, 2 * math.pi, 57)[:-1]]
    T.safe_cut(jb, [T.pl("dish_cut", [(s * u, w) for u, w in ell], (f(y0, z0), 0, 0), (0, 1, 0), (0, 0, 1), -.0060, .0120, n=(1, 0, 0), bevel=0)], keep=.5)
    T_ = np.linspace(0, 2 * math.pi, 57)
    G = np.array([[P(r, t) for t in T_] for r in (1.0, .985, .96, .92, .86, .78, .66, .5, .3, .012)])
    Sheet.patch(G, np.broadcast_to(np.array([-1.0, 0, 0]), G.shape)).solid("lid_pull_recess_" + sd, INNER, shell, thick=.0010, flange=.0005, inner=UND)
    if sd == "R":
        return
    c, n = Vector(P(.012, 0)), Vector((-1, 0, 0))
    h = lib.Asm("lid_release", "Engine lid release", "interior", info={"Where": "In the left door jamb, above the striker"}, out=(-1, -.2, 0))
    # rubber grommet 41 with a collar on both sides of the sheet, handle 40, cable 39
    lib.lathe("lid_release_grommet", [(.0050, -.0060), (.0085, -.0060), (.0085, -.0014), (.0070, -.0012), (.0070, .0002), (.0100, .0004), (.0104, .0030), (.0088, .0056), (.0050, .0062)], origin=tuple(c), axis=tuple(n), seg=36, closed=True, mat="rubber", asm=h)
    T.t_handle("lid_release", c + n * .0050, n, (0, 0, 1), h, stem=.0130)
    lib.tube("lid_release_cable", [tuple(c - n * .0010), tuple(c - n * .0300), (1.800, -.7340, .7560), (1.900, -.7480, .7600), (2.050, -.7480, .7850)], .0030, seg=12, fillet=.02, mat="plastic_black", asm=h)
    label(line, shell)


def label(line, shell):
    """"Vehicle Emission Control Information", black print and a black line round it on silver, between the recess and the striker of the driver's door [F BaT-165 no. 165]."""
    from .gauges import _flat, text_mesh
    import bmesh
    y0, z0, hw = .7420, .6820, .0140
    f = wall_plane(line, y0, z0, dz=.02)
    at = lambda u, v, h: (f(y0 + u, z0 + v) - h, -(y0 + u), z0 + v)                                                    # u runs outboard (to the right for the reader), h out of the wall          # noqa: E731
    G = np.array([[at(u, v, .0004) for u in np.linspace(-hw, hw, 5)] for v in np.linspace(-hw, hw, 9)])
    Sheet.patch(G, np.broadcast_to(np.array([-1.0, 0, 0]), G.shape)).solid("emission_label", "label_silver", shell, thick=.0003, flange=.0001)
    bm = bmesh.new()
    # the line runs round the text and leaves a gap for the number at the lower left
    rim = [np.array(round_poly(lib.rect2d(-r, r, -r, r), .0022, 8)) for r in (hw - .0008, hw - .00105)]
    for (a0, b0), (a1, b1) in zip(zip(*rim), zip(*[np.roll(r, -1, 0) for r in rim])):
        n = max(1, int(np.hypot(*(a1 - a0)) / .0005))
        for k in range(n):
            q = [u + (v - u) * t_ for u, v, t_ in ((a0, a1, k / n), (a0, a1, (k + 1) / n), (b0, b1, (k + 1) / n), (b0, b1, k / n))]
            if q[0][1] > -hw + .003 or not -.0112 < q[0][0] < .0006:
                bm.faces.new([bm.verts.new(at(*c, .00055)) for c in q])
    for txt, v, size, bold in (("Vehicle Emission Control", .0088, .0026, False), ("information", .0054, .0026, False), ("This vehicle conforms to", .0020, .0026, False), ("U.S.E.P.A. Regulations", -.0014, .0026, False),
                               ("CATALYST", -.0078, .0050, True), ("477 000 267", -.0131, .0024, False)):
        vs, fs = text_mesh(txt, bold)
        x0, x1 = min(p[0] for p in vs), max(p[0] for p in vs)
        k = min(size, (2 * hw - .0042) / (x1 - x0))
        left = -hw + (.0021 if v > -.0100 else .0028)
        q = [bm.verts.new(at(left + (p[0] - x0) * k + p[1] * k * .10, v + p[1] * k, .00055)) for p in vs]
        for t in fs:
            try:
                bm.faces.new([q[i] for i in t])
            except ValueError:
                pass
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    for fc in bm.faces:
        fc.normal_update()
        if fc.normal.x > 0:
            fc.normal_flip()
    _flat("emission_label_print", bm, "label_ink", shell)


def a_post(zs, off=0.0):
    """Rear face of the hinge pillar between the footwell side and the lip with the door seal (right side): grid of points, moved out by off."""
    P, N, O = door_line()
    E, U, M, _, _, _ = lip_frames((P, N, O))
    m = (P[:, 0] < .56) & (P[:, 2] > .3385) & (E[:, 0] < .66)
    e = E[m] + U[m] * .0007 - M[m] * .0018
    e = e[np.argsort(e[:, 2])]
    rows = []
    for z in zs:
        x, y = [float(np.interp(z, e[:, 2], e[:, i])) for i in (0, 1)]
        if x > .5700:                                       # higher up the lip runs away backwards, the pillar ends behind its flange
            x, y = .5700, float(flange_y(.5700, z)) - .0030
        q = np.array(T.smooth_path([(.6005, min(.6410, y), 0), (.5880, min(.6430, y), 0), (min(x + .0180, .5800), min(.6510, y - .0040), 0), (x + .0060, y - .0030, 0), (x, y - .0006, 0)], 6))[:, :2]
        d = np.gradient(q, axis=0)
        d /= np.linalg.norm(d, axis=1, keepdims=True)
        r = [(u + v[1] * off, w - v[0] * off, z) if v[1] > 0 else (u, w, z) for (u, w), v in zip(q, d)]
        top = float(_st((z - .64) / .02))                   # there it stays behind the flange with its cover
        rows.append([(u, w + (min(w, float(flange_y(u, z)) - .0034 + off) - w) * top, h) for u, w, h in r])
    return np.array(rows)


def finer(line, where, k):
    """The same line with k steps instead of one where where(P) is true."""
    m, out = where(line[0]), [[], [], []]
    for i in range(len(m)):
        j = (i + 1) % len(m)
        for f in (np.arange(k) / k if m[i] and m[j] else (0.0,)):
            for o, A in zip(out, line):
                o.append(A[i] * (1 - f) + A[j] * f)
    return tuple(np.array(o) for o in out)


def jambs(a):
    R = K.skin("R")
    line = door_line()
    # the wall of the opening and the lip that carries the door seal
    def prof(p, n, o):
        d, q, _, v = jamb_depth(p, o)
        q, e, t = max(q, 2e-5), min(.0220, d - .002), .0018
        # ledge pressed in the lock pillar: below z .566 its wall stands 4 mm further forward, until it runs out lower down [F BaT-162 no. 170, 172]
        w = .0030 - (.0040 * float((1 - _st((p[2] - .561) / .010)) * _st((p[2] - .420) / .090)) if p[0] > 1.45 else 0)
        return [(.0030, -.0012), (.0030, -.0090), (w, -.0170), (w, -e - t), (w + q, -e - t), (w + q, -d), (-.0125 - v, -d), (-.0125 - v, -d - t), (w + t + q, -d - t), (w + t + q, -e), (w + t, -e), (w + t, -.0170), (.0030 + t, -.0090), (.0030 + t, -.0012)]
    where = lambda P: (P[:, 0] > 1.45) & (P[:, 2] > .50) & (P[:, 2] < .60)                                         # noqa: E731
    fine = finer(line, where, 5)
    E, U, M, F, _, front = lip_frames(line)
    E, U, M, F, front = [finer((line[0], A), where, 5)[1] for A in (E, U, M, F, front[:, None] * 1.0)]
    S = []
    for p, n, o, c, u, m, f, w in zip(*fine, E, U, M, F, front[:, 0]):
        q = [p + o * a_ + n * b_ for a_, b_ in prof(p, n, o)]
        if w > .5:                                          # ahead of the diagonal run of the seal the wall ends in a wide flange
            d = min(float((p - f) @ n), jamb_depth(p, o)[0] + .02)
            k, g = max(jamb_depth(p, o)[1], 2e-5), min(.0220, d - .002)
            foot = lambda a_, b_: p + o * a_ - n * b_                                                              # noqa: E731,B023
            q[3:10] = [foot(.0030, g + .0018), foot(.0030 + k, g + .0018), f, c, c - m * .0018, f + o * .0018 - m * .0018, foot(.0048 + k, g)]
            q[10] = foot(.0048, g)
        S.append(q)
    for sd, s, _ in SIDES:
        jb = strip("door_jamb_" + sd, [[(v[0], v[1] * s, v[2]) for v in q] for q in S], INNER, a)
        striker(sd, s, line)
        lid_pull_recess(sd, s, line, jb, a)
        G = a_post(np.linspace(.3530, .8000, 60)) * [1, s, 1]
        Sheet.patch(G, np.broadcast_to(np.array([1.0, s, 0]), G.shape)).solid("pillar_inner_" + sd, INNER, a, thick=.0010, flange=.0005, inner=UND)
    # inner quarter panel 801-20/22 with the lock pillar
    keep = R.cut(half(0, 1.64)).cut(half(0, 2.420, -1)).cut(half(2, .345)).cut(lambda P: .47 - P[:, 1]).without(grow(K.door_all, .004)).without(grow(K.quarter, .006))
    keep = keep.without(lambda P: np.hypot(P[:, 0] - WHEELBASE, P[:, 2] - Z_AXLE) - .404).without(grow(K.rear_glass, .010))
    for q in (round_poly([(1.90, .74), (2.10, .77), (2.10, .84), (1.90, .84)], .03, 6), round_poly([(1.745, .60), (1.800, .62), (1.830, .80), (1.750, .80)], .02, 6)):
        keep = keep.without(region(q, "XZ"))
    for sd, s, _ in SIDES:
        m_sheet(keep.without(rect_dish).offset(-.042).flip(), s).solid("quarter_inner_" + sd, INNER, a, thick=.0010, flange=.012)


STOP = (-.6905, .4017)                                      # rubber stops 803-00/14 [F BaT-165 no. 236]


def nose_x(y):
    """Front wall of the luggage compartment in plan view, right behind the cover of the lock [F BaT-165 no. 236]."""
    y = np.abs(y)
    return -.6920 + .0120 * (y / .49) ** 2 + .0060 * np.maximum(0, (y - .29) / .11) ** 2


_LZ = {}


def hood_z(x, y):
    """Underside of the hood's inner frame over the nose (hood closed)."""
    from .hardware import under
    gx, gy = np.linspace(-.780, -.600, 19), np.linspace(0, .450, 19)
    if "z" not in _LZ:
        src = K.skin("B", True)
        _LZ["z"] = np.array([[under(src, u, v, .0172) for v in gy] for u in gx])
    i, j = np.clip((x - gx[0]) / (gx[1] - gx[0]), 0, 17.999), np.clip(abs(y) / (gy[1] - gy[0]), 0, 17.999)
    a, b, Z = int(i), int(j), _LZ["z"]
    u, v = i - a, j - b
    return float((Z[a, b] * (1 - v) + Z[a, b + 1] * v) * (1 - u) + (Z[a + 1, b] * (1 - v) + Z[a + 1, b + 1] * v) * u)


def ledge_z(x, y):
    return hood_z(x, y) - .0145


def ledge_lines():
    """Ledge under the front seal: its edge under the foot of the seal, the line behind the foot, the top of the wall."""
    if "l" in _LZ:
        return _LZ["l"]
    P, N, O = edge_line(K.skin("B").cut(grow(K.hood, .001)), step=.006)
    m = P[:, 0] < -.660
    P, N, O = P[m], N[m], O[m]
    k = np.argsort(np.arctan2(P[:, 1], -(P[:, 0] + .45)))
    P, N, O = P[k], N[k], O[k]
    for A in (N, O):                                        # soft turn in the corners
        for _ in range(4):
            A[1:-1] = A[1:-1] * .5 + (A[:-2] + A[2:]) * .25
        A /= np.linalg.norm(A, axis=1, keepdims=True)
    F0, F1 = P - O * .0030 - N * .0302, P - O * .0135 - N * .0302
    s = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))])
    s = np.abs(s - s[-1] / 2)
    e = np.interp(.400, np.abs(P[len(P) // 2:, 1]), s[len(P) // 2:])
    y = np.where(s < e, np.abs(P[:, 1]), .400 + .032 * np.clip((s - e) / (s.max() - e), 0, 1)) * np.sign(P[:, 1])
    R = np.array([(nose_x(v), v, ledge_z(nose_x(v), v)) for v in y])
    _LZ["l"] = F0, F1, R
    return _LZ["l"]


def ledge_grid():
    """Surface of the ledge: rows along the seal; columns from its edge under the seal (0, 1) to the top of the front wall (11)."""
    if "g" not in _LZ:
        F0, F1, R_ = ledge_lines()
        G = np.array([[f0, f1] + [np.array([*(f1[:2] + (r[:2] - f1[:2]) * u), 0]) for u in np.linspace(.12, 1, 10)] for f0, f1, r in zip(F0, F1, R_)])
        for j in range(2, 12):
            zz = np.array([ledge_z(x, y) for x, y in G[:, j, :2]])
            k = float(B.step((j - 1) / 3))
            G[:, j, 2] = zz * k + (1 - k) * (F1[:, 2] + (zz - F1[:, 2]) * .9)
        _LZ["g"] = G
    return _LZ["g"]


HOOK_HOLE = [(-.7330, .0505), (-.7330, .1110), (-.7080, .1110), (-.7080, .0505)]              # [F BaT-165 no. 236], in plan view
LATCH_HOLE = [(-.7245, -.0470), (-.7245, .0270), (-.6600, .0270), (-.6600, -.0470)]


def bowl_line(deg):
    """Crest of the wheel arch wall round the axle: radius, how far it stands out, width of its rounding."""
    th = np.radians(deg)
    R = np.where(deg < 25, .350 / np.cos(np.minimum(th, .5)), lerp(deg, [25, 40, 54, 65, 72, 84, 97, 140, 165, 180, 206], [.3862, .425, .464, .468, .441, .392, .380, .383, .378, .371, .371]))
    yc = lerp(deg, [-36, 12, 20, 30, 42, 52, 62, 130, 150, 165, 180, 206], [.768, .768, .770, .764, .690, .606, .573, .573, .592, .618, .614, .610])
    ker = np.hanning(15) / np.hanning(15).sum()
    R, yc = (np.convolve(np.pad(q, 7, "edge"), ker, "valid") for q in (R, yc))
    return R, yc, lerp(deg, [-20, 25, 60, 90, 206], [.075, .085, .150, .135, .120])


Y_ARCH = .4312                                                        # flat part of the wheel arch wall


def bowl_y(x, z):
    """|y| of the wheel arch wall at (x, z); far outside beyond its crest."""
    deg = np.linspace(-36, 206, 230)
    r, d = math.hypot(x, z - Z_AXLE), math.degrees(math.atan2(z - Z_AXLE, x))
    R, yc, w = (float(np.interp(d, deg, q)) for q in bowl_line(deg))
    if r > R:
        return 9.0
    return Y_ARCH + (yc - Y_ARCH) * (1 - math.cos(math.asin(min(max((r - R + w) / w, 0), 1))))


def soft_min(a, b, k):
    """The smaller of the two, the corner between them rounded over k."""
    if k < 1e-6:
        return min(a, b)
    h = min(max(.5 + .5 * (b - a) / k, 0), 1)
    return b + (a - b) * h - k * h * (1 - h)


POCKET = .4880                                                        # half width of the wall between the nose and the wheel arch [D, F]


def pocket(x):
    """Share of the pocket between the nose and the strut mount, 0 .. 1: ahead of the wheel arch and above it, where the fuse panel stands."""
    return float(B.step((x + .6760) / .050) * B.step((-.0450 - x) / .050))


def low_floor(x):
    """The same for the left foot of the wall: only beside the battery."""
    return float(B.step((x + .6760) / .050) * B.step((-.2700 - x) / .060))


PLUG, PLUG_N = (-.1083, .4890, .7101), (-.0121, -.9782, .2072)            # cap in the web ahead of the strut and its axis [F BaT-165 no. 406]


def luggage(a):
    """Luggage compartment 801-05/1, 7, 20: side walls with the fender flange, floor with the tank opening, nose panel."""
    H = S.row(2, 0, 3, 80)
    X = np.unique(np.concatenate([np.linspace(-.692, -.672, 5), np.linspace(-.600, -.555, 10), np.linspace(-.672, .468, 48), np.linspace(-.440, -.040, 101), np.linspace(.170, .310, 24), np.linspace(-.160, .0120, 58), np.linspace(-.060, .160, 45), [B.X_STEP - .0003, B.X_STEP], np.linspace(.468, B.X_BULK, 16)]))
    hy, hz = np.interp(X, H[:, 0], H[:, 1]), np.interp(X, H[:, 0], H[:, 2])
    lines, right = [], []
    tx, ty, tz = C.P_STRUT_TOP                                                                  # 985.6 apart [D]
    kx, ky = np.tan(np.radians(C.CASTER)), np.tan(np.radians(C.SAI))
    for x, y, z in zip(X, hy, hz):
        w = w0 = float(B.wall_y(x))
        # the floor carries the control arms' front clamps (face at .264 [D]); behind the tank it steps up to the shelf over the
        # steering gear, whose corners reach forward along the walls [F]. In front of the tank the floor is flat to a step at x -.588 [F BaT-162 no. 224]
        up = x > B.X_STEP - .0001
        fz = float(B.shelf0(x)) if up else lerp(x, *C.NOSE_FLOOR) if x < -.045 else float(B.pan(x))
        zl = float(B.shelf0(x)) + .0004 if x > -.148 else fz + .045
        ye = w - .0480 if up else w - .0400 if x < -.1480 else float(B.well_y(x))
        e = .034 - .045 * min(max((x - .470) / .012, 0), 1)
        # under the gutter a web 40-55 high, at its foot the shoulder falls towards the middle square to the strut; over the strut it is the
        # flat pad, behind it a hump climbs back to the gutter [F BaT-165 nos. 405, 406]
        near = float(B.step((.130 - abs(x - tx)) / .060))
        wb = .0110 * (1 - near) * float(B.step((x + .672) / .050))    # the bolts of the fender lie wholly on the web, 17 mm of it show beside the seal [F BaT-165 nos. 405, 406]
        yf, kf = max(y - .019 - wb + .0070 * near, w + .004), float(ky)
        pad = tz - kx * (x - tx) + ky * (yf - ty)
        sf, sr = float(B.step((x + .075) / .030)), float(B.step((x - .118) / .080))
        f = (z - lerp(x, [-.42, -.20], [.036, .067])) * (1 - sf) + (pad * (1 - sr) + (z - lerp(x, [.20, .46], [.045, .036])) * sr) * sf
        # behind the strut the wall goes back in a pocket: there the hinge of the hood swings in and the gas spring stands [F BaT-162 no. 162, BaT-165 no. 405]
        w2 = max(w, w + float(B.step((x - .185) / .110)) * (.5470 - w))
        zp = lerp(x, [.24, .30, .350], [.150, .105, .062])  # its foot stays above the wheel arch
        z1 = f - kf * (yf - w2)
        # rows of the wall: their heights run on without a step where the shelf begins, only the last twelve reach down to the floor there
        zb = max(float(B.shelf0(x)) + .0004, zl)
        Z = np.concatenate([np.linspace(z1 - .024, zb + .160, 34), np.linspace(zb + .160, zb + .044, 25)[1:], np.linspace(zb + .044, zl + .036, 13)[1:]])
        ramp = lambda v: soft_min(w2, w + (w2 - w) * (v - zl - .036) / (zp - .036), min(.020, .3 * (w2 - w)))                          # noqa: E731
        wall = [(max(w, ramp(v)), v) for v in Z]
        if w2 > w + .001:                                       # where the pocket reaches over the wheel it lies on the wheel arch wall
            wall = [(max(w, soft_min(u, bowl_y(x, v) - .0056, .014)), v) for u, v in wall]
        # ahead of the wheel the wall runs outside with the gutter: 402 at the nose, about 480 at the wheel arch [D floor plan, sheet 0]. On the left the
        # battery stands in this pocket [F BaT-162 nos. 223, 228], on the right the longitudinal shows as a shoulder beside the spare wheel [F no. 227]
        t = pocket(x)
        for s, rows in ((-1, lines), (1, right)):
            W, f_, q = w0, (w0 - .030, w0), wall
            if t > 0:
                wp = lambda v: max(w0, soft_min(w0 + t * (POCKET - w0), bowl_y(x, v) - .0056, min(.014, .3 * t * (POCKET - w0))))         # noqa: E731
                if s < 0 or x > -.148:
                    W, f_ = wp(zl + .035), (wp(zl) - .030, wp(zl))
                    q = [(wp(v), v) for v in Z]
                else:
                    sh_ = [(wp(v), v) for v in Z[0] + (Z[:58] - Z[0]) * (.452 - Z[0]) / (Z[57] - Z[0])]
                    u = sh_[-1][0]
                    c_ = min((u - w0) / .040, 1)                # where the shoulder runs out against the wheel arch its hollow does too
                    zs_ = [c_ * p + (1 - c_) * lerp(k, [0, 1], [.452, zl + .036]) for k, p in zip([0, .2, .5, .75, 1], [.452, .434, .438, .428, zl + .036])]
                    q = sh_ + [(lerp(k, [0, .2, .5, .75, 1], [u, u - .10 * (u - w0), w0 + .45 * (u - w0), w0 + .12 * (u - w0), w0]), lerp(k, [0, .2, .5, .75, 1], zs_)) for k in np.linspace(0, 1, 13)[1:]]
            top_ = [(y + e, z - .0225), (y - .016 - wb, z - .0235, .004), (yf, f, .008), (max(w2, q[0][0]) if t > 0 else w2, z1, .014)]
            if t > 0 and x > -.148:
                e_ = min(f_[0] - .010, float(B.well_y(x)))
                foot = [(W, zl + .035, .012), (f_[0], zl, .012), (e_, zl, .003), (e_ - .010, fz, .003), (0, fz)]
            elif t > 0 and s < 0:                                   # the battery's corner reaches down to its carrier plate: no longitudinal inside the wall here
                low = [(wp(fz + .030), fz + .030, .012), (wp(fz) - .008, fz + .010, .008), (wp(fz) - .020, fz + .001, .003), (wp(fz) - .030, fz, .003), (0, fz)]
                foot = [tuple(lerp(low_floor(x), [0, 1], [a_, b_]) for a_, b_ in zip(p, q_)) for p, q_ in zip([(W, zl + .035, .012), (f_[0], zl, .012), (f_[0] - .010, zl, .003), (f_[0] - .020, fz, .003), (0, fz)], low)]
            elif t > 0:
                foot = [(W, zl + .035, .012), (f_[0], zl, .012), (f_[0] - .010, zl, .003), (f_[0] - .020, fz, .003), (0, fz)]
            else:
                foot = [(w, zl + .035, .012), (w - .030, zl, .012), (ye, zl, .003), (ye - .010, fz, .003), (0, fz)]
            rows.append(smooth_line(top_ + [(u, v, .0040 if i > 57 else 0) for i, (u, v) in enumerate(q)] + foot, .02, 5))
    # every span between two points gets the same number of steps in all sections, not longer than 8 mm
    lines, right = np.array(lines), np.array(right)
    m = np.clip(np.ceil(np.maximum(*[np.linalg.norm(np.diff(q, axis=1), axis=2).max(0) for q in (lines, right)]) / .008), 1, 14).astype(int)
    q = np.concatenate([i + np.arange(k) / k for i, k in enumerate(m)] + [[len(m)]])
    G = []
    for x, L, R in zip(X, lines, right):
        l, r = (np.stack([np.interp(q, np.arange(len(L)), Q[:, k]) for k in (0, 1)], 1) for Q in (L, R))
        full = np.vstack([r, (l * [-1, 1])[-2::-1]])
        G.append(np.column_stack([np.full(len(full), x), full]))
    G = np.array(G)
    out = np.zeros_like(G)
    out[..., 1] = -np.sign(G[..., 1])
    out[..., 2] = 1
    sh = Sheet.patch(G, out)
    # opening for the fuel tank: wider in front, ahead of the auxiliary support (dimension sheet, photo 249) [F]
    sh = sh.without(region(round_poly([(-.495, -.165), (-.455, -.226), (-.390, -.268), (-.082, -.220), (-.050, -.175), (-.050, .175), (-.082, .220), (-.390, .268), (-.455, .226), (-.495, .165)], .035, 8), "XY",
                           where=lambda P: P[:, 2] < .40))
    top = lambda P: P[:, 2] > .69                                                               # noqa: E731
    sh = sh.without(lambda P: np.where(top(P), np.hypot(P[:, 0] - tx, np.abs(P[:, 1]) - ty) - .0364, 1.0))
    for hx, hy in C.STRUT_SCREWS:
        sh = sh.without(lambda P, hx=hx, hy=hy: np.where(top(P), np.hypot((P[:, 0] - tx - hx) / 1.35, np.abs(P[:, 1]) - ty - hy) - .0068, 1.0))
    # it ends at the nose panel; above it the wall and the gutter begin 20 mm further back
    sh = sh.without(lambda P: P[:, 0] - np.where(P[:, 2] < .36, nose_x(P[:, 1]) + .0018, -.672))
    # under the air baffle of the condenser 813-45/14 the floor is open; three holes for the bolts 3, the bosses are below it [S, F nos. 224, 249]
    low = lambda P: P[:, 2] < .34                                                               # noqa: E731
    sh = sh.without(region(round_poly(C.COND_DUCT, .012, 6), "XY", where=low))
    # small hole in the wall under each strut; behind the hump the opening for the hot air duct [F BaT-165 nos. 405, 406]
    side = lambda P: (P[:, 2] > .55) & (np.abs(P[:, 1]) < .560)                                 # noqa: E731
    sh = sh.without(region(round_poly([(.063, .585), (.077, .585), (.077, .603), (.063, .603)], .0065, 5), "XZ", where=side))
    sh = sh.without(region(round_poly([(.236, .690), (.288, .690), (.288, .752), (.236, .752)], .023, 6), "XZ", where=side))
    fo, fn = np.array(C.FILLER_HOLE), np.array(C.FILLER_HOLE_N)                                 # below it on the left the filler neck with its grommet 201-00/14
    sh = sh.without(lambda P: np.where((P[:, 1] < 0) & (np.abs((P - fo) @ fn) < .045), np.linalg.norm(P - fo - ((P - fo) @ fn)[:, None] * fn, axis=1), 1.0) - .0326)
    vx, _, vz = C.VENT_WALL                                                                     # vent hose 201-15/9 and the pipe piece between 6 and 7
    sh = sh.without(lambda P: np.where((P[:, 1] < -.52) & (P[:, 1] > -.56), np.hypot(P[:, 0] - vx, P[:, 2] - vz), 1.0) - .0115)
    sh = sh.without(lambda P: np.linalg.norm(P - np.array(C.VENT_PIPE), axis=1) - .0056)
    for gx, gz in C.WASH_GROMMETS:                                                              # washer hoses 904-10/15 behind the reservoir
        sh = sh.without(lambda P, gx=gx, gz=gz: np.where((P[:, 1] < -.44) & (P[:, 2] > .53), np.hypot(P[:, 0] - gx, P[:, 2] - gz), 1.0) - .0072)
    # hot air comes up from the sill into the corner behind the wheel arch; hose 813-00/41 is pushed through this hole [F BaT-162 nos. 231, 232]
    from .fuel_tank import duct, fine
    hp, hd = np.array(C.HOT_PORT), np.array(C.HOT_D)

    def hot(P):
        u = P * [1, 0, 1] + np.abs(P) * [0, 1, 0] - hp
        k = u @ hd
        return np.where(np.abs(k) < .060, np.linalg.norm(u - k[:, None] * hd, axis=1) - C.HOT_R - .0010, 1.0)
    # right side wall ahead of the strut: oval window, plug hole's neighbours of 3 mm, and the round hole in the flank under the strut [F BaT-162 no. 225, BaT-165 nos. 406, 423, 424]
    right = lambda P: (P[:, 1] > .44) & (P[:, 1] < .53)                                                            # noqa: E731
    c8, s8 = math.cos(math.radians(8)), math.sin(math.radians(8))
    oval = [(-.1820 + u * c8 - v * s8, .6870 + u * s8 + v * c8) for u, v in round_poly([(-.0200, -.0112), (.0200, -.0112), (.0200, .0112), (-.0200, .0112)], .0110, 8)]
    sh = sh.without(region(oval, "XZ", where=right))
    sh = punch(sh, [(-.3950, .6560, .003), (-.3180, .6640, .003), (-.2900, .6700, .003)], "XZ", right)                # smaller than the cells of the net: a plain cut left four-cornered shards
    sh = sh.without(lambda P: np.where((P[:, 1] > .40) & (P[:, 1] < .47), np.hypot(P[:, 0] - .0450, P[:, 2] - .6700), 1.0) - .0065)
    sh = sh.without(hot)
    # behind the step the shelf is a pressing of its own
    sh = sh.without(lambda P: np.maximum(np.abs(P[:, 1]) - B.wall_y(P[:, 0]) + .0365, B.X_STEP - P[:, 0]))
    pn = np.array(PLUG_N)
    sh = sh.without(lambda P: np.where(np.linalg.norm(np.column_stack([P[:, 0], np.abs(P[:, 1]), P[:, 2]]) - PLUG, axis=1) < .030,
                                       np.linalg.norm(np.cross(np.column_stack([P[:, 0], np.abs(P[:, 1]), P[:, 2]]) - PLUG, pn), axis=1), 1.0) - .0114)
    B.build(a)
    sh.solid("luggage_floor", INNER, a, thick=.0011, flange=.008, inner=UND, flange_if=lambda P: ((P[:, 0] < .312) | (P[:, 0] > .620) | (np.abs(P[:, 1]) > .56)) & ((P[:, 2] < .57) | (P[:, 2] > .64) | (np.abs(P[:, 0] - .070) > .012)) & ((P[:, 2] < .68) | (np.hypot(P[:, 0] - tx, np.abs(P[:, 1]) - ty) > .085)))
    for sd, s, _ in SIDES:                                                       # round cap let into the web ahead of the strut, OD 24, dished; place from a camera fitted to the strut's bolts [F BaT-165 no. 406]
        lib.lathe("shoulder_plug_" + sd, [(0, -.0046), (.0060, -.0042), (.0090, -.0030), (.0104, -.0008), (.0110, .0006), (.0121, .0005), (.0119, .0014), (.0102, .0014), (.0094, -.0004), (.0082, -.0018), (.0056, -.0029), (0, -.0033)],
                  origin=(PLUG[0], s * PLUG[1], PLUG[2]), axis=(PLUG_N[0], s * PLUG_N[1], PLUG_N[2]), seg=40, mat=INNER, asm=a)
    stickers.vin_patch(a)
    for sd, s, _ in SIDES:                                                       # end of the duct that comes up through the pillar from the tube in the sill [E]
        K_ = [hp + hd * .0010, hp + hd * .0140, (.4270, .5480, .5820), (.4310, .5780, .5510), (.4370, .6040, .5150), (.4440, .6240, .4780)]
        ob = duct(f"hot_duct_{sd}", [(x, s * y, z) for x, y, z in fine([tuple(q) for q in K_], .006, 6)], C.HOT_R + .0008, C.HOT_R - .0004, a, INNER, seg=48)
        for v in ob.data.vertices:                                                # its end follows the slope of the floor
            q = np.array([v.co.x, abs(v.co.y), v.co.z]) - hp
            k = float(q @ hd)
            if k < .0300:
                h = float(C.hot_floor(q[0], float(q @ np.array([0, -.70711, -.70711])))) + .0010
                w = hp + q - k * hd + hd * (h + (k - .0010) * (.0300 - h) / .0290)
                v.co = (w[0], s * w[1], w[2])
    # welded bracket for the clamp of the oil cooling coil on the right wall [E: the clamp is on the photo, its bracket is not]
    Qb = [(.4216, .4180), (.4216, .3842), (.5290, .3842), (.5290, .3420), (.5308, .3420), (.5308, .3860), (.4234, .3860), (.4234, .4180)]
    br = lib.prism("coil_bracket", Qb, "YZ", -.3750, -.3450, mat=UND, asm=a, bevel=.0004)
    T.safe_cut(br, [lib.cyl("cut_cb", (-.3600, .5200, .3605), (-.3600, .5400, .3605), .0045, seg=20)])
    T.nut("coil_bracket_nut", (-.3600, .5291, .3605), (0, -1, 0), .013, a, mat=UND, h=.0062, bore=.0041)
    T.nut("oil_clamp_nut", (.2700, .5804, .8318), (-.142, 0, -1), .010, a, mat=UND, h=.0052, bore=.0031)         # welded nut of the oil pipe clamp 104-05/26 [E]
    for i, (x, y) in enumerate(C.COND_BOLTS):                                    # threaded bosses for the front condenser [E: only the bolts are in the table]
        zf = float(np.interp(x, *C.NOSE_FLOOR)) - .0011
        lib.ring(f"cond_boss{i}", (x, y, C.Z_COND_LUG), (x, y, zf), .0065, .0026, seg=28, mat=UND, asm=a, bevel=.0004)
    for sd, s, _ in SIDES:                                                       # foot of the front clamp bolt of the control arm, from its plate up to the floor [E]
        x, y, z = C.P_ARM_MOUNT[0] - C.ARM_MOUNT_2, C.P_ARM_MOUNT[1], C.P_ARM_MOUNT[2] + .0083
        zf = float(np.interp(x - .022, *C.NOSE_FLOOR)) - .0009
        lib.loft("arm_mount_foot_" + sd, [[(p, s * q, z) for p, q in lib.rect2d(x - .020, x + .020, y - .034, y + .034, .008)],
                                          [(min(p, -.5895), s * q, zf) for p, q in lib.rect2d(x - .026, x + .020, y - .042, y + .042, .008)]], mat=INNER, asm=a)
    # spare wheel well rim and nose panel with its slots: four at equal distances in the figure 801-05/20; on a car with air conditioning the left one gives way to the
    # rectangular opening for the condenser's blower [S; the opening: owner of a 1984 car, Pelican 75348; which slot it replaces is an assumption]
    y, t = np.linspace(-.490, .490, 80), np.linspace(0, 1, 20)
    T_, Y = np.meshgrid(t, y, indexing="ij")
    zt = np.array([ledge_z(nose_x(v), min(abs(v), .432)) for v in y]) - .0006
    G = np.stack([nose_x(Y), Y, .2990 + (zt[None] - .2990) * T_], -1)
    out = np.zeros_like(G)
    out[..., 0] = -1
    nose = Sheet.patch(G, out)
    for y in (-.0625, .0625, .1875):
        nose = nose.without(region(round_poly([(y - .0285, .342), (y + .0285, .342), (y + .0285, .452), (y - .0285, .452)], .010, 5), "YZ"))
    (u, v), (p, q) = C.COND_MOUTH, (.0322, .0157)
    nose = nose.without(region(round_poly([(u - p, v - q), (u + p, v - q), (u + p, v + q), (u - p, v + q)], .005, 5), "YZ"))
    nose = nose.without(lambda P: np.hypot(P[:, 1], P[:, 2] - C.Z_COND_STRAP) - .0045)         # bolt of the bar 813-45/11
    # the bumper supports pass beside the luggage compartment
    nose = nose.without(lambda P: np.hypot(np.abs(P[:, 1]) - C.Y_ABSORBER, P[:, 2] - .456) - .0365)
    # gap for the lock: the striker of the hood comes down through the ledge into the slot of the lower part 803-00/19
    nose = nose.without(region(round_poly([(-.0470, .5080), (.0270, .5080), (.0270, .6500), (-.0470, .6500)], .004, 3), "YZ"))
    nose.solid("nose_panel", PAINT, a, thick=.0011, flange=.010, inner=INNER, flange_if=lambda P: P[:, 2] < .500)
    # ledge from the wall to the seal, parallel to the closed hood [F BaT-165 nos. 236, 238]
    G = ledge_grid()
    G = np.concatenate([G, G[:, 11:] + [.0014, 0, -.0110]], axis=1)
    out = np.zeros_like(G)
    out[..., 0], out[..., 2] = -.45, .89
    led = Sheet.patch(G, out)
    for q in (HOOK_HOLE, LATCH_HOLE):
        led = led.without(region(round_poly(q, .003, 3), "XY"))
    for s in (-1, 1):
        led = led.without(lambda P, s=s: np.hypot(P[:, 0] - STOP[0], P[:, 1] - s * STOP[1]) - .0070)
    led.solid("nose_ledge", INNER, a, thick=.0011, flange=.0005, inner=INNER)
    # brackets of the bumper supports (911 501 149/150), welded to the inner fender
    for sd, s, _ in SIDES:
        lib.box("absorber_bracket_f_" + sd, -.592, -.488, min(s * .4900, s * .5730), max(s * .4900, s * .5730), .4125, .4205, mat=INNER, asm=a, bevel=.002)
        lib.box("absorber_bracket_r_" + sd, 2.984, 3.036, min(s * .4578, s * .546), max(s * .4578, s * .546), .4300 + .0580, .4300 + .0620, mat=INNER, asm=a, bevel=.0015)


def axle_mounts(a):
    """Points that carry the axles: 801-10/27..30 (front), the cross tube 501-00/1 with the ears of the trailing arms,
    longitudinals 801-10/1 over the half shafts, shock absorber brackets 801-20/24."""
    for sd, s, _ in SIDES:
        x, y, z = C.P_ARM_MOUNT
        lib.box("arm_mount_plate_" + sd, x - C.ARM_MOUNT_2 - .022, x + .036, s * (y - .046), s * (y + .046), z, z + .0085, mat=INNER, asm=a, bevel=.002)
        x, y, z = C.P_XMEMBER
        r0, r1 = lib.rect2d(x - .038, x + .024, y - .040, y + .040, .010), lib.rect2d(x - .032, x + .022, y - .034, y + .034, .010)
        lib.loft("axle_mounting_" + sd, [[(u, s * v, h) for u, v in q] for q, h in ((r1, z), (r1, z + .012), (r0, .2850))], mat=INNER, asm=a)
        # ears of the trailing arm's pivot, welded to the cross tube
        (tx, _, tz), (px, py, pz) = C.P_TORSION_R, C.P_ARM_PIVOT
        # two ears and a web between them, turned with the pivot bolt; the web carries the threaded tube P1/P2 for the gearbox mount [D]
        cw, sw = math.cos(C.ARM_SKEW), math.sin(C.ARM_SKEW)
        O, et, ea = np.array((px, s * py, pz)), (cw, s * sw, 0), (-sw, s * cw, 0)
        for k, u in enumerate((-.0340, .0285)):
            q = [((tx - px + .0335 * math.cos(t) + (u + .00275) * sw) / cw, tz - pz + .0335 * math.sin(t)) for t in np.radians(np.linspace(54, -73, 14))]
            q += [(-.0500, -.0396)] + lib.arc2d(-.0020, -.0061, .0335, -90, 90, 20) + [(-.0450, .0274)]
            T.pl(f"pivot_ear_{sd}{k}", q, tuple(O), et, (0, 0, 1), u, u + .0055, holes=[(0, 0, .0073)], n=ea, mat=INNER, asm=a, bevel=.001)
        T.pl("pivot_web_" + sd, lib.rect2d(-.0290, .0290, -.0330, .0260, .003), tuple(O), ea, (0, 0, 1), -.0430, -.0400, n=et, mat=INNER, asm=a, bevel=.0004)
        gx, gy, gz = C.P_GEARBOX_MOUNT
        lib.ring("gearbox_mount_tube_" + sd, (gx, s * gy, gz), (gx, s * gy, .3595), .0105, .0054, seg=32, mat=INNER, asm=a, bevel=.0004)
        # longitudinal over the half shaft: box section behind the wheel housing's wall
        X = np.array([1.826, 1.880, 1.974, 2.050, 2.085, 2.112, 2.155, 2.250, 2.400, 2.500, 2.540, 2.690])
        zl = lerp(X, *zip(*LONG_EDGE)) + .0015
        zh = [z + .060 if x < 2.06 or x > 2.52 else lerp(x, [2.085, 2.112, 2.215], [.553, .5700, .5825]) for x, z in zip(X, zl)]       # its top carries the ledge behind the rear seats [D]
        m = lib.loft("longitudinal_r_" + sd, [[(x, s * u, w) for u, w in lib.rect2d(.480, .5435, z, h, .010)] for x, z, h in zip(X, zl, zh)], mat=INNER, asm=a)
        # end of the hot air duct 801-10/13 in the longitudinal: collar and flange for the heater control box 202-20/1 [D: middle 343 behind the cross tube, 190 above it, dia 75]
        c, d = np.array([C.P_HEATER[0], s * C.P_HEATER[1], C.P_HEATER[2]]), np.array([C.HEATER_D[0], s * C.HEATER_D[1], C.HEATER_D[2]])
        at = lambda q: tuple(c + d * q)                                                                                               # noqa: E731
        T.safe_cut(m, [lib.cyl("cut", at(-.0950), at(.0200), .0362, seg=48)])
        lib.ring("heater_port_" + sd, at(-.0900), at(-.0030), .0360, .0345, seg=56, mat=INNER, asm=a)
        u, v, _ = T.basis(tuple(d), (0, 0, 1))
        u = u if u.x > 0 else -u
        T.pl("heater_port_flange_" + sd, lib.fillet2d(C.HEATER_FLANGE, .012), tuple(c), u, v, -.0030, 0, holes=[(0, 0, .0346)] + [(p, q, .0032) for p, q in C.HEATER_STUDS], n=tuple(d), mat=INNER, asm=a)
        # upper bracket of the shock absorber, 801-20/24
        x, y, z = C.P_SHOCK_TOP
        pl = lib.prism("shock_bracket_" + sd, lib.fillet2d([(x - .046, s * (y - .040)), (x + .040, s * (y - .040)), (x + .052, s * .5440), (x - .046, s * .5440)], .012, 5), "XY", z - .0030, z,
                       holes=[lib.circle2d(x, s * y, .0135, 24)], mat=INNER, asm=a, bevel=.0008)
        # threaded plates for the cover of the spring plate: four bolts M10
        for u, w in C.COVER_BOLTS:
            lib.ring(f"cover_nut_{sd}{u:+.2f}{w:+.2f}", (tx + u, s * .5320, tz + w), (tx + u, s * (.5451 if u < 0 and w < 0 else .5438), tz + w), .0085, .0052, seg=20, mat=INNER, asm=a)
    x, y, z = C.P_TORSION_R
    # dented behind the middle to make room for the gearbox's front cover [D, plan view]
    pipe = lambda r, lim, w: [[(x + min(r * math.cos(q), l), y, z + r * math.sin(q)) for q in np.linspace(0, 2 * math.pi, 57)[:-1]] for y, l in ((-w, r), (-.0340, r), (-.0230, lim), (.0230, lim), (.0340, r), (w, r))]      # noqa: E731
    T.safe_cut(lib.loft("cross_tube", pipe(.0340, .0265, .5450), mat=INNER, asm=a), [lib.loft("cut", pipe(.0308, .0233, .5470))], keep=.02)
    shock_member(a)
    x, y, z = C.P_TORSION_R
    lib.boolean_cut(lib.ring("cross_tube_anchor", (x, -.024, z), (x, .024, z), .0306, .0136, seg=40, mat="steel_dark", asm=a), [lib.box("cut", x + .0231, x + .05, -.03, .03, z - .05, z + .05)])


# 801-15/10 cross member for the suspension struts, heights over |y| of the welded edge along its rear: a flange 20 mm high, arched over the gearbox bell [D: small rear section of the floor plan]
MEMBER_LOW = [(0, .6020), (.0590, .6017), (.0840, .5990), (.1100, .5975), (.1350, .5945), (.1860, .5857), (.2120, .5800), (.2370, .5723), (.2880, .5564), (.3390, .5366), (.3650, .5245), (.3900, .5115), (.4160, .4990), (.4410, .4856), (.4590, .4745), (.4797, .4700)]
MEMBER_UP = [(0, .6215), (.0590, .6214), (.0840, .6200), (.1100, .6176), (.1350, .6138), (.1860, .6065), (.2120, .6010), (.2370, .5940), (.2880, .5790), (.3390, .5600), (.3650, .5475), (.3900, .5330), (.4160, .5190), (.4410, .5060), (.4655, .4900), (.4797, .4835)]
MEMBER_XR = [(0, 2.3620), (.2000, 2.3620), (.3020, 2.3780), (.3540, 2.3850), (.4050, 2.3910), (.4370, 2.4000), (.4655, 2.4180), (.4797, 2.4420)]      # the same edge in the plan view [D]


def shock_member(a):
    """Hollow beam between the longitudinals; the shock absorbers enter it from below, its legs stand against the longitudinals [D, S 801-15]."""
    x, y, z = C.P_SHOCK_TOP
    zt = z - .0032
    def ring(v, e, leg):                                                                                  # noqa: E306
        w = abs(v)
        if leg:                                             # beside the longitudinal: down to the arched edge
            zb, xf, xr = float(lerp(w, *zip(*MEMBER_UP))), float(lerp(w, [0, .4000, .4797], [2.2430, 2.2430, 2.2700])), float(lerp(w, *zip(*MEMBER_XR)))
        else:                                               # on top of it
            zb, xf, xr = .5812, 2.2577, 2.3917             # its walls go on in the planes of the leg's
        xt = float(lerp(w, [0, .20, .30, .46, .55], [2.3200, 2.3200, 2.3400, 2.3500, 2.3600]))
        return [(xf + e, v, zb + e), (xr - e * 1.2, v, zb + e), (xt - e * 1.2, v, zt - e), (2.2480 + e, v, zt - e)]
    def hat(e):                                                                                           # noqa: E306
        c = .4797 - e
        h = [ring(v, e, True) for v in np.linspace(0, c, 49)] + [ring(v, e, False) for v in (c + .0002, .5435 - e)]
        return [[(p, -q, r) for p, q, r in k] for k in h[:0:-1]] + h
    cut = [lib.loft("cut", hat(.0016))]
    lo, hi = Vector(C.P_SHOCK_LOW), Vector(C.P_SHOCK_TOP)
    for s in (-1, 1):
        at = lambda h: lo.lerp(hi, (h - lo.z) / (hi.z - lo.z))                                              # noqa: E731
        p, q = at(.4300), at(.6380)
        cut += [lib.cyl("cut", (p.x, s * p.y, p.z), (q.x, s * q.y, q.z), .0400, seg=48), lib.cyl("cut", (x, s * y, zt - .010), (x, s * y, zt + .010), .0240, seg=32)]
    cut.append(lib.cyl("cut", (2.3870, -.3000, .6065), (2.3430, -.3042, .5625), .0125, seg=32))      # passage of the hose to the brake servo [E]
    cut += [lib.cyl("cut", (x_, y_, .5500), (x_, y_, .6850), .0110, seg=32) for x_, y_ in C.FUEL_PASS]       # fuel lines 201-05/1, 3 [E]
    cut.append(lib.cyl("cut", (*C.VENT_PASS, .5500), (*C.VENT_PASS, .6850), .0125, seg=32))                 # hose 201-15/21 [E]
    T.safe_cut(lib.loft("shock_cross_member", hat(0), mat=INNER, asm=a), cut, keep=.02)
    Y = np.concatenate([-np.linspace(.4785, 0, 49)[:-1], np.linspace(0, .4785, 49)])
    f = lambda v, t: float(lerp(abs(v), *zip(*t)))                                                          # noqa: E731
    lib.loft("shock_cross_flange", [[(f(v, MEMBER_XR) + d, v, w) for d, w in ((.0001, f(v, MEMBER_LOW)), (.0013, f(v, MEMBER_LOW)), (.0013, f(v, MEMBER_UP) + .0080), (.0001, f(v, MEMBER_UP) + .0080))] for v in Y], mat=INNER, asm=a)


def front_seal(a):
    """Rubber lip between the body and the arched rails of the front cover plates: 801-15/8 across the car, the front ends of 7 along the longitudinals."""
    n = 60
    rail = T.smooth_path([(x, y, 0) for x, y in C.FRONT_RAIL], 12)
    rail = np.array([(p[0], p[1]) for p in rail])
    t = np.gradient(rail, axis=0)
    t /= np.linalg.norm(t, axis=1)[:, None]
    rail = rail + np.stack([t[:, 1], -t[:, 0]], 1) * .0070                                                 # on the rail, 7 mm inside its edge
    rail = np.array([C.to_car((x, y, float(lerp(y, *zip(*C.FRONT_RAIL_Z))))) for x, y in rail])
    s = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(rail[:, :2], axis=0), axis=1))])
    on = lambda x0: float(np.interp(x0, rail[len(rail) // 3:, 0], s[len(s) // 3:]))                         # noqa: E731
    def at(q):                                                                                            # noqa: E306
        return np.array([np.interp(q, s, rail[:, k]) for k in range(3)])
    def sec(A, R, slot):                                    # A on the edge of the sheet, R on the rail
        e = np.array((R[0] - A[0], R[1] - A[1]))
        w = float(np.hypot(*e))
        e, h = e / w, A[2] - R[2]
        q = [(-.0034, .0100), (-.0009, .0100), (-.0009, .0100 - slot), (.0009, .0100 - slot), (.0009, .0100), (.0034, .0100), (.0040, .0010), (w * .55, -h * .42 + .0022), (w, -h + .0030), (w, -h + .0008), (w * .55, -h * .42), (.0010, -.0034), (-.0030, -.0024)]
        return [(A[0] + e[0] * u, A[1] + e[1] * u, A[2] + v) for u, v in q]
    f = lambda v, tb: float(lerp(abs(v), *zip(*tb)))                                                        # noqa: E731
    q1 = on(2.4620)
    G = []
    for k in np.linspace(0, 1, n):
        y = .4760 * k
        G.append(sec((f(y, MEMBER_XR) + .0007, y, f(y, MEMBER_LOW)), at(q1 * k), .0100))
    m = [[(x, -y, z) for x, y, z in r] for r in G[:0:-1]]
    lib.loft("engine_seal_front", m + G, mat="rubber", asm=a, smooth=40)
    for sd, s_, _ in SIDES:                                 # along the longitudinals up to the walls of the engine bay
        G = []
        for x in np.linspace(2.4440, 2.7000, 24):
            R = at(on(max(x, 2.4620))) if x < 2.62 else np.array((x, float(lerp(x, [2.62, 2.70], [.4660, .4670])), C.to_car((x + .04, 0, C.FRONT_RAIL_Z[-1][1]))[2]))
            A = (x, float(lerp(x, [2.444, 2.54, 2.66, 2.70], [.4764, .4764, .4790, .4825])), float(lerp(x, [2.444, 2.490], [.4705, R[2] + .0020])))
            G.append([(u, s_ * v, w) for u, v, w in sec(A, (max(R[0], x), R[1], R[2]), .0002)])
        lib.loft(f"engine_seal_end_{sd}", G, mat="rubber", asm=a, smooth=40)


# lower edge of the longitudinal from the cross tube over the half shaft to the engine bay (photos 236, 237) [F]
LONG_EDGE = [(1.735, .262), (1.835, .246), (1.900, .273), (1.974, .324), (2.060, .395), (2.155, .452), (2.250, .4575), (2.400, .4650), (2.560, .4725), (2.700, .4790)]      # from 2.155 on: factory's side view [D]


def skin_y(x, z):
    """y of the outer skin at a point of the side view: plane through the nearest points of the surface."""
    V = K.skin("R").V
    V = V[(V[:, 1] > .60) & (np.abs(V[:, 0] - x) < .05) & (np.abs(V[:, 2] - z) < .05)]
    k = np.argsort(np.hypot(V[:, 0] - x, V[:, 2] - z))[:8]
    A = np.stack([np.ones(len(k)), V[k, 0] - x, V[k, 2] - z], 1)
    return float(np.linalg.lstsq(A, V[k, 1], rcond=None)[0][0])


def outline(x, inset=.0024, c=(.600, .560)):
    """section of the outer skin across the car at x: list of (y, z) round the middle of the wheel arch, bottom to top."""
    sh = K.skin("R")
    V, F = sh.V, np.array([f for f in sh.F if len(f) == 4])
    d = V[:, 0] - x
    P = []
    for i, j in ((0, 1), (1, 2), (2, 3), (3, 0)):
        p, q = F[:, i], F[:, j]
        k = d[p] * d[q] < 0
        p, q = p[k], q[k]
        t = (d[p] / (d[p] - d[q]))[:, None]
        P.append(V[p] * (1 - t) + V[q] * t)
    P = np.vstack(P)[:, 1:]
    P = P[(P[:, 0] > .40) & (P[:, 1] > .20)]
    w = np.arctan2(P[:, 1] - c[1], P[:, 0] - c[0])
    q = np.linspace(max(w.min(), -1.30), min(w.max(), 2.05), 90)
    k = np.argsort(w)
    r = np.interp(q, w[k], np.hypot(P[k, 0] - c[0], P[k, 1] - c[1])) - inset
    return np.stack([c[0] + r * np.cos(q), c[1] + r * np.sin(q)], 1)


def oil_holes(P):
    """right side: openings of the wall for the breather stub, the filler neck and the filter of the oil tank (104-00/16, photos 198, 262) [F]."""
    x, z = P[:, 0], P[:, 2]
    f = [np.hypot(x - u, z - v) - r for u, v, r in C.OIL_HOLES]
    u, v, ra, rb, w = C.OIL_NECK_HOLE
    p, q = (x - u) * math.cos(w) + (z - v) * math.sin(w), -(x - u) * math.sin(w) + (z - v) * math.cos(w)
    f.append((np.hypot(p / ra, q / rb) - 1) * rb)
    f += [np.hypot(x - u, z - v) - r for (u, v), r in zip(C.OIL_STUDS, (.0228, .0065))]
    return np.where(P[:, 1] > 0, np.minimum.reduce(f), 1.0)


def arch_wall(a):
    """The wall behind the front wheel: one smooth bowl over the side wall of the luggage compartment, closed towards the sill, with the
    crest under the edge of the wing and the arched opening the strut goes through. Shape off BaT-162 no. 233 [F +-20]; the oil pipes and
    hoses run in the trough above the crest and disappear behind the bowl's rear end."""
    H = S.row(2, 0, 3, 80)
    th = np.radians(np.linspace(-36, 206, 230))
    deg = np.degrees(th)
    x0, z0, yw = 0.0, Z_AXLE, Y_ARCH
    # radius of the crest round the axle, how far it stands out, width of the rounding
    R, yc, w = bowl_line(deg)
    ph = np.linspace(0, np.pi / 2, 26)
    rows = []
    for t, r, y, q, d in zip(th, R, yc, w, deg):
        flat = np.linspace(.003, r - q, 58)[:-1]
        P = [(u, yw) for u in flat] + [(r - q + q * math.sin(p), yw + (y - yw) * (1 - math.cos(p))) for p in ph]
        P += [(r + .0008, y + .0030), (r + .0035, y + .0060), (r + .0070, y + .0055)]                  # the crest is rolled over
        x, z = x0 + r * math.cos(t), z0 + r * math.sin(t)
        # over the strut the sheet goes on to the gutter, elsewhere it ends as a short lip
        g = float(B.step((d - 54) / 8) * B.step((128 - d) / 8))
        gx = x0 + (r + .012) * math.cos(t)
        G2 = np.array([gx, np.interp(gx, H[:, 0], H[:, 1]) + .003, np.interp(gx, H[:, 0], H[:, 2]) - .0262])
        A = np.array([x0 + (r + .0100) * math.cos(t), y + .0020, z0 + (r + .0100) * math.sin(t)])
        L2 = np.array([x0 + (r + .0130) * math.cos(t), y - .0100, z0 + (r + .0130) * math.sin(t)])
        E = L2 * (1 - g) + G2 * g
        rows.append([(x0 + u * math.cos(t), v, z0 + u * math.sin(t)) for u, v in P] + [tuple(A * (1 - k) + E * k) for k in np.linspace(0, 1, 8)])
    G = np.array(rows)
    X, Z = G[..., 0].copy(), G[..., 2].copy()
    flat = np.exp(-(np.maximum(G[..., 1] - yw, 0) / .012) ** 2)
    # pressings: two flat fields behind the strut, a deeper one ahead of the axle
    for (u0, u1, v0, v1), h in (((.176, .236, .478, .530), .0022), ((.104, .164, .467, .516), .0022), ((-.222, -.120, .342, .428), .0045)):
        q = np.maximum(np.abs(X - (u0 + u1) / 2) - (u1 - u0) / 2, np.abs(Z - (v0 + v1) / 2) - (v1 - v0) / 2)
        G[..., 1] += h * B.step((.0040 - q) / .0080) * flat
    out = np.zeros_like(G)
    out[..., 0], out[..., 1], out[..., 2] = -.6 * np.cos(th)[:, None], .8, -.6 * np.sin(th)[:, None]
    sh = Sheet.patch(G, out)
    sh = sh.without(lambda P: P[:, 2] - lerp(P[:, 0], [-.40, -.17, -.15, .12, .15, .36], [.236, .238, .285, .285, .205, .205]))
    hole = round_poly([(.134, .654), (.112, .712), (.050, .7035), (-.004, .692), (-.024, .688), (-.048, .656), (-.032, .628), (.060, .620), (.122, .628)], .022, 7)
    sh = sh.without(region(hole, "XZ", where=lambda P: P[:, 1] < .583))
    sh = sh.without(region(round_poly([(-.064, .3905), (-.064, .4075), (-.100, .4205), (-.106, .4060)], .0070, 5), "XZ"))           # passage of the brake line [E]
    for sd, s, _ in SIDES:
        q = sh
        if s > 0:                                                                                       # bracket of the oil cooling coil
            q = q.without(region(round_poly([(-.460, .334), (-.336, .334), (-.336, .418), (-.460, .418)], .008, 4), "XZ"))
        m_sheet(q, s).solid("arch_wall_" + sd, UND, a, thick=.0011, flange=.0055, inner=INNER, flange_if=lambda P: (np.hypot(P[:, 0] - .043, P[:, 2] - .652) < .105) & (np.abs(P[:, 1]) < .583))


def housings(a):
    """Wheel housings: front 801-20/7, rear 801-20/22, 23. Both are open to the underside of the wing, as on the catalogue
    picture: in front only the skirt behind the wheel closes the arch, at the rear the arch runs as far as the cabin does."""
    # skirt behind the front wheel: from the wall of the luggage compartment to the wing, follows the tyre at the top
    zz = np.linspace(.235, .872, 46)
    xs = np.interp(zz, [.235, .50, .62, .74, .872], [.3960, .3960, .3880, .3720, .3450])
    yy = np.linspace(.420, .820, 40)
    Y, Z = np.meshgrid(yy, zz, indexing="ij")
    G = np.stack([np.broadcast_to(xs, Y.shape), Y, Z], -1)
    out = np.zeros_like(G)
    out[..., 0] = -1
    H = S.row(2, 0, 3, 80)
    hy, hz = np.interp(.372, H[:, 0], H[:, 1]), np.interp(.372, H[:, 0], H[:, 2])
    w = float(B.wall_y(.385)) + .0026
    L = outline(.372, .0040)
    f = hz - lerp(.372, [.20, .46], [.045, .036]) - .0025
    zl = float(B.shelf0(.385)) + .030
    lip = [(w, .235), (w, zl), (.5496, zl + .0270), (.5496, f - .19 * (hy - .019 - .5496) - .008), (.5560, f - .19 * (hy - .019 - .5496)), (hy - .021, f), (hy - .018, hz - .0275), (hy + .036, hz - .0265)]
    L = L[(L[:, 1] > .235) & ~((L[:, 0] < hy + .040) & (L[:, 1] > .70))]
    A, B2 = outline(.3880, .0040), outline(.3965, .0040)     # the wall leans, so its edge follows the skin at its own x
    L[:, 0] = [min(y, *(np.interp(z, a[a[:, 0] > .70][:, 1], a[a[:, 0] > .70][:, 0]) for a in (A, B2))) if z < .74 else y for y, z in L]
    skirt = Sheet.patch(G, out).cut(region(lip + [tuple(p) for p in L[::-1]], "YZ"))
    # rear: arch over the wheel, x forward of the end of the cabin's side panel
    x0, y0, r, xe = WHEELBASE, .5450, .3960, 2.4200
    t = np.radians(np.linspace(60, 184, 60))
    yo = np.array([skin_y(x0 + r * math.cos(q), Z_AXLE + r * math.sin(q)) for q in t]) - .0016
    G = np.zeros((len(t), 10, 3))
    G[..., 0] = (x0 + r * np.cos(t))[:, None]
    G[..., 1] = y0 + (yo - y0)[:, None] * np.linspace(0, 1, 10)[None]
    G[..., 2] = (Z_AXLE + r * np.sin(t))[:, None]
    out = np.zeros_like(G)
    out[..., 0], out[..., 2] = np.cos(t)[:, None], np.sin(t)[:, None]
    arch = Sheet.patch(G, out).without(half(2, .345, -1)).without(half(0, xe, 1))
    # its rear end: transverse wall up to the skin
    zb = Z_AXLE + math.sqrt(r * r - (xe - x0) ** 2)
    L = outline(xe + .0008)
    L = L[(L[:, 1] > zb) & (L[:, 0] > y0 + .0015)]
    Y, Z = np.meshgrid(np.linspace(.540, .830, 40), np.linspace(.660, 1.020, 48), indexing="ij")
    G = np.stack([np.full_like(Y, xe + .0008), Y, Z], -1)
    out = np.zeros_like(G)
    out[..., 0] = 1
    end = Sheet.patch(G, out).cut(region([(y0 + .0015, zb)] + [tuple(p) for p in L[::-1]][::-1] + [(y0 + .0015, float(L[-1, 1]))], "YZ"))
    # wall toward the middle of the car: carries the cross tube's end, arches over the half shaft, behind it rises to the gutter
    arc = [(x0 + .3958 * math.cos(q), Z_AXLE + .3958 * math.sin(q)) for q in np.radians(np.linspace(94.2, 160, 34))]
    top = []
    for x in np.linspace(2.6712, arc[0][0], 16):
        q = outline(x, .0030)
        q = q[q[:, 1] > .60]
        k = np.argsort(q[:, 0])
        top.append((x, float(np.interp(y0 + .001, q[k, 0], q[k, 1]))))
    Q = [(1.705, .300)] + LONG_EDGE[:-1] + [(2.6712, .4777)] + top + arc + [(1.880, .455), (1.705, .425)]
    xx, zz = np.linspace(1.700, 2.6720, 112), np.linspace(.235, .975, 80)
    Z, X = np.meshgrid(zz, xx, indexing="ij")
    W = np.stack([X, np.full_like(X, y0), Z], -1)
    O = np.zeros_like(W)
    O[..., 1] = -1
    wall = Sheet.patch(W, O).cut(region(Q, "XZ")).without(lambda P: np.hypot(P[:, 0] - C.P_TORSION_R[0], P[:, 2] - C.P_TORSION_R[2]) - .0325)
    wall = wall.without(lambda P: np.interp(P[:, 0], [2.234, 2.290, 2.330, 2.560, 2.700], [.740, .865, .904, .931, .945]) - .002 - P[:, 2])     # ends under the rear shelf
    fuel_holes = lambda P: np.min([np.hypot(P[:, 0] - x, P[:, 2] - z) for x, z in C.FUEL_STUDS], 0) - .0075       # noqa: E731  bracket of the fuel filter
    for sd, s, _ in SIDES:
        well = lambda P: np.maximum.reduce([.6180 - P[:, 1], P[:, 1] - .7540, .7690 - .25 * (P[:, 1] - .680) - P[:, 2]])      # noqa: E731  left: room for the filler well
        m_sheet(skirt.without(well) if s < 0 else skirt, s).solid("housing_f_" + sd, INNER, a, thick=.0012, flange=.0005, inner=UND)
        m_sheet(arch, s).solid("housing_r_" + sd, INNER, a, thick=.0012, flange=.0005, inner=UND)
        m_sheet(end, s).solid("housing_end_" + sd, INNER, a, thick=.0012, flange=.0005, inner=UND)
        m_sheet(wall.without(oil_holes) if s > 0 else wall.without(fuel_holes), s).solid("housing_wall_" + sd, INNER, a, thick=.0012, flange=.0005, inner=UND)

# width of the opening over the engine, at the level of the tins: half width over x (photos 295, 301 from below) [F]
BAY_X, BAY_Y = [2.655, 2.720, 2.860, 3.060, 3.130], [.4990, .4980, .4800, .4460, .4330]      # at the front it runs inside the longitudinals
BAY_Z = lambda x: .4675 + (x - 2.655) * .0504                # noqa: E731  lower edge, parallel to the tilted engine as on the factory's side view: the rubber lip lies on the tins [D]
BAY_XR = 3.1150                                             # rear edge of the opening down there [E: 50 behind the crank pulley]


def bay_low(x):
    return lerp(x, BAY_X, BAY_Y)


# front edge of the lock panel, triangulated from photos 198 and 250: |y|, x, z [F]; its corners pulled 25 down, under the frame of the closed lid
SLAM_F = [(0, 3.1000, .6570), (.130, 3.1000, .6570), (.250, 3.0960, .6570), (.320, 3.0870, .6570), (.375, 3.0700, .6605), (.405, 3.0450, .6700), (.4215, 3.0200, .6830), (.4290, 2.9880, .6980)]


def slam_edge(y):
    f = np.array(SLAM_F)
    return np.interp(np.abs(y), f[:, 0], f[:, 1]), np.interp(np.abs(y), f[:, 0], f[:, 2])


def lid_edge():
    """edge of the lid's opening in the shell: P, N, O (O into the opening)."""
    return edge_line(K.skin("B").cut(grow(K.lid, .001)), step=.012)


def slam_z():
    """height of the lock panel over (x, y): the plane read off the photographs, kept clear of the closed lid's frame."""
    from .hardware import under
    gx, gy = np.linspace(2.98, 3.20, 16), np.linspace(0, .44, 15)
    U = np.array([[under(K.skin("B"), x, y, .0290) for y in gy] for x in gx])

    def z(x, y):
        i, j = np.clip((x - gx[0]) / (gx[1] - gx[0]), 0, 14.999), min(abs(y) / (gy[1] - gy[0]), 13.999)
        a, b = int(i), int(j)
        u, v = i - a, j - b
        lim = (U[a, b] * (1 - v) + U[a, b + 1] * v) * (1 - u) + (U[a + 1, b] * (1 - v) + U[a + 1, b + 1] * v) * u
        return min(.6570 - (x - 3.1000) * .38 - max(x - 3.1800, 0) * .30, lim)
    return z


# embossed fields of the lock panel: y0, y1 at the upper edge (left to right seen from the rear) [F 198]
PADS = [(-.400, -.369), (-.361, -.291), (-.275, -.184), (-.173, -.092), (-.054, .036), (.077, .157), (.176, .260), (.279, .356)]


def lock_panel(a):
    """801-15/1, 2: lock panel with its embossed fields over the rear cross member; the rubber strip on its rear edge."""
    P0, _, _ = lid_edge()
    rear = P0[P0[:, 0] > 3.10]
    rear = rear[np.argsort(rear[:, 1])]
    ys = np.unique(np.round(np.concatenate([np.arange(-.4290, .4291, .0022), [-.4290, .4290]]), 5))
    n = 60
    top = slam_z()
    G = np.zeros((n, len(ys), 3))
    for j, y in enumerate(ys):
        xf, zf = slam_edge(y)
        m = (np.abs(rear[:, 1] - y) < .035) & (rear[:, 0] > 3.10)
        q = rear[m] if m.any() else rear
        xr = float(np.interp(y, rear[rear[:, 0] > 3.19][:, 1], rear[rear[:, 0] > 3.19][:, 0])) - .0040
        if abs(y) > .400:
            xr = float(np.interp(abs(y), [.400, .4180, .4290], [xr, 3.1950, 3.1650]))
        for i in range(n):
            t = i / (n - 1)
            x = float(xf + (xr - xf) * t)
            z = top(x, y)
            k = np.clip((x - xf) / .030, 0, 1)
            z = zf + (z - zf) * k * k * (3 - 2 * k) if zf > z else z
            G[i, j] = x, y, z
    X, Y = G[..., 0], np.abs(G[..., 1])
    st = lambda d: np.clip(d / .0040 + .5, 0, 1)            # noqa: E731
    dep = np.zeros(X.shape)
    for k, (y0, y1) in enumerate(PADS):
        yy = G[..., 1]
        x0, x1 = (3.1130, 3.1680) if k else (3.1130, 3.1330)
        d = np.minimum(np.minimum(yy - y0, y1 - yy), np.minimum(X - x0, x1 - X))
        dep = np.maximum(dep, st(d))
    G[..., 2] -= .0016 * dep
    out = np.zeros_like(G)
    out[..., 0], out[..., 2] = .35, .94
    sh = Sheet.patch(G, out)
    sh = sh.without(lambda P: np.maximum(np.hypot(P[:, 0] - LOCK[0], P[:, 1]) - .0285, P[:, 0] - LOCK[0] - .0200))     # the straight rear edge of the lock's plate covers it
    for s in (-1, 1):
        sh = sh.without(lambda P, s=s: np.hypot(P[:, 0] - LOCK[0], P[:, 1] - s * .0400) - .0042)
    sh.solid("lock_panel", INNER, a, thick=.0011, flange=.008, inner=INNER)

    def face(x, y):                                          # the finished sheet between the lines of its net
        j = int(np.clip(np.searchsorted(ys, y) - 1, 0, len(ys) - 2))
        z0, z1 = (np.interp(x, G[:, k, 0], G[:, k, 2]) for k in (j, j + 1))
        return z0 + (z1 - z0) * (y - ys[j]) / (ys[j + 1] - ys[j])
    stickers.lock_labels(a, face)
    # strip of rubber that leads the water over the rear edge: 40 wide with a bead in front, two notches near its ends
    ys = np.linspace(-.4150, .4150, 180)
    prof = [(0, .0004), (.0010, .0032), (.0040, .0040), (.0070, .0030), (.0220, .0026), (.0370, .0024), (.0375, .0002), (.0200, .0002)]
    S_ = []
    for y in ys:
        j = int(np.argmin(np.abs(G[0, :, 1] - y)))
        ln = G[:, j]
        xr = ln[-1, 0]
        cut = .0170 * float(np.clip(1.25 * (1 - ((abs(y) - .3650) / .0130) ** 2), 0, 1) ** .5) if abs(abs(y) - .3650) < .0130 else 0
        w = .0375 - cut
        S_.append([(xr - .0375 + u * w / .0375, y, float(np.interp(xr - .0375 + u * w / .0375, ln[:, 0], ln[:, 2])) + h) for u, h in prof])
    lib.loft("lock_panel_strip", S_, mat="rubber", asm=a, smooth=40)


LOCK = (3.1550, 0.0, .6361)                                 # centre of the engine lid's lock in the lock panel [F: 198 + 250]
LOCK_TILT = math.radians(20.8)                              # the panel leans to the rear, and the lid swings in along the same line


def engine_bay(a):
    """801-15, 801-20/22..28: gutter round the lid, side and rear walls, end plate with its tabs, tail panel behind the lamps, mounts of the engine."""
    P, N, O = lid_edge()
    # gutter: down 30 from the skin, then 26 inward; its rear end runs into the lock panel
    prof = [(.0002, -.0020), (.0002, -.0286), (.0014, -.0300), (.0262, -.0300), (.0272, -.0310), (.0272, -.0370), (.0261, -.0370), (.0261, -.0316), (.0250, -.0311), (.0010, -.0311), (-.0009, -.0292), (-.0009, -.0020)]
    bead("engine_gutter", (P, N, O), prof, INNER, a, closed=False, smooth=35, pick=lambda Q: (Q[:, 0] < 3.004) | (np.abs(Q[:, 1]) > .4470))
    # behind the gutter the same step runs on beside the lock panel, without the hem, and the panel lies on it
    for sd, s in (("L", -1), ("R", 1)):
        bead("engine_gutter_rear_" + sd, (P, N, O), [(.0024, -.0020), (.0024, -.0318), (.0034, -.0332), (.0240, -.0332), (.0240, -.0343), (.0028, -.0343), (.0010, -.0324), (.0010, -.0020)], INNER, a, closed=False, smooth=35,
             pick=lambda Q, s=s: (Q[:, 0] > 2.996) & (Q[:, 1] * s > .4240))
    # walls: from under the gutter down to the rubber lip, round the rear corners and across behind the engine
    side = P[(P[:, 0] > 2.668) & (P[:, 0] < 2.965) & (P[:, 1] > 0)]
    side = side[np.argsort(side[:, 0])]
    X = np.linspace(2.672, 2.955, 20)
    top = [(x, np.interp(x, side[:, 0], side[:, 1]) - .0045, np.interp(x, side[:, 0], side[:, 2]) - .0335) for x in X]
    bot = [(x, bay_low(x)) for x in X]
    f = np.array(SLAM_F)[::-1]
    r = .0850
    y1 = float(bay_low(BAY_XR - r))
    cn = [(BAY_XR - r + r * math.sin(q), y1 - r + r * math.cos(q)) for q in np.radians(np.linspace(0, 90, 9))]
    top += [(x - .0004, y + .0030, z - .0022) for y, x, z in f]
    bot += [(3.000, bay_low(3.000)), cn[1], cn[3], cn[5], cn[7], (BAY_XR, .2300), (BAY_XR, .1200), (BAY_XR, 0.0)]
    top, bot = np.array(top), np.array(bot)
    t = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(top, axis=0), axis=1))])
    q = np.unique(np.concatenate([np.linspace(0, t[-1], 90), t]))
    top, bot = (np.stack([np.interp(q, t, A[:, k]) for k in range(A.shape[1])], 1) for A in (top, bot))
    for A in (top, bot):                                    # round the joints of the polylines
        for _ in range(3):
            A[1:-1] = A[1:-1] * .5 + (A[:-2] + A[2:]) * .25
    G, out = [], []
    d = np.gradient(bot, axis=0)
    nn = np.stack([d[:, 1], -d[:, 0]], 1) / np.linalg.norm(d, axis=1)[:, None]      # into the opening
    for (x, y, z), (u, v), (nx, ny) in zip(top, bot, nn):
        w = [(x, y, z)] + [(x + (u - x) * k / 14, y + (v - y) * k / 14, z + (BAY_Z(u) + .010 - z) * k / 14) for k in range(1, 15)]
        deep = float(lerp(u, [2.672, 2.740, 2.880, 2.950, 2.960], [.5440, .5390, .4900, .4680, 0]))               # beside the opening of the lid the compartment is wider: room for the ignition unit and the oil filler [F 198]
        for k in range(1, 15):
            a_, b_, c_ = w[k]
            g = float(np.clip(min(k / 1.5, (15 - k) / 2.5), 0, 1))
            w[k] = (a_, b_ + max(0.0, deep - b_) * g, c_)
        w += [(u, v, BAY_Z(u) + .0030), (u + nx * .0030, v + ny * .0030, BAY_Z(u)), (u + nx * .0120, v + ny * .0120, BAY_Z(u))]
        G.append(w)
        out.append([(nx, ny, .4)] * len(w))
    G, out = np.array(G), np.array(out)
    m = lambda A, k: np.concatenate([A, (A * k)[-2::-1]])                             # noqa: E731
    Sheet.patch(m(G, np.array([1, -1, 1])), m(out, np.array([1, -1, 1]))).without(oil_holes).solid("engine_bay_wall", INNER, a, thick=.0011, flange=.0005, inner=UND)
    # pressed pocket for the front stud of the oil tank: a flat seat square to the stud in the slanting wall [E]
    ox, oz = C.OIL_STUDS[0]
    cup = lib.lathe("engine_bay_cup", [(.0065, 0), (.0175, 0), (.0185, .0008), (.0270, .0380), (.0258, .0380), (.0176, .0014), (.0065, .0012)], origin=(ox, .5478, oz), axis=(0, -1, 0), seg=48, closed=True, mat=INNER, asm=a, smooth=50)
    at = np.array([[np.interp(-oz, -w[:, 2], w[:, c]) for c in (0, 1)] for w in G if w[0, 0] < 2.95])          # the wall's line at the height of the stud
    at = at[np.argsort(at[:, 0])]
    wy = [(x, float(np.interp(x, at[:, 0], at[:, 1]))) for x in (ox - .040, ox - .020, ox, ox + .020, ox + .040)]
    T.safe_cut(cup, [lib.prism("cut_cup", [(x, y - .0008) for x, y in wy] + [(ox + .040, .4000), (ox - .040, .4000)], "XY", oz - .05, oz + .05)], keep=.3)
    # 801-15/4 end plate between the parcel shelf and the gutter, its tabs hold the edge of the sound insulation
    fr = P[(P[:, 0] < 2.6500 + .030) & (np.abs(P[:, 1]) < .470)]
    fr = fr[np.argsort(fr[:, 1])]
    ys = np.linspace(-.462, .462, 85)
    ex, ez = np.interp(ys, fr[:, 1], fr[:, 0]), np.interp(ys, fr[:, 1], fr[:, 2]) - .0322
    G = np.array([[(2.609 + (x + .0020 - 2.609) * k / 6, y, .9310 + (z - .9310) * k / 6) for k in range(7)] for x, y, z in zip(ex, ys, ez)])
    o = np.zeros_like(G)
    o[..., 2] = -1
    Sheet.patch(G, o).solid("engine_end_plate", INNER, a, thick=.0011, flange=.0005, inner=INNER)
    ys = np.linspace(-.375, .375, 60)
    ex, ez = np.interp(ys, fr[:, 1], fr[:, 0]), np.interp(ys, fr[:, 1], fr[:, 2]) - .0322
    lib.loft("engine_insulation_edge", [[(2.606, y, .9260), (2.606, y, .9200), (x + .012, y, z - .0125), (x + .0170, y, z - .0090), (x + .0150, y, z - .0055), (x + .002, y, z - .0050)] for x, y, z in zip(ex, ys, ez)], mat="foam", asm=a, smooth=35)
    for k, y in enumerate((-.3560, -.1900, 0, .1900, .3700)):
        x, z = float(np.interp(y, fr[:, 1], fr[:, 0])), float(np.interp(y, fr[:, 1], fr[:, 2])) - .0322
        h = .0115
        lib.loft(f"engine_end_tab{k}", [[(u, y + v, w) for u, w in ((x + .0240, z - .0010), (x + .0262, z - .0010), (x + .0222, z - .0150), (x + .0100, z - .0160), (x + .0100, z - .0149), (x + .0212, z - .0140))] for v in (-h, h)], mat=INNER, asm=a)
    B_ = K.skin("B")
    tail = B_.cut(half(2, .5880, -1)).cut(half(2, .3650)).cut(half(0, 2.9450))
    tail.offset(-.0530).solid("tail_panel", PAINT, a, thick=.0011, flange=.010, inner=INNER)
    lock_panel(a)
    # rubber lip round the engine: 801-15/7 along the sides and the rear, one piece; /8 the curved one at the front end of the tins
    R = [(x, float(bay_low(x)) - .0120) for x in np.linspace(2.700, BAY_XR - r, 26)]
    ri = r - .0120
    R += [(BAY_XR - r + ri * math.sin(q), y1 - r + ri * math.cos(q)) for q in np.radians(np.linspace(0, 90, 12))[1:]]
    R += [(BAY_XR - .0120, v) for v in np.linspace(y1 - r - .02, 0, 18)]
    R += [(u, -v) for u, v in R[-2::-1]]
    R = np.array(R)
    d = np.gradient(R, axis=0)
    Pn = np.column_stack([R, BAY_Z(R[:, 0])])
    Oo = np.column_stack([d[:, 1], -d[:, 0], np.zeros(len(R))]) / np.linalg.norm(d, axis=1)[:, None]
    bead("engine_seal", (Pn, np.tile([0, 0, 1.0], (len(R), 1)), Oo), [(-.0060, -.0040), (-.0060, .0040), (.0005, .0085), (.0080, .0118), (.0190, .0124), (.0190, .0104), (.0080, .0096), (.0028, .0092), (.0020, .0040), (.0020, -.0040)], "rubber", a, closed=False)
    front_seal(a)
    engine_seats(a)


def engine_seats(a):
    """801-15/9 (qty 2): shelf on the side wall with the seat for the rubber mount."""
    x0, y0, z0 = C.P_ENGINE_MOUNT
    for sd, s, _ in SIDES:
        wy = .4470                                          # the side wall at this height
        z = z0 - .0008
        q = lib.fillet2d([(x0 - .0420, s * (y0 - .0475)), (x0 + .0420, s * (y0 - .0475)), (x0 + .0900, s * wy), (x0 - .0900, s * (wy + .0080))], .012, 5)
        lib.prism(f"engine_seat_{sd}", q, "XY", z, z + .0025, holes=[lib.circle2d(x0, s * y0, .0345, 40)] + [lib.circle2d(x0 + k * .0450, s * y0, .0046, 16) for k in (-1, 1)], mat=INNER, asm=a, bevel=.0008)
        lib.lathe(f"engine_seat_cup_{sd}", [(.0345, 0), (.0372, 0), (.0372, .0080), (.0362, .0090), (.0350, .0090), (.0345, .0080)], origin=(x0, s * y0, z + .0024), axis=(0, 0, 1), seg=44, closed=True, mat=INNER, asm=a)
        for k in (-1, 1):                                   # the slanting edges are turned up, higher toward the wall
            A, B_ = np.array([x0 + k * .0428, s * (y0 - .0330)]), np.array([x0 + k * .0875, s * (wy - .0010 + (.0080 if k < 0 else 0))])
            n = np.array([-(B_ - A)[1], (B_ - A)[0]])
            n = n / np.linalg.norm(n) * .0011
            low = sd == "R" and k < 0                       # the cylinder head of the compressor stands over it [E]
            lib.loft(f"engine_seat_web_{sd}{k}", [[(*(p + n), z + .0020), (*(p - n), z + .0020), (*(p - n), z + h), (*(p + n), z + h)] for p, h in ((A, .0055 if low else .0090), (A + (B_ - A) * .5, .0105 if low else .0220), (B_, .0180 if low else .0340))], mat=INNER, asm=a)


def build():
    a = next(x for x in lib.ASSEMBLIES if x.key == "body_shell")
    cabin(a)
    sills(a)
    jambs(a)
    luggage(a)
    B.lid()
    housings(a)
    arch_wall(a)
    axle_mounts(a)
    engine_bay(a)
