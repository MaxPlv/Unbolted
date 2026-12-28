"""Porsche 911 SC: shut lines and openings of the outer skin (metres). Everything here is a region function
f(P) -> signed distance, < 0 inside; panels, glass and seals are cut out of ONE surface (surface.grid), so that
neighbours always meet. Outlines are read off the factory drawing 1979 SC [F]; photos BaT-162 No 12, 16, 18, 32,
70, 81 decide where the drawing says nothing. Right side, y > 0; the left one is a mirror image.
"""
import numpy as np
from . import surface as S
from .panel import Sheet, region, union, inter, minus, grow, half, round_poly, curved   # noqa: F401
from .spec import GAP, Z_SEAM_F, Z_SEAM_R, Z_SILL, Z_LAMP_TOP, X_HOOD_R, X_LID_F

_c = {}


def skin(side="R", hood=False):
    """'R' - right half, 'B' - both halves as one sheet."""
    k = (side, hood)
    if k not in _c:
        _c[k] = Sheet.from_grid(S.grid(hood)[2], both=side == "B")
    return _c[k]


def _xy(p):
    return [(q[0], q[1]) for q in p]


# --- lids ------------------------------------------------------------------------------------------------
_h = S.row(2, 0, 3, 60)
_h = _h[_h[:, 0] < X_HOOD_R - .004]
HOOD_XY = np.array([(-1.0, -.2), (-1.0, .420)] + _xy(_h) + [(X_HOOD_R, .6025), (X_HOOD_R, -.2)])
hood_plan = region(HOOD_XY, "XY", sym=True)
hood = inter(hood_plan, half(2, Z_SEAM_F + .003, 1))

_l = S.row(3, 8, 10.4, 60)
_l = _l[_l[:, 0] > X_LID_F + .01]
_l = [(x, y + .0115 * np.clip((x - 2.75) / .45, 0, 1)) for x, y in _xy(_l)]       # lower corners 865 apart [F photo 12]
LID_XY = np.array([(X_LID_F + .003, -.2), (X_LID_F, .25), (X_LID_F - .006, .4965)] + _l + [(3.4, .4165), (3.4, -.2)])
lid_plan = region(LID_XY, "XY", sym=True)
lid = inter(lid_plan, half(2, Z_LAMP_TOP + .004, 1))
# grille opening in the engine lid: 895 x 253 along the slope [F]
GRILLE_XY = round_poly([(2.692, -.6), (2.692, .30), (2.702, .4475, .045), (2.914, .440, .035), (2.911, .30), (2.911, -.6)], 0, 8)
grille = region(GRILLE_XY, "XY", sym=True)

# --- doors, XZ ---------------------------------------------------------------------------------------------
side = lambda P: np.abs(P[:, 1]) > .35                                                          # noqa: E731
# front edge leans, 17 further back at the sill than at the hinges [F 1979 side drawing, BaT-162 no. 233]
DOOR_XZ = round_poly(curved([(.5275, .332, .012), (.4965, .870, .112), (.72, .878), (.95, .881), (1.35, .882), (1.704, .884, .004),
                      (1.7065, .81), (1.699, .74), (1.683, .68), (1.655, .61), (1.622, .545), (1.585, .478),
                      (1.545, .415), (1.500, .345, .075), (1.40, .333)]), 0, 10)
door = region(DOOR_XZ, "XZ", where=side)
# window frame of the door: outer edge. Outlines of frame, vent pane and door glass from the side photo BaT-165 no. 9 through a camera
# solved on the door's shut lines, laid over the factory side drawing: both agree within 6 mm [F]
FRAME_XZ = round_poly(curved([(.7805, .8845, .004), (.8664, .9790), (.9253, 1.0378), (.9770, 1.0935), (1.0340, 1.1485), (1.0770, 1.1870),
                       (1.1120, 1.2070), (1.1500, 1.2155), (1.250, 1.2200), (1.370, 1.2205), (1.490, 1.2130), (1.610, 1.2010),
                       (1.7970, 1.1690, .006), (1.7005, .8845, .003)]), 0, 10)
frame = region(FRAME_XZ, "XZ", where=side)
VENT_XZ = round_poly(curved([(.8235, .8925, .003), (.8664, .9400), (.9140, .9880), (.9769, 1.0540), (1.0348, 1.1130), (1.0726, 1.1500),
                      (1.1050, 1.1790), (1.1300, 1.1920, .010), (1.1520, 1.1955, .004), (1.0415, .8925, .005)]), 0, 8)
vent = region(VENT_XZ, "XZ", where=side)
MAIN_XZ = round_poly(curved([(1.0715, .8905, .005), (1.1810, 1.1965, .006), (1.260, 1.1985), (1.370, 1.1985), (1.490, 1.1910),
                      (1.608, 1.1790), (1.7690, 1.1515, .010), (1.6715, .8905, .006)]), 0, 8)
main = region(MAIN_XZ, "XZ", where=side)
# between the top edge of the door's skin and its window frame 3 mm stay open: they belong to the opening, or the body would keep a thin tongue there
_top = union(frame, region([(.7800, .8785), (.7812, .8860), (.7835, .8880), (1.7005, .8880), (1.7030, .8800)], "XZ", where=side))


def door_all(P, r=.0070):
    """Door skin and window frame together; the body's corner between them, at the foot of the windscreen pillar, is round (a sharp one tears the turned-in flange open)."""
    a, b = door(P), _top(P)
    return np.maximum(r, np.minimum(a, b)) - np.hypot(np.maximum(r - a, 0), np.maximum(r - b, 0))

# rear side window, outer edge of the rubber
QUARTER_XZ = round_poly(curved([(1.7135, .8895, .008), (1.8180, 1.1690, .010), (1.930, 1.1395), (2.010, 1.1130), (2.090, 1.0830),
                         (2.170, 1.0480), (2.245, 1.0085), (2.300, .9700, .03), (2.3235, .9440, .02), (2.300, .9150, .03),
                         (2.255, .9030), (2.150, .8965), (2.000, .8925), (1.850, .8905)]), 0, 6)
quarter = region(QUARTER_XZ, "XZ", where=side)

# --- windshield and rear glass, XY: outer edge of the rubber ---------------------------------------------------
_b = S.station(4, 0, 3, 24)
_s = S.row(3, 4, 5, 12)
_t = S.station(5, 0, 3, 24)[::-1]
WS_XY = round_poly([(_b[0, 0], -.2)] + [(p[0], p[1]) for p in _b[:-3]] + [(_s[0, 0] - .002, _s[0, 1] - .002, .085)]
                   + [(p[0], p[1] - .003) for p in _s[2:-2]] + [(_s[-1, 0], _s[-1, 1] - .004, .075)]
                   + [(p[0], p[1]) for p in _t[3:]] + [(_t[-1, 0], -.2)], 0, 10)
windshield = region(WS_XY, "XY", grow=-.002, sym=True, where=lambda P: P[:, 2] > .86)
RG_XY = round_poly([(1.980, -.2), (1.980, 0), (1.983, .23), (1.988, .40), (1.996, .503, .085), (2.300, .487), (2.604, .466, .070),
                    (2.618, .30), (2.623, .15), (2.625, 0), (2.625, -.2)], 0, 10)
rear_glass = region(RG_XY, "XY", sym=True, where=lambda P: P[:, 2] > .86)

# sunroof lid: 940 x 430 [P]
SUN_XY = round_poly([(1.108, -.2), (1.108, .10), (1.111, .30), (1.117, .470, .040), (1.540, .470, .040), (1.538, .30),
                     (1.538, -.2)], 0, 8)
sunroof = region(SUN_XY, "XY", sym=True, where=lambda P: P[:, 2] > 1.1)

# --- wheel arches, lamps, lower seams ---------------------------------------------------------------------------
arch_f = lambda P: S.arch_dist(P[:, 0] * 1000, P[:, 2] * 1000, True) / 1000             # noqa: E731
arch_r = lambda P: S.arch_dist(P[:, 0] * 1000, P[:, 2] * 1000, False) / 1000            # noqa: E731
arches = lambda P: np.minimum(arch_f(P), arch_r(P))                                      # noqa: E731
LC, LN = S.LAMP_C / 1000, S.LAMP_N


def lamp_hole(R=.125):
    def f(P):
        d = np.column_stack([P[:, 0] - LC[0], np.abs(P[:, 1]) - LC[1], P[:, 2] - LC[2]])
        h = d[:, 0] * LN[0] + d[:, 2] * LN[2]
        r = np.sqrt(np.maximum((d ** 2).sum(1) - h * h, 0)) - R
        return np.where(np.abs(h) < .10, r, np.maximum(r, .02))
    return f


# rear lamp, flush with the skin: side view of the drawing; the inner end is the edge of the engine lid
LAMP_XZ = np.array([(2.9162, Z_SEAM_R - .010), (2.985, Z_LAMP_TOP), (3.40, Z_LAMP_TOP), (3.40, Z_SEAM_R - .010)])
lamp_band = region(LAMP_XZ, "XZ")
nose_low = lambda P: np.maximum(P[:, 2] - Z_SEAM_F, P[:, 0] + .20)                       # noqa: E731
tail_low = lambda P: np.maximum(P[:, 2] - Z_SEAM_R, 2.45 - P[:, 0])                      # noqa: E731
tail_band = union(lamp_band, tail_low)
sill = lambda P: np.maximum.reduce([P[:, 2] - Z_SILL, P[:, 0] - 2.45, -.2 - P[:, 0]])    # noqa: E731

# joint fender / cowl panel / windshield pillar, plan view: the fender runs back in a tongue above the door
COWL_XY = round_poly([(X_HOOD_R, -.2), (X_HOOD_R, .6030), (.560, .6270, .10), (.680, .6620, .10), (.800, .6960),
                      (.830, .80), (3.5, .80), (3.5, -.2)], 0, 6)
cowl = region(COWL_XY, "XY", sym=True)
# fuel flap in the left fender, 175 x 115 [F]: seen on the drawing from z = 0.822 over the crown
FLAP_XY = round_poly([(.236, .626, .030), (.411, .636, .030), (.411, .742, .050), (.236, .738, .050)], 0, 8)
flap = region(FLAP_XY, "XY", where=lambda P: P[:, 2] > .78)

g = GAP / 2


TORSION = (1.7840, .7734, .3020)                                        # cover of the torsion bar, 801-35/21: centre on the skin, right side
TORSION_N = (-.0700, .9680, -.2360)


def torsion(P, r=0.0):
    """Distance from the axis of the torsion bar's cover less r, both sides."""
    c, n = np.array(TORSION), np.array(TORSION_N) / np.linalg.norm(TORSION_N)
    d = P * [1, 0, 1] + np.abs(P * [0, 1, 0]) - c
    return np.linalg.norm(d - (d @ n)[:, None] * n, axis=1) - r + 9 * (np.abs(P[:, 1]) < .70)


def fender():
    s = skin("R").without(grow(hood_plan, g)).without(grow(cowl, g)).without(grow(door_all, g))
    s = s.cut(lambda P: P[:, 0] - .83).without(nose_low).without(sill).without(lamp_hole()).without(arch_f)
    return s


def shell():
    s = skin("B").without(nose_low).without(tail_band).without(sill)
    s = s.cut(lambda P: .30 - P[:, 0]).without(grow(hood_plan, g)).without(grow(lid_plan, g))
    # the fender's side of the joint
    far = minus(lambda P: P[:, 0] - .83, cowl)
    s = s.without(lambda P: np.maximum(far(P), -.5))
    for f in (grow(door_all, g), quarter, windshield, rear_glass, grow(sunroof, .0025), arches):
        s = s.without(f)
    return s
