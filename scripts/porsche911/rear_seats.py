"""Porsche 911 SC (1983, USA): emergency seats in the rear (catalogue 808-40).

By the photos of BaT-165 (nos 227, 230-232) [F]: two bowl-shaped cushions in the pits of the floor, two folding backrests with five cross
pleats between smooth sculpted sides; they stand on short hinge legs at the edge of the ledge, their backs are carpeted.
"""
import math
import numpy as np
from mathutils import Vector
from mathutils.bvhtree import BVHTree
from carkit import lib
from carkit.lib import Asm
from . import kit as T
from . import soft as Q
from . import tub
from .surface import pchip

LEAN = math.radians(25.0)
B0 = np.array([2.1080, .6080])                                      # foot of the backrest's rear face
EH, ED = np.array([math.sin(LEAN), math.cos(LEAN)]), np.array([-math.cos(LEAN), math.sin(LEAN)])
H = .3350                                                           # [F] height to width by photo no. 232
Y0, Y1 = .0070, .4620                                               # one half: 455 wide [D]
PIVOT = (2.0420, .5950)
_floor = {}


def floor_z(x, y):
    """Height of the floor pan (without its openings) under the points."""
    if "t" not in _floor:
        sh = tub.cabin_sheet()
        _floor["t"] = BVHTree.FromPolygons([tuple(p) for p in sh.V], sh.F)
    x, y = np.broadcast_arrays(np.asarray(x, float), np.asarray(y, float))
    out = np.empty(x.size)
    for i, (a, b) in enumerate(zip(x.ravel(), y.ravel())):
        h = _floor["t"].ray_cast(Vector((a, b, 1.2)), Vector((0, 0, -1)))
        out[i] = h[0].z if h[0] else np.nan
    return out.reshape(x.shape)


def _t(X, Y):
    X, Y = np.array(X, float), np.array(Y, float)
    return lambda q: pchip(X, Y, np.clip(np.asarray(q, float), X[0], X[-1]))


BASE = _t([1.73, 1.76, 1.80, 1.86, 1.93, 2.005], [.447, .452, .449, .434, .423, .421])


def cushion_top(x, y):
    """Height of the cushion's cover without its pleats (belts.py lays the webbing on it)."""
    c, w = .3180, .1880
    return BASE(x) + .0100 * np.abs((np.asarray(y) - c) / w) ** 2.2 + .0060


def cushion(sd, s):
    a = Asm(f"rear_cushion_{sd}", "Rear seat cushion", "interior", info={"Cover": "Black leather"}, out=(0, 0, 1))
    x0, x1 = 1.7260, 1.9880
    yi, yo = _t([1.73, 1.80, 1.90, 2.005], [.112, .126, .146, .182]), _t([1.73, 1.80, 1.94, 1.990], [.500, .514, .498, .468])
    st = np.arange(x0, x1, .0018)
    base = BASE
    ro = lambda t, R, h: h * (1 - np.sqrt(np.maximum(1 - (1 - np.clip(t / R, 0, 1)) ** 2, 0)))                     # noqa: E731
    W = lambda x: (yo(x) - yi(x)) / 2 - ro(x - x0, .050, .040) - ro(x1 - x, .045, .036)                                                                               # noqa: E731
    C = lambda x: (yo(x) + yi(x)) / 2                                                                               # noqa: E731
    place = lambda y, x, z: np.stack([x, s * (C(x) + y), z], -1)                                                    # noqa: E731
    bottom = lambda y, x: np.max([floor_z(x, C(x) + y + q) for q in (-.0040, 0, .0050, .0100, .0150)], axis=0) + .0066                                                              # noqa: E731
    seams = [1.8200, 1.8620, 1.9040, 1.9460]
    Q.quilt(f"rc_pad_{sd}", st, base, W, seams, place, a, r=.020, dish=lambda v: .0100 * np.abs(v) ** 2.2, bottom=bottom, g=.0012, dep=.0045, bulge=.0060, rows=(3,), vs=17, nose=(.034, .022))
    return a


def backrest(sd, s):
    a = Asm(f"rear_backrest_{sd}", "Rear seat backrest", "interior", info={"Cover": "Black leather, back in carpet"}, out=(0, 0, 1))
    c, w = (Y0 + Y1) / 2, (Y1 - Y0) / 2

    def P(y, h, d):
        y, h, d = np.broadcast_arrays(np.asarray(y, float), np.asarray(h, float), np.asarray(d, float))
        q = B0 + h[..., None] * EH + d[..., None] * ED
        return np.stack([q[..., 0], s * (c + y), q[..., 1]], -1)
    wi = _t([0, H], [.1360, .1540])                                 # the pleated field widens upwards
    base = _t([0, .10, .24, H], [.056, .060, .060, .050])
    sidef = _t([0, .06, .16, .27, H], [.058, .071, .078, .074, .050])

    def F(u, h):
        q = np.clip((u - wi(h)) / (w - wi(h)), 0, 1)
        b = base(h) + (sidef(h) - base(h)) * np.sin(np.pi * np.clip(q * 1.05, 0, 1)) ** .9
        return b * np.maximum(1 - np.minimum(u / w, 1) ** 14, 0) ** (1 / 5)
    rings = []
    hs = [(e, i) for e, i in Q.round_ends(.010, 5)] + [(h, 0) for h in np.linspace(.016, H - .018, 34)] + [(H - e, i) for e, i in Q.round_ends(.016, 6)[::-1]]
    for h, i in hs:
        W_ = float(wi(h))
        q = np.r_[np.linspace(0, W_ - .003, 8), W_, W_ + .003, W_ + .003 + (w - W_ - .003) * np.sin(np.linspace(.05, np.pi / 2, 20))]
        d = np.where(q < W_ - .001, base(h) - .022, np.where(q < W_ + .001, base(h) - .012, F(q, h)))
        r = np.zeros_like(q)
        m = float(base(h)) / 2
        k = 1 - i / (m + .002)
        d, r, q = m + (d - m) * k, m + (r - m) * k, q * (1 - i / w)
        y = np.r_[-q[::-1], q[1:], q[:0:-1][1:], -q[1:-1]]
        rings.append(P(y, h, np.r_[d[::-1], d[1:], r[:0:-1][1:], r[1:-1]]))
    Q.skin(f"rb_cover_{sd}", rings, a)
    st = np.arange(.004, H - .006, .0018)
    Q.quilt(f"rb_insert_{sd}", st, base, lambda h: wi(h) - .0006, list(np.linspace(.004, H - .006, 6)[1:-1]), lambda y, h, d: P(y, h, d), a, thick=.021, r=.010, dish=lambda v: .0040 * v ** 2,
            g=.0012, dep=.0045, bulge=.0070, rows=(3,))
    # piping between the face and the sides, carpet of the back with a vinyl roll along the top
    for e in (-1, 1):
        h = np.linspace(.016, H - .018, 26)
        Q.piping(f"rb_piping_{sd}{e:+d}", [tuple(P(e * .955 * w, x, float(F(np.array([.955 * w]), x)[0]) + .0004)) for x in h], .0020, a, "leather_rim", seg=8)
    back = [tuple(P(y, h, -.0040)) for y, h in lib.rect2d(-w + .008, w - .008, .008, H - .032, .012)]
    lib.loft(f"rb_carpet_{sd}", [back, [tuple(np.array(p) + np.append(ED, 0)[[0, 2, 1]] * .0046) for p in back]], mat="carpet", asm=a)
    lib.tube(f"rb_roll_{sd}", [tuple(P(y, H - .0225, .0020)) for y in (-w + .012, w - .012)], .0110, seg=18, mat="vinyl_black", asm=a)
    # hinge legs at both lower corners
    for k, y in enumerate((-w + .030, w - .030)):
        A, B_ = P(y, .030, .030), np.array([PIVOT[0], s * (c + y), PIVOT[1]])
        d = Vector(A - B_)
        L = d.length
        T.pl(f"rb_leg_{sd}{k}", [(-.0095, -.0110), (.0095, -.0110), (.0110, 0), (.0150, L), (-.0150, L), (-.0110, 0)], tuple(B_), Vector((0, 1, 0)).cross(d), d, -.0018, .0018, n=(0, 1, 0), r=.006,
             mat="enamel_black", asm=a)
    return a


def hinges(sd, s, parent):
    """Brackets of the hinges on the ledge, screws 3 with sleeves 5 and spacers 6, tapping screws 10 [K]."""
    a = Asm(f"rear_backrest_hinge_{sd}", "Backrest hinge bracket", "interior", info={"Fixed with": "M8 screws, tapping screws"}, parent=parent, out=(0, 0, 1))
    c, w = (Y0 + Y1) / 2, (Y1 - Y0) / 2
    px, pz = PIVOT
    for k, y in enumerate((-w + .030, w - .030)):
        e = -1 if k else 1                                          # the bracket stands on the inner side of the leg
        yc = s * (c + y + e * .0085)
        zf = float(np.max(floor_z(np.array([2.125, 2.150, 2.170]), np.full(3, c + y + e * .0085)))) + .0060
        sec = [(px - .0110, pz - .0090), (px + .0110, pz - .0130), (2.0900, zf - .0010), (2.1700, zf - .0010), (2.1700, zf + .0016), (2.0950, zf + .0016), (px + .0120, pz + .0090), (px - .0060, pz + .0110)]
        T.pl(f"rh_plate_{sd}{k}", [(u - px, v - pz) for u, v in sec], (px, yc, pz), (1, 0, 0), (0, 0, 1), -.0013, .0013, holes=[(0, 0, .0045)], n=(0, 1, 0), mat="enamel_black", asm=a)
        lib.box(f"rh_foot_{sd}{k}", 2.1150, 2.1720, yc - .0140, yc + .0140, zf, zf + .0018, mat="enamel_black", asm=a, bevel=.0006)
        T.allen(f"rh_screw_{sd}{k}", (px, s * (c + y) - s * e * .0018, pz), (0, -s * e, 0), .0068, a, mat="zinc", h=.0042)
        lib.ring(f"rh_sleeve_{sd}{k}", (px, s * (c + y) + s * e * .0018, pz), (px, yc - s * e * .0013, pz), .0070, .0040, seg=24, mat="brass", asm=a)
        for j, x in enumerate((2.1300, 2.1580)):
            T.allen(f"rh_tap_{sd}{k}{j}", (x, yc, zf + .0018), (0, 0, 1), .0036, a, mat="zinc", h=.0018, washer=.0050)
    return a


def straps(sd, s, parent):
    """Strap 808-40/7 that holds the backrest up, with the snap fastener 9 [F: brown leather on BaT-165]."""
    a = Asm(f"rear_strap_{sd}", "Backrest strap", "interior", info={"Closed with": "Snap fastener"}, parent=parent, out=(0, 0, 1))
    c, w = (Y0 + Y1) / 2, (Y1 - Y0) / 2

    def P(y, h, d):
        q = B0 + h * EH + d * ED
        return np.array([q[0], s * (c + y), q[1]])
    A = [P(w - .030, H - .014, .0560), P(w - .006, H - .004, .0480), P(w + .012, H + .004, .0300), P(w + .024, H + .006, -.0040), P(w + .030, H + .004, -.0340)]
    M = np.array(T.smooth_path(A, 8))
    up = np.array([EH[0] * .4, 0, EH[1]])
    t = np.gradient(M, axis=0)
    n = np.cross(t, up)
    n /= np.linalg.norm(n, axis=1, keepdims=True)
    b = np.cross(n, t)
    b /= np.linalg.norm(b, axis=1, keepdims=True)
    lib.loft(f"rs_strap_{sd}", [[tuple(m + p * u + q * v) for u, v in lib.rect2d(-.0012, .0012, -.0105, .0105, .0011)] for m, p, q in zip(M, n, b)], mat="strap_tan", asm=a)
    for k, i in enumerate((4, len(M) - 5)):
        sg = -1 if n[i] @ np.append(ED, 0)[[0, 2, 1]] < 0 else 1
        lib.lathe(f"rs_snap_{sd}{k}", [(0, .0030), (.0040, .0028), (.0066, .0018), (.0072, .0002), (0, 0)], origin=tuple(M[i] + n[i] * sg * .0011), axis=tuple(n[i] * sg), seg=24, mat="chrome", asm=a)
    return a


def build():
    for sd, s in (("L", -1), ("R", 1)):
        cushion(sd, s)
        b = backrest(sd, s)
        hinges(sd, s, b)
        straps(sd, s, b)
