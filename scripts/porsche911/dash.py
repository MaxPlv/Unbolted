"""Porsche 911 SC (1983, USA): dashboard, catalogue sections 801-20/1..6, 809-00 and 809-05/1..13.

Heights and depths come from the factory's dimension sheet (spec.P_GAUGES). Everything across the car, the crease of the lower covers and
the leans were measured on six photos of two cars (BaT-165 nos 187, 188, 202, 203, BaT-162 nos 126, 127) solved together, scale = the radio's
104 mm between its knobs; +-4 mm. Diagram 809-00 gives the split of the covers and the small parts. Appearance: BaT-165.
"""
import math
import numpy as np
from mathutils import Vector
from carkit import lib
from carkit.lib import Asm
from . import spec as C
from . import kit as T
from .gauges import EY, EZ, EN, ROW, DROP, bore, centre, Ink
from .panel import Sheet, round_poly, region
from .body import door_line, inside_flange, lip_frames

W = .6620                                                    # half length: 1330 [S]
WP = .6390                                                   # the covers under the padding end inside the door seal, in front of the door's trim [F BaT-165 no. 160, 211]
G = Vector(C.P_GAUGES)
YC = C.P_GAUGES[1]
YS = C.P_STEER_J2[1]                                         # the column's axis, joint of the left and the middle cover
AL, AR = .2725, .2760                                        # gauge cover: its ends lie round the outer gauges [F]
V0, V1 = -.0615, .0920                                       # lower and upper edge on the face
ZO = -28 * DROP                                              # height of the outer gauges on the face
sst = lambda x: np.clip(x, 0, 1) ** 2 * (3 - 2 * np.clip(x, 0, 1))                                      # noqa: E731

# towards the left the hood stays under the glass and its rubber (5 to 10 below them), measured on the model
GLASS = np.array(T.smooth_path([(d, 0, v) for d, v in ((-.2800, .0150), (-.2600, .0210), (-.2450, .0270), (-.2300, .0390), (-.2150, .0520), (-.2000, .0600), (-.1800, .0690), (-.1600, .0770), (-.1300, .0890), (-.1000, .1050), (0, .1700), (.3000, .3400))], 6))[:, [0, 2]]


def arch(d):
    """Upper edge of the gauge cover over its length."""
    d = np.asarray(d, float)
    v = V0 + (V1 - V0) * np.clip(1 - np.abs(d / np.where(d < 0, AL, AR)) ** 3.6, 0, 1) ** .52
    v = np.minimum(v, np.interp(d, GLASS[:, 0], GLASS[:, 1]))
    r = np.where(d < 0, AL, AR) - .2250                      # round the outer gauge
    c = ZO + np.sqrt(np.maximum(r * r - np.maximum(np.abs(d) - .2250, -r) ** 2, 0))
    k = .0030
    return k * np.logaddexp(v / k, c / k)


def outline(grow=0.0, n=120):
    """Outline of the gauge cover, (across, up) on the face, from the lower left corner over the top to the lower right one."""
    a = np.linspace(-1, 1, n)
    d = np.sign(a) * (1 - (1 - np.abs(a)) ** 2.2) * np.where(a < 0, AL, AR)
    P = np.stack([d, arch(d)], 1)
    q = np.linspace(1, 0, 8)[:-1]
    lo = lambda s, e: np.stack([s * (e - .0100 * q ** 2), P[0 if s < 0 else -1, 1] + (V0 - P[0 if s < 0 else -1, 1]) * q], 1)          # noqa: E731
    P = np.vstack([lo(-1, AL), P, lo(1, AR)[::-1]])
    if not grow:
        return P
    Q = np.vstack([P[-1], P, P[0]])
    t = Q[2:] - Q[:-2]
    nrm = np.stack([-t[:, 1], t[:, 0]], 1) / np.maximum(np.hypot(*t.T), 1e-9)[:, None]
    return P + nrm * grow


# lower covers: two planes that meet in a crease; the lower one looks up by 18 degrees, the upper one down by 15 [F] ----------------------
class Facet:
    """Plane across the car through O, up along U; N looks out to the seats."""

    def __init__(self, O, U):
        self.O, self.U = Vector(O), Vector(U).normalized()
        self.N = Vector((self.U.z, 0, -self.U.x))

    def at(self, y, z, n=0.0):
        return self.O + EY * y + self.U * ((z - self.O.z) / self.U.z) + self.N * n

    def v(self, z):
        return (z - self.O.z) / self.U.z

    def on(self, y, z, n):
        """Point at the height z on the plane that lies n in front of this one."""
        return self.at(y, z - n * self.N.z, n)


Z0, ZK = .6985, .7625                                        # lower edge and crease
FA = Facet((.6645 + C.BACK, 0, Z0), (-.3162, 0, .9487))
FB = Facet(FA.at(0, ZK), (.2539, 0, .9672))


def facet(z):
    return FB if z >= ZK else FA


def L(y, z, n=0.0, f=None):
    """Point on the lower covers: across the car, height above the ground, out towards the seats."""
    return (f or facet(z)).at(y, z, n)


def panel(name, pts, holes, mat, a, t0=-.0030, t1=0.0, r=0.0, bevel=.0008, f=FA):
    """Flat piece on one of the planes, points as (y, z)."""
    q = [(y, f.v(z)) for y, z in pts]
    rounds = [(x[0], f.v(x[1]), x[2]) for x in holes if len(x) == 3]
    polys = [[(y, f.v(z)) for y, z in x] for x in holes if len(x) != 3]
    ob = T.pl(name, q, f.O, EY, f.U, t0, t1, holes=rounds, r=r, n=f.N, mat=mat, asm=a, bevel=0 if polys else bevel)
    if polys:
        T.safe_cut(ob, [T.pl(f"{name}_c{k}", x, f.O, EY, f.U, t0 - .02, t1 + .02, n=f.N) for k, x in enumerate(polys)])
    return ob


def bent(name, pts, holes, mat, a, n=0.0, thick=.0020, flange=.0070, inner=None, step=.0025):
    """Moulded cover that follows both planes, rounded in the crease; edges and openings are turned back. Points as (y, z)."""
    y0, y1 = min(p[0] for p in pts) - .004, max(p[0] for p in pts) + .004
    ys = np.linspace(y0, y1, int((y1 - y0) / step) + 1)
    e = .0040
    A, B, K = (np.array(FA.at(0, ZK - e)), np.array(FB.at(0, ZK + e)), np.array(FA.at(0, ZK)))
    prof = [np.array(FA.at(0, z)) for z in np.linspace(Z0 - .0450, ZK - e, 40)[:-1]] + [A * (1 - t) ** 2 + K * 2 * t * (1 - t) + B * t * t for t in np.linspace(0, 1, 7)] + [np.array(FB.at(0, z)) for z in np.linspace(ZK + e, .8160, 20)[1:]]
    prof = np.array(prof)
    Gd = np.broadcast_to(prof[None], (len(ys), *prof.shape)).copy()
    Gd[..., 1] = ys[:, None]
    sh = Sheet.patch(Gd, np.broadcast_to(np.array([1.0, 0, 0]), Gd.shape)).offset(n).cut(region(np.array(pts, float), "YZ"))
    for h in holes:
        if callable(h):
            sh = sh.without(h)
        elif len(h) == 3:
            y, z, r = h
            sh = sh.without(lambda P, y=y, z=z, r=r, u=facet(z).U.z: np.hypot(P[:, 1] - y, (P[:, 2] - z) / u) - r)
        else:
            sh = sh.without(region(np.array(h, float), "YZ"))
    return sh.solid(name, mat, a, thick=thick, flange=flange, inner=inner)


rec = lambda y0, y1, z0, z1, r=.003: round_poly([(y0, z0), (y1, z0), (y1, z1), (y0, z1)], r, 5)            # noqa: E731
grown = lambda q, d: (q[0] - d, q[1] + d, q[2] - d, q[3] + d)                                              # noqa: E731
# upper edge of the covers: high at the left end, low under the instruments, up again to the right of them [F]
TOP = np.array(T.smooth_path([(y, 0, z) for y, z in ((-.6800, .8060), (-.6300, .8060), (-.6000, .8058), (-.5810, .8026), (-.5670, .7970), (-.5340, .7760), (-.5150, .7715), (-.4950, .7690), (-.4650, .7670), (-.3000, .7670), (-.0750, .7670), (-.0450, .7673), (-.0200, .7705), (-.0030, .7770), (.0120, .7870),
                                                    (.0280, .7955), (.0450, .7995), (.0700, .8000), (.3000, .8000), (.6800, .8000))], 5))[:, [0, 2]]


def ztop(y):
    return np.interp(y, TOP[:, 0], TOP[:, 1])


def cover(y0, y1, d=0.0, lo=None, r=.0030):
    """Outline of a cover between y0 and y1 up to its upper edge."""
    z0, za, zb = Z0 if lo is None else lo, float(ztop(y0 + r)) - d, float(ztop(y1 - r)) - d
    a = [(math.sin(x) * r, math.cos(x) * r) for x in np.linspace(0, math.pi / 2, 5)]
    q = [(y0 + r - c, z0 + r - s) for s, c in a] + [(y1 - r + s, z0 + r - c) for s, c in a] + [(y1 - r + c, zb - r + s) for s, c in a]
    return q + [(float(y), float(z) - d) for y, z in TOP[::-1] if y0 + r + .0005 < y < y1 - r - .0005] + [(y0 + r - s, za - r + c) for s, c in a]


def _tab(rows, k=5):
    P = np.array(T.smooth_path([(a, 0, b) for a, b in rows], k))
    return lambda y: np.interp(y, P[:, 0], P[:, 2])


D = C.BACK
# The top of the padding [F BaT-165 nos 187, 188, 203, solved through the three cameras, 3 mm]: a crease runs from the hood of the gauges in a long S to the
# right end; ahead of it the pad is flat and goes under the rubber of the windscreen, behind it the roll stands 3 higher.
CREST = _tab([(0, .9355), (.034, .9285), (.060, .9225), (.100, .9180), (.153, .9145), (.230, .9105), (.340, .9050), (.450, .9015), (.550, .8955), (.600, .8950), (.670, .8945)])
CREST_L = _tab([(-.240, .9440), (-.180, .9440), (-.128, .9435), (-.078, .9420), (-.034, .9405), (0, .9355)])
FLAT = _tab([(-.240, .9420), (-.180, .9425), (-.128, .9417), (-.078, .9390), (-.034, .9375), (0, .9330), (.034, .9258), (.060, .9197), (.100, .9150), (.153, .9115), (.230, .9075), (.340, .9020), (.450, .8990), (.500, .8945), (.550, .8875), (.600, .8870), (.670, .8865)])
CREASE = _tab([(a, b + D) for a, b in ((-.260, .6200), (-.200, .6150), (-.180, .6120), (-.128, .6000), (-.078, .6050), (-.034, .6310), (0, .6520), (.034, .6690), (.060, .6770), (.100, .6810), (.670, .6810))])
# front edge: 1.5 under the rubber, measured on the model
FRONT = [0, .05, .10, .15, .20, .25, .30, .35, .40, .45, .50, .55, .60, .67], [.5040, .5050, .5069, .5098, .5157, .5245, .5381, .5507, .5692, .5916, .6168, .6499, .6676, .6676]
FRONT_Z = [0, .10, .15, .20, .25, .30, .35, .40, .45, .50, .55, .57, .585, .60, .62, .64, .67], [.9205, .9187, .9169, .9139, .9099, .9054, .8999, .8942, .8877, .8818, .8752, .8721, .8689, .8659, .8632, .8565, .8440]


# underside of the windscreen's rubber at its lower corners, measured on the model: y; its lowest point x, z; its rear edge x; how much higher it is free behind it
LIP = np.array([(.560, .6620, .8750, .6800, .030), (.580, .6790, .8730, .6980, .030), (.600, .6970, .8720, .7180, .030), (.610, .7090, .8730, .7345, .030), (.620, .7220, .8740, .7465, .028),
                (.625, .7290, .8740, .7540, .020), (.630, .7370, .8740, .7600, .012), (.636, .7460, .8755, .7680, .004), (.640, .7490, .8765, .7720, .000)]).T


def flare(y):
    """The ends of the padding rise behind the rubber to the lining of the pillars and reach further back there [F BaT-165 nos 160, 187, 188, 202, 207: the corner
    at .772, .637, .893 through three cameras, 3 mm]."""
    return float(sst((abs(y) - .5600) / .0550))


def tip(y):
    """Close to the pillar the rear edge gets sharp."""
    return float(sst((abs(y) - .5850) / .0450))


def x_nose(y):
    return X_NOSE + .0260 * flare(y) + .0140 * tip(y)


def under_lip(x, y, z):
    """z, kept under the rubber near the lower corners of the windscreen; behind the rubber it is free."""
    x, y, z = np.broadcast_arrays(np.asarray(x, float), np.abs(np.asarray(y, float)), np.asarray(z, float))
    xl, zl, xr, up = [np.interp(y, LIP[0], r) for r in LIP[1:]]
    h = zl - .0020 + .56 * np.maximum(x - xl - .0030, 0) + up * sst((x - xr - .0010) / .0080) + .030 * (1 - sst((y - .5300) / .0250))
    k = .0012
    return np.where(y <= .5300, z, np.minimum(z, h) - k * np.log1p(np.exp(-np.minimum(np.abs(z - h) / k, 60))))


def x_front(y):
    return np.interp(np.abs(y), *FRONT)


def crease(y):
    return np.maximum(CREASE(y), x_front(y) + .0055)


def z_top(y):
    """Height of the padding's crest without the hood of the gauges."""
    y = float(y)
    if y >= 0:
        return float(CREST(y))
    o = .9240 - .150 * y * y + (float(CREST(-y)) - .9240 + .150 * y * y) * float(sst((-y - .5000) / .0500))
    return o + (float(CREST_L(y)) - o) * float(sst((y + .2400) / .0800))


def crest(y):
    """The same with the hood."""
    zt, d, k = z_top(y), y - YC, .010
    if not -AL < d < AR:
        return zt
    hz = G.z + float(arch(d)) + .0135
    return max(zt, zt + k * math.log1p(math.exp(min((hz - zt) / k, 60))) - k * math.log(2) * math.exp(-max(0, hz - zt) / k))


def top_z(x, y):
    """Height of the padding's top."""
    return under_lip(x, y, top_free(x, y))


def top_free(x, y):
    x, hz, x0, zf, xc = np.asarray(x, float), crest(y), float(x_front(y)), float(np.interp(abs(y), *FRONT_Z)), float(crease(y))
    w = float(sst((y + .2400) / .0900))
    f = zf + (float(FLAT(y)) - zf) * np.clip((x - x0) / (xc - x0), 0, 1)
    new = f + (hz - f) * (1 - (1 - np.clip((x - xc) / (.6950 + D - xc), 0, 1)) ** 2)
    new = new - .0035 * np.exp(-((x - xc) / .0011) ** 2) * float(sst((y + .2000) / .1000)) * float(1 - sst((y - .4200) / .1000))    # the seam is drawn into the foam, it fades out at both ends
    if w >= 1:
        return new
    zt = z_top(y)
    sink = float(np.interp(y, [-.570, -.535, -.500, -.450, -.410, -.370], [0, .0050, .0092, .0090, .0062, 0]))          # the padding gives way under the glass, 5 clear
    old = zt + (min(zf, zt) - zt) * (1 - sst((x - x0) / .030)) + (hz - zt) * sst((x - x0 - .010) / max(.6620 + D - x0 - .010, .012)) - sink * sst((.6920 + D - x) / .018)
    return old + (new - old) * w


def top_x(y, yn=None):
    """Stations from the glass to the nose, close together at the crease."""
    x0, xc, w, xn = float(x_front(y)), float(crease(y)), float(sst((y + .2600) / .0400)), x_nose(y if yn is None else yn)
    c = np.concatenate([np.linspace(x0, xc - .0040, 15), xc + np.array([-.0025, -.0013, -.0005, 0, .0006, .0015, .0027]), np.linspace(xc + .0040, xn, 12)])
    return np.linspace(x0, xn, 34) * (1 - w) + c * w


def z_low(y):
    """Lower edge of the padding: it lies on the upper edge of the covers."""
    return ztop(np.asarray(y)) + .0014


X_NOSE = .6980 + D                                             # here the top turns down into the face
# the face goes down and rolls under, forward to the covers [F BaT-165 no. 202, 203]; heights for a lower edge at .8015
ROLL = np.array(T.smooth_path([(x + D, 0, z) for x, z in ((.7180, .8750), (.7160, .8450), (.7060, .8200), (.6940, .8085), (.6760, .8035), (.6535, .8015))], 8))[:, [0, 2]]


def end_y(x, z):
    """Half length of the padding: a slanted cut closes its ends where the door's trim and its top roll come close [F BaT-165 no. 160]."""
    cut = .6120 + 1.3 * (.7220 + (np.asarray(z) - .8150) * .87 - np.asarray(x))
    cap = np.interp(x, [.640, .672, .690, .720], [W, .6500, .6380, .6350])
    up = np.minimum(cap, np.interp(x, [.640, .700, .750, .772], [.6170, .6265, .6335, .6360]))                        # over the seal the wall of the door opening stands nearer
    return np.maximum(np.minimum(np.minimum(cut, cap + (up - cap) * sst((np.asarray(z) - .8500) / .0100)), inside_flange(x, z)), .6000)


def drawn(y, x, z):
    """Station y of the padding, drawn in at its ends."""
    return y if abs(y) <= .56 else np.sign(y) * (.56 + (abs(y) - .56) * (end_y(x, z) - .56) / (W - .56))


def pad_z(P):
    """Height of the padding's upper side under the points P with its rounded rear edge; -1 behind it."""
    out = np.full(len(P), -1.0)
    for i, (x, y, _) in enumerate(np.asarray(P, float)):
        u = x - x_nose(y)
        if u < .0195:
            r = .0200 - .0110 * tip(y)
            out[i] = float(top_z(min(x, x_nose(y)), y)) - (r - math.sqrt(max(r * r - max(u, 0) ** 2, 0)))
    return out


def ends(a):
    """Flat D-shaped end faces of the padding, turned to the doors [F BaT-165 no. 160]."""
    V = skin().V.reshape(-1, 3)
    for sd, s in (("L", -1), ("R", 1)):
        q = V[np.abs(V[:, 1] - s * end_y(V[:, 0], V[:, 2])) < 1e-6][:, [0, 2]]
        X, Z = np.meshgrid(np.linspace(q[:, 0].min(), q[:, 0].max(), 60), np.linspace(q[:, 1].min(), q[:, 1].max(), 60), indexing="ij")
        G = np.stack([X, s * (end_y(X, Z) - .0003), Z], -1)
        N = np.stack([-(end_y(X + .002, Z) - end_y(X - .002, Z)) / .004, np.full_like(X, s), -(end_y(X, Z + .002) - end_y(X, Z - .002)) / .004], -1)
        Sheet.patch(G, N).cut(region(q, "XZ", grow=-.0044)).solid(f"dash_trim_end_{sd}", "dash_vinyl", a, thick=.0016, flange=.0016, inner="foam")


def skin(off=0.0):
    ys = np.unique(np.concatenate([np.linspace(-W, W, 221), np.linspace(-.6100, -.5100, 40), np.linspace(-W, -.6100, 14), np.linspace(.5300, W, 36), np.linspace(-.0300, .0500, 32), [YC - AL, YC + AR]]))
    Gd, O = [], []
    for y in ys:
        yn = float(drawn(y, .7700, .8900))
        xs, e, xn = top_x(y, yn), flare(yn), x_nose(yn)
        hz = float(crest(y)) if e <= 0 else float(under_lip(xn, yn, top_free(xn, y)))
        zt = under_lip(xs, drawn(y, xs, np.full(len(xs), .8900)), top_free(xs, y))
        a0 = math.atan(max(0.0, (hz - float(under_lip(xn - .0020, yn, top_free(xn - .0020, y)))) / .0020)) * min(e * 4, 1)        # the rounding takes over the slope of the top
        top = list(zip(xs, zt))
        r = .0200 - .0110 * tip(yn)
        rn = r / (1 + math.sin(a0))
        nose = [(xn + rn * (math.sin(a) + math.sin(a0)), hz + rn * (math.cos(a) - math.cos(a0))) for a in np.linspace(.12 - a0, math.pi / 2, 12)]
        zl = float(z_low(y))
        za, xl = min(.8750, hz - r - .004), float(FB.at(0, zl).x) + .0008
        s = (za - zl) / (.8750 - .8015)
        xr = .7060 + D
        face = [(x if x > xr else xr - (xr - x) * (xr - xl) / .0525, zl + (z - .8015) * s) for x, z in ROLL]
        face = [(x + .0260 * e * float(sst((z - .8420) / .0300)), z) for x, z in face]
        P = np.array(top + nose + face)
        t = np.gradient(P, axis=0)
        n = np.stack([-t[:, 1], t[:, 0]], 1) / np.hypot(*t.T)[:, None]
        P = P + n * off
        # the ends draw in where the door's trim and its top roll come close [F BaT-165 no. 160, 207]
        ye = drawn(y, P[:, 0], P[:, 1])
        Gd.append([(x, q, z) for (x, z), q in zip(P, np.broadcast_to(ye, len(P)))])
        O.append([(a, 0, b) for a, b in n])
    return Sheet.patch(np.array(Gd), np.array(O))


def in_gauges(grow):
    """Opening of the hood, seen along the car; under it nothing of the padding is left: the shelf of the gauge panel reaches down to the lower covers."""
    Q = [(YC + u, G.z + EZ.z * (v if v > V0 + .0005 + abs(grow) else -.1150)) for u, v in outline(grow)]
    return region(np.array(Q), "YZ", where=lambda P: P[:, 0] > (.6700 if grow > 0 and grow < .003 else .6300) + D)


VENT = (.0490, .2230, .8450, .8890)                          # opening of the centre nozzle: 182 x 52 over its frame [F]
DEF = {"L": (-.4460, -.1830), "R": (.1830, .4460)}           # covers of the defroster ducts: they follow the rubber of the glass, 267 long [F BaT-165 nos 187, 188]; left one mirrored [F BaT-162 no. 132]


def along(P):
    """(ahead of or behind the middle line of the defroster cover, across the car) -> x, y"""
    return [(float(x_front(y)) + .0290 + u, y) for u, y in P]


def slot(y0, y1, u, n=24):
    """Long outline round the middle line, half width u."""
    a, b = np.linspace(y0, y1, n), np.linspace(math.pi / 2, -math.pi / 2, 9)
    return along([(u, y) for y in a] + [(u * math.sin(t), y1 + u * .8 * math.cos(t)) for t in b][1:-1] + [(-u, y) for y in a[::-1]] + [(-u * math.sin(t), y0 - u * .8 * math.cos(t)) for t in b][1:-1])


def openings(sh, grow=0.0):
    sh = sh.without(region(np.array(rec(*VENT, .010)), "YZ", grow=grow, where=lambda P: P[:, 0] > .7000 + D))
    for y0, y1 in DEF.values():
        sh = sh.without(region(np.array(slot(y0 + .0120, y1 - .0120, .0130)), "XY", grow=grow, where=lambda P: P[:, 2] > .8600))
    return sh


HEATER = (-.1445, .0235, .7050, .7562)                       # opening for the heater's levers, its frame is 177 x 62 [F]
RADIO = (.0350, .2170, .7040, .7572)                         # 182 x 56 [F]
KNOBS = {"rear_window": .1110, "fog": .1610, "lighter": .2090}
KZ = .7830
SLOT = (.0372, .0783, .7670, .7886)
COL = (YS, .7346)


def col_hole(g=0.0):
    """Cut-out for the column, its lugs and the looms of its switches; hidden by the column cover, 77 x 71 there [E]."""
    return round_poly([(COL[0] + u * (.0362 + g), COL[1] + (v + (g if v > 0 else -g)) * FA.U.z) for u, v in ((-1, -.0290), (1, -.0290), (1, .0318), (-1, .0318))], .0140, 7)


LEFT = {"light": (-.5380, .7355), "hazard": (-.4820, .7355), "ignition": (-.4245, .7345)}
FUEL_KNOB = (-.6025, .7805)                                  # filler lid, 801-30/19
Y_LID = (.2330, .5355)                                       # lid of the glove box between the middle cover and the end piece
LOCK = (.2596, .7826)                                        # its lock, over the cut corner of the opening


def glove(g=0.0):
    """Opening of the glove box in the steel, grown by g: the upper corners are cut off [F BaT-162 no. 135]."""
    return round_poly([(.2475 - g, .7075 - g), (.5260 + g, .7075 - g), (.5255 + g, .7570 + .4 * g), (.5000 + .5 * g, .7925 + g), (.2920 - .5 * g, .7925 + g), (.2480 - g, .7570 + .4 * g)], .0080, 5)


BUFFERS = ((.2462, .7688), (.5268, .7705))                    # rubber stops of the lid beside the cut corners [F BaT-162 no. 135]
CATCH = rec(LOCK[0] - .0085, LOCK[0] + .0085, LOCK[1] - .0050, LOCK[1] + .0120, .0030)               # opening for the lock's wedge, under the striker
VENT_L = [(-.5965, .7580), (-.5745, .7612), (-.5465, .7005), (-.5710, .7005)]        # the side nozzles lean, mirrored [F BaT-162 nos 126, 134]
VENT_R = [(-y, z) for y, z in VENT_L]


def behind(h, n=-.0140):
    """Hole for a part that goes straight through the cover, where it meets the steel panel behind."""
    if len(h) == 3 and not hasattr(h[0], "__len__"):
        return (h[0], h[1] + n * facet(h[1]).N.z, h[2])
    d = n * facet(sum(q[1] for q in h) / len(h)).N.z
    return [(y, z + d) for y, z in h]


def metal():
    a = Asm("dash_metal", "Dashboard panel", "body", info="Welded steel carrier of the dashboard", out=(1, 0, 0))
    # under the hood of the gauges there is only padding: the steel ends ahead of it
    sh = openings(skin(-.0090), .004).without(in_gauges(.0040)).without(region([(YC - AL - .018, .60), (YC + AR + .018, .60), (YC + AR + .018, 1.1), (YC - AL - .018, 1.1)], "YZ", where=lambda P: P[:, 0] > .6300 + D))
    for k in ("fuel", "oil"):
        c, r = centre(k), bore(k) + .0060
        sh = sh.without(lambda P, c=c, r=r: np.where(P[:, 0] < .6820 + D, np.hypot(P[:, 1] - c.y, (P[:, 2] - c.z) - (P[:, 0] - c.x) * EN.z / EN.x) - r, 1.0))
    sh = sh.without(lambda P: np.minimum(end_y(P[:, 0], P[:, 2]) - .0040, .5920) - np.abs(P[:, 1]))                                             # behind the end faces of the padding
    sh.solid("dash_metal_top", "paint_inner", a, thick=.0010, flange=.0040, inner="paint_inner")
    # face behind the gauges
    pts = outline(-.0065)
    T.pl("dash_metal_face", pts, G - EN * .0120, EY, EZ, -.0012, 0, holes=[(ROW[k][0], -(115 - ROW[k][1]) * DROP, bore(k) + .0015) for k in ROW], n=EN, mat="black_paint", asm=a)          # [E] colour under the covers: not visible on the photos
    holes = [(*LEFT["light"], .0125), (*LEFT["hazard"], .0140), (*LEFT["ignition"], .0250), col_hole(.001), rec(*grown(HEATER, .001)), rec(*grown(RADIO, .001)), rec(*SLOT)] + [(y, KZ, .0130) for y in KNOBS.values()] + [VENT_L, VENT_R, (*FUEL_KNOB, .0050)]
    holes = [behind(h) for h in holes] + [glove(), CATCH] + [(*q, .0033) for q in BUFFERS]
    holes += [[(Y_LID[0], .64), (Y_LID[1], .64), (Y_LID[1], .6960), (Y_LID[0], .6960)], [(-.0600, .64), (.0690, .64), (.0690, .6930), (-.0600, .6930)]]          # free for the lid's hinge and for the ashtray
    free = ((SUNROOF[0], .0104, .0132, 0), (MIRROR[0], .0110, .0065, MIRROR[3]))
    holes += [lambda P, o=shelf(d, s), w=w, h=h: np.maximum(np.abs(P[:, 1] - o.y) - w, np.abs((P[:, 0] - o.x) * SU.x + (P[:, 2] - o.z) * SU.z) - h) for d, w, h, s in free] + [lambda P: in_lip(P, .0035)]          # bodies of the two switches
    bent("dash_metal_band", cover(-WP + .001, WP - .001, .0010, .6600), holes, "black_paint", a, n=-.0130, thick=.0010, flange=.0025, step=.0040)
    return a


def trim():
    a = Asm("dash_trim", "Dashboard top trim", "interior", info="Foam-filled pad covered in grained vinyl", out=(.4, 0, 1))
    sh = openings(skin()).without(in_gauges(.0020)).without(region([(YC - AL - .0010, .70), (YC + AR + .0010, .70), (YC + AR + .0010, .8180), (YC - AL - .0010, .8180)], "YZ", where=lambda P: P[:, 0] > .6300 + D))
    for k in ("fuel", "oil"):                                # room for the cans of the two instruments under the edge of the glass
        c, r = centre(k), bore(k) + .0030
        sh = sh.without(lambda P, c=c, r=r: np.where(P[:, 0] < .6820 + D, np.hypot(P[:, 1] - c.y, (P[:, 2] - c.z) - (P[:, 0] - c.x) * EN.z / EN.x) - r, 1.0))
    sh.solid("dash_trim_skin", "dash_vinyl", a, thick=.0030, flange=.0032, inner="foam", flange_if=None)
    ends(a)
    # roll round the hood over the gauges
    Q = outline()
    secs = []
    m = len(Q)
    for i, (u, v) in enumerate(Q):
        t = Vector((0, *(Q[min(i + 1, m - 1)] - Q[max(i - 1, 0)])))
        t.normalize()
        n = EY * -t.z + EZ * t.y
        p = G + EY * u + EZ * v
        k = float(sst((v - V0) / .0400))                     # at the lower ends it runs out into the padding
        prof = [(-.0140, -.0016), (0, .0004), (.0300, .0010), (.0345, .0030), (.0362, .0065), (.0345, .0105), (.0290, .0125), (.0140, .0110), (0, .0070), (-.0140, .0014)]
        secs.append([tuple(p + EN * (x * (.35 + .65 * k) if x > 0 else x) + n * h * (.6 + .4 * k)) for x, h in prof])
    lib.loft("dash_hood_roll", secs, mat="dash_vinyl", asm=a, smooth=60)
    # 5..9: clips along the glass, latches with nuts under the lower edge [K: 7, 7, 2, 7, 7]
    for k, y in enumerate((-.4400, -.3000, -.1470, .0500, .1470, .3600, .5200)):
        x = float(x_front(y)) + .0050
        z = float(top_z(x, y)) - .0045
        lib.lathe(f"dash_clip{k}", [(0, .0015), (.0060, .0010), (.0062, -.0005), (.0020, -.0015), (.0018, -.0120), (0, -.0140)], origin=(x, y, z), axis=(0, 0, 1), seg=20, mat="plastic_black", asm=a)
    for k, y in enumerate((-.6190, .6190)):
        p = Vector((.6700 + D, y, float(z_low(y)) + .0180))
        lib.box(f"dash_latch{k}", p.x - .0010, p.x, y - .0100, y + .0100, p.z - .0100, p.z + .0100, mat="zinc", asm=a, bevel=.0003)
        T.nut(f"dash_latch_nut{k}", (p.x - .0010, y, p.z), (-1, 0, 0), .008, a, h=.0045, bore=.0025, washer=.0065, stud=.004)
    return a


# under the instruments the gauge panel rolls forward to the lower covers; two switches sit on the roll, 903-05/6 and 809-10/19
# [F BaT-162 nos 125, 126; BaT-165 nos 173, 174, 202]
P0 = G + EZ * V0 - EN * .0010


def shelf_curve(d, n=17):
    """Section of the roll: from the lower edge of the panel's face to the upper edge of the covers."""
    p3 = FB.at(0, float(ztop(YC + d)) + .0004)
    p0 = Vector((P0.x, 0, P0.z))
    p1, p2 = p0 - EZ * .0100, p3 + Vector((.0085, 0, .0120))
    return [p0 * (1 - t) ** 3 + p1 * 3 * t * (1 - t) ** 2 + p2 * 3 * t * t * (1 - t) + p3 * t ** 3 for t in np.linspace(0, 1, n)]


_c = shelf_curve(-.1500, 101)
SM = _c[70]                                                  # middle of the sunroof switch
SU = (_c[50] - _c[88]).normalized()                          # up on the roll, towards the driver
SN = Vector((SU.z, 0, -SU.x))                                # out of it, down to the knees
SUNROOF, MIRROR = (-.1825, .0100, .0150, 0.0), (-.1280, .0105, .0062, .0030)      # place along the panel, half width and half height of the frames, up from the middle


def shelf(d, s=0.0, h=0.0):
    """Point on the roll: along the panel, up from its middle, out of it."""
    return SM + EY * (YC + d) + SU * s + SN * h


def switch_hole(name, d, w, h, deep=.0400, s=0.0):
    return T.pl(name, [(-w, -h), (w, -h), (w, h), (-w, h)], shelf(d, s), EY, SU, -deep, .02, n=SN)


HW = (.1780, -.0420)                                         # headlamp washer switch: frame 13 x 25 between speedometer and clock [F]
OXS, INTERVAL = (.0630, .0500), (.1710, .0430)               # warning lamp of the oxygen sensor, knob of the wiper's interval [F]


def gauge_cover():
    a = Asm("gauge_cover", "Gauge panel", "interior", info="Carries the five instruments in rubber rings", out=tuple(EN))
    holes = [(ROW[k][0], -(115 - ROW[k][1]) * DROP, bore(k) - .0002) for k in ROW]
    holes += [(*OXS, .0050), (*INTERVAL, .0042)]
    ob = T.pl("gauge_cover_plate", outline(-.0010), G, EY, EZ, -.0100, -.0010, holes=holes, n=EN, mat="dash_vinyl", asm=a, bevel=.0010)
    T.safe_cut(ob, [T.pl("gcut", [(HW[0] + u * .0052, HW[1] + v * .0108) for u, v in ((-1, -1), (1, -1), (1, 1), (-1, 1))], G, EY, EZ, -.02, .02, n=EN)])
    # its lower edge rolls forward to the lower covers
    secs = []
    for d in np.linspace(-AL + .0012, AR - .0012, 94):
        c = shelf_curve(d)
        q = [p + (Vector((0, 0, 0)) if i == 0 else Vector((0, 0, 0))) for i, p in enumerate(c)]
        t = [(q[min(i + 1, len(q) - 1)] - q[max(i - 1, 0)]).normalized() for i in range(len(q))]
        inn = [p + Vector((u.z, 0, -u.x)) * .0025 for p, u in zip(q, t)]                    # the back lies up and forward
        secs.append([tuple(p + EY * (YC + d)) for p in q + inn[::-1]])
    lip = lib.loft("gauge_cover_shelf", secs, mat="dash_vinyl", asm=a, smooth=50)
    # openings of the two switches; the foot of the sunroof switch runs in a notch down over the edge
    for q, (d, w, h, s) in (("s", (SUNROOF[0], .0084, .0128, 0)), ("m", (MIRROR[0], .0096, .0056, MIRROR[3]))):
        T.safe_cut(lip, [switch_hole(f"sc{q}", d, w, h, s=s)])
    T.safe_cut(lip, [switch_hole("scf", SUNROOF[0], .0070, .0110, s=-.0205)])
    return a


def defrosters():
    for sd, (y0, y1) in DEF.items():
        a = Asm(f"defroster_{sd}", f"Defroster cover, {'left' if sd == 'L' else 'right'}", "interior", out=(0, 0, 1))
        ys = np.linspace(y0 - .004, y1 + .004, 90)
        us = np.linspace(-.0175, .0175, 29)
        Gd = np.array([[(float(x_front(y)) + .0290 + u, y, float(top_z(float(x_front(y)) + .0290 + u, y)) + .0022) for u in us] for y in ys])
        sh = Sheet.patch(Gd, np.tile(np.array([0, 0, 1.0]), (*Gd.shape[:2], 1)))
        sh = sh.cut(region(np.array(slot(y0 + .0136, y1 - .0136, .0170)), "XY")).without(region(np.array(slot(y0 + .0190, y1 - .0190, .0085)), "XY"))
        rim = region(np.array(slot(y0 + .0170, y1 - .0170, .0110)), "XY")
        sh.solid(f"defroster_{sd}_frame", "dash_plastic", a, thick=.0020, flange=.0060, inner="dash_plastic", flange_if=lambda P, f=rim: f(P) < 0)
        for k, y in enumerate(np.linspace(y0 + .030, y1 - .030, 11)):
            x = float(x_front(y)) + .0290
            z = float(top_z(x, y))
            lib.box(f"defroster_{sd}_rib{k}", x - .0098, x + .0098, y - .0006, y + .0006, z - .0120, z - .0010, mat="dash_plastic", asm=a)


def nozzle():
    """10: front with a rounded rim, in it two sunk inserts 72 x 26 with five vanes each [F BaT-165 no. 189]; clips on top, gasket behind."""
    a = Asm("vent_centre", "Centre fresh air nozzle", "interior", info="Two swivelling halves, held by three clips", out=(1, 0, 0))
    y0, y1, z0, z1 = VENT
    x = X_NOSE + .0190
    fr = lambda g: rec(y0 - g, y1 + g, z0 - g, z1 + g, .010 + g * .5)                                           # noqa: E731
    ob = lib.prism("vent_centre_frame", fr(.0040), "YZ", x - .0010, x + .0045, mat="dash_plastic", asm=a, bevel=.0018)
    T.safe_cut(ob, [lib.prism("vc", fr(-.0030), "YZ", x - .02, x + .02)], keep=.05)
    ob = lib.prism("vent_centre_box", fr(-.0010), "YZ", x - .0800, x + .0010, mat="dash_plastic", asm=a)
    T.safe_cut(ob, [lib.prism("vc2", fr(-.0030), "YZ", x - .0780, x + .02)], keep=.02)
    ym, zm = (y0 + y1) / 2, (z0 + z1) / 2
    ins = ((.0600, .1320), (.1400, .2120))
    q = [rec(p, e, zm - .0130, zm + .0130, .0060) for p, e in ins]
    ob = lib.prism("vent_centre_face", fr(-.0032), "YZ", x - .0100, x - .0075, mat="dash_plastic", asm=a)
    T.safe_cut(ob, [lib.prism(f"vf{k}", p, "YZ", x - .03, x + .02) for k, p in enumerate(q)], keep=.2)
    lib.box("vent_centre_divider", x - .0080, x + .0030, ym - .0023, ym + .0023, z0 + .0030, z1 - .0030, mat="dash_plastic", asm=a, bevel=.0012)
    for k, y in enumerate((y0 + .0062, y1 - .0062)):
        lib.box(f"vent_centre_rib{k}", x - .0080, x + .0010, y - .0009, y + .0009, z0 + .0030, z1 - .0030, mat="dash_plastic", asm=a, bevel=.0006)
    for h, (p, e) in enumerate(ins):
        ob = lib.prism(f"vent_centre_insert{h}", rec(p + .0004, e - .0004, zm - .0126, zm + .0126, .0056), "YZ", x - .0300, x - .0035, mat="dash_plastic", asm=a, bevel=.0008)
        T.safe_cut(ob, [lib.prism("vi", rec(p + .0024, e - .0024, zm - .0106, zm + .0106, .0040), "YZ", x - .04, x + .02)], keep=.05)
        for k in range(5):
            y = p + (e - p) * (k + 1) / 6
            lib.box(f"vent_centre_vane{h}{k}", x - .0260, x - .0045, y - .0007, y + .0007, zm - .0108, zm + .0108, mat="dash_plastic", asm=a, bevel=.0004)
        lib.cyl(f"vent_centre_bar{h}", (x - .0160, p + .0020, zm), (x - .0160, e - .0020, zm), .0012, seg=12, mat="dash_plastic", asm=a)
        y = (p + e) / 2
        lib.box(f"vent_centre_tab{h}", x - .0060, x - .0005, y - .0016, y + .0016, zm - .0060, zm + .0060, mat="dash_plastic", asm=a, bevel=.0008)
    for k, y in enumerate((y0 + .020, ym, y1 - .020)):
        lib.box(f"vent_centre_clip{k}", x - .0500, x - .0360, y - .0055, y + .0055, z1 - .0016, z1 + .0048, mat="zinc", asm=a, bevel=.0005)
    for k, xx in enumerate((x - .0050, x - .0790)):
        g = lib.prism(f"vent_centre_gasket{k}", fr(.0010 if k == 0 else .0008), "YZ", xx - .0030, xx, mat="foam", asm=a)
        T.safe_cut(g, [lib.prism("vg", fr(-.0008), "YZ", xx - .02, xx + .02)], keep=.02)


def side_nozzles():
    """17, 18: slanted, on the lower plane; vanes with a thumb wheel in the middle, a dished field at either end [F BaT-162 nos 126, 134]."""
    for sd, Q, nm in (("L", VENT_L, "left"), ("R", VENT_R, "right")):
        a = Asm(f"vent_side_{sd}", f"Side fresh air nozzle, {nm}", "interior", out=tuple(FA.N))
        V = np.array([(y, FA.v(z)) for y, z in Q])
        e0, e1 = (V[0] + V[1]) / 2, (V[3] + V[2]) / 2        # upper and lower end
        Le = float(np.hypot(*(e1 - e0)))
        d = (e1 - e0) / Le
        w = np.array([-d[1], d[0]])
        c = (e0 + e1) / 2
        o, eu, ew = FA.O + EY * c[0] + FA.U * c[1], EY * d[0] + FA.U * d[1], EY * w[0] + FA.U * w[1]
        h = Le / 2
        b = abs(float((V[1] - V[0]) @ w)) / 2                # half width across the axis
        q = lambda u0, u1, v, r: round_poly([(u0, -v), (u1, -v), (u1, v), (u0, v)], r, 5)                                          # noqa: E731, B023
        pl = lambda nme, p, t0, t1, **k: T.pl(f"vent_side_{sd}_{nme}", p, o, eu, ew, t0, t1, n=FA.N, mat="dash_plastic", asm=a, **k)          # noqa: E731, B023
        m = h - .0165                                        # half length of the vanes' field
        ob = pl("frame", q(-h - .0012, h + .0012, b + .0010, .0050), .0012, .0040, bevel=.0010)
        T.safe_cut(ob, [T.pl("vs", q(-m, m, b - .0030, .0020), o, eu, ew, -.02, .02, n=FA.N)] + [T.pl("vr", q(*sorted((s * (m + .0024), s * (h - .0022))), b - .0030, .0036), o, eu, ew, -.02, .02, n=FA.N) for s in (-1, 1)], keep=.2)
        for k, s in enumerate((-1, 1)):                      # dished ends
            u0, u1 = sorted((s * (m + .0014), s * (h - .0012)))
            secs = []
            for t in np.linspace(0, 1, 9):
                u = u0 + (u1 - u0) * t
                g = -.0004 - .0030 * math.sin(math.pi * t)
                secs.append([tuple(o + eu * u + ew * v + FA.N * (n_ + g * (1 if n_ > -.001 else 1))) for v, n_ in ((-b + .0022, .0012), (b - .0022, .0012), (b - .0022, -.0008), (-b + .0022, -.0008))])
            lib.loft(f"vent_side_{sd}_dish{k}", secs, mat="dash_plastic", asm=a, smooth=50)
        # duct behind it, dark inside
        ob = pl("duct", q(-m - .0014, m + .0014, b - .0014, .0020), -.0240, -.0040, bevel=0)
        T.safe_cut(ob, [T.pl("vd", q(-m, m, b - .0030, .0016), o, eu, ew, -.0225, .02, n=FA.N)], keep=.03)
        for k, u in enumerate(np.linspace(-m, m, 9)[1:-1]):
            if k != 3:
                pl(f"slat{k}", [(u - .0006, -b + .0032), (u + .0006, -b + .0032), (u + .0006, b - .0032), (u - .0006, b - .0032)], -.0120, .0014, bevel=.0003)
        g = [((.0052 if j % 2 else .0046) * math.cos(j * math.pi / 14), (.0052 if j % 2 else .0046) * math.sin(j * math.pi / 14)) for j in range(28)]
        T.pl(f"vent_side_{sd}_thumb", g, o + FA.N * .0010, eu, FA.N, -.0032, .0032, n=ew, mat="dash_plastic", asm=a, bevel=.0003)


def in_lip(P, gap=.0025):
    """Ends of the lower covers: inside the flange that carries the door seal [F BaT-162 nos 165, 166]."""
    return inside_flange(P[:, 0], P[:, 2], gap) - np.abs(P[:, 1])


def cheek(sd, s, a):
    """End of the lower cover: vinyl along the cabin side of the flange up to the door seal and round its edge, no paint shows beside the dashboard
    [F BaT-165 nos 187, 188; BaT-162 nos 165, 166]."""
    E, U, M, R, _, f = lip_frames(door_line())
    i = np.flatnonzero(f)
    i = np.roll(i, -int(np.flatnonzero(~f[i - 1])[0]))
    i = i[(E[i, 2] > .6850) & (E[i, 0] < .7960)]
    rows = [(-.0019, .0004), (-.0019, -.0022), (-.0010, -.0034)] + [(u, -.0034) for u in np.linspace(.0008, .0520, 24)]
    W_ = [(E[k], (R[k] - E[k]) / np.linalg.norm(R[k] - E[k]), M[k], np.interp(E[k, 0], [.760, .772], [.95, 1.15]) * np.linalg.norm(R[k] - E[k])) for k in i]
    G = np.array([[e + u * min(a_, w) + m * b_ for a_, b_ in rows] for e, u, m, w in W_])
    N = np.array([[-u, -u - m * .3, -u - m] + [-m] * 24 for e, u, m, w in W_])
    N /= np.linalg.norm(N, axis=-1, keepdims=True)
    sh = Sheet.patch(G * [1, s, 1], N * [1, s, 1]).without(lambda P: P[:, 0] - .6062)
    top = lambda x: np.interp(x, [.742, .750, .760, .766, .772, .780], [.6366, .6388, .6400, .6390, .6376, .6384])               # noqa: E731  up to the rubber, further back under the pillar lining
    sh = sh.without(lambda P: np.maximum(.7420 - P[:, 0], -np.maximum(P[:, 2] - pad_z(P) - .0014, np.abs(P[:, 1]) - top(P[:, 0]))))    # from there on the lining of the windscreen pillar covers it
    sh.solid(f"dash_cover_cheek_{sd}", "dash_vinyl", a, thick=.0010, flange=0, inner="dash_vinyl")


def covers():
    # left, middle, end piece on the right; the lid of the glove box stands between them [809-00/11, 12]
    a = Asm("dash_cover_L", "Lower dashboard cover, left", "interior", out=tuple(FA.N))
    col = col_hole()
    y = YC + SUNROOF[0]
    foot = [(y - .0100, .7800), (y - .0075, .7630), (y + .0075, .7630), (y + .0100, .7800)]                    # notch for the foot of the sunroof switch [F BaT-165 no. 174]
    bent("dash_cover_L_plate", cover(-WP, YS - .0005), [(*LEFT["light"], .0105), (*LEFT["hazard"], .0125), (*LEFT["ignition"], .0235), VENT_L, (*FUEL_KNOB, .0042), foot, col, in_lip], "dash_vinyl", a, n=.0010, inner="foam")
    cheek("L", -1, a)
    a = Asm("dash_cover_C", "Lower dashboard cover, middle", "interior", info="Heater control, radio, warning lamps and three switches", out=tuple(FA.N))
    bent("dash_cover_C_plate", cover(YS + .0005, .2312), [rec(*HEATER), rec(*RADIO), rec(*SLOT, r=.0015), col] + [(y, KZ, .0105) for y in KNOBS.values()], "dash_vinyl", a, n=.0010, inner="foam")
    a = Asm("dash_cover_R", "Lower dashboard cover, right", "interior", out=tuple(FA.N))
    bent("dash_cover_R_plate", cover(.5372, WP), [VENT_R, in_lip], "dash_vinyl", a, n=.0010, inner="foam")
    cheek("R", 1, a)


def build():
    metal()
    trim()
    gauge_cover()
    defrosters()
    nozzle()
    side_nozzles()
    covers()
