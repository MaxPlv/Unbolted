"""Porsche 911 SC (1983, USA): sports seats of 1981-83 (catalogue 808-25, 808-30, 808-35).

Shape by the photos of BaT-165 (nos 129, 130, 148, 152, 168, 209, 226) [F]: cushion with cross pleats and a smooth nose between two separate
side rolls, backrest in one piece with the head rest, an insert with cross pleats. Main sizes from the factory side view [D], details [S].
Every seat is built in its own frame: x, z as on the car, y from the middle of the seat, + away from the tunnel.
"""
import math
import numpy as np
from mathutils import Vector
from carkit import lib
from carkit.lib import Asm
from . import kit as T
from . import soft as Q
from .panel import round_poly

YS = .3100                                                          # middle of the seat [F]: .294 driver, .313 passenger, head rests .293-.300 (BaT-165 nos 187, 188, solved cameras)
YR = .0100                                                          # the rails sit this much further out than the seat: the tunnel stands in the way [E]
RAIL = .2000                                                        # rails 400 apart [P]
Z_RAIL = .2465                                                      # top of the supports on the floor
LEAN = math.radians(24.0)                                           # backrest [D]
B0 = np.array([1.4050, .3660])                                      # foot of the backrest's rear face
EH, ED = np.array([math.sin(LEAN), math.cos(LEAN)]), np.array([-math.cos(LEAN), math.sin(LEAN)])
H = .7450                                                           # length of the backrest with the head rest; [D] 726 is the standard seat, the sports one has .245-.261 above the insert [F BaT-165 nos 209, 9]
HI = .4870                                                          # top of the pleated insert
BEND = math.radians(17.0)                                           # the head rest leans that much less than the back: 15-16 deg in front in no. 209 with every set of anchors
_h = np.linspace(0, .80, 801)
_a = LEAN - BEND * (lambda t: t * t * (3 - 2 * t))(np.clip((_h - .3700) / .1800, 0, 1))
D_REF = .0850                                                       # lengths are kept on the front side, the rear one stretches
_c = np.stack([B0[0] + D_REF * ED[0] + np.r_[0, np.cumsum((np.sin(_a[1:]) + np.sin(_a[:-1])) / 2 * np.diff(_h))],
               B0[1] + D_REF * ED[1] + np.r_[0, np.cumsum((np.cos(_a[1:]) + np.cos(_a[:-1])) / 2 * np.diff(_h))]], 1)
HINGE = (1.3850, .4080)


def ip(x, X, Y):
    return np.interp(x, X, Y)


def _sm(X, Y):
    """Smooth curve through a table: monotone cubic."""
    from .surface import pchip
    X, Y = np.array(X, float), np.array(Y, float)
    return lambda q: pchip(X, Y, np.asarray(q, float))


TC = _sm([0, .06, .12, .25, .45, .55, .65, H], [.090, .100, .105, .098, .086, .087, .083, .074])             # depth in the middle
TB = _sm([0, .05, .12, .22, .32, .40, .48, .56, H], [.104, .128, .156, .176, .170, .132, .101, .090, .075])  # depth of the side rolls
WD = _sm([0, .06, .15, .25, .33, .385, .44, .50, .56, .65, .69, H], [.186, .205, .236, .252, .248, .226, .190, .167, .150, .127, .115, .101])
WI = _sm([0, .12, .25, .40, .50], [.142, .150, .144, .119, .101])


def front(u, h):
    """Depth of the cover at the distance u from the middle (without the pocket of the insert)."""
    u = np.abs(u)
    w, a = float(WD(h)), float(WI(h))
    q = np.clip((u - a) / (w - a), 0, 1)
    b = np.where(q < .58, np.sin(np.pi / 2 * np.minimum(q / .58, 1)) ** 1.15, 1 - .16 * ((q - .58) / .42) ** 2)
    d = TC(h) + (TB(h) - TC(h)) * b
    return d * np.maximum(1 - np.minimum(u / w, 1) ** 9, 0) ** (1 / 7)


class Seat:
    def __init__(self, sd, s):
        self.sd, self.s = sd, s

    def p(self, x, y, z):
        return (float(x), self.s * (YS + float(y)), float(z))

    def car(self, xz, y):
        xz = np.asarray(xz, float)
        return np.stack([xz[..., 0], self.s * (YS + np.broadcast_to(y, xz.shape[:-1])), xz[..., 1]], -1)

    def back(self, y, h, d):
        """point of the backrest: across, up along it, forward from its rear face."""
        y, h, d = np.broadcast_arrays(np.asarray(y, float), np.asarray(h, float), np.asarray(d, float))
        a = np.interp(h, _h, _a)
        lo = np.minimum(h, 0)[..., None] * EH
        return self.car(np.stack([np.interp(h, _h, _c[:, 0]), np.interp(h, _h, _c[:, 1])], -1) + lo + (d - D_REF)[..., None] * np.stack([-np.cos(a), np.sin(a)], -1), y)

    def n_back(self):
        return np.array([ED[0], 0, ED[1]])

    # ------------------------------------------------------------------------------------------------ cushion 808-35
    def cushion(self):
        sd, s = self.sd, self.s
        a = Asm(f"seat_cushion_{sd}", "Seat cushion", "interior", info={"Cover": "Black leather"}, out=(0, 0, 1))
        P = Q.closed_curve([(1.328, .386), (1.255, .390), (1.170, .400), (1.080, .415), (.995, .432), (.930, .441), (.888, .430), (.867, .400), (.864, .362), (.876, .322), (.910, .3005),
                            (1.000, .2980), (1.180, .2980), (1.316, .2985), (1.341, .318), (1.343, .362)], 16)
        _, d = Q.by_length(P, [0])
        top = 1.322 - .990                                          # length of the pleated field: 7 pleats, the rest is smooth [F]
        seams = np.linspace(.010, top + .012, 8)
        st = np.unique(np.r_[np.arange(0, top + .05, .0017), np.linspace(top + .05, d[-1], 70)[:-1]])
        L, _ = Q.by_length(P, st)
        N = Q.normals2(L)
        W = .1740 - .0120 * np.clip((L[:, 0] - .90) / .43, 0, 1)
        up = Q.pleat(st, seams)
        rings = []
        ends = Q.round_ends(.014)
        V = [(-1, e, i) for e, i in ends] + [(v, 0, 0) for v in np.linspace(-.86, .86, 13)] + [(1, e, i) for e, i in ends[::-1]]
        for v, e, i in V:
            y = v * W - math.copysign(e, v) * (abs(v) == 1)
            k = np.clip((1 - np.abs(y) / W) / .10, 0, 1) ** .6
            sag = -.0050 * (1 - (y / W) ** 2) * np.clip((L[:, 1] - .37) / .03, 0, 1)
            q = L + N * ((up * k + sag) - i)[:, None]
            rings.append(self.car(q, y))
        Q.skin(f"sc_cover_{sd}", rings, a)
        for j, c in enumerate(seams[1:]):        # two rows of thread in every seam
            for g in (-.0042, .0042):
                q, _ = Q.by_length(P, [c + g])
                i = int(np.argmin(np.abs(st - c - g)))
                w = .1740 - .0120 * np.clip((q[0, 0] - .90) / .43, 0, 1) - .012
                y = np.linspace(-w, w, 24)
                line = self.car(q + N[i] * (up[i] - .0050 * (1 - (y / (w + .012)) ** 2))[:, None], y)
                Q.stitches(f"sc_thread_{sd}{j}{g > 0:d}", line, (N[i, 0], 0, N[i, 1]), a, L=.0050, gap=.0028)
        self.rolls(a)
        self.frame(a)
        return a

    def rolls(self, a):
        """Side rolls 808-35/6 over their foam 4: high at the front, thin where the backrest stands."""
        zt = _sm([.878, .930, 1.000, 1.080, 1.180, 1.270, 1.375], [.452, .474, .480, .468, .428, .390, .378])
        zb = _sm([.878, 1.375], [.2765, .2880])
        yc, hw = _sm([.878, 1.000, 1.200, 1.300, 1.375], [.2060, .2080, .2060, .1930, .1880]), _sm([.878, .960, 1.100, 1.220, 1.300, 1.375], [.036, .0415, .0410, .034, .0245, .0225])
        X0, X1 = .8800, 1.3750
        n = 40

        def sec(x):
            c, h = (zt(x) + zb(x)) / 2, (zt(x) - zb(x)) / 2
            f = np.clip((x - X0) / .085, 0, 1)
            r = np.clip((X1 - x) / .020, 0, 1)
            kh = max(1 - (1 - f) ** 2.3, 0) ** (1 / 2.3) * (.55 + .45 * max(1 - (1 - r) ** 2, 0) ** .5)
            kw = max(1 - (1 - f) ** 3.4, 0) ** (1 / 3.4) * (.55 + .45 * max(1 - (1 - r) ** 2, 0) ** .5)
            return float(c), float(h * kh), float(hw(x) * kw), float(yc(x))
        xs = np.unique(np.r_[X0 + .085 * (1 - np.cos(np.linspace(.04, np.pi / 2, 16))), np.linspace(.965, 1.350, 34), X1 - .020 * (1 - np.sin(np.linspace(0, np.pi / 2, 7)))])
        face = lambda x, z: (lambda c, h, w, y: y + w * max(1 - min(abs((z - c) / h), 1) ** 3.2, 0) ** (1 / 3.2))(*sec(x))                                       # noqa: E731
        for t, e in (("o", 1), ("i", -1)):
            rings = []
            for x in xs:
                c, h, w, y = sec(x)
                rings.append([self.p(x, e * (y + u), c + v) for u, v in T.rounded(max(w, .002), max(h, .002), 3.2, 44)])
                if e < 0:                                       # the inner one rests on the tunnel
                    rings[-1] = [(q[0], q[1], max(q[2], float(np.interp(abs(q[1]), [.0850, .0930, .1010, .1080], [.3040, .2920, .2640, .2200])))) for q in rings[-1]]
            Q.skin(f"sr_{t}_{self.sd}", rings, a)
            # seam with the piping: round the front and along the crest, over the outer face
            path = []
            for x in np.r_[np.linspace(.8900, .9300, 7), np.linspace(.945, 1.345, 34)]:
                c, h, w, y = sec(x)
                k = .55
                path.append(self.p(x, e * (y + w * k), c + h * (1 - k ** 3.2) ** (1 / 3.2) + .0002))
            Q.piping(f"sr_piping_{t}_{self.sd}", T.smooth_path(path, 3), .0019, a, "leather_rim", seg=8)
            # stitched oval panel on the outer face
            ov = round_poly([(.915, .312), (1.165, .318), (1.165, .420), (.915, .444)], .055, 14)
            ov = Q.resample(np.vstack([ov, ov[:1]]), .006)
            pts = [self.p(x, e * (face(x, z) + .0001), z) for x, z in ov]
            Q.piping(f"sr_oval_{t}_{self.sd}", pts, .0011, a, "leather_rim", seg=6)

    def frame(self, a):
        """Frame 808-35/2: tube, cross bars on the rails, zigzag springs, brackets with the hinges of the backrest."""
        sd = self.sd
        z = .2855
        loop = [self.p(x, y, z) for x, y in lib.rect2d(.905, 1.335, -.150, .150, .030)]
        lib.tube(f"sf_tube_{sd}", loop + [loop[0]], .0090, seg=12, mat="enamel_black", asm=a, cap=False)
        for k, x in enumerate((.9400, 1.3050)):
            lib.box(f"sf_bar_{sd}{k}", x - .016, x + .016, *sorted((self.s * (YS - .205), self.s * (YS + .225))), .2716, .2746, mat="enamel_black", asm=a, bevel=.0008)
        for k, x in enumerate(np.linspace(.965, 1.275, 6)):
            y = np.linspace(-.146, .146, 85)
            w = np.sin((y + .146) / .292 * 2 * np.pi * 5)
            pts = [self.p(x + .020 * math.copysign(abs(q) ** .6, q), v, .2925) for v, q in zip(y, w)]
            lib.tube(f"sf_spring_{sd}{k}", pts, .0017, seg=6, mat="steel_dark", asm=a, smooth=70)
        hx, hz = HINGE
        for t, e in (("o", 1), ("i", -1)):
            q = [(1.255, .2746), (1.350, .2746), (1.400, .330), (1.412, .400), (1.398, .432), (1.370, .432), (1.355, .398), (1.330, .345), (1.255, .305)]
            y = .2130
            T.pl(f"sf_bracket_{sd}{t}", [(u - hx, v - hz) for u, v in q], self.p(hx, e * y, hz), (1, 0, 0), (0, 0, 1), -.0020, .0020, holes=[(0, 0, .0060)], r=.008, mat="enamel_black", asm=a)
            lib.cyl(f"sf_pin_{sd}{t}", self.p(hx, e * (y - .0120), hz), self.p(hx, e * (y + .0045), hz), .0055, seg=20, edge=.001, mat="steel_brushed", asm=a)

    # ------------------------------------------------------------------------------------------------ backrest 808-30
    def backrest(self, parent):
        sd, s = self.sd, self.s
        a = Asm(f"seat_backrest_{sd}", "Seat backrest", "interior", info={"Cover": "Black leather"}, parent=parent, out=(0, 0, 1))
        hs = [(r[0], r[1]) for r in Q.round_ends(.012, 5)] + [(h, 0) for h in np.r_[np.linspace(.020, HI - .006, 52), HI - .0012, HI + .0012, np.linspace(HI + .006, H - .024, 22)]]
        hs += [(H - e, i) for e, i in Q.round_ends(.018, 6)[::-1]]
        rings = []
        for h, i in hs:
            w, wi = float(WD(h)), float(WI(min(h, HI)))
            q = np.r_[np.linspace(0, wi - .0030, 9), wi, wi + .0030, wi + .0030 + (w - wi - .0030) * np.sin(np.linspace(.04, np.pi / 2, 26))]
            d = front(q, h)
            if h < HI:
                d = np.where(q < wi - .001, TC(h) - .0270, np.where(q < wi + .001, TC(h) - .014, d))
            r = -.0100 * (1 - np.minimum(q / w, 1) ** 8)
            m, tt = float(TC(h)) / 2, float(TC(h)) / 2 + .005
            k = 1 - i / tt
            d, r, q = m + (d - m) * k, m + (r - m) * k, q * (1 - i / w)
            y = np.r_[-q[::-1], q[1:], q[:0:-1][1:], -q[1:-1]]
            D = np.r_[d[::-1], d[1:], r[:0:-1][1:], r[1:-1]]
            rings.append(self.back(y, h, D))
        Q.skin(f"sb_cover_{sd}", rings, a)
        # insert 6 over its foam 4 and the board 7
        seams = np.linspace(.010, HI, 9)[:-1]
        st = np.r_[np.arange(-.0130, HI - .0015, .0017), HI - .0015]
        prof = np.vstack([np.stack([st, TC(np.maximum(st, 0))], 1), [(HI - .001, float(TC(HI)) - .008), (HI - .002, float(TC(HI)) - .0255)], np.stack([np.linspace(HI - .010, -.0110, 24), TC(np.linspace(HI - .010, 0, 24)) - .0265], 1),
                          [(-.0150, float(TC(0)) - .020), (-.0150, float(TC(0)) - .007)]])
        N = Q.normals2(prof)
        up = np.zeros(len(prof))
        up[:len(st)] = Q.pleat(st, seams, bulge=.0050)
        ends = Q.round_ends(.009, 5)
        V = [(-1, e, i) for e, i in ends] + [(v, 0, 0) for v in np.linspace(-.88, .88, 13)] + [(1, e, i) for e, i in ends[::-1]]
        W = WI(np.clip(prof[:, 0], 0, HI)) - .0006
        rings = []
        for v, e, i in V:
            y = v * W - math.copysign(e, v) * (abs(v) == 1)
            k = np.clip((1 - np.abs(y) / W) / .10, 0, 1) ** .6
            q = prof + N * (up * k + .0050 * (y / W) ** 2 * (np.arange(len(prof)) < len(st)) - i)[:, None]
            rings.append(self.back(y, q[:, 0], q[:, 1]))
        Q.skin(f"sb_insert_{sd}", rings, a)
        for j, c in enumerate(seams[1:]):
            for g in (-.0042, .0042):
                i = int(np.argmin(np.abs(st - c - g)))
                w = float(WI(c)) - .012
                y = np.linspace(-w, w, 24)
                Q.stitches(f"sb_thread_{sd}{j}{g > 0:d}", self.back(y, c + g, TC(c + g) + up[i] + .0050 * (y / (w + .012)) ** 2), self.n_back(), a, L=.0050, gap=.0028)
        # piping: over the shoulders and the head rest, and round the rear face
        k = .925
        h = np.r_[np.linspace(.022, H - .030, 60)]
        side = [(k * float(WD(x)), x, float(front(k * float(WD(x)), x)) + .0004) for x in h]
        w = k * float(WD(H))
        arc = [(w * .985, H - .0165, float(TC(H)) * .90), (w * .93, H - .0070, float(TC(H)) * .86), (w * .80, H - .0022, float(TC(H)) * .84)]
        half = side + arc
        P = [tuple(self.back(*q)) for q in half] + [tuple(self.back(-y, x, d)) for y, x, d in half[::-1]]
        Q.piping(f"sb_piping_{sd}", P, .0026, a, "leather_rim", seg=8)
        rim = [(.955 * float(WD(x)), x, -.0052) for x in np.linspace(.020, H - .022, 50)] + [(.86 * float(WD(H)), H - .0100, -.0045)]
        P = [tuple(self.back(*q)) for q in rim] + [tuple(self.back(-y, x, d)) for y, x, d in rim[::-1]]
        Q.piping(f"sb_piping_rear_{sd}", P + [P[0]], .0024, a, "leather_rim", seg=8)
        # seams from the corners of the insert to the shoulders, gathered leather
        for t, e in (("o", 1), ("i", -1)):
            u, h = np.linspace(float(WI(HI)), .90 * float(WD(.565)), 14), np.linspace(HI, .565, 14)
            Q.piping(f"sb_dart_{sd}{t}", [tuple(self.back(e * x, y, float(front(x, y)) + .0001)) for x, y in zip(u, h)], .0011, a, "leather_rim", seg=6)
        self.release(a)
        return a

    def release(self, a):
        """Release of the backrest: rosette 808-30/13 with the grip 14, high on the outer flank at the rear."""
        sd = self.sd
        h, d = .3050, .0420
        y = float(WD(h)) - .0012
        O = self.back(y, h, d)
        eh, ed = (EH[0], 0, EH[1]), (ED[0], 0, ED[1])
        n = (0, self.s, 0)
        ring = lib.rect2d(-.0190, .0190, -.0320, .0320, .0060)
        T.pl(f"sb_rosette_{sd}", ring, O, ed, eh, 0, .0042, holes=[lib.rect2d(-.0125, .0125, -.0245, .0245, .0035)], n=n, mat="plastic_black", asm=a, bevel=.0008)
        T.pl(f"sb_rosette_floor_{sd}", lib.rect2d(-.0130, .0130, -.0250, .0250, .0035), O, ed, eh, .0002, .0012, n=n, mat="plastic_black", asm=a, bevel=0)
        # grip: a wedge, high at its lower end
        E, D_, N = np.array(eh), np.array(ed), np.array(n, float)
        sec = lambda v, t: [tuple(np.array(O) + E * v + D_ * q + N * z) for q, z in ((-.0112, .0012), (.0112, .0012), (.0112, t), (-.0112, t))]                       # noqa: E731
        lib.loft(f"sb_grip_{sd}", [sec(v, t) for v, t in ((-.0225, .0135), (-.0160, .0150), (.0060, .0070), (.0225, .0040))], mat="plastic_black", asm=a, bevel=.0012)
        q = [np.array(O) + E * v + D_ * u + N * (np.interp(v, [-.0160, .0060], [.0150, .0070]) + .0003) for u, v in ((-.0052, -.0110), (.0052, -.0110), (0, -.0015))]
        lib.tube(f"sb_grip_sign_{sd}", [tuple(x) for x in q] + [tuple(q[0])], .0004, seg=6, mat="gauge_white", asm=a)

    # ------------------------------------------------------------------------------------------------ rails and recliner 808-25
    def rails(self, parent):
        sd, s = self.sd, self.s
        z = Z_RAIL
        for t, e in (("o", 1), ("i", -1)):
            a = Asm(f"seat_rail_{t}_{sd}", "Seat rail with lever" if t == "i" else "Seat rail", "interior", info={"Fixed with": "M6 bolts"}, parent=parent, out=(0, 0, -1))
            y = e * RAIL + YR
            low = [(-.0145, 0), (.0145, 0), (.0145, .0150), (.0090, .0150), (.0090, .0128), (.0118, .0128), (.0118, .0024), (-.0118, .0024), (-.0118, .0128), (-.0090, .0128), (-.0090, .0150), (-.0145, .0150)]
            upp = [(-.0060, .0060), (-.0098, .0060), (-.0098, .0108), (-.0072, .0108), (-.0072, .0172), (-.0145, .0172), (-.0145, .0250), (.0145, .0250), (.0145, .0172), (.0072, .0172), (.0072, .0108),
                   (.0098, .0108), (.0098, .0060), (.0060, .0060)]
            for nm, sec, x0, x1, m in (("low", low, .9250, 1.3180, "zinc"), ("up", upp, .9150, 1.3080, "zinc")):
                lib.loft(f"rail_{nm}_{sd}{t}", [[self.p(x, y + e * u, z + v) for u, v in sec] for x in (x0, x1)], mat=m, asm=a, bevel=.0004)
            for k, x in enumerate((.9400, 1.3050)):
                T.bolt(f"rail_bolt_{sd}{t}{k}", self.p(x, y, .2746), (0, 0, 1), .0100, a, h=.0040, washer=.0062, wt=.0014)
            for k, x in enumerate((.9650, 1.2800)):
                T.allen(f"rail_screw_{sd}{t}{k}", self.p(x, y, z + .0024), (0, 0, 1), .0052, a, h=.0036)
            if t == "i":                                            # lever 2 with the grip 3
                P = [self.p(1.0600, y - .0205, z + .0150), self.p(.9300, y - .0205, z + .0150), self.p(.8750, y - .0180, z + .0180), self.p(.8500, y + .0050, z + .0330), self.p(.8420, y + .0480, z + .0460)]
                lib.tube(f"rail_lever_{sd}", P, .0038, seg=12, fillet=.018, mat="steel_brushed", asm=a)
                d = (Vector(P[4]) - Vector(P[3])).normalized()
                g = Vector(P[4])
                lib.lathe(f"rail_grip_{sd}", [(0, -.030), (.0066, -.030), (.0082, -.027), (.0092, .016), (.0080, .0205), (0, .0215)], origin=tuple(g), axis=tuple(d), seg=28, mat="plastic_black", asm=a)
                T.pl(f"rail_latch_{sd}", lib.rect2d(-.045, .045, -.0110, .0020, .002), self.p(1.0300, y - .0160, z + .0215), (1, 0, 0), (0, 1, 0), 0, .0020, mat="zinc", asm=a)
                lib.spring(f"rail_spring_{sd}", self.p(.9600, y - .0205, z + .0150), .0052, .0008, .024, turns=7, axis=(1, 0, 0), mat="zinc", asm=a)
                for k, x in enumerate((.9450, 1.0400)):
                    lib.ring(f"rail_lug_{sd}{k}", self.p(x - .002, y - .0205, z + .0150), self.p(x + .002, y - .0205, z + .0150), .0062, .0040, seg=20, mat="zinc", asm=a)

    def recliner(self, parent):
        sd, s = self.sd, self.s
        a = Asm(f"seat_recliner_{sd}", "Recliner knob and cover", "interior", parent=parent, out=(0, s, 0))
        hx, hz = HINGE
        O = self.p(hx, .2155, hz)
        eh, ed, n = (EH[0], 0, EH[1]), (ED[0], 0, ED[1]), (0, s, 0)
        lib.lathe(f"rc_spring_{sd}", [(.0230, .0010), (.0340, .0010), (.0340, .0026), (.0230, .0026)], origin=O, axis=n, seg=48, closed=True, mat="zinc", asm=a)
        body = [(-.0430, .0800), (-.0370, .0840), (.0370, .0840), (.0430, .0800), (.0430, 0)] + [(.0430 * math.cos(t), .0430 * math.sin(t)) for t in np.linspace(0, -math.pi, 25)[1:-1]] + [(-.0430, 0)]
        T.pl(f"rc_cover_{sd}", body, O, ed, eh, .0030, .0165, holes=[lib.circle2d(0, 0, .0365, 48)], n=n, mat="plastic_black", asm=a, bevel=.0030)
        T.pl(f"rc_cover_top_{sd}", lib.rect2d(-.0400, .0400, .0480, .0810, .004), O, ed, eh, .0160, .0230, n=n, mat="plastic_black", asm=a, bevel=.0045)
        # fluted wheel 10 with the cap 11
        flute = [((.0350 + .0011 * math.cos(24 * t)) * math.cos(t), (.0350 + .0011 * math.cos(24 * t)) * math.sin(t)) for t in np.linspace(0, 2 * math.pi, 192, endpoint=False)]
        T.pl(f"rc_wheel_{sd}", flute, O, ed, eh, .0040, .0300, n=n, mat="plastic_black", asm=a, bevel=.0014)
        lib.lathe(f"rc_cap_{sd}", [(0, .0332), (.0200, .0326), (.0290, .0312), (.0305, .0299), (0, .0299)], origin=O, axis=n, seg=56, mat="plastic_black", asm=a)
        for k, (u, v) in enumerate(((-.0230, .0560), (.0230, .0560))):
            p = Vector(O) + Vector(ed) * u + Vector(eh) * (v + .012) + Vector(n) * .0230
            T.allen(f"rc_screw_{sd}{k}", tuple(p), n, .0045, a, mat="enamel_black", h=.0022)
        # inner hinge: cover and collar screws 13
        b = Asm(f"seat_hinge_{sd}", "Backrest hinge, inner", "interior", parent=parent, out=(0, -s, 0))
        I = self.p(hx, -.2155, hz)
        T.pl(f"hg_cover_{sd}", body, I, ed, eh, .0030, .0110, n=(0, -s, 0), mat="plastic_black", asm=b, bevel=.0030)
        for k, v in enumerate((0, .0560)):
            p = Vector(I) + Vector(eh) * v + Vector((0, -s, 0)) * .0110
            T.allen(f"hg_screw_{sd}{k}", tuple(p), (0, -s, 0), .0080, b, h=.0050)


def supports():
    """Ledges of the seat rails on the floor, 801-10/1A and their mates at the tunnel [E]: 400 mm apart."""
    from carkit.lib import ASSEMBLIES
    from .tub import RIBS, floor_cells
    a = next((x for x in ASSEMBLIES if x.key == "body_shell"), None) or Asm("seat_supports", "Seat rail supports", "interior")
    for sd, s in (("L", -1), ("R", 1)):
        for t, e in (("o", 1), ("i", -1)):
            y = YS + YR + e * RAIL

            def sec(x):                                             # the feet step over the ribs of the floor instead of going through them
                lo, li = (.2195 - .0175 * float(floor_cells(np.array([x]), np.array([s * (y + u)]))[0]) for u in (.0285, -.0285))
                if e < 0:                                           # the inner one ends on the wall of the tunnel
                    return [(-.0310, Z_RAIL - .0014), (.0190, Z_RAIL - .0010), (.0240, lo), (.0330, lo), (.0330, lo + .0014), (.0250, lo + .0014), (.0200, Z_RAIL), (-.0310, Z_RAIL)]
                return [(-.0330, li), (-.0240, li), (-.0190, Z_RAIL - .0010), (.0190, Z_RAIL - .0010), (.0240, lo), (.0330, lo), (.0330, lo + .0014), (.0250, lo + .0014), (.0200, Z_RAIL), (-.0200, Z_RAIL),
                        (-.0250, li + .0014), (-.0330, li + .0014)]
            xs = sorted({.9150, 1.3300} | {round(r + d, 4) for q in RIBS for r in q[:2] for d in (-.005, -.0017, .0017, .005) if .9150 < r + d < 1.3300})
            lib.loft(f"seat_rail_support_{sd}{t}", [[(x, s * (y + u), z) for u, z in sec(x)] for x in xs], mat=INNER, asm=a, bevel=.0004)


from .body import INNER                                                                                                 # noqa: E402


def build():
    supports()
    for sd, s in (("L", -1), ("R", 1)):
        t = Seat(sd, s)
        c = t.cushion()
        t.backrest(c)
        t.rails(c)
        t.recliner(c)
