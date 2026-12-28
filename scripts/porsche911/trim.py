"""Porsche 911 SC (1983, USA): bumpers, aprons, spoiler, lamps, mouldings, antenna, mirrors' neighbours.

Catalogue sections 802-00, 802-05 (bumpers), 905-00, 905-05 (lamps), 810-00 (badges, sill mouldings), 904-00/20
(antenna). Contours: factory drawing 1979 SC [F]; everything the US car has different (bumper guards, sealed
beams, headlamp washers, turn signals in the bumper) - photos BaT-162 No 2, 4, 12, 14, 16, 18, 32 [F].
"""
import math
import numpy as np
from mathutils import Vector
from carkit import lib
from carkit.lib import Asm
from . import skins as K
from . import spec as C
from . import surface as S
from .body import SIDES, PAINT, INNER, P3, _pt, m_line, m_sheet, hexhead, screw
from .panel import Sheet, bead, edge_line, oval, rect, region, grow, half, union, round_poly


class Path:
    """Plan contour (y, x) of the right half, mirrored; s - length along it from the axis, metres."""
    def __init__(self, pts, front):
        P = np.array([(p[1], p[0]) for p in pts], float)
        # Catmull-Rom through the points (the mirrored one before the first)
        Q = np.vstack([P[1] * [1, -1], P, 2 * P[-1] - P[-2]])
        out = []
        for i in range(1, len(Q) - 2):
            p0, p1, p2, p3 = Q[i - 1:i + 3]
            for u in np.linspace(0, 1, 16, endpoint=False):
                out.append(.5 * (2 * p1 + (p2 - p0) * u + (2 * p0 - 5 * p1 + 4 * p2 - p3) * u ** 2 + (3 * p1 - p0 - 3 * p2 + p3) * u ** 3))
        out.append(P[-1])
        self.P = np.array(out)
        self.s = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(self.P, axis=0), axis=1))])
        self.L = self.s[-1]
        self.front = front

    def at(self, s):
        """point (x, y) and outward normal at s (negative s - left side)."""
        a = np.abs(s)
        f = lambda q: np.stack([np.interp(q, self.s, self.P[:, k]) for k in (0, 1)], -1)       # noqa: E731
        e = .012
        p, t = f(a), f(np.minimum(a + e, self.L)) - f(np.maximum(a - e, 0))
        n = np.stack([-t[..., 1], t[..., 0]], -1)
        n *= (-1 if not self.front else 1)
        n /= np.linalg.norm(n, axis=-1, keepdims=True)
        sg = np.where(np.asarray(s) < 0, -1, 1)
        p[..., 1] *= sg
        n[..., 1] *= sg
        return p, n

    def s_of(self, x=None, y=None):
        return float(np.interp(y, self.P[:, 1], self.s)) if y is not None else \
            float(np.interp(x, self.P[:, 0] * (1 if self.front else -1), self.s) if self.front else np.interp(-x, -self.P[:, 0], self.s))

    def sweep(self, sec, s0=None, s1=None, step=.012, wave=None):
        """Sheet: section [(n, z)] top to bottom along s0..s1. n - outwards."""
        s0, s1 = -self.L if s0 is None else s0, self.L if s1 is None else s1
        k = max(int(abs(s1 - s0) / step), 2)
        s = np.linspace(s0, s1, k + 1)
        p, n = self.at(s)
        sec = np.array(sec, float)
        G = np.zeros((len(s), len(sec), 3))
        w = np.zeros(len(s)) if wave is None else wave(s)
        amp = np.interp(sec[:, 0], [-.05, -.02], [0, 1]) if wave is not None else np.zeros(len(sec))
        for i in range(len(s)):
            G[i, :, :2] = p[i] + n[i] * (sec[:, :1] + (amp * w[i])[:, None])
            G[i, :, 2] = sec[:, 1]
        out = np.zeros_like(G)
        out[..., :2] = n[:, None]
        return Sheet.patch(G, out)


FB = Path([(0, -.932), (.250, -.9225), (.450, -.898), (.580, -.862), (.670, -.802), (.728, -.725), (.768, -.640), (.788, -.560),
           (.795, -.425)], True)
RB = Path([(0, 3.323), (.300, 3.319), (.480, 3.307), (.590, 3.281), (.662, 3.234), (.700, 3.170), (.716, 3.100), (.7215, 3.040),
           (.726, 2.925)], False)


def sec_(pts, r=.004, n=5):
    """rounded section line (open)."""
    q = [tuple(p) if len(p) == 3 else (p[0], p[1], r) for p in pts]
    # an open line: round only the inner corners
    res = [q[0][:2]]
    for a, b, c in zip(q, q[1:], q[2:]):
        A, B, C = np.array(a[:2]), np.array(b[:2]), np.array(c[:2])
        u, w = A - B, C - B
        lu, lw = np.linalg.norm(u), np.linalg.norm(w)
        rr = min(b[2], lu * .45, lw * .45)
        if rr < 1e-5:
            res.append(tuple(B))
            continue
        for t in np.linspace(0, 1, n):
            res.append(tuple((1 - t) ** 2 * (B + u / lu * rr) + 2 * t * (1 - t) * B + t * t * (B + w / lw * rr)))
    return res + [q[-1][:2]]


# ------------------------------------------------------------------------------------------------ front bumper
S_LAMP = FB.s_of(y=.576)
S_LAMP_E = FB.s_of(x=-.578)
S_BEL_F = FB.s_of(x=-.565)


def lean(sh):
    """The bellows and the bumper's ends lean: 26-32 further back at the top than at the bottom (1979 side drawing, photo 233) [F]."""
    k = np.clip((sh.V[:, 0] + .665) / .055, 0, 1)
    sh.V = sh.V + np.stack([.174 * (sh.V[:, 2] - .4580) * k * k * (3 - 2 * k), 0 * k, 0 * k], 1)
    return sh


def build_front_bumper():
    a = Asm("bumper_front", "Front bumper", "body", info={"Material": "Aluminum", "Mounting": "Two impact absorbers"}, out=(-1, 0, 0))
    top = [(-.105, .5385, 0), (-.050, .5320, .010), (-.0185, .5170, .016), (0, .4960, .014), (0, .4838, .0015), (-.0200, .4830, .002)]
    # niche for the moulding and the turn signals 62 high [F photos 4, 16]: a dark slit shows under the moulding
    bot = [(-.0200, .4215, .002), (0, .4207, .0015), (0, .4145, .008), (-.012, .4015, .012), (-.034, .3930, .010), (-.100, .3860, 0)]
    sk = lean(FB.sweep(sec_(top + bot), -S_BEL_F, S_BEL_F))
    sk.solid("bumper_f_skin", PAINT, a, thick=.0025, flange=.0026, inner=INNER)
    # rubber lip between the bumper and the body, all along the top (802-00/41) [F photo 32]
    b = Asm("bumper_front_seal", "Front bumper seal strip", "body", parent=a, out=(-.8, 0, .5))
    lean(FB.sweep(sec_([(-.140, .5405), (-.075, .5405), (-.0560, .5375), (-.0545, .5345)], .004), -S_BEL_F, S_BEL_F)).solid(
        "bumper_f_seal", "rubber", b, thick=.0025, flange=.0026)
    # protective moulding 802-00/5: L1148 x 50, insert 6
    m = Asm("moulding_front", "Front bumper moulding", "body", parent=a, out=(-1, 0, 0))
    s1 = S_LAMP - .0025
    FB.sweep(sec_([(-.0180, .4815), (.0040, .4815, .003), (.0125, .4745, .006), (.0145, .4560, .02), (.0125, .4380, .006), (.0040, .4310, .003),
                   (-.0180, .4310)]), -s1, s1).solid("moulding_f", "rubber_trim", m, thick=.004, flange=.018)
    FB.sweep(sec_([(-.0170, .4830), (-.0150, .4825, .001), (-.0150, .4220, .001), (-.0170, .4215)], .001), -s1, s1).solid("moulding_f_base", "plastic_black", m, thick=.0015, flange=.0016)
    for z in (.4765, .4360):
        FB.sweep(sec_([(.0060, z + .0012), (.0112, z + .0008), (.0112, z - .0008), (.0060, z - .0012)], .0005), -s1 + .004, s1 - .004).solid(
            f"moulding_f_line{z:.2f}", "plastic_black", m, thick=.001, flange=.0011)
    # turn signals 905-00/23, 26: wrap round the corner
    for sd, s, nm in SIDES:
        t = Asm("turn_signal_" + sd, "Front turn signal, " + nm, "body", parent=a, info={"US version": "with side marker"}, out=(-1, s * .6, 0))
        lens = sec_([(-.0170, .4818), (.0010, .4815, .002), (.0045, .4790, .003), (.0055, .4530, .02), (.0045, .4265, .003), (.0010, .4238, .002), (-.0170, .4235)])
        sm = FB.s_of(y=.722)
        for k, (u, w) in enumerate(((S_LAMP, sm - .0012), (sm + .0012, S_LAMP_E))):
            q = lean(FB.sweep(lens, u, w, .006))
            (q if s > 0 else q.mirror()).solid(f"turn_lens_{sd}{k}", "lamp_amber", t, thick=.0024, flange=.016)
            # prism ribs on the inner face
            for x in np.arange(u + .008, w - .006, .0062 if k else .0105):
                r = lean(FB.sweep(sec_([(.0022, .478), (.0030, .453, .02), (.0022, .428)]), x, x + .0024, .0024))
                (r if s > 0 else r.mirror()).solid(f"turn_rib_{sd}{k}", "lamp_amber", t, thick=.0022, flange=.0023)
        for k, q in enumerate(((S_LAMP + sm) / 2, (sm + S_LAMP_E) / 2)):        # bulbs 905-00/24
            p, n = FB.at(q)
            lib.cyl(f"turn_bulb_{sd}{k}", *[(p[0] - n[0] * d, s * (p[1] - n[1] * d), .4530) for d in (.0150, .0035)], .0075 - .0025 * k, seg=16, edge=.003, mat="lamp_clear", asm=t)
        h = lean(FB.sweep(sec_([(-.0050, .4784), (-.0150, .4776, .004), (-.0165, .4530, .01), (-.0150, .4274, .004), (-.0050, .4266)]), S_LAMP + .003, S_LAMP_E - .003))
        (h if s > 0 else h.mirror()).solid("turn_reflector_" + sd, "reflector", t, thick=.0015, flange=.0016)
        # rubber seal 905-00/25: the dark line round the lens
        for k, (u, w, z0, z1) in enumerate(((S_LAMP - .0012, S_LAMP_E + .0012, .4819, .4830), (S_LAMP - .0012, S_LAMP_E + .0012, .4218, .4234),
                                            (S_LAMP - .0014, S_LAMP - .0002, .4234, .4819), (S_LAMP_E + .0002, S_LAMP_E + .0014, .4234, .4819))):
            q = lean(FB.sweep(sec_([(-.0170, z1), (.0002, z1), (.0002, z0), (-.0170, z0)]), u, w, .006 if k < 2 else .0006))
            (q if s > 0 else q.mirror()).solid(f"turn_seal_{sd}{k}", "rubber", t, thick=.0005, flange=.0006)
        # four screws: one at each end of the front lens and of the side marker, at half height [F photo 35]
        for k, q in enumerate((S_LAMP + .010, sm - .012, sm + .012, S_LAMP_E - .010)):
            p, n = FB.at(q)
            screw(f"turn_screw_{sd}{k}", (p[0] + n[0] * .0052, s * (p[1] + n[1] * .0052), .4530), (n[0], s * n[1], 0), .0036, t, h=.0012)
    # headlamp washers on the bumper (US 1983: 904-20/11) [F photo 32]
    for sd, s, nm in SIDES:
        w = Asm("lamp_washer_" + sd, "Headlamp washer, " + nm, "body", parent=a, out=(-.5, 0, 1))
        p, n = FB.at(FB.s_of(y=.660))
        c = np.array([p[0] - n[0] * .032, s * (p[1] - n[1] * .032), .5235])
        lib.lathe("washer_f_base_" + sd, [(0, .004), (.0095, .004), (.0125, .0015), (.0130, -.0003), (0, -.0003)], origin=c, axis=(-.35, s * .38, 1), seg=28, mat="plastic_black", asm=w)
        lib.loft("washer_f_jet_" + sd, [[(c[0] + x, c[1] + y * k, c[2] + z) for y, z in ((-.007, .003), (.007, .003), (.005, .012), (-.005, .012))]
                                        for x, k in ((-.004, .7), (.008, 1.0))], mat="plastic_black", asm=w)
        lib.cyl("washer_f_hole_" + sd, (c[0] + .0075, c[1], c[2] + .0080), (c[0] + .0090, c[1], c[2] + .0080), .0014, seg=10, mat="steel", asm=w)
        lib.tube("washer_f_carrier_" + sd, [(c[0], c[1], c[2] - .0008), (c[0] + .01, c[1], c[2] - .035), (c[0] + .038, c[1], c[2] - .045), (c[0] + .06, c[1], c[2] - .045)], .008, mat="plastic_black", asm=w)
        d = np.array([.01, 0, -.0342]) / math.hypot(.01, .0342)
        lib.ring("washer_f_carrier_%s_pass" % sd, tuple(c + d * .0010), tuple(c + d * .0125), .0090, .0081, seg=28, mat="plastic_black", asm=w, bevel=0)      # the opening in the bumper
    # impact absorbers 802-00/13..19: pipe, absorber, stop, supporting bow
    for sd, s, nm in SIDES:
        d = Asm("absorber_front_" + sd, "Front impact absorber, " + nm, "body", parent=a, out=(-.4, 0, -.3))
        y, z = C.Y_ABSORBER * s, .4560        # outside the luggage compartment: its bracket 911 501 149/150 is welded to the inner fender [E]
        lib.cyl("absorber_f_pipe_" + sd, (-.845, y, z), (-.660, y, z), .0230, seg=28, edge=.002, mat="steel_dark", asm=d)
        lib.cyl("absorber_f_body_" + sd, (-.690, y, z), (-.450, y, z), .0275, seg=28, edge=.002, mat="zinc", asm=d)
        lib.cyl("absorber_f_stop_" + sd, (-.697, y, z), (-.689, y, z), .0325, seg=28, edge=.001, mat="rubber", asm=d)
        lib.box("absorber_f_plate_" + sd, -.8490, -.8440, y - .042, y + .042, z - .024, z + .024, mat="steel_dark", asm=d, bevel=.002)
        for u in (-.0325, .0325):
            hexhead(f"absorber_f_nut_{sd}{u:+.2f}", (-.8440, y + u, z), (1, 0, 0), .017, d, washer=.0088, h=.008)
        lib.box("absorber_f_bow_" + sd, -.588, -.492, y - .024, y + .024, z - .034, z - .029, mat="steel_dark", asm=d, bevel=.001)
        for u in (-.036, .036):
            hexhead(f"absorber_f_bolt_{sd}{u:+.2f}", (-.540 + u, y, z - .034), (0, 0, -1), .013, d, washer=.008)
    return a


def bellows(P, s0, s1, z0, z1, folds, s, name, asm):
    """802-00/46, 802-05/15: rubber accordion between the bumper's end and the body."""
    L = s1 - s0
    e = .0235 if P is FB else 0                             # flat ends of the front ones, 23 wide [F BaT-162 no. 233]
    wv = lambda q: np.where((q - s0 > e) & (s1 - q > e), .0080 * np.abs(np.sin(np.pi * folds * np.clip((q - s0 - e) / (L - 2 * e), 0, 1))) ** .7 - .006, -.003)      # noqa: E731
    c = (z0 + z1) / 2
    sh = P.sweep(sec_([(-.075, z1), (-.014, z1, .008), (.004, z1 - .016, .014), (.004, z0 + .018, .014), (-.016, z0, .010), (-.075, z0)], .01), s0, s1, L / folds / 10, wv)
    del c
    fit = lean if P is FB else lambda q: q                                                              # noqa: E731
    sh = fit(sh)
    (sh if s > 0 else sh.mirror()).solid(name, "rubber", asm, thick=.0025, flange=.0026)
    # end flanges
    for k, (u, w) in enumerate(((s0 - .004, s0 + max(e, .003)), (s1 - max(e, .003), s1 + (.010 if P is RB else .004)))):
        f = fit(P.sweep(sec_([(-.07, z1 + .001), (-.016, z1 + .001, .008), (-.0005, z1 - .016, .012), (-.0005, z0 + .018, .012), (-.018, z0 - .001, .010), (-.07, z0 - .001)], .01), u, w, .0035))
        (f if s > 0 else f.mirror()).solid(f"{name}_lip{k}", "rubber", asm, thick=.002, flange=.0021)


def ruled(top, bot, n=40, bulge=0.0, front=True, k=8, lip=0.0):
    """Sheet between two space curves (y, x, z) given on the right half; mirrored to both sides."""
    def curve(p):
        p = np.array([(q[1], q[0], q[2]) for q in p], float)
        Q = np.vstack([p[1] * [1, -1, 1], p, 2 * p[-1] - p[-2]])
        o = []
        for i in range(1, len(Q) - 2):
            a, b, c, d = Q[i - 1:i + 3]
            for u in np.linspace(0, 1, 12, endpoint=False):
                o.append(.5 * (2 * b + (c - a) * u + (2 * a - 5 * b + 4 * c - d) * u ** 2 + (3 * b - a - 3 * c + d) * u ** 3))
        o = np.array(o + [p[-1]])
        s = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(o, axis=0), axis=1))])
        q = np.linspace(0, s[-1], n)
        r = np.stack([np.interp(q, s, o[:, j]) for j in range(3)], 1)
        return np.vstack([r[:0:-1] * [1, -1, 1], r])
    A, B = curve(top), curve(bot)
    t = np.linspace(0, 1, k)[None, :, None]
    G = A[:, None] * (1 - t) + B[:, None] * t
    c = np.array([-.2 if front else 2.7, 0, .3])
    out = (A + B) / 2 - c
    out[:, 2] = 0
    out /= np.linalg.norm(out, axis=1, keepdims=True)
    G = G + out[:, None] * (bulge * np.sin(np.pi * t))
    if lip:                                                 # rolled lower edge, turned outward
        a = np.radians([25, 55, 85, 115, 145])[None, :, None]
        G = np.concatenate([G, B[:, None] + out[:, None] * lip * (1 - np.cos(a)) + np.array([0, 0, -1.0]) * lip * np.sin(a)], 1)
    return Sheet.patch(G, np.repeat(out[:, None], G.shape[1], 1))


def build_front_lower():
    # side pieces of the front apron 802-00/51: between the bellows and the wheel arch
    R = K.skin("R")
    pc = R.cut(K.nose_low).cut(lambda P: .174 * (P[:, 2] - .4580) - .4225 - P[:, 0]).cut(half(2, .3440)).without(K.arch_f)
    for sd, s, nm in SIDES:
        a = Asm("front_side_" + sd, "Front apron side piece, " + nm, "body", out=(-.3, s, 0))
        m_sheet(pc.cut(half(2, .5425, -1)), s).solid("front_side_skin_" + sd, PAINT, a, thick=.0011, flange=.016, inner="underseal")
        b = Asm("bellows_front_" + sd, "Front bumper bellows, " + nm, "body", out=(-.6, s, 0))
        bellows(FB, S_BEL_F + .003, FB.s_of(x=-.4265), .3750, .5410, 6, s, "bellows_f_" + sd, b)
        # nuts of the bellows inside: 4 per side, M5
        for z in (.40, .44, .48, .52):
            p, n = FB.at(S_BEL_F - .010)
            hexhead(f"bellows_f_nut_{sd}{z}", (p[0] - n[0] * .030 + .174 * (z - .4580), s * (p[1] - n[1] * .030), z), (-n[0], -s * n[1], 0), .008, b, washer=.006, h=.004)
        # piping between fender and side piece 802-00/60: bead D5
        x = np.linspace(-.4200, -.2900, 16)
        P, N = zip(*[_pt(R, u, .5438) for u in x])
        P, N = np.array(P), np.array(N)
        keep = K.arch_f(P) > .003
        P, N = P[keep], N[keep]
        bead("piping_f_" + sd, m_line((P, N, np.tile([0, 0, 1.0], (len(P), 1))), s), oval(.0018, .0025, 10, 0, .0006), PAINT, a, closed=False)
    # front apron 802-00/26
    a = Asm("front_apron", "Front apron", "body", out=(-1, 0, -.4))
    ap = ruled([(0, -.822, .3925), (.30, -.812, .3925), (.50, -.782, .3925), (.62, -.727, .3925), (.700, -.645, .3925), (.745, -.555, .3925), (.766, -.470, .3925), (.773, -.405, .3925)],
               [(0, -.748, .222), (.30, -.740, .222), (.48, -.715, .224), (.590, -.672, .230), (.665, -.602, .245), (.712, -.525, .246), (.741, -.455, .262), (.757, -.412, .296)],
               bulge=.010)
    hole = lambda y: (lambda P: np.maximum(np.hypot(np.abs(P[:, 1]) - y, P[:, 2] - .2990) - .0085, P[:, 0] + .6))      # noqa: E731
    ap = ap.without(K.arches)
    ap.without(hole(.130)).solid("front_apron_skin", PAINT, a, thick=.0012, flange=.012, inner="underseal")
    for s in (-1, 1):                                                              # two plugged holes [F photos 2, 4]
        i = np.argmin(np.abs(ap.V[:, 1] - s * .130) + np.abs(ap.V[:, 2] - .299))
        n = ap.N[i]
        p = ap.V[i] + [-(.299 - ap.V[i][2]) * n[2] / n[0], s * .130 - ap.V[i][1], .299 - ap.V[i][2]]
        lib.lathe(f"apron_plug{s}", [(0, .0026), (.008, .0024), (.0115, .0008), (.0115, 0), (.0082, 0), (.0082, -.006), (0, -.006)], origin=p, axis=n, seg=24, mat="plastic_black", asm=a)
    # front spoiler 802-00/35, black polyurethane; its ends rise as flaps along the wheel arch [F photos 4, 16]; 11 screws
    b = Asm("front_spoiler", "Front spoiler lip", "body", out=(-1, 0, -.7))
    sp = ruled([(0, -.757, .2350), (.30, -.749, .2350), (.48, -.724, .2370), (.590, -.681, .2430), (.672, -.610, .2520), (.724, -.530, .2650), (.752, -.470, .2920), (.778, -.427, .3400), (.7920, -.404, .3840)],
               [(0, -.788, .1770), (.30, -.779, .1770), (.48, -.752, .1770), (.602, -.705, .1770), (.686, -.626, .1750), (.737, -.538, .1720), (.760, -.480, .1710), (.770, -.450, .1740), (.776, -.434, .1850)],
               bulge=-.006)
    sp.without(K.arches).solid("front_spoiler_skin", "plastic_black", b, thick=.0045, flange=.024)
    for k in range(11):
        y = -.62 + k * .124
        i = np.argmin(np.abs(sp.V[:, 1] - y) + np.abs(sp.V[:, 2] - .2250) * 2)
        screw(f"spoiler_screw{k}", sp.V[i] - sp.N[i] * .0048, -sp.N[i], .0055, b)          # heads behind the lip: none is seen from outside [F photo 4]
    # fog lamps 905-05/15..31, hanging under the bumper
    for sd, s, nm in SIDES:
        f = Asm("fog_lamp_" + sd, "Fog lamp, " + nm, "body", out=(-1, 0, -.5))
        y, z, x = .518 * s, .3060, -.868                    # ring 176 x 80 [F photo 4]
        def box_(x0, w, h, r=.012):
            return [(x0, y + u, z + v) for u, v in lib.rect2d(-w / 2, w / 2, -h / 2, h / 2, r)]
        lib.loft("fog_body_" + sd, [box_(x + .012, .172, .076), box_(x + .035, .170, .074), box_(x + .055, .146, .064, .020), box_(x + .072, .120, .052, .020), box_(x + .076, .09, .036, .016)],
                 mat="plastic_black", asm=f, smooth=40)
        ring = lib.loft("fog_ring_" + sd, [box_(x + .016, .176, .080), box_(x + .002, .176, .080), box_(x - .002, .172, .076), box_(x - .002, .158, .064), box_(x + .012, .156, .062)], cap=False,
                        mat="plastic_black", asm=f, smooth=30)
        del ring
        lib.loft("fog_lens_" + sd, [box_(x + .0035, .157, .063), box_(x + .0005, .157, .063), box_(x - .0015, .147, .054, .010)], mat="lamp_clear", asm=f, smooth=40)
        lib.loft("fog_reflector_" + sd, [box_(x + .0060, .150, .062), box_(x + .025, .132, .052), box_(x + .045, .080, .040), box_(x + .047, .078, .038)], cap=False, mat="reflector", asm=f, smooth=60)
        for k in range(13):
            u = -.066 + k * .011
            lib.box(f"fog_rib_{sd}{k}", x + .0036, x + .0056, y + u - .0035, y + u + .0035, z - .027, z + .027, mat="lamp_clear", asm=f, bevel=.0008)
        lib.cyl("fog_bulb_" + sd, (x + .028, y, z), (x + .046, y, z), .0055, seg=14, edge=.002, mat="lamp_clear", asm=f)
        for u in (-.0833, .0833):
            screw(f"fog_screw_{sd}{u:+.2f}", (x - .0015, y + u, z), (-1, 0, 0), .0032, f, h=.0012)
        # bracket to the apron: tensioning plates, rubber base
        lib.cyl("fog_stud_" + sd, (x + .060, y, z + .030), (x + .060, y, z + .070), .006, seg=12, mat="zinc", asm=f)
        lib.cyl("fog_rubber_" + sd, (x + .060, y, z + .029), (x + .060, y, z + .040), .021, seg=24, edge=.002, mat="rubber", asm=f)
        lib.box("fog_bracket_" + sd, x + .040, x + .135, y - .022, y + .022, z + .040, z + .044, mat="plastic_black", asm=f, bevel=.001)
        hexhead("fog_nut_" + sd, (x + .060, y, z + .044), (0, 0, 1), .017, f, washer=.011, h=.008)
        lib.tube("fog_cable_" + sd, [(x + .074, y - s * .02, z), (x + .095, y - s * .025, z + .005), (x + .120, y - s * .02, z + .020)], .004, mat="rubber", asm=f)


# ------------------------------------------------------------------------------------------------ headlamps
def build_headlamps():
    """905-00: US sealed beams D178 in a painted ring, D250 at the fender and D204 at the glass."""
    n0 = np.array([K.LN[0], 0, K.LN[2]])
    n1 = np.array([-math.cos(math.radians(13)), 0, math.sin(math.radians(13))])
    for sd, s, nm in SIDES:
        c0 = np.array(P3(K.LC, s))
        c1 = np.array([-.6345, .640 * s, .6885])
        ey = np.array([0, 1.0, 0])
        u0, u1 = np.cross(ey, n0), np.cross(ey, n1)
        if u0[2] < 0:
            u0 = -u0
        if u1[2] < 0:
            u1 = -u1
        a = Asm("headlamp_ring_" + sd, "Headlamp trim ring, " + nm, "body", out=(-1, 0, .2))
        T = np.linspace(0, 2 * np.pi, 96, endpoint=False)

        def circ(c, u, r):
            return c + np.outer(np.cos(T), u) * r + np.outer(np.sin(T), ey) * r
        A, B = circ(c0 + n0 * .0010, u0, .1238), circ(c1, u1, .1065)
        G = []
        # cubic from the fender's direction to the roll at the opening
        for q in np.linspace(0, 1, 12):
            d0 = n0 * .040 * np.clip((A - B) @ -n1 / .05, .12, 1)[:, None]
            d1 = n1 * .026 * np.clip((A - B) @ -n1 / .05, .12, 1)[:, None]
            G.append((1 - q) ** 3 * A + 3 * (1 - q) ** 2 * q * (A + d0) + 3 * (1 - q) * q ** 2 * (B - d1) + q ** 3 * B)
        for r, h in ((.1056, .0018), (.1040, .0028), (.1024, .0022), (.1016, .0004), (.1012, -.006), (.1010, -.016)):
            G.append(circ(c1 + n1 * h, u1, r))
        G = np.array(G)
        G = np.concatenate([G, G[:, :1]], 1)
        lib_sheet(G, "headlamp_ring_skin_" + sd, PAINT, a, G - (c0 - n0 * .1) * np.ones_like(G), .0012)
        # three visible screws: top, outer side, bottom [F photo 32]
        for k, ang in enumerate((0, 90 * s + 8 * s, 180)):
            q = math.radians(ang)
            r = .1150
            d = u1 * math.cos(q) + ey * math.sin(q)
            i = int(round((q % (2 * np.pi)) / (2 * np.pi) * 96)) % 96
            P = (G[7, i] + G[8, i]) / 2
            t1, t2 = G[9, i] - G[6, i], G[7, (i + 1) % 96] - G[7, i - 1]
            nn = np.cross(t1, t2)
            nn /= np.linalg.norm(nn)
            if nn @ (P - c0 + n0 * .1) < 0:
                nn = -nn
            screw(f"headlamp_screw_{sd}{k}", P, nn, .0045, a, h=.0016)
        # rubber between ring and fender
        lib.loft("headlamp_gasket_" + sd, [circ(c0 + n0 * .0008, u0, .1252).tolist(), circ(c0 - n0 * .0030, u0, .1245).tolist(), circ(c0 - n0 * .0030, u0, .1200).tolist(),
                                           circ(c0 + n0 * .0008, u0, .1200).tolist()], cap=False, mat="rubber", asm=a, smooth=30)
        # unit: housing 905-00/16, retaining ring, sealed beam 14
        b = Asm("headlamp_" + sd, "Headlamp, " + nm, "body", info={"US version": "7-inch sealed beam"}, out=(-1, 0, .3))
        nb = np.array([-math.cos(math.radians(9)), 0, math.sin(math.radians(9))])
        c = c1 - n1 * .010 + np.array([0, 0, -.001])
        R0 = .0889
        # domed glass with the moulded pattern of a sealed beam
        rr = np.linspace(0, R0 - .0025, 40)
        th = np.linspace(0, 2 * np.pi, 145)
        ub = np.cross(ey, nb)
        ub = ub if ub[2] > 0 else -ub
        X, Y = np.outer(rr, np.cos(th)), np.outer(rr, np.sin(th))
        h = .019 * (1 - (rr / R0) ** 2)[:, None] * np.ones_like(X)
        pat = .0009 * np.abs(np.sin(np.pi * Y / .0085)) * (np.abs(X) < .066) + .0005 * (np.abs(((X + .5) / .022) % 1 - .5) > .46)
        fade = np.clip((R0 - .010 - rr) / .006, 0, 1)[:, None]
        Go = c + X[..., None] * ub + Y[..., None] * ey + (h)[..., None] * nb
        Gi = c + X[..., None] * ub + Y[..., None] * ey + (h - .0030 - pat * fade)[..., None] * nb
        lib_sheet(Go, "sealed_beam_glass_" + sd, "lamp_clear", b, np.ones_like(Go) * nb, 0)
        lib_sheet(Gi, "sealed_beam_pattern_" + sd, "lamp_clear", b, np.ones_like(Go) * -nb, 0)
        bowl = [(R0 - .002, -.002), (.080, -.018), (.068, -.036), (.050, -.052), (.028, -.062), (.010, -.065), (0, -.065), (0, -.068), (.030, -.066), (.053, -.055), (.071, -.039), (.083, -.020), (R0, -.002)]
        lib.lathe("sealed_beam_reflector_" + sd, bowl, origin=c, axis=nb, seg=72, closed=True, mat="reflector", asm=b)
        lib.lathe("sealed_beam_rim_" + sd, [(R0 - .0028, .0008), (R0 - .0010, .0022), (R0 + .0002, .0006), (R0 + .0002, -.004), (R0 - .0028, -.004)], origin=c, axis=nb, seg=96, closed=True,
                  mat="lamp_clear", asm=b)
        for k in range(3):                                  # retainer screws 905-00/20, three per lamp
            q = math.radians(90 + 120 * k)
            screw(f"headlamp_retainer_screw_{sd}{k}", c + (R0 + .0010) * (ub * math.cos(q) + ey * math.sin(q)) + nb * .0036, nb, .0030, b, h=.0012)
        lib.cyl("sealed_beam_filament_" + sd, c - nb * .040 + ey * .008, c - nb * .040 - ey * .008, .0016, seg=8, mat="steel", asm=b)
        for k in (-1, 1):
            lib.cyl(f"sealed_beam_post_{sd}{k}", c - nb * .064 + ey * .008 * k, c - nb * .040 + ey * .008 * k, .0011, seg=8, mat="steel", asm=b)
        lib.lathe("headlamp_retainer_" + sd, [(R0 - .0035, .0025), (R0 + .001, .0036), (R0 + .0055, .0020), (R0 + .0070, -.004), (R0 + .0070, -.009), (R0 + .0050, -.009), (R0 + .0045, -.001),
                                              (R0 - .0030, .0010)], origin=c, axis=nb, seg=96, closed=True, mat="steel_brushed", asm=b)
        # light-grey collar seen between the beam and the painted ring [F photo 32]
        lib.lathe("headlamp_collar_" + sd, [(R0 + .0065, -.008), (R0 + .0118, -.003), (R0 + .0128, -.004), (R0 + .0128, -.020), (R0 + .0065, -.020)], origin=c, axis=nb, seg=96, closed=True,
                  mat="plastic_grey", asm=b)
        # open at the back for the plug 905-00/6, closed by the dust cap 15 (lamps.py)
        lib.lathe("headlamp_housing_" + sd, [(.096, -.010), (.096, -.024), (.090, -.040), (.084, -.070), (.066, -.092), (.040, -.100), (.0205, -.100), (.0205, -.102), (.041, -.102), (.068, -.094),
                                             (.086, -.071), (.092, -.041), (.098, -.024), (.098, -.010)], origin=c, axis=nb, seg=72, closed=True, mat="plastic_black", asm=b)


def lib_sheet(G, name, mat, asm, out, thick):
    sh = Sheet.patch(G, out)
    if thick:
        return sh.solid(name, mat, asm, thick=thick, flange=thick * 1.01)
    return sh.obj(name, mat, asm)


# ------------------------------------------------------------------------------------------------ rear lamps
Y_REFL = .4350                                           # reflector 870 long [F photo 12; the drawing gives 863]


def build_rear_lamps():
    B, R = K.skin("B"), K.skin("R")
    band = region(np.array([(2.9328, K.Z_SEAM_R + .0140), (2.9865, K.Z_LAMP_TOP - .0025), (3.40, K.Z_LAMP_TOP - .0025), (3.40, K.Z_SEAM_R + .0140)]), "XZ")
    refl = lambda P: np.maximum(band(P), np.abs(P[:, 1]) - Y_REFL)                                       # noqa: E731
    a = Asm("rear_reflector", "Rear reflector panel", "body", info={"Lettering": "PORSCHE, black"}, out=(1, 0, 0))
    B.cut(refl).solid("refl_lens", "lamp_red", a, thick=.0026, flange=.014)
    B.cut(grow(refl, -.003)).offset(-.0100).solid("refl_back", "reflector", a, thick=.0015, flange=.0016)
    # prism grid in the outer fields left and right of the lettering
    letters(a, B)
    for s in (-1, 1):                                    # reflector fields beside the lettering: a raised frame and pins
        for k, (y0, y1) in enumerate(((.3365, .3395), (.3840, .3870))):
            q = B.cut(refl).cut(half(1, s * (y0 if s > 0 else y0), 1 if s > 0 else -1)).cut(half(1, s * y1, -1 if s > 0 else 1))
            q.offset(.0012).solid(f"refl_rib{s}{k}", "lamp_red", a, thick=.0020, flange=.0021)
    lens = lambda P: np.maximum(band(P), Y_REFL + .0040 - np.abs(P[:, 1]))                              # noqa: E731
    for sd, s, nm in SIDES:
        t = Asm("tail_lamp_" + sd, "Tail light, " + nm, "body", info={"Combines": "Tail, brake, turn, reverse, side marker"}, out=(1, s * .7, 0))
        L = R.cut(lens)
        parts = ((None, .5245, "lamp_red"), (.5245, .5580, "lamp_clear"), (.5580, None, "lamp_red"))   # [F photo 12]
        for k, (y0, y1, mt) in enumerate(parts):
            q = L
            if y0:
                q = q.cut(half(1, y0 + .0003))
            if y1:
                q = q.cut(half(1, y1 - .0003, -1))
            m_sheet(q, s).solid(f"tail_lens_{sd}{k}", mt, t, thick=.0028, flange=.012)
            # moulded ribs behind the glass
            for z in np.arange(.505, .588, .0090):
                r = q.cut(half(2, z)).cut(half(2, z + .0040, -1)).offset(-.0034)
                if r.F:
                    m_sheet(r, s).solid(f"tail_rib_{sd}{k}", mt, t, thick=.0016, flange=.0017)
        # housing 905-00/32: light inside, partitions, bulbs
        m_sheet(L.offset(-.0300), s).solid("tail_housing_" + sd, "reflector", t, thick=.002, flange=.012)
        for y in (.5010, .5340, .6050):
            w = L.cut(half(1, y - .0010)).cut(half(1, y + .0010, -1)).offset(-.0060)
            m_sheet(w, s).solid(f"tail_wall_{sd}{y:.2f}", "plastic_white", t, thick=.002, flange=.0230)
        for k, (y, z) in enumerate(((.466, .548), (.5175, .548), (.572, .548), (.645, .548))):
            i = np.argmin(np.abs(L.V[:, 1] - y) + np.abs(L.V[:, 2] - z))
            p, n = L.V[i], L.N[i]
            c = lambda h: P3(p - n * h, s)                                                              # noqa: E731
            lib.cyl(f"tail_bulb_{sd}{k}", c(.030), c(.012), .0085, seg=16, edge=.005, mat="lamp_clear", asm=t)
            lib.cyl(f"tail_socket_{sd}{k}", c(.0445), c(.027), .0078, seg=16, mat="brass", asm=t)
        # gasket 905-00/35
        P, N, O = edge_line(L, step=.010)
        bead("tail_gasket_" + sd, m_line((P, N, O), s), rect(.0003, .0040, -.012, .0010, .0008), "rubber", t)
        for y, z in ((.449, .550), (.573, .550), (.708, .550)):      # inner end, beside the white field, outer end [F photos 12, 70]
            i = np.argmin(np.abs(L.V[:, 1] - y) + np.abs(L.V[:, 2] - z))
            screw(f"tail_screw_{sd}{y:.2f}", P3(L.V[i], s), P3(L.N[i], s), .0036, t, h=.0012)
    P, N, O = edge_line(B.cut(refl), step=.012)
    bead("refl_gasket", (P, N, O), rect(.0002, .0024, -.012, .0008, .0006), "rubber", a)


def letters(a, B):
    """PORSCHE 664 x 34 [F photo 12]: strokes cut out of the skin itself, so that they follow its curve."""
    H, z0 = .0340, .5315
    w, gap, t = .0830, .0138, .0086
    X0 = -(7 * w + 6 * gap) / 2

    def bar(x0, x1, y0, y1):
        return (x0, x1, y0, y1)
    glyph = {
        "P": [bar(0, t, 0, H), bar(0, w, H - t, H), bar(w - t, w, H * .36, H), bar(0, w, H * .36, H * .36 + t)],
        "O": [bar(0, t, 0, H), bar(w - t, w, 0, H), bar(0, w, 0, t), bar(0, w, H - t, H)],
        "R": [bar(0, t, 0, H), bar(0, w, H - t, H), bar(w - t, w, H * .36, H), bar(0, w, H * .36, H * .36 + t), bar(w - t * 1.25, w, 0, H * .40)],
        "S": [bar(0, w, H - t, H), bar(0, w, H / 2 - t / 2, H / 2 + t / 2), bar(0, w, 0, t), bar(0, t, H / 2, H), bar(w - t, w, 0, H / 2)],
        "C": [bar(0, t, 0, H), bar(0, w, 0, t), bar(0, w, H - t, H)],
        "H": [bar(0, t, 0, H), bar(w - t, w, 0, H), bar(0, w, H / 2 - t / 2, H / 2 + t / 2)],
        "E": [bar(0, t, 0, H), bar(0, w, 0, t), bar(0, w, H - t, H), bar(0, w * .96, H / 2 - t / 2, H / 2 + t / 2)]}
    B = B.cut(lambda P: np.maximum.reduce([3.0 - P[:, 0], np.abs(P[:, 1]) - .3345, np.abs(P[:, 2] - .5485) - .024])).dense(6)
    for k, ch in enumerate("PORSCHE"):
        x = X0 + k * (w + gap)
        fs = []
        for x0, x1, y0, y1 in glyph[ch]:
            # rounded outer corners of O, C, S, P come from the small radius
            q = lib.fillet2d([(x + x0, z0 + y0, .0022), (x + x1, z0 + y0, .0022), (x + x1, z0 + y1, .0022), (x + x0, z0 + y1, .0022)], .002, 4)
            fs.append(region(np.array(q), "YZ", where=lambda P: P[:, 0] > 3.0))
        B.cut(union(*fs)).offset(.0004).solid(f"refl_letter{k}", "plastic_black", a, thick=.0008, flange=.0009)


# ------------------------------------------------------------------------------------------------ rear bumper
def build_rear_bumper():
    s_b = RB.s_of(x=3.070)
    a = Asm("bumper_rear", "Rear bumper", "body", info={"Material": "Aluminum", "Mounting": "Two impact absorbers"}, out=(1, 0, 0))
    RB.sweep(sec_([(-.110, .4960, 0), (-.045, .4940, .012), (-.012, .4850, .014), (0, .4680, .012), (0, .3760, .012), (-.013, .3600, .012), (-.040, .3510, .010), (-.105, .3480, 0)]),
             -s_b, s_b).solid("bumper_r_skin", PAINT, a, thick=.0025, flange=.0026, inner=INNER)
    # mouldings 802-05/9: from the guard round the corner
    for sd, s, nm in SIDES:
        m = Asm("moulding_rear_" + sd, "Rear bumper moulding, " + nm, "body", parent=a, out=(.8, s, 0))
        q = RB.sweep(sec_([(-.001, .4560), (.0070, .4555, .003), (.0135, .4490, .006), (.0150, .4270, .02), (.0135, .4050, .006), (.0070, .3985, .003), (-.001, .3980)]), RB.s_of(y=.4538), s_b - .006)
        (q if s > 0 else q.mirror()).solid("moulding_r_" + sd, "rubber_trim", m, thick=.004, flange=.008)
        screw("moulding_r_plug_" + sd, *(lambda pn: ((pn[0][0] + pn[1][0] * .0146, s * (pn[0][1] + pn[1][1] * .0146), .427), (pn[1][0], s * pn[1][1], 0)))(RB.at(RB.s_of(y=.555))), .0055, m, h=.0012)
        pn = RB.at(RB.s_of(y=.500))
        if s < 0:                                           # 802-05/11, qty 1: only on the left [F photo 12]
            lib.cyl("moulding_r_stopper_" + sd, tuple((pn[0][0] + pn[1][0] * .0120, s * (pn[0][1] + pn[1][1] * .0120), .427)), tuple((pn[0][0] + pn[1][0] * .0162, s * (pn[0][1] + pn[1][1] * .0162), .427)),
                    .0125, seg=32, edge=.0012, mat="rubber_trim", asm=m)
        b = Asm("bellows_rear_" + sd, "Rear bumper bellows, " + nm, "body", out=(.6, s, 0))
        bellows(RB, s_b + .003, RB.s_of(x=2.9295), .3450, .4915, 8, s, "bellows_r_" + sd, b)
        guard(sd, s, nm)
        d = Asm("absorber_rear_" + sd, "Rear impact absorber, " + nm, "body", parent=a, out=(.4, 0, -.3))
        # outboard of the engine bay's wall: the silencer fills the space between them, +-.49 [F BaT-165 No 300]; same height as in front [E]
        y, z = .4960 * s, .4560
        xb = RB.at(RB.s_of(y=.4960))[0][0] - .0035            # inner face of the bumper's skin
        lib.cyl("absorber_r_pipe_" + sd, (xb - .009, y, z), (3.140, y, z), .0210, seg=28, edge=.002, mat="steel_dark", asm=d)
        lib.cyl("absorber_r_body_" + sd, (xb - .062, y, z), (2.975, y, z), .0245, seg=28, edge=.002, mat="zinc", asm=d)
        lib.cyl("absorber_r_stop_" + sd, (xb - .063, y, z), (xb - .055, y, z), .0325, seg=28, edge=.001, mat="rubber", asm=d)
        ys = np.linspace(.4480, .5440, 13)                    # the plate follows the bumper's curve, below its rounded upper edge
        xs = [float(RB.at(RB.s_of(y=float(v)))[0][0]) - .0066 for v in ys]
        lib.prism("absorber_r_plate_" + sd, [(x, s * v) for x, v in zip(xs, ys)] + [(x - .007, s * v) for x, v in zip(xs[::-1], ys[::-1])], "XY", z - .034, z + .012, mat="steel_dark", asm=d, bevel=.0015)
        lib.box("absorber_r_bow_" + sd, 2.995, 3.026, y - .046, y + .046, z - .031, z - .026, mat="steel_dark", asm=d, bevel=.001)
        for u in (-.0335, .0335):
            hexhead(f"absorber_r_bolt_{sd}{u:+.2f}", (3.0105, y + u, z - .031), (0, 0, -1), .013, d, washer=.008)
    # apron 802-05/2 with the cut-out for the tail pipe on the left
    p = Asm("rear_apron", "Rear apron", "body", out=(1, 0, -.4))
    ap = ruled([(0, 3.272, .3500), (.30, 3.268, .3500), (.46, 3.256, .3500), (.560, 3.230, .3500), (.630, 3.180, .3500), (.678, 3.105, .3500), (.700, 3.020, .3500), (.7120, 2.935, .3495), (.7155, 2.9033, .3495)],
               [(0, 3.207, .2650), (.30, 3.203, .2650), (.44, 3.194, .2650), (.535, 3.171, .2645), (.600, 3.130, .2635), (.654, 3.067, .2625), (.684, 2.999, .2620), (.7030, 2.9175, .2614), (.7085, 2.8823, .2610)], n=90, bulge=.006, front=False, lip=.0035)
    # cut-out: open towards the bumper joint, steep outer edge, slanting inner edge [F BaT-162 no. 12, BaT-165 nos. 29, 31]
    hole = region([(-.6150, .3800), (-.5560, .3800), (-.5530, .3440), (-.5050, .2560), (-.5000, .2000), (-.6080, .2000), (-.6150, .3000)], "YZ", .008)
    pipe = lambda P: np.maximum(hole(P), 3.0 - P[:, 0])      # noqa: E731
    ap.without(pipe).solid("rear_apron_skin", PAINT, p, thick=.0012, flange=.010, inner="underseal")
    # piping 802-05/3 (black bead, 5 mm) between the bumper and the apron, eight M6 screws 802-05/4 from below
    c = np.array([(0, 3.272), (.30, 3.268), (.46, 3.256), (.560, 3.230), (.630, 3.180), (.678, 3.105), (.700, 3.020), (.7155, 2.912)])
    w = Asm("rear_apron_piping", "Rear apron piping", "body", parent=p, out=(1, 0, .3))
    line = [(float(x) + .0010, float(y), .3492) for y, x in np.vstack([c[:5], [(.676, 3.110), (.684, 3.075)]])]
    line = [(x, -y, z) for x, y, z in line[:0:-1]] + line
    lib.tube("piping_apron", line, .0025, seg=10, fillet=.05, fillet_n=8, mat="rubber", asm=w)
    for sd, s, _ in SIDES:
        for k, y in enumerate((.10, .33, .52, .665)):
            hexhead(f"rear_apron_screw_{sd}{k}", (float(np.interp(y, c[:, 0], c[:, 1])) - .0070, s * (y - (.006 if y > .6 else 0)), .3490), (0, 0, -1), .009, p, washer=.0055, h=.004)
    # heat protection 802-05/36, L735 W124, inside the bumper above the silencer; five screws 802-05/38
    h = Asm("rear_heat_shield", "Bumper heat shield", "body", parent=a, out=(-.3, 0, -1))
    Y, Zs = np.linspace(-.3675, .3675, 50), np.linspace(.3580, .4800, 10)
    G = np.stack([np.broadcast_to(np.interp(np.abs(Y), RB.P[:, 1], RB.P[:, 0])[:, None] - .100, (50, 10)), np.broadcast_to(Y[:, None], (50, 10)), np.broadcast_to(Zs, (50, 10))], -1)
    O = np.zeros_like(G)
    O[..., 0] = -1
    Sheet.patch(G, O).solid("heat_shield_skin", "alu_dull", h, thick=.0008, flange=.012)
    for k, y in enumerate(np.linspace(-.340, .340, 5)):
        hexhead(f"heat_shield_screw{k}", (float(np.interp(abs(y), RB.P[:, 1], RB.P[:, 0])) - .1008, float(y), .4680), (-1, 0, 0), .008, h, washer=.0060, h=.003)
    # seal 802-05/37 between the reflector, the lamps and the bumper: a black band seen from behind [F photo 12]
    u = Asm("bumper_rear_seal", "Rear bumper seal", "body", out=(1, 0, .4))
    V = K.skin("B").V
    V = V[(V[:, 0] > 2.95) & (np.abs(V[:, 2] - .5000) < .010) & (V[:, 1] >= 0)]
    yy = np.linspace(0, .655, 40)
    xx = np.array([np.average(V[:, 0], weights=1 / (.002 + np.abs(V[:, 1] - q)) ** 3) for q in yy])
    xx = np.convolve(np.pad(xx, 2, mode="edge"), np.ones(5) / 5, "valid")
    yy, xx = np.concatenate([-yy[:0:-1], yy]), np.concatenate([xx[:0:-1], xx])
    dx = np.gradient(xx, yy)
    nn = np.stack([np.ones_like(dx), -dx], 1) / np.hypot(1, dx)[:, None]
    sec = [(-.040, .4968), (.0055, .4968), (.0085, .4978), (.0092, .4996), (.0080, .5006), (.0040, .5010), (-.040, .5010)]
    k = np.interp(np.abs(yy), [.425, .450], [1, 0])              # under the tail lamps only the thin outer lip is left
    lib.loft("bumper_r_seal", [[(q + m[0] * (d if d > 0 else d * (.3 + .7 * w)), r + m[1] * (d if d > 0 else d * (.3 + .7 * w)), .4965 + (z - .4965) * (.3 + .7 * w)) for d, z in sec]
                               for q, r, m, w in zip(xx, yy, nn, k)], mat="rubber", asm=u)
    # lower rear side piece 801-35/10
    R = K.skin("R")
    q = R.cut(lambda P: np.maximum(P[:, 2] - .4875, 2.45 - P[:, 0])).without(K.arch_r)
    slant = lambda P: P[:, 0] - (2.8805 + (P[:, 2] - .261) * .2405)                             # joint with the apron
    q = q.cut(half(2, .3500)).cut(half(0, 2.9300, -1)) + q.cut(half(2, .3500, -1)).cut(slant)
    for sd, s, nm in SIDES:
        a = Asm("rear_side_" + sd, "Rear lower side panel, " + nm, "body", out=(.3, s, -.2))
        m_sheet(q, s).solid("rear_side_skin_" + sd, PAINT, a, thick=.0011, flange=.016, inner="underseal")
        x = np.linspace(2.600, 2.9250, 26)
        P, N = zip(*[_pt(R, u, .4888) for u in x])
        P, N = np.array(P), np.array(N)
        k = K.arch_r(P) > .003
        P, N = P[k], N[k]
        bead("piping_r_" + sd, m_line((P, N, np.tile([0, 0, 1.0], (len(P), 1))), s), oval(.0016, .0025, 10, 0, .0006), PAINT, a, closed=False)


def guard(sd, s, nm):
    """802-05/21: US bumper guard, W264 at the base, 175 at the face, H212; licence light in the inner flank [F]."""
    a = Asm("guard_rear_" + sd, "Rear bumper guard, " + nm, "body", out=(1, 0, 0), info={"US version": "with license plate light"})
    # The inner flank slopes, the outer one is upright; the underside runs down to the apron's edge
    # [drawing 1979: corners 3.405/.376 and 3.231/.275; F BaT-165 No 300: face .272-.449, base .200-.452].
    #       x      in     out    low    top    r
    form = ((3.203, .1970, .4500, .2660, .4990, .010), (3.262, .1970, .4530, .2960, .4990, .012), (3.322, .1970, .4530, .3280, .4990, .013), (3.350, .2226, .4520, .3435, .4985, .015),
            (3.380, .2500, .4505, .3610, .4980, .018), (3.396, .2640, .4480, .3715, .4960, .020), (3.4045, .2735, .4430, .3830, .4900, .021), (3.4085, .2840, .4330, .3960, .4790, .021))
    skin = lambda d: [[(x - (d if x > 3.39 else 0), s * u, v) for u, v in lib.rect2d(i + d, o - d, z0 + d, z1 - d, max(r - d, .004))][::int(s)] for x, i, o, z0, z1, r in form]      # noqa: E731
    g = lib.loft("guard_r_" + sd, skin(0), mat="rubber_trim", asm=a, smooth=50)
    # hollow, open toward the car; its flanks are cut to the contour of bumper and apron, so both stay whole behind it
    inn = skin(.0045)
    inn = [[(3.170, y, z) for _, y, z in inn[0]]] + inn
    prof = [(-.150, .5150), (-.0470, .5150), (-.0450, .4950), (-.0115, .4860), (.0010, .4685), (.0010, .3755), (-.0125, .3590), (-.040, .3500), (-.0480, .3480), (-.0740, .3080), (-.1135, .2650), (-.1200, .2500), (-.150, .2500)]
    con = []
    for u in np.linspace(.16, .49, 9):
        p, n = RB.at(RB.s_of(y=u))
        con.append([(p[0] + n[0] * d, s * (p[1] + n[1] * d), z) for d, z in prof][::int(s)])
    lib.boolean_cut(g, [lib.loft("gi", inn, bevel=0)])
    lib.boolean_cut(g, [lib.loft("gc", con, bevel=0)])
    license_light(sd, s, nm, a, g)


def license_light(sd, s, nm, parent, guard_ob):
    """905-05/5-9: pear-shaped lens with a dome, two screws; it lies on the sloping inner flank of the guard [figure 905-05; F No 300]."""
    from . import kit as T
    b = Asm("license_light_" + sd, "License plate light, " + nm, "body", parent=parent, out=(.6, -s, 0))
    c = Vector((3.3560, s * .2281, .4430))
    e = Vector((.7323, s * .6810, 0))                       # along the flank, to the rear
    n = Vector((.6810, -s * .7323, 0))                      # out of the guard, toward the plate
    up = Vector((0, 0, 1))
    at = lambda u, v, d=0: c + e * u + up * v + n * d       # noqa: E731
    SC = ((.0090, .0265), (.0105, -.0215))

    def pear(k):
        P = [(u + (r + k) * math.cos(q), v + (r + k) * math.sin(q)) for u, v, r in (*((*q, .0062) for q in SC), (-.0080, -.0060, .0165)) for q in np.linspace(0, 2 * math.pi, 48, endpoint=False)]
        P = sorted(P)
        cr = lambda o, a, b: (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])      # noqa: E731
        H = []
        for Q in (P, P[::-1]):
            h = []
            for q in Q:
                while len(h) > 1 and cr(h[-2], h[-1], q) <= 1e-12:
                    h.pop()
                h.append(q)
            H += h[:-1]
        return H

    D = (-.0055, -.0065)                                    # centre and radius of the dome
    R = .0158
    lib.boolean_cut(guard_ob, [lib.cyl("lh", at(*D, -.02), at(*D, .02), .0172, seg=40)])
    T.pl("license_gasket_" + sd, pear(.0012), c, e, up, .0002, .0016, holes=[(*D, .0166)], n=n, mat="rubber", asm=b, bevel=0)
    T.pl("license_body_" + sd, pear(0), c, e, up, .0016, .0026, holes=[(*D, .0120)], n=n, mat="plastic_black", asm=b, bevel=0)
    lib.lathe("license_cup_" + sd, [(0, -.0200), (.0100, -.0200), (.0145, -.0150), (.0150, .0020), (.0138, .0020), (.0134, -.0140), (.0092, -.0186), (0, -.0186)], origin=at(*D), axis=n, seg=40, mat="zinc", asm=b)
    lib.sphere("license_bulb_" + sd, at(*D, -.0040), .0050, seg=24, rings=14, mat="lamp_clear", asm=b)
    lib.cyl("license_socket_" + sd, at(*D, -.0186), at(*D, -.0075), .0044, seg=20, mat="brass", asm=b)
    h = .0128
    q = np.linspace(0, math.pi / 2, 12)
    out = [(R * math.sin(t), .0050 + h * math.cos(t)) for t in q]
    lib.lathe("license_dome_" + sd, out + [(R, .0030), (R - .0014, .0030)] + [((R - .0014) * math.sin(t), .0050 + (h - .0014) * math.cos(t)) for t in q[::-1]], origin=at(*D), axis=n, seg=56, mat="lamp_clear", asm=b, smooth=50)
    T.pl("license_lens_" + sd, pear(-.0004), c, e, up, .0027, .0050, holes=[(*D, R - .0002)], n=n, mat="lamp_clear", asm=b, bevel=.0005)
    # the hood inside the dome keeps the light off the traffic behind; the ribbed window faces the plate
    for k in range(4):
        w = -.0085 + .0030 * k
        T.pl(f"license_rib_{sd}{k}", lib.rect2d(-.0090, .0050, -.0007, .0007, .0003, 2), at(D[0], D[1] + w), e, up, .0050, .0085, n=n, mat="tape_white", asm=b, bevel=0)
    for k, (u, v) in enumerate(SC):
        screw(f"license_screw_{sd}{k}", tuple(at(u, v, .0050)), tuple(n), .0030, b, h=.0011)


# ------------------------------------------------------------------------------------------------ sills, film, antenna
def build_sides():
    R = K.skin("R")
    for sd, s, nm in SIDES:
        a = Asm("sill_moulding_" + sd, "Rocker panel trim, " + nm, "body", out=(0, s, -.1))
        x = np.linspace(.402, 1.872, 80)
        P, N = zip(*[_pt(R, u, .3050) for u in x])
        P, N = np.array(P), np.array(N)
        N = N * [0, 1, 0]
        N /= np.linalg.norm(N, axis=1, keepdims=True)
        line = m_line((P, N, np.tile([0, 0, 1.0], (len(P), 1))), s)
        bead("sill_cover_" + sd, line, [(-.0230, -.004), (-.0230, .0030), (-.0200, .0060), (.0195, .0060), (.0225, .0040), (.0230, -.004)], "trim_black", a, closed=False)
        bead("sill_rubber_" + sd, line, [(-.0150, .0050), (-.0145, .0110), (-.0100, .0145), (0, .0155), (.0100, .0145), (.0145, .0110), (.0150, .0050)], "rubber_trim", a, closed=False)
        for k, i in enumerate((1, -2)):                     # end pieces 810-00/9, 10
            p = np.array(line[0][i])
            lib.loft(f"sill_end_{sd}{k}", [[(p[0] + d * (-1 if k == 0 else 1), p[1] + s * u * q, p[2] + v * q) for u, v in ((-.004, -.0232), (.0072, -.0215), (.0168, -.010), (.0172, .010), (.0072, .0215), (-.004, .0232))]
                                             for d, q in ((-.012, 1.03), (.018, 1.03), (.026, .90))], mat="plastic_black", asm=a, smooth=35)
        for k in range(8):                                  # tapping screws 810-00/12 through the cover's lower lip
            i = 4 + k * 10
            screw(f"sill_screw_{sd}{k}", np.array(line[0][i]) + [0, s * .0058, -.0192], (0, s, 0), .0022, a, h=.0008)
        p, n = _pt(R, 1.420, .2500)                         # jack tube plug 810-00/17
        n = np.array([0, n[1], n[2]]) / np.hypot(n[1], n[2])
        q = Asm("jack_plug_" + sd, "Jack socket cover, " + nm, "body", out=(0, s, -.2))
        lib.loft("jack_plug_body_" + sd, [[(p[0] + u, s * (p[1] + n[1] * d - n[2] * v), p[2] + n[2] * d + n[1] * v) for u, v in lib.rect2d(-.037 * k, .037 * k, -.0245 * k, .0245 * k, .012)]
                                          for d, k in ((-.006, 1), (.0025, 1), (.0050, .92))], mat="rubber", asm=q, smooth=40)
        # black stone-guard film on the front of the rear fender [F photo 16]
        f = Asm("stone_guard_" + sd, "Stone guard film, " + nm, "body", out=(0, s, 0))
        film = region(round_poly([(1.672, .329), (1.750, .419), (1.820, .504), (1.875, .582, .08), (1.922, .625, .06), (2.030, .649, .004), (2.200, .600), (2.20, .20), (1.80, .20), (1.80, .329)], 0, 8), "XZ", where=K.side)
        m_sheet(R.cut(film).cut(half(2, .329)).without(grow(K.arch_r, .0012)).without(lambda P: K.torsion(P, .0400)).offset(.0004), s).solid("stone_film_" + sd, "film_black", f, thick=.0003, flange=.0004)


def build():
    build_front_bumper()
    build_front_lower()
    build_headlamps()
    build_rear_lamps()
    build_rear_bumper()
    build_sides()
