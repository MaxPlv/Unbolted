"""Porsche 911 SC (1983, USA): trims of the rear part of the cabin (catalogue 807-05/7-17).

Side trim panels 12 with the ledge for the belt rosette, lock pillar covers 13, mouldings 14 under the quarter windows, back wall lining 8 with the shelf and
the two loudspeaker grilles 8A. Shapes by the picture of 807-05 and the photos of BaT-165 (nos 211, 227, 230, 231); the metal behind them is the body model.
"""
import math
import bmesh
import numpy as np
from carkit import lib
from carkit.lib import Asm
from . import fit
from . import kit as T
from . import soft as Q
from .belts import ROSETTE
from .body import _pt
from .bootfloor import step
from .panel import Sheet, region, round_poly

SIDES = (("L", -1), ("R", 1))
_i = lambda *k: (lambda x: np.interp(x, k[0::2], k[1::2]))                                                          # noqa: E731
Y_TOP = _i(1.70, .660, 1.79, .668, 1.90, .665, 2.00, .653, 2.12, .628, 2.22, .602, 2.30, .576, 2.36, .552)          # upper edge, clear of the window flange
Z_TOP = _i(1.70, .872, 2.00, .872, 2.12, .876, 2.22, .882, 2.30, .898, 2.36, .920)
ledge = lambda x: ROSETTE[2] + .150 * step((np.asarray(x, float) - 1.950) / .240)                                   # rises to the back wall in an S  # noqa: E731
Z_LOW = _i(1.700, .352, 1.712, .415, 1.760, .430, 1.900, .500, 2.050, .600, 2.230, .692)                            # lower edge climbs over the wheel housing
FRONT = _i(.35, 1.692, .47, 1.692, .60, 1.702, .66, 1.712, .76, 1.712, .80, 1.716, .88, 1.725)                      # x of the front face over z
METAL = _i(.35, .7470, .70, .7470, .76, .7390, .80, .7220, .84, .6890, .872, .6640)                                 # y of the door pillar over z
WALL = np.array([(2.2340, .5900), (2.2340, .7400), (2.2900, .8650), (2.3300, .9050), (2.5600, .9320)])              # back wall and shelf (x, z)
GAP = .0110                                                                                                         # board and padding of the back wall
N_T = 84


def relax(P, k):
    """Rounds the corners of an open polyline sampled evenly."""
    P = P.copy()
    for _ in range(k):
        P[1:-1] = P[1:-1] * .5 + (P[:-2] + P[2:]) * .25
    return P


def section(x):
    """Inner face of the side trim at x, from the lower edge to the window: (y, z), right side."""
    yt, zt, zl, zb = float(Y_TOP(x)), float(Z_TOP(x)), float(ledge(x)), float(Z_LOW(x))
    k = float(step((x - 1.88) / .24))                                                                      # in step with the wheel housing, whose wall begins at x 2.02
    yi = .6000 - .0380 * k
    P = np.array([(.5280, zb), (.5290, zb + .02), (yi - .030 - .004 * k, zl - .100), (yi - .008, zl - .030), (yi + .004, zl), (min(.6920, yt + .024 - .004 * k), zl), (min(.6860, yt + .018 - .010 * k), zl + .020), (yt, zt)])
    d = np.r_[0, np.cumsum(np.hypot(*np.diff(P, axis=0).T))]
    t = np.linspace(0, d[-1], 240)
    F = relax(np.stack([np.interp(t, d, P[:, 0]), np.interp(t, d, P[:, 1])], 1), 60)
    return Q.by_length(F, np.linspace(0, np.hypot(*np.diff(F, axis=0).T).sum() - 1e-6, N_T), closed=False)[0]


def wall_x(z):
    return np.interp(z, WALL[:4, 1], WALL[:4, 0])


def side_sheet():
    """Right side trim with its front face."""
    r = .0100
    xs = np.r_[np.linspace(0, .05, 12)[:-1], np.linspace(.05, .650, 74)]
    rows, out = [], []
    base = section(1.7120)
    n = np.gradient(base, axis=0)
    n = np.stack([-n[:, 1], n[:, 0]], 1) / np.hypot(*n.T)[:, None]                                                 # towards the cabin
    s = np.linspace(0, 1, N_T)
    xf = FRONT(base[:, 1])
    back = base - n * r
    ym = METAL(base[:, 1])
    zo = .85 * back[:, 1] + .15 * (base[0, 1] + (base[-1, 1] - base[0, 1]) * s)
    for k in np.linspace(1, 0, 8)[:-1]:
        rows.append(np.stack([xf, back[:, 0] + (np.maximum(ym, back[:, 0]) - back[:, 0]) * k, back[:, 1] + (zo - back[:, 1]) * k], 1))
        out.append((-1, -.05, 0))
    for a in np.linspace(math.pi / 2, 0, 6):
        p = base - n * r * (1 - math.cos(a))
        rows.append(np.stack([xf + r - r * math.sin(a), p[:, 0], p[:, 1]], 1))
        out.append((-1, -1, .3))
    for u in xs[1:]:
        x = 1.7120 + r + u
        f = 1 - step(u / .050)
        q = section(x)
        rows.append(np.stack([x + (xf - 1.7120) * f, q[:, 0], q[:, 1]], 1))
        out.append((0, -1, .5))
    G = np.array(rows)
    G = fit.clear(G, (0, -1, 0), gap=.0070, reach=.030, names=("housing_r_R", "housing_wall_R"), soft=16)              # past the rounded edge of the wheel housing
    O = np.repeat(np.array(out, float)[:, None], N_T, 1)
    sh = Sheet.patch(G, O)
    sh = sh.cut(lambda P: P[:, 0] - wall_x(np.minimum(P[:, 2], .905)) + GAP + .0010)           # ends at the lining of the back wall
    slot = [(ROSETTE[0] + u, ROSETTE[1] + v) for u, v in lib.rect2d(-.0270, .0270, -.0046, .0046, .0040, 5)]
    holes = [slot] + [[(ROSETTE[0] + e * .0305 + .0026 * math.cos(a), ROSETTE[1] + .0026 * math.sin(a)) for a in np.linspace(0, 2 * math.pi, 14, endpoint=False)] for e in (-1, 1)]
    for h in holes:
        sh = sh.without(region(h, "XY", where=lambda P: np.abs(P[:, 2] - ROSETTE[2]) < .020))
    return sh


def flip(sh, s):
    return sh if s > 0 else sh.mirror()


def side(R, sd, s):
    a = Asm(f"side_trim_{sd}", "Rear side trim panel", "interior", info={"Openings": "Seat belt"}, out=(0, -s, 0))
    R = R.without(lambda P: np.where(P[:, 0] < 1.76, np.hypot((P[:, 1] - .7210) / .0250, (P[:, 2] - .7960) / .0400) - 1, 1) * .025)      # room behind the recess in the lock pillar
    flip(R, s).solid(f"st_panel_{sd}", "vinyl_black", a, thick=.0026, flange=.0050, inner="board_black")
    # button pad in the upper field
    p, n = _pt(R, 1.8000, .8080)[:2]
    ex = np.array([1.0, 0, 0]) - np.array(n) * n[0]
    ex /= np.linalg.norm(ex)
    ey = np.cross(n, ex)
    if ey[2] < 0:
        ey = -ey
    p, n, ex, ey = [np.array([v[0], s * v[1], v[2]]) for v in (np.array(p), np.array(n), ex, ey)]
    corner(sd, s, a)
    T.pl(f"st_button_{sd}", lib.rect2d(-.0290, .0290, -.0145, .0145, .0085, 7), tuple(p), tuple(ex), tuple(ey), -.0010, .0075, n=tuple(n), mat="dash_plastic", asm=a, bevel=.0030)
    return a


def pillar_cover(sd, s):
    """13: angle strip on the lock pillar, one leg on the jamb, the other against the front face of the trim."""
    a = Asm(f"lock_pillar_cover_{sd}", "Lock pillar cover", "interior", info={"Glued to": "Door pillar"}, out=(-1, -s, 0))
    zs = np.linspace(.3560, .8450, 58)                                                                            # its top end lies under the front end of the moulding
    C = [fit.cut("door_jamb_R", 2, z, lambda c: c[:, 0] > 1.4) for z in zs]                                         # the lip of the door opening
    C = [(c[c[:, 1] < c[:, 1].min() + .0030][:, 0].min() - .0014, c[:, 1].min() - .0006) for c in C]
    jamb, inner = [(lambda z, v=v: np.interp(z, zs, v)) for v in zip(*C)]
    rows = []
    for z in zs:
        xj, xf, y = float(jamb(z)), float(FRONT(z)) - .0016, float(inner(z))
        xj = min(xj, xf - .0040)
        q = np.array([(xj, y), (xf - .0040, y), (xf, y - .0040), (xf, y - max(.0100, .0400 * (1 - step((z - .74) / .10))))])
        d = np.r_[0, np.cumsum(np.hypot(*np.diff(q, axis=0).T))]
        t = np.linspace(0, d[-1], 22)
        rows.append(np.stack([np.interp(t, d, q[:, 0]), s * np.interp(t, d, q[:, 1]), np.full(22, z)], 1))
    G = np.array(rows)
    Sheet.patch(G, np.broadcast_to(np.array([-1.0, -s, 0]), G.shape)).solid(f"lp_cover_{sd}", "vinyl_black", a, thick=.0014, flange=.0030, inner="board_black")
    # above the ledge of the trim its rear leg turns outward, against the rear side of the pillar
    rows = []
    for z in np.linspace(.7560, .8450, 12):
        c = fit.cut("door_jamb_R", 2, float(z), lambda c: (c[:, 0] > 1.4) & (c[:, 1] < .7000))
        x, y = float(c[:, 0].max()) + .0007, float(inner(z))
        rows.append([(x - .0040, s * y, z)] + [(x, s * v, z) for v in np.linspace(y + .0010, float(np.interp(z, [.756, .775, .800, .845], [.6840, .6790, .6715, .6685])), 6)])
    g = np.array(rows)
    Sheet.patch(g, np.broadcast_to(np.array([1.0, -s * .6, 0]), g.shape)).solid(f"lp_return_{sd}", "vinyl_black", a, thick=.0007, flange=.0007, inner="board_black")


def moulding(sd, s, parent):
    """14: angle moulding between the trim and the rubber of the quarter window, tapping screws 16, cone washers 17, speed nuts 15.
    Its front end is a plate bent round the door pillar over the joint of the upper and lower pillar linings [F BaT-165 nos 228, 232]."""
    a = Asm(f"quarter_moulding_{sd}", "Quarter window moulding", "interior", info={"Fixed with": "3 tapping screws"}, parent=parent, out=(0, -s, 0))
    yr = _i(1.74, .6850, 1.79, .6810, 1.90, .6780, 2.00, .6670, 2.12, .6460, 2.22, .6200, 2.25, .6120, 2.33, .5880)
    zr = _i(1.74, .8860, 2.00, .8850, 2.12, .8880, 2.22, .8930, 2.25, .8960, 2.33, .9120)
    th = .0024

    def sec(x):
        q = section(x)
        zt = float(Z_TOP(x))
        low = zt - .0260
        u = q[int(len(q) * .72):]
        A = np.array([np.interp(low, u[:, 1], u[:, 0]) - .0022, low])
        B = np.array([q[-1, 0] - .0030, zt + .0030])
        C = np.array([min(yr(x), q[-1, 0] + .0160), max(zr(x), zt + .0050)])
        P = np.array([A, B, C])
        d = np.diff(P, axis=0)
        n = np.array([(-d[0, 1], d[0, 0]), ((-d[0, 1] - d[1, 1]) / 2, (d[0, 0] + d[1, 0]) / 2), (-d[1, 1], d[1, 0])])
        n /= np.linalg.norm(n, axis=1)[:, None]
        return P, n
    S = []
    PLATE = [(1.6852, .0030), (1.6854, .0010), (1.6863, 0), (1.7000, 0), (1.7100, 0), (1.7170, .0002), (1.7220, .0014), (1.7270, .0040), (1.7320, .0072), (1.7360, .0096)]
    YP, ZP = .6482, (.8340, .8805)

    def front(x):
        P, n = sec(1.7420)
        F = np.array([P[0], P[1] + (P[0] - P[1]) * .12, P[1] + (P[2] - P[1]) * .25, P[2]])
        N = np.array([n[0], n[1], n[1], n[2]])
        d = dict(PLATE)[x]
        E = np.array([(YP + d, ZP[0]), (YP + d, ZP[1] - .0060), (YP + d + .0006, ZP[1] - .0012), (YP + d + .0028, ZP[1])])
        k = float(step((x - 1.7200) / .0220))
        return E * (1 - k) + F * k, np.array([(-1.0, 0), (-1.0, 0), (-.9, .45), (-.3, .95)]) * (1 - k) + N * k
    for x in [p[0] for p in PLATE] + list(np.linspace(1.7420, 2.3100, 45)):
        if x < 1.7400:
            F, N = front(x)
            x += 0 if len(S) else -.0002
        else:
            P, n = sec(x)
            F = [P[0], P[1] + (P[0] - P[1]) * .12, P[1] + (P[2] - P[1]) * .25, P[2]]
            N = [n[0], n[1], n[1], n[2]]
        S.append([(x, s * y, z) for y, z in F] + [(x, s * y, z) for y, z in [p + m * th for p, m in zip(F, N)][::-1]])
    lib.loft(f"qm_strip_{sd}", S, mat="dash_plastic", asm=a, bevel=.0005, smooth=50)
    for i, x in enumerate((1.7035, 2.0200, 2.2300)):                                                                # the first one holds the plate on the pillar
        P, n = sec(max(x, 1.7420))
        c, m = P[0] * .55 + P[1] * .45 + n[0] * th, n[0]
        if i == 0:
            c, m = np.array([YP - th, .8535]), np.array([-1.0, 0])
        o, d = (x, s * c[0], c[1]), (0, s * m[0], m[1])
        lib.lathe(f"qm_washer_{sd}{i}", [(.0024, .0002), (.0050, .0002), (.0052, .0008), (.0040, .0019), (.0026, .0019)], origin=o, axis=d, seg=28, mat="chrome", asm=a, closed=True)
        T.allen(f"qm_screw_{sd}{i}", T.V(o) + T.V(d) * .0016, d, .0030, a, mat="chrome", h=.0010, L=.0130)
        if i:
            b = c - m * (th + .0062)
            lib.lathe(f"qm_nut_{sd}{i - 1}", [(.0019, 0), (.0062, 0), (.0062, .0008), (.0019, .0008)], origin=(x, s * b[0], b[1]), axis=d, seg=4, mat="zinc", asm=a, closed=True)


# ---------------------------------------------------------------------- back wall
PLEATS = [y * e for e in (-1, 1) for y in (.120, .165, .210, .255, .300, .345)]


def wall_path():
    P = np.array(T.smooth_path([(x, 0, z) for x, z in WALL], 1))[:, [0, 2]]
    d = np.r_[0, np.cumsum(np.hypot(*np.diff(P, axis=0).T))]
    t = np.linspace(0, d[-1], 400)
    F = relax(np.stack([np.interp(t, d, P[:, 0]), np.interp(t, d, P[:, 1])], 1), 900)
    return Q.by_length(F, np.linspace(0, d[-1] * .994, 120), closed=False)[0]


def corner(sd, s, asm):
    """Leatherette carried round the rear corner, between the side trim, the quarter window and the back wall."""
    rows = []
    for z in np.linspace(.7900, .9620, 24):
        a = np.array([np.interp(z, [.79, .83, .87, .90, .94], [2.2400, 2.2500, 2.2700, 2.2860, 2.2960]), np.interp(z, [.79, .83, .87, .90, .94, .962], [.5500, .5530, .5900, .5880, .5780, .5640])])
        b = np.array([wall_x(min(z, .9000)) - GAP + .0010, .5420 - .30 * max(z - .905, 0)])
        b[0] = min(b[0], np.interp(z, [.930, .940, .950, .962], [2.3168, 2.3160, 2.3045, 2.2925]))                       # leans forward under the headliner, ahead of the painted pillar
        c = np.array([min(b[0] + .0010, np.interp(z, [.915, .930, .940, .950, .962], [2.3178, 2.3100, 2.3040, 2.2970, 2.2910])), a[1] - .0040])
        a[0] = min(a[0], c[0] - .0020)
        t = np.linspace(0, 1, 12)[:, None]
        q = a * (1 - t) ** 2 + 2 * c * t * (1 - t) + b * t ** 2
        rows.append(np.stack([q[:, 0], s * q[:, 1], np.full(12, z)], 1))
    g = np.array(rows)
    Sheet.patch(g, np.broadcast_to(np.array([-1.0, -s * .7, 0]), g.shape)).solid(f"st_corner_{sd}", "vinyl_black", asm, thick=.0016, flange=.0030, inner="felt")


def back_wall():
    a = Asm("back_wall_lining", "Back wall lining", "interior", info={"With": "Shelf, 2 loudspeaker grilles"}, out=(-1, 0, .5))
    P = wall_path()
    g = np.gradient(P, axis=0)
    n = np.stack([-g[:, 1], g[:, 0]], 1) / np.hypot(*g.T)[:, None]                                                 # into the cabin and up
    P = P[4:]
    n = n[4:]
    ys = np.linspace(-1, 1, 261)
    half = np.interp(P[:, 1], [.60, .690, .760, .850, .900, .910], [.5250, .5250, .5400, .5600, .5520, .5480])
    half = np.where(P[:, 0] > 2.36, np.interp(P[:, 0], [2.36, 2.46, 2.54, 2.57], [.5440, .5380, .5230, .4950]), half)
    Y = half[:, None] * ys[None]
    ln = np.abs(np.array(PLEATS))
    # pleats stop at the cross seam; below the shelf a smooth band
    z = P[:, 1]
    field = np.where(P[:, 0] < 2.30, step((z - .622) / .020) * (1 - step((z - .800) / .012)), 0)
    H = np.zeros_like(Y)
    for c in PLEATS:
        d = np.abs(Y - c)
        H -= .0040 * np.exp(-(d / .0042) ** 2) * field[:, None]
    inside = (np.abs(Y) > ln.min() - .004) & (np.abs(Y) < ln.max() + .004)
    u = (np.abs(Y) - ln.min()) / .045
    H += np.where(inside, .0035 * np.abs(np.sin(np.pi * u)) ** .8, 0) * field[:, None]
    seam = np.exp(-((z - .815) / .0035) ** 2) * (P[:, 0] < 2.30)
    H -= .0030 * seam[:, None]
    off = GAP - .0010 + H
    G = np.stack([P[:, 0, None] + n[:, 0, None] * off, Y, P[:, 1, None] + n[:, 1, None] * off], -1)
    O = np.zeros_like(G)
    O[..., 0], O[..., 2] = n[:, 0, None], n[:, 1, None]
    sh = Sheet.patch(G, O)
    corner = region(round_poly([(2.10, -.62), (2.575, -.62), (2.575, .62), (2.10, .62)], .10, 10), "XY")
    sh.cut(corner).solid("bw_lining", "vinyl_black", a, thick=.0045, flange=.0045, inner="board_black")
    # rear edge of the shelf, padded up to the rubber of the back window
    rows = []
    for y in np.r_[-.4970, -.4760, np.linspace(-.455, .455, 61), .4760, .4970]:
        c = fit.cut("rw_rubber", 1, float(np.clip(y, -.455, .455)) + 1e-4, lambda p: p[:, 0] > 2.45)
        q = c[np.argmin(c[:, 2])]
        if abs(y) > .456:
            q = np.array([2.5950, 0, .9490])                        # past the end of the rubber: under the rear end of the headliner's corner
        A, B = np.array([2.5480, np.interp(2.5480, P[:, 0], P[:, 1]) + GAP - .0012]), np.array([q[0] - .0050, q[2] + .0013])                     # pressed into the rubber: no paint shows between them
        t = np.linspace(0, 1, 9)[:, None]
        M = np.array([A[0] + .75 * (B[0] - A[0]), A[1] + .0015])
        w = A * (1 - t) ** 2 + 2 * M * t * (1 - t) + B * t ** 2
        rows.append(np.stack([w[:, 0], np.full(9, y), w[:, 1]], 1))
    g = np.array(rows)
    Sheet.patch(g, np.broadcast_to(np.array([-.5, 0, 1.0]), g.shape)).solid("bw_rear_edge", "vinyl_black", a, thick=.0016, flange=.0030, inner="felt")
    for j, c in enumerate(PLEATS):
        i = np.flatnonzero(field > .9)
        k = np.argmin(np.abs(ys * half[i[0]] - c))
        for e in (-1, 1):
            q = G[i, k] + np.array([0, e * .0040, 0]) + O[i, k] * .0016
            Q.stitches(f"bw_thread{j}{e:+d}", q, O[i, k], a, L=.0050, gap=.0026)
    b = Asm("shelf_grilles", "Loudspeaker grilles", "interior", info={"Size": "160 x 106 mm"}, parent=a, out=(0, 0, 1))
    for sd, s in SIDES:
        x, y = 2.4350, s * .3550
        i = np.argmin(np.abs(P[:, 0] - x))
        nn = np.array([n[i, 0], 0, n[i, 1]])
        o = np.array([P[i, 0], y, P[i, 1]]) + nn * (GAP - .0010)
        ex, ey = np.array([0, 1.0, 0]), np.cross(nn, [0, 1.0, 0])
        T.pl(f"sg_plate_{sd}", lib.rect2d(-.0800, .0800, -.0530, .0530, .0220, 9), tuple(o), tuple(ex), tuple(ey), 0, .0042, n=tuple(nn), mat="dash_plastic", asm=b, bevel=.0018)
        holes = []
        for r in range(-11, 12):
            for c in range(-18, 19):
                p = ((c + (r % 2) * .5) * .0040, r * .0040 * .9)
                if max(abs(p[0]) - .0690, abs(p[1]) - .0420) < 0 and math.hypot(max(abs(p[0]) - .055, 0), max(abs(p[1]) - .028, 0)) < .014:
                    holes.append(p)
        bm = bmesh.new()
        for px, py in holes:
            c0 = o + nn * .0043 + ex * px + ey * py
            bm.faces.new([bm.verts.new(tuple(c0 + ex * .0012 * math.cos(t) + ey * .0012 * math.sin(t))) for t in np.linspace(0, 2 * math.pi, 6, endpoint=False)])
        lib.obj_from_bm(f"sg_holes_{sd}", bm, mat="hole_black", asm=b, bevel=0, smooth=False)
        for e in (-1, 1):
            for f in (-1, 1):
                T.allen(f"sg_screw_{sd}{e:+d}{f:+d}", tuple(o + nn * .0042 + ex * e * .0690 + ey * f * .0420), tuple(nn), .0024, b, mat="enamel_black", h=.0010)
        c0 = np.array([P[np.argmin(np.abs(P[:, 0] - 2.4900)), 0], s * .1300, P[np.argmin(np.abs(P[:, 0] - 2.4900)), 1]]) + nn * GAP
        lib.lathe(f"bw_washer_{sd}", [(.0022, .0002), (.0056, .0002), (.0056, .0010), (.0040, .0020), (.0022, .0020)], origin=tuple(c0), axis=tuple(nn), seg=28, mat="enamel_black", asm=a, closed=True)
        T.allen(f"bw_screw_{sd}", tuple(c0 + nn * .0016), tuple(nn), .0032, a, mat="enamel_black", h=.0010, L=.0120)


def build():
    R = side_sheet()
    for sd, s in SIDES:
        a = side(R, sd, s)
        moulding(sd, s, a)
        pillar_cover(sd, s)
    back_wall()
