"""Porsche 911 SC (1983): inner structure of the unibody - floor pan with the tunnel, sills, luggage compartment, wheel
housings, engine compartment, door jambs, inner quarter panels. Catalogue sections 801-05, 801-10, 801-15, 801-20,
801-35. It is one welded shell, so everything goes into the "body_shell" assembly.

The shapes are read off the catalogue pictures 801-05/1, 7, 20, 801-10/14, 21, 801-20/7, 22 and the interior and
luggage compartment photos; heights that no source gives are estimates [E] tied to what must fit: tyres, tank D, seats.
"""
import math
import numpy as np
from carkit import lib
from . import skins as K
from . import surface as S
from .body import SIDES, PAINT, INNER, hexhead, m_line, m_sheet
from .panel import Sheet, bead, edge_line, rect, region, grow, half, round_poly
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


def cabin(a):
    """Bulkhead, toe board, floor, tunnel, rear seat pan, back wall and parcel shelf as one stamped sheet (801-10/21, 801-20/18)."""
    L = resamp(smooth_line([(.470, .860), (.470, .378), (.650, .240), (.740, .200), (1.560, .200), (1.640, .222), (1.700, .395), (1.770, .425), (2.130, .400),
                            (2.215, .450), (2.285, .860), (2.330, .905), (2.560, .932), (2.628, .925), (2.641, .872)], .05, 6), .018)
    y = np.unique(np.concatenate([np.linspace(0, .62, 32), [.074, .088, .095, .100]]))
    y = np.concatenate([-y[:0:-1], y])
    G = np.zeros((len(L), len(y), 3))
    for i, (x, z) in enumerate(L):
        w = lerp(x, [.47, 1.55, 1.70, 2.0, 2.15, 2.28, 2.50, 2.56, 2.64], [.640, .640, .560, .552, .590, .592, .535, .508, .470]) if z < .7 or x > 2 else .640
        Y = y / .62 * w
        # tunnel: 190 wide, 165 high [E], fades into the toe board and the seat pan
        h = .165 * np.clip((x - .60) / .10, 0, 1) * np.clip((1.80 - x) / .16, 0, 1)
        top = .200 + h
        t = 1 - np.clip((np.abs(Y) - .076) / .022, 0, 1)
        t = t * t * (3 - 2 * t)
        Z = np.maximum(np.full(len(Y), z), z + (top - z) * t) if x < 1.8 and z < top + .05 else np.full(len(Y), z)
        # stiffening beads along the floor
        if .80 < x < 1.52:
            f = np.clip((x - .80) / .08, 0, 1) * np.clip((1.52 - x) / .08, 0, 1)
            for c in (.20, .30, .40, .50):
                Z = Z + .007 * f * np.exp(-((np.abs(Y) - c) / .013) ** 4)
        # seat bowls of the rear seats
        if 1.74 < x < 2.20:
            Z = Z - .060 * np.exp(-(((x - 1.95) / .16) ** 4)) * np.exp(-(((np.abs(Y) - .30) / .17) ** 4))
        G[i] = np.stack([np.full(len(Y), x), Y, Z], 1)
    out = np.zeros_like(G)
    out[..., 2] = 1
    out[L[:, 1] > .5, :, 0] = np.where(L[L[:, 1] > .5, 0] < 1, 1, -1)[:, None]
    sh = Sheet.patch(G, out)
    # openings: pedals' rods, shift and handbrake cover on the tunnel, heater flaps
    for q in (region(round_poly([(.86, -.050), (1.02, -.050), (1.02, .050), (.86, .050)], .02, 5), "XY", where=lambda P: P[:, 2] > .33),
              region(round_poly([(1.18, -.045), (1.36, -.045), (1.36, .045), (1.18, .045)], .02, 5), "XY", where=lambda P: P[:, 2] > .33)):
        sh = sh.without(q)
    front = lambda P: np.maximum(P[:, 0] - .4712, .3860 - P[:, 2])
    sh.without(front).solid("floor_pan", INNER, a, thick=.0012, flange=.006, inner=UND)
    sh.cut(front).solid("bulkhead", INNER, a, thick=.0012, flange=.006, inner=INNER)


def sills(a):
    """Longitudinals 801-10/1 with the heater duct, front pillar 801-20/12."""
    for sd, s, _ in SIDES:
        sec = lib.rect2d(.632, .742, .1985, .340, .012)
        lib.loft("inner_sill_" + sd, [[(x, s * y, z) for y, z in sec] for x in (.470, 1.000, 1.500, 1.875)], mat=INNER, asm=a)
        sec = lib.rect2d(.412, .487, .600, .752, .014)
        lib.loft("hinge_pillar_" + sd, [[(x, s * (y + d), z) for x, y in sec] for z, d in ((.330, 0), (.600, 0), (.780, -.012), (.852, -.060))], mat=INNER, asm=a)
        for k, z in enumerate((.735, .425)):
            lib.box(f"hinge_half_{sd}{k}", .4872, .4905, s * .672, s * .730, z - .040, z + .040, mat=INNER, asm=a, bevel=.002)
            for u in (-.026, .026):
                hexhead(f"hinge_shell_bolt_{sd}{k}{u:+.2f}", (.4905, s * .680, z + u), (1, 0, 0), .013, a, washer=.008, h=.003)


def jambs(a):
    R = K.skin("R")
    line = edge_line(R.cut(grow(K.door_all, .001)), step=.010)
    # the wall of the opening and the lip that carries the door seal
    prof = [(.0030, -.0012), (.0030, -.0330), (-.0125, -.0330), (-.0125, -.0348), (.0048, -.0348), (.0048, -.0012)]
    for sd, s, _ in SIDES:
        bead("door_jamb_" + sd, m_line(line, s), prof, INNER, a)
        # striker plate of the lock 804-10/2 on the rear pillar
        lib.box("striker_plate_" + sd, 1.7060, 1.7085, s * .690, s * .738, .660, .735, mat="zinc", asm=a, bevel=.001)
        lib.cyl("striker_pin_" + sd, (1.7065, s * .716, .690), (1.6900, s * .716, .690), .0060, seg=16, edge=.001, mat="zinc", asm=a)
        for z in (.672, .723):
            hexhead(f"striker_screw_{sd}{z}", (1.7060, s * .713, z), (-1, 0, 0), .010, a, h=.002)
    # inner quarter panel 801-20/22 with the lock pillar
    keep = R.cut(half(0, 1.64)).cut(half(0, 2.420, -1)).cut(half(2, .345)).cut(lambda P: .47 - P[:, 1]).without(grow(K.door_all, .004)).without(grow(K.quarter, .006))
    keep = keep.without(lambda P: np.hypot(P[:, 0] - WHEELBASE, P[:, 2] - Z_AXLE) - .404).without(grow(K.rear_glass, .010))
    for q in (round_poly([(1.90, .74), (2.10, .77), (2.10, .84), (1.90, .84)], .03, 6), round_poly([(1.745, .60), (1.800, .62), (1.830, .80), (1.750, .80)], .02, 6)):
        keep = keep.without(region(q, "XZ"))
    for sd, s, _ in SIDES:
        m_sheet(keep.offset(-.042).flip(), s).solid("quarter_inner_" + sd, INNER, a, thick=.0010, flange=.012)


def luggage(a):
    """Luggage compartment 801-05/1, 7, 20: side walls with the fender flange, floor with the tank opening, nose panel."""
    H = S.row(2, 0, 3, 80)
    X = np.linspace(-.640, .468, 46)
    hy, hz = np.interp(X, H[:, 0], H[:, 1]), np.interp(X, H[:, 0], H[:, 2])
    G = []
    for x, y, z in zip(X, hy, hz):
        w = lerp(x, [-.64, -.40, 0, .30, .468], [.392, .405, .426, .428, .500])
        fz = lerp(x, [-.64, -.52, -.18, -.10, .40, .468], [.330, .300, .300, .345, .345, .380])
        L = smooth_line([(y + .034, z - .0225), (y - .016, z - .0235, .006), (min(w, y - .024), z - .052, .02), (w, fz + .06, .02), (w - .055, fz, .04), (0, fz)], .02, 5)
        r = resamp(np.vstack([L[:26]]), 1.0)
        # an equal number of points in every section: resample to a fixed count per span
        s = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(L, axis=0), axis=1))])
        q = np.interp(np.linspace(0, len(L) - 1, 64), np.arange(len(L)), s)
        r = np.stack([np.interp(q, s, L[:, 0]), np.interp(q, s, L[:, 1])], 1)
        full = np.vstack([r, (r * [-1, 1])[-2::-1]])
        G.append(np.column_stack([np.full(len(full), x), full]))
    G = np.array(G)
    out = np.zeros_like(G)
    out[..., 1] = -np.sign(G[..., 1])
    out[..., 2] = 1
    sh = Sheet.patch(G, out)
    sh = sh.without(region(round_poly([(-.095, -.345), (.345, -.345), (.345, .345), (-.095, .345)], .06, 8), "XY", where=lambda P: P[:, 2] < .40))
    sh.solid("luggage_floor", INNER, a, thick=.0011, flange=.008, inner=UND)
    # spare wheel well rim and nose panel with its four slots
    y, z = np.linspace(-.490, .490, 50), np.linspace(.2990, .5480, 14)
    Z, Y = np.meshgrid(z, y, indexing="ij")
    G = np.stack([-.648 - .012 * (1 - (Y / .49) ** 2), Y, Z], -1)
    out = np.zeros_like(G)
    out[..., 0] = -1
    nose = Sheet.patch(G, out)
    for y in (-.255, -.085, .085, .255):
        nose = nose.without(region(round_poly([(y - .030, .345), (y + .030, .345), (y + .030, .450), (y - .030, .450)], .012, 5), "YZ"))
    # the bumper supports pass beside the luggage compartment
    nose = nose.without(lambda P: np.hypot(np.abs(P[:, 1]) - .460, P[:, 2] - .456) - .0365)
    nose.solid("nose_panel", PAINT, a, thick=.0011, flange=.010, inner=INNER)
    # brackets of the bumper supports (911 501 149/150), welded to the inner fender
    for sd, s, _ in SIDES:
        lib.box("absorber_bracket_f_" + sd, -.566, -.514, min(s * .390, s * .516), max(s * .390, s * .516), .4125, .4205, mat=INNER, asm=a, bevel=.002)
        lib.box("absorber_bracket_r_" + sd, 2.920, 2.972, min(s * .375, s * .486), max(s * .375, s * .486), .3805, .3885, mat=INNER, asm=a, bevel=.002)
        lib.box("absorber_web_r_" + sd, 2.920, 2.972, min(s * .374, s * .378), max(s * .374, s * .378), .3805, .4555, mat=INNER, asm=a, bevel=.001)


def housings(a):
    """Wheel housings: front 801-20/7, rear 801-20/23."""
    for x0, y0, y1, a0, a1, nm in ((0, .4320, .690, -4, 176, "f"), (WHEELBASE, .5450, .7680, 4, 184, "r")):
        t = np.radians(np.linspace(a0, a1, 60))
        y = np.linspace(y0, y1, 10)
        r = .3960
        G = np.zeros((len(t), len(y), 3))
        G[..., 0] = (x0 + r * np.cos(t))[:, None]
        G[..., 1] = y[None]
        G[..., 2] = (Z_AXLE + r * np.sin(t))[:, None]
        out = np.zeros_like(G)
        out[..., 0], out[..., 2] = np.cos(t)[:, None], np.sin(t)[:, None]
        sh = Sheet.patch(G, out).without(half(2, .345, -1))
        # the wall toward the middle of the car
        for sd, s, _ in SIDES:
            m_sheet(sh, s).solid(f"housing_{nm}_{sd}", INNER, a, thick=.0012, flange=.010, inner=UND)
            if nm == "r":
                u = np.radians(np.linspace(4, 176, 48))
                rr = np.linspace(.02, r, 14)
                W = np.stack([x0 + np.outer(rr, np.cos(u)), np.full((14, 48), y0), Z_AXLE + np.outer(rr, np.sin(u)) * 1.0], -1)
                O = np.zeros_like(W)
                O[..., 1] = -1
                w = Sheet.patch(W, O).without(lambda P: np.hypot(P[:, 0] - x0 + .10, P[:, 2] - Z_AXLE - .06) - .062).without(half(2, .3450, -1))
                m_sheet(w, s).solid("housing_wall_" + sd, INNER, a, thick=.0012, flange=.010, inner=UND)


def engine_bay(a):
    """801-15, 801-20/22..28: side walls with the lid's gutter, tail panel behind the lamps, tail cross member."""
    E_ = S.row(3, 8.05, 9.95, 60)
    # foot of the side wall: starts at the wheel housing (y .545) and runs in to the longitudinal
    low = lambda x: lerp(x, [2.655, 2.760, 2.90, 3.17], [.540, .490, .432, .385])
    X = np.linspace(2.655, 3.170, 30)
    ey, ez = np.interp(X, E_[:, 0], E_[:, 1]), np.interp(X, E_[:, 0], E_[:, 2])
    G = []
    for x, y, z in zip(X, ey, ez):
        w = lerp(x, [2.655, 2.90, 3.17], [.460, .432, .385])
        zb = lerp(x, [2.655, 3.0, 3.17], [.455, .455, .470])
        wl = low(x)
        z1 = max(z - .0300, zb + .040)
        G.append([(x, y + .010, z1), (x, y - .006, z1 - .0005), (x, y - .016, z1 - .001), (x, y - .020, z1 - .012), (x, w, z1 - .030), *[(x, w + (wl - w) * k / 12, z1 - .030 + (zb + .05 - z1) * k / 12) for k in range(1, 12)], (x, wl, zb + .02), (x, wl, zb + .001), (x, wl - .008, zb), (x, wl - .028, zb)])
    G = np.array(G)
    out = np.zeros_like(G)
    out[..., 1], out[..., 2] = -1, .6
    sh = Sheet.patch(G, out)
    for sd, s, _ in SIDES:
        m_sheet(sh, s).solid("engine_side_" + sd, INNER, a, thick=.0011, flange=.006, inner=UND)
    lib.box("engine_front_gutter", 2.628, 2.657, -.462, .462, .872, .876, mat=INNER, asm=a, bevel=.001)
    B = K.skin("B")
    tail = B.cut(half(2, .5880, -1)).cut(half(2, .3650)).cut(half(0, 2.9450))
    tail.offset(-.0530).solid("tail_panel", PAINT, a, thick=.0011, flange=.010, inner=INNER)
    # rubber lip round the engine 801-15/7, 8
    for sd, s, _ in SIDES:
        x = np.linspace(2.665, 3.150, 40)
        P = np.stack([x, s * (low(x) - .029), lerp(x, [2.655, 3.0, 3.17], [.455, .455, .470])], 1)
        N = np.tile([0, 0, 1.0], (40, 1))
        O = np.tile([0, -s, 0.0], (40, 1))
        bead("engine_seal_" + sd, (P, N, O), [(-.006, -.004), (-.006, .004), (.001, .0045), (.012, .0100), (.022, .0110), (.022, .0090), (.012, .0060), (.004, -.004)], "rubber", a, closed=False)


def build():
    a = next(x for x in lib.ASSEMBLIES if x.key == "body_shell")
    cabin(a)
    sills(a)
    jambs(a)
    luggage(a)
    housings(a)
    engine_bay(a)
