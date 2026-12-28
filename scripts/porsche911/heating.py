"""Porsche 911 SC (1983, USA): heater and fresh-air system in front, catalogue 813-00 in the version with air conditioning 813-10.

    grille - inlet box 1 - sealing ring 10 - blower 6 - hose 3 (right) / 22 (left) - control boxes 18, 19 - defroster nozzles 26
                                             hot air from the sills - hose 41 - control boxes - outlets 33 in the footwells
Shapes [S]: figures 813-00 and 813-10, looked at from the front of the car. Places [F]: photos 230 - 233 of BaT-162 (blower behind the board, control boxes, hoses,
nozzles, strap), +-20 mm; what the photos do not show stands where the car leaves room for it [E]. The oval outlets in the floor: factory floor plan [D].
"""
import math

import bmesh
import numpy as np
from mathutils import Vector

from carkit import lib
from carkit.lib import Asm
from . import bootfloor as B
from . import cowl
from . import kit as T
from . import spec as C
from .elec_kit import F, block, edge, inset, rings, tray
from .engine_fan import sheet
from .engine_intake import flex, hull, lbox, resample, worm
from .fuel_tank import duct, fine
from .fuel_vent import clamp, grommet, hose, oval

V = Vector
PL, ZN, RUB = "plastic_black", "zinc_yellow", "rubber_hose"
N = 72                                                              # points round a hollow shell
SIDES = (("L", -1), ("R", 1))
st = lambda t: np.clip(t, 0, 1) ** 2 * (3 - 2 * np.clip(t, 0, 1))   # noqa: E731

# ---- blower: housing in the y-z plane, depth along x
FAN = (.0050, .7720)                                                # motor axis (y, z) [F no. 230]
HOUS, R_H, TOP = (.0010, .7565), .0830, .8330                       # middle and radius of the housing, its flat top
X_F, X_S, X_B, X_FOAM = .3950, .4245, .4550, .4632                  # front face, parting line, rear face, funnel of the inlet box
OUT_X, OUT_Z, OUT_R, OUT_Y = .4250, .7700, .0275, .1210             # outlets to both sides
# ---- control boxes, |y|
BOX = (.4140, .3720)                                                # middle of the block
Z0, Z1 = .6180, .6970                                               # block, bottom and top
DRUM = (.4090, .6560, .0345)
IN_Y, OUT_BY, R_ST = .2960, .4400, .0285                            # ends of the stubs for fresh and hot air
MOUTH = V((.4320, .3450, .8050))                                    # outlet of the hood
MOUTH_N = V((1, 0, 1)).normalized()
R_M = .0305


def Y(P, s):
    P = np.array(P, float)
    P[..., 1] *= s
    return P


def circ(c, n, r, e1, k=N):
    """Circle round c, normal n, starting at e1; r - radius or two radii (along e1, across)."""
    n, e1 = V(n).normalized(), V(e1).normalized()
    e2 = n.cross(e1)
    a, b = (r, r) if np.isscalar(r) else r
    t = np.linspace(0, 2 * math.pi, k, endpoint=False)
    return np.array(c)[None] + a * np.cos(t)[:, None] * np.array(e1) + b * np.sin(t)[:, None] * np.array(e2)


def sup(c, n, a, b, e1, p=2.6, k=N):
    """Superellipse, points at the same angles as circ()."""
    n, e1 = V(n).normalized(), V(e1).normalized()
    e2 = n.cross(e1)
    t = np.linspace(0, 2 * math.pi, k, endpoint=False)
    q = (np.abs(np.cos(t)) ** p + np.abs(np.sin(t)) ** p) ** (-1 / p)
    return np.array(c)[None] + (a * q * np.cos(t))[:, None] * np.array(e1) + (b * q * np.sin(t))[:, None] * np.array(e2)


def shell(name, L, t, asm, mat, smooth=50):
    """Open hollow shell through closed loops with the same number of points; the wall t grows inwards."""
    G = np.array(L, float)
    a = np.roll(G, -1, 1) - np.roll(G, 1, 1)
    b = np.gradient(G, axis=0)
    n = np.cross(a, b)
    n /= np.maximum(np.linalg.norm(n, axis=2, keepdims=True), 1e-9)
    if np.sum(n * (G - G.mean(1, keepdims=True))) < 0:
        n = -n
    H = np.concatenate([G, (G - n * t)[::-1]])
    bm = bmesh.new()
    W = [[bm.verts.new(p) for p in r] for r in H]
    m, k = len(W), len(W[0])
    for i in range(m):
        for j in range(k):
            bm.faces.new((W[i][j], W[i][(j + 1) % k], W[(i + 1) % m][(j + 1) % k], W[(i + 1) % m][j]))
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    return lib.obj_from_bm(name, bm, mat=mat, asm=asm, smooth=smooth)


def stadium(grow, k=N):
    """Outline of the oval outlet in the floor, `grow` wider; the same start and sense as circ() with e1 = +x."""
    x, y, a, r = C.HEAT_OVAL
    t = np.linspace(0, 2 * math.pi, k, endpoint=False)
    c, s = np.cos(t), np.sin(t)
    R = r + grow
    # ray from the middle to the rim of the stadium
    q = np.empty(k)
    for i in range(k):
        if abs(s[i]) > 1e-9 and abs(c[i]) * R / abs(s[i]) <= a:
            q[i] = R / abs(s[i])
        else:
            q[i] = a * abs(c[i]) + math.sqrt(max(R * R - (a * s[i]) ** 2, 0))
    return np.stack([x + q * c, y + q * s], 1)


def corr(name, P, r, asm, mat="hose_tan", pitch=.0028, depth=.0010, seg=52, wall=.0022):
    """Hollow fabric hose over a wire spiral."""
    Q = resample(np.array(fine(P, .006, 5)), 600)
    L = float(np.linalg.norm(np.diff(Q, axis=0), axis=1).sum())
    n = int(L / pitch) * 2 + 1
    Q = resample(Q, n)
    ro = np.array([r - depth * (i % 2) for i in range(n)])
    duct(name, Q, ro, ro - wall, asm, mat, seg=seg, smooth=34)
    return Q


# ------------------------------------------------------------------------------------------------ 1, 2, 3: inlet box under the grille
def inlet_box():
    a = Asm("fresh_air_box", "Fresh-air inlet box", "ancillaries", info={"Under": "Fresh-air grille"}, out=(.3, 0, 1))
    W = .2560
    d0, d1 = .0075, .0580                                           # mouth against the ledge of the cowl
    h = -.0016 - .0034                                              # below the sheet of the ledge and the sealing frame
    y = np.linspace(-W, W, 41)
    # cross sections (x, z) from the lower edge of the mouth over floor and funnel, up the rear wall, along the roof to the upper edge

    def sec(yv):
        A, Q = cowl.face(yv, d1, h), cowl.face(yv, d0, h)
        S_ = [A, A + np.array([.0150, 0, -.0090]), (.4440, yv, .8440), (.4580, yv, .8380), (.4632, yv, .8270)]
        bot = float(np.interp(abs(yv - .001), [0, .055, .083, .110, .16, W], [.6830, .6900, .7300, .7900, .8230, .8330]))
        S_ += [(.4632, yv, .5 * (.8270 + bot)), (.4640, yv, bot + .0060), (.4700, yv, bot), (.4830, yv, bot), (.4890, yv, bot + .0060)]
        S_ += [(.4895, yv, .5 * (bot + .86)), (.4895, yv, .8590), (.4850, yv, .8650), (.4640, yv, .8668), (.4570, yv, .8730), Q + np.array([.0025, 0, -.0070]), Q]
        return np.array([np.array(p, float) for p in S_])
    G = np.array([sec(v) for v in y])              # (y, points, 3)
    I = []
    for g in G:                                                     # inner wall 2 mm in, in the plane of the section
        P = g[:, [0, 2]]
        t = np.gradient(P, axis=0)
        n = np.stack([t[:, 1], -t[:, 0]], 1) / np.linalg.norm(t, axis=1)[:, None]
        q = P - n * .0020
        c = P[4:12].mean(0)
        if np.sum((q[4:12] - c) ** 2) > np.sum((P[4:12] - c) ** 2):
            q = P + n * .0020
        I.append(np.stack([q[:, 0], g[:, 1], q[:, 1]], 1))
    I = np.array(I)
    I[:, :, 1] *= (W - .0020) / W
    bm = bmesh.new()
    A_, B_ = [[[bm.verts.new(p) for p in r] for r in X] for X in (G, I)]
    ny, k = len(G), len(G[0])
    for X, f in ((A_, 1), (B_, -1)):
        for i in range(ny - 1):
            for j in range(k - 1):
                q = (X[i][j], X[i][j + 1], X[i + 1][j + 1], X[i + 1][j])
                bm.faces.new(q[::f])
        for i in (0, ny - 1):                                       # ends, closed
            bm.faces.new(X[i])
    for i in range(ny - 1):                                         # rims of the mouth
        for j in (0, k - 1):
            bm.faces.new((A_[i][j], A_[i + 1][j], B_[i + 1][j], B_[i][j]))
    for i in (0, ny - 1):                                           # the mouth's short edges
        bm.faces.new((A_[i][0], A_[i][-1], B_[i][-1], B_[i][0]))
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    ob = lib.obj_from_bm("fab_box", bm, mat=PL, asm=a, smooth=35)
    T.safe_cut(ob, [lib.cyl("cut_fab", (.4560, *FAN), (.4700, *FAN), .0600, seg=64)])
    lib.ring("fab_collar", (.4640, *FAN), (.4633, *FAN), .0640, .0600, seg=64, mat=PL, asm=a)
    # flange of the mouth against the ledge, sealing frame 2 between them
    def loop(d, w, hh):                                             # noqa: E306
        r = .0060 + d
        P = lib.fillet2d(lib.rect2d(-w - d, w + d, d0 - d, d1 + d), r, 6)
        P = resample(np.array(P + P[:1], float), 161)[:-1]
        return cowl.face(P[:, 0], P[:, 1], hh)
    fr = lambda name, w0, w1, h0, h1, mat: ringloft(name, [loop(w0, W, h0), loop(w1, W, h0), loop(w1, W, h1), loop(w0, W, h1)], mat, a)      # noqa: E731
    fr("fab_flange", -.0015, .0050, -.0070, -.0052, PL)
    fr("fab_seal2", .0002, .0046, -.0051, -.0024, "foam")
    # two webs across the mouth and the long screws 3 through them
    for i, yv in enumerate((-.1210, .1770)):
        p0, p1 = [V(cowl.face(yv, d, -.0050)) for d in (d0 + .0010, d1 - .0010)]
        ex, m = (p1 - p0).normalized(), (p0 + p1) / 2
        n = V((0, 1, 0)).cross(ex)
        n = n if n.z > 0 else -n
        L = (p1 - p0).length / 2
        T.pl(f"fab_web{i}", lib.rect2d(-L, L, -.0060, .0060), m, ex, (0, 1, 0), -.0140, -.0010, n=n, holes=[(0, 0, .0030)], mat=PL, asm=a, bevel=.0004)
        q = m - n * .0010
        lib.lathe(f"fab_screw3_{i}", [(0, -.0400), (.0024, -.0400), (.0024, 0), (.0046, 0), (.0046, .0014), (.0034, .0026), (0, .0030)], origin=q, axis=n, seg=28, mat="zinc", asm=a)      # M5 x 40
        T.nut(f"fab_nut3_{i}", q - n * .0290, -n, .0080, a, h=.0040, bore=.0025)
        lib.ring(f"fab_tube3_{i}", q - n * .0130, q - n * .0290, .0050, .0026, seg=24, mat=PL, asm=a)
    return a


def ringloft(name, L, mat, asm, smooth=40):
    """Closed ring: loops joined in turn, the last one to the first."""
    bm = bmesh.new()
    W = [[bm.verts.new(p) for p in r] for r in L]
    m, k = len(W), len(W[0])
    for i in range(m):
        for j in range(k):
            bm.faces.new((W[i][j], W[i][(j + 1) % k], W[(i + 1) % m][(j + 1) % k], W[(i + 1) % m][j]))
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    return lib.obj_from_bm(name, bm, mat=mat, asm=asm, smooth=smooth)


# ------------------------------------------------------------------------------------------------ 6 - 10: blower
def housing(d=0.0):
    """Outline of the blower housing in (u, v) = (-y, z) round its middle, `d` smaller; scroll box towards the left outlet, flat top."""
    t = np.linspace(0, 2 * math.pi, 120, endpoint=False)
    P = [(R_H * math.cos(q), R_H * math.sin(q)) for q in t] + [(.0920, -.0200), (.0920, .0560), (.0700, .0800)]
    P = np.array(hull(P))
    top = TOP - HOUS[1]
    P[:, 1] = np.minimum(P[:, 1], top)
    P = np.array(hull([tuple(p) for p in P]))
    P = np.array(lib.fillet2d([tuple(p) for p in resample(np.r_[P, P[:1]], 97)[:-1]], .0020, 1), float)
    P = resample(np.r_[P, P[:1]], 145)[:-1]
    return inset(P, d) if d else P


def blower():
    a = Asm("fresh_air_blower", "Fresh-air blower", "ancillaries", info={"Voltage": "12 V", "Blows into": "Heater control boxes"}, out=(-.8, 0, .6))
    f = F((X_S, *HOUS), (0, -1, 0), (0, 0, 1), (-1, 0, 0))
    u0, v0 = HOUS[0] - FAN[0], FAN[1] - HOUS[1]
    outl = [lib.cyl(f"cut_o{i}", (OUT_X, s * .0600, OUT_Z), (OUT_X, s * .1100, OUT_Z), OUT_R - .0020, seg=48) for i, s in enumerate((-1, 1))]
    P = housing()
    # front half with the lip over the parting line
    o = tray("fb_front", f, inset(P, .0022), -.0010, X_S - X_F, t=.0022, r=.0095, mat=PL, asm=a, smooth=40)
    T.safe_cut(o, [lib.cyl("cut_f", (X_F - .01, *FAN), (X_F + .01, *FAN), .0225, seg=48)] + outl)
    rings("fb_rim", f, [(P, -.0030), (P, .0022), (inset(P, .0012), .0030), (inset(P, .0024), .0030), (inset(P, .0024), -.0030)], cap=False, mat=PL, asm=a)
    b = tray("fb_rear", f, inset(P, .0008), -.0032, X_S - X_B, t=.0022, r=.0060, mat=PL, asm=a, smooth=40)
    outl = [lib.cyl(f"cut_p{i}", (OUT_X, s * .0600, OUT_Z), (OUT_X, s * .1100, OUT_Z), OUT_R - .0020, seg=48) for i, s in enumerate((-1, 1))]
    T.safe_cut(b, [lib.cyl("cut_r", (X_B - .01, *FAN), (X_B + .01, *FAN), .0560, seg=64)] + outl)
    # small notch below the front edge and the raised rib that runs from the dome to the left
    T.pl("fb_rib", [(.0300, .0060), (.0700, .0360), (.0660, .0410), (.0270, .0110)], f(u0, v0, X_S - X_F), f.x, f.y, -.0004, .0014, n=f.n, mat=PL, asm=a, bevel=.0004)
    # outlets with their collars
    for sd, s in SIDES:
        y0 = .0790 if s > 0 else .0870
        lib.lathe("fb_out_" + sd, [(OUT_R - .0020, y0), (OUT_R, y0), (OUT_R, .0940), (OUT_R + .0030, .0948), (OUT_R + .0030, .0985), (OUT_R, .0993), (OUT_R, OUT_Y - .0050), (OUT_R + .0010, OUT_Y - .0040), (OUT_R + .0010, OUT_Y - .0020),
                                     (OUT_R, OUT_Y - .0006), (OUT_R - .0006, OUT_Y), (OUT_R - .0020, OUT_Y)], origin=(OUT_X, 0, OUT_Z), axis=(0, s, 0), seg=56, closed=True, mat=PL, asm=a)
        # flap on its shaft, the lever outside in front
        yv = s * .1020
        lib.cyl("fb_shaft_" + sd, (.3880, yv, OUT_Z), (OUT_X + OUT_R + .0030, yv, OUT_Z), .0021, seg=16, mat=ZN, asm=a)
        lib.lathe("fb_boss_" + sd, [(.0022, 0), (.0044, 0), (.0044, .0040), (.0038, .0050), (.0022, .0050)], origin=(OUT_X - OUT_R + .0012, yv, OUT_Z), axis=(-1, 0, 0), seg=24, closed=True, mat=PL, asm=a)
        g = F((OUT_X, yv, OUT_Z), (1, 0, 0), (0, s * .30, .954))
        g.pl("fb_flap_" + sd, lib.circle2d(0, 0, OUT_R - .0028, 40), -.0008, .0008, mat="zinc", asm=a, bevel=0)
    # levers and rod: the straight rod joins both flaps over the dome [F nos. 230, 231]
    LV = {"L": V((.3892, -.0985, .8030)), "R": V((.3892, .0985, .8010))}
    for sd, s in SIDES:
        p = V((.3892, s * .1020, OUT_Z))
        L = (LV[sd] - p).length
        ex = (LV[sd] - p).normalized()
        ey = V((-1, 0, 0)).cross(ex)
        T.pl("fb_lever_" + sd, [(-.0045 * math.cos(q), .0045 * math.sin(q)) for q in np.linspace(-1.57, 1.57, 9)] + [(L + .0038 * math.cos(q), .0038 * math.sin(q)) for q in np.linspace(1.57, -1.57, 9)], p, ex, ey, 0, .0013, n=(-1, 0, 0),
             holes=[(0, 0, .0021), (L, 0, .0012)], mat=ZN, asm=a, bevel=.0002)
        lib.cyl("fb_pin_" + sd, LV[sd] + V((.0010, 0, 0)), LV[sd] - V((.0042, 0, 0)), .0014, seg=14, mat=ZN, asm=a)
        lib.ring("fb_eye_" + sd, LV[sd] - V((.0016, 0, 0)), LV[sd] - V((.0036, 0, 0)), .0032, .0014, seg=20, mat=ZN, asm=a)
    q0, q1 = LV["L"] - V((.0026, -.0030, 0)), LV["R"] - V((.0026, .0030, 0))
    lib.cyl("fb_rod", q0, q1, .0010, seg=12, mat=ZN, asm=a)
    # second, bent flat lever from the right-hand pin below the dome to its clip
    zf = X_F - .0016
    T.pl("fb_link", [(-.0960, .7700), (-.0600, .7560), (-.0340, .7430), (.0340, .7330), (.0350, .7375), (-.0320, .7475), (-.0580, .7605), (-.0940, .7745)], (zf, 0, 0), (0, -1, 0), (0, 0, 1), 0, .0012, n=(-1, 0, 0), mat=ZN, asm=a, bevel=.0002)
    lib.cyl("fb_link_pin", (X_F + .0010, -.0330, .7355), (zf - .0030, -.0330, .7355), .0022, seg=16, mat=ZN, asm=a)
    # upright zinc clip and the angle with two holes beside the dome
    T.pl("fb_angle", lib.rect2d(-.0730, -.0500, .7900, .8020), (X_F, 0, 0), (0, -1, 0), (0, 0, 1), -.0002, .0012, n=(-1, 0, 0), holes=[(-.0670, .7960, .0018), (-.0560, .7960, .0018)], mat=ZN, asm=a, bevel=.0002)
    T.pl("fb_clip", [(.0325, .7760), (.0455, .7760), (.0455, .8010), (.0325, .8010)], (X_F, 0, 0), (0, -1, 0), (0, 0, 1), -.0002, .0014, n=(-1, 0, 0), mat="zinc", asm=a, bevel=.0002)
    clip38("fb_38", (X_F - .0039, -.0390, .7870), (0, 0, 1), (-1, 0, 0), a, drop=.0025)
    # warning sticker below the dome
    T.pl("fb_sticker", [(.0200, .7030), (.0470, .7030), (.0335, .7265)], (X_F, 0, 0), (0, -1, 0), (0, 0, 1), 0, .0003, n=(-1, 0, 0), r=.0020, mat="label_red", asm=a, bevel=0)
    # screws 7 with lock rings 8 and washers 9 hold the strap on the housing; spring clips round the parting line
    for i, q in enumerate(np.radians((150, 205, 262, 318, 20))):
        p = np.array([math.cos(q), math.sin(q)]) * (R_H + (.0085 if i == 4 else 0))
        c = f(p[0], p[1], 0)
        r_ = (f.x * p[0] + f.y * p[1]).normalized()
        T.pl(f"fb_spring{i}", [(-.0065, 0), (.0065, 0), (.0070, .0012), (.0045, .0022), (-.0045, .0022), (-.0070, .0012)], c, f.n, r_, -.0055, .0055, mat="steel_brushed", asm=a, bevel=.0003)
    motor(a)
    return a


def motor(a):
    """911 571 320 32: motor with its dome in front, the drum of the fan behind it."""
    b = Asm("fresh_air_motor", "Fresh-air blower motor", "ancillaries", info={"Voltage": "12 V"}, parent=None, out=(-1, 0, .3))
    y, z = FAN
    lib.lathe("fbm_dome", [(0, .0165), (.0150, .0165), (.0205, .0150), (.0232, .0110), (.0236, .0030), (.0222, .0024), (.0222, .0014), (.0270, .0010), (.0270, .0002), (.0215, 0), (.0215, -.0080), (0, -.0080)], origin=(X_F, y, z), axis=(-1, 0, 0), seg=56, mat=PL, asm=b)
    lib.lathe("fbm_can", [(0, 0), (.0200, 0), (.0212, .0012), (.0212, .0660), (.0195, .0680), (.0060, .0680), (.0060, .0740), (0, .0740)], origin=(X_F + .0080, y, z), axis=(1, 0, 0), seg=48, mat="steel_brushed", asm=b)
    # drum of the fan: disc, hub and blades
    x0, x1 = X_F + .0080, X_B - .0040
    lib.lathe("fbm_disc", [(.0215, 0), (.0520, 0), (.0530, .0010), (.0520, .0020), (.0260, .0020), (.0235, .0090), (.0215, .0090)], origin=(x0 + .0005, y, z), axis=(1, 0, 0), seg=64, closed=True, mat=PL, asm=b)
    lib.ring("fbm_ring", (x1 - .0025, y, z), (x1, y, z), .0530, .0470, seg=64, mat=PL, asm=b)
    bl = []
    for k in range(32):
        t = 2 * math.pi * k / 32
        c = V((0, y + .0490 * math.cos(t), z + .0490 * math.sin(t)))
        ex = V((0, math.cos(t + .75), math.sin(t + .75)))
        bl.append(T.pl(f"fbm_blade{k}", [(-.0048, 0), (0, .0010), (.0048, 0), (.0048, .0008), (0, .0018), (-.0048, .0008)], c, ex, V((1, 0, 0)).cross(ex), x0 + .0020, x1 - .0020, n=(1, 0, 0), mat=PL, asm=b, bevel=0))
    lib.join("fbm_blades", bl, b)
    for k in range(3):                                              # spider that carries the motor in the inlet
        t = 2 * math.pi * (k / 3 + .08)
        c = V((X_B - .0012, y, z))
        ex = V((0, math.cos(t), math.sin(t)))
        T.pl(f"fbm_arm{k}", lib.rect2d(.0205, .0590, -.0040, .0040), c, ex, V((1, 0, 0)).cross(ex), 0, .0012, n=(1, 0, 0), mat="zinc", asm=b, bevel=.0002)
    return b


def ring10():
    a = Asm("fresh_air_ring", "Blower sealing ring", "ancillaries", info={"Material": "Foam"}, out=(.2, 0, 1))
    f = F((X_B + .0002, *HOUS), (0, -1, 0), (0, 0, 1), (1, 0, 0))
    P = inset(housing(), -.0050)
    P[:, 1] = np.minimum(P[:, 1], .8262 - HOUS[1])
    c = np.array([HOUS[0] - FAN[0], FAN[1] - HOUS[1]])
    t = np.arctan2(P[:, 1] - c[1], P[:, 0] - c[0])
    Q = np.stack([c[0] + .0585 * np.cos(t), c[1] + .0585 * np.sin(t)], 1)
    w = X_FOAM - X_B - .0004
    ringloft("fb_ring10", [[f(u, v, h) for u, v in L] for L, h in ((P, 0), (P, w), (Q, w), (Q, 0))], "foam", a)


def strap():
    """Black strap from the tab under the lip to the blower, bolt M6 x 20 with two washers; the screws 7 of the blower go through its lower end."""
    a = Asm("fresh_air_strap", "Blower strap", "ancillaries", info={"Bolt": "M6 x 20"}, out=(-1, 0, .3))
    y0 = cowl.TABS[2][0]
    P = [(.3856, .8420), (.3856, .8220), (.3840, .8060), (.3848, .7900), (.3898, .7780), (.3917, .7700), (.3917, .7360)]
    L = np.array(T.smooth_path([(x, 0, z) for x, z in P], 5))[:, [0, 2]]
    t = np.gradient(L, axis=0)
    n = np.stack([t[:, 1], -t[:, 0]], 1) / np.linalg.norm(t, axis=1)[:, None]
    n = n * np.sign(n[:, :1].sum())
    k = st((.8440 - L[:, 1]) / .1080)[:, None]
    yc = y0 + .0190 * k[:, 0]
    ob = lib.loft("fbs_strap", [[(p[0], y - w, p[1]) for w in (.0140, -.0140)] + [(p[0] + m[0] * .0013, y - w, p[1] + m[1] * .0013) for w in (-.0140, .0140)] for p, m, y in zip(L, n, yc)], mat="enamel_black", asm=a)
    m = n[0] * np.sign(n[0, 0]) if n[0, 0] else n[0]
    side = lambda i: max((L[i] + n[i] * .0013)[0], L[i][0])         # noqa: E731  rear face of the strap
    i = int(np.argmin(np.abs(L[:, 1] - .8325)))
    T.safe_cut(ob, [lib.cyl("cut_s", (.37, y0, .8325), (.40, y0, .8325), .0034, seg=24)] + [lib.cyl(f"cut_t{k}", (.37, y0 + .0190 + o, .7430), (.40, y0 + .0190 + o, .7430), .0027, seg=20) for k, o in enumerate((-.0075, .0075))], keep=.6)
    x = side(i) - .0013
    T.bolt("fbs_bolt", (x, y0, .8325), (-1, 0, 0), .0100, a, mat="zinc", h=.0043, washer=.0090, shank=.0029, L=.0200)      # M6 x 20
    lib.ring("fbs_washer2", (side(i), y0, .8325), (.3870, y0, .8325), .0060, .0032, seg=28, mat="zinc", asm=a)
    i = int(np.argmin(np.abs(L[:, 1] - .7430)))
    x = side(i) - .0013
    for k, o in enumerate((-.0075, .0075)):                         # 7, 8, 9: M5 x 10 into the housing
        p = V((x, y0 + .0190 + o, .7430))
        lib.ring(f"fbs_9_{k}", p, p - V((.0008, 0, 0)), .0050, .0027, seg=24, mat="zinc", asm=a)
        lib.ring(f"fbs_8_{k}", p - V((.0008, 0, 0)), p - V((.0020, 0, 0)), .0044, .0026, seg=24, mat="steel_brushed", asm=a)
        T.bolt(f"fbs_7_{k}", p - V((.0020, 0, 0)), (-1, 0, 0), .0080, a, mat="zinc", h=.0036, shank=.0024, L=.0110)
        lib.ring(f"fbs_boss{k}", (side(i), p.y, p.z), (X_F + .0004, p.y, p.z), .0062, .0025, seg=28, mat=PL, asm=a)
    return a, ob, y0


# ------------------------------------------------------------------------------------------------ 18, 19: control boxes
def floor_z(P):
    return np.array([float(B.shelf(p[0], p[1])) for p in P])


def collar(sd, s, a):
    """18A: the oval frame on the floor, high in front, the top level."""
    O, I = stadium(-.0012), stadium(-.0032)
    top = lambda P: .5600 + .370 * (P[:, 0] - .3530)                # noqa: E731
    z = lambda P, h: np.c_[P, floor_z(P) + h]                       # noqa: E731
    W = stadium(.0080)
    if s < 0:                                                       # cut away beside the master cylinder
        W[:, 1] = np.maximum(W[:, 1], np.where(W[:, 0] < .3900, .2975, 0))
    U = stadium(.0008)
    L = [z(I, -.0012), z(O, -.0012), z(O, .0014), z(W, .0014), z(W, .0034), z(U, .0040), np.c_[U, top(U) - .0050], np.c_[stadium(.0035), top(stadium(.0035)) - .0040], np.c_[stadium(.0035), top(stadium(.0035))], np.c_[I, top(I)]]
    ringloft(f"hc{sd}_flange", [Y(q, s) for q in L], PL, a, smooth=35)
    # screws 18D through the ears, speed nuts 18C on the floor, spring clips 18B
    for i, (x, y) in enumerate(C.HEAT_EARS):
        dz = float(B.shelf(x + .004, y) - B.shelf(x - .004, y)) / .008
        n = V((-dz, 0, 1)).normalized()
        p = V((x, s * y, float(B.shelf(x, y))))
        ex = V((1, 0, dz)).normalized()
        T.pl(f"hc{sd}_ear{i}", [(.0085 * math.cos(q), .0085 * math.sin(q)) for q in np.linspace(0, 2 * math.pi, 28, endpoint=False)], p, ex, (0, 1, 0), .0012, .0034, n=n, holes=[(0, 0, .0026)], mat=PL, asm=a, bevel=.0003)
        T.bolt(f"hc{sd}_18D{i}", p + n * .0034, n, .0080, a, mat="zinc", h=.0036, washer=.0052, wt=.0008, shank=.0023, L=.0190)
        T.pl(f"hc{sd}_18C{i}", lib.rect2d(-.0075, .0075, -.0060, .0060), p - n * .0016, ex, (0, 1, 0), -.0012, 0, n=n, holes=[(0, 0, .0023)], mat="steel_dark", asm=a, bevel=.0002)
    for i, y in enumerate((.3000, .3700)):                          # 18B: spring wire over the rim of the box
        x = .4130
        zt = .5600 + .370 * (x - .3530)
        o = -1 if i == 0 else 1
        lib.tube(f"hc{sd}_18B{i}", [tuple(Y([x, y + o * u, zt + v], s)) for u, v in ((.0040, -.0085), (.0085, -.0060), (.0088, .0010), (.0050, .0072), (.0010, .0060), (.0018, .0030))], .0009, seg=10, fillet=.002, mat="steel_brushed", asm=a)


def box(sd, s):
    a = Asm("heater_box_" + ("left" if s < 0 else "right"), "Front heater control box, " + ("left" if s < 0 else "right"), "ancillaries", info={"Mixes": "Hot air and fresh air", "To": "Windshield and footwell"}, out=(-.4, s * .3, 1))
    collar(sd, s, a)
    X, Yc = BOX
    top = lambda P: .5600 + .370 * (P[:, 0] - .3530) + .0004        # noqa: E731
    # skirt from the collar to the block
    e = (1, 0, 0)
    L = []
    q = stadium(.0030)
    L += [np.c_[q, top(q)], np.c_[q, top(q) + .0035]]
    q = stadium(-.0010)
    L += [np.c_[q, top(q) + .0045]]
    end = sup((X + .0085, Yc, Z0 + .0010), (0, 0, 1), .0418, .0390, e, p=6)
    for k in (.35, .7, 1.0):
        w = 1 - (1 - k) ** 1.6
        base = np.c_[stadium(-.0010), top(stadium(-.0010)) + .0045]
        g = base * (1 - w) + end * w
        g[:, 2] = base[:, 2] * (1 - k) + end[:, 2] * k
        L.append(g)
    shell(f"hc{sd}_skirt", [Y(g, s) for g in L], .0020, a, PL)
    # block: a drum across the car with the shut-off slides, square above and below
    dx, dz, r = DRUM
    P = hull([(dx + r * math.cos(t), dz + r * math.sin(t)) for t in np.linspace(0, 2 * math.pi, 72, endpoint=False)] + [(X + .0500, Z0 + .002), (X + .0500, Z1 - .001), (X - .0350, Z1), (X - .0330, Z0)])
    P = resample(np.r_[np.array(P, float), np.array(P[:1], float)], 97)[:-1]
    I = inset(P, .0024)
    y0, y1 = Yc - .0400, Yc + .0400
    f = lambda Q, y: [(u, s * y, v) for u, v in Q]                  # noqa: E731
    o = lib.loft(f"hc{sd}_block", [f(inset(P, .0020), y0), f(P, y0 + .0020), f(P, y1 - .0020), f(inset(P, .0020), y1)], mat=PL, asm=a, smooth=40)
    cut = [lib.loft("cut_i", [f(I, y0 + .0024), f(I, y1 - .0024)]),
           lib.prism("cut_t", lib.rect2d(X - .0310, X + .0440, *sorted((s * (y0 + .006), s * (y1 - .006)))), "XY", Z0 - .010, Z1 + .010),
           lib.cyl("cut_s", (dx, s * (y0 - .01), dz), (dx, s * (y1 + .01), dz), R_ST - .0020, seg=48)]
    T.safe_cut(o, cut, keep=.03)
    for i, y in enumerate((-.0230, -.0080, .0080, .0230)):          # ribbed bands round the drum
        b = inset(P, -.0016)
        ringloft(f"hc{sd}_band{i}", [f(P, Yc + y - .0014), f(b, Yc + y - .0010), f(b, Yc + y + .0010), f(P, Yc + y + .0014)], PL, a)
    # stubs: inboard for the fresh air, outboard for the hot air
    for i, (ya, yb) in enumerate(((y0 + .001, IN_Y), (y1 - .001, OUT_BY))):
        d = 1 if yb > ya else -1
        L_ = abs(yb - ya)
        lib.lathe(f"hc{sd}_stub{i}", [(R_ST - .0020, 0), (R_ST, 0), (R_ST, L_ - .0050), (R_ST + .0009, L_ - .0040), (R_ST + .0009, L_ - .0022), (R_ST, L_ - .0006), (R_ST - .0008, L_), (R_ST - .0020, L_)], origin=(dx, s * ya, dz), axis=(0, s * d, 0), seg=56, closed=True, mat=PL, asm=a)
        g = F((dx, s * (ya - d * .004), dz), (1, 0, 0), (0, .25 * d, .968))
        g.pl(f"hc{sd}_flap{i}", lib.circle2d(0, 0, R_ST - .0034, 40), -.0007, .0007, mat="zinc", asm=a, bevel=0)
    hood(sd, s, a)
    levers(sd, s, a)
    return a


HOOD = [((.4150, .3780, .6985), 0, .0500, .0430, 3.2), ((.4150, .3780, .7060), 0, .0500, .0430, 3.2), ((.4140, .3765, .7250), 1, .0497, .0425, 2.9), ((.4125, .3725, .7450), 5, .0483, .0412, 2.6),
        ((.4125, .3660, .7630), 13, .0452, .0390, 2.4), ((.4160, .3580, .7800), 24, .0405, .0360, 2.2), ((.4205, .3500, .7905), 38, .0345, .0328, 2.05), (tuple(MOUTH - MOUTH_N * .0120), 45, .0312, .0310, 2.0), (tuple(MOUTH - MOUTH_N * .0105), 45, R_M, R_M, 2.0), (tuple(MOUTH), 45, R_M, R_M, 2.0)]


def hood(sd, s, a):
    """The tall black hood, bent back and inwards to the outlet under the lip; parting line across it [F nos. 230, 232]."""
    L = []
    for c, an, u, v, p in HOOD:
        q = math.radians(an)
        L.append(sup(c, (math.sin(q), 0, math.cos(q)), u, v, (math.cos(q), 0, -math.sin(q)), p=p))
    L = np.array(L)
    # spline through the loops
    G = np.stack([np.array(T.smooth_path([tuple(q) for q in L[:, j]], 4)) for j in range(L.shape[1])], 1)
    shell(f"hc{sd}_hood", [Y(g, s) for g in G], .0022, a, PL, smooth=60)
    lib.ring(f"hc{sd}_mouth", tuple(Y(MOUTH - MOUTH_N * .0040, s)), tuple(Y(MOUTH - MOUTH_N * .0010, s)), R_M + .0002, R_M - .0010, seg=56, mat=PL, asm=a)
    # rim of the hood on the rim of the block
    rim = lambda d, z: Y(sup((BOX[0] + .0010, .3765, z), (0, 0, 1), .0500 + d, .0440 + d, (1, 0, 0), p=3.4), s)      # noqa: E731
    ringloft(f"hc{sd}_rim", [rim(-.0010, .6990), rim(.0040 - .0010, .6990), rim(.0030, .7022), rim(-.0010, .7026)], PL, a)
    ringloft(f"hc{sd}_rim2", [rim(-.0050, .6952), rim(.0030, .6952), rim(.0030, .6988), rim(-.0050, .6988)], PL, a)
    # parting line: a thin raised seam from low inboard in front to high outboard behind
    G = np.array([Y(g, s) for g in G])
    cg = G.mean(1)
    best = []
    n = np.array([-.15, -s * .62, .77])
    n /= np.linalg.norm(n)
    p0 = Y([.4140, .3700, .7480], s)
    for j in range(G.shape[1]):
        c = G[:, j]
        h = (c - p0) @ n
        i = np.nonzero((h[:-1] <= 0) & (h[1:] > 0))[0]
        if len(i):
            t = -h[i[0]] / (h[i[0] + 1] - h[i[0]])
            q = c[i[0]] * (1 - t) + c[i[0] + 1] * t
            best.append(q + (q - cg[i[0]]) / np.linalg.norm(q - cg[i[0]]) * .0001)
    if len(best) > N * .95:
        lib.tube(f"hc{sd}_seam", [tuple(q) for q in best + best[:1]], .0008, seg=8, fillet=0, mat=PL, asm=a, smooth=70)
    # retainers 27 round the rim: 12 on each box
    for k in range(12):
        t = 2 * math.pi * (k + .5) / 12
        P = sup((BOX[0] + .0010, .3765, .6990), (0, 0, 1), .0530, .0470, (1, 0, 0), p=3.4)
        j = int(round(t / (2 * math.pi) * N)) % N
        p, q = P[j], P[(j + 1) % N]
        d = (q - p) / np.linalg.norm(q - p)
        o = np.array([d[1], -d[0], 0])
        T.pl(f"hc{sd}_27_{k}", [(.0010, -.0052), (.0010, .0046), (-.0040, .0046), (-.0040, .0038), (.0002, .0038), (.0002, -.0044), (-.0040, -.0044), (-.0040, -.0052)], tuple(Y(p + o * .0002, s)), tuple(Y(o, s)), (0, 0, 1), -.0045, .0045, mat="steel_brushed", asm=a, bevel=.0001)
    if s > 0:                                                       # stub for the small hose; closed by cap 813-10/6 on cars with air conditioning
        c, d = V((.4056, .3268, .7656)), V((-.10, -.90, .42)).normalized()
        lib.lathe("hcR_nipple", [(.0085, -.0080), (.0110, -.0080), (.0110, .0140), (.0104, .0150), (.0085, .0150)], origin=c, axis=d, seg=36, closed=True, mat=PL, asm=a)
        b = Asm("heater_box_cap", "Control box closure", "ancillaries", info={"Fitted with": "Air conditioning"}, out=(-.6, -.4, .8))
        lib.lathe("hc6_cap", [(.0112, .0072), (.0140, .0072), (.0140, .0185), (.0130, .0200), (.0060, .0200), (.0060, .0186), (.0112, .0180)], origin=c, axis=d, seg=40, closed=True, mat="rubber", asm=b)
        lib.cyl("hc6_disc", c + d * .0168, c + d * .0184, .0085, seg=32, mat="rubber", asm=b)


def levers(sd, s, a):
    """Lever plate on the front end: two sheet levers with a toothed edge, their pins with the spring clamps 477 819 343, the clips 38 of the cables; the second lever at the back."""
    X0 = DRUM[0] - DRUM[2] - .0002                                  # most forward line of the drum
    Yc, dz = BOX[1], DRUM[1]
    f = F(tuple(Y([X0 + .0010, Yc, dz], s)), (0, s, 0), (0, 0, 1), (-1, 0, 0))      # u outboard, v up, w forward
    f.pl(f"hc{sd}_plate", [(-.0330, -.0300), (.0060, -.0330), (.0160, -.0200), (.0330, -.0160), (.0330, .0200), (.0180, .0330), (-.0300, .0330), (-.0350, .0100)], 0, .0014, holes=[(-.0160, .0100, .0022), (.0140, .0020, .0022)], r=.0030, mat=ZN, asm=a, bevel=.0002)
    for i, (u, v, an) in enumerate(((-.0160, .0100, 205), (.0140, .0020, 118))):
        g = f.move(u, v, .0016 + .0022 * i).turn(an)
        teeth = [(R * math.cos(t), R * math.sin(t)) for k, t in enumerate(np.radians(np.linspace(-34, 34, 25))) for R in ((.0200, .0218)[k % 2],)]
        g.pl(f"hc{sd}_sector{i}", [(-.0050, -.0050), (.0040, -.0062)] + teeth + [(.0040, .0062), (-.0050, .0050)], 0, .0013, holes=[(0, 0, .0021)], mat=ZN, asm=a, bevel=0)
        lib.cyl(f"hc{sd}_pivot{i}", f(u, v, -.0010), f(u, v, .0068), .0020, seg=16, mat=ZN, asm=a)
        lib.lathe(f"hc{sd}_clip{i}", [(.0020, 0), (.0042, 0), (.0042, .0008), (.0020, .0008)], origin=f(u, v, .0052), axis=f.n, seg=24, closed=True, mat="steel_dark", asm=a)
    f.pl(f"hc{sd}_link", [(-.0200, -.0100), (-.0165, -.0125), (.0085, .0170), (.0050, .0195)], .0052, .0062, holes=[(*LINK[0], .0009), (*LINK[1], .0009)], mat=ZN, asm=a, bevel=.0002)
    # abutments of the cable sheaths: high on the outboard side and low on the inboard side, the sheath under a clip 38 (hcL_38_0: heater_cables.py)
    f.pl(f"hc{sd}_abut0", [(.0180, .0180), (.0330, .0180), (.0330, .0400), (.0180, .0400)], .0014, .0026, r=.0015, mat=ZN, asm=a, bevel=.0002)
    f.pl(f"hc{sd}_abut1", [(-.0460, -.0175), (-.0290, -.0175), (-.0290, -.0035), (-.0460, -.0035)], .0014, .0026, r=.0015, mat=ZN, asm=a, bevel=.0002)
    clip38(f"hc{sd}_38_1", (.3704, s * .3340, .6455), (0, s, 0), f.n, a)
    # second lever at the back, on the side of the bulkhead: the doors for warm air [forum reports; shape and place E]
    g = F((BOX[0] + .0500 + .0018, s * Yc, .6450), (0, s, 0), (0, 0, 1), (1, 0, 0))
    g.pl(f"hc{sd}_rplate", [(-.0320, -.0190), (.0060, -.0190), (.0100, -.0140), (.0100, .0120), (.0060, .0170), (-.0320, .0170)], 0, .0012, r=.0020, holes=[(0, -.0020, .0020)], mat=ZN, asm=a, bevel=.0002)
    g.pl(f"hc{sd}_rlever", [(.0036 * math.cos(q), .0080 + .0036 * math.sin(q)) for q in np.linspace(0, math.pi, 9)] + [(.0036 * math.cos(q), -.0120 + .0036 * math.sin(q)) for q in np.linspace(math.pi, 2 * math.pi, 9)], .0024, .0036,
         holes=[(0, .0080, .0009), (0, -.0120, .0009), (0, -.0020, .0020)], mat=ZN, asm=a, bevel=.0002)
    lib.cyl(f"hc{sd}_rpivot", g(0, -.0020, -.0030), g(0, -.0020, .0050), .0020, seg=16, mat=ZN, asm=a)
    lib.lathe(f"hc{sd}_rcollar", [(.0020, .0038), (.0034, .0038), (.0034, .0046), (.0020, .0046)], origin=g(0, -.0020, 0), axis=g.n, seg=24, closed=True, mat="steel_dark", asm=a)
    for i, q in enumerate(((-.0280, -.0020), (.0065, .0070))):
        lib.lathe(f"hc{sd}_rrivet{i}", [(0, -.0030), (.0015, -.0030), (.0015, .0012), (.0028, .0012), (.0024, .0020), (0, .0023)], origin=g(*q, 0), axis=g.n, seg=20, mat=ZN, asm=a)
    for i, v in enumerate((.0080, -.0120)):
        if s < 0 or i:
            clip38(f"hc{sd}_38_r{i}", g(-.0220, v, .0034), (0, s, 0), g.n, a, lip=.0030)


LINK = ((.0048, .0160), (-.0163, -.0090))                           # holes in the link of the front levers, u and v of the lever plate


def clip38(name, c, d, up, asm, drop=.0022, R=.0022, w=.0070, t=.0006, lip=.0040):
    """38: strip bent over the sheath (radius R, middle c, direction d); its feet lie `drop` below the middle, their ends turned up."""
    c, d, up = V(c), V(d).normalized(), V(up).normalized()
    e = d.cross(up)
    r = R + .0001
    half = [(-r - lip, -drop + .0016), (-r - lip + .0010, -drop + .0002), (-r - .0012, -drop), (-r - .0002, -drop + .0010)] + [(r * math.cos(q), r * math.sin(q)) for q in np.radians(np.linspace(172, 90, 8))]
    prof = half + [(-x, h) for x, h in half[-2::-1]]
    sheet(name, [[tuple(c + e * x + up * h + d * (w * f)) for f in (-.5, 0, .5)] for x, h in prof], t, "zinc", asm, up=tuple(up))


def footwell():
    """33: louvred oval vents under the floor, held from below by two screws 34 each."""
    for sd, s in SIDES:
        a = Asm("footwell_vent_" + ("left" if s < 0 else "right"), "Footwell air distributor", "interior", info={"Screws": "2 x M5 x 15"}, out=(-.2, s * .2, -1))
        z = lambda P, h: np.c_[P, np.array([float(B.shelf(p[0], p[1])) for p in P]) + h]      # noqa: E731
        lo = -.0014
        O, W, I = stadium(-.0040), stadium(.0070), stadium(-.0060)
        if s < 0:
            W[:, 1] = np.maximum(W[:, 1], np.where(W[:, 0] < .3900, .2975, 0))
        ringloft(f"fv{sd}_frame", [Y(q, s) for q in (z(I, lo + .0050), z(O, lo + .0050), z(O, lo), z(W, lo), z(W, lo - .0022), z(stadium(.0040), lo - .0052), z(I, lo - .0056))], PL, a, smooth=35)
        x0, y0, h, r = C.HEAT_OVAL
        for k in range(9):                                          # slanted blades across the car, a web lengthwise
            x = x0 + (k - 4) * .0128
            w = math.sqrt(max((r - .0055) ** 2 - max(abs(x - x0) - h, 0) ** 2, 0))
            dz = float(B.shelf(x + .004, y0) - B.shelf(x - .004, y0)) / .008
            ex = V((1, 0, dz)).normalized()
            n = V((-dz, 0, 1)).normalized()
            p = V((x, s * y0, float(B.shelf(x, y0)) + lo - .0010))
            T.pl(f"fv{sd}_blade{k}", lib.rect2d(-w, w, -.0070, .0070), p, (0, 1, 0), (ex * .75 + n * .66).normalized(), -.0007, .0007, mat=PL, asm=a, bevel=0)
        for i, (x, y) in enumerate(C.VENT_EARS):
            dz = float(B.shelf(x + .004, y) - B.shelf(x - .004, y)) / .008
            n = V((-dz, 0, 1)).normalized()
            p = V((x, s * y, float(B.shelf(x, y)))) + n * (lo - .0024)
            T.pl(f"fv{sd}_ear{i}", lib.circle2d(0, 0, .0075, 28), p, V((1, 0, dz)).normalized(), (0, 1, 0), 0, .0022, n=n, holes=[(0, 0, .0027)], mat=PL, asm=a, bevel=.0002)
            lib.ring(f"fv{sd}_36_{i}", p - n * .0008, p, .0050, .0027, seg=28, mat="zinc", asm=a)
            lib.ring(f"fv{sd}_35_{i}", p - n * .0020, p - n * .0008, .0044, .0026, seg=28, mat="steel_brushed", asm=a)
            sc = lib.lathe(f"fv{sd}_34_{i}_screw", [(0, .0130), (.0024, .0130), (.0024, 0), (.0046, 0), (.0046, -.0018), (.0036, -.0030), (0, -.0032)], origin=p - n * .0020, axis=n, seg=28, mat="zinc", asm=a)
            T.safe_cut(sc, [lbox("cut_ph", p - n * .0053, (0, 1, 0), V((1, 0, dz)).normalized(), (-.0024, .0024), (-.0005, .0005), (0, .0018), n=n)])
            T.nut(f"fv{sd}_34_{i}_nut", p - n * (lo - .0024) + n * .0002, n, .0080, a, h=.0040, bore=.0024)


# ------------------------------------------------------------------------------------------------ 25, 26: defroster nozzles
def nozzle(sd, s):
    from . import dash
    a = Asm("defroster_nozzle_" + sd, "Defroster nozzle, " + ("left" if s < 0 else "right"), "ancillaries", info={"To": "Windshield"}, out=(.2, s * .2, 1))
    y0, y1 = .2470, .3830
    sx = lambda v: float(dash.x_front(v)) + .0290                   # noqa: E731  middle line of the slot in the dash
    k = N
    t = np.linspace(0, 2 * math.pi, k, endpoint=False)
    yc, hy, xc = (y0 + y1) / 2, (y1 - y0) / 2, sx((y0 + y1) / 2)
    zc = float(dash.top_z(xc, yc))
    r = .0262
    m, d0 = np.array(MOUTH + MOUTH_N * .0300), np.array([math.sqrt(.5), 0, math.sqrt(.5)])
    Q0, Q3 = m + d0 * .0200, np.array([xc, yc, zc - .0245])
    Q1, Q2 = Q0 + d0 * .0360, Q3 - np.array([0, 0, .0340])
    Q0[1] = Q1[1] = m[1]

    def loop(c, d, a, b, p, w):                                     # superellipse across the way d, half axes a (thin) and b (wide); w - how much it follows the dash
        e = np.array([d[2], 0, -d[0]])
        q = (np.abs(np.cos(t)) ** p + np.abs(np.sin(t)) ** p) ** (-1 / p)
        G = c + (a * q * np.cos(t))[:, None] * e + (b * q * np.sin(t))[:, None] * np.array([0, 1, 0])
        xm = np.array([sx(v) for v in G[:, 1]])
        G[:, 0] += w * (xm - xc)
        G[:, 2] += w * (np.array([float(dash.top_z(u, v)) for u, v in zip(xm, G[:, 1])]) - zc)
        return G
    L = [loop(m + d0 * u, d0, r, r, 2, 0) for u in (0, .0100)]
    for w in np.linspace(0, 1, 23):                                 # bent, then widened and flattened on its way to the slot
        c = (1 - w) ** 3 * Q0 + 3 * (1 - w) ** 2 * w * Q1 + 3 * (1 - w) * w * w * Q2 + w ** 3 * Q3
        d = (1 - w) ** 2 * (Q1 - Q0) + 2 * (1 - w) * w * (Q2 - Q1) + w * w * (Q3 - Q2)
        g = float(st((w - .22) / .72))
        c[1] = m[1] + (yc - m[1]) * g
        d = np.array([d[0], 0, d[2]]) / math.hypot(d[0], d[2])
        L.append(loop(c, d, r + (.0098 - r) * float(st(w / .92)), r + (hy - r) * g, 2 + 6 * g ** 2, g ** 2))
    end = Q3 + np.array([0, 0, .0110])
    L.append(loop(end, np.array([0, 0, 1.0]), .0098, hy, 8, 1))
    shell(f"dn{sd}_nozzle", [Y(g, s) for g in L], .0013, a, PL, smooth=60)
    H = [loop(end + np.array([0, 0, u]), np.array([0, 0, 1.0]), a_, b_, 8, 1) for u, a_, b_ in ((-.0015, .0088, hy - .0010), (-.0015, .0118, hy + .0020), (.0001, .0118, hy + .0020), (.0001, .0088, hy - .0010))]
    ringloft(f"dn{sd}_lip", [Y(g, s) for g in H], PL, a)
    # two halves clipped together: flange along both sides
    for j, o in ((k // 4, 1), (3 * k // 4, -1)):
        P = np.array([g[j] for g in L[1:-1]])
        t_ = np.gradient(P, axis=0)
        t_ /= np.linalg.norm(t_, axis=1)[:, None]
        w = np.array([0, o, 0]) - t_ * t_[:, 1:2] * o
        w /= np.linalg.norm(w, axis=1)[:, None]
        nn = np.cross(t_, w)
        lib.loft(f"dn{sd}_seam{o}", [[tuple(Y(p + a_ * u + b_ * v, s)) for a_, b_ in ((-.0004, -.0010), (.0042, -.0010), (.0042, .0010), (-.0004, .0010))] for p, u, v in zip(P, w, nn)], mat=PL, asm=a)
    b = Asm("defroster_sleeve_" + sd, "Defroster hose piece", "ancillaries", info={"Diameter": "63 mm"}, out=(.1, s * .3, 1))      # 25
    n25, L25 = 43, .0450
    L = [MOUTH - MOUTH_N * .0085 + MOUTH_N * u for u in np.linspace(0, L25, n25)]
    ro = np.array([.0344 - .0009 * (i % 2) for i in range(n25)])
    ri = np.where(np.linspace(0, L25, n25) < .0092, R_M + .0002, .0270)
    duct(f"dn{sd}_sleeve25", [tuple(Y(p, s)) for p in L], ro, ri, b, "hose_tan", seg=60, smooth=36)
    return a


# ------------------------------------------------------------------------------------------------ 24: duct to the middle nozzle of the dash
DUCT_IN = V((.5260, .1860, .7800))                                  # its round mouth: middle and axis, out of the duct
DUCT_N = V((-.58, .16, -.80)).normalized()
R_DUCT = .0300


def vent_duct():
    """24: flat and wide behind the nozzle, round at the hose; over the bulkhead it passes through a notch in the sheet. 24A: seal between the two."""
    from . import dash
    y0, y1, z0, z1 = dash.VENT
    a = Asm("vent_duct", "Air duct to the centre nozzle", "ancillaries", info={"To": "Centre fresh air nozzle"}, out=(-.4, 0, 1))
    xb = dash.X_NOSE + .0190 - .0820 - .0002                        # rear of the nozzle's own gasket
    c1 = np.array([xb - .0062, (y0 + y1) / 2, (z0 + z1) / 2])
    t = np.linspace(0, 2 * math.pi, N, endpoint=False)

    def loop(c, d, w, h, p):                                        # w - half width along y, h - half height, p - superellipse
        d = np.array(d, float) / np.linalg.norm(d)
        e = np.cross(d, (0, 1.0, 0))
        e /= np.linalg.norm(e)
        f = np.cross(e, d)
        q = (np.abs(np.cos(t)) ** p + np.abs(np.sin(t)) ** p) ** (-1 / p)
        return np.array(c) + (w * q * np.cos(t))[:, None] * f + (h * q * np.sin(t))[:, None] * e
    W, H = (y1 - y0) / 2 - .0010, (z1 - z0) / 2 - .0010
    m, d0 = np.array(DUCT_IN), -np.array(DUCT_N)
    P = [m, m + d0 * .0200, (.5650, .1560, .8220), (.5850, .1480, .8440), (.6120, .1370, .8630), (.6350, c1[1], c1[2] - .0004), tuple(c1)]
    G = np.array(T.smooth_path([tuple(q) for q in P], 6))
    s_ = np.r_[0, np.cumsum(np.linalg.norm(np.diff(G, axis=0), axis=1))]
    u = s_ / s_[-1]
    D = np.gradient(G, axis=0)
    D[0], D[-1] = d0, (1, 0, 0)
    k = st((u - .12) / .80)
    L = [loop(c, d, R_DUCT + (W - R_DUCT) * float(q), R_DUCT + (H - R_DUCT) * float(st(v / .42)), 2 + 5 * float(q)) for c, d, q, v in zip(G, D, k, u)]
    for l in L:                                                     # shallow recess under the ball socket of the wiper linkage
        q = np.linalg.norm((l - np.array((.5660, .1060, .8540))) / np.array((.030, .060, .030)), axis=1)
        l += np.outer(.0052 * np.clip(1 - q * q, 0, 1) ** 1.5, (.707, 0, -.707))
    shell("vd_duct", L, .0018, a, PL, smooth=50)
    lib.ring("vd_bead", m + d0 * .0030, m + d0 * .0052, R_DUCT + .0010, R_DUCT - .0004, seg=60, mat=PL, asm=a)
    e = loop(c1, (1, 0, 0), W + .0024, H + .0024, 7)
    i = loop(c1, (1, 0, 0), W - .0006, H - .0006, 7)
    o = np.array([1.0, 0, 0])
    ringloft("vd_rim", [i - o * .0030, e - o * .0030, e, i], PL, a)
    for j, sg in ((N // 2, -1), (0, 1)):                            # ribs along both sides [S]
        q = np.array([l[j] for l in L[3:-2]])
        lib.loft(f"vd_rib{sg}", [[tuple(v + np.array([0, sg * a_, b_])) for a_, b_ in ((-.0010, -.0010), (.0034, -.0010), (.0034, .0010), (-.0010, .0010))] for v in q], mat=PL, asm=a)
    b = Asm("vent_duct_seal", "Centre nozzle seal", "ancillaries", info={"Material": "Foam"}, out=(0, 0, 1))
    e, i = loop(c1, (1, 0, 0), W + .0030, H + .0030, 7), loop(c1, (1, 0, 0), W - .0010, H - .0010, 7)
    ringloft("vd_seal24A", [i + o * .0002, e + o * .0002, e + o * .0060, i + o * .0060], "foam", b)


# ------------------------------------------------------------------------------------------------ 3, 22, 41: hoses
def hoses():
    y0 = OUT_Y
    for sd, s in SIDES:
        key = "fresh_air_hose_" + ("left" if s < 0 else "right")
        a = Asm(key, "Fresh-air hose, " + ("left" if s < 0 else "right"), "ancillaries", info={"Diameter": "61 mm"}, out=(-.5, s * .3, .8))
        dx, dz = DRUM[0], DRUM[1]
        P = [(OUT_X, y0 - .0135, OUT_Z), (OUT_X, y0, OUT_Z), (OUT_X - .001, y0 + .0220, OUT_Z - .0010), (.4210, .1720, .7580), (.4170, .2020, .7300), (.4130, .2280, .6980), (.4100, .2520, .6730), (dx, .2740, .6590), (dx, IN_Y, dz), (dx, IN_Y + .0180, dz)]
        Q = resample(np.array(fine(P, .006, 6)), 500)
        L = float(np.linalg.norm(np.diff(Q, axis=0), axis=1).sum())
        n = int(L / .0048) * 2 + 1
        Q = resample(Q, n)
        u = np.linspace(0, L, n)
        e = np.minimum(u, L - u)
        ro = np.where(e < .0150, R_ST + .0030, R_ST + .0030 - .0022 * (np.arange(n) % 2))
        ro = np.where((e >= .0150) & (np.arange(n) % 2 == 0), R_ST + .0034, ro)
        ri = np.full(n, R_ST + .0010) - np.where(e < .0150, 0, .0012)
        duct(f"fh{sd}_hose", [tuple(Y(p, s)) for p in Q], ro, ri, a, RUB, seg=52, smooth=40)
        worm(f"fh{sd}_23a", tuple(Y([OUT_X, y0 - .0065, OUT_Z], s)), (0, s, 0), R_ST + .0030, a, to=(-1, 0, .3), w=.0110, mat=ZN)
        worm(f"fh{sd}_23b", tuple(Y([dx, IN_Y + .0095, dz], s)), (0, s, 0), R_ST + .0030, a, to=(-.7, 0, .7), w=.0110, mat=ZN)
        # hot air: fabric hose 41 from the outboard stub to the elbow 813-10/35, 36 in the corner behind the wheel arch
        a = Asm("hot_air_hose_" + ("left" if s < 0 else "right"), "Hot-air hose, " + ("left" if s < 0 else "right"), "ancillaries", info={"Diameter": "63 mm", "From": "Heat exchanger"}, out=(-.4, s, .8))
        P = [(dx, OUT_BY - .0220, dz), (dx, OUT_BY, dz), *ELBOW[:1], ELBOW_IN]
        Q = corr(f"hh{sd}_hose41", [tuple(Y(p, s)) for p in P], R_ST + .0040, a, wall=.0022)
        worm(f"hh{sd}_23", tuple(Y([dx, OUT_BY - .0120, dz], s)), (0, s, 0), R_ST + .0030, a, to=(-1, 0, .1), w=.0110, mat=ZN)


ELBOW = [(.4110, .4560, .6530)]
ELBOW_IN = (.4130, .4760, .6500)
STUB, STUB_D = (.4230, .4960, .6560), (.95, -.04, .30)               # stub of the elbow for the hose to the side vent


def elbows():
    """813-10/35, 36: elbows from the hot-air duct of the body, with a small stub on top for the vents beside the dash (from 1982); ring 40 seals them in the body."""
    hp, hd = V(C.HOT_PORT), V(C.HOT_D)
    for sd, s in SIDES:
        a = Asm("hot_air_elbow_" + ("left" if s < 0 else "right"), "Hot-air distributor, " + ("left" if s < 0 else "right"), "ancillaries", info={"From": "Heater duct in the sill"}, out=(-.3, s, .6))
        P = [(.4110, .4590, .6528), (.4125, .4740, .6502), (.4170, .4900, .6420), (.4220, .5060, .6260), tuple(hp), tuple(hp + hd * .0160), tuple(hp + hd * .0300)]
        L = fine(P, .0040, 8)
        n = len(L)
        u = np.linspace(0, 1, n)
        ro = np.where(u < .17, .0354, .0338 - .0034 * st((u - .30) / .30))
        ri = np.where(u < .17, R_ST + .0041, ro - .0020)
        duct(f"he{sd}_elbow", [tuple(Y(p, s)) for p in L], ro, ri, a, PL, seg=52)
        # stub, leaning back
        q, d = V(STUB), V(STUB_D).normalized()
        lib.lathe(f"he{sd}_stub", [(.0145, 0), (.0165, 0), (.0165, .0440), (.0172, .0450), (.0172, .0466), (.0163, .0480), (.0145, .0480)], origin=tuple(Y(q, s)), axis=tuple(Y(d, s)), seg=40, closed=True, mat=PL, asm=a)
        # seal 40, flat oval because the floor lies at a slant under the pipe
        e2 = V((0, -math.sqrt(.5), -math.sqrt(.5)))
        t = np.linspace(0, 2 * math.pi, N, endpoint=False)
        ring = lambda r, k: Y(np.array([np.array(hp + V((1, 0, 0)) * r * c + e2 * r * q + hd * (float(C.hot_floor(r * c, r * q)) - k)) for c, q in zip(np.cos(t), np.sin(t))]), s)      # noqa: E731
        ringloft(f"he{sd}_ring40", [ring(.0318, .0024), ring(.0405, .0024), ring(.0405, .0080), ring(.0318, .0080)], "foam", a)


# ------------------------------------------------------------------------------------------------ 4, 5: drain of the inlet box
DRAIN = [(.4765, .0310, .6860), (.4765, .0310, .6700), (.4800, .0360, .6480), (.4740, .0530, .6120), (.4705, .0595, .5860), (.4680, .0645, .5600), (.4540, .0670, .5340), (.4100, .0670, .4900),
         (.3480, .0740, .4420), (.3065, .0880, .4100), (.2740, .0890, .3740), (.2400, .0885, .3200), (.2420, .0890, .2760), (.2780, .0960, .2620), (.2840, .0960, .2480), (.2845, .0960, .2330)]


def drain():
    """4: ribbed hose from the lowest point of the inlet box through the box under the lid to a hole in the floor [route: Porsche Club GB, 911 SC register]; 5: spring clip."""
    a = Asm("fresh_air_drain", "Water drain hose", "ancillaries", info={"Length": "600 mm", "Leads": "Under the car"}, out=(-.4, .3, -.6))
    p = V(DRAIN[0])
    lib.ring("fdr_stub", (p.x, p.y, .6900), (p.x, p.y, .6640), .0088, .0070, seg=36, mat=PL, asm=a)
    Q = resample(np.array(fine(DRAIN, .006, 6)), 900)
    L = float(np.linalg.norm(np.diff(Q, axis=0), axis=1).sum())
    n = int(L / .0036) * 2 + 1
    Q = resample(Q, n)
    u = np.linspace(0, L, n)
    ro = np.where(u < .0200, .0108, .0110 - .0014 * (np.arange(n) % 2))
    ri = np.where(u < .0225, .0090, .0082)
    k = u > .0020
    duct("fdr_hose4", Q[k], ro[k], ri[k], a, RUB, seg=36, smooth=40)
    c = V((p.x, p.y, .6740))
    lib.spring("fdr_clip5", tuple(c - V((0, 0, .0020))), .0114, .0007, .0040, turns=1.9, seg=8, axis=(0, 0, 1), mat="steel_brushed", asm=a)
    for i, t in enumerate((.35, -.35)):                             # its two bent ends
        d = V((math.cos(t + 2.4), math.sin(t + 2.4), 0))
        lib.cyl(f"fdr_clip5_{i}", c + d * .0113 + V((0, 0, .0016 - .0032 * i)), c + d * .0190 + V((0, 0, .0016 - .0032 * i)), .0007, seg=8, mat="steel_brushed", asm=a)
    print("[heating] drain hose %.0f mm" % (L * 1000))


def build():
    inlet_box()
    blower()
    ring10()
    strap()
    for sd, s in SIDES:
        box(sd, s)
        nozzle(sd, s)
    footwell()
    vent_duct()
    hoses()
    elbows()
    drain()
