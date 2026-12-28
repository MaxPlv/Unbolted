"""Porsche 911 SC (1983, USA): fuel tank 80 l with its fixings, sender, strainer and filler (catalogue 201-00/1-20).

The plan, the trough for the spare wheel with its dome, the filler and the hoses are read off photos 220-229 of BaT-162 [F +-10 mm], the bottom with the
drain off photo 249, the views from behind off the catalogue's figure [S]. The heights follow from what stands round the tank: opening and shelf of the
luggage compartment, folded spare wheel, flat carpet. So drawn it holds less than the published 80 l; the figure is printed at every build.
"""
import math

import numpy as np
from mathutils import Vector

from carkit import lib
from carkit.lib import Asm
from . import kit as T
from . import spec as C
from .engine_intake import lbox, worm
from .panel import Sheet, poly_sdf, resample, round_poly
from .wheels import SPARE, TILT

COAT = "tank_coat"
TH = .0012                                                          # sheet of the tank [E]
CC = np.array([-.2700, -.0100])                                     # middle of the star-shaped plan
Z_SEAM, Z_SIDE, Z_BOT, CROWN = .2797, .3400, .2220, .4680          # seam flange, widest line of the upper shell, bottom, highest line [F, S]
# plan (x, y, corner radius): outer edge of the seam flange, widest outline, bottom part = opening of the body less its gap [F]
SEAM = [(-.5480, -.1650, .050), (-.5480, .2000, .090), (-.4400, .3120, .120), (-.0600, .3180, .080), (-.0320, .2500, .050), (-.0320, -.2350, .060), (-.0750, -.3180, .110), (-.3000, -.3280, .420), (-.4350, -.2850, .200)]
WIDE = [(-.5300, -.1800, .050), (-.5300, .1950, .090), (-.4300, .3050, .120), (-.1200, .3180, .100), (-.0020, .3180, .080), (-.0020, -.3340, .080), (-.1800, -.3385, .800), (-.3050, -.3370, .450), (-.4250, -.2870, .220)]
OPENING = [(-.495, -.165), (-.455, -.226), (-.390, -.268), (-.082, -.220), (-.050, -.175), (-.050, .175), (-.082, .220), (-.390, .268), (-.455, .226), (-.495, .165)]
SENDER = (-.0680, -.1300, .4550)
NIPPLE = (-.0900, -.2550)
DRAIN = (-.2100, 0.0)
OUTLET = ((-.1050, .0120, .2400), (-.0600, .0120, .2120))           # supply stub, points rearwards to the pump
RETURN = ((-.1050, .1500, .2430), (-.0640, .1500, .2280))           # return union
O = Vector(SPARE)
AX = Vector((-math.sin(TILT), 0, math.cos(TILT)))
EX = Vector((math.cos(TILT), 0, math.sin(TILT)))
TRAY = (-.4120, .1495)                                              # middle of the tray 1A
_p, _q = np.array([-.4020, -.0400]), np.array([-.3600, .3300])      # line of its two ends
TRAY_CUT = _p, np.array([-(_q - _p)[1], (_q - _p)[0]]) / np.linalg.norm(_q - _p)
st = lambda u: np.clip(u, 0, 1) ** 2 * (3 - 2 * np.clip(u, 0, 1))   # noqa: E731


# ------------------------------------------------------------------------------------------------ helpers
def duct(name, P, ro, ri, asm, mat, seg=32, smooth=70, up=(0, 0, 1)):
    """Hollow pipe along the points; ro, ri - radii or one radius per point."""
    P = np.array(P, float)
    n = len(P)
    ro, ri = np.broadcast_to(np.asarray(ro, float), n), np.broadcast_to(np.asarray(ri, float), n)
    t = np.gradient(P, axis=0)
    t /= np.linalg.norm(t, axis=1)[:, None]
    u = np.cross(t[0], up)
    u = np.cross(t[0], (1, 0, 0)) if np.linalg.norm(u) < .1 else u
    U = []
    for k in range(n):
        u = u - t[k] * (u @ t[k])
        u = u / np.linalg.norm(u)
        U.append(u)
    U = np.array(U)
    W = np.cross(t, U)
    a = np.linspace(0, 2 * math.pi, seg, endpoint=False)
    R = lambda r: P[:, None] + r[:, None, None] * (U[:, None] * np.cos(a)[None, :, None] + W[:, None] * np.sin(a)[None, :, None])      # noqa: E731
    A, B = R(ro), R(ri)[::-1]
    G = np.concatenate([A, B])                                       # out along the outside, back along the bore, closed
    import bmesh
    bm = bmesh.new()
    V = [[bm.verts.new(p) for p in row] for row in G]
    m = len(V)
    for i in range(m):
        for j in range(seg):
            bm.faces.new((V[i][j], V[i][(j + 1) % seg], V[(i + 1) % m][(j + 1) % seg], V[(i + 1) % m][j]))
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    return lib.obj_from_bm(name, bm, mat=mat, asm=asm, smooth=smooth)


def outline(pts, r=0.0, inset=0.0):
    """Radius of a closed plan over the angle about CC."""
    Q = resample(np.array(round_poly(pts, r, 14), float), .004)
    if inset:
        t = np.roll(Q, -1, 0) - np.roll(Q, 1, 0)
        n = np.stack([t[:, 1], -t[:, 0]], 1) / np.linalg.norm(t, axis=1)[:, None]
        n *= np.sign(np.sum((Q - CC) * n, 1).mean())
        Q = Q - n * inset
    d = Q - CC
    a, r_ = np.arctan2(d[:, 1], d[:, 0]), np.hypot(d[:, 0], d[:, 1])
    i = np.argsort(a)
    a, r_ = a[i], r_[i]
    A, R = np.r_[a[-1] - 2 * math.pi, a, a[0] + 2 * math.pi], np.r_[r_[-1], r_, r_[0]]
    f = lambda th: np.interp((th + math.pi) % (2 * math.pi) - math.pi, A, R)                       # noqa: E731
    f.Q = Q
    return f


def rings(K):
    """Square grid of 2K+1: ring number and angle of every node."""
    i, j = np.meshgrid(np.arange(-K, K + 1), np.arange(-K, K + 1), indexing="ij")
    k = np.maximum(np.abs(i), np.abs(j))
    with np.errstate(divide="ignore", invalid="ignore"):
        a = np.where(np.abs(i) >= np.abs(j), math.pi / 4 * j / np.where(i == 0, 1, i) + np.where(i < 0, math.pi, 0), math.pi / 2 - math.pi / 4 * i / np.where(j == 0, 1, j) + np.where(j < 0, math.pi, 0))
    return k, np.where(k == 0, 0.0, a)


def wheel(x, y, z):
    """Distance from the axis of the spare wheel and height along it."""
    d = np.stack([np.asarray(x, float) - O.x, np.asarray(y, float) - O.y, np.asarray(z, float) - O.z], -1)
    h = d @ np.array(AX)
    return np.linalg.norm(d - h[..., None] * np.array(AX), axis=-1), h


def z_of(x, h):
    """Height of the plane h over the spare wheel's middle."""
    return O.z + (h + math.sin(TILT) * (np.asarray(x, float) - O.x)) / math.cos(TILT)


def top_field(x, y):
    """Upper side of the tank without the roll-off at its edge."""
    x, y = np.asarray(x, float), np.asarray(y, float)
    low = z_of(x, -.0850)                                           # trough, 7 mm under the tyre
    r, _ = wheel(x, y, low + .03)
    z = low + (CROWN - .0040 * st((-.36 - x) / .16) - low) * st((r - .2480) / .0560)       # bulge round the wheel
    fr = st(((np.stack([x, y], -1) - TRAY_CUT[0]) @ TRAY_CUT[1] - .0040) / .0350)                                   # in front the dome is narrower: there the tray 1A stands over it
    r0 = .1400 - .0300 * fr
    dome = -.0850 + .0760 * np.sqrt(np.clip(1 - (r / r0) ** 6, 0, 1))
    z = np.maximum(z, z_of(x, dome))
    # flat seat of the sender in a shallow round hollow
    d = np.hypot(x - SENDER[0], y - SENDER[1])
    z = z - .0085 * np.exp(-(np.maximum(d - .040, 0) / .030) ** 2) * st((x + .175) / .06)
    z = z + (SENDER[2] - z) * (1 - st((d - .0380) / .0170))
    # hump with the vent nipple
    d = np.hypot(x - NIPPLE[0], y - NIPPLE[1])
    return z + .0175 * (1 - st((d - .0090) / .0300))


LABEL = (-.0610, -.0020)                                    # middle of the yellow note on the spare tyre [F BaT-165 nos. 420, 421: 128 right of the sender, 7 behind it]


def upper_z(x, y):
    """The same with the edge rolled down to the widest outline."""
    Q = W_.Q
    P = np.stack([np.ravel(x), np.ravel(y)], 1).astype(float)
    d = np.maximum(-poly_sdf(P, Q), 0).reshape(np.shape(x))
    h = top_field(x, y)
    zs = side_z(h, x)
    R = .0360 + .0300 * st((-.0300 - np.asarray(x, float)) / .0500)                        # tight at the rear, where the tank stands close to the shelf [F 227]
    return zs + (h - zs) * np.sqrt(np.clip(1 - (1 - np.minimum(d / R, 1)) ** 2, 0, 1))


def side_z(h, x):
    a, b, k = Z_SIDE + .0450 * st((np.asarray(x, float) + .0700) / .0600), h - .0260, .012
    q = np.clip(.5 + .5 * (a - b) / k, 0, 1)
    return a * (1 - q) + b * q - k * q * (1 - q)


F_, W_, B_ = outline(SEAM), outline(WIDE), outline(OPENING, .035, .0095)
FOOT = outline(SEAM, 0, .0180)


def upper():
    n0, n1, n2, n3 = 84, 13, 6, 3
    K = n0 + n1 + n2 + n3
    k, a = rings(K)
    e = np.stack([np.cos(a), np.sin(a)], -1)
    t = np.clip(k / n0, 0, 1)
    s = np.where(t < .70, t / .70 * .82, .82 + .18 * np.sin(np.clip((t - .70) / .30, 0, 1) * math.pi / 2))
    G = np.zeros((*k.shape, 3))
    G[..., :2] = CC + e * (W_(a) * s)[..., None]
    G[..., 2] = upper_z(G[..., 0], G[..., 1])
    rim = CC + e * W_(a)[..., None]
    zr = side_z(top_field(rim[..., 0], rim[..., 1]), rim[..., 0])
    rf, z0 = .0050, Z_SEAM + TH
    w = np.clip((k - n0) / n1, 0, 1)
    m = k > n0
    foot = FOOT(a)
    r1 = W_(a) + (foot - W_(a)) * w ** 1.15
    q = np.clip((k - n0 - n1) / n2, 0, 1) * math.pi / 2
    r2 = np.where(k > n0 + n1, foot + rf * (1 - np.cos(q)), r1)
    z2 = np.where(k > n0 + n1, z0 + rf * (1 - np.sin(q)), zr + (z0 + rf - zr) * w)
    f = np.clip((k - n0 - n1 - n2) / n3, 0, 1)
    r2 = np.where(f > 0, r2 + (F_(a) - r2) * f, r2)
    G[m, :2] = (CC + e * r2[..., None])[m]
    G[m, 2] = z2[m]
    return Sheet.patch(G, np.broadcast_to(np.array([0, 0, 1.0]), G.shape))


def bottom_z(x, y, d):
    """Underside: rounded edge, three shallow pressings lengthwise and the bar ahead of the drain [F 249]."""
    R = .0420
    z = Z_BOT + R * (1 - np.sqrt(np.clip(1 - (1 - np.minimum(d / R, 1)) ** 2, 0, 1)))
    ln = st((d - .012) / .02) * st((-.2450 - x) / .02)
    for y0, w in ((-.169, .024), (0, .058), (.169, .024)):
        z = z + .0028 * st((w - np.abs(y - y0)) / .005 + .5) * ln
    bar = np.maximum(np.abs(x - DRAIN[0] + .0600) - .0040, np.abs(y - DRAIN[1]) - .0220)
    return z - .0040 * st((.0030 - bar) / .0060) - .0030 * (1 - st((np.hypot(x - DRAIN[0], y - DRAIN[1]) - .0360) / .0120))


def lower():
    n0, n1, n2, n3 = 74, 5, 7, 12
    K = n0 + n1 + n2 + n3
    k, a = rings(K)
    e = np.stack([np.cos(a), np.sin(a)], -1)
    t = np.clip(k / n0, 0, 1)
    s = np.where(t < .70, t / .70 * .83, .83 + .17 * np.sin(np.clip((t - .70) / .30, 0, 1) * math.pi / 2))
    G = np.zeros((*k.shape, 3))
    G[..., :2] = CC + e * (B_(a) * s)[..., None]
    P = G[..., :2].reshape(-1, 2)
    d = np.maximum(-poly_sdf(P, B_.Q), 0).reshape(k.shape)
    G[..., 2] = bottom_z(G[..., 0], G[..., 1], d)
    rf, z0, zr = .0090, Z_SEAM - TH, Z_BOT + .0420
    b = B_(a)
    q = np.clip((k - n0 - n1) / n2, 0, 1) * math.pi / 2
    f = np.clip((k - n0 - n1 - n2) / n3, 0, 1)
    r = b + rf * (1 - np.cos(q))
    r = np.where(f > 0, r + (F_(a) - r) * f, r)
    z = np.where(k > n0 + n1, z0 - rf * (1 - np.sin(q)), zr + (z0 - rf - zr) * np.clip((k - n0) / n1, 0, 1))
    m = k > n0
    G[m, :2] = (CC + e * r[..., None])[m]
    G[m, 2] = z[m]
    return Sheet.patch(G, np.broadcast_to(np.array([0, 0, -1.0]), G.shape))


def circle(x, y, r, lo, hi):
    return lambda P: np.where((P[:, 2] > lo) & (P[:, 2] < hi), np.hypot(P[:, 0] - x, P[:, 1] - y), 1.0) - r


# ------------------------------------------------------------------------------------------------ 1 tank
def tank():
    a = Asm("fuel_tank", "Fuel tank", "ancillaries", info={"Capacity": "80 litres", "Material": "steel, stone-guard coating"}, out=(-.25, 0, 1))
    up, lo = upper(), lower()
    A = lambda S: sum(float(np.dot(S.V[f[0]], np.cross(S.V[f[i]], S.V[f[i + 1]]))) for f in S.F for i in (1, 2)) / 6             # noqa: E731
    print(f"[tank] volume to the outside of the sheet {1000 * (A(up) + A(lo)):.1f} l, highest point {up.V[:, 2].max():.4f}")
    c = O + AX * -.0090
    up = up.without(circle(*SENDER[:2], .0225, .40, .60)).without(circle(c.x, c.y, .0080, .38, .60))
    up.solid("tank_upper", COAT, a, thick=TH, flange=TH)
    lo.without(circle(*DRAIN, .0245, 0, .25)).solid("tank_lower", COAT, a, thick=TH, flange=TH)
    # nut plate of the spare wheel's screw, bare zinc [F 223]
    T.pl("tank_nut_plate", lib.rect2d(-.0100, .0100, -.0110, .0110, .002), c + AX * .0001, EX, (0, 1, 0), 0, .0040, holes=[(0, 0, .0041)], n=AX, mat="zinc", asm=a, bevel=.0004)
    # filler pipe welded on at the left, coated like the tank
    L = line_part(-1, .0130)
    duct("tank_filler_pipe", L, .0250, .0235, a, COAT, seg=44)
    # vent nipple on its hump, points to the rear left [F 226]
    p = Vector((*NIPPLE, float(upper_z(np.array([NIPPLE[0]]), np.array([NIPPLE[1]]))[0]) - .0040))
    d = VENT_D
    lib.lathe("tank_vent_nipple", [(.0030, 0), (.0045, 0), (.0045, .0220), (.0050, .0232), (.0050, .0250), (.0043, .0285), (.0030, .0285)], origin=p, axis=d, seg=28, closed=True, mat=COAT, asm=a)
    # boss of the strainer, stubs at the rear
    x, y = DRAIN
    lib.lathe("tank_drain_boss", [(.0238, .0110), (.0238, 0), (.0310, 0), (.0325, .0015), (.0350, .0085), (.0390, .0110)], origin=(x, y, .2120), axis=(0, 0, 1), seg=56, closed=True, mat=COAT, asm=a)
    q0, q1 = (Vector(v) for v in OUTLET)
    duct("tank_outlet", T.smooth_path([q0, q0.lerp(q1, .45) + Vector((0, 0, -.004)), q1 - Vector((.012, 0, 0)), q1, q1 + Vector((.0240, 0, 0))], 6), .0062, .0046, a, COAT, seg=24)
    q0, q1 = (Vector(v) for v in RETURN)
    lib.lathe("tank_return_union", [(.0035, 0), (.0068, 0), (.0068, .0445), (.0050, .0465), (.0035, .0465)], origin=q0, axis=q1 - q0, seg=28, closed=True, mat=COAT, asm=a)
    from . import stickers
    stickers.tank_label(a, upper_z)
    # 5 sealing strap between flange and body
    Q = np.array(F_.Q)
    t = np.roll(Q, -1, 0) - np.roll(Q, 1, 0)
    n = np.stack([t[:, 1], -t[:, 0]], 1) / np.linalg.norm(t, axis=1)[:, None]
    n *= np.sign(np.sum((Q - CC) * n, 1).mean())
    prof = [(-.0145, 0), (-.0025, 0), (-.0018, .0030), (-.0025, .0058), (-.0145, .0058), (-.0152, .0030)]
    b = Asm("tank_strap", "Tank sealing strap", "ancillaries", parent=a, info={"Material": "foam rubber"}, out=(0, 0, -1))
    sec = [[(q[0] + m[0] * u, q[1] + m[1] * u, .2726 + h) for u, h in prof] for q, m in zip(Q, n)]
    lib.loft("tank_strap_body", sec + sec[:1], cap=False, mat="foam", asm=b)
    # 2, 3, 4 brackets: the front one is on photo 223, the places of the other two are an estimate [E]
    k = Asm("tank_clamps", "Tank clamps", "ancillaries", parent=a, info={"Quantity": "3", "Screw": "M 8"}, out=(0, 0, 1))
    for i, (px, py) in enumerate(((-.5480, .0165), (-.2500, None), (-.2500, None))):
        s = (0, 1, -1)[i]
        if s:
            j = np.argmin(np.abs(Q[:, 0] - px) + (Q[:, 1] * s < 0) * 9)
            py = float(Q[j, 1])
        o, ex, ey = Vector((px, py, .2809)), (Vector((0, 1, 0)) if not s else Vector((1, 0, 0))), (Vector((-1, 0, 0)) if not s else Vector((0, s, 0)))
        w = [(-.0260, -.0110), (.0260, -.0110), (.0260, .0075), (.0150, .0125), (-.0150, .0125), (-.0260, .0075)]
        T.pl(f"tank_clamp{i}", w, o, ex, ey, .0001, .0023, holes=[(0, .0045, .0045)], n=(0, 0, 1), mat="zinc", asm=k, r=.003)
        T.pl(f"tank_clamp_lip{i}", [(-.0150, -.0083), (.0150, -.0083), (.0150, .0012), (-.0150, .0012)], o + ey * .0104, ex, (0, 0, 1), 0, .0021, n=ey, mat="zinc", asm=k)
        q = o + ey * .0045 + Vector((0, 0, .0023))
        lib.ring(f"tank_clamp_washer{i}", q, q + Vector((0, 0, .0016)), .0080, .0042, seg=28, mat="zinc", asm=k)
        T.allen(f"tank_clamp_screw{i}", q + Vector((0, 0, .0016)), (0, 0, 1), .0065, k, mat="zinc_yellow", h=.0080, L=.0200)
    return a


# ------------------------------------------------------------------------------------------------ 1A tray, 7 pad
def tray(a):
    """Black stepped cover in the front half of the trough [F 223, S]; without a line of its own in the catalogue."""
    b = Asm("tank_tray", "Spare wheel tray", "ancillaries", parent=a, info={"Material": "black plastic"}, out=(-.3, 0, 1))
    R = np.concatenate([np.linspace(.020, .118, 34), np.linspace(.120, .1300, 9), np.linspace(.1320, .1450, 6), np.linspace(.1465, .1530, 7), np.linspace(.155, .1680, 6), [.1690, .1694]])
    A = np.radians(np.linspace(55, 305, 240))                      # over the front
    r, t = np.meshgrid(R, A, indexing="ij")
    x, y = TRAY[0] + r * np.cos(t), TRAY[1] + r * np.sin(t)
    h = np.interp(r, [0, .1215, .1250, .1285, .1320, .1455, .1480, .1510, .1540, .1675, .1690, .1694], [-.0052, -.0052, -.0085, -.0420, -.0465, -.0480, -.0520, -.0760, -.0812, -.0815, -.0830, -.0860])
    fld = poly_sdf(np.stack([x.ravel(), y.ravel()], 1), np.array(round_poly([(TRAY[0] - .020, TRAY[1] + .170), (TRAY[0] - .036, TRAY[1] + .103), (TRAY[0] - .074, TRAY[1] + .048), (TRAY[0] - .170, TRAY[1] + .026), (TRAY[0] - .17, TRAY[1] + .170)], .020, 8))).reshape(x.shape)
    h = h - .0060 * st((.0020 - fld) / .0050) * st((.1240 - r) / .003)
    G = np.stack([x, y, z_of(x, h)], -1)
    sh = Sheet.patch(G, np.broadcast_to(np.array([0, 0, 1.0]), G.shape))
    sh = sh.without(lambda P: np.hypot(P[:, 0] + .3350, P[:, 1] - .1465) - .1080)                                          # rounded cut-out over the dome
    sh = sh.cut(lambda P: -((P[:, :2] - TRAY_CUT[0]) @ TRAY_CUT[1]))
    sh.solid("tank_tray_body", "plastic_black", b, thick=.0020, flange=.0020)
    # 7 foam pad under the rim
    r0, f = .1740, math.radians(-17)
    c = O + EX * r0 * math.cos(f) + Vector((0, r0 * math.sin(f), 0)) + AX * -.0849
    u = (EX * math.cos(f) + Vector((0, math.sin(f), 0))).normalized()
    v = AX.cross(u)
    p = Asm("tank_pad", "Spare wheel pad", "ancillaries", parent=a, info={"Size": "70 x 70 x 5 mm"}, out=(0, 0, 1))
    lbox("tank_pad_body", c, u, v, (-.0300, .0330), (-.0350, .0350), (0, .0050), mat="foam", asm=p, bevel=.0008)


# ------------------------------------------------------------------------------------------------ 6 sender
def sender(a):
    b = Asm("fuel_sender", "Fuel level sender", "ancillaries", parent=a, info={"Flange": "70 mm", "Nuts": "5 x M 5"}, out=(0, 0, 1))
    x, y, z = SENDER
    z += .0002
    lib.ring("sender_seal", (x, y, z), (x, y, z + .0020), .0345, .0205, seg=56, mat="rubber", asm=b)                        # 6A
    zf = z + .0020
    lib.lathe("sender_flange", [(0, 0), (.0350, 0), (.0350, .0022), (.0345, .0027), (0, .0027)], origin=(x, y, zf), axis=(0, 0, 1), seg=64, mat="zinc", asm=b)
    lib.lathe("sender_tube", [(0, -.1600), (.0165, -.1600), (.0190, -.1580), (.0190, 0), (0, 0)], origin=(x, y, zf), axis=(0, 0, 1), seg=40, mat="alu", asm=b)
    a0 = math.radians(20)
    for k in range(5):
        t = a0 + 2 * math.pi * k / 5
        p = Vector((x + .0275 * math.cos(t), y + .0275 * math.sin(t), zf + .0027))
        lib.ring(f"sender_spring{k}", p, p + Vector((0, 0, .0013)), .0046, .0026, seg=20, mat="zinc", asm=b)                # 6B
        T.nut(f"sender_nut{k}", p + Vector((0, 0, .0013)), (0, 0, 1), .0080, b, mat="zinc_yellow", h=.0042, bore=.0025, stud=.0035)    # 6C
        lib.cyl(f"sender_stud{k}", p - Vector((0, 0, .0150)), p + Vector((0, 0, .0015)), .0024, seg=16, mat="zinc", asm=b)
    # terminal block and the folded cover 6D, held by two of the nuts
    f = a0 + 2 * math.pi * .5 / 5
    u, v = Vector((math.cos(f), math.sin(f), 0)), Vector((-math.sin(f), math.cos(f), 0))
    o = Vector((x, y, zf + .0027)) - u * .0020
    lbox("sender_block", o, u, v, (-.0110, .0120), (-.0110, .0110), (0, .0120), mat="plastic_black", asm=b, bevel=.0010)
    c = Asm("sender_cover", "Sender cover", "ancillaries", parent=b, info={"Finish": "yellow zinc"}, out=(0, 0, 1))
    prof = [(-.0165, .0150), (.0165, .0150), (.0175, .0140), (.0175, .0012), (.0186, 0), (.0290, 0), (.0290, .0010), (.0192, .0010), (.0186, .0018), (.0186, .0146), (.0170, .0162), (-.0170, .0162), (-.0186, .0146), (-.0186, .0100), (-.0175, .0100), (-.0175, .0140)]
    T.pl("sender_cover_body", prof, o, u, (0, 0, 1), -.0130, .0130, n=u.cross(Vector((0, 0, 1))), mat="zinc_yellow", asm=c, bevel=.0003)


# ------------------------------------------------------------------------------------------------ 19 strainer
def strainer(a):
    b = Asm("fuel_strainer", "Tank strainer", "ancillaries", parent=a, info={"Length": "86 mm"}, out=(0, 0, -1))
    x, y = DRAIN
    ax = (0, 0, 1)
    lib.ring("strainer_seal", (x, y, .2103), (x, y, .2119), .0290, .0225, seg=48, mat="rubber", asm=b)                      # 20
    m = lib.lathe("strainer_plug", [(0, 0), (.0250, 0), (.0275, .0014), (.0280, .0040), (.0280, .0078), (.0224, .0078), (.0224, .0300), (0, .0300)], origin=(x, y, .2024), axis=ax, seg=64, mat="steel_dark", asm=b)
    T.safe_cut(m, [lib.cyl("cut_hex", (x, y, .1990), (x, y, .2160), .0245 / math.sqrt(3), seg=6)])
    T.thread("strainer_thread", (x, y, .2110), (x, y, .2320), .0232, b, mat="steel_dark", seg=48)
    lib.lathe("strainer_gauze", [(0, 0), (.0175, 0), (.0175, .0480), (.0165, .0500), (0, .0500)], origin=(x, y, .2324), axis=ax, seg=40, mat="gauze", asm=b)
    for k in range(4):                                              # cage round the gauze [S]
        t = math.pi / 4 + k * math.pi / 2
        lib.box(f"strainer_rib{k}", .0172, .0190, -.0030, .0030, 0, .0500, mat="plastic_black", asm=b).data.transform(__import__("mathutils").Matrix.Translation((x, y, .2324)) @ __import__("mathutils").Matrix.Rotation(t, 4, "Z"))
    for z in (.2324, .2552, .2794):
        lib.ring(f"strainer_hoop{z:.3f}", (x, y, z), (x, y, z + .0036), .0194, .0168, seg=40, mat="plastic_black", asm=b)


# ------------------------------------------------------------------------------------------------ 8-18 filler
CAP, CAP_AX = Vector((.3250, -.6800, .8000)), Vector((0, -.25, 1)).normalized()             # middle of the well's opening, axis square to the fender
FILL = [(-.1900, -.2720, .4050), (-.1800, -.2850, .4200), (-.1650, -.3000, .4500), (-.1250, -.3450, .4780), (-.0700, -.3800, .4900), (0, -.3890, .4975), (.0200, -.3900, .4990), (.0750, -.3900, .5030), (.1500, -.3920, .5080), (.2200, -.3920, .5280),
        (.2580, -.4020, .5660), (.2840, -.4360, .6180), (.3020, -.5000, .6600), (.3170, -.5950, .7000), (.3230, -.6640, .7400), (.3250, -.6775, .7900), tuple(CAP + CAP_AX * .0060)]
VENT_D = Vector((.45, -.50, .74)).normalized()


def filler_line():
    L = np.array(resample(np.array(T.smooth_path(FILL, 12)), .0040, False))
    for _ in range(60):                                             # an even bend, like a drawn pipe
        L[1:-1] = (L[:-2] + L[2:] + 2 * L[1:-1]) / 4
    return L


OVERFLOW = [(.3868, -.6740, .7300), (.3910, -.6680, .7080), (.3940, -.6560, .6840), (.3968, -.6370, .6640), (.3995, -.6170, .6440), (.4022, -.6010, .6220), (.4042, -.5970, .5940), (.4077, -.5950, .5360), (.4100, -.5925, .4760), (.4100, -.5925, .3300),
            (.4110, -.5920, .2700), (.4125, -.5905, .1950)]


def fine(P, step=.0050, rounds=8):
    """Even, smoothed points along a hose; the ends stay."""
    L = np.array(resample(np.array(T.smooth_path([tuple(p) for p in P], 12)), step, False))
    for _ in range(rounds):
        L[1:-1] = (L[:-2] + L[2:] + 2 * L[1:-1]) / 4
    return L


def neck_vent():
    """Foot and direction of the vent nipple on the filler neck, above the wall of the luggage compartment [S 201-15, place E]."""
    L = filler_line()
    i = int(np.argmin(np.abs(L[:, 1] + .6140)))
    t, d = Vector(L[i + 1] - L[i - 1]).normalized(), Vector((0, .64, .77))
    return Vector(L[i]), ((d - t * d.dot(t)).normalized() + Vector((0, .5, 0))).normalized()          # leans to the wall


def line_part(x0, x1):
    """Piece of the filler's middle line between two sections x."""
    L = filler_line()
    i1 = int(np.argmax(L[:, 0] > x1)) if x1 < .30 else len(L)
    i0 = int(np.argmax(L[:, 0] > x0))
    return L[i0:i1]


def filler(a):
    b = Asm("filler_hose", "Filler hose", "ancillaries", parent=a, info={"Size": "50 x 56 x 90 mm"}, out=(0, -.3, 1))
    L = line_part(-.0290, .0610)
    duct("filler_hose_body", L, .0282, .0252, b, "rubber", seg=44)
    for k, i in enumerate((3, len(L) - 4)):                         # 9
        worm(f"filler_clamp{k}", L[i], L[i + 1] - L[i - 1], .0283, b, to=(0, .75, .66))
    n = Asm("filler_neck", "Fuel filler neck", "ancillaries", info={"Outer diameter": "50 mm"}, out=(0, -.6, .8))
    L = line_part(.0180, 9)
    r = np.full(len(L), .0250)
    r[-3:] = (.0252, .0262, .0265)
    duct("filler_neck_pipe", L, r, r - .0015, n, "black_paint", seg=44)
    p, d = neck_vent()                                              # nipple of the vent hose 201-15/9
    lib.lathe("filler_neck_vent", [(.0058, .0220), (.0070, .0220), (.0070, .0370), (.0074, .0382), (.0074, .0398), (.0066, .0420), (.0058, .0420)], origin=p, axis=d, seg=32, closed=True, mat="black_paint", asm=n)
    # 14 grommet in the wall of the luggage compartment
    i = int(np.argmin(np.abs(L[:, 1] - C.FILLER_HOLE[1])))
    d = Vector(L[i + 1] - L[i - 1]).normalized()
    lib.lathe("filler_grommet", [(.0251, -.0110), (.0300, -.0110), (.0385, -.0040), (.0385, -.0012), (.0322, -.0010), (.0322, .0016), (.0385, .0018), (.0370, .0050), (.0300, .0100), (.0251, .0100)], origin=C.FILLER_HOLE, axis=C.FILLER_HOLE_N, seg=48, closed=True, mat="rubber", asm=n)
    c, ax = CAP, CAP_AX
    # 15 bellows from the well's floor down to the neck, 16 circlip
    D = L[::-1]
    s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(D, axis=0), axis=1))]
    at = lambda q: np.stack([np.interp(q, s, D[:, k]) for k in range(3)], -1)                    # noqa: E731
    e = Asm("filler_bellows", "Filler sleeve", "ancillaries", parent=n, info={"Material": "rubber"}, out=(0, -.3, -.3))
    prof = [(.0118, .0375), (.0135, .0390), (.0155, .0390), (.0163, .0352), (.0182, .0352), (.0190, .0420), (.0230, .0430)]
    q = .0230
    for k in range(4):
        prof += [(q + .0035, .0430 - .0012 * k), (q + .0070, .0375 - .0012 * k), (q + .0095, .0375 - .0012 * k), (q + .0125, .0430 - .0014 * k)]
        q += .0130
    prof += [(q + .0060, .0385), (q + .0220, .0310), (q + .0280, .0288), (q + .0290, .0300), (q + .0330, .0300), (q + .0340, .0280), (q + .0420, .0278)]
    S_, R_ = np.array(prof).T
    ss = np.unique(np.r_[S_, np.arange(S_[0], S_[-1], .0016)])
    rr = np.interp(ss, S_, R_)
    duct("filler_bellows_body", at(ss), rr, np.maximum(rr - .0022, .0254), e, "rubber", seg=48)
    lib.lathe("filler_circlip", [(.0372 + .0010 * math.cos(t), .0010 * math.sin(t)) for t in np.linspace(0, 2 * math.pi, 9)[:-1]], origin=c - ax * .0094, axis=ax, seg=48, closed=True, mat="zinc", asm=e)
    # 11 protective flap over the well's floor with its folded tongue, 12 gasket, 13 cap
    f = Asm("filler_flap", "Filler protective flap", "ancillaries", parent=n, info={"Material": "rubber sheet"}, out=(0, 0, 1))
    ey = Vector((0, 1, .25)).normalized()
    P = [(-.0500, -.0290, .010), (.0560, -.0290, .012), (.0560, .0310, .012), (-.0385, .0310, .010), (-.0385, -.0080, .003), (-.0500, -.0150, .003)]      # beside the washer filler
    o = c - ax * .0070
    T.pl("filler_flap_sheet", [tuple(v) for v in round_poly(P, .012, 6)], o, (1, 0, 0), ey, 0, .0016, holes=[lib.circle2d(0, 0, .0268, 40)], n=ax, mat="rubber", asm=f, bevel=.0003)
    out = [(-.0286, 0), (-.0330, .0004), (-.0368, .0024), (-.0388, .0056), (-.0398, .0100), (-.0404, .0170)]          # tongue: a folded edge that runs out at one end [S]
    T_ = []
    for x, k in ((-.0440, .30), (-.0400, .62), (-.0300, .88), (-.0120, 1), (.0440, 1), (.0485, .94)):
        q = np.array([(e, h * (k if i > 1 else 1)) for i, (e, h) in enumerate(out)])
        g_ = np.gradient(q, axis=0)
        m = q + np.stack([g_[:, 1], -g_[:, 0]], 1) / np.linalg.norm(g_, axis=1)[:, None] * -.0016
        T_.append([tuple(o + Vector((x, 0, 0)) + ey * float(e) + ax * float(h)) for e, h in [*q, *m[::-1]]])
    lib.loft("filler_flap_tongue", T_, mat="rubber", asm=f, smooth=40)
    # 17 overflow socket in the floor of the well, a spool with a waist, 18 its hose down behind the wheel housing [S, route E]
    v = Asm("filler_overflow", "Overflow hose", "ancillaries", parent=n, info={"Size": "12 x 18.5 mm"}, out=(0, -.4, -.4))
    p = c + Vector((C.WELL_DRAIN, 0, 0)) - ax * .0111
    lib.lathe("filler_overflow_socket", [(.0045, .0030), (.0088, .0030), (.0095, .0022), (.0095, .0010), (.0066, .0006), (.0066, -.0006), (.0095, -.0014), (.0095, -.0120), (.0088, -.0130), (.0060, -.0134), (.0060, -.0290), (.0052, -.0310), (.0045, -.0310)], origin=p, axis=ax, seg=36, closed=True, mat="rubber", asm=v)
    q = p - ax * .0136
    duct("filler_overflow_hose", fine([q, q - ax * .0140, *OVERFLOW]), .00925, .0060, v, "rubber", seg=24)
    g = Asm("fuel_cap", "Fuel filler cap", "ancillaries", parent=n, info={"Diameter": "60 mm"}, out=(0, 0, 1))
    lib.ring("filler_gasket", c + ax * .0064, c + ax * .0090, .0285, .0215, seg=48, mat="rubber", asm=g)
    lib.lathe("fuel_cap_body", [(0, .0090), (.0288, .0090), (.0288, -.0030), (.0305, -.0030), (.0310, 0), (.0310, .0130), (.0300, .0160), (.0270, .0172), (0, .0172)], origin=c, axis=ax, seg=72, mat="plastic_black", asm=g)
    for k in range(24):                                             # grip ribs on the skirt
        t = 2 * math.pi * k / 24
        d = Vector((1, 0, 0)) * math.cos(t) + ey * math.sin(t)
        lib.cyl(f"fuel_cap_rib{k}", c + d * .0306 - ax * .0020, c + d * .0306 + ax * .0125, .0013, seg=10, mat="plastic_black", asm=g)
    lbox("fuel_cap_grip", c + ax * .0170, (1, 0, 0), ey, (-.0250, .0250), (-.0055, .0055), (0, .0120), n=ax, mat="plastic_black", asm=g, bevel=.0025)
    return n


def build():
    a = tank()
    tray(a)
    sender(a)
    strainer(a)
    filler(a)
    return a
