"""Porsche 911 SC (1983, USA): windscreen wipers, catalogue 904-00/1..14.

Outside [F BaT-165 nos. 43, 68]: both arms lie towards the driver's side, black; the head with its hinge, the tapering spring cover 146 mm long, the flat rod that rises to
the bridge of the blade, a rubber cap round each shaft. Under the cowl by the picture of 904-00: channel 454 mm long with both bearings, levers, coupling rod, motor on a
plate that hangs from the channel. By the axes of the picture the motor's can lies along the channel, 9 degrees off, and points to the car's right; its gear stands
near the left shaft. It hangs behind the fresh-air box, close to the bulkhead: the black dome in the cut-out of the board behind the luggage compartment belongs to
the blower [F BaT-162 nos. 230-232]. The place to a centimetre is an estimate [E].
"""
import math
import numpy as np
from mathutils import Vector
from carkit import lib
from carkit.lib import Asm
from . import kit as T
from . import skins as K
from . import spec as C
from .elec_kit import F, block, rings, spade, tray
from .trim import _pt

V = Vector
B = K.skin("B")
_q = [_pt(B, x, y, "XY") for x, y in C.P_WIPER]
N = V((_q[0][1][0] + _q[1][1][0], 0, _q[0][1][2] + _q[1][1][2])).normalized()                          # both shafts stand parallel
SHAFT = [V(q[0]) for q in _q]
W = F((SHAFT[0] + SHAFT[1]) / 2, (0, 1, 0), N.cross(V((0, 1, 0))) * -1, N)                               # u to the right side, v to the rear, w out of the cowl
TRIM = ([0, .1, .2, .3, .35, .4, .45, .5, .55, .6], [.5197, .522, .5313, .5528, .567, .5877, .6083, .6366, .6762, .7197])          # upper edge of the glass moulding
LEVER = V((-.0160, .0420))
W_ROD = -.0610


def drive():
    a = Asm("wiper_drive", "Wiper linkage", "body", info={"Distance between the shafts": "376 mm"}, out=(-.6, 0, -.3))
    # channel with both bearings
    end = lambda s: [(s * (.2060 + .0210 * math.cos(t)), s * .0175 * math.sin(t)) for t in np.linspace(-math.pi / 2, math.pi / 2, 14)]                                       # noqa: E731
    W.pl("wdrv_channel", end(1) + end(-1), -.0420, -.0402, holes=[(.1880, 0, .0106), (-.1880, 0, .0106), (-.0350, 0, .0050), (-.1560, 0, .0050)], mat="black_paint", asm=a, bevel=0)
    for k, v in enumerate((-.0175, .0157)):
        T.pl(f"wdrv_flange{k}", lib.rect2d(-.2040, .2040, -.0510, -.0421, .0030, 3), W(0, v), W.x, W.n, 0, .0018, n=W.y, mat="black_paint", asm=a, bevel=0)
    pins = []
    for k, s in enumerate((1, -1)):
        f = W.move(.1880 * s)
        L = lambda nm, pr, mat, **kw: lib.lathe(f"wiper_{nm}{k}", pr, origin=f(0, 0), axis=f.n, seg=40, mat=mat, asm=a, **kw)                          # noqa: E731, B023
        L("bearing", [(.0052, -.0470), (.0105, -.0470), (.0105, -.0150), (.0126, -.0140), (.0126, -.0100), (.0078, -.0096), (.0078, .0125), (.0052, .0130)], "zinc", closed=True)
        L("washer_low", [(.0080, -.0098), (.0135, -.0098), (.0135, -.0083), (.0080, -.0083)], "zinc", closed=True)                                         # 6
        L("bush_low", [(.0079, -.0081), (.0115, -.0081), (.0115, -.0014), (.0079, -.0014)], "rubber", closed=True)                                          # 7
        L("bush_top", [(.0079, -.0012), (.0114, -.0012), (.0114, .0004), (.0122, .0005), (.0122, .0034), (.0112, .0040), (.0079, .0040)], "rubber", closed=True)     # 8
        L("washer_top", [(.0080, .0042), (.0118, .0042), (.0118, .0056), (.0080, .0056)], "zinc", closed=True)                                              # 6
        T.nut(f"wiper_ring{k}", f(0, 0, .0057), f.n, .0205, a, h=.0052, bore=.0079, mat="zinc")                                                          # 10
        L("cap", [(.0053, .0232), (.0092, .0232), (.0121, .0205), (.0122, .0006), (.0135, .0004), (.0135, .0205), (.0128, .0232), (.0100, .0250), (.0053, .0250)], "rubber", closed=True)    # 11
        L("shaft", [(0, -.0560), (.0044, -.0560), (.0050, -.0552), (.0050, .0256), (.0056, .0258), (.0049, .0318), (.0040, .0320), (.0040, .0440), (.0034, .0447), (0, .0447)], "steel")
        L("circlip", [(.0051, .0133), (.0072, .0133), (.0072, .0142), (.0051, .0142)], "steel_dark", closed=True)
        # lever on the shaft, its pin to the coupling rod
        P = V((LEVER.x, LEVER.y))
        d = P.normalized()
        e = V((-d.y, d.x))
        Q = [d * (.0110 * math.sin(t)) * -1 + e * (.0110 * math.cos(t)) for t in np.linspace(0, math.pi, 12)] + [P + d * (.0080 * math.sin(t)) - e * (.0080 * math.cos(t)) for t in np.linspace(0, math.pi, 12)]
        f.pl(f"wdrv_lever{k}", [tuple(q) for q in Q][::-1], -.0520, -.0490, holes=[(0, 0, .0051), (P.x, P.y, .0041)], mat="zinc_yellow", asm=a, bevel=.0003)
        T.nut(f"wdrv_nut{k}", f(0, 0, -.0522), -f.n, .0130, a, h=.0036, bore=.0051, mat="zinc")
        lib.lathe(f"wdrv_joint{k}", [(0, -.0470), (.0040, -.0470), (.0040, -.0525), (.0062, -.0528), (.0062, -.0560), (.0038, -.0562), (.0038, -.0596), (.0060, -.0598), (.0052, -.0618), (0, -.0622)],
                  origin=f(P.x, P.y), axis=f.n, seg=24, mat="steel", asm=a)
        pins.append((.1880 * s + P.x, P.y))
    # coupling rod: knee plates at the ends round the bearings, the long bar behind them
    y1 = pins[0][1] + .0240
    for k, (u, v) in enumerate(pins):
        c = u - .0300 if k == 0 else u + .0300
        P = lib.fillet2d([(u + .0085, v - .0085), (u + .0085, y1 + .0075), (min(c, u) - .0085, y1 + .0075), (min(c, u) - .0085, y1 - .0075), (u - .0085, y1 - .0110), (u - .0085, v - .0085)] if k == 0 else
                         [(u + .0085, v - .0085), (u + .0085, y1 - .0110), (c + .0085, y1 - .0075), (c + .0085, y1 + .0075), (u - .0085, y1 + .0075), (u - .0085, v - .0085)], .0050, 5)
        W.pl(f"wdrv_knee{k}", P, -.0594, -.0564, holes=[(u, v, .0040)], mat="zinc_yellow", asm=a, bevel=.0003)
        for j, x in enumerate((c, (c + u) / 2)):
            lib.lathe(f"wdrv_rivet{k}{j}", [(0, -.0542), (.0020, -.0545), (.0036, -.0562), (.0024, -.0564), (.0024, -.0620), (.0036, -.0622), (.0020, -.0640), (0, -.0642)], origin=W(x, y1), axis=W.n, seg=16, mat="steel", asm=a)
    u0, u1 = pins[1][0] + .0120, pins[0][0] - .0120
    W.pl("wdrv_bar", lib.rect2d(u0, u1, y1 - .0070, y1 + .0070, .0040, 4), -.0620, -.0595, holes=[(c, y1, .0025) for c in (pins[0][0] - .0300, pins[0][0] - .0150, pins[1][0] + .0300, pins[1][0] + .0150)] + [(STUD, y1, .0041)],
         mat="zinc_yellow", asm=a, bevel=.0003)
    # ball stud on the bar and the motor's rod
    b = W(STUD, y1, -.0730)
    lib.lathe("wdrv_stud", [(0, .0160), (.0050, .0158), (.0062, .0138), (.0040, .0136), (.0040, .0108), (.0068, .0106), (.0068, .0084), (.0036, .0080), (.0034, .0060), (.0058, .0040), (.0068, 0), (.0050, -.0046), (0, -.0068)],
              origin=b, axis=W.n, seg=28, mat="steel", asm=a)
    p = crank_pin()
    d = (p - b).normalized()
    up = (W.n - d * W.n.dot(d)).normalized()
    g = F(b, d, up.cross(d), up)
    lib.lathe("wdrv_socket", [(.0072, .0046), (.0142, .0046), (.0142, -.0060), (.0125, -.0078), (0, -.0078), (0, -.0072), (.0070, -.0046), (.0072, 0)], origin=b, axis=up, seg=36, mat="plastic_black", asm=a, closed=True)
    D = (p - b).length
    prof = [(.0136, .0100, .0060), (.0260, .0080, .0062), (.0420, .0072, .0066), (D - .0400, .0066, .0066), (D - .0240, .0072, .0050), (D - .0140, .0090, .0030), (D - .0062, .0095, .0024)]
    lib.loft("wdrv_rod", [[g(u, w * math.cos(t), h * math.sin(t) * .8) for t in np.linspace(0, 2 * math.pi, 18, endpoint=False)] for u, w, h in prof], mat="zinc_yellow", asm=a, bevel=0)
    lib.ring("wdrv_eye", g(D, 0, -.0032), g(D, 0, .0032), .0100, .0062, seg=28, mat="zinc_yellow", asm=a)
    return a


STUD = .1000
# the motor: its shaft stands parallel to the wiper shafts, the can lies along the channel
_c = math.radians(9)
_d = W.x * math.cos(_c) - W.y * math.sin(_c)
MO = W(-.1230, .0550, -.1020)
MF = F(MO, _d, W.n.cross(_d), W.n)          # u along the can, w along the crank's shaft
CR = (-.0180, .0166)


def crank_pin():
    return MF(CR[0], CR[1], .0320)


def motor(a):
    m = Asm("wiper_motor", "Wiper motor", "body", info={"Maker": "Bosch", "Size": "171 x 105 mm"}, parent=a, out=(-.6, .2, -.6))
    # bracket: plate with the hole for the gear's neck and two arms up to the channel [K]
    plate = lib.fillet2d([(-.0400, -.0420), (.0300, -.0420), (.0405, -.0320), (.0405, .0320), (.0300, .0420), (-.0400, .0420)], .0080, 5)
    H = [(-.0280, -.0280), (-.0280, .0280), (.0330, 0)]
    MF.pl("wdrv_plate", plate, 0, .0025, holes=[(0, 0, .0120)] + [(u, v, .0033) for u, v in H], mat="black_paint", asm=a, bevel=0)
    for k, (x, sv) in enumerate(((-.0350, 1), (-.1560, -1))):
        e = MF(.0280 * sv, .0180, .0036)                                                  # foot of the arm on the plate
        P = [W(x, -.0085, -.0432), W(x, .0030, -.0432), W(x, .0082, -.0480), W(x, .0085, -.0600), W(x, .0085, -.0820), e + MF.y * .0240 + MF.n * .0060, e + MF.y * .0170, e]
        L = T.smooth_path(P, 6)
        t = np.gradient(np.array(L), axis=0)
        t /= np.linalg.norm(t, axis=1)[:, None]
        rows = []
        for c, tt in zip(L, t):
            s = V(W.x - V(tt) * W.x.dot(V(tt))).normalized()
            n = V(tt).cross(s)
            rows.append([V(c) + s * g + n * h for g, h in ((-.0090, -.0011), (.0090, -.0011), (.0090, .0011), (-.0090, .0011))])
        lib.loft(f"wdrv_arm{k}", rows, mat="black_paint", asm=a, bevel=0)
        T.bolt(f"wdrv_arm_bolt{k}", W(x, 0, -.0400), W.n, .010, a, h=.0040, washer=.0062, shank=.0030, L=.0045)
    # gear housing, cast; the can; the plate with the terminals
    R = .0390
    body = [(-R * math.sin(t), R * math.cos(t)) for t in np.linspace(0, math.pi, 22)]
    body = [(u * .96 - .0010, v) for u, v in body] + [(.0300, -.0350), (.0420, -.0300), (.0420, .0300), (.0300, .0350)]
    rings("wmot_gear", MF, [(np.array(body) * .97, -.0400), (body, -.0370), (body, -.0002)], mat="alu_cast", asm=m)
    rings("wmot_cover", MF, [(np.array(body) * .90, -.0440), (np.array(body) * .97, -.0425), (np.array(body) * .97, -.0402)], mat="zinc", asm=m)
    lib.cyl("wmot_neck", MF(0, 0, -.0001), MF(0, 0, .0100), .0108, seg=32, edge=.0010, mat="alu_cast", asm=m)
    lib.lathe("wmot_shaft", [(0, .0101), (.0050, .0101), (.0050, .0150), (.0044, .0185), (.0030, .0186), (.0030, .0268), (0, .0270)], origin=MF(0, 0), axis=MF.n, seg=24, mat="steel", asm=m)
    c = MF(.0420, 0, -.0200)
    lib.lathe("wmot_can", [(0, 0), (.0365, 0), (.0370, .0010), (.0370, .0740), (.0362, .0790), (.0335, .0830), (.0290, .0850), (.0100, .0862), (.0090, .0870), (.0088, .0920), (.0076, .0935), (0, .0935)],
              origin=c + MF.x * .0002, axis=MF.x, seg=56, mat="enamel_black", asm=m)
    lib.lathe("wmot_seam", [(.0371, .0030), (.0384, .0034), (.0384, .0070), (.0371, .0074)], origin=c, axis=MF.x, seg=56, mat="enamel_black", asm=m, closed=True)
    for k, (u, v) in enumerate(H):
        T.bolt(f"wmot_bolt{k}", MF(u, v, .0049 if k == 1 else .0026), MF.n, .010, m, h=.0040, washer=.0062, shank=.0029, L=.0123 if k == 1 else .0100, mat="zinc_yellow")      # bolt 1 goes through the foot of an arm too
    for k, t in enumerate((25, 90, 155)):
        T.bolt(f"wmot_screw{k}", MF(-.0335 * math.sin(math.radians(t)), .0335 * math.cos(math.radians(t)), -.0426), -MF.n, .0055, m, h=.0024)
    g = F(MF(-.0385, 0, -.0200), MF.y, MF.n, MF.x * -1)
    block("wmot_socket", g, lib.fillet2d(lib.rect2d(-.0170, .0170, -.0090, .0090), .0020, 3), -.0010, .0100, r=.0010, mat="plastic_black", asm=m)
    for i, (u, v) in enumerate(((-.0110, .0030), (0, .0030), (.0110, .0030), (-.0055, -.0045), (.0055, -.0045))):
        spade(f"wmot_pin{i}", g(u, v, .0085), g.n, g.x, m, L=.0075)
    # crank 14 mm behind the nut 13 and the washer 14
    d = V((CR[0], CR[1])).normalized()
    e = V((-d.y, d.x))
    L = V((CR[0], CR[1])).length
    P = [e * (.0090 * math.cos(t)) - d * (.0090 * math.sin(t)) for t in np.linspace(0, math.pi, 12)] + [d * (L + .0070 * math.sin(t)) - e * (.0070 * math.cos(t)) for t in np.linspace(0, math.pi, 12)]
    MF.pl("wmot_crank", [tuple(x) for x in P][::-1], .0152, .0182, holes=[(0, 0, .0051), (CR[0], CR[1], .0040)], mat="zinc_yellow", asm=m, bevel=.0003)
    T.nut("wmot_nut", MF(0, 0, .0184), MF.n, .010, m, h=.0050, bore=.0031, washer=.0060, wt=.0010, mat="zinc")
    lib.lathe("wmot_pin", [(0, .0140), (.0056, .0142), (.0056, .0150), (.0039, .0152), (.0039, .0184), (.0068, .0186), (.0068, .0286), (.0050, .0287), (.0050, .0354), (.0036, .0362), (0, .0362)], origin=MF(CR[0], CR[1]), axis=MF.n, seg=24, mat="steel", asm=m)


def path(H, turn, n=68, L=.3350):
    """Line of a straight blade on the curved glass: where the plane through H, square to the glass there, cuts it. turn: heading in the plan view, degrees."""
    p0, n0 = [np.array(q) for q in _pt(B, H[0], H[1], "XY")]
    t = np.array([math.cos(math.radians(turn)), math.sin(math.radians(turn)), 0])
    t -= n0 * t.dot(n0)
    t /= np.linalg.norm(t)
    P, M = [], []
    for s in (1, -1):
        p, m, row = p0, n0, []
        for _ in range(110):
            d = t * s - m * m.dot(t * s)                                                # step along the plane and along the glass
            q = p + d / np.linalg.norm(d) * .0020
            e = np.array(_pt(B, float(q[0]), float(q[1]), "XY")[0]) - q
            m = np.array(_pt(B, float(q[0]), float(q[1]), "XY")[1])
            u = n0 - t * 0
            q = q + u * (e.dot(m) / u.dot(m))                                           # back onto the glass without leaving the plane
            p = q
            row.append((p, m))
        P.append(row)
    R = [(q, m) for q, m in P[1][::-1]] + [(p0, n0)] + P[0]
    X, M = np.array([r[0] for r in R]), np.array([r[1] for r in R])
    s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(X, axis=0), axis=1))]
    s -= s[len(P[1])]
    q = np.linspace(-L / 2, L / 2, n)
    return [np.stack([np.interp(q, s, A[:, i]) for i in range(3)], 1) for A in (X, M)]


REST = (((.5500, -.1970), -80.5), ((.6860, -.4970), -57.0))                             # hub of each blade and its heading in the plan view [F]


def arm(k):
    """One arm with its blade: k = 0 the right one, 1 the left one in front of the driver."""
    name = ("R", "L")[k]
    X, Nn = path(*REST[k])
    gap = [float(min(np.hypot(p[0] - np.interp(y, *TRIM), abs(p[1]) - y) for y in np.linspace(max(abs(p[1]) - .06, 0), min(abs(p[1]) + .06, .6), 60))) for p in X[::11]]
    Nn /= np.linalg.norm(Nn, axis=1)[:, None]
    t = np.gradient(X, axis=0)
    t /= np.linalg.norm(t, axis=1)[:, None]
    b = np.cross(Nn, t)
    b[b[:, 2] < 0] *= -1                                                                # b points up the glass
    at = lambda i, bb, h: X[i] + b[i] * bb + Nn[i] * h                                  # noqa: E731
    f = F(SHAFT[k], (1, 0, 0), (0, 1, 0), W.n)
    c = 34
    hub = V(at(c, 0, .0250))
    a = Asm(f"wiper_arm_{name}", ("Right", "Left")[k] + " wiper arm", "body", info={"Length": ("410 mm", "392 mm")[k]}, out=(-.3, 0, 1))
    ax = hub - SHAFT[k]
    ax = (ax - W.n * ax.dot(W.n)).normalized()
    f = F(SHAFT[k], ax, W.n.cross(ax), W.n)
    # 9 nut, 12 washer on the cone of the shaft
    T.nut(f"wiper_nut_{name}", f(0, 0, .0352), W.n, .013, a, h=.0065, bore=.0041, washer=.0070, wt=.0012)
    # head: eye with the ear of the hinge
    eye = [(-.0122 * math.cos(u), -.0122 * math.sin(u)) for u in np.linspace(-1.25, 1.25, 16)] + [(.0110, -.0048), (.0350, -.0048), (.0350, .0048), (.0110, .0048)]
    o1 = f.pl(f"_warm_eye{k}", eye, .0262, .0338, holes=[(0, 0, .0054)], mat="black_paint")
    o2 = T.pl(f"_warm_ear{k}", lib.fillet2d([(.0110, .0300), (.0350, .0300), (.0400, .0360), (.0360, .0440), (.0250, .0465), (.0110, .0465)], .0030, 4), f(0, 0), f.x, f.n, -.0047, .0047, holes=[(HINGE[0], HINGE[1], .0022)], mat="black_paint")
    lib.join(f"warm_head_{name}", [o1, o2], asm=a)
    # its cover
    cv = lib.fillet2d([(-.0145, -.0100), (-.0100, -.0142), (.0105, -.0142), (.0105, .0142), (-.0100, .0142), (-.0145, .0100)], .0040, 5)
    co = tray(f"warm_cover_{name}", f, cv, .0256, .0475, t=.0014, r=.0050, mat="black_paint", asm=a)
    cut = f.pl("_wc", lib.rect2d(.0070, .0200, -.0051, .0051), .0200, .0420, mat="black_paint")
    T.safe_cut(co, [cut])
    # spring cover: channel open to the glass, from the hinge to the rod
    h = f(*[HINGE[0], 0, HINGE[1]])
    run = hub - h
    D = run.length
    up = lambda u: .0130 * math.sin(min(u / .38, 1) * math.pi / 2) if u < .80 else .0130 * (1 - ((u - .80) / .20) ** 2)                     # noqa: E731
    LC = .1460
    e1 = h + run * (LC / D) + W.n * up(LC / D)
    cx = (e1 - h).normalized()
    cy = W.n.cross(cx).normalized()
    cn = cx.cross(cy)
    g = F(h, cx, cy, cn)
    rows = []
    for u, w, hi, lo in ((-.0100, .0070, .0050, -.0090), (-.0060, .0074, .0078, -.0120), (0, .0076, .0088, -.0135), (.0300, .0072, .0086, -.0118), (.0900, .0058, .0070, -.0046), (.1200, .0052, .0056, -.0010), (LC, .0050, .0046, -.0002)):
        q_ = [(-w, lo), (-w, hi - .0012), (-w + .0012, hi), (w - .0012, hi), (w, hi - .0012), (w, lo), (w - .0012, lo), (w - .0012, hi - .0016), (-w + .0012, hi - .0016), (-w + .0012, lo)]
        rows.append([g(u, y, z) for y, z in q_])
    lib.loft(f"warm_channel_{name}", rows, mat="black_paint", asm=a, bevel=0)
    lib.lathe(f"warm_hinge_{name}", [(0, -.0092), (.0030, -.0090), (.0036, -.0080), (.0036, -.0077), (.0021, -.0077), (.0021, .0077), (.0036, .0077), (.0036, .0080), (.0030, .0090), (0, .0092)], origin=h, axis=g.y, seg=20, mat="black_paint", asm=a)
    lib.spring(f"warm_spring_{name}", g(.0180, 0, -.0010), .0030, .00055, .0560, turns=22, seg=6, per_turn=12, axis=cx, mat="steel", asm=a)
    for j, (u0, u1, z0, z1) in enumerate(((.0740, .0980, -.0006, .0016), (.0190, .0030, -.0010, -.0060))):
        lib.tube(f"warm_hook_{name}{j}", [g(u0, 0, z0), g(u1, 0, z1)], .0009, seg=8, mat="steel", asm=a)
    # rod: flat steel, over the bridge of the blade and into its hub with a hook
    n1 = V(Nn[c])
    R_ = [g(.0980, 0, .0020), g(LC + .0060, 0, .0020)]
    for u in np.linspace(LC / D + .07, .93, 7):
        R_.append(h + run * float(u) + W.n * up(float(u)))
    R_ += [hub + n1 * .0060]
    line = np.array(T.smooth_path(R_, 6))
    clear = min(float(np.linalg.norm(p - _near(p))) for p in line[len(line) // 3:])
    print(f"[wiper] {name}: arm {D + HINGE[0]:.3f} m, rod over the glass {clear * 1000:.0f} mm, blade {X[0].round(3)} {X[-1].round(3)}; to the moulding, mm: {[round(g * 1000) for g in gap]}")
    tt = np.gradient(line, axis=0)
    tt /= np.linalg.norm(tt, axis=1)[:, None]
    rows = []
    for i, (p, u) in enumerate(zip(line, tt)):
        n = V(W.n) * (1 - i / len(line)) + n1 * (i / len(line))
        n = (n - V(u) * n.dot(V(u))).normalized()
        s_ = n.cross(V(u))
        w, z = .0040, .0013
        rows.append([V(p) + s_ * x + n * y for x, y in ((-w, -z), (w, -z), (w, z), (-w, z))])
    lib.loft(f"warm_rod_{name}", rows, mat="black_paint", asm=a, bevel=0)
    blade(name, a, at, c, X, Nn, b)


HINGE = (.0290, .0385)


def _near(p):
    q = _pt(B, float(p[0]), float(p[1]), "XY")
    return np.array(q[0]) if abs(q[0][2] - p[2]) < .2 else np.array(p) + 1


def blade(name, parent, at, c, X, Nn, b):
    """5: rubber with its two steel strips, two yokes, the bridge with openings, the hub that takes the hook of the arm."""
    a = Asm(f"wiper_blade_{name}", ("Right" if name == "R" else "Left") + " wiper blade", "body", info={"Length": "335 mm", "Maker": "Bosch"}, parent=parent, out=(-.3, 0, 1.2))
    n = len(X)
    sec = [(-.0006, .0006), (.0006, .0006), (.0024, .0040), (.0008, .0044), (.0008, .0054), (.0034, .0056), (.0034, .0082), (-.0034, .0082), (-.0034, .0056), (-.0008, .0054), (-.0008, .0044), (-.0024, .0040)]
    lib.loft(f"wbl_rubber_{name}", [[V(at(i, x, z)) for x, z in sec] for i in range(n)], mat="rubber", asm=a, bevel=0)
    for k, s in enumerate((1, -1)):
        lib.loft(f"wbl_strip_{name}{k}", [[V(at(i, s * x, z)) for x, z in ((.0035, .0060), (.0046, .0060), (.0046, .0078), (.0035, .0078))][::s] for i in range(1, n - 1)], mat="steel_dark", asm=a, bevel=0)

    def bar(nm, i0, i1, w, z0, z1, m=None, x0=0.0):
        """Strip along the blade between two of its points: half width, lower and upper side as functions of the way 0..1."""
        m = m or max(int(abs(i1 - i0) * 1.5), 3)
        rows = []
        for u in np.linspace(0, 1, m):
            j = i0 + (i1 - i0) * u
            i = min(int(j), n - 2)
            r = j - i
            q = lambda x, z: V(at(i, x, z)) * (1 - r) + V(at(i + 1, x, z)) * r                                                         # noqa: E731, B023
            hw = w(u) if callable(w) else w
            a0, a1 = z0(u), z1(u)
            c1 = min(.0008, hw * .3)
            rows.append([q(x0 - hw, a0), q(x0 + hw, a0), q(x0 + hw, a1 - c1), q(x0 + hw - c1, a1), q(x0 - hw + c1, a1), q(x0 - hw, a1 - c1)])
        return lib.loft(nm, rows, mat="black_paint", bevel=0)
    ob = []
    arch = lambda u: .0168 + .0062 * math.sin(math.pi * u)                                                                              # noqa: E731
    i0, i1 = 14.0, n - 15.0
    for j, x in enumerate((.0046, -.0046)):
        ob.append(bar(f"_wb{j}", i0, i1, .0011, lambda u: arch(u), lambda u: arch(u) + .0056, x0=x))
    for j, (u0, u1) in enumerate(((0, .10), (.26, .31), (.42, .58), (.69, .74), (.90, 1))):
        g0, g1 = i0 + (i1 - i0) * u0, i0 + (i1 - i0) * u1
        ob.append(bar(f"_wc{j}", g0, g1, .0035, lambda u, u0=u0, u1=u1: arch(u0 + (u1 - u0) * u) + .0036, lambda u, u0=u0, u1=u1: arch(u0 + (u1 - u0) * u) + .0056, m=4))
    lib.join(f"wbl_bridge_{name}", ob, asm=a)
    # yokes with a claw at each end
    for k, (e0, e1) in enumerate(((3.0, 25.0), (n - 4.0, n - 26.0))):
        pv = .5
        lo = lambda u: .0102 + .0056 * math.sin(math.pi * u)                                                                           # noqa: E731
        o = [bar(f"_wy{k}", e0, e1, lambda u: .0024 + .0008 * math.sin(math.pi * u), lo, lambda u: lo(u) + .0026)]
        for j, e in enumerate((e0, e1)):
            for s in (1, -1):
                o.append(bar(f"_wk{k}{j}{s}", e - 1.0, e + 1.0, .0006, lambda u: .0050, lambda u: .0118, m=3, x0=.0053 * s))
            o.append(bar(f"_wt{k}{j}", e - 1.0, e + 1.0, .0046, lambda u: .0098, lambda u: .0118, m=3))
        lib.join(f"wbl_yoke_{name}{k}", o, asm=a)
        m = int(round(e0 + (e1 - e0) * pv))
        lib.cyl(f"wbl_pivot_{name}{k}", V(at(m, -.0064, .0176)), V(at(m, .0064, .0176)), .0015, seg=14, edge=.0003, mat="steel", asm=a)
    # hub: block between the sides of the bridge, clip for the hook
    f = F(at(c, 0, 0), V(at(c + 1, 0, 0)) - V(at(c - 1, 0, 0)), b[c], None)
    s = 1 if f.n.dot(V(Nn[c])) > 0 else -1
    f = F(f.o, f.x, f.y, f.n * s)
    f.pl(f"wbl_hub_{name}", lib.rect2d(-.0160, .0130, -.0033, .0033, .0012, 3), .0200, .0287, mat="plastic_black", asm=a, bevel=.0006)
    lib.cyl(f"wbl_pin_{name}", f(0, -.0066, .0245), f(0, .0066, .0245), .0021, seg=16, edge=.0003, mat="steel", asm=a)


def build():
    q = MF(.1355, 0, -.0200)
    print('[wiper] end of the motor', [round(c, 3) for c in q])
    a = drive()
    motor(a)
    arm(0)
    arm(1)
