"""Porsche 911 SC (1983, USA): venting of the fuel tank and the carbon canister, catalogue 201-15.

    tank - 8 - box 13 - 9 - filler neck
               box 13 - restrictor 11 - 7 - pipe in the floor - 6 - expansion tank 1 - 16 - tee - 17 - drip cap 20
                                                                                            tee - 21 - pipe - 22 - canister 28 - 24 - air cleaner
The order is the figure's. Box 13, its hoses and the tie-wrap are on photo 226 of BaT-162, the canister and hose 24 on the photos of the engine
compartment. Expansion tank 1, the tee and the way of 21 along the tunnel were on no photo: they are laid where the car leaves room [E].
"""
import math

import numpy as np
from mathutils import Vector

from carkit import lib
from carkit.lib import Asm
from . import kit as T
from . import spec as C
from .engine_intake import hull, worm, lbox
from .fuel_lines import under
from .fuel_tank import VENT_D, duct, filler_line, fine, neck_vent

V = Vector
WEAVE, RUBBER, TANK = "hose_weave", "rubber_hose", "tank_plastic"
R14, R7 = .0070, .0035                                              # hoses 9 x 2.5 and 4 x 1.5 outside [K]

# ---- routes, checked against the whole car (clearance 3 mm and more)
A13 = V((.7314, 0, .6820)).normalized()                             # box 13: axis, lower face, lower nipples 17 mm to each side [F 226 direction, S size, place by the room]
P13 = V((.0550, -.3750, .6120))
L13, Y13 = .1430, .0170
N8, N7 = P13 + V((0, Y13, 0)), P13 - V((0, Y13, 0))                  # inboard to the tank, outboard to the expansion tank
TIP8 = V((-.0772, -.2693, .5011))                                   # nipple of the tank
PIPE, PIPE_N = V(C.VENT_PIPE), V(C.VENT_PIPE_N).normalized()
R8_ = [TIP8 - VENT_D * .0150, TIP8, TIP8 + VENT_D * .0250, (-.0520, -.3010, .5400), (-.0360, -.3180, .5530), (-.0150, -.3360, .5630), (.0060, -.3500, .5710), N8 - A13 * .0450, N8 - A13 * .0240, N8 - A13 * .0040]
R7_ = [N7 - A13 * .0040, N7 - A13 * .0280, (.0170, -.3920, .5765), (.0121, -.3920, .5694), (.0106, -.3920, .5609), (.0130, -.3920, .5525), (.0186, -.3920, .5459), (.0265, -.3920, .5423), (.0350, -.3920, .5420), (.0750, -.3930, .5430),
       (.1100, -.3970, .5460), (.1400, -.3990, .5560), (.1800, -.3980, .5650), (.2178, -.3930, .5789), (.2400, -.3830, .5890), (.2620, -.3770, .5980), (.2850, -.3850, .6090), (.3100, -.4040, .6140), (.3310, -.4280, .6110),
       PIPE + PIPE_N * .0330, PIPE + PIPE_N * .0120]
R6_ = [PIPE - PIPE_N * .0120, PIPE - PIPE_N * .0330, (.3420, -.4960, .5080), (.3440, -.5060, .4960), (.3500, -.5170, .4870), (.3580, -.5290, .4810), (.3620, -.5400, .4780), (.3620, -.5610, .4780)]
R9_ = [P13 + A13 * (L13 + .0040), P13 + A13 * (L13 + .0240), (.1950, -.3780, .7270), (.2160, -.3820, .7350), (.2400, -.3860, .7400), (.2640, -.3920, .7430), (.2840, -.4050, .7450), (.2970, -.4280, .7460), (.3040, -.4600, .7465), (.3075, -.5000, .7470),
       C.VENT_WALL]
P1 = V((.3600, -.6900, .6120))                                      # open end of the bent pipe on the expansion tank
TEE = V((.2500, -.3550, .3350))
R16_ = [P1 - V((0, .0110, 0)), P1, (.3600, -.6192, .6125), (.3598, -.6015, .6119), (.3581, -.5842, .6085), (.3522, -.5698, .6005), (.3423, -.5600, .5897), (.3316, -.5517, .5784), (.3239, -.5387, .5692), (.3186, -.5235, .5619), (.3149, -.5077, .5549),
        (.3102, -.4920, .5481), (.3043, -.4767, .5415), (.2987, -.4618, .5338), (.2938, -.4480, .5239), (.2877, -.4350, .5127), (.2799, -.4228, .5013), (.2752, -.4142, .4872), (.2750, -.4104, .4702), (.2750, -.4058, .4538), (.2750, -.3984, .4377),
        (.2746, -.3904, .4219), (.2726, -.3825, .4062), (.2679, -.3757, .3905), (.2590, -.3640, .3740), TEE + V((0, 0, .0200)), TEE + V((0, 0, .0070))]
R21_ = [TEE + V((.0070, 0, 0)), TEE + V((.0200, 0, 0)), (.2780, -.3480, .3345), (.2800, -.3256, .3340), (.2720, -.2962, .3340), (.2634, -.2669, .3326), (.2709, -.2396, .3251), (.2739, -.2108, .3221), (.2751, -.1815, .3209), (.2768, -.1522, .3192),
        (.2770, -.1228, .3190), (.2792, -.0936, .3168), (.2899, -.0688, .3059), (.3001, -.0450, .2929), (.3024, -.0182, .2811), (.3223, -.0016, .2740), (.3516, .0010, .2720), (.3807, .0044, .2708), (.4072, .0164, .2678), (.4322, .0299, .2602),
        (.4586, .0401, .2524), (.4875, .0438, .2501), (.6051, .0443, .2498), (.6338, .0494, .2465), (.6600, .0600, .2410), (.7335, .0600, .2410), (.9813, .0600, .2410), (1.0638, .0630, .2410), (1.3116, .0630, .2410), (1.3940, .0630, .2370),
        (1.4364, .0635, .2385), (1.5425, .0635, .2385), (1.5778, .0613, .2390), (1.6113, .0517, .2444), (1.6447, .0431, .2519), (1.6795, .0387, .2559), (1.7113, .0258, .2629), (1.7370, .0038, .2731), (1.7618, -.0195, .2827), (1.7887, -.0412, .2902),
        (1.8156, -.0608, .3018), (1.8405, -.0807, .3170), (1.8708, -.0943, .3289), (1.9000, -.1063, .3400), (1.9406, -.1118, .3632), (1.9782, -.1120, .3980), (2.0155, -.1120, .4332), (2.0540, -.1120, .4667), (2.0996, -.1120, .4891),
        (2.1430, -.1120, .5157), (2.1936, -.1145, .5224), (2.2401, -.1293, .5373), (2.2740, -.1440, .5580), (*C.VENT_PASS, .6000), (*C.VENT_PASS, .6600), (*C.VENT_PASS, .7180)]
R22_ = [(*C.VENT_PASS, .7430), (*C.VENT_PASS, .7560), (2.2960, -.1390, .7670), (2.3110, -.1200, .7740), (2.3228, -.1034, .7785), (2.3350, -.0756, .7810), (2.3430, -.0461, .7820), (2.3450, .0151, .7825), (2.3450, .1071, .7825), (2.3473, .1683, .7848),
        (2.3485, .2296, .7860), (2.3560, .2820, .7860), (2.3620, .3180, .7860), (2.3620, .3400, .7860)]
A24 = V(C.VENT_AIR)
R24_ = [A24 - V((0, .0040, 0)), A24 - V((0, .0240, 0)), (2.5900, -.0990, .7590), (2.5740, -.0850, .7620), (2.5601, -.0648, .7652), (2.5459, -.0440, .7664), (2.5359, -.0208, .7673), (2.5227, .0005, .7688), (2.5053, .0188, .7697), (2.4867, .0360, .7700), (2.4660, .0505, .7700),
        (2.4433, .0616, .7700), (2.4214, .0741, .7708), (2.4020, .0900, .7740), (2.3864, .1077, .7824), (2.3725, .1255, .7938), (2.3581, .1428, .8054), (2.3490, .1634, .8118), (2.3470, .1887, .8120), (2.3474, .2139, .8120), (2.3490, .2392, .8120),
        (2.3530, .2643, .8120), (2.3600, .2950, .8120),
        (2.3620, .3180, .8120), (2.3620, .3400, .8120)]
# ---- end of routes

NIP = (.0045, .0060, .0021)                                         # nipples for hoses of 9, 12 and 4 mm


def along(L, i):
    a, b = L[max(i - 1, 0)], L[min(i + 1, len(L) - 1)]
    return V(b - a).normalized()


def hose(name, P, ro, ri, asm, mat, ends=(0, 0), swell=.0007, step=.0045, seg=22, rounds=8):
    """Hose along P; over `ends` millimetres at each end it sits on a nipple and is that much wider."""
    L = fine(P, step, rounds)
    s = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(L, axis=0), axis=1))])
    k = np.zeros(len(L))
    for u, e in ((s, ends[0]), (s[-1] - s, ends[1])):
        if e:
            k = np.maximum(k, np.clip((e + .0060 - u) / .0060, 0, 1))
    k = k * k * (3 - 2 * k)
    duct(name, L, ro + swell * k, ri + swell * k, asm, mat, seg=seg)
    return L, s


def clamp(name, L, s, at, r, asm, to=(0, 0, 1), small=False, mat="zinc"):
    """Hose clamp `at` metres from the start (negative: from the end) of a hose."""
    i = int(np.argmin(np.abs(s - (at if at > 0 else s[-1] + at))))
    c, ax = V(L[i]), along(L, i)
    if not small:
        worm(name, c, ax, r, asm, to=to, mat=mat)
        return
    u, v, _ = T.basis(ax, to)                                        # the same clamp for the thin hose, 7 mm wide [K S 8/7]
    lib.ring(name, c - ax * .0035, c + ax * .0035, r + .0007, r, seg=36, mat=mat, asm=asm)
    o = c + v * (r + .0008)
    lbox(name + "_box", o, ax, u, (-.0040, .0040), (-.0036, .0036), (0, .0044), n=v, mat=mat, asm=asm, bevel=.0004)
    q = o + v * .0024
    lib.cyl(name + "_screw", q - u * .0052, q + u * .0056, .0017, seg=12, mat=mat, asm=asm)
    T.bolt(name + "_head", q + u * .0056, u, .0050, asm, mat=mat, h=.0026)


def barb(name, p, d, L, r, asm, mat, bore=None, n=3, root=.0030):
    """Nipple with n barbs, from p along d; it starts `root` inside the wall."""
    bore = bore or r * .62
    e = r * .11
    P = [(bore, -root), (r, -root)]
    for k in range(n):
        z = L * (.30 + .62 * k / max(n - 1, 1) - .06)
        P += [(r, z - .0009), (r + e, z - .0002), (r + e, z + .0004), (r, z + .0022)]
    P += [(r * .92, L), (bore, L)]
    return lib.lathe(name, P, origin=p, axis=d, seg=28, closed=True, mat=mat, asm=asm)


def grommet(name, p, d, asm, hole, bore, R, up=.0060, low=.0130):
    """Rubber sleeve with a wide collar and a groove for the sheet; p - middle of the sheet, d - to the side of the collar."""
    prof = [(bore, -low), (hole - .0006, -low), (hole + .0014, -low + .0030), (hole + .0014, -.0026), (hole - .0002, -.0009), (hole - .0002, .0009), (R - .0012, .0011), (R, .0028), (R, up - .0012), (R - .0014, up), (bore + .0016, up + .0006), (bore, up - .0004)]
    lib.lathe(name, prof, origin=p, axis=d, seg=44, closed=True, mat="rubber", asm=asm)


def oval(w, h, n=64, k=2.6):
    """Superellipse w x h round zero."""
    t = np.linspace(0, 2 * math.pi, n, endpoint=False)
    c, s = np.cos(t), np.sin(t)
    q = (np.abs(c / (w / 2)) ** k + np.abs(s / (h / 2)) ** k) ** (-1 / k)
    return np.stack([q * c, q * s], 1)


# ------------------------------------------------------------------------------------------------ 13, 5, 8, 9, 7, 11: in the luggage compartment
def box13():
    a = Asm("vent_box", "Vapour separator", "ancillaries", info={"Material": "Plastic"}, out=(0, 0, 1))
    ex, ey, ez = A13, V((0, -1, 0)), V((A13.z, 0, -A13.x))
    Q = np.array(lib.rect2d(-.0320, .0320, -.0240, .0240, .0130, 7))
    S_ = []
    for l, k in ((0, .84), (.0012, .92), (.0040, .975), (.0080, 1), (.0990, 1), (.1000, 1.045), (.1060, 1.045), (.1070, 1.0), (.1350, 1), (.1390, .975), (.1418, .92), (.1430, .84)):       # ridge round the upper third [F 226]
        S_.append([tuple(P13 + ex * l + ey * float(u * k) + ez * float(v * k)) for u, v in Q])
    b = lib.loft("vent_box_body", S_, mat=TANK, asm=a, smooth=50)
    T.safe_cut(b, [lib.cyl("cut_n", p - d * .0100, p + d * .0050, .0029, seg=20) for p, d in ((N8, -ex), (N7, -ex), (P13 + ex * L13, ex))])
    barb("vent_box_nipple0", N8, -ex, .0240, NIP[0], a, TANK, .0029)
    barb("vent_box_nipple1", N7, -ex, .0240, NIP[0], a, TANK, .0029)
    barb("vent_box_nipple2", P13 + ex * L13, ex, .0240, .0070, a, TANK, .0045)
    # 8 breather hose from the tank
    h = Asm("vent_hose_tank", "Tank breather hose", "ancillaries", parent=a, info={"Size": "9 x 2.5 mm"}, out=(0, .3, 1))
    L, s = hose("vent_hose8", R8_, R14, .0045, h, WEAVE, (.0190, .0200))
    clamp("vent_clamp5_0", L, s, .0100, .0078, h, (1, .3, .2))
    clamp("vent_clamp5_1", L, s, -.0100, .0078, h, (0, 1, .2))
    # 9 to the filler neck, 14 its grommet in the wall
    h = Asm("vent_hose_neck", "Filler neck breather hose", "ancillaries", parent=a, info={"Size": "14 x 2.5 mm"}, out=(0, .3, 1))
    p, d = neck_vent()
    P = R9_ + [p + d * .0590, p + d * .0450, p + d * .0312]
    L, s = hose("vent_hose9", P, .0095, .0070, h, WEAVE, (.0200, .0220), .0008)
    clamp("vent_clamp5_2", L, s, .0100, .0104, h, (0, 1, .3))
    clamp("vent_clamp10_0", L, s, -.0100, .0104, h, (1, 0, .3))
    i = int(np.argmin(np.linalg.norm(L - np.array(C.VENT_WALL), axis=1)))
    grommet("vent_grommet14", L[i], (0, 1, 0), h, .0115, .0096, .0150)
    # 7 with the restrictor 11 in its end, no clamp of its own [S]
    h = Asm("vent_hose_box", "Vapour hose", "ancillaries", parent=a, info={"Size": "9 x 2.5 mm"}, out=(0, 0, 1))
    L, s = hose("vent_hose7", R7_, R14, .0045, h, WEAVE, (.0200, .0210))
    clamp("vent_clamp5_3", L, s, .0100, .0078, h, (0, -.3, 1))
    clamp("vent_clamp10_1", L, s, -.0110, .0078, h, (1, 0, 0))
    q = N7 - ex * .0245
    lib.lathe("vent_restrictor", [(.0012, 0), (.0043, 0), (.0044, .0010), (.0044, .0150), (.0043, .0160), (.0012, .0160)], origin=q, axis=-ex, seg=24, closed=True, mat="plastic_black", asm=h)
    # tie-wrap: holds hose 7 to the filler neck, by the black loop on photo 226 [F]
    F = filler_line()
    j = int(np.argmin(np.abs(F[:, 0] - .1050)))
    c, t = V(F[j]), V(F[j + 1] - F[j - 1]).normalized()
    k = int(np.argmin(np.abs((L - F[j]) @ np.array(t)) + 9 * (s < .10)))
    e1 = t.cross(V((0, 0, 1))).normalized()
    e2 = e1.cross(t).normalized()
    g = V(L[k]) - c
    H = lambda x: hull(lib.circle2d(0, 0, NECK + x, 64) + lib.circle2d(g.dot(e1), g.dot(e2), R14 + x, 40))                    # noqa: E731
    W = h
    O_, I_ = H(.0018), H(.0004)
    T.pl("vent_tie_wrap", O_, c, e1, e2, -.0024, .0024, holes=[I_], n=t, mat="plastic_black", asm=W, bevel=.0003)
    top = max(O_, key=lambda q_: q_[0])
    o = c + e1 * top[0] + e2 * top[1]
    lbox("vent_tie_wrap_head", o, t, e2, (-.0040, .0040), (-.0045, .0045), (-.0002, .0045), n=e1, mat="plastic_black", asm=W, bevel=.0006)
    return a


NECK = .0251                                                        # outer radius of the filler neck pipe


# ------------------------------------------------------------------------------------------------ 1-4, 6, 16: behind the left front wheel
YZ1, W1, H1 = (-.6550, .5120), .1800, .1430
Y_IN = ((-.7450, -.7300, -.6700, -.6100, -.5700, -.5600), (.3560, .3560, .3530, .3475, .3420, .3410))          # front of the free gap below z .5, 3 mm air [E]
Z_IN = ((.4400, .5000, .5600, .5850), (0, 0, -.0090, -.0100))
Z_OUT = ((.4400, .5200, .5400, .5850), (.3885, .3885, .3855, .3855))


def tank1():
    a = Asm("vent_tank", "Expansion tank", "ancillaries", info={"Material": "Plastic"}, out=(.6, -.6, -.6))
    y0, z0 = YZ1
    Q = oval(W1, H1, 72, 2.35)
    Q = Q + np.stack([.10 * Q[:, 1], 0 * Q[:, 1]], 1)                # leans a little, like the figure
    x_in = lambda y, z: np.interp(y, *Y_IN) + np.interp(z, *Z_IN)                               # noqa: E731
    x_out = lambda y, z: np.interp(z, *Z_OUT)                                                   # noqa: E731
    G = np.array([(-.6900, .5620), (-.6880, .5450), (-.6750, .5250), (-.6560, .5050), (-.6470, .4850), (-.6460, .4600), (-.6470, .4350)])      # groove from the boss at the top to the tab [S]
    G = fine([(0, *q) for q in G], .004, 4)[:, 1:]
    K = [.02, .12, .24, .36, .48, .60, .70, .79, .86, .91, .945, .97, .988, .998]
    S_ = []
    for side in (0, 1):
        for k in (K if side == 0 else K[::-1]):
            y, z = y0 + Q[:, 0] * k, z0 + Q[:, 1] * k
            u = (1 - k ** 5) ** .2
            m, h = (x_in(y, z) + x_out(y, z)) / 2, (x_out(y, z) - x_in(y, z)) / 2
            if side == 0:
                d = np.min(np.hypot(y[:, None] - G[None, :, 0], z[:, None] - G[None, :, 1]), axis=1)
                x = m - h * u + .0105 * np.exp(-(d / .0125) ** 4) * u
            else:
                x = m + h * u
            S_.append([tuple(q) for q in np.stack([x, y, z], 1)])
    lib.loft("vent_tank_body", S_, mat=TANK, asm=a, smooth=50)
    yb, zb = G[0]
    xb = float(x_in(yb, zb))
    lib.lathe("vent_tank_boss", [(0, -.0090), (.0088, -.0090), (.0088, .0060), (.0080, .0072), (0, .0072)], origin=(xb + .0080, yb, zb), axis=(-1, 0, 0), seg=36, mat=TANK, asm=a)
    # bent pipe on top, nipple at the inner end
    e = P1 + V((0, .0040, 0))
    duct("vent_tank_pipe", fine([(.3640, -.7120, .5700), (.3630, -.7130, .5900), (.3610, -.7120, .6040), (.3600, -.7040, .6115), P1, e], .0025, 4), .0023, .0014, a, TANK, seg=20)
    barb("vent_tank_nipple", V((.3620, -.5660, .4780)), (0, 1, 0), .0240, NIP[0], a, TANK, .0029, root=.0060)
    # tab with a square nut, 2-4 its bolt from the wheel arch
    yt, zt = -.6470, .4290
    d = under("arch_wall_L", (.3850, yt, zt), (-1, 0, 0))
    xw = .3850 - d if d is not None and d < .07 else .3478             # face of the wall towards the tank
    x0 = float(x_in(yt, .4450)) + .0050
    tab = lib.loft("vent_tank_tab",
             [[(x, yt - .0085, z), (x + .0030, yt - .0085, z), (x + .0030, yt + .0085, z), (x, yt + .0085, z)] for x, z in ((xw + .0002, .4190), (xw + .0002, .4390), (xw * .5 + x0 * .5, .4430), (x0, .4480), (x0, .4560))], mat=TANK, asm=a, smooth=30)
    T.safe_cut(tab, [lib.cyl("cut_t", (xw - .01, yt, zt), (xw + .02, yt, zt), .0034, seg=24)])
    n = lib.box("vent_tank_nut", xw + .0033, xw + .0083, yt - .0050, yt + .0050, zt - .0050, zt + .0050, mat="zinc", asm=a, bevel=.0005)
    T.safe_cut(n, [lib.cyl("cut_t", (xw - .01, yt, zt), (xw + .02, yt, zt), .0030, seg=24)])
    b = Asm("vent_tank_bolt", "Expansion tank bolt", "ancillaries", parent=a, info={"Bolt": "M6 x 16"}, out=(-1, 0, 0))
    f = xw - .0012                                                  # the other side of the sheet
    lib.ring("vent_tank_washer", (f - .0016, yt, zt), (f, yt, zt), .0060, .0032, seg=32, mat="zinc", asm=b)
    lib.ring("vent_tank_lockring", (f - .0031, yt, zt), (f - .0017, yt, zt), .0056, .0032, seg=32, mat="zinc", asm=b)
    T.bolt("vent_tank_bolt", (f - .0032, yt, zt), (-1, 0, 0), .0100, b, mat="zinc", h=.0040, shank=.0030, L=.0160)
    # 6
    h = Asm("vent_hose_arch", "Expansion tank hose", "ancillaries", parent=a, info={"Size": "9 x 2.5 mm"}, out=(0, .3, -1))
    L, s = hose("vent_hose6", R6_, R14, .0045, h, WEAVE, (.0210, .0200))
    clamp("vent_clamp10_2", L, s, .0110, .0078, h, (1, 0, 0))
    clamp("vent_clamp5_4", L, s, -.0110, .0078, h, (0, 0, 1))
    # 16
    h = Asm("vent_hose_drain", "Expansion tank vent hose", "ancillaries", parent=a, info={"Size": "4 x 1.5 mm"}, out=(0, .3, 1))
    L, s = hose("vent_hose16", R16_, R7, .0020, h, RUBBER, (.0110, .0130), .0004, seg=16)
    clamp("vent_clamp15_0", L, s, .0060, .0040, h, (0, 0, 1), True)
    clamp("vent_clamp15_1", L, s, -.0060, .0040, h, (0, -1, 0), True)
    return a


def drain():
    """Tee, 17-20: the end of the line that hangs open under the floor."""
    a = Asm("vent_drain", "Vent hose with drip cap", "ancillaries", info={"Hose": "4 x 1.5 mm"}, out=(0, 0, -1))
    for k, d in enumerate(((0, 0, 1), (0, 0, -1), (1, 0, 0))):
        barb(f"vent_tee{k}", TEE + V(d) * .0040, d, .0170, NIP[2], a, "plastic_black", .0013, root=.0050)
    lib.lathe("vent_tee_body", [(0, -.0055), (.0036, -.0055), (.0042, -.0048), (.0042, .0048), (.0036, .0055), (0, .0055)], origin=TEE, axis=(0, 0, 1), seg=28, mat="plastic_black", asm=a)
    x, y = C.VENT_FLOOR
    L, s = hose("vent_hose17", [TEE - V((0, 0, .0070)), TEE - V((0, 0, .0220)), (x, y, .2900), (x, y, .2600), (x, y, .2220)], R7, .0020, a, RUBBER, (.0130, 0), .0004, seg=16)
    clamp("vent_clamp15_2", L, s, .0060, .0040, a, (0, -1, 0), True)
    lib.lathe("vent_sleeve19", [(.0036, 0), (.0066, 0), (.0070, .0008), (.0070, .0442), (.0066, .0450), (.0036, .0450)], origin=(x, y, .2180), axis=(0, 0, 1), seg=32, closed=True, mat="plastic_black", asm=a)
    grommet("vent_grommet18", (x, y, .24995), (0, 0, 1), a, .0110, .0071, .0150, low=.0050)
    # 20: ring, waist, shoulder, bell with a flange [S]
    out = [(.0100, 0), (.0112, -.0012), (.0112, -.0085), (.0098, -.0105), (.0086, -.0130), (.0086, -.0185), (.0100, -.0215), (.0140, -.0245), (.0155, -.0275), (.0160, -.0330), (.0172, -.0740), (.0185, -.0750), (.0185, -.0835), (.0175, -.0850)]
    inn = [(.0150, -.0850), (.0148, -.0740), (.0138, -.0330), (.0125, -.0275), (.0071, -.0235), (.0071, 0)]
    lib.lathe("vent_cap20", out + inn, origin=(x, y, .2440), axis=(0, 0, 1), seg=48, closed=True, mat="rubber", asm=a)
    return a


# ------------------------------------------------------------------------------------------------ 21-31: to the engine compartment
def rear():
    a = Asm("vent_line", "Vapour line to canister", "ancillaries", info={"Hose": "4 x 1.5 mm"}, out=(0, 0, -1))
    L, s = hose("vent_hose21", R21_, R7, .0020, a, RUBBER, (.0130, .0140), .0004, step=.0080, seg=14, rounds=5)
    clamp("vent_clamp25_0", L, s, -.0060, .0040, a, (1, 0, 0), True)
    x, y = C.VENT_PASS
    d = under("shock_cross_member", (x + .0160, y, .7000), (0, 0, -1))
    grommet("vent_grommet23", (x, y, .7000 - d - .0008 if d is not None and d < .08 else .6615), (0, 0, 1), a, .0125, .0036, .0175)
    lib.lathe("vent_pipe_rear", [(.0014, 0), (.0021, 0), (.0021, .0500), (.0014, .0500)], origin=(x, y, .7040), axis=(0, 0, 1), seg=20, closed=True, mat="line_steel", asm=a)
    b = Asm("canister", "Carbon canister", "ancillaries", info={"Purpose": "Stores fuel vapour"}, out=(-.3, 0, 1))
    c = V((2.3950, .4400, .7850))
    Q = oval(.1250, .1650, 72, 2.7)
    P = [(-.0960, .30), (-.0955, .40), (-.0930, .50), (-.0860, .66), (-.0780, .82), (-.0720, .92), (-.0670, .975), (-.0610, 1)]            # dome with the nipples [S]
    bead = lambda y: [(y - .0050, 1), (y - .0036, 1.040), (y + .0036, 1.040), (y + .0050, 1)]                                       # noqa: E731
    P += bead(-.0060) + bead(.0290) + bead(.0830) + [(.0930, 1), (.0948, .97), (.0950, .93)]
    lib.loft("canister_body", [[tuple(c + V((float(u * k), y, float(v * k)))) for u, v in Q] for y, k in P], mat="plastic_black", asm=b, smooth=40)
    for k, (z, r, n) in enumerate(((.8120, NIP[1], 3), (.7860, .0044, 2))):
        q = V((2.3620, .3620, z))
        if k == 0:
            barb("canister_nipple0", q, (0, -1, 0), .0420, r, b, "plastic_black", .0038, n=2, root=.0100)
        else:
            lib.lathe("canister_nipple1", [(.0013, -.0100), (.0045, -.0100), (.0045, .0180), (.0022, .0200), (.0022, .0420), (.0013, .0420)], origin=q, axis=(0, -1, 0), seg=24, closed=True, mat="plastic_black", asm=b)
    # 27 strap with two ears on a tab of the body, 29-31
    t = Asm("canister_strap", "Canister strap", "ancillaries", parent=b, info={"Width": "20 mm"}, out=(1, 0, 0))
    yc, ts, xt = c.y + .0115, .0012, 2.3587
    q = oval(.1254, .1654, 180, 2.7)
    q = np.roll(q, -int(np.argmin(np.hypot(q[:, 0] - (xt + .0030 - c.x), (q[:, 1] + .0755) * 1.0))), axis=0)                       # from the right ear round to the left one
    q = q[(np.abs(q[:, 0] + c.x - xt) > .0028) | (q[:, 1] > 0)]
    g = np.gradient(q, axis=0)
    m = np.stack([g[:, 1], -g[:, 0]], 1) / np.linalg.norm(g, axis=1)[:, None]
    o_, i_ = q + m * ts, q
    ear = lambda x, z: np.array([[x - c.x, z - c.z]])                                             # noqa: E731
    zb = float(q[0, 1]) - .0030
    i_ = np.vstack([ear(xt + .0010, .6880), [[xt + .0010 - c.x, zb]], i_, [[xt - .0010 - c.x, zb]], ear(xt - .0010, .6880)])
    o_ = np.vstack([ear(xt + .0010 + ts, .6880), [[xt + .0010 + ts - c.x, zb - ts * .6]], o_, [[xt - .0010 - ts - c.x, zb - ts * .6]], ear(xt - .0010 - ts, .6880)])
    st = lib.loft("canister_strap", [[(c.x + a_[0], yc - .0100, c.z + a_[1]), (c.x + b_[0], yc - .0100, c.z + b_[1]), (c.x + b_[0], yc + .0100, c.z + b_[1]), (c.x + a_[0], yc + .0100, c.z + a_[1])] for a_, b_ in zip(i_, o_)], mat="zinc", asm=t, smooth=30)
    zs = .6950
    T.safe_cut(st, [lib.cyl("cut_s", (xt - .02, yc, zs), (xt + .02, yc, zs), .0033, seg=24)])
    lib.ring("canister_washer", (xt + .0010 + ts, yc, zs), (xt + .0026 + ts, yc, zs), .0060, .0032, seg=32, mat="zinc", asm=t)
    e = V((xt + .0026 + ts, yc, zs))
    sc = lib.lathe("canister_screw_head", [(0, 0), (.0060, 0), (.0060, .0022), (.0050, .0036), (0, .0040)], origin=e, axis=(1, 0, 0), seg=36, mat="zinc", asm=t)
    T.safe_cut(sc, [lib.box("cut_slot", e.x + .0024, e.x + .0060, yc - .0070, yc + .0070, zs - .0007, zs + .0007)])
    T.thread("canister_screw_thread", e, e - V((.0200, 0, 0)), .0030, t, mat="zinc")
    T.nut("canister_nut", (xt - .0010 - ts, yc, zs), (-1, 0, 0), .0100, t, mat="zinc", h=.0060, bore=.0030, nyloc=True)
    # 24
    h = Asm("canister_hose", "Canister purge hose", "ancillaries", parent=b, info={"Size": "12 x 2.5 mm"}, out=(0, 0, 1))
    L, s = hose("vent_hose24", R24_, .0085, .0060, h, RUBBER, (.0190, .0200), .0008, step=.0060)
    clamp("vent_clamp26_0", L, s, .0100, .0094, h, (0, 0, 1))
    clamp("vent_clamp26_1", L, s, -.0100, .0094, h, (0, 0, 1))
    # 22
    h = Asm("canister_hose_in", "Canister vapour hose", "ancillaries", parent=b, info={"Size": "4 x 1.5 mm"}, out=(0, 0, 1))
    L, s = hose("vent_hose22", R22_, R7, .0020, h, RUBBER, (.0130, .0200), .0004, step=.0050, seg=16)
    clamp("vent_clamp25_1", L, s, .0060, .0040, h, (1, 0, 0), True)
    clamp("vent_clamp25_2", L, s, -.0080, .0040, h, (0, 0, -1), True)


def fixings():
    """What stays on the body: the pipe in the floor between hoses 6 and 7 and the tab for the canister strap [S / E]."""
    a = Asm("vent_fixings", "Vent pipe and canister bracket", "body", info={"Fixing": "Welded to the body"}, out=(0, 0, 1))
    lib.lathe("vent_pipe_floor", [(.0033, -.0330), (.0044, -.0330), (.0047, -.0315), (.0047, -.0300), (.0044, -.0285), (.0044, -.0014), (.0055, -.0010), (.0055, .0010), (.0044, .0014), (.0044, .0285), (.0047, .0300), (.0047, .0315), (.0044, .0330), (.0033, .0330)], origin=PIPE, axis=PIPE_N, seg=28,
              closed=True, mat="paint_inner", asm=a)
    y, x, z = .4515, 2.3587, .6660
    T.pl("canister_tab", [(-.0110, 0), (.0110, 0), (.0110, .0310), (.0080, .0370), (-.0080, .0370), (-.0110, .0310)], (x, y, z), (0, 1, 0), (0, 0, 1), -.0009, .0009, holes=[(0, .0290, .0034)], n=(1, 0, 0), mat="paint_inner", asm=a, bevel=.0003)
    T.pl("canister_tab_foot", lib.rect2d(-.0300, .0009, -.0110, .0110, .0020), (x, y, z), (1, 0, 0), (0, 1, 0), .0001, .0019, n=(0, 0, 1), mat="paint_inner", asm=a, bevel=.0003)


def build():
    fixings()
    box13()
    tank1()
    drain()
    rear()
    print("fuel_vent: ok")
