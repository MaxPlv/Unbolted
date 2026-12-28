"""Porsche 911 SC (1983, USA), engine 930/16: air filter housing, intake pipes, K-Jetronic injection, heater blower.

Catalogue sections 106-00, 107-00, 107-10, 108-10. Places in the engine compartment are triangulated from
photo 198 of BaT-162 and photo 250 of BaT-165 (cameras fitted to the lid opening, the lock and the fan; error about 5..10 mm); the sizes come
from the catalogue's figures (+-20 %) and from the printed data. [P] published, [F] photo, [S] figure, [K] catalogue, [E] estimate.
"""
import math

import numpy as np
from mathutils import Matrix, Vector

from carkit import lib, mats
from . import kit as T
from .engine_case import T_asm, root
from .engine_fan import sheet, resample
from .wheels import text_mesh
from .spec import Z_CRANK as ZC, CYL_X, FILTER_TOP, FUEL_RETURN, VAC34, VAC34_D, VENT_AIR, to_engine

ZP = ZC + .1076                                             # flange of the intake ports
YP = .2440
STUD = .0340                                                # studs of the intake ports, as in engine_head
PIPE, BORE = .0225, .0195                                   # intake pipes OD 45 [K 106-00/10: sleeve ID 45]
DZ = .0080                                                  # throttle body, sensor, distributor and boot stand this much above the heights written below
XSN, YSN = 2.5240, .1420                                    # air flow sensor [F 198 + 250: boot and lines]
XTH, YTH = 2.5240, -.0360                                   # throttle body [F, S]
# cable of the cruise control, from the middle of the throttle body, car frame of the engine: the fork that holds it, its direction there, its end on the lever and the two screws of the lever [S 907-00, F 207]
CR_TAB, CR_N, CR_HOOK, CR_ARM = (.0234, -.0790, .7958), (.8763, 0, .4818), (-.0090, -.0790, .7780), ((-.0025, .0140), (-.0050, .0275))
# tee 39 of the cruise control in the 9 mm hose between throttle body and vacuum limiter: middle, nipple to the throttle body, thin nipple to the servo [E: the only hose of that bore]
CR_TEE, CR_TEE_N, CR_TEE_A = (2.4580, -.1480, .7160), (-.18, .93, .32), (-.05, -.35, .935)
XFD, YFD = 2.5200, .2760                                    # fuel distributor [F 198 + 250]
ZFL = .7150                                                 # flange of the sensor on the housing, + DZ
FB, FT = Vector((2.8223, 0, .7291)), Vector((2.6564, 0, .8068))      # lower rear and upper front edge of the filter frame [F 198 + 250, fit of the lid's outline]
SL = (FT - FB).normalized()
FL = (FT - FB).length
FN = Vector((-SL.z * -1, 0, -SL.x)).normalized()            # out of the frame: to the rear and up
Y0, Y1 = -.0720, .3290                                      # frame W 401 [S]; filter 396 x 180 [P]
STUB = {1: (2.6900, .6880), 2: (2.6340, .6480), 3: (2.5700, .6500), 4: (2.6900, .6680), 5: (2.6300, .6410), 6: (2.5680, .6410)}
CYL = {1: ("L", 0), 2: ("L", 1), 3: ("L", 2), 4: ("R", 0), 5: ("R", 1), 6: ("R", 2)}
PATHS = {1: ((2.7780, .2440, .6060), (2.7730, .2370, .6420), (2.7540, .2070, .6670), (2.7180, .1690, .6820), (2.6950, .1480, .6875), (2.6903, .1330, .6880)),
         2: ((2.6600, .2440, .6060), (2.6585, .2350, .6440), (2.6500, .2050, .6670), (2.6390, .1680, .6570), (2.6345, .1420, .6480)),
         3: ((2.5420, .2440, .6000), (2.5425, .2370, .6260), (2.5470, .2070, .6470), (2.5590, .1720, .6500), (2.5685, .1470, .6500), (2.5700, .1330, .6500)),
         4: ((2.8370, .2440, .5800), (2.8300, .2370, .6090), (2.8060, .2130, .6290), (2.7700, .1850, .6430), (2.7290, .1640, .6570), (2.6970, .1490, .6665), (2.6905, .1330, .6680)),
         5: ((2.7190, .2440, .6000), (2.7120, .2370, .6320), (2.6880, .2080, .6570), (2.6440, .1660, .6470), (2.6310, .1430, .6410)),
         6: ((2.6010, .2440, .5900), (2.5990, .2360, .6170), (2.5900, .2060, .6400), (2.5720, .1650, .6420), (2.5680, .1430, .6410))}
INJ = Vector((0, .42, .91)).normalized()                    # axis of the injectors, up and outwards


def fp(u, y, h=0.0):
    """Point of the filter frame: u up along the frame from its lower edge, h out of it."""
    p = FB + SL * u + FN * h
    return Vector((p.x, y, p.z))


def hull(P):
    P = sorted(set((round(x, 6), round(y, 6)) for x, y in P))
    def half(Q):
        o = []
        for p in Q:
            while len(o) > 1 and (o[-1][0] - o[-2][0]) * (p[1] - o[-2][1]) - (o[-1][1] - o[-2][1]) * (p[0] - o[-2][0]) <= 0:
                o.pop()
            o.append(p)
        return o
    a, b = half(P), half(P[::-1])
    return a[:-1] + b[:-1]


def lobes(rc, rl, L, n=28):
    """Flange with two studs at +-L on the first axis."""
    return hull(lib.circle2d(0, 0, rc, n) + lib.circle2d(-L, 0, rl, n) + lib.circle2d(L, 0, rl, n))


def lbox(name, O, ex, ey, x, y, z, **kw):
    """Box in its own axes."""
    kw.setdefault("bevel", .0006)
    return T.pl(name, [(x[0], y[0]), (x[1], y[0]), (x[1], y[1]), (x[0], y[1])], O, ex, ey, z[0], z[1], **kw)


def worm(name, c, axis, r, asm, to=(0, 0, 1), w=.0090, mat="zinc"):
    """Hose clamp with a worm screw; the housing stands towards `to`."""
    c, a = Vector(c), Vector(axis).normalized()
    u, v, _ = T.basis(a, to)
    lib.ring(name, c - a * w / 2, c + a * w / 2, r + .0009, r, seg=48, mat=mat, asm=asm)
    o = c + v * (r + .0010)
    lbox(name + "_box", o, a, u, (-w * .62, w * .62), (-.0050, .0050), (0, .0062), n=v, mat=mat, asm=asm)
    q = o + v * .0036
    lib.cyl(name + "_screw", q - u * .0075, q + u * .0080, .0026, seg=14, mat=mat, asm=asm)
    T.bolt(name + "_head", q + u * .0080, u, .0070, asm, mat=mat, h=.0038)


def ear_clip(name, c, axis, r, asm, to=(0, 0, 1), w=.0070):
    """Small one-piece clamp on thin hoses."""
    c, a = Vector(c), Vector(axis).normalized()
    u, v, _ = T.basis(a, to)
    lib.ring(name, c - a * w / 2, c + a * w / 2, r + .0008, r, seg=32, mat="zinc", asm=asm)
    lbox(name + "_ear", c + v * (r + .0006), a, u, (-w / 2, w / 2), (-.0022, .0022), (0, .0040), n=v, mat="zinc", asm=asm, bevel=.0008)


def comb(name, c, ex, ez, asm):
    """930 110 361 00 (106-00/39, 107-10/62B): plastic comb for the lines, two narrow grooves and a wide one [S]; its screw, washer and captive nut.
    c - middle of the rear face, ex - along the comb, ez - away from the bracket."""
    c, ex, ez = Vector(c), Vector(ex).normalized(), Vector(ez).normalized()
    ey, D, H = ez.cross(ex), .0090, .0063
    pts = [(-.0150, 0), (-.0150, D)]
    for g, r in ((-.0115, .0024), (-.0060, .0024), (.0092, .0041)):
        a = math.acos(.78)
        pts += [(g - r * .78, D)] + [(g + r * math.cos(q), H + r * math.sin(q)) for q in np.linspace(math.pi - a, 2 * math.pi + a, 15)] + [(g + r * .78, D)]
    ob = T.pl(name, pts + [(.0150, D), (.0150, 0)], c, ex, ez, -.0060, .0060, n=ey, mat="clip_yellow", asm=asm, bevel=.0003)
    T.safe_cut(ob, [lib.cyl("cut_comb", c - ez * .002, c + ez * (D + .002), .0022, seg=20)])
    lib.ring(name + "_washer", c + ez * D, c + ez * (D + .0008), .0040, .0022, seg=24, mat="zinc", asm=asm)
    p = c + ez * (D + .0008)
    hd = lib.lathe(name + "_screw", [(0, -.0150), (.0020, -.0150), (.0020, 0), (.0036, 0), (.0036, .0009), (.0028, .0020), (0, .0026)], origin=p, axis=ez, seg=24, mat="zinc", asm=asm)
    T.safe_cut(hd, [lbox("cut_slot", p + ez * .0016, ex, ey, (-.0050, .0050), (-.0004, .0004), (0, .0030), n=ez)])
    T.nut(name + "_nut", c - ez * .0015, -ez, .007, asm, h=.0032, bore=.0021)


def hose(name, P, r, asm, mat="rubber", seg=16, k=9):
    return lib.tube(name, T.smooth_path(P, k), r, seg=seg, mat=mat, asm=asm, smooth=70)


def flex(name, P, r, asm, mat, pitch=.0050, depth=.0020, seg=32):
    """Corrugated hose through the points."""
    Q = resample(np.array(T.smooth_path(P, 14)), 400)
    L = float(np.linalg.norm(Q[1:] - Q[:-1], axis=1).sum())
    n = max(int(L / pitch), 4) * 4 + 1
    Q = resample(Q, n)
    f = (0, .75, 1, .75)
    return lib.tube(name, [tuple(q) for q in Q], [r - depth * f[i % 4] for i in range(n)], seg=seg, mat=mat, asm=asm, smooth=75)


def steel(name, P, r, asm, mat="steel_brushed", fil=.012, seg=10):
    """Bent metal line."""
    return lib.tube(name, P, r, seg=seg, fillet=fil, fillet_n=5, mat=mat, asm=asm, smooth=70)


def stub(name, a, b, r, ri, mat, asm, deep=.011):
    """Round nipple from a to b with a bore in its free end b."""
    a, b = Vector(a), Vector(b)
    n = (b - a).length
    return lib.lathe(name, [(0, 0), (r, 0), (r, n), (ri, n), (ri, n - deep), (0, n - deep)], origin=a, axis=(b - a).normalized(), seg=20, mat=mat, asm=asm)


def injector_axis(k):
    """Point on the boss' upper face and the axis of the injector of cylinder k."""
    sd, i = CYL[k]
    s = -1 if sd == "L" else 1
    d = Vector((0, INJ.y * s, INJ.z))
    return Vector((CYL_X[sd][i], s * (YP + .0405), ZP + .0660)), d


# ------------------------------------------------------------------------------------------------ 106-00 pipes
def pipes(e):
    for k in range(1, 7):
        sd, i = CYL[k]
        s, x = (-1 if sd == "L" else 1), CYL_X[sd][i]
        a = T_asm(f"intake_pipe_{k}", f"Intake pipe, cylinder {k}", e, {"Material": "cast aluminium", "Outer diameter": "45 mm"}, (0, s * .5, 1))
        T.pl(f"ip{k}_gasket", lobes(.0318, .0100, STUD), (x, s * YP, ZP), (1, 0, 0), (0, 1, 0), 0, .0008, holes=[(0, 0, .0200), (-STUD, 0, .0043), (STUD, 0, .0043)], mat="gasket", asm=a, bevel=0)
        z0 = ZP + .0008
        P = [T.pl("ip_fl", lobes(.0310, .0095, STUD), (x, s * YP, z0), (1, 0, 0), (0, 1, 0), 0, .0090, bevel=0)]
        xs, zs = STUB[k]
        mid = [T.Y3(p, s) for p in PATHS[k]]
        ln = [(x, s * YP, z0 + .0010), (x, s * YP, z0 + .0300)] + mid + [(xs, s * .1120, zs)]
        cl = T.smooth_path(ln, 7)
        P.append(lib.tube("ip_t", cl, PIPE, seg=36))
        t, d = injector_axis(k)
        P.append(lib.cyl("ip_boss", t - d * .0600, t, .0150, seg=30))
        P.append(lib.cyl("ip_boss2", t - d * .0060, t, .0165, seg=30))
        P.append(T.spine("ip_web", [(Vector((x, s * (YP + .020), z0 + .006)), .0060, .0100), (Vector((x, s * (YP + .028), z0 + .040)), .0045, .0120)], n=4, k=16, up=(0, s, 0)))
        lug = None
        if k == 1:                                          # bosses for the vacuum connections [S]
            P.append(lib.cyl("ip_b1", (x, s * (YP + .015), z0 + .0780), (x + .0010, s * (YP + .0300), z0 + .0790), .0080, seg=20))
            P.append(lib.cyl("ip_b2", (x + .015, s * (YP + .005), z0 + .0250), (x + .0320, s * (YP + .0100), z0 + .0250), .0080, seg=20))
        if k in (2, 3):                                     # seats of the blower's bracket with the studs 3A
            lug = Vector((x + (-.0080 if k == 2 else .0030), s * (YP + .0220), .6620))
            P.append(lib.cyl("ip_lug", lug - Vector((0, 0, .0090)), lug, .0100, seg=22))
            P.append(T.spine("ip_lugw", [(lug - Vector((0, 0, .0060)), .0080, .0050), (Vector((x, s * (YP - .002), .6400)), .0100, .0100)], n=4, k=16))
        if k == 2:
            P.append(T.pl("ip_lug2", hull(lib.circle2d(.0400, .0300, .0080, 16) + [(-.0300, 0), (.0100, .0050), (.0300, -.0050)]), (x, s * YP, z0), (1, 0, 0), (0, -s, 0), .0010, .0070, bevel=0))
        if k in (4, 5):                                     # eye for the strut of the housing [S]
            q = Vector((x - .0360, s * (YP - .0080), .5920)) if k == 4 else Vector((x + .0300, s * (YP - .0250), .6040))
            P.append(lib.cyl("ip_eye", q - Vector((.0030, 0, 0)), q + Vector((.0030, 0, 0)), .0095, seg=20) if k == 4 else lib.cyl("ip_eye", q - Vector((0, .0030, 0)), q + Vector((0, .0030, 0)), .0095, seg=20))
            P.append(T.spine("ip_eyew", [(q, .0045 if k == 5 else .0030, .0070), (Vector((x, s * YP, q.z)), .0045, .0100)], n=4, k=16))
        bore = lib.tube("cut_ip", [(x, s * YP, ZP - .0100)] + cl[2:-1] + [(xs, s * .1000, zs)], BORE, seg=36)
        jb = lib.lathe("cut_ij", [(0, -.0660), (.0062, -.0660), (.0062, -.0400), (.0108, -.0360), (.0108, .0100), (0, .0100)], origin=t, axis=d, seg=28)
        st = [lib.cyl(f"cut_is{q}", (x + q * STUD, s * YP, ZP - .01), (x + q * STUD, s * YP, ZP + .03), .0045, seg=16) for q in (-1, 1)]
        nt = [lib.cyl(f"cut_iw{q}", (x + q * STUD, s * YP, z0 + .0088), (x + q * STUD, s * YP, z0 + .0400), .0098, seg=22) for q in (-1, 1)]
        T.cast(f"ip{k}_body", P, a, "arm_cast", voxel=.0013, it=6, cut=[bore, jb, *st, *nt])
        for q in (-1, 1):                                   # 8 lock nuts M8 with washers 12 on the head's studs
            T.nut(f"ip{k}_nut{q}", (x + q * STUD, s * YP, z0 + .0088), (0, 0, 1), .013, a, h=.0065, bore=.0041, washer=.0083, nyloc=True)
        if lug is not None:
            T.thread(f"ip{k}_stud3A", lug - Vector((0, 0, .0040)), lug + Vector((0, 0, .0190)), .0039, a)
        b = T_asm(f"intake_sleeve_{k}", f"Rubber sleeve, cylinder {k}", a, {"Size": "45 x 58 mm"}, (0, s, 0))
        lib.ring(f"is{k}_body", (xs, s * .0800, zs), (xs, s * .1380, zs), .0255, .0226, seg=48, mat="rubber", asm=b)
        lib.ring(f"is{k}_bead", (xs, s * .1060, zs), (xs, s * .1120, zs), .0268, .0250, seg=48, mat="rubber", asm=b)
        to = {1: (.4, 0, 1), 2: (-.1, 0, 1), 3: (-1, 0, .6), 4: (-.5, 0, -.85), 5: (0, 0, -1), 6: (-1, 0, -.4)}[k]
        for j, y in enumerate((.0870, .1300)):
            worm(f"is{k}_clamp{j}", (xs, s * y, zs), (0, s, 0), .0256, b, to=to)
    # 38 bracket and 39 clip for the lines on stud 3A
    b = lib.ASSEMBLIES[[q.key for q in lib.ASSEMBLIES].index("intake_pipe_3")]
    c = T_asm("line_bracket", "Bracket of the injection lines", b, None, (0, -1, 0))
    o = Vector((2.5450, -.2660, .6620))
    T.pl("lb_foot", lib.rect2d(-.0130, .0130, -.0400, .0100, .004), o + Vector((0, 0, .0002)), (1, 0, 0), (0, 1, 0), 0, .0015, holes=[(0, 0, .0043)], mat="zinc_yellow", asm=c)
    T.pl("lb_arm", lib.rect2d(-.0130, .0130, 0, .0360, .004), o + Vector((0, -.0400, .0002)), (1, 0, 0), (0, 0, 1), 0, .0015, holes=[(0, .0250, .0022)], n=(0, -1, 0), mat="zinc_yellow", asm=c)
    comb("lb_39", o + Vector((0, -.0415, .0252)), (-1, 0, 0), (0, -1, 0), c)


# ---------------------------------------------------------------------------------------------- 106-00 housing
def housing(e):
    a = T_asm("air_filter_housing", "Air filter housing", e, {"Material": "black plastic"}, (0, 0, 1))
    M = "plastic_black"
    lift = FN * .0110
    prof = [(2.6574, .8043), (2.6460, .7910), (2.6240, .7270), (2.6020, .6890), (2.6200, .6865), (2.8100, .7170), (2.8213, .7271)]
    inn = [(2.6594 + lift.x, .8028 + lift.z), (2.6594, .8028), (2.6490, .7895), (2.6267, .7265), (2.6055, .6918), (2.6200, .6892), (2.8090, .7197), (2.8178, .7276), (2.8178 + lift.x, .7276 + lift.z)]
    tray = lib.prism("afh_tray", prof, "XZ", Y0 + .0040, Y1 - .0040, mat=M, asm=a, bevel=.0015)
    win = lib.box("cut_w", 2.5950, 2.6400, .0820, .3240, .6935, .7125)
    T.safe_cut(tray, [lib.prism("cut_tray", inn, "XZ", Y0 + .0065, Y1 - .0065, bevel=0), win, lib.cyl("cut_9A", (2.6980, Y1 - .0100, .7280), (2.6980, Y1 + .0100, .7280), .0130, seg=28),
                      lib.cyl("cut_19", (2.6660, Y1 - .0100, .7720), (2.6660, Y1 + .0100, .7720), .0068, seg=24),
                      lib.cyl("cut_28", (2.6780, Y0 - .0100, .7420), (2.6780, Y0 + .0200, .7420), .0070, seg=20)], keep=.03)
    # moulded nipple for the hose of the carbon canister 201-15/24, a car for the USA has it [F BaT-162: the hose starts at the left end, place E]
    lib.lathe("afh_vent", [(.0042, -.0015), (.0060, -.0015), (.0060, .0170), (.0064, .0182), (.0064, .0198), (.0056, .0220), (.0042, .0220)], origin=to_engine(VENT_AIR), axis=(0, -1, 0), seg=28, closed=True, mat=M, asm=a)
    fr = lambda q: [(y, u) for y, u in q]                                                                 # noqa: E731
    T.pl("afh_frame", fr(lib.rect2d(Y0, Y1, 0, FL, .0060)), FB, (0, 1, 0), SL, -.0055, 0, holes=[lib.rect2d(Y0 + .0075, Y1 - .0075, .0070, FL - .0070, .0060)], n=FN, mat=M, asm=a, bevel=.0008)
    T.pl("afh_lip", fr(lib.rect2d(Y0 + .0005, Y1 - .0005, .0005, FL - .0005, .0060)), FB, (0, 1, 0), SL, -.0005, .0040, holes=[lib.rect2d(Y0 + .0030, Y1 - .0030, .0030, FL - .0030, .0050)], n=FN, mat=M, asm=a, bevel=.0005)
    # chamber under the air flow sensor
    zf, xf = ZFL + DZ, XSN - .0610
    ch = lib.prism("afh_chamber", [(xf, zf), (xf + .0040, .6760), (2.6005, .6760), (2.6035, .6900), (2.6190, zf)], "XZ", .0790, .3450, mat=M, asm=a, bevel=.0020)
    T.safe_cut(ch, [lib.prism("cut_ch", [(xf + .0060, zf + .0090), (xf + .0075, .6790), (2.5980, .6790), (2.6000, .6935), (2.6300, .6935), (2.6300, .7120), (XSN + .0540, .7120), (XSN + .0540, zf + .0090)], "XZ", .0850, .3390, bevel=0)], keep=.05)
    # plenum with the seat of the throttle body and six stubs
    pr = [(2.4750, .6970), (2.4750, .6420), (2.4940, .6240), (2.6680, .6240), (2.7090, .6660), (2.7110, .6830), (2.7000, .6880), (2.6100, .6880), (2.5900, .6970)]
    pl = lib.prism("afh_plenum", pr, "XZ", Y0, .0740, mat=M, asm=a, bevel=.0050)
    T.safe_cut(pl, [lib.cyl("cut_th", (XTH, YTH, .6500), (XTH, YTH, .7100), .0320, seg=48)] +
               [lib.cyl("cut_33", (2.5200, Y0 - .01, .6720), (2.5200, Y0 + .02, .6720), .0060, seg=24)] +
               [lib.cyl(f"cut_st{k}", (q[0], (-1 if k < 4 else 1) * .0600, q[1]), (q[0], (-1 if k < 4 else 1) * .0800, q[1]), BORE, seg=36) for k, q in STUB.items()])
    lib.box("afh_seat", XTH - .0480, XTH + .0480, YTH - .0480 + .0120, YTH + .0480, .6900, .6980, mat=M, asm=a, bevel=.0030)
    T.safe_cut(lib.bpy.data.objects["afh_seat"], [lib.cyl("cut_th2", (XTH, YTH, .6700), (XTH, YTH, .7100), .0320, seg=48)])
    for k, (x, z) in STUB.items():
        s = -1 if k < 4 else 1
        y = .0700 if k < 4 else .0720
        lib.ring(f"afh_stub{k}", (x, s * y, z), (x, s * .1070, z), PIPE, BORE, seg=40, mat=M, asm=a)
        lib.ring(f"afh_stubr{k}", (x, s * y, z), (x, s * .0790, z), PIPE + .0030, PIPE - .0005, seg=40, mat=M, asm=a)
    for k, y in enumerate((-.0400, .0050, .0500)):          # ribs outside
        T.pl(f"afh_rib{k}", [(2.4960, .6240), (2.6680, .6240), (2.7000, .6570), (2.7000, .6534), (2.6690, .6215), (2.4960, .6215)], (0, y, 0), (1, 0, 0), (0, 0, 1), -.0010, .0010, mat=M, asm=a, bevel=0)
    for k, y in enumerate((.1150, .1700, .2250, .2800)):
        T.pl(f"afh_cr{k}", [(xf + .0025, .6900), (xf + .0005, zf - .0010), (xf - .0090, zf - .0010)], (0, y, 0), (1, 0, 0), (0, 0, 1), -.0010, .0010, mat=M, asm=a, bevel=0)
    for k, y in enumerate((-.0200, .0800, .1400, .2000, .2700)):                                         # ribs inside the filter chamber
        T.pl(f"afh_ir{k}", [(2.6250, .6885), (2.7600, .7110), (2.6400, .7160)], (0, y, 0), (1, 0, 0), (0, 0, 1), -.0008, .0008, mat=M, asm=a, bevel=0)
    # feet for the rubber buffers 20
    for k, y in enumerate((.1250, .2000)):
        lbox(f"afh_foot{k}", (2.7640, y, .6985), (0, 1, 0), (0, 0, 1), (-.0110, .0110), (-.0240, .0150), (-.0035, .0035), n=(1, 0, 0), mat=M, asm=a, bevel=.0020)
    lib.lathe("afh_stub19", [(.0068, 0), (.0120, 0), (.0092, .0020), (.0090, .0040), (.0090, .0230), (.0095, .0245), (.0095, .0260), (.0088, .0285), (.0068, .0285)], origin=(2.6660, Y1 - .0045, .7720), axis=(0, 1, 0), seg=32, closed=True, mat=M, asm=a)      # hose 104-00/19 [F 256]
    # 9A, 28 stoppers, 31 screw plug
    b = T_asm("housing_stoppers", "Stoppers of the filter housing", a, None, (0, 1, 0))
    lib.lathe("st9A", [(0, -.0080), (.0105, -.0080), (.0130, 0), (.0125, .0040), (.0165, .0040), (.0165, .0120), (.0120, .0150), (0, .0130)], origin=(2.6980, Y1 - .0070, .7280), axis=(0, 1, 0), seg=36, mat="rubber", asm=b)
    lib.lathe("st28", [(0, -.0040), (.0068, -.0040), (.0068, .0040), (.0110, .0040), (.0110, .0100), (.0090, .0120), (.0090, .0240), (.0100, .0260), (.0085, .0290), (0, .0290)], origin=(2.6780, Y0 + .0040, .7420), axis=(0, -1, 0), seg=32, mat="rubber", asm=b)
    lib.ring("st32", (2.4750, -.0480, .6640), (2.4735, -.0480, .6640), .0105, .0072, seg=30, mat="copper", asm=b)
    T.bolt("st31", (2.4735, -.0480, .6640), (-1, 0, 0), .017, b, h=.0080)
    # 18, 19 struts with the buffers 20
    c = T_asm("housing_struts", "Struts of the filter housing", a, None, (0, 0, -1))
    ends = ((.2000, (2.8011, .2360, .5920), "18"), (.1250, (2.7490, .2190, .6040), "19"))
    for k, (y, q, nm) in enumerate(ends):
        o = Vector((2.7675, y, .6830))
        T.nut(f"hs{k}_n0", o - Vector((.0070, 0, 0)), (-1, 0, 0), .013, c, h=.0065, bore=.0041, washer=.0083)
        lib.lathe(f"hs{k}_buffer", [(0, 0), (.0190, 0), (.0195, .0020), (.0180, .0070), (.0180, .0150), (.0195, .0200), (.0190, .0220), (0, .0220)], origin=o, axis=(1, 0, 0), seg=36, mat="rubber", asm=c)
        lib.cyl(f"hs{k}_stud", o - Vector((.0170, 0, 0)), o + Vector((.0330, 0, 0)), .0039, seg=16, mat="zinc", asm=c)
        p0, p1 = o + Vector((.0220, 0, 0)), Vector(q)
        if nm == "18":
            line = [p0 + Vector((.0010, 0, .0080)), p0 + Vector((.0010, 0, 0)), p1 + Vector((.0050, 0, 0)), p1 + Vector((.0050, .0015, -.0080))]
            T.spine("hs_18", [(p, .0090, .0014) for p in line], n=8, k=20, up=(1, 0, 0), mat="zinc_yellow", asm=c)
            T.bolt("hs_25", p1 + Vector((.0066, 0, 0)), (1, 0, 0), .013, c, h=.0053, washer=.0080, shank=.0039, L=.0150)
        else:
            line = [p0 + Vector((.0010, -.0010, .0080)), p0 + Vector((.0010, 0, 0)), p0 + Vector((-.0020, .0300, -.0250)), p1 + Vector((.0080, -.0120, .0200)), p1 + Vector((.0020, -.0050, 0)), p1 + Vector((-.0060, -.0050, -.0020))]
            T.spine("hs_19", [(p, .0090, .0014) for p in line], n=8, k=20, up=(1, 0, 0), mat="zinc_yellow", asm=c)
            T.bolt("hs_19b", p1 + Vector((0, -.0066, 0)), (0, -1, 0), .013, c, h=.0053, washer=.0080, shank=.0039, L=.0130)
        T.nut(f"hs{k}_n1", o + Vector((.0246, 0, 0)), (1, 0, 0), .013, c, h=.0065, bore=.0041, washer=.0083)
    return a


def dome(y, f=1.0, m=0.0, off=0.0, k=56):
    """Section of the lid: f shrinks it, m = 0 half-round body .. 1 round neck (m = None: from y), off moves the wall inwards."""
    c0, c1 = fp(FL / 2, y, .0303), Vector((2.6720, y, .7690))
    ex, ey = SL, FN
    A, B = (.0903 * f - off), (.0367 * f - off)
    r = .0500 - off
    out = []
    for (p, q), (g, h) in zip(T.rounded(A, B, 2.6, k), T.rounded(r, r, 2, k)):
        w = m
        if m is None:                                       # the upper side narrows earlier than the edge over the filter frame [F 198]
            a = -.0660 + .0460 * min(1, max(0, (q / .036 + 1) / 2 + p / .3))
            t = min(1, max(0, (a - y) / (a + .1720)))
            w = t * t * (3 - 2 * t)
        P0, P1 = c0 + ex * p + ey * q, c1 + ex * g + ey * h
        out.append(tuple(P0.lerp(P1, w)))
    return out


def lid(e):
    M = "plastic_black"
    a = T_asm("air_filter_lid", "Air filter lid", e, {"Material": "black plastic"}, (.6, 0, .8))
    st = [(.3340, .72, 0), (.3325, .86, 0), (.3280, .945, 0), (.3180, .985, 0), (.3020, 1, 0), (.1600, 1, 0), (.0500, 1, 0), (-.0100, 1, None)] + [(-.0100 - .1620 * t, 1, None) for t in np.linspace(.05, 1, 18)] + [(-.1860, 1, 1), (-.2020, 1, 1)]
    ob = lib.loft("afl_body", [dome(y, f, m) for y, f, m in st], mat=M, asm=a, smooth=45)
    cut = lib.loft("cut_lid", [dome(y - (.0030 if j == 0 else 0), f * .985, m, .0025) for j, (y, f, m) in enumerate(st[:-1])] + [dome(-.2200, 1, 1, .0025)])
    low = T.pl("cut_lid2", lib.rect2d(Y0 + .0110, Y1 - .0130, .0110, FL - .0110, .0100), FB, (0, 1, 0), SL, -.0200, .0300, n=FN, bevel=0)
    T.safe_cut(ob, [cut, low], keep=.02)
    T.pl("afl_flange", lib.rect2d(Y0 - .0030, Y1 + .0030, -.0030, FL + .0030, .0080), FB, (0, 1, 0), SL, .0045, .0105, holes=[lib.rect2d(Y0 + .0110, Y1 - .0130, .0110, FL - .0110, .0060)], n=FN, mat=M, asm=a, bevel=.0010)
    T.pl("afl_skirt", lib.rect2d(Y0 - .0030, Y1 + .0030, -.0030, FL + .0030, .0080), FB, (0, 1, 0), SL, -.0040, .0048, holes=[lib.rect2d(Y0 - .0008, Y1 + .0008, -.0008, FL + .0008, .0070)], n=FN, mat=M, asm=a, bevel=.0005)
    q = dome(-.2020, 1, 1)
    c = sum((Vector(p) for p in q), Vector()) / len(q)
    lib.lathe("afl_mouth", [(.0478, 0), (.0520, 0), (.0530, .0015), (.0530, .0045), (.0515, .0060), (.0478, .0060)], origin=c + Vector((0, .0050, 0)), axis=(0, -1, 0), seg=56, closed=True, mat=M, asm=a)
    # the upper half overlaps the lower one in a step along the whole lid [F 198; F BaT-165 no. 257, 262]
    def on(y, i, o):                                                                                      # noqa: E306
        q = dome(y, 1, None)
        k = int(i)
        n = (Vector(q[k + 1]) - Vector(q[k])).cross(Vector((0, 1, 0))).normalized()
        n = n if n.dot(Vector(q[k]) - fp(FL / 2, y, .0303)) > 0 else -n
        return Vector(q[k]).lerp(Vector(q[k + 1]), i - k) + n * o
    ys = np.linspace(.3040, -.1900, 46)
    sheet("afl_seam", [[tuple(on(y, i, o)) for i, o in ((14.50, -.0002), (14.62, .0009), (14.76, .0011), (14.84, .0002))] for y in ys], .0004, M, a, up=(.5, 0, .8))
    stickers(a, on)
    # 15 straps with buckles on the supports 16
    b = T_asm("lid_straps", "Rubber straps of the lid", a, None, (1, 0, .3))
    for k, y in enumerate((.0560, .2260)):
        prof = [Vector(p) for p in dome(y)]
        ring = [p for p in prof if (p - fp(0, y)).dot(FN) > .0135]
        ring.sort(key=lambda p: math.atan2((p - fp(FL / 2, y, .02)).dot(FN), (p - fp(FL / 2, y, .02)).dot(SL)))
        ln = [fp(FL + .0080, y, -.0120), fp(FL + .0060, y, .0110)] + ring + [fp(-.0060, y, .0110), fp(-.0080, y, -.0120)]
        cen = fp(FL / 2, y, .02)
        ln = [p + (p - cen).normalized() * .0008 for p in ln]
        G = [[(p.x, y + w, p.z) for w in (-.0090, 0, .0090)] for p in ln]
        sheet(f"ls{k}_strap", G, .0012, "rubber", b, up=None)
        for nm, u, sg in (("t", FL + .0090, 1), ("b", -.0090, -1)):
            o = fp(u, y, -.0120)
            T.pl(f"ls{k}_loop{nm}", lib.rect2d(-.0130, .0130, -.0060, .0060, .0030), o, (0, 1, 0), FN, 0, .0022, holes=[lib.rect2d(-.0095, .0095, -.0028, .0028, .0010)], n=SL * sg, mat="rubber", asm=b)
        s = fp(FL + .0030, y, -.0060)
        lbox(f"ls{k}_16", s, (0, 1, 0), FN, (-.0085, .0085), (-.0180, .0010), (-.0010, .0006), n=SL, mat="zinc_yellow", asm=b, bevel=.0004)
        lib.tube(f"ls{k}_hook", [s + Vector((0, q * .0060, 0)) + SL * z + FN * h for q, z, h in ((-1, .0004, -.0140), (-1, .0080, -.0120), (1, .0080, -.0120), (1, .0004, -.0140))], .0011, seg=8, fillet=.002, mat="zinc_yellow", asm=b)
        T.bolt(f"ls{k}_17", s + SL * .0006 + FN * -.0060, SL, .0060, b, h=.0022, shank=.0018, L=.0060)
    return a


def stickers(a, on):
    """Yellow labels on the upper half of the lid, down to the seam: filling of the air conditioning [F 198], factory filling [F BaT-165 no. 262]."""
    L = {"ac": ((-.0690, .0286), (10.5, 14.35), "label_ink", ((.0066, "CHARGE LEVEL  39 OZ", .62, 0), (.0034, "R 12", .47, 0), (.0030, "CAUTION", .33, 0), (.0026, "SYSTEM TO BE SERVICED BY QUALIFIED PERSONNEL", .17, 0), (.0028, "AIR CONDITIONING", .82, 0))),
         "fill": ((.0850, .2105), (8.5, 14.35), "label_red", ((.0066, "Werkf\u00fcllung / Factory Fill", .66, -.0190), (.0066, "Shell Kraftstoffe und Shell Schmierstoffe", .44, 0), (.0066, "Shell Fuels and Shell Lubricants", .27, -.0110), (.0046, "930.006.543.00", .09, .0450)))}
    for nm, ((y0, y1), (i0, i1), ink, rows) in L.items():
        g = (y1 - y0) / {"ac": .1010, "fill": .1440}[nm]     # the printing was drawn for a larger label
        q = [on((y0 + y1) / 2, i, 0) for i in np.linspace(i0, i1, 12)]
        H, W = sum((q[k + 1] - q[k]).length for k in range(11)), y1 - y0
        G = [[tuple(on(y, i, .0005)) for i in np.linspace(i0, i1, 34)] for y in np.linspace(y0, y1, 40)]
        sheet(f"afl_label_{nm}", G, .0003, "label_yellow", a, up=(.5, 0, .8))
        v, f = [], []
        def put(V, F, y, h):                                # printing laid on the curved lid: x along the car's width, z up the label     # noqa: E306
            n = len(v)
            for x, z, w in V:
                v.append(on(y + x, i1 + (i0 - i1) * (h + z / H), .00115 + (.00010 if w > 0 else -.00010)))             # noqa: B023
            f.extend(tuple(k + n for k in t) for t in F)                                                  # noqa: B023
        for size, body, h, dy in rows:
            put(*text_mesh(body, size * g), (y0 + y1) / 2 + dy * g, h)
        def bar(x0, x1, z0, z1, n=14):                                                                    # noqa: E306
            V = []
            if z1 - z0 > x1 - x0:
                for k in range(n + 1):
                    z = z0 + (z1 - z0) * k / n
                    V += [(x0, z, 1), (x1, z, 1)]
                return V, [(2 * k, 2 * k + 1, 2 * k + 3, 2 * k + 2) for k in range(n)]
            for k in range(n + 1):
                x = x0 + (x1 - x0) * k / n
                V += [(x, z0, 1), (x, z1, 1)]
            return V, [(2 * k, 2 * k + 2, 2 * k + 3, 2 * k + 1) for k in range(n)]
        if nm == "fill":
            b, w = .0022, .0005
            for q in ((-W / 2 + b, W / 2 - b, b, b + w), (-W / 2 + b, W / 2 - b, H - b - w, H - b), (-W / 2 + b, -W / 2 + b + w, b, H - b), (W / 2 - b - w, W / 2 - b, b, H - b),
                      *[tuple(t * g for t in q_) for q_ in ((.0265, .0640, .0036, .0040), (.0265, .0640, .0100, .0104), (.0265, .0269, .0036, .0104), (.0636, .0640, .0036, .0104))]):
                put(*bar(*q), (y0 + y1) / 2, 0)
            # scallop: outline and ribs
            c, R0 = (.0380 * g, H * .60), .0100 * g
            arc = [(c[0] + R0 * math.cos(t), c[1] + .0036 + R0 * .92 * math.sin(t)) for t in np.linspace(-.55, math.pi + .55, 26)]
            arc = [(c[0] + .0042, c[1] - .0042)] + arc + [(c[0] - .0042, c[1] - .0042)]
            V = []
            m = (c[0], c[1] + .0010)
            for x, z in arc:
                V += [(x, z, 1), (m[0] + (x - m[0]) * .84, m[1] + (z - m[1]) * .84, 1)]
            F = [(2 * k, 2 * k + 1, 2 * k + 3, 2 * k + 2) for k in range(len(arc) - 1)] + [(2 * len(arc) - 2, 2 * len(arc) - 1, 1, 0)]
            put(V, F, (y0 + y1) / 2, 0)
            for t in np.linspace(-.95, .95, 7):
                d = Vector((math.sin(t), math.cos(t)))
                n = Vector((d.y, -d.x)) * .00022
                p0, p1 = Vector((c[0], c[1] - .0030)) + d * .0028, Vector((c[0], c[1] - .0030)) + d * .0135 * (1 - .10 * t * t)
                put([(*(p0 - n), 1), (*(p0 + n), 1), (*(p1 + n), 1), (*(p1 - n), 1)], [(0, 1, 2, 3)], (y0 + y1) / 2, 0)
        me = lib.bpy.data.meshes.new(f"afl_label_{nm}_print")
        me.from_pydata([tuple(p) for p in v], [], f)
        ob = lib.bpy.data.objects.new(me.name, me)
        lib.bpy.context.scene.collection.objects.link(ob)
        me.materials.append(mats.get(ink))
        a.add(ob)


def filter_element(e):
    a = T_asm("air_filter", "Air filter element", e, {"Size": "396 x 180 x 55 mm"}, (.6, 0, .8))
    o = FB
    T.pl("af_rim", lib.rect2d(Y0 + .0060, Y1 - .0060, .0050, FL - .0050, .0060), o, (0, 1, 0), SL, .0002, .0044, holes=[lib.rect2d(Y0 + .0150, Y1 - .0170, .0150, FL - .0150, .0020)], n=FN, mat="filter_rim", asm=a, bevel=.0010)
    n, y0, y1 = 58, Y0 + .0180, Y1 - .0200
    ys = np.linspace(y0, y1, n * 2 + 1)
    G = [[tuple(fp(u, y, .0050 if j % 2 else .0470)) for j, y in enumerate(ys)] for u in (.0185, FL - .0185)]
    sheet("af_paper", G, .0005, "filter_paper", a, up=tuple(FN), smooth=20)
    for u in (.0165, FL - .0185):
        T.pl(f"af_side{u:.3f}", lib.rect2d(y0 - .0020, y1 + .0020, u, u + .0020, 0), o, (0, 1, 0), SL, .0030, .0480, n=FN, mat="filter_rim", asm=a, bevel=0)
    for y in (y0 - .0030, y1 + .0010):
        T.pl(f"af_end{y:.3f}", lib.rect2d(y, y + .0020, .0165, FL - .0165, 0), o, (0, 1, 0), SL, .0030, .0480, n=FN, mat="filter_rim", asm=a, bevel=0)


# ----------------------------------------------------------------------------------------- 107-10 throttle body
def throttle(e):
    a = T_asm("throttle_body", "Throttle body", e, {"Bore": "63 mm"}, (0, -.2, 1))
    c = Vector((XTH, YTH, 0))
    z0 = .6908
    lib.lathe("thr_oring", [(.0338 + .0018 * math.cos(t), .0018 + .0018 * math.sin(t)) for t in np.linspace(0, 2 * math.pi, 10, endpoint=False)], origin=(XTH, YTH, .6900 - .0012), axis=(0, 0, 1), seg=48, closed=True, mat="rubber", asm=a)
    P = [lib.box("t_b", XTH - .0465, XTH + .0465, YTH - .0355, YTH + .0465, z0, .7030, bevel=.006)]
    P.append(lib.cyl("t_c", (*c.xy, .7000), (*c.xy, .7620), .0400, seg=56))
    P.append(lib.lathe("t_n", [(0, .7560), (.0385, .7560), (.0425, .7600), (.0425, .7640), (.0405, .7660), (.0405, .7860), (.0425, .7880), (.0420, .7920), (0, .7920)], origin=(*c.xy, 0), axis=(0, 0, 1), seg=56))
    for q in (-1, 1):
        P.append(lib.cyl(f"t_s{q}", c + Vector((0, q * .0360, .7300)), c + Vector((0, q * .0520, .7300)), .0100, seg=24))
    P.append(lib.cyl("t_p1", c + Vector((-.0300, .0100, .7200)), c + Vector((-.0560, .0160, .7200)), .0085, seg=22))      # nozzles to the front [F]
    P.append(lib.cyl("t_p2", c + Vector((-.0250, -.0250, .7380)), c + Vector((-.0440, -.0440, .7380)), .0085, seg=22))
    P.append(lib.cyl("t_p3", c + Vector((-.0380, .0000, .6950)), c + Vector((-.0380, .0000, .7520)), .0070, seg=18))
    P.append(T.spine("t_r", [(c + Vector((.0360, .0200, .7000)), .0030, .0120), (c + Vector((.0360, .0200, .7560)), .0030, .0060)], n=6, k=16, up=(1, 0, 0)))
    bore = lib.cyl("cut_tb", (*c.xy, .6800), (*c.xy, .8000), .0315, seg=56)
    lead = lib.cone("cut_tl", (*c.xy, .7760), (*c.xy, .7930), .0315, .0385, seg=56)
    hol = [lib.cyl(f"cut_th{i}", (XTH + u, YTH + v, .6850), (XTH + u, YTH + v, .7100), .0034, seg=14) for i, (u, v) in enumerate(((-.0390, -.0290), (.0390, -.0290), (-.0390, .0390), (.0390, .0390)))]
    T.cast("thr_body", P, a, "arm_cast", voxel=.0012, it=6, cut=[bore, lead, *hol])
    for i, (u, v) in enumerate(((-.0390, -.0290), (.0390, -.0290), (-.0390, .0390), (.0390, .0390))):
        T.allen(f"thr_4A{i}", (XTH + u, YTH + v, .7030), (0, 0, 1), .0050, a, h=.0060, washer=.0062, L=.0200)
    lib.cyl("thr_n3", c + Vector((.0170, -.0340, .7090)), THR_N3 + Vector((.0030, -.0110, -DZ)), .0021, seg=14, mat="brass", asm=a)       # vacuum for the distributor, taken at the edge of the plate [E]
    tilt = math.radians(7)
    n = Vector((math.sin(tilt), 0, math.cos(tilt)))
    lib.cyl("thr_plate", c + Vector((0, 0, .7300)) - n * .0009, c + Vector((0, 0, .7300)) + n * .0009, .0311, seg=56, mat="brass", asm=a)
    lib.cyl("thr_shaft", c + Vector((0, -.0760, .7300)), c + Vector((0, .0560, .7300)), .0040, seg=20, mat="steel", asm=a)
    for q in (-1, 1):
        T.bolt(f"thr_ps{q}", c + Vector((.0008, q * .0120, .7345)), n, .0055, a, mat="brass", h=.0018)
    lib.cyl("thr_cap", c + Vector((0, .0520, .7300)), c + Vector((0, .0560, .7300)), .0085, seg=24, mat="zinc", asm=a)
    for nm, p0, d in (("n1", c + Vector((-.0550, .0158, .7200)), Vector((-1, .23, 0))), ("n2", c + Vector((-.0435, -.0435, .7380)), Vector((-1, -1, 0)))):
        d.normalize()
        lib.lathe(f"thr_{nm}", [(.0032, 0), (.0062, 0), (.0062, .0120), (.0068, .0140), (.0068, .0160), (.0058, .0190), (.0032, .0190)], origin=p0, axis=d, seg=22, closed=True, mat="brass", asm=a)
    lib.spring("thr_return", c + Vector((0, -.0540, .7300)), .0088, .0012, .0130, turns=6, axis=(0, -1, 0), mat="steel", asm=a)
    # lever with the ball of the pull rod; its upright arm carries the cable end of the cruise control [907-00/22, 23]
    o = c + Vector((0, -.0720, .7300))
    arc = lambda u, w, r, a0, a1, n=9: [(u + r * math.cos(math.radians(x)), w + r * math.sin(math.radians(x))) for x in np.linspace(a0, a1, n)]      # noqa: E731
    P = arc(0, 0, .0100, 215, 290) + arc(.0520, .0140, .0070, -70, 105, 15) + [(.0140, .0140), (.0062, .0165), (.0020, .0290)] + arc(-.0050, .0275, .0065, 8, 170, 11) + [(-.0118, .0180)] + arc(-.0215, .0125, .0050, 80, 235, 11)
    T.pl("thr_lever", P, o, (1, 0, 0), (0, 0, 1), 0, .0022, holes=[(0, 0, .0041), (.0230, .0070, .0036), (-.0215, .0125, .0017), (-.0150, .0070, .0015), *[(*q, .0024) for q in CR_ARM]], n=(0, -1, 0), mat="zinc_yellow", asm=a)
    T.nut("thr_ln", o + Vector((0, -.0022, 0)), (0, -1, 0), .011, a, h=.0050, bore=.0040)
    lib.cyl("thr_ballpin", o + Vector((.0520, 0, .0140)), o + Vector((.0520, -.0070, .0140)), .0026, seg=14, mat="steel", asm=a)
    lib.sphere("thr_ball", o + Vector((.0520, -.0100, .0140)), .0042, seg=18, rings=10, mat="steel", asm=a)
    # 5A support: plate on two spacers, two ears for the springs, a box folded inwards and on it the fork for the cable [S 107-10/5A; F 207: the fork stands square to the cable, open at the top]
    b = T_asm("throttle_support", "Support on the throttle body", a, None, (0, -1, 0))
    o = c + Vector((.0000, -.0900, .7300))
    P = [(-.0420, -.0220), (-.0060, -.0220), (-.0060, .0120), (.0020, .0190), (.0320, .0190), (.0320, .0500), (-.0410, .0500), (-.0470, .0498), (-.0498, .0460), (-.0470, .0422), (-.0400, .0415), (-.0400, .0135), (-.0530, .0122), (-.0572, .0080), (-.0530, .0036), (-.0420, .0030)]
    T.pl("ts_plate", P, o, (1, 0, 0), (0, 0, 1), 0, .0020,
         holes=[lib.rect2d(-.0370, -.0320, -.0100, .0020, .0024), lib.rect2d(-.0230, -.0180, -.0100, .0020, .0024), (-.0455, .0460, .0018), (-.0525, .0080, .0020)], n=(0, -1, 0), mat="zinc_yellow", asm=b)
    T.pl("ts_top", lib.rect2d(.0030, .0320, -.0005, .0300, .0010), o + Vector((0, 0, .0480)), (1, 0, 0), (0, 1, 0), 0, .0020, holes=[(.0120, .0230, .0029)], mat="zinc_yellow", asm=b)
    T.pl("ts_side", lib.rect2d(-.0005, .0300, .0190, .0495, .0010), o + Vector((.0300, 0, 0)), (0, 1, 0), (0, 0, 1), 0, .0020, holes=[(.0160, .0330, .0016)], mat="zinc_yellow", asm=b)
    e_, m_ = Vector((-CR_N[2], 0, CR_N[0])), Vector(CR_N)
    U_ = [(-.0110, -.0184), (.0110, -.0184), (.0110, .0120), (.0036, .0120)] + arc(0, 0, .0036, 0, -180, 13) + [(-.0036, .0120), (-.0110, .0120)]
    T.pl("ts_fork", U_, c + Vector(CR_TAB), (0, 1, 0), e_, -.0010, .0010, n=m_, mat="zinc_yellow", asm=b)
    for i, u in enumerate((-.0345, -.0205)):
        T.bolt(f"ts_s{i}", o + Vector((u, -.0020, -.0040)), (0, -1, 0), .010, b, h=.0045, washer=.0062, shank=.0030, L=.0220)
        lib.ring(f"ts_t{i}", o + Vector((u, .0160 if i else .0220, -.0040)), o + Vector((u, 0, -.0040)), .0055, .0031, seg=20, mat="zinc", asm=b)
    # 5 tension spring: lever to the upper ear [S 107-10]
    pull_spring("ts_spring", c + Vector((-.0215, -.0731, .7425)), (0, 1, 0), .0016, o + Vector((-.0455, -.0010, .0460)), (0, 1, 0), .0017, b, r=.0055, wire=.0006, body=(.22, .80), turns=16)
    # 907-00/19 bracket under the folded top with screw 20 and washer 21, 27 second spring for the cable's drag [S; the place: E]
    g = T_asm("cruise_spring_bracket", "Bracket and spring of the cruise control", b, None, (-1, .2, .5))
    q = c + Vector((.0120, -.0670, .7780))
    T.pl("cr_19", [(-.0560, -.0060), (.0070, -.0060), (.0070, .0060), (-.0560, .0060)], q, (1, 0, 0), (0, 1, 0), -.0015, 0, holes=[(0, 0, .0027)], r=.0010, mat="zinc_yellow", asm=g)
    T.pl("cr_19s", [(-.0560, 0), (.0070, 0), (.0070, -.0070), (-.0560, -.0150)], q + Vector((0, .0045, 0)), (1, 0, 0), (0, 0, 1), 0, .0015, n=(0, 1, 0), mat="zinc_yellow", asm=g)
    T.pl("cr_19e", [(-.0060, 0), (.0060, 0), (.0060, -.0150), (-.0060, -.0150)], q + Vector((-.0560, 0, 0)), (0, 1, 0), (0, 0, 1), 0, .0015, holes=[(-.0005, -.0095, .0017)], n=(1, 0, 0), r=.0020, mat="zinc_yellow", asm=g)
    T.nut("cr_19n", q + Vector((0, 0, -.0015)), (0, 0, -1), .008, g, h=.0040, bore=.0025, mat="zinc_yellow")
    T.bolt("cr_20", q + Vector((0, 0, .0020)), (0, 0, 1), .0085, g, h=.0033, washer=.0050, wt=.0012, shank=.0025, L=.0100)
    pull_spring("cr_27", c + Vector((-.0150, -.0709, .7370)), (0, 1, 0), .0014, q + Vector((-.0553, -.0005, -.0095)), (1, 0, 0), .0016, g, r=.0070, wire=.0006, body=(.24, .78), turns=9)


# ------------------------------------------------------------------------------------------ 107-00 mixture control
OUT = [(XSN - .0600, YSN - .0620), (XSN + .0610, YSN - .0620), (XSN + .0610, .2060), (XSN + .0480, .2260), (XSN + .0480, .3450), (XSN - .0600, .3450)]
SCREW1 = ((XSN - .0510, YSN - .0540), (XSN + .0525, YSN - .0540), (XSN + .0525, .2020), (XSN + .0390, .3360), (XSN - .0510, .3360), (XSN - .0510, .2150))


def sensor(e):
    a = T_asm("air_flow_sensor", "Air flow sensor", e, {"System": "Bosch K-Jetronic"}, (0, 0, 1))
    z = ZFL + .0010
    T.pl("afs_gasket", OUT, (0, 0, ZFL), (1, 0, 0), (0, 1, 0), 0, .0010, holes=[lib.circle2d(XSN, YSN, .0500, 40), lib.rect2d(2.4830, 2.5590, .2150, .3300, .0060)], r=.0070, mat="gasket", asm=a, bevel=0)
    c = Vector((XSN, YSN, 0))
    P = [T.pl("s_f", OUT, (0, 0, z), (1, 0, 0), (0, 1, 0), 0, .0065, r=.0070, bevel=0)]
    P.append(lib.lathe("s_n", [(0, z), (.0520, z), (.0560, .7360), (.0640, .7480), (.0690, .7510), (.0690, .7560), (.0650, .7580), (.0650, .7640), (.0655, .7650), (.0655, .7850), (0, .7850)], origin=(XSN, YSN, 0), axis=(0, 0, 1), seg=72))
    P.append(T.pl("s_b", [(2.4770, .1950), (2.5630, .1950), (2.5630, .3380), (2.4770, .3380)], (0, 0, z), (1, 0, 0), (0, 1, 0), .0020, .0370, r=.0100, bevel=.004))
    for i, (u, v) in enumerate(((-.0540, -.0500), (.0560, -.0500), (.0560, .0500), (-.0540, .0560))):
        q = Vector((u, v, 0)).normalized()
        P.append(T.spine(f"s_r{i}", [(c + q * .0400 + Vector((0, 0, .7400)), .0022, .0140), (c + q * .0720 + Vector((0, 0, .7240)), .0022, .0030)], n=6, k=16))
    P.append(lib.cyl("s_bs", (2.5610, .2350, .7360), (2.5750, .2350, .7360), .0135, seg=28))              # boss of the lever's pivot
    P.append(lib.cyl("s_ds", (XFD, YFD, .7500), (XFD, YFD, .7545), .0220, seg=32))
    for i, (x, y) in enumerate(SCREW1):
        P.append(lib.cyl(f"s_e{i}", (x, y, z), (x, y, z + .0085), .0075, seg=20))
    cut = [lib.lathe("cut_af", [(0, .7100), (.0470, .7100), (.0480, .7250), (.0503, .7400), (.0503, .7460), (.0620, .7800), (.0620, .7900), (0, .7900)], origin=(XSN, YSN, 0), axis=(0, 0, 1), seg=72)]
    cut.append(lib.box("cut_al", 2.4880, 2.5520, .1800, .3300, .7100, .7480))
    cut.append(lib.cyl("cut_ap", (2.5680, .2350, .7360), (2.5860, .2350, .7360), .0085, seg=24))
    cut += [lib.cyl(f"cut_as{i}", (x, y, .7100), (x, y, .7400), .0034, seg=14) for i, (x, y) in enumerate(SCREW1)]
    T.cast("afs_body", P, a, "arm_cast", voxel=.0013, it=5, cut=cut)
    for i, (x, y) in enumerate(SCREW1):                     # 1 screw M6 x 25, 2 spring, 3 washer
        p = Vector((x, y, z + .0084))
        lib.cyl(f"afs_w{i}", p, p + Vector((0, 0, .0014)), .0060, seg=20, mat="zinc", asm=a)
        lib.spring(f"afs_sp{i}", p + Vector((0, 0, .0020)), .0046, .0010, .0085, turns=5, seg=8, per_turn=18, axis=(0, 0, 1), mat="steel", asm=a)
        T.allen(f"afs_s{i}", p + Vector((0, 0, .0112)), (0, 0, 1), .0050, a, h=.0060, L=.0280)
    # 9 plate, 8 lever, 5 stop, 11 adjusting screw, 6 contact
    lib.cyl("afs_plate", c + Vector((0, 0, .7422)), c + Vector((0, 0, .7440)), .0495, seg=72, mat="cyl_alu", asm=a)
    T.bolt("afs_13", c + Vector((0, 0, .7440)), (0, 0, 1), .010, a, h=.0042, washer=.0068, shank=.0030, L=.0140)
    b = T_asm("sensor_lever", "Air flow sensor lever", a, None, (0, 0, -1))
    L = [T.spine("l1", [(c + Vector((0, 0, .7360)), .0110, .0055), (c + Vector((0, .0150, .7330)), .0105, .0060), (c + Vector((0, .0400, .7100)), .0090, .0060), (c + Vector((0, .0620, .7060)), .0100, .0070), (c + Vector((0, .0800, .7180)), .0110, .0090), (c + Vector((0, .1200, .7270)), .0150, .0110), (c + Vector((0, .1700, .7290)), .0170, .0110)], n=5, k=24)]
    lv = T.cast("asl_body", L, b, "arm_cast", voxel=.0012, it=3)
    T.safe_cut(lv, [lib.box("cut_lv", XSN - .0090, XSN + .0090, .2330, .2980, .7000, .7500)])
    lib.cyl("asl_pivot", (XSN - .0300, .2900, .7290), (XSN + .0300, .2900, .7290), .0040, seg=18, mat="steel", asm=b)
    T.pl("asl_stop", [(-.0060, -.0420), (.0060, -.0420), (.0060, .0420), (-.0060, .0420)], (XSN, YSN, .7000), (0, 1, 0), (1, 0, 0), 0, .0016, holes=[(0, -.0360, .0026), (0, .0360, .0026)], n=(0, 0, 1), mat="steel", asm=b)
    lib.lathe("asl_stop_rubber", [(0, 0), (.0070, 0), (.0060, .0110), (0, .0120)], origin=(XSN, YSN - .010, .7016), axis=(0, 0, 1), seg=24, mat="rubber", asm=b)
    d = T_asm("sensor_contact", "Safety contact", a, None, (-1, 0, 0))
    o = Vector((XSN - .0600, YSN + .0020, .7330))
    lbox("sc_body", o, (0, 1, 0), (0, 0, 1), (-.0110, .0110), (-.0065, .0065), (0, .0170), n=(-1, 0, 0), mat="plug_blue", asm=d, bevel=.0015)
    lbox("sc_socket", o + Vector((-.0165, 0, 0)), (0, 1, 0), (0, 0, 1), (-.0085, .0085), (-.0042, .0042), (0, .0007), n=(-1, 0, 0), mat="plastic_black", asm=d, bevel=0)
    lib.cyl("sc_neck", o + Vector((.0100, 0, 0)), o, .0060, seg=18, mat="plug_blue", asm=d)
    f = T_asm("mixture_plug", "Mixture screw stopper", a, None, (0, 0, 1))
    q = Vector((2.4910, .2130, .7530))
    lib.lathe("mp_plug", [(0, -.0030), (.0040, -.0030), (.0050, 0), (.0050, .0050), (.0040, .0070), (0, .0070)], origin=q, axis=(0, 0, 1), seg=22, mat="rubber", asm=f)
    lib.tube("mp_wire", [q + Vector((0, 0, .0070)), q + Vector((0, 0, .0220)), q + Vector((.0050, 0, .0270)), q + Vector((0, 0, .0330)), q + Vector((-.0050, 0, .0270)), q + Vector((-.0005, 0, .0222))], .0008, seg=8, fillet=.003, mat="steel", asm=f)


FDZ = .7550                                                 # lower face of the fuel distributor


def port(i, dz=DZ):
    """Outlets of the fuel distributor: 0..5 injection lines, 6 control pressure, 7 cold start valve."""
    t = math.radians(22.5 + 45 * i)
    return Vector((XFD + .0370 * math.cos(t), YFD + .0370 * math.sin(t), FDZ + dz + .0600))


def distributor(e):
    a = T_asm("fuel_distributor", "Fuel distributor", e, {"System": "Bosch K-Jetronic"}, (0, .1, 1))
    c = Vector((XFD, YFD, 0))
    lib.lathe("fd_seal", [(.0232 + .0014 * math.cos(t), .0008 + .0014 * math.sin(t)) for t in np.linspace(0, 2 * math.pi, 8, endpoint=False)], origin=(XFD, YFD, .7540), axis=(0, 0, 1), seg=40, closed=True, mat="rubber", asm=a)
    oc = [(.0520 * math.cos(math.radians(22.5 + 45 * i)), .0520 * math.sin(math.radians(22.5 + 45 * i))) for i in range(8)]
    lo = [T.pl("d_l", oc, (XFD, YFD, FDZ), (1, 0, 0), (0, 1, 0), 0, .0275, r=.0100, bevel=.0020)]
    for i, (p, d) in enumerate(((Vector((-.0460, -.0200, .0140)), Vector((-1, 0, 0))), (Vector((-.0460, .0260, .0140)), Vector((-1, 0, 0))), (Vector((.0460, .010, .0140)), Vector((1, 0, 0))))):
        lo.append(lib.cyl(f"d_b{i}", c + p + Vector((0, 0, FDZ)) - d * .012, c + p + Vector((0, 0, FDZ)) + d * .0080, .0115, seg=24))
    T.cast("fd_lower", lo, a, "calliper", voxel=.0011, it=4)
    up = [T.pl("d_u", oc, (XFD, YFD, FDZ + .0283), (1, 0, 0), (0, 1, 0), 0, .0190, r=.0100, bevel=.0040)]
    for i in range(8):
        p = port(i, 0)
        up.append(lib.cyl(f"d_p{i}", Vector((p.x, p.y, FDZ + .0320)), p, .0092, seg=24))
        t = math.radians(45 * i)
        q = c + Vector((.0400 * math.cos(t), .0400 * math.sin(t), FDZ))
        up.append(lib.cyl(f"d_q{i}", q + Vector((0, 0, .0300)), q + Vector((0, 0, .0510)), .0075, seg=20))
    up.append(T.spine("d_h", [(c + Vector((-.0180, 0, FDZ + .0560)), .0070, .0120), (c + Vector((.0180, 0, FDZ + .0560)), .0070, .0120)], n=5, k=20))
    up.append(lib.cyl("d_c", c + Vector((0, 0, FDZ + .0400)), c + Vector((0, 0, FDZ + .0540)), .0190, seg=32))
    T.cast("fd_upper", up, a, "calliper", voxel=.0011, it=4)
    lib.cyl("fd_shim", c + Vector((0, 0, FDZ + .0273)), c + Vector((0, 0, FDZ + .0285)), .0470, seg=8, mat="steel_dark", asm=a)
    for i in range(8):
        t = math.radians(45 * i)
        q = c + Vector((.0400 * math.cos(t), .0400 * math.sin(t), FDZ + .0508))
        T.allen(f"fd_s{i}", q, (0, 0, 1), .0046, a, mat="zinc", h=.0028)
        p = port(i, 0)                                         # 1A screw sockets on rings 1B
        lib.cyl(f"fd_1B{i}", p - Vector((0, 0, .0002)), p + Vector((0, 0, .0012)), .0068, seg=20, mat="copper", asm=a)
        T.bolt(f"fd_1A{i}", p + Vector((0, 0, .0012)), (0, 0, 1), .013, a, mat="zinc", h=.0060)
    lbox("fd_label", c + Vector((.0482, 0, FDZ + .0140)), (0, 1, 0), (0, 0, 1), (-.0160, .0040), (-.0060, .0060), (0, .0006), n=(1, 0, 0), mat="brass", asm=a, bevel=0)
    for i, (p, d) in enumerate(((Vector((-.0540, -.0200, FDZ + .0140)), Vector((-1, 0, 0))), (Vector((-.0540, .0260, FDZ + .0140)), Vector((-1, 0, 0))))):      # 1C connections on rings 1D
        lib.cyl(f"fd_1D{i}", c + p, c + p + d * .0015, .0095, seg=22, mat="copper", asm=a)
        T.bolt(f"fd_1C{i}", c + p + d * .0015, d, .014, a, mat="zinc", h=.0080)
        T.thread(f"fd_1Ct{i}", c + p + d * .0095, c + p + d * .0190, .0056, a)
    T.bolt("fd_15", c + Vector((.0540, .010, FDZ + .0140)), (1, 0, 0), .017, a, mat="zinc", h=.0080, washer=.0100)      # plug of the pressure regulator


# ------------------------------------------------------------------------------------------------ 107-10 boot
NOZ, NOZ_D = (2.4686, .1835, .8130), (-.75, .66, 0)         # nozzle for the auxiliary air at the right front of the boot [F Pelican]


def boot(e):
    a = T_asm("intake_boot", "Air guide", e, {"Material": "rubber"}, (0, 0, 1))
    zb, wl, wr = .7920, .0458, .0692
    ya, yb = YTH - wl, YSN + wr
    def half(y):                                                                                          # noqa: E306
        t = min(1, max(0, (y - YTH) / (YSN - YTH)))
        w = wl + (wr - wl) * t
        q = 1.0
        if y < YTH:
            q = max(1 - ((YTH - y) / wl) ** 2.2, 0) ** .5
        elif y > YSN:
            q = max(1 - ((y - YSN) / wr) ** 2.4, 0) ** .5
        return w * max(q, .16), (.0640 + .0190 * t) * max(q, .14) ** .8
    def sec(y, o=0.0, k=30):                                                                              # noqa: E306
        w, h = half(y)
        w, h = w + o, h + o
        P = [(XSN + w * math.copysign(abs(math.cos(t)) ** .86, math.cos(t)), y, zb + h * math.sin(t) ** .86) for t in np.linspace(0, math.pi, k)]
        return P + [(XSN - w * f, y, zb - .0010) for f in (.6, .2, -.2, -.6)]
    ys = []
    ribs = np.linspace(YTH - .0220, YSN + .0420, 9)
    for y in sorted([*np.linspace(ya + .0004, yb - .0004, 46)]):
        if min(abs(y - r) for r in ribs) > .0026:
            ys.append((y, 0))
    for r in ribs:
        ys += [(r - .0022, 0), (r - .0016, .0030), (r + .0016, .0030), (r + .0022, 0)]
    ys.sort()
    lib.loft("ib_body", [sec(y, o) for y, o in ys], mat="rubber", asm=a, smooth=50)
    lib.ring("ib_collarL", (XTH, YTH, .7700), (XTH, YTH, .7960), .0452, .0426, seg=56, mat="rubber", asm=a)
    lib.ring("ib_collarR", (XSN, YSN, .7605), (XSN, YSN, .7960), .0684, .0656, seg=72, mat="rubber", asm=a)
    lib.ring("ib_lipL", (XTH, YTH, .7700), (XTH, YTH, .7725), .0466, .0426, seg=56, mat="rubber", asm=a)
    lib.ring("ib_lipR", (XSN, YSN, .7605), (XSN, YSN, .7630), .0700, .0656, seg=72, mat="rubber", asm=a)
    p, d = Vector(NOZ), Vector(NOZ_D).normalized()
    lib.ring("ib_nozzle", p + d * -.0060, p + d * .0120, .0125, .0088, seg=30, mat="rubber", asm=a)
    worm("ib_c20", (XTH, YTH, .7790), (0, 0, 1), .0453, a, to=(-.5, -1, 0))
    worm("ib_c19", (XSN, YSN, .7740), (0, 0, 1), .0685, a, to=(-1, -.5, 0))


# ------------------------------------------------------------------------------------- 107-10 injectors and lines
def banjo(name, p, d, asm, line, r=.0070, mat="zinc"):
    """Banjo end on a screw socket: rings 24, eye of the line, bolt 25; returns the start of the line."""
    p, d = Vector(p), Vector(d).normalized()
    lib.ring(name + "_r0", p, p + d * .0010, .0062, .0040, seg=20, mat="copper", asm=asm)
    lib.ring(name + "_eye", p + d * .0010, p + d * .0092, r, .0041, seg=24, mat=mat, asm=asm)
    lib.ring(name + "_r1", p + d * .0092, p + d * .0102, .0062, .0040, seg=20, mat="copper", asm=asm)
    T.bolt(name, p + d * .0102, d, .011, asm, mat=mat, h=.0060, shank=.0040, L=.0100)
    l = Vector(line)
    l = (l - d * l.dot(d)).normalized()
    return p + d * .0051 + l * (r - .0005), l


def injection(e):
    a = T_asm("injection_lines", "Injection lines", e, {"System": "Bosch K-Jetronic"}, (0, 0, 1))
    top = {}
    for k in range(1, 7):
        sd, i = CYL[k]
        s = -1 if sd == "L" else 1
        t, d = injector_axis(k)
        b = T_asm(f"injector_{k}", f"Fuel injector, cylinder {k}", lib.ASSEMBLIES[[q.key for q in lib.ASSEMBLIES].index(f"intake_pipe_{k}")], None, (0, s * .4, 1))
        # 29 sleeve with two rings 30, 22 ring, 21 injector L 85
        lib.lathe(f"inj{k}_sleeve", [(.0076, -.0350), (.0100, -.0350), (.0104, -.0300), (.0092, -.0290), (.0092, -.0240), (.0106, -.0230), (.0106, -.0040), (.0118, -.0002), (.0118, .0040), (.0076, .0040)], origin=t, axis=d, seg=30, closed=True, mat="seal_red", asm=b)
        lib.lathe(f"inj{k}_oring", [(.0098 + .0009 * math.cos(q), -.0265 + .0014 * math.sin(q)) for q in np.linspace(0, 2 * math.pi, 8, endpoint=False)], origin=t, axis=d, seg=30, closed=True, mat="rubber", asm=b)
        lib.lathe(f"inj{k}_body", [(0, -.0560), (.0030, -.0560), (.0050, -.0530), (.0058, -.0480), (.0058, -.0300), (.0070, -.0290), (.0070, .0040), (.0072, .0060), (.0072, .0120), (.0050, .0125), (.0050, .0290), (0, .0290)], origin=t, axis=d, seg=26, mat="zinc", asm=b)
        T.bolt(f"inj{k}_hex", t + d * .0060, d, .014, b, h=.0070)
        T.bolt(f"inj{k}_nut", t + d * .0190, d, .012, a, mat="zinc", h=.0130)
        top[k] = (t + d * .0320, d, s)
    # lines of cylinders 1..3 lead over the front of the lid to the left, 4..6 down on the right [F 198]
    use = {1: 6, 2: 7, 3: 0, 4: 1, 5: 2, 6: 3}
    for k in range(1, 7):
        q, d, s = top[k]
        p = port(use[k]) + Vector((0, 0, .0072))
        j = {1: 0, 2: 1, 3: 2, 4: 0, 5: 1, 6: 2}[k]
        if s < 0:
            u = Vector({1: (-.25, -1, 0), 2: (.12, -1, 0), 3: (.62, -1, 0)}[k])
            st, l = banjo(f"il{k}_banjo", p, (0, 0, 1), a, u)
            w = (j - 1) * .0062
            P = [st, st + l * .0200, (2.5780 + w, .2060 - .010 * j, .8740), (2.5800 + w, .1500, .8720), (2.5790 + w, .0400, .8660), (2.5750 + w, -.0600, .8610), (2.5740 + w, -.1210, .8590 - .0005 * j)]
            if k < 3:                                       # behind the blower's motor, over the distributing piece, down beside the hot air socket [F 198 + 250]
                P += [(2.5900 + w, -.1560, .8510), (2.6330 + w, -.2350, .8110), (2.6500 + w, -.2880, .7790), (2.6760 + w, -.3180, .7400), (2.7030 + w, -.3230, .6950)]
                P += [(2.7480, -.3280, .6600) if k == 1 else (2.6820, -.3300, .6740)]
            else:                                           # between motor and lid, along the bracket to the front cylinder [E]
                P += [(2.5880, -.1500, .8480), (2.5920, -.1680, .7950), (2.5700, -.2000, .7350), (2.5600, -.2560, .7200), (2.5530, -.2990, .7150), (2.5510, -.3138, .6990), (2.5510, -.3138, .6760), (2.5450, -.3200, .6530)]
            P += [q + d * .0170, q - d * .0010]
        else:
            u = Vector((.10, 1, 0))
            st, l = banjo(f"il{k}_banjo", p, (0, 0, 1), a, u)
            w = (j - 1) * .0062
            P = [st, st + l * .0120, (2.5500 + w * 1.5, .3480, .8400 + .004 * j), (2.5760 + w * 1.3, .3580 + .001 * j, .8000), (2.5760 + w * 1.3, .3640, .7200), (q.x - .0300, .3560, .6800), q + d * .0170, q - d * .0010]
        lib.tube(f"il{k}_line", T.smooth_path(P, 9), .0023, seg=10, mat="line_steel", asm=a, smooth=70)
    for nm, c, ex, ey, h, n in (("23A0", (2.5800, .1600, .8752), (1, 0, 0), (0, 0, 1), .0170, 3), ("23A1", (2.5740, -.1210, .8587), (1, 0, 0), (0, 0, 1), .0170, 3), ("23B0", (2.6760, -.3180, .7400), (1, 0, 0), (0, .55, .85), .0085, 2), ("23C0", (2.5760, .3635, .7450), (1, 0, 0), (0, 1, 0), .0145, 3)):
        lib.box(f"il_{nm}", c[0] - h / 2 - .0040, c[0] + h / 2 + .0040, c[1] - .0070, c[1] + .0070, c[2] - .0048, c[2] + .0048, mat="clip_yellow", asm=a, bevel=.0010)
    for nm, c, t in (("23B1", (2.5869, -.1560, .8510), (.059, -.114, -.048)), ("23B2", (2.6299, -.2350, .8110), (.060, -.132, -.072))):
        t = Vector(t).normalized()
        lbox(f"il_{nm}", c, t, Vector((1, 0, 0)) - t * t.x, (-.0070, .0070), (-.0082, .0082), (-.0048, .0048), mat="clip_yellow", asm=a, bevel=.0010)


# ------------------------------------------------------------------------------------------- 107-10 auxiliaries
def plug2(name, p, d, asm, up=(0, 0, 1), mat="plug_blue"):
    """Two-pin plug of the injection system."""
    p, d = Vector(p), Vector(d).normalized()
    u, v, _ = T.basis(d, up)
    lbox(name, p, u, v, (-.0090, .0090), (-.0060, .0060), (0, .0190), n=d, mat=mat, asm=asm, bevel=.0014)
    lbox(name + "_rim", p + d * .0040, u, v, (-.0100, .0100), (-.0070, .0070), (0, .0030), n=d, mat=mat, asm=asm, bevel=.0010)
    lib.tube(name + "_boot", [p + d * .0180, p + d * .0330], [.0058, .0040], seg=16, mat="rubber", asm=asm)


def auxiliaries(e):
    # 30 cold start valve on the intermediate piece 32, in front of the plenum
    a = T_asm("cold_start_valve", "Cold start valve", e, None, (-1, 0, 0))
    o = Vector((2.4750, .0150, .6560))
    T.pl("csv_32", hull(lib.circle2d(0, 0, .0140, 20) + lib.circle2d(-.0190, 0, .0070, 12) + lib.circle2d(.0190, 0, .0070, 12)), o, (0, 1, 0), (0, 0, 1), 0, .0230, n=(-1, 0, 0), mat="arm_cast", asm=a, bevel=.0010)
    lib.cyl("csv_33", o + Vector((.0010, 0, 0)), o + Vector((-.0002, 0, 0)), .0120, seg=26, mat="rubber", asm=a)
    lib.ring("csv_32n", o + Vector((-.0140, -.0030, -.0100)), o + Vector((-.0150, -.0060, -.0340)), .0095, .0070, seg=26, mat="arm_cast", asm=a)
    T.pl("csv_flange", hull(lib.circle2d(0, 0, .0120, 20) + lib.circle2d(-.0170, 0, .0060, 12) + lib.circle2d(.0170, 0, .0060, 12)), o + Vector((-.0235, 0, 0)), (0, 1, 0), (0, 0, 1), 0, .0040, n=(-1, 0, 0), mat="cyl_alu", asm=a)
    for q in (-1, 1):
        T.allen(f"csv_s{q}", o + Vector((-.0275, q * .0170, 0)), (-1, 0, 0), .0042, a, h=.0050, L=.0260)
    lib.lathe("csv_body", [(0, 0), (.0110, 0), (.0110, .0200), (.0125, .0210), (.0125, .0360), (.0100, .0380), (0, .0380)], origin=o + Vector((-.0270, 0, 0)), axis=(-1, 0, 0), seg=30, mat="cyl_alu", asm=a)
    plug2("csv_plug", o + Vector((-.0500, 0, .0060)), (-.35, 0, 1), a, up=(-1, 0, 0))
    lib.cyl("csv_in", o + Vector((-.0580, 0, 0)), o + Vector((-.0580, .0160, 0)), .0070, seg=20, mat="cyl_alu", asm=a)
    # 54 warm-up regulator on the crankcase, left front
    b = T_asm("warm_up_regulator", "Warm-up regulator", e, None, (0, -.4, 1))
    w = Vector((2.5350, -.1400, .5310))
    T.pl("wur_foot", lib.rect2d(-.0330, .0330, -.0270, .0270, .0060), w, (1, 0, 0), (0, 1, 0), 0, .0070, mat="arm_cast", asm=b, bevel=.0010)
    T.pl("wur_low", lib.rect2d(-.0360, .0360, -.0290, .0290, .0090), w + Vector((0, 0, .0070)), (1, 0, 0), (0, 1, 0), 0, .0180, mat="arm_cast", asm=b, bevel=.0015)
    T.pl("wur_seal", lib.rect2d(-.0385, .0385, -.0305, .0305, .0090), w + Vector((0, 0, .0250)), (1, 0, 0), (0, 1, 0), 0, .0022, mat="gasket", asm=b, bevel=0)
    T.pl("wur_up", lib.rect2d(-.0360, .0360, -.0290, .0290, .0090), w + Vector((0, 0, .0272)), (1, 0, 0), (0, 1, 0), 0, .0130, mat="cyl_alu", asm=b, bevel=.0020)
    lib.cyl("wur_hub", w + Vector((-.0100, .0030, .0400)), w + Vector((-.0100, .0030, .0450)), .0190, seg=36, mat="cyl_alu", asm=b)
    for q, (u, v) in enumerate(((-.0290, -.0220), (.0290, .0220), (-.0290, .0220), (.0290, -.0220))):
        T.allen(f"wur_s{q}", w + Vector((u, v, .0402)), (0, 0, 1), .0048, b, h=.0050, L=.0500 if q < 2 else .0100)
    for q, (u, v) in enumerate(((-.0180, .0040), (-.0020, .0020))):                                       # 52, 59A connections
        T.bolt(f"wur_c{q}", w + Vector((u, v, .0450)), (0, 0, 1), .012, b, h=.0070)
    plug2("wur_plug", w + Vector((.0360, -.0080, .0200)), (1, 0, 0), b)
    stub("wur_n0", w + Vector((.0170, -.0050, .0400)), w + Vector((.0170, -.0050, .0560)), .0028, .0016, mat="brass", asm=b)
    stub("wur_n1", w + Vector((-.0350, -.0120, .0200)), w + Vector((-.0480, -.0120, .0200)), .0028, .0016, mat="brass", asm=b)
    # 7 vacuum limiter on the spacer 8
    c = T_asm("vacuum_limiter", "Vacuum limiter", e, None, (-1, -.3, 0))
    v = Vector((2.4320, -.1080, .6860))
    lib.lathe("vl_body", [(0, -.0300), (.0034, -.0300), (.0034, -.0440), (.0050, -.0440), (.0050, -.0220), (.0150, -.0200), (.0175, -.0140), (.0175, -.0010), (.0270, 0), (.0275, .0010), (.0275, .0045), (.0260, .0060), (.0190, .0070), (.0180, .0250), (.0120, .0320), (.0065, .0330), (.0065, .0430), (.0030, .0440), (.0030, .0530), (0, .0530)], origin=v, axis=(0, 0, 1), seg=44, mat="zinc_yellow", asm=c)
    stub("vl_side", v + Vector((0, 0, -.0100)), v + Vector((-.0080, .0340, -.0100)), .0050, .0034, mat="zinc_yellow", asm=c)
    T.pl("vl_br", [(-.0100, -.0070), (.0360, -.0070), (.0420, .0050), (.0360, .0110), (.0000, .0060)], v + Vector((0, .0060, -.0120)), (1, 0, 0), (0, 0, 1), 0, .0020, holes=[(.0350, .0020, .0033)], n=(0, 1, 0), mat="zinc_yellow", asm=c)
    s0 = v + Vector((.0350, .0080, -.0100))
    lib.ring("vl_8", s0, s0 + Vector((0, .0230, 0)), .0085, .0032, seg=24, mat="zinc", asm=c)
    T.bolt("vl_9", s0 - Vector((0, .0020, 0)), (0, -1, 0), .010, c, h=.0045, washer=.0062, shank=.0030, L=.0280)
    # 39 additional air valve on the supports 40, 40A
    d = T_asm("additional_air_valve", "Additional air valve", e, None, (-.6, .8, 0))
    p = Vector((2.4417, .3300, .6456))
    lib.lathe("aav_body", [(0, -.0300), (.0220, -.0300), (.0300, -.0240), (.0330, -.0120), (.0440, -.0030), (.0460, -.0020), (.0460, .0020), (.0440, .0035), (.0360, .0120), (.0250, .0170), (.0080, .0190), (.0060, .0230), (.0030, .0230), (.0030, .0330), (0, .0330)], origin=p, axis=(0, 1, 0), seg=56, mat="gold_zinc", asm=d)
    for q, z in ((0, .0150), (1, -.0140)):
        lib.ring(f"aav_n{q}", p + Vector((0, -.0280, z)), p + Vector((0, -.0560, z)), .0092, .0072, seg=26, mat="gold_zinc", asm=d)
    T.pl("aav_40", [(.0240, -.0100), (.0560, .0060), (.0560, .0300), (.0300, .0300), (.0200, .0120)], p + Vector((0, -.0230, 0)), (1, 0, 0), (0, 0, 1), 0, .0022, holes=[(.0480, .0180, .0033)], n=(0, -1, 0), mat="black_paint", asm=d)
    T.pl("aav_40A", [(.0420, .0060), (.0720, .0060), (.0720, .0420), (.0560, .0600), (.0420, .0600)], p + Vector((0, -.0252, 0)), (1, 0, 0), (0, 0, 1), 0, .0022, holes=[(.0480, .0180, .0033)], n=(0, -1, 0), mat="black_paint", asm=d)
    T.bolt("aav_42", p + Vector((.0480, -.0230, .0180)), (0, 1, 0), .010, d, h=.0045, washer=.0062, shank=.0030, L=.0100)
    # 36 auxiliary air regulator behind the additional air valve on the oil cooler's air guide, ports across the car [S; F: the pipe hooks round behind that valve; the regulator itself is hidden there: E]
    f = T_asm("aux_air_regulator", "Auxiliary air regulator", e, None, (-.3, .5, 1))
    r = Vector((2.5150, .2480, .5995))
    T.pl("aar_foot", lib.rect2d(-.0240, .0240, -.0130, .0130, .0040), r + Vector((0, .0030, 0)), (1, 0, 0), (0, 1, 0), 0, .0050, holes=[(-.0170, 0, .0032), (.0170, 0, .0032)], mat="arm_cast", asm=f)
    lib.cyl("aar_disc", r + Vector((0, 0, .0350)), r + Vector((0, .0110, .0350)), .0300, seg=44, edge=.0015, mat="arm_cast", asm=f)
    lib.cyl("aar_joint", r + Vector((0, .0108, .0350)), r + Vector((0, .0122, .0350)), .0292, seg=44, mat="gasket", asm=f)
    lib.cyl("aar_disc2", r + Vector((0, .0120, .0350)), r + Vector((0, .0210, .0350)), .0300, seg=44, edge=.0015, mat="arm_cast", asm=f)
    lbox("aar_body", r + Vector((0, .0010, .0230)), (1, 0, 0), (0, 0, 1), (-.0170, .0170), (-.0160, .0160), (0, .0620), n=(0, -1, 0), mat="arm_cast", asm=f, bevel=.0040)
    lib.ring("aar_n0", r + Vector((0, .0010, .0540)), r + Vector((0, -.0400, .0540)), .0092, .0072, seg=26, mat="arm_cast", asm=f)
    lib.ring("aar_n1", r + Vector((0, .0200, .0400)), r + Vector((0, .0540, .0400)), .0092, .0072, seg=26, mat="arm_cast", asm=f)
    for q in range(4):
        t = math.radians(45 + 90 * q)
        T.bolt(f"aar_b{q}", r + Vector((.0245 * math.cos(t), .0210, .0350 + .0245 * math.sin(t))), (0, 1, 0), .0070, f, h=.0032)
    plug2("aar_plug", r + Vector((-.0170, -.0420, .0230)), (-1, 0, 0), f)
    for q in (-1, 1):
        T.allen(f"aar_38{q}", r + Vector((q * .0170, .0030, .0050)), (0, 0, 1), .0048, f, h=.0040, washer=.0058, L=.0130)
    air_lines(e, p, r, o)


def air_lines(e, p, r, o):
    """43 forked hose with the elbow 47, 46 pipe of the additional air."""
    a = T_asm("aux_air_hose", "Auxiliary air hose", e, None, (-1, .3, .3))
    q, d = Vector(NOZ) + Vector((0, 0, DZ)), Vector(NOZ_D).normalized()
    t = q + d * .0560
    lib.tube("aah_47", [q + d * .0125, t, t + Vector((-.0010, .0020, -.0360))], .0086, seg=22, fillet=.009, mat="cyl_alu", asm=a)
    s = t + Vector((-.0008, .0014, -.0280))
    f = p + Vector((0, -.0560, .0150))
    hose("aah_43", [s, s + Vector((-.0010, .0030, -.0300)), (2.4420, .2300, .7080), (2.4390, .2330, .6800), f + Vector((0, -.0170, .0010)), f + Vector((0, .0010, 0))], .0125, a)
    g = r + Vector((0, -.0400, .0540))
    hose("aah_43b", [(2.4420, .2290, .7080), (2.4430, .2070, .6820), (2.4610, .1790, .6560), (2.4850, .1700, .6500), (2.5080, .1760, .6530), g + Vector((0, -.0140, 0)), g + Vector((0, .0010, 0))], .0125, a)
    worm("aah_c45", s + Vector((0, .0010, -.0070)), (0, .1, -1), .0127, a, to=(-1, 0, 0))
    worm("aah_c48", f + Vector((0, -.0070, 0)), (0, 1, 0), .0127, a, to=(-1, 0, .5))
    worm("aah_c44", g + Vector((0, -.0070, 0)), (0, 1, 0), .0127, a, to=(0, 0, 1))
    b = T_asm("aux_air_pipe", "Additional air pipe", e, None, (-1, 0, 0))
    h = p + Vector((0, -.0560, -.0140))
    n = o + Vector((-.0150, -.0060, -.0340))
    steel("aap_46", [h + Vector((0, -.0050, 0)), h + Vector((0, -.0280, -.0020)), (2.4220, .1900, .6260), (2.4210, .0600, .6150), n + Vector((-.0370, .0080, -.0090)), n + Vector((-.0050, .0015, -.0160)), n + Vector((0, 0, -.0006))], .0090, b, mat="cyl_alu", fil=.020, seg=20)
    k = r + Vector((0, .0540, .0400))
    steel("aap_46b", [(2.4215, .0990, .6172), (2.4200, .1500, .6060), (2.4240, .2300, .5940), (2.4320, .3400, .5880), (2.4420, .3900, .5930), (2.4900, .3950, .6300), k + Vector((-.0020, .0700, 0)), k + Vector((0, .0190, 0)), k + Vector((0, .0010, 0))], .0090, b, mat="cyl_alu", fil=.018, seg=20)
    for nm, c, d in (("h0", h, (0, -1, 0)), ("h1", k, (0, 1, 0)), ("h2", n, (0, -.05, -1))):
        d = Vector(d).normalized()
        lib.ring(f"aap_{nm}", c - d * .0140, c + d * .0140, .0124, .0093, seg=28, mat="rubber", asm=b)
        worm(f"aap_{nm}c", c - d * .0070, d, .0125, b, to=(-1, 0, .2))


# ---------------------------------------------------------------------------------------- 107-10 lines and hoses
def fuel_lines(e):
    a = T_asm("fuel_lines_engine", "Fuel lines of the injection system", e, None, (-1, 0, .3))
    R = .0040
    w = Vector((2.5350, -.1400, .5310))
    f0, f1 = Vector((XFD - .0730, YFD - .0200, FDZ + DZ + .0140)), Vector((XFD - .0730, YFD + .0260, FDZ + DZ + .0140))
    def nutted(nm, q, d):                                                                                 # noqa: E306
        T.bolt(nm, q, d, .016, a, h=.0130)
    E = lambda *p: tuple(to_engine(p))                                                                   # noqa: E731  places given in the car
    # 62 return: from the distributor through the clip 62B to a short pipe on a foot, there hose 201-05/4 begins. Its branch with a second nut is left out:
    # neither figure shows what it is joined to
    nutted("fl62_n", f0 + Vector((.0100, 0, 0)), (-1, 0, 0))
    qx, qy, qz = FUEL_RETURN
    hose("fl62", [f0 + Vector((-.0020, 0, 0)), f0 + Vector((-.0200, .0010, -.0050)), (2.4130, .2530, .7380), (2.4000, .2100, .7240), (2.3960, .0800, .7360), (2.3943, -.0280, .7395), (2.3940, -.0440, .7395), E(2.3458, -.0600, .7205), E(2.3460, -.0797, .7019), E(2.3466, -.0972, .6888), E(2.3515, -.1130, .6749), E(2.3630, -.1260, .6615), E(2.3755, -.1375, .6480), E(2.3890, -.1480, .6345), E(2.4030, -.1580, .6215), E(qx - .0025, qy + .0530, qz + .0020), E(qx, qy + .0380, qz)], .0050, a, mat="rubber_hose", seg=14)
    lib.tube("fl62_pipe", [E(qx, qy + .0500, qz), E(qx, qy + .0120, qz)], R, seg=14, mat="line_steel", asm=a, smooth=70)
    q0, q1 = Vector(E(qx, qy, qz)), Vector(E(qx, qy + .0140, qz))
    R17 = .0170 / math.sqrt(3)
    lib.lathe("fl62_n2", [(.0071, 0), (R17 * .94, 0), (R17, .0008), (R17, .0122), (R17 * .93, .0130), (R * 1.16, .0130), (R * 1.16, .0112), (.0071, .0112)], origin=q0, axis=q1 - q0, seg=6, closed=True, mat="zinc_yellow", asm=a, smooth=25)
    # its flat holder: down from the pipe, a foot with a hole on the front rail of the engine's tins [E]
    f = Vector(E(qx, qy + .0320, .5620))
    lbox("fl62_leg", Vector((q0.x, f.y, 0)), (1, 0, 0), (0, 1, 0), (-.0048, .0048), (-.0010, .0010), (f.z + .0010, q0.z - R + .0004), n=(0, 0, 1), mat="zinc_yellow", asm=a, bevel=.0003)
    T.pl("fl62_foot", lib.rect2d(-.0048, .0048, -.0210, .0010, .002), Vector((q0.x, f.y, f.z)), (1, 0, 0), (0, 1, 0), 0, .0018, holes=[(0, -.0120, .0028)], mat="zinc_yellow", asm=a)
    T.bolt("fl62_foot_bolt", f + Vector((0, -.0120, .0018)), (0, 0, 1), .0080, a, h=.0035, shank=.0025, L=.0100)
    # 63 supply: one arm to the cold start valve, the other on to the filter in the corner of the engine bay
    nutted("fl63_n", f1 + Vector((.0100, 0, 0)), (-1, 0, 0))
    c = Vector((2.4750, .0150, .6560)) + Vector((-.0580, .0160, 0))
    st, l = banjo("fl63_banjo", c, (0, 1, 0), a, (-1, 0, .25))
    hose("fl63", [f1 + Vector((-.0020, 0, 0)), f1 + Vector((-.0200, -.0010, -.0060)), (2.4150, .2980, .7340), (2.3980, .2700, .7180), (2.3900, .2000, .7060), (2.3860, .1300, .6950), (2.3880, .0650, .6780), st + l * .0200, st], R, a, seg=12)
    j = f1 + Vector((-.0200, -.0010, -.0040))
    lib.sphere("fl63_joint", j, .0066, mat="zinc_yellow", asm=a)
    fx, fy, fz = FILTER_TOP
    hose("fl63_feed", [j, j + Vector((-.0100, -.0120, .0010)), (2.4060, .2700, .7540), (2.3960, .2000, .7560), (2.3940, .0900, .7620), E(2.3640, -.0100, .7560), E(2.3610, -.0700, .7600), E(2.3600, -.1500, .7700), E(2.3500, -.2500, .7920), E(2.3370, -.3500, .8100), E(2.3370, -.4450, .8080), E(2.3510, -.4870, .8270), E(2.3780, -.5070, .8580), E(2.4200, -.5090, .8760), E(2.4700, -.5030, .8815), E(2.5050, -.4960, .8800), E(fx - .0025, fy, fz + .0300), E(fx, fy, fz + .0190), E(fx, fy, fz + .0120)], .0050, a, mat="rubber_hose", seg=14)
    q0, q1 = Vector(E(fx, fy, fz)), Vector(E(fx, fy, fz + .0140))
    lib.lathe("fl63_n2", [(.0071, 0), (R17 * .94, 0), (R17, .0008), (R17, .0122), (R17 * .93, .0130), (.0052, .0130), (.0052, .0112), (.0071, .0112)], origin=q0, axis=q1 - q0, seg=6, closed=True, mat="zinc_yellow", asm=a, smooth=25)
    # 51 control pressure pipe and 61 return line between distributor and warm-up regulator
    for nm, i, q, j in (("fl51", 4, w + Vector((-.0180, .0040, .0520)), 0), ("fl61", 5, w + Vector((-.0020, .0020, .0520)), 1)):
        s0, l0 = banjo(nm + "_b0", port(i) + Vector((0, 0, .0072)), (0, 0, 1), a, (-1, -.55 - .1 * j, 0))
        s1, l1 = banjo(nm + "_b1", q, (0, 0, 1), a, (-1, .25, 0))
        hose(nm, [s0, s0 + l0 * .0200, (2.4410, .2120 - .012 * j, .8420 + .0005 * j), (2.4140, .1640 + .008 * j, .8060 - .012 * j), (2.4100, .0800, .7340 - .014 * j), (2.4060, -.0400, .7100 - .014 * j), (2.3985, -.1100, .6620 - .010 * j), (2.4420, -.1400 + .008 * j, .6050), s1 + l1 * .0200, s1], R, a, seg=12)
    # 62A bracket and 62B clip
    # its own bolt goes into the front wall of the housing beside the plug 31 [E]
    xw, yb = 2.4750, -.0280
    T.pl("fl62A", lib.rect2d(-.0080, .0080, .6760, .6985, .003), (xw, yb, 0), (0, 1, 0), (0, 0, 1), 0, .0015, holes=[(0, .6850, .0033)], n=(-1, 0, 0), mat="zinc_yellow", asm=a)
    lib.box("fl62A_arm", 2.4005, xw - .0015, yb - .0080, yb + .0080, .6970, .6985, mat="zinc_yellow", asm=a, bevel=.0002)
    T.pl("fl62A_leg", lib.rect2d(-.0080, .0080, .6985, .7490, .003), (2.4020, yb, 0), (0, 1, 0), (0, 0, 1), 0, .0015, holes=[(0, .7303, .0022)], n=(-1, 0, 0), mat="zinc_yellow", asm=a)
    T.bolt("fl62C", (xw - .0015, yb, .6850), (-1, 0, 0), .010, a, washer=.0058, shank=.0029, L=.0150, h=.0040)
    comb("fl62B", (2.4005, yb, .7303), (0, 0, 1), (-1, 0, 0), a)


def vacuum(e):
    """11, 11A, 12A, 13..13C, 14, 16, 17 small hoses between throttle body, limiter and warm-up regulator; 33..36 brake servo."""
    a = T_asm("vacuum_hoses", "Vacuum hoses", e, None, (-1, -.4, .2))
    c = Vector((XTH, YTH, DZ))
    v = Vector((2.4320, -.1080, .6860))
    n1 = c + Vector((-.0550, .0158, .7200)) + Vector((-1, .23, 0)).normalized() * .0150
    n2 = c + Vector((-.0435, -.0435, .7380)) + Vector((-1, -1, 0)).normalized() * .0150
    hose("vh_11", [n1 + Vector((.0120, -.0027, 0)), n1 + Vector((-.0150, .0034, -.0010)), (2.4260, .0060, .7100), (2.4200, -.0150, .6880), (2.4220, -.0450, .6780), v + Vector((-.0080, .0360, -.0100)), v + Vector((-.0040, .0180, -.0100))], .0070, a)
    # 11A is cut for the cruise control: short piece 41, tee 39, piece 40 [907-00]
    k = T_asm("cruise_tee", "Tee of the cruise control", a, {"Hoses": "9 x 15 and 4.5 x 9.5 mm"}, (-1, -.6, 0))
    Q, N_, A_ = Vector(CR_TEE), Vector(CR_TEE_N).normalized(), Vector(CR_TEE_A).normalized()
    lib.lathe("cr_39", [(0, -.0250), (.0042, -.0250), (.0051, -.0180), (.0044, -.0176), (.0051, -.0120), (.0046, -.0100), (.0060, -.0095), (.0060, .0110), (.0045, .0120), (.0045, .0130), (.0024, .0132), (.0026, .0180), (.0023, .0184), (.0026, .0260), (.0018, .0290), (0, .0290)], origin=Q, axis=A_, seg=28, mat="plastic_black", asm=k)
    lib.lathe("cr_39b", [(0, .0020), (.0060, .0020), (.0060, .0095), (.0046, .0100), (.0051, .0120), (.0044, .0176), (.0051, .0180), (.0042, .0250), (0, .0250)], origin=Q, axis=N_, seg=28, mat="plastic_black", asm=k)
    hose("cr_41", [n2 + Vector((.0090, .0090, 0)), n2 + Vector((-.0060, -.0060, 0)), (2.4530, -.1070, .7395), Q + N_ * .0300, Q + N_ * .0100], .0075, k)
    hose("cr_40", [Q - A_ * .0100, Q - A_ * .0300, (2.4590, -.1420, .6640), (2.4480, -.1400, .6400), v + Vector((0, -.0060, -.0560)), v + Vector((0, 0, -.0330))], .0075, k)
    ear_clip("vh_12a", n1, (-1, .23, 0), .0071, a)
    ear_clip("vh_12b", n2, (-1, -1, 0), .0076, a)
    ear_clip("vh_12c", v + Vector((-.0065, .0270, -.0100)), (-.23, 1, 0), .0071, a, to=(-1, 0, 0))
    ear_clip("vh_12d", v + Vector((0, 0, -.0370)), (0, 0, -1), .0076, a, to=(0, -1, 0))
    S = .0036
    t = Vector((2.4700, -.1950, .6900))                     # 14 T-piece
    lib.cyl("vh_14", t - Vector((.0250, 0, 0)), t + Vector((.0250, 0, 0)), .0024, seg=14, mat="plastic_black", asm=a)
    lib.cyl("vh_14b", t, t + Vector((0, 0, -.0180)), .0024, seg=14, mat="plastic_black", asm=a)
    lib.sphere("vh_14c", t, .0042, seg=16, rings=8, mat="plastic_black", asm=a)
    hose("vh_13A", [v + Vector((0, 0, .0450)), v + Vector((0, 0, .0600)), v + Vector((-.0050, -.0200, .0720)), v + Vector((-.0050, -.0600, .0500)), t + Vector((-.0350, 0, .0040)), t + Vector((-.0150, 0, 0))], S, a, seg=12)
    hose("vh_13", [t + Vector((.0150, 0, 0)), t + Vector((.0350, 0, .0040)), (2.5250, -.1880, .7060), (2.5400, -.1500, .7250), (2.5460, -.1000, .7240), c + Vector((.0250, -.0370, .7180))], S, a, seg=12)
    w = Vector((2.5350, -.1400, .5310))
    k = Vector((2.4840, -.2150, .6000))                     # 17 reducing socket
    lib.lathe("vh_17", [(0, 0), (.0026, 0), (.0026, .0130), (.0055, .0135), (.0055, .0200), (.0042, .0205), (.0042, .0370), (0, .0370)], origin=k, axis=(0, .3, -1), seg=18, mat="plastic_black", asm=a)
    ka = Vector((0, .3, -1)).normalized()
    hose("vh_13B", [t + Vector((0, 0, -.0080)), t + Vector((0, -.0020, -.0300)), k - ka * .0220 + Vector((.006, 0, 0)), k + ka * .0100], S, a, seg=12)
    hose("vh_16", [k + ka * .0230, k + ka * .0400, (2.4950, -.1960, .5520), (2.5400, -.1980, .5540), (2.5680, -.1840, .5850), w + Vector((.0170, -.0070, .0700)), w + Vector((.0170, -.0050, .0430))], .0058, a, seg=14)
    ear_clip("vh_15", w + Vector((.0170, -.0050, .0500)), (0, 0, 1), .0059, a, to=(1, 0, 0), w=.0060)
    hose("vh_13C", [w + Vector((-.0400, -.0120, .0200)), w + Vector((-.0555, -.0125, .0205)), w + Vector((-.0575, -.0200, .0380)), (2.4800, -.1850, .5950), (2.4860, -.2080, .6110), k + Vector((0, 0, .0060)), k + Vector((0, 0, -.0010))], S, a, seg=12)
    # red braided hose, 3.2 x 7: throttle body to the vacuum unit of the distributor [K 999 239 020 40; F 200, BaT-165 no. 258]
    r = T_asm("advance_hose", "Vacuum advance hose", e, {"Size": "3.2 x 7 mm"}, (0, -1, .2))
    hose("vh_red", [THR_N3, THR_N3 + Vector((.0040, -.0130, 0)), (2.5760, -.1500, .7060), (2.6000, -.1850, .7050), (2.6600, -.2100, .6960), (2.7300, -.2620, .6800), (2.7900, -.2660, .6830), (2.8300, -.2760, .6950), (2.8650, -.2970, .6830), (2.8900, -.3045, .6660), (2.9200, -.3045, .6430), (2.9500, -.2970, .6160), (2.9700, -.2870, .5900), (2.9850, -.2840, .5600), (2.9950, -.2680, .5250), (2.9990, -.2400, .5080), VAC + Vector((-.0010, -.0110, .0022)), VAC + Vector((0, .0120, .0020))], .0035, r, mat="hose_red", seg=12)      # [F 198, 200: left of the coil and its leads]
    # 33 union, 35 hose, 34 connection for the brake servo
    b = T_asm("brake_vacuum_hose", "Vacuum hose of the brake servo", e, None, (-.3, -1, 0))
    p = Vector((2.5200, Y0, .6720))                         # on the left end of the plenum [F Pelican]
    d = Vector((0, -1, 0))
    lib.lathe("bv_33", [(0, -.0100), (.0060, -.0100), (.0060, 0), (.0065, 0), (.0065, .0060), (.0110, .0060), (.0110, .0190), (.0070, .0200), (.0070, .0300), (.0065, .0560), (0, .0560)], origin=p, axis=d, seg=26, mat="zinc", asm=b)
    T.bolt("bv_33h", p + d * .0070, d, .019, b, h=.0110)
    q = p + d * .0400
    hose("bv_35", [q, q + d * .0250, (2.5170, -.1800, .6670), (2.5070, -.2300, .6530), (2.4680, -.2820, .6400), (2.4393, -0.2992, 0.6209), (2.4094, -0.3017, 0.5938), (2.3795, -0.3045, 0.5668), (2.3800, -.3100, .5250)], .0095, b, seg=18)
    for i_, m_ in enumerate((Vector((2.4141, -0.3013, 0.5981)), Vector((2.3958, -0.3030, 0.5815)))):       # grommets where the hose passes the cross member [E]
        d_ = (Vector((2.4393, -0.2992, 0.6209)) - Vector((2.3795, -0.3045, 0.5668))).normalized()
        lib.ring(f"bv_grommet{i_}", m_ - d_ * .0060, m_ + d_ * .0060, .0124, .0096, seg=32, mat="rubber", asm=b)
    worm("bv_36a", q + d * .0080, d, .0097, b, to=(0, 0, 1))
    m, g = Vector(VAC34), Vector(VAC34_D).normalized()
    lib.lathe("bv_34", [(0, -.0040), (.0044, -.0040), (.0044, -.0200), (.0060, -.0200), (.0060, .0040), (.0085, .0050), (.0085, .0090), (.0060, .0100), (.0060, .0300), (.0044, .0300), (.0044, .0140), (0, .0140)], origin=m, axis=g, seg=22, mat="zinc", asm=b)
    worm("bv_36b", m - g * .0080, g, .0097, b, to=(-1, 0, 0))


def linkage(e):
    a = T_asm("throttle_linkage", "Throttle linkage", e, None, (0, -.3, 1))
    o = Vector((2.6535, -.1450, .5316))
    P = [T.pl("k_b", [(-.0300, -.0320), (.0320, -.0320), (.0420, .0100), (.0320, .0320), (-.0260, .0320), (-.0420, .0050)], o, (1, 0, 0), (0, 1, 0), 0, .0055, r=.0060, bevel=0)]
    for u in (-.0300, .0220):
        P.append(T.pl("k_e", hull(lib.circle2d(0, .0420, .0105, 20) + [(-.0160, .0020), (.0160, .0020)]), o + Vector((u, -.0100, 0)), (0, 1, 0), (0, 0, 1), 0, .0100, n=(1, 0, 0), bevel=0))
    seat = ((-.0320, .0040), (.0300, .0220), (.0240, -.0240))
    for u, v in seat:
        P.append(lib.cyl("k_s", o + Vector((u, v, 0)), o + Vector((u, v, .0120)), .0085, seg=20))
    cut = [lib.cyl("cut_kb", o + Vector((-.0500, -.0100, .0420)), o + Vector((.0500, -.0100, .0420)), .0062, seg=22)]
    cut += [lib.cyl("cut_ks", o + Vector((u, v, -.01)), o + Vector((u, v, .03)), .0033, seg=14) for u, v in seat]
    T.cast("tl_64", P, a, "calliper", voxel=.0011, it=4, cut=cut)
    for i, (u, v) in enumerate(seat):
        T.allen(f"tl_s{i}", o + Vector((u, v, .0120)), (0, 0, 1), .0050, a, h=.0060, washer=.0062, L=.0180)
    y, z = o.y - .0100, o.z + .0420
    for i, x in enumerate((o.x - .0310, o.x + .0330)):      # 65 bearing sleeves
        q = 1 if i else -1
        lib.ring(f"tl_65{i}", (x, y, z), (x - q * .0090, y, z), .0061, .0041, seg=24, mat="tank_plastic", asm=a)
        lib.ring(f"tl_65f{i}", (x, y, z), (x + q * .0015, y, z), .0085, .0041, seg=24, mat="tank_plastic", asm=a)
    lib.cyl("tl_66", (o.x - .0360, y, z), (o.x + .0420, y, z), .0040, seg=20, mat="steel", asm=a)
    f = Vector((o.x - .0365, y, z))
    e1, e2 = Vector((0, -.80, .60)), Vector((0, -.85, -.53))
    T.pl("tl_66l", hull(lib.circle2d(0, 0, .0080, 18) + lib.circle2d(-.0400, .0000, .0058, 14) + lib.circle2d(.0135, -.0020, .0050, 14)), f, (0, 1, 0), (0, 0, 1), 0, .0030, n=(-1, 0, 0),
         holes=[(.0135, -.0020, .0021)], bevel=.0004, mat="zinc_yellow", asm=a)
    b0 = f + Vector((-.0030, -.0400, 0))
    k0 = .0100                                              # length of the ball pin
    lib.sphere("tl_ball0", b0 + Vector((-k0, 0, 0)), .0042, seg=18, rings=10, mat="steel", asm=a)
    lib.cyl("tl_ballp0", b0, b0 + Vector((-k0 + .0010, 0, 0)), .0026, seg=12, mat="steel", asm=a)
    g = Vector((o.x + .0380, y, z))
    T.pl("tl_68", hull(lib.circle2d(0, 0, .0075, 18) + lib.circle2d(-.0420, .0000, .0055, 14)), g, (0, 1, 0), (0, 0, 1), 0, .0030, n=(1, 0, 0), mat="zinc_yellow", asm=a)
    T.nut("tl_70", g + Vector((.0030, 0, 0)), (1, 0, 0), .013, a, h=.0065, bore=.0040)
    b1 = g + Vector((0, -.0420, 0))                         # ball for the rod from the gearbox
    lib.sphere("tl_ball1", b1 + Vector((-k0, 0, 0)), .0042, seg=18, rings=10, mat="steel", asm=a)
    lib.cyl("tl_ballp1", b1, b1 + Vector((-k0 + .0010, 0, 0)), .0026, seg=12, mat="steel", asm=a)
    # 72 pull rod up to the lever of the throttle, between the pipes of cylinders 2 and 3
    p0 = b0 + Vector((-k0, 0, 0))
    p1 = Vector((XTH + .0520, YTH - .0820, .7440 + DZ))
    d = (p1 - p0).normalized()
    b = T_asm("pull_rod", "Throttle pull rod", a, None, (0, -1, .3))
    lib.cyl("pr_72", p0 + d * .0120, p1 - d * .0120, .0030, seg=14, mat="zinc", asm=b)
    for i, (p, s) in enumerate(((p0, 1), (p1, -1))):
        lib.lathe(f"pr_c{i}", [(0, -.0055), (.0050, -.0050), (.0066, -.0010), (.0066, .0030), (.0045, .0080), (.0045, .0190), (0, .0190)], origin=p, axis=d * s, seg=22, mat="zinc", asm=b)
        T.nut(f"pr_n{i}", p + d * s * .0190, d * s, .009, b, h=.0040, bore=.0031)
    # 73 return spring, 113 long: from the tail of lever 66 to the first nut of the crankcase seam [E: the far end is not in the sources]
    s = T_asm("linkage_spring", "Return spring", a, None, (0, -.5, 1))
    pull_spring("tl_73", f + Vector((-.0015, .0135, -.0020)), (1, 0, 0), .0012, Vector((2.6360, -.0291, .5340)), (0, 1, 0), .0068, s, body=(.42, .84))


def pull_spring(name, c0, n0, r0, c1, n1, r1, asm, r=.0042, wire=.00065, body=(.3, .8), turns=26, mat="steel"):
    """Extension spring between two holes or pins: centres, their axes and the radii of the end loops."""
    c0, c1 = Vector(c0), Vector(c1)
    d = (c1 - c0).normalized()

    def loop(c, n, rl, out):
        n = Vector(n)
        o = (out - n * out.dot(n)).normalized()              # away from the spring
        w = n.cross(o)
        return [c + (o * math.cos(t) + w * math.sin(t)) * rl for t in np.linspace(math.radians(150), math.radians(-95), 15)]

    u = d.cross(Vector((0, 0, 1))).normalized()
    v = d.cross(u)
    a0, a1 = c0.lerp(c1, body[0]), c0.lerp(c1, body[1])
    coil = [a0.lerp(a1, t) + (u * math.cos(2 * math.pi * turns * t) + v * math.sin(2 * math.pi * turns * t)) * r for t in np.linspace(0, 1, turns * 16 + 1)]
    P = loop(c0, n0, r0, -d) + [c0.lerp(a0, .35), a0 - d * .0030] + coil + [a1 + d * .0030, a1.lerp(c1, .6)] + loop(c1, n1, r1, d)[::-1]
    lib.tube(name, [tuple(p) for p in P], wire, seg=8, mat=mat, asm=asm)


# ---------------------------------------------------------------------------------------- 108-10 heater blower
XB, ZB = 2.5200, .8000                                      # axis of the blower, across the car [F 198 + 250]


def blower(e):
    a = T_asm("heater_blower", "Heater blower", e, {"Role": "warm air when the engine idles"}, (0, -.6, .8))
    y0, y1 = -.3170, -.2680
    # scroll: spiral outline, outlet to the rear at the bottom
    sp = [(XB + (.0640 - .0130 * t) * math.cos(math.radians(-90 - 285 * t)), ZB + (.0640 - .0130 * t) * math.sin(math.radians(-90 - 285 * t))) for t in np.linspace(0, 1, 44)]
    out = [(XB + .0640, ZB - .0640)] + sp + [(XB + .0450, ZB - .0310), (XB + .0640, ZB - .0310)]
    P = [lib.prism("b_s", out, "XZ", y0, y1, bevel=.006)]
    P.append(lib.cyl("b_i", (XB, y0 - .0200, ZB), (XB, y0 + .0100, ZB), .0405, seg=44))
    P.append(lib.cyl("b_m", (XB, y1 - .0060, ZB), (XB, y1 + .0060, ZB), .0530, seg=56))
    cut = [lib.cyl("cut_bi", (XB, y0 - .0300, ZB), (XB, y1 - .0040, ZB), .0360, seg=44), lib.box("cut_bo", XB + .0300, XB + .0800, y0 + .0060, y1 - .0060, ZB - .0590, ZB - .0360),
           lib.cyl("cut_bs", (XB, y1 - .0100, ZB), (XB, y1 + .0100, ZB), .0060, seg=24)]
    T.cast("hb_scroll", P, a, "plastic_black", voxel=.0014, it=4, cut=cut)
    # wheel: hub and a disc at the motor that carries the blades; it sits on the shaft of the motor
    lib.lathe("hb_wheel", [(0, 0), (.0110, 0), (.0130, .0020), (.0130, .0300), (.0340, .0300), (.0340, .0316), (0, .0316)], origin=(XB, y0 + .0100, ZB), axis=(0, 1, 0), seg=44, mat="plastic_black", asm=a)
    lib.cyl("hb_shaft", (XB, y1 - .0078, ZB), (XB, y1 + .0061, ZB), .0030, seg=18, mat="steel", asm=a)
    for i in range(26):
        t = 2 * math.pi * i / 26
        q = Vector((XB + .0300 * math.cos(t), 0, ZB + .0300 * math.sin(t)))
        n = Vector((math.cos(t + .9), 0, math.sin(t + .9)))
        lbox(f"hb_bl{i}", q, n, (0, 1, 0), (-.0040, .0040), (y0 + .0100, y1 - .0089), (-.0004, .0004), mat="plastic_black", asm=a, bevel=0)
    lib.lathe("hb_motor", [(0, 0), (.0530, 0), (.0530, .0022), (.0480, .0030), (.0400, .0055), (.0375, .0090), (.0375, .0960), (.0350, .1000), (.0140, .1010), (.0140, .1050), (0, .1050)], origin=(XB, y1 + .0060, ZB), axis=(0, 1, 0), seg=52, mat="zinc", asm=a)
    lib.cyl("hb_mcap", (XB, -.1600, ZB), (XB, -.1570, ZB), .0120, seg=24, mat="plastic_black", asm=a)
    for i in range(4):
        t = math.radians(45 + 90 * i)
        T.bolt(f"hb_1A{i}", (XB + .0470 * math.cos(t), y1 + .0092, ZB + .0470 * math.sin(t)), (0, 1, 0), .0080, a, h=.0040)
    lbox("hb_socket", Vector((XB + .0370, -.2420, ZB - .0170)), Vector((0, 1, 0)), Vector((1, 0, -.25)).normalized().cross(Vector((0, 1, 0))), (-.0075, .0075), (-.0048, .0048), (-.0140, .0004), n=Vector((1, 0, -.25)).normalized(), mat="plastic_black", asm=a, bevel=.0006)      # the plug sits on it
    plug2("hb_plug", (XB + .0370, -.2420, ZB - .0170), (1, 0, -.25), a, up=(0, 1, 0), mat="tape_white")
    # 2 bracket on the studs of the pipes 2 and 3, 3 clamp round the motor
    b = T_asm("blower_bracket", "Heater blower bracket", e, None, (0, -.3, 1))
    z = .6640
    T.pl("bb_base", [(2.5280, -.2850), (2.6680, -.2850), (2.6680, -.2480), (2.5600, -.2400), (2.5280, -.2400)], (0, 0, z), (1, 0, 0), (0, 1, 0), .0012, .0032, holes=[(2.5450, -.2660, .0043), (2.6520, -.2660, .0043)], r=.0060, mat="zinc_yellow", asm=b)
    for i, x in enumerate((2.5450, 2.6520)):
        p = Vector((x, -.2660, .6620 if i else .6637))
        lib.ring(f"bb_17{i}", p, (x, -.2660, z + .0012), .0130, .0042, seg=30, mat="rubber", asm=b)
        T.nut(f"bb_6{i}", (x, -.2660, z + .0032), (0, 0, 1), .013, b, h=.0065, bore=.0041, washer=.0083)
    T.pl("bb_up", [(-.2840, z + .0012), (-.2400, z + .0012), (-.2080, ZB - .0440), (-.2080, ZB - .0385), (-.2420, ZB - .0385), (-.2420, ZB - .0440)], (2.5300, 0, 0), (0, 1, 0), (0, 0, 1), 0, .0020, n=(-1, 0, 0), mat="zinc_yellow", asm=b)
    T.pl("bb_web", [(2.5300, z + .0020), (2.5600, z + .0020), (2.5320, ZB - .0500), (2.5300, ZB - .0500)], (0, -.2420, 0), (1, 0, 0), (0, 0, 1), 0, .0018, n=(0, -1, 0), mat="zinc_yellow", asm=b)
    ys = (-.2350, -.2150)
    G = [[(XB + .0382 * math.cos(t), y, ZB + .0382 * math.sin(t)) for y in ys] for t in np.linspace(math.radians(-140), math.radians(-32), 16)]
    sheet("bb_saddle", G, .0016, "zinc_yellow", b, up=(0, 0, -1))
    d = Vector((.42, 0, .91)).normalized()
    # the clamp lies on the motor, at the bottom over the saddle; open between its two lugs
    sm = lambda x: max(0.0, min(1.0, x)) ** 2 * (3 - 2 * max(0.0, min(1.0, x)))                                # noqa: E731
    G = []
    for t in np.linspace(math.atan2(.91, .42) + .0040 / .0385, math.atan2(.91, .42) + 2 * math.pi - .0040 / .0385, 72):
        q = abs(math.degrees(t) - 274)                                                                         # from the middle of the saddle
        r = .0387 + .0022 * (1 - sm((q - 55) / 26))
        G.append([(XB + r * math.cos(t), y, ZB + r * math.sin(t)) for y in (-.2230, -.2110)])
    sheet("bb_3", G, .0010, "zinc_yellow", b)
    u = Vector((d.z, 0, -d.x))
    for q in (-1, 1):
        lbox(f"bb_3e{q}", Vector((XB, -.2170, ZB)) + d * .0379 + u * (q * .0040), (0, 1, 0), d, (-.0060, .0060), (0, .0160), (-.0008, .0008), n=u, mat="zinc_yellow", asm=b)
    T.bolt("bb_3b", Vector((XB, -.2170, ZB)) + d * .0500 + u * .0050, u, .010, b, h=.0050, washer=.0062, shank=.0030, L=.0120)
    T.nut("bb_3n", Vector((XB, -.2170, ZB)) + d * .0500 - u * .0050, -u, .010, b, h=.0050, bore=.0031)
    # 4 distributing piece
    c = T_asm("heater_distributor", "Warm air distributing piece", e, {"Material": "black plastic"}, (.3, -1, 0))
    m0, m1 = Vector(DIST_R), Vector(DIST_L)
    d0, d1 = Vector(DIST_RD).normalized(), Vector(DIST_LD).normalized()
    ym = (y0 + y1) / 2
    P = [lib.box("p_i", XB + .0650, XB + .0760, y0 - .0020, y1 + .0020, ZB - .0720, ZB - .0280, bevel=.004)]
    P.append(T.spine("p_b", [((XB + .0700, ym, ZB - .0500), .0240, .0190), ((2.6080, ym - .0080, ZB - .0560), .0270, .0240), ((2.6240, -.3150, .7320), .0290, .0300), (m1 - d1 * .0200, .0272, .0272), (m1, .0270, .0270)], n=2.6, k=32, up=(0, 0, 1)))
    P.append(T.spine("p_r", [((2.6000, ym + .0050, ZB - .0510), .0240, .0230), ((2.6300, -.2700, .7480), .0290, .0270), (m0 - d0 * .0230, .0272, .0272), (m0, .0270, .0270)], n=2.2, k=32, up=(0, 0, 1)))
    cut = [lib.cyl("cut_p0", m1 + d1 * .01, m1 - d1 * .0300, .0250, seg=36), lib.cyl("cut_p1", m0 + d0 * .01, m0 - d0 * .0300, .0250, seg=36), lib.box("cut_p2", XB + .0500, XB + .0800, y0 + .0040, y1 - .0040, ZB - .0640, ZB - .0340)]
    T.cast("hd_body", P, c, "plastic_black", voxel=.0014, it=5, cut=cut)
    for i, (yy, s) in enumerate(((y0 - .0020, -1), (y1 + .0020, 1))):
        T.bolt(f"hd_5{i}", (XB + .0700, yy, ZB - .0500), (0, s, 0), .0070, c, h=.0026)
    # 8 corrugated hose to the hot air socket, clamps 9
    h = T_asm("blower_hose", "Warm air hose to the fan", e, {"Diameter": "91 mm"}, (0, -1, .2))
    m, n = Vector(MOUTH), Vector(MOUTH_D).normalized()
    P = [(XB, y0 - .0210, ZB), (XB, y0 - .0400, ZB - .0010), (XB + .0120, -.3830, .7900), (2.5450, -.4000, .7660), (2.5750, -.4050, .7320), (2.6150, -.4155, .6980), (2.6800, -.4300, .6750), (2.7600, -.4070, .6620), m + n * .0300, m + n * .0040, m + n * .0005]
    flex("bh_8", P, .0445, h, "plastic_black", pitch=.0056, depth=.0032, seg=44)
    worm("bh_9a", (XB, y0 - .0260, ZB), (0, 1, 0), .0446, h, to=(.7, 0, -.7), mat="zinc_yellow")
    worm("bh_9b", m + n * .0055, n, .0446, h, to=(.6, 0, .8), mat="zinc_yellow")


# ------------------------------------------------------------------------------- 108-10 heater hoses
DIST_R, DIST_RD = (2.6900, -.2430, .7380), (.93, .16, -.30)          # mouth for hose 13 [F 198 + 250]
DIST_L, DIST_LD = (2.6330, -.3400, .6950), (.18, -.10, -.97)         # mouth for hose 10 [F 250]
# hose 19 of the A/C version (ID 50) over the fan housing: outline fitted in two photos of cars without A/C (rest 3 .. 4 pixels) and drawn in by 5 mm;
# then between the fan housing and the compressor and under its plate [F BaT-165 253, 265], under the compressor [E]; hose 20 (ID 60) below tin 9
HOSE_19 = ((2.7801, -.2187, .7195), (2.8400, -.1650, .7270), (2.8690, -.0845, .7636), (2.8825, -.0019, .7800), (2.8720, .0803, .7696), (2.8720, .1350, .7370), (2.8760, .1620, .7000), (2.8880, .1700, .6550),
           (2.9070, .1690, .6150), (2.9250, .1700, .5890), (2.9450, .1822, .5650), (2.9580, .2030, .5480), (2.9630, .2320, .5425), (2.9630, .2750, .5415), (2.9610, .3200, .5310), (2.9560, .3620, .5150), (2.9470, .3930, .4920), (2.9395, .4095, .4650), (2.9383, .4142, .4460), (2.9384, .4163, .4290))
HOSE_20 = ((2.9385, .4175, .4180), (2.9390, .4200, .3950), (2.9400, .4170, .3650), (2.9350, .4040, .3250), (2.9300, .3830, .2980), (2.9335, .3690, .2885))
HOSE_L = ((2.6420, -.3500, .6450), (2.6750, -.3650, .6050), (2.7280, -.3850, .5830), (2.8000, -.4080, .5780), (2.8700, -.4080, .5640), (2.9180, -.4020, .5250), (2.9310, -.4080, .4780), (2.9310, -.4095, .4500), (2.9305, -.4155, .4300), (2.9320, -.4200, .4100), (2.9372, -.4200, .3950))


def fabric(name, P, asm, pitch=.0040, depth=.0012, r=.0315):
    """Fabric hose ID 60 over a wire spiral."""
    Q = resample(np.array(T.smooth_path(P, 12)), 600)
    L = float(np.linalg.norm(Q[1:] - Q[:-1], axis=1).sum())
    n = int(L / pitch) * 2 + 1
    Q = resample(Q, n)
    lib.tube(name, [tuple(q) for q in Q], [r - depth * (i % 2) for i in range(n)], seg=40, mat="hose_tan", asm=asm, smooth=80)
    return Q


def heater_hoses(e):
    """10/L warm air hose ID 60 with two clamps 12; right side of the A/C version: socket 18, hose 19 ID 50, socket 18A, hose 20 ID 60, six clamps, two of them on the fan housing."""
    m, d = Vector(DIST_L), Vector(DIST_LD).normalized()
    a = T_asm("heater_hose_L", "Heater hose, left", e, {"Diameter": "60 mm", "Length": "460 mm"}, (0, -1, .5))
    Q = fabric("hhL_hose", [m - d * .0150, m, m + d * .0200, *HOSE_L], a)
    worm("hhL_12a", m - d * .0080, d, .0318, a, to=(-1, .2, -.2), w=.0090, mat="zinc_yellow")
    q, t = Vector(Q[-1]), Vector(Q[-1] - Q[-4]).normalized()
    worm("hhL_12b", q - t * .0110, t, .0318, a, to=(1, 0, .2), w=.0090, mat="zinc_yellow")

    m, d = Vector(DIST_R), Vector(DIST_RD).normalized()
    a = T_asm("heater_hose_R", "Heater hose, right", e, {"Diameter": "50 mm", "Version": "air conditioning"}, (.3, 0, 1))
    r = .0255
    Q = fabric("hhR_19", [m + d * .0230, m + d * .0330, m + d * .0500, *HOSE_19], a, r=r)
    me = lib.bpy.data.objects["hhR_19"].data                # the soft hose gives way to a bolt of the compressor's sump and to the pressure sender
    for c, n, dep, rad in (((2.9400, .1955, .5805), (0, .86, .48), .0088, .026), ((2.9270, .1690, .5540), (-.45, -.50, -.74), .0026, .020)):
        c, n = Vector(c), Vector(n).normalized()
        for v in me.vertices:
            q = (v.co - c).length / rad
            if q < 1:
                v.co -= n * dep * (1 - q * q) ** 1.5
    s = T_asm("heater_socket_R1", "Reducing socket", a, {"Diameter": "60 to 50 mm"}, tuple(-d))
    cup = [(.0317, -.0150), (.0317, .0110), (.0303, .0130), (.0262, .0170), (.0252, .0190), (.0252, .0460), (.0242, .0460), (.0242, .0190), (.0252, .0160), (.0300, .0110), (.0304, .0100), (.0304, -.0150)]
    lib.lathe("hhR_18", cup, origin=m, axis=d, seg=64, closed=True, mat="zinc", asm=s, smooth=40)
    worm("hhR_12a", m - d * .0060, d, .0320, s, to=(0, .75, .65), w=.0090, mat="zinc_yellow")
    worm("hhR_12b", Vector(Q[0]) + d * .0100, d, r + .0003, a, to=(0, .75, .65), w=.0090, mat="zinc_yellow")
    for i, y in enumerate((-.1180, .0720)):                 # clamps on the fan housing, screws on top [F BaT-165 253]
        S = Q[(Q[:, 2] > .70) & (Q[:, 0] > 2.79)]
        k = int(np.abs(S[:, 1] - y).argmin())
        c, t = Vector(S[k]), Vector(S[min(k + 3, len(S) - 1)] - S[k - 3]).normalized()
        worm(f"hhR_12{'cd'[i]}", c, t, r + .0003, a, to=(-.1, 0, 1), w=.0090, mat="zinc_yellow")
    b = T_asm("heater_hose_R2", "Heater hose, lower right", e, {"Diameter": "60 mm"}, (.2, .6, -1))
    H = fabric("hhR_20", HOSE_20, b)
    o, u = Vector(H[0]), Vector(H[0] - H[4]).normalized()      # up, out of hose 20
    s = T_asm("heater_socket_R2", "Reducing socket, lower", b, {"Diameter": "60 to 50 mm"}, (0, .3, 1))
    lib.lathe("hhR_18a", [(.0302, -.0220), (.0302, .0040), (.0262, .0080), (.0251, .0100), (.0251, .0300), (.0241, .0300), (.0241, .0095), (.0252, .0070), (.0290, .0030), (.0292, -.0220)], origin=o, axis=u, seg=64, closed=True, mat="zinc", asm=s, smooth=40)
    worm("hhR_12e", o - u * .0120, u, .0318, b, to=(1, 0, .2), w=.0090, mat="zinc_yellow")
    q, t = Vector(Q[-1]), Vector(Q[-1] - Q[-4]).normalized()
    worm("hhR_12f", q - t * .0090, t, r + .0003, a, to=(1, 0, .2), w=.0090, mat="zinc_yellow")
    q, t = Vector(H[-1]), Vector(H[-1] - H[-4]).normalized()
    worm("hhR_12g", q - t * .0110, t, .0318, b, to=(1, 0, .2), w=.0090, mat="zinc_yellow")


from .engine_fan import MOUTH, MOUTH_D                      # noqa: E402
from .engine_ignition import VAC                             # noqa: E402
THR_N3 = Vector((XTH + .0200, YTH - .0440, .7090 + DZ))


def build():
    e = root()
    housing(e)
    pipes(e)
    lid(e)
    filter_element(e)
    old = set(lib.bpy.data.objects)
    throttle(e)
    sensor(e)
    distributor(e)
    boot(e)
    for ob in set(lib.bpy.data.objects) - old:
        if ob.type == "MESH":
            ob.data.transform(Matrix.Translation((0, 0, DZ)))
    injection(e)
    auxiliaries(e)
    fuel_lines(e)
    vacuum(e)
    linkage(e)
    blower(e)
    heater_hoses(e)
