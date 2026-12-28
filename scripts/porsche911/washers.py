"""Porsche 911 SC (1983, USA): windshield washer 904-10 and headlamp washer 904-20.

The black plastic tank sits in the left front fender ahead of the wheel (photo BaT-162 no. 249), its filling hose runs over the wheel to the white lid beside the
fuel filler (no. 66). The table gives 32 x 25 x 710 for that hose, 4 x 1 for the thin ones, 10 x 16 for the headlamp washer. Windshield pump: on the lock transverse
panel near the battery (workshop manual, component locations). The headlamp pump stands in the recess of the tank as the figure 904-20 draws it; the same manual puts it on
the right side panel - the figure wins, noted in the audit.  Sizes [S] from the figures, +-20 %."""
import math
import numpy as np
from mathutils import Vector
from carkit import lib
from carkit.lib import Asm
from . import kit as T
from . import skins as K
from . import spec as C
from .elec_kit import F, block, inset, plug, rings, wire
from .fuel_tank import duct
from .engine_intake import hull, lbox
from .fuel_vent import barb, clamp, grommet, hose
from .trim import _pt

V = Vector
B = K.skin("B")
TANK, CLEAR, RUB = "plastic_black", "tank_plastic", "rubber_hose"
PUMP2 = V((-.5120, -.6750, .4120))                                  # headlamp pump: middle of the hole in the floor of the recess
NECK = V((-.4230, -.6860, .5868))                                   # threaded neck
FILL = V((-.3860, -.6230, .5880))                                   # filling neck
LUG = V((-.4430, -.6300, .5830))                                    # lug between them
STOP = V((-.6500, -.6300, .4380))                                   # drain nipple in front with stopper 1A


# ---------------------------------------------------------------- tank
def sec(x, yo, yi, z0, z1, r, d=0.0):
    return [(x, y, z) for y, z in lib.rect2d(yo + d, yi - d, z0 + d, z1 - d, max(r - d, .003), 6)]


BODY = [(-.6500, -.6720, -.5880, .4060, .4740, .012), (-.6485, -.6745, -.5855, .4030, .4775, .015), (-.6440, -.6770, -.5835, .4005, .4805, .017), (-.6060, -.6900, -.5720, .3930, .4965, .018),
        (-.6000, -.6940, -.5660, .3930, .5015, .018), (-.5960, -.6950, -.5640, .3930, .5030, .018),
        (-.5925, -.6920, -.5670, .3960, .5000, .016), (-.5555, -.6920, -.5670, .3960, .5000, .016),       # groove for the strap
        (-.5520, -.6950, -.5640, .3930, .5030, .018), (-.4760, -.6950, -.5620, .3780, .5060, .018),
        (-.4730, -.6910, -.5660, .3815, .5020, .016), (-.4640, -.6910, -.5660, .3815, .5020, .016),       # second groove
        (-.4610, -.6970, -.5620, .3780, .5120, .018), (-.4460, -.7080, -.5590, .3780, .5740, .020), (-.4400, -.7110, -.5580, .3780, .5830, .021), (-.4300, -.7120, -.5580, .3780, .5850, .022),
        (-.3960, -.7120, -.5580, .3820, .5880, .022), (-.3860, -.7120, -.5580, .3980, .5880, .022), (-.3760, -.7120, -.5580, .4350, .5880, .022), (-.3660, -.7110, -.5590, .4720, .5880, .022),
        (-.3580, -.7090, -.5620, .5000, .5870, .022), (-.3535, -.7040, -.5680, .5180, .5830, .020), (-.3515, -.6990, -.5750, .5340, .5770, .018)]
WALL = .0030


def recess(name, d=0.0):
    """Niche in the outer side, round at its end, open to the fender [S]."""
    c, r = (PUMP2.x, PUMP2.y), .0330 + d
    P = [(c[0] - r, -.8000)] + [(c[0] - r * math.cos(t), c[1] + r * math.sin(t)) for t in np.linspace(0, math.pi, 25)] + [(c[0] + r, -.8000)]
    return lib.prism(name, P, "XY", PUMP2.z - d, .60)


def tank():
    a = Asm("washer_tank", "Washer fluid reservoir", "ancillaries", info={"Serves": "Windshield and headlamps", "Material": "Plastic"}, out=(-.5, -.6, -.6))
    o = lib.loft("washer_tank_body", [sec(*s) for s in BODY], mat=TANK, asm=a, smooth=50)
    T.safe_cut(o, [recess("cut_r")])
    # inside: the same shape 3 mm smaller round the niche, and the ways through the wall
    inn = lib.loft("cut_in", [sec(x + (WALL if i == 0 else -WALL if i == len(BODY) - 1 else 0), *s, d=WALL) for i, (x, *s) in enumerate(BODY)])
    T.safe_cut(inn, [recess("cut_r2", WALL)])
    z = V((0, 0, 1))
    T.safe_cut(o, [inn, lib.cyl("cut_1", NECK - z * .0200, NECK + z * .0100, .0105, seg=40), lib.cyl("cut_2", FILL - z * .0200, FILL + z * .0100, .0106, seg=40),
                   lib.cyl("cut_3", STOP + V((.0100, 0, 0)), STOP - V((.0100, 0, 0)), .0030, seg=20), lib.cyl("cut_4", PUMP2 - z * .0100, PUMP2 + z * .0100, .0088, seg=32)], keep=.02)
    # necks, hollow: threaded, bent and the nipple in front
    e = V((.34, .10, 1)).normalized()                               # filling neck 25 mm, bent towards the wheel
    ribs = [(.0135 + .0011 * (k % 2), .0030 + .00125 * k) for k in range(9)]
    nk = [lib.lathe("wt_n1", [(.0105, -.0010), (.0150, -.0010), (.0150, .0004), (.0135, .0016)] + ribs + [(.0132, .0148), (.0105, .0148)], origin=NECK, axis=z, seg=48, closed=True, mat=TANK, asm=a),
          lib.lathe("wt_n2f", [(.0106, -.0010), (.0180, -.0010), (.0180, .0010), (.0170, .0022), (.0106, .0022)], origin=FILL, axis=z, seg=48, closed=True, mat=TANK, asm=a)]
    k = V((.0040, .0010, .0190))
    L = np.array(T.smooth_path([FILL + z * .0010, FILL + z * .0100, FILL + k, FILL + k + e * .0170, FILL + k + e * .0400], 6))
    duct("wt_n2", L, .0126, .0106, a, TANK, seg=40)
    nk.append(a.objs[-1] if hasattr(a, "objs") else __import__("bpy").data.objects["wt_n2"])
    tip, ax = V(L[-1]), (V(L[-1]) - V(L[-2])).normalized()
    nk.append(lib.lathe("wt_n2b", [(.0122, -.0040), (.0126, -.0040), (.0137, -.0028), (.0137, -.0012), (.0126, 0), (.0122, 0)], origin=tip, axis=ax, seg=40, closed=True, mat=TANK, asm=a))
    nk.append(lib.lathe("wt_n3", [(.0030, -.0010), (.0052, -.0010), (.0052, .0140), (.0062, .0160), (.0052, .0190), (.0030, .0190)], origin=STOP, axis=(-1, 0, 0), seg=28, closed=True, mat=TANK, asm=a))
    o = lib.join("washer_tank_body", [o] + nk, a)
    # lug with the bolt hole, a web behind it
    f = F(LUG, (1, 0, 0), (0, 0, 1), (0, 1, 0))
    f.pl("washer_tank_lug", [(-.0170, -.0010), (.0170, -.0010), (.0110, .0240), (.0060, .0270), (-.0060, .0270), (-.0110, .0240)], -.0020, .0020, holes=[(0, .0160, .0033)], mat=TANK, asm=a, bevel=.0004)
    # 1A
    s = Asm("washer_tank_stopper", "Reservoir stopper", "ancillaries", parent=a, info={"Material": "Rubber"}, out=(-1, 0, 0))
    lib.lathe("washer_stopper", [(.0054, .0040), (.0062, .0040), (.0080, .0052), (.0082, .0205), (.0076, .0230), (0, .0236), (0, .0193), (.0050, .0192), (.0064, .0162), (.0054, .0142)], origin=STOP, axis=(-1, 0, 0), seg=32, mat="rubber", asm=s)
    # 5-7 bolt M6 x 20 through the lug into a bracket on the inner fender [body side E]
    b = Asm("washer_tank_bolt", "Reservoir bolt", "ancillaries", parent=a, info={"Bolt": "M6 x 20"}, out=(0, -1, .4))
    q = f(0, .0160, 0)
    lib.ring("washer_tank_washer", q - V((0, .0036, 0)), q - V((0, .0021, 0)), .0070, .0032, seg=32, mat="zinc", asm=b)
    lib.ring("washer_tank_lockring", q - V((0, .0052, 0)), q - V((0, .0037, 0)), .0056, .0032, seg=32, mat="zinc", asm=b)
    T.bolt("washer_tank_bolt", q - V((0, .0053, 0)), (0, -1, 0), .0100, b, mat="zinc", h=.0040, shank=.0030, L=.0200)
    k = Asm("washer_tank_bracket", "Reservoir bracket", "body", info={"Part of": "body"}, out=(0, 0, .3))
    yw = -.4900
    P = [(q.y + .0021, q.z - .0120), (q.y + .0021, q.z + .0120), (q.y + .0041, q.z + .0120), (q.y + .0041, q.z - .0100), (yw - .0022, q.z - .0100), (yw - .0022, q.z + .0120), (yw - .0002, q.z + .0120), (yw - .0002, q.z - .0120)]
    w = lib.prism("washer_tank_bracket", P, "YZ", q.x - .0130, q.x + .0130, mat="paint_inner", asm=k, bevel=.0003)
    T.safe_cut(w, [lib.cyl("cut_b", q, q + V((0, .0080, 0)), .0032, seg=24)])
    T.nut("washer_tank_bracket_nut", q + V((0, .0041, 0)), (0, 1, 0), .0100, k, h=.0050, bore=.0031)
    # 4 strap: a flat band round the groove, two feet below with a clamp screw
    g = Asm("washer_strap", "Reservoir strap", "ancillaries", parent=a, info={"Finish": "Zinc plated"}, out=(0, -.3, .8))
    x0, x1, t = -.5890, -.5590, .0016
    O = lib.rect2d(-.6940, -.5650, .3940, .5020, .0180, 8)
    I = lib.rect2d(-.6940 + t, -.5650 - t, .3940 + t, .5020 - t, .0164, 8)
    lib.loft("washer_strap_band", [[(x0, *p) for p in I], [(x0, *p) for p in O], [(x1, *p) for p in O], [(x1, *p) for p in I], [(x0, *p) for p in I]], cap=False, mat="zinc_yellow", asm=g, bevel=0)
    for i, y in enumerate((-.6470, -.6290)):
        h = F(V((-.5740, y, .3942)), (1, 0, 0), (0, 0, -1), (0, 1, 0))
        h.pl(f"washer_strap_foot{i}", [(-.0140, 0), (.0140, 0), (.0140, .0170), (.0100, .0210), (-.0100, .0210), (-.0140, .0170)], -.0010, .0010, holes=[(0, .0120, .0033)], mat="zinc_yellow", asm=g, bevel=.0002)
    s0 = V((-.5740, -.6480, .3822))
    T.bolt("washer_strap_bolt", s0, (0, -1, 0), .0100, g, mat="zinc", h=.0040, shank=.0030, L=.0300)
    T.nut("washer_strap_nut", s0 + V((0, .0202, 0)), (0, 1, 0), .0100, g, h=.0050, bore=.0031)
    return a, tip, ax


def pickup(a):
    """31-33 with the suction hose 2 and the foot valve 3 inside the tank. Returns the three nipples (tip, direction)."""
    p = Asm("washer_pickup", "Reservoir connection with suction hose", "ancillaries", parent=a, info={"Hose": "4 x 1 mm"}, out=(0, 0, 1))
    z = V((0, 0, 1))
    lib.lathe("washer_gasket", [(.0060, .0151), (.0140, .0151), (.0140, .0168), (.0060, .0168)], origin=NECK, axis=z, seg=48, closed=True, mat="rubber", asm=p)
    lib.lathe("washer_connector", [(0, .0060), (.0036, .0060), (.0036, .0110), (.0056, .0125), (.0056, .0169), (.0140, .0169), (.0140, .0185), (.0096, .0192), (.0092, .0330), (.0078, .0344), (0, .0346)], origin=NECK, axis=z, seg=48, mat=TANK, asm=p)
    q = NECK
    star = [(q.x + r * math.cos(t), q.y + r * math.sin(t)) for k in range(36) for r, t in ((.0164, 2 * math.pi * (k + .05) / 36), (.0172, 2 * math.pi * (k + .25) / 36), (.0172, 2 * math.pi * (k + .55) / 36), (.0164, 2 * math.pi * (k + .75) / 36))]
    ring = lib.prism("washer_cap", star, "XY", q.z + .0010, q.z + .0215, holes=[lib.circle2d(q.x, q.y, .0149, 48)], mat=TANK, asm=p, bevel=0)
    top = lib.lathe("washer_cap_top", [(.0098, .0195), (.0160, .0195), (.0164, .0200), (.0164, .0222), (.0152, .0234), (.0098, .0234)], origin=q, axis=z, seg=72, closed=True, mat=TANK, asm=p)
    lib.join("washer_cap", [ring, top], p)
    out = []
    for i, w in enumerate((-60, 0, 60)):
        t = math.radians(w)
        d = V((math.sin(t), math.cos(t), .0)).normalized()
        q = NECK + z * .0270
        barb(f"washer_nipple{i}", q + d * .0070, d, .0170, .0024, p, TANK, .0012, root=.0010)
        out.append((q + d * .0240, d))
    P = [NECK + V((0, 0, .0085)), NECK + V((0, 0, -.0500)), NECK + V((.0010, .0020, -.1100)), NECK + V((.0010, .0040, -.1990))]
    hose("washer_hose2", P, .0030, .0020, p, CLEAR, (.0040, .0080), .0004, seg=14)
    b = P[-1]
    lib.lathe("washer_valve3", [(0, -.0100), (.0095, -.0100), (.0095, .0040), (.0070, .0058), (.0036, .0062), (.0030, .0120), (.0019, .0128), (0, .0128)], origin=b, axis=z, seg=32, mat="plastic_white", asm=p)
    return out


# ---------------------------------------------------------------- filling hose with the lid
LID = V((C.P_WASH_LID[0], -.6672, .7916))                                     # in the floor of the fuel filler's well, sheet 1.2 mm
LID_N = V((0, -.25, 1)).normalized()


def lid():
    """12: white ring with a captive cap; its neck sits in the hose under the floor [S; F BaT-162 no. 66, BaT-165 no. 79]."""
    a = Asm("washer_lid", "Washer filler lid", "ancillaries", info={"Hose": "25 x 3.5 mm"}, out=(0, -.2, 1))
    f = F(LID, V((-.75, -.66, 0)) - LID_N * V((-.75, -.66, 0)).dot(LID_N), LID_N.cross(V((-.75, -.66, 0))), LID_N)
    W = "tank_plastic"
    lib.lathe("washer_lid_ring", [(.0106, -.0260), (.0122, -.0260), (.0128, -.0240), (.0126, -.0100), (.0149, -.0040), (.0149, .0008), (.0190, .0010), (.0195, .0018), (.0195, .0060), (.0188, .0068), (.0112, .0068), (.0106, .0060)],
              origin=LID, axis=LID_N, seg=56, closed=True, mat=W, asm=a)
    lib.lathe("washer_lid_cap", [(0, .0072), (.0186, .0072), (.0190, .0078), (.0190, .0112), (.0176, .0130), (.0120, .0146), (0, .0152)], origin=LID, axis=LID_N, seg=56, mat=W, asm=a)
    lib.lathe("washer_lid_plug", [(0, -.0020), (.0098, -.0020), (.0103, -.0010), (.0103, .0074), (0, .0074)], origin=LID, axis=LID_N, seg=40, mat=W, asm=a)
    f.pl("washer_lid_tab", [(.0170, -.0075), (.0255, -.0060), (.0270, -.0030), (.0270, .0030), (.0255, .0060), (.0170, .0075)], .0078, .0104, mat=W, asm=a, bevel=.0005)
    rings("washer_lid_hinge", f, [([(-.0185, -.0050), (-.0185, .0050), (-.0215, .0050), (-.0215, -.0050)], .0024), ([(-.0185, -.0050), (-.0185, .0050), (-.0225, .0050), (-.0225, -.0050)], .0068), ([(-.0180, -.0050), (-.0180, .0050), (-.0215, .0050), (-.0215, -.0050)], .0106)], mat=W, asm=a)
    return a


# ---------------------------------------------------------------- windshield pump
P1 = F(V((-.6655, .0580, .3757)), (0, 1, 0), (0, 0, 1), (1, 0, 0))    # plate of the pump, 24 mm off the nose panel, below the jack


def pump1():
    """17: motor upright on a slotted plate, three rubber stoppers 16 in the lock transverse panel [S]."""
    a = Asm("washer_pump", "Windshield washer pump", "ancillaries", info={"Voltage": "12 V", "Fixed with": "3 rubber stoppers"}, out=(.3, 0, 1))
    f = P1
    slot = lambda u, v, s: [(u + s * .0060, v + .0042), (u, v + .0042), *[(u - s * .0042 * math.sin(t), v + .0042 * math.cos(t)) for t in np.linspace(.2, math.pi - .2, 9)], (u, v - .0042), (u + s * .0060, v - .0042)]      # noqa: E731
    ST = [(-.0220, .0330, -1), (.0220, .0330, 1), (.0220, -.0300, 1)]
    P = [(-.0280, -.0480), (.0280, -.0480)] + slot(*ST[2])[::-1] + slot(*ST[1])[::-1] + [(.0280, .0460), (-.0280, .0460)] + slot(*ST[0])
    f.pl("washer_pump_plate", P, 0, .0016, holes=[(0, .0020, .0085)], mat="zinc", asm=a, bevel=0)
    f.pl("washer_pump_foot", lib.rect2d(-.0280, .0280, -.0480, -.0464), .0010, .0480, mat="zinc", asm=a, bevel=.0003)
    c = f(0, -.0464, .0250)
    z = f.y
    lib.lathe("washer_pump_base", [(0, 0), (.0200, 0), (.0215, .0012), (.0215, .0120), (.0200, .0140), (0, .0140)], origin=c, axis=z, seg=44, mat="plastic_black", asm=a)
    lib.lathe("washer_pump_motor", [(0, .0140), (.0165, .0140), (.0165, .0170), (.0172, .0180), (.0172, .0700), (.0150, .0760), (.0060, .0780), (.0056, .0820), (0, .0826)], origin=c, axis=z, seg=48, mat="black_paint", asm=a)
    lib.lathe("washer_pump_band", [(.0173, .0480), (.0181, .0484), (.0181, .0560), (.0173, .0564)], origin=c, axis=z, seg=48, closed=True, mat="plastic_black", asm=a)
    n = []
    for i, (u, w, h) in enumerate(((-.0225, .0140, .0780), (.0225, .0360, .0330))):    # outlet, tall, and inlet
        q = f(u, -.0464, w)
        if i == 0:
            lib.cyl("washer_pump_pipe", q + z * .0010, q + z * (h - .0150), .0032, seg=20, mat="plastic_black", asm=a)
            block("washer_pump_arm0", F(q, f.x, f.n, -z).move(0, 0, -.0110), lib.rect2d(-.0040, .0110, -.0040, .0040, .0015, 3), 0, .0100, mat="plastic_black", asm=a)
        else:
            block("washer_pump_arm1", F(q, f.x, f.n, -z).move(0, 0, -.0140), lib.rect2d(-.0110, .0040, -.0040, .0040, .0015, 3), 0, .0130, mat="plastic_black", asm=a)
        b = q + z * (h - .0160)
        barb(f"washer_pump_nipple{i}", b, z, .0160, .0026, a, "plastic_black", .0014, root=.0020 if i == 0 else .0060, n=2)
        n.append((b + z * .0160, z))
    for i, u in enumerate((-.0050, .0050)):
        q = f(u, -.0464, .0455)
        block(f"washer_pump_lug{i}", F(q, f.x, f.n, z), lib.rect2d(-.0040, .0040, -.0040, .0022, .0010, 2), .0002, .0130, r=.0007, mat="plastic_black", asm=a)
        T.pl(f"washer_pump_term{i}", [(-.0032, 0), (.0032, 0), (.0032, .0080), (.0024, .0090), (-.0024, .0090), (-.0032, .0080)], q + z * .0125, f.x, z, -.0004, .0004, holes=[(0, .0056, .0008)], mat="brass", asm=a, bevel=0)
    s = Asm("washer_pump_stoppers", "Pump rubber stoppers", "ancillaries", parent=a, info={"Quantity": "3"}, out=(-1, 0, 0))
    for i, (u, v, _) in enumerate(ST):
        lib.lathe(f"washer_pump_stopper{i}", [(0, -.0232), (.0060, -.0232), (.0072, -.0224), (.0072, -.0030), (.0062, -.0006), (.0040, -.0002), (.0040, .0018), (.0066, .0022), (.0066, .0052), (.0050, .0064), (0, .0064)], origin=f(u, v), axis=f.n, seg=32, mat="rubber", asm=s)
        lib.lathe(f"washer_pump_stopper_pin{i}", [(0, -.0330), (.0030, -.0330), (.0042, -.0300), (.0042, -.0231), (0, -.0231)], origin=f(u, v), axis=f.n, seg=24, mat="rubber", asm=s)
    return n


# ---------------------------------------------------------------- headlamp pump
def pump2():
    """2 with gasket 3 in the niche of the tank, sleeve 2D over its plug."""
    a = Asm("lamp_washer_pump", "Headlamp washer pump", "ancillaries", info={"Voltage": "12 V"}, out=(-.3, -.8, .6))
    z = V((0, 0, 1))
    p = PUMP2
    lib.lathe("lw_gasket", [(.0062, -.0070), (.0082, -.0070), (.0100, -.0052), (.0100, -.0034), (.0086, -.0030), (.0086, .0002), (.0130, .0003), (.0130, .0036), (.0062, .0036)], origin=p, axis=z, seg=36, closed=True, mat="rubber", asm=a)
    lib.lathe("lw_pump_stem", [(0, -.0130), (.0050, -.0130), (.0061, -.0110), (.0061, .0060), (0, .0060)], origin=p, axis=z, seg=28, mat="plastic_white", asm=a)
    lib.lathe("lw_pump_body", [(0, .0040), (.0150, .0040), (.0162, .0052), (.0162, .0360), (.0174, .0372), (.0174, .0480), (.0162, .0492), (.0162, .0920), (.0170, .0930), (.0170, .1000), (.0150, .1020), (0, .1020)], origin=p, axis=z, seg=48, mat="plastic_black", asm=a)
    d = V((-.55, -.835, 0)).normalized()
    q = p + z * .0230 + d * .0150
    lib.cyl("lw_pump_neck", q - d * .0050, q + d * .0050, .0062, seg=24, mat="plastic_black", asm=a)
    barb("lw_pump_nipple", q + d * .0040, d, .0290, .0050, a, "plastic_black", .0032, n=4, root=.0010)
    tip = q + d * .0330
    for i, u in enumerate((-.0050, .0050)):
        T.pl(f"lw_pump_term{i}", [(-.0024, 0), (.0024, 0), (.0024, .0070), (.0018, .0080), (-.0018, .0080), (-.0024, .0070)], p + V((u, 0, .1012)), (0, 1, 0), z, -.0004, .0004, mat="brass", asm=a, bevel=0)
    # 2A-2D
    h = Asm("lamp_washer_pump_harness", "Headlamp washer pump harness", "ancillaries", parent=a, info={"Protection": "Rubber sleeve"}, out=(0, -.2, 1))
    rings("lw_sleeve", F(p, (1, 0, 0), (0, 1, 0), z), [(lib.circle2d(0, 0, r, 48), w) for r, w in ((.0180, .0500), (.0256, .0500), (.0262, .0506), (.0262, .0590), (.0256, .0598), (.0240, .0600), (.0240, .1280), (.0256, .1282), (.0262, .1290), (.0262, .1376), (.0250, .1386), (.0180, .1370))][::-1], mat="rubber", asm=h)
    T.safe_cut(__import__("bpy").data.objects["lw_sleeve"], [lib.cyl("cut_s", p + z * .0400, p + z * .1340, .0186, seg=40)], keep=.1)
    tie("lw_tie14", p + z * .0700, z, (.6, .8, 0), [(p + z * .0700, .0240)], h)
    c, dc = plug("lw_plug2C", p + z * .1035, z, (0, 1, 0), (.0190, .0120, .0200), h, seam=False)
    m = p + V((.0170, .0210, .1330))
    lib.lathe("lw_sleeve_neck", [(0, 0), (.0042, 0), (.0036, .0110), (0, .0110)], origin=m, axis=(.55, .80, .25), seg=20, mat="rubber", asm=h)
    e = V((.55, .80, .25)).normalized()
    B2 = V((-.5120, -.5300, .5860))
    wire("lw_wire", [c, c + V((.0020, .0050, .0050)), m + e * .0040, m + e * .0200, V((-.5050, -.6050, .5650)), B2 + V((0, -.0300, 0))], .0024, h, mat="plastic_black")
    plug("lw_plug2B", B2, (0, -1, 0), z, (.0190, .0120, .0220), h, seam=False)
    return tip, d


# ---------------------------------------------------------------- jets of the windshield
def jets():
    out = []
    for i, (x, y) in enumerate(C.P_JET):
        sd = "RL"[i]
        a = Asm("washer_jet_" + sd, "Windshield washer nozzle, " + ("right" if i == 0 else "left"), "ancillaries", info={"Finish": "Black"}, out=(0, 0, 1))
        p, n = _pt(B, x, y, "XY")
        p, n = V(p), V(n).normalized()
        lib.lathe("washer_jet_head_" + sd, [(0, .0002), (.0090, .0002), (.0094, .0010), (.0086, .0034), (.0062, .0058), (.0030, .0070), (0, .0072)], origin=p, axis=n, seg=40, mat="plastic_black", asm=a)
        b = V((.80, 0, .60))
        lib.lathe("washer_jet_ball_" + sd, [(0, .0036), (.0014, .0036), (.0014, .0066), (.0004, .0068), (.0004, .0060), (0, .0060)], origin=p + n * .0014, axis=b, seg=16, mat="brass", asm=a)
        lib.lathe("washer_jet_stem_" + sd, [(0, -.0180), (.0050, -.0180), (.0052, -.0170), (.0072, -.0050), (.0072, .0003), (0, .0003)], origin=p, axis=n, seg=32, mat="plastic_black", asm=a)
        barb("washer_jet_nipple_" + sd, p - n * .0175, -n, .0150, .0026, a, "plastic_black", .0012, root=.0010, n=2)
        # 26 / 29: check valve under the nozzle, a tee on the left, an elbow at the right end of the line
        q = p - n * .0440 + V((.0190, 0, 0))                         # behind the cowl rail
        lib.lathe("washer_valve_" + sd, [(0, 0), (.0030, 0), (.0036, .0010), (.0036, .0140), (.0070, .0150), (.0076, .0160), (.0076, .0270), (.0070, .0280), (.0040, .0290), (.0040, .0350), (0, .0350)], origin=q, axis=-n, seg=32, mat="plastic_white", asm=a)
        hose("washer_piece34_" + sd, [p - n * .0200, p - n * .0310, p - n * .0350 + V((.0045, 0, 0)), q + n * .0040 - V((.0045, 0, 0)), q, q - n * .0100], .0030, .0020, a, RUB, (.0120, .0100), .0008, seg=16)
        e = q - n * .0330
        ends = []
        for s in ((1, -1) if i else (-1,)):
            d = V((0, s, 0))
            barb(f"washer_valve_{sd}_nipple{len(ends)}", e + d * .0030, d, .0160, .0026, a, "plastic_white", .0012, root=.0030, n=2)
            ends.append((e + d * .0190, d))
        out.append(ends)
    return out


def lamp_valves():
    """10 with nut 12 on the carrier 11 of each headlamp jet (trim.py)."""
    out = []
    for sd, s in (("R", 1), ("L", -1)):
        a = Asm("lamp_washer_valve_" + sd, "Headlamp washer pressure valve, " + ("right" if s > 0 else "left"), "ancillaries", info={"Type": "Pressure control valve"}, out=(.4, 0, .3))
        p, ax = V((-.7254, s * .6391, .4785)), V((1, 0, 0))
        star = [((r * math.cos(t)), r * math.sin(t)) for k in range(24) for r, t in ((.0112, 2 * math.pi * (k + .05) / 24), (.0118, 2 * math.pi * (k + .3) / 24), (.0118, 2 * math.pi * (k + .55) / 24), (.0112, 2 * math.pi * (k + .8) / 24))]
        F(p, (0, 1, 0), (0, 0, 1), ax).pl("lw_nut_" + sd, star, -.0100, .0050, holes=[(0, 0, .0083)], mat="plastic_black", asm=a, bevel=0)
        lib.lathe("lw_valve_" + sd, [(0, .0004), (.0078, .0004), (.0078, .0090), (.0100, .0120), (.0100, .0180), (.0150, .0190), (.0160, .0200), (.0160, .0420), (.0150, .0440), (0, .0444)], origin=p, axis=ax, seg=44, mat="plastic_black", asm=a)
        d = V((.10, -s * .92, .34)).normalized()
        q = p + V((.0150, 0, 0)) + d * .0060
        barb("lw_valve_nipple_" + sd, q, d, .0240, .0048, a, "plastic_black", .0030, root=.0030)
        out.append((q + d * .0240, d))
    return out


# ---------------------------------------------------------------- hoses
def sleeve(nm, L, s, at, a, mat=RUB):
    """34: joining piece, a short sleeve over the end of a thin hose [S 10 mm]."""
    k = [i for i in range(len(L)) if (at >= 0 and at <= s[i] <= at + .0110) or (at < 0 and s[-1] + at - .0110 <= s[i] <= s[-1] + at)]
    duct(nm, L[k[0]:k[-1] + 1], .0043, .0036, a, mat, seg=20)


def tie(nm, c, t, up, rings2, a, w=.0022):
    """Tie-wrap round one or two hoses: rings2 - [(centre, radius)]."""
    e1 = t.cross(V(up)).normalized()
    e2 = e1.cross(t).normalized()
    H = lambda x: hull([p for g, r in rings2 for p in lib.circle2d((V(g) - c).dot(e1), (V(g) - c).dot(e2), r + x, 48)])      # noqa: E731
    O_, I_ = H(.0016), H(.0003)
    T.pl(nm, O_, c, e1, e2, -w, w, holes=[I_], n=t, mat="plastic_black", asm=a, bevel=.0002)
    top = max(O_, key=lambda q: q[0])
    lbox(nm + "_head", c + e1 * top[0] + e2 * top[1], t, e2, (-.0036, .0036), (-.0040, .0040), (-.0002, .0040), n=e1, mat="plastic_black", asm=a, bevel=.0005)


def fill_hose(tip, ax, nip):
    """8 with clamps 9 and clip 10, breather 2A tied to it with the two tie-wraps 22."""
    a = Asm("washer_fill_hose", "Washer filling hose", "ancillaries", info={"Size": "25 x 3.5 x 710 mm"}, out=(0, -.5, .8))
    n = LID_N
    # above the two refrigerant hoses that lie on the wheel arch panel [F BaT-162 no. 235]
    P = [tip - ax * .0230, tip, tip + ax * .0200] + [V(p) for p in ((-.3280, -.6060, .6880), (-.2400, -.6040, .7180), (-.1400, -.6040, .7520), (-.0550, -.6050, .7710), (0, -.6070, .7760), (.0500, -.6100, .7740),
         (.1100, -.6160, .7640), (.1700, -.6290, .7500), (.2200, -.6460, .7400), (.2480, -.6540, .7400))] + [LID - n * .0410, LID - n * .0300, LID - n * .0110]
    L, s = hose("washer_hose8", P, .0160, .0125, a, RUB, (.0230, .0150), .0010, seg=32)
    print("[washers] hose 8: %.0f mm" % (s[-1] * 1000))
    clamp("washer_clamp9_0", L, s, .0120, .0165, a, (-.3, .9, .2))
    clamp("washer_clamp9_1", L, s, -.0115, .0168, a, (-1, 0, 0))
    # 10, 11: clip on the arch wall
    j = int(np.argmin(np.abs(L[:, 0])))
    c, t = V(L[j]), V(L[j + 1] - L[j - 1]).normalized()
    f = F(c, V((0, 1, 0)) - t * t.y, t.cross(V((0, 1, 0)) - t * t.y), t)
    if f.y.z < 0:
        f = F(c, f.x, -f.y, t)
    k = Asm("washer_hose_clip", "Filling hose clip", "chassis", parent=a, info={"Screw": "B 5.5 x 13"}, out=(0, -.6, .6))
    # the panel leans inwards above its edge: from (-.5745, .712) to (-.5445, .784)
    e, m = V((0, .0300, .0720)).normalized(), V((0, -.0720, .0300)).normalized()
    q = V((c.x, -.5745, .7120)) + e * .0355 + m * .0003                         # between the refrigerant hoses
    ro = .0166
    A, B = (((p - c).dot(f.x), (p - c).dot(f.y)) for p in (q + e * .0070 + m * .0006, q - e * .0080 + m * .0006))
    w0 = math.atan2(B[1], B[0]) - math.acos(ro / math.hypot(*B))
    path = [A, B] + [(ro * math.cos(w), ro * math.sin(w)) for w in np.linspace(w0, w0 - math.radians(212), 36)]
    o = f.pl("washer_clip10", thick(path, .0012), -.0060, .0060, mat="zinc", asm=k, bevel=0)
    T.safe_cut(o, [lib.cyl("cut_c", q - m * .0050, q + m * .0060, .0029, seg=24)], keep=.5)
    T.bolt("washer_clip_screw11", q + m * .0012, m, .0080, k, mat="zinc", h=.0036, washer=.0060, wt=.0010, shank=.0027, L=.0130)
    # 2A along it
    b = Asm("washer_breather", "Washer tank breather hose", "ancillaries", parent=a, info={"Size": "4 x 1 mm"}, out=(0, -.7, .5))
    q, d = nip[2]
    R = .0160 + .0030 + .0014
    o = []
    for i in range(len(L)):
        if .1150 < s[i] < s[-1] - .0550 and i % 6 == 0:
            tt = V(L[i + 1] - L[i - 1]).normalized()
            w = V((0, -.45, .90))
            w = (w - tt * w.dot(tt)).normalized()
            o.append(V(L[i]) + w * R)
    A, sa = hose("washer_hose2A", [q - d * .0130, q, q + d * .0100, V((-.3720, -.6600, .6480)), V((-.3480, -.6380, .6880))] + o, .0030, .0020, b, CLEAR, (.0130, 0), .0004, seg=16)
    sleeve("washer_piece34_2A", A, sa, -.0002, b)
    for m, x in enumerate((-.1500, .1400)):
        i = int(np.argmin(np.abs(L[:, 0] - x)))
        t = V(L[i + 1] - L[i - 1]).normalized()
        z = V(A[int(np.argmin(np.abs((A - L[i]) @ np.array(t)) + 9 * (np.linalg.norm(A - L[i], axis=1) > .05)))])
        tie(f"washer_tie22_{m}", V(L[i]), t, (0, -1, .3), [(L[i], .0160), (z, .0030)], b)


def thick(P, t):
    """Outline of a strip of sheet t thick along the line P."""
    P = np.array(P, float)
    g = np.gradient(P, axis=0)
    g /= np.linalg.norm(g, axis=1)[:, None]
    n = np.stack([-g[:, 1], g[:, 0]], 1) * t / 2
    return [tuple(p) for p in np.concatenate([P + n, (P - n)[::-1]])]


TEE = V((-.6800, -.2250, .4640))                                    # T-piece 19 on the nose panel, a short hose from the pump [S]
# the three hoses together: along the nose panel, round the battery's corner and up behind the left trim
BUNCH = [((-.6705, -.2900, .4480), 0), ((-.6760, -.3440, .4485), 0), ((-.6660, -.3830, .4545), 1), ((-.6260, -.4130, .4800), 2), ((-.5800, -.4270, .5220), 2), ((-.5350, -.4420, .5600), 2), ((-.5050, -.4500, .5710), 3)]
SHIFT = dict(G=((0, 0, .0080), (-.0010, 0, .0080), (-.0060, 0, .0060), (0, .0010, .0070)), D=((0, 0, -.0080), (.0010, 0, -.0080), (.0060, 0, -.0060), (0, -.0010, -.0070)),
             B=((-.0060, 0, 0), (-.0050, -.0050, 0), (0, -.0080, 0), (0, -.0090, .0020)))


def bunch(k):
    return [V(p) + V(SHIFT[k][m]) for p, m in BUNCH]


def thin_hoses(nip, n1, J):
    """2B-2G, 21 and the tee 19 between tank, pump and nozzles."""
    a = Asm("washer_hoses", "Washer hoses", "ancillaries", info={"Size": "4 x 1 mm"}, out=(0, .4, .9))
    G = []
    for i, (gx, gz) in enumerate(C.WASH_GROMMETS):
        p = V((gx, -.4892, gz))
        grommet(f"washer_grommet15_{i}", p, (0, 1, 0), a, .0072, .0031, .0115, .0045, .0100)
        G.append(p)
    x, y, z = V((1, 0, 0)), V((0, 1, 0)), V((0, 0, 1))
    KW = dict(swell=.0004, seg=16)
    q, d = nip[0]
    p = n1[1][0]
    hose("washer_hose2B", [q - d * .0130, q, q + d * .0080, V((-.4640, -.6560, .6060)), V((-.4790, -.6300, .5880)), V((-.4910, -.5600, .5760)), V((-.4940, -.5200, .5720)), G[0] - y * .0100, G[0], G[0] + y * .0120, V((-.5010, -.4660, .5725))]
         + bunch("B")[:-1][::-1] + [V((-.6690, -.2250, .4560)), V((-.6740, -.1950, .4632)), V((-.6755, -.1580, .4640)), V((-.6755, -.0950, .4585)), V((-.6735, -.0300, .4540)), V((-.6670, .0250, .4500)), p + V((-.0250, -.0200, .0740)), p + V((-.0150, .0005, .0600)), p + V((-.0115, .0032, .0360)), p + V((-.0050, .0020, .0180)), p, p - z * .0130], .0030, .0020, a, CLEAR, (.0130, .0130), **KW)
    q, d = nip[1]
    hose("washer_hose2G", [q - d * .0130, q, q + d * .0100, V((-.4210, -.6200, .6220)), V((-.4300, -.5850, .6150)), V((-.4500, -.5500, .5980)), V((-.4660, -.5200, .5780)), G[1] - y * .0100, G[1], G[1] + y * .0180, V((-.4800, -.4570, .5750))]
         + bunch("G")[::-1] + [TEE - y * .0320, TEE - y * .0185, TEE - y * .0060], .0030, .0020, a, CLEAR, (.0130, .0120), **KW)
    t = Asm("washer_tee", "Washer hose T-piece", "ancillaries", parent=a, info={"Length": "37 mm"}, out=(1, 0, 0))
    lib.cyl("washer_tee_bar", TEE - y * .0050, TEE + y * .0050, .0030, seg=24, mat="plastic_white", asm=t)
    lib.cyl("washer_tee_stem", TEE - z * .0050, TEE, .0028, seg=24, mat="plastic_white", asm=t)
    for i, e in enumerate((-y, y, -z)):
        barb(f"washer_tee_nipple{i}", TEE + e * .0045, e, .0140, .0026, t, "plastic_white", .0012, root=.0010, n=2)
    q = n1[0][0]
    L, s = hose("washer_hose2C", [q - z * .0130, q, q + z * .0160, V((-.6700, .0180, .4450)), V((-.6800, -.0200, .4535)), V((-.6822, -.0420, .4582)), V((-.6822, -.0950, .4602)), V((-.6812, -.1600, .4640)), TEE + y * .0300, TEE + y * .0160, TEE + y * .0060], .0030, .0020, a, CLEAR, (.0130, .0120), **KW)
    sleeve("washer_piece34_0", L, s, .0004, a)
    sleeve("washer_piece34_1", L, s, -.0004, a)
    # 2D, pipe 21 (1100 mm in the table), 2E to the left valve
    P = [TEE - z * .0060, TEE - z * .0185, TEE + V((.0010, -.0060, -.0290)), TEE + V((.0040, -.0250, -.0310))] + bunch("D") + [V((-.4400, -.4520, .5630)), V((-.3900, -.4520, .5900)), V((-.3400, -.4480, .6480)), V((-.3050, -.4490, .6780)), V((-.2500, -.4480, .6850)), V((-.1500, -.4470, .6860)), V((-.1000, -.4400, .6880)),
         V((-.0720, -.4285, .6820)), V((-.0500, -.4223, .6800)), V((0, -.4225, .6805)), V((.0400, -.4227, .6820)), V((.1200, -.4234, .6900)), V((.1800, -.4242, .6990)), V((.2200, -.4340, .7050)), V((.2700, -.4440, .7060)), V((.3080, -.4430, .7000)), V((.3380, -.4430, .7090)),
         V((.3720, -.4400, .7400)), V((.4200, -.4340, .7620)), V((.4620, -.4200, .7700)), V((.4860, -.3920, .7780)), V((.4980, -.3560, .7930)), V((.4990, -.3310, .8110)), J[1][1][0] + V((0, -.0062, -.0050)), J[1][1][0], J[1][1][0] + y * .0130]
    L = np.array(T.smooth_path(P, 8))
    s = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(L, axis=0), axis=1))])
    at = lambda u: int(np.argmin(np.abs(s - u)))                                                    # noqa: E731
    u1 = s[-1] - .1300
    u0 = u1 - 1.1000
    k0, k1 = at(u0 + .0120), at(u1 - .0120)
    print("[washers] 2D %.0f mm, pipe 21 %.0f mm, 2E %.0f mm" % (s[k0] * 1000, (u1 - u0) * 1000, (s[-1] - s[k1]) * 1000))
    A, sa = hose("washer_hose2D", L[:k0 + 1], .0030, .0020, a, CLEAR, (.0120, .0120), **KW)
    sleeve("washer_piece34_2", A, sa, .0004, a)
    sleeve("washer_piece34_3", A, sa, -.0004, a)
    pi = Asm("washer_pipe", "Washer pipe", "ancillaries", parent=a, info={"Size": "4 x 5 x 1100 mm"}, out=(0, 0, 1))
    duct("washer_pipe21", L[at(u0):at(u1) + 1], .00238, .0016, pi, "plastic_white", seg=16)
    A, sa = hose("washer_hose2E", L[k1:], .0030, .0020, a, CLEAR, (.0120, .0130), **KW)
    sleeve("washer_piece34_4", A, sa, .0004, a)
    sleeve("washer_piece34_5", A, sa, -.0004, a)
    q, w = J[1][0][0], J[0][0][0]
    A, sa = hose("washer_hose2F", [q - V((0, .0130, 0)), q, q + V((.0030, .0130, .0020)), V((.5060, -.2350, .8420)), V((.5150, -.2050, .8420)), V((.5200, -.1850, .8480)), V((.5265, -.1620, .8780)), V((.5265, -.1350, .8870)), V((.5265, -.0900, .8890)), V((.5265, .0250, .8890)), V((.5240, .0550, .8760)),
                                 V((.5180, .0880, .8570)), V((.5090, .1150, .8460)), V((.5070, .2350, .8420)), w + V((.0030, -.0130, .0020)), w, w + V((0, .0130, 0))], .0030, .0020, a, CLEAR, (.0130, .0130), .0004, seg=16)
    sleeve("washer_piece34_6", A, sa, .0004, a)
    sleeve("washer_piece34_7", A, sa, -.0004, a)


def rim(y, d, z):
    """Point d behind... in front of the upper rear edge of the bumper [from the model of the bumper]."""
    return V((float(np.interp(abs(y), (0, .25, .45, .55), (-.8270, -.8170, -.7910, -.7600))) - d, y, z))


def lamp_hoses(n2, lv):
    """904-20: hose 8, connector 9, hose 7, tee and the two hoses to the valves, under the upper edge of the bumper."""
    a = Asm("lamp_washer_hoses", "Headlamp washer hoses", "ancillaries", info={"Size": "10 x 3 mm"}, out=(-1, 0, .5))
    W, H = (.0080, .0050), "rubber_hose"
    tip, d = n2
    c0, c1 = rim(-.3950, .0300, .5130), rim(-.3300, .0300, .5130)
    u = (c1 - c0).normalized()
    L, s = hose("lw_hose8", [tip - d * .0250, tip, tip + d * .0080, V((-.5620, -.7340, .4370)), V((-.5880, -.7380, .4360)), V((-.6200, -.7330, .4350)), V((-.6520, -.7110, .4350)), V((-.6920, -.6700, .4390)), V((-.7360, -.6180, .4540)), V((-.7700, -.5730, .4860)),
                            rim(-.5250, .0300, .5080), rim(-.4700, .0300, .5130), c0 - u * .0250, c0, c0 + u * .0230], *W, a, H, (.0250, .0230), .0005, seg=24)
    print("[washers] lamp hose 8: %.0f mm" % (s[-1] * 1000))
    clamp("lw_clamp5_0", L, s, .0110, .0086, a, (0, 0, 1), small=True)
    clamp("lw_clamp5_1", L, s, -.0110, .0086, a, (0, 0, -1), small=True)
    m = (c0 + c1) / 2                                                # 9: 69 x 12, ribbed on both ends
    prof = [(.0028, -.0345)] + [q for k in range(6) for q in ((.0046, -.0345 + .0045 * k), (.0054, -.0318 + .0045 * k), (.0054, -.0306 + .0045 * k))] + [(.0050, -.0070), (.0060, -.0064)]
    lib.lathe("lw_connector9", prof + [(r, -h) for r, h in prof[::-1]], origin=m, axis=u, seg=32, closed=True, mat="plastic_white", asm=a)
    tee = rim(0, .0120, .5190)
    x, y = V((1, 0, 0)), V((0, 1, 0))
    br = tee - x * .0190
    L, s = hose("lw_hose7", [c1 - u * .0230, c1, c1 + u * .0250, rim(-.2300, .0310, .5130), rim(-.1000, .0310, .5150), br - y * .0600, br - y * .0360, br - y * .0120], *W, a, H, (.0230, .0240), .0005, seg=24)
    clamp("lw_clamp5_2", L, s, .0110, .0086, a, (0, 0, -1), small=True)
    clamp("lw_clamp5_3", L, s, -.0110, .0086, a, (-1, 0, 0), small=True)
    t = Asm("lamp_washer_tee", "Headlamp washer T-piece", "ancillaries", parent=a, info={"Material": "Plastic"}, out=(-1, 0, 0))
    lib.cyl("lw_tee_bar", tee - y * .0110, tee + y * .0110, .0062, seg=28, mat="plastic_black", asm=t)
    lib.tube("lw_tee_arm", [tee, br + V((.0010, 0, 0)), br - y * .0110], .0060, seg=24, fillet=.0060, mat="plastic_black", asm=t)
    for i, (o, e) in enumerate(((tee, y), (tee, -y), (br, -y))):
        barb(f"lw_tee_nipple{i}", o + e * .0100, e, .0250, .0050, t, "plastic_black", .0032, n=4, root=.0010)
    for i, sg in enumerate((1, -1)):
        q, e = lv[i]
        P = [tee + y * sg * .0120, tee + y * sg * .0350, tee + y * sg * .0600, rim(sg * .1500, .0120, .5190), rim(sg * .2500, .0120, .5190), rim(sg * .3500, .0120, .5190), rim(sg * .4500, .0120, .5190), rim(sg * .5200, .0120, .5180),
             V((-.7420, sg * .5560, .5130)), q + e * .0300 + V((-.0040, 0, 0)), q + e * .0150, q, q - e * .0220]
        L, s = hose("lw_hose_" + "RL"[i], P, *W, a, H, (.0240, .0220), .0005, seg=24)
        clamp(f"lw_clamp6_{2 * i}", L, s, .0120, .0086, a, (0, 0, -1), small=True)
        clamp(f"lw_clamp6_{2 * i + 1}", L, s, -.0110, .0086, a, (0, 0, 1), small=True)
    # 13: spring clips on the edge of the bumper [S]
    for i, yy in enumerate((-.4000, -.1600, .1600, .4000)):
        c = rim(yy, .0120, .5190)
        h, r = .5355, .0091
        arc = [(r * math.cos(w), r * math.sin(w)) for w in np.linspace(math.radians(200), math.radians(400), 24)]
        P = [(-.0105, h - .0036 - c.z), (-.0098, .0020)] + arc[2:] + [(.0148, h + .0045 - c.z - .0030), (.0142, h + .0045 - c.z), (.0120, h + .0052 - c.z), (-.0040, h + .0040 - c.z)]
        F(c, (1, 0, 0), (0, 0, 1), (0, 1, 0)).pl(f"lw_clip13_{i}", thick(P, .0009), -.0090, .0090, mat="plastic_black", asm=a, bevel=0)


def build():
    a, tip, ax = tank()
    nip = pickup(a)
    lid()
    n1 = pump1()
    n2 = pump2()
    J = jets()
    lv = lamp_valves()
    fill_hose(tip, ax, nip)
    thin_hoses(nip, n1, J)
    lamp_hoses(n2, lv)
