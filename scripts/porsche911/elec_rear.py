"""Porsche 911 SC (1983, USA): relay plate on the left wall of the engine compartment, catalogue 903-00/1..19, with the second fuse box and the cover.

Shapes from the picture of 903-00. Place [F BaT-162 nos. 205..211, BaT-165 nos. 256, 266]: right behind the ignition control unit, low rear end above the front edge of the
engine mount, wing screw in the upper middle, box-shaped bulge low in the rear half, the harness leaves through the notch at the rear lower corner.
The picture's scale gives 372 x 272 for the cover and 324 for the plate; between the control unit and the mount there are 250 mm, so both are drawn too large there:
the proportions are kept, the length is taken from the photos.
"""
import math
from mathutils import Vector
from carkit import lib
from carkit.lib import Asm
from . import kit as T
from . import spec as C
from .elec_kit import F, block, eyelet, inset, plug, relay_round, rings, socket_round, spade, tray, wire
from .fuse_box import fuse_block

V = Vector
E1 = V((.948, .3195, 0)).normalized()                               # along the wall, to the rear
N1 = V((-.3195, .948, 0)).normalized()                              # to the engine
WALL = F(V(C.P_RELAY_PLATE), E1, (0, 0, 1), N1)                     # u to the rear, v up, w from the wall
W0 = .0140                                                          # plate stands on rubber buffers
FP = WALL.move(0, 0, W0)
PLATE = [(.0100, .0400), (.0100, .1760), (.0400, .1780), (.1050, .1450), (.1100, .1450), (.1130, .1390), (.1560, .1190), (.1600, .1190), (.1630, .1130), (.2220, .0850), (.2220, .0400)]
BOX = (.0800, .2220, .0400, .0660, .0430)                           # u0, u1, v0, v1, depth
ROUND = [(.1575, .0170), (.1880, .0270), (.2095, .0118)]
BUF = [(.0260, .1600), (.0260, .0600), (.2080, .0800)]
WING = [(.1150, .1290), (.0700, .0500)]


def plate():
    a = Asm("relay_plate", "Relay plate, engine compartment", "powertrain", info={"Relays": "4", "Fuses": "3"}, out=(-.2, 1, .3))
    t = .0012
    slot = lambda u, v, w, h, r: lib.fillet2d(lib.rect2d(u - w / 2, u + w / 2, v - h / 2, v + h / 2), r, 5)
    holes = [(u, v, .0052) for u, v in BUF] + [slot(.0560, .1500, .0100, .0050, .0024), slot(.2050, .0700 + .0020, .0100, .0040, .0019)]
    holes += [lib.rect2d(u - .0032, u + .0032, v - .0030, v + .0030) for u, v in ((.0730, .1400), (.0900, .1300), (.1180, .1080), (.0830, .1010), (.0950, .0980), (.1200, .0940))]
    holes += [(u, v, .0022) for u, v in ((.0800, .1240), (.1050, .1180), (.1400, .1080), (.1500, .0980))]
    FP.pl("relay_plate_sheet", PLATE, -t, 0, holes=holes, mat="black_paint", asm=a, bevel=.0002)
    f = F(FP(.0100, 0, -t), (0, 0, 1), N1, -E1)
    f.pl("relay_plate_edge", [(.0400, 0), (.1760, 0), (.1740, .0130), (.0420, .0130)], -.0002, t, mat="black_paint", asm=a, bevel=.0002)
    for k, (p, q) in enumerate((((.0350, .0920), (.1050, .0960)), ((.0350, .0780), (.1000, .0790)))):         # pressed ribs
        d = V((q[0] - p[0], q[1] - p[1], 0)); L = d.length; d /= L
        g = F(FP(*p), E1 * d.x + V((0, 0, 1)) * d.y, V((0, 0, 1)) * d.x - E1 * d.y, N1)
        lib.loft(f"relay_plate_rib{k}", [[g(x, y * s, z * s - .0002) for y, z in ((-.0028, 0), (-.0016, .0014), (0, .0019), (.0016, .0014), (.0028, 0))] for x, s in ((0, .15), (.004, 1), (L - .004, 1), (L, .15))], mat="black_paint", asm=a, bevel=0)
    # box: top with openings, front, end
    u0, u1, v0, v1, D = BOX
    g = F(FP(0, v1, 0), E1, N1, (0, 0, 1))
    # the relay of the rear window hangs at the wall over a notch, its socket goes through
    g.pl("relay_box_top", [(u0, -.0002), (.1020, -.0002), (.1020, .0248), (.1325, .0248), (.1325, -.0002), (u1, -.0002), (u1, D), (u0, D)], -t, 0, holes=[(u, w, .0140 if i < 2 else .0062) for i, (u, w) in enumerate(ROUND)] + [lib.rect2d(.0850, .0990, .0060, .0350)], mat="black_paint", asm=a, bevel=.0002)
    FP.pl("relay_box_front", lib.rect2d(u0, u1, v0, v1 - .0002), D - t, D, holes=[(.1200, .0530, .0040), (.1900, .0520, .0045), lib.rect2d(.0950, .1010, .0500, .0560)], mat="black_paint", asm=a, bevel=.0002)
    e = F(FP(u1, 0, 0), N1, (0, 0, 1), E1)
    e.pl("relay_box_end", lib.rect2d(0, D - .0002, v0, v1 - .0002), -t, 0, holes=[slot(.0220, .0530, .0180, .0090, .0025)], mat="black_paint", asm=a, bevel=.0002)
    for k, (u, v) in enumerate(BUF):                                # 3..7: rubber buffer, screw M6 x 8, lock nut on the stud welded to the wall
        p = FP(u, v)
        lib.lathe(f"relay_buffer{k}", [(0, -W0 + .0060), (.0062, -W0 + .0060), (.0068, -W0 + .0068), (.0068, -.0020), (.0062, -.0013), (0, -.0013)], origin=p, axis=N1, seg=28, mat="rubber", asm=a)
        T.nut(f"relay_buffer_nut{k}", p - N1 * (W0 - .0004), N1, .0100, a, h=.0050, bore=.0030, washer=.0058, stud=.0020)
        T.bolt(f"relay_buffer_bolt{k}", p + N1 * .0001, N1, .0100, a, mat="zinc", washer=.0058, shank=.0030, L=.0050, h=.0040)
    # fuses and relays
    fuse_block("fuse_block_rear", FP.move(.0200, .1070, .0002), 0, .0420, 3, [25, 16, 8], a, first=22, v0=0, lugs=True)
    for i in (0, 1):
        u, w = ROUND[i]
        r = Asm(f"relay_rear{i}", "Relay", "powertrain", parent=a, out=(0, .3, .9))
        q = g.move(u, w, 0)
        socket_round(f"relay_rear_socket{i}", q, a, r=.0145, deep=.0110, tail=(0, 1) if i == 0 else (1, 0))
        relay_round(f"relay_rear{i}", q.move(0, 0, .0004), r, r=.0140, h=.0290, pins=0)
    # the third opening takes the cable of the light in the lid: grommet in harness_rear.py
    # 12: relay of the heated rear window on its strap, speed nut 13, screw 15
    r = Asm("relay_window", "Relay, rear window heating", "powertrain", parent=a, out=(0, .8, .5))
    h = FP.move(.1200, .1045, .0004)
    h.pl("relay_window_strap", lib.fillet2d([(-.0080, -.0010), (.0080, -.0010), (.0080, .0160), (-.0080, .0160)], .0030, 4), 0, .0015, holes=[(0, .0095, .0023)], mat="zinc", asm=r, bevel=.0002)
    b = F(h(0, -.0010, .0002), E1, N1, (0, 0, -1))
    block("relay_window_case", b, lib.fillet2d(lib.rect2d(-.0130, .0130, 0, .0230), .0020, 3), 0, .0230, r=.0012, foot=.0008, mat="alu", asm=r)
    T.bolt("relay_window_screw", h(0, .0095, .0015), N1, .0070, r, mat="zinc", washer=.0042, shank=.0021, L=.0060, h=.0030)
    T.pl("relay_window_nut", lib.rect2d(-.0060, .0060, -.0060, .0060, .001, 3), FP(.1200, .1140), E1, (0, 0, 1), -.0026, -.0013, n=N1, holes=[(0, 0, .0021)], mat="zinc", asm=a, bevel=0)
    # captive nuts on spacers for the wing screws of the cover
    for k, (u, v) in enumerate(WING):
        z = COVER_D - W0 - (.0068 if k == 0 else .0024)
        lib.ring(f"relay_post{k}", FP(u, v, .0002), FP(u, v, z), .0058, .0032, seg=24, mat="zinc", asm=a)
        T.bolt(f"relay_post_bolt{k}", FP(u, v, -t), -N1, .0100, a, mat="zinc", washer=0, shank=.0030, L=.0070, h=.0035)
    # 16: ground strap from the plate to the wall
    s = wire("relay_ground", [FP(.1700, .1060, .0040), FP(.1790, .1130, .0060), FP(.1900, .1200, .0010), FP(.2050, .1160, -.0060), FP(.2150, .1080, -.0098)], .0024, a, mat="braid")
    for k, (p, d) in enumerate(((FP(.1620, .1010), V(s[0]) - V(s[2])), (FP(.2260, .1010, -W0 + .0010), V(s[-1]) - V(s[-3])))):
        eyelet(f"relay_ground_eye{k}", p + N1 * .0002, N1, V(s[0]) - p if k == 0 else V(s[-1]) - p, a, L=.0125)
        T.bolt(f"relay_ground_bolt{k}", p + N1 * .0012, N1, .0100, a, mat="zinc", washer=.0056, shank=.0030, L=.0070, h=.0038)
    return a


COVER_D = .0620                                                     # face of the cover from the wall
COVER = [(.0000, .0000), (.0000, .1700), (.0180, .1930), (.0540, .1950), (.2250, .1180), (.2420, .0950), (.2420, .0270), (.1980, .0080), (.1700, 0)]


def cover():
    a = Asm("relay_cover", "Cover, relay plate", "powertrain", info={"Holds with": "2 wing screws"}, out=(0, 1, .5))
    P = lib.fillet2d(COVER, .0110, 6)
    D, t = COVER_D, .0020
    w0 = .0085
    sh = tray("relay_cover_shell", WALL, P, w0, D, t=t, r=.0060, mat="film_black", asm=a)
    B = lib.fillet2d([(.0960, .0380), (.0960, .1100), (.1000, .1160), (.1720, .1100), (.1760, .1040), (.1760, .0380)], .0060, 5)
    cut = []
    I = inset(B, t + .0002)
    cut.append(rings("c0", WALL, [(I, D - .0060), (I, D + .0060)]))
    lug = [(.0980, .1440), (.1300, .1290), (.1200, .1160), (.1080, .1220)]              # recess round the upper wing screw
    lug = lib.fillet2d([(.1000, .1400), (.1300, .1280), (.1280, .1190), (.1050, .1190)], .0050, 5)
    cut.append(rings("c1", WALL, [(lug, D - .0045), (lug, D + .0060)]))
    cut.append(lib.cyl("c2", WALL(*WING[1], D - .0080), WALL(*WING[1], D + .0060), .0034, seg=24))
    arch = [(.2050, -.0100), (.2050, .0500)] + [(.2140 + .0090 * math.cos(x), .0500 + .0090 * math.sin(x)) for x in [math.pi - i * math.pi / 10 for i in range(11)]] + [(.2230, -.0100)]
    cut.append(rings("c3", WALL, [(arch, .0200), (arch, D + .0060)]))
    # notch in the edge on the wall for the cables of the rear window heating and of the light in the lid [E]
    c = V((2.7880, -.5030, .7720))
    cut.append(lib.box("c4", c.x - .0125, c.x + .0085, c.y - .0300, c.y + .0120, c.z - .0140, c.z + .0240, bevel=0))
    # slot in the lower edge for the harness from the tunnel [E]
    slot_ = [(-.0068, -.0100), (.0068, -.0100)] + [(.0068 * math.cos(i * math.pi / 10), .0365 + .0068 * math.sin(i * math.pi / 10)) for i in range(11)]
    cut.append(rings("c5", F(WALL(.1015, 0, 0), E1, N1, (0, 0, 1)), [(slot_, -.0100), (slot_, .0100)]))
    T.safe_cut(sh, cut)
    tray("relay_cover_bulge", WALL, B, D - t + .0002, D + .0230, t=t, r=.0050, mat="film_black", asm=a)
    f = WALL.move(0, 0, D - .0045)
    f.pl("relay_cover_lug", inset(lug, -.0010), -.0018, 0, holes=[(WING[0][0], WING[0][1], .0034)], mat="film_black", asm=a, bevel=.0003)
    for k, (u, v) in enumerate(WING):                               # 18, 19: washer, wing screw M6 x 12
        p = WALL(u, v, D - (.0045 if k == 0 else 0))
        b = Asm(f"relay_wing{k}", "Wing screw", "powertrain", parent=a, out=(0, 1, 0))
        lib.lathe(f"relay_wing_washer{k}", [(.0033, .0001), (.0062, .0001), (.0062, .0013), (.0033, .0013)], origin=p, axis=N1, seg=24, closed=True, mat="zinc", asm=b)
        lib.lathe(f"relay_wing_hub{k}", [(0, .0014), (.0062, .0014), (.0062, .0024), (.0048, .0070), (.0042, .0082), (0, .0084)], origin=p, axis=N1, seg=24, mat="zinc", asm=b)
        lib.cyl(f"relay_wing_shank{k}", p - N1 * .0090, p + N1 * .0020, .0029, seg=16, mat="zinc", asm=b)
        c = math.radians(20 if k == 0 else 70)
        x = E1 * math.cos(c) + V((0, 0, 1)) * math.sin(c)
        for s in (-1, 1):
            g = F(p, x * s, N1, x.cross(N1) * s)
            g.pl(f"relay_wing_ear{k}{s}", lib.fillet2d([(.0020, .0026), (.0060, .0030), (.0150, .0100), (.0140, .0165), (.0095, .0150), (.0035, .0072)], .0022, 5), -.0012, .0012, mat="zinc", asm=b, bevel=.0005)


def build():
    plate()
    cover()
