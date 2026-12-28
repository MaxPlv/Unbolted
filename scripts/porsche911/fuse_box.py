"""Porsche 911 SC (1983): fuse and relay panel in the front luggage compartment, catalogue 902-00/10..31 and the relays of 903-00/20, 21.

Shapes and proportions from the picture of 902-00 (plate 325 x 111, seven holes, slot, three fuse blocks of 3, 10 and 8 poles); place, lean and the cut rear corner
from BaT-162 nos. 223 and 228: along the left wall between the strut and the battery, leaning outwards at the top, its bent top under the gutter.
"""
import math
from mathutils import Vector
from carkit import lib
from carkit.lib import Asm
from . import kit as T
from . import spec as C
from .elec_kit import F, block, inset, relay_round, rings, socket_round, tray

V = Vector
L, H = .3250, .1110
LEAN = math.radians(10)
YAW = math.radians(3.0)                                             # the rear end stands off the wall, which bulges over the wheel housing: room for the terminals and their cables [E]
EX, E0 = V((math.cos(YAW), math.sin(YAW), 0)), V((-math.sin(YAW), math.cos(YAW), 0))
EY = V((0, 0, 1)) * math.cos(LEAN) - E0 * math.sin(LEAN)            # up the face
EN = E0 * math.cos(LEAN) + V((0, 0, 1)) * math.sin(LEAN)            # to the middle of the car
FR = F(V(C.P_FUSEBOX), EX, EY, EN)                                  # origin: front lower corner of the plate, u to the rear, v up
HOLES = [.0320 + i * .0367 for i in range(7)]                       # relay holes from the front
VH = .0870
BLOCKS = [("fuse_block8", .0060, .1160, 8), ("fuse_block10", .1180, .2570, 10), ("fuse_block3", .2590, .3010, 3)]
AMPS = [8, 8, 8, 16, 8, 8, 25, 8, 16, 16, 8, 8, 25, 16, 8, 8, 8, 16, 25, 8, 8]        # sequence not sourced [E]
FUSE = {8: "tape_white", 16: "enamel_red", 25: "plug_blue"}          # colours of the DIN 72581 ceramic fuses


def plate(a):
    t = .0015
    P = [(0, 0), (L, 0), (L, .0370), (.2590, H), (0, H)]
    slot = lib.fillet2d(lib.rect2d(.0190, .2820, .0480, .0620), .0068, 6)
    holes = [slot] + [(u, VH, .0155) for u in HOLES] + [(u, .0240, .0030) for u in (.0180, .0590, .1020, .1410, .1820, .2230, .2660, .2980, .3140)] + [lib.rect2d(u - .0050, u + .0050, .1025, .1065) for u in (.0835, .1954)]
    holes += [(.2590 + .0025 + (.0420 - .0050) / 3 * (i + .5), .0055, .0019) for i in range(3)]      # wires of the air conditioning come through under the triple block [E]
    FR.pl("fuse_plate", P, -t, 0, holes=holes, mat="black_paint", asm=a, bevel=.0003)
    for k, u in enumerate((.0660, .1770, .2880)):                   # tabs for the lid
        FR.pl(f"fuse_plate_tab{k}", lib.rect2d(u - .0085, u + .0085, -.0150, .0003), -t, 0, holes=[lib.rect2d(u - .0040, u + .0040, -.0110, -.0040)], mat="black_paint", asm=a, bevel=.0003)
    e = [(.0170 + .0085 * math.cos(x), -.0140 + .0085 * math.sin(x)) for x in [math.pi + i * math.pi / 14 for i in range(15)]]
    FR.pl("fuse_plate_eye", e + [(.0255, .0003), (.0085, .0003)], -t, 0, holes=[(.0170, -.0140, .0034)], mat="black_paint", asm=a, bevel=.0003)
    # the top is bent outwards, its outer edge up; two slots there hook on the body
    w = .0470
    g = F(FR(0, H, -.0002), EX, -E0, (0, 0, 1))
    g.pl("fuse_plate_top", [(0, -.0010), (.2590, -.0010), (.2110, w), (0, w)], -t, 0, mat="black_paint", asm=a, bevel=.0003)
    q = F(g(0, w, 0), EX, (0, 0, 1), -E0)
    h = .0200
    up = [(0, -t)]
    up += [(.1900, -t), (.1780, h)]
    for u in (.1670, .0610):
        up += [(u + .0030, h), (u + .0030, h - .0110), (u - .0030, h - .0110), (u - .0030, h)]
    up += [(0, h)]
    q.pl("fuse_plate_lip", up, -t, 0, mat="black_paint", asm=a, bevel=.0002)


def fuse_block(name, f, u0, u1, k, amps, parent, first=1, v0=.0110, rails=(), lugs=False, fix=()):
    """Block of k poles on the plane of f, from u0 to u1: base, walls, springs, screws and the fuses with their pointed ends."""
    a = Asm(name, f"Fuse box, {k} fuses", "ancillaries", parent=parent, info={"Fuses": str(k)}, out=(0, .7, .2))
    v1 = v0 + .0460
    P = lib.fillet2d(lib.rect2d(u0 + .0003, u1 - .0003, v0, v1), .0025, 4)
    base = block(name + "_base", f, P, 0, .0100, r=.0012, mat="plastic_black", asm=a)
    p = (u1 - u0 - .0050) / k
    if fix:                                                         # 813-40/7: two screws M4 x 12 between the poles, their heads sunk in the base; nuts behind the plate
        s_ = Asm(name + "_screws", "Screws of the triple fuse box", "ancillaries", parent=a, info={"Size": "M 4 x 12", "Quantity": "2"}, out=(0, .5, 0))
        for i in fix:
            q = f(u0 + .0025 + p * i, v0 + .0230)
            T.safe_cut(base or lib.bpy.data.objects[name + "_base"], [lib.cyl("fx", q + f.n * .0056, q + f.n * .0140, .0040, seg=28)], "EXACT")
            lib.lathe(f"{name}_fix{i}_head", [(0, .0022), (.0018, .0021), (.0033, .0010), (.0035, 0), (0, 0)], origin=q + f.n * .0057, axis=f.n, seg=22, mat="zinc", asm=s_)
            lib.cyl(f"{name}_fix{i}_shank", q - f.n * .0063, q + f.n * .0059, .0019, seg=14, mat="zinc", asm=s_)
            T.nut(f"{name}_fix{i}_nut", q - f.n * .0018, -f.n, .0070, s_, h=.0030, bore=.0020, washer=.0042, wt=.0008)
    va, vb = v0 + .0105, v0 + .0355
    for i in range(k):
        u = u0 + .0025 + p * (i + .5)
        if i:
            for q, (v_, v__) in enumerate(((v0 + .0030, v0 + .0230 - .0043), (v0 + .0230 + .0043, v1 - .0030)) if i in fix else ((v0 + .0030, v1 - .0030),)):
                f.pl(f"{name}_wall{i}" + "ab"[q] * (i in fix), lib.rect2d(u - p / 2 - .0006, u - p / 2 + .0006, v_, v__), .0098, .0160, mat="plastic_black", asm=a, bevel=.0002)
        c = [f(u, v, .0172) for v in (va, vb)]
        for j, (v, s) in enumerate(((va, -1), (vb, 1))):            # brass springs hold the pointed ends
            f.pl(f"{name}_clip{i}{j}", lib.rect2d(u - .0032, u + .0032, min(v + s * .0004, v + s * .0012), max(v + s * .0004, v + s * .0012)), .0098, .0212, mat="brass", asm=a, bevel=0)
            f.pl(f"{name}_foot{i}{j}", lib.rect2d(u - .0032, u + .0032, min(v, v + s * .0075), max(v, v + s * .0075)), .0098, .0106, mat="brass", asm=a, bevel=0)
            lib.lathe(f"{name}_screw{i}{j}", [(0, 0), (.0024, 0), (.0024, .0012), (.0016, .0020), (0, .0022)], origin=f(u, v + s * .0048, .0112 if fix and j else .0106), axis=f.n, seg=20, mat="zinc", asm=a)
        n = first + i
        b = Asm(f"fuse_{n}", "Fuse", "ancillaries", parent=a, info={"Rating": f"{amps[i]} A"}, out=(0, .5, 0)) if n == 1 else a
        ax = (c[1] - c[0]).normalized()
        lib.lathe(f"fuse{n}_body", [(0, .0020), (.0020, .0024), (.0029, .0050), (.0029, .0200), (.0020, .0226), (0, .0230)], origin=c[0], axis=ax, seg=20, mat=FUSE[amps[i]], asm=b)
        lib.lathe(f"fuse{n}_end0", [(0, .0004), (.0010, .0008), (.0026, .0044), (0, .0046)], origin=c[0], axis=ax, seg=20, mat="copper", asm=b)
        lib.lathe(f"fuse{n}_end1", [(0, .0004), (.0010, .0008), (.0026, .0044), (0, .0046)], origin=c[1], axis=-ax, seg=20, mat="copper", asm=b)
        lib.cyl(f"fuse{n}_strip", c[0] + f.n * .0029 + ax * .0040, c[1] + f.n * .0029 - ax * .0040, .0003, seg=6, mat="copper", asm=b)
        if not lugs:
            f.pl(f"{name}_spring{i}", lib.rect2d(u - .0032, u + .0032, v1 - .0070, v1 - .0062), -.0120, -.0004, mat="brass", asm=a, bevel=0)      # 12: contact spring through the slot of the plate
    for k_, s in enumerate((-1, 1) if lugs else ()):                # rear block: held by two screws M4 x 12 through its lugs, ring and nut behind the plate
        u, vm = (u0 if s < 0 else u1) + s * .0038, v0 + .0230
        f.pl(f"{name}_lug{k_}", lib.fillet2d(lib.rect2d(min(u - s * .0050, u + s * .0036), max(u - s * .0050, u + s * .0036), vm - .0050, vm + .0050), .0024, 4), 0, .0040, holes=[(u, vm, .0021)], mat="plastic_black", asm=a, bevel=.0003)
        lib.lathe(f"{name}_fix{k_}_head", [(0, .0022), (.0018, .0021), (.0033, .0010), (.0035, 0), (0, 0)], origin=f(u, vm, .0040), axis=f.n, seg=22, mat="zinc", asm=a)
        lib.cyl(f"{name}_fix{k_}_shank", f(u, vm, -.0078), f(u, vm, .0042), .0019, seg=14, mat="zinc", asm=a)
        T.nut(f"{name}_fix{k_}_nut", f(u, vm, -.0014), -f.n, .0070, a, h=.0030, bore=.0020, washer=.0042, wt=.0008)
    for i in rails:                                                 # 11A: bridges between neighbouring poles
        u = u0 + .0025 + p * (i + .5)
        f.pl(f"{name}_rail{i}", [(u - .0025, v1 - .0085), (u + p + .0025, v1 - .0085), (u + p + .0025, v1 - .0010), (u - .0025, v1 - .0010)], .0128, .0136, mat="brass", asm=a, bevel=0)
    return a


def blocks():
    n = 0
    for name, u0, u1, k in BLOCKS:
        fuse_block(name, FR.move(0, 0, .0002), u0, u1, k, AMPS[n:n + k], PLATE[0], first=n + 1, rails=(1, 4) if k == 10 else (2,) if k == 8 else (), fix=(1, 2) if k == 3 else ())
        n += k
    # 813-40/6: rail with three prongs under the upper screws of the triple block, one feed for all its fuses
    f, a = FR.move(0, 0, .0002), Asm("ac_fuse_rail", "Connecting rail, triple fuse box", "ancillaries", parent=next(x for x in lib.ASSEMBLIES if x.key == "fuse_block3"), info={"Joins": "3 fuses"}, out=(0, .4, .2))
    U = [.2590 + .0025 + (.0420 - .0050) / 3 * (i + .5) for i in range(3)]
    P = [(U[0] - .0030, .0570 - .0004), (U[0] - .0030, .0482)]
    for i, u in enumerate(U):
        P += [(u + .0030, .0482), (u + .0030, .0545)] if i == 0 else [(u - .0030, .0545), (u - .0030, .0482), (u + .0030, .0482), (u + .0030, .0545 if i < 2 else .0566)]
    f.pl("ac_fuse_rail_strip", P, .0106, .0112, holes=[(u, .0513, .0016) for u in U], mat="brass", asm=a, bevel=.0001)


PLATE = [None]


def relays():
    """In the row of holes: flasher relay 903-00/20, three round relays /21, relay 3 of the air conditioning (813-40); the last socket is closed by a rubber plug. What stands in which hole is not shown in the catalogue [E]."""
    kind = ["round", "round", "flasher", "round", "round", "boot", None]
    for i, (u, k) in enumerate(zip(HOLES, kind)):
        f = FR.move(u, VH, 0)
        if k is None:
            continue
        if k == "boot":                                             # 902-00/17, rubber boot
            a = PLATE[0]
            lib.lathe(f"fuse_boot{i}", [(0, .0022), (.0120, .0022), (.0134, .0014), (.0190, .0014), (.0190, .0002), (.0153, 0), (.0153, -.0017), (.0175, -.0019), (.0160, -.0060), (.0110, -.0110), (0, -.0110)][::-1], origin=f(0, 0), axis=f.n, seg=44, mat="rubber", asm=a)
            continue
        a = Asm(f"relay_front{i}", "Flasher relay" if k == "flasher" else "Relay, A/C condenser blower" if i == 4 else "Relay", "ancillaries", parent=PLATE[0], out=(0, .9, .3))
        socket_round(f"relay_socket{i}", f, PLATE[0], tail=(-.35, -.94) if i < 3 else (.2, -.98) if i == 3 else (-.8, -.6), deep=.0170)
        if k == "round":
            relay_round(f"relay_front{i}", f.move(0, 0, .0004), a, r=.0145, h=.0290, pins=0)
        else:
            P = lib.rect2d(-.0175, .0175, -.0135, .0135)
            block("flasher_can", f, lib.fillet2d(P, .0015, 3), .0040, .0370, r=.0010, mat="alu", asm=a)
            block("flasher_foot", f, lib.fillet2d(lib.rect2d(-.0170, .0170, -.0130, .0130), .0015, 3), .0005, .0050, r=.0004, mat="bakelite", asm=a)


def lid():
    """902-00/15: black cover over fuses and relays, clipped to the plate; both rear corners cut."""
    a = Asm("fuse_lid", "Fuse box lid", "ancillaries", info={"Holds with": "Clips"}, out=(0, 1, .6))
    P = [(.0040, -.0010), (.3010, -.0010), (.3090, .0130), (.3090, .0560), (.2620, .1120), (.0040, .1120)]
    P = lib.fillet2d(P, .0050, 5)
    tray("fuse_lid_shell", FR, P, .0006, .0425, t=.0020, r=.0045, mat="film_black", asm=a)
    f = F(FR(0, .1118, 0), EX, EN, EY)
    for k, u in enumerate((.0850, .1950)):                          # catches at the upper edge, seen as two ribs across the top [F no. 223]
        f.pl(f"fuse_lid_rib{k}", lib.rect2d(u - .0010, u + .0010, .0040, .0370), 0, .0008, mat="film_black", asm=a, bevel=.0003)
        f.pl(f"fuse_lid_catch{k}", lib.rect2d(u - .0060, u + .0060, -.0040, .0012), .0004, .0020, mat="film_black", asm=a, bevel=.0004)


def build():
    a = PLATE[0] = Asm("fuse_panel", "Fuse and relay panel", "ancillaries", info={"Fuses": "21", "Place": "Front luggage compartment, left"}, out=(-.1, .5, .9))
    plate(a)
    blocks()
    relays()
    # 902-00: spacer behind the eye, washers, oval-head tapping screw [the photo shows one screw at the front lower corner]
    p = FR(.0170, -.0140)
    n = EN
    lib.ring("fuse_spacer", p - n * .0092, p - n * .0016, .0065, .0033, seg=28, mat="rubber", asm=a)
    lib.lathe("fuse_screw_washer", [(.0030, .0001), (.0070, .0001), (.0070, .0012), (.0030, .0012)], origin=p, axis=n, seg=28, closed=True, mat="zinc", asm=a)
    lib.lathe("fuse_screw", [(0, .0012), (.0055, .0012), (.0050, .0026), (.0030, .0038), (0, .0042)], origin=p, axis=n, seg=28, mat="zinc", asm=a)
    lib.cyl("fuse_screw_shank", p - n * .0125, p + n * .0015, .0024, seg=14, mat="zinc", asm=a)
    lid()
