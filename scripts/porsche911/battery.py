"""Porsche 911 SC (1983): battery, its carrier plate, hold-down, ground strap and terminals. Catalogue 902-00/1..8 and 801-10/32.

Case: the drawing shows a case 1.6..1.7 times as long as wide (axonometric scales solved from the three axes), so 278 x 175 x 190 (EN size L3, BCI 48); the photographed
car BaT-162 carries the same size [F no. 228, label readable]. The catalogue row says 88 Ah, for which owners name the longer 353 mm case; that one does not go
between the tank and the wall of this model [gap in the sources, see the audit].
Place: front left corner of the luggage compartment, turned 28 degrees, posts on the outer side, minus in front [F nos. 223, 228].
"""
import math
from mathutils import Vector
from carkit import lib
from carkit.lib import Asm
from . import kit as T
from . import spec as C

V = Vector
L, W, H = .2780, .1750, .1900
O = V(C.P_BATTERY)                                                  # middle of the base
A = math.radians(C.BATTERY_TURN)
EU, EV, EW = V((math.cos(A), math.sin(A), 0)), V((-math.sin(A), math.cos(A), 0)), V((0, 0, 1))      # to the rear end, to the middle of the car, up
CASE, STRAP, LEAD = "plastic_black", "strap_black", "lead_dark"
MINUS, PLUS = (-.1130, -.0620), (.1130, -.0620)


def at(u, v, w=0.0):
    return O + EU * u + EV * v + EW * w


def slab(name, u, v, z0, z1, asm, r=.004, holes=(), mat=CASE, bevel=.0010, pts=None, c=(0, 0)):
    return T.pl(name, pts or lib.rect2d(c[0] - u, c[0] + u, c[1] - v, c[1] + v, r, 5), O, EU, EV, z0, z1, holes=holes, mat=mat, asm=asm, bevel=bevel)


def carrier():
    """801-10/32, 911 501 285 00: flat plate over the sloping floor, its front and outer edges bent down, two weld tabs, two holes [K picture, S 453 x 294]."""
    a = Asm("battery_carrier", "Battery carrier plate", "body", info={"Welded to": "Front floor panel"}, out=(0, 0, -.4))
    t = .0012
    P = [(-.1380, -.0905), (.1290, -.0905), (.1480, -.0805), (.1480, .0700), (.1100, .0895), (-.0900, .0895), (-.1560, .0600), (-.1560, -.0720)]
    slab("bat_plate", 0, 0, -t, 0, a, pts=lib.fillet2d(P, .006, 4), holes=[(-.0600, .0450, .0060), (.0600, .0450, .0060)], mat="paint_inner", bevel=.0003)
    # skirts down to the floor
    for k, (p, q) in enumerate((((-.0900, .0895), (.1100, .0895)), ((.1480, .0560), (.1480, -.0720)))):
        p3, q3 = at(*p, -t), at(*q, -t)
        ex = (q3 - p3).normalized()
        n = V((ex.y, -ex.x, 0))
        d = (p3 - q3).length
        z = O.z - t - .2745
        T.pl(f"bat_skirt{k}", [(.004, .0004), (d - .004, .0004), (d - .014, -z), (.014, -z)], p3, ex, EW, -t, 0, mat="paint_inner", asm=a, bevel=.0002)
    return a


def case(a):
    slab("bat_foot", L / 2, W / 2, 0, .0110, a, r=.0110)
    slab("bat_foot_step", L / 2 - .0025, W / 2 - .0025, .0105, .0290, a)
    slab("bat_body", L / 2 - .0065, W / 2 - .0065, .0280, .1500, a, r=.006)
    for i, su in enumerate((-1, 1)):                                # strengthened corners
        for j, sv in enumerate((-1, 1)):
            u, v = su * (L / 2 - .0115), sv * (W / 2 - .0115)
            slab(f"bat_corner{i}{j}", .0072, .0072, .0280, .1500, a, r=.004, c=(u, v), bevel=0)
    slab("bat_rim", L / 2 - .0020, W / 2 - .0020, .1490, .1610, a)
    # lid: the deck, low in the two corners of the posts, with a groove for the caps
    u, v, r = L / 2 - .0045, W / 2 - .0045, .004
    slab("bat_lid", u, v, .1605, .1700, a, bevel=.0012)
    d = [(-u, -v + .0520), (-u + .0520, -v + .0520), (-u + .0520, -v), (u - .0520, -v), (u - .0520, -v + .0520), (u, -v + .0520), (u, v), (-u, v)]
    g = lib.rect2d(-.1270, .1270, .0010, .0410, .003, 4)
    slab("bat_deck", 0, 0, .1695, .1880, a, pts=lib.fillet2d(d, r, 5), holes=[g], bevel=.0016)
    slab("bat_groove", .1275, .0205, .1690, .1800, a, c=(0, .0210), bevel=0)
    for i in range(6):
        c = at((i - 2.5) * .0410, .0210, .1798)
        lib.lathe(f"bat_cap{i}", [(0, 0), (.0128, 0), (.0135, .0008), (.0135, .0070), (.0125, .0082), (0, .0082)], origin=c, axis=EW, seg=48, mat="plastic_black", asm=a)
        for k in range(24):
            x = 2 * math.pi * k / 24
            q = c + (EU * math.cos(x) + EV * math.sin(x)) * .0135
            lib.cyl(f"bat_cap{i}_rib{k}", q + EW * .0010, q + EW * .0068, .0007, seg=6, mat="plastic_black", asm=a)
    for nm, p, rr in (("minus", MINUS, .0090), ("plus", PLUS, .0098)):
        lib.lathe("bat_seat_" + nm, [(0, 0), (.0145, 0), (.0140, .0030), (0, .0030)], origin=at(*p, .1698), axis=EW, seg=40, mat=CASE, asm=a)
        lib.lathe("bat_post_" + nm, [(0, 0), (rr, 0), (rr - .0008, .0172), (rr - .0016, .0180), (0, .0180)], origin=at(*p, .1720), axis=EW, seg=40, mat="lead", asm=a)
    s = .0060
    T.pl("bat_sign_minus", lib.rect2d(-s, s, -.0011, .0011), at(-.0780, -.0660), EU, EV, .1879, .1886, mat=CASE, asm=a, bevel=.0002)
    T.pl("bat_sign_plus", [(-s, -.0011), (-.0011, -.0011), (-.0011, -s), (.0011, -s), (.0011, -.0011), (s, -.0011), (s, .0011), (.0011, .0011), (.0011, s), (-.0011, s), (-.0011, .0011), (-s, .0011)], at(.0780, -.0660), EU, EV, .1879, .1886,
         mat=CASE, asm=a, bevel=.0002)


def handles(a):
    """A rope with a grip tube through two lugs under the rim, at each end."""
    for k, s in (("front", -1), ("rear", 1)):
        u = s * (L / 2 - .0060)
        for j, v in enumerate((-.0420, .0420)):
            T.pl(f"bat_lug_{k}{j}", [(0, v - .0130), (s * .0058, v - .0095), (s * .0058, v + .0095), (0, v + .0130)], at(u, 0), EU, EV, .1240, .1485, mat=CASE, asm=a, bevel=.0008)
        x = u + s * .0032
        lib.tube("bat_rope_" + k, T.smooth_path([at(x, -.0420, .1240), at(x, -.0400, .1060), at(x, -.0230, .0980), at(x, 0, .0965), at(x, .0230, .0980), at(x, .0400, .1060), at(x, .0420, .1240)], 8), .0021, seg=12, mat=STRAP, asm=a)
        lib.tube("bat_rope_grip_" + k, [at(x, -.0170, .0973), at(x, 0, .0965), at(x, .0170, .0973)], .0030, seg=14, mat="plastic_black", asm=a)


def holddown():
    """902-00/3 and 4: bent plate whose lip grips the foot of the battery at the front end, bolt M8 x 20 [K picture, F no. 228]."""
    a = Asm("battery_holddown", "Battery hold-down plate", "ancillaries", info={"Bolt": "M8 x 20"}, out=(-.4, 0, .4))
    o, w = at(-L / 2, -.0100), .0615                                    # in the middle of the front edge [F no. 224]
    t = .0025
    prof = [(.0040, .0300), (.0008, .0285), (.0008, .0125), (-.0065, .0060), (-.0120, .0027), (-.0400, .0027)]
    prof = [(u, z) for u, z in prof]
    # sheet: outline of the section thickened downwards / outwards
    N = []
    for i, p in enumerate(prof):
        a0, b0 = V((*prof[max(i - 1, 0)], 0)), V((*prof[min(i + 1, len(prof) - 1)], 0))
        d = (b0 - a0).normalized()
        N.append((p[0] + d.y * t, p[1] - d.x * t))
    top = [(p[0] - .0008 - (.0008 if i < 3 else 0), p[1]) for i, p in enumerate(prof)]
    out = [(q[0] - .0008 - (.0008 if i < 3 else 0), q[1]) for i, q in enumerate(N)]
    half = [w, w, w, w, w, .0300]
    rings = []
    for v_ in (-1, 1):
        rings.append([o + EU * u + EV * v_ * h + EW * z for (u, z), h in zip(top + out[::-1], half + half[::-1])])
    lib.loft("bat_hold", rings, mat="black_paint", asm=a, bevel=.0004)
    for k, v_ in enumerate((-.0400, .0400)):                        # pressed ribs in the bend
        T.pl(f"bat_hold_rib{k}", [(-.0040, .0085), (-.0150, .0034), (-.0060, .0034)], o + EV * (v_ - .0020), EU, EW, 0, .0040, mat="black_paint", asm=a, bevel=.0005)
    p = o + EU * -.0270 + EW * .0052
    T.bolt("bat_hold_bolt", p, EW, .0130, a, mat="zinc", washer=.0085, shank=.0040, L=.0100)
    return a


def shoe(name, p, asm, d, hexagon):
    """Pole clamp: ring with two jaws and a cross bolt; d - direction of the cable."""
    d = V(d).normalized()
    e = EW.cross(d)
    O_ = p + EW * .0010
    ring = lib.circle2d(0, 0, .0160, 40)
    T.pl(name, ring, O_, d, e, .0020, .0145, holes=[(0, 0, .0092)], mat=LEAD, asm=asm, bevel=.0010)
    for k, s in enumerate((-1, 1)):
        T.pl(f"{name}_jaw{k}", [(-.0270, s * .0020), (-.0270, s * .0090), (-.0115, s * .0110), (-.0115, s * .0020)], O_, d, e, .0025, .0140, mat=LEAD, asm=asm, bevel=.0010)
    q = O_ + d * -.0215 + EW * .0082
    lib.cyl(name + "_bolt_shank", q - e * .0150, q + e * .0160, .0030, seg=16, mat="zinc", asm=asm)
    lib.lathe(name + "_bolt_head", [(0, 0), (.0056, 0), (.0056, .0040), (0, .0045)], origin=q - e * .0090, axis=-e, seg=6, mat="zinc", asm=asm)
    T.nut(name + "_nut", q + e * .0090, e, .0100, asm, h=.0050, bore=.0030)
    s0 = O_ + EW * .0082
    lib.lathe(name + "_socket", [(0, .0135), (.0078, .0135), (.0086, .0150), (.0086, .0330), (.0074, .0345), (.0056, .0345), (.0056, .0200), (0, .0200)], origin=s0, axis=d, seg=6 if hexagon else 28, mat=LEAD, asm=asm)
    return s0 + d * .0210


def ground():
    """902-00/5..7: twisted ground strap from the minus post to the body, nut M8 x 1, washer 8.4. The place on the body is not shown anywhere [E]."""
    a = Asm("battery_ground", "Battery ground strap", "ancillaries", info={"Connects": "Minus pole to body"}, out=(-.3, -.2, .6))
    d = (-EV * .66 - EU * .75).normalized()
    s = shoe("bat_minus_clamp", at(*MINUS, .1730), a, d, True)
    e = V(C.P_GROUND)                                              # on the wall
    n = V((0, 1, 0))
    P = [s, s + d * .0160, V((-.6640, -.4020, s.z - .0060)), V((-.6430, -.4330, s.z - .0170)), V((-.6180, -.4590, s.z - .0290)), e + V((-.0060, .0100, .0400)), e + n * .0040 + V((0, 0, .0220))]
    line = T.smooth_path(P, 10)
    lib.tube("bat_ground_strand", line, .0046, seg=16, mat="braid", asm=a)
    lib.cyl("bat_ground_crimp", e + n * .0040 + V((0, 0, .0140)), e + n * .0040 + V((0, 0, .0300)), .0072, seg=6, mat="zinc", asm=a)
    T.pl("bat_ground_eye", lib.fillet2d([(-.0060, .0160), (-.0110, .0060), (-.0110, -.0060), (-.0060, -.0110), (.0060, -.0110), (.0110, -.0060), (.0110, .0060), (.0060, .0160)], .004, 5), e, (1, 0, 0), (0, 0, 1), .0005, .0025, n=n, holes=[(0, 0, .0043)],
         mat="zinc", asm=a, bevel=.0003)
    T.nut("bat_ground_nut", e + n * .0037, n, .0130, a, h=.0065, bore=.0040, washer=.0080, stud=.0040)
    b = Asm("battery_ground_stud", "Ground stud", "body", out=(0, -1, 0))
    lib.cyl("bat_ground_stud_shank", e - n * .0040, e + n * .0036, .0040, seg=20, mat="zinc", asm=b)


def build():
    carrier()
    a = Asm("battery", "Battery", "ancillaries", info={"Voltage": "12 V", "Capacity": "88 Ah"}, out=(-.3, -.1, 1))
    case(a)
    handles(a)
    holddown()
    ground()
    b = Asm("battery_plus_clamp", "Battery plus terminal", "ancillaries", out=(0, -.2, .8))
    shoe("bat_plus", at(*PLUS, .1730), b, C.PLUS_DIR, False)
    # 902-00/2: cover over the plus pole, 94 x 49, four legs, a plus sign
    c = Asm("battery_pole_cover", "Plus pole cover", "ancillaries", out=(0, -.2, 1.2))
    p, z = at(PLUS[0] - .0060, PLUS[1] + .0010), .1965
    T.pl("bat_cover", lib.rect2d(-.0470 + .0060, .0330, -.0245, .0245, .003, 4), p, EU, EV, z, z + .0020, mat="plastic_black", asm=c, bevel=.0005)
    for i, (u, v) in enumerate(((-.0360, -.0200), (-.0360, .0200), (.0280, -.0155), (.0280, .0155))):
        low = .1885 if u < 0 else .1708
        T.pl(f"bat_cover_leg{i}", lib.rect2d(u - .0020, u + .0020, v - .0012, v + .0012), p, EU, EV, low, z + .0004, mat="plastic_black", asm=c, bevel=.0002)
    s = .0070
    T.pl("bat_cover_plus", [(-s, -.0012), (-.0012, -.0012), (-.0012, -s), (.0012, -s), (.0012, -.0012), (s, -.0012), (s, .0012), (.0012, .0012), (.0012, s), (-.0012, s), (-.0012, .0012), (-s, .0012)], p, EU, EV, z + .0019, z + .0026, mat="plastic_black", asm=c,
         bevel=.0002)
