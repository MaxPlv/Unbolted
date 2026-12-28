"""Porsche 911 SC (1983, USA): electrical parts that sit apart from the fuse panel - speedometer pulse sender 906-05, control unit of the oxygen sensor and contact of the
ignition lock 901-00, relay of the headlamp washer, wipe interval sender 903-05, relay of the brake warning lamp and plugs 902-19, bulb socket of the rear window switch.

Sizes [S] from the figures with the table of measured sizes, +-20 %.  Places: pulse sender on the right side of the gearbox over the output flange (figure 906-05, owners);
control unit under the passenger seat (owners); wipe interval sender behind the blower (workshop manual, component locations); headlamp washer relay at the right front of
the luggage compartment (figure 902-19); relay of the warning lamp on the bulkhead over the pedals (figure 902-19) - the exact spots there are fitted [E]."""
import math
import numpy as np
from mathutils import Vector
from carkit import lib
from carkit.lib import Asm
from . import kit as T
from . import spec as C
from .dash import FB, KNOBS, KZ, facet, L as DL, SLOT
from .elec_kit import F, block, plug, rings, spade, wire
from .gearbox_case import SEND, SEND_SCREW
from .washers import tie

V = Vector
PB = "plastic_black"
XB = .6119                                                          # front face of the bulkhead
EY, EZ = V((0, 1, 0)), V((0, 0, 1))
# where the harness finds them (filled while building)
END = {}
BRAKE = [V((.2674, -.2607, .5901)), V((.3204, -.2607, .6021))]                # feet of the two switches, the unit leans with the bulkhead


def speed_sender():
    """906-05/6..9: sender in its seat, held by the spring wire 7 with an eye under the bolt 9 M6 x 12; the cable runs forward over the ribs of the case to a white plug beside the shift coupling."""
    a = Asm("speed_sender", "Speedometer pulse sender", "transmission", info={"Counts": "Turns of the output flange"}, out=(0, 1, .2))
    q = lambda P, y: V(C.to_car((C.X_DIFF + P[0], y, C.Z_DIFF + P[2])))     # noqa: E731
    c, s = q(SEND, SEND[1]), q(SEND_SCREW, SEND_SCREW[1])
    ax = V((0, 1, 0))
    f = F(c, (-1, 0, 0), EZ, ax)                                    # u forward, v up
    lib.lathe("speed_sender_body", [(0, -.0245), (.0104, -.0245), (.0114, -.0235), (.0114, -.0160), (.0098, -.0155), (.0098, -.0125), (.0114, -.0120), (.0114, 0), (.0136, .0002), (.0136, .0026), (.0150, .0030), (.0160, .0040), (.0160, .0150),
                                   (.0150, .0166), (.0052, .0166), (.0040, .0150), (0, .0147)], origin=c, axis=ax, seg=56, mat=PB, asm=a)
    lib.lathe("speed_sender_seal", [(.0098, -.0154), (.0117, -.0150), (.0121, -.0140), (.0117, -.0130), (.0098, -.0126)], origin=c, axis=ax, seg=40, closed=True, mat="rubber", asm=a)
    d = (f.x * .55 + f.y * .83).normalized()
    root = c + d * .0135 + ax * .0100
    lib.cyl("speed_sender_neck", root, root + d * .0075, .0042, seg=20, edge=.0008, mat=PB, asm=a)
    # 7: wire 1.8 mm: eye under the bolt, out to the side, up, over the cap, hooked behind it
    w = Asm("speed_sender_spring", "Tensioning spring", "transmission", parent=a, out=(0, 1, 0))
    g = F(s, c - s - ax * (c - s).dot(ax), ax.cross(c - s), ax)     # u towards the cap
    if g.y.z < 0:
        g = F(s, g.x, -g.y, ax)
    r, D = .0009, math.hypot(*(g(0, 0) - c)[::2])
    eye = [g(.0043 * math.cos(t), .0043 * math.sin(t), r + .0002) for t in np.linspace(math.radians(-250), math.radians(0), 22)]
    P = eye + [g(.0043, .0060, r + .0002), g(.0050, .0100, r + .0008), g(.0066, .0118, .0050), g(.0066, .0118, .0145), g(.0085, .0112, .0186), g(D * .75, .0030, .0186), g(D, 0, .0177), g(D + .0110, -.0035, .0186), g(D + .0172, -.0055, .0186), g(D + .0188, -.0060, .0170),
               g(D + .0190, -.0060, .0105), g(D + .0205, -.0065, .0090), g(D + .0235, -.0075, .0090)]
    lib.tube("speed_sender_wire", T.smooth_path(P, 5), r, seg=10, fillet=0, mat="steel_brushed", asm=w)
    T.bolt("speed_sender_bolt", s + ax * (2 * r + .0002), ax, .0100, w, mat="zinc", washer=.0060, shank=.0029, L=.0100, h=.0040, wt=.0016)
    # cable
    st = root + d * .0070
    line = [st, st + d * .0080] + [V(p) for p in ((2.1720, .0940, .4150), (2.1460, .0840, .4222), (2.1120, .0810, .4212), (2.0700, .0812, .4157), (2.0450, .0870, .4020), (2.0220, .0990, .3800), (2.0000, .1120, .3500), (1.9600, .1270, .3150), (1.9200, .1350, .2850),
                                                  (1.8700, .1340, .2730), (1.8000, .1310, .2640), (1.7400, .1180, .2500), (1.7050, .0960, .2440), (1.6930, .0740, .2375), (1.6840, .0665, .2360), (1.6790, .0660, .2360))]
    L = wire("speed_sender_cable", line, .0026, a, mat="rubber", k=8, seg=12)
    # white two-pole plug: half on this cable, half on the tunnel harness
    b = Asm("speed_sender_plug", "Pulse sender plug, 2-pole", "electrics", parent=a, out=(0, 0, -1))
    p = V((1.6560, .0660, .2360))
    plug("speed_plug_a", p + V((.0003, 0, 0)), (1, 0, 0), EZ, (.0240, .0120, .0230), b, mat="plastic_white", ribs=3)
    e, _ = plug("speed_plug_b", p - V((.0003, 0, 0)), (-1, 0, 0), EZ, (.0220, .0110, .0230), b, mat="plastic_white")
    END["speed"] = (e, V((-1, 0, 0)))
    # 911 612 406 01 with the grooved nail 3 x 8: holder on the flange of the gearbox case
    h = Asm("speed_cable_holder", "Pulse sender cable holder", "transmission", parent=a, info={"Holds with": "Grooved nail 3 x 8"}, out=(0, 1, .4))
    j = min(range(len(L)), key=lambda i: abs(V(L[i]).x - 2.1165))
    k, t = V(L[j]), (V(L[j + 1]) - V(L[j - 1])).normalized()
    n = V((0, .806, .592))                                          # normal of the flange's edge here
    n = (n - t * n.dot(t)).normalized()
    m = t.cross(n).normalized()
    if m.z > 0:
        m = -m
    u = F(k, m, n, t)                                               # down the flange, away from it
    R, th = .0027, .0010
    foot = -R - .0003
    arc = lambda q: [(q * math.cos(x), q * math.sin(x)) for x in np.linspace(math.radians(205), math.radians(-30), 20)]     # noqa: E731
    out = arc(R + th) + [(R + .0016, foot + th), (.0150, foot + th), (.0150, foot), (R + .0002, foot)] + arc(R)[::-1]
    u.pl("speed_cable_clip", out, -.0045, .0045, mat="zinc", asm=h, bevel=0)
    q0 = u(.0098, foot + th, 0)
    lib.lathe("speed_cable_nail_head", [(0, .0016), (.0014, .0015), (.0026, .0006), (.0027, 0), (0, 0)], origin=q0, axis=n, seg=22, mat="zinc", asm=h)
    lib.cyl("speed_cable_nail_shank", q0 - n * .0070, q0 + n * .0002, .0015, seg=14, mat="zinc", asm=h)
    # the cable is tied to the heater cable where the two meet
    print("[senders] pulse sender cable %.0f mm" % (sum((V(x) - V(y)).length for x, y in zip(L, L[1:])) * 1000))


def lambda_unit():
    """901-00/37..41: flat box on the floor under the passenger seat; frame of the connector with two feet at one long side, bolts 39 come up through the floor."""
    a = Asm("lambda_unit", "Control unit, oxygen sensor", "electrics", info={"Size": "142 x 123 x 24 mm"}, out=(0, .4, 1))
    zf = .2300
    f = F((1.0480, .2980, zf), (1, 0, 0), EY, EZ)                   # u along the car, v to the right; the connector looks at the tunnel
    P = lib.fillet2d(lib.rect2d(-.0650, .0650, -.0600, .0615), .0022, 3)
    block("lambda_unit_case", f, P, .0010, .0245, r=.0010, foot=.0010, mat="alu", asm=a)
    f.pl("lambda_unit_seam", lib.rect2d(-.0652, .0652, -.0560, .0616), .0120, .0126, mat="steel_dark", asm=a, bevel=0)
    f.pl("lambda_unit_tab", lib.fillet2d(lib.rect2d(-.0080, .0080, .0600, .0690), .0025, 3), .0010, .0024, mat="alu", asm=a, bevel=.0002)
    # frame of the connector
    v = F(f(0, -.0600, 0), (1, 0, 0), EZ, (0, -1, 0))
    v.pl("lambda_unit_frame", lib.fillet2d(lib.rect2d(-.0560, .0560, .0016, .0236), .0015, 3), -.0002, .0060, holes=[lib.rect2d(-.0500, .0500, .0060, .0190)], mat=PB, asm=a, bevel=.0003)
    v.pl("lambda_unit_strip", lib.rect2d(-.0498, .0498, .0062, .0188), .0001, .0006, mat=PB, asm=a, bevel=0)
    for r_ in (0, 1):
        for i in range(17):
            x = -.0450 + .0900 * i / 16
            v.pl(f"lambda_unit_pin{r_}_{i}", lib.rect2d(x - .0012, x + .0012, .0092 + .0060 * r_, .0100 + .0060 * r_), .0005, .0052, mat="brass", asm=a, bevel=0)
    f.pl("lambda_unit_lug", lib.fillet2d(lib.rect2d(-.0070, .0070, -.0740, -.0595), .0020, 3), .0006, .0018, mat="alu", asm=a, bevel=.0002)
    for k, s in ((0, -1), (1, 1)):                                  # ear: upright leaf with a hole, foot below it
        x = s * .0650
        f.pl(f"lambda_unit_foot{k}", lib.fillet2d(lib.rect2d(min(x - s * .0010, x + s * .0170), max(x - s * .0010, x + s * .0170), -.0700, -.0520), .0025, 3), 0, .0012, holes=[(s * .0735, -.0610, .0033)], mat="alu", asm=a, bevel=.0002)
        e = F(f(x, -.0510, 0), (1, 0, 0), EZ, (0, -1, 0))
        e.pl(f"lambda_unit_ear{k}", lib.fillet2d(lib.rect2d(min(-s * .0010, s * .0170), max(-s * .0010, s * .0170), .0002, .0220), .0025, 3), -.0012, 0, holes=[(s * .0100, .0150, .0025)], mat="alu", asm=a, bevel=.0002)
        p = f(s * .0735, -.0610, .0012)
        T.nut(f"lambda_unit_nut{k}", p, EZ, .0100, a, h=.0050, bore=.0030, washer=.0060, wt=.0012, stud=.0030)
        z0 = .1983 if k == 1 else .2001                             # underside of the floor pan
        T.bolt(f"lambda_unit_bolt{k}", (p.x, p.y, z0 - .0002), -EZ, .0100, a, mat="zinc", washer=.0085, shank=.0029, L=p.z - z0 + .0040, h=.0040)
    END["lambda"] = (v(0, .0125, .0060), V((0, -1, 0)))


def key_contact():
    """901-00/28: small angled contact with two flat pins, clipped under the ignition lock."""
    a = Asm("key_contact", "Ignition key contact", "electrics", info={"Warns": "Key left in the lock"}, out=(0, 0, -1))
    f = F((.6580, -.3850, .7143), EY, (1, 0, 0), (0, 0, -1))
    P = lib.fillet2d([(-.0110, -.0055), (.0060, -.0055), (.0110, 0), (.0060, .0055), (-.0110, .0055)], .0012, 3)
    block("key_contact_body", f, P, -.0004, .0100, r=.0008, mat=PB, asm=a)
    lib.cyl("key_contact_rivet", f(.0040, 0, .0098), f(.0040, 0, .0108), .0022, seg=18, edge=.0003, mat="brass", asm=a)
    for i in (0, 1):
        spade(f"key_contact_pin{i}", f(-.0108, -.0030 + .0060 * i, .0060), -EY, (1, 0, 0), a, w=.0040)
    END["key"] = (f(-.0190, 0, .0060), -EY)


def washer_relay():
    """903-05/28, 29 with 902-19/5: relay of the headlamp washer, strap riveted round it, on the right wall of the luggage compartment at the front."""
    a = Asm("headlamp_washer_relay", "Relay, headlamp washer", "electrics", info={"Fitted with": "Tapping screw B 4.8 x 13"}, out=(0, -1, .3))
    yw = .4879
    f = F((-.5850, yw - .0165, .5450), (-1, 0, 0), (0, -1, 0), EZ)       # u forward along the wall, v into the compartment
    P = lib.fillet2d(lib.rect2d(-.0150, .0150, -.0150, .0150), .0022, 3)
    block("washer_relay_can", f, P, 0, .0400, r=.0016, foot=.0006, mat="alu", asm=a)
    block("washer_relay_foot", f, lib.fillet2d(lib.rect2d(-.0142, .0142, -.0142, .0142), .0018, 3), -.0020, .0004, r=.0003, mat=PB, asm=a)
    o = lambda d: [(-.0152 - d, .0152 + d), (-.0152 - d, -.0152 - d), (.0152 + d, -.0152 - d), (.0152 + d, .0152 + d)]          # noqa: E731
    f.pl("washer_relay_strap", o(.0012) + o(0)[::-1], .0170, .0270, mat="zinc", asm=a, bevel=0)                            # open at the front, closed by the rivets there
    f.pl("washer_relay_strap_end", [(.0150, -.0163), (.0400, -.0163), (.0400, -.0151), (.0150, -.0151)], .0170, .0270, mat="zinc", asm=a, bevel=0)
    for k, u in enumerate((-.0080, .0080)):
        lib.lathe(f"washer_relay_rivet{k}", [(0, .0014), (.0016, .0012), (.0024, 0), (0, 0)], origin=f(u, .0149, .0220), axis=(0, -1, 0), seg=18, mat="zinc", asm=a)
    s = F(f(.0325, -.0151, .0220), (1, 0, 0), EZ, (0, -1, 0))
    lib.lathe("washer_relay_screw_head", [(0, .0026), (.0030, .0024), (.0045, .0010), (.0046, 0), (0, 0)], origin=s(0, 0), axis=s.n, seg=26, mat="zinc", asm=a)
    lib.cyl("washer_relay_screw_shank", s(0, 0, -.0125), s(0, 0, .0002), .0021, seg=14, mat="zinc", asm=a)
    g = F(f(0, 0, -.0020), f.x, f.y, f.n)
    for i, (u, v, t) in enumerate(((-.0085, 0, 0), (.0085, 0, 0), (0, .0085, 1), (0, -.0085, 1))):
        spade(f"washer_relay_pin{i}", g(u, v, 0), -EZ, g.x if t else g.y, a)
    # 5: square socket with the cross of bosses round the four terminals
    b = Asm("washer_relay_socket", "Relay socket, headlamp washer", "electrics", parent=a, out=(0, 0, -1))
    c = lib.rect2d
    f2 = F(g(0, 0, -.0006), f.x, -f.y, -EZ)
    cross = [(-.0075, -.0140), (.0075, -.0140), (.0075, -.0075), (.0140, -.0075), (.0140, .0075), (.0075, .0075), (.0075, .0140), (-.0075, .0140), (-.0075, .0075), (-.0140, .0075), (-.0140, -.0075), (-.0075, -.0075)]
    holes = [c(u - (.0034 if t else .0008), u + (.0034 if t else .0008), -v - (.0008 if t else .0034), -v + (.0008 if t else .0034)) for u, v, t in ((-.0085, 0, 0), (.0085, 0, 0), (0, .0085, 1), (0, -.0085, 1))]
    f2.pl("washer_relay_socket_body", lib.fillet2d(cross, .0010, 3), 0, .0200, holes=holes, mat=PB, asm=b, bevel=.0003)
    f2.pl("washer_relay_socket_rim", lib.fillet2d(c(-.0118, .0118, -.0118, .0118), .0020, 3), .0050, .0190, holes=holes, mat=PB, asm=b, bevel=.0004)
    END["washer_relay"] = (f2(0, 0, .0198), -EZ)


def pulse_sender():
    """903-05/34, 35: box of the wipe interval on the bulkhead behind the blower, recessed socket with five flat pins, one screw B 4.8 x 9.5 through its lug."""
    a = Asm("wipe_interval_sender", "Pulse sender, wipe interval", "electrics", info={"Size": "72 x 70 x 33 mm"}, out=(-1, 0, .4))
    f = F((XB - .0004, .1520, .7700), (0, -1, 0), EZ, (-1, 0, 0))
    ob = block("interval_case", f, lib.fillet2d(lib.rect2d(-.0360, .0360, -.0350, .0350), .0020, 3), 0, .0330, r=.0014, mat=PB, asm=a)
    hexa = [(-.0180, .0030), (-.0100, .0110), (.0180, .0110), (.0180, -.0110), (-.0100, -.0110), (-.0180, -.0030)]
    m = f.move(-.0040, -.0030, 0)
    T.safe_cut(ob, [T.pl("ivc", hexa, m.o, m.x, m.y, .0225, .0400, n=m.n, bevel=0)], keep=.7)
    m.pl("interval_rim", [(u * 1.10, v * 1.14) for u, v in hexa], .0326, .0338, holes=[hexa], mat=PB, asm=a, bevel=0)
    for i, (u, v, h) in enumerate(((-.0110, 0, 1), (-.0030, .0050, 0), (.0060, .0050, 0), (.0135, .0050, 0), (.0040, -.0055, 0))):
        w = lib.rect2d(u - (.0004 if h else .0031), u + (.0004 if h else .0031), v - (.0031 if h else .0004), v + (.0031 if h else .0004))
        m.pl(f"interval_pin{i}", w, .0222, .0318, mat="brass", asm=a, bevel=0)
    f.pl("interval_lug", lib.fillet2d(lib.rect2d(-.0080, .0080, .0340, .0500), .0035, 4), 0, .0030, holes=[(0, .0430, .0026)], mat=PB, asm=a, bevel=.0003)
    s = f(0, .0430, .0030)
    lib.lathe("interval_screw_head", [(0, .0026), (.0030, .0024), (.0045, .0010), (.0046, 0), (0, 0)], origin=s, axis=f.n, seg=26, mat="zinc", asm=a)
    lib.cyl("interval_screw_shank", s - f.n * .0095, s + f.n * .0002, .0021, seg=14, mat="zinc", asm=a)
    END["interval"] = (m(0, 0, .0338), f.n)


def warning_relay():
    """902-19/13 and its socket 999 652 192 47 with the tab: relay of the double warning lamp."""
    a = Asm("warning_relay", "Relay, brake warning lamp", "electrics", info={"Size": "30 x 30 x 50 mm"}, out=(-1, 0, .4))
    f = F((XB - .0004 - .0152, -.2000, .7860), EY, (-1, 0, 0), EZ)
    P = lib.fillet2d(lib.rect2d(-.0150, .0150, -.0150, .0150), .0018, 3)
    block("warning_relay_can", f, P, .0004, .0500, r=.0014, foot=.0006, mat="alu", asm=a)
    b = Asm("warning_relay_socket", "Relay socket with tab", "electrics", parent=a, out=(0, 0, -1))
    g = F(f(0, 0, 0), f.x, -f.y, -EZ)
    pins = ((-.0085, 0, 0), (.0085, 0, 0), (0, .0085, 1), (0, -.0085, 1), (0, 0, 1))
    c = lib.rect2d
    holes = [c(u - (.0034 if t else .0008), u + (.0034 if t else .0008), v - (.0008 if t else .0034), v + (.0008 if t else .0034)) for u, v, t in pins]
    g.pl("warning_relay_socket_body", P, 0, .0220, holes=holes, mat=PB, asm=b, bevel=.0005)
    for i, (u, v, t) in enumerate(pins):
        spade(f"warning_relay_pin{i}", f(u, -v, .0006), -EZ, f.x if t else f.y, a)
    e = F((XB - .0004, -.1850, .7750), EY, EZ, (-1, 0, 0))
    e.pl("warning_relay_tab", lib.fillet2d(lib.rect2d(-.0040, .0140, -.0070, .0070), .0030, 4), 0, .0022, holes=[(.0075, 0, .0024)], mat=PB, asm=b, bevel=.0003)
    s = e(.0075, 0, .0022)
    lib.lathe("warning_relay_screw_head", [(0, .0024), (.0028, .0022), (.0041, .0009), (.0042, 0), (0, 0)], origin=s, axis=e.n, seg=24, mat="zinc", asm=b)
    lib.cyl("warning_relay_screw_shank", s - e.n * .0095, s + e.n * .0002, .0019, seg=14, mat="zinc", asm=b)
    END["warn_relay"] = (g(0, 0, .0218), -EZ)


def brake_plugs():
    """902-19/11: round caps with three terminals on the two brake light switches of the master cylinder."""
    a = Asm("brake_switch_plugs", "Plugs of the brake light switches", "electrics", info={"Quantity": "2"}, out=(0, 1, 0))
    d = V((0, .994, .11)).normalized()
    for k, o in enumerate(BRAKE):
        lib.lathe(f"brake_plug{k}", [(0, .0345), (.0070, .0345), (.0092, .0335), (.0100, .0310), (.0100, .0245), (.0124, .0240), (.0128, .0232), (.0128, .0186), (.0122, .0180), (.0101, .0180), (.0101, .0232), (0, .0232)], origin=o, axis=d, seg=48, mat="rubber", asm=a)
        lib.lathe(f"brake_plug_neck{k}", [(0, .0340), (.0052, .0340), (.0046, .0420), (.0036, .0440), (0, .0440)], origin=o, axis=d, seg=28, mat="rubber", asm=a)
        END[f"brake{k}"] = (o + d * .0430, d)


def switch_light():
    """903-05/13, 14: bulb socket pushed into the back of the rear window switch, bulb with its two side pins inside."""
    a = Asm("switch_bulb_socket", "Bulb socket, rear window switch", "electrics", info={"Bulb": "12 V, 1.2 W"}, out=(-1, 0, 0))
    ax = -V(facet(KZ).N)
    o = V(DL(KNOBS["rear_window"], KZ, -.0335))
    lib.lathe("switch_bulb_socket_body", [(0, .0100), (.0032, .0100), (.0032, -.0040), (.0037, -.0040), (.0037, 0), (.0052, .0003), (.0052, .0030), (.0044, .0036), (.0044, .0110), (.0036, .0135), (.0020, .0150), (0, .0150)], origin=o, axis=ax, seg=28, mat=PB, asm=a)
    lib.lathe("switch_bulb", [(0, -.0130), (.0016, -.0126), (.0026, -.0105), (.0026, -.0050), (.0030, -.0036), (.0030, .0096), (0, .0096)], origin=o, axis=ax, seg=20, mat="lamp_clear", asm=a)
    END["switch_bulb"] = (o + ax * .0145, ax)


def warning_plug():
    """902-19/12: flat housing with a row of terminals on the back of the double warning lamp."""
    a = Asm("warning_lamp_plug", "Plug, double warning lamp", "electrics", out=(-1, 0, 0))
    e, d = plug("warning_plug", DL((SLOT[0] + SLOT[1]) / 2, (SLOT[2] + SLOT[3]) / 2, -.0252, FB), -V(FB.N), FB.U, (.0360, .0130, .0200), a, ribs=5)
    END["warn_lamp"] = (e, d)


def build():
    speed_sender()
    lambda_unit()
    key_contact()
    washer_relay()
    pulse_sender()
    warning_relay()
    brake_plugs()
    switch_light()
    warning_plug()
