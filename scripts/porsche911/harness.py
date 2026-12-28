"""Porsche 911 SC (1983, USA): wiring harnesses, front half and cabin [K 902-10, 902-12, 902-14 ... 902-19, 907-00].

One assembly for each harness of the catalogue. The runs between the ends come from harness_ways.py; terminals sit on the blades of the finished parts.
What the pictures do not show - the order of the wires on the fuses, the exact places of the passes - is an estimate [E].
"""
import math
import numpy as np
from mathutils import Vector
from carkit import lib
from carkit.lib import Asm
from . import fit
from . import kit as T
from .elec_kit import eyelet
from .harness_kit import *                                                                                  # noqa: F401,F403
from .harness_kit import V, F

SIDES = (("L", -1, "left"), ("R", 1, "right"))
X, Y, Z = V((1, 0, 0)), V((0, 1, 0)), V((0, 0, 1))


def A(key, label, number, leads="", out=(0, 0, .4), **info):
    i = {"Part number": number}
    if leads:
        i["Leads"] = leads
    i.update(info)
    return Asm(key, label, "electrics", info=i, out=out)


def join_box(name, end, r, s, a, n=3, first=0, run="box"):
    """The wires of a bundle that starts behind the fuse panel go on into the feed of the fuses."""
    G = []
    for i in range(n):
        p, t = at(run, s + i * .009)
        G.append((p, V(end[0]) - p + V((0, 0, .004 * (i - 1)))))
    fan(name, end, r, G, a, rad=.0010, first=first, lead=.004, k=.010)


def blades(key, n, first=0):
    return [f"{key}{i}" for i in range(first, first + n)]


def top(name, d):
    """Middle of the end face of a part that looks along d."""
    X, _ = fit.mesh(name)
    c, d = V(((X.min(0) + X.max(0)) / 2).tolist()), V(d).normalized()
    return c + d * max((V(x.tolist()) - c).dot(d) for x in X)


def gauge(key, run, a, first=0, trim=.014):
    e = bundle(run, a, b=trim)[1]
    plugs("w_" + key, blades(f"{key}_pin", 3), e, way(run)[0], a, rad=.0010, first=first, tip=(-1, 0, 0), over=.62)


def lamps_of(key, run, a, first=0, trim=.012):
    e = bundle(run, a, b=trim)[1]
    G = []
    for k in range(3):
        n = V((-.97, 0, -.22)).normalized()
        p = top(f"{key}_socket{k}", n)
        for s in (-1, 1):
            G.append((p + Y * .0015 * s, n))
    fan("w_" + key + "_lamps", e, way(run)[0], G, a, rad=.0008, first=first, k=.006)


# 902-10, 902-12/1: tunnel and luggage compartment ------------------------------------------------------------------------------------------
def tunnel():
    a = A("harness_tunnel", "Wiring harness, tunnel", "911 612 001 30", "Fuse box, dash, tunnel, starter, engine compartment, tail lights")
    e, _ = bundle("tunnel", a, a=.008)
    join_box("w_tunnel_start", e, .009, .004, a, 4)
    for s, L in ((-.012, .030), (near("tunnel", at("speed", -.001)[0]), .026), (near("tunnel", at("lambda", -.001)[0]), .026), (near("tunnel", at("brakesw", -.001)[0]), .022)):
        wrap("tunnel", s, a, L)
    # covering of the thick part where it comes up into the engine compartment
    lib.tube("w_tunnel_cover", [tuple(p) for p in part("tunnel", way("tunnel")[2][-1] - .150, .034)], .0104, seg=20, fillet=0, mat="rubber_hose", asm=a)
    e, _ = bundle("tunnel.dash", a, a=.006, b=.012)[0], None
    join_box("w_dash_start", e, .0035, .012, a, 2, 2)
    fan_end = (at("tunnel.dash", -.012)[0], at("tunnel.dash", -.012)[1])
    plugs("w_rw_switch", ["switch_rear_window_blade1", "switch_rear_window_blade2"], fan_end, .0035, a, out=(0, -1, 0), first=2)
    gauge("oil", "tunnel.C", a, 1)
    gauge("speedo", "tunnel.D", a, 4, trim=.010)
    wrap("tunnel.dash", near("tunnel.dash", at("tunnel.C", 0)[0]), a, .020)
    # branches of the tunnel
    fan("w_speed", bundle("speed", a, a=.012, mat="wire_grey")[0], .002, [(at("speed", 0)[0], at("speed", 0)[1])], a, rad=.0016, first=7)
    l0 = bundle("lambda", a, a=.0185, mat="loom")
    p, d = plug("w_lambda_plug", (1.048, .2318, .2426), (0, -1, 0), (0, 0, 1), (.1105, .0205, .0165), a, ribs=9)
    e = l0[0]
    fan("w_lambda", e, .0028, [(V((1.048 + x, .2175, .2426)), (0, -1, 0)) for x in (-.012, 0, .012)], a, rad=.0010, k=.004)
    bundle("brakesw", a, a=near("brakesw", (1.0500, -.0300, .3010)), mat="wire_grey")
    e = at("brakesw", near("brakesw", (1.0500, -.0300, .3010)))
    for k, (y, z) in enumerate(((-.0308, .3262), (-.0282, .3292))):
        b = Blade(f"hb5_tongue{k}", tip=(0, 0, 1))
        p, d = recv(f"w_brakesw_recv{k}", b, a, over=.60, slim=.0006, out=(-1, 0, 0))
        line(f"w_brakesw_wire{k}", [V(e[0]) - Z * .003 + Y * (y + .0295) * .5, V((1.0505, y, .3080)), V((1.0506, y, .3200)), V((1.0520 + .0015 * k, y, z - .0002)), p + V(d) * (.0012 + .0045 * k) + Z * (.0062 * k), p - V(d) * .0010], .0008, a, COLS[1 + k])
    # engine compartment
    e = bundle("bay.L", a, b=.004)[1]
    wrap("bay.L", near("bay.L", at("bay.rel", 0)[0]), a, .024)
    p, d = plug("w_bay_plug", (2.6305, -.505, .638), (-1, 0, 0), (0, 1, 0), (.0560, .0290, .0400), a, ribs=5)
    b = bundle("bay.rel", a, b=.016)[1]
    G = []
    for i in (0, 1):                                                       # out of the rubber necks of the two round sockets
        q = Blade(f"relay_rear_socket{i}_neck", tip=X)
        u = q.c - Blade(f"relay_rear_socket{i}", tip=X).c
        u = V((u.x, u.y, 0)).normalized()
        G.append((q.c + u * .0118, u))
    fan("w_relays_rear", b, .004, G, a, rad=.0026, first=1, k=.012)
    G = []
    for i in range(3):
        c = Blade(f"fuse_block_rear_screw{i}0", tip=(0, 0, 1)).c
        G.append((c + V((.0014, -.0020, -.0062)), (0, 0, -1)))
    tap("w_fuse_rear", "bay.rel", G, a, first=0, lead=.012, s0=[.222, .233, .244])
    wrap("bay.rel", near("bay.rel", at("tail.L", 0)[0]), a, .020)
    bundle("tail.L", a, b=-.004)
    bundle("bay.R", a, b=-.004)
    e = bundle("starter.G", a, b=.016)[1]
    plugs("w_starter_50", ["st_blade50"], e, .003, a, rad=.0014, first=0, mat="plastic_black")
    return a


def fuses():
    """Feed of the fuses: single wires from the bundle behind the panel to the springs, the relay sockets and the battery side."""
    a = A("harness_luggage", "Wiring harness, luggage compartment", "911 612 002 14", "Fuse box, battery, fuel sender, dash switches, wipers", out=(0, 0, .5))
    e0, e1 = bundle("box", a)
    names = [f"fuse_block{b}_spring{k}" for b, m in ((8, 8), (10, 10), (3, 1)) for k in range(m)]      # the rail 813-40/6 feeds all three poles of the last block
    G = []
    for i, n in enumerate(names):
        b = Blade(n, tip=(0, -1, 0))
        G.append(recv(f"w_fuse_recv{i}", b, a, out=(0, 0, -1), over=.60, slim=.0002))
    end = at("box", 0)[0]
    first = [g for g, n in zip(G, names) if n in ("fuse_block8_spring0", "fuse_block8_spring1")]
    last = [g for g, n in zip(G, names) if n.startswith("fuse_block3") or n == "fuse_block10_spring9"]
    mid = [g for g in G if g not in first and g not in last]
    fan("w_fuse_a", e0, .0055, first, a, first=3, k=.008)
    fan("w_fuse_c", e1, .0045, last, a, first=1, k=.007)
    tap("w_fuse_b", "box", mid, a, lead=.010, k=.0060)
    assert end is not None
    # stubs to the four relay sockets over the bundle
    G = []
    for i in range(4):
        b = Blade(f"relay_socket{i}_neck", tip=(0, 0, -1))
        G.append((b.tip - b.ax * .003, b.ax))
    tap("w_relay_front", "box", G[:3], a, rad=.0024, lead=.016, k=.0045, mats=("loom",))
    # the window relay has a cable of its own with a flat connector in one of its wires (902-18/4, 5)
    c = A("harness_window_relay", "Wiring harness, window relay", "911 612 147 00", "Relay, fuse box", out=(0, -.3, -.3))
    tap("w_relay_window_front", "box", G[3:], c, rad=.0024, lead=.016, k=.0045, mats=("loom",))
    m = V((-.1720, -.4540, .6280))
    e0, e1 = (plug(f"w_relay_window_plug{k}", m + X * k * .0001, X * k, -Y, (.0165 - .0010 * (k > 0), .0130 - .0010 * (k > 0), .0138), c, "plastic_white", boot=None) for k in (1, -1))
    q = G[3][0] + V((0, -.0022, -.0030))
    line("w_relay_window_red", [q, q + V((.0040, -.0040, -.0040)), V((-.1440, -.4500, .6130)), V((-.1435, -.4540, .6230)), V(e0[0]) + V(e0[1]) * .0060, V(e0[0]) - V(e0[1]) * .0010], .0012, c, "wire_red")
    b, _ = at("box", near("box", V((-.2050, -.4400, .6060))))
    line("w_relay_window_red1", [V(e1[0]) - V(e1[1]) * .0010, V(e1[0]) + V(e1[1]) * .0060, V((-.2020, -.4540, .6200)), b + V((0, -.0045, .0020))], .0012, c, "wire_red")
    # trunk to the dash
    e = bundle("lugg", a, a=.008, b=.0)[0]
    join_box("w_lugg_start", e, .006, .020, a, 3, 5)
    for k in ("lugg.H", "steer", "lugg.T", "lugg.wip", "lugg.RW"):
        wrap("lugg", near("lugg", at(k, 0)[0]), a, .024)
    e = bundle("lugg.M", a, a=.006, b=-.002)
    join_box("w_lugg_battery", e[0], .0035, .026, a, 2, 1)
    bundle("lugg.H", a, b=-.003)
    gauge("fuel", "lugg.F", a, 2)
    gauge("tacho", "lugg.T", a, 5)
    e = bundle("lugg.RW", a, b=.012)[1]
    plugs("w_rw_switch_feed", ["switch_rear_window_blade0"], e, .003, a, out=(-.4, 0, 1), first=0)
    e = bundle("sw.bulb", a, mat="wire_grey")
    e = bundle("lugg.CL", a, b=.008)[1]
    plugs("w_lighter", ["cigar_lighter_blade0", "cigar_lighter_blade1"], e, .003, a, out=(-.3, 0, 1), first=0)
    bundle("lugg.ASH", a, b=-.009)
    e = bundle("lugg.GB", a, b=.010)[1]
    fan("w_glove", e, .0025, [((.6478, .5180, .7982), (0, 0, 1)), ((.6478, .5210, .7982), (0, 0, 1))], a, rad=.0009, first=4, k=.006)
    e = bundle("lugg.wip", a, b=.0005)[1]
    plugs("w_wiper_motor", blades("wmot_pin", 5), e, .003, a, rad=.0010, over=.62, slim=.0004, out=(0, -.3, 1), first=0, lead=.0030)
    e = bundle("lugg.int", a, b=.026)[1]
    plugs("w_interval", blades("interval_pin", 5), e, .003, a, rad=.0010, first=2, tip=(-1, 0, 0), over=.60, slim=.0004)
    bundle("wpump", a, b=.018)
    e = at("wpump", -.018)
    p, d = plug("w_washer_pump", (V(Blade("washer_pump_term0", tip=(0, 0, 1)).c) + V(Blade("washer_pump_term1", tip=(0, 0, 1)).c)) / 2, (0, 0, 1), (0, 1, 0), (.0100, .0210, .0140), a)
    fan("w_washer", e, .003, [(p + Y * .0035 * s, d, [V((-.6216, p.y + .0035 * s, p.z + .0300))]) for s in (-1, 1)], a, rad=.0010, first=0, k=.004)      # between the motor and the spare tyre
    return a


def fog():
    a = A("harness_fog", "Cables, fog headlamps", "911 612 027 03", "Fog lamp switch, fuse box, left and right fog headlamp", out=(-.2, 0, .3))
    e0, e1 = bundle("fog", a, a=.006, b=.010)
    join_box("w_fog_start", e0, .003, .030, a, 2, 2)
    plugs("w_fog_switch", blades("switch_fog_blade", 3), e1, .003, a, out=(-.4, 0, 1), first=2)
    e = bundle("fog.front", a, a=.006, b=-.004)[0]
    join_box("w_fog_front_start", e, .003, .040, a, 2, 0)
    bundle("fog.R", a, b=-.004)
    wrap("fog.front", near("fog.front", at("fog.R", 0)[0]), a, .022)
    # ground cable 911 612 027 01: from the lamp's bolt into the harness
    T.nut("w_fog_ground_nut", (-.8080, -.5180, .3622), Z, .0170, a, h=.0050, bore=.0050)
    p, d = eyelet("w_fog_ground_eye", (-.8080, -.5180, .3611), Z, (.8, .6, 0), a, bore=.0052, R=.0085, L=.0190, r=.0022)
    line("w_fog_ground", [p - V(d) * .003, p + V(d) * .010, V((-.772, -.482, .352)), V((-.757, -.487, .334)), V((-.744, -.4955, .3295))], .0020, a, "wire_brown")
    # ground cable of the switch 901 612 064 00, on the sheet of the dash
    q = V((.6608, .1360, .7660))
    T.bolt("w_switch_ground_screw", q - X * .0011, (-1, 0, 0), .0080, a, h=.0026, washer=.0050, shank=.0019, L=.0085, wt=.0010)
    p, d = eyelet("w_switch_ground_eye", q - X * .0002, (-1, 0, 0), (0, .9, -.3), a, bore=.0021, R=.0045, L=.0130, r=.0018)
    b = Blade("switch_fog_blade0", tip=(-1, 0, 0))
    r = V(b.tip) - b.ax * .0015 - Z * .0040
    line("w_switch_ground", [p - V(d) * .002, p + V(d) * .006, V((.6500, .1545, .7615)), V((.6420, .1610, .7650)), V((.6372, .1675, .7735)), r - Z * .005, r], .0013, a, "wire_brown")
    return a


def front():
    a = A("harness_front", "Wiring harness, fuse box, headlamps and horns", "911 612 003 01", "Left and right headlamp, turn signals, both horns", out=(-.4, 0, .3))
    e = bundle("front", a, a=.008)[0]
    join_box("w_front_start", e, .006, .002, a, 4, 1)
    wrap("front", near("front", at("front.JL", 0)[0]), a, .026)
    wrap("front", -.012, a, .024)
    bundle("front.JL", a, b=-.004)
    bundle("front.JR", a, b=-.004)
    e = bundle("front.L", a, b=.014)[1]
    plugs("w_horn_L", ["horn_termL0", "horn_termL1"], e, .0035, a, first=1, mat="plastic_black")
    e = bundle("front.LH", a, b=.014)[1]
    plugs("w_horn_H", ["horn_termH0", "horn_termH1"], e, .003, a, first=1, mat="plastic_black")
    return a


def turn(sd, s, nm):
    a = A("harness_turn_" + sd, "Cable, front turn signal, " + nm, "911 612 177 01", "Fog lamp harness, turn signal and side marker", out=(-.4, s * .2, .1))
    e = bundle("turn." + sd, a, b=-.0030)[1]
    n = V((.70, -s * .715, 0))
    g, u = V((-.7773, s * .6630, .4650)), V((.715, s * .70, 0)).normalized()
    G = [(g - n * .0046 + u * .0018 * k, n) for k in (-1, 1)]
    fan(f"w_turn_{sd}", e, .003, G, a, rad=.0009, first=1, k=.003, lead=.001)
    return a


# 902-12/4, 5: dash ----------------------------------------------------------------------------------------------------------------------------
def steering():
    a = A("harness_steering", "Wiring harness, steering lock", "911 612 011 32", "Ignition switch, turn signal and wiper switches", out=(-.2, 0, .2))
    bundle("steer", a, b=-.004)
    bundle("steer.W", a, b=-.004)
    e = bundle("steer.B", a, b=.016)[1]
    G = []
    n = V((-.95, 0, -.32)).normalized()
    for i in range(5):
        c = Blade(f"starter_switch_pole{i}", tip=(-1, 0, 0)).c
        lib.lathe(f"w_ignition_cap{i}", [(.0023, .0002), (.0034, .0002), (.0034, .0048), (.0028, .0056), (0, .0056), (0, .0046), (.0023, .0046)], origin=tuple(c), axis=tuple(n), seg=20, closed=True, mat="sleeve_grey", asm=a)
        u = V((.2, .25 * (c.y + .425) / .009, 1))
        u = (u - n * u.dot(n)).normalized()
        G.append((c + n * .0034 + u * .0030, u, [c + n * .0125 + Z * .0230, c + n * .0110 + Z * .0110]) if i == 2 else (c + n * .0034 + u * .0030, u))
    fan("w_ignition", e, .0035, G, a, first=0, k=.004)
    e = bundle("steer.K", a, b=.012, mat="wire_grey")[1]
    plugs("w_key", ["key_contact_pin0", "key_contact_pin1"], e, .002, a, rad=.0009, first=1, tip=(0, -1, 0), slim=.0003, out=(0, 0, -1))
    wrap("steer", near("steer", at("steer.B", 0)[0]), a, .020)
    b = A("harness_light_switch", "Cable, light switch", "911 612 010 03", "Steering lock harness, light switch", out=(-.2, 0, .2))
    e = bundle("steer.A", b, b=.006)[1]
    plugs("w_light_switch", blades("switch_light_blade", 5), e, .0035, b, tip=(-1, 0, 0), out=(-.3, 0, 1), first=0, over=.55)
    c = A("harness_hazard", "Cable, hazard flasher switch", "911 612 014 30", "Light switch harness, hazard switch", out=(-.2, 0, .2))
    e = bundle("hazard", c, b=.008)[1]
    plugs("w_hazard", blades("hazard_blade", 4), e, .003, c, tip=(-1, 0, 0), out=(-.3, 0, 1), first=3, over=.55)


def instruments():
    a = A("harness_instruments", "Wiring harness, instrument illumination", "911 612 047 00", "Lamps of the five instruments", out=(-.2, 0, .3))
    e = bundle("illum", a, b=.012)[1]
    n = V((-.97, 0, -.22)).normalized()
    G = [(top(f"clock_socket{k}", n) + Y * .0015 * s, n) for k in range(3) for s in (-1, 1)]
    fan("w_clock_lamps", e, .0035, G, a, rad=.0008, first=0, k=.006)
    plugs("w_clock", blades("clock_pin", 3), e, .0035, a, rad=.0009, first=3, tip=(-1, 0, 0), over=.62)
    for k, g, t in (("illum.F", "fuel", .012), ("illum.O", "oil", .009), ("illum.T", "tacho", .009), ("illum.S", "speedo", .009)):
        lamps_of(g, k, a, trim=t)
        wrap("illum", near("illum", at(k, 0)[0]), a, .016, name=f"w_illum_tape_{g}")
    b = A("ground_cable_ashtray", "Ground cable, ashtray light", "911 612 083 00", out=(-.1, 0, .2))
    p = V((.6664, .0490, .6920))
    T.nut("w_ash_nut", p + Z * .0011, Z, .0070, b, h=.0020, bore=.0020)
    q, d = eyelet("w_ash_eye", p, Z, (.03, -1, 0), b, bore=.0021, R=.0045, L=.0130, r=.0017)
    line("w_ash_ground", [q - V(d) * .002, V((.6685, .0300, .6980)), V((.6668, .0280, .7040)), V((.6600, .0270, .7058)), V((.6500, .0265, .7060)), V((.6400, .0270, .7058)), V((.6338, .0280, .7030)), V((.6315, .0288, .6990)), V((.6300, .0290, .6955))], .0012, b, "wire_brown")


# 902-14 ... 902-19: roof, mirrors, windows, washers, brakes, fuel pump -----------------------------------------------------------------------
def windows():
    a = A("harness_windows", "Wiring harness, window lifters", "911 612 167 00", "Fuse box, window relay, both doors", out=(0, 0, .4))
    e = bundle("window", a, a=.006, b=.013)[0]
    join_box("w_window_start", e, .003, .044, a, 2, 0)
    bundle("window.R", a, b=.013)
    wrap("window", near("window", at("window.R", 0)[0]), a, .022)
    for sd, s, nm in SIDES:
        d = A("harness_door_" + sd, f"Wiring harness, {'driver' if s < 0 else 'passenger'}'s door", "911 612 104 0" + ("1" if s < 0 else "2"), "Plug in the footwell, window switch" + ("es" if s < 0 else ""), out=(0, s * .4, .1))
        run = "window" if s < 0 else "window.R"
        pair_round(f"w_door_plug_{sd}", at(run, -.0125)[0], at("door.win." + sd, .0125)[0], .0095, .030, a, d)
        e = bundle("door.win." + sd, d, a=.013, b=.016)[1]
        plugs("w_window_switch_" + sd, blades("ws_blade_" + ("L0" if s < 0 else "R"), 4), e, .003, d, tip=(0, s, 0), over=.60, slim=.0006, out=(-1, 0, 0), first=0)
        if s < 0:
            e = bundle("door.sw2.L", d, b=.012)[1]
            plugs("w_window_switch_2", blades("ws_blade_L1", 4), e, .0025, d, tip=(0, s, 0), over=.60, slim=.0006, out=(-1, 0, 0), first=2)
            wrap("door.win.L", near("door.win.L", at("door.sw2.L", 0)[0]), d, .018)
        m = A("harness_window_motor_" + sd, "Cable, switch to window motor, " + nm, "911 612 048 00", out=(0, s * .4, -.1))
        bundle("door.mot." + sd, m, b=-.004)
        bundle("door.mot2." + sd, m, b=-.004)
        c = A("door_contact_wire_" + sd, "Wire, door contact, " + nm, "part of the interior light harness", out=(0, s * .2, .1))
        e = bundle("door.ct." + sd, c, mat="wire_brown", a=.010)[0]
        p, q = cap("w_door_contact_" + sd, (.4545, s * .7120, .6070), (-1, 0, 0), .0036, .0100, c, tail=.0015)
        fan(f"w_door_contact_{sd}", e, .0015, [(p, q)], c, rad=.0013, first=4, k=.004)


def mirrors():
    a = A("harness_mirrors", "Wiring harness, outside mirrors", "911 612 164 03", "Fuse box, mirror switch, both doors", out=(0, 0, .4))
    e = bundle("mirror", a, a=.006, b=.013)[0]
    join_box("w_mirror_start", e, .004, .050, a, 2, 4)
    bundle("mirror.L", a, b=.013)
    wrap("mirror", near("mirror", at("mirror.L", 0)[0]), a, .024)
    e = bundle("mirror.sw", a, b=.014)[1]
    plugs("w_mirror_side", ["mirror_side_blade-1", "mirror_side_blade+0", "mirror_side_blade+1"], e, .0025, a, rad=.0009, first=0, over=.62, slim=.0008)
    for sd, s, nm in SIDES:
        d = A("harness_mirror_" + sd, f"Wiring harness, mirror, {nm} door", "911 612 16" + ("5" if s < 0 else "6") + " 01", "Plug in the footwell, mirror" + (", mirror switch" if s < 0 else ""), out=(0, s * .4, .2))
        pair_round(f"w_mirror_plug_{sd}", at("mirror.L" if s < 0 else "mirror", -.0125)[0], at("door.mir." + sd, .0125)[0], .0090, .025 + .003, a, d)
        # before the mirror: round connector of its own cable in a ring of foam (902-15/5, 6)
        r, _, l = way("door.mir." + sd)
        sc, h = .308, .0150
        bundle("door.mir." + sd, d, a=.012, b=l[-1] - sc + h - .0025)
        k = Asm("mirror_cable_" + sd, "Cable of the outside mirror, " + nm, "electrics", info={"Goes to": "motor and heating of the mirror"}, out=(0, s * .5, .3))
        c0, t0 = at("door.mir." + sd, sc - h + .0010)
        c1, t1 = at("door.mir." + sd, sc + h - .0010)
        pair_round("w_mirror_joint_" + sd, c0, c1, .0082, 2 * h - .0020 + .0020, d, k)
        lib.tube("w_mirror_cable_" + sd, [tuple(p) for p in part("door.mir." + sd, sc + h - .0025, -.002)], r * .8, seg=12, fillet=0, mat="wire_black", asm=k)
        m, t = (c0 + c1) / 2, (c1 - c0).normalized()
        u = t.orthogonal().normalized()
        w = [math.radians(x) for x in np.linspace(32, 328, 40)]
        F(m, u, t.cross(u), t).pl("w_mirror_seal_" + sd, [(.0126 * math.cos(x), .0126 * math.sin(x)) for x in w] + [(.0091 * math.cos(x), .0091 * math.sin(x)) for x in w[::-1]], -.0050, .0050, mat="foam", asm=k, bevel=.0006)
        if s < 0:
            bundle("door.ms.L", d, b=-.004)
            wrap("door.mir.L", near("door.mir.L", at("door.ms.L", 0)[0]), d, .020)


def roof():
    a = A("harness_sunroof", "Wiring harness, sunroof", "911 612 034 00", "Fuse box, switch, motor in the roof", out=(0, 0, .6))
    e = bundle("sunroof", a, a=.006)[0]
    join_box("w_sunroof_start", e, .003, .056, a, 2, 6)
    e = bundle("roof.sw", a, b=.014)[1]
    plugs("w_sunroof_switch", ["sunroof_switch_blade-1", "sunroof_switch_blade+0", "sunroof_switch_blade+1"], e, .0025, a, rad=.0009, first=2, over=.62, slim=.0008)
    wrap("sunroof", near("sunroof", at("roof.sw", 0)[0]), a, .018)
    e = bundle("roof", a, b=.010)[1]
    fan("w_sunroof_motor", e, .0018, [((1.7940, .2815, 1.2679), (0, 1, 0)), ((1.8010, .2815, 1.2669), (0, 1, 0))], a, rad=.0011, first=0, k=.006)
    # fuse holder in the line at the foot of the windscreen post
    p, t = at("sunroof", -.045)
    lib.lathe("w_sunroof_fuse", [(0, -.0190), (.0034, -.0190), (.0052, -.0150), (.0062, -.0140), (.0062, -.0020), (.0068, -.0016), (.0068, .0030), (.0060, .0034), (.0060, .0130), (.0050, .0150), (.0034, .0190), (0, .0190)], origin=tuple(p), axis=tuple(t), seg=28, mat="plastic_black", asm=a)
    b = A("harness_interior_lights", "Wiring harness, interior lights", "901 612 035 20", "Left and right interior light", out=(0, 0, .6))
    for sd, s, _ in SIDES:
        e = bundle("int." + sd, b, b=.012, mat="wire_grey")[1]
        G = [((1.5701 + .0340 * k, s * .4927, 1.2138), (0, s * .30, .9)) for k in (0, 1)]
        fan("w_interior_" + sd, e, .0014, G, b, rad=.0008, first=0, k=.004)


def rear_window():
    a = A("harness_rear_window", "Wiring harness, heated rear window", "911 612 032 01", "Four terminals of the pane, two-pole connector", out=(0, 0, .5))
    for k in ("L0", "L1", "R0", "R1"):
        e = bundle("rw." + k, a, a=.012, mat="wire_black")[0]
        plugs("w_rw_" + k, ["rw_blade_" + k], e, .0009, a, rad=.0009, first=1, mat="plastic_black", over=.6, slim=.0006)
    bundle("rw.R", a)
    e = bundle("rw", a)[1]
    b = A("harness_rear_window_relay", "Wiring harness, rear window relay", "911 612 054 00", "Two-pole connector, relay, fuse box in the engine compartment", out=(0, 0, .4))
    e1 = bundle("rw.rel", b, b=.010)
    pair("w_rw_connector", at("rw", -.0055)[0], at("rw.rel", .0055)[0], (0, 0, 1), (.0190, .0110, .0460), a, b)     # long enough to take in the ends of both cables
    c = Blade("relay_window_case", tip=(0, 0, -1)).c
    p, d = plug("w_relay_window_socket", (c.x, c.y, .6643), (0, 0, -1), (.95, .32, 0), (.0225, .0225, .0085), b, seam=False)
    n = V((.95, .32, 0))
    fan("w_relay_window", e1[1], .0022, [(p + n * .004 * k, d) for k in (-1, 0, 1)], b, rad=.0009, first=0, k=.005)
    e = bundle("rw.fuse", b, b=.012)[1]
    G = []
    for i in range(3):
        q = Blade(f"fuse_block_rear_screw{i}1", tip=(0, 0, 1)).c
        G.append((q + V((.32, -.95, 0)) * .0022 + Z * .0060, (0, 0, 1)))
    fan("w_rw_fuses", e, .0016, G, b, rad=.0009, first=0, k=.004)


def washers_brakes():
    a = A("harness_headlamp_washer", "Wiring harness, headlamp washer", "911 612 076 01", "Fuse box, switch, relay at the right front", out=(-.2, 0, .4))
    e = bundle("headwash.D", a, a=.006, b=.014)
    join_box("w_hw_start", e[0], .003, .060, a, 2, 3)
    plugs("w_hw_switch", ["hw_blade-1", "hw_blade+0", "hw_blade+1"], e[1], .003, a, rad=.0009, first=0, over=.62, slim=.0008, tip=(-1, 0, 0))
    e = bundle("hw", a, a=.004, b=-.004)[0]
    join_box("w_hw_relay_start", e, .003, .052, a, 2, 6)
    b = A("harness_headlamp_washer_pump", "Cable, headlamp washer pump", "911 612 179 01", "Harness at the left front, pump", out=(-.2, -.2, .3))
    bundle("hw.pump", b, b=-.003)
    wrap("hw", near("hw", at("hw.pump", 0)[0]), a, .020)
    c = A("harness_brake_warning", "Wiring harness, brake warning", "911 612 041 10", "Brake pressure switches, relay, warning lamp", out=(-.1, 0, .4))
    bundle("brake", c, a=-.003, b=-.004)
    bundle("brake.1", c, b=-.002)
    wrap("brake", near("brake", at("brake.1", -.001)[0]), c, .018)
    bundle("brake.lamp", c, b=.0015)
    # cable of the fluid level contact: insulated socket on the terminal of the reservoir's lid, down behind the reservoir into the harness of the brake warning [way: E]
    f = A("harness_brake_fluid", "Cable, brake fluid level", "911 612 170 01", "Reservoir terminal, brake warning harness", out=(-.1, .1, .5))
    p = V((.0990, -.2880, .7760))                                   # root of the stud
    lib.lathe("w_brakefluid_sleeve", [(.0025, .0012), (.0040, .0012), (.0044, .0020), (.0044, .0120), (.0030, .0165), (.0018, .0185), (0, .0185), (0, .0080), (.0025, .0080)], origin=p, axis=(-1, 0, 0), seg=24, mat="plastic_black", asm=f)
    bundle("brake.fluid", f, b=.001)
    wrap("brake", near("brake", at("brake.fluid", -.001)[0]), f, .016, name="w_brakefluid_tape")
    d = A("harness_fuel_pump", "Cable, fuel pump", "911 612 072 14", "Fuse box, fuel pump", out=(0, .1, -.3))
    e = bundle("pump", d, b=.012)[1]
    G = []
    for k, x in enumerate((.0965, .1375)):
        o = V((x, .1735, .2630))
        w = V((-.45 if k == 0 else .45, 0, 1)).normalized()
        w = V((.30 if k == 0 else -.30, 0, 1)).normalized()
        q, u = eyelet(f"w_pump_eye{k}", o, Y, w, d, bore=.0026, R=.0052, L=.0140, r=.0018)
        T.nut(f"w_pump_nut{k}", o + Y * .0011, Y, .0070, d, h=.0018, bore=.0025)
        G.append((q, u))
    fan("w_pump", e, .0025, G, d, rad=.0014, first=0, k=.008)


def cruise_control():
    a = A("harness_cruise", "Wiring harness, cruise control", "911 612 157 07", "Control unit, lever, cut-off switch", out=(0, 0, .4))
    bundle("cc.box", a, a=-.004)
    e = bundle("cc.sw", a, b=.014)[1]
    plugs("w_cutoff", blades("cutoff_pin", 3), e, .002, a, rad=.0009, first=0, tip=(0, 1, 0), over=.62, slim=.0008, out=(0, 0, 1))
    bundle("cc.lever", a, b=-.004)
    wrap("cc.box", -.012, a, .024)
    p0, p1 = at("cc.lever", -.060)[0], at("cc.lever", -.031)[0]
    pair("w_cruise_plug", p0, p1, (0, 0, 1), (.0150, .0100, .0290), a, mat="plastic_black", mat1="plastic_white")
    b = A("harness_cruise_rear", "Wiring harness, cruise control, rear", "911 612 158 01", "Control unit, servo in the engine compartment", out=(0, 0, .3))
    bundle("cc.rear", b)
    bundle("cc.servo", b, b=.010)
    p, d = at("cc.servo", -.001)
    lib.lathe("w_servo_plug", [(0, .0100), (.0076, .0100), (.0076, .0004), (.0098, .0004), (.0098, .0080), (.0088, .0086), (.0084, .0150), (.0048, .0200), (.0036, .0235), (0, .0235)], origin=(2.3050, -.4945, .7882), axis=(0, 0, 1), seg=32, mat="plastic_black", asm=b)


def boot_lamp():
    a = A("harness_boot_lamp", "Wiring harness, luggage compartment light", "911 612 044 21", "Lamp, contact at the lid, loose plug at the cowl", out=(0, .1, .5))
    e0, e1 = bundle("lampF", a, a=-.001, b=.010, mat="wire_grey")
    d = V(e1[1])
    pair("w_boot_lamp_plug", e1[0] - d * .002, e1[0] + d * .024, (0, 0, 1), (.0190, .0105, .0290), a)
    # contact switch: thread through the gutter, plunger to the frame of the lid
    c = Asm("boot_contact", "Contact switch, luggage compartment light", "electrics", parent=a, info={"Pressed": "with the lid shut the light is off"}, out=(0, 0, .2))
    o = V((.385, .557, .8295))
    lib.lathe("boot_contact_body", [(0, -.0210), (.0026, -.0210), (.0026, -.0170), (.0040, -.0165), (.0040, .0008), (.0062, .0008), (.0062, .0030), (.0040, .0036), (.0040, .0100), (.0024, .0104), (0, .0104)], origin=tuple(o), axis=(0, 0, 1), seg=28, mat="zinc", asm=c)
    lib.ring("boot_contact_pass", tuple(o - Z * .0060), tuple(o + Z * .0060), .0041, .0036, seg=28, mat="zinc", asm=c, bevel=0)
    lib.cyl("boot_contact_plunger", tuple(o + Z * .0095), tuple(o + Z * .0312), .0021, seg=20, edge=.0008, mat="plastic_white", asm=c)
    T.nut("boot_contact_nut", o - Z * .0010, (0, 0, -1), .0110, c, h=.0028, bore=.0041)
    bundle("lampF.c", a, a=-.002, mat="wire_brown")
    wrap("lampF", near("lampF", at("lampF.c", -.001)[0]), a, .016)
    return a


def ground_straps():
    """Braided straps: both hinges of the bonnet, sender of the fuel tank. The braid at the hinge hangs in a loop: with the bonnet open its ends are 175 mm apart."""
    for sd, s, nm in SIDES:
        a = Asm("bonnet_ground_" + sd, f"Ground strap, bonnet, {nm}", "electrics", info={"Part number": "901 612 107 00", "Braid": "20 x 3", "Joins": "bonnet hinge and body"}, out=(0, -s * .3, .2))
        sc, bt = (.3610, s * .5285, .8551), (.3498, s * .5423, .8085)
        L = strap("bg_" + sd, (sc, (0, 0, -1), (0, s, 0), .0042, .0082, .0087), (bt, (0, -s, 0), (0, 0, -1), .0042, .0082),
                  [((.3600, s * .5352, .8200), (0, -s, 0)), ((.3580, s * .5352, .8000), (0, -s, 0)), ((.3545, s * .5353, .7620), (0, -s, 0)), ((.3535, s * .5360, .7535), (0, -s, -.7)), ((.3525, s * .5389, .7497), (0, 0, 1)),
                   ((.3515, s * .5418, .7535), (0, s, -.7)), ((.3500, s * .5425, .7640), (0, s, 0))], .020, .0030, a)
        print(f"[harness] bonnet strap {sd}: braid {L * 1000:.0f} mm")
    a = Asm("tank_ground", "Ground strap, fuel tank", "electrics", info={"Part number": "901 612 303 20", "Joins": "fuel sender and booster bracket"}, out=(0, 0, .5))
    p = V((-.05107, -.15167, .4660))
    n = V((-.2149, 0, .9766))
    strap("tg", (p, Z, (.70, -.71, 0), .0027, .0052), (V((.05794, -.2535, .45533)) - n * .0003, n, (-.94, .34, 0), .0042, .0080),
          [((-.0250, -.1780, .4670), (0, 0, 1)), ((.0050, -.2100, .4690), (0, 0, 1)), ((.0220, -.2320, .4600), (-.35, 0, .94))], .012, .0020, a)
    T.nut("tg_nut", p + Z * .0005, Z, .0080, a, mat="zinc_yellow", h=.0030, bore=.0025)


def grommets():
    """Rubber parts where the harnesses go through sheets."""
    a = Asm("harness_grommets_front", "Grommets, front harnesses", "electrics", info={"Material": "rubber"}, out=(0, 0, .3))
    n = V((.565, 0, -.825))
    gland("w_g_slope0", (.478, -.425, .592), n, .0145, a, runs=("tunnel", "starter", "lugg", "mirror", "window", "sunroof", "headwash.D", "tunnel.dash", "fog"))
    gland("w_g_slope1", (.478, -.395, .592), n, .0100, a, runs=("starter", "starter.G", "tunnel"))
    gland("w_g_slope2", (.5000, -.3640, .6078), n, .0080, a, runs=("cc.rear", "cc.box"))
    gland("w_g_c1", (.481, -.0915, .2550), (0, .989, -.148), .0165, a, runs=("tunnel", "cc.rear"), wide=.030)
    gland("w_g_c2", (.4557, -.0935, .2410), (0, .989, -.148), .0085, a, runs=("starter",), wide=.020)
    gland("w_g_b1", (2.285, -.100, .6192), (0, -.092, .996), .0165, a, runs=("tunnel", "cc.rear", "ac.clutch"), wide=.030)
    gland("w_g_b2", (2.285, -.100, .664), Z, .0165, a, runs=("tunnel", "cc.rear", "ac.clutch"), wide=.030)
    gland("w_g_G1", (.6145, -.455, .752), X, .0195, a, runs=("lugg", "fog", "tunnel.dash"))
    gland("w_g_G2", (.6145, -.505, .752), X, .0195, a, runs=("mirror", "window", "sunroof", "headwash.D"))
    gland("w_g_wiper", (.6128, -.0800, .8385), X, .0050, a, runs=("lugg.wip",), wide=.02, up=.0036, low=.0036)
    for sd, s, _ in SIDES:                                                  # leads of the fog lamps through the apron
        through("w_g_foglead_" + sd, (-.7645, s * .4965, .3185), (.93, 0, .36), .0075, .0045, a, .0110, .0045, .0045)
    gland("w_g_nose_L", (-.414, -.489, .592), (0, -1, 0), .0100, a, runs=("front.JL",), wide=.03)
    gland("w_g_nose_R", (-.47, .489, .575), (0, 1, 0), .0120, a, runs=("front",), wide=.03)
    for sd, s, _ in SIDES:
        fr = ("fog.front", "turn.L") if s < 0 else ("fog.R", "turn.R")
        gland("w_g_fog_" + sd, (-.6651, s * .466, .466), (-.977, s * .213, 0), .0080, a, runs=fr[:1], wide=.02)      # nose panel
        gland("w_g_turn_" + sd, (-.7773, s * .663, .465), (-.70, s * .715, 0), .0070, a, runs=("turn." + sd,), wide=.02)
        gland("w_g_J1_" + sd, (.513, s * .6547, .680), (0, s, 0), .0090, a, runs=("door.win." + sd,), wide=.02)
        gland("w_g_D1_" + sd, (.5224, s * .728, .655), (-1, 0, 0), .0090, a, runs=("door.win." + sd,), wide=.02)
        gland("w_g_J2_" + sd, (.520, s * .6453, .815), (0, s, 0), .0090, a, runs=("door.mir." + sd,), wide=.02)
        gland("w_g_D2_" + sd, (.5226, s * .715, .800), (-1, 0, 0), .0090, a, runs=("door.mir." + sd,), wide=.02)
        gland("w_g_contact_" + sd, (.487, s * .637, .690), X, .0045, a, runs=("door.ct." + sd,), wide=.015, up=.0035, low=.0035)
    gland("w_g_fogwall_L", (-.6416, -.4598, .4875), (-.842, -.540, 0), .0085, a, runs=("fog.front",), wide=.02)
    gland("w_g_fogwall_R", (-.6424, .4598, .4750), (-.842, .540, 0), .0085, a, runs=("fog.R",), wide=.02)      # front wall of the luggage compartment
    gland("w_g_washer_pump", (-.523, -.489, .590), (0, -1, 0), .0070, a, runs=("hw.pump",), wide=.02)
    gland("w_g_pump", (.118, .200, .3705), (0, 0, -1), .0070, a, runs=("pump",), wide=.02)
    gland("w_g_lambda1", (1.048, .1422, .232), (0, .982, .189), .0065, a, runs=("lambda",), wide=.02)
    gland("w_g_lambda0", (1.045, .0930, .2262), (0, .955, .295), .0065, a, runs=("lambda",), wide=.02)
    gland("w_g_brakesw", (1.050, -.030, .2968), Z, .0040, a, runs=("brakesw",), wide=.015, up=.0034, low=.0034)
    gland("w_g_boot_lamp", (.398, .485, .8715), Z, .0050, a, runs=("lampF",), wide=.02, up=.0040, low=.0040)
    gland("w_g_boot_contact", (.392, .5455, .785), Y, .0045, a, runs=("lampF.c",), wide=.02, up=.0040, low=.0040)
    gland("w_g_shelf", (2.4725, -.5140, .9206), Z, .0075, a, runs=("rw", "rw.R"), wide=.02, up=.0036, low=.0045)
    gland("w_g_boot_dash", (.6135, .4882, .8137), X, .0050, a, runs=("lampF",), wide=.02, up=.0040, low=.0040)
    p, d = at("roof", near("roof", (.6680, -.6230, .8550)))                # out of the end of the dash panel, up the windscreen post
    lib.ring("w_g_roof_pass", p - d * .0055, p + d * .0055, .0030, .0021, seg=24, mat="rubber", asm=a, bevel=0)


def ties():
    a = Asm("harness_ties", "Tie-wraps", "electrics", info={"Quantity": "8"}, out=(0, 0, .3))
    for i, (runs, s) in enumerate(((("starter", "starter.G"), 3.320), (("cc.rear", "tunnel", "ac.clutch"), 1.204), (("cc.rear", "tunnel", "ac.clutch"), 1.696), (("cc.rear", "tunnel", "ac.clutch"), 2.512), (("bay.L", "cc.rear"), .238),
                                   (("mirror", "window", "sunroof", "headwash.D"), 1.036), (("front", "fog.front"), .220), (("fog", "mirror", "window", "sunroof", "headwash.D", "tunnel.dash"), .482))):
        tie(f"w_tie{i}", [(r, s) for r in runs], a, up=(0, 0, 1))


def starter():
    a = A("cable_starter", "Cable, battery to starter", "911 612 022 28", "Battery plus, tunnel, starter terminal 30", out=(0, 0, .4), Diameter="11 mm")
    e = bundle("starter", a, a=-.004, b=.014, mat="wire_black")[1]
    q, d = eyelet("w_starter_eye", (2.1800, .19025, .5146), (-1, 0, .05), V(e[0]) - V((2.1800, .19025, .5146)), a, bore=.0041, R=.0080, L=.0200, r=.0040, mat="copper")
    fan("w_starter_end", e, .0055, [(q, d)], a, rad=.0046, first=1, k=.004)


def build():
    starter()
    tunnel()
    fuses()
    fog()
    front()
    for q in SIDES:
        turn(*q)
    steering()
    instruments()
    windows()
    mirrors()
    roof()
    rear_window()
    washers_brakes()
    cruise_control()
    boot_lamp()
    ground_straps()
    from . import harness_rear
    harness_rear.build()
    grommets()
    ties()
