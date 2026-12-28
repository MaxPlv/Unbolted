"""Porsche 911 SC (1983, USA): electrics of the air conditioning, catalogue 813-40, option M 559.

The picture gives the shape of every harness, its plugs and the number of its loose ends. Where the harnesses lie in the car, which contact each end belongs to and the
places of relay 10, sleeve 9, grommet 13 and of the bullet connectors are not shown anywhere: estimates [E], chosen so that the lengths and the order of the branches agree
with the picture. Sources for the function: fuse 25 A in the front panel, relay in the panel for the front blower, second relay in the luggage compartment ahead of the
bulkhead, clutch and front blower switched together by the thermostat [forum reports, see research/porsche911_audit.md].
The switches 15 and 16 stand in console.py, fuse box 4 with its rail 6 and screws 7 and relay 3 in fuse_box.py; the ways of the harnesses in harness_ways.py ("ac.*").
"""
import math
import numpy as np
from mathutils import Vector
from carkit import lib
from carkit.lib import Asm
from . import fuse_box as B
from . import kit as T
from . import spec as C
from .ac_condensers import CB_PLUG
from .elec_kit import block, eyelet, inset, rings, spade
from .harness import A, X, Y, Z
from .harness_kit import *                                                                                  # noqa: F401,F403
from .harness_kit import F, V

P3 = [.2590 + .0025 + (.0420 - .0050) / 3 * (i + .5) for i in range(3)]          # poles of the triple fuse box along the panel


def sleeve(name, run, a, s0=0., s1=0., r=None, mat="loom", seg=14):
    """A stretch of a run as a tube of its own: from s0 to s1 along it (s1 from its end when not positive)."""
    L = way(run)[2][-1]
    s1 = s1 if s1 > 0 else L + s1
    r = r or way(run)[0]
    USED[run] = max(r, USED.get(run, 0))
    P = [V(p) for p in part(run, s0, L - s1)]
    lib.tube(name, [tuple(p) for p in P], r, seg=seg if r > .003 else 10, fillet=0, mat=mat, asm=a)
    return (P[0], (P[0] - P[1]).normalized()), (P[-1], (P[-1] - P[-2]).normalized())


def bullet(name, m, d, a0, a1, R=.0036, L=.0360):
    """Bullet connector in two rubber sleeves pushed over each other. Returns the entry of both wires."""
    m, d = V(m), V(d).normalized()
    lib.lathe(name + "_socket", [(0, 0), (R, 0), (R, L * .30), (R - .0008, L * .34), (R - .0010, L * .44), (.0017, L * .50), (0, L * .50)], origin=tuple(m), axis=tuple(-d), seg=28, mat="rubber", asm=a0)
    lib.lathe(name + "_pin", [(0, .0002), (R - .0005, .0002), (R - .0005, L * .30), (R - .0012, L * .34), (R - .0013, L * .44), (.0017, L * .50), (0, L * .50)], origin=tuple(m), axis=tuple(d), seg=28, mat="rubber", asm=a1)
    return (m - d * (L * .5 - .001), -d), (m + d * (L * .5 - .001), d)


def clamp_end(name, P, a, mat, pole, rad=.0011, back=.0060):
    """A loose end: through the hole of the panel under the triple block and into the lower clamp of a pole."""
    u = P3[pole]
    line(name, P + [B.FR(u, .0055, -back), B.FR(u, .0055, .0020), B.FR(u, .0065, .0072), B.FR(u, .0100, .0112), B.FR(u, .0145, .0118)], rad, a, mat, h=.0012)


def front():
    """1: from relay 3 in the fuse panel to the blower of the front condenser; 2 tie-wrap."""
    a = A("ac_harness_front", "Wiring harness, A/C condenser blower", "911 612 080 01", "Relay, triple fuse box, condenser blower, ground", out=(-.2, .3, .5))
    neck = Blade("relay_socket4_neck", tip=(-.8, 0, -.6))
    p = neck.tip
    e = bundle("ac.front", a, a=-.004, b=.006)[1]
    f = bundle("ac.thin", a, a=-.002)[1]
    # flat two-pole plug on the lead of the blower
    q, d = CB_PLUG
    m, md = plug("w_ac_front_plug", V(q) + V(d) * .0003, d, Z, (.0100, .0150, .0180), a, "plastic_black", ribs=2)
    fan("w_ac_front_end", e, .0030, [(V(m) + Z * s * .0030, md) for s in (-1, 1)], a, rad=.0011, first=4, lead=.003, k=.006)
    # two black wires with one ring under the nut of the battery's ground stud
    g = V(C.P_GROUND) + Y * .0025
    r, rd = eyelet("w_ac_front_eye", g, Y, (1, 0, -.12), a, bore=.0043, R=.0076, L=.0200, r=.0020)
    s = near("ac.front", (-.5560, -.4440, .4910))
    c, t = at("ac.front", s)
    for k in (-1, 1):
        o = V((.0004, .0004, .0012)) * k
        line(f"w_ac_front_gnd{k}", [c - t * .010 + o, c + V((.0010, -.0040, -.0030)) + o, V((-.5580, -.4640, .4720)) + o * .95, V((-.5660, -.4780, .4595)) + o * .8, V(r) + V(rd) * .0050 + o * .7, V(r) - V(rd) * .0030 + o * .55], .0011, a, "wire_black")
    wrap("ac.front", s, a, .020)
    # single wire from the neck to the first pole of the triple block
    c, t = at("ac.thin", near("ac.thin", (-.112, -.440, .635)))
    clamp_end("w_ac_front_fuse", [p + V((.0010, 0, .0010)), V((-.1420, -.4400, .6180)), V((-.1300, -.4470, .6240)), V((-.1120, -.4445, .6355)), V((-.0980, -.4410, .6200)), V((-.0850, -.4335, .6060)), V((-.0660, -.4210, .5870)), V((-.0480, -.4160, .5690)), V((-.0370, -.4190, .5590))], a, "wire_red", 0)
    # thin sleeve: flat receptacle on a contact of the block, bullet to harness 8
    b = Blade("fuse_block3_spring1", tip=(0, -1, 0))
    rp, rd = recv("w_ac_front_recv", b, a, out=(-.6, 0, 1), over=.60, slim=.0002)
    fan("w_ac_front_feed", f, .0020, [(rp, rd)], a, rad=.0010, first=1, k=.006)
    return a, f


def main(front_, thin):
    """8: from the triple fuse box over the floor of the luggage compartment to relay 10 and the plug of harness 12; 9 its sleeve in the floor."""
    a = A("ac_harness_main", "Wiring harness, A/C relay", "911 612 078 01", "Triple fuse box, relay, evaporator blower, console harness, ground", out=(0, 0, .6))
    j = near("ac.main", (.0340, -.3100, .5980))                      # the thick sleeve starts where the bullet lead leaves
    e0, _ = sleeve("w_ac_main_thin", "ac.main", a, 0, j + .004, r=.0034)
    _, e1 = sleeve("w_ac.main", "ac.main", a, j)
    for k, pole in enumerate((1, 2)):
        o = V((0, -.0010, .0012)) * (1 if k else -1)
        q = B.FR(P3[pole], .0055, -.0120)
        via = [V((.0045, -.4065, .5618)), V((-.0030, -.4038, .5592))] if k else [q + V((.0060, -.0050, 0)) + o * .5, q + V((.0006, -.0018, 0))]      # the lead of the fuel pump crosses here
        clamp_end(f"w_ac_main_fuse{pole}", [e0[0] - V(e0[1]) * .006 + o, e0[0] + V(e0[1]) * .004 + o, V((.0120, -.4130, .5605)) + o] + via, a, ("wire_red", "wire_yellow")[k], pole, back=.0030 if k else .0060)
    # bullet lead
    m, d = V((.0840, -.3570, .5490)), V((.44, .88, .18)).normalized()
    b0, b1 = bullet("w_ac_bullet", m, d, front_, a)
    line("w_ac_front_bullet", [thin[0] - V(thin[1]) * .004 + V((0, 0, .0006)), thin[0] + V(thin[1]) * .004 + V((0, 0, .0006)), V((-.0080, -.4185, .6110)), V((.0160, -.4180, .5890)), V((.0340, -.4030, .5740)), V((.0540, -.3910, .5570)), b0[0] + b0[1] * .0080, b0[0] - b0[1] * .0020], .0012, front_, "wire_green")
    c, t = at("ac.main", j)
    line("w_ac_main_bullet", [c - t * .006 + V((.0014, 0, 0)), c + V((.0050, -.0010, .0004)), V((.0520, -.3140, .5980)), V((.0680, -.3220, .5960)), V((.0820, -.3340, .5820)), b1[0] + b1[1] * .0080, b1[0] - b1[1] * .0020], .0012, a, "wire_green")
    wrap("ac.main", j, a, .022, dr=.0008)
    # ground: ring on a stud of the booster bracket, over the strap of the tank
    n = V((-.2149, 0, .9766))
    q = V((.05794, -.2535, .45533)) + n * .0003
    r, rd = eyelet("w_ac_main_eye", q, n, (.60, .80, 0), a, bore=.0041, R=.0072, L=.0190, r=.0016)
    s = near("ac.main", (.0800, -.2400, .6040))
    c, t = at("ac.main", s)
    line("w_ac_main_gnd", [c - t * .010 - Z * .0030, c - Z * .0052 + X * .0008, V((.0780, -.2320, .5820)), V((.0740, -.2230, .5630)), V((.0740, -.2210, .5250)), V((.0740, -.2220, .4880)), V(r) + V(rd) * .0060 + Z * .0010, V(r) - V(rd) * .0030], .0012, a, "wire_black")
    wrap("ac.main", s, a, .020, dr=.0008)
    # branch with the flat four-pole plug, lead of the evaporator blower
    p4 = bundle("ac.p4", a)[1]
    wrap("ac.main", near("ac.main", at("ac.p4", 0)[0]), a, .022, dr=.0008)
    x = bundle("ac.blower", a, r=.0018)[0]
    fan("w_ac_blower", x, .0018, [(V((.2350 + s * .0032, .0346, .3950)), (0, -1, 0)) for s in (-1, 1)], a, rad=.0010, first=4, lead=.002, k=.004)
    return a, e1, p4


def relay(main_, end):
    """10: square relay on the bulkhead behind the luggage box."""
    a = Asm("ac_relay", "A/C relay", "ancillaries", info={"Part number": "911 615 103 01", "Switches": "Evaporator blower"}, out=(-1, 0, .3))
    f = F(V((.3062, -.0380, .4340)), -Y, Z, -X)
    f.pl("ac_relay_plate", lib.fillet2d([(-.0135, -.0135), (.0140, -.0135), (.0140, -.0060), (.0230, -.0060), (.0230, .0060), (.0140, .0060), (.0140, .0135), (.0040, .0135), (.0040, .0190), (-.0040, .0190), (-.0040, .0135), (-.0135, .0135)], .0012, 3),
         .0001, .0013, holes=[lib.fillet2d(lib.rect2d(.0156, .0214, -.0027, .0027), .0026, 5), (0, .0160, .0016)], mat="zinc", asm=a, bevel=.0002)
    block("ac_relay_can", f, lib.fillet2d(lib.rect2d(-.0138, .0138, -.0126, .0138), .0024, 4), .0014, .0262, r=.0020, mat="alu", asm=a)
    block("ac_relay_foot", F(f(0, -.0126, .0138), f.x, f.n, -f.y), lib.fillet2d(lib.rect2d(-.0130, .0130, -.0116, .0116), .0020, 4), 0, .0020, r=.0004, mat="plastic_black", asm=a)
    for i, (u, w, s) in enumerate(((-.0080, .0140, f.n), (.0080, .0140, f.n), (0, .0066, f.x), (0, .0200, f.x))):
        spade(f"ac_relay_blade{i}", f(u, -.0144, w), -f.y, s, a, L=.0090)
    T.bolt("ac_relay_screw", tuple(f(.0185, 0, .0014)), tuple(f.n), .0080, a, mat="zinc", h=.0035, washer=.0050, shank=.0024, L=.0075, wt=.0010)
    G = []
    for i, o in enumerate((None, None, (0, 1, 0), (0, 1, 0))):       # two straight, two flag receptacles
        G.append(recv(f"w_ac_relay_recv{i}", Blade(f"ac_relay_blade{i}", tip=(0, 0, -1)), main_, out=o, over=.60, slim=.0003))
    fan("w_ac_relay", end, .0045, [g + (((g[0] + V(g[1]) * .0040 - Z * .0040),),) if i > 1 else g for i, g in enumerate(G)], main_, rad=.0011, first=0, lead=.002, k=.0050)


def console(main_, p4):
    """12: from the plug of harness 8 through the bulkhead and over the tunnel to both switches, with the bridge between them; 14 to the resistor of the blower; 13 grommet and sleeve."""
    a = A("ac_harness_console", "Wiring harness, A/C switches", "911 612 029 01", "Relay harness, blower switch, thermostat, resistor harness", out=(.5, 0, .5))
    b = A("ac_harness_resistor", "Wiring harness, blower resistor", "901 612 084 00", "Console harness, blower resistor", out=(.6, .3, .3))
    e0, e1 = bundle("ac.console", a)
    s4, p4_ = pair("w_ac_p4", p4[0], e0[0], Z, (.0240, .0100, .0420), main_, a, mat="plastic_black")
    W = [(-1.5 + i) * .0052 for i in range(4)]
    fan("w_ac_p4_in", p4, .0040, [(V(s4[0]) + X * w * .85, s4[1]) for w in W], main_, rad=.0011, first=0, lead=.002, k=.005)
    fan("w_ac_p4_out", e0, .0045, [(V(p4_[0]) + X * w * .85, p4_[1]) for w in W], a, rad=.0011, first=0, lead=.002, k=.005)
    # open two-pole housing on its short branch and harness 14
    r0 = bundle("ac.branch", a)[1]
    wrap("ac.console", near("ac.console", at("ac.branch", 0)[0]), a, .018, dr=.0006)
    q0, q1 = bundle("ac.resistor", b)
    t0, t1 = pair("w_ac_p2", r0[0], q0[0], Z, (.0140, .0090, .0320), a, b, mat="plastic_black")
    for nm, e, r, t, s in (("w_ac_p2_in", r0, .0030, t0, a), ("w_ac_p2_out", q0, .0035, t1, b)):
        fan(nm, e, r, [(V(t[0]) + X * k * .0030, t[1]) for k in (-1, 1)], s, rad=.0011, first=2, lead=.0015, k=.0030)
    # resistor: double receptacle on the two upper blades, single one below
    B0, B1, B2 = (Blade(f"ev11_blade{k}", tip=X) for k in range(3))
    lo, hi = min(B0.c.y, B1.c.y) - .0045, max(B0.c.y, B1.c.y) + .0045
    f = F(V((B0.tip.x, (lo + hi) / 2, B0.c.z)), Y, Z, X)
    h = (hi - lo) / 2
    P = lib.fillet2d(lib.rect2d(-h, h, -.0022, .0022), .0010, 3)
    holes = [lib.rect2d(k.c.y - f.o.y - .0034, k.c.y - f.o.y + .0034, -.0007, .0007) for k in (B0, B1)]
    f.pl("w_ac_res_double", P, -.0055, .0010, holes=holes, mat="sleeve_grey", asm=b, bevel=0)
    rings("w_ac_res_double_end", f, [(P, .0008), (inset(P, .0003), .0024), (lib.fillet2d(lib.rect2d(-.0036, .0036, -.0019, .0019), .0008, 3), .0050)], mat="sleeve_grey", asm=b)
    p2, d2 = recv("w_ac_res_single", B2, b, over=.45, slim=.0002)
    fan("w_ac_res", q1, .0035, [(f(-.0014, 0, .0046), X), (f(.0014, 0, .0046), X), (p2, d2)], b, rad=.0011, first=2, lead=.003, k=.0060)
    # switches: the feed on the blower switch, the thermostat's outgoing contact, the bridge between the two
    dn = V((0, 0, -1))
    S = [Blade(f"ab_blade{k}", tip=(-1, 0, -.4)) for k in range(5)]
    H = [Blade(f"at_blade{k}", tip=(-1, 0, -.4)) for k in range(2)]
    g0 = recv("w_ac_sw_recv0", S[2], a, out=dn, over=.62, slim=.0003)
    # the outgoing blade of the thermostat carries a tab with a second blade for harness 11 [E]
    tb = H[0]
    k = tb.n if tb.n.z < 0 else -tb.n
    pb = Asm("ac_piggyback", "Double terminal", "electrics", parent=a, info={"Joins": "clutch lead and thermostat"}, out=(0, 0, -.3))
    T.pl("ac_piggy_blade", [(-.0031, 0), (.0031, 0), (.0031, .0078), (.0021, .0090), (-.0021, .0090), (-.0031, .0078)], tuple(tb.tip + k * .0052 - tb.ax * .0060), tuple(tb.w), tuple(tb.ax), -.0004, .0004, mat="brass", asm=pb, bevel=0)
    T.pl("ac_piggy_foot", [(-.0024, .0004), (.0024, .0004), (.0024, .0052), (-.0024, .0052)], tuple(tb.tip - tb.ax * .0060), tuple(tb.w), tuple(k), -.0004, .0004, mat="brass", asm=pb, bevel=0)
    g1 = recv("w_ac_th_recv0", H[0], a, over=.50, slim=.0004)
    fan("w_ac_sw", e1, .0045, [g0 + ((V((.5625, .0110, .4560)), V((.5630, .0190, .4700))),), g1], a, rad=.0011, first=0, lead=.004, k=.0070)
    j0 = recv("w_ac_jump_recv0", S[4], a, out=dn, over=.62, slim=.0003)
    j1 = recv("w_ac_jump_recv1", H[1], a, out=dn, over=.50, slim=.0004)
    m = (V(j0[0]) + V(j1[0])) / 2
    line("w_ac_jump", [V(j0[0]) - V(j0[1]) * .0010, V(j0[0]) + V(j0[1]) * .0050, V((m.x - .0020, m.y + .0080, m.z - .0125)), V((m.x - .0020, m.y - .0080, m.z - .0125)), V(j1[0]) + V(j1[1]) * .0050, V(j1[0]) - V(j1[1]) * .0010], .0011, a, "wire_red")
    return a


def clutch():
    """11: from the thermostat along the tunnel into the engine compartment, bullet connector to the lead of the compressor's clutch."""
    a = A("ac_harness_clutch", "Wiring harness, A/C compressor clutch", "911 612 079 00", "Thermostat, compressor clutch", out=(0, 0, .5))
    e0, e1 = bundle("ac.clutch", a, mat="loom")
    p, d = recv("w_ac_clutch_recv", Blade("ac_piggy_blade", tip=(-1, 0, -.4)), a, over=.50, slim=.0004)
    fan("w_ac_clutch_start", e0, .0020, [(p, d)], a, rad=.0012, first=3, k=.006)
    c = next(x for x in lib.ASSEMBLIES if x.key == "ac_harness_clutch")
    b = Asm("ac_clutch_lead", "Lead of the compressor clutch", "electrics", info={"Joins": "clutch coil and harness"}, out=(0, 0, .3))
    q, t = V(e1[0]), V(e1[1])
    m = q + t * .0260
    b0, b1 = bullet("w_ac_clutch_bullet", m, t, c, b)
    line("w_ac_clutch_end", [q - t * .0040, q + t * .0020, V(b0[0]) - V(b0[1]) * .0020], .0013, a, "wire_green")
    line("w_ac_clutch_lead", [V(b1[0]) - V(b1[1]) * .0020, V(b1[0]) + V(b1[1]) * .0060, V((2.9080, .3040, .7610)), V((2.9320, .2930, .7590)), V((2.9500, .2910, .7520)), V((2.9555, .2910, .7420)), V((2.9555, .2910, .7306))], .0014, b, "wire_black")


def grommets():
    a = Asm("ac_sleeves", "Rubber sleeves, A/C harnesses", "electrics", info={"Part numbers": "999 702 119 50, 911 612 863 00, 914 571 151 10"}, out=(0, 0, .4))
    gland("w_ac_sleeve9", (.2625, -.1995, .4902), (-.2149, 0, .9766), .0085, a, runs=("ac.main",), wide=.012)
    # 13: dome with three nipples on a wide foot; the sleeve 914 571 151 10 lines the hole of 37 mm
    c = V((.3071, .0190, .4080))
    lib.ring("w_ac_bulkhead_pass", c - X * .0010, c + X * .0036, .0184, .0168, seg=40, mat="rubber", asm=a, bevel=0)
    lib.lathe("w_ac_bulkhead_rim", [(.0168, .0010), (.0230, .0010), (.0230, .0020), (.0215, .0030), (.0180, .0034), (.0168, .0034)], origin=tuple(c), axis=(-1, 0, 0), seg=48, closed=True, mat="rubber", asm=a)
    f = F(c - X * .0036, -Y, Z, -X)
    runs = [("ac.console", .0045), ("ac.clutch", .0020), ("ac.cap", .0012)]
    H = []
    for k, r in runs:
        x, t = crossing(k, c - X * .0060, X, .025)
        q = x - f.o
        H.append((q.dot(f.x), q.dot(f.y), r / max(abs(t.x), .6) + .0004))
    f.pl("w_ac_grommet_foot", lib.circle2d(0, 0, .0235, 48), 0, .0016, holes=[(u, v, r) for u, v, r in H], mat="rubber", asm=a, bevel=.0004)
    f.pl("w_ac_grommet_dome", lib.circle2d(0, 0, .0158, 48), .0012, .0042, holes=[(u, v, r) for u, v, r in H], mat="rubber", asm=a, bevel=.0012)
    for i, ((u, v, r), (k, _)) in enumerate(zip(H, runs)):
        x, t = crossing(k, c - X * .0100, X, .030)
        t = -t if t.x > 0 else t
        lib.lathe(f"w_ac_grommet_nipple{i}", [(r, -.0030), (r + .0022, -.0030), (r + .0014, .0032), (r + .0008, .0042), (r, .0042)], origin=tuple(x), axis=tuple(t), seg=24, closed=True, mat="rubber", asm=a)
    b = Asm("ac_tie", "Tie-wrap, A/C harness", "electrics", info={"Part number": "999 513 008 40"}, out=(0, 0, .3))
    s = near("ac.front", (-.4100, -.4300, .5830))
    c, t = at("ac.front", s)
    lib.ring("w_ac_tie", c - t * .0018, c + t * .0018, .0045, .0031, seg=28, mat="plastic_black", asm=b, bevel=.0002)
    u = (Z - t * t.z).normalized()
    F(c + u * .0044, t.cross(u), u, t).pl("w_ac_tie_head", lib.rect2d(-.0032, .0032, -.0004, .0036), -.0026, .0026, mat="plastic_black", asm=b, bevel=.0004)


def capillary():
    """The thin tube of the thermostat runs beside harness 12 and ends in the fins of the evaporator."""
    a = next(x for x in lib.ASSEMBLIES if x.key == "ac_thermostat")
    o = Blade("at_outlet", tip=(-1, 0, -.4))
    r, Q, l = way("ac.cap")
    P = [tuple(o.tip - o.ax * .0010), tuple(o.tip + o.ax * .0030)] + [tuple(p) for p in part("ac.cap", .008, .002)]
    USED["ac.cap"] = r
    lib.tube("at_capillary", [tuple(p) for p in hermite(P, .003)], r, seg=10, fillet=0, mat="copper", asm=a)


def build():
    a, thin = front()
    m, end, p4 = main(a, thin)
    relay(m, end)
    console(m, p4)
    clutch()
    grommets()
    capillary()
