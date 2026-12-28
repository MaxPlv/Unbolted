"""Porsche 911 SC (1983, USA): wiring of the engine compartment and the tail [K 902-11, 902-13]."""
import math
from mathutils import Vector
from carkit import lib
from carkit.lib import Asm
from . import kit as T
from .elec_kit import eyelet
from .harness_kit import *                                                                                  # noqa: F401,F403
from .harness_kit import V, F
from .harness import A, SIDES, X, Y, Z


def engine():
    a = A("harness_engine", "Wiring harness, engine", "911 612 016 04", "14-pole connector, ignition, injection, alternator, starter, senders", out=(0, 0, .6))
    e = bundle("eng", a, a=.004)[0]
    plug("w_eng_plug", (2.6308, -.505, .638), (1, 0, 0), (0, 1, 0), (.0540, .0275, .0400), a, ribs=5)
    # thick smooth sleeve to the coil
    r = bundle("eng.rear", a, r=.0085)
    wrap("eng.rear", .008, a, .030, dr=.0014)
    wrap("eng.rear", -.008, a, .024, dr=.0012)
    e = bundle("eng.coil", a, b=.003, mat="wire_black")[1]
    c, d = at("eng.coil", -.0095)                # through the protective cap of the coil
    lib.ring("w_coil_pass", c - d * .0055, c + d * .0055, .0036, .0021, seg=24, mat="rubber", asm=a, bevel=0)
    G = []
    n = V((.03, -.72, -.69)).normalized()
    m = V((2.8822, -.2252, .6590))
    for k in (-1, 1):
        b = Blade(f"coil_termn{k}", tip=tuple(n))
        o = b.c + n * .0018
        x = (o - m) * k
        x = (x - n * x.dot(n)).normalized()
        w = n.cross(x)                              # both eyes point the same way round the tower
        q, d = eyelet(f"w_coil_eye{k}", o, n, w, a, bore=.0026, R=.0042, L=.0105, r=.0013)
        T.nut(f"w_coil_nut{k}", o + n * .0011, n, .0060, a, h=.0014, bore=.0024)
        r = (m + n * .0170 + w * .0125 + x * .0020 * k)
        G.append((q, d, [r]))
    fan("w_coil", e, .002, G, a, rad=.0008, first=3, k=.003)
    bundle("eng.dist", a, b=.0)
    d = V((-.143, -.696, .704))
    lib.lathe("w_dist_plug", [(0, .0002), (.0082, .0002), (.0082, .0070), (.0074, .0078), (.0070, .0120), (.0046, .0170), (.0042, .0190), (0, .0190)], origin=tuple(V((2.8309, -.1737, .572)) - d * .0002), axis=tuple(d), seg=30, mat="plastic_black", asm=a)
    e = bundle("eng.temp", a, b=.016)[1]
    q, u = cap("w_temp_cap", (2.9581, .0890, .4790), (1, 0, .05), .0073, .0200, a, tail=.0020)
    fan("w_temp", e, .0025, [(q, u)], a, rad=.0016, first=1, k=.004)
    # alternator: two eyes under rubber caps
    e = bundle("eng.alt", a, b=.026)[1]
    G = []
    for k in (-1, 1):
        o = V((2.8196, k * .0130, .6698))
        q, u = eyelet(f"w_alt_eye{k}", o, (-1, 0, -.05), (-.35, k * .35, -1), a, bore=.0032, R=.0058, L=.0150, r=.0022)
        T.nut(f"w_alt_nut{k}", o - X * .0012, (-1, 0, -.05), .0080, a, h=.0030, bore=.0029)
        G.append((q, u))
        lib.lathe(f"w_alt_cap{k}", [(.0086, 0), (.0096, 0), (.0096, .0060), (.0078, .0140), (.0050, .0165), (0, .0165), (0, .0153), (.0046, .0153), (.0070, .0130), (.0086, .0058)], origin=(2.8192, k * .0132, .6695), axis=(-1, 0, -.05), seg=28, closed=True, mat="rubber", asm=a)
    fan("w_alt", e, .0045, G, a, rad=.0020, first=0, k=.010)
    e = bundle("eng.blow", a, b=-.004)
    bundle("eng.wur", a, b=-.004)
    bundle("eng.cold", a, b=-.005)
    bundle("eng.aux", a, b=-.005)
    e = bundle("eng.breath", a, b=.014)[1]
    plugs("w_breather", ["breather_sens_blade"], e, .0025, a, rad=.0013, first=3, mat="plastic_black")
    e = bundle("eng.oil", a, b=.014)[1]
    plugs("w_oil_switch", ["switch_blade"], e, .0025, a, rad=.0013, first=2, mat="plastic_black", tip=(0, 0, 1))
    e = bundle("eng.sensor", a, b=.008)[1]
    q, u = plug("w_sensor_plug", (2.3981, .1440, .7373), (-1, 0, 0), (0, 0, 1), (.0190, .0120, .0170), a, ribs=3)
    fan("w_sensor", e, .003, [(q + Y * .003 * k, u) for k in (-1, 1)], a, rad=.0010, first=1, k=.003)
    e = bundle("eng.start", a, b=.050)[1]
    q, u = eyelet("w_starter_f_eye", (2.1805, .1686, .5068), (-1, 0, -.05), (-.05, -.62, .78), a, bore=.0036, R=.0062, L=.0150, r=.0018)
    fan("w_starter_f", e, .0045, [(q, u, [(2.1800, .1840, .5420), (2.1760, .1640, .5330)]), ((2.1690, .1975, .5235), (-1, .05, .25), [(2.1800, .2000, .5400), (2.1630, .2000, .5330)])], a, rad=.0016, first=2, k=.005)
    bundle("eng.front", a)
    bundle("eng.back", a, b=-.004)
    bundle("eng.cdi", a, b=-.010)
    for k in ("eng.blow", "eng.alt", "eng.wur", "eng.breath", "eng.cold", "eng.oil"):
        wrap("eng.front", near("eng.front", at(k, 0)[0]), a, .020)
    wrap("eng.front", -.010, a, .024)
    wrap("eng.start", near("eng.start", at("eng.back", 0)[0]), a, .020)
    return a


def tails():
    for sd, s, nm in SIDES:
        a = A("harness_tail_" + sd, "Wiring harness, tail light, " + nm, "911 612 039 " + ("10" if s < 0 else "01"), "Plug, tail light, license plate light" + ("" if s < 0 else ", oil level sender"), out=(.3, s * .2, .1))
        e = bundle("tl.in." + sd, a, a=.010, b=-.001)[0]
        q = V((3.1420, s * .5260, .5180))
        fan(f"w_tail_in_{sd}", e, .002, [(V((3.1405, s * .5240, .5225)) - V((.839, -s * -.543, .028)) * .004, (.6, -s * -.6, .6))], a, rad=.0015, first=1, k=.004)
        e0, e1 = bundle("tl.out." + sd, a, a=.004, b=.0 if s > 0 else .012)
        fan(f"w_tail_feed_{sd}", e0, .0018, [(V((3.1400 - .003 * k, s * (.5215 + .003 * k), .5222)), (.35, 0, 1)) for k in range(3)], a, rad=.0009, first=2, k=.010)
        D = [((3.1732, .4557, .5420), (.96, .28, .05)), ((3.1531, .5011, .5464), (.84, .53, .15)), ((3.1146, .5530, .5387), (.75, .62, .25)), ((3.0598, .6257, .5378), (.74, .62, .26))]
        G = []
        for c, n in D:
            n = V((n[0], s * n[1], n[2])).normalized()
            c = V((c[0], s * c[1], c[2]))
            u = Z - n * n.z
            for k in (-1, 1):
                G.append((c - n * .0135 + n.cross(u).normalized() * .0025 * k, -n + Z * (.5 if c.x < 3.17 else 0)))
        tap(f"w_tail_{sd}", "tl.out." + sd, G, a, rad=.0009, first=0, lead=.014, k=.0055, apart=.0010)
        if s > 0:
            bundle("level", a, b=-.007, mat="loom")
    b = A("harness_engine_lamp", "Cable, engine compartment light", "911 612 049 00", "Lamp in the lid, relay plate", out=(0, 0, .5))
    bundle("lidlamp", b, a=-.002, b=-.014, mat="wire_grey")


def ground_straps():
    pass


def grommets():
    a = Asm("harness_grommets_rear", "Grommets, rear harnesses", "electrics", info={"Material": "rubber"}, out=(0, 0, .3))
    for sd, s, _ in SIDES:
        gland("w_g_bay_" + sd, (3.060, s * .4325, .540), (.5, s * .866, 0), .0085, a, runs=("tail.L",) if s < 0 else ("bay.R",), wide=.03)
        gland("w_g_tail_" + sd, (3.1263, s * .5120, .5141), X, .0080, a, runs=("tail.L",) if s < 0 else ("bay.R",), wide=.02, up=.0030, low=.0030)
        gland("w_g_license_" + sd, (3.3195, s * .2585, .4365), X, .0055, a, runs=("tl.in." + sd,), wide=.02, up=.0040, low=.0040)
    gland("w_g_tin", (2.4200, .128, .552), X, .0095, a, runs=("eng.start",), wide=.03)
    gland("w_g_airguide", (2.7225, -.1205, .583), (.22, .975, 0), .0095, a, runs=("eng.alt",), wide=.03)
    p, d = at("lidlamp", -.0005)
    through("w_g_relay_box", (2.9085, -.4535, .6604), Z, .0070, .0021, a, up=.0045, low=.0045)


def build():
    engine()
    tails()
    grommets()
