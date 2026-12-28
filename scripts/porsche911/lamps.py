"""Porsche 911 SC (1983, USA): what belongs to the lamps behind the glass - plugs 905-00/6 and dust caps 15 of the sealed beams, rubber sleeves 12, plugs of the tail lights,
clip nuts 905-05/9A, ashtray light 10 and the engine compartment lamp 911 631 315 01 on the lid.

The engine compartment lamp after BaT-162 nos. 217, 218: between the lid lock and the middle bracket of the condenser, two screws, its cable runs under the lid to the left front corner
and leaves through a grommet beside the hinge.  Sizes [S] from the figures, +-20 %."""
import math
import numpy as np
from mathutils import Vector
from carkit import lib
from carkit.lib import Asm
from . import kit as T
from . import skins as K
from .elec_kit import F, block, plug, spade, wire
from .hardware import under
from .trim import SIDES, P3

V = Vector
PB = "plastic_black"
END = {}
EX, EY, EZ = V((1, 0, 0)), V((0, 1, 0)), V((0, 0, 1))


def through(name, p, d, hole, bore, asm, R=None, up=.0060, low=.0060, t=.0012, mat="rubber"):
    """Rubber grommet through a sheet: p - middle of the sheet, d - to the visible side. The sleeve `_pass` is what drill.py opens the sheet with."""
    p, d = V(p), V(d).normalized()
    R = R or hole + .0035
    h = max(.0016 * hole / .0016 * .75, low + up)
    lib.ring(name + "_pass", p - d * (h / 2), p + d * (h / 2), hole - .0001, bore, seg=32, mat=mat, asm=asm, bevel=0)
    for k, s in enumerate((1, -1)):
        q = p + d * s * (t / 2 + .0002)
        lib.lathe(f"{name}_collar{k}", [(bore + .0002, 0), (R, 0), (R, .0014), (R - .0010, .0026), (bore + (.0016 if s < 0 else .0010), max(h / 2 - t / 2 + .0008, .0030)), (bore + .0002, max(h / 2 - t / 2 + .0008, .0030))], origin=q, axis=d * s, seg=36,
                  closed=True, mat=mat, asm=asm)


def headlamps():
    n0 = V((K.LN[0], 0, K.LN[2])).normalized()
    n1 = V((-math.cos(math.radians(13)), 0, math.sin(math.radians(13))))
    nb = V((-math.cos(math.radians(9)), 0, math.sin(math.radians(9))))
    for sd, s, nm in SIDES:
        c = V((-.6345, .640 * s, .6885)) - n1 * .010 + V((0, 0, -.001))
        ub = V((nb.z, 0, -nb.x))
        a = Asm("headlamp_plug_" + sd, "Headlamp plug and dust cap, " + nm, "electrics", info={"Terminals": "3"}, out=(1, 0, .2))
        f = F(c - nb * .0680, EY, ub, -nb)
        for k, (u, v, q) in enumerate(((-.0100, .0010, 0), (.0100, .0010, 0), (0, .0110, 1))):      # flat pins of the sealed beam
            f.pl(f"headlamp_plug_pin{sd}{k}", lib.rect2d(u - (.0036 if q else .0005), u + (.0036 if q else .0005), v - (.0005 if q else .0036), v + (.0005 if q else .0036)), -.0010, .0120, mat="brass", asm=a, bevel=0)
        P = [(-.0160, -.0100), (.0160, -.0100), (.0160, .0090), (.0085, .0090), (.0085, .0160), (-.0085, .0160), (-.0085, .0090), (-.0160, .0090)]
        block(f"headlamp_plug_body_{sd}", f, lib.fillet2d(P, .0016, 3), .0040, .0215, r=.0010, foot=.0008, mat=PB, asm=a)
        # 15: cap over the opening of the housing, with its wire bail
        lib.lathe(f"headlamp_dust_cap_{sd}", [(.0050, .0440), (.0165, .0440), (.0190, .0420), (.0190, .0352), (.0240, .0350), (.0245, .0342), (.0240, .0335), (.0170, .0335), (.0170, .0405), (.0155, .0420), (.0050, .0420)], origin=f.o, axis=-nb, seg=48, closed=True,
                  mat=PB, asm=a)
        g = f.move(0, 0, .0362)
        ring = [g(.0205 * math.cos(q), .0205 * math.sin(q), .0006) for q in np.linspace(math.radians(-50), math.radians(230), 24)]
        lib.tube(f"headlamp_dust_bail_{sd}", [g(.0100, -.0270, .0006)] + ring + [g(-.0100, -.0270, .0006), g(0, -.0290, .0006)], .0009, seg=8, fillet=0, mat="steel_brushed", asm=a)
        # 12: sleeve in the bottom of the casing, cable through it
        c0 = V(P3(K.LC, s))
        B = c0 - n0 * .1206 + V((0, -s * .0300, 0))
        slv = lambda r: [(.0040, -.0070), (.0086, -.0070), (.0090, -.0060), (.0090, -.0022), (.0076, -.0008), (.0076, .0008), (.0088, .0012), (.0072, .0060), (.0056, .0100), (.0052, .0380), (.0040, .0380)]          # noqa: E731
        lib.lathe(f"headlamp_sleeve_{sd}", slv(0), origin=B, axis=-n0, seg=32, closed=True, mat="rubber", asm=a)
        lib.ring(f"headlamp_sleeve_{sd}_pass", B + n0 * .0070, B - n0 * .0065, .0076, .0042, seg=24, mat="rubber", asm=a, bevel=0)
        st, en = f(0, 0, .0210), B - n0 * .0420
        L = wire(f"headlamp_cable_{sd}", [st, f(0, 0, .0460), (f(0, 0, .0480) + B + n0 * .0060) / 2 + V((0, 0, 0)), B + n0 * .0040, B - n0 * .0200, en], .0038, a, mat="rubber", seg=12)
        END["head_" + sd] = (en, -n0)


def tails():
    """Plug on the back of the tail light housing (902-10/5) and sleeve 12 for its cable in the panel behind."""
    from . import trim
    R = K.skin("R")
    i = int(np.argmin(np.abs(R.V[:, 1] - .5450) + np.abs(R.V[:, 2] - .5130) + (R.V[:, 0] < 2.9)))
    p0, n0 = R.V[i], R.N[i]
    for sd, s, nm in SIDES:
        a = Asm("tail_plug_" + sd, "Tail light plug, " + nm, "electrics", info={"Terminals": "5"}, out=(-1, 0, .3))
        p, n = V(P3(p0, s)), V(P3(n0, s)).normalized()
        o = p - n * .0356 + EZ * .0048                              # above the lower rim of the housing
        e, d = plug(f"tail_plug_{sd}", o, -n, EZ, (.0300, .0140, .0130), a, ribs=3)
        END["tail_" + sd] = (e, d, n)


def license_nuts():
    """905-05/9A: folded clip nuts on the flank of the bumper guard, under the two screws of each license plate light."""
    for sd, s, nm in SIDES:
        a = Asm("license_nuts_" + sd, "License light clip nuts, " + nm, "body", info={"For": "BM 3 x 15"}, out=(-.3, s, 0))
        c = V((3.3560, s * .2281, .4430))
        e, n = V((.7323, s * .6810, 0)), V((.6810, -s * .7323, 0))
        f = F(c, e, EZ, n)
        for k, (u, v) in enumerate(((.0090, .0265), (.0105, -.0215))):
            g = f.move(u, v, 0)
            g.pl(f"license_nut_{sd}{k}", lib.fillet2d(lib.rect2d(-.0055, .0055, -.0060, .0060), .0012, 3), -.0062, -.0052, holes=[(0, 0, .0014)], mat="zinc", asm=a, bevel=0)
            for q in (-1, 1):
                g.pl(f"license_nut_ear_{sd}{k}{q}", lib.rect2d(min(q * .0055, q * .0047), max(q * .0055, q * .0047), -.0035, .0035), -.0085, -.0054, mat="zinc", asm=a, bevel=0)
            lib.cyl(f"license_bolt_{sd}{k}_shank", g(0, 0, .0036), g(0, 0, -.0095), .0014, seg=12, mat="zinc", asm=a)


def ashtray_light():
    a = Asm("ashtray_light", "Ashtray light", "electrics", info={"Shines through": "Hole in the cover plate"}, out=(0, 0, 1))
    zp = .6858                                                      # cover plate of the ashtray
    c = V((.6500, .0290, zp))
    P = [(-.0075, .0004), (.0075, .0004), (.0075, .0085)] + [(.0075 * math.cos(q), .0085 + .0075 * math.sin(q)) for q in np.linspace(.15, math.pi - .15, 12)] + [(-.0075, .0085)]
    T.pl("ashtray_light_body", P, c, EY, EZ, -.0130, .0130, n=EX, mat="plastic_white", asm=a, bevel=.0006)
    lib.lathe("ashtray_light_pass", [(0, -.0011), (.0038, -.0011), (.0044, -.0006), (.0044, .0060), (0, .0060)], origin=c, axis=EZ, seg=24, mat="lamp_clear", asm=a)
    spade("ashtray_light_pin", c + V((-.0128, 0, .0080)), -EX, EY, a)
    END["ashtray"] = (c + V((-.0215, 0, .0080)), -EX)


def engine_lamp():
    """BaT-162 no. 218, scaled by the lock plate (104 mm = 190 px): housing 97 x 43 on a base 142 wide, across the middle rib, 55 mm below the lock."""
    a = Asm("engine_lamp", "Engine compartment lamp", "electrics", info={"Bulb": "12 V, 18 W"}, out=(0, 0, -1))
    src = K.skin("B")
    z = lambda x, y: under(src, x, y, .0185)                        # inner face of the lid's frame               # noqa: E731
    x0 = 3.0400
    t = V((.020, 0, z(x0 + .010, 0) - z(x0 - .010, 0))).normalized()
    n = V((t.z, 0, -t.x))                                           # down, into the engine compartment
    if n.z > 0:
        n = -n
    f = F((x0, 0, z(x0, 0) - .0006), -EY, -t, n)                    # u to the left, v towards the hinge
    w, h = .0485, .0215
    ear = [(-.0710, -.0150), (-.0690, -.0165), (-w, -.0210), (w, -.0210), (.0690, -.0165), (.0710, -.0150), (.0710, -.0015), (.0690, 0), (.0560, .0010), (w - .001, .0130), (-w + .001, .0130), (-.0560, .0010), (-.0690, 0), (-.0710, -.0015)]
    f.pl("engine_lamp_base", ear, 0, .0012, holes=[(-.0630, -.0080, .0018), (.0630, -.0080, .0018), (-.0220, 0, .0021), (.0220, 0, .0021)], mat="black_paint", asm=a, bevel=0)
    f.pl("engine_lamp_ears", ear, .0014, .0040, holes=[(-.0630, -.0080, .0022), (.0630, -.0080, .0022), lib.rect2d(-w + .0020, w - .0020, -.0195, .0115)], mat=PB, asm=a, bevel=.0005)
    P = lib.fillet2d([(-w, -h), (w, -h), (w, h), (-w, h)], .0010, 3)
    P = lib.fillet2d([(-w, -h), (w, -h), (w, h * .45), (w - .0070, h), (-w + .0070, h), (-w, h * .45)], .0060, 6)
    ob = block("engine_lamp_case", f, P, .0014, .0235, r=.0050, mat=PB, asm=a)
    win = lib.fillet2d([(-.0185, h + .004), (-.0185, .0060), (-.0155, .0020), (.0155, .0020), (.0185, .0060), (.0185, h + .004)], .0015, 3)
    T.safe_cut(ob, [T.pl("elw", win, f.o, f.x, f.y, .0110, .0400, n=f.n, bevel=0), T.pl("elw2", lib.rect2d(-.0400, .0400, -.0170, .0140), f.o, f.x, f.y, -.01, .0190, n=f.n, bevel=0)], keep=.2)
    f.pl("engine_lamp_reflector", lib.rect2d(-.0390, .0390, -.0160, .0130), .0016, .0022, mat="reflector", asm=a, bevel=0)
    lens = lib.fillet2d([(-.0182, h - .0004), (-.0182, .0062), (-.0153, .0023), (.0153, .0023), (.0182, .0062), (.0182, h - .0004)], .0014, 3)
    f.pl("engine_lamp_lens", lens, .0195, .0228, mat="lamp_clear", asm=a, bevel=.0008)
    lib.lathe("engine_lamp_bulb", [(0, -.0180), (.0030, -.0176), (.0032, -.0150), (.0032, .0150), (.0030, .0176), (0, .0180)], origin=f(0, -.0010, .0110), axis=f.x, seg=20, mat="lamp_clear", asm=a)
    for k in (-1, 1):
        lib.lathe(f"engine_lamp_bulb_cap{k}", [(0, .0058), (.0014, .0055), (.0038, .0040), (.0038, 0), (0, 0)], origin=f(k * .0176, -.0010, .0110), axis=f.x * k, seg=20, mat="brass", asm=a)
        f.pl(f"engine_lamp_contact{k}", lib.rect2d(*sorted((k * .0238, k * .0246)), -.0050, .0030), .0022, .0150, mat="brass", asm=a, bevel=0)
        s = f(k * .0630, -.0080, .0040)
        lib.lathe(f"engine_lamp_screw{k}_head", [(0, .0024), (.0028, .0022), (.0040, .0010), (.0041, 0), (0, 0)], origin=s, axis=f.n, seg=24, mat="zinc", asm=a)
        lib.cyl(f"engine_lamp_screw{k}_shank", s - f.n * .0085, s + f.n * .0002, .0017, seg=14, mat="zinc", asm=a)
        T.nut(f"engine_lamp_nut{k}", f(k * .0630, -.0080, -.0001), -f.n, .0055, a, h=.0024, bore=.0017)
        s = f(k * .0220, 0, .0012)
        lib.lathe(f"engine_lamp_fix{k}_head", [(0, .0018), (.0028, .0016), (.0036, .0004), (.0036, 0), (0, 0)], origin=s, axis=f.n, seg=20, mat="zinc", asm=a)
        lib.cyl(f"engine_lamp_fix{k}_shank", s - f.n * .0090, s + f.n * .0002, .0019, seg=14, mat="zinc", asm=a)
    lamp_cable(a, f(w - .0040, h - .0040, .0060), src)


def lamp_cable(lamp, st, src):
    """902-13/1. Across the left pocket along the skin, behind the side frame, out through a grommet above the hinge and down the hinge arm under two clips [F BaT-162 nos. 217, 218]."""
    c = Asm("engine_lamp_cable", "Wiring harness, engine compartment lamp", "electrics", parent=lamp, out=(0, -.3, -1))
    r = .0030
    sk = lambda x, y: V((x, y, under(src, x, y, .0014) - r - .0009))                              # on the lid's outer sheet      # noqa: E731
    mid = lambda x, y, k=.55: V((x, y, under(src, x, y, .0014) * k + under(src, x, y, .0185) * (1 - k)))      # noqa: E731
    G = V((2.9250, -.4200, under(src, 2.9250, -.4200, .0180)))
    d = (V((0, .012, under(src, 2.9250, -.4140, .0180) - under(src, 2.9250, -.4260, .0180))).cross(V((.012, 0, under(src, 2.9310, -.4200, .0180) - under(src, 2.9190, -.4200, .0180))))).normalized()
    if d.z > 0:
        d = -d
    P = [st, st + V((-.004, -.014, 0))] + [sk(x, y) for x, y in ((3.0120, -.1050), (2.9960, -.1700), (2.9860, -.2400), (2.9840, -.3000), (2.9830, -.3300))]
    P += [mid(2.9800, -.3520, .70), mid(2.9650, -.3800), mid(2.9450, -.4050), G - d * .0075, G + d * .0060, G + d * .0160 + V((-.0060, 0, 0))]
    ya = -.4353                                                     # inside the channel of the hinge arm
    P += [(2.8880, -.4180, .7640), (2.8400, -.4220, .7930), (2.8120, -.4240, .8110), (2.7960, -.4270, .8200), (2.7690, ya, .8215), (2.7200, ya, .8120), (2.6750, ya, .8020), (2.6500, ya, .7930), (2.6250, ya, .7850), (2.6000, -.4335, .7795), (2.5800, -.4310, .7770), (2.5570, -.4305, .7890), (2.5310, ya, .8300),
          (2.5110, ya, .8640), (2.4890, -.4270, .8780), (2.4640, -.4220, .8740)]
    line = wire("engine_lamp_wire", P, r, c, mat="rubber", k=5, seg=12)
    through("engine_lamp_grommet", G, d, .0075, r + .0002, c, R=.0110, up=.0060, low=.0060)
    q, e = mid(2.9800, -.3520, .70), V((-.012, -.024, -.004)).normalized()
    lib.ring("engine_lamp_wrap_pass", q - e * .0070, q + e * .0070, r + .0010, r + .0002, seg=20, mat="rubber", asm=c, bevel=0)
    L = np.array([list(p) for p in line])
    for k, x in enumerate((2.7300, 2.6800)):
        i = int(np.argmin(np.abs(L[:, 0] - x) + (L[:, 1] > -.434)))
        p, ax = V(L[i]), (V(L[i + 1]) - V(L[i - 1])).normalized()
        up = ax.cross(V((0, 1, 0))).normalized()
        if up.z < 0:
            up = -up
        g = F(p, V((0, 1, 0)), up, ax)
        ro, ri = r + .0011, r + .0002
        arc = [(ro * math.cos(q), ro * math.sin(q)) for q in np.linspace(math.radians(-150), math.radians(125), 22)]
        inn = [(ri * math.cos(q), ri * math.sin(q)) for q in np.linspace(math.radians(125), math.radians(-150), 22)]
        yb = -(ya - -.4403) + .0002                                 # face of the arm seen from the cable
        g.pl(f"engine_lamp_clip{k}", arc + [(yb + .0010, .0050), (yb + .0010, .0130), (yb, .0130), (yb, .0038)] + inn, -.0050, .0050, mat="zinc_yellow", asm=c, bevel=0)
        s = g(yb + .0010, .0092, 0)
        lib.lathe(f"engine_lamp_clip{k}_head", [(0, .0014), (.0016, .0012), (.0026, .0002), (.0026, 0), (0, 0)], origin=s, axis=g.x, seg=18, mat="zinc", asm=c)
        lib.cyl(f"engine_lamp_clip{k}_rivet", s - g.x * .0045, s + g.x * .0002, .0014, seg=12, mat="zinc", asm=c)
    END["lid_lamp"] = (V(line[-1]), (V(line[-1]) - V(line[-3])).normalized())


def build():
    headlamps()
    tails()
    license_nuts()
    ashtray_light()
    engine_lamp()
