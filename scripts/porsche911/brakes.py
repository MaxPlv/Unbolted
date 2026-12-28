"""Porsche 911 SC (1983): wheel brakes - vented discs, fixed callipers with their pads, dust shields, drum parking brake in the rear discs.

Catalogue sections 602-00 and 603-00. Discs 282.5 x 20.5 x 35 and 290 x 20 x 83 [P]; outlines of the callipers are read off
straight side photos, their place follows from the ears on the knuckle and on the trailing arm.
"""
import math
import bmesh
import numpy as np
from mathutils import Vector
from carkit import lib
from carkit.lib import Asm
from . import spec as C
from . import kit as T

SIDES = (("L", -1, "left"), ("R", 1, "right"))
ANG_R = 172                                                   # direction of the rear calliper: photo 236 less the droop of the arm on the lift, 7 deg [F]
HUB_STUDS = [math.radians(90 + 72 * k) for k in range(5)]
BETWEEN = [t + math.radians(36) for t in HUB_STUDS]
FACE, RAW, CAL, YZ = "disc_face", "disc_raw", "calliper", "zinc_yellow"


class Side:
    """Axes of one wheel's brake: f - from the axle toward the calliper, u - square to it (upward), y - outward."""

    def __init__(self, x, s, ang):
        a = math.radians(ang)                                  # seen from the left: 0 rear, 90 up, 180 front
        self.x, self.s = x, s
        self.f, self.u = Vector((math.cos(a), 0, math.sin(a))), Vector((math.sin(a), 0, -math.cos(a)))
        self.O = Vector((x, 0, C.Z_AXLE))
        self.n = Vector((0, s, 0))

    def p(self, f, u, y):
        return tuple(self.O + self.f * f + self.u * u + self.n * y)

    def polar(self, r, t, y):
        return (self.x + r * math.cos(t), self.s * y, C.Z_AXLE + r * math.sin(t))

    def pl(self, name, pts, y0, y1, **kw):
        return T.pl(name, pts, tuple(self.O), self.f, self.u, y0, y1, n=self.n, **kw)

    def lathe(self, name, prof, **kw):
        return lib.lathe(name, prof, origin=tuple(self.O), axis=tuple(self.n), **kw)


def rect(f0, f1, u0, u1, r=0.0):
    q = [(f0, u0), (f1, u0), (f1, u1), (f0, u1)]
    return lib.fillet2d([(*p, r) for p in q], r, 5) if r else q


def vanes(name, B, n, r0, r1, y0, y1, a, t=.0042):
    bm = bmesh.new()
    for k in range(n):
        q = 2 * math.pi * k / n
        vs = []
        for r in (r0, r1):
            for w in (-t / 2, t / 2):
                for y in (y0, y1):
                    vs.append(bm.verts.new(B.polar(math.hypot(r, w), q + math.atan2(w, r), y)))
        for f in ((0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)):
            bm.faces.new([vs[i] for i in f])
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    return lib.obj_from_bm(name, bm, mat=RAW, asm=a, smooth=30)


def slot(B, r, t, L, w, y0, y1):
    """Cutter: oval slot along the circumference."""
    c, s = math.cos(t), math.sin(t)
    e, g = Vector((c, 0, s)), Vector((-s, 0, c))
    q = lib.fillet2d([(r - w / 2, -L / 2, w * .49), (r + w / 2, -L / 2, w * .49), (r + w / 2, L / 2, w * .49), (r - w / 2, L / 2, w * .49)], w * .49, 6)
    return T.pl("slot", q, tuple(B.O), e, g, y0, y1, n=B.n, bevel=0)


def sector(B, r0, r1, a, y0, y1):
    """Cutter: piece of a ring, +-a degrees around the calliper."""
    t = np.radians(np.linspace(-a, a, 24))
    return B.pl("sector", [(r0 * math.cos(q), r0 * math.sin(q)) for q in t] + [(r1 * math.cos(q), r1 * math.sin(q)) for q in reversed(t)], y0, y1, bevel=0)


def ring_paint(ob, B, r0, y_in, y_out):
    lib.set_mat_faces(ob, FACE, lambda c: math.hypot(c.x - B.x, c.z - C.Z_AXLE) > r0 and (abs(abs(c.y) - y_in) < .0004 or abs(abs(c.y) - y_out) < .0004))


# ------------------------------------------------------------------------------------------------ 602-00 front
def disc_front(sd, B, nm):
    a = Asm("brake_disc_f_" + sd, "Brake disc, front " + nm, "wheels", info={"Size": "282.5 x 20.5 mm", "Type": "Ventilated"}, out=(0, B.s, 0))
    R = C.DISC_F["r"]
    out = B.lathe("disc_f_outer_" + sd, [(.0535, .7005), (.0815, .7005), (.0850, .6985), (.0872, .6950), (.0880, .6880), (.0900, .6860), (R - .001, .6860), (R, .6850), (R, .6795), (.0890, .6795), (.0838, .6850), (.0815, .6920), (.0795, .6935), (.0535, .6935)],
                  seg=128, closed=True, mat=RAW, asm=a, smooth=35)
    inn = B.lathe("disc_f_inner_" + sd, [(.0890, .6720), (R, .6720), (R, .6665), (R - .001, .6655), (.0900, .6655), (.0890, .6665)], seg=128, closed=True, mat=RAW, asm=a, smooth=35)
    lib.boolean_cut(out, [lib.cyl("h", B.polar(.066, t, .68), B.polar(.066, t, .71), .0043, seg=20) for t in BETWEEN])
    ring_paint(out, B, .0915, .6860, .6860)
    ring_paint(inn, B, .0915, .6655, .6655)
    vanes("disc_f_vanes_" + sd, B, 48, .0905, R - .0006, .6718, .6797, a)
    # 2, 3, 4: five bolts hold it to the hub
    b = Asm("disc_bolts_f_" + sd, "Brake disc bolts, front " + nm, "wheels", parent=a, info={"Quantity": "5", "Size": "M 8 x 22"}, out=(0, B.s, 0))
    for k, t in enumerate(BETWEEN):
        T.bolt(f"disc_bolt_f_{sd}{k}", B.polar(.066, t, .6935), tuple(-B.n), .013, b, mat=YZ, shank=.0039, L=.0225)
        T.nut(f"disc_nut_f_{sd}{k}", B.polar(.066, t, .7060), tuple(B.n), .013, b, mat=YZ, h=.0065, bore=.0039, washer=.0070, stud=.0020)
    return a


def shield_front(sd, B, nm):
    """5: dished sheet behind the disc, cut away for the calliper, ends flared."""
    a = Asm("dust_shield_f_" + sd, "Brake dust shield, front " + nm, "wheels", out=(0, B.s, 0))
    top = [(.0310, .6260), (.0530, .6260), (.0570, .6275), (.0610, .6330), (.0650, .6352), (.0780, .6360), (.0850, .6400), (.0920, .6475), (.0980, .6500), (.1330, .6500), (.1380, .6512), (.1405, .6545)]
    sh = B.lathe("shield_f_" + sd, [(r, y + .0010) for r, y in top] + [(r, y) for r, y in reversed(top)], seg=144, closed=True, mat="black_paint", asm=a, smooth=40)
    cut = [sector(B, .0555, .2, 50, .60, .68)]
    cut += [slot(B, .0705, math.pi + math.radians(180 + 36 * k), .0270, .0095, .62, .65) for k in range(-3, 4)]
    cut += [lib.cyl("h", B.polar(.036, math.radians(60 + 120 * k), .61), B.polar(.036, math.radians(60 + 120 * k), .64), .0043, seg=20) for k in range(3)]
    lib.boolean_cut(sh, cut)
    # flaps at both ends of the cut-out lead air past the calliper
    for g in (-1, 1):
        q = math.radians(50) * g
        e, t = B.f * math.cos(q) + B.u * math.sin(q), (B.u * math.cos(q) - B.f * math.sin(q)) * -g
        r = lambda w, k, y: tuple(B.O + e * w + t * k + B.n * y)                                          # noqa: E731
        rows = [(-.0010, .6505), (.0060, .6488), (.0200, .6415), (.0265, .6400)]
        sec = [[r(w0, k, y), r(w1, k, y), r(w1, k, y - .0010), r(w0, k, y - .0010)] for (k, y), w0, w1 in zip(rows, (.0990, .1010, .1110, .1160), (.1400, .1400, .1390, .1340))]
        lib.loft(f"shield_f_flap_{sd}{g}", sec, mat="black_paint", asm=a, bevel=0)
    b = Asm("shield_bolts_f_" + sd, "Dust shield bolts, front " + nm, "wheels", parent=a, info={"Quantity": "3", "Size": "M 8 x 10"}, out=(0, B.s, 0))
    for k in range(3):
        T.bolt(f"shield_bolt_f_{sd}{k}", B.polar(.036, math.radians(60 + 120 * k), .6272), tuple(B.n), .013, b, mat=YZ, washer=.0075, shank=.0039, L=.0110)
    return a


# ------------------------------------------------------------------------------------------------ callipers
FRONT = dict(key="f", lug=(.0850, .0440), lug_y=(.6395, .6600), y=(.6385, .7085), top=.7190, bulge=.6375, disc=(.6655, .6860), slot=(.1440, .6625, .6890), well=(.0400, .0840, .6470, .7045), piston=.0240, pf=.1225,
             bolts=((.1350, .0820), (.1540, .0560)), pins=(.1600, .0280, .0035), pad=(.0385, .0965, .1400, .0072), back=.005, port=(.1290, .0600), bleed=.1230, seat=.6240,
             outline=[(.1120, .0940, .006), (.1380, .0960, .010), (.1580, .0800, .012), (.1700, .0500, .015), (.1700, -.0500, .015), (.1580, -.0800, .012), (.1380, -.0960, .010), (.1120, -.0940, .006), (.0980, -.0550, .010), (.0930, 0, .030), (.0980, .0550, .010)],
             ridge=[(.1180, .0600, .010), (.1400, .0560, .008), (.1500, .0360, .010), (.1630, .0330, .008), (.1630, -.0330, .008), (.1500, -.0360, .010), (.1400, -.0560, .008), (.1180, -.0600, .010), (.1010, -.0360, .010), (.1010, .0360, .010)])
REAR = dict(key="r", lug=(.0784, .0400), lug_y=(.6105, .6270), y=(.6105, .6790), top=.6850, bulge=.6065, disc=(.6300, .6500), slot=(.1480, .6268, .6532), well=(.0330, .0900, .6140, .6690), piston=.0190, pf=.1255,
            bolts=((.1230, .0800), (.1480, .0560)), pins=(.1560, .0230, .0030), pad=(.0310, .1030, .1430, .0052), back=.005, port=(.1290, .0580), bleed=.1180, seat=.5880,
            outline=[(.1040, .0520, .008), (.1100, .0860, .006), (.1300, .0940, .010), (.1520, .0760, .012), (.1645, .0450, .014), (.1660, 0, .030), (.1645, -.0450, .014), (.1520, -.0760, .012), (.1300, -.0940, .010), (.1100, -.0860, .006), (.1040, -.0520, .008), (.1010, 0, .030)],
            ridge=[(.1120, .0480, .008), (.1330, .0560, .008), (.1430, .0360, .008), (.1590, .0280, .008), (.1590, -.0280, .008), (.1430, -.0360, .008), (.1330, -.0560, .008), (.1120, -.0480, .008), (.1060, -.0240, .008), (.1060, .0240, .008)])


def calliper(sd, B, nm, D, disc):
    k0, front = D["key"], D["key"] == "f"
    pos = ("front " if front else "rear ") + nm
    a = Asm(f"calliper_{k0}_{sd}", "Brake calliper, " + pos, "wheels", info={"Type": "Fixed, two pistons", "Piston": f"{D['piston'] * 2000:g} mm"}, out=(0, B.s, 0))
    fl = lambda q: lib.fillet2d(q, .01, 5)                                                                       # noqa: E731
    y0, y1 = D["y"]
    obs = [B.pl("c0", fl(D["outline"]), y0, y1, bevel=.002), B.pl("c1", fl(D["ridge"]), y1 - .004, D["top"], bevel=.003)]
    pf = D["pf"]
    obs.append(lib.cyl("c2", B.p(pf, 0, y1), B.p(pf, 0, D["top"] + (.0030 if front else .0020)), D["piston"] * .74, seg=40, edge=.002))
    obs.append(lib.cyl("c3", B.p(pf, 0, D["bulge"]), B.p(pf, 0, y0 + .010), D["piston"] + .0055, seg=40, edge=.003))
    lf, lu = D["lug"]
    for g in (-1, 1):
        c0, c1 = D["lug_y"]
        obs.append(B.pl(f"c4{g}", lib.fillet2d([(lf - .0125, g * lu - .0130, .011), (lf + .030, g * lu - .0150, .002), (lf + .030, g * lu + .0150, .002), (lf - .0125, g * lu + .0130, .011)], .01, 5), c0, c1, bevel=.001))
        obs.append(lib.cyl(f"c5{g}", B.p(D["bleed"], g * .070, (y0 + D["disc"][0]) / 2), B.p(D["bleed"], g * .0985, (y0 + D["disc"][0]) / 2), .0088, seg=24))
    r, s0, s1 = D["slot"]
    wu, wf, w0, w1 = D["well"]
    mid = sum(D["disc"]) / 2
    cut = [lib.cyl("d", B.polar(0, 0, s0), B.polar(0, 0, s1), r, seg=128), B.pl("w", rect(wf, .22, -wu, wu, .004), w0, w1, bevel=0)]
    cut.append(B.pl("sp", rect(r - .004, .20, -.12, .12), mid - .0003, mid + .0003, bevel=0))                     # the joint of the two halves
    for g in (-1, 1):
        cut.append(lib.cyl("h", B.p(lf, g * lu, y0 - .02), B.p(lf, g * lu, D["lug_y"][1] + .003), .0062, seg=24))
        for f, u in D["bolts"]:
            cut.append(lib.cyl("bh", B.p(f, g * u, y1 - .0060), B.p(f, g * u, y1 + .02), .0078, seg=28))
        cut.append(lib.cyl("ph", B.p(D["pins"][0], g * D["pins"][1], y0 - .02), B.p(D["pins"][0], g * D["pins"][1], D["top"] + .02), D["pins"][2] + .0002, seg=20))
    cut += [lib.cyl("pb", B.p(pf, 0, w0 + .001), B.p(pf, 0, w0 - .0045), D["piston"], seg=64), lib.cyl("pb", B.p(pf, 0, w1 - .001), B.p(pf, 0, w1 + .0045), D["piston"], seg=64)]      # bores of the pistons
    if front:                                                                                                    # machined notch in the inner edge (photo)
        cut.append(B.pl("n", rect(.080, .1010, -.0090, .0090, .002), .7165, .74, bevel=0))
    body = T.cast(f"calliper_body_{k0}_{sd}", obs, a, CAL, voxel=.0013, it=5, cut=cut)
    for g in (-1, 1):
        for i, (f, u) in enumerate(D["bolts"]):
            T.allen(f"calliper_screw_{k0}_{sd}{g}{i}", B.p(f, g * u, y1 - .0060), tuple(B.n), .0070, a, mat="steel_dark", h=.0085)
    # brake line's port with its seat; bleeder 10 with the boot 11
    pp = B.p(*D["port"], y0)
    lib.lathe(f"calliper_port_{k0}_{sd}", [(.0052, 0), (.0092, 0), (.0092, .0022), (.0052, .0022)], origin=pp, axis=tuple(-B.n), seg=28, closed=True, mat="steel", asm=a)
    b = Asm(f"bleeder_{k0}_{sd}", "Bleeder valve, " + pos, "wheels", parent=a, out=tuple(B.u))
    p = B.p(D["bleed"], .0985, (y0 + D["disc"][0]) / 2)
    lib.cyl(f"bleeder_hex_{k0}_{sd}", T.along(p, B.u, .0010), T.along(p, B.u, .0075), .0052, seg=6, edge=.0006, mat="zinc", asm=b)
    lib.lathe(f"bleeder_{k0}_{sd}", [(0, -.012), (.0042, -.012), (.0042, .0012), (.0034, .0012), (.0034, .0110), (.0040, .0130), (.0030, .0150), (.0030, .0165), (0, .0165)], origin=p, axis=tuple(B.u), seg=20, mat="zinc", asm=b)
    lib.lathe(f"bleeder_boot_{k0}_{sd}", [(.0036, .0078), (.0068, .0078), (.0072, .0105), (.0060, .0125), (.0060, .0195), (.0042, .0220), (0, .0220)], origin=p, axis=tuple(B.u), seg=24, mat="rubber", asm=b)
    # pistons with boot and clamping ring (kit 14)
    d0, d1 = D["disc"]
    t, bk = D["pad"][3], D["back"]
    k = Asm(f"pistons_{k0}_{sd}", "Pistons and seals, " + pos, "wheels", parent=a, info={"Quantity": "2"}, out=tuple(B.f))
    for g, y, wl in ((-1, d0 - t - bk, w0), (1, d1 + t + bk, w1)):
        e = tuple(B.n * g)
        o = B.p(pf, 0, y)
        q = abs(wl - y)
        lib.lathe(f"piston_{k0}_{sd}{g}", [(D["piston"] * .62, 0), (D["piston"] - .001, 0), (D["piston"] - .0002, .001), (D["piston"] - .0002, q + .004), (0, q + .004), (0, .004), (D["piston"] * .62, .004)], origin=o, axis=e, seg=48, closed=True, mat="chrome", asm=k)
        lib.lathe(f"piston_boot_{k0}_{sd}{g}", [(D["piston"], q * .30), (D["piston"] + .0025, q * .35), (D["piston"] + .0042, q - .0004), (D["piston"], q - .0004)], origin=o, axis=e, seg=48, closed=True, mat="rubber", asm=k)
        T.clip_ring(f"piston_ring_{k0}_{sd}{g}", T.along(o, e, q - .0004), e, D["piston"] + .0040, k, w=.0008)
    # 13 pads, 12 pins with clips, cross spring
    c = Asm(f"pads_{k0}_{sd}", "Brake pads, " + pos, "wheels", parent=a, info={"Quantity": "2"}, out=tuple(B.f))
    hu, f0, f1, _ = D["pad"]
    pinf, pinu, pinr = D["pins"]
    for g, y in ((-1, d0), (1, d1)):
        lib_y = sorted((y + g * .0003, y + g * (t - .0002)))
        B.pl(f"pad_{k0}_{sd}{g}", rect(f0, f1, -hu, hu, .003), *lib_y, mat="friction", asm=c, bevel=.0012)
        q = [(f0 - .0020, -hu, .003), (f1 + .0010, -hu, .003), (pinf + .0060, -pinu - .0075, .006), (pinf + .0060, -pinu + .0085, .005), (f1 + .0030, -pinu + .0130, .004), (f1 + .0030, pinu - .0130, .004), (pinf + .0060, pinu - .0085, .005),
             (pinf + .0060, pinu + .0075, .006), (f1 + .0010, hu, .003), (f0 - .0020, hu, .003)]
        B.pl(f"pad_plate_{k0}_{sd}{g}", lib.fillet2d(q, .004, 4), *sorted((y + g * t, y + g * (t + bk))), holes=[(pinf, pinu, pinr + .0006), (pinf, -pinu, pinr + .0006)], mat="black_paint", asm=c, bevel=.0006)
    d = Asm(f"pad_pins_{k0}_{sd}", "Pad retaining pins and spring, " + pos, "wheels", parent=a, info={"Quantity": "2"}, out=tuple(B.f))
    e0, e1 = y0 - .0040, D["top"] - .0040
    for g in (-1, 1):
        lib.cyl(f"pad_pin_{k0}_{sd}{g}", B.p(pinf, g * pinu, e0 - .0030), B.p(pinf, g * pinu, e1), pinr, seg=20, edge=.0005, mat="zinc", asm=d)
        lib.cyl(f"pad_pin_head_{k0}_{sd}{g}", B.p(pinf, g * pinu, e1 - .0005), B.p(pinf, g * pinu, D["top"] + .0010), pinr + .0014, seg=20, edge=.0005, mat="zinc", asm=d)
        y = e0 - .0018
        lib.tube(f"pad_clip_{k0}_{sd}{g}", T.smooth_path([B.p(pinf - .0080, g * pinu, y), B.p(pinf + .0060, g * pinu, y), B.p(pinf + .0120, g * pinu - .0030, y), B.p(pinf + .0110, g * pinu - .0070, y), B.p(pinf + .0040, g * pinu - .0055, y),
                                                             B.p(pinf - .0040, g * pinu - .0080, y)], 4), .0006, seg=8, mat="zinc", asm=d)
    fs = pinf - pinr - .0007
    rows = [(-pinu - .0120, -.0045), (-pinu - .0070, -.0002), (-pinu + .0060, -.0002), (-.0060, .0030), (.0060, .0030), (pinu - .0060, -.0002), (pinu + .0070, -.0002), (pinu + .0120, -.0045)]
    lib.loft(f"pad_spring_a_{k0}_{sd}", [[B.p(fs + h, u, mid - .0065), B.p(fs + h, u, mid + .0065), B.p(fs + h - .0006, u, mid + .0065), B.p(fs + h - .0006, u, mid - .0065)] for u, h in rows], mat="steel_brushed", asm=d, bevel=0)
    wy = d1 - mid + t + bk * .5
    rows = [(-wy, -.0052), (-wy * .75, -.0010), (0, .0036), (wy * .75, -.0010), (wy, -.0052)]
    lib.loft(f"pad_spring_b_{k0}_{sd}", [[B.p(fs + h, -.0065, mid + y), B.p(fs + h, .0065, mid + y), B.p(fs + h + .0006, .0065, mid + y), B.p(fs + h + .0006, -.0065, mid + y)] for y, h in rows], mat="steel_brushed", asm=d, bevel=0)
    # 7, 8: M12 bolts through the ears of the knuckle / of the arm
    b = Asm(f"calliper_bolts_{k0}_{sd}", "Calliper bolts, " + pos, "wheels", parent=a, info={"Quantity": "2", "Size": "M 12 x 1.5 x 35"}, out=(0, -B.s, 0))
    for g in (-1, 1):
        T.bolt(f"calliper_bolt_{k0}_{sd}{g}", B.p(lf, g * lu, D["seat"]), tuple(-B.n), .019, b, mat=YZ, h=.0075, washer=.0105, wt=.0024, shank=.0058, L=.0330)
    return a


# ------------------------------------------------------------------------------------------------ 603-00 rear
def disc_rear(sd, B, nm):
    a = Asm("brake_disc_r_" + sd, "Brake disc, rear " + nm, "wheels", info={"Size": "290 x 20 mm", "Inside": "Drum of the parking brake"}, out=(0, B.s, 0))
    R = C.DISC_R["r"]
    out = B.lathe("disc_r_outer_" + sd, [(.0400, .7128), (.0815, .7128), (.0852, .7120), (.0885, .7098), (.0905, .7066), (.0912, .7030), (.0957, .6752), (.0982, .6738), (.0988, .6715), (.0990, .6540), (.1010, .6500), (R - .001, .6500), (R, .6490), (R, .6438), (.1000, .6438), (.0905, .6430), (.0900, .6440), (.0900, .6870), (.0868, .7005), (.0830, .7050), (.0400, .7050)],
                  seg=128, closed=True, mat=RAW, asm=a, smooth=35)
    q = [((.0508 - .0052 * math.cos(5 * (t - math.pi / 2))) * math.cos(t), (.0508 - .0052 * math.cos(5 * (t - math.pi / 2))) * math.sin(t)) for t in np.linspace(0, 2 * math.pi, 120, endpoint=False)]
    X, Z = Vector((1, 0, 0)), Vector((0, 0, 1))
    cut = [T.pl("lobes", q, tuple(B.O), X, Z, .69, .73, n=B.n, bevel=0)]
    cut += [lib.cyl("h", B.polar(.065, t, .69), B.polar(.065, t, .73), .0078, seg=28) for t in HUB_STUDS]
    for k, r in ((0, .0070), (1, .0045), (3, .0045)):                                                       # adjuster's opening, two threads for pressing the disc off
        cut.append(lib.cyl("j", B.polar(.0670, BETWEEN[k] + .22, .69), B.polar(.0670, BETWEEN[k] + .22, .73), r, seg=24))
    for k in (2, 4):
        cut.append(lib.lathe("cs", [(0, -.02), (.0033, -.02), (.0033, 0), (.0068, .0040), (.0068, .02), (0, .02)], origin=B.polar(.0670, BETWEEN[k] + .22, .7090), axis=tuple(B.n), seg=24))
    lib.boolean_cut(out, cut)
    inn = B.lathe("disc_r_inner_" + sd, [(.0990, .6362), (R, .6362), (R, .6310), (R - .001, .6300), (.1000, .6300), (.0990, .6310)], seg=128, closed=True, mat=RAW, asm=a, smooth=35)
    ring_paint(out, B, .1030, .6500, .6500)
    ring_paint(inn, B, .1030, .6300, .6300)
    vanes("disc_r_vanes_" + sd, B, 40, .1005, R - .0006, .6360, .6440, a)
    b = Asm("disc_screws_r_" + sd, "Brake disc screws, rear " + nm, "wheels", parent=a, info={"Quantity": "2", "Size": "M 6 x 12"}, out=(0, B.s, 0))
    for k in (2, 4):
        o = B.polar(.0670, BETWEEN[k] + .22, .7090)
        lib.lathe(f"disc_screw_{sd}{k}", [(0, -.0080), (.0029, -.0080), (.0029, 0), (.0062, .0034), (.0062, .0037), (.0034, .0037), (.0031, .0012), (0, .0012)], origin=o, axis=tuple(B.n), seg=24, mat="zinc", asm=b)
    return a


def parking_brake(sd, B, nm):
    s, n = B.s, B.n
    X, Z = Vector((1, 0, 0)), Vector((0, 0, 1))
    P = lambda x, z, y: (B.x + x, s * y, C.Z_AXLE + z)                                                     # noqa: E731
    m = Asm("brake_plate_" + sd, "Brake mounting plate, " + nm, "wheels", out=(0, s, 0))
    top = [(.0360, .6203), (.0520, .6203), (.0545, .6215), (.0575, .6330), (.0600, .6345), (.0770, .6345), (.0795, .6365), (.0795, .6400)]
    pt = B.lathe("brake_plate_" + sd, top + [(r - (.0020 if y > .6360 else 0), y + .0018) for r, y in reversed(top)], seg=120, closed=True, mat=YZ, asm=m, smooth=40)
    lib.boolean_cut(pt, [T.pl("a", rect(.0560, .10, -.0130, .0130), tuple(B.O), X, Z, .60, .66, n=n, bevel=0), T.pl("b", rect(-.10, -.0600, -.0100, .0100), tuple(B.O), X, Z, .60, .66, n=n, bevel=0)])
    for k in range(6):                                                                                      # pressed rests of the shoes
        t = math.radians(30 + 60 * k + (8 if k % 3 == 0 else 0))
        e, g = Vector((math.cos(t), 0, math.sin(t))), Vector((-math.sin(t), 0, math.cos(t)))
        lib.loft(f"brake_rest_{sd}{k}", [[tuple(B.O + e * (.0715 + a0 * i) + g * (b0 * j) + n * y) for i, j in ((-1, -1), (1, -1), (1, 1), (-1, 1))] for y, a0, b0 in ((.6350, .0055, .0090), (.6570, .0035, .0060))], mat=YZ, asm=m, bevel=.0008)
    # 16 shoes, 17-19 holding pins
    for g, wd in ((1, "upper"), (-1, "lower")):
        a = Asm(f"brake_shoe_{sd}_{wd}", f"Parking brake shoe, {wd}, {nm}", "wheels", parent=m, info={"Drum": "180 mm"}, out=(0, s, g))
        t = np.radians(np.linspace(22, 158, 44)) * g
        arc = lambda r, q: [(r * math.cos(x), r * math.sin(x)) for x in q]                                 # noqa: E731
        T.pl(f"shoe_lining_{sd}{g}", arc(.0890, t[2:-2]) + arc(.0848, t[2:-2][::-1]), tuple(B.O), X, Z, .6590, .6840, n=n, mat="friction", asm=a, bevel=.0005)
        T.pl(f"shoe_table_{sd}{g}", arc(.0848, t) + arc(.0826, t[::-1]), tuple(B.O), X, Z, .6585, .6845, n=n, mat="black_paint", asm=a, bevel=.0004)
        web = arc(.0828, t) + [(-.0775, g * .0262), (-.0725, g * .0262), (-.0722, g * .0225), (-.0668, g * .0225), (-.0665, g * .0262), (-.0610, g * .0280)] + arc(.0640, np.radians(np.linspace(150, 30, 24)) * g) + [(.0610, g * .0270), (.0655, g * .0205), (.0670, g * .0140), (.0760, g * .0140), (.0775, g * .0205)]
        T.pl(f"shoe_web_{sd}{g}", web, tuple(B.O), X, Z, .6690, .6730, n=n, holes=[(0, g * .0730, .0050)], mat="black_paint", asm=a, bevel=.0006)
        h = Asm(f"shoe_holder_{sd}_{wd}", f"Shoe retaining pin and spring, {wd}, {nm}", "wheels", parent=a, out=(0, s, 0))
        lib.cyl(f"shoe_pin_{sd}{g}", P(0, g * .0730, .6330), P(0, g * .0730, .6845), .0020, seg=14, mat="zinc", asm=h)
        lib.cyl(f"shoe_pin_head_{sd}{g}", P(0, g * .0730, .6318), P(0, g * .0730, .6334), .0046, seg=18, mat="zinc", asm=h)
        lib.spring(f"shoe_pin_spring_{sd}{g}", P(0, g * .0730, .6730), .0062, .0008, .0100, turns=5, axis=tuple(n), mat="zinc", asm=h)
        lib.lathe(f"shoe_cup_{sd}{g}", [(.0022, .6838), (.0062, .6838), (.0082, .6865), (.0085, .6880), (.0074, .6880), (.0056, .6850), (.0022, .6850)], origin=P(0, g * .0730, 0), axis=tuple(n), seg=28, closed=True, mat="zinc", asm=h)
    # 20, 21 adjuster between the rear ends, 22, 23 return springs, 24, 25 expander between the front ends
    d = Asm("shoe_adjuster_" + sd, "Parking brake adjuster, " + nm, "wheels", parent=m, out=(1, s, 0))
    o, y = .0715, .6710
    # 20: bush 16 x 23 with a slot for the shoe's web, 21: star wheel and slotted screw
    web_slot = lambda z0, z1: lib.box("q", C.WHEELBASE + o - .02, C.WHEELBASE + o + .02, *sorted((s * (y - .0023), s * (y + .0023))), C.Z_AXLE + z0, C.Z_AXLE + z1, bevel=0)      # noqa: E731
    lib.boolean_cut(lib.lathe("adjuster_bush_" + sd, [(0, -.0205), (.0062, -.0205), (.0068, -.0198), (.0068, -.0125), (.0080, -.0120), (.0080, .0020), (.0074, .0026), (0, .0026)], origin=P(o, 0, y), axis=(0, 0, 1), seg=36, mat="zinc", asm=d), [web_slot(-.03, -.0135)])
    lib.cyl("adjuster_thread_" + sd, P(o, 0, y), P(o, .0100, y), .0036, seg=20, mat="zinc", asm=d)
    lib.cyl("adjuster_sleeve_" + sd, P(o, .0070, y), P(o, .0098, y), .0066, seg=28, edge=.0004, mat="zinc", asm=d)
    lib.boolean_cut(lib.lathe("adjuster_screw_" + sd, [(0, .0100), (.0064, .0100), (.0068, .0106), (.0068, .0198), (.0062, .0205), (0, .0205)], origin=P(o, 0, y), axis=(0, 0, 1), seg=36, mat="zinc", asm=d), [web_slot(.0135, .03)])
    gear = [((.0092 if k % 4 < 2 else .0074) * math.cos(2 * math.pi * k / 48), (.0092 if k % 4 < 2 else .0074) * math.sin(2 * math.pi * k / 48)) for k in range(48)]
    T.pl("adjuster_wheel_" + sd, gear, P(o, .0030, y), (1, 0, 0), (0, 1, 0), 0, .0045, n=(0, 0, 1), mat="zinc", asm=d, bevel=.0003)
    e = Asm("shoe_springs_" + sd, "Parking brake return springs, " + nm, "wheels", parent=m, info={"Quantity": "2"}, out=(0, s, 0))
    for nm2, x, y2, L in (("a", .0560, .6765, .0330), ("b", -.0560, .6765, .0460)):
        lib.spring(f"return_spring_{sd}{nm2}", P(x, -L / 2, y2), .0040, .0008, L, turns=16 if nm2 == "a" else 20, axis=(0, 0, 1), mat="zinc", asm=e)
        for g in (-1, 1):
            zz = .0290
            lib.tube(f"return_hook_{sd}{nm2}{g}", T.smooth_path([P(x, g * L / 2, y2 + .0038), P(x, g * (L / 2 + .0035), y2 + .0010), P(x, g * zz, y2), P(x + math.copysign(.0045, x), g * (zz + .0030), y2 - .0010), P(x + math.copysign(.0060, x), g * (zz + .0020), y2 - .0060)], 4), .0008, seg=8, mat="zinc", asm=e)
    f = Asm("shoe_expander_" + sd, "Parking brake expander, " + nm, "wheels", parent=m, info={"Worked by": "Hand brake cable"}, out=(-1, s, 0))
    for g in (-1, 1):
        # arm: from the hinge in the middle, bent toward the plate, with a notch that takes the shoe's tongue
        c, w, yc = -.0695, .0088, .6765
        d, e = Vector((0, 0, g * .0190)) - n * .0055, None
        d.normalize()
        e = X.cross(d)
        e = e if e.dot(n) > 0 else -e
        O = Vector(P(c, g * .0058, yc))
        L = .0190 / abs(d.z) + .0010
        q = [(-w, 0), (w, 0), (w * .94, L), (.0036, L), (.0030, L - .0030), (-.0030, L - .0030), (-.0036, L), (-w * .94, L)]
        T.pl(f"expander_{sd}{g}", q, O, X, d, -.0014, .0014, n=e, mat="zinc", asm=f, bevel=.0004)
        # half of the hinge: the two arms lie on each other in the middle
        T.pl(f"expander_b_{sd}{g}", lib.rect2d(-w, w, -.0066, .0066, .0015), P(c, 0, 0), X, Z, yc - .0014 + (g > 0) * .0029, yc + .0014 + (g > 0) * .0029, n=n, holes=[(0, 0, .0030)], mat="zinc", asm=f, bevel=.0004)
    lib.spring("expander_spring_" + sd, P(-.0695, 0, .6420), .0058, .0007, .0325, turns=6, axis=tuple(n), mat="zinc", asm=f)
    # 3 protective plate with slots, 4-6 bolt, nuts and spring washers
    w = Asm("dust_shield_r_" + sd, "Brake dust shield, rear " + nm, "wheels", out=(0, s, 0))
    top = [(.0610, .6322), (.0800, .6322), (.0840, .6312), (.0900, .6225), (.0935, .6205), (.1230, .6205), (.1270, .6212), (.1285, .6235)]
    sh = B.lathe("shield_r_" + sd, [(r, y + .0010) for r, y in top] + [(r, y) for r, y in reversed(top)], seg=144, closed=True, mat="black_paint", asm=w, smooth=40)
    ang = math.atan2(B.f.z, B.f.x)
    cut = [sector(B, .03, .2, 52, .60, .66)]
    cut += [slot(B, .0790, ang + math.radians(180 + 22 * k), .0190, .0085, .60, .66) for k in range(-5, 6) if k not in (0,)]
    lib.boolean_cut(sh, cut)
    v = Asm("shield_bolts_r_" + sd, "Dust shield bolts, rear " + nm, "wheels", parent=w, info={"Quantity": "3", "Size": "M 8"}, out=(0, -s, 0))
    for k, q in enumerate((180, 62, 298)):
        o = B.polar(.0670, ang + math.radians(q), .6320)
        if k:
            T.nut(f"shield_nut_r_{sd}{k}", o, tuple(-n), .013, v, mat=YZ, h=.0060, bore=.0039, washer=.0070, stud=.0020)
        else:
            T.bolt(f"shield_bolt_r_{sd}{k}", o, tuple(-n), .013, v, mat=YZ, washer=.0070, shank=.0039, L=.0060)


def build():
    for sd, s, nm in SIDES:
        F, R = Side(0.0, s, 180), Side(C.WHEELBASE, s, ANG_R)
        shield_front(sd, F, nm)
        calliper(sd, F, nm, FRONT, disc_front(sd, F, nm))
        parking_brake(sd, R, nm)
        calliper(sd, R, nm, REAR, disc_rear(sd, R, nm))
