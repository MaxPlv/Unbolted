"""Porsche 911 SC (1983, USA): hinges, gas springs, locks and stops of the front hood and the engine lid.

Catalogue sections 803-00 and 803-05. Overall sizes of the parts are measured on the diagrams [S]
(research/porsche911_sizes/), the places on the car follow the free space of the body [E]: the diagrams give no coordinates.
"""
import numpy as np
from carkit import lib
from carkit.lib import Asm
from . import skins as K
from .body import SIDES, INNER, _pt, hexhead, screw

STEEL = "zinc"


def under(src, x, y, d):
    """z of the inner frame of a lid at (x, y): the skin moved in by d along its normal."""
    p, n = _pt(src, x, abs(y), "XY")
    return float(p[2] - d / n[2])


def web(name, pts, y0, y1, asm, holes=(), r=.006, mat=INNER):
    """Flat pressed plate in the XZ plane between y0 and y1."""
    lib.prism(name, lib.fillet2d(pts, r, 5), "XZ", min(y0, y1), max(y0, y1), holes=holes, mat=mat, asm=asm, bevel=.0008)


def gas_spring(key, label, p0, p1, sg, parent=None, out=(0, 0, 1)):
    """803-00/10 body 18 mm, rod 8 mm, flat eyes, pins with clips. p0 - the cylinder end, p1 - the rod end; pins along y."""
    a = Asm(key, label, "body", parent=parent, out=out)
    p0, p1 = np.array(p0, float), np.array(p1, float)
    L = np.linalg.norm(p1 - p0)
    d = (p1 - p0) / L
    at = lambda u: tuple(p0 + d * u)                                                         # noqa: E731
    lib.cyl(key + "_body", at(.022), at(.022 + (L - .044) * .60), .009, seg=28, edge=.0015, mat="enamel_black", asm=a)
    lib.cyl(key + "_rod", at(.022 + (L - .044) * .60), at(L - .020), .004, seg=20, mat="steel", asm=a)
    for k, (c, w) in enumerate(((p0, 1), (p1, -1))):
        lib.ring(f"{key}_eye{k}", tuple(c - [0, .004, 0]), tuple(c + [0, .004, 0]), .0085, .0042, seg=24, mat=STEEL, asm=a)
        lib.cyl(f"{key}_neck{k}", tuple(c + d * w * .008), tuple(c + d * w * .024), .0050, seg=16, mat=STEEL, asm=a)
        # pin 803-00/11 and spring clip 803-00/13
        lib.cyl(f"{key}_pin{k}", tuple(c - [0, .0075, 0]), tuple(c + [0, .0075, 0]), .0040, seg=16, edge=.0008, mat=STEEL, asm=a)
        lib.ring(f"{key}_clip{k}", tuple(c - [0, sg * .0070, 0]), tuple(c - [0, sg * .0055, 0]), .0070, .0040, seg=20, mat=STEEL, asm=a)
    return a


# ------------------------------------------------------------------------------------------------ front hood
def hood_hinges(hood):
    """803-00/4: pressed hinge L300 H151 [S], two M8 pan-head screws to the hood, bracket with three M8 bolts on the bulkhead."""
    src = K.skin("B", True)
    X0, X1 = .152, .418
    KX = (X0, .172, .345, X1)
    KZ = [under(src, x, .405, .0172) - .0018 for x in KX]
    top = lambda x: float(np.interp(x, KX, KZ))                                              # noqa: E731
    piv = (.4465, .8440)
    body = next(x for x in lib.ASSEMBLIES if x.key == "body_shell")
    for sd, s, nm in SIDES:
        a = Asm("hood_hinge_" + sd, f"Hood hinge, {nm}", "body", parent=hood, out=(0, 0, -1))
        y = .405
        # flange under the hood frame with a turned-down edge, then the triangular web with its window
        sec = [(.396, -.0022), (.428, -.0022), (.428, 0), (.396, 0)]
        lib.loft("hood_hinge_flange_" + sd, [[(x, s * v, top(x) + w) for v, w in sec] for x in KX], mat=INNER, asm=a)
        zt = lambda x: top(x) - .0022                                                        # noqa: E731
        pts = [(X0, zt(X0)), (X0, zt(X0) - .012), (.300, zt(.300) - .016), (.342, .744), (.356, .732), (.374, .738), (.4545, .834), (.4570, .850), (.4465, .8555), (X1, zt(X1)), (.345, zt(.345)), (.172, zt(.172))]
        hole = lib.fillet2d([(.336, .848), (.372, .770), (.418, .826), (.404, .852)], .008, 5)
        web("hood_hinge_web_" + sd, pts, s * y, s * (y + .0030), a, holes=[hole[::-1]])
        for k, (x, z) in enumerate(((.320, top(.320) - .020), (.3575, .7470), piv)):
            lib.ring(f"hood_hinge_boss_{sd}{k}", (x, s * (y - .0035), z), (x, s * (y + .0045), z), .0115, .0042, seg=24, mat=INNER, asm=a)
        for k, x in enumerate((.164, .372)):
            hexhead(f"hood_hinge_screw_{sd}{k}", (x, s * .4175, top(x) - .0022), (0, 0, -1), .013, a, washer=.0085)
        # fixed half on the bulkhead
        for k, q in enumerate((.3965, .4125)):
            web(f"hood_bracket_ear_{sd}{k}", [(.4690, .822), (.4690, .858), (.4425, .8545), (.4375, .8440), (.4440, .8345)], s * q, s * (q + .0025), body)
        lib.box(f"hood_bracket_{sd}", .4668, .4692, min(s * .376, s * .4415), max(s * .376, s * .4415), .778, .857, mat=INNER, asm=body, bevel=.002)
        for k, (v, z) in enumerate(((.386, .842), (.4315, .842), (.409, .792))):
            hexhead(f"hood_bracket_bolt_{sd}{k}", (.4668, s * v, z), (-1, 0, 0), .013, body, washer=.0085)
        lib.cyl("hood_hinge_pin_" + sd, (piv[0], s * .3935, piv[1]), (piv[0], s * .4185, piv[1]), .0040, seg=16, edge=.0008, mat=STEEL, asm=a)
        # gas spring 803-00/10 L320 with the spacer 803-00/12, lower end on the side wall
        p0, p1 = (.3575, s * .3905, .7470), (.1050, s * .3905, .5520)
        g = gas_spring("hood_spring_" + sd, f"Hood gas spring, {nm}", p1, p0, -s, parent=hood, out=(0, -s, 0))
        lib.ring("hood_spring_spacer_" + sd, (p0[0], s * .3955, p0[2]), (p0[0], s * .4010, p0[2]), .0130, .0042, seg=24, mat=STEEL, asm=g)
        lib.box("hood_spring_bracket_" + sd, p1[0] - .017, p1[0] + .017, min(s * .3985, s * .4275), max(s * .3985, s * .4275), p1[2] - .017, p1[2] + .017,
                mat=INNER, asm=body, bevel=.003)


def hood_lock(hood):
    """803-00/15 upper part with the striker and the safety hook, /19 lower part, /21 cover, /22 plugs, /14 rubber stops."""
    src = K.skin("B", True)
    body = next(x for x in lib.ASSEMBLIES if x.key == "body_shell")
    a = Asm("hood_lock_upper", "Hood lock, upper part", "body", parent=hood, out=(0, 0, -1))
    X0, X1 = -.7160, -.5430                                      # L194 along the slope, W44 [S]
    f = lambda x: under(src, x, 0, .0172) - .0010                                            # noqa: E731
    z0, z1 = f(X0), f(X1)
    sag = min(0, min(f(x) - (z0 + (z1 - z0) * (x - X0) / (X1 - X0)) for x in np.linspace(X0, X1, 9)))
    top = lambda x: z0 + sag + (z1 - z0) * (x - X0) / (X1 - X0)                               # noqa: E731
    n = lib.rect2d(-.022, .022, -.0025, 0, .001)
    lib.loft("hood_lock_plate", [[(x, y, top(x) + w) for y, w in n] for x in (X0, X1)], mat=STEEL, asm=a)
    for s in (-1, 1):
        lib.loft(
            f"hood_lock_side{s:+d}", [[(x, s * .0195, top(x) - .0025), (x, s * .0215, top(x) - .0025), (x, s * .0215, top(x) - .0110), (x, s * .0195, top(x) - .0110)]
                                       for x in (X0 + .012, X1 - .020)], mat=STEEL, asm=a)
    # striker: a U of round wire that drops into the latch
    x = -.6345
    lib.tube("hood_lock_striker", [(x, -.0155, top(x) - .002), (x, -.0155, .5200), (x, .0155, .5200), (x, .0155, top(x) - .002)], .0040, seg=14, fillet=.006, mat=STEEL, asm=a)
    # safety hook on its pivot, in front of the nose panel
    xh = -.6920
    lib.cyl("hood_lock_hook_pin", (xh, -.0215, top(xh) - .0075), (xh, .0215, top(xh) - .0075), .0035, seg=16, mat=STEEL, asm=a)
    zt = top(xh) - .0075
    web("hood_lock_hook", [(xh - .0065, zt + .005), (xh + .0065, zt + .005), (xh + .0060, .4890), (xh + .0130, .4830), (xh + .0185, .4900), (xh + .0225, .4880),
                           (xh + .0185, .4730), (xh + .0030, .4720), (xh - .0060, .4810)], -.0060, .0060, a, r=.003, mat=STEEL)
    for k, x in enumerate((X0 + .010, X1 - .014)):
        g = np.array([(z1 - z0) / (X1 - X0), 0, -1.0])
        hexhead(f"hood_lock_nut{k}", (x, 0, top(x) - .0025), g / np.linalg.norm(g), .010, a, washer=.0070)
    # catch bar on the nose panel for the hook
    lib.box("hood_catch", -.6745, -.6600, -.020, .020, .4950, .4985, mat=INNER, asm=body, bevel=.001)
    # lower part: two plates 117 x 56 with a guide slot, rotary catch between them
    b = Asm("hood_lock_lower", "Hood lock, lower part", "body", out=(0, 0, 1))
    P = [(-.0585, .4900), (.0585, .4900), (.0585, .5300), (.0440, .5455), (.0240, .5455), (.0195, .5140), (-.0195, .5140), (-.0240, .5455), (-.0440, .5455), (-.0585, .5300)]
    for k, x in enumerate((-.6575, -.6215)):
        lib.prism(f"hood_latch_plate{k}", lib.fillet2d(P, .004, 4), "YZ", x, x + .0025, mat=STEEL, asm=b, bevel=.0006)
    for s in (-1, 1):
        lib.cyl(f"hood_latch_spacer{s:+d}", (-.6550, s * .0400, .5200), (-.6215, s * .0400, .5200), .0080, seg=20, mat=STEEL, asm=b)
        hexhead(f"hood_latch_bolt{s:+d}", (-.6190, s * .0400, .5200), (1, 0, 0), .010, b, washer=.0075)
    lib.prism("hood_latch_catch", lib.fillet2d([(-.034, .5120), (.024, .5085), (.026, .5150), (-.012, .5155), (-.030, .5260)], .002, 3), "YZ", -.6420, -.6380, mat=STEEL, asm=b)
    lib.spring("hood_latch_spring", (-.6400, -.015, .4995), .0035, .0007, .030, turns=9, axis=(0, 1, 0), mat=STEEL, asm=b)
    lib.tube("hood_cable_sheath", [(-.6400, .0585, .5000), (-.6400, .1300, .4960), (-.6250, .3000, .4700), (-.6050, .3750, .4300)], .0025, seg=12, fillet=.04, mat="plastic_black", asm=b)
    # cover 803-00/21 on the upper edge of the nose panel, L300 W17
    nx = lambda y: -.648 - .012 * (1 - (y / .49) ** 2)                                        # noqa: E731
    c = Asm("hood_lock_cover", "Hood lock cover", "body", out=(0, 0, 1))
    Y = np.linspace(-.150, .150, 31)
    lib.loft("hood_cover_strip", [[(nx(y) - .0025, y, .5484), (nx(y) + .0125, y, .5484), (nx(y) + .0125, y, .5498), (nx(y) - .0025, y, .5498)] for y in Y], mat="plastic_black", asm=c)
    for s in (-1, 1):
        screw(f"hood_cover_screw{s:+d}", (nx(.140) + .005, s * .140, .5498), (0, 0, 1), .0038, c, mat=STEEL)
        lib.cyl(f"hood_plug{s:+d}", (nx(.170) - .0040, s * .1700, .5100), (nx(.170) + .0010, s * .1700, .5100), .0110, seg=28, edge=.0015, mat="rubber", asm=body)
        # rubber stops: 20 mm, 32 mm high, screwed into the edge
        y = .335
        zt = min(under(src, nx(y) + .004 + d, y, .0172) for d in (-.0075, 0, .0075)) - .0006
        lib.cyl(f"hood_stop_stem{s:+d}", (nx(y) + .004, s * y, .5480), (nx(y) + .004, s * y, zt - .030), .0050, seg=16, mat=STEEL, asm=body)
        lib.lathe(f"hood_stop{s:+d}", [(0, 0), (.0085, 0), (.0100, .003), (.0100, .024), (.0075, .032), (0, .032)], origin=(nx(y) + .004, s * y, zt - .032), axis=(0, 0, 1),
                  seg=28, mat="rubber", asm=body)


# ------------------------------------------------------------------------------------------------ engine lid
def lid_hinges(lid):
    """803-05/13, 14: V-shaped hinges L310 H135 and L280 H150 [S]; the gas spring 803-05/26 only on the left one."""
    src = K.skin("B")
    body = next(x for x in lib.ASSEMBLIES if x.key == "body_shell")
    y = .4240
    f = lambda x: under(src, x, y, .0275)                                                    # noqa: E731
    piv = (2.6730, .8570)
    for sd, s, nm in SIDES:
        a = Asm("lid_hinge_" + sd, f"Engine lid hinge, {nm}", "body", parent=lid, out=(0, 0, -1))
        xe = 2.955 if sd == "L" else 2.930
        U = [(x, f(x)) for x in np.linspace(2.752, xe, 8)]
        zb = .7450
        low = [(xe, U[-1][1] - .012), (2.890, f(2.890) - .030), (2.800, f(2.800) - .062), (2.752, zb + .004), (2.722, zb), (2.702, zb + .014)]
        out = [(2.6640, .8655), (2.6840, .8655), (2.7290, .7930), (2.7440, .8060)] + U + low + [(2.6630, .8480)]
        slot = lib.fillet2d([(2.800, f(2.800) - .014), (2.868, f(2.868) - .010), (2.862, f(2.862) - .024), (2.806, f(2.806) - .040)], .005, 4)
        web("lid_hinge_web_" + sd, out, s * (y - .0015), s * (y + .0015), a, holes=[slot[::-1]], r=.005)
        # turned edge along the lid and the pad with two M6 screws at its end
        lib.loft("lid_hinge_flange_" + sd, [[(x, s * (y - .0015), z), (x, s * (y - .0130), z), (x, s * (y - .0130), z - .0020), (x, s * (y - .0015), z - .0020)] for x, z in U],
                 mat=INNER, asm=a)
        for k, x in enumerate((2.922, 2.944) if sd == "L" else (2.900, 2.920)):
            zf = under(src, x, y - .008, .0185)
            lib.cyl(f"lid_hinge_pad_{sd}{k}", (x, s * (y - .008), f(x) - .001), (x, s * (y - .008), zf), .0070, seg=20, mat=INNER, asm=a)
            hexhead(f"lid_hinge_screw_{sd}{k}", (x, s * (y - .008), f(x) - .0020), (0, 0, -1), .010, a, washer=.0062)
        lib.ring("lid_hinge_eye_" + sd, (piv[0], s * (y - .005), piv[1]), (piv[0], s * (y + .005), piv[1]), .0120, .0050, seg=24, mat=INNER, asm=a)
        lib.cyl("lid_hinge_bolt_" + sd, (piv[0], s * (y - .0085), piv[1]), (piv[0], s * (y + .0125), piv[1]), .0050, seg=16, mat=STEEL, asm=a)
        hexhead("lid_hinge_nut_" + sd, (piv[0], s * (y - .0085), piv[1]), (0, -s, 0), .013, a, washer=.0085)
        web("lid_bracket_" + sd, [(2.6310, .8716), (2.6600, .8716), (2.6850, .8640), (2.6860, .8500), (2.6680, .8440), (2.6310, .8560)], s * (y + .0070), s * (y + .0095), body, r=.004)
        if sd == "L":
            q0, q1 = (2.7280, s * (y - .0180), .7620), (2.9600, s * (y - .0180), .6540)
            g = gas_spring("lid_spring", "Engine lid gas spring", q1, q0, -s, parent=lid, out=(0, 0, -1))
            lib.ring("lid_spring_spacer", (q0[0], s * (y - .0100), q0[2]), (q0[0], s * (y - .0020), q0[2]), .0130, .0042, seg=24, mat=STEEL, asm=g)
            lib.box("lid_spring_bracket", q1[0] - .014, q1[0] + .014, min(s * (y - .010), s * (y + .012)), max(s * (y - .010), s * (y + .012)), q1[2] - .014, q1[2] + .014,
                    mat=INNER, asm=body, bevel=.003)


def lid_lock(lid):
    """803-05/31 upper part (L65 H75) and /35 lower part (103 x 70 x 30) with the return spring /38; buffers /30."""
    src = K.skin("B")
    body = next(x for x in lib.ASSEMBLIES if x.key == "body_shell")
    a = Asm("lid_lock_upper", "Engine lid lock, upper part", "body", parent=lid, out=(0, 0, -1))
    x = 3.1500
    zf = min(under(src, x + d, 0, .0185) for d in (-.012, .012)) - .0010
    P = lib.fillet2d([(x - .013, -.0325), (x + .013, -.0325), (x + .013, .0325), (x - .013, .0325)], .0125, 6)
    lib.prism("lid_lock_flange", P, "XY", zf - .0030, zf, mat=STEEL, asm=a, bevel=.0006)
    lib.cyl("lid_lock_pin", (x, 0, .5860), (x, 0, zf - .003), .0060, seg=20, edge=.002, mat=STEEL, asm=a)
    lib.cyl("lid_lock_collar", (x, 0, .5960), (x, 0, .6000), .0110, seg=24, edge=.001, mat=STEEL, asm=a)
    lib.spring("lid_lock_spring", (x, 0, .6000), .0095, .0011, zf - .0030 - .6000, turns=6, mat=STEEL, asm=a)
    for s in (-1, 1):
        hexhead(f"lid_lock_bolt{s:+d}", (x, s * .0230, zf - .0030), (0, 0, -1), .010, a, washer=.0068)
    b = Asm("lid_lock_lower", "Engine lid lock, lower part", "body", out=(0, 0, 1))
    P = lib.fillet2d([(x - .044, -.0515), (x + .020, -.0515), (x + .020, .0515), (x - .044, .0515)], .006, 5)
    lib.prism("lid_latch_plate", P, "XY", .5745, .5765, holes=[lib.circle2d(x, 0, .0125)[::-1]], mat=STEEL, asm=b, bevel=.0005)
    lib.ring("lid_latch_ring", (x, 0, .5765), (x, 0, .5900), .0170, .0125, seg=36, mat=STEEL, asm=b)
    lib.box("lid_latch_slide", x - .040, x + .004, -.0300, .0300, .5690, .5735, mat=STEEL, asm=b, bevel=.0006)
    for s in (-1, 1):
        hexhead(f"lid_latch_bolt{s:+d}", (x + .010, s * .0400, .5765), (0, 0, 1), .010, b, washer=.0068)
    lib.spring("lid_latch_spring", (x - .030, .0320, .5705), .0040, .0008, .045, turns=14, axis=(0, 1, 0), mat=STEEL, asm=b)
    lib.box("lid_latch_support", x - .046, x + .018, -.0560, .0560, .5660, .5685, mat=INNER, asm=body, bevel=.001)
    for s in (-1, 1):
        # rubber buffer 26 x 31 in the corners of the lid
        xb = 3.0600
        p, n = _pt(src, xb, .330, "XY")
        n = n * [1, s, 1]
        p = np.array([xb, s * .330, p[2]]) - n * .0186
        lib.lathe(f"lid_buffer{s:+d}", [(0, 0), (.0130, 0), (.0130, -.006), (.0100, -.009), (.0110, -.026), (.0080, -.031), (0, -.031)], origin=tuple(p), axis=tuple(n),
                  seg=28, mat="rubber", asm=a)
    # nuts of the grille 803-05/8...12 on their rubber bases, inside the lid frame
    for k, (gx, gy) in enumerate(((2.6740, -.300), (2.6740, 0), (2.6740, .300), (2.9360, -.260), (2.9360, 0), (2.9360, .260))):
        p, n = _pt(src, gx, abs(gy), "XY")
        n = n * [1, 1 if gy >= 0 else -1, 1]
        p = np.array([gx, gy, p[2]]) - n * .0182
        lib.cyl(f"grille_base{k}", tuple(p), tuple(p - n * .0050), .0095, seg=24, edge=.001, mat="rubber", asm=lid)
        hexhead(f"grille_nut{k}", p - n * .0050, -n, .008, lid, washer=.0075)


def build():
    by = {a.key: a for a in lib.ASSEMBLIES}
    hood_hinges(by["hood"])
    hood_lock(by["hood"])
    lid_hinges(by["engine_lid"])
    lid_lock(by["engine_lid"])
