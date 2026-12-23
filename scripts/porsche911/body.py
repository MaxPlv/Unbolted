"""Porsche 911 SC (1983, USA): painted panels, doors, glass, seals.

The shape is surface.py, the shut lines are skins.py. Here the cut-outs become parts with thickness, hems and
fasteners. Catalogue sections: 801-30, 801-35 (fenders, roof, quarters), 803-00/05 (lids), 804-00..15 (doors),
805-00/05 (glass), 811-00 (sunroof). Bumpers, lamps and mouldings: trim.py; floor and inner panels: tub.py.
"""
import math
import bmesh
import numpy as np
from carkit import lib
from carkit.lib import Asm
from . import skins as K
from . import surface as S
from .panel import Sheet, bead, edge_line, oval, rect, region, grow, half, inter, minus, union, round_poly  # noqa: F401
from .spec import Z_SEAM_F, Z_SEAM_R, Z_SILL, Z_SILL_LOW

PAINT, INNER = "paint_body", "paint_inner"
SIDES = (("L", -1, "left"), ("R", 1, "right"))


def m_line(line, s):
    """Line of edge_line for the side s."""
    if s > 0:
        return line
    k = np.array([1, -1, 1.0])
    return tuple(a * k for a in line)


def m_sheet(sh, s):
    return sh if s > 0 else sh.mirror()


def P3(p, s):
    return (p[0], p[1] * s, p[2])


def _pt(sheet, x, z, plane="XZ", n=6):
    """Point and normal of a sheet at (x, z) or (x, y): inverse-distance mean of the nearest vertices."""
    ax = {"XZ": (0, 2), "XY": (0, 1)}[plane]
    d = np.hypot(sheet.V[:, ax[0]] - x, sheet.V[:, ax[1]] - z)
    i = np.argsort(d)[:n]
    w = 1 / (d[i] + 1e-5)
    w /= w.sum()
    p = (sheet.V[i] * w[:, None]).sum(0)
    q = (sheet.N[i] * w[:, None]).sum(0)
    q /= np.linalg.norm(q)
    # slide along the tangent plane to the exact spot
    if plane == "XZ":
        dx, dz = x - p[0], z - p[2]
        dy = -(q[0] * dx + q[2] * dz) / (q[1] if abs(q[1]) > .1 else .1)
        p = p + [dx, dy, dz]
    else:
        dx, dy = x - p[0], z - p[1]
        p = p + [dx, dy, -(q[0] * dx + q[1] * dy) / q[2]]
    return p, q


def screw(name, p, n, r, asm, mat="steel_dark", h=.0022, slot=True):
    """Oval-head cross-slot screw seen from outside: head on the surface, axis n."""
    p, n = np.array(p, float), np.array(n, float)
    lib.lathe(name, [(0, h), (r * .45, h * .93), (r * .8, h * .6), (r, 0), (r, -.001), (0, -.001)], origin=p, axis=n, seg=20,
              mat=mat, asm=asm)
    if slot:
        a = np.cross(n, [0, 0, 1.0]) if abs(n[2]) < .9 else np.cross(n, [1.0, 0, 0])
        a /= np.linalg.norm(a)
        b = np.cross(n, a)
        for u, w in ((a, b), (b, a)):
            c = p + n * (h * .93)
            q = [c + u * i * r * .55 + w * j * r * .10 + n * k * .0004 for k in (-1, 1) for i, j in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
            lib.loft(name + "_slot", [[tuple(v) for v in q[:4]], [tuple(v) for v in q[4:]]], mat="enamel_black", asm=asm)


def hexhead(name, p, n, af, asm, mat="zinc", h=.005, washer=0.0):
    """Hexagon-head bolt (af - across flats) with an optional washer radius."""
    p, n = np.array(p, float), np.array(n, float)
    t = .0015 if washer else 0
    if washer:
        lib.cyl(name + "_w", p, p + n * t, washer, seg=20, mat=mat, asm=asm)
    lib.lathe(name, [(0, h), (af * .46, h), (af / math.sqrt(3), h * .82), (af / math.sqrt(3), 0), (0, 0)], origin=p + n * t, axis=n,
              seg=6, mat=mat, asm=asm, smooth=25)


# ------------------------------------------------------------------------------------------------ shell
def build_shell():
    a = Asm("body_shell", "Body shell", "body", info={"Construction": "Steel unibody, hot-dip galvanized"}, out=(0, 0, 1))
    lower = lambda P: (P[:, 2] < 1.0) | (np.abs(P[:, 1]) > .30)                                 # noqa: E731
    K.shell().solid("shell_skin", PAINT, a, thick=.0011, flange=.014, inner=INNER, flange_if=lower)
    # door sills between the wheel arches, 801-30/31
    for sd, s, _ in SIDES:
        q = K.skin("R").cut(lambda P: P[:, 2] - Z_SILL + .001).cut(lambda P: .39 - P[:, 0]).cut(lambda P: P[:, 0] - 1.90)
        q = q.without(K.arches)
        m_sheet(q, s).solid("sill_" + sd, PAINT, a, thick=.0012, flange=.018, inner=INNER)
    # drip rail: black anodised strip on the roof edge from the pillar foot to the engine lid's corner, 801-20/19
    t, v, G = S.grid()
    j = int(np.argmin(np.abs(v - 3)))
    i = np.flatnonzero((t >= 4.10) & (t <= 8.02))
    P = G[i, j]
    T = np.gradient(P, axis=0)
    T /= np.linalg.norm(T, axis=1, keepdims=True)
    up = G[i, j - 2] - P
    N = np.cross(T, up)
    N /= np.linalg.norm(N, axis=1, keepdims=True)
    N[N[:, 1] < 0] *= -1
    N = N * .55 + np.array([0, .8, .1])
    N /= np.linalg.norm(N, axis=1, keepdims=True)
    O = np.cross(N, T)
    O /= np.linalg.norm(O, axis=1, keepdims=True)
    O[O[:, 2] < 0] *= -1
    prof = [(-.0050, -.004), (-.0050, .0042), (-.0036, .0070), (-.0016, .0078), (-.0008, .0060), (.0012, .0036), (.0034, .0030),
            (.0046, .0010), (.0046, -.004)]
    line = (P, N, O)
    for sd, s, _ in SIDES:
        bead("drip_rail_" + sd, m_line(line, s), prof, PAINT, a, closed=False)
    return a


# ------------------------------------------------------------------------------------------------ fenders
def build_fenders(shell):
    f = K.fender()
    fl = f.without(grow(K.flap, .0018)).mirror()
    no_lamp = lambda P: np.hypot(P[:, 0] - K.LC[0], P[:, 2] - K.LC[2]) > .16                     # noqa: E731
    out = {}
    for sd, s, nm in SIDES:
        a = Asm("fender_" + sd, "Front fender, " + nm, "body", info={"Attached": "Bolted to the body"}, out=(-.25, s, .35))
        sh = f if s > 0 else fl
        sh.solid("fender_skin_" + sd, PAINT, a, thick=.0011, flange=.016, inner="underseal", flange_if=no_lamp)
        # headlamp casing welded into the fender, D250, 120 deep: 801-30/26
        c, n = np.array(P3(K.LC, s)), np.array([K.LN[0], 0, K.LN[2]])
        lib.lathe("lamp_casing_" + sd, [(.1262, .0005), (.1235, -.002), (.1190, -.012), (.1165, -.060), (.1050, -.100), (.060, -.120),
                                        (0, -.120), (0, -.1212), (.0607, -.1212), (.1060, -.1010), (.1177, -.0605), (.1202, -.012),
                                        (.1240, -.004)], origin=c, axis=n, seg=72, closed=True, mat=PAINT, asm=a)
        out[sd] = a
    # body-coloured piping between fender and body is hidden; the fender bolts (32 x BZ 6,3 x 19) show with the lid open
    row = S.row(2, .3, 2.85, 18)
    for sd, s, nm in SIDES:
        for k in range(1, 17):
            p = row[k]
            hexhead(f"fender_bolt_{sd}{k}", (p[0], s * (p[1] - .020), p[2] - .0230), (0, 0, 1), .010, out[sd], mat=PAINT, washer=.009, h=.0030)
    # sealing strap 801-30/4 (25 x 2) on the body flange under the fender, and piping 801-30/5 (bead 5 mm) in the joint
    # between the fender and the cowl
    H = S.row(2, 0, 3, 80)
    x = np.linspace(-.610, .440, 60)
    y, z = np.interp(x, H[:, 0], H[:, 1]), np.interp(x, H[:, 0], H[:, 2])
    joint = edge_line(K.skin("R"), K.cowl, .01)
    for sd, s, nm in SIDES:
        u = Asm("fender_seal_" + sd, "Fender joint seal, " + nm, "body", out=(-.2, s * .7, .5))
        lib.loft("fender_strap_" + sd, [[(q, s * (v + b), w + c) for b, c in ((.0065, -.0224), (.0215, -.0220), (.0215, -.0200), (.0065, -.0204))]
                                        for q, v, w in zip(x, y, z)], mat="rubber", asm=u)
        bead("fender_piping_" + sd, m_line(joint, s), [(-K.g / 2 + (K.g / 2 - .0001) * math.cos(q), -.0026 + .0025 * math.sin(q)) for q in np.linspace(0, 2 * math.pi, 14, endpoint=False)],
             "rubber", u, pick=lambda P: (P[:, 0] > .452) & (P[:, 0] < .792) & (np.abs(P[:, 1]) > .600) & (np.abs(P[:, 1]) < .700) & (P[:, 2] > .85))
    # fuel flap, left fender only: 801-30/12
    a = Asm("fuel_flap", "Fuel filler flap", "body", parent=out["L"], out=(0, -.5, 1))
    K.fender().cut(K.flap).mirror().solid("fuel_flap_skin", PAINT, a, thick=.0011, flange=.008, inner=INNER)
    p, n = _pt(f, .245, .690, "XY")
    lib.box("flap_hinge", .284, .334, -.664, -.640, p[2] - .0265, p[2] - .008, mat=INNER, asm=a, bevel=.002)
    for k in range(3):                                      # screws M5 x 10 and torsion spring 801-30/13, 14; the latch with its rubber
        hexhead(f"flap_screw{k}", (.292 + .017 * k, -.664, p[2] - .018), (0, -1, 0), .008, a, washer=.0050, h=.003)
    lib.spring("flap_spring", (.262, -.652, p[2] - .022), .0085, .0016, .020, turns=5, axis=(1, 0, 0), mat="steel", asm=a)
    t = Asm("fuel_tray", "Filler neck rubber boot", "body", parent=out["L"], out=(0, -.3, 1))
    tray = K.skin("R").cut(grow(K.flap, .012)).offset(-.060).mirror()
    tray.solid("fuel_tray_base", "rubber", t, thick=.002, flange=.002)
    wall = K.skin("R").cut(grow(K.flap, .012)).mirror()
    P, N, O = edge_line(wall, step=.012)
    bead("fuel_tray_wall", (P, N, O), [(0, -.0165), (-.0025, -.0165), (-.0025, -.0610), (0, -.0610)], "rubber", t)
    # latch 801-30/24 (W39) with buffer 25 (16 x 19); its place under the rear edge of the flap is an estimate [E]
    q, _ = _pt(f, .384, .680, "XY")
    lib.box("flap_latch", .374, .394, -.6995, -.6605, q[2] - .062, q[2] - .0215, mat="zinc", asm=t, bevel=.0015)
    lib.cyl("flap_buffer", (.384, -.680, q[2] - .0215), (.384, -.680, q[2] - .0046), .008, seg=24, edge=.002, mat="rubber", asm=t)
    c = np.array([.325, -.680, .800])
    lib.lathe("fuel_cap", [(0, .030), (.026, .030), (.031, .026), (.033, .010), (.033, 0), (.040, -.002), (.040, -.010), (0, -.010)],
              origin=c, axis=(0, -.25, 1), seg=36, mat="enamel_red", asm=t)
    lib.box("fuel_cap_grip", .297, .353, -.6935, -.6815, .823, .842, mat="enamel_red", asm=t, bevel=.004, rot=("X", 14))
    return out


# ------------------------------------------------------------------------------------------------ lids
def build_hood():
    a = Asm("hood", "Front hood", "body", info={"Opens": "Forward hinged at the windshield, luggage and fuel tank below"},
            out=(-.2, 0, 1))
    src = K.skin("B", True)
    sh = src.cut(grow(K.hood, -K.g))
    slot = region(round_poly([(.398, -.30), (.398, .241, .004), (.431, .264, .004), (.431, -.30)], 0, 5), "XY", sym=True)
    sh.without(slot).solid("hood_skin", PAINT, a, thick=.0010, flange=.011, inner=INNER)
    # stamped inner frame: rim and a cross brace, seen when the hood comes off
    rim = src.cut(grow(K.hood, -.016))
    pock = []
    for x0, x1, y0, y1 in ((-.62, -.30, .035, .375), (-.22, .10, .035, .425), (.17, .345, .035, .480)):
        pock.append(region(round_poly([(x0, y0), (x1, y0), (x1, y1 + (x1 - x0) * .12), (x0, y1)], .05, 8), "XY", sym=True))
    fr = rim.offset(-.016).flip()
    for q in pock:
        fr = fr.without(q)
    fr.solid("hood_frame", INNER, a, thick=.0010, flange=.0135)
    # air inlet for the ventilation: three pieces of black mesh in a frame at the rear edge
    v = Asm("hood_vent", "Fresh-air intake grille", "body", parent=a, out=(0, 0, 1))
    base = src.cut(grow(slot, .0005))
    base.offset(-.006).solid("hood_vent_mesh", "plastic_black", v, thick=.0015, flange=.004)
    P, N, O = edge_line(src, grow(slot, .001), .012, pick=lambda q: -abs(q[:, 0].mean() - .4175))
    bead("hood_vent_frame", (P, N, O), rect(-.001, .0032, -.008, .0012, .0008), "plastic_black", v)
    for y0 in (-.0840, .0840):
        src.cut(slot).cut(half(1, y0 - .005)).cut(half(1, y0 + .005, -1)).offset(-.0005).solid(f"hood_vent_bar{y0:+.2f}", "plastic_black", v, thick=.004, flange=.005)
    for k in range(5):
        x = .4045 + k * .0048
        src.cut(slot).cut(half(0, x - .0008)).cut(half(0, x + .0008, -1)).offset(-.0035).solid(f"hood_vent_wire{k}", "plastic_black", v, thick=.0015, flange=.002)
    for k in range(66):
        y = -.2535 + k * .507 / 65
        src.cut(slot).cut(half(1, y - .0008)).cut(half(1, y + .0008, -1)).offset(-.0035).solid(f"hood_vent_wirey{k}", "plastic_black", v, thick=.0015, flange=.002)
    build_crest(a)
    return a


def build_crest(hood):
    """810-00/1: enamelled crest 70 x 50 on a pad, two nuts below."""
    a = Asm("hood_crest", "Hood crest", "body", parent=hood, out=(-.3, 0, 1))
    src = K.skin("B", True)
    c, n = _pt(src, -.672, 0.0, "XY", 4)
    n = np.array([n[0], 0, n[2]]) / np.hypot(n[0], n[2])
    u = np.array([0, 1.0, 0])                         # to the car's right = to the left for the one looking at it
    w = np.array([n[2], 0, -n[0]])                    # up the hood
    if w[2] < 0:
        w = -w
    H, B = .035, .0255

    def shield(k=1.0):
        q = [(-1, .72), (-.86, .86), (-.60, .93), (-.30, .95), (0, 1.0), (.30, .95), (.60, .93), (.86, .86), (1, .72), (1.0, .2),
             (.93, -.25), (.72, -.62), (.40, -.87), (0, -1.0), (-.40, -.87), (-.72, -.62), (-.93, -.25), (-1.0, .2)]
        return [(x * B * k, z * H * k) for x, z in q]

    def plate(name, pts, h0, h1, mat, bulge=.0022):
        """prism on the curved badge: height grows to the middle."""
        def at(x, z, h):
            r2 = (x / B) ** 2 + (z / H) ** 2
            return tuple(c + u * x + w * z + n * (h + bulge * (1 - min(r2, 1))))
        import bmesh
        bm = bmesh.new()
        top = [bm.verts.new(at(x, z, h1)) for x, z in pts]
        bot = [bm.verts.new(at(x, z, h0)) for x, z in pts]
        cx, cz = np.mean(pts, 0)
        vc = bm.verts.new(at(cx, cz, h1))
        vb = bm.verts.new(at(cx, cz, h0))
        m = len(pts)
        for i in range(m):
            j = (i + 1) % m
            bm.faces.new((top[i], top[j], vc))
            bm.faces.new((bot[j], bot[i], vb))
            bm.faces.new((bot[i], bot[j], top[j], top[i]))
        return lib.obj_from_bm(name, bm, mat=mat, asm=a, smooth=35)
    plate("crest_pad", shield(1.06), .0002, .0014, "rubber")
    plate("crest_body", shield(1.0), .0010, .0036, "gold")
    # quarters: red-black stripes upper left / lower right (as seen), antlers in the other two
    def quarter(sx, sz):
        pts = [(sx * .06 * B, sz * (.74 if sz > 0 else .06) * H)]
        return pts
    for sx, sz in ((1, 1), (-1, -1)):
        for k in range(3):
            z0 = (.62 - k * .24) if sz > 0 else (-.16 - k * .24)
            z1 = z0 - .13
            f = lambda z: (.86 if z > -.2 else .86 - (-.2 - z) * .95)                              # noqa: E731
            x0 = .10 if not (abs(z0) < .42) else .44
            q = [(sx * x0 * B, z0 * H), (sx * f(z0) * B, z0 * H), (sx * f(z1) * B, z1 * H), (sx * x0 * B, z1 * H)]
            plate(f"crest_stripe{sx}{sz}{k}", q, .003, .0042, "enamel_red" if k % 2 == 0 else "enamel_black")
    for sx, sz in ((-1, 1), (1, -1)):
        for k in range(3):
            z0 = (.60 - k * .20) if sz > 0 else (-.18 - k * .20)
            f = .82 if z0 > -.2 else .82 - (-.2 - z0) * .95
            x0 = .10 if not (abs(z0) < .42) else .46
            q = [(sx * x0 * B, z0 * H), (sx * f * B, (z0 + .03) * H), (sx * f * B, (z0 - .02) * H), (sx * x0 * B, (z0 - .05) * H)]
            plate(f"crest_antler{sx}{sz}{k}", q, .003, .0041, "enamel_black")
    plate("crest_top", [(-.72 * B, .70 * H), (-.72 * B, .84 * H), (.72 * B, .84 * H), (.72 * B, .70 * H)], .003, .0040, "gold")
    inner = [(x * .40, z * .44 + .02 * H) for x, z in shield(1.0)]
    plate("crest_heart", inner, .003, .0050, "gold")
    horse = [(-.10, -.26), (-.02, -.10), (-.14, .02), (-.16, .16), (-.06, .30), (.02, .33), (.10, .24), (.04, .18), (.10, .06), (.20, .10),
             (.14, -.04), (.10, -.14), (.14, -.28), (.06, -.28), (.02, -.16), (-.02, -.28)]
    plate("crest_horse", [(x * B, (z + .02) * H) for x, z in horse], .0045, .0058, "enamel_black", .0022)


def build_lid():
    a = Asm("engine_lid", "Engine lid", "body", info={"Grille": "Cooling air for the engine enters here"}, out=(.35, 0, 1))
    src = K.skin("B")
    sh = src.cut(grow(K.lid, -K.g))
    sh.without(K.grille).solid("lid_skin", PAINT, a, thick=.0010, flange=.012, inner=INNER)
    fr = src.cut(grow(K.lid, -.017)).without(grow(K.grille, .004)).offset(-.017).flip()
    pk = region(round_poly([(2.965, .04), (3.105, .04), (3.105, .335), (2.965, .375)], .04, 8), "XY", sym=True)
    fr.without(pk).solid("lid_frame", INNER, a, thick=.0010, flange=.0145)
    # grille 803-05/6: black frame, 14 fins standing proud of the skin, lengthwise stays
    v = Asm("lid_grille", "Engine lid grille", "body", parent=a, out=(.3, 0, 1))
    P, N, O = edge_line(src, K.grille, .010, pick=lambda q: -abs(q[:, 0].mean() - 2.80))
    bead("grille_frame", (P, N, O), [(-.0025, .0004), (-.0020, .0024), (.0010, .0032), (.0060, .0026), (.0070, .0010), (.0070, -.012),
                                     (.0048, -.012), (.0045, .0002)], "plastic_black", v)
    hole = grow(K.grille, -.004)
    for k in range(14):
        x = 2.7055 + k * .01485
        s = src.cut(hole).cut(half(0, x)).cut(half(0, x + .0050, -1))
        s.offset(.0052).solid(f"grille_fin{k}", "plastic_black", v, thick=.0014, flange=.0135)
        if k < 13:
            s = src.cut(hole).cut(half(0, x + .0085)).cut(half(0, x + .0105, -1))
            s.offset(-.0090).solid(f"grille_low{k}", "plastic_black", v, thick=.0014, flange=.004)
    for y in (-.40, -.24, -.08, .08, .24, .40):
        src.cut(hole).cut(half(1, y - .004)).cut(half(1, y + .004, -1)).offset(-.0065).solid(f"grille_stay{y:+.2f}", "plastic_black", v, thick=.0018, flange=.008)
    grille_mesh(src, hole, v)
    build_badge(a, src)
    return a


def grille_mesh(src, hole, asm):
    """Expanded metal under the fins [F photo 79]: zigzag strands 1.6 wide, diamonds about 16 x 15."""
    V = src.V[hole(src.V) < 0]
    mon = lambda x, y: np.stack([(x - 2.8) ** i * y ** (2 * j) for i in range(4) for j in range(4)], -1)       # noqa: E731
    co = np.linalg.lstsq(mon(V[:, 0], V[:, 1]), V[:, 2], rcond=None)[0]
    vs, fs = [], []
    y = np.arange(-.448, .4481, .008)
    for r in range(28):
        x = 2.700 + r * .00745 + .0037 * np.where((np.arange(len(y)) + r) % 2, 1, -1)
        P = np.stack([x, y, mon(x, y) @ co - .0130], 1)
        ok = hole(P + [0, 0, .013]) < -.001
        for i in np.flatnonzero(ok[:-1] & ok[1:]):
            d = P[i + 1] - P[i]
            w = np.array([-d[1], d[0], 0]) / np.hypot(d[0], d[1]) * .0008
            n = len(vs)
            for q in (P[i], P[i + 1]):
                vs += [q - w, q + w, q + w - [0, 0, .0012], q - w - [0, 0, .0012]]
            fs += [(n + a, n + (a + 1) % 4, n + 4 + (a + 1) % 4, n + 4 + a) for a in range(4)] + [(n, n + 3, n + 2, n + 1), (n + 4, n + 5, n + 6, n + 7)]
    bm = bmesh.new()
    vv = [bm.verts.new(tuple(map(float, q))) for q in vs]
    for f in fs:
        bm.faces.new([vv[i] for i in f])
    lib.obj_from_bm("grille_mesh", bm, mat="plastic_black", asm=asm, smooth=0)


# "911 SC": outlines in letter cells, two lines of slab letters as on the car (262 x 46 over all) [F]
# 810-00/2 "911 SC" [F photo 81]: outlines in mm, left edge and upper edge of the plate = 0; 911 is one piece with
# bridges between the digits, SC stands lower and overlaps the last digit
BADGE = [
    [(0, 0), (49, 0), (49, -5), (62.5, -5), (62.5, 0), (95, 0), (95, -5), (108, -5), (108, 0), (141.5, 0), (141.5, -14), (119, -14), (119, -22.5),
     (108, -22.5), (108, -10), (95, -10), (95, -22.5), (62.5, -22.5), (62.5, -10), (49, -10), (49, -22.5), (0, -22.5), (0, -16), (32, -16), (32, -11.5), (0, -11.5)],
    [(120, -15), (190.5, -15), (190.5, -21), (146, -21), (146, -23), (190.5, -23), (190.5, -38.5), (120, -38.5), (120, -31.5), (160, -31.5), (160, -28.5), (120, -28.5)],
    [(191.7, -15), (262, -15), (262, -22), (213, -22), (213, -31.5), (262, -31.5), (262, -38.5), (191.7, -38.5)]]


def build_badge(lid, src):
    a = Asm("lid_badge", "Model badge", "body", parent=lid, out=(.5, 0, 1))
    cx, cy = 2.993, .0                                   # just below the grille, a little left of the plate's middle [F]
    p, n = _pt(src, cx, .001, "XY", 6)
    n = np.array([n[0], 0, n[2]]) / np.hypot(n[0], n[2])
    w = np.array([-n[2], 0, n[0]])                       # up the lid
    if w[2] < 0:
        w = -w
    u = np.array([0, 1.0, 0])                            # to the right for the one standing behind the car
    for k, o in enumerate(BADGE):
        q = [(-.131 + y / 1000, z / 1000 + .0193) for y, z in o]
        ob = lib.prism(f"badge_{k}", q, plane="XY", d0=0, d1=.0034, bevel=.0004, mat="trim_black", asm=a)
        if ob:
            for vtx in ob.data.vertices:
                x, y, z = vtx.co
                P0 = p + u * x + w * y
                drop = _sag(src, P0[0], P0[1], P0[2], n)
                vtx.co = tuple(P0 + n * (z + drop + .0002))
    return a


def _sag(src, x, y, z, n):
    """Height of the skin over the badge plane at (x, y)."""
    p, q = _pt(src, x, y, "XY", 6)
    return (p[2] - z) * n[2] / max(q[2] * n[2] + q[0] * n[0], .2) * 1.0


# ------------------------------------------------------------------------------------------------ doors
def door_outer():
    return K.skin("R").cut(grow(K.door, -K.g))


def build_doors():
    R = K.skin("R")
    d = door_outer()
    out = {}
    # inner panel: stamped sheet with the openings of diagram 804-00/1
    holes = [round_poly([(1.03, .438), (1.45, .452), (1.52, .56), (1.03, .545)], .050, 8),
             round_poly([(1.40, .700), (1.60, .705), (1.62, .800), (1.40, .795)], .042, 8),
             round_poly([(.80, .455), (.92, .455), (.92, .570), (.80, .570)], .0565, 10),
             round_poly([(.63, .440), (.74, .440), (.74, .555), (.63, .555)], .054, 10),
             round_poly([(.70, .69), (.84, .70), (.84, .80), (.70, .79)], .015, 5),
             round_poly([(1.02, .66), (1.045, .66), (1.045, .81), (1.02, .81)], .010, 5),
             round_poly([(1.12, .60), (1.32, .60), (1.32, .63), (1.12, .63)], .012, 5)]
    inn = R.cut(grow(K.door, -.013)).cut(half(2, .872, -1)).offset(-.0700)
    for q in holes:
        inn = inn.without(region(q, "XZ"))
    rim = grow(K.door, -.024)
    inn = inn.flip()
    for sd, s, nm in SIDES:
        a = Asm("door_" + sd, "Door, " + nm, "body", out=(0, s, .05))
        m_sheet(d, s).solid("door_skin_" + sd, PAINT, a, thick=.0010, flange=.012, inner=INNER)
        m_sheet(inn, s).solid("door_inner_" + sd, PAINT, a, thick=.0010, flange=.0590, flange_if=lambda P: rim(P) > 0)
        out[sd] = a
        # weather strip on the outer belt line and the black moulding, 804-05/10 and 13: L1100 x 12
        line = _belt_line(R)
        bead("belt_moulding_" + sd, m_line(line, s), [(-.0070, -.002), (-.0066, .0016), (-.0030, .0034), (.0020, .0036), (.0052, .0026),
                                                       (.0058, -.001), (.0058, -.010), (.0040, -.010), (.0036, -.002)], "trim_black", a, closed=False)
        bead("belt_seal_" + sd, m_line(line, s), oval(.0032, .0052, 10, .0078, -.0055), "rubber", a, closed=False)
        _hinges(a, sd, s)
        build_window(a, sd, s, nm, R)
        build_handle(a, sd, s, nm, d)
        build_mirror(a, sd, s, nm, R)
    return out


def _belt_line(R):
    """Along the upper edge of the door skin, O upward."""
    P, N, O = edge_line(R.cut(K.door), step=.010)              # O points away from the door skin: up
    m = (P[:, 2] > .868) & (P[:, 0] > .615) & (P[:, 0] < 1.701)
    P, N, O = P[m], N[m], O[m]
    i = np.argsort(P[:, 0])
    return P[i], N[i], O[i]


def _hinges(a, sd, s):
    """804-00/2: two hinge arms at the front edge, pins 804-00/4, three M8 bolts each."""
    for k, z in enumerate((.735, .425)):
        y = .700
        lib.box(f"hinge_{sd}{k}", .492, .5335, s * (y - .010), s * (y + .012), z - .030, z + .030, mat=INNER, asm=a, bevel=.004)
        lib.cyl(f"hinge_pin_{sd}{k}", (.4965, s * y, z - .045), (.4965, s * y, z + .045), .0055, seg=16, edge=.001, mat="zinc", asm=a)
        lib.ring(f"hinge_eye_{sd}{k}", (.4965, s * y, z - .030), (.4965, s * y, z + .030), .0115, .0056, seg=20, mat=INNER, asm=a)
        lib.box(f"hinge_plate_{sd}{k}", .533, .600, s * (y - .016), s * (y - .012), z - .035, z + .035, mat=INNER, asm=a, bevel=.002)
        for x, dz in ((.550, .020), (.550, -.020), (.585, 0)):
            hexhead(f"hinge_bolt_{sd}{k}{dz:+.2f}", (x, s * (y - .016), z + dz), (0, -s, 0), .013, a, washer=.009)


def build_window(door, sd, s, nm, R):
    """804-15/1 black aluminium frame, 805-00/6..9 vent glass and door glass, 804-15/2 guide channel, seals."""
    a = Asm("window_frame_" + sd, "Window frame, " + nm, "body", parent=door, out=(0, .3 * s, 1))
    fr = R.cut(grow(K.frame, -.0005)).without(K.vent).without(K.main).offset(.0020)
    m_sheet(fr, s).solid("frame_" + sd, "trim_black", a, thick=.0018, flange=.021, inner="trim_black")
    # legs of the frame inside the door
    for x0, x1, z1 in ((1.0315, .985, .60), (1.6965, 1.590, .52)):
        p0, _ = _pt(R, x0 if x0 < 1.5 else 1.6955, .8925)
        p1, n1 = _pt(R, x1, z1)
        q = p1 - n1 * .045
        lib.tube(f"frame_leg_{sd}{x0:.1f}", [P3(p0 - [0, .014, 0], s), P3((p0 + q) / 2 + [0, .012, 0], s), P3(q, s)], .0085, seg=8, mat="trim_black", asm=a)
    # guide channel (felt) on three sides of the door glass
    P, N, O = edge_line(R, K.main, .008, pick=lambda q: -abs(q[:, 0].mean() - 1.42) - 5 * (len(q) < 60))
    top = lambda q: q[:, 2] > .906                                                                  # noqa: E731
    bead("glass_channel_" + sd, m_line((P, N, O), s), rect(-.001, .0036, -.012, .0002, .001), "rubber", a, pick=top)
    # vent window 805-00/6, 7
    v = Asm("vent_glass_" + sd, "Vent window, " + nm, "body", parent=door, out=(-.3, s, .3))
    m_sheet(R.cut(grow(K.vent, -.0035)).offset(-.0045), s).solid("vent_pane_" + sd, "glass", v, thick=.0040, flange=.0040)
    P, N, O = edge_line(R, K.vent, .008, pick=lambda q: -abs(q[:, 0].mean() - 1.02) - 5 * (len(q) < 40))
    bead("vent_seal_" + sd, m_line((P, N, O), s), rect(-.001, .0062, -.012, .0012, .0018), "rubber", v)
    # door glass 805-00/9 in its lifter rail 805-00/11
    g = Asm("door_glass_" + sd, "Door glass, " + nm, "body", parent=door, out=(0, .35 * s, 1))
    low = region(round_poly([(1.0565, .8995), (1.690, .8995), (1.660, .8450), (1.040, .8450)], .004, 4), "XZ", where=K.side)
    pane = R.cut(union(grow(K.main, -.0012), low)).offset(-.0070)
    m_sheet(pane, s).solid("door_pane_" + sd, "glass", g, thick=.0040, flange=.0040)
    P, N = zip(*[_pt(R, x, .852) for x in np.linspace(1.085, 1.610, 24)])
    P, N = np.array(P), np.array(N)
    bead("lifter_rail_" + sd, m_line((P, N, np.tile([0, 0, 1.0], (24, 1))), s), rect(-.030, .004, -.0145, -.0035, .001), "zinc", g, closed=False)
    return a


def build_handle(door, sd, s, nm, d):
    """804-00/16: black lever handle 200 x 45 over the recess, the lock button at its rear end [F photo 16, 14]."""
    a = Asm("door_handle_" + sd, "Outer door handle, " + nm, "body", parent=door, out=(0, s, .1))
    z, x0, x1 = .7615, 1.4660, 1.6660
    y = [(_pt(d, x, z)[0][1], x) for x in (x0 + .010, 1.560, x1 - .018)]
    f = lambda x: np.interp(x, [y[0][1], y[2][1]], [y[0][0], y[2][0]])                              # noqa: E731
    secs = []
    for k, (x, h, t, off) in enumerate(((x0, .0050, .0060, .0135), (x0 + .004, .0085, .0100, .0140), (x0 + .016, .0100, .0125, .0155),
                                        (x0 + .050, .0105, .0125, .0205), (1.560, .0110, .0130, .0230), (x1 - .062, .0125, .0145, .0220),
                                        (x1 - .046, .0165, .0185, .0190), (x1 - .024, .0185, .0200, .0185), (x1 - .008, .0165, .0180, .0180),
                                        (x1, .0100, .0110, .0180))):
        c = f(x) + off
        secs.append([(x, s * (c + t * .62 * np.cos(q) * (abs(np.cos(q)) ** -.25 if abs(np.cos(q)) > .02 else 1)),
                      z + h * np.sin(q) * (abs(np.sin(q)) ** -.25 if abs(np.sin(q)) > .02 else 1)) for q in np.linspace(0, 2 * np.pi, 24, endpoint=False)])
    lib.loft("handle_lever_" + sd, secs, mat="plastic_black", asm=a, smooth=50)
    lib.lathe("handle_button_" + sd, [(0, .0052), (.0085, .0050), (.0098, .0036), (.0098, -.004), (0, -.004)],
              origin=(x1 - .024, s * (f(x1 - .024) + .0300), z), axis=(0, s, 0), seg=28, mat="chrome", asm=a)
    lib.box("handle_key_" + sd, x1 - .0252, x1 - .0228, s * (f(x1 - .024) + .0340), s * (f(x1 - .024) + .0356), z - .0045, z + .0045, mat="enamel_black", asm=a, bevel=0)
    for k, (x, w, h) in enumerate(((x0 + .014, .028, .017), (x1 - .024, .059, .039))):
        p, n = _pt(d, x, z)
        lib.box(f"handle_pad_{sd}{k}", x - w / 2, x + w / 2, s * (p[1] - .0030), s * (p[1] + .0030), z - h / 2, z + h / 2, mat="rubber", asm=a, bevel=.002)
        lib.cyl(f"handle_foot_{sd}{k}", (x, s * (p[1] + .001), z), (x, s * (p[1] + .017), z), .0075 if k == 0 else .0145, seg=20, mat="plastic_black", asm=a)
    return a


def build_mirror(door, sd, s, nm, R):
    """Outside mirror in body colour, black rim round the glass; sizes off photos 16 (side: x 672..804, z 880..993,
    foot down to z 817) and 32 (front: 175 wide) [F]."""
    a = Asm("mirror_" + sd, "Outside mirror, " + nm, "body", parent=door, out=(-.2, s, .3))
    p, n = _pt(R, .722, .832)
    y0 = p[1]
    base = region(round_poly([(.676, .8150), (.768, .8180), (.764, .8500), (.678, .8500)], .010, 5), "XZ", where=K.side)
    m_sheet(R.cut(grow(base, .002)).offset(.0010), s).solid("mirror_pad_" + sd, "rubber", a, thick=.0020, flange=.0020)

    def oct_(x0, x1, z0, z1, y, tilt=0.0, r=.012):
        """rounded section of the foot in the plane y = const (tilted by z)."""
        return [(x, s * (y + (z - z0) * tilt), z) for x, z in lib.fillet2d([(x0, z0, r), (x1, z0, r), (x1, z1, r), (x0, z1, r)], r, 6)]
    lib.loft("mirror_foot_" + sd, [oct_(.676, .768, .8150, .8500, y0 - .004, -.25), oct_(.676, .766, .8160, .8520, y0 + .012, -.25),
                                   oct_(.677, .752, .8200, .8740, y0 + .030, .0), oct_(.678, .742, .8300, .8930, y0 + .046, .15),
                                   oct_(.681, .742, .8500, .9050, y0 + .064, .25, .010), oct_(.688, .745, .8850, .9100, y0 + .088, .25, .008)],
             mat=PAINT, asm=a, smooth=60)
    cy, z0, z1 = y0 + .116, .8800, .9930

    def ring_(x, k, kz=1.0, dz=0.0):
        c = (z0 + z1) / 2 + dz
        h = (z1 - z0) / 2
        q = lib.fillet2d([(-.087 * k, -h * kz, .014 * k), (.080 * k, -h * .86 * kz, .024 * k), (.088 * k, h * .92 * kz, .024 * k), (-.074 * k, h * kz, .020 * k)], .02, 7)
        return [(x, s * (cy + u), c + v) for u, v in q]
    lib.loft("mirror_head_" + sd, [ring_(.6735, .62, .55, -.008), ring_(.6755, .80, .74, -.006), ring_(.6810, .905, .87, -.003), ring_(.6930, .965, .945),
                                   ring_(.7150, .995, .985), ring_(.7400, 1.0, 1.0), ring_(.7740, 1.0, 1.0)], mat=PAINT, asm=a, smooth=60)
    lib.loft("mirror_rim_" + sd, [ring_(.7738, .995, .99), ring_(.7750, 1.015, 1.02), ring_(.7980, 1.015, 1.02), ring_(.8035, .985, .98), ring_(.8030, .90, .88),
                                  ring_(.7960, .885, .86)], mat="plastic_black", asm=a, smooth=40)
    lib.loft("mirror_glass_" + sd, [ring_(.7930, .888, .863), ring_(.7985, .888, .863)], mat="reflector", asm=a, smooth=30)
    return a


# ------------------------------------------------------------------------------------------------ fixed glass
def build_glass():
    B, R = K.skin("B"), K.skin("R")
    mid = lambda x: (lambda q: -abs(q[:, 0].mean() - x))                                            # noqa: E731
    # windshield 805-00/1: laminated, 1320 x 585; rubber 805-00/2; black trim halves 805-00/3, 4 with clips 5
    a = Asm("windshield", "Windshield", "body", info={"Glass": "Laminated safety glass"}, out=(-.6, 0, 1))
    B.cut(grow(K.windshield, -.012)).offset(-.0020).solid("ws_pane", "glass", a, thick=.0050, flange=.0050)
    sl = Asm("windshield_seal", "Windshield seal", "body", parent=a, out=(-.6, 0, 1))
    line = edge_line(B, K.windshield, .010, pick=mid(.78))
    bead("ws_rubber", line, [(-.0075, .0008), (-.0060, .0030), (-.0010, .0050), (.0060, .0052), (.0130, .0040), (.0190, .0008), (.0195, -.0015), (.0135, -.0018),
                             (.0125, -.0072), (.0190, -.0085), (.0150, -.0130), (.0020, -.0140), (-.0030, -.0120), (-.0015, -.0012)], "rubber", sl)
    tr = Asm("windshield_trim", "Windshield trim", "body", parent=a, out=(-.6, 0, 1))
    bead("ws_trim", line, [(.0010, .0046), (.0020, .0070), (.0050, .0082), (.0085, .0078), (.0108, .0060), (.0112, .0044)], "trim_black", tr)
    trim_covers("ws", line, [(.0004, .0046), (.0014, .0076), (.0048, .0089), (.0088, .0085), (.0114, .0065), (.0118, .0044)], tr)
    # rear window 805-00/12..15, heated
    b = Asm("rear_window", "Rear window", "body", info={"Glass": "Tempered, electrically heated"}, out=(.6, 0, 1))
    pane = B.cut(grow(K.rear_glass, -.014)).offset(-.0035)
    pane.solid("rw_pane", "glass", b, thick=.0040, flange=.0040)
    for k in range(13):
        x = 2.075 + k * .0385
        q = pane.cut(half(0, x)).cut(half(0, x + .0011, -1)).cut(lambda P: np.abs(P[:, 1]) - .425)
        q.offset(-.0044).obj(f"rw_heater{k}", "copper", b)
    sl = Asm("rear_window_seal", "Rear window seal", "body", parent=b, out=(.6, 0, 1))
    line = edge_line(B, K.rear_glass, .010, pick=mid(2.30))
    bead("rw_rubber", line, [(-.0075, .0008), (-.0060, .0032), (-.0010, .0054), (.0070, .0056), (.0150, .0040), (.0220, .0000), (.0225, -.0025), (.0155, -.0028),
                             (.0145, -.0080), (.0210, -.0095), (.0160, -.0140), (.0020, -.0150), (-.0030, -.0130), (-.0015, -.0012)], "rubber", sl)
    tr = Asm("rear_window_trim", "Rear window trim", "body", parent=b, out=(.6, 0, 1))
    bead("rw_trim", line, [(.0020, .0050), (.0030, .0075), (.0062, .0088), (.0100, .0082), (.0125, .0062), (.0128, .0046)], "trim_black", tr)
    trim_covers("rw", line, [(.0014, .0050), (.0024, .0081), (.0060, .0095), (.0103, .0089), (.0131, .0067), (.0134, .0046)], tr)
    # rear side windows 805-05/1..3
    line = edge_line(R, K.quarter, .008, pick=mid(2.0))
    for sd, s, nm in SIDES:
        c = Asm("quarter_glass_" + sd, "Rear side window, " + nm, "body", out=(.2, s, .3))
        m_sheet(R.cut(grow(K.quarter, -.013)).offset(-.0035), s).solid("qg_pane_" + sd, "glass", c, thick=.0040, flange=.0040)
        bead("qg_rubber_" + sd, m_line(line, s), [(-.0050, .0006), (-.0035, .0026), (.0010, .0042), (.0080, .0044), (.0150, .0030), (.0205, -.0005), (.0205, -.0028),
                                                   (.0145, -.0032), (.0138, -.0080), (.0200, -.0092), (.0150, -.0125), (.0010, -.0130), (-.0012, -.0012)], "rubber", c)
        # trim 805-05/3 covers the top, the tip and the bottom; along the pillar its place is taken by the moulding 7
        front = lambda P: P[:, 0] - (1.7235 + (P[:, 2] - .8895) * .4226)                            # noqa: E731
        ln = m_line(line, s)
        bead("qg_trim_" + sd, ln, [(.0008, .0038), (.0016, .0060), (.0045, .0072), (.0085, .0068), (.0106, .0052), (.0108, .0038)], "trim_black", c,
             pick=lambda P: front(P) > .0120)
        bead("qg_cover_" + sd, ln, [(.0002, .0038), (.0010, .0066), (.0043, .0079), (.0088, .0075), (.0112, .0057), (.0114, .0038)], "trim_black", c,
             pick=lambda P: (front(P) > .0120) & (front(P) < .0420) & (P[:, 2] < .95))              # corner cover 805-05/6
        pillar_moulding(R, sd, s, nm, c)


def trim_covers(name, line, prof, asm):
    """805-00/5: covers of the joints of the two trim halves, 20 x 14, at the top and at the bottom of the car's centre line."""
    P, N, O = line
    x = P[np.abs(P[:, 1]) < .02][:, 0]
    m = (x.min() + x.max()) / 2
    for k, f in enumerate((lambda q: q[:, 0] < m, lambda q: q[:, 0] > m)):
        i = np.flatnonzero((np.abs(P[:, 1]) < .3) & f(P))
        i = i[np.argsort(P[i, 1])]
        y = np.linspace(-.010, .010, 5)
        q = [np.stack([np.interp(y, P[i, 1], A[i, j]) for j in range(3)], 1) for A in (P, N, O)]
        bead(f"{name}_trim_cover{k}", q, prof, "trim_black", asm, closed=False)


def pillar_moulding(R, sd, s, nm, parent):
    """805-05/7 with the sealing strap 8: black moulding on the pillar between the door frame and the rear side window.
    No body colour is seen there [F photos 2, 14, 16]."""
    a = Asm("pillar_moulding_" + sd, "Door pillar moulding, " + nm, "body", parent=parent, out=(0, s, .2))
    prof = [(0, -.0025), (0, .0056), (.06, .0068), (.14, .0068), (.22, .0060), (.85, .0066), (1, .0056), (.99, .0047), (.34, .0047), (.30, .0011), (.008, .0011), (.008, -.0025)]     # the lip hides the body's edge in the gap
    secs = []
    for t in np.linspace(0, 1, 24):
        zl, zr = .8868 + (1.1725 - .8868) * t, .8868 + (1.1640 - .8868) * t
        A = np.array([1.7045 + (zl - .8845) * .3997 + .0016, zl])            # the door frame's edge plus the gap
        B = np.array([1.7235 + (zr - .8895) * .4226 + .0095, zr])            # over the outer half of the rubber
        sec = []
        for u, h in prof:
            x, z = A + (B - A) * u
            p, n = _pt(R, x, z)
            sec.append(P3(p + n * h, s))
        secs.append(sec)
    lib.loft("pillar_moulding_skin_" + sd, secs, mat="trim_black", asm=a, smooth=40)


# ------------------------------------------------------------------------------------------------ sunroof
def build_sunroof():
    B = K.skin("B")
    a = Asm("sunroof", "Sunroof panel", "body", info={"Drive": "Electric"}, out=(0, 0, 1))
    B.cut(grow(K.sunroof, -.0005)).solid("sunroof_skin", PAINT, a, thick=.0010, flange=.014, inner=INNER)
    P, N, O = edge_line(B.cut(grow(K.sunroof, -.0005)), step=.012)
    bead("sunroof_seal", (P, N, O), oval(.0022, .0045, 8, .0010, -.0070), "rubber", a)
    B.cut(grow(K.sunroof, -.030)).offset(-.020).flip().solid("sunroof_liner", "plastic_white", a, thick=.003, flange=.004)


# ------------------------------------------------------------------------------------------------ seals on the shell
def build_seals(shell):
    B, R = K.skin("B"), K.skin("R")
    # luggage compartment seal 803-00/2: a hollow profile on the edge of the opening, all round
    a = Asm("hood_seal", "Hood seal", "body", out=(-.2, 0, 1))
    P, N, O = edge_line(B.cut(grow(K.hood, .001)), step=.012)
    bead("hood_seal_profile", (P, N, O), [(-.012, -.0300), (-.012, -.0170), (-.0085, -.0128), (-.0035, -.0135), (-.0010, -.0170), (-.0020, -.0210), (-.0060, -.0225),
                                          (-.0060, -.0300)], "rubber", a)
    a = Asm("lid_seal", "Engine lid seal", "body", out=(.35, 0, 1))
    P, N, O = edge_line(B.cut(grow(K.lid, .001)), step=.012)
    bead("lid_seal_profile", (P, N, O), [(-.012, -.0300), (-.012, -.0180), (-.0085, -.0138), (-.0035, -.0140), (-.0010, -.0180), (-.0060, -.0225), (-.0060, -.0300)],
         "rubber", a, pick=lambda q: q[:, 0] < 3.05)
    # door seals 804-00/24 round the opening (hollow), 804-00/25 the sealing rail under the drip rail
    ring = R.cut(grow(K.door_all, .001))
    P, N, O = edge_line(ring, step=.010)
    for sd, s, nm in SIDES:
        a = Asm("door_seal_" + sd, "Door seal, " + nm, "body", out=(0, s, .1))
        bead("door_seal_profile_" + sd, m_line((P, N, O), s), [(-.013, -.0320), (-.013, -.0190), (-.0090, -.0140), (-.0040, -.0140), (-.0010, -.0185), (-.0060, -.0235), (-.0060, -.0320)],
             "rubber", a)
        bead("door_rail_" + sd, m_line((P, N, O), s), [(-.0010, -.0010), (.0018, -.0010), (.0018, -.0125), (-.0010, -.0125)], "rubber", a,
             pick=lambda q: q[:, 2] > .905)


def build():
    sh = build_shell()
    build_fenders(sh)
    build_hood()
    build_lid()
    build_doors()
    build_glass()
    build_sunroof()
    build_seals(sh)
