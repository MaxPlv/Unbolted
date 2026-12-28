"""Porsche 911 SC (1983, USA): seat belts, front automatic ones (catalogue 812-00) and lap belts in the rear (812-05).

Front: reel behind the side trim at the foot of the B-pillar, webbing up through the rosette, over the guide loop under its cover and down to the sill;
both buckles stand on the tunnel behind the hand brake, their rods share one bellows. Webbing 46 mm wide [P: FMVSS 209].
"""
import math
import bpy
import numpy as np
from mathutils import Vector
from mathutils.bvhtree import BVHTree
from carkit import lib
from carkit.lib import Asm
from . import kit as T
from . import soft as Q
from .body import INNER
from .controls import PInk
from .rear_seats import cushion_top, floor_z

W, TH = .0460, .0012
ROSETTE = (1.7860, .6480, .7030)                                    # slot in the ledge of the side trim (trims.py cuts the hole there)
LOOP = (1.7780, .5443, 1.1080)                                      # bolt of the guide loop on the B-pillar
LN = np.array([0, -math.cos(.235), -math.sin(.235)])                # inward normal of the pillar there (right side)
REEL = (1.7900, .7000, .6060)
ANCHOR = (1.6300, .6260, .2850)                                     # lower fitting on the sill
BUCKLE_X = 1.4750


def web(name, P, Wd, asm, k=8, w=W, t=TH, mat="webbing", over=None):
    """Belt webbing along P; Wd - direction of its width at every point (or one for all)."""
    P = np.asarray(P, float)
    flat = Wd is None                                               # lying flat: the width is level and square to the run
    Wd = np.asarray((1, 0, 0) if flat else Wd, float)
    if Wd.ndim == 1:
        Wd = np.repeat(Wd[None], len(P), 0)
    M = np.array(T.smooth_path(P, k)) if k else P
    D = np.array(T.smooth_path(Wd, k)) if k else Wd
    tg = np.gradient(M, axis=0)
    tg /= np.linalg.norm(tg, axis=1, keepdims=True)
    if flat:
        D = np.stack([-tg[:, 1], tg[:, 0], 0 * tg[:, 0]], 1)
    D = D - (D * tg).sum(1, keepdims=True) * tg
    D /= np.linalg.norm(D, axis=1, keepdims=True)
    if over is not None:                                            # lies on the cushion: never below its cover
        for i, (m, d) in enumerate(zip(M, D)):
            h = [over.ray_cast(Vector(m + d * u + np.array([0, 0, .2])), Vector((0, 0, -1)))[0] for u in np.linspace(-w / 2, w / 2, 7)]
            q = [p.z for p in h if p is not None]
            if q:
                M[i, 2] = max(M[i, 2], max(q) + .0014)
        M[1:-1, 2] = np.maximum(M[1:-1, 2], (M[:-2, 2] + M[2:, 2]) / 2)
    N = np.cross(tg, D)
    sec = [(-w / 2, -t / 2), (w / 2, -t / 2), (w / 2, t / 2), (w / 4, t * .62), (0, t * .5), (-w / 4, t * .62), (-w / 2, t / 2)]
    return lib.loft(name, [[tuple(m + d * u + n * v) for u, v in sec] for m, d, n in zip(M, D, N)], mat=mat, asm=asm)


def _y(p, s):
    return (p[0], s * p[1], p[2])


def tongue(name, c, down, wide, asm):
    """Latch plate: chromed plate with a slot for the webbing and a hole for the latch, black plastic grip."""
    d, w = Vector(down).normalized(), Vector(wide).normalized()
    pts = [(-.0290, -.0140), (.0290, -.0140), (.0290, .0080), (.0130, .0140), (.0130, .0400), (-.0130, .0400), (-.0130, .0140), (-.0290, .0080)]
    T.pl(f"{name}_plate", pts, c, w, d, -.0010, .0010, holes=[[(-.0240, -.0095), (.0240, -.0095), (.0240, -.0050), (-.0240, -.0050)], [(-.0060, .0230), (.0060, .0230), (.0060, .0330), (-.0060, .0330)]],
         r=.0030, mat="chrome", asm=asm, bevel=.0003)
    T.pl(f"{name}_grip", [(-.0300, -.0010), (.0300, -.0010), (.0300, .0090), (.0150, .0150), (-.0150, .0150), (-.0300, .0090)], c, w, d, -.0042, .0042, r=.0030, mat="dash_plastic", asm=asm, bevel=.0012)


def front(sd, s):
    a = Asm(f"belt_front_{sd}", "Front seat belt", "interior", info={"Webbing": "46 mm", "Type": "Three-point, inertia reel"}, out=(0, -s, 0))
    X = np.array([1.0, 0, 0])
    lx, ly, lz = LOOP
    # slot bar of the loop: 34 mm below the bolt, off the pillar
    n = LN * [1, s, 1]
    dn = np.array([0, s * math.sin(.235), -math.cos(.235)])
    bar = np.array([lx, s * ly, lz]) + dn * .0340 + n * .0090
    rx, ry, rz = ROSETTE
    ex, ey, ez = REEL
    # shoulder part: reel - rosette - loop
    P = [(ex, s * (ey - .0180), ez + .0040), (ex - .001, s * (ry + .0180), rz - .050), (rx, s * ry, rz), (rx - .001, s * (ry - .020), rz + .080), (lx + .002, s * (ly + .040), .960),
         tuple(bar - n * .0052 + np.array([0, 0, -.045])), tuple(bar - n * .0046)]
    web(f"bf_web_reel_{sd}", P, X, a)
    # over the bar
    arc = [bar + (-n * math.cos(t) - dn * math.sin(t)) * .0046 for t in np.linspace(0, math.pi, 13)]
    web(f"bf_web_turn_{sd}", arc, X, a, k=0)
    # free part: hangs from the loop to the sill, the latch plate rests on a button above the fitting
    ax, ay, az = ANCHOR
    FP = [tuple(bar + n * .0046), (lx - .006, s * (ly + .012), 1.000), (lx - .040, s * (.5850), .820), (1.7020, s * .6020, .640), (1.6580, s * .6060, .460), (ax + .004, s * (ay - .0150), az + .060), (ax, s * (ay - .0100), az + .0250)]
    D = [X, X, X + [0, 0, .10], X + [0, 0, .26], X + [0, 0, .22], X + [0, 0, .08], X]
    web(f"bf_web_free_{sd}", FP, D, a)
    M = np.array(T.smooth_path(FP, 8))
    i = int(np.argmin(np.abs(M[:, 2] - .5400)))
    d = M[i + 1] - M[i - 1]
    wd = np.cross(np.cross(d, X), d)
    tongue(f"bf_tongue_{sd}", tuple(M[i] - d / np.linalg.norm(d) * -.0060), d, wd, a)
    lib.cyl(f"bf_stop_{sd}", tuple(M[i + 6] + np.array([0, -s * .0032, 0])), tuple(M[i + 6] + np.array([0, s * .0032, 0])), .0055, seg=24, edge=.0008, mat="dash_plastic", asm=a)

    # guide loop: plate with an eye, wire frame round the webbing
    def L(u, v, w):
        return tuple(np.array([lx, s * ly, lz]) + X * u + dn * v + n * w)
    T.pl(f"bf_loop_plate_{sd}", [(-.0130, -.0130), (.0130, -.0130), (.0330, .0200), (-.0330, .0200)], L(0, 0, .0040), X, dn, -.0012, .0012, holes=[(0, 0, .0062)], r=.0070, n=n, mat="enamel_black", asm=a)
    lib.tube(f"bf_loop_bar_{sd}", [L(-.0290, .0180, .0045), L(-.0330, .0220, .0060), L(-.0330, .0340, .0090), L(.0330, .0340, .0090), L(.0330, .0220, .0060), L(.0290, .0180, .0045)], .0030, seg=14, fillet=.0040, mat="enamel_black", asm=a)
    b = Asm(f"belt_guide_{sd}", "Belt guide cover", "interior", info={"Fixed with": "7/16 in bolt"}, parent=a, out=(0, -s, 0))
    T.bolt(f"bg_bolt_{sd}", L(0, 0, .0080), n, .0175, b, "zinc_yellow", h=.0070, washer=.0112, shank=.0055, L=.030)
    lib.ring(f"bg_washer_{sd}", L(0, 0, .0002), L(0, 0, .0026), .0105, .0058, seg=28, mat="zinc", asm=b)
    # cover 15A: arched shell over the bolt, open below; strip 15B closes it towards the pillar
    arch = lambda a_, b_, v0, v1, r_: Q.resample(np.array([p for p in lib.fillet2d([(-a_, v1 + .05), (-a_, v1), (-b_, v0), (b_, v0), (a_, v1), (a_, v1 + .05)], r_, 8) if p[1] <= v1 + .0002]), .002)   # noqa: E731
    out, inn = arch(.0685, .0400, -.0420, .0250, .0180), arch(.0530, .0290, -.0270, .0250, .0130)
    n_ = 60
    out, inn = [np.stack([np.interp(np.linspace(0, 1, n_), np.linspace(0, 1, len(q)), q[:, c]) for c in (0, 1)], 1) for q in (out, inn)]
    secs = [[L(*(i_ + (o_ - i_) * q), w) for q, w in ((0, .0010), (1, .0010), (1, .0190), (.93, .0232), (.75, .0258), (.45, .0262), (.18, .0245), (0, .0205))] for o_, i_ in zip(out, inn)]
    lib.loft(f"bg_cover_{sd}", secs, mat="dash_plastic", asm=b, smooth=50)
    T.pl(f"bg_strip_{sd}", [(-.0640, .0060), (-.0560, .0060), (-.0500, .0190), (.0500, .0190), (.0560, .0060), (.0640, .0060), (.0610, .0250), (-.0610, .0250)], L(0, 0, 0), X, dn, .0006, .0036, n=n,
         mat="dash_plastic", asm=b)

    # reel 1 with its support 24, bolt 10 and washer 11
    r = Asm(f"belt_reel_{sd}", "Inertia reel", "interior", info={"Fixed with": "1 bolt on the support"}, parent=a, out=(0, -s, 0))
    o = lambda u, v, w: (ex + u, s * (ey + v), ez + w)                                                                # noqa: E731
    lib.cyl(f"br_spool_{sd}", o(-.0240, 0, 0), o(.0240, 0, 0), .0195, seg=40, edge=.0010, mat="webbing", asm=r)
    for e in (-1, 1):
        lib.prism(f"br_side_{sd}{e:+d}", [(u, v) for u, v in lib.rect2d(-.0270, .0270, -.0300, .0270, .008)], "XY", 0, .0022, mat="zinc", asm=r)
    lib.lathe(f"br_cap_{sd}", [(0, 0), (.0260, 0), (.0270, .0010), (.0270, .0190), (.0240, .0230), (0, .0230)], origin=o(.0272, 0, 0), axis=(1, 0, 0), seg=44, mat="dash_plastic", asm=r)
    lib.lathe(f"br_spring_{sd}", [(0, 0), (.0240, 0), (.0250, .0010), (.0250, .0110), (.0225, .0130), (0, .0130)], origin=o(-.0272, 0, 0), axis=(-1, 0, 0), seg=44, mat="dash_plastic", asm=r)
    T.pl(f"br_support_{sd}", [(-.0240, -.0420), (.0240, -.0420), (.0240, .0250), (-.0240, .0250)], o(0, .0300, 0), (1, 0, 0), (0, 0, 1), 0, .0025, holes=[(0, -.0320, .0056), [(-.016, -.012), (-.010, -.012), (-.010, .014), (-.016, .014)], [(.010, -.012), (.016, -.012), (.016, .014), (.010, .014)]],
         n=(0, s, 0), r=.004, mat="enamel_black", asm=r)
    T.pl(f"br_support_foot_{sd}", [(-.0240, 0), (.0240, 0), (.0240, .0200), (-.0240, .0200)], o(0, .0325, .0250), (1, 0, 0), (0, s, 0), -.0025, 0, holes=[(0, .0110, .0045)], n=(0, 0, 1), r=.003, mat="enamel_black", asm=r)
    T.bolt(f"br_bolt_{sd}", o(0, .0290, -.0320), (0, -s, 0), .0170, r, "zinc_yellow", h=.0065, washer=.0110, shank=.0054, L=.030)
    return a


def fix_reel_sides():
    """Side plates of the reels are cut flat; turn them upright across the car."""
    import bpy
    from mathutils import Matrix
    for sd, s in (("L", -1), ("R", 1)):
        for e in (-1, 1):
            ob = bpy.data.objects[f"br_side_{sd}{e:+d}"]
            M = Matrix(((0, 0, 1), (0, 1, 0), (-1, 0, 0))).to_4x4()
            M.translation = Vector((REEL[0] + (.0250 if e > 0 else -.0272), s * REEL[1], REEL[2]))
            ob.data.transform(M)


def rosette(sd, s, parent):
    a = Asm(f"belt_rosette_{sd}", "Belt rosette", "interior", info={"Fixed with": "2 screws, speed nuts"}, parent=parent, out=(0, 0, 1))
    x, y, z = ROSETTE
    o = (x, s * y, z)
    slot = lib.rect2d(-.0255, .0255, -.0032, .0032, .0030, 5)
    T.pl(f"bz_rosette_{sd}", lib.rect2d(-.0365, .0365, -.0130, .0130, .0127, 10), o, (1, 0, 0), (0, 1, 0), .0004, .0036, holes=[slot, (.0305, 0, .0022), (-.0305, 0, .0022)], mat="dash_plastic", asm=a, bevel=.0010)
    for e in (-1, 1):
        T.allen(f"bz_screw_{sd}{e:+d}", (x + e * .0305, s * y, z + .0034), (0, 0, 1), .0036, a, mat="enamel_black", h=.0016)
        lib.box(f"bz_nut_{sd}{e:+d}", x + e * .0305 - .0055, x + e * .0305 + .0055, s * y - .0060, s * y + .0060, z - .0062, z - .0050, mat="zinc", asm=a, bevel=.0003)
    return a


def anchor(sd, s, parent):
    """Lower fitting on the sill: eye, bolt 5 under the cap 6, washers 7, 8 and 9."""
    a = Asm(f"belt_anchor_{sd}", "Belt sill fitting", "interior", info={"Fixed with": "7/16 in bolt, washers"}, parent=parent, out=(0, -s, 0))
    x, y, z = ANCHOR
    o = lambda v: (x, s * (y - v), z)                                                                                 # noqa: E731
    lib.ring(f"ba_washer9_{sd}", o(-.0010), o(.0010), .0105, .0058, seg=28, mat="zinc", asm=a)
    lib.ring(f"ba_washer8_{sd}", o(.0010), o(.0030), .0165, .0058, seg=32, mat="zinc", asm=a)
    lib.ring(f"ba_washer7_{sd}0", o(.0030), o(.0045), .0110, .0058, seg=28, mat="zinc", asm=a)
    T.pl(f"ba_eye_{sd}", [(-.0140, -.0140), (.0140, -.0140), (.0280, .0190), (.0280, .0330), (-.0280, .0330), (-.0280, .0190)], o(.0045), (1, 0, 0), (0, 0, 1), 0, .0026, holes=[(0, 0, .0060), [(-.0240, .0220), (.0240, .0220), (.0240, .0275), (-.0240, .0275)]],
         n=(0, -s, 0), r=.0080, mat="enamel_black", asm=a)
    lib.ring(f"ba_washer7_{sd}1", o(.0071), o(.0086), .0110, .0058, seg=28, mat="zinc", asm=a)
    T.bolt(f"ba_bolt_{sd}", o(.0086), (0, -s, 0), .0170, a, "zinc_yellow", h=.0060, shank=.0054, L=.030)
    lib.lathe(f"ba_cap_{sd}", [(0, .0098), (.0100, .0094), (.0128, .0075), (.0135, .0040), (.0135, 0), (.0122, 0), (.0122, .0040), (.0110, .0066), (0, .0076)], origin=o(.0074), axis=(0, -s, 0), seg=40, mat="dash_plastic", asm=a)
    return a


def buckle_head(name, c, up, wide, asm, L=.0700, w0=.0135, w1=.0215, th=.0115):
    """Buckle: black case widening upwards, red press button in the end, slot for the latch plate."""
    u, w = Vector(up).normalized(), Vector(wide).normalized()
    n = w.cross(u)
    c = Vector(c)
    secs = []
    for q, k, t in ((0, w0 * .9, th * .70), (.0030, w0, th * .82), (.0200, w0 * 1.05, th * .9), (L - .0040, w1, th), (L, w1 - .0018, th - .0018)):
        secs.append([tuple(c + u * q + w * a_ + n * b_) for a_, b_ in T.rounded(k, t, 5, 32)])
    lib.loft(f"{name}_case", secs, mat="dash_plastic", asm=asm, smooth=50)
    e = c + u * L
    T.pl(f"{name}_button", lib.rect2d(-w1 + .0045, w1 - .0045, -.0068, .0022, .0014), tuple(e), w, n, -.0040, .0016, mat="buckle_red", asm=asm, bevel=.0008)
    T.pl(f"{name}_slot", lib.rect2d(-.0145, .0145, .0050, .0080, .0008), tuple(e), w, n, -.0030, .0004, mat="board_black", asm=asm)
    return e, w, n


def press(name, e, w, n, u, asm, h=.0052):
    """PRESS on the button."""
    k = PInk(Vector(e) + u * .0017, w, n, u)
    k.text("PRESS", 0, -.0023, h, "gauge_white", bold=True)
    k.make(name, asm)


def buckles():
    a = Asm("belt_buckles", "Front belt buckles", "interior", info={"Fixed with": "2 bolts 7/16 in at the tunnel"}, out=(0, 0, 1))
    x = BUCKLE_X
    zt = float(floor_z(x, 0.0))
    for sd, s in (("L", -1), ("R", 1)):
        foot = Vector((x, s * .0145, zt + .0260))
        top = Vector((x + .0080, s * .0420, zt + .1420))
        d = (top - foot).normalized()
        T.pl(f"bb_fork_{sd}", [(-.0125, -.0125), (.0125, -.0125), (.0110, .0200), (-.0110, .0200)], tuple(foot), (1, 0, 0), (0, 0, 1), -.0014, .0014, holes=[(0, 0, .0060)], n=(0, s, 0), r=.008, mat="zinc", asm=a)
        lib.tube(f"bb_rod_{sd}", [tuple(foot + Vector((0, 0, .0120))), tuple(foot + Vector((0, 0, .0260))), tuple(top - d * .004), tuple(top + d * .010)], .0045, seg=16, fillet=.012, mat="zinc", asm=a)
        T.bolt(f"bb_bolt_{sd}", tuple(foot + Vector((0, s * .0045, 0))), (0, s, 0), .0170, a, "zinc_yellow", h=.0065, shank=.0054, L=.0160)
        for j, (p, q) in enumerate(((.0014, .0030), (.0030, .0045))):
            lib.ring(f"bb_washer_{sd}{j}", tuple(foot + Vector((0, s * p, 0))), tuple(foot + Vector((0, s * q, 0))), .0105, .0058, seg=28, mat="zinc", asm=a)
        lib.ring(f"bb_washer_{sd}2", tuple(foot - Vector((0, s * .0034, 0))), tuple(foot - Vector((0, s * .0014, 0))), .0105, .0058, seg=28, mat="zinc", asm=a)
        w = Vector((1, 0, 0))
        w = (w - d * w.dot(d)).normalized()
        e, w, n = buckle_head(f"bb_{sd}", top, d, w, a)
        press(f"bb_press_{sd}", e, w, n, d, a)
    b = Asm("belt_buckle_boot", "Buckle bellows", "interior", info={"Material": "Rubber"}, parent=a, out=(0, 0, 1))
    # bellows 17: flat flange with cut corners, ribbed trunk, two separate tops
    fl = [(-.0910, -.0380), (-.0700, -.0560), (.0700, -.0560), (.0910, -.0380), (.0910, .0380), (.0700, .0560), (-.0700, .0560), (-.0910, .0380)]
    T.pl("bt_flange", fl, (x, 0, zt + .0066), (1, 0, 0), (0, 1, 0), 0, .0026, r=.010, holes=[lib.rect2d(-.0500, .0500, -.0400, .0400, .015)], mat="rubber", asm=b)
    prof = []
    H = .0880
    n = 5
    for i in range(n):
        for f, o in ((.10, 0), (.40, .0052), (.62, .0052), (.92, 0)):
            q = (i + f) / n
            prof.append((q * H, .0560 - .0170 * q + o, .0465 - .0060 * q + o))
    secs = [[(x + .004 * h / H + p, q, zt + .0080 + h) for p, q in T.rounded(ax, ay, 4, 48)] for h, ax, ay in [(0, .0590, .0490)] + prof + [(H + .002, .0385, .0400)]]
    trunk = lib.loft("bt_trunk", secs, mat="rubber", asm=b, smooth=45)
    core = lib.loft("bt_core", [[(x + .004 * h / H + p, q, zt + .0080 + h) for p, q in T.rounded(ax - .0040, ay - .0040, 4, 40)] for h, ax, ay in ((-.004, .0560, .0465), (H - .006, .0390, .0405))], mat="rubber")
    T.safe_cut(trunk, [core], keep=.05)
    for sd, s in (("L", -1), ("R", 1)):
        d = Vector((.0080, s * .0275, .1160)).normalized()
        c = Vector((x + .0040, s * .0215, zt + .0940))
        lib.loft(f"bt_top_{sd}", [[tuple(c + d * h + Vector((p, q, 0))) for p, q in T.rounded(ax, ay, 4, 36)] for h, ax, ay in
                                  ((0, .0330, .0185), (.0090, .0320, .0182), (.0130, .0270, .0150), (.0170, .0290, .0170), (.0320, .0250, .0160), (.0450, .0215, .0150), (.0480, .0195, .0135))], mat="rubber", asm=b, smooth=50)
    # the rods of the buckles run through the trunk and the tops
    for n, sides in (("bt_trunk", (-1, 1)), ("bt_top_L", (-1,)), ("bt_top_R", (1,))):
        cut = []
        for s in sides:
            foot, top = Vector((x, s * .0145, zt + .0260)), Vector((x + .0080, s * .0420, zt + .1420))
            d = (top - foot).normalized()
            cut.append(lib.tube(f"btc{n}{s}", [tuple(foot + Vector((0, 0, .0120))), tuple(foot + Vector((0, 0, .0260))), tuple(top - d * .004), tuple(top + d * .030)], .0048, seg=20, fillet=.012, mat="rubber"))
        T.safe_cut(bpy.data.objects[n], cut, keep=.05)
    # lug on the tunnel that carries the rods [E]
    from carkit.lib import ASSEMBLIES
    body = next((q for q in ASSEMBLIES if q.key == "body_shell"), None) or a
    T.pl("belt_lug", [(-.0300, -.0020), (.0300, -.0020), (.0160, .0400), (-.0160, .0400)], (x, 0, zt), (1, 0, 0), (0, 0, 1), -.0110, .0110, holes=[(0, .0260, .0058)], n=(0, 1, 0), r=.006, mat=INNER, asm=body)
    return a


def rear(sd, s):
    """Lap belt in the rear: webbing 2A with its cap 2B from the outer side, buckle 3 on the hump."""
    a = Asm(f"belt_rear_{sd}", "Rear lap belt", "interior", info={"Webbing": "46 mm", "Type": "Two-point lap belt"}, out=(0, 0, 1))
    # outer fitting on the heel wall next to the side, buckle at the inner end of the bowl
    xo, yo = 2.0350, .4780
    xi, yi = 2.0350, .1830
    zo = .4560
    nx = Vector((-.86, 0, .51)).normalized()                        # normal of the heel wall
    up = Vector((.51, 0, .86)).normalized()

    def wall(y, z):
        g = np.linspace(1.96, 2.12, 81)
        return float(np.interp(z, floor_z(g, np.full(81, y)), g))
    xo, xi = wall(yo, zo), wall(yi, zo + .010)
    # the inner one stands on the flank of the hump: normal and upward direction of the wall there
    e = .012
    ni = Vector((-1, s * (wall(yi + e, zo + .010) - wall(yi - e, zo + .010)) / (2 * e), (wall(yi, zo + .010 + e) - wall(yi, zo + .010 - e)) / (2 * e))).normalized()
    ui = (Vector((0, 0, 1)) - ni * ni.z).normalized()
    for k, (x, y, z) in enumerate(((xo, yo, zo), (xi, yi, zo + .010))):
        nx = (Vector((-.86, 0, .51)).normalized(), ni)[k]
        c = Vector((x, s * y, z)) + nx * .0066
        lib.ring(f"bl_sleeve_{sd}{k}", tuple(c), tuple(c + nx * .0060), .0100, .0055, seg=28, mat="zinc", asm=a)
        lib.ring(f"bl_washer_{sd}{k}0", tuple(c + nx * .0060), tuple(c + nx * .0075), .0110, .0056, seg=28, mat="zinc", asm=a)
        lib.ring(f"bl_washer_{sd}{k}1", tuple(c + nx * .0105), tuple(c + nx * .0120), .0110, .0056, seg=28, mat="zinc", asm=a)
        T.bolt(f"bl_bolt_{sd}{k}", tuple(c + nx * .0120), nx, .0170, a, "zinc_yellow", h=.0065, shank=.0054, L=.030)
    # buckle: strap in a cover, bent forwards over the cushion
    c = Vector((xi, s * yi, zo + .010)) + ni * .0156
    d = (Vector((-.93, s * .10, .20))).normalized()
    wd = Vector((0, 1, 0))
    wd = (wd - d * wd.dot(d)).normalized()
    T.pl(f"bl_eye_{sd}", [(-.0140, -.0140), (.0140, -.0140), (.0150, .0220), (-.0150, .0220)], tuple(c), tuple(ui.cross(ni)), tuple(ui), -.0014, .0014, holes=[(0, 0, .0058)], r=.008, n=ni, mat="zinc", asm=a)
    b0 = c + ui * .0200
    n = wd.cross(d)
    lib.loft(f"bl_cover_{sd}", [[tuple(b0 + d * q + wd * p + n * (r + o)) for p, r in T.rounded(w, t, 5, 28)] for q, w, t, o in ((-.006, .0150, .0050, 0), (.004, .0175, .0075, 0), (.050, .0185, .0085, .002), (.060, .0185, .0085, .002))], mat="dash_plastic", asm=a, smooth=50)
    e, w_, n_ = buckle_head(f"bl_{sd}", b0 + d * .0560 + n * .002, d, wd, a, L=.0640, w0=.0200, w1=.0260, th=.0125)
    press(f"bl_press_{sd}", e, w_, n_, d, a)
    # webbing: from the outer fitting forwards on to the cushion and across it
    nx = Vector((-.86, 0, .51)).normalized()
    c = Vector((xo, s * yo, zo)) + nx * .0156
    T.pl(f"bl_plate_{sd}", [(-.0140, -.0140), (.0140, -.0140), (.0270, .0220), (.0270, .0340), (-.0270, .0340), (-.0270, .0220)], tuple(c), (0, 1, 0), tuple(up), -.0013, .0013, holes=[(0, 0, .0058), [(-.0240, .0240), (.0240, .0240), (.0240, .0295), (-.0240, .0295)]], r=.007, n=nx,
         mat="zinc", asm=a)
    Y = Vector((0, 1, 0))
    import bpy
    ob = bpy.data.objects.get(f"rc_pad_{sd}")
    pad = BVHTree.FromPolygons([v.co[:] for v in ob.data.vertices], [p.vertices[:] for p in ob.data.polygons]) if ob else None
    p0 = c + up * .0268 + nx * .003
    lift = .0052
    g = []
    ys = [.4680, .4480, .4100, .3600, .3050, .2550]
    xs = [1.9500, 1.9120, 1.8840, 1.8700, 1.8640, 1.8620]
    for x, y in zip(xs, ys):
        g.append((x, s * y, float(np.max(cushion_top(np.linspace(x - .02, x + .02, 21), y))) + lift))
    P = [tuple(p0), tuple(p0 + Vector((-.030, 0, .012)))] + g
    web(f"bl_web_{sd}", P, None, a, k=10, over=pad)
    q = Vector(P[-1])
    if pad is not None:
        q.z = max(q.z, max(h[0].z for h in (pad.ray_cast(q + Vector((u, v, .2)), Vector((0, 0, -1))) for u in (-.028, 0, .028) for v in (-.04, 0, .015)) if h[0]) + .0030)
    tongue(f"bl_tongue_{sd}", tuple(q + Vector((0, -s * .0060, .0040))), (0, -s, 0), (1, 0, 0), a)
    capc = c + nx * .0055
    lib.loft(f"bl_cap_{sd}", [[tuple(capc + up * q_ + Y * p + nx * r) for p, r in T.rounded(w, t, 5, 28)] for q_, w, t in ((-.0220, .0150, .0110), (-.0200, .0190, .0135), (.0100, .0250, .0135), (.0240, .0300, .0110), (.0260, .0290, .0100))], mat="dash_plastic", asm=a, smooth=50)
    return a


def build():
    for sd, s in (("L", -1), ("R", 1)):
        p = front(sd, s)
        rosette(sd, s, p)
        anchor(sd, s, p)
        rear(sd, s)
    fix_reel_sides()
    buckles()
