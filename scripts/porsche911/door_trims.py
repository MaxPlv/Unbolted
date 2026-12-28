"""Porsche 911 SC (1983, USA): door trims (catalogue 807-10, the visible parts of 804-05 and the mirror switch of 809-10).

Outlines were read off photo 156 of BaT-165 through a homography on the door (belt, vent post, lower corners); the parts that stand towards the camera were
moved back by their depth. The trim follows the stamped inner panel of the door: place(x, z, h) - h metres from it towards the cabin.
"""
import math
import bmesh
import numpy as np
from carkit import lib
from carkit.lib import Asm
from mathutils import Vector
from . import fit
from . import kit as T
from . import skins as K
from . import soft as Q
from .bootfloor import step
from .panel import Sheet, grow, half, region, round_poly

SIDES = (("L", -1, "left"), ("R", 1, "right"))
_i = lambda *k: (lambda x: np.interp(x, k[0::2], k[1::2]))                                                          # noqa: E731
ROSETTE = (1.1075, .7590)                                                                                           # inner door handle
SPEAKER = (.7500, .5300)                                                                                            # places on the board: photo BaT-165 no. 160 through its solved camera (14 points, +-10 mm) [F]
SWITCHES = {"L": (.7980, .8340), "R": (.7970,)}                                                                     # left: triangulated from two photos of the cabin [F]
Z_SWITCH = .7860                                                                                                    # frame ends about 12 mm under the roll [F BaT-165 nos 163, 213]
SEAMS = [1.005 + .0755 * k for k in range(9)]                                                                        # x of the seams at z .82
SLOPE = -.455                                                                                                       # dx / dz of the seams
FACE = .0085                                                                                                        # face of the board
# top roll: section triangulated from two photos taken with known cameras [F BaT-165 nos 187, 202]
Z_LOW = _i(.735, .8140, .804, .8160, .875, .8190, .939, .8220, 1.083, .8265, 1.174, .8290, 1.68, .8440)               # lower edge
Y_LOW = _i(.735, .6140, .804, .6200, .875, .6250, .939, .6255, .981, .6230, 1.083, .6225, 1.174, .6135, 1.42, .6100, 1.55, .6090, 1.68, .6115)     # widest line of the roll, just above its lower edge
Z_TOP = _i(.715, .8825, .780, .8840, .815, .8885, .909, .8890, 1.690, .8900)                                                     # the top is flat from the glass slot to the crest
Y_TOP = _i(.735, .6310, .93, .6400, 1.13, .6400, 1.32, .6330, 1.68, .6330)                                           # crest: middle of the rounding
X_ROLL = (.7350, 1.6855)
CORNER = _i(.355, 1.4700, .365, 1.4920, .380, 1.5060, .400, 1.5190, .450, 1.5520, .500, 1.5820, .560, 1.6150, .620, 1.6450, .680, 1.6690, .720, 1.6810, .760, 1.6890, .800, 1.6920, .870, 1.6910)      # rear corner of the door's inner steel over the height


def rear_edge(z):
    """Rear edge of the panel; from it to the corner of the door runs a black strip [F BaT-162 no. 164]."""
    return CORNER(z) - np.interp(z, [.74, .80, .85], [.0220, .0185, .0140])


LOCK = (1.0880, .6410)                                                                                               # lock button and mirror switch on the top of the roll [F]
MIRROR_SWITCH = (.8440, .6400)
CUT = 1.05                                                                                                          # slanted front end of the roll: dx / dz
SCREWS_HANDLE = ((.9550, .7930), (.9790, .7930), (1.0220, .6140), (1.0500, .6140))
CLIPS = ((1.6300, .7450), (1.5750, .6100), (.6020, .6000))


def _surface():
    """Flat part of the stamped inner panel: |y| at (x, z), see body.door_face."""
    from .body import door_face
    return lambda x, z: door_face(x, np.clip(z, .345, .872))


Y = None
LOCK_AXIS = None
LOCK_BUTTON = None                                                                                                  # its foot on the right door, set by roll()


def place(x, z, h=0.0):
    x, z, h = np.broadcast_arrays(np.asarray(x, float), np.asarray(z, float), np.asarray(h, float))
    e = .002
    n = np.stack([(Y(x + e, z) - Y(x - e, z)) / (2 * e), -np.ones_like(x), (Y(x, z + e) - Y(x, z - e)) / (2 * e)], -1)
    n /= np.linalg.norm(n, axis=-1, keepdims=True)
    return np.stack([x, Y(x, z), z], -1) + n * h[..., None]


def frame(x, z, h, s):
    """Point, normal into the cabin, axes along the car and upwards."""
    p, q = place(x, z, h), place(x, z, h + .01)
    n = (q - p) / np.linalg.norm(q - p)
    ex = np.array([1.0, 0, 0]) - n * n[0]
    ex /= np.linalg.norm(ex)
    ey = np.cross(ex, n)
    ey *= np.sign(ey[2])
    k = np.array([1, s, 1.0])
    return p * k, n * k, ex * k, ey * k


def on(name, pts, x, z, h0, h1, s, holes=(), base=0.0, **kw):
    """Flat part on the trim: outline in its own plane (along the car, up)."""
    p, n, ex, ey = frame(x, z, base, s)
    return T.pl(name, pts, tuple(p), tuple(ex), tuple(ey), h0, h1, n=tuple(n), holes=list(holes), **kw)


def flat(G, s):
    return np.asarray(G) * np.array([1, s, 1.0])


def cup_screw(name, x, z, h, s, asm, mat="steel_dark", r=.0038, L=.016):
    p, n, _, _ = frame(x, z, h, s)
    lib.lathe(name + "_cup", [(r * 1.02, .0004), (r * 1.75, .0002), (r * 1.70, .0010), (r * 1.02, .0017)], origin=tuple(p), axis=tuple(n), seg=20, closed=True, mat=mat, asm=asm)
    T.allen(name, tuple(p + n * .0008), tuple(n), r, asm, mat=mat, h=.0013, L=L)


def seen(pts, x, z, h):
    """Outline in the trim's own plane -> the same outline seen from the side: at the top the trim leans by 39 degrees."""
    p, _, ex, ey = frame(x, z, h, 1)
    return [(float(p[0] + ex[0] * u + ey[0] * v), float(p[2] + ex[2] * u + ey[2] * v)) for u, v in pts]


# ------------------------------------------------------------------ 1A: panel
def door(sd):
    """The door the trims belong to (none when the module is built alone)."""
    return next((q for q in lib.ASSEMBLIES if q.key == "door_" + sd), None)


def edge_strip(name, sd, s, asm, x0, x1, q):
    """Black strip on the steel of the door, outline q in (x, z)."""
    X, Z = np.meshgrid(np.linspace(x0, x1, int((x1 - x0) / .003) + 1), np.linspace(.354, .872, 174), indexing="ij")
    G = place(X, Z, .0008)
    # on the steel itself: over the belt it steps outward
    tr, St = fit.tree(("door_inner_R",)), np.full(X.shape, np.nan)
    for i in np.ndindex(X.shape):
        r = tr.ray_cast(Vector((X[i], .5400, Z[i])), Vector((0, 1, 0)))
        if r[0] and abs(r[0].y - G[i][1]) < .0350:
            St[i] = r[0].y - .0010
    for i in range(X.shape[1]):
        ok = np.isfinite(St[:, i])
        if ok.any():
            St[:, i] = np.interp(X[:, i], X[ok, i], St[ok, i])
    ok = np.isfinite(St).all(0)
    St = np.stack([np.interp(Z[0], Z[0][ok], r[ok]) for r in St])
    print("[edge] steel against the plane", (St - G[..., 1])[:, ::20].min(0).round(4), (St - G[..., 1])[:, ::20].max(0).round(4))
    G[..., 1] = St
    Sheet.patch(flat(G, s), flat(place(X, Z, .0108) - G, s)).cut(region(round_poly(q, .008, 4), "XZ")).solid(name, "vinyl_black", asm, thick=.0007, flange=.0006)


def panel(sd, s):
    a = Asm(f"door_panel_{sd}", "Door trim panel", "interior", parent=door(sd), info={"Cover": "Leatherette, 9 seams", "Clips": "3"}, out=(0, -s, 0))
    k = [np.linspace(.300, SEAMS[0] - .02, 54)]
    for c, d in zip(SEAMS, SEAMS[1:] + [1.75]):
        w = d - c
        k.append(c + w * np.array([-.045, -.028, -.014, 0, .014, .028, .045, .075, .12, .19, .28, .39, .50, .61, .72, .81, .88, .925]))
    xi = np.unique(np.round(np.concatenate(k), 5))
    zs = np.r_[np.linspace(.366, .560, 14), np.linspace(.566, .856, 60)]
    X, Z = np.meshgrid(xi, zs, indexing="ij")
    XX = X + SLOPE * (Z - .82)
    h = np.full_like(X, FACE)
    top = step((Z - .600) / .026)                                                                                   # the pleats end under the arm rest
    for c, d in zip(SEAMS, SEAMS[1:] + [1.75]):
        m = (X >= c) & (X <= d)
        u = np.where(m, (X - c) / (d - c), 0)
        h += np.where(m, .0085 * np.sin(np.pi * np.clip(u, 0, 1)) ** .55, 0) * top
    for c in SEAMS:
        h -= .0022 * np.exp(-((X - c) / .0024) ** 2) * top
    G = place(XX, Z, h)
    O = place(XX, Z, h + .01) - G
    q = [(.6120, .3690), (.5900, .3740), (.5745, .3860), (.5690, .4040)] + [(u, w) for u, _, w in T.smooth_path([(.5690, 0, .4980), (.5750, 0, .5760), (.5880, 0, .6425), (.6090, 0, .6980), (.6440, 0, .7500), (.6700, 0, .7820), (.7000, 0, .8040)], 6)] + [(.7200, .8105)]
    q += [(x, float(Z_LOW(x)) + .0100) for x in np.linspace(.765, 1.66, 14)] + [(float(rear_edge(z)), z) for z in (.8500, .8000, .7600, .7200, .6800, .6400, .6000, .5500, .5000, .4500, .4000, .3690)]
    sh = Sheet.patch(flat(G, s), flat(O, s)).cut(region(round_poly(q, .010, 5), "XZ"))
    holes = [seen(ring(0, 0, r), x, z, FACE) for x, z, r in ((*SPEAKER, .0540), (*ROSETTE, .0350), (1.0050, .5660, .0085), *[(x, z, .0032) for x, z in SCREWS_HANDLE])]
    holes += [seen(lib.rect2d(-.0118, .0118, -.0220, .0220, .002, 3), x, Z_SWITCH, FACE) for x in SWITCHES[sd]]
    for o in holes:
        sh = sh.without(region(o, "XZ"))
    sh.solid(f"dp_panel_{sd}", "vinyl_black", a, thick=.0030, flange=.0045, inner="board_black")
    # black strip on the steel along the front edge of the panel, under the front end of the roll as far as the window frame [F BaT-165 no. 160, BaT-162 no. 165]
    q = [(.5640, .3600), (.5635, .4980), (.5695, .5790), (.5800, .6475), (.5985, .7040), (.6335, .7580), (.6560, .7880), (.6660, .8200), (.6760, .8560), (.6900, .8590), (.7320, .8610), (.7420, .8690), (.8300, .8690), (.8300, .8350), (.7820, .8150), (.7060, .7900), (.6720, .7600),
         (.6340, .7100), (.6060, .6500), (.5930, .5760), (.5870, .4980), (.5870, .3600)]
    edge_strip(f"dp_edge_{sd}", sd, s, a, .552, .835, q)
    # and along the rear edge as far as the corner [F BaT-162 no. 164]
    zz = np.linspace(.3740, .8620, 26)
    edge_strip(f"dp_edge_rear_{sd}", sd, s, a, 1.440, 1.700, [(float(CORNER(z)) - .0012, z) for z in zz] + [(float(CORNER(z)) - .0320, z) for z in zz[::-1]])
    for j, c in enumerate(SEAMS):
        for e in (-1, 1):
            z = np.linspace(.590, .838, 60)
            x = c + e * .0038 + SLOPE * (z - .82)
            m = (z < Z_LOW(x) + .004) & (x < rear_edge(z) - .0070) & (np.hypot(x - ROSETTE[0], z - ROSETTE[1]) > .0490) & (x > 1.0 if j == 0 else True)
            i = np.flatnonzero(m)
            for t in [r for r in np.split(i, np.flatnonzero(np.diff(i) > 1) + 1) if len(r) > 3]:
                u = .0038 / .0755
                hh = FACE + .0085 * math.sin(math.pi * u) ** .55 * step((z[t] - .600) / .026) - .0022 * math.exp(-(.0038 / .0024) ** 2) if e > 0 else FACE + .0085 * math.sin(math.pi * u) ** .55 * step((z[t] - .600) / .026)
                if j == 0 and e < 0:
                    hh = np.full(len(t), FACE)
                P = place(x[t], z[t], hh + .0001)
                Q.stitches(f"dp_thread_{sd}{j}{e:+d}{t[0]}", flat(P, s), flat(place(x[t], z[t], hh + .01) - P, s), a, L=.0046, gap=.0024)
    for i, (x, z) in enumerate(CLIPS):
        p, n, _, _ = frame(x, z, 0, s)
        lib.lathe(f"dp_clip_{sd}{i}", [(0, .0052), (.0080, .0052), (.0085, .0040), (.0040, .0030), (.0034, 0), (.0046, -.0030), (.0030, -.0110), (0, -.0125)], origin=tuple(p), axis=tuple(n), seg=20, mat="plastic_white", asm=a)
        lib.ring(f"dp_bush_{sd}{i}", tuple(p - n * .0022), tuple(p + n * .0008), .0068, .0048, seg=20, mat="plastic_grey", asm=a)
    return a


def foil(sd, s, parent):
    """804-00/11: water protection foil, glued to the inner panel behind the trim; outline from the diagram [S]."""
    a = Asm(f"door_foil_{sd}", "Water protection foil", "interior", parent=parent, info={"Material": "Plastic sheet, glued"}, out=(0, -s, 0))
    X, Z = np.meshgrid(np.linspace(.530, 1.680, 116), np.linspace(.396, .846, 58), indexing="ij")
    wave = .00035 * np.sin(X * 61 + 5 * np.sin(Z * 23)) * np.sin(Z * 47 + 3 * np.sin(X * 17))                       # it is never quite flat
    h = .0013 + wave
    G = place(X, Z, h)
    O = place(X, Z, h + .01) - G
    q = [(.5790, .4150), (.5790, .5000), (.5860, .5760), (.5990, .6400), (.6210, .6950), (.6540, .7430), (.6790, .7740), (.7060, .7960)] + [(x, float(Z_LOW(x)) - .0060) for x in np.linspace(.76, 1.64, 12)]
    q += [(1.6600, .8300), (1.6520, .7900), (1.6240, .7120), (1.5720, .5860), (1.5360, .5000), (1.5000, .4100)]
    sh = Sheet.patch(flat(G, s), flat(O, s)).cut(region(round_poly(q, .012, 5), "XZ"))
    holes = [seen(ring(0, 0, r), x, z, .0013) for x, z, r in ((*SPEAKER, .0790), (*ROSETTE, .0400), (1.0050, .5660, .0100), *[(x, z, .0100) for x, z in CLIPS])]
    holes += [seen(lib.rect2d(-.0150, .0150, -.0300, .0330, .004, 3), x, Z_SWITCH, .0013) for x in SWITCHES[sd]]
    for o in holes:
        sh = sh.without(region(o, "XZ"))
    sh.solid(f"df_foil_{sd}", "door_foil", a, thick=.0003, flange=.0003)


def ring(x, z, r, n=40):
    return [(x + r * math.cos(t), z + r * math.sin(t)) for t in np.linspace(0, 2 * math.pi, n, endpoint=False)]


# ------------------------------------------------------------------ 2: top roll
def roll_path(x):
    """Section of the roll at x: hidden start behind the panel, lower edge, face leaning outwards, flat top, edge of the glass slot."""
    zl, zt, yi, yc = (float(f(x)) for f in (Z_LOW, Z_TOP, Y_LOW, Y_TOP))
    yp = place(x, zl, FACE)[1]
    ye = float(np.interp(x, [.86, .92], [.6560, .6760]))                                                            # in front it has to pass inside the lip of the door opening
    P = np.array([(yp + .0030, zl + .0050), (yp - .0060, zl + .0010), (min(yi + .0150, yp - .0080), zl + .0004), (min(yi + .0060, yp - .0100), zl), (yi + .0005, zl + .0050), (yi + .0010, zl + .0120), (yi + (yc - yi) * .42, zl + (zt - zl) * .52),
                  (yc - .0050, zt - .0110), (yc + .0010, zt - .0030), (yc + .0100, zt), (ye - .0060, zt), (ye - .0010, zt - .0030), (ye, zt - .0160)])
    d = np.r_[0, np.cumsum(np.hypot(*np.diff(P, axis=0).T))]
    t = np.linspace(0, d[-1], 52)
    w = np.stack([np.interp(t, d, P[:, i]) for i in (0, 1)], 1)
    for _ in range(6):
        w[1:-1] = (w[1:-1] * 2 + w[:-2] + w[2:]) / 4
    return w


def roll(sd, s, parent):
    a = Asm(f"door_top_roll_{sd}", "Door cover strip", "interior", parent=parent, info={"Fixed with": "2 tapping screws"}, out=(0, -s, .5))
    x0, x1 = X_ROLL
    xs = np.r_[x0 + .012 * (1 - np.cos(np.linspace(0, np.pi / 2, 7))), np.linspace(x0 + .018, x1 - .008, 90), x1 - .004 * (1 - np.sin(np.linspace(0, np.pi / 2, 5)))]
    rows = []
    for x in xs:
        w = roll_path(x)
        c = np.array([.5 * (w[0] + w[-1])[0], w[:, 1].mean()])
        f = 1.0
        if x < x0 + .012:
            f = .10 + .90 * math.sqrt(max(0, 1 - (1 - (x - x0) / .012) ** 2))
        if x > x1 - .004:
            f = 1 - .10 * (1 - math.sqrt(max(0, 1 - ((x - x1 + .004) / .004) ** 2)))
        w = c + (w - c) * f
        g = np.clip(1 - (x - x0) / .30, 0, 1) ** 1.5
        rows.append(np.stack([x + np.maximum(w[:, 1] - float(Z_LOW(x)), 0) * CUT * g, w[:, 0], w[:, 1]], 1))
    G = np.array(rows)
    if sd == "L":                                                                                                   # shallow dish round the mirror switch
        G[..., 2] -= .0032 * np.exp(-((G[..., 0] - MIRROR_SWITCH[0]) ** 2 + (G[..., 1] - MIRROR_SWITCH[1]) ** 2) / .0195 ** 2) * (G[..., 2] > .855)
    O = np.zeros_like(G)
    c = G.mean(1, keepdims=True)
    O[..., 1:] = (G - c)[..., 1:]
    G2, O2 = flat(G, s), flat(O, s)

    def at(x, y=None, z=None):
        """Point and normal on the top at (x, |y|), or on the face at (x, z)."""
        m = G[..., 2] > G[..., 2].max(1, keepdims=True) - .012 if y is not None else np.arange(G.shape[1])[None] > 10
        q = np.hypot(G[..., 0] - x, G[..., 1] - y if y is not None else G[..., 2] - z)
        return at_ij(*np.unravel_index(np.argmin(np.where(m, q, 9.0)), q.shape))

    def at_ij(i, j):
        p = G2[i, j]
        t = G2[i, j + 1] - G2[i, j - 1]
        u = np.array([1.0, 0, 0])
        n = np.cross(t, u)
        n /= np.linalg.norm(n)
        if np.dot(n, O2[i, j]) < 0:
            n = -n
        return p, n
    def tilt(n):
        """Axis of the lock button: leans less than the surface."""
        n = np.array([0, n[1] * .4, 1.0])
        return n / np.linalg.norm(n)
    sh = Sheet.patch(G2, O2)
    for x, y, r in [(*LOCK, .0070)] + ([(*MIRROR_SWITCH, .0085)] if sd == "L" else []):                             # openings for the lock button and the mirror switch
        p, n = at(x, y)
        n = tilt(n) if (x, y) == LOCK else n                                                                       # square to the pin, or the opening runs down the slope of the roll
        sh = sh.without(lambda P, p=np.array(p), n=np.array(n), r=r: np.maximum(np.linalg.norm(np.cross(P - p, n), axis=1) - r, np.abs((P - p) @ n) - .0120))
    sh.solid(f"dr_roll_{sd}", "leather", a, thick=.0030, flange=.0030, inner="board_black")
    # rear end closed
    e = G2[-1]
    m = np.array([e[:, 0].mean() - .0010, .5 * (e[0, 1] + e[-1, 1]), e[:, 2].mean()])
    bm = bmesh.new()
    v = [bm.verts.new(tuple(m + (p - m) * .985)) for p in e]
    bm.faces.new(v)
    bmesh.ops.triangulate(bm, faces=bm.faces[:])
    lib.obj_from_bm(f"dr_end_{sd}", bm, mat="board_black", asm=a, bevel=0, smooth=False)
    p, n = at(1.6640, z=.8620)
    T.allen(f"dr_screw_r_{sd}", tuple(p), tuple(n), .0038, a, mat="enamel_black", h=.0016, L=.013)
    lib.lathe(f"dr_plug_{sd}", [(0, .0034), (.0048, .0031), (.0064, .0018), (.0066, .0003), (.0050, .0003), (.0048, .0022), (0, .0024)], origin=tuple(p), axis=tuple(n), seg=28, mat="plastic_black", asm=a)      # 6 filler piece over the screw
    i = int(np.argmin(np.abs(G[:, 0, 0] - .7900)))                                                                  # front screw, from below through the overhang
    j = int(np.argmin(np.abs(G[i, :14, 1] - (float(Y_LOW(.790)) + .0140))))
    p, n = at_ij(i, j)
    lib.lathe(f"dr_washer_{sd}", [(.0036, .0004), (.0066, .0002), (.0064, .0010), (.0036, .0017)], origin=tuple(p), axis=tuple(n), seg=20, closed=True, mat="steel_dark", asm=a)
    T.allen(f"dr_screw_f_{sd}", tuple(p + n * .0008), tuple(n), .0036, a, mat="steel_dark", h=.0013, L=.013)
    # 804-05/6: seal of the glass slot on the outer edge of the roll
    b = Asm(f"door_slot_seal_{sd}", "Inner glass slot seal", "interior", parent=a, info={"Length": "0.63 m"}, out=(0, 0, 1))
    k = (G[:, 0, 0] > 1.0750) & (G[:, 0, 0] < 1.6800)
    e = G[k, -1]
    prof = [(-.0040, .0032), (.0014, .0032), (.0014, .0014), (.0150, .0046), (.0235, .0050), (.0160, .0022), (.0014, -.0032), (-.0040, -.0032), (-.0040, -.0020), (.0002, -.0020), (.0002, .0020), (-.0040, .0020)]
    lib.loft(f"ds_seal_{sd}", [[(q[0], s * (q[1] + u), q[2] + v) for u, v in prof] for q in e], mat="rubber", asm=b, smooth=40)
    # 804-05/14, 15: lock button behind the vent window post
    d = Asm(f"door_lock_button_{sd}", "Door lock button", "interior", parent=a, info={"Pull": "Unlocks the door"}, out=(0, 0, 1))
    p, n = at(*LOCK)
    global LOCK_BUTTON, LOCK_AXIS
    LOCK_BUTTON = (float(p[0]), abs(float(p[1])), float(p[2]))
    f, n = np.array(n), tilt(n)                                                                                    # the rosette lies flat on the leather [F BaT-165 no. 188]
    LOCK_AXIS = n * [1, s, 1]
    print("[lock] pin against the roll", round(math.degrees(math.acos(float(f @ n))), 1), "deg")
    lib.join(f"lb_sleeve_{sd}", [
        lib.lathe("lb_a", [(.0054, .0022), (.0070, .0024), (.0108, .0010), (.0112, -.0003), (.0054, -.0003)], origin=tuple(p), axis=tuple(f), seg=36, closed=True, mat="plastic_black"),
        lib.ring("lb_b", tuple(p - n * .0160), tuple(p - n * .0010), .0062, .0042, seg=24, mat="plastic_black")], asm=d)
    lib.lathe(f"lb_knob_{sd}", [(0, .0240), (.0042, .0238), (.0058, .0222), (.0060, .0190), (.0052, .0165), (.0046, .0120), (.0038, .0020), (.0036, -.0060), (0, -.0060)], origin=tuple(p), axis=tuple(n), seg=32, mat="plastic_black", asm=d)
    if sd == "L":
        # 809-10/19-22: switch of the electric mirrors at the front of the driver's strip [F BaT-165 nos 187, 202; BaT-162 no. 160]
        c = Asm("mirror_switch", "Mirror adjustment switch", "electrics", parent=a, info={"Adjusts": "Both door mirrors"}, out=(0, 0, 1))
        # seat of the switch: plane through the leather round the opening, the gasket on its highest point
        q = np.hypot(G[..., 0] - MIRROR_SWITCH[0], G[..., 1] - MIRROR_SWITCH[1])
        q = G2[(q > .0140) & (q < .0195) & (G[..., 2] > G[..., 2].max(1, keepdims=True) - .012)]
        k = np.linalg.lstsq(np.c_[q[:, :2], np.ones(len(q))], q[:, 2], rcond=None)[0]
        p, n = at(*MIRROR_SWITCH)                                                                                  # across the car it lies on the slope of the roll, along the car on its rise
        n = np.array([-k[0], n[1] / n[2], 1.0])
        n /= np.linalg.norm(n)
        off = (q - p) @ n
        print("[switch] seat", len(q), "points, uneven by", round(float(np.ptp(off)) * 1000, 1), "mm")
        p = p + n * (min(off.max(), .0012) + .0008)
        u = np.cross(n, [1.0, 0, 0])
        lib.lathe("ms_nut", [(.0070, .0042), (.0100, .0040), (.0150, .0036), (.0176, .0020), (.0180, 0), (.0070, 0)], origin=tuple(p), axis=tuple(n), seg=48, closed=True, mat="plastic_black", asm=c)
        lib.ring("ms_gasket", tuple(p - n * .0008), tuple(p), .0170, .0080, seg=36, mat="rubber", asm=c)
        for e in (-1, 1):
            q = p + n * .0040 + (np.array([1.0, 0, 0]) * .7 + u * .7) * e * .0128
            lib.cyl(f"ms_hole{e:+d}", tuple(q - n * .0012), tuple(q + n * .0001), .0014, 12, 0, mat="hole_black", asm=c)
        lib.cyl("ms_neck", tuple(p - n * .0060), tuple(p + n * .0036), .0068, 28, 0, mat="plastic_grey", asm=c)
        lib.cyl("ms_body", tuple(p - n * .0130), tuple(p - n * .0060), .0088, 28, .0006, mat="plastic_grey", asm=c)
        lib.lathe("ms_cap", [(0, .0220), (.0032, .0216), (.0042, .0200), (.0040, .0130), (.0050, .0080), (.0066, .0052), (.0070, .0036), (0, .0036)], origin=tuple(p), axis=tuple(n + np.array([.10, 0, 0])), seg=28, mat="rubber", asm=c)
    return a


# ------------------------------------------------------------------ 1B, 1C: loudspeaker grille
def speaker(sd, s, parent):
    a = Asm(f"door_speaker_{sd}", "Door loudspeaker grille", "electrics", parent=parent, info={"Fixed with": "4 screws"}, out=(0, -s, 0))
    x, z = SPEAKER
    base = lib.rect2d(-.0670, .0670, -.0690, .0690, .0290, 9)
    C = [(e * .0510, g * .0525) for e in (-1, 1) for g in (-1, 1)]
    on(f"sp_frame_{sd}", base, x, z, 0, .0045, s, base=FACE, holes=[(0, 0, .0545)] + [(u, v, .0022) for u, v in C], nseg=56, mat="dash_plastic", asm=a, bevel=.0014)
    p, n, ex, ey = frame(x, z, FACE, s)
    lib.lathe(f"sp_rim_{sd}", [(.0545, .0044), (.0590, .0044), (.0580, .0068), (.0560, .0074), (.0545, .0064)], origin=tuple(p), axis=tuple(n), seg=72, closed=True, mat="dash_plastic", asm=a)
    lib.lathe(f"sp_mesh_{sd}", [(0, .0082), (.0300, .0076), (.0500, .0062), (.0546, .0052), (.0546, .0040), (0, .0060)], origin=tuple(p), axis=tuple(n), seg=72, mat="dash_plastic", asm=a)
    bm = bmesh.new()
    d = .0028
    for r in range(-24, 25):
        for c in range(-21, 22):
            u, v = (c + (r % 2) * .5) * d, r * d * .866
            q = math.hypot(u, v)
            if q < .0525:
                hh = np.interp(q, [0, .030, .050, .0546], [.0082, .0076, .0062, .0052]) + .00012
                o = p + ex * u + ey * v + n * hh
                bm.faces.new([bm.verts.new(tuple(o + (ex * math.cos(t) + ey * math.sin(t)) * .00095)) for t in np.linspace(0, 2 * math.pi, 6, endpoint=False)])
    lib.obj_from_bm(f"sp_holes_{sd}", bm, mat="hole_black", asm=a, bevel=0, smooth=False)
    for i, (u, v) in enumerate(C):
        T.allen(f"sp_screw_{sd}{i}", tuple(p + ex * u + ey * v + n * .0040), tuple(n), .0031, a, mat="enamel_black", h=.0012, L=.012)
    b = Asm(f"door_speaker_housing_{sd}", "Loudspeaker housing", "electrics", parent=a, info={"Protects from": "Water inside the door"}, out=(0, s, 0))
    p = p - n * FACE
    lib.lathe(f"sh_cup_{sd}", [(.0500, .0010), (.0500, -.0420), (.0480, -.0440), (0, -.0440), (0, -.0420), (.0470, -.0420), (.0480, -.0400), (.0480, .0010)], origin=tuple(p), axis=tuple(n), seg=56, closed=True, mat="plastic_black", asm=b)
    lib.ring(f"sh_flange_{sd}", tuple(p + n * .0008), tuple(p + n * .0026), .0640, .0480, seg=56, mat="plastic_black", asm=b)
    for i in range(3):
        t = math.radians(90 + 120 * i)
        q = p + (ex * math.cos(t) + ey * math.sin(t)) * .0590 + n * .0026
        lib.ring(f"sh_clamp_{sd}{i}", tuple(q), tuple(q + n * .0008), .0048, .0020, seg=16, mat="zinc", asm=b)
    return a


# ------------------------------------------------------------------ 9: pocket
RIM = _i(.547, .4830, .589, .4870, .720, .4970, .803, .5060, .900, .5140, .950, .5200, .974, .5345, 1.0895, .5330, 1.0935, .5800, 1.104, .5880, 1.160, .5830, 1.234, .5735, 1.30, .5700, 1.560, .5640)
X0 = .5790
XR = lambda z: CORNER(z) - .0260                                                                                 # ends with the panel [F BaT-162 no. 164]
DEEP = _i(.570, .0150, .592, .0205, .612, .0270, .650, .0345, .820, .0480, .940, .0660, 1.010, .0770, 1.089, .0790, 1.60, .0790)
BOT = _i(.570, .4080, .580, .3950, .600, .3830, .630, .3760, .680, .3730, .960, .3720, 1.250, .3720, 1.44, .3740, 1.56, .3740)      # 20 mm of the door's steel stay visible below the panel [F BaT-165 no. 160]


def pocket_depth(x, xr):
    f = np.sqrt(np.clip(1 - np.clip(1 - (x - X0) / .012, 0, 1) ** 2, 0, 1))
    r = np.sqrt(np.clip(1 - np.clip((x - (xr - .0750)) / .0750, 0, 1) ** 2, 0, 1))
    return DEEP(x) * f * r


def pocket(sd, s, parent):
    a = Asm(f"door_pocket_{sd}", "Door pocket", "interior", parent=parent, info={"Outside": "Carpet", "Screws": "6"}, out=(0, -s, -.2))
    k = np.unique(np.r_[.012 * (1 - np.cos(np.linspace(0, np.pi / 2, 7))) / 1.023, np.linspace(.0125, .485, 46), np.linspace(.485, .497, 14), np.linspace(.50, .925, 40), 1 - .075 / 1.023 * (1 - np.sin(np.linspace(0, np.pi / 2, 14)))])
    v = np.array([0, .03, .07, .12, .2, .3, .4, .5, .6, .7, .78, .85, .91, .95, .98, 1.0])
    d = np.interp(v, [0, .3, .55, .75, .88, .95, .985, 1], [1, .985, .92, .80, .63, .44, .26, .10])

    def grid(off=0.0, vv=v, dd=d):
        rows = []
        for q in k:
            x0 = X0 + q * (XR(.550) - X0)
            zt, zb = float(RIM(x0)), float(BOT(x0))
            z = zt + (zb - zt) * vv
            xr = XR(z)
            x = X0 + q * (xr - X0)
            rows.append(place(x, z, .0088 + np.maximum(pocket_depth(x, xr) * dd + off, 0)))
        return np.array(rows)
    G = grid()
    O = grid(.004) - G + np.array([0, -1e-5, 0])
    Sheet.patch(flat(G, s), flat(O, s)).renormal().solid(f"po_wall_{sd}", "carpet", a, thick=.0042, flange=.0042, inner="vinyl_black")
    # bound edge: strip and round border
    vv = np.linspace(0, 1, 5) * .10
    B = grid(.0008, vv, np.interp(vv, v, d))
    Sheet.patch(flat(B, s), flat(np.repeat(O[:, :1], 5, 1), s)).solid(f"po_binding_{sd}", "vinyl_black", a, thick=.0010, flange=.0010)
    P = grid(-.0014)[:, 0]
    keep = [P[0]]
    for q in P[1:]:
        if np.linalg.norm(q - keep[-1]) > .0045:
            keep.append(q)
    lib.tube(f"po_border_{sd}", [tuple(q) for q in flat(np.array(keep), s)], .0036, seg=12, mat="vinyl_black", asm=a)
    # front wall of the deep part, with the screw 20 on top
    zz = np.linspace(float(BOT(1.095)) + .0025, .5820, 24)
    hh = np.linspace(0, 1, 12)
    rows = []
    for z in zz:
        t = (.5860 - z) / (.5860 - float(BOT(1.095)))
        D = float(DEEP(1.095)) * float(np.interp(t, v, d)) - .0030
        rows.append(place(np.full(12, 1.0975), np.full(12, z), .0088 + max(D, .002) * hh))
    W = np.array(rows)
    Sheet.patch(flat(W, s), np.broadcast_to(np.array([-1.0, 0, 0]), W.shape)).solid(f"po_bulkhead_{sd}", "vinyl_black", a, thick=.0024, flange=.0024)
    on(f"po_ear_{sd}", lib.rect2d(-.0110, .0110, -.0140, .0080, .0040, 4), 1.1130, .5780, .0005, .0025, s, base=.0088, holes=[(0, 0, .0024)], mat="vinyl_black", asm=a)
    cup_screw(f"po_screw20_{sd}", 1.1130, .5780, .0113, s, a, r=.0034)
    for i, x in enumerate((.7000, 1.1000, 1.4000)):                                                                # 14, 15 along the lower edge
        z = float(BOT(x)) + .0100
        q = float(np.interp((RIM(x) - z) / (RIM(x) - BOT(x)), v, d)) * float(pocket_depth(np.array(x), np.array(XR(.386))))
        p, n, _, _ = frame(x, z, .0088 + q, s)
        n = n + np.array([0, 0, -.8])
        n /= np.linalg.norm(n)
        lib.lathe(f"po_washer14_{sd}{i}", [(.0032, .0010), (.0070, .0006), (.0068, .0016), (.0032, .0026)], origin=tuple(p), axis=tuple(n), seg=20, closed=True, mat="steel_dark", asm=a)
        T.allen(f"po_screw14_{sd}{i}", tuple(p + n * .0018), tuple(n), .0032, a, mat="steel_dark", h=.0012, L=.022)
    on(f"po_mount_{sd}", lib.rect2d(-.0140, .0140, -.0110, .0110, .0020, 3), .5960, .4300, 0, .0160, s, base=.0088, mat="plastic_black", asm=a, bevel=.001)
    cup_screw(f"po_screw11_{sd}", .5960, .4300, .0248, s, a, r=.0036)
    for nm, x, z in (("12", .5830, .4520), ("29", 1.5480, .5180)):
        xr = float(XR(z))
        q = float(pocket_depth(np.array(x), np.array(xr))) * float(np.interp((RIM(x) - z) / (RIM(x) - BOT(x)), v, d))
        cup_screw(f"po_screw{nm}_{sd}", x, z, .0088 + q + .0002, s, a, r=.0036)
    return a


# ------------------------------------------------------------------ 16-22: grab handle, opener, arm rest
def handle(sd, s, parent):
    a = Asm(f"door_grab_handle_{sd}", "Door grab handle", "interior", parent=parent, info={"Fixed with": "4 screws M6"}, out=(0, -s, 0))
    XL = _i(.5945, .9960, .6140, 1.0040, .6300, 1.0060, .6600, 1.0070, .7060, .9950, .7290, .9870, .7700, .9660, .8160, .9500)                    # [F BaT-165 no. 160]
    XH = _i(.5945, 1.0880, .6160, 1.0880, .6210, 1.0800, .6270, 1.0700, .6360, 1.0610, .6480, 1.0530, .6650, 1.0460, .7060, 1.0370, .7270, 1.0280, .7700, 1.0050, .8160, .9830)
    HO = _i(.5945, .0800, .6160, .0800, .6320, .0740, .6540, .0660, .7000, .0600, .7600, .0560, .7850, .0520, .8030, .0440, .8120, .0320, .8200, .0140)
    HI = _i(.5945, .0000, .6330, .0000, .6480, .0120, .6720, .0330, .7000, .0380, .7600, .0360, .7760, .0330, .7860, .0200, .7950, .0000, .8160, .0000)
    zs = np.unique(np.r_[np.linspace(.5945, .6140, 6), np.linspace(.6160, .6420, 14), np.linspace(.646, .776, 30), np.linspace(.779, .8200, 18)])
    secs = []
    for z in zs:
        xl, xh, ho, hi = float(XL(z)), float(XH(z)), float(HO(z)) + FACE, float(HI(z)) + FACE
        r = min(.0085, (ho - hi) * .45, (xh - xl) * .45)
        ri = min(.0060, (ho - hi) * .45) if hi > FACE + .001 else .0008
        L = []
        for cx, ch, rr, a0 in ((xh - r, ho - r, r, 0), (xl + r, ho - r, r, 90), (xl + ri, hi + ri, ri, 180), (xh - ri, hi + ri, ri, 270)):
            for t in np.radians(np.linspace(a0, a0 + 90, 7)):
                L.append((cx + rr * math.cos(t), ch + rr * math.sin(t)))
        L = np.array(L)
        dome = .0022 * (1 - ((L[:, 0] - (xl + xh) / 2) / ((xh - xl) / 2)) ** 2) * (L[:, 1] > (ho + hi) / 2) * (z > .62)
        secs.append([tuple(q) for q in flat(place(L[:, 0], np.full(len(L), z), L[:, 1] + dome), s)])
    lib.loft(f"gh_handle_{sd}", secs, mat="leather", asm=a, smooth=50)
    for i, (x, z) in enumerate(SCREWS_HANDLE):
        p, n, _, _ = frame(x, z, 0, s)
        T.bolt(f"gh_screw_{sd}{i}", tuple(p - n * .0010), tuple(-n), .010, a, mat="zinc", h=.0040, washer=.0060, shank=.0030, L=.012)
    # 19: ribbed lever of the lock
    b = Asm(f"door_opener_{sd}", "Door opener lever", "interior", parent=parent, info={"Moves": "Pull rod to the lock"}, out=(0, -s, -.3))
    z0, z1 = .5450, .5915
    prof = [(.0260, z0), (.0700, z0)]
    m = 13
    for j in range(m):
        c = z0 + .003 + (z1 - z0 - .006) * j / m
        g = (z1 - z0 - .006) / m
        prof += [(.0755, c + g * .15), (.0755, c + g * .70), (.0740, c + g * .85), (.0740, c + g * .98)]
    prof += [(.0720, z1), (.0260, z1)]
    prof = np.array(prof)
    f = (prof[:, 1] - z0) / (z1 - z0)
    ends = [np.stack([xa * (1 - f) + xb * f], 1)[:, 0] for xa, xb in ((.9820, 1.0010), (1.0890, 1.0870))]
    secs = [[tuple(q) for q in flat(place(ends[0] * (1 - t) + ends[1] * t, prof[:, 1], prof[:, 0]), s)] for t in (0, .02, .98, 1)]
    lib.loft(f"op_lever_{sd}", secs, mat="dash_plastic", asm=b, smooth=30)
    p, n, ex, ey = frame(1.0710, .5690, .0450, s)
    lib.cyl(f"op_bolt_{sd}", tuple(p - ey * .0330), tuple(p + ey * .0260), .0035, 18, .0004, mat="zinc", asm=b)
    lib.ring(f"op_washer_{sd}", tuple(p - ey * .0300), tuple(p - ey * .0290), .0062, .0036, seg=18, mat="zinc", asm=b)
    q0, q1 = frame(1.0050, .5660, .0300, s)[0], frame(1.0050, .5660, -.0120, s)[0]
    lib.cyl(f"op_arm_{sd}", tuple(q0), tuple(q1), .0045, 16, .0004, mat="zinc", asm=b)
    # 22: arm rest, lid of the pocket
    c = Asm(f"door_arm_rest_{sd}", "Arm rest and pocket lid", "interior", parent=parent, info={"Hinge": "At the rear end"}, out=(0, -s, .6))
    zt = _i(1.089, .6270, 1.110, .6265, 1.140, .6220, 1.180, .6120, 1.225, .6040, 1.270, .6010, 1.36, .5985, 1.594, .5940)
    xs = np.unique(np.r_[1.0900, 1.0910, 1.0930, np.linspace(1.099, 1.259, 28), np.linspace(1.27, 1.504, 15), 1.5940 - .085 * (1 - np.sin(np.linspace(0, np.pi / 2 * .985, 18)))])
    secs = []
    for x in xs:
        ho = .0140 + .0800 * math.sqrt(max(0, 1 - max(0, (x - 1.5090) / .085) ** 2)) + FACE * .5
        t = float(zt(x))
        rec = .0130 * float(step((x - 1.105) / .012) * (1 - step((x - 1.209) / .035)))                              # recess for the fingers
        q = min(1.0, (ho - .018) / .030)
        L = [(.0125, t - .0160), (.0125, t - .0030), (.0150, t - .0004), (.018 + (ho - .018) * .35, t + .0012 * q), (.018 + (ho - .018) * .70, t + .0004 * q), (ho - .0085 * q, t - .0016), (ho - .0030 * q, t - .0042), (ho - .0004, t - .0085),
             (ho, t - .0140), (ho, t - .0275 + rec), (ho - .0020 * q, t - .0290 + rec), (ho - .0075 * q, t - .0290 + rec), (ho - .0100 * q, t - .0275 + rec), (ho - .0110 * q, t - .0165), (.018 + (ho - .018) * .5, t - .0160)]
        L = np.array(L)
        secs.append([tuple(p) for p in flat(place(np.full(len(L), x), L[:, 1], L[:, 0]), s)])
    lib.loft(f"ar_lid_{sd}", secs, mat="leather", asm=c, smooth=45)
    on(f"ar_support_{sd}", [(-.0310, -.0210), (.0500, -.0100), (.0500, .0140), (-.0310, .0140)], 1.1590, .5620, 0, .0240, s, base=.0088, mat="dash_plastic", asm=c, bevel=.0020)
    cup_screw(f"ar_screw24_{sd}", 1.1390, .5620, .0330, s, c, mat="zinc", r=.0032)
    # 27: bearing at the rear end
    on(f"ar_bearing_{sd}", lib.rect2d(-.0180, .0180, -.0230, .0200, .0040, 4), 1.5260, .5520, 0, .0035, s, base=.0088, holes=[(-.0100, -.0130, .0022), (.0100, -.0130, .0022)], mat="plastic_black", asm=c)
    for i, u in enumerate((-.0100, .0100)):
        cup_screw(f"ar_screw28_{sd}{i}", 1.5260 + u, .5390, .0125, s, c, r=.0032)
    p, n, ex, ey = frame(1.5260, .5640, .0120, s)
    lib.cyl(f"ar_pin_{sd}", tuple(p), tuple(p + n * .0340), .0060, 20, .0006, mat="plastic_black", asm=c)
    on(f"ar_arm_{sd}", lib.rect2d(-.0100, .0100, -.0080, .0150, .0060, 5), 1.5260, .5640, .0260, .0320, s, base=.0088, mat="plastic_black", asm=c, bevel=.001)
    return a


# ------------------------------------------------------------------ 31-33: window switches
def switches(sd, s, parent):
    for i, x in enumerate(SWITCHES[sd]):
        k = f"{sd}{i}" if sd == "L" else sd
        a = Asm(f"window_switch_{k}", "Window switch", "electrics", parent=parent, info={"Side": "Driver's door has two" if sd == "L" else "Passenger's door has one"}, out=(0, -s, 0))
        on(f"ws_frame_{k}", lib.rect2d(-.0150, .0150, -.0260, .0260, .0035, 4), x, Z_SWITCH, 0, .0042, s, base=FACE, holes=[[tuple(q) for q in lib.rect2d(-.0085, .0085, -.0175, .0175, .0015, 3)]], mat="plastic_black", asm=a, bevel=.0014)
        on(f"ws_plate_{k}", lib.rect2d(-.0084, .0084, -.0174, .0174, .0014, 3), x, Z_SWITCH, -.0060, .0014, s, base=FACE, mat="bezel_black", asm=a, bevel=.0006)
        on(f"ws_body_{k}", lib.rect2d(-.0110, .0110, -.0205, .0205, .0016, 3), x, Z_SWITCH, -.0340, -.0062, s, base=FACE, mat="plastic_grey", asm=a, bevel=.0006)
        on(f"ws_grommet_{k}", lib.rect2d(-.0117, .0117, -.0215, .0215, .0020, 3), x, Z_SWITCH, -.0240, -.0040, s, base=FACE, holes=[[tuple(q) for q in lib.rect2d(-.0111, .0111, -.0206, .0206, .0016, 3)]], mat="rubber", asm=a)
        p, n, ex, ey = frame(x, Z_SWITCH, FACE, s)
        secs = []
        for h, w, v, c in ((.0010, .0044, .0060, 0), (.0040, .0040, .0050, 0), (.0070, .0036, .0034, .0008), (.0100, .0042, .0030, .0018), (.0130, .0050, .0034, .0026), (.0150, .0050, .0034, .0030), (.0162, .0040, .0024, .0032)):
            secs.append([tuple(p + n * h + ex * w * math.copysign(abs(math.cos(t)) ** .5, math.cos(t)) + ey * (c + v * math.copysign(abs(math.sin(t)) ** .5, math.sin(t)))) for t in np.linspace(0, 2 * math.pi, 24, endpoint=False)])
        lib.loft(f"ws_lever_{k}", secs, mat="plastic_black", asm=a, smooth=50)
        for j in range(4):
            q = p - n * .0340 + ey * (-.0120 + .0080 * j)
            lib.box(f"ws_blade_{k}{j}", -.0030, .0030, -.0004, .0004, -.0070, 0, mat="brass", asm=a).data.transform(_mat(q, ex, np.cross(n, ex), n))


def _mat(o, u, v, w):
    from mathutils import Matrix
    return Matrix([[u[0], v[0], w[0], o[0]], [u[1], v[1], w[1], o[1]], [u[2], v[2], w[2], o[2]], [0, 0, 0, 1]])


# ------------------------------------------------------------------ 804-05/33-38: rosette with the locking knob
def rosette(sd, s, parent):
    a = Asm(f"door_rosette_{sd}", "Inner lock knob and rosette", "interior", parent=parent, info={"Knob": "Locks the door"}, out=(0, -s, 0))
    x, z = ROSETTE
    p, n, ex, ey = frame(x, z, FACE, s)
    lib.lathe(f"rs_cover_{sd}", [(.0060, -.0046), (.0290, -.0046), (.0318, -.0036), (.0345, .0070), (.0368, .0128), (.0400, .0152), (.0430, .0146), (.0462, .0110), (.0474, .0070), (.0474, .0010), (.0450, .0010), (.0440, .0090), (.0400, .0128), (.0384, .0110), (.0340, -.0060), (.0060, -.0062)],
              origin=tuple(p), axis=tuple(n), seg=96, closed=True, mat="dash_plastic", asm=a)
    lib.lathe(f"rs_knob_{sd}", [(0, -.0040), (.0125, -.0040), (.0150, -.0010), (.0176, .0010), (.0184, .0030), (.0184, .0120), (.0174, .0140), (.0150, .0146), (0, .0146)], origin=tuple(p), axis=tuple(n), seg=72, mat="plastic_black", asm=a)
    for i in range(48):
        t = 2 * math.pi * i / 48
        q = ex * math.cos(t) + ey * math.sin(t)
        lib.cyl(f"rs_rib_{sd}{i}", tuple(p + q * .0184 + n * .0020), tuple(p + q * .0181 + n * .0128), .0006, 6, 0, mat="plastic_black", asm=a)
    lib.lathe(f"rs_cap_{sd}", [(0, .0166), (.0120, .0162), (.0142, .0150), (.0146, .0140), (0, .0140)], origin=tuple(p), axis=tuple(n), seg=56, mat="dash_plastic", asm=a)
    lib.cyl(f"rs_screw_{sd}", tuple(p + n * .0100), tuple(p + n * .0137), .0045, 20, .0006, mat="zinc", asm=a)
    lib.ring(f"rs_washer_{sd}", tuple(p + n * .0088), tuple(p + n * .0099), .0058, .0027, seg=20, mat="zinc", asm=a)
    return a


def build():
    global Y
    Y = _surface()
    for sd, s, _ in SIDES:
        a = panel(sd, s)
        foil(sd, s, door(sd))
        roll(sd, s, a)
        speaker(sd, s, a)
        pocket(sd, s, a)
        handle(sd, s, a)
        switches(sd, s, a)
        rosette(sd, s, a)
