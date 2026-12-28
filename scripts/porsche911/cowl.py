"""Porsche 911 SC (1983, USA): the ledge of the cowl under the rear edge of the front lid.

The lid has an open notch in its rear edge; the fresh-air grille 813-00/11..14 does not lift with the lid, it is screwed to the sloping face of the body
behind the lid's seal [F BaT-162 nos 29, 45, 232, 233; BaT-165 nos 236, 237]. The shape of the ledge between the photos is an estimate [E]: it has to
clear the underside of the closed lid above it and the bent arms of the hinges below it.
"""
import bmesh
import numpy as np
from carkit import lib
from carkit.lib import Asm
from . import skins as K
from . import fit
from . import kit as T
from .panel import Sheet, edge_line, region, round_poly

PAINT, INNER = "paint_body", "paint_inner"
XA = .4415                                                   # the ledge starts behind the turned edge of the cowl
NOTCH = (.3980, .4310, .2560, .2785)                         # front edge, rear edge; half widths there [F BaT-162 no. 232, scaled by the wiper shafts]
FRAME = (.0012, .0615, .2785)                                # grille frame on the face: upper and lower edge, half width [F BaT-162 no. 232, BaT-165 no. 236]
WIN = ((-.2520, -.0960), (-.0780, .0780), (.0960, .2520))    # its three windows [F BaT-162 no. 29]
WIN_D = (.0105, .0545)
SCREW_D = .0370
TABS = ((-.1710, .0170), (.2570, .0170), (-.0770, .0160))
SCREWS = (-.2652, -.0870, .0870, .2652)
LIP_Z = ([0, .20, .30, .40, .50, .545, .565, .60], [.8560, .8555, .8570, .8570, .8515, .8490, .8465, .8385])            # height of the lip over |y| [E]
_st = lambda t: np.clip(t, 0, 1) ** 2 * (3 - 2 * np.clip(t, 0, 1))                                                      # noqa: E731
_z = []

notch = region(round_poly([(NOTCH[0], -.32), (NOTCH[0], NOTCH[2], .004), (NOTCH[1], NOTCH[3], .0005), (.4480, .2901), (.4480, -.32)], 0, 5), "XY", sym=True)


def za(y):
    """Height of the ledge's upper end: under the turned edge of the cowl, which is only a hem over the grille: the black frame goes right up to it."""
    if not _z:
        P = edge_line(K.skin("B").cut(lambda P: XA - P[:, 0]).cut(lambda P: P[:, 0] - .60).cut(lambda P: np.abs(P[:, 1]) - .62), step=.006, pick=lambda q: len(q))[0]
        P = P[(P[:, 0] < XA + .0008) & (P[:, 1] > -.001)]
        P = P[np.argsort(P[:, 1])]
        _z.append(P[:, 1:])
    return np.interp(np.abs(y), _z[0][:, 0], _z[0][:, 1]) - .0040 - .0080 * _st((np.abs(y) - .2800) / .0080)


def lip(y):
    """Front edge of the ledge, where the seal stands: x and z. In front of the hinges it steps back, their arms swing round it."""
    y = np.abs(np.asarray(y, float))
    x = .3860 + .0275 * _st((y - .28) / .20) + .0195 * _st((y - .545) / .05)
    q = lambda v: np.interp(v, *LIP_Z)                                                                                   # noqa: E731
    z = q(y)
    for d in (.012, .024):
        z = z * .5 + .25 * q(y - d) + .25 * q(y + d)
    return x, z


def face(y, d, h=0.0):
    """Point of the sloping face: d metres down from its upper end, h above it."""
    y, d, h = np.broadcast_arrays(np.asarray(y, float), np.asarray(d, float), np.asarray(h, float))
    x1, z1 = lip(y)
    x0, z0 = np.full(y.shape, XA), za(y)
    ux, uz = x1 + .0040 - x0, z1 + .0030 - z0
    L = np.hypot(ux, uz)
    ux, uz = ux / L, uz / L
    return np.stack([x0 + ux * d + uz * h, y, z0 + uz * d - ux * h], -1)


def down(P):
    """Inverse of face(): distance from the upper end."""
    x1, z1 = lip(P[:, 1])
    z0 = za(P[:, 1])
    ux, uz = x1 + .0040 - XA, z1 + .0030 - z0
    return ((P[:, 0] - XA) * ux + (P[:, 2] - z0) * uz) / np.hypot(ux, uz)


def pane(y0, y1, d0, d1, r):
    """Rounded rectangle on the face, signed distance."""
    def f(P):
        qy, qd = np.abs(P[:, 1] - (y0 + y1) / 2) - (y1 - y0) / 2 + r, np.abs(down(P) - (d0 + d1) / 2) - (d1 - d0) / 2 + r
        return np.hypot(np.maximum(qy, 0), np.maximum(qd, 0)) + np.minimum(np.maximum(qy, qd), 0) - r
    return f


def ledge(shell):
    y = np.linspace(-.590, .590, 296)
    x, z = lip(y)
    L = np.hypot(x + .0040 - XA, z + .0030 - za(y))
    h = .0130 - .0113 * _st((np.abs(y) - .44) / .05)                                         # shallow over the hinges: their arms and brackets pass below
    rows = [face(y, L * k) for k in np.linspace(0, 1, 34)]
    for dx, dz in ((.0022, .0014), (.0008, .0004), (.0001, -.0012), (0, -.0030)):
        rows.append(np.stack([x + dx, y, np.maximum(z + dz, z - h * (1 + dz / .0100))], 1))
    rows.append(np.stack([x, y, z - h], 1))
    sh = Sheet.patch(np.array(rows), np.array([-.6, 0, .8])).without(pane(-.2555, .2555, WIN_D[0] - .0020, WIN_D[1] + .0020, .0060))
    sh.solid("cowl_ledge", PAINT, shell, thick=.0011, flange=.0020, inner=INNER)
    # tabs under the lip: two for the brackets of the board in front, one for the strap of the fresh-air blower [F BaT-162 nos. 230, 231]
    for k, (y0, w) in enumerate(TABS):
        T.pl(f"cowl_tab{k}", [(y0 - w, .8210), (y0 + w, .8210), (y0 + w, .8500), (y0 - w, .8500)], (.3872, 0, 0), (0, 1, 0), (0, 0, 1), 0, .0012, n=(1, 0, 0), holes=[(y0, .8325, .0034)], r=.0040, mat=INNER, asm=shell, bevel=.0002)
        T.nut(f"cowl_tab_nut{k}", (.3884, y0, .8325), (1, 0, 0), .010, shell, mat=INNER, h=.0050, bore=.0032)


def grille():
    a = Asm("cowl_grille", "Fresh-air intake grille", "body", info={"Feeds": "Fresh-air blower"}, out=(-.3, 0, 1))
    y, d = np.linspace(-FRAME[2] - .004, FRAME[2] + .004, 330), np.linspace(FRAME[0] - .003, FRAME[1] + .003, 46)
    D, Y = np.meshgrid(d, y, indexing="ij")
    sh = Sheet.patch(face(Y, D, .0030), np.array([-.6, 0, .8])).cut(pane(-FRAME[2], FRAME[2], FRAME[0], FRAME[1], .0040))
    for w in WIN:
        sh = sh.without(pane(*w, *WIN_D, .0050))
    sh.solid("cowl_grille_frame", "plastic_black", a, thick=.0011, flange=.0028)
    # 13: one strip of expanded metal behind the three windows, cells 8.8 wide [F BaT-162 no. 29], rows 3.6 apart [E]
    W, p, t = .0088, .0036, .0006
    bm = bmesh.new()
    for r in range(13):
        d0 = .0087 + r * p
        k = np.arange(4 * 60)
        yy = -.2620 + (k // 4 + np.array([0, .2, .5, .7])[k % 4] + .5 * (r % 2)) * W
        dd = d0 + p / 2 * np.array([-1, -1, 1, 1])[k % 4]
        m = np.abs(yy) < .2575
        yy, dd = yy[m], dd[m]
        n = np.gradient(np.stack([yy, dd], 1), axis=0)
        n = np.stack([-n[:, 1], n[:, 0]], 1) / np.linalg.norm(n, axis=1, keepdims=True) * t
        R = [[bm.verts.new(q) for q in s] for s in np.stack([face(yy + a * n[:, 0], dd + a * n[:, 1], h) for a, h in ((-1, .0015), (1, .0015), (1, .0007), (-1, .0007))], 1)]
        for q0, q1 in zip(R[:-1], R[1:]):
            for i in range(4):
                bm.faces.new((q0[i], q0[(i + 1) % 4], q1[(i + 1) % 4], q1[i]))
        bm.faces.new(R[0][::-1])
        bm.faces.new(R[-1])
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    lib.obj_from_bm("cowl_grille_mesh", bm, mat="plastic_black", asm=a, smooth=0, bevel=0)
    # 12: tapping screws B 3,5 x 13 in raised eyes; the two in the bars go into the clips 14 behind the mesh
    for i, yc in enumerate(SCREWS):
        c, n = face(yc, SCREW_D, .0030), face(yc, SCREW_D, 1.0) - face(yc, SCREW_D, 0.0)
        lib.lathe(f"cowl_grille_eye{i}", [(.0046, -.0002), (.0050, .0008), (.0058, .0008), (.0064, -.0002)], origin=c, axis=n, seg=28, closed=True, mat="plastic_black", asm=a)
        lib.lathe(f"cowl_grille_screw{i}", [(0, .0020), (.0014, .0019), (.0027, .0012), (.0034, 0), (.0016, -.0010), (.0016, -.0110), (0, -.0128)], origin=c, axis=n, seg=20, mat="black_paint", asm=a)
        s = lib.box(f"cowl_grille_slot{i}", -.0022, .0022, -.0004, .0004, -.0004, .0004, mat="steel_dark", bevel=0)
        ex, ey = np.array([0, 1.0, 0]), np.cross(n, [0, 1.0, 0])
        from mathutils import Matrix
        for j, (u, v) in enumerate(((ex, ey), (ey, -ex))):
            q = s if j == 0 else lib.box(f"cowl_grille_slot{i}b", -.0022, .0022, -.0004, .0004, -.0004, .0004, mat="steel_dark", bevel=0)
            q.data.transform(Matrix([[u[0], v[0], n[0], c[0] + n[0] * .0018], [u[1], v[1], n[1], c[1] + n[1] * .0018], [u[2], v[2], n[2], c[2] + n[2] * .0018], [0, 0, 0, 1]]))
            lib.join(f"cowl_grille_cross{i}{j}", [q], asm=a)
        if 0 < i < 3:
            from . import kit as T
            T.pl(f"cowl_grille_clip{i - 1}", [(-.0070, -.0090), (.0070, -.0090), (.0070, .0090), (-.0070, .0090)], face(yc, SCREW_D, -.0010), ex, ey, -.0010, 0, n=n, holes=[(0, 0, .0017)], mat="zinc", asm=a, bevel=0)


def under_lid(x, y):
    """Lowest metal of the closed lid above the seal."""
    out = np.empty(len(y))
    for i, (u, v) in enumerate(zip(x, y)):
        q = fit.cut("hood_frame", 1, float(v), lambda q: np.abs(q[:, 0] - u) < .0060)
        out[i] = q[:, 2].min() if len(q) else np.nan
    g = np.isfinite(out)
    return np.interp(np.arange(len(out)), np.flatnonzero(g), out[g])


def seal_line(line):
    """The rear run of the lid's seal moves forward from the edge of the cowl onto the lip of the ledge."""
    P, N, O = (np.array(q) for q in line)
    m = np.flatnonzero((P[:, 0] > .4390) & (np.abs(P[:, 1]) < .5900))
    y = P[m, 1]
    x, z = lip(y)
    H = under_lid(x + .0060, y)
    i = np.argsort(y)
    q = H[i]
    for _ in range(6):
        q = np.minimum(np.convolve(np.pad(q, 2, "edge"), np.ones(5) / 5, "valid"), H[i] + .0006)
    H[i] = q
    w = _st((.5900 - np.abs(y)) / .030)[:, None]
    P1 = np.stack([x + .0125, y, H + .0126], 1)
    foot = np.zeros(len(P))
    foot[m] = (z - P1[:, 2]) * w[:, 0]
    P[m] = P[m] * (1 - w) + P1 * w
    N[m] = N[m] * (1 - w) + np.array([0, 0, 1.0]) * w
    O[m] = O[m] * (1 - w) + np.array([1.0, 0, 0]) * w
    N /= np.linalg.norm(N, axis=1, keepdims=True)
    O -= N * np.sum(O * N, 1, keepdims=True)
    O /= np.linalg.norm(O, axis=1, keepdims=True)
    W = np.zeros(len(P))
    W[m] = w[:, 0]
    return (P, N, O), W, foot
