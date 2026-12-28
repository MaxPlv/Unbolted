"""Porsche 911 SC (1983, USA): centre console (catalogue 809-15) with the controls of the air conditioning (813-40/15-21) and the fader (003-00).

The frame is described in its own unrolled coordinates: s runs down the leaning front from the top edge and on along the tunnel, y across, h outwards from the rim.
"""
import math
import numpy as np
from mathutils import Matrix, Vector
from carkit import lib
from carkit.lib import Asm
from . import kit as T
from .controls import PInk
from .dash_fit import dish, fan, lines, poly_line
from .elec_kit import F, block, spade
from .levers import TRAY, XG
from .panel import Sheet, region
from .tub import tun

# rim seen from the side (x, z): top, corner of both tangents, rear end; radius of the bend between them [F BaT-165 no. 187, 188, BaT-162 no. 143, 144 through solved cameras]
A, E, R = np.array([.5970, .5500]), np.array([.7247, .3126]), np.array([.9700, .3360])
RB = .2760
UP = .2106                                                          # end of the leaning part along the rim


def FL(x):
    """Carpet on the tunnel."""
    return float(tun(x)) + .0066


def _path():
    a, b = (A - E) / np.hypot(*(A - E)), (R - E) / np.hypot(*(R - E))
    th = math.acos(float(a @ b))
    m = (a + b) / np.hypot(*(a + b))
    c = E + m * RB / math.sin(th / 2)
    t0, t1 = E + a * RB / math.tan(th / 2), E + b * RB / math.tan(th / 2)
    q0, q1 = math.atan2(*(t0 - c)[::-1]), math.atan2(*(t1 - c)[::-1])
    q1 += 2 * math.pi * round((q0 - q1) / (2 * math.pi))
    P = np.array([A] + [c + RB * np.array([math.cos(q), math.sin(q)]) for q in np.linspace(q0, q1, 40)] + [R])
    s = np.r_[0, np.cumsum(np.hypot(*np.diff(P, axis=0).T))]
    q = np.linspace(0, s[-1], 220)
    P = np.stack([np.interp(q, s, P[:, 0]), np.interp(q, s, P[:, 1])], 1)
    g = np.gradient(P, axis=0)
    g /= np.hypot(*g.T)[:, None]
    return q, P, np.stack([-g[:, 1], g[:, 0]], 1) * -1


S_, P_, N_ = _path()
if N_[:, 1].mean() < 0:
    N_ = -N_
L = S_[-1]
# half width of the rim: widest at the elbow, narrow at the rear [F]
_w = np.interp(P_[:, 0], [.5970, .6500, .7200, .7700, .8300, .9000, .9700], [.0685, .0750, .0781, .0765, .0698, .0592, .0481])
_w = np.convolve(np.pad(_w, 12, mode="reflect", reflect_type="odd"), np.ones(25) / 25, "valid")
HW = lambda s: float(np.interp(s, S_, _w))                                                                        # noqa: E731
_tx, _tz = np.array(TRAY).T


def _depth():
    """How far the inner edge of the frame reaches down: 22 mm, at the elbow down to the floor of the tray."""
    out = []
    for s, p, n in zip(S_, P_, N_):
        h = np.linspace(0, .080, 401)
        x, z = p[0] - n[0] * h, p[1] - n[1] * h
        k = np.nonzero(z < np.interp(x, _tx, _tz))[0]
        out.append(.0225 if s < UP - .0300 or not len(k) else max(.0225, h[k[0]] - .0008))
    return np.convolve(np.pad(out, 4, mode="edge"), np.ones(9) / 9, "valid")


DEEP = _depth()


def M(s, y, h):
    p = [np.interp(s, S_, P_[:, k]) + h * np.interp(s, S_, N_[:, k]) for k in (0, 1)]
    return Vector((p[0], y, p[1]))


def loop(inset, k=1.0):
    """Closed outline in (s, y), `inset` from the outer edge; the steps are narrower beside the gearshift sleeve."""
    P = []
    r = max(.0230 - inset, .0040)
    rr = max(.0160 - inset, .0030)
    low = lambda s: float(np.interp(s, [UP - .010, UP + .030], [1.0, .82]))                                         # noqa: E731
    y = lambda s: HW(s) - inset * low(s)                                                                                # noqa: E731
    s0, s1 = inset, L - inset
    for t in np.linspace(0, 1, 8):
        a = t * math.pi / 2
        P.append((s0 + r - r * math.sin(math.pi / 2 - a), None, r * (1 - math.sin(a))))
    out = [(s, y(s) - d) for s, _, d in P]
    out += [(s, y(s)) for s in np.linspace(s0 + r, s1 - rr, 44)[1:-1]]
    for t in np.linspace(0, 1, 7):
        a = t * math.pi / 2
        s = s1 - rr + rr * math.sin(a)
        out.append((s, y(s) - rr * (1 - math.cos(a))))
    return out + [(s, -v) for s, v in out[::-1]]


def shell():
    a = Asm("centre_console", "Centre console", "interior", info={"Fixed with": "Screws to the tunnel", "Size": "134 x 332 mm"}, out=(0, 0, 1))
    # padded roll, two steps down to the plate
    prof = [(.0012, -.0260), (.0010, -.0048), (.0000, -.0038), (.0000, -.0020), (.0010, .0010), (.0042, .0026), (.0080, .0024), (.0102, .0010), (.0112, -.0010), (.0116, -.0058), (.0130, -.0064), (.0134, -.0124), (.0148, -.0130), (.0152, -.0190), (.0160, -.0197), (.0166, None), (.0148, None),
            (.0132, -.0198), (.0116, -.0132), (.0098, -.0066), (.0084, -.0014), (.0060, -.0004), (.0026, -.0030), (.0019, -.0050), (.0019, -.0260)]
    G = np.array([[tuple(M(s, y, -float(np.interp(s, S_, DEEP)) if h is None else h)) for s, y in loop(i)] for i, h in prof])
    import bmesh
    bm = bmesh.new()
    V = [[bm.verts.new(p) for p in row] for row in G]
    n, m = len(V), len(V[0])
    for i in range(n):
        for j in range(m):
            bm.faces.new([V[i][j], V[(i + 1) % n][j], V[(i + 1) % n][(j + 1) % m], V[i][(j + 1) % m]])
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    lib.obj_from_bm("cc_frame", bm, mat="dash_vinyl", asm=a, bevel=0, smooth=50)
    # side and rear walls down to the carpet, one curved piece: lines from the rim to the lower edge
    g, out = walls_grid()
    sh = Sheet.patch(g, out)
    sh.solid("cc_side", "dash_plastic", a, thick=.0026, flange=.0024)
    # tab with the rear screw, inside
    zt = FL(R[0] - .012)
    T.pl("cc_tab", lib.rect2d(-.0190, -.0020, -.0100, .0100, .0040, 4), (R[0], 0, zt), (1, 0, 0), (0, 1, 0), 0, .0018, n=(0, 0, 1), holes=[(-.0125, 0, .0024)], mat="dash_plastic", asm=a, bevel=.0004)
    T.allen("cc_screw_rear", (R[0] - .0125, 0, zt + .0018), (0, 0, 1), .0040, a, mat="zinc", h=.0014, L=.013)
    # floor: comes down from the cassettes, runs on under the sleeve of the lever to the rear
    P = np.array(T.smooth_path([(x, 0, z) for x, z in TRAY], 5))[:, [0, 2]]
    rows = []
    for x, z in P:
        w = HW(S_[np.argmin(np.hypot(P_[:, 0] - x, P_[:, 1] - z))]) - .0128
        rows.append([(x, w * t, z + .0008 * abs(t) ** 6) for t in np.linspace(-1, 1, 31)])
    g = np.array(rows)
    Sheet.patch(g, np.broadcast_to(np.array([.3, 0, .95]), g.shape)).without(region(lib.circle2d(XG, 0, .0518, 48), "XY")).solid("cc_tray", "dash_plastic", a, thick=.0020, flange=.0010)
    g0 = walls_grid()[0]
    n0 = len(g0) // 2
    for s in (-1, 1):
        for i, (x, z) in enumerate(((.5860, .4900), (.6580, .3350), (.9300, .3120))):
            side = g0[:n0] if g0[0, 0, 1] * s > 0 else g0[n0:]
            u, v = np.unravel_index(np.argmin(np.hypot(side[..., 0] - x, side[..., 2] - z)), side.shape[:2])
            u, v = min(max(u, 1), len(side) - 2), min(max(v, 1), side.shape[1] - 2)
            m = np.cross(side[u + 1, v] - side[u - 1, v], side[u, v + 1] - side[u, v - 1])
            m = Vector(m / np.linalg.norm(m))
            m = m if m.y * s > 0 else -m
            c = Vector(side[u, v])
            T.allen(f"cc_screw{s:+d}{i}", tuple(c), tuple(m), .0036, a, mat="enamel_black", h=.0012, washer=.0052 if i == 0 else None, L=.013)
            ex = (Vector((1, 0, 0)) - m * m.x).normalized()
            T.pl(f"cc_nut{s:+d}{i}", lib.rect2d(-.0060, .0060, -.0050, .0050, .0010, 2), tuple(c - m * .0030), tuple(ex), tuple(m.cross(ex)), -.0008, 0, n=tuple(m), mat="zinc", asm=a)
    return a


def walls_grid():
    """Side and rear walls: rows along the rim's outline, 14 points from the rim down to the lower edge; and the outward directions."""
    front = np.array([(.5830, .5350), (.5640, .5150), (.5560, .5020), (.5490, .4700), (.5475, .4400), (.5520, .4050), (.5620, .3700), (.5750, .3300), (.5860, FL(.5860)), (.6300, FL(.6300)), (.6900, FL(.6900))])
    fs = np.r_[0, np.cumsum(np.hypot(*np.diff(front, axis=0).T))]
    sa = float(np.interp(.6900, P_[:, 0], S_))
    rows, out = [], []
    pts = [q for q in loop(0) if q[0] > .0040]
    for s, y in pts:
        t = M(s, y, -.0040)
        x0 = float(np.interp(s, S_, P_[:, 0]))
        b = [np.interp(s / sa * fs[-1], fs, front[:, k]) for k in (0, 1)] if s < sa else [x0, FL(x0)]
        rows.append([(t.x + (b[0] - t.x) * v, y, t.z + (b[1] - t.z) * v) for v in np.linspace(0, 1, 14)])
        rear_ = np.clip((x0 - .9580) / .010, 0, 1)
        out.append([(float(rear_), math.copysign(1.0001 - .6 * float(rear_), y), 0)] * 14)
    return np.array(rows), np.array(out)


def cap(parent):
    """2: closes the leaning part towards the front of the car."""
    a = Asm("console_cap", "Centre console cap", "interior", parent=parent, info={"Fixed with": "4 tapping screws"}, out=(-1, 0, .3))
    t = M(.0120, 0, -.0240)
    P = [(t.x, t.z), (.5790, .5290), (.5500, .5000), (.5420, .4400), (.5570, .3700), (.5780, FL(.5780)), (.6450, FL(.6450)), (.6380, .3330)]
    q = M(UP - .030, 0, -.0240)
    P += [(q.x - .0040, q.z)]
    ob = T.pl("cp_shell", P, (0, -.0620, 0), (1, 0, 0), (0, 0, 1), 0, .1240, n=(0, 1, 0), mat="dash_plastic", asm=a, bevel=.0130)
    c = np.mean(np.array(P), 0)
    I = [tuple(np.array(p) + (c - np.array(p)) / np.hypot(*(c - np.array(p))) * .0040) for p in P]
    I[0], I[-1] = (P[0][0] + .030, P[0][1] + .020), (P[-1][0] + .040, P[-1][1] + .010)                               # open at the frame
    I[5], I[6], I[7] = (P[5][0] + .004, P[5][1] - .02), (P[6][0] + .030, P[6][1] - .02), (P[7][0] + .030, P[7][1])       # and at the bottom
    cut = T.pl("cp_cut", I, (0, -.0595, 0), (1, 0, 0), (0, 0, 1), 0, .1190, n=(0, 1, 0), mat="dash_plastic")
    T.safe_cut(ob, [cut], keep=.02)
    return a


def knob(name, s, y, a, h0=-.0200):
    """19: like the round switches of the dashboard."""
    p, n = M(s, y, h0), (M(s, 0, 1) - M(s, 0, 0)).normalized()
    ey = (M(s - .01, 0, 0) - M(s, 0, 0)).normalized()
    h = dish(name, p, n, a)
    lib.cyl(f"{name}_shaft", tuple(p - n * .0100), tuple(p + n * .0058), .0030, 16, 0, mat="steel", asm=a)
    return p, n, ey, PInk(p + n * h, (0, 1, 0), ey, n)


def panel(parent):
    a = Asm("cassette_carrier", "Cassette carrier", "interior", parent=parent, info={"Holds": "Cassettes, A/C controls"}, out=(.8, 0, .5))
    ey, n = (M(.02, 0, 0) - M(.04, 0, 0)).normalized(), (M(.04, 0, 1) - M(.04, 0, 0)).normalized()
    o = M(.0444, 0, -.0200)
    KY, FY, SK = .0319, (-.0112, .0112), .0432
    T.pl("cs_plate", lib.rect2d(-.0530, .0530, -.0245, .0245, .0040, 4), o, (0, 1, 0), ey, -.0024, 0, n=n, holes=[(-KY, 0, .0075), (KY, 0, .0075), [tuple(p) for p in lib.rect2d(-.0100, .0100, -.0195, .0195, .0010, 2)]], mat="dash_plastic", asm=a, bevel=.0005)
    # tray for the cassettes: back, sides, step under the plate, ribs
    s0, s1 = .0690, UP - .0300
    f = lambda s, y, h: tuple(M(s, y, h))                                                                           # noqa: E731
    T.pl("cs_step", [(-.0530, 0), (.0530, 0), (.0530, -.0440), (-.0530, -.0440)], M(s0, 0, -.0205), (0, 1, 0), tuple(n), -.0010, .0010, n=tuple(ey), mat="dash_plastic", asm=a)
    mid = M((s0 + s1) / 2, 0, -.0640)
    half = (s1 - s0) / 2
    T.pl("cs_back", lib.rect2d(-.0530, .0530, -half - .004, half, .0010, 2), mid, (0, 1, 0), ey, -.0020, 0, n=n, mat="dash_plastic", asm=a)
    T.pl("cs_floor", [(-.0530, 0), (.0530, 0), (.0530, -.0420), (-.0530, -.0420)], M(s1, 0, -.0220), (0, 1, 0), tuple(n), -.0010, .0010, n=tuple(ey), mat="dash_plastic", asm=a)
    for i, y in enumerate((-.0530, -.0318, -.0106, .0106, .0318, .0530)):
        top = -.0230 if abs(y) > .05 else -.0300
        q = [(half, top + .0640), (half, 0), (-half, 0), (-half, max(top, -.0230 if abs(y) > .05 else -.0400) + .0640)]
        T.pl(f"cs_rib{i}", q, mid + Vector((0, y, 0)), ey, n, -.0011, .0011, n=(0, 1, 0), mat="dash_plastic", asm=a, bevel=.0004)
    # 5: stop
    b = Asm("cassette_stop", "Cassette stop", "interior", parent=a, info={"Size": "135 x 37 mm"}, out=(.6, 0, .6))
    for i in range(3):
        T.pl(f"st5_rib{i}", lib.rect2d(-.0495, .0495, i * .0062, i * .0062 + .0036, .0012, 2), M(s1 - .0050, 0, -.0610), (0, 1, 0), ey, -.0008, .0040, n=n, mat="rubber", asm=b)
    # 003-00: fader for the loudspeakers in front and at the rear
    c = Asm("fader", "Loudspeaker fader", "electrics", parent=a, info={"Balance": "Front / rear"}, out=(.8, 0, .5))
    T.pl("fd_frame", lib.rect2d(FY[0], FY[1], -.0208, .0208, .0024, 4), o, (0, 1, 0), ey, 0, .0018, n=n, holes=[[tuple(p) for p in lib.rect2d(-.0062, .0062, -.0118, .0118, .0008, 2)]], mat="bezel_black", asm=c, bevel=.0005)
    R_ = .0175
    lib.cyl("fd_wheel", tuple(o - n * (R_ - .0052) - Vector((0, .0052, 0))), tuple(o - n * (R_ - .0052) + Vector((0, .0052, 0))), R_, 72, .0004, mat="plastic_black", asm=c)
    for i in range(48):
        x = i * 2 * math.pi / 48
        d = n * math.cos(x) + ey * math.sin(x)
        if i:
            lib.cyl(f"fd_tooth{i}", tuple(o - n * (R_ - .0052) + d * (R_ + .0001) - Vector((0, .0050, 0))), tuple(o - n * (R_ - .0052) + d * (R_ + .0001) + Vector((0, .0050, 0))), .0005, 6, 0, mat="plastic_black", asm=c)
    T.pl("fd_mark", lib.rect2d(-.0050, .0050, -.0006, .0006, .0002, 1), o + n * .0052, (0, 1, 0), ey, -.0002, .0004, n=n, mat="gauge_white", asm=c)
    T.pl("fd_body", lib.rect2d(-.0095, .0095, -.0185, .0185, .0020, 3), o, (0, 1, 0), ey, -.0330, -.0030, n=n, holes=[[tuple(p) for p in lib.rect2d(-.0056, .0056, -.0179, .0179, .0008, 2)]], mat="plastic_grey", asm=c)
    k = PInk(o + n * .0018, (0, 1, 0), ey, n)
    for e in (1, -1):
        lines(k, poly_line([(-.0022, e * .0150 - .0014 * e), (.0022, e * .0150 - .0014 * e), (.0022, e * .0150 - .0002 * e), (.0044, e * .0150 + .0020 * e), (-.0044, e * .0150 + .0020 * e), (-.0022, e * .0150 - .0002 * e)], True), .00055)
    k.make("fd_symbol", c)
    # 15 with knob 19 and cap 20
    d = Asm("ac_thermostat", "A/C temperature switch", "interior", parent=a, info={"Senses": "Evaporator temperature"}, out=(.8, 0, .5))
    p, nn, up, k = knob("at_knob", SK, -KY, d)
    g = F(p, (0, 1, 0), up, nn)                                   # flat box behind a flange, two blades side by side on its rear; the capillary leaves at a corner [K 813-40/15]
    g.pl("at_flange", lib.rect2d(-.0170, .0170, -.0100, .0100, .0015, 3), -.0040, -.0028, holes=[(0, 0, .0034)], mat="zinc", asm=d, bevel=.0002)
    block("at_body", g, lib.fillet2d(lib.rect2d(-.0160, .0160, -.0085, .0085), .0015, 3), -.0290, -.0040, r=.0008, mat="zinc", asm=d)
    for i, u in enumerate((-.0062, .0062)):
        spade(f"at_blade{i}", g(u, -.0015, -.0290), -nn, (0, 1, 0), d)
    lib.cyl("at_outlet", g(.0125, .0052, -.0288), g(.0125, .0052, -.0335), .0021, 16, .0003, mat="copper", asm=d)
    # crescent that grows round the knob, 17 across [F BaT-165 no. 198]
    out = [(.0086 * math.cos(t), .0086 * math.sin(t)) for t in np.radians(np.linspace(5, 282, 40))]
    inn = [(-.0002 + r * math.cos(t), r * math.sin(t)) for t in np.radians(np.linspace(282, 5, 40)) for r in [float(np.interp(math.degrees(t), [5, 60, 120, 180, 282], [.0086, .0062, .0050, .0045, .0032]))]]
    lines(k, poly_line(out + inn[:-1], True), .0006)
    k.make("at_symbol", d)
    # 16 with rosette 17, knob holder 18, knob 19 and cap 21
    e = Asm("ac_blower_switch", "A/C blower switch", "interior", parent=a, info={"Positions": "0 - 3"}, out=(.8, 0, .5))
    p, nn, up, k = knob("ab_knob", SK, KY, e)
    lib.ring("ab_rosette", tuple(p), tuple(p + nn * .0030), .0170, .0045, seg=48, mat="bezel_black", asm=e, bevel=.0004)
    g = F(p, (0, 1, 0), up, nn)                                   # square housing in a sheet frame, five flat blades on its rear [K 813-40/16]
    g.pl("ab_frame", lib.rect2d(-.0165, .0165, -.0155, .0155, .0015, 3), -.0040, -.0028, holes=[(0, 0, .0034)], mat="zinc", asm=e, bevel=.0002)
    for i, u in enumerate((-.0162, .0162)):
        g.pl(f"ab_frame_side{i}", lib.rect2d(u - .0005, u + .0005, -.0060, .0060), -.0140, -.0030, mat="zinc", asm=e, bevel=.0001)
    block("ab_body", g, lib.fillet2d(lib.rect2d(-.0155, .0155, -.0150, .0150), .0018, 3), -.0225, -.0040, r=.0010, mat="plastic_black", asm=e)
    for i, (u, v) in enumerate(((-.0070, .0090), (-.0070, 0), (-.0070, -.0090), (.0070, .0045), (.0070, -.0045))):
        spade(f"ab_blade{i}", g(u, v, -.0225), -nn, (0, 1, 0), e)
    fan(k, 0, 0, .0054)
    for q, t in (("3", 94), ("2", 62), ("1", 27), ("0", -2)):
        k.text(q, .0075 * math.cos(math.radians(t)), .0075 * math.sin(math.radians(t)), .0024)
    k.make("ab_symbol", e)
    return a


def build():
    a = shell()
    cap(a)
    panel(a)
