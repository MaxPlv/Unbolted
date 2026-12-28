"""Porsche 911 SC (1983, USA): the two condensers of the air conditioning with everything that carries them, catalogue 813-45 and 813-55.

Front [S figure 813-45, large parts 1.0 mm per pixel; F BaT-162 nos. 223, 224, 249, 250]: condenser 1 and stone guard 2 hang under the open floor of the nose, the bar 6 below
them; baffle 14, blower 15 and intake manifold 16 stand on the floor in the luggage compartment.  Drier 22 [F BaT-162 no. 251]: upper rear corner of the left front wheel arch.
Rear [S figure 813-55; F BaT-162 no. 217, camera fitted to the lid, +-10 mm; BaT-165 nos. 252, 268, 279]: condenser under the engine lid grille.
Not seen on any source and therefore estimated [E]: the hidden right end and the return pipe of the front condenser, height of the front condenser above the bar, lean of the drier,
the way the front corners of the rear condenser are screwed to the lid.
"""
import math

import bmesh
import numpy as np
from mathutils import Vector

from carkit import lib
from carkit.lib import Asm
from . import kit as T
from . import skins as K
from . import spec as C
from .engine_intake import hull, worm
from .engine_oil_lines import male
from .hardware import _pt, hexhead
from .heating import shell
from .panel import half, inter, region

V = Vector
BLK, ZN, ZY, ST = "black_paint", "zinc", "zinc_yellow", "steel_dark"
RT = .0048                                                          # tubes 3/8 in


# ------------------------------------------------------------------ shapes
CB_PLUG = V((-.6490, -.2510, .4315)) + V((-.12, -.99, 0)).normalized() * .0160, V((-.12, -.99, 0)).normalized()       # two-pole plug of the front blower: mating face, direction

def finpack(name, M, s0, s1, ys, d0, d1, asm, mat, amp, n, t=.00028):
    """Corrugated sheet fins: M(s, y, d) gives the point, every fin runs along s at its own y."""
    bm = bmesh.new()
    S = np.linspace(s0, s1, n + 1)
    for y in ys:
        R = []
        for k, s in enumerate(S):
            w = y + (amp if k % 2 else -amp)
            R.append([bm.verts.new(M(s, w + a, b)) for a, b in ((-t / 2, d0), (t / 2, d0), (t / 2, d1), (-t / 2, d1))])
        for A, B in zip(R[:-1], R[1:]):
            for j in range(4):
                bm.faces.new((A[j], A[(j + 1) % 4], B[(j + 1) % 4], B[j]))
        bm.faces.new(R[0][::-1])
        bm.faces.new(R[-1])
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    return lib.obj_from_bm(name, bm, mat=mat, asm=asm, smooth=None)


def grid_sheet(name, path, ys, solid, t, mat, asm):
    """Sheet along `path` (x, z) and across ys; cells for which solid(i, j) is false stay open.  The wall t lies on the left of the path."""
    P = np.array(path, float)
    d = np.diff(P, axis=0)
    d /= np.linalg.norm(d, axis=1, keepdims=True)
    n = np.zeros_like(P)
    n[:-1] += np.stack([-d[:, 1], d[:, 0]], 1)
    n[1:] += np.stack([-d[:, 1], d[:, 0]], 1)
    n /= (n ** 2).sum(1, keepdims=True) / np.where((np.arange(len(P)) % (len(P) - 1)) == 0, 1, 2)[:, None]
    I = P + n * t
    bm = bmesh.new()
    vs = {}

    def v(i, j, k):
        if (i, j, k) not in vs:
            x, z = (I if k else P)[i]
            vs[i, j, k] = bm.verts.new((x, ys[j], z))
        return vs[i, j, k]
    m, w = len(P) - 1, len(ys) - 1
    ok = [[solid(i, j) for j in range(w)] for i in range(m)]
    on = lambda i, j: 0 <= i < m and 0 <= j < w and ok[i][j]                                   # noqa: E731
    for i in range(m):
        for j in range(w):
            if not ok[i][j]:
                continue
            q = ((i, j), (i + 1, j), (i + 1, j + 1), (i, j + 1))
            bm.faces.new([v(a, b, 0) for a, b in q])
            bm.faces.new([v(a, b, 1) for a, b in q[::-1]])
            for (a, b), (di, dj) in zip(zip(q, q[1:] + q[:1]), ((0, -1), (1, 0), (0, 1), (-1, 0))):
                if not on(i + di, j + dj):
                    bm.faces.new((v(*b, 0), v(*a, 0), v(*a, 1), v(*b, 1)))
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    return lib.obj_from_bm(name, bm, mat=mat, asm=asm, smooth=30)


def ubend(name, M, sa, da, sb, db, y, out, flat=1.0, r=RT):
    """Return bend between the tubes (sa, da) and (sb, db) at the end y, to the side `out`."""
    R = math.hypot(sb - sa, db - da) / 2
    P = []
    for t in np.linspace(0, math.pi, 15):
        c = (1 - math.cos(t)) / 2
        P.append(M(sa + (sb - sa) * c, y + out * R * math.sin(t) * flat, da + (db - da) * c))
    return lib.tube(name, [M(sa, y - out * .003, da)] + P + [M(sb, y - out * .003, db)], r, seg=16, mat=BLK)


def strip(name, P, w, t, mat, asm, ax=(0, 1, 0), bevel=.0003):
    """Flat bar of the thickness t folded along the line P, w wide along ax; the line is the middle of the wall."""
    P = [V(p) for p in P]
    ax = V(ax).normalized()
    secs = []
    for i, p in enumerate(P):
        a = (P[i] - P[i - 1]).normalized() if i else None
        b = (P[i + 1] - P[i]).normalized() if i < len(P) - 1 else None
        d = ((a or b) + (b or a)).normalized()
        n = ax.cross(d).normalized()
        k = t / 2 / max(n.dot(ax.cross(b or a)), .4)
        secs.append([p + n * k - ax * w / 2, p + n * k + ax * w / 2, p - n * k + ax * w / 2, p - n * k - ax * w / 2])
    return lib.loft(name, secs, mat=mat, asm=asm, smooth=30, bevel=bevel)


def rbolt(name, p, d, L, asm, r=.0024, af=.010, wash=.0060, mat=ZN):
    """Bolt with lock ring and washer; p on the seat, d outwards, shank L beyond the seat."""
    p, d = V(p), V(d).normalized()
    lib.cyl(name + "_washer", p, p + d * .0012, wash, seg=24, edge=.0002, mat=mat, asm=asm)
    lib.ring(name + "_lock", p + d * .0012, p + d * .0028, af * .47, r * 1.06, seg=24, mat=ST, asm=asm)
    T.bolt(name, p + d * .0028, d, af, asm, mat=mat, h=af * .4, shank=r, L=L + .0028)


# ------------------------------------------------------------------ front: 813-45
X0, X1, Y0, Y1, Z0, Z1 = -.6885, -.5735, -.1850, .2050, .2530, .2850
LOW, UPP = [X0 + .0070 + .0225 * i for i in range(5)], [X0 + .0175 + .0225 * i for i in range(5)]
ZL, ZU = .2600, .2760


def front():
    F = lambda x, y, z: (x, y, z)                                                               # noqa: E731
    a = Asm("ac_condenser_front", "Front condenser", "ancillaries", info={"Refrigerant": "R12", "Cooled by": "Its own electric blower"}, out=(0, 0, -.8))
    finpack("cf1_fins", F, X0, X1, np.linspace(Y0 + .0012, Y1 - .0012, 131), Z0, Z1, a, "alu", .0005, 10)
    ob = []
    for z, xs in ((ZL, LOW), (ZU, UPP)):
        for i, x in enumerate(xs):
            ob.append(lib.cyl(f"t{z}{i}", (x, Y0 - .0045, z), (x, Y1 + .0045, z), RT, seg=16, mat=BLK, bevel=0))
        for p, q in ((1, 2), (3, 4)):
            ob.append(ubend(f"ul{z}{p}", F, xs[p], z, xs[q], z, Y0 - .0030, -1, .60))
        for p, q in ((0, 1), (2, 3)):
            ob.append(ubend(f"ur{z}{p}", F, xs[p], z, xs[q], z, Y1 + .0030, 1, .60))
    # headers: a short closed pipe across both layers, on the left with the front fitting, on the right with the return pipe
    d = V((UPP[0] - LOW[0], 0, ZU - ZL)).normalized()
    for nm, xa, y in (("hl", LOW[0], Y0 - .0155), ("hr", LOW[4], Y1 + .0085)):
        m = V((xa + (UPP[0] - LOW[0]) / 2, y, (ZL + ZU) / 2))
        ob.append(lib.lathe(nm, [(0, -.0170), (.0040, -.0165), (.0062, -.0145), (.0062, .0145), (.0040, .0165), (0, .0170)], origin=m, axis=d, seg=24, mat=BLK, smooth=40))
        for x, z in ((xa, ZL), (xa + UPP[0] - LOW[0], ZU)):
            ob.append(lib.cyl(nm + f"{z}", (x, y, z), (x, Y0 if y < 0 else Y1, z), RT, seg=16, mat=BLK, bevel=0))
    lib.join("cf1_tubes", ob, a)
    # fittings 5/8 in at the car's left end: the front one points straight to the left, the rear one forwards and to the left
    m = V(((LOW[0] + UPP[0]) / 2, Y0 - .0155, .2680))
    q = male("cf1_union_in", m + V((0, -.0440, 0)), (0, -1, 0), .0062, a, af=.019, mat=BLK, rt=.0073)
    lib.cyl("cf1_stub_in", m, q, .0062, seg=20, mat=BLK, asm=a, bevel=0)
    e = V((-.470, -.860, .200)).normalized()                                     # its hose rises and crosses above the other one [F no. 250]
    tip = V((-.6370, -.2400, .2715))
    q = male("cf1_union_out", tip, e, .0050, a, af=.019, mat=BLK, rt=.0073)
    lib.tube("cf1_return", [((LOW[4] + UPP[4]) / 2, Y1 + .0085, .2680), (-.5682, Y1 + .0085, .2690), (-.5682, -.2125, .2680), (-.6020, -.2125, .2650), tuple(tip - e * .0270), tuple(q)], RT, seg=18, fillet=.0100, mat=BLK, asm=a)
    # end plates with the lugs for the bolts 3
    for nm, y in (("l", Y0 - .0010), ("r", Y1 + .0010)):
        lib.box("cf1_end_" + nm, X0, X1, y - .0006, y + .0006, Z0, Z1, mat=BLK, asm=a, bevel=.0002)
    zl = C.Z_COND_LUG
    for i, (x0, x1, y0, y1, s) in enumerate(((-.6770, -.6610, Y1 + .0004, .2560, 1), (-.6430, -.6185, Y1 + .0004, .2560, 1), (-.6365, -.5815, Y0 - .0004, -.2220, -1))):
        hx, hy = C.COND_BOLTS[i]
        c = .0100 if s < 0 else .0030
        lo, hi = min(y0, y1), max(y0, y1)
        pts = [(x0, y0), (x1, y0), (x1, y1 - s * c), (x1 - c, y1), (x0 + c, y1), (x0, y1 - s * c)]
        T.pl(f"cf1_lug{i}", pts if s > 0 else pts[::-1], (0, 0, zl), (1, 0, 0), (0, 1, 0), -.0015, 0, holes=[(hx, hy, .0033)], mat=BLK, asm=a, bevel=.0002)
        lib.box(f"cf1_riser{i}", x0, x1, y0 - .0006 if s > 0 else y0 - .0008, y0 + .0008 if s > 0 else y0 + .0006, Z1 - .0040, zl - .0010, mat=BLK, asm=a, bevel=.0002)
    guard(a)
    bar(a)


def guard(par):
    a = Asm("ac_stone_guard", "Stone guard", "ancillaries", info={"Material": "Perforated sheet steel"}, parent=par, out=(0, 0, -.5))
    # floor with square holes 7.5 mm every 12 mm, front wall with three rows, lip at the rear, plain strip at the right
    p, h = .0120, .0075
    xf, z0 = -.6925, .2505
    path = [(xf, .2825)]
    kind = [0]
    for i in range(3):
        z = .2790 - .0105 * i
        path += [(xf, z), (xf, z - .0072)]
        kind += [1, 0]
    path += [(xf, z0)]
    kind += [0]
    for i in range(9):
        x = xf + .0072 + p * i
        path += [(x, z0), (x + h, z0)]
        kind += [1, 0]
    path += [(-.5725, z0), (-.5625, z0 + .0120)]
    kind += [0]
    ys = [-.2130]
    for j in range(35):
        y = -.2095 + p * j
        ys += [y, y + h]
    ys += [.2225]
    grid_sheet("cf2_tray", path, ys, lambda i, j: not (kind[i] and j % 2), .0010, "zinc", a)
    lib.box("cf2_end", xf, -.5640, .2225, .2235, z0, .2825, mat="zinc", asm=a, bevel=.0002)
    for i, (x0, x1) in enumerate(((-.6770, -.6610), (-.6430, -.6185))):
        hx, hy = C.COND_BOLTS[i]
        T.pl(f"cf2_tab{i}", [(x0, .2225), (x1, .2225), (x1, .2560), (x0, .2560)], (0, 0, .2978), (1, 0, 0), (0, 1, 0), -.0014, 0, holes=[(hx, hy, .0034)], mat="zinc", asm=a, bevel=.0002)
        lib.box(f"cf2_rise{i}", x0, x1, .2225, .2235, .2800, .2970, mat="zinc", asm=a, bevel=.0002)
    hx, hy = C.COND_BOLTS[2]
    lib.box("cf2_post", -.6305, -.5965, -.2020, -.2010, z0, .2970, mat="zinc", asm=a, bevel=.0002)
    T.pl("cf2_tab2", [(-.6305, -.2020), (-.6305, -.2215), (-.5965, -.2215), (-.5965, -.2020)], (0, 0, .2978), (1, 0, 0), (0, 1, 0), -.0014, 0,
         holes=[[(hx + sx * .0030 + .0034 * math.cos(t), hy + .0034 * math.sin(t)) for sx, t in [(1, q) for q in np.linspace(-math.pi / 2, math.pi / 2, 9)] + [(-1, q) for q in np.linspace(math.pi / 2, 3 * math.pi / 2, 9)]]], mat="zinc", asm=a, bevel=.0002)
    for i, (x, y) in enumerate(C.COND_BOLTS):
        rbolt(f"cf3_bolt{i}", (x, y, .2964), (0, 0, -1), .0150, a, r=.0024, wash=.0062 if i != 2 else .0066)


def bar(par):
    a = Asm("ac_impact_bar", "Bar under the condenser", "ancillaries", info={"Protects": "Condenser against kerbs"}, parent=par, out=(0, 0, -.5))
    zf, zt = .2358, .2235
    half_ = [((-.5760, .2835, zf), .0110, .0022), ((-.5800, .2832, zf), .0155, .0022), ((-.5930, .28275, zf), .0160, .0022), ((-.6050, .2820, zf - .0004), .0155, .0026), ((-.6150, .2812, .2325), .0135, .0065),
             ((-.6270, .2795, .2265), .0112, .0105), ((-.6400, .2765, zt), .0110, .0110), ((-.6640, .2680, zt), .0110, .0110), ((-.6850, .2570, zt), .0110, .0110), ((-.7000, .2420, zt), .0110, .0110),
             ((-.7090, .2240, zt), .0110, .0110), ((-.7120, .2020, zt), .0110, .0110), ((-.7120, .1000, zt), .0110, .0110)]
    st = half_ + [((-.7120, 0, zt), .0110, .0110)] + [((x, -y, z), w, h) for (x, y, z), w, h in half_[::-1]]
    T.spine("cf6_bar", st, n=2.0, k=28, mat=BLK, asm=a)
    strip("cf6_strap", [(-.7040, 0, .2255), (-.7000, 0, .2360), (-.6962, 0, .2450), (-.6962, 0, .2850), (-.6935, 0, .2900), (-.6935, 0, .3230)], .0220, .0025, BLK, a)
    T.nut("cf6_nut", (-.6947, 0, C.Z_COND_STRAP), (-1, 0, 0), .013, a, mat=BLK, h=.0065, bore=.0036)
    rbolt("cf11_bolt", (-.6907, 0, C.Z_COND_STRAP), (1, 0, 0), .0170, a, r=.0034, af=.013, wash=.0072)
    for sd, s in (("L", -1), ("R", 1)):
        x, y = -.5930, s * .28275
        lib.ring("cf7_spacer_" + sd, (x, y, .2380), (x, y, C.P_ARM_MOUNT[2] - .0053), .0112, .0055, seg=36, mat=ZN, asm=a, bevel=.0004)
        lib.ring("cf10_washer_" + sd, (x, y, .2336), (x, y, .2311), .0150, .0053, seg=36, mat=ZN, asm=a, bevel=.0003)
        lib.ring("cf9_lock_" + sd, (x, y, .2311), (x, y, .2289), .0085, .0053, seg=32, mat=ST, asm=a, bevel=.0002)
        T.bolt("cf8_bolt_" + sd, (x, y, .2289), (0, 0, -1), .017, a, h=.0066, shank=.0049, L=.0430)


def floor_z(x):
    return float(np.interp(x, *C.NOSE_FLOOR))


def baffle(par):
    """14: pressed sheet over the opening of the floor; the blower blows down through its slot."""
    a = Asm("ac_air_baffle", "Air baffle plate", "ancillaries", out=(0, 0, .5), info={"Leads": "Cooling air from the blower down to the condenser"})
    x0, x1, y0, y1 = -.6862, -.5955, -.2500, .0320
    h, f, t = .0200, .0145, .0010
    old = len(a.parts)
    top = lib.rect2d(x0 + f + .0060, x1 - f - .0060, y0 + .0350, y1 - f - .0060, .0100, 6)
    foot = lib.rect2d(x0 + f, x1 - f, y0 + .0150, y1 - f, .0150, 6)
    slot = [(-.6480, -.2150), (-.6155, -.2150), (-.6200, -.1680), (-.6440, -.1680)]
    T.pl("cb14_top", top, (0, 0, h), (1, 0, 0), (0, 1, 0), -t, 0, holes=[slot], mat="enamel_black", asm=a, bevel=.0002)
    lib.loft("cb14_wall", [[(p, q, z) for p, q in P] for P, z in ((foot, t), (top, h), ([(p + (.0010 if p < -.64 else -.0010), q + (.0010 if q < -.1 else -.0010)) for p, q in top], h - t),
                                                                 ([(p + (.0010 if p < -.64 else -.0010), q + (.0010 if q < -.1 else -.0010)) for p, q in foot], 0), (foot, t))], cap=False, mat="enamel_black", asm=a, smooth=40)
    T.pl("cb14_flange", lib.rect2d(x0, x1, y0, y1, .0060, 5), (0, 0, 0), (1, 0, 0), (0, 1, 0), 0, t, holes=[foot], mat="enamel_black", asm=a, bevel=.0002)
    for i, (x, y) in enumerate(((x1 + .0070, y1 - .0070), (x0 + .0070, y1 - .0070), (x1 + .0070 - .0140, -.0740), (x0 + .0070, -.1100))):
        x = min(x, x1 - .0070)
        lib.lathe(f"cb14_screw{i}", [(0, .0040), (.0012, .0040), (.0014, .0024), (.0040, .0026), (.0052, .0012), (.0052, 0), (0, 0)], origin=(x, y, t), axis=(0, 0, 1), seg=24, mat=ZN if i != 2 else "steel_dark", asm=a, smooth=40)
        lib.cyl(f"cb14_shank{i}", (x, y, t), (x, y, -.0090), .0019, seg=12, mat=ZN, asm=a)
    for o in a.parts[old:]:
        for v in o.data.vertices:
            v.co.z += floor_z(v.co.x) + .0001
    return a


def blower(par):
    """15: blower on the baffle; 16 and 17: its intake manifold with gasket on the nose panel."""
    y, z = C.COND_BLOWER
    a = Asm("ac_condenser_blower", "Condenser blower", "electrics", info={"Runs with": "The compressor clutch"}, out=(.2, 0, 1))
    zb = floor_z(-.63) + .0206
    r = .0550
    arc = [(y + r * math.cos(t), z + r * math.sin(t)) for t in np.linspace(math.pi, -math.radians(52), 40)]
    P = [(-.2250, zb + .0016)] + arc + lib.fillet2d([arc[-1], (-.1630, .3560), (-.1630, zb + .0016)], .010, 5)[1:]
    lib.prism("cb15_volute", P, "YZ", -.6490, -.6145, mat="plastic_black", asm=a, bevel=.0030, smooth=40)
    lib.ring("cb15_neck", (-.6585, y, z), (-.6485, y, z), .0317, .0292, seg=48, mat="plastic_black", asm=a, bevel=.0004)
    lib.ring("cb15_neck_step", (-.6515, y, z), (-.6485, y, z), .0400, .0300, seg=48, mat="plastic_black", asm=a, bevel=.0008)
    for i, x in enumerate((-.6650, -.6005)):
        lib.box(f"cb15_foot{i}", x - .0060, x + .0060, -.2290, -.1630, zb, zb + .0024, mat="plastic_black", asm=a, bevel=.0005)
        xa, xb = (-.6600, -.6480) if i == 0 else (-.6150, -.6040)
        lib.box(f"cb15_foot_web{i}", xa, xb, -.2250, -.1630, zb, zb + .0036, mat="plastic_black", asm=a, bevel=.0004)
        for k, q in enumerate((-.2250, -.1680)):
            lib.lathe(f"cb15_foot_screw{i}{k}", [(0, .0030), (.0010, .0030), (.0012, .0018), (.0030, .0020), (.0040, .0010), (.0040, 0), (0, 0)], origin=(x, q, zb + .0024), axis=(0, 0, 1), seg=20, mat=ZN, asm=a, smooth=40)
            lib.cyl(f"cb15_foot_shank{i}{k}", (x, q, zb + .0024), (x, q, zb - .0060), .0016, seg=12, mat=ZN, asm=a)
    lib.lathe("cb15_flange", [(0, 0), (.0630, 0), (.0640, .0010), (.0640, .0090), (.0630, .0100), (0, .0100)], origin=(-.6145, y, z), axis=(1, 0, 0), seg=72, mat="plastic_black", asm=a)
    for i in range(7):
        t = 2 * math.pi * i / 7 + .30
        c = (-.6045, y + .0560 * math.cos(t), z + .0560 * math.sin(t))
        T.bolt(f"cb15_screw{i}", c, (1, 0, 0), .0055, a, h=.0028, washer=.0040, wt=.0006, shank=.0014, L=.0080)
    prof = [(.0480, 0), (.0480, .0020), (.0440, .0030), (.0436, .0150), (.0425, .0165), (.0255, .0530), (.0235, .0560), (.0200, .0570), (0, .0570)]
    lib.lathe("cb15_cover", [(0, 0)] + prof, origin=(-.6045, y, z), axis=(1, 0, 0), seg=72, mat="enamel_black", asm=a, smooth=35)
    ob = []
    for t in (90, 210, 330):                                                    # three broad flat ribs, the upper one catches the light on photo 224
        u = V((0, math.cos(math.radians(t)), math.sin(math.radians(t))))
        w = V((1, 0, 0)).cross(u)
        o = V((-.6045, y, z))
        R = []
        for d, rr in ((.0032, .0452), (.0160, .0448), (.0540, .0262)):
            c = o + V((d, 0, 0)) + u * rr
            R.append([c - w * .0070, c + w * .0070, c + w * .0055 - u * .0050, c - w * .0055 - u * .0050])
        ob.append(lib.loft(f"r{t}", R, mat="enamel_black", smooth=30))
    lib.join("cb15_ribs", ob, a)
    # leads: grommet at the foot of the cover, sleeve, two-pole plug
    g = V((-.5985, y - .0425, z + .0050))
    lib.lathe("cb15_grommet", [(0, 0), (.0062, 0), (.0062, .0030), (.0042, .0050), (0, .0050)], origin=g, axis=(0, -1, 0), seg=24, mat="rubber", asm=a)
    L = T.smooth_path([g, g + V((0, -.0090, .0006)), g + V((-.0070, -.0165, .0026)), (-.6230, -.2310, .4255), (-.6400, -.2375, .4295), (-.6475, -.2470, .4312), (-.6490, -.2510, .4315)], 8)
    lib.tube("cb15_sleeve", L, [.0034 + .0004 * (i % 2) for i in range(len(L))], seg=16, mat="plastic_black", asm=a)
    e = CB_PLUG[1]                                                  # the plug looks to the left, its counterpart is on the harness of 813-40
    p = V((-.6490, -.2510, .4315))
    ex = e.cross(V((0, 0, 1))).normalized()
    ez = ex.cross(e)
    lib.loft("cb15_plug", [[p + e * d + ex * u * k + ez * v * k for u, v in lib.rect2d(-.0045, .0045, -.0070, .0070, .0015, 3)] for d, k in ((-.0010, .75), (.0010, 1), (.0155, 1), (.0160, .97))], mat="plastic_black", asm=a)
    m = Asm("ac_intake_manifold", "Intake manifold", "ancillaries", parent=a, out=(-.5, 0, 0))
    u, v = C.COND_MOUTH
    xn = -.6878
    old = len(m.parts)

    def rect(w, h, r=.0050):
        Q = lib.rect2d(-w, w, -h, h, r, 15)
        i0 = min(range(len(Q)), key=lambda i: abs(math.atan2(Q[i][1], Q[i][0])))
        return Q[i0:] + Q[:i0]
    R0 = rect(.0350, .0185)
    k = len(R0)
    R1 = [(.0343 * math.cos(math.atan2(q[1] / .0185, q[0] / .0350)), .0343 * math.sin(math.atan2(q[1] / .0185, q[0] / .0350))) for q in R0]
    secs = [[(xn, u + p, v + q) for p, q in R0], [(-.6700, u + p, v + q) for p, q in R0]]
    for t in (.35, .70, 1.0):
        s = t * t * (3 - 2 * t)
        cx = -.6700 + .0110 * t
        secs.append([(cx, u + (y - u) * s + a0 * (1 - s) + a1 * s, v + (z - v) * s + b0 * (1 - s) + b1 * s) for (a0, b0), (a1, b1) in zip(R0, R1)])
    secs.append([(-.6535, y + p * 1.01, z + q * 1.01) for p, q in R1])
    shell("cf16_manifold", secs, .0016, m, "plastic_black", smooth=40)
    lib.box("cf16_rib", xn, -.6720, u - .0010, u + .0010, v - .0175, v + .0175, mat="plastic_black", asm=m, bevel=0)
    N = [(-.043, -.025), (.043, -.025), (.043, -.006), (.038, -.006), (.038, .006), (.043, .006), (.043, .025), (-.043, .025), (-.043, .006), (-.038, .006), (-.038, -.006), (-.043, -.006)]
    T.pl("cf17_gasket", N, (0, u, v), (0, 1, 0), (0, 0, 1), -.6890, xn, holes=[lib.rect2d(-.0315, .0315, -.0150, .0150, .002, 3)], mat="rubber", asm=m, bevel=.0002)
    for o in m.parts[old:]:                                                      # the nose panel is slightly arched
        for q in o.data.vertices:
            q.co.x -= .0155 * (q.co.y - u) * max(0, min(1, (-.6700 - q.co.x) / .0170))


# ------------------------------------------------------------------ receiver drier 22 with 23, 24, 25
def drier():
    a = Asm("ac_drier", "Receiver drier", "ancillaries", info={"Holds": "Refrigerant and drying agent", "Place": "Left front wheel arch"}, out=(0, -1, 0))
    y = -.7000
    p0, p1 = V((.3482, y, .4220)), V((.3216, y, .6010))                         # the bar's ends on the wall of the arch
    d = (p1 - p0).normalized()
    n = V((0, 1, 0)).cross(d).normalized()                                      # forwards, away from the wall
    if n.x > 0:
        n = -n
    L = (p1 - p0).length
    c = lambda t, h: p0 + d * t + n * h                                          # noqa: E731
    strip("cd24_bar", [c(0, .0015), c(.0210, .0015), c(.0260, .0060), (c(L - .0260, .0060)), c(L - .0210, .0015), c(L, .0015)], .0220, .0028, BLK, a)
    for i, t in enumerate((.0100, L - .0100)):
        hexhead(f"cd25_screw{i}", c(t, .0029), n, .007, a, washer=.0062)
        lib.cyl(f"cd25_shank{i}", c(t, .0030), c(t, -.0110), .0019, seg=12, mat=ZN, asm=a)
    r = .0285
    ax = .0060 + .0014 + .0002 + r
    q = c(.0620, ax)                                                             # lower end
    lib.lathe("cd22_shell", [(0, 0), (.0140, .0006), (.0230, .0050), (.0275, .0120), (r, .0190), (r, .0480), (r + .0011, .0492), (r + .0011, .0512), (r, .0524), (r, .1480), (r + .0011, .1492),
                             (r + .0011, .1512), (r, .1524), (r, .1790), (.0275, .1860), (.0230, .1930), (.0140, .1974), (0, .1980)], origin=q, axis=d, seg=64, mat="enamel_black", asm=a, smooth=40)
    # sight glass at mid height, turned to the open side of the arch
    g = (n * .55 + V((0, -1, 0)) * .83).normalized()
    s = q + d * .1000 + g * (r - .0010)
    lib.lathe("cd22_sight", [(.0065, 0), (.0104, 0), (.0104, .0070), (.0092, .0080), (.0065, .0080)], origin=s, axis=g, seg=6, closed=True, mat="brass", asm=a, smooth=25)
    lib.cyl("cd22_sight_glass", s, s + g * .0066, .0066, seg=28, mat="glass", asm=a)
    # unions: the upper one on an elbow out of the lid, the lower one just below it on the same side
    e = (V((0, 1, 0)) * .97 - d * .24).normalized()
    top = q + d * .1970
    P = [top, top + d * .0120, top + d * .0120 + e * .0150]
    lib.tube("cd22_elbow", P, .0062, seg=24, fillet=.0085, mat=BLK, asm=a)
    lib.cyl("cd22_boss_top", top - d * .0010, top + d * .0030, .0092, seg=28, edge=.0010, mat=BLK, asm=a)
    male("cd22_union_top", P[-1] + e * .0270, e, .0062, a, af=.019, mat=BLK, rt=.0073)
    w = q + d * .1665 + V((0, 1, 0)) * (r - .0030)
    lib.cyl("cd22_stub", w, w + e * .0100, .0062, seg=24, mat=BLK, asm=a)
    male("cd22_union_side", w + e * .0340, e, .0062, a, af=.019, mat=BLK, rt=.0073)
    # 23: worm clamps round the drier and the bar together
    Y = V((0, 1, 0))
    for i, t in enumerate((.0150, .0800)):
        m = q + d * t
        k = ax - .0060 + .0014                                                   # back of the bar behind the middle of the drier
        H = hull([((r + .0004) * math.cos(f), (r + .0004) * math.sin(f)) for f in np.linspace(0, 2 * math.pi, 56, endpoint=False)] + [(-k - .0003, -.0113), (-k - .0003, .0113), (-k + .0028, -.0113), (-k + .0028, .0113)])
        O = []
        for j in range(len(H)):
            a1, b1 = np.array(H[j - 1]), np.array(H[(j + 1) % len(H)])
            nn = np.array([(b1 - a1)[1], -(b1 - a1)[0]])
            O.append(np.array(H[j]) + nn / np.linalg.norm(nn) * .0010)
        at = lambda u, v, h: m + n * u + Y * v + d * h                           # noqa: E731
        lib.loft(f"cd23_band{i}", [[at(*p, h) for p in Q] for Q, h in ((H, -.0048), (O, -.0048), (O, .0048), (H, .0048), (H, -.0048))], cap=False, mat=ZY, asm=a, smooth=50)
        f = math.radians(78)
        k0 = at((r + .0052) * math.cos(f), -(r + .0052) * math.sin(f), 0)
        tg = (n * math.sin(f) + Y * math.cos(f)).normalized()
        rd = (n * math.cos(f) - Y * math.sin(f)).normalized()
        T.pl(f"cd23_house{i}", lib.rect2d(-.0080, .0080, -.0058, .0058, .001, 2), k0, tg, d, -.0040, .0040, mat=ZY, asm=a, bevel=.0010)
        lib.cyl(f"cd23_worm{i}", k0 - tg * .0110, k0 + tg * .0120, .0030, seg=16, mat=ZY, asm=a)
        T.bolt(f"cd23_head{i}", k0 + tg * .0120, tg, .007, a, mat=ZY, h=.0045)


# ------------------------------------------------------------------ rear: 813-55
SAG, YE = .0201, .3450
D0, D1 = .0260, .0580                                                # faces of the condenser below the skin of the lid, in the middle of the car


def rear():
    src = K.skin("B")
    n0 = np.array(_pt(src, 2.822, .0005, "XY")[1], float) * [1, 0, 1]
    n0 /= np.linalg.norm(n0)
    c0 = np.array(_pt(src, 2.822, .0005, "XY")[0], float) * [1, 0, 1]
    es = np.array([n0[2], 0, -n0[0]])

    def M(s, y, d):
        """s: down the slope of the lid, d: below its skin; the condenser is a little less arched than the lid."""
        return tuple(map(float, c0 + es * s + np.array([0, y, 0]) - n0 * (d + SAG * (y / YE) ** 2)))
    W = V(tuple(es)), V(tuple(-n0))
    lid = next((q for q in lib.ASSEMBLIES if q.key == "engine_lid"), None)
    a = Asm("ac_condenser_rear", "Rear condenser", "ancillaries", info={"Refrigerant": "R12", "Cooled by": "Air that the engine draws in through the grille"}, parent=lid, out=(0, 0, -1))
    H = .1025
    dm = (D0 + D1) / 2
    ts = [-.0900 + .0225 * i for i in range(9)]
    finpack("cr1_fins", M, -H, H, np.linspace(-YE + .0014, YE - .0014, 288), D0, D1, a, "fin_black" if "fin_black" in C.PALETTE else ST, .0006, 18)
    ob = []
    ya = np.linspace(-YE - .0030, YE + .0030, 25)
    for i, s in enumerate(ts):
        ob.append(lib.tube(f"t{i}", [M(s, y, dm) for y in ya], RT, seg=14, mat=BLK))
    for p in range(8):
        sd = 1 if p % 2 else -1                                                  # 1-2, 3-4 ... at the left end, 2-3, 4-5 ... at the right end
        ob.append(ubend(f"u{p}", M, ts[p], dm, ts[p + 1], dm, sd * (YE + .0030), sd, .85))
    lib.join("cr1_tubes", ob, a)
    for nm, s in (("L", -1), ("R", 1)):
        y = s * (YE + .0010)
        lib.loft("cr1_end_" + nm, [[M(u, y + e, v) for u, v in ((-H - .0010, D0 - .0004), (H + .0010, D0 - .0004), (H + .0010, D1 + .0020), (-H - .0010, D1 + .0020))] for e in (-.0006, .0006)], mat=BLK, asm=a, bevel=.0002)
        # tab at the front corner, screwed up to the frame of the lid [F nos. 217, 268, 279: tab and its hole; the way of the screw is not seen: E]
        Q = [(-.0800, .3466), (-.1060, .3466), (-.1270, .3660), (-.1270, .3880), (-.1060, .3880), (-.0960, .3680), (-.0800, .3560)]
        hs, hy = -.1160, .3770
        O = lib.fillet2d([(u, v) for u, v in Q], .0040, 4)
        kk = lambda u, v, h: V(M(u, s * v, D0 - .0004 + h)) + V(tuple(n0)) * 0                   # noqa: E731
        lib.loft("cr1_tab_" + nm, [[kk(u, v, h) for u, v in O] for h in (0, .0015)], mat=BLK, asm=a, bevel=.0002)
        p, nn = _pt(src, M(hs, s * hy, 0)[0] - .0100, hy, "XY")
        nn = V((nn[0], s * nn[1], nn[2]))
        q = V(kk(hs, hy, .0015))
        rbolt("cr6_bolt_" + nm, q, -nn, .0080, a, r=.0024, af=.008, wash=.0058, mat=BLK)
        lib.box("cr8_nut_" + nm, -.0065, .0065, -.0055, .0055, -.0016, .0016, mat=ZN, asm=a, bevel=.0004)
        o = a.parts[-1]
        X = V((1, 0, 0))
        ex = (X - nn * X.dot(nn)).normalized()
        ey = nn.cross(ex)
        c = V(tuple(p)) * 1.0
        c = V((c.x, s * hy, c.z))
        c = q + nn * ((c - q).dot(nn) - .0146)
        for v in o.data.vertices:
            v.co = c + ex * v.co.x + ey * v.co.y + nn * v.co.z
        # cover plate 9 closes the gap between the condenser and the end of the grille; the end nuts of the grille hold it
        reg = region([(2.6850, s * .3480), (2.9260, s * .3480), (2.9260, s * .4020), (2.6850, s * .4020)] if s > 0 else [(2.6850, -.4020), (2.9260, -.4020), (2.9260, -.3480), (2.6850, -.3480)], "XY")
        src.cut(reg).offset(-.0181).solid("cr9_cover_" + nm, "enamel_black", a, thick=.0010, flange=.0070, flange_if=lambda P: P[:, 0] < 2.6870)
    # outlet at the left end: the pipe runs along the lid and bends down to the union 3/4 in, which looks forwards
    # [S 813-55; direction and place from a camera fitted to F BaT-165 no. 252: nut at (2.733, -.402, .846), 12 deg below the horizontal]
    e = V((-.9780, 0, -.2080)).normalized()
    tip = V(M(-.0565, -.4020, .0670))
    q = male("cr1_union_out", tip, e, .0060, a, af=.024, mat=BLK, rt=.0088)
    k = tip - e * .0340
    lib.tube("cr1_pipe_out", [M(ts[8], -YE - .0010, dm), M(ts[8], -.3700, dm + .0072), M(.0580, -.4020, dm + .0055), tuple(k), tuple(q)], .0058, seg=24, fillet=.0110, mat=BLK, asm=a)
    u0 = .0300                                                                   # plate under the pipe, square to the lid
    lib.loft("cr1_holder", [[M(u0 + h, y, v) for y, v in ((-.3462, .0528), (-.4220, .0528), (-.4220, .0690), (-.3462, .0690))] for h in (0, .0014)], mat=BLK, asm=a, bevel=.0002)
    lib.loft("cr1_holder_leg", [[M(u, -.3462 - k_, v) for u, v in ((.0120, D1 - .0060), (.0314, D1 - .0060), (.0314, .0690), (.0120, .0690))] for k_ in (0, .0014)], mat=BLK, asm=a, bevel=.0002)
    # inlet at the right end: the union stands in the bottom of a small folded box and looks straight away from the lid [S; F BaT-165 nos. 252, 268]
    yb, sb, dt = .3900, -.0880, .1115
    e = W[1]
    tip = V(M(sb, yb, dt))
    q = male("cr1_union_in", tip, e, .0060, a, af=.024, mat=BLK, rt=.0088)
    lib.tube("cr1_pipe_in", [M(ts[0], YE + .0010, dm), M(sb, yb - .0040, dm + .0015), M(sb, yb, dm + .0060), tuple(q)], .0058, seg=24, fillet=.0100, mat=BLK, asm=a)
    w0, w1, s0, s1, db = YE + .0012, .4070, -.1070, -.0695, dt - .0292
    lib.loft("cr1_bracket", [[M(s1 - h, y, v) for y, v in ((w0, D1 - .0040), (w1, .0600), (w1, db), (w0, db))] for h in (0, .0014)], mat=BLK, asm=a, bevel=.0002)
    lib.loft("cr1_bracket_leg", [[M(u, w0 + k_, v) for u, v in ((s0, D1 - .0040), (s1, D1 - .0040), (s1, db), (s0, db))] for k_ in (0, .0014)], mat=BLK, asm=a, bevel=.0002)
    o_ = V(M(sb, yb, db))
    T.pl("cr1_bracket_front", [(w0 - yb, s0 - sb), (w1 - yb, s0 - sb + .0060), (w1 - yb, s1 - sb), (w0 - yb, s1 - sb)], o_, (0, 1, 0), W[0], -.0014, 0, holes=[(0, 0, .0063)], n=W[1], mat=BLK, asm=a, bevel=.0002)
    T.pl("cr1_mark", [(-.0090, -.0045), (.0080, -.0075), (.0090, .0045), (-.0080, .0070)], V(M(s1, .3950, .0705)), (0, 1, 0), W[1], 0, .0002, n=W[0], mat="label_yellow", asm=a, bevel=0)
    # Z-shaped bracket 4 on the strut of the lid holds the rear edge, foam 3 between them
    b = Asm("ac_condenser_bracket", "Condenser bracket", "ancillaries", parent=a, out=(.3, 0, -.4))
    fz = float(np.dot(c0 - np.array(_pt(src, 2.950, .0005, "XY")[0], float) * [1, 0, 1], n0))
    top = fz + .0188
    strip("cr4_bracket", [M(.1680, 0, top), M(.1385, 0, top), M(.1375, 0, .0655), M(.0740, 0, .0655)], .0680, .0015, "enamel_black", b)
    for s in (-1, 1):
        x = V(M(.1530, s * .0250, top + .0008))
        lib.lathe(f"cr5_screw{s:+d}", [(0, .0030), (.0010, .0030), (.0012, .0018), (.0030, .0024), (.0036, .0014), (.0036, 0), (0, 0)], origin=x, axis=W[1], seg=20, mat=ST, asm=b, smooth=40)
        lib.cyl(f"cr5_shank{s:+d}", x, x - W[1] * .0095, .0016, seg=12, mat=ST, asm=b)
    f = .0030                                                                    # the foam is squeezed to about half where the bracket presses
    strip("cr3_foam", [M(.0800, 0, D0 - f / 2 - .0002), M(H + .0014 + f / 2, 0, D0 - f / 2 - .0002), M(H + .0014 + f / 2, 0, D1 + .0002 + .0030), M(.0760, 0, D1 + .0002 + .0030)], .0650, f, "foam", b, bevel=0)


def build():
    front()
    baffle(None)
    blower(None)
    drier()
    rear()
