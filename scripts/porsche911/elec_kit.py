"""Shapes the electrical parts share: hollow covers, blocks with rounded edges, relays, plugs, flat terminals, wires."""
import math
import numpy as np
from mathutils import Vector
from carkit import lib
from . import kit as T

V = Vector


def inset(P, d):
    """Closed outline moved inwards by d (outwards: negative), the same number of points."""
    P = np.array([p[:2] for p in P], float)
    a = np.roll(P, -1, 0) - P
    a /= np.maximum(np.linalg.norm(a, axis=1), 1e-9)[:, None]
    n = np.stack([-a[:, 1], a[:, 0]], 1)
    area = .5 * np.sum(P[:, 0] * np.roll(P[:, 1], -1) - np.roll(P[:, 0], -1) * P[:, 1])
    n *= 1 if area > 0 else -1
    m = n + np.roll(n, 1, 0)
    m /= np.maximum((m * m).sum(1) / 2, .35)[:, None]
    return P + m * d


class F:
    """Local frame: origin, two axes in the plane, third one out of it."""

    def __init__(self, o, ex, ey, n=None):
        self.o, self.x, self.y = V(o), V(ex).normalized(), V(ey).normalized()
        self.n = V(n).normalized() if n is not None else self.x.cross(self.y)

    def __call__(self, u, v, w=0.0):
        return self.o + self.x * u + self.y * v + self.n * w

    def pl(self, name, pts, t0, t1, **kw):
        return T.pl(name, pts, self.o, self.x, self.y, t0, t1, n=self.n, **kw)

    def move(self, u=0.0, v=0.0, w=0.0):
        return F(self(u, v, w), self.x, self.y, self.n)

    def turn(self, a):
        """Turned about its third axis by a degrees."""
        c, s = math.cos(math.radians(a)), math.sin(math.radians(a))
        return F(self.o, self.x * c + self.y * s, self.y * c - self.x * s, self.n)


def rings(name, f, L, **kw):
    """Loft through outlines [(points, height above the plane)]."""
    kw.setdefault("bevel", 0)
    return lib.loft(name, [[f(u, v, w) for u, v in P] for P, w in L], **kw)


def edge(P, w, r, up, n=4):
    """Rounded edge: outline P at height w, its corner radius r, ends up = +1: at the top, -1: at the foot."""
    q = np.linspace(0, math.pi / 2, n + 1)
    L = [(inset(P, r * (1 - math.cos(a))), w - up * r * (1 - math.sin(a))) for a in q]
    return L if up > 0 else L[::-1]


def block(name, f, P, w0, w1, r=.0012, foot=0.0, **kw):
    """Solid with a rounded upper edge (and foot)."""
    lo = edge(P, w0, foot, -1) if foot else [(P, w0)]
    return rings(name, f, lo + edge(P, w1, r, 1), **kw)


def tray(name, f, P, w0, w1, t=.0020, r=.0030, back=False, **kw):
    """Hollow cover, open at w0, closed at w1 with a rounded edge; wall t."""
    s = 1 if w1 > w0 else -1
    out = edge(P, w1, r, s)
    I = inset(P, t)
    ri = max(r - t, .0004)
    inn = edge(I, w1 - s * t, ri, s)
    return rings(name, f, inn[::-1] + [(I, w0), (P, w0)] + out, **kw)


def spade(name, p, d, side, asm, L=.0090, w=.0063, t=.0008, mat="brass"):
    """Flat terminal standing out of a housing: p - root, d - direction, side - its width."""
    d, side = V(d).normalized(), V(side).normalized()
    T.pl(name, [(-w / 2, -.0010), (w / 2, -.0010), (w / 2, L - .0012), (w / 2 - .0012, L), (-w / 2 + .0012, L), (-w / 2, L - .0012)], p, side, d, -t / 2, t / 2, holes=[(0, L * .62, .0009)], mat=mat, asm=asm, bevel=0)


def relay_round(name, f, asm, r=.0150, h=.0300, mat="alu", pins=5, plug=.0060):
    """Round relay standing on f: metal can, black foot, flat pins below."""
    lib.lathe(name + "_can", [(0, h), (r - .0025, h), (r - .0008, h - .0008), (r, h - .0025), (r, .0055), (0, .0055)], origin=f(0, 0), axis=f.n, seg=48, mat=mat, asm=asm)
    lib.lathe(name + "_foot", [(0, .0002), (r + .0008, .0002), (r + .0013, .0008), (r + .0013, .0052), (r + .0006, .0058), (0, .0058)], origin=f(0, 0), axis=f.n, seg=48, mat="plastic_black", asm=asm)
    for i in range(pins):
        a = 2 * math.pi * (i + .25) / pins
        q = .0080 if i else 0
        spade(f"{name}_pin{i}", f(q * math.cos(a), q * math.sin(a), .0004), -f.n, f.x * math.cos(a + 1.57) + f.y * math.sin(a + 1.57), asm, L=plug)


def socket_round(name, f, asm, r=.0150, deep=.0190, tail=(0, -1)):
    """Rubber relay socket put through a hole of radius r - .0005 from behind; its cable neck points to `tail` in the plane."""
    lib.lathe(name, [(0, -.0015), (r - .0060, -.0015), (r - .0060, .0002), (r + .0020, .0002), (r + .0020, -.0000), (r - .0008, -.0001), (r - .0008, -.0024), (r + .0020, -.0026), (r + .0020, -.0060), (r - .0010, -.0075), (r - .0014, -deep), (r - .0050, -deep - .0020), (0, -deep - .0020)][::-1],
              origin=f(0, 0), axis=f.n, seg=48, mat="rubber", asm=asm)
    d = f.x * tail[0] + f.y * tail[1]
    p = f(0, 0, -deep + .0060)
    lib.lathe(name + "_neck", [(0, 0), (.0058, 0), (.0058, r + .0010), (.0048, r + .0070), (0, r + .0070)], origin=p, axis=d, seg=28, mat="rubber", asm=asm)
    return p + d * (r + .0060), d


def plug(name, p, d, up, size, asm, mat="plastic_black", ribs=0, boot=None, seam=True):
    """Connector housing: p - middle of its mating face, d - to the cable, size (w, h, L). Returns the point and direction where the cable enters."""
    w, h, L = size
    d = V(d).normalized()
    up = V(up)
    up = (up - d * up.dot(d)).normalized()
    f = F(p, d.cross(up), up, d)
    R = min(w, h) * .14
    P = lib.fillet2d(lib.rect2d(-w / 2, w / 2, -h / 2, h / 2), R, 4)
    k = .72
    Q = [(u * k, v * k) for u, v in P]
    q = L * .74
    rings(name, f, [(inset(P, .0004), 0), (P, .0004), (P, q), (inset(P, .0006), q + .0008), (Q, L - .0010), (inset(Q, .0008), L)], mat=mat, asm=asm)
    if seam:
        rings(name + "_collar", f, [(P, q * .42), (inset(P, -.0008), q * .42 + .0006), (inset(P, -.0008), q * .42 + .0036), (P, q * .42 + .0042)], mat=mat, asm=asm)
    if ribs:
        for i in range(ribs):
            x = (i - (ribs - 1) / 2) * w * .7 / ribs
            f.pl(f"{name}_rib{i}", lib.rect2d(x - .0006, x + .0006, h / 2 - .0004, h / 2 + .0008), q * .55, q * .95, mat=mat, asm=asm, bevel=0)
    if boot:
        lib.lathe(name + "_boot", [(0, 0), (boot * 1.5, 0), (boot * 1.35, .0060), (boot + .0012, .0120), (boot + .0008, .0190), (0, .0190)], origin=f(0, 0, L - .0006), axis=d, seg=28, mat="rubber", asm=asm)
        return f(0, 0, L + .0170), d
    return f(0, 0, L - .0010), d


def wire(name, P, r, asm, mat="plastic_black", k=8, seg=10):
    line = T.smooth_path(P, k)
    lib.tube(name, line, r, seg=seg, fillet=0, mat=mat, asm=asm)
    return line


def eyelet(name, p, n, d, asm, bore=.0032, R=.0060, L=.0170, r=.0024, mat="zinc"):
    """Cable shoe lying on p, screw axis n, cable leaving along d. Returns the cable's start."""
    n, d = V(n).normalized(), V(d)
    d = (d - n * d.dot(n)).normalized()
    f = F(p, d, n.cross(d), n)
    a = [(R * math.cos(t), R * math.sin(t)) for t in np.linspace(math.radians(38), math.radians(322), 26)]
    f.pl(name, a + [(L * .62, -r * 1.05), (L * .62, r * 1.05)], .0001, .0010, holes=[(0, 0, bore)], mat=mat, asm=asm, bevel=0)
    lib.cyl(name + "_barrel", f(L * .55, 0, r * .95), f(L, 0, r * .95), r * 1.25, seg=16, edge=.0003, mat=mat, asm=asm)
    return f(L - .0010, 0, r * .95), d
