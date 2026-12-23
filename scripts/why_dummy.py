"""A crash-test dummy for the question Shorts: it sits, it wears a belt, it is thrown about.

    d = Dummy(stage, "rear1", hip=(2.16, -0.60, 1.176), face=(0, 1, 0), foot=0.79, belt="lap")
    d.play(t0, t1, lean=fn, slide=fn)       # lean(t): degrees towards the front of the car (-X); slide(t): metres

Own frame of the figure: +X where it looks, +Z up, the origin between the hips.
"""
import math
import bmesh
from mathutils import Vector, Matrix

YELLOW, DARK = (0.86, 0.44, 0.03), (0.018, 0.018, 0.02)


def _ell(bm, at, r, mat, seg=32, ring=20):
    g = bmesh.ops.create_uvsphere(bm, u_segments=seg, v_segments=ring, radius=1.0)
    M = Matrix.Translation(at) @ Matrix.Diagonal((*(r if isinstance(r, tuple) else (r,) * 3), 1))
    bmesh.ops.transform(bm, matrix=M, verts=g["verts"])
    fs = {f for v in g["verts"] for f in v.link_faces}
    for f in fs:
        f.material_index, f.smooth = mat, True
    return fs


def _limb(bm, a, b, ra, rb, mat, seg=24):
    """A tapered capsule."""
    a, b = Vector(a), Vector(b)
    d = b - a
    q = d.to_track_quat("Z", "X").to_matrix().to_4x4()
    rows = []
    n = 6
    for i in range(n + 1):                                   # round end at a, then at b
        w = math.pi / 2 * (1 - i / n)
        rows.append((-ra * math.sin(w), ra * math.cos(w)))
    for i in range(n + 1):
        w = math.pi / 2 * i / n
        rows.append((d.length + rb * math.sin(w), rb * math.cos(w)))
    loops = []
    for z, r in rows:
        loops.append([bm.verts.new(Matrix.Translation(a) @ q @ Vector((max(r, 1e-4) * math.cos(2 * math.pi * k / seg),
                                                                       max(r, 1e-4) * math.sin(2 * math.pi * k / seg), z)))
                      for k in range(seg)])
    for p, r in zip(loops, loops[1:]):
        for k in range(seg):
            f = bm.faces.new((p[k], p[(k + 1) % seg], r[(k + 1) % seg], r[k]))
            f.material_index, f.smooth = mat, True


def ribbon(bm, pts, nrm, width, thick, mat):
    """A flat strap along points; nrm: its outward direction at each."""
    rows = []
    n = len(pts)
    for i in range(n):
        d = (pts[min(n - 1, i + 1)] - pts[max(0, i - 1)]).normalized()
        u = nrm[i].normalized()
        w = d.cross(u).normalized() * width / 2
        o = u * thick
        rows.append([bm.verts.new(pts[i] + v) for v in (-w, w, w + o, -w + o)])
    for a, b in zip(rows, rows[1:]):
        for k in range(4):
            bm.faces.new((a[k], a[(k + 1) % 4], b[(k + 1) % 4], b[k])).material_index = mat
    for r in (rows[0], rows[-1]):
        bm.faces.new(r).material_index = mat


def lap_path(splay, knee, width=0.050, lift=0.007, tilt=50.0):
    """The lap belt: a string pulled tight round hips and thighs, in a plane that leans forward. Every point lies outside
    the body over the whole width of the strap (a plain arc used to sink into the thighs)."""
    O = Vector((-0.035, 0, -0.060))
    a = math.radians(tilt)
    U, Y, W = Vector((math.cos(a), 0, math.sin(a))), Vector((0, 1, 0)), Vector((-math.sin(a), 0, math.cos(a)))

    def inside(p):
        for at, r in (((0, 0, 0), (0.112, 0.160, 0.100)), ((0, 0, 0.13), (0.088, 0.118, 0.12))):
            if sum(((p[k] - at[k]) / r[k]) ** 2 for k in range(3)) < 1:
                return True
        for sy in (-1, 1):
            h, k = Vector((0.03, sy * 0.082, 0.0)), Vector((0.40, sy * splay, knee))
            u = max(0.0, min(1.0, (p - h).dot(k - h) / (k - h).length_squared))
            if (p - h - (k - h) * u).length < 0.072 + (0.054 - 0.072) * u:
                return True
        return False

    pts = []
    for i in range(61):
        b = math.pi * i / 60
        d = Y * math.cos(b) + U * math.sin(b)
        r = 0.40
        while r > 0.05 and not any(inside(O + W * (width * k) + d * r) for k in (-0.55, -0.25, 0, 0.25, 0.55)):
            r -= 0.001
        pts.append(((r + lift) * math.cos(b), (r + lift) * math.sin(b)))
    hull = []                                                # pulled tight: it bridges the hollow between the thighs
    for q in pts:
        while len(hull) > 1 and ((hull[-1][0] - hull[-2][0]) * (q[1] - hull[-2][1]) - (hull[-1][1] - hull[-2][1]) * (q[0] - hull[-2][0])) <= 0:
            hull.pop()
        hull.append(q)
    P = [O + Y * y + U * u for y, u in hull]
    N = []
    for i in range(len(hull)):
        (y0, u0), (y1, u1) = hull[max(0, i - 1)], hull[min(len(hull) - 1, i + 1)]
        N.append(Y * (u1 - u0) - U * (y1 - y0))
    y = hull[0][0]
    P = [Vector((-0.060, y + 0.004, -0.098))] + P + [Vector((-0.060, -y - 0.004, -0.098))]      # down to the seat on either side
    return P, [Y.copy()] + N + [-Y]


class Dummy:
    def __init__(self, s, name, hip, face, foot, belt="lap", knee=0.0, splay=0.09, hands=0.0, recline=0.0, reach=0.38, side=1,
                 arms=True, neck=False, anchor=False):
        """foot: height of the ankle (world); knee: how far the knees are above the hips; hands: height of the
        hands above the lap; recline: degrees the back leans on the seat; reach: how far out the ankles stand;
        side: the shoulder the chest strap comes from, 1 = the figure's left, -1 = its right; arms=False: none (somebody
        else draws them, see fj40/why_wild.py); neck=True: the head is a part of its own, play(nod=fn) bends the neck;
        anchor=True: the straps run on into the seat instead of ending at the body."""
        self.s, self.name, self.hip = s, name, Vector(hip)
        f = Vector(face)
        self.R = Matrix((f, Vector((0, 0, 1)).cross(f), (0, 0, 1))).transposed().to_4x4()
        self.recline = recline
        mats = [s.mat("dummy_yellow", YELLOW, 0.42), s.mat("dummy_dark", DARK, 0.5)]
        self.belt = s.mat("dummy_belt", (0.55, 0.012, 0.008), 0.6, 0, 0.0)
        mats.append(self.belt)

        up = bmesh.new()
        _ell(up, (0.0, 0, 0.13), (0.088, 0.118, 0.12), 1)
        _ell(up, (0.012, 0, 0.335), (0.112, 0.152, 0.185), 0)
        hd = bmesh.new() if neck else up
        _limb(hd, (0.0, 0, 0.50), (0.015, 0, 0.60), 0.047, 0.047, 3 if neck else 1)
        head = _ell(hd, (0.025, 0, 0.70), (0.098, 0.080, 0.120), 0, 160, 100)
        for q in head:                                       # the quartered mark on the temples
            c = q.calc_center_median() - Vector((0.025, 0, 0.70))
            if abs(c.y) > 0.045 and math.hypot(c.x, c.z) < 0.050:
                q.material_index = 1 if (c.x * c.z > 0) else 0
        _ell(hd, (0.113, 0, 0.690), (0.020, 0.013, 0.022), 0)                     # a nose tells where it looks
        for sy in (-1, 1) if arms else ():
            sh, el, ha = (0, sy * 0.158, 0.445), (0.075, sy * 0.172, 0.215), (0.30, sy * 0.105, 0.115 + hands)
            _ell(up, sh, 0.050, 1)
            _limb(up, sh, el, 0.042, 0.036, 0)
            _ell(up, el, 0.039, 1)
            _limb(up, el, ha, 0.035, 0.028, 0)
            _ell(up, ha, (0.050, 0.032, 0.034), 1)
        if belt == "chest":                                  # over the shoulder, across the chest
            P, N = [], []
            for i in range(21):
                u = i / 20
                y, z = 0.125 - 0.235 * u, 0.505 - 0.40 * u
                k = 1 - (y / 0.152) ** 2 - ((z - 0.335) / 0.185) ** 2
                x = 0.012 + 0.112 * math.sqrt(max(0.10, k))
                P.append(Vector((x + 0.004, y, z)))
                N.append(Vector((1, 0.5 * y, 0.0)))
            # ... and on down to the buckle at the hip, where it meets the lap belt
            back = Matrix.Rotation(math.radians(recline), 4, "Y")
            lap, _ = lap_path(splay, knee)
            end = back @ (min((q for q in lap if q.z > -0.05), key=lambda q: q.y) + Vector((0.0, -0.010, 0.0)))
            start = P[-1].copy()
            for i in range(1, 11):
                q = start.lerp(end, i / 10)
                for at, r in (((0, 0, 0.335), (0.112, 0.152, 0.185)), ((0, 0, 0.13), (0.088, 0.118, 0.12)), ((0, 0, 0), (0.112, 0.160, 0.100))):
                    d = Vector([(q[k] - at[k]) / (r[k] + 0.010) for k in range(3)])
                    if d.length < 1:
                        q = Vector(at) + (q - Vector(at)) / d.length
                P.append(q)
                N.append(Vector((1 - 0.45 * i / 10, -1.1 * i / 10, 0.15)))
            buckle = bmesh.ops.create_cube(up, size=1.0)["verts"]
            bmesh.ops.transform(up, matrix=Matrix.Translation(Vector((end.x + 0.004, side * (end.y - 0.012), end.z))) @ back @ Matrix.Rotation(math.radians(-40), 4, "Y")
                                @ Matrix.Diagonal((0.062, 0.022, 0.062, 1)), verts=buckle)
            for f in {f for v in buckle for f in v.link_faces}:
                f.material_index = 1
            if anchor:                                       # over the shoulder and down into the back of the seat
                P = [Vector(q) for q in ((-0.24, 0.136, 0.41), (-0.13, 0.134, 0.485), (-0.08, 0.132, 0.518), (-0.03, 0.130, 0.530), (0.020, 0.128, 0.524))] + P
                N = [Vector(q) for q in ((-0.6, 0, 1), (-0.6, 0, 1), (-0.4, 0, 1), (0, 0, 1), (0.5, 0, 1))] + N
            for v in P + N:
                v.y *= side
            ribbon(up, P, N, 0.050, 0.005, 2)
        lo = bmesh.new()
        _ell(lo, (0, 0, 0.0), (0.112, 0.160, 0.100), 1)
        drop = foot - self.hip.z
        for sy in (-1, 1):
            kn, an = (0.40, sy * splay, knee), (reach, sy * splay, drop)
            _limb(lo, (0.03, sy * 0.082, 0.0), kn, 0.072, 0.054, 0)
            _ell(lo, kn, 0.056, 1)
            _limb(lo, kn, an, 0.046, 0.036, 0)
            _ell(lo, (reach + 0.065, sy * splay, drop - 0.022), (0.125, 0.044, 0.036), 1)
        strap = bmesh.new()                                  # over the lap, hip to hip
        P, N = lap_path(splay, knee)
        if anchor:
            P = [P[0] + Vector((-0.11, -0.012, -0.055))] + P + [P[-1] + Vector((-0.11, 0.012, -0.055))]
            N = [N[0]] + N + [N[-1]]
        ribbon(strap, P, N, 0.050, 0.006, 0)
        self.obs = []
        self.neck = s.mat(f"dummy_neck_{name}", DARK, 0.5, 0, 0.0) if neck else None
        for nm, bm, ms in (("up", up, mats), ("lo", lo, mats), ("belt", strap, [self.belt])) + ((("head", hd, mats + [self.neck]),) if neck else ()):
            ob = s.obj(f"dummy_{name}_{nm}", bm, ms[0])
            for m in ms[1:]:
                ob.data.materials.append(m)
            self.obs.append(ob)

    def play(self, t0, t1, lean=None, slide=None, drop=0.5, leave=0.0, nod=None):
        """nod(t): degrees the head goes on past the chest, towards the front of the car."""
        lean, slide = lean or (lambda t: 0.0), slide or (lambda t: 0.0)
        s = self.s

        def pose(upper, head=False):
            def fn(t):
                u = min(1.0, max(0.0, (t - t0) / 0.32))
                h = drop * (1 - u) ** 2
                if leave:                                    # lifted out of its seat at the end
                    h += leave * min(1.0, max(0.0, (t - t1 + 0.40) / 0.40)) ** 2
                M = s.gdelta(t) @ Matrix.Translation(self.hip + Vector((-slide(t), 0, h)))
                if upper:
                    M = M @ Matrix.Rotation(-math.radians(lean(t)), 4, "Y")
                M = M @ self.R
                if upper:
                    M = M @ Matrix.Rotation(-math.radians(self.recline), 4, "Y")
                if head and nod:                             # about the root of the neck, in the plane of the crash
                    p = Matrix.Translation((0, 0, 0.51))
                    ax = self.R.to_3x3().transposed() @ Vector((0, 1, 0))
                    M = M @ p @ Matrix.Rotation(-math.radians(nod(t)), 4, ax) @ p.inverted()
                return M.to_translation(), M.to_quaternion(), 1.0
            return fn
        for i, (ob, up) in enumerate(zip(self.obs, (True, False, False, True))):
            s.poses(ob, pose(up, i == 3), t0, t1, fade=0.05)
