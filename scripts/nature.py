"""The car in its own country: procedural outdoor places for the question Shorts (scripts/why.py).

    land = nature.build(stage, "rocks" | "dunes" | "river" | "track" | "snow", [(t0, t1), ...])

The place is on the screen inside the given windows of time (seconds), the hall of garage.py outside them, so one
Short can cut from a mountain trail to an x-ray explanation in the hall and back. Everything is made here: no
downloaded pictures or models.

The car stands where it always stands (front axle over x = 0, wheels on z = 0) and drives towards -X.
land.h(x, y) is the height of the ground; land.drive(run) puts the car on it: run(t) = metres along X (negative =
forwards), the wheels follow the ground, the axles tilt under the body, the body leans half as much.
"""
import math
import bpy
import numpy as np
from mathutils import Vector, Matrix

R_W, HALF, WB = 0.370, 0.705, 2.285
KINDS = {
    # sun: elevation, direction (degrees; 0 = from +X, 90 = from +Y), strength, colour; sky strength; haze colour and distance
    "rocks": dict(sun=(27, -118, 4.6, (1.0, 0.83, 0.62)), sky=0.115, far=26.0, haze=((0.62, 0.66, 0.74), 420)),
    "dunes": dict(sun=(24, -128, 4.6, (1.0, 0.82, 0.60)), sky=0.110, far=14.0, haze=((0.74, 0.66, 0.56), 480)),
    "river": dict(sun=(38, -125, 4.2, (1.0, 0.92, 0.80)), sky=0.130, far=30.0, haze=((0.60, 0.68, 0.76), 240)),
    "track": dict(sun=(20, -125, 4.4, (1.0, 0.80, 0.56)), sky=0.110, far=16.0, haze=((0.74, 0.66, 0.56), 240)),
    "snow": dict(sun=(18, -120, 3.4, (1.0, 0.88, 0.74)), sky=0.120, far=34.0, haze=((0.70, 0.77, 0.86), 220)),
}


# ---- noise ------------------------------------------------------------------------------------------
def _hash(ix, iy, seed):
    n = (ix.astype(np.int64) * 374761393 + iy.astype(np.int64) * 668265263 + seed * 1442695041) & 0xFFFFFFFF
    n = ((n ^ (n >> 13)) * 1274126177) & 0xFFFFFFFF
    return ((n ^ (n >> 16)) & 0xFFFFFF) / float(0xFFFFFF)


def noise(x, y, seed=0):
    """Gradient noise, about -0.7..0.7."""
    x, y = np.asarray(x, float), np.asarray(y, float)
    ix, iy = np.floor(x), np.floor(y)
    fx, fy = x - ix, y - iy
    u, v = fx * fx * fx * (fx * (fx * 6 - 15) + 10), fy * fy * fy * (fy * (fy * 6 - 15) + 10)

    def g(dx, dy):
        a = _hash(ix + dx, iy + dy, seed) * 2 * np.pi
        return np.cos(a) * (fx - dx) + np.sin(a) * (fy - dy)
    return (g(0, 0) * (1 - u) + g(1, 0) * u) * (1 - v) + (g(0, 1) * (1 - u) + g(1, 1) * u) * v


def fbm(x, y, seed=0, octaves=5, gain=0.5, ridged=False):
    s, a, f = 0.0, 1.0, 1.0
    for k in range(octaves):
        n = noise(np.asarray(x) * f, np.asarray(y) * f, seed + k * 17)
        s = s + a * ((0.5 - np.abs(n)) if ridged else n)
        a, f = a * gain, f * 2.03
    return s


def step(e0, e1, v):
    u = np.clip((np.asarray(v, float) - e0) / (e1 - e0), 0, 1)
    return u * u * (3 - 2 * u)


# ---- the ground -------------------------------------------------------------------------------------
def _ruts(y, w=0.13):
    return np.exp(-((np.abs(y) - HALF) / w) ** 2)


def crag(x, y, bx, by, br, bh):
    """A stone bedded in the trail: a body cut by flat faces, steep at the sides."""
    u, v = (np.asarray(x, float) - bx) / br, (np.asarray(y, float) - by) / (br * 0.80)
    rs = np.random.RandomState(int(abs(bx * 131 + by * 977)) % 9999)
    u, v = u + 0.06 * noise(x * 6.0, y * 6.0, 15), v + 0.06 * noise(x * 6.0 + 9, y * 6.0, 16)
    z = 1.0 + 0.16 * u * rs.uniform(-1, 1) + 0.22 * v * rs.uniform(-1, 1)
    z = np.minimum(z, 1.06 + 0.45 * u * rs.uniform(-1, 1) - 0.40 * v)
    n = 9
    for i in range(n):
        a = 2 * np.pi * (i + rs.uniform(-0.28, 0.28)) / n
        d = rs.uniform(0.84, 1.0)
        z = np.minimum(z, rs.uniform(1.9, 3.4) * (d - u * np.cos(a) - v * np.sin(a)))
    z = z + 0.05 * fbm(x * 9.0, y * 9.0, 19, 4) * (z > 0)
    return bh * np.clip(z, 0, None)


def h_rocks(x, y, bumps):
    r = np.hypot(x - 1.1, y)
    z = 0.10 * fbm(x * 0.35, y * 0.35, 3, 4) * step(1.3, 4.0, np.abs(y))
    z = z + 0.020 * fbm(x * 2.2, y * 2.2, 5, 3) * step(0.0, 1.3, np.abs(y))
    for bx, by, br, bh in bumps:                                 # slabs and stones the wheels climb over
        z = z + crag(x, y, bx, by, br, bh)
    # the trail runs along a slope: rock wall on the right, a drop on the left further off
    up = step(2.6, 9.0, y)
    z = z + up * (3.8 + 2.4 * fbm(x * 0.16, y * 0.16, 21, 5, ridged=True)) + step(9, 40, y) * 9
    down = step(3.0, 11.0, -y)
    z = z - down * (2.6 + 2.0 * fbm(x * 0.14, y * 0.14, 31, 4, ridged=True))
    far = step(35, 120, r)
    return z + far * (34 * fbm(x * 0.012, y * 0.012, 41, 6, ridged=True) - 4)


def h_dunes(x, y, bumps):
    r = np.hypot(x - 1.1, y)
    a = x * 0.80 + y * 0.60 + 5.0 * noise(x * 0.03, y * 0.03, 3)
    p = (a / 31.0 + 0.18) % 1.0
    ridge = np.where(p < 0.72, step(0, 0.72, p), 1 - step(0.72, 1.0, p))
    z = 5.2 * ridge * (0.65 + 0.6 * noise(x * 0.02, y * 0.02, 7)) * step(7, 26, r)
    z = z + 0.10 * noise(x * 0.18, y * 0.18, 5) * step(1.5, 5, r)
    z = z - 0.030 * _ruts(y, 0.12) + 0.012 * (_ruts(np.abs(y) - 0.20, 0.09) + _ruts(np.abs(y) + 0.20, 0.09))
    for bx, by, br, bh in bumps:
        z = z + bh * np.exp(-(((x - bx) / br) ** 2 + ((y - by) / (br * 0.7)) ** 2))
    return z + step(60, 160, r) * 12 * (0.4 + fbm(x * 0.012, y * 0.012, 41, 3))


def h_river(x, y, bumps):
    """The river runs along Y; the ford is x from about -11 to -2.5, the water table at WATER."""
    r = np.hypot(x - 1.1, y)
    edge = 0.9 * noise(y * 0.13, 0 * y, 3) + 0.35 * noise(y * 0.5, 0 * y + 3, 5)
    bed = step(-1.7, -6.0, x + edge) * (1 - step(-11.5, -15.5, x - edge))
    z = -1.10 * bed + 0.05 * fbm(x * 0.9, y * 0.9, 7, 4) * step(0.2, 1.4, np.abs(y))
    z = z + 0.35 * step(4, 12, np.abs(y)) * (1 - bed) * (0.5 + fbm(x * 0.12, y * 0.12, 9, 4))
    for bx, by, br, bh in bumps:
        z = z + bh * np.exp(-(((x - bx) / br) ** 2 + ((y - by) / br) ** 2))
    side = step(8, 40, np.maximum(x - 3, -x - 16))
    z = z + side * (6 + 5 * fbm(x * 0.05, y * 0.05, 11, 4))
    return z + step(45, 130, r) * step(12, 60, np.maximum(x - 3, -x - 16)) * 38 * fbm(x * 0.011, y * 0.011, 41, 6, ridged=True)


def h_track(x, y, bumps):
    r = np.hypot(x - 1.1, y)
    z = 0.16 * fbm(x * 0.22, y * 0.22, 3, 4) * step(1.6, 5, np.abs(y)) + 0.09 * step(1.35, 2.2, np.abs(y))
    z = z - 0.035 * _ruts(y) + 0.012 * fbm(x * 2.5, y * 2.5, 5, 3)
    for bx, by, br, bh in bumps:
        z = z + bh * np.exp(-(((x - bx) / br) ** 2 + ((y - by) / br) ** 2))
    return z + step(50, 150, r) * 20 * fbm(x * 0.010, y * 0.010, 41, 5, ridged=True) + 1.6 * step(12, 50, r) * noise(x * 0.03, y * 0.03, 8)


def h_snow(x, y, bumps):
    r = np.hypot(x - 1.1, y)
    z = 0.22 * fbm(x * 0.16, y * 0.16, 3, 3) * step(1.6, 6, np.abs(y)) + 0.16 * step(1.2, 1.9, np.abs(y))
    z = z - 0.05 * _ruts(y, 0.14)
    for bx, by, br, bh in bumps:
        z = z + bh * np.exp(-(((x - bx) / br) ** 2 + ((y - by) / br) ** 2))
    return z + step(40, 130, r) * 46 * fbm(x * 0.011, y * 0.011, 41, 6, ridged=True) + 1.5 * step(10, 45, r) * noise(x * 0.04, y * 0.04, 8)


HEIGHT = dict(rocks=h_rocks, dunes=h_dunes, river=h_river, track=h_track, snow=h_snow)
PATCH = (-15.0, -1.2, -5.0, 5.0)                                  # x0, x1, y0, y1 of the water that moves
WATER = -0.34                                                    # three quarters of a metre of water over the bed of the ford: up to the fan


# ---- materials --------------------------------------------------------------------------------------
class _Nodes:
    """Short hand for a material's node tree."""
    def __init__(self, name):
        self.m = bpy.data.materials.new(name)
        self.m.use_nodes = True
        self.N, self.K = self.m.node_tree.nodes, self.m.node_tree.links
        self.b = next(n for n in self.N if n.type == "BSDF_PRINCIPLED")
        self.out = next(n for n in self.N if n.type == "OUTPUT_MATERIAL")
        self.geo = self.N.new("ShaderNodeNewGeometry")
        self.pos = self.geo.outputs["Position"]

    def put(self, sock, v):
        if hasattr(v, "is_output"):
            self.K.new(v, sock)
        elif isinstance(v, tuple) and len(v) == 3 and sock.type == "RGBA":
            sock.default_value = (*v, 1)
        else:
            sock.default_value = v

    def noise(self, scale, detail=6, rough=0.55, vec=None, dist=0.0):
        n = self.N.new("ShaderNodeTexNoise")
        self.K.new(vec or self.pos, n.inputs["Vector"])
        for k, v in (("Scale", scale), ("Detail", detail), ("Roughness", rough), ("Distortion", dist)):
            n.inputs[k].default_value = v
        return n.outputs["Fac"]

    def cells(self, scale, feature="F1", out="Distance"):
        n = self.N.new("ShaderNodeTexVoronoi")
        n.feature = feature
        self.K.new(self.pos, n.inputs["Vector"])
        n.inputs["Scale"].default_value = scale
        return n.outputs[out]

    def math(self, op, a, b=0.0):
        n = self.N.new("ShaderNodeMath")
        n.operation = op
        self.put(n.inputs[0], a)
        self.put(n.inputs[1], b)
        return n.outputs[0]

    def rng(self, v, a, b, c=0.0, d=1.0):
        n = self.N.new("ShaderNodeMapRange")
        n.interpolation_type = "SMOOTHSTEP"
        for i, q in enumerate((v, a, b, c, d)):
            self.put(n.inputs[i], q)
        return n.outputs["Result"]

    def mix(self, f, a, b, mode="MIX"):
        n = self.N.new("ShaderNodeMixRGB")
        n.blend_type = mode
        self.put(n.inputs["Fac"], f)
        self.put(n.inputs["Color1"], a)
        self.put(n.inputs["Color2"], b)
        return n.outputs["Color"]

    def sep(self, v):
        n = self.N.new("ShaderNodeSeparateXYZ")
        self.K.new(v, n.inputs[0])
        return n.outputs

    def bump(self, h, dist, strength=1.0, normal=None):
        n = self.N.new("ShaderNodeBump")
        n.inputs["Strength"].default_value = strength
        n.inputs["Distance"].default_value = dist
        self.K.new(h, n.inputs["Height"])
        if normal:
            self.K.new(normal, n.inputs["Normal"])
        return n.outputs["Normal"]

    def finish(self, color, rough, normal=None, haze=None, spec=0.25):
        self.put(self.b.inputs["Base Color"], color)
        self.put(self.b.inputs["Roughness"], rough)
        self.b.inputs["Specular IOR Level"].default_value = spec
        if normal:
            self.K.new(normal, self.b.inputs["Normal"])
        if haze:                                                 # air: far ground goes the colour of the horizon
            col, dist = haze
            cd = self.N.new("ShaderNodeCameraData")
            f = self.math("SUBTRACT", 1.0, self.math("EXPONENT", self.math("DIVIDE", cd.outputs["View Distance"], -float(dist))))
            e = self.N.new("ShaderNodeEmission")
            e.inputs["Color"].default_value = (*col, 1)
            e.inputs["Strength"].default_value = 0.85
            mx = self.N.new("ShaderNodeMixShader")
            self.put(mx.inputs[0], f)
            self.K.new(self.b.outputs[0], mx.inputs[1])
            self.K.new(e.outputs[0], mx.inputs[2])
            self.K.new(mx.outputs[0], self.out.inputs["Surface"])
        return self.m


def ground_material(kind, haze):
    q = _Nodes("n_ground_" + kind)
    nz = q.sep(q.geo.outputs["Normal"])["Z"]
    x, y, z = q.sep(q.pos)[:3]
    big, mid, fine = q.noise(0.25, 6), q.noise(2.3, 8, 0.62), q.noise(28, 6, 0.6)
    if kind == "rocks":
        bed = q.noise(0.8, 4, 0.5)
        layer = q.noise(1.0, 3, 0.5, vec=_stretch(q, (0.15, 0.15, 3.2)))
        rock = q.mix(q.rng(layer, 0.36, 0.64), (0.235, 0.105, 0.052), (0.43, 0.235, 0.125))
        rock = q.mix(q.rng(mid, 0.35, 0.72), rock, (0.33, 0.20, 0.13))
        dirt = q.mix(q.rng(big, 0.3, 0.7), (0.34, 0.20, 0.115), (0.45, 0.29, 0.175))
        dirt = q.mix(q.rng(q.cells(16), 0.10, 0.32), (0.27, 0.19, 0.14), dirt)
        flat = q.rng(q.math("ADD", nz, q.math("MULTIPLY", q.math("SUBTRACT", bed, 0.5), 0.10)), 0.90, 0.975)
        col = q.mix(q.rng(fine, 0.25, 0.75), q.mix(flat, rock, dirt), (0.5, 0.5, 0.5), "OVERLAY")
        crack = q.rng(q.math("ABSOLUTE", q.math("SUBTRACT", q.noise(0.55, 7, 0.6, dist=0.7), 0.5)), 0.0, 0.012)
        n = q.bump(q.math("ADD", mid, q.math("MULTIPLY", crack, 0.10)), 0.09, 0.9)
        return q.finish(col, 0.9, q.bump(fine, 0.012, 0.9, n), haze)
    if kind == "dunes":
        w = q.N.new("ShaderNodeTexWave")
        w.wave_profile = "SIN"
        q.K.new(_stretch(q, (0.80, 0.60, 0.0)), w.inputs["Vector"])
        w.inputs["Scale"].default_value = 4.2
        w.inputs["Distortion"].default_value = 5.0
        w.inputs["Detail"].default_value = 3.0
        w.inputs["Detail Scale"].default_value = 0.45
        away = q.rng(q.math("ABSOLUTE", y), 0.95, 1.6)           # the ripples are gone where cars have driven
        rip = q.math("MULTIPLY", w.outputs["Fac"], q.math("MULTIPLY", away, q.rng(big, 0.25, 0.6, 0.35, 1.0)))
        col = q.mix(q.rng(big, 0.3, 0.7), (0.56, 0.315, 0.135), (0.68, 0.42, 0.205))
        col = q.mix(q.rng(fine, 0.2, 0.8, 0.0, 0.35), col, (0.42, 0.22, 0.10))
        n = q.bump(rip, 0.014, 0.9)
        return q.finish(col, 0.92, q.bump(q.noise(160, 3), 0.004, 0.8, n), haze, 0.15)
    if kind == "river":
        peb = q.cells(11, out="Color")
        pd = q.cells(11)
        g = q.N.new("ShaderNodeRGBToBW")
        q.K.new(peb, g.inputs[0])
        stone = q.mix(g.outputs[0], (0.17, 0.165, 0.155), (0.47, 0.44, 0.39))
        stone = q.mix(q.rng(pd, 0.30, 0.55), stone, (0.10, 0.085, 0.065))
        grass = q.mix(q.rng(mid, 0.3, 0.7), (0.055, 0.085, 0.022), (0.17, 0.19, 0.055))
        rise = q.rng(q.math("ADD", z, q.math("MULTIPLY", q.math("SUBTRACT", big, 0.5), 1.4)), 0.10, 0.45)
        rise = q.math("MULTIPLY", rise, q.rng(q.math("ABSOLUTE", y), 1.6, 3.0))
        wet = q.rng(z, WATER + 0.03, WATER + 0.16)
        rock = q.mix(q.rng(mid, 0.35, 0.7), (0.16, 0.15, 0.14), (0.34, 0.32, 0.29))
        col = q.mix(q.rng(nz, 0.62, 0.80), rock, q.mix(rise, stone, grass))
        col = q.mix(wet, q.mix(1.0, col, (0.42, 0.40, 0.36), "MULTIPLY"), col)
        n = q.bump(q.math("MULTIPLY", pd, -1.0), 0.035, 0.9)
        return q.finish(col, q.rng(wet, 0, 1, 0.25, 0.9), q.bump(mid, 0.05, 0.4, n), haze)
    if kind == "track":
        dirt = q.mix(q.rng(big, 0.3, 0.7), (0.33, 0.185, 0.095), (0.44, 0.27, 0.145))
        dirt = q.mix(q.rng(q.cells(22), 0.08, 0.28), (0.25, 0.17, 0.11), dirt)
        straw = q.mix(q.rng(mid, 0.3, 0.7), (0.24, 0.165, 0.065), (0.42, 0.31, 0.135))
        side = q.rng(q.math("ADD", q.math("ABSOLUTE", y), q.math("MULTIPLY", q.math("SUBTRACT", mid, 0.5), 1.2)), 1.25, 1.75)
        n = q.bump(mid, 0.05, 0.6)
        return q.finish(q.mix(side, dirt, straw), 0.92, q.bump(fine, 0.012, 0.9, n), haze)
    white = q.mix(q.rng(big, 0.3, 0.7), (0.74, 0.79, 0.86), (0.86, 0.88, 0.91))
    pack = q.rng(q.math("ABSOLUTE", y), 0.95, 1.25)
    white = q.mix(pack, (0.60, 0.64, 0.70), white)
    rock = q.mix(q.rng(mid, 0.3, 0.7), (0.05, 0.055, 0.065), (0.17, 0.17, 0.18))
    col = q.mix(q.rng(q.math("ADD", nz, q.math("MULTIPLY", q.math("SUBTRACT", mid, 0.5), 0.35)), 0.66, 0.80), rock, white)
    n = q.bump(mid, 0.05, 0.35)
    q.b.inputs["Subsurface Weight"].default_value = 0.0
    return q.finish(col, 0.62, q.bump(fine, 0.008, 0.6, n), haze, 0.35)


def _stretch(q, s):
    if s[2] == 0.0:                                              # one axis: the direction the ripples travel
        n = q.N.new("ShaderNodeVectorMath")
        n.operation = "DOT_PRODUCT"
        q.K.new(q.pos, n.inputs[0])
        n.inputs[1].default_value = s
        c = q.N.new("ShaderNodeCombineXYZ")
        q.K.new(n.outputs["Value"], c.inputs[0])
        m = q.N.new("ShaderNodeVectorMath")
        m.operation = "DOT_PRODUCT"
        q.K.new(q.pos, m.inputs[0])
        m.inputs[1].default_value = (-s[1], s[0], 0)
        q.K.new(m.outputs["Value"], c.inputs[1])
        return c.outputs[0]
    n = q.N.new("ShaderNodeVectorMath")
    n.operation = "MULTIPLY"
    q.K.new(q.pos, n.inputs[0])
    n.inputs[1].default_value = s
    return n.outputs[0]


# ---- things on the ground ---------------------------------------------------------------------------
def _mesh(name, v, f, mat, col, smooth=True):
    me = bpy.data.meshes.new(name)
    v, f = np.asarray(v, np.float32), np.asarray(f, np.int32)
    n = f.shape[1]
    me.vertices.add(len(v))
    me.vertices.foreach_set("co", v.ravel())
    me.loops.add(f.size)
    me.loops.foreach_set("vertex_index", f.ravel())
    me.polygons.add(len(f))
    me.polygons.foreach_set("loop_start", np.arange(0, f.size, n, dtype=np.int32))
    me.update(calc_edges=True)
    me.validate()
    if smooth:
        me.shade_smooth()
    me.materials.append(mat)
    ob = bpy.data.objects.new(name, me)
    col.objects.link(ob)
    return ob


def _ball(sub):
    import bmesh
    bm = bmesh.new()
    bmesh.ops.create_icosphere(bm, subdivisions=sub, radius=1.0)
    bm.verts.ensure_lookup_table()
    v = np.array([p.co[:] for p in bm.verts])
    f = np.array([[p.index for p in q.verts] for q in bm.faces])
    bm.free()
    return v, f


def stones(land, name, spots, mat, sub=3, rough=0.38, flat=0.62, sink=0.32):
    """spots: (x, y, size). Each stone is a lumpy ball with flattened faces, sunk a third into the ground."""
    V, Fa, n = [], [], 0
    rs = np.random.RandomState(7)
    v0, f0 = _ball(sub)
    for x, y, r in spots:
        v = v0.copy()
        for _ in range(9):                                       # broken faces
            d = rs.normal(size=3)
            d /= np.linalg.norm(d)
            c = rs.uniform(0.55, 0.88)
            over = v @ d - c
            v -= np.outer(np.clip(over, 0, None) * 0.92, d)
        s = rs.uniform(0, 100)
        v *= (1 + rough * 0.35 * fbm(v[:, 0] * 1.7 + s, v[:, 1] * 1.7 + v[:, 2] * 2.1, 5, 4))[:, None]
        v *= np.array([1, rs.uniform(0.7, 1.1), flat * rs.uniform(0.75, 1.25)]) * r
        a = rs.uniform(0, 2 * np.pi)
        v[:, :2] = v[:, :2] @ np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
        z = float(land.h(np.array([x]), np.array([y]))[0])
        V.append(v + np.array([x, y, z + r * flat * (1 - 2 * sink) * 0.6]))
        Fa.append(f0 + n)
        n += len(v)
    return _mesh(name, np.concatenate(V), np.concatenate(Fa), mat, land.col, smooth=sub > 2)


def tufts(land, name, spots, mat, blades=16, height=0.34, spread=0.10, bend=0.5):
    """Grass: bunches of bent, tapering blades."""
    rs = np.random.RandomState(11)
    V, Fa, n = [], [], 0
    xs, ys = np.array([q[0] for q in spots]), np.array([q[1] for q in spots])
    zs = land.h(xs, ys)
    for (x, y, k), z in zip(spots, zs):
        a = rs.uniform(0, 2 * np.pi, blades)
        r = rs.uniform(0, spread, blades) * k
        L = height * k * rs.uniform(0.55, 1.15, blades)
        lean = bend * rs.uniform(0.2, 1.1, blades)
        w = 0.0042 * k * rs.uniform(0.7, 1.3, blades) * (1 + 0.6 * (blades < 12))
        for i in range(blades):
            d = np.array([math.cos(a[i]), math.sin(a[i]), 0])
            s = np.array([-d[1], d[0], 0]) * w[i]
            p0 = np.array([x, y, z - 0.02]) + d * r[i]
            pts = [p0 + d * lean[i] * L[i] * u * u + np.array([0, 0, L[i] * u * (1 - 0.25 * lean[i] * u)]) for u in (0, 0.4, 0.75, 1.0)]
            V += [pts[0] - s, pts[0] + s, pts[1] - s * 0.85, pts[1] + s * 0.85, pts[2] - s * 0.5, pts[2] + s * 0.5, pts[3], pts[3] + s * 0.05]
            Fa += [[n, n + 1, n + 3, n + 2], [n + 2, n + 3, n + 5, n + 4], [n + 4, n + 5, n + 7, n + 6]]
            n += 8
    return _mesh(name, np.array(V), np.array(Fa), mat, land.col, smooth=False)


def one_frame(ob, f, s):
    """An object that lives for one frame only."""
    ob["one"] = f
    for g, v in ((1, f != 1), (f, False), (f + 1, True)):
        ob.hide_render = v
        ob.keyframe_insert("hide_render", frame=g)


def spray(s, name, mat, col, born, pos, vel, size, life, windows, g=9.8, floor=None, stretch=0.022, drag=0.6, sub=1):
    """Drops: arrays of birth times, places (n, 3), speeds (n, 3), radii, life times. World coordinates; one mesh a frame."""
    born, pos, vel, size, life = (np.asarray(a, float) for a in (born, pos, vel, size, life))
    v0, f0 = _ball(sub)
    for f in range(1, int(round(s.dur * 30)) + 2):
        t = (f - 1) / 30.0
        if not any(a <= t < b for a, b in windows):
            continue
        q = t - born
        k = (q >= 0) & (q < life)
        if not k.any():
            continue
        q = q[k][:, None]
        d = (1 - np.exp(-drag * q)) / drag
        p = pos[k] + vel[k] * d
        p[:, 2] -= 0.5 * g * q[:, 0] ** 2
        v = vel[k] * np.exp(-drag * q)
        v[:, 2] -= g * q[:, 0]
        r = size[k] * np.clip((life[k] - q[:, 0]) / (0.25 * life[k]), 0, 1) * np.clip(q[:, 0] / 0.03 + 0.4, 0, 1)
        if floor is not None:
            lo = floor(p[:, 0], p[:, 1]) if callable(floor) else floor
            ok = p[:, 2] > lo
            p, v, r = p[ok], v[ok], r[ok]
        if not len(p):
            continue
        sp = np.linalg.norm(v, axis=1)[:, None]
        n = v / np.maximum(sp, 1e-6)
        a = v0[None] * r[:, None, None]
        along = (a * n[:, None]).sum(-1, keepdims=True)
        a = a + n[:, None] * along * np.minimum(sp * stretch / np.maximum(r[:, None], 1e-4), 3.0)[:, None]
        V = (a + p[:, None]).reshape(-1, 3)
        F = (f0[None] + (np.arange(len(p)) * len(v0))[:, None, None]).reshape(-1, 3)
        one_frame(_mesh(f"{name}_{f}", V, F, mat, col), f, s)


# ---- a place ----------------------------------------------------------------------------------------
class Land:
    def __init__(self, stage, kind, windows, bumps=(), sun=None, density=1.0):
        self.s, self.kind, self.windows, self.bumps = stage, kind, windows, list(bumps)
        self.look = dict(KINDS[kind])
        if sun:
            self.look["sun"] = sun
        self.col = bpy.data.collections.new("Nature")
        stage.scene.collection.children.link(self.col)
        self.haze = self.look["haze"]
        self._ground()
        self._dress(density)
        self._light()
        stage.lands = getattr(stage, "lands", []) + [self]

    def h(self, x, y):
        return HEIGHT[self.kind](np.asarray(x, float), np.asarray(y, float), self.bumps)

    def on(self, t):
        return any(a <= t < b for a, b in self.windows)

    def _ground(self):
        def axis(c, inner, d0, outer):                           # fine where the car is, coarse far away
            a, d = [0.0], d0
            while a[-1] < outer:
                a.append(a[-1] + d)
                if a[-1] > inner:
                    d *= 1.033
            a = np.array(a)
            return np.concatenate([c - a[::-1], c + a[1:]])
        X, Y = axis(-2.0, 9.0, 0.045, 260.0), axis(0.0, 3.4, 0.035, 260.0)
        gx, gy = np.meshgrid(X, Y, indexing="ij")
        z = self.h(gx.ravel(), gy.ravel())
        v = np.stack([gx.ravel(), gy.ravel(), z], 1)
        nx, ny = len(X), len(Y)
        i = (np.arange(nx - 1)[:, None] * ny + np.arange(ny - 1)[None]).ravel()
        f = np.stack([i, i + ny, i + ny + 1, i + 1], 1)
        self.mat = ground_material(self.kind, self.haze)
        self.ground = _mesh("n_ground", v, f, self.mat, self.col)
        print(f"[nature] {self.kind}: ground {nx}x{ny}")

    def _spots(self, n, near, far, size, seed, keep=lambda x, y: True, clear=1.35, power=2.0):
        rs, out = np.random.RandomState(seed), []
        while len(out) < n:
            r = near + (far - near) * rs.uniform() ** power
            a = rs.uniform(0, 2 * np.pi)
            x, y = -1.0 + 1.7 * r * math.cos(a), r * math.sin(a)
            k = size[0] * (size[1] / size[0]) ** (rs.uniform() ** 2.2)
            if abs(y) - k > clear and keep(x, y):
                out.append((x, y, k))
        return out

    def _dress(self, dens):
        if self.kind == "rocks":
            if self.bumps:                                       # the stones under the wheels: a finer skin and a darker rock than the ground
                q = _Nodes("n_crag")
                col = q.mix(q.rng(q.noise(5.0, 8, 0.65), 0.32, 0.68), (0.13, 0.105, 0.085), (0.40, 0.33, 0.27))
                crag_m = q.finish(col, 0.85, q.bump(q.noise(26, 9, 0.7), 0.018, 0.8), self.haze)
                V, Fa, n = [], [], 0
                for bx, by, br, bh in self.bumps:
                    R, T = np.linspace(0, 1.12, 90) * br, np.linspace(0, 2 * np.pi, 220, endpoint=False)
                    gx, gy = bx + np.outer(R, np.cos(T)), by + 0.80 * np.outer(R, np.sin(T))
                    up = crag(gx, gy, bx, by, br, bh)
                    z = self.h(gx, gy) + 0.006 - 0.06 * (1 - step(0.002, 0.030, up))
                    V.append(np.stack([gx.ravel(), gy.ravel(), z.ravel()], 1))
                    i, j = np.meshgrid(np.arange(89), np.arange(220), indexing="ij")
                    k = (j + 1) % 220
                    Fa.append(np.stack([i * 220 + j, (i + 1) * 220 + j, (i + 1) * 220 + k, i * 220 + k], -1).reshape(-1, 4) + n)
                    n += gx.size
                _mesh("n_crag", np.concatenate(V), np.concatenate(Fa), crag_m, self.col, smooth=False)
            stones(self, "n_boulders", self._spots(int(70 * dens), 2.6, 26, (0.22, 1.15), 3, clear=1.5), self.mat, sub=4)
            stones(self, "n_stones", self._spots(int(900 * dens), 1.4, 15, (0.025, 0.16), 5, clear=1.05), self.mat, sub=2)
            q = _Nodes("n_brush")
            brush = q.finish(q.mix(q.noise(3.0, 3), (0.20, 0.17, 0.075), (0.36, 0.30, 0.15)), 0.85, None, self.haze)
            tufts(self, "n_brush", self._spots(int(260 * dens), 1.9, 22, (0.7, 1.5), 9, clear=1.4), brush, 26, 0.26, 0.16, 0.8)
        elif self.kind == "dunes":
            q = _Nodes("n_brush")
            brush = q.finish(q.mix(q.noise(3.0, 3), (0.26, 0.20, 0.08), (0.42, 0.34, 0.16)), 0.85, None, self.haze)
            tufts(self, "n_brush", self._spots(int(26 * dens), 3.5, 24, (0.8, 1.7), 9, clear=2.2), brush, 40, 0.34, 0.16, 0.9)
        elif self.kind == "river":
            dry = lambda x, y: float(self.h(np.array([x]), np.array([y]))[0]) > WATER + 0.10  # noqa: E731
            q = _Nodes("n_stone")
            col = q.mix(q.rng(q.noise(1.4, 6), 0.3, 0.7), (0.15, 0.145, 0.135), (0.40, 0.38, 0.35))
            rock = q.finish(col, 0.8, q.bump(q.noise(9, 8, 0.65), 0.05, 0.8), self.haze)
            stones(self, "n_boulders", self._spots(int(46 * dens), 2.6, 22, (0.20, 0.85), 3, clear=1.6), rock, sub=4)
            stones(self, "n_stones", self._spots(int(900 * dens), 1.4, 12, (0.03, 0.15), 5, clear=1.05), rock, sub=2)
            q = _Nodes("n_grass")
            q.b.inputs["Subsurface Weight"].default_value = 0.0
            grass = q.finish(q.mix(q.noise(0.9, 4), (0.075, 0.125, 0.025), (0.24, 0.26, 0.075)), 0.7, None, self.haze)
            tufts(self, "n_grass", self._spots(int(5200 * dens), 2.2, 30, (0.6, 1.5), 9, keep=lambda x, y: dry(x, y) and abs(y) > 1.9, power=1.5),
                  grass, 14, 0.36, 0.13, 0.6)
            self._water()
        elif self.kind == "track":
            stones(self, "n_stones", self._spots(int(420 * dens), 1.5, 14, (0.025, 0.20), 5, clear=1.0), self.mat, sub=3)
            q = _Nodes("n_grass")
            grass = q.finish(q.mix(q.noise(0.7, 4), (0.30, 0.205, 0.075), (0.54, 0.41, 0.19)), 0.75, None, self.haze)
            tufts(self, "n_grass", self._spots(int(6500 * dens), 1.6, 34, (0.6, 1.6), 9, clear=1.25, power=1.5), grass, 14, 0.46, 0.13, 0.55)
        elif self.kind == "snow":
            q = _Nodes("n_stone")
            nz = q.sep(q.geo.outputs["Normal"])["Z"]
            rock = q.mix(q.rng(q.noise(1.4, 6), 0.3, 0.7), (0.05, 0.055, 0.06), (0.17, 0.165, 0.16))
            cap = q.rng(q.math("ADD", nz, q.math("MULTIPLY", q.math("SUBTRACT", q.noise(4, 5), 0.5), 0.5)), 0.45, 0.60)
            m = q.finish(q.mix(cap, rock, (0.84, 0.87, 0.91)), 0.75, q.bump(q.noise(9, 8, 0.65), 0.05, 0.6), self.haze)
            stones(self, "n_boulders", self._spots(int(46 * dens), 3.0, 26, (0.25, 1.2), 3, clear=1.9), m, sub=4)

    def _water(self):
        q = _Nodes("n_water")
        flow = q.N.new("ShaderNodeVectorMath")                   # it runs along Y
        flow.operation = "ADD"
        q.K.new(_stretch(q, (1.0, 0.55, 1.0)), flow.inputs[0])
        move = q.N.new("ShaderNodeCombineXYZ")
        q.K.new(move.outputs[0], flow.inputs[1])
        for f, v in ((1, 0.0), (3001, 100 * 0.62)):
            move.inputs[1].default_value = v
            move.inputs[1].keyframe_insert("default_value", frame=f)
        _linear(q.m.node_tree)
        a = q.noise(1.6, 5, 0.55, vec=flow.outputs[0], dist=0.6)
        b = q.noise(7.5, 4, 0.55, vec=flow.outputs[0], dist=0.8)
        n = q.bump(a, 0.075, 0.55)
        n = q.bump(b, 0.022, 0.7, n)
        q.b.inputs["Transmission Weight"].default_value = 1.0
        q.b.inputs["IOR"].default_value = 1.33
        foam_at = q.rng(q.math("ADD", q.noise(3.0, 8, 0.7, vec=flow.outputs[0], dist=1.2), 0.0), 0.70, 0.80, 0.0, 0.55)
        col = q.mix(foam_at, (0.17, 0.29, 0.25), (0.62, 0.70, 0.68))
        at = q.N.new("ShaderNodeAttribute")                      # white water, painted by wake()
        at.attribute_name = "foam"
        white = q.rng(q.math("ADD", at.outputs["Fac"], q.math("MULTIPLY", q.math("SUBTRACT", q.noise(9.0, 8, 0.75, vec=flow.outputs[0], dist=0.8), 0.5), 1.1)), 0.42, 0.72)
        col = q.mix(white, col, (0.90, 0.94, 0.95))
        q.finish(col, 0.05, n, None, 0.5)
        q.K.new(q.math("MULTIPLY", 0.62, q.math("SUBTRACT", 1.0, white)), q.b.inputs["Transmission Weight"])   # a little silt: river, not sea
        q.K.new(q.math("ADD", 0.05, q.math("MULTIPLY", white, 0.6)), q.b.inputs["Roughness"])
        self.water_mat = q.m
        lp = q.N.new("ShaderNodeLightPath")                      # sunlight reaches the bed
        tr = q.N.new("ShaderNodeBsdfTransparent")
        tr.inputs["Color"].default_value = (0.75, 0.86, 0.84, 1)
        mx = q.N.new("ShaderNodeMixShader")
        q.K.new(lp.outputs["Is Shadow Ray"], mx.inputs[0])
        q.K.new(q.b.outputs[0], mx.inputs[1])
        q.K.new(tr.outputs[0], mx.inputs[2])
        q.K.new(mx.outputs[0], q.out.inputs["Surface"])
        X, Y = np.array([-26, -20, *PATCH[:2], -0.2, 1, 2.5, 4, 6]), np.array([-120, -40, -12, *PATCH[2:], 12, 30, 60, 120])
        gx, gy = np.meshgrid(X, Y, indexing="ij")
        i = (np.arange(8)[:, None] * 9 + np.arange(8)[None]).ravel()
        i = i[~((i // 9 == 2) & (i % 9 == 3))]                   # the patch where the car goes through is made by wake()
        self.water = _mesh("n_water", np.stack([gx.ravel(), gy.ravel(), np.full(81, WATER)], 1),
                           np.stack([i, i + 9, i + 10, i + 1], 1), q.m, self.col)

    def wake(self, run, step_x=0.075, bow=1.0):
        """The water round a car that has moved run(t): a bow wave, two crests that spread behind it, foam. One mesh a frame."""
        s = self.s
        x0, x1, y0, y1 = PATCH
        X, Y = np.linspace(x0, x1, int((x1 - x0) / step_x) + 1), np.linspace(y0, y1, int((y1 - y0) / step_x) + 1)
        gx, gy = np.meshgrid(X, Y, indexing="ij")
        nx, ny = gx.shape
        i = (np.arange(nx - 1)[:, None] * ny + np.arange(ny - 1)[None]).ravel()
        quads = np.stack([i, i + ny, i + ny + 1, i + 1], 1)
        rim = np.minimum(np.minimum(gx - x0, x1 - gx), np.minimum(gy - y0, y1 - gy))
        rim = step(0.0, 0.8, rim)
        ay = np.abs(gy)
        last = None
        for f in range(1, int(round(s.dur * 30)) + 2):
            t = (f - 1) / 30.0
            if not self.on(t):
                continue
            nose = run(t) - 0.68
            v = max(0.0, forward(run, t))
            deep = float(WATER - self.h(np.array([nose + 0.1]), np.array([0.0]))[0])
            k = float(step(0.02, 0.45, np.array([deep]))[0]) * min(1.0, v / 2.6)
            u = gx - nose
            n1 = noise(gx * 2.3 + 5, gy * 2.3 - t * 0.9, 21)
            n2 = noise(gx * 6.0, gy * 6.0 - t * 1.6, 22)
            hump = np.exp(-((u + 0.28) / 0.42) ** 2) * np.exp(-(ay / 1.02) ** 4)
            off = ay - 0.92 - 0.44 * np.clip(u, 0, None)
            crest = np.exp(-(off / 0.26) ** 2) * np.exp(-np.clip(u, 0, None) / 3.2) * step(-0.5, 0.25, u)
            trail = step(3.4, 3.9, u) * np.exp(-np.clip(u - 3.6, 0, None) / 2.6) * np.exp(-(ay / 0.95) ** 4)
            hull = np.exp(-(np.clip(ay - 0.80, 0, None) / 0.16) ** 2) * step(-0.2, 0.1, u) * (1 - step(3.7, 4.1, u)) * (deep > 0.1)
            z = k * (0.34 * bow * hump * (1 + 0.5 * n1 + 0.4 * n2) + 0.17 * crest * (1 + 0.6 * n1 + 0.5 * n2) + 0.05 * trail * (n1 + n2)) + 0.012 * n1 + 0.006 * n2
            foam = k * (1.0 * hump * step(-0.55, 0.05, u) + 0.85 * crest + 0.75 * trail) + (0.30 + 0.35 * k) * hull * step(3.0, 0.4, np.abs(u - 1.6))
            ob = _mesh(f"n_wake_{f}", np.stack([gx.ravel(), gy.ravel(), WATER + (z * rim).ravel()], 1), quads, self.water_mat, self.col)
            at = ob.data.attributes.new("foam", "FLOAT", "POINT")
            at.data.foreach_set("value", np.clip(foam * rim, 0, 1).ravel().astype(np.float32))
            one_frame(ob, f, s)

    def _light(self):
        el, az, power, color = self.look["sun"]
        e, a = math.radians(el), math.radians(az)
        d = Vector((math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e)))
        ld = bpy.data.lights.new("n_sun", "SUN")
        ld.energy, ld.color, ld.angle = power, color, math.radians(0.9)
        lo = bpy.data.objects.new("n_sun", ld)
        lo.rotation_mode = "QUATERNION"
        lo.rotation_quaternion = d.to_track_quat("Z", "Y")
        self.col.objects.link(lo)
        w = self.s.scene.world
        nt = w.node_tree
        N, K = nt.nodes, nt.links
        out = next(n for n in N if n.type == "OUTPUT_WORLD")
        old = out.inputs["Surface"].links[0].from_socket
        sky = N.new("ShaderNodeTexSky")
        sky.sky_type = "MULTIPLE_SCATTERING"
        sky.sun_disc = False
        sky.sun_elevation, sky.sun_rotation = e, math.pi / 2 - a
        sky.aerosol_density = 1.6
        bg = N.new("ShaderNodeBackground")
        bg.inputs["Strength"].default_value = self.look["sky"]
        # clouds: thin, high, seen by the camera and in the paint
        tc = N.new("ShaderNodeTexCoord")
        sp = N.new("ShaderNodeSeparateXYZ")
        K.new(tc.outputs["Generated"], sp.inputs[0])

        def m(op, p, q=0.0):
            n = N.new("ShaderNodeMath")
            n.operation = op
            for i, v in enumerate((p, q)):
                if isinstance(v, (int, float)):
                    n.inputs[i].default_value = v
                else:
                    K.new(v, n.inputs[i])
            return n.outputs[0]
        zz = m("ADD", m("MAXIMUM", sp.outputs[2], 0.0), 0.12)
        cb = N.new("ShaderNodeCombineXYZ")
        K.new(m("DIVIDE", sp.outputs[0], zz), cb.inputs[0])
        K.new(m("MULTIPLY", m("DIVIDE", sp.outputs[1], zz), 0.45), cb.inputs[1])
        cn = N.new("ShaderNodeTexNoise")
        K.new(cb.outputs[0], cn.inputs["Vector"])
        cn.inputs["Scale"].default_value, cn.inputs["Detail"].default_value = 1.1, 9
        cn.inputs["Roughness"].default_value, cn.inputs["Distortion"].default_value = 0.60, 0.5
        mr = N.new("ShaderNodeMapRange")
        mr.interpolation_type = "SMOOTHSTEP"
        K.new(cn.outputs["Fac"], mr.inputs[0])
        mr.inputs[1].default_value, mr.inputs[2].default_value, mr.inputs[4].default_value = 0.50, 0.78, 0.60
        mx = N.new("ShaderNodeMixRGB")
        K.new(m("MULTIPLY", mr.outputs[0], m("MINIMUM", m("MULTIPLY", m("MAXIMUM", sp.outputs[2], 0.0), 6.0), 1.0)), mx.inputs["Fac"])
        K.new(sky.outputs[0], mx.inputs["Color1"])
        mx.inputs["Color2"].default_value = (7.5, 7.2, 6.9, 1)
        K.new(mx.outputs[0], bg.inputs["Color"])
        mix = N.new("ShaderNodeMixShader")
        self.sw = N.new("ShaderNodeValue")
        K.new(self.sw.outputs[0], mix.inputs[0])
        K.new(old, mix.inputs[1])
        K.new(bg.outputs[0], mix.inputs[2])
        K.new(mix.outputs[0], out.inputs["Surface"])

    # ---- the car on the ground -----------------------------------------------------------------
    def wheel_z(self, x, y):
        """How far a wheel standing at (x, y) is lifted: the tyre rolls over the ground, it does not cut into it."""
        u = np.linspace(-R_W * 0.92, R_W * 0.92, 25)
        cap = R_W - np.sqrt(R_W ** 2 - u ** 2)
        best = -9.0
        for w in (-0.06, 0.0, 0.06):
            best = max(best, float(np.max(self.h(x + u, np.full_like(u, y + w)) - cap)))
        return best

    def drive(self, run, soft=0.012, lean=0.55):
        """run(t): metres along X. The whole car rides on the ground while this place is on the screen."""
        s = self.s
        table = {}

        def contact(x, y):                                       # sampled every 2 cm, read with interpolation
            i = math.floor(x / 0.02)
            for k in (i, i + 1):
                if (k, y) not in table:
                    table[k, y] = self.wheel_z(k * 0.02, y) - soft
            f = x / 0.02 - i
            return table[i, y] * (1 - f) + table[i + 1, y] * f

        def smooth(x, y):                                        # tyres and springs take the edge off
            return sum(contact(x + d, y) * w for d, w in ((-0.06, 0.2), (0, 0.6), (0.06, 0.2)))
        pose = {}

        def state(t):
            if t not in pose:
                dx = run(t)
                z = {c: smooth(x0 + dx, y0) for c, x0, y0 in (("FL", 0, -HALF), ("FR", 0, HALF), ("RL", WB, -HALF), ("RR", WB, HALF))}
                rf, rr = (math.atan2(z[a + "R"] - z[a + "L"], 2 * HALF) for a in "FR")
                zf, zr = (z["FL"] + z["FR"]) / 2, (z["RL"] + z["RR"]) / 2
                pitch = math.atan2(zf - zr, WB)                  # nose up
                roll = (rf + rr) / 2
                body = Matrix.Translation((dx, 0, zf)) @ Matrix.Rotation(pitch, 4, "Y") @ Matrix.Rotation(roll, 4, "X")
                pose[t] = (body, rf - roll, rr - roll)
            return pose[t]
        self.state = state
        s.globals.append(("M", None, lambda t: state(t)[0] if self.on(t) else Matrix.Identity(4)))

        def tilt(i, x):
            def fn(t):
                if not self.on(t):
                    return Matrix.Identity(4)
                a = state(t)[i]
                p = Matrix.Translation((x, 0, R_W))
                return p @ Matrix.Rotation(a, 4, "X") @ p.inverted()
            fn.last = True                                       # after the wheel's own rolling and steering
            return fn
        front = ["ax_front_axle", "wheel_FL", "wheel_FR", "ax_track_rod"]
        rear = ["ax_rear_axle", "wheel_RL", "wheel_RR"]
        for keys, i, x in ((front, 1, 0.0), (rear, 2, WB)):
            for k in keys:
                if k in s.nodes and s.nodes[k].parent is None:
                    s.matrix_op(k, tilt(i, x))
        return state

    # ---- on and off -------------------------------------------------------------------------------
    def switch(self, n_frames, fps):
        vis = [self.on((f - 1) / fps + 1e-4) for f in range(1, n_frames + 1)]
        self.vis = vis
        for i, v in enumerate(vis):
            if i == 0 or v != vis[i - 1]:
                self.sw.outputs[0].default_value = 1.0 if v else 0.0
                self.sw.outputs[0].keyframe_insert("default_value", frame=i + 1)
                for ob in self.col.objects:
                    if "one" in ob:                              # wake and spray keep their own time
                        continue
                    ob.hide_render = not v
                    ob.keyframe_insert("hide_render", frame=i + 1)
        _constant(self.s.scene.world.node_tree)
        return vis


def _fcurves(idb):
    if not idb.animation_data or not idb.animation_data.action:
        return
    for layer in idb.animation_data.action.layers:
        for strip in layer.strips:
            for bag in strip.channelbags:
                yield from bag.fcurves


def _linear(idb):
    for fc in _fcurves(idb):
        for k in fc.keyframe_points:
            k.interpolation = "LINEAR"


def _constant(idb):
    for fc in _fcurves(idb):
        for k in fc.keyframe_points:
            k.interpolation = "CONSTANT"


def forward(run, t, d=0.04):
    """Metres a second towards -X. At a cut the car jumps to another place: then the side of t without the jump counts."""
    a, b = (run(t - d) - run(t)) / d, (run(t) - run(t + d)) / d
    if abs(a - b) > 8.0:
        return a if abs(a) < abs(b) else b
    return (a + b) / 2


def build(stage, kind, windows, **kw):
    return Land(stage, kind, windows, **kw)


def switch_all(stage, n_frames, fps):
    """Called by the stage when everything else is set: the hall is off while a place is on."""
    lands = getattr(stage, "lands", [])
    if not lands:
        return
    out = [any(v) for v in zip(*[ld.switch(n_frames, fps) for ld in lands])]
    hall = bpy.data.collections["Garage"].objects
    for i, v in enumerate(out):
        if i == 0 or v != out[i - 1]:
            for ob in hall:
                ob.hide_render = v
                ob.keyframe_insert("hide_render", frame=i + 1)
