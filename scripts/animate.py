"""Tear-down animation of the built car.

    blender -b build/<car>.blend -P scripts/animate.py -- [--out build/<car>_anim.blend]
            [--labels build/labels.json] [--render workbench|eevee|cycles] [--frames a:b]
            [--step n] [--res 1920x1080] [--samples 64] [--dir renders/anim/x] [--stills f1,f2]

Every assembly empty (ASM_<key>) keeps its parent and is animated in its parent's space:
a unit flies as one piece when its root moves, comes apart when its children move.
Order, camera stations and timing live in <car>/episode.py and director_base.py (see director.py).
"""
import sys
import os
import json
import math
import argparse
import bisect
import fnmatch

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)

import bpy  # noqa: E402
import numpy as np  # noqa: E402
from mathutils.bvhtree import BVHTree
from mathutils import Vector, Quaternion  # noqa: E402
import garage  # noqa: E402
import director as D  # noqa: E402

FPS = D.FPS
Z = Vector((0, 0, 1))
QI = Quaternion()


def F(t):
    return 1 + int(round(t * FPS))


def smooth(u):
    u = min(1.0, max(0.0, u))
    return u * u * (3 - 2 * u)


def smoother(u):
    u = min(1.0, max(0.0, u))
    return u * u * u * (u * (6 * u - 15) + 10)


def ease_out(u):
    u = min(1.0, max(0.0, u))
    return 1 - (1 - u) ** 3


def back_out(u, s=1.2):
    u = min(1.0, max(0.0, u)) - 1
    return u * u * ((s + 1) * u + s) + 1


def lerp(a, b, u):
    return a + (b - a) * u


# ======================================================================================
# scene graph
# ======================================================================================
class Node:
    def __init__(self, ob):
        self.ob = ob
        self.key = ob.name[4:]
        self.label = ob.get("label", self.key)
        self.group = ob.get("group", "")
        try:
            self.info = json.loads(ob.get("info", "{}"))
        except Exception:
            self.info = {}
        self.out = None
        if "out" in ob:
            v = Vector(ob["out"])
            if v.length > 1e-6:
                self.out = v.normalized()
        self.parent = None
        self.children = []
        self.c0 = ob.matrix_world.translation.copy()
        self.meshes = [c for c in ob.children if c.type == "MESH"]
        self.core = []                      # bbox corners of the node's own parts, node space
        for m in self.meshes:
            mw = m.matrix_world
            for c in m.bound_box:
                self.core.append(mw @ Vector(c) - self.c0)
        self.C = np.array([tuple(p) for p in self.core]) if self.core else None
        self.frames = []                    # animation track in parent space
        self.poses = []
        self.PF = self.QF = None            # final (floor) world pose
        self.slot = None

    # -- tree helpers
    def subtree(self):
        yield self
        for c in self.children:
            yield from c.subtree()

    def all_pts(self):
        pts = list(self.core)
        for c in self.children:
            off = c.c0 - self.c0
            pts += [p + off for p in c.all_pts()]
        return pts

    def n_parts(self):
        return sum(len(n.meshes) for n in self.subtree())

    # -- track
    @property
    def loc0(self):
        return self.c0 - self.parent.c0 if self.parent else self.c0.copy()

    def set(self, f, loc, rot):
        if self.frames and f <= self.frames[-1]:
            i = bisect.bisect_left(self.frames, f)
            if i < len(self.frames) and self.frames[i] == f:
                self.poses[i] = (loc.copy(), rot.copy())
                del self.frames[i + 1:], self.poses[i + 1:]
                return
            del self.frames[i:], self.poses[i:]
        self.frames.append(f)
        self.poses.append((loc.copy(), rot.copy()))

    def at(self, f):
        i = bisect.bisect_right(self.frames, f) - 1
        if i < 0:
            return self.loc0, QI
        return self.poses[i]

    def world(self, f):
        loc, rot = self.at(f)
        if self.parent is None:
            return loc, rot
        pl, pr = self.parent.world(f)
        return pl + pr @ loc, pr @ rot

    def seg(self, f0, f1, fn):
        """Dense keys f0..f1 from fn(u, f) -> (loc, rot)."""
        f1 = max(f1, f0 + 1)
        for f in range(f0, f1 + 1):
            self.set(f, *fn((f - f0) / (f1 - f0), f))

    def hold(self, f):
        self.set(f, *self.at(f))

    def densify(self, fa, fb):
        """A key on every frame fa..fb, with the values the track already has there."""
        keys = dict(zip(self.frames, self.poses))
        for f in range(fa, fb + 1):
            if f not in keys:
                loc, rot = self.at(f)
                keys[f] = (loc.copy(), rot.copy())
        self.frames = sorted(keys)
        self.poses = [keys[f] for f in self.frames]

    def low_z(self, f, subtree=False):
        """Height of the lowest corner of the node's parts (or of the whole unit) at frame f."""
        z = 1e9
        for m in (self.subtree() if subtree else (self,)):
            if m.C is None:
                continue
            loc, rot = m.world(f)
            z = min(z, loc.z + float((m.C @ np.array(rot.to_matrix()[2])).min()))
        return z


def load_nodes():
    bpy.context.view_layer.update()
    nodes = {}
    for ob in bpy.data.objects:
        if ob.type == "EMPTY" and ob.name.startswith("ASM_"):
            nodes[ob.name] = Node(ob)
    for n in nodes.values():
        p = n.ob.parent
        if p is not None and p.name in nodes:
            n.parent = nodes[p.name]
            n.parent.children.append(n)
    return {n.key: n for n in nodes.values()}


def keep_above(n, fa, fb, subtree=False, floor=0.003, win=5):
    """Nothing goes through the floor: where the node (or its whole unit) would dip below it
    between frames fa and fb, the node is raised by just that much, eased in and out.
    A pose that already sits lower at either end (a tyre's contact patch) is left as it is."""
    fs = list(range(fa, fb + 1))
    low = np.array([n.low_z(f, subtree) for f in fs])
    if low.min() > 1e8:
        return 0.0
    floor = min(floor, low[0], low[-1])
    d = np.maximum(0.0, floor - low)
    if d.max() < 2e-4:
        return 0.0
    k = len(d)
    pad = np.pad(d, win, mode="edge")
    mx = np.array([pad[i:i + 2 * win + 1].max() for i in range(k)])
    sm = np.convolve(np.pad(mx, win, mode="edge"), np.ones(2 * win + 1) / (2 * win + 1), mode="valid")
    edge = np.minimum(1.0, np.minimum(np.arange(k), np.arange(k)[::-1]) / (2.0 * win))
    up = np.maximum(sm * edge, d)
    n.densify(fa, fb)
    for f, dz in zip(fs, up):
        if dz <= 0.0:
            continue
        i = bisect.bisect_left(n.frames, f)
        loc, rot = n.poses[i]
        v = Z * float(dz)
        if n.parent is not None:
            v = n.parent.world(f)[1].inverted() @ v
        n.poses[i] = (loc + v, rot)
    return float(d.max())


def unit_box(n, f):
    """World bounding box of a whole unit at frame f, from the corners of its parts' boxes."""
    lo = np.full(3, 1e9)
    hi = np.full(3, -1e9)
    for m in n.subtree():
        if m.C is None:
            continue
        loc, rot = m.world(f)
        P = m.C @ np.array(rot.to_matrix()).T + np.array(loc)
        lo, hi = np.minimum(lo, P.min(axis=0)), np.maximum(hi, P.max(axis=0))
    return lo, hi


def clear_over(n, fa, fb, obstacles, margin=0.06, win=7, top=None):
    """A unit on its way to the floor goes over what still stands on the car, not through it.

    obstacles: (lo, hi) boxes of the units not yet taken off. Where the unit's own box would
    pass through one of them, the unit is raised until it clears its top, eased in and out.
    A box the unit starts or ends in (the shell a part is lifted out of) is left alone."""
    fs = list(range(fa, fb + 1))
    boxes = [unit_box(n, f) for f in fs]
    if boxes[0][0][0] > 1e8:
        return 0.0

    def hits(b, o):
        return bool((b[0] < o[1]).all() and (o[0] < b[1]).all())

    obs = [o for o in obstacles if not hits(boxes[0], o) and not hits(boxes[-1], o)]
    d = np.zeros(len(fs))
    for i, b in enumerate(boxes):
        for o in obs:
            # anything it passes above or through is cleared by its top: once raised over the
            # wings it must not meet the windscreen it would have gone under
            if (b[0][:2] < o[1][:2]).all() and (o[0][:2] < b[1][:2]).all() and b[0][2] < o[1][2] + margin:
                d[i] = max(d[i], o[1][2] + margin - b[0][2])
        if top is not None:
            d[i] = max(0.0, min(d[i], top - b[1][2]))
    if os.environ.get("DEBUG_OVER"):
        print("[over]", n.key, len(obstacles), "obstacles,", len(obs), "counted; start box", boxes[0][0].round(2),
              boxes[0][1].round(2), "end box", boxes[-1][0].round(2), boxes[-1][1].round(2))
        print("[over] need", d.round(2).tolist())
        print("[over] low", [round(float(b[0][2]), 2) for b in boxes], "high", [round(float(b[1][2]), 2) for b in boxes])
    if d.max() < 1e-3:
        return 0.0
    k = len(d)
    pad = np.pad(d, win, mode="edge")
    mx = np.array([pad[i:i + 2 * win + 1].max() for i in range(k)])
    sm = np.convolve(np.pad(mx, win, mode="edge"), np.ones(2 * win + 1) / (2 * win + 1), mode="valid")
    edge = np.minimum(1.0, np.minimum(np.arange(k), np.arange(k)[::-1]) / float(win))
    edge = edge * edge * (3 - 2 * edge)
    up = np.maximum(sm, d) * edge                             # the ends stay put: nothing is in the way there
    n.densify(fa, fb)
    for f, dz in zip(fs, up):
        if dz <= 0.0:
            continue
        i = bisect.bisect_left(n.frames, f)
        loc, rot = n.poses[i]
        n.poses[i] = (loc + Z * float(dz), rot)
    return float(d.max())


def lift_point(n, out, dist):
    """Where a unit goes when it comes off the car: along its way out, but a unit that leaves
    downwards (an axle) is only lowered until it is just clear of the floor."""
    if out.z < -1e-3:
        low = min(n.c0.z + p.z for p in n.all_pts())
        dist = min(dist, max(0.0, (low - 0.03) / -out.z))
    return n.c0 + out * dist


def bbox(pts):
    lo = Vector((min(p.x for p in pts), min(p.y for p in pts), min(p.z for p in pts)))
    hi = Vector((max(p.x for p in pts), max(p.y for p in pts), max(p.z for p in pts)))
    return lo, hi


# ======================================================================================
# floor layout ("knolling")
# ======================================================================================
def land_rot(n):
    """How a part lies on the floor: thin upright panels go flat, outer face up."""
    if any(fnmatch.fnmatchcase(n.key, k) for k in getattr(D, "LAY_FLAT", ())):
        # a flat part that sits tilted on the car (steering wheel, sun visor): its thin way up
        A = np.array([tuple(m.matrix_world @ v.co) for m in n.meshes for v in m.data.vertices])
        w, ax = np.linalg.eigh(np.cov((A - A.mean(axis=0)).T))
        a = Vector(ax[:, 0])
        return (a if a.z >= 0 else -a).rotation_difference(Vector((0, 0, 1)))
    lo, hi = bbox(n.core)
    d = hi - lo
    c = (lo + hi) / 2 + n.c0
    out = n.out
    if d.z > 0.12:
        if d.y < 0.55 * d.z and d.x > 1.6 * d.y:
            s = out.y if out is not None and abs(out.y) > 0.3 else c.y
            return Quaternion((1, 0, 0), math.copysign(math.pi / 2, s if s else 1))
        if d.x < 0.55 * d.z and d.y > 1.6 * d.x:
            s = out.x if out is not None and abs(out.x) > 0.3 else c.x - D.CAR[0]
            return Quaternion((0, 1, 0), -math.copysign(math.pi / 2, s if s else 1))
        if d.z > 2.0 * max(d.x, d.y):
            return Quaternion((0, 1, 0), math.pi / 2)
    return Quaternion()


class Shelf:
    def __init__(self, x0, x1, y0, y1, far_first=False):
        self.x0, self.x1, self.y0, self.y1 = x0, x1, y0, y1
        self.x, self.y, self.rowh = x0, y0, 0.0
        self.far_first = far_first

    def origin(self, x, y, h):
        """Where a plot of depth h placed at (x, y) really goes: far-first fields fill from y1 down."""
        return (x, self.y1 - (y - self.y0) - h) if self.far_first else (x, y)

    def place(self, w, h):
        if w > self.x1 - self.x0 + 1e-6:
            return None
        x, y, rowh = self.x, self.y, self.rowh
        if x + w > self.x1 + 1e-6:
            x, y, rowh = self.x0, y + rowh, 0.0
        if y + h > self.y1 + 1e-6:
            return None
        self.x, self.y, self.rowh = x + w, y, max(rowh, h)
        return x, y


def layout(acts):
    fields = {k: Shelf(*v, far_first=k in D.FIELDS_FAR_FIRST) for k, v in D.FIELDS.items()}
    used = {k: 0.0 for k in fields}
    plots = []
    for act in acts:
        for root in act["roots"]:
            units = [m for m in root.subtree() if m.core and not (m is root and act["kind"] == "stay")]
            if not units:
                continue
            for m in units:
                m.QF = land_rot(m)
                lo, hi = bbox([m.QF @ p for p in m.core])
                m.fp = (lo, hi)
                g = 0.05 + 0.05 * min(1.0, max(hi.x - lo.x, hi.y - lo.y))
                m.fw, m.fh = hi.x - lo.x + g, hi.y - lo.y + g
            units.sort(key=lambda m: (-round(m.fh, 2), -m.fw))
            plots.append((sum(m.fw * m.fh for m in units), root, units, act.get("field", "")))
    # the biggest plots are placed first, so the large panels end up in the far rows and the
    # small parts in front of them, nearer the camera
    plots.sort(key=lambda p: -p[0])
    for area, root, units, first in plots:
        if True:
            pref = first + D.GROUP_FIELDS.get(root.group, "RFBX")     # an act may name its field: field="R"
            placed = False
            for fk in pref:
                fld = fields[fk]
                wmax = fld.x1 - fld.x0
                wp = min(wmax, max(max(m.fw for m in units), math.sqrt(area * 1.45)))
                # pack the plot
                sh = Shelf(0.0, wp, 0.0, 1e9)
                loc = [sh.place(m.fw, m.fh) for m in units]
                if any(p is None for p in loc):
                    continue
                W = max(p[0] + m.fw for p, m in zip(loc, units))
                H = sh.y + sh.rowh
                o = fld.place(W + 0.10, H + 0.10)
                if o is None:
                    continue
                o = fld.origin(o[0], o[1], H + 0.10)
                for p, m in zip(loc, units):
                    lo, hi = m.fp
                    sx, sy = o[0] + p[0] + m.fw / 2, o[1] + p[1] + m.fh / 2
                    m.slot = (sx, sy)
                    m.PF = Vector((sx - (lo.x + hi.x) / 2, sy - (lo.y + hi.y) / 2, 0.004 - lo.z))
                used[fk] += (W + 0.1) * (H + 0.1)
                placed = True
                if first:
                    print(f"[animate] {root.key}: asked for field {first}, lies in {fk}")
                break
            if not placed:
                print("[animate] WARNING: no floor space for", root.key)
                for m in units:
                    m.PF, m.QF = m.c0.copy(), Quaternion()
    for k, v in used.items():
        f = D.FIELDS[k]
        print(f"[animate] field {k}: {v:.1f} of {(f[1] - f[0]) * (f[3] - f[2]):.1f} m2 used")

    # nodes without parts of their own just sit among their children
    def fill(n):
        for c in n.children:
            fill(c)
        if n.PF is None:
            pts = [c.PF for c in n.children if c.PF is not None]
            if pts:
                n.PF = sum(pts, Vector()) / len(pts) + Vector((0, 0, 0.3))
            else:
                n.PF = n.c0.copy()
            n.QF = Quaternion()

    for act in acts:
        for root in act["roots"]:
            if act["kind"] == "stay" and root.core:
                lo, _ = bbox(root.core)
                root.PF = root.c0 + Vector((0, 0, 0.004 - (root.c0.z + lo.z)))
                root.QF = Quaternion()
            fill(root)


def final_local(n):
    if n.parent is None:
        return n.PF.copy(), n.QF.copy()
    pq = n.parent.QF.inverted()
    return pq @ (n.PF - n.parent.PF), pq @ n.QF


# ======================================================================================
# camera
# ======================================================================================
class Camera:
    """Keyed states (az, el, r, lens, target, shift), smooth between keys, cut on double keys."""
    KEYS = ("az", "el", "r", "lens", "shift", "tx", "ty", "tz", "free")
    ZMAX = garage.H - 0.95

    def __init__(self):
        self.t = []
        self.s = []
        self.live = None                # D.CAM_LIVE: slow waves on top of the keyed states ...
        self.live_span = (0.0, 0.0)     # ... between these times (the tear-down itself)

    @staticmethod
    def norm(st):
        tg = st.get("tgt", D.CAR)
        return dict(az=st["az"], el=st["el"], r=st["r"], lens=st.get("lens", 40), shift=st.get("shift", 0.0),
                    tx=tg[0], ty=tg[1], tz=tg[2], free=st.get("free", 0.0))

    def key(self, t, st):
        self.t.append(t)
        self.s.append(self.norm(st))

    def last(self):
        return dict(self.s[-1])

    def state(self, t):
        i = bisect.bisect_right(self.t, t) - 1
        if i < 0:
            return self.s[0]
        if i >= len(self.t) - 1:
            return self.s[-1]
        t0, t1 = self.t[i], self.t[i + 1]
        if t1 - t0 < 1e-6:
            return self.s[i + 1]
        u = smoother((t - t0) / (t1 - t0))
        a, b = self.s[i], self.s[i + 1]
        return {k: lerp(a[k], b[k], u) for k in self.KEYS}

    def basis(self, t, drift=True):
        s = self.state(t)
        az, el = s["az"], s["el"]
        if drift:
            az += 2.2 * math.sin(2 * math.pi * t / 23.0)
            el += 0.5 * math.sin(2 * math.pi * t / 31.0)
            lv = self.live
            if lv:      # never still: it arcs round the car, rises and creeps in, each in its own time
                w = smooth((t - self.live_span[0]) / 1.5) * (1 - smooth((t - self.live_span[1] + 1.5) / 1.5))
                az += w * lv["az"] * math.sin(2 * math.pi * t / lv["az_period"])
                el += w * lv["el"] * math.sin(2 * math.pi * t / lv["el_period"] + 1.0)
                s = dict(s, r=s["r"] * (1 - w * lv["push"] * math.sin(2 * math.pi * t / lv["push_period"])))
        az, el = math.radians(az), math.radians(el)
        if s["free"] < 0.5 and s["tz"] + s["r"] * math.sin(el) > self.ZMAX:
            el = math.asin(max(-1.0, min(1.0, (self.ZMAX - s["tz"]) / s["r"])))
        d = Vector((math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)))
        fh = Vector((-math.cos(az), -math.sin(az), 0.0))
        rh = Vector((fh.y, -fh.x, 0.0))
        tgt = Vector((s["tx"], s["ty"], s["tz"])) - rh * s["shift"]
        pos = tgt + d * s["r"]
        fwd = (tgt - pos).normalized()
        right = fwd.cross(Z).normalized()
        up = right.cross(fwd)
        return dict(pos=pos, fwd=fwd, right=right, up=up, lens=s["lens"], r=s["r"], free=s["free"])


def in_frame(s, P, margin=0.12):
    """Is the point P in frame from the keyed camera state s, clear of the edges."""
    c = Camera()
    c.key(0.0, s)
    pr = project(c.basis(0.0, drift=False), P)
    return pr is not None and margin < pr[0] < 1 - margin and margin < pr[1] < 1 - margin


def follow_station(st, P, margin=0.12, turn=0.6, zoom=1.3):
    """A camera state near st (a keyed state) from which the floor point P is in frame, or None
    when it already is, or cannot be without swinging the camera right away from the car."""
    tg = Vector((st["tx"], st["ty"], st["tz"]))

    def seen(s):
        c = Camera()
        c.key(0.0, s)
        pr = project(c.basis(0.0, drift=False), P)
        return pr is not None and margin < pr[0] < 1 - margin and margin < pr[1] < 1 - margin

    base = dict(st, tgt=tuple(tg))
    if seen(base):
        return None
    for w in (0.15, 0.3, 0.45, 0.6):
        for k in (1.0, 1.15, 1.3):
            if w > turn + 1e-6 or k > zoom + 1e-6:
                continue
            t2 = tg.lerp(Vector((P.x, P.y, tg.z * 0.6)), w)
            s = dict(base, tgt=tuple(t2), r=st["r"] * k)
            if seen(s):
                return s
    return None


def project(cb, p):
    v = p - cb["pos"]
    z = v.dot(cb["fwd"])
    if z < 0.05:
        return None
    th = 18.0 / cb["lens"]
    return (0.5 + 0.5 * v.dot(cb["right"]) / (z * th), 0.5 - 0.5 * v.dot(cb["up"]) / (z * th * 9 / 16))


# ======================================================================================
# the show
# ======================================================================================
def make_acts(nodes):
    tops = [n for n in nodes.values() if n.parent is None]
    tops.sort(key=lambda n: n.key)
    taken = set()
    acts = []
    for rule in D.ACTS:
        hit = []
        for pat in rule["match"]:
            hit += [n for n in tops if fnmatch.fnmatchcase(n.key, pat) and n.key not in taken
                    and n not in hit and n.key not in rule.get("keep", ())]
        if not hit:
            continue
        for n in hit:
            taken.add(n.key)
        if rule["kind"] == "feature":
            for n in hit:
                acts.append(dict(rule, roots=[n]))
        else:
            acts.append(dict(rule, roots=hit))
    rest = [n for n in tops if n.key not in taken]
    if rest:
        print("[animate] no rule for:", ", ".join(n.key for n in rest))
        i = next((k for k, a in enumerate(acts) if D.UNMATCHED_BEFORE in a["match"]), len(acts))
        groups = {}
        for n in rest:
            groups.setdefault(n.group, []).append(n)
        for g, lst in groups.items():
            acts.insert(i, dict(match=[g], kind="batch", cam="left", roots=lst))
            i += 1
    return acts


def unit_radius(n):
    pts = n.all_pts()
    return max(p.length for p in pts) if pts else 0.2


def explode_offsets(root, depth=0, scale=1.0, out=None):
    """Offsets (parent space) that pull a unit apart into an exploded view."""
    out = {} if out is None else out
    R = unit_radius(root)
    for c in root.children:
        rad = c.loc0
        d = c.out if c.out is not None else (rad.normalized() if rad.length > 1e-4 else Z)
        rc = unit_radius(c)
        out[c.key] = (d * (0.20 * R + 0.50 * rc) + rad * 0.40) * scale
        if depth < 2:
            explode_offsets(c, depth + 1, scale * 0.55, out)
    return out


_GEO = {}


def _piece(n):
    """World-space geometry of a node's own parts as they sit on the car: (vertices, polygons, lo, hi)."""
    if n.key not in _GEO:
        dg = bpy.context.evaluated_depsgraph_get()
        V, P = [], []
        for m in n.meshes:
            e = m.evaluated_get(dg)
            me = e.to_mesh()
            k = len(V)
            mw = e.matrix_world
            V += [mw @ v.co for v in me.vertices]
            P += [tuple(i + k for i in f.vertices) for f in me.polygons]
            e.to_mesh_clear()
        A = np.array([tuple(v) for v in V]) if V else np.zeros((0, 3))
        _GEO[n.key] = (A, P, A.min(axis=0) if len(A) else None, A.max(axis=0) if len(A) else None)
    return _GEO[n.key]


_ANCHOR = {}


def anchor(n):
    """(node, offset in its space) of a point on the surface of the unit's biggest part, on the
    side the unit leaves by. A leader that ends at the origin of an assembly often ends on
    nothing: between a pair of hinges, in the hole of a tyre."""
    if n.key not in _ANCHOR:
        best = None
        for m in n.subtree():
            for ob in m.meshes:
                pts = [ob.matrix_world @ Vector(c) for c in ob.bound_box]
                lo, hi = bbox(pts)
                c = (lo + hi) / 2                              # equal twins: the left one, then by name -
                rank = (round((hi - lo).length, 3), -round(c.y, 3), ob.name)   # the same on every run
                if best is None or rank > best[4]:
                    best = ((hi - lo).length, m, ob, c, rank)
        if best is None:
            _ANCHOR[n.key] = (n, Vector())
        else:
            size, m, ob, c, _ = best
            out = n.out if n.out is not None else Z
            e = ob.evaluated_get(bpy.context.evaluated_depsgraph_get())
            me = e.to_mesh()
            mw = e.matrix_world
            want = c + out * (0.25 * size)
            v = min((mw @ v.co for v in me.vertices), key=lambda w: (w - want).length_squared, default=c)
            e.to_mesh_clear()
            _ANCHOR[n.key] = (m, v - m.c0)
    return _ANCHOR[n.key]


def tag_visibility(scene, nodes, CB, labels, step=2):
    """For every name tag and call-out: is its part in view of the camera, frame by frame.

    A tag on a part that is behind the car points at whatever is in front of it. Rays go from
    the camera to a handful of points of the unit; it counts as seen when one of them gets
    there, or is stopped by the unit itself. Window glass does not stop a ray. Of the parts of
    a batch, the four biggest that are seen for most of their tag's time keep it. The leader
    ends on the sample point that is in view for longest."""
    owner = {}
    for n in nodes.values():
        for ob in n.meshes:
            owner[ob.name] = n
    jobs = []                                                 # (label, unit, sample points)
    for c in labels["tags"]:
        jobs.append((c, nodes[c["key"]]))
    for c in labels["callouts"]:
        for it in c["items"]:
            it["f0"], it["f1"], it["base"] = c["f0"], c["f1"], c["base"]
            jobs.append((it, nodes[it["key"]]))
    samples = {}

    def points(n):
        if n.key not in samples:
            pts = [anchor(n)]
            rng = np.random.default_rng(len(n.key) * 7919 + sum(map(ord, n.key)))
            for m in n.subtree():
                A = _piece(m)[0] if m.meshes else np.zeros((0, 3))
                for i in (rng.choice(len(A), size=min(len(A), 3), replace=False) if len(A) else ()):
                    pts.append((m, Vector(A[i]) - m.c0))
            if len(pts) > 13:
                keep = rng.choice(len(pts) - 1, size=12, replace=False) + 1
                pts = [pts[0]] + [pts[i] for i in sorted(keep)]
            samples[n.key] = pts
        return samples[n.key]

    glass = {}

    def is_glass(ob, idx):
        e = ob.evaluated_get(dg)
        mats = e.data.materials
        if not len(mats):
            return False
        k = e.data.polygons[idx].material_index if idx < len(e.data.polygons) else 0
        mt = mats[min(k, len(mats) - 1)]
        if mt is None:
            return False
        if mt.name not in glass:
            glass[mt.name] = "glass" in mt.name.lower()
        return glass[mt.name]

    def seen(n, f):
        """Which of the unit's sample points the camera sees at frame f."""
        mine = set(m.key for m in n.subtree())
        cam = CB[f]["pos"]
        res = []
        for m, off in points(n):
            loc, rot = m.world(f)
            p = loc + rot @ off
            pr = project(CB[f], p)
            if pr is None or not (0.0 < pr[0] < 1.0 and 0.0 < pr[1] < 1.0):
                res.append(False)
                continue
            d = p - cam
            dist = d.length
            d.normalize()
            o, left = cam.copy(), dist - 0.004
            ok = False
            for _ in range(8):
                hit, hl, _n, idx, ob, _m = scene.ray_cast(dg, o, d, distance=left)
                if not hit:
                    ok = True
                    break
                who = owner.get(ob.name)
                if who is not None and who.key in mine:
                    ok = True
                    break
                if not is_glass(ob, idx):
                    break
                adv = (hl - o).length + 0.003
                o, left = o + d * adv, left - adv
                if left <= 0:
                    ok = True
                    break
            res.append(ok)
        return res

    scene.frame_set(1)                                        # the sample points are taken on the whole car
    dg = bpy.context.evaluated_depsgraph_get()
    for c, n in jobs:
        points(n)
    frames = {}
    for c, n in jobs:
        c["_vis"] = {}
        for f in range(c["base"], c["f1"] + 1, step):
            frames.setdefault(f, []).append((c, n))
    for f in sorted(frames):
        scene.frame_set(f)
        dg = bpy.context.evaluated_depsgraph_get()
        for c, n in frames[f]:
            c["_vis"][f] = seen(n, f)
    for c, n in jobs:
        v = c.pop("_vis")
        fs = sorted(v)
        shown = [f for f in fs if f >= c["f0"]]
        # the leader ends on the point that is in view for longest (the anchor, if it is as good)
        score = [sum(1 for f in shown if v[f][j]) for j in range(len(points(n)))]
        j = max(range(len(score)), key=lambda q: (score[q], -q))
        m, off = points(n)[j]
        track = []
        for f in range(c["base"], c["base"] + len(c["track"])):
            loc, rot = m.world(f)
            track.append(project(CB[f], loc + rot @ off))
        c["track"] = track
        c["vis"] = "".join("1" if v[fs[min(len(fs) - 1, (f - c["base"]) // step)]][j] else "0"
                           for f in range(c["base"], c["base"] + len(c["track"])))
        lo, hi = bbox(n.all_pts()) if n.all_pts() else (Vector(), Vector())
        c["size"] = round((hi - lo).length, 3)
    for c in labels["callouts"]:
        for it in c["items"]:
            for k in ("f0", "f1", "base"):
                it.pop(k)
    kept, dropped = [], []
    by_act = {}
    for c in labels["tags"]:
        by_act.setdefault(c.get("act", -1), []).append(c)
    for a, tags in sorted(by_act.items()):
        tags.sort(key=lambda c: -c["size"])
        ok = [c for c in tags if c["vis"][c["f0"] - c["base"]:].count("1") >= 0.6 * (c["f1"] - c["f0"])]
        dropped += [f"{c['key']} {c['vis'].count('1') * 100 // max(1, len(c['vis']))}%" for c in tags if c not in ok[:4]]
        for i, c in enumerate(ok[:4]):
            c["slot"] = i
            kept.append(c)
    labels["tags"] = sorted(kept, key=lambda c: c["f0"])
    scene.frame_set(1)
    print(f"[animate] name tags: {len(kept)} in view, {len(dropped)} parts of the batches without one "
          f"(share of the time in view): {', '.join(dropped)}")
    hid = [f"{c['key']} {c['vis'].count('1') * 100 // max(1, len(c['vis']))}%" for c in kept if "0" in c["vis"]]
    if hid:
        print("[animate] tags hidden for part of their time (share in view):", ", ".join(hid))


_REST = {}


def rest_tree(m):
    """(BVH, lo, hi) of a node's own parts as they sit on the car, or None."""
    if m.key not in _REST:
        A, P, lo, hi = _piece(m) if m.meshes else (np.zeros((0, 3)), [], None, None)
        _REST[m.key] = (BVHTree.FromPolygons([tuple(r) for r in A], P), lo, hi) if len(A) else None
    return _REST[m.key]


def clear_at(root, shift, others):
    """Does the unit, moved by shift from its place on the car, meet none of the other pieces
    (nodes, as they sit on the car)? Exact triangles."""
    sh = np.array(tuple(shift))
    for m in root.subtree():
        if not m.meshes:
            continue
        A, P, lo, hi = _piece(m)
        if not len(A):
            continue
        lo2, hi2, t = lo + sh, hi + sh, None
        for o in others:
            r = rest_tree(o)
            if r is None or (lo2 > r[2]).any() or (r[1] > hi2).any():
                continue
            if t is None:
                t = BVHTree.FromPolygons([tuple(x) for x in A + sh], P)
            if t.overlap(r[0]):
                return False
    return True


def clear_pose(root, f, others):
    """As clear_at, with every piece of the unit where its track has it at frame f."""
    for m in root.subtree():
        if not m.meshes:
            continue
        A, P, lo, hi = _piece(m)
        if not len(A):
            continue
        loc, rot = m.world(f)
        B = (A - np.array(m.c0)) @ np.array(rot.to_matrix()).T + np.array(loc)
        lo2, hi2, t = B.min(axis=0), B.max(axis=0), None
        for o in others:
            r = rest_tree(o)
            if r is None or (lo2 > r[2]).any() or (r[1] > hi2).any():
                continue
            if t is None:
                t = BVHTree.FromPolygons([tuple(x) for x in B], P)
            if t.overlap(r[0]):
                return False
    return True


def arc_clear(root, f0, f1, others, top):
    """A part leaving from inside the car takes a higher arc when the straight way to its place
    on the floor goes through what still stands (a tunnel cover through the side of the tub).
    The lowest of a few arcs that meets nothing is used, else the one that meets least."""
    fs = list(range(f0 + 2, f1 - 1, 3))
    if not fs or not others:
        return 0.0, 0, 0

    def bad():
        return sum(0 if clear_pose(root, f, others) else 1 for f in fs)

    def add(dh):
        for f in range(f0, f1 + 1):
            i = bisect.bisect_left(root.frames, f)
            u = (f - f0) / max(1, f1 - f0)
            loc, rot = root.poses[i]
            root.poses[i] = (loc + Z * (dh * math.sin(math.pi * u ** 0.7)), rot)

    base = bad()
    if not base:
        return 0.0, 0, 0
    room = top - max(unit_box(root, f)[1][2] for f in fs)
    best, h = (base, 0.0), 0.0
    for nh in (0.3, 0.6, 0.9, 1.25, 1.6):
        if nh > room:
            break
        add(nh - h)
        h = nh
        b = bad()
        if b < best[0]:
            best = (b, h)
        if b == 0:
            break
    add(best[1] - h)
    return best[1], base, best[0]


def stack_explosion(root, off, plan, gap=0.03):
    """Keep the real order of assembly in the exploded view. plan: {"up": [...], "down": [...]}, child
    keys from the inside out (a list inside is one layer), "clear": [patterns]}. Parts deep in a unit are pushed out by
    their size, so a head used to overtake its own valve cover and a crankshaft its sump."""
    def reach_z(c):
        lo, hi = 1e9, -1e9

        def walk(m, z):
            nonlocal lo, hi
            z += off[m.key].z if m.key in off else 0.0
            if m.meshes and len(_piece(m)[0]):
                lo, hi = min(lo, _piece(m)[2][2] + z), max(hi, _piece(m)[3][2] + z)
            for x in m.children:
                walk(x, z)
        walk(c, 0.0)
        return lo, hi

    kids = {c.key: c for c in root.children}
    _, _, lo0, hi0 = _piece(root)
    # "clear": what the upper stack must stay above as it is (pistons drawn out of their bores)
    held = [reach_z(c)[1] for k, c in kids.items() if any(fnmatch.fnmatchcase(k, x) for x in plan.get("clear", []))]
    for way, edge, s in (("up", max([hi0[2]] + held), 1.0), ("down", lo0[2], -1.0)):
        for layer in plan.get(way, []):
            layer = [kids[k] for k in ([layer] if isinstance(layer, str) else layer) if k in kids]
            far = edge
            for c in layer:
                lo, hi = reach_z(c)
                need = edge + s * gap - (lo if s > 0 else hi)
                off[c.key] = off[c.key] + Vector((0, 0, need))
                far = hi + need if s > 0 and (far - hi - need) < 0 else (lo + need if s < 0 and lo + need < far else far)
            edge = far


def clear_explosion(root, off, reach=3.0):
    """Push further out whatever still sits inside something else in the exploded view.

    The plain offsets are a fraction of the unit's size, so a deep-seated part (a piston in its
    bore, a camshaft in the block, a hub on its spindle) would stop half-way out and be shown like
    that for the whole hold. Here every pair of pieces that moved against each other and still
    intersect is taken apart: of the two branches under their common parent, the one already
    further out goes further along its own way out, and whatever it carries goes with it."""
    pieces = [m for m in root.subtree() if m.meshes and len(_piece(m)[0])]
    R = unit_radius(root)

    def chain(m):
        c = [m]
        while c[-1] is not root:
            c.append(c[-1].parent)
        return c[::-1]                                        # root ... m

    chains = {m.key: chain(m) for m in pieces}

    def shift(m):
        v = Vector()
        for x in chains[m.key][1:]:
            if x.key in off:
                v += off[x.key]
        return v

    trees = {}

    def tree(m):
        sh = shift(m)
        k = (m.key, round(sh.x, 5), round(sh.y, 5), round(sh.z, 5))
        if trees.get(m.key, (None,))[0] != k:
            A, P, lo, hi = _piece(m)
            B = A + np.array(tuple(sh))
            trees[m.key] = (k, BVHTree.FromPolygons([tuple(r) for r in B], P), lo + np.array(tuple(sh)),
                            hi + np.array(tuple(sh)))
        return trees[m.key]

    stuck, pushes = set(), 0
    for it in range(60):
        moved = set()
        for i, a in enumerate(pieces):
            for b in pieces[i + 1:]:
                ca, cb = chains[a.key], chains[b.key]
                k = 0
                while k < min(len(ca), len(cb)) and ca[k] is cb[k]:
                    k += 1
                A1 = ca[k] if k < len(ca) and ca[k].key in off else None      # the branches under the
                B1 = cb[k] if k < len(cb) and cb[k].key in off else None      # common parent
                if A1 is None and B1 is None:
                    continue                                  # they never move against each other
                if (A1 and A1.key in moved) or (B1 and B1.key in moved):
                    continue                                  # look again next round
                ta, tb = tree(a), tree(b)
                if (ta[2] > tb[3]).any() or (tb[2] > ta[3]).any() or not ta[1].overlap(tb[1]):
                    continue
                cand = [x for x in (A1, B1) if x is not None and x.key not in stuck]
                if not cand:
                    continue
                m = max(cand, key=lambda x: (off[x.key] + x.loc0).length)
                d = m.out if m.out is not None else off[m.key].normalized()
                off[m.key] = off[m.key] + d * max(0.02, 0.22 * unit_radius(m))
                moved.add(m.key)
                if off[m.key].length > reach * R:
                    stuck.add(m.key)
        pushes += len(moved)
        if not moved:
            break
    print(f"[animate] {root.key}: exploded view cleared in {it + 1} rounds, {pushes} pushes, {len(pieces)} pieces")
    if stuck:
        print(f"[animate] {root.key}: still inside a neighbour when exploded: {sorted(stuck)}")
    return off


def show_rotation(n, cam_dir, face=None):
    """World rotation that presents the unit's outer face to the camera, 3/4 on. face: the
    face to show when it is not the way the unit leaves by (a windscreen lifts off upwards)."""
    if face is None:                                          # a shaft leaves end first: that is not how to show it
        face = next((v for k, v in getattr(D, "SHOW_FACE", {}).items() if fnmatch.fnmatchcase(n.key, k)), None)
    out = Vector(face).normalized() if face is not None else (n.out if n.out is not None else Z)
    ch = Vector((cam_dir.x, cam_dir.y, 0.0)).normalized()
    if abs(out.z) < 0.75:
        oh = Vector((out.x, out.y, 0.0)).normalized()
        want = Quaternion(Z, math.radians(D.SHOW_YAW)) @ ch
        ang = math.atan2(oh.cross(want).z, oh.dot(want))
        return Quaternion(Z, ang)
    right = (-ch).cross(Z)
    return Quaternion(right, math.radians(34) * (1 if out.z > 0 else -0.6))


def fit_distance(R, lens, fill=0.60):
    return R / (fill * (18.0 / lens) * 9 / 16)


def build_timeline(nodes, acts):
    cam = Camera()
    labels = dict(captions=[], callouts=[], tags=[], counter=[], titles=[])
    # ---- the hook: before any title the whole car bursts into an exploded view and snaps back
    hook = getattr(D, "HOOK", None)
    t = 0.0
    if hook:
        h1 = hook["t_start"] + hook["t_out"]
        h2 = h1 + hook["t_hold"]
        h3 = h2 + hook["t_back"]
        t = h3 + hook["t_rest"]
        for th, st in zip((0.0, h1, h2, t), hook["cam"]):
            cam.key(th, st)
    t_hook = t
    # ---- intro
    for dur, a, b in D.INTRO:
        cam.key(t, a)
        cam.key(t + dur, b)
        t += dur
    t_intro = t
    labels["titles"].append(dict(t0=t_hook + D.T_TITLE[0], t1=t_hook + D.T_TITLE[1], title=D.TITLE, sub=D.SUBTITLE,
                                 style="intro"))
    labels["t_intro"] = t_intro
    labels["t_hook"] = t_hook
    if D.T_INTRO_OVERLAP:
        labels["t_counter"] = t_intro - D.T_INTRO_OVERLAP - 0.4   # on screen, at zero, before the first part moves
    t -= D.T_INTRO_OVERLAP                                    # the first part lifts as the last shot settles
    cam_intro = cam.last()

    # ---- plan the acts (times and camera) before any part moves
    n_feat = sum(1 for a in acts if a["kind"] != "batch")
    idx = 0
    prev_fol = None
    waited = []
    for act in acts:
        st = dict(D.STATIONS[act.get("cam", "front_left")])
        if prev_fol:                                          # the camera has turned away to a landing:
            here = [r.c0 for r in act["roots"]]               # is the place this one leaves from still in frame?
            if not in_frame(prev_fol, sum(here, Vector()) / len(here), 0.10):
                t += D.CAM_FOLLOW.get("wait", 0.0)            # no - wait for the camera to come back
                act["back"] = True
                waited.append(act["roots"][0].key)
        prev_fol = None
        act["t0"] = t
        if act["kind"] == "feature":
            n = act["roots"][0]
            idx += 1
            act["index"] = idx
            R = unit_radius(n)
            act["R"] = R
            strip = bool(act.get("strip")) and bool(n.children)
            act["strip"] = strip
            act["off"] = explode_offsets(n) if strip else {}
            Rx = R
            if strip:
                Rx = max((act["off"][c.key] + c.loc0).length + unit_radius(c) for c in n.children)
                limit = max(1.25 * R, min(0.80 * (18.0 / st["lens"]) * 9 / 16 * D.D_MAX_EXPL, 2.1 * R))
                if Rx > limit:
                    k = max(0.15, (limit - R) / max(1e-6, Rx - R))
                    act["off"] = {key: v * k for key, v in act["off"].items()}
                    Rx = limit
                if getattr(D, "EXPLODE_CLEAR", False):        # nothing stays inside its neighbour
                    clear_explosion(n, act["off"])
                    if act.get("stack"):
                        stack_explosion(n, act["off"], act["stack"])
                    Rx = max((act["off"][c.key] + c.loc0).length + unit_radius(c) for c in n.children)
                Rx = max(R, Rx)
            act["Rx"] = Rx
            Rs = R
            if D.SHOW_LONG < 1.0:                             # long and thin: sized by its length, less strictly
                lo, hi = bbox(n.all_pts())
                dd = sorted(hi - lo)
                if dd[2] > 2.5 * dd[1]:
                    Rs = R * D.SHOW_LONG
            d0 = min(D.D_MAX_SHOW, max(D.D_MIN_SHOW, fit_distance(Rs, st["lens"], D.SHOW_FILL)))
            d1 = min(D.D_MAX_EXPL, max(d0, fit_distance(Rx, st["lens"], 0.80)))
            st["r"] = min(D.D_MAX_EXPL + 4.1, max(st["r"], max(d0, d1) + 3.9))
            act["d0"], act["d1"] = d0, d1
            if D.CAM_FOLLOW and act.get("follow", True):      # its place on the floor is out of frame: look that way
                pts = [m.PF for m in n.subtree() if m.PF is not None and m.core]
                if pts:
                    prev_fol = follow_station(Camera.norm(st), sum(pts, Vector()) / len(pts), D.CAM_FOLLOW["margin"],
                                              D.CAM_FOLLOW.get("turn", 0.6), D.CAM_FOLLOW.get("zoom", 1.3))
            act["fol"] = prev_fol
            ta = t + D.T_LIFT + D.T_FLY                       # arrival
            if strip:
                act["t_expl"] = ta + D.T_HOLD_STRIP
                act["t_floor"] = act["t_expl"] + D.T_EXPLODE + D.T_HOLD_EXPL * (D.HOLD_FEW if len(n.children) <= 2 else 1.0)
            else:
                act["t_floor"] = ta + D.T_HOLD
            subs = []
            if strip:
                desc = [m for m in n.subtree() if m is not n]
                for pat in act.get("sub", []):
                    subs += [m for m in desc if fnmatch.fnmatchcase(m.key, pat) and m not in subs]
                act["t_sub"] = act["t_floor"]
                act["t_floor"] += len(subs) * (D.T_SUB_FLY + D.T_SUB_HOLD + D.T_SUB_BACK)
            act["subs"] = subs
            act["t_arr"] = ta
            act["t1"] = act["t_floor"] + D.T_FLOOR
            t_next = act["t_floor"] + D.T_OVERLAP
        elif act["kind"] == "batch":
            k = len(act["roots"])
            stag = min(D.T_BATCH_STAGGER, 2.4 / max(1, k))
            act["stagger"] = stag
            act["t1"] = t + stag * (k - 1) + D.T_LIFT + D.T_BATCH_HOVER + D.T_FLOOR
            t_next = t + stag * (k - 1) + D.T_BATCH_HOVER + D.T_BATCH_TAIL
        else:                                                 # stay
            idx += 1
            act["index"] = idx
            M = D.MUSIC
            t_done0 = t + D.T_STAY + D.T_FLOOR + 0.3 + 0.4
            if "t0" in M:                                     # one track from the film's first second: the slam on a downbeat
                t_slam0 = t_done0 + D.T_FINALE_HOLD + D.T_REASSEMBLE
                pad = -(t_slam0 - M["t0"]) % M["bar"]
                # ... and on a bar that leaves an allowed number of bars before the closing hit:
                # the hold may also give up to a second, or take whole bars more
                ok = [q for q in (pad + k * M["bar"] for k in (-1, 0, 1, 2, 3)) if q >= D.STAY_PAD_MIN and any(
                    (int(round((t_slam0 + q - M["t0"]) / M["bar"])) + g - M["hit_bar"] + M.get("start_bar", 0)) % 4 == 0
                    for g in M["tags"])]
                pad = min(ok, key=abs)
            else:
                span = t_done0 - (t_intro + D.T_BEAT_IN)      # first beat -> drums stop
                pad = -(span - (M["a_drop"] - M["a_entry"]) - (M["b_stop"] - M["b_groove"])) % M["bar"]
            print(f"[animate] {pad:.2f} s added to the chassis hold to land on the bar")
            act["t_floor"] = t + D.T_STAY + pad
            act["t1"] = act["t_floor"] + D.T_FLOOR
            t_next = act["t1"] + 0.3
        act["n_feat"] = n_feat
        act["st"] = st
        t = t_next
    t_done = t + 0.4
    # ---- the camera: it stays to watch the previous part settle, then goes to its next station.
    # With CAM_LIVE it does not stand still at the station either (see Camera.basis).
    last = cam_intro
    followed = []
    for i, act in enumerate(acts):
        st = act["st"]
        tk = max(cam.t[-1], act["t0"] + 0.45)
        mv = D.T_CAM_MOVE
        if D.CAM_MOVE_RATE:
            mv = min(2.6, max(mv, abs(st["az"] - last["az"]) / D.CAM_MOVE_RATE, abs(st["r"] - last["r"]) / 2.5))
        if act.get("back"):                                   # straight back from the landing it turned to
            tk, mv = cam.t[-1], D.CAM_FOLLOW.get("back", 1.6)
        cam.key(tk, last)
        cam.key(tk + mv, st)
        last = cam.last()
        if act.get("fol") and act["t_floor"] > cam.t[-1] + 0.2:
            fol = act["fol"]
            if fol:
                cam.key(act["t_floor"], last)
                cam.key(act["t_floor"] + D.T_FLOOR, fol)
                last = dict(fol)
                followed.append(act["roots"][0].key)
    if followed:
        print("[animate] the camera turns to see these land:", ", ".join(followed))
    if waited:
        print("[animate] ... and these wait for it to come back:", ", ".join(waited))
    cam.live, cam.live_span = D.CAM_LIVE, (t_intro, t_done)
    # ---- finale: cut to a top shot of the laid-out parts, cut back and everything flies home
    cam.key(t_done, last)
    lo_x = lo_y = 1e9
    hi_x = hi_y = -1e9
    for m in nodes.values():                                  # what the laid-out parts cover
        if m.PF is not None and getattr(m, "fp", None) is not None and m.core:
            lo, hi = m.fp
            lo_x, hi_x = min(lo_x, m.PF.x + lo.x), max(hi_x, m.PF.x + hi.x)
            lo_y, hi_y = min(lo_y, m.PF.y + lo.y), max(hi_y, m.PF.y + hi.y)
    top = dict(D.FINALE_TOP)
    if hi_x > lo_x:
        th = 18.0 / top["lens"]
        top["tgt"] = ((lo_x + hi_x) / 2, (lo_y + hi_y) / 2, 0.0)
        top["r"] = max((hi_x - lo_x) / 2 / th, (hi_y - lo_y) / 2 / (th * 9 / 16)) / D.FINALE_FILL
        print(f"[animate] layout {hi_x - lo_x:.1f} x {hi_y - lo_y:.1f} m, top shot from {top['r']:.1f} m")
    cam.key(t_done, top)
    t_re = t_done + D.T_FINALE_HOLD
    cam.key(t_re, dict(top, r=top["r"] * 0.93))               # a slow push-in, no rotation
    cam.key(t_re, dict(D.FINALE_HERO, az=D.FINALE_HERO["az"] - 22, r=D.FINALE_HERO["r"] + 2.5))
    cam.key(t_re + D.T_REASSEMBLE, D.FINALE_HERO)
    t_end = t_re + D.T_REASSEMBLE + D.T_END_HOLD
    cam.key(t_end, dict(D.FINALE_HERO, az=D.FINALE_HERO["az"] + 14, r=D.FINALE_HERO["r"] - 0.8))
    n_frames = F(t_end)
    CB = [None] + [cam.basis((f - 1) / FPS) for f in range(1, n_frames + 2)]
    focus = [None] + [(cb["r"], 16.0 if cb.get("free", 0.0) > 0.5 else 5.6) for cb in CB[1:]]        # (distance, f-stop) per frame
    key_w = [0.0] * (n_frames + 2)                            # show-light weight per frame

    def spot(f, d, ox=-0.44, oy=0.03, dz=0.0):
        cb = CB[f]
        hw = d * 18.0 / cb["lens"]
        return cb["pos"] + cb["fwd"] * d + cb["right"] * (ox * hw) + cb["up"] * (oy * hw * 9 / 16) + Z * dz

    def track(f0, f1, fn):
        return [project(CB[f], fn(f)) for f in range(f0, f1 + 1)]

    def at(n, dz=0.0):
        """The point of a unit its leader ends on, as a function of the frame."""
        if not D.LABEL_ANCHOR:
            return lambda f: n.world(f)[0] + Z * dz
        m, off = anchor(n)

        def fn(f):
            loc, rot = m.world(f)
            return loc + rot @ off
        return fn

    def bloom(root, f0, f1, cascade=0.35):
        """Every descendant leaves for its own place on the floor."""
        desc = [m for m in root.subtree() if m is not root]
        k = len(desc)
        for i, m in enumerate(desc):
            a_loc, a_rot = m.at(f0)
            b_loc, b_rot = final_local(m)
            sh = int(round(cascade * FPS * (i / max(1, k - 1)))) if k > 1 else 0
            g0 = f0 + sh
            m.hold(g0)
            m.seg(g0, f1 + sh, lambda u, f, a_loc=a_loc, a_rot=a_rot, b_loc=b_loc, b_rot=b_rot: (
                a_loc.lerp(b_loc, smoother(u)), a_rot.slerp(b_rot, smoother(min(1.0, u / 0.72)))))

    order_all = [r for a in acts for r in a["roots"]]
    waits, arcs = [], []
    fly_over = {r.key for a in acts if a.get("over") for r in a["roots"]}
    rest_box = {}

    def standing(root):
        """Boxes of the units that are still on the car when this one leaves."""
        out = []
        for r in order_all[order_all.index(root) + 1:]:
            if r.key not in rest_box:
                pts = r.all_pts()
                rest_box[r.key] = None
                if pts:
                    lo, hi = bbox(pts)
                    rest_box[r.key] = (np.array(lo + r.c0), np.array(hi + r.c0))
            if rest_box[r.key] is not None:
                out.append(rest_box[r.key])
        return out

    def to_floor(root, f0, f1, arc=False, over=False):
        ease = smooth if D.FLOOR_EASE == "smooth" else smoother
        a_loc, a_rot = root.at(f0)
        b_loc, b_rot = root.PF, root.QF
        dist = (b_loc - a_loc).length
        Rr = unit_radius(root)
        hump = max(0.0, min(0.35 + 0.07 * dist, 3.0 - Rr - max(a_loc.z, b_loc.z)))
        root.seg(f0, f1, lambda u, f: (
            a_loc.lerp(b_loc, ease(u)) + Z * (hump * math.sin(math.pi * ease(u))),
            a_rot.slerp(b_rot, smoother(min(1.0, u / 0.72)))))
        bloom(root, f0, f1)
        if arc:
            still = [m for r in order_all[order_all.index(root) + 1:] for m in r.subtree() if m.meshes]
            h, was, now = arc_clear(root, f0, f1, still, garage.H - 0.75)
            if was:
                arcs.append(f"{root.key} +{h:.1f} m ({was}->{now})")
        if D.FLY_OVER is True or over or root.key in fly_over:   # everywhere, shown parts, or the act says over=True
            over = clear_over(root, f0, f1, standing(root), top=garage.H - 0.75, win=12)
            if over > 0.01:
                print(f"[animate] {root.key}: raised {over:.2f} m to fly over what is still on the car")
        sunk = [keep_above(m, f0, f1 + int(0.35 * FPS) + 1) for m in root.subtree()]   # parents first
        if max(sunk) > 0.002:
            print(f"[animate] {root.key}: kept above the floor on the way down (was {max(sunk) * 1000:.0f} mm under)")

    sfx = labels["sfx"] = []

    def ev(kind, f, node=None, f1=None, n=1):
        """Cue for the sound design: what happens, when, how big, where in the frame."""
        x = 0.5
        if node is not None:
            pr = project(CB[min(f, n_frames)], node.world(f)[0])
            if pr is not None:
                x = min(1.0, max(0.0, pr[0]))
        sfx.append(dict(kind=kind, f=f, f1=f1 if f1 is not None else f, x=round(x, 3), n=n,
                        size=round(unit_radius(node), 3) if node is not None else 1.0,
                        key=node.key if node is not None else ""))

    removed = 0
    total = sum(n.n_parts() for n in nodes.values() if n.parent is None)
    labels["counter"].append([1, 0])
    if hook:
        fa, fb, fc, fd = F(hook["t_start"]), F(h1), F(h2), F(h3)
        c = Vector((D.CAR[0], D.CAR[1], 0.0))
        roots = [n for n in nodes.values() if n.parent is None]
        for n in roots:
            v = n.c0 - c
            tgt = Vector((c.x + v.x * hook["spread"], c.y + v.y * hook.get("spread_y", hook["spread"]),
                          v.z * hook["lift"] + hook.get("rise", 0.0) * max(0.0, 1.0 - v.z)))
            if n.out is not None:
                tgt += Vector((n.out.x, n.out.y, max(0.0, n.out.z))) * hook.get("push", 0.25)
            tgt.z = max(n.c0.z, min(tgt.z, garage.H - 1.0 - 0.5 * unit_radius(n)))
            tgt += Vector(hook.get("offset", {}).get(n.key, (0, 0, 0)))
            d = tgt - n.c0
            n.set(1, n.c0, QI)
            n.seg(fa, fb, lambda u, f, n=n, d=d: (n.c0 + d * back_out(u, 0.9), QI))
            dr = hook.get("drift", 0.05)
            n.seg(fb, fc, lambda u, f, n=n, d=d, dr=dr: (n.c0 + d * (1.0 + dr * u), QI))  # still drifting apart
            n.seg(fc, fd, lambda u, f, n=n, d=d, dr=dr: (n.c0 + d * ((1.0 + dr) * (1.0 - u ** 2.4)), QI))  # falls home, faster and faster
            off = explode_offsets(n, scale=hook.get("inner", 0.5))
            for m in n.subtree():
                if m.key in off:
                    o = off[m.key]
                    m.set(1, m.loc0, QI)
                    m.seg(fa, fb, lambda u, f, m=m, o=o: (m.loc0 + o * back_out(u, 0.9), QI))
                    m.hold(fc)
                    m.seg(fc, fd, lambda u, f, m=m, o=o: (m.loc0 + o * (1.0 - u ** 2.4), QI))
            for m in n.subtree():                                 # parents first
                keep_above(m, fa, fd)
        for f in range(1, F(t_hook) + 1):
            focus[f] = (CB[f]["r"], 11.0)                         # the whole cloud in focus
        labels["titles"].append(dict(t0=hook["t_start"], t1=h3 + 0.25, title=f"{total:,} PARTS",
                                     sub="ONE " + D.TITLE, style="count"))
        ev("explode", fa, n=len(roots))
        ev("whoosh", fa, f1=fb)
        ev("reassemble", fc, f1=fd)
        ev("slam", fd - 2)
    # ---- animate the acts
    for act in acts:
        t0 = act["t0"]
        if act["kind"] == "feature":
            n = act["roots"][0]
            f0, f1, f2 = F(t0), F(t0 + D.T_LIFT), F(act["t_arr"])
            ff = F(act["t_floor"])
            R = act["R"]
            out = n.out if n.out is not None else Z
            lo, hi = bbox(n.all_pts())
            ext = abs(out.x) * (hi.x - lo.x) + abs(out.y) * (hi.y - lo.y) + abs(out.z) * (hi.z - lo.z)
            lift = lift_point(n, out, min(0.9, 0.22 + 0.35 * ext))
            n.set(f0, n.c0, QI)
            n.seg(f0, f1, lambda u, f: (n.c0.lerp(lift, smooth(u)), QI))
            # keep the part clear of floor and ceiling while it is on show
            s_mid = spot(f2, act["d0"])
            dz = max(0.0, (act["Rx"] * 0.9 + 0.12) - s_mid.z) - max(0.0, s_mid.z + R * 0.9 - (garage.H - 0.75))
            q_show = show_rotation(n, CB[f2]["pos"] - s_mid, act.get("face"))

            def q_at(f, q_show=q_show, f2=f2, ff=ff):
                u = (f - f2) / max(1, ff - f2)
                sw = D.SHOW_SWING
                if not sw:
                    return Quaternion(Z, math.radians(-13 + 26 * u)) @ q_show
                dur = (ff - f2) / FPS                         # swings there and back, never still for long
                k = max(1, int(round(dur / sw["period"])))
                amp = min(sw["amp"], sw["rate"] * dur / k / 2)
                return Quaternion(Z, math.radians(amp * math.sin(math.pi * k * u))) @ q_show   # moving as it arrives

            def d_at(f, act=act):
                if not act["strip"]:
                    return act["d0"]
                u = (f - F(act["t_expl"])) / (D.T_EXPLODE * FPS)
                return lerp(act["d0"], act["d1"], smoother(u))

            n.seg(f1, f2, lambda u, f: (
                lift.lerp(spot(f, act["d0"], dz=dz), smoother(u)) + Z * (0.18 * math.sin(math.pi * u)),
                QI.slerp(q_at(f2), smoother(u))))
            n.seg(f2, ff, lambda u, f: (spot(f, d_at(f), dz=dz), q_at(f)))
            for f in range(f1, ff + 1):
                w = smooth((f - f1) / max(1, f2 - f1))
                key_w[f] = max(key_w[f], w)
                d = (n.at(f)[0] - CB[f]["pos"]).length
                focus[f] = (lerp(CB[f]["r"], d, w), lerp(5.6, 4.5, w))
            sub_cues = []
            if act["strip"]:
                fe0, fe1 = F(act["t_expl"]), F(act["t_expl"] + D.T_EXPLODE)
                for m in n.subtree():
                    if m.key in act["off"]:
                        off = act["off"][m.key]
                        m.set(fe0, m.loc0, QI)
                        m.seg(fe0, fe1, lambda u, f, m=m, off=off: (m.loc0 + off * back_out(u), QI))
                # call-outs: the biggest children
                kids = sorted(n.children, key=lambda c: -unit_radius(c))[:4]
                items = []
                for c in kids:
                    items.append(dict(text=c.label, key=c.key,
                                      track=track(fe0, ff, at(c))))
                fs = F(act["t_sub"]) if act["subs"] else ff
                labels["callouts"].append(dict(f0=fe0 + 6, f1=fs, items=items, base=fe0))
                ts = act["t_sub"]
                for j, c in enumerate(act["subs"]):
                    g0, g1 = F(ts), F(ts + D.T_SUB_FLY)
                    g2 = F(ts + D.T_SUB_FLY + D.T_SUB_HOLD)
                    g3 = F(ts + D.T_SUB_FLY + D.T_SUB_HOLD + D.T_SUB_BACK)
                    a_loc, a_rot = c.at(g0)
                    Rc = unit_radius(c)
                    if D.SHOW_LONG < 1.0:                     # long and thin (a half shaft): sized by its length
                        lo, hi = bbox(c.all_pts())
                        dd = sorted(hi - lo)
                        if dd[2] > 2.5 * dd[1]:
                            Rc *= D.SHOW_LONG
                    dmax = max(1.15, act["d1"] - 0.55 * act["Rx"] - Rc)
                    dsub = min(dmax, max(1.15, fit_distance(Rc, CB[g1]["lens"], 0.40)))
                    sp = spot(g1, dsub, ox=-0.20, oy=-0.02)
                    dzs = max(0.0, (Rc + 0.1) - sp.z)
                    qc = show_rotation(c, CB[g1]["pos"] - sp)

                    def tgt(f, c=c, dsub=dsub, dzs=dzs, qc=qc, g1=g1, g2=g2):
                        u = (f - g1) / max(1, g2 - g1)
                        wp = spot(f, dsub, ox=-0.20, oy=-0.02, dz=dzs)
                        wq = Quaternion(Z, math.radians(-16 + 32 * u)) @ qc
                        pl, pr = c.parent.world(f)
                        pri = pr.inverted()
                        return pri @ (wp - pl), pri @ wq

                    sub_cues.append((g0, g1, g2, g3, c))
                    c.hold(g0)
                    c.seg(g0, g1, lambda u, f, a_loc=a_loc, a_rot=a_rot, tgt=tgt: (
                        a_loc.lerp(tgt(f)[0], smoother(u)), a_rot.slerp(tgt(f)[1], smoother(u))))
                    c.seg(g1, g2, lambda u, f, tgt=tgt: tgt(f))
                    c.seg(g2, g3, lambda u, f, a_loc=a_loc, a_rot=a_rot, tgt=tgt: (
                        tgt(f)[0].lerp(a_loc, smoother(u)), tgt(f)[1].slerp(a_rot, smoother(u))))
                    for f in range(g0, g3 + 1):
                        w = smooth((f - g0) / max(1, g1 - g0)) * (1 - smooth((f - g2) / max(1, g3 - g2)))
                        dc = (c.world(f)[0] - CB[f]["pos"]).length
                        dn = (n.at(f)[0] - CB[f]["pos"]).length
                        focus[f] = (lerp(dn, dc, w), lerp(4.5, 4.0, w))
                    labels["captions"].append(dict(
                        f0=g0 + 6, f1=g2 + 3, f_strip=None, title=c.label, key=c.key, group=n.label,
                        lines=list(c.info.items()), index=act["index"], total=act["n_feat"],
                        sub=j + 1, parts=c.n_parts(), base=g0,
                        track=track(g0, g2 + 3, at(c))))
                    ts += D.T_SUB_FLY + D.T_SUB_HOLD + D.T_SUB_BACK
            sunk = keep_above(n, f0, ff, subtree=True)
            if sunk > 0.002:
                print(f"[animate] {n.key}: kept above the floor while on show (was {sunk * 1000:.0f} mm under)")
            to_floor(n, ff, F(act["t1"]), over=D.FLY_OVER == "feature")
            ev("release", f0, n)
            ev("whoosh", f1, n, f2)
            if act["strip"]:
                ev("explode", F(act["t_expl"]), n, n=len(act["off"]))
            for g0, g1, g2, g3, c in sub_cues:
                ev("sub", g0, c, g1)
                ev("sub_back", g2, c, g3)
            ev("drop", ff, n, F(act["t1"]))
            ev("land", F(act["t1"]), n, n=sum(1 for m in n.subtree() if m.core))
            for f in range(ff, F(act["t1"]) + 1):
                w = 1 - smooth((f - ff) / max(1, F(act["t1"]) - ff))
                key_w[f] = max(key_w[f], w)
                focus[f] = (lerp(CB[f]["r"], focus[ff][0], w), lerp(5.6, 4.5, w))
            removed += n.n_parts()
            labels["counter"].append([f1, removed])
            labels["captions"].append(dict(
                f0=f1 + 8 + int(D.CAPTION_LATE * (f2 - f1)), f1=(F(act["t_sub"]) - 2) if act["subs"] else ff + 4,
                f_strip=F(act["t_expl"]) if act["strip"] else None,
                title=n.label, key=n.key, group=n.group, lines=list(n.info.items()),
                index=act["index"], total=act["n_feat"], parts=n.n_parts(), base=f1,
                track=track(f1, ff + 4, at(n))))
        elif act["kind"] == "batch":
            tagged = sorted(act["roots"], key=lambda r: -unit_radius(r))
            if not D.TAG_VIS:
                tagged = tagged[:4]
            hov = []                                           # where the group's parts wait: not in each other
            for i, n in enumerate(act["roots"]):
                ti = t0 + i * act["stagger"]
                f0, f1 = F(ti), F(ti + D.T_LIFT)
                fw = F(ti + D.T_LIFT + D.T_BATCH_HOVER)                # waits here, clear of the car
                f2 = F(ti + D.T_LIFT + D.T_BATCH_HOVER + D.T_FLOOR)
                out = n.out if n.out is not None else Z
                lo, hi = bbox(n.all_pts())
                ext = abs(out.x) * (hi.x - lo.x) + abs(out.y) * (hi.y - lo.y) + abs(out.z) * (hi.z - lo.z)
                d0 = min(0.8, 0.20 + 0.30 * ext)
                lift = lift_point(n, out, d0)
                if fw > f1:
                    # where it waits it must touch nothing that is still on the car: try further
                    # out, then up and out, then straight up; a part that cannot get clear (a pipe
                    # along the frame) waits where it is and leaves in one go
                    rise = Z * 0.0
                    if D.BATCH_FAR_RISE and out.z > -0.2 and out.dot(CB[f0]["pos"] - n.c0) < 0:
                        rise = Z * min(D.BATCH_FAR_RISE, max(0.0, garage.H - 1.2 - (n.c0.z + hi.z)))
                    still = [m for r in order_all[order_all.index(n) + 1:] for m in r.subtree() if m.meshes]
                    cand = [lift_point(n, out, d0 * k) + rise for k in (1.0, 1.5, 2.2)]
                    if out.z > -0.2:
                        up = (out + Z).normalized()
                        cand += [n.c0 + up * (d0 * k) + rise for k in (1.0, 1.6, 2.4)]
                        cand += [n.c0 + Z * k for k in (0.45, 0.8, 1.2)]
                    def free(c):
                        return not any(all(c[i] + lo[i] < b[1][i] + 0.03 and b[0][i] - 0.03 < c[i] + hi[i]
                                           for i in range(3)) for b in hov)
                    lift = next((c for c in cand if free(c) and clear_at(n, c - n.c0, still)), None)
                    if lift is None:
                        waits.append(n.key)
                        f0, f1 = fw - (f1 - f0), fw                    # stays on the car meanwhile
                        lift = lift_point(n, out, d0)
                hov.append((lift + lo, lift + hi))
                n.set(f0, n.c0, QI)
                n.seg(f0, f1, lambda u, f, n=n, lift=lift: (n.c0.lerp(lift, smooth(u)), QI))
                if fw > f1:                                            # still drifting out while it waits
                    creep = Vector((out.x, out.y, max(0.0, out.z))) * 0.07
                    n.seg(f1, fw, lambda u, f, lift=lift, creep=creep: (lift + creep * ease_out(u), QI))
                keep_above(n, f0, fw, subtree=True)
                f1, f_lift = fw, f1
                to_floor(n, f1, f2, arc=D.T_BATCH_HOVER > 0)
                removed += n.n_parts()
                labels["counter"].append([f_lift, removed])
                ev("release_s", f0, n)
                ev("drop", f1, n, f2)
                f0 = F(ti)                                             # the tag comes up on time either way
                ev("land", f2, n, n=sum(1 for m in n.subtree() if m.core))
                if n in tagged:
                    fh = min(f2 + 34, n_frames)                # the tag stays on the part after it lands
                    if D.T_BATCH_HOVER > 0:                    # ... or names it while it waits, and lets it go
                        fh = f1 + 16
                    labels["tags"].append(dict(f0=f0 + 3, f1=fh, text=n.label, key=n.key, base=f0,
                                               slot=tagged.index(n), act=acts.index(act),
                                               track=track(f0, fh, at(n))))
        else:                                                   # stay
            n = act["roots"][0]
            f0, ff, f1 = F(t0), F(act["t_floor"]), F(act["t1"])
            n.set(ff, n.c0, QI)
            to_floor(n, ff, f1)
            ev("drop", ff, n, f1)
            ev("land", f1, n, n=sum(1 for m in n.subtree() if m.core))
            removed += n.n_parts()
            labels["counter"].append([ff, removed])
            labels["captions"].append(dict(
                f0=f0 + 20, f1=ff + 4, f_strip=None, title=n.label, key=n.key, group=n.group,
                lines=list(n.info.items()), index=act["index"], total=act["n_feat"], parts=n.n_parts(),
                base=f0 + 20, track=track(f0 + 20, ff + 4, at(n, 0.1))))
    if arcs:
        print("[animate] higher arc to the floor, to clear the car (sampled frames in contact, before->after):",
              ", ".join(arcs))
    if waits:
        print("[animate] no clear place to wait beside the car, leave in one go:", ", ".join(waits))
    # ---- finale: everything back together
    fr0 = F(t_re)
    span = D.T_REASSEMBLE - 1.5
    order = [r for a in acts for r in a["roots"]]
    for i, root in enumerate(reversed(order)):
        g0 = fr0 + int(span * FPS * i / max(1, len(order) - 1))
        g1 = g0 + int(1.35 * FPS)
        ev("return", g0, root, g1)
        for m in root.subtree():
            a_loc, a_rot = m.at(g0)
            b_loc = m.loc0
            hump = 0.6 if m is root else 0.0
            m.hold(g0)
            m.seg(g0, g1, lambda u, f, a_loc=a_loc, a_rot=a_rot, b_loc=b_loc, hump=hump: (
                a_loc.lerp(b_loc, smoother(u)) + Z * (hump * math.sin(math.pi * smoother(u))),
                a_rot.slerp(QI, smoother(u))))
        for m in root.subtree():
            keep_above(m, g0, g1)
    labels["titles"].append(dict(t0=t_done + D.T_FINALE_CLEAN, t1=t_re - 0.2, title=f"{total:,} PARTS",
                                 sub=f"{len(nodes)} ASSEMBLIES   ·   MODELLED ONE BY ONE", style="count"))
    labels["titles"].append(dict(t0=t_re + D.T_REASSEMBLE + 0.3, t1=t_re + D.T_REASSEMBLE + 0.3 + D.T_END_TITLE,
                                 title=D.TITLE, sub=D.SUBTITLE, style="end"))
    labels["counter"].append([fr0, removed])
    # parts that waited on the car are counted when they leave: put the list back in time order
    cs = labels["counter"]
    steps = sorted(((c[0], c[1] - (cs[i - 1][1] if i else 0)) for i, c in enumerate(cs)), key=lambda x: x[0])
    acc = 0
    labels["counter"] = []
    for f, dn in steps:
        acc += dn
        labels["counter"].append([f, acc])
    ev("topshot", F(t_done))
    ev("reassemble", fr0, f1=F(t_re + D.T_REASSEMBLE))
    ev("slam", F(t_re + D.T_REASSEMBLE) - 3)
    labels["stands"] = plan_stands(acts)
    if D.STYLE:
        labels["style"] = dict(D.STYLE)
    if "t0" in D.MUSIC:                                       # the plan music_loop.py stretches the track to
        M = D.MUSIC
        nb = int(round((t_re + D.T_REASSEMBLE - M["t0"]) / M["bar"]))
        tag = next(g for g in M["tags"] if (nb + g - M["hit_bar"] + M.get("start_bar", 0)) % 4 == 0)
        labels["music"] = dict(M, bars=nb, tag=tag)
    labels.update(fps=FPS, frames=n_frames, total=total, t_done=t_done, t_re=t_re, t_end=t_end,
                  t_slam=t_re + D.T_REASSEMBLE,
                  acts=[dict(kind=a["kind"], t0=a["t0"], t1=a["t1"], keys=[r.key for r in a["roots"]])
                        for a in acts])
    return cam, CB, focus, key_w, labels, n_frames


# ======================================================================================
# write keyframes
# ======================================================================================
def curve(idb, act, path, index, frames, values, hold=()):
    """Linear keys; keys on a frame listed in hold are constant (the value jumps on the next frame)."""
    fc = act.fcurve_ensure_for_datablock(idb, path, index=index)
    n = len(frames)
    fc.keyframe_points.add(n)
    co = [0.0] * (2 * n)
    co[0::2] = frames
    co[1::2] = values
    fc.keyframe_points.foreach_set("co", co)
    hold = set(hold)
    fc.keyframe_points.foreach_set("interpolation", [0 if f in hold else 1 for f in frames])
    fc.update()


def plan_stands(acts):
    """When the axle stands go under the chassis and when they leave (seconds), or None."""
    a = next((x for x in acts if D.STANDS_BEFORE in x["match"]), None)
    b = next((x for x in acts if x["kind"] == "stay"), None)
    if a is None or b is None:
        return None
    # they carry the bare frame through its caption and leave just before it goes down
    return dict(t_in=a["t0"] - 2.0, t_out=b["t_floor"] - 0.75)


def add_stands(scene, nodes, plan):
    """Four axle stands: parked in a row beside the car, they slide under the chassis rails
    (lowered), come up to carry the frame before the wheels leave, and go back when the bare
    chassis is set down."""
    if not plan or "chassis" not in nodes:
        return
    col = bpy.data.collections["Garage"]
    verts = [m.matrix_world @ v.co for m in nodes["chassis"].meshes for v in m.data.vertices]
    # a long straight rail has no vertex mid-span: then look up at its faces instead
    V, P = [], []
    for m in nodes["chassis"].meshes:
        k = len(V)
        V += [m.matrix_world @ v.co for v in m.data.vertices]
        P += [tuple(i + k for i in f.vertices) for f in m.data.polygons]
    under = BVHTree.FromPolygons(V, P)
    px0, py0, pdx = D.STANDS_PARK
    LOW = 0.265                                               # height with the post down
    for i, (x, y) in enumerate(D.STANDS_AT):
        near = [w.z for w in verts if abs(w.x - x) < 0.07 and abs(w.y - y) < 0.045]
        if not near:
            hit = under.ray_cast(Vector((x, y, 0.02)), Z, 1.5)
            near = [hit[0].z] if hit[0] is not None else []
        if not near:
            print("[animate] no chassis above the stand at", x, y)
            continue
        h = min(near) - 0.002
        base, post = garage.axle_stand(col, f"stand_{i}", h)
        park = Vector((px0 + pdx * i, py0, 0.0))
        way = [park, Vector((x, py0, 0.0)), Vector((x, y, 0.0))]
        t0 = plan["t_in"] + 0.07 * i
        t1 = plan["t_out"] + 0.05 * i
        fr, loc, pz = [], [], []

        def key(t, p, up):
            fr.append(F(t))
            loc.append(p)
            pz.append(up)

        def run(ta, pts, up):
            n = 16
            for k in range(n + 1):
                u = smoother(k / n)
                key(ta + 0.5 * k / n, pts[0].lerp(pts[1], u), up)

        key(0.0, park, 0.0)
        run(t0, (way[0], way[1]), 0.0)
        run(t0 + 0.55, (way[1], way[2]), 0.0)
        for k in range(1, 11):                                # the post comes up to the rail
            key(t0 + 1.10 + 0.35 * k / 10, way[2], smooth(k / 10))
        for k in range(0, 9):
            key(t1 + 0.25 * k / 8, way[2], 1 - smooth(k / 8))
        run(t1 + 0.30, (way[2], way[1]), 0.0)
        run(t1 + 0.85, (way[1], way[0]), 0.0)
        act = action_for(base, f"A_stand_{i}")
        for j in range(3):
            curve(base, act, "location", j, fr, [p[j] for p in loc])
        # out of sight until they are needed, and gone again before the top shot
        sf = [F(0.0), F(t0 - 0.32), F(t0 - 0.02), F(t1 + 1.42), F(t1 + 1.72)]
        for j in range(3):
            curve(base, act, "scale", j, sf, [0.0, 0.0, 1.0, 1.0, 0.0])
        act = action_for(post, f"A_stand_post_{i}")
        curve(post, act, "location", 2, fr, [(LOW - h) * (1 - u) for u in pz])


def action_for(idb, name):
    ad = idb.animation_data_create()
    act = bpy.data.actions.new(name)
    ad.action = act
    return act


def bake(nodes, scene, CB, focus, key_w, n_frames, hall=""):
    nk = 0
    for n in nodes.values():
        ob = n.ob
        ob.rotation_mode = "QUATERNION"
        if not n.frames:
            continue
        # drop keys that repeat their neighbours
        fr, ps = [], []
        for i, (f, p) in enumerate(zip(n.frames, n.poses)):
            if 0 < i < len(n.frames) - 1:
                a, b = n.poses[i - 1], n.poses[i + 1]
                if (a[0] - p[0]).length < 1e-7 and (b[0] - p[0]).length < 1e-7 \
                        and abs(a[1].dot(p[1])) > 1 - 1e-9 and abs(b[1].dot(p[1])) > 1 - 1e-9:
                    continue
            fr.append(f)
            ps.append(p)
        qs = []
        prev = None
        for _, q in ps:
            q = q.copy()
            if prev is not None and prev.dot(q) < 0:
                q.negate()
            qs.append(q)
            prev = q
        act = action_for(ob, "A_" + n.key)
        for i in range(3):
            curve(ob, act, "location", i, fr, [p[0][i] for p in ps])
        for i in range(4):
            curve(ob, act, "rotation_quaternion", i, fr, [q[i] for q in qs])
        nk += len(fr)
    print(f"[animate] {nk} keys on {len(nodes)} assemblies")
    # camera
    cd = bpy.data.cameras.new("Cam")
    cd.sensor_width = 36
    cd.clip_start, cd.clip_end = 0.05, 300
    cd.dof.use_dof = True
    cam = bpy.data.objects.new("Cam", cd)
    cam.rotation_mode = "QUATERNION"
    scene.collection.objects.link(cam)
    scene.camera = cam
    frames = list(range(1, n_frames + 1))
    act = action_for(cam, "A_cam")
    qs, prev = [], None
    for f in frames:
        q = CB[f]["fwd"].to_track_quat("-Z", "Y")
        if prev is not None and prev.dot(q) < 0:
            q.negate()
        qs.append(q)
        prev = q
    cuts = [f for f in frames[:-1] if (CB[f + 1]["pos"] - CB[f]["pos"]).length > 1.0
            or CB[f + 1]["fwd"].dot(CB[f]["fwd"]) < 0.985]
    print("[animate] camera cuts after frames", cuts)
    for i in range(3):
        curve(cam, act, "location", i, frames, [CB[f]["pos"][i] for f in frames], cuts)
    for i in range(4):
        curve(cam, act, "rotation_quaternion", i, frames, [q[i] for q in qs], cuts)
    act = action_for(cd, "A_camdata")
    curve(cd, act, "lens", 0, frames, [CB[f]["lens"] for f in frames], cuts)
    curve(cd, act, "dof.focus_distance", 0, frames, [focus[f][0] for f in frames], cuts)
    curve(cd, act, "dof.aperture_fstop", 0, frames, [focus[f][1] for f in frames], cuts)
    # a soft key light that travels with the camera and comes up when a part is on show
    show_w = 525.0 if hall == "default" else (getattr(D, "SCENE", None) or {}).get("show_w", 525.0)
    ld = bpy.data.lights.new("ShowKey", "AREA")
    ld.shape = "DISK"
    ld.size = 1.6
    ld.color = (1.0, 0.97, 0.92)
    lo = bpy.data.objects.new("ShowKey", ld)
    lo.parent = cam
    lo.location = (1.1, 1.25, -0.4)
    lo.rotation_euler = (math.radians(-17), math.radians(21), 0)
    lo.visible_camera = False
    scene.collection.objects.link(lo)
    act = action_for(ld, "A_showkey")
    curve(ld, act, "energy", 0, frames, [5.0 + (show_w - 5.0) * key_w[f] for f in frames])
    scene.frame_start, scene.frame_end = 1, n_frames
    scene.render.fps = FPS
    return cam


# ======================================================================================
def main():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    ap = argparse.ArgumentParser()
    ap.add_argument("--car", default="", help="read by director.py; not needed when the model was built with --car")
    ap.add_argument("--out", default=f"build/{D.CAR_NAME}_anim.blend")
    ap.add_argument("--labels", default="build/labels.json")
    ap.add_argument("--render", default="")
    ap.add_argument("--frames", default="")
    ap.add_argument("--stills", default="")
    ap.add_argument("--step", type=int, default=1)
    ap.add_argument("--res", default="1920x1080")
    ap.add_argument("--samples", type=int, default=64)
    ap.add_argument("--dir", default="renders/anim/test")
    ap.add_argument("--light", type=float, default=1.0)
    ap.add_argument("--exposure", type=float, default=-0.10)
    ap.add_argument("--look", default="AgX - High Contrast")
    ap.add_argument("--bloom", type=float, default=0.30)
    ap.add_argument("--nograde", action="store_true", help="the plain working look, no finishing")
    ap.add_argument("--hall", default="", help="default: ignore the car's SCENE and use the published look")
    ap.add_argument("--max-frames", type=int, default=0,
                    help="stop after rendering this many new frames (render_final.sh starts the next batch)")
    ap.add_argument("--fmt", default="", help="jpg: final frames as high-quality JPEG (a tenth of the disk space of PNG)")
    a = ap.parse_args(argv)
    p = lambda s: s if os.path.isabs(s) else os.path.join(ROOT, s)  # noqa: E731

    scene = bpy.context.scene
    nodes = load_nodes()
    acts = make_acts(nodes)
    layout(acts)
    cam, CB, focus, key_w, labels, n_frames = build_timeline(nodes, acts)
    print(f"[animate] {len(acts)} acts, {n_frames} frames = {n_frames / FPS / 60:.2f} min")
    for o in list(bpy.data.objects):
        if o.type in ("CAMERA", "LIGHT") or o.name == "floor":
            bpy.data.objects.remove(o)
    look = {} if a.hall == "default" else dict(getattr(D, "SCENE", None) or {})     # the car's own hall and finish, if it asks for one
    grade_kw = {k: look.pop(k) for k in ("saturation",) if k in look}
    if "look" in look:
        a.look = look.pop("look")
    if "exposure" in look:
        a.exposure = look.pop("exposure")
    top_w = look.pop("top_w", None)
    look.pop("show_w", None)
    garage.build(scene, light_scale=a.light, **look)
    w, h = (int(v) for v in a.res.split("x"))
    garage.setup_render(scene, (w, h), a.samples, FPS)
    if not a.nograde:
        garage.grade(scene, a.exposure, a.look, a.bloom, mblur=(a.render == "cycles"), **grade_kw)
    bake(nodes, scene, CB, focus, key_w, n_frames, a.hall)
    if look.get("strips"):
        garage.no_glare(scene, bpy.data.objects["ShowKey"])
    add_stands(scene, nodes, labels.get("stands"))
    # while the camera is above the ceiling (the top shot) the roof of the hall is not drawn,
    # and the tubes do not mirror in the floor between the parts
    free = [f for f in range(1, n_frames + 1) if CB[f]["free"] > 0.5]
    fa, fb = (free[0], free[-1] + 1) if free else (n_frames + 1, n_frames + 2)
    for ob in bpy.data.collections["Garage"].objects:
        kind = ob.name.split("_")[0]
        props = []
        if kind in ("ceiling", "beam", "fix", "tube", "sprinkler", "duct"):
            props.append("visible_camera")
        if kind in ("tube", "fix", "L"):
            props.append("visible_glossy")
        if props:
            act = action_for(ob, "A_vis_" + ob.name)
            for pr in props:
                fc = act.fcurve_ensure_for_datablock(ob, pr, index=0)
                fc.keyframe_points.add(3)
                fc.keyframe_points.foreach_set("co", [1, 1, fa, 0, fb, 1])
                fc.keyframe_points.foreach_set("interpolation", [0, 0, 0])
                fc.update()
    if top_w:                                                 # seen from above (between two cuts) the light is
        for ob in bpy.data.collections["Garage"].objects:     # spread evenly: not a hot spot on the white roof
            if ob.type == "LIGHT" and ob.name.startswith("L_"):
                e = ob.data.energy
                d = math.hypot(ob.location.x - garage.CX, ob.location.y - garage.CY)
                act = action_for(ob.data, "A_top_" + ob.name)
                fc = act.fcurve_ensure_for_datablock(ob.data, "energy", index=0)
                fc.keyframe_points.add(3)
                fc.keyframe_points.foreach_set("co", [1, e, fa, top_w[0 if d < 9.5 else 1 if d < 16 else 2], fb, e])
                fc.keyframe_points.foreach_set("interpolation", [0, 0, 0])
                fc.update()
    labels["res"] = [w, h]
    if D.TAG_VIS:
        old = None
        if a.render and os.path.exists(p(a.labels)):          # a render batch: the pass was made with the labels
            with open(p(a.labels)) as f:
                old = json.load(f)
            if old.get("frames") != n_frames or not old.get("tag_vis"):
                old = None
        if old:
            labels["tags"], labels["callouts"] = old["tags"], old["callouts"]
        else:
            tag_visibility(scene, nodes, CB, labels)
        labels["tag_vis"] = True
    with open(p(a.labels), "w") as f:
        json.dump(labels, f, ensure_ascii=False)
    if a.out:
        bpy.ops.wm.save_as_mainfile(filepath=p(a.out), compress=True)
        print("[animate] saved", p(a.out))
    if not a.render:
        return
    eng = a.render
    if eng == "workbench":
        scene.render.engine = "BLENDER_WORKBENCH"
        sh = scene.display.shading
        sh.light = "STUDIO"
        sh.color_type = "MATERIAL"
        sh.show_shadows = True
        sh.show_cavity = True
        scene.display.render_aa = "8"
    elif eng == "eevee":
        for e in ("BLENDER_EEVEE", "BLENDER_EEVEE_NEXT"):
            try:
                scene.render.engine = e
                break
            except TypeError:
                pass
        scene.eevee.taa_render_samples = 16
        try:                                    # the default shadow pool overflows in this hall: lights flicker
            scene.eevee.shadow_pool_size = "1024"
        except Exception as e:
            print("shadow pool:", e)
        # the draft engine has no bounce light: lift it so the animatic is not darker than the film
        scene.view_settings.exposure += 0.30
        bg = next(nd for nd in scene.world.node_tree.nodes if nd.type == "BACKGROUND")
        bg.inputs["Color"].default_value = (0.16, 0.17, 0.18, 1)
        bg.inputs["Strength"].default_value = 1.0
    out = p(a.dir)
    os.makedirs(out, exist_ok=True)
    jpg = eng != "cycles" or a.fmt == "jpg"
    scene.render.image_settings.file_format = "JPEG" if jpg else "PNG"
    scene.render.image_settings.quality = 97 if eng == "cycles" else 90
    ext = "jpg" if jpg else "png"
    if a.stills:
        todo = [int(v) for v in a.stills.split(",")]
    else:
        f0, f1 = (int(v) for v in a.frames.split(":")) if a.frames else (1, n_frames)
        todo = list(range(f0, f1 + 1, a.step))
    done = 0
    for f in todo:
        fp = os.path.join(out, f"f_{f:05d}.{ext}")
        if os.path.exists(fp):
            continue
        if a.max_frames and done >= a.max_frames:
            print("[animate] batch of", done, "frames done, more to do")
            return
        done += 1
        scene.frame_set(f)
        scene.render.filepath = fp
        bpy.ops.render.render(write_still=True)
    print("[animate] rendered", len(todo), "frames to", out)


main()
