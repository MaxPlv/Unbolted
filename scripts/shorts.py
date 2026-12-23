"""Vertical (9:16) Shorts of single moments of the tear-down.

    blender -b build/defender.blend --factory-startup -P scripts/shorts.py -- --short engine
            [--render eevee|cycles|workbench] [--res 1080x1920] [--samples 64] [--frames a:b]
            [--step n] [--stills f1,f2] [--dir renders/shorts/<name>]
            [--labels build/shorts/<name>.json] [--out build/shorts/<name>.blend] [--list]

The moments, the layout of the frame and the timing live in shorts_director.py. The scene graph,
the floor layout, the exploded views and the key-framing are the ones of animate.py (loaded
from its source, so the two cannot drift apart); only the camera, the place a part is shown
at and the cut are different. Captions are drawn afterwards by shorts_overlay.py.
"""
import sys
import os
import re
import json
import math
import types
import fnmatch
import argparse
import bisect

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)

import bpy  # noqa: E402
from mathutils import Vector, Quaternion  # noqa: E402
import garage  # noqa: E402
import director as D  # noqa: E402
import shorts_director as S  # noqa: E402


def load_animate():
    """animate.py runs main() on import, so take its source without that last call."""
    path = os.path.join(HERE, "animate.py")
    with open(path) as f:
        src = f.read()
    src, n = re.subn(r"\n(?:if __name__ == [\"']__main__[\"']:\n[ \t]+)?main\(\)\s*\Z", "\n", src)
    if n != 1:
        raise SystemExit("[shorts] animate.py no longer ends with main(); update load_animate()")
    mod = types.ModuleType("animate")
    mod.__file__ = path
    exec(compile(src, path, "exec"), mod.__dict__)
    return mod


A = load_animate()
FPS = D.FPS
Z = Vector((0, 0, 1))
QI = Quaternion()
# the next inner part leaves while the one before is halfway home
SUB_STEP = S.T_SUB_FLY + S.T_SUB_HOLD + 0.5 * S.T_SUB_BACK
F, smooth, smoother, back_out, lerp = A.F, A.smooth, A.smoother, A.back_out, A.lerp
ASPECT = S.W / S.H


# ======================================================================================
# camera: portrait frame, the 36 mm of the sensor run vertically
# ======================================================================================
class Cam:
    """Keyed states, smooth between keys, cut on double keys.
    pitch tilts the view up without moving the camera, which slides the subject down the frame."""
    KEYS = ("az", "el", "r", "lens", "tx", "ty", "tz", "pitch")

    def __init__(self):
        self.t, self.s = [], []

    def key(self, t, st):
        self.t.append(t)
        self.s.append({k: st[k] for k in self.KEYS})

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


def basis(st, sway=0.0):
    az, el = math.radians(st["az"] + sway), math.radians(st["el"])
    d = Vector((math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)))
    pos = Vector((st["tx"], st["ty"], st["tz"])) + d * st["r"]
    f0 = -d
    right = f0.cross(Z).normalized()
    fwd = (Quaternion(right, st["pitch"]) @ f0).normalized()
    return dict(pos=pos, fwd=fwd, right=right, up=right.cross(fwd), lens=st["lens"], r=st["r"])


def project(cb, p):
    v = p - cb["pos"]
    z = v.dot(cb["fwd"])
    if z < 0.05:
        return None
    tv = 18.0 / cb["lens"]
    return (0.5 + 0.5 * v.dot(cb["right"]) / (z * tv * ASPECT), 0.5 - 0.5 * v.dot(cb["up"]) / (z * tv))


def extent(cb, pts):
    pr = [q for q in (project(cb, p) for p in pts) if q is not None]
    return (max(q[0] for q in pr) - min(q[0] for q in pr), max(q[1] for q in pr) - min(q[1] for q in pr))


def corners(pts):
    lo, hi = A.bbox(pts)
    return [Vector((x, y, z)) for x in (lo.x, hi.x) for y in (lo.y, hi.y) for z in (lo.z, hi.z)], (lo + hi) / 2


def frame(pts, az, el, zone, lens=S.LENS, r_max=16.0, z_max=S.CAM_Z_MAX):
    """Camera state that puts the points into a zone of the frame.  z_max=None: no height limit."""
    box, c = corners(pts)
    st = dict(az=az, el=el, r=8.0, lens=lens, tx=c.x, ty=c.y, tz=c.z,
              pitch=math.atan((zone["y"] - 0.5) * 2 * 18.0 / lens))
    for _ in range(10):
        w, h = extent(basis(st), box)
        st["r"] = min(r_max, max(2.5, st["r"] * max(w / zone["w"], h / zone["h"])))
        # a far camera must not climb: parts on show have to fit between it and the ceiling
        if z_max is not None:
            st["el"] = min(el, math.degrees(math.asin(min(1.0, max(0.0, z_max - c.z) / st["r"]))))
    return st


def spot(cb, d, zone, dz=0.0):
    """Point d metres in front of the camera that sits at the centre of a zone (x: 0.5 if not given)."""
    tv = 2 * d * 18.0 / cb["lens"]
    return (cb["pos"] + cb["fwd"] * d + cb["up"] * ((0.5 - zone["y"]) * tv)
            + cb["right"] * ((zone.get("x", 0.5) - 0.5) * tv * ASPECT) + Z * dz)


def fit(pts, oc, q, cb, zone, d_lo=0.9):
    """Distance at which a unit (points around its origin, visual centre oc) fills a zone."""
    d = 3.0
    for _ in range(10):
        c = spot(cb, d, zone)
        w, h = extent(cb, [c + q @ (p - oc) for p in pts])
        d = max(d_lo, d * max(w / zone["w"], h / zone["h"]))
    return d


def exploded_pts(n, off, k=1.0):
    pts = list(n.core)
    for c in n.children:
        o = (c.c0 - n.c0) + off.get(c.key, Vector()) * k
        pts += [p + o for p in exploded_pts(c, off, k)]
    return pts


# ======================================================================================
# shared moves
# ======================================================================================
def put_on_floor(root):
    root.set(1, root.PF, root.QF)
    for m in root.subtree():
        if m is not root:
            m.set(1, *A.final_local(m))


def along(way, u):
    """Point at u (0..1) along a polyline, by length."""
    seg = [(a, b, (b - a).length) for a, b in zip(way, way[1:])]
    tot = sum(s[2] for s in seg) or 1.0
    x = u * tot
    for a, b, ln in seg:
        if x <= ln or b is way[-1]:
            return a.lerp(b, min(1.0, x / ln) if ln > 1e-9 else 1.0)
        x -= ln
    return way[-1].copy()


def anchor(c, at=None):
    """Where a name tag points on a piece, from its origin: the point of its own surface nearest
    the middle of its box, so the dot lands on metal and not in a window opening or in the gap
    between two hinges. With at (metres from the middle of its own parts), the vertex of its own
    meshes nearest that point: a tyre's box has no surface near its middle or its corners."""
    if at is not None:
        vs = [m.matrix_world @ v.co - c.c0 for m in c.meshes for v in m.data.vertices]
        lo, hi = A.bbox(vs)
        goal = (lo + hi) / 2 + Vector(at)
        return min(vs, key=lambda q: (q - goal).length_squared)
    pts = c.all_pts()
    lo, hi = A.bbox(pts)
    mid = (lo + hi) / 2
    return min(pts, key=lambda q: (q - mid).length_squared)          # all_pts are from its origin


def anc_keys(m, top):
    """Keys of m's ancestors below top."""
    out, a = [], m.parent
    while a is not None and a is not top:
        out.append(a.key)
        a = a.parent
    return out


def stay(m, f, wl, wr):
    """m's local pose at f that keeps it at world pose (wl, wr) whatever its parent does."""
    pl, pr = m.parent.world(f)
    pri = pr.inverted()
    return pri @ (wl - pl), pri @ wr


def fly_home(root, g0, g1):
    for m in root.subtree():
        al, ar = m.at(g0)
        bl = m.loc0
        hump = 0.6 if m is root else 0.0
        m.hold(g0)
        m.seg(g0, g1, lambda u, f, al=al, ar=ar, bl=bl, hump=hump: (
            al.lerp(bl, smoother(u)) + Z * (hump * math.sin(math.pi * smoother(u))),
            ar.slerp(QI, smoother(u))))


SIDE = re.compile(r",\s*(?:(?:front|rear)\s+)?(?:left|right)\s*$", re.I)
NUM = re.compile(r",\s*No\.\s*\d+\s*$", re.I)


def title_of(n, spec):
    """What a unit is called on screen: the spec's wording, else its label without "No. 1"."""
    return spec.get("titles", {}).get(n.key) or NUM.sub("", n.label).strip()


def tag_items(n, spec, k=4):
    """The biggest children of a unit, one per name (left/right twins share a tag); or the ones
    the spec names, when the biggest are hidden behind something from where the camera stands."""
    want = spec.get("tags", {}).get(n.key)
    if want:
        kids = {c.key: c for c in n.children}
        kids[n.key] = n                                    # the unit's own body (a wheel's rim) can be named too
        return [(kids[key], text) for key, text in want.items() if key in kids]
    seen, out = set(), []
    for c in sorted(n.children, key=lambda c: -A.unit_radius(c)):
        name = SIDE.sub("", c.label).strip()
        if name.lower() in seen:
            continue
        seen.add(name.lower())
        out.append((c, name))
        if len(out) == k:
            break
    return out


def facts(n, spec, title, skip=()):
    """Spec lines worth the screen: not what the title already says, not what was just shown."""
    want = spec.get("rows", {}).get(n.key)
    rows = [[k, v] for k, v in n.info.items()
            if str(v).lower() not in title.lower() and [k, v] not in list(skip)]
    if want:
        rows = [r for w in want for r in rows if r[0] == w]
    return rows


class Show:
    """Everything one short hands to the bake and to the overlay."""

    def __init__(self, name, cam, t_end, sway=0.0):
        self.n_frames = F(t_end)
        self.CB = [None] + [basis(cam.state((f - 1) / FPS),
                                  sway * math.sin(2 * math.pi * (f - 1) / FPS / t_end))
                            for f in range(1, self.n_frames + 2)]
        self.focus = [None] + [(cb["r"], 5.6) for cb in self.CB[1:]]
        self.key_w = [0.0] * (self.n_frames + 2)
        self.labels = dict(short=name, fps=FPS, frames=self.n_frames, res=[S.W, S.H], brand=S.BRAND,
                           car=D.TITLE, cta=S.CTA, caps=[], callouts=[], titles=[], sfx=[])

    def track(self, f0, f1, fn):
        return [project(self.CB[min(f, self.n_frames)], fn(f)) for f in range(f0, f1 + 1)]

    def ev(self, kind, f, node=None, f1=None, n=1):
        x = 0.5
        if node is not None:
            pr = project(self.CB[min(f, self.n_frames)], node.world(f)[0])
            if pr is not None:
                x = min(1.0, max(0.0, pr[0]))
        self.labels["sfx"].append(dict(kind=kind, f=f, f1=f1 if f1 is not None else f, x=round(x, 3), n=n,
                                       size=round(A.unit_radius(node), 3) if node is not None else 1.0))


def check_camera(sh, free_until=0):
    m = 0.5
    for f in range(max(1, free_until), sh.n_frames + 1):
        p = sh.CB[f]["pos"]
        if not (garage.X0 + m < p.x < garage.X1 - m and garage.Y0 + m < p.y < garage.Y1 - m
                and 0.3 < p.z < garage.H - 0.6):
            print(f"[shorts] WARNING: camera leaves the room at frame {f}: {tuple(round(v, 2) for v in p)}")
            return


# ======================================================================================
# a part comes out, is shown, goes back
# ======================================================================================
def resolve_overlaps(n, off, step=0.025, max_push=0.6, passes=60):
    """Pieces that still sit in each other once the unit is taken apart (valves in the head,
    a pulley in the timing cover) move further out along their own direction until their
    triangles are clear. The long video's spread is kept as the start; returns the new offsets."""
    from mathutils.bvhtree import BVHTree
    import numpy as np
    sub = [m for m in n.subtree()]
    anc = {m.key: [] for m in sub}
    for m in sub:
        p = m.parent
        while p is not None and p is not n.parent:
            anc[m.key].append(p.key)
            p = p.parent
    mesh = []                                                # (node, verts world at rest, polys)
    for m in sub:
        for ob in m.meshes:
            if not len(ob.data.polygons):
                continue
            mw = ob.matrix_world
            vs = np.array([tuple(mw @ v.co) for v in ob.data.vertices])
            mesh.append((m, vs, [tuple(pl.vertices) for pl in ob.data.polygons]))
    off = {k: v.copy() for k, v in off.items()}
    push = {m.key: 0.0 for m in sub}

    def cum(m):
        t = off.get(m.key, Vector())
        for k in anc[m.key]:
            t = t + off.get(k, Vector())
        return np.array(tuple(t))

    def direction(m):
        v = off.get(m.key)
        if v is not None and v.length > 1e-4:
            return v.normalized()
        return m.out if m.out is not None else Z

    moved_any = 0
    for _ in range(passes):
        shift = {m.key: cum(m) for m in sub}
        boxes = [(vs.min(0) + shift[m.key], vs.max(0) + shift[m.key]) for m, vs, _ in mesh]
        trees = {}
        bad = set()
        for i in range(len(mesh)):
            for j in range(i + 1, len(mesh)):
                a, b = mesh[i][0], mesh[j][0]
                if a is b or (boxes[i][0] > boxes[j][1]).any() or (boxes[j][0] > boxes[i][1]).any():
                    continue
                for k in (i, j):
                    if k not in trees:
                        m, vs, ps = mesh[k]
                        trees[k] = BVHTree.FromPolygons([Vector(v) for v in vs + shift[m.key]], ps)
                if trees[i].overlap(trees[j]):
                    # the piece that goes: a descendant leaves its ancestor, else the smaller one
                    if a.key in anc[b.key]:
                        go = b
                    elif b.key in anc[a.key]:
                        go = a
                    else:
                        go = a if A.unit_radius(a) < A.unit_radius(b) else b
                    if go is not n and push[go.key] < max_push:
                        bad.add(go.key)
        if not bad:
            break
        for key in bad:
            m = next(x for x in sub if x.key == key)
            off[key] = off.get(key, Vector()) + direction(m) * step
            push[key] += step
        moved_any += len(bad)
    far = {k: round(v, 2) for k, v in push.items() if v > 0}
    if far:
        print(f"[shorts] {n.key}: pieces moved further out so they do not sit in each other: {far}")
    return off


def show_setup(n, cb, strip, spread=None, zone=None):
    """How a unit is presented to a camera: rotation, distances whole and apart, offsets.
    spread: {child key: factor} on the long video's offsets, for pieces that would hide behind
    the unit or hang into the car below it from where the camera stands."""
    pts = n.all_pts()
    lo, hi = A.bbox(pts)
    oc = (lo + hi) / 2
    q_show = A.show_rotation(n, -cb["fwd"])
    d_max = cb["r"] - S.CLEAR
    z_part, z_expl = dict(S.PART, **(zone or {})), dict(S.PART_EXPL, **(zone or {}))
    d0 = min(d_max, fit(pts, oc, q_show, cb, z_part))
    d1, off = d0, {}
    if strip:
        off = A.explode_offsets(n)
        for key, fac in (spread or {}).items():      # a factor, or metres added (unit's own axes)
            if key in off:
                off[key] = off[key] * fac if isinstance(fac, (int, float)) else off[key] + Vector(fac)
        k = 1.0
        for _ in range(12):
            d1 = fit(exploded_pts(n, off, k), oc, q_show, cb, z_expl)
            if d1 <= d_max or k <= 0.15:
                break
            k *= 0.88
        off = {key: v * k for key, v in off.items()}
        off = resolve_overlaps(n, off)
        d1 = max(d0, min(fit(exploded_pts(n, off), oc, q_show, cb, z_expl), d_max))
        if k < 0.999:
            print(f"[shorts] note: {n.key} taken apart at {k:.2f} of the long video's spread to fit the frame")
    # keep it clear of floor and ceiling
    zs = [(q_show @ (q - oc)).z for q in (exploded_pts(n, off) if strip else pts)]
    s_mid = spot(cb, d1, z_part)
    dz = max(0.0, 0.15 - (s_mid.z + min(zs))) - max(0.0, s_mid.z + max(zs) - (garage.H - 0.45))
    return dict(pts=pts, lo=lo, hi=hi, oc=oc, q_show=q_show, d0=d0, d1=d1, off=off, dz=dz, zone=z_part)


def build_part(name, spec, nodes, acts):
    tops = {n.key: n for n in nodes.values() if n.parent is None}
    miss = [k for k in spec["parts"] if k not in tops]
    if miss:
        raise SystemExit(f"[shorts] {name}: no top-level assembly {miss}")
    parts = [tops[k] for k in spec["parts"]]
    order = [r for a in acts for r in a["roots"]]
    first = min(order.index(p) for p in parts)
    gone = [] if spec.get("whole") else [r for r in order[:first] if r not in parts]
    for r in gone:
        put_on_floor(r)
    car_pts = [p + r.c0 for r in tops.values() if r not in gone for p in r.all_pts()]
    az, el = spec["cam"]["az"], spec["cam"]["el"]
    st = spec.get("strip", True)                             # one for all, or {unit key: bool}
    strips = {n.key: (st.get(n.key, True) if isinstance(st, dict) else st) and bool(n.children) for n in parts}
    while True:                       # a big part needs a low camera to fit under the ceiling
        K0 = frame(car_pts, az, el, S.CAR_OPEN)
        K1 = frame(car_pts, az, el, S.CAR_SHOW)
        zs = spec.get("zone") or {}                          # one zone for all, or {unit key: zone}
        zone_of = (lambda k: zs.get(k)) if any(isinstance(v, dict) for v in zs.values()) else (lambda k: zs)
        setup = {n.key: show_setup(n, basis(K1), strips[n.key], spec.get("spread"), zone_of(n.key))
                 for n in parts}
        if min(su["dz"] for su in setup.values()) > -0.15 or el <= 0.5:
            break
        el = max(0.5, el - 1.0)
    if el != spec["cam"]["el"]:
        print(f"[shorts] {name}: camera lowered to el={el:.1f} so the parts clear the ceiling")

    # ---- plan the times
    t = S.T_PRE
    plan = []
    for i, n in enumerate(parts):
        p = dict(n=n, t0=t, last=i == len(parts) - 1)
        p["strip"] = strips[n.key]
        subs = []
        if p["strip"]:
            desc = [m for m in n.subtree() if m is not n]
            for pat in spec.get("sub", []):
                subs += [m for m in desc if fnmatch.fnmatchcase(m.key, pat) and m not in subs]
        p["subs"] = subs
        p["pull"] = [Vector(v) for v in spec.get("pull", {}).get(n.key, [])]
        t_pull = p["t_pull"] = spec.get("t_pull", S.T_PULL) if p["pull"] else 0.0
        p["t_lift"] = t + t_pull + S.T_LIFT
        p["t_arr"] = p["t_lift"] + S.T_FLY
        if p["strip"]:
            p["t_expl"] = p["t_arr"] + S.T_HOLD
            p["t_sub"] = p["t_expl"] + S.T_EXPLODE + S.T_HOLD_EXPL
            p["t_show"] = p["t_sub"] + max(0, len(subs) - 1) * SUB_STEP + (
                (S.T_SUB_FLY + S.T_SUB_HOLD + S.T_SUB_BACK) if subs else 0.0)
        else:
            p["t_show"] = p["t_arr"] + S.T_HOLD_SOLO
        p["t_leave"] = p["t_show"] + (S.T_IMPLODE if p["strip"] else 0.0)
        p["t1"] = p["t_leave"] + S.T_HOME_FLY + S.T_HOME_SEAT + t_pull
        t = p["t1"] if p["last"] else p["t_leave"] + S.T_NEXT      # the next one lifts as this one goes home
        plan.append(p)
    last = plan[-1]
    # a unit named in "seat_last" waits at the end of its way out until the last one is home, then slides in
    # (an R380 whose mainshaft goes into the transfer box: the transfer box cannot come down onto it)
    t_done = last["t1"]
    for p in plan:
        if p["n"].key in spec.get("seat_last", []) and p is not last:
            p["t_seat"] = t_done
            t_done += p["t_pull"]
    t_end = t_done + S.T_POST

    cam = Cam()
    cam.key(0.0, K0)
    cam.key(plan[0]["t0"], K0)
    cam.key(plan[0]["t_arr"], K1)
    cam.key(last["t_leave"], K1)
    cam.key(t_done, K0)
    cam.key(t_end, K0)
    sh = Show(name, cam, t_end, sway=S.DRIFT_AZ)
    CB, L = sh.CB, sh.labels
    check_camera(sh)
    L["parts_total"] = sum(n.n_parts() for n in tops.values())
    L["f_back"] = F(last["t_show"])                   # from here the pointer to the long video is up
    L["f_start"] = 1

    # ---- animate
    for p in plan:
        n = p["n"]
        f0, f1, f2 = F(p["t0"]), F(p["t_lift"]), F(p["t_arr"])
        fs, fl = F(p["t_show"]), F(p["t_leave"])
        out = Vector(spec["out"][n.key]).normalized() if n.key in spec.get("out", {}) else (
            n.out if n.out is not None else Z)                # a Short can lift what the film lowers
        su = setup[n.key]
        pts, lo, hi, oc, q_show = su["pts"], su["lo"], su["hi"], su["oc"], su["q_show"]
        zp = su["zone"]
        d0, d1, off, dz = su["d0"], su["d1"], su["off"], su["dz"]
        ext = abs(out.x) * (hi.x - lo.x) + abs(out.y) * (hi.y - lo.y) + abs(out.z) * (hi.z - lo.z)
        way = [n.c0] + [n.c0 + v for v in p["pull"]]         # out of its housing first, then up
        mid = way[-1]
        dist = min(0.9, 0.22 + 0.35 * ext)
        if out.z < -1e-3:                                    # one that leaves downwards stops just above the floor
            low = min(mid.z + q.z for q in n.all_pts())
            dist = min(dist, max(0.0, (low - 0.03) / -out.z))
        lift = mid + out * dist
        fm = F(p["t0"] + p["t_pull"])
        if abs(dz) > 0.25:
            print(f"[shorts] note: {n.key} sits {dz:+.2f} m off its zone to clear floor/ceiling")
        fe0 = F(p["t_expl"]) if p["strip"] else None

        fg = F(p["t_sub"]) if p["subs"] else fs              # comes closer until the inner parts fly

        def d_at(f, p=p, d0=d0, d1=d1, fe0=fe0, fs=fs, f2=f2, fg=fg):
            g = 1 - S.GROW * smoother((f - f2) / max(1, fg - f2)) * (1 - smoother((f - fs) / (S.T_IMPLODE * FPS)))
            if not p["strip"]:
                return d0 * g
            d = lerp(d0, d1, smoother((f - fe0) / (S.T_EXPLODE * FPS)))
            return lerp(d, d0, smoother((f - fs) / (S.T_IMPLODE * FPS))) * g

        def pose(f, q_show=q_show, f2=f2, fl=fl, d_at=d_at, dz=dz, oc=oc, zp=zp):
            q = Quaternion(Z, math.radians(-S.TURN + 2 * S.TURN * (f - f2) / max(1, fl - f2))) @ q_show
            return spot(CB[f], d_at(f), zp, dz) - q @ oc, q

        n.set(f0, n.c0, QI)
        if fm > f0:
            n.seg(f0, fm, lambda u, f, way=way: (along(way, smooth(u)), QI))
        n.seg(fm, f1, lambda u, f: (mid.lerp(lift, smooth(u)), QI))
        n.seg(f1, f2, lambda u, f: (
            lift.lerp(pose(f)[0], smoother(u)) + Z * (0.18 * math.sin(math.pi * smoother(u))),
            QI.slerp(pose(f)[1], smoother(u))))
        n.seg(f2, fl, lambda u, f: pose(f))
        sh.ev("release", f0, n)
        sh.ev("whoosh", f1, n, f2)

        cb = CB[f2]
        if p["strip"]:
            fe1 = F(p["t_expl"] + S.T_EXPLODE)
            twist = {k: Quaternion(Vector(ax), math.radians(deg)) for k, (ax, deg) in spec.get("twist", {}).items()}
            for m in n.subtree():
                if m.key in off:
                    m.set(fe0, m.loc0, QI)
                    m.seg(fe0, fe1, lambda u, f, m=m, o=off[m.key], qt=twist.get(m.key, QI): (
                        m.loc0 + o * back_out(u), QI.slerp(qt, smooth(min(1.0, u * 1.25)))))
            sh.ev("explode", fe0, n, n=len(off))
            if p is plan[0] and spec.get("start", "burst") == "burst":
                L["f_start"] = max(1, fe0 - 4)               # the loop opens as it comes apart
            fc1 = F(p["t_sub"]) - 3 if p["subs"] else fs
            L["callouts"].append(dict(f0=fe0 + 6, f1=fc1, base=fe0, items=[
                dict(text=name, key=c.key, track=sh.track(fe0, fc1 + 10, lambda f, c=c, at=anchor(c, spec.get("tag_at", {}).get(c.key)): (
                    lambda wl, wr: wl + wr @ at)(*c.world(f))))
                for c, name in tag_items(n, spec)]))
            title = title_of(n, spec)
            shown = facts(n, spec, title)[:1]
            sub_caps = []
            Rx = max((q - oc).length for q in exploded_pts(n, off))
            ts = p["t_sub"]
            focus_acc = {}
            for c in p["subs"]:
                g0, g1 = F(ts), F(ts + S.T_SUB_FLY)
                g2 = F(ts + S.T_SUB_FLY + S.T_SUB_HOLD)
                g3 = F(ts + S.T_SUB_FLY + S.T_SUB_HOLD + S.T_SUB_BACK)
                a_loc, a_rot = c.at(g0)
                cpts = c.all_pts()
                clo, chi = A.bbox(cpts)
                coc = (clo + chi) / 2
                Rc = max((q - coc).length for q in cpts)
                qc = A.show_rotation(c, -CB[g1]["fwd"])
                dsub = min(max(1.0, d1 * (1 - S.GROW) - 0.6 * Rx - Rc), fit(cpts, coc, qc, CB[g1], S.SUB))
                ext_c = [qc @ (q - coc) for q in cpts]           # its long axis, as it is presented
                span_c = [max(v[i] for v in ext_c) - min(v[i] for v in ext_c) for i in range(3)]
                ax = Vector([1.0 if i == span_c.index(max(span_c)) else 0.0 for i in range(3)])
                sp = spot(CB[g1], dsub, S.SUB)
                dzs = max(0.0, Rc + 0.1 - sp.z)

                def tgt(f, c=c, dsub=dsub, dzs=dzs, qc=qc, g1=g1, g2=g2, coc=coc, ax=ax):
                    u = (f - g1) / max(1, g2 - g1)
                    wq = (Quaternion(Z, math.radians(-S.SUB_TURN + 2 * S.SUB_TURN * u))
                          @ Quaternion(ax, math.radians(-S.SUB_ROLL + 2 * S.SUB_ROLL * u)) @ qc)
                    wp = spot(CB[f], dsub, S.SUB, dzs) - wq @ coc
                    pl, pr = c.parent.world(f)
                    pri = pr.inverted()
                    return pri @ (wp - pl), pri @ wq

                c.hold(g0)
                c.seg(g0, g1, lambda u, f, a_loc=a_loc, a_rot=a_rot, tgt=tgt: (
                    a_loc.lerp(tgt(f)[0], smoother(u)), a_rot.slerp(tgt(f)[1], smoother(u))))
                c.seg(g1, g2, lambda u, f, tgt=tgt: tgt(f))
                c.seg(g2, g3, lambda u, f, a_loc=a_loc, a_rot=a_rot, tgt=tgt: (
                    tgt(f)[0].lerp(a_loc, smoother(u)), tgt(f)[1].slerp(a_rot, smoother(u))))
                for f in range(g0, g3 + 1):
                    w = smooth((f - g0) / max(1, g1 - g0)) * (1 - smooth((f - g2) / max(1, g3 - g2)))
                    dc = (c.world(f)[0] - CB[f]["pos"]).length
                    acc = focus_acc.setdefault(f, [0.0, 0.0])
                    acc[0] += w
                    acc[1] += w * dc
                # it comes forward whole: its own pieces close up as it flies and open again on the
                # way back; pieces the spec leaves behind (pipes that end in the air without the
                # engine) stay where they are in the pile
                leave = set(spec.get("sub_leave", {}).get(c.key, []))
                for m in c.subtree():
                    if m is c or m.key not in off or any(k in leave for k in anc_keys(m, c)):
                        continue
                    if m.key in leave:
                        wl, wr = m.world(g0)
                        m.hold(g0)
                        m.seg(g0, g3, lambda u, f, m=m, wl=wl, wr=wr: stay(m, f, wl, wr))
                        continue
                    al, ar = m.at(g0)
                    m.hold(g0)
                    m.seg(g0, g1, lambda u, f, m=m, al=al, ar=ar: (al.lerp(m.loc0, smoother(u)), ar.slerp(QI, smoother(u))))
                    m.seg(g1, g2, lambda u, f, m=m: (m.loc0, QI))
                    m.seg(g2, g3, lambda u, f, m=m, al=al, ar=ar: (m.loc0.lerp(al, smoother(u)), QI.slerp(ar, smoother(u))))
                sh.ev("sub", g0, c, g1)
                sh.ev("sub_back", g2, c, g3)
                rows = facts(c, spec, c.label, skip=shown)[:1]
                if not rows and c.n_parts() > 1:
                    rows = [["Parts", str(c.n_parts())]]
                shown = shown + rows
                sub_caps.append(dict(f0=g0 + 5, f1=g2 + 2, f_rows=g2 + 2, title=title_of(c, spec), kicker=title,
                                     key=c.key, rows=rows, level=1))
                ts += SUB_STEP
            for f, (wsum, wdc) in focus_acc.items():
                if wsum > 1e-6:
                    wv = min(1.0, wsum)
                    dn = (n.at(f)[0] - CB[f]["pos"]).length
                    sh.focus[f] = (lerp(dn, wdc / wsum, wv), lerp(4.0, 3.4, wv))
            for a, b in zip(sub_caps, sub_caps[1:]):         # one fades into the next as it leaves
                a["f1"] = b["f0"]
            if sub_caps and p["last"]:                       # and the last one into the button
                L["f_back"] = min(L["f_back"], sub_caps[-1]["f1"])
            L["caps"] += sub_caps

        fx = F(p["t1"])
        if p["strip"]:                                       # back together, still on show
            for m in n.subtree():
                if m.key in off:
                    a, ar = m.at(fs)
                    m.hold(fs)
                    m.seg(fs, fl, lambda u, f, m=m, a=a, ar=ar: (a.lerp(m.loc0, smoother(u)), ar.slerp(QI, smoother(u))))
            sh.ev("sub_back", fs, n, fl)
        h1 = F(p["t_leave"] + S.T_HOME_FLY)                  # and home the way it came out
        a_loc, a_rot = n.at(fl)
        n.seg(fl, h1, lambda u, f, a_loc=a_loc, a_rot=a_rot, lift=lift: (
            a_loc.lerp(lift, smoother(u)) + Z * (0.15 * math.sin(math.pi * smoother(u))), a_rot.slerp(QI, smoother(u))))
        hm = fx - (fm - f0)
        n.seg(h1, hm, lambda u, f, mid=mid, lift=lift: (lift.lerp(mid, smooth(u)), QI))
        if "t_seat" in p:
            n.set(hm, mid, QI)
            fx = F(p["t_seat"]) + (fx - hm)
            hm = F(p["t_seat"])
            n.set(hm, mid, QI)
        if fx > hm:
            n.seg(hm, fx, lambda u, f, way=way: (along(way, 1 - smooth(u)), QI))
        sh.ev("return", fl, n, fx)
        for key, piv, axis, deg in spec.get("swing", {}).get(n.key, []):
            # parts that hang on the unit (an axle's radius arms) swing down on their pivots out of its way
            m = nodes[key]
            assert m.parent is None, key
            piv, axis = Vector(piv), Vector(axis).normalized()
            fa, fb = f0 + round(0.3 * (fm - f0)), fx - round(0.3 * (fx - hm))

            def swung(u, f, m=m, piv=piv, axis=axis, deg=deg):
                r = Quaternion(axis, math.radians(deg) * u)
                return piv + r @ (m.c0 - piv), r
            m.set(f0, m.c0, QI)
            m.seg(f0, fa, lambda u, f, s=swung: s(smooth(u), f))
            m.hold(fb)
            m.seg(fb, fx, lambda u, f, s=swung: s(1 - smooth(u), f))
        f_out = h1
        for f in range(f1, f_out + 1):
            w = smooth((f - f1) / max(1, f2 - f1)) * (1 - smooth((f - fl) / max(1, f_out - fl)))
            sh.key_w[f] = max(sh.key_w[f], w)
            if p["subs"] and F(p["t_sub"]) <= f <= fs:
                continue
            d = (n.at(f)[0] - CB[f]["pos"]).length
            sh.focus[f] = (lerp(CB[f]["r"], d, w), lerp(5.6, 4.0, w))
        title = title_of(n, spec)
        rows = facts(n, spec, title)
        if n.n_parts() > 1 and n.key not in spec.get("rows", {}):   # the part count, second
            rows.insert(1, ["Parts", str(n.n_parts())])
        # the unit's own caption gives way to the inner parts' for good: it must not come back
        # between them, half seen, for a few frames at every handover
        fc = F(p["t_sub"]) + 5 if p["subs"] else fs - 2
        L["caps"].append(dict(f0=f1 + 6, f1=fc, title=title, kicker=n.group, key=n.key, rows=rows, level=0,
                              f_rows0=f2 - 4, f_rows=fc))
    if isinstance(spec.get("start"), int):                     # a frame picked by eye from the render
        L["f_start"] = spec["start"]
    return sh


# ======================================================================================
# everything on the floor flies back into one car
# ======================================================================================
def build_finale(name, spec, nodes, acts):
    order = [r for a in acts for r in a["roots"]]
    for r in order:
        put_on_floor(r)
    floor_pts = [m.PF for r in order for m in r.subtree() if m.core]
    car_pts = [p + r.c0 for r in order for p in r.all_pts()]
    az, el = spec["cam"]["az"], spec["cam"]["el"]
    TOP = frame(floor_pts, 0.0, 76.0, S.FIN_TOP, lens=30, r_max=60.0, z_max=None)   # from above the roof
    HERO = frame(car_pts, az, el, S.CAR_END)
    t_cut = S.T_FIN_TOP
    t_re = t_cut + S.T_FIN_RE
    t_end = t_re + S.T_FIN_HOLD
    cam = Cam()
    cam.key(0.0, dict(TOP, r=TOP["r"] * 1.025))
    cam.key(t_cut, TOP)
    if spec.get("loop"):        # shorts_loop.py plays it forward and back: a moving camera would rock
        cam.key(t_cut, dict(HERO, az=az + spec["loop"].get("daz", 0.0), r=HERO["r"] * spec["loop"].get("zoom", 1.0)))
    else:
        cam.key(t_cut, dict(HERO, az=az - 24, r=HERO["r"] * 1.12))
        cam.key(t_re, HERO)
        cam.key(t_end, dict(HERO, az=az + 6, r=HERO["r"] * 0.97))
    sh = Show(name, cam, t_end)
    L = sh.labels
    check_camera(sh, free_until=F(t_cut))
    total = sum(r.n_parts() for r in order)
    L["parts_total"] = total
    L["f_cut"] = F(t_cut)
    L["f_start"] = 1
    fr0 = F(t_cut)
    span = S.T_FIN_RE - 1.35
    rev = list(reversed(order))
    for i, root in enumerate(rev):
        g0 = fr0 + int(span * FPS * i / max(1, len(rev) - 1))
        g1 = g0 + int(1.2 * FPS)
        fly_home(root, g0, g1)
        sh.ev("return", g0, root, g1)
    for f in range(fr0, sh.n_frames + 1):
        sh.focus[f] = (sh.CB[f]["r"], 5.6)
    for f in range(1, fr0):
        sh.focus[f] = (sh.CB[f]["r"], 16.0)
    # the hook is up from the first frame (t0 < 0: no fade-in) and stays over the start of the flight
    L["titles"].append(dict(t0=-0.5, t1=t_cut + 1.4, title=f"{total:,} PARTS", sub="ONE " + D.TITLE, style="count"))
    L["titles"].append(dict(t0=t_re - 0.9, t1=t_end, title=D.TITLE, sub=S.CTA.upper(), style="end"))
    sh.ev("topshot", 1)
    sh.ev("reassemble", fr0, f1=F(t_re))
    sh.ev("slam", F(t_re) - 3)
    return sh


# ======================================================================================
def main():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    ap = argparse.ArgumentParser()
    ap.add_argument("--short", default="")
    ap.add_argument("--list", action="store_true")
    ap.add_argument("--out", default="")
    ap.add_argument("--labels", default="")
    ap.add_argument("--render", default="")
    ap.add_argument("--frames", default="")
    ap.add_argument("--stills", default="")
    ap.add_argument("--step", type=int, default=1)
    ap.add_argument("--res", default=f"{S.W}x{S.H}")
    ap.add_argument("--samples", type=int, default=64)
    ap.add_argument("--dir", default="")
    ap.add_argument("--light", type=float, default=1.0)
    ap.add_argument("--nograde", action="store_true", help="the plain working look, not the film's finish")
    a = ap.parse_args(argv)
    if a.list or a.short not in S.SHORTS:
        print("[shorts] available:", ", ".join(S.SHORTS))
        return
    p = lambda s: s if os.path.isabs(s) else os.path.join(ROOT, s)  # noqa: E731
    name, spec = a.short, S.SHORTS[a.short]
    w, h = (int(v) for v in a.res.split("x"))
    if abs(w / h - ASPECT) > 0.002:
        raise SystemExit(f"[shorts] --res must be {S.W}:{S.H}")

    scene = bpy.context.scene
    nodes = A.load_nodes()
    acts = A.make_acts(nodes)
    A.layout(acts)
    finale = spec.get("kind") == "finale"
    sh = (build_finale if finale else build_part)(name, spec, nodes, acts)
    print(f"[shorts] {name}: {sh.n_frames} frames = {sh.n_frames / FPS:.1f} s")
    for o in list(bpy.data.objects):
        if o.type in ("CAMERA", "LIGHT") or o.name == "floor":
            bpy.data.objects.remove(o)
    garage.build(scene, light_scale=a.light)
    garage.setup_render(scene, (w, h), a.samples, FPS)
    if not a.nograde:                              # the same finish as the long video: a Short is its trailer
        garage.grade(scene, mblur=(a.render == "cycles"))
    A.bake(nodes, scene, sh.CB, sh.focus, sh.key_w, sh.n_frames)
    if finale:                                     # the top shot looks down through the ceiling
        for ob in bpy.data.collections["Garage"].objects:
            kind = ob.name.split("_")[0]
            props = ["visible_camera"] if kind in ("ceiling", "beam", "fix", "tube", "sprinkler", "duct") else []
            if kind in ("tube", "fix", "L"):       # and the tubes do not mirror in the floor between the parts
                props.append("visible_glossy")
            if not props:
                continue
            act = A.action_for(ob, "A_vis_" + ob.name)
            for pr in props:
                fc = act.fcurve_ensure_for_datablock(ob, pr, index=0)
                fc.keyframe_points.add(2)
                fc.keyframe_points.foreach_set("co", [1, 0, sh.labels["f_cut"], 1])
                fc.keyframe_points.foreach_set("interpolation", [0, 0])
                fc.update()
    lab = p(a.labels or f"build/shorts/{name}.json")
    os.makedirs(os.path.dirname(lab), exist_ok=True)
    with open(lab, "w") as f:
        json.dump(sh.labels, f, ensure_ascii=False)
    print("[shorts] labels", lab)
    if a.out:
        os.makedirs(os.path.dirname(p(a.out)), exist_ok=True)
        bpy.ops.wm.save_as_mainfile(filepath=p(a.out), compress=True)
    if not a.render:
        return
    eng = a.render
    if eng == "workbench":
        scene.render.engine = "BLENDER_WORKBENCH"
        d = scene.display.shading
        d.light, d.color_type, d.show_shadows, d.show_cavity = "STUDIO", "MATERIAL", True, True
        scene.display.render_aa = "8"
    elif eng == "eevee":
        for e in ("BLENDER_EEVEE", "BLENDER_EEVEE_NEXT"):
            try:
                scene.render.engine = e
                break
            except TypeError:
                pass
        scene.eevee.taa_render_samples = 32
        try:                                       # the default pool overflows in this garage and
            scene.eevee.shadow_pool_size = "1024"  # shadows drop out frame by frame: flicker
        except Exception:
            pass
    out = p(a.dir or f"renders/shorts/{name}")
    os.makedirs(out, exist_ok=True)
    scene.render.image_settings.file_format = "JPEG" if eng != "cycles" else "PNG"
    scene.render.image_settings.quality = 90
    ext = "jpg" if eng != "cycles" else "png"
    if a.stills:
        todo = [int(v) for v in a.stills.split(",")]
    else:
        f0, f1 = (int(v) for v in a.frames.split(":")) if a.frames else (1, sh.n_frames)
        todo = list(range(f0, f1 + 1, a.step))
    for f in todo:
        fp = os.path.join(out, f"f_{f:05d}.{ext}")
        if os.path.exists(fp):
            continue
        scene.frame_set(f)
        scene.render.filepath = fp
        bpy.ops.render.render(write_still=True)
    print("[shorts] rendered", len(todo), "frames to", out)


main()
