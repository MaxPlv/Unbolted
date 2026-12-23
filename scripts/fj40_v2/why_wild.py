"""Five question Shorts of the Land Cruiser FJ40 played partly outdoors (22-26 December 2026): thumb, sideways, clip, river, sand.

Same stage as fj40/why.py (s.t(line, "word") is the clock); nature.py makes the places. The places are for the hook and the
consequence, the dark hall for the x-ray explanations. No "see the full teardown" at the end: the last shot leads back to the first.
"""
import math
import numpy as np
import bpy
import bmesh
from mathutils import Vector, Matrix, Quaternion
import nature
from defender.why import s_track, ease
from .why import (AMBER, CYAN, RED, ICE, X_AX, Y_AX, Z_AX, R_W, WHEELS, BODY, CABIN, UNDER_BONNET, on_frame, curved, brighten, wheels_roll)

HARDTOP = ["body_roof", "body_hardtop_L", "body_hardtop_R", "body_rear_door_L", "body_rear_door_R"]
DOORS = ["body_door_L", "body_door_R"]
GREEN = (0.05, 0.80, 0.16)


# ---- steering ----------------------------------------------------------------------------------------
SW_C, SW_N = Vector((1.3353, -0.3602, 1.3019)), Vector((0.8367, 0.0382, 0.5463)).normalized()      # centre and axis, towards the driver
SW_R = 0.213                                                 # centre line of the rim
SW_T = Vector((0, 1, 0)) - SW_N * SW_N.y                     # 3 o'clock as the driver sees it
SW_T.normalize()
SW_U = SW_N.cross(SW_T)                                      # 12 o'clock
LINKS = ["int_steering_wheel", "ax_steering_shaft", "ax_steering_box", "ax_drag_link", "ax_centre_arm", "ax_relay_rod", "ax_track_rod",
         "ax_steering_damper"]
KNUCKLES = ["ax_knuckle_FL", "ax_knuckle_FR"]


def steer(s, phi, sw, skip=()):
    """phi(t): degrees of the front wheels, + = to the left; sw(t): degrees of the steering wheel, + = to the left. The rods follow."""
    r = lambda t: math.radians(phi(t))  # noqa: E731
    for c, y in (("FL", -0.58), ("FR", 0.58)):
        for k in ("wheel_" + c, "ax_knuckle_" + c, "ax_spindle_" + c, "ax_hub_" + c, "ax_caliper_" + c, "ax_freewheel_" + c):
            if k in s.nodes:
                s.spin(k, (0, y, 0), Z_AX, phi)
    s.drift("ax_relay_rod", lambda t: (0.11 * r(t), -0.215 * r(t), 0))
    s.drift("ax_track_rod", lambda t: (0, -0.150 * r(t), 0))
    s.spin("ax_centre_arm", (-0.427, -0.247, 0), Z_AX, lambda t: -phi(t))
    s.drift("ax_drag_link", lambda t: (-0.155 * r(t), 0, 0))
    s.spin("ax_drop_arm", (0.3485, 0, 0.709), Y_AX, lambda t: 0.749 * phi(t))
    if "wheel" not in skip:
        s.spin("int_steering_wheel", SW_C, SW_N, sw)


def _chain(bm, pts, r, mat=0):
    from why_dummy import _limb
    pts = [Vector(p) for p in pts]
    for a, b in zip(pts, pts[1:]):
        _limb(bm, a, b, r, r, mat, seg=16)


def _palm(bm, tsg, mat=0):
    from why_dummy import _ell
    fs = _ell(bm, (0, 0, 0), (0.040, 0.043, 0.016), mat, 28, 18)
    vs = {v for f in fs for v in f.verts}
    M = Matrix.Translation((0.049, 0, 0.017)) @ Matrix.Rotation(math.radians(8), 4, "Y")
    bmesh.ops.transform(bm, matrix=M, verts=list(vs))


def _pulse(mat, keys, s, color):
    """A part that lights up in a dense colour: the paint itself changes, with only a little light of its own (a strong one turns pink)."""
    b = next(n for n in mat.node_tree.nodes if n.type == "BSDF_PRINCIPLED")
    tr = s_track(keys)
    c0, c1 = tuple(b.inputs["Base Color"].default_value)[:3], (0.66 * color[0], 0.66 * color[1], 0.66 * color[2])
    b.inputs["Emission Color"].default_value = (*color, 1)
    s.key_value(b.inputs["Emission Strength"], lambda t: 0.26 * tr(t), mat.node_tree)
    last = None
    for f in range(1, int(round(s.dur * 30)) + 2):
        k = min(1.0, max(0.0, tr((f - 1) / 30.0)))
        nx = min(1.0, max(0.0, tr(f / 30.0)))
        if last is None or abs(k - last) > 1e-4 or abs(nx - k) > 1e-4:
            b.inputs["Base Color"].default_value = (*[p + (q - p) * k for p, q in zip(c0, c1)], 1)
            b.inputs["Base Color"].keyframe_insert("default_value", frame=f)
            last = k


class Driver:
    """A dummy at the wheel: hands round the rim, thumbs inside it or along its outside. Local axes of a hand: X out along the
    radius of the steering wheel, Y round the rim (against the clock, seen by the driver), Z towards the driver."""

    def __init__(self, s, sw, left=222.0, right=62.0, hip=(1.545, -0.38, 1.055), recline=13.0):
        from why_dummy import Dummy
        self.s, self.sw = s, sw
        self.body = Dummy(s, "driver", hip, (-1, 0, 0), foot=0.66, belt="chest", recline=recline, reach=0.62, splay=0.17, knee=-0.02,
                          arms=False, side=1)
        self.body.play(-1.0, s.dur + 1.0)
        a = math.radians(recline)
        self.hands, self.keys = {}, {}
        skin = s.mat("driver_hand", (0.80, 0.36, 0.035), 0.45)
        dark = s.mat("dummy_dark")
        yellow = s.mat("dummy_yellow")
        for nm, th, tsg, sy in (("L", left, -1, -1), ("R", right, 1, 1)):
            sh = Vector(hip) + Vector((0.445 * math.sin(a), sy * 0.158, 0.445 * math.cos(a)))
            thumb_m = s.mat("driver_thumb_" + nm, (0.80, 0.20, 0.03), 0.45, 0, 0.0)
            hook, free = [], []
            for out, inside in ((hook, True), (free, False)):
                fingers = bmesh.new()
                _palm(fingers, tsg)
                last = -196 if inside else -150
                for i in range(4):
                    y = -tsg * 0.031 + tsg * 0.0205 * i
                    rr = 0.0118 + 0.0092
                    pts = [(0.062, y * 0.9, 0.012)] + [(rr * math.cos(math.radians(q)), y, rr * math.sin(math.radians(q)))
                                                       for q in [15 + (last - 15) * k / 7 for k in range(8)]]
                    _chain(fingers, pts, 0.0088)
                thumb = bmesh.new()
                if inside:
                    pts = [(0.050, tsg * 0.030, 0.021), (0.022, tsg * 0.048, 0.027), (-0.008, tsg * 0.055, 0.024), (-0.034, tsg * 0.056, 0.008)]
                else:
                    pts = [(0.050, tsg * 0.030, 0.021), (0.034, tsg * 0.054, 0.022), (0.026, tsg * 0.078, 0.019), (0.020, tsg * 0.102, 0.016)]
                _chain(thumb, pts, 0.0112)
                out += [fingers, thumb]
            obs = []
            for part, bh, bf, m in (("fingers", hook[0], free[0], skin), ("thumb", hook[1], free[1], thumb_m)):
                co = [v.co.copy() for v in bf.verts]
                bf.free()
                ob = s.obj(f"driver_{nm}_{part}", bh, m, smooth=True)
                ob.shape_key_add(name="Basis")
                k = ob.shape_key_add(name="free")
                for d, c in zip(k.data, co):
                    d.co = c
                if part == "thumb":                          # bent back over the hand by the spoke
                    b2 = bmesh.new()
                    _chain(b2, [(0.050, tsg * 0.030, 0.021), (0.022, tsg * 0.043, 0.033), (-0.004, tsg * 0.016, 0.042), (-0.028, -tsg * 0.014, 0.036)], 0.0112)
                    kh = ob.shape_key_add(name="hit")
                    for d, v in zip(kh.data, b2.verts):
                        d.co = v.co
                    b2.free()
                obs.append((ob, k))
            limbs = []
            for part, L, ra, rb, m in (("fore", 0.25, 0.030, 0.037, yellow), ("upper", 0.27, 0.037, 0.043, yellow)):
                from why_dummy import _limb
                bm = bmesh.new()
                _limb(bm, (0, 0, 0), (0, 0, L), ra, rb, 0)
                limbs.append(s.obj(f"driver_{nm}_{part}", bm, m, smooth=True))
            joints = []
            for part, r in (("wrist", 0.033), ("elbow", 0.041), ("shoulder", 0.052)):
                from why_dummy import _ell
                bm = bmesh.new()
                _ell(bm, (0, 0, 0), r, 0)
                joints.append(s.obj(f"driver_{nm}_{part}", bm, dark, smooth=True))
            self.hands[nm] = dict(th=th, tsg=tsg, sy=sy, sh=sh, obs=obs, limbs=limbs, joints=joints, thumb=thumb_m)

    def frame(self, th, off=0.0):
        """The hand's place on the rim at angle th, lifted off by off."""
        a = math.radians(th)
        R = SW_T * math.cos(a) + SW_U * math.sin(a)
        T = SW_N.cross(R)
        M = Matrix((R, T, SW_N)).transposed().to_4x4()
        M.translation = SW_C + R * (SW_R + off) + SW_N * off * 0.6
        return M

    def play(self, free=None, slip=None, off=None, hit=None):
        """free / slip / off: {"L": fn, "R": fn} - 0 thumb inside .. 1 outside; degrees the hand is dragged round the rim; metres off it."""
        s = self.s
        free, slip, off, hit = free or {}, slip or {}, off or {}, hit or {}
        zero = lambda t: 0.0  # noqa: E731
        for nm, h in self.hands.items():
            fr, sl, of = free.get(nm, zero), slip.get(nm, zero), off.get(nm, zero)
            memo = {}

            def solve(t, h=h, sl=sl, of=of, memo=memo):
                if t not in memo:
                    H = self.frame(h["th"] + sl(t), of(t))
                    w = H @ Vector((0.092, -h["tsg"] * 0.006, 0.026))
                    d = h["sh"] - w
                    L1, L2 = 0.25, 0.27
                    D = min(d.length, L1 + L2 - 0.003)
                    e = d.normalized()
                    x = (D * D + L1 * L1 - L2 * L2) / (2 * D)
                    pole = Vector((0.25, h["sy"] * 0.75, -0.75))
                    pole = (pole - e * pole.dot(e)).normalized()
                    el = w + e * x + pole * math.sqrt(max(0.0, L1 * L1 - x * x))
                    memo[t] = (s.gdelta(t), H, w, el)
                return memo[t]

            def bone(a, b, L):
                def fn(t):
                    G, H, w, el = solve(t)
                    p = dict(w=w, e=el, s=h["sh"])
                    v = p[b] - p[a]
                    return G @ p[a], G.to_quaternion() @ v.to_track_quat("Z", "X"), (1, 1, v.length / L)
                return fn

            def joint(k):
                def fn(t):
                    G, H, w, el = solve(t)
                    return G @ dict(w=w, e=el, s=h["sh"])[k], Quaternion(), 1.0
                return fn

            def hand(t):
                G, H = solve(t)[:2]
                M = G @ H
                return M.to_translation(), M.to_quaternion(), 1.0
            t1 = s.dur + 1.0
            for ob, k in h["obs"]:
                s.poses(ob, hand, -1.0, t1)
                n = int(round(s.dur * 30)) + 2
                for key, fn in ((k, fr), (ob.data.shape_keys.key_blocks.get("hit"), hit.get(nm, zero))):
                    if key is None:
                        continue
                    last = None
                    for f in range(1, n):
                        v = min(1.0, max(0.0, fn((f - 1) / 30)))
                        nx = min(1.0, max(0.0, fn(f / 30)))
                        if last is None or abs(v - last) > 1e-4 or abs(nx - v) > 1e-4:
                            key.value = v
                            key.keyframe_insert("value", frame=f)
                            last = v
            for ob, fn in zip(h["limbs"], (bone("w", "e", 0.25), bone("e", "s", 0.27))):
                s.poses(ob, fn, -1.0, t1)
            for ob, k in zip(h["joints"], "wes"):
                s.poses(ob, joint(k), -1.0, t1)

    def at(self, nm, sl=0.0, p=(0.0, 0.0, 0.03)):
        return self.frame(self.hands[nm]["th"] + sl) @ Vector(p)

    def hide_body(self, windows, legs=False):
        """Seen through the driver's own eyes: no head, no chest, no seat behind him."""
        for t0, t1 in windows:
            self.s.hide(["int_roll_bar", "int_belt_FL"] + (["int_seat_FL_back"] if legs else ["int_seat_FL"]), t0, t1)
            self.s.hides.append((([o for o in self.body.obs if o.name.endswith(("_up", "_belt"))] if legs else list(self.body.obs)) + [j for h in self.hands.values() for j in h["joints"][2:]], t0, t1))


def pieces(cuts):
    """[(t0, t1, fn)] -> one function of time; every window has its own motion."""
    def fn(t):
        for t0, t1, f in cuts:
            if t0 <= t < t1:
                return f(t) if callable(f) else f
        f = cuts[-1][2]
        return f(t) if callable(f) else f
    return fn


def riding(s, at):
    """The camera goes along with the point `at` of the car."""
    p = Vector(at)
    return lambda t: s.gdelta(t) @ p - p


def snap(t, t0, deg, up=0.09, hold=0.5, back=0.6):
    """A blow: there in a tenth of a second, a wobble, and slowly back."""
    if t <= t0:
        return 0.0
    u = t - t0
    if u < up:
        q = u / up
        return deg * q * q * (3 - 2 * q)
    w = 1 + 0.10 * math.exp(-(u - up) * 9) * math.sin((u - up) * 34)
    return deg * w * (1 - ease(t, t0 + up + hold, back))


# ------------------------------------------------------------------------------------------------
def thumb(s):
    """No power steering: a rock turns the tyre, the rods turn the steering wheel, a spoke meets the thumb."""
    t, end = s.t, s.dur
    brighten(s)
    s.hide(HARDTOP + DOORS, 0.0, None)
    c0 = on_frame(0.56)                                      # the car charges the rock | through the driver's eyes
    c1 = on_frame(t(1) - 0.06)                               # the hall: the rods
    c2 = on_frame(t(2) - 0.06)                               # the tyre and the rock
    c3 = on_frame(t(2, "the") + 0.10)                        # the driver
    c4 = on_frame(t(3) - 0.06)                               # his hand, slowly
    c5 = on_frame(t(5) - 0.08)                               # wide, over the rocks
    c6 = on_frame(t(5, "so") - 0.06)                         # his hands again
    XB = -1.55
    OV = (28, 40, 1.45)                                      # over his shoulder
    land = nature.build(s, "rocks", [(-1, c1), (c2, end + 1)], bumps=[(XB, -0.76, 0.40, 0.27), (XB - 2.3, 0.72, 0.55, 0.24), (XB - 3.4, -0.70, 0.5, 0.20)])
    x_hit = next(x / 100 for x in range(0, -300, -1) if land.wheel_z(x / 100, -0.705) > land.wheel_z(0, -0.705) + 0.045)
    print("[thumb] the tyre meets the rock at run", x_hit)

    def charge(hit, v=1.5, after=0.10):                      # up to the rock, a jolt, a slow climb
        def fn(t):
            if t < hit:
                return x_hit + v * (hit - t)
            u = t - hit
            return x_hit + 0.035 * math.sin(min(1.0, u / 0.16) * math.pi) - after * max(0.0, u - 0.16)
        return fn
    h0, h1, h2, h3, h4 = 0.34, t(0, "break") + 0.02, t(2, "rock") + 0.02, c3 + 0.10, t(2, "snaps") + 0.02
    h5 = end - 0.66                                          # and once more: the film starts again
    smash, miss = t(3, "smash") + 0.10, t(4, "thumbs") + 0.12
    run = pieces([(-9, c0, charge(h0, 2.2)), (c0, c1, charge(h1, 1.5)), (c1, c2, 0.0), (c2, c3, charge(h2, 1.3)), (c3, c4, charge(h3, 1.0)),
                  (c4, c5, x_hit), (c5, c6, lambda t: x_hit + 0.55 - 0.62 * (t - c5)), (c6, 99, charge(h5, 0.30))])

    def kick(t):                                             # what everything feels at a hit
        h = max([q for q in (h0, h1, h2, h3, h4, h5) if q <= t and not c1 <= t < c2 and not c4 <= t < c6], default=None)
        return 0.0 if h is None else math.exp(-(t - h) * 8) * math.sin((t - h) * 30)
    s.all_turn((1.1, 0, 0.4), Y_AX, lambda t: 1.0 * kick(t))
    land.drive(run)
    rs = np.random.RandomState(3)
    dust = [[], [], [], [], []]
    for h in (h0, h2):
        n = 170
        at = Vector((run(h) - 0.30, -0.72, float(land.h(np.array([run(h) - 0.30]), np.array([-0.72]))[0])))
        dust[0] += list(h + rs.uniform(0, 0.10, n))
        dust[1] += list(np.array(at) + rs.normal(size=(n, 3)) * (0.06, 0.09, 0.04) + (0, 0, 0.05))
        dust[2] += list(rs.normal(size=(n, 3)) * (0.9, 1.1, 0.8) + (-0.5, -0.3, 1.5))
        dust[3] += list(rs.uniform(0.002, 0.009, n))
        dust[4] += list(rs.uniform(0.35, 0.75, n))
    nature.spray(s, "n_dust", s.mat("grit", (0.40, 0.25, 0.16), 0.9), land.col, *dust, [(0, c0), (c2, c3)], stretch=0.005)
    wheels_roll(s, run)

    # the road wheels are knocked to the left, the steering wheel goes with them
    hall = s_track([(c1, 0), (t(1, "power"), 0), (t(1, "just"), 60), (t(1, "rods"), 150), (t(1, "between"), -150), (t(1, "wheels"), 150), (t(1, "your"), -110),
                    (c2, 0)])
    TOP = 37.0                                               # the spoke meets the thumb at 19 degrees and stops here
    slow = lambda t: 0.0 if t < smash - 0.10 else TOP * min(1.0, (t - smash + 0.10) / 0.20) + 2.2 * math.sin(max(0, t - smash - 0.065) * 38) * math.exp(-max(0, t - smash - 0.065) * 7)  # noqa: E731
    ret = t(4) - 0.10
    past = lambda t: 62 * (1 - (1 - min(1.0, max(0.0, (t - miss + 0.05) / 0.40))) ** 2.0) * (1 - ease(t, miss + 0.75, 0.35)) if t > miss - 0.05 else 0.0  # noqa: E731
    sw = pieces([(-9, c0, lambda t: snap(t, h0, 36)), (c0, c1, lambda t: snap(t, h1, TOP, 0.10, 1.2)), (c1, c2, hall), (c2, c3, lambda t: snap(t, h2, 110, 0.12, 1.0)),
                 (c3, c4, lambda t: snap(t, h3, 78, 0.11, 0.2, 0.35) + snap(t, h4, 118, 0.13, 0.9)), (c4, ret, slow), (ret, t(4) + 0.35, 0.0),
                 (t(4) + 0.35, c5, past), (c5, c6, lambda t: 14 * math.sin((t - c5) * 2.6)), (c6, 99, lambda t: snap(t, h5, TOP, 0.10, 1.2))])
    phi = pieces([(-9, c1, lambda t: snap(t, h0 if t < c0 else h1, 9, 0.08, 0.7)), (c1, c2, lambda t: hall(t) / 13.0), (c2, c3, lambda t: snap(t, h2, 15, 0.10, 0.5)),
                  (c3, c4, lambda t: snap(t, h3, 9, 0.10, 0.2) + snap(t, h4, 11, 0.10, 0.6)), (c4, 99, lambda t: sw(t) / 13.0)])
    steer(s, phi, sw)

    d = Driver(s, sw)
    touch = 19.0                                             # the spoke is at the thumb after so many degrees
    out = s_track([(-1, 0), (c4 - 0.02, 0), (c4, 1), (t(3, "hook") + 0.12, 1), (t(3, "inside"), 0), (t(4, "keep") - 0.20, 0), (t(4, "their"), 1), (c6 - 0.01, 1),
                   (c6, 0), (t(5, "where") + 0.05, 0), (t(5, "you") + 0.10, 1), (t(5, "keep") + 0.10, 1), (t(5, "yours"), 0), (end, 0)])
    wide = lambda t: c3 <= t < c4                            # here the wheel is torn out of his hands  # noqa: E731
    flung = lambda t: ease(t, h3 + 0.05, 0.12) * (1 + 0.30 * math.sin((t - h3 - 0.17) * 11) * math.exp(-(t - h3 - 0.17) * 2.2) if t > h3 + 0.17 else 1.0) if wide(t) else 0.0  # noqa: E731
    meet = lambda t: 0.0 if out(t) > 0.5 or c1 <= t < c2 or wide(t) else 0.62 * min(1.0, max(0.0, (sw(t) - touch) / (TOP - touch)))  # noqa: E731
    slip = lambda t: hall(t) if c1 <= t < c2 else (5.0 if t < c6 else 0.0) * meet(t) - 12 * flung(t)  # noqa: E731
    d.play(free=dict(L=lambda t: max(out(t), flung(t)), R=lambda t: max(out(t), flung(t))), hit=dict(L=meet),
           slip=dict(L=slip, R=lambda t: hall(t) if c1 <= t < c2 else 0.06 * sw(t) if not wide(t) else -5 * flung(t)),
           off=dict(L=lambda t: 0.085 * flung(t) + 0.012 * meet(t), R=lambda t: 0.075 * flung(t)))
    d.hide_body([(c0, c1), (c4, c5)])
    for w in ((c0, c1), (c4, c5)):                          # the other arm is right in front of the lens there
        s.hides.append((list(d.hands["R"]["limbs"]) + list(d.hands["R"]["joints"]), *w))
    d.hide_body([(c6, None)], legs=True)
    s.hides.append((list(d.body.obs) + [o for h in d.hands.values() for o in h["limbs"] + h["joints"]], c1, c2))
    red = [(0, 0.0), (h1 + 0.02, 0.0), (h1 + 0.07, 2.0), (c1 - 0.01, 2.0), (c1, 0), (smash - 0.03, 0.0),
           (smash + 0.02, 2.2), (ret - 0.01, 1.6), (ret, 0.0), (h5 + 0.03, 0.0), (h5 + 0.08, 2.0), (end, 2.0)]
    _pulse(d.hands["L"]["thumb"], red, s, (1, 0.012, 0.004))

    # the hall: glass car, the rods from the tyres to the hands
    X = [(c1 - 0.01, 0), (c1, 1.0), (c2 - 0.01, 1.0), (c2, 0)]
    rods = [k for k in LINKS if k != "int_steering_wheel" and k in s.nodes] + ["int_steering_column"] + KNUCKLES
    tyres = ["wheel_FL", "wheel_FR"]
    s.xray("body", [k for k, n in s.nodes.items() if n.parent is None and k not in HARDTOP + DOORS + rods + tyres + ["int_steering_wheel"]],
           [(a, v * 1.45) for a, v in X], skip=KNUCKLES, k=0.7)
    s.xray("tyres", tyres, [(a, v * 0.55) for a, v in X], k=0.9)
    r0 = t(1, "just")
    s.glow("rods", rods, [(c1 - 0.01, 0), (c1, 0.25), (r0, 0.25), (t(1, "steel"), 1.0), (c2 - 0.01, 1.0), (c2, 0)], power=0.55)
    s.paint("rodsp", rods, [(c1 - 0.01, 0), (c1, 1), (c2 - 0.01, 1), (c2, 0)], (0.80, 0.17, 0.008), rough=0.45, low=0.9)
    s.paint("swp", ["int_steering_wheel"], [(c1 - 0.01, 0), (c1, 1), (c2 - 0.01, 1), (c2, 0)], (0.90, 0.30, 0.01), rough=0.4, low=0.95)
    s.glow("sw", ["int_steering_wheel"], [(c1 - 0.01, 0), (c1, 0.5), (t(1, "your"), 0.5), (t(1, "hands"), 1.3), (c2 - 0.01, 1.3), (c2, 0)], power=0.5)
    s.stamp("NO POWER STEERING", t(1) + 0.22, t(1, "steel") - 0.1, "red", "JUST STEEL, FROM TYRE TO HANDS")
    s.tag("RODS", t(1, "rods") - 0.05, t(1, "front") - 0.05, (-0.215, 0.10, 0.427), side="right", dy=230)
    s.tag("GEARS", t(1, "gears") - 0.05, t(1, "front") - 0.05, (0.38, -0.40, 0.67), side="left", dy=-260)
    s.flow("jolt", [(-0.10, -0.98, 0.42), (-0.10, -0.60, 0.50), (-0.21, -0.25, 0.50), (0.33, -0.44, 0.55), (0.45, -0.40, 0.75), (0.75, -0.39, 0.95), (1.30, -0.36, 1.29)],
           t(1, "between") - 0.05, c2 - 0.02, n=5, size=0.15, speed=1.6, color=RED, up=(-0.5, -0.8, 0.4), strength=1.0)

    s.tag("SPOKE", t(3, "spoke") - 0.12, smash - 0.10, SW_C - SW_T * 0.14 - SW_N * 0.01, key="int_steering_wheel", side="right", dy=-250)
    s.tag("THUMB INSIDE", t(3, "thumb") + 0.1, t(3, "spoke") - 0.15, d.at("L", 0, (-0.02, -0.055, 0.03)), key="body_tub", side="right", dy=250)
    s.tag("THUMB OUTSIDE", t(4, "their") - 0.05, c5 - 0.05, d.at("L", 0, (0.020, -0.098, 0.03)), key="body_tub", side="left", dy=-420)
    s.stamp("2005", t(5, "later") - 0.1, c6 - 0.05, "amber", "TOYOTA'S MANUAL: SAME WARNING")

    s.sfx("whoosh", 0.02, h0, size=0.8)
    s.sfx("land", h0, size=1.0)
    s.sfx("whoosh", h1 - 0.1, h1 + 0.1, size=0.9)
    s.sfx("land", h1 + 0.05, size=1.0)
    s.sfx("ratchet", t(1, "steel"), size=0.6)
    s.sfx("ratchet", t(1, "gears"), size=0.6)
    s.sfx("sub", t(1, "between"), t(1, "hands"), size=0.6)
    s.sfx("whoosh", h2 - 0.5, h2, size=0.7)
    s.sfx("land", h2, size=1.0)
    s.sfx("whoosh", h3 - 0.15, h3 + 0.1, size=0.9)
    s.sfx("land", h3 + 0.05, size=0.9)
    s.sfx("whoosh", h4 - 0.05, h4 + 0.15, size=0.9)
    s.sfx("whoosh", h5 - 0.25, h5 + 0.05, size=0.9)
    s.sfx("land", h5 + 0.05, size=1.0)
    s.sfx("release", t(3, "inside"), size=0.5)
    s.sfx("whoosh", smash - 0.15, smash, size=0.9)
    s.sfx("land", smash, size=1.0)
    s.sfx("release", t(4, "their"), size=0.5)
    s.sfx("whoosh", miss, miss + 0.35, size=0.8)
    s.sfx("sub", t(5, "toyotas"), t(5, "still"), size=0.6)
    s.sfx("ratchet", t(5, "you"), size=0.5)
    s.sfx("ratchet", t(5, "yours"), size=0.5)

    s.sway = 0.5
    s.light = [(0, 0.45), (c1 - 0.01, 0.45), (c1, 0.25), (c2 - 0.01, 0.25), (c2, 0.45), (end, 0.45)]
    ride = riding(s, SW_C)
    s.follow = lambda t: ride(t) + Vector((0.3, 0.6, 1.0)) * 0.030 * kick(t)
    P = SW_C + Vector((-0.02, 0.0, 0.03))
    H = Vector((1.41, -0.47, 1.18))
    s.cam(0.0, -144, 10, 4.3, (0.40, -0.18, 0.90), lens=40)
    s.cam(c0 - 0.02, -140, 9, 3.7, (0.30, -0.30, 0.84), lens=40)
    s.cam(c0, 30, 48, 0.58, H + Vector((-0.03, 0.05, 0.01)), lens=32, y=0.54, cut=True)
    s.cam(h1, 33, 47, 0.50, H, lens=32, y=0.54)
    s.cam(h1 + 0.12, 34, 46, 0.42, H, lens=32, y=0.54)
    s.cam(c1 - 0.02, 35, 46, 0.38, H, lens=32, y=0.54)
    s.cam(c1, -141, 20, 5.0, (0.55, -0.12, 0.80), cut=True)
    s.cam(t(1, "gears"), -146, 23, 4.2, (0.40, -0.14, 0.72))
    s.cam(c2 - 0.02, -120, 18, 4.1, (0.62, -0.24, 0.86))
    s.cam(c2, -139, 9, 2.8, (-0.35, -0.55, 0.46), lens=42, cut=True)
    s.cam(c3 - 0.02, -132, 8, 2.3, (-0.30, -0.60, 0.44), lens=42)
    s.cam(c3, OV[0], OV[1], OV[2], P, lens=30, cut=True)
    s.cam(c4 - 0.02, OV[0] + 5, OV[1] - 2, OV[2] - 0.18, P, lens=30)
    s.cam(c4, 32, 46, 0.52, H, lens=32, cut=True)
    s.cam(smash - 0.10, 36, 46, 0.47, H, lens=32)
    s.cam(smash + 0.04, 36, 46, 0.39, H, lens=32)
    s.cam(ret - 0.02, 36, 46, 0.37, H, lens=32)
    s.cam(ret, 22, 52, 0.50, H + Vector((-0.01, 0.01, 0.01)), lens=32, cut=True)
    s.cam(c5 - 0.02, 30, 49, 0.56, H + Vector((-0.01, 0.02, 0.01)), lens=32)
    s.cam(c5, -150, 9, 6.0, (0.95, 0, 0.95), lens=40, cut=True)
    s.cam(c6 - 0.02, -140, 11, 4.9, (0.85, 0, 0.98), lens=40)
    s.cam(c6, 0, 48, 0.52, P + Vector((-0.05, -0.02, -0.02)), lens=20, y=0.54, cut=True)
    s.cam(h5, 0, 50, 0.48, P + Vector((-0.04, -0.03, -0.02)), lens=20, y=0.54)
    s.cam(h5 + 0.12, 2, 48, 0.42, P + Vector((-0.02, -0.07, -0.03)), lens=20, y=0.54)
    s.cam(end, 2, 48, 0.40, P + Vector((-0.02, -0.08, -0.03)), lens=20, y=0.54)


# ------------------------------------------------------------------------------------------------
def block(s, name, size, at, mat, t0, t1):
    """A plain box standing at `at` (middle of its underside), edges slightly rounded."""
    bm = bmesh.new()
    v = bmesh.ops.create_cube(bm, size=1.0)["verts"]
    bmesh.ops.transform(bm, matrix=Matrix.Translation((0, 0, size[2] / 2)) @ Matrix.Diagonal((*size, 1)), verts=v)
    bmesh.ops.bevel(bm, geom=list(bm.edges), offset=min(size) * 0.05, segments=3, profile=0.6, affect="EDGES")
    ob = s.obj(name, bm, mat)
    s.poses(ob, lambda t: (Vector(at), Quaternion(), 1.0), t0, t1, fade=0.01)
    return ob


def own_belt(s, d, name):
    """A strap that lights up on its own: the dummies share one belt material."""
    m = s.mat("dummy_belt_" + name, (0.55, 0.012, 0.008), 0.6, 0, 0.0)
    for ob in d.obs:
        for i, q in enumerate(ob.data.materials):
            if q == d.belt:
                ob.data.materials[i] = m
    d.belt = m
    return m


def sideways(s):
    """Two people on the sideways jump seats: a head-on crash, the lap belt, the neck, two rules, an empty seat."""
    from why_dummy import Dummy
    t, end = s.t, s.dur
    brighten(s)
    s.hide(HARDTOP + ["wheel_spare", "body_spare_carrier"], 0.0, None)
    ca = on_frame(t(0, "america") - 0.06)
    c1 = on_frame(t(1) - 0.06)
    c2 = on_frame(t(2) - 0.06)
    c3 = on_frame(t(3) - 0.10)
    c4 = on_frame(t(4) - 0.06)
    c5 = on_frame(t(5) - 0.10)
    V = 3.6
    GO = (0.03, 0.62, 0.16)                                  # which way the car goes: one colour in both scenes
    h0, h1 = 0.25, t(2, "crash") + 0.10
    land = nature.build(s, "track", [(-1, c1), (c5, end + 1)])
    run = pieces([(-9, ca, lambda t: V * (h0 - t) if t < h0 else 0.05 * math.sin(math.pi * min(1.0, (t - h0) / 0.25))), (ca, c1, lambda t: 6.0 - V * (t - ca)),
                  (c1, c2, 0.0), (c2, h1, lambda t: 2.9 * (h1 - t)), (h1, c5, lambda t: 0.13 * (1 - math.exp(-(t - h1) * 7))),
                  (c5, 99, lambda t: V * h0 + V * (end - t))])
    land.drive(run)
    s.all_move(lambda t: (run(t), 0, 0) if c2 <= t < c4 else (0, 0, 0))
    wheels_roll(s, run)
    dive = lambda t, h: math.sin(math.pi * min(1.0, (t - h) / 0.50) ** 0.6) if t > h else 0.0  # noqa: E731
    s.all_turn((0, 0, 0.2), Y_AX, lambda t: -3.2 * dive(t, h0) if t < ca else -3.2 * dive(t, h1) if c2 <= t < c3 else 0.0)
    # what it runs into
    nature.stones(land, "n_block", [(-1.62, -0.05, 1.12)], land.mat, sub=5, flat=0.85, sink=0.25)
    bl = [o for o in land.col.objects if o.name.startswith("n_block")]
    s.hides.append((bl, ca, None))
    concrete = s.mat("barrier", (0.42, 0.41, 0.39), 0.85)
    block(s, "barrier", (0.55, 1.9, 1.05), (-1.005, 0, 0), concrete, c2, c4 - 0.02)

    rs = np.random.RandomState(9)                            # dust and grit off the barrier
    n = 420
    nature.spray(s, "x_grit", s.mat("barrier_grit", (0.50, 0.48, 0.45), 0.9), s.col, h1 + rs.uniform(0, 0.12, n),
                 np.stack([rs.uniform(-0.74, -0.68, n), rs.uniform(-0.8, 0.8, n), rs.uniform(0.40, 0.95, n)], 1),
                 np.stack([rs.uniform(-0.3, 1.8, n), rs.normal(0, 1.3, n), rs.uniform(0.3, 3.2, n)], 1), 0.003 + 0.013 * rs.uniform(0, 1, n) ** 3, rs.uniform(0.5, 1.1, n),
                 [(h1, c3)], floor=0.01, stretch=0.006)

    # the people: the one on the left looks right, the one on the right looks left; somebody drives
    HL, HR = (2.66, -0.515, 1.108), (2.615, 0.515, 1.108)
    dl = Dummy(s, "left", HL, (0, 1, 0), foot=0.795, belt="lap", reach=0.29, neck=True, anchor=True)
    dr = Dummy(s, "right", HR, (0, -1, 0), foot=0.795, belt="lap", reach=0.29, neck=True, anchor=True)
    whip = lambda t, h, top, d: top * (1 - (1 - min(1.0, max(0.0, (t - h) / d))) ** 2.4)  # noqa: E731
    sg = t(2, "but")

    def lean(top, lag):
        def fn(t):
            if t < ca:
                return whip(t, h0 + 0.03 + lag, top, 0.30) * (1 - 0.25 * ease(t, h0 + 0.6, 0.5))
            if c2 <= t < c3:                                 # the hips stop first; then, slowly, the rest goes on
                return whip(t, h1, 13, 0.25) + 9 * min(1.0, max(0.0, (t - h1) / 1.3)) + (top - 22) * ease(t, sg + 0.02 + lag, 0.95)   # slow motion
            if c3 <= t < c4:
                return top + 2.5 * math.sin((t - c3) * 2.0)
            if t >= c5 or ca <= t < c1:
                return 2.0 * math.sin(t * 7.3 + lag * 40)
            return 0.0
        return fn

    NECK = t(3, "neck") - 0.12

    def nod(top):
        def fn(x):
            if x < ca:
                return whip(x, h0 + 0.10, top, 0.28)
            if c2 <= x < c3:
                return whip(x, h1 + 0.05, 5, 0.2) + (top * 0.6 - 5) * ease(x, sg + 0.45, 0.9)
            if c3 <= x < c4:
                return -9 + (top * 1.45 + 9) * ease(x, NECK, 0.20) + 5 * math.sin(max(0.0, x - NECK - 0.2) * 16) * math.exp(-max(0.0, x - NECK - 0.2) * 3.5)   # it lags, then snaps past
            return 0.0
        return fn
    slide = lambda t: 0.05 * whip(t, h0, 1, 0.12) if t < ca else 0.05 * whip(t, h1, 1, 0.12) if c2 <= t < c4 else 0.0  # noqa: E731
    dl.play(-1, end + 1, lean=lean(54, 0.0), nod=nod(26), slide=slide)
    dr.play(-1, end + 1, lean=lean(42, 0.03), nod=nod(26), slide=slide)
    s.hides.append((list(dl.obs), c3, c5))
    s.hides.append((list(dr.obs), c4, None))
    dv = Driver(s, lambda t: 0.0, left=165.0, right=20.0)
    one = lambda t: 1.0  # noqa: E731
    dv.play(free=dict(L=one, R=one))
    drv = list(dv.body.obs) + [o for h in dv.hands.values() for o in [q[0] for q in h["obs"]] + h["limbs"] + h["joints"]]
    s.hides.append((drv, c1, c5))

    belt = s.mat("dummy_belt")
    b1, hips = t(1, "belt"), t(2, "belt")
    _pulse(belt, [(0, 0), (b1 - 0.12, 0), (b1 + 0.12, 1.1), (c2 - 0.02, 1.1), (c2, 0), (hips - 0.10, 0), (hips + 0.10, 1.3), (sg, 1.3), (sg + 0.3, 0.2), (end, 0)], s, (1, 0.012, 0.006))
    for d in (dl, dr):
        _pulse(d.neck, [(0, 0), (NECK - 0.02, 0), (NECK + 0.15, 2.6), (c4 - 0.02, 2.2), (c4, 0), (end, 0)], s, (1, 0.012, 0.006))

    # the car: near side to glass while the hall explains
    G = [(c1 - 0.01, 0), (c1, 1.0), (c4 - 0.01, 1.0), (c4, 0)]
    seats = ["int_jump_seat_L", "int_jump_seat_R"]
    s.xray("near", ["body_tub", "body_windscreen", "body_door_L", "body_door_R", "int_seat_FL", "int_seat_FR", "int_roll_bar", "int_belt_FL", "int_belt_FR", "int_dash",
                    "int_instrument_panel", "int_steering_wheel", "int_steering_column", "fuel_tank", "int_tank_cover", "wheel_RL", "wheel_RR"], [(a, v * 0.93) for a, v in G], k=0.8)
    s.glow("seats", seats, [(0, 0.4), (0.25, 1.0), (ca - 0.01, 1.0), (ca, 0), (end, 0)], color=RED, power=0.9)
    look = t(1, "sideways")
    for nm, (x, y, z), sy in (("l", HL, 1), ("r", HR, -1)):
        s.arrow("look" + nm, (x, y - sy * 0.12, 2.04), (x, y + sy * 0.40, 2.04), look - 0.25, b1 - 0.1, width=0.12, color=AMBER, up=(0.75, 0, 0.66))
    s.arrow("goes", (0.75, 0.0, 1.42), (-1.25, 0.0, 1.42), look - 0.35, b1 - 0.1, width=0.30, color=GO, up=(0, 0, 1))
    s.tag("CAR GOES THIS WAY", look - 0.10, b1 - 0.1, (-0.10, 0.0, 1.62), side="word", dy=-215)
    BELT = (HR[0] + 0.155, HR[1] - 0.045, 1.108)
    s.tag("LAP BELT", b1 - 0.05, c2 - 0.05, BELT, side="right", dy=250)
    s.tag("HIPS STOP", hips + 0.05, sg - 0.02, BELT, key="body_tub", side="right", dy=250)
    s.arrow("force", (3.10, 0.0, 2.02), (1.95, 0.0, 2.02), sg - 0.05, c3 - 0.35, width=0.12, color=RED, up=(0, -0.5, 1))
    s.tag("NECK", NECK - 0.02, c4 - 0.05, (HR[0] - 0.43, HR[1] - 0.05, 1.108 + 0.33), key="body_tub", side="right", dy=-250)

    # two rules, two seats on the floor of the hall
    X0 = -3.4
    A, B = Vector((X0, 0.52, 0.0)), Vector((X0, -0.62, 0.0))
    J = t(4, "lap") + 0.18                                   # the same crash for both: a sled that runs forward and stops dead
    s0 = J - 0.95
    sled = lambda t: 0.62 * min(1.0, max(0.0, (t - s0) / (J - s0))) ** 2 - (0.03 * math.sin(min(1.0, (t - J) / 0.16) * math.pi) if t > J else 0.0)  # noqa: E731
    for nm, key, about, to in (("normal", "int_seat_FL", (1.45, -0.38, 0.591), A), ("side", "int_jump_seat_L", (2.43, -0.50, 0.753), B)):
        s.clone(nm, key, c4 - 0.6, c5 - 0.03, about=about, to=to, rise=0.0, out=0, drive=lambda t: (-sled(t), 0, 0))
    s.arrow("front", (X0 - 0.95, 0.15, 0.02), (X0 - 1.75, 0.15, 0.02), c4 - 0.5, c5 + 0.2, width=0.17, color=GO, up=(0, 0, 1))
    s.hides.append(([bpy.data.objects["front"]], c5, None))   # in this order: the last entry decides frame 1
    s.hides.append(([bpy.data.objects["front"]], 0.0, c4))
    n = Dummy(s, "normal", (X0 + 0.02, 0.52, 1.055 - 0.591), (-1, 0, 0), foot=0.075, belt="chest", recline=13, reach=0.47, splay=0.12, anchor=True)
    q = Dummy(s, "side", (X0 + 0.02, -0.635, 1.108 - 0.753), (0, 1, 0), foot=0.045, belt="lap", reach=0.33, anchor=True)
    bn, bq = own_belt(s, n, "n"), own_belt(s, q, "q")
    n.play(c4 - 0.6, c5 + 0.2, lean=lambda t: whip(t, J, 21, 0.15) * (1 - ease(t, J + 0.20, 0.35)), slide=sled)
    q.play(c4 - 0.6, c5 + 0.2, lean=lambda t: whip(t, J, 50, 0.34), slide=sled)
    for d in (n, q):                                         # they are there before the cut, not popping in
        s.hides.append((list(d.obs), c5, None))
        s.hides.append((list(d.obs), 0.0, c4))
    sh, lp = t(4, "shoulder"), t(4, "lap")
    _pulse(bn, [(0, 0), (sh - 0.15, 0), (sh + 0.10, 1.6), (t(4, "sideways") - 0.1, 1.6), (t(4, "sideways") + 0.2, 0.0), (end, 0)], s, (1, 0.012, 0.006))
    _pulse(bq, [(0, 0), (lp - 0.15, 0), (lp + 0.10, 1.6), (c5, 1.6), (end, 1.6)], s, (1, 0.012, 0.006))
    s.tag("SHOULDER BELT", sh - 0.1, t(4, "sideways") - 0.1, (X0 - 0.10, 0.50, 0.86), side="left", dy=260)
    s.tag("LAP BELT ONLY", lp - 0.1, c5 - 0.06, (X0 - 0.67, -0.50, 0.45), side="left", dy=250)
    s.stamp("AMERICA", t(4, "america") - 0.05, t(4, "sideways") - 0.12, "amber", "NEW CAR, NORMAL SEAT")
    s.stamp("AMERICA", t(4, "sideways") - 0.05, c5 - 0.24, "amber", "NEW CAR, SIDEWAYS SEAT")

    s.stamp("SLOW MOTION", h1 + 0.22, sg - 0.22, "amber")
    s.tag("?", c5 + 0.15, end - 0.12, (HR[0], HR[1], 1.40), key="body_tub", side="query")

    s.sfx("whoosh", 0.02, h0, size=0.9)
    s.sfx("land", h0, size=1.0)
    s.sfx("whoosh", ca, ca + 0.8, size=0.5)
    s.sfx("sub", look - 0.2, look + 0.3, size=0.5)
    s.sfx("ratchet", b1, size=0.7)
    s.sfx("whoosh", c2, h1, size=0.9)
    s.sfx("land", h1, size=1.0)
    s.sfx("ratchet", hips, size=0.7)
    s.sfx("whoosh", sg + 0.1, sg + 1.0, size=0.8)
    s.sfx("sub", NECK, NECK + 0.6, size=0.8)
    s.sfx("ratchet", NECK + 0.12, size=0.7)
    s.sfx("land", J, size=0.9)
    s.sfx("ratchet", sh, size=0.7)
    s.sfx("ratchet", lp, size=0.7)
    s.sfx("whoosh", c5, c5 + 0.8, size=0.6)

    s.sway = 0.6
    s.light = [(0, 0.45), (c1, 0.45), (end, 0.45)]
    s.follow = lambda t: Vector((run(t), 0, 0)) if t < c1 or t >= c5 else Vector()
    s.cam(0.0, -38, 28, 4.6, (2.10, -0.02, 1.42), lens=42)
    s.cam(h0, -39, 29, 4.2, (2.12, -0.02, 1.46), lens=42)
    s.cam(ca - 0.02, -44, 31, 3.6, (2.12, -0.05, 1.46), lens=42)
    s.cam(ca, 34, 30, 5.4, (1.90, 0, 1.15), lens=42, cut=True)
    s.cam(c1 - 0.02, 26, 34, 4.2, (2.20, 0, 1.18), lens=42)
    s.cam(c1, -46, 33, 5.6, (1.75, 0, 1.18), lens=42, cut=True)
    s.cam(look - 0.1, -52, 33, 7.4, (1.30, 0, 1.12), lens=42)
    s.cam(b1 - 0.25, -50, 33, 7.0, (1.40, 0, 1.12), lens=42)
    s.cam(b1 + 0.25, -26, 33, 2.8, (2.52, 0.05, 1.20), lens=42)
    s.cam(c2 - 0.02, -20, 32, 2.5, (2.52, 0.10, 1.20), lens=42)
    s.cam(c2, -118, 20, 8.6, (0.75, 0, 0.90), lens=42, cut=True)
    s.cam(h1, -112, 21, 7.4, (0.90, 0, 0.95), lens=42)
    s.cam(h1 + 0.30, -106, 21, 7.0, (1.00, 0, 0.98), lens=42)
    s.cam(hips - 0.04, -62, 25, 3.9, (2.24, 0, 1.24), lens=42, cut=True)
    s.cam(sg + 0.2, -60, 24, 3.5, (2.20, 0, 1.30), lens=42)
    s.cam(c3 - 0.02, -60, 23, 3.3, (2.14, 0, 1.30), lens=42)
    s.cam(c3, -70, 18, 2.1, (2.29, 0.45, 1.36), lens=45, cut=True)
    s.cam(c4 - 0.02, -78, 16, 1.6, (2.23, 0.45, 1.36), lens=45)
    s.cam(c4, 156, 12, 4.4, (X0 - 0.15, 0.05, 0.60), lens=42, y=0.54, cut=True)
    s.cam(s0, 146, 13, 4.2, (X0 - 0.20, 0.06, 0.60), lens=42, y=0.54)
    s.cam(J, 138, 14, 4.1, (X0 - 0.65, -0.02, 0.58), lens=42, y=0.54)
    s.cam(c5 - 0.02, 134, 14, 3.9, (X0 - 0.70, -0.05, 0.58), lens=42, y=0.54)
    s.cam(c5, -20, 32, 3.2, (2.42, 0.12, 1.30), lens=42, cut=True)
    s.cam(end - 0.45, -28, 30, 3.8, (2.34, 0.06, 1.34), lens=42)
    s.cam(end, -38, 28, 4.6, (2.10, -0.02, 1.42), lens=42)


# ------------------------------------------------------------------------------------------------
def _soft(x):
    x = min(1.0, max(0.0, x))
    return x * x * (3.0 - 2.0 * x)


def baked(s, name, mesh, mat=None, near=None):
    """A copy of a part's mesh in the car's rest coordinates, to be moved with s.poses; near(bm) may saw it."""
    src = bpy.data.objects[mesh]
    dg = bpy.context.evaluated_depsgraph_get()
    me = bpy.data.meshes.new_from_object(src.evaluated_get(dg), preserve_all_data_layers=True, depsgraph=dg)
    me.transform(src.matrix_world)
    if near:
        bm = bmesh.new()
        bm.from_mesh(me)
        near(bm)
        bm.to_mesh(me)
        bm.free()
    if mat:
        me.materials.clear()
        me.materials.append(mat)
    ob = bpy.data.objects.new(name, me)
    s.col.objects.link(ob)
    return ob


def posed(fn):
    """fn(t) -> 4x4, for s.poses."""
    def f(t):
        m = fn(t)
        return m.to_translation(), m.to_quaternion(), 1.0
    return f


def snapped(y, side, tilt=0.5, rough=0.0035):
    """Saw off a shaft along Y at y (side -1 keeps the part below y) and leave a torn face; both halves tear alike."""
    from mathutils import noise as mn

    def near(bm):
        n = Vector((tilt * 0.6, 1.0, tilt)).normalized()
        r = bmesh.ops.bisect_plane(bm, geom=bm.verts[:] + bm.edges[:] + bm.faces[:], dist=1e-7, plane_co=(2.285, y, R_W), plane_no=n,
                                   clear_outer=side < 0, clear_inner=side > 0)
        edges = [e for e in r["geom_cut"] if isinstance(e, bmesh.types.BMEdge)]
        f = bmesh.ops.triangle_fill(bm, use_beauty=True, use_dissolve=False, edges=edges, normal=n)
        es = [e for e in f["geom"] if isinstance(e, bmesh.types.BMEdge)]
        q = bmesh.ops.subdivide_edges(bm, edges=es, cuts=3, use_grid_fill=True)
        for v in {v for v in q["geom_inner"] if isinstance(v, bmesh.types.BMVert)}:
            v.co.y += rough * mn.noise(Vector((v.co.x * 260, 0, v.co.z * 260))) * 2
        bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    return near


def lathe(s, name, prof, mat, face=None, gap=0.0, toward=0.0, seg=96):
    """A body of revolution about Y through the origin; prof: closed [(y, r)]. gap: degrees left out round the direction
    `toward` (0 = -X, 90 = up), the two saw faces painted."""
    bm = bmesh.new()
    full = gap <= 0
    n = seg if full else int(seg * (360 - gap) / 360)
    a0 = 0 if full else toward + gap / 2
    rows = []
    for i in range(n + (0 if full else 1)):
        a = math.radians(a0 + (360 if full else 360 - gap) * i / n)
        rows.append([bm.verts.new((-r * math.cos(a), y, r * math.sin(a))) for y, r in prof])
    m = len(prof)
    for i in range(n):
        A_, B_ = rows[i], rows[(i + 1) % len(rows)]
        for k in range(m):
            bm.faces.new((A_[k], A_[(k + 1) % m], B_[(k + 1) % m], B_[k])).smooth = True
    if not full:
        for row in (rows[0], rows[-1]):
            f = bm.faces.new([bm.verts.new(v.co) for v in row])
            f.material_index = 1
    bmesh.ops.remove_doubles(bm, verts=[v for v in bm.verts if (v.co.x ** 2 + v.co.z ** 2) < 1e-12], dist=1e-6)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    ob = s.obj(name, bm, mat)
    if not full:
        ob.data.materials.append(face)
    mod = ob.modifiers.new("edge", "EDGE_SPLIT")
    mod.split_angle = math.radians(35)
    return ob


def clip(s):
    """The C-clip of the rear axle: a wheel leaves, where the clip sits, the shaft snaps, and an axle that keeps its wheel."""
    t, end = s.t, s.dur
    brighten(s)
    s.hide(HARDTOP + DOORS + ["wheel_spare", "body_spare_carrier"], 0.0, None)
    ca = on_frame(t(0, "this") - 0.02)
    c1 = on_frame(t(1) - 0.06)
    br = t(3, "snaps") + 0.04
    c4 = on_frame(t(4) - 0.06)
    ce = on_frame(t(4, "and") - 0.05)
    c5 = on_frame(t(5) - 0.04)
    cf = on_frame(s.V["lines"][5]["words"][-3]["t0"] - 0.04)   # the second "wheel"                       # out in the open again: the wheel is still there
    HUB = Vector((2.285, -0.705, R_W))
    land = nature.build(s, "track", [(-1, ca), (ce, c5), (cf, end + 1)])
    V = 5.0
    car = lambda q: -(V * q - 1.1 * q * q)  # noqa: E731
    run = pieces([(-9, ca, car), (ca, ce, 0.0), (ce, c5, lambda t: 9.0 + car(t - ce + 0.3)), (c5, cf, 0.0), (cf, 99, lambda t: V * (end - t))])

    # the wheel, its drum and the long piece of the shaft: how far out, how far ahead of the car, how much it leans
    TUBE = 0.70                                              # so far out the shaft is clear of the axle: only then may anything lean or drop
    q0 = 0.43                                                # the film starts when it is already on its way

    def away(t):
        if t < ca:
            q = t + q0
            free = max(0.0, q - TUBE / 1.35)
            out = 1.35 * min(q, TUBE / 1.35) + 0.55 * free
            return out, 0.40 * free ** 2 + 0.45 * free, 18 * ease(free, 0.0, 0.8)
        if t < c4:
            return (0.034 * ease(t, br, 0.10) + 0.012 * ease(t, br + 0.12, 1.2) if t > br else 0.0), 0.0, 0.0
        if t < ce:
            u = max(0.0, t - T4)
            return 0.046 + 1.25 * (u / (ce - T4)) ** 1.5, 0.0, 5.0 * ease(t, T4 + 0.92, 0.4)
        if t < c5:
            u = t - ce
            return 1.20 + 0.18 * u, 0.15 + 1.95 * u, 13 + 6.0 * math.sin(u * 5)
        return 0.0, 0.0, 0.0
    T4 = t(4)

    def drop(t):                                             # the corner of the car comes down on the brake plate
        if t < ca:
            q = ease(t, 0.19, 0.22)
        elif c4 <= t < ce:
            q = ease(t, ce - 0.26, 0.18)
        elif ce <= t < c5:
            q = 1.0
        else:
            return 0.0
        return q + 0.10 * math.sin(max(0.0, t - (0.41 if t < ca else ce - 0.08 if t < ce else ce)) * 22) * math.exp(-max(0.0, t - (0.41 if t < ca else ce - 0.08 if t < ce else ce)) * 5) * (q >= 1)
    s.all_turn((0, -0.705, 0), (2.285, 1.41, 0), lambda t: 4.6 * drop(t))
    for k in ("ax_rear_axle", "wheel_RR"):
        s.spin(k, (2.285, 0.705, 0), X_AX, lambda t: 3.6 * drop(t))
    land.drive(run)
    wheels_roll(s, run, skip=("wheel_RL", "ax_drum_RL", "ax_halfshaft_RL"))

    def gone(t):
        """World pose of what leaves, from its rest pose."""
        out, ahead, lean = away(t)
        if ca <= t < c4 or c5 <= t < cf:
            return Matrix.Translation((0, -out, 0))
        x = run(t) - ahead
        z = 0.0
        if land.on(t):
            z = land.wheel_z(HUB.x + x, HUB.y - out) - 0.010
        at = HUB + Vector((x, -out, z))
        turn = x / R_W if land.on(t) else 0.0
        yaw = 0.0 if t < ca else -4.0 if t >= ce else 0.0
        return (Matrix.Translation(at) @ Matrix.Rotation(math.radians(yaw), 4, "Z") @ Matrix.Rotation(math.radians(-lean), 4, "X")
                @ Matrix.Rotation(turn, 4, "Y") @ Matrix.Translation(-HUB))
    s.matrix_op("wheel_RL", lambda t: s.gdelta(t).inverted() @ gone(t))
    s.matrix_op("ax_drum_RL", lambda t: s.world_delta("ax_rear_axle", t).inverted() @ gone(t))

    # the shaft and the clip are my own copies: amber and red all through
    amber = s.mat("shaft_amber", (0.86, 0.30, 0.012), 0.34, 0.35, 0.05)
    red = s.mat("clip_red", (0.85, 0.016, 0.010), 0.35, 0.0, 0.0)
    YB = 0.0745
    t2 = t(2, "far")

    def tug(x):
        if not (t2 <= x < br):
            return 0.0
        back = ease(x, t2, 0.45)
        k1, k2 = t(2, "stops") - 0.05, t(2, "sliding") - 0.05
        d = back * (1 - ease(x, k1, 0.09)) + ease(x, k1 + 0.45, 0.35) * (1 - ease(x, k2, 0.09))
        return 0.011 * d
    ship = lambda t: s.world_delta("ax_rear_axle", t)  # noqa: E731
    whole = baked(s, "shaft_whole", "ax_RL_axle_shaft", amber)
    long_ = baked(s, "shaft_long", "ax_RL_axle_shaft", amber, snapped(YB, -1))
    stub = baked(s, "shaft_stub", "ax_RL_axle_shaft", amber, snapped(YB, 1))
    studs = baked(s, "shaft_studs", "ax_RL_wheel_studs")
    s.poses(whole, posed(lambda t: ship(t) @ Matrix.Translation((0, tug(t), 0))), -1, end + 1)
    s.poses(long_, posed(gone), -1, c5 - 0.005, fade=0.01)
    s.poses(stub, posed(ship), -1, c5 - 0.005, fade=0.01)
    s.poses(studs, posed(lambda t: gone(t) if not (c1 <= t < br) else gone(t) @ Matrix.Translation((0, tug(t), 0))), -1, end + 1)
    s.hides.append(([whole], 0.0, ca))
    s.hides.append(([whole], br, c5))
    s.hides.append(([long_, stub], ca, br))
    s.hides.append(([bpy.data.objects[n] for n in ("ax_RL_axle_shaft", "ax_RL_axle_c_clip", "ax_RL_wheel_studs")], 0.0, None))
    bm = bmesh.new()                                         # the clip: a C, open at the top
    a0, a1, n = math.radians(90 + 38), math.radians(90 + 322), 40
    rows = []
    for i in range(n + 1):
        a = a0 + (a1 - a0) * i / n
        w = 0.0122 if 0.06 < i / n < 0.94 else 0.0134
        rows.append([bm.verts.new((2.285 + r * math.cos(a), y, R_W + r * math.sin(a))) for r, y in ((w, 0.1295), (0.0215, 0.1295), (0.0215, 0.1345), (w, 0.1345))])
    for p, q in zip(rows, rows[1:]):
        for k in range(4):
            bm.faces.new((p[k], p[(k + 1) % 4], q[(k + 1) % 4], q[k]))
    bm.faces.new(rows[0])
    bm.faces.new(rows[-1])
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    bmesh.ops.bevel(bm, geom=[e for e in bm.edges if len(e.link_faces) == 2 and e.calc_face_angle(0) > 0.8], offset=0.0007, segments=2, affect="EDGES")
    cc = s.obj("c_clip", bm, red)
    s.poses(cc, posed(lambda t: ship(t) @ Matrix.Translation((0, tug(t), 0))), -1, c5 - 0.005, fade=0.01)
    k1, k2, hold = t(2, "stops"), t(2, "sliding"), t(3, "holds")
    _pulse(red, [(0, 0), (ca, 1.0), (c1, 1.0), (c1 + 0.3, 0.2), (t2, 0.5), (k1 - 0.1, 0.4), (k1, 2.4), (k1 + 0.4, 0.5), (k2 - 0.1, 0.4), (k2, 2.4), (k2 + 0.4, 0.4),
                 (br, 0.4), (hold - 0.1, 0.4), (hold + 0.05, 2.4), (c4, 0.8), (end, 0.4)], s, (1, 0.012, 0.006))

    # the car to glass
    X = [(ca - 0.01, 0), (ca, 1.0), (t2 - 0.4, 1.0), (t2 + 0.2, 1.5), (c4 - 0.01, 1.5), (c4, 1.0), (ce - 0.01, 1.0), (ce, 0)]
    roots = [k for k, n in s.nodes.items() if n.parent is None and k not in HARDTOP + DOORS + ["wheel_RL", "ax_rear_axle"]]
    s.xray("car", roots, [(a, min(2.0, v * 1.25)) for a, v in X], k=0.6)
    t_in = t(1, "steel")                                       # first the whole axle, then what is inside it
    Y = [(ca - 0.01, 0), (ca, 1.0), (c1 - 0.01, 1.0), (c1, 0), (t_in - 0.05, 0), (t_in + 0.45, 1.0), (t2 - 0.3, 1.0), (t2 + 0.2, 1.72), (c4 - 0.01, 1.72), (c4, 0)]
    s.xray("gears", ["ax_rear_diffcase"], [(ca - 0.01, 0), (ca, 2.0), (c1 - 0.01, 2.0), (c1, 0), (t_in - 0.05, 0), (t_in + 0.45, 1.2), (t2 - 0.3, 1.2), (t2, 2.0), (c4 - 0.01, 2.0), (c4, 0)], skip=["mesh:ax_rear_side_gear_b"], k=0.5)
    s.xray("axle", ["ax_rear_axle"], Y, skip=["ax_drum_RL", "ax_halfshaft_RL", "ax_rear_diffcase"], k=0.75)
    s.xray("drum", ["ax_drum_RL"], [(a, min(0.9, v)) for a, v in Y], k=0.6)

    s.arrow("pull", (2.285, 0.080, R_W + 0.045), (2.285, -0.010, R_W + 0.045), k1 - 0.12, k1 + 0.55, width=0.017, color=(0.015, 0.10, 0.75), up=(1, 0, 1))
    s.arrow("pull2", (2.285, 0.080, R_W + 0.045), (2.285, -0.010, R_W + 0.045), k2 - 0.12, c4 - 2.95, width=0.017, color=(0.015, 0.10, 0.75), up=(1, 0, 1))
    RING = (2.285 - 0.0125, 0.1345, R_W - 0.0115)            # on the red ring, not on the end of the shaft
    bo = t(1, "bolted")                                      # what "bolted" means: the cap off, six nuts
    s.xray("cap", ["wheel_RL_cap"], [(c1 + 0.02, 0), (c1 + 0.32, 2.0), (c4 - 0.01, 2.0), (c4, 0)], k=0.5)
    s.glow("nuts", ["mesh:wheel_RL_nuts"], [(0, 0), (bo - 0.12, 0), (bo + 0.06, 1.0), (t_in + 0.6, 0.7), (c4 - 0.01, 0.7), (c4, 0)], AMBER, 1.8)
    s.tag("THIS CLIP", ca + 0.08, c1 - 0.10, RING, key=lambda t: ship(t) @ Matrix.Translation((0, tug(t), 0)), side="right", dy=-210)
    s.tag("STEEL SHAFT", t(1, "shaft") + 0.10, t(1, "axle") + 0.2, (2.285, -0.30, R_W), side="left", dy=-260)
    s.tag("CLIP", t(2, "clip") - 0.10, br - 0.35, RING, key=lambda t: ship(t) @ Matrix.Translation((0, tug(t), 0)), side="right", dy=-250)
    s.tag("SNAPPED", br + 0.05, hold - 0.05, (2.285, 0.06, R_W), side="left", dy=-250)
    s.tag("STILL HELD", hold, c4 - 0.05, (2.285, 0.083, R_W + 0.010), side="right", dy=-250)

    drv = Driver(s, lambda t: 0.0, left=165.0, right=20.0)
    drv.play(free=dict(L=lambda t: 1.0, R=lambda t: 1.0))
    parts = list(drv.body.obs) + [o for h in drv.hands.values() for o in [q[0] for q in h["obs"]] + h["limbs"] + h["joints"]]
    s.hides.append((parts, ca, ce))
    s.hides.append((parts, c5, cf))

    # an axle that carries the wheel on bearings of its own
    Q = Vector((-3.1, 0.05, R_W))
    Z0, Z1 = c5 - 0.4, end + 1
    steel, cast = s.mat("ff_steel", (0.30, 0.31, 0.33), 0.38, 0.8), s.mat("ff_cast", (0.16, 0.17, 0.18), 0.55, 0.4)
    face = s.mat("ff_face", (0.55, 0.57, 0.60), 0.6)
    cyan = s.mat("ff_bearing", (0.01, 0.20, 0.42), 0.32, 0.1, 0.0)
    tw = 38.0
    sb = t(5, "can") + 0.02
    spin = lambda t: -330.0 * (t - c5)  # noqa: E731
    base = Matrix.Translation(Q)
    still = lambda t: base  # noqa: E731
    turn = lambda t: base @ Matrix.Rotation(math.radians(spin(t)), 4, "Y")  # noqa: E731
    ff = []
    roll = s.mat("ff_roller", (0.10, 0.66, 0.90), 0.25, 0.1)
    torn = s.mat("ff_torn", (1.0, 0.62, 0.22), 0.6, 0.0, 0.35)

    def put(ob, fn):
        s.poses(ob, posed(fn), Z0, Z1, fade=0.01)
        ff.append(ob)
    put(lathe(s, "ff_tube", [(-0.150, 0.020), (-0.150, 0.029), (0.072, 0.029), (0.080, 0.042), (0.42, 0.042), (0.42, 0.034), (0.09, 0.024), (0.07, 0.020)], cast, face, 175, tw), still)
    put(lathe(s, "ff_tube_far", [(0.42, 0.034), (0.42, 0.042), (0.95, 0.042), (0.95, 0.034)], cast), still)
    put(lathe(s, "ff_hub", [(-0.158, 0.036), (-0.158, 0.060), (-0.150, 0.060), (-0.150, 0.092), (-0.134, 0.092), (-0.128, 0.068), (0.062, 0.066), (0.062, 0.050),
                            (0.010, 0.050), (0.010, 0.044), (-0.095, 0.044), (-0.095, 0.050), (-0.150, 0.050)], steel, face, 175, tw), still)
    for i, (y0, y1) in enumerate(((-0.142, -0.100), (0.016, 0.058))):
        put(lathe(s, f"ff_race_in{i}", [(y0, 0.0292), (y0, 0.0335), (y1, 0.0335), (y1, 0.0292)], cyan, cyan, 175, tw), still)
        put(lathe(s, f"ff_race_out{i}", [(y0, 0.0460), (y0, 0.0498), (y1, 0.0498), (y1, 0.0460)], cyan, cyan, 175, tw), still)
        bm = bmesh.new()
        for k in range(16):
            a = 2 * math.pi * k / 16
            bmesh.ops.create_cone(bm, cap_ends=True, segments=20, radius1=0.0062, radius2=0.0062, depth=(y1 - y0) * 0.78,
                                  matrix=Matrix.Translation((0.03975 * math.cos(a), (y0 + y1) / 2, 0.03975 * math.sin(a))) @ Matrix.Rotation(math.pi / 2, 4, "X"))
        put(s.obj(f"ff_rollers{i}", bm, roll), lambda t: base @ Matrix.Rotation(math.radians(spin(t) * 0.45), 4, "Y"))
    yb = -0.045
    for part, prof in (("out", [(yb, 0.0), (yb, 0.0125), (-0.160, 0.0125), (-0.162, 0.056), (-0.176, 0.056), (-0.178, 0.020), (-0.182, 0.0)]),
                       ("in", [(0.90, 0.0), (0.90, 0.0125), (yb, 0.0125), (yb, 0.0)])):
        ob = lathe(s, "ff_shaft_" + part, prof, amber, seg=48)
        for v in ob.data.vertices:                           # both halves of the break tear alike
            if abs(v.co.y - yb) < 1e-5:
                v.co.y += 0.5 * v.co.z + 0.004 * math.sin(v.co.x * 900) * (abs(v.co.x) + abs(v.co.z) > 1e-6)
        ob.data.materials.append(torn)
        for q in ob.data.polygons:
            if all(abs(ob.data.vertices[i].co.y - yb) < 0.012 for i in q.vertices):
                q.material_index = 1
        if part == "out":
            put(ob, lambda t: base @ Matrix.Rotation(math.radians(spin(t)), 4, "Y"))
        else:
            put(ob, lambda t: base @ Matrix.Translation((0, 0.085 * ease(t, sb, 0.16), 0)) @ Matrix.Rotation(math.radians(spin(min(t, sb))), 4, "Y"))
    bm = bmesh.new()                                         # bolts that tie the shaft to the hub
    for k in range(6):
        a = 2 * math.pi * k / 6
        bmesh.ops.create_cone(bm, cap_ends=True, segments=6, radius1=0.007, radius2=0.007, depth=0.010,
                              matrix=Matrix.Translation((0.043 * math.cos(a), -0.180, 0.043 * math.sin(a))) @ Matrix.Rotation(math.pi / 2, 4, "X"))
    put(s.obj("ff_bolts", bm, steel), turn)
    lift = Matrix.Translation((-2.285, 0.595, -R_W))
    for m in ("rim", "tyre", "nuts", "valve", "valve_cap"):
        put(baked(s, "ff_wheel_" + m, "wheel_RL_" + m), lambda t: turn(t) @ lift)
    stand = s.mat("stand", (0.10, 0.10, 0.11), 0.5)
    s.hides.append((ff, 0.0, c5))
    s.hides.append((ff, cf, None))
    bm = bmesh.new()
    for x0, x1, y0, y1, z0, z1 in ((-0.10, 0.10, 0.50, 0.64, 0.0, 0.02), (-0.035, 0.035, 0.535, 0.605, 0.02, R_W - 0.055), (-0.06, 0.06, 0.52, 0.62, R_W - 0.06, R_W - 0.042)):
        v = bmesh.ops.create_cube(bm, size=1.0)["verts"]
        bmesh.ops.transform(bm, matrix=Matrix.Translation(((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2)) @ Matrix.Diagonal((x1 - x0, y1 - y0, z1 - z0, 1)), verts=v)
    st = s.obj("ff_stand", bm, stand)
    s.poses(st, lambda t: (Vector((Q.x, Q.y, 0)), Quaternion(), 1.0), Z0, Z1, fade=0.01)
    s.hides.append(([st], 0.0, c5))
    s.hides.append(([st], cf, None))
    s.hide(roots + ["wheel_RL", "ax_rear_axle"], c5, cf)       # nothing else in this shot
    s.hides.append(([whole, studs], c5, cf))
    be = t(5, "bearings")
    _pulse(cyan, [(0, 0), (be - 0.12, 0), (be + 0.08, 1.4), (be + 0.6, 0.35), (end, 0.35)], s, (0.02, 0.45, 0.85))
    s.tag("BEARINGS HOLD THE WHEEL", t(5, "on") + 0.05, sb - 0.05, Q + Vector((-0.02, 0.037, 0.043)), side="left", dy=-300)
    s.tag("SHAFT SNAPS", sb, cf - 0.04, Q + Vector((0, 0.055, 0)), side="left", dy=280)
    s.stamp("TOUGHER AXLE", c5 + 0.10, t(5, "on"), "amber", "FULL-FLOATING")
    s.stamp("THE WHEEL STAYS ON", cf + 0.10, end + 0.1, "green", "WITH A TOUGHER AXLE")
    s.stamp("REAR AXLE", t(1, "steel"), t(1, "axle") + 0.25, "amber", "US-MARKET FJ40")

    s.sfx("whoosh", 0.02, 0.8, size=1.0)
    s.sfx("land", 0.46, size=1.0)
    s.sfx("sub", ca, ca + 0.5, size=0.7)
    s.sfx("whoosh", t(1, "runs"), t(1, "axle"), size=0.5)
    s.sfx("ratchet", k1, size=0.9)
    s.sfx("ratchet", k2, size=0.9)
    s.sfx("release", br, size=1.0)
    s.sfx("land", br + 0.02, size=0.9)
    s.sfx("whoosh", c4, ce - 0.3, size=0.8)
    s.sfx("land", ce - 0.08, size=1.0)
    s.sfx("whoosh", ce + 0.2, c5 - 0.2, size=0.9)
    s.sfx("ratchet", be, size=0.7)
    s.sfx("release", sb, size=0.9)
    s.sfx("whoosh", cf, end, size=0.7)

    s.sway = 0.5
    s.light = [(0, 0.45), (t2 - 0.4, 0.45), (t2 + 0.25, 0.17), (c4 - 0.01, 0.17), (c4, 0.45), (c5 - 0.02, 0.45), (c5, 1.1), (cf - 0.02, 1.1), (cf, 0.45), (end, 0.45)]
    s.follow = lambda t: Vector((run(t), 0, 0))
    C = Vector((2.285, 0.115, R_W))
    s.cam(0.0, -46, 13, 6.5, (1.60, -0.40, 0.80), lens=40, y=0.50)
    s.cam(ca - 0.02, -38, 14, 5.8, (1.75, -0.60, 0.70), lens=40, y=0.50)
    s.cam(ca, 58, 24, 0.46, C, lens=50, cut=True)
    s.cam(t(0, "whole") + 0.1, 56, 24, 0.56, C, lens=50)
    s.cam(c1 - 0.02, 30, 24, 3.0, (2.285, -0.22, 0.42), lens=45)
    s.cam(c1, -42, 17, 2.7, (2.285, -0.62, 0.40), lens=45, cut=True)
    s.cam(t_in, -26, 20, 3.0, (2.285, -0.40, 0.40), lens=45)
    s.cam(t(1, "deep"), 4, 23, 3.1, (2.285, -0.10, 0.38), lens=45)
    s.cam(t(1, "axle"), 12, 25, 2.5, (2.285, -0.02, 0.38), lens=45)
    s.cam(t(2, "end"), 48, 26, 0.62, C, lens=50)
    s.cam(k1, 52, 25, 0.46, C, lens=50)
    s.cam(br - 0.05, 40, 27, 0.44, C + Vector((0, -0.02, 0)), lens=50)
    s.cam(c4 - 0.02, 34, 28, 0.50, C + Vector((0, -0.025, 0)), lens=50)
    s.cam(c4, -36, 15, 4.0, (2.2, -0.75, 0.55), lens=42, cut=True)
    s.cam(ce - 0.02, -44, 14, 4.3, (2.2, -1.05, 0.55), lens=42)
    s.cam(ce, -146, 11, 5.4, (0.85, -0.85, 0.82), lens=40, y=0.46, cut=True)
    s.cam(c5 - 0.02, -152, 10, 5.0, (0.55, -0.95, 0.80), lens=40, y=0.46)
    s.cam(c5, 146, 15, 1.75, Q + Vector((0, 0.10, -0.02)), lens=45, cut=True)
    s.cam(be, 142, 20, 1.05, Q + Vector((0, 0.02, 0.0)), lens=45)
    s.cam(sb + 0.2, 144, 21, 0.98, Q + Vector((0, 0.02, 0.0)), lens=45)
    s.cam(cf - 0.02, 145, 21, 1.0, Q + Vector((0, 0.02, 0.0)), lens=45)
    s.cam(cf, -36, 13, 5.2, (1.80, -0.50, 0.70), lens=40, y=0.50, cut=True)
    s.cam(end, -46, 13, 6.5, (1.60, -0.40, 0.80), lens=40, y=0.50)


# ------------------------------------------------------------------------------------------------
def tinted(s, name, color, k):
    """Coloured air: see-through, with a little light of its own (the hall's stand-in for water)."""
    m = s.mat(name, color, 0.2)
    nt = m.node_tree
    N, K = nt.nodes, nt.links
    out = next(n for n in N if n.type == "OUTPUT_MATERIAL")
    tr, em, mx = N.new("ShaderNodeBsdfTransparent"), N.new("ShaderNodeEmission"), N.new("ShaderNodeMixShader")
    em.inputs["Color"].default_value, em.inputs["Strength"].default_value = (*color, 1), 0.9
    mx.inputs[0].default_value = k
    K.new(tr.outputs[0], mx.inputs[1])
    K.new(em.outputs[0], mx.inputs[2])
    K.new(mx.outputs[0], out.inputs["Surface"])
    m.surface_render_method = "BLENDED"
    return m


FAN = Vector((-0.262, -0.045, 0.830))


def fan_belt(s, name, mat):
    """The belt round crank, water pump and alternator, on the outside of all three (the model's own belt crosses itself: wrong order of the pulleys)."""
    old = bpy.data.objects["eng_fan_belt"]
    co = [old.matrix_world @ v.co for v in old.data.vertices]
    x0, x1 = min(c.x for c in co), max(c.x for c in co)
    y0, z0 = FAN.y, min(c.z for c in co) + 0.0832            # the crank's axis: straight under the fan
    rim = [(y0 + cy + r * math.cos(a), z0 + cz + r * math.sin(a)) for cy, cz, r in ((0, 0, 0.0752), (0, 0.830 - z0, 0.0638), (0.230, 0.870 - z0, 0.0336))
           for a in [2 * math.pi * k / 180 for k in range(180)]]
    rim = sorted(set(rim))

    def half(pts):
        h = []
        for p in pts:
            while len(h) > 1 and (h[-1][0] - h[-2][0]) * (p[1] - h[-2][1]) - (h[-1][1] - h[-2][1]) * (p[0] - h[-2][0]) <= 0:
                h.pop()
            h.append(p)
        return h[:-1]
    hull = [Vector(p) for p in half(rim) + half(rim[::-1])]
    bm, rings = bmesh.new(), []
    for k, p in enumerate(hull):
        u = (hull[(k + 1) % len(hull)] - hull[k - 1]).normalized()
        n = Vector((u.y, -u.x))
        rings.append([bm.verts.new((x, p.x + n.x * o, p.y + n.y * o)) for x, o in ((x1, 0.008), (x0, 0.008), (x0 + 0.0025, 0), (x1 - 0.0025, 0))])
    for k, a in enumerate(rings):
        b = rings[(k + 1) % len(rings)]
        for j in range(4):
            bm.faces.new((a[j], a[(j + 1) % 4], b[(j + 1) % 4], b[j]))
    bm.normal_update()
    return s.obj(name, bm, mat)


def hall_water(s, name, lev, t0, t1, near, far, xs, drift=0.6, thick=0.26, edge=True):
    """Water in the hall, cut open at y = near: a see-through face with a bright rippling edge, a surface behind it. lev(t, x) -> height."""
    face, top = tinted(s, f"hall_{name}", (0.03, 0.42, 0.78), thick), tinted(s, "hall_top", (0.10, 0.58, 0.90), 0.34)
    line = s.mark((0.55, 0.90, 1.0), 1.5)
    xs, ys = np.asarray(xs, float), np.linspace(near, far, 22)
    gx, gy = np.meshgrid(xs, ys, indexing="ij")
    nx, ny = gx.shape
    i = (np.arange(nx - 1)[:, None] * ny + np.arange(ny - 1)[None]).ravel()
    quads = np.stack([i, i + ny, i + ny + 1, i + 1], 1)
    j = np.arange(nx - 1) * 2
    strip = np.stack([j, j + 2, j + 3, j + 1], 1)
    out = 0.002 if near > far else -0.002
    for f in range(1, int(round(s.dur * 30)) + 2):
        t = (f - 1) / 30.0
        if not t0 - 1e-6 <= t < t1 - 1e-6:
            continue
        z = lev(t, gx) + 0.020 * nature.noise(gx * 5.0 - t * drift * 5.0, gy * 4.0 + t * 0.7, 31) + 0.008 * nature.noise(gx * 13.0 - t * drift * 13.0, gy * 11.0, 32)
        z = np.maximum(z, 0.03)
        e = z[:, 0]
        for part, v, q, m in (
                ("t", np.stack([gx.ravel(), gy.ravel(), z.ravel()], 1), quads, top),
                ("f", np.stack([np.repeat(xs, 2), np.full(2 * nx, near), np.stack([np.full(nx, 0.012), e], 1).ravel()], 1), strip, face),
                ("e", np.stack([np.repeat(xs, 2), np.full(2 * nx, near + out), np.stack([e - 0.0045, e + 0.0045], 1).ravel()], 1), strip, line)):
            if part == "e" and not edge:
                continue
            ob = nature._mesh(f"x_{name}_{part}{f}", v, q, m, s.col)
            ob.visible_shadow = False
            nature.one_frame(ob, f, s)


def river(s):
    """The fan and the river: a plunge, air, water, bent blades in the radiator, a drowned ignition, a belt off, a sheet, a car that stopped."""
    t = s.t
    s.dur = min(s.dur, t(5, "middle") + 0.97)                # no silent second at the end
    end = s.dur
    brighten(s)
    s.hide(HARDTOP + DOORS, 0.0, None)
    cA = on_frame(t(0, "and") - 0.06)                        # the plunge | the fan
    c1 = on_frame(t(1) - 0.06)                               # air
    c2 = on_frame(t(2) - 0.06)                               # water
    c3 = on_frame(t(3) - 0.06)                               # the ignition
    cB = on_frame(t(3, "right") - 0.06)                      # dead in the river
    c4 = on_frame(t(4) - 0.06)                               # the belt
    cS = on_frame(t(4, "others") - 0.06)                     # the sheet
    cK = on_frame(t(4, "keep") - 0.06)                       # the car cut open: a wave outside, a dry fan inside
    c5 = on_frame(t(5, "middle") + 0.10)                     # stopped again
    land = nature.build(s, "river", [(-1, cA), (cB, c4), (cS, cK), (c5, end + 1)])
    go = t(4, "grille") - 0.25
    MID = -7.3
    stop = t(5, "stop") - 0.02
    run = pieces([(-9, cA, lambda t: -2.55 - 4.4 * t + 1.05 * t * t), (cA, cB, 0.0), (cB, c4, lambda t: MID + 1.25 * math.exp(-(t - cB) * 2.3)), (c4, cS, 0.0),
                  (cS, cK, lambda t: -2.7 - (2.6 * (t - go) ** 2 if t > go else 0.0)), (cK, c5, 0.0),
                  (c5, 99, lambda t: MID - 0.35 + 0.10 * math.exp(-(t - c5) * 4.0))])
    land.drive(run)
    land.wake(run, bow=0.6)
    s.all_move(lambda t: (0.0, 0.0, -0.13 - 0.05 * ease(t, c5, 0.9) if t >= c5 else 0.0))   # stopped: the water is up
    wheels_roll(s, run)

    # white water off the bumper and the wheels
    rs = np.random.RandomState(5)
    bag = [[], [], [], [], []]
    for a, b in ((0.0, cA), (cB, cB + 0.5), (go, cK)):
        for q in np.arange(a, b, 1 / 30.0):
            x, v = run(q), max(0.0, nature.forward(run, q, 0.02))
            nose = x - 0.70
            deep = nature.WATER - float(land.h(np.array([nose]), np.array([0.0]))[0])
            n = int(90 * min(1.0, max(0.0, deep / 0.30)) * min(1.6, max(0.0, v / 2.5)))
            if not n:
                continue
            y = rs.uniform(-0.95, 0.95, n)
            side = np.sign(y) * np.abs(y) ** 2
            bag[0] += list(q + rs.uniform(0, 1 / 30.0, n))
            bag[1] += list(np.stack([nose + rs.uniform(-0.30, 0.10, n), y, np.full(n, nature.WATER + 0.10) + rs.uniform(0, 0.12, n)], 1))
            bag[2] += list(np.stack([-v * rs.uniform(0.45, 1.05, n), side * rs.uniform(0.8, 3.4, n), rs.uniform(0.7, 3.3, n) * min(1.3, v / 2.8)], 1))
            bag[3] += list(0.003 + 0.010 * rs.uniform(0, 1, n) ** 3)
            bag[4] += list(rs.uniform(0.45, 1.0, n))
    drop = s.mat("drops", (0.82, 0.90, 0.92), 0.12)
    nature.spray(s, "n_drops", drop, land.col, *bag, [(0, cA), (cB, c4), (go, cK)], floor=nature.WATER + 0.01, stretch=0.012)
    for o in land.col.objects:
        if o.name.startswith("n_drops"):
            o.visible_shadow = False

    # the driver
    drv = Driver(s, lambda t: 0.0, left=165.0, right=20.0)
    one = lambda t: 1.0  # noqa: E731
    no = lambda t: 0.0  # noqa: E731
    drv.play(free=dict(L=one, R=one), off=dict(L=no, R=no))
    parts = list(drv.body.obs) + [o for h in drv.hands.values() for o in [q[0] for q in h["obs"]] + h["limbs"] + h["joints"]]
    s.hides.append((parts, cA, cB))
    s.hides.append((parts, c4, cS))
    s.hides.append((parts, cK, c5))

    # the fan: my own copy, its blades can bend; amber all through
    ship = lambda t: s.world_delta("eng_engine", t)  # noqa: E731
    amber = s.mat("fan_amber", (0.90, 0.33, 0.012), 0.38)
    die, off = t(3, "engine"), t(4, "take") + 0.12
    speed = s_track([(-1, 430), (t(3, "can") - 0.05, 430), (t(3, "die") + 0.05, 0), (c4 - 0.01, 0), (c4, 430), (off + 0.05, 430), (off + 0.65, 0), (cS, 0), (cK, 430), (stop + 0.20, 430), (stop + 0.45, 0), (end, 0)])
    ang, acc = [0.0], 0.0
    for f in range(int(end * 120) + 4):
        acc += speed(f / 120.0) / 120.0
        ang.append(acc)
    turn = lambda t: ang[min(len(ang) - 1, max(0, int(round(t * 120))))]  # noqa: E731
    spin = lambda t: ship(t) @ Matrix.Translation(FAN) @ Matrix.Rotation(math.radians(turn(t)), 4, "X") @ Matrix.Translation(-FAN)  # noqa: E731
    wreck, fwd, bite = t(0, "wreck") + 0.05, t(2, "bend"), t(2, "bite") + 0.05
    bend = s_track([(-1, 0), (wreck, 0), (wreck + 0.30, 1), (c1 - 0.01, 1), (c1, 0), (fwd - 0.05, 0), (t(2, "forward") + 0.25, 0.62), (bite - 0.12, 0.66), (bite, 1), (c4 - 0.01, 1),
                    (c4, 0), (end, 0)])
    blades = baked(s, "fan_blades_", "eng_fan_blades", amber)
    blades.shape_key_add(name="Basis")
    kb = blades.shape_key_add(name="bend")
    for d in kb.data:
        rr = math.hypot(d.co.y - FAN.y, d.co.z - FAN.z)
        u = max(0.0, (rr - 0.074) / 0.096)
        d.co.x -= 0.074 * u ** 1.5
    last = None
    for f in range(1, int(round(end * 30)) + 2):
        v, nx = bend((f - 1) / 30.0), bend(f / 30.0)
        if last is None or abs(v - last) > 1e-4 or abs(nx - v) > 1e-4:
            kb.value = v
            kb.keyframe_insert("value", frame=f)
            last = v
    s.poses(blades, posed(spin), -1, end + 1)
    for m in ("coupling", "bolts"):
        s.poses(baked(s, "fan_" + m, "eng_fan_" + m), posed(spin), -1, end + 1)
    green = s.mat("fix_green", (0.05, 0.50, 0.10), 0.5)
    belt = fan_belt(s, "fan_belt_", s.mat("belt_black", (0.02, 0.02, 0.022), 0.6))
    belt2 = fan_belt(s, "fan_belt_green", green)
    s.poses(belt, posed(ship), -1, end + 1)
    s.hides.append(([belt], c4, cS))

    def slipped(t):
        u, w = ease(t, off, 0.30), ease(t, off + 0.22, 0.50)
        c = Vector((-0.194, 0.05, 0.745))
        return (ship(t) @ Matrix.Translation(c + Vector((0.030 * u + 0.06 * w, -0.36 * w, 0.02 * w))) @ Matrix.Rotation(math.radians(-42 * w), 4, "Z")
                @ Matrix.Rotation(math.radians(8 * w), 4, "X") @ Matrix.Translation(-c))
    s.poses(belt2, posed(slipped), c4, cS - 0.02, fade=0.01)
    s.hides.append(([belt2], 0.0, c4))
    s.hides.append(([bpy.data.objects["eng_fan_" + m] for m in ("blades", "coupling", "bolts", "belt")], 0.0, None))

    # what the blades do to the core, and what comes out
    hurt = s.mat("gouge_red", (0.72, 0.030, 0.008), 0.5)
    n, sets = 30, ((wreck + 0.16, c1), (bite, c3))
    for j, (a, b) in enumerate(sets):
        for i in range(n):
            a0, a1 = 2 * math.pi * i / n, 2 * math.pi * (i + 1.0) / n
            bm = bmesh.new()
            for r0, wd in ((0.110, 0.007), (0.125, 0.009), (0.141, 0.009), (0.157, 0.010)):    # one groove a pass of the blades
                if rs.uniform() < 0.10:
                    continue
                rows = []
                for k in range(5):
                    w = a0 + (a1 - a0) * k / 4
                    rows.append([bm.verts.new((-0.3350, FAN.y + r * math.cos(w), max(0.700, FAN.z + r * math.sin(w)))) for r in (r0, r0 + wd)])
                for p, q in zip(rows, rows[1:]):
                    bm.faces.new((p[0], p[1], q[1], q[0]))
            ob = s.obj(f"gouge_{j}_{i}", bm, hurt)
            t0 = a + 0.030 * (i // 2)
            s.poses(ob, posed(ship), t0, b - 0.02, fade=0.01)
            s.hides.append(([ob], 0.0, t0))
    bag = [[], [], [], [], []]
    for a, b in sets:                                        # coolant
        for q in np.arange(a + 0.15, b, 1 / 60.0):
            m = 12
            w = rs.uniform(0, 2 * np.pi, m)
            bag[0] += list(np.full(m, q))
            bag[1] += list(np.stack([np.full(m, -0.330), FAN.y + 0.145 * np.cos(w), np.maximum(0.71, FAN.z + 0.145 * np.sin(w))], 1))
            bag[2] += list(np.stack([rs.uniform(0.35, 1.0, m), 0.5 * np.cos(w) - rs.uniform(0.0, 0.5, m), 0.4 + 0.5 * np.sin(w)], 1))
            bag[3] += list(rs.uniform(0.0014, 0.0042, m))
            bag[4] += list(rs.uniform(0.25, 0.45, m))
    nature.spray(s, "x_coolant", s.mat("coolant", (0.95, 0.10, 0.20), 0.2, 0, 0.35), s.col, *bag, [(cA, c1), (c2, c3)], stretch=0.015)
    ig = t(3, "ignition")
    CAP = Vector((0.328, 0.165, 0.900))
    bag = [[], [], [], [], []]
    for a, b, m in ((c3 - 0.5, t(3, "die") - 0.05, 34), (stop + 0.10, stop + 0.40, 30)):     # what the fan throws back over the engine
        for q in np.arange(a, b, 1 / 60.0):
            w = rs.uniform(-0.2, 1.1, m) * np.pi
            p0 = np.stack([np.full(m, FAN.x + 0.03), FAN.y + 0.16 * np.cos(w), FAN.z + 0.16 * np.sin(w)], 1)
            T = rs.uniform(0.22, 0.34, m)
            to = np.array(CAP) + rs.normal(size=(m, 3)) * (0.13, 0.11, 0.05)
            v = (to - p0) / T[:, None]
            v[:, 2] += 0.5 * 9.8 * T
            bag[0] += list(np.full(m, q))
            bag[1] += list(p0)
            bag[2] += list(v)
            bag[3] += list(rs.uniform(0.0012, 0.0046, m))
            bag[4] += list(T * rs.uniform(1.0, 1.35, m))
    wet = s.mat("drops_blue", (0.05, 0.50, 0.80), 0.15, 0, 0.5)
    nature.spray(s, "x_throw", wet, s.col, *bag, [(c3, cB), (stop, c5)], stretch=0.005, drag=0.05)

    # the hall's water, cut open right in front of the fan: its bright edge climbs over the blades
    near = -0.29
    span = np.linspace(-1.5, 1.3, 90)
    hall_water(s, "w0", lambda t, x: 0.86 + 0 * x, cA, c1, near, 0.95, span)
    lev = s_track([(c2, 0.46), (t(2, "water") - 0.05, 0.50), (t(2, "propeller") - 0.05, 0.955), (c3, 0.945)])
    hall_water(s, "w1", lambda t, x: lev(t) + 0 * x, c2, c3, near, 0.95, span)
    hall_water(s, "w2", lambda t, x: 0.80 + 0 * x, c3, cB, 0.46, -0.95, span, edge=False)
    for o in bpy.data.objects:                               # white floor lines read as water lines; nature keys their hide_render itself, so they go under the floor
        if o.name.startswith(("bay_line", "bay_back", "aisle_line", "bay_no")):
            o.location.z -= 5.0
    CUT = -0.545                                             # the sheet

    def wave(t, x):
        k = 1.0 - ease(t, stop - 0.04, 0.34)
        go_ = np.where(x < CUT, 0.80 + 0.19 * np.exp(-((x + 0.66) / 0.18) ** 2), 0.53 + 0.05 * (x + 0.5))
        return 0.94 + (go_ - 0.94) * k
    hall_water(s, "w3", wave, cK, c5, near, 0.95, np.concatenate([np.linspace(-1.7, CUT - 0.006, 40), np.linspace(CUT + 0.006, 1.3, 60)]), drift=2.2, thick=0.55)
    prop = t(2, "propeller") - 0.35
    bag = [[], [], [], [], []]
    for q in np.arange(prop, c3, 1 / 60.0):                  # a propeller: it drives the water back
        m = 46
        w, rr = rs.uniform(0, 2 * np.pi, m), rs.uniform(0.07, 0.17, m)
        z = FAN.z + rr * np.sin(w)
        ok = z < lev(q) - 0.07
        bag[0] += list(np.full(m, q)[ok])
        bag[1] += list(np.stack([np.full(m, FAN.x + 0.02), FAN.y + rr * np.cos(w), z], 1)[ok])
        bag[2] += list(np.stack([rs.uniform(1.1, 2.2, m), -1.0 * np.sin(w) * rr / 0.17 - 0.30, np.minimum(0.10, 1.0 * np.cos(w) * rr / 0.17)], 1)[ok])
        bag[3] += list(rs.uniform(0.0018, 0.0060, m)[ok])
        bag[4] += list(rs.uniform(0.25, 0.55, m)[ok])
    nature.spray(s, "x_bub", s.mark((0.80, 0.95, 1.0), 0.9), s.col, *bag, [(prop, c3)], g=-0.1, stretch=0.0, drag=2.2, sub=2)
    s.flow("push", [(-0.14, near - 0.02, 0.76), (0.62, near - 0.02, 0.76)], prop + 0.1, bite - 0.05, n=4, size=0.085, speed=1.3, color=(0.75, 0.95, 1.0), up=(0, -1, 0), strength=1.1)
    s.flow("past", [(-1.60, near - 0.02, 0.76), (-0.92, near - 0.02, 0.74), (-0.74, near - 0.02, 0.62), (-0.70, near - 0.02, 0.36)], cK - 0.3, stop + 0.05, n=4, size=0.075, speed=1.5,
           color=(0.75, 0.95, 1.0), up=(0, -1, 0), strength=1.1)

    # glass
    X = [(cA - 0.01, 0), (cA, 1.0), (c2 - 0.01, 1.0), (c2, 1.24), (c3 - 0.01, 1.24), (c3, 1.12), (cB - 0.01, 1.12), (cB, 0), (c4 - 0.01, 0), (c4, 1.0), (cS - 0.01, 1.0), (cS, 0),
         (cK - 0.01, 0), (cK, 1.12), (c5 - 0.01, 1.12), (c5, 0)]
    solid = ["anc_radiator", "eng_engine"]
    s.xray("car", [k for k, n in s.nodes.items() if n.parent is None and k not in HARDTOP + DOORS + solid + ["anc_battery", "anc_air_cleaner"]], [(a, v * 1.35) for a, v in X], k=0.6)
    s.xray("shroud", ["anc_fan_shroud", "anc_battery", "anc_air_cleaner"], [(a, 2.0 if v else 0.0) for a, v in X], k=0.6)
    s.glow("cap", ["eng_distributor"], [(0, 0), (ig - 0.10, 0), (ig + 0.05, 1.0), (cB - 0.01, 1.0), (cB, 0.0), (end, 0)], color=RED, power=0.8)

    a1, a2 = t(1, "air") - 0.10, c2
    for i, (y, z) in enumerate(((-0.17, 0.95), (0.08, 0.95), (-0.17, 0.76))):
        s.flow(f"air{i}", [(-1.25, y * 1.3, z), (-0.50, y, z), (-0.30, y, z), (-0.10, y * 1.25 - 0.05, z + 0.04), (0.25, y * 1.7 - 0.14, z + 0.10), (0.60, y * 1.8 - 0.16, z + 0.12)],
               a1, a2, n=7, size=0.085, speed=1.7, color=(0.85, 0.93, 1.0), strength=1.0)
    s.arrow("fwd", (-0.185, -0.10, 1.022), (-0.345, -0.10, 1.022), fwd - 0.15, bite + 0.1, width=0.032, color=RED, up=(0, -0.95, 0.3), strength=1.15)
    s.tag("THIS FAN", cA + 0.06, wreck + 0.05, FAN + Vector((0, -0.13, 0.09)), side="right", dy=150)
    s.tag("RADIATOR", wreck + 0.15, c1 - 0.06, (-0.335, -0.235, 0.90), side="left", dy=-120)
    s.tag("RADIATOR", t(1, "pulls"), t(1, "engine") - 0.15, (-0.335, -0.235, 0.92), side="left", dy=-150)
    s.tag("RADIATOR", t(2, "blades") - 0.05, bite - 0.1, (-0.335, -0.235, 0.92), side="left", dy=-120)
    s.tag("COOLANT", bite + 0.05, c3 - 0.05, (-0.27, -0.10, 1.005), side="right", dy=-150)
    s.tag("ENGINE", t(1, "engine") - 0.1, c2 - 0.05, (0.10, -0.16, 0.95), side="right", dy=-230)
    s.tag("IGNITION", ig - 0.10, t(3, "can") - 0.05, CAP + Vector((0, 0, 0.03)), side="right", dy=-260)
    s.stamp("IN WATER", t(2, "water") - 0.05, fwd - 0.15, "amber", "THE FAN BECOMES A PROPELLER")
    s.stamp("ENGINE DEAD", cB, c4 - 0.08, "red")
    s.stamp("FIX 1", t(4, "take") - 0.05, cS - 0.05, "green", "FAN BELT OFF, SHORT CROSSING ONLY")
    s.stamp("FIX 2", t(4, "hang") - 0.05, stop - 0.14, "green", "A SHEET KEEPS THE WAVE OUT")
    s.stamp("STOPPED", stop + 0.08, t(5, "middle") + 0.16, "red", "THE WATER RUNS IN")
    s.labels["button_at"] = t(5, "middle") + 0.36
    s.tag("FAN STOPS", off + 0.42, cS - 0.05, FAN + Vector((0, -0.10, -0.08)), side="right", dy=190)
    s.tag("DRY FAN", cK + 0.12, stop, FAN + Vector((0.0, -0.10, 0.10)), side="right", dy=-130)

    # the sheet: over the edge of the bonnet, down in front of the grille
    prof = [(-0.12, 1.128), (-0.30, 1.112), (-0.425, 1.085), (-0.492, 1.03), (-0.512, 0.92), (-0.520, 0.80), (-0.526, 0.68), (-0.530, 0.60)]
    dense = [Vector((prof[k][0] + (prof[k + 1][0] - prof[k][0]) * u, prof[k][1] + (prof[k + 1][1] - prof[k][1]) * u)) for k in range(len(prof) - 1) for u in np.linspace(0, 1, 30, endpoint=False)]
    dense.append(Vector(prof[-1]))
    for _ in range(12):                                      # no corners
        dense = [dense[0]] + [(a + b * 2 + c) / 4 for a, b, c in zip(dense, dense[1:], dense[2:])] + [dense[-1]]
    arc = np.concatenate([[0], np.cumsum([(b - a).length for a, b in zip(dense, dense[1:])])])
    L = arc[-1]
    on = lambda q: Vector((np.interp(q, arc, [d.x for d in dense]), np.interp(q, arc, [d.y for d in dense])))  # noqa: E731
    m, n = 48, 44

    def hung(p):
        """The sheet with the share p of its length let down; the rest is a roll that lies on the outside."""
        T = (on(min(L, p * L + 0.01)) - on(p * L - 0.01)).normalized()
        out = Vector((T.y, -T.x))
        R0 = 0.044 * math.sqrt(max(0.0, 1 - p)) + 0.010
        C = on(p * L) + out * 0.014
        g = []
        for j in range(m + 1):
            y = -0.66 + 1.32 * j / m
            for i in range(n + 1):
                lo = i / n
                q = lo * L
                if q <= p * L + 1e-9:
                    d = on(q)
                    k = p ** 4
                    fold = k * (0.016 * lo * math.sin(y * 17 + 0.8 * math.sin(y * 5) + lo * 1.5) + 0.006 * lo * math.sin(y * 41))
                    g.append((d.x - 0.012 - abs(fold) * 1.2 - 0.004, y * (1 - 0.03 * lo * k), d.y + 0.004 + 0.012 * lo * k * math.cos(y * 17)))
                else:
                    w = (q - p * L) / R0
                    r0 = R0 * (1 - 0.35 * (q - p * L) / max(1e-6, (1 - p) * L))
                    d = C + out * R0 + T * (r0 * math.sin(w)) - out * (r0 * math.cos(w))
                    g.append((d.x, y, d.y))
        return g
    bm = bmesh.new()
    vs = [bm.verts.new(p) for p in hung(1.0)]
    for j in range(m):
        for i in range(n):
            a = j * (n + 1) + i
            bm.faces.new((vs[a], vs[a + n + 1], vs[a + n + 2], vs[a + 1]))
    sheet = s.obj("tarp", bm, s.mat("tarp_green", (0.05, 0.36, 0.10), 0.62), smooth=True)
    sheet.shape_key_add(name="Basis")
    s0 = t(4, "hang") - 0.02
    zap = s.mark((1.0, 0.80, 0.15), 3.0)
    for i in range(3):
        bm = bmesh.new()
        pts, w = [], rs.uniform(0, 6.28)
        for k in range(7):
            r = 0.030 + 0.016 * k
            pts.append(Vector((r * math.cos(w) + rs.uniform(-0.012, 0.012), r * math.sin(w) + rs.uniform(-0.012, 0.012), 0.02 + rs.uniform(-0.012, 0.012) + 0.006 * k)))
        _chain(bm, pts, 0.0036)
        ob = s.obj(f"x_zap{i}", bm, zap, smooth=True)
        beat = [t(3, "ignition") + 0.10 + 0.134 * k for k in range(9) if k % 3 == i and k != 7]
        s.poses(ob, lambda t, beat=beat: (CAP, Quaternion(), 1.0 if any(b <= t < b + 0.10 for b in beat) else 1e-3), ig, cB - 0.02, fade=0.01)
        s.hides.append(([ob], 0.0, ig))
    f0, steps = int(round(s0 * 30)) + 1, 18
    for i in range(steps):                                   # one shape a frame: it rolls off the bonnet and down the grille
        u = i / steps
        ks = sheet.shape_key_add(name=f"roll{i}")
        for d, p in zip(ks.data, hung(0.24 + 0.76 * (u * u * (3 - 2 * u)))):
            d.co = p
        for f, v in ((f0 + i - 1, 1.0 if i == 0 else 0.0), (f0 + i, 1.0), (f0 + i + 1, 0.0)):
            ks.value = v
            ks.keyframe_insert("value", frame=f)
    s.poses(sheet, posed(s.gdelta), cS - 0.3, end + 1, fade=0.01)
    s.hides.append(([sheet], 0.0, cS))
    sheet.hide_render = True                                 # poses() shows it from its own first key on
    sheet.keyframe_insert("hide_render", frame=int(round((cS - 0.3) * 30)) + 1)

    s.finish_of("radiator_core", 0.45, color=(0.20, 0.25, 0.30), metal=0.3)
    s.sfx("whoosh", 0.02, 0.5, size=1.0)
    s.sfx("land", 0.30, size=1.0)
    s.sfx("whoosh", 0.4, 1.3, size=1.0)
    s.sfx("ratchet", wreck + 0.18, size=1.0)
    s.sfx("land", wreck + 0.16, size=0.9)
    s.sfx("whoosh", a1, a2, size=0.6)
    s.sfx("whoosh", t(2, "water"), t(2, "propeller"), size=0.7)
    s.sfx("sub", fwd, bite, size=0.8)
    s.sfx("land", bite, size=1.0)
    s.sfx("ratchet", bite + 0.05, size=1.0)
    s.sfx("whoosh", c3, die, size=0.8)
    s.sfx("release", die, size=0.9)
    s.sfx("sub", cB, c4, size=0.8)
    s.sfx("release", off, size=0.8)
    s.sfx("whoosh", s0, s0 + 0.4, size=0.7)
    s.sfx("whoosh", go + 0.2, stop, size=0.9)
    s.sfx("land", stop + 0.05, size=0.9)
    s.sfx("release", stop + 0.35, size=0.8)
    s.sfx("sub", stop, end, size=0.7)

    s.sway = 0.5
    s.light = [(0, 0.45), (cA - 0.01, 0.45), (cA, 0.30), (cB - 0.01, 0.30), (cB, 0.45), (c4 - 0.01, 0.45), (c4, 0.30), (cS - 0.01, 0.30), (cS, 0.45), (cK - 0.01, 0.45), (cK, 0.30), (c5 - 0.01, 0.30), (c5, 0.45), (end, 0.45)]
    A0 = Vector((0.2, 0.0, 0.78))
    s.follow = lambda t: s.gdelta(t) @ A0 - A0
    G = Vector((-0.30, -0.06, 0.83))
    s.cam(0.0, -152, 12, 5.2, (0.25, 0.0, 1.31), lens=40)
    s.cam(cA - 0.02, -147, 14, 4.9, (0.15, 0.0, 1.38), lens=40)
    s.cam(cA, -62, 24, 1.10, G, lens=45, cut=True)
    s.cam(wreck + 0.3, -56, 26, 0.86, G, lens=45)
    s.cam(c1 - 0.02, -52, 28, 0.82, G, lens=45)
    s.cam(c1, -80, 20, 2.1, (-0.25, -0.05, 0.86), lens=45, cut=True)
    s.cam(c2 - 0.02, -68, 23, 1.7, (-0.15, -0.05, 0.86), lens=45)
    s.cam(c2, -74, 18, 1.9, (-0.24, -0.05, 0.82), lens=45, cut=True)
    s.cam(t(2, "propeller"), -78, 12, 1.45, (-0.20, -0.05, 0.85), lens=45)
    s.cam(t(2, "blades") - 0.10, -80, 12, 1.35, (-0.20, -0.05, 0.85), lens=45)
    s.cam(fwd - 0.05, -80, 14, 0.92, (-0.25, -0.05, 0.87), lens=45)
    s.cam(bite - 0.08, -80, 14, 0.90, (-0.25, -0.05, 0.87), lens=45)
    s.cam(bite + 0.45, -60, 24, 0.84, G, lens=45)
    s.cam(c3 - 0.02, -52, 28, 0.78, G, lens=45)
    s.cam(c3, 84, 32, 1.05, (-0.20, 0.0, 0.88), lens=45, cut=True)
    s.cam(ig, 100, 34, 0.95, (0.25, 0.10, 0.88), lens=45)
    s.cam(t(3, "engine"), 102, 34, 0.98, (0.24, 0.10, 0.88), lens=45)
    s.cam(cB - 0.02, 86, 28, 1.80, (-0.02, 0.02, 0.86), lens=45)
    s.cam(cB, -140, 13, 6.2, (0.6, 0, 0.85), lens=40, cut=True)
    s.cam(c4 - 0.02, -136, 14, 5.8, (0.6, 0, 0.85), lens=40)
    s.cam(c4, -58, 20, 0.95, (-0.22, -0.04, 0.78), lens=45, cut=True)
    s.cam(cS - 0.02, -64, 20, 1.50, (-0.20, -0.20, 0.86), lens=45)
    s.cam(cS, -156, 13, 3.4, (-0.20, 0, 0.84), lens=40, cut=True)
    s.cam(go, -152, 12, 3.5, (-0.15, 0, 0.82), lens=40)
    s.cam(cK - 0.02, -148, 11, 4.4, (0.10, 0, 0.84), lens=40)
    s.cam(cK, -93, 7, 2.40, (-0.42, -0.10, 0.87), lens=45, cut=True)
    s.cam(c5 - 0.02, -92, 8, 2.15, (-0.38, -0.10, 0.88), lens=45)
    s.cam(c5, -146, 15, 5.4, (0.36, 0, 1.16), lens=40, cut=True)
    s.cam(end, -150, 14, 5.2, (0.30, 0.0, 1.20), lens=40)


# ------------------------------------------------------------------------------------------------
def soft_tyre(s, c, defl, ob=None, hub_at=None):
    """The real tyre stands on a flat patch: defl(t) metres of sag. A deformer that does not turn with the wheel.
    With ob and hub_at (t -> matrix of its middle, unspun) it works on a loose tyre."""
    x, y = WHEELS[c]
    ob, c = ob or bpy.data.objects[f"wheel_{c}_tyre"], c + ("_loose" if ob else "")
    hub = bpy.data.objects.new(f"hub_{c}", None)
    s.scene.collection.objects.link(hub)
    s.poses(hub, posed(hub_at or (lambda t: s.gdelta(t) @ Matrix.Translation((x, y, R_W)))), -1, s.dur + 1)
    g = bpy.data.node_groups.new(f"soft_{c}", "GeometryNodeTree")
    g.interface.new_socket("Geometry", in_out="INPUT", socket_type="NodeSocketGeometry")
    g.interface.new_socket("Geometry", in_out="OUTPUT", socket_type="NodeSocketGeometry")
    N, K = g.nodes, g.links

    def math_(op, a, b=None, c_=None):
        n = N.new("ShaderNodeMath")
        n.operation = op
        for sock, v in zip(n.inputs, (a, b, c_)):
            if v is None:
                continue
            if isinstance(v, (int, float)):
                sock.default_value = v
            else:
                K.new(v, sock)
        return n.outputs[0]
    gi, go = N.new("NodeGroupInput"), N.new("NodeGroupOutput")
    info = N.new("GeometryNodeObjectInfo")
    info.transform_space = "RELATIVE"
    info.inputs["Object"].default_value = hub
    inv = N.new("FunctionNodeInvertMatrix")
    K.new(info.outputs["Transform"], inv.inputs[0])
    pos = N.new("GeometryNodeInputPosition")
    to = N.new("FunctionNodeTransformPoint")
    K.new(pos.outputs[0], to.inputs[0])
    K.new(inv.outputs[0], to.inputs[1])
    sep = N.new("ShaderNodeSeparateXYZ")
    K.new(to.outputs[0], sep.inputs[0])
    X, Y, Z = sep.outputs
    d = N.new("ShaderNodeValue")
    s.key_value(d.outputs[0], defl, g)
    d = d.outputs[0]
    z1 = math_("MAXIMUM", Z, math_("SUBTRACT", d, R_W))
    r = math_("SQRT", math_("ADD", math_("MULTIPLY", X, X), math_("MULTIPLY", Z, Z)))
    q = math_("DIVIDE", math_("SUBTRACT", r, 0.29), 0.075)
    prof = math_("MAXIMUM", math_("SUBTRACT", 1.0, math_("MULTIPLY", q, q)), 0.0)
    u = math_("DIVIDE", math_("ADD", Z, 0.30), 0.13)
    v = math_("DIVIDE", X, 0.20)
    w = math_("EXPONENT", math_("MULTIPLY", -1.0, math_("ADD", math_("MULTIPLY", u, u), math_("MULTIPLY", v, v))))
    y1 = math_("MULTIPLY", Y, math_("ADD", 1.0, math_("MULTIPLY", math_("MULTIPLY", d, 6.5), math_("MULTIPLY", w, prof))))
    com = N.new("ShaderNodeCombineXYZ")
    for a, b in zip((X, y1, z1), com.inputs):
        K.new(a, b)
    bk = N.new("FunctionNodeTransformPoint")
    K.new(com.outputs[0], bk.inputs[0])
    K.new(info.outputs["Transform"], bk.inputs[1])
    sp = N.new("GeometryNodeSetPosition")
    K.new(gi.outputs[0], sp.inputs["Geometry"])
    K.new(bk.outputs[0], sp.inputs["Position"])
    K.new(sp.outputs[0], go.inputs[0])
    ob.modifiers.new("soft", "NODES").node_group = g


def sand(s):
    """Tyre pressure: wheels that bury themselves, a patch that grows from 19 to 33 cm, a car that floats out, a tyre that leaves its rim."""
    t, end = s.t, s.dur
    brighten(s)
    s.hide(HARDTOP + DOORS, 0.0, None)
    cA = on_frame(t(0, "let") - 0.05)                        # digging in | the valve
    c1 = on_frame(t(1) - 0.06)                               # the hall: a hard tyre
    cD = on_frame(t(1, "so") - 0.04)                         # it digs
    c2 = on_frame(t(2) - 0.06)                               # soft
    c3 = on_frame(t(3) - 0.06)                               # the test
    c4 = on_frame(t(4) - 0.06)                               # out of the sand
    c5 = on_frame(t(5) - 0.06)                               # pump
    c6 = on_frame(t(5, "at") - 0.05)                         # at speed
    cF = on_frame(end - 0.80)                                # stuck again: the first frame
    WX, WY = WHEELS["RL"]
    land = nature.build(s, "dunes", [(-1, c1), (cD, c2), (c4, c5), (cF, end + 1)], bumps=[(WX + 0.62, -0.72, 0.34, 0.13), (WX + 0.62, 0.72, 0.34, 0.13)])
    out = t(4, "same") + 0.15
    run = pieces([(-9, c4, 0.0), (c4, c5, lambda t: 0.0 if t < out else -1.15 * (t - out) ** 2 if t < out + 1.3 else -1.94 - 2.99 * (t - out - 1.3)), (c5, c6, 0.0),
                  (c6, cF, lambda t: 6.0 - 6.2 * (t - c6) if t < t_off + 0.5 else 6.0 - 6.2 * (t_off + 0.5 - c6) - 2.2 * (1 - math.exp(-(t - t_off - 0.5) * 2.8))), (cF, 99, 0.0)])
    t_off = t(5, "off") - 0.04
    down = lambda t: 2.8 * ease(t, t_off + 0.12, 0.20) if t < cF else 0.0              # the corner falls on its rim  # noqa: E731
    s.all_turn((0, -0.705, 0), Vector((2.285, 1.41, 0)).normalized(), lambda t: down(t))
    s.all_move(lambda t: Vector((run(t) if c6 <= t < cF else 0.0, 0, 0)))
    stop = t(0, "dig") + 0.10
    slip = pieces([(-9, cA, lambda t: -5.2 * min(t, stop) - 0.5 * (1 - math.exp(-max(0.0, t - stop) * 8))), (cA, cD, 0.0), (cD, c2, lambda t: -6.0 * (t - cD)), (c2, cF, 0.0), (cF, 99, lambda t: -5.2 * (t - end))])
    hard, soft = 0.0124, 0.0400
    defl = s_track([(-1, hard), (cA + 0.30, hard), (c1 - 0.10, 0.056), (c1 - 0.01, 0.056), (c1, hard), (t(2, "go"), hard), (t(2, "soft") + 0.40, 0.034), (t(2, "grows") + 0.10, soft), (c3 - 0.01, soft),
                    (c3, hard), (t(3, "to") + 0.05, hard), (t(3, "thirty-three") + 0.10, soft), (c4 - 0.01, soft), (c4, 0.050), (c5 - 0.01, 0.050), (c5, 0.085),
                    (t(5, "pump") + 0.05, 0.085), (t(5, "road") + 0.05, hard), (c6 - 0.01, hard), (c6, 0.074), (t(5, "overheat"), 0.084), (t_off, 0.088), (t_off + 0.3, 0.10), (cF - 0.01, 0.10), (cF, hard), (end, hard)])
    # the back of the car goes down as the wheels dig
    dig = s_track([(-1, 0.02), (0, 0.05), (stop, 0.20), (cA - 0.01, 0.20), (cA, 0.12), (c1, 0.12), (cD - 0.01, 0.035), (cD, 0.05), (c2, 0.19), (c4, 0.19), (out, 0.19), (out + 0.35, 0.13), (out + 1.0, 0.0), (cF - 0.01, 0.0), (cF, 0.03), (end, 0.05)])
    here = lambda t: 1.0 if land.on(t) else 0.0  # noqa: E731
    s.all_turn((0, 0, R_W), Y_AX, lambda t: here(t) * math.degrees(math.atan2(dig(t), 2.285)))
    s.all_move(lambda t: Vector((0, 0, -defl(t) + 0.012 * here(t))))
    shake = lambda t: 0.006 * math.sin(t * 55) * (1.0 if (t < stop or cD <= t < c2 or t >= cF) else 0.0)  # noqa: E731
    s.all_move(lambda t: Vector((0, 0.4 * shake(t + 0.3), shake(t))))
    land.drive(run)
    wheels_roll(s, lambda t: run(t) + slip(t))
    for c in WHEELS:
        soft_tyre(s, c, defl)
    # the tyre that has left its rim: rolls on, leans out, lies down; its lowest point is always on the floor
    s.hides.append((s.meshes(["wheel_RL_tyre"]), t_off, cF))
    loose = baked(s, "tyre_loose", "wheel_RL_tyre", s.mat("tyre_hot", (0.70, 0.045, 0.008), 0.6, 0, 0.12))
    hub0 = Vector((WX, WY, R_W))
    ro, wo = max(math.hypot(v.co.x - WX, v.co.z - R_W) for v in loose.data.vertices), max(abs(v.co.y - WY) for v in loose.data.vertices)

    for v in loose.data.vertices:                            # the bead stretches over the lip of the rim (0.211)
        r = math.hypot(v.co.x - WX, v.co.z - R_W)
        if r < 0.217:
            v.co.x, v.co.z = WX + (v.co.x - WX) * 0.217 / r, R_W + (v.co.z - R_W) * 0.217 / r
    sag = lambda t: 0.088 * (1.0 - _soft((t - t_off - 0.10) / 0.30))  # noqa: E731  it is still squashed while it slips off

    def middle(t):
        u = max(0.0, t - t_off)
        go = _soft(u / 0.24)
        lean = math.radians(min(90.0, 9.0 * go + 14.0 * u * go + 150.0 * max(0.0, u - 0.20) ** 2.0))
        x = run(t) + 0.10 * u
        c = Vector((WX + x, WY - 0.17 * go - 0.55 * u * go, (ro - sag(t)) * math.cos(lean) + wo * math.sin(lean) + 0.04 * abs(math.sin(u * 9.0)) * math.exp(-u * 4) * go))
        # lean > 0: the top goes away from the car (towards -Y)
        return Matrix.Translation(c) @ Matrix.Rotation(-0.35 * u, 4, "Z") @ Matrix.Rotation(lean, 4, "X")
    rolling = lambda t: middle(t) @ Matrix.Rotation((run(t) + 0.10 * max(0.0, t - t_off) - run(t_off)) / ro, 4, "Y") @ Matrix.Translation(-hub0)  # noqa: E731
    soft_tyre(s, "RL", sag, loose, middle)
    s.poses(loose, posed(rolling), t_off, cF - 0.02, fade=0.01)
    s.hides.append(([loose], 0.0, t_off))

    # the tracks: what is behind the car is there from the start, the rest comes out from under the front wheels
    rut = s.mat("n_rut", (0.27, 0.160, 0.080), 0.95)
    step_ = 0.24
    for k in range(-42, 34):
        xa = k * step_
        if xa > WX + 5.2:
            continue
        bm = bmesh.new()
        for sy in (-1, 1):
            for q in range(4):                               # lugs: a bar, a gap
                x0 = xa + q * step_ / 4
                for y0, y1, x1 in ((-0.080, 0.080, x0 + step_ / 4 * 0.55), (-0.080, -0.052, x0 + step_ / 4), (0.052, 0.080, x0 + step_ / 4)):
                    c = np.array([(x0, sy * 0.705 + y0), (x1, sy * 0.705 + y0), (x1, sy * 0.705 + y1), (x0, sy * 0.705 + y1)])
                    z = land.h(c[:, 0], c[:, 1])
                    bm.faces.new([bm.verts.new((p[0], p[1], h + 0.006)) for p, h in zip(c, z)])
        ob = s.obj(f"rut_{k + 50}", bm, rut)
        ob.visible_shadow = False
        for a, b in ((c1, cD), (c2, c4), (c5, cF)):
            s.hides.append(([ob], a, b))
        if xa < 0.0:
            came = next((q for q in np.arange(c4, c5, 1 / 60.0) if run(q) <= xa), None)
            s.hides.append(([ob], 0.0, float(came) if came else end + 1))
            s.hides.append(([ob], cF, end + 1))

    # sand off the back wheels
    rs = np.random.RandomState(7)
    bag = [[], [], [], [], []]
    for a, b, m in ((-0.5, stop, 230), (cD - 0.35, c2, 210), (out + 0.02, out + 0.9, 60), (out + 0.9, c5, 14), (cF - 0.5, end + 0.05, 230)):
        for q in np.arange(a, b, 1 / 60.0):
            for sy in (-1, 1):
                x = WX + (run(q) if c4 <= q < c5 else 0.0) + 0.16
                g = float(land.h(np.array([x]), np.array([sy * 0.705]))[0])
                n = m if sy < 0 else m // 5
                bag[0] += list(q + rs.uniform(0, 1 / 60.0, n))
                bag[1] += list(np.stack([x + rs.uniform(-0.05, 0.16, n), sy * 0.705 + rs.uniform(-0.11, 0.11, n), g + rs.uniform(0.02, 0.10, n)], 1))
                k = 1.0 if m > 100 else 0.45
                bag[2] += list(np.stack([k * rs.uniform(1.6, 6.2, n), rs.normal(0, 0.45, n), k * rs.uniform(0.9, 5.2, n)], 1))
                bag[3] += list(0.0011 + 0.0050 * rs.uniform(0, 1, n) ** 5)
                bag[4] += list(rs.uniform(0.35, 0.95, n))
    nature.spray(s, "n_sand", s.mat("sand_grit", (0.62, 0.40, 0.21), 0.95), land.col, *bag, [(0, cA), (cD, c2), (out, c5), (cF, end + 1)], stretch=0.004, sub=0)

    # the shovel, and where it goes
    bm = bmesh.new()
    from why_dummy import _limb
    _limb(bm, Vector((0, 0, 0.24)), Vector((0, 0, 1.12)), 0.016, 0.016, 0)
    _limb(bm, Vector((0, -0.07, 1.12)), Vector((0, 0.07, 1.12)), 0.016, 0.016, 0)
    prof = [(-0.105, 0.26), (0.105, 0.26), (0.108, 0.10), (0.075, 0.02), (0.0, -0.02), (-0.075, 0.02), (-0.108, 0.10)]
    f0, f1 = [bm.verts.new((0.006 - 0.9 * y * y, y, z)) for y, z in prof], [bm.verts.new((-0.002 - 0.9 * y * y, y, z)) for y, z in prof]
    fs = [bm.faces.new(f0), bm.faces.new(list(reversed(f1)))] + [bm.faces.new((f0[i], f1[i], f1[(i + 1) % 7], f0[(i + 1) % 7])) for i in range(7)]
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    for f in fs:
        f.material_index = 1
    shovel = s.obj("shovel", bm, s.mat("ash", (0.52, 0.30, 0.13), 0.6))
    shovel.data.materials.append(s.mat("spade", (0.72, 0.045, 0.02), 0.45))
    fly = t(0, "dont") - 0.03

    def spade(t):                                            # it stands in the sand, beside the wheel; "don't": away with it
        u = max(0.0, t - fly) if t < cA else 0.0
        P = Vector((WX + 0.98 + 0.9 * u, -1.00 - 0.2 * u, float(land.h(np.array([WX + 0.98]), np.array([-1.0]))[0]) - 0.17 + 6.4 * u - 4.9 * u * u))
        return Matrix.Translation(P) @ Matrix.Rotation(math.radians(9 - 620 * u), 4, "Y") @ Matrix.Rotation(math.radians(-46), 4, "Z")
    s.poses(shovel, posed(spade), -1, end + 1, fade=0.01)
    s.hides.append(([shovel], cA, cF))

    drv = Driver(s, lambda t: 0.0)
    drv.play()
    parts = list(drv.body.obs) + [o for h in drv.hands.values() for o in [q[0] for q in h["obs"]] + h["limbs"] + h["joints"]]
    for a, b in ((c1, cD), (c2, c4), (c5, cF)):
        s.hides.append((parts, a, b if b else end + 1))

    # air
    va = bpy.data.objects["wheel_RL_valve_cap"]
    V = sum((va.matrix_world @ v.co for v in va.data.vertices), Vector()) / len(va.data.vertices)
    print("[sand] valve", [round(q, 3) for q in V])
    s.hide(["mesh:wheel_RL_valve_cap"], cA + 0.2, c1)
    at = lambda q: s.world_delta("wheel_RL", q) @ V  # noqa: E731
    q = np.arange(cA + 0.22, c1, 1 / 480.0)                  # the hiss: a jet of blue dots out of the valve
    n = len(q)
    knots = np.arange(cA, c1 + 0.05, 1 / 30.0)
    way = np.array([at(k) for k in knots])
    jet = np.stack([np.interp(q, knots, way[:, i]) for i in range(3)], 1)
    nature.spray(s, "n_hiss", s.mat("hiss", (0.03, 0.42, 0.80), 0.4, 0, 0.8), land.col, q, jet + rs.normal(size=(n, 3)) * 0.003,
                 np.stack([0.75 + rs.normal(0, 0.16, n), -0.9 + rs.normal(0, 0.16, n), 0.75 + rs.normal(0, 0.16, n)], 1), rs.uniform(0.0022, 0.0060, n), rs.uniform(0.25, 0.42, n),
                 [(cA, c1)], g=0.0, stretch=0.012)
    # the pump: a hose on the valve, the air goes through it in lumps
    lift = lambda t: at(t) - at(c6 - 0.05)  # noqa: E731
    P1 = at(c6 - 0.05)
    bz = [P1 + Vector((0.0, -0.012, 0.0)), P1 + Vector((0.02, -0.20, 0.03)), Vector((P1.x + 0.10, P1.y - 0.34, 0.02)), Vector((P1.x + 0.75, P1.y - 0.36, 0.018))]

    def hose_at(k, t=None):
        w = [(1 - k) ** 3, 3 * k * (1 - k) ** 2, 3 * k * k * (1 - k), k ** 3]
        v = sum((b_ * w_ for b_, w_ in zip(bz, w)), Vector())
        return v if t is None else v + lift(t) * (1 - k) ** 2
    NH, MH = 48, 14

    def tube(t):
        out_ = []
        for i in range(NH + 1):
            k = i / NH
            a_t, b_t = hose_at(max(0.0, k - 0.01), t), hose_at(min(1.0, k + 0.01), t)
            d_ = (b_t - a_t).normalized()
            e1 = d_.cross(Vector((0.3, 0.2, 1.0))).normalized()
            e2 = d_.cross(e1)
            r_ = 0.016 if k < 0.07 else 0.0105
            out_ += [hose_at(k, t) + (e1 * math.cos(j * math.tau / MH) + e2 * math.sin(j * math.tau / MH)) * r_ for j in range(MH)]
        return out_
    bm = bmesh.new()
    vs = [bm.verts.new(v) for v in tube(c6 - 0.05)]
    for i in range(NH):
        for j in range(MH):
            bm.faces.new((vs[i * MH + j], vs[i * MH + (j + 1) % MH], vs[(i + 1) * MH + (j + 1) % MH], vs[(i + 1) * MH + j]))
    bm.faces.new(vs[:MH])
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    hose = s.obj("hose", bm, s.mat("hose_blue", (0.01, 0.20, 0.42), 0.45), smooth=True)
    hose.shape_key_add(name="Basis")
    low = hose.shape_key_add(name="low")
    for d_, v in zip(low.data, tube(c5 + 0.05)):
        d_.co = v
    full = lift(c5 + 0.05).length or 1.0
    for f in range(int(c5 * 30) - 1, int(c6 * 30) + 3):
        low.value = min(1.0, max(0.0, lift(f / 30).length / full))
        low.keyframe_insert("value", frame=f + 1)
    s.hides.append(([hose], 0.0, c5))
    s.hides.append(([hose], c6, end + 1))
    for i in range(5):
        bm = bmesh.new()
        bmesh.ops.create_icosphere(bm, subdivisions=3, radius=0.020)
        lump = s.obj(f"lump{i}", bm, s.mat("lump_cyan", (0.02, 0.55, 0.95), 0.4, 0, 0.9), smooth=True)

        def ride(t, i=i):
            k = 1.0 - ((t - c5) * 1.15 + i / 5) % 1.0
            return hose_at(k, t), Quaternion(), 1.0 if k > 0.06 else 0.01
        s.poses(lump, ride, c5, t(5, "road") + 0.12, fade=0.01)
        s.hides.append(([lump], 0.0, c5))
        s.hides.append(([lump], t(5, "road") + 0.12, end + 1))

    # the hall: a wheel of glass on its patch
    X = [(c1 - 0.01, 0), (c1, 1), (cD - 0.01, 1), (cD, 0), (c2 - 0.01, 0), (c2, 1), (c4 - 0.01, 1), (c4, 0)]
    s.xray("car", [k for k, n in s.nodes.items() if n.parent is None and k not in HARDTOP + DOORS + ["wheel_RL", "wheel_FL"]],
           [(a, v * 1.72) for a, v in X] + [(c5 - 0.01, 0), (c5, 1.35), (cF - 0.01, 1.35), (cF, 0), (end, 0)], k=0.6)
    s.xray("wheel", ["wheel_RL"], [(c1 - 0.01, 0), (c1, 0.30), (t(1, "stands"), 0.55), (cD - 0.01, 0.55), (cD, 0), (c2 - 0.01, 0), (c2, 0.12), (t(2, "patch") - 0.1, 0.12), (t(2, "grows") + 0.1, 0.60),
                                  (c4 - 0.01, 0.60), (c4, 0)], k=0.9)
    s.xray("front", ["wheel_FL"], [(a, v * 1.5) for a, v in X] + [(c5 - 0.01, 0), (c5, 1.2), (cF - 0.01, 1.2), (cF, 0), (end, 0)], k=0.6)
    amber = s.mat("patch_amber", (0.90, 0.17, 0.002), 0.8, 0, 0.55)
    white = s.mat("line_white", (0.9, 0.9, 0.9), 0.5, 0, 0.7)
    W2 = 0.088
    plate = s.flat("patch", [(0.5 - 0.06 * (1 - math.cos(q)) * 1.0, W2 * math.sin(q) * 1.0) for q in ()] or
                   [(x * 0.5, y * W2) for x, y in ((1, -0.78), (1, 0.78), (0.86, 1), (-0.86, 1), (-1, 0.78), (-1, -0.78), (-0.86, -1), (0.86, -1))], 0.002, amber)
    a_ = lambda t: 2 * math.sqrt(max(1e-6, R_W ** 2 - (R_W - defl(t)) ** 2))  # noqa: E731
    LEN = lambda t: a_(t) + (0.33 - a_soft) / (soft - hard) * (defl(t) - hard)  # noqa: E731
    a_soft = 2 * math.sqrt(R_W ** 2 - (R_W - soft) ** 2)
    print("[sand] patch", round(LEN(c1), 3), round(LEN(c3 - 0.1), 3))
    show = [(c1, cD), (c2, c4)]
    s.poses(plate, lambda t: (Vector((WX, WY, 0.003)), Quaternion(), (LEN(t), 1, 1)), c1, c4 - 0.02, fade=0.01)
    s.hides.append(([plate], cD, c2))
    s.hides.append(([plate], 0.0, c1))
    # what it was: a white frame that stays 19 cm long
    bm = bmesh.new()
    for x0, x1, y0, y1 in ((-0.100, -0.095, -W2 - 0.005, W2 + 0.005), (0.095, 0.100, -W2 - 0.005, W2 + 0.005), (-0.1, 0.1, -W2 - 0.005, -W2), (-0.1, 0.1, W2, W2 + 0.005)):
        vs = bmesh.ops.create_cube(bm, size=1.0)["verts"]
        bmesh.ops.transform(bm, matrix=Matrix.Translation(((x0 + x1) / 2, (y0 + y1) / 2, 0)) @ Matrix.Diagonal((x1 - x0, y1 - y0, 0.004, 1)), verts=vs)
    frame = s.obj("patch_was", bm, white)
    s.poses(frame, lambda t: (Vector((WX, WY, 0.011)), Quaternion(), 1.0), t(2, "go"), c4 - 0.02, fade=0.01)
    s.hides.append(([frame], 0.0, t(2, "go")))
    # a ruler beside the tyre
    YR = WY - 0.235
    bar = s.flat("ruler", [(-0.5, -0.007), (0.5, -0.007), (0.5, 0.007), (-0.5, 0.007)], 0.006, white)
    s.poses(bar, lambda t: (Vector((WX, YR, 0.008)), Quaternion(), (LEN(t), 1, 1)), c3, c4 - 0.02, fade=0.01)
    s.hides.append(([bar], 0.0, c3))
    for sx in (-1, 1):
        tick = s.flat(f"tick{sx}", [(-0.005, -0.04), (0.005, -0.04), (0.005, 0.14), (-0.005, 0.14)], 0.006, white)
        s.poses(tick, lambda t, sx=sx: (Vector((WX + sx * LEN(t) / 2, YR, 0.008)), Quaternion(), 1.0), c3, c4 - 0.02, fade=0.01)
        s.hides.append(([tick], 0.0, c3))
    n0, l0 = t(2, "not") - 0.10, t(2, "longer") - 0.10
    for sy in (-1, 1):
        s.arrow(f"wide{sy}", (WX, WY + sy * 0.10, 0.02), (WX, WY + sy * 0.34, 0.02), n0, l0 - 0.02, width=0.045, color=RED, grow=0.18)
        s.arrow(f"long{sy}", (WX + sy * 0.17, WY, 0.02), (WX + sy * 0.31, WY, 0.02), l0, c3 - 0.03, width=0.050, color=AMBER)
    bm = bmesh.new()                                         # not wider: crossed out, an X that faces the camera (flat on the floor it reads as a plus)
    eye = Vector((math.cos(math.radians(36)) * math.cos(math.radians(-60)), math.cos(math.radians(36)) * math.sin(math.radians(-60)), math.sin(math.radians(36))))
    right = Vector((0, 0, 1)).cross(eye).normalized()
    face = Matrix((right, eye.cross(right), eye)).transposed().to_4x4()
    for an in (-1, 1):
        cu = bmesh.ops.create_cube(bm, size=1.0)["verts"]
        bmesh.ops.transform(bm, matrix=face @ Matrix.Rotation(an * math.radians(45), 4, "Z") @ Matrix.Diagonal((0.20, 0.024, 0.008, 1)), verts=cu)
    no = s.obj("not_wider", bm, white)
    s.poses(no, lambda t: (Vector((WX, WY - 0.20, 0.02)) + eye * 0.12, Quaternion(), 1.0), n0 + 0.12, l0 - 0.02, fade=0.06)
    s.arrow("weight", (WX, WY - 0.02, 0.93), (WX, WY - 0.02, 0.755), t(1, "stands") - 0.05, cD - 0.03, width=0.06, color=RED, up=(0, -1, 0))

    heat = [(0, 0), (t(5, "can") - 0.05, 0), (t(5, "overheat") + 0.25, 1.0), (cF - 0.01, 1.0), (cF, 0), (end, 0)]
    s.paint("hot", ["wheel_RL_tyre"], heat, (0.70, 0.045, 0.008), rough=0.6, low=0.95)
    s.glow("hotg", ["wheel_RL_tyre"], [(a, 0.8 * v) for a, v in heat], color=RED, power=0.5)

    s.stamp("DON'T DIG", t(0, "dont") - 0.02, cA - 0.03, "red")
    s.tag("VALVE", cA + 0.10, c1 - 0.06, V, key="wheel_RL", side="right", dy=190)
    s.tag("SOFT TYRE", t(4, "more"), t(4, "ground") + 0.2, (WX + 0.235, WY - 0.105, R_W - 0.14), key=s.gdelta, side="right", dy=190)
    s.tag("TINY PATCH", t(1, "tiny") - 0.08, cD - 0.04, (WX + 0.085, WY - 0.05, 0.01), side="right", dy=-150)
    s.stamp("19 CM", t(3, "nineteen") - 0.05, t(3, "to") - 0.02, "amber", "40 PSI")
    s.stamp("33 CM", t(3, "thirty-three") - 0.02, c4 - 0.05, "green", "15 PSI")
    s.stamp("PUMP IT UP AGAIN", t(5, "pump") - 0.05, c6 - 0.05, "green")
    s.stamp("STILL SOFT", c6 + 0.05, t_off - 0.22, "red", "15 PSI ON THE ROAD")
    s.stamp("OFF THE RIM", t_off - 0.03, cF - 0.18, "red")

    s.labels["cap_end"] = cF
    s.labels["button_at"] = cF
    s.sfx("whoosh", 0.0, 0.9, size=1.0)
    s.sfx("sub", 0.1, stop, size=0.9)
    s.sfx("land", fly, size=0.8)
    s.sfx("whoosh", fly, fly + 0.3, size=0.7)
    s.sfx("whoosh", cA + 0.28, c1 - 0.1, size=1.0)
    s.sfx("whoosh", cD, c2, size=0.9)
    s.sfx("whoosh", t(2, "go"), t(2, "grows"), size=0.8)
    s.sfx("ratchet", n0, size=0.6)
    s.sfx("ratchet", l0, size=0.9)
    s.sfx("land", t(3, "nineteen"), size=0.6)
    s.sfx("land", t(3, "thirty-three"), size=0.9)
    s.sfx("whoosh", out, c5, size=0.8)
    s.sfx("whoosh", t(5), t(5, "road"), size=0.7)
    s.sfx("sub", c6, t_off, size=0.9)
    s.sfx("land", t_off + 0.12, size=1.0)
    s.sfx("land", t_off + 0.62, size=0.8)
    s.sfx("whoosh", cF, end, size=0.9)

    s.sway = 0.5
    s.light = [(0, 0.45), (c1 - 0.01, 0.45), (c1, 0.17), (cD - 0.01, 0.17), (cD, 0.45), (c2 - 0.01, 0.45), (c2, 0.17), (c4 - 0.01, 0.17), (c4, 0.45), (c5 - 0.01, 0.45), (c5, 0.40),
               (cF - 0.01, 0.40), (cF, 0.45), (end, 0.45)]
    s.follow = lambda t: Vector((run(t) * (0.5 if c4 <= t < c5 else 1.0), 0, 0.0))
    T = Vector((WX, WY, 0.0))
    H0 = T + Vector((-0.40, 0.25, 0.86))
    s.cam(0.0, -46, 7, 5.35, H0 + Vector((0, 0, 0.06)), lens=34)
    s.cam(cA - 0.02, -50, 7, 4.95, T + Vector((-0.36, 0.22, 0.90)), lens=34)
    s.cam(cA, -74, 7, 1.30, T + Vector((0.08, 0, 0.25)), lens=40, cut=True)
    s.cam(c1 - 0.02, -70, 6, 1.12, T + Vector((0.08, 0, 0.22)), lens=40)
    s.cam(c1, -66, 16, 2.55, T + Vector((0, 0, 0.44)), lens=45, cut=True)
    s.cam(t(1, "tiny"), -63, 24, 2.15, T + Vector((0, 0, 0.33)), lens=45)
    s.cam(cD - 0.02, -61, 25, 2.05, T + Vector((0, 0, 0.31)), lens=45)
    s.cam(cD, -58, 8, 1.7, T + Vector((0.12, 0, 0.30)), lens=38, cut=True)
    s.cam(c2 - 0.02, -55, 7, 1.5, T + Vector((0.12, 0, 0.26)), lens=38)
    s.cam(c2, -74, 5, 1.75, T + Vector((0, 0, 0.22)), lens=45, cut=True)
    s.cam(t(2, "patch") - 0.05, -70, 9, 1.55, T + Vector((0, 0, 0.18)), lens=45)
    s.cam(n0, -60, 36, 1.60, T + Vector((0.03, -0.04, 0.09)), lens=45)
    s.cam(c3 - 0.02, -58, 38, 1.60, T + Vector((0.03, -0.04, 0.08)), lens=45)
    s.cam(c3, -84, 36, 1.30, T + Vector((0, -0.06, 0.0)), lens=45, cut=True)
    s.cam(c4 - 0.02, -80, 38, 1.15, T + Vector((0, -0.06, 0.0)), lens=45)
    s.cam(c4, -47, 8, 3.7, T + Vector((-0.35, 0.20, 0.42)), lens=34, cut=True)
    s.cam(out + 0.5, -44, 10, 4.1, T + Vector((-0.35, 0.20, 0.42)), lens=34)
    s.cam(c5 - 0.02, -24, 16, 5.9, T + Vector((-0.30, 0.45, 0.45)), lens=34)
    s.cam(c5, -64, 13, 1.80, T + Vector((0.10, -0.05, 0.25)), lens=42, cut=True)
    s.cam(c6 - 0.02, -62, 12, 1.70, T + Vector((0.10, -0.05, 0.24)), lens=42)
    s.cam(c6, -50, 8, 2.1, T + Vector((-0.10, 0.05, 0.22)), lens=42, cut=True)
    s.cam(t_off, -48, 9, 1.9, T + Vector((-0.02, 0, 0.20)), lens=42)
    s.cam(cF - 0.02, -46, 13, 2.8, T + Vector((-0.10, -0.20, 0.10)), lens=42)
    s.cam(cF, -47, 7, 5.50, H0 + Vector((0, 0, 0.06)), lens=34, cut=True)
    s.cam(end, -46, 7, 5.35, H0 + Vector((0, 0, 0.06)), lens=34)


# ------------------------------------------------------------------------------------------------
SCENES = dict(thumb=thumb, sideways=sideways, clip=clip, river=river, sand=sand)
