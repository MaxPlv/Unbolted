"""Question Shorts: one odd detail of a car, the question in the first second, the answer in 20-27 s.

    blender -b build/defender.blend --factory-startup -P scripts/why.py -- --car defender --short seats
            [--render eevee|cycles] [--res 1080x1920] [--samples 64] [--frames a:b] [--step n]
            [--stills f1,f2] [--dir renders/why/<car>_<short>] [--labels ...json] [--out x.blend] [--list]

The narrator sets the clock: scripts/why_voice.py writes build/why/<car>_<short>_voice.json with the time of every
word, and the scene of a Short (scripts/<car>/why.py, one function each) hangs its moves on those words.
This file is the stage those functions play on: the model's scene graph and baking from animate.py, the camera
of shorts.py, plus what an explanation needs - x-ray bodies, glowing parts, arrows, holograms.
Captions, voice, effects and music are put on afterwards by scripts/why_overlay.py.
"""
import sys
import os
import re
import json
import math
import types
import argparse
import importlib

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)

import bpy  # noqa: E402
import bmesh  # noqa: E402
from mathutils import Vector, Quaternion, Matrix  # noqa: E402
import garage  # noqa: E402
import nature  # noqa: E402
import director as D  # noqa: E402
from why_track import Track  # noqa: E402


def load(name):
    """shorts.py and animate.py run main() on import: take the source without that last call."""
    path = os.path.join(HERE, name + ".py")
    with open(path) as f:
        src = f.read()
    src, n = re.subn(r"\n(?:if __name__ == [\"']__main__[\"']:\n[ \t]+)?main\(\)\s*\Z", "\n", src)
    if n != 1:
        raise SystemExit(f"[why] {name}.py no longer ends with main()")
    mod = types.ModuleType(name)
    mod.__file__ = path
    exec(compile(src, path, "exec"), mod.__dict__)
    return mod


SH = load("shorts")
A = SH.A
FPS = D.FPS
W, H = 1080, 1920
AMBER = (1.0, 0.42, 0.035)
CYAN = (0.16, 0.62, 0.85)
RED = (1.0, 0.045, 0.02)
Z = Vector((0, 0, 1))
QI = Quaternion()


def F(t):
    return int(round(t * FPS)) + 1


def clamp(u):
    return min(1.0, max(0.0, u))


EASE = dict(smooth=A.smooth, smoother=A.smoother, out=lambda u: 1 - (1 - u) ** 3, linear=lambda u: u,
            back=lambda u: A.back_out(u), into=lambda u: u * u)


class Stage:
    def __init__(self, car, name, voice, nodes, scene):
        self.car, self.name, self.V, self.nodes, self.scene = car, name, voice, nodes, scene
        self.dur = voice["dur"]
        self.ops, self.spins, self.globals = {}, {}, []
        self.cams = [[]]                                  # shots between cuts
        self.x, self.g, self.r = {}, {}, {}               # x-ray / glow / recolour groups
        self.mesh_x, self.mesh_g, self.mesh_r = {}, {}, {}
        self.hides, self.extras, self.mats = [], [], {}
        self.sway, self.follow = 1.2, None
        self.labels = dict(short=name, car=D.TITLE, title=voice["title"], hook=list(voice["hook"]), fps=FPS,
                           res=[W, H], lines=voice["lines"], tags=[], stamps=[], sfx=[], tease=list(voice.get("tease", [])))
        self.tags = []
        self.light = [(0.0, 0.35)]
        self.col = bpy.data.collections.new("Why")
        scene.collection.children.link(self.col)

    # ---- the clock ------------------------------------------------------------------------------
    def t(self, line, word=None, off=0.0, end=False):
        """Start (or end) of a line, or of a word in it: t(3, "belt")."""
        ln = self.V["lines"][line]
        if word is None:
            return (ln["t1"] if end else ln["t0"]) + off
        for w in ln["words"]:
            if re.sub(r"[^a-z0-9-]", "", w["w"].lower()) == word.lower():
                return (w["t1"] if end else w["t0"]) + off
        raise SystemExit(f"[why] no word {word!r} in line {line}: {ln['text']}")

    # ---- things that move -----------------------------------------------------------------------
    def slide(self, key, t0, t1, vec, ease="smoother"):
        self.ops.setdefault(key, []).append(("m", t0, t1, Vector(vec), EASE[ease]))

    def turn(self, key, t0, t1, pivot, axis, deg, ease="smoother"):
        self.ops.setdefault(key, []).append(("r", t0, t1, Vector(pivot), Vector(axis).normalized(), deg, EASE[ease]))

    def spin(self, key, pivot, axis, fn):
        """Degrees about an axis as a function of time (a Track or any callable)."""
        self.ops.setdefault(key, []).append(("s", Vector(pivot), Vector(axis).normalized(), fn))

    def drift(self, key, fn):
        """Offset (Vector) as a function of time."""
        self.ops.setdefault(key, []).append(("d", fn))

    def matrix_op(self, key, fn):
        """Any motion: fn(t) -> 4x4 about the rest pose, applied with the turns."""
        self.ops.setdefault(key, []).append(("x", fn))

    def all_turn(self, pivot, axis, fn):
        self.globals.append((Vector(pivot), Vector(axis).normalized(), fn))

    def all_move(self, fn):
        """The whole car rolls or jumps: fn(t) -> offset."""
        self.globals.append((None, None, fn))

    def delta(self, key, t):
        mv, rot = Vector(), Matrix.Identity(4)
        # an axle leaning on rough ground carries the wheel with its rolling and steering: such ops go last
        for op in sorted(self.ops.get(key, []), key=lambda op: op[0] == "x" and getattr(op[1], "last", False)):
            if op[0] == "m":
                mv += op[3] * op[4](clamp((t - op[1]) / max(1e-6, op[2] - op[1])))
            elif op[0] == "d":
                mv += Vector(op[1](t))
            elif op[0] == "x":
                rot = op[1](t) @ rot
            else:
                if op[0] == "r":
                    p, ax, deg = op[3], op[4], op[5] * op[6](clamp((t - op[1]) / max(1e-6, op[2] - op[1])))
                else:
                    p, ax, deg = op[1], op[2], op[3](t)
                rot = Matrix.Translation(p) @ Matrix.Rotation(math.radians(deg), 4, ax) @ Matrix.Translation(-p) @ rot
        return Matrix.Translation(mv) @ rot

    def world_delta(self, key, t):
        n, m = self.nodes[key], Matrix.Identity(4)
        while n is not None:
            m = self.delta(n.key, t) @ m
            if n.parent is None:
                m = self.gdelta(t) @ m
            n = n.parent
        return m

    def gdelta(self, t):
        g = Matrix.Identity(4)
        for p, ax, fn in self.globals:
            if p == "M":                                      # a whole pose: the car on rough ground (nature.py)
                g = fn(t) @ g
                continue
            if p is None:
                g = Matrix.Translation(Vector(fn(t))) @ g
                continue
            g = Matrix.Translation(p) @ Matrix.Rotation(math.radians(fn(t)), 4, ax) @ Matrix.Translation(-p) @ g
        return g

    # ---- camera ----------------------------------------------------------------------------------
    def cam(self, t, az, el, r, at, lens=45, y=0.45, fstop=None, cut=False):
        if cut:
            self.cams.append([])
        self.cams[-1].append(dict(t=t, az=az, el=el, r=r, tx=at[0], ty=at[1], tz=at[2], lens=lens, y=y,
                                  fstop=fstop if fstop is not None else (5.6 if r > 3 else 8.0 if r > 1.6 else 11.0)))

    def build_cam(self, n_frames):
        shots = []
        for s in self.cams:
            shots.append((s[0]["t"], {k: Track([(q["t"], q[k]) for q in s]) if len(s) > 1 else (lambda t, v=s[0][k]: v)
                                      for k in s[0] if k != "t"}))
        CB, focus = [None], [None]
        for f in range(1, n_frames + 2):
            t = (f - 1) / FPS
            tr = [q for q in shots if q[0] <= t + 1e-6][-1:] or shots[:1]
            st = {k: fn(t) for k, fn in tr[0][1].items()}
            if self.follow:                                   # the camera travels with something: follow(t) -> offset
                for k, v in zip(("tx", "ty", "tz"), self.follow(t)):
                    st[k] += v
            st["pitch"] = math.atan((st["y"] - 0.5) * 2 * 18.0 / st["lens"])
            CB.append(SH.basis(st, self.sway * math.sin(2 * math.pi * t / self.dur)))
            focus.append((st["r"], st["fstop"]))
        return CB, focus

    # ---- how things look ------------------------------------------------------------------------
    def meshes(self, keys, skip=()):
        out = []
        for k in ([keys] if isinstance(keys, str) else keys):
            if k.startswith("mesh:"):
                out.append(bpy.data.objects[k[5:]])
            else:
                out += [m for n in self.nodes[k].subtree() for m in n.meshes]
        bad = set(self.meshes(skip)) if skip else set()
        return [m for m in dict.fromkeys(out) if m not in bad]

    def both(self, obs):
        """A mesh that has been sawn comes with its two halves."""
        out = []
        for m in obs:
            out += [m] + [bpy.data.objects[m.name + q] for q in ("__cut", "__kept") if m.name + q in bpy.data.objects]
        return out

    def cut(self, group, keys, co, no, track, skip=(), face=(0.80, 0.16, 0.03), k=1.0):
        """A real section: parts are sawn along a plane (rest coordinates), the half on the side of the normal goes
        to glass and away with the track (as in xray), the other half stays and shows painted saw faces.
        The whole part is shown while the track is at 0, the two halves while it is not.
        Call it before glow / paint of the same parts; do not xray or hide them too."""
        co, no = Vector(co), Vector(no).normalized()
        red = self.mat(f"cut_face_{face}", face, 0.55)
        dg = bpy.context.evaluated_depsgraph_get()
        self.x[group] = (track, k)
        tr = Track(track)
        sawn = [tr((f - 1) / FPS) > 1e-3 for f in range(1, F(self.dur) + 2)]
        n = 0
        for ob in self.meshes(keys, skip):
            mw = ob.matrix_world
            d = [(mw @ Vector(c) - co).dot(no) for c in ob.bound_box]
            if max(d) <= 1e-5:
                continue
            if min(d) >= -1e-5:                              # wholly on the side that goes
                self.mesh_x[ob.name] = group
                continue
            me = bpy.data.meshes.new_from_object(ob.evaluated_get(dg), preserve_all_data_layers=True, depsgraph=dg)
            inv = mw.inverted()
            lc, ln = inv @ co, (mw.to_3x3().transposed() @ no).normalized()
            halves = []
            for keep in (True, False):
                bm = bmesh.new()
                bm.from_mesh(me)
                r = bmesh.ops.bisect_plane(bm, geom=bm.verts[:] + bm.edges[:] + bm.faces[:], dist=1e-6, plane_co=lc,
                                           plane_no=ln, clear_outer=keep, clear_inner=not keep)
                if keep:
                    edges = [e for e in r["geom_cut"] if isinstance(e, bmesh.types.BMEdge)]
                    f = bmesh.ops.triangle_fill(bm, use_beauty=True, use_dissolve=False, edges=edges, normal=ln)
                    for g in f["geom"]:
                        if isinstance(g, bmesh.types.BMFace):
                            g.material_index, g.smooth = max(1, len(me.materials)), False
                            if g.normal.dot(ln) < 0:
                                g.normal_flip()
                    # its own edges, or the smooth skin would bend the light on the saw face
                    bmesh.ops.split_edges(bm, edges=[e for e in edges if e.is_valid])
                q = bpy.data.meshes.new(ob.name + ("_kept" if keep else "_cut"))
                bm.to_mesh(q)
                bm.free()
                for m in me.materials or [None]:
                    q.materials.append(m)
                if keep:
                    q.materials.append(red)
                halves.append(q)
            for q, tail in zip(halves, ("__kept", "__cut")):
                o2 = bpy.data.objects.new(ob.name + tail, q)
                for c in ob.users_collection:
                    c.objects.link(o2)
                o2.parent = ob.parent
                o2.matrix_parent_inverse = ob.matrix_parent_inverse.copy()
                o2.matrix_basis = ob.matrix_basis.copy()
                if tail == "__cut":
                    self.mesh_x[o2.name] = group
                for i, v in enumerate(sawn):
                    if i == 0 or v != sawn[i - 1]:
                        o2.hide_render = not v
                        o2.keyframe_insert("hide_render", frame=i + 1)
            for i, v in enumerate(sawn):
                if i == 0 or v != sawn[i - 1]:
                    ob.hide_render = v
                    ob.keyframe_insert("hide_render", frame=i + 1)
            n += 1
        bpy.context.view_layer.update()
        print(f"[why] cut {group}: {n} meshes sawn")

    def xray(self, group, keys, track, skip=(), k=1.0):
        """Turn parts to glass that shows only its outlines: track 0 solid .. 1 x-ray .. 2 not there at all."""
        self.x[group] = (track, k)
        for m in self.meshes(keys, skip):
            self.mesh_x[m.name] = group

    def glow(self, group, keys, track, color=AMBER, power=1.6, skip=()):
        self.g[group] = (track, color, power)
        for m in self.both(self.meshes(keys, skip)):
            self.mesh_g[m.name] = group

    def paint(self, group, keys, track, color, rough=0.9, low=0.35):
        """Blend a part's own surface into a plain one (rust; low near 1: an even coat of paint)."""
        self.r[group] = (track, color, rough, low)
        for m in self.both(self.meshes(keys)):
            self.mesh_r[m.name] = group

    def finish_of(self, mesh, rough, color=None, metal=None):
        """Another polish for one mesh (a chrome part in a dark hall mirrors nothing but black)."""
        ob = bpy.data.objects[mesh]
        ob.data = ob.data.copy()
        for i, m in enumerate(ob.data.materials):
            c = m.copy()
            b = next(nd for nd in c.node_tree.nodes if nd.type == "BSDF_PRINCIPLED")
            for sock, v in (("Roughness", rough),) + ((("Base Color", (*color, 1)),) if color else ()) + \
                    ((("Metallic", metal),) if metal is not None else ()):
                for ln in list(b.inputs[sock].links):
                    c.node_tree.links.remove(ln)
                b.inputs[sock].default_value = v
            ob.data.materials[i] = c

    def hide(self, keys, t0, t1=None):
        if t1 is not None and t1 >= self.dur:                    # hidden to the end: no key on the last frame
            t1 = None
        self.hides.append((self.both(self.meshes(keys)), t0, t1))

    def key_value(self, sock, track, path):
        tr = Track(track) if isinstance(track, (list, tuple)) else track
        last = None
        n = F(self.dur)
        vals = [tr((f - 1) / FPS) for f in range(1, n + 1)]
        for i, v in enumerate(vals):
            edge = i in (0, n - 1) or abs(vals[i - 1] - v) > 1e-5 or abs(vals[i + 1] - v) > 1e-5
            if edge and v != last or i in (0, n - 1):
                sock.default_value = v
                sock.keyframe_insert("default_value", frame=i + 1)
                last = None
        for layer in path.animation_data.action.layers:
            for strip in layer.strips:
                for bag in strip.channelbags:
                    for fc in bag.fcurves:
                        for kp in fc.keyframe_points:
                            kp.interpolation = "LINEAR"

    def variant(self, mat, gx, gg, gr):
        key = (mat.name if mat else "-", gx, gg, gr)
        if key in self.mats:
            return self.mats[key]
        m = mat.copy() if mat else bpy.data.materials.new("plain")
        m.name = "W_" + "_".join(str(k) for k in key if k)
        m.use_nodes = True
        nt = m.node_tree
        if nt.animation_data:
            nt.animation_data_clear()
        N, K = nt.nodes, nt.links
        out = next(n for n in N if n.type == "OUTPUT_MATERIAL" and n.is_active_output)
        src = out.inputs["Surface"].links[0].from_socket

        def value(track):
            v = N.new("ShaderNodeValue")
            self.key_value(v.outputs[0], track, nt)
            return v.outputs[0]

        def math_(op, a, b):
            n = N.new("ShaderNodeMath")
            n.operation = op
            for i, q in enumerate((a, b)):
                if isinstance(q, (int, float)):
                    n.inputs[i].default_value = q
                else:
                    K.new(q, n.inputs[i])
            return n.outputs[0]

        def facing(p):
            lw = N.new("ShaderNodeLayerWeight")
            lw.inputs["Blend"].default_value = 0.5
            return math_("POWER", lw.outputs["Facing"], p)

        def emission(color, strength):
            e = N.new("ShaderNodeEmission")
            e.inputs["Color"].default_value = (*color, 1)
            if isinstance(strength, (int, float)):
                e.inputs["Strength"].default_value = strength
            else:
                K.new(strength, e.inputs["Strength"])
            return e.outputs[0]

        if gr:
            track, color, rough, low = self.r[gr]
            b = N.new("ShaderNodeBsdfPrincipled")
            no = N.new("ShaderNodeTexNoise")
            no.inputs["Scale"].default_value = 70.0
            no.inputs["Detail"].default_value = 6.0
            ramp = N.new("ShaderNodeValToRGB")
            ramp.color_ramp.elements[0].position, ramp.color_ramp.elements[1].position = 0.35, 0.65
            ramp.color_ramp.elements[0].color = (*[c * low for c in color], 1)
            ramp.color_ramp.elements[1].color = (*color, 1)
            tc = N.new("ShaderNodeTexCoord")
            K.new(tc.outputs["Object"], no.inputs["Vector"])
            K.new(no.outputs[0], ramp.inputs[0])
            K.new(ramp.outputs[0], b.inputs["Base Color"])
            b.inputs["Roughness"].default_value = rough
            # it spreads in patches: the threshold of the noise falls as the value rises
            fac = math_("MULTIPLY_ADD", value(track), 9.0)
            n2 = fac.node
            n2.inputs[2].default_value = -4.6
            patch = math_("ADD", fac, math_("MULTIPLY", math_("SUBTRACT", no.outputs[0], 0.5), 9.0))
            patch.node.use_clamp = True
            mx = N.new("ShaderNodeMixShader")
            K.new(patch, mx.inputs[0])
            K.new(src, mx.inputs[1])
            K.new(b.outputs[0], mx.inputs[2])
            src = mx.outputs[0]
        if gg:
            track, color, power = self.g[gg]
            s = math_("MULTIPLY", math_("ADD", math_("MULTIPLY", facing(1.4), 1.2), 0.35),
                      math_("MULTIPLY", value(track), power))
            ad = N.new("ShaderNodeAddShader")
            K.new(src, ad.inputs[0])
            K.new(emission(color, s), ad.inputs[1])
            src = ad.outputs[0]
        if gx:
            track, k = self.x[gx]
            tr = N.new("ShaderNodeBsdfTransparent")
            gh = N.new("ShaderNodeMixShader")
            v = value(track)
            fac = math_("ADD", math_("MULTIPLY", facing(3.2), 0.50 * k), 0.010 * k)
            left = math_("SUBTRACT", 2.0, v)
            left.node.use_clamp = True
            K.new(math_("MULTIPLY", fac, left), gh.inputs[0])
            K.new(tr.outputs[0], gh.inputs[1])
            K.new(emission(CYAN, 0.95), gh.inputs[2])
            mx = N.new("ShaderNodeMixShader")
            solid = math_("MULTIPLY", v, 1.0)
            solid.node.use_clamp = True
            K.new(solid, mx.inputs[0])
            K.new(src, mx.inputs[1])
            K.new(gh.outputs[0], mx.inputs[2])
            src = mx.outputs[0]
            try:
                m.surface_render_method = "DITHERED"
                m.use_transparent_shadow = True
            except Exception:
                pass
        K.new(src, out.inputs["Surface"])
        self.mats[key] = m
        return m

    def dress(self):
        for name in set(self.mesh_x) | set(self.mesh_g) | set(self.mesh_r):
            ob = bpy.data.objects[name]
            if ob.data.users > 1:
                ob.data = ob.data.copy()
            gs = (self.mesh_x.get(name), self.mesh_g.get(name), self.mesh_r.get(name))
            if not ob.data.materials:
                ob.data.materials.append(None)
            for i, m in enumerate(ob.data.materials):
                ob.data.materials[i] = self.variant(m, *gs)
        spans = {}                                               # everything that hides a mesh, taken together
        for obs, t0, t1 in self.hides:
            for ob in obs:
                spans.setdefault(ob, []).append((max(1, F(t0)), F(t1) if t1 is not None else 10 ** 6))
        for ob, sp in spans.items():
            joined = []
            for a, b in sorted(sp):
                if joined and a <= joined[-1][1]:
                    joined[-1][1] = max(b, joined[-1][1])
                else:
                    joined.append([a, b])
            keys = {1: False}
            for a, b in joined:
                keys[a] = True
                if b < 10 ** 6:
                    keys[b] = False
            for f, v in sorted(keys.items()):
                ob.hide_render = v
                ob.keyframe_insert("hide_render", frame=f)

    # ---- extras: arrows, holograms, simple props --------------------------------------------------
    def mat(self, name, color=(0.5, 0.5, 0.5), rough=0.5, metal=0.0, emission=0.0):
        if name in bpy.data.materials:
            return bpy.data.materials[name]
        return garage._mat(name, color, rough, metal, color if emission else None, emission)

    def mark(self, color, strength=1.0):
        """Arrows and air: light of their own only, no shading, so the hall lamps do not bleach the colour."""
        nm = f"why_mark_{color}_{strength}"
        if nm in bpy.data.materials:
            return bpy.data.materials[nm]
        m = garage._mat(nm, (0.0, 0.0, 0.0), 1.0, 0.0, color, strength)
        b = next(n for n in m.node_tree.nodes if n.type == "BSDF_PRINCIPLED")
        b.inputs["Specular IOR Level"].default_value = 0.0
        return m

    def obj(self, name, bm, mat, parent=None, smooth=False):
        me = bpy.data.meshes.new(name)
        bm.normal_update()
        bm.to_mesh(me)
        bm.free()
        if smooth:
            for p in me.polygons:
                p.use_smooth = True
        me.materials.append(mat)
        ob = bpy.data.objects.new(name, me)
        self.col.objects.link(ob)
        if parent:
            ob.parent = self.nodes[parent].ob
            ob.matrix_parent_inverse = Matrix.Translation(-self.nodes[parent].c0)
        return ob

    def ring(self, name, at, axis, r_in, r_out, width, mat, parent=None, seg=72):
        """A flat ring (a seal) about an axis."""
        bm = bmesh.new()
        q = Vector(axis).to_track_quat("Z", "X").to_matrix()
        loops = []
        for r, z in ((r_in, -width / 2), (r_out, -width / 2), (r_out, width / 2), (r_in, width / 2)):
            loops.append([bm.verts.new(Vector(at) + q @ Vector((r * math.cos(2 * math.pi * k / seg),
                                                                r * math.sin(2 * math.pi * k / seg), z)))
                          for k in range(seg)])
        for a, b in zip(loops, loops[1:] + loops[:1]):
            for k in range(seg):
                bm.faces.new((a[k], a[(k + 1) % seg], b[(k + 1) % seg], b[k]))
        bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
        return self.obj(name, bm, mat, parent)

    def flat(self, name, pts, thick, mat):
        """An outline in the XY plane, extruded to thickness."""
        bm = bmesh.new()
        lo = [bm.verts.new((x, y, -thick / 2)) for x, y in pts]
        hi = [bm.verts.new((x, y, thick / 2)) for x, y in pts]
        bm.faces.new(list(reversed(lo)))
        bm.faces.new(hi)
        n = len(pts)
        for i in range(n):
            bm.faces.new((lo[i], lo[(i + 1) % n], hi[(i + 1) % n], hi[i]))
        bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
        return self.obj(name, bm, mat)

    def poses(self, ob, fn, t0, t1, fade=0.18):
        """Key an extra: fn(t) -> (location, quaternion, scale); it is there from t0 to t1 and pops in and out."""
        ob.rotation_mode = "QUATERNION"
        f0, f1 = max(1, F(t0)), min(F(self.dur), F(t1))
        last = None
        for f in range(f0, f1 + 1):
            t = (f - 1) / FPS
            loc, q, sc = fn(t)
            q = q.copy()
            if last is not None and last.dot(q) < 0:             # the same turn with the other sign: between the two
                q.negate()                                       # frames the motion blur would swing it half a turn
            last = q.copy()
            k = min(A.smooth(clamp((t - t0) / fade)) if t0 > 0 else 1.0, A.smooth(clamp((t1 - t) / fade)))
            ob.location, ob.rotation_quaternion = loc, q
            ob.scale = [max(1e-4, v * k) for v in (sc if isinstance(sc, (tuple, list)) else (sc,) * 3)]
            for p in ("location", "rotation_quaternion", "scale"):
                ob.keyframe_insert(p, frame=f)
        for f, v in ((1, f0 > 1), (f0, False), (f1 + 1, True)):
            ob.hide_render = v
            ob.keyframe_insert("hide_render", frame=f)
        self.extras.append(ob)

    @staticmethod
    def frame_of(d, up):
        d = Vector(d).normalized()
        u = Vector(up)
        u = (u - d * u.dot(d)).normalized()
        return Matrix((d, u.cross(d), u)).transposed().to_quaternion()

    def arrow(self, name, tail, tip, t0, t1, width=0.05, color=AMBER, up=(0, 0, 1), grow=0.35, follow=None,
              strength=1.0, thick=None):
        """A flat arrow that grows out of its tail. follow: node key it rides on."""
        tail, tip = Vector(tail), Vector(tip)
        ln = (tip - tail).length
        hd = min(ln * 0.5, width * 1.9)
        w, hw = width / 2, width * 1.25
        pts = [(0, -w), (ln - hd, -w), (ln - hd, -hw), (ln, 0), (ln - hd, hw), (ln - hd, w), (0, w)]
        ob = self.flat(name, pts, thick or width * 0.22, self.mark(color, strength))
        ob.visible_shadow = False
        q = self.frame_of(tip - tail, up)

        def fn(t):
            u = A.back_out(clamp((t - t0) / grow))
            loc, rot = tail, q
            if follow:
                m = self.world_delta(follow, t)
                loc, rot = m @ tail, m.to_quaternion() @ q
            return loc, rot, (max(1e-3, u), 1.0, 1.0)
        self.poses(ob, fn, t0, t1, fade=0.12)
        return ob

    def flow(self, name, path, t0, t1, n=6, size=0.05, speed=0.9, color=CYAN, up=(0, 0, 1), strength=0.75):
        """Chevrons that run along a polyline: moving air."""
        path = [Vector(p) for p in path]
        tot = sum((b - a).length for a, b in zip(path, path[1:]))
        s = size
        pts = [(-s, -s), (0, 0), (-s, s), (-s * 0.35, s), (s * 0.75, 0), (-s * 0.35, -s)]
        mat = self.mark(color, strength)
        for i in range(n):
            ob = self.flat(f"{name}_{i}", [(x * 0.8, y * 0.8) for x, y in pts], s * 0.16, mat)
            ob.visible_shadow = False

            def fn(t, i=i):
                u = ((t - t0) * speed / tot + i / n) % 1.0
                p0, p1 = SH.along(path, max(0, u - 0.02)), SH.along(path, min(1, u + 0.02))
                k = A.smooth(clamp(u / 0.16)) * A.smooth(clamp((1 - u) / 0.16))
                return SH.along(path, u), self.frame_of(p1 - p0, up), k
            self.poses(ob, fn, t0, t1, fade=0.25)

    def clone(self, name, key, t0, t1, about=None, to=(0, 0, 0), scale=(1, 1, 1), rise=0.3, out=0.2, drive=None):
        """A second one of a part, in its own materials, set down somewhere else: it comes from above and pops out (out=0: it stays
        whole to its last frame, for a hard cut). drive(t): how far it has moved since."""
        obs = self.meshes(key)
        pts = [o.matrix_world @ Vector(c) for o in obs for c in o.bound_box]
        lo, hi = A.bbox(pts)
        about = Vector(about) if about is not None else (lo + hi) / 2
        root = bpy.data.objects.new(name, None)
        self.col.objects.link(root)
        inner = bpy.data.objects.new(name + "_at", None)
        self.col.objects.link(inner)
        inner.parent = root
        inner.matrix_basis = Matrix.Diagonal((*scale, 1)) @ Matrix.Translation(-about)
        for src in obs:
            ob = src.copy()
            ob.name = f"{name}_{src.name}"
            self.col.objects.link(ob)
            ob.parent = inner
            ob.matrix_parent_inverse = Matrix.Identity(4)
            ob.matrix_basis = src.matrix_world.copy()
            for f, v in ((1, F(t0) > 1), (max(1, F(t0)), False), (F(t1) + 1, True)):
                ob.hide_render = v
                ob.keyframe_insert("hide_render", frame=f)
        for f in range(max(1, F(t0)), min(F(self.dur), F(t1)) + 1):
            t = (f - 1) / FPS
            u, o = EASE["out"](clamp((t - t0) / 0.35)), A.smooth(clamp((t1 - t) / out)) if out else 1.0
            root.location = Vector(to) + Z * rise * (1 - u) + (Vector(drive(t)) if drive else Vector())
            root.scale = [max(1e-3, 0.4 + 0.6 * u) * max(1e-3, o)] * 3
            root.keyframe_insert("location", frame=f)
            root.keyframe_insert("scale", frame=f)

    def holo(self, name, key, offset, t0, t1, turn=0.0, rise=0.25):
        """A see-through copy of an assembly: something the modelled car does not have."""
        m = bpy.data.materials.get("why_holo")
        if m is None:
            m = bpy.data.materials.new("why_holo")
            m.use_nodes = True
            N, K = m.node_tree.nodes, m.node_tree.links
            out = next(n for n in N if n.type == "OUTPUT_MATERIAL")
            lw, pw = N.new("ShaderNodeLayerWeight"), N.new("ShaderNodeMath")
            lw.inputs["Blend"].default_value = 0.45
            pw.operation = "MULTIPLY_ADD"
            pw.inputs[1].default_value, pw.inputs[2].default_value = 0.75, 0.05
            e, tr, mx = N.new("ShaderNodeEmission"), N.new("ShaderNodeBsdfTransparent"), N.new("ShaderNodeMixShader")
            e.inputs["Color"].default_value = (*CYAN, 1)
            e.inputs["Strength"].default_value = 1.1
            K.new(lw.outputs["Facing"], pw.inputs[0])
            K.new(pw.outputs[0], mx.inputs[0])
            K.new(tr.outputs[0], mx.inputs[1])
            K.new(e.outputs[0], mx.inputs[2])
            K.new(mx.outputs[0], out.inputs["Surface"])
            try:
                m.surface_render_method = "DITHERED"
            except Exception:
                pass
        root = bpy.data.objects.new(name, None)
        self.col.objects.link(root)
        obs = []
        for src in self.meshes(key):
            me = src.data.copy()
            me.materials.clear()
            me.materials.append(m)
            for p in me.polygons:
                p.material_index = 0
            ob = bpy.data.objects.new(f"{name}_{src.name}", me)
            self.col.objects.link(ob)
            ob.parent = root
            ob.matrix_basis = src.matrix_world.copy()
            obs.append(ob)
        off = Vector(offset)
        for f in range(max(1, F(t0)), min(F(self.dur), F(t1)) + 1):
            t = (f - 1) / FPS
            u = A.smoother(clamp((t - t0) / 0.5))
            root.location = off + Z * rise * (1 - u)
            root.keyframe_insert("location", frame=f)
        for ob in obs:
            for f, v in ((1, F(t0) > 1), (max(1, F(t0)), False), (F(t1) + 1, True)):
                ob.hide_render = v
                ob.keyframe_insert("hide_render", frame=f)

    # ---- words and sounds ------------------------------------------------------------------------
    def tag(self, text, t0, t1, at, key=None, side=None, dy=0):
        """A name on a point of the model (rest coordinates; it rides on node key, or on a function of time that gives a matrix)."""
        self.tags.append(dict(text=text, t0=t0, t1=t1, at=Vector(at), key=key, side=side, dy=dy))

    def stamp(self, text, t0, t1, color="amber", sub=""):
        self.labels["stamps"].append(dict(text=text, t0=t0, t1=t1, color=color, sub=sub))

    def sfx(self, kind, t, t1=None, size=0.6, x=0.5, n=1):
        self.labels["sfx"].append(dict(kind=kind, f=F(t), f1=F(t1) if t1 else F(t), x=x, n=n, size=size))

    # ---- to key-frames -----------------------------------------------------------------------------
    def hard_cuts(self, n):
        """At a cut the car jumps to its next place: the motion blur of the last frame before it must not see that."""
        last = {next(f for f in range(1, n + 2) if (f - 1) / FPS >= c[0]["t"] - 1e-6) - 1 for c in self.cams[1:]}
        print("[why] last frames before the cuts:", ",".join(str(f) for f in sorted(last)))
        for ob in bpy.data.objects:
            if ob.type == "CAMERA":
                continue
            for fc in nature._fcurves(ob):
                if fc.data_path in ("location", "rotation_quaternion", "rotation_euler", "scale"):
                    for kp in fc.keyframe_points:
                        if round(kp.co.x) in last:
                            kp.interpolation = "CONSTANT"

    def finish(self):
        n = F(self.dur)
        self.n_frames = n
        moved = set(self.ops)
        if self.globals:
            moved |= {k for k, nd in self.nodes.items() if nd.parent is None}
        for key in moved:
            nd = self.nodes[key]
            cp = nd.parent.c0 if nd.parent else Vector()
            for f in range(1, n + 1):
                t = (f - 1) / FPS
                d = self.delta(key, t)
                if nd.parent is None:
                    d = self.gdelta(t) @ d
                nd.set(f, d @ nd.c0 - cp, d.to_quaternion())
        CB, focus = self.build_cam(n)
        lt = Track(self.light) if len(self.light) > 1 else (lambda t: self.light[0][1])
        key_w = [0.0] + [lt((f - 1) / FPS) for f in range(1, n + 2)]
        for g in self.tags:
            f0, f1 = F(g["t0"]), min(n, F(g["t1"]))
            tr = []
            for f in range(f0, f1 + 1):
                p = g["at"]
                if g["key"]:
                    p = (g["key"]((f - 1) / FPS) if callable(g["key"]) else self.world_delta(g["key"], (f - 1) / FPS)) @ p
                q = SH.project(CB[f], p)
                tr.append([round(q[0], 4), round(q[1], 4)] if q else None)
            self.labels["tags"].append(dict(text=g["text"], f0=f0, f1=f1, track=tr, side=g["side"], dy=g["dy"]))
        self.labels["frames"] = n
        self.dress()
        high = [CB[f]["pos"].z > 3.45 for f in range(1, n + 1)]
        if any(high):
            for ob in bpy.data.collections["Garage"].objects:
                if ob.name.split("_")[0] in ("ceiling", "beam", "fix", "tube", "sprinkler", "duct"):
                    for i, v in enumerate(high):
                        if i == 0 or v != high[i - 1]:
                            ob.visible_camera = not v
                            ob.keyframe_insert("visible_camera", frame=i + 1)
        A.bake(self.nodes, self.scene, CB, focus, key_w, n)
        nature.switch_all(self, n, FPS)
        self.hard_cuts(n)
        for ld in getattr(self, "lands", []):                 # the camera must not go under the ground
            low = [f for f in range(1, n + 1) if ld.vis[f - 1] and CB[f]["pos"].z < float(ld.h(CB[f]["pos"].x, CB[f]["pos"].y)) + 0.08]
            if low:
                print(f"[why] WARNING camera under the {ld.kind} ground in {len(low)} frames, first {low[0]}")
        return CB


def split(nodes_mod):
    """Meshes that move on their own inside an assembly get a node of their own: {new key: (parent key, [meshes])}."""
    for key, (parent, names) in nodes_mod.items():
        par = bpy.data.objects["ASM_" + parent]
        bpy.context.view_layer.update()
        obs = [bpy.data.objects[n] for n in names if n in bpy.data.objects]
        if not obs:
            raise KeyError(f"{key}: none of {names} in the model")
        pts = [o.matrix_world @ Vector(c) for o in obs for c in o.bound_box]
        lo, hi = A.bbox(pts)
        e = bpy.data.objects.new("ASM_" + key, None)
        bpy.context.scene.collection.objects.link(e)
        e.parent = par
        e.matrix_world = Matrix.Translation((lo + hi) / 2)
        e["label"], e["group"], e["info"] = key, par.get("group", ""), "{}"
        bpy.context.view_layer.update()
        for o in obs:
            mw = o.matrix_world.copy()
            o.parent = e
            o.matrix_world = mw
    bpy.context.view_layer.update()


def main():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    ap = argparse.ArgumentParser()
    ap.add_argument("--car", default="defender")
    ap.add_argument("--short", default="")
    ap.add_argument("--list", action="store_true")
    ap.add_argument("--out", default="")
    ap.add_argument("--labels", default="")
    ap.add_argument("--render", default="")
    ap.add_argument("--frames", default="")
    ap.add_argument("--stills", default="")
    ap.add_argument("--step", type=int, default=1)
    ap.add_argument("--res", default=f"{W}x{H}")
    ap.add_argument("--samples", type=int, default=64)
    ap.add_argument("--dir", default="")
    ap.add_argument("--light", type=float, default=1.0)
    a = ap.parse_args(argv)
    M = importlib.import_module(a.car + ".why")
    if a.list or a.short not in M.SCENES:
        print("[why] available:", ", ".join(M.SCENES))
        return
    p = lambda s: s if os.path.isabs(s) else os.path.join(ROOT, s)  # noqa: E731
    with open(p(f"build/why/{a.car}_{a.short}_voice.json")) as f:
        voice = json.load(f)
    scene = bpy.context.scene
    split(getattr(M, "SPLIT", {}))
    nodes = A.load_nodes()
    for o in list(bpy.data.objects):
        if o.type in ("CAMERA", "LIGHT") or o.name == "floor":
            bpy.data.objects.remove(o)
    garage.build(scene, light_scale=a.light)
    w, h = (int(v) for v in a.res.split("x"))
    garage.setup_render(scene, (w, h), a.samples, FPS)
    garage.grade(scene, mblur=(a.render == "cycles"))
    scene.cycles.transparent_max_bounces = 256
    s = Stage(a.car, a.short, voice, nodes, scene)
    M.SCENES[a.short](s)
    s.finish()
    print(f"[why] {a.short}: {s.n_frames} frames = {s.n_frames / FPS:.1f} s")
    lab = p(a.labels or f"build/why/{a.car}_{a.short}.json")
    with open(lab, "w") as f:
        json.dump(s.labels, f)
    if a.out:
        bpy.ops.wm.save_as_mainfile(filepath=p(a.out), compress=True)
    if not a.render:
        return
    if a.render == "eevee":
        for e in ("BLENDER_EEVEE", "BLENDER_EEVEE_NEXT"):
            try:
                scene.render.engine = e
                break
            except TypeError:
                pass
        scene.eevee.taa_render_samples = 24
        try:
            scene.eevee.shadow_pool_size = "1024"
        except Exception:
            pass
    out = p(a.dir or f"renders/why/{a.car}_{a.short}")
    os.makedirs(out, exist_ok=True)
    cyc = a.render == "cycles"
    scene.render.image_settings.file_format = "PNG" if cyc else "JPEG"
    scene.render.image_settings.quality = 90
    ext = "png" if cyc else "jpg"
    if a.stills:
        todo = [int(v) for v in a.stills.split(",")]
    else:
        f0, f1 = (int(v) for v in a.frames.split(":")) if a.frames else (1, s.n_frames)
        todo = list(range(f0, min(f1, s.n_frames) + 1, a.step))
    for f in todo:
        fp = os.path.join(out, f"f_{f:05d}.{ext}")
        if os.path.exists(fp):
            continue
        scene.frame_set(f)
        scene.render.filepath = fp
        bpy.ops.render.render(write_still=True)
    print("[why] rendered", len(todo), "frames to", out)


main()
