"""Porsche 911: how far the metal of the cabin reaches in. Trims, carpets and the headliner are drawn as smooth surfaces and then kept clear of it.

Works on the body built in the same run; when only an interior module is built, the body is read from the file named by P911_SHELL.
"""
import os
import numpy as np
import bpy
from mathutils import Vector
from mathutils.bvhtree import BVHTree

BODY = ("floor_pan", "shell_skin", "quarter_inner_R", "housing_wall_R", "housing_r_R", "housing_end_R", "longitudinal_r_R", "cover_recess_R", "cover_recess_cheek_R", "inner_sill_R", "hinge_pillar_R", "footwell_side_R", "footwell_front",
        "door_jamb_R", "qg_rubber_R", "ws_rubber", "rw_rubber", "rw_pane", "ws_pane", "qg_pane_R", "sunroof_liner", "sunroof_skin", "tray_pan", "tray_wall", "luggage_floor", "housing_f_R", "cross_tube", "heater_port_flange_R", "engine_seal_front",
        "shock_cross_member", "bulkhead")
DOOR = ("door_inner_R", "door_skin_R", "belt_seal_R", "door_pane_R", "vent_pane_R", "vent_seal_R", "frame_R", "glass_channel_R", "belt_moulding_R")
_trees = {}


def tree(names):
    if names not in _trees:
        miss = [n for n in names if n not in bpy.data.objects]
        f = os.environ.get("P911_SHELL")
        lib_ = {}
        if miss and f:
            with bpy.data.libraries.load(f) as (a, b):
                b.objects = [n for n in miss if n in a.objects]
            lib_ = {o.name.split(".")[0]: o for o in b.objects if o}
            for o in lib_.values():
                bpy.context.scene.collection.objects.link(o)
        bpy.context.view_layer.update()                             # positions of the objects are only settled now
        V, F, n = [], [], 0
        for k in names:
            ob = bpy.data.objects.get(k) if k not in miss else lib_.get(k)
            if ob is None:
                continue
            me = ob.data
            c = np.empty(len(me.vertices) * 3)
            me.vertices.foreach_get("co", c)
            M = np.array(ob.matrix_world)
            V.append(c.reshape(-1, 3) @ M[:3, :3].T + M[:3, 3])
            F += [[i + n for i in p.vertices] for p in me.polygons]
            n += len(me.vertices)
        for o in lib_.values():
            bpy.data.objects.remove(o)
        if not V:
            raise RuntimeError("no body to fit the trims to: build the body in the same run or set P911_SHELL")
        _trees[names] = BVHTree.FromPolygons(np.vstack(V).tolist(), F)
    return _trees[names]


def depth(P, D, reach=.20, names=BODY):
    """Signed distance from the points P to the metal behind them; D points into the cabin. Negative: the metal stands in front of the point."""
    t = tree(names)
    P = np.asarray(P, float)
    D = np.broadcast_to(np.asarray(D, float), P.shape)
    out = np.full(P.shape[:-1], 9.0)
    for i in np.ndindex(out.shape):
        d = Vector(D[i]).normalized()
        h = t.ray_cast(Vector(P[i]) + d * reach, -d, reach + .30)
        if h[0] is not None:
            out[i] = h[3] - reach
    return out


def _blur(m):
    q = np.pad(m, 1, "edge")
    return (q[:-2, 1:-1] + q[2:, 1:-1] + q[1:-1, :-2] + q[1:-1, 2:] + 2 * q[1:-1, 1:-1]) / 6


def clear(G, D, gap=.003, reach=.20, names=BODY, soft=10):
    """Grid (U, V, 3) moved along D where the metal is nearer than gap; the push fades out smoothly around it."""
    G = np.asarray(G, float)
    D = np.broadcast_to(np.asarray(D, float), G.shape)
    D = D / np.linalg.norm(D, axis=-1, keepdims=True)
    need = np.maximum(gap - depth(G, D, reach, names), 0)
    m = need.copy()
    for _ in range(soft):
        m = np.maximum(need, _blur(m))
    return G + D * m[..., None]


_mesh = {}


def mesh(name):
    """Vertices in the car's coordinates and edges of a body part."""
    if name not in _mesh:
        ob = bpy.data.objects.get(name)
        tmp = ob is None
        if tmp:
            with bpy.data.libraries.load(os.environ["P911_SHELL"]) as (a, b):
                b.objects = [name]
            ob = b.objects[0]
            bpy.context.scene.collection.objects.link(ob)
        bpy.context.view_layer.update()
        me = ob.data
        c = np.empty(len(me.vertices) * 3)
        me.vertices.foreach_get("co", c)
        e = np.empty(len(me.edges) * 2, int)
        me.edges.foreach_get("vertices", e)
        M = np.array(ob.matrix_world)
        _mesh[name] = c.reshape(-1, 3) @ M[:3, :3].T + M[:3, 3], e.reshape(-1, 2)
        if tmp:
            bpy.data.objects.remove(ob)
    return _mesh[name]


def cut(name, axis, val, keep=None):
    """Points where the edges of a body part cross a plane."""
    c, e = mesh(name)
    a, b = c[e[:, 0]], c[e[:, 1]]
    m = (a[:, axis] - val) * (b[:, axis] - val) < 0
    a, b = a[m], b[m]
    p = a + (b - a) * ((val - a[:, axis]) / (b[:, axis] - a[:, axis]))[:, None]
    return p[keep(p)] if keep else p
