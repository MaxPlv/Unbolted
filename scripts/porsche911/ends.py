"""Hoses and pipes that would end in a solid disc get their bore, from one end to the other.

lib.tube and T.spine close both ends with a flat face: nobody sees it while the car is together, but a hose
taken off and shown to the camera looks like a rubber plug. Runs before drill, on the finished shapes (also
those bent out of the way of a neighbour), so the inner wall follows every bend and corrugation."""
import bmesh
import bpy

# object: wall thickness, m. Hoses fit the pipes they sit on; the walls of the exhaust are estimated
WALL = {
    "bh_8": .0010, "hhL_hose": .0009, "hhR_19": .0009, "hhR_20": .0009,                              # warm air
    "aah_43": .0034, "aah_43b": .0034, "aah_47": .0012, "aap_46": .0012, "aap_46b": .0012,           # auxiliary air
    "cr_40": .0030, "cr_41": .0030, "vh_11": .0025, "vh_16": .0022, "bv_35": .0032,                  # vacuum
    "vacuum_hose": .0032, "vacuum_hose16A": .0032, "vacuum_hose16B": .0032, "vacuum_pipe": .0010,
    "reservoir_hose0": .0022, "reservoir_hose1": .0022,                                              # brake fluid
    "dr_front_L": .0014, "dr_front_R": .0014, "dr_rear_L": .0015, "dr_rear_R": .0015,                # sunroof drains
    "xl_pipe": .0015, "sil_elbow": .0025, "ocl_pipe": .0012,                                         # exhaust, oil coil
}


def bore(ob, wall):
    """Swap the two end faces for a ring each and join them with an inner wall. The sections must lie in the mesh one after another."""
    bm = bmesh.new()
    bm.from_mesh(ob.data)
    bm.verts.ensure_lookup_table()
    caps = sorted((f for f in bm.faces if len(f.verts) >= 10), key=lambda f: min(v.index for v in f.verts))
    n, k = len(bm.verts), len(caps[0].verts) if caps else 0
    if len(caps) != 2 or n % k or {v.index for v in caps[0].verts} != set(range(k)) or {v.index for v in caps[1].verts} != set(range(n - k, n)):
        raise RuntimeError(f"[ends] {ob.name}: not a plain tube ({n} vertices, end faces {[len(f.verts) for f in caps]})")
    rows = [bm.verts[i:i + k] for i in range(0, n, k)]
    inner = []
    for r in rows:
        c = sum((v.co for v in r), r[0].co * 0) / k
        inner.append([bm.verts.new(c + (v.co - c) * (1 - wall / (v.co - c).length)) for v in r])
    mat = caps[0].material_index
    for f in caps:
        bm.faces.remove(f)
    quads = [(a[j], a[(j + 1) % k], b[(j + 1) % k], b[j]) for a, b in zip(inner[:-1], inner[1:]) for j in range(k)]
    quads += [(a[j], a[(j + 1) % k], b[(j + 1) % k], b[j]) for a, b in ((rows[0], inner[0]), (rows[-1], inner[-1])) for j in range(k)]
    for q in quads:
        f = bm.faces.new(q)
        f.smooth, f.material_index = True, mat
    for r in (rows[0], rows[-1], inner[0], inner[-1]):
        for j in range(k):
            bm.edges.get((r[j], r[(j + 1) % k])).smooth = False
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    open_ = sum(not e.is_manifold for e in bm.edges)
    v = bm.calc_volume(signed=True)
    if open_ or v <= 0:
        raise RuntimeError(f"[ends] {ob.name}: {open_} open edges, volume {v * 1e6:.1f} cm3")
    bm.to_mesh(ob.data)
    bm.free()
    ob.data.update()


def build():
    have = {n: w for n, w in WALL.items() if n in bpy.data.objects}
    for n, w in have.items():
        bore(bpy.data.objects[n], w)
    print(f"[ends] {len(have)} hoses and pipes bored; not in this build: {', '.join(sorted(set(WALL) - set(have))) or 'none'}")
