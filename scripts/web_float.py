"""What hangs in the air on the interactive page: at every step, the pieces that no longer touch anything that leads to the frame.

    .venv/bin/python scripts/web_float.py web/defender [--mm 8]        (after web_export.py; reads car.bin and car.json)

A piece is one loose shell of a part. Two pieces touch when their surfaces come within about --mm. Pieces that touch nothing even in the
complete car are listed apart: that is a gap in the model, not a wrong order of steps."""
import sys, os, json, gzip, collections
import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
D = sys.argv[1]; MM = float(sys.argv[sys.argv.index("--mm") + 1]) / 1000 if "--mm" in sys.argv else 0.010
car = json.load(open(os.path.join(D, "car.json"))); raw = gzip.open(os.path.join(D, "car.bin")).read(); P = car["parts"]; BASE = car.get("base", "chassis")      # what the car stands on to the end: the frame, or the shell of a car without one
root = lambda i: i if P[i]["p"] < 0 else root(P[i]["p"])
at = 0; pts, pid, owner, size = [], [], [], []; n = 0
STEP = MM * 0.7; by = collections.defaultdict(list)
for b in car["blocks"]:
    pi, mi, nv, ni, ap, an, ai, big, lo, sc = b
    d = np.frombuffer(raw, np.uint8, nv * 6, at).reshape(6, nv).astype(np.int64); at += nv * 9
    v = (np.cumsum(d[0::2] + 256 * d[1::2], axis=1) & 65535).T * sc + np.array(lo) + P[pi]["o"]
    t = np.frombuffer(raw, np.uint8, ni * 3, at).reshape(3, ni).astype(np.int64); at += ni * 3; t = t[0] + 256 * t[1] + 65536 * t[2]
    new = t == 0; top = np.concatenate([[0], np.cumsum(new)[:-1]]); by[pi].append(v[(top - t).reshape(-1, 3)])
pack = lambda q, l=0: ((q[:, 0] * 8192 + q[:, 1]) * 8192 + q[:, 2]) * 4096 + l      # a voxel and a small number in one integer: sorting rows is slow
one = lambda o, l: np.unique(pack(np.floor(o / STEP).astype(np.int64) + 1500, l), return_index=True)[1]


def shells(item):
    pi, tr = item; T = np.concatenate(tr); q = np.round((T.reshape(-1, 3) - T.reshape(-1, 3).min(0)) / 3e-4).astype(np.int64)
    _, idx = np.unique((q[:, 0] << 42) | (q[:, 1] << 21) | q[:, 2], return_inverse=True); idx = idx.reshape(-1, 3); m = idx.max() + 1
    g = coo_matrix((np.ones(len(idx) * 2), (np.r_[idx[:, 0], idx[:, 1]], np.r_[idx[:, 1], idx[:, 2]])), (m, m)); k, lab = connected_components(g, directed=False)
    tl = lab[idx[:, 0]]; o, l = T.reshape(-1, 3), np.repeat(tl, 3); u = one(o, l % 4096); out, ol = [o[u]], [l[u]]
    e = np.linalg.norm(T - np.roll(T, 1, 1), axis=2).max(1); s = np.ceil(e / STEP).astype(int)
    for a, b in ((2, 3), (4, 6), (7, 11), (12, 20), (21, 40), (41, 80), (81, 160), (161, 400)):
        f = (s >= a) & (s <= b); S, sl = T[f], tl[f]
        if not len(S): continue
        i, j = np.meshgrid(np.arange(b + 1), np.arange(b + 1), indexing="ij"); g = i + j <= b; i, j = i[g] / b, j[g] / b; w = np.stack([1 - i - j, i, j], 1); n_ = max(1, 400000 // len(w))
        for c in range(0, len(S), n_):
            o = np.einsum("kv,nvx->nkx", w, S[c:c + n_]).reshape(-1, 3); l = np.repeat(sl[c:c + n_], len(w)); u = one(o, l % 4096); out.append(o[u]); ol.append(l[u])
    o, l = np.concatenate(out), np.concatenate(ol); u = one(o, l % 4096); return pi, k, o[u], l[u]


from concurrent.futures import ThreadPoolExecutor
with ThreadPoolExecutor(6) as pool:
    for pi, k, o, l in pool.map(shells, by.items()): pts.append(o); pid.append(l + n); owner += [pi] * k; n += k
X, L = np.concatenate(pts), np.concatenate(pid); owner = np.array(owner); step = np.array([P[root(i)]["s"] for i in range(len(P))])[owner]
print("%d pieces of %d parts, %d points" % (n, len(by), len(X)))
def touch(sh):                                                    # which shells share a voxel of a grid moved by half a voxel
    c = np.floor(X / MM + 0.5 * np.array([sh & 1, sh >> 1 & 1, sh >> 2 & 1])).astype(np.int64) + 600
    u = np.unique(((c[:, 0] * 2048 + c[:, 1]) * 2048 + c[:, 2]) * 65536 + L); v, l = u >> 16, u & 65535; out, d = [], 1
    while (same := v[d:] == v[:-d]).any(): out.append(np.unique(l[:-d][same] * 65536 + l[d:][same])); d += 1
    return np.unique(np.concatenate(out))


assert n < 65536
with ThreadPoolExecutor(6) as pool: E = np.unique(np.concatenate(list(pool.map(touch, range(8)))))
E = np.stack([E >> 16, E & 65535], 1)
order = np.argsort(L, kind="stable"); cut = np.r_[0, np.cumsum(np.bincount(L, minlength=n))]
span = lambda i: X[order[cut[i]:cut[i + 1]]]
held = np.array([P[root(i)]["k"] == BASE for i in range(len(P))])[owner]; seenf = set()
for s in range(step.max() + 1):
    on = step >= s; e = E[on[E[:, 0]] & on[E[:, 1]]]
    k, lab = connected_components(coo_matrix((np.ones(len(e)), (e[:, 0], e[:, 1])), (n, n)), directed=False)
    main = np.bincount(lab[held & on]).argmax(); fl = [i for i in np.nonzero(on & (lab != main))[0] if i not in seenf]; seenf |= set(fl)
    rows = collections.defaultdict(list)
    for i in fl: rows[(P[root(owner[i])]["k"], P[owner[i]]["k"])].append(i)
    if rows: print("in the complete car (a gap in the model):" if not s else "after step %d (%s left):" % (s, ", ".join(p["k"] for p in P if p["p"] < 0 and p["s"] == s - 1)))
    for (r, k_), l in sorted(rows.items(), key=lambda t: -sum(np.ptp(span(i), axis=0).max() for i in t[1])):
        b = np.concatenate([span(i) for i in l]); z = np.ptp(b, axis=0)
        print("   %-26s %-32s %2d pieces, %4d x %4d x %4d mm at (%.2f %.2f %.2f), leaves at %d" % (r, k_, len(l), *(z * 1000), *b.mean(0), P[root(owner[l[0]])]["s"] + 1))
