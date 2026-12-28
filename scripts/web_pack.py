# Compact floor layout for the web page: every unit keeps its own arrangement from the video, the units move closer together.
# python3 scripts/web_pack.py web/fj40   (run after web_export.py, needs numpy)
import json, gzip, sys, os
import numpy as np
D = sys.argv[1]; CELL, GAP, CLEAR = 0.05, 0.09, 0.45
car = json.load(open(os.path.join(D, "car.json"))); raw = gzip.open(os.path.join(D, "car.bin")).read(); at = 0; P = car["parts"]; BASE = car.get("base", "chassis")
def rot(q, v):
    x, y, z, w = q; u = np.array([x, y, z]); t = 2 * np.cross(u, v); return v + w * t + np.cross(u, t)
root = lambda i: i if P[i]["p"] < 0 else root(P[i]["p"])
pts = {}
home = []
for pi, mi, nv, ni, ap, an, ai, big, lo, sc in car["blocks"]:
    b = np.frombuffer(raw, np.uint8, nv * 6, at).reshape(6, nv).astype(np.int64); at += nv * 9 + ni * 3       # differences, see web_export.py
    v = (np.cumsum(b[0::2] + 256 * b[1::2], axis=1) & 65535).T * sc + np.array(lo)
    pts.setdefault(pi, []).append(v); home.append(v + P[pi]["o"])
home = np.concatenate(home); hx = (home[:, 0].min(), home[:, 0].max()); hy = (home[:, 1].min(), home[:, 1].max())
mid = np.array([sum(hx) / 2, sum(hy) / 2])
units = {}
low = 9
for i, vs in pts.items():
    w = rot(np.array(P[i]["q"]), np.concatenate(vs)) + np.array(P[i]["f0"] if "f0" in P[i] else P[i]["f"]); low = min(low, w[:, 2].min())
    units.setdefault(root(i), []).append((i, w[:, :2]))
print("lowest point on the floor %.4f m" % low)
n = 480; occ = np.zeros((n, n), bool); org = mid - n * CELL / 2
cells = lambda a: np.floor((a - org) / CELL).astype(int)
a, b = cells(np.array([hx[0] - CLEAR, hy[0] - CLEAR])), cells(np.array([hx[1] + CLEAR, hy[1] + CLEAR])); occ[a[0]:b[0] + 1, a[1]:b[1] + 1] = True
gx, gy = np.meshgrid(np.arange(n), np.arange(n), indexing="ij")
area = 0; allp = []
def place(w, near, stretch):
    """The free place for the points w that is nearest to a point; returns the shift."""
    global area
    lo, hi = w.min(0), w.max(0); s = np.ceil((hi - lo + GAP) / CELL).astype(int); area += np.prod(hi - lo + GAP)
    I = np.zeros((n + 1, n + 1), int); I[1:, 1:] = occ.cumsum(0).cumsum(1); m = n - s
    free = (I[s[0]:, s[1]:] - I[:m[0] + 1, s[1]:] - I[s[0]:, :m[1] + 1] + I[:m[0] + 1, :m[1] + 1]) == 0
    c = org + (np.stack([gx[:m[0] + 1, :m[1] + 1], gy[:m[0] + 1, :m[1] + 1]], -1) + s / 2) * CELL
    d = (((c - near) / np.array([stretch, 1.0])) ** 2).sum(-1) + 0.15 * (((c - mid) / np.array([1.25, 1.0])) ** 2).sum(-1)
    d[~free] = 1e9; k = np.unravel_index(d.argmin(), d.shape); occ[k[0]:k[0] + s[0], k[1]:k[1] + s[1]] = True
    return org + (np.array(k) + s / 2) * CELL - (lo + hi) / 2


big = lambda w: -np.prod(np.ptp(w, axis=0) + GAP)
order = sorted((r for r in units if P[r]["k"] != BASE), key=lambda r: sum(big(w) for _, w in units[r]))
for r in order:                                    # the biggest piece of a unit goes near the car, the rest of the unit around it
    heart = None
    for i, w in sorted(units[r], key=lambda t: big(t[1])):
        mv = place(w, mid if heart is None else heart, 1.25 if heart is None else 1.0)
        if heart is None: heart = (w.min(0) + w.max(0)) / 2 + mv
        P[i].setdefault("f0", P[i]["f"]); f = P[i]["f0"]; P[i]["f"] = [round(f[0] + mv[0], 4), round(f[1] + mv[1], 4), f[2]]
        allp.append(w + mv)
# the frame ends up where the car stood; its small parts lie around it
fr = next(r for r in units if P[r]["k"] == BASE); heart = None
for i, w in units[fr]:
    if i == fr:
        mv = mid - (w.min(0) + w.max(0)) / 2
    else:
        mv = place(w, mid, 1.0)
    P[i].setdefault("f0", P[i]["f"]); f = P[i]["f0"]; P[i]["f"] = [round(f[0] + mv[0], 4), round(f[1] + mv[1], 4), f[2]]; allp.append(w + mv)
A = np.concatenate(allp); print("units", len(order), "area %.1f m2" % area, "layout", A.min(0).round(2), A.max(0).round(2), "car", hx, hy)

# ---- every part really lies on the floor, not only the lowest of its unit
for i, vs in pts.items():
    if P[i]["k"] == BASE: continue
    z = (rot(np.array(P[i]["q"]), np.concatenate(vs))[:, 2]).min() + P[i]["f"][2]
    if z > 0.006: print("  down on the floor: %s by %.0f mm" % (P[i]["k"], 1000 * z)); P[i]["f"][2] = round(P[i]["f"][2] - z + 0.003, 4)

# ---- the way of every unit from the car to the floor, so that it does not cut through what still stands (pose() in the page moves the parts the same way)
V = 0.05; O0 = np.array([hx[0] - 1.2, hy[0] - 1.2, -0.5]); NV = np.ceil((np.array([hx[1] + 1.2, hy[1] + 1.2, 3.6]) - O0) / V).astype(int)
at = 0; skin = {}
for pi, mi, nv, ni, ap, an, ai, big, lo, sc in car["blocks"]:
    b = np.frombuffer(raw, np.uint8, nv * 6, at).reshape(6, nv).astype(np.int64); at += nv * 9
    v = (np.cumsum(b[0::2] + 256 * b[1::2], axis=1) & 65535).T * sc + np.array(lo)
    t = np.frombuffer(raw, np.uint8, ni * 3, at).reshape(3, ni).astype(np.int64); at += ni * 3; t = t[0] + 256 * t[1] + 65536 * t[2]
    new = t == 0; top = np.concatenate([[0], np.cumsum(new)[:-1]]); T = v[(top - t).reshape(-1, 3)]
    m = np.ceil(np.linalg.norm(T - np.roll(T, 1, 1), axis=2).max(1) / 0.045).astype(int); out = [v]
    for k in range(2, m.max() + 1):                                    # points all over the big flat triangles too
        q = T[m == k]
        if len(q): g = np.array([(x / k, y / k) for x in range(k + 1) for y in range(k + 1 - x)]); out.append((q[:, None, 0] + g[None, :, :1] * (q[:, 1] - q[:, 0])[:, None] + g[None, :, 1:] * (q[:, 2] - q[:, 0])[:, None]).reshape(-1, 3))
    skin.setdefault(pi, []).append(np.concatenate(out))
def thin(p, s=0.06): return p[np.unique(np.round(p / s).astype(int), axis=0, return_index=True)[1]]
skin = {i: thin(np.concatenate(l), 0.02) for i, l in skin.items()}
cell = lambda p: np.floor((p - O0) / V).astype(int)
stay = np.full(NV, -1)                                                  # the last step at which something still fills this place
for i, p in skin.items():
    c = cell(p + P[i]["o"]); np.maximum.at(stay, tuple(c.T), P[root(i)]["s"])
ease = lambda u: (lambda c: c * c * (3 - 2 * c))(np.clip(u, 0, 1))
def turn(q, u):                                                         # from no turn to q
    q = np.array(q); q = -q if q[3] < 0 else q; h = np.arccos(np.clip(q[3], -1, 1)); s = np.sin(h)
    return np.array([0, 0, 0, 1.0]) if s < 1e-6 else np.append(q[:3] / s * np.sin(h * u), np.cos(h * u))
W_ = np.linspace(0.04, 1, 30); GO, OUT, LIFT = ease((W_ - 0.36) / 0.46), ease(W_ / 0.3), ease((W_ - 0.12) / 0.34) * (1 - ease((W_ - 0.66) / 0.34))
dirs = [np.array(x, float) for x in ((0, 0, 1), (0, -1, 0), (0, 1, 0), (-1, 0, 0), (1, 0, 0), (0, -0.7, 0.7), (0, 0.7, 0.7), (-0.7, 0, 0.7), (0.7, 0, 0.7), (0, 0, -1))]
units3 = {}
for i in skin: units3.setdefault(root(i), []).append(i)
bad = []; SHORT = (0.2, 0.35, 0.6, 0.9) if BASE == "chassis" else (0.2, 0.35, 0.6, 0.9, 1.25)      # a roof that does not come off: what is in the cabin goes out through a door
for r, ids in units3.items():
    if P[r]["k"] == BASE: P[r]["r"] = [0, 0, 0, 0]; continue
    s, d0 = P[r]["s"], np.array(P[r]["d"]); d0 = d0 / np.linalg.norm(d0); own = np.zeros(NV, bool); go_ = []
    for i in ids:
        p = thin(skin[i]); c = cell(skin[i] + P[i]["o"])
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                for dz in (-1, 0, 1): own[tuple((c + (dx, dy, dz)).T)] = True
        o, e = np.array(P[i]["o"]), np.array(P[i]["f"])
        go_.append(np.stack([rot(turn(P[i]["q"], g), p) + o * (1 - g) + e * g for g in GO], 1))      # points x moments
    M = np.concatenate(go_); hitmap = (stay > s) & ~own
    if len(M) > 6000: M = M[np.random.default_rng(1).choice(len(M), 6000, False)]
    cands = sorted(((0.5 * (1 - d @ d0) + 0.25 * l + 0.3 * h, tuple(d * l), h) for d in [d0] + dirs for l in SHORT for h in (0.25, 0.5, 0.8, 1.1, 1.5, 1.9)), key=lambda x: x[0]); best = None
    for c0, vec, h in cands:
        q = M + ((1 - GO) * OUT)[None, :, None] * np.array(vec) + (h * LIFT)[None, :, None] * np.array([0, 0, 1.0])
        c = cell(q); ok = ((c >= 0) & (c < NV)).all(-1); c = np.clip(c, 0, NV - 1); n_ = (hitmap[c[..., 0], c[..., 1], c[..., 2]] & ok).sum() + 3 * (q[..., 2] < -0.01).sum(); cost = n_ / len(M) * 40 + c0
        if best is None or cost < best[0]: best = (cost, n_ / len(M), vec, h)
        if best[0] < c0: break
    P[r]["r"] = [round(float(x), 3) for x in (*best[2], best[3])]
    if best[1] > 0.02: bad.append((P[r]["k"], round(best[1], 2), P[r]["r"]))
print("ways that still touch something (share of points x moments):", bad)

# ---- axle stands under the frame
if car.get("stands") and not isinstance(car["stands"], dict):
    k, l = car["stands"]; ch = next(i for i in pts if P[i]["k"] == BASE); q = skin[ch] + P[ch]["o"]
    car["stands"] = dict(s=next(p["s"] for p in P if p["k"] == k), at=[[x, y, round(float(q[(abs(q[:, 0] - x) < 0.05) & (abs(q[:, 1] - y) < 0.04), 2].min()), 3)] for x, y in l]); print("stands", car["stands"])
json.dump(car, open(os.path.join(D, "car.json"), "w"), separators=(",", ":"), ensure_ascii=False)
