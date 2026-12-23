# Compact floor layout for the web page: every unit keeps its own arrangement from the video, the units move closer together.
# python3 scripts/web_pack.py web/fj40   (run after web_export.py, needs numpy)
import json, gzip, sys, os
import numpy as np
D = sys.argv[1]; CELL, GAP, CLEAR = 0.05, 0.09, 0.45
car = json.load(open(os.path.join(D, "car.json"))); raw = gzip.open(os.path.join(D, "car.bin")).read(); P = car["parts"]
def rot(q, v):
    x, y, z, w = q; u = np.array([x, y, z]); t = 2 * np.cross(u, v); return v + w * t + np.cross(u, t)
root = lambda i: i if P[i]["p"] < 0 else root(P[i]["p"])
pts = {}
home = []
for pi, mi, nv, ni, ap, an, ai, big, lo, sc in car["blocks"]:
    v = np.frombuffer(raw, np.uint16, nv * 4, ap).reshape(-1, 4)[:, :3] * sc + np.array(lo)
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
order = sorted((r for r in units if P[r]["k"] != "chassis"), key=lambda r: sum(big(w) for _, w in units[r]))
for r in order:                                    # the biggest piece of a unit goes near the car, the rest of the unit around it
    heart = None
    for i, w in sorted(units[r], key=lambda t: big(t[1])):
        mv = place(w, mid if heart is None else heart, 1.25 if heart is None else 1.0)
        if heart is None: heart = (w.min(0) + w.max(0)) / 2 + mv
        P[i].setdefault("f0", P[i]["f"]); f = P[i]["f0"]; P[i]["f"] = [round(f[0] + mv[0], 4), round(f[1] + mv[1], 4), f[2]]
        allp.append(w + mv)
# the frame ends up where the car stood; its small parts lie around it
fr = next(r for r in units if P[r]["k"] == "chassis"); heart = None
for i, w in units[fr]:
    if i == fr:
        mv = mid - (w.min(0) + w.max(0)) / 2
    else:
        mv = place(w, mid, 1.0)
    P[i].setdefault("f0", P[i]["f"]); f = P[i]["f0"]; P[i]["f"] = [round(f[0] + mv[0], 4), round(f[1] + mv[1], 4), f[2]]; allp.append(w + mv)
A = np.concatenate(allp); print("units", len(order), "area %.1f m2" % area, "layout", A.min(0).round(2), A.max(0).round(2), "car", hx, hy)
json.dump(car, open(os.path.join(D, "car.json"), "w"), separators=(",", ":"))
