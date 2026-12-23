"""Millimetres from catalogue diagrams: segments in page pixels + reference parts of known size -> sizes.
python3 scripts/measure_diagrams.py research/porsche911_sizes/<group>_px.csv [--check]
Columns: section,pos,what,x0,y0,x1,y1,zone,ref_mm,ref_source.  A row with ref_mm is a reference; the scale of a (section, zone) is the
median of its references (zone is empty unless the drawing has parts at different scales). `what` is OD, ID, L, W, H, T.
Tested on 602-00 and 906-00: large parts keep one scale within 20 %, fasteners are drawn about 30 % too large - do not use them as references
for big parts."""
import collections, csv, statistics, sys


def load(path):
    rows = [r for r in csv.DictReader(open(path)) if r["section"]]
    for r in rows:
        r["px"] = ((float(r["x1"]) - float(r["x0"])) ** 2 + (float(r["y1"]) - float(r["y0"])) ** 2) ** .5
    return rows


def scales(rows):
    """(section, zone) -> (px per mm, spread of the references, their number)"""
    d = collections.defaultdict(list)
    for r in rows:
        if r["ref_mm"]:
            d[r["section"], r["zone"]].append(r["px"] / float(r["ref_mm"]))
    return {k: (statistics.median(v), max(v) / min(v) - 1, len(v)) for k, v in d.items()}


def sizes(rows):
    """(section, pos) -> list of (what, mm, tolerance in %)"""
    sc, out = scales(rows), collections.defaultdict(list)
    for r in rows:
        k = sc.get((r["section"], r["zone"]))
        if r["ref_mm"]:                                      # a reference keeps its own known size
            out[r["section"], r["pos"]].append((r["what"], float(r["ref_mm"]), 0))
        elif k:
            mm = r["px"] / k[0]
            out[r["section"], r["pos"]].append((r["what"], round(mm) if mm >= 10 else round(mm, 1), max(20, round(k[1] * 100)) if k[2] > 1 else 25))
    return out


if __name__ == "__main__":
    rows = load(sys.argv[1]); sc = scales(rows)
    for k, (v, spread, n) in sorted(sc.items()):
        print(k[0], k[1], f"scale {v:.3f} px/mm, {n} ref., spread {spread:.0%}", "<-- CHECK" if spread > .35 else "")
    print("no scale:", sorted({(r["section"], r["zone"]) for r in rows} - set(sc)))
    if "--check" not in sys.argv:
        for k, v in sizes(rows).items():
            print(*k, "  ".join(f"{w}={m}" for w, m, t in v))
