"""Porsche Classic parts catalogue PDF -> parts.json (every row of every table) and one PNG per illustration.
.venv/bin/python scripts/catalogue_porsche.py <pdf> <out dir> [--dpi 200]
The PDF is Porsche's own copyright: reference for modelling only, never in frame, never passed on."""
import argparse, json, os, re
from concurrent.futures import ProcessPoolExecutor
import fitz

COLS = [("pos", 0, 55), ("num", 55, 160), ("desc", 160, 344), ("remark", 344, 440), ("qty", 440, 486), ("model", 486, 600)]


def rows(page):
    lines = {}
    for x0, y0, x1, y1, w, *_ in page.get_text("words"):
        if 98 < y0 < 800:
            lines.setdefault(round(y0), []).append((x0, w))
    out = []
    for y in sorted(lines):
        r = {c: " ".join(w for x, w in sorted(lines[y]) if a <= x < b) for c, a, b in COLS}
        out.append(r)
    return out


def header(page):
    """Table heading: carries the limits of the whole section (TURBO, 911 SC, 81-, +COUPE) that the bookmarks drop."""
    lines = {}
    for x0, y0, x1, y1, w, *_ in page.get_text("words"):
        if 98 < y0 < 800:
            lines.setdefault(round(y0), []).append((x0, w))
    out = []
    for y in sorted(lines):
        r = sorted(lines[y])
        if r[0][1].startswith("Pos"):
            continue
        if any(55 <= x < 160 for x, _ in r):
            break
        out.append(" ".join(w for _, w in r))
    return " / ".join(out)


def section_pages(doc):
    sec = {}
    for i, p in enumerate(doc):
        m = re.search(r"Illustration:\s*(\d{3}-\d{2})", p.get_text())
        if m:
            sec.setdefault(m.group(1), []).append(i)
    return sec


def render(a):
    pdf, i, path, dpi = a
    if not os.path.exists(path):
        fitz.open(pdf)[i].get_pixmap(dpi=dpi, colorspace=fitz.csGRAY).save(path)
    return path


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("pdf"); ap.add_argument("out"); ap.add_argument("--dpi", type=int, default=200)
    a = ap.parse_args()
    doc = fitz.open(a.pdf)
    titles = {t[1][:6]: t[1][8:] for t in doc.get_toc() if re.match(r"\d{3}-\d{2}:", t[1])}
    os.makedirs(a.out + "/figures", exist_ok=True)
    res, jobs = {}, []
    for s, pages in section_pages(doc).items():
        items, figs, head = [], [], ""
        for i in pages:
            if "Part Number" not in doc[i].get_text():
                figs.append(i)
                continue
            head = head or header(doc[i])
            for r in rows(doc[i]):
                if r["pos"].startswith("Pos"):
                    continue
                if r["num"]:
                    items.append(dict(r, page=i + 1, notes=[]))
                elif r["pos"] == "" and items and not re.match(r"^\s*$", r["desc"] + r["remark"] + r["model"]):
                    items[-1]["notes"].append(" | ".join(x for x in (r["desc"], r["remark"], r["model"]) if x))
        for k, i in enumerate(figs):
            jobs.append((a.pdf, i, f"{a.out}/figures/{s}{'_%d' % (k + 1) if k else ''}.png", a.dpi))
        res[s] = dict(title=titles.get(s, ""), header=head, pages=[pages[0] + 1, pages[-1] + 1], figures=len(figs), items=items)
    json.dump(res, open(a.out + "/parts.json", "w"), indent=1, ensure_ascii=False)
    with ProcessPoolExecutor(8) as ex:
        list(ex.map(render, jobs))
    print(len(res), "sections,", len(jobs), "figures,", sum(len(v["items"]) for v in res.values()), "rows")


if __name__ == "__main__":
    main()
