"""Parts list of one car out of the Land Rover IPC for Defender XD (300Tdi): refs/catalogues/uk-mod-defender-tul-tum-hs.pdf
.venv/bin/python scripts/parts_list_defender.py [--dump 489,521]  ->  research/defender_parts.csv (same columns as porsche911_parts.csv)
The catalogue is the military one: pages for the 110, ambulance, waterproof, winterised, FFR radio and stowage are skipped (SKIP),
so are single rows remarked that way. What a civilian 90 Station Wagon adds is in research/defender_civil.csv (source: Rimmer, manual, photos)."""
import argparse, collections, csv, os, re, fitz
ap = argparse.ArgumentParser(); ap.add_argument("--dump", default=""); a = ap.parse_args()
PDF, OUT = "refs/catalogues/uk-mod-defender-tul-tum-hs.pdf", "research/defender_parts.csv"
SKIP = re.compile(r"\b110\b|AMBUL|WATERPROOF|WINTERISED|FFR|CONVOY|RADIO|JERR|STOWAGE|HELICOPTER|STRETCHER|BLACKOUT|LAMP GUARD|SNOW|SKI|NATO|PINTLE|ROLL PROTECTION|HOOD|"
                  r"SIREN|BEACON|WINTER|AIR CON|AUXILIARY|INTER VEHICLE|SMALL ARMS|SPECIAL VEH|TOWING|PAINTS|FLAG|TWIN|AMMETER|RESUSC|TROPICAL|MAP READING|HAND THROTTLE|SIDE SCREENS|WADING", re.I)
ROW_SKIP = re.compile(r"winteri|waterproof|ambulance|\bFFR\b|\bF[FI]R\b|tropical|\b110\b", re.I)
PN = re.compile(r"^(?=.*\d)[A-Z0-9][A-Z0-9/]{3,12}$")
FIX = re.compile(r"washer|\bnut\b|\bscrew|\bbolt\b|rivet|\bclip\b|\bstud\b|circlip|split pin|\bpin\b|plug blanking|cable tie|grommet|o ring|\bseal|gasket|spacer|\bshim|dowel|\btie\b", re.I)


def lines(pg):
    """[(row, [(col, word)…])] in reading order; the scans are stored turned by 90 degrees."""
    m = pg.rotation_matrix
    w = [(fitz.Rect(x[:4]) * m, x[4]) for x in pg.get_text("words")]
    w = sorted(((r.y0 + r.y1) / 2, r.x0, r.x1, t) for r, t in w)
    out = []
    for y, x0, x1, t in w:
        if out and y - out[-1][0] < 4: out[-1][1].append((x0, x1, t))
        else: out.append([y, [(x0, x1, t)]])
    return [(y, sorted(c)) for y, c in out]


IDX = {int(l.split("\t")[0]): l.rstrip("\n").split("\t")[1].strip(" .-·") for l in open("refs/mod_ipc_index.tsv") if "\t" in l}
d = fitz.open(PDF); rows, skipped, empty = [], [], []
NOT_OURS = {236, 322, 323, 331, 338, 382, 439, 454, 485, 498, 548, 593, 598}      # ambulance, winterised, repair sections, soft top with tailgate, bonnet spare wheel, stowage
for n in range(132, 610):
    if n in NOT_OURS: continue
    L = lines(d[n - 1])
    if str(n) in a.dump.split(","):
        print("==", n, d[n - 1].rotation); [print(round(y), " ".join(f"{t}@{x:.0f}" for x, _, t in c)) for y, c in L]
    head = [(y, c) for y, c in L if any(t.lower().startswith("descr") for *_, t in c)]
    titles = [" ".join(t for x, _, t in c if x > 380) for y, c in L if 125 < y < 145]
    title = " ".join(t for t in titles if t).strip(" .-")
    if " - " not in title or re.search(r"Ill\.|^Page|Description", title): title = IDX.get(n, "")
    if SKIP.search(title) or SKIP.search(IDX.get(n, "")): skipped.append((n, title)); continue
    if not head: empty.append((n, title)); continue
    y0, hc = head[0]
    xd = next(x for x, _, t in hc if t.lower().startswith("descr"))
    xq = next((x for x, _, t in hc if re.match(r"[QO0]t[yv]", t)), xd + 128); xr = next((x for x, _, t in hc if t.lower().startswith("rem")), xq + 20)
    sub, pos, got = "", "", 0
    for y, c in L:
        if y <= y0 + 5: continue
        left = [(x, t) for x, _, t in c if x < xd - 4 and x > 380]
        desc = " ".join(t for x, _, t in c if xd - 4 <= x < xq - 4); qty = " ".join(t for x, _, t in c if xq - 4 <= x < xr - 4); rem = " ".join(t for x, _, t in c if x >= xr - 4)
        txt = " ".join(t for *_, t in c)
        if re.match(r"(Note|Nole|N[o0]te)", txt): break
        pn = next((t.strip(".,") for x, t in left if PN.match(t.strip(".,").upper()) and len(t) > 3), None)
        num = next((t.strip(".,") for x, t in left if re.fullmatch(r"\d{1,2}[.,]?", t)), None)
        if num: pos = num
        if not pn:
            if left and not num: sub = txt
            continue
        if ROW_SKIP.search(rem) or ROW_SKIP.search(sub): continue
        rows.append(dict(p=n, title=title, sub=sub, pos=pos, pn=pn, desc=desc, qty=qty.replace("I", "1").replace("l", "1"), rem=rem)); got += 1
    if not got: empty.append((n, title))
COL = ["раздел", "позиция", "сторона", "номер", "деталь", "кол-во", "вид", "на схеме", "схема", "стр. каталога", "размер", "примечание"]
with open(OUT, "w", newline="") as f:
    w = csv.writer(f, lineterminator="\n"); w.writerow(COL)
    for r in rows:
        w.writerow([f'IPC-{r["p"]} {r["title"]}', r["pos"], "", r["pn"], r["desc"], r["qty"], "крепёж" if FIX.search(r["desc"]) else "деталь", "да" if r["pos"] else "", f'refs/ipc_pages/p{r["p"]}.png', r["p"], "", (r["sub"] + " | " + r["rem"]).strip(" |")])
c = collections.Counter("крепёж" if FIX.search(r["desc"]) else "деталь" for r in rows)
print("pages", len({r["p"] for r in rows}), "rows", len(rows), dict(c), "| skipped pages", len(skipped), "| no rows", len(empty))
print("SKIPPED:", *[f"{n}:{t[:70]}" for n, t in skipped], "NO ROWS:", *[f"{n}:{t[:50]}" for n, t in empty], sep="\n  ")
