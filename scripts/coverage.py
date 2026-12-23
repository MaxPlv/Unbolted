"""Every catalogue row must be accounted for in the model: catalogue -> model, not the other way round.
python3 scripts/coverage.py --car porsche911 [--section 804] [--list] [--parts build/porsche911_parts.json]
research/<car>_parts.csv is the list; research/<car>_model.csv holds the decisions, one row per list row:
статус = есть | объединена | нет;  узел = node name in the model (or the node it is merged into);  почему = required for объединена / нет.
New list rows are added with an empty status, decisions already made are kept; rows that left the list are reported, not deleted."""
import argparse, collections, csv, json, os, sys

ap = argparse.ArgumentParser()
ap.add_argument("--car", required=True); ap.add_argument("--section", default=""); ap.add_argument("--list", action="store_true"); ap.add_argument("--parts")
a = ap.parse_args()
KEY, OWN = ["раздел", "позиция", "сторона", "номер", "деталь", "повтор"], ["статус", "узел", "почему"]
src, dst = f"research/{a.car}_parts.csv", f"research/{a.car}_model.csv"

seen, rows = collections.Counter(), []
for r in csv.DictReader(open(src)):
    k = tuple(r[c] for c in KEY[:-1]); seen[k] += 1
    rows.append((k + (str(seen[k]),), r))
old = {tuple(r[c] for c in KEY): r for r in csv.DictReader(open(dst))} if os.path.exists(dst) else {}
with open(dst + ".tmp", "w", newline="") as f:
    w = csv.writer(f, lineterminator="\n"); w.writerow(KEY + ["вид"] + OWN)
    keys = {k for k, _ in rows}
    for k, r in rows:
        w.writerow([*k, r["вид"], *[old.get(k, {}).get(c, "") for c in OWN]])
    gone = [r for k, r in old.items() if k not in keys and r["статус"]]
    for r in gone:
        w.writerow([r[c] for c in KEY + ["вид"] + OWN])
os.replace(dst + ".tmp", dst)

names, bad, todo = None, [], []
if a.parts:
    names = open(a.parts).read()
    json.loads(names)
tab = collections.defaultdict(collections.Counter)
for k, r in rows:
    if not k[0].startswith(a.section):
        continue
    d = old.get(k, {}); st = d.get("статус", "")
    tab[r["вид"]][st or "не решено"] += 1
    if not st: todo.append((k, r))
    elif st not in ("есть", "объединена", "нет"): bad.append((k, f"статус «{st}»"))
    elif st != "есть" and not d["почему"]: bad.append((k, "нет причины"))
    elif st != "нет" and not d["узел"]: bad.append((k, "не указан узел"))
    elif st != "нет" and names is not None and f'"{d["узел"]}"' not in names: bad.append((k, f"узла {d['узел']} нет в модели"))
for kind, c in tab.items():
    print(f"{kind}: " + ", ".join(f"{s} {n}" for s, n in c.most_common()))
for k, why in bad: print("ОШИБКА", *k[:5], "|", why)
for r in gone: print("ВНЕ СПИСКА", r["раздел"], r["позиция"], r["деталь"], r["узел"])
if a.list:
    for k, r in todo: print(*k[:5], "|", r["вид"], "|", r["размер"])
sys.exit(bool(todo or bad or gone))
