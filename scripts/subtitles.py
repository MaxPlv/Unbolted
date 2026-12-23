"""Subtitles and YouTube title/description in many languages, from the labels of the film.

The film has no speech: every word in it is the English text drawn over the picture
(scripts/overlay.py). The subtitles carry that text in the viewer's language, at the moment
it is on screen: the part on show with its specs, the names on the pieces, the names of parts
leaving in a group, the titles.

    python3 scripts/subtitles.py extract --labels build/labels_v2.json --dir localization/defender
        -> en.json: every English string once, with a note on where it is used (the translators' source)
    python3 scripts/subtitles.py check --labels build/labels_v2.json --dir localization/defender --langs de,fr
        -> only reports problems in those translations (writes nothing)
    python3 scripts/subtitles.py build --labels build/labels_v2.json --dir localization/defender [--offset 0]
        -> srt/<lang>.srt and youtube/<lang>.txt (title + description) for en.json and every
           <lang>.json beside it; reports missing strings and numbers that changed in translation

--offset (seconds) shifts every cue, if the published video starts later than frame 1 of the film.
--car names the car's package (scripts/<car>/publish.py holds its YouTube text, in English); without
it the car is the name of the --dir folder (localization/fj40 -> fj40).
"""
import os
import re
import sys
import json
import argparse
import importlib

# The YouTube text (title, description, chapters, hashtags), the words of the titles and the names
# that must not be translated are the car's own: scripts/<car>/publish.py (META, CHAPTERS, HASHTAGS,
# UI, KEEP, NAME, SPEC). main() loads them.
META, CHAPTERS, HASHTAGS, UI, KEEP, NAME, SPEC = {}, [], "", {}, (), "", ""
SPECS_SHOWN = 3            # overlay.py shows the first three spec lines of a caption
CAPTION_TAIL = 6           # frames: the caption is still readable while it fades out


def up1(s):
    s = str(s)
    return s[:1].upper() + s[1:]


def extract(L):
    """[(id, english, note)] in order of appearance, each (kind, text) once"""
    out, seen = [], {}

    def add(kind, text, note):
        k = (kind, text)
        if k not in seen:
            sid = f"{kind}.{len([1 for x in seen if x[0] == kind]) + 1:03d}"
            seen[k] = sid
            out.append((sid, text, note))
        return seen[k]

    for i, c in enumerate(L["captions"]):
        add("name", c["title"], f"car part name (heading of a spec panel; part of: {c['group']})")
        for k, v in list(c["lines"])[:SPECS_SHOWN]:
            add("label", up1(k), "spec label, shown as 'label: value'")
            add("value", up1(v), f"spec value: '{up1(k)}' of '{c['title']}'")
    for c in L["callouts"]:
        for it in c["items"][:4]:
            add("name", it["text"], "car part name (label on a piece of a dismantled assembly)")
    for c in L["tags"]:
        add("name", c["text"], "car part name (label on a part being removed)")
    return out, seen


def number_tokens(s):
    """digits groups with separators removed: '165.1 mm' and '165,1 mm' compare equal"""
    sep = "[.,\u066b\u066c\u00a0\u202f ]"
    return sorted(re.sub(sep, "", t) for t in re.findall(r"\d(?:\d|" + sep + r")*\d|\d", s))


WORD_NUMBERS = {"one": "1", "single": "1", "two": "2", "twin": "2", "three": "3", "four": "4", "five": "5",
                "six": "6", "seven": "7", "eight": "8", "nine": "9", "ten": "10", "eleven": "11", "twelve": "12"}


def same_numbers(en, tr):
    """every number of the English is in the translation; the translation may also write as digits
    what the English spells out ('inline six' -> '6기통', 'four-speed' -> '4速'), and nothing else"""
    want, got = number_tokens(en), number_tokens(tr)
    for t in want:
        if t not in got:
            return False
        got.remove(t)
    spelt = [WORD_NUMBERS[w] for w in re.findall(r"[a-z]+", en.lower()) if w in WORD_NUMBERS]
    for t in got:
        if t not in spelt:
            return False
        spelt.remove(t)
    return True


def cues(L, tr, offset=0.0):
    """[(t0, t1, [lines])] in the language of tr (id -> text)"""
    fps, n = L["fps"], L["frames"]
    T = lambda key, text: tr[SEEN[(key, text)]]  # noqa: E731
    slots = [None] * (n + 2)                      # per frame: (priority, content tuple)

    def put(f0, f1, pri, content):
        for f in range(max(1, f0), min(n, f1) + 1):
            if slots[f] is None or slots[f][0] <= pri:
                slots[f] = (pri, content)

    # name tags: parts leaving in a group, one cue per group
    tags = sorted(L["tags"], key=lambda c: c["f0"])
    groups = []
    for c in tags:                                # a group starts within 1.5 s; the next group takes over
        if groups and c["f0"] - groups[-1]["f0"] <= 1.5 * fps:
            groups[-1]["items"].append(c)
            groups[-1]["f1"] = max(groups[-1]["f1"], c["f1"])
        else:
            groups.append({"f0": c["f0"], "f1": c["f1"], "items": [c]})
    for g in groups:
        names = [T("name", c["text"]) for c in sorted(g["items"], key=lambda c: c["f0"])]
        put(g["f0"], g["f1"], 1, tuple(pairs(names)))
    # captions: the part with its specs; once its pieces are labelled, their names instead of the specs
    for c in L["captions"]:
        f1 = c["f1"] + CAPTION_TAIL
        head = T("name", c["title"])
        specs = [f"{tr[SEEN[('label', up1(k))]]}: {tr[SEEN[('value', up1(v))]]}"
                 for k, v in list(c["lines"])[:SPECS_SHOWN]]
        co = [x for x in L["callouts"] if c["f0"] <= x["f0"] <= f1]
        split = co[0]["f0"] if co else f1 + 1
        put(c["f0"], split - 1, 2, (head, *specs))
        if co:
            names = [T("name", it["text"]) for it in co[0]["items"][:4]]
            put(split, max(f1, co[0]["f1"]), 2, (head, *pairs(names)))
    # titles
    for c in L["titles"]:
        f0, f1 = int(c["t0"] * fps) + 1, int(c["t1"] * fps) + 1
        if c["style"] == "count":
            # the count closes the film over the laid-out parts; a film with a hook opens with it too
            sub = "ui.count_sub" if "ASSEMBL" in c["sub"].upper() or "ui.hook_sub" not in tr else "ui.hook_sub"
            put(f0, f1, 3, (tr["ui.count_title"], tr[sub]))
        else:
            put(f0, f1, 3, (NAME, f"{SPEC} · {tr['ui.teardown']}"))
    out, f = [], 1
    while f <= n:
        if slots[f] is None:
            f += 1
            continue
        g = f
        while g + 1 <= n and slots[g + 1] is not None and slots[g + 1][1] == slots[f][1]:
            g += 1
        t0, t1 = (f - 1) / fps + offset, g / fps + offset
        if out and t0 - out[-1][1] < 1e-6 and t1 - t0 < 0.5:   # a sliver between two cues: give it to the last
            out[-1] = (out[-1][0], t1, out[-1][2])
        else:
            out.append((t0, t1, list(slots[f][1])))
        f = g + 1
    return out


def pairs(names):
    """two names to a line"""
    return [" · ".join(names[i:i + 2]) for i in range(0, len(names), 2)]


def stamp(t):
    ms = int(round(t * 1000))
    return f"{ms // 3600000:02d}:{ms // 60000 % 60:02d}:{ms // 1000 % 60:02d},{ms % 1000:03d}"


def srt(cs):
    return "\n".join(f"{i}\n{stamp(a)} --> {stamp(b)}\n" + "\n".join(lines) + "\n"
                     for i, (a, b, lines) in enumerate(cs, 1))


def clock(s):
    return f"{s // 60}:{s % 60:02d}"


def youtube(tr):
    chap = "\n".join(f"{clock(t)} {tr[f'chap.{i + 1:02d}']}" for i, (t, _) in enumerate(CHAPTERS))
    desc = "\n\n".join([tr["meta.p1"], tr["meta.p2"], f"{tr['meta.chapters']}\n{chap}", tr["meta.p3"],
                        tr["meta.disclaimer"], HASHTAGS])
    return tr["meta.title"], desc


def source_strings(L):
    items, seen = extract(L)
    src = {sid: {"en": text, "note": note} for sid, text, note in items}
    for k, (text, note) in {**UI, **META}.items():
        src[k] = {"en": text, "note": note}
    for i, (t, text) in enumerate(CHAPTERS):
        src[f"chap.{i + 1:02d}"] = {"en": text, "note": f"description: chapter title at {clock(t)}"}
    return src, seen


def check(lang, src, tr):
    bad = []
    for k, v in src.items():
        if not str(tr.get(k, "")).strip():
            bad.append(f"{k}: missing")
            continue
        if not same_numbers(v["en"], tr[k]):
            bad.append(f"{k}: numbers {number_tokens(v['en'])} -> {number_tokens(tr[k])}  ({tr[k]})")
        for w in KEEP:
            if w in v["en"] and w not in tr[k]:
                bad.append(f"{k}: '{w}' was translated  ({tr[k]})")
    if len(tr.get("meta.title", "")) > 100:
        bad.append("meta.title: longer than 100 characters")
    extra = set(tr) - set(src)
    if extra:
        bad.append(f"unknown keys: {sorted(extra)[:5]}")
    return bad


def main():
    global SEEN, META, CHAPTERS, HASHTAGS, UI, KEEP, NAME, SPEC
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["extract", "check", "build"])
    ap.add_argument("--langs", default="", help="check: comma list of language files to check")
    ap.add_argument("--labels", required=True)
    ap.add_argument("--dir", required=True)
    ap.add_argument("--offset", type=float, default=0.0)
    ap.add_argument("--car", default="", help="package with publish.py; default: the name of --dir")
    a = ap.parse_args()
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    car = a.car or os.path.basename(os.path.normpath(a.dir))
    try:
        pub = importlib.import_module(car + ".publish")
    except ImportError:
        sys.exit(f"[subs] no scripts/{car}/publish.py: name the car with --car")
    META, CHAPTERS, HASHTAGS, UI, KEEP = pub.META, pub.CHAPTERS, pub.HASHTAGS, pub.UI, pub.KEEP
    NAME, SPEC = pub.NAME, pub.SPEC
    L = json.load(open(a.labels))
    src, SEEN = source_strings(L)
    os.makedirs(a.dir, exist_ok=True)
    if a.cmd == "extract":
        with open(os.path.join(a.dir, "en.json"), "w", encoding="utf-8") as f:
            json.dump(src, f, ensure_ascii=False, indent=1)
        print(f"[subs] {len(src)} strings -> {os.path.join(a.dir, 'en.json')}")
        return
    if a.cmd == "check":
        for lang in a.langs.split(","):
            tr = json.load(open(os.path.join(a.dir, f"{lang}.json"), encoding="utf-8"))
            bad = check(lang, src, tr)
            print(f"[subs] {lang}: {'OK' if not bad else str(len(bad)) + ' problems'}" + "".join(f"\n  {b}" for b in bad))
            if not bad:
                cues(L, tr)            # every string the subtitles need is there
        return
    langs = {"en": {k: v["en"] for k, v in src.items()}}
    for fn in sorted(os.listdir(a.dir)):
        if fn.endswith(".json") and fn != "en.json":
            langs[fn[:-5]] = json.load(open(os.path.join(a.dir, fn), encoding="utf-8"))
    os.makedirs(os.path.join(a.dir, "srt"), exist_ok=True)
    os.makedirs(os.path.join(a.dir, "youtube"), exist_ok=True)
    failed = 0
    for lang, tr in langs.items():
        bad = check(lang, src, tr) if lang != "en" else []
        if any(b.endswith("missing") or b.startswith("unknown") for b in bad):
            print(f"[subs] {lang}: NOT built, {len(bad)} problems:\n  " + "\n  ".join(bad[:12]))
            failed += 1
            continue
        cs = cues(L, tr, a.offset)
        with open(os.path.join(a.dir, "srt", f"{lang}.srt"), "w", encoding="utf-8") as f:
            f.write(srt(cs))
        title, desc = youtube(tr)
        with open(os.path.join(a.dir, "youtube", f"{lang}.txt"), "w", encoding="utf-8") as f:
            f.write(f"TITLE ({len(title)}/100)\n{title}\n\nDESCRIPTION ({len(desc)}/5000)\n{desc}\n")
        note = f"  warnings: {len(bad)}\n  " + "\n  ".join(bad[:12]) if bad else ""
        print(f"[subs] {lang}: {len(cs)} cues, title {len(title)} chars, description {len(desc)} chars{note}")
    sys.exit(1 if failed else 0)


SEEN = {}
main()
