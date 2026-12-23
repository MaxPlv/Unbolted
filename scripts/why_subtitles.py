"""Subtitles and YouTube texts of one question Short, in every language that has a translation.

    python3 scripts/why_subtitles.py extract --car defender --short seats     # <dir>/en.json from why_lines.py
    (translate <dir>/<lang>.json: the same ids, text only)
    python3 scripts/why_subtitles.py build --car defender --short seats --url https://youtu.be/<full video>

<dir> = localization/<car>_shorts/why_<short>. One cue per spoken sentence, timed by the voice
(build/why/<car>_<short>.json). The closing lines of the description come from the translations of the main
video (localization/<car>/<lang>.json: meta.p3, meta.disclaimer) and of the older Shorts (short.full).
"""
import argparse
import importlib
import json
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)
from short_subtitles import ts, digits  # noqa: E402


def load(path):
    with open(path, encoding="utf-8") as f:
        return json.load(f)


def parts(text, t0, t1):
    """A line that stays longer than 4.5 s and has several sentences is shown as two cues, cut at the sentence end
    nearest to the middle; the moment is taken from the share of the text."""
    cuts = [m.end() for m in re.finditer(r"[.?!؟।？！。]+\s*", text) if m.end() < len(text)]
    if t1 - t0 < 4.5 or not cuts:
        return [(t0, t1, text)]
    c = min(cuts, key=lambda x: abs(x / len(text) - 0.5))
    tm = t0 + (t1 - t0) * min(max(c / len(text), 0.25), 0.75)
    return [(t0, tm - 0.04, text[:c].strip()), (tm, t1, text[c:].strip())]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["extract", "build"])
    ap.add_argument("--car", default="defender")
    ap.add_argument("--short", required=True)
    ap.add_argument("--url", default="")
    ap.add_argument("--full-from", default="engine", help="older Short whose 'full teardown' line is reused")
    a = ap.parse_args()
    W = importlib.import_module(f"{a.car}.why_lines")
    d = os.path.join(ROOT, "localization", f"{a.car}_shorts", f"why_{a.short}")
    os.makedirs(d, exist_ok=True)
    if a.cmd == "extract":
        en = {"short.title": {"en": W.TITLES[a.short]["title"], "note": "YouTube Shorts title, at most 70 characters, a question or an odd fact"},
              "short.p1": {"en": W.ABOUT[a.short], "note": "Shorts description, first paragraph"}}
        for i, s in enumerate(W.LINES[a.short]):
            en[f"line.{i}"] = {"en": s, "note": "subtitle of the narrator's words"}
        with open(os.path.join(d, "en.json"), "w", encoding="utf-8") as f:
            json.dump(en, f, ensure_ascii=False, indent=1)
        print("[why] wrote", d + "/en.json")
        return
    if not a.url:
        raise SystemExit("--url is required for build")
    en = {k: v["en"] for k, v in load(os.path.join(d, "en.json")).items()}
    L = load(os.path.join(ROOT, "build", "why", f"{a.car}_{a.short}.json"))
    bad = 0
    for sub in ("srt", "youtube"):
        os.makedirs(os.path.join(d, sub), exist_ok=True)
    for lang in ["en"] + sorted(f[:-5] for f in os.listdir(d) if f.endswith(".json") and f != "en.json"):
        s = en if lang == "en" else load(os.path.join(d, lang + ".json"))
        m = load(os.path.join(ROOT, "localization", a.car, lang + ".json"))
        full = os.path.join(ROOT, "localization", f"{a.car}_shorts", a.full_from, lang + ".json")
        o = load(full if os.path.exists(full) else full.replace(f"{a.car}_shorts", "defender_shorts"))   # the line names no car
        if lang == "en":
            m, o = ({k: v["en"] for k, v in q.items()} for q in (m, o))
        miss = [k for k in en if not s.get(k)]
        for k in en:
            if k in s and digits(s[k]) != digits(en[k]):
                print(f"[why] {lang}: numbers differ in {k}: {s[k]!r}")
                bad += 1
        if miss or len(s.get("short.title", "")) > 100:
            print(f"[why] {lang}: missing {miss} or the title is over 100 characters")
            bad += 1
            continue
        out = []
        for i, ln in enumerate(L["lines"]):
            t1 = L["lines"][i + 1]["t0"] if i + 1 < len(L["lines"]) else ln["t1"] + 0.4
            t1 = min(t1 - 0.04, ln["t1"] + 0.5)
            for q0, q1, text in parts(s[f"line.{i}"], ln["t0"], t1):
                out.append(f"{len(out) + 1}\n{ts(q0)} --> {ts(q1)}\n{text}\n")
        with open(os.path.join(d, "srt", lang + ".srt"), "w", encoding="utf-8") as f:
            f.write("\n".join(out))
        desc = "\n\n".join([s["short.p1"], f"{o['short.full']} {a.url}", m["meta.p3"], m["meta.disclaimer"], W.HASHTAGS])
        with open(os.path.join(d, "youtube", lang + ".txt"), "w", encoding="utf-8") as f:
            f.write(f"TITLE ({len(s['short.title'])}/100)\n{s['short.title']}\n\nDESCRIPTION ({len(desc)}/5000)\n{desc}\n")
    print(f"[why] {a.short}: srt and youtube texts in {d}, {bad} problem(s)")
    if bad:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
