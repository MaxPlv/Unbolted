"""Subtitles and YouTube texts for one Short, in every language of the main video.

What is on screen comes from the Short's labels (build/shorts/<name>.json): name tags of the
call-outs, the type block of the part on show (kicker, title, one spec line at a time), the
button at the end, the titles of the reassembly short. Frame by frame the same rules as
shorts_overlay.py decide what can be read; equal runs of frames become one cue, in the order of
the video (it opens at f_start and wraps).

Every English string is looked up first in the main video's reviewed translations (--main, by
its English text), then in the Short's own <dir>/en.json (ids short.* for the YouTube texts,
str.* for on-screen strings the main video does not have), then in the other Shorts of the car
(folders next to <dir>), so a string is translated once.

  python3 scripts/short_subtitles.py extract --short engine     # add missing strings to en.json
  (translate <dir>/<lang>.json: the same ids, text only)
  python3 scripts/short_subtitles.py build --short engine --url https://youtu.be/<full video>

--labels defaults to build/shorts/<short>.json, --dir to localization/defender_shorts/<short>,
--main to localization/defender. build writes <dir>/srt/<lang>.srt and <dir>/youtube/<lang>.txt.
"""
import argparse
import json
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)
import shorts_overlay as SO  # noqa: E402
import overlay as O  # noqa: E402
from overlay import smooth  # noqa: E402

META = {"short.title": "YouTube Shorts title, at most 70 characters; keep 'Land Rover Defender 90'",
        "short.p1": "Shorts description, first line",
        "short.full": "Shorts description; a link to the full video follows on the same line"}
HASHTAGS = "#LandRover #Defender #Teardown #Shorts"
NOTE = "Link below, or on the channel"
SEEN = 0.5          # alpha from which a line counts as on screen
MIN_CUE = 0.4       # s; shorter runs join a neighbour


def p(s):
    return s if os.path.isabs(s) else os.path.join(ROOT, s)


def ts(t):
    ms = int(round(t * 1000))
    return f"{ms // 3600000:02d}:{ms // 60000 % 60:02d}:{ms // 1000 % 60:02d},{ms % 1000:03d}"


def screen(L, fr):
    """[(kind, text)] readable on label frame fr, top to bottom (rows: (label, value))."""
    fps, W, H = L["fps"], 1080, 1920
    t = (fr - 1) / fps
    out = []
    live = [(c, smooth((fr - c["f0"]) / 10) * (1 - smooth((fr - c["f1"]) / 10)))
            for c in L["caps"] if c["f0"] <= fr <= c["f1"] + 10]
    for c, raw in live:
        above = sum(r for o, r in live if o["level"] > c["level"])
        peers = sum(r for o, r in live if o["level"] == c["level"] and o is not c and o["f0"] > c["f0"])
        a = max(0.0, 2 * raw - 1) * max(0.0, 1 - 2 * min(1.0, above + peers))
        if a < SEEN:
            continue
        if c["level"]:
            out.append(("kicker", c["kicker"]))
        out.append(("title", c["title"]))
        rows = c["rows"]
        if rows:
            r0, r1 = c.get("f_rows0", c["f0"] + 8), c.get("f_rows", c["f1"])
            span = max(1, r1 - r0)
            k = max(1, min(len(rows), span // SO.ROW))
            each = span / k
            i = min(k - 1, max(0, int((fr - r0) / each)))
            t0 = r0 + i * each
            ai = a * smooth((fr - t0) / 6) * (1 - smooth((fr - (t0 + each - 6)) / 6) if i < k - 1 else 1)
            if ai >= SEEN:
                out.append(("row", tuple(str(v) for v in rows[i])))
    for c in L["callouts"]:
        if not (c["f0"] <= fr <= c["f1"] + 8):
            continue
        for n, it in enumerate(c["items"]):
            if O.pt(it["track"], fr - c["base"], W, H) is None:
                continue
            a = smooth((fr - c["f0"] - 3 * n) / 8) * (1 - smooth((fr - c["f1"]) / 8))
            if a >= SEEN:
                out.append(("tag", it["text"]))
    if not L["titles"]:
        idle = max(0.0, 1 - 2 * min(1.0, sum(r for _, r in live)))
        if idle * SO.pointer_alpha(fr) >= SEEN:
            out += [("cta", L["cta"]), ("note", L.get("cta_note", NOTE))]
    for c in L["titles"]:
        if not (c["t0"] <= t <= c["t1"]):
            continue
        a = smooth((t - c["t0"]) / 0.5) * (1 - smooth((t - (c["t1"] - 0.4)) / 0.4))
        if a < SEEN:
            continue
        if c["style"] == "count":
            out += [("count", c["title"]), ("row", ("In this 3D model", L["car"]))]
        else:
            out += [("car", L["car"]), ("cta", L["cta"]), ("note", L.get("cta_note", NOTE))]
    return out


WHERE = {"kicker": "small heading over a part name: the unit the part belongs to",
         "title": "part name, big title", "tag": "name tag on a part",
         "cta": "button text at the end of the short", "note": "small line under that button"}


def plain(s):
    """Numbers alone ('24') are shown as they are in every language."""
    return re.fullmatch(r"[\d.,\s]+", s) is not None


def strings(L):
    """{English string: where it shows} for everything the Short shows (but the car's name)."""
    seen = {}
    for fr in range(1, L["frames"] + 1):
        for kind, v in screen(L, fr):
            if kind in ("car", "count"):
                continue
            if kind == "row":
                seen.setdefault(v[0], "spec line: the label before the colon")
                if v[1] != L["car"] and not plain(v[1]):
                    seen.setdefault(v[1], f"spec line: the value after '{v[0]}:'")
            else:
                seen.setdefault(v, WHERE[kind])
    return seen


def cues(L, tr, sep=": "):
    """[(t0, t1, [lines])] in video time; tr maps an English string to the shown one."""
    n, fps, start = L["frames"], L["fps"], L.get("f_start", 1)
    car = L["car"].title()
    runs = []
    for i in range(n):
        fr = (start - 1 + i) % n + 1
        lines, tags = [], []
        for kind, v in screen(L, fr):
            if kind == "row":
                lines.append(f"{tr(v[0])}{sep}{car if v[1] == L['car'] else tr(v[1])}")
            elif kind == "car":
                lines.append(car)
            elif kind == "tag":
                tags.append(tr(v))
            else:
                lines.append(tr(v))
        if tags:                         # the name tags on one line, not a column of them
            lines.append(" · ".join(dict.fromkeys(tags)))
        lines = list(dict.fromkeys(lines))
        if runs and runs[-1][2] == lines:
            runs[-1][1] = i + 1
        else:
            runs.append([i, i + 1, lines])
    out = []
    for r in runs:                       # a run of a few frames is folded into the one before
        if out and (r[1] - r[0]) / fps < MIN_CUE and out[-1][2] and set(r[2]) <= set(out[-1][2]):
            out[-1][1] = r[1]
            continue
        if out and out[-1][2] == r[2]:
            out[-1][1] = r[1]
            continue
        out.append(r)
    kept = []
    for r in out:                        # too short to read: the cue before stays up over it
        if r[2] and (r[1] - r[0]) / fps >= 0.25:
            kept.append(r)
        elif r[2] and kept and kept[-1][1] == r[0]:
            kept[-1][1] = r[1]
    return [(a / fps, b / fps, ls) for a, b, ls in kept]


def digits(s):
    return sorted(re.sub(r"\D", "", s))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["extract", "build"])
    ap.add_argument("--short", required=True)
    ap.add_argument("--labels", default="")
    ap.add_argument("--dir", default="")
    ap.add_argument("--main", default="localization/defender")
    ap.add_argument("--url", default="", help="link to the full video (build)")
    a = ap.parse_args()
    L = json.load(open(p(a.labels or f"build/shorts/{a.short}.json"), encoding="utf-8"))
    SO.L = L
    d = p(a.dir or f"localization/defender_shorts/{a.short}")
    main_dir = p(a.main)
    main_en = {k: v["en"] for k, v in json.load(open(os.path.join(main_dir, "en.json"), encoding="utf-8")).items()}
    en_path = os.path.join(d, "en.json")
    own = json.load(open(en_path, encoding="utf-8")) if os.path.exists(en_path) else {}
    by_main = {v.lower(): k for k, v in main_en.items()}
    by_own = {v["en"].lower(): k for k, v in own.items() if v["en"]}
    sib = {}                             # English -> (folder, id) in the other Shorts of the car
    up = os.path.dirname(d.rstrip("/"))
    for o in sorted(os.listdir(up)) if os.path.isdir(up) else []:
        f = os.path.join(up, o, "en.json")
        if o != os.path.basename(d.rstrip("/")) and os.path.exists(f):
            for k, v in json.load(open(f, encoding="utf-8")).items():
                if k.startswith("str.") or k in ("short.model", "short.cta", "short.note"):
                    sib.setdefault(v["en"].lower(), (os.path.join(up, o), k))
    shown = strings(L)

    if a.cmd == "extract":
        os.makedirs(d, exist_ok=True)
        n = len([k for k in own if k.startswith("str.")])
        for s, where in shown.items():
            if s.lower() in by_main or s.lower() in by_own or s.lower() in sib:
                continue
            n += 1
            own[f"str.{n:02d}"] = {"en": s, "note": f"subtitle of on-screen text: {where}"}
            print(f"[short] new str.{n:02d}: {s!r} ({where})")
        for k, note in META.items():
            own.setdefault(k, {"en": "", "note": note})
        json.dump(own, open(en_path, "w", encoding="utf-8"), ensure_ascii=False, indent=1)
        print(f"[short] {len(shown)} strings on screen, {sum(1 for s in shown if s.lower() in by_main)} "
              f"from the main video, {sum(1 for s in shown if s.lower() in sib and s.lower() not in by_main)} "
              f"from other Shorts; fill the empty short.* texts in {en_path}")
        return

    if not a.url:
        raise SystemExit("--url is required for build")
    langs = ["en"] + sorted(f[:-5] for f in os.listdir(d) if f.endswith(".json") and f != "en.json")
    os.makedirs(os.path.join(d, "srt"), exist_ok=True)
    os.makedirs(os.path.join(d, "youtube"), exist_ok=True)
    en_own = {k: v["en"] for k, v in own.items()}
    bad = 0
    for lang in langs:
        if lang == "en":
            s_own, m = en_own, main_en
        else:
            s_own = json.load(open(os.path.join(d, lang + ".json"), encoding="utf-8"))
            m = json.load(open(os.path.join(main_dir, lang + ".json"), encoding="utf-8"))
        miss = [k for k in own if not s_own.get(k)]
        if miss:
            print(f"[short] {lang}: missing {miss}")
            bad += 1
            continue

        def tr(s):
            if plain(s):
                return s
            k = by_main.get(s.lower())
            if k:
                return m[k]
            k = by_own.get(s.lower())
            if k:
                return s_own[k]
            if s.lower() in sib:
                sd, k = sib[s.lower()]
                if lang == "en":
                    return s
                return json.load(open(os.path.join(sd, lang + ".json"), encoding="utf-8"))[k]
            raise SystemExit(f"[short] no translation of {s!r}: run extract")

        for k in ("short.title", "short.p1"):
            if digits(s_own[k]) != digits(en_own[k]):
                print(f"[short] {lang}: numbers differ in {k}: {s_own[k]!r}")
                bad += 1
        if "Land Rover Defender 90" not in s_own["short.title"] or len(s_own["short.title"]) > 100:
            print(f"[short] {lang}: title must keep 'Land Rover Defender 90' and stay under 100: "
                  f"{s_own['short.title']!r}")
            bad += 1
        cs = cues(L, tr, "\u202f: " if lang == "fr" else ": ")       # French: a thin space before the colon
        srt = "".join(f"{i}\n{ts(t0)} --> {ts(t1)}\n" + "\n".join(lines) + "\n\n"
                      for i, (t0, t1, lines) in enumerate(cs, 1))
        open(os.path.join(d, "srt", lang + ".srt"), "w", encoding="utf-8").write(srt)
        desc = "\n\n".join([s_own["short.p1"], f"{s_own['short.full']} {a.url}", m["meta.p3"],
                            m["meta.disclaimer"], HASHTAGS])
        txt = (f"TITLE ({len(s_own['short.title'])}/100)\n{s_own['short.title']}\n\n"
               f"DESCRIPTION ({len(desc)}/5000)\n{desc}\n")
        open(os.path.join(d, "youtube", lang + ".txt"), "w", encoding="utf-8").write(txt)
        print(f"[short] {lang}: {len(cs)} cues, title {len(s_own['short.title'])} chars")
    if bad:
        raise SystemExit(f"[short] {bad} problem(s)")


if __name__ == "__main__":
    main()
