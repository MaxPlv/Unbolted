# -*- coding: utf-8 -*-
"""All translations of one video in a single JSON for YouTube Studio (see localization/README.md).

    python3 scripts/studio_pack.py --dir localization/defender_shorts/why_seats --out <scratch>/tr.json

Reads <dir>/youtube/<lang>.txt and <dir>/srt/<lang>.srt of every language but English. The page script
localization/studio_translations.js takes the file and fills the "Languages" page with it.
"""
import argparse
import json
import os
import re

NAMES = {"ar": "Arabic", "be": "Belarusian", "de": "German", "es": "Spanish", "fr": "French", "hi": "Hindi",
         "id": "Indonesian", "it": "Italian", "ja": "Japanese", "ko": "Korean", "nl": "Dutch", "pl": "Polish",
         "pt-BR": "Portuguese (Brazil)", "ru": "Russian", "th": "Thai", "tr": "Turkish", "uk": "Ukrainian",
         "vi": "Vietnamese", "zh-Hant": "Chinese (Traditional)"}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dir", required=True)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    out = {}
    for lang, name in NAMES.items():
        with open(os.path.join(a.dir, "youtube", lang + ".txt"), encoding="utf-8") as f:
            m = re.match(r"TITLE \(\d+/100\)\n(.*)\n\nDESCRIPTION \(\d+/5000\)\n(.*)", f.read(), re.S)
        with open(os.path.join(a.dir, "srt", lang + ".srt"), encoding="utf-8") as f:
            srt = f.read()
        out[lang] = dict(name=name, title=m.group(1).strip(), desc=m.group(2).strip(), srt=srt)
        assert len(out[lang]["title"]) <= 100, lang
    with open(a.out, "w", encoding="utf-8") as f:
        json.dump(out, f, ensure_ascii=False)
    print(f"[studio] {len(out)} languages -> {a.out}")


main()
