"""Voice of the question Shorts, with the local VoiceStudio server (open -a VoiceStudio; 127.0.0.1:3900).

    .venv/bin/python scripts/why_voice.py --car defender [--only seats,ball] [--force] [--gap 0.28]

The narrator is one designed reference take (audio/why/ref/narrator.wav), the same for every car; every line is
cloned from it. Each line is heard back (Whisper, word times); the take with the right words wins.
-> audio/why/<car>/<short>/line_<k>.wav, audio/why/<car>/<short>.wav (the whole voice) and
   build/why/<car>_<short>_voice.json: lines and words with their times, which drive the film's timing (why.py)
"""
import os
import re
import sys
import json
import uuid
import wave
import argparse
import difflib
import importlib
import subprocess
import urllib.request
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "scripts"))
API = "http://127.0.0.1:3900"
SR = 48000
REF = os.path.join(ROOT, "audio/why/ref/narrator.wav")
REF_TEXT = "Every part of this car is there for a reason. Some of them are just a little harder to explain."
NARRATOR = dict(instruct="male, middle-aged, low pitch, british accent", seed=7)
LEAD, TAIL = 0.12, 1.0          # s of air before the first word and after the last


def post(path, fields, files=None, timeout=600):
    b = uuid.uuid4().hex
    body = b""
    for k, v in fields:
        body += f'--{b}\r\nContent-Disposition: form-data; name="{k}"\r\n\r\n{v}\r\n'.encode()
    for k, (fn, data) in (files or {}).items():
        body += (f'--{b}\r\nContent-Disposition: form-data; name="{k}"; filename="{fn}"\r\n'
                 "Content-Type: audio/wav\r\n\r\n").encode() + data + b"\r\n"
    body += f"--{b}--\r\n".encode()
    rq = urllib.request.Request(API + path, data=body, headers={"Content-Type": f"multipart/form-data; boundary={b}"})
    with urllib.request.urlopen(rq, timeout=timeout) as r:
        return r.read(), r.headers.get("Content-Type", "")


def decode(data):
    raw = subprocess.run(["ffmpeg", "-v", "error", "-i", "-", "-f", "f32le", "-ac", "1", "-ar", str(SR), "-"],
                         input=data, capture_output=True, check=True).stdout
    return np.frombuffer(raw, np.float32).astype(np.float64)


def synth(text, seed, speed=1.0, ref=None, instruct=None):
    f = [("text", text), ("language", "English"), ("seed", seed), ("speed", speed), ("effect_preset", "raw"),
         ("num_step", 32)]
    files = {}
    if ref:
        files["ref_audio"] = ("ref.wav", open(ref, "rb").read())
        f.append(("ref_text", REF_TEXT))
    else:
        f.append(("instruct", instruct))
    data, ct = post("/generate", f, files)
    if "json" in ct:
        rec = json.loads(data)
        url = rec.get("audio_url") or rec.get("url") or rec.get("audio_path") or rec.get("path")
        data = open(url, "rb").read() if url.startswith("/") and os.path.exists(url) else \
            urllib.request.urlopen(API + url if url.startswith("/") else url).read()
    y = decode(data)
    if len(y) < SR * 0.2 or np.abs(y).max() < 1e-3:
        return None
    env = np.convolve(np.abs(y), np.ones(960) / 960, "same")          # trim the silence round the words
    on = np.where(env > 0.02 * env.max())[0]
    y = y[max(0, on[0] - int(0.03 * SR)):on[-1] + int(0.08 * SR)]
    k = int(0.008 * SR)
    y[:k] *= np.linspace(0, 1, k)
    y[-k:] *= np.linspace(1, 0, k)
    rms = np.sqrt((y[np.abs(y) > 0.05 * np.abs(y).max()] ** 2).mean())
    y = y * 0.11 / rms                                                  # every line as loud as the next
    return np.tanh(y * 1.1) / 1.1


def save(path, y):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with wave.open(path, "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(SR)
        w.writeframes((np.clip(y, -1, 1) * 32767).astype("<i2").tobytes())


def read(path):
    with wave.open(path) as w:
        return np.frombuffer(w.readframes(w.getnframes()), "<i2").astype(np.float64) / 32767


def norm(s):
    num = {"six": "6", "four": "4", "two": "2", "one": "1"}
    return [num.get(x, x) for x in re.sub(r"[^a-z0-9 ]", " ", s.lower().replace("'", "")).split()]


def hear(path):
    """What Whisper hears: text and words [(word, t0, t1)]."""
    data, _ = post("/v1/audio/transcriptions",
                   [("model", "whisper-1"), ("language", "en"), ("response_format", "verbose_json"),
                    ("timestamp_granularities[]", "word"), ("timestamp_granularities[]", "segment")],
                   {"file": ("a.wav", open(path, "rb").read())}, 300)
    d = json.loads(data)
    ws = d.get("words") or [w for s in d.get("segments", []) for w in s.get("words", [])]
    return d.get("text") or " ".join(s["text"] for s in d.get("segments", [])), \
        [(w.get("word", w.get("text", "")).strip(), float(w["start"]), float(w["end"])) for w in ws]


def align(text, heard, dur):
    """Times for the words as written: from Whisper where they match, shared out between neighbours elsewhere."""
    words = text.split()
    a, b = ["".join(norm(w)) for w in words], ["".join(norm(w[0])) for w in heard]
    t = [None] * len(words)
    for m in difflib.SequenceMatcher(None, a, b, autojunk=False).get_matching_blocks():
        for k in range(m.size):
            t[m.a + k] = [heard[m.b + k][1], heard[m.b + k][2]]
    i = 0
    while i < len(t):
        if t[i] is None:
            j = i
            while j < len(t) and t[j] is None:
                j += 1
            x0, x1 = (t[i - 1][1] if i else 0.0), (t[j][0] if j < len(t) else dur)
            tot = sum(len(w) for w in words[i:j])
            for k in range(i, j):
                t[k] = [x0, x0 + (x1 - x0) * len(words[k]) / tot]
                x0, tot = t[k][1], max(1, tot - len(words[k]))
            i = j
        else:
            i += 1
    return [dict(w=w, t0=round(p[0], 3), t1=round(p[1], 3)) for w, p in zip(words, t)]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--car", default="defender")
    ap.add_argument("--only", default="")
    ap.add_argument("--force", action="store_true")
    ap.add_argument("--gap", type=float, default=0.26, help="s between lines")
    ap.add_argument("--speed", type=float, default=1.08)
    ap.add_argument("--tries", type=int, default=5)
    a = ap.parse_args()
    if not os.path.exists(REF):
        for s in range(6):
            y = synth(REF_TEXT, NARRATOR["seed"] + s, instruct=NARRATOR["instruct"])
            save(REF, y)
            if difflib.SequenceMatcher(None, norm(REF_TEXT), norm(hear(REF)[0])).ratio() > 0.97:
                break
        print("[voice] new narrator:", hear(REF)[0])
    M = importlib.import_module(a.car + ".why_lines")
    for name, lines in M.LINES.items():
        if a.only and name not in a.only.split(","):
            continue
        t, out, track = LEAD, [], [np.zeros(int(LEAD * SR))]
        for k, text in enumerate(lines):
            p = os.path.join(ROOT, f"audio/why/{a.car}/{name}/line_{k}.wav")
            tag = p + ".txt"
            if a.force or not os.path.exists(p) or not os.path.exists(tag) or open(tag).read() != text:
                best = None
                for s in range(a.tries):
                    y = synth(text, 11 + 13 * s, a.speed, ref=REF)
                    if y is None:
                        continue
                    save(p, y)
                    sc = difflib.SequenceMatcher(None, norm(text), norm(hear(p)[0])).ratio()
                    if best is None or sc > best[0] + 1e-6:
                        best = (sc, y, s)
                    if sc > 0.995:
                        break
                save(p, best[1])
                with open(tag, "w") as f:
                    f.write(text)
                print(f"[voice] {name} {k}: match {best[0]:.2f}, try {best[2]}")
            y = read(p)
            txt, ws = hear(p)
            d = len(y) / SR
            w = align(text, ws, d)
            for q in w:
                q["t0"], q["t1"] = round(q["t0"] + t, 3), round(q["t1"] + t, 3)
            out.append(dict(text=text, t0=round(t, 3), t1=round(t + d, 3), words=w))
            print(f"   {t:5.2f}-{t + d:5.2f}  {txt.strip()}")
            track += [y, np.zeros(int(a.gap * SR))]
            t += d + a.gap
        total = t - a.gap + TAIL
        save(os.path.join(ROOT, f"audio/why/{a.car}/{name}.wav"), np.concatenate(track + [np.zeros(int(TAIL * SR))]))
        with open(os.path.join(ROOT, f"build/why/{a.car}_{name}_voice.json"), "w") as f:
            json.dump(dict(car=a.car, short=name, dur=round(total, 3), lines=out, **M.TITLES[name]), f, indent=1)
        print(f"[voice] {name}: {total:.1f} s, {sum(len(x.split()) for x in lines)} words")


if __name__ == "__main__":
    main()
