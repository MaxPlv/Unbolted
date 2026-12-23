"""Sound effects for a Short, cut so they loop.  Needs numpy/scipy: run with the project venv.

    .venv/bin/python scripts/shorts_sound.py --labels build/shorts/engine.json --out audio/shorts/engine_sfx.wav

sound.py does the synthesis from the cues in the labels. It fades its first 1.5 s in and leaves
a reverb tail after the last frame, which is right for the long video and wrong for a loop: the
hook would be silent and the tail cut off. So the cues are rendered with two seconds of lead-in,
the lead-in is dropped, the tail is folded back onto the start, and the result is rotated to open
at labels["f_start"], the frame the video opens at.
"""
import os
import sys
import json
import wave
import argparse
import tempfile
import subprocess
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
PRE, POST, TAIL, HEAD = 2.0, 2.0, 2.5, 0.4


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--labels", required=True)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    with open(a.labels) as f:
        L = json.load(f)
    fps, n = L["fps"], L["frames"]
    sh = int(round(PRE * fps))
    cues = []
    for e in L["sfx"]:
        # sound.py seats a returning part with a tap that the music of a Short buries; here a part
        # going home, or an inner part going back into its unit, lands like a part put down
        if e["kind"] == "return":
            e = dict(e, kind="land", f=e["f1"], n=1)
        elif e["kind"] == "sub_back":
            e = dict(e, kind="land", f=e["f1"], n=1, size=max(0.3, 0.6 * e["size"]))
        cues.append(dict(e, f=e["f"] + sh, f1=e["f1"] + sh))
    pad = dict(L, frames=n + int(round((PRE + POST) * fps)), sfx=cues)
    with tempfile.TemporaryDirectory() as tmp:
        lab, wav = os.path.join(tmp, "l.json"), os.path.join(tmp, "s.wav")
        with open(lab, "w") as f:
            json.dump(pad, f)
        subprocess.run([sys.executable, os.path.join(HERE, "sound.py"), "--labels", lab, "--out", wav], check=True)
        with wave.open(wav) as w:
            sr = w.getframerate()
            x = np.frombuffer(w.readframes(w.getnframes()), "<i2").reshape(-1, 2).astype(np.float64) / 32767
    i0, m = int(PRE * sr), int(round(n / fps * sr))
    body = x[i0:i0 + m].copy()
    tail = x[i0 + m:i0 + m + int(TAIL * sr)]
    k = min(len(tail), m)
    body[:k] += tail[:k] * np.linspace(1, 0, k)[:, None]          # what rings on after the last frame
    head = x[i0 - int(HEAD * sr):i0]
    body[-len(head):] += head * np.linspace(0, 1, len(head))[:, None]   # what starts before the first
    body = np.roll(body, -int(round((L.get("f_start", 1) - 1) / fps * sr)), axis=0)
    body = np.clip(body, -1, 1)
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    with wave.open(a.out, "wb") as w:
        w.setnchannels(2)
        w.setsampwidth(2)
        w.setframerate(sr)
        w.writeframes((body * 32767).astype("<i2").tobytes())
    print(f"[shorts] {len(L['sfx'])} cues, {m / sr:.1f} s loop from frame {L.get('f_start', 1)} -> {a.out}")


if __name__ == "__main__":
    main()
