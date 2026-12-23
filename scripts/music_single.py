"""Score from ONE generated track, stretched to the film's length by repeating its own phrases.

The cue (audio/lyria/take6_measured_velocity.mp3, 2:54) is machine-steady: one key, one tempo,
a bar of exactly 2.35296 s and an 8-bar phrase. Layout in bars: groove 1 = 0..32, a break
= 32..40 (it falls to near silence, so it is left out), groove 2 = 40..72, and at bar 72 it
simply stops, without a closing hit. So the film's ending is made here: after the last bar
the piece lands once more on the downbeat that opens its last phrase (bar 64) and that hit
rings out through a long reverb. Every jump below is a whole number of phrases (or the last half
phrase as a tag before the final hit), so the beat, the harmony and the melody line up by
construction. The final hit lands four bars after the car slams back together, which puts the
slam itself on a downbeat.

    python3 scripts/music_single.py [--labels build/labels.json] [--out audio/music.wav]
"""
import argparse
import json
import os
import subprocess
import wave
import numpy as np
from scipy import signal

SR = 48000


def ring_out(hit, seconds=5.5, rt60=4.2, wet=0.55, seed=7):
    """A hall-like tail for the closing hit: decaying noise, darker as it fades."""
    rng = np.random.default_rng(seed)
    n = int(seconds * SR)
    t = np.arange(n) / SR
    out = np.zeros((n + len(hit), 2))
    for c in range(2):
        ir = rng.standard_normal(n) * np.exp(-6.91 * t / rt60)
        bright = signal.sosfilt(signal.butter(2, [150, 6000], btype="band", fs=SR, output="sos"), ir)
        dark = signal.sosfilt(signal.butter(2, [100, 1200], btype="band", fs=SR, output="sos"), ir)
        mix = np.exp(-t / 1.2)
        ir = bright * mix + dark * (1 - mix) * 1.6
        ir[:int(0.012 * SR)] = 0.0                          # pre-delay keeps the hit itself clean
        y = signal.fftconvolve(hit[:, c], ir)[:len(out)]
        out[:len(y), c] = y
    dry = np.sqrt((hit ** 2).mean())
    k = int(0.6 * SR)
    out *= wet * dry / (np.sqrt((out[len(hit):len(hit) + k] ** 2).mean()) + 1e-9)
    return out


def load(path):
    raw = subprocess.run(["ffmpeg", "-v", "error", "-i", path, "-f", "s16le", "-ar", str(SR), "-ac", "2", "-"],
                         check=True, capture_output=True).stdout
    return np.frombuffer(raw, dtype="<i2").reshape(-1, 2).astype(np.float64) / 32768.0


# (from bar, to bar) played in this order; a float start is trimmed to fit the film
PLAN = [(0, 16), (0, 16), (16, 32), (16, 32),               # groove 1, each half twice
        (40, 56), (40, 56), (56, 72), (64, 72), (68, 72),   # groove 2, last phrase again, 4-bar tag
        (64, None)]                                         # the phrase's opening downbeat as the final hit


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--track", default="audio/lyria/take6_measured_velocity.mp3")
    ap.add_argument("--labels", default="build/labels.json")
    ap.add_argument("--out", default="audio/music.wav")
    ap.add_argument("--bar", type=float, default=2.35296)
    ap.add_argument("--first", type=float, default=0.072, help="downbeat of bar 0 in the track, s")
    ap.add_argument("--tag-bars", type=int, default=4, help="bars between the slam and the final hit")
    ap.add_argument("--lead", type=float, default=0.04, help="splices sit this long before a downbeat")
    ap.add_argument("--pickup", type=float, default=0.33, help="groove 2 is entered this early, with its pickup note")
    ap.add_argument("--hit-len", type=float, default=0.75, help="how much of the closing hit is played dry, s")
    ap.add_argument("--ring", type=float, default=0.8, help="level of the hall tail against the hit")
    ap.add_argument("--xf", type=float, default=0.03, help="crossfade at a splice, s")
    ap.add_argument("--soft", type=float, default=-5.0, help="level at the very start, dB; back to 0 by --soft-end")
    ap.add_argument("--soft-end", type=float, default=10.0)
    a = ap.parse_args()
    with open(a.labels) as f:
        L = json.load(f)
    X = load(a.track)
    total = L["t_end"] + 2.5
    bars = sum(q - p for p, q in PLAN[:-1])
    t_hit = L["t_slam"] + a.tag_bars * a.bar                # the final hit on the film's clock
    t_zero = t_hit - bars * a.bar                           # bar 0's downbeat on the film's clock
    at = lambda k: a.first + k * a.bar                      # downbeat of bar k in the track
    out = np.zeros((int(total * SR), 2))
    h = int(a.xf * SR / 2)
    pos = t_zero                                            # film time of the next segment's first downbeat
    marks = []
    for i, (p, q) in enumerate(PLAN):
        enter = a.pickup if p == 40 and PLAN[i - 1][1] != 40 and PLAN[i - 1] != (40, 56) else a.lead
        leave = a.lead
        if q is not None and i + 1 < len(PLAN) and PLAN[i + 1][0] == 40 and q != 56:
            leave = a.pickup                                # the segment before groove 2 gives way early
        s0 = at(p) - enter                                  # track time where this segment starts
        s1 = at(p) + a.hit_len if q is None else at(q) - leave
        f0 = pos - enter                                    # the same instant on the film's clock
        if f0 < 0:                                          # the film starts inside the first segment
            s0, f0 = s0 - f0, 0.0
        i0, i1 = int(round(s0 * SR)) - (h if f0 > 0 else 0), int(round(s1 * SR)) + h
        seg = X[i0:i1].copy()
        equal_power = p == 40 and enter == a.pickup
        ramp = np.linspace(0.0, 1.0, 2 * h)
        if i > 0 and f0 > 0:
            seg[:2 * h] *= (np.sqrt(ramp) if equal_power else ramp)[:, None]
        if q is not None:
            nxt_ep = PLAN[i + 1][0] == 40 and leave == a.pickup
            seg[-2 * h:] *= (np.sqrt(1 - ramp) if nxt_ep else 1 - ramp)[:, None]
        else:                                               # the closing hit: let go of it, the hall carries on
            k = int(a.hit_len * 0.55 * SR)
            seg[-k:] *= (np.cos(np.linspace(0, np.pi, k)) * 0.5 + 0.5)[:, None]
            tail = ring_out(seg, wet=a.ring)
        o = int(round(f0 * SR)) - (h if f0 > 0 else 0)
        o = max(o, 0)
        seg = seg[:len(out) - o]
        out[o:o + len(seg)] += seg
        if q is None:
            tail = tail[:len(out) - o]
            out[o:o + len(tail)] += tail
        marks.append((round(f0, 2), p, q))
        if q is not None:
            pos += (q - p) * a.bar
    n = int(a.soft_end * SR)
    g = 10 ** (a.soft / 20)
    u = np.linspace(0, 1, n)
    out[:n] *= (g + (1 - g) * u * u * (3 - 2 * u))[:, None]
    k = int(0.5 * SR)
    out[:k] *= np.linspace(0, 1, k)[:, None]
    k = int(1.2 * SR)
    out[-k:] *= np.linspace(1, 0, k)[:, None]
    out *= 0.89 / np.abs(out).max()
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    with wave.open(a.out, "wb") as w:
        w.setnchannels(2)
        w.setsampwidth(2)
        w.setframerate(SR)
        w.writeframes((out * 32767).astype("<i2").tobytes())
    print(f"[music_single] {bars} bars before the final hit; film starts {-t_zero + a.first:.2f} s into the track; "
          f"groove 2 in at {t_zero + sum(q - p for p, q in PLAN[:4]) * a.bar:.2f}; slam {L['t_slam']:.2f} on a downbeat; "
          f"final hit {t_hit:.2f}; {total:.1f} s -> {a.out}")
    print("[music_single] segments (film time, from bar, to bar):", marks)


if __name__ == "__main__":
    main()
