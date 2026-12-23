"""Synthesised underscore, scored to the cut (temp track until a generated one replaces it).

    .venv/bin/python scripts/music.py --labels build/labels.json --out audio/music_synth.wav

100 BPM, D minor, four chords. The arrangement follows the timeline written by animate.py:
dark pad under the intro, the groove comes in when the tear-down starts, a second layer
towards the middle, a lighter stretch before the end, everything but pad and sub drops out
for the top shot of the laid-out parts, a roll under the reassembly and a major chord when
the last part lands. No samples: oscillators, noise and filters only.
"""
import argparse
import json
import os
import wave
import numpy as np
from scipy import signal

SR = 48000
BPM = 100.0
BEAT = 60.0 / BPM
BAR = 4 * BEAT
S16 = BEAT / 4
rng = np.random.default_rng(90)

#            pad voicing              bass
CHORDS = [((62, 65, 69, 76), 38),     # Dm(add9)
          ((58, 62, 65, 69), 34),     # Bbmaj7
          ((53, 57, 60, 67), 41),     # F(add9)
          ((55, 60, 64, 67), 36)]     # C
CH_BARS = 2
FINAL = ((50, 57, 62, 66, 69, 76), 38)  # D major add9: the pay-off


def hz(m):
    return 440.0 * 2 ** ((m - 69) / 12.0)


def sos_lp(f, order=2):
    return signal.butter(order, min(f, SR * 0.45), btype="low", fs=SR, output="sos")


def lp(x, f, order=2):
    return signal.sosfilt(sos_lp(f, order), x, axis=0)


def hp(x, f, order=2):
    return signal.sosfilt(signal.butter(order, f, btype="high", fs=SR, output="sos"), x, axis=0)


def saw(f, n, ph=0.0):
    return 2.0 * ((f * np.arange(n) / SR + ph) % 1.0) - 1.0


def dec(n, t60):
    return np.exp(-6.9 * np.arange(n) / (SR * t60))


class Bus:
    def __init__(self, seconds):
        self.n = int(SR * seconds)
        self.a = np.zeros((self.n, 2))

    def add(self, x, t, gain=1.0, pan=0.5):
        i = int(round(t * SR))
        if i >= self.n or i < 0:
            return
        if x.ndim == 1:
            x = np.stack([x * np.cos(pan * np.pi / 2), x * np.sin(pan * np.pi / 2)], axis=1) * 1.414
        x = x[:self.n - i]
        self.a[i:i + len(x)] += x * gain


# ---- voices ----------------------------------------------------------------------------
def pad_chord(notes, dur, cutoff, rel=1.6, att=0.7):
    n = int(SR * (dur + rel))
    out = np.zeros((n, 2))
    for m in notes:
        for ch in range(2):
            v = sum(saw(hz(m) * 2 ** (c / 1200.0), n, rng.random()) for c in rng.uniform(-9, 9, 3))
            out[:, ch] += v / 3.0
        out[:, 0] += 0.25 * np.sin(2 * np.pi * hz(m + 12) * np.arange(n) / SR)
        out[:, 1] += 0.25 * np.sin(2 * np.pi * hz(m + 12) * np.arange(n) / SR + 1.0)
    out = lp(out, cutoff, 2) / len(notes)
    env = np.ones(n)
    na, nr = int(SR * att), int(SR * rel)
    env[:na] = np.linspace(0, 1, na) ** 1.5
    env[-nr:] = np.linspace(1, 0, nr) ** 1.5
    return out * env[:, None]


_pl = {}


def pluck(m, bright):
    key = (m, round(bright, 1))
    if key not in _pl:
        n = int(SR * 0.5)
        raw = saw(hz(m), n) * 0.6 + np.sign(saw(hz(m) * 1.003, n, 0.3)) * 0.25
        hi = lp(raw, 1800 + 4200 * bright) * dec(n, 0.09)
        lo = lp(raw, 700) * dec(n, 0.32)
        x = hi * (0.5 + 0.6 * bright) + lo * 0.7
        x[:48] *= np.linspace(0, 1, 48)
        _pl[key] = x
    return _pl[key]


def kick(soft=False):
    n = int(SR * 0.42)
    t = np.arange(n) / SR
    f = 44 + 95 * np.exp(-t / 0.035)
    x = np.sin(2 * np.pi * np.cumsum(f) / SR) * dec(n, 0.30)
    c = hp(rng.standard_normal(n), 2500) * dec(n, 0.006) * (0.12 if soft else 0.3)
    return np.tanh((x + c) * 1.5) * 0.8


def hat(open_=False):
    n = int(SR * (0.22 if open_ else 0.06))
    return hp(rng.standard_normal(n), 7000) * dec(n, 0.12 if open_ else 0.03)


def rim():
    n = int(SR * 0.12)
    t = np.arange(n) / SR
    x = (np.sin(2 * np.pi * 1750 * t) + 0.6 * np.sin(2 * np.pi * 2630 * t)) * dec(n, 0.03)
    return x + signal.sosfilt(signal.butter(2, [900, 5000], btype="band", fs=SR, output="sos"),
                              rng.standard_normal(n)) * dec(n, 0.05) * 0.5


def tick(f=3300):
    n = int(SR * 0.05)
    return np.sin(2 * np.pi * f * np.arange(n) / SR) * dec(n, 0.012)


def bass_note(m, dur, grit):
    n = int(SR * (dur + 0.06))
    t = np.arange(n) / SR
    x = np.sin(2 * np.pi * hz(m) * t) + 0.35 * np.sin(2 * np.pi * hz(m) * 2 * t)
    x += lp(saw(hz(m), n), 420 + 500 * grit) * (0.25 + 0.5 * grit)
    env = np.minimum(1, t / 0.006) * np.exp(-t / (0.22 + dur * 0.5))
    env[-int(SR * 0.05):] *= np.linspace(1, 0, int(SR * 0.05))
    return np.tanh(x * env * 1.3)


def reverb_ir(t60=3.2):
    n = int(SR * t60)
    ir = rng.standard_normal((n, 2)) * dec(n, t60)[:, None]
    ir = lp(hp(ir, 250), 6000)
    ir[:int(SR * 0.02)] = 0
    return ir / np.sqrt((ir ** 2).sum(axis=0)).max()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--labels", default="build/labels.json")
    ap.add_argument("--out", default="audio/music_synth.wav")
    a = ap.parse_args()
    with open(a.labels) as f:
        L = json.load(f)
    fps = L["fps"]
    t_intro, t_done, t_re, t_end = L["t_intro"], L["t_done"], L["t_re"], L["t_end"]
    t_slam = t_end - 4.0 if "t_slam" not in L else L["t_slam"]
    total = t_end + 3.0
    bar0 = int(round(t_intro / BAR))                    # groove enters on this bar
    bar_done = int(t_done // BAR)                       # last (partial) bar before the top shot
    span = max(1, bar_done - bar0)

    def energy(bar):
        """0..1 over the tear-down, by bar."""
        if bar < bar0:
            return 0.0
        u = (bar - bar0) / span
        if u < 0.06:
            return 0.5
        if u < 0.36:
            return 0.62
        if u < 0.70:
            return 0.85
        if u < 0.84:
            return 0.55
        return 0.95

    pad, arp, drums, bass = Bus(total), Bus(total), Bus(total), Bus(total)
    duck = np.ones(int(SR * total))
    k_hard, k_soft = kick(), kick(True)
    n_bars = int(total / BAR) + 1
    for bar in range(n_bars):
        tb = bar * BAR
        notes, root = CHORDS[(bar // CH_BARS) % len(CHORDS)]
        e = energy(bar)
        after = tb >= t_done                            # top shot and what follows
        # --- pad: one swell per chord
        if bar % CH_BARS == 0 and tb < t_slam - 0.5:
            intro = bar < bar0
            cut = 600 + (500 if intro else 1500 * e) + (1400 if after else 0)
            g = 0.50 if intro else (0.62 if after else 0.34 + 0.10 * e)
            pad.add(pad_chord(notes, CH_BARS * BAR, cut), tb, g)
        if tb >= t_done - 1e-6 or bar < bar0:
            if bar % CH_BARS == 0 and tb < t_slam - 1.0:  # a held sub under pad-only passages
                bass.add(bass_note(root, CH_BARS * BAR * 0.9, 0.0) * 0.6, tb, 0.5)
            if bar < bar0 and bar >= bar0 - 4:           # the arp sneaks in before the drums
                for s in range(0, 16, 2):
                    m = notes[(s // 2) % 3] + 12
                    arp.add(pluck(m, 0.15), tb + s * S16, 0.10 + 0.03 * (bar - bar0 + 4), 0.3 + 0.4 * ((s // 2) % 2))
            continue
        if tb + BAR > t_done:                            # leave the bar before the cut half empty
            e *= 0.6
        # --- arp: 16ths over the chord, two octaves at higher energy
        seq = [0, 2, 1, 2, 3, 2, 1, 2, 0, 2, 1, 3, 2, 1, 2, 3]
        for s in range(16):
            ts = tb + s * S16
            if ts >= t_done:
                break
            if e < 0.6 and s % 2 == 1 and s not in (7, 15):
                continue
            m = notes[seq[(s + 3 * (bar % 2)) % 16] % len(notes)] + (12 if (e > 0.8 and s % 4 == 2) else 0)
            vel = (1.0 if s % 4 == 0 else 0.62) * (0.8 + 0.4 * rng.random())
            arp.add(pluck(m, e * (0.6 + 0.4 * rng.random())), ts, 0.20 * vel, 0.5 + 0.38 * np.sin(s * 1.9 + bar))
        # --- drums
        four = e > 0.8
        for b in range(4):
            ts = tb + b * BEAT
            if ts >= t_done:
                break
            if four or b in (0, 2):
                drums.add(k_hard if four or b == 0 else k_soft, ts, 0.85 if b == 0 else 0.7)
                i = int(ts * SR)
                m = min(len(duck) - i, int(SR * 0.32))
                duck[i:i + m] = np.minimum(duck[i:i + m], 1 - 0.55 * np.exp(-np.arange(m) / (SR * 0.11)))
            if b in (1, 3):
                drums.add(rim(), ts, 0.30 if e > 0.58 else 0.18, 0.56)
            drums.add(hat(), ts + BEAT / 2, 0.16 + 0.10 * e, 0.62)
            if e > 0.8:
                drums.add(hat(), ts + BEAT / 4, 0.07, 0.4)
                drums.add(hat(b == 3), ts + 3 * BEAT / 4, 0.09, 0.66)
        if bar % 2 == 1 and tb + BAR < t_done:           # ratchet-like pick-up into the next bar
            for k in range(3):
                drums.add(tick(3000 + 500 * k), tb + BAR - (3 - k) * S16 / 2 - S16, 0.10 + 0.04 * k, 0.3 + 0.2 * k)
        if bar % 8 == 7 and e > 0.58 and tb + BAR < t_done:
            drums.add(k_soft, tb + 3.5 * BEAT, 0.6)
        # --- bass: eighths with holes
        pat = [1, 0, 1, 1, 0, 1, 0, 1] if e > 0.58 else [1, 0, 0, 1, 0, 0, 1, 0]
        for s, on in enumerate(pat):
            ts = tb + s * BEAT / 2
            if on and ts < t_done:
                mm = root + (12 if (s == 7 and bar % 2 == 1) else 0)
                bass.add(bass_note(mm, BEAT / 2 * (0.9 if s % 2 else 0.6), e), ts, 0.50)

    # --- reassembly: accelerating roll and a rising line, then the chord
    t = t_re
    step = BEAT / 2
    while t < t_slam - 0.03:
        u = (t - t_re) / (t_slam - t_re)
        drums.add(rim(), t, 0.10 + 0.30 * u, 0.5 + 0.3 * np.sin(t * 9))
        drums.add(tick(2400 + 2600 * u), t, 0.06 + 0.16 * u, 0.5 - 0.3 * np.sin(t * 7))
        arp.add(pluck(62 + [0, 3, 7, 10, 12, 15, 19, 24][min(7, int(u * 8))], u), t, 0.10 + 0.16 * u, rng.random())
        step = BEAT / 2 if u < 0.4 else BEAT / 4 if u < 0.8 else BEAT / 8
        t += step
    drums.add(k_hard, t_slam, 1.0)
    drums.add(hat(True), t_slam, 0.25)
    tail = total - t_slam
    pad.add(pad_chord(FINAL[0], tail - 2.6, 3600, rel=2.6, att=0.02), t_slam, 0.85)
    bass.add(bass_note(FINAL[1], tail * 0.8, 0.2), t_slam, 0.7)
    for k, m in enumerate([74, 78, 81, 86, 81, 78, 74, 69, 74, 78, 81, 86]):
        arp.add(pluck(m, 0.7 - 0.05 * k), t_slam + (k + 1) * S16 * 2, 0.22 * (1 - k / 14), 0.2 + 0.6 * (k % 2))

    # --- mix
    dk = duck[:, None]
    arp_d = arp.a.copy()                                   # ping-pong delay on the arp
    d = int(SR * BEAT * 0.75)
    for k in range(1, 5):
        g = 0.42 ** k
        sh = np.zeros_like(arp.a)
        sh[d * k:] = arp.a[:-d * k]
        arp_d += (sh[:, ::-1] if k % 2 else sh) * g
    send = pad.a * 0.5 + arp_d * 0.35 + drums.a * 0.12
    ir = reverb_ir()
    wet = np.stack([signal.fftconvolve(send[:, c], ir[:, c])[:len(send)] for c in range(2)], axis=1)
    mix = pad.a * dk * 1.0 + arp_d * (0.6 + 0.4 * dk) + drums.a + lp(bass.a, 900) * dk * 0.9 + wet * 0.55
    mix = hp(mix, 28)
    n = len(mix)
    tt = np.arange(n) / SR
    g = np.ones(n)
    g *= np.clip(tt / 2.0, 0, 1)                           # fade in
    g *= np.clip((total - tt) / 2.5, 0, 1)                 # fade out
    mix *= g[:, None]
    mix = np.tanh(mix / (np.percentile(np.abs(mix), 99.9) + 1e-9) * 1.1) * 0.8
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    with wave.open(a.out, "wb") as w:
        w.setnchannels(2)
        w.setsampwidth(2)
        w.setframerate(SR)
        w.writeframes((np.clip(mix, -1, 1) * 32767).astype("<i2").tobytes())
    print(f"[music] {n / SR:.1f} s, groove from {bar0 * BAR:.1f} s, top shot {t_done:.1f} s, "
          f"final chord {t_slam:.1f} s -> {a.out}")


if __name__ == "__main__":
    main()
