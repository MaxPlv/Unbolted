"""Procedural sound design for the tear-down, cut exactly to the animation.

    .venv/bin/python scripts/sound.py --labels build/labels.json --out audio/sfx.wav

Every cue in labels["sfx"] (written by animate.py) becomes a sound, and what it sounds like
depends on what the part is made of (material() below): a body panel booms like sheet metal,
a casting lands with a dull heavy thud, a tyre bounces, glass rings, a seat only rustles.
Air sounds are kept low and dark, and when many parts move together they share one, so a
busy stretch does not turn into hiss. A soft mallet note in the key of the score marks each
featured part arriving in front of the camera.
Everything is synthesised (noise, modal partials, sine thumps) and sent through a synthetic
car-park reverb, so there are no samples and no licences to worry about.
"""
import argparse
import json
import math
import wave
import numpy as np
from scipy import signal

SR = 48000
rng = np.random.default_rng(1994)


def env_exp(n, t60):
    return np.exp(-6.9 * np.arange(n) / (SR * t60))


def bp(x, lo, hi, order=2):
    sos = signal.butter(order, [lo, min(hi, SR * 0.45)], btype="band", fs=SR, output="sos")
    return signal.sosfilt(sos, x)


def lp(x, f, order=2):
    return signal.sosfilt(signal.butter(order, f, btype="low", fs=SR, output="sos"), x)


def hp(x, f, order=2):
    return signal.sosfilt(signal.butter(order, f, btype="high", fs=SR, output="sos"), x)


def fade(x, a=0.004, b=0.01):
    na, nb = min(len(x) // 2, int(SR * a)), min(len(x) // 2, int(SR * b))
    if na:
        x[:na] *= np.linspace(0, 1, na)
    if nb:
        x[-nb:] *= np.linspace(1, 0, nb)
    return x


# ---- building blocks -------------------------------------------------------------------
_BANDS = None


def whoosh(dur, f_a=260.0, f_peak=1500.0, f_b=420.0, peak=0.6, width=0.9):
    """Air moved by a passing part: noise whose colour sweeps up and back down."""
    global _BANDS
    n = int(SR * dur)
    centres = np.geomspace(120, 7000, 9)
    noise = rng.standard_normal(n)
    t = np.linspace(0, 1, n)
    fc = np.where(t < peak, f_a * (f_peak / f_a) ** (t / peak),
                  f_peak * (f_b / f_peak) ** ((t - peak) / (1 - peak)))
    out = np.zeros(n)
    for c in centres:
        band = bp(noise, c / 1.35, c * 1.35)
        w = np.exp(-0.5 * (np.log2(fc / c) / width) ** 2)
        out += band * w
    amp = np.sin(np.pi * np.clip(t, 0, 1) ** (math.log(0.5) / math.log(peak))) ** 2
    return fade(out * amp / (np.abs(out).max() + 1e-9))


def click(f=3800.0, t60=0.018, bright=1.0):
    n = int(SR * max(0.03, t60 * 2.5))
    x = bp(rng.standard_normal(n), f * 0.6, f * 1.7) * env_exp(n, t60 * 0.5)
    ping = np.sin(2 * np.pi * f * np.arange(n) / SR) * env_exp(n, t60)
    return (x * 0.8 + ping * 0.5 * bright)


def ratchet(k=7, rate=24.0, f=3600.0):
    """A few quick pawl clicks: the fastener coming undone."""
    gap = SR / rate
    n = int(gap * k + SR * 0.08)
    out = np.zeros(n)
    pos = 0.0
    for i in range(k):
        c = click(f * rng.uniform(0.92, 1.08), 0.014) * rng.uniform(0.7, 1.0)
        a = int(pos)
        out[a:a + len(c)] += c[:n - a]
        pos += gap * rng.uniform(0.85, 1.12) * (1.0 - 0.02 * i)
    return out


def clunk(size=0.5, hard=1.0):
    """Metal letting go / seating: inharmonic bar partials + a low thump + a noise tick."""
    f0 = float(np.clip(520.0 / (0.35 + size), 140, 1100)) * rng.uniform(0.93, 1.07)
    dur = 0.22 + 0.45 * min(1.5, size)
    n = int(SR * dur)
    t = np.arange(n) / SR
    out = np.zeros(n)
    for ratio, a, d in ((1.0, 1.0, 1.0), (2.76, 0.55, 0.6), (5.40, 0.32, 0.35), (8.93, 0.18, 0.2), (13.3, 0.08, 0.12)):
        out += a * np.sin(2 * np.pi * f0 * ratio * rng.uniform(0.99, 1.01) * t + rng.uniform(0, 6.28)) \
            * env_exp(n, dur * d * 0.9)
    th = np.sin(2 * np.pi * (95 - 40 * np.minimum(1, t / 0.09)) * t) * env_exp(n, 0.10)
    tick = bp(rng.standard_normal(n), 1500, 6000) * env_exp(n, 0.012)
    return fade(out * 0.5 * hard + th * (0.7 + 0.5 * min(1.5, size)) + tick * 0.6, 0.0005, 0.02)


def thud(size=0.5):
    """Something set down on concrete."""
    dur = 0.28 + 0.2 * min(1.5, size)
    n = int(SR * dur)
    t = np.arange(n) / SR
    f = 78 - 26 * np.minimum(1, t / 0.12) - 14 * min(1.5, size)
    body = np.sin(2 * np.pi * np.cumsum(f) / SR) * env_exp(n, 0.16 + 0.1 * min(1.5, size))
    slap = lp(rng.standard_normal(n), 900) * env_exp(n, 0.035)
    return fade(body * 0.9 + slap * 0.55, 0.001, 0.03)


def ticks(k, spread=0.35, f_lo=1800.0, f_hi=5200.0):
    """Many small parts touching down / pulling apart."""
    n = int(SR * (spread + 0.1))
    out = np.zeros(n)
    for _ in range(k):
        c = click(rng.uniform(f_lo, f_hi), rng.uniform(0.008, 0.03), rng.uniform(0.3, 1.0)) * rng.uniform(0.25, 1.0)
        a = int(rng.uniform(0, spread) ** 1.3 / max(spread, 1e-6) ** 0.3 * SR)
        a = min(a, n - len(c) - 1)
        out[a:a + len(c)] += c
    return out


def hiss(dur=0.16):
    n = int(SR * dur)
    return fade(hp(rng.standard_normal(n), 5200) * env_exp(n, dur * 0.5), 0.004, 0.02)


def boom(dur=2.4, f=44.0):
    n = int(SR * dur)
    t = np.arange(n) / SR
    x = np.sin(2 * np.pi * (f + 22 * np.exp(-t / 0.05)) * t) * env_exp(n, dur * 0.55)
    air = lp(rng.standard_normal(n), 420) * env_exp(n, 0.5) * 0.35
    return fade(x + air, 0.002, 0.2)


def riser(dur):
    n = int(SR * dur)
    t = np.linspace(0, 1, n)
    x = whoosh(dur, 180, 5200, 4800, peak=0.97, width=1.2) * t ** 2.2
    tone = np.sin(2 * np.pi * np.cumsum(110 * 2 ** (t * 2.0)) / SR) * t ** 3 * 0.18
    return fade(x + tone, 0.01, 0.01)


# ---- materials -------------------------------------------------------------------------
def material(key):
    """What a part is made of, from its assembly key."""
    k = key.lower()
    has = lambda *w: any(x in k for x in w)  # noqa: E731
    if k.startswith("wheel"):
        return "rubber"
    if has("windscreen", "glass", "lamp", "mirror", "speedo"):
        return "glass"
    if k.startswith("int_"):
        if has("seat_f", "belt", "mat", "bench"):
            return "soft"
        if has("floor", "tunnel", "seat_base"):
            return "sheet"
        if has("pedal", "handbrake", "column"):
            return "tube"
        return "plastic"
    if k.startswith("body_") or has("fuel_tank", "radiator", "intercooler", "cooling_pack"):
        return "sheet"
    if has("hose"):
        return "soft"
    if has("spring"):
        return "spring"
    if has("exhaust", "propshaft", "shock", "arm", "aframe", "panhard", "link", "rod", "damper",
           "shaft", "bumper", "chassis"):
        return "tube"
    if has("tank", "bottle", "reservoir", "air_cleaner", "battery", "heater", "filter"):
        return "plastic"
    return "cast"


def modal(f0, partials, dur, bend=0.0):
    """Sum of decaying partials: (ratio, level, relative decay)."""
    n = int(SR * dur)
    t = np.arange(n) / SR
    out = np.zeros(n)
    for ratio, lev, d in partials:
        f = f0 * ratio * rng.uniform(0.985, 1.015)
        ph = 2 * np.pi * f * (t + bend * 0.05 * np.exp(-t / 0.05))
        out += lev * np.sin(ph + rng.uniform(0, 6.28)) * env_exp(n, max(0.02, dur * d))
    return out


def thump(f_a, f_b, t60, glide=0.08):
    n = int(SR * max(0.12, t60 * 1.6))
    t = np.arange(n) / SR
    f = f_b + (f_a - f_b) * np.exp(-t / glide)
    return np.sin(2 * np.pi * np.cumsum(f) / SR) * env_exp(n, t60)


def puff(dur, lo, hi, attack=0.3):
    """A soft breath of filtered noise (cloth, rubber, air)."""
    n = int(SR * dur)
    t = np.linspace(0, 1, n)
    e = np.where(t < attack, (t / attack) ** 2, ((1 - t) / (1 - attack)) ** 2.5)
    return fade(bp(rng.standard_normal(n), lo, hi) * e)


def pad_to(*xs):
    n = max(len(x) for x in xs)
    out = np.zeros(n)
    for x in xs:
        out[:len(x)] += x
    return out


def impact(mat, size, hard=1.0):
    """One part touching something solid. size ~ radius in metres, hard 0..1.3."""
    sz = min(1.5, size)
    v = rng.uniform(0.94, 1.06)
    if mat == "sheet":           # thin panel: low boom that sags in pitch, short rattle
        f0 = float(np.clip(210 / (0.4 + sz), 90, 330)) * v
        body = modal(f0, ((1, 1.0, 0.9), (1.58, 0.6, 0.6), (2.31, 0.4, 0.45), (3.42, 0.22, 0.3), (5.1, 0.1, 0.2)),
                     0.35 + 0.35 * sz, bend=-1.0)
        x = pad_to(lp(body, 1500) * 0.7, thump(110, 62, 0.11) * 0.6,
                   bp(rng.standard_normal(int(SR * 0.05)), 500, 2200) * env_exp(int(SR * 0.05), 0.02) * 0.25 * hard)
    elif mat == "glass":         # a clear, quiet ring
        f0 = rng.choice([1245.0, 1397.0, 1568.0, 1865.0]) / (0.8 + 0.4 * sz)
        x = pad_to(modal(f0, ((1, 1.0, 1.0), (2.32, 0.45, 0.7), (4.25, 0.2, 0.4)), 0.5) * 0.45,
                   thump(180, 120, 0.04) * 0.3)
    elif mat == "rubber":        # tyre: deep, round, with a second smaller bounce
        a = pad_to(thump(120, 52, 0.16) * 1.0, lp(puff(0.09, 150, 900, 0.1), 700) * 0.5)
        n2 = int(SR * 0.19)
        x = pad_to(a, np.concatenate([np.zeros(n2), a * 0.33]))
    elif mat == "soft":          # cloth, foam, hose: a muffled pat
        x = pad_to(puff(0.16 + 0.1 * sz, 180, 1100, 0.12) * 0.7, thump(95, 60, 0.07) * 0.45)
    elif mat == "plastic":       # hollow moulding: a short woody knock
        f0 = float(np.clip(520 / (0.5 + sz), 260, 760)) * v
        x = pad_to(modal(f0, ((1, 1.0, 1.0), (2.1, 0.4, 0.6), (3.3, 0.15, 0.4)), 0.11) * 0.8,
                   thump(150, 95, 0.05) * 0.4)
    elif mat == "tube":          # bar or pipe: a hollow, nearly harmonic tonk
        f0 = float(np.clip(330 / (0.45 + sz), 170, 520)) * v
        x = pad_to(lp(modal(f0, ((1, 1.0, 1.0), (2.02, 0.5, 0.7), (3.01, 0.28, 0.5), (4.1, 0.12, 0.3)),
                            0.30 + 0.25 * sz), 2600) * 0.6, thump(130, 80, 0.07) * 0.5)
    elif mat == "spring":        # coil: a short springy wobble
        n = int(SR * 0.38)
        t = np.arange(n) / SR
        f = 300 * v * (1 + 0.06 * np.sin(2 * np.pi * 23 * t) * np.exp(-t / 0.12))
        x = pad_to(np.sin(2 * np.pi * np.cumsum(f) / SR) * env_exp(n, 0.22) * 0.45
                   + np.sin(2 * np.pi * np.cumsum(f * 2.71) / SR) * env_exp(n, 0.1) * 0.15,
                   thump(120, 80, 0.05) * 0.4)
    else:                        # "cast": iron and aluminium lumps - dull, heavy, hardly any ring
        f0 = float(np.clip(260 / (0.4 + sz), 110, 420)) * v
        x = pad_to(lp(modal(f0, ((1, 1.0, 1.0), (2.76, 0.4, 0.5), (5.4, 0.15, 0.3)), 0.16 + 0.12 * sz), 1800) * 0.5,
                   thump(92, 44 - 8 * min(1, sz), 0.14 + 0.10 * sz) * (0.8 + 0.4 * min(1, sz)),
                   lp(rng.standard_normal(int(SR * 0.04)), 1200) * env_exp(int(SR * 0.04), 0.02) * 0.3 * hard)
    return fade(x, 0.0008, 0.02)


def unfasten(mat, size):
    """What you hear just before a part lets go."""
    if mat in ("cast", "rubber", "tube", "spring"):     # bolts: a low, slow ratchet
        return ratchet(int(rng.integers(4, 7)), rng.uniform(15, 20), rng.uniform(1500, 2300)), 0.34, 0.20
    if mat == "sheet":                                  # latch / hinge: two dull clicks
        return pad_to(click(1300, 0.02, 0.4), np.concatenate([np.zeros(int(SR * 0.11)), click(950, 0.03, 0.4) * 0.8])), 0.16, 0.22
    if mat == "glass":                                  # the seal peeling off
        return puff(0.28, 700, 2600, 0.7), 0.26, 0.16
    if mat == "soft":
        return puff(0.24, 400, 1800, 0.5), 0.20, 0.16
    return click(1100, 0.03, 0.5), 0.05, 0.18           # plastic clip


def air(dur, size, weight=0.5):
    """A part moving past: low and dark for heavy things, light for small ones. No hiss."""
    lo = 150 + 260 * (1 - weight)
    pk = 420 + 700 * (1 - weight)
    x = whoosh(dur, lo * rng.uniform(0.85, 1.15), pk * rng.uniform(0.85, 1.2), lo * 1.2,
               peak=rng.uniform(0.5, 0.68), width=0.75)
    return lp(x, 1500 + 900 * (1 - weight))


SCALE = (261.63, 311.13, 349.23, 392.0, 466.16, 523.25, 622.25)    # C minor pentatonic, as the score


def chime(i):
    """Soft mallet note that marks a featured part reaching the camera."""
    pat = (0, 2, 3, 1, 4, 3, 2, 5, 3, 4, 1, 3, 6, 4, 2, 3)
    f = SCALE[pat[i % len(pat)]]
    x = modal(f, ((1, 1.0, 1.0), (2.0, 0.22, 0.5), (4.0, 0.10, 0.2), (0.5, 0.35, 0.8)), 1.3)
    n = int(SR * 0.012)
    x[:n] *= np.linspace(0, 1, n) ** 2
    return lp(x, 3200)


def clusters(times, gap):
    """Group sorted event indices whose times are closer than gap."""
    order = sorted(range(len(times)), key=lambda i: times[i])
    out = []
    for i in order:
        if out and times[i] - times[out[-1][-1]] < gap:
            out[-1].append(i)
        else:
            out.append([i])
    return out




# ---- mixer -----------------------------------------------------------------------------
class Mix:
    def __init__(self, seconds):
        self.n = int(SR * (seconds + 4))
        self.dry = np.zeros((self.n, 2))
        self.wet = np.zeros((self.n, 2))

    def add(self, x, t, gain=1.0, pan=0.5, pan1=None, send=0.35):
        a = int(t * SR)
        if a < 0 or a >= self.n:
            return
        x = x[:self.n - a] * gain
        p = np.linspace(pan, pan if pan1 is None else pan1, len(x))
        p = 0.5 + (p - 0.5) * 0.85
        l, r = np.cos(p * np.pi / 2), np.sin(p * np.pi / 2)
        st = np.stack([x * l, x * r], axis=1)
        self.dry[a:a + len(x)] += st
        self.wet[a:a + len(x)] += st * send


def garage_ir(t60=2.1):
    n = int(SR * t60 * 1.15)
    ir = np.zeros((n, 2))
    for ch in range(2):
        tail = rng.standard_normal(n) * env_exp(n, t60)
        tail = lp(hp(tail, 140), 4200)
        tail[:int(SR * 0.018)] = 0
        for _ in range(9):                                   # slap echoes off bare concrete
            d = int(SR * rng.uniform(0.022, 0.13))
            tail[d] += rng.uniform(0.25, 0.7) * rng.choice([-1, 1]) * 6
        ir[:, ch] = tail
    return ir / np.sqrt((ir ** 2).sum(axis=0)).max()


def room_tone(n):
    """Empty car park: ventilation rumble, the hum and faint tick of fluorescent tubes."""
    t = np.arange(n) / SR
    rumble = lp(np.cumsum(rng.standard_normal(n)) * 0.002, 110)
    rumble = hp(rumble, 28)
    rumble /= np.abs(rumble).max() + 1e-9
    air = bp(rng.standard_normal(n), 300, 2400, 1) * 0.05
    rumble = hp(rumble, 60)                                     # no sub rumble, no mains hum
    lfo = 0.8 + 0.2 * np.sin(2 * np.pi * t / 17.0)
    mono = (rumble * 0.45 + air) * lfo
    side = bp(rng.standard_normal(n), 200, 1800, 1) * 0.03
    return np.stack([mono + side, mono - side], axis=1)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--labels", default="build/labels.json")
    ap.add_argument("--out", default="audio/sfx.wav")
    a = ap.parse_args()
    with open(a.labels) as f:
        L = json.load(f)
    fps = L["fps"]
    dur = L["frames"] / fps
    m = Mix(dur)
    T = lambda fr: (fr - 1) / fps  # noqa: E731
    E = [dict(e, t=T(e["f"]), t1=T(e["f1"]), mat=material(e.get("key", ""))) for e in L["sfx"]]
    by = lambda kind: [e for e in E if e["kind"] == kind]  # noqa: E731
    G = lambda e: 0.55 + 0.45 * min(1.0, e["size"] / 0.8)  # noqa: E731
    W = lambda e: float(np.clip(e["size"] / 0.9, 0.0, 1.0))  # noqa: E731   heaviness for air()
    used = {}

    def note(what, n=1):
        used[what] = used.get(what, 0) + n

    # a featured part: unfasten, let go, fly to the camera, come apart, go to the floor
    for i, e in enumerate(by("release")):
        pre, lead, gain = unfasten(e["mat"], e["size"])
        m.add(pre, e["t"] - lead, gain * G(e), e["x"], send=0.25)
        m.add(impact(e["mat"], e["size"], 1.0), e["t"], 0.55 * G(e), e["x"], send=0.45)
        note("release " + e["mat"])
    for i, e in enumerate(by("whoosh")):
        d = max(0.6, e["t1"] - e["t"] + 0.3)
        d *= rng.uniform(0.75, 1.1)
        m.add(air(d, e["size"], W(e)), e["t"] - 0.1, 0.18 * G(e), e["x"], 0.35, send=0.3)
        m.add(chime(i), e["t1"] - 0.05, 0.16, 0.38, send=0.55)
    for e in by("explode"):
        k = int(min(14, 3 + e["n"] * 0.5))
        m.add(ticks(k, 0.5, 900, 2600), e["t"] + 0.03, 0.20, e["x"], send=0.3)
        m.add(puff(0.5, 300, 1500, 0.25), e["t"], 0.16, e["x"], send=0.3)
        m.add(impact(e["mat"], e["size"] * 0.5, 0.6), e["t"] + 0.02, 0.22, e["x"], send=0.4)
    for e in by("sub"):          # a component pulled out for a call-out: a small knock, a breath
        m.add(impact(e["mat"], 0.15, 0.5), e["t"], 0.16, e["x"], send=0.3)
        m.add(puff(max(0.35, e["t1"] - e["t"]), 350, 1300, 0.5), e["t"], 0.10, e["x"], 0.42, send=0.25)
        note("sub " + e["mat"])
    for e in by("sub_back"):
        m.add(impact(e["mat"], 0.15, 0.4), e["t1"], 0.13, e["x"], send=0.3)

    # parts leaving in a group
    for e in by("release_s"):
        m.add(impact(e["mat"], e["size"], 0.7), e["t"], 0.26 * G(e), e["x"], send=0.4)
        note("release " + e["mat"])
    drops = by("drop")
    for grp in clusters([e["t"] for e in drops], 0.45):         # one breath of air per group
        es = [drops[i] for i in grp]
        big = max(es, key=lambda e: e["size"])
        if big["size"] < 0.45:                                  # small things make no wind
            continue
        t0, t1 = min(e["t"] for e in es), max(e["t1"] for e in es)
        x0 = float(np.mean([e["x"] for e in es]))
        m.add(air(max(0.6, (t1 - t0) * rng.uniform(0.7, 1.0)), big["size"], W(big)), t0,
              0.12 * G(big) * min(1.4, len(es) ** 0.25), 0.35, x0, send=0.35)
        note("air (shared)")
    lands = by("land")
    for grp in clusters([e["t"] for e in lands], 0.10):         # things landing together share the level
        k = len(grp) ** 0.5
        for j, i in enumerate(grp):
            e = lands[i]
            m.add(impact(e["mat"], e["size"], 0.8), e["t"] - 0.02 + 0.035 * j, 0.50 * G(e) / k, e["x"], send=0.5)
            if e["n"] > 3 and j == 0:
                m.add(ticks(min(12, e["n"] // 2), 0.4, 800, 2400), e["t"] - 0.28, 0.14, e["x"], send=0.4)
            note("land " + e["mat"])

    # the reassembly: no air per part, only each one seating, the big ones louder
    rets = by("return")
    big = sorted(rets, key=lambda e: -e["size"])[:10]
    for grp in clusters([e["t1"] for e in rets], 0.07):
        k = len(grp) ** 0.5
        for i in grp:
            e = rets[i]
            m.add(impact(e["mat"], e["size"], 0.9), e["t1"] - 0.02, (0.34 if e in big else 0.20) * G(e) / k,
                  e["x"], send=0.45)
    for e in by("topshot"):
        m.add(boom(3.0), e["t"], 0.8, 0.5, send=0.6)
    for e in by("reassemble"):
        m.add(lp(riser(max(1.0, e["t1"] - e["t"])), 3000), e["t"], 0.30, 0.5, send=0.35)
    for e in by("slam"):
        m.add(boom(2.6, 50), e["t"], 0.9, 0.5, send=0.6)
        m.add(impact("sheet", 1.4, 1.2), e["t"], 0.7, 0.5, send=0.6)
        m.add(impact("cast", 1.0, 1.0), e["t"] + 0.04, 0.5, 0.45, send=0.6)
    st = L.get("stands")
    if st:                                                      # the axle stands: roll in, posts up
        for t, sign in ((st["t_in"], 1), (st["t_out"], -1)):
            m.add(lp(puff(1.1, 120, 600, 0.5), 700), t + (0.0 if sign > 0 else 0.3), 0.10, 0.6, 0.45, send=0.3)
            m.add(ratchet(5, 16, 1700), t + (1.12 if sign > 0 else 0.0), 0.12, 0.45, send=0.25)
        m.add(impact("tube", 0.5, 0.7), st["t_in"] + 1.47, 0.22, 0.45, send=0.4)

    ir = garage_ir()
    wet = np.stack([signal.fftconvolve(m.wet[:, c], ir[:, c])[:m.n] for c in range(2)], axis=1)
    out = m.dry + wet * 0.9
    out = out[:int(SR * (dur + 2.5))]
    tone = room_tone(len(out))
    nt = int(SR * 4.0)
    tone[:nt] *= (np.linspace(0, 1, nt) ** 2)[:, None]          # the room creeps in, it does not start
    out += tone * 0.05
    duck = np.ones(len(out))                                    # a breath of quiet before the last hit
    for e in by("slam"):
        i0, i1, i2 = (int((e["t"] + d) * SR) for d in (-0.42, -0.10, -0.01))
        duck[i0:i1] = np.linspace(1, 0.4, i1 - i0)
        duck[i1:i2] = 0.4
    out *= duck[:, None]
    out = np.stack([lp(out[:, c], 9000) for c in range(2)], axis=1)
    # glue: soft limiter, fades
    peak = np.abs(out).max()
    out = np.tanh(out / peak * 1.6) / np.tanh(1.6) * 0.70
    nf = int(SR * (0.08 if L.get("t_hook") else 1.5))           # a film that opens on its hook starts at once
    out[:nf] *= np.linspace(0, 1, nf)[:, None]
    out[-nf:] *= np.linspace(1, 0, nf)[:, None]
    import os
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    with wave.open(a.out, "wb") as w:
        w.setnchannels(2)
        w.setsampwidth(2)
        w.setframerate(SR)
        w.writeframes((np.clip(out, -1, 1) * 32767).astype("<i2").tobytes())
    print(f"[sound] {len(L['sfx'])} cues, {len(out) / SR:.1f} s -> {a.out}")
    print("[sound] " + ", ".join(f"{k} x{v}" for k, v in sorted(used.items())))


if __name__ == "__main__":
    main()
