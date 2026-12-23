"""Fit the four generated cues (Gemini / Lyria) to the cut. No splices inside a groove.

    .venv/bin/python scripts/music_edit.py --labels build/labels.json --out audio/music.wav

Cue D (1:00): a soft pad-and-keys opening.          Cue A (3:00): light groove, a 3-second
break, then the full groove.   Cue B (2:10): one pickup bar, a steady groove, then drums and
bass drop out under a pad.     Cue C (0:59): a low drone, a short build and one big hit.
A and B run at the same tempo (about 102.2 BPM); animate.py pads the cut so that both ends
of the tear-down fall on their common bar grid.

  0. D fades in from the first frame and hands over as the first part lifts.
  1. A from the bar where its beat enters, exactly as the first part flies off.
  2. A hands over to B on a bar line: B's pickup bar plays over A's last bar and A leaves on
     B's first downbeat, so the groove never stops. B is placed so that its drums stop on the
     cut to the top shot; only its pad hangs over the laid-out parts.
  3. C comes in after B's pad has gone; its hit lands as the last part snaps home, it plays
     on under the closing shot and fades out before the end.
Seam times were measured on these takes; the arguments adapt them to other takes.
"""
import argparse
import json
import os
import subprocess
import wave
import numpy as np
from scipy import signal

SR = 48000


def load(path):
    raw = subprocess.run(["ffmpeg", "-v", "error", "-i", path, "-f", "s16le", "-ar", str(SR), "-ac", "2", "-"],
                         check=True, capture_output=True).stdout
    return np.frombuffer(raw, dtype="<i2").reshape(-1, 2).astype(np.float64) / 32768.0


def piece(x, a, b, fin=0.02, fout=0.05):
    y = x[int(a * SR):int(b * SR)].copy()
    ni, no = int(fin * SR), int(fout * SR)
    y[:ni] *= np.linspace(0, 1, ni)[:, None]
    y[-no:] *= (np.cos(np.linspace(0, np.pi, no)) * 0.5 + 0.5)[:, None]
    return y


def low_env(x):
    sos = signal.butter(4, 150, btype="low", fs=SR, output="sos")
    y = signal.sosfilt(sos, x.mean(axis=1))
    k = int(SR * 0.02)
    return np.sqrt(np.convolve(y ** 2, np.ones(k) / k, "same"))


def onset_near(env, t, win=0.16, thr=0.10):
    """Kick nearest to t: where the low band rises through thr."""
    i0, i1 = int((t - win) * SR), int((t + win) * SR)
    seg = env[i0:i1]
    up = np.nonzero((seg[1:] > thr) & (seg[:-1] <= thr))[0]
    if not len(up):
        return t
    return (i0 + up[np.argmin(np.abs(up - (i1 - i0) / 2))]) / SR


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--a", default="audio/lyria/take1_measured_alignment.mp3")
    ap.add_argument("--b", default="audio/lyria/take2_the_measured_pivot.mp3")
    ap.add_argument("--labels", default="build/labels.json")
    ap.add_argument("--out", default="audio/music.wav")
    ap.add_argument("--bar", type=float, default=2.3472, help="bar length, s")
    ap.add_argument("--a-brk", type=float, default=90.90, help="A: break before the drop starts")
    ap.add_argument("--a-drop", type=float, default=94.18, help="A: full groove drops in")
    ap.add_argument("--a-end", type=float, default=169.7, help="A: the full groove ends")
    ap.add_argument("--b-groove", type=float, default=4.77, help="B: first downbeat of the groove")
    ap.add_argument("--b-wait", type=int, default=1, help="bars after B's first downbeat until its groove is full")
    ap.add_argument("--b-gain", type=float, default=1.5, help="matches B's level to the end of A")
    ap.add_argument("--a-late", type=float, default=0.068,
                    help="A's kicks land this long after its nominal grid (measured against B's with one detector)")
    ap.add_argument("--breath", type=float, default=0.30, help="A fades out over this long before the cut")
    ap.add_argument("--d-tail", type=float, default=9.0, help="blend: D fades out this long after the beat enters")
    ap.add_argument("--beat-in", type=float, default=0.50, help="beat enters this long after the first lift")
    ap.add_argument("--b-pickup", type=float, default=2.42, help="B: first hit of the pickup bar")
    ap.add_argument("--b-stop", type=float, default=120.05, help="B: drums and bass stop")
    ap.add_argument("--a-entry", type=float, default=18.88, help="A: the beat enters")
    ap.add_argument("--d", default="audio/lyria/take4_morning_architecture.mp3")
    ap.add_argument("--d-in", type=float, default=0.95, help="D: first sound")
    ap.add_argument("--d-gain", type=float, default=0.75)
    ap.add_argument("--d-gain-blend", type=float, default=0.50)
    ap.add_argument("--d-shift", type=float, default=0.106, help="D: trim so its beats fall on A's grid")
    ap.add_argument("--pre-low", type=float, default=0.40, help="starting level of kick and bass under the opening")
    ap.add_argument("--pre-gain", type=float, default=1.3, help="level of the groove's percussion under the opening")
    ap.add_argument("--intro", default="blend", choices=("soft", "blend", "groove"),
                    help="soft: melodic cue only; groove: the beat's own build only; blend: both")
    ap.add_argument("--c", default="audio/lyria/take3_the_final_lock.mp3")
    ap.add_argument("--c-hit", type=float, default=18.89, help="C: the big hit after the build")
    ap.add_argument("--c-lead", type=float, default=3.6, help="seconds of C before its hit")
    ap.add_argument("--c-hold", type=float, default=7.0, help="seconds at full level after the hit")
    a = ap.parse_args()
    with open(a.labels) as f:
        L = json.load(f)
    A, B = load(a.a), load(a.b)
    ea, eb = low_env(A), low_env(B)
    drop = onset_near(ea, a.a_drop)
    total = L["t_end"] + 2.5
    out = np.zeros((int(total * SR), 2))

    def put(y, t):
        i = int(round(t * SR))
        y = y[:len(out) - i]
        out[i:i + len(y)] += y

    t_first = L["acts"][0]["t0"] + a.beat_in                # the beat enters here
    ta = t_first - a.a_entry                                # A's zero on the video clock
    tb = L["t_done"] - a.b_stop                             # B's zero on the video clock
    b_full = onset_near(eb, a.b_groove + a.b_wait * a.bar)  # B's first full-groove downbeat
    t_hand = tb + b_full                                    # the cut: A stops, B's groove starts
    bars = (t_hand - ta - drop) / a.bar                     # ... counted from A's drop
    cut = drop + round(bars) * a.bar                        # where A leaves, on its own clock
    off = (bars - round(bars)) * a.bar
    if abs(off) > 0.06:
        print(f"[music_edit] WARNING: the two grooves are {off * 1000:.0f} ms apart at the hand-over")
    if cut > a.a_end:
        print(f"[music_edit] WARNING: cue A runs out {cut - a.a_end:.1f} s before the hand-over")
    # A's kicks do not sit exactly on the nominal grid; slide A so that the beat it would have
    # played next is the very downbeat B comes in on
    late = a.a_late
    ta -= late
    cut += late
    blend = a.intro in ("blend", "groove")
    d_len = t_first + (a.d_tail if a.intro == "blend" else 1.0)
    if a.intro in ("soft", "blend"):                        # the melodic opening cue, on A's beat grid
        D = load(a.d)
        g = a.d_gain if a.intro == "soft" else a.d_gain_blend
        fo = a.d_tail + 1.0 if a.intro == "blend" else 2.4  # in the blend it lingers over the first bars
        put(piece(D, a.d_in + a.d_shift + late, a.d_in + a.d_shift + late + d_len, fin=1.2, fout=fo) * g, 0.0)          # 0
    if a.intro in ("blend", "groove"):
        # the groove arrives early: its first bars play under the opening, percussion first,
        # the low end coming up over the last two bars, so the beat proper lands with weight
        n = int((t_first - 0.25) / a.bar)
        pre = A[int(a.a_entry * SR):int((a.a_entry + n * a.bar) * SR)].copy()
        sos = signal.butter(4, 180, btype="low", fs=SR, output="sos")
        low = signal.sosfiltfilt(sos, pre, axis=0)
        u = np.linspace(0, n, len(pre))                     # position in bars
        rise = np.clip(u / n, 0, 1)
        g_hi = np.clip(u / 0.6, 0, 1) * (0.55 + 0.45 * rise) * a.pre_gain
        # kick and bass: in softly within the first bar, about two thirds of full level by the end
        g_lo = np.clip((u - 0.2) / 0.8, 0, 1) * (a.pre_low + (1.0 - a.pre_low) * rise * rise * (3 - 2 * rise))
        g_hi = np.minimum(g_hi, 1.0 + (g_hi - 1.0) * (1 - rise))    # both bands reach the beat's own level
        pre = (pre - low) * g_hi[:, None] + low * g_lo[:, None]
        no = int(0.02 * SR)
        pre[-no:] *= np.linspace(1, 0, no)[:, None]
        put(pre, ta + a.a_entry - n * a.bar)
    # the two grooves are in different modes (A: Ab, Eb; B: A, D), so they never sound together:
    # A breathes out over its last half beat and B's full groove lands on the next downbeat
    lead = 0.02 if blend else 0.30
    put(piece(A, a.a_entry - lead, cut - 0.03, fin=lead * 0.95, fout=a.breath), ta + a.a_entry - lead)   # 1
    put(piece(B, b_full - 0.012, len(B) / SR, fin=0.010, fout=0.3) * a.b_gain, tb + b_full - 0.012)      # 2
    C = load(a.c)
    tail = total - L["t_slam"] - 0.3
    put(piece(C, a.c_hit - a.c_lead, a.c_hit + tail, fin=1.0, fout=max(1.0, tail - a.c_hold)),   # 3
        L["t_slam"] - a.c_lead)
    peak = np.abs(out).max()
    out *= 0.89 / peak                                      # 1 dB of headroom for the encoders
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    with wave.open(a.out, "wb") as w:
        w.setnchannels(2)
        w.setsampwidth(2)
        w.setframerate(SR)
        w.writeframes((out * 32767).astype("<i2").tobytes())
    print(f"[music_edit] intro '{a.intro}' 0.0-{d_len:.1f}; A's beat in at {t_first:.2f}, full groove {ta + drop:.2f}, "
          f"out at {ta + cut:.2f} ({round(bars)} bars after the drop, grid off by {off * 1000:.0f} ms, A slid {-late * 1000:+.0f} ms); "
          f"B in at {t_hand:.2f} (its {b_full:.2f}), drums stop {L['t_done']:.2f}; "
          f"C in at {L['t_slam'] - a.c_lead:.2f}, hit {L['t_slam']:.2f}, fades from "
          f"{L['t_slam'] + a.c_hold:.1f}; {total:.1f} s -> {a.out}")


if __name__ == "__main__":
    main()
