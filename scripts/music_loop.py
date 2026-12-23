"""Score from ONE generated track that plays from its first bar (the film opens on its hook) and is
stretched to the film's length by repeating its own phrases.

For a track that is one steady groove: one key, one tempo, no break, and a closing hit on a
downbeat. What was measured on the track is in the car's episode.py (MUSIC); animate.py adds the
film's side and writes it all into the labels as "music": the downbeat of bar `start_bar` sits at
film time t0, the car slams back together `bars` bars later, the closing hit comes `tag` bars
after the slam. Played in order (loop = (a, b)):

    bars start_bar .. b           the track, with the last moments of the bar before as a pickup
    bars a .. b                   again, as many 4-bar blocks as the film needs
    bars b .. hit_bar             the track's own run-up to its closing hit
    the hit, ringing out through a hall tail

A band that plays with a live feel does not sit on a ruler: its downbeats wander some tens of
milliseconds around the average grid. So every jump is cut against the kick actually played —
the downbeat that is left out and the one that is jumped to are both located in the audio, and
the second takes the first one's place. What is left over at the slam (the sum of that wander)
is spread over the jumps, a few milliseconds each.

What is left after that is split between the film's start and the slam.

    cd scripts && ../.venv/bin/python music_loop.py --track ../audio/fj40/seventh_mile.mp3 \
        --labels ../build/fj40_labels.json --out ../audio/fj40/music.wav
"""
import argparse
import json
import os
import wave
import numpy as np
from scipy import signal

from music_single import SR, load, ring_out


def kick_curve(X):
    """How fast the low band is rising, per sample: its peaks are the kick drum's attacks."""
    sos = signal.butter(4, 120, btype="low", fs=SR, output="sos")
    lo = signal.sosfiltfilt(sos, X.mean(axis=1))
    k = int(0.005 * SR)
    env = np.sqrt(np.convolve(lo * lo, np.ones(k) / k, mode="same"))
    d = np.maximum(0.0, np.diff(env, prepend=0.0))
    k = int(0.0025 * SR)
    return np.convolve(d, np.ones(k) / k, mode="same")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--track", required=True)
    ap.add_argument("--labels", required=True)
    ap.add_argument("--out", default="audio/music.wav")
    ap.add_argument("--search", type=float, default=0.09, help="a played downbeat is looked for this far from the grid, s")
    ap.add_argument("--lead", type=float, default=0.045, help="splices sit this long before the kick")
    ap.add_argument("--xf", type=float, default=0.03, help="crossfade at a splice, s")
    ap.add_argument("--nudge", type=float, default=0.02, help="most a jump may be shifted to land the slam, s")
    ap.add_argument("--hit-len", type=float, default=1.1, help="how much of the closing hit is played dry, s")
    ap.add_argument("--ring", type=float, default=0.8, help="level of the hall tail against the hit")
    a = ap.parse_args()
    with open(a.labels) as f:
        L = json.load(f)
    M = L["music"]                                          # written by animate.py
    a.bar, a.first, a.hit_bar, start = M["bar"], M["first"], M["hit_bar"], M.get("start_bar", 0)
    a.loop_a, a.loop_b = M["loop"]
    extra = M["bars"] + M["tag"] - (a.hit_bar - start)      # bars to add by repeating blocks
    if extra < 0 or extra % 4:
        raise SystemExit(f"[music_loop] cannot fill {extra} extra bars with 4-bar blocks")
    plan, left = [(start, a.loop_b)], extra
    while left > 0:
        k = min(a.loop_b - a.loop_a, left)
        plan.append((a.loop_a, a.loop_a + k))
        left -= k
    if plan[-1][1] == a.loop_b:                             # the last repeat runs straight on into the run-up
        plan[-1] = (plan[-1][0], a.hit_bar)
    else:
        plan.append((a.loop_b, a.hit_bar))
    X = load(a.track)
    K = kick_curve(X)
    strong = np.percentile(K, 99.9)

    def played(k):
        """Where bar k's downbeat was actually played, and how clear the kick is (0..1)."""
        g = a.first + k * a.bar
        i0, i1 = int((g - a.search) * SR), int((g + a.search) * SR)
        w = K[max(0, i0):i1]
        j = int(np.argmax(w))
        clear = float(w[j] / strong)
        return ((max(0, i0) + j) / SR if clear > 0.25 else g), clear

    # where each segment sits on the film's clock: (track time - film time) is constant inside one
    t_first, c0 = played(start)
    offs, jumps = [t_first - M["t0"]], []
    for (p0, q0), (p1, _) in zip(plan, plan[1:]):
        (tq, cq), (tp, cp) = played(q0), played(p1)         # the downbeat left out, the one jumped to
        offs.append(offs[-1] + tp - tq)
        jumps.append((q0, p1, tq - (a.first + q0 * a.bar), tp - (a.first + p1 * a.bar), cq, cp))
    slam_bar = a.hit_bar - M["tag"]                         # the slam sits on this downbeat of the run-up
    t_slam_music = played(slam_bar)[0] - offs[-1]
    err = t_slam_music - L["t_slam"]
    if jumps:
        step = float(np.clip(-err / len(jumps), -a.nudge, a.nudge))
        offs = [o - step * i for i, o in enumerate(offs)]
    rest = played(slam_bar)[0] - offs[-1] - L["t_slam"]     # what the jumps could not take:
    offs = [o + rest / 2 for o in offs]                     # half of it to the start, half to the slam
    total = L["t_end"] + 2.5
    out = np.zeros((int(total * SR), 2))
    h = int(a.xf * SR / 2)
    ramp = np.linspace(0.0, 1.0, 2 * h)
    marks = []
    for i, (p, q) in enumerate(plan):
        last = i == len(plan) - 1
        s0 = played(p)[0] - a.lead if i else max(0.0, offs[0])       # the film may start inside the file
        s1 = played(q)[0] - a.lead if not last else played(q)[0] + a.hit_len
        i0 = int(round(s0 * SR)) - (h if i else 0)
        seg = X[i0:int(round(s1 * SR)) + (0 if last else h)].copy()
        if i:
            seg[:2 * h] *= ramp[:, None]
        elif s0 > 0:                                        # the pickup comes up out of nothing
            k = int(0.06 * SR)
            seg[:k] *= np.linspace(0.0, 1.0, k)[:, None]
        if not last:
            seg[-2 * h:] *= (1 - ramp)[:, None]
        else:                                               # the closing hit: let go of it, the hall carries on
            k = int(a.hit_len * 0.55 * SR)
            seg[-k:] *= (np.cos(np.linspace(0, np.pi, k)) * 0.5 + 0.5)[:, None]
            n_hit = int((a.hit_len + 0.1) * SR)
            tail = ring_out(seg[-n_hit:], wet=a.ring)
            t_tail = (i0 + len(seg) - n_hit) / SR - offs[i]
        o = int(round((i0 / SR - offs[i]) * SR))
        if o < 0:
            seg, o = seg[-o:], 0
        seg = seg[:len(out) - o]
        out[o:o + len(seg)] += seg
        if last:
            o = int(round(t_tail * SR))
            tail = tail[:len(out) - o]
            out[o:o + len(tail)] += tail
        marks.append((round(played(p)[0] - offs[i], 2), p, q))
    k = int(1.2 * SR)
    out[-k:] *= np.linspace(1, 0, k)[:, None]
    out *= 0.89 / np.abs(out).max()
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    with wave.open(a.out, "wb") as w:
        w.setnchannels(2)
        w.setsampwidth(2)
        w.setframerate(SR)
        w.writeframes((out * 32767).astype("<i2").tobytes())
    print(f"[music_loop] bar {start}'s kick at {t_first:.3f} s in the track (clear {c0:.2f}) -> film "
          f"{t_first - offs[0]:.3f} s (wanted {M['t0']:.2f}); {extra} bars repeated in {len(jumps)} jumps")
    for q0, p1, dq, dp, cq, cp in jumps:
        print(f"[music_loop]   jump from the end of bar {q0 - 1} to bar {p1}: played downbeats off the grid by "
              f"{dq * 1000:+.0f} / {dp * 1000:+.0f} ms, kick clear {cq:.2f} / {cp:.2f}")
    print(f"[music_loop] slam {L['t_slam']:.3f} s; the kick of bar {slam_bar} lands at "
          f"{played(slam_bar)[0] - offs[-1]:.3f} s (before spreading: {err * 1000:+.0f} ms); "
          f"closing hit {played(a.hit_bar)[0] - offs[-1]:.2f} s; {total:.1f} s -> {a.out}")
    print("[music_loop] segments (film time of the first downbeat, from bar, to bar):", marks)


if __name__ == "__main__":
    main()
