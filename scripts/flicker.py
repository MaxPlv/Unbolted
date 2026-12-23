"""Look for flicker in a rendered frame sequence: brightness that jumps from one frame to the
next where the picture itself hardly changes. Needs Pillow only.

    python3 scripts/flicker.py renders/anim/animatic [--labels build/labels.json] [--step 1]

For each pair of consecutive frames it compares a 64 x 36 thumbnail: the change in mean
brightness and the mean absolute difference per pixel. A flicker frame is one whose brightness
moves away and comes back (a spike against both neighbours). Camera cuts are skipped.
"""
import argparse
import json
import os
import sys
from multiprocessing import Pool
from PIL import Image


def thumb(path):
    im = Image.open(path).convert("L").resize((64, 36), Image.BILINEAR)
    return list(im.getdata())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("frames")
    ap.add_argument("--labels", default="")
    ap.add_argument("--spike", type=float, default=2.0, help="brightness spike, 8-bit levels")
    ap.add_argument("--jobs", type=int, default=8)
    a = ap.parse_args()
    files = sorted(x for x in os.listdir(a.frames) if x[:2] in ("f_", "o_"))
    if len(files) < 3:
        sys.exit("need at least three frames")
    with Pool(a.jobs) as pool:
        th = pool.map(thumb, [os.path.join(a.frames, x) for x in files], chunksize=64)
    mean = [sum(t) / len(t) for t in th]
    diff = [0.0] + [sum(abs(p - q) for p, q in zip(th[i], th[i - 1])) / len(th[i]) for i in range(1, len(th))]
    cuts = {i for i in range(1, len(th)) if diff[i] > 18.0}
    spikes = []
    for i in range(1, len(th) - 1):
        if i in cuts or i + 1 in cuts:
            continue
        up, down = mean[i] - mean[i - 1], mean[i] - mean[i + 1]
        if up * down > 0 and min(abs(up), abs(down)) > a.spike:
            spikes.append((files[i], round(up, 1), round(down, 1)))
    black = [files[i] for i, m in enumerate(mean) if m < 1.0]
    d = sorted(x for i, x in enumerate(diff) if i not in cuts and i > 0)
    print(f"[flicker] {len(files)} frames, {len(cuts)} cuts, frame-to-frame change: "
          f"median {d[len(d) // 2]:.2f}, p99 {d[int(len(d) * 0.99)]:.2f}, max {d[-1]:.2f}")
    print(f"[flicker] brightness spikes over {a.spike}: {len(spikes)}", spikes[:12])
    print(f"[flicker] black frames: {len(black)}", black[:12])
    if a.labels:
        with open(a.labels) as f:
            n = json.load(f)["frames"]
        print(f"[flicker] timeline has {n} frames, folder has {len(files)}")


if __name__ == "__main__":
    main()
