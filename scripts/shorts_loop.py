"""The reassembly Short as a seamless loop, cut from frames already rendered (no Blender).

    blender -b build/defender.blend --factory-startup -P scripts/shorts.py -- --short reassembly \
        --labels build/shorts/reassembly_full.json --render cycles --frames 31:172 --dir renders/shorts/reassembly_still
    python3 scripts/shorts_loop.py --short reassembly --frames renders/shorts/reassembly_still --turn 172
    .venv/bin/python scripts/shorts_sound.py --labels build/shorts/reassembly.json --out audio/shorts/reassembly_loop_sfx.wav
    python3 scripts/shorts_overlay.py --labels build/shorts/reassembly.json --frames renders/shorts/reassembly_loop \
        --out renders/shorts/reassembly_loop.mp4 --sfx audio/shorts/reassembly_loop_sfx.wav \
        --music audio/lyria/take1_measured_alignment.mp3 --music-at <printed> --music-bar 2.353

From the side, the parts on the floor fly home (render frames f_cut..turn), then the same frames run
backwards to f_cut+1 and the loop restarts at f_cut: the last frame leads straight into the first,
no camera cut. Render with the spec's loop= set: the camera stands still after the top shot (which
is not used), or it rocks back and forth in the middle of the loop. The count title is up over the
seam, the end title comes in just before the car closes and goes as it comes apart. The disassembly
gets its own cues (air, parts landing on the floor). Pick --turn so the loop is a whole number of half-bars of
the music (2 * turn - 2 * f_cut frames); the script prints the --music-at that puts the slam at
--slam-at in the track (94.05 s in the Defender's track).

Reads build/shorts/<short>_full.json (the labels shorts.py wrote for the render), writes
build/shorts/<short>.json and renders/shorts/<short>_loop/ (links to the rendered frames).
"""
import os
import json
import shutil
import argparse

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--short", default="reassembly")
    ap.add_argument("--turn", type=int, required=True, help="render frame where it starts coming apart again")
    ap.add_argument("--frames", default="", help="rendered frames (default renders/shorts/<short>)")
    ap.add_argument("--slam-at", type=float, default=94.05, help="where in the music track the car closes (s)")
    ap.add_argument("--bar", type=float, default=2.353)
    a = ap.parse_args()
    lab = os.path.join(ROOT, "build/shorts", a.short + ".json")
    full = os.path.join(ROOT, "build/shorts", a.short + "_full.json")
    src = json.load(open(full))
    fps, S, X = src["fps"], src["f_cut"], a.turn
    seq = list(range(S, X + 1)) + list(range(X - 1, S, -1))
    n = len(seq)
    fwd = lambda o: o - S + 1                                   # noqa: E731  render frame -> loop frame
    bwd = lambda o: (X - S + 1) + (X - o)                       # noqa: E731
    t = lambda f: (f - 1) / fps                                 # noqa: E731
    slam = next(e["f"] for e in src["sfx"] if e["kind"] == "slam")
    home = max(e["f1"] for e in src["sfx"] if e["kind"] == "return")
    if X <= home:
        raise SystemExit(f"[shorts] --turn must be after the last part is home (frame {home})")
    src_dir = os.path.join(ROOT, a.frames or f"renders/shorts/{a.short}")
    missing = [o for o in set(seq) if not os.path.exists(os.path.join(src_dir, f"f_{o:05d}.png"))]
    if missing:
        raise SystemExit(f"[shorts] {len(missing)} frames not rendered in {src_dir}: {min(missing)}..{max(missing)}")
    L = dict(src, frames=n, f_cut=1, f_start=1)
    count, end = src["titles"][0], src["titles"][1]
    L["titles"] = [
        dict(count, t0=-0.5, t1=round(t(fwd(home)) - 2.0, 3)),             # t0 < 0: up from the first frame
        dict(end, t0=round(t(fwd(slam)) - 0.8, 3), t1=round(t(bwd(home)) + 1.0, 3)),
        dict(count, t0=round(t(n) - 1.2, 3), t1=round(t(n) + 1.0, 3)),     # and over the seam
    ]
    sfx = []
    for e in src["sfx"]:
        k = e["kind"]
        if k == "return":                                       # home into the car, then off it again
            sfx.append(dict(e, f=fwd(e["f"]), f1=fwd(e["f1"])))
            sfx.append(dict(e, kind="drop", f=bwd(e["f1"]), f1=bwd(e["f"])))
            sfx.append(dict(e, kind="land", f=bwd(e["f"]), f1=bwd(e["f"])))
        elif k in ("reassemble", "slam"):
            sfx.append(dict(e, f=fwd(e["f"]), f1=fwd(e.get("f1", e["f"]))))
    sfx.append(dict(kind="explode", f=bwd(home), f1=bwd(home), x=0.5, n=40, size=1.2))
    L["sfx"] = [e for e in sfx if 1 <= e["f"] <= n]
    json.dump(L, open(lab, "w"), indent=1)
    out = os.path.join(ROOT, "renders/shorts", a.short + "_loop")
    if os.path.isdir(out):
        shutil.rmtree(out)
    os.makedirs(out)
    for i, o in enumerate(seq, 1):
        os.symlink(os.path.relpath(os.path.join(src_dir, f"f_{o:05d}.png"), out), os.path.join(out, f"f_{i:05d}.png"))
    half = a.bar / 2
    rate = max(1, round(n / fps / half)) * half / (n / fps)
    music_at = a.slam_at - t(fwd(slam)) * rate
    print(f"[shorts] loop of {n} frames = {n / fps:.2f} s ({n / fps / half:.2f} half-bars), render frames "
          f"{S}..{X}..{S + 1}; static car {2 * (X - home) / fps:.2f} s; --music-at {music_at:.3f} -> {out}")


if __name__ == "__main__":
    main()
