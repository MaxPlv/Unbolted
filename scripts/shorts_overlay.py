"""Captions for a vertical Short and the final mp4. System python (Pillow) + ffmpeg.

    python3 scripts/shorts_overlay.py --labels build/shorts/engine.json --frames renders/shorts/engine \
            --out renders/shorts/engine.mp4 [--sfx audio/shorts/engine_sfx.wav]
            [--music track.mp3 --music-at 94.15 --music-bar 2.353] [--lufs -14] [--grain 1]
            [--safe] [--only f1,f2] [--keep]

The video opens at labels["f_start"] and wraps round, so the hook is the busiest moment.

Type, colours and helpers are the ones of overlay.py, so a Short reads like the long video.
All sizes below are pixels of a 1080 x 1920 frame.  --safe draws the areas the YouTube app covers.
"""
import os
import sys
import json
import argparse
import subprocess
import shutil
from multiprocessing import Pool
from PIL import Image, ImageDraw, ImageStat

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import overlay as O  # noqa: E402
from overlay import AMBER, WHITE, GREY, font, text, width, leader, smooth, px  # noqa: E402

L = None
SAFE = False
X0 = 64             # left margin
Y0 = 250            # top of the type block
ROW = 45            # frames one line of specs stays up, at least
INK = (10, 11, 13)  # plates under small type: ceiling lamps behind white letters strike them through


def gradient(img, y0, y1, a0, a1):
    """Black veil over rows y0..y1, opacity a0 at y0 to a1 at y1."""
    W, H = img.size
    y0, y1 = int(y0), int(y1)
    g = Image.linear_gradient("L").resize((W, y1 - y0))
    g = g.point(lambda v: int(255 * (a0 + (a1 - a0) * v / 255.0)))
    img.paste(Image.new("RGBA", (W, y1 - y0), (0, 0, 0, 255)), (0, y0), g)


def fade(fr, f0, f1, n=8):
    return smooth((fr - f0) / n) * (1 - smooth((fr - (f1 - n)) / n))


def pointer(d, x, y, a):
    """Where the whole thing is: an amber button, the one loud element of the frame."""
    f = font("demi", 44)
    s = L["cta"].upper()
    w = width(d, s, f, 2.0)
    h, tri = px(84), px(26)
    d.rounded_rectangle([x, y, x + px(34) + tri + px(20) + w + px(34), y + h], radius=px(10),
                        fill=AMBER + (int(255 * a),))
    cy = y + h / 2
    d.polygon([(x + px(34), cy - tri * 0.6), (x + px(34), cy + tri * 0.6), (x + px(34) + tri, cy)],
              fill=INK + (int(255 * a),))
    text(d, (x + px(34) + tri + px(20), y + px(17)), s, f, INK, a, 2.0)
    s2 = L.get("cta_note", "Link below, or on the channel")
    f2 = font("med", 36)
    y2 = y + h + px(18)
    d.rounded_rectangle([x, y2, x + width(d, s2, f2) + px(36), y2 + px(58)], radius=px(8),
                        fill=INK + (int(190 * a),))
    text(d, (x + px(18), y2 + px(7)), s2, f2, WHITE, a)


def pointer_alpha(fr):
    """The pointer comes up when the last part closes and stays to the end of the loop: over the
    wrap too, when the video opens mid-timeline, until the first caption needs the room."""
    fb = L.get("f_back")
    if fb is None:
        return 0.0
    if fr >= fb:
        a = smooth((fr - fb) / 10)
        if L.get("f_start", 1) <= 1:
            a *= 1 - smooth((fr - (L["frames"] - 8)) / 8)        # the loop restarts clean
        return a
    if L.get("f_start", 1) <= 1:
        return 0.0
    first = min([c["f0"] for c in L["caps"]] or [1])
    return 1 - smooth((fr - (first - 12)) / 8)


def block(d, W, a, kicker, title, rows, fr, f0, r0, r1, big=128, cta=0.0):
    """Brand and kicker, big title, amber rule and one line of specs at a time (frames r0..r1)."""
    if a <= 0.003:
        return
    maxw = W - px(2 * X0)
    x = px(X0)
    y = px(Y0)
    w = text(d, (x, y), L["brand"], font("alt", 40), WHITE, a, 3)
    if kicker:
        kf = font("alt", 40)
        while width(d, kicker.upper(), kf, 3) > maxw - w - px(22) and kf.size > 26 * O.S:
            kf = font("alt", kf.size / O.S - 2)
        text(d, (x + w + px(22), y), kicker.upper(), kf, AMBER, a, 3)
    y += px(58)
    lines, f, size = O.fit_title(d, title.upper(), maxw, size=big, lo=88)
    for ln in lines[:2]:
        text(d, (x, y), ln, f, WHITE, a, 1.5)
        y += px(size * 0.96)
    y += px(2)
    d.rectangle([x, y, x + px(110) * smooth((fr - f0 - 3) / 12), y + px(6)], fill=AMBER + (int(255 * a),))
    y += px(30)
    if cta > 0.003:
        pointer(d, x, y, a * cta)
    if not rows:
        return
    span = max(1, r1 - r0)
    k = max(1, min(len(rows), span // ROW))
    each = span / k
    i = min(k - 1, max(0, int((fr - r0) / each)))
    t0 = r0 + i * each
    ai = a * smooth((fr - t0) / 6) * (1 - smooth((fr - (t0 + each - 6)) / 6) if i < k - 1 else 1)
    key, val = rows[i]
    val = str(val)
    val = val[:1].upper() + val[1:]
    kf, vf = font("demi", 32), font("med", 44)
    while width(d, val, vf) > maxw - px(36) and vf.size > 24 * O.S:
        vf = font("med", vf.size / O.S - 2)
    wide = max(width(d, str(key).upper(), kf, 2.6), width(d, val, vf))
    d.rounded_rectangle([x - px(18), y - px(12), x + wide + px(22), y + px(112)], radius=px(8),
                        fill=INK + (int(185 * ai),))
    text(d, (x, y), str(key).upper(), kf, GREY, ai, 2.6)
    text(d, (x, y + px(44)), val, vf, WHITE, ai)


def draw_frame(fr, img):
    W, H = img.size
    fps = L["fps"]
    t = (fr - 1) / fps
    gradient(img, 0, H * 0.20, 0.86, 0.80)                    # a veil the type can sit on
    gradient(img, H * 0.20, H * 0.40, 0.80, 0.0)
    gradient(img, H * 0.80, H, 0.0, 0.42)
    ov = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    d = ImageDraw.Draw(ov)

    # ---- call-outs: name tags on the biggest pieces of a unit taken apart
    f = font("cond", 42)
    done, tags = [], []
    for c in L["callouts"]:
        if not (c["f0"] <= fr <= c["f1"] + 8):
            continue
        cand = []
        for n, it in enumerate(c["items"]):
            p = O.pt(it["track"], fr - c["base"], W, H)
            if p is None:
                continue
            a = smooth((fr - c["f0"] - 3 * n) / 8) * (1 - smooth((fr - c["f1"]) / 8))
            s = it["text"].upper()
            mid = O.pt(it["track"], (c["f0"] + c["f1"]) // 2 - c["base"], W, H) or p
            cand.append([p[1], width(d, s, f, 1.0), s, p, a, mid[0] < W * 0.5])
        cand.sort(key=lambda r: r[0])
        hgt = px(64)
        for _, w, s, p, a, left in cand:
            y = min(max(p[1] - px(22), H * 0.30), H * 0.78)
            rail = W * 0.84 if y > H * 0.43 else W - px(40)    # the app's buttons own the lower right
            if left:                                           # on the outer side, the same one all along
                x = max(px(36), p[0] - px(80) - w)
            else:
                x = min(rail - w - px(14), p[0] + px(80))
            if x - px(30) < p[0] < x + w + px(30):             # no room beside the part: sit above it
                y = max(H * 0.30, p[1] - px(110))
            for _ in range(12):                                # slide down past tags already there
                hit = [r for r in done if x < r[0] + r[2] + px(30) and r[0] < x + w + px(30)
                       and y < r[1] + hgt and r[1] < y + hgt]
                if not hit:
                    break
                y = max(r[1] for r in hit) + hgt
            done.append((x, y, w))
            tags.append((x, y, w, s, p, a))
    for x, y, w, s, p, a in tags:                              # leaders under the tags, never across them
        if x - px(14) <= p[0] <= x + w + px(14):
            q = (p[0], y + px(45) if y < p[1] else y - px(9))
            d.line([p, q], fill=WHITE + (int(200 * a),), width=max(1, px(2)))
            r = px(5)
            d.ellipse([p[0] - r, p[1] - r, p[0] + r, p[1] + r], fill=AMBER + (int(255 * a),))
        else:
            leader(d, p, (x + w + px(14), y + px(18)) if x + w < p[0] else (x - px(14), y + px(18)), a * 0.85)
    for x, y, w, s, p, a in tags:
        d.rounded_rectangle([x - px(14), y - px(9), x + w + px(14), y + px(45)], radius=px(5),
                            fill=(8, 9, 11, int(215 * a)))
        d.rectangle([x - px(14), y - px(9), x - px(9), y + px(45)], fill=AMBER + (int(255 * a),))
        text(d, (x, y), s, f, WHITE, a, 1.0)

    # ---- the type block: the part on show, else the car; one block leaves before the next comes in
    live = [(c, smooth((fr - c["f0"]) / 10) * (1 - smooth((fr - c["f1"]) / 10)))
            for c in L["caps"] if c["f0"] <= fr <= c["f1"] + 10]
    for c, raw in live:
        above = sum(r for o, r in live if o["level"] > c["level"])
        peers = sum(r for o, r in live if o["level"] == c["level"] and o is not c and o["f0"] > c["f0"])
        a = max(0.0, 2 * raw - 1) * max(0.0, 1 - 2 * min(1.0, above + peers))
        block(d, W, a, c["kicker"] if c["level"] else L["car"], c["title"], c["rows"], fr, c["f0"],
              c.get("f_rows0", c["f0"] + 8), c.get("f_rows", c["f1"]))
    if not L["titles"]:
        idle = max(0.0, 1 - 2 * min(1.0, sum(r for _, r in live)))
        block(d, W, idle, "", L["car"], [], fr, -100, 0, 0, cta=pointer_alpha(fr))

    # ---- titles of the reassembly short
    for c in L["titles"]:
        if not (c["t0"] <= t <= c["t1"]):
            continue
        a = smooth((t - c["t0"]) / 0.5) * (1 - smooth((t - (c["t1"] - 0.4)) / 0.4))
        f0 = int(c["t0"] * fps) + 1
        if c["style"] == "count":
            block(d, W, a, "", c["title"], [("In this 3D model", L["car"])], fr, f0, f0, 10 ** 6, big=210)
        else:
            block(d, W, a, "", c["title"], [], fr, f0, f0, 10 ** 6, cta=1.0)
    if SAFE:                                                   # what the YouTube app draws over
        red = (255, 40, 40, 70)
        d.rectangle([0, 0, W, H * 0.10], fill=red)
        d.rectangle([0, H * 0.80, W, H], fill=red)
        d.rectangle([W * 0.86, H * 0.45, W, H * 0.80], fill=red)
    img.alpha_composite(ov)


def work(job):
    fr, src, dst, labels_path, safe, grain, words = job
    global L, SAFE
    if L is None:
        with open(labels_path) as f:
            L = json.load(f)
        L.update(words)
        SAFE = safe
    img = Image.open(src).convert("RGB")
    level = ImageStat.Stat(img.resize((54, 96)).convert("L")).mean[0]
    if grain >= 0:
        img = O.finish(img, grain)                             # as the long video: corners fall off, fine grain
    img = img.convert("RGBA")
    O.S = img.size[0] / 1080.0
    draw_frame(fr, img)
    img.convert("RGB").save(dst, quality=95)
    return fr, level


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--labels", required=True)
    ap.add_argument("--frames", required=True)
    ap.add_argument("--out", default="")
    ap.add_argument("--sfx", default="")
    ap.add_argument("--music", default="")
    ap.add_argument("--music-at", type=float, default=0.0, help="where in the track the short starts (s)")
    ap.add_argument("--music-gain", type=float, default=0.32)
    ap.add_argument("--music-bar", type=float, default=0.0,
                    help="length of a bar in the track (s): the excerpt is stretched by a few per cent to a "
                         "whole number of half bars, so the loop restarts in time")
    ap.add_argument("--cta", default="", help="words on the button, instead of the ones in the labels")
    ap.add_argument("--cta-note", default="", help="the line under the button")
    ap.add_argument("--grain", type=float, default=1.0, help="film grain amount; -1: no vignette, no grain")
    ap.add_argument("--lufs", type=float, default=-14.0, help="loudness of the finished mix")
    ap.add_argument("--fps", type=float, default=0)
    ap.add_argument("--jobs", type=int, default=8)
    ap.add_argument("--only", default="")
    ap.add_argument("--keep", action="store_true")
    ap.add_argument("--safe", action="store_true")
    a = ap.parse_args()
    with open(a.labels) as f:
        lab = json.load(f)
    files = sorted(x for x in os.listdir(a.frames) if x.startswith("f_"))
    frames = [(int(x[2:7]), x) for x in files]
    if a.only:
        sel = {int(v) for v in a.only.split(",")}
        frames = [fx for fx in frames if fx[0] in sel]
    else:                                                      # the loop opens at f_start, not at frame 1
        k = next((i for i, fx in enumerate(frames) if fx[0] >= lab.get("f_start", 1)), 0)
        frames = frames[k:] + frames[:k]
    tmp = a.frames.rstrip("/") + "_ov"
    if os.path.isdir(tmp):
        shutil.rmtree(tmp)
    os.makedirs(tmp)
    words = {k: v for k, v in (("cta", a.cta), ("cta_note", a.cta_note)) if v}
    jobs = [(fr, os.path.join(a.frames, x), os.path.join(tmp, f"o_{i:05d}.jpg"), a.labels, a.safe, a.grain, words)
            for i, (fr, x) in enumerate(frames)]
    with Pool(a.jobs) as pool:
        levels = dict(pool.imap_unordered(work, jobs, chunksize=8))
    dark = sorted(fr for fr, v in levels.items() if v < 14)    # a camera outside the room renders black
    if dark:
        print(f"[shorts] WARNING: {len(dark)} near-black frames, {dark[0]}..{dark[-1]}: look before publishing")
    want = lab.get("frames")
    if want and not a.only and len(frames) != want:
        print(f"[shorts] WARNING: {len(frames)} frames on disk, the timeline has {want}")
    if not (a.out and len(frames) > 1):
        print("[shorts] frames in", tmp)
        return
    step = abs(frames[1][0] - frames[0][0])
    fps = a.fps or lab["fps"] / step
    dur = len(frames) / fps
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    cmd = ["ffmpeg", "-y", "-loglevel", "error", "-framerate", f"{fps}", "-i", os.path.join(tmp, "o_%05d.jpg")]
    mixed = ""
    if a.sfx or a.music:
        # sfx come from shorts_sound.py already cut to loop from f_start. Both stems lose the sub-bass
        # a phone cannot play (it only eats headroom) and gain presence; the music is an excerpt,
        # stretched a few per cent so it ends on a half bar and the loop restarts in time
        ins, flt, lab_in = [], [], []
        if a.sfx:
            ins += ["-i", a.sfx]
            flt.append(f"[{len(lab_in)}:a]atrim=0:{dur},asetpts=PTS-STARTPTS,highpass=f=55,"
                       f"bass=g=-5:f=120:w=0.7,equalizer=f=3000:t=q:w=1.0:g=3[s]")
            lab_in.append("[s]")
        if a.music:
            rate = 1.0
            if a.music_bar > 0:
                half = a.music_bar / 2
                rate = max(1, round(dur / half)) * half / dur
            ins += ["-ss", f"{a.music_at}", "-t", f"{dur * rate + 0.5:.3f}", "-i", a.music]
            flt.append(f"[{len(lab_in)}:a]atempo={rate:.5f},atrim=0:{dur},asetpts=PTS-STARTPTS,highpass=f=90,"
                       f"equalizer=f=2800:t=q:w=0.9:g=3,volume={a.music_gain},"
                       f"afade=t=in:d=0.012,afade=t=out:st={max(0.0, dur - 0.03):.3f}:d=0.03[m]")
            lab_in.append("[m]")
            if rate != 1.0:
                print(f"[shorts] music stretched x{rate:.3f}: {dur * rate / a.music_bar:.1f} bars in the loop")
        flt.append(f"{''.join(lab_in)}amix=inputs={len(lab_in)}:normalize=0:duration=longest,"
                   f"acompressor=threshold=-24dB:ratio=3:attack=12:release=220:knee=6:makeup=1[a]")
        raw = os.path.join(tmp, "mix_raw.wav")
        subprocess.run(["ffmpeg", "-y", "-loglevel", "error"] + ins + ["-filter_complex", ";".join(flt),
                        "-map", "[a]", "-t", f"{dur:.3f}", raw], check=True)

        def loud(path, pre=""):
            r = subprocess.run(["ffmpeg", "-hide_banner", "-nostats", "-i", path, "-af", pre + "ebur128", "-f", "null",
                                "-"], capture_output=True, text=True)
            v = [float(x.split()[1]) for x in r.stderr.splitlines() if x.strip().startswith("I:")]
            return v[-1] if v else float("nan")

        lufs = loud(raw)
        gain = (a.lufs - lufs) if lufs == lufs else 0.0
        mixed = os.path.join(tmp, "mix.wav")
        subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-i", raw, "-af",
                        f"volume={gain:.2f}dB,alimiter=limit=0.79:attack=3:release=60:level=0", mixed], check=True)
        print(f"[shorts] audio {lufs:.1f} LUFS, gain {gain:+.1f} dB -> {loud(mixed):.1f} LUFS; "
              f"on a phone speaker (300 Hz high-pass) {loud(mixed, 'highpass=f=300,'):.1f} LUFS")
        cmd += ["-i", mixed, "-map", "0:v", "-map", "1:a", "-c:a", "aac", "-b:a", "256k", "-t", f"{dur:.3f}"]
    # the JPEGs are full-range BT.601; say what the stream is, or players and YouTube have to guess
    cmd += ["-vf", "scale=in_range=full:in_color_matrix=bt601:out_range=tv:out_color_matrix=bt709,format=yuv420p,"
                   "setparams=range=tv:colorspace=bt709:color_primaries=bt709:color_trc=bt709",
            "-color_range", "tv", "-colorspace", "bt709", "-color_primaries", "bt709", "-color_trc", "bt709",
            "-c:v", "libx264", "-crf", "16", "-preset", "slow", "-movflags", "+faststart", a.out]
    subprocess.run(cmd, check=True)
    print(f"[shorts] wrote {a.out} ({dur:.1f} s, opens at frame {frames[0][0]})")
    if not a.keep:
        shutil.rmtree(tmp)


if __name__ == "__main__":
    main()
