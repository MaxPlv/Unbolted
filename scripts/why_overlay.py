"""Words, voice, effects and music of a question Short, and its mp4. System python (Pillow) + ffmpeg.

    python3 scripts/why_overlay.py --car defender --short seats [--frames renders/why/defender_seats]
            [--out renders/why/defender_seats.mp4] [--music track.mp3 --music-at 94.15] [--only f1,f2] [--safe]

On the frame, top to bottom (YouTube covers the top ~10 %, the bottom ~20 % and the lower right edge):
the question in two lines while it is asked, then the car's name; the model; the narrator's words, two or
three at a time, the one being said in amber. Names of parts sit on the parts.
"""
import os
import re
import math
import sys
import json
import shutil
import argparse
import subprocess
from multiprocessing import Pool
from PIL import Image, ImageDraw, ImageStat

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import overlay as O  # noqa: E402
from overlay import AMBER, WHITE, font, text, width, smooth, px  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RED = (255, 74, 58)
GREEN = (92, 226, 118)
INK = (10, 11, 13)
Y_CAP = 0.700                    # middle of the spoken words, of the height
L, CH, SAFE = None, None, False


def chunks(lines):
    """The words, two or three at a time: never across a full stop or comma, never a lone short word if it can
    be helped. [(t0, t1, [(word, t0, t1)])]; a group stays until the next one comes."""
    out = []
    for ln in lines:
        cur = []
        for k, w in enumerate(ln["words"]):
            cur.append((w["w"], w["t0"], w["t1"]))
            n = len(" ".join(x[0] for x in cur))
            nxt = ln["words"][k + 1]["w"] if k + 1 < len(ln["words"]) else ""
            if not nxt or re.search(r"[.,:?!]$", w["w"]) or len(cur) >= 3 or n + 1 + len(nxt) > 17:
                out.append(cur)
                cur = []
    res = []
    for i, c in enumerate(out):
        end = out[i + 1][0][1] if i + 1 < len(out) else c[-1][2] + 0.45
        res.append((c[0][1] - 0.04, min(end - 0.04, c[-1][2] + 0.6), c))
    return res


def stroke_text(d, xy, s, f, fill, a, w):
    d.text(xy, s, font=f, fill=fill + (int(255 * a),), stroke_width=w, stroke_fill=(0, 0, 0, int(235 * a)))


def veil(img, y0, y1, a0, a1):
    W, H = img.size
    y0, y1 = int(y0), int(y1)
    g = Image.linear_gradient("L").resize((W, y1 - y0)).point(lambda v: int(255 * (a0 + (a1 - a0) * v / 255.0)))
    img.paste(Image.new("RGBA", (W, y1 - y0), (0, 0, 0, 255)), (0, y0), g)


def fit(d, s, size, W):
    """The largest size up to `size` at which the line keeps its margins."""
    while width(d, s, font("cond", size)) > W - px(110) and size > 50:
        size -= 3
    return size


def two_lines(d, W, a, l1, l2, y, c2=AMBER, big=178):
    """Centred, as large as the width lets them."""
    for s, c in ((l1, WHITE), (l2, c2)):
        size = big
        while width(d, s, font("cond", size)) > W - px(110) and size > 80:
            size -= 4
        f = font("cond", size)
        x = (W - width(d, s, f)) / 2
        stroke_text(d, (x, y), s, f, c, a, px(6))
        y += px(size * 0.93)
    return y


def brand(d, W, a):
    f = font("alt", 34)
    s1, s2 = "UNBOLTED", L["car"].upper()
    w1, gap = width(d, s1, f, 3), px(20)
    w = w1 + gap + width(d, s2, f, 3)
    x = (W - w) / 2
    for s, c, x0 in ((s1, WHITE, x), (s2, AMBER, x + w1 + gap)):
        for ch in s:
            stroke_text(d, (x0, px(206)), ch, f, c, a, px(3))
            x0 += d.textlength(ch, font=f) + 3 * O.S


def button(d, W, a, y=None, s="FULL TEARDOWN ON THE CHANNEL"):
    f = font("demi", 42)
    w = width(d, s, f, 1.5)
    tri, h = px(24), px(84)
    tw = px(32) + tri + px(18) + w + px(32)
    x, y = (W - tw) / 2, px(290) if y is None else y
    d.rounded_rectangle([x, y, x + tw, y + h], radius=px(10), fill=AMBER + (int(255 * a),))
    cy = y + h / 2
    d.polygon([(x + px(32), cy - tri * 0.6), (x + px(32), cy + tri * 0.6), (x + px(32) + tri, cy)],
              fill=INK + (int(255 * a),))
    text(d, (x + px(32) + tri + px(18), y + px(17)), s, f, INK, a, 1.5)


def draw_frame(fr, img):
    W, H = img.size
    t = (fr - 1) / L["fps"]
    hook_end = L["lines"][0]["t1"] + 0.25
    ah = 1 - smooth((t - hook_end) / 0.2)
    veil(img, 0, H * 0.14, 0.72, 0.60)
    veil(img, H * 0.14, H * 0.36, 0.60, 0.0)
    ov = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    d = ImageDraw.Draw(ov)
    brand(d, W, 0.95)
    if ah > 0.003:
        two_lines(d, W, ah, L["hook"][0], L["hook"][1], px(262))
    last = L["lines"][-1]["t1"]
    ab = smooth((t - L.get("button_at", last - 0.15)) / 0.25)
    home = L.get("tease_end")
    if home and t >= home:                                   # the first shot again, under its own title
        two_lines(d, W, 1.0, L["hook"][0], L["hook"][1], px(262))
        ah, ab = 1.0, 0.0
    elif L.get("tease"):                                       # the last line asks a new question: it stays up to the end
        last = L["lines"][-1]
        full = next((w["t0"] for w in last["words"] if w["w"].lower() == "full"), last["t1"])
        ab = smooth((t - last["t0"] - 0.10) / 0.2)
        if ab > 0.003:
            y = two_lines(d, W, ab, L["tease"][0], L["tease"][1], px(262))
            bb = smooth((t - full + 0.10) / 0.2)
            if bb > 0.003:
                button(d, W, bb, y + px(34), "SEE THE FULL TEARDOWN")
    elif ab > 0.003 and t > hook_end:
        button(d, W, ab)
    base = ov
    for s in L["stamps"]:
        if ov is not base:
            base.alpha_composite(ov)
        ov = Image.new("RGBA", (W, H), (0, 0, 0, 0))
        d = ImageDraw.Draw(ov)
        a = smooth((t - s["t0"]) / 0.12) * (1 - smooth((t - s["t1"]) / 0.18))
        if a <= 0.003 or max(ah, ab) > 0.6:
            continue
        c = {"red": RED, "green": GREEN}.get(s["color"], AMBER)
        k = 1.0 + 0.35 * (1 - smooth((t - s["t0"]) / 0.16))      # lands like a stamp
        size = fit(d, s["text"], 230, W)
        f = font("cond", size * min(k, (W - px(50)) / max(1, width(d, s["text"], font("cond", size)))))   # never past the edges
        x = (W - width(d, s["text"], f)) / 2
        stroke_text(d, (x, px(262) - px(40 * (k - 1))), s["text"], f, c, a, px(7))
        if s["sub"]:
            f2 = font("cond", fit(d, s["sub"], 92, W))
            stroke_text(d, ((W - width(d, s["sub"], f2)) / 2, px(262 + 216 * size / 230)), s["sub"], f2, WHITE, a, px(5))

    # ---- names on parts
    done = []
    for g in L["tags"]:
        if not (g["f0"] <= fr <= g["f1"]):
            continue
        if ov is not base:
            base.alpha_composite(ov)
        ov = Image.new("RGBA", (W, H), (0, 0, 0, 0))
        d = ImageDraw.Draw(ov)
        p = O.pt(g["track"], fr - g["f0"], W, H)
        if p is None:
            continue
        a = smooth((fr - g["f0"] + 1) / 5) * (1 - smooth((fr - g["f1"] + 5) / 5))
        if g["side"] == "badge":
            r = px(38) * (0.6 + 0.4 * smooth((fr - g["f0"] + 1) / 6))
            d.ellipse([p[0] - r, p[1] - r, p[0] + r, p[1] + r], fill=AMBER + (int(255 * a),),
                      outline=INK + (int(255 * a),), width=px(4))
            f = font("cond", 64)
            d.text((p[0], p[1] + px(5)), g["text"], font=f, fill=INK + (int(255 * a),), anchor="mm")
            continue
        if g["side"] == "query":                             # where the answer is, and that is all the Short gives away
            r = px(84) * (0.55 + 0.45 * smooth((fr - g["f0"] + 1) / 7)) * (1 + 0.05 * math.sin((fr - g["f0"]) / 4.0))
            d.ellipse([p[0] - r, p[1] - r, p[0] + r, p[1] + r], fill=AMBER + (int(255 * a),),
                      outline=INK + (int(255 * a),), width=px(7))
            d.text((p[0], p[1] + px(10)), "?", font=font("cond", 150), fill=INK + (int(255 * a),), anchor="mm")
            continue
        if g["side"] == "word":                              # a place, not a part: big letters, no pointer
            f = font("cond", 104)
            x = min(max(p[0] - width(d, g["text"], f) / 2, px(48)), W - px(48) - width(d, g["text"], f))
            stroke_text(d, (x, min(max(p[1] - px(52), H * 0.18), H * 0.58)), g["text"], f, WHITE, a, px(5))
            continue
        f = font("cond", 60)
        w = width(d, g["text"], f, 1.0)
        mid = O.pt(g["track"], len(g["track"]) // 2, W, H) or p
        x = mid[0] + px(90) if g["side"] == "right" else mid[0] - px(90) - w
        x = min(max(px(48), x), W - px(48) - w)
        y = min(max(p[1] + px(g["dy"]), H * 0.27), H * 0.60)
        for (bx, by, bw) in done:
            if abs(by - y) < px(90) and bx < x + w + px(30) and x < bx + bw + px(30):
                y = by + px(96)
        done.append((x, y, w))
        cx = min(max(p[0], x + px(20)), x + w - px(20))
        q = (cx, y + px(72) if y < p[1] else y - px(14))
        d.line([p, q], fill=WHITE + (int(230 * a),), width=max(2, px(4)))
        r = px(10)
        d.ellipse([p[0] - r, p[1] - r, p[0] + r, p[1] + r], fill=AMBER + (int(255 * a),), outline=INK + (int(255 * a),),
                  width=px(2))
        d.rounded_rectangle([x - px(20), y - px(12), x + w + px(20), y + px(66)], radius=px(8),
                            fill=INK + (int(228 * a),))
        d.rectangle([x - px(20), y - px(12), x - px(12), y + px(66)], fill=AMBER + (int(255 * a),))
        text(d, (x, y), g["text"], f, WHITE, a, 1.0)

    if ov is not base:
        base.alpha_composite(ov)
    ov, d = base, ImageDraw.Draw(base)

    # ---- what is being said
    for c0, c1, ws in CH:
        if not (c0 <= t < min(c1, L.get("cap_end", c1))):
            continue
        k = 0.90 + 0.10 * smooth((t - c0) / 0.09)
        size = 112
        s = " ".join(w[0] for w in ws)
        while width(d, s, font("cond", size)) > W * 0.80 and size > 70:
            size -= 4
        f = font("cond", size * k)
        sp = width(d, " ", f)
        x = (W - width(d, s, f)) / 2
        y = H * Y_CAP - px(size * k * 0.5)
        for i, (w, w0, w1) in enumerate(ws):
            nx = ws[i + 1][1] if i + 1 < len(ws) else c1 + 1
            on = w0 - 0.03 <= t < nx - 0.03
            stroke_text(d, (x, y), w, f, AMBER if on else WHITE, 1.0, px(9))
            x += width(d, w, f) + sp
    if SAFE:
        red = (255, 40, 40, 70)
        d.rectangle([0, 0, W, H * 0.10], fill=red)
        d.rectangle([0, H * 0.80, W, H], fill=red)
        d.rectangle([W * 0.86, H * 0.45, W, H * 0.80], fill=red)
    img.alpha_composite(ov)


def work(job):
    fr, src, dst, labels, safe, grain = job
    global L, CH, SAFE
    if L is None:
        with open(labels) as f:
            L = json.load(f)
        CH = chunks(L["lines"])
        SAFE = safe
    img = Image.open(src).convert("RGB")
    level = ImageStat.Stat(img.resize((54, 96)).convert("L")).mean[0]
    if grain >= 0:
        img = O.finish(img, grain)
    img = img.convert("RGBA")
    O.S = img.size[0] / 1080.0
    draw_frame(fr, img)
    img.convert("RGB").save(dst, quality=95)
    return fr, level


def loud(path):
    r = subprocess.run(["ffmpeg", "-hide_banner", "-nostats", "-i", path, "-af", "ebur128=peak=true", "-f", "null", "-"],
                       capture_output=True, text=True).stderr
    v = [float(x.split()[1]) for x in r.splitlines() if x.strip().startswith("I:")]
    return v[-1]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--car", default="defender")
    ap.add_argument("--short", required=True)
    ap.add_argument("--labels", default="")
    ap.add_argument("--frames", default="")
    ap.add_argument("--out", default="")
    ap.add_argument("--music", default="audio/lyria/take1_measured_alignment.mp3")
    ap.add_argument("--music-at", type=float, default=94.15)
    ap.add_argument("--music-gain", type=float, default=0.15)
    ap.add_argument("--sfx-gain", type=float, default=0.55)
    ap.add_argument("--lufs", type=float, default=-14.0)
    ap.add_argument("--grain", type=float, default=1.0)
    ap.add_argument("--jobs", type=int, default=8)
    ap.add_argument("--only", default="")
    ap.add_argument("--safe", action="store_true")
    ap.add_argument("--keep", action="store_true")
    a = ap.parse_args()
    p = lambda s: s if os.path.isabs(s) else os.path.join(ROOT, s)  # noqa: E731
    nm = f"{a.car}_{a.short}"
    labels, fdir, out = p(a.labels or f"build/why/{nm}.json"), p(a.frames or f"renders/why/{nm}"), p(a.out or f"renders/why/{nm}.mp4")
    with open(labels) as f:
        lab = json.load(f)
    files = sorted(x for x in os.listdir(fdir) if x.startswith("f_"))
    frames = [(int(x[2:7]), x) for x in files]
    if a.only:
        sel = {int(v) for v in a.only.split(",")}
        frames = [fx for fx in frames if fx[0] in sel]
    tmp = fdir.rstrip("/") + "_ov"
    shutil.rmtree(tmp, ignore_errors=True)
    os.makedirs(tmp)
    jobs = [(fr, os.path.join(fdir, x), os.path.join(tmp, f"o_{i:05d}.jpg"), labels, a.safe, a.grain)
            for i, (fr, x) in enumerate(frames)]
    with Pool(a.jobs) as pool:
        levels = dict(pool.imap_unordered(work, jobs, chunksize=8))
    dark = sorted(fr for fr, v in levels.items() if v < 10)
    if dark:
        print(f"[why] WARNING: {len(dark)} near-black frames {dark[0]}..{dark[-1]}")
    if a.only:
        print("[why] frames in", tmp)
        return
    if len(frames) != lab["frames"]:
        print(f"[why] WARNING: {len(frames)} frames on disk, the timeline has {lab['frames']}")
    step = frames[1][0] - frames[0][0]
    fps = lab["fps"] / step
    dur = len(frames) / fps
    voice = p(f"audio/why/{a.car}/{a.short}.wav")
    sfx = p(f"audio/why/{a.car}/{a.short}_sfx.wav")
    subprocess.run([p(".venv/bin/python"), p("scripts/shorts_sound.py"), "--labels", labels, "--out", sfx], check=True)
    raw, mixed = os.path.join(tmp, "raw.wav"), os.path.join(tmp, "mix.wav")
    # the voice leads: effects and music step back under it, the music more; nothing below 70 Hz reaches a phone
    flt = (f"[0:a]atrim=0:{dur},apad=whole_dur={dur},highpass=f=75,equalizer=f=220:t=q:w=1:g=-2,"
           f"equalizer=f=3200:t=q:w=1:g=3,acompressor=threshold=-22dB:ratio=3:attack=5:release=90:makeup=2,"
           f"aformat=channel_layouts=stereo,asplit=3[v][k1][k2];"
           f"[1:a]atrim=0:{dur},highpass=f=60,volume={a.sfx_gain}[s0];"
           f"[s0][k1]sidechaincompress=threshold=0.05:ratio=2.5:attack=10:release=180[s];"
           f"[2:a]atrim=0:{dur},asetpts=PTS-STARTPTS,highpass=f=90,volume={a.music_gain},afade=t=in:d=0.05,"
           f"afade=t=out:st={dur - 0.25}:d=0.25[m0];[m0][k2]sidechaincompress=threshold=0.03:ratio=4:attack=15:release=320[m];"
           f"[v][s][m]amix=inputs=3:normalize=0:duration=longest[a]")
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-i", voice, "-i", sfx, "-ss", f"{a.music_at}", "-i", p(a.music),
                    "-filter_complex", flt, "-map", "[a]", "-t", f"{dur:.3f}", "-ar", "48000", raw], check=True)
    g = a.lufs - loud(raw)
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-i", raw, "-af",
                    f"volume={g:.2f}dB,alimiter=limit=0.84:attack=3:release=60:level=0", mixed], check=True)
    print(f"[why] loudness {loud(mixed):.1f} LUFS")
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-framerate", f"{fps}", "-i", os.path.join(tmp, "o_%05d.jpg"),
                    "-i", mixed, "-map", "0:v", "-map", "1:a", "-c:a", "aac", "-b:a", "256k", "-t", f"{dur:.3f}",
                    "-vf", "scale=in_range=full:in_color_matrix=bt601:out_range=tv:out_color_matrix=bt709,format=yuv420p,"
                    "setparams=range=tv:colorspace=bt709:color_primaries=bt709:color_trc=bt709",
                    "-color_range", "tv", "-colorspace", "bt709", "-color_primaries", "bt709", "-color_trc", "bt709",
                    "-c:v", "libx264", "-crf", "16", "-preset", "slow", "-movflags", "+faststart", out], check=True)
    print(f"[why] wrote {out} ({dur:.1f} s)")
    if not a.keep:
        shutil.rmtree(tmp)


if __name__ == "__main__":
    main()
