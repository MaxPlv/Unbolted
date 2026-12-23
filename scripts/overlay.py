"""Draw captions, call-outs, name tags and the parts counter over rendered frames and
encode the video.  Runs with the system python (needs Pillow) + ffmpeg.

    python3 scripts/overlay.py --labels build/labels.json --frames renders/anim/x \
            --out renders/x.mp4 [--fps 30] [--jobs 8] [--keep] [--only f1,f2]
"""
import os
import sys
import json
import argparse
import bisect
import subprocess
import shutil
from multiprocessing import Pool
from PIL import Image, ImageChops, ImageDraw, ImageFilter, ImageFont

SUP = "/System/Library/Fonts/Supplemental/"
SYS = "/System/Library/Fonts/"
AMBER = (255, 176, 32)
WHITE = (255, 255, 255)
GREY = (170, 174, 180)
_fonts = {}
L = None
S = 1.0
STYLE = {}       # the episode's options, from the labels ("style")


def font(kind, size):
    size = max(6, int(round(size * S)))
    k = (kind, size)
    if k not in _fonts:
        path, idx = {
            "cond": (SUP + "DIN Condensed Bold.ttf", 0),
            "alt": (SUP + "DIN Alternate Bold.ttf", 0),
            "reg": (SYS + "Avenir Next.ttc", 7),
            "med": (SYS + "Avenir Next.ttc", 5),
            "demi": (SYS + "Avenir Next.ttc", 2),
        }[kind]
        _fonts[k] = ImageFont.truetype(path, size, index=idx)
    return _fonts[k]


def smooth(u):
    u = min(1.0, max(0.0, u))
    return u * u * (3 - 2 * u)


def px(v):
    return int(round(v * S))


def text(d, xy, s, f, fill, a=1.0, track=0.0, anchor="la"):
    if a <= 0.003:
        return 0
    col = fill + (int(255 * min(1.0, a)),)
    if not track:
        d.text(xy, s, font=f, fill=col, anchor=anchor)
        return d.textlength(s, font=f)
    x, y = xy
    for ch in s:
        d.text((x, y), ch, font=f, fill=col, anchor=anchor)
        x += d.textlength(ch, font=f) + track * S
    return x - xy[0]


def width(d, s, f, track=0.0):
    return d.textlength(s, font=f) + track * S * len(s)


def leader(d, p, q, a, dot=True):
    """Marker on the part at p, thin elbow line to the text at q."""
    if p is None or a <= 0.003:
        return
    col = WHITE + (int(215 * a),)
    x0, y0 = p
    x1, y1 = q
    ex = x1 - px(46) if x1 > x0 else x1 + px(46)
    d.line([(x0, y0), (ex, y1), (x1, y1)], fill=col, width=max(1, px(2)), joint="curve")
    if dot:
        r = px(5)
        d.ellipse([x0 - r, y0 - r, x0 + r, y0 + r], fill=AMBER + (int(255 * a),))
        r = px(11)
        d.ellipse([x0 - r, y0 - r, x0 + r, y0 + r], outline=WHITE + (int(200 * a),), width=max(1, px(2)))


def pt(track, i, W, H):
    if not track:
        return None
    i = min(max(i, 0), len(track) - 1)
    p = track[i]
    if p is None:
        return None
    return p[0] * W, p[1] * H


_shade = {}


def shade(img, a, side="right"):
    """Darken one side of the frame so white type stays readable. A pale car behind the type
    needs more of it than a dark one: style "shade" (0.80 when not given). Style "shade_flat"
    (x0, x1 as fractions of the width): an even veil from x1 on instead of a ramp to black."""
    if a <= 0.003:
        return
    W, H = img.size
    k = STYLE.get("shade", 0.80)
    flat = STYLE.get("shade_flat")
    if flat:
        key = (W, H, side)
        if key not in _shade:
            row = Image.new("L", (W, 1))
            row.putdata([int(255 * smooth(((x if side == "right" else W - 1 - x) / W - flat[0]) / (flat[1] - flat[0])))
                         for x in range(W)])
            _shade[key] = row.resize((W, H))
        g = _shade[key].point(lambda v: int(v * k * a))
        img.paste(Image.new("RGBA", (W, H), (0, 0, 0, 255)), (0, 0), g)
        return
    g = Image.linear_gradient("L").rotate(90 if side == "right" else -90, expand=True).resize((W // 2, H))
    g = g.point(lambda v: int(min(255, v * 1.55) * k * a))
    black = Image.new("RGBA", (W // 2, H), (0, 0, 0, 255))
    img.paste(black, (W // 2 if side == "right" else 0, 0), g)


_runs = []


def shade_level(fr):
    """Style "shade_bridge" (frames): the veil stays down between two captions that follow each
    other this closely, instead of flashing the picture bright for a few frames."""
    if not _runs:
        for c in sorted(L["captions"], key=lambda c: c["f0"]):
            if _runs and c["f0"] - _runs[-1][1] <= STYLE["shade_bridge"]:
                _runs[-1][1] = max(_runs[-1][1], c["f1"])
            else:
                _runs.append([c["f0"], c["f1"]])
    k = STYLE.get("shade_fade", 9)
    return max([smooth((fr - a) / k) * (1 - smooth((fr - b) / k)) for a, b in _runs if a <= fr <= b + k + 1] or [0.0])


def in_view(c, i):
    """0..1: is the part of this tag in view of the camera (animate.py's ray-cast, "vis")."""
    v = c.get("vis")
    if not v:
        return 1.0
    i = min(max(i, 0), len(v) - 1)
    w = v[max(0, i - 4):i + 5]
    return smooth(w.count("1") / len(w) * 1.5 - 0.25)


def up(s):
    """Capitals, but the engine keeps its name."""
    return s.upper().replace("TDI", "Tdi")


def wrap(d, s, f, maxw, track=0.0):
    lines, cur = [], ""
    for w in s.split():
        if cur and width(d, cur + " " + w, f, track) > maxw:
            lines.append(cur)
            cur = w
        else:
            cur = (cur + " " + w).strip()
    return lines + [cur]


def name_tags(d, items, f, W, H, xmax=None):
    """Small plates with a leader to the part. items: (slot, text, point, alpha). Plates keep a
    fixed order, hang on the other side when there is no room, and slide down past each other."""
    xmax = W if xmax is None else xmax
    hgt = px(f.size / S * 1.5)
    gap = px(STYLE.get("tag_gap", 30))
    placed = []
    for slot, s, p, a in items:
        if p is None or a <= 0.003 or not (-0.02 * W < p[0] < 1.02 * W and -0.02 * H < p[1] < 1.02 * H):
            continue
        if STYLE.get("edge_fade"):                   # a part leaving the frame takes its plate with it
            a *= smooth(min(p[0] / W - 0.01, 0.99 - p[0] / W, p[1] / H - 0.02, 0.95 - p[1] / H) / 0.05)
            if a <= 0.003 or p[0] > xmax:
                continue
        w = width(d, s, f, 1.0)
        k = slot % 4
        x = p[0] + px(44 + 26 * (k % 2))
        if x + w + px(40) > xmax:                    # no room on the right: hang it on the left
            x = p[0] - px(44) - w
        y = p[1] - px(84) + px((-52, 0, 52, 104)[k])
        x = min(max(x, px(24)), xmax - w - px(40))
        y = min(max(y, px(24)), H - px(190))
        placed.append([slot, x, y, w, s, p, a])
    placed.sort(key=lambda r: r[0])
    done = []
    for slot, x, y, w, s, p, a in placed:
        for _ in range(12):
            hit = [r for r in done if x < r[0] + r[2] + gap and r[0] < x + w + gap
                   and y < r[1] + hgt and r[1] < y + hgt]
            if not hit:
                break
            y = max(r[1] for r in hit) + hgt
        if y > H - px(150):
            continue
        done.append((x, y, w))
        bot = y + px(f.size / S * 1.06)
        d.rounded_rectangle([x - px(12), y - px(8), x + w + px(12), bot], radius=px(4),
                            fill=(8, 9, 11, int(185 * a)))
        d.rectangle([x - px(12), y - px(8), x - px(8), bot], fill=AMBER + (int(255 * a),))
        text(d, (x, y), s, f, WHITE, a, 1.0)
        q = (x - px(12), (y + bot) / 2 - px(4)) if x > p[0] else (x + w + px(12), (y + bot) / 2 - px(4))
        leader(d, p, q, a * 0.85)


def fit_title(d, s, maxw, size=92, lo=64):
    while size > lo and width(d, s, font("cond", size), 1.5) > maxw:
        size -= 4
    f = font("cond", size)
    if width(d, s, f, 1.5) <= maxw:
        return [s], f, size
    words, lines, cur = s.split(), [], ""
    for w in words:
        if cur and width(d, cur + " " + w, f, 1.5) > maxw:
            lines.append(cur)
            cur = w
        else:
            cur = (cur + " " + w).strip()
    lines.append(cur)
    return lines, f, size


def draw_frame(fr, img):
    W, H = img.size
    ov = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    d = ImageDraw.Draw(ov)
    fps = L["fps"]
    t = (fr - 1) / fps
    X0 = W * 0.632
    maxw = W - X0 - px(70)

    # ---- captions (one part on show). The specs stay up while the part comes apart.
    caption_on = 0.0
    for c in L["captions"]:
        if not (c["f0"] <= fr <= c["f1"] + 10):
            continue
        a = smooth((fr - c["f0"]) / 9) * (1 - smooth((fr - c["f1"]) / 9))
        caption_on = max(caption_on, a)
        if not STYLE.get("shade_bridge"):
            shade(img, a)
        y = H * 0.235
        sl = (1 - smooth((fr - c["f0"]) / 12)) * px(36)
        text(d, (X0 + sl, y), f"{c['index']:02d}", font("alt", 32), AMBER, a, 2)
        n = c["parts"]
        hx = X0 + sl + px(56)
        head = f"/ {c['total']:02d}    {up(c['group'])}"
        count = f"{n} PART{'S' if n != 1 else ''}"
        hf = font("alt", 32)
        if px(56) + width(d, head, hf, 2) + px(52) + width(d, count, hf, 2) > maxw:   # a long group name
            hf = font("alt", 27)
        hx += text(d, (hx, y), head, hf, GREY, a, 2) + px(22)
        if hx - X0 + px(30) + width(d, count, hf, 2) <= maxw + px(40):
            d.rectangle([hx, y + px(12), hx + px(8), y + px(20)], fill=AMBER + (int(255 * a),))
            text(d, (hx + px(30), y), count, hf, GREY, a, 2)
        y += px(54)
        lines, f, size = fit_title(d, up(c["title"]), maxw)
        ty = y
        for ln in lines:
            text(d, (X0 + sl, y), ln, f, WHITE, a, 1.5)
            y += px(size * 0.98)
        y += px(4)
        d.rectangle([X0 + sl, y, X0 + sl + px(84) * smooth((fr - c["f0"] - 4) / 12), y + px(4)],
                    fill=AMBER + (int(255 * a),))
        y += px(34)
        p = pt(c["track"], fr - c["base"], W, H)
        stripped = c.get("f_strip") is not None and fr >= c["f_strip"]
        if not stripped:
            leader(d, p, (X0 - px(22), ty + px(size * 0.36)), a)
        for i, (k, v) in enumerate(list(c["lines"])[:3]):
            ai = a * smooth((fr - c["f0"] - 6 - 3 * i) / 9)
            text(d, (X0, y), str(k).upper(), font("demi", 25), GREY, ai, 2.4)
            y += px(35)
            vs = str(v)
            vs = vs[:1].upper() + vs[1:]
            vf = font("reg", 39)
            if width(d, vs, vf) > maxw:
                vf = font("reg", 33)
            for ln in wrap(d, vs, vf, maxw)[:2]:
                text(d, (X0, y), ln, vf, WHITE, ai)
                y += px(vf.size / S * 1.22)
            y += px(20)

    if STYLE.get("shade_bridge"):
        shade(img, shade_level(fr))

    # ---- call-outs (a part taken apart): plates on the pieces themselves, left of the caption
    f = font("cond", 36)
    for c in L["callouts"]:
        if not (c["f0"] <= fr <= c["f1"] + 8):
            continue
        a = smooth((fr - c["f0"]) / 9) * (1 - smooth((fr - c["f1"]) / 8))
        its = c["items"][:4]
        name_tags(d, [(n, up(it["text"]), pt(it["track"], fr - c["base"], W, H),
                       a * smooth((fr - c["f0"] - 4 * n) / 8) * in_view(it, fr - c["base"]))
                      for n, it in enumerate(its)],
                  f, W, H, xmax=X0 - px(30))

    # ---- name tags (parts leaving in a group)
    f = font("cond", 42)
    items = []
    for c in L["tags"]:
        if not (c["f0"] <= fr <= c["f1"]):
            continue
        a = smooth((fr - c["f0"]) / 7) * (1 - smooth((fr - (c["f1"] - 10)) / 10)) * in_view(c, fr - c["base"])
        if not STYLE.get("tags_with_caption"):
            a *= 1 - caption_on
        items.append((c.get("slot", 0), up(c["text"]), pt(c["track"], fr - c["base"], W, H), a))
    # with tags_with_caption a tag stays up beside the next part's caption, left of its column
    name_tags(d, items, f, W, H,
              xmax=X0 - px(30) if STYLE.get("tags_with_caption") and caption_on > 0.02 else None)

    # ---- counter and progress
    tc = L.get("t_counter", L["t_intro"] - 0.4)
    if tc <= t <= L["t_re"]:
        a = smooth((t - tc) / 0.6) * (1 - smooth((t - (L["t_re"] - 0.6)) / 0.6))
        cs = L["counter"]
        fs = [c[0] for c in cs]
        i = bisect.bisect_right(fs, fr) - 1
        v = cs[max(i, 0)][1]
        if i >= 1:
            v0 = cs[i - 1][1]
            v = int(v0 + (v - v0) * smooth((fr - cs[i][0]) / 14))
        x, y = px(70), H - px(150)
        g = Image.linear_gradient("L").resize((W, px(230))).point(lambda q: int(q * 0.62 * a))
        img.paste(Image.new("RGBA", (W, px(230)), (0, 0, 0, 255)), (0, H - px(230)), g)
        text(d, (x, y), "PARTS REMOVED", font("demi", 26), GREY, a, 2.6)
        w = text(d, (x, y + px(38)), f"{v:04d}", font("cond", 72), WHITE, a, 2)
        text(d, (x + w + px(12), y + px(56)), f"/ {L['total']}", font("alt", 36), GREY, a, 1)

    # ---- titles
    for c in L["titles"]:
        if not (c["t0"] <= t <= c["t1"]):
            continue
        a = smooth((t - c["t0"]) / 0.7) * (1 - smooth((t - (c["t1"] - 0.7)) / 0.7))
        if c["style"] == "count":
            # the count sits in the lower third, on a soft band, so the layout stays in view
            f = font("cond", 170)
            w = width(d, c["title"], f, 6)
            hb = px(420)
            g = Image.linear_gradient("L").resize((W, hb)).point(lambda q: int(q * 0.86 * a))
            img.paste(Image.new("RGBA", (W, hb), (0, 0, 0, 255)), (0, H - hb), g)
            y = H - px(300)
            text(d, ((W - w) / 2, y), c["title"], f, WHITE, a, 6)
            f2 = font("demi", 38)
            w2 = width(d, c["sub"], f2, 5)
            text(d, ((W - w2) / 2, y + px(172)), c["sub"], f2, AMBER, a, 5)
        else:
            shade(img, a * 0.9, "left")
            x, y = px(110), H - px(330)
            sl = (1 - smooth((t - c["t0"]) / 0.9)) * px(50)
            d.rectangle([x, y - px(26), x + px(120) * smooth((t - c["t0"]) / 1.0), y - px(20)],
                        fill=AMBER + (int(255 * a),))
            text(d, (x + sl, y), c["title"], font("cond", 150), WHITE, a, 5)
            text(d, (x + sl, y + px(152)), c["sub"], font("demi", 40), AMBER, a, 3)
    soft = STYLE.get("text_shadow")        # (strength, radius at 1080p): a soft dark halo hugging the type
    if soft:
        q = 4                                # blurred at a quarter size: as soft, many times faster
        m = ov.getchannel("A").resize((W // q, H // q), Image.BOX).filter(ImageFilter.MaxFilter(3))
        m = m.point(lambda v: min(255, v * 3)).filter(ImageFilter.GaussianBlur(px(soft[1]) / q)).resize((W, H), Image.BILINEAR)
        img.paste(Image.new("RGBA", (W, H), (0, 0, 0, 255)), (0, 0), m.point(lambda v: int(v * soft[0])))
    img.alpha_composite(ov)


_vig = {}


def finish(img, grain):
    """Lens and film finish on the rendered frame, under the graphics: corners fall off a
    little, and a fine grain breaks up the too-clean render."""
    W, H = img.size
    if (W, H) not in _vig:
        g = Image.radial_gradient("L").resize((int(W * 1.18), int(H * 1.18)))
        g = g.crop(((g.size[0] - W) // 2, (g.size[1] - H) // 2, (g.size[0] - W) // 2 + W, (g.size[1] - H) // 2 + H))
        g = g.point(lambda v: 255 - int(72 * (v / 255.0) ** 2.4))
        _vig[(W, H)] = Image.merge("RGB", (g, g, g))
    img = ImageChops.multiply(img, _vig[(W, H)])
    if grain > 0:
        n = Image.effect_noise((W, H), 9.0 * grain)
        img = Image.blend(img, ImageChops.overlay(img, Image.merge("RGB", (n, n, n))), 0.5)
    return img


def work(job):
    fr, src, dst, labels_path, grain, size = job
    global L, S
    if L is None:
        with open(labels_path) as f:
            L = json.load(f)
        STYLE.update(L.get("style", {}))
    img = Image.open(src).convert("RGB")
    if size and img.size != size:
        # frames rendered smaller are enlarged first: text, graphics and grain are then drawn
        # at the delivery resolution and stay sharp
        img = img.resize(size, Image.LANCZOS)
    if grain >= 0:
        img = finish(img, grain)
    img = img.convert("RGBA")
    S = img.size[0] / 1920.0
    draw_frame(fr, img)
    fo = STYLE.get("fade_out")                 # the film goes to black over its last moments
    if fo:
        a = smooth(((fr - 1) / L["fps"] - (L["t_end"] - fo)) / fo)
        if a > 0:
            img = Image.blend(img, Image.new("RGBA", img.size, (0, 0, 0, 255)), a)
    img.convert("RGB").save(dst, quality=93)
    return fr


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--labels", default="build/labels.json")
    ap.add_argument("--frames", required=True)
    ap.add_argument("--out", default="")
    ap.add_argument("--fps", type=float, default=0)
    ap.add_argument("--jobs", type=int, default=8)
    ap.add_argument("--only", default="")
    ap.add_argument("--keep", action="store_true")
    ap.add_argument("--grain", type=float, default=1.0, help="film grain amount; -1: no vignette, no grain")
    ap.add_argument("--size", default="", help="WxH of the finished frames, e.g. 3840x2160 (default: as rendered)")
    a = ap.parse_args()
    size = tuple(int(v) for v in a.size.split("x")) if a.size else None
    with open(a.labels) as f:
        lab = json.load(f)
    files = sorted(x for x in os.listdir(a.frames) if x.startswith("f_"))
    frames = [(int(x[2:7]), x) for x in files]
    if a.only:
        sel = {int(v) for v in a.only.split(",")}
        frames = [fx for fx in frames if fx[0] in sel]
    tmp = a.frames.rstrip("/") + "_ov"
    os.makedirs(tmp, exist_ok=True)
    jobs = [(fr, os.path.join(a.frames, x), os.path.join(tmp, f"o_{i:05d}.jpg"), a.labels, a.grain, size)
            for i, (fr, x) in enumerate(frames)]
    with Pool(a.jobs) as pool:
        for k, _ in enumerate(pool.imap_unordered(work, jobs, chunksize=8)):
            if k % 500 == 0:
                print(f"[overlay] {k}/{len(jobs)}", flush=True)
    if a.out and len(frames) > 1:
        step = frames[1][0] - frames[0][0]
        fps = a.fps or lab["fps"] / step
        os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
        cmd = ["ffmpeg", "-y", "-loglevel", "error", "-framerate", f"{fps}", "-i",
               os.path.join(tmp, "o_%05d.jpg"), "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "17",
               "-preset", "medium", "-movflags", "+faststart", a.out]
        subprocess.run(cmd, check=True)
        print("[overlay] wrote", a.out)
        if not a.keep:
            shutil.rmtree(tmp)
    else:
        print("[overlay] frames in", tmp)


if __name__ == "__main__":
    main()
