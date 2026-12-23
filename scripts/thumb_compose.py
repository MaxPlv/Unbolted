"""Video thumbnails (A/B/C for YouTube "Test & compare") from the renders of scripts/thumbs.py
and channel/knoll.py.

    .venv/bin/python scripts/thumb_compose.py [--car defender] [--src ...] [--out ...] [--knoll ...] \
        [--count 1,524] [--only ABC]

Where the renders are, how they are cropped and graded, the count and the film's length are the
car's own: THUMB in scripts/<car>/publish.py.

A  exploded   the car spread apart in the air              (src_xp_exploded*.png)
B  x-ray      the body turned to glass over its insides     (src_up_intact / _bare / _intact_bodymask / _intact_carmask)
C  car|parts  the whole car | its assemblies laid out flat  (src_left_intact*.png + knoll panel)
All three carry the same "1,524 PARTS", so the test compares pictures, not words.

Writes thumb_<A|B|C>_<name>.jpg at 1920x1080 (under 2 MB), a 1280x720 copy, and thumbs_preview.jpg:
the three at desktop-feed size (360 px) and at the "up next" size (168 px), with the hover icons
(top right) and the duration stamp (bottom right) drawn in, since nothing may sit under them.
"""
import os
import sys
import argparse
import importlib
import numpy as np
from PIL import Image, ImageDraw, ImageFilter, ImageFont

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SUP = "/System/Library/Fonts/Supplemental/"
AMBER = (255, 176, 32)
WHITE = (255, 255, 255)
W, H = 1920, 1080


def font(size):
    return ImageFont.truetype(SUP + "DIN Condensed Bold.ttf", size)


def load(path, mode="RGB"):
    return Image.open(path).convert(mode)


def arr(im):
    return np.asarray(im).astype(np.float32) / 255.0


def img(a):
    return Image.fromarray((np.clip(a, 0, 1) * 255 + 0.5).astype(np.uint8))


def crop(im, x, y, w, size=(W, H)):
    """crop a box of width w at (x, y) with the aspect of `size` (never stretched) and scale it"""
    h = round(w * size[1] / size[0])
    return im.crop((x, y, x + w, y + h)).resize(size, Image.LANCZOS)


def soft(mask_im, grow=0, blur=4):
    m = mask_im
    if grow:
        m = m.filter(ImageFilter.MaxFilter(grow))
    return arr(m.filter(ImageFilter.GaussianBlur(blur)))[..., None]


def grade(a, contrast=0.2, sat=1.12, vignette=0.22):
    """punchier than the film: a gentle S-curve, more colour, darker corners"""
    s = a * a * (3 - 2 * a)
    a = a * (1 - contrast) + s * contrast
    lum = (a * np.array([0.2126, 0.7152, 0.0722])).sum(axis=2, keepdims=True)
    a = lum + (a - lum) * sat
    h, w = a.shape[:2]
    yy, xx = np.mgrid[0:h, 0:w]
    r = np.sqrt(((xx - w / 2) / (w / 2)) ** 2 + ((yy - h / 2) / (h / 2)) ** 2) / np.sqrt(2)
    a = a * (1 - vignette * np.clip(r - 0.35, 0, 1) ** 1.5 / 0.65 ** 1.5)[..., None]
    return np.clip(a, 0, 1)


COOL = np.array([0.94, 0.99, 1.06])
WARM = np.array([1.04, 1.0, 0.94])


def pop(a, car, dark=None, sat=1.12, bg_sat=1.0, cast=WARM):
    """the hall around the car darker and cooler, the car's own colour richer and a little warmer"""
    dark = BG_DARK if dark is None else dark
    lum = (a * np.array([0.2126, 0.7152, 0.0722])).sum(axis=2, keepdims=True)
    inside = (lum + (a - lum) * sat) * np.array(cast)
    hall = (lum + (a - lum) * bg_sat) * (1 - dark) * COOL
    return hall * (1 - car) + inside * car


def knee(a, k=0.82, slope=0.45):
    """roll off the brightest highlights (a bonnet mirroring a ceiling tube) so they do not glare"""
    return np.where(a > k, k + (a - k) * slope, a)


def matte(path, box):
    """the car matte as rendered (already anti-aliased): grown or blurred it leaves a bright ring"""
    return soft(crop(load(path, "L"), *box), blur=0.8)


def plate(base, box, alpha=120, blur=46, pad=40):
    """a soft dark cloud behind the text: it reads on any background, no hard box"""
    x0, y0, x1, y1 = box
    m = Image.new("L", base.size, 0)
    ImageDraw.Draw(m).rounded_rectangle([x0 - pad, y0 - pad, x1 + pad, y1 + pad], radius=pad, fill=alpha)
    base.paste((0, 0, 0), (0, 0), m.filter(ImageFilter.GaussianBlur(blur)))


def halo_text(base, xy, s, f, fill):
    lay = Image.new("L", base.size, 0)
    ImageDraw.Draw(lay).text(xy, s, font=f, fill=255, stroke_width=5)
    base.paste((0, 0, 0), (0, 0), lay.filter(ImageFilter.GaussianBlur(10)).point(lambda v: v * 200 // 255))
    ImageDraw.Draw(base).text(xy, s, font=f, fill=fill)


def count_block(base, x, y, count, big=270, align="left"):
    """'1,524' in amber over 'PARTS' in white (PARTS at 80 % of the digits)"""
    fb, fs = font(big), font(int(big * 0.8))
    d = ImageDraw.Draw(base)
    b1 = d.textbbox((0, 0), count, font=fb)
    b2 = d.textbbox((0, 0), "PARTS", font=fs)
    w1, w2 = b1[2] - b1[0], b2[2] - b2[0]
    wmax = max(w1, w2)
    gap = int(big * 0.08)
    h1, h2 = b1[3] - b1[1], b2[3] - b2[1]
    if align == "center":
        x -= wmax // 2
    x1 = x if align == "left" else x + (wmax - w1) // 2
    x2 = x if align == "left" else x + (wmax - w2) // 2
    plate(base, (x, y, x + wmax, y + h1 + gap + h2))
    halo_text(base, (x1 - b1[0], y - b1[1]), count, fb, AMBER)
    halo_text(base, (x2 - b2[0], y + h1 + gap - b2[1]), "PARTS", fs, WHITE)
    return (x, y, x + wmax, y + h1 + gap + h2)


def words_block(base, x, y, l1, l2, big=250, wmax=0):
    """A question in two lines: white, then larger in amber; both shrink together to fit wmax."""
    d = ImageDraw.Draw(base)
    while True:
        f1, f2 = font(int(big * 0.84)), font(big)
        b1, b2 = d.textbbox((0, 0), l1, font=f1), d.textbbox((0, 0), l2, font=f2)
        w = max(b1[2] - b1[0], b2[2] - b2[0])
        if not wmax or w <= wmax or big < 120:
            break
        big -= 4
    h1, h2, gap = b1[3] - b1[1], b2[3] - b2[1], int(big * 0.12)
    plate(base, (x, y, x + w, y + h1 + gap + h2))
    halo_text(base, (x - b1[0], y - b1[1]), l1, f1, WHITE)
    halo_text(base, (x - b2[0], y + h1 + gap - b2[1]), l2, f2, AMBER)


WORDS = {}                     # {"A": ("CAN YOU", "REBUILD IT?", widest line in px), ...}: THUMB["words"] of the car


def words(base, which, count):
    if which in WORDS:
        l1, l2, wmax = WORDS[which]
        words_block(base, 56, 44, l1, l2, wmax=wmax)
    else:
        count_block(base, 56, 44, count)


def finish(base):
    return base.filter(ImageFilter.UnsharpMask(radius=1.0, percent=45, threshold=3))


# crops of the renders (x, y, width; 16:9) and the grade of the flat lay: THUMB of the car, set by main()
A_BOX = B_BOX = C_BOX = (0, 0, 2560)
KNOLL_GAIN, KNOLL_SAT, DURATION = 1.25, 2.6, "5:02"
CAR_SAT = 1.12                 # how much richer the car's own colour is made (a pale paint needs more)
BG_DARK = 0.32                 # how much the hall around the car is darkened
XRAY = dict(hall=0.30, ghost_in=0.10, ghost_out=0.0, cast=(1.04, 1.0, 0.94))   # see xray()


# --- A: exploded -------------------------------------------------------------------------


def thumb_exploded(src, count):
    a = arr(crop(load(src + "_xp_exploded.png"), *A_BOX))
    car = matte(src + "_xp_exploded_carmask.png", A_BOX)
    base = img(grade(knee(pop(a, car, sat=CAR_SAT)), contrast=0.22, sat=1.12))
    words(base, "A", count)
    return finish(base)


# --- B: x-ray ----------------------------------------------------------------------------


def xray(src):
    a = arr(load(src + "_up_intact.png"))
    b = arr(load(src + "_up_bare.png"))
    mim = load(src + "_up_intact_bodymask.png", "L")
    cim = load(src + "_up_intact_carmask.png", "L")
    m = arr(mim)[..., None]
    car = arr(cim)[..., None]
    # where the insides (chassis, engine, seats) are; elsewhere the glass has only the hall behind it
    inner = arr(load(src + "_up_bare_carmask.png", "L").filter(ImageFilter.GaussianBlur(1.0)))[..., None]
    g_in, g_out = m * inner, m * (1 - inner)
    # car parts that are not body (tyres, chassis, bumper): no outline may be drawn over them
    other = Image.fromarray((np.clip(car - m, 0, 1)[..., 0] * 255).astype(np.uint8))
    near_other = soft(other, grow=13, blur=3)
    edge = mim.filter(ImageFilter.FIND_EDGES)
    rim = np.clip(soft(edge, grow=5, blur=1.2) * 2.5, 0, 1) * (1 - near_other)
    glow = soft(edge, grow=5, blur=9) * (1 - near_other)
    # panel lines of the body, faint
    e = arr(load(src + "_up_intact.png", "L").filter(ImageFilter.FIND_EDGES).filter(ImageFilter.GaussianBlur(1.0)))[..., None]
    e = np.clip((e - 0.05) * 4.0, 0, 1) * m * (1 - near_other)
    tint = np.array([0.45, 0.92, 1.0])
    # the hall through the glass: frosted, dark and cool, so no pillar or wall stripe runs through the car
    hall = arr(img(b).filter(ImageFilter.GaussianBlur(14)))
    hall = hall.mean(axis=2, keepdims=True) * XRAY["hall"] * (0.55 + 0.45 * tint)
    out = b * (1 - g_out) + hall * g_out
    # a tall body with little behind its glass turns into a dark box: a ghost of its paint keeps it a car
    out = out * (1 - g_out * XRAY["ghost_out"]) + a * (g_out * XRAY["ghost_out"])
    # the insides keep their own dark metal and warm light, under a faint ghost of the panels
    out = out * (1 - g_in * XRAY["ghost_in"]) + a * (g_in * XRAY["ghost_in"])
    lum = out.mean(axis=2, keepdims=True)
    out = out * (1 - g_in * 0.12) + g_in * 0.12 * tint * lum * 1.6
    out = out + m * 0.03 * tint                                         # an even sheen on all of the glass
    out = out + e * tint * 0.35 + rim * tint * 0.95 + glow * tint * 0.55
    return np.clip(out, 0, 1), car


def thumb_xray(src, count):
    x, car = xray(src)
    a = arr(crop(img(x), *B_BOX))
    c = soft(crop(Image.fromarray((car[..., 0] * 255).astype(np.uint8)), *B_BOX), blur=0.8)
    base = img(grade(pop(a, c, sat=XRAY.get("sat", 1.0), bg_sat=0.35, cast=XRAY["cast"]), contrast=0.2, sat=1.1))
    words(base, "B", count)
    return finish(base)


# --- C: whole car | every part (C_BOX must stay inside the 2560 x 1440 render) --------------


def thumb_split(src, knoll, count):
    sw, sh_ = Image.open(src + "_left_intact.png").size
    x0, y0, w = C_BOX
    assert x0 + w <= sw and y0 + round(w * H / W) <= sh_, "C_BOX runs off the render"
    left = arr(crop(load(src + "_left_intact.png"), *C_BOX))
    car = matte(src + "_left_intact_carmask.png", C_BOX)
    left = grade(pop(left, car, sat=CAR_SAT), contrast=0.2, sat=1.1, vignette=0.0)
    kw = 960
    k = arr(load(knoll).resize((kw, H), Image.LANCZOS))
    # top light on glossy paint greys the panels out: bring their colour back to the car's
    k = grade(np.clip(k * KNOLL_GAIN, 0, 1), contrast=0.22, sat=KNOLL_SAT, vignette=0.0)
    x_top, x_bot = 1215, 1035
    yy, xx = np.mgrid[0:H, 0:W]
    xl = x_top + (x_bot - x_top) * yy / (H - 1)
    t = np.clip((xx - xl) / 2.0, 0, 1)[..., None]
    pad = np.zeros_like(left)
    pad[:, W - kw:] = k
    pad[:, :W - kw] = k[:, :1]
    out = left * (1 - t) + pad * t
    out = grade(out, contrast=0.0, sat=1.0, vignette=0.2)
    base = img(out)
    sh = Image.new("L", base.size, 0)
    ImageDraw.Draw(sh).line([(x_top, -10), (x_bot, H + 10)], fill=255, width=30)
    base.paste((0, 0, 0), (0, 0), sh.filter(ImageFilter.GaussianBlur(14)).point(lambda v: v * 150 // 255))
    ImageDraw.Draw(base).line([(x_top, -10), (x_bot, H + 10)], fill=WHITE, width=12)
    words(base, "C", count)
    return finish(base)


def ui_overlay(t, w, h):
    """hover icons top right, duration stamp bottom right, as YouTube draws them"""
    d = ImageDraw.Draw(t, "RGBA")
    s = w / 360
    r = int(14 * s)
    for i in range(2):
        cx, cy = w - int(22 * s), int(22 * s) + i * int(34 * s)
        d.rounded_rectangle([cx - r, cy - r, cx + r, cy + r], radius=int(4 * s), fill=(0, 0, 0, 200))
    d.rounded_rectangle([w - int(48 * s), h - int(24 * s), w - int(6 * s), h - int(6 * s)],
                        radius=int(4 * s), fill=(0, 0, 0, 200))
    d.text((w - int(42 * s), h - int(22 * s)), DURATION, fill=(255, 255, 255), font=font(max(8, int(14 * s))))
    return t


def preview(paths, out):
    ims = [load(p) for p in paths]
    pad = 24
    sheet = Image.new("RGB", (pad + len(ims) * (360 + pad), pad + 202 + pad + 94 + pad + 20), (15, 15, 15))
    d = ImageDraw.Draw(sheet)
    y = pad
    for (w, h) in ((360, 202), (168, 94)):
        for i, im in enumerate(ims):
            x = pad + i * (360 + pad)
            t = ui_overlay(im.resize((w, h), Image.LANCZOS), w, h) if w > 200 else im.resize((w, h), Image.LANCZOS)
            mk = Image.new("L", (w, h), 0)
            ImageDraw.Draw(mk).rounded_rectangle([0, 0, w - 1, h - 1], radius=max(4, w // 30), fill=255)
            sheet.paste(t, (x, y), mk)
            if w < 200:
                d.text((x, y + h + 4), "ABC"[i], fill=(200, 200, 200))
        y += h + pad
    sheet.save(out, quality=92)


def main():
    global A_BOX, B_BOX, C_BOX, KNOLL_GAIN, KNOLL_SAT, DURATION, CAR_SAT, BG_DARK
    ap = argparse.ArgumentParser()
    ap.add_argument("--car", default="defender")
    ap.add_argument("--src", default="")
    ap.add_argument("--knoll", default="")
    ap.add_argument("--out", default="")
    ap.add_argument("--count", default="")
    ap.add_argument("--only", default="ABC")
    ap.add_argument("--words", action="store_true", help="the car's own questions (THUMB['words']) instead of the count")
    a = ap.parse_args()
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    T = importlib.import_module(a.car + ".publish").THUMB
    A_BOX, B_BOX, C_BOX = T["A_BOX"], T["B_BOX"], T["C_BOX"]
    KNOLL_GAIN, KNOLL_SAT, DURATION = T["knoll_gain"], T["knoll_sat"], T["duration"]
    CAR_SAT, BG_DARK = T.get("car_sat", CAR_SAT), T.get("bg_dark", BG_DARK)
    XRAY.update(T.get("xray", {}))
    if a.words:
        WORDS.update(T["words"])
    a.src, a.knoll, a.out = a.src or T["src"], a.knoll or T["knoll"], a.out or T["out"]
    a.count = a.count or T["count"]
    p = lambda s: s if os.path.isabs(s) else os.path.join(ROOT, s)  # noqa: E731
    src, out = p(a.src), p(a.out)
    os.makedirs(out, exist_ok=True)
    jobs = {"A": ("exploded", lambda: thumb_exploded(src, a.count)),
            "B": ("xray", lambda: thumb_xray(src, a.count)),
            "C": ("car_parts", lambda: thumb_split(src, p(a.knoll), a.count))}
    paths = []
    for k in "ABC":
        name, fn = jobs[k]
        path = os.path.join(out, f"thumb_{k}_{name}.jpg")
        if k in a.only:
            im = fn()
            q = 94
            while True:
                im.save(path, quality=q, optimize=True, subsampling=0)
                if os.path.getsize(path) < 1.9e6 or q <= 80:
                    break
                q -= 3
            im.resize((1280, 720), Image.LANCZOS).save(path.replace(".jpg", "_1280.jpg"), quality=92)
            print(f"[thumbs] {path}  {os.path.getsize(path) / 1e6:.2f} MB  q{q}")
        paths.append(path)
    if all(os.path.exists(x) for x in paths):
        preview(paths, os.path.join(out, "thumbs_preview.jpg"))


main()
