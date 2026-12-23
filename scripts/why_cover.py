"""Cover of a question Short: a clean final frame, the question on top. 1080x1920, under 2 MB.

    python3 scripts/why_cover.py --car defender --short seats --frame 105 --shift 230

--shift moves the picture down to make room for the words; the strip that opens above is the mirrored floor,
darkened. Writes renders/thumbs/why_<car>_<short>.jpg. The title keeps clear of the edges YouTube crops in its grid.
"""
import argparse
import json
import os
import sys
from PIL import Image, ImageDraw, ImageFilter, ImageOps

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import overlay as O  # noqa: E402
import why_overlay as V  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--car", default="defender")
ap.add_argument("--short", required=True)
ap.add_argument("--frame", type=int, required=True)
ap.add_argument("--shift", type=int, default=0)
ap.add_argument("--zoom", type=float, default=1.0)
ap.add_argument("--cx", type=float, default=0.5, help="what stays in the middle when zoomed, of the width")
ap.add_argument("--y", type=int, default=250, help="top of the title")
a = ap.parse_args()
W, H = 1080, 1920
O.S = 1.0
with open(os.path.join(V.ROOT, "build", "why", f"{a.car}_{a.short}.json")) as f:
    V.L = json.load(f)
src = Image.open(os.path.join(V.ROOT, "renders", "why", f"{a.car}_{a.short}", f"f_{a.frame:05d}.png")).convert("RGB")
if a.zoom != 1.0:
    w, h = W / a.zoom, H / a.zoom
    x = min(max(a.cx * W - w / 2, 0), W - w)
    src = src.resize((W, H), Image.LANCZOS, box=(x, (H - h) / 2, x + w, (H + h) / 2))
img = Image.new("RGB", (W, H))
if a.shift > 0:
    img.paste(ImageOps.flip(src.crop((0, 0, W, a.shift))).filter(ImageFilter.GaussianBlur(14)), (0, 0))
img.paste(src, (0, a.shift))
img = img.convert("RGBA")
V.veil(img, 0, H * 0.16, 0.88, 0.74)
V.veil(img, H * 0.16, H * 0.40, 0.74, 0.0)
ov = Image.new("RGBA", (W, H), (0, 0, 0, 0))
V.two_lines(ImageDraw.Draw(ov), W, 1.0, V.L["hook"][0], V.L["hook"][1], a.y, big=210)
out = os.path.join(V.ROOT, "renders", "thumbs", f"why_{a.car}_{a.short}.jpg")
Image.alpha_composite(img, ov).convert("RGB").save(out, quality=92, subsampling=0)
print(f"[why] wrote {out} ({os.path.getsize(out) / 1e6:.2f} MB)")
