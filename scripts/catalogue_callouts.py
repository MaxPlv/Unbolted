"""Numbers drawn on the catalogue diagrams -> callouts.json {section: {number: [x, y, confidence]}} (x, y are fractions of the page).
.venv/bin/python scripts/catalogue_callouts.py <catalogue dir> [--sections 101-05,...]
On-device macOS OCR (Vision), needs swiftc. Finds parts that are drawn but have no row in the table. About 1 min per 110 diagrams.
OCR misreads: look at every number on the drawing before relying on it."""
import argparse, glob, json, os, re, subprocess, tempfile
from concurrent.futures import ProcessPoolExecutor, ThreadPoolExecutor
from PIL import Image

SWIFT = """import Vision
import AppKit
for p in CommandLine.arguments.dropFirst() {
  guard let im = NSImage(contentsOfFile:p), let cg = im.cgImage(forProposedRect:nil,context:nil,hints:nil) else { continue }
  let r = VNRecognizeTextRequest(); r.recognitionLevel = .accurate; r.usesLanguageCorrection = false; r.minimumTextHeight = 0.01
  try? VNImageRequestHandler(cgImage:cg).perform([r])
  for o in r.results ?? [] { let c = o.topCandidates(1)[0], b = o.boundingBox
    print("\\((p as NSString).lastPathComponent)\\t\\(c.string)\\t\\(b.midX)\\t\\(1-b.midY)\\t\\(c.confidence)") }
}"""
TOP, HIGH = .105, .83                                   # drawing area of the page, without header and footer
GRIDS = [(4, 3, .31, .42, 2), (6, 4, .20, .29, 3)]      # rows, columns, tile height, tile width (fractions), enlargement


def tiles(a):
    path, tmp = a
    im = Image.open(path).convert("L"); w, h = im.size; s = os.path.basename(path)[:-4]
    for g, (R, C, th, tw, k) in enumerate(GRIDS):
        for r in range(R):
            for c in range(C):
                x, y, W, H = c * w * (1 - tw) / (C - 1), h * (TOP + r * HIGH * (1 - th) / (R - 1)), w * tw, h * HIGH * th
                t = im.crop((int(x), int(y), int(x + W), int(y + H)))
                if t.getextrema()[0] < 128:
                    t.resize((int(W * k), int(H * k)), 3).save(f"{tmp}/{s}_{g}{r}{c}.png")


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("dir"); ap.add_argument("--sections", default=""); ap.add_argument("--out", default="")
    a = ap.parse_args()
    want = set(filter(None, a.sections.split(",")))
    figs = [f for f in sorted(glob.glob(a.dir + "/figures/*.png")) if not want or os.path.basename(f)[:-4] in want]
    seen = {}
    with tempfile.TemporaryDirectory() as tmp:
        open(tmp + "/o.swift", "w").write(SWIFT)
        subprocess.run(["swiftc", "-O", tmp + "/o.swift", "-o", tmp + "/ocr"], check=True)
        with ProcessPoolExecutor(6) as ex:
            list(ex.map(tiles, [(f, tmp) for f in figs]))
        t = sorted(glob.glob(tmp + "/*.png"))
        with ThreadPoolExecutor(6) as ex:
            out = "".join(ex.map(lambda k: subprocess.run([tmp + "/ocr", *k], capture_output=True, text=True).stdout, [t[i:i + 100] for i in range(0, len(t), 100)]))
    for line in out.splitlines():
        n, txt, x, y, conf = line.split("\t")
        s, (g, r, c) = n[:-8], map(int, n[-7:-4]); R, C, th, tw, _ = GRIDS[g]
        X = c * (1 - tw) / (C - 1) + float(x) * tw; Y = TOP + r * HIGH * (1 - th) / (R - 1) + float(y) * HIGH * th
        for m in re.findall(r"(?<![\w/.])([1-9]\d{0,2}[A-Z]?)(?![\w/.])", txt):
            if int(re.match(r"\d+", m)[0]) < 150 and float(conf) > seen.setdefault(s, {}).get(m, [0, 0, 0])[2]:
                seen[s][m] = [round(X, 3), round(Y, 3), float(conf)]
    json.dump(seen, open(a.out or a.dir + "/callouts.json", "w"))
    print(len(figs), "diagrams,", sum(map(len, seen.values())), "numbers")


if __name__ == "__main__":
    main()
