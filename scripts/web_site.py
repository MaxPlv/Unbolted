"""Public site for Cloudflare (unbolted.relaxgames.studio): one page per car, all made from web/page/index.html.
python3 scripts/web_site.py                                      -> web/unbolted/public
python3 scripts/web_site.py --out DIR --data defender=DIR2       a trial build, with the car.bin and car.json of DIR2
The car's words are PAGE in scripts/<car>/webpage.py, its model is web/<car>/car.bin and car.json.
Nothing is loaded from other sites. File names carry a hash of their content, so they can be cached for good."""
import argparse, hashlib, html, importlib, json, os, re, shutil, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
CARS = ("fj40", "defender")                 # the first one opens at "/"
ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "web"); VEN = os.path.join(ROOT, "vendor")
ap = argparse.ArgumentParser(); ap.add_argument("--out", default=os.path.join(ROOT, "unbolted/public")); ap.add_argument("--data", action="append", default=[]); a = ap.parse_args()
OUT, DATA = a.out, {c: os.path.join(ROOT, c) for c in CARS}; DATA.update(x.split("=", 1) for x in a.data)
HOST = "https://unbolted.relaxgames.studio"
if os.path.isdir(OUT): shutil.rmtree(OUT)
os.makedirs(OUT + "/assets")
rd = lambda *p: open(os.path.join(*p), "rb").read()


def put(name, data):
    data = data.encode() if isinstance(data, str) else data; stem, ext = os.path.splitext(name)
    path = "/assets/%s.%s%s" % (stem, hashlib.sha256(data).hexdigest()[:10], ext); open(OUT + path, "wb").write(data); return path


def swap(s, a, b):
    assert s.count(a) == 1, "%r found %d times" % (a[:70], s.count(a)); return s.replace(a, b)


src = rd(ROOT, "page/index.html").decode()
three = put("three.js", rd(VEN, "three.module.min.js"))
orbit = put("OrbitControls.js", re.sub(r"from 'three'", "from '%s'" % three, rd(VEN, "OrbitControls.js").decode()))
js = re.search(r'<script type="module">\n(.*?)</script>', src, re.S).group(1)
for a, b in (('import("three")', 'import("%s")' % three), ('"three/addons/controls/OrbitControls.js"', '"%s"' % orbit)): js = swap(js, a, b)
app = put("app.js", js)
face = "".join("@font-face{font-family:Barlow;font-weight:%d;font-display:swap;src:url(%s) format('woff2')}\n" % (w, put("barlow-%d.woff2" % w, rd(VEN, "barlow-latin-%d-normal.woff2" % w))) for w in (400, 500, 600))
css = put("style.css", face + re.search(r"<style>\n(.*?)</style>", src, re.S).group(1))
w = lambda n, t: open(os.path.join(OUT, n), "w").write(t)
WEB = {c: importlib.import_module(c + ".webpage").PAGE for c in CARS}
body = re.search(r"<body>.*</html>\n?", src, re.S).group(0)
body = re.sub(r'<script type="importmap">.*?</script>\n<script type="module">\n.*?</script>', lambda m: '<script type="module" src="%s"></script>' % app, body, count=1, flags=re.S)


def page(name):
    p, car = WEB[name], json.loads(rd(DATA[name], "car.json"))
    for x in car["parts"]: x.pop("f0", None)
    own = dict(p["js"], name=name, short=p["short"], json=put(name + ".json", json.dumps(car, separators=(",", ":"), ensure_ascii=False)), bin=put(name + ".bin", rd(DATA[name], "car.bin")))
    n = dict(parts=len(car["parts"]), steps=max(x["s"] for x in car["parts"]) + 1); desc, url = p["desc"].format(**n), "%s/%s/" % (HOST, name)
    others = ", ".join('<a href="/%s/">%s</a>' % (c, WEB[c]["short"]) for c in CARS if c != name)
    fill = dict(p, **n, others="See also: " + others if others else "", car=json.dumps(own, separators=(",", ":")).replace("<", "\\u003c"))
    text = re.sub(r"\{\{(\w+)\}\}", lambda m: str(fill[m[1]]), body)
    head = """<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<title>%s</title>
<meta name="description" content="%s">
<meta name="viewport" content="width=device-width, initial-scale=1, viewport-fit=cover">
<link rel="canonical" href="%s">
<meta property="og:type" content="website"><meta property="og:site_name" content="Unbolted"><meta property="og:url" content="%s">
<meta property="og:title" content="%s"><meta property="og:description" content="%s">
<meta property="og:image" content="%s%s"><meta property="og:image:width" content="1200"><meta property="og:image:height" content="630"><meta property="og:image:alt" content="%s">
<meta name="twitter:card" content="summary_large_image">
<link rel="icon" href="/favicon.svg" type="image/svg+xml">
<link rel="stylesheet" href="%s">
<link rel="modulepreload" href="%s">
</head>
""" % (p["title"], html.escape(desc), url, url, p["title"], html.escape(desc), HOST, put(p["cover"], rd(ROOT, "unbolted", p["cover"])), html.escape(p["cover_alt"]), css, three)
    assert "{{" not in text and "jsdelivr" not in text + js and "googleapis" not in head + text and "claude" not in head + text + js, "something still points outside"
    os.makedirs(os.path.join(OUT, name)); w(name + "/index.html", head + text)


for c in CARS: page(c)
w("favicon.svg", '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 32 32"><path d="M9 3h14l7 13-7 13H9L2 16z" fill="#b8410f"/><circle cx="16" cy="16" r="6.5" fill="#f6f8f7"/></svg>\n')
w("404.html", """<!DOCTYPE html><html lang="en"><head><meta charset="utf-8"><title>Page not found</title><meta name="viewport" content="width=device-width, initial-scale=1"><link rel="icon" href="/favicon.svg" type="image/svg+xml"><link rel="stylesheet" href="%s"></head>
<body><header style="pointer-events:auto"><h1>This page does not exist</h1><p>%s</p></header></body></html>\n""" % (css, " or ".join('<a href="/%s/" style="color:inherit;pointer-events:auto">open the %s</a>' % (c, WEB[c]["short"]) for c in CARS).replace("open", "Open", 1)))
w("robots.txt", "User-agent: *\nAllow: /\nSitemap: %s/sitemap.xml\n" % HOST)
w("sitemap.xml", '<?xml version="1.0" encoding="UTF-8"?>\n<urlset xmlns="http://www.sitemaps.org/schemas/sitemap/0.9">%s</urlset>\n' % "".join("<url><loc>%s/%s/</loc></url>" % (HOST, c) for c in CARS))
w("licenses.txt", "three.js 0.170.0\n\n" + rd(VEN, "three-LICENSE.txt").decode() + "\n\nBarlow typeface\n\n" + rd(VEN, "barlow-LICENSE.txt").decode())
w("_redirects", "/ /%s/ 302\n" % CARS[0])
w("_headers", """/*
  Content-Security-Policy: default-src 'none'; script-src 'self'; style-src 'self' 'unsafe-inline'; img-src 'self' data: blob:; font-src 'self'; connect-src 'self'; base-uri 'none'; form-action 'none'; frame-ancestors 'self'; object-src 'none'; upgrade-insecure-requests
  X-Content-Type-Options: nosniff
  Referrer-Policy: strict-origin-when-cross-origin
  Permissions-Policy: camera=(), microphone=(), geolocation=(), payment=(), usb=()

/assets/*
  Cache-Control: public, max-age=31536000, immutable
""")
tot = 0
for d, _, fs in os.walk(OUT):
    for f in fs: n = os.path.getsize(os.path.join(d, f)); tot += n; print("%9d  %s" % (n, os.path.relpath(os.path.join(d, f), OUT)))
print("total %.1f MB" % (tot / 1e6))
