"""Public site for Cloudflare (unbolted.relaxgames.studio), made from web/fj40 and web/vendor.
python3 scripts/web_site.py            -> web/unbolted/public
Nothing is loaded from other sites. File names carry a hash of their content, so they can be cached for good."""
import hashlib, html, json, os, re, shutil
ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "web"); SRC, VEN, OUT = (os.path.join(ROOT, d) for d in ("fj40", "vendor", "unbolted/public"))
HOST = "https://unbolted.relaxgames.studio"
if os.path.isdir(OUT): shutil.rmtree(OUT)
os.makedirs(OUT + "/assets"); os.makedirs(OUT + "/fj40")
rd = lambda *p: open(os.path.join(*p), "rb").read()


def put(name, data):
    data = data.encode() if isinstance(data, str) else data; stem, ext = os.path.splitext(name)
    path = "/assets/%s.%s%s" % (stem, hashlib.sha256(data).hexdigest()[:10], ext); open(OUT + path, "wb").write(data); return path


def swap(s, a, b):
    assert s.count(a) == 1, "%r found %d times" % (a[:70], s.count(a)); return s.replace(a, b)


src = rd(SRC, "index.html").decode()
three = put("three.js", rd(VEN, "three.module.min.js"))
orbit, room = (put(n, re.sub(r"from 'three'", "from '%s'" % three, rd(VEN, n).decode())) for n in ("OrbitControls.js", "RoomEnvironment.js"))
car = json.loads(rd(SRC, "car.json"))
for p in car["parts"]: p.pop("f0", None)
cj, cb = put("fj40.json", json.dumps(car, separators=(",", ":"), ensure_ascii=False)), put("fj40.bin", rd(SRC, "car.bin"))
js = re.search(r'<script type="module">\n(.*?)</script>', src, re.S).group(1)
for a, b in (('import("three")', 'import("%s")' % three), ('"three/addons/controls/OrbitControls.js"', '"%s"' % orbit), ('"three/addons/environments/RoomEnvironment.js"', '"%s"' % room),
             ('get("car.json")', 'get("%s")' % cj), ('get("car.bin")', 'get("%s")' % cb)): js = swap(js, a, b)
app = put("app.js", js)
face = "".join("@font-face{font-family:Barlow;font-weight:%d;font-display:swap;src:url(%s) format('woff2')}\n" % (w, put("barlow-%d.woff2" % w, rd(VEN, "barlow-latin-%d-normal.woff2" % w))) for w in (400, 500, 600))
css = put("style.css", face + re.search(r"<style>\n(.*?)</style>", src, re.S).group(1))
cover = put("cover.jpg", rd(ROOT, "unbolted/cover.jpg"))
desc = "Rotate a 1977 Toyota Land Cruiser FJ40 in 3D, take it apart in 41 steps, and click any of %d parts to see what it is." % len(car["parts"])
title = "Toyota Land Cruiser FJ40 in 3D, part by part"
head = """<title>%s</title>
<meta name="description" content="%s">
<meta name="viewport" content="width=device-width, initial-scale=1, viewport-fit=cover">
<link rel="canonical" href="%s/fj40/">
<meta property="og:type" content="website"><meta property="og:site_name" content="Unbolted"><meta property="og:url" content="%s/fj40/">
<meta property="og:title" content="%s"><meta property="og:description" content="%s">
<meta property="og:image" content="%s%s"><meta property="og:image:width" content="1200"><meta property="og:image:height" content="630"><meta property="og:image:alt" content="A light blue FJ40 with its parts laid out on the floor around it">
<meta name="twitter:card" content="summary_large_image">
<link rel="icon" href="/favicon.svg" type="image/svg+xml">
<link rel="stylesheet" href="%s">
<link rel="modulepreload" href="%s">
""" % (title, html.escape(desc), HOST, HOST, title, html.escape(desc), HOST, cover, css, three)
page = re.sub(r"<title>.*?</style>\n", lambda m: head, src, count=1, flags=re.S)
page = re.sub(r'<script type="importmap">.*?</script>\n<script type="module">\n.*?</script>', lambda m: '<script type="module" src="%s"></script>' % app, page, count=1, flags=re.S)
assert "jsdelivr" not in page + js and "googleapis" not in page and "claude" not in page + js, "something still points outside"
w = lambda n, t: open(os.path.join(OUT, n), "w").write(t)
w("fj40/index.html", page)
w("favicon.svg", '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 32 32"><path d="M9 3h14l7 13-7 13H9L2 16z" fill="#b8410f"/><circle cx="16" cy="16" r="6.5" fill="#f6f8f7"/></svg>\n')
w("404.html", """<!DOCTYPE html><html lang="en"><head><meta charset="utf-8"><title>Page not found</title><meta name="viewport" content="width=device-width, initial-scale=1"><link rel="icon" href="/favicon.svg" type="image/svg+xml"><link rel="stylesheet" href="%s"></head>
<body><header style="pointer-events:auto"><h1>This page does not exist</h1><p><a href="/fj40/" style="color:inherit">Open the FJ40</a></p></header></body></html>\n""" % css)
w("robots.txt", "User-agent: *\nAllow: /\nSitemap: %s/sitemap.xml\n" % HOST)
w("sitemap.xml", '<?xml version="1.0" encoding="UTF-8"?>\n<urlset xmlns="http://www.sitemaps.org/schemas/sitemap/0.9"><url><loc>%s/fj40/</loc></url></urlset>\n' % HOST)
w("licenses.txt", "three.js 0.170.0\n\n" + rd(VEN, "three-LICENSE.txt").decode() + "\n\nBarlow typeface\n\n" + rd(VEN, "barlow-LICENSE.txt").decode())
w("_redirects", "/ /fj40/ 302\n")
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
