# fetch_tiles.py: copies a SMALL area of map tiles from a tile server into maps/<name>/ (piece M6b), politely: one request at a time,
# a pause between requests, a hard limit on the number of tiles, and tiles you already have are skipped.
# YOU are responsible for the terms of the server you point it at: use only a source whose licence lets you save tiles
# (for example the Sentinel-2 cloudless 2016 layer, CC BY 4.0, or a server you run yourself). It refuses the servers whose rules forbid saving.
#   python3 tools/fetch_tiles.py --url "https://HOST/PATH/{z}/{x}/{y}.jpg" --lat 47.397 --lon 8.545 --radius 800 --zooms 12-15 \
#           --out maps/mysat --attribution "the exact attribution text the source asks for"
# The URL needs {z} {x} {y} (x = column, y = row counted from the north: the usual web-map order). Some servers want {z}/{y}/{x}: just write it so.
import argparse, math, os, sys, time, urllib.error, urllib.parse, urllib.request

REFUSE = ["tile.openstreetmap.org", "arcgisonline.com", "api.mapbox.com", "mt0.google", "mt1.google", "khms", "virtualearth.net"]

def wx(lon, z): return (lon + 180.0) / 360.0 * 2 ** z
def wy(lat, z): return (1.0 - math.asinh(math.tan(math.radians(lat))) / math.pi) / 2.0 * 2 ** z

ap = argparse.ArgumentParser()
ap.add_argument("--url", required=True); ap.add_argument("--out", required=True)
ap.add_argument("--lat", type=float, required=True); ap.add_argument("--lon", type=float, required=True)
ap.add_argument("--radius", type=float, default=500.0, help="metres around the point")
ap.add_argument("--zooms", default="12-15"); ap.add_argument("--max-tiles", type=int, default=300)
ap.add_argument("--delay", type=float, default=0.5, help="seconds between requests"); ap.add_argument("--attribution", default="")
ap.add_argument("--user-agent", default="quad_fc-gcs-tilefetch/1 (personal flight planning; small area)")
a = ap.parse_args()

host = urllib.parse.urlparse(a.url).netloc.lower()
for r in REFUSE:
    if r in host:
        print("refused: %s does not allow saving its tiles (offline or bulk use). Use a source whose licence allows it, or your own photo." % host); sys.exit(2)
for k in ("{z}", "{x}", "{y}"):
    if k not in a.url: print("the url needs " + k); sys.exit(2)
z0, z1 = (int(v) for v in a.zooms.split("-")) if "-" in a.zooms else (int(a.zooms),) * 2
dlat = a.radius / 111320.0; dlon = a.radius / (111320.0 * math.cos(math.radians(a.lat)))
todo = []
for z in range(z0, z1 + 1):
    for x in range(int(wx(a.lon - dlon, z)), int(wx(a.lon + dlon, z)) + 1):
        for y in range(int(wy(a.lat + dlat, z)), int(wy(a.lat - dlat, z)) + 1): todo.append((z, x, y))
ext = os.path.splitext(urllib.parse.urlparse(a.url).path)[1] or ".png"
print("%d tiles needed (zoom %d-%d, %.0f m around %.5f, %.5f)" % (len(todo), z0, z1, a.radius, a.lat, a.lon))
if len(todo) > a.max_tiles:
    print("that is more than --max-tiles %d. Make --radius or the zoom range smaller (or raise --max-tiles if the source allows it)." % a.max_tiles); sys.exit(2)
got = skipped = failed = 0
for (z, x, y) in todo:
    path = os.path.join(a.out, str(z), str(x), str(y) + ext)
    if os.path.exists(path): skipped += 1; continue
    url = a.url.replace("{z}", str(z)).replace("{x}", str(x)).replace("{y}", str(y))
    try:
        with urllib.request.urlopen(urllib.request.Request(url, headers={"User-Agent": a.user_agent}), timeout=30) as r: data = r.read()
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, "wb") as f: f.write(data)
        got += 1
    except (urllib.error.URLError, OSError) as e:
        failed += 1; print("  failed %d/%d/%d: %s" % (z, x, y, e))
        if failed >= 5 and got == 0: print("five failures and nothing saved: stopping"); break
    time.sleep(a.delay)
if a.attribution:
    os.makedirs(a.out, exist_ok=True)
    with open(os.path.join(a.out, "attribution.txt"), "w") as f: f.write(a.attribution + "\n")
print("saved %d, already there %d, failed %d  ->  %s" % (got, skipped, failed, a.out))
