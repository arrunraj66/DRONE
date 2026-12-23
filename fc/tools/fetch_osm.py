# fetch_osm.py: makes config/scenery.txt (real streets, buildings, water, parks and trees round a place) from OpenStreetMap (piece L2).
# Data (c) OpenStreetMap contributors, licence ODbL: you may save and use it; if you show or share it, say so.
#   python3 tools/fetch_osm.py --lat 28.6129 --lon 77.2295 --radius 250 --set-origin
# --set-origin also makes this place the simulator's GPS start (config/sim_sensors.cfg), so the ground station map shows the same spot.
# --input FILE reads a saved answer instead of asking the server; --save FILE keeps the server's answer. One small request per run.
import argparse, json, math, os, re, shutil, sys, urllib.parse, urllib.request

ROAD_WIDTH = {"motorway": 14, "trunk": 12, "primary": 10, "secondary": 9, "tertiary": 8, "residential": 6, "unclassified": 6, "living_street": 5,
              "service": 4, "pedestrian": 4, "footway": 1.8, "path": 1.5, "cycleway": 2, "track": 3, "steps": 1.8}

def number(text):
    m = re.match(r"\s*([0-9]+(\.[0-9]+)?)", text or "")
    return float(m.group(1)) if m else None

def height_of(tags, default):
    h = number(tags.get("height")) or number(tags.get("building:height"))
    if h: return h
    lv = number(tags.get("building:levels"))
    return lv * 3.0 if lv else default

def convert(data, lat0, lon0, radius, default_height):
    kn, ke = 111320.0, 111320.0 * math.cos(math.radians(lat0))
    def ne(p): return ((p["lat"] - lat0) * kn, (p["lon"] - lon0) * ke)
    lines, count = [], {"house": 0, "road": 0, "water": 0, "green": 0, "tree": 0}
    def put(kind, head, pts):
        lines.append(" ".join([kind] + ["%.1f" % v for v in head] + ["%.2f %.2f" % p for p in pts])); count[kind] += 1
    for el in data.get("elements", []):
        tags = el.get("tags", {})
        if el.get("type") == "node" and tags.get("natural") == "tree":
            n, e = ne(el); lines.append("tree %.2f %.2f %.1f" % (n, e, number(tags.get("height")) or 6.0)); count["tree"] += 1; continue
        if el.get("type") != "way" or "geometry" not in el: continue
        pts = [ne(p) for p in el["geometry"] if p]
        closed = len(pts) > 3 and abs(pts[0][0] - pts[-1][0]) < 0.01 and abs(pts[0][1] - pts[-1][1]) < 0.01
        if closed: pts = pts[:-1]
        if not any(math.hypot(*p) <= radius * 1.2 for p in pts): continue
        if "building" in tags and closed and len(pts) >= 3: put("house", [height_of(tags, default_height)], pts)
        elif "highway" in tags and len(pts) >= 2: put("road", [ROAD_WIDTH.get(tags["highway"], 5)], pts)
        elif closed and tags.get("natural") == "water": put("water", [], pts)
        elif closed and (tags.get("leisure") or tags.get("landuse") or tags.get("natural")): put("green", [], pts)
    return lines, count

def query(lat, lon, radius):
    a = "(around:%d,%f,%f)" % (radius, lat, lon)
    return ("[out:json][timeout:60];(" + 'way["building"]%s;way["highway"]%s;way["natural"="water"]%s;' % (a, a, a)
            + 'way["leisure"~"^(park|pitch|garden|playground)$"]%s;way["landuse"~"^(grass|forest|meadow|recreation_ground|farmland|orchard)$"]%s;' % (a, a)
            + 'way["natural"~"^(wood|grassland|scrub)$"]%s;node["natural"="tree"]%s;);out geom;' % (a, a))

def set_origin(path, lat, lon):
    if not os.path.exists(path): print("no %s: origin not changed" % path); return
    text = open(path).read()
    new = text
    for key, val in (("gps.origin_lat_deg", lat), ("gps.origin_lon_deg", lon)):
        new, n = re.subn(r"(?m)^(\s*%s\s*=?\s*)-?[0-9.]+" % re.escape(key), lambda m: m.group(1) + "%.7f" % val, new)
        if n != 1: print("could not find %s in %s: origin not changed" % (key, path)); return
    shutil.copy(path, path + ".bak_osm"); open(path, "w").write(new)
    print("simulator GPS start set to %.6f, %.6f (old file kept as %s.bak_osm)" % (lat, lon, path))

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--lat", type=float, required=True); ap.add_argument("--lon", type=float, required=True)
    ap.add_argument("--radius", type=int, default=250); ap.add_argument("--out", default="config/scenery.txt")
    ap.add_argument("--default-height", type=float, default=6.0, help="for buildings with no height in the data")
    ap.add_argument("--server", default="https://overpass-api.de/api/interpreter")
    ap.add_argument("--input"); ap.add_argument("--save"); ap.add_argument("--set-origin", action="store_true")
    a = ap.parse_args()
    if not 20 <= a.radius <= 800: print("radius must be 20 to 800 metres"); return 2
    if a.input: data = json.load(open(a.input))
    else:
        req = urllib.request.Request(a.server, data=urllib.parse.urlencode({"data": query(a.lat, a.lon, a.radius)}).encode(),
                                     headers={"User-Agent": "quad_fc-scenery/1 (personal flight simulator)"})
        try:
            with urllib.request.urlopen(req, timeout=90) as r: raw = r.read()
        except Exception as e:
            print("the server did not answer: %s\nwait a minute and try again, or use --server with another Overpass server" % e); return 1
        if a.save: open(a.save, "wb").write(raw)
        data = json.loads(raw)
    lines, count = convert(data, a.lat, a.lon, a.radius, a.default_height)
    if not lines: print("nothing found there; %s not written" % a.out); return 1
    with open(a.out, "w") as f:
        f.write("# made by tools/fetch_osm.py round %.6f, %.6f, radius %d m\n# Map data (c) OpenStreetMap contributors, ODbL: openstreetmap.org/copyright\n" % (a.lat, a.lon, a.radius))
        f.write("\n".join(lines) + "\n")
    print("wrote %s: %d buildings, %d roads, %d water, %d green, %d trees" % (a.out, count["house"], count["road"], count["water"], count["green"], count["tree"]))
    if a.set_origin: set_origin("config/sim_sensors.cfg", a.lat, a.lon)
    return 0

sys.exit(main())
