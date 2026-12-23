# mktestterrain.py: writes a PRETEND ground-height grid (piece M6c) to try the ground layer without any download: a gentle slope and
# one round hill about 200 m east of the point. Same file format as the real one (tools/fetch_dem.py). Plain Python.
#   python3 tools/mktestterrain.py [--lat 47.397 --lon 8.545 --out maps/terrain]
import argparse, math, os
ap = argparse.ArgumentParser()
ap.add_argument("--lat", type=float, default=47.397); ap.add_argument("--lon", type=float, default=8.545)
ap.add_argument("--out", default="maps/terrain")
a = ap.parse_args()
n, cell = 134, 1.0 / 3600.0                                    # 134 x 134 squares of one arc second (about 30 m): 4 km across
south = a.lat - n * cell / 2; west = a.lon - n * cell / 2
mlat, mlon = 111320.0, 111320.0 * math.cos(math.radians(a.lat))
os.makedirs(a.out, exist_ok=True)
with open(os.path.join(a.out, "terrain.asc"), "w") as f:
    f.write("ncols %d\nnrows %d\nxllcorner %.8f\nyllcorner %.8f\ncellsize %.10f\nNODATA_value -9999\n" % (n, n, west, south, cell))
    for r in range(n):
        lat = south + (n - r - 0.5) * cell
        row = []
        for c in range(n):
            lon = west + (c + 0.5) * cell
            dn, de = (lat - a.lat) * mlat, (lon - a.lon) * mlon
            hill = 45.0 * math.exp(-(((dn - 100) ** 2 + (de - 200) ** 2) / 90.0 ** 2))
            row.append("%.1f" % (450.0 + 0.01 * de + hill))
        f.write(" ".join(row) + "\n")
with open(os.path.join(a.out, "attribution.txt"), "w") as f: f.write("pretend ground made by tools/mktestterrain.py (not real)\n")
print("wrote %s/terrain.asc (%d x %d points around %.5f, %.5f; a 45 m hill 200 m east, 100 m north)" % (a.out, n, n, a.lat, a.lon))
