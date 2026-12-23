# mktesttiles.py: writes a small folder of PRETEND map tiles (piece M6b) so you can try the tile layer without any download.
# Every tile has its zoom / x / y number written on it, a border and a grid, so you can see at once that tiles line up and that zoom works.
# Plain Python, no packages.   python3 tools/mktesttiles.py [--lat 47.397 --lon 8.545 --radius 500 --zooms 14-18 --out maps/test]
import argparse, math, os, struct, zlib

G = {  # 3 x 5 pixel letters
 "0": "111101101101111", "1": "010110010010111", "2": "111001111100111", "3": "111001111001111", "4": "101101111001001",
 "5": "111100111001111", "6": "111100111101111", "7": "111001001001001", "8": "111101111101111", "9": "111101111001111",
 "z": "111001010100111", "x": "101101010101101", "y": "101101010010010"}

def png(w, h, rows):
    def chunk(t, d): c = struct.pack(">I", len(d)) + t + d; return c + struct.pack(">I", zlib.crc32(t + d) & 0xffffffff)
    raw = b"".join(b"\x00" + bytes(r) for r in rows)
    return b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0)) + chunk(b"IDAT", zlib.compress(raw, 3)) + chunk(b"IEND", b"")

def text(rows, s, x0, y0, scale, col):
    for ci, ch in enumerate(s):
        bits = G[ch]
        for r in range(5):
            for c in range(3):
                if bits[r * 3 + c] == "1":
                    for dy in range(scale):
                        row = rows[y0 + r * scale + dy]
                        for dx in range(scale):
                            i = (x0 + ci * 4 * scale + c * scale + dx) * 3
                            row[i:i + 3] = bytes(col)

def tile(z, x, y):
    base = (58, 92, 74) if (x + y) % 2 == 0 else (84, 112, 92)
    rows = [bytearray(bytes(base) * 256) for _ in range(256)]
    for gy in range(0, 256, 64):                               # grid every 64 pixels
        for i in range(256): rows[gy][i * 3:i * 3 + 3] = bytes((120, 150, 130))
    for r in rows:
        for gx in range(0, 256, 64): r[gx * 3:gx * 3 + 3] = bytes((120, 150, 130))
    for i in range(256):                                       # border
        for (a, b) in ((0, i), (255, i), (i, 0), (i, 255)): rows[a][b * 3:b * 3 + 3] = bytes((235, 235, 235))
    text(rows, str(z), 8, 8, 5, (255, 255, 255))             # the zoom, big and white
    text(rows, "x" + str(x), 8, 36, 3, (255, 230, 120))
    text(rows, "y" + str(y), 8, 56, 3, (160, 220, 255))
    return png(256, 256, rows)

def wx(lon, z): return (lon + 180.0) / 360.0 * 2 ** z
def wy(lat, z): return (1.0 - math.asinh(math.tan(math.radians(lat))) / math.pi) / 2.0 * 2 ** z

ap = argparse.ArgumentParser()
ap.add_argument("--lat", type=float, default=47.397); ap.add_argument("--lon", type=float, default=8.545)
ap.add_argument("--radius", type=float, default=500.0, help="metres around the point")
ap.add_argument("--zooms", default="14-18"); ap.add_argument("--out", default="maps/test")
a = ap.parse_args()
z0, z1 = (int(v) for v in (a.zooms.split("-") + [a.zooms])[:2]) if "-" in a.zooms else (int(a.zooms), int(a.zooms))
dlat = a.radius / 111320.0; dlon = a.radius / (111320.0 * math.cos(math.radians(a.lat)))
n = 0
for z in range(z0, z1 + 1):
    xs = range(int(wx(a.lon - dlon, z)), int(wx(a.lon + dlon, z)) + 1)
    ys = range(int(wy(a.lat + dlat, z)), int(wy(a.lat - dlat, z)) + 1)
    for x in xs:
        os.makedirs(os.path.join(a.out, str(z), str(x)), exist_ok=True)
        for y in ys:
            with open(os.path.join(a.out, str(z), str(x), str(y) + ".png"), "wb") as f: f.write(tile(z, x, y))
            n += 1
with open(os.path.join(a.out, "attribution.txt"), "w") as f: f.write("pretend tiles made by tools/mktesttiles.py (not a real map)\n")
print("wrote %d tiles to %s (zoom %d to %d, %.0f m around %.5f, %.5f)" % (n, a.out, z0, z1, a.radius, a.lat, a.lon))
