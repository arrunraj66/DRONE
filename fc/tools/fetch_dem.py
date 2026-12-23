# fetch_dem.py: cuts a small piece of the free Copernicus 30 m height model (GLO-30) into maps/terrain/terrain.asc (piece M6c).
# It asks GDAL (gdal-bin: sudo apt install gdal-bin) to read ONLY the part you need straight from the public AWS bucket (no big download).
#   python3 tools/fetch_dem.py --lat 47.397 --lon 8.545 --radius 3000          (radius up to 10000 m; default 3000)
#   python3 tools/fetch_dem.py ... --dry-run                                   (only show the GDAL commands)
# (North of 50 degrees the model's squares are wider than tall; -tr makes them square again, 1 arc second = about 30 m.)
# This is a SURFACE model: trees and buildings are included. Heights are metres above sea level. The licence asks for the notice that
# is written to maps/terrain/attribution.txt (check the wording in the licence PDF at dataspace.copernicus.eu before you share a map).
import argparse, math, os, shutil, subprocess, sys

BUCKET = "https://copernicus-dem-30m.s3.amazonaws.com"
NOTICE = ("produced using Copernicus WorldDEM-30 (c) DLR e.V. 2010-2014 and (c) Airbus Defence and Space GmbH 2014-2018 "
          "provided under COPERNICUS by the European Union and ESA; all rights reserved")

def tile_name(lat_deg, lon_deg):                      # tiles are named by their south-west whole degree, e.g. N47_00 E008_00
    la, lo = math.floor(lat_deg), math.floor(lon_deg)
    return "Copernicus_DSM_COG_10_%s%02d_00_%s%03d_00_DEM" % ("N" if la >= 0 else "S", abs(la), "E" if lo >= 0 else "W", abs(lo))

ap = argparse.ArgumentParser()
ap.add_argument("--lat", type=float, required=True); ap.add_argument("--lon", type=float, required=True)
ap.add_argument("--radius", type=float, default=3000.0, help="metres around the point (up to 10000)")
ap.add_argument("--out", default="maps/terrain"); ap.add_argument("--dry-run", action="store_true")
a = ap.parse_args()
if not (0 < a.radius <= 10000): print("--radius must be between 1 and 10000 metres"); sys.exit(2)
dlat = a.radius / 111320.0; dlon = a.radius / (111320.0 * math.cos(math.radians(a.lat)))
lat0, lat1, lon0, lon1 = a.lat - dlat, a.lat + dlat, a.lon - dlon, a.lon + dlon
names = sorted({tile_name(la, lo) for la in (lat0, lat1) for lo in (lon0, lon1)})
urls = ["/vsicurl/%s/%s/%s.tif" % (BUCKET, n, n) for n in names]
os.makedirs(a.out, exist_ok=True)
vrt, asc = os.path.join(a.out, "dem_tmp.vrt"), os.path.join(a.out, "terrain.asc")
c1 = ["gdalbuildvrt", vrt] + urls
c2 = ["gdal_translate", "-projwin", "%.6f" % lon0, "%.6f" % lat1, "%.6f" % lon1, "%.6f" % lat0, "-tr", "0.0002777778", "0.0002777778", "-r", "bilinear", "-of", "AAIGrid", "-ot", "Float32",
      "-co", "DECIMAL_PRECISION=1", "-co", "FORCE_CELLSIZE=YES", vrt, asc]
print("tiles: " + ", ".join(names))
if a.dry_run:
    print(" ".join(c1)); print(" ".join(c2)); sys.exit(0)
for tool in ("gdalbuildvrt", "gdal_translate"):
    if not shutil.which(tool): print(tool + " not found: sudo apt install gdal-bin"); sys.exit(1)
env = dict(os.environ, CPL_VSIL_CURL_ALLOWED_EXTENSIONS=".tif", GDAL_DISABLE_READDIR_ON_OPEN="EMPTY_DIR")
for c in (c1, c2):
    r = subprocess.run(c, env=env, capture_output=True, text=True)
    if r.returncode != 0:
        print("failed: " + " ".join(c[:2]) + "\n" + (r.stderr or r.stdout)[-600:])
        print("If it says the file does not exist or access is denied: the tile may not be in the public set, or the name pattern differs.")
        print("Check tileList.txt at " + BUCKET + "/tileList.txt")
        sys.exit(1)
try: os.remove(vrt)
except OSError: pass
with open(os.path.join(a.out, "attribution.txt"), "w") as f: f.write(NOTICE + "\n")
print("wrote %s (%.0f m around %.5f, %.5f). In gcs: PLAN page, tick 'ground' (press 'reload' if it was open)." % (asc, a.radius, a.lat, a.lon))
