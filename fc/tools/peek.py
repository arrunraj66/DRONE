# peek.py: look inside a .glb file (no extra packages needed)
import json, struct, sys
data = open(sys.argv[1], "rb").read()
json_len = struct.unpack("<I", data[12:16])[0]          # the file starts with a 12-byte header, then the "label" part
info = json.loads(data[20:20 + json_len])               # the label part is plain text (JSON)
print("file:", sys.argv[1], " size:", len(data), "bytes")
for node in info["nodes"]:
    mesh = info["meshes"][node["mesh"]]
    prim = mesh["primitives"][0]
    tris = info["accessors"][prim["indices"]]["count"] // 3
    mat = info["materials"][prim["material"]]["pbrMetallicRoughness"]
    col = [round(c, 2) for c in mat["baseColorFactor"][:3]]
    print(f'{node["name"]:24s} triangles={tris:6d}  colour={col}  metallic={mat.get("metallicFactor", 1)}  roughness={mat.get("roughnessFactor", 1)}')
