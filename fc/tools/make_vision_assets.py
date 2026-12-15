#!/usr/bin/env python3
"""Turn the PX4 Vision Gazebo meshes into three small .glb files for our viewer.
Source: https://github.com/PX4/PX4-gazebo-models  models/px4vision  (BSD-3-Clause, see assets/models/LICENSE_px4vision.txt)
Run:   python3 tools/make_vision_assets.py <path-to-PX4-gazebo-models>/models/px4vision/meshes assets/models
Needs: pip install trimesh pycollada numpy   (fast-simplification only if you set REDUCE=0.3 to make the file smaller)
Output (model frame: x forward, y left, z up, metres, origin = the flight controller):
  px4vision_body.glb   frame, arms, camera pods and GPS mast (96000 triangles, 2.3 MB)
  px4vision_prop_ccw.glb / px4vision_prop_cw.glb   one propeller each, hub at the origin
The four hubs sit at (+-0.0935, +-0.107, 0.03); the viewer places them from that."""
import sys, os, numpy as np, trimesh
try:
    import fast_simplification as fs
except ImportError:
    fs = None
src, out = sys.argv[1], sys.argv[2]
os.makedirs(out, exist_ok=True)

def pbr(rgb, metal, rough):
    return trimesh.visual.material.PBRMaterial(baseColorFactor=[int(255*c) for c in rgb]+[255], metallicFactor=metal, roughnessFactor=rough)
def mesh_of(path):
    s = trimesh.load(path); parts = []
    for node in s.graph.nodes_geometry:
        T, g = s.graph[node]
        parts.append(s.geometry[g].copy().apply_transform(T))
    return trimesh.util.concatenate(parts)
def finish(v, f, mat, name):
    m = trimesh.Trimesh(vertices=v, faces=f, process=True)
    m.visual = trimesh.visual.TextureVisuals(material=mat)
    m.metadata["name"] = name
    _ = m.vertex_normals             # computed now, so the glb carries normals (our loader needs them)
    return m
def save(meshes, path):
    sc_ = trimesh.Scene()
    for name, m in meshes: sc_.add_geometry(m, geom_name=name, node_name=name)
    sc_.export(path)
    print(f"{os.path.basename(path):24s} {os.path.getsize(path)/1e6:5.2f} MB  {sum(len(m.faces) for _, m in meshes):6d} triangles  size {np.round(sc_.bounds[1]-sc_.bounds[0],3).tolist()} m")

# body: millimetres, Y up in the file; the model.sdf turns it by roll 90 degrees and 0.57 degree of yaw and scales it by 0.001
b = mesh_of(os.path.join(src, "body.dae"))
v = np.asarray(b.vertices) * 0.001
v = np.stack([v[:, 0], -v[:, 2], v[:, 1]], axis=1)            # roll +90 degrees: (x, y, z) -> (x, -z, y)
c, s = np.cos(0.01), np.sin(0.01)
v = np.stack([c*v[:, 0] - s*v[:, 1], s*v[:, 0] + c*v[:, 1], v[:, 2]], axis=1)
f = np.asarray(b.faces)
REDUCE = float(os.environ.get("REDUCE", "0"))            # 0 = keep every triangle (96000, a 2.3 MB file: it looks right); thin plates break if you reduce much
v, f = v.astype(np.float32), f.astype(np.int32)
if REDUCE > 0: v, f = fs.simplify(v, f, target_reduction=REDUCE)
cz = v[f][:, :, 2].mean(axis=1)                                 # face height: the GPS mast and puck (high up) get a lighter grey
hi = cz > 0.105
parts = []
for name, sel, mat in (("frame", ~hi, pbr((0.045, 0.050, 0.060), 0.55, 0.35)), ("mast", hi, pbr((0.55, 0.58, 0.62), 0.6, 0.30))):
    if sel.any():
        used, inv = np.unique(f[sel], return_inverse=True)
        parts.append((name, finish(v[used], inv.reshape(-1, 3), mat, name)))
save(parts, os.path.join(out, "px4vision_body.glb"))

for tag in ("ccw", "cw"):
    p = mesh_of(os.path.join(src, f"iris_prop_{tag}.dae"))
    pv = np.asarray(p.vertices) * 0.6                           # model.sdf scales the propeller by 0.6
    m = finish(pv, np.asarray(p.faces), pbr((0.10, 0.75, 0.95), 0.1, 0.45), "prop")
    save([("prop", m)], os.path.join(out, f"px4vision_prop_{tag}.glb"))
