#!/usr/bin/env python3
"""Turn the PX4 x500 Gazebo meshes into three small .glb files for our viewer.
Source: https://github.com/PX4/PX4-gazebo-models  models/x500_base  (BSD-3-Clause, see assets/models/LICENSE_x500.txt)
Run:   python3 tools/make_x500_assets.py <path-to-PX4-gazebo-models>/models/x500_base/meshes assets/models
Needs: pip install trimesh pycollada fast-simplification numpy
Output (model frame: x forward, y left, z up, metres, origin = centre of the frame):
  x500_body.glb       frame, landing gear, flight-controller box and the 4 motor bases, ready placed
  x500_rotor_ccw.glb  propeller + motor bell for a counter-clockwise rotor, hub at the origin
  x500_rotor_cw.glb   same for a clockwise rotor
Rotor hubs sit at (+-0.174, +-0.174, 0.06) above the frame origin; the viewer places them from that."""
import sys, os, numpy as np, trimesh
import fast_simplification as fs
src, out = sys.argv[1], sys.argv[2]
os.makedirs(out, exist_ok=True)

def rz(a): c, s = np.cos(a), np.sin(a); return np.array([[c,-s,0,0],[s,c,0,0],[0,0,1,0],[0,0,0,1]])
def tr(x,y,z): m = np.eye(4); m[:3,3] = (x,y,z); return m
def sc(k): m = np.eye(4); m[0,0]=m[1,1]=m[2,2]=k; return m

def load_flat(path):
    """all parts of a .dae, with their scene transforms applied, as {name: Trimesh}"""
    s = trimesh.load(path); parts = {}
    for node in s.graph.nodes_geometry:
        T, g = s.graph[node]
        parts[g] = s.geometry[g].copy().apply_transform(T)
    return parts
def pbr(rgb, metal, rough):
    return trimesh.visual.material.PBRMaterial(baseColorFactor=[int(255*c) for c in rgb]+[255], metallicFactor=metal, roughnessFactor=rough)
def finish(m, name, mat, keep=1.0):
    v, f = np.asarray(m.vertices), np.asarray(m.faces)
    if keep < 1.0 and len(f) > 400:
        v, f = fs.simplify(v.astype(np.float32), f.astype(np.int32), target_reduction=1.0-keep)
    n = trimesh.Trimesh(vertices=v, faces=f, process=True)
    n.visual = trimesh.visual.TextureVisuals(material=mat)
    n.metadata["name"] = name
    _ = n.vertex_normals          # computing them now makes the glb file carry normals (our loader needs them)
    return n
def save(meshes, path):
    sc_ = trimesh.Scene()
    for name, m in meshes: sc_.add_geometry(m, geom_name=name, node_name=name)
    sc_.export(path)
    tri = sum(len(m.faces) for _, m in meshes)
    print(f"{os.path.basename(path):22s} {os.path.getsize(path)/1e6:5.2f} MB  {tri:6d} triangles  size {np.round(sc_.bounds[1]-sc_.bounds[0],3).tolist()} m")

# materials by part name: (colour, metal, roughness, keep fraction of triangles)
MAT = {"CarbonFiber-mesh":((0.035,0.037,0.042),0.25,0.38,0.45), "Metal-mesh":((0.55,0.56,0.58),0.9,0.30,0.5),
       "LandingFoam-mesh":((0.70,0.70,0.70),0.0,0.85,0.6), "LandingRubber-mesh":((0.02,0.02,0.02),0.0,0.9,0.6),
       "RailsRubber-mesh":((0.03,0.03,0.03),0.0,0.9,0.6), "FMUK66-mesh":((0.08,0.30,0.14),0.1,0.5,0.4),
       "RailsAntennaHolder-mesh":((0.95,0.85,0.05),0.0,0.5,0.6), "LandingPlastic-mesh":((0.05,0.05,0.06),0.0,0.45,0.35),
       "FMURubber-mesh":((0.12,0.16,0.55),0.0,0.7,0.6)}

# ---- body: frame (yaw pi, up 0.025) + 4 motor bases
body = []
for name, m in load_flat(f"{src}/NXP-HGD-CF.dae").items():
    col, me, ro, keep = MAT[name]
    m = m.copy().apply_transform(tr(0,0,0.025) @ rz(np.pi))
    body.append((name.replace("-mesh",""), finish(m, name, pbr(col, me, ro), keep)))
base = list(load_flat(f"{src}/5010Base.dae").values())[0]
for i,(x,y) in enumerate([(0.174,0.174),(-0.174,0.174),(0.174,-0.174),(-0.174,-0.174)]):
    m = base.copy().apply_transform(tr(x,y,0.032) @ rz(-0.45))
    body.append((f"MotorBase{i}", finish(m, f"MotorBase{i}", pbr((0.10,0.10,0.11),0.85,0.35), 1.0)))
save(body, f"{out}/x500_body.glb")

# ---- rotors: propeller (stl, scale 0.846, offset as in the PX4 model file) + motor bell 0.032 below the hub
bell = list(load_flat(f"{src}/5010Bell.dae").values())[0]
for kind in ("ccw","cw"):
    p = trimesh.load(f"{src}/1345_prop_{kind}.stl")
    p.apply_transform(tr(-0.022,-0.14638461538461536,-0.016) @ sc(0.8461538461538461))
    b = bell.copy().apply_transform(tr(0,0,-0.032))
    save([("Prop", finish(p, "Prop", pbr((0.07,0.07,0.075),0.0,0.40), 0.5)),
          ("MotorBell", finish(b, "MotorBell", pbr((0.18,0.17,0.16),0.9,0.28), 1.0))], f"{out}/x500_rotor_{kind}.glb")
