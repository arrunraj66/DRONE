#!/usr/bin/env python3
# mats01.py: piece 63c, six sourced materials appended to materials.csv (6061-T6 aluminium, three printed plastics, printed nylon-carbon, DragonPlate carbon tube)
# and the test_materials_more test added to CMakeLists.txt. Run from ~/drone_cube/fc:  python3 tools/mats01.py
# Check-first, all-or-nothing, a row whose id is already there is skipped; copies kept as <file>.bak_mats01; safe to run twice. Needs piece 63b first.
import os, shutil, sys

HEAD = "id,name,density_kgm3,E_gpa,strength_mpa,density_tag,tag,source"
ROWS = [
"aluminium_6061_t6,Aluminium 6061-T6 tube,2700,68.9,276,table,table,matweb ASM sheet (quickparts.com copy): density 2.7 g/cc and modulus 68.9 GPa; azom.com: yield 276 MPa and tensile 310 MPa; a uidaho.edu poster lists 255 MPa yield and 290 MPa tensile; 276 used; the older aluminium row says 450 MPa which is above 6061-T6's tensile limit so it is probably another alloy",
"petg_nanovia,PETG printed (Nanovia),1270,2.26,44,table,table,docs.rs-online.com Nanovia sheet: density 1.27 g/cm3; modulus 2260 MPa and ultimate strength 44 MPa pulled along the layers; across the layers it is weaker",
"petg_polymax,PETG printed (Polymaker PolyMax),1240,1.684,37.9,table,table,wiki.polymaker.com: density 1.24 g/cm3; along the layers (X-Y) modulus 1684 MPa and tensile 37.9 MPa; across the layers (Z) 1603 MPa and 29.4 MPa",
"pla_polylite,PLA printed (Polymaker PolyLite),1170,,52.3,table,table,wiki.polymaker.com data at a glance: density 1.17 g/cm3 and 52.3 MPa tensile along the layers; stiffness not found so arm bending is not worked out",
"pa6cf_polymaker,Nylon-carbon printed (Polymaker PA6-CF),,8.637,109.3,none,table,polymaker.com sheet V5.4 dry: modulus 8637 MPa and tensile 109.3 MPa along the layers; across the layers (Z) 3760 MPa and 54.0 MPa; the older V5 sheet says 7453 MPa and 105 MPa; density not found",
"carbon_dragonplate,Carbon tube (DragonPlate pultruded),1550,,,table,table,dragonplate.com: tube density 0.056 lb/in3 (= 1550 kg/m3) with about half epoxy; the fibre alone is 640 ksi (4413 MPa) and 34 Msi (234 GPa) but the finished tube's stiffness and strength are not given so they stay empty",
]
CM_OLD = 'quad_test(test_build_warn)\ntarget_compile_definitions(test_build_warn PRIVATE PARTS_DIR=\\"${CMAKE_SOURCE_DIR}/config/parts\\")\n'
CM_NEW = CM_OLD + 'quad_test(test_materials_more)\ntarget_compile_definitions(test_materials_more PRIVATE PARTS_DIR=\\"${CMAKE_SOURCE_DIR}/config/parts\\")\n'

def need(p):
    if not os.path.exists(p):
        print(f"{p} : NOT FOUND (are you in ~/drone_cube/fc ? did you run piece 63b first ?)");  sys.exit(1)
    return open(p).read()

for r in ROWS:
    if r.count(",") != HEAD.count(","):
        print(f"internal error: a row has {r.count(',')+1} cells, not {HEAD.count(',')+1}: {r[:50]}");  sys.exit(1)
t = need("config/parts/materials.csv")
if HEAD not in t.splitlines():
    print("config/parts/materials.csv : the header line was not found as expected, nothing changed");  sys.exit(1)
have = {l.split(",")[0] for l in t.splitlines() if l and not l.startswith("#")}
todo = [r for r in ROWS if r.split(",")[0] not in have]
newt = t if not todo else (t if t.endswith("\n") else t + "\n") + "\n".join(todo) + "\n"
m = need("CMakeLists.txt")
if "test_materials_more" in m: newm = m
elif m.count(CM_OLD) != 1:
    print(f"CMakeLists.txt : NOT changed. The test_build_warn lines were found {m.count(CM_OLD)} times, need 1 (run piece 63b first).");  sys.exit(1)
else: newm = m.replace(CM_OLD, CM_NEW)
for p, old, new, n in (("config/parts/materials.csv", t, newt, len(todo)), ("CMakeLists.txt", m, newm, 1)):
    if new == old: print(f"{p} : nothing to add");  continue
    shutil.copy(p, p + ".bak_mats01");  open(p, "w").write(new);  print(f"{p} : {n} added")
print("mats01: done")
