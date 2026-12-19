#!/usr/bin/env python3
# heavy01.py: piece 63a, heavy-lift parts: 7 Tattu LiPo packs (6S and 12S) appended to batteries.csv, 9 big ESCs appended to escs.csv,
# and the test_heavy_parts test added to CMakeLists.txt. Run from ~/drone_cube/fc:  python3 tools/heavy01.py
# Check-first and all-or-nothing: the files are only changed if every one can be changed. A row whose id is already there is skipped.
# Copies are kept as <file>.bak_heavy01. Safe to run twice. Needs pieces 61a and 62a first (the CMake anchor).
import os, shutil, sys

BAT_HEAD = "id,maker,model,chem,cells,mah,nominal_v,c_cont,mass_g,wh,tag,source"
ESC_HEAD = "id,maker,model,cont_a,peak_a,cells_min,cells_max,mass_g,bec,firmware,channels,tag,source"
BAT = [
"tattu_plus_22000_6s_25c,Tattu,Plus 22000 mAh 6S 25C,LiPo,6,22000,3.7,25,2640,488.4,maker,gensace.de and grepow.com pages: 2640 g (+-10 g) and 488.4 Wh; getfpv.com lists 2650 g; an older pack weighed 2544 g; grepow's series table says 2063 g for this pack which looks like a typo",
"tattu_plus_16000_6s_15c,Tattu,Plus 16000 mAh 6S 15C,LiPo,6,16000,3.7,15,2040,,maker,grepow.com series table: 2040 g (+-20 g); adorama.com lists 2.06 kg",
"tattu_plus_12000_6s_15c,Tattu,Plus 12000 mAh 6S 15C,LiPo,6,12000,3.7,15,1640,,maker,gensace.de page: 1640 g; the grepow.com series table agrees",
"tattu_plus_10000_6s_25c,Tattu,Plus 10000 mAh 6S 25C,LiPo,6,10000,3.7,25,1466,,maker,grepow.com series table: 1466 g (+-20 g)",
"tattu_plus_10000_12s_15c_compact,Tattu,Plus 1.0 Compact 10000 mAh 12S 15C,LiPo,12,10000,3.7,15,2800,444,maker,grepow.com Tattu Plus 1.0 Compact table: 2800 g (+-100 g) and 444 Wh",
"tattu_plus_16000_12s_15c_compact,Tattu,Plus 1.0 Compact 16000 mAh 12S 15C,LiPo,12,16000,3.7,15,4250,710.4,maker,rc-innovations.es and studiosport.fr pages: 4250 g; grepow.com table: 710.4 Wh",
"tattu_plus_22000_12s_25c,Tattu,Plus 22000 mAh 12S 25C,LiPo,12,22000,3.7,25,5800,976.8,maker,genstattu.com page: 5800 g (+-20 g); grepow.com table: 976.8 Wh",
]
ESC = [
"hw_xrotor_pro_h80a_14s_foc,Hobbywing,XRotor Pro H80A 14S FOC,40,100,6,14,87,none,,1,maker,hobbywing.com page: 40 A continuous with good heat dissipation and 100 A peak (3 s) although the name says 80A; hobbywingdirect.com: 87 g without wires",
"hw_xrotor_pro_hv_80a,Hobbywing,XRotor Pro HV 80A,80,100,4,12,,none,,1,shop,amainhobbies.com page: 80 A continuous and 100 A peak (10 s); 4-12S; a 6 V fan port; no mass given",
"hw_xrotor_pro_h120a_14s_foc,Hobbywing,XRotor Pro H120A 14S FOC V1,60,120,12,14,,,,1,maker,hobbywing.com page: 60 A continuous with good heat dissipation; 120 A peak (3 s); 12-14S",
"hw_xrotor_pro_h200a_24s_bldc,Hobbywing,XRotor Pro H200A 24S BLDC,100,220,12,24,,,,1,maker,hobbywing.com page: 100 A continuous with good heat dissipation; 220 A peak (3 s); 12-24S",
"tm_flame_100a_14s,T-Motor,FLAME 100A 14S,100,120,6,14,,none,,1,maker,store.tmotor.com goods 387: 100 A continuous and 120 A peak (10 s); IP55; 6-14S",
"tm_flame_180a_12s_v2,T-Motor,FLAME 180A 12S V2.0,180,200,6,12,280,none,,1,shop,zbotic.in and robozar.com pages: 180 A continuous and 200 A peak (10 s); 280 g; 112x51x36 mm",
"tm_flame_80a_12s_v2,T-Motor,FLAME 80A 12S V2.0,80,,6,12,,,,1,rating-from-name,store.tmotor.com FLAME 80A 12S V2.0 page: 6-12S; only the 80 in the name is used",
"tm_v200a_14s,T-Motor,V200A 14S,100,200,6,14,243,,,1,maker,uav-en.tmotor.com ESC page: 6-14S; 100 A continuous; 200 A peak (3 s); 243 g without cable",
"tm_v150a_14s,T-Motor,V150A 14S,70,160,6,14,206,,,1,maker,uav-en.tmotor.com ESC page: 6-14S; 70 A continuous; 160 A peak (3 s); 206 g without cable",
]
CM_OLD = 'quad_test(test_prop_catalogue)\ntarget_compile_definitions(test_prop_catalogue PRIVATE PARTS_DIR=\\"${CMAKE_SOURCE_DIR}/config/parts\\")\n'
CM_NEW = CM_OLD + 'quad_test(test_heavy_parts)\ntarget_compile_definitions(test_heavy_parts PRIVATE PARTS_DIR=\\"${CMAKE_SOURCE_DIR}/config/parts\\")\n'

def need(path):
    if not os.path.exists(path):
        print(f"{path} : NOT FOUND (are you in ~/drone_cube/fc ? did you run pieces 61a and 62a first ?)");  sys.exit(1)
    return open(path).read()

def add_rows(path, head, rows):
    text = need(path)
    lines = text.splitlines()
    if head not in lines:
        print(f"{path} : the header line was not found as expected, nothing changed:\n   {head}");  sys.exit(1)
    have = {l.split(",")[0] for l in lines if l and not l.startswith("#")}
    todo = [r for r in rows if r.split(",")[0] not in have]
    for r in rows:
        if r.count(",") != head.count(","):
            print(f"internal error: a row has {r.count(',')+1} cells, not {head.count(',')+1}: {r[:60]}");  sys.exit(1)
    if not todo:
        return path, text, text, 0
    new = text if text.endswith("\n") else text + "\n"
    return path, text, new + "\n".join(todo) + "\n", len(todo)

plan = [add_rows("config/parts/batteries.csv", BAT_HEAD, BAT), add_rows("config/parts/escs.csv", ESC_HEAD, ESC)]
cm = need("CMakeLists.txt")
if "test_heavy_parts" in cm:
    plan.append(("CMakeLists.txt", cm, cm, 0))
else:
    if cm.count(CM_OLD) != 1:
        print(f"CMakeLists.txt : NOT changed. The test_prop_catalogue lines were found {cm.count(CM_OLD)} times, need 1 (run piece 62a first).");  sys.exit(1)
    plan.append(("CMakeLists.txt", cm, cm.replace(CM_OLD, CM_NEW), 1))

for path, old, new, n in plan:
    if new == old:
        print(f"{path} : nothing to add");  continue
    shutil.copy(path, path + ".bak_heavy01")
    open(path, "w").write(new)
    print(f"{path} : {n} added")
print("heavy01: done")
