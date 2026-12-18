#!/usr/bin/env python3
# sitl_tcp01.py: piece 58, sitl gets a TCP server (Mission Planner style, port 5760): ./build/sitl --tcp 5760
# Run from ~/drone_cube/fc:  python3 tools/sitl_tcp01.py
# Changes tools/sitl.cpp and CMakeLists.txt (one test line). Every edit is checked first, the file is changed all or nothing, a copy is kept as <file>.bak_sitl_tcp01.
import os, shutil, sys

def edit(path, ops):
    if not os.path.exists(path):
        print(f"{path} : NOT FOUND (are you in ~/drone_cube/fc ?)");  return False
    text = open(path).read();  notes = [];  n = 0
    for op in ops:
        kind = op[0]
        if kind == "sub":                                   # exact piece of text -> new text
            _, old, new = op
            if new in text: continue
            if text.count(old) != 1: notes.append(f"found {text.count(old)} times (need 1): {old.strip()}");  continue
            text = text.replace(old, new);  n += 1
        elif kind == "after":                               # new lines after the line that contains the anchor
            _, anchor, new = op
            if new.strip().split("\n")[0].strip() in text: continue
            lines = text.split("\n");  hits = [i for i, l in enumerate(lines) if anchor in l]
            if len(hits) != 1: notes.append(f"line with '{anchor}' found {len(hits)} times (need 1)");  continue
            lines.insert(hits[0] + 1, new);  text = "\n".join(lines);  n += 1
    if notes:
        print(f"{path} : NOT changed");  [print("    " + x) for x in notes];  return False
    if n:
        shutil.copy(path, path + ".bak_sitl_tcp01");  open(path, "w").write(text)
    print(f"{path} : {'patched (%d changes)' % n if n else 'already done'}");  return True

ok = edit("tools/sitl.cpp", [
    ("after", "--serial /dev/ttyUSB0 --baud 57600",
     "//   ./build/sitl --tcp 5760                             be a TCP server, like ArduPilot's simulator: Mission Planner connects to it (piece 58)"),
    ("after", '#include "serial_transport.h"', '#include "tcp_server_transport.h"'),
    ("sub", "bool perfect = false;  double seconds = 1e18, speed = 1.0;",
            "int tcp_port = 0;  bool perfect = false;  double seconds = 1e18, speed = 1.0;"),
    ("after", 'else if (a == "--baud" && i + 1 < argc) baud = std::atoi(argv[++i]);',
     '        else if (a == "--tcp" && i + 1 < argc) tcp_port = std::atoi(argv[++i]);'),
    ("sub", "    if (!serial_dev.empty()) {",
     "    if (tcp_port > 0) {\n"
     "        auto t = std::make_unique<TcpServerTransport>(tcp_port);\n"
     "        if (!t->ok()) return 1;\n"
     "        wire_owner = std::move(t);\n"
     "        std::printf(\"sitl: TCP server on port %d (connect Mission Planner with TCP, host 127.0.0.1), %d saved numbers loaded, %.0fx speed\\n\", tcp_port, loaded, speed);\n"
     "    } else if (!serial_dev.empty()) {"),
])
ok &= edit("CMakeLists.txt", [
    ("after", "quad_test(test_serial hal_sim flight mavlink_link)", "  quad_test(test_tcp mavlink_link)"),
])
print("sitl_tcp01: done" if ok else "sitl_tcp01: some edits could not be placed (the file is untouched; fix the line it names, then run it again)")
sys.exit(0 if ok else 1)
