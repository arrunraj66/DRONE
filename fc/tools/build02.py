#!/usr/bin/env python3
# build02.py: piece 60a. Run from ~/drone_cube/fc:  python3 tools/build02.py
# 1. FIXES a mistake in piece 59a/59c: "max thrust" used the strongest bench row even when that row was only a part-throttle row (e.g. 40 percent),
#    which understates the motor. Now only a 100 percent row counts; otherwise the maker's claim; otherwise unknown.
# 2. parts_db.h also reads an optional config/parts/my_motors.csv (motors you add in the BUILD tab); the catalogue test accepts tag "user".
# 3. adds the test_build_apply test to CMakeLists.txt.
# All-or-nothing: every change is checked first; nothing is written unless all of them can be made. Copies are kept as <file>.bak_build02.
import os, shutil, sys

edits = {
 "libs/parts_db.h": [
  ("        return best;\n    }\n};\n",
   "        return best;\n    }\n"
   "    // the strongest row measured at full throttle (100 percent): only that row says what the motor can do at most\n"
   "    const MotorTest* full_throttle_test(const std::string& motor_id) const {\n"
   "        const MotorTest* best = nullptr;\n"
   "        for (auto& t : tests) if (t.motor_id == motor_id && known(t.thrust_g) && t.throttle >= 99.5 && (!best || t.thrust_g > best->thrust_g)) best = &t;\n"
   "        return best;\n    }\n};\n",
   "full_throttle_test"),
  ("    if (const MotorTest* t = db.strongest_test(m.id)) return grams_to_newtons(t->thrust_g);\n",
   "    if (const MotorTest* t = db.full_throttle_test(m.id)) return grams_to_newtons(t->thrust_g);\n",
   "db.full_throttle_test(m.id)"),
  ("// Best known maximum push of one motor in newtons: a bench row if there is one, otherwise the maker's headline claim, otherwise -1.\n",
   "// Best known maximum push of one motor in newtons: a FULL-throttle bench row if there is one (part-throttle rows understate), otherwise the maker's headline claim, otherwise -1.\n",
   "FULL-throttle bench row"),
  ("        for (auto& f : read_csv(dir + \"/motors.csv\", 18, &error)) {\n",
   "        std::vector<std::vector<std::string>> motor_rows = read_csv(dir + \"/motors.csv\", 18, &error);\n"
   "        if (error.empty() && std::ifstream(dir + \"/my_motors.csv\").good()) {   // optional: motors added in the BUILD tab\n"
   "            auto mine = read_csv(dir + \"/my_motors.csv\", 18, &error);\n"
   "            motor_rows.insert(motor_rows.end(), mine.begin(), mine.end());\n"
   "        }\n"
   "        if (!error.empty()) return false;\n"
   "        for (auto& f : motor_rows) {\n",
   "motor_rows"),
 ],
 "tests/test_parts_db.cpp": [
  ("m.tag == \"maker\" || m.tag == \"shop\");", "m.tag == \"maker\" || m.tag == \"shop\" || m.tag == \"user\");", "m.tag == \"user\""),
 ],
 "libs/build_calc.h": [
  ("    if (const MotorTest* t = lib.db.strongest_test(in.motor_id)) if (known(t->current_a)) {\n",
   "    if (const MotorTest* t = lib.db.full_throttle_test(in.motor_id)) if (known(t->current_a)) {\n",
   "lib.db.full_throttle_test(in.motor_id)"),
 ],
 "CMakeLists.txt": [
  ("quad_test(test_build_calc)\ntarget_compile_definitions(test_build_calc PRIVATE PARTS_DIR=\\\"${CMAKE_SOURCE_DIR}/config/parts\\\")\n",
   "quad_test(test_build_calc)\ntarget_compile_definitions(test_build_calc PRIVATE PARTS_DIR=\\\"${CMAKE_SOURCE_DIR}/config/parts\\\")\n"
   "quad_test(test_build_apply hal_sim flight)\ntarget_compile_definitions(test_build_apply PRIVATE PARTS_DIR=\\\"${CMAKE_SOURCE_DIR}/config/parts\\\")\n",
   "test_build_apply"),
 ],
}

plan = []
for path, ops in edits.items():
    if not os.path.exists(path):
        print(f"{path} : NOT FOUND (are you in ~/drone_cube/fc ? did you run piece 59a/59b/59c first ?)");  sys.exit(1)
    text = open(path).read()
    new = text
    for old, rep, marker in ops:
        if marker in new:
            print(f"{path} : '{marker[:40]}' already done");  continue
        if new.count(old) != 1:
            print(f"{path} : NOT changed. The text to replace was found {new.count(old)} times, need 1:\n   {old.strip()[:90]}");  sys.exit(1)
        new = new.replace(old, rep)
    plan.append((path, text, new))

for path, text, new in plan:
    if new != text:
        shutil.copy(path, path + ".bak_build02")
        open(path, "w").write(new)
        print(f"{path} : patched")
print("build02: done")
