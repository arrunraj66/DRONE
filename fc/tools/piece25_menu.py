import sys
p = "viewer/menu.h"
s = open(p).read()
if "add_choice" in s:
    print("menu.h: already applied: nothing changed"); sys.exit(0)
edits = []
def rep(old, new): edits.append((old, new))
rep('''    bool is_switch;           // true: the line is OFF (0) or ON (1)
};''', '''    bool is_switch;           // true: the line is OFF (0) or ON (1)
    const char* const* names = nullptr;   // for a choice line: the names of the choices (the number is 0, 1, 2 ...)
    int n_names = 0;
    bool restarts = true;     // false: changing the line does not restart the run (a look, not a number of the simulation)
};''')
rep('''    std::vector<int> lines() const {''', '''    // A line that picks one of several named choices (a look of the drone, for example). It does not restart the run.
    void add_choice(const char* group, const char* label, double* value, const char* const* names, int n) {
        bool known = false;  for (const auto& g : groups) if (g == group) known = true;
        if (!known) groups.push_back(group);
        MenuItem it{group, label, "", "", value, *value, false, 0, 0, 0, false};
        it.names = names;  it.n_names = n;  it.restarts = false;
        items.push_back(it);
    }
    bool selected_restarts() { return selected().restarts; }
    std::vector<int> lines() const {''')
rep('''        const double before = *it.value;
        if (it.is_switch) *it.value = dir > 0 ? 1 : 0;''', '''        const double before = *it.value;
        if (it.n_names > 0) { *it.value = (double)(((int)std::lround(*it.value) + dir + it.n_names) % it.n_names);  return true; }
        if (it.is_switch) *it.value = dir > 0 ? 1 : 0;''')
rep('''    bool reset() { MenuItem& it = selected();  const double before = *it.value;''', '''    bool reset() { MenuItem& it = selected();  if (it.n_names > 0) { *it.value = it.file_value;  return true; }  const double before = *it.value;''')
rep('''            if (it.is_switch) std::printf("# %s %s = %s\\n", it.group, it.label, *it.value > 0.5 ? "ON" : "OFF");''', '''            if (it.n_names > 0) std::printf("# %s %s = %s\\n", it.group, it.label, it.names[(int)std::lround(*it.value) % it.n_names]);
            else if (it.is_switch) std::printf("# %s %s = %s\\n", it.group, it.label, *it.value > 0.5 ? "ON" : "OFF");''')
rep('''            if (it.is_switch) std::snprintf(value, sizeof value, "%s", *it.value > 0.5 ? "ON" : "OFF");''', '''            if (it.n_names > 0) std::snprintf(value, sizeof value, "%s", it.names[(int)std::lround(*it.value) % it.n_names]);
            else if (it.is_switch) std::snprintf(value, sizeof value, "%s", *it.value > 0.5 ? "ON" : "OFF");''')
rep('#include <cctype>', '#include <cctype>\n#include <cmath>')
for old, new in edits:
    n = s.count(old)
    if n != 1:
        print("STOP: menu.h text found %d times (need exactly 1), nothing changed:\n%s" % (n, old[:90])); sys.exit(1)
for old, new in edits: s = s.replace(old, new)
open(p + ".bak_piece25", "w").write(open(p).read())
open(p, "w").write(s)
print("menu.h: done: %d edits applied" % len(edits))
