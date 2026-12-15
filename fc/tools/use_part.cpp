// use_part: copies a part from the library (config/parts/...) into your two config files.
// The part's [vehicle] numbers replace the same keys in vehicle.cfg, its [sim] numbers replace the same keys in sim_sensors.cfg.
// Keys the file does not have yet are added at the end. Everything else in your files stays exactly as it is.
// After that the numbers are YOURS: edit them in the two files as before.
// Usage: use_part <part.cfg> [--dry-run] [--vehicle path] [--sim path]       |       use_part --list [library folder]
#include <cstdio>
#include <algorithm>
#include <cctype>
#include <filesystem>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

namespace fs = std::filesystem;
static std::string trim(const std::string& s) {
    auto a = s.find_first_not_of(" \t\r"), b = s.find_last_not_of(" \t\r");
    return a == std::string::npos ? "" : s.substr(a, b - a + 1);
}
static std::vector<std::string> read_lines(const std::string& path) {
    std::ifstream f(path);  std::vector<std::string> v;  std::string l;
    while (std::getline(f, l)) v.push_back(l);
    return v;
}
static void write_lines(const std::string& path, const std::vector<std::string>& v) {
    std::ofstream f(path);  for (const auto& l : v) f << l << "\n";
}
struct Item { std::string key, value, comment; };
struct Part { std::string name, kind, source; std::vector<Item> vehicle, sim; };

static bool parse_part(const std::string& path, Part& p, std::string& error) {
    std::ifstream f(path);
    if (!f) { error = "cannot open " + path; return false; }
    std::string line, section;
    while (std::getline(f, line)) {
        std::string t = trim(line);
        if (t.empty()) continue;
        if (t[0] == '#') {
            std::string body = trim(t.substr(1));
            if (body.rfind("part:", 0) == 0) p.name = trim(body.substr(5));
            else if (body.rfind("kind:", 0) == 0) p.kind = trim(body.substr(5));
            else if (body.rfind("source:", 0) == 0) p.source = trim(body.substr(7));
            continue;
        }
        if (t[0] == '[') {
            section = t;
            if (section != "[vehicle]" && section != "[sim]") { error = "unknown section " + section + " (use [vehicle] or [sim])"; return false; }
            continue;
        }
        auto eq = t.find('=');
        if (eq == std::string::npos) { error = "line is not 'key = value': " + t; return false; }
        if (section.empty()) { error = "a value comes before any [vehicle] or [sim] section: " + t; return false; }
        Item it;  it.key = trim(t.substr(0, eq));
        std::string rest = t.substr(eq + 1);
        auto hash = rest.find('#');
        if (hash != std::string::npos) { it.comment = trim(rest.substr(hash + 1));  rest = rest.substr(0, hash); }
        it.value = trim(rest);
        if (it.value.empty()) { error = "empty value for " + it.key; return false; }
        (section == "[vehicle]" ? p.vehicle : p.sim).push_back(it);
    }
    if (p.kind.empty()) { error = "the part file has no '# kind:' line"; return false; }
    for (const auto* list : {&p.vehicle, &p.sim})
        for (const auto& it : *list)
            if (it.key.rfind(p.kind + ".", 0) != 0) { error = "key '" + it.key + "' does not start with '" + p.kind + ".': a part may only touch its own kind of numbers"; return false; }
    if (p.vehicle.empty() && p.sim.empty()) { error = "the part has no numbers"; return false; }
    return true;
}

// Returns the new lines; fills `report` with one line per key. changed = number of keys that changed or were added.
static std::vector<std::string> merge(const std::vector<std::string>& lines, const std::vector<Item>& items, const std::string& part_name,
                                      std::vector<std::string>& report, int& changed) {
    std::vector<std::string> out = lines;
    std::map<std::string, bool> done;
    for (auto& l : out) {
        std::string t = trim(l);
        if (t.empty() || t[0] == '#') continue;
        auto eq = t.find('=');
        if (eq == std::string::npos) continue;
        const std::string key = trim(t.substr(0, eq));
        for (const auto& it : items) if (it.key == key && !done[key]) {
            std::string rest = t.substr(eq + 1);  auto h = rest.find('#');
            const std::string old = trim(h == std::string::npos ? rest : rest.substr(0, h));
            done[key] = true;
            if (old == it.value) { report.push_back("  same     " + key + " = " + it.value); }
            else {
                ++changed;
                report.push_back("  changed  " + key + ": " + old + "  ->  " + it.value);
                l = l.substr(0, l.find('=') + 1) + " " + it.value + (it.comment.empty() ? "" : "   # " + it.comment);    // keep the key and its alignment as they were
            }
        }
    }
    bool header = false;
    for (const auto& it : items) if (!done[it.key]) {
        if (!header) { out.push_back("");  out.push_back("# from part " + part_name);  header = true; }
        char pad[64];  std::snprintf(pad, sizeof pad, "%-24s", it.key.c_str());
        out.push_back(std::string(pad) + "= " + it.value + (it.comment.empty() ? "" : "   # " + it.comment));
        report.push_back("  added    " + it.key + " = " + it.value);  ++changed;
    }
    return out;
}

int main(int argc, char** argv) {
    std::string part_path, vehicle = "config/vehicle.cfg", sim = "config/sim_sensors.cfg", library = "config/parts";
    bool dry = false, list = false;
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--dry-run") dry = true;
        else if (a == "--list") { list = true;  if (i + 1 < argc && argv[i + 1][0] != '-') library = argv[++i]; }
        else if (a == "--vehicle" && i + 1 < argc) vehicle = argv[++i];
        else if (a == "--sim" && i + 1 < argc) sim = argv[++i];
        else if (part_path.empty()) part_path = a;
        else { std::printf("unexpected argument: %s\n", a.c_str()); return 2; }
    }
    if (list) {
        std::vector<std::string> files;
        std::error_code ec;
        for (auto& e : fs::recursive_directory_iterator(library, ec)) if (e.is_regular_file() && e.path().extension() == ".cfg") files.push_back(e.path().string());
        std::sort(files.begin(), files.end());
        for (const auto& f : files) { Part p;  std::string err;  if (parse_part(f, p, err)) std::printf("%-6s %-44s %s\n", p.kind.c_str(), p.name.c_str(), f.c_str()); else std::printf("BAD    %s: %s\n", f.c_str(), err.c_str()); }
        std::printf("%zu part(s) in %s\n", files.size(), library.c_str());
        return 0;
    }
    if (part_path.empty()) { std::puts("usage: use_part <part.cfg> [--dry-run] [--vehicle path] [--sim path]   |   use_part --list [folder]"); return 2; }
    Part p;  std::string err;
    if (!parse_part(part_path, p, err)) { std::printf("ERROR   %s: %s\nNothing was changed.\n", part_path.c_str(), err.c_str()); return 1; }
    std::printf("part: %s   (kind %s)\nsource: %s\n", p.name.c_str(), p.kind.c_str(), p.source.c_str());
    int total = 0;
    struct Job { const std::string* path; const std::vector<Item>* items; const char* label; };
    std::vector<std::pair<std::string, std::vector<std::string>>> results;
    for (const Job& j : {Job{&vehicle, &p.vehicle, "vehicle"}, Job{&sim, &p.sim, "sim"}}) {
        if (j.items->empty()) continue;
        if (!fs::exists(*j.path)) { std::printf("ERROR   cannot find %s\nNothing was changed.\n", j.path->c_str()); return 1; }
        std::vector<std::string> report;  int changed = 0;
        auto out = merge(read_lines(*j.path), *j.items, p.name, report, changed);
        std::printf("%s (%s):\n", j.path->c_str(), j.label);
        for (const auto& r : report) std::printf("%s\n", r.c_str());
        total += changed;
        if (changed) results.push_back({*j.path, out});
    }
    if (dry) { std::printf("dry run: %d change(s) would be made, nothing was written\n", total); return 0; }
    for (auto& r : results) { fs::copy_file(r.first, r.first + ".bak", fs::copy_options::overwrite_existing);  write_lines(r.first, r.second); }
    std::printf("%d change(s) made%s\n", total, results.empty() ? "" : " (the old files were saved as .bak next to them)");
    return 0;
}
