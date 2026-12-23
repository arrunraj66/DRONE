// param_file.h: reading and writing .param files, and comparing one with the drone (piece M5). Ground-station side, no drone code.
// A line is  NAME,value   or   NAME value   or   NAME = value ;  # starts a comment. That covers the files Mission Planner and QGroundControl save
// (those have the names of ArduPilot's numbers, which ours mostly do not match: such lines show up as "not on this drone", never as an error).
#pragma once
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>
#include "param_info.h"

namespace parfile {

struct Item { std::string name;  double value = 0; };
struct Parsed { std::vector<Item> items;  int bad_lines = 0;  int repeated = 0; };

inline Parsed parse(const std::string& text) {
    Parsed r;  size_t pos = 0;
    while (pos <= text.size()) {
        size_t e = text.find('\n', pos);  if (e == std::string::npos) e = text.size();
        std::string line = text.substr(pos, e - pos);  pos = e + 1;
        const size_t h = line.find('#');  if (h != std::string::npos) line.resize(h);
        size_t a = 0;  while (a < line.size() && std::isspace((unsigned char)line[a])) ++a;
        if (a == line.size()) continue;
        size_t b = a;  while (b < line.size() && !std::isspace((unsigned char)line[b]) && line[b] != ',' && line[b] != '=') ++b;
        std::string name = line.substr(a, b - a);
        while (b < line.size() && (std::isspace((unsigned char)line[b]) || line[b] == ',' || line[b] == '=')) ++b;
        char* end = nullptr;  const double v = std::strtod(line.c_str() + b, &end);
        if (name.empty() || name.size() > 16 || end == line.c_str() + b || !std::isfinite(v)) { ++r.bad_lines;  continue; }
        for (char& c : name) c = (char)std::toupper((unsigned char)c);
        bool dup = false;
        for (Item& it : r.items) if (it.name == name) { it.value = v;  dup = true;  ++r.repeated; }
        if (!dup) r.items.push_back({name, v});
    }
    return r;
}

inline std::string write(const std::vector<Item>& items, const std::string& header) {
    std::string s = "# " + header + "\n";
    for (const Item& it : items) { char b[64];  std::snprintf(b, sizeof b, ",%.9g\n", it.value);  s += it.name + b; }
    return s;
}

enum class Status { Changed, Same, NotOnDrone, OutOfRange };
struct Change { std::string name;  double now = 0, file = 0;  Status status = Status::Same; };

// What would loading this file do? "now" holds the values the drone reported. Nothing is sent by this function.
inline std::vector<Change> compare(const std::vector<Item>& file, const std::vector<Item>& now) {
    std::vector<Change> out;
    for (const Item& f : file) {
        Change c;  c.name = f.name;  c.file = f.value;
        const Item* cur = nullptr;  for (const Item& n : now) if (n.name == f.name) cur = &n;
        const parinfo::Info* in = parinfo::find(f.name);
        if (!cur) c.status = Status::NotOnDrone;
        else {
            c.now = cur->value;
            if (in && (f.value < in->lo || f.value > in->hi)) c.status = Status::OutOfRange;
            else c.status = (float)f.value == (float)cur->value ? Status::Same : Status::Changed;
        }
        out.push_back(c);
    }
    return out;
}

inline int count(const std::vector<Change>& v, Status s) { int n = 0;  for (const Change& c : v) if (c.status == s) ++n;  return n; }

}  // namespace parfile
