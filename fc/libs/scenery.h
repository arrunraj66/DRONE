// scenery.h: real streets and buildings around a place (piece L2), read from config/scenery.txt, which tools/fetch_osm.py makes from
// OpenStreetMap data (© OpenStreetMap contributors, ODbL). One thing per line, metres north and east of the drone's start; '#' is a comment:
//   road   width   n e n e ...        a street (a line with a width)
//   water  n e n e n e ...            an area of water
//   green  n e n e n e ...            a park, field or wood
//   house  height  n e n e n e ...    a building: its outline and height
//   tree   n e height                 one tree
// Buildings and trees are also made SOLID for the simulator: add_solids() puts small hidden boxes into World::solid. No screen code here.
#pragma once
#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include "world.h"

struct Pt { double n, e; };
struct Area { double size = 0;  std::vector<Pt> p; };              // size: width of a road, height of a house
struct Scenery {
    std::vector<Area> roads, water, green, houses;
    std::vector<Cyl> trees;
    std::string error;
    bool empty() const { return roads.empty() && water.empty() && green.empty() && houses.empty() && trees.empty(); }

    static Scenery parse(const std::string& text) {
        Scenery s;
        std::istringstream in(text);
        std::string line;
        for (int no = 1; std::getline(in, line); ++no) {
            const size_t hash = line.find('#');
            if (hash != std::string::npos) line.resize(hash);
            std::istringstream ls(line);
            std::string word;
            if (!(ls >> word)) continue;
            std::vector<double> v;
            for (double x; ls >> x;) v.push_back(x);
            auto points = [&](size_t from) { Area a;  for (size_t i = from; i + 1 < v.size(); i += 2) a.p.push_back({v[i], v[i + 1]});  return a; };
            bool ok = ls.eof();
            if (word == "road" && v.size() >= 5 && v.size() % 2 == 1) { Area a = points(1);  a.size = v[0];  s.roads.push_back(a); }
            else if (word == "house" && v.size() >= 7 && v.size() % 2 == 1 && v[0] > 0) { Area a = points(1);  a.size = v[0];  s.houses.push_back(a); }
            else if ((word == "water" || word == "green") && v.size() >= 6 && v.size() % 2 == 0) (word == "water" ? s.water : s.green).push_back(points(0));
            else if (word == "tree" && v.size() == 3 && v[2] > 0) { Cyl c{v[0], v[1], 0.2, v[2]};  c.tree = true;  s.trees.push_back(c); }
            else ok = false;
            if (!ok) { s = Scenery();  s.error = "scenery line " + std::to_string(no) + " is not understood (\"" + word + "\")";  return s; }
        }
        return s;
    }
    static Scenery load(const std::string& path) {               // no file: an empty scenery, no error
        std::ifstream f(path);
        if (!f) return Scenery();
        std::stringstream ss;  ss << f.rdbuf();
        return parse(ss.str());
    }
};

// the east intervals of a polygon along the line "north = n" (inside between the 1st and 2nd crossing, the 3rd and 4th, ...)
inline std::vector<double> crossings(const std::vector<Pt>& p, double n) {
    std::vector<double> x;
    for (size_t i = 0, j = p.size() - 1; i < p.size(); j = i++)
        if ((p[i].n > n) != (p[j].n > n)) x.push_back(p[j].e + (p[i].e - p[j].e) * (n - p[j].n) / (p[i].n - p[j].n));
    std::sort(x.begin(), x.end());
    return x;
}

// Buildings become strips of boxes `step` metres wide that follow the outline; trees become trunks. Returns how many boxes were added.
inline int add_solids(const Scenery& s, World& w, double step = 1.5) {
    int added = 0;
    for (const Area& h : s.houses) {
        double lo = 1e18, hi = -1e18;
        for (const Pt& p : h.p) { lo = std::min(lo, p.n);  hi = std::max(hi, p.n); }
        const int strips = std::max(1, (int)std::ceil((hi - lo) / step));
        const double width = (hi - lo) / strips;
        for (int k = 0; k < strips; ++k) {
            const std::vector<double> x = crossings(h.p, lo + (k + 0.5) * width);
            for (size_t i = 0; i + 1 < x.size(); i += 2) {
                Box b{lo + k * width, lo + (k + 1) * width, x[i], x[i + 1], h.size};  b.hidden = true;
                w.solid.boxes.push_back(b);  ++added;
            }
        }
    }
    for (Cyl c : s.trees) { c.hidden = true;  w.solid.cyls.push_back(c); }
    return added;
}
