// world.h: the place the simulated drone flies in (piece 48): buildings, trees, wind zones, no-fly zones, landing pads and the weather
// of the day. It is read from a small text file (config/world.cfg), or built in (World::demo()). The physical part (what can be hit, where the
// air moves) is handed to the simulator; the rest (pads, no-fly zones, time of day, fog, rain) is only for the pictures and the warnings.
//
// File format, one thing per line, numbers in metres (north, east) and in hours/fractions where said; '#' starts a comment:
//   building  north0 north1 east0 east1 height          a block standing on the ground
//   pillar    north east radius height                  an upright cylinder
//   tree      north east trunk_radius height            a trunk you can hit, drawn with a crown
//   wind      north east radius height  vn ve vd        a column of air moving at (vn, ve, vd) m/s (north, east, down)
//   nofly     north east radius                         a forbidden circle (a warning, not a wall)
//   pad       north east radius                         a landing pad
//   time      hour_of_day                               0..24 (13.5 = half past one in the afternoon)
//   fog       0..1                                      how thick the haze is
//   rain      0..1                                      how hard it rains (a picture only)
#pragma once
#include <cstdio>
#include <cstring>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>
#include "obstacles.h"

struct Circle { double n, e, r; };

struct World {
    Obstacles solid;                       // what the simulator needs
    std::vector<Circle> nofly, pads;       // what the viewer draws and warns about
    double time_h = 14.0;                  // hour of the day (the sun and the sky colour)
    double fog = 0.0, rain = 0.0;          // 0..1
    bool empty() const { return solid.boxes.empty() && solid.cyls.empty() && solid.zones.empty() && nofly.empty() && pads.empty(); }

    static World parse(const std::string& text) {
        World w;
        std::istringstream in(text);
        std::string line;
        int no = 0;
        while (std::getline(in, line)) {
            ++no;
            const size_t hash = line.find('#');
            if (hash != std::string::npos) line.resize(hash);
            std::istringstream ls(line);
            std::string word;
            if (!(ls >> word)) continue;
            double v[8] = {};
            int n = 0;
            while (n < 8 && (ls >> v[n])) ++n;
            std::string junk;
            auto fail = [&](const char* what) {
                throw std::runtime_error("world file line " + std::to_string(no) + ": " + what + " (\"" + word + "\")");
            };
            auto need = [&](int k) { if (n != k) fail(("expected " + std::to_string(k) + " numbers").c_str()); };
            if (word == "building") {
                need(5);
                if (v[1] <= v[0] || v[3] <= v[2] || v[4] <= 0) fail("a building needs north1 > north0, east1 > east0 and a height above 0");
                w.solid.boxes.push_back({v[0], v[1], v[2], v[3], v[4]});
            } else if (word == "pillar" || word == "tree") {
                need(4);
                if (v[2] <= 0 || v[3] <= 0) fail("radius and height must be above 0");
                Cyl c{v[0], v[1], v[2], v[3]};  c.tree = word == "tree";
                w.solid.cyls.push_back(c);
            } else if (word == "wind") {
                need(7);
                if (v[2] <= 0 || v[3] <= 0) fail("radius and height must be above 0");
                w.solid.zones.push_back({v[0], v[1], v[2], v[3], Vec3{v[4], v[5], v[6]}});
            } else if (word == "nofly" || word == "pad") {
                need(3);
                if (v[2] <= 0) fail("the radius must be above 0");
                (word == "nofly" ? w.nofly : w.pads).push_back({v[0], v[1], v[2]});
            } else if (word == "time") {
                need(1);
                if (v[0] < 0 || v[0] > 24) fail("the hour must be between 0 and 24");
                w.time_h = v[0];
            } else if (word == "fog" || word == "rain") {
                need(1);
                if (v[0] < 0 || v[0] > 1) fail("the value must be between 0 and 1");
                (word == "fog" ? w.fog : w.rain) = v[0];
            } else {
                fail("unknown word");
            }
        }
        return w;
    }

    static World load(const std::string& path) {
        std::ifstream f(path);
        if (!f) throw std::runtime_error("cannot open the world file " + path);
        std::stringstream ss;  ss << f.rdbuf();
        return parse(ss.str());
    }

    // A small town to fly around: a street of blocks to the north, a few trees, a tower, a landing pad east of the start, a wind column and a no-fly circle.
    static World demo() {
        return parse(
            "# demo world: the drone starts at (0, 0), facing north\n"
            "building  12 22  -14 -6   9\n"
            "building  12 20    6 16  14\n"
            "building  30 44  -12  4  22\n"
            "building  30 38   10 18   7\n"
            "building  -30 -18  14 26  11\n"
            "pillar    22 0 0.5 6\n"
            "tree      -8  10 0.35 5\n"
            "tree      -14  6 0.35 6\n"
            "tree       6 -12 0.35 4.5\n"
            "tree      -4 -18 0.35 5.5\n"
            "tree     -20 -10 0.35 6.5\n"
            "pad        0  12 1.5\n"
            "pad       50   0 2.0\n"
            "wind      20 -26 5 12   0 6 0\n"
            "nofly     -35 -30 8\n"
            "time      15.5\n"
            "fog       0.15\n"
            "rain      0\n");
    }
};
