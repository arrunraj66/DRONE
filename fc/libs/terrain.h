// terrain.h: a grid of ground heights (piece M6c). Read from an "ASCII grid" text file (what gdal_translate -of AAIGrid writes):
//     ncols 133 / nrows 133 / xllcorner 8.52 / yllcorner 47.38 / cellsize 0.000277778 / NODATA_value -9999, then one line per row, NORTH row first.
// height(lat, lon) gives metres above sea level, smoothly between the grid points. Ground-station code only; no screen, testable.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

namespace terrain {

struct Grid {
    int ncols = 0, nrows = 0;
    double west = 0, south = 0, cell = 0;          // degrees: the grid's west edge, south edge, and the size of one square
    double nodata = -9999;
    std::vector<float> z;                          // nrows * ncols, row 0 = the northern row
    bool ok() const { return ncols > 1 && nrows > 1 && cell > 0 && z.size() == (size_t)ncols * nrows; }
    double north() const { return south + nrows * cell; }
    double east() const { return west + ncols * cell; }
    bool inside(double lat, double lon) const { return ok() && lat >= south && lat <= north() && lon >= west && lon <= east(); }
    float at(int col, int row) const { return z[(size_t)row * ncols + col]; }

    // metres above sea level at a place; have = false outside the grid or next to a "no data" point
    double height(double lat, double lon, bool& have) const {
        have = false;
        if (!inside(lat, lon)) return 0;
        const double u = std::min(std::max((lon - west) / cell - 0.5, 0.0), ncols - 1.0);      // point centres lie half a square in
        const double v = std::min(std::max((north() - lat) / cell - 0.5, 0.0), nrows - 1.0);
        const int c0 = std::min((int)u, ncols - 2), r0 = std::min((int)v, nrows - 2);
        const double fu = u - c0, fv = v - r0;
        const float a = at(c0, r0), b = at(c0 + 1, r0), c = at(c0, r0 + 1), d = at(c0 + 1, r0 + 1);
        auto bad = [&](float q, double weight) { return weight > 0 && q <= (float)nodata + 0.5f; };      // a neighbour only counts if it has a say
        if (bad(a, (1 - fu) * (1 - fv)) || bad(b, fu * (1 - fv)) || bad(c, (1 - fu) * fv) || bad(d, fu * fv)) return 0;
        have = true;
        return (a * (1 - fu) + b * fu) * (1 - fv) + (c * (1 - fu) + d * fu) * fv;
    }
};

// text -> grid. On a problem the grid stays empty (ok() false) and err says why.
inline Grid parse(const std::string& text, std::string& err) {
    Grid g;  err.clear();
    std::istringstream in(text);
    double xll = 0, yll = 0, dx = 0, dy = 0;  bool cx = false, cy = false, has_x = false, has_y = false;
    std::string key;
    std::streampos before;
    for (int n = 0; n < 8; ++n) {                                          // the header: up to 8 "name value" lines
        before = in.tellg();
        double val;
        if (!(in >> key)) break;
        std::string k;  for (char ch : key) k += (char)std::tolower((unsigned char)ch);
        if (k == "ncols" || k == "nrows" || k == "xllcorner" || k == "yllcorner" || k == "xllcenter" || k == "yllcenter" || k == "cellsize" || k == "dx" || k == "dy" || k == "nodata_value") {
            if (!(in >> val)) { err = "header value missing after " + key;  return Grid(); }
            if (k == "ncols") g.ncols = (int)val;  else if (k == "nrows") g.nrows = (int)val;
            else if (k == "xllcorner") { xll = val;  has_x = true; }  else if (k == "xllcenter") { xll = val;  cx = true;  has_x = true; }
            else if (k == "yllcorner") { yll = val;  has_y = true; }  else if (k == "yllcenter") { yll = val;  cy = true;  has_y = true; }
            else if (k == "cellsize") dx = dy = val;  else if (k == "dx") dx = val;  else if (k == "dy") dy = val;
            else g.nodata = val;
        } else { in.clear();  in.seekg(before);  break; }                 // first row of numbers: the header is over
    }
    if (g.ncols < 2 || g.nrows < 2 || !has_x || !has_y || dx <= 0) { err = "not an ASCII grid (header needs ncols, nrows, xllcorner, yllcorner, cellsize)";  return Grid(); }
    if (dy > 0 && std::fabs(dy - dx) > dx * 1e-6) { err = "grid squares are not square (dx differs from dy)";  return Grid(); }
    if ((double)g.ncols * g.nrows > 4e6) { err = "grid is too big (over 4 million points): cut a smaller area";  return Grid(); }
    g.cell = dx;  g.west = cx ? xll - dx / 2 : xll;  g.south = cy ? yll - dx / 2 : yll;
    g.z.reserve((size_t)g.ncols * g.nrows);
    double v;
    while (in >> v) g.z.push_back((float)v);
    if (g.z.size() != (size_t)g.ncols * g.nrows) { err = "grid has " + std::to_string(g.z.size()) + " numbers, header says " + std::to_string((size_t)g.ncols * g.nrows);  return Grid(); }
    return g;
}

inline Grid load(const std::string& path, std::string& err) {
    std::ifstream f(path, std::ios::binary);
    if (!f) { err = "cannot open " + path;  return Grid(); }
    std::stringstream ss;  ss << f.rdbuf();
    return parse(ss.str(), err);
}

}  // namespace terrain
