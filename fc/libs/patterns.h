// patterns.h: ready-made flight patterns (survey grid, corridor, circle, structure scan). Plain logic, no window.
// All places are metres north / east of the start, like plan.h.
#pragma once
#include <algorithm>
#include <cmath>
#include <vector>
#include "plan.h"

namespace pattern {
using Points = std::vector<plan::Point>;
using List = std::vector<float>;
constexpr double PI = 3.14159265358979;

inline plan::Point at(double n, double e, double h) { plan::Point p;  p.n = (float)n;  p.e = (float)e;  p.h = (float)h;  return p; }

// Survey grid: parallel lines `spacing` apart across the area, flown back and forth. angle_deg: 0 = lines run north.
inline Points survey(const List& pn, const List& pe, double spacing, double angle_deg, double h) {
    Points out;  const size_t n = pn.size();
    if (n < 3 || pe.size() != n || spacing < 0.5) return out;
    const double c = std::cos(angle_deg * PI / 180), s = std::sin(angle_deg * PI / 180);
    std::vector<double> a(n), b(n);                                  // a: along the lines, b: across them
    for (size_t i = 0; i < n; ++i) { a[i] = pn[i] * c + pe[i] * s;  b[i] = -pn[i] * s + pe[i] * c; }
    const double lo = *std::min_element(b.begin(), b.end()), hi = *std::max_element(b.begin(), b.end());
    const int lines = std::max(1, (int)std::floor((hi - lo) / spacing));
    if (lines > 500) return out;
    const double first = lo + ((hi - lo) - (lines - 1) * spacing) / 2;       // centred in the area
    bool forward = true;
    for (int k = 0; k < lines; ++k) {
        const double y = first + k * spacing;
        std::vector<double> x;
        for (size_t i = 0, j = n - 1; i < n; j = i++)
            if ((b[i] > y) != (b[j] > y)) x.push_back(a[i] + (y - b[i]) * (a[j] - a[i]) / (b[j] - b[i]));
        std::sort(x.begin(), x.end());
        if (!forward) std::reverse(x.begin(), x.end());
        for (double v : x) out.push_back(at(v * c - y * s, v * s + y * c, h));
        if (!x.empty()) forward = !forward;
    }
    return out;
}

// Corridor scan: passes along a drawn line (a road, a river) covering `width` metres.
inline Points corridor(const List& ln, const List& le, double width, double spacing, double h) {
    Points out;  const int n = (int)ln.size();
    if (n < 2 || (int)le.size() != n || spacing < 0.5 || width < 0) return out;
    const int passes = std::min(50, (int)std::floor(width / spacing) + 1);
    auto normal = [&](int i, double& nn, double& ne) {              // unit vector to the right of leg i -> i+1
        const double dn = ln[i + 1] - ln[i], de = le[i + 1] - le[i], d = std::max(1e-6, std::hypot(dn, de));
        nn = -de / d;  ne = dn / d;
    };
    for (int p = 0; p < passes; ++p) {
        const double off = (p - (passes - 1) / 2.0) * spacing;
        for (int k = 0; k < n; ++k) {
            const int i = (p % 2 == 0) ? k : n - 1 - k;             // every second pass comes back
            double an, ae, bn, be;
            normal(std::max(0, i - 1), an, ae);  normal(std::min(n - 2, i), bn, be);
            const double m = std::max(0.25, (1 + an * bn + ae * be));   // mitre: keeps the distance round a corner
            out.push_back(at(ln[i] + off * (an + bn) / m, le[i] + off * (ae + be) / m, h));
        }
    }
    return out;
}

// Circle: `count` points round a centre, `turns` times. The first point is north of the centre, going clockwise.
inline Points circle(double cn, double ce, double radius, double h, int count, int turns = 1) {
    Points out;
    if (radius < 1 || count < 3 || turns < 1) return out;
    for (int i = 0; i <= count * turns; ++i) {
        const double a = 2 * PI * i / count;
        out.push_back(at(cn + radius * std::cos(a), ce + radius * std::sin(a), h));
    }
    return out;
}

// Structure scan: rings round a building at several heights. The building is the drawn shape; stand off `standoff` m from it.
inline Points structure(const List& pn, const List& pe, double standoff, double base_h, double top_h, int layers, int count) {
    Points out;  const size_t n = pn.size();
    if (n < 2 || pe.size() != n || layers < 1 || count < 3) return out;
    double cn = 0, ce = 0, r = 0;
    for (size_t i = 0; i < n; ++i) { cn += pn[i] / (double)n;  ce += pe[i] / (double)n; }
    for (size_t i = 0; i < n; ++i) r = std::max(r, std::hypot(pn[i] - cn, pe[i] - ce));
    for (int k = 0; k < layers; ++k) {
        const double h = layers == 1 ? base_h : base_h + (top_h - base_h) * k / (layers - 1);
        const Points ring = circle(cn, ce, r + standoff, h, count);
        out.insert(out.end(), ring.begin(), ring.end());
    }
    return out;
}
}  // namespace pattern
