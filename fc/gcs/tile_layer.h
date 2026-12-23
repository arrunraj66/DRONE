// tile_layer.h: real map pictures behind the plan on the PLAN map (piece M6b). Tiles are read from a folder, never from the internet:
//     maps/<set>/<zoom>/<x>/<y>.png   (or .jpg)       <set> is any name; maps/<set>/attribution.txt (one line) is shown in the corner.
// Call toolbar() in the toolbar and draw() inside an ImPlot plot, before the world layer. Needs OpenGL for the pictures.
#pragma once
#include <GLFW/glfw3.h>
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <string>
#include <unordered_map>
#include <vector>
#include "gui.h"
#include "plots.h"
#include "tilemath.h"
#include "tileimg.h"

namespace tileui {

struct Entry { unsigned tex = 0;  bool missing = false;  uint64_t used = 0; };

struct Layer {
    std::string root = "maps", set, attribution, msg;
    std::vector<std::string> sets;
    bool show = true, scanned = false;
    float opacity = 1.0f;
    int min_z = 0, max_z = 0, last_z = -1, drawn = 0, borrowed = 0, missing = 0, budget = 0;
    uint64_t frame = 0;
    std::unordered_map<uint64_t, Entry> cache;
};

inline void forget(Layer& L) {                                    // give every picture back to the graphics card
    for (auto& kv : L.cache) if (kv.second.tex) { const GLuint t = kv.second.tex;  glDeleteTextures(1, &t); }
    L.cache.clear();
}

inline bool all_digits(const std::string& s) { return !s.empty() && std::all_of(s.begin(), s.end(), [](unsigned char c) { return c >= '0' && c <= '9'; }); }

// which zoom folders a set holds, and its attribution line
inline void select_set(Layer& L, const std::string& name) {
    forget(L);  L.set = name;  L.min_z = 99;  L.max_z = -1;  L.attribution.clear();  L.msg.clear();
    std::error_code ec;
    for (std::filesystem::directory_iterator it(L.root + "/" + name, ec), end; !ec && it != end; it.increment(ec)) {
        const std::string d = it->path().filename().string();
        if (it->is_directory(ec) && all_digits(d) && d.size() <= 2) { const int z = std::atoi(d.c_str());  L.min_z = std::min(L.min_z, z);  L.max_z = std::max(L.max_z, z); }
    }
    if (L.max_z < 0) { L.min_z = L.max_z = 0;  L.msg = "no zoom folders in " + L.root + "/" + name;  return; }
    std::ifstream f(L.root + "/" + name + "/attribution.txt");
    std::getline(f, L.attribution);
    if (L.attribution.size() > 200) L.attribution.resize(200);
    char b[120];  std::snprintf(b, sizeof b, "%s: zoom %d to %d", name.c_str(), L.min_z, L.max_z);  L.msg = b;
}

inline void scan(Layer& L) {
    L.scanned = true;  L.sets.clear();
    std::error_code ec;
    for (std::filesystem::directory_iterator it(L.root, ec), end; !ec && it != end; it.increment(ec)) {
        if (!it->is_directory(ec)) continue;
        bool has = false;
        for (std::filesystem::directory_iterator z(it->path(), ec), e2; !ec && z != e2; z.increment(ec)) if (z->is_directory(ec) && all_digits(z->path().filename().string())) { has = true;  break; }
        if (has) L.sets.push_back(it->path().filename().string());
    }
    std::sort(L.sets.begin(), L.sets.end());
    const bool keep = std::find(L.sets.begin(), L.sets.end(), L.set) != L.sets.end();
    if (L.sets.empty()) { forget(L);  L.set.clear();  L.msg = "no tiles found in " + L.root + "/ (see tools/mktesttiles.py)"; }
    else if (!keep) select_set(L, L.sets[0]);
    else select_set(L, L.set);                                   // read the folder again (rescan)
}

inline unsigned upload(const tiles::Image& im) {
    GLuint t = 0;  glGenTextures(1, &t);  glBindTexture(GL_TEXTURE_2D, t);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, im.w, im.h, 0, GL_RGBA, GL_UNSIGNED_BYTE, im.rgba.data());
    return t;
}

struct Got { unsigned tex = 0;  bool pending = false; };

// the picture of one tile: from memory, or (a few per frame) from the disk
inline Got texture(Layer& L, const tiles::TileId& t) {
    const uint64_t key = tiles::key_of(t);
    auto it = L.cache.find(key);
    if (it != L.cache.end()) { it->second.used = L.frame;  return {it->second.tex, false}; }
    if (L.budget <= 0) return {0, true};
    --L.budget;
    Entry e;  e.used = L.frame;
    for (const char* ext : {".png", ".jpg", ".jpeg"}) {
        const std::string p = tiles::tile_path(L.root, L.set, t, ext);
        std::error_code ec;
        if (!std::filesystem::exists(p, ec)) continue;
        tiles::Image im;
        if (tiles::decode_file(p, im)) e.tex = upload(im);
        break;
    }
    e.missing = e.tex == 0;
    L.cache[key] = e;
    return {e.tex, false};
}

inline void trim(Layer& L) {                                      // keep about 300 pictures; drop the ones not used for longest
    if (L.cache.size() <= 400) return;
    std::vector<std::pair<uint64_t, uint64_t>> age;
    for (const auto& kv : L.cache) age.push_back({kv.second.used, kv.first});
    std::sort(age.begin(), age.end());
    for (size_t i = 0; i + 300 < age.size(); ++i) {
        Entry& e = L.cache[age[i].second];
        if (e.tex) { const GLuint t = e.tex;  glDeleteTextures(1, &t); }
        L.cache.erase(age[i].second);
    }
}

inline void toolbar(Layer& L) {
    if (!L.scanned) scan(L);
    ImGui::Checkbox("tiles", &L.show);
    if (L.sets.empty()) { ImGui::SameLine();  ImGui::TextDisabled("(no map folder)");  if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", L.msg.c_str());  return; }
    ImGui::SameLine();  ImGui::SetNextItemWidth(130);
    if (ImGui::BeginCombo("##tileset", L.set.c_str())) {
        for (const std::string& s : L.sets) if (ImGui::Selectable(s.c_str(), s == L.set)) select_set(L, s);
        ImGui::EndCombo();
    }
    ImGui::SameLine();  ImGui::SetNextItemWidth(70);  ImGui::SliderFloat("##tileop", &L.opacity, 0.2f, 1.0f, "%.1f");
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("how strong the map picture is");
    ImGui::SameLine();  if (ImGui::SmallButton("rescan")) scan(L);
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("look in %s/ again.  %s\nzoom %d now; %d tiles drawn, %d borrowed from a lower zoom, %d missing", L.root.c_str(), L.msg.c_str(), L.last_z, L.drawn, L.borrowed, L.missing);
}

// inside a plot whose x is metres east and y metres north of the origin (the drone's home)
inline void draw(Layer& L, const geo::Origin& o) {
    ++L.frame;  L.budget = 6;  L.drawn = L.borrowed = L.missing = 0;
    if (!L.show || L.set.empty()) return;
    const ImPlotRect lim = ImPlot::GetPlotLimits();
    const ImVec2 a = ImPlot::PlotToPixels(0, 0), b = ImPlot::PlotToPixels(1, 0);
    const double mpp = 1.0 / std::max(1e-3f, std::fabs(b.x - a.x));
    double lat0, lon0, lat1, lon1, alt;
    geo::from_local({lim.Y.Min, lim.X.Min, 0}, o, lat0, lon0, alt);
    geo::from_local({lim.Y.Max, lim.X.Max, 0}, o, lat1, lon1, alt);
    int z = tiles::pick_zoom(mpp, o.lat_deg, L.min_z, L.max_z);
    std::vector<tiles::TileId> want;
    for (;; --z) { want = tiles::cover(lat0, lon0, lat1, lon1, z, 80);  if (!want.empty() || z <= L.min_z) break; }
    L.last_z = z;
    ImDrawList* dl = ImPlot::GetPlotDrawList();
    ImPlot::PushPlotClipRect();
    const ImU32 tint = IM_COL32(255, 255, 255, (int)(255 * L.opacity));
    for (const tiles::TileId& t : want) {
        bool done = false;
        for (int k = 0; k <= 4 && t.z - k >= 0 && !done; ++k) {                  // the sharp tile, else a piece of a bigger one
            const Got g = texture(L, tiles::ancestor(t, k));
            if (!g.tex) continue;
            const tiles::Piece pc = tiles::piece_of(t, k);
            const tiles::LocalRect r = tiles::local_rect(t, o);
            const ImVec2 p0 = ImPlot::PlotToPixels(r.e_left, r.n_top), p1 = ImPlot::PlotToPixels(r.e_right, r.n_bottom);
            dl->AddImage(ImTextureRef((ImTextureID)(uintptr_t)g.tex), p0, ImVec2(p1.x + 0.5f, p1.y + 0.5f), ImVec2(pc.u0, pc.v0), ImVec2(pc.u0 + pc.size, pc.v0 + pc.size), tint);
            ++(k == 0 ? L.drawn : L.borrowed);  done = true;
        }
        if (!done) ++L.missing;
    }
    if (!L.attribution.empty()) {                                                  // the picture's owner must be named
        const ImVec2 pp = ImPlot::GetPlotPos(), ps = ImPlot::GetPlotSize(), ts = ImGui::CalcTextSize(L.attribution.c_str());
        const ImVec2 p(pp.x + 6, pp.y + ps.y - ts.y - 8);
        dl->AddRectFilled(ImVec2(p.x - 4, p.y - 2), ImVec2(p.x + ts.x + 4, p.y + ts.y + 2), IM_COL32(0, 0, 0, 150));
        dl->AddText(p, IM_COL32(230, 235, 240, 255), L.attribution.c_str());
    }
    ImPlot::PopPlotClipRect();
    trim(L);
}

}  // namespace tileui
