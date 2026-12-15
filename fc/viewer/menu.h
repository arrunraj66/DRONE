// menu.h: a small on-screen menu for the flight viewer: pick a sensor, pick a line, change the number, see the picture change.
// The numbers are changed IN MEMORY only; Enter prints them in the config files' own words so you can paste what you like.
// Text is drawn with a tiny built-in 5x7 pixel font (capital letters, digits and a few signs), so no font file is needed.
#pragma once
#include <GLFW/glfw3.h>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

struct Glyph { char c; const char* row[7]; };
static const Glyph FONT[] = {
    {'0', {".###.", "#...#", "#..##", "#.#.#", "##..#", "#...#", ".###."}}, {'1', {"..#..", ".##..", "..#..", "..#..", "..#..", "..#..", ".###."}},
    {'2', {".###.", "#...#", "....#", "...#.", "..#..", ".#...", "#####"}}, {'3', {".###.", "#...#", "....#", "..##.", "....#", "#...#", ".###."}},
    {'4', {"...#.", "..##.", ".#.#.", "#..#.", "#####", "...#.", "...#."}}, {'5', {"#####", "#....", "####.", "....#", "....#", "#...#", ".###."}},
    {'6', {"..##.", ".#...", "#....", "####.", "#...#", "#...#", ".###."}}, {'7', {"#####", "....#", "...#.", "..#..", ".#...", ".#...", ".#..."}},
    {'8', {".###.", "#...#", "#...#", ".###.", "#...#", "#...#", ".###."}}, {'9', {".###.", "#...#", "#...#", ".####", "....#", "...#.", ".##.."}},
    {'A', {".###.", "#...#", "#...#", "#####", "#...#", "#...#", "#...#"}}, {'B', {"####.", "#...#", "#...#", "####.", "#...#", "#...#", "####."}},
    {'C', {".###.", "#...#", "#....", "#....", "#....", "#...#", ".###."}}, {'D', {"####.", "#...#", "#...#", "#...#", "#...#", "#...#", "####."}},
    {'E', {"#####", "#....", "#....", "####.", "#....", "#....", "#####"}}, {'F', {"#####", "#....", "#....", "####.", "#....", "#....", "#...."}},
    {'G', {".###.", "#...#", "#....", "#.###", "#...#", "#...#", ".###."}}, {'H', {"#...#", "#...#", "#...#", "#####", "#...#", "#...#", "#...#"}},
    {'I', {".###.", "..#..", "..#..", "..#..", "..#..", "..#..", ".###."}}, {'J', {"..###", "...#.", "...#.", "...#.", "...#.", "#..#.", ".##.."}},
    {'K', {"#...#", "#..#.", "#.#..", "##...", "#.#..", "#..#.", "#...#"}}, {'L', {"#....", "#....", "#....", "#....", "#....", "#....", "#####"}},
    {'M', {"#...#", "##.##", "#.#.#", "#.#.#", "#...#", "#...#", "#...#"}}, {'N', {"#...#", "##..#", "#.#.#", "#..##", "#...#", "#...#", "#...#"}},
    {'O', {".###.", "#...#", "#...#", "#...#", "#...#", "#...#", ".###."}}, {'P', {"####.", "#...#", "#...#", "####.", "#....", "#....", "#...."}},
    {'Q', {".###.", "#...#", "#...#", "#...#", "#.#.#", "#..#.", ".##.#"}}, {'R', {"####.", "#...#", "#...#", "####.", "#.#..", "#..#.", "#...#"}},
    {'S', {".####", "#....", "#....", ".###.", "....#", "....#", "####."}}, {'T', {"#####", "..#..", "..#..", "..#..", "..#..", "..#..", "..#.."}},
    {'U', {"#...#", "#...#", "#...#", "#...#", "#...#", "#...#", ".###."}}, {'V', {"#...#", "#...#", "#...#", "#...#", "#...#", ".#.#.", "..#.."}},
    {'W', {"#...#", "#...#", "#...#", "#.#.#", "#.#.#", "##.##", "#...#"}}, {'X', {"#...#", "#...#", ".#.#.", "..#..", ".#.#.", "#...#", "#...#"}},
    {'Y', {"#...#", "#...#", ".#.#.", "..#..", "..#..", "..#..", "..#.."}}, {'Z', {"#####", "....#", "...#.", "..#..", ".#...", "#....", "#####"}},
    {'.', {".....", ".....", ".....", ".....", ".....", ".##..", ".##.."}}, {'-', {".....", ".....", ".....", "#####", ".....", ".....", "....."}},
    {'+', {".....", "..#..", "..#..", "#####", "..#..", "..#..", "....."}}, {':', {".....", ".##..", ".##..", ".....", ".##..", ".##..", "....."}},
    {'/', {"....#", "....#", "...#.", "..#..", ".#...", "#....", "#...."}}, {'%', {"##...", "##..#", "...#.", "..#..", ".#...", "#..##", "...##"}},
    {'(', {"...#.", "..#..", ".#...", ".#...", ".#...", "..#..", "...#."}}, {')', {".#...", "..#..", "...#.", "...#.", "...#.", "..#..", ".#..."}},
    {'<', {"...#.", "..#..", ".#...", "#....", ".#...", "..#..", "...#."}}, {'>', {".#...", "..#..", "...#.", "....#", "...#.", "..#..", ".#..."}},
    {'[', {".###.", ".#...", ".#...", ".#...", ".#...", ".#...", ".###."}}, {']', {".###.", "...#.", "...#.", "...#.", "...#.", "...#.", ".###."}},
    {'=', {".....", ".....", "#####", ".....", "#####", ".....", "....."}}, {',', {".....", ".....", ".....", ".....", ".##..", "..#..", ".#..."}},
    {'_', {".....", ".....", ".....", ".....", ".....", ".....", "#####"}},
};

// Draw one line of text with its top-left corner at (x, y_top) pixels (y counted from the BOTTOM of the window). Returns the width used.
inline float draw_text(float x, float y_top, const std::string& s, float px) {
    glBegin(GL_QUADS);
    float cx = x;
    for (char raw : s) {
        const char c = (char)std::toupper((unsigned char)raw);
        for (const Glyph& g : FONT) {
            if (g.c != c) continue;
            for (int r = 0; r < 7; ++r)
                for (int k = 0; k < 5; ++k)
                    if (g.row[r][k] == '#') {
                        const float qx = cx + k * px, qy = y_top - (r + 1) * px;
                        glVertex2f(qx, qy);  glVertex2f(qx + px, qy);  glVertex2f(qx + px, qy + px);  glVertex2f(qx, qy + px);
                    }
            break;
        }
        cx += 6 * px;
    }
    glEnd();
    return cx - x;
}

struct MenuItem {
    const char* group;        // which sensor this line belongs to
    const char* label;        // what the line is called on the screen
    const char* cfg_key;      // the config file's own name for it (printed by Enter); "" for a switch
    const char* unit;
    double* value;            // the number that is changed (lives in the run setup)
    double file_value;        // what the files said when the viewer started (Backspace goes back to it)
    bool additive;            // true: add or subtract `step`; false: multiply or divide by 1.5
    double step, floor_value, max_value;   // for multiplying: below floor_value the number becomes 0; max_value caps it
    bool is_switch;           // true: the line is OFF (0) or ON (1)
    const char* const* names = nullptr;   // for a choice line: the names of the choices (the number is 0, 1, 2 ...)
    int n_names = 0;
    bool restarts = true;     // false: changing the line does not restart the run (a look, not a number of the simulation)
};

struct Menu {
    std::vector<MenuItem> items;
    std::vector<std::string> groups;
    int group = 0, line = 0;
    bool visible = true;

    void add(const char* group, const char* label, const char* cfg_key, const char* unit, double* value, bool additive, double step, double floor_value, double max_value, bool is_switch = false) {
        bool known = false;  for (const auto& g : groups) if (g == group) known = true;
        if (!known) groups.push_back(group);
        items.push_back({group, label, cfg_key, unit, value, *value, additive, step, floor_value, max_value, is_switch});
    }
    // A line that picks one of several named choices (a look of the drone, for example). It does not restart the run.
    void add_choice(const char* group, const char* label, double* value, const char* const* names, int n) {
        bool known = false;  for (const auto& g : groups) if (g == group) known = true;
        if (!known) groups.push_back(group);
        MenuItem it{group, label, "", "", value, *value, false, 0, 0, 0, false};
        it.names = names;  it.n_names = n;  it.restarts = false;
        items.push_back(it);
    }
    bool selected_restarts() { return selected().restarts; }
    std::vector<int> lines() const {                    // indexes of the items of the selected sensor
        std::vector<int> r;
        for (int i = 0; i < (int)items.size(); ++i) if (groups[group] == items[i].group) r.push_back(i);
        return r;
    }
    void next_group() { group = (group + 1) % (int)groups.size();  line = 0; }
    void move(int d) { const int n = (int)lines().size();  line = ((line + d) % n + n) % n; }
    MenuItem& selected() { return items[lines()[line]]; }
    // dir = +1 or -1. Returns true when the number really changed (the run must be restarted).
    bool change(int dir) {
        MenuItem& it = selected();
        const double before = *it.value;
        if (it.n_names > 0) { *it.value = (double)(((int)std::lround(*it.value) + dir + it.n_names) % it.n_names);  return true; }
        if (it.is_switch) *it.value = dir > 0 ? 1 : 0;
        else if (it.additive) *it.value += dir * it.step;
        else if (dir > 0) *it.value = *it.value <= 0 ? it.floor_value : *it.value * 1.5;
        else { *it.value /= 1.5;  if (*it.value < it.floor_value) *it.value = 0; }
        if (!it.is_switch && it.max_value > 0 && *it.value > it.max_value) *it.value = it.max_value;
        if (!it.is_switch && it.additive && it.max_value > 0 && *it.value < -it.max_value) *it.value = -it.max_value;
        return *it.value != before;
    }
    bool reset() { MenuItem& it = selected();  if (it.n_names > 0) { *it.value = it.file_value;  return true; }  const double before = *it.value;  *it.value = it.file_value;  return *it.value != before; }
    void print_all() const {
        std::printf("# numbers from the viewer menu (sensor lines go into config/sim_sensors.cfg, vehicle lines into config/vehicle.cfg)\n");
        for (const auto& it : items) {
            if (it.n_names > 0) std::printf("# %s %s = %s\n", it.group, it.label, it.names[(int)std::lround(*it.value) % it.n_names]);
            else if (it.is_switch) std::printf("# %s %s = %s\n", it.group, it.label, *it.value > 0.5 ? "ON" : "OFF");
            else if (it.cfg_key[0] == 0) std::printf("# %s %s = %.6g %s\n", it.group, it.label, *it.value, it.unit);       // a line with no file name of its own
            else std::printf("%s = %.6g\n", it.cfg_key, *it.value);
        }
    }
    void draw(int w, int h) const {
        (void)w;
        glDisable(GL_DEPTH_TEST);
        glMatrixMode(GL_PROJECTION);  glLoadIdentity();  glOrtho(0, w, 0, h, -1, 1);
        glMatrixMode(GL_MODELVIEW);   glLoadIdentity();
        const float PX = 2, LINE = 18, X0 = 10, TOP = (float)h - 10, WIDTH = 480;
        const std::vector<int> mine = lines();
        const float height = LINE * (4 + (float)mine.size()) + 8;
        glColor3f(0.01f, 0.04f, 0.06f);  glBegin(GL_QUADS);
        glVertex2f(X0, TOP);  glVertex2f(X0 + WIDTH, TOP);  glVertex2f(X0 + WIDTH, TOP - height);  glVertex2f(X0, TOP - height);
        glEnd();
        float y = TOP - 4;
        glColor3f(0.25f, 0.95f, 1.0f);  draw_text(X0 + 6, y, "MENU    F1 HIDE", PX);  y -= LINE;
        glColor3f(0.40f, 0.65f, 0.72f);
        draw_text(X0 + 6, y, "TAB GROUP   [ ] LINE   - = CHANGE", PX);  y -= LINE;
        draw_text(X0 + 6, y, "BKSP BACK TO FILE  ENTER PRINT", PX);  y -= LINE;
        std::string tabs;
        for (int g = 0; g < (int)groups.size(); ++g) tabs += (g == group ? "[" : " ") + groups[g] + (g == group ? "] " : "  ");
        glColor3f(1.0f, 0.85f, 0.2f);  draw_text(X0 + 6, y, tabs, PX);  y -= LINE;
        for (int k = 0; k < (int)mine.size(); ++k) {
            const MenuItem& it = items[mine[k]];
            if (k == line) {
                glColor3f(0.03f, 0.28f, 0.36f);  glBegin(GL_QUADS);
                glVertex2f(X0 + 2, y + 1);  glVertex2f(X0 + WIDTH - 2, y + 1);  glVertex2f(X0 + WIDTH - 2, y - LINE + 3);  glVertex2f(X0 + 2, y - LINE + 3);
                glEnd();
            }
            char value[40];
            if (it.n_names > 0) std::snprintf(value, sizeof value, "%s", it.names[(int)std::lround(*it.value) % it.n_names]);
            else if (it.is_switch) std::snprintf(value, sizeof value, "%s", *it.value > 0.5 ? "ON" : "OFF");
            else std::snprintf(value, sizeof value, "%.5g", *it.value);
            char text[120];
            std::snprintf(text, sizeof text, "%c %-12s %9s %s", k == line ? '>' : ' ', it.label, value, it.unit);
            const bool changed = *it.value != it.file_value;
            if (changed) glColor3f(0.6f, 1.0f, 0.6f); else glColor3f(1, 1, 1);          // green = different from your files
            draw_text(X0 + 6, y, text, PX);  y -= LINE;
        }
        glEnable(GL_DEPTH_TEST);
    }
};
