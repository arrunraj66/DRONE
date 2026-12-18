#!/usr/bin/env python3
# World / environment (piece 48), second script: places the viewer edits into YOUR flight_viewer.cpp (the one with pages and a nav bar).
# It leaves viewer/hud.h alone (the warning is drawn from the viewer itself). Nothing is written unless every anchor line is found exactly once.
import shutil, sys

path = "viewer/flight_viewer.cpp"
s = open(path).read()
if "wd::day_ground" in s:
    print(path, ": already applied, skipped"); sys.exit(0)
lines = s.splitlines(True)

SETUP = r'''    // The world (piece 48): buildings, trees, wind columns, pads, no-fly circles and the weather of the day. It is read from world.cfg
    // next to vehicle.cfg; without that file the built-in demo town is used. The solid parts go to the simulator at every restart.
    World world;
    {   std::string wpath = argc > 1 ? argv[1] : CFG_PATH;
        const size_t slash = wpath.find_last_of('/');
        wpath = (slash == std::string::npos ? std::string() : wpath.substr(0, slash + 1)) + "world.cfg";
        try { world = World::load(wpath);  std::printf("world: %s (%zu buildings, %zu trees and pillars, %zu wind columns)\n", wpath.c_str(), world.solid.boxes.size(), world.solid.cyls.size(), world.solid.zones.size()); }
        catch (const std::exception& e) { std::fprintf(stderr, "%s\nusing the built-in demo town instead\n", e.what());  world = World::demo(); }
    }
    gui::WorldUi wui;  wui.time = (float)world.time_h;  wui.fog = (float)world.fog;  wui.rain = (float)world.rain;
    geo::Origin arena_origin;  arena_origin.lat_deg = sim_cfg.num("gps.origin_lat_deg");  arena_origin.lon_deg = sim_cfg.num("gps.origin_lon_deg");  arena_origin.alt_m = sim_cfg.num("gps.origin_alt_m");
    bool was_hit = false;

'''
TOWN = r'''        if (wui.on) {                                           // the town, and the arena (fence, home, mission route)
            world.time_h = wui.time;  world.fog = wui.fog;  world.rain = wui.rain;
            const bool style_neon = neon_on || (int)look_model == dm::WIRE;
            wd::draw_world(world, style_neon, glfwGetTime());
            wd::fog_off();
            if (wui.arena) {
                static std::vector<wd::Waypt> path;
                path.clear();
                for (const Waypoint& wp : flight->mission()) {
                    double n = 0, e = 0;
                    if (wp.land && wp.lat_deg == 0 && wp.lon_deg == 0) { if (!path.empty()) { n = path.back().north;  e = path.back().east; } }
                    else { const Vec3 l = geo::to_local(wp.lat_deg, wp.lon_deg, 0, arena_origin);  n = l.x;  e = l.y; }
                    path.push_back({n, e, wp.land ? 0.3 : START_HEIGHT + wp.height_m, wp.land});
                }
                wd::draw_arena(style_neon, glfwGetTime(), fp.fence_radius, fp.fence_alt, path, flight->mission_index(), flight->mission_running(), fp.wp_radius);
            }
        }
'''
STATUS = r'''        // solids and zones (piece 48): a bump, a no-fly circle, a wind column
        const char* world_warn = "";
        char world_status[96] = "clear";
        {   const double depth = hal->sim().obstacle_depth();
            const double speed3 = std::sqrt(s.vel.x * s.vel.x + s.vel.y * s.vel.y + s.vel.z * s.vel.z);
            if (depth > 0.002 && !was_hit && speed3 > 0.3) std::printf("touching a solid at %.1f m/s (sunk %.0f mm)\n", speed3, depth * 1000);
            was_hit = depth > 0.002;
            bool in_nofly = false, in_wind = false;
            if (wui.on) {
                for (const Circle& c : world.nofly) if (std::hypot(s.pos.x - c.n, s.pos.y - c.e) < c.r) in_nofly = true;
                const Vec3 ww = hal->sim().obstacles.wind_at(s.pos);
                in_wind = ww.x != 0 || ww.y != 0 || ww.z != 0;
            }
            if (depth > 0.01 && speed3 > 1.0) { world_warn = "COLLISION";  std::snprintf(world_status, sizeof world_status, "COLLISION at %.1f m/s", speed3); }
            else if (in_nofly) { world_warn = "NO-FLY ZONE";  std::snprintf(world_status, sizeof world_status, "inside a no-fly zone"); }
            else if (in_wind) { world_warn = "WIND COLUMN";  std::snprintf(world_status, sizeof world_status, "inside a wind column"); }
            else if (depth > 0.002) std::snprintf(world_status, sizeof world_status, "touching a solid (%.0f mm)", depth * 1000);
        }
'''
PANEL = r'''        if (world_warn[0] && std::fmod(glfwGetTime(), 1.0) < 0.65) {          // the flashing warning, big, in the upper middle
            const ImVec2 dsz = ImGui::GetIO().DisplaySize;  const float fs = 34.0f;
            const ImVec2 tsz = ImGui::GetFont()->CalcTextSizeA(fs, 1e9f, 0.0f, world_warn);
            ImGui::GetForegroundDrawList()->AddText(ImGui::GetFont(), fs, ImVec2(dsz.x * 0.5f - tsz.x * 0.5f, dsz.y * 0.20f), IM_COL32(255, 64, 77, 255), world_warn);
        }
        if (gui::world_panel(wui, neon_scene, world_status, world_warn[0] != 0)) restart();      // the town on or off restarts the run
'''
steps = [
 ('includes',     '#include "neon.h"',                          'after',  '#include "geo.h"\n#include "world_draw.h"\n#include "world_panel.h"\n'),
 ('world setup',  'auto restart = [&]()',                       'before', SETUP),
 ('obstacles',    'a restart keeps the weather you set',        'after',  '        hal->sim().obstacles = wui.on ? world.solid : Obstacles{};    // the town is solid (piece 48)\n'),
 ('daylight test','neon_scene = true',                          'after',  '    if (std::getenv("VIEWER_DAY")) neon_scene = false;     // test helper: start in the daylight scene\n'),
 ('sky',          'if (neon_on) neon::sky();',                  'after',  '        if (!neon_on && wui.on && (int)look_model != dm::WIRE) wd::day_sky(world);     // the daylight sky follows the hour\n'),
 ('ground',       'dm::draw_ground();',                         'token',  ('dm::draw_ground();', '{ if (wui.on) wd::day_ground(world);  else dm::draw_ground(); }')),
 ('fog',          'dm::draw_ground();',                         'before', '            if (wui.on) wd::fog_on(world);\n'),
 ('town',         'if ((int)look_model == dm::WIRE) draw_drone(qp, s.pos, s.q);', 'before', TOWN),
 ('rain',         'piece 37: the hand-drawn panels are gone',   'before', '        if (wui.on) wd::rain(world, neon_on || (int)look_model == dm::WIRE, glfwGetTime(), cam.x, cam.z);\n\n'),
 ('status',       'piece 37: replaced by the Sensors window',   'before', STATUS),
 ('panel',        'gui::frame_end();',                          'before', PANEL),
]
todo = []
for what, needle, mode, text in steps:
    hits = [i for i, l in enumerate(lines) if needle in l]
    if len(hits) != 1:
        print("cannot place '%s': the line containing   %s   was found %d times (need 1). Nothing was changed." % (what, needle, len(hits))); sys.exit(1)
    todo.append((hits[0], mode, text))
for i, mode, text in sorted(todo, key=lambda t: -t[0]):      # bottom up so the line numbers stay right (same line: 'token' was listed before 'before')
    if mode == 'before': lines.insert(i, text)
    elif mode == 'after': lines.insert(i + 1, text)
    else: lines[i] = lines[i].replace(text[0], text[1], 1)
shutil.copy(path, path + ".bak_world01b")
open(path, "w").write("".join(lines))
print(path, ": patched (", len(steps), "changes )  backup", path + ".bak_world01b")
