// play.h: the screen side of pieces L4 to L7. WORLD page: PLAY tab (gates, motor failures, hills, replay, gamepad), EYES tab (rangefinder,
// lidar, onboard camera) and the SCENE list next to the EDITOR (select, copy, delete, undo).
#pragma once
#include <GLFW/glfw3.h>
#include <cstdio>
#include <fstream>
#include <sstream>
#include "flight_log.h"
#include "ground.h"
#include "ui_kit.h"
#include "gui.h"
#include "hd_scene.h"
#include "play_logic.h"
#include "quadsim.h"
#include "rays.h"
#include "world_page.h"

namespace gui {

struct PlayUi {
    // hills
    bool hills_on = false;  Ground ground;  std::string dem_note = "made-up hills (no maps/terrain/terrain.asc)";
    // failures
    float health[4] = {100, 100, 100, 100};
    // gates
    bool gates_on = false;  play::Course course;
    // gamepad
    bool pad = false;  std::string pad_name;  double pad_throttle = 0;  play::PadGate pad_gate;
    // replay
    play::Recorder rec;  size_t saved_len = 0;  std::string last_log, loaded_log;  std::vector<flog::Entry> logs;  bool logs_dirty = true;  bool replaying = false, playing = false;  float replay_t = 0, replay_speed = 1;  std::string save_note;
    // eyes
    bool lidar_on = false, range_on = false, cam_on = false;  float cam_tilt = -10, cam_fov = 75;
    static constexpr int BEAMS = 90;
    float beam[BEAMS] = {};  double down = -1;  Vec3 eye{};  Vec3 beam_end[BEAMS] = {};  Vec3 down_end{};
    // scene list
    play::History hist;

    void load(const std::string& world_path, const geo::Origin& origin) {
        ground.origin = origin;
        const std::string dir = world_path.substr(0, world_path.find_last_of('/'));
        std::ifstream f(dir + "/../maps/terrain/terrain.asc");
        if (f) {
            std::stringstream ss;  ss << f.rdbuf();
            std::string err;  ground.dem = terrain::parse(ss.str(), err);
            bool have = false;
            if (ground.dem.ok()) ground.dem.height(origin.lat_deg, origin.lon_deg, have);
            if (have) dem_note = "real heights from maps/terrain/terrain.asc";
            else { ground.dem = terrain::Grid();  dem_note = "terrain.asc does not cover your start point: using made-up hills"; }
        }
    }
    double height_at(double n, double e) const { return hills_on ? ground.height(n, e) : 0.0; }

    bool gamepad(double& roll, double& pitch, double& yaw_rate, double max_tilt) {
        pad_throttle = 0;  pad = false;
        GLFWgamepadstate g;
        if (!glfwJoystickIsGamepad(GLFW_JOYSTICK_1) || !glfwGetGamepadState(GLFW_JOYSTICK_1, &g)) return false;
        pad = true;  pad_name = glfwGetGamepadName(GLFW_JOYSTICK_1);
        if (!pad_gate.allow(g.axes[GLFW_GAMEPAD_AXIS_LEFT_X], g.axes[GLFW_GAMEPAD_AXIS_LEFT_Y], g.axes[GLFW_GAMEPAD_AXIS_RIGHT_X], g.axes[GLFW_GAMEPAD_AXIS_RIGHT_Y])) return false;
        const play::Ask a = play::sticks(g.axes[GLFW_GAMEPAD_AXIS_LEFT_X], g.axes[GLFW_GAMEPAD_AXIS_LEFT_Y], g.axes[GLFW_GAMEPAD_AXIS_RIGHT_X], g.axes[GLFW_GAMEPAD_AXIS_RIGHT_Y], max_tilt, 0.8);
        if (a.roll != 0) roll = a.roll;
        if (a.pitch != 0) pitch = a.pitch;
        if (a.yaw_rate != 0) yaw_rate = a.yaw_rate;
        pad_throttle = a.throttle;
        return a.roll != 0 || a.pitch != 0 || a.throttle != 0;
    }

    void before_tick(QuadSim& sim) {
        for (int i = 0; i < 4; ++i) sim.set_health(i, health[i] / 100.0);
        sim.set_ground(hills_on ? &ground : nullptr);
    }
    void autosave(bool notify = true) {
        if (replaying || rec.f.empty() || saved_len == rec.f.size()) return;
        const std::string n = flog::autosave(rec.f);
        saved_len = rec.f.size();
        if (!n.empty()) { last_log = n;  logs_dirty = true;  if (notify) gui::toast("Flight saved: " + n, gui::Level::Ok); }
    }
    ~PlayUi() { autosave(false); }
    void after_tick(const QuadState& s, double t) {
        if (!rec.f.empty() && t < rec.last) { autosave();  saved_len = 0; }       // the run is over (restart): keep it before it is cleared
        rec.add(t, s.pos, s.q, s.motor_w.data());
        if (gates_on) course.step(s.pos, t);
        if (t < 0.05) course.reset();
    }
    // the drone to draw: the live one, or the recorded one while replaying
    QuadState shown(const QuadState& live, double dt) {
        if (!replaying) return live;
        if (playing) { replay_t += (float)dt * replay_speed;  if (replay_t >= (float)rec.to()) { replay_t = (float)rec.to();  playing = false; } }
        const play::Frame* f = rec.at(replay_t);
        if (!f) return live;
        QuadState s = live;
        s.pos = f->pos;  s.q = f->q;  s.vel = {};  s.omega = {};
        for (int i = 0; i < 4; ++i) s.motor_w[i] = f->w[i];
        return s;
    }

    void before_scene() { hd::hills() = hills_on ? &ground : nullptr; }

    void sense(const Obstacles& ob, const QuadState& s) {
        const Ground* g = hills_on ? &ground : nullptr;
        eye = s.pos;
        if (range_on) { const Vec3 d = rotate(s.q, Vec3{0, 0, 1});  down = ray_distance(ob, g, s.pos, d, 40);  down_end = s.pos + d * (down > 0 ? down : 0); }
        if (lidar_on) for (int i = 0; i < BEAMS; ++i) {
            const double a = 6.283185307179586 * i / BEAMS;                       // 0 = straight ahead, turning right
            const Vec3 d = rotate(s.q, Vec3{std::cos(a), std::sin(a), 0});
            const double r = ray_distance(ob, g, s.pos, d, 30);
            beam[i] = (float)r;  beam_end[i] = s.pos + d * (r > 0 ? r : 30);
        }
    }

    void draw3d() const {
        glDisable(GL_LIGHTING);  glDisable(GL_TEXTURE_2D);  glEnable(GL_DEPTH_TEST);
        auto v = [](Vec3 p) { const GlPoint g = ned_to_gl(p);  glVertex3f(g.x, g.y, g.z); };
        if (gates_on) {
            glLineWidth(5);
            for (size_t i = 0; i < course.gates.size(); ++i) {
                const play::Gate& q = course.gates[i];
                const double c = std::cos(q.heading_deg * 3.14159265358979 / 180), sn = std::sin(q.heading_deg * 3.14159265358979 / 180), H = play::GATE_HALF;
                if ((int)i == course.next) glColor3f(0.2f, 1.0f, 0.3f);  else glColor3f(1.0f, 0.45f, 0.05f);
                auto corner = [&](double side, double up) { v(Vec3{q.n - sn * side, q.e + c * side, -(q.height + up)}); };
                glBegin(GL_LINE_LOOP);  corner(-H, -H);  corner(H, -H);  corner(H, H);  corner(-H, H);  glEnd();
                glBegin(GL_LINES);  corner(-H, -H);  v(Vec3{q.n + sn * H, q.e - c * H, 0});  corner(H, -H);  v(Vec3{q.n - sn * H, q.e + c * H, 0});  glEnd();
            }
        }
        glLineWidth(1);
        if (lidar_on) {
            glColor3f(1.0f, 0.2f, 0.2f);
            glPointSize(5);  glBegin(GL_POINTS);  for (int i = 0; i < BEAMS; ++i) if (beam[i] > 0) v(beam_end[i]);  glEnd();
            glColor3f(0.7f, 0.2f, 0.2f);  glBegin(GL_LINES);  for (int i = 0; i < BEAMS; i += 3) { v(eye);  v(beam_end[i]); }  glEnd();
            glPointSize(1);
        }
        if (range_on && down > 0) { glColor3f(0.2f, 0.9f, 1.0f);  glLineWidth(2);  glBegin(GL_LINES);  v(eye);  v(down_end);  glEnd();  glLineWidth(1); }
    }

    // a second, small picture from a camera on the nose (realistic view only)
    void inset(int W, int H, const World& w, bool town, const Scenery& sc, const dm::Rig& rig, int look, int theme, const QuadState& s, double hour, double fog, float t) const {
        if (!cam_on) return;
        const int iw = W * 3 / 10, ih = iw * 9 / 16, ix = W - iw - 14, iy = 14;
        const GlPoint p = ned_to_gl(s.pos + rotate(s.q, Vec3{0.30, 0, -0.06}));
        hd::View hv{p.x, std::max(0.1f, p.y), p.z, (float)(-to_euler(s.q).yaw * 57.29578), cam_tilt, iw, ih};
        hv.x = ix;  hv.y = iy;  hv.fov_deg = cam_fov;  hv.reuse_shadows = true;
        glEnable(GL_SCISSOR_TEST);  glScissor(ix - 3, iy - 3, iw + 6, ih + 6);  glClearColor(0.25f, 0.86f, 1.0f, 1.0f);  glClear(GL_COLOR_BUFFER_BIT);     // a frame round the picture
        glViewport(ix, iy, iw, ih);  glScissor(ix, iy, iw, ih);  glClear(GL_DEPTH_BUFFER_BIT);
        const double near_d = 0.1, top = near_d * std::tan(cam_fov * 3.14159265358979 / 360.0), right = top * iw / ih;
        glMatrixMode(GL_PROJECTION);  glPushMatrix();  glLoadIdentity();  glFrustum(-right, right, -top, top, near_d, 400);
        glMatrixMode(GL_MODELVIEW);   glPushMatrix();  glLoadIdentity();  glRotatef(-hv.pitch, 1, 0, 0);  glRotatef(-hv.yaw, 0, 1, 0);  glTranslatef(-hv.cx, -hv.cy, -hv.cz);
        hd::scene(hv, w, town, sc, rig, look, theme, s.pos, s.q, hour, fog, t);
        glMatrixMode(GL_PROJECTION);  glPopMatrix();  glMatrixMode(GL_MODELVIEW);  glPopMatrix();
        glDisable(GL_SCISSOR_TEST);  glViewport(0, 0, W, H);
    }

    void play_panel(const QuadParams& qp) {
        const Colours& k = col();
        if (panel_begin("PLAY", ImVec2(24, top_margin()), ImVec2(0, 0), 400)) {
            heading("GATE COURSE");  ImGui::Separator();
            ImGui::Checkbox("Show gates and time my laps", &gates_on);
            if (gates_on) {
                ImGui::TextColored(k.green, "next: gate %d of %zu (green)", course.next + 1, course.gates.size());
                if (course.running) ImGui::Text("lap %d   this lap %.1f s", course.laps + 1, rec.to() - course.start_s);
                else ImGui::TextDisabled("the clock starts at gate 1");
                if (course.last_lap_s > 0) ImGui::Text("last %.2f s   best %.2f s", course.last_lap_s, course.best_lap_s);
                if (ImGui::Button("Start the course again")) course.reset();
            }
            heading("MOTOR FAILURE");  ImGui::Separator();
            for (int i = 0; i < 4; ++i) {
                char fmt[64];
                std::snprintf(fmt, sizeof fmt, "motor %d (%s %s)  %%.0f %%%%", i + 1, qp.x[i] > 0 ? "front" : "back", qp.y[i] > 0 ? "right" : "left");
                ImGui::PushID(i);  ImGui::SetNextItemWidth(-FLT_MIN);  ImGui::SliderFloat("##h", &health[i], 0, 100, fmt);  ImGui::PopID();
            }
            if (ImGui::Button("All motors healthy")) for (float& h : health) h = 100;
            heading("GROUND");  ImGui::Separator();
            ImGui::Checkbox("Hills beyond the start area", &hills_on);
            float a = (float)ground.amp_m, f = (float)ground.flat_radius_m;
            ImGui::SetNextItemWidth(-FLT_MIN);  if (!ground.real() && ImGui::SliderFloat("##amp", &a, 1, 25, "hill height %.0f m")) ground.amp_m = a;
            ImGui::SetNextItemWidth(-FLT_MIN);  if (ImGui::SliderFloat("##flat", &f, 20, 300, "flat up to %.0f m")) ground.flat_radius_m = f;
            ImGui::PushTextWrapPos(0);  ImGui::TextDisabled("%s", dem_note.c_str());  ImGui::PopTextWrapPos();
        }
        ImGui::End();
        if (panel_begin("REPLAY AND GAMEPAD", ImVec2(ImGui::GetIO().DisplaySize.x - 24, top_margin()), ImVec2(1, 0), 380)) {
            heading("REPLAY");  ImGui::Separator();
            if (!replaying) {
                ImGui::Text("recorded %.0f s", rec.to() - rec.from());
                if (!rec.f.empty()) { const flog::Stats st = flog::stats(rec.f);  ImGui::TextDisabled("max height %.1f m, max range %.0f m, max speed %.1f m/s", st.max_height, st.max_range, st.max_speed); }
                if (ImGui::Button("Watch the replay", ImVec2(-FLT_MIN, 0)) && !rec.f.empty()) { replaying = true;  playing = true;  replay_t = (float)rec.from(); }
            } else {
                ImGui::SetNextItemWidth(-FLT_MIN);  ImGui::SliderFloat("##t", &replay_t, (float)rec.from(), (float)rec.to(), "time %.1f s");
                if (ImGui::Button(playing ? "Pause" : "Play")) { playing = !playing;  if (playing && replay_t >= (float)rec.to()) replay_t = (float)rec.from(); }
                ImGui::SameLine();  ImGui::SetNextItemWidth(140 * fonts().scale);  ImGui::SliderFloat("##sp", &replay_speed, 0.1f, 4, "speed x%.1f");
                if (ImGui::Button("Back to live flying", ImVec2(-FLT_MIN, 0))) replaying = playing = false;
            }
            if (ImGui::Button("Save the flight as flight_record.csv", ImVec2(-FLT_MIN, 0))) {
                std::ofstream out("flight_record.csv");
                out << "t,north,east,height,qw,qx,qy,qz,w1,w2,w3,w4\n";
                for (const play::Frame& r : rec.f) out << r.t << ',' << r.pos.x << ',' << r.pos.y << ',' << -r.pos.z << ',' << r.q.w << ',' << r.q.x << ',' << r.q.y << ',' << r.q.z << ',' << r.w[0] << ',' << r.w[1] << ',' << r.w[2] << ',' << r.w[3] << '\n';
                save_note = out ? "saved flight_record.csv in the folder you started from" : "could not write the file";
            }
            if (!save_note.empty()) ImGui::TextColored(k.green, "%s", save_note.c_str());
            heading("FLIGHT LOGS");  ImGui::Separator();
            ImGui::TextDisabled("every run is kept when it ends (newest 40)");
            if (logs_dirty) { logs = flog::list();  logs_dirty = false; }
            if (logs.empty()) ImGui::TextDisabled("no saved flights yet: fly for 2 s or more, then restart");
            ImGui::BeginChild("##logs", ImVec2(-FLT_MIN, 130 * fonts().scale), true);
            for (const flog::Entry& e : logs) {
                char label[96];  std::snprintf(label, sizeof label, "%s  (%.0f KB)", e.name.c_str(), e.bytes / 1024.0);
                if (ImGui::Selectable(label, e.name == loaded_log)) {
                    std::vector<play::Frame> v;
                    if (flog::read_csv(e.path, v)) { rec.f = std::move(v);  rec.last = rec.f.back().t;  loaded_log = e.name;  saved_len = rec.f.size();  replaying = true;  playing = true;  replay_t = (float)rec.from();
                                                     gui::toast("Loaded " + e.name, gui::Level::Info); }
                    else gui::toast("Could not read " + e.name, gui::Level::Error);
                }
            }
            ImGui::EndChild();
            if (ImGui::Button("Refresh", ImVec2(80, 0))) logs_dirty = true;
            ImGui::SameLine();  ImGui::TextDisabled("~/.local/share/drone_cube/logs");
            heading("GAMEPAD");  ImGui::Separator();
            ImGui::PushTextWrapPos(0);
            if (pad) ImGui::TextColored(k.green, "%s", pad_name.c_str());
            else ImGui::TextDisabled("none found: plug one in (keys still work)");
            ImGui::Checkbox("Fly with this gamepad", &pad_gate.use);
            if (pad && pad_gate.use && !pad_gate.ready) ImGui::TextColored(k.amber, "waiting: let all sticks go to the middle");
            ImGui::TextDisabled("left stick: turn and climb.  right stick: tilt.");
            ImGui::PopTextWrapPos();
        }
        ImGui::End();
    }

    void eyes_panel() {
        const Colours& k = col();
        const float S = fonts().scale;
        if (panel_begin("EYES", ImVec2(24, top_margin()), ImVec2(0, 0), 380)) {
            ImGui::Checkbox("Rangefinder (looks down, 40 m)", &range_on);
            if (range_on) { if (down > 0) ImGui::TextColored(k.cyan, "distance %.2f m", down);  else ImGui::TextColored(k.amber, "nothing within 40 m"); }
            ImGui::Checkbox("Lidar (all round, 30 m)", &lidar_on);
            if (lidar_on) {
                const float R = 160 * S;
                const ImVec2 a = ImGui::GetCursorScreenPos(), c(a.x + R + 10 * S, a.y + R + 4 * S);
                ImDrawList* dl = ImGui::GetWindowDrawList();
                for (int m = 10; m <= 30; m += 10) dl->AddCircle(c, R * m / 30.0f, IM_COL32(90, 140, 160, 120), 64);
                dl->AddTriangleFilled(ImVec2(c.x, c.y - 9 * S), ImVec2(c.x - 6 * S, c.y + 6 * S), ImVec2(c.x + 6 * S, c.y + 6 * S), IM_COL32(64, 220, 255, 255));
                float nearest = 1e9f;
                for (int i = 0; i < BEAMS; ++i) if (beam[i] > 0) {
                    const float t = 6.2831853f * i / BEAMS, r = R * beam[i] / 30.0f;
                    dl->AddCircleFilled(ImVec2(c.x + r * std::sin(t), c.y - r * std::cos(t)), 2.5f * S, IM_COL32(255, 80, 80, 255));
                    nearest = std::min(nearest, beam[i]);
                }
                ImGui::Dummy(ImVec2(2 * R + 20 * S, 2 * R + 8 * S));
                if (nearest < 1e8f) ImGui::TextColored(nearest < 2 ? k.amber : k.cyan, "nearest thing %.1f m", nearest);
                else ImGui::TextDisabled("nothing within 30 m");
                ImGui::TextDisabled("rings every 10 m, the nose points up");
            }
            ImGui::Checkbox("Camera on the nose", &cam_on);
            if (cam_on) {
                ImGui::SetNextItemWidth(-FLT_MIN);  ImGui::SliderFloat("##tilt", &cam_tilt, -90, 20, "camera tilt %.0f deg");
                ImGui::SetNextItemWidth(-FLT_MIN);  ImGui::SliderFloat("##fov", &cam_fov, 40, 110, "view angle %.0f deg");
                ImGui::TextDisabled("the small picture at the bottom");
            }
            ImGui::PushTextWrapPos(0);  ImGui::TextDisabled("Perfect sensors: no noise or missed returns. The flight code does not use them yet.");  ImGui::PopTextWrapPos();
        }
        ImGui::End();
    }

    // put the saved text back, keeping the OpenStreetMap scenery (it is never written to the text)
    void restore(World& w) const {
        World f = World::parse(hist.now);
        for (const Box& b : w.solid.boxes) if (b.hidden) f.solid.boxes.push_back(b);
        for (const Cyl& c : w.solid.cyls) if (c.hidden) f.solid.cyls.push_back(c);
        w = f;
    }

    void scene_panel(WorldEditUi& u, World& w) {
        if (!u.dragging && !ImGui::IsAnyItemActive()) hist.see(world_to_text(w));
        if (panel_begin("SCENE", ImVec2(ImGui::GetIO().DisplaySize.x - 24, top_margin()), ImVec2(1, 0), 300)) {
            const bool ctrl = ImGui::GetIO().KeyCtrl;
            bool un = false, re = false;
            ImGui::BeginDisabled(hist.back.empty());   if (ImGui::Button("Undo") || (ctrl && ImGui::IsKeyPressed(ImGuiKey_Z))) un = true;  ImGui::EndDisabled();
            ImGui::SameLine();
            ImGui::BeginDisabled(hist.forth.empty());  if (ImGui::Button("Redo") || (ctrl && ImGui::IsKeyPressed(ImGuiKey_Y))) re = true;  ImGui::EndDisabled();
            if ((un && hist.undo()) || (re && hist.redo())) { restore(w);  u.sel = WHit{};  u.dragging = false;  u.unsaved = true; }
            ImGui::SameLine();
            ImGui::BeginDisabled(!u.sel.ok());
            if (ImGui::Button("Copy")) {
                WProps p;
                if (world_get(w, u.sel, &p)) {
                    const WHit t = world_add(w, u.sel.kind, p.n, p.e + 3);
                    WProps q = p;  q.e = p.e + std::max(3.0, (u.sel.kind == WKind::Building ? p.b : 2 * p.a) + 1);
                    if (world_set(w, t, q)) { u.sel = t;  u.unsaved = true; }
                }
            }
            ImGui::EndDisabled();
            ImGui::Separator();
            ImGui::BeginChild("##tree", ImVec2(0, ImGui::GetIO().DisplaySize.y - top_margin() - 130 * fonts().scale), false);
            auto group = [&](const char* title, WKind kind, size_t n, auto&& is_kind) {
                size_t count = 0;  for (size_t i = 0; i < n; ++i) if (is_kind(i)) ++count;
                char label[64];  std::snprintf(label, sizeof label, "%s (%zu)###%s", title, count, title);
                if (!ImGui::TreeNodeEx(label, ImGuiTreeNodeFlags_DefaultOpen)) return;
                int shown_no = 0;
                for (size_t i = 0; i < n; ++i) {
                    if (!is_kind(i)) continue;
                    const WHit t{kind, (int)i};
                    WProps p;  if (!world_get(w, t, &p)) continue;
                    char row[96];  std::snprintf(row, sizeof row, "%d   n %.0f  e %.0f##%s%zu", ++shown_no, p.n, p.e, title, i);
                    if (ImGui::Selectable(row, u.sel.kind == kind && u.sel.idx == (int)i)) { u.sel = t;  u.tool = WKind::None;  u.n = p.n;  u.e = p.e; }
                }
                ImGui::TreePop();
            };
            group("Buildings", WKind::Building, w.solid.boxes.size(), [&](size_t i) { return !w.solid.boxes[i].hidden; });
            group("Pillars", WKind::Pillar, w.solid.cyls.size(), [&](size_t i) { return !w.solid.cyls[i].hidden && !w.solid.cyls[i].tree; });
            group("Trees", WKind::Tree, w.solid.cyls.size(), [&](size_t i) { return !w.solid.cyls[i].hidden && w.solid.cyls[i].tree; });
            group("Wind columns", WKind::Wind, w.solid.zones.size(), [](size_t) { return true; });
            group("No-fly circles", WKind::NoFly, w.nofly.size(), [](size_t) { return true; });
            group("Landing pads", WKind::Pad, w.pads.size(), [](size_t) { return true; });
            ImGui::EndChild();
        }
        ImGui::End();
    }
};

}  // namespace gui
