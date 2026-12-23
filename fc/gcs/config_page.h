// config_page.h: the CONFIG page of the ground station (piece M5). Every number the drone lets you change, in groups, with a search box and a
// plain-words description; ".param" files to save and load (with a preview of what a load would change); and a PID tuning tab with sliders.
// Nothing here is stored in the ground station: values come from the drone (it answers every change with the value now in force).
#pragma once
#include <algorithm>
#include <cfloat>
#include <cstdio>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <vector>
#include "gcs_shell.h"
#include "param_file.h"

namespace cfgui {

struct State {
    char search[64] = "";
    std::string selected;
    std::vector<parfile::Item> baseline;  bool have_base = false;        // the values when the list was first complete: "changed since" marks and Revert use it
    char path[160] = "config/my.param";
    std::vector<parfile::Change> preview;  int bad_lines = 0;  bool previewed = false;  std::string file_msg;
    bool link_rp = true;                                                  // PID tab: roll and pitch move together
    std::map<std::string, float> live;  std::string active;               // PID tab: slider values while being dragged
};

inline std::vector<parfile::Item> current(const GcsLink& link) {
    std::vector<parfile::Item> v;  for (const ParamEntry& p : link.params()) v.push_back({p.name, (double)p.value});
    return v;
}
inline const parfile::Item* base_of(const State& st, const std::string& name) {
    for (const parfile::Item& b : st.baseline) if (b.name == name) return &b;
    return nullptr;
}
inline bool complete(const GcsLink& link) { return link.params_expected() > 0 && (int)link.params().size() >= link.params_expected(); }

// ---- the list ----
inline void list_tab(State& st, GcsLink& link) {
    static const char* groups[] = {"Angle loop", "Rate loop", "Height", "Position", "Safety", ""};
    std::vector<const ParamEntry*> all;  for (const ParamEntry& p : link.params()) all.push_back(&p);
    for (const char* g : groups) {
        std::vector<const ParamEntry*> rows;
        for (const ParamEntry* p : all) {
            const parinfo::Info* in = parinfo::find(p->name);
            if ((in ? std::string(in->group) : std::string()) == g && parinfo::matches(st.search, p->name)) rows.push_back(p);
        }
        if (rows.empty()) continue;
        std::sort(rows.begin(), rows.end(), [](const ParamEntry* a, const ParamEntry* b) { return a->index < b->index; });
        if (!ImGui::CollapsingHeader(*g ? g : "Other", ImGuiTreeNodeFlags_DefaultOpen)) continue;
        if (!ImGui::BeginTable((std::string("##t") + g).c_str(), 4, ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingStretchProp)) continue;
        ImGui::TableSetupColumn("name", ImGuiTableColumnFlags_WidthStretch, 1.4f);
        ImGui::TableSetupColumn("value", ImGuiTableColumnFlags_WidthStretch, 1.2f);
        ImGui::TableSetupColumn("unit", ImGuiTableColumnFlags_WidthFixed, 44.0f);
        ImGui::TableSetupColumn("what it does", ImGuiTableColumnFlags_WidthStretch, 3.0f);
        for (const ParamEntry* p : rows) {
            const parinfo::Info* in = parinfo::find(p->name);
            const parfile::Item* b = base_of(st, p->name);
            const bool changed = b && (float)b->value != p->value;
            ImGui::PushID(p->name.c_str());
            ImGui::TableNextRow();
            ImGui::TableNextColumn();
            if (changed) ImGui::TextColored(gui::col().amber, "*"); else ImGui::TextDisabled(" ");
            ImGui::SameLine();
            if (ImGui::Selectable(p->name.c_str(), st.selected == p->name, ImGuiSelectableFlags_SpanAllColumns | ImGuiSelectableFlags_AllowOverlap)) st.selected = p->name;
            ImGui::TableNextColumn();
            float v = p->value;
            ImGui::SetNextItemWidth(-FLT_MIN);
            if (ImGui::InputFloat("##v", &v, 0, 0, "%.4f", ImGuiInputTextFlags_EnterReturnsTrue)) { link.set_param(p->name, v);  st.selected = p->name; }
            ImGui::TableNextColumn();  ImGui::TextDisabled("%s", in ? in->unit : "");
            ImGui::TableNextColumn();
            if (in) { ImGui::TextUnformatted(in->text);  if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", in->text); }
            ImGui::PopID();
        }
        ImGui::EndTable();
    }
    if (all.empty()) ImGui::TextDisabled("no parameters yet: press Read again");
}

// ---- the PID tab ----
inline void pid_slider(State& st, GcsLink& link, const char* label, const char* name, const char* twin) {
    const parinfo::Info* in = parinfo::find(name);
    const ParamEntry* e = nullptr;  for (const ParamEntry& p : link.params()) if (p.name == name) e = &p;
    if (!in || !e) { ImGui::TextDisabled("%s: not reported", name);  return; }
    float& v = st.live[name];
    if (st.active != name) v = e->value;
    ImGui::SetNextItemWidth(-FLT_MIN);
    ImGui::SliderFloat((std::string("##") + name).c_str(), &v, (float)in->lo, (float)in->hi, (std::string(label) + "  %.4f").c_str());
    if (ImGui::IsItemActive()) st.active = name;
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s: %s\nrange %g to %g.  Ctrl+click to type a number.", name, in->text, in->lo, in->hi);
    if (ImGui::IsItemDeactivatedAfterEdit()) {
        link.set_param(name, v);
        if (st.link_rp && twin) link.set_param(twin, v);
        st.active.clear();
    }
}

inline void pid_tab(State& st, GcsLink& link) {
    ImGui::TextWrapped("Let go of a slider and the number is sent. Watch the DATA page graphs (roll and pitch) while you change one thing at a time, in small steps.");
    ImGui::Checkbox("roll and pitch move together (a quad is the same both ways)", &st.link_rp);
    ImGui::Separator();
    ImGui::TextDisabled("angle loop: how hard it fights a tilt");
    pid_slider(st, link, "roll  angle P", "ATT_RLL_P", "ATT_PIT_P");
    pid_slider(st, link, "pitch angle P", "ATT_PIT_P", "ATT_RLL_P");
    pid_slider(st, link, "yaw   angle P", "ATT_YAW_P", nullptr);
    ImGui::Spacing();  ImGui::TextDisabled("rate loop: the stiffness (P) and the steady-lean fix (I)");
    pid_slider(st, link, "roll  rate P", "RATE_RLL_P", "RATE_PIT_P");
    pid_slider(st, link, "roll  rate I", "RATE_RLL_I", "RATE_PIT_I");
    pid_slider(st, link, "pitch rate P", "RATE_PIT_P", "RATE_RLL_P");
    pid_slider(st, link, "pitch rate I", "RATE_PIT_I", "RATE_RLL_I");
    pid_slider(st, link, "yaw   rate P", "RATE_YAW_P", nullptr);
    pid_slider(st, link, "yaw   rate I", "RATE_YAW_I", nullptr);
    ImGui::Spacing();  ImGui::TextDisabled("height: throttle loop");
    pid_slider(st, link, "climb P", "CLB_P", nullptr);
    pid_slider(st, link, "climb I", "CLB_I", nullptr);
}

// ---- the files and details panel ----
inline void files_panel(State& st, GcsLink& link, bool ok) {
    // details of the selected number
    const parinfo::Info* in = parinfo::find(st.selected);
    if (in) {
        const parfile::Item* b = base_of(st, st.selected);
        ImGui::TextColored(gui::col().cyan, "%s", in->name);  ImGui::SameLine();  ImGui::TextDisabled("(%s%s%s)", in->group, *in->unit ? ", " : "", in->unit);
        ImGui::TextWrapped("%s", in->text);
        ImGui::TextDisabled("allowed range %g to %g.  A number outside it is refused by the drone.", in->lo, in->hi);
        if (b) {
            ImGui::TextDisabled("value when the list was read: %.4f", b->value);
            ImGui::BeginDisabled(!ok);
            if (ImGui::Button("Put this one back")) link.set_param(st.selected, (float)b->value);
            ImGui::EndDisabled();
        }
    } else ImGui::TextDisabled("click a name in the list to read about it here");
    ImGui::Separator();
    ImGui::BeginDisabled(!ok || !st.have_base);
    if (ImGui::Button("Put ALL back to when I read them")) for (const parfile::Item& b : st.baseline) link.set_param(b.name, (float)b.value);
    ImGui::EndDisabled();
    ImGui::Separator();

    // .param files
    ImGui::TextColored(gui::col().cyan, ".param files");
    ImGui::SetNextItemWidth(-FLT_MIN);
    ImGui::InputText("##path", st.path, sizeof st.path);
    const float half = (ImGui::GetContentRegionAvail().x - ImGui::GetStyle().ItemSpacing.x) / 2;
    ImGui::BeginDisabled(!complete(link));
    if (ImGui::Button("Save to file", ImVec2(half, 0))) {
        std::ofstream f(st.path);
        if (f) { f << parfile::write(current(link), "saved from the DRONE//CUBE ground station");  st.file_msg = f ? std::string("saved ") + std::to_string(link.params().size()) + " numbers to " + st.path : "could not write the file"; }
        else st.file_msg = std::string("cannot write ") + st.path + " (does the folder exist?)";
    }
    ImGui::EndDisabled();
    ImGui::SameLine();
    if (ImGui::Button("Load file (preview)", ImVec2(half, 0))) {
        std::ifstream f(st.path);
        if (!f) { st.file_msg = std::string("cannot open ") + st.path;  st.previewed = false;  st.preview.clear(); }
        else {
            std::stringstream ss;  ss << f.rdbuf();
            const parfile::Parsed p = parfile::parse(ss.str());
            st.preview = parfile::compare(p.items, current(link));  st.bad_lines = p.bad_lines;  st.previewed = true;
            st.file_msg = std::to_string(p.items.size()) + " numbers read" + (p.bad_lines ? ", " + std::to_string(p.bad_lines) + " lines skipped" : std::string());
        }
    }
    if (!st.file_msg.empty()) ImGui::TextWrapped("%s", st.file_msg.c_str());
    if (st.previewed) {
        using parfile::Status;
        const int ch = parfile::count(st.preview, Status::Changed), bad = parfile::count(st.preview, Status::OutOfRange), off = parfile::count(st.preview, Status::NotOnDrone);
        ImGui::TextDisabled("would change %d, same %d, refused (out of range) %d, not on this drone %d", ch, parfile::count(st.preview, Status::Same), bad, off);
        ImGui::BeginDisabled(!ok || ch == 0);
        if (ImGui::Button("Apply the changes to the drone", ImVec2(-FLT_MIN, 0))) {
            for (const parfile::Change& c : st.preview) if (c.status == Status::Changed) link.set_param(c.name, (float)c.file);
            st.file_msg = "sent " + std::to_string(ch) + " changes; the list shows what the drone now uses";  st.previewed = false;
        }
        ImGui::EndDisabled();
        if (ImGui::BeginChild("##prev", ImVec2(0, 0), ImGuiChildFlags_Borders)) {
            for (const parfile::Change& c : st.preview) {
                if (c.status == Status::Same) continue;
                if (c.status == Status::Changed) ImGui::TextColored(gui::col().amber, "%s: %.4f -> %.4f", c.name.c_str(), c.now, c.file);
                else if (c.status == Status::OutOfRange) ImGui::TextColored(gui::col().red, "%s: %.4f is out of range", c.name.c_str(), c.file);
                else ImGui::TextDisabled("%s: not on this drone", c.name.c_str());
            }
        }
        ImGui::EndChild();
    }
}

inline void config_page(State& st, GcsLink& link, bool ok, double now, double& params_asked_at) {
    if (!st.have_base && complete(link)) { st.baseline = current(link);  st.have_base = true; }
    gcsui::place("Parameters", 0.0f, 0.0f, 0.62f, 1.0f);
    {
        ImGui::BeginDisabled(!ok);
        if (ImGui::Button("Read again")) { link.request_params();  params_asked_at = now;  st.have_base = false; }
        ImGui::SameLine();
        if (ImGui::Button("Save on the drone")) link.save_params();
        ImGui::EndDisabled();
        ImGui::SameLine();  ImGui::SetNextItemWidth(-FLT_MIN);
        ImGui::InputTextWithHint("##s", "search: a name, a word like wind or battery, a group", st.search, sizeof st.search);
        ImGui::TextDisabled("%zu of %d numbers.  * = changed since read.  Type a number, press Enter.", link.params().size(), link.params_expected());
        if (ImGui::BeginTabBar("##tabs")) {
            if (ImGui::BeginTabItem("All numbers")) { ImGui::BeginChild("##list");  list_tab(st, link);  ImGui::EndChild();  ImGui::EndTabItem(); }
            if (ImGui::BeginTabItem("PID tuning")) { ImGui::BeginChild("##pid");  pid_tab(st, link);  ImGui::EndChild();  ImGui::EndTabItem(); }
            ImGui::EndTabBar();
        }
    }
    ImGui::End();
    gcsui::place("Details and files", 0.62f, 0.0f, 1.0f, 1.0f);
    files_panel(st, link, ok);
    ImGui::End();
}

}  // namespace cfgui
