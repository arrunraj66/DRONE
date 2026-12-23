// mavlink_page.h: the LINK page of the ground station (piece M6): how the line to the drone is doing, and an inspector that lists every kind of
// MAVLink message that arrives (how many, how often, how old) and shows the fields of the one you click, live, or frozen with "pause".
#pragma once
#include <algorithm>
#include <cctype>
#include <cfloat>
#include <cstdio>
#include <string>
#include <vector>
#include "mav_inspect.h"
#include "mav_gcs.h"
#include "gcs_shell.h"

namespace mavui {

inline std::string lower_of(std::string s) { for (char& c : s) c = (char)std::tolower((unsigned char)c);  return s; }

struct State {
    char filter[40] = "";
    uint32_t selected = 0xFFFFFFFF;  int selected_sys = -1;
    bool paused = false;  MsgStat frozen;            // while paused the fields of the selected message stay as they were
    int sort = 0;                                    // 0: by id, 1: by rate, 2: by count
};

inline void link_page(State& st, GcsLink& link, const VehicleState& s, bool ok, const std::string& conn, uint64_t now_us) {
    gcsui::place("Connection", 0.0f, 0.0f, 0.38f, 1.0f);
    {
        ImGui::TextColored(gui::col().amber, "THE LINE TO THE DRONE");
        ImGui::TextWrapped("%s", conn.c_str());
        ImGui::Separator();
        ImGui::TextColored(ok ? gui::col().green : gui::col().red, "%s", ok ? "heartbeats arriving: the drone is there" : s.seen ? "no heartbeat for 3 s: the link is lost" : "no heartbeat yet");
        ImGui::Text("vehicle number %d", s.sysid);
        ImGui::Text("messages: %ld   bytes per second: %.0f", link.messages_total(), link.bytes_per_s());
        const bool bad = link.lost_packets() > 0;
        ImGui::TextColored(bad ? gui::col().amber : gui::col().text, "packets missing (gaps in the numbering): %ld", link.lost_packets());
        if (bad && ImGui::IsItemHovered()) ImGui::SetTooltip("Each sender numbers its messages 0, 1, 2 ... A gap means a message was lost on the way,\nor TWO programs are sending with the same vehicle number (for example two simulators).");
        ImGui::Text("damaged packets thrown away: %ld", link.bad_packets());
        if (ImGui::Button("Reset the counters")) { link.clear_stats();  st.selected = 0xFFFFFFFF; }
        ImGui::Separator();
        ImGui::TextDisabled("To change the line, start the program again:");
        ImGui::TextDisabled("  ./build/gcs --listen 14550 --to 192.168.1.20:14540");
        ImGui::TextDisabled("  ./build/gcs --serial /dev/ttyUSB0 --baud 57600");
    }
    ImGui::End();

    gcsui::place("Messages", 0.38f, 0.0f, 1.0f, 0.55f);
    {
        ImGui::SetNextItemWidth(160);  ImGui::InputTextWithHint("##f", "filter by name", st.filter, sizeof st.filter);
        ImGui::SameLine();  ImGui::Text("sort");
        ImGui::SameLine();  ImGui::RadioButton("id", &st.sort, 0);  ImGui::SameLine();  ImGui::RadioButton("rate", &st.sort, 1);  ImGui::SameLine();  ImGui::RadioButton("count", &st.sort, 2);
        std::vector<const MsgStat*> rows;
        const std::string flt = lower_of(st.filter);
        for (const MsgStat& m : link.msg_stats()) if (flt.empty() || lower_of(mavinspect::name_of(m.id)).find(flt) != std::string::npos) rows.push_back(&m);
        std::sort(rows.begin(), rows.end(), [&](const MsgStat* a, const MsgStat* b) {
            if (st.sort == 1 && a->rate_hz != b->rate_hz) return a->rate_hz > b->rate_hz;
            if (st.sort == 2 && a->count != b->count) return a->count > b->count;
            return a->id != b->id ? a->id < b->id : a->compid < b->compid; });
        if (ImGui::BeginTable("##m", 6, ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY | ImGuiTableFlags_SizingStretchProp)) {
            ImGui::TableSetupScrollFreeze(0, 1);
            ImGui::TableSetupColumn("message", ImGuiTableColumnFlags_WidthStretch, 3.0f);  ImGui::TableSetupColumn("id", ImGuiTableColumnFlags_WidthFixed, 44.0f);
            ImGui::TableSetupColumn("from", ImGuiTableColumnFlags_WidthFixed, 52.0f);      ImGui::TableSetupColumn("count", ImGuiTableColumnFlags_WidthStretch, 1.2f);
            ImGui::TableSetupColumn("Hz", ImGuiTableColumnFlags_WidthFixed, 48.0f);        ImGui::TableSetupColumn("age s", ImGuiTableColumnFlags_WidthFixed, 56.0f);
            ImGui::TableHeadersRow();
            for (const MsgStat* m : rows) {
                const double age = now_us > m->last_us ? (double)(now_us - m->last_us) * 1e-6 : 0.0;
                ImGui::TableNextRow();  ImGui::TableNextColumn();
                const bool sel = st.selected == m->id && st.selected_sys == (m->sysid << 8 | m->compid);
                if (ImGui::Selectable(mavinspect::name_of(m->id), sel, ImGuiSelectableFlags_SpanAllColumns)) { st.selected = m->id;  st.selected_sys = m->sysid << 8 | m->compid;  st.paused = false; }
                ImGui::TableNextColumn();  ImGui::Text("%u", (unsigned)m->id);
                ImGui::TableNextColumn();  ImGui::Text("%d/%d", m->sysid, m->compid);
                ImGui::TableNextColumn();  ImGui::Text("%ld", m->count);
                ImGui::TableNextColumn();  if (age > 2.5) ImGui::TextDisabled("-"); else ImGui::Text("%.1f", m->rate_hz);
                ImGui::TableNextColumn();  if (age > 2.5) ImGui::TextColored(gui::col().amber, "%.0f", age); else ImGui::Text("%.1f", age);
            }
            ImGui::EndTable();
        }
    }
    ImGui::End();

    gcsui::place("Fields", 0.38f, 0.55f, 1.0f, 1.0f);
    {
        const MsgStat* cur = nullptr;
        for (const MsgStat& m : link.msg_stats()) if (st.selected == m.id && st.selected_sys == (m.sysid << 8 | m.compid)) cur = &m;
        if (!cur) ImGui::TextDisabled("click a message above to see what is inside it");
        else {
            if (ImGui::Checkbox("pause (freeze these numbers)", &st.paused) && st.paused) st.frozen = *cur;
            const MsgStat& m = st.paused ? st.frozen : *cur;
            ImGui::SameLine();  ImGui::TextColored(gui::col().cyan, "%s", mavinspect::name_of(m.id));
            ImGui::SameLine();  ImGui::TextDisabled("id %u, from %d/%d, %d bytes, number %d", (unsigned)m.id, m.sysid, m.compid, m.len, m.seq);
            if (ImGui::BeginTable("##fld", 2, ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY)) {
                ImGui::TableSetupColumn("field", ImGuiTableColumnFlags_WidthFixed, 200.0f);  ImGui::TableSetupColumn("value");
                for (const auto& f : mavinspect::fields(m.id, m.payload.data(), m.payload.size())) {
                    ImGui::TableNextRow();  ImGui::TableNextColumn();  ImGui::TextDisabled("%s", f.first.c_str());
                    ImGui::TableNextColumn();  ImGui::TextUnformatted(f.second.c_str());
                }
                ImGui::TableNextRow();  ImGui::TableNextColumn();  ImGui::TextDisabled("raw bytes");
                ImGui::TableNextColumn();  ImGui::TextWrapped("%s", mavinspect::hex(m.payload.data(), m.payload.size(), 64).c_str());
                ImGui::EndTable();
            }
        }
    }
    ImGui::End();
}

}  // namespace mavui
