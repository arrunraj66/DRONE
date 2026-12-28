# tools/batch2_part5.py: changes for batch 2 (data only; tools/batch2.py applies them)
H = []
H.append(('gcs/data_page.h', r'''    ImGui::SetWindowFontScale(1.0f);
}
''', r'''    ImGui::SetWindowFontScale(1.0f);
}

// a small map: the start, home, the drone and its track. Right click: fly there, or make it home.
inline void map_tab(State& st, GcsLink& link, const VehicleState& s, const History& hist, bool ok) {
    double npd = 1, epd = 1, dn = 0, de = 0;
    if (s.have_home) { geo::metres_per_degree(s.home_lat_deg, npd, epd);  dn = (s.lat_deg - s.home_lat_deg) * npd;  de = (s.lon_deg - s.home_lon_deg) * epd; }
    if (ImPlot::BeginPlot("##datamap", ImVec2(-1, -1), ImPlotFlags_Equal | ImPlotFlags_NoMenus | ImPlotFlags_NoLegend | ImPlotFlags_NoMouseText)) {
        ImPlot::SetupAxes(nullptr, nullptr, ImPlotAxisFlags_NoHighlight, ImPlotAxisFlags_NoHighlight);
        ImPlot::SetupAxisLimits(ImAxis_X1, -40, 40, ImGuiCond_Once);  ImPlot::SetupAxisLimits(ImAxis_Y1, -40, 40, ImGuiCond_Once);
        if (!hist.t.empty()) ImPlot::PlotLine("track", hist.pe.data(), hist.pn.data(), (int)hist.t.size());
        const double zero = 0, hx = st.home_moved ? st.home_e : 0, hy = st.home_moved ? st.home_n : 0;
        ImPlot::PlotScatter("start", &zero, &zero, 1, ImPlotSpec(ImPlotProp_Marker, ImPlotMarker_Square, ImPlotProp_MarkerSize, 5.0f));
        ImPlot::PlotText("home", hx, hy, ImVec2(0, 14));
        ImPlot::PlotScatter("home", &hx, &hy, 1, ImPlotSpec(ImPlotProp_Marker, ImPlotMarker_Up, ImPlotProp_MarkerSize, 7.0f));
        if (s.have_home) ImPlot::PlotScatter("drone", &de, &dn, 1, ImPlotSpec(ImPlotProp_Marker, ImPlotMarker_Diamond, ImPlotProp_MarkerSize, 9.0f));
        if (ImPlot::IsPlotHovered() && ImGui::IsMouseClicked(1) && ok && s.have_home) {
            const ImPlotPoint m = ImPlot::GetPlotMousePos();
            st.click_n = (float)m.y;  st.click_e = (float)m.x;  ImGui::OpenPopup("##here");
        }
        if (ImGui::BeginPopup("##here")) {
            ImGui::TextDisabled("north %.0f  east %.0f", st.click_n, st.click_e);
            const double lat = s.home_lat_deg + st.click_n / npd, lon = s.home_lon_deg + st.click_e / epd;
            if (ImGui::Selectable("Fly here")) link.go_to(lat, lon);
            if (ImGui::Selectable("Set home here")) { link.set_home(lat, lon);  st.home_moved = true;  st.home_n = st.click_n;  st.home_e = st.click_e; }
            ImGui::EndPopup();
        }
        ImPlot::EndPlot();
    }
}
'''))
H.append(('gcs/data_page.h', r'''        if (ImGui::Button("Land", ImVec2(half, 34))) link.land();
        if (ImGui::Button("Hold position", ImVec2(full, 30))) link.hold_position();
        ImGui::SetNextItemWidth(std::max(80.0f, half));  ImGui::InputFloat("north m", &st.goto_n, 1.0f, 10.0f, "%.0f");
        ImGui::SetNextItemWidth(std::max(80.0f, half));  ImGui::InputFloat("east m", &st.goto_e, 1.0f, 10.0f, "%.0f");
        if (ImGui::Button("Fly to that spot", ImVec2(full, 30)) && s.have_home) {
            // (0, 0) is the drone's own start; the command carries a latitude and longitude, like every MAVLink ground station
''', r'''        if (ImGui::Button("Land", ImVec2(half, 34))) link.land();
        if (ImGui::Button("Hold position", ImVec2(half, 30))) link.hold_position();
        ImGui::SameLine();  if (ImGui::Button("Return home", ImVec2(half, 30))) link.return_home();
        ImGui::SetNextItemWidth(std::max(80.0f, half));  ImGui::InputFloat("north m", &st.goto_n, 1.0f, 10.0f, "%.0f");
        ImGui::SetNextItemWidth(std::max(80.0f, half));  ImGui::InputFloat("east m", &st.goto_e, 1.0f, 10.0f, "%.0f");
        if (ImGui::Button("Release load", ImVec2(half, 30))) link.release_load();
        ImGui::SameLine();
        if (ImGui::Button("Fly to that spot", ImVec2(half, 30)) && s.have_home) {
            // (0, 0) is the drone's own start; the command carries a latitude and longitude, like every MAVLink ground station
'''))
H.append(('gcs/data_page.h', r'''    // ---------------- messages ----------------
    gcsui::place("Messages", 0.72f, qf, 1.0f, mid);
    {
        for (auto& l : link.log()) ImGui::TextWrapped("%s", l.c_str());
        if (ImGui::GetScrollY() >= ImGui::GetScrollMaxY() - 5) ImGui::SetScrollHereY(1.0f);
    }
''', r'''    // ---------------- messages ----------------
    gcsui::place("Map and messages", 0.72f, qf, 1.0f, mid);
    if (ImGui::BeginTabBar("##mm")) {
        if (ImGui::BeginTabItem("Map")) { map_tab(st, link, s, hist, ok);  ImGui::EndTabItem(); }
        if (ImGui::BeginTabItem("Messages")) {
            ImGui::BeginChild("##log");
            for (auto& l : link.log()) ImGui::TextWrapped("%s", l.c_str());
            if (ImGui::GetScrollY() >= ImGui::GetScrollMaxY() - 5) ImGui::SetScrollHereY(1.0f);
            ImGui::EndChild();
            ImGui::EndTabItem();
        }
        ImGui::EndTabBar();
    }
'''))
H.append(('gcs/instruments.h', r'''const char* command_words(int c) {
    switch (c) { case 400: return "arm / disarm";  case 22: return "take off";  case 21: return "land";  case 245: return "save numbers";  case 17: return "hold position";  case 192: return "fly to a spot";  case 300: return "start mission"; }
    return "command";
''', r'''const char* command_words(int c) {
    switch (c) { case 400: return "arm / disarm";  case 22: return "take off";  case 21: return "land";  case 245: return "save numbers";  case 17: return "hold position";  case 192: return "fly to a spot";  case 300: return "start mission";
                  case 20: return "return home";  case 179: return "set home";  case 211: return "release load"; }
    return "command";
'''))
H.append(('tools/sitl.cpp', r'''    auto last = clk::now();  double owed = 0, sim_t = 0;
    while (!g_stop && sim_t < seconds) {
''', r'''    auto last = clk::now();  double owed = 0, sim_t = 0;
    long released = 0;
    while (!g_stop && sim_t < seconds) {
'''))
H.append(('tools/sitl.cpp', r'''            mav.service(flight, hal, extras_from_sim(hal, home, qp));
        }
''', r'''            mav.service(flight, hal, extras_from_sim(hal, home, qp));
            if (flight.release_serial() != released) { released = flight.release_serial();  std::printf("sitl: LOAD RELEASED at %.1f m, north %.1f, east %.1f\n", -hal.sim().s.pos.z, hal.sim().s.pos.x, hal.sim().s.pos.y);  std::fflush(stdout); }
        }
'''))
H.append(('CMakeLists.txt', r'''quad_test(test_patterns)    # flight patterns and the simulation clock
''', r'''quad_test(test_patterns)    # flight patterns and the simulation clock

quad_test(test_batch2 hal_sim flight mavlink_link)   # mission actions, rally points, no-go shapes
'''))
H.append(('firmware/Makefile', r'''.PHONY: hitl hitl-flash
''', r'''.PHONY: hitl hitl-flash

# rebuild an object when a header it includes changes (without this, old objects can disagree about sizes)
COMMON += -MMD -MP
-include $(wildcard build/*.d)
'''))
