// plots.h: the sensor graphs, drawn with ImPlot instead of by hand (piece 37). Axes, numbers, a legend and
// hovering all come free; the old hand-drawn boxes had none of that.
#pragma once
#include "gui.h"
#include "implot.h"

namespace gui {

inline void plots_init() { ImPlot::CreateContext(); }
inline void plots_shutdown() { ImPlot::DestroyContext(); }

// Colours and shapes for the plots, to match the rest of the panels.
inline void plots_theme() {
    ImPlotStyle& s = ImPlot::GetStyle();
    s.PlotPadding = ImVec2(8, 4);
    s.LabelPadding = ImVec2(4, 3);
    ImVec4* c = s.Colors;
    c[ImPlotCol_FrameBg]    = ImVec4(0, 0, 0, 0);                  // the panel behind it already has a colour
    c[ImPlotCol_PlotBg]     = ImVec4(0.00f, 0.03f, 0.05f, 0.85f);
    c[ImPlotCol_PlotBorder] = ImVec4(col().cyan.x, col().cyan.y, col().cyan.z, 0.35f);
    c[ImPlotCol_AxisGrid]   = ImVec4(col().cyan.x, col().cyan.y, col().cyan.z, 0.14f);
    c[ImPlotCol_AxisText]   = ImVec4(0.55f, 0.80f, 0.85f, 1.00f);
    c[ImPlotCol_LegendBg]   = ImVec4(0.02f, 0.08f, 0.11f, 0.85f);
    c[ImPlotCol_LegendBorder] = ImVec4(col().cyan.x, col().cyan.y, col().cyan.z, 0.30f);
}

// One graph: time along the bottom, the last `window_s` seconds, two lines.
// `name_truth` is the thing itself, `name_reading` is what the sensor says about it.
// The three float pointers point into whatever array of points the viewer already keeps: `stride` is how
// many bytes apart two neighbouring points are, so nothing has to be copied or repacked to draw it.
inline void sensor_plot(const char* title, const float* t, const float* truth, const float* reading,
                        int n, int stride, double now_s, double window_s,
                        double lo, double hi, const char* unit,
                        const char* name_truth, const char* name_reading,
                        ImVec4 colour_truth, ImVec4 colour_reading, float height = 150) {
    if (!ImPlot::BeginPlot(title, ImVec2(-FLT_MIN, height), ImPlotFlags_NoMouseText)) return;
    ImPlot::SetupAxes("s", unit, ImPlotAxisFlags_NoHighlight, ImPlotAxisFlags_NoHighlight);
    ImPlot::SetupAxisLimits(ImAxis_X1, std::max(0.0, now_s - window_s), std::max(window_s, now_s), ImGuiCond_Always);
    ImPlot::SetupAxisLimits(ImAxis_Y1, lo, hi, ImGuiCond_Always);
    ImPlot::SetupLegend(ImPlotLocation_NorthEast, ImPlotLegendFlags_Outside);
    if (n > 0) {
        ImPlotSpec a;  a.LineColor = colour_truth;    a.LineWeight = 2.4f;  a.Stride = stride;
        ImPlotSpec b;  b.LineColor = colour_reading;  b.LineWeight = 1.6f;  b.Stride = stride;
        ImPlot::PlotLine(name_truth, t, truth, n, a);
        ImPlot::PlotLine(name_reading, t, reading, n, b);
    }
    ImPlot::EndPlot();
}

}  // namespace gui
