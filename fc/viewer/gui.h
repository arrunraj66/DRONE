// gui.h: the modern panels (Dear ImGui). Step 1: start it, load a real font, show one small panel.
#pragma once
#include <GLFW/glfw3.h>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>
#include "imgui.h"
#include "imgui_internal.h"
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl2.h"

#ifndef FONT_PATH
#define FONT_PATH "../assets/fonts/Roboto-Medium.ttf"
#endif

namespace gui {

// The look: a "sci-fi cockpit" style. Near-black glass panels, thin cyan edges, square corners, cyan for data, amber for caution, red for danger.
// The fonts (Rajdhani for text, Orbitron for big numbers, Share Tech Mono for readouts) are optional: tools/get_assets.sh downloads them
// into assets/fonts. Without them the program falls back to Roboto and still works.
struct Colours {
    ImVec4 cyan{0.25f, 0.95f, 1.00f, 1.0f}, cyan_dim{0.10f, 0.45f, 0.52f, 1.0f}, amber{1.00f, 0.71f, 0.20f, 1.0f},
           red{1.00f, 0.25f, 0.30f, 1.0f}, green{0.30f, 1.00f, 0.65f, 1.0f}, text{0.82f, 0.95f, 0.98f, 1.0f};
};
inline const Colours& col() { static Colours c;  return c; }
struct Fonts { ImFont* body = nullptr;  ImFont* title = nullptr;  ImFont* mono = nullptr;  float scale = 1; };
inline Fonts& fonts() { static Fonts f;  return f; }

// Page transitions (pages.h) slide every panel sideways and fade it. The panels read these two numbers, so none of them knows about pages.
inline float& slide_dx() { static float v = 0;  return v; }
inline float& rail_w() { static float v = 0;  return v; }       // width of the side rail now; panels on the left start to its right
struct WinAlpha { const char* name;  float a; };
inline std::vector<WinAlpha>& win_alphas() { static std::vector<WinAlpha> v;  return v; }
inline float alpha_of(const char* name) { for (const WinAlpha& w : win_alphas()) if (std::strcmp(w.name, name) == 0) return w.a;  return 1.0f; }

inline void theme(float scale) {
    ImGuiStyle& st = ImGui::GetStyle();
    st.WindowRounding = 0;  st.FrameRounding = 1;  st.GrabRounding = 1;  st.ChildRounding = 0;  st.PopupRounding = 0;  st.TabRounding = 0;
    st.WindowPadding = ImVec2(14, 10);  st.FramePadding = ImVec2(8, 4);  st.ItemSpacing = ImVec2(8, 7);
    st.WindowBorderSize = 1;  st.FrameBorderSize = 1;  st.GrabMinSize = 10;
    st.WindowTitleAlign = ImVec2(0.0f, 0.5f);  st.SeparatorTextBorderSize = 1;  st.ScrollbarSize = 10;
    ImVec4* c = st.Colors;
    const Colours& k = col();
    auto a = [](ImVec4 v, float al) { v.w = al;  return v; };
    c[ImGuiCol_WindowBg]       = ImVec4(0.015f, 0.035f, 0.050f, 0.78f);     // glass: the 3D world shows through
    c[ImGuiCol_PopupBg]        = ImVec4(0.02f, 0.05f, 0.07f, 0.96f);
    c[ImGuiCol_Border]         = a(k.cyan, 0.38f);
    c[ImGuiCol_Text]           = k.text;
    c[ImGuiCol_TextDisabled]   = ImVec4(0.40f, 0.62f, 0.68f, 1.00f);
    c[ImGuiCol_TitleBg]        = ImVec4(0.02f, 0.10f, 0.13f, 0.90f);
    c[ImGuiCol_TitleBgActive]  = ImVec4(0.03f, 0.18f, 0.23f, 0.95f);
    c[ImGuiCol_TitleBgCollapsed] = ImVec4(0.02f, 0.10f, 0.13f, 0.70f);
    c[ImGuiCol_FrameBg]        = ImVec4(0.02f, 0.10f, 0.13f, 0.85f);
    c[ImGuiCol_FrameBgHovered] = ImVec4(0.04f, 0.20f, 0.26f, 0.90f);
    c[ImGuiCol_FrameBgActive]  = ImVec4(0.05f, 0.28f, 0.35f, 0.95f);
    c[ImGuiCol_SliderGrab]     = k.cyan;
    c[ImGuiCol_SliderGrabActive] = ImVec4(0.70f, 1.00f, 1.00f, 1.00f);
    c[ImGuiCol_Button]         = ImVec4(0.03f, 0.18f, 0.23f, 0.90f);
    c[ImGuiCol_ButtonHovered]  = ImVec4(0.05f, 0.34f, 0.42f, 0.95f);
    c[ImGuiCol_ButtonActive]   = a(k.cyan, 0.85f);
    c[ImGuiCol_Header]         = ImVec4(0.03f, 0.18f, 0.23f, 0.90f);
    c[ImGuiCol_HeaderHovered]  = ImVec4(0.05f, 0.34f, 0.42f, 0.95f);
    c[ImGuiCol_HeaderActive]   = a(k.cyan, 0.60f);
    c[ImGuiCol_CheckMark]      = k.cyan;
    c[ImGuiCol_Separator]      = a(k.cyan, 0.25f);
    c[ImGuiCol_ScrollbarBg]    = ImVec4(0, 0, 0, 0.25f);
    c[ImGuiCol_ScrollbarGrab]  = a(k.cyan, 0.45f);
    c[ImGuiCol_PlotLines]      = k.cyan;
    c[ImGuiCol_PlotHistogram]  = k.cyan;
    st.ScaleAllSizes(scale);                     // bigger screens: spacing grows with the font
}

// Thin bright corner brackets on every panel, drawn in one go at the end of the frame (so no panel needs to know about them).
inline void decorate_windows() {
    ImGuiContext& g = *ImGui::GetCurrentContext();
    ImDrawList* dl = ImGui::GetForegroundDrawList();
    const float s = fonts().scale, L = 14 * s, th = 2.0f;
    for (ImGuiWindow* w : g.Windows) {
        if (!w->WasActive || w->Hidden || (w->Flags & (ImGuiWindowFlags_ChildWindow | ImGuiWindowFlags_Tooltip | ImGuiWindowFlags_Popup))) continue;
        if (w->Name[0] == '#' || std::strncmp(w->Name, "Debug", 5) == 0 || std::strncmp(w->Name, "WindowOverViewport", 18) == 0) continue;
        ImVec4 cc = col().cyan;  cc.w = alpha_of(w->Name);
        const ImU32 c1 = ImGui::ColorConvertFloat4ToU32(cc);
        const ImVec2 a = w->Pos, b(w->Pos.x + w->Size.x, w->Pos.y + w->Size.y);
        dl->AddLine(a, ImVec2(a.x + L, a.y), c1, th);  dl->AddLine(a, ImVec2(a.x, a.y + L), c1, th);
        dl->AddLine(ImVec2(b.x, a.y), ImVec2(b.x - L, a.y), c1, th);  dl->AddLine(ImVec2(b.x, a.y), ImVec2(b.x, a.y + L), c1, th);
        dl->AddLine(ImVec2(a.x, b.y), ImVec2(a.x + L, b.y), c1, th);  dl->AddLine(ImVec2(a.x, b.y), ImVec2(a.x, b.y - L), c1, th);
        dl->AddLine(b, ImVec2(b.x - L, b.y), c1, th);  dl->AddLine(b, ImVec2(b.x, b.y - L), c1, th);
    }
}

// call once, after the window and its OpenGL context exist
inline bool init(GLFWwindow* win) {
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGuiIO& io = ImGui::GetIO();
    io.IniFilename = nullptr;                    // do not write imgui.ini next to the program
    float sx = 1, sy = 1;
    glfwGetWindowContentScale(win, &sx, &sy);    // 1.0 on a normal screen, 2.0 on a high-density one
    if (sx < 1) sx = 1;
    std::string dir = FONT_PATH;                 // the folder of the fonts: the same as the folder of the Roboto file
    dir = dir.substr(0, dir.find_last_of('/') + 1);
    Fonts& F = fonts();  F.scale = sx;
    auto load = [&](const std::string& path, float px) -> ImFont* {                // ImGui stops the program on a missing file, so look first
        FILE* f = std::fopen(path.c_str(), "rb");
        if (!f) return nullptr;
        std::fclose(f);
        return io.Fonts->AddFontFromFileTTF(path.c_str(), px);
    };
    F.body = load(dir + "Rajdhani-Medium.ttf", 20.0f * sx);
    if (!F.body) F.body = load(FONT_PATH, 17.0f * sx);                              // no Rajdhani downloaded yet: the old font
    if (!F.body) std::fprintf(stderr, "gui: cannot load font %s (using the small built-in one)\n", FONT_PATH);
    F.title = load(dir + "Orbitron[wght].ttf", 16.0f * sx);
    F.mono  = load(dir + "ShareTechMono-Regular.ttf", 15.0f * sx);
    if (!F.title) F.title = F.body;
    if (!F.mono) F.mono = F.body;
    theme(sx);
    ImGui_ImplGlfw_InitForOpenGL(win, true);     // true: let ImGui watch the mouse and keys too
    ImGui_ImplOpenGL2_Init();                    // draws with the same old fixed-function OpenGL as our viewer
    return true;
}

inline void frame_begin() {                      // call at the start of each frame's gui drawing
    win_alphas().clear();
    ImGui_ImplOpenGL2_NewFrame();
    ImGui_ImplGlfw_NewFrame();
    ImGui::NewFrame();
}

// The one way every panel opens: fixed width (grows with the screen scale), height from the content, slid by the page transition.
// `pos` is a point of the screen and `pivot` says which point of the panel sits there (0,0 = top left, 1,0 = top right, 0.5,0 = top middle).
inline bool panel_begin(const char* name, ImVec2 pos, ImVec2 pivot, float width, ImGuiWindowFlags extra = 0) {
    win_alphas().push_back({name, ImGui::GetStyle().Alpha});
    ImGui::SetNextWindowPos(ImVec2(pos.x + slide_dx() + rail_w() * (1.0f - pivot.x), pos.y), ImGuiCond_Always, pivot);
    ImGui::SetNextWindowSize(ImVec2(width * fonts().scale, 0), ImGuiCond_Always);
    return ImGui::Begin(name, nullptr, ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoCollapse | extra);
}
inline float top_margin() { return 56.0f * fonts().scale; }     // the navigation bar lives above this line

// the step-1 panel: only proves that the font and the window work
inline void hello_panel() {
    const ImGuiIO& io = ImGui::GetIO();
    ImGui::SetNextWindowPos(ImVec2(io.DisplaySize.x - 16, 16), ImGuiCond_Always, ImVec2(1, 0));
    ImGui::SetNextWindowSize(ImVec2(300, 0), ImGuiCond_Always);
    ImGui::Begin("Vehicle", nullptr, ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoCollapse);
    ImGui::TextDisabled("Step 1: new panel works");
    ImGui::Separator();
    ImGui::Text("Thrust / weight   4.57");
    ImGui::Text("Hover throttle    46.8 %%");
    ImGui::Text("Frame rate        %.0f fps", io.Framerate);
    ImGui::End();
}

inline void frame_end() {                        // call last, just before glfwSwapBuffers
    decorate_windows();
    ImGui::Render();
    ImGui_ImplOpenGL2_RenderDrawData(ImGui::GetDrawData());
}

inline void shutdown() {
    ImGui_ImplOpenGL2_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImGui::DestroyContext();
}

}  // namespace gui
