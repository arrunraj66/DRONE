#!/usr/bin/env python3
# piece 30a: add Dear ImGui (step 1). Safe: changes nothing unless every old text is found exactly once.
import sys, shutil, os
def patch(path, edits, tag="bak_piece30a"):
    s = open(path).read()
    if "gui::init(win)" in s or "imgui_lib" in s:
        print(path, ": already applied, skipped"); return
    for old, new in edits:
        n = s.count(old)
        if n != 1:
            print(path, ": expected 1 match, found", n, "for:", old[:50].replace("\n", " ")); sys.exit(1)
    for old, new in edits: s = s.replace(old, new)
    shutil.copy(path, path + "." + tag)
    open(path, "w").write(s)
    print(path, ": patched (backup", path + "." + tag + ")")

patch("CMakeLists.txt", [
 ("find_library(GLFW_LIB glfw)\nfind_package(OpenGL)\n",
  "find_library(GLFW_LIB glfw)\nfind_package(OpenGL)\n"
  "# piece 30a: Dear ImGui, copied into third_party/imgui (MIT licence). Warnings off: it is not our code.\n"
  "if(GLFW_LIB AND OpenGL_FOUND AND EXISTS ${CMAKE_SOURCE_DIR}/third_party/imgui/imgui.cpp)\n"
  "  add_library(imgui_lib STATIC third_party/imgui/imgui.cpp third_party/imgui/imgui_draw.cpp\n"
  "              third_party/imgui/imgui_tables.cpp third_party/imgui/imgui_widgets.cpp\n"
  "              third_party/imgui/backends/imgui_impl_glfw.cpp third_party/imgui/backends/imgui_impl_opengl2.cpp)\n"
  "  target_include_directories(imgui_lib PUBLIC third_party/imgui third_party/imgui/backends)\n"
  "  target_compile_options(imgui_lib PRIVATE -w)\n"
  "  target_link_libraries(imgui_lib PUBLIC ${GLFW_LIB} OpenGL::GL)\n"
  "endif()\n"),
 ("  target_link_libraries(flight_viewer hal_sim flight ${GLFW_LIB} OpenGL::GL)\n",
  "  target_link_libraries(flight_viewer hal_sim flight ${GLFW_LIB} OpenGL::GL imgui_lib)\n"
  "  target_compile_definitions(flight_viewer PRIVATE FONT_PATH=\\\"${CMAKE_SOURCE_DIR}/assets/fonts/Roboto-Medium.ttf\\\")\n"),
])
patch("viewer/flight_viewer.cpp", [
 ('#include "menu.h"\n', '#include "menu.h"\n#include "gui.h"\n'),
 ("    glEnable(GL_DEPTH_TEST);\n\n    Camera cam;",
  "    glEnable(GL_DEPTH_TEST);\n    gui::init(win);                                 // the new panels (Dear ImGui)\n\n    Camera cam;"),
 ("        if (menu.visible) menu.draw(w, h);              // the sensor menu, on top of everything\n",
  "        if (menu.visible) menu.draw(w, h);              // the sensor menu, on top of everything\n"
  "        gui::frame_begin();                             // the new panels go over the old menu\n"
  "        gui::hello_panel();\n"
  "        gui::frame_end();\n"),
 ("    glfwTerminate();\n    return 0;\n}", "    gui::shutdown();\n    glfwTerminate();\n    return 0;\n}"),
])
