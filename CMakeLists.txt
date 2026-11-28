cmake_minimum_required(VERSION 3.20)

# Статическая CRT: exe запускается без vcredist
set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")

project(RadarViz3D LANGUAGES CXX)

if(NOT WIN32)
  message(FATAL_ERROR "RadarViz3D использует DirectX 11 и собирается только под Windows (MSVC).")
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# ---- Dear ImGui (скачивается при конфигурации) ----
include(FetchContent)
FetchContent_Declare(
  imgui
  GIT_REPOSITORY https://github.com/ocornut/imgui.git
  GIT_TAG        v1.91.4
  GIT_SHALLOW    TRUE
)
FetchContent_MakeAvailable(imgui)

add_library(imgui_lib STATIC
  ${imgui_SOURCE_DIR}/imgui.cpp
  ${imgui_SOURCE_DIR}/imgui_draw.cpp
  ${imgui_SOURCE_DIR}/imgui_tables.cpp
  ${imgui_SOURCE_DIR}/imgui_widgets.cpp
  ${imgui_SOURCE_DIR}/backends/imgui_impl_win32.cpp
  ${imgui_SOURCE_DIR}/backends/imgui_impl_dx11.cpp
)
target_include_directories(imgui_lib PUBLIC ${imgui_SOURCE_DIR} ${imgui_SOURCE_DIR}/backends)
target_link_libraries(imgui_lib PUBLIC d3d11 dxgi d3dcompiler dwmapi)

# ---- Приложение ----
add_executable(RadarViz3D WIN32
  src/main.cpp
  src/Renderer.cpp
  src/Scene.cpp
  src/Radar.cpp
)
target_compile_definitions(RadarViz3D PRIVATE NOMINMAX WIN32_LEAN_AND_MEAN _CRT_SECURE_NO_WARNINGS)
if(MSVC)
  target_compile_options(RadarViz3D PRIVATE /W3 /utf-8)
endif()
target_link_libraries(RadarViz3D PRIVATE imgui_lib)
