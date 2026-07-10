cmake_minimum_required(VERSION 3.16)
project(lopFBT LANGUAGES CXX)

# ── C++17 Standard Baseline ─────────────────────────────────────────────
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# ── Locate vcpkg-managed raylib ─────────────────────────────────────────
find_package(raylib CONFIG REQUIRED)

# ── Executable Target ───────────────────────────────────────────────────
add_executable(lopFBT
    src/main.cpp
)

# ── Link raylib ─────────────────────────────────────────────────────────
target_link_libraries(lopFBT PRIVATE raylib)

# ── Platform Guard: Windows Socket Library (UDP pipeline) ────────────────
if(WIN32)
    target_link_libraries(lopFBT PRIVATE ws2_32)
endif()