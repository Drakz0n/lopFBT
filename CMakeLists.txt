cmake_minimum_required(VERSION 3.16)
project(lopFBT LANGUAGES CXX)

# C++17 Standard Baseline
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Locate vcpkg-managed dependencies (manifest mode)
# Requires CMAKE_TOOLCHAIN_FILE pointing to vcpkg.cmake at configure time:
#   cmake -B build -S . -DCMAKE_TOOLCHAIN_FILE=<vcpkg>/scripts/buildsystems/vcpkg.cmake
find_package(glfw3 CONFIG REQUIRED)
find_package(glad CONFIG REQUIRED)
find_package(glm CONFIG REQUIRED)
find_package(imgui CONFIG REQUIRED)

# Executable Target
add_executable(lopFBT
    src/main.cpp
    src/udp_listener.cpp
)

# Include directories
target_include_directories(lopFBT PRIVATE src)

# Link libraries
target_link_libraries(lopFBT PRIVATE glfw glad::glad glm::glm imgui::imgui)

# Platform Guard: Windows Socket Library (UDP pipeline) + OpenGL
if(WIN32)
    target_link_libraries(lopFBT PRIVATE ws2_32 winmm opengl32)
endif()

# Compiler warnings (production-grade)
if(MSVC)
    target_compile_options(lopFBT PRIVATE /W3 /permissive-)
else()
    target_compile_options(lopFBT PRIVATE -Wall -Wextra -Wpedantic)
endif()

# Output binary name
set_target_properties(lopFBT PROPERTIES OUTPUT_NAME "frankentracker")
