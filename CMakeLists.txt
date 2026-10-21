cmake_minimum_required(VERSION 3.20)
project(Trails LANGUAGES CXX)

# ---------------------------------------------------------------------------
# Trails - downhill bike park. C++17 / GLFW / OpenGL 3.3 core / glm.
# ---------------------------------------------------------------------------

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

# Static CRT so the game ships as a single self-contained .exe later on.
set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY_DEBUG "${CMAKE_BINARY_DIR}/bin")
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY_RELEASE "${CMAKE_BINARY_DIR}/bin")

# ---------------------------------------------------------------------------
# Dependencies (fetched and built from source, no vcpkg/system install needed)
# ---------------------------------------------------------------------------
include(FetchContent)

set(GLFW_BUILD_DOCS OFF CACHE BOOL "" FORCE)
set(GLFW_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(GLFW_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(GLFW_INSTALL OFF CACHE BOOL "" FORCE)

FetchContent_Declare(glfw
  URL https://github.com/glfw/glfw/archive/refs/tags/3.4.zip
  DOWNLOAD_EXTRACT_TIMESTAMP ON
)
FetchContent_Declare(glm
  URL https://github.com/g-truc/glm/archive/refs/tags/1.0.1.zip
  DOWNLOAD_EXTRACT_TIMESTAMP ON
)
FetchContent_MakeAvailable(glfw glm)

# ---------------------------------------------------------------------------
# Game executable
# ---------------------------------------------------------------------------
# NOTE: deliberately NOT a WIN32 subsystem exe yet, so the console stays
# available for --selftest output and crash logs. Swapped for the installer
# build in a later milestone.
add_executable(Trails
  main.cpp
  src/core/math_utils.cpp
  src/render/gl_core.cpp
  src/render/shader.cpp
  src/render/mesh.cpp
  src/render/renderer.cpp
  src/world/terrain.cpp
  src/world/environment.cpp
  src/bike/bike_model.cpp
  src/bike/bike.cpp
  src/camera/chase_camera.cpp
  src/input/input.cpp
  src/app/app.cpp
)

target_include_directories(Trails PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/src")
target_link_libraries(Trails PRIVATE glfw glm::glm opengl32)

if(MSVC)
  target_compile_options(Trails PRIVATE /W4 /permissive- /MP /utf-8 /EHsc)
  target_compile_definitions(Trails PRIVATE
    _CRT_SECURE_NO_WARNINGS
    NOMINMAX
    WIN32_LEAN_AND_MEAN
    _USE_MATH_DEFINES
  )
endif()
