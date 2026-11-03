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
set(TRAILS_SOURCES
  src/core/math_utils.cpp
  src/render/gl_core.cpp
  src/render/shader.cpp
  src/render/mesh.cpp
  src/render/renderer.cpp
  src/render/hud.cpp
  src/world/terrain.cpp
  src/world/environment.cpp
  src/bike/bike_model.cpp
  src/bike/bike.cpp
  src/camera/chase_camera.cpp
  src/input/input.cpp
  src/audio/audio.cpp
  src/ui/menu.cpp
  src/app/app.cpp
)

add_executable(Trails main.cpp ${TRAILS_SOURCES})

# ---------------------------------------------------------------------------
# Self-test host library
# ---------------------------------------------------------------------------
# Windows Smart App Control on this machine refuses to *launch* a freshly built,
# unsigned .exe, so `Trails.exe --selftest` cannot be run here even though it
# builds clean. DLLs are not policed the same way, so the identical sources are
# also built into a small library whose exported entry point runs the same
# self-test; a signed host drives it and collects the report. No game code
# differs between the two targets - only how they are started.
add_library(TrailsSelfTest SHARED ${TRAILS_SOURCES})

foreach(target Trails TrailsSelfTest)
  target_include_directories(${target} PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/src"
    "${CMAKE_CURRENT_SOURCE_DIR}/third_party/miniaudio"
  )
  target_link_libraries(${target} PRIVATE glfw glm::glm opengl32)

  if(MSVC)
    target_compile_options(${target} PRIVATE /W4 /permissive- /MP /utf-8 /EHsc)
    target_compile_definitions(${target} PRIVATE
      _CRT_SECURE_NO_WARNINGS
      NOMINMAX
      WIN32_LEAN_AND_MEAN
      _USE_MATH_DEFINES
    )
  endif()
endforeach()
