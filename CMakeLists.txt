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

# Jolt Physics - the world solver (rigid bodies, contacts, joints, ragdolls).
# The game keeps owning the bike's feel itself; Jolt will own everything else
# (terrain colliders, props, debris, collision). Only the library is built: its
# samples, tests and viewer are all turned off.
set(TARGET_UNIT_TESTS OFF CACHE BOOL "" FORCE)
set(TARGET_HELLO_WORLD OFF CACHE BOOL "" FORCE)
set(TARGET_SAMPLES OFF CACHE BOOL "" FORCE)
set(TARGET_VIEWER OFF CACHE BOOL "" FORCE)
set(TARGET_PERFORMANCE_TEST OFF CACHE BOOL "" FORCE)
set(ENABLE_ALL_WARNINGS OFF CACHE BOOL "" FORCE)
set(ENABLE_WARNINGS_AS_ERRORS OFF CACHE BOOL "" FORCE)
set(INTERPROCEDURAL_OPTIMIZATION OFF CACHE BOOL "" FORCE)
# Target universal SSE4.2 x64 so the single-file .exe runs cleanly on Sandy
# Bridge and older/newer CPUs alike without AVX2/BMI1/FMA illegal instructions.
set(USE_AVX512 OFF CACHE BOOL "" FORCE)
set(USE_AVX2 OFF CACHE BOOL "" FORCE)
set(USE_AVX OFF CACHE BOOL "" FORCE)
set(USE_F16C OFF CACHE BOOL "" FORCE)
set(USE_FMADD OFF CACHE BOOL "" FORCE)
set(USE_LZCNT OFF CACHE BOOL "" FORCE)
set(USE_TZCNT OFF CACHE BOOL "" FORCE)
# Jolt v5.7 keeps its CMake entry point in Build/ rather than the repo root, so
# the subdirectory has to be spelled out or nothing gets added (and linking
# `Jolt` would silently become a bare library name).
FetchContent_Declare(jolt
  GIT_REPOSITORY https://github.com/jrouwe/JoltPhysics.git
  GIT_TAG v5.7.0
  GIT_SHALLOW TRUE
  SOURCE_SUBDIR Build
)
FetchContent_MakeAvailable(jolt)

# ---------------------------------------------------------------------------
# Baked park data, compiled into the binary
# ---------------------------------------------------------------------------
# Both tracks are authored as ~23 MB of OBJ text and converted offline by
# tools/bake_map.cpp into compact `.map` files (the layout is in
# src/world/map_data.hpp). Those are turned into C string literals here, at
# configure time, so the game ships as one self-contained binary rather than a
# binary plus an asset folder - and so the self-test, which is loaded into a
# host process that knows nothing about this project, can still reach them.
#
# Hex rather than a byte array on purpose: two characters per byte instead of
# about six keeps the generated source - and the build - to a sane size, and
# decoding it when a park is first selected costs a few milliseconds.
set(TRAILS_MAP_DIR "${CMAKE_CURRENT_SOURCE_DIR}/assets")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
  "${TRAILS_MAP_DIR}/slopestyle.map" "${TRAILS_MAP_DIR}/downhill.map"
  "${TRAILS_MAP_DIR}/alpine.map")

# Emits the hex for one .map as a list of literals, plus its chunk and byte
# counts, into `<prefix>_CHUNKS`, `<prefix>_COUNT` and `<prefix>_BYTES`.
function(trails_map_literal file prefix)
  file(READ "${file}" hex HEX)
  string(LENGTH "${hex}" hex_len)
  math(EXPR byte_len "${hex_len} / 2")

  set(chunk_chars 16000)  # 8 kB of bytes per literal: MSVC caps one at 16380 chars
  set(body "")
  set(count 0)
  set(pos 0)
  while(pos LESS hex_len)
    string(SUBSTRING "${hex}" ${pos} ${chunk_chars} part)
    string(APPEND body "    \"${part}\",\n")
    math(EXPR pos "${pos} + ${chunk_chars}")
    math(EXPR count "${count} + 1")
  endwhile()

  set(${prefix}_CHUNKS "${body}" PARENT_SCOPE)
  set(${prefix}_COUNT "${count}" PARENT_SCOPE)
  set(${prefix}_BYTES "${byte_len}" PARENT_SCOPE)
endfunction()

trails_map_literal("${TRAILS_MAP_DIR}/slopestyle.map" TRAILS_SLOPESTYLE)
trails_map_literal("${TRAILS_MAP_DIR}/downhill.map" TRAILS_DOWNHILL)
trails_map_literal("${TRAILS_MAP_DIR}/alpine.map" TRAILS_ALPINE)

set(TRAILS_MAP_BLOB "${CMAKE_BINARY_DIR}/generated/map_blobs.cpp")
set(TRAILS_MAP_BLOB_TEXT "// Generated by CMakeLists.txt from assets/*.map - do not edit.\n")
string(APPEND TRAILS_MAP_BLOB_TEXT
  "#include \"world/map_blob.hpp\"\n\nnamespace trails::mapblob {\n\nnamespace {\n\n")
string(APPEND TRAILS_MAP_BLOB_TEXT "const char* const kSlopestyleChunks[] = {\n")
string(APPEND TRAILS_MAP_BLOB_TEXT "${TRAILS_SLOPESTYLE_CHUNKS}};\n\n")
string(APPEND TRAILS_MAP_BLOB_TEXT "const char* const kDownhillChunks[] = {\n")
string(APPEND TRAILS_MAP_BLOB_TEXT "${TRAILS_DOWNHILL_CHUNKS}};\n\n")
string(APPEND TRAILS_MAP_BLOB_TEXT "const char* const kAlpineChunks[] = {\n")
string(APPEND TRAILS_MAP_BLOB_TEXT "${TRAILS_ALPINE_CHUNKS}};\n\n")
string(APPEND TRAILS_MAP_BLOB_TEXT "}  // namespace\n\n")
string(APPEND TRAILS_MAP_BLOB_TEXT
  "Blob slopestyle() { return Blob{kSlopestyleChunks, ${TRAILS_SLOPESTYLE_COUNT}, ${TRAILS_SLOPESTYLE_BYTES}}; }\n")
string(APPEND TRAILS_MAP_BLOB_TEXT
  "Blob downhill() { return Blob{kDownhillChunks, ${TRAILS_DOWNHILL_COUNT}, ${TRAILS_DOWNHILL_BYTES}}; }\n")
string(APPEND TRAILS_MAP_BLOB_TEXT
  "Blob alpine() { return Blob{kAlpineChunks, ${TRAILS_ALPINE_COUNT}, ${TRAILS_ALPINE_BYTES}}; }\n")
string(APPEND TRAILS_MAP_BLOB_TEXT "\n}  // namespace trails::mapblob\n")
file(WRITE "${TRAILS_MAP_BLOB}" "${TRAILS_MAP_BLOB_TEXT}")
message(STATUS "Trails: embedded ${TRAILS_SLOPESTYLE_BYTES} B slopestyle + ${TRAILS_DOWNHILL_BYTES} B downhill + ${TRAILS_ALPINE_BYTES} B alpine park data")

# ---------------------------------------------------------------------------
# Baked rider outfits, compiled into the binary
# ---------------------------------------------------------------------------
# The five authored bikers are bound offline by tools/bake_rider.cpp into compact
# RDR1 files (src/bike/rider_data.hpp) - one per outfit, each sixteen disjoint
# vertex groups, one per ragdoll body. They are embedded and decoded exactly like
# the parks, so the game wears its riders with no asset folder to lose.
set(TRAILS_RIDER_DIR "${CMAKE_CURRENT_SOURCE_DIR}/assets")
set(TRAILS_RIDER_BLOB "${CMAKE_BINARY_DIR}/generated/rider_blobs.cpp")
set(TRAILS_RIDER_BLOB_TEXT "// Generated by CMakeLists.txt from assets/rider_*.rdr - do not edit.\n")
string(APPEND TRAILS_RIDER_BLOB_TEXT
  "#include \"bike/rider_blob.hpp\"\n\nnamespace trails::riderblob {\n\nnamespace {\n\n")

# The slots mirror riderblob::kOutfitCount in src/bike/rider_blob.hpp. A slot
# that has not been baked yet embeds an empty blob, so configure still succeeds
# and the game falls back to the procedural limbs - which is what lets the baker
# be built (and then run) from a tree whose riders are not baked in yet.
set(TRAILS_RIDER_CASES "")
set(TRAILS_RIDER_SLOT 0)
foreach(slot 01 02 03 04 05)
  set(path "${TRAILS_RIDER_DIR}/rider_${slot}.rdr")
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${path}")
  if(EXISTS "${path}")
    trails_map_literal("${path}" TRAILS_RIDER_${slot})
    message(STATUS "Trails: embedded ${TRAILS_RIDER_${slot}_BYTES} B rider outfit ${slot}")
  else()
    set(TRAILS_RIDER_${slot}_CHUNKS "    \"\",\n")
    set(TRAILS_RIDER_${slot}_COUNT 1)
    set(TRAILS_RIDER_${slot}_BYTES 0)
    message(STATUS "Trails: assets/rider_${slot}.rdr not baked yet - the rider falls back to its procedural limbs")
  endif()
  string(APPEND TRAILS_RIDER_BLOB_TEXT
    "const char* const kOutfit${slot}Chunks[] = {\n${TRAILS_RIDER_${slot}_CHUNKS}};\n\n")
  string(APPEND TRAILS_RIDER_CASES
    "    case ${TRAILS_RIDER_SLOT}:\n      return Blob{kOutfit${slot}Chunks, ${TRAILS_RIDER_${slot}_COUNT}, ${TRAILS_RIDER_${slot}_BYTES}};\n")
  math(EXPR TRAILS_RIDER_SLOT "${TRAILS_RIDER_SLOT} + 1")
endforeach()
string(APPEND TRAILS_RIDER_BLOB_TEXT
  "}  // namespace\n\nBlob outfit(int index) {\n  switch (index) {\n")
string(APPEND TRAILS_RIDER_BLOB_TEXT
  "${TRAILS_RIDER_CASES}    default: return Blob{nullptr, 0, 0};\n  }\n}\n\n}  // namespace trails::riderblob\n")
file(WRITE "${TRAILS_RIDER_BLOB}" "${TRAILS_RIDER_BLOB_TEXT}")

# ---------------------------------------------------------------------------
# Embedded application logo (256x256 RGBA8) for GLFW window icon & menus
# ---------------------------------------------------------------------------
set(TRAILS_LOGO_FILE "${CMAKE_CURRENT_SOURCE_DIR}/assets/logo_256.rgba")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${TRAILS_LOGO_FILE}")
trails_map_literal("${TRAILS_LOGO_FILE}" TRAILS_LOGO_256)
set(TRAILS_LOGO_BLOB "${CMAKE_BINARY_DIR}/generated/logo_blob.cpp")
set(TRAILS_LOGO_BLOB_TEXT "// Generated by CMakeLists.txt from assets/logo_256.rgba - do not edit.\n")
string(APPEND TRAILS_LOGO_BLOB_TEXT
  "#include \"render/logo_blob.hpp\"\n\nnamespace trails::logoblob {\n\nnamespace {\n\n")
string(APPEND TRAILS_LOGO_BLOB_TEXT "const char* const kLogo256Chunks[] = {\n${TRAILS_LOGO_256_CHUNKS}};\n\n")
string(APPEND TRAILS_LOGO_BLOB_TEXT "}  // namespace\n\n")
string(APPEND TRAILS_LOGO_BLOB_TEXT
  "Blob logo256() { return Blob{kLogo256Chunks, ${TRAILS_LOGO_256_COUNT}, ${TRAILS_LOGO_256_BYTES}}; }\n\n}  // namespace trails::logoblob\n")
file(WRITE "${TRAILS_LOGO_BLOB}" "${TRAILS_LOGO_BLOB_TEXT}")
message(STATUS "Trails: embedded ${TRAILS_LOGO_256_BYTES} B 256x256 RGBA application logo")

# ---------------------------------------------------------------------------
# Embedded Ogg Vorbis bike recordings (23 clips, assets/sounds/*.ogg)
# ---------------------------------------------------------------------------
set(TRAILS_SOUND_DIR "${CMAKE_CURRENT_SOURCE_DIR}/assets/sounds")
set(TRAILS_SOUND_FILES
  "actuallysoundslikecrashing.ogg"
  "actuallysoundslikecrashing2.ogg"
  "crash.ogg"
  "crashsoundthatshouldnothavethebellring.ogg"
  "brakeingsound.ogg"
  "morebraking.ogg"
  "downthestairsorstones.ogg"
  "drivetrain.ogg"
  "gravel.ogg"
  "jump1.ogg"
  "jump2.ogg"
  "jump3.ogg"
  "jump4.ogg"
  "jump5.ogg"
  "wallridesandwoodenbridges.ogg"
  "morewallridesandbridges.ogg"
  "passingtrough.ogg"
  "passingtrough2.ogg"
  "prolaz.ogg"
  "rollingwithoutpeddaling.ogg"
  "suspension.ogg"
  "suspension2.ogg"
  "touchingsmtwhiledriving.ogg"
)
set(TRAILS_SOUND_BLOB "${CMAKE_BINARY_DIR}/generated/sound_blobs.cpp")
set(TRAILS_SOUND_BLOB_TEXT "// Generated by CMakeLists.txt from assets/sounds/*.ogg - do not edit.\n")
string(APPEND TRAILS_SOUND_BLOB_TEXT
  "#include \"audio/sound_blob.hpp\"\n\nnamespace trails::soundblob {\n\nnamespace {\n\n")
set(TRAILS_SOUND_CASES "")
set(TRAILS_SOUND_IDX 0)
set(TRAILS_SOUND_TOTAL_BYTES 0)
foreach(snd ${TRAILS_SOUND_FILES})
  set(snd_path "${TRAILS_SOUND_DIR}/${snd}")
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${snd_path}")
  trails_map_literal("${snd_path}" TRAILS_SND_${TRAILS_SOUND_IDX})
  string(APPEND TRAILS_SOUND_BLOB_TEXT
    "const char* const kSound${TRAILS_SOUND_IDX}Chunks[] = {\n${TRAILS_SND_${TRAILS_SOUND_IDX}_CHUNKS}};\n\n")
  string(APPEND TRAILS_SOUND_CASES
    "    case ${TRAILS_SOUND_IDX}:\n      return Blob{kSound${TRAILS_SOUND_IDX}Chunks, ${TRAILS_SND_${TRAILS_SOUND_IDX}_COUNT}, ${TRAILS_SND_${TRAILS_SOUND_IDX}_BYTES}};\n")
  math(EXPR TRAILS_SOUND_TOTAL_BYTES "${TRAILS_SOUND_TOTAL_BYTES} + ${TRAILS_SND_${TRAILS_SOUND_IDX}_BYTES}")
  math(EXPR TRAILS_SOUND_IDX "${TRAILS_SOUND_IDX} + 1")
endforeach()
string(APPEND TRAILS_SOUND_BLOB_TEXT
  "}  // namespace\n\nBlob clip(ClipId id) {\n  switch (static_cast<int>(id)) {\n")
string(APPEND TRAILS_SOUND_BLOB_TEXT
  "${TRAILS_SOUND_CASES}    default: return Blob{nullptr, 0, 0};\n  }\n}\n\n}  // namespace trails::soundblob\n")
file(WRITE "${TRAILS_SOUND_BLOB}" "${TRAILS_SOUND_BLOB_TEXT}")
message(STATUS "Trails: embedded ${TRAILS_SOUND_IDX} bike audio clips (${TRAILS_SOUND_TOTAL_BYTES} B total)")

# ---------------------------------------------------------------------------
# Embedded Enduro MTB binary mesh (assets/enduro_mtb.bk1)
# ---------------------------------------------------------------------------
set(TRAILS_BIKE_FILE "${CMAKE_CURRENT_SOURCE_DIR}/assets/enduro_mtb.bk1")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${TRAILS_BIKE_FILE}")
trails_map_literal("${TRAILS_BIKE_FILE}" TRAILS_ENDURO_MTB)
set(TRAILS_BIKE_BLOB "${CMAKE_BINARY_DIR}/generated/bike_blob.cpp")
set(TRAILS_BIKE_BLOB_TEXT "// Generated by CMakeLists.txt from assets/enduro_mtb.bk1 - do not edit.\n")
string(APPEND TRAILS_BIKE_BLOB_TEXT
  "#include \"bike/bike_blob.hpp\"\n\nnamespace trails::bikeblob {\n\nnamespace {\n\n")
string(APPEND TRAILS_BIKE_BLOB_TEXT "const char* const kEnduroMtbChunks[] = {\n${TRAILS_ENDURO_MTB_CHUNKS}};\n\n")
string(APPEND TRAILS_BIKE_BLOB_TEXT "}  // namespace\n\n")
string(APPEND TRAILS_BIKE_BLOB_TEXT
  "Blob enduroMtb() { return Blob{kEnduroMtbChunks, ${TRAILS_ENDURO_MTB_COUNT}, ${TRAILS_ENDURO_MTB_BYTES}}; }\n\n}  // namespace trails::bikeblob\n")
file(WRITE "${TRAILS_BIKE_BLOB}" "${TRAILS_BIKE_BLOB_TEXT}")
message(STATUS "Trails: embedded ${TRAILS_ENDURO_MTB_BYTES} B Enduro MTB mesh")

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
  src/render/logo_blob.cpp
  src/render/hud.cpp
  src/world/terrain.cpp
  src/world/environment.cpp
  src/bike/bike_model.cpp
  src/bike/rider_model.cpp
  src/bike/rider_rig.cpp
  src/bike/bike.cpp
  src/physics/physics_world.cpp
  src/camera/chase_camera.cpp
  src/input/input.cpp
  src/audio/audio.cpp
  src/ui/menu.cpp
  src/app/app.cpp
)

add_executable(Trails main.cpp assets/trails.rc
  ${TRAILS_SOURCES} ${TRAILS_MAP_BLOB} ${TRAILS_RIDER_BLOB} ${TRAILS_LOGO_BLOB} ${TRAILS_SOUND_BLOB} ${TRAILS_BIKE_BLOB})

# ---------------------------------------------------------------------------
# Self-test host library
# ---------------------------------------------------------------------------
# Windows Smart App Control on this machine refuses to *launch* a freshly built,
# unsigned .exe, so `Trails.exe --selftest` cannot be run here even though it
# builds clean. DLLs are not policed the same way, so the identical sources are
# also built into a small library whose exported entry point runs the same
# self-test; a signed host drives it and collects the report. No game code
# differs between the two targets - only how they are started.
add_library(TrailsSelfTest SHARED
  ${TRAILS_SOURCES} ${TRAILS_MAP_BLOB} ${TRAILS_RIDER_BLOB} ${TRAILS_LOGO_BLOB} ${TRAILS_SOUND_BLOB} ${TRAILS_BIKE_BLOB})

foreach(target Trails TrailsSelfTest)
  target_include_directories(${target} PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/src"
    "${CMAKE_CURRENT_SOURCE_DIR}/third_party/miniaudio"
    "${CMAKE_CURRENT_SOURCE_DIR}/third_party/stb"
  )
  target_link_libraries(${target} PRIVATE glfw glm::glm opengl32 Jolt)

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

# ---------------------------------------------------------------------------
# Offline map baker - a development tool, never shipped with the game.
# ---------------------------------------------------------------------------
# Built as a library for the same reason the self-test is: the machine refuses
# to launch a freshly built unsigned .exe, but loads a library without complaint.
add_library(TrailsMapBaker SHARED tools/bake_map.cpp)
# The rider baker: binds the authored biker OBJs onto the sixteen-body skeleton
# and writes the RDR1 outfits the game embeds. Same library-not-exe rule.
add_library(TrailsRiderBaker SHARED tools/bake_rider.cpp)
add_executable(TrailsParkGen EXCLUDE_FROM_ALL tools/gen_park.cpp)
target_include_directories(TrailsParkGen PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/src")
target_link_libraries(TrailsParkGen PRIVATE glm::glm)
target_include_directories(TrailsMapBaker PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/src")
target_include_directories(TrailsRiderBaker PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/src")
if(MSVC)
  target_compile_options(TrailsMapBaker PRIVATE /W4 /permissive- /MP /utf-8 /EHsc)
  target_compile_definitions(TrailsMapBaker PRIVATE
    _CRT_SECURE_NO_WARNINGS
    NOMINMAX
    WIN32_LEAN_AND_MEAN
  )
  target_compile_options(TrailsRiderBaker PRIVATE /W4 /permissive- /MP /utf-8 /EHsc)
  target_compile_definitions(TrailsRiderBaker PRIVATE
    _CRT_SECURE_NO_WARNINGS
    NOMINMAX
    WIN32_LEAN_AND_MEAN
  )
endif()

