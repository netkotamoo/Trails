# Trails — Status Handoff

**What it is:** Windows-only downhill MTB game. C++17 · GLFW 3.4 · GLM 1.0.1 · OpenGL 3.3 core ·
**Jolt Physics v5.7.0** · miniaudio (all audio synthetic) · CMake `FetchContent` deps · static CRT,
single `.exe`.

**Repo:** `github.com/netkotamoo/Trails`, branch `master`. Last commit at handoff: `785ec77`.

**Build/test:** MSVC (VS2022 Build Tools), `/W4` but **no `/WX`** (warnings do not fail the build).
Targets: `Trails` (exe), `TrailsSelfTest` (dll), `TrailsMapBaker` (dll), `TrailsParkGen` (exe).

- Build: `cmake --build build --config Release --target Trails TrailsSelfTest`
- Bake maps: `powershell -ExecutionPolicy Bypass -File build\bake.ps1`
- Run tests: `powershell -ExecutionPolicy Bypass -File build\selftest.ps1` → writes `build/selftest.log`

> **Test harness quirk:** the dev machine's Smart App Control blocks unsigned `.exe`s, so the
> self-test and map baker are built as **DLLs** and driven from signed PowerShell via
> `Add-Type`/`DllImport` (`trails_selftest(const char*)`, `trails_bake(...)`,
> `trails_bake_alpine(...)`). Do not expect to run `TrailsSelfTest.exe` directly.

> A stray IDE diagnostic `kDecorationScale undeclared identifier` in `bake_map.cpp` is a
> **false positive** — it is imported at line ~42 (`using trails::mapfmt::kDecorationScale;`);
> the file builds cleanly.

---

## What we worked on

1. **Bike physics feel** — 3× pedalling power with a hard speed cap (~45 km/h), softened
   suspension (5200 N/m, 0.20 m travel), a landing "plant" (suspension absorbs ~90% of closing
   speed), dynamic FOV that widens with speed, a forward hop impulse with fade at speed, a fixed
   mid-air pedalling speed leak (pedal force now requires wheel-on-ground), and damped standstill
   turning (`kStandstillSteer = 0.18`).

2. **Jolt Physics integration** — the visual terrain is mirrored into Jolt as a heightfield
   collider on the `kNonMoving` layer; scenery (trees/rocks/props) is added as a triangle soup on
   the `kObstacle` layer; the bike chassis is stopped by obstacles using a sphere-sweep feeler
   (`kChassisRadius = 0.52 m` in `src/core/config.hpp`). Crash-ragdolls were freezing in mid-air
   until the sim world was explicitly added and stepped each fixed tick.
   Object layers in `src/physics/physics_world.cpp`: `kNonMoving=0`, `kMoving=1`, `kObstacle=2`,
   `kRagdoll=3`.

3. **Five roadmap features** —
   - Checkpoints + race timer with sector splits (`routeStops` in the TSL2 map format).
   - Time trial + ghost replay (best run recorded at 30 Hz, drawn at 0.40 opacity).
   - Difficulty retune — grades are **EASY / MEDIUM / HARSH** (HARSH is the default and the
     strictest; retuned so each grade is threshold-by-threshold more forgiving than the last).
   - UI/menu redesign — simplified list/card menus with a dark analog gauge motif (white ticks,
     red needle, lit hub).
   - Ragdoll crash — on a crash the rider detaches from the bike and both tumble as separate
     dynamic bodies on the `kRagdoll` layer, then respawn.

4. **Alpine Park** — the third map. Moved to the **TSL2** map format to carry ~345 m of relief
   (TSL1's int16 height encoding clamps at ±128 m). Authoring pipeline is GLB + JSON: `.glb` for
   geometry + vertex colours, `.json` for spawn/checkpoints/splines. The bike spawns 0.75 m above
   the ground (`kSpawnLift`) for a "drop-in" on reset/start.

5. **Full codebase audit** — removed all TODO/FIXME/placeholder comments, fixed the Jolt stepping,
   set ghost-wheel opacity, and corrected self-test thresholds to match the retuned difficulties.

6. **Bridge/ramp collision — FIXED via TSL3 rideable/visual prop split (without reshaping terrain).**
   **What we found in `trails_alpine_park.glb`:**
   - The earlier attempt raised the terrain heightfield to the coarse `trails_alpine_meta.json`
     splines, which filled sculpted canyon bowls (blue z≈720, red z≈396, where no bridge exists
     and `Trail_Edge_Lines` follow the terrain) and turned wooden decks into dirt.
   - The actual authored 3D rideable structures in `trails_alpine_park.glb` are 14 deck/ramp/abutment
     boxes across five landmarks: `Summit_Start_Chalet`, `Green_Covered_Timber_Bridge` (z≈296–344),
     `Blue_Raised_Limestone_Castle` exit deck (z≈296–323), `Blue_Connected_Whale_Tail` (z≈602–639),
     and `Red_Cliff_Drop_Deck` + red lip (z≈220–241). In addition, `Trail_Edge_Lines` (6 tubes along
     the trail borders) were previously dumped into Jolt's `kObstacle` layer and blocked the bike.
   **Fix implemented:**
   - Added **TSL3** (`Header3`, 68 bytes in `src/world/map_data.hpp`) splitting props into three
     buckets: `decoration` (solid obstacles -> Jolt `kObstacle`), `rideable` (decks/bridges/ramps ->
     drawn visually + Jolt `kNonMoving` + exact surface query), and `visual` (`Trail_Edge_Lines` ->
     drawn only, no collider). Removed `GroundLift` from `tools/bake_map.cpp` so the sculpted
     terrain heightfield stays **100% untouched**.
   - In `src/world/terrain.cpp`, `terrain::height()` returns `max(terrainHeight, rideableDeckHeight)`
     (strictly one surface per XZ cell) and `terrain::normal()` returns the exact analytic triangle
     normal on rideable decks (and pure terrain central differences off-deck, avoiding phantom edge
     cliffs). `terrain::raycast()` automatically hits exact deck planes.
   - Added `terrain::buildObstacles()` and `terrain::buildRideable()` and wired them into
     `src/app/app.cpp`'s `loadTerrain()` and headless self-tests.
   - Re-baked `assets/alpine.map` (TSL3), rebuilt `TrailsMapBaker`, `Trails`, and `TrailsSelfTest`,
     and verified all 107 self-tests pass (`PASSED (0 failures)`), including drive-across tests for
     the chalet start, green bridge, blue castle exit deck, blue whale tail, red cliff drop deck,
     bridge ragdoll landing, untouched gorge terrain, and pass-through trail edge lines.

---

## Current state

- Committed & pushed: **`785ec77`** on `master` (source, all three `.map` assets, and the alpine
  `.glb/.obj/.json/.r16` sources). `master` is in sync with `origin/master`.
- `build/` artifacts were **not** committed. Note: project memory states "all project files and
  build artifacts (including `build/`) must be committed", but recent commits are source-only — so
  the convention is currently **ambiguous** (see open item 2).
- Self-test: **`PASSED (0 failures)`** — 107 checks (physics, tricks, audio, difficulty ladder,
  all three maps, Jolt colliders, race route, and Alpine bridge/ramp/deck drive-across tests).

---

## What still needs work

### 1. `build/` commit policy
Memory says commit `build/`; the current HEAD commits source only (while 2,229 `build/` files remain
tracked in git). Pick one and make it consistent (commit `build/`, or `git rm -r --cached build/`
and add a `.gitignore`).

### 2. Jump launch / landing feel (deferred, user-owned)
The "floaty" sense of mass on landing and the launch-speed feel. The user explicitly manages
`kJumpForward` themselves — do not edit it without asking.

---

## Key files

- `tools/bake_map.cpp` — offline baker. `trails_bake` (obj pipeline), `trails_bake_alpine`
  (glb+json). `GroundLift` ≈ L988, `emitScenery` ≈ L1067.
- `src/world/terrain.cpp` — height-field decode, `height()`, `buildDecoration()`. Source of truth
  for ground height.
- `src/physics/physics_world.cpp` — Jolt object layers, `addStaticMesh`.
- `src/bike/bike.cpp` — `clampMotion` (obstacle sphere-cast), `reset` (spawn/respawn + lift).
- `src/core/config.hpp`, `src/core/tuning.hpp` — tuning constants and the difficulty `Level` enum.
- `src/app/app.cpp` — headless self-tests (add new ones here).
- `trails_alpine_meta.json` — spawn, checkpoints, trail splines + widths.

## Map pipeline (for context)
Authored `.glb`/`.obj` + meta → offline baker `tools/bake_map.cpp` → compact `assets/*.map` →
hex-embedded by CMake (`trails_map_literal()`) into `build/generated/map_blobs.cpp` (regenerated
whenever `assets/*.map` change) → decoded at runtime in `src/world/terrain.cpp`.

**`.map` formats:** `TSL1` (legacy, 44-byte header), `TSL2` (60-byte header: per-map
`heightOrigin`, `heightStep`, `decorationScale`, `routeStops`), and `TSL3` (68-byte header: adds
`rideableVertices` and `visualVertices` buckets so rideable bridges/decks and pass-through visual
markers stay separate from obstacle scenery without touching the terrain grid). Alpine uses TSL3;
Slopestyle + Downhill are TSL1. `height = heightOrigin + stored * heightStep`.
