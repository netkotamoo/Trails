#pragma once
#include <string>
#include <vector>

#include <glm/glm.hpp>

#include "core/crash_event.hpp"
#include "render/mesh.hpp"

namespace trails::terrain {

/**
 * Which world every other call in this file reads from. Only one is live at a
 * time and every query below is answered from it, so the rendered mesh and the
 * bike's wheel raycasts can never end up looking at different maps.
 *
 * `kHill` is the sculpted hillside the game grew up on. It is no longer
 * reachable from the menu - the two parks below are the player's tracks - but
 * it stays selectable because it is the reference terrain the self-test checks
 * the physics against.
 */
enum class MapId : int {
  kHill = 0,        // the procedural hillside, off-menu
  kSlopestyle = 1,  // the menu's PLAYGROUND
  kDownhill = 2,    // the menu's TIME TRIAL
  kAlpine = 3,      // the menu's ALPINE PARK, the big authored descent
};

void setMap(MapId id);
MapId map();

/** Display name for the loading card and the menu, e.g. "TIME TRIAL". */
const char* mapName(MapId id);

/**
 * True once the current map's data is actually in memory. Always true for
 * `kHill`, which is generated rather than loaded, so a false answer always
 * means a baked park failed to decode.
 */
bool mapReady();

/** One line describing the current map, for the console and the self-test. */
std::string mapSummary();

/**
 * Terrain height in metres at world position (x, z).
 * Single source of truth: the rendered mesh and the bike's wheel raycasts both
 * read from here, so visual and physical ground can never disagree.
 *
 * Outside a baked park's grid this returns the nearest edge height rather than
 * nothing, so a rider who leaves the map rides on flat ground instead of
 * falling out of the world. That cannot happen on the hill, which has no edge.
 */
float height(float x, float z);

/** Surface normal from central differences. */
glm::vec3 normal(float x, float z);

/**
 * Classifies the riding surface at (x, z): dirt, grass, rock, timber bridge /
 * wooden wallride, or gravel. Drives rolling loops, stone chatter and dust.
 */
SurfaceType surfaceAt(float x, float z);

/**
 * True while world point (x, y, z) sits underneath an overhead wooden tunnel,
 * covered timber bridge roof, chalet overhang or trail shed portal.
 */
bool underWoodenCover(float x, float y, float z);

/** Builds the ridable surface mesh, coloured per vertex. */
void buildMesh(MeshData& out);

/**
 * Builds all prop geometry for the current map — obstacles, rideable bridges
 * and decks, and visual-only trail markers — for rendering. Empty for `kHill`.
 */
void buildDecoration(MeshData& out);

/**
 * Builds only the solid obstacle props (trees, boulders, walls, bridge trusses,
 * guardrails) for Jolt's obstacle layer. Excludes rideable decks/ramps and
 * pass-through visual markers so the bike rides over bridges instead of hitting
 * them. Empty for `kHill`.
 */
void buildObstacles(MeshData& out);

/**
 * Builds only the rideable prop structures (bridges, ramps, decks) for Jolt's
 * non-moving ground layer so dynamic ragdolls land on them. Empty for maps
 * without separate rideable structures.
 */
void buildRideable(MeshData& out);

/** Where the rider starts on the current map, standing on the ground. */
glm::vec3 spawnPoint();

/** Heading at the spawn, in radians; 0 faces +Z, down the fall line. */
float spawnYaw();

/**
 * One derived marker on a track: a spot on the ground and the heading the line
 * runs there, so a rider put back on it is already pointed downhill.
 */
struct TrackStop {
  glm::vec3 position{0.0f};  // y is exactly on the ground
  float yaw = 0.0f;          // heading of the line at this stop, radians
};

/**
 * R1: the checkpoints and the finish of the current map.
 *
 * Derived from the map's own geometry at first use - a walk down the fall line
 * from the spawn, stepping with the gradient, sampled onto evenly spaced
 * stations and snapped to the ground. Nothing is authored, so the cairns
 * re-derive themselves whenever the maps change.
 */
struct TrackRoute {
  bool valid = false;
  std::vector<TrackStop> checkpoints;  // track::kCheckpointCount of them
  TrackStop finish;
};

/** Derived once per map and cached for the run. `valid` is false if the map is
 *  too flat or too small to carry a line. */
const TrackRoute& trackRoute();

/**
 * Builds the cairn geometry for a route: a stack of slate for every checkpoint
 * and the finish, each with a cloth ribbon, set just off the line. Drawn but
 * never ridden on, exactly like the scenery.
 */
void buildCheckpointMesh(const TrackRoute& route, MeshData& out);

/**
 * Builds visual timber tunnel / covered-shed structures on parks without an
 * authored covered bridge so passingtrough 1/2 has a physical wooden roof.
 */
void buildTunnelMesh(MeshData& out);

struct RayHit {
  bool hit = false;
  float distance = 0.0f;
  glm::vec3 point{0.0f};
  glm::vec3 normal{0.0f, 1.0f, 0.0f};
};

/**
 * Ray against the heightfield. `direction` must be normalised; `distance` is in
 * metres. Marches then bisects, so it is exact to ~0.01 m and cannot tunnel.
 */
RayHit raycast(const glm::vec3& origin, const glm::vec3& direction, float maxDistance);

}  // namespace trails::terrain
