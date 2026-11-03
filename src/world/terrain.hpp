#pragma once
#include <string>

#include <glm/glm.hpp>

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

/** Builds the ridable surface mesh, coloured per vertex. */
void buildMesh(MeshData& out);

/**
 * Builds the scenery for the current map - trees, boulders, marker boards.
 * It is drawn but never ridden on: the wheels only ever see `height()`. Empty
 * for `kHill`, which has none.
 */
void buildDecoration(MeshData& out);

/** Where the rider starts on the current map, standing on the ground. */
glm::vec3 spawnPoint();

/** Heading at the spawn, in radians; 0 faces +Z, down the fall line. */
float spawnYaw();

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
