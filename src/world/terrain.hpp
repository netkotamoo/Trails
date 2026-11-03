#pragma once
#include <glm/glm.hpp>

#include "render/mesh.hpp"

namespace trails::terrain {

/** Which world every other call in this file reads from. */
enum class MapId : int { kTimeTrial = 0, kPlayground = 1 };

/**
 * Selects the world. Only one is live at a time and every query below is
 * answered from it, so the rendered mesh and the bike's wheel raycasts can
 * never end up looking at different maps.
 *
 * `kTimeTrial` is the sculpted hillside the game has shipped since Milestone 3;
 * `kPlayground` is a flat pad, standing in until the real park track arrives.
 */
void setMap(MapId id);
MapId map();

/** Display name for the loading card and the menu, e.g. "TIME TRIAL". */
const char* mapName(MapId id);

/**
 * Terrain height in metres at world position (x, z).
 * Single source of truth: the rendered mesh and the bike's wheel raycasts both
 * read from here, so visual and physical ground can never disagree.
 */
float height(float x, float z);

/** Surface normal from central differences. */
glm::vec3 normal(float x, float z);

/** Builds the low-poly hillside mesh with muted grass/dirt/rock vertex colours. */
void buildMesh(MeshData& out);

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
