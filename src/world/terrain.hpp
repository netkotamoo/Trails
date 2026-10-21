#pragma once
#include <glm/glm.hpp>

#include "render/mesh.hpp"

namespace trails::terrain {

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
