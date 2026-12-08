#pragma once
#include <cstdint>
#include <memory>
#include <vector>

#include <glm/glm.hpp>

namespace trails::physics {

/** Where a swept sphere first met an obstacle. */
struct SphereCast {
  bool hit = false;
  float fraction = 0.0f;   // where along the sweep, 0..1
  glm::vec3 point{0.0f};   // contact point on the obstacle, world space
  glm::vec3 pushOut{0.0f, 1.0f, 0.0f};  // unit direction to move off the obstacle
};

/** A thin, self-contained wrapper around a Jolt PhysicsSystem.
 *
 * It owns the allocator, job system and the world itself so that no other file
 * in the game has to include Jolt. This is the foundation the terrain colliders,
 * props, debris and ragdolls will be added to; for now it exists to prove the
 * integration actually steps a body. */
class World {
 public:
  World();
  ~World();
  World(const World&) = delete;
  World& operator=(const World&) = delete;

  /** Advance the simulation by dt seconds, split into fixed steps. */
  void step(float dt);

  /** Add a dynamic box at a world position. Returns its body index. */
  int addBox(float x, float y, float z, float halfExtent);

  /** Height of the centre of mass of the most recently added box, in metres. */
  float boxY() const;

  /** Add a static triangle mesh. `positions` is xyz triplets and `indices` are
   *  three per triangle. With `obstacle` false the mesh is ridable ground, on
   *  the non-moving layer; with it true the mesh is scenery the bike is meant
   *  to bounce off - trees and rocks - on its own layer, so a feeler query can
   *  ask for one and not the other. Returns a body index, or -1 if the mesh was
   *  empty or the shape could not be built. */
  int addStaticMesh(const std::vector<float>& positions,
                    const std::vector<uint32_t>& indices, bool obstacle = false);

  /** Remove every obstacle mesh, so a new map can install its own scenery. */
  void clearObstacles();

  /** Sweep a sphere of `radius` from `centre` along `motion` against the
   *  obstacles only (never the ridable ground). Used by the bike to feel its
   *  way past trees and rocks. */
  SphereCast castSphere(const glm::vec3& centre, float radius,
                        const glm::vec3& motion) const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace trails::physics
