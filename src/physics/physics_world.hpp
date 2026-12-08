#pragma once
#include <cstdint>
#include <memory>
#include <vector>

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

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
 * in the game has to include Jolt. It holds the ridable ground, the obstacle
 * scenery (trees and rocks) the bike bounces off, and the dynamic boxes a crash
 * turns the wreck and rider into. */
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

  /**
   * Add a dynamic box that is meant to move, seeded with a pose and a velocity:
   * a wreck or a body. `position` is the centre of mass, `rotation` its
   * orientation, `halfExtent` the box's half-sizes and the two velocities the
   * state it starts the fall from. Returns a handle for the accessors below, or
   * -1 if the shape could not be built.
   */
  int addDynamicBox(const glm::vec3& position, const glm::quat& rotation,
                    const glm::vec3& halfExtent, const glm::vec3& velocity,
                    const glm::vec3& angularVelocity);

  /** Reads a dynamic box's current pose. False if the handle is stale. */
  bool bodyTransform(int handle, glm::vec3& outPosition, glm::quat& outRotation) const;

  /** Removes every dynamic box added by addDynamicBox(), for a fresh crash. */
  void clearDynamics();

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

  /** Remove every ridable-ground mesh, so a new map can install its own. Only
   *  a live world puts ground in Jolt; the bike rides the height field, but a
   *  ragdoll has to land on something. */
  void clearGround();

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
