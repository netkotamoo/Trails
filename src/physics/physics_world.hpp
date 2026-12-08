#pragma once
#include <memory>

namespace trails::physics {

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

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace trails::physics
