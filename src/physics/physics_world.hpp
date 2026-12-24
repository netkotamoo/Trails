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

/**
 * One limb-against-limb impact inside a live ragdoll, captured for the audio
 * layer so a knee clipping an elbow can be heard. Only ragdoll-limb pairs are
 * reported: a limb meeting the ground or a tree is the crash foley's job, not
 * the ragdoll's. `limb` is the RigSegment index of one of the two bodies.
 */
struct LimbImpact {
  int limb = -1;                          // RigSegment index of the reporting limb
  glm::vec3 point{0.0f};                  // world contact point
  glm::vec3 normal{0.0f, 1.0f, 0.0f};     // unit contact normal (body 1 -> body 2)
  float speed = 0.0f;                     // m/s, closing speed along the normal
};

/**
 * One segment of the articulated rider, as handed to the solver at a crash.
 *
 * Every segment is a body of its own - its own shape, its own mass, its own
 * damping and its own start velocity. Nothing here is shared between two
 * segments: that is the whole point of the rig. A crash spawns sixteen of
 * these (pelvis, chest, neck, head, two upper arms, two forearms, two hands,
 * two thighs, two shins, two feet) plus one joint per parent/child pair.
 */
struct LimbSpawn {
  bool capsule = true;            // true: capsule; false: fitted box
  glm::vec3 position{0.0f};       // world centre of mass
  glm::quat rotation{1.0f, 0.0f, 0.0f, 0.0f};
  float halfHeight = 0.0f;        // capsule: half length of the cylinder part
  float radius = 0.0f;            // capsule: cap radius
  glm::vec3 halfExtent{0.0f};     // box: half sizes (used when !capsule)
  float mass = 1.0f;              // kg
  glm::vec3 linearVelocity{0.0f};
  glm::vec3 angularVelocity{0.0f};
};

/**
 * One joint linking two limbs of the same ragdoll.
 *
 * Everything is expressed in world space *as it was the instant the crash was
 * handed over*, which is what Jolt's swing/twist constraint wants: it takes a
 * reference frame per body and measures every limit from there, so the angles
 * below are relative to the pose the rider actually crashed in.
 */
struct JointSpawn {
  int parent = -1;                // index into the limb list
  int child = -1;                 // index into the limb list
  glm::vec3 pivot{0.0f};          // world position of the shared joint
  glm::vec3 twistAxis{0.0f, 1.0f, 0.0f};  // world unit: the joint's primary axis
  glm::vec3 planeAxis{1.0f, 0.0f, 0.0f};  // world unit: the cone's reference
  float swingCone = 0.3f;         // half cone about the primary axis, radians
  float twistMin = -0.3f;         // radians
  float twistMax = 0.3f;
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

  /**
   * Add a dynamic capsule that stands in for the thrown rider: a smooth,
   * corner-free body (a Y-aligned cylinder with a sphere cap at each end) that
   * tumbles and rolls like a limp person instead of catching an edge like a box.
   * `position` is the centre of mass (the middle of the cylinder), the two
   * velocities the state it starts the fall from. Returns a handle, or -1.
   */
  int addDynamicCapsule(const glm::vec3& position, const glm::quat& rotation,
                        float halfHeight, float radius, const glm::vec3& velocity,
                        const glm::vec3& angularVelocity);

  /** Reads a dynamic box's current pose. False if the handle is stale. */
  bool bodyTransform(int handle, glm::vec3& outPosition, glm::quat& outRotation) const;

  /**
   * Spawns the articulated rider: one dynamic body per limb, each with its own
   * fitted collider and mass, wired together by one swing/twist joint per
   * parent/child pair. Returns a ragdoll handle for ragdollTransform(), or -1
   * if any body or joint could not be built (in which case nothing is left
   * behind). `limbs` and `joints` index into each other.
   */
  int addRagdoll(const std::vector<LimbSpawn>& limbs,
                 const std::vector<JointSpawn>& joints);

  /** Reads one limb of a ragdoll's current pose. False if the handle is stale. */
  bool ragdollTransform(int handle, int limb, glm::vec3& outPosition,
                        glm::quat& outRotation) const;

  /** Number of limbs on a ragdoll, or 0 if the handle is stale. */
  int ragdollLimbCount(int handle) const;

  /** Removes every dynamic box added by addDynamicBox() and every ragdoll
   *  added by addRagdoll(), for a fresh crash. */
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

  /**
   * Limb-against-limb impacts captured during the most recent step(), for the
   * audio layer. Bounded (see the capture cap in the .cpp); refilled every
   * step, so it is stale until the next step() has run.
   */
  const std::vector<LimbImpact>& ragdollImpacts() const { return limbImpacts_; }

  /** Drop the captured impacts on demand (the audio layer may drain them). */
  void clearRagdollImpacts() { limbImpacts_.clear(); }

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
  std::vector<LimbImpact> limbImpacts_;  // refilled each step(), main thread only
};

}  // namespace trails::physics
