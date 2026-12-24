#include "physics/physics_world.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <thread>

#include "core/config.hpp"

#ifdef _MSC_VER
#pragma warning(push, 0)
#endif
#include <Jolt/Jolt.h>
#include <Jolt/RegisterTypes.h>
#include <Jolt/Core/Factory.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Core/JobSystemThreadPool.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Physics/PhysicsSettings.h>
#include <Jolt/Physics/Body/Body.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Body/BodyInterface.h>
#include <Jolt/Physics/Collision/ContactListener.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/MeshShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Collision/Shape/Shape.h>
#include <Jolt/Physics/Collision/ShapeCast.h>
#include <Jolt/Physics/Constraints/Constraint.h>
#include <Jolt/Physics/Constraints/SwingTwistConstraint.h>
#include <Jolt/Core/Reference.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Geometry/IndexedTriangle.h>
#include <Jolt/Math/Float3.h>
#include <Jolt/Physics/Collision/BroadPhase/BroadPhaseLayer.h>
#include <Jolt/Physics/Collision/ObjectLayer.h>
#include <Jolt/Physics/Collision/BroadPhase/BroadPhaseLayerInterfaceTable.h>
#include <Jolt/Physics/Collision/ObjectLayerPairFilterTable.h>
#include <Jolt/Physics/Collision/BroadPhase/ObjectVsBroadPhaseLayerFilterTable.h>
#ifdef _MSC_VER
#pragma warning(pop)
#endif

namespace trails::physics {
namespace {

using namespace JPH;

// Four collision groups: the (static) ridable ground, the scenery the bike is
// meant to bounce off (trees and rocks), everything that moves, and the ragdoll
// pieces of a single crash. The split between the two static layers is what
// lets the bike's feeler query ask for trees without also answering with the
// ground it is already riding. The ragdoll layer is separate so the wreck and
// the thrown rider - shaped to overlap at the saddle the instant they are
// created - do not shove each other apart; they still land on the ground and
// hit the trees.
constexpr ObjectLayer kNonMoving = 0;
constexpr ObjectLayer kMoving = 1;
constexpr ObjectLayer kObstacle = 2;
constexpr ObjectLayer kRagdoll = 3;
constexpr ObjectLayer kNumObjectLayers = 4;
constexpr uint kNumBroadPhaseLayers = 2;

// Jolt's factory and type registry are process-wide, so reference count them in
// case more than one World is ever alive (the self-test builds its own).
int g_joltUsers = 0;

void acquireJolt() {
  if (g_joltUsers++ == 0) {
    RegisterDefaultAllocator();
    Factory::sInstance = new Factory();
    RegisterTypes();
  }
}

void releaseJolt() {
  if (--g_joltUsers == 0) {
    UnregisterTypes();
    delete Factory::sInstance;
    Factory::sInstance = nullptr;
  }
}

// The layer tables have to be configured before the pair filter is built: the
// filter table walks every layer pair once at construction, so collisions must
// already be enabled by then. Bundling them keeps the ordering honest.
struct FilterTables {
  BroadPhaseLayerInterfaceTable broadPhase{kNumObjectLayers, kNumBroadPhaseLayers};
  ObjectLayerPairFilterTable pairs{kNumObjectLayers};

  FilterTables() {
    broadPhase.MapObjectToBroadPhaseLayer(kNonMoving, BroadPhaseLayer(0));
    broadPhase.MapObjectToBroadPhaseLayer(kObstacle, BroadPhaseLayer(0));
    broadPhase.MapObjectToBroadPhaseLayer(kMoving, BroadPhaseLayer(1));
    broadPhase.MapObjectToBroadPhaseLayer(kRagdoll, BroadPhaseLayer(1));
    pairs.EnableCollision(kMoving, kMoving);
    pairs.EnableCollision(kMoving, kNonMoving);
    pairs.EnableCollision(kMoving, kObstacle);
    // The wreck and the rider land on the dirt and hit the scenery, but never
    // collide with each other: they are created already overlapping at the
    // saddle, and letting them push would fling the pair apart on frame one.
    pairs.EnableCollision(kRagdoll, kNonMoving);
    pairs.EnableCollision(kRagdoll, kObstacle);
  }
};

/** Lets a query see the scenery and nothing else, so the bike's feeler never
 *  answers with the ground it is already riding. */
class ObstacleLayerFilter final : public ObjectLayerFilter {
 public:
  bool ShouldCollide(ObjectLayer inLayer) const override { return inLayer == kObstacle; }
};

// --- Limb-impact capture ------------------------------------------------------
/** A ragdoll limb carries its RigSegment index in the low word of its body user
 *  data, tagged in the high word so the wreck box - which shares the ragdoll
 *  layer but is not a limb - can never be mistaken for one. */
constexpr uint64 kRagdollLimbTag = 0x52414744ULL << 32;  // "RAGD" in the high word
constexpr uint64 kRagdollLimbIndexMask = 0xFFFFFFFFULL;  // the low word is the index

/** Write the tagged segment index into a limb's creation settings. */
void tagRagdollLimb(BodyCreationSettings& io, uint32 inSegment) {
  io.mUserData = kRagdollLimbTag | static_cast<uint64>(inSegment);
}

/** Recover a ragdoll limb's segment index, or false if the body is not a limb. */
bool ragdollLimbIndex(const Body& inBody, int& outIndex) {
  const uint64 data = inBody.GetUserData();
  if ((data & ~kRagdollLimbIndexMask) != kRagdollLimbTag) return false;
  outIndex = static_cast<int>(data & kRagdollLimbIndexMask);
  return true;
}

/** Only impacts at least this fast are worth a sound, in m/s. A limb brushing
 *  its neighbour as the body settles is silent; a knee driven into an elbow by
 *  a real tumble is not. */
constexpr float kLimbImpactSpeedThreshold = 1.5f;  // m/s

/** Hard cap on impacts captured per step. A pile-up can generate hundreds of
 *  limb-limb manifolds in one substep; the audio layer only ever wants a few,
 *  and the cap keeps the capture buffer fixed-size and allocation-free. */
constexpr uint32 kMaxLimbImpacts = 32;

/**
 * Captures limb-against-limb impacts for the audio layer.
 *
 * The narrow phase runs on several solver threads at once, so OnContactAdded
 * is called concurrently: impacts are staged in a fixed, lock-free buffer with
 * an atomic append counter and copied into the public vector - single threaded
 * - once the step has finished. Appending straight to the shared vector from
 * the callback would be a data race, and a mutex would put a lock in the
 * solver's hottest path.
 */
class RagdollImpactListener final : public ContactListener {
 public:
  RagdollImpactListener(std::array<LimbImpact, kMaxLimbImpacts>& inStaging,
                        std::atomic<uint32>& inCount)
      : staging_(inStaging), count_(inCount) {}

  void OnContactAdded(const Body& inBody1, const Body& inBody2,
                      const ContactManifold& inManifold,
                      ContactSettings& ioSettings) override {
    (void)ioSettings;

    // A ragdoll limb hitting anything that is not itself a limb - the ground, a
    // tree, the wreck - is the body's own per-limb impact, and that is exactly
    // what the bone-impact foley is for. Limb-against-limb solving is off, so in
    // practice only limb-vs-world reaches here; if it is ever switched on those
    // contacts are captured too, since at least one body is a limb.
    int limb1 = -1;
    int limb2 = -1;
    const bool isLimb1 = ragdollLimbIndex(inBody1, limb1);
    const bool isLimb2 = ragdollLimbIndex(inBody2, limb2);
    if (!isLimb1 && !isLimb2) return;  // neither body is a ragdoll limb
    const int limb = isLimb1 ? limb1 : limb2;

    // The manifold normal points from body 1 to body 2, so the closing speed is
    // the relative velocity resolved onto it, positive while they approach.
    const Vec3 relative =
        inBody1.GetLinearVelocity() - inBody2.GetLinearVelocity();
    const float approach = relative.Dot(inManifold.mWorldSpaceNormal);
    if (approach < kLimbImpactSpeedThreshold) return;

    const uint index = count_.fetch_add(1, std::memory_order_relaxed);
    if (index >= kMaxLimbImpacts) return;  // cap: drop the overflow silently

    LimbImpact& impact = staging_[index];
    impact.limb = limb;
    const RVec3 point = inManifold.GetWorldSpaceContactPointOn1(0);
    impact.point = glm::vec3(static_cast<float>(point.GetX()),
                             static_cast<float>(point.GetY()),
                             static_cast<float>(point.GetZ()));
    const Vec3 normal = inManifold.mWorldSpaceNormal;
    impact.normal = glm::vec3(normal.GetX(), normal.GetY(), normal.GetZ());
    impact.speed = approach;
  }

 private:
  std::array<LimbImpact, kMaxLimbImpacts>& staging_;
  std::atomic<uint32>& count_;
};

}  // namespace

/** Leave one core for the render thread; never ask for fewer than one worker. */
int physicsThreadCount() {
  const unsigned hw = std::thread::hardware_concurrency();
  return hw > 1 ? static_cast<int>(hw - 1) : 1;
}

/** One crash's worth of articulated rider: sixteen bodies and their joints. */
struct World::Impl {
  struct Ragdoll {
    std::vector<BodyID> bodies;
    std::vector<Ref<Constraint>> joints;  // held so RemoveConstraint has a live ptr
  };

  TempAllocatorImpl tempAllocator{8 * 1024 * 1024};
  JobSystemThreadPool jobSystem{JPH::cMaxPhysicsJobs, JPH::cMaxPhysicsBarriers,
                                physicsThreadCount()};
  FilterTables tables;
  ObjectVsBroadPhaseLayerFilterTable broadPhaseFilter{tables.broadPhase, kNumBroadPhaseLayers,
                                                      tables.pairs, kNumObjectLayers};
  PhysicsSystem system;
  BodyInterface* bodyInterface = nullptr;
  BodyID lastBody;
  std::vector<BodyID> obstacles;  // every scenery mesh installed so far
  std::vector<BodyID> grounds;    // ridable-ground meshes, for the ragdoll to land on
  std::vector<BodyID> dynamics;   // ragdoll wrecks/bodies, addressed by handle
  std::vector<Ragdoll> ragdolls;  // articulated riders, addressed by handle
  // Impacts are staged here by the contact listener, which the solver calls from
  // several threads; World::step copies them into World::limbImpacts_ once the
  // step has finished and the staging buffer is quiescent.
  std::array<LimbImpact, kMaxLimbImpacts> impactStaging;
  std::atomic<uint32> impactStagingCount{0};
  RagdollImpactListener contactListener{impactStaging, impactStagingCount};
  float accumulator = 0.0f;

  Impl() {
    system.Init(1024, 0, 1024, 1024, tables.broadPhase, broadPhaseFilter, tables.pairs);
    system.SetGravity(Vec3(0.0f, -9.81f, 0.0f));
    bodyInterface = &system.GetBodyInterface();

    // A chain of sixteen jointed bodies needs more solver work than the ten-step
    // default or the arms stretch off the torso under a hard landing.
    PhysicsSettings settings = system.GetPhysicsSettings();
    settings.mNumVelocitySteps = rig::kVelocitySteps;
    settings.mNumPositionSteps = rig::kPairedSteps;
    system.SetPhysicsSettings(settings);

    // Watch the limbs' own contacts so a knee on an elbow can be heard.
    system.SetContactListener(&contactListener);
  }
};

World::World() : impl_(nullptr) {
  acquireJolt();  // allocator, factory and type registry first...
  impl_ = std::make_unique<Impl>();  // ...then the world that depends on them
  // Reserve up front so the per-step copy of captured impacts never allocates.
  limbImpacts_.reserve(kMaxLimbImpacts);
}

World::~World() {
  impl_.reset();  // ...and tear the world down while they are still alive
  releaseJolt();
}

void World::step(float dt) {
  constexpr float kStep = 1.0f / 120.0f;
  // Impacts accumulate across every substep - and across every fixed step in a
  // frame - and are only cleared by clearRagdollImpacts(), which the app calls
  // after it has drained them. Clearing here would discard all but the newest
  // step's impacts, since the app drains just once per rendered frame.
  impl_->accumulator += dt;
  int steps = 0;
  while (impl_->accumulator >= kStep && steps < 8) {
    // Reset the lock-free staging buffer before the solver can fill it.
    impl_->impactStagingCount.store(0, std::memory_order_relaxed);
    impl_->system.Update(kStep, 1, &impl_->tempAllocator, &impl_->jobSystem);
    // The solve is finished, so the staging buffer is quiescent: copy this
    // substep's impacts (bounded) into the public, main-thread-only vector.
    const uint32 produced = std::min(
        impl_->impactStagingCount.load(std::memory_order_relaxed), kMaxLimbImpacts);
    for (uint32 i = 0; i < produced && limbImpacts_.size() < kMaxLimbImpacts; ++i)
      limbImpacts_.push_back(impl_->impactStaging[i]);
    impl_->accumulator -= kStep;
    ++steps;
  }
}

int World::addBox(float x, float y, float z, float halfExtent) {
  BoxShapeSettings shapeSettings(Vec3(halfExtent, halfExtent, halfExtent));
  shapeSettings.SetEmbedded();
  ShapeSettings::ShapeResult result = shapeSettings.Create();
  if (result.HasError()) return -1;

  BodyCreationSettings settings(result.Get(), RVec3(x, y, z), Quat::sIdentity(),
                                EMotionType::Dynamic, kMoving);
  settings.mFriction = 0.8f;
  settings.mRestitution = 0.1f;
  impl_->lastBody = impl_->bodyInterface->CreateAndAddBody(settings, EActivation::Activate);
  return static_cast<int>(impl_->lastBody.GetIndex());
}

float World::boxY() const {
  if (impl_->lastBody.IsInvalid()) return 0.0f;
  return static_cast<float>(impl_->bodyInterface->GetCenterOfMassPosition(impl_->lastBody).GetY());
}

int World::addStaticMesh(const std::vector<float>& positions,
                         const std::vector<uint32_t>& indices, bool obstacle) {
  if (positions.size() < 9 || indices.size() < 3) return -1;

  // Jolt stores collider geometry in Float3/IndexedTriangle, which are plain
  // 4-byte scalar records rather than glm types, so the mesh is repacked here.
  JPH::VertexList vertices;
  vertices.reserve(positions.size() / 3);
  for (size_t i = 0; i + 2 < positions.size(); i += 3)
    vertices.emplace_back(positions[i], positions[i + 1], positions[i + 2]);

  JPH::IndexedTriangleList triangles;
  triangles.reserve(indices.size() / 3);
  for (size_t i = 0; i + 2 < indices.size(); i += 3)
    triangles.emplace_back(indices[i], indices[i + 1], indices[i + 2], 0);

  MeshShapeSettings shapeSettings(vertices, triangles);
  shapeSettings.SetEmbedded();
  ShapeSettings::ShapeResult result = shapeSettings.Create();
  if (result.HasError()) return -1;

  // The mesh is already in world space, so the body sits at the origin with no
  // rotation and never moves: a static collider. Ridable ground goes on the
  // non-moving layer, scenery on the obstacle layer the bike's feeler reads.
  const ObjectLayer layer = obstacle ? kObstacle : kNonMoving;
  BodyCreationSettings settings(result.Get(), RVec3::sZero(), Quat::sIdentity(),
                                EMotionType::Static, layer);
  settings.mFriction = 1.0f;
  settings.mRestitution = 0.0f;
  const BodyID body = impl_->bodyInterface->CreateAndAddBody(settings, EActivation::DontActivate);
  if (obstacle) {
    impl_->obstacles.push_back(body);
  } else {
    impl_->grounds.push_back(body);
  }
  impl_->lastBody = body;
  return static_cast<int>(body.GetIndex());
}

void World::clearObstacles() {
  for (const BodyID& id : impl_->obstacles) {
    impl_->bodyInterface->RemoveBody(id);
    impl_->bodyInterface->DestroyBody(id);
  }
  impl_->obstacles.clear();
}

void World::clearGround() {
  for (const BodyID& id : impl_->grounds) {
    impl_->bodyInterface->RemoveBody(id);
    impl_->bodyInterface->DestroyBody(id);
  }
  impl_->grounds.clear();
}

int World::addDynamicBox(const glm::vec3& position, const glm::quat& rotation,
                         const glm::vec3& halfExtent, const glm::vec3& velocity,
                         const glm::vec3& angularVelocity) {
  BoxShapeSettings shapeSettings(Vec3(halfExtent.x, halfExtent.y, halfExtent.z));
  shapeSettings.SetEmbedded();
  ShapeSettings::ShapeResult result = shapeSettings.Create();
  if (result.HasError()) return -1;

  BodyCreationSettings settings(
      result.Get(), RVec3(position.x, position.y, position.z),
      Quat(rotation.x, rotation.y, rotation.z, rotation.w), EMotionType::Dynamic,
      kRagdoll);
  settings.mFriction = 0.7f;
  settings.mRestitution = 0.12f;
  // Damping lets a thrown wreck wind its tumble down and settle instead of
  // grating along the ground; linear cast keeps a fast crash from stepping
  // straight through thin scenery between two 1/120 s frames.
  settings.mLinearDamping = 0.10f;
  settings.mAngularDamping = 0.45f;
  settings.mMotionQuality = EMotionQuality::LinearCast;
  settings.mLinearVelocity = Vec3(velocity.x, velocity.y, velocity.z);
  settings.mAngularVelocity = Vec3(angularVelocity.x, angularVelocity.y, angularVelocity.z);
  const BodyID body = impl_->bodyInterface->CreateAndAddBody(settings, EActivation::Activate);
  impl_->dynamics.push_back(body);
  return static_cast<int>(impl_->dynamics.size()) - 1;
}

int World::addDynamicCapsule(const glm::vec3& position, const glm::quat& rotation,
                             float halfHeight, float radius, const glm::vec3& velocity,
                             const glm::vec3& angularVelocity) {
  CapsuleShapeSettings shapeSettings(halfHeight, radius);
  shapeSettings.SetEmbedded();
  ShapeSettings::ShapeResult result = shapeSettings.Create();
  if (result.HasError()) return -1;

  BodyCreationSettings settings(
      result.Get(), RVec3(position.x, position.y, position.z),
      Quat(rotation.x, rotation.y, rotation.z, rotation.w), EMotionType::Dynamic,
      kRagdoll);
  settings.mFriction = 0.7f;
  settings.mRestitution = 0.12f;
  // Same damping and continuous casting as the wreck: the rider's tumble decays
  // to a rest and a high-speed crash cannot tunnel through the ground or a rock.
  settings.mLinearDamping = 0.10f;
  settings.mAngularDamping = 0.45f;
  settings.mMotionQuality = EMotionQuality::LinearCast;
  settings.mLinearVelocity = Vec3(velocity.x, velocity.y, velocity.z);
  settings.mAngularVelocity = Vec3(angularVelocity.x, angularVelocity.y, angularVelocity.z);
  const BodyID body = impl_->bodyInterface->CreateAndAddBody(settings, EActivation::Activate);
  impl_->dynamics.push_back(body);
  return static_cast<int>(impl_->dynamics.size()) - 1;
}

bool World::bodyTransform(int handle, glm::vec3& outPosition, glm::quat& outRotation) const {
  if (handle < 0 || handle >= static_cast<int>(impl_->dynamics.size())) return false;
  const BodyID id = impl_->dynamics[static_cast<size_t>(handle)];
  if (id.IsInvalid()) return false;

  const RVec3 p = impl_->bodyInterface->GetCenterOfMassPosition(id);
  const Quat r = impl_->bodyInterface->GetRotation(id);
  outPosition = glm::vec3(static_cast<float>(p.GetX()), static_cast<float>(p.GetY()),
                          static_cast<float>(p.GetZ()));
  outRotation = glm::quat(static_cast<float>(r.GetW()), static_cast<float>(r.GetX()),
                          static_cast<float>(r.GetY()), static_cast<float>(r.GetZ()));
  return true;
}

int World::addRagdoll(const std::vector<LimbSpawn>& limbs,
                      const std::vector<JointSpawn>& joints) {
  if (limbs.empty()) return -1;

  Impl::Ragdoll ragdoll;
  ragdoll.bodies.reserve(limbs.size());

  // --- One body per limb, each with its own shape and its own mass ---------
  for (size_t limbIndex = 0; limbIndex < limbs.size(); ++limbIndex) {
    const LimbSpawn& limb = limbs[limbIndex];
    ShapeSettings::ShapeResult result;
    if (limb.capsule) {
      CapsuleShapeSettings shape(limb.halfHeight, limb.radius);
      result = shape.Create();
    } else {
      BoxShapeSettings shape(Vec3(limb.halfExtent.x, limb.halfExtent.y, limb.halfExtent.z));
      result = shape.Create();
    }
    if (result.HasError()) {
      // Roll back whatever was built so half a rider is never left behind.
      for (const BodyID& id : ragdoll.bodies) {
        impl_->bodyInterface->RemoveBody(id);
        impl_->bodyInterface->DestroyBody(id);
      }
      return -1;
    }

    BodyCreationSettings settings(
        result.Get(), RVec3(limb.position.x, limb.position.y, limb.position.z),
        Quat(limb.rotation.x, limb.rotation.y, limb.rotation.z, limb.rotation.w),
        EMotionType::Dynamic, kRagdoll);
    settings.mFriction = rig::kFriction;
    settings.mRestitution = rig::kRestitution;
    settings.mLinearDamping = rig::kLinearDamping;
    settings.mAngularDamping = rig::kAngularDamping;
    // Continuous casting so a limb thrown at 25 m/s cannot tunnel the ground.
    settings.mMotionQuality = EMotionQuality::LinearCast;
    // Tag the limb with its RigSegment index so the impact listener can name
    // it; the wreck box on the same layer carries no tag and is ignored.
    tagRagdollLimb(settings, static_cast<uint32>(limbIndex));
    // A limb that goes to sleep mid-tumble would hang frozen in the air while
    // the rest of the body keeps falling. The rig is despawned on respawn, not
    // slept, so no limb may ever sleep.
    settings.mAllowSleeping = false;
    // The ground is a triangle MeshShape, so a fast limb can catch on an
    // internal triangle edge it should have slid over. Enhanced internal-edge
    // removal suppresses those ghost contacts and is what keeps a limb from
    // stopping dead on a smooth slope.
    settings.mEnhancedInternalEdgeRemoval = true;
    settings.mLinearVelocity = Vec3(limb.linearVelocity.x, limb.linearVelocity.y,
                                    limb.linearVelocity.z);
    settings.mAngularVelocity = Vec3(limb.angularVelocity.x, limb.angularVelocity.y,
                                     limb.angularVelocity.z);
    // The per-limb mass is the whole point of the rig, so it is set explicitly
    // rather than left to the shape's density.
    settings.mOverrideMassProperties = EOverrideMassProperties::CalculateInertia;
    settings.mMassPropertiesOverride.mMass = limb.mass;

    const BodyID id = impl_->bodyInterface->CreateAndAddBody(settings, EActivation::Activate);
    if (id.IsInvalid()) {
      for (const BodyID& built : ragdoll.bodies) {
        impl_->bodyInterface->RemoveBody(built);
        impl_->bodyInterface->DestroyBody(built);
      }
      return -1;
    }
    ragdoll.bodies.push_back(id);
  }

  // --- One joint per parent/child pair -------------------------------------
  for (const JointSpawn& joint : joints) {
    if (joint.parent < 0 || joint.child < 0 ||
        joint.parent >= static_cast<int>(ragdoll.bodies.size()) ||
        joint.child >= static_cast<int>(ragdoll.bodies.size())) {
      continue;
    }
    Body* parent = impl_->system.GetBodyLockInterface().TryGetBody(
        ragdoll.bodies[static_cast<size_t>(joint.parent)]);
    Body* child = impl_->system.GetBodyLockInterface().TryGetBody(
        ragdoll.bodies[static_cast<size_t>(joint.child)]);
    if (parent == nullptr || child == nullptr) continue;

    SwingTwistConstraintSettings s;
    s.mSpace = EConstraintSpace::WorldSpace;
    s.mPosition1 = RVec3(joint.pivot.x, joint.pivot.y, joint.pivot.z);
    s.mPosition2 = s.mPosition1;
    s.mTwistAxis1 = Vec3(joint.twistAxis.x, joint.twistAxis.y, joint.twistAxis.z);
    s.mTwistAxis2 = s.mTwistAxis1;
    s.mPlaneAxis1 = Vec3(joint.planeAxis.x, joint.planeAxis.y, joint.planeAxis.z);
    s.mPlaneAxis2 = s.mPlaneAxis1;
    s.mSwingType = ESwingType::Cone;
    s.mNormalHalfConeAngle = joint.swingCone;
    s.mPlaneHalfConeAngle = joint.swingCone;
    s.mTwistMinAngle = joint.twistMin;
    s.mTwistMaxAngle = joint.twistMax;
    // Angular friction per joint, scaled by the mass of the limb the joint
    // carries. Jolt only applies this when a motor is off - which is exactly
    // the case here - and it is what gives the assembled body substance: the
    // joint resists being spun about, so the limbs hold their relationship
    // instead of free-wheeling into a tangle. Clamped so the heavy torso and
    // hip joints (which carry the most mass) still let the body fold rather
    // than locking it rigid.
    const float carriedMass = limbs[static_cast<size_t>(joint.child)].mass;
    s.mMaxFrictionTorque = std::clamp(rig::kJointFrictionPerKg * carriedMass,
                                      rig::kJointFrictionMin, rig::kJointFrictionMax);

    Ref<Constraint> constraint(static_cast<Constraint*>(s.Create(*parent, *child)));
    impl_->system.AddConstraint(constraint);
    ragdoll.joints.push_back(constraint);
  }

  impl_->ragdolls.push_back(std::move(ragdoll));
  return static_cast<int>(impl_->ragdolls.size()) - 1;
}

bool World::ragdollTransform(int handle, int limb, glm::vec3& outPosition,
                             glm::quat& outRotation) const {
  if (handle < 0 || handle >= static_cast<int>(impl_->ragdolls.size())) return false;
  const Impl::Ragdoll& ragdoll = impl_->ragdolls[static_cast<size_t>(handle)];
  if (limb < 0 || limb >= static_cast<int>(ragdoll.bodies.size())) return false;
  const BodyID id = ragdoll.bodies[static_cast<size_t>(limb)];
  if (id.IsInvalid()) return false;

  const RVec3 p = impl_->bodyInterface->GetCenterOfMassPosition(id);
  const Quat r = impl_->bodyInterface->GetRotation(id);
  outPosition = glm::vec3(static_cast<float>(p.GetX()), static_cast<float>(p.GetY()),
                          static_cast<float>(p.GetZ()));
  outRotation = glm::quat(static_cast<float>(r.GetW()), static_cast<float>(r.GetX()),
                          static_cast<float>(r.GetY()), static_cast<float>(r.GetZ()));
  return true;
}

int World::ragdollLimbCount(int handle) const {
  if (handle < 0 || handle >= static_cast<int>(impl_->ragdolls.size())) return 0;
  return static_cast<int>(impl_->ragdolls[static_cast<size_t>(handle)].bodies.size());
}

void World::clearDynamics() {
  for (const BodyID& id : impl_->dynamics) {
    if (id.IsInvalid()) continue;
    impl_->bodyInterface->RemoveBody(id);
    impl_->bodyInterface->DestroyBody(id);
  }
  impl_->dynamics.clear();

  // A ragdoll's joints must come off before its bodies are destroyed.
  for (Impl::Ragdoll& ragdoll : impl_->ragdolls) {
    for (Ref<Constraint>& joint : ragdoll.joints) {
      if (joint != nullptr) impl_->system.RemoveConstraint(joint);
    }
    ragdoll.joints.clear();
    for (const BodyID& id : ragdoll.bodies) {
      if (id.IsInvalid()) continue;
      impl_->bodyInterface->RemoveBody(id);
      impl_->bodyInterface->DestroyBody(id);
    }
    ragdoll.bodies.clear();
  }
  impl_->ragdolls.clear();
}

SphereCast World::castSphere(const glm::vec3& centre, float radius,
                             const glm::vec3& motion) const {
  SphereCast out;

  // A zero-length sweep is a plain overlap test, which is what we want when the
  // bike has barely moved this step; Jolt handles it as a fraction-0 hit.
  SphereShape sphere(radius);
  const RVec3 start(centre.x, centre.y, centre.z);
  const Vec3 sweep(motion.x, motion.y, motion.z);
  const RShapeCast cast = RShapeCast::sFromWorldTransform(
      &sphere, Vec3::sReplicate(1.0f), RMat44::sTranslation(start), sweep);

  ShapeCastSettings settings;
  settings.mBackFaceModeTriangles = EBackFaceMode::CollideWithBackFaces;
  settings.mReturnDeepestPoint = true;  // so an existing overlap still reports

  // Results come back relative to the base offset; using the cast's own start
  // keeps them small and precise, and they are lifted back to world below.
  ClosestHitCollisionCollector<CastShapeCollector> collector;
  impl_->system.GetNarrowPhaseQuery().CastShape(cast, settings, start, collector,
                                                BroadPhaseLayerFilter{},
                                                ObstacleLayerFilter{});
  if (!collector.HadHit()) return out;

  const ShapeCastResult& hit = collector.mHit;
  out.hit = true;
  out.fraction = hit.mFraction;

  // The direction off the obstacle is simply from the surface point back toward
  // the sphere centre at the moment of the hit - far more robust than reading a
  // sign off the penetration axis.
  out.point = glm::vec3(hit.mContactPointOn2.GetX(), hit.mContactPointOn2.GetY(),
                        hit.mContactPointOn2.GetZ()) +
              centre;
  const glm::vec3 centreAtHit = centre + hit.mFraction * motion;
  const glm::vec3 away = centreAtHit - out.point;
  const float awayLen = glm::length(away);
  out.pushOut = awayLen > 1e-5f ? away / awayLen : glm::normalize(-motion);
  return out;
}

}  // namespace trails::physics
