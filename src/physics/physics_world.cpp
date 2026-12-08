#include "physics/physics_world.hpp"

#include <algorithm>
#include <thread>

#ifdef _MSC_VER
#pragma warning(push, 0)
#endif
#include <Jolt/Jolt.h>
#include <Jolt/RegisterTypes.h>
#include <Jolt/Core/Factory.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Core/JobSystemThreadPool.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Body/BodyInterface.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/MeshShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Collision/Shape/Shape.h>
#include <Jolt/Physics/Collision/ShapeCast.h>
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

}  // namespace

/** Leave one core for the render thread; never ask for fewer than one worker. */
int physicsThreadCount() {
  const unsigned hw = std::thread::hardware_concurrency();
  return hw > 1 ? static_cast<int>(hw - 1) : 1;
}

struct World::Impl {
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
  float accumulator = 0.0f;

  Impl() {
    system.Init(1024, 0, 1024, 1024, tables.broadPhase, broadPhaseFilter, tables.pairs);
    system.SetGravity(Vec3(0.0f, -9.81f, 0.0f));
    bodyInterface = &system.GetBodyInterface();
  }
};

World::World() : impl_(nullptr) {
  acquireJolt();  // allocator, factory and type registry first...
  impl_ = std::make_unique<Impl>();  // ...then the world that depends on them
}

World::~World() {
  impl_.reset();  // ...and tear the world down while they are still alive
  releaseJolt();
}

void World::step(float dt) {
  constexpr float kStep = 1.0f / 120.0f;
  impl_->accumulator += dt;
  int steps = 0;
  while (impl_->accumulator >= kStep && steps < 8) {
    impl_->system.Update(kStep, 1, &impl_->tempAllocator, &impl_->jobSystem);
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

void World::clearDynamics() {
  for (const BodyID& id : impl_->dynamics) {
    if (id.IsInvalid()) continue;
    impl_->bodyInterface->RemoveBody(id);
    impl_->bodyInterface->DestroyBody(id);
  }
  impl_->dynamics.clear();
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
