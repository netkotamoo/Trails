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

// Two collision groups for now: the (static) world, and everything that moves.
// Props, debris and ragdolls will all live on the moving layer.
constexpr ObjectLayer kNonMoving = 0;
constexpr ObjectLayer kMoving = 1;
constexpr ObjectLayer kNumObjectLayers = 2;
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
    broadPhase.MapObjectToBroadPhaseLayer(kMoving, BroadPhaseLayer(1));
    pairs.EnableCollision(kMoving, kMoving);
    pairs.EnableCollision(kMoving, kNonMoving);
  }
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

}  // namespace trails::physics
