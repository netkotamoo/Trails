#pragma once
// ---------------------------------------------------------------------------
// The one crash event.
//
// Before this header, the crash was a stack-local payload that only the
// ragdoll ever saw: the camera, the audio layer and the HUD each re-derived
// their own idea of what had happened from polled getters, which is how a
// landing could fire a thud with one impact speed while the ragdoll was thrown
// with another. From now on the bike decides a crash exactly once and fills
// this record; every other system reads the same numbers.
//
// The record is complete on purpose: impact strength, the exact contact the
// rule used, the bike's own motion at the instant of detachment, and the
// chassis transform the rider is thrown from.
// ---------------------------------------------------------------------------

#include <cstdint>

#include <glm/glm.hpp>

namespace trails {

/** What the rider and bike came down on. Drives crash SFX, rolling loops and dust colour. */
enum class SurfaceType : int {
  kDirt = 0,    // the heightfield trail: dirt, loam, packed berm
  kGrass = 1,   // the grassy shoulder
  kRock = 2,    // a rock, boulder garden or cliff face
  kWood = 3,    // a timber bridge deck or wooden wallride
  kGravel = 4,  // loose gravel / crushed limestone trail
  kUnknown = 5,
};

/**
 * Locked, atomic crash handoff. Filled once inside the step that decided the
 * crash and never mutated afterwards, so every consumer reads identical data.
 *
 * Units are deliberate: `impactForce` is a force (N), not momentum, so the
 * camera shake, the ragdoll throw and the crash foley can all scale off it
 * without an undocumented fudge factor.
 */
struct CrashEvent {
  std::uint32_t simTick = 0;  // fixed-step index the crash was decided
  int factor = 0;             // LandingFactor, as int (1..3b)

  float impactSpeed = 0.0f;  // m/s, closing speed into contactNormal
  float impactForce = 0.0f;  // N, along contactNormal (momentum / contact time)
  float spinRate = 0.0f;     // rad/s, |angular velocity| at detachment

  glm::vec3 contactPoint{0.0f};               // world space
  glm::vec3 contactNormal{0.0f, 1.0f, 0.0f};  // the normal the rule judged with
  glm::vec3 bikeLinearVelocity{0.0f};         // m/s, at detachment
  glm::vec3 bikeAngularVelocity{0.0f};        // rad/s, at detachment
  glm::vec3 bikeUp{0.0f, 1.0f, 0.0f};         // chassis up at detachment

  SurfaceType surface = SurfaceType::kDirt;
  int surfaceType = 0;        // SurfaceType as int, kept for the rig's payload

  glm::mat4 chassisToWorld{1.0f};  // the bike transform the rider leaves from
};

}  // namespace trails
