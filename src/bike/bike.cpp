#include "bike/bike.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <vector>

#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>

#include "bike/rider_rig.hpp"
#include "core/config.hpp"
#include "core/math_utils.hpp"
#include "core/tuning.hpp"
#include "physics/physics_world.hpp"
#include "world/terrain.hpp"

namespace trails {
namespace {

using math::clamp;
using math::clamp01;
using math::damp;
using math::kPi;
using math::lerp;
using math::smoothstep;

constexpr glm::vec3 kLocalUp{0.0f, 1.0f, 0.0f};
constexpr glm::vec3 kLocalForward{0.0f, 0.0f, 1.0f};
// Chassis space is right-handed with +Z forward and +Y up, so local +X is the
// rider's *left*. The rider's right is cross(forward, up).
constexpr glm::vec3 kLocalX{1.0f, 0.0f, 0.0f};
constexpr glm::vec3 kWorldUp{0.0f, 1.0f, 0.0f};

/** Distance from the suspension mount down to the ground at zero compression. */
constexpr float kRayLength = bike::kSusRestLength + bike::kWheelRadius;

/** Static compression under the bike's own weight. */
constexpr float kStaticCompression =
    bike::kMass * sim::kGravity / (2.0f * bike::kSusStiffness);

/** Centre of mass height above the axle line. */
constexpr float kComHeight = -bike::kAxleY;

/** Mount point in chassis space. Index 0 is the rear wheel, 1 the front. */
glm::vec3 localMount(int index) {
  return glm::vec3(0.0f, bike::kMountY,
                   index == 0 ? -bike::kZAxleOffset : bike::kZAxleOffset);
}

float axisZ(int index) { return index == 0 ? -bike::kZAxleOffset : bike::kZAxleOffset; }

/**
 * The crash the current step is about to start, plus the simulated-step index.
 *
 * judgeTouchdown() decides a crash but beginTumble() takes no arguments (its
 * declaration in bike.hpp is frozen), so the few facts only the rule knows -
 * the factor it fired on and the exact surface normal it judged against - are
 * parked here for the single call into beginTumble() and consumed immediately.
 * One bike per process, one slot: these values never outlive the crash that set
 * them, and beginTumble() clears them the moment it has read them. The step
 * counter is bumped once per simulated step so a crash event can carry the
 * fixed-step index it was decided on.
 */
struct PendingCrash {
  int factor = 0;
  bool fromObstacle = false;
  glm::vec3 contactNormal{0.0f, 1.0f, 0.0f};
};
PendingCrash g_pendingCrash{};
std::uint32_t g_simTick = 0;

/**
 * Which surface a crash happened on. The heightfield trail is dirt or packed
 * loam; a blow against the scenery is a rock or a tree trunk. A timber bridge
 * deck is *not* distinguishable from dirt through the public terrain API
 * (terrain.hpp exposes no deck/surface tag), so this classifies dirt versus
 * rock only and reports a deck crash honestly as dirt rather than guessing.
 */
SurfaceType classifyCrashSurface(bool fromObstacle, const glm::vec3& pos) {
  return fromObstacle ? SurfaceType::kRock : terrain::surfaceAt(pos.x, pos.z);
}

}  // namespace

Bike::Bike() { reset(glm::vec3(0.0f), 0.0f); }

float Bike::restHeightAboveGround() {
  return (kRayLength - kStaticCompression) - bike::kMountY;
}

void Bike::reset(const glm::vec3& position, float yaw) {
  // A fresh start is both the trailhead and where a crash comes back to; a
  // passed cairn moves only the latter (setRespawnPoint), so R always returns
  // to the top of the hill.
  spawnPosition_ = position;
  spawnYaw_ = yaw;
  respawnPosition_ = position;
  respawnYaw_ = yaw;
  placeAt(position, yaw);
  // Start a touch above the dirt so the run opens with a short drop onto the
  // suspension rather than the bike already sitting at rest. A crash respawn
  // (placeAt at the cairn) deliberately skips this and comes back resting.
  position_.y += bike::kSpawnLift;
}

void Bike::setRespawnPoint(const glm::vec3& position, float yaw) {
  respawnPosition_ = position;
  respawnYaw_ = yaw;
}

void Bike::placeAt(const glm::vec3& position, float yaw) {
  yaw_ = yaw;
  yawRate_ = 0.0f;
  steerAngle_ = 0.0f;
  steerSmooth_ = 0.0f;
  roll_ = 0.0f;
  pitchOffset_ = 0.0f;
  pitchOffsetRate_ = 0.0f;
  suspensionPitchTorque_ = 0.0f;
  angularVelocity_ = glm::vec3(0.0f);
  velocity_ = glm::vec3(0.0f);

  const float groundY = terrain::height(position.x, position.z);
  position_ = glm::vec3(position.x, groundY + restHeightAboveGround(), position.z);
  orientation_ = math::quatFromBasis(glm::vec3(std::sin(yaw_), 0.0f, std::cos(yaw_)),
                                     terrain::normal(position.x, position.z));

  for (WheelState& w : wheels_) {
    w = WheelState{};
    w.compression = kStaticCompression;
    w.contactNormal = terrain::normal(position.x, position.z);
  }
  for (int i = 0; i < 2; ++i) {
    wheelPrevDistance_[i] = 0.0f;
    wheelRayValid_[i] = false;  // the damper starts from rest, not from a stale ray
  }
  groundNormal_ = terrain::normal(position.x, position.z);
  airborne_ = false;
  airTime_ = 0.0f;
  groundedTime_ = 1.0f;
  airborneGrace_ = 0.0f;
  lastLandingImpact_ = 0.0f;
  topSpeed_ = 0.0f;

  tucked_ = false;
  preloadCharge_ = 0.0f;
  preloadHeld_ = false;

  // A reset abandons whatever was in the air; the session score stays.
  beginAirTracking();
  pendingPoints_ = 0;
  comboMultiplier_ = 1;
  comboTimer_ = 0.0f;

  state_ = RideState::kRiding;
  crashTimer_ = 0.0f;
  tumbleVelocity_ = glm::vec3(0.0f);
  tumbleAxis_ = glm::vec3(1.0f, 0.0f, 0.0f);
  tumbleSpin_ = 0.0f;

  // Any ragdoll bodies from the crash we are leaving belong to the world that
  // is being cleared here; drop them so the next crash starts clean.
  if (world_ != nullptr) world_->clearDynamics();
  ragdoll_ = false;
  wreckHandle_ = -1;
  ragdollHandle_ = -1;
  // The read-back limb poses belong to a ragdoll that has just been dropped;
  // clear them so a fresh start (or a respawn) never draws a stale crash pose.
  // The pedalling state is reset too, so the cranks and the IK legs leave from
  // a known phase rather than wherever the last crash froze them.
  limbPosition_.fill(glm::vec3(0.0f));
  limbOrientation_.fill(glm::quat(1.0f, 0.0f, 0.0f, 0.0f));
  crankAngle_ = 0.0f;
  pedalRPM_ = 0.0f;
  brakingFactor_ = 0.0f;
  tuckSmooth_ = 0.0f;
  jumpPop_ = 0.0f;
  landingSquat_ = 0.0f;
  tunnelDuck_ = 0.0f;
  gatePulse_ = 0.0f;
  chatterPhase_ = 0.0f;
  chatterAmp_ = 0.0f;
  scrapeFlinch_ = 0.0f;
  scrapeBarKick_ = 0.0f;
  airRollAnim_ = 0.0f;
  airPitchAnim_ = 0.0f;
  underTunnelCover_ = false;
  onRockSurface_ = false;
  maxWheelTravelRate_ = 0.0f;
  susStrokeCooldown_ = 0.0f;
  // crashSerial_ is deliberately *not* reset: it is a session-long monotonic
  // stamp, so a consumer that watches it keeps working across a respawn.
}

float Bike::crashProgress() const {
  return clamp01(crashTimer_ / bike::kTumbleDuration);
}

float Bike::crashAlpha() const {
  if (state_ != RideState::kTumbling) return 1.0f;
  if (crashTimer_ <= bike::kTumbleDuration) return 1.0f;
  return clamp01(1.0f - (crashTimer_ - bike::kTumbleDuration) / bike::kFadeDuration);
}

glm::vec3 Bike::forward() const { return glm::normalize(orientation_ * kLocalForward); }
glm::vec3 Bike::up() const { return glm::normalize(orientation_ * kLocalUp); }
glm::vec3 Bike::right() const { return glm::normalize(orientation_ * -kLocalX); }

float Bike::speed() const {
  return std::sqrt(velocity_.x * velocity_.x + velocity_.z * velocity_.z);
}

float Bike::forwardSpeed() const {
  const glm::vec3 f = forward();
  const glm::vec3 flat(f.x, 0.0f, f.z);
  const float len = glm::length(flat);
  if (len < 1e-5f) return 0.0f;
  return glm::dot(velocity_, flat / len);
}

float Bike::barChatterAngle() const {
  return 0.032f * chatterAmp_ * std::sin(chatterPhase_) + scrapeBarKick_;
}

PedalPayload Bike::pedalPayload() const {
  PedalPayload payload;
  payload.crankAngle = crankAngle_;
  payload.pedalRPM = pedalRPM_;
  payload.bikeSpeed = forwardSpeed();
  payload.steerAngle = steerAngle_;
  payload.leanAngle = roll_;
  payload.brakingFactor = brakingFactor_;
  payload.isGrounded = !airborne_;
  payload.preloadCharge = preloadCharge_;
  payload.jumpPop = jumpPop_;
  payload.landingSquat = landingSquat_;
  payload.tuckAmount = tuckSmooth_;
  payload.tunnelDuck = tunnelDuck_;
  payload.gatePulse = gatePulse_;
  payload.chatter = chatterAmp_ * std::sin(chatterPhase_);
  payload.scrapeFlinch = scrapeFlinch_;
  payload.airRoll = airRollAnim_;
  payload.airPitch = airPitchAnim_;
  return payload;
}

glm::vec3 Bike::wheelAxleLocal(int index) const {
  const float travel = bike::kSusRestLength - wheels_[index].compression;
  return glm::vec3(0.0f, bike::kMountY - travel, axisZ(index));
}

void Bike::updateSuspension(float dt) {
  const glm::vec3 chassisUp = up();

  float totalLoad = 0.0f;
  float pitchTorque = 0.0f;
  float peakRate = 0.0f;
  glm::vec3 normalSum(0.0f);
  int contacts = 0;

  for (int i = 0; i < 2; ++i) {
    WheelState& w = wheels_[i];
    w.grounded = false;
    w.load = 0.0f;
    w.compression = 0.0f;

    const glm::vec3 mount = position_ + orientation_ * localMount(i);
    const terrain::RayHit hit = terrain::raycast(mount, -chassisUp, kRayLength);
    if (!hit.hit) {
      wheelRayValid_[i] = false;  // hanging: the next contact starts a fresh stroke
      continue;
    }

    w.grounded = true;
    w.contactPoint = hit.point;
    w.contactNormal = hit.normal;
    w.compression = clamp(kRayLength - hit.distance, 0.0f, bike::kSusMaxTravel);

    // The damper runs off how fast the suspension is actually telescoping - the
    // rate this wheel's ray is shortening - and not off the chassis' own
    // velocity along its up axis. On a slope those two are very different: at
    // 20 m/s down a grade the chassis carries several metres per second along
    // an up axis that lags the ground normal, while a constant grade barely
    // compresses the suspension at all. Feeding the chassis velocity to the
    // damper therefore invented a couple of thousand newtons of lift per wheel
    // and punched the bike off the ground - the chatter and the launching off
    // fast descents. Measuring the travel keeps the rail flat at speed and
    // leaves the damper free to do its real job on landings.
    float travelRate = 0.0f;  // positive while compressing
    if (wheelRayValid_[i] && dt > 0.0f) {
      travelRate = (wheelPrevDistance_[i] - hit.distance) / dt;
      peakRate = std::max(peakRate, std::abs(travelRate));
    }
    wheelPrevDistance_[i] = hit.distance;
    wheelRayValid_[i] = true;

    float force = bike::kSusStiffness * w.compression + bike::kSusDamping * travelRate;
    if (w.compression >= bike::kSusMaxTravel - 1e-4f) {
      force += bike::kSusStiffness * bike::kSusMaxTravel * 2.0f;  // bottom-out
    }
    force = clamp(force, 0.0f, bike::kSusStiffness * bike::kSusMaxTravel * 8.0f);

    w.load = force;
    totalLoad += force;
    normalSum += hit.normal;
    ++contacts;

    // Torque about the lateral axis: a wheel pushing up behind the centre of
    // mass pitches the nose down, one ahead of it lifts the nose.
    pitchTorque += -axisZ(i) * force;
  }

  if (contacts > 0) groundNormal_ = glm::normalize(normalSum);
  suspensionPitchTorque_ = pitchTorque;
  maxWheelTravelRate_ = peakRate;
  if (susStrokeCooldown_ > 0.0f) susStrokeCooldown_ = std::max(0.0f, susStrokeCooldown_ - dt);
  if (peakRate > 1.25f && susStrokeCooldown_ <= 0.0f) {
    lastSuspensionStroke_ = clamp01((peakRate - 1.0f) / 4.5f);
    susStrokeCooldown_ = 0.16f;
    ++suspensionSerial_;
  }

  // Both springs push straight up the chassis axis.
  velocity_ += chassisUp * (totalLoad / bike::kMass) * sim::kFixedDt;
}

glm::vec3 Bike::clampMotion(glm::vec3 motion) {
  if (world_ == nullptr) return motion;

  // Sweep a sphere the size of the chassis along this step's motion. Only the
  // scenery answers - the ridable ground is handled by the heightfield, and
  // asking the world about it here would fight the suspension.
  const physics::SphereCast hit =
      world_->castSphere(position_, bike::kChassisRadius, motion);
  if (!hit.hit) return motion;

  // Closing speed straight into the obstacle, in m/s, measured on the arrival
  // velocity before the glancing scrub below touches it.
  const float closing = std::max(-glm::dot(velocity_, hit.pushOut), 0.0f);

  const float dist = glm::length(motion);
  // Refuse the part of the step that would carry the chassis into the obstacle,
  // keeping a skin so the sphere never ends up exactly touching. The bike moves
  // in 1/120 s steps, so this is a small correction, exactly like the ground's
  // own safety net at the end of the step.
  const float allowed = std::max(dist * hit.fraction - bike::kChassisSkin, 0.0f);
  glm::vec3 clamped = dist > 1e-5f ? (motion / dist) * allowed : glm::vec3(0.0f);
  // Already overlapping (a spawn inside the scenery, or a very fast approach):
  // ease straight back out along the surface, or the bike would stay wedged.
  if (hit.fraction <= 0.0f) clamped += hit.pushOut * bike::kChassisSkin;

  // A hard enough head-on is a crash, not a glancing blow. Run the same landing
  // rule the ground uses, with the obstacle's own push-out as the contact
  // normal: leaning flat into a trunk reads as the bike being on its side
  // against it, so a fast enough hit fires the up-alignment factor. Judged
  // before the scrub below, so beginTumble captures the full arrival velocity.
  if (closing > bike::kObstacleCrashSpeed) {
    g_pendingCrash.fromObstacle = true;
    if (!judgeTouchdown(hit.pushOut, true, closing)) {
      g_pendingCrash.fromObstacle = false;  // judged recoverable: not a crash
    }
  }

  // Glancing obstacle touch/scrape while riding (did not crash): trigger
  // touchingsmtwhiledriving.ogg, rider shoulder flinch, bar twitch and sparks.
  if (state_ != RideState::kTumbling) {
    const float spd = glm::length(velocity_);
    if (spd > 1.4f) {
      scrapePoint_ = hit.point;
      scrapeNormal_ = hit.pushOut;
      scrapeStrength_ = clamp01(std::max(closing * 0.16f, spd * 0.08f));
      // pushOut pointing along local +X (rider's left) pushes rider left (+flinch).
      const float sideSign = glm::dot(hit.pushOut, orientation_ * kLocalX) >= 0.0f ? 1.0f : -1.0f;
      scrapeFlinch_ = clamp(sideSign * (0.45f + 0.55f * scrapeStrength_), -1.0f, 1.0f);
      scrapeBarKick_ = -sideSign * 0.09f * scrapeStrength_;
      ++scrapeSerial_;
    }
  }

  // Kill the velocity into the surface and keep the rest, so a glancing blow
  // scrubs speed along the trunk instead of stopping the bike dead.
  const float into = glm::dot(velocity_, hit.pushOut);
  if (into < 0.0f) velocity_ -= hit.pushOut * into;
  return clamped;
}

void Bike::updateOrientation(const BikeInput& input, float dt) {
  glm::vec3 upTarget =
      glm::normalize(glm::mix(kWorldUp, groundNormal_, airborne_ ? 0.0f : 0.9f));
  const glm::vec3 heading(std::sin(yaw_), 0.0f, std::cos(yaw_));
  glm::vec3 fwdTarget = heading - upTarget * glm::dot(heading, upTarget);
  if (glm::dot(fwdTarget, fwdTarget) < 1e-6f) fwdTarget = glm::vec3(0.0f, 0.0f, 1.0f);

  if (airborne_) {
    // The player commands a rotation *rate* per axis, and the chassis eases onto
    // it. Pitch is about the chassis lateral axis (local +X is the rider's left,
    // so a positive rate about it drops the nose), whip is roll about the
    // chassis forward axis, and the flat spin is about world up.
    const glm::vec3 pitchAxis = orientation_ * kLocalX;
    const glm::vec3 rollAxis = orientation_ * kLocalForward;

    float pitchInput = clamp(input.pitch, -1.0f, 1.0f);
    // A mid-air axis can still be settling back to zero; without this the bike
    // would slowly auto-flip itself over on every jump.
    if (std::abs(pitchInput) < bike::kAirPitchDeadzone) pitchInput = 0.0f;
    const float rollInput = clamp(input.roll, -1.0f, 1.0f);
    const float yawInput = clamp(input.spin, -1.0f, 1.0f);

    glm::vec3 targetOmega(0.0f);
    targetOmega += pitchAxis * (pitchInput * bike::kAirPitchRate);
    targetOmega += rollAxis * (rollInput * bike::kAirRollRate);
    targetOmega += kWorldUp * (yawInput * bike::kAirYawRate);

    // Self-levelling only gets the leftovers: the stronger the player's demand,
    // the less the bike argues with them. Hands off, it gently squares up.
    const float demand =
        clamp01(std::max(std::abs(pitchInput),
                         std::max(std::abs(rollInput), std::abs(yawInput))));
    if (demand < 1.0f) {
      const glm::quat level =
          math::quatFromBasis(glm::vec3(std::sin(yaw_), 0.0f, std::cos(yaw_)), kWorldUp);
      glm::quat delta = glm::normalize(glm::inverse(orientation_) * level);
      if (delta.w < 0.0f) delta = -delta;  // always take the short way round
      const float angle = glm::angle(delta);
      if (angle > 1e-4f) {
        // `delta` is measured in the chassis' own frame - it is the rotation
        // that would square the bike up if it were applied locally - but
        // `targetOmega` is a world-space rate, added to whatever the player
        // asked for and then integrated about the world axes. The axis has to
        // be carried into the world before it goes in, or the bike is pushed
        // about an axis that is only correct while it is already level: after
        // a flip the "correction" argued with the flip instead of ending it.
        targetOmega += (orientation_ * glm::axis(delta)) *
                       (angle * bike::kAirLevelRate * (1.0f - demand));
      }
    }

    angularVelocity_ = damp(angularVelocity_, targetOmega, bike::kAirControlRate, dt);

    const glm::quat spin(0.0f, angularVelocity_.x, angularVelocity_.y,
                         angularVelocity_.z);
    orientation_ = glm::normalize(orientation_ + spin * orientation_ * (0.5f * dt));

    // Milestone 4: the rotation that just happened is what the trick system is
    // scored on, so it is sampled here, straight off the integrated chassis.
    accumulateAirRotation(dt);
    return;
  }

  const glm::quat target =
      math::quatFromBasis(fwdTarget, upTarget) *
      glm::angleAxis(roll_, glm::vec3(0.0f, 0.0f, 1.0f)) *
      glm::angleAxis(pitchOffset_, glm::vec3(1.0f, 0.0f, 0.0f));

  const float rate =
      groundedTime_ < 0.25f ? bike::kSettleRate * 1.7f : bike::kSettleRate;
  orientation_ =
      glm::normalize(glm::slerp(orientation_, target, 1.0f - std::exp(-rate * dt)));
  angularVelocity_ = glm::vec3(0.0f);
}

LandingVerdict Bike::judgeLanding(const LandingSample& sample) {
  LandingVerdict verdict;

  // The thresholds the rule is judged against come from the difficulty the
  // player picked on the settings screen (see tuning.hpp). kHarsh is the
  // default and is byte for byte the tuning this rule has always shipped with.
  const tuning::Values limits = tuning::valuesFor(tuning::level());

  // 1. Bike-up alignment against the surface the wheels found. This is the one
  //    factor with no "it was only a graze" escape: leaning past the allowance
  //    means the bike is on its side, and that is a crash however gently it got
  //    there.
  if (sample.upAngle > limits.crashUpAngle) {
    verdict.crash = true;
    verdict.factor = LandingFactor::kUpAlignment;
    return verdict;
  }
  // 2. Facing versus direction of travel. Only meaningful if you arrived with
  //    some pace - a slow, sideways roll-in should just be awkward. This guard,
  //    and the one on the residual spin below, are what keep a light touch-down
  //    harmless: brush the ground slowly and neither of them can fire.
  if (sample.headingError > limits.crashHeadingAngle &&
      sample.impactSpeed > limits.crashHeadingImpact) {
    verdict.crash = true;
    verdict.factor = LandingFactor::kHeading;
    return verdict;
  }
  // 3a. Impact speed along the surface normal.
  if (sample.impactSpeed > limits.crashImpactSpeed) {
    verdict.crash = true;
    verdict.factor = LandingFactor::kImpactSpeed;
    return verdict;
  }
  // 3b. Still rotating hard when the wheels touched. Front-wheel-first on its own
  //     is deliberately not a factor here - it is a recoverable landing.
  if (sample.spinRate > limits.crashSpinRate &&
      sample.impactSpeed > limits.crashSpinImpact) {
    verdict.crash = true;
    verdict.factor = LandingFactor::kResidualSpin;
  }
  return verdict;
}

bool Bike::judgeTouchdown(const glm::vec3& surfaceNormal, bool hadContact,
                          float impactSpeed) {
  LandingSample sample;
  sample.impactSpeed = std::max(impactSpeed, 0.0f);
  // Residual spin at touchdown. Once the wheels are down, updateOrientation has
  // already settled the chassis and zeroed angularVelocity_, so a wheels-down
  // touchdown reads the settled rate and factor 3b stays as conservative as it
  // ever was. No member may be added to stash the pre-settle spin (bike.hpp is
  // frozen), so there is no live source left to read here. A side-landing crash
  // is judged while still airborne, where this *is* the live chassis rate and
  // 3b can still fire. The crash handoff carries the real detachment spin in
  // beginTumble(), sourced from the tumble axis the wreck is actually given.
  sample.spinRate = glm::length(angularVelocity_);

  const glm::vec3 chassisUp = up();
  sample.upAngle = std::acos(clamp(glm::dot(chassisUp, surfaceNormal), -1.0f, 1.0f));

  const glm::vec3 travel(velocity_.x, 0.0f, velocity_.z);
  const glm::vec3 facing(forward().x, 0.0f, forward().z);
  if (glm::dot(travel, travel) > 1.0f && glm::dot(facing, facing) > 1e-4f) {
    sample.headingError = std::acos(
        clamp(glm::dot(glm::normalize(travel), glm::normalize(facing)), -1.0f, 1.0f));
  }

  const LandingVerdict verdict = judgeLanding(sample);
  lastLandingImpact_ = sample.impactSpeed;
  if (verdict.crash) {
    // The rule, not beginTumble, is the only place that knows *why* the crash
    // fired and *which* normal it was judged against; park both for the one
    // call into beginTumble, which takes no arguments (bike.hpp is frozen).
    g_pendingCrash.factor = static_cast<int>(verdict.factor);
    g_pendingCrash.contactNormal = surfaceNormal;
    beginTumble();
  }
  (void)hadContact;
  return verdict.crash;
}

void Bike::beginTumble() {
  state_ = RideState::kTumbling;
  crashTimer_ = 0.0f;

  // Keep the momentum the rider arrived with, add a little pop, and spin
  // end-over-end about the axis perpendicular to the direction of travel.
  tumbleVelocity_ = velocity_ * 0.75f;
  tumbleVelocity_.y = std::max(tumbleVelocity_.y, 0.0f) + 3.4f;

  const glm::vec3 travel(velocity_.x, 0.0f, velocity_.z);
  if (glm::dot(travel, travel) > 0.25f) {
    tumbleAxis_ = glm::normalize(glm::cross(kWorldUp, glm::normalize(travel)));
  } else {
    tumbleAxis_ = orientation_ * kLocalX;
  }
  tumbleSpin_ = bike::kTumbleSpin;

  // The chassis-to-world transform the rider leaves from. Deliberately 1:1 with
  // the world (no model scale): the physics never shrinks, only the drawn mesh
  // does - see bikeFrameMatrix. The rig is spawned in the exact pose the rider
  // crashed in, so the first simulated frame equals the last drawn one.
  const glm::mat4 chassisToWorld =
      glm::translate(glm::mat4(1.0f), position_) * glm::mat4_cast(orientation_);

  // --- Fill the one crash event -------------------------------------------
  // Done here, on the member, *before* anything below is zeroed, and
  // unconditionally (not just under the world), so the headless self-test sees
  // the same event the game does. Every consumer - camera, audio, particles,
  // ragdoll - reads these exact numbers instead of re-deriving its own.
  const bool fromObstacle = g_pendingCrash.fromObstacle;
  const SurfaceType surface = classifyCrashSurface(fromObstacle, position_);

  crashEvent_.simTick = g_simTick;
  crashEvent_.factor = g_pendingCrash.factor;
  crashEvent_.impactSpeed = lastLandingImpact_;
  // Momentum spread over the contact time is the force the hit delivered, in N.
  crashEvent_.impactForce =
      lastLandingImpact_ * bike::kMass / bike::kCrashContactTime;
  // The bike is about to be spun end-over-end at exactly this rate, so the
  // rider and the wreck finally leave with one shared rotation instead of the
  // rider arriving with whatever the settled chassis was carrying (zero).
  crashEvent_.spinRate = bike::kTumbleSpin;
  crashEvent_.contactPoint =
      wheels_[0].grounded ? wheels_[0].contactPoint
                          : (wheels_[1].grounded ? wheels_[1].contactPoint : position_);
  // The exact normal the rule judged with, not the wheel-aggregated ground
  // normal: the obstacle's push-out for a scenery hit, the landing normal for
  // a wheels-down one.
  crashEvent_.contactNormal = g_pendingCrash.contactNormal;
  crashEvent_.bikeLinearVelocity = velocity_;
  crashEvent_.bikeAngularVelocity = tumbleAxis_ * bike::kTumbleSpin;
  crashEvent_.bikeUp = up();
  crashEvent_.surface = surface;
  crashEvent_.surfaceType = static_cast<int>(surface);
  crashEvent_.chassisToWorld = chassisToWorld;
  ++crashSerial_;

  // The event has consumed the pending crash; clear it so it can never leak
  // into the next step's judgement.
  g_pendingCrash = PendingCrash{};

  // Seed each wheel with the ground speed it actually had at the bail, so the
  // tyres whir down from real speed in stepTumble instead of being wound up.
  const float bailSpin = forwardSpeed() / bike::kWheelRadius;
  wheels_[0].spinRate = bailSpin;
  wheels_[1].spinRate = bailSpin;

  // Hand the fall to Jolt when there is a world under the bike. The wreck box
  // stands in for the *bike*; the *rider* is sixteen separate bodies - never a
  // single box. Every one of them is thrown with the exact velocity the bike
  // arrived with, so the crash reads as a person coming off rather than a crate.
  // The scripted tumble below stays as the fallback for a bike with no world
  // (the headless self-test drives one), so nothing here is on a critical path.
  if (world_ != nullptr) {
    const glm::vec3 spin = tumbleAxis_ * bike::kWreckSpin;

    wreckHandle_ = world_->addDynamicBox(
        position_, orientation_,
        glm::vec3(bike::kWreckHalfX, bike::kWreckHalfY, bike::kWreckHalfZ),
        tumbleVelocity_, spin);

    std::vector<LimbSpawn> limbs;
    std::vector<JointSpawn> joints;
    buildRiderRagdoll(chassisToWorld, pedalPayload(), crashEvent_, limbs, joints);

    ragdollHandle_ = world_->addRagdoll(limbs, joints);
    ragdoll_ = wreckHandle_ >= 0 && ragdollHandle_ >= 0;

    // Seed the read-back poses from the spawn so the very first drawn crash
    // frame is the pose the physics started from, not a stale one.
    if (ragdoll_) {
      for (int i = 0; i < kRigSegmentCount; ++i) {
        limbPosition_[i] = limbs[static_cast<size_t>(i)].position;
        limbOrientation_[i] = limbs[static_cast<size_t>(i)].rotation;
      }
    }
  }

  velocity_ = glm::vec3(0.0f);
  angularVelocity_ = glm::vec3(0.0f);
  roll_ = 0.0f;
  pitchOffset_ = 0.0f;
  pitchOffsetRate_ = 0.0f;
  preloadCharge_ = 0.0f;
  preloadHeld_ = false;
  airborne_ = true;
}

void Bike::stepTumble(float dt) {
  crashTimer_ += dt;

  if (ragdoll_) {
    // The world owns the fall now. Read the wreck and every one of the sixteen
    // limb bodies back so the camera and the models follow the physics instead
    // of a script.
    glm::vec3 wreckPosition;
    glm::quat wreckRotation;
    if (world_->bodyTransform(wreckHandle_, wreckPosition, wreckRotation)) {
      position_ = wreckPosition;
      orientation_ = wreckRotation;
    }
    for (int i = 0; i < kRigSegmentCount; ++i) {
      glm::vec3 limbPos;
      glm::quat limbRot;
      if (world_->ragdollTransform(ragdollHandle_, i, limbPos, limbRot)) {
        limbPosition_[i] = limbPos;
        limbOrientation_[i] = limbRot;
      }
    }

    for (WheelState& w : wheels_) {
      w.spinRate = damp(w.spinRate, 0.0f, bike::kCrashWheelSpinDamp, dt);
      w.spinAngle += w.spinRate * dt;
    }

    if (crashTimer_ >= bike::kRespawnDelay) placeAt(respawnPosition_, respawnYaw_);
    return;
  }

  // Scripted, not a ragdoll: fly, spin, grind along the dirt, then fade out and
  // let the respawn take over.
  tumbleVelocity_.y -= sim::kGravity * dt;
  position_ += tumbleVelocity_ * dt;

  const float floorY =
      terrain::height(position_.x, position_.z) + bike::kBodyContactClearance;
  if (position_.y < floorY) {
    position_.y = floorY;
    if (tumbleVelocity_.y < 0.0f) tumbleVelocity_.y = 0.0f;
    tumbleVelocity_.x *= 0.90f;
    tumbleVelocity_.z *= 0.90f;
    tumbleSpin_ *= 0.94f;  // dirt scrubs the spin off
  }

  const glm::quat tumble =
      glm::angleAxis(tumbleSpin_ * dt, tumbleAxis_) *
      glm::angleAxis(tumbleSpin_ * bike::kTumbleTwistRatio * dt, kWorldUp);
  orientation_ = glm::normalize(tumble * orientation_);

  for (WheelState& w : wheels_) {
    w.spinRate = damp(w.spinRate, 0.0f, bike::kCrashWheelSpinDamp, dt);
    w.spinAngle += w.spinRate * dt;
  }

  // Back to the last cairn passed, not the trailhead - a crash must never undo
  // the ground the rider has already covered. placeAt (not reset) leaves the
  // trailhead alone, so R still goes to the top.
  if (crashTimer_ >= bike::kRespawnDelay) placeAt(respawnPosition_, respawnYaw_);
}

// --- Tricks and scoring ----------------------------------------------------
// Everything here is measured off the rotation the chassis actually made, never
// off the key the rider was holding. The counters are signed, which is what
// lets a flip be told from a backflip and a whip from a swing the other way.

void Bike::beginAirTracking() {
  airPitchRot_ = 0.0f;
  airRollRot_ = 0.0f;
  airYawRot_ = 0.0f;
  airWhipSteps_ = 0;
  airFlipCount_ = 0;
  airSpinCount_ = 0;
}

void Bike::accumulateAirRotation(float dt) {
  // Project this step's angular velocity onto the three axes the tricks are
  // named after. These are the chassis's own axes, taken as they are right now:
  // half way through a flip a "flip" is still rotation about the bike's lateral
  // axis, not the world's.
  const glm::vec3 pitchAxis = orientation_ * kLocalX;       // flips
  const glm::vec3 rollAxis = orientation_ * kLocalForward;  // whips
  airPitchRot_ += glm::dot(angularVelocity_, pitchAxis) * dt;
  airRollRot_ += glm::dot(angularVelocity_, rollAxis) * dt;
  airYawRot_ += glm::dot(angularVelocity_, kWorldUp) * dt;
  raiseCompletedTricks();
}

void Bike::raiseCompletedTricks() {
  // Whips pay by the whole 45 deg of swing, each step on top of the last, so
  // leaning further is worth more than flicking it and letting go. Each step
  // pays for its own 45 deg - 126 points apiece, 504 for a full 180 - which is
  // what keeps a long hold from being paid for twice over.
  const float whipStep = tricks::kWhipStepDegrees * kPi / 180.0f;
  const int whipStepPoints =
      static_cast<int>(std::lround(tricks::kWhipStepDegrees * tricks::kWhipPointsPerDeg));
  const int whipSteps = static_cast<int>(std::abs(airRollRot_) / whipStep);
  while (airWhipSteps_ < whipSteps) {
    ++airWhipSteps_;
    TrickAward award;
    award.kind = TrickAward::Kind::kWhip;
    award.amount =
        static_cast<int>(std::lround(airWhipSteps_ * tricks::kWhipStepDegrees));
    award.points = whipStepPoints;
    award.backwards = airRollRot_ < 0.0f;
    pendingPoints_ += award.points;
    pushAward(award);
  }

  // A flip is a whole 360 about the chassis lateral axis. Anything short of
  // that is not a flip at all - it just lands the rider on their head. The
  // small tolerance is for the rotation the self-levelling finishes off: it
  // closes on level asymptotically, so a flopped-and-squared bike stops a
  // fraction of a degree shy of the full 360 (see tricks::kRotationTolerance).
  const int flips = static_cast<int>((std::abs(airPitchRot_) +
                                      tricks::kRotationTolerance) /
                                     (2.0f * kPi));
  while (airFlipCount_ < flips) {
    ++airFlipCount_;
    TrickAward award;
    award.kind = TrickAward::Kind::kFlip;
    award.amount = airFlipCount_;
    award.points = tricks::kFlipPoints;
    award.backwards = airPitchRot_ < 0.0f;
    pendingPoints_ += award.points;
    pushAward(award);
  }

  // ...and a spin is a whole 360 of yaw.
  const int spins = static_cast<int>((std::abs(airYawRot_) +
                                      tricks::kRotationTolerance) /
                                     (2.0f * kPi));
  while (airSpinCount_ < spins) {
    ++airSpinCount_;
    TrickAward award;
    award.kind = TrickAward::Kind::kSpin;
    award.amount = airSpinCount_ * 360;
    award.points = tricks::kSpinPoints;
    award.backwards = airYawRot_ < 0.0f;
    pendingPoints_ += award.points;
    pushAward(award);
  }
}

void Bike::bankPending() {
  // A clean landing with nothing earned is just a clean landing: it neither pays
  // nor extends the chain.
  if (pendingPoints_ <= 0) return;

  const int payout = pendingPoints_ * comboMultiplier_;
  score_ += payout;
  if (payout > bestTrick_) bestTrick_ = payout;

  TrickAward bank;
  bank.kind = TrickAward::Kind::kBank;
  bank.points = payout;
  bank.multiplier = comboMultiplier_;
  pushAward(bank);
  pendingPoints_ = 0;

  // The multiplier in force is spent on this payout, then steps up for whatever
  // comes next inside the window.
  const int before = comboMultiplier_;
  if (comboMultiplier_ < tricks::kMaxMultiplier) ++comboMultiplier_;
  comboTimer_ = tricks::kComboWindow;
  if (comboMultiplier_ > bestCombo_) bestCombo_ = comboMultiplier_;
  if (comboMultiplier_ > before) {
    TrickAward chain;
    chain.kind = TrickAward::Kind::kCombo;
    chain.multiplier = comboMultiplier_;
    pushAward(chain);
  }
}

void Bike::discardPending() {
  // The dirt takes the trick but never the banked score: that is the whole point
  // of calling the points pending.
  pendingPoints_ = 0;
  comboMultiplier_ = 1;
  comboTimer_ = 0.0f;
}

void Bike::pushAward(const TrickAward& award) {
  if (awardCount_ < tricks::kMaxPopups) {
    awards_[awardCount_++] = award;
    return;
  }
  // Queue full: drop the oldest, so the newest award is always the one shown.
  for (int i = 1; i < tricks::kMaxPopups; ++i) awards_[i - 1] = awards_[i];
  awards_[tricks::kMaxPopups - 1] = award;
}

void Bike::step(const BikeInput& input, float dt) {
  if (dt <= 0.0f) return;
  ++g_simTick;  // fixed-step index, carried on every crash event
  if (input.reset) {
    reset(spawnPosition_, spawnYaw_);
    return;
  }
  if (state_ == RideState::kTumbling) {
    stepTumble(dt);
    return;
  }

  const float throttle = clamp(input.throttle, -1.0f, 1.0f);
  const float steerInput = clamp(input.steer, -1.0f, 1.0f);

  const glm::vec3 chassisUp = up();
  const glm::vec3 chassisFwd = forward();

  tucked_ = input.tuck;

  // --- 1. Suspension -------------------------------------------------------
  updateSuspension(dt);

  const bool hadContact = wheels_[0].grounded || wheels_[1].grounded;
  airborneGrace_ = hadContact ? 0.12f : std::max(0.0f, airborneGrace_ - dt);
  const bool wasAirborne = airborne_;
  const bool grounded = hadContact || airborneGrace_ > 0.0f;
  airborne_ = !grounded;

  const bool landed = wasAirborne && !airborne_;
  const float airTimeAtTouchdown = airTime_;

  if (airborne_) {
    airTime_ += dt;
    groundedTime_ = 0.0f;
  } else {
    airTime_ = 0.0f;
    groundedTime_ += dt;
    if (landed && airTimeAtTouchdown > 0.05f) {
      lastLandingImpact_ = std::max(-glm::dot(velocity_, chassisUp), 0.0f);
    }
    // The combo is a chain of landings, so its window only runs with the wheels
    // down: a long flight neither burns the chain nor extends it.
    if (comboTimer_ > 0.0f) {
      comboTimer_ = std::max(0.0f, comboTimer_ - dt);
      if (comboTimer_ <= 0.0f) comboMultiplier_ = 1;
    }
  }

  // Wheels just left the ground: this is where the trick counting starts.
  if (!wasAirborne && airborne_) {
    beginAirTracking();
    if (speed() > 4.5f && jumpPop_ < 0.25f) {
      jumpPop_ = 0.65f;
      ++jumpSerial_;
    }
  }

  // --- 2. Traction plane ---------------------------------------------------
  const glm::vec3 groundUp =
      airborne_ ? chassisUp : glm::normalize(glm::mix(chassisUp, groundNormal_, 0.75f));
  glm::vec3 groundFwd = chassisFwd - groundUp * glm::dot(chassisFwd, groundUp);
  if (glm::dot(groundFwd, groundFwd) < 1e-6f) groundFwd = glm::vec3(0.0f, 0.0f, 1.0f);
  groundFwd = glm::normalize(groundFwd);
  const glm::vec3 groundRight = glm::normalize(glm::cross(groundFwd, groundUp));

  const float vF = glm::dot(velocity_, groundFwd);
  const float vR = glm::dot(velocity_, groundRight);

  // How far up the "you cannot ride this" ramp we are: 0 on anything gentle, 1
  // on a face too steep to hold. The grade is read off the terrain itself and
  // not off the chassis, which still lags the ground on the way into a pitch.
  const glm::vec3 supportNormal =
      airborne_ ? kWorldUp : terrain::normal(position_.x, position_.z);
  const float slope = std::acos(clamp(supportNormal.y, 0.0f, 1.0f));
  const float steep = smoothstep(bike::kGripSlope, bike::kMaxRideSlope, slope);

  glm::vec3 accel(0.0f, -sim::kGravity, 0.0f);

  // Everything the dirt does to the bike - drive, brakes, rolling resistance,
  // the fall-line pull, tyre grip - needs a wheel actually on it. The smoothed
  // `airborne_` flag keeps `grounded` for a grace window after the ray drops
  // out (see above), which is right for the trick and landing logic but wrong
  // here: it let a hop keep pedalling for a tenth of a second in mid-air, which
  // is where the "a jump hands out free km/h" complaint came from. Real contact
  // (hadContact) is the honest gate.
  if (!airborne_ && hadContact) {
    // Losing the slope costs the tyre its drive: past a grade it can hold, a
    // pedal is worth less and less, and at the ride limit there is no drive
    // left at all.
    const float drive = 1.0f - steep;

    if (throttle > 0.0f) {
      // Torque-limited at the bottom (constant force), power-limited on top
      // (force = power / velocity). The crossover is where the two meet.
      const float vForward = std::max(std::abs(vF), 0.5f);
      float driveForce = std::min(bike::kPedalForce, bike::kPedalPower / vForward);
      // The legs stop helping at kPedalSpeedCap (45 km/h). Fade it out over the
      // last fraction so the cut is firm without flickering on and off at the
      // limit. Gravity can still push the bike past this on a descent.
      const float capFade =
          clamp01((bike::kPedalSpeedCap - vF) / bike::kPedalCapFade);
      driveForce *= capFade;
      accel += groundFwd * (throttle * driveForce * drive / bike::kMass);
    } else if (throttle < 0.0f && std::abs(vF) > 0.05f) {
      // Brakes always oppose the direction of travel.
      const float direction = vF > 0.0f ? 1.0f : -1.0f;
      accel += groundFwd *
               (-direction * -throttle * bike::kBrakeForce * drive / bike::kMass);
    }

    // ...and the dirt takes the surplus back as rolling resistance.
    accel += groundFwd *
             (-bike::kRollResist * (1.0f + steep * bike::kSlopeRollGain) * vF / bike::kMass);

    // Past the grip slope the fall line pulls the bike down on top of the
    // gravity it already feels. That is what makes a steep face something the
    // bike slides off rather than something it perches on.
    if (steep > 0.0f) {
      glm::vec3 downhill(-supportNormal.x, 0.0f, -supportNormal.z);
      const float len = glm::length(downhill);
      if (len > 1e-4f) {
        accel += (downhill / len) *
                 (sim::kGravity * std::sin(slope) * bike::kSlopeSlide * steep);
      }
    }

    // Tyre grip: bleed sideways velocity, less of it at speed so fast corners
    // drift a little instead of railing.
    const float speedNorm = clamp01(std::abs(vF) / bike::kMaxSpeed);
    const float grip = lerp(bike::kGripLowSpeed, bike::kGripHighSpeed, speedNorm);
    accel += groundRight * (-clamp(vR, -bike::kGripSideClamp, bike::kGripSideClamp) * grip);
  }

  // --- 3. Preload jump -----------------------------------------------------
  // Hold to squash the springs into the dirt, release to pop. The charge fills
  // over kPreloadChargeTime, so a panicked tap still gives a small hop. The pop
  // is an impulse rather than a modelled spring rebound: that is what keeps it
  // repeatable at 30 m/s.
  if (!airborne_ && input.preload) {
    preloadCharge_ = clamp01(preloadCharge_ + dt / bike::kPreloadChargeTime);
    accel -= groundUp * bike::kPreloadAccel;
  }
  if (preloadHeld_ && !input.preload) {
    if (!airborne_ && preloadCharge_ >= bike::kMinJumpCharge) {
      // Straight up, in world space. A hop is a pop, not a push: popping along
      // the ground normal shoved the bike down the fall line - a slope's normal
      // leans downhill - so every hop on a descent handed out free km/h.
      velocity_ += kWorldUp * (bike::kJumpSpeed * preloadCharge_);
      // A little forward reach, but only from a crawl. This is added speed, so
      // it is the one part of a hop the speedo is allowed to feel, and the fade
      // takes it to zero by the time the bike is actually rolling - at pace the
      // bike already carries the reach, and adding it there just spikes the
      // speedo every hop.
      const float reach = clamp01(1.0f - std::abs(vF) / bike::kJumpForwardFadeSpeed);
      velocity_ += groundFwd * (bike::kJumpForward * preloadCharge_ * reach);
      jumpPop_ = clamp01(0.45f + 0.55f * preloadCharge_);
      lastSuspensionStroke_ = preloadCharge_;
      ++jumpSerial_;
      ++suspensionSerial_;
    }
    preloadCharge_ = 0.0f;
  }
  preloadHeld_ = input.preload;

  // --- 4. Drag (the tuck is the rider getting low out of the wind) ---------
  const float dragCoefficient = bike::kAirDrag * (tucked_ ? bike::kTuckDragScale : 1.0f);
  const float vmag = glm::length(velocity_);
  if (vmag > 0.05f) {
    accel += -(velocity_ / vmag) * (dragCoefficient * vmag * vmag / bike::kMass);
  }

  velocity_ += accel * dt;

  // A face past the ride limit is a wall, not a ramp. The height field is
  // single-valued, so the safety net at the end of this step would otherwise
  // teleport the chassis straight up onto whatever it is facing - which is
  // exactly how the bike used to ride vertical faces and "climb" buildings.
  // Uphill motion is refused here, before the position integrates, so the bike
  // stalls against the face and the fall-line pull above takes it back down.
  if (!airborne_ && supportNormal.y < std::cos(bike::kMaxRideSlope)) {
    glm::vec3 upHill(-supportNormal.x, 0.0f, -supportNormal.z);
    const float len = glm::length(upHill);
    if (len > 1e-4f) {
      upHill /= len;
      const float intoFace = glm::dot(velocity_, upHill);
      if (intoFace > 0.0f) velocity_ -= upHill * intoFace;
    }
  }

  // Trees and rocks are the only thing here the heightfield cannot see, so the
  // step is trimmed against them on the way through.
  position_ += clampMotion(velocity_ * dt);

  // A hard obstacle hit runs the landing rule, which may just have called the
  // crash. Nothing below applies to a bike that is now tumbling, so end the
  // step the same way the landing path does.
  if (state_ == RideState::kTumbling) {
    discardPending();
    return;
  }

  // --- 5. Steering ---------------------------------------------------------
  {
    // A moving bike steers by pointing its front wheel, and authority winds in
    // with ground speed: dead while stopped, full by a walking pace. But a
    // parked bike that cannot point anywhere is no fun to play, so a standing
    // start keeps an arcade allowance of the bars (kStandstillSteer) - enough to
    // walk the bike round on the spot. Rolling authority takes back over as soon
    // as the bike is actually moving, so this only touches the stopped case.
    const float rolling = smoothstep(0.0f, 3.0f, std::abs(vF));
    const float standstill = airborne_ ? 0.0f : bike::kStandstillSteer;
    const float speedAuthority = std::max(rolling, standstill);
    // The key is on or off, but real bars wind on over a moment, so the input is
    // slewed: a flick gives a gentle nudge rather than an instant full-lock smack.
    steerSmooth_ = damp(steerSmooth_, steerInput, 6.0f, dt);

    const float speedNorm = clamp01(std::abs(vF) / bike::kMaxSpeed);
    const float maxRate = lerp(bike::kMaxSteerRate, bike::kMinSteerRate, speedNorm);
    const float airborneScale = airborne_ ? 0.45f : 1.0f;
    // Heading is (sin yaw, 0, cos yaw): steering right means yaw decreases.
    const float targetYawRate =
        -steerSmooth_ * maxRate * airborneScale * speedAuthority;
    yawRate_ = damp(yawRate_, targetYawRate, 9.0f, dt);
    yaw_ += yawRate_ * dt;
    steerAngle_ = damp(steerAngle_, -steerSmooth_ * 0.42f, 10.0f, dt);
  }

  // --- 6. Lean -------------------------------------------------------------
  {
    // Positive roll tips the bike toward the rider's right (see updateOrientation),
    // which is the way a right-hand turn leans, so steer and lean share a sign.
    const float speedNorm = clamp01(std::abs(vF) / 14.0f);
    const float leanTarget = airborne_ ? 0.0f : steerSmooth_ * bike::kLeanMax * speedNorm;
    roll_ = damp(roll_, leanTarget, airborne_ ? 3.0f : 6.5f, dt);
  }

  // --- 7. Pitch spring: weight transfer plus what the wheels are doing -----
  {
    const float vFAfter = glm::dot(velocity_, groundFwd);
    const float longitudinalAccel = (vFAfter - vF) / dt;
    const float torque =
        -longitudinalAccel * bike::kMass * kComHeight + suspensionPitchTorque_;
    const float target =
        clamp(torque / bike::kPitchSpring, -bike::kPitchClamp, bike::kPitchClamp);
    const float omega = bike::kPitchRate;
    const float pitchAccel = (omega * omega) * (target - pitchOffset_) -
                             2.0f * bike::kPitchDamping * omega * pitchOffsetRate_;
    pitchOffsetRate_ += pitchAccel * dt;
    pitchOffset_ = clamp(pitchOffset_ + pitchOffsetRate_ * dt,
                         -bike::kPitchClamp * 1.6f, bike::kPitchClamp * 1.6f);
  }

  // --- 8. Wheels -----------------------------------------------------------
  for (int i = 0; i < 2; ++i) {
    WheelState& w = wheels_[i];
    float targetSpin = airborne_ ? w.spinRate : vF / bike::kWheelRadius;
    // Rear wheel drags/skids visually under heavy braking while the front rolls.
    if (i == 0 && !airborne_ && brakingFactor_ > 0.45f) {
      targetSpin *= clamp01(1.0f - (brakingFactor_ - 0.35f) * 1.25f);
    }
    w.spinRate = damp(w.spinRate, targetSpin, airborne_ ? 0.35f : 22.0f, dt);
    w.spinAngle += w.spinRate * dt;
  }

  // --- 8b. Cranks & rider animation channels -------------------------------
  {
    const bool pedalling = hadContact && !airborne_ && throttle > 0.0f;
    if (pedalling) {
      const float cadence = std::abs(vF) / rig::kDevPerCrankRev * 60.0f;
      pedalRPM_ = clamp(cadence, rig::kCadenceMin, rig::kCadenceMax);
    } else {
      pedalRPM_ = damp(pedalRPM_, 0.0f, rig::kCadenceFreewheel, dt);
    }
    crankAngle_ += (pedalRPM_ / 60.0f) * (2.0f * kPi) * dt;
    if (crankAngle_ > 2.0f * kPi) crankAngle_ -= 2.0f * kPi;
    if (crankAngle_ < 0.0f) crankAngle_ += 2.0f * kPi;

    // When coasting downhill or airborne, riders level their pedals horizontally
    // (crankAngle = pi/2 or 3*pi/2, where cos(a) == 0) in MTB attack stance.
    if (!pedalling && pedalRPM_ < 6.0f && (std::abs(vF) > 2.5f || airborne_)) {
      const float d1 = std::abs(crankAngle_ - 0.5f * kPi);
      const float d2 = std::abs(crankAngle_ - 1.5f * kPi);
      const float levelTarget = (d1 <= d2) ? (0.5f * kPi) : (1.5f * kPi);
      crankAngle_ = damp(crankAngle_, levelTarget, 4.5f, dt);
    }

    brakingFactor_ = throttle < 0.0f ? clamp01(-throttle)
                                     : damp(brakingFactor_, 0.0f, 6.0f, dt);

    // Smooth visual rider animation envelopes (purely visual; physics untouched).
    tuckSmooth_ = damp(tuckSmooth_, tucked_ ? 1.0f : 0.0f, 9.5f, dt);
    jumpPop_ = damp(jumpPop_, 0.0f, 5.5f, dt);
    landingSquat_ = damp(landingSquat_, 0.0f, 6.2f, dt);
    tunnelDuck_ = damp(tunnelDuck_, underTunnelCover_ ? 1.0f : 0.0f, 8.5f, dt);
    gatePulse_ = std::max(0.0f, gatePulse_ - dt * 2.2f);
    scrapeFlinch_ = damp(scrapeFlinch_, 0.0f, 6.5f, dt);
    scrapeBarKick_ = damp(scrapeBarKick_, 0.0f, 14.0f, dt);

    const float targetAirRoll = airborne_ ? clamp(input.roll, -1.0f, 1.0f) : 0.0f;
    const float targetAirPitch = airborne_ ? clamp(input.pitch, -1.0f, 1.0f) : 0.0f;
    airRollAnim_ = damp(airRollAnim_, targetAirRoll, 7.5f, dt);
    airPitchAnim_ = damp(airPitchAnim_, targetAirPitch, 7.5f, dt);

    // Stone / stair / rough-drop chatter vibration on bars, fork and forearms.
    const bool roughRide =
        !airborne_ && std::abs(vF) > 3.5f && (onRockSurface_ || maxWheelTravelRate_ > 1.05f);
    const float chatterTarget =
        roughRide ? clamp01(std::max(onRockSurface_ ? 0.75f : 0.0f,
                                     maxWheelTravelRate_ / 3.5f) *
                            clamp01(std::abs(vF) / 10.0f))
                  : 0.0f;
    chatterAmp_ = damp(chatterAmp_, chatterTarget, 12.0f, dt);
    chatterPhase_ += (38.0f + 18.0f * clamp01(std::abs(vF) / 20.0f)) * dt;
    if (chatterPhase_ > 2.0f * kPi) chatterPhase_ -= 2.0f * kPi;
  }

  updateOrientation(input, dt);

  // --- 9. Safety net: the chassis can never end up under the terrain -------
  {
    float groundY = terrain::height(position_.x, position_.z);
    // On a bridge edge one wheel may still sit on the deck while the chassis
    // has drifted over the drop; taking that wheel's contact as the floor keeps
    // the chassis up on the last wheel instead of punching through the railing.
    // But a wheel that has simply rolled onto a small bump must not jack the
    // chassis into the air - only a contact clearly above the chassis ground is
    // treated as a drop-off edge, not a metre-scale lump in the terrain.
    for (int i = 0; i < 2; ++i) {
      if (wheels_[i].grounded && wheels_[i].contactPoint.y - groundY > 1.5f) {
        groundY = wheels_[i].contactPoint.y;
      }
    }
    const float minY = groundY + (kRayLength - bike::kSusMaxTravel) - bike::kMountY;
    if (position_.y < minY) {
      position_.y = minY;
      // Stop only the motion into the surface. Zeroing the world-vertical
      // component threw away the several metres per second the bike carries
      // *along* a steep slope - exactly the speed it needs to stay on the ground.
      const glm::vec3 n = terrain::normal(position_.x, position_.z);
      const float intoSurface = glm::dot(velocity_, n);
      if (intoSurface < 0.0f) velocity_ -= n * intoSurface;
    }
  }

  // --- 10. Landing judgement ----------------------------------------------
  if (landed && airTimeAtTouchdown > bike::kLandingMinAirTime) {
    const float closing = -glm::dot(velocity_, groundNormal_);
    if (judgeTouchdown(groundNormal_, hadContact, closing)) {
      discardPending();
      return;
    }
    bankPending();
  } else if (airborne_ && airTime_ > bike::kLandingMinAirTime) {
    // A bike that lands on its side has no wheel ray pointing at the ground, so
    // the frame reaching the dirt is the only contact there is left to judge.
    const float groundY = terrain::height(position_.x, position_.z);
    if (position_.y - groundY < bike::kBodyContactClearance) {
      const glm::vec3 n = terrain::normal(position_.x, position_.z);
      const float closing = -glm::dot(velocity_, n);
      if (judgeTouchdown(n, false, closing)) {
        discardPending();
        return;
      }
      bankPending();
    }
  }

  // --- 10b. The suspension eats the landing --------------------------------
  // A clean touchdown is the springs taking the rider's fall, not the chassis
  // floating on through it. Only the part of the arrival that drives into the
  // surface is handed over, and almost all of it is absorbed, so the bike squats
  // and plants; the tenth left over rebounds a little so it still feels alive.
  // This runs after the judgement, so it can never soften a crash.
  if (landed && airTimeAtTouchdown > bike::kLandingMinAirTime) {
    const float closing = -glm::dot(velocity_, groundNormal_);
    if (closing > 0.0f) {
      velocity_ += groundNormal_ * (closing * bike::kLandingAbsorb);
      // The weight lands on the front wheel: a nose-down kick proportional to
      // how hard it came down, which the pitch spring then settles out.
      pitchOffsetRate_ += clamp01(closing / bike::kLandingHeavyImpact) *
                          bike::kLandingPitchKick;
      landingSquat_ = std::max(landingSquat_, clamp01(closing / 8.5f));
    }
  }

  const float spd = speed();
  if (spd > topSpeed_) topSpeed_ = spd;

  // --- Arcade speed cap, applied last so the safety net's tangent projection
  // cannot push horizontal speed back over the limit. -----------------------
  const float speedCap = bike::kMaxSpeed * (tucked_ ? bike::kTuckSpeedGain : 1.0f);
  if (spd > speedCap) {
    const float scale = speedCap / spd;
    velocity_.x *= scale;
    velocity_.z *= scale;
  }
}

}  // namespace trails
