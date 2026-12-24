#include "camera/chase_camera.hpp"

#include <cmath>

#include <glm/gtc/matrix_transform.hpp>

#include "core/config.hpp"
#include "core/math_utils.hpp"
#include "world/terrain.hpp"

namespace trails {
namespace {

using math::clamp;
using math::clamp01;
using math::kPi;

// --- Directional crash shake -------------------------------------------------
// A crash throws the eye along the impact heading; the kick oscillates along
// that heading and rattles across it, then dies away quadratically over the
// duration addShake() was handed. Every number is modest on purpose: the shove
// is a read-out of how hard the hit was, never a way to paper over the physics.
constexpr float kDirShakeOmega      = 44.0f;  // rad/s, speed of the shove oscillation
constexpr float kDirShakeJitterHz   = 21.0f;  // Hz, sideways rattle across the shove
constexpr float kDirShakeAcrossGain = 0.45f;  // fraction of the shove felt sideways
constexpr float kDirShakeAimGain    = 0.5f;   // how much the aim point follows the eye

struct Pose {
  glm::vec3 position{0.0f};
  glm::vec3 lookTarget{0.0f};
};

/** The pose the camera would sit at right now if it had no inertia at all. */
Pose idealPose(const Bike& bike, const glm::vec3& heading) {
  const glm::vec3 worldUp(0.0f, 1.0f, 0.0f);

  // Follow the rider, not the machine. While he is on the bike the anchor is
  // the bike itself, so the riding camera is exactly as it was; the moment a
  // crash has thrown him onto the sixteen Jolt limbs the anchor becomes his own
  // chest, so the camera keeps him centred through the tumble instead of
  // staring at the wreck he left behind.
  const glm::vec3 anchor =
      bike.ragdollActive() ? bike.limbPosition(static_cast<int>(RigSegment::kChest))
                           : bike.position();

  // The heading is already flat, so the camera sits level behind the rider and
  // does not nose-dive when the bike pitches.
  const glm::vec3 forward = heading;

  // A little of the bike's own up, so the horizon rolls on off-camber terrain.
  // Only while the bike is the right way up, though: half way through a flip
  // its up points at the ground and blending that in rolled the whole horizon
  // over with it.
  const glm::vec3 up =
      glm::normalize(glm::mix(worldUp, bike.up(), 0.35f * clamp01(bike.up().y)));

  Pose pose;
  pose.position = anchor + up * camera::kHeight - forward * camera::kDistance;

  // If the hill would come between the camera and the rider, pull it forward.
  const glm::vec3 focus = anchor + up * 0.7f;
  const glm::vec3 toCamera = pose.position - focus;
  const float distance = glm::length(toCamera);
  if (distance > 1e-4f) {
    const glm::vec3 direction = toCamera / distance;
    const terrain::RayHit hit = terrain::raycast(focus, direction, distance);
    if (hit.hit) {
      const float pulled = clamp(hit.distance - 0.4f, 0.9f, distance);
      pose.position = focus + direction * pulled;
    }
  }

  pose.lookTarget = anchor + forward * camera::kLookAhead + up * camera::kLookHeight;
  return pose;
}

}  // namespace

void ChaseCamera::reset(const Bike& bike) {
  heading_ = flatHeading(bike, glm::vec3(0.0f, 0.0f, 1.0f));
  const Pose pose = idealPose(bike, heading_);
  position_ = pose.position;
  lookTarget_ = pose.lookTarget;
  fov_ = camera::kFovBase;
  shake_ = 0.0f;
  shakeTime_ = 0.0f;
  // A fresh start must not inherit last run's crash kick.
  shakeDir_ = glm::vec3(0.0f, 0.0f, 1.0f);
  shakeDirMag_ = 0.0f;
  shakeDirTime_ = 0.0f;
  shakeDirDur_ = 0.0f;
}

glm::vec3 ChaseCamera::flatHeading(const Bike& bike, const glm::vec3& fallback) const {
  // Where the rider is actually going, which is the one direction that stays
  // put when the chassis is busy flipping or tumbling.
  const glm::vec3 travel(bike.velocity().x, 0.0f, bike.velocity().z);
  if (glm::dot(travel, travel) > 4.0f) return glm::normalize(travel);

  // Too slow to read a direction off the velocity: use where the bike is
  // pointing, but only while it is the right way up. That is what keeps a
  // crash - which zeroes the velocity and then rolls the bike over - from
  // dragging the camera round with it.
  if (!bike.crashed() && bike.up().y > 0.5f) {
    const glm::vec3 pointed(bike.forward().x, 0.0f, bike.forward().z);
    if (glm::dot(pointed, pointed) > 1e-4f) return glm::normalize(pointed);
  }
  return fallback;
}

void ChaseCamera::update(const Bike& bike, float dt) {
  if (dt <= 0.0f) return;

  // Ease the heading onto the new one, taking the short way round, so a flip or
  // a crash can never snap the camera through the rider's own back.
  {
    const glm::vec3 desired = flatHeading(bike, heading_);
    const float from = std::atan2(heading_.x, heading_.z);
    const float to = std::atan2(desired.x, desired.z);
    float turn = to - from;
    while (turn > kPi) turn -= 2.0f * kPi;
    while (turn < -kPi) turn += 2.0f * kPi;
    const float maxTurn = camera::kHeadingRate * dt;
    const float angle = from + clamp(turn, -maxTurn, maxTurn);
    heading_ = glm::vec3(std::sin(angle), 0.0f, std::cos(angle));
  }

  const Pose pose = idealPose(bike, heading_);
  position_ = math::damp(position_, pose.position, camera::kPosLag, dt);
  // The aim point responds a touch faster, so the rider stays framed in corners.
  lookTarget_ = math::damp(lookTarget_, pose.lookTarget, camera::kPosLag * 1.4f, dt);

  // FOV holds a tight base lens at low speed, then widens faster and faster the
  // quicker you go, with no plateau - the warp itself is the "too fast" cue.
  const float over = std::max(0.0f, bike.speed() - camera::kFovSpeedStart);
  const float targetFov = std::min(camera::kFovMax,
      camera::kFovBase + camera::kFovGainLin * over
                       + camera::kFovGainQuad * over * over);
  fov_ = math::damp(fov_, targetFov, 3.0f, dt);

  shake_ *= std::exp(-camera::kShakeDecay * dt);
  if (shake_ < 1e-4f) shake_ = 0.0f;
  shakeTime_ += dt;

  // The directional crash kick runs on its own clock and dies on its own
  // duration, so an impact's shove lasts exactly as long as it was given to
  // last regardless of framerate.
  if (shakeDirMag_ > 0.0f) {
    shakeDirTime_ += dt;
    if (shakeDirTime_ >= shakeDirDur_) {
      shakeDirMag_ = 0.0f;
      shakeDirTime_ = 0.0f;
      shakeDirDur_ = 0.0f;
    }
  }
}

CameraView ChaseCamera::view(float aspect) const {
  CameraView camera;

  glm::vec3 eye = position_;
  glm::vec3 target = lookTarget_;

  if (shake_ > 1e-4f) {
    const float t = shakeTime_ * 9.0f;
    const glm::vec3 jitter(math::valueNoise(t, 3.1f), math::valueNoise(t + 17.0f, 7.7f),
                           math::valueNoise(t + 41.0f, 5.3f));
    eye += jitter * (shake_ * 0.28f);
    target += jitter * (shake_ * 0.14f);
  }

  // The directional crash shove: an oscillation along the impact heading with a
  // smaller rattle across it, riding a quadratic fall to zero over its life.
  if (shakeDirMag_ > 0.0f && shakeDirDur_ > 1e-4f) {
    const float u = clamp01(shakeDirTime_ / shakeDirDur_);
    const float env = (1.0f - u) * (1.0f - u);

    glm::vec3 along(shakeDir_.x, 0.0f, shakeDir_.z);
    if (glm::dot(along, along) < 1e-6f) along = glm::vec3(0.0f, 0.0f, 1.0f);
    along = glm::normalize(along);
    glm::vec3 across = glm::cross(along, glm::vec3(0.0f, 1.0f, 0.0f));
    if (glm::dot(across, across) < 1e-6f) across = glm::vec3(1.0f, 0.0f, 0.0f);
    across = glm::normalize(across);

    const float shove = std::sin(shakeDirTime_ * kDirShakeOmega);
    const float rattle = math::valueNoise(shakeDirTime_ * kDirShakeJitterHz, 11.3f);
    const glm::vec3 offset =
        (along * shove + across * (rattle * kDirShakeAcrossGain)) * (shakeDirMag_ * env);
    eye += offset;
    target += offset * kDirShakeAimGain;
  }

  camera.position = eye;
  camera.view = glm::lookAt(eye, target, glm::vec3(0.0f, 1.0f, 0.0f));

  const float fov = fov_ > 1.0f ? fov_ : camera::kFovBase;
  camera.projection = glm::perspective(glm::radians(fov), aspect, 0.1f, 1600.0f);
  return camera;
}

void ChaseCamera::addShake(float amount) {
  shake_ = clamp(shake_ + amount, 0.0f, 1.0f);
}

void ChaseCamera::addShake(const glm::vec3& direction, float magnitude, float duration) {
  if (magnitude <= 0.0f || duration <= 0.0f) return;
  // Only the flat heading matters, so a bike slamming down a slope does not
  // fling the eye at the sky.
  const glm::vec3 flat(direction.x, 0.0f, direction.z);
  if (glm::dot(flat, flat) > 1e-6f) shakeDir_ = glm::normalize(flat);
  // Hold the strongest kick in flight rather than cutting a big hit short for a
  // smaller one landing on top of it.
  shakeDirMag_ = magnitude > shakeDirMag_ ? magnitude : shakeDirMag_;
  shakeDirDur_ = duration;
  shakeDirTime_ = 0.0f;
}

}  // namespace trails
