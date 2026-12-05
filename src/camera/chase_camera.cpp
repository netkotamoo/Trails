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

struct Pose {
  glm::vec3 position{0.0f};
  glm::vec3 lookTarget{0.0f};
};

/** The pose the camera would sit at right now if it had no inertia at all. */
Pose idealPose(const Bike& bike, const glm::vec3& heading) {
  const glm::vec3 worldUp(0.0f, 1.0f, 0.0f);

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
  pose.position =
      bike.position() + up * camera::kHeight - forward * camera::kDistance;

  // If the hill would come between the camera and the rider, pull it forward.
  const glm::vec3 focus = bike.position() + up * 0.7f;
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

  pose.lookTarget =
      bike.position() + forward * camera::kLookAhead + up * camera::kLookHeight;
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

  // FOV stays tight until 40 km/h so low speed reads as effort, then opens up
  // with speed to sell the pace.
  const float fovSpeed = std::max(0.0f, bike.speed() - camera::kFovSpeedStart);
  const float fovRange = std::max(1.0f, bike::kMaxSpeed - camera::kFovSpeedStart);
  const float speedNorm = clamp01(fovSpeed / fovRange);
  const float targetFov = camera::kFovBase + camera::kFovSpeedGain * speedNorm;
  fov_ = math::damp(fov_, targetFov, 3.0f, dt);

  shake_ *= std::exp(-camera::kShakeDecay * dt);
  if (shake_ < 1e-4f) shake_ = 0.0f;
  shakeTime_ += dt;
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

  camera.position = eye;
  camera.view = glm::lookAt(eye, target, glm::vec3(0.0f, 1.0f, 0.0f));

  const float fov = fov_ > 1.0f ? fov_ : camera::kFovBase;
  camera.projection = glm::perspective(glm::radians(fov), aspect, 0.1f, 1600.0f);
  return camera;
}

void ChaseCamera::addShake(float amount) {
  shake_ = clamp(shake_ + amount, 0.0f, 1.0f);
}

}  // namespace trails
