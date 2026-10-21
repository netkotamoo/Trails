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

struct Pose {
  glm::vec3 position{0.0f};
  glm::vec3 lookTarget{0.0f};
};

/** The pose the camera would sit at right now if it had no inertia at all. */
Pose idealPose(const Bike& bike) {
  const glm::vec3 worldUp(0.0f, 1.0f, 0.0f);

  // Heading is flattened so the camera does not nose-dive when the bike pitches.
  glm::vec3 forward = bike.forward();
  forward.y = 0.0f;
  if (glm::dot(forward, forward) < 1e-6f) forward = glm::vec3(0.0f, 0.0f, 1.0f);
  forward = glm::normalize(forward);

  // A little of the bike's own up, so the horizon rolls on off-camber terrain.
  const glm::vec3 up = glm::normalize(glm::mix(worldUp, bike.up(), 0.35f));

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
  const Pose pose = idealPose(bike);
  position_ = pose.position;
  lookTarget_ = pose.lookTarget;
  fov_ = camera::kFovBase;
  shake_ = 0.0f;
  shakeTime_ = 0.0f;
}

void ChaseCamera::update(const Bike& bike, float dt) {
  if (dt <= 0.0f) return;

  const Pose pose = idealPose(bike);
  position_ = math::damp(position_, pose.position, camera::kPosLag, dt);
  // The aim point responds a touch faster, so the rider stays framed in corners.
  lookTarget_ = math::damp(lookTarget_, pose.lookTarget, camera::kPosLag * 1.4f, dt);

  const float speedNorm = clamp01(bike.speed() / bike::kMaxSpeed);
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
