#pragma once
#include <glm/glm.hpp>

#include "bike/bike.hpp"
#include "render/renderer.hpp"

namespace trails {

/**
 * Third-person chase camera.
 *
 * Follows the bike with exponential lag, widens the field of view with speed,
 * pulls itself in when the terrain would otherwise come between it and the
 * rider, and can be kicked for landings and crashes.
 */
class ChaseCamera {
 public:
  /** Snaps straight to the ideal pose. Use on spawn, not every frame. */
  void reset(const Bike& bike);

  void update(const Bike& bike, float dt);

  CameraView view(float aspect) const;

  const glm::vec3& position() const { return position_; }

  /** Feeds the shake envelope; 0 = steady, 1 = a solid hit. */
  void addShake(float amount);

 private:
  glm::vec3 position_{0.0f};
  glm::vec3 lookTarget_{0.0f};
  float fov_ = 0.0f;
  float shake_ = 0.0f;
  float shakeTime_ = 0.0f;
};

}  // namespace trails
