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
  /** The direction to sit behind, on the ground plane, or `fallback` if none. */
  glm::vec3 flatHeading(const Bike& bike, const glm::vec3& fallback) const;

  glm::vec3 position_{0.0f};
  glm::vec3 lookTarget_{0.0f};
  /**
   * The direction the camera sits behind the rider, held on the ground plane.
   *
   * Deliberately not read straight off the bike each frame: the chassis' own
   * forward swings through vertical half way through a flip and tumbles end
   * over end in a crash, so following it there whipped the camera right around
   * the rider - which is what made both flipping and crashing look like the
   * game had lost control. The heading follows where the rider is travelling
   * instead, and simply holds still while there is no travel to read.
   */
  glm::vec3 heading_{0.0f, 0.0f, 1.0f};
  float fov_ = 0.0f;
  float shake_ = 0.0f;
  float shakeTime_ = 0.0f;
};

}  // namespace trails
