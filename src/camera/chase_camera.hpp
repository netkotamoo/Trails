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

  /** Feeds the omni-directional shake envelope; 0 = steady, 1 = a solid hit.
   *  Used by the landing thud, which has no meaningful direction. */
  void addShake(float amount);

  /**
   * A directional kick, for a crash that has a direction in it.
   *
   * `direction` is the way the eye is thrown; only its horizontal heading is
   * used, so a bike slamming down a slope reads as a shove along the impact
   * rather than a lurch toward the sky. `magnitude` is the peak eye offset in
   * metres at the moment of the hit and `duration` how many seconds it takes to
   * die away. Both are exposed as named constants at every call site; the
   * amplitude is deliberately modest - the shake sells the hit, it never stands
   * in for a physics fix.
   */
  void addShake(const glm::vec3& direction, float magnitude, float duration);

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
  // Omni-directional shake (landings): a scalar envelope driving noise on all
  // three axes at once.
  float shake_ = 0.0f;
  float shakeTime_ = 0.0f;
  // Directional shake (crashes): a decaying oscillation along a fixed world
  // heading, with a little rattle across it. Kept apart from `shake_` so the
  // two can be scaled independently - a landing should never shove the camera
  // sideways, and a crash should never be mistaken for a run of small hits.
  glm::vec3 shakeDir_{0.0f, 0.0f, 1.0f};  // unit, flat heading of the shove
  float shakeDirMag_ = 0.0f;              // m, peak eye offset of this kick
  float shakeDirTime_ = 0.0f;             // s, elapsed since the kick was applied
  float shakeDirDur_ = 0.0f;              // s, total life of this kick
};

}  // namespace trails
