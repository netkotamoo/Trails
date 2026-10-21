#pragma once
#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

namespace trails {

/**
 * Everything the player can ask the bike to do.
 *
 * Ground and air have their own axes, because the brief's one control table
 * gives the pedal and the steer the same keys as the mid-air pitch and whip.
 * Sharing them is what made a pedal held through a jump into an involuntary
 * front-flip, so on the keyboard the air gets the arrow keys instead
 * (see src/input/input.cpp). Gamepads keep the brief's mapping, where the
 * triggers pedal and the left stick flies: pitch and whip then arrive on their
 * own axes, and `steer` is fed the stick's horizontal as well so the whip axis
 * matches the brief.
 */
struct BikeInput {
  float throttle = 0.0f;  // +1 pedal, -1 brake
  float steer = 0.0f;     // -1 left, +1 right; ground steering
  float pitch = 0.0f;     // +1 nose down (front-flip), -1 nose up; air only
  float roll = 0.0f;      // -1/+1 whip to the rider's left/right; air only
  float spin = 0.0f;      // -1 spin left, +1 spin right; air only
  bool preload = false;   // hold to compress the suspension, release to jump
  bool tuck = false;      // aero tuck: less drag, more top speed
  bool reset = false;     // teleport back to the trailhead
};

/** The four measurements a landing is judged on. Angles in radians, speeds in m/s. */
struct LandingSample {
  float upAngle = 0.0f;       // bike up vs landing surface normal
  float headingError = 0.0f;  // facing vs direction of travel
  float impactSpeed = 0.0f;   // closing speed along the surface normal
  float spinRate = 0.0f;      // residual angular velocity
};

/** Why a landing was called: handy for tuning, and for the self-test. */
enum class LandingFactor {
  kClean = 0,
  kUpAlignment,   // 1. landed too far off the bike's own up axis
  kHeading,       // 2. facing too far from the direction of travel
  kImpactSpeed,   // 3a. hit too hard
  kResidualSpin,  // 3b. still spinning on touchdown
};

struct LandingVerdict {
  bool crash = false;
  LandingFactor factor = LandingFactor::kClean;
};

struct WheelState {
  bool grounded = false;
  float compression = 0.0f;  // metres of suspension travel used
  float load = 0.0f;         // N, spring force at this wheel
  glm::vec3 contactPoint{0.0f};
  glm::vec3 contactNormal{0.0f, 1.0f, 0.0f};
  float spinAngle = 0.0f;  // radians, visual
  float spinRate = 0.0f;   // rad/s
  float slip = 0.0f;       // 0..1, drive force over available traction
};

/**
 * Arcade raycast-suspension bike.
 *
 * Linear motion is integrated against gravity, two spring/damper wheel rays and
 * a traction model; the chassis attitude is driven toward the surface the wheels
 * actually touch, with a springy pitch offset that reacts to weight transfer so
 * braking dives and bumps kick. Airborne, the attitude integrates freely.
 */
class Bike {
 public:
  Bike();

  /**
   * Drops the bike upright on the terrain at `position` (y is taken from the
   * terrain) and remembers that spot as the trailhead spawn, so a later
   * BikeInput::reset drops the rider back here.
   */
  void reset(const glm::vec3& position, float yaw);

  /** Advance one fixed timestep. Always call with sim::kFixedDt. */
  void step(const BikeInput& input, float dt);

  /**
   * The three-factor landing rule, as a pure function so it can be tuned and
   * tested on its own. Factors 2 and 3 need real pace before they can fire, so
   * brushing the ground slowly is always forgiven.
   */
  static LandingVerdict judgeLanding(const LandingSample& sample);

  // --- Read-only state -----------------------------------------------------
  const glm::vec3& position() const { return position_; }
  const glm::quat& orientation() const { return orientation_; }
  const glm::vec3& velocity() const { return velocity_; }

  glm::vec3 forward() const;
  glm::vec3 up() const;
  glm::vec3 right() const;

  float speed() const;         // magnitude of horizontal velocity, m/s
  float forwardSpeed() const;  // signed, along the heading
  float yaw() const { return yaw_; }
  float yawRate() const { return yawRate_; }
  float steerAngle() const { return steerAngle_; }
  float leanAngle() const { return roll_; }
  float pitchOffset() const { return pitchOffset_; }

  bool airborne() const { return airborne_; }
  float airTime() const { return airTime_; }
  float lastLandingImpact() const { return lastLandingImpact_; }
  /** How much of the suspension travel the preload jump has charged, 0..1. */
  float preloadCharge() const { return preloadCharge_; }
  bool tucked() const { return tucked_; }

  /** True from the moment a landing is called a crash until the respawn. */
  bool crashed() const { return state_ == RideState::kTumbling; }
  /** 0 at the start of the tumble, 1 once the bike has finished tumbling. */
  float crashProgress() const;
  /** 1 while the bike is still visible, falling to 0 over the fade. */
  float crashAlpha() const;

  float topSpeed() const { return topSpeed_; }

  const WheelState& wheel(int index) const { return wheels_[index]; }
  /** 0 = rear, 1 = front. Chassis space, already includes suspension travel. */
  glm::vec3 wheelAxleLocal(int index) const;

  /** Height the centre of mass sits at when parked on flat ground. */
  static float restHeightAboveGround();

 private:
  enum class RideState { kRiding, kTumbling };

  void updateSuspension();
  void updateOrientation(const BikeInput& input, float dt);
  /** Runs the landing rule against the state at the moment of touchdown. */
  bool judgeTouchdown(const glm::vec3& surfaceNormal, bool hadContact, float impactSpeed);
  void beginTumble();
  void stepTumble(float dt);

  glm::vec3 position_{0.0f};
  glm::vec3 velocity_{0.0f};
  glm::vec3 spawnPosition_{0.0f};
  float spawnYaw_ = 0.0f;
  glm::quat orientation_{1.0f, 0.0f, 0.0f, 0.0f};
  glm::vec3 angularVelocity_{0.0f};

  float yaw_ = 0.0f;
  float yawRate_ = 0.0f;
  float steerAngle_ = 0.0f;
  float roll_ = 0.0f;         // current lean, radians (+ = leaning right)
  float pitchOffset_ = 0.0f;  // springy fore/aft attitude, radians (+ = nose down)
  float pitchOffsetRate_ = 0.0f;

  bool airborne_ = true;
  float airTime_ = 0.0f;
  float groundedTime_ = 0.0f;
  float airborneGrace_ = 0.0f;
  float lastLandingImpact_ = 0.0f;
  float topSpeed_ = 0.0f;

  bool tucked_ = false;
  float preloadCharge_ = 0.0f;
  bool preloadHeld_ = false;

  RideState state_ = RideState::kRiding;
  float crashTimer_ = 0.0f;
  glm::vec3 tumbleVelocity_{0.0f};
  glm::vec3 tumbleAxis_{1.0f, 0.0f, 0.0f};
  float tumbleSpin_ = 0.0f;

  float suspensionPitchTorque_ = 0.0f;

  glm::vec3 groundNormal_{0.0f, 1.0f, 0.0f};
  WheelState wheels_[2];
};

}  // namespace trails
