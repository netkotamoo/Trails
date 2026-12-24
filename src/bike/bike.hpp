#pragma once
#include <array>

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

#include "bike/rider_rig.hpp"
#include "core/config.hpp"
#include "core/crash_event.hpp"

namespace trails {

namespace physics {
class World;
}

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
 * One thing the rider earned in the air, raised the moment it was completed.
 *
 * Points live on the award so the HUD can say "+1000" without knowing anything
 * about how tricks are scored, and the trick kinds are kept apart so a whip can
 * be drawn differently from a flip.
 */
struct TrickAward {
  enum class Kind { kWhip, kFlip, kSpin, kBank, kCombo };

  Kind kind = Kind::kWhip;
  int points = 0;      // what this award is worth on its own
  int amount = 0;      // whip/spin: degrees swung so far. flip: whole rotations
  int multiplier = 1;  // the multiplier in force (kBank and kCombo only)
  bool backwards = false;  // a backflip, or a whip to the rider's right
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
   * BikeInput::reset drops the rider back here. It also arms the crash respawn
   * here, so a fresh start (or a finish) sends a crash back to the top too.
   */
  void reset(const glm::vec3& position, float yaw);

  /**
   * Moves the crash respawn down the line without moving the bike: this is what
   * a passed cairn calls, so a crash puts the rider back at the last checkpoint
   * instead of the trailhead. The trailhead itself is untouched, so R still
   * returns to the top.
   */
  void setRespawnPoint(const glm::vec3& position, float yaw);

  /**
   * Gives the bike a collision world to feel its way around. Without one it
   * rides the bare heightfield: the ground is always handled here, but trees
   * and rocks only exist in the world, and only the world can stop the bike
   * driving straight through them.
   */
  void setWorld(physics::World* world) { world_ = world; }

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

  /**
   * The one crash event. Filled once, inside the step that called the crash,
   * and never mutated again, so the camera, the audio layer, the particle
   * burst and the ragdoll all read the same numbers instead of each
   * re-deriving their own. Only meaningful while crashed() is true.
   */
  const CrashEvent& lastCrashEvent() const { return crashEvent_; }
  /**
   * Bumped exactly once per crash. A consumer that wants to fire something on
   * the crash frame compares it against the value it saw last frame, which is
   * reliable even if a frame runs no simulation steps.
   */
  unsigned crashSerial() const { return crashSerial_; }
  /** 0 at the start of the tumble, 1 once the bike has finished tumbling. */
  float crashProgress() const;
  /** 1 while the bike is still visible, falling to 0 over the fade. */
  float crashAlpha() const;

  /**
   * True while a crash is being played out on Jolt bodies - the wreck box and
   * the sixteen-limb articulated rider - rather than the scripted tumble the
   * headless self-test still uses. When it is true, position()/orientation()
   * are the wreck body's pose and each limb has its own (limbPosition()).
   */
  bool ragdollActive() const { return ragdoll_; }
  /** One segment's world pose while the crash runs on Jolt bodies. The index is
   *  a RigSegment, in the order rider_rig.hpp lays the skeleton out. */
  const glm::vec3& limbPosition(int limb) const { return limbPosition_[limb]; }
  const glm::quat& limbOrientation(int limb) const { return limbOrientation_[limb]; }

  /** The pedalling payload: crank phase, cadence, speed, bars and lean. The
   *  drawn legs and the drawn cranks are both posed from this. */
  PedalPayload pedalPayload() const;
  /** Crank phase in radians; drives the cranks and the legs' IK. */
  float crankAngle() const { return crankAngle_; }
  /** Crank cadence in rpm, locked to ground speed while pedalling. */
  float pedalRPM() const { return pedalRPM_; }
  /** Smoothed brake application 0..1, for rider posture, rear skid and audio. */
  float brakingFactor() const { return brakingFactor_; }
  /** Visual handlebar shudder from rocky chatter and glancing obstacle scrapes. */
  float barChatterAngle() const;
  /** Peak wheel suspension travel speed this step (m/s), for damper & stone SFX. */
  float maxSuspensionTravelRate() const { return maxWheelTravelRate_; }

  // --- Gameplay & animation event stamps (monotonic across the session) ----
  unsigned jumpSerial() const { return jumpSerial_; }
  unsigned suspensionSerial() const { return suspensionSerial_; }
  float lastSuspensionStroke() const { return lastSuspensionStroke_; }
  unsigned scrapeSerial() const { return scrapeSerial_; }
  const glm::vec3& lastScrapePoint() const { return scrapePoint_; }
  const glm::vec3& lastScrapeNormal() const { return scrapeNormal_; }
  float lastScrapeStrength() const { return scrapeStrength_; }

  /** Feeds world-space animation cues (overhead tunnel roof, gate/cairn pass). */
  void setTunnelCover(bool underCover) { underTunnelCover_ = underCover; }
  void triggerGatePass() { gatePulse_ = 1.0f; }
  void setRockSurface(bool onRock) { onRockSurface_ = onRock; }

  float topSpeed() const { return topSpeed_; }

  // --- Milestone 4: tricks and scoring -------------------------------------
  /** Earned in the air, not yet banked. A crash throws these away. */
  int pendingPoints() const { return pendingPoints_; }
  /** Banked session score. Never goes down, not even after a crash. */
  int score() const { return score_; }
  /** Clean landings chain it: 1x on the first, capped at tricks::kMaxMultiplier. */
  int comboMultiplier() const { return comboMultiplier_; }
  int bestCombo() const { return bestCombo_; }
  /** Biggest single payout of the session: pending points times the multiplier. */
  int bestTrick() const { return bestTrick_; }
  /** Seconds left before the combo lapses. 0 when nothing is chained. */
  float comboTimeLeft() const { return comboTimer_; }

  /** Awards raised since the last clearAwards(), oldest first. */
  int awardCount() const { return awardCount_; }
  const TrickAward& award(int index) const { return awards_[index]; }
  void clearAwards() { awardCount_ = 0; }

  const WheelState& wheel(int index) const { return wheels_[index]; }
  /** 0 = rear, 1 = front. Chassis space, already includes suspension travel. */
  glm::vec3 wheelAxleLocal(int index) const;

  /** Height the centre of mass sits at when parked on flat ground. */
  static float restHeightAboveGround();

 private:
  enum class RideState { kRiding, kTumbling };

  /** Places the bike upright at `position` and clears its ride state, without
   *  touching where the trailhead or the crash respawn are. */
  void placeAt(const glm::vec3& position, float yaw);
  void updateSuspension(float dt);
  void updateOrientation(const BikeInput& input, float dt);
  /** Trims an intended step so the chassis does not sweep into a tree or rock
   *  it meets, and kills the velocity into that obstacle so the bike slides
   *  along it instead of bouncing off. Returns the motion that is allowed. */
  glm::vec3 clampMotion(glm::vec3 motion);
  /** Runs the landing rule against the state at the moment of touchdown. */
  bool judgeTouchdown(const glm::vec3& surfaceNormal, bool hadContact, float impactSpeed);
  void beginTumble();
  void stepTumble(float dt);

  // --- Tricks ---------------------------------------------------------------
  /** Clears the rotation counters as the wheels leave the ground. */
  void beginAirTracking();
  /** Adds this step's chassis rotation to the trick counters. */
  void accumulateAirRotation(float dt);
  /** Turns whole rotations and whole whip steps into awards and pending points. */
  void raiseCompletedTricks();
  /** Clean landing: pending points are paid out at the current multiplier. */
  void bankPending();
  /** Crash: pending points are lost and the combo chain breaks. */
  void discardPending();
  void pushAward(const TrickAward& award);

  glm::vec3 position_{0.0f};
  glm::vec3 velocity_{0.0f};
  glm::vec3 spawnPosition_{0.0f};
  float spawnYaw_ = 0.0f;
  // Where a crash returns the rider. Follows the trailhead by default, then
  // moves down the line as cairns are passed (see setRespawnPoint).
  glm::vec3 respawnPosition_{0.0f};
  float respawnYaw_ = 0.0f;
  glm::quat orientation_{1.0f, 0.0f, 0.0f, 0.0f};
  glm::vec3 angularVelocity_{0.0f};

  float yaw_ = 0.0f;
  float yawRate_ = 0.0f;
  float steerAngle_ = 0.0f;
  float steerSmooth_ = 0.0f;  // the input wound on over a moment, not a hard key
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

  // The one crash event, filled the instant a crash is called (see
  // beginTumble) and read by every system that reacts to it afterwards.
  CrashEvent crashEvent_{};
  unsigned crashSerial_ = 0;

  // --- Ragdoll --------------------------------------------------------------
  // When the game hands the bike a world, a crash spawns the wreck box plus a
  // sixteen-body articulated rider on Jolt, and the scripted tumble above steps
  // aside. There is no single rider collider: every one of the sixteen segments
  // is its own body, and these two arrays are their read-back world poses.
  bool ragdoll_ = false;    // a crash is running on Jolt bodies right now
  int wreckHandle_ = -1;    // the bike's box in the world
  int ragdollHandle_ = -1;  // the sixteen-limb rider in the world
  std::array<glm::vec3, kRigSegmentCount> limbPosition_{};
  std::array<glm::quat, kRigSegmentCount> limbOrientation_{};

  // Crank phase and cadence. The cranks are locked to ground speed while the
  // rider is pedalling (the drivetrain's development, rig::kDevPerCrankRev) and
  // freewheel down when they are not, and the drawn legs are IK'd onto the same
  // circle so the two can never disagree about where the pedal is.
  float crankAngle_ = 0.0f;
  float pedalRPM_ = 0.0f;
  float brakingFactor_ = 0.0f;

  // --- Extended rider & suspension animation channels ----------------------
  float tuckSmooth_ = 0.0f;
  float jumpPop_ = 0.0f;
  float landingSquat_ = 0.0f;
  float tunnelDuck_ = 0.0f;
  float gatePulse_ = 0.0f;
  float chatterPhase_ = 0.0f;
  float chatterAmp_ = 0.0f;
  float scrapeFlinch_ = 0.0f;
  float scrapeBarKick_ = 0.0f;
  float airRollAnim_ = 0.0f;
  float airPitchAnim_ = 0.0f;
  bool underTunnelCover_ = false;
  bool onRockSurface_ = false;

  float maxWheelTravelRate_ = 0.0f;
  float susStrokeCooldown_ = 0.0f;
  float lastSuspensionStroke_ = 0.0f;
  unsigned jumpSerial_ = 0;
  unsigned suspensionSerial_ = 0;
  unsigned scrapeSerial_ = 0;
  glm::vec3 scrapePoint_{0.0f};
  glm::vec3 scrapeNormal_{0.0f, 1.0f, 0.0f};
  float scrapeStrength_ = 0.0f;

  float suspensionPitchTorque_ = 0.0f;

  // --- Trick tracking -------------------------------------------------------
  // Signed radians turned about each chassis axis since the wheels left the
  // ground, plus how much of that has already been paid for. Nothing here is
  // driven by the input: the rotations are the real thing, so letting go of an
  // axis half way through a rotation earns half a trick.
  float airPitchRot_ = 0.0f;  // about the chassis lateral axis: flips
  float airRollRot_ = 0.0f;   // about the chassis forward axis: whips
  float airYawRot_ = 0.0f;    // about world up: flat spins
  int airWhipSteps_ = 0;
  int airFlipCount_ = 0;
  int airSpinCount_ = 0;

  int pendingPoints_ = 0;
  int score_ = 0;
  int bestTrick_ = 0;
  int bestCombo_ = 1;
  int comboMultiplier_ = 1;
  float comboTimer_ = 0.0f;

  TrickAward awards_[tricks::kMaxPopups];
  int awardCount_ = 0;

  glm::vec3 groundNormal_{0.0f, 1.0f, 0.0f};
  WheelState wheels_[2];

  // The trees and rocks. Null until the game hands the bike a world, and the
  // bike rides the bare heightfield without one.
  physics::World* world_ = nullptr;

  // Last frame's ray distance per wheel, so the damper can be run off the real
  // suspension travel rate instead of the chassis' world velocity. `valid` is
  // false while the wheel hangs in the air, so a fresh contact starts at rest.
  float wheelPrevDistance_[2] = {0.0f, 0.0f};
  bool wheelRayValid_[2] = {false, false};
};

}  // namespace trails
