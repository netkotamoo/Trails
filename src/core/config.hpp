#pragma once
// ---------------------------------------------------------------------------
// Tunable constants for Trails. Everything the designer might want to twist
// lives here so no magic numbers get buried in the simulation code.
// ---------------------------------------------------------------------------

namespace trails {

// --- The bike park itself ---------------------------------------------------
namespace park {
inline constexpr float kWidth      = 320.0f;  // extent across the hill (m)
inline constexpr float kLength     = 420.0f;  // extent down the hill (m)
inline constexpr int   kGridX      = 128;     // low-poly grid segments
inline constexpr int   kGridZ      = 168;
inline constexpr float kTotalDrop  = 62.0f;   // vertical drop trailhead -> finish

inline constexpr float kTrailheadZ = -kLength * 0.5f;  // start (top of the hill)
inline constexpr float kFinishZ    =  kLength * 0.5f;  // bottom of the hill
}  // namespace park

// --- Simulation -------------------------------------------------------------
namespace sim {
// Fixed physics timestep, decoupled from the render framerate. 120 Hz keeps the
// suspension springs well behaved and keeps contacts reliable at top speed.
inline constexpr float kFixedDt    = 1.0f / 120.0f;
inline constexpr int   kMaxSteps   = 16;     // catch-up cap after a stall
inline constexpr float kGravity    = 9.81f;
}  // namespace sim

// --- Bike -------------------------------------------------------------------
namespace bike {
// Chassis local space: +X right, +Y up, +Z forward, origin at the centre of
// mass (the simulation integrates about this point, so the model is authored
// around it too).
inline constexpr float kWheelBase     = 1.16f;   // front axle to rear axle (m)
inline constexpr float kWheelRadius   = 0.34f;
inline constexpr float kWheelWidth    = 0.07f;
inline constexpr float kMass          = 95.0f;   // bike + rider (kg)
inline constexpr float kZAxleOffset   = kWheelBase * 0.5f;
// Raycast suspension, per wheel.
inline constexpr float kSusRestLength = 0.17f;   // mount above axle, fully extended
inline constexpr float kSusMaxTravel  = 0.13f;   // bump travel
inline constexpr float kSusStiffness  = 9000.0f; // N/m
inline constexpr float kSusDamping    = 950.0f;  // N/(m/s)
// Axle line sits this far below the centre of mass.
inline constexpr float kAxleY         = -0.78f;
inline constexpr float kMountY        = kAxleY + kSusRestLength;
inline constexpr float kPitchInertia  = 26.0f;   // kg*m^2 about the axle line

// Pedal / brake / steering authority.
inline constexpr float kPedalForce    = 900.0f;  // N at the contact patch
inline constexpr float kBrakeForce    = 2100.0f;
inline constexpr float kRollResist    = 22.0f;   // N per m/s of forward speed
inline constexpr float kAirDrag       = 0.42f;   // N per (m/s)^2
inline constexpr float kMaxSteerRate  = 2.7f;    // rad/s at low speed
inline constexpr float kMinSteerRate  = 0.85f;   // rad/s at top speed
inline constexpr float kLeanMax       = 0.72f;   // rad, full lean-in
inline constexpr float kMaxSpeed      = 30.0f;   // m/s, soft cap on the terrain
inline constexpr float kSpinAuthority = 6.0f;    // rad/s^2 in the air
inline constexpr float kSettleRate    = 9.0f;    // 1/s, ground pose settling
// Attitude spring: converts weight transfer (N*m) into a pitch angle.
inline constexpr float kPitchSpring   = 2600.0f; // N*m per radian
inline constexpr float kPitchRate     = 13.0f;   // 1/s, pitch offset responsiveness
inline constexpr float kPitchDamping  = 0.72f;   // damping ratio of that spring
inline constexpr float kPitchClamp    = 0.24f;   // rad, never more than this
// Tyre grip against sideways slide, in 1/s of lateral velocity killed.
inline constexpr float kGripLowSpeed  = 11.5f;
inline constexpr float kGripHighSpeed = 4.5f;

// --- Milestone 3: riding feel ----------------------------------------------
// Mid-air control. The player commands an angular *rate* per axis; the chassis
// eases onto it, which is far easier to tune than modelling actual torque.
// Chassis axes: +X is the rider's left, +Z is forward.
inline constexpr float kAirPitchRate  = 5.2f;   // rad/s, nose down (+) / up (-)
inline constexpr float kAirRollRate   = 4.2f;   // rad/s, whip / barrel roll
inline constexpr float kAirYawRate    = 3.4f;   // rad/s, flat spin
inline constexpr float kAirControlRate = 6.5f;  // 1/s, how fast the rates are reached
inline constexpr float kAirLevelRate  = 1.1f;   // 1/s, gentle self-levelling, hands off
/** Mid-air demand ignored below this, so a settling axis does not auto-flip the bike. */
inline constexpr float kAirPitchDeadzone = 0.25f;

// Preload jump: hold to squash the springs, release to pop. The release is an
// impulse rather than a modelled spring rebound - it is far easier to make
// repeatable at 15 or 30 m/s, which is what "feels good" needs.
inline constexpr float kPreloadAccel     = 16.0f;   // m/s^2 pushed into the ground
inline constexpr float kPreloadChargeTime = 0.30f;  // s to a full charge
inline constexpr float kJumpSpeed        = 6.4f;    // m/s of pop at full charge
inline constexpr float kMinJumpCharge    = 0.05f;   // ignore taps shorter than this

// Tuck: rider gets low, so less drag and a higher terminal speed.
inline constexpr float kTuckDragScale    = 0.60f;
inline constexpr float kTuckSpeedGain    = 1.15f;

// --- Landing judgement: the three-factor rule -------------------------------
/** Hops shorter than this are not judged at all. */
inline constexpr float kLandingMinAirTime = 0.12f;
/** 1. Angle between the bike's up vector and the surface normal. */
inline constexpr float kCrashUpAngle      = 0.785f;  // 45 deg
/** 2. Facing versus direction of travel - only matters if you hit with some pace. */
inline constexpr float kCrashHeadingAngle = 1.05f;   // 60 deg
inline constexpr float kCrashHeadingImpact = 3.0f;   // m/s
/** 3a. Downward speed along the surface normal. */
inline constexpr float kCrashImpactSpeed  = 9.5f;    // m/s
/** 3b. Still spinning hard on touchdown - only matters if you hit with some pace. */
inline constexpr float kCrashSpinRate     = 7.5f;    // rad/s
inline constexpr float kCrashSpinImpact   = 4.0f;    // m/s
/**
 * The frame finding the dirt also counts as touchdown. Parked on its wheels the
 * centre of mass rides 1.068 m up and it bottoms out at 0.990 m, so this sits
 * just inside that band: it means "the suspension is fully compressed and the
 * frame is on the floor", which is the only way a bike that lands on its side
 * (wheel rays no longer pointing at the ground) can be judged at all.
 */
inline constexpr float kBodyContactClearance = 1.01f;  // m

// --- Crash loop -------------------------------------------------------------
inline constexpr float kTumbleDuration = 2.0f;  // s of scripted tumbling motion
inline constexpr float kFadeDuration   = 1.0f;  // s of fading out after that
inline constexpr float kRespawnDelay   = kTumbleDuration + kFadeDuration;
inline constexpr float kTumbleSpin     = 6.4f;  // rad/s end-over-end
inline constexpr float kTumbleYawSpin  = 1.7f;  // rad/s added twist
}  // namespace bike

// --- Chase camera -----------------------------------------------------------
namespace camera {
inline constexpr float kDistance      = 5.6f;   // behind the bike
inline constexpr float kHeight        = 2.15f;
inline constexpr float kLookAhead     = 7.0f;
inline constexpr float kLookHeight    = 1.1f;
inline constexpr float kPosLag        = 7.5f;   // 1/s exponential smoothing
inline constexpr float kFovBase       = 60.0f;
inline constexpr float kFovSpeedGain  = 13.0f;  // extra degrees at top speed
inline constexpr float kShakeDecay    = 6.0f;
}  // namespace camera

// --- Rendering --------------------------------------------------------------
namespace render {
inline constexpr int   kShadowSize       = 2048;
inline constexpr float kShadowExtent     = 85.0f;  // the lit box follows the bike
inline constexpr float kShadowDistance   = 260.0f; // light pulled back from its target
inline constexpr float kShadowNear       = 1.0f;
inline constexpr float kShadowFar        = 620.0f;
inline constexpr float kFogNear          = 150.0f;
inline constexpr float kFogFar           = 800.0f;
}  // namespace render

}  // namespace trails
