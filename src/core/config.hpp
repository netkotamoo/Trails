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
inline constexpr int   kGridX      = 192;     // low-poly grid segments (M4: finer, so
inline constexpr int   kGridZ      = 256;     // the sculpted jump has readable edges)
inline constexpr float kTotalDrop  = 62.0f;   // vertical drop trailhead -> finish

inline constexpr float kTrailheadZ = -kLength * 0.5f;  // start (top of the hill)
inline constexpr float kFinishZ    =  kLength * 0.5f;  // bottom of the hill

// --- Milestone 4: the one test table-top jump --------------------------------
// A single representative table-top, sculpted into the height field on the fall
// line. What matters is the angle the bike leaves at, and that angle is the sum
// of the hill's own grade (about 12 deg down where the kicker sits) and the
// slope the kicker stacks on top of it. The run-up from the trailhead puts the
// bike on the lip at roughly 27 m/s, and the geometry is shaped around that
// speed:
//
//   * The kicker is a quadratic, so its curvature is a constant 2H/L^2 - here a
//     radius of about 57 m. A wheel only stays in contact while the ground asks
//     for less downward acceleration than gravity (critical radius v^2/g, about
//     74 m at 27 m/s), so a shorter, tighter ramp would throw the bike off at
//     the *foot* of the ramp on a weak, flat trajectory. At 16 m the wheels
//     follow the ground all the way up and launch on the lip's own angle.
//   * The lip is the one deliberate corner in the shape: slope drops from the
//     kicker's angle straight to flat there, which is exactly where the wheel
//     stops following the ground.
//   * The deck (32 m) and the landing ramp (20 m) are sized so the flight off
//     the lip lands on the downslope - touchdown is around 2.0 s of air and
//     8 m/s of closing impact, which is the airtime the trick thresholds below
//     are tuned against: a whole flip or spin fits with room to spare and a
//     double does not, and the landing is judged clean rather than a slam.
inline constexpr float kJumpX        = 0.0f;
inline constexpr float kJumpStartZ   = -74.0f;  // foot of the kicker
inline constexpr float kJumpRampLen  = 12.0f;   // quadratic kicker, up to the lip
inline constexpr float kJumpTableLen = 32.0f;   // flat deck the flight sails over
inline constexpr float kJumpLandLen  = 20.0f;   // landing ramp, back to grade
inline constexpr float kJumpHeight   = 3.60f;   // deck height above grade (m)
inline constexpr float kJumpHalfWidth = 6.0f;   // flat riding surface either side of x
inline constexpr float kJumpFadeX    = 6.0f;    // blend out to the untouched hill
inline constexpr float kJumpLipZ     = kJumpStartZ + kJumpRampLen;
inline constexpr float kJumpLength   = kJumpRampLen + kJumpTableLen + kJumpLandLen;
inline constexpr float kJumpEndZ     = kJumpStartZ + kJumpLength;
}  // namespace park

// --- Milestone 6b: menus and screens ----------------------------------------
namespace ui {
/** How long the loading card is held while a map is swapped in, in seconds. */
inline constexpr float kLoadingSeconds = 1.2f;
/** One press of a volume key moves a fader by this much. */
inline constexpr float kVolumeStep = 0.1f;
/** Which baked rider outfit the game opens on (index into assets/rider_0*.rdr -
 *  see riderblob::kOutfitCount). The player can cycle it on the settings screen;
 *  this only picks the starting one. */
inline constexpr int kRiderOutfit = 0;
}  // namespace ui

// --- R1: checkpoints and the finish loop ------------------------------------
// Nothing here is authored: the cairns and the finish are derived from each
// track's own fall line at load, so they follow the map whenever it changes.
namespace track {
/** Cairns per track, placed at even stations between the spawn and the finish. */
inline constexpr int   kCheckpointCount = 3;
/** Ride within this many metres (measured on the ground plane) to claim a cairn. */
inline constexpr float kCaptureRadius   = 12.0f;
/** The finish zone: a disc this wide around the bottom of the derived line. */
inline constexpr float kFinishRadius    = 11.0f;
/** How long the finish fade out - and the fade back in - each take, in seconds. */
inline constexpr float kFinishFadeSeconds = 0.9f;
/** The fall-line walk: how far each sample steps, and how hard it chases the
 *  gradient (0 = hold the heading, 1 = turn onto the steepest descent at once). */
inline constexpr float kWalkStep  = 2.0f;
inline constexpr float kWalkBlend = 0.35f;
/** Give up looking for the bottom after this much ground, in metres. */
inline constexpr float kMaxLength = 900.0f;
/** Cairns stand this far off the line, so you ride past them rather than through. */
inline constexpr float kCairnOffset = 2.5f;

// --- R2: the start gate, the run clock and the ghost ------------------------
/** The start gate is a banner straddling the trail at the spawn. Half its width
 *  is this many metres to either side of the line, so it frames the opening. */
inline constexpr float kStartGateHalfWidth = 3.2f;
/** The gate posts stand this tall. */
inline constexpr float kStartGateHeight = 3.4f;
/**
 * The clock is armed at the trailhead and starts the moment the rider is this
 * far past the spawn. Timing from the first frame instead would fold the
 * rider's reaction into the run; timing from the gate is what "a working time"
 * means - the descent is measured from the line, not from the menu.
 */
inline constexpr float kStartGateRadius = 4.0f;
/** How long a fresh split stays called out on the HUD, in seconds. */
inline constexpr float kSplitFlashSeconds = 2.5f;
/**
 * How often a run records the rider's pose for the ghost, in seconds. 30 Hz is
 * smooth enough to replay and keeps a multi-minute descent to a few thousand
 * samples.
 */
inline constexpr float kGhostSampleSeconds = 1.0f / 30.0f;
}  // namespace track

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
/** Visual scale of the bike+rider model. Physics stays at 1:1; shrinking the
 *  model makes the world (trail width, features) read as bigger without
 *  changing the ride. 0.75 = 25% smaller. */
inline constexpr float kModelScale    = 0.75f;
inline constexpr float kZAxleOffset   = kWheelBase * 0.5f;
// Raycast suspension, per wheel. Soft and long-travel: the chassis has to lag
// the ground visibly so the bike reads as sprung rather than as a rigid box
// glued to the surface. Stiff springs with almost no travel were the reason it
// looked like a collision box - the wheels barely moved and the frame tracked
// every lump instantly.
inline constexpr float kSusRestLength = 0.24f;   // mount above axle, fully extended
inline constexpr float kSusMaxTravel  = 0.20f;   // bump travel
inline constexpr float kSusStiffness  = 5200.0f; // N/m
inline constexpr float kSusDamping    = 680.0f;  // N/(m/s)
// Axle line sits this far below the centre of mass.
inline constexpr float kAxleY         = -0.78f;
inline constexpr float kMountY        = kAxleY + kSusRestLength;
inline constexpr float kPitchInertia  = 26.0f;   // kg*m^2 about the axle line
/** The rider is set down this far above the surface at the start of a run, so
 *  the first thing that happens is a short drop onto the suspension instead of
 *  beginning already at rest - which reads as the bike being glued down. */
inline constexpr float kSpawnLift     = 0.75f;   // m

// Pedal / brake / steering authority.
// Strong legs, capped legs. The low end (kPedalForce) is what you feel pulling
// away - it is set strong so pedalling feels powerful, not handicapped. The top
// end is power-limited (force = kPedalPower / speed), and kPedalPower is set at
// three times what it used to be, so the rider can now wind the bike up hard and
// hold real pace on the flat. The legs then stop helping at kPedalSpeedCap
// (45 km/h): a firm cap, not a taper to nowhere. Anything past that has to come
// from gravity down a grade - which is the point of the hill.
inline constexpr float kPedalForce    = 400.0f;  // N at the contact patch (low end)
inline constexpr float kPedalPower    = 2700.0f; // W, sustained power at the tyre (3x)
inline constexpr float kPedalCrossover = kPedalPower / kPedalForce;  // m/s, force->power
/** Forward speed at which the legs stop driving, in m/s. 12.5 = 45 km/h. */
inline constexpr float kPedalSpeedCap = 12.5f;
/** m/s over which the drive fades to nothing at the cap, so the cut is firm but
 *  not a jolt (it also stops the drive flickering on/off right at the limit). */
inline constexpr float kPedalCapFade  = 0.6f;
inline constexpr float kBrakeForce    = 2600.0f;
inline constexpr float kRollResist    = 11.0f;   // N per m/s of forward speed
inline constexpr float kAirDrag       = 0.55f;   // N per (m/s)^2
inline constexpr float kMaxSteerRate  = 2.7f;    // rad/s at low speed
inline constexpr float kMinSteerRate  = 0.85f;   // rad/s at top speed
/** How much of the low-speed steer rate survives at a dead stop. A real bike
 *  cannot pivot parked - a wheel that is not rolling points nowhere - but a game
 *  one has to, or a stopped rider can only roll blind before they can aim. This
 *  is the arcade allowance: 0 makes the bars dead at a standstill, 1 gives full
 *  low-speed authority. Rolling authority takes back over as the bike moves, so
 *  at pace the ordinary speed-gated steering rules. Ground only - in the air the
 *  spin axis owns yaw. Kept low: a parked bike should only just creep round, not
 *  spin on a sixpence. */
inline constexpr float kStandstillSteer = 0.18f;
inline constexpr float kLeanMax       = 0.72f;   // rad, full lean-in
inline constexpr float kMaxSpeed      = 25.0f;   // m/s (90 km/h), soft cap on the terrain
inline constexpr float kSpinAuthority = 6.0f;    // rad/s^2 in the air
inline constexpr float kSettleRate    = 9.0f;    // 1/s, ground pose settling
// Attitude spring: converts weight transfer (N*m) into a pitch angle.
inline constexpr float kPitchSpring   = 2600.0f; // N*m per radian
inline constexpr float kPitchRate     = 13.0f;   // 1/s, pitch offset responsiveness
inline constexpr float kPitchDamping  = 0.72f;   // damping ratio of that spring
inline constexpr float kPitchClamp    = 0.24f;   // rad, never more than this
// Tyre grip against sideways slide, in 1/s of lateral velocity killed.
inline constexpr float kGripLowSpeed  = 26.0f;
inline constexpr float kGripHighSpeed = 12.0f;
/** Clamp on the lateral velocity fed to the grip model, in m/s. Higher means
 *  big slides scrub off harder instead of skating across the dirt. */
inline constexpr float kGripSideClamp = 22.0f;

// --- Steep ground -----------------------------------------------------------
// A tyre can only put power down and hold a line up to a certain grade; past
// that the dirt takes over. Both angles are measured between the ground normal
// and world up, so 0 is flat ground and pi/2 is a vertical wall.
/** Traction starts fading here. Below it the bike rides exactly as it did. */
inline constexpr float kGripSlope     = 0.95f;  // rad, about 54 deg
/** At and past this the bike cannot hold: no drive left, and it slides. */
inline constexpr float kMaxRideSlope  = 1.35f;  // rad, about 77 deg (wallrides)
/** Extra rolling resistance per unit of steepness - the dirt taking it back. */
inline constexpr float kSlopeRollGain = 1.2f;
/**
 * Extra pull down the fall line at full steepness, as a fraction of g. It sits
 * on top of the gravity the bike already feels, so it only has to be enough to
 * make the bike clear a wall rather than balance on it. Lowered now that
 * wallrides are rideable: too much slide yanks the bike sideways off the bank.
 */
inline constexpr float kSlopeSlide    = 0.30f;

// --- Milestone 3: riding feel ----------------------------------------------
// Mid-air control. The player commands an angular *rate* per axis; the chassis
// eases onto it, which is far easier to tune than modelling actual torque.
// Chassis axes: +X is the rider's left, +Z is forward.
//
// These rates were raised in Milestone 4 so that a whole rotation fits inside the
// airtime the test jump hands out at speed (about 1.5 s, minus the ~0.15 s the
// rate takes to reach full authority). One full flip, one full spin and a big
// whip are all comfortably reachable; a double is not, which is what keeps the
// risk and reward of the bigger tricks reserved for bigger features.
inline constexpr float kAirPitchRate  = 7.5f;   // rad/s, nose down (+) / up (-)
inline constexpr float kAirRollRate   = 4.6f;   // rad/s, whip / barrel roll
// Tuned against the test jump. A flat spin keeps the wheels down, so unlike a
// flip it lands on the first touchdown: the whole rotation has to fit inside the
// ~1.1 s the jump hands out, and the rate eases on at 6.5/s, so the demand has
// to be a good margin above 6.5 rad/s before a whole 360 fits. It stays under
// the 7.5 rad/s residual-spin crash limit on purpose, so holding the spin to the
// very end still lands instead of dumping the rider for rotating at the rate
// they were told to rotate at.
inline constexpr float kAirYawRate    = 7.2f;   // rad/s, flat spin
inline constexpr float kAirControlRate = 6.5f;  // 1/s, how fast the rates are reached
inline constexpr float kAirLevelRate  = 4.5f;   // 1/s, hands-off self-levelling
/** Mid-air demand ignored below this, so a settling axis does not auto-flip the bike. */
inline constexpr float kAirPitchDeadzone = 0.25f;

// Preload jump: hold to squash the springs, release to pop. The release is an
// impulse rather than a modelled spring rebound - it is far easier to make
// repeatable at 15 or 30 m/s, which is what "feels good" needs.
inline constexpr float kPreloadAccel     = 9.0f;    // m/s^2 pushed into the ground
inline constexpr float kPreloadChargeTime = 0.30f;  // s to a full charge
inline constexpr float kJumpSpeed        = 4.7f;    // m/s of pop at full charge
/** Forward push along the ground on release, in m/s at full charge. This is a
 *  bunny hop, not a pogo: it stretches how far a slow-roll hop carries without
 *  asking for a taller pop. Kept small on purpose - the push is added speed, so
 *  every km/h here is a km/h the speedo gains off a hop. A little reach at a
 *  crawl, and the fade below kills it entirely once the bike is rolling. */
inline constexpr float kJumpForward      = 1.0f;    // m/s of forward push
/** Forward speed at which the hop's forward push has faded to nothing, in m/s.
 *  The push is reach, not thrust: it exists to stretch a gap from a slow roll.
 *  At pace the bike already carries that reach, so adding it there only spiked
 *  the speedo a few km/h every time the rider hopped. At and above this speed a
 *  hop adds no forward speed at all. */
inline constexpr float kJumpForwardFadeSpeed = 7.0f;
inline constexpr float kMinJumpCharge    = 0.05f;   // ignore taps shorter than this

// Tuck: rider gets low, so less drag and a higher terminal speed.
inline constexpr float kTuckDragScale    = 0.60f;
inline constexpr float kTuckSpeedGain    = 1.15f;

// --- Landing judgement: the three-factor rule -------------------------------
/** Hops shorter than this are not judged at all. */
inline constexpr float kLandingMinAirTime = 0.12f;
/** Fraction of the fall's closing speed the suspension eats on touchdown. 0.9
 *  leaves a tenth to rebound on, so a landing plants and squats instead of the
 *  chassis skimming straight on through - but it is not a dead stop either. */
inline constexpr float kLandingAbsorb     = 0.90f;
/** Closing speed, m/s, that reads as a heavy landing for the nose-down kick. */
inline constexpr float kLandingHeavyImpact = 8.0f;
/** Nose-down pitch rate the landing throws onto the front wheel, rad/s. */
inline constexpr float kLandingPitchKick  = 1.6f;
// The six crash thresholds the rule is judged against are deliberately not here
// any more: the player chooses how punishing they are from the settings screen,
// so they live in tuning.hpp instead. `tuning::Level::kHarsh` is byte for byte
// the tuning this file used to carry.
/**
 * The frame finding the dirt also counts as touchdown. Parked on its wheels the
 * centre of mass rides 1.068 m up and it bottoms out at 0.990 m, so this sits
 * just inside that band: it means "the suspension is fully compressed and the
 * frame is on the floor", which is the only way a bike that lands on its side
 * (wheel rays no longer pointing at the ground) can be judged at all.
 */
inline constexpr float kBodyContactClearance = 1.01f;  // m

// --- Trees and rocks --------------------------------------------------------
/**
 * The chassis is swept through the world as a sphere this big, centred on the
 * centre of mass. It is deliberately a touch smaller than the frame so the bike
 * threads gaps it looks like it should and clips trees it looks like it should
 * - a collider you can see the edges of reads as unfair.
 */
inline constexpr float kChassisRadius = 0.52f;  // m
/** Stop this far short of a hit, so the sphere never ends up exactly touching. */
inline constexpr float kChassisSkin = 0.04f;  // m

// --- Crash loop -------------------------------------------------------------
inline constexpr float kTumbleDuration = 2.0f;  // s of scripted tumbling motion
inline constexpr float kFadeDuration   = 1.0f;  // s of fading out after that
inline constexpr float kRespawnDelay   = kTumbleDuration + kFadeDuration;
inline constexpr float kTumbleSpin     = 6.4f;  // rad/s end-over-end
/**
 * How much twist (yaw about world up) rides along with the end-over-end rate.
 *
 * Deliberately a fraction of the tumble spin rather than a rate of its own: the
 * dirt only ever scrubbed the end-over-end spin, so a constant twist kept the
 * crashed bike pirouetting on the spot at about 100 deg/s for the whole three
 * seconds until it respawned. Tied to the spin, the twist dies with it.
 */
inline constexpr float kTumbleTwistRatio = 0.27f;
/**
 * Contact duration (s) a crash's momentum is spread over to turn it into a
 * force: force = momentum / contact time. About 0.045 s is a hard body hit's
 * contact window, and it is what makes the crash handoff read as a punch
 * rather than a shove - stretch the same momentum over longer and it reads as
 * a gentle nudge instead of an impact.
 */
inline constexpr float kCrashContactTime = 0.045f;  // s
/**
 * How fast the crashed wheels spin down after a bail, in 1/s. The wheels are
 * seeded with the bike's real ground speed at the crash (see beginTumble) and
 * decay toward zero from there, so a fast get-off leaves the tyres whirring
 * and a slow one does not - instead of both being wound up to one fixed rate.
 */
inline constexpr float kCrashWheelSpinDamp = 1.2f;  // 1/s
/**
 * Closing speed into a tree or rock (m/s) that counts as a crash rather than a
 * glancing scrub. Below it the bike only slides along the obstacle and keeps
 * its line; at or above it the hit is handed off to the crash - one rider, one
 * wreck - the way a real head-on into something that does not give ends a run.
 */
inline constexpr float kObstacleCrashSpeed = 9.0f;  // m/s

// --- Ragdoll: the wreck box ------------------------------------------------
// The wreck is a single dynamic box that stands in for the tumbling bike; the
// rider is *not* - it is an articulated sixteen-segment body (see `rig` below).
inline constexpr float kWreckHalfZ      = 0.58f;  // nose to tail
inline constexpr float kWreckHalfY      = 0.26f;
inline constexpr float kWreckHalfX      = 0.13f;
inline constexpr float kWreckSpin       = 5.0f;   // rad/s of tumble seeded at the crash
}  // namespace bike

// --- Ragdoll: the articulated rider -----------------------------------------
// The rider is NOT one collider. A crash throws sixteen separate segments -
// pelvis, chest, neck, head, two upper arms, two forearms, two hands, two
// thighs, two shins and two feet - and every one of them is its own Jolt body
// with its own fitted box or capsule collider, its own mass and its own joint
// to its parent. A single box, or any hull shared across two limbs, is
// forbidden: that is exactly what made the old crash read as a crate instead of
// a person. The skeleton itself - bone lengths, collider sizes, masses and
// joint limits - lives in one place, src/bike/rider_rig.cpp, so the drawn pose
// and the simulated pose can never drift apart. The numbers here are the shared
// knobs the physics and the pose both read.
namespace rig {
/** Total mass of the rider (kg). Split across the sixteen segments in
 *  rider_rig.cpp; the sum there is tuned to this. */
inline constexpr float kMass            = 75.0f;
/** Damping on every limb body, so a thrown tumble winds down and settles
 *  instead of grating along the dirt forever. Angular damping was raised from
 *  0.55: with almost none, a thrown limb keeps whipping round its joint for the
 *  whole fall, which is the single biggest reason the body read as a scarf
 *  rather than a person. It is high enough to kill the wild spin but well
 *  below 1.0, so gravity still swings the limbs and the tumble still reads. */
inline constexpr float kLinearDamping   = 0.20f;
inline constexpr float kAngularDamping  = 0.80f;
/** Friction/restitution of a limb against the ground. */
inline constexpr float kFriction        = 0.65f;
inline constexpr float kRestitution     = 0.08f;
/** Jolt solver iterations while a ragdoll is live. A chain of sixteen jointed
 *  bodies needs far more than the ten-step default to stay together under a
 *  hard impact, or the arms stretch off the body. Raised from 18: a sixteen
 *  long chain is the worst case for the velocity solver, and the extra passes
 *  are what stop the far limbs (hands, feet) relaxing away from the torso. */
inline constexpr int   kVelocitySteps   = 24;
inline constexpr int   kPairedSteps     = 4;
/** A crash winds a little extra spin into each limb on top of the bike's own
 *  angular velocity, so the sixteen pieces scatter instead of flying in lock
 *  step. Kept small - lowered from 2.2. That figure was larger than the bike's
 *  own velocity at any speed below 8 m/s, so at the moment of detachment it
 *  flung every limb away from its neighbours before the joints had a chance to
 *  hold, and the whole body blossomed apart. It decorates the bike's velocity
 *  now; it no longer replaces it. */
inline constexpr float kLimbScatter     = 0.7f;
/** Angular friction torque a joint may apply, in N*m, per kg of the *child*
 *  limb it carries. This is the substance the rig was missing: with the old
 *  `mMaxFrictionTorque = 0.0f` every joint was perfectly free, so a thrown
 *  limb rotated about its neighbour with zero resistance and the assembled
 *  body had no more coherence than a bag of sticks. Scaled by the child's mass
 *  so a heavy limb (a thigh) is held firmly and a light one (a hand) stays
 *  loose, then clamped so the torso joint still lets the body fold. */
inline constexpr float kJointFrictionPerKg = 0.60f;
inline constexpr float kJointFrictionMin   = 0.35f;  // N*m floor (light limbs)
inline constexpr float kJointFrictionMax   = 4.00f;  // N*m ceiling (torso/hip)

// --- Pedalling --------------------------------------------------------------
// The crank turns once per this many metres of wheel travel (the drivetrain's
// development), so crank RPM is locked to ground speed the way a real bike
// locks them: pedal faster to go faster, coast and the cranks freewheel down.
inline constexpr float kDevPerCrankRev  = 5.8f;   // m of travel per crank rev
inline constexpr float kCrankRadius     = 0.17f;  // crank arm length (m)
inline constexpr float kCadenceMin      = 32.0f;  // rpm floor while pedalling
inline constexpr float kCadenceMax      = 118.0f; // rpm ceiling
inline constexpr float kCadenceFreewheel = 2.2f;  // 1/s, coast-down when not pedalling
/** How much the torso leans/rolls with the bike's own lean and steering. */
inline constexpr float kSpineLeanGain   = 0.30f;
inline constexpr float kSpineSteerGain  = 0.22f;
}  // namespace rig

// --- Milestone 4: tricks and scoring -----------------------------------------
// Everything the player earns is measured off the chassis rotations the bike
// actually made in the air, never off the key that was held, so a half-hearted
// input earns a half-hearted trick.
namespace tricks {
/**
 * Whips pay by the swing, in whole steps: 45 deg of swing is worth about 126
 * points, 180 deg about 500. Measured off how far the chassis actually rolled.
 */
inline constexpr float kWhipStepDegrees  = 45.0f;
inline constexpr float kWhipPointsPerDeg = 2.8f;
/** A complete 360 of pitch, front or back. */
inline constexpr int   kFlipPoints       = 1000;
/** A complete 360 of yaw. */
inline constexpr int   kSpinPoints       = 450;
/**
 * Slack on the "a whole 360" test, in radians (a bit over 12 deg).
 *
 * The hands-off self-levelling squares the bike up for the rider on the way
 * down, and it approaches level asymptotically - so a flip the assist finishes
 * for you parks a fraction of a degree short of a full turn and would otherwise
 * pay nothing, which is exactly the "I flipped it and got nothing" complaint.
 * Well inside the 45 deg the landing itself forgives, so it can never turn a
 * three-quarter rotation into a scored flip.
 */
inline constexpr float kRotationTolerance = 0.21f;
/** Clean landings chain the multiplier up: 1x, 2x, 3x ... capped here. */
inline constexpr int   kMaxMultiplier    = 5;
/** How long a combo survives without another clean landing that banks points. */
inline constexpr float kComboWindow      = 5.0f;
/** Award popups live this long on screen. */
inline constexpr float kPopupLife        = 1.8f;
/** At most this many popups are on screen, and this many can queue in one step. */
inline constexpr int   kMaxPopups        = 8;
}  // namespace tricks

// --- Chase camera -----------------------------------------------------------
namespace camera {
inline constexpr float kDistance      = 5.6f;   // behind the bike
inline constexpr float kHeight        = 2.15f;
inline constexpr float kLookAhead     = 7.0f;
inline constexpr float kLookHeight    = 1.1f;
inline constexpr float kPosLag        = 7.5f;   // 1/s exponential smoothing
/**
 * How fast the camera's heading swings round to follow the rider, in rad/s.
 * Fast enough to lead a full-lock corner, slow enough that a 180 deg reversal
 * (a flip past vertical, or a bike that lands pointing back up the hill) eases
 * round instead of snapping through the rider.
 */
inline constexpr float kHeadingRate   = 6.0f;
inline constexpr float kFovBase       = 57.0f;  // the tight, "zoomed" look at low speed
/** FOV widens super-linearly with speed and never levels off, so the faster you
 *  go the more the view warps - the point is to feel like you are going too
 *  fast, not to settle at a "fast" look. Degrees per (m/s) of speed over the
 *  threshold, linear plus a squared term for the runaway bend. */
inline constexpr float kFovGainLin    = 0.75f;  // deg per m/s, the base slope
inline constexpr float kFovGainQuad   = 0.020f; // deg per (m/s)^2, the ramp-up
/** Sanity ceiling so a freak speed cannot spin the lens to a fisheye. */
inline constexpr float kFovMax        = 110.0f;
/** Forward speed (m/s) above which the FOV starts widening. 3 m/s = about
 *  10 km/h, so crawling or rolling slowly keeps the tight base lens ("zoom"). */
inline constexpr float kFovSpeedStart = 3.0f;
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
