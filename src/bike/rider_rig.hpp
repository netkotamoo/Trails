#pragma once
// ---------------------------------------------------------------------------
// The articulated rider.
//
// The rider is not one box and never was meant to be: it is sixteen separate
// segments - pelvis, chest, neck, head, two upper arms, two forearms, two
// hands, two thighs, two shins and two feet - each with its own bone length,
// its own fitted collider, its own mass and its own joint to its parent.
//
// Everything that describes that skeleton lives here, in one place, so the
// pose that is *drawn* while riding and the pose that is *simulated* on a
// crash can never drift apart: both are read from the same bone table. While
// the rider is on the bike there are no limb bodies at all - the pose is
// forward kinematics driven by the cranks - and the bodies are only spawned on
// the frame the rider leaves the saddle.
// ---------------------------------------------------------------------------

#include <array>
#include <vector>

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

#include "core/crash_event.hpp"
#include "physics/physics_world.hpp"

namespace trails {

// The ragdoll spawn types live beside the physics world, but the rig is their
// natural home; pull them into this namespace so buildRiderRagdoll() reads
// naturally at both call sites.
using physics::JointSpawn;
using physics::LimbSpawn;

/** The sixteen segments, in the order every array in the rig uses. */
enum class RigSegment : int {
  kPelvis = 0,
  kChest,
  kNeck,
  kHead,
  kLeftUpperArm,
  kLeftForearm,
  kLeftHand,
  kRightUpperArm,
  kRightForearm,
  kRightHand,
  kLeftThigh,
  kLeftShin,
  kLeftFoot,
  kRightThigh,
  kRightShin,
  kRightFoot,
  kCount
};
inline constexpr int kRigSegmentCount = static_cast<int>(RigSegment::kCount);

/**
 * The static shape of one segment: how long it is, how fat its collider is,
 * how heavy it is and how far its joint to its parent may move. Bone axes run
 * along local +Y, with the segment's origin at its proximal joint.
 */
struct RigBone {
  const char* name = "";
  int parent = -1;      // index of the parent segment, or -1 for the root
  float length = 0.0f;  // proximal joint to distal joint, metres
  float radius = 0.0f;  // fitted capsule radius, metres
  float mass = 0.0f;    // kg; the sixteen sum to rig::kMass
  // Joint to the parent, measured from the pose the rider spawns in. A ball
  // joint keeps a wide swing cone and a modest twist; a hinge keeps a tight
  // cone and lets only the twist through, which is what makes an elbow bend
  // without folding sideways.
  float swingCone = 0.3f;  // half cone about the primary axis, radians
  float twistMin = -0.3f;
  float twistMax = 0.3f;
  bool hinge = false;   // true: the primary axis is lateral (a hinge)
};

/** The sixteen-bone table. Same order as RigSegment. */
const std::array<RigBone, kRigSegmentCount>& rigBones();

/** A segment's human-readable name, or "" if the index is out of range. */
const char* rigSegmentName(int index);

/** The inverse bind pose: the resting chassis-space matrix of every segment,
 *  as used by the riding pose's forward kinematics. */
struct RiderPose {
  std::array<glm::vec3, kRigSegmentCount> position;   // proximal joint, chassis space
  std::array<glm::quat, kRigSegmentCount> orientation;
};

/**
 * Everything the pedalling pose needs from the bike this frame - the mission's
 * "pedalling payload". It is deliberately all scalars: the pose is pure
 * forward kinematics off these seven numbers, so the drawn legs and the crank
 * can never disagree about where the pedal is.
 */
struct PedalPayload {
  float crankAngle = 0.0f;      // radians, the crank's own rotation
  float pedalRPM = 0.0f;        // crank rpm
  float bikeSpeed = 0.0f;       // m/s, signed along the heading
  float steerAngle = 0.0f;      // radians, the bars
  float leanAngle = 0.0f;       // radians, the bike's lean
  float brakingFactor = 0.0f;   // 0..1, how hard the brakes are being asked for
  bool isGrounded = true;
  // Extended animation channels (all default to 0 so neutral/ghost poses stay clean):
  float preloadCharge = 0.0f;   // 0..1, rider squatting into suspension before hop
  float jumpPop = 0.0f;         // 0..1, standing extension on bunny-hop / takeoff
  float landingSquat = 0.0f;    // 0..1, knee/elbow impact absorption on touchdown
  float tuckAmount = 0.0f;      // 0..1, aero chest-down tuck over the top tube
  float tunnelDuck = 0.0f;      // 0..1, overhead clearance duck under wooden roofs
  float gatePulse = 0.0f;       // 0..1, celebratory nod/pump through gates & cairns
  float chatter = 0.0f;         // -1..+1, rapid stone/stair vibration on bars & limbs
  float scrapeFlinch = 0.0f;    // -1..+1, lateral shoulder flinch away from obstacle scrape
  float airRoll = 0.0f;         // -1..+1, mid-air whip body-English hip kick
  float airPitch = 0.0f;        // -1..+1, mid-air flip head/torso spot
};

/**
 * Everything a crash hands to the solver - the mission's "crash-handoff
 * payload". It is exactly the one shared CrashEvent (see core/crash_event.hpp)
 * so the ragdoll reads the same numbers the camera, the audio layer and the
 * particle burst read; it is not a private copy of them.
 */
using CrashPayload = CrashEvent;

/** Poses the rider riding the bike, in chassis space: feet on the turning
 *  cranks, hands on the bars, torso leaning with the bike. */
RiderPose rideRiderPoseLocal(const PedalPayload& pedal);

/** The chassis-space bottom bracket the cranks turn about. The crank arms spin
 *  about chassis +X at this point. */
glm::vec3 crankCentreLocal();

/** Chassis-space pedal centre on the turning crank. `side` is +1 for the rider's
 *  left and -1 for the right; the two pedals are half a turn apart. */
glm::vec3 crankPedalLocal(float crankAngle, float side);

/** The same pose lifted into the world by the bike's own transform. */
RiderPose rideRiderPose(const glm::mat4& chassisToWorld, const PedalPayload& pedal);

/**
 * Builds the ragdoll spec for a crash: sixteen limb bodies, one per segment,
 * each thrown with the bike's exact velocity plus a scatter, and the fifteen
 * joints that hold them together. `chassisToWorld` is the bike's transform at
 * the instant of the crash, so the bodies spawn exactly where the drawn limbs
 * were - and the pose they spawn in is exactly the pose the rider crashed in.
 */
void buildRiderRagdoll(const glm::mat4& chassisToWorld, const PedalPayload& pedal,
                       const CrashPayload& crash, std::vector<LimbSpawn>& outLimbs,
                       std::vector<JointSpawn>& outJoints);

}  // namespace trails
