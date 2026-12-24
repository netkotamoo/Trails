#include "bike/rider_rig.hpp"

#include <algorithm>
#include <cmath>

#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>

#include "core/config.hpp"
#include "core/math_utils.hpp"

namespace trails {
namespace {

using math::clamp;
using math::kPi;

// --- Chassis key points ------------------------------------------------------
// The same points bike_model.cpp builds the frame from, recomputed here so the
// skeleton is anchored to the real bike: the saddle the pelvis sits on, the
// bars the hands grip and the bottom bracket the cranks turn about.
constexpr float kStaticCompression =
    bike::kMass * sim::kGravity / (2.0f * bike::kSusStiffness);
constexpr float kAxleY = bike::kMountY - bike::kSusRestLength + kStaticCompression;
constexpr float kBottomBracketY = kAxleY - 0.02f;
constexpr float kBottomBracketZ = -0.02f;
constexpr float kSeatTopY = kAxleY + 0.68f;
constexpr float kSeatTopZ = -0.30f;
constexpr float kBarY = kAxleY + 0.80f;
constexpr float kBarZ = 0.37f;
constexpr float kBarHalfWidth = 0.27f;

// --- Skeleton metrics --------------------------------------------------------
constexpr float kThighLen = 0.48f;
constexpr float kShinLen = 0.44f;
constexpr float kUpperArmLen = 0.30f;
constexpr float kForearmLen = 0.27f;

// Rider's own left is chassis +X (see bike.cpp); the two legs and arms mirror
// about it, so `side` is +1 for the rider's left and -1 for the right.
constexpr float kSides[2] = {1.0f, -1.0f};  // 0 = left, 1 = right
inline int rigSideOf(int segment) {
  return (segment == static_cast<int>(RigSegment::kLeftUpperArm) ||
          segment == static_cast<int>(RigSegment::kLeftForearm) ||
          segment == static_cast<int>(RigSegment::kLeftHand) ||
          segment == static_cast<int>(RigSegment::kLeftThigh) ||
          segment == static_cast<int>(RigSegment::kLeftShin) ||
          segment == static_cast<int>(RigSegment::kLeftFoot))
             ? 0
             : 1;
}

/** Builds the rotation whose local +Y points along `dir` and whose local +Z
 *  leans toward `refForward`. Local +X is cross(+Y, +Z), which keeps the basis
 *  right-handed so quat_cast returns a real rotation. */
glm::quat quatFromYAxis(const glm::vec3& dir, const glm::vec3& refForward) {
  glm::vec3 y = glm::normalize(dir);
  glm::vec3 z = refForward - y * glm::dot(refForward, y);
  if (glm::dot(z, z) < 1e-8f) {
    z = glm::vec3(0.0f, 0.0f, 1.0f) - y * y.z;
    if (glm::dot(z, z) < 1e-8f) z = glm::vec3(1.0f, 0.0f, 0.0f) - y * y.x;
  }
  z = glm::normalize(z);
  const glm::vec3 x = glm::cross(y, z);
  return glm::normalize(glm::quat_cast(glm::mat3(x, y, z)));
}

/** Two-bone IK: the mid joint (knee/elbow) for a chain rooted at `root` that
 *  reaches `target`, bending toward `pole`. Distances are clamped into reach,
 *  so an over-extended leg straightens out instead of going imaginary. */
glm::vec3 twoBoneIK(const glm::vec3& root, const glm::vec3& target, float l1, float l2,
                    const glm::vec3& pole) {
  glm::vec3 d = target - root;
  float dist = glm::length(d);
  const float reach = l1 + l2 - 1e-3f;
  if (dist < 1e-4f) d = glm::vec3(0.0f, -1.0f, 0.0f), dist = 1e-4f;
  const glm::vec3 dn = d / dist;
  const float clamped = clamp(dist, std::abs(l1 - l2) + 1e-3f, reach);
  const float a = (l1 * l1 - l2 * l2 + clamped * clamped) / (2.0f * clamped);
  const float h = std::sqrt(std::max(0.0f, l1 * l1 - a * a));
  glm::vec3 perp = pole - dn * glm::dot(pole, dn);
  if (glm::dot(perp, perp) < 1e-8f) perp = glm::cross(dn, glm::vec3(0.0f, 1.0f, 0.0f));
  perp = glm::normalize(perp);
  return root + dn * a + perp * h;
}

/** Deterministic, index-derived scatter so the sixteen limbs do not fly in
 *  lock step. Small: it decorates the bike's own velocity, it does not replace
 *  it. */
glm::vec3 limbScatter(int index, float scale) {
  const float f = static_cast<float>(index);
  return glm::vec3(std::sin(f * 2.399f), std::cos(f * 1.701f),
                   std::sin(f * 3.117f + 1.0f)) *
         scale;
}

// --- Crash launch ------------------------------------------------------------
/** Extra limb velocity along the contact normal, per newton of the impact the
 *  crash rule judged: this many (m/s) of kick per N. A ~1100 N slam (a fast
 *  head-on) therefore scatters the pieces at about 2 m/s on top of the bike's
 *  own motion - enough to read the hit, not enough to fling them into orbit.
 *  A low-speed dab (a few hundred N) barely registers, which is what makes the
 *  difference between brushing a tree and planting the front wheel read. */
constexpr float kCrashKickPerNewton = 0.002f;  // (m/s) per N of impact force
/** Ceiling on that kick, in m/s, so a freak force (a bad payload, a tunnelling
 *  contact) cannot launch the limbs faster than the bike was travelling. */
constexpr float kCrashKickMax = 6.0f;  // m/s
/** A capsule whose half-height is zero is a bare sphere, not a bone: a segment
 *  whose fitted radius eats its whole half-length (the pelvis did) would lose
 *  its silhouette and read as a ball. This floor keeps every bone a bone. */
constexpr float kMinCapsuleHalfHeight = 0.02f;  // m

}  // namespace

const std::array<RigBone, kRigSegmentCount>& rigBones() {
  // Laid out so the drawn mesh and the simulated body read the same table. The
  // masses sum to rig::kMass exactly.
  // Hinge joints (elbow, knee, ankle) are one-sided now. The limit is measured
  // from the pose the rider spawns in, so 0 is "as the rider was sitting"; a
  // hinge may bend further *into* flexion (positive, up to +1.70 rad) but only
  // a little *out* of it (-0.30 rad, a guard against hyperextension). The old
  // range of +/-2.40 rad let a knee or elbow fold 137 degrees the wrong way,
  // which is what turned the tumble into a boneless tangle. The swing cone on
  // those hinges stays tiny, so they really are hinges and not ball joints.
  static const std::array<RigBone, kRigSegmentCount> kBones = {{
      {"pelvis", -1, 0.20f, 0.090f, 11.60f, 0.0f, 0.0f, 0.0f, false},
      {"chest", 0, 0.30f, 0.130f, 19.50f, 0.35f, -0.35f, 0.35f, false},
      {"neck", 1, 0.12f, 0.050f, 2.50f, 0.45f, -0.35f, 0.35f, false},
      {"head", 2, 0.22f, 0.100f, 6.50f, 0.50f, -0.55f, 0.55f, false},
      {"upper_arm_L", 1, kUpperArmLen, 0.045f, 2.40f, 1.00f, -0.65f, 0.65f, false},
      {"forearm_L", 4, kForearmLen, 0.042f, 1.60f, 0.09f, -0.30f, 1.70f, true},
      {"hand_L", 5, 0.11f, 0.050f, 0.75f, 0.35f, -0.45f, 0.45f, false},
      {"upper_arm_R", 1, kUpperArmLen, 0.045f, 2.40f, 1.00f, -0.65f, 0.65f, false},
      {"forearm_R", 7, kForearmLen, 0.042f, 1.60f, 0.09f, -0.30f, 1.70f, true},
      {"hand_R", 8, 0.11f, 0.050f, 0.75f, 0.35f, -0.45f, 0.45f, false},
      {"thigh_L", 0, kThighLen, 0.075f, 8.00f, 0.90f, -0.60f, 0.60f, false},
      {"shin_L", 10, kShinLen, 0.060f, 3.30f, 0.08f, -0.30f, 1.70f, true},
      {"foot_L", 11, 0.22f, 0.050f, 1.40f, 0.12f, -0.55f, 0.55f, true},
      {"thigh_R", 0, kThighLen, 0.075f, 8.00f, 0.90f, -0.60f, 0.60f, false},
      {"shin_R", 13, kShinLen, 0.060f, 3.30f, 0.08f, -0.30f, 1.70f, true},
      {"foot_R", 14, 0.22f, 0.050f, 1.40f, 0.12f, -0.55f, 0.55f, true},
  }};
  return kBones;
}

const char* rigSegmentName(int index) {
  if (index < 0 || index >= kRigSegmentCount) return "";
  return rigBones()[static_cast<size_t>(index)].name;
}

glm::vec3 crankCentreLocal() {
  return glm::vec3(0.0f, kBottomBracketY, kBottomBracketZ);
}

glm::vec3 crankPedalLocal(float crankAngle, float side) {
  // The two cranks are half a turn apart; the rider's left leads at `crankAngle`.
  const float a = crankAngle + (side >= 0.0f ? 0.0f : kPi);
  return crankCentreLocal() +
         glm::vec3(side * 0.10f, -rig::kCrankRadius * std::cos(a),
                   -rig::kCrankRadius * std::sin(a));
}

RiderPose rideRiderPoseLocal(const PedalPayload& pedal) {
  RiderPose pose;
  const std::array<RigBone, kRigSegmentCount>& bones = rigBones();

  const glm::vec3 chassisUp(0.0f, 1.0f, 0.0f);
  const glm::vec3 chassisFwd(0.0f, 0.0f, 1.0f);

  const float brake = clamp(pedal.brakingFactor, 0.0f, 1.0f);
  const float preload = clamp(pedal.preloadCharge, 0.0f, 1.0f);
  const float pop = clamp(pedal.jumpPop, 0.0f, 1.0f);
  const float squat = clamp(pedal.landingSquat, 0.0f, 1.0f);
  const float tuck = clamp(pedal.tuckAmount, 0.0f, 1.0f);
  const float duck = clamp(pedal.tunnelDuck, 0.0f, 1.0f);
  const float gate = clamp(pedal.gatePulse, 0.0f, 1.0f);
  const float chatter = clamp(pedal.chatter, -1.0f, 1.0f);
  const float flinch = clamp(pedal.scrapeFlinch, -1.0f, 1.0f);

  // Standing attack position while coasting fast or airborne; subtle cadence
  // bob while driving the cranks.
  const float speed01 = clamp(std::abs(pedal.bikeSpeed) / 14.0f, 0.0f, 1.0f);
  const float pedalling01 = clamp(pedal.pedalRPM / 45.0f, 0.0f, 1.0f);
  const float coastAttack = (!pedal.isGrounded ? 1.0f : (1.0f - pedalling01) * speed01);
  const float cadenceBob = pedalling01 * 0.014f * std::sin(pedal.crankAngle * 2.0f);

  // Pelvis shifts:
  // - Coasting/airborne lifts slightly off the saddle into attack position
  // - Preload, landing squat and aero tuck compress the hips down
  // - Jump launch pops the hips up and slightly forward
  // - Braking shifts weight back behind the saddle to brace deceleration
  // - Mid-air whip kicks the hips sideways; obstacle scrape flinches away
  const float pelvisLift =
      0.035f * coastAttack + 0.085f * pop - 0.115f * preload - 0.125f * squat -
      0.045f * brake - 0.040f * tuck - 0.035f * duck + cadenceBob + 0.010f * chatter;
  const float pelvisShiftZ =
      -0.125f * brake - 0.035f * squat + 0.040f * pop + 0.020f * coastAttack;
  // Note: chassis +X is rider's left. Positive flinch = push toward +X (away from right hit).
  const float pelvisShiftX =
      0.055f * flinch + 0.075f * pedal.airRoll +
      pedalling01 * 0.012f * std::cos(pedal.crankAngle);

  // --- Spine, held to the bike: it leans, squats, braces and tucks ---------
  const glm::vec3 pelvisCentre(pelvisShiftX, kSeatTopY + 0.09f + pelvisLift,
                               kSeatTopZ + 0.02f + pelvisShiftZ);
  const glm::vec3 pelvisDir = glm::normalize(
      glm::vec3(0.10f * flinch + 0.12f * pedal.airRoll, 1.0f,
                -0.12f * brake + 0.14f * tuck + 0.08f * preload));
  pose.position[static_cast<int>(RigSegment::kPelvis)] = pelvisCentre;
  pose.orientation[static_cast<int>(RigSegment::kPelvis)] =
      quatFromYAxis(pelvisDir, chassisFwd);
  const glm::vec3 chestPivot =
      pelvisCentre + pelvisDir * bones[static_cast<int>(RigSegment::kPelvis)].length;

  // Torso leans forward in aero tuck / tunnel duck / preload, braces upright-back
  // under heavy braking, and banks with bike lean, whip and scrape flinch.
  const float chestFwdTilt =
      0.34f + rig::kSpineSteerGain * glm::abs(pedal.steerAngle) +
      0.52f * tuck + 0.38f * duck + 0.24f * preload + 0.20f * squat -
      0.18f * brake - 0.10f * pop + 0.18f * pedal.airPitch;
  const glm::vec3 chestDir = glm::normalize(glm::vec3(0.0f, 1.0f, chestFwdTilt));
  const float lean = rig::kSpineLeanGain * pedal.leanAngle + 0.22f * flinch +
                     0.20f * pedal.airRoll;
  const glm::vec3 chestUp =
      glm::normalize(chestDir + glm::vec3(std::sin(lean), 0.0f, 0.0f));
  pose.position[static_cast<int>(RigSegment::kChest)] = chestPivot;
  pose.orientation[static_cast<int>(RigSegment::kChest)] =
      quatFromYAxis(chestUp, chassisFwd);
  const glm::vec3 neckPivot =
      chestPivot + chestUp * bones[static_cast<int>(RigSegment::kChest)].length;

  // Neck & head: duck down under wooden tunnel roofs, nod through gates/cairns,
  // and keep eyes spotting forward even while aero-tucked.
  const float gateNod = std::sin(gate * kPi) * 0.28f;
  const glm::vec3 neckDir = glm::normalize(
      glm::vec3(0.14f * flinch, 1.0f - 0.22f * duck,
                0.16f + 0.32f * duck + 0.18f * gateNod + 0.15f * pedal.airPitch));
  pose.position[static_cast<int>(RigSegment::kNeck)] = neckPivot;
  pose.orientation[static_cast<int>(RigSegment::kNeck)] =
      quatFromYAxis(neckDir, chassisFwd);
  const glm::vec3 headPivot =
      neckPivot + neckDir * bones[static_cast<int>(RigSegment::kNeck)].length;

  const glm::vec3 headDir = glm::normalize(
      glm::vec3(0.10f * flinch - 0.12f * pedal.steerAngle, 1.0f,
                0.10f + 0.28f * duck + 0.26f * gateNod - 0.10f * tuck +
                    0.04f * chatter));
  pose.position[static_cast<int>(RigSegment::kHead)] = headPivot;
  pose.orientation[static_cast<int>(RigSegment::kHead)] =
      quatFromYAxis(headDir, chassisFwd);

  // --- Arms: shoulders on the leaning chest, hands tracking the steered bars
  const glm::vec3 shoulderBase = neckPivot + chestUp * -0.06f;
  const glm::vec3 chestRight =
      glm::normalize(glm::cross(chestUp, chassisFwd));  // local +X = rider's left
  const float barTurn = pedal.steerAngle + 0.035f * chatter;
  const float gripHalfW = kBarHalfWidth - 0.035f;

  // --- Legs: hips at the pelvis, feet riding the crank circle --------------
  const glm::vec3 hipBase(0.085f, pelvisCentre.y - 0.05f, pelvisCentre.z - 0.02f);

  for (int s = 0; s < 2; ++s) {
    const float sx = kSides[s];

    const glm::vec3 pedalPos = crankPedalLocal(pedal.crankAngle, sx);
    const glm::vec3 hip(pelvisCentre.x + hipBase.x * sx, hipBase.y, hipBase.z);
    const glm::vec3 desiredFoot = pedalPos + glm::vec3(0.0f, 0.05f, 0.03f);
    // Knees flare slightly outward during preload, landing squat and aero tuck.
    const float kneeFlare = 0.14f + 0.22f * (preload + squat + 0.5f * tuck);
    const glm::vec3 knee = twoBoneIK(hip, desiredFoot, kThighLen, kShinLen,
                                     glm::normalize(glm::vec3(sx * kneeFlare, 0.1f, 1.0f)));
    // Pin the ankle strictly at kShinLen from the knee so ragdoll joints never
    // spawn with stretch even during tall jump-pop extensions.
    glm::vec3 shinVec = desiredFoot - knee;
    if (glm::dot(shinVec, shinVec) < 1e-8f) shinVec = glm::vec3(0.0f, -1.0f, 0.0f);
    const glm::vec3 footJoint = knee + glm::normalize(shinVec) * kShinLen;

    const int thigh = static_cast<int>(RigSegment::kLeftThigh) + s * 3;
    const int shin = thigh + 1;
    const int foot = thigh + 2;

    pose.position[thigh] = hip;
    pose.orientation[thigh] = quatFromYAxis(knee - hip, chassisFwd);
    pose.position[shin] = knee;
    pose.orientation[shin] = quatFromYAxis(footJoint - knee, chassisFwd);
    // Heels drop under braking and landing absorption; toes point slightly on jump pop.
    const float footPitchY = -0.35f + 0.22f * brake + 0.18f * squat - 0.18f * pop;
    pose.position[foot] = footJoint;
    pose.orientation[foot] =
        quatFromYAxis(glm::normalize(glm::vec3(0.0f, footPitchY, 1.0f)), chassisFwd);

    const glm::vec3 shoulder = shoulderBase + chestRight * (0.155f * sx);
    // Grips rotate about the stem/head-tube axis as the rider steers and chatters.
    const glm::vec3 gripOffset(sx * gripHalfW * std::cos(barTurn),
                               0.012f * chatter * sx,
                               -sx * gripHalfW * std::sin(barTurn));
    const glm::vec3 desiredHand = glm::vec3(0.0f, kBarY, kBarZ) + gripOffset;
    // Elbows tuck inward for aero tuck & tunnel duck, flare out for attack/squat/preload.
    const float elbowOut =
        clamp(0.55f + 0.35f * (preload + squat) - 0.38f * tuck - 0.25f * duck, 0.15f, 1.1f);
    const glm::vec3 elbow =
        twoBoneIK(shoulder, desiredHand, kUpperArmLen, kForearmLen,
                  glm::normalize(glm::vec3(sx * elbowOut, -1.0f, -0.25f)));
    glm::vec3 forearmVec = desiredHand - elbow;
    if (glm::dot(forearmVec, forearmVec) < 1e-8f) forearmVec = glm::vec3(0.0f, 0.0f, 1.0f);
    const glm::vec3 handJoint = elbow + glm::normalize(forearmVec) * kForearmLen;

    const int upperArm = static_cast<int>(RigSegment::kLeftUpperArm) + s * 3;
    const int forearm = upperArm + 1;
    const int handSeg = upperArm + 2;

    pose.position[upperArm] = shoulder;
    pose.orientation[upperArm] = quatFromYAxis(elbow - shoulder, chassisFwd);
    pose.position[forearm] = elbow;
    pose.orientation[forearm] = quatFromYAxis(handJoint - elbow, chassisFwd);
    pose.position[handSeg] = handJoint;
    pose.orientation[handSeg] = quatFromYAxis(handJoint - elbow, chassisFwd);
  }

  return pose;
}

RiderPose rideRiderPose(const glm::mat4& chassisToWorld, const PedalPayload& pedal) {
  RiderPose local = rideRiderPoseLocal(pedal);
  const glm::quat rot = glm::quat_cast(glm::mat3(chassisToWorld));
  RiderPose world;
  for (int i = 0; i < kRigSegmentCount; ++i) {
    world.position[i] = glm::vec3(chassisToWorld * glm::vec4(local.position[i], 1.0f));
    world.orientation[i] = glm::normalize(rot * local.orientation[i]);
  }
  return world;
}

void buildRiderRagdoll(const glm::mat4& chassisToWorld, const PedalPayload& pedal,
                       const CrashPayload& crash, std::vector<LimbSpawn>& outLimbs,
                       std::vector<JointSpawn>& outJoints) {
  const std::array<RigBone, kRigSegmentCount>& bones = rigBones();
  const RiderPose pose = rideRiderPose(chassisToWorld, pedal);
  const glm::vec3 chassisOrigin(chassisToWorld[3]);

  outLimbs.clear();
  outLimbs.reserve(kRigSegmentCount);
  for (int i = 0; i < kRigSegmentCount; ++i) {
    const RigBone& bone = bones[static_cast<size_t>(i)];
    const glm::quat& q = pose.orientation[i];

    LimbSpawn limb;
    limb.capsule = true;
    limb.rotation = q;
    // The body's centre of mass sits at the middle of the bone.
    limb.position = pose.position[i] + q * glm::vec3(0.0f, bone.length * 0.5f, 0.0f);
    // A capsule whose cylinder section has zero height is a bare sphere; the
    // floor keeps even a short, fat bone (the pelvis) a bone and not a ball.
    limb.halfHeight = std::max(kMinCapsuleHalfHeight, bone.length * 0.5f - bone.radius);
    limb.radius = bone.radius;
    limb.mass = bone.mass;

    // Exact bike velocity handed to every limb, plus a per-limb scatter so the
    // pieces come apart instead of flying as one rigid shape.
    const glm::vec3 lever = limb.position - chassisOrigin;
    limb.linearVelocity =
        crash.bikeLinearVelocity + glm::cross(crash.bikeAngularVelocity, lever) +
        limbScatter(i, rig::kLimbScatter);

    // The body does not merely translate with the bike: it pivots about the
    // *true* contact the crash rule judged, so a limb far from where the bike
    // dug in whips away faster than the one beside it. This is the term that
    // was dead while the bike zeroed its angular velocity before filling the
    // payload; with omega seeded, it is what makes the pieces read as a body
    // spun off the impact instead of a formation teleported together.
    const glm::vec3 aboutContact =
        glm::cross(crash.bikeAngularVelocity, limb.position - crash.contactPoint);
    limb.linearVelocity += aboutContact;

    // The force the rule measured, along the normal it judged with, is a real
    // kick, not a decoration: a hard head-on scatters the limbs far harder than
    // a low-speed dab. A judged contact always carries a normal, but a malformed
    // one must never launch the rider sideways, so a zero normal falls back to
    // world up.
    const glm::vec3 contactNormal =
        glm::dot(crash.contactNormal, crash.contactNormal) > 1e-6f
            ? glm::normalize(crash.contactNormal)
            : glm::vec3(0.0f, 1.0f, 0.0f);
    const float kick =
        clamp(crash.impactForce * kCrashKickPerNewton, 0.0f, kCrashKickMax);
    limb.linearVelocity += contactNormal * kick;

    limb.angularVelocity =
        crash.bikeAngularVelocity + limbScatter(i + 7, rig::kLimbScatter) * 0.5f;
    outLimbs.push_back(limb);
  }

  // The lateral axis every hinge (elbow, knee, ankle) turns about: the chassis
  // right, carried into the world.
  const glm::quat chassisRot = glm::quat_cast(glm::mat3(chassisToWorld));
  const glm::vec3 lateral = glm::normalize(chassisRot * glm::vec3(1.0f, 0.0f, 0.0f));

  outJoints.clear();
  outJoints.reserve(kRigSegmentCount - 1);
  for (int i = 0; i < kRigSegmentCount; ++i) {
    const RigBone& bone = bones[static_cast<size_t>(i)];
    if (bone.parent < 0) continue;

    JointSpawn joint;
    joint.parent = bone.parent;
    joint.child = i;
    joint.pivot = pose.position[i];  // the child's proximal joint
    if (bone.hinge) {
      joint.twistAxis = lateral;
    } else {
      joint.twistAxis = glm::normalize(pose.orientation[i] * glm::vec3(0.0f, 1.0f, 0.0f));
    }
    // A plane axis perpendicular to the twist axis, for the cone's reference.
    glm::vec3 plane = glm::cross(joint.twistAxis, glm::vec3(0.0f, 1.0f, 0.0f));
    if (glm::dot(plane, plane) < 1e-6f) plane = glm::cross(joint.twistAxis, glm::vec3(1.0f, 0.0f, 0.0f));
    joint.planeAxis = glm::normalize(plane);
    joint.swingCone = bone.swingCone;
    joint.twistMin = bone.twistMin;
    joint.twistMax = bone.twistMax;
    outJoints.push_back(joint);
  }
}

}  // namespace trails
