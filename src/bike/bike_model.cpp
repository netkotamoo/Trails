#include "bike/bike_model.hpp"

#include <cmath>
#include <cstring>
#include <vector>

#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>

#include "bike/bike_blob.hpp"
#include "core/config.hpp"
#include "core/math_utils.hpp"

namespace trails {
namespace {

using math::hexToLinear;

// Palette. Original colours, muted so the bike sits next to the hillside rather
// than shouting over it. The greys are graded and cooled on purpose: the
// aluminium parts read as bright cool metal, clearly brighter than the rubber
// and the shoes, so material identity is legible from hue and value and not
// from shape alone. The shorts get their own value - distinct from the frame
// charcoal and from the shoes - so the leg does not collapse into one dark blob.
const glm::vec3 kFrameColor  = hexToLinear(0x2c3136);  // charcoal
const glm::vec3 kAccentColor = hexToLinear(0xd2703a);  // burnt orange
const glm::vec3 kTyreColor   = hexToLinear(0x1b1d1f);  // matte rubber, darkest
const glm::vec3 kRimColor    = hexToLinear(0xc9d1d9);  // polished rim: brightest cool metal
const glm::vec3 kSpokeColor  = hexToLinear(0x9fa9b3);  // spokes: mid cool metal
const glm::vec3 kMetalColor  = hexToLinear(0xb8c1cb);  // aluminium: bright cool grey
const glm::vec3 kStanchionColor = hexToLinear(0xd4a24c);  // gold anodised fork stanchion
const glm::vec3 kForkLowerColor = hexToLinear(0x23272c);  // dark magnesium fork casting
const glm::vec3 kJerseyColor = hexToLinear(0x35617f);
const glm::vec3 kHelmetColor = hexToLinear(0xdfe3e6);
const glm::vec3 kSkinColor   = hexToLinear(0xb98a63);
const glm::vec3 kShortsColor = hexToLinear(0x39434f);  // dark slate: off the frame charcoal
const glm::vec3 kShoeColor   = hexToLinear(0x1e2124);  // near-black, below the shorts

/** Sag the bike settles to under its own weight, so the frame meets the wheels. */
constexpr float kStaticCompression =
    bike::kMass * sim::kGravity / (2.0f * bike::kSusStiffness);

/** Where the axle line sits in chassis space once the bike is at sag. */
constexpr float kAxleY = bike::kMountY - bike::kSusRestLength + kStaticCompression;

// Frame key points.
const glm::vec3 kRearAxle{0.0f, kAxleY, -bike::kZAxleOffset};
const glm::vec3 kFrontAxle{0.0f, kAxleY, bike::kZAxleOffset};
const glm::vec3 kBottomBracket{0.0f, kAxleY - 0.02f, -0.02f};
const glm::vec3 kSeatTop{0.0f, kAxleY + 0.68f, -0.30f};
const glm::vec3 kHeadTop{0.0f, kAxleY + 0.74f, 0.42f};
const glm::vec3 kHeadBottom{0.0f, kAxleY + 0.62f, 0.52f};
const glm::vec3 kBarCenter{0.0f, kAxleY + 0.80f, 0.37f};
constexpr float kBarHalfWidth = 0.27f;

const float kSides[2] = {-1.0f, 1.0f};
glm::vec3 g_steerPivotLocal = kHeadBottom;

}  // namespace

void buildBikeFrameMesh(MeshData& out) {
  out.clear();
  MeshBuilder b;

  // --- Main sprung front triangle + rear shock body ------------------------
  b.addTube(kBottomBracket, kSeatTop, 0.028f, 8, kFrameColor);       // seat tube
  b.addTube(kBottomBracket, kHeadBottom, 0.034f, 8, kAccentColor);   // down tube
  b.addTube(kSeatTop, kHeadTop, 0.028f, 8, kFrameColor);             // top tube
  b.addTube(kHeadBottom, kHeadTop, 0.034f, 8, kFrameColor);          // head tube

  // Rear shock upper mount & piggyback reservoir under the top tube.
  const glm::vec3 shockTop(0.0f, kSeatTop.y - 0.14f, kSeatTop.z + 0.34f);
  const glm::vec3 shockMid(0.0f, kBottomBracket.y + 0.25f, kBottomBracket.z + 0.05f);
  b.addTube(shockTop, shockMid, 0.024f, 8, kForkLowerColor);         // shock air can
  b.addTube(shockTop + glm::vec3(0.0f, 0.032f, -0.02f),
            shockTop + glm::vec3(0.0f, 0.012f, -0.11f), 0.015f, 6, kStanchionColor);

  // Saddle and chainring.
  b.addBox(glm::vec3(0.0f, kSeatTop.y + 0.045f, kSeatTop.z - 0.03f),
           glm::vec3(0.055f, 0.022f, 0.125f), kFrameColor);
  b.addTorus(kBottomBracket, glm::vec3(1.0f, 0.0f, 0.0f), 0.085f, 0.012f, 12, 5,
             kMetalColor);

  out = b.take();
}

void buildBikeSteerMesh(MeshData& out) {
  out.clear();
  MeshBuilder b;

  // Authored relative to the steering pivot kHeadBottom so rotating about Y
  // turns the stem, bars, grips, brake levers and upper fork stanchions together.
  const glm::vec3 pivot = kHeadBottom;
  const glm::vec3 headTop = kHeadTop - pivot;
  const glm::vec3 barCenter = kBarCenter - pivot;

  b.addTube(headTop, barCenter, 0.022f, 6, kMetalColor);  // stem
  b.addTube(glm::vec3(-kBarHalfWidth, barCenter.y, barCenter.z),
            glm::vec3(kBarHalfWidth, barCenter.y, barCenter.z), 0.017f, 6,
            kMetalColor);  // handlebar

  const glm::vec3 forkDir = glm::normalize(kFrontAxle - kHeadBottom);
  for (int s = 0; s < 2; ++s) {
    const float sx = kSides[s];
    // Grips & brake levers.
    b.addTube(glm::vec3(sx * 0.19f, barCenter.y, barCenter.z),
              glm::vec3(sx * kBarHalfWidth, barCenter.y, barCenter.z), 0.024f, 6,
              kAccentColor);
    b.addTube(glm::vec3(sx * 0.175f, barCenter.y - 0.008f, barCenter.z + 0.015f),
              glm::vec3(sx * 0.225f, barCenter.y - 0.025f, barCenter.z + 0.065f),
              0.007f, 5, kFrameColor);

    // Fork crown shoulder + gold anodised upper stanchion (slides inside lowers).
    const glm::vec3 crownSide(sx * 0.056f, 0.0f, 0.0f);
    b.addTube(glm::vec3(0.0f), crownSide, 0.024f, 6, kFrameColor);
    b.addTube(crownSide, crownSide + forkDir * 0.44f, 0.019f, 8, kStanchionColor);
  }

  out = b.take();
}

void buildBikeForkLowerMesh(MeshData& out) {
  out.clear();
  MeshBuilder b;

  // Authored at the front axle origin, local +Y pointing straight up the fork
  // axis toward kHeadBottom so telescoping travel slides coaxially over the
  // gold upper stanchions.
  constexpr float kLowerLen = 0.37f;
  for (int s = 0; s < 2; ++s) {
    const float sx = kSides[s];
    const glm::vec3 dropout(sx * 0.056f, 0.0f, 0.0f);
    const glm::vec3 sealTop(sx * 0.056f, kLowerLen, 0.0f);
    b.addTube(dropout, sealTop, 0.027f, 8, kForkLowerColor);
    b.addTorus(sealTop, glm::vec3(0.0f, 1.0f, 0.0f), 0.025f, 0.006f, 10, 5, kFrameColor);
  }
  // Fork arch/bridge over the front tyre + front brake rotor & caliper.
  b.addTube(glm::vec3(-0.056f, kLowerLen - 0.025f, 0.03f),
            glm::vec3(0.056f, kLowerLen - 0.025f, 0.03f), 0.016f, 6, kForkLowerColor);
  b.addTorus(glm::vec3(0.044f, 0.0f, 0.0f), glm::vec3(1.0f, 0.0f, 0.0f), 0.085f, 0.004f,
             14, 4, kMetalColor);

  out = b.take();
}

void buildBikeSwingarmMesh(MeshData& out) {
  out.clear();
  MeshBuilder b;

  // Authored about kBottomBracket so a single pitch rotation around +X tracks
  // the rear axle throughout suspension compression and rebound.
  const glm::vec3 rearRel = kRearAxle - kBottomBracket;
  const glm::vec3 rockerTop(0.0f, 0.25f, -0.06f);
  const glm::vec3 shockShaftTop(0.0f, 0.27f, 0.05f);

  for (int s = 0; s < 2; ++s) {
    const float sx = kSides[s];
    const glm::vec3 chainPivot(sx * 0.055f, 0.0f, 0.0f);
    const glm::vec3 dropout = rearRel + glm::vec3(sx * 0.055f, 0.0f, 0.0f);
    const glm::vec3 rockerSide = rockerTop + glm::vec3(sx * 0.048f, 0.0f, 0.0f);
    b.addTube(chainPivot, dropout, 0.019f, 6, kFrameColor);   // chainstay
    b.addTube(rockerSide, dropout, 0.017f, 6, kFrameColor);   // seatstay
    b.addTube(rockerSide, shockShaftTop, 0.014f, 6, kAccentColor);  // rocker link
  }
  // Rear shock gold damper shaft + rear brake rotor.
  b.addTube(rockerTop, shockShaftTop + glm::vec3(0.0f, 0.14f, 0.12f), 0.014f, 6,
            kStanchionColor);
  b.addTorus(rearRel + glm::vec3(0.044f, 0.0f, 0.0f), glm::vec3(1.0f, 0.0f, 0.0f),
             0.082f, 0.004f, 14, 4, kMetalColor);

  out = b.take();
}

void buildBikeCrankMesh(MeshData& out) {
  out.clear();
  MeshBuilder b;

  // Authored about the bottom bracket, in the crank plane (Y-Z), so the whole
  // mesh can be turned by crankAngle about chassis +X. rider_rig turns the legs
  // and the drawn arms by the very same angle, so the feet ride the pedals.
  const float r = rig::kCrankRadius;
  b.addTube(glm::vec3(-0.075f, 0.0f, 0.0f), glm::vec3(0.075f, 0.0f, 0.0f), 0.014f, 6,
            kMetalColor);  // bottom-bracket spindle
  b.addTube(glm::vec3(0.0f), glm::vec3(0.10f, -r, 0.0f), 0.015f, 6, kMetalColor);  // left arm
  b.addTube(glm::vec3(0.0f), glm::vec3(-0.10f, r, 0.0f), 0.015f, 6, kMetalColor);  // right arm

  out = b.take();
}

void buildBikePedalMesh(MeshData& out) {
  out.clear();
  MeshBuilder b;
  // A single level pedal, centred on its own origin; drawn once per crank.
  b.addBox(glm::vec3(0.0f), glm::vec3(0.05f, 0.010f, 0.038f), kFrameColor);
  out = b.take();
}

void buildBikeRiderMeshes(std::array<MeshData, kRigSegmentCount>& out) {
  const std::array<RigBone, kRigSegmentCount>& bones = rigBones();

  for (int i = 0; i < kRigSegmentCount; ++i) {
    MeshData& mesh = out[static_cast<size_t>(i)];
    mesh.clear();
    MeshBuilder b;

    const RigBone& bone = bones[static_cast<size_t>(i)];
    const RigSegment segment = static_cast<RigSegment>(i);

    glm::vec3 color = kJerseyColor;
    switch (segment) {
      case RigSegment::kNeck:
      case RigSegment::kHead:
      case RigSegment::kLeftForearm:
      case RigSegment::kRightForearm:
      case RigSegment::kLeftHand:
      case RigSegment::kRightHand:
      case RigSegment::kLeftShin:
      case RigSegment::kRightShin:
        color = kSkinColor;
        break;
      case RigSegment::kLeftThigh:
      case RigSegment::kRightThigh:
        color = kShortsColor;  // shorts
        break;
      case RigSegment::kLeftFoot:
      case RigSegment::kRightFoot:
        color = kShoeColor;
        break;
      default:
        color = kJerseyColor;
        break;
    }

    // Authored in the bone's own space: origin at the proximal joint, bone axis
    // along local +Y. No merged body hull anywhere - one mesh per body.
    const glm::vec3 root(0.0f);
    const glm::vec3 tip(0.0f, bone.length, 0.0f);
    b.addTube(root, tip, bone.radius, 8, color);
    b.addSphere(root, bone.radius, 8, color);
    b.addSphere(tip, bone.radius, 8, color);

    if (segment == RigSegment::kHead) {
      b.addSphere(glm::vec3(0.0f, bone.length * 0.55f, 0.0f), bone.radius * 1.15f, 10,
                  kHelmetColor);  // helmet
    }

    mesh = b.take();
  }
}

void buildBikeWheelMesh(MeshData& out) {
  out.clear();
  MeshBuilder b;

  const glm::vec3 axis(1.0f, 0.0f, 0.0f);
  b.addTorus(glm::vec3(0.0f), axis, 0.300f, 0.040f, 18, 8, kTyreColor);  // tyre
  b.addTorus(glm::vec3(0.0f), axis, 0.252f, 0.026f, 18, 6, kRimColor);   // rim
  b.addTube(glm::vec3(-0.042f, 0.0f, 0.0f), glm::vec3(0.042f, 0.0f, 0.0f), 0.020f, 6,
            kMetalColor);  // hub

  constexpr int kSpokes = 12;
  for (int i = 0; i < kSpokes; ++i) {
    const float a = (2.0f * math::kPi * static_cast<float>(i)) /
                    static_cast<float>(kSpokes);
    const glm::vec3 rimPoint(0.0f, std::cos(a) * 0.240f, std::sin(a) * 0.240f);
    const glm::vec3 hubPoint(i % 2 == 0 ? 0.032f : -0.032f, 0.0f, 0.0f);
    b.addTube(hubPoint, rimPoint, 0.007f, 4, kSpokeColor);
  }

  out = b.take();
}

glm::mat4 bikeFrameMatrix(const Bike& bike) {
  // The model is rendered smaller than its physics size so the trails read as
  // wider. The shrink is anchored at the tyre contact patch - the point directly
  // below the chassis origin that sits on the ground - not at the centre of
  // mass. Scaling about the centre of mass lifted the wheels with it and left
  // the bike hovering a hand's width off the dirt; scaling about the contact
  // keeps the tyres planted however small the model is drawn.
  const float anchor = Bike::restHeightAboveGround();
  const glm::mat4 toGround =
      glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, -anchor, 0.0f));
  const glm::mat4 backUp =
      glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, anchor, 0.0f));
  return glm::translate(glm::mat4(1.0f), bike.position()) *
         glm::mat4_cast(bike.orientation()) *
         toGround * glm::scale(glm::mat4(1.0f), glm::vec3(bike::kModelScale)) *
         backUp;
}

void riderMatricesFor(const glm::mat4& chassisFrame, const PedalPayload& pedal,
                      std::array<glm::mat4, kRigSegmentCount>& out) {
  // The limb meshes are authored from the proximal joint down the bone's +Y, so
  // each matrix is just the pose's own joint frame carried into the world.
  const RiderPose pose = rideRiderPoseLocal(pedal);
  for (int i = 0; i < kRigSegmentCount; ++i) {
    out[static_cast<size_t>(i)] =
        chassisFrame * glm::translate(glm::mat4(1.0f), pose.position[i]) *
        glm::mat4_cast(pose.orientation[i]);
  }
}

void bikeRiderMatrices(const Bike& bike, std::array<glm::mat4, kRigSegmentCount>& out) {
  if (bike.ragdollActive()) {
    // The physics owns each limb now, and Jolt spawns the rig 1:1 with the world
    // (no model scale - see the crash handoff in bike.cpp). The riding branch
    // below draws the rider through bikeFrameMatrix, which shrinks the model to
    // bike::kModelScale anchored at the tyre contact patch. Without that shrink
    // here the rider would visibly pop about a third larger on the detach frame.
    // The anchor is applied about the wreck's own contact patch - the same
    // toGround * scale(kModelScale) * backUp the chassis uses, conjugated by the
    // wreck's chassis-to-world transform - so the very first drawn crash frame
    // matches the last drawn riding frame with no jump at all.
    const float anchor = Bike::restHeightAboveGround();
    const glm::mat4 toGround =
        glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, -anchor, 0.0f));
    const glm::mat4 backUp =
        glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, anchor, 0.0f));
    const glm::mat4 chassisToWorld =
        glm::translate(glm::mat4(1.0f), bike.position()) * glm::mat4_cast(bike.orientation());
    const glm::mat4 shrink =
        chassisToWorld * toGround *
        glm::scale(glm::mat4(1.0f), glm::vec3(bike::kModelScale)) * backUp *
        glm::inverse(chassisToWorld);

    // The mesh is authored at the proximal joint and the body's origin is the
    // bone's midpoint, so the half-length shift drops the drawn limb exactly
    // onto its own collider.
    const std::array<RigBone, kRigSegmentCount>& bones = rigBones();
    for (int i = 0; i < kRigSegmentCount; ++i) {
      const glm::vec3 half(0.0f, bones[static_cast<size_t>(i)].length * 0.5f, 0.0f);
      out[static_cast<size_t>(i)] =
          shrink * glm::translate(glm::mat4(1.0f), bike.limbPosition(i)) *
          glm::mat4_cast(bike.limbOrientation(i)) *
          glm::translate(glm::mat4(1.0f), -half);
    }
    return;
  }
  riderMatricesFor(bikeFrameMatrix(bike), bike.pedalPayload(), out);
}

glm::mat4 crankMatrixFor(const glm::mat4& chassisFrame, float crankAngle) {
  return chassisFrame * glm::translate(glm::mat4(1.0f), crankCentreLocal()) *
         glm::rotate(glm::mat4(1.0f), crankAngle, glm::vec3(1.0f, 0.0f, 0.0f));
}

glm::mat4 pedalMatrixFor(const glm::mat4& chassisFrame, float crankAngle, float side) {
  return chassisFrame *
         glm::translate(glm::mat4(1.0f), crankPedalLocal(crankAngle, side));
}

glm::mat4 bikeWheelMatrix(const Bike& bike, int index) {
  const float steer = index == 1 ? (bike.steerAngle() + bike.barChatterAngle()) : 0.0f;
  const float spin = bike.wheel(index).spinAngle;
  return bikeFrameMatrix(bike) *
         glm::translate(glm::mat4(1.0f), bike.wheelAxleLocal(index)) *
         glm::rotate(glm::mat4(1.0f), steer, glm::vec3(0.0f, 1.0f, 0.0f)) *
         glm::rotate(glm::mat4(1.0f), spin, glm::vec3(1.0f, 0.0f, 0.0f));
}

glm::mat4 bikeSteerMatrixFor(const glm::mat4& chassisFrame, float steerAngle) {
  return chassisFrame * glm::translate(glm::mat4(1.0f), g_steerPivotLocal) *
         glm::rotate(glm::mat4(1.0f), steerAngle, glm::vec3(0.0f, 1.0f, 0.0f));
}

glm::vec3 bikeSteerPivotLocal() { return g_steerPivotLocal; }

glm::mat4 bikeSteerMatrix(const Bike& bike) {
  return bikeSteerMatrixFor(bikeFrameMatrix(bike),
                            bike.steerAngle() + bike.barChatterAngle());
}

glm::mat4 bikeForkLowerMatrixFor(const glm::mat4& chassisFrame,
                                 const glm::vec3& frontAxleLocal, float steerAngle) {
  glm::vec3 upAxis = kHeadBottom - frontAxleLocal;
  const float len = glm::length(upAxis);
  upAxis = len > 1e-4f ? (upAxis / len) : glm::vec3(0.0f, 1.0f, 0.0f);
  const glm::vec3 steerFwd(std::sin(steerAngle), 0.0f, std::cos(steerAngle));
  glm::vec3 zAxis = steerFwd - upAxis * glm::dot(steerFwd, upAxis);
  if (glm::dot(zAxis, zAxis) < 1e-6f) zAxis = glm::vec3(0.0f, 0.0f, 1.0f);
  zAxis = glm::normalize(zAxis);
  const glm::vec3 xAxis = glm::normalize(glm::cross(upAxis, zAxis));
  const glm::mat4 basis(glm::vec4(xAxis, 0.0f), glm::vec4(upAxis, 0.0f),
                        glm::vec4(zAxis, 0.0f), glm::vec4(0.0f, 0.0f, 0.0f, 1.0f));
  return chassisFrame * glm::translate(glm::mat4(1.0f), frontAxleLocal) * basis;
}

glm::mat4 bikeForkLowerMatrix(const Bike& bike) {
  return bikeForkLowerMatrixFor(bikeFrameMatrix(bike), bike.wheelAxleLocal(1),
                                bike.steerAngle() + bike.barChatterAngle());
}

glm::mat4 bikeSwingarmMatrixFor(const glm::mat4& chassisFrame,
                                const glm::vec3& rearAxleLocal) {
  const glm::vec3 restVec = kRearAxle - kBottomBracket;
  const glm::vec3 curVec = rearAxleLocal - kBottomBracket;
  const float restAngle = std::atan2(restVec.y, -restVec.z);
  const float curAngle = std::atan2(curVec.y, -curVec.z);
  // Positive rotation about +X lifts -Z (+Y) when rear wheel compresses upward.
  const float deltaAngle = curAngle - restAngle;
  return chassisFrame * glm::translate(glm::mat4(1.0f), kBottomBracket) *
         glm::rotate(glm::mat4(1.0f), deltaAngle, glm::vec3(1.0f, 0.0f, 0.0f));
}

glm::mat4 bikeSwingarmMatrix(const Bike& bike) {
  return bikeSwingarmMatrixFor(bikeFrameMatrix(bike), bike.wheelAxleLocal(0));
}

namespace {

int bikeHexDigit(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  const char lower = static_cast<char>(c | 0x20);
  if (lower >= 'a' && lower <= 'f') return lower - 'a' + 10;
  return 0;
}

uint32_t bikeReadU32(const unsigned char* p) {
  return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
         (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
}

float bikeReadF32(const unsigned char* p) {
  const uint32_t bits = bikeReadU32(p);
  float v = 0.0f;
  std::memcpy(&v, &bits, sizeof(v));
  return v;
}

}  // namespace

bool loadEnduroBikeMeshes(MeshData& outFrame, MeshData& outSteer,
                          MeshData& outRearWheel, MeshData& outFrontWheel) {
  const bikeblob::Blob blob = bikeblob::enduroMtb();
  if (blob.chunks == nullptr || blob.chunkCount <= 0 ||
      blob.bytes < sizeof(bikeblob::BikeHeader)) {
    return false;
  }

  std::vector<unsigned char> bytes(blob.bytes);
  std::size_t written = 0;
  for (int c = 0; c < blob.chunkCount; ++c) {
    const char* text = blob.chunks[c];
    if (text == nullptr) continue;
    for (std::size_t i = 0; text[i] != '\0' && text[i + 1] != '\0' && written < blob.bytes;
         i += 2) {
      bytes[written++] =
          static_cast<unsigned char>((bikeHexDigit(text[i]) << 4) | bikeHexDigit(text[i + 1]));
    }
  }
  if (written < sizeof(bikeblob::BikeHeader)) return false;
  if (std::memcmp(bytes.data(), bikeblob::kMagicBike, 4) != 0) return false;

  // Use the exact steering pivot stored by tools/bake_bike.cpp.
  const float steerY = bikeReadF32(bytes.data() + 12);
  const float steerZ = bikeReadF32(bytes.data() + 16);
  g_steerPivotLocal = glm::vec3(0.0f, steerY, steerZ);

  // Read the four sub-meshes directly into MeshData.
  std::size_t offset = sizeof(bikeblob::BikeHeader);
  MeshData* targets[bikeblob::kPartCount] = {&outFrame, &outSteer, &outRearWheel,
                                             &outFrontWheel};
  for (int part = 0; part < bikeblob::kPartCount; ++part) {
    if (offset + 4 > bytes.size()) return false;
    const uint32_t vertCount = bikeReadU32(bytes.data() + offset);
    offset += 4;
    const std::size_t needed =
        static_cast<std::size_t>(vertCount) * sizeof(bikeblob::BikeVertex);
    if (offset + needed > bytes.size()) return false;

    MeshData& dst = *targets[part];
    dst.clear();
    dst.vertices.reserve(vertCount);
    dst.indices.reserve(vertCount);
    const unsigned char* base = bytes.data() + offset;
    for (uint32_t i = 0; i < vertCount; ++i) {
      const unsigned char* rv = base + static_cast<std::size_t>(i) * sizeof(bikeblob::BikeVertex);
      Vertex v;
      v.position = glm::vec3(bikeReadF32(rv), bikeReadF32(rv + 4), bikeReadF32(rv + 8));
      v.normal = glm::vec3(bikeReadF32(rv + 12), bikeReadF32(rv + 16), bikeReadF32(rv + 20));
      v.color = math::srgbToLinear(glm::vec3(static_cast<float>(rv[24]) / 255.0f,
                                             static_cast<float>(rv[25]) / 255.0f,
                                             static_cast<float>(rv[26]) / 255.0f));
      dst.vertices.push_back(v);
      dst.indices.push_back(i);
    }
    offset += needed;
  }

  return !outFrame.indices.empty() && !outRearWheel.indices.empty() &&
         !outFrontWheel.indices.empty();
}

}  // namespace trails
