#include "bike/bike_model.hpp"

#include <cmath>

#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>

#include "core/config.hpp"
#include "core/math_utils.hpp"

namespace trails {
namespace {

using math::hexToLinear;

// Palette. Original colours, muted so the bike sits next to the hillside rather
// than shouting over it.
const glm::vec3 kFrameColor  = hexToLinear(0x2c3136);  // charcoal
const glm::vec3 kAccentColor = hexToLinear(0xd2703a);  // burnt orange
const glm::vec3 kTyreColor   = hexToLinear(0x1b1d1f);
const glm::vec3 kRimColor    = hexToLinear(0xa9aeb3);
const glm::vec3 kSpokeColor  = hexToLinear(0x8c9196);
const glm::vec3 kMetalColor  = hexToLinear(0x9aa0a6);
const glm::vec3 kJerseyColor = hexToLinear(0x35617f);
const glm::vec3 kHelmetColor = hexToLinear(0xdfe3e6);
const glm::vec3 kSkinColor   = hexToLinear(0xb98a63);
const glm::vec3 kShoeColor   = hexToLinear(0x1e2124);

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

}  // namespace

void buildBikeFrameMesh(MeshData& out) {
  out.clear();
  MeshBuilder b;

  // --- Frame ---------------------------------------------------------------
  b.addTube(kBottomBracket, kSeatTop, 0.028f, 8, kFrameColor);       // seat tube
  b.addTube(kBottomBracket, kHeadBottom, 0.034f, 8, kAccentColor);   // down tube
  b.addTube(kSeatTop, kHeadTop, 0.028f, 8, kFrameColor);             // top tube
  b.addTube(kHeadBottom, kHeadTop, 0.032f, 8, kFrameColor);          // head tube
  b.addTube(kHeadTop, kBarCenter, 0.022f, 6, kMetalColor);           // stem

  for (int s = 0; s < 2; ++s) {
    const float sx = kSides[s];
    const glm::vec3 chainStart = kBottomBracket + glm::vec3(sx * 0.055f, 0.0f, 0.0f);
    const glm::vec3 seatStart = kSeatTop + glm::vec3(sx * 0.045f, 0.0f, 0.0f);
    const glm::vec3 rear = kRearAxle + glm::vec3(sx * 0.055f, 0.0f, 0.0f);
    const glm::vec3 forkTop = kHeadBottom + glm::vec3(sx * 0.055f, 0.0f, 0.0f);
    const glm::vec3 front = kFrontAxle + glm::vec3(sx * 0.050f, 0.0f, 0.0f);

    b.addTube(chainStart, rear, 0.019f, 6, kFrameColor);  // chainstay
    b.addTube(seatStart, rear, 0.017f, 6, kFrameColor);   // seatstay
    b.addTube(forkTop, front, 0.026f, 6, kMetalColor);    // fork leg
  }

  // Handlebar and grips.
  b.addTube(glm::vec3(-kBarHalfWidth, kBarCenter.y, kBarCenter.z),
            glm::vec3(kBarHalfWidth, kBarCenter.y, kBarCenter.z), 0.017f, 6,
            kMetalColor);
  for (int s = 0; s < 2; ++s) {
    const float sx = kSides[s];
    b.addTube(glm::vec3(sx * 0.20f, kBarCenter.y, kBarCenter.z),
              glm::vec3(sx * kBarHalfWidth, kBarCenter.y, kBarCenter.z), 0.024f, 6,
              kAccentColor);
  }

  // Saddle, crank and pedals.
  b.addBox(glm::vec3(0.0f, kSeatTop.y + 0.045f, kSeatTop.z - 0.03f),
           glm::vec3(0.055f, 0.022f, 0.125f), kFrameColor);
  b.addTorus(kBottomBracket, glm::vec3(1.0f, 0.0f, 0.0f), 0.085f, 0.012f, 12, 5,
             kMetalColor);
  for (int s = 0; s < 2; ++s) {
    const float sx = kSides[s] * 0.10f;
    const glm::vec3 pedal(sx, kBottomBracket.y - 0.09f,
                          kBottomBracket.z + (s == 0 ? -0.14f : 0.14f));
    b.addTube(kBottomBracket + glm::vec3(sx, 0.0f, 0.0f), pedal, 0.015f, 5,
              kMetalColor);
    b.addBox(pedal, glm::vec3(0.05f, 0.010f, 0.038f), kFrameColor);
  }

  // --- Rider is a separate mesh (see buildBikeRiderMesh) so a crash can throw
  //     the rider clear of the bike.

  out = b.take();
}

void buildBikeRiderMesh(MeshData& out) {
  out.clear();
  MeshBuilder b;

  // Rides attached, arcade style: same chassis space as the frame.
  const glm::vec3 hip(0.0f, kSeatTop.y + 0.10f, kSeatTop.z - 0.02f);
  const glm::vec3 chest(0.0f, kSeatTop.y + 0.46f, 0.14f);

  b.addTube(hip, chest, 0.105f, 8, kJerseyColor);  // torso
  b.addSphere(glm::vec3(0.0f, chest.y + 0.13f, chest.z + 0.08f), 0.095f, 10,
              kSkinColor);  // head
  b.addSphere(glm::vec3(0.0f, chest.y + 0.17f, chest.z + 0.06f), 0.115f, 10,
              kHelmetColor);  // helmet

  for (int s = 0; s < 2; ++s) {
    const float sx = kSides[s];
    const glm::vec3 shoulder(sx * 0.145f, chest.y + 0.02f, chest.z - 0.01f);
    const glm::vec3 elbow(sx * 0.215f, chest.y - 0.16f, chest.z + 0.08f);
    const glm::vec3 hand(sx * 0.21f, kBarCenter.y, kBarCenter.z);

    const glm::vec3 hipSide(sx * 0.085f, hip.y - 0.02f, hip.z);
    const glm::vec3 knee(sx * 0.115f, kAxleY + 0.33f, 0.06f);
    const glm::vec3 foot(sx * 0.10f, kBottomBracket.y - 0.09f, kBottomBracket.z);

    b.addTube(shoulder, elbow, 0.055f, 6, kJerseyColor);  // upper arm
    b.addTube(elbow, hand, 0.045f, 6, kSkinColor);        // forearm
    b.addTube(hipSide, knee, 0.075f, 6, kFrameColor);     // thigh
    b.addTube(knee, foot, 0.06f, 6, kSkinColor);          // shin
    b.addBox(foot + glm::vec3(0.0f, 0.03f, 0.02f), glm::vec3(0.05f, 0.045f, 0.09f),
             kShoeColor);
  }

  out = b.take();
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

glm::mat4 bikeRiderMatrix(const Bike& bike) {
  if (bike.ragdollActive()) {
    // The rider is a thrown body now. The model is authored sitting on the bike,
    // so shift it by the seat offset and place that point on the body's pose;
    // after that it falls with the box rather than with the frame.
    const glm::vec3 seat(0.0f, bike::kBodySeatUp, -bike::kBodySeatBack);
    return glm::translate(glm::mat4(1.0f), bike.riderPosition()) *
           glm::mat4_cast(bike.riderOrientation()) *
           glm::translate(glm::mat4(1.0f), -seat) *
           glm::scale(glm::mat4(1.0f), glm::vec3(bike::kModelScale));
  }

  glm::mat4 model = bikeFrameMatrix(bike);
  if (!bike.crashed()) return model;

  // Scripted separation: the rider is thrown up and back out of the saddle as
  // the tumble runs, so the two pieces read as separate objects.
  const float t = bike.crashProgress();
  const float ease = t * t;
  model = model * glm::translate(glm::mat4(1.0f),
                                 glm::vec3(0.0f, 1.15f * ease, -0.85f * ease));
  model = model * glm::mat4_cast(glm::angleAxis(2.4f * ease, glm::vec3(1.0f, 0.0f, 0.0f)));
  return model;
}

glm::mat4 bikeWheelMatrix(const Bike& bike, int index) {
  const float steer = index == 1 ? bike.steerAngle() : 0.0f;
  const float spin = bike.wheel(index).spinAngle;
  return bikeFrameMatrix(bike) *
         glm::translate(glm::mat4(1.0f), bike.wheelAxleLocal(index)) *
         glm::rotate(glm::mat4(1.0f), steer, glm::vec3(0.0f, 1.0f, 0.0f)) *
         glm::rotate(glm::mat4(1.0f), spin, glm::vec3(1.0f, 0.0f, 0.0f));
}

}  // namespace trails
