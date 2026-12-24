// ---------------------------------------------------------------------------
// Offline baker: converts assets/enduro_mtb_medium_poly.stl (binary STL,
// Z-up, +X forward, +Y rider's left, metres) into compact assets/enduro_mtb.bk1
// split into 4 rigid colored sub-meshes in Trails' chassis space (+Y up, +Z
// forward, +X rider's left).
// ---------------------------------------------------------------------------

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

#include "bike/bike_blob.hpp"
#include "core/config.hpp"

namespace {

struct Vec3 {
  float x = 0.0f;
  float y = 0.0f;
  float z = 0.0f;
};

Vec3 operator+(const Vec3& a, const Vec3& b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
Vec3 operator-(const Vec3& a, const Vec3& b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
Vec3 operator*(const Vec3& a, float s) { return {a.x * s, a.y * s, a.z * s}; }

Vec3 cross(const Vec3& a, const Vec3& b) {
  return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

Vec3 normalize(const Vec3& v) {
  const float len = std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
  if (len < 1e-8f) return {0.0f, 1.0f, 0.0f};
  return {v.x / len, v.y / len, v.z / len};
}

// Convert STL Z-up (+X fwd, +Y left) to Trails chassis (+Y up, +Z fwd, +X left).
Vec3 toChassis(const Vec3& v) { return {v.y, v.z, v.x}; }

struct RGB {
  uint8_t r, g, b;
};

// Authentic Enduro MTB palette (sRGB bytes).
constexpr RGB kTyreRubber   {0x19, 0x1B, 0x1E};  // deep matte knobby rubber
constexpr RGB kAlloyRim     {0x2F, 0x34, 0x3A};  // dark anodized alloy rim
constexpr RGB kSpokeSilver  {0xA4, 0xAD, 0xB6};  // brushed stainless spokes/hub
constexpr RGB kDiscRotor    {0xD2, 0xD8, 0xDF};  // machined disc brake rotor
constexpr RGB kFrameCarbon  {0x2C, 0x32, 0x3A};  // stealth carbon-slate frame
constexpr RGB kFrameAccent  {0xDF, 0x6A, 0x26};  // burnt-orange enduro accent
constexpr RGB kKashimaGold  {0xD4, 0x9F, 0x3E};  // Kashima gold fork stanchion
constexpr RGB kForkLower    {0x20, 0x24, 0x29};  // satin magnesium fork casting
constexpr RGB kBarMetal     {0x3A, 0x40, 0x47};  // matte dark alloy bar/stem
constexpr RGB kGripOrange   {0xDE, 0x6C, 0x28};  // lock-on orange grips
constexpr RGB kSaddleBlack  {0x1D, 0x20, 0x24};  // textured matte saddle

uint32_t readU32(const unsigned char* p) {
  return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
         (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
}

float readF32(const unsigned char* p) {
  const uint32_t bits = readU32(p);
  float f = 0.0f;
  std::memcpy(&f, &bits, sizeof(f));
  return f;
}

RGB colorWheelTri(const Vec3& c, float axleX, float axleZ) {
  const float dr = std::sqrt((c.x - axleX) * (c.x - axleX) + (c.z - axleZ) * (c.z - axleZ));
  const float ay = std::abs(c.y);
  // Disc brake rotor on rider's left side (+Y)
  if (c.y > 0.045f && c.y < 0.070f && dr > 0.032f && dr < 0.105f) return kDiscRotor;
  // Hub shell & end-caps
  if (dr < 0.048f && ay < 0.068f) return kSpokeSilver;
  // Knobby outer tyre
  if (dr > 0.292f) return kTyreRubber;
  // Anodized alloy rim hoop
  if (dr > 0.258f && ay < 0.032f) return kAlloyRim;
  // Spokes
  return kSpokeSilver;
}

RGB colorSteerTri(const Vec3& c) {
  // Lock-on orange grips on the outer ends of the 780mm handlebars
  if (std::abs(c.y) > 0.255f && c.z > 0.89f) return kGripOrange;
  // Brake levers slightly forward of the bar
  if (c.x > 0.365f && std::abs(c.y) > 0.18f && std::abs(c.y) < 0.29f) return kSpokeSilver;
  // Stem, bar clamp & riser bar
  return kBarMetal;
}

RGB colorFrameTri(const Vec3& c) {
  // Saddle at the top-rear
  if (c.x < -0.14f && c.x > -0.45f && c.z > 0.82f) return kSaddleBlack;
  // Fork lowers & front fork arch (near front axle)
  if (c.x > 0.42f && c.z < 0.62f) return kForkLower;
  // Kashima gold upper fork stanchions
  if (c.x > 0.33f && c.x < 0.50f && c.z >= 0.62f && c.z <= 0.83f && std::abs(c.y) > 0.035f) {
    return kKashimaGold;
  }
  // Burnt-orange linkage / rocker / rear shock highlight
  if (c.x > -0.22f && c.x < 0.05f && c.z > 0.52f && c.z < 0.69f && std::abs(c.y) < 0.055f) {
    return kFrameAccent;
  }
  // Drivetrain cassette / chainring / cranks near BB
  if (c.x > -0.26f && c.x < 0.04f && c.z > 0.20f && c.z < 0.44f && std::abs(c.y) > 0.055f) {
    return kSpokeSilver;
  }
  // Stealth carbon-slate frame & rear triangle
  return kFrameCarbon;
}

}  // namespace

extern "C" __declspec(dllexport) int trails_bake_bike(const char* stlPath,
                                                      const char* outPath) {
  std::FILE* f = std::fopen(stlPath, "rb");
  if (!f) return 1;
  std::fseek(f, 0, SEEK_END);
  const long sz = std::ftell(f);
  std::fseek(f, 0, SEEK_SET);
  if (sz < 84) {
    std::fclose(f);
    return 2;
  }
  std::vector<unsigned char> buf(static_cast<size_t>(sz));
  std::fread(buf.data(), 1, static_cast<size_t>(sz), f);
  std::fclose(f);

  const uint32_t triCount = readU32(buf.data() + 80);
  if (static_cast<size_t>(sz) < 84u + static_cast<size_t>(triCount) * 50u) return 3;

  // Measured geometry of enduro_mtb_medium_poly.stl (Z-up, +X fwd, +Y left).
  constexpr float kStlRearAxleX  = -0.620f;
  constexpr float kStlFrontAxleX =  0.630f;
  constexpr float kStlAxleZ      =  0.366f;
  constexpr float kStlWheelbase  = kStlFrontAxleX - kStlRearAxleX;  // 1.250 m
  constexpr float kStlMidX       = 0.5f * (kStlRearAxleX + kStlFrontAxleX);
  constexpr float kStlSteerX     =  0.334f;
  constexpr float kStlSteerZ     =  0.855f;

  // Fit cleanly to Trails' physics wheelbase and static sag axle height.
  const float scale = trails::bike::kWheelBase / kStlWheelbase;
  constexpr float kStaticComp =
      trails::bike::kMass * trails::sim::kGravity / (2.0f * trails::bike::kSusStiffness);
  constexpr float kChassisAxleY =
      trails::bike::kMountY - trails::bike::kSusRestLength + kStaticComp;
  constexpr float kGroundY =
      kChassisAxleY - trails::bike::kWheelRadius;

  const auto fitToChassis = [&](const Vec3& stlP) {
    const Vec3 c = toChassis(Vec3{stlP.x - kStlMidX, stlP.y, stlP.z});
    return Vec3{c.x * scale, kGroundY + c.y * scale, c.z * scale};
  };

  const Vec3 rearOrigin  = fitToChassis({kStlRearAxleX, 0.0f, kStlAxleZ});
  const Vec3 frontOrigin = fitToChassis({kStlFrontAxleX, 0.0f, kStlAxleZ});
  const Vec3 steerOrigin = fitToChassis({kStlSteerX, 0.0f, kStlSteerZ});

  std::array<std::vector<trails::bikeblob::BikeVertex>, trails::bikeblob::kPartCount> parts;

  for (uint32_t t = 0; t < triCount; ++t) {
    const unsigned char* p = buf.data() + 84u + static_cast<size_t>(t) * 50u;
    Vec3 raw[3];
    for (int v = 0; v < 3; ++v) {
      const unsigned char* vp = p + 12u + static_cast<size_t>(v) * 12u;
      raw[v] = {readF32(vp), readF32(vp + 4), readF32(vp + 8)};
    }
    const Vec3 c = (raw[0] + raw[1] + raw[2]) * (1.0f / 3.0f);
    const float dr = std::sqrt((c.x - kStlRearAxleX) * (c.x - kStlRearAxleX) +
                               (c.z - kStlAxleZ) * (c.z - kStlAxleZ));
    const float df = std::sqrt((c.x - kStlFrontAxleX) * (c.x - kStlFrontAxleX) +
                               (c.z - kStlAxleZ) * (c.z - kStlAxleZ));
    const float ay = std::abs(c.y);

    const bool isRearWheel =
        (dr < 0.375f) && ((dr > 0.285f && ay < 0.042f) || (ay < 0.025f) ||
                          (dr < 0.055f && ay < 0.065f) ||
                          (dr < 0.105f && c.y > 0.045f && c.y < 0.068f));
    const bool isFrontWheel =
        (df < 0.375f) && ((df > 0.285f && ay < 0.042f) || (ay < 0.025f) ||
                          (df < 0.055f && ay < 0.065f) ||
                          (df < 0.105f && c.y > 0.045f && c.y < 0.068f));

    int part = trails::bikeblob::kFrame;
    RGB col{};
    Vec3 origin{0.0f, 0.0f, 0.0f};
    if (isRearWheel) {
      part = trails::bikeblob::kRearWheel;
      col = colorWheelTri(c, kStlRearAxleX, kStlAxleZ);
      origin = rearOrigin;
    } else if (isFrontWheel) {
      part = trails::bikeblob::kFrontWheel;
      col = colorWheelTri(c, kStlFrontAxleX, kStlAxleZ);
      origin = frontOrigin;
    } else if (c.z > 0.855f && c.x > 0.20f) {
      part = trails::bikeblob::kSteer;
      col = colorSteerTri(c);
      origin = steerOrigin;
    } else {
      part = trails::bikeblob::kFrame;
      col = colorFrameTri(c);
    }

    Vec3 ch[3];
    for (int v = 0; v < 3; ++v) ch[v] = fitToChassis(raw[v]) - origin;
    const Vec3 fn = normalize(cross(ch[1] - ch[0], ch[2] - ch[0]));

    for (int v = 0; v < 3; ++v) {
      trails::bikeblob::BikeVertex outV{};
      outV.px = ch[v].x;
      outV.py = ch[v].y;
      outV.pz = ch[v].z;
      outV.nx = fn.x;
      outV.ny = fn.y;
      outV.nz = fn.z;
      outV.r = col.r;
      outV.g = col.g;
      outV.b = col.b;
      outV.pad = 0;
      parts[part].push_back(outV);
    }
  }

  trails::bikeblob::BikeHeader hdr{};
  std::memcpy(hdr.magic, trails::bikeblob::kMagicBike, 4);
  hdr.rearAxleY = rearOrigin.y;
  hdr.frontAxleY = frontOrigin.y;
  hdr.steerPivotY = steerOrigin.y;
  hdr.steerPivotZ = steerOrigin.z;

  std::FILE* out = std::fopen(outPath, "wb");
  if (!out) return 4;
  std::fwrite(&hdr, sizeof(hdr), 1, out);
  for (int i = 0; i < trails::bikeblob::kPartCount; ++i) {
    const uint32_t vc = static_cast<uint32_t>(parts[i].size());
    std::fwrite(&vc, sizeof(vc), 1, out);
    if (vc > 0) {
      std::fwrite(parts[i].data(), sizeof(trails::bikeblob::BikeVertex), vc, out);
    }
  }
  std::fclose(out);
  return static_cast<int>(triCount);
}
