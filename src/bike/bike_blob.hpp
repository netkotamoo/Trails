#pragma once
// ---------------------------------------------------------------------------
// Embedded Enduro MTB binary mesh (assets/enduro_mtb.bk1), baked offline from
// enduro_mtb_medium_poly.stl by tools/bake_bike.cpp.
//
// Format: "BIK1" magic (4 bytes) followed by 4 sub-meshes:
//   0 = frame + fork lowers + drivetrain + saddle (chassis space, rest pose)
//   1 = steered cockpit / bars / grips / stem (relative to steer pivot)
//   2 = rear wheel (centred on rear axle)
//   3 = front wheel (centred on front axle)
// Each sub-mesh stores uint32_t triCount, then triCount * 3 vertices of
// (float px, py, pz, nx, ny, nz; uint8_t r, g, b; uint8_t pad).
// ---------------------------------------------------------------------------

#include <cstddef>
#include <cstdint>

namespace trails::bikeblob {

inline constexpr char kMagicBike[4] = {'B', 'I', 'K', '1'};
inline constexpr int kPartCount = 4;

enum Part : int {
  kFrame = 0,
  kSteer = 1,
  kRearWheel = 2,
  kFrontWheel = 3,
};

#pragma pack(push, 1)
struct BikeHeader {
  char magic[4];
  float rearAxleY;   // chassis-space axle height at static sag
  float frontAxleY;
  float steerPivotY; // chassis-space steering head pivot
  float steerPivotZ;
};

struct BikeVertex {
  float px, py, pz;
  float nx, ny, nz;
  uint8_t r, g, b;
  uint8_t pad;
};
#pragma pack(pop)

static_assert(sizeof(BikeHeader) == 20, "BikeHeader size changed");
static_assert(sizeof(BikeVertex) == 28, "BikeVertex size changed");

struct Blob {
  const char* const* chunks;
  int chunkCount;
  std::size_t bytes;
};

/** Returns the hex-encoded enduro_mtb.bk1 blob (generated/bike_blob.cpp). */
Blob enduroMtb();

}  // namespace trails::bikeblob
