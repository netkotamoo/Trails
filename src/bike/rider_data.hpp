#pragma once
// ---------------------------------------------------------------------------
// The baked rider-skin file format, shared by the offline baker
// (tools/bake_rider.cpp) and the runtime loader (src/bike/rider_model.cpp).
//
// The authored biker models are single static humanoid meshes - no skeleton, no
// animation - in a standing A-pose. This file describes how such a mesh is
// turned into something the sixteen-body rider can wear: every vertex is bound
// rigidly to exactly one of the sixteen ragdoll bones, and is stored in that
// bone's own local frame (origin at the proximal joint, bone axis along local
// +Y). Drawing a group with the matching matrix from bikeRiderMatrices() then
// lands it on the collider it belongs to, with the running pose replacing the
// A-pose - no per-segment fudge, and nothing merged.
//
// The layout mirrors the map format in world/map_data.hpp and is little-endian
// throughout: there is nothing to port to.
// ---------------------------------------------------------------------------

#include <cstdint>

namespace trails::mapfmt {

/** RDR1 tag: one rigidly-skinned rider outfit. */
inline constexpr char kMagicRider[4] = {'R', 'D', 'R', '1'};

#pragma pack(push, 1)

/** RDR1 header (12 bytes), followed by the vertices, then the indices. */
struct RiderHeader {
  char magic[4];
  uint32_t vertexCount;
  uint32_t indexCount;  // uint16 indices, three per triangle
};

/**
 * One skinned vertex, 28 bytes: a position and a normal in the owning bone's
 * local frame, an sRGB colour (the map and model renderers both work in sRGB
 * bytes) and the index of the bone it belongs to - 0 .. kRigSegmentCount - 1.
 */
struct RiderVertex {
  float px, py, pz;
  float nx, ny, nz;
  uint8_t r, g, b;
  uint8_t bone;
};

#pragma pack(pop)

static_assert(sizeof(RiderHeader) == 12, "baked rider header changed size");
static_assert(sizeof(RiderVertex) == 28, "baked rider vertex changed size");

}  // namespace trails::mapfmt
