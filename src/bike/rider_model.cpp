#include "bike/rider_model.hpp"

#include <cstring>
#include <vector>

#include "bike/rider_blob.hpp"
#include "bike/rider_data.hpp"
#include "core/math_utils.hpp"

namespace trails {
namespace {

// The baked file is little-endian throughout and this build is too, so these
// just read the fields back without swapping - exactly as terrain.cpp does for
// the park files.
uint32_t readU32(const unsigned char* p) {
  return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
         (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
}

float readF32(const unsigned char* p) {
  const uint32_t bits = readU32(p);
  float value = 0.0f;
  std::memcpy(&value, &bits, sizeof(value));
  return value;
}

uint16_t readU16(const unsigned char* p) {
  return static_cast<uint16_t>(static_cast<uint16_t>(p[0]) |
                               (static_cast<uint16_t>(p[1]) << 8));
}

int hexDigit(char c) { return (c <= '9') ? (c - '0') : ((c | 0x20) - 'a' + 10); }

// Field offsets inside the 28-byte RiderVertex. Spelled out rather than
// reinterpret_cast so an unaligned packed read cannot trip strict aliasing.
constexpr size_t kVertStride = sizeof(mapfmt::RiderVertex);
constexpr size_t kColourOffset = 24;  // r, g, b
constexpr size_t kBoneOffset = 27;

}  // namespace

bool loadRiderOutfit(int outfit, std::array<MeshData, kRigSegmentCount>& out) {
  if (outfit < 0 || outfit >= riderblob::kOutfitCount) return false;

  const riderblob::Blob blob = riderblob::outfit(outfit);
  if (blob.bytes <= 0 || blob.chunkCount <= 0) return false;

  std::vector<unsigned char> bytes(static_cast<size_t>(blob.bytes));
  size_t written = 0;
  for (int chunk = 0; chunk < blob.chunkCount; ++chunk) {
    const char* text = blob.chunks[chunk];
    for (size_t i = 0; text[i] != '\0' && written < bytes.size(); i += 2) {
      bytes[written++] = static_cast<unsigned char>((hexDigit(text[i]) << 4) |
                                                    hexDigit(text[i + 1]));
    }
  }
  if (written < sizeof(mapfmt::RiderHeader)) return false;

  const unsigned char* base = bytes.data();
  if (std::memcmp(base, mapfmt::kMagicRider, sizeof(mapfmt::kMagicRider)) != 0) return false;

  const uint32_t vertexCount = readU32(base + 4);
  const uint32_t indexCount = readU32(base + 8);
  if ((indexCount % 3) != 0) return false;
  const size_t needed = sizeof(mapfmt::RiderHeader) +
                        static_cast<size_t>(vertexCount) * kVertStride +
                        static_cast<size_t>(indexCount) * 2;
  if (bytes.size() < needed) return false;

  const unsigned char* verts = base + sizeof(mapfmt::RiderHeader);
  const unsigned char* indices = verts + static_cast<size_t>(vertexCount) * kVertStride;

  for (MeshData& mesh : out) mesh.clear();

  // Each triangle is baked into a single bone, so the whole triangle can be
  // routed by its first corner. Vertices are shared per (position, bone), so a
  // global index maps to exactly one local index per bone - cached here.
  std::vector<int> remap(vertexCount, -1);
  for (uint32_t t = 0; t < indexCount; t += 3) {
    const uint16_t i0 = readU16(indices + static_cast<size_t>(t) * 2);
    const uint16_t i1 = readU16(indices + static_cast<size_t>(t + 1) * 2);
    const uint16_t i2 = readU16(indices + static_cast<size_t>(t + 2) * 2);
    if (i0 >= vertexCount || i1 >= vertexCount || i2 >= vertexCount) return false;

    const unsigned char* first = verts + static_cast<size_t>(i0) * kVertStride;
    const uint8_t bone = first[kBoneOffset];
    if (bone >= kRigSegmentCount) return false;
    MeshData& mesh = out[bone];

    const uint16_t corner[3] = {i0, i1, i2};
    for (int k = 0; k < 3; ++k) {
      const uint16_t g = corner[k];
      if (remap[g] < 0) {
        const unsigned char* rv = verts + static_cast<size_t>(g) * kVertStride;
        Vertex v;
        v.position = glm::vec3(readF32(rv), readF32(rv + 4), readF32(rv + 8));
        v.normal = glm::vec3(readF32(rv + 12), readF32(rv + 16), readF32(rv + 20));
        v.color = math::srgbToLinear(
            glm::vec3(static_cast<float>(rv[kColourOffset + 0]) / 255.0f,
                      static_cast<float>(rv[kColourOffset + 1]) / 255.0f,
                      static_cast<float>(rv[kColourOffset + 2]) / 255.0f));
        remap[g] = static_cast<int>(mesh.vertices.size());
        mesh.vertices.push_back(v);
      }
      mesh.indices.push_back(static_cast<uint32_t>(remap[g]));
    }
  }

  // Every bone must have geometry: a rider is only as whole as its emptiest
  // segment, and silently drawing fifteen limbs would hide a broken bake.
  for (int bone = 0; bone < kRigSegmentCount; ++bone) {
    if (out[bone].indices.empty()) return false;
  }
  return true;
}

}  // namespace trails
