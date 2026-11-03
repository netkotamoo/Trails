#include "world/terrain.hpp"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

#include "core/config.hpp"
#include "core/math_utils.hpp"
#include "world/map_blob.hpp"
#include "world/map_data.hpp"

namespace trails::terrain {
namespace {

using math::clamp01;
using math::fbm;
using math::lerp;
using math::smoothstep;
using math::valueNoise;

/** The live selection. Everything below reads it; nothing else writes it. */
MapId g_map = MapId::kHill;

/**
 * How much of the sculpted table-top applies at (x, z): 1 on the deck, falling
 * smoothly to 0 across the blend, so the feature has no seam to ride into.
 */
float jumpBlend(float x, float z) {
  if (z <= park::kJumpStartZ || z >= park::kJumpEndZ) return 0.0f;
  const float dx = std::abs(x - park::kJumpX);
  if (dx >= park::kJumpHalfWidth + park::kJumpFadeX) return 0.0f;
  return 1.0f - smoothstep(park::kJumpHalfWidth,
                           park::kJumpHalfWidth + park::kJumpFadeX, dx);
}

/**
 * The Milestone 4 test table-top, as a lift added on top of the hill.
 *
 * Working in lift rather than absolute height matters: the bike arrives already
 * pointed 13 deg down the fall line, so the angle it leaves at is the hill's own
 * grade *plus* whatever the kicker stacks on top, and the landing ramp only has
 * to mirror that sum.
 *
 * The profile is smooth at both ends - the kicker starts flat and steepens, the
 * landing ramp is steepest where the bike arrives and flattens back into grade.
 * The one deliberate corner in the whole shape is the lip, where the slope drops
 * from the kicker's angle straight to flat: that is exactly where the wheel stops
 * being able to follow the ground and becomes a projectile.
 */
float jumpLift(float x, float z) {
  const float weight = jumpBlend(x, z);
  if (weight <= 0.0f) return 0.0f;

  const float s = z - park::kJumpStartZ;
  float lift;
  if (s < park::kJumpRampLen) {
    const float u = s / park::kJumpRampLen;
    lift = park::kJumpHeight * u * u;  // gentle at the foot, steepest at the lip
  } else if (s < park::kJumpRampLen + park::kJumpTableLen) {
    lift = park::kJumpHeight;  // the deck the slower flight lands on
  } else {
    const float u =
        (s - park::kJumpRampLen - park::kJumpTableLen) / park::kJumpLandLen;
    const float w = 1.0f - u;
    lift = park::kJumpHeight * w * w;  // landing ramp, easing back out to grade
  }
  return lift * weight;
}

/** Shape of the hillside before the flat trailhead staging area is blended in. */
float rawHeight(float x, float z) {
  const float t = clamp01((z + park::kLength * 0.5f) / park::kLength);  // 0 = top

  // Main descent, easing in at the top and out at the bottom.
  float h = -park::kTotalDrop * smoothstep(0.08f, 0.92f, t);

  // The hill falls away towards both sides, so it reads as a hillside not a plate.
  const float nx = x / (park::kWidth * 0.5f);
  h += 30.0f * nx * nx;

  // Rolling shapes. Both layers are deliberately long-wavelength and thin on
  // octaves, because of how a wheel follows a hill: it is a ballistic object, so
  // any bump whose curvature asks for more downward acceleration than gravity
  // launches it. At 17 m/s that line is a radius of about 58 m, and an unladen
  // bike launched off a 50 m roller stays in the air for well over half a
  // second - which is why the prototype's short octaves chattered under the
  // wheels and threw the rider off every crest. These two layers keep the same
  // relief spread over much longer shapes, and the suspension is left to supply
  // the small bumps.
  h += fbm(x * 0.0040f, z * 0.0040f, 2) * 30.0f;                 // ~250 m / ~123 m
  h += fbm(x * 0.0060f + 31.7f, z * 0.0060f + 12.4f, 1) * 5.0f;  // ~167 m

  h += jumpLift(x, z);  // Milestone 4: the one test table-top

  return h;
}

// ---------------------------------------------------------------------------
// Milestone 5: the two authored tracks.
//
// Each park is a baked height field (the layout is in map_data.hpp): one height
// and one colour per grid cell for the ridable surface, plus the scenery as a
// triangle soup that is drawn but never ridden on. The file is decoded out of
// the binary the first time its park is selected and kept for the rest of the
// run - swapping maps is then free.
// ---------------------------------------------------------------------------

struct BakedMap {
  bool attempted = false;  // a failed decode is not retried on every query
  bool loaded = false;
  int gridX = 0;
  int gridZ = 0;
  float originX = 0.0f;
  float originZ = 0.0f;
  float stepX = 1.0f;
  float stepZ = 1.0f;
  float spawnX = 0.0f;
  float spawnZ = 0.0f;
  float spawnYaw = 0.0f;
  float minHeight = 0.0f;
  float maxHeight = 0.0f;
  std::vector<float> heights;                     // gridX * gridZ, metres
  std::vector<unsigned char> colors;              // gridX * gridZ * 3, sRGB
  std::vector<mapfmt::DecorationVertex> scenery;  // three vertices per triangle
};

// The baked file is little-endian, which is what every platform this ships on
// uses, so these just read it back without any swapping.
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

int16_t readI16(const unsigned char* p) {
  return static_cast<int16_t>(static_cast<uint16_t>(p[0]) |
                              (static_cast<uint16_t>(p[1]) << 8));
}

int hexDigit(char c) { return (c <= '9') ? (c - '0') : ((c | 0x20) - 'a' + 10); }

/**
 * Turns one embedded file into a map. Anything unexpected - a wrong magic, a
 * truncated file - comes back with `loaded` false, which the self-test reports
 * on rather than letting the game quietly draw an empty world.
 */
BakedMap decodeBaked(const mapblob::Blob& blob) {
  BakedMap out;

  std::vector<unsigned char> bytes(static_cast<size_t>(blob.bytes));
  size_t written = 0;
  for (int chunk = 0; chunk < blob.chunkCount; ++chunk) {
    const char* text = blob.chunks[chunk];
    for (size_t i = 0; text[i] != '\0' && written < bytes.size(); i += 2) {
      bytes[written++] =
          static_cast<unsigned char>((hexDigit(text[i]) << 4) | hexDigit(text[i + 1]));
    }
  }
  if (written < sizeof(mapfmt::Header)) return out;
  if (std::memcmp(bytes.data(), mapfmt::kMagic, sizeof(mapfmt::kMagic)) != 0) return out;

  const unsigned char* p = bytes.data() + sizeof(mapfmt::kMagic);
  out.gridX = static_cast<int>(readU32(p)); p += 4;
  out.gridZ = static_cast<int>(readU32(p)); p += 4;
  out.originX = readF32(p); p += 4;
  out.originZ = readF32(p); p += 4;
  out.stepX = readF32(p); p += 4;
  out.stepZ = readF32(p); p += 4;
  out.spawnX = readF32(p); p += 4;
  out.spawnZ = readF32(p); p += 4;
  out.spawnYaw = readF32(p); p += 4;
  const uint32_t sceneryVertices = readU32(p); p += 4;

  if (out.gridX < 2 || out.gridZ < 2 || out.stepX <= 0.0f || out.stepZ <= 0.0f) {
    return out;
  }

  const size_t cells = static_cast<size_t>(out.gridX) * static_cast<size_t>(out.gridZ);
  const size_t needed = sizeof(mapfmt::Header) + cells * 2 + cells * 3 +
                        static_cast<size_t>(sceneryVertices) * sizeof(mapfmt::DecorationVertex);
  if (bytes.size() < needed) return out;

  out.heights.resize(cells);
  out.colors.resize(cells * 3);
  out.minHeight = 1e30f;
  out.maxHeight = -1e30f;
  for (size_t i = 0; i < cells; ++i) {
    const float h = static_cast<float>(readI16(p + i * 2)) / mapfmt::kHeightScale;
    out.heights[i] = h;
    if (h < out.minHeight) out.minHeight = h;
    if (h > out.maxHeight) out.maxHeight = h;
  }
  p += cells * 2;

  std::memcpy(out.colors.data(), p, cells * 3);
  p += cells * 3;

  out.scenery.resize(sceneryVertices);
  if (sceneryVertices > 0) {
    std::memcpy(out.scenery.data(), p,
                static_cast<size_t>(sceneryVertices) * sizeof(mapfmt::DecorationVertex));
  }

  out.loaded = true;
  return out;
}

/** The two parks, decoded on first use and then kept for the rest of the run. */
BakedMap& baked(MapId id) {
  static BakedMap slopestyle;
  static BakedMap downhill;
  BakedMap& map = (id == MapId::kDownhill) ? downhill : slopestyle;
  if (!map.attempted) {
    mapblob::Blob blob = (id == MapId::kDownhill) ? mapblob::downhill() : mapblob::slopestyle();
    BakedMap decoded = decodeBaked(blob);
    decoded.attempted = true;
    map = std::move(decoded);
  }
  return map;
}

/**
 * Bilinear sample of a baked field, clamped to the grid.
 *
 * Interpolating between the four surrounding cells is not a nicety. The wheel
 * rays read whatever this returns, and nearest-cell sampling would put a 0.4 -
 * 0.8 m staircase under them - and a wheel crossing a step is precisely what
 * launches the bike. Clamping means a rider who leaves the map keeps riding on
 * the last row of ground instead of dropping out of the world.
 */
float sampleBaked(const BakedMap& map, float x, float z) {
  if (!map.loaded) return 0.0f;

  const float fx =
      math::clamp((x - map.originX) / map.stepX, 0.0f, static_cast<float>(map.gridX - 1));
  const float fz =
      math::clamp((z - map.originZ) / map.stepZ, 0.0f, static_cast<float>(map.gridZ - 1));
  const int ix = static_cast<int>(fx);
  const int iz = static_cast<int>(fz);
  const int ix1 = (ix + 1 < map.gridX) ? ix + 1 : ix;
  const int iz1 = (iz + 1 < map.gridZ) ? iz + 1 : iz;
  const float tx = fx - static_cast<float>(ix);
  const float tz = fz - static_cast<float>(iz);

  const size_t row0 = static_cast<size_t>(iz) * static_cast<size_t>(map.gridX);
  const size_t row1 = static_cast<size_t>(iz1) * static_cast<size_t>(map.gridX);
  const float h00 = map.heights[row0 + ix];
  const float h10 = map.heights[row0 + ix1];
  const float h01 = map.heights[row1 + ix];
  const float h11 = map.heights[row1 + ix1];
  return lerp(lerp(h00, h10, tx), lerp(h01, h11, tx), tz);
}

/** The map's colours are authored sRGB, as every other colour in the project is. */
glm::vec3 linearColor(const unsigned char* rgb) {
  return math::srgbToLinear(glm::vec3(static_cast<float>(rgb[0]) / 255.0f,
                                      static_cast<float>(rgb[1]) / 255.0f,
                                      static_cast<float>(rgb[2]) / 255.0f));
}

void buildBakedMesh(const BakedMap& map, MeshData& out) {
  out.clear();
  if (!map.loaded) return;

  const int nx = map.gridX;
  const int nz = map.gridZ;
  out.vertices.resize(static_cast<size_t>(nx) * static_cast<size_t>(nz));
  out.indices.reserve(static_cast<size_t>(nx - 1) * static_cast<size_t>(nz - 1) * 6);

  for (int iz = 0; iz < nz; ++iz) {
    for (int ix = 0; ix < nx; ++ix) {
      const size_t i = static_cast<size_t>(iz) * static_cast<size_t>(nx) +
                       static_cast<size_t>(ix);
      out.vertices[i] = {glm::vec3(map.originX + map.stepX * static_cast<float>(ix),
                                   map.heights[i],
                                   map.originZ + map.stepZ * static_cast<float>(iz)),
                         linearColor(&map.colors[i * 3])};
    }
  }

  // Counter-clockwise seen from above so the faces point up, exactly as the
  // hillside mesh is wound.
  for (int iz = 0; iz + 1 < nz; ++iz) {
    for (int ix = 0; ix + 1 < nx; ++ix) {
      const uint32_t a = static_cast<uint32_t>(iz) * nx + ix;
      const uint32_t b = static_cast<uint32_t>(iz) * nx + ix + 1;
      const uint32_t c = static_cast<uint32_t>(iz + 1) * nx + ix + 1;
      const uint32_t d = static_cast<uint32_t>(iz + 1) * nx + ix;

      out.indices.push_back(a);
      out.indices.push_back(d);
      out.indices.push_back(c);
      out.indices.push_back(a);
      out.indices.push_back(c);
      out.indices.push_back(b);
    }
  }
}

/** The scenery arrives as a triangle soup, so its indices are just 0, 1, 2, ... */
void buildBakedDecoration(const BakedMap& map, MeshData& out) {
  out.clear();
  if (!map.loaded) return;

  const float scale = 1.0f / mapfmt::kDecorationScale;
  out.vertices.reserve(map.scenery.size());
  out.indices.reserve(map.scenery.size());
  for (size_t i = 0; i < map.scenery.size(); ++i) {
    const mapfmt::DecorationVertex& v = map.scenery[i];
    out.vertices.push_back({glm::vec3(static_cast<float>(v.x) * scale,
                                      static_cast<float>(v.y) * scale,
                                      static_cast<float>(v.z) * scale),
                            linearColor(&v.r)});
    out.indices.push_back(static_cast<uint32_t>(i));
  }
}

}  // namespace

void setMap(MapId id) { g_map = id; }

MapId map() { return g_map; }

const char* mapName(MapId id) {
  switch (id) {
    case MapId::kSlopestyle:
      return "PLAYGROUND";
    case MapId::kDownhill:
      return "TIME TRIAL";
    case MapId::kHill:
      break;
  }
  return "HILLSIDE";
}

bool mapReady() { return g_map == MapId::kHill || baked(g_map).loaded; }

std::string mapSummary() {
  if (g_map == MapId::kHill) {
    return "sculpted hillside, " + std::to_string(static_cast<int>(park::kTotalDrop)) +
           " m of drop";
  }

  const BakedMap& map = baked(g_map);
  if (!map.loaded) return "baked map failed to load";

  char buffer[160];
  std::snprintf(buffer, sizeof(buffer), "%d x %d grid at %.2f m, %.1f m of relief, %d scenery vertices",
                map.gridX, map.gridZ, static_cast<double>(map.stepX),
                static_cast<double>(map.maxHeight - map.minHeight),
                static_cast<int>(map.scenery.size()));
  return std::string(buffer);
}

glm::vec3 spawnPoint() {
  float x = 0.0f;
  float z = park::kTrailheadZ + 26.0f;  // a little way down the hillside's staging area
  if (g_map != MapId::kHill) {
    const BakedMap& map = baked(g_map);
    x = map.spawnX;
    z = map.spawnZ;
  }
  return glm::vec3(x, height(x, z), z);
}

float spawnYaw() {
  return g_map == MapId::kHill ? 0.0f : baked(g_map).spawnYaw;
}

float height(float x, float z) {
  if (g_map != MapId::kHill) return sampleBaked(baked(g_map), x, z);

  const float t = clamp01((z + park::kLength * 0.5f) / park::kLength);
  const float raw = rawHeight(x, z);

  // Flat staging area at the trailhead, blended in smoothly so there is no seam.
  const float blend = 1.0f - smoothstep(0.0f, 0.09f, t);
  if (blend <= 0.0f) return raw;

  const float stage = rawHeight(x, park::kTrailheadZ + 0.09f * park::kLength);
  return lerp(raw, stage, blend);
}

glm::vec3 normal(float x, float z) {
  const float e = 1.0f;
  const float dhx = height(x + e, z) - height(x - e, z);
  const float dhz = height(x, z + e) - height(x, z - e);
  return glm::normalize(glm::vec3(-dhx / (2.0f * e), 1.0f, -dhz / (2.0f * e)));
}

RayHit raycast(const glm::vec3& origin, const glm::vec3& direction, float maxDistance) {
  RayHit result;
  const glm::vec3 dir = glm::normalize(direction);

  // Positive means "still above the ground".
  const auto above = [&](float t) {
    const glm::vec3 p = origin + dir * t;
    return p.y - height(p.x, p.z);
  };

  const float start = above(0.0f);
  if (start <= 0.0f) {
    result.hit = true;
    result.distance = 0.0f;
    result.point = origin;
    result.normal = normal(origin.x, origin.z);
    return result;
  }

  constexpr float kStep = 0.12f;
  float prevT = 0.0f;
  for (float t = kStep; t <= maxDistance + kStep; t += kStep) {
    const float clampedT = t > maxDistance ? maxDistance : t;
    if (above(clampedT) > 0.0f) {
      prevT = clampedT;
      if (clampedT >= maxDistance) break;
      continue;
    }
    float lo = prevT;
    float hi = clampedT;
    for (int i = 0; i < 14; ++i) {
      const float mid = 0.5f * (lo + hi);
      if (above(mid) > 0.0f) {
        lo = mid;
      } else {
        hi = mid;
      }
    }
    result.hit = true;
    result.distance = 0.5f * (lo + hi);
    result.point = origin + dir * result.distance;
    result.normal = normal(result.point.x, result.point.z);
    return result;
  }

  return result;
}

void buildMesh(MeshData& out) {
  if (g_map != MapId::kHill) {
    buildBakedMesh(baked(g_map), out);
    return;
  }

  const int nx = park::kGridX;
  const int nz = park::kGridZ;
  const int nxv = nx + 1;
  const int nzv = nz + 1;

  const glm::vec3 grass = math::hexToLinear(0x5c6b46);
  const glm::vec3 dryGrass = math::hexToLinear(0x6f7350);
  const glm::vec3 dirt = math::hexToLinear(0x7b6a53);
  const glm::vec3 rock = math::hexToLinear(0x8b8779);
  const glm::vec3 packed = math::hexToLinear(0x8a7458);  // built-up jump surface

  out.clear();
  out.vertices.resize(static_cast<size_t>(nxv) * static_cast<size_t>(nzv));
  out.indices.reserve(static_cast<size_t>(nx) * static_cast<size_t>(nz) * 6);

  for (int iz = 0; iz < nzv; ++iz) {
    const float z = -park::kLength * 0.5f + park::kLength * (static_cast<float>(iz) / nz);
    for (int ix = 0; ix < nxv; ++ix) {
      const float x = -park::kWidth * 0.5f + park::kWidth * (static_cast<float>(ix) / nx);

      // Steepness drives the colour: grass where flat, dirt and rock where steep.
      constexpr float eps = 2.0f;
      const float dhx = height(x + eps, z) - height(x - eps, z);
      const float dhz = height(x, z + eps) - height(x, z - eps);
      const float slope = clamp01(std::sqrt(dhx * dhx + dhz * dhz) / (2.0f * eps * 1.6f));

      const float patch = valueNoise(x * 0.06f, z * 0.06f) * 0.5f + 0.5f;

      glm::vec3 c = glm::mix(grass, dryGrass, patch * 0.8f);
      c = glm::mix(c, dirt, smoothstep(0.18f, 0.62f, slope));
      c = glm::mix(c, rock, smoothstep(0.6f, 0.9f, slope) * 0.7f);

      // Sculpted features are packed dirt, not hillside: without this the jump
      // reads as just another lump in the grass and there is nothing to aim at.
      c = glm::mix(c, packed, jumpBlend(x, z) * 0.8f);

      out.vertices[static_cast<size_t>(iz) * nxv + ix] = {glm::vec3(x, height(x, z), z), c};
    }
  }

  // Counter-clockwise seen from above so the faces point up.
  for (int iz = 0; iz < nz; ++iz) {
    for (int ix = 0; ix < nx; ++ix) {
      const uint32_t a = static_cast<uint32_t>(iz) * nxv + ix;         // (ix,   iz  )
      const uint32_t b = static_cast<uint32_t>(iz) * nxv + ix + 1;     // (ix+1, iz  )
      const uint32_t c = static_cast<uint32_t>(iz + 1) * nxv + ix + 1; // (ix+1, iz+1)
      const uint32_t d = static_cast<uint32_t>(iz + 1) * nxv + ix;     // (ix,   iz+1)

      out.indices.push_back(a);
      out.indices.push_back(d);
      out.indices.push_back(c);
      out.indices.push_back(a);
      out.indices.push_back(c);
      out.indices.push_back(b);
    }
  }
}

void buildDecoration(MeshData& out) {
  if (g_map == MapId::kHill) {
    out.clear();  // the hillside has no scenery, only the sculpted jump
    return;
  }
  buildBakedDecoration(baked(g_map), out);
}

}  // namespace trails::terrain
