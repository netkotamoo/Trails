#include "world/terrain.hpp"

#include <algorithm>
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

struct RideableTri {
  glm::vec3 a{0.0f};
  glm::vec3 b{0.0f};
  glm::vec3 c{0.0f};
  glm::vec3 normal{0.0f, 1.0f, 0.0f};
  float minX = 0.0f;
  float maxX = 0.0f;
  float minZ = 0.0f;
  float maxZ = 0.0f;
  float invArea = 0.0f;
};

struct CoverBox {
  float minX = 0.0f;
  float maxX = 0.0f;
  float minZ = 0.0f;
  float maxZ = 0.0f;
  float roofY = 0.0f;
};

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
  // TSL1 quantises scenery with a fixed scale; TSL2/TSL3 carry the scale they
  // were built with, because the alpine park is far too wide for the fixed one.
  float decorationScale = mapfmt::kDecorationScale;
  std::vector<float> heights;                     // gridX * gridZ, metres (pure sculpted terrain)
  std::vector<unsigned char> colors;              // gridX * gridZ * 3, sRGB
  std::vector<mapfmt::DecorationVertex> scenery;  // solid obstacle props (3 verts/tri)
  std::vector<mapfmt::DecorationVertex> rideable; // TSL3: rideable bridges/ramps/decks
  std::vector<mapfmt::DecorationVertex> visual;   // TSL3: pass-through visual markers
  std::vector<RideableTri> rideableTris;          // up-facing rideable deck triangles
  std::vector<CoverBox> coverBoxes;               // overhead roof triangles (covered bridges/tunnels)
  std::vector<mapfmt::RouteStop> route;           // TSL2/TSL3: cairns then finish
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
 *
 * Two tags are live. TSL1 is the original layout: a fixed vertical field and a
 * fixed decoration scale, with the route walked out of the ground at load.
 * TSL2 adds a per-map vertical origin and step - so a park with 344 m of relief
 * is not clipped to TSL1's +/-128 m - the decoration scale the scenery was
 * quantised with, and the route the map author plotted.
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

  const bool thirdFormat =
      std::memcmp(bytes.data(), mapfmt::kMagic3, sizeof(mapfmt::kMagic3)) == 0;
  const bool secondFormat =
      thirdFormat || std::memcmp(bytes.data(), mapfmt::kMagic2, sizeof(mapfmt::kMagic2)) == 0;
  if (!secondFormat && std::memcmp(bytes.data(), mapfmt::kMagic, sizeof(mapfmt::kMagic)) != 0) {
    return out;
  }
  const size_t headerSize = thirdFormat    ? sizeof(mapfmt::Header3)
                            : secondFormat ? sizeof(mapfmt::Header2)
                                           : sizeof(mapfmt::Header);
  if (bytes.size() < headerSize) return out;

  const unsigned char* p = bytes.data() + 4;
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

  // TSL2/TSL3 extra fields: vertical field, decoration scale, route stops, and
  // (TSL3) separate rideable-structure and pass-through visual prop buckets.
  float heightOrigin = 0.0f;
  float heightStep = 1.0f / mapfmt::kHeightScale;
  uint32_t routeStops = 0;
  uint32_t rideableVertices = 0;
  uint32_t visualVertices = 0;
  if (secondFormat) {
    heightOrigin = readF32(p); p += 4;
    heightStep = readF32(p); p += 4;
    out.decorationScale = readF32(p); p += 4;
    routeStops = readU32(p); p += 4;
  }
  if (thirdFormat) {
    rideableVertices = readU32(p); p += 4;
    visualVertices = readU32(p); p += 4;
  }

  if (out.gridX < 2 || out.gridZ < 2 || out.stepX <= 0.0f || out.stepZ <= 0.0f) {
    return out;
  }
  if (heightStep <= 0.0f || out.decorationScale <= 0.0f) return out;

  const size_t cells = static_cast<size_t>(out.gridX) * static_cast<size_t>(out.gridZ);
  const size_t needed =
      headerSize + cells * 2 + cells * 3 +
      static_cast<size_t>(routeStops) * sizeof(mapfmt::RouteStop) +
      (static_cast<size_t>(sceneryVertices) + static_cast<size_t>(rideableVertices) +
       static_cast<size_t>(visualVertices)) *
          sizeof(mapfmt::DecorationVertex);
  if (bytes.size() < needed) return out;

  out.heights.resize(cells);
  out.colors.resize(cells * 3);
  out.minHeight = 1e30f;
  out.maxHeight = -1e30f;
  for (size_t i = 0; i < cells; ++i) {
    const float h = heightOrigin + static_cast<float>(readI16(p + i * 2)) * heightStep;
    out.heights[i] = h;
    if (h < out.minHeight) out.minHeight = h;
    if (h > out.maxHeight) out.maxHeight = h;
  }
  p += cells * 2;

  std::memcpy(out.colors.data(), p, cells * 3);
  p += cells * 3;

  out.route.resize(routeStops);
  if (routeStops > 0) {
    std::memcpy(out.route.data(), p,
                static_cast<size_t>(routeStops) * sizeof(mapfmt::RouteStop));
    p += static_cast<size_t>(routeStops) * sizeof(mapfmt::RouteStop);
  }

  out.scenery.resize(sceneryVertices);
  if (sceneryVertices > 0) {
    std::memcpy(out.scenery.data(), p,
                static_cast<size_t>(sceneryVertices) * sizeof(mapfmt::DecorationVertex));
    p += static_cast<size_t>(sceneryVertices) * sizeof(mapfmt::DecorationVertex);
  }

  out.rideable.resize(rideableVertices);
  if (rideableVertices > 0) {
    std::memcpy(out.rideable.data(), p,
                static_cast<size_t>(rideableVertices) * sizeof(mapfmt::DecorationVertex));
    p += static_cast<size_t>(rideableVertices) * sizeof(mapfmt::DecorationVertex);
  }

  out.visual.resize(visualVertices);
  if (visualVertices > 0) {
    std::memcpy(out.visual.data(), p,
                static_cast<size_t>(visualVertices) * sizeof(mapfmt::DecorationVertex));
  }

  // Extract up-facing triangles from rideable structures so terrain::height(),
  // normal() and raycast() probe exact deck planes without reshaping the hill.
  if (!out.rideable.empty()) {
    const float invScale = 1.0f / out.decorationScale;
    out.rideableTris.reserve(out.rideable.size() / 6);
    for (size_t t = 0; t + 2 < out.rideable.size(); t += 3) {
      const auto decodePos = [&](const mapfmt::DecorationVertex& v) {
        return glm::vec3(static_cast<float>(v.x) * invScale,
                         static_cast<float>(v.y) * invScale,
                         static_cast<float>(v.z) * invScale);
      };
      const glm::vec3 a = decodePos(out.rideable[t + 0]);
      const glm::vec3 b = decodePos(out.rideable[t + 1]);
      const glm::vec3 c = decodePos(out.rideable[t + 2]);
      const glm::vec3 rawN = glm::cross(b - a, c - a);
      const float len = glm::length(rawN);
      if (len < 1e-6f) continue;
      const glm::vec3 n = rawN / len;
      if (n.y <= 0.35f) continue;  // skip sides and undersides
      const float area = (b.x - a.x) * (c.z - a.z) - (c.x - a.x) * (b.z - a.z);
      if (std::abs(area) < 1e-5f) continue;

      RideableTri tri;
      tri.a = a;
      tri.b = b;
      tri.c = c;
      tri.normal = n;
      tri.minX = std::min(a.x, std::min(b.x, c.x)) - 0.02f;
      tri.maxX = std::max(a.x, std::max(b.x, c.x)) + 0.02f;
      tri.minZ = std::min(a.z, std::min(b.z, c.z)) - 0.02f;
      tri.maxZ = std::max(a.z, std::max(b.z, c.z)) + 0.02f;
      tri.invArea = 1.0f / area;
      out.rideableTris.push_back(tri);
    }
  }

  // Index overhead non-foliage roof triangles in scenery (covered timber
  // bridges, chalet overhangs, finish arches) so underWoodenCover() is instant.
  if (!out.scenery.empty()) {
    const float invScale = 1.0f / out.decorationScale;
    const auto gridFloor = [&](float wx, float wz) {
      const float fx =
          math::clamp((wx - out.originX) / out.stepX, 0.0f, static_cast<float>(out.gridX - 1));
      const float fz =
          math::clamp((wz - out.originZ) / out.stepZ, 0.0f, static_cast<float>(out.gridZ - 1));
      const size_t row =
          static_cast<size_t>(static_cast<int>(fz)) * static_cast<size_t>(out.gridX);
      return out.heights[row + static_cast<size_t>(static_cast<int>(fx))];
    };

    for (size_t t = 0; t + 2 < out.scenery.size(); t += 3) {
      const mapfmt::DecorationVertex& va = out.scenery[t + 0];
      const mapfmt::DecorationVertex& vb = out.scenery[t + 1];
      const mapfmt::DecorationVertex& vc = out.scenery[t + 2];
      // Skip green pine foliage so tree canopies never count as wooden tunnels.
      if (va.g > va.r + 10 && va.g > va.b + 10) continue;

      const glm::vec3 a(va.x * invScale, va.y * invScale, va.z * invScale);
      const glm::vec3 b(vb.x * invScale, vb.y * invScale, vb.z * invScale);
      const glm::vec3 c(vc.x * invScale, vc.y * invScale, vc.z * invScale);
      const glm::vec3 rawN = glm::cross(b - a, c - a);
      const float len = glm::length(rawN);
      if (len < 1e-5f) continue;
      // Roof/ceiling planks have a substantial vertical normal component (|ny| > 0.35)
      // and span horizontally rather than standing as thin vertical posts.
      if (std::abs(rawN.y / len) < 0.35f) continue;
      const float spanX = std::max({a.x, b.x, c.x}) - std::min({a.x, b.x, c.x});
      const float spanZ = std::max({a.z, b.z, c.z}) - std::min({a.z, b.z, c.z});
      if (spanX < 0.6f && spanZ < 0.6f) continue;

      const float cx = (a.x + b.x + c.x) * (1.0f / 3.0f);
      const float cy = (a.y + b.y + c.y) * (1.0f / 3.0f);
      const float cz = (a.z + b.z + c.z) * (1.0f / 3.0f);
      float floorY = gridFloor(cx, cz);
      for (const RideableTri& rt : out.rideableTris) {
        if (cx >= rt.minX && cx <= rt.maxX && cz >= rt.minZ && cz <= rt.maxZ) {
          floorY = std::max(floorY, (rt.a.y + rt.b.y + rt.c.y) * (1.0f / 3.0f));
        }
      }
      const float clearance = cy - floorY;
      if (clearance >= 2.2f && clearance <= 9.5f) {
        CoverBox box;
        box.minX = std::min({a.x, b.x, c.x}) - 0.5f;
        box.maxX = std::max({a.x, b.x, c.x}) + 0.5f;
        box.minZ = std::min({a.z, b.z, c.z}) - 0.5f;
        box.maxZ = std::max({a.z, b.z, c.z}) + 0.5f;
        box.roofY = cy;
        out.coverBoxes.push_back(box);
      }
    }
  }

  out.loaded = true;
  return out;
}

/** The parks, decoded on first use and then kept for the rest of the run. */
BakedMap& baked(MapId id) {
  static BakedMap slopestyle;
  static BakedMap downhill;
  static BakedMap alpine;
  BakedMap* map = &slopestyle;
  if (id == MapId::kDownhill) {
    map = &downhill;
  } else if (id == MapId::kAlpine) {
    map = &alpine;
  }
  if (!map->attempted) {
    const mapblob::Blob blob = id == MapId::kDownhill ? mapblob::downhill()
                              : id == MapId::kAlpine ? mapblob::alpine()
                                                     : mapblob::slopestyle();
    BakedMap decoded = decodeBaked(blob);
    decoded.attempted = true;
    *map = std::move(decoded);
  }
  return *map;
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

/**
 * Probes the map's rideable structure decks (bridges, ramps, platforms) at
 * (x, z). When multiple triangles overlap in XZ, the highest one wins so each
 * XZ cell has strictly one rideable surface.
 */
bool sampleRideable(const BakedMap& map, float x, float z, float& outY, glm::vec3& outNormal) {
  if (map.rideableTris.empty()) return false;
  bool hit = false;
  for (const RideableTri& t : map.rideableTris) {
    if (x < t.minX || x > t.maxX || z < t.minZ || z > t.maxZ) continue;
    const float wA = ((t.b.x - x) * (t.c.z - z) - (t.c.x - x) * (t.b.z - z)) * t.invArea;
    const float wB = ((t.c.x - x) * (t.a.z - z) - (t.a.x - x) * (t.c.z - z)) * t.invArea;
    const float wC = 1.0f - wA - wB;
    constexpr float kSlack = 1e-3f;
    if (wA < -kSlack || wB < -kSlack || wC < -kSlack) continue;
    const float y = wA * t.a.y + wB * t.b.y + wC * t.c.y;
    if (!hit || y > outY) {
      hit = true;
      outY = y;
      outNormal = t.normal;
    }
  }
  return hit;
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
    const int izm = iz > 0 ? iz - 1 : iz;
    const int izp = iz + 1 < nz ? iz + 1 : iz;
    for (int ix = 0; ix < nx; ++ix) {
      const int ixm = ix > 0 ? ix - 1 : ix;
      const int ixp = ix + 1 < nx ? ix + 1 : ix;
      const size_t i = static_cast<size_t>(iz) * static_cast<size_t>(nx) +
                       static_cast<size_t>(ix);

      // Smooth normal from the height grid (central differences), so the
      // hillside reads as one surface instead of a field of facets.
      const float dhx =
          (map.heights[static_cast<size_t>(iz) * nx + ixp] -
           map.heights[static_cast<size_t>(iz) * nx + ixm]) /
          (static_cast<float>(ixp - ixm) * map.stepX);
      const float dhz =
          (map.heights[static_cast<size_t>(izp) * nx + ix] -
           map.heights[static_cast<size_t>(izm) * nx + ix]) /
          (static_cast<float>(izp - izm) * map.stepZ);
      const glm::vec3 n = glm::normalize(glm::vec3(-dhx, 1.0f, -dhz));

      out.vertices[i] = {glm::vec3(map.originX + map.stepX * static_cast<float>(ix),
                                   map.heights[i],
                                   map.originZ + map.stepZ * static_cast<float>(iz)),
                         n,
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

/** Appends a flat-shaded triangle soup bucket into `out`. */
void appendSoup(const std::vector<mapfmt::DecorationVertex>& soup, float scale, MeshData& out) {
  const size_t base = out.vertices.size();
  const size_t count = soup.size();
  out.vertices.resize(base + count);
  out.indices.reserve(out.indices.size() + count);
  for (size_t i = 0; i < count; ++i) {
    const mapfmt::DecorationVertex& v = soup[i];
    out.vertices[base + i] = {glm::vec3(static_cast<float>(v.x) * scale,
                                        static_cast<float>(v.y) * scale,
                                        static_cast<float>(v.z) * scale),
                              glm::vec3(0.0f, 1.0f, 0.0f),
                              linearColor(&v.r)};
    out.indices.push_back(static_cast<uint32_t>(base + i));
  }

  for (size_t t = 0; t + 2 < count; t += 3) {
    const glm::vec3& a = out.vertices[base + t].position;
    const glm::vec3& b = out.vertices[base + t + 1].position;
    const glm::vec3& c = out.vertices[base + t + 2].position;
    glm::vec3 n = glm::cross(b - a, c - a);
    const float len = glm::length(n);
    n = len > 1e-9f ? n / len : glm::vec3(0.0f, 1.0f, 0.0f);
    out.vertices[base + t].normal = n;
    out.vertices[base + t + 1].normal = n;
    out.vertices[base + t + 2].normal = n;
  }
}

void buildBakedDecoration(const BakedMap& map, MeshData& out) {
  out.clear();
  if (!map.loaded) return;
  const float scale = 1.0f / map.decorationScale;
  const size_t total = map.scenery.size() + map.rideable.size() + map.visual.size();
  out.vertices.reserve(total);
  out.indices.reserve(total);
  appendSoup(map.scenery, scale, out);
  appendSoup(map.rideable, scale, out);
  appendSoup(map.visual, scale, out);
}

void buildBakedObstacles(const BakedMap& map, MeshData& out) {
  out.clear();
  if (!map.loaded) return;
  appendSoup(map.scenery, 1.0f / map.decorationScale, out);
}

void buildBakedRideable(const BakedMap& map, MeshData& out) {
  out.clear();
  if (!map.loaded) return;
  appendSoup(map.rideable, 1.0f / map.decorationScale, out);
}

// ---------------------------------------------------------------------------
// R1: the derived track. A walk down the fall line from the spawn, steered by
// the gradient, gives the shape of the descent; the cairns and the finish are
// just stations along it. There is nothing authored to keep in step with the
// maps - upload a new track and the markers move with it.
// ---------------------------------------------------------------------------

/** Is (x, z) safely inside the current map, this far in from the edge? */
bool insideMapBounds(float x, float z, float margin) {
  if (g_map == MapId::kHill) {
    return std::abs(x) <= park::kWidth * 0.5f - margin &&
           std::abs(z) <= park::kLength * 0.5f - margin;
  }
  const BakedMap& map = baked(g_map);
  if (!map.loaded) return false;
  return x >= map.originX + margin &&
         x <= map.originX + static_cast<float>(map.gridX - 1) * map.stepX - margin &&
         z >= map.originZ + margin &&
         z <= map.originZ + static_cast<float>(map.gridZ - 1) * map.stepZ - margin;
}

TrackRoute deriveTrack() {
  TrackRoute route;

  // March down the fall line. The heading eases onto the steepest descent, so
  // the path follows the shape of the hill instead of a straight line drawn
  // across it. It stops at the edge of the map, or when the ground goes flat -
  // which is the run-out, and therefore the bottom.
  const glm::vec3 spawn = spawnPoint();
  const float startYaw = spawnYaw();
  glm::vec3 heading(std::sin(startYaw), 0.0f, std::cos(startYaw));
  if (glm::dot(heading, heading) < 1e-6f) heading = glm::vec3(0.0f, 0.0f, 1.0f);
  heading = glm::normalize(heading);

  std::vector<glm::vec3> path;
  path.push_back(spawn);
  glm::vec3 p = spawn;
  float travelled = 0.0f;
  int flatSteps = 0;
  while (travelled < track::kMaxLength && path.size() < 4096) {
    const glm::vec3 n = normal(p.x, p.z);
    // normal() is (-dh/dx, 1, -dh/dz), so its *horizontal* part already points
    // the way the ground falls: the steepest descent is (n.x, 0, n.z), not its
    // negation. (A ramp that drops toward +z has a normal that leans +z.)
    glm::vec3 downhill(n.x, 0.0f, n.z);
    const float steepness = glm::length(downhill);
    if (steepness < 0.02f) {
      if (++flatSteps > 12) break;  // the ground has levelled out: this is the end
    } else {
      flatSteps = 0;
      heading = glm::normalize(glm::mix(heading, downhill / steepness, track::kWalkBlend));
    }

    const glm::vec3 next = p + heading * track::kWalkStep;
    if (!insideMapBounds(next.x, next.z, 1.0f)) break;
    p = next;
    travelled += track::kWalkStep;
    path.push_back(p);
  }

  const int points = static_cast<int>(path.size());
  if (points < 4) return route;  // too flat, or too small, to carry a line

  const auto stopAt = [&](int index) {
    int i = index;
    if (i < 0) i = 0;
    if (i > points - 1) i = points - 1;

    const glm::vec3 here = path[static_cast<size_t>(i)];
    const glm::vec3 ahead = path[static_cast<size_t>(i + 1 < points ? i + 1 : i)];
    const glm::vec3 behind = path[static_cast<size_t>(i > 0 ? i - 1 : i)];
    glm::vec3 dir = ahead - behind;
    dir.y = 0.0f;
    if (glm::dot(dir, dir) < 1e-6f) dir = glm::vec3(0.0f, 0.0f, 1.0f);
    dir = glm::normalize(dir);

    TrackStop stop;
    stop.position = glm::vec3(here.x, height(here.x, here.z), here.z);
    stop.yaw = std::atan2(dir.x, dir.z);
    return stop;
  };

  for (int k = 1; k <= track::kCheckpointCount; ++k) {
    const float fraction =
        static_cast<float>(k) / static_cast<float>(track::kCheckpointCount + 1);
    route.checkpoints.push_back(
        stopAt(static_cast<int>(std::lround(fraction * static_cast<float>(points - 1)))));
  }
  route.finish = stopAt(points - 1);
  route.valid = static_cast<int>(route.checkpoints.size()) == track::kCheckpointCount;
  return route;
}

/**
 * The route the map author plotted for the alpine park. It travels inside the
 * .map (TSL2), so the cairns land on the line the trail was cut around instead
 * of on a line re-walked out of the ground. Positions are snapped to the
 * surface so a rider put back on one is exactly on the ground.
 *
 * Returns an invalid route when there is nothing authored - the hillside, the
 * two TSL1 parks - which is the caller's cue to derive the line instead.
 */
TrackRoute authoredTrack() {
  TrackRoute route;
  if (g_map == MapId::kHill) return route;  // generated, never authored

  const BakedMap& map = baked(g_map);
  const size_t count = map.route.size();
  if (count < 2) return route;  // too few stops to carry a line

  route.checkpoints.reserve(count - 1);
  for (size_t i = 0; i + 1 < count; ++i) {
    const mapfmt::RouteStop& stop = map.route[i];
    route.checkpoints.push_back(
        TrackStop{glm::vec3(stop.x, height(stop.x, stop.z), stop.z), stop.yaw});
  }
  const mapfmt::RouteStop& last = map.route[count - 1];
  route.finish = TrackStop{glm::vec3(last.x, height(last.x, last.z), last.z), last.yaw};
  route.valid = !route.checkpoints.empty();
  return route;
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
    case MapId::kAlpine:
      return "ALPINE PARK";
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
  if (g_map != MapId::kHill) {
    const BakedMap& map = baked(g_map);
    float h = sampleBaked(map, x, z);
    float deckY = 0.0f;
    glm::vec3 deckNormal;
    if (sampleRideable(map, x, z, deckY, deckNormal) && deckY > h) h = deckY;
    return h;
  }

  const float t = clamp01((z + park::kLength * 0.5f) / park::kLength);
  const float raw = rawHeight(x, z);

  // Flat staging area at the trailhead, blended in smoothly so there is no seam.
  const float blend = 1.0f - smoothstep(0.0f, 0.09f, t);
  if (blend <= 0.0f) return raw;

  const float stage = rawHeight(x, park::kTrailheadZ + 0.09f * park::kLength);
  return lerp(raw, stage, blend);
}

glm::vec3 normal(float x, float z) {
  if (g_map != MapId::kHill) {
    const BakedMap& map = baked(g_map);
    const float groundY = sampleBaked(map, x, z);
    float deckY = 0.0f;
    glm::vec3 deckNormal;
    if (sampleRideable(map, x, z, deckY, deckNormal) && deckY > groundY) {
      return deckNormal;
    }
    const float e = 1.0f;
    const float dhx = sampleBaked(map, x + e, z) - sampleBaked(map, x - e, z);
    const float dhz = sampleBaked(map, x, z + e) - sampleBaked(map, x, z - e);
    return glm::normalize(glm::vec3(-dhx / (2.0f * e), 1.0f, -dhz / (2.0f * e)));
  }

  const float e = 1.0f;
  const float dhx = height(x + e, z) - height(x - e, z);
  const float dhz = height(x, z + e) - height(x, z - e);
  return glm::normalize(glm::vec3(-dhx / (2.0f * e), 1.0f, -dhz / (2.0f * e)));
}

namespace {

/** Procedural timber tunnel shed pose for maps without an authored covered bridge. */
struct TimberShed {
  bool valid = false;
  glm::vec3 center{0.0f};
  float yaw = 0.0f;
  float halfWidth = 3.9f;
  float halfLength = 3.4f;
  float roofHeight = 3.65f;
};

TimberShed mapTimberShed(MapId id) {
  TimberShed shed;
  if (id == MapId::kDownhill) {
    const TrackRoute& r = trackRoute();
    if (r.valid && !r.checkpoints.empty()) {
      // Place the covered timber trail shed along the run between Cairn 1 and 2.
      const TrackStop& a = r.checkpoints[0];
      const TrackStop& b = r.checkpoints.size() > 1 ? r.checkpoints[1] : r.finish;
      const glm::vec3 mid = (a.position + b.position) * 0.5f;
      shed.valid = true;
      shed.center = glm::vec3(mid.x, height(mid.x, mid.z), mid.z);
      shed.yaw = a.yaw;
    }
  } else if (id == MapId::kSlopestyle) {
    const glm::vec3 sp = spawnPoint();
    const float yaw = spawnYaw();
    const glm::vec3 fwd(std::sin(yaw), 0.0f, std::cos(yaw));
    const glm::vec3 pos = sp + fwd * 18.0f;
    shed.valid = true;
    shed.center = glm::vec3(pos.x, height(pos.x, pos.z), pos.z);
    shed.yaw = yaw;
  }
  return shed;
}

}  // namespace

SurfaceType surfaceAt(float x, float z) {
  if (g_map == MapId::kHill) {
    if (jumpBlend(x, z) > 0.35f) return SurfaceType::kDirt;
    constexpr float eps = 2.0f;
    const float dhx = height(x + eps, z) - height(x - eps, z);
    const float dhz = height(x, z + eps) - height(x, z - eps);
    const float slope = clamp01(std::sqrt(dhx * dhx + dhz * dhz) / (2.0f * eps * 1.6f));
    if (slope > 0.64f) return SurfaceType::kRock;
    if (slope > 0.30f) {
      const float patch = valueNoise(x * 0.06f, z * 0.06f) * 0.5f + 0.5f;
      return patch > 0.62f ? SurfaceType::kGravel : SurfaceType::kDirt;
    }
    return SurfaceType::kGrass;
  }

  const BakedMap& m = baked(g_map);
  if (!m.loaded) return SurfaceType::kDirt;

  // 1. TSL3 rideable timber bridge / ramp / chalet decks are always wood.
  const float groundY = sampleBaked(m, x, z);
  float deckY = 0.0f;
  glm::vec3 deckNormal;
  if (sampleRideable(m, x, z, deckY, deckNormal) && deckY > groundY - 0.05f) {
    return SurfaceType::kWood;
  }

  // 2. Classify off the baked sRGB surface cell and local steepness.
  const int ix = std::clamp(
      static_cast<int>(std::lround((x - m.originX) / m.stepX)), 0, m.gridX - 1);
  const int iz = std::clamp(
      static_cast<int>(std::lround((z - m.originZ) / m.stepZ)), 0, m.gridZ - 1);
  const size_t cell =
      (static_cast<size_t>(iz) * static_cast<size_t>(m.gridX) + static_cast<size_t>(ix)) * 3u;
  const int r = static_cast<int>(m.colors[cell + 0]);
  const int g = static_cast<int>(m.colors[cell + 1]);
  const int b = static_cast<int>(m.colors[cell + 2]);

  // Slopestyle's 3D_Wooden_Wallrides_Kickers_And_Bridges rasterised onto the
  // grid carry warm amber timber sRGB ~(200, 139, 75).
  if (r >= 178 && (r - b) >= 85 && (r - g) >= 32) {
    return SurfaceType::kWood;
  }

  // Green shoulders and meadows.
  if (g > r + 6 && g > b + 10) {
    return SurfaceType::kGrass;
  }

  const glm::vec3 n = normal(x, z);
  // Low-saturation neutral grey limestone/slate cells or steep rock chutes.
  if ((std::abs(r - g) <= 16 && std::abs(g - b) <= 20 && r <= 190) || n.y < 0.73f) {
    return SurfaceType::kRock;
  }

  // Bright sandy / crushed-stone gravel trail beds.
  if (r >= 158 && g >= 138) {
    return SurfaceType::kGravel;
  }

  return SurfaceType::kDirt;
}

bool underWoodenCover(float x, float y, float z) {
  if (g_map != MapId::kHill) {
    const BakedMap& m = baked(g_map);
    for (const CoverBox& box : m.coverBoxes) {
      if (x >= box.minX && x <= box.maxX && z >= box.minZ && z <= box.maxZ &&
          y <= box.roofY + 0.4f && y >= box.roofY - 9.0f) {
        return true;
      }
    }
  }

  const TimberShed shed = mapTimberShed(g_map);
  if (shed.valid) {
    const float dx = x - shed.center.x;
    const float dz = z - shed.center.z;
    const float c = std::cos(-shed.yaw);
    const float s = std::sin(-shed.yaw);
    const float localX = dx * c - dz * s;
    const float localZ = dx * s + dz * c;
    if (std::abs(localX) <= shed.halfWidth && std::abs(localZ) <= shed.halfLength &&
        y <= shed.center.y + shed.roofHeight + 0.5f) {
      return true;
    }
  }
  return false;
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

      // Smooth normal from the same central differences used for the slope, so
      // the hillside is lit as one continuous surface.
      const glm::vec3 n = glm::normalize(
          glm::vec3(-dhx / (2.0f * eps), 1.0f, -dhz / (2.0f * eps)));

      out.vertices[static_cast<size_t>(iz) * nxv + ix] = {
          glm::vec3(x, height(x, z), z), n, c};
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

void buildObstacles(MeshData& out) {
  if (g_map == MapId::kHill) {
    out.clear();
    return;
  }
  buildBakedObstacles(baked(g_map), out);
}

void buildRideable(MeshData& out) {
  if (g_map == MapId::kHill) {
    out.clear();
    return;
  }
  buildBakedRideable(baked(g_map), out);
}

const TrackRoute& trackRoute() {
  static const TrackRoute freeRide{};
  if (g_map == MapId::kSlopestyle) return freeRide;
  static TrackRoute cache[4];
  static bool built[4] = {false, false, false, false};
  const size_t index = static_cast<size_t>(static_cast<int>(g_map));
  if (!built[index]) {
    built[index] = true;  // even a flat map is only asked about once
    const TrackRoute authored = authoredTrack();
    cache[index] = authored.valid ? authored : deriveTrack();
  }
  return cache[index];
}

void buildCheckpointMesh(const TrackRoute& route, MeshData& out) {
  out.clear();
  if (!route.valid) return;

  MeshBuilder builder;
  const glm::vec3 slateDark = math::hexToLinear(0x565a61);
  const glm::vec3 slateLight = math::hexToLinear(0x767b82);
  const glm::vec3 ribbon = math::hexToLinear(0xd8a13a);  // the menus' gold, on the fell

  const auto cairn = [&](const TrackStop& stop) {
    const glm::vec3 forward(std::sin(stop.yaw), 0.0f, std::cos(stop.yaw));
    glm::vec3 side = glm::cross(forward, glm::vec3(0.0f, 1.0f, 0.0f));
    if (glm::dot(side, side) < 1e-6f) side = glm::vec3(1.0f, 0.0f, 0.0f);
    side = glm::normalize(side);

    const glm::vec3 base = stop.position + side * track::kCairnOffset;
    float y = height(base.x, base.z);

    constexpr int kSlabs = 6;
    for (int i = 0; i < kSlabs; ++i) {
      const float t = static_cast<float>(i) / static_cast<float>(kSlabs - 1);
      const float half = 0.52f - 0.24f * t;
      const float thick = 0.13f - 0.03f * t;
      const glm::quat rot =
          glm::angleAxis(0.37f * static_cast<float>(i), glm::vec3(0.0f, 1.0f, 0.0f));
      builder.addBox(glm::vec3(base.x, y + thick, base.z),
                     glm::vec3(half, thick, half * 0.85f), rot,
                     (i % 2 == 0) ? slateDark : slateLight);
      y += 2.0f * thick * 0.94f;
    }

    builder.addBox(glm::vec3(base.x, y + 0.42f, base.z),
                   glm::vec3(0.06f, 0.42f, 0.02f), ribbon);
  };

  // The start gate: two posts and a banner straddling the line at the spawn.
  {
    const glm::vec3 spawn = spawnPoint();
    const float yaw = spawnYaw();
    const glm::vec3 forward(std::sin(yaw), 0.0f, std::cos(yaw));
    glm::vec3 side = glm::cross(forward, glm::vec3(0.0f, 1.0f, 0.0f));
    if (glm::dot(side, side) < 1e-6f) side = glm::vec3(1.0f, 0.0f, 0.0f);
    side = glm::normalize(side);

    const float half = track::kStartGateHalfWidth;
    const float postHeight = track::kStartGateHeight;
    const glm::vec3 postColor = math::hexToLinear(0x3a3f45);
    const glm::quat gateRot = glm::angleAxis(yaw, glm::vec3(0.0f, 1.0f, 0.0f));
    const glm::vec3 left = spawn - side * half;
    const glm::vec3 right = spawn + side * half;
    const float leftY = height(left.x, left.z);
    const float rightY = height(right.x, right.z);

    builder.addBox(glm::vec3(left.x, leftY + postHeight * 0.5f, left.z),
                   glm::vec3(0.13f, postHeight * 0.5f, 0.13f), postColor);
    builder.addBox(glm::vec3(right.x, rightY + postHeight * 0.5f, right.z),
                   glm::vec3(0.13f, postHeight * 0.5f, 0.13f), postColor);

    const glm::vec3 mid = (left + right) * 0.5f;
    builder.addBox(glm::vec3(mid.x, (leftY + rightY) * 0.5f + postHeight - 0.30f, mid.z),
                   glm::vec3(half, 0.22f, 0.06f), gateRot, ribbon);
  }

  for (const TrackStop& stop : route.checkpoints) cairn(stop);
  cairn(route.finish);

  out = builder.take();
}

void buildTunnelMesh(MeshData& out) {
  out.clear();
  const TimberShed shed = mapTimberShed(g_map);
  if (!shed.valid) return;

  MeshBuilder builder;
  const glm::vec3 timberDark = math::hexToLinear(0x5a3e28);
  const glm::vec3 timberPlank = math::hexToLinear(0x8c5f38);

  const glm::vec3 fwd(std::sin(shed.yaw), 0.0f, std::cos(shed.yaw));
  glm::vec3 side = glm::cross(fwd, glm::vec3(0.0f, 1.0f, 0.0f));
  if (glm::dot(side, side) < 1e-6f) side = glm::vec3(1.0f, 0.0f, 0.0f);
  side = glm::normalize(side);
  const glm::quat shedRot = glm::angleAxis(shed.yaw, glm::vec3(0.0f, 1.0f, 0.0f));

  for (int iz = -1; iz <= 1; ++iz) {
    for (int ix = -1; ix <= 1; ix += 2) {
      const glm::vec3 p = shed.center + side * (static_cast<float>(ix) * shed.halfWidth) +
                          fwd * (static_cast<float>(iz) * (shed.halfLength * 0.85f));
      const float py = height(p.x, p.z);
      builder.addBox(glm::vec3(p.x, py + shed.roofHeight * 0.5f, p.z),
                     glm::vec3(0.14f, shed.roofHeight * 0.5f, 0.14f), shedRot, timberDark);
    }
  }
  const float roofBaseY = shed.center.y + shed.roofHeight;
  const glm::quat pitchL = shedRot * glm::angleAxis(0.24f, glm::vec3(0.0f, 0.0f, 1.0f));
  const glm::quat pitchR = shedRot * glm::angleAxis(-0.24f, glm::vec3(0.0f, 0.0f, 1.0f));
  const glm::vec3 roofL = shed.center - side * (shed.halfWidth * 0.52f);
  const glm::vec3 roofR = shed.center + side * (shed.halfWidth * 0.52f);
  builder.addBox(glm::vec3(roofL.x, roofBaseY + 0.25f, roofL.z),
                 glm::vec3(shed.halfWidth * 0.58f, 0.09f, shed.halfLength), pitchL, timberPlank);
  builder.addBox(glm::vec3(roofR.x, roofBaseY + 0.25f, roofR.z),
                 glm::vec3(shed.halfWidth * 0.58f, 0.09f, shed.halfLength), pitchR, timberPlank);
  out = builder.take();
}

}  // namespace trails::terrain
