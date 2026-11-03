#include "world/terrain.hpp"

#include <cmath>

#include "core/config.hpp"
#include "core/math_utils.hpp"

namespace trails::terrain {
namespace {

using math::clamp01;
using math::fbm;
using math::lerp;
using math::smoothstep;
using math::valueNoise;

/** The live selection. Everything below reads it; nothing else writes it. */
MapId g_map = MapId::kTimeTrial;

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

/**
 * The playground pad: dead flat, and large enough that no rider on earth will
 * reach the edge - which is what "infinite" means in practice here.
 *
 * A flat surface with one colour would give the eye nothing to judge speed by,
 * so it is laid out as a checker of dirt tones with a little grain on top. The
 * squares are the whole visual cue that the bike is moving.
 */
void buildFlatMesh(MeshData& out) {
  const int n = playground::kGrid;
  const int nv = n + 1;
  const float half = playground::kHalfSize;
  const float step = (half * 2.0f) / static_cast<float>(n);

  const glm::vec3 padA = math::hexToLinear(0x6d6152);
  const glm::vec3 padB = math::hexToLinear(0x7d7059);

  out.clear();
  out.vertices.resize(static_cast<size_t>(nv) * static_cast<size_t>(nv));
  out.indices.reserve(static_cast<size_t>(n) * static_cast<size_t>(n) * 6);

  for (int iz = 0; iz < nv; ++iz) {
    const float z = -half + step * static_cast<float>(iz);
    for (int ix = 0; ix < nv; ++ix) {
      const float x = -half + step * static_cast<float>(ix);
      const float grain = valueNoise(x * 0.013f, z * 0.013f) * 0.5f + 0.5f;
      glm::vec3 c = (((ix + iz) & 1) == 0) ? padA : padB;
      c *= 0.90f + 0.14f * grain;
      out.vertices[static_cast<size_t>(iz) * nv + ix] = {glm::vec3(x, 0.0f, z), c};
    }
  }

  // Counter-clockwise seen from above so the faces point up, exactly as the
  // hillside mesh is wound.
  for (int iz = 0; iz < n; ++iz) {
    for (int ix = 0; ix < n; ++ix) {
      const uint32_t a = static_cast<uint32_t>(iz) * nv + ix;
      const uint32_t b = static_cast<uint32_t>(iz) * nv + ix + 1;
      const uint32_t c = static_cast<uint32_t>(iz + 1) * nv + ix + 1;
      const uint32_t d = static_cast<uint32_t>(iz + 1) * nv + ix;

      out.indices.push_back(a);
      out.indices.push_back(d);
      out.indices.push_back(c);
      out.indices.push_back(a);
      out.indices.push_back(c);
      out.indices.push_back(b);
    }
  }
}

}  // namespace

void setMap(MapId id) { g_map = id; }

MapId map() { return g_map; }

const char* mapName(MapId id) {
  return id == MapId::kPlayground ? "PLAYGROUND" : "TIME TRIAL";
}

float height(float x, float z) {
  if (g_map == MapId::kPlayground) return 0.0f;  // the pad has no shape at all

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
  if (g_map == MapId::kPlayground) {
    buildFlatMesh(out);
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

}  // namespace trails::terrain
