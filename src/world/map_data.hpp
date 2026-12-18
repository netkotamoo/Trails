#pragma once
// ---------------------------------------------------------------------------
// The baked-map file format, shared by the offline baker (tools/bake_map.cpp)
// and the runtime loader (src/world/terrain.cpp).
//
// An authored OBJ is a 23 MB pile of text. A baked map is the same world in a
// form the game can lift straight into its height field: one height and one
// colour per grid cell for the drivable surface, plus the scenery as a compact
// triangle soup that is drawn but never ridden on. That turns "read and parse
// 460,000 triangles every time the map is loaded" into a single file read.
//
// Two tags are live. TSL1 is the original layout: a fixed +/-128 m vertical
// field (int16 at kHeightScale) and a fixed decoration scale, with the route
// walked out of the ground at runtime. TSL2 is the alpine park's: the vertical
// field is given a per-map origin and step so a range like 12 .. 357 m fits
// without clipping, the decoration scale travels with the file, and the route
// the map author plotted is carried in the file rather than re-derived.
//
// Everything is stored little-endian, which is what every platform this ships
// on uses; there is no endianness swap because there is nothing to port to.
// ---------------------------------------------------------------------------

#include <cstdint>

namespace trails::mapfmt {

/** TSL1 tag: the two original parks. */
inline constexpr char kMagic[4] = {'T', 'S', 'L', '1'};

/** TSL2 tag: origin/step vertical field, per-file decoration scale, route. */
inline constexpr char kMagic2[4] = {'T', 'S', 'L', '2'};

/** TSL3 tag: TSL2 plus separate rideable-structure and visual-only prop buckets. */
inline constexpr char kMagic3[4] = {'T', 'S', 'L', '3'};

/**
 * Vertical resolution of a TSL1 surface: int16 units per metre.
 *
 * 256 puts the stored heights on a 3.9 mm grid over a range of +/-128 m, which
 * is far finer than the suspension can feel. TSL2 does not use this constant -
 * each such map carries its own origin and step - but it is still what a TSL1
 * map decodes with.
 */
inline constexpr float kHeightScale = 256.0f;

/** Decoration vertices for a TSL1 map: int16 units per metre, +/-512 m at 1.6 cm. */
inline constexpr float kDecorationScale = 64.0f;

#pragma pack(push, 1)

/** TSL1 header (44 bytes). */
struct Header {
  char magic[4];
  uint32_t gridX;              // cells/vertices across the surface grid
  uint32_t gridZ;              // cells/vertices down the surface grid
  float originX, originZ;      // world position of cell (0, 0)
  float stepX, stepZ;          // metres between cells
  float spawnX, spawnZ;        // trailhead, absolute world metres
  float spawnYaw;              // radians, 0 faces +Z (down the fall line)
  uint32_t decorationVertices; // triangle soup, three vertices per face
};

/**
 * TSL2 header (60 bytes): TSL1's fields plus a per-map vertical origin and
 * step, the decoration scale the scenery was quantised with, and how many
 * route stops follow the header.
 *
 *   height = heightOrigin + stored * heightStep
 *
 * With the origin at the middle of the map's relief and the step sized to the
 * full int16 span, a 344 m alpine drop lands on a 5 mm grid - finer than the
 * suspension can feel and with no clipping at either end.
 */
struct Header2 {
  char magic[4];
  uint32_t gridX, gridZ;
  float originX, originZ;
  float stepX, stepZ;
  float spawnX, spawnZ, spawnYaw;
  uint32_t decorationVertices;
  float heightOrigin;
  float heightStep;
  float decorationScale;
  uint32_t routeStops;         // RouteStop entries: checkpoints then the finish
};

/**
 * TSL3 header (68 bytes): extends TSL2 with two extra prop vertex buckets so
 * authored bridges, decks and ramps stay visually wood/stone and rideable
 * without deforming the sculpted terrain height field, while pass-through
 * markers (like trail edge ribbons) stay visual-only instead of blocking the
 * bike as obstacles.
 *
 * Payload order after Header3:
 *   heights (int16[cells]), colors (uint8[cells * 3]),
 *   route (RouteStop[routeStops]),
 *   decoration (DecorationVertex[decorationVertices])  — solid obstacle props,
 *   rideable   (DecorationVertex[rideableVertices])    — rideable decks/ramps,
 *   visual     (DecorationVertex[visualVertices])      — visual-only markers.
 */
struct Header3 {
  char magic[4];
  uint32_t gridX, gridZ;
  float originX, originZ;
  float stepX, stepZ;
  float spawnX, spawnZ, spawnYaw;
  uint32_t decorationVertices;
  float heightOrigin;
  float heightStep;
  float decorationScale;
  uint32_t routeStops;
  uint32_t rideableVertices;
  uint32_t visualVertices;
};

struct DecorationVertex {
  int16_t x, y, z;
  uint8_t r, g, b;
};

/** One authored route stop: a spot on the ground and the heading of the line. */
struct RouteStop {
  float x, y, z, yaw;
};

#pragma pack(pop)

static_assert(sizeof(Header) == 44, "baked map header changed size");
static_assert(sizeof(Header2) == 60, "baked map header 2 changed size");
static_assert(sizeof(Header3) == 68, "baked map header 3 changed size");
static_assert(sizeof(DecorationVertex) == 9, "baked decoration vertex changed size");
static_assert(sizeof(RouteStop) == 16, "baked route stop changed size");

}  // namespace trails::mapfmt
