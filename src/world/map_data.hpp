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
// Everything is stored little-endian, which is what every platform this ships
// on uses; there is no endianness swap because there is nothing to port to.
// ---------------------------------------------------------------------------

#include <cstdint>

namespace trails::mapfmt {

/** File tag. Bump the last digit whenever the layout below changes. */
inline constexpr char kMagic[4] = {'T', 'S', 'L', '1'};

/**
 * Vertical resolution of the baked surface: int16 units per metre.
 *
 * 256 puts the stored heights on a 3.9 mm grid over a range of +/-128 m, which
 * is far finer than the suspension can feel. It matters that it is fine: the
 * wheel rays read whatever `height()` returns, so coarse quantisation would be
 * a short-wavelength ripple laid over the whole hill, and a ripple is exactly
 * what launches a wheel at speed.
 */
inline constexpr float kHeightScale = 256.0f;

/** Decoration vertices: int16 units per metre, so +/-512 m at 1.6 cm. */
inline constexpr float kDecorationScale = 64.0f;

#pragma pack(push, 1)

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

struct DecorationVertex {
  int16_t x, y, z;
  uint8_t r, g, b;
};

#pragma pack(pop)

static_assert(sizeof(Header) == 44, "baked map header changed size");
static_assert(sizeof(DecorationVertex) == 9, "baked decoration vertex changed size");

}  // namespace trails::mapfmt
