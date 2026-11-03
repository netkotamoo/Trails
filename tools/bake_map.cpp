// ---------------------------------------------------------------------------
// bake_map: turns an authored OBJ into the compact map the game reads.
//
// This is an offline tool. It is built as a library rather than an .exe for the
// same reason the self-test is (see CMakeLists.txt): Smart App Control on the
// dev machine refuses to launch a freshly built, unsigned executable, but will
// happily load a library. A signed PowerShell host drives it.
//
// What it does, in order:
//   * reads the OBJ - positions and per-vertex colour, both of which the
//     authored files carry on every object;
//   * finds the drivable surface, which in both of these tracks is a plain
//     regular grid, and lifts it into a height field one-for-one;
//   * rasterises any *other* drivable geometry (the slopestyle park's wooden
//     ramps, kickers and bridges) down onto that same grid, highest surface
//     winning, so those features become genuinely rideable;
//   * writes everything else - trees, boulders, fences, marker posts - out as a
//     compact triangle soup that is drawn but never ridden on;
//   * works out where the rider starts, and which way downhill is.
//
// It is deliberately one-way and offline: the game never parses an OBJ.
// ---------------------------------------------------------------------------

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "world/map_data.hpp"

namespace {

using trails::mapfmt::DecorationVertex;
using trails::mapfmt::Header;
using trails::mapfmt::kDecorationScale;
using trails::mapfmt::kHeightScale;
using trails::mapfmt::kMagic;

struct Vec3 {
  float x = 0.0f;
  float y = 0.0f;
  float z = 0.0f;
};

struct Object {
  std::string name;
  std::vector<uint32_t> faces;  // three 0-based vertex indices per face
  bool drivable = false;
};

/** Reads a float, returning false at the end of the line. */
bool nextFloat(char*& s, float& out) {
  while (*s == ' ' || *s == '\t') ++s;
  if (*s == '\0' || *s == '\r' || *s == '\n') return false;
  char* end = nullptr;
  out = std::strtof(s, &end);
  if (end == s) return false;
  s = end;
  return true;
}

bool nextInt(char*& s, int& out) {
  while (*s == ' ' || *s == '\t') ++s;
  if (*s == '\0' || *s == '\r' || *s == '\n') return false;
  char* end = nullptr;
  const long value = std::strtol(s, &end, 10);
  if (end == s) return false;
  s = end;
  out = static_cast<int>(value);
  return true;
}

/** An object is ridable if its name says it is ground rather than scenery. */
bool isDrivable(const std::string& name) {
  return name.find("Surface") != std::string::npos ||
         name.find("Wooden") != std::string::npos;
}

std::vector<char> readWholeFile(const char* path) {
  std::vector<char> buffer;
  std::FILE* file = std::fopen(path, "rb");
  if (file == nullptr) return buffer;
  std::fseek(file, 0, SEEK_END);
  const long size = std::ftell(file);
  std::fseek(file, 0, SEEK_SET);
  if (size <= 0) {
    std::fclose(file);
    return buffer;
  }
  buffer.resize(static_cast<size_t>(size) + 1);
  const size_t read = std::fread(buffer.data(), 1, static_cast<size_t>(size), file);
  buffer[read] = '\0';
  std::fclose(file);
  return buffer;
}

int16_t quantise(float value, float scale) {
  const float scaled = std::round(value * scale);
  if (scaled > 32767.0f) return 32767;
  if (scaled < -32768.0f) return -32768;
  return static_cast<int16_t>(scaled);
}

uint8_t toByte(float value) {
  const float scaled = std::round(value * 255.0f);
  if (scaled < 0.0f) return 0;
  if (scaled > 255.0f) return 255;
  return static_cast<uint8_t>(scaled);
}

// The report goes to its own stream, never by redirecting stdout. This library
// is loaded into PowerShell, and freopen() rewires that whole process: the
// host's own later output then lands in the log too, which is a feedback loop -
// it once wrote a 374 MB file before anyone noticed.
std::FILE* gReport = nullptr;

}  // namespace

extern "C" __declspec(dllexport) int trails_bake(const char* objPath, const char* outPath,
                                                 const char* logPath) {
  if (logPath == nullptr) {
    gReport = stdout;
  } else {
    gReport = std::fopen(logPath, "w");
    if (gReport == nullptr) return -1;
    // Unbuffered, so a report from a run that bails out early still reaches the
    // file: the library stays resident in the host and never flushes for us.
    std::setvbuf(gReport, nullptr, _IONBF, 0);
  }

  std::fprintf(gReport, "bake_map: %s -> %s\n", objPath, outPath);

  std::vector<char> file = readWholeFile(objPath);
  if (file.empty()) {
    std::fprintf(gReport, "FAILED: could not read the OBJ\n");
    return 1;
  }

  // --- Parse ---------------------------------------------------------------
  std::vector<Vec3> positions;
  std::vector<float> colors;  // rgb, three per vertex
  std::vector<Object> objects;
  positions.reserve(400000);
  colors.reserve(1200000);

  {
    char* cursor = file.data();
    char* const end = file.data() + file.size();
    while (cursor < end) {
      char* lineEnd = static_cast<char*>(std::memchr(cursor, '\n', static_cast<size_t>(end - cursor)));
      if (lineEnd == nullptr) lineEnd = end;
      const char saved = *lineEnd;
      *lineEnd = '\0';

      if (cursor[0] == 'v' && cursor[1] == ' ') {
        char* s = cursor + 1;
        Vec3 p;
        float r = 0.8f, g = 0.8f, b = 0.8f;
        if (nextFloat(s, p.x) && nextFloat(s, p.y) && nextFloat(s, p.z)) {
          if (nextFloat(s, r) && nextFloat(s, g) && nextFloat(s, b)) {
            // authored per-vertex colour, 0..1 - used as-is
          }
          positions.push_back(p);
          colors.push_back(r);
          colors.push_back(g);
          colors.push_back(b);
        }
      } else if ((cursor[0] == 'o' || cursor[0] == 'g') && cursor[1] == ' ') {
        char* s = cursor + 2;
        while (*s == ' ' || *s == '\t') ++s;
        std::string name(s);
        while (!name.empty() && (name.back() == '\r' || name.back() == ' ' ||
                                 name.back() == '\t')) {
          name.pop_back();
        }
        Object object;
        object.name = name;
        object.drivable = isDrivable(name);
        objects.push_back(std::move(object));
      } else if (cursor[0] == 'f' && cursor[1] == ' ') {
        char* s = cursor + 1;
        int index[4] = {0, 0, 0, 0};
        int count = 0;
        while (count < 4 && nextInt(s, index[count])) ++count;
        if (count >= 3) {
          if (objects.empty()) objects.push_back(Object{});
          Object& object = objects.back();
          for (int i = 0; i < 3; ++i) {
            const int v = index[i] - 1;  // OBJ is 1-based
            if (v >= 0 && static_cast<size_t>(v) < positions.size()) {
              object.faces.push_back(static_cast<uint32_t>(v));
            }
          }
        }
      }

      *lineEnd = saved;
      cursor = lineEnd + 1;
    }

    size_t faceCount = 0;
    for (const Object& object : objects) {
      faceCount += object.faces.size() / 3;
      std::fprintf(gReport, "  object %-44s %8zu triangles  %s\n", object.name.c_str(),
                  object.faces.size() / 3, object.drivable ? "DRIVABLE" : "scenery");
    }
    std::fprintf(gReport, "  %zu vertices, %zu faces\n", positions.size(), faceCount);
  }

  // --- The drivable surface, as a grid -------------------------------------
  // Both authored tracks model their ground as one regular grid, so instead of
  // resampling we recover that grid exactly: collect the distinct x and z the
  // surface uses, and if they multiply out to the vertex count, the mapping
  // from vertex to cell is exact and loses nothing at all.
  const Object* surface = nullptr;
  for (const Object& object : objects) {
    if (object.drivable && (surface == nullptr || object.faces.size() > surface->faces.size())) {
      surface = &object;
    }
  }
  if (surface == nullptr) {
    std::fprintf(gReport, "FAILED: no drivable surface found\n");
    return 1;
  }

  std::vector<uint32_t> surfaceVertices = surface->faces;
  std::sort(surfaceVertices.begin(), surfaceVertices.end());
  surfaceVertices.erase(std::unique(surfaceVertices.begin(), surfaceVertices.end()),
                        surfaceVertices.end());

  std::vector<float> axisX;
  std::vector<float> axisZ;
  axisX.reserve(surfaceVertices.size());
  axisZ.reserve(surfaceVertices.size());
  for (const uint32_t v : surfaceVertices) {
    axisX.push_back(positions[v].x);
    axisZ.push_back(positions[v].z);
  }
  const auto byValue = [](float a, float b) { return a < b; };
  std::sort(axisX.begin(), axisX.end(), byValue);
  std::sort(axisZ.begin(), axisZ.end(), byValue);
  const auto nearlyEqual = [](float a, float b) { return std::abs(a - b) < 1e-3f; };
  axisX.erase(std::unique(axisX.begin(), axisX.end(), nearlyEqual), axisX.end());
  axisZ.erase(std::unique(axisZ.begin(), axisZ.end(), nearlyEqual), axisZ.end());

  const int gridX = static_cast<int>(axisX.size());
  const int gridZ = static_cast<int>(axisZ.size());
  const size_t cells = static_cast<size_t>(gridX) * static_cast<size_t>(gridZ);
  std::fprintf(gReport, "  surface grid: %d x %d\n", gridX, gridZ);
  if (cells != surfaceVertices.size()) {
    std::fprintf(gReport, "FAILED: the surface is not a regular grid (%zu vertices for %zu cells)\n",
                surfaceVertices.size(), cells);
    return 1;
  }

  const float originX = axisX.front();
  const float originZ = axisZ.front();
  const float stepX = gridX > 1 ? (axisX.back() - axisX.front()) / (gridX - 1) : 1.0f;
  const float stepZ = gridZ > 1 ? (axisZ.back() - axisZ.front()) / (gridZ - 1) : 1.0f;
  std::fprintf(gReport, "  origin (%.3f, %.3f), step (%.4f, %.4f) m\n", originX, originZ, stepX, stepZ);

  const auto cellOfX = [&](float x) {
    const int ix = static_cast<int>(std::lround((x - originX) / stepX));
    return std::min(std::max(ix, 0), gridX - 1);
  };
  const auto cellOfZ = [&](float z) {
    const int iz = static_cast<int>(std::lround((z - originZ) / stepZ));
    return std::min(std::max(iz, 0), gridZ - 1);
  };

  std::vector<float> heights(cells, -1.0e9f);  // -1e9 marks "no surface here yet"
  std::vector<uint8_t> cellColor(cells * 3, 0);

  for (const uint32_t v : surfaceVertices) {
    const size_t cell = static_cast<size_t>(cellOfZ(positions[v].z)) * gridX +
                        static_cast<size_t>(cellOfX(positions[v].x));
    heights[cell] = positions[v].y;
    cellColor[cell * 3 + 0] = toByte(colors[v * 3 + 0]);
    cellColor[cell * 3 + 1] = toByte(colors[v * 3 + 1]);
    cellColor[cell * 3 + 2] = toByte(colors[v * 3 + 2]);
  }

  // The dirt on its own, kept aside for one purpose: choosing where the rider
  // starts. Picking the highest cell of the *finished* field would put the bike
  // on top of a wooden kicker deck, which is not a start line.
  const std::vector<float> dirtHeights = heights;

  // --- Anything else drivable, rasterised on top ---------------------------
  // Wooden ramps and bridges are separate meshes sitting above the dirt. They
  // are flattened onto the same grid with "the highest surface wins", which is
  // what makes a kicker or a bridge deck something the wheels can actually
  // ride: the wheel ray reads this one field, so whatever is highest here is
  // what the bike is on.
  int rasterised = 0;
  for (const Object& object : objects) {
    if (!object.drivable || &object == surface) continue;
    for (size_t i = 0; i + 2 < object.faces.size(); i += 3) {
      const Vec3& a = positions[object.faces[i + 0]];
      const Vec3& b = positions[object.faces[i + 1]];
      const Vec3& c = positions[object.faces[i + 2]];
      const float colorA[3] = {colors[object.faces[i + 0] * 3 + 0],
                               colors[object.faces[i + 0] * 3 + 1],
                               colors[object.faces[i + 0] * 3 + 2]};
      const float colorB[3] = {colors[object.faces[i + 1] * 3 + 0],
                               colors[object.faces[i + 1] * 3 + 1],
                               colors[object.faces[i + 1] * 3 + 2]};
      const float colorC[3] = {colors[object.faces[i + 2] * 3 + 0],
                               colors[object.faces[i + 2] * 3 + 1],
                               colors[object.faces[i + 2] * 3 + 2]};

      // The triangle's footprint, seen from directly above.
      const float area =
          (b.x - a.x) * (c.z - a.z) - (c.x - a.x) * (b.z - a.z);
      if (std::abs(area) < 1e-6f) continue;  // a vertical face casts no shadow

      const int ix0 = cellOfX(std::min({a.x, b.x, c.x}));
      const int ix1 = cellOfX(std::max({a.x, b.x, c.x}));
      const int iz0 = cellOfZ(std::min({a.z, b.z, c.z}));
      const int iz1 = cellOfZ(std::max({a.z, b.z, c.z}));

      for (int iz = iz0; iz <= iz1; ++iz) {
        for (int ix = ix0; ix <= ix1; ++ix) {
          const float px = originX + stepX * static_cast<float>(ix);
          const float pz = originZ + stepZ * static_cast<float>(iz);

          float wA = ((b.x - px) * (c.z - pz) - (c.x - px) * (b.z - pz)) / area;
          float wB = ((c.x - px) * (a.z - pz) - (a.x - px) * (c.z - pz)) / area;
          float wC = 1.0f - wA - wB;
          const float slack = 1e-4f;
          if (wA < -slack || wB < -slack || wC < -slack) continue;

          const float y = wA * a.y + wB * b.y + wC * c.y;
          const size_t cell = static_cast<size_t>(iz) * gridX + static_cast<size_t>(ix);
          if (y <= heights[cell]) continue;

          heights[cell] = y;
          for (int channel = 0; channel < 3; ++channel) {
            const float mixed =
                wA * colorA[channel] + wB * colorB[channel] + wC * colorC[channel];
            cellColor[cell * 3 + channel] = toByte(mixed);
          }
          ++rasterised;
        }
      }
    }
  }
  std::fprintf(gReport, "  wooden ramps lifted onto the grid: %d cells\n", rasterised);

  // Any cell the surface did not cover (a sliver along an edge, or a hole a
  // vertical face left behind) takes the nearest cell that was covered. Left
  // alone these would be holes in the world that the wheels fall through.
  {
    std::vector<uint32_t> queue;
    queue.reserve(1024);
    for (size_t i = 0; i < cells; ++i) {
      if (heights[i] > -1.0e8f) queue.push_back(static_cast<uint32_t>(i));
    }
    const size_t seeded = queue.size();
    for (size_t head = 0; head < queue.size(); ++head) {
      const uint32_t cell = queue[head];
      const int ix = static_cast<int>(cell % gridX);
      const int iz = static_cast<int>(cell / gridX);
      const int neighbours[4][2] = {{ix - 1, iz}, {ix + 1, iz}, {ix, iz - 1}, {ix, iz + 1}};
      for (const auto& neighbour : neighbours) {
        if (neighbour[0] < 0 || neighbour[0] >= gridX || neighbour[1] < 0 ||
            neighbour[1] >= gridZ) {
          continue;
        }
        const size_t other =
            static_cast<size_t>(neighbour[1]) * gridX + static_cast<size_t>(neighbour[0]);
        if (heights[other] < -1.0e8f) {
          heights[other] = heights[cell];
          for (int channel = 0; channel < 3; ++channel) {
            cellColor[other * 3 + channel] = cellColor[cell * 3 + channel];
          }
          queue.push_back(static_cast<uint32_t>(other));
        }
      }
    }
    std::fprintf(gReport, "  grid coverage: %zu of %zu cells came from the surface directly\n", seeded,
                cells);
  }

  float minHeight = heights[0];
  float maxHeight = heights[0];
  for (const float h : heights) {
    minHeight = std::min(minHeight, h);
    maxHeight = std::max(maxHeight, h);
  }
  std::fprintf(gReport, "  surface height range: %.3f .. %.3f m\n", minHeight, maxHeight);

  // --- Scenery -------------------------------------------------------------
  std::vector<DecorationVertex> decoration;
  for (const Object& object : objects) {
    if (object.drivable) continue;
    decoration.reserve(decoration.size() + object.faces.size());
    for (const uint32_t v : object.faces) {
      DecorationVertex vertex;
      vertex.x = quantise(positions[v].x, kDecorationScale);
      vertex.y = quantise(positions[v].y, kDecorationScale);
      vertex.z = quantise(positions[v].z, kDecorationScale);
      vertex.r = toByte(colors[v * 3 + 0]);
      vertex.g = toByte(colors[v * 3 + 1]);
      vertex.b = toByte(colors[v * 3 + 2]);
      decoration.push_back(vertex);
    }
  }
  std::fprintf(gReport, "  scenery: %zu vertices (%zu triangles)\n", decoration.size(),
              decoration.size() / 3);

  // --- Where the rider starts ---------------------------------------------
  // A map that names a trailhead tells us where the trailhead is; otherwise the
  // highest dirt on the map is the top of the descent. Either way the facing is
  // worked out from the ground itself: look a long way ahead and a long way
  // behind, and point at whichever end is lower. A short look (a few metres)
  // reads the trailhead's own start mound and can point the wrong way.
  bool haveSpawn = false;
  float spawnX = 0.0f;
  float spawnZ = 0.0f;
  for (const Object& object : objects) {
    if (object.name.find("Trailhead") == std::string::npos) continue;
    double sumX = 0.0;
    double sumZ = 0.0;
    size_t count = 0;
    for (const uint32_t v : object.faces) {
      sumX += positions[v].x;
      sumZ += positions[v].z;
      ++count;
    }
    if (count > 0) {
      spawnX = static_cast<float>(sumX / static_cast<double>(count));
      spawnZ = static_cast<float>(sumZ / static_cast<double>(count));
      haveSpawn = true;
      std::fprintf(gReport, "  trailhead marker boards put the start at (%.2f, %.2f)\n", spawnX,
                   spawnZ);
    }
  }
  if (!haveSpawn) {
    size_t best = 0;
    for (size_t i = 1; i < cells; ++i) {
      if (dirtHeights[i] > dirtHeights[best]) best = i;
    }
    spawnX = originX + stepX * static_cast<float>(best % static_cast<size_t>(gridX));
    spawnZ = originZ + stepZ * static_cast<float>(best / static_cast<size_t>(gridX));
    std::fprintf(gReport, "  no trailhead in the file - starting on the highest dirt\n");
  }

  const auto sampleHeight = [&](float x, float z) {
    const int ix = cellOfX(x);
    const int iz = cellOfZ(z);
    return heights[static_cast<size_t>(iz) * gridX + static_cast<size_t>(ix)];
  };

  // Mean height a long way along the fall line, in the +Z or -Z direction. Only
  // samples that are actually on the map count, so a start near an edge is
  // judged on real ground rather than on clamped border cells.
  const float zLast = originZ + stepZ * static_cast<float>(gridZ - 1);
  const auto fallLineMean = [&](float direction) {
    double sum = 0.0;
    int count = 0;
    for (float d = 16.0f; d <= 128.0f; d += 16.0f) {
      const float z = spawnZ + direction * d;
      if (z < originZ || z > zLast) continue;
      sum += sampleHeight(spawnX, z);
      ++count;
    }
    if (count == 0) return sampleHeight(spawnX, spawnZ);
    return static_cast<float>(sum / static_cast<double>(count));
  };
  const float aheadMean = fallLineMean(1.0f);
  const float behindMean = fallLineMean(-1.0f);
  const float spawnYaw = aheadMean <= behindMean ? 0.0f : 3.14159265f;
  std::fprintf(gReport,
               "  spawn (%.2f, %.2f) at %.2f m, ground ahead %.2f / behind %.2f, yaw %.0f deg\n",
               spawnX, spawnZ, sampleHeight(spawnX, spawnZ), aheadMean, behindMean,
               spawnYaw * 180.0f / 3.14159265f);

  // --- Write ---------------------------------------------------------------
  Header header{};
  std::memcpy(header.magic, kMagic, 4);
  header.gridX = static_cast<uint32_t>(gridX);
  header.gridZ = static_cast<uint32_t>(gridZ);
  header.originX = originX;
  header.originZ = originZ;
  header.stepX = stepX;
  header.stepZ = stepZ;
  header.spawnX = spawnX;
  header.spawnZ = spawnZ;
  header.spawnYaw = spawnYaw;
  header.decorationVertices = static_cast<uint32_t>(decoration.size());

  std::vector<int16_t> quantisedHeights(cells);
  for (size_t i = 0; i < cells; ++i) quantisedHeights[i] = quantise(heights[i], kHeightScale);

  std::FILE* out = std::fopen(outPath, "wb");
  if (out == nullptr) {
    std::fprintf(gReport, "FAILED: could not open %s for writing\n", outPath);
    return 1;
  }
  std::fwrite(&header, sizeof(header), 1, out);
  std::fwrite(quantisedHeights.data(), sizeof(int16_t), quantisedHeights.size(), out);
  std::fwrite(cellColor.data(), 1, cellColor.size(), out);
  if (!decoration.empty()) {
    std::fwrite(decoration.data(), sizeof(DecorationVertex), decoration.size(), out);
  }
  std::fclose(out);

  const size_t bytes = sizeof(header) + quantisedHeights.size() * sizeof(int16_t) +
                       cellColor.size() + decoration.size() * sizeof(DecorationVertex);
  std::fprintf(gReport, "wrote %s: %.2f MB\n", outPath,
               static_cast<double>(bytes) / (1024.0 * 1024.0));
  std::fprintf(gReport, "PASSED\n");
  std::fflush(gReport);
  if (gReport != stdout) std::fclose(gReport);
  gReport = nullptr;
  return 0;
}
