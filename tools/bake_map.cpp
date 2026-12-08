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
#include <utility>
#include <vector>

#include "core/config.hpp"
#include "world/map_data.hpp"

namespace {

using trails::mapfmt::DecorationVertex;
using trails::mapfmt::Header;
using trails::mapfmt::Header2;
using trails::mapfmt::kDecorationScale;
using trails::mapfmt::kHeightScale;
using trails::mapfmt::kMagic;
using trails::mapfmt::kMagic2;
using trails::mapfmt::RouteStop;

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

uint32_t readU32le(const unsigned char* p) {
  return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
         (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
}

// ---------------------------------------------------------------------------
// JSON, glTF and the alpine import.
//
// The alpine park does not arrive as an OBJ with per-vertex colour. It arrives
// as a glTF binary scene - a 721 x 721 terrain mesh whose colours ride in a
// COLOR_0 attribute, plus 242 props carrying their own materials and node
// transforms - and a small meta file with the trailhead, the finish and the
// three trail splines the author drew. The entry point at the bottom of this
// file reads that pair and writes the same TSL2 map the runtime already lifts.
//
// The JSON reader below is a plain DOM: it is only ever asked for the fields a
// glTF description and a map meta file contain, so it stays small.
// ---------------------------------------------------------------------------
struct Json {
  enum class Type { kNull, kBool, kNumber, kString, kArray, kObject };
  Type type = Type::kNull;
  bool boolean = false;
  double number = 0.0;
  std::string text;
  std::vector<Json> items;
  std::vector<std::pair<std::string, Json>> fields;

  const Json* find(const char* key) const {
    if (type != Type::kObject) return nullptr;
    for (const auto& field : fields) {
      if (field.first == key) return &field.second;
    }
    return nullptr;
  }
  double num(double fallback = 0.0) const {
    return type == Type::kNumber ? number : fallback;
  }
  size_t size() const { return items.size(); }
  const Json& at(size_t i) const { return items[i]; }
};

class JsonReader {
 public:
  JsonReader(const char* data, size_t size) : p_(data), end_(data + size) {}

  bool ok() const { return ok_; }
  Json parse() { return value(); }

 private:
  const char* p_;
  const char* end_;
  bool ok_ = true;

  void skip() {
    while (p_ < end_) {
      const char c = *p_;
      if (c == ' ' || c == '\t' || c == '\n' || c == '\r') {
        ++p_;
        continue;
      }
      break;
    }
  }

  bool eat(char c) {
    skip();
    if (p_ < end_ && *p_ == c) {
      ++p_;
      return true;
    }
    return false;
  }

  Json value() {
    skip();
    if (p_ >= end_) {
      ok_ = false;
      return Json{};
    }
    const char c = *p_;
    if (c == '{') return object();
    if (c == '[') return array();
    if (c == '"') {
      Json j;
      j.type = Json::Type::kString;
      j.text = string();
      return j;
    }
    if (c == 't' || c == 'f' || c == 'n') return literal();
    return number();
  }

  Json literal() {
    Json j;
    if (end_ - p_ >= 4 && std::memcmp(p_, "true", 4) == 0) {
      j.type = Json::Type::kBool;
      j.boolean = true;
      p_ += 4;
    } else if (end_ - p_ >= 5 && std::memcmp(p_, "false", 5) == 0) {
      j.type = Json::Type::kBool;
      j.boolean = false;
      p_ += 5;
    } else if (end_ - p_ >= 4 && std::memcmp(p_, "null", 4) == 0) {
      p_ += 4;
    } else {
      ok_ = false;
    }
    return j;
  }

  std::string string() {
    std::string out;
    ++p_;  // the opening quote
    while (p_ < end_ && *p_ != '"') {
      const char c = *p_++;
      if (c == '\\' && p_ < end_) {
        const char e = *p_++;
        switch (e) {
          case 'n': out.push_back('\n'); break;
          case 't': out.push_back('\t'); break;
          case 'r': out.push_back('\r'); break;
          case 'b': out.push_back('\b'); break;
          case 'f': out.push_back('\f'); break;
          case '"': out.push_back('"'); break;
          case '\\': out.push_back('\\'); break;
          case '/': out.push_back('/'); break;
          case 'u': {
            unsigned code = 0;
            for (int i = 0; i < 4 && p_ < end_; ++i) {
              const char h = *p_++;
              code = code * 16 + static_cast<unsigned>(h <= '9' ? h - '0' : (h | 0x20) - 'a' + 10);
            }
            out.push_back(code < 0x80 ? static_cast<char>(code) : '?');
            break;
          }
          default: out.push_back(e); break;
        }
      } else {
        out.push_back(c);
      }
    }
    if (p_ < end_ && *p_ == '"') {
      ++p_;
    } else {
      ok_ = false;
    }
    return out;
  }

  Json number() {
    char* stop = nullptr;
    const double v = std::strtod(p_, &stop);
    if (stop == p_) {
      ok_ = false;
      return Json{};
    }
    p_ = stop;
    Json j;
    j.type = Json::Type::kNumber;
    j.number = v;
    return j;
  }

  Json array() {
    Json j;
    j.type = Json::Type::kArray;
    ++p_;  // [
    skip();
    if (p_ < end_ && *p_ == ']') {
      ++p_;
      return j;
    }
    while (p_ < end_) {
      j.items.push_back(value());
      skip();
      if (p_ < end_ && *p_ == ',') {
        ++p_;
        continue;
      }
      if (p_ < end_ && *p_ == ']') {
        ++p_;
        break;
      }
      ok_ = false;
      break;
    }
    return j;
  }

  Json object() {
    Json j;
    j.type = Json::Type::kObject;
    ++p_;  // {
    skip();
    if (p_ < end_ && *p_ == '}') {
      ++p_;
      return j;
    }
    while (p_ < end_) {
      skip();
      if (p_ >= end_ || *p_ != '"') {
        ok_ = false;
        break;
      }
      std::string key = string();
      if (!eat(':')) {
        ok_ = false;
        break;
      }
      j.fields.emplace_back(std::move(key), value());
      skip();
      if (p_ < end_ && *p_ == ',') {
        ++p_;
        continue;
      }
      if (p_ < end_ && *p_ == '}') {
        ++p_;
        break;
      }
      ok_ = false;
      break;
    }
    return j;
  }
};

// glTF component and element sizes.
size_t componentSize(int componentType) {
  switch (componentType) {
    case 5120:  // BYTE
    case 5121:  // UNSIGNED_BYTE
      return 1;
    case 5122:  // SHORT
    case 5123:  // UNSIGNED_SHORT
      return 2;
    case 5125:  // UNSIGNED_INT
    case 5126:  // FLOAT
      return 4;
  }
  return 0;
}

size_t typeComponents(const std::string& type) {
  if (type == "SCALAR") return 1;
  if (type == "VEC2") return 2;
  if (type == "VEC3") return 3;
  if (type == "VEC4") return 4;
  if (type == "MAT4") return 16;
  return 0;
}

/** A column-major 4x4, exactly how glTF stores one. */
struct Mat4 {
  float m[16] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
};

Mat4 multiply(const Mat4& a, const Mat4& b) {
  Mat4 r;
  for (int col = 0; col < 4; ++col) {
    for (int row = 0; row < 4; ++row) {
      float sum = 0.0f;
      for (int k = 0; k < 4; ++k) sum += a.m[k * 4 + row] * b.m[col * 4 + k];
      r.m[col * 4 + row] = sum;
    }
  }
  return r;
}

void transformPoint(const Mat4& xf, float x, float y, float z, float out[3]) {
  out[0] = xf.m[0] * x + xf.m[4] * y + xf.m[8] * z + xf.m[12];
  out[1] = xf.m[1] * x + xf.m[5] * y + xf.m[9] * z + xf.m[13];
  out[2] = xf.m[2] * x + xf.m[6] * y + xf.m[10] * z + xf.m[14];
}

Mat4 localMatrix(const Json& node) {
  const Json* matrix = node.find("matrix");
  if (matrix != nullptr && matrix->type == Json::Type::kArray && matrix->size() == 16) {
    Mat4 r;
    for (int i = 0; i < 16; ++i) r.m[i] = static_cast<float>(matrix->at(static_cast<size_t>(i)).num());
    return r;
  }

  float t[3] = {0.0f, 0.0f, 0.0f};
  float s[3] = {1.0f, 1.0f, 1.0f};
  float q[4] = {0.0f, 0.0f, 0.0f, 1.0f};  // x, y, z, w
  const Json* jt = node.find("translation");
  if (jt != nullptr) for (int i = 0; i < 3 && static_cast<size_t>(i) < jt->size(); ++i) t[i] = static_cast<float>(jt->at(static_cast<size_t>(i)).num());
  const Json* js = node.find("scale");
  if (js != nullptr) for (int i = 0; i < 3 && static_cast<size_t>(i) < js->size(); ++i) s[i] = static_cast<float>(js->at(static_cast<size_t>(i)).num());
  const Json* jr = node.find("rotation");
  if (jr != nullptr) for (int i = 0; i < 4 && static_cast<size_t>(i) < jr->size(); ++i) q[i] = static_cast<float>(jr->at(static_cast<size_t>(i)).num());

  const float x = q[0], y = q[1], z = q[2], w = q[3];
  Mat4 r;
  r.m[0] = (1.0f - 2.0f * (y * y + z * z)) * s[0];
  r.m[1] = (2.0f * (x * y + z * w)) * s[0];
  r.m[2] = (2.0f * (x * z - y * w)) * s[0];
  r.m[3] = 0.0f;
  r.m[4] = (2.0f * (x * y - z * w)) * s[1];
  r.m[5] = (1.0f - 2.0f * (x * x + z * z)) * s[1];
  r.m[6] = (2.0f * (y * z + x * w)) * s[1];
  r.m[7] = 0.0f;
  r.m[8] = (2.0f * (x * z + y * w)) * s[2];
  r.m[9] = (2.0f * (y * z - x * w)) * s[2];
  r.m[10] = (1.0f - 2.0f * (x * x + y * y)) * s[2];
  r.m[11] = 0.0f;
  r.m[12] = t[0];
  r.m[13] = t[1];
  r.m[14] = t[2];
  r.m[15] = 1.0f;
  return r;
}

/** A glTF document: the parsed JSON plus a window onto the binary payload. */
struct Gltf {
  const Json* json = nullptr;
  const unsigned char* bin = nullptr;
  size_t binSize = 0;

  const Json* arrayField(const char* name) const {
    const Json* a = json->find(name);
    return (a != nullptr && a->type == Json::Type::kArray) ? a : nullptr;
  }

  const Json* accessor(int index) const {
    const Json* a = arrayField("accessors");
    if (a == nullptr || index < 0 || static_cast<size_t>(index) >= a->size()) return nullptr;
    return &a->at(static_cast<size_t>(index));
  }

  size_t count(int index) const {
    const Json* a = accessor(index);
    const Json* c = a != nullptr ? a->find("count") : nullptr;
    return c != nullptr ? static_cast<size_t>(c->number) : 0;
  }

  /** Byte pointer to element `index` of accessor `acc`, honouring strides. */
  const unsigned char* element(int acc, size_t index) const {
    const Json* a = accessor(acc);
    const Json* views = arrayField("bufferViews");
    if (a == nullptr || views == nullptr) return nullptr;
    const Json* viewIndex = a->find("bufferView");
    const Json* comp = a->find("componentType");
    const Json* typ = a->find("type");
    if (viewIndex == nullptr || comp == nullptr || typ == nullptr) return nullptr;
    const int vi = static_cast<int>(viewIndex->number);
    if (vi < 0 || static_cast<size_t>(vi) >= views->size()) return nullptr;
    const Json& view = views->at(static_cast<size_t>(vi));
    const size_t cs = componentSize(static_cast<int>(comp->number));
    const size_t nc = typeComponents(typ->text);
    if (cs == 0 || nc == 0) return nullptr;
    const Json* stride = view.find("byteStride");
    const size_t cstride = stride != nullptr ? static_cast<size_t>(stride->number) : cs * nc;
    const Json* vo = view.find("byteOffset");
    const Json* ao = a->find("byteOffset");
    const size_t off = (vo != nullptr ? static_cast<size_t>(vo->number) : 0) +
                       (ao != nullptr ? static_cast<size_t>(ao->number) : 0) + index * cstride;
    if (off + cs * nc > binSize) return nullptr;
    return bin + off;
  }

  /** Reads a VEC3 (or the first three of a wider element), converting to float. */
  bool readVec3(int acc, size_t index, float out[3]) const {
    const unsigned char* e = element(acc, index);
    const Json* a = accessor(acc);
    if (e == nullptr || a == nullptr) return false;
    const int ct = static_cast<int>(a->find("componentType")->number);
    const size_t cs = componentSize(ct);
    if (cs == 0) return false;
    for (int i = 0; i < 3; ++i) {
      const unsigned char* q = e + static_cast<size_t>(i) * cs;
      switch (ct) {
        case 5126: { float f; std::memcpy(&f, q, 4); out[i] = f; break; }
        case 5125: out[i] = static_cast<float>(readU32le(q)); break;
        case 5123: out[i] = static_cast<float>(q[0] | (q[1] << 8)); break;
        case 5122: out[i] = static_cast<float>(static_cast<int16_t>(q[0] | (q[1] << 8))); break;
        case 5121: out[i] = static_cast<float>(q[0]); break;
        case 5120: out[i] = static_cast<float>(static_cast<int8_t>(q[0])); break;
        default: return false;
      }
    }
    return true;
  }

  uint32_t readIndex(int acc, size_t index) const {
    const unsigned char* e = element(acc, index);
    const Json* a = accessor(acc);
    if (e == nullptr || a == nullptr) return 0;
    switch (static_cast<int>(a->find("componentType")->number)) {
      case 5121: return e[0];
      case 5123: return static_cast<uint32_t>(e[0] | (e[1] << 8));
      case 5125: return readU32le(e);
      default: return 0;
    }
  }
};

/** glTF colours and materials are linear; the map stores sRGB bytes. */
float linearToSrgb(float c) {
  if (c <= 0.0f) return 0.0f;
  if (c >= 1.0f) return 1.0f;
  return c <= 0.0031308f ? 12.92f * c
                         : 1.055f * std::pow(c, 1.0f / 2.4f) - 0.055f;
}

/** A material's base colour, linear, defaulting to white when it has none. */
void materialColor(const Gltf& gltf, int material, float out[3]) {
  out[0] = out[1] = out[2] = 1.0f;
  const Json* materials = gltf.arrayField("materials");
  if (materials == nullptr || material < 0 || static_cast<size_t>(material) >= materials->size()) return;
  const Json* pbr = materials->at(static_cast<size_t>(material)).find("pbrMetallicRoughness");
  const Json* bcf = pbr != nullptr ? pbr->find("baseColorFactor") : nullptr;
  if (bcf == nullptr || bcf->type != Json::Type::kArray) return;
  for (int i = 0; i < 3 && static_cast<size_t>(i) < bcf->size(); ++i) {
    out[i] = static_cast<float>(bcf->at(static_cast<size_t>(i)).num(1.0));
  }
}

int16_t quantiseCentred(float value, float origin, float step) {
  if (step <= 0.0f) return 0;
  const float raw = std::round((value - origin) / step);
  if (raw > 32767.0f) return 32767;
  if (raw < -32768.0f) return -32768;
  return static_cast<int16_t>(raw);
}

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

// ---------------------------------------------------------------------------
// The alpine park.
//
// The other two tracks arrive as OBJ with a colour on every vertex. This one
// arrives as a glTF binary scene - one large terrain mesh whose colours ride in
// a COLOR_0 attribute, plus a few hundred prop meshes carrying their own
// materials and node transforms - and a small meta file with the trailhead, the
// finish and the trail splines the author drew. Together they produce the same
// compact map the runtime already lifts; only the container tag differs (TSL2,
// because the park's relief overflows TSL1's +/-128 m vertical field).
//
// The route is taken from the middle (blue) trail spline: the author drew three
// lines that fan apart and rejoin at the finish, and the middle one is the
// default descent. Stations are sampled at the same fractions the derived
// routes use, so the cairns land on the line the same way they do elsewhere.
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Walkable prop surfaces at the trailhead.
//
// The author sets the start chalet straight down over the spawn. Its deck sits
// a hand's breadth above the dirt, so the bike begins *on* the structure - but
// the wheels only ever read the terrain height field, while the chassis feels
// the structure as a solid obstacle, and the two disagree: the wheels find
// nothing under them, and every step's motion is cancelled against the deck.
// The start becomes a trap.
//
// The cure is to fold the surfaces the rider is meant to stand on into the
// height field, so the wheels and the collider agree. Only up-facing triangles
// make the cut (a wall, a pillar or a roof soffit is no floor), only those
// within a step of the dirt beneath them, and only in the trailhead's own
// vicinity - so the thing dropped over the start line can never block it while
// every other prop on the mountain stays plain scenery.
// ---------------------------------------------------------------------------
struct GroundLift {
  float spawnX = 0.0f;
  float spawnZ = 0.0f;
  float radius = 40.0f;   // metres around the trailhead treated as "the start"
  float maxStep = 2.5f;   // how far above the dirt a prop may sit and still be a floor
  float originX = 0.0f;
  float originZ = 0.0f;
  float stepX = 1.0f;
  float stepZ = 1.0f;
  int gridX = 0;
  int gridZ = 0;
  const std::vector<float>* dirt = nullptr;
  std::vector<float>* heights = nullptr;
  std::vector<uint8_t>* cellColor = nullptr;
  int lifted = 0;
};

/** Rasterises one up-facing prop triangle into the height field, if it is a floor. */
void liftTriangle(GroundLift& lift, const float tri[3][3], const unsigned char triColor[3][3]) {
  // Up-facing only. The y of cross(b - a, c - a) tells which way the face looks.
  const float ux = tri[1][0] - tri[0][0], uz = tri[1][2] - tri[0][2];
  const float vx = tri[2][0] - tri[0][0], vz = tri[2][2] - tri[0][2];
  if (uz * vx - ux * vz <= 0.0f) return;

  // Near the trailhead, or it is not our problem.
  const float cx = (tri[0][0] + tri[1][0] + tri[2][0]) / 3.0f;
  const float cz = (tri[0][2] + tri[1][2] + tri[2][2]) / 3.0f;
  const float dx = cx - lift.spawnX, dz = cz - lift.spawnZ;
  if (dx * dx + dz * dz > lift.radius * lift.radius) return;

  // The triangle's footprint, seen from directly above.
  const float area = (tri[1][0] - tri[0][0]) * (tri[2][2] - tri[0][2]) -
                     (tri[2][0] - tri[0][0]) * (tri[1][2] - tri[0][2]);
  if (std::abs(area) < 1e-6f) return;

  const auto cellOf = [](float v, float origin, float step, int count) {
    const int i = static_cast<int>(std::lround((v - origin) / step));
    return std::min(std::max(i, 0), count - 1);
  };
  const int ix0 = cellOf(std::min({tri[0][0], tri[1][0], tri[2][0]}), lift.originX, lift.stepX, lift.gridX);
  const int ix1 = cellOf(std::max({tri[0][0], tri[1][0], tri[2][0]}), lift.originX, lift.stepX, lift.gridX);
  const int iz0 = cellOf(std::min({tri[0][2], tri[1][2], tri[2][2]}), lift.originZ, lift.stepZ, lift.gridZ);
  const int iz1 = cellOf(std::max({tri[0][2], tri[1][2], tri[2][2]}), lift.originZ, lift.stepZ, lift.gridZ);

  for (int iz = iz0; iz <= iz1; ++iz) {
    for (int ix = ix0; ix <= ix1; ++ix) {
      const float px = lift.originX + lift.stepX * static_cast<float>(ix);
      const float pz = lift.originZ + lift.stepZ * static_cast<float>(iz);

      const float wA =
          ((tri[1][0] - px) * (tri[2][2] - pz) - (tri[2][0] - px) * (tri[1][2] - pz)) / area;
      const float wB =
          ((tri[2][0] - px) * (tri[0][2] - pz) - (tri[0][0] - px) * (tri[2][2] - pz)) / area;
      const float wC = 1.0f - wA - wB;
      const float slack = 1e-4f;
      if (wA < -slack || wB < -slack || wC < -slack) continue;

      const float y = wA * tri[0][1] + wB * tri[1][1] + wC * tri[2][1];
      const size_t cell = static_cast<size_t>(iz) * static_cast<size_t>(lift.gridX) +
                          static_cast<size_t>(ix);
      if (y <= (*lift.heights)[cell]) continue;
      if (y > (*lift.dirt)[cell] + lift.maxStep) continue;  // too high up to be a floor

      (*lift.heights)[cell] = y;
      for (int channel = 0; channel < 3; ++channel) {
        const float mixed = wA * static_cast<float>(triColor[0][channel]) +
                            wB * static_cast<float>(triColor[1][channel]) +
                            wC * static_cast<float>(triColor[2][channel]);
        (*lift.cellColor)[cell * 3 + channel] =
            static_cast<uint8_t>(std::min(255.0f, std::max(0.0f, mixed)));
      }
      ++lift.lifted;
    }
  }
}

/** Appends one prop mesh's triangles, placed by `world` and coloured by material.
 *  Triangles that are walkable floors at the trailhead are also lifted onto the
 *  height field when `lift` is given. */
void emitScenery(const Gltf& gltf, const Json& mesh, const Mat4& world,
                 std::vector<Vec3>& positions, std::vector<unsigned char>& colors,
                 GroundLift* lift = nullptr) {
  const Json* prims = mesh.find("primitives");
  if (prims == nullptr) return;

  for (const Json& prim : prims->items) {
    const Json* attrs = prim.find("attributes");
    const Json* posField = attrs != nullptr ? attrs->find("POSITION") : nullptr;
    if (posField == nullptr) continue;
    const int posAcc = static_cast<int>(posField->number);

    const Json* colField = attrs->find("COLOR_0");
    const int colAcc = colField != nullptr ? static_cast<int>(colField->number) : -1;

    float base[3];
    const Json* matField = prim.find("material");
    materialColor(gltf, matField != nullptr ? static_cast<int>(matField->number) : -1, base);

    const Json* idxField = prim.find("indices");
    const int idxAcc = idxField != nullptr ? static_cast<int>(idxField->number) : -1;
    const size_t vertexCount = gltf.count(posAcc);
    const size_t indexCount = idxAcc >= 0 ? gltf.count(idxAcc) : vertexCount;
    if (vertexCount == 0) continue;

    for (size_t t = 0; t + 2 < indexCount; t += 3) {
      float tri[3][3] = {{0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f}};
      unsigned char triColor[3][3] = {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}};
      for (int corner = 0; corner < 3; ++corner) {
        const size_t vi = idxAcc >= 0 ? gltf.readIndex(idxAcc, t + static_cast<size_t>(corner))
                                      : (t + static_cast<size_t>(corner));
        if (vi >= vertexCount) {
          positions.push_back(Vec3{});
          colors.push_back(0);
          colors.push_back(0);
          colors.push_back(0);
          continue;
        }
        float local[3];
        float rgb[3] = {base[0], base[1], base[2]};
        if (!gltf.readVec3(posAcc, vi, local)) continue;
        if (colAcc >= 0) gltf.readVec3(colAcc, vi, rgb);
        float placed[3];
        transformPoint(world, local[0], local[1], local[2], placed);
        positions.push_back(Vec3{placed[0], placed[1], placed[2]});
        colors.push_back(toByte(linearToSrgb(rgb[0])));
        colors.push_back(toByte(linearToSrgb(rgb[1])));
        colors.push_back(toByte(linearToSrgb(rgb[2])));
        tri[corner][0] = placed[0];
        tri[corner][1] = placed[1];
        tri[corner][2] = placed[2];
        for (int channel = 0; channel < 3; ++channel) {
          triColor[corner][channel] = colors[colors.size() - 3 + static_cast<size_t>(channel)];
        }
      }
      if (lift != nullptr) liftTriangle(*lift, tri, triColor);
    }
  }
}

extern "C" __declspec(dllexport) int trails_bake_alpine(const char* glbPath,
                                                        const char* metaPath,
                                                        const char* outPath,
                                                        const char* logPath) {
  if (logPath == nullptr) {
    gReport = stdout;
  } else {
    gReport = std::fopen(logPath, "w");
    if (gReport == nullptr) return -1;
    std::setvbuf(gReport, nullptr, _IONBF, 0);
  }

  const auto giveUp = [](const char* why) {
    std::fprintf(gReport, "FAILED: %s\n", why);
    std::fflush(gReport);
    if (gReport != stdout) std::fclose(gReport);
    gReport = nullptr;
    return 1;
  };

  std::fprintf(gReport, "bake_map alpine: %s + %s -> %s\n", glbPath, metaPath, outPath);

  // --- The GLB container ----------------------------------------------------
  std::vector<char> glbFile = readWholeFile(glbPath);
  if (glbFile.size() < 20) return giveUp("could not read the GLB");
  const unsigned char* glb = reinterpret_cast<const unsigned char*>(glbFile.data());
  const size_t glbSize = glbFile.size() - 1;

  if (std::memcmp(glb, "glTF", 4) != 0) return giveUp("not a glTF binary");
  if (readU32le(glb + 4) != 2) return giveUp("only glTF 2.0 is understood");

  Json document;
  bool haveJson = false;
  const unsigned char* bin = nullptr;
  size_t binSize = 0;
  size_t offset = 12;
  while (offset + 8 <= glbSize) {
    const uint32_t chunkLength = readU32le(glb + offset);
    const uint32_t chunkType = readU32le(glb + offset + 4);
    const size_t chunkStart = offset + 8;
    if (chunkStart + chunkLength > glbSize) break;
    if (chunkType == 0x4E4F534Au) {  // 'JSON'
      JsonReader reader(reinterpret_cast<const char*>(glb + chunkStart), chunkLength);
      document = reader.parse();
      if (!reader.ok()) return giveUp("the GLB JSON chunk is malformed");
      haveJson = true;
    } else if (chunkType == 0x004E4942u) {  // 'BIN\0'
      bin = glb + chunkStart;
      binSize = chunkLength;
    }
    offset = chunkStart + chunkLength;
  }
  if (!haveJson) return giveUp("the GLB has no JSON chunk");
  if (bin == nullptr) return giveUp("the GLB has no binary chunk");

  Gltf gltf;
  gltf.json = &document;
  gltf.bin = bin;
  gltf.binSize = binSize;

  const Json* meshes = gltf.arrayField("meshes");
  const Json* nodes = gltf.arrayField("nodes");
  if (meshes == nullptr || nodes == nullptr || meshes->size() == 0) {
    return giveUp("the GLB has no meshes");
  }

  // The terrain is the widest mesh in the scene - the props are all small - so
  // it is found by vertex count rather than by trusting a name or an index.
  int terrainMesh = -1;
  size_t terrainVertices = 0;
  for (size_t m = 0; m < meshes->size(); ++m) {
    const Json* prims = meshes->at(m).find("primitives");
    const Json* attrs = (prims != nullptr && prims->size() > 0) ? prims->at(0).find("attributes")
                                                                : nullptr;
    const Json* pos = attrs != nullptr ? attrs->find("POSITION") : nullptr;
    if (pos == nullptr) continue;
    const size_t count = gltf.count(static_cast<int>(pos->number));
    if (count > terrainVertices) {
      terrainVertices = count;
      terrainMesh = static_cast<int>(m);
    }
  }
  if (terrainMesh < 0 || terrainVertices == 0) return giveUp("no terrain mesh in the GLB");
  std::fprintf(gReport, "  terrain is mesh %d with %zu vertices\n", terrainMesh, terrainVertices);

  const Json* prims = meshes->at(static_cast<size_t>(terrainMesh)).find("primitives");
  const Json* attrs = prims->at(0).find("attributes");
  const int posAcc = static_cast<int>(attrs->find("POSITION")->number);
  const Json* colField = attrs->find("COLOR_0");
  const int colAcc = colField != nullptr ? static_cast<int>(colField->number) : -1;

  // --- The terrain, as a grid ----------------------------------------------
  std::vector<Vec3> positions(terrainVertices);
  for (size_t i = 0; i < terrainVertices; ++i) {
    float p[3];
    if (!gltf.readVec3(posAcc, i, p)) return giveUp("a terrain position is out of range");
    positions[i] = Vec3{p[0], p[1], p[2]};
  }

  std::vector<float> axisX(terrainVertices);
  std::vector<float> axisZ(terrainVertices);
  for (size_t i = 0; i < terrainVertices; ++i) {
    axisX[i] = positions[i].x;
    axisZ[i] = positions[i].z;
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
  std::fprintf(gReport, "  terrain grid: %d x %d\n", gridX, gridZ);
  if (gridX < 2 || gridZ < 2 || cells != terrainVertices) {
    return giveUp("the terrain is not a regular grid, so it cannot be lifted one-for-one");
  }

  const float originX = axisX.front();
  const float originZ = axisZ.front();
  const float stepX = (axisX.back() - axisX.front()) / static_cast<float>(gridX - 1);
  const float stepZ = (axisZ.back() - axisZ.front()) / static_cast<float>(gridZ - 1);
  std::fprintf(gReport, "  origin (%.3f, %.3f), step (%.4f, %.4f) m\n", originX, originZ, stepX,
               stepZ);

  const auto cellOfX = [&](float x) {
    const int ix = static_cast<int>(std::lround((x - originX) / stepX));
    return std::min(std::max(ix, 0), gridX - 1);
  };
  const auto cellOfZ = [&](float z) {
    const int iz = static_cast<int>(std::lround((z - originZ) / stepZ));
    return std::min(std::max(iz, 0), gridZ - 1);
  };

  std::vector<float> heights(cells, -1.0e9f);
  std::vector<uint8_t> cellColor(cells * 3, 0);
  for (size_t i = 0; i < terrainVertices; ++i) {
    const size_t cell = static_cast<size_t>(cellOfZ(positions[i].z)) * static_cast<size_t>(gridX) +
                        static_cast<size_t>(cellOfX(positions[i].x));
    heights[cell] = positions[i].y;
    float rgb[3] = {1.0f, 1.0f, 1.0f};
    if (colAcc >= 0) gltf.readVec3(colAcc, i, rgb);
    // glTF colours are linear; the map stores sRGB bytes like every other
    // authored colour in the project, so the runtime decode is unchanged.
    cellColor[cell * 3 + 0] = toByte(linearToSrgb(rgb[0]));
    cellColor[cell * 3 + 1] = toByte(linearToSrgb(rgb[1]));
    cellColor[cell * 3 + 2] = toByte(linearToSrgb(rgb[2]));
  }

  // A cell the grid did not cover takes the nearest covered one, so a seam
  // cannot leave a hole for a wheel to fall through.
  {
    std::vector<uint32_t> queue;
    for (size_t i = 0; i < cells; ++i) {
      if (heights[i] > -1.0e8f) queue.push_back(static_cast<uint32_t>(i));
    }
    const size_t seeded = queue.size();
    for (size_t head = 0; head < queue.size(); ++head) {
      const uint32_t cell = queue[head];
      const int ix = static_cast<int>(cell % static_cast<uint32_t>(gridX));
      const int iz = static_cast<int>(cell / static_cast<uint32_t>(gridX));
      const int neighbours[4][2] = {{ix - 1, iz}, {ix + 1, iz}, {ix, iz - 1}, {ix, iz + 1}};
      for (const auto& n : neighbours) {
        if (n[0] < 0 || n[0] >= gridX || n[1] < 0 || n[1] >= gridZ) continue;
        const size_t other = static_cast<size_t>(n[1]) * static_cast<size_t>(gridX) +
                             static_cast<size_t>(n[0]);
        if (heights[other] < -1.0e8f) {
          heights[other] = heights[cell];
          for (int c = 0; c < 3; ++c) cellColor[other * 3 + c] = cellColor[cell * 3 + c];
          queue.push_back(static_cast<uint32_t>(other));
        }
      }
    }
    std::fprintf(gReport, "  grid coverage: %zu of %zu cells came from the terrain directly\n",
                 seeded, cells);
  }

  // The dirt on its own, before any prop floor is folded in. A prop may only be
  // a floor if it is within a step of the ground beneath it, and that has to be
  // the ground, not a lower prop floor already lifted onto the same cell.
  const std::vector<float> dirtHeights = heights;

  // --- The trailhead, the finish and the route ------------------------------
  std::vector<char> metaFile = readWholeFile(metaPath);
  if (metaFile.empty()) return giveUp("could not read the map meta file");
  JsonReader metaReader(metaFile.data(), metaFile.size() - 1);
  const Json meta = metaReader.parse();
  if (!metaReader.ok()) return giveUp("the map meta file is malformed");

  float spawnX = 0.0f;
  float spawnZ = 0.0f;
  float spawnYaw = 0.0f;
  const Json* spawn = meta.find("spawnTransform");
  if (spawn != nullptr) {
    const Json* pos = spawn->find("pos");
    if (pos != nullptr && pos->size() >= 3) {
      spawnX = static_cast<float>(pos->at(0).num());
      spawnZ = static_cast<float>(pos->at(2).num());
    }
    const Json* yaw = spawn->find("yawDeg");
    if (yaw != nullptr) spawnYaw = static_cast<float>(yaw->num()) * 3.14159265f / 180.0f;
  }

  // The middle (blue) line, or whichever the author drew if there is no blue.
  const Json* line = nullptr;
  const Json* trails = meta.find("trails");
  if (trails != nullptr) {
    line = trails->find("blue");
    if (line == nullptr) line = trails->find("green");
    if (line == nullptr) line = trails->find("red");
  }
  std::vector<Vec3> spline;
  const Json* points = line != nullptr ? line->find("spline") : nullptr;
  if (points != nullptr) {
    for (const Json& p : points->items) {
      if (p.size() >= 3) {
        spline.push_back(Vec3{static_cast<float>(p.at(0).num()), static_cast<float>(p.at(1).num()),
                              static_cast<float>(p.at(2).num())});
      }
    }
  }
  if (static_cast<int>(spline.size()) < 2) return giveUp("no trail spline in the meta file");

  // --- The props, placed by the scene graph ---------------------------------
  std::vector<Vec3> sceneryPositions;
  std::vector<unsigned char> sceneryColors;
  GroundLift lift;
  lift.spawnX = spawnX;
  lift.spawnZ = spawnZ;
  lift.originX = originX;
  lift.originZ = originZ;
  lift.stepX = stepX;
  lift.stepZ = stepZ;
  lift.gridX = gridX;
  lift.gridZ = gridZ;
  lift.dirt = &dirtHeights;
  lift.heights = &heights;
  lift.cellColor = &cellColor;
  {
    const Json* scenes = gltf.arrayField("scenes");
    const Json* sceneField = document.find("scene");
    const int rootScene = sceneField != nullptr ? static_cast<int>(sceneField->number) : 0;
    const Json* scene = (scenes != nullptr && rootScene >= 0 &&
                         static_cast<size_t>(rootScene) < scenes->size())
                            ? &scenes->at(static_cast<size_t>(rootScene))
                            : nullptr;
    const Json* roots = scene != nullptr ? scene->find("nodes") : nullptr;

    std::vector<std::pair<int, Mat4>> stack;
    if (roots != nullptr) {
      for (const Json& root : roots->items) {
        stack.emplace_back(static_cast<int>(root.number), Mat4{});
      }
    }
    while (!stack.empty()) {
      const std::pair<int, Mat4> top = stack.back();
      stack.pop_back();
      if (top.first < 0 || static_cast<size_t>(top.first) >= nodes->size()) continue;
      const Json& node = nodes->at(static_cast<size_t>(top.first));
      const Mat4 world = multiply(top.second, localMatrix(node));

      const Json* meshField = node.find("mesh");
      if (meshField != nullptr) {
        const int mi = static_cast<int>(meshField->number);
        if (mi != terrainMesh && mi >= 0 && static_cast<size_t>(mi) < meshes->size()) {
          emitScenery(gltf, meshes->at(static_cast<size_t>(mi)), world, sceneryPositions,
                      sceneryColors, &lift);
        }
      }
      const Json* kids = node.find("children");
      if (kids != nullptr) {
        for (const Json& kid : kids->items) {
          stack.emplace_back(static_cast<int>(kid.number), world);
        }
      }
    }
  }
  std::fprintf(gReport, "  props: %zu vertices (%zu triangles)\n", sceneryPositions.size(),
               sceneryPositions.size() / 3);
  std::fprintf(gReport, "  walkable prop floors at the trailhead lifted onto the grid: %d cells\n",
               lift.lifted);
  if (sceneryPositions.empty()) return giveUp("no scenery was placed by the scene graph");

  float minHeight = heights[0];
  float maxHeight = heights[0];
  for (const float h : heights) {
    minHeight = std::min(minHeight, h);
    maxHeight = std::max(maxHeight, h);
  }
  std::fprintf(gReport, "  height range: %.3f .. %.3f m\n", minHeight, maxHeight);

  // The scenery is stored as int16 offsets from the origin, so the scale has to
  // cover the whole park - a metre on the far corner has to still fit.
  float reach = 1.0f;
  for (const Vec3& v : sceneryPositions) {
    reach = std::max(reach, std::max(std::abs(v.x), std::max(std::abs(v.y), std::abs(v.z))));
  }
  const float decorationScale = std::min(kDecorationScale, 32000.0f / reach);

  std::vector<DecorationVertex> decoration(sceneryPositions.size());
  for (size_t i = 0; i < sceneryPositions.size(); ++i) {
    DecorationVertex vertex;
    vertex.x = quantise(sceneryPositions[i].x, decorationScale);
    vertex.y = quantise(sceneryPositions[i].y, decorationScale);
    vertex.z = quantise(sceneryPositions[i].z, decorationScale);
    vertex.r = sceneryColors[i * 3 + 0];
    vertex.g = sceneryColors[i * 3 + 1];
    vertex.b = sceneryColors[i * 3 + 2];
    decoration[i] = vertex;
  }

  // --- The route -----------------------------------------------------------
  // The trailhead, the finish and the spline were read before the props, so the
  // scene graph pass could keep the start clear of the chalet dropped over it.
  std::vector<RouteStop> route;
  {
    const int count = static_cast<int>(spline.size());
    std::vector<int> stations;
    for (int k = 1; k <= trails::track::kCheckpointCount; ++k) {
      const float fraction = static_cast<float>(k) /
                             static_cast<float>(trails::track::kCheckpointCount + 1);
      stations.push_back(static_cast<int>(std::lround(fraction * static_cast<float>(count - 1))));
    }
    stations.push_back(count - 1);  // the finish is the end of the line
    for (const int i : stations) {
      const Vec3& here = spline[static_cast<size_t>(i)];
      const Vec3& ahead = spline[static_cast<size_t>(std::min(i + 1, count - 1))];
      const Vec3& behind = spline[static_cast<size_t>(std::max(i - 1, 0))];
      RouteStop stop;
      stop.x = here.x;
      stop.y = here.y;
      stop.z = here.z;
      stop.yaw = std::atan2(ahead.x - behind.x, ahead.z - behind.z);
      route.push_back(stop);
    }
  }
  std::fprintf(gReport, "  route: %zu stops (%zu cairns and a finish), spawn (%.2f, %.2f)\n",
               route.size(), route.size() - 1, spawnX, spawnZ);

  // --- Write ----------------------------------------------------------------
  Header2 header{};
  std::memcpy(header.magic, kMagic2, 4);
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
  const float heightOrigin = 0.5f * (minHeight + maxHeight);
  const float heightStep = (maxHeight - minHeight) / 65534.0f;
  header.heightOrigin = heightOrigin;
  header.heightStep = heightStep > 0.0f ? heightStep : 1.0f / kHeightScale;
  header.decorationScale = decorationScale;
  header.routeStops = static_cast<uint32_t>(route.size());

  std::vector<int16_t> quantisedHeights(cells);
  for (size_t i = 0; i < cells; ++i) {
    quantisedHeights[i] = quantiseCentred(heights[i], header.heightOrigin, header.heightStep);
  }

  std::FILE* out = std::fopen(outPath, "wb");
  if (out == nullptr) return giveUp("could not open the output for writing");
  std::fwrite(&header, sizeof(header), 1, out);
  std::fwrite(quantisedHeights.data(), sizeof(int16_t), quantisedHeights.size(), out);
  std::fwrite(cellColor.data(), 1, cellColor.size(), out);
  std::fwrite(route.data(), sizeof(RouteStop), route.size(), out);
  std::fwrite(decoration.data(), sizeof(DecorationVertex), decoration.size(), out);
  std::fclose(out);

  const size_t bytes = sizeof(header) + quantisedHeights.size() * sizeof(int16_t) +
                       cellColor.size() + route.size() * sizeof(RouteStop) +
                       decoration.size() * sizeof(DecorationVertex);
  std::fprintf(gReport, "  height field %.5f m steps about %.3f m, scenery at %.1f cm\n",
               static_cast<double>(header.heightStep),
               static_cast<double>(header.heightOrigin),
               static_cast<double>(100.0f / decorationScale));
  std::fprintf(gReport, "wrote %s: %.2f MB\n", outPath,
               static_cast<double>(bytes) / (1024.0 * 1024.0));
  std::fprintf(gReport, "PASSED\n");
  std::fflush(gReport);
  if (gReport != stdout) std::fclose(gReport);
  gReport = nullptr;
  return 0;
}
