// ---------------------------------------------------------------------------
// bake_rider: turns an authored biker OBJ into the compact rider skin the game
// wears on its sixteen-body skeleton.
//
// This is an offline tool. It is built as a library rather than a .exe for the
// same reason bake_map is (see CMakeLists.txt): Smart App Control on the dev
// machine refuses to launch a freshly built, unsigned executable, but loads a
// library without complaint. A signed PowerShell host drives it.
//
// The authored bikers are five separate single-mesh humanoids - one static
// standing model each, no skeleton, no animation - that arrive as OBJ plus a
// material library. This tool binds one of them, rigidly, to the same sixteen
// bones the crash ragdoll is built from, and writes the RDR1 file described in
// src/bike/rider_data.hpp.
//
// The bind, in order:
//   * parses the OBJ (positions, normals, faces with 1:1:1 indices) and the
//     MTL that its `mtllib` line names, so every vertex knows its material;
//   * normalises the model into the reference frame the skeleton is authored
//     in (sole on z = 0, metrically scaled to the reference height), so the one
//     skeleton fits every biker whatever size the author exported it at;
//   * assigns every vertex to exactly one of the sixteen bones - by nearest
//     bone segment, restricted to the bones that material could plausibly
//     cover - so a glove can never land on a thigh;
//   * rewrites each vertex into that bone's own frame (origin at the proximal
//     joint, bone axis along local +Y, local +Z leaning toward the model's
//     forward), which is exactly the frame the runtime poses with
//     quatFromYAxis(dir, chassisFwd) - the same helper the riding IK pose is
//     built from, so the drawn limbs and the simulated limbs agree;
//   * writes the RDR1 file: one header, the skinned vertices, the indices.
//
// Nothing here merges limbs: the output is sixteen disjoint vertex groups, one
// per body, and the runtime uploads them as sixteen separate meshes. It is
// deliberately one-way and offline - the game never parses an OBJ.
// ---------------------------------------------------------------------------

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <unordered_map>
#include <vector>

#include "bike/rider_data.hpp"
#include "core/config.hpp"

namespace {

using trails::mapfmt::RiderHeader;
using trails::mapfmt::RiderVertex;

// The rig's bone order (src/bike/rider_rig.hpp). Repeated here rather than
// included: that header pulls in the physics world and Jolt, which this offline
// tool has no business linking. The order is the contract - if the enum in
// rider_rig.hpp ever changes, this table must change with it.
enum Bone : int {
  kPelvis = 0,
  kChest,
  kNeck,
  kHead,
  kLeftUpperArm,
  kLeftForearm,
  kLeftHand,
  kRightUpperArm,
  kRightForearm,
  kRightHand,
  kLeftThigh,
  kLeftShin,
  kLeftFoot,
  kRightThigh,
  kRightShin,
  kRightFoot,
  kBoneCount
};

/** The authored biker's sole-to-helmet height (metres); used to scale a model
 *  of any exported size onto the one skeleton. */
constexpr float kReferenceHeight = 1.842f;

struct Vec3 {
  float x = 0.0f;
  float y = 0.0f;
  float z = 0.0f;
};

Vec3 operator-(const Vec3& a, const Vec3& b) { return Vec3{a.x - b.x, a.y - b.y, a.z - b.z}; }
Vec3 operator+(const Vec3& a, const Vec3& b) { return Vec3{a.x + b.x, a.y + b.y, a.z + b.z}; }
Vec3 operator*(const Vec3& a, float s) { return Vec3{a.x * s, a.y * s, a.z * s}; }
float dot(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
Vec3 cross(const Vec3& a, const Vec3& b) {
  return Vec3{a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
Vec3 normalize(const Vec3& v) {
  const float len = std::sqrt(dot(v, v));
  if (len < 1e-12f) return Vec3{0.0f, 1.0f, 0.0f};
  return Vec3{v.x / len, v.y / len, v.z / len};
}

/** The model's own frame to the chassis frame the runtime poses in.
 *  The authored bikers are Z-up with +X forward (toes and goggles point along
 *  +X) and +Y the rider's left. The chassis is +Y up, +Z forward and +X the
 *  rider's left. Relabelling the axes is a pure rotation, so this is exact. */
Vec3 toChassis(const Vec3& v) { return Vec3{v.y, v.z, v.x}; }

/** A rotation, held as its three columns: where the local axes land. */
struct Mat3 {
  Vec3 cx, cy, cz;  // local +X, +Y, +Z
};

/** Builds the rotation whose local +Y points along `dir` and whose local +Z
 *  leans toward `ref`. This is the matrix form of rider_rig.cpp's
 *  quatFromYAxis - same construction, so a mesh baked here lands correctly
 *  under the runtime's quatFromYAxis poses. */
Mat3 basisFromYAxis(const Vec3& dir, const Vec3& ref) {
  const Vec3 y = normalize(dir);
  Vec3 z = ref - y * dot(ref, y);
  if (dot(z, z) < 1e-8f) {
    z = Vec3{0.0f, 0.0f, 1.0f} - y * y.z;
    if (dot(z, z) < 1e-8f) z = Vec3{1.0f, 0.0f, 0.0f} - y * y.x;
  }
  z = normalize(z);
  const Vec3 x = cross(y, z);
  return Mat3{x, y, z};
}

/** World (parent) vector to local: the transpose of the basis. */
Vec3 toLocal(const Mat3& m, const Vec3& v) {
  return Vec3{dot(m.cx, v), dot(m.cy, v), dot(m.cz, v)};
}

/** One bone's reference A-pose segment: the proximal joint, the distal joint,
 *  and which material groups may bind to it. Positions are in the authored
 *  biker's own frame (Z-up, +X forward, sole on z = 0). */
struct RefBone {
  Vec3 proximal;
  Vec3 distal;
  uint32_t materials;  // 1u << material index; 0 means "any"
};

/** The sixteen reference segments, in the rig's order. Proportions match the
 *  rig's own lengths (thigh 0.48, shin 0.44, upper arm 0.30, forearm 0.27) and
 *  the authored bikers, so a vertex lands on the bone a rigger would pick. */
constexpr std::array<Vec3, kBoneCount> kProximal = {{
    {0.000f, 0.000f, 0.980f},  // pelvis
    {0.020f, 0.000f, 1.160f},  // chest
    {0.050f, 0.000f, 1.440f},  // neck
    {0.055f, 0.000f, 1.550f},  // head
    {0.020f, 0.160f, 1.420f},  // upper_arm_L
    {0.050f, 0.270f, 1.130f},  // forearm_L
    {0.090f, 0.335f, 0.880f},  // hand_L
    {0.020f, -0.160f, 1.420f}, // upper_arm_R
    {0.050f, -0.270f, 1.130f}, // forearm_R
    {0.090f, -0.335f, 0.880f}, // hand_R
    {0.000f, 0.100f, 1.000f},  // thigh_L
    {0.020f, 0.100f, 0.530f},  // shin_L
    {0.010f, 0.100f, 0.100f},  // foot_L
    {0.000f, -0.100f, 1.000f}, // thigh_R
    {0.020f, -0.100f, 0.530f}, // shin_R
    {0.010f, -0.100f, 0.100f}, // foot_R
}};
constexpr std::array<Vec3, kBoneCount> kDistal = {{
    {0.020f, 0.000f, 1.160f},  // pelvis
    {0.050f, 0.000f, 1.440f},  // chest
    {0.055f, 0.000f, 1.550f},  // neck
    {0.045f, 0.000f, 1.760f},  // head
    {0.050f, 0.270f, 1.130f},  // upper_arm_L
    {0.090f, 0.335f, 0.880f},  // forearm_L
    {0.130f, 0.360f, 0.790f},  // hand_L
    {0.050f, -0.270f, 1.130f}, // upper_arm_R
    {0.090f, -0.335f, 0.880f}, // forearm_R
    {0.130f, -0.360f, 0.790f}, // hand_R
    {0.020f, 0.100f, 0.530f},  // thigh_L
    {0.010f, 0.100f, 0.100f},  // shin_L
    {0.150f, 0.100f, 0.060f},  // foot_L
    {0.020f, -0.100f, 0.530f}, // thigh_R
    {0.010f, -0.100f, 0.100f}, // shin_R
    {0.150f, -0.100f, 0.060f}, // foot_R
}};

/** Per-bone girth multiplier - the "buffed" pass, in the rig's bone order.
 *  Each vertex is pushed away from its bone's axis in the two local directions
 *  perpendicular to it (local x and z) by this factor, so a limb grows thicker
 *  without its joints, its length or the skeleton moving a millimetre: the bind,
 *  the colliders and the ragdoll are all untouched. The torso and the arms carry
 *  the bulk; the neck, head and feet are left alone so the silhouette stays
 *  human. 1.0 means "no change". */
constexpr std::array<float, kBoneCount> kBulk = {{
    1.10f,  // pelvis - a wider base
    1.20f,  // chest - the shoulders lead the buff
    1.00f,  // neck
    1.00f,  // head
    1.26f,  // upper_arm_L - the biceps
    1.14f,  // forearm_L
    1.06f,  // hand_L
    1.26f,  // upper_arm_R
    1.14f,  // forearm_R
    1.06f,  // hand_R
    1.12f,  // thigh_L
    1.06f,  // shin_L
    1.00f,  // foot_L
    1.12f,  // thigh_R
    1.06f,  // shin_R
    1.00f,  // foot_R
}};

/** Which bones a material may bind to. Restricting the nearest-segment search
 *  this way is what stops a glove that happens to sit near a thigh - or a wide
 *  helmet near a shoulder - from being claimed by the wrong body. Classes that
 *  are not listed bind to every bone. */
uint32_t materialCandidates(const std::string& name) {
  const auto flag = [](int a, int b = -1, int c = -1, int d = -1, int e = -1, int f = -1) {
    uint32_t m = 0u;
    const int ids[6] = {a, b, c, d, e, f};
    for (const int id : ids) {
      if (id >= 0) m |= (1u << id);
    }
    return m;
  };
  if (name == "jersey_textured") {
    // The torso panel. It must never be claimed by an arm bone: the ribs sit
    // closer to the A-pose upper arm than to the chest, so a plain nearest-bone
    // bind hands the whole chest side to the shoulders, and the moment the
    // rider reaches for the bars the ribs swing away and tear a hole in him.
    // Only the sleeves (jersey_secondary) and their trim belong on the arms.
    return flag(kPelvis, kChest, kNeck);
  }
  if (name.rfind("jersey", 0) == 0) {  // the sleeves and their trim
    return flag(kPelvis, kChest, kNeck, kLeftUpperArm, kLeftForearm, kRightUpperArm) |
           flag(kRightForearm);
  }
  if (name.rfind("pants", 0) == 0) {
    return flag(kPelvis, kLeftThigh, kLeftShin, kRightThigh, kRightShin, kLeftFoot) |
           flag(kRightFoot);
  }
  if (name.rfind("shoe", 0) == 0) {
    return flag(kLeftFoot, kLeftShin, kRightFoot, kRightShin);
  }
  if (name.rfind("glove", 0) == 0) {
    return flag(kLeftHand, kLeftForearm, kRightHand, kRightForearm);
  }
  if (name.rfind("helmet", 0) == 0) {
    return flag(kHead, kNeck);
  }
  if (name.rfind("goggle", 0) == 0) {
    return flag(kHead);
  }
  if (name == "skin") {  // a bare neck, and any bare forearm a model may show
    return flag(kNeck, kHead, kLeftForearm, kLeftHand, kRightForearm, kRightHand);
  }
  return 0u;  // unknown material: allow every bone
}

/** Distance from a point to a segment, which is the whole of the binder. */
float pointSegmentDistance(const Vec3& p, const Vec3& a, const Vec3& b) {
  const Vec3 ab = b - a;
  const float len2 = dot(ab, ab);
  if (len2 < 1e-12f) return std::sqrt(dot(p - a, p - a));
  float t = dot(p - a, ab) / len2;
  t = t < 0.0f ? 0.0f : (t > 1.0f ? 1.0f : t);
  const Vec3 q{a.x + ab.x * t, a.y + ab.y * t, a.z + ab.z * t};
  return std::sqrt(dot(p - q, p - q));
}

// --- File helpers -----------------------------------------------------------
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

bool nextFloat(char*& s, float& out) {
  while (*s == ' ' || *s == '\t') ++s;
  if (*s == '\0' || *s == '\r' || *s == '\n') return false;
  char* end = nullptr;
  out = std::strtof(s, &end);
  if (end == s) return false;
  s = end;
  return true;
}

uint8_t toByte(float value) {
  const float scaled = std::round(value * 255.0f);
  if (scaled < 0.0f) return 0;
  if (scaled > 255.0f) return 255;
  return static_cast<uint8_t>(scaled);
}

/** Author colours are linear (the same convention glTF's baseColorFactor uses);
 *  the file stores sRGB bytes, exactly like the baked maps, so the runtime
 *  decode is the identical srgbToLinear() call. */
float linearToSrgb(float c) {
  if (c <= 0.0f) return 0.0f;
  if (c >= 1.0f) return 1.0f;
  return c <= 0.0031308f ? 12.92f * c : 1.055f * std::pow(c, 1.0f / 2.4f) - 0.055f;
}

// The report goes to its own stream, never by redirecting stdout: this library
// is loaded into PowerShell, and freopen() would rewire that whole process.
std::FILE* gReport = nullptr;

std::string trim(const std::string& s) {
  size_t a = 0;
  size_t b = s.size();
  while (a < b && (s[a] == ' ' || s[a] == '\t' || s[a] == '\r')) ++a;
  while (b > a && (s[b - 1] == ' ' || s[b - 1] == '\t' || s[b - 1] == '\r')) --b;
  return s.substr(a, b - a);
}

/** Splits "1/2/3" or "4//5" or "6" into its position and normal indices. */
void parseFaceIndex(const char* token, int& position, int& normal) {
  position = std::atoi(token);
  normal = 0;
  const char* slash = std::strchr(token, '/');
  if (slash != nullptr && slash[1] != '/' && slash[1] != '\0') {
    normal = std::atoi(slash + 1);
  }
}

}  // namespace

extern "C" __declspec(dllexport) int trails_bake_rider(const char* objPath, const char* outPath,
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

  std::fprintf(gReport, "bake_rider: %s -> %s\n", objPath, outPath);

  std::vector<char> file = readWholeFile(objPath);
  if (file.empty()) return giveUp("could not read the OBJ");

  // --- Parse the OBJ -------------------------------------------------------
  std::vector<Vec3> positions;
  std::vector<Vec3> normals;
  struct Material {
    std::string name;
    Vec3 kd{1.0f, 1.0f, 1.0f};
  };
  std::vector<Material> materials;
  std::vector<int> materialOf;         // per position index
  std::unordered_map<std::string, int> materialByName;
  std::string mtlName;

  struct Tri {
    int p[3] = {0, 0, 0};
    int n[3] = {0, 0, 0};
    int material = -1;
  };
  std::vector<Tri> triangles;

  const auto materialIndex = [&](const std::string& name) {
    const auto it = materialByName.find(name);
    if (it != materialByName.end()) return it->second;
    const int index = static_cast<int>(materials.size());
    Material m;
    m.name = name;
    materials.push_back(m);
    materialByName.emplace(name, index);
    return index;
  };

  {
    char* cursor = file.data();
    char* const end = file.data() + file.size();
    int currentMaterial = -1;
    while (cursor < end) {
      char* lineEnd = static_cast<char*>(std::memchr(cursor, '\n', static_cast<size_t>(end - cursor)));
      if (lineEnd == nullptr) lineEnd = end;
      const char saved = *lineEnd;
      *lineEnd = '\0';

      if (cursor[0] == 'v' && cursor[1] == ' ') {
        char* s = cursor + 1;
        Vec3 p;
        if (nextFloat(s, p.x) && nextFloat(s, p.y) && nextFloat(s, p.z)) {
          positions.push_back(p);
          materialOf.push_back(currentMaterial);
        }
      } else if (cursor[0] == 'v' && cursor[1] == 'n' && cursor[2] == ' ') {
        char* s = cursor + 2;
        Vec3 n;
        if (nextFloat(s, n.x) && nextFloat(s, n.y) && nextFloat(s, n.z)) normals.push_back(n);
      } else if (std::strncmp(cursor, "mtllib ", 7) == 0) {
        mtlName = trim(std::string(cursor + 7));
      } else if (std::strncmp(cursor, "usemtl ", 7) == 0) {
        currentMaterial = materialIndex(trim(std::string(cursor + 7)));
      } else if (cursor[0] == 'f' && cursor[1] == ' ') {
        char* s = cursor + 1;
        int pos[8] = {0};
        int nrm[8] = {0};
        int count = 0;
        while (count < 8) {
          while (*s == ' ' || *s == '\t') ++s;
          if (*s == '\0') break;
          char* token = s;
          while (*s != ' ' && *s != '\t' && *s != '\0') ++s;
          const char savedToken = *s;
          *s = '\0';
          parseFaceIndex(token, pos[count], nrm[count]);
          *s = savedToken;
          ++count;
        }
        // Fan-triangulate anything with three or more corners.
        for (int i = 1; i + 1 < count; ++i) {
          Tri t;
          t.p[0] = pos[0]; t.n[0] = nrm[0];
          t.p[1] = pos[i]; t.n[1] = nrm[i];
          t.p[2] = pos[i + 1]; t.n[2] = nrm[i + 1];
          t.material = currentMaterial;
          triangles.push_back(t);
          for (int k = 0; k < 3; ++k) {
            const int v = t.p[k] - 1;  // OBJ is 1-based
            if (v >= 0 && static_cast<size_t>(v) < materialOf.size()) materialOf[v] = currentMaterial;
          }
        }
      }

      *lineEnd = saved;
      cursor = lineEnd + 1;
    }
  }

  if (positions.empty()) return giveUp("the OBJ has no vertices");
  if (triangles.empty()) return giveUp("the OBJ has no faces");
  std::fprintf(gReport, "  %zu vertices, %zu normals, %zu triangles, %zu materials\n",
               positions.size(), normals.size(), triangles.size(), materials.size());

  // --- Parse the MTL the OBJ names -----------------------------------------
  if (!mtlName.empty()) {
    std::string path(objPath);
    const size_t slash = path.find_last_of("/\\");
    const std::string dir = slash == std::string::npos ? std::string() : path.substr(0, slash + 1);
    std::vector<char> mtl = readWholeFile((dir + mtlName).c_str());
    if (mtl.empty()) {
      std::fprintf(gReport, "  note: could not read %s, materials stay white\n", mtlName.c_str());
    } else {
      char* cursor = mtl.data();
      char* const end = mtl.data() + mtl.size();
      int current = -1;
      while (cursor < end) {
        char* lineEnd = static_cast<char*>(std::memchr(cursor, '\n', static_cast<size_t>(end - cursor)));
        if (lineEnd == nullptr) lineEnd = end;
        const char saved = *lineEnd;
        *lineEnd = '\0';
        if (std::strncmp(cursor, "newmtl ", 7) == 0) {
          current = materialIndex(trim(std::string(cursor + 7)));
        } else if (std::strncmp(cursor, "Kd ", 3) == 0 && current >= 0) {
          char* s = cursor + 2;
          float r = 1.0f;
          float g = 1.0f;
          float b = 1.0f;
          if (nextFloat(s, r) && nextFloat(s, g) && nextFloat(s, b)) {
            materials[static_cast<size_t>(current)].kd = Vec3{r, g, b};
          }
        }
        *lineEnd = saved;
        cursor = lineEnd + 1;
      }
      std::fprintf(gReport, "  materials from %s\n", mtlName.c_str());
    }
  }

  // --- Normalise the model onto the reference frame ------------------------
  float minX = positions[0].x, maxX = positions[0].x;
  float minY = positions[0].y, maxY = positions[0].y;
  float minZ = positions[0].z, maxZ = positions[0].z;
  for (const Vec3& p : positions) {
    minX = std::min(minX, p.x); maxX = std::max(maxX, p.x);
    minY = std::min(minY, p.y); maxY = std::max(maxY, p.y);
    minZ = std::min(minZ, p.z); maxZ = std::max(maxZ, p.z);
  }
  Vec3 offset{0.5f * (minX + maxX), 0.5f * (minY + maxY), minZ};
  float scale = (maxZ - minZ) / kReferenceHeight;
  scale = std::min(std::max(scale, 0.75f), 1.35f);  // guard against an outlier
  const auto fit = [&](const Vec3& p) {
    return Vec3{scale * (p.x - offset.x), scale * (p.y - offset.y), scale * (p.z - offset.z)};
  };
  std::fprintf(gReport, "  fit: scale %.4f, offset (%.3f, %.3f, %.3f); height %.3f m\n",
               static_cast<double>(scale), static_cast<double>(offset.x),
               static_cast<double>(offset.y), static_cast<double>(offset.z),
               static_cast<double>(maxZ - minZ));

  // The reference skeleton, fitted with the same similarity transform, then
  // carried into chassis space so the binder and the runtime speak the same one.
  std::array<Vec3, kBoneCount> proximalC;
  std::array<Vec3, kBoneCount> distalC;
  std::array<Mat3, kBoneCount> bindBasis;
  for (int b = 0; b < kBoneCount; ++b) {
    proximalC[static_cast<size_t>(b)] = toChassis(fit(kProximal[static_cast<size_t>(b)]));
    distalC[static_cast<size_t>(b)] = toChassis(fit(kDistal[static_cast<size_t>(b)]));
    const Vec3 dir = distalC[static_cast<size_t>(b)] - proximalC[static_cast<size_t>(b)];
    bindBasis[static_cast<size_t>(b)] =
        basisFromYAxis(dir, Vec3{0.0f, 0.0f, 1.0f});  // local +Z leans chassis-forward
  }

  // --- Bind every vertex to one bone, fattening as we go --------------------
  // The buff is written straight into the bind position, in the shared chassis
  // frame and exactly once per authored vertex. That is the whole trick: a
  // vertex on a seam is emitted into two bones' meshes, and a girth applied
  // inside each bone's own local frame would put the two copies in different
  // places and tear the surface open. Displacing the shared vertex once,
  // radially about the single bone it binds to, keeps every copy identical, so
  // all sixteen meshes stay welded.
  std::vector<Vec3> chassisPos(positions.size());
  std::vector<int> boneOf(positions.size(), kPelvis);
  std::array<size_t, kBoneCount> vertsPerBone{};
  for (size_t i = 0; i < positions.size(); ++i) {
    const Vec3 p = toChassis(fit(positions[i]));
    uint32_t candidates = 0u;
    const int material = materialOf[i];
    if (material >= 0) candidates = materialCandidates(materials[static_cast<size_t>(material)].name);
    float best = 1e30f;
    int bestBone = kPelvis;
    for (int b = 0; b < kBoneCount; ++b) {
      if (candidates != 0u && (candidates & (1u << b)) == 0u) continue;
      const float d = pointSegmentDistance(p, proximalC[static_cast<size_t>(b)],
                                           distalC[static_cast<size_t>(b)]);
      if (d < best) {
        best = d;
        bestBone = b;
      }
    }
    boneOf[i] = bestBone;
    ++vertsPerBone[static_cast<size_t>(bestBone)];

    // Fatten the limb about its own bone's axis: only the part of the vertex
    // perpendicular to the bone grows, so the joints and the bone lengths are
    // untouched - the skeleton, the colliders and the ragdoll never see the
    // extra bulk. A radial scale leaves a limb's surface normals pointing the
    // same way, so the authored normals stay correct and are not re-derived.
    const float bulk = kBulk[static_cast<size_t>(bestBone)];
    const Vec3 a = proximalC[static_cast<size_t>(bestBone)];
    const Vec3 axis = normalize(distalC[static_cast<size_t>(bestBone)] - a);
    const Vec3 rel = p - a;
    const Vec3 along = axis * dot(rel, axis);
    const Vec3 radial = rel - along;  // perpendicular to the bone axis
    chassisPos[i] = a + along + radial * bulk;
  }
  for (int b = 0; b < kBoneCount; ++b) {
    std::fprintf(gReport, "  bone %-12d %6zu vertices\n", b, vertsPerBone[static_cast<size_t>(b)]);
  }
  const bool everyBoneUsed = std::all_of(vertsPerBone.begin(), vertsPerBone.end(),
                                         [](size_t n) { return n > 0; });
  if (!everyBoneUsed) return giveUp("a bone got no vertices - the bind would leave a body empty");

  // --- Skin, then write ----------------------------------------------------
  // Vertices are emitted per triangle so a face can never straddle two bones:
  // a shared authored vertex that two limbs both use is duplicated, which is
  // exactly what rigid skinning does at a seam. Deduplicated on
  // (position index, bone) - the OBJ's 1:1:1 indices guarantee a vertex has one
  // normal, so those two keys identify everything.
  std::vector<RiderVertex> outVertices;
  std::vector<uint16_t> outIndices;
  std::unordered_map<uint64_t, uint32_t> dedup;
  outVertices.reserve(positions.size() * 2);
  outIndices.reserve(triangles.size() * 3);

  bool indexOverflow = false;
  for (const Tri& tri : triangles) {
    const int bone = boneOf[static_cast<size_t>(tri.p[0] - 1)];
    const Mat3& basis = bindBasis[static_cast<size_t>(bone)];
    const Vec3 base = proximalC[static_cast<size_t>(bone)];
    const Vec3 kd = (tri.material >= 0) ? materials[static_cast<size_t>(tri.material)].kd
                                        : Vec3{1.0f, 1.0f, 1.0f};
    // MTL Kd values in the authored biker pack are already sRGB (e.g. skin
    // 0.85,0.65,0.51; forest green 0.12,0.34,0.19). Passing them through
    // linearToSrgb() double-encoded them into chalky pastels. Store them
    // straight as sRGB bytes so the runtime's srgbToLinear() decodes the true
    // rich colours.
    const uint8_t r = toByte(kd.x);
    const uint8_t g = toByte(kd.y);
    const uint8_t b = toByte(kd.z);

    // A face normal is the fallback when the OBJ carries none for a corner.
    // Built in the chassis frame from the fattened corners, then carried into
    // the bone's frame exactly like the authored normals below.
    Vec3 faceNormal{0.0f, 1.0f, 0.0f};
    {
      const Vec3 a = chassisPos[static_cast<size_t>(tri.p[0] - 1)];
      const Vec3 bb = chassisPos[static_cast<size_t>(tri.p[1] - 1)];
      const Vec3 c = chassisPos[static_cast<size_t>(tri.p[2] - 1)];
      faceNormal = toLocal(basis, normalize(cross(bb - a, c - a)));
    }

    for (int k = 0; k < 3; ++k) {
      const int pi = tri.p[k] - 1;
      if (pi < 0 || static_cast<size_t>(pi) >= positions.size()) return giveUp("a face index is out of range");
      const uint64_t key = (static_cast<uint64_t>(static_cast<uint32_t>(pi)) << 8) |
                           static_cast<uint64_t>(static_cast<uint32_t>(bone));
      const auto found = dedup.find(key);
      if (found != dedup.end()) {
        outIndices.push_back(static_cast<uint16_t>(found->second));
        continue;
      }

      const Vec3 world = chassisPos[static_cast<size_t>(pi)] - base;
      const Vec3 local = toLocal(basis, world);

      Vec3 normal = faceNormal;
      const int ni = tri.n[k] - 1;
      if (ni >= 0 && static_cast<size_t>(ni) < normals.size()) {
        normal = toLocal(basis, toChassis(normals[static_cast<size_t>(ni)]));
      }

      RiderVertex vertex;
      vertex.px = local.x;
      vertex.py = local.y;
      vertex.pz = local.z;
      vertex.nx = normal.x;
      vertex.ny = normal.y;
      vertex.nz = normal.z;
      vertex.r = r;
      vertex.g = g;
      vertex.b = b;
      vertex.bone = static_cast<uint8_t>(bone);
      const uint32_t index = static_cast<uint32_t>(outVertices.size());
      if (index > 0xFFFFu) indexOverflow = true;
      outVertices.push_back(vertex);
      dedup.emplace(key, index);
      outIndices.push_back(static_cast<uint16_t>(index));
    }
  }
  if (indexOverflow) return giveUp("more than 65535 skinned vertices; the RDR1 index is 16-bit");
  std::fprintf(gReport, "  skinned to %zu vertices, %zu triangles\n", outVertices.size(),
               outIndices.size() / 3);

  RiderHeader header{};
  std::memcpy(header.magic, trails::mapfmt::kMagicRider, 4);
  header.vertexCount = static_cast<uint32_t>(outVertices.size());
  header.indexCount = static_cast<uint32_t>(outIndices.size());

  std::FILE* out = std::fopen(outPath, "wb");
  if (out == nullptr) return giveUp("could not open the output for writing");
  std::fwrite(&header, sizeof(header), 1, out);
  std::fwrite(outVertices.data(), sizeof(RiderVertex), outVertices.size(), out);
  std::fwrite(outIndices.data(), sizeof(uint16_t), outIndices.size(), out);
  std::fclose(out);

  const size_t bytes = sizeof(header) + outVertices.size() * sizeof(RiderVertex) +
                       outIndices.size() * sizeof(uint16_t);
  std::fprintf(gReport, "wrote %s: %.2f MB\n", outPath,
               static_cast<double>(bytes) / (1024.0 * 1024.0));
  std::fprintf(gReport, "PASSED\n");
  std::fflush(gReport);
  if (gReport != stdout) std::fclose(gReport);
  gReport = nullptr;
  return 0;
}
