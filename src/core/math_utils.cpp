#include "core/math_utils.hpp"

#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>

namespace trails::math {

glm::quat quatFromBasis(const glm::vec3& forward, const glm::vec3& up) {
  glm::vec3 f = glm::normalize(forward);
  glm::vec3 u = glm::normalize(up);
  // Local +X = cross(up, forward), which is what makes (X, Y, Z) a proper
  // right-handed basis (X cross Y = Z). Using cross(forward, up) here would
  // mirror the basis and quat_cast would hand back garbage.
  glm::vec3 r = glm::cross(u, f);
  if (glm::dot(r, r) < 1e-8f) {
    // Degenerate: pick any perpendicular axis.
    r = glm::cross(glm::vec3(0.0f, 0.0f, 1.0f), f);
    if (glm::dot(r, r) < 1e-8f) r = glm::cross(glm::vec3(1.0f, 0.0f, 0.0f), f);
  }
  r = glm::normalize(r);
  u = glm::cross(f, r);  // re-orthogonalise
  const glm::mat3 m(r, u, f);  // columns: local +X, +Y (up), +Z (forward)
  return glm::normalize(glm::quat_cast(m));
}

float hash2(int ix, int iz) {
  // Bit-exact port of the JS reference (Math.imul == 32-bit wrapping multiply).
  uint32_t h = static_cast<uint32_t>(ix) * 374761393u ^
               static_cast<uint32_t>(iz) * 668265263u;
  h = (h ^ (h >> 13)) * 1274126177u;
  h ^= h >> 16;
  return static_cast<float>(h) / 4294967296.0f;
}

float valueNoise(float x, float z) {
  const int x0 = static_cast<int>(std::floor(x));
  const int z0 = static_cast<int>(std::floor(z));
  const float fx = x - static_cast<float>(x0);
  const float fz = z - static_cast<float>(z0);
  const float ux = fx * fx * (3.0f - 2.0f * fx);
  const float uz = fz * fz * (3.0f - 2.0f * fz);

  const float a = hash2(x0, z0);
  const float b = hash2(x0 + 1, z0);
  const float c = hash2(x0, z0 + 1);
  const float d = hash2(x0 + 1, z0 + 1);

  return lerp(lerp(a, b, ux), lerp(c, d, ux), uz) * 2.0f - 1.0f;
}

float fbm(float x, float z, int octaves) {
  float sum = 0.0f;
  float norm = 0.0f;
  float amp = 1.0f;
  float freq = 1.0f;
  for (int i = 0; i < octaves; ++i) {
    sum += amp * valueNoise(x * freq, z * freq);
    norm += amp;
    amp *= 0.5f;
    freq *= 2.03f;
  }
  return sum / norm;
}

glm::vec3 srgbToLinear(const glm::vec3& c) {
  glm::vec3 out;
  for (int i = 0; i < 3; ++i) {
    out[i] = c[i] < 0.04045f ? c[i] * 0.0773993808f
                             : std::pow(c[i] * 0.9478672986f + 0.0521327014f, 2.4f);
  }
  return out;
}

glm::vec3 hexToLinear(unsigned int rgbHex) {
  const glm::vec3 srgb(static_cast<float>((rgbHex >> 16) & 0xFF) / 255.0f,
                       static_cast<float>((rgbHex >> 8) & 0xFF) / 255.0f,
                       static_cast<float>(rgbHex & 0xFF) / 255.0f);
  return srgbToLinear(srgb);
}

}  // namespace trails::math
