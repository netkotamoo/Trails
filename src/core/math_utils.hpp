#pragma once
#include <cmath>
#include <cstdint>

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

namespace trails::math {

inline constexpr float kPi = 3.14159265358979323846f;

inline float clamp(float v, float lo, float hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}
inline float clamp01(float v) { return clamp(v, 0.0f, 1.0f); }

inline float lerp(float a, float b, float t) { return a + (b - a) * t; }

inline float smoothstep(float edge0, float edge1, float x) {
  const float t = clamp01((x - edge0) / (edge1 - edge0));
  return t * t * (3.0f - 2.0f * t);
}

/** Framerate independent exponential smoothing. `rate` is in 1/seconds. */
inline float damp(float current, float target, float rate, float dt) {
  const float t = 1.0f - std::exp(-rate * dt);
  return current + (target - current) * t;
}
inline glm::vec3 damp(const glm::vec3& current, const glm::vec3& target, float rate,
                      float dt) {
  const float t = 1.0f - std::exp(-rate * dt);
  return current + (target - current) * t;
}

/** Signed angle between two directions on the XZ plane, in radians. */
inline float signedAngleXZ(const glm::vec2& from, const glm::vec2& to) {
  return std::atan2(from.x * to.y - from.y * to.x, glm::dot(from, to));
}

/** Builds a rotation whose local +X is `right`, +Y is `up` and +Z is `forward`. */
glm::quat quatFromBasis(const glm::vec3& forward, const glm::vec3& up);

// --- Deterministic noise ----------------------------------------------------
// Ported one-to-one from the TypeScript prototype so the hillside the player
// learns in Milestone 1 is exactly the hillside in the C++ build.
float hash2(int ix, int iz);
float valueNoise(float x, float z);
float fbm(float x, float z, int octaves);

// --- Colour ----------------------------------------------------------------
glm::vec3 srgbToLinear(const glm::vec3& c);
glm::vec3 hexToLinear(unsigned int rgbHex);

}  // namespace trails::math
