#include "world/environment.hpp"

#include "core/config.hpp"
#include "core/math_utils.hpp"

namespace trails::environment {

glm::vec3 sunDirection() {
  // Key light placed up and behind the rider's left shoulder, aimed at the hill.
  return glm::normalize(glm::vec3(170.0f, -240.0f, 160.0f));
}

glm::vec3 sunColor() { return math::hexToLinear(0xfff2dd); }
float sunIntensity() { return 2.8f; }

glm::vec3 hemiSkyColor() { return math::hexToLinear(0xb7c8d6); }
glm::vec3 hemiGroundColor() { return math::hexToLinear(0x6b6250); }
float hemiIntensity() { return 1.2f; }

glm::vec3 fogColor() { return math::hexToLinear(0xb9c3c4); }
float fogNear() { return render::kFogNear; }
float fogFar() { return render::kFogFar; }

glm::vec3 skyHorizonColor() { return fogColor(); }
glm::vec3 skyMidColor() { return math::hexToLinear(0xa9bcc2); }
glm::vec3 skyZenithColor() { return math::hexToLinear(0x6f93b4); }

}  // namespace trails::environment
