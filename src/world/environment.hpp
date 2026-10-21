#pragma once
#include <glm/glm.hpp>

namespace trails::environment {

/** Direction the sunlight travels (normalised), matching the brief's key light. */
glm::vec3 sunDirection();

glm::vec3 sunColor();
float sunIntensity();

glm::vec3 hemiSkyColor();
glm::vec3 hemiGroundColor();
float hemiIntensity();

/** Distance fog. The sky's horizon sits on this colour so there is no seam. */
glm::vec3 fogColor();
float fogNear();
float fogFar();

/** Vertical gradient stops for the sky dome, in linear space. */
glm::vec3 skyHorizonColor();
glm::vec3 skyMidColor();
glm::vec3 skyZenithColor();

}  // namespace trails::environment
