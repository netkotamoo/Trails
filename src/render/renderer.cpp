#include "render/renderer.hpp"

#include <cmath>
#include <cstdio>

#include <glm/gtc/matrix_transform.hpp>

#include "core/config.hpp"
#include "world/environment.hpp"

namespace trails {
namespace {

// ---------------------------------------------------------------------------
// Shaders
// ---------------------------------------------------------------------------

const char* kLitVertex = R"GLSL(#version 330 core
layout(location = 0) in vec3 aPosition;
layout(location = 1) in vec3 aColor;
layout(location = 2) in vec3 aNormal;

uniform mat4 uViewProjection;
uniform mat4 uModel;

out vec3 vWorldPos;
out vec3 vColor;
out vec3 vNormal;

void main() {
  vec4 world = uModel * vec4(aPosition, 1.0);
  vWorldPos = world.xyz;
  vColor = aColor;
  vNormal = mat3(uModel) * aNormal;  // every model here is rigid: no inverse-transpose needed
  gl_Position = uViewProjection * world;
}
)GLSL";

const char* kLitFragment = R"GLSL(#version 330 core
in vec3 vWorldPos;
in vec3 vColor;
in vec3 vNormal;
out vec4 fragColor;

uniform mat4 uLightSpace;
uniform sampler2D uShadowMap;
uniform vec2 uShadowTexel;
uniform int uShadowMode;  // 0 = off (potato/low), 1 = 1-tap (medium), 2 = 9-tap PCF (high)
uniform int uFastShade;   // 1 = skip specular/rim math on potato preset

uniform vec3 uSunDirection;
uniform vec3 uSunColor;
uniform float uSunIntensity;
uniform vec3 uHemiSky;
uniform vec3 uHemiGround;
uniform float uHemiIntensity;

uniform float uSpecular;
uniform float uGloss;

/** Grazing-angle silhouette highlight. uRim = 0 switches it off, which is the
 *  default for the world; only the rider dials it up, so the terrain and props
 *  keep their pure-Lambert look and never gain a glow. */
uniform float uRim;
uniform vec3 uRimColor;

uniform vec3 uFogColor;
uniform float uFogNear;
uniform float uFogFar;
uniform vec3 uCameraPos;

/** 1 = solid. Anything lower dissolves the surface into the haze. */
uniform float uOpacity;

const float PI = 3.14159265359;

float shadowFactor(vec3 worldPos, float ndl) {
  if (uShadowMode == 0) return 1.0;
  vec4 lp = uLightSpace * vec4(worldPos, 1.0);
  vec3 proj = lp.xyz / lp.w * 0.5 + 0.5;
  if (proj.z > 1.0 || proj.x < 0.0 || proj.x > 1.0 || proj.y < 0.0 || proj.y > 1.0) {
    return 1.0;  // outside the shadow box: treat as lit
  }
  float bias = max(0.0009 * (1.0 - ndl), 0.00012);
  if (uShadowMode == 1) {
    float d = texture(uShadowMap, proj.xy).r;
    return (proj.z - bias) > d ? 0.15 : 1.0;
  }
  float sum = 0.0;
  for (int y = -1; y <= 1; ++y) {
    for (int x = -1; x <= 1; ++x) {
      float d = texture(uShadowMap, proj.xy + vec2(float(x), float(y)) * uShadowTexel).r;
      sum += (proj.z - bias) > d ? 0.0 : 1.0;
    }
  }
  return sum / 9.0;
}

// Interpolated vertex normal, flipped to face the camera. The flip keeps the
// look of the old screen-space normal on props whose winding we do not control,
// and is a no-op on the up-facing terrain.
vec3 surfaceNormal(vec3 worldPos) {
  vec3 n = normalize(vNormal);
  if (dot(n, uCameraPos - worldPos) < 0.0) n = -n;
  return n;
}

vec3 rrtAndOdtFit(vec3 v) {
  vec3 a = v * (v + 0.0245786) - 0.000090537;
  vec3 b = v * (0.983729 * v + 0.4329510) + 0.238081;
  return a / b;
}

vec3 acesFilmic(vec3 color) {
  const mat3 inputMat = mat3(
    vec3(0.59719, 0.07600, 0.02840),
    vec3(0.35458, 0.90834, 0.13383),
    vec3(0.04823, 0.01566, 0.83777));
  const mat3 outputMat = mat3(
    vec3( 1.60475, -0.10208, -0.00327),
    vec3(-0.53108,  1.10813, -0.07276),
    vec3(-0.07367, -0.00605,  1.07602));
  color *= 1.05 / 0.6;  // exposure / 0.6
  color = inputMat * color;
  color = rrtAndOdtFit(color);
  color = outputMat * color;
  return clamp(color, 0.0, 1.0);
}

vec3 linearToSrgb(vec3 c) {
  return mix(pow(c, vec3(0.41666)) * 1.055 - 0.055, c * 12.92,
             vec3(lessThanEqual(c, vec3(0.0031308))));
}

void main() {
  vec3 n = surfaceNormal(vWorldPos);

  float ndl = max(dot(n, -uSunDirection), 0.0);
  float visibility = shadowFactor(vWorldPos, ndl);

  // Three.js irradiance convention: light colour already carries intensity.
  vec3 irradiance = uSunColor * uSunIntensity * ndl * visibility +
                    mix(uHemiGround, uHemiSky, 0.5 + 0.5 * n.y) * uHemiIntensity;

  vec3 color = vColor * irradiance / PI;

  if (uFastShade == 0) {
    vec3 viewDir = normalize(uCameraPos - vWorldPos);
    vec3 halfDir = normalize(viewDir - uSunDirection);
    float spec = pow(max(dot(n, halfDir), 0.0), uGloss) * uSpecular * visibility;
    color += uSunColor * uSunIntensity * spec;

    float rim = pow(1.0 - max(dot(n, viewDir), 0.0), 3.0) * uRim;
    color += uRimColor * rim;
  }

  float viewDepth = length(vWorldPos - uCameraPos);
  float fogFactor = smoothstep(uFogNear, uFogFar, viewDepth);
  color = mix(color, uFogColor, fogFactor);

  // Fading to the haze needs no blending pass and never sorts wrongly, which is
  // all the crash fade-out has to do.
  color = mix(uFogColor, color, uOpacity);

  fragColor = vec4(linearToSrgb(acesFilmic(color)), 1.0);
}
)GLSL";

const char* kDepthVertex = R"GLSL(#version 330 core
layout(location = 0) in vec3 aPosition;
uniform mat4 uLightSpace;
uniform mat4 uModel;
void main() { gl_Position = uLightSpace * uModel * vec4(aPosition, 1.0); }
)GLSL";

const char* kDepthFragment = R"GLSL(#version 330 core
void main() {}
)GLSL";

const char* kSkyVertex = R"GLSL(#version 330 core
out vec2 vNdc;
void main() {
  vec2 p = vec2(float((gl_VertexID << 1) & 2), float(gl_VertexID & 2));
  vNdc = p * 2.0 - 1.0;
  gl_Position = vec4(vNdc, 1.0, 1.0);
}
)GLSL";

const char* kSkyFragment = R"GLSL(#version 330 core
in vec2 vNdc;
out vec4 fragColor;

uniform mat4 uInvViewProjection;
uniform vec3 uHorizon;
uniform vec3 uMid;
uniform vec3 uZenith;

vec3 rrtAndOdtFit(vec3 v) {
  vec3 a = v * (v + 0.0245786) - 0.000090537;
  vec3 b = v * (0.983729 * v + 0.4329510) + 0.238081;
  return a / b;
}

vec3 acesFilmic(vec3 color) {
  const mat3 inputMat = mat3(
    vec3(0.59719, 0.07600, 0.02840),
    vec3(0.35458, 0.90834, 0.13383),
    vec3(0.04823, 0.01566, 0.83777));
  const mat3 outputMat = mat3(
    vec3( 1.60475, -0.10208, -0.00327),
    vec3(-0.53108,  1.10813, -0.07276),
    vec3(-0.07367, -0.00605,  1.07602));
  color *= 1.05 / 0.6;
  color = inputMat * color;
  color = rrtAndOdtFit(color);
  color = outputMat * color;
  return clamp(color, 0.0, 1.0);
}

vec3 linearToSrgb(vec3 c) {
  return mix(pow(c, vec3(0.41666)) * 1.055 - 0.055, c * 12.92,
             vec3(lessThanEqual(c, vec3(0.0031308))));
}

void main() {
  vec4 near = uInvViewProjection * vec4(vNdc, -1.0, 1.0);
  vec4 far = uInvViewProjection * vec4(vNdc, 1.0, 1.0);
  vec3 dir = normalize(far.xyz / far.w - near.xyz / near.w);

  float t = clamp(dir.y, -1.0, 1.0);
  vec3 color = mix(uHorizon, uMid, smoothstep(0.0, 0.42, t));
  color = mix(color, uZenith, smoothstep(0.42, 0.95, t));
  color = mix(color, uHorizon, smoothstep(0.0, -0.28, t));  // haze under the horizon

  fragColor = vec4(linearToSrgb(acesFilmic(color)), 1.0);
}
)GLSL";

}  // namespace

// ---------------------------------------------------------------------------
// Renderer
// ---------------------------------------------------------------------------

const char* graphicsPresetLabel(GraphicsPreset preset) {
  switch (preset) {
    case GraphicsPreset::kPotato: return "POTATO";
    case GraphicsPreset::kLow:    return "LOW";
    case GraphicsPreset::kMedium: return "MEDIUM";
    case GraphicsPreset::kHigh:   return "HIGH";
    case GraphicsPreset::kCount:  break;
  }
  return "LOW";
}

float Renderer::particleScale() const {
  switch (preset_) {
    case GraphicsPreset::kPotato: return 0.25f;
    case GraphicsPreset::kLow:    return 0.50f;
    case GraphicsPreset::kMedium: return 0.80f;
    case GraphicsPreset::kHigh:   return 1.00f;
    case GraphicsPreset::kCount:  break;
  }
  return 0.50f;
}

void Renderer::setGraphicsPreset(GraphicsPreset preset) {
  preset_ = preset;
  if (preset_ == GraphicsPreset::kHigh) {
    glEnable(GL_MULTISAMPLE);
  } else {
    glDisable(GL_MULTISAMPLE);
  }

  const int targetShadow = (preset_ == GraphicsPreset::kHigh) ? render::kShadowSize : 1024;
  if (shadowTex_ != 0 && targetShadow != shadowSize_) {
    shadowSize_ = targetShadow;
    glBindTexture(GL_TEXTURE_2D, shadowTex_);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT24, shadowSize_, shadowSize_, 0,
                 GL_DEPTH_COMPONENT, GL_FLOAT, nullptr);
    glBindTexture(GL_TEXTURE_2D, 0);
  }
}

bool Renderer::init() {
  if (!lit_.build(kLitVertex, kLitFragment, "lit") ||
      !depth_.build(kDepthVertex, kDepthFragment, "depth") ||
      !sky_.build(kSkyVertex, kSkyFragment, "sky")) {
    return false;
  }

  glGenVertexArrays(1, &emptyVao_);  // core profile needs a VAO bound for the sky

  shadowSize_ = (preset_ == GraphicsPreset::kHigh) ? render::kShadowSize : 1024;
  glGenTextures(1, &shadowTex_);
  glBindTexture(GL_TEXTURE_2D, shadowTex_);
  glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT24, shadowSize_,
               shadowSize_, 0, GL_DEPTH_COMPONENT, GL_FLOAT, nullptr);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_BORDER);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_BORDER);
  const float border[4] = {1.0f, 1.0f, 1.0f, 1.0f};
  glTexParameterfv(GL_TEXTURE_2D, GL_TEXTURE_BORDER_COLOR, border);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_COMPARE_MODE, GL_NONE);
  glBindTexture(GL_TEXTURE_2D, 0);

  glGenFramebuffers(1, &shadowFbo_);
  glBindFramebuffer(GL_FRAMEBUFFER, shadowFbo_);
  glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, shadowTex_, 0);
  glDrawBuffer(GL_NONE);
  glReadBuffer(GL_NONE);
  const GLenum status = glCheckFramebufferStatus(GL_FRAMEBUFFER);
  glBindFramebuffer(GL_FRAMEBUFFER, 0);
  if (status != GL_FRAMEBUFFER_COMPLETE) {
    std::fprintf(stderr, "[renderer] shadow framebuffer incomplete (0x%04X)\n",
                 static_cast<unsigned>(status));
    return false;
  }

  glEnable(GL_DEPTH_TEST);
  glDepthFunc(GL_LESS);
  glEnable(GL_CULL_FACE);
  glCullFace(GL_BACK);
  glFrontFace(GL_CCW);
  if (preset_ == GraphicsPreset::kHigh) {
    glEnable(GL_MULTISAMPLE);
  } else {
    glDisable(GL_MULTISAMPLE);
  }
  return true;
}

void Renderer::shutdown() {
  if (shadowFbo_ != 0) glDeleteFramebuffers(1, &shadowFbo_);
  if (shadowTex_ != 0) {
    const GLuint tex = shadowTex_;
    glDeleteTextures(1, &tex);
  }
  if (emptyVao_ != 0) glDeleteVertexArrays(1, &emptyVao_);
  shadowFbo_ = shadowTex_ = emptyVao_ = 0;
  lit_.destroy();
  depth_.destroy();
  sky_.destroy();
}

void Renderer::setViewport(int width, int height) {
  width_ = width;
  height_ = height;
  glViewport(0, 0, width, height);
}

glm::mat4 Renderer::computeLightSpace(const glm::vec3& focus) const {
  const glm::vec3 dir = environment::sunDirection();  // travel direction
  const glm::vec3 up = std::abs(dir.y) > 0.99f ? glm::vec3(0.0f, 0.0f, 1.0f)
                                               : glm::vec3(0.0f, 1.0f, 0.0f);

  // Snap the focus to shadow-map texels so the map does not shimmer as the
  // bike moves along the hill.
  const glm::vec3 t1 = glm::normalize(glm::cross(dir, up));
  const glm::vec3 t2 = glm::normalize(glm::cross(dir, t1));
  const float texel = (2.0f * render::kShadowExtent) / static_cast<float>(shadowSize_);
  glm::vec3 snapped = focus;
  const auto snapAxis = [&](const glm::vec3& axis) {
    const float d = glm::dot(snapped, axis);
    snapped -= axis * (d - std::floor(d / texel) * texel);
  };
  snapAxis(t1);
  snapAxis(t2);

  const glm::vec3 eye = snapped - dir * render::kShadowDistance;
  const glm::mat4 view = glm::lookAt(eye, snapped, up);
  const float e = render::kShadowExtent;
  const glm::mat4 projection =
      glm::ortho(-e, e, -e, e, render::kShadowNear, render::kShadowFar);
  return projection * view;
}

void Renderer::beginShadowPass(const glm::vec3& focus) {
  if (preset_ < GraphicsPreset::kMedium) return;
  lightSpace_ = computeLightSpace(focus);
  glBindFramebuffer(GL_FRAMEBUFFER, shadowFbo_);
  glViewport(0, 0, shadowSize_, shadowSize_);
  glClear(GL_DEPTH_BUFFER_BIT);

  // Front-face culling pushes the acne to the far side of every surface.
  glCullFace(GL_FRONT);
  glEnable(GL_POLYGON_OFFSET_FILL);
  glPolygonOffset(2.0f, 4.0f);

  depth_.bind();
  depth_.set("uLightSpace", lightSpace_);
}

void Renderer::drawShadowCaster(const Mesh& mesh, const glm::mat4& model) {
  if (preset_ < GraphicsPreset::kMedium) return;
  depth_.set("uModel", model);
  mesh.draw();
}

void Renderer::endShadowPass() {
  if (preset_ < GraphicsPreset::kMedium) return;
  glDisable(GL_POLYGON_OFFSET_FILL);
  glCullFace(GL_BACK);
  glBindFramebuffer(GL_FRAMEBUFFER, 0);
  glViewport(0, 0, width_, height_);
}

void Renderer::beginFrame(const CameraView& camera) {
  camera_ = camera;

  const glm::vec3 fog = environment::fogColor();
  glViewport(0, 0, width_, height_);
  glClearColor(fog.r, fog.g, fog.b, 1.0f);
  glClearDepth(1.0);
  glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

  // --- Sky (drawn first, no depth interaction at all) ---
  glDisable(GL_DEPTH_TEST);
  glDepthMask(GL_FALSE);
  glDisable(GL_CULL_FACE);
  sky_.bind();
  sky_.set("uInvViewProjection", glm::inverse(camera.projection * camera.view));
  sky_.set("uHorizon", environment::skyHorizonColor());
  sky_.set("uMid", environment::skyMidColor());
  sky_.set("uZenith", environment::skyZenithColor());
  glBindVertexArray(emptyVao_);
  glDrawArrays(GL_TRIANGLES, 0, 3);
  glBindVertexArray(0);
  glEnable(GL_CULL_FACE);
  glDepthMask(GL_TRUE);
  glEnable(GL_DEPTH_TEST);

  // --- Lit pass ---
  lit_.bind();
  lit_.set("uViewProjection", camera.projection * camera.view);
  lit_.set("uLightSpace", lightSpace_);
  lit_.set("uCameraPos", camera.position);
  lit_.set("uSunDirection", environment::sunDirection());
  lit_.set("uSunColor", environment::sunColor());
  lit_.set("uSunIntensity", environment::sunIntensity());
  lit_.set("uHemiSky", environment::hemiSkyColor());
  lit_.set("uHemiGround", environment::hemiGroundColor());
  lit_.set("uHemiIntensity", environment::hemiIntensity());
  lit_.set("uSpecular", specular_);
  lit_.set("uGloss", gloss_);
  lit_.set("uRim", rim_);
  lit_.set("uRimColor", environment::hemiSkyColor());
  const int shadowMode = (preset_ == GraphicsPreset::kHigh)     ? 2
                         : (preset_ == GraphicsPreset::kMedium) ? 1
                                                                : 0;
  const int fastShade = (preset_ == GraphicsPreset::kPotato) ? 1 : 0;
  const float fogNear = (preset_ == GraphicsPreset::kPotato) ? 90.0f
                        : (preset_ == GraphicsPreset::kLow)  ? 115.0f
                                                             : environment::fogNear();
  const float fogFar = (preset_ == GraphicsPreset::kPotato)   ? 340.0f
                       : (preset_ == GraphicsPreset::kLow)    ? 480.0f
                       : (preset_ == GraphicsPreset::kMedium) ? 680.0f
                                                              : environment::fogFar();
  lit_.set("uFogColor", fog);
  lit_.set("uFogNear", fogNear);
  lit_.set("uFogFar", fogFar);
  lit_.set("uShadowMode", shadowMode);
  lit_.set("uFastShade", fastShade);
  lit_.set("uShadowTexel",
           glm::vec2(1.0f / static_cast<float>(shadowSize_),
                     1.0f / static_cast<float>(shadowSize_)));

  glActiveTexture(GL_TEXTURE0);
  glBindTexture(GL_TEXTURE_2D, shadowTex_);
  lit_.set("uShadowMap", 0);
}

void Renderer::drawMesh(const Mesh& mesh, const glm::mat4& model, float opacity,
                        float specular, float gloss, float rim) {
  lit_.set("uModel", model);
  lit_.set("uOpacity", opacity);
  // kGlobalSpecular (negative) means "keep the Renderer's default for this mesh".
  lit_.set("uSpecular", specular >= 0.0f ? specular : specular_);
  lit_.set("uGloss", gloss >= 0.0f ? gloss : gloss_);
  // Always written (never left stale from the previous draw): the world's
  // default is the zero rim that beginFrame() set.
  lit_.set("uRim", rim >= 0.0f ? rim : rim_);
  mesh.draw();
}

void Renderer::endFrame() {
  glBindTexture(GL_TEXTURE_2D, 0);
  glUseProgram(0);
}

}  // namespace trails
