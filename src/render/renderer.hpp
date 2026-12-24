#pragma once
#include <glm/glm.hpp>

#include "render/gl_core.hpp"
#include "render/mesh.hpp"
#include "render/shader.hpp"

namespace trails {

struct CameraView {
  glm::mat4 view{1.0f};
  glm::mat4 projection{1.0f};
  glm::vec3 position{0.0f};
};

/**
 * Graphics quality presets, tailored so Trails runs smoothly even on very
 * low-end laptops and integrated GPUs.
 *   kPotato - shadows off, MSAA off, fast flat fog/Lambert, minimal particles.
 *   kLow    - shadows off, MSAA off, shorter fog, lighter particles (default).
 *   kMedium - 1024 shadow map (1-tap), MSAA off, balanced fog & particles.
 *   kHigh   - 2048 shadow map (9-tap PCF), MSAA on, full fog & particles.
 */
enum class GraphicsPreset : int {
  kPotato = 0,
  kLow = 1,
  kMedium = 2,
  kHigh = 3,
  kCount = 4,
};

const char* graphicsPresetLabel(GraphicsPreset preset);

/**
 * Owns the shaders and the shadow map. Deliberately knows nothing about the
 * game: hand it meshes and matrices and it draws them.
 */
class Renderer {
 public:
  /**
   * Default strength of the world shader's Blinn-Phong specular lobe, and the
   * gloss exponent that shapes it. Modest on purpose: 0.18 gives every piece of
   * geometry a subtle sheen - the aluminium frame, rims and bars stop reading as
   * flat plastic and the rider gains an edge highlight against the haze - while
   * staying well clear of a wet, over-shiny look. A brighter, tighter per-part
   * value can be dialled in later through drawMesh()'s specular/gloss arguments.
   */
  static constexpr float kDefaultSpecular = 0.18f;
  static constexpr float kDefaultGloss    = 48.0f;
  /**
   * Strength of the lit shader's grazing-angle rim light. Zero by default, so
   * the world keeps its pure-Lambert look; only the rider's meshes pass a
   * positive value through drawMesh() to lift their silhouette off the haze.
   */
  static constexpr float kDefaultRim      = 0.0f;
  /** Passed as drawMesh()'s specular/gloss to mean "keep the Renderer default". */
  static constexpr float kGlobalSpecular  = -1.0f;

  bool init();
  void shutdown();

  void setViewport(int width, int height);

  /** Applies a graphics preset immediately (shadows, PCF, MSAA, fog, shading). */
  void setGraphicsPreset(GraphicsPreset preset);
  GraphicsPreset graphicsPreset() const { return preset_; }
  bool shadowsEnabled() const { return preset_ >= GraphicsPreset::kMedium; }
  float particleScale() const;

  /** Frame-wide specular defaults; drawMesh() may override them per mesh. */
  void setSpecular(float specular) { specular_ = specular; }
  void setGloss(float gloss) { gloss_ = gloss; }

  // --- Shadow pass ---------------------------------------------------------
  /** Renders the sun's depth map, centred on `focus` (usually the bike). */
  void beginShadowPass(const glm::vec3& focus);
  void drawShadowCaster(const Mesh& mesh, const glm::mat4& model);
  void endShadowPass();

  // --- Main pass -----------------------------------------------------------
  void beginFrame(const CameraView& camera);
  /**
   * `opacity` below 1 dissolves the mesh into the haze (the crash fade-out).
   * `specular`/`gloss` override the frame's specular defaults for this draw;
   * leaving them at kGlobalSpecular keeps the Renderer-wide value. `rim` adds a
   * silhouette light on top (kGlobalSpecular also means "leave it at the
   * frame default", i.e. off).
   */
  void drawMesh(const Mesh& mesh, const glm::mat4& model, float opacity = 1.0f,
                float specular = kGlobalSpecular, float gloss = kGlobalSpecular,
                float rim = kGlobalSpecular);
  void endFrame();

  int width() const { return width_; }
  int height() const { return height_; }

 private:
  glm::mat4 computeLightSpace(const glm::vec3& focus) const;

  Shader lit_;
  Shader depth_;
  Shader sky_;

  GLuint emptyVao_ = 0;
  GLuint shadowFbo_ = 0;
  GLuint shadowTex_ = 0;

  glm::mat4 lightSpace_{1.0f};
  CameraView camera_{};
  int width_ = 0;
  int height_ = 0;

  float specular_ = kDefaultSpecular;
  float gloss_ = kDefaultGloss;
  float rim_ = kDefaultRim;
  GraphicsPreset preset_ = GraphicsPreset::kLow;
  int shadowSize_ = 1024;
};

}  // namespace trails
