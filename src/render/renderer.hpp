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
 * Owns the shaders and the shadow map. Deliberately knows nothing about the
 * game: hand it meshes and matrices and it draws them.
 */
class Renderer {
 public:
  bool init();
  void shutdown();

  void setViewport(int width, int height);

  // --- Shadow pass ---------------------------------------------------------
  /** Renders the sun's depth map, centred on `focus` (usually the bike). */
  void beginShadowPass(const glm::vec3& focus);
  void drawShadowCaster(const Mesh& mesh, const glm::mat4& model);
  void endShadowPass();

  // --- Main pass -----------------------------------------------------------
  void beginFrame(const CameraView& camera);
  /** `opacity` below 1 dissolves the mesh into the haze (the crash fade-out). */
  void drawMesh(const Mesh& mesh, const glm::mat4& model, float opacity = 1.0f);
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
};

}  // namespace trails
