#pragma once
#include <string>
#include <vector>

#include <glm/glm.hpp>

#include "render/gl_core.hpp"
#include "render/shader.hpp"

namespace trails {

/**
 * Screen-space text overlay: a programmatically-built 5x7 bitmap font, batched
 * into one draw call per frame.
 *
 * The font atlas is generated at init from pixel art in this file, so the HUD
 * needs no asset pipeline and no file IO - the same rule the rest of the engine
 * follows. Coordinates are pixels with the origin at the top left, which is how
 * you think about a screen; the conversion to clip space happens here.
 */
class Hud {
 public:
  bool init();
  void shutdown();

  /** Starts a frame at this framebuffer size and drops the previous batch. */
  void begin(int width, int height);
  void text(float x, float y, float scale, const glm::vec4& color,
            const std::string& value, bool shadow = true);
  /** A solid rectangle: menu panels, dimmers and the selection highlight. */
  void rect(float x, float y, float width, float height, const glm::vec4& color);
  /** Solid screen-space geometry for angular menu panels and simple icon art. */
  void triangle(float ax, float ay, float bx, float by, float cx, float cy,
                const glm::vec4& color);
  void circle(float centerX, float centerY, float radius, const glm::vec4& color);
  /** Draws the embedded application logo photo in screen space. */
  void logo(float x, float y, float width, float height, float alpha = 1.0f);
  bool hasLogo() const { return logo_ != 0; }
  /** Draws the batch and restores the pipeline for the shadow/lit passes. */
  void end();

  /** Pixel width of `value`; glyphs are 5 wide plus 1 of spacing. */
  static float textWidth(float scale, const std::string& value);
  static float glyphHeight(float scale) { return 7.0f * scale; }
  static float lineAdvance(float scale) { return 9.0f * scale; }

 private:
  struct HudVertex {
    glm::vec2 position;  // clip space
    glm::vec2 uv;        // atlas or logo
    glm::vec4 color;
    float layer = 0.0f;  // 0 = font/solid atlas, 1 = RGBA logo texture
  };

  void pushGlyph(float x, float y, float scale, int glyph, const glm::vec4& color);
  /** Screen-space quad with explicit texture coordinates and layer selector. */
  void pushQuad(float x, float y, float width, float height, float u0, float v0,
                float u1, float v1, const glm::vec4& color, float layer = 0.0f);
  void pushTriangle(float ax, float ay, float bx, float by, float cx, float cy,
                    const glm::vec4& color);

  Shader shader_;
  GLuint vao_ = 0;
  GLuint vbo_ = 0;
  GLuint atlas_ = 0;
  GLuint logo_ = 0;
  std::vector<HudVertex> vertices_;
  int width_ = 1;
  int height_ = 1;
};

}  // namespace trails
