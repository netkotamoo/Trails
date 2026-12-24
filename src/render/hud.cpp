#include "render/hud.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdio>

#include "render/logo_blob.hpp"

namespace trails {
namespace {

constexpr int kCell = 8;  // atlas cell, one blank texel of padding all round
constexpr int kAtlasCols = 8;
constexpr int kAtlasRows = 6;
constexpr int kAtlasWidth = kAtlasCols * kCell;
constexpr int kAtlasHeight = kAtlasRows * kCell;

constexpr int kGlyphWidth = 5;
constexpr int kGlyphHeight = 7;
constexpr int kGlyphAdvance = kGlyphWidth + 1;

/** Every glyph the overlay can draw, in atlas order. Lower case folds up here. */
constexpr char kCharset[] = " ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789+-.:/()";

/** 5x7 pixel art, one row of five per group, groups separated by a space. */
const char* const kGlyphArt[] = {
  "..... ..... ..... ..... ..... ..... .....",
  ".###. #...# #...# ##### #...# #...# #...#",
  "####. #...# #...# ####. #...# #...# ####.",
  ".###. #...# #.... #.... #.... #...# .###.",
  "####. #...# #...# #...# #...# #...# ####.",
  "##### #.... #.... ####. #.... #.... #####",
  "##### #.... #.... ####. #.... #.... #....",
  ".###. #...# #.... #.### #...# #...# .###.",
  "#...# #...# #...# ##### #...# #...# #...#",
  "##### ..#.. ..#.. ..#.. ..#.. ..#.. #####",
  "....# ....# ....# ....# #...# #...# .###.",
  "#...# #..#. #.#.. ##... #.#.. #..#. #...#",
  "#.... #.... #.... #.... #.... #.... #####",
  "#...# ##.## #.#.# #...# #...# #...# #...#",
  "#...# ##..# #.#.# #..## #...# #...# #...#",
  ".###. #...# #...# #...# #...# #...# .###.",
  "####. #...# #...# ####. #.... #.... #....",
  ".###. #...# #...# #...# #.#.# #..#. .##.#",
  "####. #...# #...# ####. #.#.. #..#. #...#",
  ".#### #.... #.... .###. ....# ....# ####.",
  "##### ..#.. ..#.. ..#.. ..#.. ..#.. ..#..",
  "#...# #...# #...# #...# #...# #...# .###.",
  "#...# #...# #...# #...# #...# .#.#. ..#..",
  "#...# #...# #...# #...# #.#.# ##.## #...#",
  "#...# #...# .#.#. ..#.. .#.#. #...# #...#",
  "#...# #...# .#.#. ..#.. ..#.. ..#.. ..#..",
  "##### ....# ...#. ..#.. .#... #.... #####",
  ".###. #...# #..## #.#.# ##..# #...# .###.",
  "..#.. .##.. ..#.. ..#.. ..#.. ..#.. .###.",
  ".###. #...# ....# ...#. ..#.. .#... #####",
  "####. ....# ....# .###. ....# ....# ####.",
  "#..#. #..#. #..#. ##### ...#. ...#. ...#.",
  "##### #.... ####. ....# ....# #...# .###.",
  ".###. #...# #.... ####. #...# #...# .###.",
  "##### ....# ...#. ..#.. .#... .#... .#...",
  ".###. #...# #...# .###. #...# #...# .###.",
  ".###. #...# #...# .#### ....# #...# .###.",
  "..... ..#.. ..#.. ##### ..#.. ..#.. .....",
  "..... ..... ..... ##### ..... ..... .....",
  "..... ..... ..... ..... ..... .##.. .##..",
  "..... .##.. .##.. ..... .##.. .##.. .....",
  "....# ....# ...#. ..#.. .#... #.... #....",
  "..##. .#... .#... .#... .#... .#... ..##.",
  ".##.. ...#. ...#. ...#. ...#. ...#. .##..",
};

constexpr int kGlyphCount = static_cast<int>(sizeof(kGlyphArt) / sizeof(kGlyphArt[0]));
static_assert(kGlyphCount == static_cast<int>(sizeof(kCharset) - 1),
              "kGlyphArt must stay in step with kCharset");
static_assert(kGlyphCount <= kAtlasCols * kAtlasRows, "the atlas is too small");

/**
 * One atlas cell beyond the glyphs is filled solid. The menus need flat panels
 * and a selection bar, and sampling a fully-white cell puts those quads through
 * the same shader and the same draw call as the text - no second pipeline.
 */
constexpr int kSolidCell = kGlyphCount;
static_assert(kSolidCell < kAtlasCols * kAtlasRows, "no room for the solid cell");

/** Atlas slot for a character, folding lower case onto the capitals. -1 = blank. */
int glyphIndex(char c) {
  if (c >= 'a' && c <= 'z') c = static_cast<char>(c - 'a' + 'A');
  for (int i = 0; i < kGlyphCount; ++i) {
    if (kCharset[i] == c) return i;
  }
  return -1;
}

void buildAtlas(unsigned char* pixels) {
  for (int g = 0; g < kGlyphCount; ++g) {
    const char* art = kGlyphArt[g];
    const int cellX = (g % kAtlasCols) * kCell;
    const int cellY = (g / kAtlasCols) * kCell;
    for (int row = 0; row < kGlyphHeight; ++row) {
      const char* line = art + row * (kGlyphWidth + 1);  // rows are space separated
      for (int col = 0; col < kGlyphWidth; ++col) {
        if (line[col] == '#') {
          pixels[(cellY + row) * kAtlasWidth + (cellX + col)] = 255;
        }
      }
    }
  }

  // The solid cell, filled edge to edge including the padding the glyphs leave.
  const int solidX = (kSolidCell % kAtlasCols) * kCell;
  const int solidY = (kSolidCell / kAtlasCols) * kCell;
  for (int row = 0; row < kCell; ++row) {
    for (int col = 0; col < kCell; ++col) {
      pixels[(solidY + row) * kAtlasWidth + (solidX + col)] = 255;
    }
  }
}

const char* kHudVertex = R"GLSL(#version 330 core
layout(location = 0) in vec2 aPosition;
layout(location = 1) in vec2 aUv;
layout(location = 2) in vec4 aColor;
layout(location = 3) in float aLayer;

out vec2 vUv;
out vec4 vColor;
out float vLayer;

void main() {
  vUv = aUv;
  vColor = aColor;
  vLayer = aLayer;
  gl_Position = vec4(aPosition, 0.0, 1.0);
}
)GLSL";

const char* kHudFragment = R"GLSL(#version 330 core
in vec2 vUv;
in vec4 vColor;
in float vLayer;
out vec4 fragColor;

uniform sampler2D uAtlas;
uniform sampler2D uLogo;

void main() {
  if (vLayer > 0.5) {
    vec4 tex = texture(uLogo, vUv);
    fragColor = vec4(tex.rgb * vColor.rgb, tex.a * vColor.a);
    return;
  }
  // The atlas is single channel: it is a coverage mask, so the glyph colour
  // comes entirely from the vertex and one batch can hold many colours.
  float coverage = texture(uAtlas, vUv).r;
  if (coverage < 0.5) discard;
  fragColor = vec4(vColor.rgb, vColor.a);
}
)GLSL";

}  // namespace

bool Hud::init() {
  if (!shader_.build(kHudVertex, kHudFragment, "hud")) return false;

  std::vector<unsigned char> pixels(static_cast<size_t>(kAtlasWidth) * kAtlasHeight, 0);
  buildAtlas(pixels.data());

  glGenTextures(1, &atlas_);
  glBindTexture(GL_TEXTURE_2D, atlas_);
  glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
  glTexImage2D(GL_TEXTURE_2D, 0, GL_R8, kAtlasWidth, kAtlasHeight, 0, GL_RED,
               GL_UNSIGNED_BYTE, pixels.data());
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
  glBindTexture(GL_TEXTURE_2D, 0);

  std::vector<unsigned char> logoPixels;
  if (logoblob::decodeLogo256(logoPixels)) {
    glGenTextures(1, &logo_);
    glBindTexture(GL_TEXTURE_2D, logo_);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, logoblob::kLogoWidth, logoblob::kLogoHeight, 0,
                 GL_RGBA, GL_UNSIGNED_BYTE, logoPixels.data());
    glGenerateMipmap(GL_TEXTURE_2D);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glBindTexture(GL_TEXTURE_2D, 0);
  }

  glGenVertexArrays(1, &vao_);
  glGenBuffers(1, &vbo_);
  glBindVertexArray(vao_);
  glBindBuffer(GL_ARRAY_BUFFER, vbo_);
  glEnableVertexAttribArray(0);
  glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, sizeof(HudVertex),
                        reinterpret_cast<const void*>(offsetof(HudVertex, position)));
  glEnableVertexAttribArray(1);
  glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, sizeof(HudVertex),
                        reinterpret_cast<const void*>(offsetof(HudVertex, uv)));
  glEnableVertexAttribArray(2);
  glVertexAttribPointer(2, 4, GL_FLOAT, GL_FALSE, sizeof(HudVertex),
                        reinterpret_cast<const void*>(offsetof(HudVertex, color)));
  glEnableVertexAttribArray(3);
  glVertexAttribPointer(3, 1, GL_FLOAT, GL_FALSE, sizeof(HudVertex),
                        reinterpret_cast<const void*>(offsetof(HudVertex, layer)));
  glBindVertexArray(0);
  glBindBuffer(GL_ARRAY_BUFFER, 0);
  return true;
}

void Hud::shutdown() {
  if (logo_ != 0) {
    const GLuint texture = logo_;
    glDeleteTextures(1, &texture);
    logo_ = 0;
  }
  if (atlas_ != 0) {
    const GLuint texture = atlas_;
    glDeleteTextures(1, &texture);
    atlas_ = 0;
  }
  if (vbo_ != 0) {
    glDeleteBuffers(1, &vbo_);
    vbo_ = 0;
  }
  if (vao_ != 0) {
    glDeleteVertexArrays(1, &vao_);
    vao_ = 0;
  }
  shader_.destroy();
  vertices_.clear();
}

void Hud::begin(int width, int height) {
  width_ = std::max(1, width);
  height_ = std::max(1, height);
  vertices_.clear();
}

float Hud::textWidth(float scale, const std::string& value) {
  if (value.empty()) return 0.0f;
  // The last glyph has no trailing spacing, so the run is one advance short.
  return static_cast<float>(value.size()) * kGlyphAdvance * scale - scale;
}

void Hud::pushQuad(float x, float y, float width, float height, float u0, float v0,
                   float u1, float v1, const glm::vec4& color, float layer) {
  const float left = (x / static_cast<float>(width_)) * 2.0f - 1.0f;
  const float right = ((x + width) / static_cast<float>(width_)) * 2.0f - 1.0f;
  const float top = 1.0f - (y / static_cast<float>(height_)) * 2.0f;
  const float bottom = 1.0f - ((y + height) / static_cast<float>(height_)) * 2.0f;

  const HudVertex a{{left, top}, {u0, v0}, color, layer};
  const HudVertex b{{left, bottom}, {u0, v1}, color, layer};
  const HudVertex c{{right, bottom}, {u1, v1}, color, layer};
  const HudVertex d{{right, top}, {u1, v0}, color, layer};
  vertices_.push_back(a);
  vertices_.push_back(b);
  vertices_.push_back(c);
  vertices_.push_back(a);
  vertices_.push_back(c);
  vertices_.push_back(d);
}

void Hud::pushTriangle(float ax, float ay, float bx, float by, float cx, float cy,
                       const glm::vec4& color) {
  const auto toClip = [this](float x, float y) {
    return glm::vec2((x / static_cast<float>(width_)) * 2.0f - 1.0f,
                     1.0f - (y / static_cast<float>(height_)) * 2.0f);
  };
  const float u = (static_cast<float>((kSolidCell % kAtlasCols) * kCell) +
                   static_cast<float>(kCell) * 0.5f) /
                  static_cast<float>(kAtlasWidth);
  const float v = (static_cast<float>((kSolidCell / kAtlasCols) * kCell) +
                   static_cast<float>(kCell) * 0.5f) /
                  static_cast<float>(kAtlasHeight);
  vertices_.push_back({toClip(ax, ay), {u, v}, color});
  vertices_.push_back({toClip(bx, by), {u, v}, color});
  vertices_.push_back({toClip(cx, cy), {u, v}, color});
}

void Hud::pushGlyph(float x, float y, float scale, int glyph, const glm::vec4& color) {
  const float cellX = static_cast<float>((glyph % kAtlasCols) * kCell);
  const float cellY = static_cast<float>((glyph / kAtlasCols) * kCell);
  pushQuad(x, y, kGlyphWidth * scale, kGlyphHeight * scale, cellX / kAtlasWidth,
           cellY / kAtlasHeight, (cellX + kGlyphWidth) / kAtlasWidth,
           (cellY + kGlyphHeight) / kAtlasHeight, color);
}

void Hud::rect(float x, float y, float width, float height, const glm::vec4& color) {
  if (width <= 0.0f || height <= 0.0f) return;
  // Half a texel inside the block, so the nearest-filtered far edge cannot land
  // on the blank padding and drop the last column or row of the rectangle.
  const float cellX = static_cast<float>((kSolidCell % kAtlasCols) * kCell);
  const float cellY = static_cast<float>((kSolidCell / kAtlasCols) * kCell);
  constexpr float kInset = 0.5f;
  pushQuad(x, y, width, height, (cellX + kInset) / kAtlasWidth,
           (cellY + kInset) / kAtlasHeight, (cellX + kCell - kInset) / kAtlasWidth,
           (cellY + kCell - kInset) / kAtlasHeight, color);
}

void Hud::triangle(float ax, float ay, float bx, float by, float cx, float cy,
                   const glm::vec4& color) {
  pushTriangle(ax, ay, bx, by, cx, cy, color);
}

void Hud::circle(float centerX, float centerY, float radius, const glm::vec4& color) {
  constexpr int kSegments = 20;
  constexpr float kPi = 3.14159265358979323846f;
  for (int i = 0; i < kSegments; ++i) {
    const float a0 = (2.0f * kPi * static_cast<float>(i)) / kSegments;
    const float a1 = (2.0f * kPi * static_cast<float>(i + 1)) / kSegments;
    pushTriangle(centerX, centerY, centerX + std::cos(a0) * radius,
                 centerY + std::sin(a0) * radius,
                 centerX + std::cos(a1) * radius,
                 centerY + std::sin(a1) * radius, color);
  }
}

void Hud::logo(float x, float y, float width, float height, float alpha) {
  if (logo_ == 0 || width <= 0.0f || height <= 0.0f) return;
  pushQuad(x, y, width, height, 0.0f, 0.0f, 1.0f, 1.0f,
           glm::vec4(1.0f, 1.0f, 1.0f, alpha), 1.0f);
}

void Hud::text(float x, float y, float scale, const glm::vec4& color,
               const std::string& value, bool shadow) {
  if (shadow) {
    // One offset copy is all a 5x7 font needs to read clearly over the hillside.
    const float d = std::max(1.0f, std::round(scale * 0.6f));
    const glm::vec4 shade(0.0f, 0.0f, 0.0f, color.a * 0.5f);
    float pen = x + d;
    for (const char c : value) {
      const int glyph = glyphIndex(c);
      if (glyph >= 0) pushGlyph(pen, y + d, scale, glyph, shade);
      pen += kGlyphAdvance * scale;
    }
  }

  float pen = x;
  for (const char c : value) {
    const int glyph = glyphIndex(c);
    if (glyph >= 0) pushGlyph(pen, y, scale, glyph, color);
    pen += kGlyphAdvance * scale;
  }
}

void Hud::end() {
  if (vertices_.empty()) return;

  glDisable(GL_DEPTH_TEST);
  glDepthMask(GL_FALSE);
  glDisable(GL_CULL_FACE);
  glEnable(GL_BLEND);
  glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

  shader_.bind();
  glActiveTexture(GL_TEXTURE0);
  glBindTexture(GL_TEXTURE_2D, atlas_);
  shader_.set("uAtlas", 0);
  glActiveTexture(GL_TEXTURE1);
  glBindTexture(GL_TEXTURE_2D, logo_ != 0 ? logo_ : atlas_);
  shader_.set("uLogo", 1);
  glActiveTexture(GL_TEXTURE0);

  glBindVertexArray(vao_);
  glBindBuffer(GL_ARRAY_BUFFER, vbo_);
  glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(vertices_.size() * sizeof(HudVertex)),
               vertices_.data(), GL_STREAM_DRAW);
  glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(vertices_.size()));
  glBindVertexArray(0);

  // Hand the pipeline back the way the other passes expect it: the next frame
  // opens with the shadow pass, which never re-enables depth testing itself.
  glDisable(GL_BLEND);
  glEnable(GL_CULL_FACE);
  glDepthMask(GL_TRUE);
  glEnable(GL_DEPTH_TEST);

  vertices_.clear();
}

}  // namespace trails
