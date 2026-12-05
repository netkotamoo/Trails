#include "render/mesh.hpp"

#include <cmath>
#include <cstddef>

#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>

#include "core/math_utils.hpp"

namespace trails {

// ---------------------------------------------------------------------------
// MeshBuilder
// ---------------------------------------------------------------------------

void MeshBuilder::pushTransform(const glm::mat4& m) {
  stack_.push_back(stack_.back() * m);
}

void MeshBuilder::popTransform() {
  if (stack_.size() > 1) stack_.pop_back();
}

glm::vec3 MeshBuilder::toWorld(const glm::vec3& p) const {
  return glm::vec3(stack_.back() * glm::vec4(p, 1.0f));
}

void MeshBuilder::addTriangle(const glm::vec3& a, const glm::vec3& b,
                              const glm::vec3& c, const glm::vec3& color) {
  const glm::vec3 wa = toWorld(a);
  const glm::vec3 wb = toWorld(b);
  const glm::vec3 wc = toWorld(c);

  // Face normal straight off the winding (CCW seen from outside), which is how
  // every primitive here is built. The bike, rider and props therefore light
  // just as they did with the old screen-space derivative.
  glm::vec3 n = glm::cross(wb - wa, wc - wa);
  const float len = glm::length(n);
  n = len > 1e-9f ? n / len : glm::vec3(0.0f, 1.0f, 0.0f);

  const uint32_t base = static_cast<uint32_t>(data_.vertices.size());
  data_.vertices.push_back({wa, n, color});
  data_.vertices.push_back({wb, n, color});
  data_.vertices.push_back({wc, n, color});
  data_.indices.push_back(base);
  data_.indices.push_back(base + 1);
  data_.indices.push_back(base + 2);
}

void MeshBuilder::addQuad(const glm::vec3& a, const glm::vec3& b,
                          const glm::vec3& c, const glm::vec3& d,
                          const glm::vec3& color) {
  addTriangle(a, b, c, color);
  addTriangle(a, c, d, color);
}

void MeshBuilder::addBox(const glm::vec3& center, const glm::vec3& halfExtents,
                         const glm::vec3& color) {
  addBox(center, halfExtents, glm::quat(1.0f, 0.0f, 0.0f, 0.0f), color);
}

void MeshBuilder::addBox(const glm::vec3& center, const glm::vec3& halfExtents,
                         const glm::quat& rotation, const glm::vec3& color) {
  const glm::vec3 h = halfExtents;
  // 8 corners in local space.
  const glm::vec3 c[8] = {
      {-h.x, -h.y, -h.z}, {+h.x, -h.y, -h.z}, {+h.x, +h.y, -h.z}, {-h.x, +h.y, -h.z},
      {-h.x, -h.y, +h.z}, {+h.x, -h.y, +h.z}, {+h.x, +h.y, +h.z}, {-h.x, +h.y, +h.z}};

  pushTransform(glm::translate(glm::mat4(1.0f), center) * glm::mat4_cast(rotation));
  // CCW winding when seen from outside.
  addQuad(c[4], c[5], c[6], c[7], color);  // +Z
  addQuad(c[1], c[0], c[3], c[2], color);  // -Z
  addQuad(c[5], c[1], c[2], c[6], color);  // +X
  addQuad(c[0], c[4], c[7], c[3], color);  // -X
  addQuad(c[3], c[7], c[6], c[2], color);  // +Y
  addQuad(c[0], c[1], c[5], c[4], color);  // -Y
  popTransform();
}

void MeshBuilder::addTube(const glm::vec3& from, const glm::vec3& to, float radius,
                          int segments, const glm::vec3& color) {
  const glm::vec3 delta = to - from;
  const float length = glm::length(delta);
  if (length < 1e-6f) return;
  const glm::vec3 axis = delta / length;

  // Build an orthonormal frame around the axis.
  glm::vec3 u = glm::cross(axis, glm::vec3(0.0f, 1.0f, 0.0f));
  if (glm::dot(u, u) < 1e-6f) u = glm::cross(axis, glm::vec3(1.0f, 0.0f, 0.0f));
  u = glm::normalize(u);
  const glm::vec3 v = glm::cross(axis, u);

  const int segs = segments < 3 ? 3 : segments;
  for (int i = 0; i < segs; ++i) {
    const float a0 = (2.0f * math::kPi * static_cast<float>(i)) / static_cast<float>(segs);
    const float a1 =
        (2.0f * math::kPi * static_cast<float>(i + 1)) / static_cast<float>(segs);

    const glm::vec3 r0 = (std::cos(a0) * u + std::sin(a0) * v) * radius;
    const glm::vec3 r1 = (std::cos(a1) * u + std::sin(a1) * v) * radius;

    addQuad(from + r0, from + r1, to + r1, to + r0, color);
    addTriangle(from, from + r1, from + r0, color);  // cap
    addTriangle(to, to + r0, to + r1, color);        // cap
  }
}

void MeshBuilder::addTorus(const glm::vec3& center, const glm::vec3& axis,
                           float majorRadius, float tubeRadius, int majorSegments,
                           int minorSegments, const glm::vec3& color) {
  const glm::vec3 n = glm::normalize(axis);
  glm::vec3 u = glm::cross(n, glm::vec3(0.0f, 1.0f, 0.0f));
  if (glm::dot(u, u) < 1e-6f) u = glm::cross(n, glm::vec3(1.0f, 0.0f, 0.0f));
  u = glm::normalize(u);
  const glm::vec3 v = glm::cross(n, u);

  const int major = majorSegments < 3 ? 3 : majorSegments;
  const int minor = minorSegments < 3 ? 3 : minorSegments;

  const auto point = [&](int i, int j) {
    const float theta = (2.0f * math::kPi * static_cast<float>(i)) / static_cast<float>(major);
    const float phi = (2.0f * math::kPi * static_cast<float>(j)) / static_cast<float>(minor);
    const float ring = majorRadius + tubeRadius * std::cos(phi);
    return center + (std::cos(theta) * u + std::sin(theta) * v) * ring +
           n * (tubeRadius * std::sin(phi));
  };

  for (int i = 0; i < major; ++i) {
    for (int j = 0; j < minor; ++j) {
      addQuad(point(i, j), point(i, j + 1), point(i + 1, j + 1), point(i + 1, j), color);
    }
  }
}

void MeshBuilder::addSphere(const glm::vec3& center, float radius, int segments,
                            const glm::vec3& color) {
  const int stacks = segments < 4 ? 4 : segments / 2;
  const int slices = segments < 4 ? 4 : segments;
  const auto point = [&](int i, int j) {
    const float phi = math::kPi * static_cast<float>(i) / static_cast<float>(stacks);
    const float theta = 2.0f * math::kPi * static_cast<float>(j) / static_cast<float>(slices);
    return center + glm::vec3(std::sin(phi) * std::cos(theta), std::cos(phi),
                              std::sin(phi) * std::sin(theta)) *
                        radius;
  };
  for (int i = 0; i < stacks; ++i) {
    for (int j = 0; j < slices; ++j) {
      addQuad(point(i, j), point(i + 1, j), point(i + 1, j + 1), point(i, j + 1), color);
    }
  }
}

// ---------------------------------------------------------------------------
// Mesh
// ---------------------------------------------------------------------------

Mesh::~Mesh() { destroy(); }

Mesh::Mesh(Mesh&& other) noexcept
    : vao_(other.vao_), vbo_(other.vbo_), ebo_(other.ebo_),
      indexCount_(other.indexCount_), vertexCount_(other.vertexCount_) {
  other.vao_ = other.vbo_ = other.ebo_ = 0;
  other.indexCount_ = other.vertexCount_ = 0;
}

Mesh& Mesh::operator=(Mesh&& other) noexcept {
  if (this != &other) {
    destroy();
    vao_ = other.vao_;
    vbo_ = other.vbo_;
    ebo_ = other.ebo_;
    indexCount_ = other.indexCount_;
    vertexCount_ = other.vertexCount_;
    other.vao_ = other.vbo_ = other.ebo_ = 0;
    other.indexCount_ = other.vertexCount_ = 0;
  }
  return *this;
}

void Mesh::upload(const MeshData& data, bool dynamic) {
  if (vao_ == 0) {
    glGenVertexArrays(1, &vao_);
    glGenBuffers(1, &vbo_);
    glGenBuffers(1, &ebo_);
  }
  glBindVertexArray(vao_);

  glBindBuffer(GL_ARRAY_BUFFER, vbo_);
  glBufferData(GL_ARRAY_BUFFER,
               static_cast<GLsizeiptr>(data.vertices.size() * sizeof(Vertex)),
               data.vertices.data(), dynamic ? GL_DYNAMIC_DRAW : GL_STATIC_DRAW);

  glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, ebo_);
  glBufferData(GL_ELEMENT_ARRAY_BUFFER,
               static_cast<GLsizeiptr>(data.indices.size() * sizeof(uint32_t)),
               data.indices.data(), dynamic ? GL_DYNAMIC_DRAW : GL_STATIC_DRAW);

  glEnableVertexAttribArray(0);
  glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(Vertex),
                        reinterpret_cast<const void*>(offsetof(Vertex, position)));
  glEnableVertexAttribArray(1);
  glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(Vertex),
                        reinterpret_cast<const void*>(offsetof(Vertex, color)));
  glEnableVertexAttribArray(2);
  glVertexAttribPointer(2, 3, GL_FLOAT, GL_FALSE, sizeof(Vertex),
                        reinterpret_cast<const void*>(offsetof(Vertex, normal)));

  glBindVertexArray(0);
  indexCount_ = static_cast<GLsizei>(data.indices.size());
  vertexCount_ = static_cast<GLsizei>(data.vertices.size());
}

void Mesh::destroy() {
  if (ebo_ != 0) glDeleteBuffers(1, &ebo_);
  if (vbo_ != 0) glDeleteBuffers(1, &vbo_);
  if (vao_ != 0) glDeleteVertexArrays(1, &vao_);
  vao_ = vbo_ = ebo_ = 0;
  indexCount_ = vertexCount_ = 0;
}

void Mesh::draw() const {
  if (vao_ == 0 || indexCount_ == 0) return;
  glBindVertexArray(vao_);
  glDrawElements(GL_TRIANGLES, indexCount_, GL_UNSIGNED_INT, nullptr);
  glBindVertexArray(0);
}

}  // namespace trails
