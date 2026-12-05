#pragma once
#include <cstdint>
#include <vector>

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

#include "render/gl_core.hpp"

namespace trails {

// Vertex layout: position + normal + colour. The terrain supplies smooth normals
// from its height grid so the ground reads as one surface; everything else
// (bike, rider, props) supplies a face normal so it lights exactly as the old
// screen-space derivative did.
struct Vertex {
  glm::vec3 position;
  glm::vec3 normal;
  glm::vec3 color;
};

struct MeshData {
  std::vector<Vertex> vertices;
  std::vector<uint32_t> indices;
  void clear() {
    vertices.clear();
    indices.clear();
  }
};

/** Accumulates procedural geometry into a MeshData. */
class MeshBuilder {
 public:
  void pushTransform(const glm::mat4& m);
  void popTransform();

  void addTriangle(const glm::vec3& a, const glm::vec3& b, const glm::vec3& c,
                   const glm::vec3& color);
  void addQuad(const glm::vec3& a, const glm::vec3& b, const glm::vec3& c,
               const glm::vec3& d, const glm::vec3& color);

  void addBox(const glm::vec3& center, const glm::vec3& halfExtents,
              const glm::vec3& color);
  void addBox(const glm::vec3& center, const glm::vec3& halfExtents,
              const glm::quat& rotation, const glm::vec3& color);
  /** Capsule-ish tube between two points; handy for frame tubes and limbs. */
  void addTube(const glm::vec3& from, const glm::vec3& to, float radius, int segments,
               const glm::vec3& color);
  /** Wheel/tyre shaped ring: the ring lies in the plane perpendicular to `axis`. */
  void addTorus(const glm::vec3& center, const glm::vec3& axis, float majorRadius,
                float tubeRadius, int majorSegments, int minorSegments,
                const glm::vec3& color);
  void addSphere(const glm::vec3& center, float radius, int segments,
                 const glm::vec3& color);

  MeshData& data() { return data_; }
  const MeshData& data() const { return data_; }
  MeshData take() { return std::move(data_); }

 private:
  glm::vec3 toWorld(const glm::vec3& p) const;

  MeshData data_;
  std::vector<glm::mat4> stack_{glm::mat4(1.0f)};
};

/** An indexed triangle mesh living in a VAO/VBO/EBO. */
class Mesh {
 public:
  Mesh() = default;
  ~Mesh();
  Mesh(const Mesh&) = delete;
  Mesh& operator=(const Mesh&) = delete;
  Mesh(Mesh&& other) noexcept;
  Mesh& operator=(Mesh&& other) noexcept;

  void upload(const MeshData& data, bool dynamic = false);
  void destroy();
  void draw() const;

  GLsizei indexCount() const { return indexCount_; }

 private:
  GLuint vao_ = 0;
  GLuint vbo_ = 0;
  GLuint ebo_ = 0;
  GLsizei indexCount_ = 0;
  GLsizei vertexCount_ = 0;
};

}  // namespace trails
