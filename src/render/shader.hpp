#pragma once
#include <string>
#include <unordered_map>

#include <glm/glm.hpp>

#include "render/gl_core.hpp"

namespace trails {

/** A compiled + linked GLSL program with a cached uniform location table. */
class Shader {
 public:
  Shader() = default;
  ~Shader();
  Shader(const Shader&) = delete;
  Shader& operator=(const Shader&) = delete;
  Shader(Shader&& other) noexcept;
  Shader& operator=(Shader&& other) noexcept;

  bool build(const char* vertexSource, const char* fragmentSource, const char* debugName);
  void destroy();

  void bind() const { glUseProgram(program_); }

  void set(const char* name, int value);
  void set(const char* name, float value);
  void set(const char* name, const glm::vec2& value);
  void set(const char* name, const glm::vec3& value);
  void set(const char* name, const glm::vec4& value);
  void set(const char* name, const glm::mat4& value);

 private:
  GLint location(const char* name);

  GLuint program_ = 0;
  std::unordered_map<std::string, GLint> cache_;
};

}  // namespace trails
