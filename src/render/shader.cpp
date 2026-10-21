#include "render/shader.hpp"

#include <cstdio>
#include <vector>

#include <glm/gtc/type_ptr.hpp>

namespace trails {
namespace {

GLuint compileStage(GLenum type, const char* source, const char* debugName) {
  const GLuint shader = glCreateShader(type);
  glShaderSource(shader, 1, &source, nullptr);
  glCompileShader(shader);

  GLint ok = GL_FALSE;
  glGetShaderiv(shader, GL_COMPILE_STATUS, &ok);
  if (ok == GL_FALSE) {
    GLint length = 0;
    glGetShaderiv(shader, GL_INFO_LOG_LENGTH, &length);
    std::vector<char> log(static_cast<size_t>(length > 1 ? length : 1));
    glGetShaderInfoLog(shader, length, nullptr, log.data());
    std::fprintf(stderr, "[shader] %s (%s) failed to compile:\n%s\n", debugName,
                 type == GL_VERTEX_SHADER ? "vertex" : "fragment", log.data());
    glDeleteShader(shader);
    return 0;
  }
  return shader;
}

}  // namespace

Shader::~Shader() { destroy(); }

Shader::Shader(Shader&& other) noexcept
    : program_(other.program_), cache_(std::move(other.cache_)) {
  other.program_ = 0;
}

Shader& Shader::operator=(Shader&& other) noexcept {
  if (this != &other) {
    destroy();
    program_ = other.program_;
    cache_ = std::move(other.cache_);
    other.program_ = 0;
  }
  return *this;
}

bool Shader::build(const char* vertexSource, const char* fragmentSource,
                   const char* debugName) {
  destroy();

  const GLuint vs = compileStage(GL_VERTEX_SHADER, vertexSource, debugName);
  if (vs == 0) return false;
  const GLuint fs = compileStage(GL_FRAGMENT_SHADER, fragmentSource, debugName);
  if (fs == 0) {
    glDeleteShader(vs);
    return false;
  }

  const GLuint program = glCreateProgram();
  glAttachShader(program, vs);
  glAttachShader(program, fs);
  glLinkProgram(program);
  glDeleteShader(vs);
  glDeleteShader(fs);

  GLint ok = GL_FALSE;
  glGetProgramiv(program, GL_LINK_STATUS, &ok);
  if (ok == GL_FALSE) {
    GLint length = 0;
    glGetProgramiv(program, GL_INFO_LOG_LENGTH, &length);
    std::vector<char> log(static_cast<size_t>(length > 1 ? length : 1));
    glGetProgramInfoLog(program, length, nullptr, log.data());
    std::fprintf(stderr, "[shader] %s failed to link:\n%s\n", debugName, log.data());
    glDeleteProgram(program);
    return false;
  }

  program_ = program;
  return true;
}

void Shader::destroy() {
  if (program_ != 0) {
    glDeleteProgram(program_);
    program_ = 0;
  }
  cache_.clear();
}

GLint Shader::location(const char* name) {
  const auto it = cache_.find(name);
  if (it != cache_.end()) return it->second;
  const GLint loc = glGetUniformLocation(program_, name);
  cache_.emplace(name, loc);
  return loc;
}

void Shader::set(const char* name, int value) { glUniform1i(location(name), value); }
void Shader::set(const char* name, float value) { glUniform1f(location(name), value); }
void Shader::set(const char* name, const glm::vec2& value) {
  glUniform2f(location(name), value.x, value.y);
}
void Shader::set(const char* name, const glm::vec3& value) {
  glUniform3f(location(name), value.x, value.y, value.z);
}
void Shader::set(const char* name, const glm::vec4& value) {
  glUniform4f(location(name), value.x, value.y, value.z, value.w);
}
void Shader::set(const char* name, const glm::mat4& value) {
  glUniformMatrix4fv(location(name), 1, GL_FALSE, glm::value_ptr(value));
}

}  // namespace trails
