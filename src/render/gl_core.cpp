#include "render/gl_core.hpp"

#include <cstdio>

#define TRAILS_DEFINE_GL_FN(ret, name, args) name##Proc name = nullptr;
TRAILS_GL_FUNCTIONS(TRAILS_DEFINE_GL_FN)
#undef TRAILS_DEFINE_GL_FN

namespace trails::gl {
namespace {

template <typename FnPtr>
bool loadOne(const char* symbol, FnPtr& fn) {
  fn = reinterpret_cast<FnPtr>(glfwGetProcAddress(symbol));
  if (fn == nullptr) {
    std::fprintf(stderr, "[gl] missing entry point: %s\n", symbol);
    return false;
  }
  return true;
}

}  // namespace

bool loadFunctions() {
  bool ok = true;
#define TRAILS_LOAD_GL_FN(ret, name, args) ok = loadOne(#name, name) && ok;
  TRAILS_GL_FUNCTIONS(TRAILS_LOAD_GL_FN)
#undef TRAILS_LOAD_GL_FN
  return ok;
}

void checkErrors(const char* where) {
  for (int guard = 0; guard < 16; ++guard) {
    const GLenum err = glGetError();
    if (err == GL_NO_ERROR) return;
    const char* text = "unknown";
    switch (err) {
      case GL_INVALID_ENUM: text = "GL_INVALID_ENUM"; break;
      case GL_INVALID_VALUE: text = "GL_INVALID_VALUE"; break;
      case GL_INVALID_OPERATION: text = "GL_INVALID_OPERATION"; break;
      case GL_OUT_OF_MEMORY: text = "GL_OUT_OF_MEMORY"; break;
      case GL_INVALID_FRAMEBUFFER_OPERATION: text = "GL_INVALID_FRAMEBUFFER_OPERATION"; break;
      default: break;
    }
    std::fprintf(stderr, "[gl] %s at %s (0x%04X)\n", text, where,
                 static_cast<unsigned>(err));
  }
}

}  // namespace trails::gl
