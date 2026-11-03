#pragma once
// ---------------------------------------------------------------------------
// Minimal OpenGL 3.3 core loader.
//
// Windows' opengl32.lib only exposes OpenGL 1.1. Everything newer has to be
// fetched with glfwGetProcAddress at runtime. Rather than pulling in a code
// generator (glad needs Python) we declare exactly the entry points Trails
// uses. Add to the list below when a new call is needed.
// ---------------------------------------------------------------------------

#include <cstddef>

#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>

// The Windows SDK's <GL/gl.h> is written for <windows.h> having been included
// first: it uses WINGDIAPI/APIENTRY without defining them. Define them here,
// *before* the include, or every prototype in that header fails to parse.
#if defined(_WIN32)
#ifndef WINGDIAPI
#define WINGDIAPI __declspec(dllimport)
#endif
#ifndef APIENTRY
#define APIENTRY __stdcall
#endif
#ifndef CALLBACK
#define CALLBACK __stdcall
#endif
#else
#ifndef APIENTRY
#define APIENTRY
#endif
#endif

// OpenGL 1.1 headers (Windows SDK).
#include <GL/gl.h>

// --- Types that first appeared after GL 1.1 ---------------------------------
typedef char GLchar;
typedef std::ptrdiff_t GLsizeiptr;
typedef std::ptrdiff_t GLintptr;

// --- Enums that first appeared after GL 1.1 --------------------------------
#define GL_ARRAY_BUFFER 0x8892
#define GL_ELEMENT_ARRAY_BUFFER 0x8893
#define GL_STREAM_DRAW 0x88E0
#define GL_STATIC_DRAW 0x88E4
#define GL_DYNAMIC_DRAW 0x88E8
#define GL_FRAGMENT_SHADER 0x8B30
#define GL_VERTEX_SHADER 0x8B31
#define GL_COMPILE_STATUS 0x8B81
#define GL_LINK_STATUS 0x8B82
#define GL_INFO_LOG_LENGTH 0x8B84
#define GL_TEXTURE0 0x84C0
#define GL_TEXTURE1 0x84C1
#define GL_TEXTURE2 0x84C2
#define GL_CLAMP_TO_EDGE 0x812F
#define GL_CLAMP_TO_BORDER 0x812D
#define GL_MULTISAMPLE 0x809D
#define GL_TEXTURE_WRAP_R 0x8072
#define GL_FRAMEBUFFER 0x8D40
#define GL_READ_FRAMEBUFFER 0x8CA8
#define GL_DRAW_FRAMEBUFFER 0x8CA9
#define GL_RENDERBUFFER 0x8D41
#define GL_DEPTH_ATTACHMENT 0x8D00
#define GL_DEPTH_COMPONENT24 0x81A6
#define GL_FRAMEBUFFER_COMPLETE 0x8CD5
#define GL_TEXTURE_COMPARE_MODE 0x884C
#define GL_COMPARE_REF_TO_TEXTURE 0x884E
#define GL_TEXTURE_COMPARE_FUNC 0x884D
#define GL_RGBA8 0x8058
#define GL_R8 0x8229
#define GL_SRGB8_ALPHA8 0x8C43
#define GL_TEXTURE_MAX_LEVEL 0x813D
#define GL_LINEAR_MIPMAP_LINEAR 0x2703
#define GL_INVALID_FRAMEBUFFER_OPERATION 0x0506

// --- Post-1.1 entry points -------------------------------------------------
#define TRAILS_GL_FUNCTIONS(X)                                                  \
  X(void, glGenVertexArrays, (GLsizei, GLuint *))                               \
  X(void, glBindVertexArray, (GLuint))                                          \
  X(void, glDeleteVertexArrays, (GLsizei, const GLuint *))                      \
  X(void, glGenBuffers, (GLsizei, GLuint *))                                    \
  X(void, glBindBuffer, (GLenum, GLuint))                                       \
  X(void, glBufferData, (GLenum, GLsizeiptr, const void *, GLenum))             \
  X(void, glDeleteBuffers, (GLsizei, const GLuint *))                           \
  X(void, glVertexAttribPointer,                                                \
    (GLuint, GLint, GLenum, GLboolean, GLsizei, const void *))                  \
  X(void, glEnableVertexAttribArray, (GLuint))                                  \
  X(void, glDisableVertexAttribArray, (GLuint))                                 \
  X(GLuint, glCreateShader, (GLenum))                                           \
  X(void, glShaderSource, (GLuint, GLsizei, const GLchar *const *, const GLint *)) \
  X(void, glCompileShader, (GLuint))                                            \
  X(void, glGetShaderiv, (GLuint, GLenum, GLint *))                             \
  X(void, glGetShaderInfoLog, (GLuint, GLsizei, GLsizei *, GLchar *))           \
  X(void, glAttachShader, (GLuint, GLuint))                                     \
  X(GLuint, glCreateProgram, (void))                                            \
  X(void, glLinkProgram, (GLuint))                                              \
  X(void, glGetProgramiv, (GLuint, GLenum, GLint *))                            \
  X(void, glGetProgramInfoLog, (GLuint, GLsizei, GLsizei *, GLchar *))          \
  X(void, glUseProgram, (GLuint))                                               \
  X(void, glDeleteShader, (GLuint))                                             \
  X(void, glDeleteProgram, (GLuint))                                            \
  X(GLint, glGetUniformLocation, (GLuint, const GLchar *))                      \
  X(void, glUniform1i, (GLint, GLint))                                          \
  X(void, glUniform1f, (GLint, GLfloat))                                        \
  X(void, glUniform2f, (GLint, GLfloat, GLfloat))                               \
  X(void, glUniform3f, (GLint, GLfloat, GLfloat, GLfloat))                      \
  X(void, glUniform4f, (GLint, GLfloat, GLfloat, GLfloat, GLfloat))             \
  X(void, glUniformMatrix4fv, (GLint, GLsizei, GLboolean, const GLfloat *))     \
  X(void, glActiveTexture, (GLenum))                                            \
  X(void, glGenerateMipmap, (GLenum))                                           \
  X(void, glGenFramebuffers, (GLsizei, GLuint *))                               \
  X(void, glBindFramebuffer, (GLenum, GLuint))                                  \
  X(void, glDeleteFramebuffers, (GLsizei, const GLuint *))                      \
  X(void, glFramebufferTexture2D, (GLenum, GLenum, GLenum, GLuint, GLint))      \
  X(GLenum, glCheckFramebufferStatus, (GLenum))

#define TRAILS_DECLARE_GL_FN(ret, name, args) \
  typedef ret(APIENTRY* name##Proc)args;      \
  extern name##Proc name;
TRAILS_GL_FUNCTIONS(TRAILS_DECLARE_GL_FN)
#undef TRAILS_DECLARE_GL_FN

namespace trails::gl {

/** Resolves every entry point above. Returns false (and logs) on failure. */
bool loadFunctions();

/** Drains the GL error queue, printing anything it finds. Debug aid. */
void checkErrors(const char* where);

}  // namespace trails::gl
