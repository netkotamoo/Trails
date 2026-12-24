#pragma once
// ---------------------------------------------------------------------------
// Embedded 256x256 RGBA8 application logo, compiled into the binary by CMake
// from assets/logo_256.rgba so the window icon, Main Menu and Loading screen
// work from a single self-contained executable with no external files.
// ---------------------------------------------------------------------------

#include <cstddef>
#include <vector>

namespace trails::logoblob {

inline constexpr int kLogoWidth = 256;
inline constexpr int kLogoHeight = 256;
inline constexpr int kLogoBytes = kLogoWidth * kLogoHeight * 4;

struct Blob {
  const char* const* chunks;
  int chunkCount;
  std::size_t bytes;
};

/** Hex-encoded 256x256 RGBA8 pixels (generated/logo_blob.cpp). */
Blob logo256();

/** Decodes the embedded 256x256 RGBA8 image into `outPixels` (262,144 bytes).
 *  Returns true when the full image was decoded cleanly. */
bool decodeLogo256(std::vector<unsigned char>& outPixels);

/** Box-downsamples the 256x256 RGBA8 image to `targetSize` (power-of-two factor,
 *  e.g. 64, 48, 32, 16) for crisp multi-size GLFW window/taskbar icons. */
void downsampleRgba(const std::vector<unsigned char>& src256, int targetSize,
                    std::vector<unsigned char>& outPixels);

}  // namespace trails::logoblob
