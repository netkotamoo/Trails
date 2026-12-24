#include "render/logo_blob.hpp"

#include <algorithm>

namespace trails::logoblob {
namespace {

int hexDigit(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  const char lower = static_cast<char>(c | 0x20);
  if (lower >= 'a' && lower <= 'f') return lower - 'a' + 10;
  return 0;
}

}  // namespace

bool decodeLogo256(std::vector<unsigned char>& outPixels) {
  const Blob blob = logo256();
  if (blob.chunks == nullptr || blob.chunkCount <= 0 ||
      blob.bytes != static_cast<std::size_t>(kLogoBytes)) {
    outPixels.clear();
    return false;
  }

  outPixels.resize(blob.bytes);
  std::size_t written = 0;
  for (int c = 0; c < blob.chunkCount; ++c) {
    const char* text = blob.chunks[c];
    if (text == nullptr) continue;
    for (std::size_t i = 0; text[i] != '\0' && text[i + 1] != '\0' && written < blob.bytes;
         i += 2) {
      outPixels[written++] =
          static_cast<unsigned char>((hexDigit(text[i]) << 4) | hexDigit(text[i + 1]));
    }
  }
  return written == blob.bytes;
}

void downsampleRgba(const std::vector<unsigned char>& src256, int targetSize,
                    std::vector<unsigned char>& outPixels) {
  if (targetSize <= 0 || src256.size() != static_cast<std::size_t>(kLogoBytes)) {
    outPixels.clear();
    return;
  }
  outPixels.resize(static_cast<std::size_t>(targetSize) * targetSize * 4u);
  const float scale = static_cast<float>(kLogoWidth) / static_cast<float>(targetSize);

  for (int y = 0; y < targetSize; ++y) {
    const int y0 = std::clamp(static_cast<int>(y * scale), 0, kLogoHeight - 1);
    const int y1 = std::clamp(static_cast<int>((y + 1) * scale), y0 + 1, kLogoHeight);
    for (int x = 0; x < targetSize; ++x) {
      const int x0 = std::clamp(static_cast<int>(x * scale), 0, kLogoWidth - 1);
      const int x1 = std::clamp(static_cast<int>((x + 1) * scale), x0 + 1, kLogoWidth);

      int sumR = 0, sumG = 0, sumB = 0, sumA = 0, count = 0;
      for (int sy = y0; sy < y1; ++sy) {
        for (int sx = x0; sx < x1; ++sx) {
          const std::size_t idx =
              (static_cast<std::size_t>(sy) * kLogoWidth + static_cast<std::size_t>(sx)) * 4u;
          sumR += src256[idx + 0];
          sumG += src256[idx + 1];
          sumB += src256[idx + 2];
          sumA += src256[idx + 3];
          ++count;
        }
      }
      const std::size_t dst =
          (static_cast<std::size_t>(y) * targetSize + static_cast<std::size_t>(x)) * 4u;
      const int denom = std::max(count, 1);
      outPixels[dst + 0] = static_cast<unsigned char>((sumR + denom / 2) / denom);
      outPixels[dst + 1] = static_cast<unsigned char>((sumG + denom / 2) / denom);
      outPixels[dst + 2] = static_cast<unsigned char>((sumB + denom / 2) / denom);
      outPixels[dst + 3] = static_cast<unsigned char>((sumA + denom / 2) / denom);
    }
  }
}

}  // namespace trails::logoblob
