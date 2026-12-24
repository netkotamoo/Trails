#pragma once
// ---------------------------------------------------------------------------
// Embedded Ogg Vorbis recordings (assets/sounds/*.ogg), compiled into the
// binary by CMake so Trails ships as one self-contained executable.
// ---------------------------------------------------------------------------

#include <cstddef>

namespace trails::soundblob {

enum class ClipId : int {
  kCrash1 = 0,          // actuallysoundslikecrashing.ogg
  kCrash2 = 1,          // actuallysoundslikecrashing2.ogg
  kCrash3 = 2,          // crash.ogg
  kCrashNoBell = 3,     // crashsoundthatshouldnothavethebellring.ogg (bell removed)
  kBrake1 = 4,          // brakeingsound.ogg
  kBrake2 = 5,          // morebraking.ogg
  kStairsStones = 6,    // downthestairsorstones.ogg
  kDrivetrain = 7,      // drivetrain.ogg
  kGravel = 8,          // gravel.ogg
  kJump1 = 9,           // jump1.ogg
  kJump2 = 10,          // jump2.ogg
  kJump3 = 11,          // jump3.ogg
  kJump4 = 12,          // jump4.ogg
  kJump5 = 13,          // jump5.ogg
  kWoodBridge1 = 14,    // wallridesandwoodenbridges.ogg
  kWoodBridge2 = 15,    // morewallridesandbridges.ogg
  kPassThrough1 = 16,   // passingtrough.ogg
  kPassThrough2 = 17,   // passingtrough2.ogg
  kProlaz = 18,         // prolaz.ogg
  kRollingCoast = 19,   // rollingwithoutpeddaling.ogg
  kSuspension1 = 20,    // suspension.ogg
  kSuspension2 = 21,    // suspension2.ogg
  kObstacleScrape = 22, // touchingsmtwhiledriving.ogg
  kCount = 23
};

inline constexpr int kClipCount = static_cast<int>(ClipId::kCount);

struct Blob {
  const char* const* chunks;
  int chunkCount;
  std::size_t bytes;
};

/** Returns the hex-encoded Ogg Vorbis blob for one clip (generated/sound_blobs.cpp). */
Blob clip(ClipId id);

}  // namespace trails::soundblob
