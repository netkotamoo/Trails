#include "audio/audio.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <vector>

#include "audio/sound_blob.hpp"

// Third-party single-file headers: miniaudio.h pulls in <windows.h>, so it MUST
// precede stb_vorbis.c (which defines single-letter internal macros C, L, R).
#if defined(_MSC_VER)
#pragma warning(push, 0)
#endif
#define MINIAUDIO_IMPLEMENTATION
#define MA_NO_DECODING
#define MA_NO_ENCODING
#define MA_NO_GENERATION
#define MA_NO_RESOURCE_MANAGER
#define MA_NO_NODE_GRAPH
#include "miniaudio.h"

#include "stb_vorbis.c"
#ifdef L
#undef L
#endif
#ifdef C
#undef C
#endif
#ifdef R
#undef R
#endif
#if defined(_MSC_VER)
#pragma warning(pop)
#endif

namespace trails {
namespace {

constexpr float kPi = 3.14159265358979f;

// Continuous-layer gains, balanced so the real bike recordings (tyres, chain,
// freehub, braking, wood bridges, gravel) always sit clearly above the wind.
constexpr float kWindGain = 0.28f;
constexpr float kCoastGain = 0.64f;
constexpr float kFreehubGain = 0.36f;
constexpr float kPedalLoopGain = 0.72f;
constexpr float kBrakeLoopGain = 0.64f;
constexpr float kWoodLoopGain = 0.68f;
constexpr float kWallrideLoopGain = 0.50f;
constexpr float kGravelLoopGain = 0.58f;
constexpr float kAmbientGain = 0.045f;
constexpr float kChirpGain = 0.11f;

// --- Per-event cooldowns (seconds) ---------------------------------------
constexpr float kCooldownLandingSoft = 0.10f;
constexpr float kCooldownLandingHard = 0.12f;
constexpr float kCooldownCrash = 0.35f;
constexpr float kCooldownSpring = 0.11f;
constexpr float kCooldownUiClick = 0.03f;
constexpr float kCooldownCheckpoint = 0.20f;
constexpr float kCooldownChirp = 0.50f;
constexpr float kCooldownBodyImpact = 0.06f;
constexpr float kCooldownHelmetImpact = 0.06f;
constexpr float kCooldownMetalScrape = 0.15f;
constexpr float kCooldownClothRustle = 0.08f;
constexpr float kCooldownJumpLaunch = 0.14f;
constexpr float kCooldownBrakeSkid = 0.24f;
constexpr float kCooldownStairsStones = 0.28f;
constexpr float kCooldownTunnelPass = 0.65f;
constexpr float kCooldownGatePass = 0.30f;
constexpr float kCooldownObstacleScrape = 0.22f;

// --- One-shot randomisation ----------------------------------------------
constexpr float kPitchJitter = 0.06f;   // ±6%
constexpr float kGainJitterDb = 1.5f;   // dB

// --- Airtime wind ---------------------------------------------------------
constexpr float kAirWindSpan = 1500.0f;
constexpr float kAirWindGain = 0.5f;
constexpr float kAirtimeFull = 1.5f;

// --- Crossfade time constants --------------------------------------------
constexpr float kPedalXfade = 0.080f;
constexpr float kSurfaceXfade = 0.090f;
constexpr float kBrakeXfade = 0.055f;

// --- Crash ducking (ambient bus only) ------------------------------------
constexpr float kCrashDuckDb = 9.0f;
constexpr float kCrashDuckHold = 0.35f;
constexpr float kCrashDuckAttack = 0.010f;
constexpr float kCrashDuckRelease = 0.35f;

// --- Ragdoll bone-impact gains and thresholds ----------------------------
constexpr float kBoneMinSpeed = 2.0f;
constexpr float kBoneFullSpeed = 9.0f;
constexpr float kBoneScrapeThreshold = 0.6f;
constexpr float kBoneHelmetGain = 0.42f;
constexpr float kBoneBodyGain = 0.34f;
constexpr float kBoneSoftGain = 0.28f;
constexpr float kBoneClothGain = 0.20f;
constexpr float kBoneMetalGain = 0.32f;

float lowPassCoefficient(float cutoffHz, float sampleRate) {
  return 1.0f - std::exp(-2.0f * kPi * cutoffHz / sampleRate);
}

float timeConstantCoefficient(float tauSeconds, float sampleRate) {
  return 1.0f - std::exp(-1.0f / (tauSeconds * sampleRate));
}

float dbToGain(float db) { return std::pow(10.0f, db / 20.0f); }

const float kCrashDuckGain = dbToGain(-kCrashDuckDb);

int hexDigit(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  const char lower = static_cast<char>(c | 0x20);
  if (lower >= 'a' && lower <= 'f') return lower - 'a' + 10;
  return 0;
}

// ---------------------------------------------------------------------------
// Decoded sample bank (initialized once, immutable thereafter).
// ---------------------------------------------------------------------------
struct StereoClip {
  std::vector<float> samples;  // interleaved L, R
  int frames = 0;
  int sampleRate = 44100;
};

struct BiquadFilter {
  double b0 = 1.0, b1 = 0.0, b2 = 0.0, a1 = 0.0, a2 = 0.0;
  double z1L = 0.0, z2L = 0.0, z1R = 0.0, z2R = 0.0;

  void setNotch(double freq, double q, double sr) {
    const double w0 = 2.0 * 3.14159265358979323846 * freq / sr;
    const double alpha = std::sin(w0) / (2.0 * q);
    const double cosw = std::cos(w0);
    const double a0 = 1.0 + alpha;
    b0 = 1.0 / a0;
    b1 = (-2.0 * cosw) / a0;
    b2 = 1.0 / a0;
    a1 = (-2.0 * cosw) / a0;
    a2 = (1.0 - alpha) / a0;
  }

  void setLowPass(double freq, double q, double sr) {
    const double w0 = 2.0 * 3.14159265358979323846 * freq / sr;
    const double alpha = std::sin(w0) / (2.0 * q);
    const double cosw = std::cos(w0);
    const double a0 = 1.0 + alpha;
    b0 = ((1.0 - cosw) * 0.5) / a0;
    b1 = (1.0 - cosw) / a0;
    b2 = ((1.0 - cosw) * 0.5) / a0;
    a1 = (-2.0 * cosw) / a0;
    a2 = (1.0 - alpha) / a0;
  }

  void step(float& l, float& r) {
    const double inL = l;
    const double outL = b0 * inL + z1L;
    z1L = b1 * inL - a1 * outL + z2L;
    z2L = b2 * inL - a2 * outL;

    const double inR = r;
    const double outR = b0 * inR + z1R;
    z1R = b1 * inR - a1 * outR + z2R;
    z2R = b2 * inR - a2 * outR;

    l = static_cast<float>(outL);
    r = static_cast<float>(outR);
  }
};

enum LoopSlot : int {
  kLoopCoast = 0,
  kLoopPedal,
  kLoopFreehub,
  kLoopBrakeA,
  kLoopBrakeB,
  kLoopWoodA,
  kLoopWoodB,
  kLoopGravel,
  kLoopCount
};

enum BankSlot : int {
  // Crashes (5 slices across the 4 crash files)
  kBankCrash1Heavy = 0,
  kBankCrash1Early,
  kBankCrash2,
  kBankCrash3,
  kBankCrashNoBell,
  // Jumps & landings (5 jump files)
  kBankJump1,
  kBankJump2,
  kBankJump3,
  kBankJump4,
  kBankJump5,
  // Hydraulic suspension strokes (6 slices across suspension.ogg & suspension2.ogg)
  kBankSus1A,
  kBankSus1B,
  kBankSus1C,
  kBankSus2A,
  kBankSus2B,
  kBankSus2C,
  // Braking skid transients
  kBankBrakeHit1,
  kBankBrakeHit2,
  // Terrain, tunnels, gates & obstacle scrapes
  kBankStairsStones,
  kBankTunnel1,
  kBankTunnel2,
  kBankProlaz,
  kBankObstacleScrape,
  kBankCount
};

struct SampleBank {
  bool ready = false;
  int decodedCount = 0;
  std::array<StereoClip, kLoopCount> loops;
  std::array<StereoClip, kBankCount> oneShots;
};

SampleBank g_bank;
std::once_flag g_bankOnce;

/** Decodes one hex-embedded Ogg Vorbis clip into interleaved stereo floats. */
bool decodeOggBlob(soundblob::ClipId id, StereoClip& out) {
  const soundblob::Blob blob = soundblob::clip(id);
  if (blob.chunks == nullptr || blob.chunkCount <= 0 || blob.bytes == 0) return false;

  std::vector<unsigned char> bytes(blob.bytes);
  std::size_t written = 0;
  for (int c = 0; c < blob.chunkCount; ++c) {
    const char* text = blob.chunks[c];
    if (text == nullptr) continue;
    for (std::size_t i = 0; text[i] != '\0' && text[i + 1] != '\0' && written < blob.bytes;
         i += 2) {
      bytes[written++] =
          static_cast<unsigned char>((hexDigit(text[i]) << 4) | hexDigit(text[i + 1]));
    }
  }
  if (written == 0) return false;

  int channels = 0;
  int sr = 0;
  short* pcm = nullptr;
  const int frames = stb_vorbis_decode_memory(bytes.data(), static_cast<int>(written),
                                              &channels, &sr, &pcm);
  if (frames <= 0 || pcm == nullptr || channels <= 0 || sr <= 0) {
    if (pcm != nullptr) std::free(pcm);
    return false;
  }

  out.sampleRate = sr;
  out.frames = frames;
  out.samples.resize(static_cast<std::size_t>(frames) * 2u);
  for (int i = 0; i < frames; ++i) {
    const float l = static_cast<float>(pcm[i * channels]) / 32768.0f;
    const float r =
        static_cast<float>(pcm[i * channels + (channels > 1 ? 1 : 0)]) / 32768.0f;
    out.samples[static_cast<std::size_t>(i) * 2u] = l;
    out.samples[static_cast<std::size_t>(i) * 2u + 1u] = r;
  }
  std::free(pcm);
  return true;
}

/** Extracts `[startSec, endSec]` with click-free fade-in/out and peak normalisation. */
StereoClip sliceOneShot(const StereoClip& src, float startSec, float endSec,
                        float fadeInSec = 0.004f, float fadeOutSec = 0.035f,
                        float targetPeak = 0.88f) {
  StereoClip out;
  if (src.frames <= 0 || src.sampleRate <= 0) return out;
  const int s0 = std::clamp(static_cast<int>(startSec * src.sampleRate), 0, src.frames - 1);
  const int s1 = std::clamp(static_cast<int>(endSec * src.sampleRate), s0 + 1, src.frames);
  const int len = s1 - s0;
  out.sampleRate = src.sampleRate;
  out.frames = len;
  out.samples.resize(static_cast<std::size_t>(len) * 2u);

  const int fadeInFrames = std::max(1, static_cast<int>(fadeInSec * src.sampleRate));
  const int fadeOutFrames = std::max(1, static_cast<int>(fadeOutSec * src.sampleRate));

  float peak = 1e-4f;
  for (int i = 0; i < len; ++i) {
    float env = 1.0f;
    if (i < fadeInFrames) env *= static_cast<float>(i) / static_cast<float>(fadeInFrames);
    if (len - 1 - i < fadeOutFrames) {
      env *= static_cast<float>(len - 1 - i) / static_cast<float>(fadeOutFrames);
    }
    const float l = src.samples[static_cast<std::size_t>(s0 + i) * 2u] * env;
    const float r = src.samples[static_cast<std::size_t>(s0 + i) * 2u + 1u] * env;
    out.samples[static_cast<std::size_t>(i) * 2u] = l;
    out.samples[static_cast<std::size_t>(i) * 2u + 1u] = r;
    peak = std::max(peak, std::max(std::abs(l), std::abs(r)));
  }

  const float scale = targetPeak / peak;
  for (float& v : out.samples) v *= scale;
  return out;
}

/** Extracts `[startSec, endSec]` and crossfades the tail into the head for a seamless loop. */
StereoClip makeSeamlessLoop(const StereoClip& src, float startSec, float endSec,
                            float xfadeSec = 0.080f, float targetRms = 0.14f) {
  StereoClip out;
  if (src.frames <= 0 || src.sampleRate <= 0) return out;
  const int s0 = std::clamp(static_cast<int>(startSec * src.sampleRate), 0, src.frames - 1);
  const int s1 = std::clamp(static_cast<int>(endSec * src.sampleRate), s0 + 1, src.frames);
  const int rawLen = s1 - s0;
  const int xfade = std::clamp(static_cast<int>(xfadeSec * src.sampleRate), 1, rawLen / 3);
  const int loopLen = rawLen - xfade;
  if (loopLen <= 0) return out;

  out.sampleRate = src.sampleRate;
  out.frames = loopLen;
  out.samples.resize(static_cast<std::size_t>(loopLen) * 2u);

  double sumSq = 0.0;
  for (int i = 0; i < loopLen; ++i) {
    float l = src.samples[static_cast<std::size_t>(s0 + i) * 2u];
    float r = src.samples[static_cast<std::size_t>(s0 + i) * 2u + 1u];
    if (i < xfade) {
      const float t = static_cast<float>(i) / static_cast<float>(xfade);
      const float wHead = std::sin(0.5f * kPi * t);
      const float wTail = std::cos(0.5f * kPi * t);
      const int tailIdx = s0 + loopLen + i;
      l = l * wHead + src.samples[static_cast<std::size_t>(tailIdx) * 2u] * wTail;
      r = r * wHead + src.samples[static_cast<std::size_t>(tailIdx) * 2u + 1u] * wTail;
    }
    out.samples[static_cast<std::size_t>(i) * 2u] = l;
    out.samples[static_cast<std::size_t>(i) * 2u + 1u] = r;
    sumSq += static_cast<double>(l) * l + static_cast<double>(r) * r;
  }

  const float rms = static_cast<float>(std::sqrt(sumSq / (2.0 * loopLen)));
  if (rms > 1e-5f) {
    const float gain = std::min(targetRms / rms, 3.5f);
    for (float& v : out.samples) v = std::clamp(v * gain, -0.95f, 0.95f);
  }
  return out;
}

/** Stitches the 6 active crunch bursts of gravel.ogg into one continuous gravel-roll loop. */
StereoClip buildDenseGravelLoop(const StereoClip& src) {
  struct Span {
    float a;
    float b;
  };
  constexpr Span kSpans[] = {
      {0.18f, 0.56f}, {1.18f, 1.64f}, {2.24f, 2.68f},
      {3.22f, 3.64f}, {4.36f, 4.72f}, {5.36f, 5.74f},
  };
  if (src.frames <= 0 || src.sampleRate <= 0) return StereoClip{};

  const int xfade = std::max(1, static_cast<int>(0.035f * src.sampleRate));
  std::vector<float> stitched;
  int totalFrames = 0;

  for (const Span& sp : kSpans) {
    const int s0 = std::clamp(static_cast<int>(sp.a * src.sampleRate), 0, src.frames - 1);
    const int s1 = std::clamp(static_cast<int>(sp.b * src.sampleRate), s0 + 1, src.frames);
    const int segLen = s1 - s0;
    if (segLen <= xfade * 2) continue;

    if (totalFrames == 0) {
      stitched.insert(stitched.end(),
                      src.samples.begin() + static_cast<std::ptrdiff_t>(s0) * 2,
                      src.samples.begin() + static_cast<std::ptrdiff_t>(s1) * 2);
      totalFrames = segLen;
    } else {
      const int overlapStart = totalFrames - xfade;
      for (int i = 0; i < xfade; ++i) {
        const float t = static_cast<float>(i) / static_cast<float>(xfade);
        const float wOld = std::cos(0.5f * kPi * t);
        const float wNew = std::sin(0.5f * kPi * t);
        stitched[static_cast<std::size_t>(overlapStart + i) * 2u] =
            stitched[static_cast<std::size_t>(overlapStart + i) * 2u] * wOld +
            src.samples[static_cast<std::size_t>(s0 + i) * 2u] * wNew;
        stitched[static_cast<std::size_t>(overlapStart + i) * 2u + 1u] =
            stitched[static_cast<std::size_t>(overlapStart + i) * 2u + 1u] * wOld +
            src.samples[static_cast<std::size_t>(s0 + i) * 2u + 1u] * wNew;
      }
      stitched.insert(stitched.end(),
                      src.samples.begin() + static_cast<std::ptrdiff_t>(s0 + xfade) * 2,
                      src.samples.begin() + static_cast<std::ptrdiff_t>(s1) * 2);
      totalFrames += segLen - xfade;
    }
  }

  StereoClip temp;
  temp.sampleRate = src.sampleRate;
  temp.frames = totalFrames;
  temp.samples = std::move(stitched);
  return makeSeamlessLoop(temp, 0.0f, static_cast<float>(totalFrames) / src.sampleRate,
                          0.050f, 0.14f);
}

/**
 * Surgically removes the high-Q bicycle bell ring partials from
 * crashsoundthatshouldnothavethebellring.ogg and trims leading dead air.
 */
StereoClip buildCleanedBellCrash(const StereoClip& src) {
  StereoClip out;
  if (src.frames <= 0 || src.sampleRate <= 0) return out;

  const double sr = static_cast<double>(src.sampleRate);
  const int s0 = std::clamp(static_cast<int>(0.23 * sr), 0, src.frames - 1);
  const int s1 = std::clamp(static_cast<int>(0.86 * sr), s0 + 1, src.frames);
  const int len = s1 - s0;

  // The exact resonant partials of the bicycle bell ring measured across 0.42..0.92 s.
  constexpr double kBellPartials[] = {
      910.0, 1150.0, 1300.0, 1680.0, 2140.0, 2740.0, 3460.0, 4140.0};
  std::array<BiquadFilter, 8> notches;
  for (std::size_t i = 0; i < notches.size(); ++i) {
    notches[i].setNotch(kBellPartials[i], 7.0, sr);
  }
  BiquadFilter tailLp;
  tailLp.setLowPass(1350.0, 0.707, sr);

  out.sampleRate = src.sampleRate;
  out.frames = len;
  out.samples.resize(static_cast<std::size_t>(len) * 2u);

  const float durSec = static_cast<float>(len) / static_cast<float>(sr);
  float peak = 1e-4f;
  for (int i = 0; i < len; ++i) {
    float l = src.samples[static_cast<std::size_t>(s0 + i) * 2u];
    float r = src.samples[static_cast<std::size_t>(s0 + i) * 2u + 1u];
    for (BiquadFilter& notch : notches) notch.step(l, r);

    float lLp = l;
    float rLp = r;
    tailLp.step(lLp, rLp);

    const float tSec = static_cast<float>(i) / static_cast<float>(sr);
    const float lpMix = std::clamp((tSec - 0.28f) / 0.18f, 0.0f, 0.85f);
    l = l * (1.0f - lpMix) + lLp * lpMix;
    r = r * (1.0f - lpMix) + rLp * lpMix;

    float env = std::min(1.0f, tSec / 0.005f);
    if (tSec > 0.42f && durSec > 0.43f) {
      const float rem = std::clamp(1.0f - (tSec - 0.42f) / (durSec - 0.42f), 0.0f, 1.0f);
      env *= rem * rem;
    }
    l *= env;
    r *= env;
    out.samples[static_cast<std::size_t>(i) * 2u] = l;
    out.samples[static_cast<std::size_t>(i) * 2u + 1u] = r;
    peak = std::max(peak, std::max(std::abs(l), std::abs(r)));
  }

  const float scale = 0.88f / peak;
  for (float& v : out.samples) v *= scale;
  return out;
}

void initSampleBank() {
  std::call_once(g_bankOnce, []() {
    std::array<StereoClip, soundblob::kClipCount> raw;
    int count = 0;
    for (int i = 0; i < soundblob::kClipCount; ++i) {
      if (decodeOggBlob(static_cast<soundblob::ClipId>(i), raw[static_cast<std::size_t>(i)])) {
        ++count;
      }
    }
    g_bank.decodedCount = count;

    using soundblob::ClipId;
    const auto& r = [&](ClipId id) -> const StereoClip& {
      return raw[static_cast<std::size_t>(id)];
    };

    // --- Continuous loops ---------------------------------------------------
    g_bank.loops[kLoopCoast] =
        makeSeamlessLoop(r(ClipId::kRollingCoast), 0.20f, 5.82f, 0.090f, 0.12f);
    g_bank.loops[kLoopPedal] =
        makeSeamlessLoop(r(ClipId::kDrivetrain), 6.20f, 14.10f, 0.090f, 0.14f);
    g_bank.loops[kLoopFreehub] =
        makeSeamlessLoop(r(ClipId::kDrivetrain), 14.70f, 19.20f, 0.090f, 0.13f);
    g_bank.loops[kLoopBrakeA] =
        makeSeamlessLoop(r(ClipId::kBrake1), 0.06f, 1.44f, 0.070f, 0.15f);
    g_bank.loops[kLoopBrakeB] =
        makeSeamlessLoop(r(ClipId::kBrake2), 0.06f, 1.46f, 0.070f, 0.15f);
    g_bank.loops[kLoopWoodA] =
        makeSeamlessLoop(r(ClipId::kWoodBridge1), 0.10f, 6.40f, 0.090f, 0.15f);
    g_bank.loops[kLoopWoodB] =
        makeSeamlessLoop(r(ClipId::kWoodBridge2), 0.08f, 3.22f, 0.080f, 0.15f);
    g_bank.loops[kLoopGravel] = buildDenseGravelLoop(r(ClipId::kGravel));

    // --- One-shot voices (leading silence trimmed so triggers hit instantly) -
    g_bank.oneShots[kBankCrash1Heavy] = sliceOneShot(r(ClipId::kCrash1), 1.54f, 2.52f);
    g_bank.oneShots[kBankCrash1Early] = sliceOneShot(r(ClipId::kCrash1), 0.15f, 0.58f);
    g_bank.oneShots[kBankCrash2] = sliceOneShot(r(ClipId::kCrash2), 0.015f, 0.80f);
    g_bank.oneShots[kBankCrash3] = sliceOneShot(r(ClipId::kCrash3), 0.065f, 1.12f);
    g_bank.oneShots[kBankCrashNoBell] = buildCleanedBellCrash(r(ClipId::kCrashNoBell));

    g_bank.oneShots[kBankJump1] = sliceOneShot(r(ClipId::kJump1), 0.145f, 1.18f);
    g_bank.oneShots[kBankJump2] = sliceOneShot(r(ClipId::kJump2), 0.185f, 0.82f);
    g_bank.oneShots[kBankJump3] = sliceOneShot(r(ClipId::kJump3), 0.325f, 0.95f);
    g_bank.oneShots[kBankJump4] = sliceOneShot(r(ClipId::kJump4), 0.085f, 1.18f);
    g_bank.oneShots[kBankJump5] = sliceOneShot(r(ClipId::kJump5), 0.365f, 0.74f);

    g_bank.oneShots[kBankSus1A] = sliceOneShot(r(ClipId::kSuspension1), 0.16f, 0.80f);
    g_bank.oneShots[kBankSus1B] = sliceOneShot(r(ClipId::kSuspension1), 2.35f, 3.12f);
    g_bank.oneShots[kBankSus1C] = sliceOneShot(r(ClipId::kSuspension1), 3.95f, 4.65f);
    g_bank.oneShots[kBankSus2A] = sliceOneShot(r(ClipId::kSuspension2), 0.01f, 0.66f);
    g_bank.oneShots[kBankSus2B] = sliceOneShot(r(ClipId::kSuspension2), 0.96f, 1.54f);
    g_bank.oneShots[kBankSus2C] = sliceOneShot(r(ClipId::kSuspension2), 1.60f, 2.28f);

    g_bank.oneShots[kBankBrakeHit1] = sliceOneShot(r(ClipId::kBrake1), 0.02f, 0.85f);
    g_bank.oneShots[kBankBrakeHit2] = sliceOneShot(r(ClipId::kBrake2), 0.02f, 0.90f);

    g_bank.oneShots[kBankStairsStones] =
        sliceOneShot(r(ClipId::kStairsStones), 0.145f, 1.03f);
    g_bank.oneShots[kBankTunnel1] =
        sliceOneShot(r(ClipId::kPassThrough1), 0.015f, 1.72f);
    g_bank.oneShots[kBankTunnel2] =
        sliceOneShot(r(ClipId::kPassThrough2), 0.015f, 1.97f);
    g_bank.oneShots[kBankProlaz] = sliceOneShot(r(ClipId::kProlaz), 0.025f, 1.17f);
    g_bank.oneShots[kBankObstacleScrape] =
        sliceOneShot(r(ClipId::kObstacleScrape), 0.045f, 1.62f);

    g_bank.ready = (count == soundblob::kClipCount);
  });
}

/** Linearly-interpolated stereo read from a loop buffer, advancing `cursor`. */
inline void sampleLoop(const StereoClip& clip, double& cursor, double step,
                       float& outL, float& outR) {
  if (clip.frames <= 1) {
    outL = 0.0f;
    outR = 0.0f;
    return;
  }
  const double len = static_cast<double>(clip.frames);
  while (cursor >= len) cursor -= len;
  while (cursor < 0.0) cursor += len;

  const int i0 = static_cast<int>(cursor);
  const int i1 = (i0 + 1 < clip.frames) ? (i0 + 1) : 0;
  const float frac = static_cast<float>(cursor - static_cast<double>(i0));

  const float l0 = clip.samples[static_cast<std::size_t>(i0) * 2u];
  const float r0 = clip.samples[static_cast<std::size_t>(i0) * 2u + 1u];
  const float l1 = clip.samples[static_cast<std::size_t>(i1) * 2u];
  const float r1 = clip.samples[static_cast<std::size_t>(i1) * 2u + 1u];

  outL = l0 + (l1 - l0) * frac;
  outR = r0 + (r1 - r0) * frac;
  cursor += step;
  if (cursor >= len) cursor -= len;
}

}  // namespace

// ---------------------------------------------------------------------------
// The mixer.
// ---------------------------------------------------------------------------

int AudioSynth::loadedClipCount() {
  initSampleBank();
  return g_bank.decodedCount;
}

void AudioSynth::prepare(double sampleRate) {
  initSampleBank();
  if (sampleRate > 0.0) sampleRate_ = sampleRate;
  const float sr = static_cast<float>(sampleRate_);

  lpBright_ = lowPassCoefficient(4000.0f, sr);
  lpMid_ = lowPassCoefficient(800.0f, sr);
  lpDull_ = lowPassCoefficient(200.0f, sr);
  lpAmbient_ = lowPassCoefficient(600.0f, sr);

  duckAttackCoef_ = timeConstantCoefficient(kCrashDuckAttack, sr);
  duckReleaseCoef_ = timeConstantCoefficient(kCrashDuckRelease, sr);

  windA_ = windB_ = windAR_ = windBR_ = 0.0f;
  gust_ = gustVel_ = 0.0f;
  ambA_ = ambB_ = 0.0f;
  chirpTimer_ = 2.0f;

  coastCursor_ = 0.0;
  pedalCursor_ = 0.0;
  freehubCursor_ = 0.0;
  brakeCursorA_ = 0.0;
  brakeCursorB_ = 0.0;
  woodCursorA_ = 0.0;
  woodCursorB_ = 0.0;
  gravelCursor_ = 0.0;

  coastMix_ = 0.0f;
  pedalMix_ = 0.0f;
  brakeMix_ = 0.0f;
  woodMix_ = 0.0f;
  wallrideMix_ = 0.0f;
  gravelMix_ = 0.0f;

  rng_ = 0x9e3779b9u;
  std::memset(variantCounter_, 0, sizeof(variantCounter_));

  duckGain_ = 1.0f;
  duckTimer_ = 0.0f;
  cooldown_.fill(0.0f);

  for (Voice& voice : voices_) voice = Voice{};

  peak_ = 0.0f;
  rms_ = 0.0f;
}

void AudioSynth::setState(const AudioState& state) { state_ = state; }

void AudioSynth::setVolumes(float master, float effects, float ambient) {
  master_ = std::clamp(master, 0.0f, 1.0f);
  effects_ = std::clamp(effects, 0.0f, 1.0f);
  ambient_ = std::clamp(ambient, 0.0f, 1.0f);
}

float AudioSynth::noise(uint32_t& rng) const {
  rng ^= rng << 13;
  rng ^= rng >> 17;
  rng ^= rng << 5;
  return static_cast<float>(rng & 0x00ffffffu) / 8388608.0f - 1.0f;
}

float AudioSynth::cooldownSeconds(Kind kind) {
  switch (kind) {
    case Kind::kLandingSoft: return kCooldownLandingSoft;
    case Kind::kLandingHard: return kCooldownLandingHard;
    case Kind::kCrash: return kCooldownCrash;
    case Kind::kSpring: return kCooldownSpring;
    case Kind::kUiClick: return kCooldownUiClick;
    case Kind::kCheckpoint: return kCooldownCheckpoint;
    case Kind::kChirp: return kCooldownChirp;
    case Kind::kBodyImpact: return kCooldownBodyImpact;
    case Kind::kHelmetImpact: return kCooldownHelmetImpact;
    case Kind::kMetalScrape: return kCooldownMetalScrape;
    case Kind::kClothRustle: return kCooldownClothRustle;
    case Kind::kJumpLaunch: return kCooldownJumpLaunch;
    case Kind::kBrakeSkid: return kCooldownBrakeSkid;
    case Kind::kStairsStones: return kCooldownStairsStones;
    case Kind::kTunnelPass: return kCooldownTunnelPass;
    case Kind::kGatePass: return kCooldownGatePass;
    case Kind::kObstacleScrape: return kCooldownObstacleScrape;
    case Kind::kCount: break;
  }
  return 0.0f;
}

bool AudioSynth::tryTrigger(Kind kind, float gain) {
  const int idx = static_cast<int>(kind);
  if (cooldown_[idx] > 0.0f) return false;
  cooldown_[idx] = cooldownSeconds(kind);
  startVoice(kind, gain);
  return true;
}

void AudioSynth::startVoice(Kind kind, float gain, int forcedBankSlot) {
  Voice* slot = nullptr;
  for (Voice& voice : voices_) {
    if (!voice.active) {
      slot = &voice;
      break;
    }
  }
  if (slot == nullptr) return;

  *slot = Voice{};
  slot->active = true;
  slot->kind = kind;
  slot->ambient = (kind == Kind::kChirp);
  slot->rng = rng_ | 1u;
  rng_ += 0x9e3779b9u;

  slot->pitchScale = 1.0f + kPitchJitter * noise(slot->rng);
  slot->gain = gain * dbToGain(kGainJitterDb * noise(slot->rng));

  float panSpread = 0.0f;
  switch (kind) {
    case Kind::kLandingSoft: panSpread = 0.18f; break;
    case Kind::kLandingHard: panSpread = 0.18f; break;
    case Kind::kCrash: panSpread = 0.15f; break;
    case Kind::kBodyImpact: panSpread = 0.40f; break;
    case Kind::kHelmetImpact: panSpread = 0.30f; break;
    case Kind::kMetalScrape: panSpread = 0.45f; break;
    case Kind::kClothRustle: panSpread = 0.55f; break;
    case Kind::kStairsStones: panSpread = 0.16f; break;
    case Kind::kTunnelPass: panSpread = 0.12f; break;
    case Kind::kGatePass: panSpread = 0.22f; break;
    case Kind::kObstacleScrape: panSpread = 0.38f; break;
    default: panSpread = 0.0f; break;
  }
  slot->pan = panSpread * noise(slot->rng);

  // Pick the recorded clip variant for recorded event kinds.
  int bankSlot = forcedBankSlot;
  if (bankSlot < 0) {
    const uint32_t v = variantCounter_[static_cast<int>(kind)]++;
    switch (kind) {
      case Kind::kCrash: {
        constexpr int kCrashSlots[] = {
            kBankCrashNoBell, kBankCrash2, kBankCrash1Heavy, kBankCrash3};
        bankSlot = kCrashSlots[v % 4u];
        break;
      }
      case Kind::kJumpLaunch: {
        constexpr int kLaunchSlots[] = {kBankJump2, kBankJump5, kBankJump3};
        bankSlot = kLaunchSlots[v % 3u];
        break;
      }
      case Kind::kLandingSoft: {
        constexpr int kSoftSlots[] = {kBankJump1, kBankJump3, kBankJump4};
        bankSlot = kSoftSlots[v % 3u];
        break;
      }
      case Kind::kLandingHard: {
        constexpr int kHardSlots[] = {kBankJump4, kBankJump2, kBankJump5, kBankJump1};
        bankSlot = kHardSlots[v % 4u];
        break;
      }
      case Kind::kSpring: {
        constexpr int kSusSlots[] = {
            kBankSus1A, kBankSus2A, kBankSus1B, kBankSus2B, kBankSus1C, kBankSus2C};
        bankSlot = kSusSlots[v % 6u];
        break;
      }
      case Kind::kBrakeSkid: {
        bankSlot = (v % 2u == 0u) ? kBankBrakeHit1 : kBankBrakeHit2;
        break;
      }
      case Kind::kStairsStones:
        bankSlot = kBankStairsStones;
        break;
      case Kind::kTunnelPass:
        bankSlot = (v % 2u == 0u) ? kBankTunnel1 : kBankTunnel2;
        break;
      case Kind::kGatePass:
        bankSlot = kBankProlaz;
        break;
      case Kind::kObstacleScrape:
        bankSlot = kBankObstacleScrape;
        break;
      case Kind::kMetalScrape:
        bankSlot = kBankCrash1Early;
        break;
      default:
        bankSlot = -1;
        break;
    }
  }

  if (bankSlot >= 0 && bankSlot < kBankCount && g_bank.oneShots[bankSlot].frames > 1) {
    slot->useSample = true;
    slot->bankSlot = bankSlot;
    slot->cursor = 0.0;
    const StereoClip& clip = g_bank.oneShots[bankSlot];
    slot->duration = static_cast<float>(clip.frames) /
                     (static_cast<float>(clip.sampleRate) * std::max(0.25f, slot->pitchScale));
    return;
  }

  // Procedural fallback / kept procedural kinds (UI, checkpoint, chirp, bone thuds).
  switch (kind) {
    case Kind::kUiClick: slot->duration = 0.08f; break;
    case Kind::kCheckpoint: slot->duration = 0.70f; break;
    case Kind::kChirp: slot->duration = 0.22f; break;
    case Kind::kBodyImpact: slot->duration = 0.30f; break;
    case Kind::kHelmetImpact: slot->duration = 0.35f; break;
    case Kind::kClothRustle: slot->duration = 0.28f; break;
    default: slot->duration = 0.45f; break;
  }
}

void AudioSynth::trigger(Sfx sfx, float strength) {
  const float gain = std::clamp(strength, 0.0f, 1.0f);
  switch (sfx) {
    case Sfx::kLandingSoft:
      tryTrigger(Kind::kLandingSoft, 0.56f * gain);
      break;
    case Sfx::kLandingHard:
      tryTrigger(Kind::kLandingHard, 0.76f * gain);
      break;
    case Sfx::kCrash:
      if (tryTrigger(Kind::kCrash, 0.88f * gain)) {
        duckTimer_ = kCrashDuckHold;
        // Layer a complementary crash clatter slice slightly lower for rich weight.
        if (gain > 0.55f) {
          const uint32_t v = variantCounter_[static_cast<int>(Kind::kCrash)];
          const int extra = (v % 2u == 0u) ? kBankCrash1Heavy : kBankCrash3;
          startVoice(Kind::kCrash, 0.52f * gain, extra);
        }
      }
      break;
    case Sfx::kSpring:
      tryTrigger(Kind::kSpring, 0.48f * gain);
      break;
    case Sfx::kUiClick:
      tryTrigger(Kind::kUiClick, 0.32f * gain);
      break;
    case Sfx::kCheckpoint:
      tryTrigger(Kind::kCheckpoint, 0.38f * gain);
      break;
    case Sfx::kBodyImpact:
      tryTrigger(Kind::kBodyImpact, kBoneBodyGain * gain);
      break;
    case Sfx::kHelmetImpact:
      tryTrigger(Kind::kHelmetImpact, kBoneHelmetGain * gain);
      break;
    case Sfx::kMetalScrape:
      tryTrigger(Kind::kMetalScrape, kBoneMetalGain * gain);
      break;
    case Sfx::kClothRustle:
      tryTrigger(Kind::kClothRustle, kBoneClothGain * gain);
      break;
    case Sfx::kJumpLaunch:
      tryTrigger(Kind::kJumpLaunch, 0.58f * gain);
      break;
    case Sfx::kBrakeSkid:
      tryTrigger(Kind::kBrakeSkid, 0.54f * gain);
      break;
    case Sfx::kStairsStones:
      tryTrigger(Kind::kStairsStones, 0.66f * gain);
      break;
    case Sfx::kTunnelPass:
      tryTrigger(Kind::kTunnelPass, 0.64f * gain);
      break;
    case Sfx::kGatePass:
      tryTrigger(Kind::kGatePass, 0.62f * gain);
      break;
    case Sfx::kObstacleScrape:
      tryTrigger(Kind::kObstacleScrape, 0.68f * gain);
      break;
  }
}

void AudioSynth::triggerBoneImpact(int limb, float speed) {
  const float strength =
      std::clamp((speed - kBoneMinSpeed) / (kBoneFullSpeed - kBoneMinSpeed), 0.0f, 1.0f);
  if (strength <= 0.0f) return;

  const float hit = 0.4f + 0.6f * strength;
  if (limb == static_cast<int>(Limb::kHead)) {
    tryTrigger(Kind::kHelmetImpact, kBoneHelmetGain * hit);
  } else if (limb == static_cast<int>(Limb::kHand) ||
             limb == static_cast<int>(Limb::kFoot)) {
    tryTrigger(Kind::kBodyImpact, kBoneSoftGain * hit);
  } else {
    tryTrigger(Kind::kBodyImpact, kBoneBodyGain * hit);
  }

  tryTrigger(Kind::kClothRustle, kBoneClothGain * strength);
  if (strength > kBoneScrapeThreshold) {
    tryTrigger(Kind::kMetalScrape, kBoneMetalGain * strength);
  }
}

int AudioSynth::activeVoices() const {
  int count = 0;
  for (const Voice& voice : voices_) {
    if (voice.active) ++count;
  }
  return count;
}

void AudioSynth::voiceSampleStereo(Voice& voice, float dt, float& outL, float& outR) {
  voice.t += dt;
  const float t = voice.t;

  if (voice.useSample && voice.bankSlot >= 0 && voice.bankSlot < kBankCount) {
    const StereoClip& clip = g_bank.oneShots[voice.bankSlot];
    const int i0 = static_cast<int>(voice.cursor);
    if (i0 >= clip.frames - 1) {
      voice.active = false;
      outL = 0.0f;
      outR = 0.0f;
      return;
    }
    const float frac = static_cast<float>(voice.cursor - static_cast<double>(i0));
    const float l0 = clip.samples[static_cast<std::size_t>(i0) * 2u];
    const float r0 = clip.samples[static_cast<std::size_t>(i0) * 2u + 1u];
    const float l1 = clip.samples[static_cast<std::size_t>(i0 + 1) * 2u];
    const float r1 = clip.samples[static_cast<std::size_t>(i0 + 1) * 2u + 1u];

    const float attack = std::min(t / 0.003f, 1.0f);
    const float g = voice.gain * attack;
    outL = (l0 + (l1 - l0) * frac) * g;
    outR = (r0 + (r1 - r0) * frac) * g;

    const double step =
        (static_cast<double>(clip.sampleRate) / sampleRate_) *
        static_cast<double>(voice.pitchScale);
    voice.cursor += step;
    if (voice.cursor >= static_cast<double>(clip.frames - 1)) voice.active = false;
    return;
  }

  // Procedural voices: UI click, checkpoint chime, birdsong chirp, ragdoll bone thuds.
  const float pdt = dt * voice.pitchScale;
  const float attack = std::min(t / 0.004f, 1.0f);
  float sample = 0.0f;

  switch (voice.kind) {
    case Kind::kUiClick: {
      voice.phase += 2.0f * kPi * 1500.0f * pdt;
      voice.lp += lpBright_ * (noise(voice.rng) - voice.lp);
      sample = std::sin(voice.phase) * std::exp(-t * 80.0f) * 0.60f;
      sample += voice.lp * std::exp(-t * 120.0f) * 0.60f;
      break;
    }
    case Kind::kCheckpoint: {
      voice.phase += 2.0f * kPi * 880.0f * pdt;
      voice.phase2 += 2.0f * kPi * 1318.5f * pdt;
      sample = (std::sin(voice.phase) * 0.6f + std::sin(voice.phase2) * 0.4f) *
               std::exp(-t * 4.0f);
      break;
    }
    case Kind::kChirp: {
      const float freq = 2100.0f + 900.0f * std::sin(t * 40.0f);
      voice.phase += 2.0f * kPi * freq * pdt;
      sample = std::sin(voice.phase) * std::exp(-t * 20.0f);
      break;
    }
    case Kind::kBodyImpact: {
      voice.phase += 2.0f * kPi * 96.0f * pdt;
      sample = std::sin(voice.phase) * std::exp(-t * 16.0f) * 0.95f;
      voice.lp += lpMid_ * (noise(voice.rng) - voice.lp);
      sample += voice.lp * std::exp(-t * 26.0f) * 0.55f;
      break;
    }
    case Kind::kHelmetImpact: {
      voice.phase += 2.0f * kPi * 210.0f * pdt;
      voice.phase2 += 2.0f * kPi * 430.0f * pdt;
      sample = (std::sin(voice.phase) * 0.70f + std::sin(voice.phase2) * 0.35f) *
               std::exp(-t * 22.0f);
      voice.lp += lpBright_ * (noise(voice.rng) - voice.lp);
      sample += voice.lp * std::exp(-t * 55.0f) * 0.45f;
      break;
    }
    case Kind::kClothRustle: {
      voice.lp += lpBright_ * (noise(voice.rng) - voice.lp);
      voice.lp2 += lpMid_ * (voice.lp - voice.lp2);
      const float band = voice.lp - voice.lp2;
      const float grains = 0.55f + 0.45f * std::sin(t * 95.0f);
      sample = band * std::exp(-t * 20.0f) * grains * 1.60f;
      break;
    }
    default: {
      voice.phase += 2.0f * kPi * 60.0f * pdt;
      voice.lp += lpMid_ * (noise(voice.rng) - voice.lp);
      sample = (std::sin(voice.phase) + voice.lp * 0.8f) * std::exp(-t * 9.0f);
      break;
    }
  }

  if (t >= voice.duration) voice.active = false;
  const float mono = sample * attack * voice.gain;
  outL = mono;
  outR = mono;
}

void AudioSynth::render(float* out, int frames) {
  if (out == nullptr || frames <= 0) {
    peak_ = 0.0f;
    rms_ = 0.0f;
    return;
  }

  const float sr = static_cast<float>(sampleRate_);
  const float dt = 1.0f / sr;

  const float blockSeconds = dt * static_cast<float>(frames);
  for (float& c : cooldown_) c = std::max(0.0f, c - blockSeconds);

  const float speed01 = state_.speedMax > 0.0f
                            ? std::clamp(state_.speed / state_.speedMax, 0.0f, 1.0f)
                            : 0.0f;
  const bool moving = state_.speed > 0.12f;

  // Procedural stereo wind: rises with speed, muffles in tuck, opens up in air.
  const float air01 = std::clamp(state_.airTime / kAirtimeFull, 0.0f, 1.0f);
  const float windCut = 300.0f + 1900.0f * speed01 + kAirWindSpan * air01;
  const float windCoef = lowPassCoefficient(windCut, sr);
  const float windGain = moving ? (kWindGain * std::pow(speed01, 1.25f) *
                                   (state_.tucked ? 0.72f : 1.0f) *
                                   (1.0f + kAirWindGain * air01))
                                : 0.0f;

  // Recorded loop targets and playback rates.
  const float cadence01 = std::clamp(state_.pedalRPM / 120.0f, 0.0f, 1.0f);
  const float pedalTarget = (state_.pedaling && moving) ? 1.0f : 0.0f;
  // Grounded rolling carries full tyre + coasting hub weight; airborne wheels
  // spin freely so only a quiet freehub whirr remains, dropping tyre roll out.
  const float coastTarget =
      !moving ? 0.0f : (state_.grounded ? std::pow(speed01, 0.85f) : 0.16f * speed01);
  const float brakeTarget =
      (state_.grounded && moving)
          ? (std::clamp(state_.braking, 0.0f, 1.0f) * std::clamp(state_.speed / 5.0f, 0.0f, 1.0f))
          : 0.0f;
  const float woodTarget =
      (state_.grounded && moving && state_.surface == 3) ? std::pow(speed01, 0.75f) : 0.0f;
  const float wallrideTarget =
      (state_.grounded && moving && (state_.wallride || (state_.surface == 3 && speed01 > 0.55f)))
          ? std::pow(speed01, 0.80f)
          : 0.0f;
  const float gravelTarget =
      (state_.grounded && moving && state_.surface == 4) ? std::pow(speed01, 0.80f) : 0.0f;

  const float pedalStep = dt / kPedalXfade;
  const float surfStep = dt / kSurfaceXfade;
  const float brakeStep = dt / kBrakeXfade;

  const auto slew = [](float& current, float target, float step) {
    if (current < target) current = std::min(target, current + step);
    else current = std::max(target, current - step);
  };

  const double rateScale =
      static_cast<double>(g_bank.loops[kLoopCoast].sampleRate > 0
                              ? g_bank.loops[kLoopCoast].sampleRate
                              : 44100) /
      sampleRate_;
  // Lock pitch tightly to real wheel speed and crank cadence so acceleration,
  // coasting, freehub whine and pedalling feel mechanically attached to the bike.
  const double coastStep = rateScale * (0.72 + 0.68 * static_cast<double>(speed01));
  const double freehubStep = rateScale * (0.75 + 0.65 * static_cast<double>(speed01));
  const double pedalLoopStep = rateScale * (0.76 + 0.58 * static_cast<double>(cadence01));
  const double brakeLoopStep = rateScale * (0.84 + 0.34 * static_cast<double>(speed01));
  const double woodStep = rateScale * (0.70 + 0.68 * static_cast<double>(speed01));
  const double gravelStep = rateScale * (0.72 + 0.64 * static_cast<double>(speed01));

  // Standing dead-still with no pedal/brake demand: snap continuous loop mixes to
  // zero so an idle bike with ambient muted is completely silent (< 1e-6 peak).
  if (!moving && !state_.pedaling && state_.braking <= 0.0f) {
    coastMix_ = 0.0f;
    pedalMix_ = 0.0f;
    brakeMix_ = 0.0f;
    woodMix_ = 0.0f;
    wallrideMix_ = 0.0f;
    gravelMix_ = 0.0f;
  }

  float peak = 0.0f;
  double sumSquares = 0.0;

  for (int i = 0; i < frames; ++i) {
    if (moving || state_.pedaling || state_.braking > 0.0f) {
      slew(coastMix_, coastTarget, surfStep);
      slew(pedalMix_, pedalTarget, pedalStep);
      slew(brakeMix_, brakeTarget, brakeStep);
      slew(woodMix_, woodTarget, surfStep);
      slew(wallrideMix_, wallrideTarget, surfStep);
      slew(gravelMix_, gravelTarget, surfStep);
    }

    // Wind gusts & decorrelated stereo wind.
    float windLeft = 0.0f;
    float windRight = 0.0f;
    if (windGain > 0.0f) {
      gustVel_ += noise(rng_) * 0.9f * dt;
      gustVel_ -= gust_ * 2.0f * dt;
      gustVel_ *= 0.999f;
      gust_ = std::clamp(gust_ + gustVel_ * dt, -1.0f, 1.0f);
      const float gustMix = 1.0f + 0.35f * gust_;

      windA_ += windCoef * (noise(rng_) - windA_);
      windB_ += windCoef * (windA_ - windB_);
      windAR_ += windCoef * (noise(rng_) - windAR_);
      windBR_ += windCoef * (windAR_ - windBR_);
      windLeft = windB_ * windGain * gustMix;
      windRight = windBR_ * windGain * gustMix;
    }

    // Continuous recorded layers.
    float loopL = 0.0f;
    float loopR = 0.0f;

    if (coastMix_ > 1e-5f) {
      float cL = 0.0f, cR = 0.0f;
      sampleLoop(g_bank.loops[kLoopCoast], coastCursor_, coastStep, cL, cR);
      // Rock surface sharpens tyre contact slightly; grass softens slightly.
      const float surfTrim = (state_.surface == 2) ? 1.15f : (state_.surface == 1 ? 0.88f : 1.0f);
      const float g = kCoastGain * coastMix_ * (1.0f - 0.45f * pedalMix_) * surfTrim;
      loopL += cL * g;
      loopR += cR * g;

      // Fast coasting freehub pawl buzz from drivetrain.ogg's second half.
      const float buzz = (1.0f - pedalMix_) * std::clamp((speed01 - 0.18f) / 0.82f, 0.0f, 1.0f);
      if (buzz > 1e-4f) {
        float fL = 0.0f, fR = 0.0f;
        sampleLoop(g_bank.loops[kLoopFreehub], freehubCursor_, freehubStep, fL, fR);
        const float fg = kFreehubGain * coastMix_ * buzz;
        loopL += fL * fg;
        loopR += fR * fg;
      }
    }

    if (pedalMix_ > 1e-5f) {
      float pL = 0.0f, pR = 0.0f;
      sampleLoop(g_bank.loops[kLoopPedal], pedalCursor_, pedalLoopStep, pL, pR);
      const float pg = kPedalLoopGain * pedalMix_ * (0.45f + 0.55f * cadence01);
      loopL += pL * pg;
      loopR += pR * pg;
    }

    if (brakeMix_ > 1e-5f) {
      float bAL = 0.0f, bAR = 0.0f, bBL = 0.0f, bBR = 0.0f;
      sampleLoop(g_bank.loops[kLoopBrakeA], brakeCursorA_, brakeLoopStep, bAL, bAR);
      sampleLoop(g_bank.loops[kLoopBrakeB], brakeCursorB_, brakeLoopStep * 0.96, bBL, bBR);
      const float bgA = kBrakeLoopGain * brakeMix_ * 0.65f;
      const float bgB = kBrakeLoopGain * brakeMix_ * brakeMix_ * 0.55f;
      loopL += bAL * bgA + bBL * bgB;
      loopR += bAR * bgA + bBR * bgB;
    }

    if (woodMix_ > 1e-5f) {
      float wL = 0.0f, wR = 0.0f;
      sampleLoop(g_bank.loops[kLoopWoodA], woodCursorA_, woodStep, wL, wR);
      loopL += wL * (kWoodLoopGain * woodMix_);
      loopR += wR * (kWoodLoopGain * woodMix_);
    }

    if (wallrideMix_ > 1e-5f) {
      float wrL = 0.0f, wrR = 0.0f;
      sampleLoop(g_bank.loops[kLoopWoodB], woodCursorB_, woodStep * 1.04, wrL, wrR);
      loopL += wrL * (kWallrideLoopGain * wallrideMix_);
      loopR += wrR * (kWallrideLoopGain * wallrideMix_);
    }

    if (gravelMix_ > 1e-5f) {
      float gL = 0.0f, gR = 0.0f;
      sampleLoop(g_bank.loops[kLoopGravel], gravelCursor_, gravelStep, gL, gR);
      loopL += gL * (kGravelLoopGain * gravelMix_);
      loopR += gR * (kGravelLoopGain * gravelMix_);
    }

    // Quiet procedural mountain ambience + sparse birdsong (ducked on crashes).
    ambA_ += lpAmbient_ * (noise(rng_) - ambA_);
    ambB_ += lpAmbient_ * (ambA_ - ambB_);
    const float ambience = ambB_ * kAmbientGain;

    if (duckTimer_ > 0.0f) duckTimer_ -= dt;
    const float duckTarget = (duckTimer_ > 0.0f) ? kCrashDuckGain : 1.0f;
    duckGain_ += (duckTarget - duckGain_) *
                 (duckTarget < duckGain_ ? duckAttackCoef_ : duckReleaseCoef_);

    chirpTimer_ -= dt;
    if (chirpTimer_ <= 0.0f) {
      chirpTimer_ = 2.5f + 4.0f * (0.5f + 0.5f * noise(rng_));
      tryTrigger(Kind::kChirp, kChirpGain);
    }

    float effectsLeft = 0.0f;
    float effectsRight = 0.0f;
    float ambientVoices = 0.0f;
    for (Voice& voice : voices_) {
      if (!voice.active) continue;
      float vL = 0.0f, vR = 0.0f;
      voiceSampleStereo(voice, dt, vL, vR);
      if (voice.ambient) {
        ambientVoices += 0.5f * (vL + vR);
      } else {
        effectsLeft += vL * (1.0f - std::max(0.0f, voice.pan));
        effectsRight += vR * (1.0f + std::min(0.0f, voice.pan));
      }
    }

    const float ambBus = ambient_ * duckGain_ * (ambience + ambientVoices);
    float left = effects_ * (windLeft + loopL + effectsLeft) + ambBus;
    float right = effects_ * (windRight + loopR + effectsRight) + ambBus;

    left = std::tanh(left * master_);
    right = std::tanh(right * master_);

    out[i * 2] = left;
    out[i * 2 + 1] = right;
    peak = std::max(peak, std::max(std::abs(left), std::abs(right)));
    sumSquares += static_cast<double>(left) * left + static_cast<double>(right) * right;
  }

  peak_ = peak;
  rms_ = static_cast<float>(std::sqrt(sumSquares / (2.0 * frames)));
}

// ---------------------------------------------------------------------------
// The device wrapper.
// ---------------------------------------------------------------------------

struct Audio::Impl {
  ma_device device{};
  ma_context context{};
  bool contextReady = false;
  bool deviceReady = false;
  AudioSynth synth;

  std::atomic<float> speed{0.0f};
  std::atomic<float> speedMax{25.0f};
  std::atomic<int> grounded{1};
  std::atomic<int> tucked{0};
  std::atomic<int> pedaling{0};
  std::atomic<float> pedalRPM{0.0f};
  std::atomic<float> braking{0.0f};
  std::atomic<int> wallride{0};
  std::atomic<float> airTime{0.0f};
  std::atomic<int> surface{0};
  std::atomic<float> master{1.0f};
  std::atomic<float> effects{1.0f};
  std::atomic<float> ambient{1.0f};
  std::atomic<int> voices{0};

  static constexpr uint32_t kQueueSize = 64;
  struct Event {
    Sfx sfx = Sfx::kUiClick;
    float strength = 1.0f;
    int limb = 0;
    bool bone = false;
  };
  Event queue[kQueueSize];
  std::atomic<uint32_t> head{0};
  std::atomic<uint32_t> tail{0};

  static void dataCallback(ma_device* device, void* output, const void* input,
                           ma_uint32 frameCount) {
    (void)input;
    auto* self = static_cast<Impl*>(device->pUserData);
    if (self != nullptr) self->mix(static_cast<float*>(output), frameCount);
  }

  void mix(float* out, ma_uint32 frames) {
    AudioState state;
    state.speed = speed.load(std::memory_order_relaxed);
    state.speedMax = speedMax.load(std::memory_order_relaxed);
    state.grounded = grounded.load(std::memory_order_relaxed) != 0;
    state.tucked = tucked.load(std::memory_order_relaxed) != 0;
    state.pedaling = pedaling.load(std::memory_order_relaxed) != 0;
    state.pedalRPM = pedalRPM.load(std::memory_order_relaxed);
    state.braking = braking.load(std::memory_order_relaxed);
    state.wallride = wallride.load(std::memory_order_relaxed) != 0;
    state.airTime = airTime.load(std::memory_order_relaxed);
    state.surface = surface.load(std::memory_order_relaxed);
    synth.setState(state);
    synth.setVolumes(master.load(std::memory_order_relaxed),
                     effects.load(std::memory_order_relaxed),
                     ambient.load(std::memory_order_relaxed));

    uint32_t t = tail.load(std::memory_order_acquire);
    const uint32_t h = head.load(std::memory_order_acquire);
    while (t != h) {
      const Event& event = queue[t];
      if (event.bone) {
        synth.triggerBoneImpact(event.limb, event.strength);
      } else {
        synth.trigger(event.sfx, event.strength);
      }
      t = (t + 1) % kQueueSize;
    }
    tail.store(t, std::memory_order_release);

    synth.render(out, static_cast<int>(frames));
    voices.store(synth.activeVoices(), std::memory_order_relaxed);
  }
};

Audio::Audio() = default;

Audio::~Audio() { shutdown(); }

bool Audio::init(bool nullDevice) {
  if (impl_ != nullptr) return impl_->deviceReady;

  impl_ = new Impl();

  ma_device_config config = ma_device_config_init(ma_device_type_playback);
  config.playback.format = ma_format_f32;
  config.playback.channels = 2;
  config.sampleRate = 48000;
  config.dataCallback = &Impl::dataCallback;
  config.pUserData = impl_;

  ma_context* context = nullptr;
  if (nullDevice) {
    ma_backend backends[] = {ma_backend_null};
    if (ma_context_init(backends, 1, nullptr, &impl_->context) != MA_SUCCESS) {
      delete impl_;
      impl_ = nullptr;
      return false;
    }
    impl_->contextReady = true;
    context = &impl_->context;
  }

  if (ma_device_init(context, &config, &impl_->device) != MA_SUCCESS) {
    if (impl_->contextReady) ma_context_uninit(&impl_->context);
    delete impl_;
    impl_ = nullptr;
    return false;
  }
  impl_->deviceReady = true;

  impl_->synth.prepare(static_cast<double>(impl_->device.sampleRate > 0
                                               ? impl_->device.sampleRate
                                               : 48000));

  if (ma_device_start(&impl_->device) != MA_SUCCESS) {
    ma_device_uninit(&impl_->device);
    if (impl_->contextReady) ma_context_uninit(&impl_->context);
    delete impl_;
    impl_ = nullptr;
    return false;
  }
  return true;
}

void Audio::shutdown() {
  if (impl_ == nullptr) return;
  if (impl_->deviceReady) ma_device_uninit(&impl_->device);
  if (impl_->contextReady) ma_context_uninit(&impl_->context);
  delete impl_;
  impl_ = nullptr;
}

bool Audio::running() const { return impl_ != nullptr && impl_->deviceReady; }

void Audio::update(const AudioState& state) {
  if (impl_ == nullptr) return;
  impl_->speed.store(state.speed, std::memory_order_relaxed);
  impl_->speedMax.store(state.speedMax, std::memory_order_relaxed);
  impl_->grounded.store(state.grounded ? 1 : 0, std::memory_order_relaxed);
  impl_->tucked.store(state.tucked ? 1 : 0, std::memory_order_relaxed);
  impl_->pedaling.store(state.pedaling ? 1 : 0, std::memory_order_relaxed);
  impl_->pedalRPM.store(state.pedalRPM, std::memory_order_relaxed);
  impl_->braking.store(state.braking, std::memory_order_relaxed);
  impl_->wallride.store(state.wallride ? 1 : 0, std::memory_order_relaxed);
  impl_->airTime.store(state.airTime, std::memory_order_relaxed);
  impl_->surface.store(state.surface, std::memory_order_relaxed);
}

void Audio::play(Sfx sfx, float strength) {
  if (impl_ == nullptr) return;
  const uint32_t h = impl_->head.load(std::memory_order_relaxed);
  const uint32_t next = (h + 1) % Impl::kQueueSize;
  if (next == impl_->tail.load(std::memory_order_acquire)) return;
  impl_->queue[h] = Impl::Event{sfx, strength, 0, false};
  impl_->head.store(next, std::memory_order_release);
}

void Audio::playBoneImpact(int limb, float speed) {
  if (impl_ == nullptr) return;
  const uint32_t h = impl_->head.load(std::memory_order_relaxed);
  const uint32_t next = (h + 1) % Impl::kQueueSize;
  if (next == impl_->tail.load(std::memory_order_acquire)) return;
  impl_->queue[h] = Impl::Event{Sfx::kBodyImpact, speed, limb, true};
  impl_->head.store(next, std::memory_order_release);
}

void Audio::setVolumes(float master, float effects, float ambient) {
  if (impl_ == nullptr) return;
  impl_->master.store(master, std::memory_order_relaxed);
  impl_->effects.store(effects, std::memory_order_relaxed);
  impl_->ambient.store(ambient, std::memory_order_relaxed);
}

int Audio::activeVoices() const {
  return impl_ != nullptr ? impl_->voices.load(std::memory_order_relaxed) : 0;
}

}  // namespace trails
