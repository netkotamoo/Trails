#pragma once
// ---------------------------------------------------------------------------
// Milestone 6a: audio.
//
// Every sound here is synthesised in code - the brief asks for procedural wind
// and tyre noise, and it says to synthesise the rest rather than reach for
// anything with a licensing question attached. That keeps the game to a single
// self-contained .exe with no asset folder to ship or mislay.
//
// The mixer (AudioSynth) is deliberately free of any device or thread, so the
// self-test can render it headlessly and measure exactly what comes out. The
// device wrapper (Audio) only feeds it parameters and fires one-shots at it.
// ---------------------------------------------------------------------------

#include <atomic>
#include <cstdint>

namespace trails {

/** What the game tells the mixer about the current frame. */
struct AudioState {
  float speed = 0.0f;      // horizontal speed, m/s
  float speedMax = 25.0f;  // the speed that counts as "full tilt"
  bool grounded = true;    // wheels on the dirt; the tyre rolls only then
  bool tucked = false;     // aero tuck: less wind roar
};

/** Fire-and-forget sounds, raised by gameplay events. */
enum class Sfx {
  kLandingSoft,
  kLandingHard,
  kCrash,
  kSpring,
  kUiClick,
  kCheckpoint,
};

/**
 * The mixer: wind, tyre roll, an ambient bed and a pool of one-shot voices,
 * summed to stereo. Pure DSP, no device and no threads, so it can be driven
 * directly by the self-test.
 */
class AudioSynth {
 public:
  void prepare(double sampleRate);
  void setState(const AudioState& state);
  void setVolumes(float master, float effects, float ambient);
  void trigger(Sfx sfx, float strength);

  /** Writes `frames` interleaved stereo samples (L,R) into `out`. */
  void render(float* out, int frames);

  /** Peak absolute sample and RMS of the last rendered block. */
  float lastPeak() const { return peak_; }
  float lastRms() const { return rms_; }

 private:
  enum class Kind { kLandingSoft, kLandingHard, kCrash, kSpring, kUiClick, kCheckpoint, kChirp };

  struct Voice {
    bool active = false;
    bool ambient = false;  // routed to the ambient fader rather than the effects one
    Kind kind = Kind::kLandingSoft;
    float t = 0.0f;
    float duration = 0.0f;
    float gain = 0.0f;
    float phase = 0.0f;
    float phase2 = 0.0f;
    float lp = 0.0f;
    uint32_t rng = 1u;
  };

  float noise(uint32_t& rng) const;
  void startVoice(Kind kind, float gain);
  float voiceSample(Voice& voice, float dt);

  double sampleRate_ = 48000.0;
  AudioState state_{};
  float master_ = 1.0f;
  float effects_ = 1.0f;
  float ambient_ = 1.0f;

  uint32_t rng_ = 0x9e3779b9u;

  // One-pole filter coefficients, worked out once for the chosen sample rate.
  float lpBright_ = 0.2f;  // ~4 kHz
  float lpMid_ = 0.1f;     // ~800 Hz
  float lpDull_ = 0.025f;  // ~200 Hz
  float lpAmbient_ = 0.06f;
  float hpTire_ = 0.967f;  // ~250 Hz: keeps the tyre out of the mud

  // Continuous layers.
  float windA_ = 0.0f, windB_ = 0.0f;    // left, two low-pass stages
  float windAR_ = 0.0f, windBR_ = 0.0f;  // right, decorrelated for width
  float gust_ = 0.0f;
  float gustVel_ = 0.0f;
  float tirePrev_ = 0.0f, tireHp_ = 0.0f, tireLp_ = 0.0f;
  float surface_ = 0.0f, surfaceVel_ = 0.0f;
  float chainPrev_ = 0.0f, chainHp_ = 0.0f, chainLp_ = 0.0f;
  float chainPhase_ = 0.0f, chainTick_ = 0.0f;
  float ambA_ = 0.0f, ambB_ = 0.0f;
  float chirpTimer_ = 2.0f;

  static constexpr int kMaxVoices = 12;
  Voice voices_[kMaxVoices];

  float peak_ = 0.0f;
  float rms_ = 0.0f;
};

/**
 * The device wrapper: opens a playback stream and pumps the mixer from the
 * audio thread. `init` can be asked for a silent "null" backend, which is how
 * the self-test exercises the real startup path without needing a sound card.
 */
class Audio {
 public:
  Audio();
  ~Audio();
  Audio(const Audio&) = delete;
  Audio& operator=(const Audio&) = delete;

  bool init(bool nullDevice = false);
  void shutdown();

  /** True once a device has been opened and started. */
  bool running() const;

  void update(const AudioState& state);
  void play(Sfx sfx, float strength = 1.0f);
  void setVolumes(float master, float effects, float ambient);

 private:
  struct Impl;
  Impl* impl_ = nullptr;
};

}  // namespace trails
