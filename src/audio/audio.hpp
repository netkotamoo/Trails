#pragma once
// ---------------------------------------------------------------------------
// Milestone 6a+: hybrid recorded + procedural bike audio.
//
// Real recorded mountain-bike clips (embedded Ogg Vorbis in sound_blob.hpp,
// decoded once into memory via stb_vorbis) drive the drivetrain, freehub
// coasting, braking skids, gravel crunch, wooden bridges/wallrides, suspension
// damper strokes, bunny-hop/jump launches, landings, rocky stair/stone chatter,
// covered-bridge/tunnel pass-throughs, gate/checkpoint flybys ("prolaz"),
// glancing obstacle scrapes, and crashes (with the bicycle bell ring surgically
// filtered out of crashsoundthatshouldnothavethebellring.ogg).
//
// Procedural DSP stays for stereo speed/airtime wind, quiet mountain ambience
// and birdsong, UI/checkpoint chimes, and ragdoll limb thuds.
//
// AudioSynth remains 100% device-free and thread-free so headless --selftest
// can render and measure every loop and one-shot deterministically.
// ---------------------------------------------------------------------------

#include <array>
#include <atomic>
#include <cstdint>

namespace trails {

/** What the game tells the mixer about the current frame. */
struct AudioState {
  float speed = 0.0f;      // horizontal speed, m/s
  float speedMax = 25.0f;  // the speed that counts as "full tilt"
  bool grounded = true;    // wheels on the surface
  bool tucked = false;     // aero tuck: less wind roar
  bool pedaling = false;   // the rider is driving the cranks
  float pedalRPM = 0.0f;   // cadence, crank revolutions per minute
  float braking = 0.0f;    // 0..1, brake demand while moving on ground
  bool wallride = false;   // riding a steep banked wooden wallride/feature
  float airTime = 0.0f;    // seconds since the wheels left the ground
  int surface = 0;         // SurfaceType: 0 dirt, 1 grass, 2 rock, 3 wood, 4 gravel
};

/** Fire-and-forget sounds, raised by gameplay and animation events. */
enum class Sfx {
  kLandingSoft,
  kLandingHard,
  kCrash,
  kSpring,          // hydraulic fork/shock compression & rebound stroke
  kUiClick,
  kCheckpoint,
  kBodyImpact,      // a limb or the torso hitting the ground
  kHelmetImpact,    // the head/helmet knocking off something hard
  kMetalScrape,     // the frame or a component scraping during ragdoll
  kClothRustle,     // clothing and pack rustling as the rider tumbles
  kJumpLaunch,      // bunny-hop pop or lip takeoff
  kBrakeSkid,       // sharp rear-tyre brake lock transient
  kStairsStones,    // rapid rocky chatter down stones / stairs / drops
  kTunnelPass,      // riding into/through a wooden tunnel or covered bridge
  kGatePass,        // "prolaz": passing start gate, checkpoint cairn, or finish arch
  kObstacleScrape,  // glancing bump/scrape against tree, rock, or guardrail while riding
};

/**
 * Which part of the rider a ragdoll bone impact came from. The audio layer
 * picks the material off this: a head hit rings the helmet shell, hands and
 * feet are soft body, everything else is a plain body thud.
 */
enum class Limb : int {
  kHead = 0,
  kTorso = 1,
  kHand = 2,
  kFoot = 3,
  kLimb = 4,  // a generic arm or leg segment
};

/**
 * The mixer: continuous recorded loops (coasting, pedalling, freehub buzz,
 * braking, wooden bridges/wallrides, gravel), procedural stereo wind and
 * mountain ambience, plus a pool of recorded & procedural one-shot voices.
 */
class AudioSynth {
 public:
  void prepare(double sampleRate);
  void setState(const AudioState& state);
  void setVolumes(float master, float effects, float ambient);
  void trigger(Sfx sfx, float strength);

  /**
   * A ragdoll bone/helmet impact, scaled by the closing speed in m/s. Picks
   * the material off `limb` (see Limb) and honours a per-event cooldown.
   */
  void triggerBoneImpact(int limb, float speed);

  /** How many one-shot voices are currently sounding (0..kMaxVoices). */
  int activeVoices() const;

  /** How many embedded Ogg Vorbis recordings decoded cleanly (expected: 23). */
  static int loadedClipCount();

  /** Writes `frames` interleaved stereo samples (L,R) into `out`. */
  void render(float* out, int frames);

  /** Peak absolute sample and RMS of the last rendered block. */
  float lastPeak() const { return peak_; }
  float lastRms() const { return rms_; }

 private:
  enum class Kind {
    kLandingSoft = 0,
    kLandingHard,
    kCrash,
    kSpring,
    kUiClick,
    kCheckpoint,
    kChirp,
    kBodyImpact,
    kHelmetImpact,
    kMetalScrape,
    kClothRustle,
    kJumpLaunch,
    kBrakeSkid,
    kStairsStones,
    kTunnelPass,
    kGatePass,
    kObstacleScrape,
    kCount
  };

  struct Voice {
    bool active = false;
    bool ambient = false;     // routed to the ambient fader rather than effects
    bool useSample = false;   // true: plays a prepared stereo bank slice
    int bankSlot = -1;        // index into the prepared one-shot sample bank
    double cursor = 0.0;      // fractional frame index in the sample slice
    Kind kind = Kind::kLandingSoft;
    float t = 0.0f;
    float duration = 0.0f;
    float gain = 0.0f;
    float phase = 0.0f;
    float phase2 = 0.0f;
    float lp = 0.0f;
    float lp2 = 0.0f;
    float pitchScale = 1.0f;  // per-voice random pitch multiplier, ~±6%
    float pan = 0.0f;         // -1 hard left .. +1 hard right (balance law)
    uint32_t rng = 1u;
  };

  static constexpr int kMaxVoices = 16;
  static constexpr int kKindCount = static_cast<int>(Kind::kCount);

  static float cooldownSeconds(Kind kind);

  float noise(uint32_t& rng) const;
  /** Starts a voice only if its per-event cooldown has elapsed; else drops it. */
  bool tryTrigger(Kind kind, float gain);
  void startVoice(Kind kind, float gain, int forcedBankSlot = -1);
  void voiceSampleStereo(Voice& voice, float dt, float& outL, float& outR);

  double sampleRate_ = 48000.0;
  AudioState state_{};
  float master_ = 1.0f;
  float effects_ = 1.0f;
  float ambient_ = 1.0f;

  uint32_t rng_ = 0x9e3779b9u;
  uint32_t variantCounter_[kKindCount]{};

  // One-pole filter coefficients, worked out once for the chosen sample rate.
  float lpBright_ = 0.2f;   // ~4 kHz
  float lpMid_ = 0.1f;      // ~800 Hz
  float lpDull_ = 0.025f;   // ~200 Hz
  float lpAmbient_ = 0.06f;

  // Continuous procedural wind & ambient layers.
  float windA_ = 0.0f, windB_ = 0.0f;    // left, two low-pass stages
  float windAR_ = 0.0f, windBR_ = 0.0f;  // right, decorrelated for width
  float gust_ = 0.0f;
  float gustVel_ = 0.0f;
  float ambA_ = 0.0f, ambB_ = 0.0f;
  float chirpTimer_ = 2.0f;

  // Continuous recorded-loop cursors and smooth mix envelopes.
  double coastCursor_ = 0.0;
  double pedalCursor_ = 0.0;
  double freehubCursor_ = 0.0;
  double brakeCursorA_ = 0.0;
  double brakeCursorB_ = 0.0;
  double woodCursorA_ = 0.0;
  double woodCursorB_ = 0.0;
  double gravelCursor_ = 0.0;

  float coastMix_ = 0.0f;
  float pedalMix_ = 0.0f;
  float brakeMix_ = 0.0f;
  float woodMix_ = 0.0f;
  float wallrideMix_ = 0.0f;
  float gravelMix_ = 0.0f;

  // Crash ducking of the ambient bus only.
  float duckGain_ = 1.0f;
  float duckTimer_ = 0.0f;
  float duckAttackCoef_ = 0.05f;
  float duckReleaseCoef_ = 0.001f;

  // Per-event cooldowns, indexed by Kind, in seconds. Decremented in render().
  std::array<float, kKindCount> cooldown_{};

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
  /** Queues a ragdoll bone/helmet impact at the given closing speed (m/s). */
  void playBoneImpact(int limb, float speed);
  void setVolumes(float master, float effects, float ambient);

  /** Voices sounding on the audio thread right now (0..kMaxVoices). */
  int activeVoices() const;

 private:
  struct Impl;
  Impl* impl_ = nullptr;
};

}  // namespace trails
