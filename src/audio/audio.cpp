#include "audio/audio.hpp"

#include <algorithm>
#include <cmath>

// miniaudio is a single 4 MB header, and a lot of it is third-party decoders
// we have no use for: everything in this game is synthesised, so the decoding,
// encoding and generator halves are switched off to keep the build quick and
// the binary lean. If real recorded samples are ever added, drop
// MA_NO_DECODING and the file loaders come back.
//
// The warning level is dropped to zero across the include so its own /W4
// grumbles never reach the project's warning output.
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
#if defined(_MSC_VER)
#pragma warning(pop)
#endif

namespace trails {
namespace {

constexpr float kPi = 3.14159265358979f;

// Continuous-layer gains. Picked so a full-speed ride at the default volumes
// is a comfortable mix rather than something that has to be dialled back.
constexpr float kWindGain = 0.55f;
constexpr float kTireGain = 0.30f;
constexpr float kChainGain = 0.16f;
constexpr float kAmbientGain = 0.05f;
constexpr float kChirpGain = 0.12f;

// Wheel radius, so the freehub can tick once per pawl engagement as the wheel
// turns.
constexpr float kWheelRadius = 0.34f;

// A freehub has a ring of pawls inside it, and each one makes a small tick as
// it picks up drive. More per revolution reads as a finer, busier hub.
constexpr int kPawlsPerRevolution = 18;

float lowPassCoefficient(float cutoffHz, float sampleRate) {
  return 1.0f - std::exp(-2.0f * kPi * cutoffHz / sampleRate);
}

}  // namespace

// ---------------------------------------------------------------------------
// The mixer.
// ---------------------------------------------------------------------------

void AudioSynth::prepare(double sampleRate) {
  if (sampleRate > 0.0) sampleRate_ = sampleRate;
  const float sr = static_cast<float>(sampleRate_);

  lpBright_ = lowPassCoefficient(4000.0f, sr);
  lpMid_ = lowPassCoefficient(800.0f, sr);
  lpDull_ = lowPassCoefficient(200.0f, sr);
  lpAmbient_ = lowPassCoefficient(600.0f, sr);

  // The bike's own two bands. Both are taken high, well away from the wind.
  hpTire_ = lowPassCoefficient(2500.0f, sr);
  hpChain_ = lowPassCoefficient(2500.0f, sr);
  lpTop_ = lowPassCoefficient(13000.0f, sr);
  lpBody_ = lowPassCoefficient(150.0f, sr);

  // Per-sample decays, from how long each one takes to fade out.
  grainDecay_ = std::exp(-1.0f / (0.0015f * sr));  // one knob strike
  tickDecay_ = std::exp(-1.0f / (0.0060f * sr));   // one pawl engaging

  windA_ = windB_ = windAR_ = windBR_ = 0.0f;
  gust_ = gustVel_ = 0.0f;
  tireLoA_ = tireLoB_ = tireTop_ = tireBody_ = 0.0f;
  tireGrain_ = tireTimer_ = 0.0f;
  chainLoA_ = chainLoB_ = chainTop_ = 0.0f;
  chainPhase_ = chainTick_ = 0.0f;
  chainLope_ = chainLopeVel_ = 0.0f;
  ambA_ = ambB_ = 0.0f;
  chirpTimer_ = 2.0f;
  rng_ = 0x9e3779b9u;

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

void AudioSynth::startVoice(Kind kind, float gain) {
  Voice* slot = nullptr;
  for (Voice& voice : voices_) {
    if (!voice.active) {
      slot = &voice;
      break;
    }
  }
  if (slot == nullptr) return;  // every voice busy: drop it rather than cut one off

  *slot = Voice{};
  slot->active = true;
  slot->kind = kind;
  slot->gain = gain;
  slot->ambient = kind == Kind::kChirp;
  slot->rng = rng_ | 1u;
  rng_ += 0x9e3779b9u;

  switch (kind) {
    case Kind::kLandingSoft: slot->duration = 0.30f; break;
    case Kind::kLandingHard: slot->duration = 0.55f; break;
    case Kind::kCrash: slot->duration = 1.10f; break;
    case Kind::kSpring: slot->duration = 0.35f; break;
    case Kind::kUiClick: slot->duration = 0.08f; break;
    case Kind::kCheckpoint: slot->duration = 0.70f; break;
    case Kind::kChirp: slot->duration = 0.22f; break;
  }
}

void AudioSynth::trigger(Sfx sfx, float strength) {
  const float gain = std::clamp(strength, 0.0f, 1.0f);
  // The one-shots are the loudest things in the mix, so their gains are set to
  // leave headroom at the top rather than to sit right on the ceiling: even a
  // crash and the wind at full tilt together should not have to be clipped.
  switch (sfx) {
    case Sfx::kLandingSoft: startVoice(Kind::kLandingSoft, 0.45f * gain); break;
    case Sfx::kLandingHard: startVoice(Kind::kLandingHard, 0.62f * gain); break;
    case Sfx::kCrash: startVoice(Kind::kCrash, 0.72f * gain); break;
    case Sfx::kSpring: startVoice(Kind::kSpring, 0.28f * gain); break;
    case Sfx::kUiClick: startVoice(Kind::kUiClick, 0.32f * gain); break;
    case Sfx::kCheckpoint: startVoice(Kind::kCheckpoint, 0.40f * gain); break;
  }
}

float AudioSynth::voiceSample(Voice& voice, float dt) {
  voice.t += dt;
  const float t = voice.t;
  const float sr = static_cast<float>(sampleRate_);

  // A very short attack so nothing starts with a click of its own.
  const float attack = std::min(t / 0.004f, 1.0f);
  float sample = 0.0f;

  switch (voice.kind) {
    case Kind::kLandingSoft: {
      voice.phase += 2.0f * kPi * 72.0f / sr;
      sample = std::sin(voice.phase) * std::exp(-t * 12.0f) * 0.90f;
      voice.lp += lpDull_ * (noise(voice.rng) - voice.lp);
      sample += voice.lp * std::exp(-t * 18.0f) * 0.70f;
      break;
    }
    case Kind::kLandingHard: {
      voice.phase += 2.0f * kPi * 54.0f / sr;
      sample = std::sin(voice.phase) * std::exp(-t * 9.0f);
      voice.lp += lpMid_ * (noise(voice.rng) - voice.lp);
      sample += voice.lp * std::exp(-t * 12.0f) * 0.90f;
      // A short bright crack on top, so a hard landing reads as harder.
      voice.phase2 += 2.0f * kPi * 900.0f / sr;
      sample += std::sin(voice.phase2) * std::exp(-t * 40.0f) * 0.30f;
      break;
    }
    case Kind::kCrash: {
      voice.phase += 2.0f * kPi * 46.0f / sr;
      voice.phase2 += 2.0f * kPi * 247.0f / sr;
      voice.lp += lpBright_ * (noise(voice.rng) - voice.lp);
      sample = std::sin(voice.phase) * std::exp(-t * 5.0f);
      sample += std::sin(voice.phase2) * std::exp(-t * 10.0f) * 0.28f;
      sample += voice.lp * std::exp(-t * 6.0f) * 0.70f;
      break;
    }
    case Kind::kSpring: {
      // A quick downward sweep: the fork springing back after a compression.
      const float freq = 55.0f + 180.0f * std::exp(-t * 6.0f);
      voice.phase += 2.0f * kPi * freq / sr;
      sample = std::sin(voice.phase) * std::exp(-t * 7.0f);
      break;
    }
    case Kind::kUiClick: {
      voice.phase += 2.0f * kPi * 1500.0f / sr;
      voice.lp += lpBright_ * (noise(voice.rng) - voice.lp);
      sample = std::sin(voice.phase) * std::exp(-t * 80.0f) * 0.60f;
      sample += voice.lp * std::exp(-t * 120.0f) * 0.60f;
      break;
    }
    case Kind::kCheckpoint: {
      voice.phase += 2.0f * kPi * 880.0f / sr;
      voice.phase2 += 2.0f * kPi * 1318.5f / sr;
      sample = (std::sin(voice.phase) * 0.6f + std::sin(voice.phase2) * 0.4f) *
               std::exp(-t * 4.0f);
      break;
    }
    case Kind::kChirp: {
      const float freq = 2100.0f + 900.0f * std::sin(t * 40.0f);
      voice.phase += 2.0f * kPi * freq / sr;
      sample = std::sin(voice.phase) * std::exp(-t * 20.0f);
      break;
    }
  }

  if (t >= voice.duration) voice.active = false;
  return sample * attack * voice.gain;
}

void AudioSynth::render(float* out, int frames) {
  if (out == nullptr || frames <= 0) {
    peak_ = 0.0f;
    rms_ = 0.0f;
    return;
  }

  const float sr = static_cast<float>(sampleRate_);
  const float dt = 1.0f / sr;

  const float speed01 = state_.speedMax > 0.0f
                            ? std::clamp(state_.speed / state_.speedMax, 0.0f, 1.0f)
                            : 0.0f;

  // Wind: brighter and louder with speed, duller and quieter when tucked in.
  const float windCut = 300.0f + 1900.0f * speed01;
  const float windCoef = lowPassCoefficient(windCut, sr);
  const float windGain =
      kWindGain * std::pow(speed01, 1.25f) * (state_.tucked ? 0.72f : 1.0f);
  const float tireGain = state_.grounded ? kTireGain * std::pow(speed01, 1.10f) : 0.0f;

  // The drivetrain turns whenever the bike is moving. On the dirt the tyre
  // sits on top of it; in the air it is all you hear, which is what tells you
  // the bike is still rolling even with the wheels off the ground.
  const float chainGain = kChainGain * std::pow(speed01, 1.05f);
  const float revPerSecond = state_.speed / (2.0f * kPi * kWheelRadius);
  // The knob strike rate. A recording of a tyre on dirt peaks around 150-170
  // strikes a second at speed, so that is where this tops out.
  const float grainRate = 60.0f + 110.0f * speed01;

  float peak = 0.0f;
  double sumSquares = 0.0;

  for (int i = 0; i < frames; ++i) {
    // Gusts: a slow random walk so the wind breathes instead of hissing flat.
    gustVel_ += noise(rng_) * 0.9f * dt;
    gustVel_ -= gust_ * 2.0f * dt;
    gustVel_ *= 0.999f;
    gust_ += gustVel_ * dt;
    gust_ = std::clamp(gust_, -1.0f, 1.0f);
    const float gustMix = 1.0f + 0.35f * gust_;

    // Wind, two low-pass stages per channel, the channels decorrelated.
    windA_ += windCoef * (noise(rng_) - windA_);
    windB_ += windCoef * (windA_ - windB_);
    windAR_ += windCoef * (noise(rng_) - windAR_);
    windBR_ += windCoef * (windAR_ - windBR_);
    const float windLeft = windB_ * windGain * gustMix;
    const float windRight = windBR_ * windGain * gustMix;

    // Tyre: the tread knobs striking the dirt. A recording of a roll puts four
    // fifths of its energy above 4 kHz, so the whole layer is high passed well
    // clear of the wind - which is what stops it reading as "more wind". The
    // strikes are irregular: each one fades in about a millisecond and a half
    // and the gap to the next is jittered, so it bristles rather than ringing
    // at a rate. A tone at a fixed rate was the old throb, and a smooth band
    // down in the wind's range was the old mud.
    tireTimer_ -= dt;
    if (tireTimer_ <= 0.0f) {
      tireGrain_ = 1.0f;
      const float jitter = 0.6f + 0.9f * (0.5f + 0.5f * noise(rng_));
      tireTimer_ = jitter / std::max(grainRate, 1.0f);
    }
    tireGrain_ *= grainDecay_;

    const float tireNoise = noise(rng_);
    // Two poles of high pass, each written as "signal minus its low pass", so
    // the two filter states are all it takes.
    tireLoA_ += hpTire_ * (tireNoise - tireLoA_);
    const float tireHpA = tireNoise - tireLoA_;
    tireLoB_ += hpTire_ * (tireHpA - tireLoB_);
    const float tireSpray = tireHpA - tireLoB_;
    tireTop_ += lpTop_ * (tireSpray - tireTop_);
    // A little casing thump underneath, so the roll has weight without going
    // muddy again.
    tireBody_ += lpBody_ * (tireNoise - tireBody_);

    const float tire =
        (tireTop_ * (0.18f + 0.82f * tireGrain_) + tireBody_ * 0.30f) * tireGain;

    // Drivetrain: the freehub ticking as each pawl picks up the drive, over a
    // thin whirr of the chain running through its guide. It is tied to wheel
    // speed, so it speeds up as you do - and it keeps going with the wheels
    // off the ground, which is the tell that the bike is still rolling.
    chainPhase_ += 2.0f * kPi * revPerSecond * kPawlsPerRevolution * dt;
    if (chainPhase_ >= 2.0f * kPi) {
      chainPhase_ -= 2.0f * kPi;
      chainTick_ = 1.0f;
    }
    chainTick_ *= tickDecay_;

    // The chain lopes at about two cycles a second, the way a pedal stroke
    // does, so the whirr breathes instead of sitting flat.
    chainLopeVel_ += noise(rng_) * 4.0f * dt;
    chainLopeVel_ -= chainLope_ * 160.0f * dt;
    chainLopeVel_ *= 0.999f;
    chainLope_ += chainLopeVel_ * dt;
    chainLope_ = std::clamp(chainLope_, -1.0f, 1.0f);

    const float chainNoise = noise(rng_);
    chainLoA_ += hpChain_ * (chainNoise - chainLoA_);
    const float chainHpA = chainNoise - chainLoA_;
    chainLoB_ += hpChain_ * (chainHpA - chainLoB_);
    const float chainWhirr = chainHpA - chainLoB_;
    chainTop_ += lpTop_ * (chainWhirr - chainTop_);

    const float chain = chainTop_ * chainGain * (0.45f + 0.55f * chainTick_) *
                        (0.75f + 0.25f * chainLope_);

    // Ambient bed: quiet, slow and dull. It should sit under everything.
    ambA_ += lpAmbient_ * (noise(rng_) - ambA_);
    ambB_ += lpAmbient_ * (ambA_ - ambB_);
    const float ambience = ambB_ * kAmbientGain;

    // Sparse birdsong, on its own timer so it never feels metronomic.
    chirpTimer_ -= dt;
    if (chirpTimer_ <= 0.0f) {
      chirpTimer_ = 2.5f + 4.0f * (0.5f + 0.5f * noise(rng_));
      startVoice(Kind::kChirp, kChirpGain);
    }

    float effectsVoices = 0.0f;
    float ambientVoices = 0.0f;
    for (Voice& voice : voices_) {
      if (!voice.active) continue;
      const float sample = voiceSample(voice, dt);
      if (voice.ambient) {
        ambientVoices += sample;
      } else {
        effectsVoices += sample;
      }
    }

    float left = effects_ * (windLeft + tire + chain + effectsVoices) +
                 ambient_ * (ambience + ambientVoices);
    float right = effects_ * (windRight + tire + chain + effectsVoices) +
                  ambient_ * (ambience + ambientVoices);

    // tanh rather than a hard clamp at the end: a one-shot can put several
    // times its gain on the scale for a few milliseconds as its parts line up,
    // and a clamp would shear that off as buzzy distortion. The curve is
    // effectively a straight wire for everything quiet, so the bed and the wind
    // are untouched, and it simply rounds off the few loudest transients.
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
  std::atomic<float> master{1.0f};
  std::atomic<float> effects{1.0f};
  std::atomic<float> ambient{1.0f};

  // One-shot requests travel from the game thread to the audio thread through
  // this small lock-free ring; the audio thread must never block on a lock.
  static constexpr uint32_t kQueueSize = 32;
  struct Event {
    Sfx sfx = Sfx::kUiClick;
    float strength = 1.0f;
  };
  Event queue[kQueueSize];
  std::atomic<uint32_t> head{0};  // written by the game thread
  std::atomic<uint32_t> tail{0};  // written by the audio thread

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
    synth.setState(state);
    synth.setVolumes(master.load(std::memory_order_relaxed),
                     effects.load(std::memory_order_relaxed),
                     ambient.load(std::memory_order_relaxed));

    uint32_t t = tail.load(std::memory_order_acquire);
    const uint32_t h = head.load(std::memory_order_acquire);
    while (t != h) {
      const Event& event = queue[t];
      synth.trigger(event.sfx, event.strength);
      t = (t + 1) % kQueueSize;
    }
    tail.store(t, std::memory_order_release);

    synth.render(out, static_cast<int>(frames));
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
    // A context that only offers the null backend: it runs the callback at the
    // right pace and throws the samples away, so startup can be tested on a
    // machine with no sound card at all.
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
    impl_->deviceReady = false;
    if (impl_->contextReady) ma_context_uninit(&impl_->context);
    delete impl_;
    impl_ = nullptr;
    return false;
  }
  return true;
}

void Audio::shutdown() {
  if (impl_ == nullptr) return;
  if (impl_->deviceReady) {
    ma_device_uninit(&impl_->device);
    impl_->deviceReady = false;
  }
  if (impl_->contextReady) {
    ma_context_uninit(&impl_->context);
    impl_->contextReady = false;
  }
  delete impl_;
  impl_ = nullptr;
}

bool Audio::running() const { return impl_ != nullptr && impl_->deviceReady; }

void Audio::update(const AudioState& state) {
  if (impl_ == nullptr) return;
  impl_->speed.store(state.speed, std::memory_order_relaxed);
  impl_->speedMax.store(state.speedMax > 0.0f ? state.speedMax : 25.0f,
                        std::memory_order_relaxed);
  impl_->grounded.store(state.grounded ? 1 : 0, std::memory_order_relaxed);
  impl_->tucked.store(state.tucked ? 1 : 0, std::memory_order_relaxed);
}

void Audio::play(Sfx sfx, float strength) {
  if (impl_ == nullptr) return;
  const uint32_t h = impl_->head.load(std::memory_order_relaxed);
  const uint32_t t = impl_->tail.load(std::memory_order_acquire);
  if ((h + 1) % Impl::kQueueSize == t) return;  // queue full: drop the request
  impl_->queue[h].sfx = sfx;
  impl_->queue[h].strength = strength;
  impl_->head.store((h + 1) % Impl::kQueueSize, std::memory_order_release);
}

void Audio::setVolumes(float master, float effects, float ambient) {
  if (impl_ == nullptr) return;
  impl_->master.store(std::clamp(master, 0.0f, 1.0f), std::memory_order_relaxed);
  impl_->effects.store(std::clamp(effects, 0.0f, 1.0f), std::memory_order_relaxed);
  impl_->ambient.store(std::clamp(ambient, 0.0f, 1.0f), std::memory_order_relaxed);
}

}  // namespace trails
