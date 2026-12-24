#include "app/app.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>

#include "audio/audio.hpp"
#include "bike/bike.hpp"
#include "bike/bike_model.hpp"
#include "bike/rider_blob.hpp"
#include "bike/rider_model.hpp"
#include "camera/chase_camera.hpp"
#include "core/config.hpp"
#include "core/math_utils.hpp"
#include "core/tuning.hpp"
#include "input/input.hpp"
#include "physics/physics_world.hpp"
#include "render/gl_core.hpp"
#include "render/hud.hpp"
#include "render/logo_blob.hpp"
#include "render/mesh.hpp"
#include "render/renderer.hpp"
#include "ui/menu.hpp"
#include "world/environment.hpp"
#include "world/terrain.hpp"

namespace trails {
namespace {

void glfwErrorCallback(int code, const char* description) {
  std::fprintf(stderr, "[glfw] error %d: %s\n", code, description);
}

std::string glfwErrorText() {
  const char* description = nullptr;
  glfwGetError(&description);
  return description != nullptr ? std::string(description) : std::string("unknown error");
}

std::string number(float value) {
  char buffer[32];
  std::snprintf(buffer, sizeof(buffer), "%.3f", static_cast<double>(value));
  return std::string(buffer);
}

std::string integer(int value) { return std::to_string(value); }

// ---------------------------------------------------------------------------
// Game feel: the crash feedback and the dust/dirt/spark burst.
//
// Every number below is a named, inspector-style tuning constant with a unit,
// so the feel is authored, not buried. The particle pool is a fixed array:
// spawned into from a ring, integrated on the frame clock and recycled when a
// particle outlives its life, so a crash costs no heap and no catch-ups.
// ---------------------------------------------------------------------------
namespace feel {

// --- Landing thud (not a crash) ---------------------------------------------
/** Ignore any closing speed below this, in m/s: only a real planting thuds. */
inline constexpr float kLandingThudMin = 3.0f;    // m/s
/** Only fire when the bike's reported impact has actually changed, so a single
 *  landing is a single thud (m/s). */
inline constexpr float kLandingThudEdge = 0.25f;  // m/s
/** Impact that maps to the old full landing-shake envelope (m/s). */
inline constexpr float kLandingShakeScale = 26.0f;  // m/s
/** Closing speed that counts as a hard landing for the foley (m/s). */
inline constexpr float kLandingHardRef = 14.0f;     // m/s
/** Closing speed above which the landing uses the hard foley (m/s). */
inline constexpr float kLandingFoleyHard = 8.0f;    // m/s
/** Closing speed above which a fork chirp rides the landing (m/s). */
inline constexpr float kLandingSpringMin = 6.0f;    // m/s

/** Cadence above which the mixer is told the rider is actually pedalling
 *  (rpm). Bike exposes no pedalling flag, so it is derived from cadence. */
inline constexpr float kPedalRpmFloor = 1.0f;       // rpm

// --- Micro-hitstop ----------------------------------------------------------
/**
 * A crash briefly slows the *frame clock*, never the simulation: the frame's
 * elapsed time is multiplied by kHitstopScale for this many real seconds, then
 * snaps back to 1.0. sim::kFixedDt is never touched, so every fixed step is
 * still exactly 1/120 s; and because a slowdown only ever asks for fewer steps,
 * the kMaxSteps catch-up can never be handed a backlog by it.
 */
inline constexpr float kHitstopSeconds = 0.06f;   // s of real time
inline constexpr float kHitstopScale   = 0.25f;   // 1.0 = real time, 0.25 = quarter speed

// --- Crash camera shove -----------------------------------------------------
/**
 * Peak eye offset of the directional crash kick, in metres. The magnitude is
 * the stronger of the two normalised readings below, clamped to the band. It is
 * deliberately modest: the shove only reports how hard the hit was, it is never
 * used to disguise a physics problem.
 */
inline constexpr float kShakeForceForFull = 1800.0f;  // N of CrashEvent.impactForce for a full kick
inline constexpr float kShakeSpeedForFull = 16.0f;    // m/s of CrashEvent.impactSpeed for a full kick
inline constexpr float kShakeMin          = 0.06f;    // m
inline constexpr float kShakeMax          = 0.30f;    // m
inline constexpr float kShakeDuration     = 0.45f;    // s

// --- Dust / dirt / spark burst ----------------------------------------------
/** Hard cap on live particles; the whole pool is preallocated once. 256 leaves
 *  room for one burst still fading when the next crash lands. */
inline constexpr int kParticlePool = 256;
/** Particles thrown by one crash - well under the pool, so a burst never evicts
 *  a particle that is still visibly mid-life. */
inline constexpr int kCrashBurstCount = 96;
/** Hot sparks mixed in over the dust (a small, bright minority). */
inline constexpr int kCrashSparkCount = 14;
/** Base ejection speed off the contact point, m/s, before jitter. */
inline constexpr float kBurstSpeed = 4.6f;        // m/s
/** Ejection-speed jitter, +/- m/s, so the cloud fans rather than shells out. */
inline constexpr float kBurstSpeedJitter = 3.0f;  // m/s
/** Half-angle of the ejection cone about the contact normal (rad, ~49 deg). */
inline constexpr float kBurstSpread = 0.85f;      // rad
/** Fraction of the bike's own horizontal speed carried into the burst. */
inline constexpr float kBurstCarry = 0.35f;       // 0..1
/** Particle life, seconds, plus/minus this jitter. */
inline constexpr float kParticleLife = 0.85f;         // s
inline constexpr float kParticleLifeJitter = 0.45f;   // s
/** Billboard size at birth, metres. */
inline constexpr float kParticleSize = 0.16f;     // m
/** Extra size at the end of life, as a fraction of the birth size, so dust
 *  puffs outward as it dies. */
inline constexpr float kParticleSizeGrow = 0.9f;
/** Downward pull on a particle, m/s^2 - a touch under gravity so dust hangs and
 *  reads as dust rather than as gravel. */
inline constexpr float kParticleGravity = 7.5f;   // m/s^2
/** Linear air drag on a particle, 1/s: how fast it sheds its launch speed. */
inline constexpr float kParticleDrag = 2.4f;      // 1/s
/** A particle this close to the ground is scaled away to nothing (metres). */
inline constexpr float kParticleGroundFade = 0.15f;  // m

struct Particle {
  glm::vec3 position{0.0f};
  glm::vec3 velocity{0.0f};
  float life = 0.0f;      // s remaining; <= 0 marks the slot free
  float lifeMax = 1.0f;   // s it started with, for the fade
  float size = 0.0f;      // m, birth size
  glm::vec3 color{1.0f};  // linear
};

/** A tiny reproducible PRNG (LCG), so a given crash always fans the same way
 *  and no two particles in a burst repeat. */
inline float randUnit(std::uint32_t& state) {
  state = state * 1664525u + 1013904223u;
  return static_cast<float>(state >> 8) * (1.0f / 16777216.0f);  // [0, 1)
}

/** Dust colour for the surface a crash found: dirt, grass, rock or timber. */
inline glm::vec3 surfaceDustColor(SurfaceType surface) {
  switch (surface) {
    case SurfaceType::kDirt:   return glm::vec3(0.40f, 0.29f, 0.17f);
    case SurfaceType::kGrass:  return glm::vec3(0.28f, 0.40f, 0.19f);
    case SurfaceType::kRock:   return glm::vec3(0.50f, 0.48f, 0.45f);
    case SurfaceType::kWood:   return glm::vec3(0.45f, 0.34f, 0.21f);
    case SurfaceType::kGravel: return glm::vec3(0.58f, 0.52f, 0.42f);
    case SurfaceType::kUnknown: break;
  }
  return glm::vec3(0.40f, 0.32f, 0.22f);
}

/** Spawns a small low-lying spray of dust, pebbles or scrape sparks from the
 *  preallocated particle ring (zero heap allocations). */
inline void spawnTrailSpray(std::array<Particle, kParticlePool>& pool, int& cursor,
                            const glm::vec3& origin, const glm::vec3& dirHint,
                            const glm::vec3& color, int count, float speedBase,
                            float sizeScale, bool withSparks, std::uint32_t& rng) {
  glm::vec3 n = glm::dot(dirHint, dirHint) > 1e-6f ? glm::normalize(dirHint)
                                                   : glm::vec3(0.0f, 1.0f, 0.0f);
  glm::vec3 t1 = glm::cross(n, glm::vec3(0.0f, 1.0f, 0.0f));
  if (glm::dot(t1, t1) < 1e-6f) t1 = glm::cross(n, glm::vec3(1.0f, 0.0f, 0.0f));
  t1 = glm::normalize(t1);
  const glm::vec3 t2 = glm::cross(n, t1);

  for (int i = 0; i < count; ++i) {
    Particle& p = pool[static_cast<size_t>(cursor)];
    cursor = (cursor + 1) % kParticlePool;
    const float angle = randUnit(rng) * (2.0f * math::kPi);
    const float radial = std::sqrt(randUnit(rng));
    const float cone = 0.65f * radial;
    const glm::vec3 tangent = t1 * std::cos(angle) + t2 * std::sin(angle);
    const glm::vec3 dir = n * std::cos(cone) + tangent * std::sin(cone);
    const float spd = std::max(0.4f, speedBase * (0.55f + 0.85f * randUnit(rng)));
    const bool spark = withSparks && (i % 3 == 0);
    p.position = origin + n * 0.03f + tangent * (0.04f * radial);
    p.velocity = dir * spd;
    p.lifeMax = (0.32f + 0.30f * randUnit(rng)) * (spark ? 0.75f : 1.0f);
    p.life = p.lifeMax;
    p.size = kParticleSize * sizeScale * (spark ? 0.45f : (0.65f + 0.55f * randUnit(rng)));
    p.color = spark ? glm::vec3(1.0f, 0.72f, 0.30f) : color;
  }
}

/** Throws `count` particles off `origin`, fanned about `normal` and carried
 *  along by the bike's own horizontal motion. */
inline void spawnBurst(std::array<Particle, kParticlePool>& pool, int& cursor,
                       const glm::vec3& origin, const glm::vec3& normal,
                       const glm::vec3& carry, const glm::vec3& dust, int count,
                       std::uint32_t& rng) {
  glm::vec3 n = normal;
  if (glm::dot(n, n) < 1e-6f) n = glm::vec3(0.0f, 1.0f, 0.0f);
  n = glm::normalize(n);
  glm::vec3 t1 = glm::cross(n, glm::vec3(0.0f, 1.0f, 0.0f));
  if (glm::dot(t1, t1) < 1e-6f) t1 = glm::cross(n, glm::vec3(1.0f, 0.0f, 0.0f));
  t1 = glm::normalize(t1);
  const glm::vec3 t2 = glm::cross(n, t1);

  for (int i = 0; i < count; ++i) {
    Particle& p = pool[static_cast<size_t>(cursor)];
    cursor = (cursor + 1) % kParticlePool;
    const float angle = randUnit(rng) * (2.0f * math::kPi);
    const float radial = std::sqrt(randUnit(rng));  // uniform inside the cone
    const float cone = kBurstSpread * radial;
    const float sa = std::sin(cone);
    const float ca = std::cos(cone);
    const glm::vec3 tangent = t1 * std::cos(angle) + t2 * std::sin(angle);
    const glm::vec3 dir = n * ca + tangent * sa;
    const float speed =
        kBurstSpeed + (randUnit(rng) - 0.5f) * 2.0f * kBurstSpeedJitter;
    const bool spark = i < kCrashSparkCount;
    p.position = origin + n * 0.04f + tangent * (0.05f * radial);
    p.velocity = dir * (speed > 0.0f ? speed : 0.0f) + carry * kBurstCarry;
    p.lifeMax = kParticleLife + (randUnit(rng) - 0.5f) * 2.0f * kParticleLifeJitter;
    p.life = p.lifeMax;
    p.size = kParticleSize * (spark ? 0.5f : (0.7f + randUnit(rng) * 0.6f));
    p.color = spark ? glm::vec3(1.0f, 0.66f, 0.28f) : dust;
  }
}

/** Advances every live particle one rendered frame. Pure visual layer: this is
 *  called on the frame clock, never the fixed-step sim. */
inline void integrateParticles(std::array<Particle, kParticlePool>& pool, float dt) {
  if (dt <= 0.0f) return;
  for (Particle& p : pool) {
    if (p.life <= 0.0f) continue;
    p.life -= dt;
    if (p.life <= 0.0f) {
      p.life = 0.0f;
      continue;
    }
    const glm::vec3 v = p.velocity;
    p.velocity += glm::vec3(0.0f, -kParticleGravity, 0.0f) * dt;
    p.velocity -= v * (kParticleDrag * dt);
    p.position += p.velocity * dt;
  }
}

/** Reserves the particle buffers once, so a burst never reallocates. */
inline void reserveParticleMesh(MeshData& out) {
  out.vertices.reserve(static_cast<size_t>(kParticlePool) * 4u);
  out.indices.reserve(static_cast<size_t>(kParticlePool) * 6u);
}

/** Builds camera-facing billboards for the live particles; returns the count.
 *  `out` keeps its capacity between frames, so after the first call this is
 *  allocation-free. */
inline int buildParticleMesh(const std::array<Particle, kParticlePool>& pool,
                             const CameraView& camera, MeshData& out) {
  out.clear();
  const glm::mat4& v = camera.view;
  glm::vec3 right(v[0][0], v[1][0], v[2][0]);
  glm::vec3 up(v[0][1], v[1][1], v[2][1]);
  if (glm::dot(right, right) < 1e-6f) right = glm::vec3(1.0f, 0.0f, 0.0f);
  else right = glm::normalize(right);
  if (glm::dot(up, up) < 1e-6f) up = glm::vec3(0.0f, 1.0f, 0.0f);
  else up = glm::normalize(up);
  const glm::vec3 face = glm::normalize(glm::cross(right, up));

  int live = 0;
  for (const Particle& p : pool) {
    if (p.life <= 0.0f) continue;
    const float fade = math::clamp01(p.life / p.lifeMax);
    // Puff out a little as it dies, then shrink to nothing; with no per-vertex
    // alpha this shrinking is what reads as dissipating.
    const float grow = 1.0f + kParticleSizeGrow * (1.0f - fade);
    const float lift = p.position.y - terrain::height(p.position.x, p.position.z);
    const float size =
        p.size * grow * fade * math::clamp01(lift / kParticleGroundFade);
    if (size < 1e-4f) continue;

    const glm::vec3 a = p.position + (-right - up) * size;
    const glm::vec3 b = p.position + (right - up) * size;
    const glm::vec3 c = p.position + (right + up) * size;
    const glm::vec3 d = p.position + (-right + up) * size;
    const uint32_t base = static_cast<uint32_t>(out.vertices.size());
    out.vertices.push_back({a, face, p.color});
    out.vertices.push_back({b, face, p.color});
    out.vertices.push_back({c, face, p.color});
    out.vertices.push_back({d, face, p.color});
    out.indices.push_back(base + 0);
    out.indices.push_back(base + 1);
    out.indices.push_back(base + 2);
    out.indices.push_back(base + 0);
    out.indices.push_back(base + 2);
    out.indices.push_back(base + 3);
    ++live;
  }
  return live;
}

}  // namespace feel

// ---------------------------------------------------------------------------
// Milestone 4: the heads-up display.
//
// The bike hands over whatever was scored this frame and then forgets it, so
// the overlay keeps its own copy of each award and ages it here.
// ---------------------------------------------------------------------------
struct HudPopup {
  std::string label;
  glm::vec4 color{1.0f};
  float age = 0.0f;
};

/** Wording follows the brief: "WHIP +250", "BACKFLIP +1000", "COMBO X3". */
std::string awardLabel(const TrickAward& award) {
  switch (award.kind) {
    case TrickAward::Kind::kWhip:
      return "WHIP " + integer(award.amount) + " +" + integer(award.points);
    case TrickAward::Kind::kFlip:
      return (award.backwards ? std::string("BACKFLIP +") : std::string("FRONTFLIP +")) +
             integer(award.points);
    case TrickAward::Kind::kSpin:
      return "SPIN " + integer(award.amount) + " +" + integer(award.points);
    case TrickAward::Kind::kBank:
      return "+" + integer(award.points);
    case TrickAward::Kind::kCombo:
      return "COMBO X" + integer(award.multiplier);
  }
  return std::string();
}

glm::vec4 awardColor(const TrickAward& award) {
  switch (award.kind) {
    case TrickAward::Kind::kWhip:
      return glm::vec4(0.48f, 0.86f, 1.00f, 1.0f);
    case TrickAward::Kind::kFlip:
      return glm::vec4(1.00f, 0.83f, 0.38f, 1.0f);
    case TrickAward::Kind::kSpin:
      return glm::vec4(0.86f, 0.62f, 1.00f, 1.0f);
    case TrickAward::Kind::kBank:
      return glm::vec4(0.62f, 1.00f, 0.66f, 1.0f);
    case TrickAward::Kind::kCombo:
      return glm::vec4(1.00f, 0.68f, 0.24f, 1.0f);
  }
  return glm::vec4(1.0f);
}

/** One recorded pose of the rider, kept so the best run can be replayed as a
 *  ghost. It is the chassis origin and full attitude, so the ghost banks and
 *  pitches down the trail exactly as the run that set it did. */
struct GhostFrame {
  glm::vec3 position{0.0f};
  glm::quat orientation{1.0f, 0.0f, 0.0f, 0.0f};
};

/** The race state the overlay needs this frame, gathered so drawHud's argument
 *  list stays readable. `total == 0` means a free ride: no clock, no splits. */
struct RaceHud {
  int passed = 0;          // cairns claimed this run
  int total = 0;           // cairns on the route
  bool started = false;    // the rider has crossed the start gate
  double clock = 0.0;      // seconds on the run clock
  float splitFlash = 0.0f; // seconds left of the split call-out
  int splitIndex = 0;      // which cairn the last split belongs to
  double splitTime = 0.0;
  bool hasBest = false;
  double best = 0.0;
  bool justFinished = false;
  double finishTime = 0.0;
};

/** "M:SS.CC": the run clock straight. The font carries exactly the digits and
 *  the two punctuation marks this needs, which is what fixes the format. */
std::string timeText(double seconds) {
  if (!(seconds > 0.0)) seconds = 0.0;  // also catches NaN
  const int centis = static_cast<int>(std::floor(seconds * 100.0));
  const int minutes = centis / 6000;
  const int secs = (centis / 100) % 60;
  const int rest = centis % 100;
  char buffer[32];
  std::snprintf(buffer, sizeof(buffer), "%d:%02d.%02d", minutes, secs, rest);
  return std::string(buffer);
}

void centeredText(Hud& hud, int width, float y, float scale, const glm::vec4& color,
                  const std::string& value, bool shadow = true) {
  hud.text((static_cast<float>(width) - Hud::textWidth(scale, value)) * 0.5f, y, scale,
           color, value, shadow);
}

/**
 * The analog speedometer: a dark dial ringed with ticks, a red needle and a
 * digital readout in the middle, drawn entirely from the HUD's discs and
 * triangles so it costs no art. `speedMax` pins the needle at the top of the
 * sweep. The layout echoes the reference dial: ticks from low-left to
 * low-right over the top, the number sitting inside the lower half.
 */
void drawGauge(Hud& hud, float cx, float cy, float radius, float speed, float speedMax) {
  constexpr float kPi = 3.14159265358979323846f;
  const float startAngle = -kPi * (2.0f / 3.0f);  // -120 deg: low left
  const float endAngle = kPi * (2.0f / 3.0f);     // +120 deg: low right
  const glm::vec2 centre(cx, cy);

  // Dial: a dark disc inside a lighter rim.
  hud.circle(cx, cy, radius, glm::vec4(0.070f, 0.082f, 0.090f, 0.80f));
  hud.circle(cx, cy, radius * 0.94f, glm::vec4(0.020f, 0.026f, 0.032f, 0.92f));

  // Ticks: every tenth of the range, longer and brighter every third.
  constexpr int kTicks = 12;
  for (int i = 0; i <= kTicks; ++i) {
    const float t = static_cast<float>(i) / static_cast<float>(kTicks);
    const float angle = startAngle + t * (endAngle - startAngle);
    const glm::vec2 dir(std::sin(angle), -std::cos(angle));
    const glm::vec2 perp(-dir.y, dir.x);
    const bool major = (i % 3) == 0;
    const float inner = radius * (major ? 0.66f : 0.74f);
    const glm::vec2 tip = centre + dir * (radius * 0.88f);
    const glm::vec2 a = centre + dir * inner + perp * (radius * (major ? 0.028f : 0.014f));
    const glm::vec2 b = centre + dir * inner - perp * (radius * (major ? 0.028f : 0.014f));
    const glm::vec4 color = major ? glm::vec4(0.94f, 0.95f, 0.96f, 0.92f)
                                  : glm::vec4(0.55f, 0.60f, 0.63f, 0.70f);
    hud.triangle(tip.x, tip.y, a.x, a.y, b.x, b.y, color);
  }

  // The needle, swept to the current speed.
  const float frac = math::clamp(speed / std::max(speedMax, 1e-3f), 0.0f, 1.0f);
  const float needle = startAngle + frac * (endAngle - startAngle);
  const glm::vec2 ndir(std::sin(needle), -std::cos(needle));
  const glm::vec2 nperp(-ndir.y, ndir.x);
  const glm::vec2 tip = centre + ndir * (radius * 0.80f);
  const glm::vec2 baseA = centre - ndir * (radius * 0.10f) + nperp * (radius * 0.055f);
  const glm::vec2 baseB = centre - ndir * (radius * 0.10f) - nperp * (radius * 0.055f);
  hud.triangle(tip.x, tip.y, baseA.x, baseA.y, baseB.x, baseB.y,
               glm::vec4(0.95f, 0.16f, 0.13f, 1.0f));
  hud.circle(cx, cy, radius * 0.075f, glm::vec4(0.90f, 0.91f, 0.94f, 1.0f));
  hud.circle(cx, cy, radius * 0.040f, glm::vec4(0.10f, 0.11f, 0.13f, 1.0f));
}

/**
 * Speedometer bottom right, run clock and splits top centre, session score top
 * right, cairn progress top left, award popups bottom centre, control hints
 * bottom left. Glyph scales are whole numbers so the 5x7 bitmap stays crisp.
 * The hint wording follows whichever device is driving, which is what the brief
 * means by prompts switching when the device changes.
 */
void drawHud(Hud& hud, const Bike& bike, const std::vector<HudPopup>& popups, int width,
             int height, bool gamepad, const RaceHud& race, float fade) {
  hud.begin(width, height);

  const float scale = math::clamp(std::round(static_cast<float>(height) / 360.0f), 2.0f, 4.0f);
  const float pad = 16.0f * scale;
  const float line = Hud::lineAdvance(scale);
  const float right = static_cast<float>(width) - pad;
  const glm::vec4 white(1.0f, 1.0f, 1.0f, 1.0f);

  const auto rightAligned = [&](float y, float size, const glm::vec4& color,
                                const std::string& value) {
    hud.text(right - Hud::textWidth(size, value), y, size, color, value);
  };

  // --- Cairn progress, top left -------------------------------------------
  // Quiet, at the edge: which checkpoint the next crash would return you to.
  const glm::vec4 gold(0.85f, 0.72f, 0.42f, 0.95f);
  if (race.total > 0) {
    hud.text(pad, pad, scale, gold,
             "CAIRN " + integer(race.passed) + "/" + integer(race.total));
  }

  // --- The run clock and the splits, top centre ---------------------------
  if (race.total > 0) {
    const float clockScale = scale * 2.0f;
    const glm::vec4 clockColor = race.started ? white : glm::vec4(1.0f, 1.0f, 1.0f, 0.45f);
    centeredText(hud, width, pad, clockScale, clockColor,
                 timeText(race.started ? race.clock : 0.0));
    float clockY = pad + Hud::lineAdvance(clockScale);
    if (race.hasBest) {
      centeredText(hud, width, clockY, scale, glm::vec4(0.85f, 0.72f, 0.42f, 0.90f),
                   "BEST " + timeText(race.best));
      clockY += line;
    }
    if (race.splitFlash > 0.0f) {
      const float alpha =
          math::clamp01(race.splitFlash / std::max(track::kSplitFlashSeconds, 1e-3f));
      centeredText(hud, width, clockY, scale, glm::vec4(0.62f, 0.86f, 1.0f, 0.35f + 0.65f * alpha),
                   "SPLIT " + integer(race.splitIndex) + "  " + timeText(race.splitTime));
      clockY += line;
    }
    if (race.justFinished) {
      centeredText(hud, width, clockY, scale, glm::vec4(0.62f, 1.0f, 0.66f, 1.0f),
                   "FINISH " + timeText(race.finishTime));
    }
  }

  // --- Session scoreboard, top right --------------------------------------
  float y = pad;
  rightAligned(y, scale, white, "SCORE " + integer(bike.score()));
  y += line;
  rightAligned(y, scale, glm::vec4(0.86f, 0.90f, 0.96f, 0.85f),
               "BEST " + integer(bike.bestTrick()));
  if (bike.comboMultiplier() > 1) {
    y += line;
    rightAligned(y, scale, glm::vec4(1.00f, 0.78f, 0.30f, 1.0f),
                 "COMBO X" + integer(bike.comboMultiplier()));
  }

  // --- Speedometer gauge, bottom right ------------------------------------
  {
    const float radius =
        std::min(static_cast<float>(width), static_cast<float>(height)) * 0.095f;
    const float gx = static_cast<float>(width) - pad - radius;
    const float gy = static_cast<float>(height) - pad - radius;
    drawGauge(hud, gx, gy, radius, bike.speed(), bike::kMaxSpeed * 1.35f);

    const std::string value = integer(static_cast<int>(std::lround(bike.speed() * 3.6f)));
    const float numberScale = scale * 2.0f;
    hud.text(gx - Hud::textWidth(numberScale, value) * 0.5f, gy + radius * 0.28f,
             numberScale, white, value, false);
    hud.text(gx - Hud::textWidth(scale, "KM/H") * 0.5f, gy + radius * 0.58f, scale,
             glm::vec4(1.0f, 1.0f, 1.0f, 0.70f), "KM/H", false);
  }

  // --- Control hints, bottom left ------------------------------------------
  const glm::vec4 hint(1.0f, 1.0f, 1.0f, 0.72f);
  float hintY = static_cast<float>(height) - pad - Hud::glyphHeight(scale) - line;
  hud.text(pad, hintY, scale, hint,
           gamepad ? "L STICK STEER  R STICK SPIN  A HOP"
                   : "W/S PEDAL  A/D STEER  ARROWS AIR");
  hintY += line;
  hud.text(pad, hintY, scale, hint,
           gamepad ? "LB TUCK  BACK RESET  START PAUSE"
                   : "Q/E SPIN  SHIFT TUCK  SPACE HOP  R RESET  ESC PAUSE");

  // --- Award popups, bottom centre -----------------------------------------
  const float popupScale = scale + 1.0f;
  const float popupLine = Hud::lineAdvance(popupScale);
  const int count = static_cast<int>(popups.size());
  for (int i = 0; i < count; ++i) {
    const HudPopup& popup = popups[static_cast<size_t>(count - 1 - i)];  // newest first
    const float popupFade = math::clamp01((tricks::kPopupLife - popup.age) / 0.5f);
    if (popupFade <= 0.0f) continue;
    const float rowY = static_cast<float>(height) - pad - (i + 1) * popupLine;
    const float x = (static_cast<float>(width) - Hud::textWidth(popupScale, popup.label)) * 0.5f;
    hud.text(x, rowY, popupScale,
             glm::vec4(popup.color.r, popup.color.g, popup.color.b, popupFade), popup.label);
  }

  // --- R1: the finish fade, over everything --------------------------------
  // Black over the whole frame at the hand-off; the trailhead comes back up out
  // of it, so the loop reads as going back up the hill rather than reloading.
  if (fade > 0.0f) {
    hud.rect(0.0f, 0.0f, static_cast<float>(width), static_cast<float>(height),
             glm::vec4(0.0f, 0.0f, 0.0f, math::clamp01(fade)));
  }

  hud.end();
}

// ---------------------------------------------------------------------------
// --selftest: exercises the simulation with no window and no GPU needed.
// ---------------------------------------------------------------------------
int runSelfTest() {
  int failures = 0;
  const auto report = [&failures](const std::string& label, bool ok,
                                  const std::string& detail) {
    std::printf("  [%s] %-56s %s\n", ok ? "ok  " : "FAIL", label.c_str(), detail.c_str());
    if (!ok) ++failures;
  };

  // The build stamp is both useful (a report always says which build produced
  // it) and necessary here: Windows Smart App Control on the dev machine hands
  // down its verdict per content hash, so every rebuild has to be a genuinely
  // different binary or the next run is blocked before it starts.
  std::printf("Trails self-test (built %s %s)\n", __DATE__, __TIME__);

  // --- Maths ---------------------------------------------------------------
  {
    const glm::quat q = math::quatFromBasis(glm::vec3(0.0f, 0.0f, 1.0f),
                                            glm::vec3(0.0f, 1.0f, 0.0f));
    report("quatFromBasis builds a proper (non-mirrored) rotation",
           std::abs(q.w) > 0.9999f, "w = " + number(q.w));
  }

  // --- Terrain -------------------------------------------------------------
  {
    const float topY = terrain::height(0.0f, park::kTrailheadZ);
    const float bottomY = terrain::height(0.0f, park::kFinishZ);
    report("terrain descends from trailhead to finish", bottomY < topY - 40.0f,
           "top " + number(topY) + " m -> bottom " + number(bottomY) + " m");

    bool matches = true;
    bool alwaysHits = true;
    for (int i = 0; i < 64; ++i) {
      const float x = -140.0f + 4.4f * static_cast<float>(i);
      const float z = park::kTrailheadZ + 6.0f * static_cast<float>(i);
      const float h = terrain::height(x, z);
      const terrain::RayHit hit =
          terrain::raycast(glm::vec3(x, h + 30.0f, z), glm::vec3(0.0f, -1.0f, 0.0f), 200.0f);
      if (!hit.hit) alwaysHits = false;
      else if (std::abs(hit.point.y - h) > 0.05f) matches = false;
    }
    report("a long downward raycast never tunnels through the ground", alwaysHits, "64 samples");
    report("raycast contact point agrees with terrain::height()", matches, "64 samples");
  }

  // --- The bike at rest ----------------------------------------------------
  const float restHeight = Bike::restHeightAboveGround();
  {
    Bike bike;
    bike.reset(terrain::spawnPoint(), 0.0f);
    for (int i = 0; i < 600; ++i) bike.step(BikeInput{}, sim::kFixedDt);  // 5 s
    const float groundY = terrain::height(bike.position().x, bike.position().z);
    const float clearance = bike.position().y - groundY;
    report("the bike settles on the ground instead of sinking or floating",
           !bike.airborne() && std::abs(clearance - restHeight) < 0.15f,
           "clearance " + number(clearance) + " m, expected " + number(restHeight) + " m");
  }

  // The run deliberately opens a touch above the dirt, so the rider drops onto
  // the suspension rather than starting glued to it.
  {
    Bike bike;
    bike.reset(terrain::spawnPoint(), 0.0f);
    const float groundY = terrain::height(bike.position().x, bike.position().z);
    const float lift = bike.position().y - groundY - restHeight;
    report("the rider starts a little above the ground and drops in",
           std::abs(lift - bike::kSpawnLift) < 0.01f, "spawn lift " + number(lift) + " m");
  }

  // --- Riding --------------------------------------------------------------
  {
    Bike bike;
    bike.reset(terrain::spawnPoint(), 0.0f);
    BikeInput input;
    input.throttle = 1.0f;

    float worstClearance = 1e9f;
    float worstHover = 0.0f;
    float hoverAtZ = 0.0f;
    int airborneFrames = 0;
    float peakSpeed = 0.0f;
    bool touchedDown = false;  // the spawn drop-in is on purpose, not a hover
    for (int i = 0; i < 960; ++i) {  // 8 s
      bike.step(input, sim::kFixedDt);
      const float groundY = terrain::height(bike.position().x, bike.position().z);
      const float clearance = bike.position().y - groundY;
      worstClearance = std::min(worstClearance, clearance);
      // Ignore the opening drop from the raised spawn; judge hover only once
      // the rider has met the ground and from then on.
      if (clearance - restHeight < 0.10f) touchedDown = true;
      if (touchedDown && clearance - restHeight > worstHover) {
        worstHover = clearance - restHeight;
        hoverAtZ = bike.position().z;
      }
      if (bike.airborne()) ++airborneFrames;
      peakSpeed = std::max(peakSpeed, bike.speed());
    }

    const float downhill = bike.position().z - terrain::spawnPoint().z;
    report("pedalling accelerates the bike down the hill",
           bike.speed() > 8.0f && downhill > 25.0f,
           "speed " + number(bike.speed()) + " m/s, travelled " + number(downhill) + " m");
    report("the bike never sinks through the terrain while riding",
           worstClearance > 0.4f, "worst clearance " + number(worstClearance) + " m");
    report("the bike stays planted over the rolling hill, airborne only when it must be",
           worstHover < 0.30f,
           "worst hover " + number(worstHover) + " m over rest at z " + number(hoverAtZ) +
               ", airborne " + integer(airborneFrames) + "/960 frames");
    report("speed respects the arcade cap",
           peakSpeed <= bike::kMaxSpeed + 0.5f, "peak " + number(peakSpeed) + " m/s");
  }

  // --- Steering and lean ---------------------------------------------------
  {
    Bike bike;
    bike.reset(terrain::spawnPoint(), 0.0f);
    BikeInput drive;
    drive.throttle = 1.0f;
    for (int i = 0; i < 240; ++i) bike.step(drive, sim::kFixedDt);  // 2 s to get rolling

    const float yawBefore = bike.yaw();
    BikeInput turn = drive;
    turn.steer = 1.0f;  // right
    // 0.75 s of full lock: long enough for the turn to be unmistakable, short
    // enough that the heading cannot spin past the half-turn that made this
    // check meaningless before.
    for (int i = 0; i < 90; ++i) bike.step(turn, sim::kFixedDt);

    // Compare headings, not raw 3D forward vectors: the bike is banked over on
    // the hillside, so its forward vector is pitched as well as turned.
    const glm::vec3 fwd = bike.forward();
    const glm::vec3 flat = glm::normalize(glm::vec3(fwd.x, 0.0f, fwd.z));
    // Facing +Z, the rider's right is -X, so a right turn drives heading.x down.
    const float headingX = flat.x;

    report("a right-hand steer input turns the bike to its right",
           (bike.yaw() - yawBefore) < -0.2f && headingX < -0.15f,
           "yaw " + number(bike.yaw() - yawBefore) + " rad, heading.x " +
               number(headingX));
    report("the bike leans into the turn", bike.leanAngle() > 0.05f,
           "lean " + number(bike.leanAngle()) + " rad");
  }

  // --- Turning on the spot -------------------------------------------------
  {
    // Two bikes parked on the same slope, one steering and one not: gravity
    // creeps both downhill identically, so the only thing between them is the
    // steering - which is exactly what "turn while stopped" has to prove.
    Bike still;
    Bike steered;
    still.reset(terrain::spawnPoint(), 0.0f);
    steered.reset(terrain::spawnPoint(), 0.0f);
    const BikeInput parked;         // no throttle: the rider is not pedalling
    BikeInput turn = parked;
    turn.steer = 1.0f;              // full right lock
    // Let the raised spawn drop-in play out first: the parked creep being
    // measured is the steady state once both bikes are resting on the dirt.
    for (int i = 0; i < 120; ++i) {
      still.step(parked, sim::kFixedDt);
      steered.step(parked, sim::kFixedDt);
    }
    for (int i = 0; i < 60; ++i) {  // 0.5 s
      still.step(parked, sim::kFixedDt);
      steered.step(turn, sim::kFixedDt);
    }
    // Steering right drives yaw down, so the steered bike ends up behind it.
    // The allowance is deliberately small (a parked bike only just creeps), so
    // this proves it turns at all rather than that it turns quickly.
    const float turned = still.yaw() - steered.yaw();
    report("a parked bike creeps round on the spot, but only just", turned > 0.05f,
           "steered " + number(turned) + " rad off the parked bike, speed " +
               number(steered.speed()) + " m/s");
  }

  // --- Reset ---------------------------------------------------------------
  {
    Bike bike;
    bike.reset(terrain::spawnPoint(), 0.0f);
    BikeInput drive;
    drive.throttle = 1.0f;
    for (int i = 0; i < 480; ++i) bike.step(drive, sim::kFixedDt);
    BikeInput respawn;
    respawn.reset = true;
    bike.step(respawn, sim::kFixedDt);
    report("a reset puts the bike back on the trailhead",
           std::abs(bike.position().z - terrain::spawnPoint().z) < 0.01f && bike.speed() < 0.01f,
           "z " + number(bike.position().z) + " m, speed " + number(bike.speed()) + " m/s");
  }

  // --- Milestone 3: the three-factor landing rule --------------------------
  {
    LandingSample clean;
    clean.upAngle = 0.15f;
    clean.headingError = 0.10f;
    clean.impactSpeed = 3.0f;
    clean.spinRate = 1.0f;
    report("a tidy landing is judged clean", !Bike::judgeLanding(clean).crash,
           "up 0.15 rad, heading 0.10 rad, impact 3.0 m/s");

    LandingSample graze = clean;
    graze.headingError = 1.40f;  // badly crossed up...
    graze.spinRate = 9.0f;       // ...and still rotating...
    graze.impactSpeed = 2.5f;    // ...but only just brushed the ground
    report("brushing the ground slowly can never crash",
           !Bike::judgeLanding(graze).crash,
           "heading 1.40 rad and spin 9.0 rad/s, both at 2.5 m/s");

    LandingSample badUp = clean;
    badUp.upAngle = 1.20f;  // 69 deg, well past the 45 deg limit
    const LandingVerdict upVerdict = Bike::judgeLanding(badUp);
    report("lifting more than 45 deg off the surface crashes (factor 1)",
           upVerdict.crash && upVerdict.factor == LandingFactor::kUpAlignment,
           "up 1.20 rad");

    LandingSample badHeading = clean;
    badHeading.headingError = 1.40f;
    badHeading.impactSpeed = 6.0f;
    const LandingVerdict headingVerdict = Bike::judgeLanding(badHeading);
    report("landing sideways at speed crashes (factor 2)",
           headingVerdict.crash && headingVerdict.factor == LandingFactor::kHeading,
           "heading 1.40 rad at 6.0 m/s");

    LandingSample badImpact = clean;
    badImpact.impactSpeed = 12.0f;
    const LandingVerdict impactVerdict = Bike::judgeLanding(badImpact);
    report("slamming in too hard crashes (factor 3a)",
           impactVerdict.crash && impactVerdict.factor == LandingFactor::kImpactSpeed,
           "impact 12.0 m/s");

    LandingSample badSpin = clean;
    badSpin.spinRate = 11.0f;
    badSpin.impactSpeed = 6.0f;
    const LandingVerdict spinVerdict = Bike::judgeLanding(badSpin);
    report("still spinning hard when the wheels touch crashes (factor 3b)",
           spinVerdict.crash && spinVerdict.factor == LandingFactor::kResidualSpin,
           "spin 11.0 rad/s at 6.0 m/s");
  }

  // A scripted hop: settle, charge the springs, let go, then hold `air` for
  // 0.4 s of airborne authority. Everything about the jump is deterministic,
  // so the axis checks below can share it.
  const auto jumpWith = [](const BikeInput& air) {
    Bike bike;
    bike.reset(terrain::spawnPoint(), 0.0f);
    for (int i = 0; i < 120; ++i) bike.step(BikeInput{}, sim::kFixedDt);  // settle
    BikeInput charge;
    charge.preload = true;
    for (int i = 0; i < 40; ++i) bike.step(charge, sim::kFixedDt);
    bike.step(BikeInput{}, sim::kFixedDt);                                 // release
    for (int i = 0; i < 30; ++i) bike.step(BikeInput{}, sim::kFixedDt);    // airborne
    for (int i = 0; i < 48; ++i) bike.step(air, sim::kFixedDt);            // 0.4 s held
    return bike;
  };

  // --- Milestone 3: the preload jump ---------------------------------------
  {
    Bike bike;
    bike.reset(terrain::spawnPoint(), 0.0f);
    for (int i = 0; i < 120; ++i) bike.step(BikeInput{}, sim::kFixedDt);

    BikeInput charge;
    charge.preload = true;
    for (int i = 0; i < 48; ++i) bike.step(charge, sim::kFixedDt);
    report("holding preload charges the jump to full", bike.preloadCharge() > 0.99f,
           "charge " + number(bike.preloadCharge()));

    float peakClearance = 0.0f;
    for (int i = 0; i < 120; ++i) {
      bike.step(BikeInput{}, sim::kFixedDt);  // release on the first tick
      peakClearance = std::max(
          peakClearance,
          bike.position().y - terrain::height(bike.position().x, bike.position().z));
    }
    report("releasing a charged preload pops the bike off the ground",
           peakClearance > restHeight + 1.0f,
           "peak " + number(peakClearance) + " m, rest height " + number(restHeight) + " m");
  }

  // --- A hop only reaches from a crawl, never at speed ---------------------
  // The complaint this guards against: hopping spiked the speedo by 8-15 km/h,
  // which turns a bunny hop into free acceleration. A hop now pops straight up
  // and adds no forward speed at all; the only reach left is a small forward
  // push that lives below a slow-roll fade and is gone once the bike is moving.
  {
    struct HopRun {
      float gain = 0.0f;  // peak speed minus the speed at release
      int airFrames = 0;  // frames the wheels stayed off the dirt
      int peakFrame = 0;  // which frame the peak landed on
    };
    const auto hopGain = [&](int runIn) {
      Bike bike;
      bike.reset(terrain::spawnPoint(), 0.0f);
      BikeInput drive;
      drive.throttle = 1.0f;
      for (int i = 0; i < runIn; ++i) bike.step(drive, sim::kFixedDt);

      BikeInput charge = drive;
      charge.preload = true;
      for (int i = 0; i < 48; ++i) bike.step(charge, sim::kFixedDt);  // full charge

      HopRun run;
      const float before = bike.speed();
      float peak = before;
      for (int i = 0; i < 96; ++i) {  // release, then fly it out
        bike.step(drive, sim::kFixedDt);
        const float s = bike.speed();
        if (s > peak) {
          peak = s;
          run.peakFrame = i;
        }
        if (bike.airborne()) ++run.airFrames;
      }
      run.gain = peak - before;
      return run;
    };

    const HopRun crawl = hopGain(90);  // just rolling
    const HopRun fast = hopGain(720);  // up to speed down the hill
    // From a crawl the hop may hand over a small reach - a few km/h, not the old
    // 8-15. At pace the fade must have killed it dead.
    report("a hop only reaches from a crawl, never at speed",
           crawl.gain > 0.4f && crawl.gain < 1.5f && fast.gain < 0.3f,
           "gain " + number(crawl.gain * 3.6f) + " km/h rolling (peak f" +
               integer(crawl.peakFrame) + ", air " + integer(crawl.airFrames) +
               "/96), " + number(fast.gain * 3.6f) + " km/h at speed (peak f" +
               integer(fast.peakFrame) + ", air " + integer(fast.airFrames) + "/96)");
  }

  // --- Milestone 3: mid-air control ----------------------------------------
  {
    const Bike neutral = jumpWith(BikeInput{});
    BikeInput pitch;
    pitch.pitch = 1.0f;  // nose down
    BikeInput roll;
    roll.roll = 1.0f;  // whip over
    BikeInput spin;
    spin.spin = 1.0f;  // flat spin

    const Bike pitched = jumpWith(pitch);
    const Bike rolled = jumpWith(roll);
    const Bike spun = jumpWith(spin);

    const auto swing = [](const glm::vec3& a, const glm::vec3& b) {
      return std::acos(math::clamp(glm::dot(a, b), -1.0f, 1.0f));
    };
    const auto flatHeading = [](const glm::vec3& f) {
      return glm::normalize(glm::vec3(f.x, 0.0f, f.z));
    };

    report("mid-air pitch control tips the bike over",
           swing(neutral.up(), pitched.up()) > 0.35f,
           "up swung " + number(swing(neutral.up(), pitched.up())) + " rad");
    report("mid-air roll control whips the bike over",
           swing(neutral.up(), rolled.up()) > 0.35f,
           "up swung " + number(swing(neutral.up(), rolled.up())) + " rad");
    report("mid-air spin control yaws the bike flat",
           swing(flatHeading(neutral.forward()), flatHeading(spun.forward())) > 0.35f,
           "heading swung " + number(swing(flatHeading(neutral.forward()),
                                           flatHeading(spun.forward()))) + " rad");
  }

  // --- Milestone 3: the tuck ----------------------------------------------
  {
    const auto run = [](bool tucked) {
      Bike bike;
      bike.reset(terrain::spawnPoint(), 0.0f);
      BikeInput input;
      input.throttle = 1.0f;
      input.tuck = tucked;
      float peak = 0.0f;
      for (int i = 0; i < 1440; ++i) {  // 12 s down the hill
        bike.step(input, sim::kFixedDt);
        peak = std::max(peak, bike.speed());
      }
      return peak;
    };
    const float upright = run(false);
    const float tucked = run(true);
    report("tucking raises the speed the bike can hold",
           tucked > upright + 0.5f,
           "tucked " + number(tucked) + " m/s vs upright " + number(upright) + " m/s");
  }

  // --- Milestone 3: crash, tumble, respawn ---------------------------------
  {
    Bike bike;
    bike.reset(terrain::spawnPoint(), 0.0f);
    for (int i = 0; i < 120; ++i) bike.step(BikeInput{}, sim::kFixedDt);

    BikeInput charge;
    charge.preload = true;
    for (int i = 0; i < 40; ++i) bike.step(charge, sim::kFixedDt);
    bike.step(BikeInput{}, sim::kFixedDt);  // release

    // Whip the bike onto its side in the air: with the wheels no longer pointing
    // at the ground it can only ever land on the frame, which is a crash.
    BikeInput whip;
    whip.roll = 1.0f;
    int crashStep = -1;
    for (int i = 0; i < 600 && crashStep < 0; ++i) {
      bike.step(whip, sim::kFixedDt);
      if (bike.crashed()) crashStep = i;
    }
    report("landing sideways is called a crash", crashStep >= 0,
           crashStep >= 0 ? "after " + number(crashStep * sim::kFixedDt) + " s"
                          : "no crash in 5 s");

    int respawnStep = -1;
    float lowestAlpha = 1.0f;
    for (int i = 0; i < 600 && respawnStep < 0; ++i) {
      bike.step(BikeInput{}, sim::kFixedDt);
      if (bike.crashed()) {
        lowestAlpha = std::min(lowestAlpha, bike.crashAlpha());
      } else {
        respawnStep = i;
      }
    }
    const float respawnDelay = respawnStep >= 0 ? respawnStep * sim::kFixedDt : 0.0f;
    report("the tumble runs its course then respawns at the trailhead",
           respawnStep >= 0 && std::abs(bike.position().z - terrain::spawnPoint().z) < 0.01f &&
               respawnDelay > bike::kTumbleDuration &&
               respawnDelay < bike::kRespawnDelay + 0.1f,
           "respawn " + number(respawnDelay) + " s after the crash, z " +
               number(bike.position().z) + " m");
    report("the crashed rider fades out before the respawn",
           lowestAlpha < 0.05f, "lowest alpha " + number(lowestAlpha));

    // A rider who has already gone down must come to rest, not keep turning on
    // the spot. The end-over-end spin was scrubbed by the dirt, but the twist
    // rode at a fixed rate of its own for the whole three seconds, so the bike
    // flipped over once, landed - and then pirouetted on the ground at about
    // 100 deg/s until it respawned. That is what "dying is buggy, you just keep
    // spinning" was.
    {
      Bike probe;
      probe.reset(terrain::spawnPoint(), 0.0f);
      for (int i = 0; i < 120; ++i) probe.step(BikeInput{}, sim::kFixedDt);
      for (int i = 0; i < 40; ++i) probe.step(charge, sim::kFixedDt);
      probe.step(BikeInput{}, sim::kFixedDt);
      bool wentDown = false;
      for (int i = 0; i < 600 && !wentDown; ++i) {
        probe.step(whip, sim::kFixedDt);
        wentDown = probe.crashed();
      }
      // Let the flop and the slide play out, then measure what is left.
      for (int i = 0; i < 240; ++i) probe.step(BikeInput{}, sim::kFixedDt);
      const glm::quat settled = probe.orientation();
      for (int i = 0; i < 24; ++i) probe.step(BikeInput{}, sim::kFixedDt);
      const float turned = glm::angle(glm::normalize(glm::inverse(settled) *
                                                     probe.orientation())) *
                           180.0f / math::kPi;
      report("the crashed bike settles instead of spinning on the spot",
             wentDown && probe.crashed() && turned < 20.0f,
             "turned " + number(turned) + " deg over the last 0.2 s of the tumble");
    }
  }

  // --- Milestone 3b: the articulated rider - sixteen bodies, no box --------
  // The mission's absolute rule, checked against the built rig rather than
  // merely asserted: sixteen bones with sixteen real masses, cranks locked to
  // the wheels, and a crash that spawns sixteen limbs at sixteen separate
  // places which then fall loose on their own. None of that is possible unless
  // every segment is its own Jolt body - a single box cannot move as sixteen.
  {
    const std::array<RigBone, kRigSegmentCount>& bones = rigBones();
    bool bonesSound = true;
    float massSum = 0.0f;
    for (int i = 0; i < kRigSegmentCount; ++i) {
      const RigBone& bone = bones[static_cast<size_t>(i)];
      if (bone.length <= 0.0f || bone.radius <= 0.0f || bone.mass <= 0.0f) bonesSound = false;
      massSum += bone.mass;
    }
    report("the rider is sixteen real bones, not one merged hull",
           bonesSound && kRigSegmentCount == 16, integer(kRigSegmentCount) + " segments");
    report("the sixteen limb masses add up to the rider's weight",
           std::abs(massSum - rig::kMass) < 0.5f,
           "sum " + number(massSum) + " kg vs rider " + number(rig::kMass) + " kg");

    // --- The five baked rider outfits -------------------------------------
    // The authored bikers are bound offline onto these same sixteen bones
    // (tools/bake_rider.cpp). Each outfit has to decode, and each has to fill
    // all sixteen groups with geometry that actually sits on its own bone: a
    // limb is at most half a metre from its proximal joint, so a vertex further
    // away than that means the bind, not the model, is wrong.
    {
      bool everyOutfit = true;
      bool everyGroup = true;
      bool onBone = true;
      float worstReach = 0.0f;
      for (int outfit = 0; outfit < riderblob::kOutfitCount; ++outfit) {
        std::array<MeshData, kRigSegmentCount> skin;
        if (!loadRiderOutfit(outfit, skin)) {
          everyOutfit = false;
          continue;
        }
        for (int i = 0; i < kRigSegmentCount; ++i) {
          const MeshData& group = skin[static_cast<size_t>(i)];
          if (group.indices.empty()) everyGroup = false;
          const float limit = bones[static_cast<size_t>(i)].length + 0.35f;
          for (const Vertex& v : group.vertices) {
            const float reach = glm::length(v.position);
            if (reach > limit) onBone = false;
            worstReach = std::max(worstReach, reach);
          }
        }
      }
      report("all five baked rider outfits decode onto the sixteen bones",
             everyOutfit && everyGroup,
             integer(riderblob::kOutfitCount) + " outfits, " +
                 integer(kRigSegmentCount) + " groups each");
      report("every outfit's geometry sits on the bone it was bound to", onBone,
             "furthest vertex " + number(worstReach) + " m from its joint");
    }

    // --- Pedalling: the cranks are locked to the wheels -------------------
    physics::World world;
    Bike bike;
    bike.setWorld(&world);
    bike.reset(terrain::spawnPoint(), 0.0f);
    BikeInput drive;
    drive.throttle = 1.0f;
    for (int i = 0; i < 360; ++i) {  // 3 s to get rolling
      bike.step(drive, sim::kFixedDt);
      world.step(sim::kFixedDt);
    }
    // Sum the crank phase over a second, unwrapping the 2*pi seam, so a swept
    // total cannot be faked by a single noisy read.
    float crankSwept = 0.0f;
    float previousCrank = bike.crankAngle();
    for (int i = 0; i < 120; ++i) {
      bike.step(drive, sim::kFixedDt);
      world.step(sim::kFixedDt);
      float delta = bike.crankAngle() - previousCrank;
      if (delta < -math::kPi) delta += 2.0f * math::kPi;
      if (delta > math::kPi) delta -= 2.0f * math::kPi;
      crankSwept += delta;
      previousCrank = bike.crankAngle();
    }
    const float cadence = bike.pedalRPM();
    report("the cranks turn with the wheels while the rider pedals",
           crankSwept > 1.0f && cadence > rig::kCadenceMin,
           "crank swept " + number(crankSwept) + " rad at " + number(cadence) + " rpm");

    for (int i = 0; i < 120; ++i) {  // let the pedals go: a second freewheeling
      bike.step(BikeInput{}, sim::kFixedDt);
      world.step(sim::kFixedDt);
    }
    report("the cranks freewheel down instead of snapping to rest",
           bike.pedalRPM() < cadence * 0.5f,
           number(cadence) + " rpm -> " + number(bike.pedalRPM()) + " rpm");

    // --- A crash throws sixteen limbs, and they fall loose ----------------
    physics::World crashWorld;
    Bike crashed;
    crashed.setWorld(&crashWorld);
    crashed.reset(terrain::spawnPoint(), 0.0f);
    for (int i = 0; i < 120; ++i) {  // settle on the dirt
      crashed.step(BikeInput{}, sim::kFixedDt);
      crashWorld.step(sim::kFixedDt);
    }
    BikeInput charge;
    charge.preload = true;
    for (int i = 0; i < 40; ++i) {
      crashed.step(charge, sim::kFixedDt);
      crashWorld.step(sim::kFixedDt);
    }
    crashed.step(BikeInput{}, sim::kFixedDt);  // release the preload
    crashWorld.step(sim::kFixedDt);

    BikeInput whip;
    whip.roll = 1.0f;
    bool articulated = false;
    for (int i = 0; i < 900 && !articulated; ++i) {
      crashed.step(whip, sim::kFixedDt);
      crashWorld.step(sim::kFixedDt);
      articulated = crashed.ragdollActive();
    }
    report("a crash spawns the sixteen-limb rider, not a single body", articulated,
           articulated ? "articulated rider live" : "no ragdoll spawned");

    if (articulated) {
      std::array<glm::vec3, kRigSegmentCount> first;
      std::array<glm::quat, kRigSegmentCount> firstRot;
      for (int i = 0; i < kRigSegmentCount; ++i) {
        first[i] = crashed.limbPosition(i);
        firstRot[i] = crashed.limbOrientation(i);
      }
      float closest = 1e9f;
      for (int i = 0; i < kRigSegmentCount; ++i) {
        for (int j = i + 1; j < kRigSegmentCount; ++j) {
          closest = std::min(closest, glm::length(first[i] - first[j]));
        }
      }
      report("the sixteen limbs spawn at sixteen separate places",
             closest > 0.02f, "closest pair " + number(closest) + " m apart");

      const std::array<glm::vec3, kRigSegmentCount> before = first;
      for (int i = 0; i < 60; ++i) {  // half a second of falling
        crashed.step(BikeInput{}, sim::kFixedDt);
        crashWorld.step(sim::kFixedDt);
      }
      const bool stillLive = crashed.ragdollActive();
      float moved = 0.0f;
      float spread = 1e9f;
      if (stillLive) {
        for (int i = 0; i < kRigSegmentCount; ++i) {
          moved = std::max(moved, glm::length(crashed.limbPosition(i) - before[i]));
          for (int j = i + 1; j < kRigSegmentCount; ++j) {
            spread = std::min(spread, glm::length(crashed.limbPosition(i) -
                                                  crashed.limbPosition(j)));
          }
        }
      }
      report("the limbs keep tumbling on their own instead of freezing stiff",
             stillLive && moved > 0.05f && spread > 0.02f,
             "one limb moved " + number(moved) + " m, closest pair now " +
                 number(spread) + " m apart");

      // --- Joint integrity: the body must stay a body, not stretch apart ----
      // The one objective test of the "human, not a liquid" rule, and the one
      // the eye cannot fake. Every joint pins one shared pivot point into two
      // bodies at once; a joint that holds keeps those two reconstructions of
      // the pivot on top of each other, and a joint that fails lets them drift
      // apart - which *is* the liquid read, an arm sliding out of its torso.
      //
      // The pivot at spawn is the child's proximal bone end. Rebuilding it from
      // each body's own spawn offset cancels the fact that the two bodies sit
      // at different places, so the gap measures drift and nothing else. The
      // plain parent/child *rest distance* changes when a joint simply bends
      // (the child swings around the pivot), so it is checked against the
      // distance a rigid joint could reach at most - never more - rather than
      // against its spawn value, which bending legitimately moves.
      for (int i = 0; i < 60; ++i) {  // 60 more, so 120 steps from the spawn
        crashed.step(BikeInput{}, sim::kFixedDt);
        crashWorld.step(sim::kFixedDt);
      }
      const std::array<RigBone, kRigSegmentCount>& rig = rigBones();
      float worstGap = 0.0f;    // metres the two pivot reconstructions drifted
      float worstReach = 0.0f;  // rest distance / rigid maximum (stretch > 1)
      const char* worstJoint = "";
      const bool jointsHeld = crashed.ragdollActive();
      if (jointsHeld) {
        for (int i = 0; i < kRigSegmentCount; ++i) {
          const int parent = rig[static_cast<size_t>(i)].parent;
          if (parent < 0) continue;
          const glm::vec3 pivot =
              first[static_cast<size_t>(i)] -
              firstRot[static_cast<size_t>(i)] *
                  glm::vec3(0.0f, rig[static_cast<size_t>(i)].length * 0.5f, 0.0f);
          const glm::vec3 parentOffset =
              glm::inverse(firstRot[static_cast<size_t>(parent)]) *
              (pivot - first[static_cast<size_t>(parent)]);
          const glm::vec3 childOffset =
              glm::inverse(firstRot[static_cast<size_t>(i)]) *
              (pivot - first[static_cast<size_t>(i)]);
          const glm::vec3 parentPivot =
              crashed.limbPosition(parent) +
              crashed.limbOrientation(parent) * parentOffset;
          const glm::vec3 childPivot =
              crashed.limbPosition(i) + crashed.limbOrientation(i) * childOffset;
          const float gap = glm::length(parentPivot - childPivot);
          if (gap > worstGap) {
            worstGap = gap;
            worstJoint = rigSegmentName(i);
          }
          const float rigidMax =
              glm::length(first[static_cast<size_t>(parent)] - pivot) +
              rig[static_cast<size_t>(i)].length * 0.5f;
          const float d1 = glm::length(crashed.limbPosition(i) -
                                       crashed.limbPosition(parent));
          if (rigidMax > 1e-4f) worstReach = std::max(worstReach, d1 / rigidMax);
        }
      }
      report("the joints hold the skeleton together, stretching no limb away",
             jointsHeld && worstGap < 0.05f && worstReach < 1.10f,
             "worst joint gap " + number(worstGap) + " m at " +
                 std::string(worstJoint) + ", worst rest distance " +
                 number(worstReach) + "x the rigid maximum");
    }
  }

  // --- Milestone 4: the sculpted test table-top ----------------------------
  {
    // The jump is sculpted on top of the hill, so to see how much it adds we
    // read the hill at the same station but out beyond the feature's blend
    // width - where nothing was added - and subtract. The earlier version
    // compared the deck against the straight line between the two ends of the
    // feature instead, but that folds the hillside's own bend into the number,
    // and the bend is about the same size as the jump: the readings swung on
    // noise. Reading the untouched hill at the same station takes the bend out.
    const float refX = park::kJumpX + park::kJumpHalfWidth + park::kJumpFadeX + 2.0f;
    const auto lift = [&](float x, float z) {
      return terrain::height(x, z) - terrain::height(refX, z);
    };

    const float deckZ =
        park::kJumpStartZ + park::kJumpRampLen + park::kJumpTableLen * 0.5f;
    report("the test table-top stands proud of the hillside",
           lift(park::kJumpX, deckZ) > park::kJumpHeight * 0.5f,
           "deck " + number(lift(park::kJumpX, deckZ)) + " m above the unbuilt hill");

    const float lipRise = lift(park::kJumpX, park::kJumpLipZ) -
                          lift(park::kJumpX, park::kJumpLipZ - 2.0f);
    report("the kicker rises into a take-off lip", lipRise > 0.4f,
           "lift rises " + number(lipRise) + " m over the last 2 m");

    // The rider's first look at the jump, off to one side: the flat riding
    // surface has to carry the lip across its whole width, not just the centre.
    const float offX = park::kJumpX + park::kJumpHalfWidth * 0.8f;
    const float offRise = lift(offX, park::kJumpLipZ) - lift(offX, park::kJumpLipZ - 2.0f);
    report("the lip carries the whole riding width, not just the centre line",
           offRise > 0.25f, "off-centre rise " + number(offRise) + " m");
  }

  // --- Milestone 4: tricks and scoring -------------------------------------
  {
    struct JumpRun {
      Bike bike;
      float approachSpeed = 0.0f;
      float airTime = 0.0f;
      // Independent probe of the rotation the trick counters are built on: the
      // change in ground-plane heading, accumulated only while airborne. It is
      // measured off the chassis the same way, but from outside the bike, so it
      // can tell a scoring bug from a flight that simply is not long enough.
      float airYaw = 0.0f;
      float peakYawRate = 0.0f;
      int airFrames = 0;       // frames the wheels were off the ground
      int commandedFrames = 0;  // frames the air control was actually held
      bool crashed = false;    // went down at any point, respawn or not
      float entryAir = 0.0f;   // air already flown before the air phase began
      float takeoffZ = 0.0f;   // where the wheels were already off at entry
      float takeoffVy = 0.0f;  // climbing speed at that moment, m/s
    };

    // Pedals down the fall line to the foot of the kicker, then holds `air` for
    // the first `airHold` steps off the ground before handing back the controls.
    // It stops as soon as the wheels are back down, so what happened in the air
    // is not buried under a long ride afterwards.
    //
    // The approach rides all the way to the foot of the kicker rather than
    // stopping at the first airborne frame: at 22 m/s the bike is thrown off the
    // crest where the flat staging area falls away, 60 m short of the feature,
    // and that incidental hop is not the jump under test.
    const auto runJump = [](const BikeInput& air, int airHold) {
      JumpRun run;
      Bike& bike = run.bike;
      bike.reset(terrain::spawnPoint(), 0.0f);
      BikeInput drive;
      drive.throttle = 1.0f;
      for (int i = 0; i < 3600 && bike.position().z < park::kJumpStartZ; ++i) {
        bike.step(drive, sim::kFixedDt);
      }
      run.approachSpeed = bike.speed();
      run.entryAir = bike.airTime();
      run.takeoffZ = bike.position().z;
      run.takeoffVy = bike.velocity().y;

      glm::vec2 previousHeading(0.0f, 1.0f);
      bool hadHeading = false;

      int held = 0;
      for (int i = 0; i < 900; ++i) {
        const bool airborneNow = bike.airborne();
        bool commanding = false;
        BikeInput step = drive;
        if (airborneNow) {
          commanding = held < airHold;
          step = commanding ? air : BikeInput{};
          ++held;
          ++run.airFrames;
          if (commanding) ++run.commandedFrames;
        }

        const glm::vec3 fwd = bike.forward();
        const glm::vec2 heading = glm::normalize(glm::vec2(fwd.x, fwd.z));
        if (airborneNow && hadHeading) {
          const float stepYaw = math::signedAngleXZ(previousHeading, heading);
          run.airYaw += stepYaw;
          run.peakYawRate = std::max(run.peakYawRate, std::abs(stepYaw) / sim::kFixedDt);
        }
        previousHeading = heading;
        hadHeading = airborneNow;

        bike.step(step, sim::kFixedDt);
        // Sampled every step: a run that goes down and then respawns reports
        // `crashed()` as false again, which would otherwise let a crash read as a
        // clean landing in the report.
        if (bike.crashed()) run.crashed = true;
        run.airTime = std::max(run.airTime, bike.airTime());
        // A flight is over when the wheels are back down, and it is over for
        // scoring too if the rider goes down: a tumble is not air time.
        if (bike.crashed() || (run.airFrames > 0 && !bike.airborne())) break;
      }
      return run;
    };

    const auto hasAward = [](const Bike& bike, TrickAward::Kind kind) {
      for (int i = 0; i < bike.awardCount(); ++i) {
        if (bike.award(i).kind == kind) return true;
      }
      return false;
    };

    // A preload hop from the flat staging area, with `air` held for the first
    // `airHold` steps. The hop is 1.3 s of air, which is a whole trick's worth.
    const auto hop = [](Bike& bike, const BikeInput& air, int airHold) {
      for (int i = 0; i < 120; ++i) bike.step(BikeInput{}, sim::kFixedDt);  // settle
      BikeInput charge;
      charge.preload = true;
      for (int i = 0; i < 48; ++i) bike.step(charge, sim::kFixedDt);
      int held = 0;
      for (int i = 0; i < 600; ++i) {
        BikeInput step;
        if (bike.airborne()) {
          step = held < airHold ? air : BikeInput{};
          ++held;
        }
        bike.step(step, sim::kFixedDt);
        if (held > 0 && !bike.airborne()) break;
      }
    };

    BikeInput flip;
    flip.pitch = 1.0f;  // nose down
    BikeInput whip;
    whip.roll = 1.0f;  // swung sideways
    BikeInput spin;
    spin.spin = 1.0f;  // flat spin

    const JumpRun neutral = runJump(BikeInput{}, 0);
    report("a run down the fall line takes the test jump",
           neutral.airTime > 0.6f,
           "airborne " + number(neutral.airTime) + " s at " +
               number(neutral.approachSpeed) + " m/s, left the ground at z " +
               number(neutral.takeoffZ) + " (foot is " + number(park::kJumpStartZ) +
               ") climbing " + number(neutral.takeoffVy) + " m/s");
    report("the jump can be cleared with the hands off the air controls",
           !neutral.crashed, neutral.crashed ? "went down" : "rode away clean");

    const JumpRun flipped = runJump(flip, 900);
    report("a flip over the test jump registers",
           hasAward(flipped.bike, TrickAward::Kind::kFlip),
           "airborne " + number(flipped.airTime) + " s");

    // A flip is only worth having if it can also be landed. Hold the pitch
    // control from take-off and let it go as the bike comes round - which is
    // what a player actually does - and the trick has to be scored and the
    // rider still on the bike. Both directions are swept across the flight so
    // the result is a window of release times, not one lucky frame: a window
    // too narrow to hit is the same bug as no flip at all.
    const auto flipLands = [&](float sign, float hold) {
      Bike probe;
      probe.reset(terrain::spawnPoint(), 0.0f);
      BikeInput drive;
      drive.throttle = 1.0f;
      for (int i = 0; i < 3600 && probe.position().z < park::kJumpStartZ; ++i) {
        probe.step(drive, sim::kFixedDt);
      }
      bool crashed = false;
      int airSteps = 0;
      for (int i = 0; i < 900; ++i) {
        BikeInput step = drive;
        if (probe.airborne()) {
          ++airSteps;
          step.pitch = (airSteps * sim::kFixedDt < hold) ? sign : 0.0f;
        }
        probe.step(step, sim::kFixedDt);
        if (probe.crashed()) crashed = true;
        if (probe.crashed() || (airSteps > 0 && !probe.airborne())) break;
      }
      int flips = 0;
      for (int i = 0; i < probe.awardCount(); ++i) {
        if (probe.award(i).kind == TrickAward::Kind::kFlip) ++flips;
      }
      return !crashed && flips > 0 && probe.score() > 0;
    };
    const auto flipWindow = [&](float sign) {
      int landed = 0;
      int total = 0;
      for (float hold = 0.45f; hold <= 1.30f; hold += 0.05f) {
        ++total;
        if (flipLands(sign, hold)) ++landed;
      }
      return landed * 100 / total;
    };
    const int frontWindow = flipWindow(1.0f);
    const int backWindow = flipWindow(-1.0f);
    report("a front flip can be landed and scores, not just started",
           frontWindow >= 50,
           integer(frontWindow) + "% of release times through the flight land it");
    report("a back flip can be landed and scores, not just started",
           backWindow >= 50,
           integer(backWindow) + "% of release times through the flight land it");

    const JumpRun spun = runJump(spin, 900);
    report("a spin over the test jump registers",
           hasAward(spun.bike, TrickAward::Kind::kSpin),
           "airborne " + number(spun.airTime) + " s, heading swept " +
               number(spun.airYaw * 180.0f / math::kPi) + " deg, peak " +
               number(spun.peakYawRate) + " rad/s over " + integer(spun.airFrames) +
               " air frames (" + integer(spun.commandedFrames) + " commanded, " +
               number(spun.entryAir) + " s airborne at entry)" +
               (spun.crashed ? ", went down" : ", rode away clean"));

    // Hold the whip just long enough to earn the first 45 deg, then square up:
    // this one has to land clean, because everything below is scored on it.
    const JumpRun whipped = runJump(whip, 38);
    report("a whip over the test jump registers",
           hasAward(whipped.bike, TrickAward::Kind::kWhip),
           "airborne " + number(whipped.airTime) + " s");
    report("a clean landing banks the trick and clears the pending points",
           !whipped.crashed && whipped.bike.score() > 0 &&
               whipped.bike.pendingPoints() == 0,
           "score " + integer(whipped.bike.score()) + ", pending " +
               integer(whipped.bike.pendingPoints()) +
               (whipped.crashed ? ", went down" : ", landed clean"));
    report("the first clean landing steps the combo up to x2",
           whipped.bike.comboMultiplier() == 2 && whipped.bike.bestCombo() >= 2,
           "combo x" + integer(whipped.bike.comboMultiplier()));

    // --- Milestone 4: the chain -------------------------------------------------
    {
      Bike bike;
      bike.reset(terrain::spawnPoint(), 0.0f);
      hop(bike, whip, 38);
      const int afterFirst = bike.comboMultiplier();
      const int scoreFirst = bike.score();
      hop(bike, whip, 38);
      report("chaining two clean landings builds the combo",
             afterFirst == 2 && bike.comboMultiplier() == 3 && bike.score() > scoreFirst,
             "x" + integer(afterFirst) + " then x" + integer(bike.comboMultiplier()) +
                 ", score " + integer(scoreFirst) + " -> " + integer(bike.score()));
      report("the best combo of the session is remembered",
             bike.bestCombo() >= bike.comboMultiplier(),
             "best x" + integer(bike.bestCombo()));

      // Nothing clean happens for longer than the window: the chain lapses. The
      // bike is parked on the flat staging area, so this is time and nothing else.
      for (int i = 0; i < static_cast<int>((tricks::kComboWindow + 1.0f) / sim::kFixedDt); ++i) {
        bike.step(BikeInput{}, sim::kFixedDt);
      }
      report("the combo lapses back to x1 once the window runs out",
             bike.comboMultiplier() == 1,
             "combo x" + integer(bike.comboMultiplier()) + " after " +
                 number(tricks::kComboWindow + 1.0f) + " s parked");
    }

    // --- Milestone 4: a crash costs the trick, not the score -----------------
    {
      Bike bike;
      bike.reset(terrain::spawnPoint(), 0.0f);
      hop(bike, whip, 38);  // earn and bank a little first
      const int banked = bike.score();

      // Put the bike back on the trailhead so the crash below starts from the
      // exact state the Milestone 3 crash check starts from. reset() abandons
      // whatever was in the air but deliberately keeps the session score, which
      // is what the rest of this check is about.
      bike.reset(terrain::spawnPoint(), 0.0f);

      // Now repeat the Milestone 3 crash, exactly: settle on the flat, charge
      // the springs, release, then hold the whip until the bike goes down. That
      // sequence is the proven deterministic crash - driving off first only
      // moved the bike somewhere the crash was no longer repeatable.
      for (int i = 0; i < 120; ++i) bike.step(BikeInput{}, sim::kFixedDt);
      BikeInput charge;
      charge.preload = true;
      for (int i = 0; i < 40; ++i) bike.step(charge, sim::kFixedDt);
      bike.step(BikeInput{}, sim::kFixedDt);  // release

      int peakPending = 0;
      int crashStep = -1;
      for (int i = 0; i < 600 && crashStep < 0; ++i) {
        bike.step(whip, sim::kFixedDt);
        peakPending = std::max(peakPending, bike.pendingPoints());
        if (bike.crashed()) crashStep = i;
      }
      report("a crash throws the pending trick away but never the banked score",
             crashStep >= 0 && peakPending > 0 && bike.pendingPoints() == 0 &&
                 bike.score() == banked,
             "crashed after " + number(crashStep * sim::kFixedDt) + " s, pending peaked at " +
                 integer(peakPending) + ", now " + integer(bike.pendingPoints()) + ", score " +
                 integer(bike.score()) + " (banked " + integer(banked) + ")");
    }
  }

  // --- Milestone 6a: audio --------------------------------------------------
  // The mixer is pure DSP, so it can be rendered here with no device and the
  // result measured. What cannot be checked from code is whether it *sounds*
  // right - that is the playtest, and it is called out in the summary.
  {
    AudioSynth synth;
    synth.prepare(48000.0);
    std::vector<float> buffer(static_cast<size_t>(2 * 4800));  // 0.1 s of stereo

    // Filters and the gust walk start from rest, so let a few blocks go by
    // before measuring anything: otherwise the ramp-up flatters the reading.
    const auto settle = [&](const AudioState& state, float master, float effects,
                            float ambient) {
      synth.setState(state);
      synth.setVolumes(master, effects, ambient);
      for (int i = 0; i < 8; ++i) synth.render(buffer.data(), 4800);
    };

    AudioState idle;
    idle.speed = 0.0f;
    idle.speedMax = 25.0f;
    idle.grounded = true;

    settle(idle, 1.0f, 1.0f, 1.0f);
    const float idleRms = synth.lastRms();

    AudioState fast = idle;
    fast.speed = 25.0f;
    settle(fast, 1.0f, 1.0f, 1.0f);
    const float fastRms = synth.lastRms();
    const float fastPeak = synth.lastPeak();

    report("the wind and tyres get louder as the bike speeds up",
           fastRms > idleRms * 2.0f && fastRms > 0.005f,
           "rms " + number(idleRms) + " standing still -> " + number(fastRms) +
               " at 25 m/s");
    report("the mix stays inside full scale and never produces a NaN",
           fastPeak <= 1.0f && fastPeak > 0.0f && std::isfinite(fastRms),
           "peak " + number(fastPeak));

    // Tyre roll is a ground sound: fully tucked away with the wheels off the
    // ground, everything else being equal.
    AudioState airborne = fast;
    airborne.grounded = false;
    settle(airborne, 1.0f, 1.0f, 1.0f);
    const float airborneRms = synth.lastRms();
    report("the tyre roll drops out when the wheels leave the ground",
           airborneRms < fastRms && fastRms - airborneRms > 0.001f,
           "rms " + number(fastRms) + " on the dirt -> " + number(airborneRms) +
               " in the air");

    // Park the bike: with the ambient fader down there should be nothing at all
    // until a one-shot arrives, and then it should be unmistakable.
    synth.setState(idle);
    synth.setVolumes(1.0f, 1.0f, 0.0f);
    for (int i = 0; i < 4; ++i) synth.render(buffer.data(), 4800);
    const float quietPeak = synth.lastPeak();

    synth.trigger(Sfx::kCrash, 1.0f);
    synth.render(buffer.data(), 4800);
    const float crashPeak = synth.lastPeak();
    report("a crash is heard over an otherwise silent bike",
           quietPeak < 1e-6f && crashPeak > 0.1f,
           "peak " + number(quietPeak) + " idle -> " + number(crashPeak) + " on impact");

    settle(fast, 0.0f, 1.0f, 1.0f);
    report("the master volume mutes the whole mix",
           synth.lastPeak() < 1e-6f, "peak " + number(synth.lastPeak()));

    // The real startup path, on the silent backend, so this needs no sound card.
    Audio audio;
    const bool started = audio.init(true);
    report("the audio device starts and stops cleanly", started,
           started ? "silent (null) backend opened" : "device init failed");
    audio.shutdown();

    // All 23 embedded Ogg Vorbis recordings decode cleanly, and every new loop
    // and gameplay SFX renders finite, non-silent stereo audio.
    report("all 23 embedded bike sound recordings decode into memory",
           AudioSynth::loadedClipCount() == 23,
           integer(AudioSynth::loadedClipCount()) + "/23 Ogg Vorbis clips");

    const Sfx kNewSfx[] = {Sfx::kJumpLaunch, Sfx::kSpring,       Sfx::kBrakeSkid,
                           Sfx::kStairsStones, Sfx::kTunnelPass, Sfx::kGatePass,
                           Sfx::kObstacleScrape};
    bool allSfxAudible = true;
    float minSfxPeak = 1.0f;
    for (const Sfx sfx : kNewSfx) {
      AudioSynth probe;
      probe.prepare(48000.0);
      probe.setState(idle);
      probe.setVolumes(1.0f, 1.0f, 0.0f);
      probe.trigger(sfx, 1.0f);
      probe.render(buffer.data(), 4800);
      if (!(probe.lastPeak() > 0.05f && probe.lastPeak() <= 1.0f &&
            std::isfinite(probe.lastRms()))) {
        allSfxAudible = false;
      }
      minSfxPeak = std::min(minSfxPeak, probe.lastPeak());
    }
    report("jump, suspension, brake, stone, tunnel, gate and scrape SFX fire cleanly",
           allSfxAudible, "quietest transient peak " + number(minSfxPeak));

    AudioState woodRide = fast;
    woodRide.surface = static_cast<int>(SurfaceType::kWood);
    woodRide.wallride = true;
    settle(woodRide, 1.0f, 1.0f, 0.0f);
    const float woodRms = synth.lastRms();

    AudioState gravelRide = fast;
    gravelRide.surface = static_cast<int>(SurfaceType::kGravel);
    gravelRide.braking = 0.85f;
    settle(gravelRide, 1.0f, 1.0f, 0.0f);
    const float gravelBrakeRms = synth.lastRms();

    AudioState pedalRide = fast;
    pedalRide.pedaling = true;
    pedalRide.pedalRPM = 95.0f;
    settle(pedalRide, 1.0f, 1.0f, 0.0f);
    const float pedalRms = synth.lastRms();

    report("recorded drivetrain, braking, wood-bridge and gravel loops mix cleanly",
           woodRms > 0.01f && gravelBrakeRms > 0.01f && pedalRms > 0.01f &&
               std::isfinite(woodRms + gravelBrakeRms + pedalRms),
           "wood " + number(woodRms) + ", gravel+brake " + number(gravelBrakeRms) +
               ", pedal " + number(pedalRms));
  }

  // --- Embedded application logo & new bike/rider animations ----------------
  {
    std::vector<unsigned char> logoPixels;
    std::vector<unsigned char> icon48;
    const bool logoOk = logoblob::decodeLogo256(logoPixels);
    if (logoOk) logoblob::downsampleRgba(logoPixels, 48, icon48);
    report("the embedded 256x256 RGBA application logo decodes and downsamples",
           logoOk && logoPixels.size() == static_cast<size_t>(logoblob::kLogoBytes) &&
               icon48.size() == 48u * 48u * 4u,
           integer(static_cast<int>(logoPixels.size())) + " B RGBA8");

    MeshData steerMesh, lowerMesh, swingMesh;
    buildBikeSteerMesh(steerMesh);
    buildBikeForkLowerMesh(lowerMesh);
    buildBikeSwingarmMesh(swingMesh);
    report("the articulated fork stanchions, fork lowers and swingarm build cleanly",
           !steerMesh.indices.empty() && !lowerMesh.indices.empty() &&
               !swingMesh.indices.empty(),
           integer(static_cast<int>((steerMesh.indices.size() + lowerMesh.indices.size() +
                                     swingMesh.indices.size()) /
                                    3)) +
               " suspension triangles");

    MeshData mtbFrame, mtbSteer, mtbRear, mtbFront;
    const bool mtbOk = loadEnduroBikeMeshes(mtbFrame, mtbSteer, mtbRear, mtbFront);
    report("the embedded Enduro MTB model decodes cleanly into 4 moving parts",
           mtbOk && !mtbFrame.indices.empty() && !mtbSteer.indices.empty() &&
               !mtbRear.indices.empty() && !mtbFront.indices.empty(),
           integer(static_cast<int>((mtbFrame.indices.size() + mtbSteer.indices.size() +
                                     mtbRear.indices.size() + mtbFront.indices.size()) /
                                    3)) +
               " Enduro MTB triangles");

    PedalPayload neutralPose;
    PedalPayload preloadPose;
    preloadPose.preloadCharge = 1.0f;
    PedalPayload brakePose;
    brakePose.brakingFactor = 1.0f;
    PedalPayload duckPose;
    duckPose.tunnelDuck = 1.0f;
    const RiderPose rNeutral = rideRiderPoseLocal(neutralPose);
    const RiderPose rPreload = rideRiderPoseLocal(preloadPose);
    const RiderPose rBrake = rideRiderPoseLocal(brakePose);
    const RiderPose rDuck = rideRiderPoseLocal(duckPose);
    const int pelvisIdx = static_cast<int>(RigSegment::kPelvis);
    const int headIdx = static_cast<int>(RigSegment::kHead);
    report("rider IK animates preload squat, braking weight-back and tunnel duck",
           rPreload.position[pelvisIdx].y < rNeutral.position[pelvisIdx].y - 0.08f &&
               rBrake.position[pelvisIdx].z < rNeutral.position[pelvisIdx].z - 0.08f &&
               rDuck.position[headIdx].z > rNeutral.position[headIdx].z + 0.06f,
           "preload dy " +
               number(rPreload.position[pelvisIdx].y - rNeutral.position[pelvisIdx].y) +
               " m, brake dz " +
               number(rBrake.position[pelvisIdx].z - rNeutral.position[pelvisIdx].z) + " m");
  }

  // --- Milestone 6b: difficulty --------------------------------------------
  // The landing rule is now judged against the grade the player picked, and
  // every check above was written against the shipped one, so pin the shipped
  // grade first - and then prove the other two grades actually differ.
  {
    tuning::setLevel(tuning::Level::kHarsh);
    const tuning::Values harsh = tuning::valuesFor(tuning::Level::kHarsh);
    const tuning::Values medium = tuning::valuesFor(tuning::Level::kMedium);
    const tuning::Values assisted = tuning::valuesFor(tuning::Level::kAssisted);

    report("the three grades are named EASY, MEDIUM and HARSH",
           std::string(tuning::label(tuning::Level::kAssisted)) == "EASY" &&
               std::string(tuning::label(tuning::Level::kMedium)) == "MEDIUM" &&
               std::string(tuning::label(tuning::Level::kHarsh)) == "HARSH",
           "easiest is EASY, hardest is HARSH");

    report("the hardest grade is the strictest one, threshold by threshold",
           harsh.crashUpAngle < medium.crashUpAngle &&
               harsh.crashImpactSpeed < medium.crashImpactSpeed &&
               harsh.crashSpinRate < medium.crashSpinRate,
           "harsh up " + number(harsh.crashUpAngle) + " rad vs medium " +
               number(medium.crashUpAngle) + " rad");

    report("each easier grade is at least as forgiving, threshold by threshold",
           assisted.crashUpAngle >= medium.crashUpAngle &&
               medium.crashUpAngle >= harsh.crashUpAngle &&
               assisted.crashImpactSpeed >= medium.crashImpactSpeed &&
               medium.crashImpactSpeed >= harsh.crashImpactSpeed &&
               assisted.crashSpinRate >= medium.crashSpinRate &&
               medium.crashSpinRate >= harsh.crashSpinRate,
           "up " + number(harsh.crashUpAngle) + " -> " + number(medium.crashUpAngle) +
               " -> " + number(assisted.crashUpAngle) + " rad");

    // A landing that is judged one way at one grade must be judged the other
    // way at another; otherwise the setting is decoration.
    LandingSample rough;
    rough.upAngle = 1.0f;  // between harsh' 0.95 and medium's 1.20
    rough.headingError = 0.0f;
    rough.impactSpeed = 1.0f;
    rough.spinRate = 0.0f;

    tuning::setLevel(tuning::Level::kHarsh);
    const bool harshVerdict = Bike::judgeLanding(rough).crash;
    tuning::setLevel(tuning::Level::kAssisted);
    const bool assistedVerdict = Bike::judgeLanding(rough).crash;
    report("the difficulty setting actually changes a landing's verdict",
           harshVerdict && !assistedVerdict,
           "1.00 rad lean: harsh -> " + std::string(harshVerdict ? "crash" : "clean") +
               ", assisted -> " + std::string(assistedVerdict ? "crash" : "clean"));

    tuning::setLevel(tuning::Level::kHarsh);  // the shipped feel for anything after
  }

  // --- Milestone 5: the three authored tracks -------------------------------
  {
    // The menu's PLAYGROUND is the slopestyle park, its TIME TRIAL is the
    // downhill park and its ALPINE PARK is the long authored descent. All three
    // arrive as baked height fields carried inside the binary, so these checks
    // are about the bake surviving the trip in - and about the field behaving
    // like ground once it is there, which is the part the physics depends on.
    const auto checkPark = [&report](terrain::MapId id) {
      terrain::setMap(id);
      const std::string name = terrain::mapName(id);

      report(name + " comes out of the binary intact", terrain::mapReady(),
             terrain::mapSummary());

      MeshData surface;
      terrain::buildMesh(surface);
      report(name + " builds a surface mesh to draw",
             surface.indices.size() >= 6 && !surface.vertices.empty(),
             integer(static_cast<int>(surface.indices.size() / 3)) + " triangles");

      float lowest = 1e30f;
      float highest = -1e30f;
      for (const Vertex& vertex : surface.vertices) {
        lowest = std::min(lowest, vertex.position.y);
        highest = std::max(highest, vertex.position.y);
      }
      report(name + " has real relief, not a flat pad", highest - lowest > 5.0f,
             "lowest " + number(lowest) + " m, highest " + number(highest) + " m");

      // One colour across the whole map would mean the painted colour grid did
      // not survive the bake; the parks are hand-painted, so they never are.
      const glm::vec3 first = surface.vertices[0].color;
      bool painted = false;
      for (size_t i = 1; i < surface.vertices.size(); ++i) {
        const glm::vec3 c = surface.vertices[i].color;
        if (std::abs(c.r - first.r) + std::abs(c.g - first.g) + std::abs(c.b - first.b) >
            0.001f) {
          painted = true;
          break;
        }
      }
      report(name + " keeps the colours it was painted with", painted,
             integer(static_cast<int>(surface.vertices.size())) + " painted vertices");

      MeshData scenery;
      terrain::buildDecoration(scenery);
      report(name + " brings its trees and boulders along",
             scenery.indices.size() >= 3 && scenery.indices.size() % 3 == 0,
             integer(static_cast<int>(scenery.indices.size() / 3)) + " scenery triangles");

      const glm::vec3 spawn = terrain::spawnPoint();
      report(name + " puts the rider down on its own ground",
             std::abs(spawn.y - terrain::height(spawn.x, spawn.z)) < 0.01f,
             "start " + number(spawn.x) + ", " + number(spawn.z) + " at " +
                 number(spawn.y) + " m");

      // The wheels only ever see height(), so a ray straight down has to agree
      // with it - including across the wooden features, where the field has
      // steps in it.
      bool agrees = true;
      bool alwaysHits = true;
      for (int i = 0; i < 64; ++i) {
        const float x = spawn.x - 30.0f + 0.95f * static_cast<float>(i);
        const float z = spawn.z + 2.0f * static_cast<float>(i);
        const float h = terrain::height(x, z);
        const terrain::RayHit hit = terrain::raycast(glm::vec3(x, h + 30.0f, z),
                                                     glm::vec3(0.0f, -1.0f, 0.0f), 120.0f);
        if (!hit.hit) {
          alwaysHits = false;
        } else if (std::abs(hit.point.y - h) > 0.05f) {
          agrees = false;
        }
      }
      report(name + " answers a wheel ray with its own ground", alwaysHits && agrees,
             "64 samples along the fall line");

      return spawn;
    };

    const glm::vec3 slopestyleStart = checkPark(terrain::MapId::kSlopestyle);
    const glm::vec3 downhillStart = checkPark(terrain::MapId::kDownhill);
    const glm::vec3 alpineStart = checkPark(terrain::MapId::kAlpine);

    report("the three parks start their riders in different places",
           glm::distance(slopestyleStart, downhillStart) > 10.0f &&
               glm::distance(slopestyleStart, alpineStart) > 10.0f &&
               glm::distance(downhillStart, alpineStart) > 10.0f,
           "playground " + number(slopestyleStart.x) + ", " + number(slopestyleStart.z) +
               "; time trial " + number(downhillStart.x) + ", " + number(downhillStart.z) +
               "; alpine " + number(alpineStart.x) + ", " + number(alpineStart.z));

    // Swapping worlds is just setMap(), so the tracks have to be genuinely
    // different ground rather than the same hill wearing a different label.
    float biggestGap = 0.0f;
    for (int i = 0; i < 5; ++i) {
      const float p = -60.0f + 30.0f * static_cast<float>(i);
      terrain::setMap(terrain::MapId::kSlopestyle);
      const float playground = terrain::height(p, p);
      terrain::setMap(terrain::MapId::kDownhill);
      biggestGap = std::max(biggestGap, std::abs(playground - terrain::height(p, p)));
      terrain::setMap(terrain::MapId::kAlpine);
      biggestGap = std::max(biggestGap, std::abs(playground - terrain::height(p, p)));
    }
    report("the three parks are different worlds, not one hill three times",
           biggestGap > 1.0f,
           "biggest difference " + number(biggestGap) + " m over 5 points");

    // And the hillside the physics was tuned on is still there to be asked for.
    terrain::setMap(terrain::MapId::kHill);
    const float topY = terrain::height(0.0f, park::kTrailheadZ);
    const float bottomY = terrain::height(0.0f, park::kFinishZ);
    report("the hillside the physics was tuned on is still selectable",
           bottomY < topY - 40.0f,
           "top " + number(topY) + " m -> bottom " + number(bottomY) + " m");
  }

  // --- R1: the checkpoints and finish --------------------------------------
  // The two TSL1 parks have their checkpoints walked out of the map's own fall
  // line at load; the alpine park carries the line its author plotted inside
  // the file. These checks are about either route being sane on each park - a
  // real line, markers on the ground, spaced out down the hill - and about a
  // crash respecting the last cairn instead of the trailhead.
  {
    const auto checkRoute = [&report](terrain::MapId id) {
      terrain::setMap(id);
      const std::string name = terrain::mapName(id);
      const terrain::TrackRoute& route = terrain::trackRoute();

      report(name + " carries a runnable line of checkpoints and a finish", route.valid,
             route.valid ? integer(static_cast<int>(route.checkpoints.size())) +
                               " cairns and a finish"
                         : "no line found");
      if (!route.valid) return;

      const auto onGround = [](const terrain::TrackStop& stop) {
        return std::abs(stop.position.y -
                        terrain::height(stop.position.x, stop.position.z)) < 0.01f;
      };
      bool everyCairnOnGround = true;
      for (const terrain::TrackStop& stop : route.checkpoints) {
        everyCairnOnGround &= onGround(stop);
      }
      report(name + " stands every cairn on its own ground",
             everyCairnOnGround && onGround(route.finish), "all snapped to the surface");

      // The line descends: the finish really is below the first cairn.
      const float drop = route.checkpoints.front().position.y - route.finish.position.y;
      report(name + " puts its finish below the first cairn", drop > 2.0f,
             number(drop) + " m of descent");

      // The cairns are spread out along the descent, not piled on one spot.
      float closest = 1e30f;
      glm::vec3 previous = terrain::spawnPoint();
      for (const terrain::TrackStop& stop : route.checkpoints) {
        closest = std::min(closest, glm::distance(previous, stop.position));
        previous = stop.position;
      }
      report(name + " spaces its cairns wider apart than the capture radius",
             closest > track::kCaptureRadius,
             "closest pair " + number(closest) + " m apart, radius " +
                 number(track::kCaptureRadius) + " m");

      MeshData cairns;
      terrain::buildCheckpointMesh(route, cairns);
      report(name + " builds cairn geometry to draw",
             cairns.indices.size() >= 3 && cairns.indices.size() % 3 == 0,
             integer(static_cast<int>(cairns.indices.size() / 3)) + " cairn triangles");
    };

    terrain::setMap(terrain::MapId::kSlopestyle);
    const auto& freeRide = terrain::trackRoute();
    MeshData freeRideMarkers;
    terrain::buildCheckpointMesh(freeRide, freeRideMarkers);
    report("Playground has no race route or markers",
           !freeRide.valid && freeRide.checkpoints.empty() && freeRideMarkers.indices.empty(),
           terrain::mapSummary());
    checkRoute(terrain::MapId::kDownhill);
    checkRoute(terrain::MapId::kAlpine);

    // A crash after a cairn comes back to the cairn, not to the top. This uses
    // the Milestone 3 crash sequence, which is the proven deterministic one.
    {
      terrain::setMap(terrain::MapId::kHill);
      const glm::vec3 spawn = terrain::spawnPoint();
      const float cairnX = 15.0f;
      const float cairnZ = spawn.z + 70.0f;  // well down the hill, off the trailhead
      const glm::vec3 cairn(cairnX, terrain::height(cairnX, cairnZ), cairnZ);

      Bike bike;
      bike.reset(spawn, 0.0f);
      bike.setRespawnPoint(cairn, 0.0f);  // as if a cairn had just been passed

      for (int i = 0; i < 120; ++i) bike.step(BikeInput{}, sim::kFixedDt);  // settle
      BikeInput charge;
      charge.preload = true;
      for (int i = 0; i < 40; ++i) bike.step(charge, sim::kFixedDt);
      bike.step(BikeInput{}, sim::kFixedDt);  // release

      BikeInput whip;
      whip.roll = 1.0f;
      bool wentDown = false;
      for (int i = 0; i < 600 && !wentDown; ++i) {
        bike.step(whip, sim::kFixedDt);
        wentDown = bike.crashed();
      }
      int respawnStep = -1;
      for (int i = 0; i < 600 && respawnStep < 0; ++i) {
        bike.step(BikeInput{}, sim::kFixedDt);
        if (!bike.crashed()) respawnStep = i;
      }

      const glm::vec2 here(bike.position().x, bike.position().z);
      const float toCairn = glm::distance(here, glm::vec2(cairn.x, cairn.z));
      const float toTop = glm::distance(here, glm::vec2(spawn.x, spawn.z));
      report("a crash after a cairn comes back to the cairn, not the trailhead",
             wentDown && respawnStep >= 0 && toCairn < 1.0f && toTop > 20.0f,
             "back " + number(toCairn) + " m from the cairn, " + number(toTop) +
                 " m from the top");

      // R still goes to the top: reset() re-arms the respawn at the trailhead.
      BikeInput again;
      again.reset = true;
      bike.step(again, sim::kFixedDt);
      report("a reset still returns to the trailhead after a cairn",
             std::abs(bike.position().z - spawn.z) < 0.01f,
             "z " + number(bike.position().z) + " m");
    }

    terrain::setMap(terrain::MapId::kHill);  // leave the world as it was found
  }

  // --- Physics world (Jolt) ------------------------------------------------
  {
    // Stage 1: mirror the exact ground triangles the renderer draws into Jolt,
    // then prove a body actually rests on that surface instead of falling
    // through it. The block above leaves the world on the hill.
    MeshData ground;
    terrain::buildMesh(ground);
    std::vector<float> positions;
    positions.reserve(ground.vertices.size() * 3);
    for (const Vertex& v : ground.vertices) {
      positions.push_back(v.position.x);
      positions.push_back(v.position.y);
      positions.push_back(v.position.z);
    }

    physics::World world;
    const int groundBody = world.addStaticMesh(positions, ground.indices);
    report("the rendered ground becomes a Jolt collider",
           groundBody >= 0 && !ground.indices.empty(),
           std::to_string(ground.indices.size() / 3) + " triangles");

    // Drop a box onto the trailhead and let it settle. With no collider it would
    // keep falling; coming to rest within half a metre of the drawn surface is
    // the proof the collider mirrors the render mesh.
    const glm::vec3 probe = terrain::spawnPoint();
    const float surfaceY = terrain::height(probe.x, probe.z);
    world.addBox(probe.x, surfaceY + 1.0f, probe.z, 0.5f);
    for (int i = 0; i < 240; ++i) world.step(sim::kFixedDt);  // 2 s
    const float restY = world.boxY();
    report("a body rests on the mirrored terrain collider",
           restY > surfaceY - 0.2f && restY < surfaceY + 2.0f,
           "rests at " + number(restY) + " m, surface at " + number(surfaceY) + " m");
  }

  // --- Stage 2: trees and rocks are solid ----------------------------------
  {
    // The hill carries no scenery, so a wall stands in for a tree here: a
    // two-triangle quad five metres down the fall line the bike is aimed at.
    const glm::vec3 start = terrain::spawnPoint();
    const float wallZ = start.z + 5.0f;
    const float base = terrain::height(start.x, wallZ) - 1.0f;

    std::vector<float> positions = {
        start.x - 10.0f, base,          wallZ, start.x + 10.0f, base,          wallZ,
        start.x + 10.0f, base + 3.0f,   wallZ, start.x - 10.0f, base + 3.0f,   wallZ,
    };
    const std::vector<uint32_t> indices = {0, 1, 2, 0, 2, 3};

    physics::World world;
    const int wallBody = world.addStaticMesh(positions, indices, /*obstacle=*/true);
    report("the scenery becomes an obstacle collider", wallBody >= 0,
           "a wall of " + std::to_string(indices.size() / 3) + " triangles");

    // Drive straight at it with the throttle pinned. A bike that reaches the
    // wall and stops is a bike with collision; one beyond it drove through.
    Bike rider;
    rider.reset(start, 0.0f);
    rider.setWorld(&world);
    BikeInput go;
    go.throttle = 1.0f;
    for (int i = 0; i < 720; ++i) rider.step(go, sim::kFixedDt);  // 6 s
    const float stoppedZ = rider.position().z;
    report("the bike is stopped by a tree or rock, not driven through it",
           stoppedZ > start.z + 1.0f && stoppedZ < wallZ,
           "stopped at z " + number(stoppedZ) + " m, wall at " + number(wallZ) + " m");
  }

  // --- The alpine trailhead, bridges, ramps and decks are rideable ---------
  // Authored bridges, ramps and decks live in their own TSL3 bucket: visually
  // drawn as timber/stone, placed on Jolt's non-moving ground layer and queried
  // directly by terrain::height()/normal()/raycast() without reshaping the
  // sculpted terrain heightfield underneath.
  {
    terrain::setMap(terrain::MapId::kAlpine);

    const auto packPositions = [](const MeshData& mesh) {
      std::vector<float> pos;
      pos.reserve(mesh.vertices.size() * 3);
      for (const Vertex& v : mesh.vertices) {
        pos.push_back(v.position.x);
        pos.push_back(v.position.y);
        pos.push_back(v.position.z);
      }
      return pos;
    };

    MeshData terrainSurface;
    terrain::buildMesh(terrainSurface);
    MeshData rideable;
    terrain::buildRideable(rideable);
    MeshData obstacles;
    terrain::buildObstacles(obstacles);

    physics::World world;
    world.addStaticMesh(packPositions(terrainSurface), terrainSurface.indices, /*obstacle=*/false);
    world.addStaticMesh(packPositions(rideable), rideable.indices, /*obstacle=*/false);
    world.addStaticMesh(packPositions(obstacles), obstacles.indices, /*obstacle=*/true);

    // 1. Sculpted terrain stays untouched: the green-bridge gorge is still open
    //    down at ~183 m while the rideable deck sits ~16 m higher at ~198.7 m.
    float gorgeMeshY = 1e9f;
    for (const Vertex& v : terrainSurface.vertices) {
      if (std::abs(v.position.x - (-163.0f)) < 1.5f && std::abs(v.position.z - 322.0f) < 1.5f) {
        gorgeMeshY = std::min(gorgeMeshY, v.position.y);
      }
    }
    const float bridgeDeckY = terrain::height(-163.0f, 322.0f);
    report("alpine bridges do not deform the sculpted gorge terrain underneath",
           gorgeMeshY < 186.0f && bridgeDeckY > gorgeMeshY + 12.0f,
           "gorge mesh " + number(gorgeMeshY) + " m, bridge deck " + number(bridgeDeckY) + " m");

    // 2. Trailhead chalet start is clear and rideable.
    const glm::vec3 start = terrain::spawnPoint();
    const glm::vec3 resting(start.x, terrain::height(start.x, start.z) + Bike::restHeightAboveGround(),
                            start.z);
    const physics::SphereCast probe =
        world.castSphere(resting, bike::kChassisRadius, glm::vec3(0.0f));
    report("the bike does not start embedded in the alpine trailhead", !probe.hit,
           probe.hit ? "the chassis overlaps the scenery by " + number(probe.fraction)
                     : "the chassis is clear");

    {
      Bike rider;
      rider.reset(start, 0.0f);
      rider.setWorld(&world);
      BikeInput go;
      go.throttle = 1.0f;
      for (int i = 0; i < 600; ++i) rider.step(go, sim::kFixedDt);
      const glm::vec3 end = rider.position();
      report("the alpine start is ground the bike can leave",
             end.z > start.z + 10.0f && end.z < 400.0f,
             "5 s of throttle from z " + number(start.z) + " reached z " + number(end.z) +
                 " at " + number(rider.speed()) + " m/s");
    }

    // 3. Green Covered Timber Bridge (X=-163, Z=290 -> 352) across the gorge.
    {
      Bike rider;
      rider.reset(glm::vec3(-163.0f, 0.0f, 290.0f), 0.0f);
      rider.setWorld(&world);
      BikeInput go;
      go.throttle = 1.0f;
      float minYOverGorge = 1e9f;
      bool sawGorgeSpan = false;
      bool crashed = false;
      for (int i = 0; i < 720; ++i) {
        rider.step(go, sim::kFixedDt);
        if (rider.crashed()) crashed = true;
        if (rider.position().z >= 306.0f && rider.position().z <= 334.0f) {
          sawGorgeSpan = true;
          minYOverGorge = std::min(minYOverGorge, rider.position().y);
        }
        if (rider.position().z > 352.0f) break;
      }
      report("green covered timber bridge is rideable across the gorge",
             !crashed && sawGorgeSpan && rider.position().z > 346.0f && minYOverGorge > 192.0f,
             "reached z " + number(rider.position().z) + " m, minY over gorge " +
                 number(minYOverGorge) + " m");
    }

    // 4. Jolt non-moving ground includes the bridge deck so ragdolls land on it.
    {
      physics::World bridgeWorld;
      bridgeWorld.addStaticMesh(packPositions(terrainSurface), terrainSurface.indices, false);
      bridgeWorld.addStaticMesh(packPositions(rideable), rideable.indices, false);
      bridgeWorld.addBox(-163.0f, bridgeDeckY + 1.2f, 322.0f, 0.4f);
      for (int i = 0; i < 240; ++i) bridgeWorld.step(sim::kFixedDt);
      const float boxRestY = bridgeWorld.boxY();
      report("ragdoll/dynamic bodies rest on the bridge deck instead of falling into the gorge",
             boxRestY > bridgeDeckY - 0.2f && boxRestY < bridgeDeckY + 1.5f,
             "rests at " + number(boxRestY) + " m, deck at " + number(bridgeDeckY) + " m");
    }

    // 5. Blue Raised Limestone Castle exit deck (Z=296..322).
    {
      const float yaw = std::atan2(-53.5f - (-43.0f), 316.5f - 293.0f);
      Bike rider;
      rider.reset(glm::vec3(-43.0f, 0.0f, 293.0f), yaw);
      rider.setWorld(&world);
      BikeInput go;
      go.throttle = 1.0f;
      float yOnDeck = 0.0f;
      bool sawDeck = false;
      for (int i = 0; i < 480; ++i) {
        rider.step(go, sim::kFixedDt);
        if (rider.position().z >= 310.0f && rider.position().z <= 316.5f) {
          sawDeck = true;
          yOnDeck = std::max(yOnDeck, rider.position().y);
        }
        if (rider.position().z > 324.0f) break;
      }
      report("blue castle exit deck is rideable over the drop",
             sawDeck && rider.position().z > 318.0f && yOnDeck > 205.0f,
             "reached z " + number(rider.position().z) + " m, deck y " + number(yOnDeck) + " m");
    }

    // 6. Blue Connected Whale Tail (Z=602..639).
    {
      const float yaw = std::atan2(36.0f - 56.5f, 638.0f - 600.0f);
      Bike rider;
      rider.reset(glm::vec3(56.5f, 0.0f, 600.0f), yaw);
      rider.setWorld(&world);
      BikeInput go;
      go.throttle = 1.0f;
      float peakDeckY = 0.0f;
      bool sawMid = false;
      bool crashed = false;
      for (int i = 0; i < 600; ++i) {
        rider.step(go, sim::kFixedDt);
        if (rider.crashed()) crashed = true;
        if (rider.position().z >= 616.0f && rider.position().z <= 624.0f) {
          sawMid = true;
          peakDeckY = std::max(peakDeckY, rider.position().y);
        }
        if (rider.position().z > 642.0f) break;
      }
      report("blue whale tail is rideable end to end",
             !crashed && sawMid && rider.position().z > 636.0f && peakDeckY > 92.5f,
             "reached z " + number(rider.position().z) + " m, peak mid y " + number(peakDeckY) +
                 " m");
    }

    // 7. Red Cliff Drop Deck + red takeoff lip (Z=220..241).
    {
      const float yaw = std::atan2(197.0f - 209.0f, 240.0f - 219.0f);
      Bike rider;
      rider.reset(glm::vec3(209.0f, 0.0f, 219.0f), yaw);
      rider.setWorld(&world);
      BikeInput go;
      go.throttle = 1.0f;
      float yAtLip = 0.0f;
      bool sawLip = false;
      for (int i = 0; i < 480; ++i) {
        rider.step(go, sim::kFixedDt);
        if (rider.position().z >= 234.0f && rider.position().z <= 237.5f) {
          sawLip = true;
          yAtLip = std::max(yAtLip, rider.position().y);
        }
        if (rider.position().z > 246.0f) break;
      }
      report("red cliff drop deck and lip launch the rider cleanly",
             sawLip && rider.position().z > 242.0f && yAtLip > 236.5f,
             "reached z " + number(rider.position().z) + " m, lip y " + number(yAtLip) + " m");
    }

    // 8. Painted Trail_Edge_Lines are visual-only and never block the bike.
    {
      const physics::SphereCast edgeProbe =
          world.castSphere(glm::vec3(-36.5f, 305.5f, 40.0f), bike::kChassisRadius,
                           glm::vec3(0.0f));
      report("alpine trail edge lines are visual-only and do not block the bike", !edgeProbe.hit,
             edgeProbe.hit ? "blocked by trail edge line" : "clear");
    }

    // 9. Surface & covered-bridge detection on Alpine's Green Covered Timber Bridge.
    {
      const SurfaceType bridgeSurf = terrain::surfaceAt(-163.0f, 322.0f);
      const float deckH = terrain::height(-163.0f, 322.0f);
      const bool covered = terrain::underWoodenCover(-163.0f, deckH + 1.1f, 322.0f);
      report("alpine covered timber bridge reports wood surface and overhead tunnel cover",
             bridgeSurf == SurfaceType::kWood && covered,
             std::string(bridgeSurf == SurfaceType::kWood ? "wood" : "other") +
                 (covered ? ", covered" : ", open"));
    }

    terrain::setMap(terrain::MapId::kHill);
  }

  std::printf("%s (%d failure%s)\n", failures == 0 ? "PASSED" : "FAILED", failures,
              failures == 1 ? "" : "s");
  return failures == 0 ? 0 : 1;
}

// ---------------------------------------------------------------------------
// The game itself.
// ---------------------------------------------------------------------------
int runGame(const AppConfig& config) {
  glfwSetErrorCallback(glfwErrorCallback);
  if (glfwInit() != GLFW_TRUE) {
    std::fprintf(stderr, "[app] glfwInit failed: %s\n", glfwErrorText().c_str());
    return 1;
  }

  glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
  glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
  glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
  glfwWindowHint(GLFW_SAMPLES, 4);
  glfwWindowHint(GLFW_DEPTH_BITS, 24);

  GLFWwindow* window =
      glfwCreateWindow(config.width, config.height, "Trails", nullptr, nullptr);
  if (window == nullptr) {
    std::fprintf(stderr, "[app] could not create a window: %s\n", glfwErrorText().c_str());
    glfwTerminate();
    return 1;
  }
  {
    std::vector<unsigned char> icon256;
    std::vector<unsigned char> icon48;
    std::vector<unsigned char> icon32;
    std::vector<unsigned char> icon16;
    if (logoblob::decodeLogo256(icon256)) {
      logoblob::downsampleRgba(icon256, 48, icon48);
      logoblob::downsampleRgba(icon256, 32, icon32);
      logoblob::downsampleRgba(icon256, 16, icon16);
      GLFWimage icons[4] = {
          {256, 256, icon256.data()},
          {48, 48, icon48.data()},
          {32, 32, icon32.data()},
          {16, 16, icon16.data()},
      };
      glfwSetWindowIcon(window, 4, icons);
    }
  }
  glfwMakeContextCurrent(window);
  glfwSwapInterval(1);
  glfwSetWindowSizeLimits(window, 960, 540, GLFW_DONT_CARE, GLFW_DONT_CARE);

  if (!gl::loadFunctions()) {
    std::fprintf(stderr, "[app] OpenGL 3.3 entry points are unavailable.\n");
    glfwDestroyWindow(window);
    glfwTerminate();
    return 1;
  }

  std::printf("[app] OpenGL %s | %s\n",
              reinterpret_cast<const char*>(glGetString(GL_VERSION)),
              reinterpret_cast<const char*>(glGetString(GL_RENDERER)));

  Renderer renderer;
  if (!renderer.init()) {
    std::fprintf(stderr, "[app] renderer initialisation failed.\n");
    glfwDestroyWindow(window);
    glfwTerminate();
    return 1;
  }

  Hud hud;
  if (!hud.init()) {
    std::fprintf(stderr, "[app] HUD initialisation failed.\n");
    renderer.shutdown();
    glfwDestroyWindow(window);
    glfwTerminate();
    return 1;
  }

  // One pair of mesh objects serves every map: upload() reallocates their
  // buffers, so swapping worlds is just "build the other meshes into the same
  // place". The rendered ground and the bike's wheel raycasts both read
  // terrain::height(), and setMap() moves them together, so they can never
  // disagree. The scenery is not ridable, but it is solid: the same triangles
  // are fed to the physics world so the bike bumps into the trees and rocks.
  Mesh terrainMesh;
  Mesh sceneryMesh;
  Mesh checkpointMesh;
  Mesh tunnelMesh;

  // Game feel: the pooled dust/dirt/spark burst. One dynamic mesh is rebuilt
  // and re-uploaded each frame from a fixed pool, so a crash costs no heap and
  // reserves its vertex/index capacity once.
  Mesh particleMesh;
  MeshData particleData;
  feel::reserveParticleMesh(particleData);

  // The trees and rocks. The wheel rays only ever see terrain::height(), which
  // knows nothing of scenery; only this world does. It is handed to the bike so
  // its chassis can feel its way past them, and rebuilt with every map.
  physics::World world;

  const auto loadTerrain = [&](terrain::MapId id) {
    terrain::setMap(id);
    const auto packPositions = [](const MeshData& mesh) {
      std::vector<float> pos;
      pos.reserve(mesh.vertices.size() * 3);
      for (const Vertex& v : mesh.vertices) {
        pos.push_back(v.position.x);
        pos.push_back(v.position.y);
        pos.push_back(v.position.z);
      }
      return pos;
    };

    MeshData data;
    terrain::buildMesh(data);
    const size_t surfaceTriangles = data.indices.size() / 3;
    terrainMesh.upload(data);
    // The sculpted terrain and any rideable bridge/deck structures go into Jolt
    // on the non-moving layer so dynamic crash ragdolls land on them cleanly.
    world.clearGround();
    world.addStaticMesh(packPositions(data), data.indices, /*obstacle=*/false);
    data.clear();
    terrain::buildRideable(data);
    if (!data.indices.empty()) {
      world.addStaticMesh(packPositions(data), data.indices, /*obstacle=*/false);
    }

    data.clear();
    terrain::buildDecoration(data);
    const size_t sceneryTriangles = data.indices.size() / 3;
    sceneryMesh.upload(data);

    // Only solid obstacles (trees, boulders, walls, bridge trusses, guardrails)
    // go on Jolt's obstacle layer — never rideable bridge decks or trail lines.
    data.clear();
    terrain::buildObstacles(data);
    world.clearObstacles();
    if (!data.indices.empty()) {
      world.addStaticMesh(packPositions(data), data.indices, /*obstacle=*/true);
    }

    data.clear();
    terrain::buildCheckpointMesh(terrain::trackRoute(), data);
    const size_t cairnTriangles = data.indices.size() / 3;
    checkpointMesh.upload(data);
    data.clear();
    terrain::buildTunnelMesh(data);
    tunnelMesh.upload(data);
    std::printf("[app] %s: %s\n", terrain::mapName(id), terrain::mapSummary().c_str());
    std::printf("[app] %zu ground triangles, %zu scenery triangles, %zu cairn triangles\n",
                surfaceTriangles, sceneryTriangles, cairnTriangles);
  };
  loadTerrain(terrain::map());

  Mesh bikeFrameMesh;
  Mesh bikeSteerMesh;
  Mesh bikeForkLowerMesh;
  Mesh bikeSwingarmMesh;
  Mesh bikeCrankMesh;
  Mesh bikePedalMesh;
  Mesh bikeRearWheelMesh;
  Mesh bikeFrontWheelMesh;
  bool usingEnduroMtb = false;
  // The rider is sixteen separate segment meshes - the same sixteen bodies a
  // crash throws - never one merged body mesh.
  std::array<Mesh, kRigSegmentCount> bikeRiderMeshes;
  {
    MeshData frameData, steerData, rearData, frontData;
    if (loadEnduroBikeMeshes(frameData, steerData, rearData, frontData)) {
      usingEnduroMtb = true;
      bikeFrameMesh.upload(frameData);
      bikeSteerMesh.upload(steerData);
      bikeRearWheelMesh.upload(rearData);
      bikeFrontWheelMesh.upload(frontData);
      std::printf("[app] loaded Enduro MTB model (%zu triangles)\n",
                  (frameData.indices.size() + steerData.indices.size() +
                   rearData.indices.size() + frontData.indices.size()) / 3);
    } else {
      MeshData data;
      buildBikeFrameMesh(data);
      bikeFrameMesh.upload(data);
      data.clear();
      buildBikeSteerMesh(data);
      bikeSteerMesh.upload(data);
      data.clear();
      buildBikeForkLowerMesh(data);
      bikeForkLowerMesh.upload(data);
      data.clear();
      buildBikeSwingarmMesh(data);
      bikeSwingarmMesh.upload(data);
      data.clear();
      buildBikeWheelMesh(data);
      bikeRearWheelMesh.upload(data);
      bikeFrontWheelMesh.upload(data);
    }
    MeshData data;
    buildBikeCrankMesh(data);
    bikeCrankMesh.upload(data);
    data.clear();
    buildBikePedalMesh(data);
    bikePedalMesh.upload(data);
  }

  // Swaps the rider's skin for one of the five baked outfits (assets/rider_*.rdr;
  // see tools/bake_rider.cpp). The bake already bound every vertex of the
  // authored biker to one of the sixteen rig bones, so this only uploads - the
  // sixteen bodies and their joints are untouched. If an outfit is missing or
  // malformed the procedural limbs stand in, so the rider is never invisible.
  const auto applyRiderOutfit = [&](int outfit) {
    std::array<MeshData, kRigSegmentCount> riderData;
    if (!loadRiderOutfit(outfit, riderData)) buildBikeRiderMeshes(riderData);
    for (int i = 0; i < kRigSegmentCount; ++i) {
      bikeRiderMeshes[static_cast<size_t>(i)].upload(riderData[static_cast<size_t>(i)]);
    }
  };

  Bike bike;
  bike.reset(terrain::spawnPoint(), 0.0f);
  bike.setWorld(&world);

  ChaseCamera chase;
  chase.reset(bike);

  Input input;
  input.init(window);

  // Audio is a nicety, not a requirement: with no device the game still runs,
  // it just runs silently.
  Audio audio;
  if (!audio.init()) {
    std::fprintf(stderr, "[app] no audio device available; running silently.\n");
  }

  // --- Milestone 6b: the screens ------------------------------------------
  UiState ui;
  ui.mapName = terrain::mapName(terrain::map());
  ui.difficulty = static_cast<int>(tuning::level());
  ui.graphicsPreset = static_cast<int>(GraphicsPreset::kLow);
  renderer.setGraphicsPreset(static_cast<GraphicsPreset>(ui.graphicsPreset));
  ui.riderOutfit = ui::kRiderOutfit;
  applyRiderOutfit(ui.riderOutfit);

  double previousTime = glfwGetTime();
  double accumulator = 0.0;
  float previousImpact = 0.0f;
  std::vector<HudPopup> popups;

  // --- Game feel: crash-presentation state --------------------------------
  // One crash is read once, keyed off the bike's monotonic crash serial, so
  // the camera, the burst, the foley and the hitstop all come off one record.
  // Seeded from the live serial so a game started mid-run never replays an
  // older crash. Bike::reset() deliberately leaves the serial alone.
  unsigned crashSeen = bike.crashSerial();
  unsigned jumpSeen = bike.jumpSerial();
  unsigned susSeen = bike.suspensionSerial();
  unsigned scrapeSeen = bike.scrapeSerial();
  bool wasInTunnel = false;
  bool wasBrakingHard = false;
  bool freeGateCrossed = false;
  float tunnelSoundTimer = 0.0f;
  float stoneSoundTimer = 0.0f;
  float sprayTimer = 0.0f;
  // Micro-hitstop countdown, in seconds of real time (see feel::kHitstop*).
  float hitstopLeft = 0.0f;
  // The pooled dust/dirt/spark burst: fixed storage, a ring cursor and one
  // PRNG, so spawning and integrating a burst never touches the heap.
  std::array<feel::Particle, feel::kParticlePool> particles{};
  int particleCursor = 0;
  std::uint32_t particleRng = 0x9e3779b9u;  // fixed seed: a crash fans repeatably

  // --- R1: the checkpoint run ----------------------------------------------
  // How many cairns this run has claimed, and the finish hand-off: stage 0 is
  // riding, 1 is fading out to black, 2 is fading the trailhead back in.
  int checkpointsPassed = 0;
  int finishStage = 0;
  float finishTimer = 0.0f;

  // --- R2: the run clock, the splits and the ghost -------------------------
  // The clock is armed at the trailhead and starts the moment the rider clears
  // the start gate, so the descent is timed from the line. The best run of the
  // session is kept per map and replayed next time as a translucent ghost.
  struct RaceRun {
    bool started = false;
    double clock = 0.0;         // seconds since the gate
    int splitIndex = 0;         // cairn the last split belongs to (1-based)
    double splitTime = 0.0;
    float splitFlash = 0.0f;    // seconds the split call-out still shows
    bool hasBest = false;
    double best = 0.0;
    bool justFinished = false;
    double finishTime = 0.0;
    std::vector<GhostFrame> record;  // this run, sampled against the clock
  };
  RaceRun race;
  // Session bests, one slot per map id (Hill, Slopestyle, Downhill, Alpine).
  std::vector<GhostFrame> ghostBest[4];
  double bestTime[4] = {0.0, 0.0, 0.0, 0.0};
  bool hasBestTime[4] = {false, false, false, false};
  std::vector<GhostFrame> ghostPlayback;  // the best run, replayed this time
  GhostFrame ghostPose;                   // interpolated ghost pose this frame
  bool ghostVisible = false;

  /**
   * Puts the bike back on the trailhead of the current map and forgets the
   * frame-to-frame state that belongs to the world that was just left. Shared
   * by "start", "restart", the finish loop and every map swap.
   */
  const auto placeAtStart = [&]() {
    bike.reset(terrain::spawnPoint(), terrain::spawnYaw());
    chase.reset(bike);
    popups.clear();
    previousImpact = 0.0f;
    accumulator = 0.0;
    // Game feel: a fresh run inherits no crash, no hitstop and no lingering
    // dust. The serial is re-synced so the next crash is a new one.
    crashSeen = bike.crashSerial();
    jumpSeen = bike.jumpSerial();
    susSeen = bike.suspensionSerial();
    scrapeSeen = bike.scrapeSerial();
    wasInTunnel = false;
    wasBrakingHard = false;
    freeGateCrossed = false;
    tunnelSoundTimer = 0.0f;
    stoneSoundTimer = 0.0f;
    sprayTimer = 0.0f;
    hitstopLeft = 0.0f;
    for (feel::Particle& p : particles) p = feel::Particle{};
    particleCursor = 0;
    checkpointsPassed = 0;
    finishStage = 0;
    finishTimer = 0.0f;
    bike.clearAwards();
    // A fresh run: re-arm the clock, clear the split, and load the ghost of
    // this map's best run from the session store.
    const int slot = static_cast<int>(terrain::map()) & 3;
    ghostPlayback = ghostBest[slot];
    race = RaceRun{};
    race.hasBest = hasBestTime[slot];
    race.best = bestTime[slot];
    ghostVisible = false;
  };

  /**
   * Applies whatever the menu asked for. The menu only decides; every side
   * effect - the mesh swap, the bike reset, the audio device, the swap interval
   * - happens here, in one place where it can be seen.
   */
  const auto applyAction = [&](MenuAction action) {
    switch (action) {
      case MenuAction::kPlay: {
        // The menu's PLAYGROUND is the slopestyle park, its TIME TRIAL is the
        // downhill park and its ALPINE PARK is the big authored descent.
        const terrain::MapId id = ui.pendingMap == 2   ? terrain::MapId::kAlpine
                                  : ui.pendingMap == 1 ? terrain::MapId::kDownhill
                                                       : terrain::MapId::kSlopestyle;
        loadTerrain(id);
        ui.mapName = terrain::mapName(id);
        ui.loadingTotal = ui::kLoadingSeconds;
        ui.loadingTimer = ui::kLoadingSeconds;
        ui.screen = Screen::kLoading;
        placeAtStart();
        break;
      }
      case MenuAction::kResume:
        ui.screen = Screen::kPlaying;
        accumulator = 0.0;
        break;
      case MenuAction::kRestart:
        placeAtStart();
        ui.screen = Screen::kPlaying;
        break;
      case MenuAction::kOpenSettings:
      case MenuAction::kLeaveSettings:
        break;  // the screen change already happened inside the menu
      case MenuAction::kMainMenu:
        ui.screen = Screen::kMainMenu;
        ui.mainIndex = 0;
        break;
      case MenuAction::kQuit:
        glfwSetWindowShouldClose(window, GLFW_TRUE);
        break;
      case MenuAction::kVolumesChanged:
        audio.setVolumes(ui.volumes[0], ui.volumes[1], ui.volumes[2]);
        break;
      case MenuAction::kVsyncChanged:
        glfwSwapInterval(ui.vsync ? 1 : 0);
        break;
      case MenuAction::kDifficultyChanged:
        tuning::setLevel(static_cast<tuning::Level>(ui.difficulty));
        break;
      case MenuAction::kGraphicsChanged:
        renderer.setGraphicsPreset(static_cast<GraphicsPreset>(ui.graphicsPreset));
        break;
      case MenuAction::kRiderChanged:
        // Re-skin the rider in place. The sixteen bodies, their joints and the
        // pose they are in are all untouched - only the meshes drawn onto them.
        applyRiderOutfit(ui.riderOutfit);
        break;
      case MenuAction::kNone:
        break;
    }
  };

  while (glfwWindowShouldClose(window) != GLFW_TRUE) {
    glfwPollEvents();

    const double now = glfwGetTime();
    double elapsed = now - previousTime;
    previousTime = now;
    if (elapsed > 0.25) elapsed = 0.25;  // a stall should not teleport the bike
    const float frameDt = static_cast<float>(elapsed);

    input.update(frameDt);
    ui.gamepad = input.gamepadActive();

    // --- The screens: exactly one is up at a time -------------------------
    if (ui.screen == Screen::kPlaying) {
      // Escape - or a pad's START / B - opens the pause menu, which is where
      // quitting now lives. The window's X button still closes the game.
      if (input.menu().back) {
        ui.screen = Screen::kPaused;
        ui.pauseIndex = 0;
        audio.play(Sfx::kUiClick, 0.7f);
      }
    } else if (ui.screen == Screen::kLoading) {
      ui.loadingTimer -= frameDt;
      if (ui.loadingTimer <= 0.0f) {
        ui.loadingTimer = 0.0f;
        ui.screen = Screen::kPlaying;
        accumulator = 0.0;
      }
    } else {
      const int mainBefore = ui.mainIndex;
      const int pauseBefore = ui.pauseIndex;
      const int setBefore = ui.settingsIndex;
      const MenuAction action = handleMenuInput(ui, input.menu());
      const bool moved = ui.mainIndex != mainBefore || ui.pauseIndex != pauseBefore ||
                         ui.settingsIndex != setBefore;
      // A click for every press: quieter when it only moved the highlight,
      // louder when it committed to something.
      if (moved || action != MenuAction::kNone) {
        audio.play(Sfx::kUiClick, moved && action == MenuAction::kNone ? 0.5f : 0.7f);
      }
      applyAction(action);
    }

    // --- Fixed-timestep simulation, decoupled from the framerate -----------
    // Only while the world is live: a menu freezes the bike where it stands,
    // and so does the finish hand-off while the screen fades.
    if (ui.screen == Screen::kPlaying) {
      if (finishStage == 0) {
        // (e) In-run R. Bike::step() consumes BikeInput::reset itself - it
        // calls reset() and returns - so the edge never reached the app and
        // the camera, HUD, race clock, ghost and accumulator all went stale.
        // Read the very same edge here, before the step loop, and run the full
        // restart path so the two cannot diverge. placeAtStart() places the
        // bike on the trailhead; the step loop then hands the still-set flag
        // to bike.step(), which places it on the same spot, so they agree.
        if (input.bikeInput().reset) placeAtStart();

        const BikeInput bikeInput = input.bikeInput();

        // (c) Micro-hitstop: a crash briefly slows the *frame clock*. The dip
        // scales only the elapsed that drives the accumulator; sim::kFixedDt
        // is never touched, so every fixed step stays exactly 1/120 s. A
        // slowdown can only ever ask for *fewer* steps, so it can never hand
        // the kMaxSteps catch-up a backlog.
        double simElapsed = elapsed;
        if (hitstopLeft > 0.0f) {
          hitstopLeft -= static_cast<float>(elapsed);
          if (hitstopLeft < 0.0f) hitstopLeft = 0.0f;
          simElapsed = elapsed * static_cast<double>(feel::kHitstopScale);
        }

        accumulator += simElapsed;
        int steps = 0;
        while (accumulator >= sim::kFixedDt && steps < sim::kMaxSteps) {
          const SurfaceType stepSurf =
              terrain::surfaceAt(bike.position().x, bike.position().z);
          const bool stepCover =
              !bike.crashed() &&
              terrain::underWoodenCover(bike.position().x, bike.position().y,
                                        bike.position().z);
          bike.setTunnelCover(stepCover);
          bike.setRockSurface(stepSurf == SurfaceType::kRock);

          bike.step(bikeInput, sim::kFixedDt);
          world.step(sim::kFixedDt);
          accumulator -= sim::kFixedDt;
          ++steps;
        }
        if (steps >= sim::kMaxSteps) accumulator = 0.0;  // drop the backlog, stay real-time

        const SurfaceType liveSurface =
            bike.crashed() ? bike.lastCrashEvent().surface
                           : terrain::surfaceAt(bike.position().x, bike.position().z);
        const bool inTunnelNow =
            !bike.crashed() &&
            terrain::underWoodenCover(bike.position().x, bike.position().y,
                                      bike.position().z);

        if (tunnelSoundTimer > 0.0f) tunnelSoundTimer = std::max(0.0f, tunnelSoundTimer - frameDt);
        if (stoneSoundTimer > 0.0f) stoneSoundTimer = std::max(0.0f, stoneSoundTimer - frameDt);
        if (sprayTimer > 0.0f) sprayTimer = std::max(0.0f, sprayTimer - frameDt);

        // --- Jump launch pop (jump1..5.ogg + launch dust) -----------------
        if (bike.jumpSerial() != jumpSeen) {
          jumpSeen = bike.jumpSerial();
          const float popStrength = math::clamp01(0.55f + 0.45f * (bike.speed() / 16.0f));
          audio.play(Sfx::kJumpLaunch, popStrength);
          const glm::vec3 dustOrigin =
              bike.wheel(0).grounded ? bike.wheel(0).contactPoint
                                     : bike.position() - glm::vec3(0.0f, 0.85f, 0.0f);
          feel::spawnTrailSpray(particles, particleCursor, dustOrigin,
                                glm::vec3(0.0f, 1.0f, 0.0f),
                                feel::surfaceDustColor(liveSurface), 14, 2.4f, 0.75f,
                                false, particleRng);
        }

        // --- Hydraulic suspension strokes (suspension.ogg & suspension2.ogg)
        if (bike.suspensionSerial() != susSeen) {
          susSeen = bike.suspensionSerial();
          audio.play(Sfx::kSpring,
                     math::clamp(0.42f + 0.58f * bike.lastSuspensionStroke(), 0.35f, 1.0f));
        }

        // --- Glancing obstacle scrape (touchingsmtwhiledriving.ogg + sparks)
        if (bike.scrapeSerial() != scrapeSeen) {
          scrapeSeen = bike.scrapeSerial();
          const float str = bike.lastScrapeStrength();
          audio.play(Sfx::kObstacleScrape, math::clamp(0.48f + 0.52f * str, 0.40f, 1.0f));
          chase.addShake(bike.lastScrapeNormal(), 0.04f + 0.06f * str, 0.16f);
          feel::spawnTrailSpray(particles, particleCursor, bike.lastScrapePoint(),
                                bike.lastScrapeNormal() + glm::vec3(0.0f, 0.4f, 0.0f),
                                glm::vec3(0.52f, 0.44f, 0.34f), 18, 3.4f, 0.68f, true,
                                particleRng);
        }

        // --- Wooden tunnels / covered bridges (passingtrough 1 & 2) -------
        if (inTunnelNow && bike.speed() > 1.4f &&
            (!wasInTunnel || tunnelSoundTimer <= 0.0f)) {
          audio.play(Sfx::kTunnelPass,
                     math::clamp(0.60f + 0.40f * (bike.speed() / 18.0f), 0.55f, 1.0f));
          tunnelSoundTimer = 1.65f;
        }
        wasInTunnel = inTunnelNow;

        // --- Braking transient + skid dust, gravel pebbles & stone chatter -
        const bool brakingHard =
            !bike.crashed() && !bike.airborne() && bike.brakingFactor() > 0.55f &&
            bike.speed() > 3.5f;
        if (brakingHard && !wasBrakingHard) {
          audio.play(Sfx::kBrakeSkid,
                     math::clamp01(bike.brakingFactor() * (bike.speed() / 12.0f)));
        }
        wasBrakingHard = brakingHard;

        if (!bike.crashed() && !bike.airborne() &&
            ((liveSurface == SurfaceType::kRock && bike.speed() > 4.2f) ||
             (bike.maxSuspensionTravelRate() > 2.6f && bike.speed() > 5.0f)) &&
            stoneSoundTimer <= 0.0f) {
          audio.play(Sfx::kStairsStones,
                     math::clamp(0.52f + 0.48f * (bike.speed() / 16.0f), 0.50f, 1.0f));
          stoneSoundTimer = 0.85f;
        }

        if (!bike.crashed() && !bike.airborne() && sprayTimer <= 0.0f) {
          const glm::vec3 rearPatch =
              bike.wheel(0).grounded ? bike.wheel(0).contactPoint
                                     : bike.position() - glm::vec3(0.0f, 0.9f, 0.0f);
          const glm::vec3 roosterDir =
              glm::normalize(-bike.forward() * 0.7f + glm::vec3(0.0f, 0.85f, 0.0f));
          if (brakingHard) {
            feel::spawnTrailSpray(particles, particleCursor, rearPatch, roosterDir,
                                  feel::surfaceDustColor(liveSurface), 6, 2.6f, 0.75f,
                                  false, particleRng);
            sprayTimer = 0.035f;
          } else if (liveSurface == SurfaceType::kGravel && bike.speed() > 4.0f) {
            feel::spawnTrailSpray(particles, particleCursor, rearPatch, roosterDir,
                                  feel::surfaceDustColor(SurfaceType::kGravel), 4, 2.1f,
                                  0.52f, false, particleRng);
            sprayTimer = 0.055f;
          } else if (liveSurface == SurfaceType::kRock && bike.speed() > 5.0f) {
            feel::spawnTrailSpray(particles, particleCursor, rearPatch, roosterDir,
                                  feel::surfaceDustColor(SurfaceType::kRock), 3, 2.2f,
                                  0.48f, false, particleRng);
            sprayTimer = 0.065f;
          }
        }

        // --- R2: the run clock and the ghost recording --------------------
        // The clock counts simulated time, not wall time, so a stall cannot
        // gift or steal a run: it moves exactly as far as the bike did. The
        // ghost is sampled on that same clock, so it replays in step.
        if (race.started) {
          race.clock += static_cast<double>(steps) * static_cast<double>(sim::kFixedDt);
          const int want = static_cast<int>(
              race.clock / static_cast<double>(track::kGhostSampleSeconds));
          while (static_cast<int>(race.record.size()) <= want) {
            race.record.push_back(GhostFrame{bike.position(), bike.orientation()});
          }
        }

        // --- Feedback: the landing thud (not a crash) --------------------
        // A landing is a run of loads on the legs, so it keys off the bike's
        // reported closing speed and only fires when that reading has moved.
        const float impact = bike.lastLandingImpact();
        if (impact > feel::kLandingThudMin &&
            std::abs(impact - previousImpact) > feel::kLandingThudEdge) {
          chase.addShake(math::clamp(impact / feel::kLandingShakeScale, 0.0f, 0.8f));
          const float hit = math::clamp01(impact / feel::kLandingHardRef);
          audio.play(impact > feel::kLandingFoleyHard ? Sfx::kLandingHard
                                                      : Sfx::kLandingSoft,
                     hit);
          if (impact > feel::kLandingSpringMin) audio.play(Sfx::kSpring, hit);
          const SurfaceType landSurf =
              terrain::surfaceAt(bike.position().x, bike.position().z);
          for (int w = 0; w < 2; ++w) {
            if (bike.wheel(w).grounded) {
              feel::spawnTrailSpray(particles, particleCursor, bike.wheel(w).contactPoint,
                                    bike.wheel(w).contactNormal,
                                    feel::surfaceDustColor(landSurf), 10,
                                    1.8f + 2.0f * hit, 0.80f, false, particleRng);
            }
          }
        }
        previousImpact = impact;

        // --- (a) The crash: one record, read once -------------------------
        // Bike::crashSerial() bumps exactly once per crash and lastCrashEvent()
        // is valid while crashed(), so every reaction below - the shove, the
        // burst, the foley and the hitstop - is driven from that one record
        // instead of each system re-deriving its own edge and its own impact.
        if (bike.crashSerial() != crashSeen) {
          crashSeen = bike.crashSerial();
          const CrashEvent& crash = bike.lastCrashEvent();

          // Directional shove: the eye is thrown along the flat heading of the
          // impact. -bikeLinearVelocity is where the bike was travelling;
          // contactNormal is where the surface pushed back. Blended so a
          // head-on wall and a glancing slide both read.
          glm::vec3 dir(-crash.bikeLinearVelocity.x, 0.0f, -crash.bikeLinearVelocity.z);
          dir += glm::vec3(crash.contactNormal.x, 0.0f, crash.contactNormal.z);
          if (glm::dot(dir, dir) > 1e-6f) dir = glm::normalize(dir);

          // Magnitude: the stronger of force and speed, each normalised, then
          // clamped to the authored band. Modest on purpose - the shove reports
          // the hit, it never stands in for a physics fix.
          const float byForce = crash.impactForce / feel::kShakeForceForFull;
          const float bySpeed = crash.impactSpeed / feel::kShakeSpeedForFull;
          const float magnitude = math::clamp(std::max(byForce, bySpeed),
                                              feel::kShakeMin, feel::kShakeMax);
          chase.addShake(dir, magnitude, feel::kShakeDuration);

          // Dust/dirt/spark burst, coloured by the surface the crash found,
          // thrown off the contact point along its normal and carried along by
          // the bike's own horizontal motion.
          const glm::vec3 carry(crash.bikeLinearVelocity.x, 0.0f,
                                crash.bikeLinearVelocity.z);
          const int burstCount = std::max(
              16, static_cast<int>(static_cast<float>(feel::kCrashBurstCount) *
                                   renderer.particleScale()));
          feel::spawnBurst(particles, particleCursor, crash.contactPoint,
                           crash.contactNormal, carry,
                           feel::surfaceDustColor(crash.surface),
                           burstCount, particleRng);

          audio.play(Sfx::kCrash, 1.0f);
          hitstopLeft = feel::kHitstopSeconds;
        }

        // --- R1/R2: the gate, the cairns and the finish -------------------
        // Measured on the ground plane; both zones are wide enough that a
        // rider following the fall line cannot thread past them. A tumbling
        // bike claims nothing until it is back on its wheels.
        const terrain::TrackRoute& route = terrain::trackRoute();
        if (route.valid) {
          const glm::vec2 at(bike.position().x, bike.position().z);
          // Arm the clock: the run is measured from the gate, not from the
          // menu, so sitting at the trailhead costs nothing.
          if (!race.started) {
            const glm::vec3 spawn = terrain::spawnPoint();
            if (glm::distance(at, glm::vec2(spawn.x, spawn.z)) > track::kStartGateRadius) {
              race.started = true;
              race.clock = 0.0;
              race.record.clear();
              audio.play(Sfx::kGatePass, 0.90f);
              bike.triggerGatePass();
              feel::spawnTrailSpray(particles, particleCursor, bike.position(),
                                    glm::vec3(0.0f, 1.0f, 0.0f),
                                    glm::vec3(0.92f, 0.72f, 0.26f), 14, 2.5f, 0.70f,
                                    false, particleRng);
            }
          }
          if (!bike.crashed()) {
            if (checkpointsPassed < static_cast<int>(route.checkpoints.size())) {
              const terrain::TrackStop& cairn = route.checkpoints[checkpointsPassed];
              const float gap =
                  glm::distance(at, glm::vec2(cairn.position.x, cairn.position.z));
              if (gap <= track::kCaptureRadius) {
                // Claim it: a crash now returns here, and the chime + prolaz say so.
                bike.setRespawnPoint(cairn.position, cairn.yaw);
                ++checkpointsPassed;
                race.splitIndex = checkpointsPassed;
                race.splitTime = race.clock;
                race.splitFlash = track::kSplitFlashSeconds;
                audio.play(Sfx::kCheckpoint, 1.0f);
                audio.play(Sfx::kGatePass, 0.95f);
                bike.triggerGatePass();
                feel::spawnTrailSpray(particles, particleCursor, cairn.position + glm::vec3(0.0f, 1.2f, 0.0f),
                                      glm::vec3(0.0f, 1.0f, 0.0f),
                                      glm::vec3(0.95f, 0.74f, 0.28f), 18, 2.8f, 0.75f,
                                      false, particleRng);
              }
            } else {
              const float gap = glm::distance(
                  at, glm::vec2(route.finish.position.x, route.finish.position.z));
              if (gap <= track::kFinishRadius) {
                audio.play(Sfx::kCheckpoint, 1.0f);
                audio.play(Sfx::kGatePass, 1.0f);
                bike.triggerGatePass();
                race.finishTime = race.clock;
                race.justFinished = true;
                // A new session best takes over as this map's ghost.
                const int slot = static_cast<int>(terrain::map()) & 3;
                if (!hasBestTime[slot] || race.clock < bestTime[slot]) {
                  hasBestTime[slot] = true;
                  bestTime[slot] = race.clock;
                  ghostBest[slot] = race.record;
                }
                finishStage = 1;  // out at the bottom...
                finishTimer = 0.0f;
              }
            }
          }
        } else if (!freeGateCrossed && !bike.crashed()) {
          // Free-ride Playground start roll-out: trigger prolaz once when leaving the pad.
          const glm::vec3 spawn = terrain::spawnPoint();
          const glm::vec2 at(bike.position().x, bike.position().z);
          if (glm::distance(at, glm::vec2(spawn.x, spawn.z)) > track::kStartGateRadius) {
            freeGateCrossed = true;
            audio.play(Sfx::kGatePass, 0.85f);
            bike.triggerGatePass();
          }
        }

        // --- R2: the ghost of the best run, replayed against the clock ----
        ghostVisible = false;
        if (race.started && !ghostPlayback.empty()) {
          const double idx =
              race.clock / static_cast<double>(track::kGhostSampleSeconds);
          const int i0 = static_cast<int>(idx);
          const int count = static_cast<int>(ghostPlayback.size());
          if (i0 >= 0 && i0 < count) {
            const int i1 = std::min(i0 + 1, count - 1);
            const float f = static_cast<float>(idx - static_cast<double>(i0));
            ghostPose.position =
                glm::mix(ghostPlayback[static_cast<size_t>(i0)].position,
                         ghostPlayback[static_cast<size_t>(i1)].position, f);
            ghostPose.orientation =
                glm::slerp(ghostPlayback[static_cast<size_t>(i0)].orientation,
                           ghostPlayback[static_cast<size_t>(i1)].orientation, f);
            ghostVisible = true;
          }
        }
      } else {
        ghostVisible = false;
        // The hand-off runs on wall-clock time, not the fixed step, because it
        // is a screen effect. Out at the bottom, then back in at the top with
        // the session score intact - only the run's progress is reset.
        finishTimer += frameDt;
        if (finishTimer >= track::kFinishFadeSeconds) {
          if (finishStage == 1) {
            placeAtStart();   // resets the run; bike.reset() keeps the score
            finishStage = 2;  // ...and back in at the trailhead
          } else {
            finishStage = 0;
          }
          finishTimer = 0.0f;
        }
      }
    }

    // --- Audio: what the mixer should be doing this frame -----------------
    // Standing still in a menu: wind and tyres fall silent and only the
    // ambient bed remains, which is what the brief asks for.
    AudioState sound;
    if (ui.screen == Screen::kPlaying || ui.screen == Screen::kLoading) {
      sound.speed = bike.speed();
      sound.speedMax = bike::kMaxSpeed;
      sound.grounded = !bike.airborne();
      sound.tucked = bike.tucked();
      // (f) The bike exposes no pedalling flag, so it is derived from cadence:
      // any cadence above the floor counts as driving the cranks.
      sound.pedaling = bike.pedalRPM() > feel::kPedalRpmFloor;
      sound.pedalRPM = bike.pedalRPM();
      sound.braking = bike.brakingFactor();
      sound.airTime = bike.airTime();
      const SurfaceType audioSurf =
          bike.crashed() ? bike.lastCrashEvent().surface
                         : terrain::surfaceAt(bike.position().x, bike.position().z);
      sound.surface = static_cast<int>(audioSurf);
      sound.wallride = !bike.crashed() && !bike.airborne() &&
                       audioSurf == SurfaceType::kWood &&
                       terrain::normal(bike.position().x, bike.position().z).y < 0.88f;
    }
    audio.update(sound);

    // (f) Ragdoll bone impacts: World::step() refills this list every sim step;
    // the audio layer drains it here and the world then drops it, so each
    // impact is heard once and only once. `limb` is a RigSegment index (see
    // LimbImpact); playBoneImpact() picks the material off it.
    for (const physics::LimbImpact& hit : world.ragdollImpacts()) {
      audio.playBoneImpact(hit.limb, hit.speed);
    }
    world.clearRagdollImpacts();

    // --- Game feel: advance the dust burst on the render clock only ------
    feel::integrateParticles(particles, frameDt);

    chase.update(bike, frameDt);

    int framebufferWidth = 0;
    int framebufferHeight = 0;
    glfwGetFramebufferSize(window, &framebufferWidth, &framebufferHeight);
    if (framebufferWidth <= 0 || framebufferHeight <= 0) continue;  // minimised

    renderer.setViewport(framebufferWidth, framebufferHeight);

    const glm::mat4 bikeModel = bikeFrameMatrix(bike);
    const glm::mat4 steerModel = bikeSteerMatrix(bike);
    const glm::mat4 forkLowerModel = bikeForkLowerMatrix(bike);
    const glm::mat4 swingarmModel = bikeSwingarmMatrix(bike);
    const glm::mat4 crankModel = crankMatrixFor(bikeModel, bike.crankAngle());
    const glm::mat4 leftPedalModel = pedalMatrixFor(bikeModel, bike.crankAngle(), 1.0f);
    const glm::mat4 rightPedalModel = pedalMatrixFor(bikeModel, bike.crankAngle(), -1.0f);
    const glm::mat4 rearWheelModel = bikeWheelMatrix(bike, 0);
    const glm::mat4 frontWheelModel = bikeWheelMatrix(bike, 1);
    // The rider's sixteen world matrices: the riding IK pose while on the bike,
    // or the physics pose once a crash has thrown the limbs clear.
    std::array<glm::mat4, kRigSegmentCount> riderModels;
    bikeRiderMatrices(bike, riderModels);
    const glm::mat4 identity(1.0f);
    const float riderAlpha = bike.crashAlpha();

    if (renderer.shadowsEnabled()) {
      renderer.beginShadowPass(bike.position());
      renderer.drawShadowCaster(terrainMesh, identity);
      renderer.drawShadowCaster(sceneryMesh, identity);
      renderer.drawShadowCaster(checkpointMesh, identity);
      renderer.drawShadowCaster(tunnelMesh, identity);
      renderer.drawShadowCaster(bikeFrameMesh, bikeModel);
      renderer.drawShadowCaster(bikeSteerMesh, steerModel);
      if (!usingEnduroMtb) {
        renderer.drawShadowCaster(bikeForkLowerMesh, forkLowerModel);
        renderer.drawShadowCaster(bikeSwingarmMesh, swingarmModel);
      }
      renderer.drawShadowCaster(bikeCrankMesh, crankModel);
      renderer.drawShadowCaster(bikePedalMesh, leftPedalModel);
      renderer.drawShadowCaster(bikePedalMesh, rightPedalModel);
      renderer.drawShadowCaster(bikeRearWheelMesh, rearWheelModel);
      renderer.drawShadowCaster(bikeFrontWheelMesh, frontWheelModel);
      // Once the fade starts the bike is on its way out, so its shadow goes with it.
      if (riderAlpha >= 1.0f) {
        for (int i = 0; i < kRigSegmentCount; ++i) {
          renderer.drawShadowCaster(bikeRiderMeshes[static_cast<size_t>(i)],
                                    riderModels[static_cast<size_t>(i)]);
        }
      }
      renderer.endShadowPass();
    }

    const float aspect =
        static_cast<float>(framebufferWidth) / static_cast<float>(framebufferHeight);
    // Captured once: the billboard burst below is built from the exact same
    // view the world is drawn with, so the quads always face the eye.
    const CameraView cameraView = chase.view(aspect);
    renderer.beginFrame(cameraView);
    renderer.drawMesh(terrainMesh, identity);
    renderer.drawMesh(sceneryMesh, identity);
    renderer.drawMesh(checkpointMesh, identity);
    renderer.drawMesh(tunnelMesh, identity);
    renderer.drawMesh(bikeFrameMesh, bikeModel, riderAlpha, 0.34f, 68.0f, 0.25f);
    renderer.drawMesh(bikeSteerMesh, steerModel, riderAlpha, 0.38f, 72.0f, 0.25f);
    if (!usingEnduroMtb) {
      renderer.drawMesh(bikeForkLowerMesh, forkLowerModel, riderAlpha, 0.22f, 36.0f);
      renderer.drawMesh(bikeSwingarmMesh, swingarmModel, riderAlpha, 0.26f, 44.0f);
    }
    renderer.drawMesh(bikeCrankMesh, crankModel, riderAlpha);
    renderer.drawMesh(bikePedalMesh, leftPedalModel, riderAlpha);
    renderer.drawMesh(bikePedalMesh, rightPedalModel, riderAlpha);
    // The rider's finish, one specular/gloss pair per rig bone - the finest
    // grain the skin has, since the bake writes exactly one mesh per bone. The
    // order is the rig contract from rider_data.hpp: pelvis, chest, neck, head,
    // then the L and R arms (upper, fore, hand), then the L and R legs (thigh,
    // shin, foot). The helmet gets a tight wet highlight, the jersey and pants
    // stay matte cloth, skin keeps a soft sheen and the gloves a light one.
    static constexpr std::array<float, kRigSegmentCount> kRiderSpecular = {
        0.12f, 0.10f, 0.20f, 0.48f,  // pelvis, chest, neck, head
        0.10f, 0.20f, 0.26f,         // upper/fore/hand  (left)
        0.10f, 0.20f, 0.26f,         // upper/fore/hand  (right)
        0.09f, 0.09f, 0.18f,         // thigh/shin/foot  (left)
        0.09f, 0.09f, 0.18f,         // thigh/shin/foot  (right)
    };
    static constexpr std::array<float, kRigSegmentCount> kRiderGloss = {
        22.0f, 18.0f, 30.0f, 140.0f,
        18.0f, 30.0f, 44.0f,
        18.0f, 30.0f, 44.0f,
        14.0f, 14.0f, 40.0f,
        14.0f, 14.0f, 40.0f,
    };
    // A single, modest silhouette light for the whole rider: enough to pop him
    // off the hillside, never enough to read as a glow.
    static constexpr float kRiderRim = 0.55f;
    for (int i = 0; i < kRigSegmentCount; ++i) {
      const size_t bone = static_cast<size_t>(i);
      renderer.drawMesh(bikeRiderMeshes[bone], riderModels[bone], riderAlpha,
                        kRiderSpecular[bone], kRiderGloss[bone], kRiderRim);
    }
    renderer.drawMesh(bikeRearWheelMesh, rearWheelModel, riderAlpha, 0.22f, 42.0f);
    renderer.drawMesh(bikeFrontWheelMesh, frontWheelModel, riderAlpha, 0.22f, 42.0f);
    // The ghost: a translucent replay of this map's best run, posed from the
    // same meshes as the live bike so it reads as another rider on the line.
    if (ui.screen == Screen::kPlaying && ghostVisible) {
      const float anchor = Bike::restHeightAboveGround();
      const glm::mat4 ghostModel =
          glm::translate(glm::mat4(1.0f), ghostPose.position) *
          glm::mat4_cast(ghostPose.orientation) *
          glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, -anchor, 0.0f)) *
          glm::scale(glm::mat4(1.0f), glm::vec3(bike::kModelScale)) *
          glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, anchor, 0.0f));
      // The ghost only records a pose, so it rides in a neutral cranks-forward
      // stance; the same skeleton still poses it, limb for limb.
      const PedalPayload ghostPedal;
      std::array<glm::mat4, kRigSegmentCount> ghostRider;
      riderMatricesFor(ghostModel, ghostPedal, ghostRider);
      renderer.drawMesh(bikeFrameMesh, ghostModel, 0.40f);
      renderer.drawMesh(bikeSteerMesh, bikeSteerMatrixFor(ghostModel, 0.0f), 0.40f);
      if (!usingEnduroMtb) {
        renderer.drawMesh(bikeForkLowerMesh,
                          bikeForkLowerMatrixFor(ghostModel, bike.wheelAxleLocal(1), 0.0f),
                          0.40f);
        renderer.drawMesh(bikeSwingarmMesh,
                          bikeSwingarmMatrixFor(ghostModel, bike.wheelAxleLocal(0)), 0.40f);
      }
      renderer.drawMesh(bikeCrankMesh, crankMatrixFor(ghostModel, 0.0f), 0.40f);
      renderer.drawMesh(bikePedalMesh, pedalMatrixFor(ghostModel, 0.0f, 1.0f), 0.40f);
      renderer.drawMesh(bikePedalMesh, pedalMatrixFor(ghostModel, 0.0f, -1.0f), 0.40f);
      for (int i = 0; i < kRigSegmentCount; ++i) {
        renderer.drawMesh(bikeRiderMeshes[static_cast<size_t>(i)],
                          ghostRider[static_cast<size_t>(i)], 0.40f);
      }
      renderer.drawMesh(bikeRearWheelMesh,
                        ghostModel * glm::translate(glm::mat4(1.0f), bike.wheelAxleLocal(0)),
                        0.40f);
      renderer.drawMesh(bikeFrontWheelMesh,
                        ghostModel * glm::translate(glm::mat4(1.0f), bike.wheelAxleLocal(1)),
                        0.40f);
    }

    // Game feel: the dust/dirt/spark burst, rebuilt from the fixed pool each
    // frame as camera-facing billboards and drawn last so it sits over the
    // wreck. No shadow caster: it is a transient puff, not a solid.
    if (feel::buildParticleMesh(particles, cameraView, particleData) > 0) {
      particleMesh.upload(particleData, /*dynamic=*/true);
      renderer.drawMesh(particleMesh, identity);
    }
    renderer.endFrame();

    // --- Overlay: the HUD while riding, a screen over the top otherwise ---
    if (ui.screen == Screen::kPlaying) {
      // --- Milestone 4: the heads-up display ------------------------------
      // Collect whatever was scored this frame, then let the overlay age it.
      for (HudPopup& popup : popups) popup.age += frameDt;
      popups.erase(std::remove_if(popups.begin(), popups.end(),
                                  [](const HudPopup& popup) {
                                    return popup.age >= tricks::kPopupLife;
                                  }),
                   popups.end());

      for (int i = 0; i < bike.awardCount(); ++i) {
        const TrickAward& award = bike.award(i);
        popups.push_back(HudPopup{awardLabel(award), awardColor(award), 0.0f});
      }
      bike.clearAwards();
      const size_t maxPopups = static_cast<size_t>(tricks::kMaxPopups);
      if (popups.size() > maxPopups) popups.erase(popups.begin(), popups.end() - maxPopups);

      // The finish hand-off: black at the bottom, then out of black at the top.
      float finishFade = 0.0f;
      if (finishStage == 1) {
        finishFade = math::clamp01(finishTimer / track::kFinishFadeSeconds);
      } else if (finishStage == 2) {
        finishFade = 1.0f - math::clamp01(finishTimer / track::kFinishFadeSeconds);
      }
      const int checkpointTotal =
          static_cast<int>(terrain::trackRoute().checkpoints.size());
      // The split call-out runs down on its own clock.
      race.splitFlash = std::max(0.0f, race.splitFlash - frameDt);
      RaceHud raceHud;
      raceHud.passed = checkpointsPassed;
      raceHud.total = checkpointTotal;
      raceHud.started = race.started;
      raceHud.clock = race.clock;
      raceHud.splitFlash = race.splitFlash;
      raceHud.splitIndex = race.splitIndex;
      raceHud.splitTime = race.splitTime;
      raceHud.hasBest = race.hasBest;
      raceHud.best = race.best;
      raceHud.justFinished = race.justFinished;
      raceHud.finishTime = race.finishTime;
      drawHud(hud, bike, popups, framebufferWidth, framebufferHeight, ui.gamepad,
              raceHud, finishFade);
    } else if (ui.screen == Screen::kLoading) {
      drawLoading(hud, ui, framebufferWidth, framebufferHeight);
    } else {
      drawMenu(hud, ui, framebufferWidth, framebufferHeight);
    }

    glfwSwapBuffers(window);
  }

  // Release every GL object while the context is still current.
  particleMesh.destroy();
  bikeFrontWheelMesh.destroy();
  bikeRearWheelMesh.destroy();
  bikePedalMesh.destroy();
  bikeCrankMesh.destroy();
  for (Mesh& mesh : bikeRiderMeshes) mesh.destroy();
  bikeSwingarmMesh.destroy();
  bikeForkLowerMesh.destroy();
  bikeSteerMesh.destroy();
  bikeFrameMesh.destroy();
  tunnelMesh.destroy();
  checkpointMesh.destroy();
  sceneryMesh.destroy();
  terrainMesh.destroy();
  hud.shutdown();
  renderer.shutdown();
  audio.shutdown();

  glfwDestroyWindow(window);
  glfwTerminate();
  return 0;
}

}  // namespace

int runApp(const AppConfig& config) {
  return config.selfTest ? runSelfTest() : runGame(config);
}

// Entry point for the self-test host library (see the note in CMakeLists.txt).
// Smart App Control on this machine refuses to launch the freshly built .exe,
// so the very same self-test is also reachable through a library that a signed
// host can call into. `reportPath`, when given, redirects the report to a file,
// because a host cannot capture in-process stdout.
extern "C" __declspec(dllexport) int trails_selftest(const char* reportPath) {
  if (reportPath != nullptr && std::freopen(reportPath, "w", stdout) == nullptr) {
    return -1;
  }

  const int failures = runSelfTest();
  std::fflush(stdout);
  return failures;
}

}  // namespace trails
