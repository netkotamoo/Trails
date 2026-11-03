#pragma once
// ---------------------------------------------------------------------------
// Milestone 6b: runtime difficulty.
//
// Every other tunable in the game is a compile-time constant (see config.hpp),
// because nothing else changes while the game is running. The difficulty the
// player picks from the settings screen has to, so it lives here instead.
//
// Only the landing rule is affected. The brief's Green / Blue / Red grades are
// park *content* - which is Milestone 5, the tracks themselves - so they are
// deliberately not a setting. This is the one thing the player asked to be able
// to soften: how punishing a bad landing is.
// ---------------------------------------------------------------------------

namespace trails::tuning {

/** The three grades the settings screen offers. */
enum class Level : int { kAssisted = 0, kMedium = 1, kHarsh = 2 };

/**
 * The thresholds the landing rule is judged against.
 *
 * `kHarsh` is the shipped tuning - byte for byte the constants that used to sit
 * in config.hpp - so a rider who wants the arcade challenge keeps exactly what
 * they already had. The other two only ever loosen a threshold, which is what
 * makes them read as "help" rather than as a different game.
 */
struct Values {
  float crashUpAngle;
  float crashHeadingAngle;
  float crashHeadingImpact;
  float crashImpactSpeed;
  float crashSpinRate;
  float crashSpinImpact;
};

inline Values valuesFor(Level level) {
  switch (level) {
    case Level::kAssisted:
      return {1.20f, 1.50f, 5.5f, 15.0f, 12.0f, 7.5f};
    case Level::kMedium:
      return {0.95f, 1.20f, 3.8f, 11.5f, 9.0f, 5.0f};
    case Level::kHarsh:
    default:
      return {0.785f, 1.05f, 3.0f, 9.5f, 7.5f, 4.0f};
  }
}

/** Process-wide selection; the settings screen owns it. */
inline Level& selection() {
  static Level level = Level::kHarsh;
  return level;
}

inline Level level() { return selection(); }
inline void setLevel(Level level) { selection() = level; }

inline const char* label(Level level) {
  switch (level) {
    case Level::kAssisted:
      return "ASSISTED";
    case Level::kMedium:
      return "MEDIUM";
    case Level::kHarsh:
    default:
      return "HARSH";
  }
}

/** Label for the grade one step further up the list, wrapping at the top. */
inline Level next(Level level) {
  return static_cast<Level>((static_cast<int>(level) + 1) % 3);
}

inline Level previous(Level level) {
  return static_cast<Level>((static_cast<int>(level) + 2) % 3);
}

}  // namespace trails::tuning
