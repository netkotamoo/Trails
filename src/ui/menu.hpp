#pragma once
#include <string>

#include <glm/glm.hpp>

namespace trails {

class Hud;
struct MenuNav;

/** Which screen the game is showing. Exactly one is up at a time. */
enum class Screen : int {
  kMainMenu,
  kLoading,
  kPlaying,
  kPaused,
  kSettings,
};

/**
 * What the player asked the menu for this frame.
 *
 * The menu only decides; the game loop applies. That keeps everything with a
 * side effect - swapping the terrain mesh, resetting the bike, touching the
 * audio device or the swap interval - in one place, where it can be seen
 * happening.
 */
enum class MenuAction : int {
  kNone,
  kPlay,             // start the map named by UiState::pendingMap
  kResume,
  kRestart,
  kOpenSettings,
  kLeaveSettings,
  kMainMenu,
  kQuit,
  kVolumesChanged,
  kVsyncChanged,
  kDifficultyChanged,
  kGraphicsChanged,  // POTATO / LOW / MEDIUM / HIGH preset changed
  kRiderChanged,     // the player picked a different baked rider outfit
};

/** Everything the screens need to draw and to remember. */
struct UiState {
  Screen screen = Screen::kMainMenu;
  /** Where the settings screen goes back to when it is closed. */
  Screen settingsReturn = Screen::kMainMenu;

  int mainIndex = 0;
  int pauseIndex = 0;
  int settingsIndex = 0;

  /** Loading card: how long is left, and how long it started at. */
  float loadingTimer = 0.0f;
  float loadingTotal = 1.0f;
  std::string mapName = "TIME TRIAL";

  /** Which track the player picked: 0 = playground, 1 = time trial, 2 = alpine. */
  int pendingMap = 0;

  // --- Settings -------------------------------------------------------
  float volumes[3] = {1.0f, 1.0f, 1.0f};  // master, effects, ambient
  int difficulty = 2;                     // trails::tuning::Level
  int graphicsPreset = 1;                 // trails::GraphicsPreset (default LOW)
  bool vsync = true;
  /** Which baked rider outfit is worn: an index into assets/rider_0*.rdr. */
  int riderOutfit = 0;

  /** True while a gamepad is driving the controls, for the hint wording. */
  bool gamepad = false;
};

/** Applies one frame of navigation and returns what the player asked for. */
MenuAction handleMenuInput(UiState& ui, const MenuNav& nav);

/** Draws the main menu, the pause menu or the settings screen. */
void drawMenu(Hud& hud, const UiState& ui, int width, int height);

/** Draws the loading card, with the map name and a progress bar. */
void drawLoading(Hud& hud, const UiState& ui, int width, int height);

}  // namespace trails
