#pragma once

namespace trails {

struct AppConfig {
  int width = 1600;
  int height = 900;
  /** Run the headless simulation checks and exit without opening a window. */
  bool selfTest = false;
};

/** Opens the window, runs the game loop, and returns the process exit code. */
int runApp(const AppConfig& config);

}  // namespace trails
