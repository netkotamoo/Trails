#pragma once
#include "bike/bike.hpp"

struct GLFWwindow;

namespace trails {

/**
 * Keyboard and gamepad sampling.
 *
 * Digital keys ramp toward their target at a fixed rate *per second*, and the
 * ramp is integrated against the frame's real elapsed time, so holding a key
 * for half a second gives the same input whether the game is running at 30 or
 * 240 FPS. Analogue sticks bypass the ramp and are used directly.
 */
class Input {
 public:
  void init(GLFWwindow* window);

  /** Call once per rendered frame, with that frame's elapsed time. */
  void update(float dt);

  const BikeInput& bikeInput() const { return bikeInput_; }

  /** True once the player has asked to close the window (Esc or the X button). */
  bool quitRequested() const { return quitRequested_; }

  /** True when a gamepad is connected and driving the bike this frame. */
  bool gamepadActive() const { return gamepadActive_; }

 private:
  GLFWwindow* window_ = nullptr;

  float throttle_ = 0.0f;
  float steer_ = 0.0f;
  float pitch_ = 0.0f;
  float roll_ = 0.0f;
  float spin_ = 0.0f;
  bool resetHeld_ = false;
  bool gamepadActive_ = false;

  BikeInput bikeInput_{};
  bool quitRequested_ = false;
};

}  // namespace trails
