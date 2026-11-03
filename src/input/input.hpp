#pragma once
#include "bike/bike.hpp"

struct GLFWwindow;

namespace trails {

/**
 * Edge-triggered menu navigation: true only on the frame a control was first
 * pressed. A menu wants "was pressed", not "is held" - holding down would
 * otherwise run the selection off the end of the list.
 */
struct MenuNav {
  bool up = false;
  bool down = false;
  bool left = false;
  bool right = false;
  bool confirm = false;
  bool back = false;
};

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

  /** Menu navigation for this frame. Only meaningful while a screen is up. */
  const MenuNav& menu() const { return menu_; }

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
  MenuNav menu_;
  MenuNav menuHeld_;  // last frame's raw states, so `menu_` can be an edge
};

}  // namespace trails
