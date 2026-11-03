#include "input/input.hpp"

#include <cmath>

#include "core/math_utils.hpp"
#include "render/gl_core.hpp"

namespace trails {
namespace {

// How quickly a digital key reaches full travel, in 1/seconds.
constexpr float kThrottleRate = 11.0f;
constexpr float kSteerRate = 13.0f;
constexpr float kSpinRate = 9.0f;
constexpr float kStickDeadzone = 0.15f;
/** How far past the deadzone a stick has to be pushed to count as a menu press. */
constexpr float kMenuStick = 0.60f;

/** Rescales a stick axis so the edge of the deadzone maps to zero. */
float applyDeadzone(float v) {
  const float magnitude = std::abs(v);
  if (magnitude < kStickDeadzone) return 0.0f;
  const float scaled = (magnitude - kStickDeadzone) / (1.0f - kStickDeadzone);
  return v < 0.0f ? -scaled : scaled;
}

/** GLFW reports triggers as -1 (released) .. 1 (fully pressed). */
float triggerToUnit(float v) { return math::clamp01((v + 1.0f) * 0.5f); }

bool keyDown(GLFWwindow* window, int key) {
  return glfwGetKey(window, key) == GLFW_PRESS;
}

/** Picks whichever of the two candidate inputs the player is pushing harder. */
float strongest(float keyboard, float gamepad) {
  return std::abs(gamepad) > std::abs(keyboard) ? gamepad : keyboard;
}

}  // namespace

void Input::init(GLFWwindow* window) {
  window_ = window;
  throttle_ = 0.0f;
  steer_ = 0.0f;
  spin_ = 0.0f;
  resetHeld_ = false;
  gamepadActive_ = false;
  bikeInput_ = BikeInput{};
  menu_ = MenuNav{};
  menuHeld_ = MenuNav{};
}

void Input::update(float dt) {
  if (window_ == nullptr || dt <= 0.0f) return;

  // --- Keyboard ------------------------------------------------------------
  float throttleTarget = 0.0f;
  if (keyDown(window_, GLFW_KEY_W)) throttleTarget += 1.0f;
  if (keyDown(window_, GLFW_KEY_S)) throttleTarget -= 1.0f;
  throttleTarget = math::clamp(throttleTarget, -1.0f, 1.0f);

  // Steer is +1 for a right-hand turn, matching BikeInput.
  float steerTarget = 0.0f;
  if (keyDown(window_, GLFW_KEY_D)) steerTarget += 1.0f;
  if (keyDown(window_, GLFW_KEY_A)) steerTarget -= 1.0f;

  // The arrow keys fly the bike. Up pushes the nose down (front-flip), down
  // pulls it up (back-flip); left and right whip the tail out. They are the
  // brief's air controls, and keeping them off W/A/S/D is what stops a key you
  // are already holding on the ground from becoming a trick the moment the
  // wheels leave the dirt.
  float pitchTarget = 0.0f;
  if (keyDown(window_, GLFW_KEY_UP)) pitchTarget += 1.0f;
  if (keyDown(window_, GLFW_KEY_DOWN)) pitchTarget -= 1.0f;

  float rollTarget = 0.0f;
  if (keyDown(window_, GLFW_KEY_RIGHT)) rollTarget += 1.0f;
  if (keyDown(window_, GLFW_KEY_LEFT)) rollTarget -= 1.0f;

  // Flat spin: E spins right (clockwise seen from above), Q spins left.
  float spinTarget = 0.0f;
  if (keyDown(window_, GLFW_KEY_E)) spinTarget += 1.0f;
  if (keyDown(window_, GLFW_KEY_Q)) spinTarget -= 1.0f;

  // Held, not ramped: the tuck is a state and the jump is an edge.
  bool tuckNow = keyDown(window_, GLFW_KEY_LEFT_SHIFT) ||
                 keyDown(window_, GLFW_KEY_RIGHT_SHIFT);
  bool preloadNow = keyDown(window_, GLFW_KEY_SPACE);

  bool resetNow = keyDown(window_, GLFW_KEY_R);
  bool analogue = false;

  // --- Gamepad (optional) --------------------------------------------------
  const int pad = GLFW_JOYSTICK_1;
  if (glfwJoystickPresent(pad) && glfwJoystickIsGamepad(pad)) {
    GLFWgamepadstate state{};
    if (glfwGetGamepadState(pad, &state)) {
      const float stickX = applyDeadzone(state.axes[GLFW_GAMEPAD_AXIS_LEFT_X]);
      const float stickY = applyDeadzone(state.axes[GLFW_GAMEPAD_AXIS_LEFT_Y]);
      const float rightX = applyDeadzone(state.axes[GLFW_GAMEPAD_AXIS_RIGHT_X]);
      const float pedal = triggerToUnit(state.axes[GLFW_GAMEPAD_AXIS_RIGHT_TRIGGER]);
      const float brake = triggerToUnit(state.axes[GLFW_GAMEPAD_AXIS_LEFT_TRIGGER]);
      const float padThrottle = math::clamp(pedal - brake, -1.0f, 1.0f);

      throttleTarget = strongest(throttleTarget, padThrottle);
      steerTarget = strongest(steerTarget, stickX);
      spinTarget = strongest(spinTarget, rightX);
      // Pushing the stick forward noses the bike down, exactly like the up arrow.
      pitchTarget = strongest(pitchTarget, -stickY);
      // The brief puts the whip on the stick's horizontal, which is also the
      // steering axis. The stick centres itself, so unlike a held key it does
      // not stay pushed over as you take off.
      rollTarget = strongest(rollTarget, stickX);

      tuckNow = tuckNow ||
                state.buttons[GLFW_GAMEPAD_BUTTON_LEFT_BUMPER] == GLFW_PRESS;
      preloadNow = preloadNow ||
                   state.buttons[GLFW_GAMEPAD_BUTTON_A] == GLFW_PRESS;

      // Back / Start send the rider back to the trailhead. Start used to do it
      // as well; now that there is a pause menu it opens that instead, and Back
      // keeps the reset it always had.
      resetNow = resetNow ||
                 state.buttons[GLFW_GAMEPAD_BUTTON_BACK] == GLFW_PRESS;

      analogue = std::abs(state.axes[GLFW_GAMEPAD_AXIS_LEFT_X]) > kStickDeadzone ||
                 std::abs(state.axes[GLFW_GAMEPAD_AXIS_LEFT_Y]) > kStickDeadzone ||
                 std::abs(state.axes[GLFW_GAMEPAD_AXIS_RIGHT_X]) > kStickDeadzone ||
                 pedal > 0.02f || brake > 0.02f;
    }
  }
  gamepadActive_ = analogue;

  // Digital keys ramp; analogue sticks are already smooth, so only ramp the part
  // that came from a key press. Easiest way to keep both well behaved is to ramp
  // toward the target and let an analogue target simply be reached sooner.
  throttle_ = math::damp(throttle_, throttleTarget, kThrottleRate, dt);
  steer_ = math::damp(steer_, steerTarget, kSteerRate, dt);
  spin_ = math::damp(spin_, spinTarget, kSpinRate, dt);
  pitch_ = math::damp(pitch_, pitchTarget, kSteerRate, dt);
  roll_ = math::damp(roll_, rollTarget, kSteerRate, dt);
  if (std::abs(throttle_ - throttleTarget) < 1e-4f) throttle_ = throttleTarget;
  if (std::abs(steer_ - steerTarget) < 1e-4f) steer_ = steerTarget;
  if (std::abs(spin_ - spinTarget) < 1e-4f) spin_ = spinTarget;
  if (std::abs(pitch_ - pitchTarget) < 1e-4f) pitch_ = pitchTarget;
  if (std::abs(roll_ - rollTarget) < 1e-4f) roll_ = rollTarget;

  // Reset is edge triggered, so holding the key does not respawn every frame.
  bikeInput_.reset = resetNow && !resetHeld_;
  resetHeld_ = resetNow;

  bikeInput_.throttle = throttle_;
  bikeInput_.steer = steer_;
  bikeInput_.pitch = pitch_;
  bikeInput_.roll = roll_;
  bikeInput_.spin = spin_;
  bikeInput_.tuck = tuckNow;
  bikeInput_.preload = preloadNow;

  // --- Menu navigation ------------------------------------------------------
  // Sampled on the same tick as everything else, but edge-triggered. Escape is
  // a *back* press here rather than a straight quit: the window X button still
  // closes the game, and once there is a main menu, Escape belongs to it.
  MenuNav raw;
  raw.up = keyDown(window_, GLFW_KEY_W) || keyDown(window_, GLFW_KEY_UP);
  raw.down = keyDown(window_, GLFW_KEY_S) || keyDown(window_, GLFW_KEY_DOWN);
  raw.left = keyDown(window_, GLFW_KEY_A) || keyDown(window_, GLFW_KEY_LEFT);
  raw.right = keyDown(window_, GLFW_KEY_D) || keyDown(window_, GLFW_KEY_RIGHT);
  raw.confirm = keyDown(window_, GLFW_KEY_ENTER) || keyDown(window_, GLFW_KEY_KP_ENTER) ||
                keyDown(window_, GLFW_KEY_SPACE);
  raw.back = keyDown(window_, GLFW_KEY_ESCAPE);

  if (glfwJoystickPresent(pad) && glfwJoystickIsGamepad(pad)) {
    GLFWgamepadstate state{};
    if (glfwGetGamepadState(pad, &state)) {
      const float stickX = applyDeadzone(state.axes[GLFW_GAMEPAD_AXIS_LEFT_X]);
      const float stickY = applyDeadzone(state.axes[GLFW_GAMEPAD_AXIS_LEFT_Y]);
      raw.up = raw.up || stickY < -kMenuStick ||
               state.buttons[GLFW_GAMEPAD_BUTTON_DPAD_UP] == GLFW_PRESS;
      raw.down = raw.down || stickY > kMenuStick ||
                 state.buttons[GLFW_GAMEPAD_BUTTON_DPAD_DOWN] == GLFW_PRESS;
      raw.left = raw.left || stickX < -kMenuStick ||
                 state.buttons[GLFW_GAMEPAD_BUTTON_DPAD_LEFT] == GLFW_PRESS;
      raw.right = raw.right || stickX > kMenuStick ||
                  state.buttons[GLFW_GAMEPAD_BUTTON_DPAD_RIGHT] == GLFW_PRESS;
      raw.confirm = raw.confirm ||
                    state.buttons[GLFW_GAMEPAD_BUTTON_A] == GLFW_PRESS;
      raw.back = raw.back || state.buttons[GLFW_GAMEPAD_BUTTON_B] == GLFW_PRESS ||
                 state.buttons[GLFW_GAMEPAD_BUTTON_START] == GLFW_PRESS;
    }
  }

  menu_.up = raw.up && !menuHeld_.up;
  menu_.down = raw.down && !menuHeld_.down;
  menu_.left = raw.left && !menuHeld_.left;
  menu_.right = raw.right && !menuHeld_.right;
  menu_.confirm = raw.confirm && !menuHeld_.confirm;
  menu_.back = raw.back && !menuHeld_.back;
  menuHeld_ = raw;
}

}  // namespace trails
