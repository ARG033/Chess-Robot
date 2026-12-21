#ifndef CHESS_ROBOT_UI_BUTTON_DEBOUNCER_H
#define CHESS_ROBOT_UI_BUTTON_DEBOUNCER_H

#include <stdint.h>

namespace chess_robot {
namespace ui {

// Non-blocking, heap-free, rollover-safe button debouncer.
// Pure C++17 — zero <Arduino.h> dependencies.
//
// Designed for GPIO 34 (input-only with external 10 kOhm pull-up to 3.3 V,
// active-LOW when pressed). Emits exactly one rising event per debounced press
// and requires a debounced release before rearming.
class ButtonDebouncer {
 public:
  explicit ButtonDebouncer(uint32_t debounce_ms = 40, bool active_low = true)
      : debounce_ms_(debounce_ms), active_low_(active_low) {}

  // Synchronizes initial state at boot/reset so a button held during power-on
  // never emits a phantom press event.
  void reset(bool initial_raw_level = true, uint32_t now_ms = 0) {
    const bool pressed = rawLevelToPressed(initial_raw_level);
    stable_pressed_ = pressed;
    last_raw_pressed_ = pressed;
    press_latched_ = pressed;
    last_change_ms_ = now_ms;
    last_press_ms_ = 0;
    initialized_ = true;
  }

  // Convenience entry point taking raw GPIO logic level (e.g. digitalRead()).
  // Returns true on exactly one debounced press edge.
  bool updateRawLevel(bool raw_level, uint32_t now_ms) {
    return update(rawLevelToPressed(raw_level), now_ms);
  }

  // Updates debouncer with logical pressed state (true = pressed).
  // Returns true on exactly one debounced press edge.
  bool update(bool raw_pressed, uint32_t now_ms) {
    if (!initialized_) {
      stable_pressed_ = raw_pressed;
      last_raw_pressed_ = raw_pressed;
      press_latched_ = raw_pressed;
      last_change_ms_ = now_ms;
      initialized_ = true;
      return false;
    }

    if (raw_pressed != last_raw_pressed_) {
      last_raw_pressed_ = raw_pressed;
      last_change_ms_ = now_ms;
      return false;
    }

    if (static_cast<uint32_t>(now_ms - last_change_ms_) < debounce_ms_) {
      return false;
    }

    if (raw_pressed != stable_pressed_) {
      stable_pressed_ = raw_pressed;
      if (stable_pressed_) {
        if (!press_latched_) {
          press_latched_ = true;
          last_press_ms_ = now_ms;
          return true;
        }
      } else {
        press_latched_ = false;
      }
    }

    return false;
  }

  bool isPressed() const { return stable_pressed_; }
  bool isArmed() const { return !press_latched_; }
  uint32_t lastPressMs() const { return last_press_ms_; }
  uint32_t debounceMs() const { return debounce_ms_; }
  bool activeLow() const { return active_low_; }

 private:
  bool rawLevelToPressed(bool raw_level) const {
    return active_low_ ? !raw_level : raw_level;
  }

  uint32_t debounce_ms_ = 40;
  bool active_low_ = true;
  bool initialized_ = false;
  bool stable_pressed_ = false;
  bool last_raw_pressed_ = false;
  bool press_latched_ = false;
  uint32_t last_change_ms_ = 0;
  uint32_t last_press_ms_ = 0;
};

}  // namespace ui
}  // namespace chess_robot

#endif  // CHESS_ROBOT_UI_BUTTON_DEBOUNCER_H
