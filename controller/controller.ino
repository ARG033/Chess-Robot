// Cartesian Chess Robot (Rev D) — Controller Entry Point (U1)
//
// Target Board Profile : ESP32 Dev Module (classic 30-pin ESP32, no PSRAM assumed)
// Target Arduino Core  : ESP32 Arduino Core 3.x
// Active Phase         : Phase 1 — Offline Vertical Slice (NO live actuation)
//
// Safety Guarantees:
// - Calibration defaults to valid = false (actuation locked out).
// - Zero motion, zero servo attach/sweep, and zero electromagnet energize
//   in setup(), on reboot/watchdog reset, or on Serial reconnect.
// - No auto-homing (zero endstops exist).
// - No Wi-Fi / Bluetooth.
//
// Note: Arduino IDE 2.x auto-compiles sources inside controller/src/.

#include <Arduino.h>

#include "src/chess/chess_ai_wrapper.h"
#include "src/motion/calibration.h"
#include "src/motion/mock_actuator.h"
#include "src/motion/waypoint_planner.h"
#include "src/shared/pins_rev_d.h"
#include "src/shared/protocol.h"

namespace {

chess_robot::CalibrationConfig g_calibration;  // Defaults to valid = false
chess_robot::MockActuator g_actuator;          // Phase 1: simulated only

uint32_t esp32NowMs() {
  return static_cast<uint32_t>(millis());
}

void esp32WatchdogFeed(void* /*userdata*/) {
  yield();
}

// Phase 2+ ready AI configuration wired with millis() and watchdog yield().
chess_robot::chess::AiConfig makeEsp32AiConfig(
    chess_robot::chess::AiDifficulty difficulty =
        chess_robot::chess::AiDifficulty::EASY) {
  chess_robot::chess::AiConfig cfg;
  cfg.difficulty = difficulty;
  cfg.max_time_ms = 2000;
  cfg.now_ms = &esp32NowMs;
  cfg.watchdog_feed = &esp32WatchdogFeed;
  return cfg;
}

void initPinsSafe() {
  using namespace chess_robot::pins;

  // Set safe output levels BEFORE enabling output drivers to avoid glitches.
  digitalWrite(X_EN, STEPPER_EN_DISABLED);
  pinMode(X_EN, OUTPUT);

  digitalWrite(Y_EN, STEPPER_EN_DISABLED);
  pinMode(Y_EN, OUTPUT);

  digitalWrite(RELAY, RELAY_IDLE);
  pinMode(RELAY, OUTPUT);

  digitalWrite(X_STEP, LOW);
  pinMode(X_STEP, OUTPUT);
  digitalWrite(X_DIR, LOW);
  pinMode(X_DIR, OUTPUT);

  digitalWrite(Y_STEP, LOW);
  pinMode(Y_STEP, OUTPUT);
  digitalWrite(Y_DIR, LOW);
  pinMode(Y_DIR, OUTPUT);

  digitalWrite(MS1, LOW);
  pinMode(MS1, OUTPUT);
  digitalWrite(MS2, LOW);
  pinMode(MS2, OUTPUT);
  digitalWrite(MS3, LOW);
  pinMode(MS3, OUTPUT);

  // Input-only GPIO34 with external R5 pull-up to 3.3 V; never use INPUT_PULLUP.
  pinMode(MOVE_BTN, INPUT);

  // PIN_SERVO (GPIO23) is intentionally NOT attached in setup().
  // Verify power-on Z pose before attaching PWM in Phase 3.
}

}  // namespace

void setup() {
  initPinsSafe();

  Serial.begin(115200);
  Serial.println("[BOOT_SAFE] Chess Robot Controller (Rev D) — Phase 1");
  Serial.print("[BOOT_SAFE] calibration.valid=");
  Serial.println(g_calibration.valid ? "true" : "false (ACTUATION LOCKED OUT)");
  (void)g_actuator;
  (void)makeEsp32AiConfig;
}

void loop() {
  // Phase 1: Idle safe loop — no hardware actuation.
}
