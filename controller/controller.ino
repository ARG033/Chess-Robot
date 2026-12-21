// Cartesian Chess Robot (Rev D) — Controller Entry Point (U1)
//
// Target Board Profile : ESP32 Dev Module (classic 30-pin ESP32, no PSRAM assumed)
// Target Arduino Core  : ESP32 Arduino Core 3.x
// Active Phase         : Phase 2 — Step 2 (Isolated Hardware Bring-Up, NO live actuation)
//
// Safety Guarantees:
// - Calibration defaults to valid = false (actuation locked out).
// - Zero motion, zero servo attach/sweep, and zero electromagnet energize
//   in setup(), on reboot/watchdog reset, or on Serial reconnect.
// - No auto-homing (zero endstops exist).
// - No Wi-Fi / Bluetooth.
// - GPIO 23 (SERVO) is intentionally NOT attached in Phase 2.
//
// Note: Arduino IDE 2.x auto-compiles sources inside controller/src/.
// External Library Manager dependency: LiquidCrystal I2C (Frank de Brabander v1.1.2).

#include <Arduino.h>

#include "bench_cli.h"
#include "hw_lcd.h"
#include "hw_uart_cam.h"
#include "src/chess/chess_ai_wrapper.h"
#include "src/fsm/game_fsm.h"
#include "src/motion/calibration.h"
#include "src/motion/mock_actuator.h"
#include "src/motion/waypoint_planner.h"
#include "src/shared/pins_rev_d.h"
#include "src/shared/protocol.h"
#include "src/ui/button_debouncer.h"
#include "src/ui/lcd_formatter.h"

namespace {

constexpr uint32_t kLcdRefreshIntervalMs = 100;
constexpr uint32_t kMoveDebounceMs       = 40;

uint32_t esp32NowMs() {
  return static_cast<uint32_t>(millis());
}

void esp32WatchdogFeed(void* /*userdata*/) {
  yield();
}

chess_robot::fsm::FsmConfig makePhase2FsmConfig() {
  chess_robot::fsm::FsmConfig cfg;
  cfg.scan_timeout_ms = 5000;
  cfg.ai.difficulty = chess_robot::chess::AiDifficulty::EASY;
  cfg.ai.max_time_ms = 2000;
  cfg.ai.now_ms = &esp32NowMs;
  cfg.ai.watchdog_feed = &esp32WatchdogFeed;
  return cfg;
}

// Keep all large objects static/global (never on loop()'s stack).
chess_robot::CalibrationConfig g_calibration;  // Defaults to valid = false
chess_robot::MockActuator      g_actuator;     // Phase 2: simulated only
chess_robot::fsm::GameFsm      g_fsm(g_calibration, g_actuator, makePhase2FsmConfig());

chess_robot::ui::ButtonDebouncer g_move_btn(kMoveDebounceMs, true);
chess_robot::ui::UiStateTracker  g_ui_tracker(true);
chess_robot::ui::LcdFormatter    g_lcd_fmt(chess_robot::ui::kDefaultLcdCols,
                                           chess_robot::ui::kDefaultLcdRows);

chess_robot::hw::HwLcd     g_lcd;
chess_robot::hw::HwUartCam g_cam;
chess_robot::hw::BenchCli  g_cli;

uint32_t g_btn_press_count = 0;
uint32_t g_last_lcd_refresh_ms = 0;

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

  // Input-only GPIO34 with external R5 10 kOhm pull-up to 3.3 V; never use INPUT_PULLUP.
  pinMode(MOVE_BTN, INPUT);

  // PIN_SERVO (GPIO23) is intentionally NOT attached in Phase 2.
}

void printBootDiagnostics() {
  Serial.println();
  Serial.println("=== Chess Robot Controller (Rev D) — Phase 2 Step 2 ===");
  Serial.printf("[BOOT] Chip      : %s rev %u\n",
                ESP.getChipModel(),
                static_cast<unsigned>(ESP.getChipRevision()));
  Serial.printf("[BOOT] Flash     : %lu bytes (%.2f MB)\n",
                static_cast<unsigned long>(ESP.getFlashChipSize()),
                static_cast<double>(ESP.getFlashChipSize()) / (1024.0 * 1024.0));
  Serial.printf("[BOOT] Heap free : %lu bytes (max alloc block: %lu bytes)\n",
                static_cast<unsigned long>(ESP.getFreeHeap()),
                static_cast<unsigned long>(ESP.getMaxAllocHeap()));
  if (psramFound()) {
    Serial.printf("[BOOT] PSRAM     : FOUND (%lu bytes)\n",
                  static_cast<unsigned long>(ESP.getPsramSize()));
  } else {
    Serial.println("[BOOT] PSRAM     : NONE");
  }
  if (g_lcd.isOnline()) {
    Serial.printf("[BOOT] LCD I2C   : 0x%02X (%ux%u, Wire timeout=%ums)\n",
                  static_cast<unsigned>(g_lcd.detectedAddress()),
                  static_cast<unsigned>(g_lcd.cols()),
                  static_cast<unsigned>(g_lcd.rows()),
                  static_cast<unsigned>(chess_robot::hw::HwLcd::kI2cTimeoutMs));
  } else {
    Serial.println("[BOOT] LCD I2C   : NOT FOUND (graceful no-op mode)");
  }
  Serial.printf("[BOOT] Lockout   : calibration.valid=%s\n",
                g_calibration.valid ? "true" : "false (ACTUATION LOCKED OUT)");
  Serial.println("[BOOT] Safe pins : X_EN=HIGH Y_EN=HIGH STEP/DIR/MS1..3/RELAY=LOW "
                 "SERVO(IO23)=UNATTACHED MOVE(IO34)=INPUT");
  Serial.println("[BOOT] Type 'help' on USB Serial (115200, Newline) for bench commands.");
}

void logCameraFrame(const char* line, size_t len, bool oversized, uint32_t now_ms) {
  if (oversized) {
    Serial.println("[RX <- CAM] ERR_OVERSIZED (>128 bytes discarded)");
    return;
  }

  Serial.printf("[RX <- CAM] %s\n", line);

  chess_robot::protocol::Message msg;
  const chess_robot::protocol::ParseStatus st =
      chess_robot::protocol::parseLine(line, len, msg, false, 0, false);
  if (st != chess_robot::protocol::ParseStatus::OK) {
    Serial.printf("[CAM] parse=%s\n", chess_robot::protocol::statusToString(st));
    return;
  }

  if (msg.type == chess_robot::protocol::MsgType::READY) {
    g_fsm.onCameraLine(line, len, now_ms);
    Serial.printf("[CAM] READY v%lu (discarded_boot_lines=%lu)\n",
                  static_cast<unsigned long>(msg.version),
                  static_cast<unsigned long>(g_cam.discardedBootLines()));
  } else if (msg.type == chess_robot::protocol::MsgType::HELLO) {
    Serial.printf("[CAM] HELLO v%lu\n", static_cast<unsigned long>(msg.version));
  } else if (msg.type == chess_robot::protocol::MsgType::BOARD) {
    Serial.printf("[CAM] BOARD id=%lu conf=%u unknown=%s\n",
                  static_cast<unsigned long>(msg.id),
                  static_cast<unsigned>(msg.confidence),
                  msg.has_unknown_cell ? "true" : "false");
  } else if (msg.type == chess_robot::protocol::MsgType::ERR) {
    Serial.printf("[CAM] ERR id=%lu reason=%s\n",
                  static_cast<unsigned long>(msg.id),
                  msg.reason);
  }
}

void refreshLcd(uint32_t now_ms, bool force) {
  if (g_lcd.isTestHoldActive(now_ms, g_lcd_fmt)) {
    return;
  }
  if (!force &&
      static_cast<uint32_t>(now_ms - g_last_lcd_refresh_ms) < kLcdRefreshIntervalMs) {
    return;
  }
  g_last_lcd_refresh_ms = now_ms;

  const chess_robot::ui::LcdViewModel vm = g_ui_tracker.buildViewModel(g_fsm, false);
  if (g_lcd_fmt.update(vm)) {
    g_lcd.render(g_lcd_fmt);
  }
}

}  // namespace

void setup() {
  initPinsSafe();

  Serial.begin(115200);
  g_move_btn.reset(digitalRead(chess_robot::pins::MOVE_BTN) != LOW,
                   static_cast<uint32_t>(millis()));
  g_lcd.begin(g_lcd_fmt.cols(), g_lcd_fmt.rows());
  g_cam.begin();
  g_cli.begin(&g_lcd, &g_lcd_fmt, &g_cam, &g_move_btn, &g_btn_press_count, &g_calibration);

  printBootDiagnostics();
  refreshLcd(static_cast<uint32_t>(millis()), true);
}

void loop() {
  const uint32_t now_ms = static_cast<uint32_t>(millis());

  // 1. Non-blocking MOVE button debounce (GPIO 34, active-LOW, external 10 kOhm pull-up).
  if (g_move_btn.updateRawLevel(digitalRead(chess_robot::pins::MOVE_BTN) != LOW, now_ms)) {
    ++g_btn_press_count;
    Serial.printf("[BTN] MOVE pressed at t=%lu ms (count=%lu)\n",
                  static_cast<unsigned long>(now_ms),
                  static_cast<unsigned long>(g_btn_press_count));
  }

  // 2. Non-blocking UART2 camera receive (discards ROM boot chatter before READY,1).
  char cam_line[chess_robot::protocol::kMaxLineLen + 1];
  size_t cam_len = 0;
  bool cam_oversized = false;
  while (g_cam.pollLine(cam_line, sizeof(cam_line), cam_len, cam_oversized)) {
    logCameraFrame(cam_line, cam_len, cam_oversized, now_ms);
    g_cli.onCameraMessage(cam_line, cam_len, cam_oversized);
  }

  // 3. Non-blocking USB Serial bench CLI + bounded relay auto-off + scan timeout.
  g_cli.update(now_ms);

  // 4. Graceful LCD disconnect/reconnect handling.
  g_lcd.serviceReconnect(now_ms, g_lcd_fmt);
  if (g_lcd.takeDisconnectNotice()) {
    Serial.println("[LCD] Disconnected mid-run — switching to graceful no-op.");
  }
  if (g_lcd.takeReconnectNotice()) {
    Serial.printf("[LCD] Reconnected at 0x%02X.\n",
                  static_cast<unsigned>(g_lcd.detectedAddress()));
  }

  // 5. Diff-only LCD updates (zero I2C writes unless displayed text changed).
  refreshLcd(now_ms, false);
}
