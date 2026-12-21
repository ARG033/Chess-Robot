// Cartesian Chess Robot (Rev D) — Controller Entry Point (U1)
//
// Target Board Profile : ESP32 Dev Module (classic 30-pin ESP32, no PSRAM assumed)
// Target Arduino Core  : ESP32 Arduino Core 3.x
// Active Phase         : Phase 2 — Step 4 (Live Mocked-Motion Integration, NO motor actuation)
//
// Safety Guarantees:
// - Calibration defaults to valid = false on boot, reset, Serial reconnect, and after mock_stop.
// - Zero physical motor, servo, or electromagnet actuation during Phase 2 gameplay.
//   The opt-in 'mock_start' command enables nominal CAD geometry SOLELY for MockActuator
//   waypoint logging; physical pins remain strictly locked out (EN=HIGH, STEP/DIR/MS/RELAY=LOW,
//   SERVO GPIO 23 unattached).
// - No auto-homing (zero endstops exist).
// - No Wi-Fi / Bluetooth.
//
// Note: Arduino IDE 2.x auto-compiles sources inside controller/src/.
// External Library Manager dependency: LiquidCrystal I2C (Frank de Brabander v1.1.2).

#include <Arduino.h>
#include <string.h>

#include "bench_cli.h"
#include "hw_lcd.h"
#include "hw_uart_cam.h"
#include "src/chess/chess_ai_wrapper.h"
#include "src/chess/chess_rules_wrapper.h"
#include "src/fsm/game_fsm.h"
#include "src/motion/actuator.h"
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

const char* waypointOpName(chess_robot::WaypointOp op) {
  switch (op) {
    case chess_robot::WaypointOp::MOVE_XY:              return "MOVE_XY";
    case chess_robot::WaypointOp::SERVO_TRAVEL:         return "SERVO_TRAVEL";
    case chess_robot::WaypointOp::SERVO_PICKUP:         return "SERVO_PICKUP";
    case chess_robot::WaypointOp::SERVO_BASKET_RELEASE: return "SERVO_BASKET_RELEASE";
    case chess_robot::WaypointOp::MAGNET_ON:            return "MAGNET_ON";
    case chess_robot::WaypointOp::MAGNET_OFF:           return "MAGNET_OFF";
    case chess_robot::WaypointOp::WAIT_SETTLE:          return "WAIT_SETTLE";
  }
  return "UNKNOWN";
}

// Phase 2 harness actuator wrapper around MockActuator.
// Logs planned waypoints cleanly to USB Serial and holds GameFsm::EXECUTE via
// isBusy() until the operator moves the robot's piece by hand and presses MOVE
// (or enters 'mock_done'), keeping GameFsm completely untouched for Phase 3.
class Phase2BenchActuator : public chess_robot::IActuator {
 public:
  chess_robot::ActuatorStatus executePlan(const chess_robot::CalibrationConfig& cal,
                                          const chess_robot::WaypointPlan& plan) override {
    mock_.clearLog();
    return mock_.executePlan(cal, plan);
  }

  chess_robot::ActuatorStatus startPlan(const chess_robot::CalibrationConfig& cal,
                                        const chess_robot::WaypointPlan& plan,
                                        uint32_t /*now_ms*/) override {
    mock_.clearLog();
    const chess_robot::ActuatorStatus st = mock_.executePlan(cal, plan);
    if (st != chess_robot::ActuatorStatus::OK) {
      waiting_hand_move_ = false;
      return st;
    }

    Serial.printf("[MOCK_PLAN] Logged %lu planned waypoints (ZERO physical actuation):\n",
                  static_cast<unsigned long>(mock_.commandCount()));
    for (size_t i = 0; i < mock_.commandCount(); ++i) {
      const chess_robot::Waypoint& wp = mock_.at(i);
      if (wp.op == chess_robot::WaypointOp::MOVE_XY) {
        Serial.printf("  #%02u MOVE_XY (%.1f, %.1f) mm\n",
                      static_cast<unsigned>(i), wp.x_mm, wp.y_mm);
      } else if (wp.op == chess_robot::WaypointOp::WAIT_SETTLE) {
        Serial.printf("  #%02u WAIT_SETTLE %lu ms\n",
                      static_cast<unsigned>(i),
                      static_cast<unsigned long>(wp.duration_ms));
      } else {
        Serial.printf("  #%02u %s\n",
                      static_cast<unsigned>(i), waypointOpName(wp.op));
      }
    }

    waiting_hand_move_ = true;
    return chess_robot::ActuatorStatus::OK;
  }

  chess_robot::ActuatorStatus update(const chess_robot::CalibrationConfig& cal,
                                     uint32_t /*now_ms*/) override {
    if (!cal.isMotionPermitted()) {
      waiting_hand_move_ = false;
      mock_.emergencyStop();
      return chess_robot::ActuatorStatus::ERR_LOCKED_OUT;
    }
    return chess_robot::ActuatorStatus::OK;
  }

  bool isBusy() const override { return waiting_hand_move_; }

  bool isWaitingHandMove() const { return waiting_hand_move_; }

  void confirmHandMoveComplete() { waiting_hand_move_ = false; }

  chess_robot::ActuatorStatus moveXY(const chess_robot::CalibrationConfig& cal,
                                     double x_mm,
                                     double y_mm) override {
    return mock_.moveXY(cal, x_mm, y_mm);
  }

  chess_robot::ActuatorStatus setServo(const chess_robot::CalibrationConfig& cal,
                                       chess_robot::WaypointOp z_pose) override {
    return mock_.setServo(cal, z_pose);
  }

  chess_robot::ActuatorStatus setMagnet(const chess_robot::CalibrationConfig& cal,
                                        bool on) override {
    return mock_.setMagnet(cal, on);
  }

  chess_robot::ActuatorStatus waitSettle(const chess_robot::CalibrationConfig& cal,
                                         uint32_t ms) override {
    return mock_.waitSettle(cal, ms);
  }

  void emergencyStop() override {
    waiting_hand_move_ = false;
    mock_.emergencyStop();
  }

  void reset() {
    waiting_hand_move_ = false;
    mock_.clearLog();
  }

 private:
  chess_robot::MockActuator mock_;
  bool waiting_hand_move_ = false;
};

chess_robot::fsm::FsmConfig makePhase2FsmConfig() {
  chess_robot::fsm::FsmConfig cfg;
  cfg.human_initial_time_ms = 600000;  // 10 minutes
  cfg.park_settle_ms = 300;
  cfg.scan_timeout_ms = 5000;
  cfg.max_scan_retries = 2;
  cfg.min_confidence = 75;
  cfg.human_is_white = true;
  cfg.ai.difficulty = chess_robot::chess::AiDifficulty::EASY;
  cfg.ai.max_time_ms = 2000;
  cfg.ai.now_ms = &esp32NowMs;
  cfg.ai.watchdog_feed = &esp32WatchdogFeed;
  return cfg;
}

// Nominal Rev D CAD geometry used SOLELY for MockActuator waypoint logging
// after explicit 'mock_start'. Never applied at boot, reset, or reconnect.
chess_robot::CalibrationConfig makePhase2MockOnlyNominalCalibration() {
  chess_robot::CalibrationConfig cal;
  cal.valid = true;
  cal.has_pose_reference = true;
  cal.steps_per_mm_x = 5.0;  // Full step, 20T GT2, 1.8 deg nominal
  cal.steps_per_mm_y = 5.0;
  cal.dir_sign_x = 1;
  cal.dir_sign_y = 1;
  cal.max_speed_mm_s_x = 60.0;
  cal.max_speed_mm_s_y = 40.0;
  cal.accel_mm_s2_x = 200.0;
  cal.accel_mm_s2_y = 100.0;
  cal.min_x_mm = 0.0;
  cal.max_x_mm = 380.0;
  cal.min_y_mm = 0.0;
  cal.max_y_mm = 380.0;
  cal.a1_mm = {67.5, 107.5};
  cal.step_file_mm = {35.0, 0.0};
  cal.step_rank_mm = {0.0, 35.0};
  cal.park_mm = {20.0, 20.0};
  cal.basket_approach_mm = {312.5, 334.0};
  cal.basket_drop_mm = {365.0, 334.0};
  cal.servo_travel_us = 1000;
  cal.servo_pickup_us = 2000;
  cal.servo_basket_release_us = 1200;
  cal.pickup_settle_ms = 150;
  cal.release_settle_ms = 150;
  cal.max_magnet_on_ms = 5000;
  cal.magnet_cooldown_ms = 2000;
  return cal;
}

// Keep all large objects static/global (never on loop()'s stack).
chess_robot::CalibrationConfig g_calibration;  // Defaults to valid = false
Phase2BenchActuator            g_actuator;     // Phase 2: mocked waypoint logger only
chess_robot::fsm::GameFsm      g_fsm(g_calibration, g_actuator, makePhase2FsmConfig());

chess_robot::ui::ButtonDebouncer g_move_btn(kMoveDebounceMs, true);
chess_robot::ui::UiStateTracker  g_ui_tracker(true);
chess_robot::ui::LcdFormatter    g_lcd_fmt(chess_robot::ui::kDefaultLcdCols,
                                           chess_robot::ui::kDefaultLcdRows);

chess_robot::hw::HwLcd     g_lcd;
chess_robot::hw::HwUartCam g_cam;
chess_robot::hw::BenchCli  g_cli;

bool g_mock_game_active = false;
bool g_last_waiting_hand_move = false;
chess_robot::fsm::FsmState g_last_logged_state = chess_robot::fsm::FsmState::BOOT_SAFE;
uint32_t g_btn_press_count = 0;
uint32_t g_last_lcd_refresh_ms = 0;

void enforcePinsLockedSafe() {
  using namespace chess_robot::pins;
  digitalWrite(X_EN, STEPPER_EN_DISABLED);
  digitalWrite(Y_EN, STEPPER_EN_DISABLED);
  digitalWrite(RELAY, RELAY_IDLE);
  digitalWrite(X_STEP, LOW);
  digitalWrite(X_DIR, LOW);
  digitalWrite(Y_STEP, LOW);
  digitalWrite(Y_DIR, LOW);
  digitalWrite(MS1, LOW);
  digitalWrite(MS2, LOW);
  digitalWrite(MS3, LOW);
}

void initPinsSafe() {
  using namespace chess_robot::pins;

  // Set safe output levels BEFORE enabling output drivers to avoid glitches.
  enforcePinsLockedSafe();
  pinMode(X_EN, OUTPUT);
  pinMode(Y_EN, OUTPUT);
  pinMode(RELAY, OUTPUT);
  pinMode(X_STEP, OUTPUT);
  pinMode(X_DIR, OUTPUT);
  pinMode(Y_STEP, OUTPUT);
  pinMode(Y_DIR, OUTPUT);
  pinMode(MS1, OUTPUT);
  pinMode(MS2, OUTPUT);
  pinMode(MS3, OUTPUT);

  // Input-only GPIO34 with external R5 10 kOhm pull-up to 3.3 V; never use INPUT_PULLUP.
  pinMode(MOVE_BTN, INPUT);

  // PIN_SERVO (GPIO23) is intentionally NOT attached in Phase 2.
}

void printBootDiagnostics() {
  Serial.println();
  Serial.println("=== Chess Robot Controller (Rev D) — Phase 2 Step 4 ===");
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
  Serial.println("[BOOT] Type 'help' for bench commands or 'mock_start' for live mocked-motion play.");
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

  const bool waiting_hand = g_mock_game_active && g_actuator.isWaitingHandMove();
  const chess_robot::ui::LcdViewModel vm = g_ui_tracker.buildViewModel(g_fsm, waiting_hand);
  if (g_lcd_fmt.update(vm)) {
    g_lcd.render(g_lcd_fmt);
  }
}

void drainFsmOutgoingCommands() {
  char cmd[32];
  while (g_fsm.popOutgoingCommand(cmd, sizeof(cmd))) {
    const bool sent = g_cam.sendRawLine(cmd);
    size_t len = strlen(cmd);
    while (len > 0 && (cmd[len - 1] == '\n' || cmd[len - 1] == '\r')) {
      cmd[--len] = '\0';
    }
    if (sent) {
      Serial.printf("[TX -> CAM] %s\n", cmd);
    } else {
      Serial.printf("[CAM] Failed to send: %s\n", cmd);
    }
  }
}

void logFsmTransitionsIfChanged() {
  const chess_robot::fsm::FsmState st = g_fsm.state();
  if (st != g_last_logged_state) {
    Serial.printf("[FSM] %s -> %s | %s\n",
                  chess_robot::fsm::stateToString(g_last_logged_state),
                  chess_robot::fsm::stateToString(st),
                  g_fsm.prompt());
    g_last_logged_state = st;

    if (st == chess_robot::fsm::FsmState::MANUAL_ASSIST) {
      Serial.println("[HINT] Recovery: 'promo <q|r|b|n>', 'retry', or 'reconcile <commit|clear>'");
    } else if (st == chess_robot::fsm::FsmState::FAULT) {
      Serial.println("[HINT] Fault: 'reconcile <commit|clear>' or 'mock_stop'");
    } else if (st == chess_robot::fsm::FsmState::GAME_OVER) {
      Serial.println("[HINT] Game over: 'mock_stop' or 'mock_start' to play again.");
    }
  }

  const bool waiting_now = g_mock_game_active && g_actuator.isWaitingHandMove();
  if (waiting_now && !g_last_waiting_hand_move) {
    char robot_uci[6] = {};
    chess_robot::chess::formatMoveUci(g_fsm.pending().move, robot_uci);
    Serial.printf("[MOCK_GAME] Robot chose '%s'. Move piece by hand, clear hands, "
                  "then press MOVE button (or type 'mock_done').\n",
                  robot_uci);
  }
  g_last_waiting_hand_move = waiting_now;
}

bool cbIsMockActive() {
  return g_mock_game_active;
}

void cbMockStart(uint32_t now_ms) {
  enforcePinsLockedSafe();
  g_calibration = makePhase2MockOnlyNominalCalibration();
  Serial.println("[MOCK_GAME] Nominal CAD geometry loaded for MockActuator ONLY — "
                 "ZERO physical motor/servo/relay outputs driven.");

  g_actuator.reset();
  g_fsm.reset();
  g_ui_tracker.reset(true);
  g_mock_game_active = true;
  g_last_waiting_hand_move = false;
  g_last_logged_state = g_fsm.state();

  // Advance BOOT_SAFE -> NEED_REFERENCE.
  g_fsm.tick(now_ms);
  if (g_cam.hasSeenReady()) {
    g_fsm.onCameraLine("READY,1", 7, now_ms);
  } else {
    g_fsm.requestCameraHandshake();
  }
  if (!g_fsm.confirmReference(now_ms)) {
    Serial.println("[MOCK_GAME] Could not queue initial VERIFY_SETUP scan.");
  }
  drainFsmOutgoingCommands();
  logFsmTransitionsIfChanged();
  refreshLcd(now_ms, true);
}

void cbMockStop() {
  g_mock_game_active = false;
  g_last_waiting_hand_move = false;
  g_calibration = chess_robot::CalibrationConfig{};  // valid = false
  g_actuator.emergencyStop();
  g_fsm.reset();
  g_ui_tracker.reset(true);
  g_last_logged_state = g_fsm.state();
  enforcePinsLockedSafe();
  Serial.println("[MOCK_GAME] Stopped. calibration.valid=false (ACTUATION LOCKED OUT).");
  refreshLcd(static_cast<uint32_t>(millis()), true);
}

void cbConfirmSetup(uint32_t now_ms) {
  if (!g_mock_game_active) {
    Serial.println("[CLI] Not in mock game. Run 'mock_start' first.");
    return;
  }
  if (g_fsm.state() == chess_robot::fsm::FsmState::FAULT && !g_fsm.pending().active) {
    g_fsm.clearFaultToNeedReference();
  }
  if (g_fsm.confirmReference(now_ms)) {
    drainFsmOutgoingCommands();
    logFsmTransitionsIfChanged();
    refreshLcd(now_ms, true);
  } else {
    Serial.printf("[CLI] confirm ignored in state %s.\n",
                  chess_robot::fsm::stateToString(g_fsm.state()));
  }
}

void cbConfirmHandMove(uint32_t now_ms) {
  if (!g_mock_game_active) {
    Serial.println("[CLI] Not in mock game. Run 'mock_start' first.");
    return;
  }
  if (!g_actuator.isWaitingHandMove()) {
    Serial.printf("[CLI] Not waiting for a mocked robot hand move (state=%s).\n",
                  chess_robot::fsm::stateToString(g_fsm.state()));
    return;
  }
  g_actuator.confirmHandMoveComplete();
  g_last_waiting_hand_move = false;
  Serial.println("[MOCK_GAME] Hand move confirmed -> PARK -> VERIFY_REPLY scan...");
  refreshLcd(now_ms, true);
}

void cbSubmitPromo(char piece, uint32_t now_ms) {
  if (!g_mock_game_active) {
    Serial.println("[CLI] Not in mock game. Run 'mock_start' first.");
    return;
  }
  if (g_fsm.submitPromotionChoice(piece, now_ms)) {
    Serial.printf("[MOCK_GAME] Promotion '%c' submitted.\n", piece);
    logFsmTransitionsIfChanged();
    refreshLcd(now_ms, true);
  } else {
    Serial.printf("[CLI] promo ignored in state %s.\n",
                  chess_robot::fsm::stateToString(g_fsm.state()));
  }
}

void cbRetryAction(uint32_t now_ms) {
  if (!g_mock_game_active) {
    Serial.println("[CLI] Not in mock game. Run 'mock_start' first.");
    return;
  }
  if (g_fsm.isWaitingRobotPromotionSwap()) {
    if (g_fsm.confirmRobotPromotionSwap(now_ms)) {
      Serial.println("[MOCK_GAME] Robot promotion swap confirmed.");
      logFsmTransitionsIfChanged();
      refreshLcd(now_ms, true);
      return;
    }
  }
  if (g_fsm.retryVerifyReply(now_ms)) {
    drainFsmOutgoingCommands();
    logFsmTransitionsIfChanged();
    refreshLcd(now_ms, true);
  } else if (g_fsm.state() == chess_robot::fsm::FsmState::NEED_REFERENCE) {
    cbConfirmSetup(now_ms);
  } else {
    Serial.printf("[CLI] retry ignored in state %s.\n",
                  chess_robot::fsm::stateToString(g_fsm.state()));
  }
}

void cbReconcile(bool commit_pending, uint32_t now_ms) {
  if (!g_mock_game_active) {
    Serial.println("[CLI] Not in mock game. Run 'mock_start' first.");
    return;
  }
  if (g_fsm.reconcilePending(commit_pending, now_ms)) {
    Serial.printf("[MOCK_GAME] Reconciled pending (%s).\n",
                  commit_pending ? "COMMIT" : "CLEAR");
    logFsmTransitionsIfChanged();
    refreshLcd(now_ms, true);
  } else if (!commit_pending && g_fsm.clearFaultToNeedReference()) {
    Serial.println("[MOCK_GAME] Fault cleared -> NEED_REFERENCE.");
    logFsmTransitionsIfChanged();
    refreshLcd(now_ms, true);
  } else {
    Serial.printf("[CLI] reconcile ignored in state %s (pending=%s).\n",
                  chess_robot::fsm::stateToString(g_fsm.state()),
                  g_fsm.pending().active ? "true" : "false");
  }
}

void cbPrintGameStatus() {
  Serial.printf("[STATUS] FSM: state=%s last_move=%s pending=%s waiting_hand=%s cam_ready=%s\n",
                chess_robot::fsm::stateToString(g_fsm.state()),
                (g_fsm.lastMoveUci()[0] != '\0') ? g_fsm.lastMoveUci() : "-",
                g_fsm.pending().active ? "true" : "false",
                (g_mock_game_active && g_actuator.isWaitingHandMove()) ? "true" : "false",
                g_fsm.isCameraReady() ? "true" : "false");
  Serial.printf("[STATUS] PROMPT: %s\n", g_fsm.prompt());
}

void logCameraFrame(const char* line, size_t len, bool oversized, uint32_t now_ms) {
  if (oversized) {
    Serial.println("[RX <- CAM] ERR_OVERSIZED (>128 bytes discarded)");
    return;
  }

  Serial.printf("[RX <- CAM] %s\n", line);

  if (g_mock_game_active) {
    const chess_robot::protocol::ParseStatus st =
        g_fsm.onCameraLine(line, len, now_ms);
    if (st != chess_robot::protocol::ParseStatus::OK) {
      Serial.printf("[CAM] parse=%s\n", chess_robot::protocol::statusToString(st));
    }
    return;
  }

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

void handleMoveButtonPress(uint32_t now_ms) {
  ++g_btn_press_count;
  Serial.printf("[BTN] MOVE pressed at t=%lu ms (count=%lu)\n",
                static_cast<unsigned long>(now_ms),
                static_cast<unsigned long>(g_btn_press_count));

  if (!g_mock_game_active) {
    return;
  }

  if (g_actuator.isWaitingHandMove()) {
    cbConfirmHandMove(now_ms);
    return;
  }

  const chess_robot::fsm::FsmState st = g_fsm.state();
  if (st == chess_robot::fsm::FsmState::NEED_REFERENCE) {
    cbConfirmSetup(now_ms);
  } else if (st == chess_robot::fsm::FsmState::HUMAN_TURN ||
             st == chess_robot::fsm::FsmState::CORRECT) {
    if (g_fsm.onMoveButtonPressed(now_ms)) {
      drainFsmOutgoingCommands();
      logFsmTransitionsIfChanged();
      refreshLcd(now_ms, true);
    }
  } else {
    Serial.printf("[BTN] Ignored while FSM is busy (%s)\n",
                  chess_robot::fsm::stateToString(st));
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

  chess_robot::hw::MockGameCallbacks callbacks;
  callbacks.is_active = &cbIsMockActive;
  callbacks.start_mock = &cbMockStart;
  callbacks.stop_mock = &cbMockStop;
  callbacks.confirm_setup = &cbConfirmSetup;
  callbacks.confirm_hand_move = &cbConfirmHandMove;
  callbacks.submit_promo = &cbSubmitPromo;
  callbacks.retry_action = &cbRetryAction;
  callbacks.reconcile = &cbReconcile;
  callbacks.print_game_status = &cbPrintGameStatus;

  g_cli.begin(&g_lcd, &g_lcd_fmt, &g_cam, &g_move_btn,
              &g_btn_press_count, &g_calibration, &callbacks);

  printBootDiagnostics();
  refreshLcd(static_cast<uint32_t>(millis()), true);
}

void loop() {
  const uint32_t now_ms = static_cast<uint32_t>(millis());

  // 1. Non-blocking MOVE button debounce (GPIO 34, active-LOW, external 10 kOhm pull-up).
  if (g_move_btn.updateRawLevel(digitalRead(chess_robot::pins::MOVE_BTN) != LOW, now_ms)) {
    handleMoveButtonPress(now_ms);
  }

  // 2. Non-blocking UART2 camera receive (discards ROM boot chatter before READY,1).
  char cam_line[chess_robot::protocol::kMaxLineLen + 1];
  size_t cam_len = 0;
  bool cam_oversized = false;
  while (g_cam.pollLine(cam_line, sizeof(cam_line), cam_len, cam_oversized)) {
    logCameraFrame(cam_line, cam_len, cam_oversized, now_ms);
    if (!g_mock_game_active) {
      g_cli.onCameraMessage(cam_line, cam_len, cam_oversized);
    }
  }

  // 3. Advance GameFsm when in explicit Phase 2 mocked-motion gameplay.
  if (g_mock_game_active) {
    g_fsm.tick(now_ms);
    drainFsmOutgoingCommands();
    logFsmTransitionsIfChanged();
  }

  // 4. Non-blocking USB Serial CLI + bounded relay auto-off + scan timeout.
  g_cli.update(now_ms);

  // 5. Graceful LCD disconnect/reconnect handling.
  g_lcd.serviceReconnect(now_ms, g_lcd_fmt);
  if (g_lcd.takeDisconnectNotice()) {
    Serial.println("[LCD] Disconnected mid-run — switching to graceful no-op.");
  }
  if (g_lcd.takeReconnectNotice()) {
    Serial.printf("[LCD] Reconnected at 0x%02X.\n",
                  static_cast<unsigned>(g_lcd.detectedAddress()));
  }

  // 6. Diff-only LCD updates (zero I2C writes unless displayed text changed).
  refreshLcd(now_ms, false);
}
