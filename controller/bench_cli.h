#ifndef CHESS_ROBOT_BENCH_CLI_H
#define CHESS_ROBOT_BENCH_CLI_H

#include <stddef.h>
#include <stdint.h>

#include "hw_lcd.h"
#include "hw_uart_cam.h"
#include "src/motion/calibration.h"
#include "src/ui/button_debouncer.h"
#include "src/ui/lcd_formatter.h"

namespace chess_robot {
namespace hw {

// Plain function-pointer callbacks (zero std::function, zero heap allocation)
// connecting the Phase 2 bench CLI to controller.ino's mocked-motion harness.
struct MockGameCallbacks {
  bool (*is_active)() = nullptr;
  void (*start_mock)(uint32_t now_ms) = nullptr;
  void (*stop_mock)() = nullptr;
  void (*confirm_setup)(uint32_t now_ms) = nullptr;
  void (*confirm_hand_move)(uint32_t now_ms) = nullptr;
  void (*submit_promo)(char piece, uint32_t now_ms) = nullptr;
  void (*retry_action)(uint32_t now_ms) = nullptr;
  void (*reconcile)(bool commit_pending, uint32_t now_ms) = nullptr;
  void (*print_game_status)() = nullptr;
};

// Non-blocking, heap-free USB Serial CLI for Phase 2 bench bring-up and
// live mocked-motion gameplay.
// Bench commands:     help, status, i2c_scan, btn_status, lcd_test,
//                     cam_ping, cam_scan [id], relay_test, stop
// Mock-game commands: mock_start, mock_done, mock_stop, confirm,
//                     promo <q|r|b|n>, retry, reconcile <commit|clear>
class BenchCli {
 public:
  static constexpr size_t   kMaxCmdLen          = 96;
  static constexpr uint32_t kRelayPulseMs       = 500;
  static constexpr uint32_t kBenchScanTimeoutMs = 5000;

  void begin(HwLcd* lcd,
             ui::LcdFormatter* lcd_fmt,
             HwUartCam* cam,
             const ui::ButtonDebouncer* move_btn,
             const uint32_t* btn_press_count,
             const CalibrationConfig* cal,
             const MockGameCallbacks* game_cb = nullptr);

  // Polls USB Serial non-blockingly and services bounded relay & scan timers.
  void update(uint32_t now_ms);

  // Notifies the CLI of an incoming camera line so pending cam_scan timeouts clear.
  void onCameraMessage(const char* line, size_t len, bool oversized);

 private:
  bool isMockActive() const;
  void executeLine(char* line, uint32_t now_ms);
  void printHelp();
  void printStatus();
  void cmdI2cScan();
  void cmdBtnStatus();
  void cmdLcdTest(uint32_t now_ms);
  void cmdCamPing();
  void cmdCamScan(const char* arg, uint32_t now_ms);
  void cmdRelayTest(uint32_t now_ms);
  void cmdStop();
  void cmdPromo(const char* arg, uint32_t now_ms);
  void cmdReconcile(const char* arg, uint32_t now_ms);

  HwLcd* lcd_ = nullptr;
  ui::LcdFormatter* lcd_fmt_ = nullptr;
  HwUartCam* cam_ = nullptr;
  const ui::ButtonDebouncer* move_btn_ = nullptr;
  const uint32_t* btn_press_count_ = nullptr;
  const CalibrationConfig* cal_ = nullptr;
  MockGameCallbacks game_cb_ = {};

  char rx_buf_[kMaxCmdLen] = {};
  size_t rx_len_ = 0;
  bool rx_overflow_ = false;

  bool relay_pulse_active_ = false;
  uint32_t relay_pulse_start_ms_ = 0;

  uint32_t next_bench_scan_id_ = 100;
  bool bench_scan_pending_ = false;
  uint32_t pending_bench_scan_id_ = 0;
  uint32_t bench_scan_sent_ms_ = 0;
};

}  // namespace hw
}  // namespace chess_robot

#endif  // CHESS_ROBOT_BENCH_CLI_H
