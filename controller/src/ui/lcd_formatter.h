#ifndef CHESS_ROBOT_UI_LCD_FORMATTER_H
#define CHESS_ROBOT_UI_LCD_FORMATTER_H

#include <stddef.h>
#include <stdint.h>

#include "../fsm/game_fsm.h"

namespace chess_robot {
namespace ui {

constexpr uint8_t kDefaultLcdCols = 16;
constexpr uint8_t kDefaultLcdRows = 2;
constexpr uint8_t kMaxLcdCols     = 20;
constexpr uint8_t kMaxLcdRows     = 4;

// Formats remaining milliseconds into exact 5-char "MM:SS" + '\0' using
// overflow-safe ceiling seconds (1..1000 ms -> "00:01", 0 ms -> "00:00"),
// clamped at "99:59".
void formatClockMmSs(uint32_t remaining_ms, char out[6]);

// Flat, heap-free view model rendered by LcdFormatter.
struct LcdViewModel {
  fsm::FsmState state = fsm::FsmState::BOOT_SAFE;
  fsm::FaultReason fault = fsm::FaultReason::NONE;
  fsm::GameOverReason game_over = fsm::GameOverReason::NONE;
  uint32_t human_remaining_ms = 0;
  bool clock_running = false;
  bool camera_ready = false;
  bool basket_near_full = false;
  bool waiting_mock_hand_move = false;
  char last_human_uci[6] = {};
  char last_robot_uci[6] = {};
  char status_detail[21] = {};
};

// Tracks last human and robot UCI moves cleanly alongside GameFsm without
// mutating GameFsm internals.
class UiStateTracker {
 public:
  explicit UiStateTracker(bool human_is_white = true);

  void reset(bool human_is_white = true);

  LcdViewModel buildViewModel(const fsm::GameFsm& fsm,
                              bool waiting_mock_hand_move = false);

  const char* lastHumanUci() const { return last_human_uci_; }
  const char* lastRobotUci() const { return last_robot_uci_; }

 private:
  bool human_is_white_ = true;
  char last_human_uci_[6] = {};
  char last_robot_uci_[6] = {};
};

// Fixed-buffer LCD screen formatter with per-line diff tracking.
// Pure C++17 — zero <Arduino.h>, zero String, zero heap allocation.
class LcdFormatter {
 public:
  explicit LcdFormatter(uint8_t cols = kDefaultLcdCols,
                        uint8_t rows = kDefaultLcdRows);

  // Formats `vm` into internal fixed buffers and marks rows whose text changed
  // since the last commit() (or all rows if unrendered/invalidated).
  // Returns true if any row is dirty.
  bool update(const LcdViewModel& vm);

  // Marks the current formatted lines as written to the display.
  void commit();

  // Forces all active rows dirty on the next update() (e.g. LCD reconnect).
  void invalidate();

  uint8_t cols() const { return cols_; }
  uint8_t rows() const { return rows_; }

  bool isRowDirty(uint8_t row) const {
    return row < rows_ ? dirty_[row] : false;
  }

  bool anyDirty() const;

  const char* line(uint8_t row) const {
    return row < rows_ ? curr_lines_[row] : "";
  }

 private:
  uint8_t cols_ = kDefaultLcdCols;
  uint8_t rows_ = kDefaultLcdRows;
  bool has_rendered_ = false;
  bool dirty_[kMaxLcdRows] = {};
  char curr_lines_[kMaxLcdRows][kMaxLcdCols + 1] = {};
  char prev_lines_[kMaxLcdRows][kMaxLcdCols + 1] = {};
};

}  // namespace ui
}  // namespace chess_robot

#endif  // CHESS_ROBOT_UI_LCD_FORMATTER_H
