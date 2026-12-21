#include "lcd_formatter.h"

#include <stdio.h>
#include <string.h>

#include "../chess/chess_rules_wrapper.h"

namespace chess_robot {
namespace ui {
namespace {

void copyPadded(char* dst, size_t cols, const char* src) {
  size_t i = 0;
  if (src != nullptr) {
    while (i < cols && src[i] != '\0') {
      dst[i] = src[i];
      ++i;
    }
  }
  while (i < cols) {
    dst[i] = ' ';
    ++i;
  }
  dst[cols] = '\0';
}

void copySafe(char* dst, size_t cap, const char* src) {
  if (cap == 0) {
    return;
  }
  if (src == nullptr) {
    dst[0] = '\0';
    return;
  }
  size_t i = 0;
  while (i + 1 < cap && src[i] != '\0') {
    dst[i] = src[i];
    ++i;
  }
  dst[i] = '\0';
}

const char* stateTag(fsm::FsmState state) {
  switch (state) {
    case fsm::FsmState::BOOT_SAFE:      return "BOOT_SAFE";
    case fsm::FsmState::NEED_REFERENCE: return "NEED_REF";
    case fsm::FsmState::VERIFY_SETUP:   return "VER_SETUP";
    case fsm::FsmState::HUMAN_TURN:     return "HUMAN_TURN";
    case fsm::FsmState::OBSERVE:        return "OBSERVE";
    case fsm::FsmState::VALIDATE:       return "VALIDATE";
    case fsm::FsmState::THINK:          return "THINK";
    case fsm::FsmState::PLAN:           return "PLAN";
    case fsm::FsmState::EXECUTE:        return "EXECUTE";
    case fsm::FsmState::PARK:           return "PARK";
    case fsm::FsmState::VERIFY_REPLY:   return "VER_REPLY";
    case fsm::FsmState::CORRECT:        return "CORRECT";
    case fsm::FsmState::MANUAL_ASSIST:  return "ASSIST";
    case fsm::FsmState::FAULT:          return "FAULT";
    case fsm::FsmState::GAME_OVER:      return "GAME_OVER";
  }
  return "UNKNOWN";
}

void formatHeaderLine(char* dst, size_t cols, const LcdViewModel& vm) {
  char clock_str[6];
  formatClockMmSs(vm.human_remaining_ms, clock_str);

  const char* tag = stateTag(vm.state);
  char buf[kMaxLcdCols + 1];
  memset(buf, ' ', cols);
  buf[cols] = '\0';

  const size_t clock_len = 5;
  const size_t tag_max = (cols > clock_len + 1) ? (cols - clock_len - 1) : 0;
  const size_t tag_len = strlen(tag);
  const size_t copy_tag = (tag_len < tag_max) ? tag_len : tag_max;
  if (copy_tag > 0) {
    memcpy(buf, tag, copy_tag);
  }
  if (cols >= clock_len) {
    memcpy(buf + (cols - clock_len), clock_str, clock_len);
  }
  memcpy(dst, buf, cols + 1);
}

void formatMovesString(char* tmp, size_t tmp_cap, const LcdViewModel& vm) {
  const char* h = (vm.last_human_uci[0] != '\0') ? vm.last_human_uci : "----";
  const char* r = (vm.last_robot_uci[0] != '\0') ? vm.last_robot_uci : "----";
  snprintf(tmp, tmp_cap, "H:%s R:%s", h, r);
}

void formatPromptText(char* tmp,
                      size_t tmp_cap,
                      const LcdViewModel& vm,
                      bool is_wide) {
  if (vm.waiting_mock_hand_move) {
    const char* r = (vm.last_robot_uci[0] != '\0') ? vm.last_robot_uci : "----";
    if (is_wide) {
      snprintf(tmp, tmp_cap, "DO %s -> PRESS BTN", r);
    } else if (strlen(r) <= 4) {
      snprintf(tmp, tmp_cap, "DO %s  ->MOVE", r);
    } else {
      snprintf(tmp, tmp_cap, "DO %s ->MOVE", r);
    }
    return;
  }

  switch (vm.state) {
    case fsm::FsmState::BOOT_SAFE:
      snprintf(tmp, tmp_cap, "LOCKED (NO CAL)");
      return;

    case fsm::FsmState::NEED_REFERENCE:
      if (vm.fault == fsm::FaultReason::CAMERA_TIMEOUT) {
        snprintf(tmp, tmp_cap, "ERR: CAM TIMEOUT");
      } else if (vm.fault == fsm::FaultReason::LOW_CONFIDENCE) {
        snprintf(tmp, tmp_cap, "ERR: LOW CONF");
      } else if (vm.fault == fsm::FaultReason::CAMERA_ERROR) {
        snprintf(tmp, tmp_cap, "ERR: CAM ERROR");
      } else if (!vm.camera_ready) {
        snprintf(tmp, tmp_cap, "WAIT CAMERA...");
      } else {
        snprintf(tmp, tmp_cap, "CONFIRM SETUP");
      }
      return;

    case fsm::FsmState::VERIFY_SETUP:
      snprintf(tmp, tmp_cap, "SCANNING BOARD..");
      return;

    case fsm::FsmState::HUMAN_TURN:
      if (!is_wide &&
          (vm.last_human_uci[0] != '\0' || vm.last_robot_uci[0] != '\0')) {
        formatMovesString(tmp, tmp_cap, vm);
      } else if (vm.basket_near_full) {
        snprintf(tmp, tmp_cap, "CLEAR BASKET!");
      } else {
        snprintf(tmp, tmp_cap, "YOUR MOVE ->BTN");
      }
      return;

    case fsm::FsmState::OBSERVE:
      snprintf(tmp, tmp_cap, "SCANNING CAM...");
      return;

    case fsm::FsmState::VALIDATE:
      snprintf(tmp, tmp_cap, "CHECKING MOVE...");
      return;

    case fsm::FsmState::THINK:
      snprintf(tmp, tmp_cap, "AI THINKING...");
      return;

    case fsm::FsmState::PLAN:
    case fsm::FsmState::EXECUTE:
    case fsm::FsmState::PARK:
    case fsm::FsmState::VERIFY_REPLY:
      if (!is_wide &&
          vm.last_human_uci[0] != '\0' && vm.last_robot_uci[0] != '\0') {
        formatMovesString(tmp, tmp_cap, vm);
      } else if (!is_wide && vm.last_robot_uci[0] != '\0') {
        snprintf(tmp, tmp_cap, "ROBOT: %s", vm.last_robot_uci);
      } else {
        snprintf(tmp, tmp_cap, "RUNNING MOVE...");
      }
      return;

    case fsm::FsmState::CORRECT:
      if (vm.fault == fsm::FaultReason::CAMERA_TIMEOUT) {
        snprintf(tmp, tmp_cap, "ERR: CAM TIMEOUT");
      } else if (vm.fault == fsm::FaultReason::LOW_CONFIDENCE) {
        snprintf(tmp, tmp_cap, "ERR: LOW CONF");
      } else if (vm.fault == fsm::FaultReason::CAMERA_ERROR) {
        if (strstr(vm.status_detail, "UNKNOWN") != nullptr) {
          snprintf(tmp, tmp_cap, "ERR: UNCLEAR (?)");
        } else {
          snprintf(tmp, tmp_cap, "ERR: CAM FAIL");
        }
      } else {
        snprintf(tmp, tmp_cap, "ILLEGAL/RETRY");
      }
      return;

    case fsm::FsmState::MANUAL_ASSIST:
      if (vm.fault == fsm::FaultReason::AWAITING_PROMOTION) {
        snprintf(tmp, tmp_cap, "PROMO: Q/R/B/N");
      } else if (vm.fault == fsm::FaultReason::AWAITING_ROBOT_PROMOTION_SWAP) {
        snprintf(tmp, tmp_cap, "SWAP ROBOT QUEEN");
      } else if (vm.fault == fsm::FaultReason::VERIFY_MISMATCH) {
        snprintf(tmp, tmp_cap, "REPLY MISMATCH");
      } else if (vm.fault == fsm::FaultReason::CAMERA_TIMEOUT) {
        snprintf(tmp, tmp_cap, "ERR: CAM TIMEOUT");
      } else {
        snprintf(tmp, tmp_cap, "MANUAL ASSIST");
      }
      return;

    case fsm::FsmState::FAULT:
      if (vm.fault == fsm::FaultReason::INVALID_CALIBRATION) {
        snprintf(tmp, tmp_cap, "ERR: NO CALIB");
      } else if (vm.fault == fsm::FaultReason::PLAN_FAILED) {
        snprintf(tmp, tmp_cap, "ERR: PLAN FAIL");
      } else if (vm.fault == fsm::FaultReason::ACTUATOR_FAILED) {
        snprintf(tmp, tmp_cap, "ERR: ACTUATOR");
      } else if (vm.fault == fsm::FaultReason::CAMERA_TIMEOUT) {
        snprintf(tmp, tmp_cap, "ERR: CAM TIMEOUT");
      } else {
        snprintf(tmp, tmp_cap, "FAULT: SEE SER");
      }
      return;

    case fsm::FsmState::GAME_OVER:
      switch (vm.game_over) {
        case fsm::GameOverReason::CHECKMATE:
          snprintf(tmp, tmp_cap, "CHECKMATE!");
          return;
        case fsm::GameOverReason::STALEMATE:
          snprintf(tmp, tmp_cap, "STALEMATE");
          return;
        case fsm::GameOverReason::DRAW_50_MOVE:
          snprintf(tmp, tmp_cap, "DRAW: 50-MOVE");
          return;
        case fsm::GameOverReason::DRAW_INSUFFICIENT_MATERIAL:
          snprintf(tmp, tmp_cap, "DRAW: INSUFF MAT");
          return;
        case fsm::GameOverReason::DRAW_REPETITION:
          snprintf(tmp, tmp_cap, "DRAW: 3-FOLD REP");
          return;
        case fsm::GameOverReason::HUMAN_TIMEOUT:
          snprintf(tmp, tmp_cap, "TIME EXPIRED!");
          return;
        case fsm::GameOverReason::NONE:
          break;
      }
      snprintf(tmp, tmp_cap, "GAME OVER");
      return;
  }
  if (tmp_cap > 0) {
    tmp[0] = '\0';
  }
}

void formatTelemetryText(char* tmp, size_t tmp_cap, const LcdViewModel& vm) {
  if (vm.basket_near_full) {
    snprintf(tmp, tmp_cap, "BASKET NEAR FULL!");
    return;
  }
  const char* cam = vm.camera_ready ? "CAM:OK  " : "CAM:WAIT";
  const char* clk = vm.clock_running ? "CLK:RUN" : "CLK:OFF";
  snprintf(tmp, tmp_cap, "%s %s", cam, clk);
}

}  // namespace

void formatClockMmSs(uint32_t remaining_ms, char out[6]) {
  uint32_t total_sec = 0;
  if (remaining_ms > 0) {
    total_sec = 1U + (remaining_ms - 1U) / 1000U;
  }
  constexpr uint32_t kMaxDisplaySec = 99U * 60U + 59U;
  if (total_sec > kMaxDisplaySec) {
    total_sec = kMaxDisplaySec;
  }
  const unsigned mins = static_cast<unsigned>(total_sec / 60U);
  const unsigned secs = static_cast<unsigned>(total_sec % 60U);
  snprintf(out, 6, "%02u:%02u", mins, secs);
}

UiStateTracker::UiStateTracker(bool human_is_white) {
  reset(human_is_white);
}

void UiStateTracker::reset(bool human_is_white) {
  human_is_white_ = human_is_white;
  last_human_uci_[0] = '\0';
  last_robot_uci_[0] = '\0';
}

LcdViewModel UiStateTracker::buildViewModel(const fsm::GameFsm& fsm,
                                            bool waiting_mock_hand_move) {
  const char* last_uci = fsm.lastMoveUci();
  const fsm::PendingTransaction& pending = fsm.pending();

  if (last_uci[0] == '\0' && !pending.active) {
    last_human_uci_[0] = '\0';
    last_robot_uci_[0] = '\0';
  } else if (last_uci[0] != '\0') {
    if (fsm.confirmedBoard().WhiteToPlay() != human_is_white_) {
      copySafe(last_human_uci_, sizeof(last_human_uci_), last_uci);
    } else {
      copySafe(last_robot_uci_, sizeof(last_robot_uci_), last_uci);
    }
  }

  const fsm::FsmState st = fsm.state();
  const bool show_pending_move =
      (st == fsm::FsmState::PLAN || st == fsm::FsmState::EXECUTE ||
       st == fsm::FsmState::PARK || st == fsm::FsmState::VERIFY_REPLY ||
       pending.active);
  if (show_pending_move && pending.move.src != pending.move.dst) {
    chess::formatMoveUci(pending.move, last_robot_uci_);
  }

  LcdViewModel vm;
  vm.state = st;
  vm.fault = fsm.lastFault();
  vm.game_over = fsm.gameOverReason();
  vm.human_remaining_ms = fsm.humanRemainingMs();
  vm.clock_running = fsm.isHumanClockRunning();
  vm.camera_ready = fsm.isCameraReady();
  vm.basket_near_full = fsm.isBasketNearFull();
  vm.waiting_mock_hand_move = waiting_mock_hand_move;
  copySafe(vm.last_human_uci, sizeof(vm.last_human_uci), last_human_uci_);
  copySafe(vm.last_robot_uci, sizeof(vm.last_robot_uci), last_robot_uci_);

  if (st == fsm::FsmState::CORRECT || st == fsm::FsmState::MANUAL_ASSIST ||
      st == fsm::FsmState::NEED_REFERENCE) {
    copySafe(vm.status_detail, sizeof(vm.status_detail),
             fsm.latestScan().error_reason);
  }

  return vm;
}

LcdFormatter::LcdFormatter(uint8_t cols, uint8_t rows) {
  if (cols < 1) {
    cols_ = 1;
  } else if (cols > kMaxLcdCols) {
    cols_ = kMaxLcdCols;
  } else {
    cols_ = cols;
  }

  if (rows < 1) {
    rows_ = 1;
  } else if (rows > kMaxLcdRows) {
    rows_ = kMaxLcdRows;
  } else {
    rows_ = rows;
  }

  invalidate();
}

bool LcdFormatter::update(const LcdViewModel& vm) {
  char tmp[48];
  const bool is_wide = (rows_ >= 4 && cols_ >= 20);

  formatHeaderLine(curr_lines_[0], cols_, vm);

  if (rows_ >= 4) {
    formatMovesString(tmp, sizeof(tmp), vm);
    copyPadded(curr_lines_[1], cols_, tmp);

    formatPromptText(tmp, sizeof(tmp), vm, is_wide);
    copyPadded(curr_lines_[2], cols_, tmp);

    formatTelemetryText(tmp, sizeof(tmp), vm);
    copyPadded(curr_lines_[3], cols_, tmp);
  } else {
    if (rows_ >= 2) {
      formatPromptText(tmp, sizeof(tmp), vm, false);
      copyPadded(curr_lines_[1], cols_, tmp);
    }
    if (rows_ >= 3) {
      formatTelemetryText(tmp, sizeof(tmp), vm);
      copyPadded(curr_lines_[2], cols_, tmp);
    }
  }

  bool any = false;
  for (uint8_t r = 0; r < rows_; ++r) {
    if (!has_rendered_ || strcmp(curr_lines_[r], prev_lines_[r]) != 0) {
      dirty_[r] = true;
      any = true;
    } else {
      dirty_[r] = false;
    }
  }
  return any;
}

void LcdFormatter::commit() {
  for (uint8_t r = 0; r < rows_; ++r) {
    memcpy(prev_lines_[r], curr_lines_[r], cols_ + 1);
    dirty_[r] = false;
  }
  has_rendered_ = true;
}

void LcdFormatter::invalidate() {
  has_rendered_ = false;
  for (uint8_t r = 0; r < kMaxLcdRows; ++r) {
    dirty_[r] = (r < rows_);
  }
}

bool LcdFormatter::anyDirty() const {
  for (uint8_t r = 0; r < rows_; ++r) {
    if (dirty_[r]) {
      return true;
    }
  }
  return false;
}

}  // namespace ui
}  // namespace chess_robot
