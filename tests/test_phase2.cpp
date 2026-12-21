#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "chess/chess_rules_wrapper.h"
#include "fsm/game_fsm.h"
#include "motion/calibration.h"
#include "motion/mock_actuator.h"
#include "shared/protocol.h"
#include "ui/button_debouncer.h"
#include "ui/lcd_formatter.h"
#include "vision/color_classifier.h"
#include "vision/homography.h"
#include "vision/vision_config.h"

namespace {

int g_tests_run = 0;
int g_tests_failed = 0;

#define CHECK(expr)                                                          \
  do {                                                                       \
    ++g_tests_run;                                                           \
    if (!(expr)) {                                                           \
      ++g_tests_failed;                                                      \
      std::printf("[FAIL] %s:%d: %s\n", __FILE__, __LINE__, #expr);          \
      return false;                                                          \
    }                                                                        \
  } while (0)

chess_robot::CalibrationConfig makeTestOnlyValidCalibration() {
  chess_robot::CalibrationConfig cal;
  cal.valid = true;
  cal.has_pose_reference = true;
  cal.steps_per_mm_x = 5.0;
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

bool readFileBytes(const char* path, unsigned char*& out_buf, size_t& out_len) {
  out_buf = nullptr;
  out_len = 0;
  FILE* fp = std::fopen(path, "rb");
  if (fp == nullptr) {
    return false;
  }
  if (std::fseek(fp, 0, SEEK_END) != 0) {
    std::fclose(fp);
    return false;
  }
  const long sz = std::ftell(fp);
  if (sz < 0) {
    std::fclose(fp);
    return false;
  }
  std::rewind(fp);
  unsigned char* buf = static_cast<unsigned char*>(std::malloc(static_cast<size_t>(sz) + 1));
  if (buf == nullptr) {
    std::fclose(fp);
    return false;
  }
  const size_t nread = std::fread(buf, 1, static_cast<size_t>(sz), fp);
  std::fclose(fp);
  if (nread != static_cast<size_t>(sz)) {
    std::free(buf);
    return false;
  }
  out_buf = buf;
  out_len = nread;
  return true;
}

bool testButtonDebouncer() {
  using chess_robot::ui::ButtonDebouncer;

  // Active-LOW button held LOW at boot must NOT emit a phantom press.
  ButtonDebouncer btn(40, true);
  btn.reset(false, 0);
  CHECK(btn.isPressed());
  CHECK(!btn.isArmed());
  CHECK(!btn.updateRawLevel(false, 50));
  CHECK(!btn.updateRawLevel(false, 200));

  // Release too briefly (<40 ms) does not rearm.
  CHECK(!btn.updateRawLevel(true, 210));
  CHECK(!btn.updateRawLevel(true, 240));
  CHECK(!btn.updateRawLevel(false, 249));
  CHECK(!btn.isArmed());

  // Full debounced release (>=40 ms) rearms.
  CHECK(!btn.updateRawLevel(true, 300));
  CHECK(!btn.updateRawLevel(true, 339));
  CHECK(!btn.isArmed());  // 39 ms stable -> not yet rearmed
  CHECK(!btn.updateRawLevel(true, 340));
  CHECK(!btn.isPressed());
  CHECK(btn.isArmed());

  // Contact bounce (<40 ms chatter) is rejected.
  CHECK(!btn.updateRawLevel(false, 400));
  CHECK(!btn.updateRawLevel(true, 410));
  CHECK(!btn.updateRawLevel(false, 420));
  CHECK(!btn.updateRawLevel(true, 435));
  CHECK(!btn.updateRawLevel(false, 445));
  CHECK(!btn.updateRawLevel(false, 484));  // 39 ms stable -> not yet
  CHECK(btn.updateRawLevel(false, 485));   // 40 ms stable -> exact edge!
  CHECK(btn.isPressed());
  CHECK(!btn.isArmed());
  CHECK(btn.lastPressMs() == 485);

  // Holding button down never re-triggers.
  CHECK(!btn.updateRawLevel(false, 550));
  CHECK(!btn.updateRawLevel(false, 2000));

  // Brief release glitch while held does not rearm or re-trigger.
  CHECK(!btn.updateRawLevel(true, 2010));
  CHECK(!btn.updateRawLevel(true, 2030));
  CHECK(!btn.updateRawLevel(false, 2040));
  CHECK(!btn.updateRawLevel(false, 2200));
  CHECK(btn.isPressed());
  CHECK(!btn.isArmed());

  // Clean release and rollover across UINT32_MAX.
  const uint32_t t_rel = 0xFFFFFFE0u;
  CHECK(!btn.updateRawLevel(true, t_rel));
  CHECK(!btn.updateRawLevel(true, t_rel + 40u));  // wrapped past 0
  CHECK(!btn.isPressed());
  CHECK(btn.isArmed());

  const uint32_t t_press = 0xFFFFFFF0u;
  CHECK(!btn.updateRawLevel(false, t_press));
  CHECK(!btn.updateRawLevel(false, t_press + 39u));
  CHECK(btn.updateRawLevel(false, t_press + 40u));  // 0x00000018u
  CHECK(btn.lastPressMs() == static_cast<uint32_t>(t_press + 40u));

  // Active-HIGH mode.
  ButtonDebouncer hi(40, false);
  hi.reset(false, 10);  // unpressed
  CHECK(!hi.isPressed());
  CHECK(hi.isArmed());
  CHECK(!hi.updateRawLevel(true, 20));
  CHECK(!hi.updateRawLevel(true, 59));
  CHECK(hi.updateRawLevel(true, 60));
  CHECK(hi.isPressed());

  return true;
}

bool testClockFormatting() {
  using chess_robot::ui::formatClockMmSs;
  char buf[6];

  formatClockMmSs(0, buf);
  CHECK(std::strcmp(buf, "00:00") == 0);

  formatClockMmSs(1, buf);
  CHECK(std::strcmp(buf, "00:01") == 0);

  formatClockMmSs(999, buf);
  CHECK(std::strcmp(buf, "00:01") == 0);

  formatClockMmSs(1000, buf);
  CHECK(std::strcmp(buf, "00:01") == 0);

  formatClockMmSs(1001, buf);
  CHECK(std::strcmp(buf, "00:02") == 0);

  formatClockMmSs(55000, buf);
  CHECK(std::strcmp(buf, "00:55") == 0);

  formatClockMmSs(599000, buf);
  CHECK(std::strcmp(buf, "09:59") == 0);

  formatClockMmSs(600000, buf);
  CHECK(std::strcmp(buf, "10:00") == 0);

  formatClockMmSs(0xFFFFFFFFu, buf);
  CHECK(std::strcmp(buf, "99:59") == 0);

  return true;
}

bool testLcdFormatter16x2AndDiffs() {
  using namespace chess_robot::fsm;
  using namespace chess_robot::ui;

  LcdFormatter lcd(16, 2);
  CHECK(lcd.cols() == 16);
  CHECK(lcd.rows() == 2);

  LcdViewModel vm;
  vm.state = FsmState::BOOT_SAFE;
  vm.human_remaining_ms = 600000;
  CHECK(lcd.update(vm));
  CHECK(lcd.isRowDirty(0));
  CHECK(lcd.isRowDirty(1));
  CHECK(std::strlen(lcd.line(0)) == 16);
  CHECK(std::strlen(lcd.line(1)) == 16);
  CHECK(std::strcmp(lcd.line(0), "BOOT_SAFE  10:00") == 0);
  CHECK(std::strcmp(lcd.line(1), "LOCKED (NO CAL) ") == 0);
  lcd.commit();
  CHECK(!lcd.anyDirty());

  // Identical update reports clean (no I2C traffic).
  CHECK(!lcd.update(vm));
  CHECK(!lcd.isRowDirty(0));
  CHECK(!lcd.isRowDirty(1));

  // Clock-only change dirties ONLY Row 0.
  vm.human_remaining_ms = 599000;
  CHECK(lcd.update(vm));
  CHECK(lcd.isRowDirty(0));
  CHECK(!lcd.isRowDirty(1));
  CHECK(std::strcmp(lcd.line(0), "BOOT_SAFE  09:59") == 0);
  lcd.commit();

  // State + prompt change; invalidate forces both rows dirty even if unchanged.
  vm.state = FsmState::HUMAN_TURN;
  vm.clock_running = true;
  CHECK(lcd.update(vm));
  CHECK(std::strcmp(lcd.line(0), "HUMAN_TURN 09:59") == 0);
  CHECK(std::strcmp(lcd.line(1), "YOUR MOVE ->BTN ") == 0);
  lcd.commit();

  lcd.invalidate();
  CHECK(lcd.update(vm));
  CHECK(lcd.isRowDirty(0));
  CHECK(lcd.isRowDirty(1));
  lcd.commit();

  // Move-only change on HUMAN_TURN dirties ONLY Row 1.
  std::strcpy(vm.last_human_uci, "e2e4");
  std::strcpy(vm.last_robot_uci, "e7e5");
  CHECK(lcd.update(vm));
  CHECK(!lcd.isRowDirty(0));
  CHECK(lcd.isRowDirty(1));
  CHECK(std::strcmp(lcd.line(1), "H:e2e4 R:e7e5   ") == 0);
  lcd.commit();

  // Mocked hand move prompt.
  vm.waiting_mock_hand_move = true;
  CHECK(lcd.update(vm));
  CHECK(std::strcmp(lcd.line(1), "DO e7e5  ->MOVE ") == 0);
  lcd.commit();
  vm.waiting_mock_hand_move = false;

  // Verify every state & key error prompt fits cleanly in 16 chars.
  auto checkPrompt = [&](FsmState st,
                         FaultReason fault,
                         GameOverReason go,
                         bool cam_ready,
                         const char* detail,
                         const char* expected_r1) -> bool {
    LcdViewModel test_vm;
    test_vm.state = st;
    test_vm.fault = fault;
    test_vm.game_over = go;
    test_vm.camera_ready = cam_ready;
    test_vm.human_remaining_ms = 55000;
    if (detail != nullptr) {
      std::strncpy(test_vm.status_detail, detail, sizeof(test_vm.status_detail) - 1);
    }
    lcd.update(test_vm);
    const size_t l0 = std::strlen(lcd.line(0));
    const size_t l1 = std::strlen(lcd.line(1));
    if (l0 != 16 || l1 != 16) {
      std::printf("[FAIL] line len r0=%zu r1=%zu\n", l0, l1);
      return false;
    }
    if (std::strstr(lcd.line(1), expected_r1) == nullptr) {
      std::printf("[FAIL] expected '%s' in '%s'\n", expected_r1, lcd.line(1));
      return false;
    }
    lcd.commit();
    return true;
  };

  CHECK(checkPrompt(FsmState::NEED_REFERENCE, FaultReason::NONE, GameOverReason::NONE, false, nullptr, "WAIT CAMERA"));
  CHECK(checkPrompt(FsmState::NEED_REFERENCE, FaultReason::NONE, GameOverReason::NONE, true, nullptr, "CONFIRM SETUP"));
  CHECK(checkPrompt(FsmState::NEED_REFERENCE, FaultReason::CAMERA_TIMEOUT, GameOverReason::NONE, true, nullptr, "ERR: CAM TIMEOUT"));
  CHECK(checkPrompt(FsmState::VERIFY_SETUP, FaultReason::NONE, GameOverReason::NONE, true, nullptr, "SCANNING BOARD"));
  CHECK(checkPrompt(FsmState::OBSERVE, FaultReason::NONE, GameOverReason::NONE, true, nullptr, "SCANNING CAM"));
  CHECK(checkPrompt(FsmState::VALIDATE, FaultReason::NONE, GameOverReason::NONE, true, nullptr, "CHECKING MOVE"));
  CHECK(checkPrompt(FsmState::THINK, FaultReason::NONE, GameOverReason::NONE, true, nullptr, "AI THINKING"));
  CHECK(checkPrompt(FsmState::PLAN, FaultReason::NONE, GameOverReason::NONE, true, nullptr, "RUNNING MOVE"));
  CHECK(checkPrompt(FsmState::EXECUTE, FaultReason::NONE, GameOverReason::NONE, true, nullptr, "RUNNING MOVE"));
  CHECK(checkPrompt(FsmState::PARK, FaultReason::NONE, GameOverReason::NONE, true, nullptr, "RUNNING MOVE"));
  CHECK(checkPrompt(FsmState::VERIFY_REPLY, FaultReason::NONE, GameOverReason::NONE, true, nullptr, "RUNNING MOVE"));
  CHECK(checkPrompt(FsmState::CORRECT, FaultReason::NONE, GameOverReason::NONE, true, nullptr, "ILLEGAL/RETRY"));
  CHECK(checkPrompt(FsmState::CORRECT, FaultReason::CAMERA_ERROR, GameOverReason::NONE, true, "UNKNOWN_CELL", "ERR: UNCLEAR (?)"));
  CHECK(checkPrompt(FsmState::CORRECT, FaultReason::CAMERA_TIMEOUT, GameOverReason::NONE, true, nullptr, "ERR: CAM TIMEOUT"));
  CHECK(checkPrompt(FsmState::CORRECT, FaultReason::LOW_CONFIDENCE, GameOverReason::NONE, true, "LOW_CONFIDENCE", "ERR: LOW CONF"));
  CHECK(checkPrompt(FsmState::MANUAL_ASSIST, FaultReason::AWAITING_PROMOTION, GameOverReason::NONE, true, nullptr, "PROMO: Q/R/B/N"));
  CHECK(checkPrompt(FsmState::MANUAL_ASSIST, FaultReason::VERIFY_MISMATCH, GameOverReason::NONE, true, nullptr, "REPLY MISMATCH"));
  CHECK(checkPrompt(FsmState::FAULT, FaultReason::INVALID_CALIBRATION, GameOverReason::NONE, true, nullptr, "ERR: NO CALIB"));
  CHECK(checkPrompt(FsmState::GAME_OVER, FaultReason::NONE, GameOverReason::CHECKMATE, true, nullptr, "CHECKMATE!"));
  CHECK(checkPrompt(FsmState::GAME_OVER, FaultReason::NONE, GameOverReason::HUMAN_TIMEOUT, true, nullptr, "TIME EXPIRED!"));

  return true;
}

bool testLcdFormatter20x4() {
  using namespace chess_robot::fsm;
  using namespace chess_robot::ui;

  LcdFormatter lcd(20, 4);
  CHECK(lcd.cols() == 20);
  CHECK(lcd.rows() == 4);

  LcdViewModel vm;
  vm.state = FsmState::HUMAN_TURN;
  vm.human_remaining_ms = 595000;
  vm.camera_ready = true;
  vm.clock_running = true;
  std::strcpy(vm.last_human_uci, "e2e4");
  std::strcpy(vm.last_robot_uci, "e7e5");

  CHECK(lcd.update(vm));
  for (uint8_t r = 0; r < 4; ++r) {
    CHECK(lcd.isRowDirty(r));
    CHECK(std::strlen(lcd.line(r)) == 20);
  }
  CHECK(std::strcmp(lcd.line(0), "HUMAN_TURN     09:55") == 0);
  CHECK(std::strcmp(lcd.line(1), "H:e2e4 R:e7e5       ") == 0);
  CHECK(std::strcmp(lcd.line(2), "YOUR MOVE ->BTN     ") == 0);
  CHECK(std::strcmp(lcd.line(3), "CAM:OK   CLK:RUN    ") == 0);
  lcd.commit();

  // Telemetry change dirties ONLY Row 3.
  vm.camera_ready = false;
  vm.clock_running = false;
  CHECK(lcd.update(vm));
  CHECK(!lcd.isRowDirty(0));
  CHECK(!lcd.isRowDirty(1));
  CHECK(!lcd.isRowDirty(2));
  CHECK(lcd.isRowDirty(3));
  CHECK(std::strcmp(lcd.line(3), "CAM:WAIT CLK:OFF    ") == 0);
  lcd.commit();

  // Mocked hand move prompt on 20x4 Row 2.
  vm.waiting_mock_hand_move = true;
  CHECK(lcd.update(vm));
  CHECK(!lcd.isRowDirty(0));
  CHECK(!lcd.isRowDirty(1));
  CHECK(lcd.isRowDirty(2));
  CHECK(!lcd.isRowDirty(3));
  CHECK(std::strcmp(lcd.line(2), "DO e7e5 -> PRESS BTN") == 0);
  lcd.commit();

  // Basket warning overrides telemetry line.
  vm.basket_near_full = true;
  CHECK(lcd.update(vm));
  CHECK(lcd.isRowDirty(3));
  CHECK(std::strcmp(lcd.line(3), "BASKET NEAR FULL!   ") == 0);

  return true;
}

bool testUiStateTrackerWithGameFsm() {
  using namespace chess_robot;
  using namespace chess_robot::chess;
  using namespace chess_robot::fsm;
  using namespace chess_robot::ui;

  CalibrationConfig cal = makeTestOnlyValidCalibration();
  MockActuator mock;
  mock.setStepByStep(true);

  FsmConfig cfg;
  cfg.human_initial_time_ms = 60000;
  cfg.ai.difficulty = AiDifficulty::DETERMINISTIC_TEST;

  GameFsm fsm(cal, mock, cfg);
  UiStateTracker tracker(true);
  LcdFormatter lcd(16, 2);

  // BOOT_SAFE -> NEED_REFERENCE
  fsm.tick(0);
  CHECK(fsm.state() == FsmState::NEED_REFERENCE);

  // Camera handshake
  CHECK(fsm.onCameraLine("READY,1", 7, 10) == protocol::ParseStatus::OK);
  CHECK(fsm.isCameraReady());

  // Setup scan
  CHECK(fsm.confirmReference(20));
  char cmd[32];
  CHECK(fsm.popOutgoingCommand(cmd, sizeof(cmd)));
  const char* kStartCells =
      "MMMMMMMMMMMMMMMM................................OOOOOOOOOOOOOOOO";
  char frame[protocol::kMaxLineLen + 1];
  CHECK(protocol::formatBoard(1, kStartCells, 98, frame, sizeof(frame)));
  frame[std::strlen(frame) - 1] = '\0';  // strip '\n'
  CHECK(fsm.onCameraLine(frame, std::strlen(frame), 30) == protocol::ParseStatus::OK);
  CHECK(fsm.state() == FsmState::HUMAN_TURN);

  // Human plays e2e4
  CHECK(fsm.onMoveButtonPressed(1000));
  CHECK(fsm.popOutgoingCommand(cmd, sizeof(cmd)));
  const char* kAfterE2E4 =
      "MMMMMMMMMMMM.MMM............M...................OOOOOOOOOOOOOOOO";
  CHECK(protocol::formatBoard(2, kAfterE2E4, 98, frame, sizeof(frame)));
  frame[std::strlen(frame) - 1] = '\0';
  CHECK(fsm.onCameraLine(frame, std::strlen(frame), 1010) == protocol::ParseStatus::OK);

  fsm.tick(1020);  // VALIDATE -> THINK
  CHECK(fsm.state() == FsmState::THINK);
  fsm.tick(1030);  // THINK -> PLAN
  CHECK(fsm.state() == FsmState::PLAN);
  fsm.tick(1040);  // PLAN -> EXECUTE
  CHECK(fsm.state() == FsmState::EXECUTE);

  // During EXECUTE / waiting_mock_hand_move, pending robot reply e7e5 is displayed.
  LcdViewModel vm = tracker.buildViewModel(fsm, true);
  CHECK(std::strcmp(vm.last_human_uci, "e2e4") == 0);
  CHECK(std::strcmp(vm.last_robot_uci, "e7e5") == 0);
  CHECK(lcd.update(vm));
  CHECK(std::strcmp(lcd.line(1), "DO e7e5  ->MOVE ") == 0);
  lcd.commit();

  // Finish mocked execution & park.
  while (fsm.state() == FsmState::EXECUTE) {
    fsm.tick(1050);
  }
  CHECK(fsm.state() == FsmState::PARK);
  fsm.tick(1060);  // PARK -> VERIFY_REPLY
  CHECK(fsm.state() == FsmState::VERIFY_REPLY);
  CHECK(fsm.popOutgoingCommand(cmd, sizeof(cmd)));

  const char* kAfterE7E5 =
      "MMMMMMMMMMMM.MMM............M.......O...........OOOO.OOOOOOOOOOO";
  CHECK(protocol::formatBoard(3, kAfterE7E5, 99, frame, sizeof(frame)));
  frame[std::strlen(frame) - 1] = '\0';
  CHECK(fsm.onCameraLine(frame, std::strlen(frame), 1070) == protocol::ParseStatus::OK);
  CHECK(fsm.state() == FsmState::HUMAN_TURN);

  vm = tracker.buildViewModel(fsm, false);
  CHECK(std::strcmp(vm.last_human_uci, "e2e4") == 0);
  CHECK(std::strcmp(vm.last_robot_uci, "e7e5") == 0);
  CHECK(lcd.update(vm));
  CHECK(std::strcmp(lcd.line(1), "H:e2e4 R:e7e5   ") == 0);

  return true;
}

bool testProtocolMirrorAndBootChatter() {
  using namespace chess_robot::protocol;

  // Byte-for-byte mirror verification.
  unsigned char* ctrl_buf = nullptr;
  unsigned char* cam_buf = nullptr;
  size_t ctrl_len = 0;
  size_t cam_len = 0;
  CHECK(readFileBytes("controller/src/shared/protocol.h", ctrl_buf, ctrl_len));
  CHECK(readFileBytes("camera/src/shared/protocol.h", cam_buf, cam_len));
  const bool exact_match =
      (ctrl_len == cam_len && ctrl_len > 0 && std::memcmp(ctrl_buf, cam_buf, ctrl_len) == 0);
  std::free(ctrl_buf);
  std::free(cam_buf);
  CHECK(exact_match);

  // Feed realistic ESP32-CAM boot ROM chatter, CRLF, and oversized garbage
  // before valid protocol v1 frames.
  LineAssembler asm_;
  auto feedAll = [&](const char* stream,
                     int& ready_seen,
                     int& scan_seen,
                     int& board_seen,
                     int& err_seen,
                     int& oversized_seen) {
    const size_t n = std::strlen(stream);
    for (size_t i = 0; i < n; ++i) {
      const char* line = nullptr;
      size_t len = 0;
      bool oversized = false;
      if (asm_.feed(stream[i], line, len, oversized)) {
        if (oversized) {
          ++oversized_seen;
          continue;
        }
        Message msg;
        const ParseStatus st = parseLine(line, len, msg, false, 0, true);
        if (st == ParseStatus::OK) {
          if (msg.type == MsgType::READY) {
            ++ready_seen;
          } else if (msg.type == MsgType::SCAN && msg.id == 7) {
            ++scan_seen;
          } else if (msg.type == MsgType::BOARD && msg.id == 7 && msg.confidence == 95) {
            ++board_seen;
          } else if (msg.type == MsgType::ERR && msg.id == 8 &&
                     std::strcmp(msg.reason, "OCCLUDED") == 0) {
            ++err_seen;
          }
        }
      }
    }
  };

  char oversized_line[160];
  std::memset(oversized_line, 'X', 150);
  oversized_line[150] = '\n';
  oversized_line[151] = '\0';

  int ready_seen = 0;
  int scan_seen = 0;
  int board_seen = 0;
  int err_seen = 0;
  int oversized_seen = 0;

  feedAll("ets Jul 29 2019 12:21:46\r\n"
          "rst:0x1 (POWERON_RESET),boot:0x13 (SPI_FAST_FLASH_BOOT)\r\n"
          "READY,1\r\n",
          ready_seen, scan_seen, board_seen, err_seen, oversized_seen);
  feedAll(oversized_line,
          ready_seen, scan_seen, board_seen, err_seen, oversized_seen);
  feedAll("SCAN,7\n"
          "BOARD,7,MMMMMMMMMMMMMMMM................................OOOOOOOOOOOOOOOO,95\n"
          "ERR,8,OCCLUDED\r\n",
          ready_seen, scan_seen, board_seen, err_seen, oversized_seen);

  CHECK(oversized_seen == 1);
  CHECK(ready_seen == 1);
  CHECK(scan_seen == 1);
  CHECK(board_seen == 1);
  CHECK(err_seen == 1);

  return true;
}

bool nearF(float a, float b, float eps = 0.05f) {
  return std::fabs(a - b) <= eps;
}

struct SyntheticRgb {
  uint8_t r;
  uint8_t g;
  uint8_t b;
};

// Renders a 320x240 perspective-warped big-endian RGB565 board frame using the
// inverse homography of `cfg`. Optionally draws low-saturation printed center
// symbols inside tokens and allows custom pixel overrides per square.
void renderSyntheticBoard(uint8_t* frame_be,
                          uint16_t width,
                          uint16_t height,
                          const chess_robot::vision::Homography& h,
                          const char* cells64,
                          bool add_center_symbols = true) {
  using namespace chess_robot::vision;

  // Fill background with neutral dark slate gray.
  uint8_t bg_hi = 0, bg_lo = 0;
  packRgb565BE(40, 44, 48, bg_hi, bg_lo);
  for (size_t i = 0; i < static_cast<size_t>(width) * height; ++i) {
    frame_be[i * 2U] = bg_hi;
    frame_be[i * 2U + 1U] = bg_lo;
  }

  for (uint16_t y = 0; y < height; ++y) {
    for (uint16_t x = 0; x < width; ++x) {
      float u = 0.0f;
      float v = 0.0f;
      if (!h.pixelToBoard(static_cast<float>(x), static_cast<float>(y), u, v)) {
        continue;
      }
      if (u < 0.0f || v < 0.0f || u >= 8.0f || v >= 8.0f) {
        continue;
      }

      const uint8_t file = static_cast<uint8_t>(u);
      const uint8_t rank = static_cast<uint8_t>(v);
      const float lu = u - static_cast<float>(file);
      const float lv = v - static_cast<float>(rank);
      const uint8_t cell_idx = static_cast<uint8_t>(rank * 8 + file);
      const char ch = cells64[cell_idx];

      // Alternating cream/wood-brown empty square colors.
      const bool light_sq = ((file + rank) % 2) == 1;
      SyntheticRgb px = light_sq ? SyntheticRgb{215, 208, 195}
                                 : SyntheticRgb{120, 112, 102};

      // Thin dark border around every square (excluded by inner patch margin).
      if (lu < 0.06f || lu > 0.94f || lv < 0.06f || lv > 0.94f) {
        px = {30, 30, 30};
      } else if (ch == 'M' || ch == 'O' || ch == 'G') {
        const float dx = lu - 0.5f;
        const float dy = lv - 0.5f;
        const float dist2 = dx * dx + dy * dy;
        if (dist2 <= 0.36f * 0.36f) {
          if (ch == 'M') {
            px = {220, 40, 190};  // Vivid magenta (~310 deg)
          } else if (ch == 'O') {
            px = {235, 115, 25};  // Vivid orange (~26 deg)
          } else {
            px = {25, 200, 55};   // Foreign green occluder
          }
          // Low-saturation printed flat symbol in token center.
          if (add_center_symbols && (ch == 'M' || ch == 'O') && dist2 <= 0.11f * 0.11f) {
            px = {215, 215, 215};
          }
        }
      }

      uint8_t hi = 0, lo = 0;
      packRgb565BE(px.r, px.g, px.b, hi, lo);
      const size_t idx = (static_cast<size_t>(y) * width + x) * 2U;
      frame_be[idx] = hi;
      frame_be[idx + 1U] = lo;
    }
  }
}

void paintSquarePatch(uint8_t* frame_be,
                      uint16_t width,
                      uint16_t height,
                      const chess_robot::vision::Homography& h,
                      uint8_t cell_idx,
                      float u0,
                      float v0,
                      float u1,
                      float v1,
                      uint8_t r,
                      uint8_t g,
                      uint8_t b) {
  using namespace chess_robot::vision;
  const uint8_t target_f = static_cast<uint8_t>(cell_idx % 8);
  const uint8_t target_r = static_cast<uint8_t>(cell_idx / 8);
  uint8_t hi = 0, lo = 0;
  packRgb565BE(r, g, b, hi, lo);

  for (uint16_t y = 0; y < height; ++y) {
    for (uint16_t x = 0; x < width; ++x) {
      float u = 0.0f;
      float v = 0.0f;
      if (!h.pixelToBoard(static_cast<float>(x), static_cast<float>(y), u, v)) {
        continue;
      }
      if (u < 0.0f || v < 0.0f || u >= 8.0f || v >= 8.0f) {
        continue;
      }
      const uint8_t f = static_cast<uint8_t>(u);
      const uint8_t rk = static_cast<uint8_t>(v);
      const float lu = u - static_cast<float>(f);
      const float lv = v - static_cast<float>(rk);
      if (f == target_f && rk == target_r &&
          lu >= u0 && lu <= u1 && lv >= v0 && lv <= v1) {
        const size_t idx = (static_cast<size_t>(y) * width + x) * 2U;
        frame_be[idx] = hi;
        frame_be[idx + 1U] = lo;
      }
    }
  }
}

bool testHomographyAndOrientations() {
  using namespace chess_robot::vision;

  // Trapezoidal perspective-warped quad.
  BoardCorners quad;
  quad.c[0] = {55.0f, 35.0f};
  quad.c[1] = {265.0f, 40.0f};
  quad.c[2] = {292.0f, 224.0f};
  quad.c[3] = {28.0f, 220.0f};

  Homography h;
  CHECK(h.compute(quad, 0, false, false));
  CHECK(h.isValid());

  // Exact corner projection and inverse round-trip.
  float px = 0.0f, py = 0.0f, bu = 0.0f, bv = 0.0f;
  CHECK(h.boardToPixel(0.0f, 0.0f, px, py));
  CHECK(nearF(px, 55.0f) && nearF(py, 35.0f));
  CHECK(h.pixelToBoard(px, py, bu, bv));
  CHECK(nearF(bu, 0.0f, 0.01f) && nearF(bv, 0.0f, 0.01f));

  CHECK(h.boardToPixel(8.0f, 0.0f, px, py));
  CHECK(nearF(px, 265.0f) && nearF(py, 40.0f));

  CHECK(h.boardToPixel(8.0f, 8.0f, px, py));
  CHECK(nearF(px, 292.0f) && nearF(py, 224.0f));

  CHECK(h.boardToPixel(0.0f, 8.0f, px, py));
  CHECK(nearF(px, 28.0f) && nearF(py, 220.0f));

  // Verify cell index round-trips (e2=12, e4=28, e7=52, h8=63).
  const uint8_t test_cells[4] = {12, 28, 52, 63};
  for (int i = 0; i < 4; ++i) {
    CHECK(h.cellIndexToPixel(test_cells[i], 0.5f, 0.5f, px, py));
    CHECK(h.pixelToBoard(px, py, bu, bv));
    CHECK(nearF(bu, static_cast<float>(test_cells[i] % 8) + 0.5f, 0.01f));
    CHECK(nearF(bv, static_cast<float>(test_cells[i] / 8) + 0.5f, 0.01f));
  }

  // Test all rotations + mirror combinations for exact inverse.
  const uint16_t rots[4] = {0, 90, 180, 270};
  for (int ri = 0; ri < 4; ++ri) {
    for (int mx = 0; mx <= 1; ++mx) {
      for (int my = 0; my <= 1; ++my) {
        CHECK(h.compute(quad, rots[ri], mx != 0, my != 0));
        CHECK(h.cellIndexToPixel(12, 0.5f, 0.5f, px, py));  // e2
        CHECK(h.pixelToBoard(px, py, bu, bv));
        CHECK(nearF(bu, 4.5f, 0.01f) && nearF(bv, 1.5f, 0.01f));
      }
    }
  }

  // Invalid rotation rejected.
  CHECK(!h.compute(quad, 45, false, false));

  // Collinear / degenerate quad rejected.
  BoardCorners col;
  col.c[0] = {10, 10};
  col.c[1] = {50, 10};
  col.c[2] = {90, 10};
  col.c[3] = {130, 10};
  CHECK(!h.compute(col));

  // Bowtie (self-intersecting) quad rejected.
  BoardCorners bowtie;
  bowtie.c[0] = {50, 50};
  bowtie.c[1] = {200, 200};
  bowtie.c[2] = {200, 50};
  bowtie.c[3] = {50, 200};
  CHECK(!h.compute(bowtie));

  return true;
}

bool testRgb565AndHsv() {
  using namespace chess_robot::vision;

  uint8_t hi = 0, lo = 0, r = 0, g = 0, b = 0;
  packRgb565BE(220, 40, 190, hi, lo);
  unpackRgb565BE(hi, lo, r, g, b);
  CHECK(std::abs(static_cast<int>(r) - 220) <= 8);
  CHECK(std::abs(static_cast<int>(g) - 40) <= 4);
  CHECK(std::abs(static_cast<int>(b) - 190) <= 8);

  const Hsv mag = rgbToHsv(r, g, b);
  CHECK(mag.h >= 275 && mag.h <= 345);
  CHECK(mag.s >= 150 && mag.v >= 180);

  packRgb565BE(235, 115, 25, hi, lo);
  unpackRgb565BE(hi, lo, r, g, b);
  const Hsv org = rgbToHsv(r, g, b);
  CHECK(org.h >= 8 && org.h <= 48);
  CHECK(org.s >= 150 && org.v >= 180);

  const Hsv glare = rgbToHsv(255, 255, 255);
  CHECK(glare.v == 255 && glare.s == 0);

  const Hsv empty_light = rgbToHsv(215, 208, 195);
  CHECK(empty_light.s < 40);

  const Hsv green_occ = rgbToHsv(25, 200, 55);
  CHECK(green_occ.h >= 100 && green_occ.h <= 150 && green_occ.s > 150);

  // Hue wrap-around band (340..20)
  HueRange red_wrap{340, 20, 80, 40, 250};
  CHECK(red_wrap.contains(355, 180, 200));
  CHECK(red_wrap.contains(10, 180, 200));
  CHECK(!red_wrap.contains(180, 180, 200));

  return true;
}

bool testSyntheticWarpedBoardClassification() {
  using namespace chess_robot::vision;
  using namespace chess_robot::chess;

  constexpr uint16_t kW = kDefaultFrameWidth;
  constexpr uint16_t kH = kDefaultFrameHeight;
  unsigned char* frame = static_cast<unsigned char*>(std::malloc(kW * kH * 2U));
  CHECK(frame != nullptr);

  VisionConfig cfg;
  cfg.corners.c[0] = {56.0f, 28.0f};
  cfg.corners.c[1] = {264.0f, 34.0f};
  cfg.corners.c[2] = {292.0f, 224.0f};
  cfg.corners.c[3] = {28.0f, 218.0f};
  cfg.rotation_deg = 0;

  Homography hom;
  CHECK(hom.compute(cfg));

  // 1. Opening position with printed center symbols on every piece token.
  const char* kStart =
      "MMMMMMMMMMMMMMMM................................OOOOOOOOOOOOOOOO";
  renderSyntheticBoard(frame, kW, kH, hom, kStart, true);

  BoardClassification res;
  CHECK(classifyFrameRgb565BE(frame, kW, kH, hom, cfg.thresholds, res));
  CHECK(res.ok);
  CHECK(res.unknown_count == 0);
  CHECK(res.min_confidence >= 75);
  CHECK(std::strcmp(res.cells, kStart) == 0);

  // 2. Human move e2e4 verified through real thc rules matcher.
  const char* kAfterE2E4 =
      "MMMMMMMMMMMM.MMM............M...................OOOOOOOOOOOOOOOO";
  renderSyntheticBoard(frame, kW, kH, hom, kAfterE2E4, true);
  CHECK(classifyFrameRgb565BE(frame, kW, kH, hom, cfg.thresholds, res));
  CHECK(res.unknown_count == 0);
  CHECK(std::strcmp(res.cells, kAfterE2E4) == 0);

  thc::ChessRules board;
  board.Init();
  const MatchResult mr =
      matchObservation(board, res.cells, ColorMapping::WHITE_MAGENTA_BLACK_ORANGE);
  CHECK(mr.status == MatchStatus::UNIQUE_MATCH);
  char uci[6];
  formatMoveUci(mr.move, uci);
  CHECK(std::strcmp(uci, "e2e4") == 0);

  // 3. Robot reply e7e5.
  const char* kAfterE7E5 =
      "MMMMMMMMMMMM.MMM............M.......O...........OOOO.OOOOOOOOOOO";
  renderSyntheticBoard(frame, kW, kH, hom, kAfterE7E5, true);
  CHECK(classifyFrameRgb565BE(frame, kW, kH, hom, cfg.thresholds, res));
  CHECK(res.unknown_count == 0);
  CHECK(std::strcmp(res.cells, kAfterE7E5) == 0);

  // 4. 180-degree rotated camera view aligns cleanly to a1=0..h8=63.
  cfg.rotation_deg = 180;
  CHECK(hom.compute(cfg));
  renderSyntheticBoard(frame, kW, kH, hom, kAfterE2E4, true);
  CHECK(classifyFrameRgb565BE(frame, kW, kH, hom, cfg.thresholds, res));
  CHECK(res.unknown_count == 0);
  CHECK(std::strcmp(res.cells, kAfterE2E4) == 0);

  std::free(frame);
  return true;
}

bool testGlareOcclusionAndMultiFrameConsensus() {
  using namespace chess_robot::vision;

  constexpr uint16_t kW = kDefaultFrameWidth;
  constexpr uint16_t kH = kDefaultFrameHeight;
  unsigned char* frame = static_cast<unsigned char*>(std::malloc(kW * kH * 2U));
  CHECK(frame != nullptr);

  VisionConfig cfg;
  cfg.corners.c[0] = {56.0f, 28.0f};
  cfg.corners.c[1] = {264.0f, 34.0f};
  cfg.corners.c[2] = {292.0f, 224.0f};
  cfg.corners.c[3] = {28.0f, 218.0f};

  Homography hom;
  CHECK(hom.compute(cfg));

  const char* kStart =
      "MMMMMMMMMMMMMMMM................................OOOOOOOOOOOOOOOO";

  // 1. Small specular glare highlight on e2 (cell 12) is ignored; still classifies 'M'.
  renderSyntheticBoard(frame, kW, kH, hom, kStart, true);
  paintSquarePatch(frame, kW, kH, hom, 12, 0.20f, 0.20f, 0.36f, 0.36f, 255, 255, 255);
  BoardClassification f0;
  CHECK(classifyFrameRgb565BE(frame, kW, kH, hom, cfg.thresholds, f0));
  CHECK(f0.squares[12].label == 'M');
  CHECK(f0.squares[12].glare_samples > 0);
  CHECK(f0.unknown_count == 0);

  // 2. Heavy glare washout across e2 -> '?' (unknown) with confidence 0.
  renderSyntheticBoard(frame, kW, kH, hom, kStart, true);
  paintSquarePatch(frame, kW, kH, hom, 12, 0.10f, 0.10f, 0.90f, 0.90f, 255, 255, 255);
  BoardClassification glare_res;
  CHECK(classifyFrameRgb565BE(frame, kW, kH, hom, cfg.thresholds, glare_res));
  CHECK(glare_res.squares[12].label == '?');
  CHECK(glare_res.squares[12].confidence == 0);
  CHECK(glare_res.min_confidence == 0);
  CHECK(glare_res.unknown_count == 1);

  // 3. Foreign high-saturation green occluder on e4 (cell 28) -> '?'.
  renderSyntheticBoard(frame, kW, kH, hom, kStart, true);
  paintSquarePatch(frame, kW, kH, hom, 28, 0.15f, 0.15f, 0.85f, 0.85f, 25, 210, 60);
  BoardClassification occ_res;
  CHECK(classifyFrameRgb565BE(frame, kW, kH, hom, cfg.thresholds, occ_res));
  CHECK(occ_res.squares[28].label == '?');
  CHECK(occ_res.squares[28].foreign_sat_samples > 0);
  CHECK(occ_res.unknown_count == 1);

  // 4. Ambiguous partial piece (halfway between empty & piece threshold) on d4 (cell 27) -> '?'.
  renderSyntheticBoard(frame, kW, kH, hom, kStart, true);
  paintSquarePatch(frame, kW, kH, hom, 27, 0.20f, 0.20f, 0.80f, 0.36f, 220, 40, 190);
  BoardClassification amb_res;
  CHECK(classifyFrameRgb565BE(frame, kW, kH, hom, cfg.thresholds, amb_res));
  CHECK(amb_res.squares[27].label == '?');

  // 5. Multi-frame consensus:
  //    - 3/3 agreement passes cleanly.
  BoardClassification burst[3] = {f0, f0, f0};
  BoardClassification out_cons;
  CHECK(combineMultiFrameConsensus(burst, 3, 3, out_cons));
  CHECK(out_cons.unknown_count == 0);
  CHECK(std::strcmp(out_cons.cells, kStart) == 0);

  //    - 1-frame disagreement with min_agree=3 -> '?' on cell 28.
  burst[2] = occ_res;
  CHECK(combineMultiFrameConsensus(burst, 3, 3, out_cons));
  CHECK(out_cons.squares[28].label == '?');
  CHECK(out_cons.min_confidence == 0);
  CHECK(out_cons.unknown_count == 1);

  //    - Same burst with min_agree=2 accepts majority '.' on cell 28.
  CHECK(combineMultiFrameConsensus(burst, 3, 2, out_cons));
  CHECK(out_cons.squares[28].label == '.');
  CHECK(out_cons.unknown_count == 0);

  // 6. Overlay drawer modifies frame pixels cleanly without out-of-bounds access.
  renderSyntheticBoard(frame, kW, kH, hom, kStart, true);
  uint8_t grn_hi = 0, grn_lo = 0;
  packRgb565BE(0, 255, 0, grn_hi, grn_lo);
  drawGridOverlayRgb565BE(frame, kW, kH, hom, cfg.thresholds.patch_margin);
  const size_t a1_idx = (static_cast<size_t>(28) * kW + 56) * 2U;
  CHECK(frame[a1_idx] == grn_hi && frame[a1_idx + 1U] == grn_lo);

  std::free(frame);
  return true;
}

}  // namespace

int main() {
  std::printf("=== Chess Robot Phase 2 Host Tests (Steps 1 & 3: UI, Protocol & Vision) ===\n");

  const bool t1 = testButtonDebouncer();
  if (t1) {
    std::printf("[PASS] ButtonDebouncer (boot-held, bounce, hold, rearm, rollover, active-HIGH)\n");
  }
  const bool t2 = testClockFormatting();
  if (t2) {
    std::printf("[PASS] Clock MM:SS formatting (ceiling seconds, clamp 99:59)\n");
  }
  const bool t3 = testLcdFormatter16x2AndDiffs();
  if (t3) {
    std::printf("[PASS] LcdFormatter 16x2 (all states, errors, diff tracking, invalidate)\n");
  }
  const bool t4 = testLcdFormatter20x4();
  if (t4) {
    std::printf("[PASS] LcdFormatter 20x4 (moves, prompt, telemetry, diffs)\n");
  }
  const bool t5 = testUiStateTrackerWithGameFsm();
  if (t5) {
    std::printf("[PASS] UiStateTracker integration with GameFsm & MockActuator\n");
  }
  const bool t6 = testProtocolMirrorAndBootChatter();
  if (t6) {
    std::printf("[PASS] Protocol mirror byte-for-byte & ESP32-CAM boot-chatter discard\n");
  }
  const bool t7 = testHomographyAndOrientations();
  if (t7) {
    std::printf("[PASS] Homography (perspective quad, rotations, mirrors, invalid-quad reject)\n");
  }
  const bool t8 = testRgb565AndHsv();
  if (t8) {
    std::printf("[PASS] Big-endian RGB565 pack/unpack & HSV thresholds (incl. wrap-around)\n");
  }
  const bool t9 = testSyntheticWarpedBoardClassification();
  if (t9) {
    std::printf("[PASS] Synthetic warped RGB565 board (start, e2e4+thc, e7e5, 180-deg)\n");
  }
  const bool t10 = testGlareOcclusionAndMultiFrameConsensus();
  if (t10) {
    std::printf("[PASS] Glare rejection, occlusion/ambiguity '?', consensus & overlay\n");
  }

  std::printf("Assertions: %d run, %d failed\n", g_tests_run, g_tests_failed);
  if (g_tests_failed == 0) {
    std::printf("RESULT: PASSED\n");
    return 0;
  }
  std::printf("RESULT: FAILED\n");
  return 1;
}
