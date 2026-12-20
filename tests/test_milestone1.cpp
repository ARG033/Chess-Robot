#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>

#include "chess/chess_ai_wrapper.h"
#include "chess/chess_rules_wrapper.h"
#include "motion/calibration.h"
#include "motion/mock_actuator.h"
#include "motion/waypoint_planner.h"
#include "shared/pins_rev_d.h"
#include "shared/protocol.h"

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

bool near(double a, double b, double eps = 1e-6) {
  return std::fabs(a - b) <= eps;
}

// Local test-only valid calibration matching Rev D nominal CAD coordinates.
// Firmware defaults MUST remain CalibrationConfig::valid = false.
chess_robot::CalibrationConfig makeTestOnlyValidCalibration() {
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

bool testPinConstantsRevD() {
  using namespace chess_robot::pins;
  CHECK(X_STEP == 27 && X_DIR == 26 && X_EN == 13);
  CHECK(Y_STEP == 33 && Y_DIR == 32 && Y_EN == 25);
  CHECK(MS1 == 14 && MS2 == 4 && MS3 == 19);
  CHECK(RELAY == 18 && SERVO == 23 && MOVE_BTN == 34);
  CHECK(I2C_SDA == 21 && I2C_SCL == 22);
  CHECK(UART2_RX == 16 && UART2_TX == 17);
  CHECK(STEPPER_EN_DISABLED == 1);
  CHECK(RELAY_IDLE == 0);
  CHECK(MOVE_BTN_PRESSED == 0);
  return true;
}

// Check 1: Safety Lockout
bool testCheck1SafetyLockout() {
  chess_robot::CalibrationConfig default_cal;
  CHECK(!default_cal.valid);
  CHECK(!default_cal.isMotionPermitted());

  chess_robot::WaypointPlan plan;
  chess_robot::MovePlanRequest req;
  req.from_sq = 12;  // e2
  req.to_sq = 28;    // e4

  CHECK(chess_robot::WaypointPlanner::planMove(default_cal, req, plan) ==
        chess_robot::PlanStatus::ERR_INVALID_CALIBRATION);
  CHECK(plan.count == 0);

  CHECK(chess_robot::WaypointPlanner::planPark(default_cal, plan) ==
        chess_robot::PlanStatus::ERR_INVALID_CALIBRATION);
  CHECK(plan.count == 0);

  chess_robot::MockActuator mock;
  CHECK(mock.moveXY(default_cal, 100.0, 100.0) ==
        chess_robot::ActuatorStatus::ERR_LOCKED_OUT);
  CHECK(mock.setServo(default_cal, chess_robot::WaypointOp::SERVO_PICKUP) ==
        chess_robot::ActuatorStatus::ERR_LOCKED_OUT);
  CHECK(mock.setMagnet(default_cal, true) ==
        chess_robot::ActuatorStatus::ERR_LOCKED_OUT);
  CHECK(mock.waitSettle(default_cal, 100) ==
        chess_robot::ActuatorStatus::ERR_LOCKED_OUT);

  // Even a synthetic non-empty plan must be rejected when calibration is invalid.
  chess_robot::Waypoint wp;
  wp.op = chess_robot::WaypointOp::MAGNET_ON;
  CHECK(plan.push(wp));
  CHECK(mock.executePlan(default_cal, plan) ==
        chess_robot::ActuatorStatus::ERR_LOCKED_OUT);

  CHECK(mock.commandCount() == 0);
  CHECK(!mock.magnetOn());
  CHECK(mock.blockedCount() == 5);

  // Defense-in-depth: valid=true without pose reference or bounds stays locked out.
  chess_robot::CalibrationConfig partial_cal;
  partial_cal.valid = true;
  CHECK(!partial_cal.isMotionPermitted());
  CHECK(mock.moveXY(partial_cal, 100.0, 100.0) ==
        chess_robot::ActuatorStatus::ERR_LOCKED_OUT);
  CHECK(mock.commandCount() == 0);

  std::printf("[PASS] Check 1: Safety Lockout\n");
  return true;
}

// Check 3: Protocol Parsing & Rejection
bool testCheck3ProtocolRejection() {
  using namespace chess_robot::protocol;
  Message msg;

  // Valid frames
  CHECK(parseLine("HELLO,1", 7, msg) == ParseStatus::OK);
  CHECK(msg.type == MsgType::HELLO && msg.version == 1);

  CHECK(parseLine("READY,1\r", 8, msg) == ParseStatus::OK);
  CHECK(msg.type == MsgType::READY && msg.version == 1);

  CHECK(parseLine("SCAN,42", 7, msg) == ParseStatus::OK);
  CHECK(msg.type == MsgType::SCAN && msg.id == 42);

  const char* start_cells =
      "MMMMMMMMMMMMMMMM................................OOOOOOOOOOOOOOOO";
  char frame[kMaxLineLen + 1];
  CHECK(formatBoard(42, start_cells, 98, frame, sizeof(frame)));
  const size_t frame_len = std::strlen(frame);
  CHECK(frame_len > 0 && frame[frame_len - 1] == '\n');
  CHECK(parseLine(frame, frame_len - 1, msg, true, 42) == ParseStatus::OK);
  CHECK(msg.type == MsgType::BOARD && msg.id == 42 && msg.confidence == 98);
  CHECK(!msg.has_unknown_cell);
  CHECK(std::strcmp(msg.cells, start_cells) == 0);

  CHECK(parseLine("ERR,42,OCCLUDED", 15, msg, true, 42) == ParseStatus::OK);
  CHECK(msg.type == MsgType::ERR && msg.id == 42 &&
        std::strcmp(msg.reason, "OCCLUDED") == 0);

  // Stale <id> rejected
  CHECK(parseLine(frame, frame_len - 1, msg, true, 43) == ParseStatus::ERR_STALE_ID);
  CHECK(parseLine("SCAN,41", 7, msg, true, 42) == ParseStatus::ERR_STALE_ID);
  CHECK(parseLine("ERR,41,OCCLUDED", 15, msg, true, 42) == ParseStatus::ERR_STALE_ID);

  // Truncated / empty lines rejected
  CHECK(parseLine("", 0, msg) == ParseStatus::ERR_EMPTY);
  CHECK(parseLine("BOARD,42,MMMM", 13, msg) == ParseStatus::ERR_TRUNCATED);
  CHECK(parseLine("BOARD,42,MMMM,98", 16, msg) == ParseStatus::ERR_TRUNCATED);
  CHECK(parseLine("SCAN,", 5, msg) == ParseStatus::ERR_TRUNCATED);
  CHECK(parseLine("ERR,42", 6, msg) == ParseStatus::ERR_TRUNCATED);
  CHECK(parseLine("ERR,42,", 7, msg) == ParseStatus::ERR_TRUNCATED);

  // Oversized line (> 128 bytes) rejected by parseLine
  char big[kMaxLineLen + 16];
  std::memset(big, 'A', sizeof(big));
  big[sizeof(big) - 1] = '\0';
  CHECK(parseLine(big, kMaxLineLen + 1, msg) == ParseStatus::ERR_OVERSIZED);

  // Streaming LineAssembler discards oversized line cleanly and parses the next line
  LineAssembler asmblr;
  const char* out_line = nullptr;
  size_t out_len = 0;
  bool oversized = false;
  for (size_t i = 0; i < kMaxLineLen + 5; ++i) {
    CHECK(!asmblr.feed('X', out_line, out_len, oversized));
  }
  CHECK(asmblr.isOverflowed());
  CHECK(asmblr.feed('\n', out_line, out_len, oversized));
  CHECK(oversized);
  CHECK(!asmblr.isOverflowed());

  const char* recovery = "READY,1\n";
  bool got_line = false;
  for (size_t i = 0; recovery[i] != '\0'; ++i) {
    if (asmblr.feed(recovery[i], out_line, out_len, oversized)) {
      got_line = true;
    }
  }
  CHECK(got_line && !oversized);
  CHECK(parseLine(out_line, out_len, msg) == ParseStatus::OK);
  CHECK(msg.type == MsgType::READY && msg.version == 1);

  // Unknown '?' cell rejected
  char unk_cells[65];
  std::memcpy(unk_cells, start_cells, 65);
  unk_cells[12] = '?';  // e2 unknown
  CHECK(formatBoard(42, unk_cells, 80, frame, sizeof(frame)));
  CHECK(parseLine(frame, std::strlen(frame) - 1, msg, true, 42) ==
        ParseStatus::ERR_UNKNOWN_CELL);
  CHECK(msg.has_unknown_cell);

  // Invalid characters, bad confidence, wrong version, extra fields
  char bad_cells[65];
  std::memcpy(bad_cells, start_cells, 65);
  bad_cells[0] = 'X';
  CHECK(formatBoard(42, bad_cells, 80, frame, sizeof(frame)));
  CHECK(parseLine(frame, std::strlen(frame) - 1, msg) == ParseStatus::ERR_BAD_CELLS);

  const char* bad_conf =
      "BOARD,42,MMMMMMMMMMMMMMMM................................OOOOOOOOOOOOOOOO,101";
  CHECK(parseLine(bad_conf, std::strlen(bad_conf), msg) == ParseStatus::ERR_BAD_CONFIDENCE);

  CHECK(parseLine("HELLO,2", 7, msg) == ParseStatus::ERR_BAD_VERSION);
  CHECK(parseLine("HELLO,1,EXTRA", 13, msg) == ParseStatus::ERR_MALFORMED);
  CHECK(parseLine("FOO,1", 5, msg) == ParseStatus::ERR_UNKNOWN_CMD);

  // Formatter round-trip for SCAN
  CHECK(formatScan(99, frame, sizeof(frame)));
  CHECK(parseLine(frame, std::strlen(frame) - 1, msg, true, 99) == ParseStatus::OK);
  CHECK(msg.type == MsgType::SCAN && msg.id == 99);

  std::printf("[PASS] Check 3: Protocol Parsing & Rejection\n");
  return true;
}

// Step 1 planner verification (uses local test-only valid calibration)
bool testWaypointPlannerPrimitives() {
  const chess_robot::CalibrationConfig cal = makeTestOnlyValidCalibration();
  CHECK(cal.isMotionPermitted());

  chess_robot::WaypointPlan plan;
  chess_robot::MockActuator mock;

  // Normal move e2 (12) -> e4 (28)
  chess_robot::MovePlanRequest normal_req;
  normal_req.from_sq = 12;
  normal_req.to_sq = 28;
  CHECK(chess_robot::WaypointPlanner::planMove(cal, normal_req, plan) ==
        chess_robot::PlanStatus::OK);
  CHECK(plan.count == 13);  // 11 transfer + 2 park
  CHECK(mock.executePlan(cal, plan) == chess_robot::ActuatorStatus::OK);
  CHECK(mock.commandCount() == plan.count);
  CHECK(!mock.magnetOn());
  CHECK(near(mock.currentX(), cal.park_mm.x_mm));
  CHECK(near(mock.currentY(), cal.park_mm.y_mm));

  // Capture: ensure basket approach -> drop -> retract (no diagonal rim crossing)
  chess_robot::MovePlanRequest cap_req;
  cap_req.from_sq = 28;     // e4
  cap_req.to_sq = 35;       // d5
  cap_req.is_capture = true;
  CHECK(chess_robot::WaypointPlanner::planMove(cal, cap_req, plan) ==
        chess_robot::PlanStatus::OK);
  bool saw_approach = false;
  bool saw_drop = false;
  bool saw_retract = false;
  for (size_t i = 0; i < plan.count; ++i) {
    if (plan.items[i].op == chess_robot::WaypointOp::MOVE_XY) {
      if (!saw_approach && near(plan.items[i].x_mm, cal.basket_approach_mm.x_mm) &&
          near(plan.items[i].y_mm, cal.basket_approach_mm.y_mm)) {
        saw_approach = true;
      } else if (saw_approach && !saw_drop &&
                 near(plan.items[i].x_mm, cal.basket_drop_mm.x_mm) &&
                 near(plan.items[i].y_mm, cal.basket_drop_mm.y_mm)) {
        saw_drop = true;
      } else if (saw_drop && !saw_retract &&
                 near(plan.items[i].x_mm, cal.basket_approach_mm.x_mm) &&
                 near(plan.items[i].y_mm, cal.basket_approach_mm.y_mm)) {
        saw_retract = true;
      }
    }
  }
  CHECK(saw_approach && saw_drop && saw_retract);

  // En passant: victim square differs from destination square
  chess_robot::MovePlanRequest ep_req;
  ep_req.from_sq = 36;      // e5
  ep_req.to_sq = 43;        // d6
  ep_req.is_capture = true;
  ep_req.is_en_passant = true;
  ep_req.capture_sq = 35;   // d5 victim pawn
  CHECK(chess_robot::WaypointPlanner::planMove(cal, ep_req, plan) ==
        chess_robot::PlanStatus::OK);
  const chess_robot::Vec2Mm victim_expected = cal.squareCenterMm(3, 4);  // d5
  CHECK(plan.items[1].op == chess_robot::WaypointOp::MOVE_XY);
  CHECK(near(plan.items[1].x_mm, victim_expected.x_mm));
  CHECK(near(plan.items[1].y_mm, victim_expected.y_mm));

  // Castling: king + rook transfers + park
  chess_robot::MovePlanRequest castle_req;
  castle_req.from_sq = 4;       // e1
  castle_req.to_sq = 6;         // g1
  castle_req.is_castling = true;
  castle_req.rook_from_sq = 7;  // h1
  castle_req.rook_to_sq = 5;    // f1
  CHECK(chess_robot::WaypointPlanner::planMove(cal, castle_req, plan) ==
        chess_robot::PlanStatus::OK);
  CHECK(plan.count == 24);  // 11 king + 11 rook + 2 park

  // Out-of-bounds rejection
  chess_robot::CalibrationConfig bad_bounds = cal;
  bad_bounds.max_x_mm = 200.0;
  CHECK(chess_robot::WaypointPlanner::planMove(bad_bounds, normal_req, plan) ==
        chess_robot::PlanStatus::ERR_OUT_OF_BOUNDS);
  CHECK(plan.count == 0);

  std::printf("[PASS] Waypoint Planner Primitives (normal, capture, EP, castling, bounds)\n");
  return true;
}

// Check 2: Perft Accuracy (thc)
bool testCheck2PerftAccuracy() {
  thc::ChessRules board;
  const uint64_t d1 = chess_robot::chess::perft(board, 1);
  const uint64_t d2 = chess_robot::chess::perft(board, 2);
  const uint64_t d3 = chess_robot::chess::perft(board, 3);
  CHECK(d1 == 20ULL);
  CHECK(d2 == 400ULL);
  CHECK(d3 == 8902ULL);
  std::printf("[PASS] Check 2: Perft Accuracy (d1=%llu, d2=%llu, d3=%llu)\n",
              static_cast<unsigned long long>(d1),
              static_cast<unsigned long long>(d2),
              static_cast<unsigned long long>(d3));
  return true;
}

// Color projection, cell index mapping, and legal-successor matcher
bool testRulesWrapperProjectionAndMatcher() {
  using namespace chess_robot::chess;

  // Verify exact cell index mapping against thc::Square
  CHECK(thcSquareToCellIndex(thc::a1) == 0);
  CHECK(thcSquareToCellIndex(thc::h1) == 7);
  CHECK(thcSquareToCellIndex(thc::e2) == 12);
  CHECK(thcSquareToCellIndex(thc::e4) == 28);
  CHECK(thcSquareToCellIndex(thc::e5) == 36);
  CHECK(thcSquareToCellIndex(thc::e7) == 52);
  CHECK(thcSquareToCellIndex(thc::a8) == 56);
  CHECK(thcSquareToCellIndex(thc::h8) == 63);
  CHECK(cellIndexToThcSquare(12) == thc::e2);
  CHECK(cellIndexToThcSquare(28) == thc::e4);
  CHECK(cellIndexToThcSquare(36) == thc::e5);
  CHECK(cellIndexToThcSquare(52) == thc::e7);

  // Start position projection (White=M, Black=O) and FEN export
  thc::ChessRules start;
  char proj[65];
  projectBoard(start, ColorMapping::WHITE_MAGENTA_BLACK_ORANGE, proj);
  const char* expected_start =
      "MMMMMMMMMMMMMMMM................................OOOOOOOOOOOOOOOO";
  CHECK(std::strcmp(proj, expected_start) == 0);
  CHECK(proj[12] == 'M');  // e2
  CHECK(proj[28] == '.');  // e4
  CHECK(proj[36] == '.');  // e5
  CHECK(proj[52] == 'O');  // e7

  char fen[128];
  CHECK(exportFen(start, fen, sizeof(fen)));
  CHECK(std::strcmp(fen, "rnbqkbnr/pppppppp/8/8/8/8/PPPPPPPP/RNBQKBNR w KQkq - 0 1") == 0);

  // 1. Normal move: e2e4
  char obs[65];
  std::memcpy(obs, proj, 65);
  obs[12] = '.';  // e2 vacated
  obs[28] = 'M';  // e4 occupied by White (M)
  MatchResult mr = matchObservation(start, obs);
  char uci[6];
  CHECK(mr.status == MatchStatus::UNIQUE_MATCH);
  formatMoveUci(mr.move, uci);
  CHECK(std::strcmp(uci, "e2e4") == 0);

  // 2. Capture: 1. e4 d5 2. exd5 (destination flips O -> M)
  thc::ChessRules cap_pos;
  thc::Move m;
  CHECK(m.TerseIn(&cap_pos, "e2e4"));
  cap_pos.PlayMove(m);
  CHECK(m.TerseIn(&cap_pos, "d7d5"));
  cap_pos.PlayMove(m);
  projectBoard(cap_pos, ColorMapping::WHITE_MAGENTA_BLACK_ORANGE, obs);
  CHECK(obs[28] == 'M');  // e4
  CHECK(obs[35] == 'O');  // d5 (Black pawn)
  obs[28] = '.';
  obs[35] = 'M';          // d5 flipped to White (M)
  mr = matchObservation(cap_pos, obs);
  CHECK(mr.status == MatchStatus::UNIQUE_MATCH);
  formatMoveUci(mr.move, uci);
  CHECK(std::strcmp(uci, "e4d5") == 0);
  CHECK(mr.move.capture != ' ');

  // 3. Castling: White kingside e1g1
  thc::ChessRules castle_pos;
  CHECK(castle_pos.Forsyth("r1bqkbnr/pppp1ppp/2n5/4p3/2B1P3/5N2/PPPP1PPP/RNBQK2R w KQkq - 2 3"));
  projectBoard(castle_pos, ColorMapping::WHITE_MAGENTA_BLACK_ORANGE, obs);
  obs[4] = '.';  // e1
  obs[7] = '.';  // h1
  obs[6] = 'M';  // g1
  obs[5] = 'M';  // f1
  mr = matchObservation(castle_pos, obs);
  CHECK(mr.status == MatchStatus::UNIQUE_MATCH);
  CHECK(isCastlingMove(mr.move));
  formatMoveUci(mr.move, uci);
  CHECK(std::strcmp(uci, "e1g1") == 0);

  // 4. En passant: 1. e4 a6 2. e5 d5 3. exd6
  thc::ChessRules ep_pos;
  CHECK(m.TerseIn(&ep_pos, "e2e4"));
  ep_pos.PlayMove(m);
  CHECK(m.TerseIn(&ep_pos, "a7a6"));
  ep_pos.PlayMove(m);
  CHECK(m.TerseIn(&ep_pos, "e4e5"));
  ep_pos.PlayMove(m);
  CHECK(m.TerseIn(&ep_pos, "d7d5"));
  ep_pos.PlayMove(m);
  projectBoard(ep_pos, ColorMapping::WHITE_MAGENTA_BLACK_ORANGE, obs);
  CHECK(obs[36] == 'M');  // e5
  CHECK(obs[35] == 'O');  // d5 victim
  obs[36] = '.';          // e5 vacated
  obs[35] = '.';          // d5 victim removed
  obs[43] = 'M';          // d6 landing
  mr = matchObservation(ep_pos, obs);
  CHECK(mr.status == MatchStatus::UNIQUE_MATCH);
  CHECK(isEnPassantMove(mr.move));
  CHECK(captureSquareCellIndex(mr.move) == 35);  // d5
  formatMoveUci(mr.move, uci);
  CHECK(std::strcmp(uci, "e5d6") == 0);

  // 5. NO_MATCH on unchanged, illegal (e2->e5), and unknown ('?') boards
  CHECK(matchObservation(start, proj).status == MatchStatus::NO_MATCH);
  std::memcpy(obs, proj, 65);
  obs[12] = '.';
  obs[36] = 'M';  // Illegal 3-square pawn jump e2->e5
  CHECK(matchObservation(start, obs).status == MatchStatus::NO_MATCH);
  std::memcpy(obs, proj, 65);
  obs[12] = '.';
  obs[28] = '?';  // Unknown cell
  CHECK(matchObservation(start, obs).status == MatchStatus::NO_MATCH);

  // 6. AMBIGUOUS_PROMOTION when pawn reaches rank 8
  thc::ChessRules promo_pos;
  CHECK(promo_pos.Forsyth("8/4P3/8/8/8/8/k6K/8 w - - 0 1"));
  projectBoard(promo_pos, ColorMapping::WHITE_MAGENTA_BLACK_ORANGE, obs);
  CHECK(obs[52] == 'M');  // e7
  obs[52] = '.';          // e7 vacated
  obs[60] = 'M';          // e8 occupied by promoted piece
  mr = matchObservation(promo_pos, obs);
  CHECK(mr.status == MatchStatus::AMBIGUOUS_PROMOTION);
  CHECK(mr.candidate_count == 4);
  thc::Move chosen;
  CHECK(resolvePromotion(mr, 'Q', chosen));
  formatMoveUci(chosen, uci);
  CHECK(std::strcmp(uci, "e7e8q") == 0);
  CHECK(resolvePromotion(mr, 'n', chosen));
  formatMoveUci(chosen, uci);
  CHECK(std::strcmp(uci, "e7e8n") == 0);
  CHECK(!resolvePromotion(mr, 'K', chosen));

  std::printf("[PASS] Rules Wrapper: projection, cell indices, normal/cap/castle/EP/NO_MATCH/AMBIGUOUS_PROMOTION\n");
  return true;
}

uint32_t hostNowMs() {
  using Clock = std::chrono::steady_clock;
  static const Clock::time_point kEpoch = Clock::now();
  const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
      Clock::now() - kEpoch);
  return static_cast<uint32_t>(elapsed.count());
}

uint32_t g_fake_clock_ms = 0;
uint32_t fakeAdvancingNowMs() {
  const uint32_t t = g_fake_clock_ms;
  g_fake_clock_ms += 25;  // Hits max_time_ms=50 on callback #2
  return t;
}

void countWatchdogFeed(void* userdata) {
  uint32_t* count = static_cast<uint32_t*>(userdata);
  if (count != nullptr) {
    ++(*count);
  }
}

bool isLegalThcMove(const thc::ChessRules& pos, thc::Move mv) {
  thc::ChessRules copy = pos;
  thc::MOVELIST legal;
  copy.GenLegalMoveList(&legal);
  for (int i = 0; i < legal.count; ++i) {
    if (legal.moves[i] == mv) {
      return true;
    }
  }
  return false;
}

// Check 4: Calibrated AI (mcu-max)
bool testCheck4CalibratedAi() {
  using namespace chess_robot::chess;

  // Prepare position after 1. e4 (Black to move)
  thc::ChessRules after_e4;
  thc::Move e2e4;
  CHECK(e2e4.TerseIn(&after_e4, "e2e4"));
  after_e4.PlayMove(e2e4);

  char fen_before[128];
  char fen_after[128];
  CHECK(exportFen(after_e4, fen_before, sizeof(fen_before)));

  // 1. DETERMINISTIC_TEST returns e7e5
  {
    AiConfig cfg;
    cfg.difficulty = AiDifficulty::DETERMINISTIC_TEST;
    const AiResult res = chooseBestMove(after_e4, cfg);
    char uci[6];
    CHECK(res.has_move && !res.used_fallback && !res.timed_out && !res.fen_failed);
    formatMoveUci(res.move, uci);
    CHECK(std::strcmp(uci, "e7e5") == 0);
    CHECK(isLegalThcMove(after_e4, res.move));
    CHECK(exportFen(after_e4, fen_after, sizeof(fen_after)));
    CHECK(std::strcmp(fen_before, fen_after) == 0);
  }

  // 2. EASY (150/2), MEDIUM (2000/4), HARD (16000/8)
  const AiDifficulty presets[] = {
      AiDifficulty::EASY,
      AiDifficulty::MEDIUM,
      AiDifficulty::HARD,
  };
  const char* names[] = {"EASY", "MEDIUM", "HARD"};
  for (size_t i = 0; i < 3; ++i) {
    uint32_t wdt_feeds = 0;
    AiConfig cfg;
    cfg.difficulty = presets[i];
    cfg.max_time_ms = 5000;
    cfg.now_ms = &hostNowMs;
    cfg.watchdog_feed = &countWatchdogFeed;
    cfg.userdata = &wdt_feeds;

    const AiPresetParams p = getAiPresetParams(presets[i]);
    const AiResult res = chooseBestMove(after_e4, cfg);
    char uci[6];
    CHECK(res.has_move && !res.fen_failed && !res.timed_out);
    CHECK(!res.used_fallback);
    CHECK(isLegalThcMove(after_e4, res.move));
    CHECK(res.callback_ticks > 0 && wdt_feeds == res.callback_ticks);
    CHECK(res.elapsed_ms < cfg.max_time_ms);

    // Confirm confirmedBoard was never mutated
    CHECK(exportFen(after_e4, fen_after, sizeof(fen_after)));
    CHECK(std::strcmp(fen_before, fen_after) == 0);

    formatMoveUci(res.move, uci);
    std::printf("  [AI] %s (nodes<=%lu, depth<=%lu): move=%s, ticks=%lu, elapsed=%lums\n",
                names[i],
                static_cast<unsigned long>(p.node_max),
                static_cast<unsigned long>(p.depth_max),
                uci,
                static_cast<unsigned long>(res.callback_ticks),
                static_cast<unsigned long>(res.elapsed_ms));
  }

  // 3a. Callback node-cap abort returns a valid fallback move
  {
    uint32_t wdt_feeds = 0;
    AiConfig cfg;
    cfg.difficulty = AiDifficulty::HARD;
    cfg.max_time_ms = 5000;
    cfg.max_callback_ticks = 5;
    cfg.watchdog_feed = &countWatchdogFeed;
    cfg.userdata = &wdt_feeds;

    const AiResult res = chooseBestMove(after_e4, cfg);
    CHECK(res.has_move && res.timed_out && res.used_fallback);
    CHECK(isLegalThcMove(after_e4, res.move));
    CHECK(res.callback_ticks >= 5 && wdt_feeds == res.callback_ticks);
  }

  // 3b. Time-cap abort (rollover-safe clock) returns a valid fallback move
  {
    g_fake_clock_ms = UINT32_MAX - 10U;  // Exercises uint32_t wraparound
    AiConfig cfg;
    cfg.difficulty = AiDifficulty::HARD;
    cfg.max_time_ms = 50;
    cfg.now_ms = &fakeAdvancingNowMs;

    const AiResult res = chooseBestMove(after_e4, cfg);
    CHECK(res.has_move && res.timed_out && res.used_fallback);
    CHECK(isLegalThcMove(after_e4, res.move));
    CHECK(res.elapsed_ms >= 50);
  }

  // 4. Pawn-promotion mapping from mcu-max -> thc (always promotes to Queen)
  {
    thc::ChessRules promo_pos;
    CHECK(promo_pos.Forsyth("8/4P3/8/8/8/8/k6K/8 w - - 0 1"));

    mcumax_move raw_promo;
    raw_promo.from = MCUMAX_SQUARE(4, 6);  // e7
    raw_promo.to = MCUMAX_SQUARE(4, 7);    // e8
    thc::Move mapped;
    char uci[6];
    CHECK(mapMcumaxMoveToThc(promo_pos, raw_promo, mapped));
    CHECK(mapped.special == thc::SPECIAL_PROMOTION_QUEEN);
    formatMoveUci(mapped, uci);
    CHECK(std::strcmp(uci, "e7e8q") == 0);
    CHECK(isLegalThcMove(promo_pos, mapped));

    // Also run mcu-max search on the promotion position (no-hash default)
    AiConfig cfg;
    cfg.difficulty = AiDifficulty::EASY;
    cfg.max_time_ms = 2000;
    cfg.now_ms = &hostNowMs;
    const AiResult res = chooseBestMove(promo_pos, cfg);
    CHECK(res.has_move && !res.timed_out && isLegalThcMove(promo_pos, res.move));
    formatMoveUci(res.move, uci);
    std::printf("  [AI] Promotion test position reply: %s\n", uci);
  }

  std::printf("[PASS] Check 4: Calibrated AI (DETERMINISTIC_TEST, EASY, MEDIUM, HARD, abort/fallback, promotion)\n");
  return true;
}

}  // namespace

int main() {
  std::printf("=== Chess Robot Milestone 1 Host Tests (Step 3) ===\n");
  const bool ok = testPinConstantsRevD() &&
                  testCheck1SafetyLockout() &&
                  testCheck2PerftAccuracy() &&
                  testCheck3ProtocolRejection() &&
                  testCheck4CalibratedAi() &&
                  testWaypointPlannerPrimitives() &&
                  testRulesWrapperProjectionAndMatcher();
  std::printf("Assertions: %d run, %d failed\n", g_tests_run, g_tests_failed);
  if (!ok || g_tests_failed != 0) {
    std::printf("RESULT: FAILED\n");
    return 1;
  }
  std::printf("RESULT: PASSED\n");
  return 0;
}
