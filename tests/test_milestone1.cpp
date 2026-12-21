#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>

#include "chess/chess_ai_wrapper.h"
#include "chess/chess_rules_wrapper.h"
#include "fsm/game_fsm.h"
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

bool helperSetupToHumanTurn(chess_robot::fsm::GameFsm& fsm,
                            uint32_t& now_ms,
                            bool print_transcript) {
  using namespace chess_robot::fsm;
  using namespace chess_robot::protocol;
  using namespace chess_robot::chess;

  CHECK(fsm.state() == FsmState::BOOT_SAFE);
  fsm.tick(now_ms);
  CHECK(fsm.state() == FsmState::NEED_REFERENCE);
  CHECK(!fsm.isHumanClockRunning());

  CHECK(fsm.confirmReference(now_ms));
  CHECK(fsm.state() == FsmState::VERIFY_SETUP);

  char out_cmd[32];
  CHECK(fsm.popOutgoingCommand(out_cmd, sizeof(out_cmd)));
  if (print_transcript) {
    std::printf("  [TX -> CAM] %s", out_cmd);
  }
  char setup_cells[65];
  projectBoard(fsm.confirmedBoard(), ColorMapping::WHITE_MAGENTA_BLACK_ORANGE, setup_cells);
  char frame[kMaxLineLen + 1];
  CHECK(formatBoard(fsm.lastScanId(), setup_cells, 99, frame, sizeof(frame)));
  if (print_transcript) {
    std::printf("  [RX <- CAM] %s", frame);
  }
  CHECK(fsm.onCameraLine(frame, std::strlen(frame) - 1, now_ms) == ParseStatus::OK);
  CHECK(fsm.state() == FsmState::HUMAN_TURN);
  CHECK(fsm.isHumanClockRunning());
  return true;
}

// Check 5: Full Dry-Run Vertical Slice with sample transcript
bool testCheck5DryRunVerticalSlice() {
  using namespace chess_robot::fsm;
  using namespace chess_robot::protocol;
  using namespace chess_robot::chess;

  // Test-only valid calibration (firmware defaults remain valid = false).
  const chess_robot::CalibrationConfig cal = makeTestOnlyValidCalibration();
  chess_robot::MockActuator mock;
  FsmConfig cfg;
  cfg.human_initial_time_ms = 60000;  // 60 s
  cfg.ai.difficulty = AiDifficulty::DETERMINISTIC_TEST;

  GameFsm fsm(cal, mock, cfg);
  uint32_t now_ms = 1000;

  std::printf("--- Sample Dry-Run Vertical-Slice Transcript ---\n");
  CHECK(helperSetupToHumanTurn(fsm, now_ms, true));

  // Human thinks for 5,000 ms, then plays e2->e4 and presses MOVE button.
  now_ms += 5000;
  CHECK(fsm.onMoveButtonPressed(now_ms));
  CHECK(fsm.state() == FsmState::OBSERVE);
  CHECK(!fsm.isHumanClockRunning());
  const uint32_t paused_remaining = fsm.humanRemainingMs();
  CHECK(paused_remaining == 55000);
  // Extra MOVE press while busy must be ignored.
  CHECK(!fsm.onMoveButtonPressed(now_ms + 100));
  std::printf("  [BTN] MOVE pressed at t=%lums -> clock paused at %lums (extra presses ignored)\n",
              static_cast<unsigned long>(now_ms),
              static_cast<unsigned long>(paused_remaining));

  char out_cmd[32];
  CHECK(fsm.popOutgoingCommand(out_cmd, sizeof(out_cmd)));
  const uint32_t human_scan_id = fsm.lastScanId();
  CHECK(human_scan_id == 2);
  std::printf("  [TX -> CAM] %s", out_cmd);

  // Synthetic camera BOARD for 1. e2e4 (cell 12 -> 28)
  char cells[65];
  projectBoard(fsm.confirmedBoard(), ColorMapping::WHITE_MAGENTA_BLACK_ORANGE, cells);
  cells[12] = '.';  // e2 vacated
  cells[28] = 'M';  // e4 occupied by White (M)
  char frame[kMaxLineLen + 1];
  CHECK(formatBoard(human_scan_id, cells, 98, frame, sizeof(frame)));
  std::printf("  [RX <- CAM] %s", frame);
  CHECK(fsm.onCameraLine(frame, std::strlen(frame) - 1, now_ms) == ParseStatus::OK);
  CHECK(fsm.state() == FsmState::VALIDATE);

  // Advance clock time during robot work: human clock MUST stay paused!
  now_ms += 1000;
  fsm.tick(now_ms);  // VALIDATE -> commits e2e4 -> THINK
  CHECK(fsm.state() == FsmState::THINK);
  char fen_after_human[128];
  CHECK(exportFen(fsm.confirmedBoard(), fen_after_human, sizeof(fen_after_human)));
  std::printf("  [STATE] VALIDATE committed e2e4 (FEN: %s)\n", fen_after_human);

  now_ms += 500;
  fsm.tick(now_ms);  // THINK -> replies e7e5 -> PLAN
  CHECK(fsm.state() == FsmState::PLAN);
  char reply_uci[6];
  formatMoveUci(fsm.pending().move, reply_uci);
  CHECK(std::strcmp(reply_uci, "e7e5") == 0);
  CHECK(!fsm.pending().active);

  now_ms += 100;
  fsm.tick(now_ms);  // PLAN -> writes pending.active=true -> EXECUTE
  CHECK(fsm.state() == FsmState::EXECUTE);
  CHECK(fsm.pending().active);
  std::printf("  [PENDING] Active robot reply=%s (%zu waypoints planned)\n",
              reply_uci, fsm.pending().plan.count);

  now_ms += 100;
  fsm.tick(now_ms);  // EXECUTE -> MockActuator -> PARK
  CHECK(fsm.state() == FsmState::PARK);
  CHECK(mock.commandCount() == fsm.pending().plan.count);
  CHECK(!mock.magnetOn());
  std::printf("  [MOCK] Executed %zu waypoints; head parked at (%.1f, %.1f), magnet=%s\n",
              mock.commandCount(), mock.currentX(), mock.currentY(),
              mock.magnetOn() ? "ON" : "OFF");

  now_ms += 200;
  fsm.tick(now_ms);  // PARK -> auto-emit SCAN,<id+1> -> VERIFY_REPLY
  CHECK(fsm.state() == FsmState::VERIFY_REPLY);
  CHECK(fsm.lastScanId() == human_scan_id + 1);
  CHECK(fsm.popOutgoingCommand(out_cmd, sizeof(out_cmd)));
  std::printf("  [TX -> CAM] %s", out_cmd);

  // Feed verified BOARD matching e7e5 (cell 52 -> 36)
  CHECK(cells[52] == 'O' && cells[36] == '.');
  cells[52] = '.';
  cells[36] = 'O';
  CHECK(formatBoard(fsm.lastScanId(), cells, 99, frame, sizeof(frame)));
  std::printf("  [RX <- CAM] %s", frame);
  CHECK(fsm.onCameraLine(frame, std::strlen(frame) - 1, now_ms) == ParseStatus::OK);

  // Robot reply committed, pending cleared, human clock resumed with zero loss/bonus!
  CHECK(fsm.state() == FsmState::HUMAN_TURN);
  CHECK(!fsm.pending().active);
  CHECK(fsm.isHumanClockRunning());
  CHECK(fsm.humanRemainingMs() == paused_remaining);
  char fen_after_robot[128];
  CHECK(exportFen(fsm.confirmedBoard(), fen_after_robot, sizeof(fen_after_robot)));
  std::printf("  [STATE] VERIFY_REPLY matched -> committed %s, pending cleared, clock resumed at %lums\n",
              reply_uci, static_cast<unsigned long>(fsm.humanRemainingMs()));
  std::printf("  [FEN] %s\n", fen_after_robot);
  std::printf("------------------------------------------------\n");

  std::printf("[PASS] Check 5: Full Dry-Run Vertical Slice\n");
  return true;
}

// FSM fault & edge-case tests
bool testFsmFaultsAndEdgeCases() {
  using namespace chess_robot::fsm;
  using namespace chess_robot::protocol;
  using namespace chess_robot::chess;

  // 1. Illegal board and '?' board transition to CORRECT without mutating confirmedBoard
  {
    const chess_robot::CalibrationConfig cal = makeTestOnlyValidCalibration();
    chess_robot::MockActuator mock;
    FsmConfig cfg;
    cfg.human_initial_time_ms = 30000;
    GameFsm fsm(cal, mock, cfg);
    uint32_t now_ms = 100;
    CHECK(helperSetupToHumanTurn(fsm, now_ms, false));

    char start_fen[128];
    CHECK(exportFen(fsm.confirmedBoard(), start_fen, sizeof(start_fen)));

    // Illegal 3-square jump e2->e5
    now_ms += 2000;
    CHECK(fsm.onMoveButtonPressed(now_ms));
    char bad_cells[65];
    projectBoard(fsm.confirmedBoard(), ColorMapping::WHITE_MAGENTA_BLACK_ORANGE, bad_cells);
    bad_cells[12] = '.';
    bad_cells[36] = 'M';
    char frame[kMaxLineLen + 1];
    CHECK(formatBoard(fsm.lastScanId(), bad_cells, 95, frame, sizeof(frame)));
    CHECK(fsm.onCameraLine(frame, std::strlen(frame) - 1, now_ms) == ParseStatus::OK);
    fsm.tick(now_ms);
    CHECK(fsm.state() == FsmState::CORRECT);
    CHECK(fsm.isHumanClockRunning());
    CHECK(fsm.humanRemainingMs() == 28000);  // No bonus time!
    char fen_now[128];
    CHECK(exportFen(fsm.confirmedBoard(), fen_now, sizeof(fen_now)));
    CHECK(std::strcmp(start_fen, fen_now) == 0);

    // Unknown '?' cell -> CORRECT without mutating confirmedBoard
    now_ms += 1000;
    CHECK(fsm.onMoveButtonPressed(now_ms));
    CHECK(fsm.humanRemainingMs() == 27000);
    projectBoard(fsm.confirmedBoard(), ColorMapping::WHITE_MAGENTA_BLACK_ORANGE, bad_cells);
    bad_cells[12] = '?';
    CHECK(formatBoard(fsm.lastScanId(), bad_cells, 70, frame, sizeof(frame)));
    CHECK(fsm.onCameraLine(frame, std::strlen(frame) - 1, now_ms) == ParseStatus::ERR_UNKNOWN_CELL);
    CHECK(fsm.state() == FsmState::CORRECT);
    CHECK(fsm.isHumanClockRunning());
    CHECK(fsm.humanRemainingMs() == 27000);
    CHECK(exportFen(fsm.confirmedBoard(), fen_now, sizeof(fen_now)));
    CHECK(std::strcmp(start_fen, fen_now) == 0);
  }

  // 2. Pawn promotion ambiguity pauses for explicit Q/R/B/N before committing
  {
    const chess_robot::CalibrationConfig cal = makeTestOnlyValidCalibration();
    chess_robot::MockActuator mock;
    FsmConfig cfg;
    cfg.human_initial_time_ms = 30000;
    cfg.ai.difficulty = AiDifficulty::EASY;
    GameFsm fsm(cal, mock, cfg);
    CHECK(fsm.loadReferenceFen("8/4P3/8/8/8/8/k6K/8 w - - 0 1"));
    uint32_t now_ms = 100;
    CHECK(helperSetupToHumanTurn(fsm, now_ms, false));

    char before_fen[128];
    CHECK(exportFen(fsm.confirmedBoard(), before_fen, sizeof(before_fen)));

    CHECK(fsm.onMoveButtonPressed(now_ms));
    char promo_cells[65];
    projectBoard(fsm.confirmedBoard(), ColorMapping::WHITE_MAGENTA_BLACK_ORANGE, promo_cells);
    promo_cells[52] = '.';
    promo_cells[60] = 'M';  // e7 -> e8 ambiguous promotion
    char frame[kMaxLineLen + 1];
    CHECK(formatBoard(fsm.lastScanId(), promo_cells, 99, frame, sizeof(frame)));
    CHECK(fsm.onCameraLine(frame, std::strlen(frame) - 1, now_ms) == ParseStatus::OK);
    fsm.tick(now_ms);
    CHECK(fsm.state() == FsmState::MANUAL_ASSIST);
    CHECK(fsm.lastFault() == FaultReason::AWAITING_PROMOTION);
    CHECK(!fsm.isHumanClockRunning());
    // confirmedBoard must NOT have committed yet
    char fen_now[128];
    CHECK(exportFen(fsm.confirmedBoard(), fen_now, sizeof(fen_now)));
    CHECK(std::strcmp(before_fen, fen_now) == 0);
    // Reject invalid choice, then accept 'Q'
    CHECK(!fsm.submitPromotionChoice('X', now_ms));
    CHECK(fsm.submitPromotionChoice('Q', now_ms));
    CHECK(fsm.state() == FsmState::THINK);
    CHECK(fsm.confirmedBoard().squares[thc::e8] == 'Q');
  }

  // 3. VERIFY_REPLY mismatch halts motion, transitions to MANUAL_ASSIST, preserves pending
  {
    const chess_robot::CalibrationConfig cal = makeTestOnlyValidCalibration();
    chess_robot::MockActuator mock;
    FsmConfig cfg;
    cfg.human_initial_time_ms = 30000;
    cfg.ai.difficulty = AiDifficulty::DETERMINISTIC_TEST;
    GameFsm fsm(cal, mock, cfg);
    uint32_t now_ms = 100;
    CHECK(helperSetupToHumanTurn(fsm, now_ms, false));

    CHECK(fsm.onMoveButtonPressed(now_ms));
    char cells[65];
    projectBoard(fsm.confirmedBoard(), ColorMapping::WHITE_MAGENTA_BLACK_ORANGE, cells);
    cells[12] = '.';
    cells[28] = 'M';
    char frame[kMaxLineLen + 1];
    CHECK(formatBoard(fsm.lastScanId(), cells, 99, frame, sizeof(frame)));
    CHECK(fsm.onCameraLine(frame, std::strlen(frame) - 1, now_ms) == ParseStatus::OK);
    // Run VALIDATE -> THINK -> PLAN -> EXECUTE -> PARK -> VERIFY_REPLY
    for (int i = 0; i < 5; ++i) {
      fsm.tick(now_ms);
    }
    CHECK(fsm.state() == FsmState::VERIFY_REPLY);
    CHECK(fsm.pending().active);

    char fen_before_verify[128];
    CHECK(exportFen(fsm.confirmedBoard(), fen_before_verify, sizeof(fen_before_verify)));

    // Send mismatched BOARD (still shows pawn on e7 instead of e5!)
    CHECK(formatBoard(fsm.lastScanId(), cells, 99, frame, sizeof(frame)));
    CHECK(fsm.onCameraLine(frame, std::strlen(frame) - 1, now_ms) == ParseStatus::OK);
    CHECK(fsm.state() == FsmState::MANUAL_ASSIST);
    CHECK(fsm.lastFault() == FaultReason::VERIFY_MISMATCH);
    CHECK(fsm.pending().active);  // MUST be preserved!
    CHECK(mock.estopCount() == 1);
    CHECK(!mock.magnetOn());
    CHECK(!fsm.isHumanClockRunning());
    char fen_after_mismatch[128];
    CHECK(exportFen(fsm.confirmedBoard(), fen_after_mismatch, sizeof(fen_after_mismatch)));
    CHECK(std::strcmp(fen_before_verify, fen_after_mismatch) == 0);
  }

  // 4. Invalid calibration (valid == false) blocks execution before any actuator call
  {
    chess_robot::CalibrationConfig invalid_cal;  // Defaults to valid = false
    chess_robot::MockActuator mock;
    FsmConfig cfg;
    cfg.ai.difficulty = AiDifficulty::DETERMINISTIC_TEST;
    GameFsm fsm(invalid_cal, mock, cfg);
    uint32_t now_ms = 100;
    CHECK(helperSetupToHumanTurn(fsm, now_ms, false));

    CHECK(fsm.onMoveButtonPressed(now_ms));
    char cells[65];
    projectBoard(fsm.confirmedBoard(), ColorMapping::WHITE_MAGENTA_BLACK_ORANGE, cells);
    cells[12] = '.';
    cells[28] = 'M';
    char frame[kMaxLineLen + 1];
    CHECK(formatBoard(fsm.lastScanId(), cells, 99, frame, sizeof(frame)));
    CHECK(fsm.onCameraLine(frame, std::strlen(frame) - 1, now_ms) == ParseStatus::OK);
    fsm.tick(now_ms);  // VALIDATE -> THINK
    fsm.tick(now_ms);  // THINK -> PLAN
    fsm.tick(now_ms);  // PLAN fails -> FAULT (never enters EXECUTE!)
    CHECK(fsm.state() == FsmState::FAULT);
    CHECK(fsm.lastFault() == FaultReason::INVALID_CALIBRATION);
    CHECK(mock.commandCount() == 0);
    CHECK(mock.blockedCount() == 0);  // Blocked in PLAN before any actuator call!
    CHECK(!mock.magnetOn());
  }

  // 5. Rollover-safe human clock timeout triggers GAME_OVER
  {
    const chess_robot::CalibrationConfig cal = makeTestOnlyValidCalibration();
    chess_robot::MockActuator mock;
    FsmConfig cfg;
    cfg.human_initial_time_ms = 1000;
    GameFsm fsm(cal, mock, cfg);
    uint32_t now_ms = UINT32_MAX - 400U;
    CHECK(helperSetupToHumanTurn(fsm, now_ms, false));
    now_ms += 600U;  // Wraps past UINT32_MAX (600 ms elapsed)
    fsm.tick(now_ms);
    CHECK(fsm.state() == FsmState::HUMAN_TURN);
    CHECK(fsm.humanRemainingMs() == 400U);
    now_ms += 400U;
    fsm.tick(now_ms);
    CHECK(fsm.state() == FsmState::GAME_OVER);
    CHECK(fsm.gameOverReason() == GameOverReason::HUMAN_TIMEOUT);
    CHECK(fsm.humanRemainingMs() == 0U);
    CHECK(!fsm.isHumanClockRunning());
  }

  std::printf("[PASS] FSM Edge Cases: illegal/'?'->CORRECT, promo ambiguity, VERIFY_MISMATCH preserves pending, invalid cal lockout, clock rollover timeout\n");
  return true;
}

// 1. CalibrationConfig strict validation & zero-heap exportFen parity
bool testCalibrationStrictnessAndFenParity() {
  using namespace chess_robot::chess;

  const chess_robot::CalibrationConfig base = makeTestOnlyValidCalibration();
  CHECK(base.isMotionPermitted());

  {
    chess_robot::CalibrationConfig c = base;
    c.max_speed_mm_s_x = 0.0;
    CHECK(!c.isMotionPermitted());
  }
  {
    chess_robot::CalibrationConfig c = base;
    c.accel_mm_s2_y = 0.0;
    CHECK(!c.isMotionPermitted());
  }
  {
    chess_robot::CalibrationConfig c = base;
    c.dir_sign_x = 0;
    CHECK(!c.isMotionPermitted());
  }
  {
    chess_robot::CalibrationConfig c = base;
    c.servo_travel_us = 100;  // < kMinServoUs (500)
    CHECK(!c.isMotionPermitted());
  }
  {
    chess_robot::CalibrationConfig c = base;
    c.servo_pickup_us = 4000;  // > kMaxServoUs (2500)
    CHECK(!c.isMotionPermitted());
  }
  {
    chess_robot::CalibrationConfig c = base;
    c.steps_per_mm_x = NAN;
    CHECK(!c.isMotionPermitted());
  }

  // exportFen byte-for-byte parity with thc::ChessPosition::ForsythPublish()
  char fen_buf[128];
  const char* test_fens[] = {
      "rnbqkbnr/pppppppp/8/8/8/8/PPPPPPPP/RNBQKBNR w KQkq - 0 1",
      "rnbqkbnr/pppppppp/8/8/4P3/8/PPPP1PPP/RNBQKBNR b KQkq e3 0 1",
      "r3k2r/pppppppp/8/8/8/8/PPPPPPPP/R3K2R w Kq - 4 12",
      "7k/8/8/8/8/8/5Q2/6K1 w - - 99 50",
  };
  for (size_t i = 0; i < sizeof(test_fens) / sizeof(test_fens[0]); ++i) {
    thc::ChessRules board;
    CHECK(board.Forsyth(test_fens[i]));
    thc::ChessPosition copy_pos = board;
    const std::string ref = copy_pos.ForsythPublish();
    CHECK(exportFen(board, fen_buf, sizeof(fen_buf)));
    CHECK(std::strcmp(fen_buf, ref.c_str()) == 0);
  }

  // Undersized buffer rejection
  thc::ChessRules start;
  char tiny[16];
  CHECK(!exportFen(start, tiny, sizeof(tiny)));
  CHECK(tiny[0] == '\0');
  CHECK(!exportFen(start, nullptr, 128));
  CHECK(!exportFen(start, fen_buf, 0));

  std::printf("[PASS] Calibration strictness & zero-heap exportFen parity\n");
  return true;
}

// 2. Draw detection fixes (lone-king 50-move draw + threefold repetition)
bool testDrawDetectionFixes() {
  using namespace chess_robot::fsm;
  using namespace chess_robot::protocol;
  using namespace chess_robot::chess;

  // 2a. Lone-king 50-move draw (K+Q vs K must NOT be masked by DRAWTYPE_INSUFFICIENT)
  {
    const chess_robot::CalibrationConfig cal = makeTestOnlyValidCalibration();
    chess_robot::MockActuator mock;
    FsmConfig cfg;
    cfg.ai.difficulty = AiDifficulty::EASY;
    GameFsm fsm(cal, mock, cfg);
    CHECK(fsm.loadReferenceFen("7k/8/8/8/8/8/5Q2/6K1 w - - 99 50"));
    uint32_t now_ms = 100;
    CHECK(helperSetupToHumanTurn(fsm, now_ms, false));

    // White plays Qf2->g2 (halfmove clock 99 -> 100, Black still has h7).
    CHECK(fsm.onMoveButtonPressed(now_ms));
    char cells[65];
    projectBoard(fsm.confirmedBoard(), ColorMapping::WHITE_MAGENTA_BLACK_ORANGE, cells);
    CHECK(cells[13] == 'M' && cells[14] == '.');  // f2, g2
    cells[13] = '.';
    cells[14] = 'M';
    char frame[kMaxLineLen + 1];
    CHECK(formatBoard(fsm.lastScanId(), cells, 99, frame, sizeof(frame)));
    CHECK(fsm.onCameraLine(frame, std::strlen(frame) - 1, now_ms) == ParseStatus::OK);
    fsm.tick(now_ms);  // VALIDATE -> commits Qg2 -> halfmove_clock=100 -> GAME_OVER
    CHECK(fsm.state() == FsmState::GAME_OVER);
    CHECK(fsm.gameOverReason() == GameOverReason::DRAW_50_MOVE);
    CHECK(!fsm.isHumanClockRunning());
    CHECK(std::strcmp(fsm.lastMoveUci(), "f2g2") == 0);
  }

  // 2b. Forced threefold repetition through full GameFsm human+robot cycles.
  // Position: Black king on a8, Black pawn on a7 blocked by White Ba6, White Rc1
  // covers c-file. Black's ONLY legal move on every turn is a8 <-> b8!
  {
    const chess_robot::CalibrationConfig cal = makeTestOnlyValidCalibration();
    chess_robot::MockActuator mock;
    FsmConfig cfg;
    cfg.ai.difficulty = AiDifficulty::EASY;
    GameFsm fsm(cal, mock, cfg);
    CHECK(fsm.loadReferenceFen("k7/p7/B7/8/8/8/4K3/2R5 w - - 0 1"));
    uint32_t now_ms = 100;
    CHECK(helperSetupToHumanTurn(fsm, now_ms, false));

    // Cycle 1: Ke2-d2 Ka8-b8, Kd2-e2 Kb8-a8 (count = 2)
    // Cycle 2: Ke2-d2 Ka8-b8, Kd2-e2 Kb8-a8 (count = 3 -> DRAW_REPETITION)
    const int human_from[4] = {12, 11, 12, 11};  // e2, d2, e2, d2
    const int human_to[4]   = {11, 12, 11, 12};  // d2, e2, d2, e2
    const int black_from[4] = {56, 57, 56, 57};  // a8, b8, a8, b8
    const int black_to[4]   = {57, 56, 57, 56};  // b8, a8, b8, a8

    for (int i = 0; i < 4; ++i) {
      now_ms += 100;
      CHECK(fsm.onMoveButtonPressed(now_ms));
      char cells[65];
      projectBoard(fsm.confirmedBoard(), ColorMapping::WHITE_MAGENTA_BLACK_ORANGE, cells);
      CHECK(cells[human_from[i]] == 'M' && cells[human_to[i]] == '.');
      cells[human_from[i]] = '.';
      cells[human_to[i]] = 'M';
      char frame[kMaxLineLen + 1];
      CHECK(formatBoard(fsm.lastScanId(), cells, 99, frame, sizeof(frame)));
      CHECK(fsm.onCameraLine(frame, std::strlen(frame) - 1, now_ms) == ParseStatus::OK);
      for (int t = 0; t < 5; ++t) {
        fsm.tick(now_ms);
      }
      CHECK(fsm.state() == FsmState::VERIFY_REPLY);

      CHECK(cells[black_from[i]] == 'O' && cells[black_to[i]] == '.');
      cells[black_from[i]] = '.';
      cells[black_to[i]] = 'O';
      CHECK(formatBoard(fsm.lastScanId(), cells, 99, frame, sizeof(frame)));
      CHECK(fsm.onCameraLine(frame, std::strlen(frame) - 1, now_ms) == ParseStatus::OK);

      if (i < 3) {
        CHECK(fsm.state() == FsmState::HUMAN_TURN);
      } else {
        CHECK(fsm.state() == FsmState::GAME_OVER);
        CHECK(fsm.gameOverReason() == GameOverReason::DRAW_REPETITION);
        CHECK(!fsm.isHumanClockRunning());
      }
    }
  }

  std::printf("[PASS] Draw detection fixes (lone-king 50-move, threefold repetition)\n");
  return true;
}

// 3. Camera resilience, confidence gate, handshake/reboot, operator recovery, FEN legality
bool testCameraResilienceAndRecovery() {
  using namespace chess_robot::fsm;
  using namespace chess_robot::protocol;
  using namespace chess_robot::chess;

  // 3a. Scan timeout + retry + exhaustion in OBSERVE and VERIFY_REPLY
  {
    const chess_robot::CalibrationConfig cal = makeTestOnlyValidCalibration();
    chess_robot::MockActuator mock;
    FsmConfig cfg;
    cfg.human_initial_time_ms = 30000;
    cfg.scan_timeout_ms = 1000;
    cfg.max_scan_retries = 1;
    cfg.ai.difficulty = AiDifficulty::DETERMINISTIC_TEST;
    GameFsm fsm(cal, mock, cfg);
    uint32_t now_ms = 1000;
    CHECK(helperSetupToHumanTurn(fsm, now_ms, false));

    char out_cmd[32];
    CHECK(fsm.onMoveButtonPressed(now_ms));  // SCAN,2
    const uint32_t id1 = fsm.lastScanId();
    CHECK(fsm.popOutgoingCommand(out_cmd, sizeof(out_cmd)));

    // Timeout #1 -> retry emits SCAN,3 while staying in OBSERVE
    now_ms += 1000;
    fsm.tick(now_ms);
    CHECK(fsm.state() == FsmState::OBSERVE);
    CHECK(fsm.lastScanId() == id1 + 1);
    CHECK(fsm.scanRetriesUsed() == 1);
    CHECK(fsm.popOutgoingCommand(out_cmd, sizeof(out_cmd)));

    // Timeout #2 -> retries exhausted -> CORRECT + CAMERA_TIMEOUT + clock resumed
    now_ms += 1000;
    fsm.tick(now_ms);
    CHECK(fsm.state() == FsmState::CORRECT);
    CHECK(fsm.lastFault() == FaultReason::CAMERA_TIMEOUT);
    CHECK(fsm.isHumanClockRunning());

    // Now drive e2e4 into VERIFY_REPLY and exhaust timeout there
    CHECK(fsm.onMoveButtonPressed(now_ms));
    char cells[65];
    projectBoard(fsm.confirmedBoard(), ColorMapping::WHITE_MAGENTA_BLACK_ORANGE, cells);
    cells[12] = '.';
    cells[28] = 'M';
    char frame[kMaxLineLen + 1];
    CHECK(formatBoard(fsm.lastScanId(), cells, 99, frame, sizeof(frame)));
    CHECK(fsm.onCameraLine(frame, std::strlen(frame) - 1, now_ms) == ParseStatus::OK);
    for (int t = 0; t < 5; ++t) {
      fsm.tick(now_ms);
    }
    CHECK(fsm.state() == FsmState::VERIFY_REPLY);
    CHECK(fsm.pending().active);

    now_ms += 1000;
    fsm.tick(now_ms);  // Retry 1
    CHECK(fsm.state() == FsmState::VERIFY_REPLY);
    now_ms += 1000;
    fsm.tick(now_ms);  // Exhausted
    CHECK(fsm.state() == FsmState::MANUAL_ASSIST);
    CHECK(fsm.lastFault() == FaultReason::CAMERA_TIMEOUT);
    CHECK(fsm.pending().active);
    CHECK(mock.estopCount() == 1);

    // Operator recovery: retryVerifyReply -> re-enters VERIFY_REPLY and commits on match
    CHECK(fsm.retryVerifyReply(now_ms));
    CHECK(fsm.state() == FsmState::VERIFY_REPLY);
    cells[52] = '.';
    cells[36] = 'O';
    CHECK(formatBoard(fsm.lastScanId(), cells, 99, frame, sizeof(frame)));
    CHECK(fsm.onCameraLine(frame, std::strlen(frame) - 1, now_ms) == ParseStatus::OK);
    CHECK(fsm.state() == FsmState::HUMAN_TURN);
    CHECK(!fsm.pending().active);
    CHECK(std::strcmp(fsm.lastMoveUci(), "e7e5") == 0);
  }

  // 3b. Handshake (HELLO/READY) + unexpected camera reboot during OBSERVE
  {
    const chess_robot::CalibrationConfig cal = makeTestOnlyValidCalibration();
    chess_robot::MockActuator mock;
    FsmConfig cfg;
    cfg.max_scan_retries = 2;
    GameFsm fsm(cal, mock, cfg);
    uint32_t now_ms = 100;
    CHECK(helperSetupToHumanTurn(fsm, now_ms, false));

    // HELLO,1 -> enqueues READY,1\n
    char out_cmd[32];
    CHECK(fsm.requestCameraHandshake());
    CHECK(fsm.popOutgoingCommand(out_cmd, sizeof(out_cmd)));
    CHECK(std::strcmp(out_cmd, "HELLO,1\n") == 0);
    CHECK(fsm.onCameraLine("HELLO,1", 7, now_ms) == ParseStatus::OK);
    CHECK(fsm.popOutgoingCommand(out_cmd, sizeof(out_cmd)));
    CHECK(std::strcmp(out_cmd, "READY,1\n") == 0);

    // First READY,1 marks camera ready (reset count stays 0)
    CHECK(fsm.onCameraLine("READY,1", 7, now_ms) == ParseStatus::OK);
    CHECK(fsm.isCameraReady());
    CHECK(fsm.cameraResetCount() == 0);

    // Enter OBSERVE, receive unexpected READY,1 (brownout reboot)
    CHECK(fsm.onMoveButtonPressed(now_ms));
    const uint32_t prev_id = fsm.lastScanId();
    CHECK(fsm.popOutgoingCommand(out_cmd, sizeof(out_cmd)));
    CHECK(fsm.onCameraLine("READY,1", 7, now_ms) == ParseStatus::OK);
    CHECK(fsm.cameraResetCount() == 1);
    CHECK(fsm.state() == FsmState::OBSERVE);
    CHECK(fsm.lastScanId() == prev_id + 1);
    CHECK(fsm.popOutgoingCommand(out_cmd, sizeof(out_cmd)));
    char expected_scan[32];
    CHECK(formatScan(fsm.lastScanId(), expected_scan, sizeof(expected_scan)));
    CHECK(std::strcmp(out_cmd, expected_scan) == 0);
  }

  // 3c. Low confidence rejection in OBSERVE and VERIFY_REPLY + reconcilePending(true/false)
  {
    const chess_robot::CalibrationConfig cal = makeTestOnlyValidCalibration();
    chess_robot::MockActuator mock;
    FsmConfig cfg;
    cfg.min_confidence = 75;
    cfg.ai.difficulty = AiDifficulty::DETERMINISTIC_TEST;
    GameFsm fsm(cal, mock, cfg);
    uint32_t now_ms = 100;
    CHECK(helperSetupToHumanTurn(fsm, now_ms, false));

    char start_fen[128];
    CHECK(exportFen(fsm.confirmedBoard(), start_fen, sizeof(start_fen)));

    // Low confidence in OBSERVE -> CORRECT, confirmedBoard unchanged
    CHECK(fsm.onMoveButtonPressed(now_ms));
    char cells[65];
    projectBoard(fsm.confirmedBoard(), ColorMapping::WHITE_MAGENTA_BLACK_ORANGE, cells);
    cells[12] = '.';
    cells[28] = 'M';
    char frame[kMaxLineLen + 1];
    CHECK(formatBoard(fsm.lastScanId(), cells, 50, frame, sizeof(frame)));
    CHECK(fsm.onCameraLine(frame, std::strlen(frame) - 1, now_ms) == ParseStatus::OK);
    CHECK(fsm.state() == FsmState::CORRECT);
    CHECK(fsm.lastFault() == FaultReason::LOW_CONFIDENCE);
    char fen_now[128];
    CHECK(exportFen(fsm.confirmedBoard(), fen_now, sizeof(fen_now)));
    CHECK(std::strcmp(start_fen, fen_now) == 0);

    // Valid e2e4 -> VERIFY_REPLY -> low confidence -> MANUAL_ASSIST (pending preserved)
    CHECK(fsm.onMoveButtonPressed(now_ms));
    CHECK(formatBoard(fsm.lastScanId(), cells, 99, frame, sizeof(frame)));
    CHECK(fsm.onCameraLine(frame, std::strlen(frame) - 1, now_ms) == ParseStatus::OK);
    for (int t = 0; t < 5; ++t) {
      fsm.tick(now_ms);
    }
    CHECK(fsm.state() == FsmState::VERIFY_REPLY);
    CHECK(fsm.pending().active);

    char low_verify[kMaxLineLen + 1];
    CHECK(formatBoard(fsm.lastScanId(), cells, 40, low_verify, sizeof(low_verify)));
    CHECK(fsm.onCameraLine(low_verify, std::strlen(low_verify) - 1, now_ms) == ParseStatus::OK);
    CHECK(fsm.state() == FsmState::MANUAL_ASSIST);
    CHECK(fsm.lastFault() == FaultReason::LOW_CONFIDENCE);
    CHECK(fsm.pending().active);
    CHECK(mock.estopCount() == 1);

    // reconcilePending(true) commits pending move
    CHECK(fsm.reconcilePending(true, now_ms));
    CHECK(fsm.state() == FsmState::HUMAN_TURN);
    CHECK(!fsm.pending().active);
    CHECK(std::strcmp(fsm.lastMoveUci(), "e7e5") == 0);
  }

  // 3d. reconcilePending(false) -> NEED_REFERENCE -> confirmReference enters THINK (Black to move)
  {
    const chess_robot::CalibrationConfig cal = makeTestOnlyValidCalibration();
    chess_robot::MockActuator mock;
    FsmConfig cfg;
    cfg.ai.difficulty = AiDifficulty::DETERMINISTIC_TEST;
    GameFsm fsm(cal, mock, cfg);
    uint32_t now_ms = 100;
    CHECK(helperSetupToHumanTurn(fsm, now_ms, false));

    CHECK(fsm.onMoveButtonPressed(now_ms));
    char cells[65];
    projectBoard(fsm.confirmedBoard(), ColorMapping::WHITE_MAGENTA_BLACK_ORANGE, cells);
    cells[12] = '.';
    cells[28] = 'M';
    char frame[kMaxLineLen + 1];
    CHECK(formatBoard(fsm.lastScanId(), cells, 99, frame, sizeof(frame)));
    CHECK(fsm.onCameraLine(frame, std::strlen(frame) - 1, now_ms) == ParseStatus::OK);
    for (int t = 0; t < 5; ++t) {
      fsm.tick(now_ms);
    }
    CHECK(fsm.state() == FsmState::VERIFY_REPLY);
    CHECK(formatBoard(fsm.lastScanId(), cells, 99, frame, sizeof(frame)));
    CHECK(fsm.onCameraLine(frame, std::strlen(frame) - 1, now_ms) == ParseStatus::OK);
    CHECK(fsm.state() == FsmState::MANUAL_ASSIST);
    CHECK(fsm.pending().active);

    // Cannot clearFaultToNeedReference from MANUAL_ASSIST / while pending active
    CHECK(!fsm.clearFaultToNeedReference());

    CHECK(fsm.reconcilePending(false, now_ms));
    CHECK(fsm.state() == FsmState::NEED_REFERENCE);
    CHECK(!fsm.pending().active);
    CHECK(fsm.confirmReference(now_ms));
    CHECK(fsm.state() == FsmState::VERIFY_SETUP);
    // Board still reflects after 1. e2e4 (Black to move -> enters THINK)
    CHECK(formatBoard(fsm.lastScanId(), cells, 99, frame, sizeof(frame)));
    CHECK(fsm.onCameraLine(frame, std::strlen(frame) - 1, now_ms) == ParseStatus::OK);
    CHECK(fsm.state() == FsmState::THINK);
  }

  // 3e. clearFaultToNeedReference() + loadReferenceFen() legality guard
  {
    chess_robot::CalibrationConfig invalid_cal;
    chess_robot::MockActuator mock;
    FsmConfig cfg;
    cfg.ai.difficulty = AiDifficulty::DETERMINISTIC_TEST;
    GameFsm fsm(invalid_cal, mock, cfg);

    // Reject illegal FEN (no kings) without touching confirmedBoard
    char start_fen[128];
    CHECK(exportFen(fsm.confirmedBoard(), start_fen, sizeof(start_fen)));
    CHECK(!fsm.loadReferenceFen("8/8/8/8/8/8/8/8 w - - 0 1"));
    char fen_after[128];
    CHECK(exportFen(fsm.confirmedBoard(), fen_after, sizeof(fen_after)));
    CHECK(std::strcmp(start_fen, fen_after) == 0);
    CHECK(fsm.loadReferenceFen("rnbqkbnr/pppppppp/8/8/8/8/PPPPPPPP/RNBQKBNR w KQkq - 0 1"));

    // Drive invalid_cal into FAULT (PLAN fails before EXECUTE -> pending_.active == false)
    uint32_t now_ms = 100;
    CHECK(helperSetupToHumanTurn(fsm, now_ms, false));
    CHECK(fsm.onMoveButtonPressed(now_ms));
    char cells[65];
    projectBoard(fsm.confirmedBoard(), ColorMapping::WHITE_MAGENTA_BLACK_ORANGE, cells);
    cells[12] = '.';
    cells[28] = 'M';
    char frame[kMaxLineLen + 1];
    CHECK(formatBoard(fsm.lastScanId(), cells, 99, frame, sizeof(frame)));
    CHECK(fsm.onCameraLine(frame, std::strlen(frame) - 1, now_ms) == ParseStatus::OK);
    fsm.tick(now_ms);  // VALIDATE -> THINK
    fsm.tick(now_ms);  // THINK -> PLAN
    fsm.tick(now_ms);  // PLAN -> FAULT
    CHECK(fsm.state() == FsmState::FAULT);
    CHECK(!fsm.pending().active);
    CHECK(fsm.clearFaultToNeedReference());
    CHECK(fsm.state() == FsmState::NEED_REFERENCE);
  }

  std::printf("[PASS] Camera resilience, confidence gate, handshake/reboot, operator recovery, FEN legality\n");
  return true;
}

// 4. UX fields (lastMoveUci, basketCount, robot promotion) & non-blocking MockActuator
bool testUxFieldsAndNonBlockingActuator() {
  using namespace chess_robot::fsm;
  using namespace chess_robot::protocol;
  using namespace chess_robot::chess;

  // 4a. Robot capture increments basketCount and triggers near-full warning
  {
    const chess_robot::CalibrationConfig cal = makeTestOnlyValidCalibration();
    chess_robot::MockActuator mock;
    FsmConfig cfg;
    cfg.basket_warn_threshold = 1;
    cfg.ai.difficulty = AiDifficulty::EASY;
    GameFsm fsm(cal, mock, cfg);
    // Forced unique legal capture for Black: e3xd2 (Black king stalemated by Qg6).
    CHECK(fsm.loadReferenceFen("7k/8/6Q1/8/8/4p3/3PP3/7K b - - 0 1"));
    uint32_t now_ms = 100;
    fsm.tick(now_ms);  // BOOT_SAFE -> NEED_REFERENCE
    CHECK(fsm.confirmReference(now_ms));
    char cells[65];
    projectBoard(fsm.confirmedBoard(), ColorMapping::WHITE_MAGENTA_BLACK_ORANGE, cells);
    char frame[kMaxLineLen + 1];
    CHECK(formatBoard(fsm.lastScanId(), cells, 99, frame, sizeof(frame)));
    CHECK(fsm.onCameraLine(frame, std::strlen(frame) - 1, now_ms) == ParseStatus::OK);
    CHECK(fsm.state() == FsmState::THINK);

    for (int t = 0; t < 4; ++t) {
      fsm.tick(now_ms);
    }
    CHECK(fsm.state() == FsmState::VERIFY_REPLY);
    // e3 (cell 20) -> d2 (cell 11)
    CHECK(cells[20] == 'O' && cells[11] == 'M');
    cells[20] = '.';
    cells[11] = 'O';
    CHECK(formatBoard(fsm.lastScanId(), cells, 99, frame, sizeof(frame)));
    CHECK(fsm.onCameraLine(frame, std::strlen(frame) - 1, now_ms) == ParseStatus::OK);
    CHECK(fsm.state() == FsmState::HUMAN_TURN);
    CHECK(std::strcmp(fsm.lastMoveUci(), "e3d2") == 0);
    CHECK(fsm.basketCount() == 1);
    CHECK(fsm.isBasketNearFull());
    fsm.clearBasketCount();
    CHECK(fsm.basketCount() == 0);
    CHECK(!fsm.isBasketNearFull());
  }

  // 4b. Robot promotion pauses in MANUAL_ASSIST when pause_on_robot_promotion = true
  {
    const chess_robot::CalibrationConfig cal = makeTestOnlyValidCalibration();
    chess_robot::MockActuator mock;
    FsmConfig cfg;
    cfg.pause_on_robot_promotion = true;
    cfg.ai.difficulty = AiDifficulty::EASY;
    GameFsm fsm(cal, mock, cfg);
    // Forced unique pawn promotion for Black: e2e1q (Black king stalemated by Qg6).
    CHECK(fsm.loadReferenceFen("7k/8/6Q1/8/8/8/4p3/7K b - - 0 1"));
    uint32_t now_ms = 100;
    fsm.tick(now_ms);  // BOOT_SAFE -> NEED_REFERENCE
    CHECK(fsm.confirmReference(now_ms));
    char cells[65];
    projectBoard(fsm.confirmedBoard(), ColorMapping::WHITE_MAGENTA_BLACK_ORANGE, cells);
    char frame[kMaxLineLen + 1];
    CHECK(formatBoard(fsm.lastScanId(), cells, 99, frame, sizeof(frame)));
    CHECK(fsm.onCameraLine(frame, std::strlen(frame) - 1, now_ms) == ParseStatus::OK);
    CHECK(fsm.state() == FsmState::THINK);

    for (int t = 0; t < 4; ++t) {
      fsm.tick(now_ms);
    }
    CHECK(fsm.state() == FsmState::VERIFY_REPLY);
    // e2 (cell 12) -> e1 (cell 4)
    CHECK(cells[12] == 'O' && cells[4] == '.');
    cells[12] = '.';
    cells[4] = 'O';
    CHECK(formatBoard(fsm.lastScanId(), cells, 99, frame, sizeof(frame)));
    CHECK(fsm.onCameraLine(frame, std::strlen(frame) - 1, now_ms) == ParseStatus::OK);
    CHECK(fsm.state() == FsmState::MANUAL_ASSIST);
    CHECK(fsm.lastFault() == FaultReason::AWAITING_ROBOT_PROMOTION_SWAP);
    CHECK(fsm.isWaitingRobotPromotionSwap());
    CHECK(std::strcmp(fsm.lastMoveUci(), "e2e1q") == 0);
    CHECK(!fsm.isHumanClockRunning());
    CHECK(fsm.confirmRobotPromotionSwap(now_ms));
    CHECK(!fsm.isWaitingRobotPromotionSwap());
    CHECK(fsm.state() == FsmState::HUMAN_TURN);
    CHECK(fsm.isHumanClockRunning());
  }

  // 4c. Non-blocking MockActuator step-by-step + mid-move emergencyStop() + ERR_MAGNET_TIMEOUT
  {
    const chess_robot::CalibrationConfig cal = makeTestOnlyValidCalibration();
    chess_robot::MockActuator mock;
    mock.setStepByStep(true);
    FsmConfig cfg;
    cfg.ai.difficulty = AiDifficulty::DETERMINISTIC_TEST;
    GameFsm fsm(cal, mock, cfg);
    uint32_t now_ms = 1000;
    CHECK(helperSetupToHumanTurn(fsm, now_ms, false));

    CHECK(fsm.onMoveButtonPressed(now_ms));
    char cells[65];
    projectBoard(fsm.confirmedBoard(), ColorMapping::WHITE_MAGENTA_BLACK_ORANGE, cells);
    cells[12] = '.';
    cells[28] = 'M';
    char frame[kMaxLineLen + 1];
    CHECK(formatBoard(fsm.lastScanId(), cells, 99, frame, sizeof(frame)));
    CHECK(fsm.onCameraLine(frame, std::strlen(frame) - 1, now_ms) == ParseStatus::OK);
    fsm.tick(now_ms);  // VALIDATE -> THINK
    fsm.tick(now_ms);  // THINK -> PLAN
    fsm.tick(now_ms);  // PLAN -> EXECUTE
    CHECK(fsm.state() == FsmState::EXECUTE);
    fsm.tick(now_ms);  // Step 1
    fsm.tick(now_ms);  // Step 2
    CHECK(fsm.state() == FsmState::EXECUTE);
    CHECK(mock.isBusy());
    CHECK(mock.commandCount() == 2);

    // Mid-move emergency stop preserves pending and halts actuator
    fsm.emergencyStop("FAULT: operator stop");
    CHECK(fsm.state() == FsmState::FAULT);
    CHECK(!mock.isBusy());
    CHECK(!mock.magnetOn());
    CHECK(fsm.pending().active);
    CHECK(!fsm.clearFaultToNeedReference());  // Refused while pending is active

    // Direct magnet timeout check (max_magnet_on_ms = 5000)
    mock.clearLog();
    chess_robot::WaypointPlan plan;
    chess_robot::Waypoint wp_on;
    wp_on.op = chess_robot::WaypointOp::MAGNET_ON;
    chess_robot::Waypoint wp_wait;
    wp_wait.op = chess_robot::WaypointOp::WAIT_SETTLE;
    wp_wait.duration_ms = 100;
    CHECK(plan.push(wp_on) && plan.push(wp_wait));

    CHECK(mock.startPlan(cal, plan, 1000) == chess_robot::ActuatorStatus::OK);
    CHECK(mock.update(cal, 1000) == chess_robot::ActuatorStatus::OK);  // MAGNET_ON at t=1000
    CHECK(mock.magnetOn());
    CHECK(mock.update(cal, 1000 + cal.max_magnet_on_ms) ==
          chess_robot::ActuatorStatus::ERR_MAGNET_TIMEOUT);
    CHECK(!mock.magnetOn());
    CHECK(!mock.isBusy());
  }

  std::printf("[PASS] UX fields (lastMoveUci, basketCount, robot promo) & non-blocking MockActuator\n");
  return true;
}

}  // namespace

int main() {
  std::printf("=== Chess Robot Milestone 1 Host Tests (Full Phase 1 Suite) ===\n");
  const bool ok = testPinConstantsRevD() &&
                  testCheck1SafetyLockout() &&
                  testCheck2PerftAccuracy() &&
                  testCheck3ProtocolRejection() &&
                  testCheck4CalibratedAi() &&
                  testCheck5DryRunVerticalSlice() &&
                  testWaypointPlannerPrimitives() &&
                  testRulesWrapperProjectionAndMatcher() &&
                  testFsmFaultsAndEdgeCases() &&
                  testCalibrationStrictnessAndFenParity() &&
                  testDrawDetectionFixes() &&
                  testCameraResilienceAndRecovery() &&
                  testUxFieldsAndNonBlockingActuator();
  std::printf("Assertions: %d run, %d failed\n", g_tests_run, g_tests_failed);
  if (!ok || g_tests_failed != 0) {
    std::printf("RESULT: FAILED\n");
    return 1;
  }
  std::printf("RESULT: PASSED\n");
  return 0;
}
