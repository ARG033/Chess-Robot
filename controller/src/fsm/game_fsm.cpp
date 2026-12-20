#include "game_fsm.h"

#include <stdio.h>
#include <string.h>

namespace chess_robot {
namespace fsm {
namespace {

MovePlanRequest buildMovePlanRequest(thc::Move move) {
  MovePlanRequest req;
  req.from_sq = chess::thcSquareToCellIndex(move.src);
  req.to_sq = chess::thcSquareToCellIndex(move.dst);
  req.park_after = true;

  if (chess::isEnPassantMove(move)) {
    req.is_capture = true;
    req.is_en_passant = true;
    req.capture_sq = chess::captureSquareCellIndex(move);
  } else if (move.capture != ' ') {
    req.is_capture = true;
    req.capture_sq = req.to_sq;
  }

  if (chess::isCastlingMove(move)) {
    req.is_castling = true;
    switch (move.special) {
      case thc::SPECIAL_WK_CASTLING:
        req.rook_from_sq = 7;   // h1
        req.rook_to_sq = 5;     // f1
        break;
      case thc::SPECIAL_WQ_CASTLING:
        req.rook_from_sq = 0;   // a1
        req.rook_to_sq = 3;     // d1
        break;
      case thc::SPECIAL_BK_CASTLING:
        req.rook_from_sq = 63;  // h8
        req.rook_to_sq = 61;    // f8
        break;
      case thc::SPECIAL_BQ_CASTLING:
        req.rook_from_sq = 56;  // a8
        req.rook_to_sq = 59;    // d8
        break;
      default:
        req.is_castling = false;
        break;
    }
  }

  return req;
}

}  // namespace

GameFsm::GameFsm(const CalibrationConfig& cal, IActuator& actuator, const FsmConfig& cfg)
    : cal_(cal), actuator_(actuator), cfg_(cfg) {
  reset();
}

void GameFsm::reset() {
  state_ = FsmState::BOOT_SAFE;
  last_fault_ = FaultReason::NONE;
  game_over_reason_ = GameOverReason::NONE;
  last_parse_status_ = protocol::ParseStatus::OK;

  static_cast<thc::ChessPosition&>(confirmed_board_).Init();
  confirmed_board_.Init();

  latest_scan_ = LatestScan{};
  pending_ = PendingTransaction{};
  ambiguous_promo_ = chess::MatchResult{};
  waiting_promotion_choice_ = false;

  human_remaining_ms_ = cfg_.human_initial_time_ms;
  clock_last_ms_ = 0;
  clock_running_ = false;
  park_enter_ms_ = 0;
  park_timer_started_ = false;

  next_scan_id_ = 0;
  active_scan_id_ = 0;
  has_outgoing_cmd_ = false;
  outgoing_cmd_[0] = '\0';

  setPrompt("BOOT_SAFE: actuation locked");
}

bool GameFsm::loadReferenceFen(const char* fen) {
  if (fen == nullptr) {
    return false;
  }
  if (state_ != FsmState::BOOT_SAFE && state_ != FsmState::NEED_REFERENCE) {
    return false;
  }
  return confirmed_board_.Forsyth(fen);
}

void GameFsm::setPrompt(const char* text) {
  snprintf(prompt_, sizeof(prompt_), "%s", (text != nullptr) ? text : "");
}

void GameFsm::updateClock(uint32_t now_ms) {
  if (!clock_running_) {
    return;
  }
  if (state_ != FsmState::HUMAN_TURN && state_ != FsmState::CORRECT) {
    return;
  }
  const uint32_t elapsed = now_ms - clock_last_ms_;
  clock_last_ms_ = now_ms;
  if (elapsed >= human_remaining_ms_) {
    human_remaining_ms_ = 0;
    clock_running_ = false;
    game_over_reason_ = GameOverReason::HUMAN_TIMEOUT;
    state_ = FsmState::GAME_OVER;
    setPrompt("GAME_OVER: human timeout");
  } else {
    human_remaining_ms_ -= elapsed;
  }
}

void GameFsm::pauseClock(uint32_t now_ms) {
  updateClock(now_ms);
  clock_running_ = false;
}

void GameFsm::resumeClock(uint32_t now_ms) {
  if (human_remaining_ms_ == 0) {
    game_over_reason_ = GameOverReason::HUMAN_TIMEOUT;
    state_ = FsmState::GAME_OVER;
    setPrompt("GAME_OVER: human timeout");
    return;
  }
  clock_last_ms_ = now_ms;
  clock_running_ = true;
}

void GameFsm::queueScan() {
  ++next_scan_id_;
  active_scan_id_ = next_scan_id_;
  has_outgoing_cmd_ = protocol::formatScan(active_scan_id_, outgoing_cmd_, sizeof(outgoing_cmd_));
}

bool GameFsm::popOutgoingCommand(char* dst, size_t cap) {
  if (!has_outgoing_cmd_ || dst == nullptr || cap == 0) {
    return false;
  }
  const size_t len = strlen(outgoing_cmd_);
  if (len >= cap) {
    return false;
  }
  memcpy(dst, outgoing_cmd_, len + 1);
  has_outgoing_cmd_ = false;
  return true;
}

bool GameFsm::confirmReference(uint32_t now_ms) {
  (void)now_ms;
  if (state_ != FsmState::NEED_REFERENCE) {
    return false;
  }
  queueScan();
  state_ = FsmState::VERIFY_SETUP;
  setPrompt("VERIFY_SETUP: scanning initial board");
  return true;
}

bool GameFsm::onMoveButtonPressed(uint32_t now_ms) {
  // Ignore extra MOVE presses whenever the robot is busy or not waiting on human input.
  if (state_ != FsmState::HUMAN_TURN && state_ != FsmState::CORRECT) {
    return false;
  }
  pauseClock(now_ms);
  if (state_ == FsmState::GAME_OVER) {
    return false;
  }
  queueScan();
  state_ = FsmState::OBSERVE;
  setPrompt("OBSERVE: waiting for camera BOARD");
  return true;
}

protocol::ParseStatus GameFsm::onCameraLine(const char* line, size_t len, uint32_t now_ms) {
  updateClock(now_ms);

  const bool expect_id = (state_ == FsmState::VERIFY_SETUP ||
                          state_ == FsmState::OBSERVE ||
                          state_ == FsmState::VERIFY_REPLY);
  protocol::Message msg;
  const protocol::ParseStatus st =
      protocol::parseLine(line, len, msg, expect_id, active_scan_id_, true);
  last_parse_status_ = st;

  if (state_ == FsmState::VERIFY_SETUP) {
    if (st == protocol::ParseStatus::OK && msg.type == protocol::MsgType::BOARD) {
      latest_scan_.valid = true;
      latest_scan_.id = msg.id;
      memcpy(latest_scan_.cells, msg.cells, chess::kBoardCells + 1);
      latest_scan_.confidence = msg.confidence;
      latest_scan_.has_unknown = false;
      latest_scan_.error_reason[0] = '\0';

      char expected[chess::kBoardCells + 1];
      chess::projectBoard(confirmed_board_, cfg_.color_mapping, expected);
      if (memcmp(expected, msg.cells, chess::kBoardCells) == 0) {
        state_ = FsmState::HUMAN_TURN;
        resumeClock(now_ms);
        setPrompt("HUMAN_TURN: your move");
      } else {
        setPrompt("CORRECT: setup mismatch, align pieces");
        state_ = FsmState::NEED_REFERENCE;
      }
    } else if (st == protocol::ParseStatus::ERR_UNKNOWN_CELL ||
               (st == protocol::ParseStatus::OK && msg.type == protocol::MsgType::ERR)) {
      setPrompt("NEED_REFERENCE: camera error, retry setup");
      state_ = FsmState::NEED_REFERENCE;
    }
    return st;
  }

  if (state_ == FsmState::OBSERVE) {
    if (st == protocol::ParseStatus::OK && msg.type == protocol::MsgType::BOARD) {
      latest_scan_.valid = true;
      latest_scan_.id = msg.id;
      memcpy(latest_scan_.cells, msg.cells, chess::kBoardCells + 1);
      latest_scan_.confidence = msg.confidence;
      latest_scan_.has_unknown = false;
      latest_scan_.error_reason[0] = '\0';
      state_ = FsmState::VALIDATE;
      setPrompt("VALIDATE: checking legal moves");
    } else if (st == protocol::ParseStatus::ERR_UNKNOWN_CELL) {
      latest_scan_.valid = false;
      latest_scan_.id = msg.id;
      latest_scan_.has_unknown = true;
      snprintf(latest_scan_.error_reason, sizeof(latest_scan_.error_reason), "UNKNOWN_CELL");
      state_ = FsmState::CORRECT;
      resumeClock(now_ms);
      setPrompt("CORRECT: unclear cell (?), clear and press MOVE");
    } else if (st == protocol::ParseStatus::OK && msg.type == protocol::MsgType::ERR) {
      latest_scan_.valid = false;
      latest_scan_.id = msg.id;
      snprintf(latest_scan_.error_reason, sizeof(latest_scan_.error_reason), "%s", msg.reason);
      state_ = FsmState::CORRECT;
      resumeClock(now_ms);
      setPrompt("CORRECT: camera error, clear and press MOVE");
    }
    // Stale ID / truncated / oversized lines are ignored safely while staying in OBSERVE.
    return st;
  }

  if (state_ == FsmState::VERIFY_REPLY) {
    if (st == protocol::ParseStatus::OK && msg.type == protocol::MsgType::BOARD) {
      handleVerifyReply(msg, now_ms);
    } else if (st == protocol::ParseStatus::ERR_UNKNOWN_CELL ||
               (st == protocol::ParseStatus::OK && msg.type == protocol::MsgType::ERR)) {
      // Preserve pending transaction — robot may already have moved a piece.
      actuator_.emergencyStop();
      last_fault_ = FaultReason::CAMERA_ERROR;
      state_ = FsmState::MANUAL_ASSIST;
      setPrompt("MANUAL_ASSIST: verify failed, pending preserved");
    }
    return st;
  }

  return st;
}

bool GameFsm::submitPromotionChoice(char promo_piece, uint32_t now_ms) {
  (void)now_ms;
  if (state_ != FsmState::MANUAL_ASSIST || !waiting_promotion_choice_) {
    return false;
  }
  thc::Move chosen;
  if (!chess::resolvePromotion(ambiguous_promo_, promo_piece, chosen)) {
    return false;
  }
  waiting_promotion_choice_ = false;
  last_fault_ = FaultReason::NONE;
  confirmed_board_.PlayMove(chosen);
  checkGameOverAfterCommit();
  if (state_ != FsmState::GAME_OVER) {
    state_ = FsmState::THINK;
    setPrompt("THINK: human promotion committed");
  }
  return true;
}

void GameFsm::checkGameOverAfterCommit() {
  thc::TERMINAL term = thc::NOT_TERMINAL;
  if (confirmed_board_.Evaluate(term)) {
    if (term == thc::TERMINAL_WCHECKMATE || term == thc::TERMINAL_BCHECKMATE) {
      clock_running_ = false;
      game_over_reason_ = GameOverReason::CHECKMATE;
      state_ = FsmState::GAME_OVER;
      setPrompt("GAME_OVER: checkmate");
      return;
    }
    if (term == thc::TERMINAL_WSTALEMATE || term == thc::TERMINAL_BSTALEMATE) {
      clock_running_ = false;
      game_over_reason_ = GameOverReason::STALEMATE;
      state_ = FsmState::GAME_OVER;
      setPrompt("GAME_OVER: stalemate");
      return;
    }
  }
  thc::DRAWTYPE draw = thc::NOT_DRAW;
  if (confirmed_board_.IsDraw(true, draw)) {
    if (draw == thc::DRAWTYPE_INSUFFICIENT_AUTO) {
      clock_running_ = false;
      game_over_reason_ = GameOverReason::DRAW_INSUFFICIENT_MATERIAL;
      state_ = FsmState::GAME_OVER;
      setPrompt("GAME_OVER: insufficient material");
    } else if (draw == thc::DRAWTYPE_50MOVE) {
      clock_running_ = false;
      game_over_reason_ = GameOverReason::DRAW_50_MOVE;
      state_ = FsmState::GAME_OVER;
      setPrompt("GAME_OVER: 50-move draw");
    }
  }
}

void GameFsm::handleValidate(uint32_t now_ms) {
  const chess::MatchResult mr =
      chess::matchObservation(confirmed_board_, latest_scan_.cells, cfg_.color_mapping);

  if (mr.status == chess::MatchStatus::UNIQUE_MATCH) {
    confirmed_board_.PlayMove(mr.move);
    checkGameOverAfterCommit();
    if (state_ != FsmState::GAME_OVER) {
      state_ = FsmState::THINK;
      setPrompt("THINK: human move committed");
    }
    return;
  }

  if (mr.status == chess::MatchStatus::AMBIGUOUS_PROMOTION) {
    ambiguous_promo_ = mr;
    waiting_promotion_choice_ = true;
    last_fault_ = FaultReason::AWAITING_PROMOTION;
    state_ = FsmState::MANUAL_ASSIST;
    setPrompt("MANUAL_ASSIST: select promotion Q/R/B/N");
    return;
  }

  // Illegal, unchanged, or ambiguous non-promotion board: keep confirmedBoard untouched.
  state_ = FsmState::CORRECT;
  resumeClock(now_ms);
  setPrompt("CORRECT: illegal or unchanged move, retry");
}

void GameFsm::handleThink(uint32_t now_ms) {
  (void)now_ms;
  const chess::AiResult ai = chess::chooseBestMove(confirmed_board_, cfg_.ai);
  if (!ai.has_move) {
    checkGameOverAfterCommit();
    if (state_ != FsmState::GAME_OVER) {
      game_over_reason_ = GameOverReason::STALEMATE;
      state_ = FsmState::GAME_OVER;
      setPrompt("GAME_OVER: no legal reply");
    }
    return;
  }

  pending_.move = ai.move;
  pending_.expected_board = confirmed_board_;
  pending_.expected_board.PlayMove(ai.move);
  pending_.plan.clear();
  pending_.active = false;  // Becomes active right before EXECUTE

  state_ = FsmState::PLAN;
  setPrompt("PLAN: building waypoint sequence");
}

void GameFsm::handlePlan() {
  const MovePlanRequest req = buildMovePlanRequest(pending_.move);
  const PlanStatus st = WaypointPlanner::planMove(cal_, req, pending_.plan);
  if (st != PlanStatus::OK) {
    pending_.active = false;
    last_fault_ = (st == PlanStatus::ERR_INVALID_CALIBRATION)
                      ? FaultReason::INVALID_CALIBRATION
                      : FaultReason::PLAN_FAILED;
    state_ = FsmState::FAULT;
    setPrompt((st == PlanStatus::ERR_INVALID_CALIBRATION)
                  ? "FAULT: calibration invalid (locked out)"
                  : "FAULT: waypoint planning failed");
    return;
  }

  // Write active pending flag immediately before entering EXECUTE.
  pending_.active = true;
  state_ = FsmState::EXECUTE;
  setPrompt("EXECUTE: running planned move");
}

void GameFsm::handleExecute() {
  const ActuatorStatus st = actuator_.executePlan(cal_, pending_.plan);
  if (st != ActuatorStatus::OK) {
    // Preserve pending_ because hardware state may be uncertain after failure.
    actuator_.emergencyStop();
    last_fault_ = (st == ActuatorStatus::ERR_LOCKED_OUT)
                      ? FaultReason::INVALID_CALIBRATION
                      : FaultReason::ACTUATOR_FAILED;
    state_ = FsmState::FAULT;
    setPrompt("FAULT: actuator error, pending preserved");
    return;
  }
  state_ = FsmState::PARK;
  park_enter_ms_ = 0;
  park_timer_started_ = false;
  setPrompt("PARK: settling outside camera view");
}

void GameFsm::handlePark(uint32_t now_ms) {
  if (cfg_.park_settle_ms > 0) {
    if (!park_timer_started_) {
      park_enter_ms_ = now_ms;
      park_timer_started_ = true;
      return;
    }
    if (static_cast<uint32_t>(now_ms - park_enter_ms_) < cfg_.park_settle_ms) {
      return;
    }
  }
  park_timer_started_ = false;
  queueScan();
  state_ = FsmState::VERIFY_REPLY;
  setPrompt("VERIFY_REPLY: confirming robot move");
}

void GameFsm::handleVerifyReply(const protocol::Message& msg, uint32_t now_ms) {
  latest_scan_.valid = true;
  latest_scan_.id = msg.id;
  memcpy(latest_scan_.cells, msg.cells, chess::kBoardCells + 1);
  latest_scan_.confidence = msg.confidence;
  latest_scan_.has_unknown = false;
  latest_scan_.error_reason[0] = '\0';

  char expected[chess::kBoardCells + 1];
  chess::projectBoard(pending_.expected_board, cfg_.color_mapping, expected);
  if (memcmp(expected, msg.cells, chess::kBoardCells) != 0) {
    // Preserve pending_ — never overwrite confirmedBoard or blindly retry motion.
    actuator_.emergencyStop();
    last_fault_ = FaultReason::VERIFY_MISMATCH;
    state_ = FsmState::MANUAL_ASSIST;
    setPrompt("MANUAL_ASSIST: reply mismatch, pending preserved");
    return;
  }

  // Verified! Commit pending.expected_board to confirmedBoard and clear pending.
  confirmed_board_ = pending_.expected_board;
  pending_ = PendingTransaction{};
  last_fault_ = FaultReason::NONE;

  checkGameOverAfterCommit();
  if (state_ != FsmState::GAME_OVER) {
    state_ = FsmState::HUMAN_TURN;
    resumeClock(now_ms);
    setPrompt("HUMAN_TURN: your move");
  }
}

void GameFsm::tick(uint32_t now_ms) {
  updateClock(now_ms);

  switch (state_) {
    case FsmState::BOOT_SAFE:
      state_ = FsmState::NEED_REFERENCE;
      setPrompt("NEED_REFERENCE: align and confirm setup");
      break;
    case FsmState::VALIDATE:
      handleValidate(now_ms);
      break;
    case FsmState::THINK:
      handleThink(now_ms);
      break;
    case FsmState::PLAN:
      handlePlan();
      break;
    case FsmState::EXECUTE:
      handleExecute();
      break;
    case FsmState::PARK:
      handlePark(now_ms);
      break;
    case FsmState::NEED_REFERENCE:
    case FsmState::VERIFY_SETUP:
    case FsmState::HUMAN_TURN:
    case FsmState::OBSERVE:
    case FsmState::VERIFY_REPLY:
    case FsmState::CORRECT:
    case FsmState::MANUAL_ASSIST:
    case FsmState::FAULT:
    case FsmState::GAME_OVER:
      break;
  }
}

}  // namespace fsm
}  // namespace chess_robot
