#ifndef CHESS_ROBOT_GAME_FSM_H
#define CHESS_ROBOT_GAME_FSM_H

#include <stddef.h>
#include <stdint.h>

#include "../chess/chess_ai_wrapper.h"
#include "../chess/chess_rules_wrapper.h"
#include "../motion/actuator.h"
#include "../motion/calibration.h"
#include "../motion/waypoint_planner.h"
#include "../shared/protocol.h"

namespace chess_robot {
namespace fsm {

enum class FsmState : uint8_t {
  BOOT_SAFE = 0,
  NEED_REFERENCE,
  VERIFY_SETUP,
  HUMAN_TURN,
  OBSERVE,
  VALIDATE,
  THINK,
  PLAN,
  EXECUTE,
  PARK,
  VERIFY_REPLY,
  CORRECT,
  MANUAL_ASSIST,
  FAULT,
  GAME_OVER
};

inline const char* stateToString(FsmState s) {
  switch (s) {
    case FsmState::BOOT_SAFE:      return "BOOT_SAFE";
    case FsmState::NEED_REFERENCE: return "NEED_REFERENCE";
    case FsmState::VERIFY_SETUP:   return "VERIFY_SETUP";
    case FsmState::HUMAN_TURN:     return "HUMAN_TURN";
    case FsmState::OBSERVE:        return "OBSERVE";
    case FsmState::VALIDATE:       return "VALIDATE";
    case FsmState::THINK:          return "THINK";
    case FsmState::PLAN:           return "PLAN";
    case FsmState::EXECUTE:        return "EXECUTE";
    case FsmState::PARK:           return "PARK";
    case FsmState::VERIFY_REPLY:   return "VERIFY_REPLY";
    case FsmState::CORRECT:        return "CORRECT";
    case FsmState::MANUAL_ASSIST:  return "MANUAL_ASSIST";
    case FsmState::FAULT:          return "FAULT";
    case FsmState::GAME_OVER:      return "GAME_OVER";
  }
  return "UNKNOWN";
}

enum class FaultReason : uint8_t {
  NONE = 0,
  INVALID_CALIBRATION,
  PLAN_FAILED,
  ACTUATOR_FAILED,
  CAMERA_ERROR,
  VERIFY_MISMATCH,
  AWAITING_PROMOTION
};

enum class GameOverReason : uint8_t {
  NONE = 0,
  CHECKMATE,
  STALEMATE,
  DRAW_50_MOVE,
  DRAW_INSUFFICIENT_MATERIAL,
  HUMAN_TIMEOUT
};

// Slot 2: Raw camera observation (never commands motors directly).
struct LatestScan {
  bool valid = false;
  uint32_t id = 0;
  char cells[chess::kBoardCells + 1] = {};
  uint8_t confidence = 0;
  bool has_unknown = false;
  char error_reason[protocol::kMaxReasonLen + 1] = {};
};

// Slot 3: In-flight robot move transaction.
// Committed to confirmedBoard ONLY after VERIFY_REPLY matches expectedBoard.
// Preserved on FAULT / MANUAL_ASSIST so a partially executed move is never blindly repeated.
struct PendingTransaction {
  bool active = false;
  thc::Move move = {};
  thc::ChessRules expected_board;
  WaypointPlan plan;
};

struct FsmConfig {
  uint32_t human_initial_time_ms = 600000;  // 10 minutes default
  uint32_t park_settle_ms = 0;              // Set >0 in hardware phases
  chess::ColorMapping color_mapping = chess::ColorMapping::WHITE_MAGENTA_BLACK_ORANGE;
  chess::AiConfig ai = {};
};

// Non-blocking game controller FSM with strict 3-slot memory model.
// Pure C++17 — zero <Arduino.h>, zero String, zero runtime heap allocation.
class GameFsm {
 public:
  GameFsm(const CalibrationConfig& cal, IActuator& actuator, const FsmConfig& cfg = {});

  // Resets to BOOT_SAFE (no motion, clock paused, pending cleared, standard start position).
  void reset();

  // Operator confirms manual alignment and board setup (no auto-homing).
  // Transitions NEED_REFERENCE -> VERIFY_SETUP and queues SCAN,<id>.
  bool confirmReference(uint32_t now_ms);

  // Single MOVE button press (debounced falling edge supplied by caller).
  // Ignored while busy; pauses clock immediately and queues SCAN,<id>.
  bool onMoveButtonPressed(uint32_t now_ms);

  // Feeds one complete UART2 line (without trailing '\n') from the camera node.
  protocol::ParseStatus onCameraLine(const char* line, size_t len, uint32_t now_ms);

  // Resolves AMBIGUOUS_PROMOTION in MANUAL_ASSIST ('Q'/'R'/'B'/'N', case-insensitive).
  bool submitPromotionChoice(char promo_piece, uint32_t now_ms);

  // Advances non-blocking states (BOOT_SAFE, VALIDATE, THINK, PLAN, EXECUTE, PARK)
  // and updates the rollover-safe human clock.
  void tick(uint32_t now_ms);

  // Pops one queued outgoing camera command (e.g. "SCAN,1\n") into `dst`.
  bool popOutgoingCommand(char* dst, size_t cap);

  // Accessors (read-only inspection for LCD, Serial diagnostics, and host tests).
  FsmState state() const { return state_; }
  FaultReason lastFault() const { return last_fault_; }
  GameOverReason gameOverReason() const { return game_over_reason_; }
  const char* prompt() const { return prompt_; }

  // 3-slot read-only views
  const thc::ChessRules& confirmedBoard() const { return confirmed_board_; }
  const LatestScan& latestScan() const { return latest_scan_; }
  const PendingTransaction& pending() const { return pending_; }

  // Clock & scan sequence telemetry
  uint32_t humanRemainingMs() const { return human_remaining_ms_; }
  bool isHumanClockRunning() const { return clock_running_; }
  uint32_t lastScanId() const { return active_scan_id_; }
  protocol::ParseStatus lastParseStatus() const { return last_parse_status_; }

  // Test/setup helper to load a custom known position (only valid before play / in NEED_REFERENCE).
  bool loadReferenceFen(const char* fen);

 private:
  void updateClock(uint32_t now_ms);
  void pauseClock(uint32_t now_ms);
  void resumeClock(uint32_t now_ms);
  void queueScan();
  void setPrompt(const char* text);
  void checkGameOverAfterCommit();
  void handleValidate(uint32_t now_ms);
  void handleThink(uint32_t now_ms);
  void handlePlan();
  void handleExecute();
  void handlePark(uint32_t now_ms);
  void handleVerifyReply(const protocol::Message& msg, uint32_t now_ms);

  const CalibrationConfig& cal_;
  IActuator& actuator_;
  FsmConfig cfg_;

  FsmState state_ = FsmState::BOOT_SAFE;
  FaultReason last_fault_ = FaultReason::NONE;
  GameOverReason game_over_reason_ = GameOverReason::NONE;
  protocol::ParseStatus last_parse_status_ = protocol::ParseStatus::OK;

  // Mandatory 3-slot model
  thc::ChessRules confirmed_board_;
  LatestScan latest_scan_;
  PendingTransaction pending_;

  // Saved ambiguous promotion result while waiting in MANUAL_ASSIST
  chess::MatchResult ambiguous_promo_;
  bool waiting_promotion_choice_ = false;

  // Clock state (rollover-safe uint32_t millis subtraction)
  uint32_t human_remaining_ms_ = 0;
  uint32_t clock_last_ms_ = 0;
  bool clock_running_ = false;

  // Park settle timer
  uint32_t park_enter_ms_ = 0;
  bool park_timer_started_ = false;

  // Outgoing camera command buffer
  uint32_t next_scan_id_ = 0;
  uint32_t active_scan_id_ = 0;
  bool has_outgoing_cmd_ = false;
  char outgoing_cmd_[32] = {};

  char prompt_[64] = {};
};

}  // namespace fsm
}  // namespace chess_robot

#endif  // CHESS_ROBOT_GAME_FSM_H
