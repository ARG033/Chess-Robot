// Host-only simulator bridge driving the REAL controller/src/ C++ modules.
// Keeps CalibrationConfig::valid = false in production firmware; constructs a
// local test-only valid calibration strictly inside this simulator executable.

#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include "chess/chess_ai_wrapper.h"
#include "chess/chess_rules_wrapper.h"
#include "fsm/game_fsm.h"
#include "motion/calibration.h"
#include "motion/mock_actuator.h"
#include "motion/waypoint_planner.h"
#include "shared/protocol.h"

namespace {

using chess_robot::CalibrationConfig;
using chess_robot::MockActuator;
using chess_robot::Waypoint;
using chess_robot::WaypointOp;
using chess_robot::chess::AiDifficulty;
using chess_robot::chess::ColorMapping;
using chess_robot::chess::cellIndexToThcSquare;
using chess_robot::chess::captureSquareCellIndex;
using chess_robot::chess::exportFen;
using chess_robot::chess::formatMoveUci;
using chess_robot::chess::isCastlingMove;
using chess_robot::chess::isEnPassantMove;
using chess_robot::chess::isPromotionMove;
using chess_robot::chess::kBoardCells;
using chess_robot::chess::projectBoard;
using chess_robot::chess::thcSquareToCellIndex;
using chess_robot::fsm::FaultReason;
using chess_robot::fsm::FsmConfig;
using chess_robot::fsm::FsmState;
using chess_robot::fsm::GameFsm;
using chess_robot::fsm::GameOverReason;
using chess_robot::fsm::stateToString;
using chess_robot::protocol::ParseStatus;
using chess_robot::protocol::formatBoard;
using chess_robot::protocol::kMaxLineLen;
using chess_robot::protocol::statusToString;

constexpr ColorMapping kColorMapping = ColorMapping::WHITE_MAGENTA_BLACK_ORANGE;
constexpr uint32_t kDefaultHumanTimeMs = 600000;  // 10 minutes
constexpr uint32_t kDefaultAiMaxTimeMs = 5000;

uint32_t hostNowMs() {
  using Clock = std::chrono::steady_clock;
  static const Clock::time_point kEpoch = Clock::now();
  const auto elapsed =
      std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - kEpoch);
  return static_cast<uint32_t>(elapsed.count());
}

// Local simulator-only valid calibration matching Rev D nominal CAD coordinates.
// Production firmware MUST keep CalibrationConfig::valid = false.
CalibrationConfig makeSimOnlyValidCalibration() {
  CalibrationConfig cal;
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

const char* difficultyToString(AiDifficulty d) {
  switch (d) {
    case AiDifficulty::DETERMINISTIC_TEST: return "DETERMINISTIC_TEST";
    case AiDifficulty::EASY:               return "EASY";
    case AiDifficulty::MEDIUM:             return "MEDIUM";
    case AiDifficulty::HARD:               return "HARD";
  }
  return "UNKNOWN";
}

bool parseDifficulty(const std::string& raw, AiDifficulty& out) {
  std::string upper;
  upper.reserve(raw.size());
  for (unsigned char c : raw) {
    upper.push_back(static_cast<char>(std::toupper(c)));
  }
  if (upper == "EASY") {
    out = AiDifficulty::EASY;
    return true;
  }
  if (upper == "MEDIUM") {
    out = AiDifficulty::MEDIUM;
    return true;
  }
  if (upper == "HARD") {
    out = AiDifficulty::HARD;
    return true;
  }
  if (upper == "DETERMINISTIC_TEST") {
    out = AiDifficulty::DETERMINISTIC_TEST;
    return true;
  }
  return false;
}

const char* faultToString(FaultReason f) {
  switch (f) {
    case FaultReason::NONE:                return "NONE";
    case FaultReason::INVALID_CALIBRATION: return "INVALID_CALIBRATION";
    case FaultReason::PLAN_FAILED:         return "PLAN_FAILED";
    case FaultReason::ACTUATOR_FAILED:     return "ACTUATOR_FAILED";
    case FaultReason::CAMERA_ERROR:        return "CAMERA_ERROR";
    case FaultReason::VERIFY_MISMATCH:     return "VERIFY_MISMATCH";
    case FaultReason::AWAITING_PROMOTION:  return "AWAITING_PROMOTION";
  }
  return "UNKNOWN";
}

const char* gameOverToString(GameOverReason g) {
  switch (g) {
    case GameOverReason::NONE:                       return "NONE";
    case GameOverReason::CHECKMATE:                  return "CHECKMATE";
    case GameOverReason::STALEMATE:                  return "STALEMATE";
    case GameOverReason::DRAW_50_MOVE:               return "DRAW_50_MOVE";
    case GameOverReason::DRAW_INSUFFICIENT_MATERIAL: return "DRAW_INSUFFICIENT_MATERIAL";
    case GameOverReason::HUMAN_TIMEOUT:              return "HUMAN_TIMEOUT";
  }
  return "UNKNOWN";
}

const char* zPoseToString(WaypointOp op) {
  switch (op) {
    case WaypointOp::SERVO_TRAVEL:         return "TRAVEL";
    case WaypointOp::SERVO_PICKUP:         return "PICKUP";
    case WaypointOp::SERVO_BASKET_RELEASE: return "BASKET_RELEASE";
    default:                               return "TRAVEL";
  }
}

uint16_t zPoseToUs(const CalibrationConfig& cal, WaypointOp op) {
  switch (op) {
    case WaypointOp::SERVO_TRAVEL:         return cal.servo_travel_us;
    case WaypointOp::SERVO_PICKUP:         return cal.servo_pickup_us;
    case WaypointOp::SERVO_BASKET_RELEASE: return cal.servo_basket_release_us;
    default:                               return cal.servo_travel_us;
  }
}

std::string jsonEscape(const std::string& s) {
  std::string out;
  out.reserve(s.size() + 8);
  for (unsigned char c : s) {
    switch (c) {
      case '"':  out += "\\\""; break;
      case '\\': out += "\\\\"; break;
      case '\b': out += "\\b"; break;
      case '\f': out += "\\f"; break;
      case '\n': out += "\\n"; break;
      case '\r': out += "\\r"; break;
      case '\t': out += "\\t"; break;
      default:
        if (c < 0x20) {
          char buf[8];
          std::snprintf(buf, sizeof(buf), "\\u%04x", c);
          out += buf;
        } else {
          out.push_back(static_cast<char>(c));
        }
        break;
    }
  }
  return out;
}

std::string trim(const std::string& s) {
  size_t a = 0;
  while (a < s.size() && std::isspace(static_cast<unsigned char>(s[a]))) {
    ++a;
  }
  size_t b = s.size();
  while (b > a && std::isspace(static_cast<unsigned char>(s[b - 1]))) {
    --b;
  }
  return s.substr(a, b - a);
}

std::string stripTrailingNewlines(const std::string& s) {
  size_t end = s.size();
  while (end > 0 && (s[end - 1] == '\n' || s[end - 1] == '\r')) {
    --end;
  }
  return s.substr(0, end);
}

std::string cellIndexToName(uint8_t cell) {
  char buf[3];
  buf[0] = static_cast<char>('a' + (cell & 0x07U));
  buf[1] = static_cast<char>('1' + ((cell >> 3U) & 0x07U));
  buf[2] = '\0';
  return std::string(buf);
}

bool parseSquareName(const std::string& s, size_t offset, uint8_t& out_cell) {
  if (offset + 2 > s.size()) {
    return false;
  }
  const char f = static_cast<char>(std::tolower(static_cast<unsigned char>(s[offset])));
  const char r = s[offset + 1];
  if (f < 'a' || f > 'h' || r < '1' || r > '8') {
    return false;
  }
  out_cell = static_cast<uint8_t>((r - '1') * 8 + (f - 'a'));
  return true;
}

// Lightweight flat-JSON string value extractor for simple command objects like
// {"cmd":"move","uci":"e2e4"} (zero external deps).
bool extractJsonString(const std::string& json, const std::string& key, std::string& out) {
  const std::string needle = "\"" + key + "\"";
  size_t pos = json.find(needle);
  if (pos == std::string::npos) {
    return false;
  }
  pos = json.find(':', pos + needle.size());
  if (pos == std::string::npos) {
    return false;
  }
  ++pos;
  while (pos < json.size() && std::isspace(static_cast<unsigned char>(json[pos]))) {
    ++pos;
  }
  if (pos >= json.size() || json[pos] != '"') {
    return false;
  }
  ++pos;
  std::string val;
  while (pos < json.size()) {
    const char c = json[pos++];
    if (c == '\\' && pos < json.size()) {
      const char esc = json[pos++];
      switch (esc) {
        case '"':  val.push_back('"'); break;
        case '\\': val.push_back('\\'); break;
        case '/':  val.push_back('/'); break;
        case 'n':  val.push_back('\n'); break;
        case 'r':  val.push_back('\r'); break;
        case 't':  val.push_back('\t'); break;
        default:   val.push_back(esc); break;
      }
    } else if (c == '"') {
      out = val;
      return true;
    } else {
      val.push_back(c);
    }
  }
  return false;
}

struct ParsedCommand {
  std::string cmd;
  std::string arg;
};

ParsedCommand parseInputLine(const std::string& raw) {
  const std::string line = trim(raw);
  ParsedCommand out;
  if (line.empty()) {
    return out;
  }
  if (line.front() == '{') {
    extractJsonString(line, "cmd", out.cmd);
    for (char& c : out.cmd) {
      c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    }
    if (out.cmd == "start") {
      extractJsonString(line, "difficulty", out.arg);
      if (out.arg.empty()) {
        extractJsonString(line, "arg", out.arg);
      }
    } else if (out.cmd == "move") {
      extractJsonString(line, "uci", out.arg);
      if (out.arg.empty()) {
        extractJsonString(line, "arg", out.arg);
      }
    } else if (out.cmd == "promote") {
      extractJsonString(line, "piece", out.arg);
      if (out.arg.empty()) {
        extractJsonString(line, "arg", out.arg);
      }
    }
    return out;
  }

  std::istringstream iss(line);
  iss >> out.cmd;
  for (char& c : out.cmd) {
    c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  }
  iss >> out.arg;
  return out;
}

struct UartEntry {
  std::string dir;   // "TX" or "RX"
  std::string line;
};

struct FsmTraceEntry {
  std::string state;
  std::string prompt;
};

struct WaypointEntry {
  size_t index = 0;
  std::string op;
  double x = 0.0;
  double y = 0.0;
  std::string z;
  uint16_t z_us = 0;
  bool magnet = false;
  uint32_t duration_ms = 0;
};

struct MoveInfo {
  bool valid = false;
  std::string uci;
  std::string from;
  std::string to;
  uint8_t from_sq = 0;
  uint8_t to_sq = 0;
  char piece = '.';
  bool is_capture = false;
  int capture_sq = -1;
  std::string capture_sq_name;
  char captured_piece = '\0';
  bool is_en_passant = false;
  bool is_castling = false;
  int rook_from_sq = -1;
  int rook_to_sq = -1;
  std::string rook_from;
  std::string rook_to;
  bool is_promotion = false;
  char promotion_piece = '\0';
};

MoveInfo describeMove(const thc::ChessRules& before, thc::Move mv) {
  MoveInfo info;
  info.valid = true;
  char uci[6] = {};
  formatMoveUci(mv, uci);
  info.uci = uci;
  info.from_sq = thcSquareToCellIndex(mv.src);
  info.to_sq = thcSquareToCellIndex(mv.dst);
  info.from = cellIndexToName(info.from_sq);
  info.to = cellIndexToName(info.to_sq);
  info.piece = before.squares[static_cast<int>(mv.src)];
  if (info.piece == ' ') {
    info.piece = '.';
  }

  if (isEnPassantMove(mv)) {
    info.is_capture = true;
    info.is_en_passant = true;
    const uint8_t cap_sq = captureSquareCellIndex(mv);
    info.capture_sq = cap_sq;
    info.capture_sq_name = cellIndexToName(cap_sq);
    const char victim = before.squares[static_cast<int>(cellIndexToThcSquare(cap_sq))];
    info.captured_piece = (victim == ' ') ? '\0' : victim;
  } else if (mv.capture != ' ') {
    info.is_capture = true;
    info.capture_sq = info.to_sq;
    info.capture_sq_name = info.to;
    info.captured_piece = mv.capture;
  }

  if (isCastlingMove(mv)) {
    info.is_castling = true;
    switch (mv.special) {
      case thc::SPECIAL_WK_CASTLING:
        info.rook_from_sq = 7;
        info.rook_to_sq = 5;
        break;
      case thc::SPECIAL_WQ_CASTLING:
        info.rook_from_sq = 0;
        info.rook_to_sq = 3;
        break;
      case thc::SPECIAL_BK_CASTLING:
        info.rook_from_sq = 63;
        info.rook_to_sq = 61;
        break;
      case thc::SPECIAL_BQ_CASTLING:
        info.rook_from_sq = 56;
        info.rook_to_sq = 59;
        break;
      default:
        info.is_castling = false;
        break;
    }
    if (info.is_castling) {
      info.rook_from = cellIndexToName(static_cast<uint8_t>(info.rook_from_sq));
      info.rook_to = cellIndexToName(static_cast<uint8_t>(info.rook_to_sq));
    }
  }

  if (isPromotionMove(mv)) {
    info.is_promotion = true;
    switch (mv.special) {
      case thc::SPECIAL_PROMOTION_QUEEN:  info.promotion_piece = 'q'; break;
      case thc::SPECIAL_PROMOTION_ROOK:   info.promotion_piece = 'r'; break;
      case thc::SPECIAL_PROMOTION_BISHOP: info.promotion_piece = 'b'; break;
      case thc::SPECIAL_PROMOTION_KNIGHT: info.promotion_piece = 'n'; break;
      default: break;
    }
  }
  return info;
}

std::vector<char> extractBoardArray(const thc::ChessRules& board) {
  std::vector<char> arr(kBoardCells, '.');
  for (uint8_t cell = 0; cell < kBoardCells; ++cell) {
    const thc::Square sq = cellIndexToThcSquare(cell);
    const char piece = board.squares[static_cast<int>(sq)];
    arr[cell] = (piece == ' ') ? '.' : piece;
  }
  return arr;
}

bool isKingInCheck(const thc::ChessRules& board) {
  thc::ChessRules copy = board;
  const thc::Square king_sq = copy.WhiteToPlay() ? copy.wking_square : copy.bking_square;
  return copy.AttackedSquare(king_sq, !copy.WhiteToPlay());
}

std::vector<std::string> getLegalMovesUci(const thc::ChessRules& board) {
  thc::ChessRules copy = board;
  thc::MOVELIST list;
  copy.GenLegalMoveList(&list);
  std::vector<std::string> out;
  out.reserve(static_cast<size_t>(list.count));
  for (int i = 0; i < list.count; ++i) {
    char uci[6] = {};
    formatMoveUci(list.moves[i], uci);
    out.emplace_back(uci);
  }
  return out;
}

void writeBoardArrayJson(std::ostringstream& os, const std::vector<char>& arr) {
  os << '[';
  for (size_t i = 0; i < arr.size(); ++i) {
    if (i > 0) os << ',';
    os << '"' << arr[i] << '"';
  }
  os << ']';
}

void writeCharListJson(std::ostringstream& os, const std::vector<char>& arr) {
  os << '[';
  for (size_t i = 0; i < arr.size(); ++i) {
    if (i > 0) os << ',';
    os << '"' << arr[i] << '"';
  }
  os << ']';
}

void writeMoveInfoJson(std::ostringstream& os, const MoveInfo& m) {
  if (!m.valid) {
    os << "null";
    return;
  }
  os << '{'
     << "\"uci\":\"" << jsonEscape(m.uci) << "\","
     << "\"from\":\"" << m.from << "\","
     << "\"to\":\"" << m.to << "\","
     << "\"from_sq\":" << static_cast<unsigned>(m.from_sq) << ','
     << "\"to_sq\":" << static_cast<unsigned>(m.to_sq) << ','
     << "\"piece\":\"" << m.piece << "\","
     << "\"is_capture\":" << (m.is_capture ? "true" : "false") << ','
     << "\"capture_sq\":" << m.capture_sq << ','
     << "\"capture_sq_name\":\"" << m.capture_sq_name << "\","
     << "\"captured_piece\":";
  if (m.captured_piece != '\0') {
    os << '"' << m.captured_piece << '"';
  } else {
    os << "null";
  }
  os << ",\"is_en_passant\":" << (m.is_en_passant ? "true" : "false") << ','
     << "\"is_castling\":" << (m.is_castling ? "true" : "false") << ','
     << "\"rook_from_sq\":" << m.rook_from_sq << ','
     << "\"rook_to_sq\":" << m.rook_to_sq << ','
     << "\"rook_from\":\"" << m.rook_from << "\","
     << "\"rook_to\":\"" << m.rook_to << "\","
     << "\"is_promotion\":" << (m.is_promotion ? "true" : "false") << ','
     << "\"promotion_piece\":";
  if (m.promotion_piece != '\0') {
    os << '"' << m.promotion_piece << '"';
  } else {
    os << "null";
  }
  os << '}';
}

struct TurnArtifacts {
  std::vector<UartEntry> uart_log;
  std::vector<FsmTraceEntry> fsm_trace;
  std::vector<WaypointEntry> waypoints;
  MoveInfo human_move;
  MoveInfo ai_move;
  bool has_board_after_human = false;
  std::vector<char> board_after_human;
  uint32_t ai_elapsed_ms = 0;
  bool move_accepted = false;
  bool has_move_accepted = false;
  std::string error;
};

class Simulator {
 public:
  Simulator() : cal_(makeSimOnlyValidCalibration()) {
    const CalibrationConfig firmware_default;
    firmware_default_valid_ = firmware_default.valid;
    rebuildFsm(AiDifficulty::MEDIUM);
  }

  void emitBootEvent() {
    TurnArtifacts art;
    recordState(art);
    emitEvent(true, "boot", art);
  }

  void handleCommand(const std::string& raw_line) {
    const ParsedCommand pc = parseInputLine(raw_line);
    if (pc.cmd.empty()) {
      return;
    }

    if (pc.cmd == "quit" || pc.cmd == "exit") {
      TurnArtifacts art;
      recordState(art);
      emitEvent(true, "quit", art);
      running_ = false;
      return;
    }

    if (pc.cmd == "reset") {
      captured_by_human_.clear();
      captured_by_robot_.clear();
      pending_promotion_uci_.clear();
      last_promo_board_valid_ = false;
      rebuildFsm(difficulty_);
      TurnArtifacts art;
      recordState(art);
      emitEvent(true, "reset", art);
      return;
    }

    if (pc.cmd == "status") {
      const uint32_t now_ms = hostNowMs();
      fsm_->tick(now_ms);
      TurnArtifacts art;
      emitEvent(true, "status", art);
      return;
    }

    if (pc.cmd == "start") {
      AiDifficulty diff = difficulty_;
      if (!pc.arg.empty() && !parseDifficulty(pc.arg, diff)) {
        TurnArtifacts art;
        art.error = "Invalid difficulty (expected EASY, MEDIUM, or HARD)";
        emitEvent(false, "start", art);
        return;
      }

      difficulty_ = diff;
      captured_by_human_.clear();
      captured_by_robot_.clear();
      pending_promotion_uci_.clear();
      last_promo_board_valid_ = false;
      rebuildFsm(difficulty_);

      TurnArtifacts art;
      const uint32_t now_ms = hostNowMs();
      recordState(art);  // BOOT_SAFE

      fsm_->tick(now_ms);  // BOOT_SAFE -> NEED_REFERENCE
      recordState(art);

      if (!fsm_->confirmReference(now_ms)) {
        art.error = "Failed to confirm initial reference";
        emitEvent(false, "start", art);
        return;
      }
      recordState(art);  // VERIFY_SETUP
      drainOutgoingTx(art);

      char setup_cells[kBoardCells + 1];
      projectBoard(fsm_->confirmedBoard(), kColorMapping, setup_cells);
      char frame[kMaxLineLen + 1];
      if (!formatBoard(fsm_->lastScanId(), setup_cells, 99, frame, sizeof(frame))) {
        art.error = "Failed to format initial BOARD frame";
        emitEvent(false, "start", art);
        return;
      }
      const std::string rx_line = stripTrailingNewlines(frame);
      art.uart_log.push_back({"RX", rx_line});
      const ParseStatus pst = fsm_->onCameraLine(rx_line.c_str(), rx_line.size(), now_ms);
      if (pst != ParseStatus::OK) {
        art.error = std::string("Protocol parse failed: ") + statusToString(pst);
        emitEvent(false, "start", art);
        return;
      }
      recordState(art);  // HUMAN_TURN
      emitEvent(true, "start", art);
      return;
    }

    if (pc.cmd == "move") {
      handleMove(pc.arg);
      return;
    }

    if (pc.cmd == "promote") {
      handlePromote(pc.arg);
      return;
    }

    TurnArtifacts art;
    art.error = "Unknown command: " + pc.cmd;
    emitEvent(false, pc.cmd, art);
  }

  bool isRunning() const { return running_; }

 private:
  void rebuildFsm(AiDifficulty diff) {
    difficulty_ = diff;
    mock_ = MockActuator{};
    FsmConfig cfg;
    cfg.human_initial_time_ms = kDefaultHumanTimeMs;
    cfg.park_settle_ms = 0;
    cfg.color_mapping = kColorMapping;
    cfg.ai.difficulty = difficulty_;
    cfg.ai.max_time_ms = kDefaultAiMaxTimeMs;
    cfg.ai.now_ms = &hostNowMs;
    fsm_.emplace(cal_, mock_, cfg);
  }

  void recordState(TurnArtifacts& art) const {
    const std::string s = stateToString(fsm_->state());
    const std::string p = fsm_->prompt();
    if (!art.fsm_trace.empty() &&
        art.fsm_trace.back().state == s &&
        art.fsm_trace.back().prompt == p) {
      return;
    }
    art.fsm_trace.push_back({s, p});
  }

  void drainOutgoingTx(TurnArtifacts& art) {
    char out_cmd[32];
    while (fsm_->popOutgoingCommand(out_cmd, sizeof(out_cmd))) {
      art.uart_log.push_back({"TX", stripTrailingNewlines(out_cmd)});
    }
  }

  void captureWaypointsFromMock(double start_x,
                                double start_y,
                                WaypointOp start_z,
                                TurnArtifacts& art) const {
    double cur_x = start_x;
    double cur_y = start_y;
    WaypointOp cur_z = start_z;
    bool cur_magnet = false;

    const size_t count = mock_.commandCount();
    art.waypoints.reserve(count);
    for (size_t i = 0; i < count; ++i) {
      const Waypoint& wp = mock_.at(i);
      switch (wp.op) {
        case WaypointOp::MOVE_XY:
          cur_x = wp.x_mm;
          cur_y = wp.y_mm;
          break;
        case WaypointOp::SERVO_TRAVEL:
        case WaypointOp::SERVO_PICKUP:
        case WaypointOp::SERVO_BASKET_RELEASE:
          cur_z = wp.op;
          break;
        case WaypointOp::MAGNET_ON:
          cur_magnet = true;
          break;
        case WaypointOp::MAGNET_OFF:
          cur_magnet = false;
          break;
        case WaypointOp::WAIT_SETTLE:
          break;
      }
      WaypointEntry e;
      e.index = i;
      e.op = chess_robot::waypointOpToString(wp.op);
      e.x = cur_x;
      e.y = cur_y;
      e.z = zPoseToString(cur_z);
      e.z_us = zPoseToUs(cal_, cur_z);
      e.magnet = cur_magnet;
      e.duration_ms = wp.duration_ms;
      art.waypoints.push_back(e);
    }
  }

  void handleMove(const std::string& raw_uci) {
    TurnArtifacts art;
    if (fsm_->state() != FsmState::HUMAN_TURN && fsm_->state() != FsmState::CORRECT) {
      if (fsm_->state() == FsmState::BOOT_SAFE || fsm_->state() == FsmState::NEED_REFERENCE) {
        art.error = "Game not started; send start <EASY|MEDIUM|HARD> first";
      } else if (fsm_->state() == FsmState::MANUAL_ASSIST &&
                 fsm_->lastFault() == FaultReason::AWAITING_PROMOTION) {
        art.error = "Awaiting promotion choice; send promote <q|r|b|n>";
      } else {
        art.error = std::string("Cannot accept move in state ") + stateToString(fsm_->state());
      }
      emitEvent(false, "move", art);
      return;
    }

    std::string uci;
    for (unsigned char c : raw_uci) {
      uci.push_back(static_cast<char>(std::tolower(c)));
    }
    uint8_t from_sq = 0;
    uint8_t to_sq = 0;
    if ((uci.size() != 4 && uci.size() != 5) ||
        !parseSquareName(uci, 0, from_sq) ||
        !parseSquareName(uci, 2, to_sq)) {
      art.error = "Invalid UCI format (expected e.g. e2e4 or e7e8q)";
      emitEvent(false, "move", art);
      return;
    }
    char inline_promo = '\0';
    if (uci.size() == 5) {
      const char p = uci[4];
      if (p != 'q' && p != 'r' && p != 'b' && p != 'n') {
        art.error = "Invalid promotion piece (expected q, r, b, or n)";
        emitEvent(false, "move", art);
        return;
      }
      inline_promo = p;
    }

    const thc::ChessRules before_human = fsm_->confirmedBoard();
    const uint32_t now_ms = hostNowMs();

    // Synthesize the camera BOARD observation using a local copy of confirmedBoard.
    // For legal moves (including castling, en passant, promotion), project the exact
    // resulting color board. For illegal moves, project a naive src->dst displacement
    // so the REAL GameFsm::handleValidate rejects it and transitions to CORRECT.
    char observed_cells[kBoardCells + 1];
    thc::ChessRules scratch = before_human;
    thc::Move synth_move;
    bool synth_legal = false;
    MoveInfo human_candidate;

    if (synth_move.TerseIn(&scratch, uci.c_str())) {
      human_candidate = describeMove(before_human, synth_move);
      scratch.PlayMove(synth_move);
      projectBoard(scratch, kColorMapping, observed_cells);
      synth_legal = true;
    } else if (inline_promo == '\0') {
      // Check if this is a 4-char pawn promotion like "e7e8" (camera sees identical color).
      const std::string try_q = uci + "q";
      if (synth_move.TerseIn(&scratch, try_q.c_str())) {
        scratch.PlayMove(synth_move);
        projectBoard(scratch, kColorMapping, observed_cells);
        synth_legal = true;
      }
    }

    if (!synth_legal) {
      projectBoard(before_human, kColorMapping, observed_cells);
      if (from_sq != to_sq && observed_cells[from_sq] != '.') {
        observed_cells[to_sq] = observed_cells[from_sq];
        observed_cells[from_sq] = '.';
      }
    }

    if (!fsm_->onMoveButtonPressed(now_ms)) {
      art.error = "MOVE button ignored by FSM";
      emitEvent(false, "move", art);
      return;
    }
    recordState(art);  // OBSERVE
    drainOutgoingTx(art);

    char frame[kMaxLineLen + 1];
    if (!formatBoard(fsm_->lastScanId(), observed_cells, 98, frame, sizeof(frame))) {
      art.error = "Failed to format synthetic BOARD frame";
      emitEvent(false, "move", art);
      return;
    }
    const std::string rx_line = stripTrailingNewlines(frame);
    art.uart_log.push_back({"RX", rx_line});
    const ParseStatus pst = fsm_->onCameraLine(rx_line.c_str(), rx_line.size(), now_ms);
    if (pst != ParseStatus::OK) {
      art.error = std::string("Protocol parse failed: ") + statusToString(pst);
      emitEvent(false, "move", art);
      return;
    }
    recordState(art);  // VALIDATE

    fsm_->tick(now_ms);  // VALIDATE -> THINK | GAME_OVER | MANUAL_ASSIST | CORRECT
    recordState(art);

    if (fsm_->state() == FsmState::CORRECT) {
      art.has_move_accepted = true;
      art.move_accepted = false;
      emitEvent(true, "move", art);
      return;
    }

    if (fsm_->state() == FsmState::MANUAL_ASSIST &&
        fsm_->lastFault() == FaultReason::AWAITING_PROMOTION) {
      pending_promotion_uci_ = uci.substr(0, 4);
      last_promo_board_ = before_human;
      last_promo_board_valid_ = true;

      if (inline_promo != '\0') {
        resolvePromotionAndRunRobot(inline_promo, art, now_ms);
        emitEvent(true, "move", art);
        return;
      }

      art.has_move_accepted = true;
      art.move_accepted = true;
      emitEvent(true, "move", art);
      return;
    }

    // Normal or special legal human move committed!
    art.has_move_accepted = true;
    art.move_accepted = true;
    if (human_candidate.valid) {
      art.human_move = human_candidate;
      if (human_candidate.is_capture && human_candidate.captured_piece != '\0') {
        captured_by_human_.push_back(human_candidate.captured_piece);
      }
    }
    art.has_board_after_human = true;
    art.board_after_human = extractBoardArray(fsm_->confirmedBoard());

    if (fsm_->state() == FsmState::THINK) {
      runRobotTurn(art);
    }

    emitEvent(true, "move", art);
  }

  void handlePromote(const std::string& raw_piece) {
    TurnArtifacts art;
    if (fsm_->state() != FsmState::MANUAL_ASSIST ||
        fsm_->lastFault() != FaultReason::AWAITING_PROMOTION) {
      art.error = "No promotion currently pending";
      emitEvent(false, "promote", art);
      return;
    }
    if (raw_piece.empty()) {
      art.error = "Missing promotion piece (expected q, r, b, or n)";
      emitEvent(false, "promote", art);
      return;
    }
    const char p = static_cast<char>(std::tolower(static_cast<unsigned char>(raw_piece[0])));
    if (p != 'q' && p != 'r' && p != 'b' && p != 'n') {
      art.error = "Invalid promotion piece (expected q, r, b, or n)";
      emitEvent(false, "promote", art);
      return;
    }

    const uint32_t now_ms = hostNowMs();
    if (!resolvePromotionAndRunRobot(p, art, now_ms)) {
      art.error = "FSM rejected promotion choice";
      emitEvent(false, "promote", art);
      return;
    }
    emitEvent(true, "promote", art);
  }

  bool resolvePromotionAndRunRobot(char promo_char, TurnArtifacts& art, uint32_t now_ms) {
    MoveInfo human_info;
    if (last_promo_board_valid_ && pending_promotion_uci_.size() == 4) {
      thc::ChessRules scratch = last_promo_board_;
      thc::Move pm;
      const std::string full_uci = pending_promotion_uci_ + promo_char;
      if (pm.TerseIn(&scratch, full_uci.c_str())) {
        human_info = describeMove(last_promo_board_, pm);
      }
    }

    if (!fsm_->submitPromotionChoice(promo_char, now_ms)) {
      return false;
    }
    pending_promotion_uci_.clear();
    last_promo_board_valid_ = false;
    recordState(art);  // THINK or GAME_OVER

    art.has_move_accepted = true;
    art.move_accepted = true;
    if (human_info.valid) {
      art.human_move = human_info;
      if (human_info.is_capture && human_info.captured_piece != '\0') {
        captured_by_human_.push_back(human_info.captured_piece);
      }
    }
    art.has_board_after_human = true;
    art.board_after_human = extractBoardArray(fsm_->confirmedBoard());

    if (fsm_->state() == FsmState::THINK) {
      runRobotTurn(art);
    }
    return true;
  }

  void runRobotTurn(TurnArtifacts& art) {
    const thc::ChessRules before_robot = fsm_->confirmedBoard();

    // THINK: runs real stateless mcu-max via GameFsm
    const uint32_t t0 = hostNowMs();
    fsm_->tick(t0);
    const uint32_t t1 = hostNowMs();
    art.ai_elapsed_ms = t1 - t0;
    recordState(art);  // PLAN or GAME_OVER

    if (fsm_->state() != FsmState::PLAN) {
      return;
    }

    const MoveInfo ai_info = describeMove(before_robot, fsm_->pending().move);
    art.ai_move = ai_info;

    // Clear MockActuator's 128-entry ring log before each robot move while keeping
    // the gantry's physical X/Y position intact.
    const double start_x = mock_.currentX();
    const double start_y = mock_.currentY();
    const WaypointOp start_z = mock_.servoPose();
    mock_.clearLog();

    fsm_->tick(hostNowMs());  // PLAN -> EXECUTE | FAULT
    recordState(art);
    if (fsm_->state() != FsmState::EXECUTE) {
      return;
    }

    fsm_->tick(hostNowMs());  // EXECUTE -> PARK | FAULT
    recordState(art);
    captureWaypointsFromMock(start_x, start_y, start_z, art);
    if (fsm_->state() != FsmState::PARK) {
      return;
    }

    fsm_->tick(hostNowMs());  // PARK -> VERIFY_REPLY
    recordState(art);
    drainOutgoingTx(art);
    if (fsm_->state() != FsmState::VERIFY_REPLY) {
      return;
    }

    // Synthetic camera confirms pending.expected_board
    char verify_cells[kBoardCells + 1];
    projectBoard(fsm_->pending().expected_board, kColorMapping, verify_cells);
    char frame[kMaxLineLen + 1];
    if (!formatBoard(fsm_->lastScanId(), verify_cells, 99, frame, sizeof(frame))) {
      art.error = "Failed to format VERIFY_REPLY BOARD frame";
      return;
    }
    const std::string rx_line = stripTrailingNewlines(frame);
    art.uart_log.push_back({"RX", rx_line});
    fsm_->onCameraLine(rx_line.c_str(), rx_line.size(), hostNowMs());
    recordState(art);  // HUMAN_TURN | GAME_OVER | MANUAL_ASSIST

    if (fsm_->state() == FsmState::HUMAN_TURN || fsm_->state() == FsmState::GAME_OVER) {
      if (ai_info.is_capture && ai_info.captured_piece != '\0') {
        captured_by_robot_.push_back(ai_info.captured_piece);
      }
    }
  }

  void emitEvent(bool ok, const std::string& cmd, const TurnArtifacts& art) const {
    const thc::ChessRules& board = fsm_->confirmedBoard();
    char fen[128] = {};
    exportFen(board, fen, sizeof(fen));
    char color_cells[kBoardCells + 1] = {};
    projectBoard(board, kColorMapping, color_cells);

    const bool awaiting_promo =
        (fsm_->state() == FsmState::MANUAL_ASSIST &&
         fsm_->lastFault() == FaultReason::AWAITING_PROMOTION);

    std::ostringstream os;
    os.setf(std::ios::fixed);
    os.precision(1);

    os << '{'
       << "\"ok\":" << (ok ? "true" : "false") << ','
       << "\"cmd\":\"" << jsonEscape(cmd) << "\","
       << "\"difficulty\":\"" << difficultyToString(difficulty_) << "\","
       << "\"state\":\"" << stateToString(fsm_->state()) << "\","
       << "\"prompt\":\"" << jsonEscape(fsm_->prompt()) << "\","
       << "\"fault\":\"" << faultToString(fsm_->lastFault()) << "\","
       << "\"game_over_reason\":\"" << gameOverToString(fsm_->gameOverReason()) << "\","
       << "\"awaiting_promotion\":" << (awaiting_promo ? "true" : "false") << ','
       << "\"pending_promotion_uci\":\"" << jsonEscape(pending_promotion_uci_) << "\","
       << "\"firmware_default_valid\":" << (firmware_default_valid_ ? "true" : "false") << ','
       << "\"sim_calibration_valid\":" << (cal_.isMotionPermitted() ? "true" : "false") << ',';

    if (art.has_move_accepted) {
      os << "\"move_accepted\":" << (art.move_accepted ? "true" : "false") << ',';
    }
    if (!art.error.empty()) {
      os << "\"error\":\"" << jsonEscape(art.error) << "\",";
    }

    os << "\"fen\":\"" << jsonEscape(fen) << "\","
       << "\"color_cells\":\"" << color_cells << "\","
       << "\"side_to_move\":\"" << (board.WhiteToPlay() ? "w" : "b") << "\","
       << "\"in_check\":" << (isKingInCheck(board) ? "true" : "false") << ','
       << "\"human_remaining_ms\":" << fsm_->humanRemainingMs() << ','
       << "\"clock_running\":" << (fsm_->isHumanClockRunning() ? "true" : "false") << ','
       << "\"last_scan_id\":" << fsm_->lastScanId() << ','
       << "\"pending_active\":" << (fsm_->pending().active ? "true" : "false") << ','
       << "\"ai_elapsed_ms\":" << art.ai_elapsed_ms << ',';

    os << "\"board\":";
    writeBoardArrayJson(os, extractBoardArray(board));
    os << ',';

    os << "\"board_after_human\":";
    if (art.has_board_after_human) {
      writeBoardArrayJson(os, art.board_after_human);
    } else {
      os << "null";
    }
    os << ',';

    os << "\"legal_moves\":[";
    if (fsm_->state() == FsmState::HUMAN_TURN || fsm_->state() == FsmState::CORRECT) {
      const auto legal = getLegalMovesUci(board);
      for (size_t i = 0; i < legal.size(); ++i) {
        if (i > 0) os << ',';
        os << '"' << legal[i] << '"';
      }
    }
    os << "],";

    os << "\"human_move\":";
    writeMoveInfoJson(os, art.human_move);
    os << ',';

    os << "\"ai_move\":";
    writeMoveInfoJson(os, art.ai_move);
    os << ',';

    os << "\"captured_by_human\":";
    writeCharListJson(os, captured_by_human_);
    os << ',';

    os << "\"captured_by_robot\":";
    writeCharListJson(os, captured_by_robot_);
    os << ',';

    os << "\"uart_log\":[";
    for (size_t i = 0; i < art.uart_log.size(); ++i) {
      if (i > 0) os << ',';
      os << "{\"dir\":\"" << art.uart_log[i].dir
         << "\",\"line\":\"" << jsonEscape(art.uart_log[i].line) << "\"}";
    }
    os << "],";

    os << "\"fsm_trace\":[";
    for (size_t i = 0; i < art.fsm_trace.size(); ++i) {
      if (i > 0) os << ',';
      os << "{\"state\":\"" << jsonEscape(art.fsm_trace[i].state)
         << "\",\"prompt\":\"" << jsonEscape(art.fsm_trace[i].prompt) << "\"}";
    }
    os << "],";

    os << "\"waypoints\":[";
    for (size_t i = 0; i < art.waypoints.size(); ++i) {
      if (i > 0) os << ',';
      const auto& w = art.waypoints[i];
      os << "{\"index\":" << w.index
         << ",\"op\":\"" << w.op
         << "\",\"x\":" << w.x
         << ",\"y\":" << w.y
         << ",\"z\":\"" << w.z
         << "\",\"z_us\":" << w.z_us
         << ",\"magnet\":" << (w.magnet ? "true" : "false")
         << ",\"duration_ms\":" << w.duration_ms << '}';
    }
    os << "],";

    os << "\"gantry\":{"
       << "\"x\":" << mock_.currentX()
       << ",\"y\":" << mock_.currentY()
       << ",\"z\":\"" << zPoseToString(mock_.servoPose())
       << "\",\"z_us\":" << zPoseToUs(cal_, mock_.servoPose())
       << ",\"magnet\":" << (mock_.magnetOn() ? "true" : "false")
       << "},";

    os << "\"calibration\":{"
       << "\"min_x_mm\":" << cal_.min_x_mm
       << ",\"max_x_mm\":" << cal_.max_x_mm
       << ",\"min_y_mm\":" << cal_.min_y_mm
       << ",\"max_y_mm\":" << cal_.max_y_mm
       << ",\"a1_mm\":{\"x\":" << cal_.a1_mm.x_mm << ",\"y\":" << cal_.a1_mm.y_mm << '}'
       << ",\"step_file_mm\":{\"x\":" << cal_.step_file_mm.x_mm << ",\"y\":" << cal_.step_file_mm.y_mm << '}'
       << ",\"step_rank_mm\":{\"x\":" << cal_.step_rank_mm.x_mm << ",\"y\":" << cal_.step_rank_mm.y_mm << '}'
       << ",\"park_mm\":{\"x\":" << cal_.park_mm.x_mm << ",\"y\":" << cal_.park_mm.y_mm << '}'
       << ",\"basket_approach_mm\":{\"x\":" << cal_.basket_approach_mm.x_mm << ",\"y\":" << cal_.basket_approach_mm.y_mm << '}'
       << ",\"basket_drop_mm\":{\"x\":" << cal_.basket_drop_mm.x_mm << ",\"y\":" << cal_.basket_drop_mm.y_mm << '}'
       << ",\"servo_travel_us\":" << cal_.servo_travel_us
       << ",\"servo_pickup_us\":" << cal_.servo_pickup_us
       << ",\"servo_basket_release_us\":" << cal_.servo_basket_release_us
       << "}}";

    std::cout << os.str() << '\n' << std::flush;
  }

  CalibrationConfig cal_;
  bool firmware_default_valid_ = false;
  AiDifficulty difficulty_ = AiDifficulty::MEDIUM;
  MockActuator mock_;
  std::optional<GameFsm> fsm_;
  std::vector<char> captured_by_human_;
  std::vector<char> captured_by_robot_;
  std::string pending_promotion_uci_;
  thc::ChessRules last_promo_board_;
  bool last_promo_board_valid_ = false;
  bool running_ = true;
};

}  // namespace

int main() {
  std::ios::sync_with_stdio(false);
  std::cin.tie(nullptr);

  Simulator sim;
  sim.emitBootEvent();

  std::string line;
  while (sim.isRunning() && std::getline(std::cin, line)) {
    sim.handleCommand(line);
  }
  return 0;
}
