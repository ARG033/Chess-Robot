#ifndef CHESS_ROBOT_AI_WRAPPER_H
#define CHESS_ROBOT_AI_WRAPPER_H

#include <stdint.h>

#include "chess_rules_wrapper.h"
#include "third_party/mcu-max/mcu-max.h"

namespace chess_robot {
namespace chess {

enum class AiDifficulty : uint8_t {
  DETERMINISTIC_TEST = 0,  // Fixed legal reply ("e7e5") when legal, else fallback
  EASY,                    // node_max = 150,   depth_max = 2
  MEDIUM,                  // node_max = 2000,  depth_max = 4
  HARD                     // node_max = 16000, depth_max = 8
};

struct AiPresetParams {
  uint32_t node_max = 0;
  uint32_t depth_max = 0;
};

inline AiPresetParams getAiPresetParams(AiDifficulty difficulty) {
  switch (difficulty) {
    case AiDifficulty::DETERMINISTIC_TEST: return AiPresetParams{0, 0};
    case AiDifficulty::EASY:               return AiPresetParams{150, 2};
    case AiDifficulty::MEDIUM:             return AiPresetParams{2000, 4};
    case AiDifficulty::HARD:               return AiPresetParams{16000, 8};
  }
  return AiPresetParams{0, 0};
}

struct AiConfig {
  AiDifficulty difficulty = AiDifficulty::DETERMINISTIC_TEST;

  // Hard wall-clock cap (ms) enforced via mcumax_set_callback() + mcumax_stop_search().
  // Set to 0 to disable time limiting.
  uint32_t max_time_ms = 2000;

  // Optional node cap abort hook (for watchdog tests / deterministic abort testing).
  // Set to 0 to disable.
  uint32_t max_callback_ticks = 0;

  // Optional monotonic millisecond clock (e.g., millis() on ESP32).
  uint32_t (*now_ms)() = nullptr;

  // Optional watchdog / housekeeping hook called during mcu-max search.
  void (*watchdog_feed)(void* userdata) = nullptr;
  void* userdata = nullptr;
};

struct AiResult {
  bool has_move = false;        // False only when no legal move exists (mate/stalemate)
  thc::Move move = {};
  bool used_fallback = false;   // True if engine timed out / returned invalid / preset fallback
  bool timed_out = false;       // True if callback triggered mcumax_stop_search()
  bool fen_failed = false;
  uint32_t callback_ticks = 0;
  uint32_t elapsed_ms = 0;
  AiDifficulty difficulty = AiDifficulty::DETERMINISTIC_TEST;
};

// Validates and maps an mcu-max move (0x88 coordinates; promotions always queen)
// into a legal thc::Move on a local copy of `position`. Does not mutate `position`.
bool mapMcumaxMoveToThc(const thc::ChessRules& position,
                        mcumax_move mv,
                        thc::Move& out_move);

// Stateless AI move calculation:
// - Never stores game history in mcu-max.
// - Never mutates `confirmed`.
// - Reloads mcu-max from `confirmed` FEN before every search.
// - Verifies the returned move through `thc` (with deterministic legal fallback).
AiResult chooseBestMove(const thc::ChessRules& confirmed, const AiConfig& cfg);

}  // namespace chess
}  // namespace chess_robot

#endif  // CHESS_ROBOT_AI_WRAPPER_H
