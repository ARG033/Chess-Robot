#ifndef CHESS_ROBOT_RULES_WRAPPER_H
#define CHESS_ROBOT_RULES_WRAPPER_H

#include <stddef.h>
#include <stdint.h>

#include "third_party/thc/thc.h"

namespace chess_robot {
namespace chess {

constexpr size_t kBoardCells = 64;
constexpr uint8_t kMaxPromoCandidates = 4;

enum class ColorMapping : uint8_t {
  WHITE_MAGENTA_BLACK_ORANGE = 0,  // Default Phase 1 demo: White='M', Black='O'
  WHITE_ORANGE_BLACK_MAGENTA = 1
};

enum class MatchStatus : uint8_t {
  UNIQUE_MATCH = 0,
  AMBIGUOUS_PROMOTION,
  NO_MATCH
};

struct MatchResult {
  MatchStatus status = MatchStatus::NO_MATCH;
  thc::Move move = {};
  uint8_t candidate_count = 0;
  thc::Move candidates[kMaxPromoCandidates] = {};
};

// Coordinate conversion between protocol/planner cell index (a1=0..h1=7, a8=56..h8=63)
// and thc::Square (a8=0..h8=7, a1=56..h1=63).
inline thc::Square cellIndexToThcSquare(uint8_t cell) {
  const int file = static_cast<int>(cell & 0x07U);
  const int rank = static_cast<int>((cell >> 3U) & 0x07U);
  return static_cast<thc::Square>((7 - rank) * 8 + file);
}

inline uint8_t thcSquareToCellIndex(thc::Square sq) {
  const int idx = static_cast<int>(sq);
  const int file = idx & 0x07;
  const int rank_from_top = (idx >> 3) & 0x07;
  return static_cast<uint8_t>((7 - rank_from_top) * 8 + file);
}

// Projects a thc::ChessRules board to 64 chars ('.', 'M', 'O') in order a1..h1, a2..h8.
void projectBoard(const thc::ChessRules& board,
                  ColorMapping mapping,
                  char out_cells[kBoardCells + 1]);

// Compares a 64-char camera observation against every legal successor of `confirmed`.
// Rejects '?' or invalid characters immediately with NO_MATCH.
MatchResult matchObservation(const thc::ChessRules& confirmed,
                             const char observed_cells[kBoardCells + 1],
                             ColorMapping mapping = ColorMapping::WHITE_MAGENTA_BLACK_ORANGE);

// Selects one promotion move from an AMBIGUOUS_PROMOTION result using 'Q'/'R'/'B'/'N'
// (case-insensitive). Returns false if not found or result is not ambiguous.
bool resolvePromotion(const MatchResult& result, char promo_piece, thc::Move& out_move);

// Formats a thc::Move into lowercase UCI notation (e.g. "e2e4", "e7e8q").
void formatMoveUci(thc::Move move, char out[6]);

// Move classification helpers for WaypointPlanner handoff.
bool isPromotionMove(thc::Move move);
bool isEnPassantMove(thc::Move move);
bool isCastlingMove(thc::Move move);
uint8_t captureSquareCellIndex(thc::Move move);

// Copies FEN string for `board` into caller-supplied fixed buffer.
bool exportFen(const thc::ChessRules& board, char* dst, size_t cap);

// Counts legal move leaf nodes at `depth` from `board` using thc's generator.
uint64_t perft(thc::ChessRules& board, int depth);

}  // namespace chess
}  // namespace chess_robot

#endif  // CHESS_ROBOT_RULES_WRAPPER_H
