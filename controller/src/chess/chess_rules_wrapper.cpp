#include "chess_rules_wrapper.h"

#include <stdio.h>
#include <string.h>

namespace chess_robot {
namespace chess {
namespace {

inline bool isValidObservedCells(const char* cells) {
  if (cells == nullptr) {
    return false;
  }
  for (size_t i = 0; i < kBoardCells; ++i) {
    const char c = cells[i];
    if (c != '.' && c != 'M' && c != 'O') {
      return false;  // Rejects '?', '\0' (truncated), and unknown symbols
    }
  }
  return cells[kBoardCells] == '\0';
}

inline thc::SPECIAL promoCharToSpecial(char p) {
  switch (p) {
    case 'Q': case 'q': return thc::SPECIAL_PROMOTION_QUEEN;
    case 'R': case 'r': return thc::SPECIAL_PROMOTION_ROOK;
    case 'B': case 'b': return thc::SPECIAL_PROMOTION_BISHOP;
    case 'N': case 'n': return thc::SPECIAL_PROMOTION_KNIGHT;
    default:            return thc::NOT_SPECIAL;
  }
}

inline char specialToPromoChar(thc::SPECIAL s) {
  switch (s) {
    case thc::SPECIAL_PROMOTION_QUEEN:  return 'q';
    case thc::SPECIAL_PROMOTION_ROOK:   return 'r';
    case thc::SPECIAL_PROMOTION_BISHOP: return 'b';
    case thc::SPECIAL_PROMOTION_KNIGHT: return 'n';
    default:                            return '\0';
  }
}

}  // namespace

void projectBoard(const thc::ChessRules& board,
                  ColorMapping mapping,
                  char out_cells[kBoardCells + 1]) {
  const char white_char =
      (mapping == ColorMapping::WHITE_MAGENTA_BLACK_ORANGE) ? 'M' : 'O';
  const char black_char =
      (mapping == ColorMapping::WHITE_MAGENTA_BLACK_ORANGE) ? 'O' : 'M';

  for (uint8_t cell = 0; cell < kBoardCells; ++cell) {
    const thc::Square sq = cellIndexToThcSquare(cell);
    const char piece = board.squares[static_cast<int>(sq)];
    if (piece == ' ') {
      out_cells[cell] = '.';
    } else if (piece >= 'A' && piece <= 'Z') {
      out_cells[cell] = white_char;
    } else {
      out_cells[cell] = black_char;
    }
  }
  out_cells[kBoardCells] = '\0';
}

MatchResult matchObservation(const thc::ChessRules& confirmed,
                             const char observed_cells[kBoardCells + 1],
                             ColorMapping mapping) {
  MatchResult result;
  if (!isValidObservedCells(observed_cells)) {
    return result;
  }

  thc::ChessRules scratch = confirmed;
  thc::MOVELIST legal_moves;
  scratch.GenLegalMoveList(&legal_moves);

  char projected[kBoardCells + 1];
  uint8_t match_count = 0;
  thc::Move matches[kMaxPromoCandidates] = {};
  bool overflow = false;

  for (int i = 0; i < legal_moves.count; ++i) {
    thc::Move m = legal_moves.moves[i];
    scratch.PushMove(m);
    projectBoard(scratch, mapping, projected);
    scratch.PopMove(m);

    if (memcmp(projected, observed_cells, kBoardCells) == 0) {
      if (match_count < kMaxPromoCandidates) {
        matches[match_count] = m;
      } else {
        overflow = true;
      }
      ++match_count;
    }
  }

  if (match_count == 0 || overflow) {
    return result;
  }

  if (match_count == 1) {
    result.status = MatchStatus::UNIQUE_MATCH;
    result.move = matches[0];
    result.candidate_count = 1;
    result.candidates[0] = matches[0];
    return result;
  }

  // Multiple matches are only valid as promotion ambiguity sharing (src, dst).
  const thc::Square src = matches[0].src;
  const thc::Square dst = matches[0].dst;
  for (uint8_t i = 0; i < match_count; ++i) {
    if (!isPromotionMove(matches[i]) || matches[i].src != src || matches[i].dst != dst) {
      return result;  // NO_MATCH: never guess among non-promotion duplicates
    }
  }

  result.status = MatchStatus::AMBIGUOUS_PROMOTION;
  result.candidate_count = match_count;
  for (uint8_t i = 0; i < match_count; ++i) {
    result.candidates[i] = matches[i];
  }
  return result;
}

bool resolvePromotion(const MatchResult& result, char promo_piece, thc::Move& out_move) {
  if (result.status != MatchStatus::AMBIGUOUS_PROMOTION) {
    return false;
  }
  const thc::SPECIAL target = promoCharToSpecial(promo_piece);
  if (target == thc::NOT_SPECIAL) {
    return false;
  }
  for (uint8_t i = 0; i < result.candidate_count; ++i) {
    if (result.candidates[i].special == target) {
      out_move = result.candidates[i];
      return true;
    }
  }
  return false;
}

void formatMoveUci(thc::Move move, char out[6]) {
  out[0] = thc::get_file(move.src);
  out[1] = thc::get_rank(move.src);
  out[2] = thc::get_file(move.dst);
  out[3] = thc::get_rank(move.dst);
  const char promo = specialToPromoChar(move.special);
  if (promo != '\0') {
    out[4] = promo;
    out[5] = '\0';
  } else {
    out[4] = '\0';
  }
}

bool isPromotionMove(thc::Move move) {
  return move.special == thc::SPECIAL_PROMOTION_QUEEN ||
         move.special == thc::SPECIAL_PROMOTION_ROOK ||
         move.special == thc::SPECIAL_PROMOTION_BISHOP ||
         move.special == thc::SPECIAL_PROMOTION_KNIGHT;
}

bool isEnPassantMove(thc::Move move) {
  return move.special == thc::SPECIAL_WEN_PASSANT ||
         move.special == thc::SPECIAL_BEN_PASSANT;
}

bool isCastlingMove(thc::Move move) {
  return move.special == thc::SPECIAL_WK_CASTLING ||
         move.special == thc::SPECIAL_BK_CASTLING ||
         move.special == thc::SPECIAL_WQ_CASTLING ||
         move.special == thc::SPECIAL_BQ_CASTLING;
}

uint8_t captureSquareCellIndex(thc::Move move) {
  if (move.special == thc::SPECIAL_WEN_PASSANT) {
    // White captures from rank 5 to rank 6; victim Black pawn sits 1 rank south (+8 in thc).
    return thcSquareToCellIndex(static_cast<thc::Square>(static_cast<int>(move.dst) + 8));
  }
  if (move.special == thc::SPECIAL_BEN_PASSANT) {
    // Black captures from rank 4 to rank 3; victim White pawn sits 1 rank north (-8 in thc).
    return thcSquareToCellIndex(static_cast<thc::Square>(static_cast<int>(move.dst) - 8));
  }
  return thcSquareToCellIndex(move.dst);
}

bool exportFen(const thc::ChessRules& board, char* dst, size_t cap) {
  if (dst == nullptr || cap == 0) {
    return false;
  }
  dst[0] = '\0';

  size_t pos = 0;
  auto appendChar = [&](char c) -> bool {
    if (pos + 1 >= cap) {
      dst[0] = '\0';
      return false;
    }
    dst[pos++] = c;
    return true;
  };

  // Piece placement (rank 8 down to rank 1, file a to file h)
  for (int rank = 7; rank >= 0; --rank) {
    int empty = 0;
    for (int file = 0; file < 8; ++file) {
      const int sq = (7 - rank) * 8 + file;
      const char p = board.squares[sq];
      if (p == ' ') {
        ++empty;
      } else {
        if (empty > 0) {
          if (!appendChar(static_cast<char>('0' + empty))) {
            return false;
          }
          empty = 0;
        }
        if (!appendChar(p)) {
          return false;
        }
      }
    }
    if (empty > 0) {
      if (!appendChar(static_cast<char>('0' + empty))) {
        return false;
      }
    }
    if (rank > 0) {
      if (!appendChar('/')) {
        return false;
      }
    }
  }

  // Side to move
  if (!appendChar(' ') || !appendChar(board.white ? 'w' : 'b')) {
    return false;
  }

  // Castling availability
  if (!appendChar(' ')) {
    return false;
  }
  const bool wk = board.wking_allowed();
  const bool wq = board.wqueen_allowed();
  const bool bk = board.bking_allowed();
  const bool bq = board.bqueen_allowed();
  if (!wk && !wq && !bk && !bq) {
    if (!appendChar('-')) {
      return false;
    }
  } else {
    if (wk && !appendChar('K')) return false;
    if (wq && !appendChar('Q')) return false;
    if (bk && !appendChar('k')) return false;
    if (bq && !appendChar('q')) return false;
  }

  // En passant target square (matches thc::ChessPosition::ForsythPublish())
  if (!appendChar(' ')) {
    return false;
  }
  if (board.enpassant_target >= thc::a8 &&
      board.enpassant_target <= thc::h1 &&
      thc::get_rank(board.enpassant_target) != '1') {
    if (!appendChar(thc::get_file(board.enpassant_target)) ||
        !appendChar(thc::get_rank(board.enpassant_target))) {
      return false;
    }
  } else {
    if (!appendChar('-')) {
      return false;
    }
  }

  // Halfmove clock and fullmove number
  const int n = snprintf(dst + pos, cap - pos, " %d %d",
                         board.half_move_clock, board.full_move_count);
  if (n <= 0 || static_cast<size_t>(n) >= cap - pos) {
    dst[0] = '\0';
    return false;
  }
  return true;
}

uint64_t perft(thc::ChessRules& board, int depth) {
  if (depth <= 0) {
    return 1ULL;
  }
  thc::MOVELIST list;
  board.GenLegalMoveList(&list);
  if (depth == 1) {
    return static_cast<uint64_t>(list.count);
  }
  uint64_t nodes = 0;
  for (int i = 0; i < list.count; ++i) {
    thc::Move m = list.moves[i];
    board.PushMove(m);
    nodes += perft(board, depth - 1);
    board.PopMove(m);
  }
  return nodes;
}

}  // namespace chess
}  // namespace chess_robot
