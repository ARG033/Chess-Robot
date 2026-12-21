#include "chess_ai_wrapper.h"

namespace chess_robot {
namespace chess {
namespace {

#if defined(__GNUC__) || defined(__clang__)
#define CHESS_ROBOT_NOINLINE __attribute__((noinline))
#else
#define CHESS_ROBOT_NOINLINE
#endif

struct SearchContext {
  const AiConfig* cfg = nullptr;
  uint32_t start_ms = 0;
  uint32_t callback_ticks = 0;
  bool timed_out = false;
};

void searchCallback(void* userdata) {
  SearchContext* ctx = static_cast<SearchContext*>(userdata);
  if (ctx == nullptr || ctx->cfg == nullptr) {
    return;
  }

  ++ctx->callback_ticks;

  if (ctx->cfg->watchdog_feed != nullptr) {
    ctx->cfg->watchdog_feed(ctx->cfg->userdata);
  }

  if (ctx->cfg->max_callback_ticks > 0 &&
      ctx->callback_ticks >= ctx->cfg->max_callback_ticks) {
    ctx->timed_out = true;
    mcumax_stop_search();
    return;
  }

  // Rollover-safe unsigned elapsed-time check.
  if (ctx->cfg->now_ms != nullptr && ctx->cfg->max_time_ms > 0) {
    const uint32_t elapsed = ctx->cfg->now_ms() - ctx->start_ms;
    if (elapsed >= ctx->cfg->max_time_ms) {
      ctx->timed_out = true;
      mcumax_stop_search();
    }
  }
}

bool isValidMcumaxSquare(mcumax_square sq) {
  return (sq & 0x88U) == 0;
}

bool mapMcumaxMoveInList(const thc::MOVELIST& legal,
                        mcumax_move mv,
                        thc::Move& out_move) {
  if (!isValidMcumaxSquare(mv.from) || !isValidMcumaxSquare(mv.to)) {
    return false;
  }

  const char from_file = static_cast<char>('a' + MCUMAX_SQUARE_FILE(mv.from));
  const char from_rank = static_cast<char>('1' + MCUMAX_SQUARE_RANK(mv.from));
  const char to_file = static_cast<char>('a' + MCUMAX_SQUARE_FILE(mv.to));
  const char to_rank = static_cast<char>('1' + MCUMAX_SQUARE_RANK(mv.to));

  const thc::Square src = thc::make_square(from_file, from_rank);
  const thc::Square dst = thc::make_square(to_file, to_rank);

  for (int i = 0; i < legal.count; ++i) {
    const thc::Move m = legal.moves[i];
    if (m.src == src && m.dst == dst) {
      // mcu-max always promotes pawns to queen on the last rank.
      if (isPromotionMove(m) && m.special != thc::SPECIAL_PROMOTION_QUEEN) {
        continue;
      }
      out_move = m;
      return true;
    }
  }
  return false;
}

// Isolated in its own stack frame so ~3 KB of thc::ChessRules + thc::MOVELIST
// is released before mcumax_search_best_move() recurses.
CHESS_ROBOT_NOINLINE bool preparePreSearch(const thc::ChessRules& confirmed,
                                           bool deterministic,
                                           bool& has_any_legal,
                                           thc::Move& out_move,
                                           bool& used_fallback) {
  has_any_legal = false;
  used_fallback = false;

  thc::ChessRules copy = confirmed;
  thc::MOVELIST legal;
  copy.GenLegalMoveList(&legal);
  if (legal.count <= 0) {
    return false;
  }

  has_any_legal = true;
  if (deterministic) {
    thc::Move det;
    if (det.TerseIn(&copy, "e7e5")) {
      out_move = det;
      return true;
    }
    out_move = legal.moves[0];
    used_fallback = true;
    return true;
  }
  return true;
}

// Isolated post-search mapping + fallback in a single ~3 KB frame.
CHESS_ROBOT_NOINLINE bool resolvePostSearch(const thc::ChessRules& confirmed,
                                            bool timed_out,
                                            mcumax_move mv,
                                            thc::Move& out_move,
                                            bool& used_fallback) {
  thc::ChessRules copy = confirmed;
  thc::MOVELIST legal;
  copy.GenLegalMoveList(&legal);

  if (!timed_out && mapMcumaxMoveInList(legal, mv, out_move)) {
    used_fallback = false;
    return true;
  }

  if (legal.count > 0) {
    out_move = legal.moves[0];
    used_fallback = true;
    return true;
  }

  used_fallback = false;
  return false;
}

}  // namespace

bool mapMcumaxMoveToThc(const thc::ChessRules& position,
                        mcumax_move mv,
                        thc::Move& out_move) {
  if (!isValidMcumaxSquare(mv.from) || !isValidMcumaxSquare(mv.to)) {
    return false;
  }
  thc::ChessRules copy = position;
  thc::MOVELIST legal;
  copy.GenLegalMoveList(&legal);
  return mapMcumaxMoveInList(legal, mv, out_move);
}

AiResult chooseBestMove(const thc::ChessRules& confirmed, const AiConfig& cfg) {
  AiResult result;
  result.difficulty = cfg.difficulty;

  const bool is_det = (cfg.difficulty == AiDifficulty::DETERMINISTIC_TEST);
  bool has_any_legal = false;
  if (!preparePreSearch(confirmed, is_det, has_any_legal,
                        result.move, result.used_fallback) ||
      !has_any_legal) {
    return result;  // has_move = false
  }

  if (is_det) {
    result.has_move = true;
    return result;
  }

  // Export FEN into fixed buffer with zero heap allocation and zero ChessRules copy.
  char fen[128];
  if (!exportFen(confirmed, fen, sizeof(fen))) {
    result.fen_failed = true;
    result.has_move = resolvePostSearch(confirmed, true, MCUMAX_MOVE_INVALID,
                                        result.move, result.used_fallback);
    return result;
  }

  // Reload mcu-max statelessly from FEN (mcumax_set_fen_position calls mcumax_init()).
  mcumax_set_fen_position(fen);

  SearchContext ctx;
  ctx.cfg = &cfg;
  ctx.start_ms = (cfg.now_ms != nullptr) ? cfg.now_ms() : 0;

  mcumax_set_callback(&searchCallback, &ctx);

  const AiPresetParams params = getAiPresetParams(cfg.difficulty);
  const mcumax_move mv = mcumax_search_best_move(params.node_max, params.depth_max);

  mcumax_set_callback(nullptr, nullptr);

  result.callback_ticks = ctx.callback_ticks;
  result.timed_out = ctx.timed_out;
  if (cfg.now_ms != nullptr) {
    result.elapsed_ms = cfg.now_ms() - ctx.start_ms;
  }

  result.has_move = resolvePostSearch(confirmed, ctx.timed_out, mv,
                                      result.move, result.used_fallback);
  return result;
}

}  // namespace chess
}  // namespace chess_robot
