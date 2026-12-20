#include "chess_ai_wrapper.h"

namespace chess_robot {
namespace chess {
namespace {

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

bool pickFirstLegalFallback(const thc::ChessRules& position, thc::Move& out_move) {
  thc::ChessRules copy = position;
  thc::MOVELIST legal;
  copy.GenLegalMoveList(&legal);
  if (legal.count <= 0) {
    return false;
  }
  out_move = legal.moves[0];
  return true;
}

bool isValidMcumaxSquare(mcumax_square sq) {
  return (sq & 0x88U) == 0;
}

}  // namespace

bool mapMcumaxMoveToThc(const thc::ChessRules& position,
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

  thc::ChessRules copy = position;
  thc::MOVELIST legal;
  copy.GenLegalMoveList(&legal);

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

AiResult chooseBestMove(const thc::ChessRules& confirmed, const AiConfig& cfg) {
  AiResult result;
  result.difficulty = cfg.difficulty;

  // Check if any legal move exists first (game over / stalemate guard).
  thc::ChessRules copy = confirmed;
  thc::MOVELIST legal;
  copy.GenLegalMoveList(&legal);
  if (legal.count <= 0) {
    return result;  // has_move = false
  }

  // Deterministic mode for repeatable Milestone 1 vertical-slice tests.
  if (cfg.difficulty == AiDifficulty::DETERMINISTIC_TEST) {
    thc::Move det;
    if (det.TerseIn(&copy, "e7e5")) {
      result.has_move = true;
      result.move = det;
      return result;
    }
    result.has_move = pickFirstLegalFallback(confirmed, result.move);
    result.used_fallback = result.has_move;
    return result;
  }

  // Export FEN from local copy into fixed buffer (keeps confirmed untouched).
  char fen[128];
  if (!exportFen(confirmed, fen, sizeof(fen))) {
    result.fen_failed = true;
    result.has_move = pickFirstLegalFallback(confirmed, result.move);
    result.used_fallback = result.has_move;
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

  if (!ctx.timed_out && mapMcumaxMoveToThc(confirmed, mv, result.move)) {
    result.has_move = true;
    result.used_fallback = false;
    return result;
  }

  // Timeout, abort, or invalid/null move: safe legal fallback from thc.
  result.has_move = pickFirstLegalFallback(confirmed, result.move);
  result.used_fallback = result.has_move;
  return result;
}

}  // namespace chess
}  // namespace chess_robot
