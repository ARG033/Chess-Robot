#include "waypoint_planner.h"

namespace chess_robot {
namespace {

inline bool isValidSquare(uint8_t sq) {
  return sq < 64;
}

inline Vec2Mm squareToMm(const CalibrationConfig& cal, uint8_t sq) {
  const uint8_t file = sq & 0x07U;
  const uint8_t rank = (sq >> 3U) & 0x07U;
  return cal.squareCenterMm(file, rank);
}

inline bool pushOp(WaypointPlan& plan, WaypointOp op) {
  Waypoint wp;
  wp.op = op;
  return plan.push(wp);
}

inline bool pushMove(WaypointPlan& plan, const Vec2Mm& p) {
  Waypoint wp;
  wp.op = WaypointOp::MOVE_XY;
  wp.x_mm = p.x_mm;
  wp.y_mm = p.y_mm;
  return plan.push(wp);
}

inline bool pushWait(WaypointPlan& plan, uint32_t ms) {
  Waypoint wp;
  wp.op = WaypointOp::WAIT_SETTLE;
  wp.duration_ms = ms;
  return plan.push(wp);
}

inline bool appendTransfer(const CalibrationConfig& cal,
                           const Vec2Mm& src,
                           const Vec2Mm& dst,
                           WaypointPlan& plan) {
  return pushOp(plan, WaypointOp::SERVO_TRAVEL) &&
         pushMove(plan, src) &&
         pushOp(plan, WaypointOp::SERVO_PICKUP) &&
         pushOp(plan, WaypointOp::MAGNET_ON) &&
         pushWait(plan, cal.pickup_settle_ms) &&
         pushOp(plan, WaypointOp::SERVO_TRAVEL) &&
         pushMove(plan, dst) &&
         pushOp(plan, WaypointOp::SERVO_PICKUP) &&
         pushOp(plan, WaypointOp::MAGNET_OFF) &&
         pushWait(plan, cal.release_settle_ms) &&
         pushOp(plan, WaypointOp::SERVO_TRAVEL);
}

inline bool appendCaptureToBasket(const CalibrationConfig& cal,
                                  const Vec2Mm& victim,
                                  WaypointPlan& plan) {
  // Align bridge Y to basket_approach while X stays over the board, extend X
  // into the chute, release, raise, then retract X back to basket_approach
  // before changing Y. Never move diagonally through the rim.
  return pushOp(plan, WaypointOp::SERVO_TRAVEL) &&
         pushMove(plan, victim) &&
         pushOp(plan, WaypointOp::SERVO_PICKUP) &&
         pushOp(plan, WaypointOp::MAGNET_ON) &&
         pushWait(plan, cal.pickup_settle_ms) &&
         pushOp(plan, WaypointOp::SERVO_TRAVEL) &&
         pushMove(plan, cal.basket_approach_mm) &&
         pushMove(plan, cal.basket_drop_mm) &&
         pushOp(plan, WaypointOp::SERVO_BASKET_RELEASE) &&
         pushOp(plan, WaypointOp::MAGNET_OFF) &&
         pushWait(plan, cal.release_settle_ms) &&
         pushOp(plan, WaypointOp::SERVO_TRAVEL) &&
         pushMove(plan, cal.basket_approach_mm);
}

}  // namespace

PlanStatus WaypointPlanner::planMove(const CalibrationConfig& cal,
                                     const MovePlanRequest& req,
                                     WaypointPlan& out_plan) {
  out_plan.clear();

  if (!cal.isMotionPermitted()) {
    return PlanStatus::ERR_INVALID_CALIBRATION;
  }

  if (!isValidSquare(req.from_sq) || !isValidSquare(req.to_sq)) {
    return PlanStatus::ERR_INVALID_SQUARE;
  }

  const Vec2Mm from_mm = squareToMm(cal, req.from_sq);
  const Vec2Mm to_mm = squareToMm(cal, req.to_sq);
  if (!cal.isInsideSoftBounds(from_mm) || !cal.isInsideSoftBounds(to_mm)) {
    return PlanStatus::ERR_OUT_OF_BOUNDS;
  }

  Vec2Mm victim_mm = {};
  if (req.is_capture || req.is_en_passant) {
    const uint8_t victim_sq = req.is_en_passant ? req.capture_sq : req.to_sq;
    if (!isValidSquare(victim_sq)) {
      return PlanStatus::ERR_INVALID_SQUARE;
    }
    victim_mm = squareToMm(cal, victim_sq);
    if (!cal.isInsideSoftBounds(victim_mm) ||
        !cal.isInsideSoftBounds(cal.basket_approach_mm) ||
        !cal.isInsideSoftBounds(cal.basket_drop_mm)) {
      return PlanStatus::ERR_OUT_OF_BOUNDS;
    }
  }

  Vec2Mm rook_from_mm = {};
  Vec2Mm rook_to_mm = {};
  if (req.is_castling) {
    if (!isValidSquare(req.rook_from_sq) || !isValidSquare(req.rook_to_sq)) {
      return PlanStatus::ERR_INVALID_SQUARE;
    }
    rook_from_mm = squareToMm(cal, req.rook_from_sq);
    rook_to_mm = squareToMm(cal, req.rook_to_sq);
    if (!cal.isInsideSoftBounds(rook_from_mm) || !cal.isInsideSoftBounds(rook_to_mm)) {
      return PlanStatus::ERR_OUT_OF_BOUNDS;
    }
  }

  if (req.park_after && !cal.isInsideSoftBounds(cal.park_mm)) {
    return PlanStatus::ERR_OUT_OF_BOUNDS;
  }

  if (req.is_capture || req.is_en_passant) {
    if (!appendCaptureToBasket(cal, victim_mm, out_plan)) {
      out_plan.clear();
      return PlanStatus::ERR_PLAN_OVERFLOW;
    }
  }

  if (!appendTransfer(cal, from_mm, to_mm, out_plan)) {
    out_plan.clear();
    return PlanStatus::ERR_PLAN_OVERFLOW;
  }

  if (req.is_castling) {
    if (!appendTransfer(cal, rook_from_mm, rook_to_mm, out_plan)) {
      out_plan.clear();
      return PlanStatus::ERR_PLAN_OVERFLOW;
    }
  }

  if (req.park_after) {
    if (!pushOp(out_plan, WaypointOp::SERVO_TRAVEL) ||
        !pushMove(out_plan, cal.park_mm)) {
      out_plan.clear();
      return PlanStatus::ERR_PLAN_OVERFLOW;
    }
  }

  return PlanStatus::OK;
}

PlanStatus WaypointPlanner::planPark(const CalibrationConfig& cal,
                                     WaypointPlan& out_plan) {
  out_plan.clear();

  if (!cal.isMotionPermitted()) {
    return PlanStatus::ERR_INVALID_CALIBRATION;
  }
  if (!cal.isInsideSoftBounds(cal.park_mm)) {
    return PlanStatus::ERR_OUT_OF_BOUNDS;
  }

  if (!pushOp(out_plan, WaypointOp::SERVO_TRAVEL) ||
      !pushMove(out_plan, cal.park_mm)) {
    out_plan.clear();
    return PlanStatus::ERR_PLAN_OVERFLOW;
  }

  return PlanStatus::OK;
}

}  // namespace chess_robot
