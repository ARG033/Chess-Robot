#ifndef CHESS_ROBOT_WAYPOINT_PLANNER_H
#define CHESS_ROBOT_WAYPOINT_PLANNER_H

#include <stddef.h>
#include <stdint.h>

#include "calibration.h"

namespace chess_robot {

enum class WaypointOp : uint8_t {
  MOVE_XY = 0,
  SERVO_TRAVEL,
  SERVO_PICKUP,
  SERVO_BASKET_RELEASE,
  MAGNET_ON,
  MAGNET_OFF,
  WAIT_SETTLE
};

inline const char* waypointOpToString(WaypointOp op) {
  switch (op) {
    case WaypointOp::MOVE_XY:              return "MOVE_XY";
    case WaypointOp::SERVO_TRAVEL:         return "SERVO_TRAVEL";
    case WaypointOp::SERVO_PICKUP:         return "SERVO_PICKUP";
    case WaypointOp::SERVO_BASKET_RELEASE: return "SERVO_BASKET_RELEASE";
    case WaypointOp::MAGNET_ON:            return "MAGNET_ON";
    case WaypointOp::MAGNET_OFF:           return "MAGNET_OFF";
    case WaypointOp::WAIT_SETTLE:          return "WAIT_SETTLE";
  }
  return "UNKNOWN";
}

struct Waypoint {
  WaypointOp op = WaypointOp::WAIT_SETTLE;
  double x_mm = 0.0;
  double y_mm = 0.0;
  uint32_t duration_ms = 0;
};

struct WaypointPlan {
  static constexpr size_t kMaxWaypoints = 64;

  Waypoint items[kMaxWaypoints] = {};
  size_t count = 0;

  void clear() { count = 0; }

  bool push(const Waypoint& wp) {
    if (count >= kMaxWaypoints) {
      return false;
    }
    items[count++] = wp;
    return true;
  }
};

enum class PlanStatus : uint8_t {
  OK = 0,
  ERR_INVALID_CALIBRATION,
  ERR_INVALID_SQUARE,
  ERR_OUT_OF_BOUNDS,
  ERR_PLAN_OVERFLOW
};

struct MovePlanRequest {
  uint8_t from_sq = 0;     // 0..63 (a1=0, h1=7, a8=56, h8=63)
  uint8_t to_sq = 0;
  bool is_capture = false;
  uint8_t capture_sq = 0;  // Equals to_sq for normal capture, victim pawn sq for en passant
  bool is_en_passant = false;
  bool is_castling = false;
  uint8_t rook_from_sq = 0;
  uint8_t rook_to_sq = 0;
  bool park_after = true;
};

class WaypointPlanner {
 public:
  // Generates a full validated physical sequence before any motion occurs.
  // Clears `out_plan` and returns an error if calibration is invalid or any
  // coordinate leaves software bounds.
  static PlanStatus planMove(const CalibrationConfig& cal,
                             const MovePlanRequest& req,
                             WaypointPlan& out_plan);

  static PlanStatus planPark(const CalibrationConfig& cal,
                             WaypointPlan& out_plan);
};

}  // namespace chess_robot

#endif  // CHESS_ROBOT_WAYPOINT_PLANNER_H
