#ifndef CHESS_ROBOT_MOCK_ACTUATOR_H
#define CHESS_ROBOT_MOCK_ACTUATOR_H

#include <stddef.h>
#include <stdint.h>

#include "actuator.h"

namespace chess_robot {

// Heap-free simulated actuator for Phase 1 offline verification.
// Never drives hardware pins; enforces the calibration lockout gate on every call.
class MockActuator : public IActuator {
 public:
  static constexpr size_t kMaxLog = 128;

  ActuatorStatus executePlan(const CalibrationConfig& cal,
                             const WaypointPlan& plan) override {
    if (!cal.isMotionPermitted()) {
      ++blocked_count_;
      magnet_on_ = false;
      return ActuatorStatus::ERR_LOCKED_OUT;
    }

    for (size_t i = 0; i < plan.count; ++i) {
      const Waypoint& wp = plan.items[i];
      ActuatorStatus st = ActuatorStatus::OK;
      switch (wp.op) {
        case WaypointOp::MOVE_XY:
          st = moveXY(cal, wp.x_mm, wp.y_mm);
          break;
        case WaypointOp::SERVO_TRAVEL:
        case WaypointOp::SERVO_PICKUP:
        case WaypointOp::SERVO_BASKET_RELEASE:
          st = setServo(cal, wp.op);
          break;
        case WaypointOp::MAGNET_ON:
          st = setMagnet(cal, true);
          break;
        case WaypointOp::MAGNET_OFF:
          st = setMagnet(cal, false);
          break;
        case WaypointOp::WAIT_SETTLE:
          st = waitSettle(cal, wp.duration_ms);
          break;
      }
      if (st != ActuatorStatus::OK) {
        magnet_on_ = false;
        return st;
      }
    }
    return ActuatorStatus::OK;
  }

  ActuatorStatus moveXY(const CalibrationConfig& cal,
                        double x_mm,
                        double y_mm) override {
    if (!cal.isMotionPermitted()) {
      ++blocked_count_;
      return ActuatorStatus::ERR_LOCKED_OUT;
    }
    if (!cal.isInsideSoftBounds(Vec2Mm{x_mm, y_mm})) {
      return ActuatorStatus::ERR_OUT_OF_BOUNDS;
    }
    Waypoint wp;
    wp.op = WaypointOp::MOVE_XY;
    wp.x_mm = x_mm;
    wp.y_mm = y_mm;
    if (!record(wp)) {
      return ActuatorStatus::ERR_LOG_FULL;
    }
    current_x_mm_ = x_mm;
    current_y_mm_ = y_mm;
    return ActuatorStatus::OK;
  }

  ActuatorStatus setServo(const CalibrationConfig& cal,
                          WaypointOp z_pose) override {
    if (!cal.isMotionPermitted()) {
      ++blocked_count_;
      return ActuatorStatus::ERR_LOCKED_OUT;
    }
    Waypoint wp;
    wp.op = z_pose;
    if (!record(wp)) {
      return ActuatorStatus::ERR_LOG_FULL;
    }
    servo_pose_ = z_pose;
    return ActuatorStatus::OK;
  }

  ActuatorStatus setMagnet(const CalibrationConfig& cal,
                           bool on) override {
    if (!cal.isMotionPermitted()) {
      ++blocked_count_;
      magnet_on_ = false;
      return ActuatorStatus::ERR_LOCKED_OUT;
    }
    Waypoint wp;
    wp.op = on ? WaypointOp::MAGNET_ON : WaypointOp::MAGNET_OFF;
    if (!record(wp)) {
      return ActuatorStatus::ERR_LOG_FULL;
    }
    magnet_on_ = on;
    return ActuatorStatus::OK;
  }

  ActuatorStatus waitSettle(const CalibrationConfig& cal,
                            uint32_t ms) override {
    if (!cal.isMotionPermitted()) {
      ++blocked_count_;
      return ActuatorStatus::ERR_LOCKED_OUT;
    }
    Waypoint wp;
    wp.op = WaypointOp::WAIT_SETTLE;
    wp.duration_ms = ms;
    if (!record(wp)) {
      return ActuatorStatus::ERR_LOG_FULL;
    }
    return ActuatorStatus::OK;
  }

  void emergencyStop() override {
    magnet_on_ = false;
    ++estop_count_;
  }

  size_t commandCount() const { return log_count_; }
  const Waypoint& at(size_t index) const { return log_[index]; }
  uint32_t blockedCount() const { return blocked_count_; }
  uint32_t estopCount() const { return estop_count_; }
  bool magnetOn() const { return magnet_on_; }
  double currentX() const { return current_x_mm_; }
  double currentY() const { return current_y_mm_; }
  WaypointOp servoPose() const { return servo_pose_; }

  void clearLog() {
    log_count_ = 0;
    blocked_count_ = 0;
    estop_count_ = 0;
    magnet_on_ = false;
  }

 private:
  bool record(const Waypoint& wp) {
    if (log_count_ >= kMaxLog) {
      return false;
    }
    log_[log_count_++] = wp;
    return true;
  }

  Waypoint log_[kMaxLog] = {};
  size_t log_count_ = 0;
  uint32_t blocked_count_ = 0;
  uint32_t estop_count_ = 0;
  double current_x_mm_ = 0.0;
  double current_y_mm_ = 0.0;
  bool magnet_on_ = false;
  WaypointOp servo_pose_ = WaypointOp::SERVO_TRAVEL;
};

}  // namespace chess_robot

#endif  // CHESS_ROBOT_MOCK_ACTUATOR_H
