#ifndef CHESS_ROBOT_ACTUATOR_H
#define CHESS_ROBOT_ACTUATOR_H

#include <stdint.h>

#include "calibration.h"
#include "waypoint_planner.h"

namespace chess_robot {

enum class ActuatorStatus : uint8_t {
  OK = 0,
  ERR_LOCKED_OUT,     // calibration.isMotionPermitted() == false
  ERR_OUT_OF_BOUNDS,
  ERR_LOG_FULL,
  ERR_MAGNET_TIMEOUT
};

// Abstract actuator interface.
// Every implementation MUST refuse all motion and magnet commands when
// !cal.isMotionPermitted().
class IActuator {
 public:
  virtual ~IActuator() = default;

  virtual ActuatorStatus executePlan(const CalibrationConfig& cal,
                                     const WaypointPlan& plan) = 0;
  virtual ActuatorStatus startPlan(const CalibrationConfig& cal,
                                   const WaypointPlan& plan,
                                   uint32_t now_ms) = 0;
  virtual ActuatorStatus update(const CalibrationConfig& cal,
                                uint32_t now_ms) = 0;
  virtual bool isBusy() const = 0;
  virtual ActuatorStatus moveXY(const CalibrationConfig& cal,
                                double x_mm,
                                double y_mm) = 0;
  virtual ActuatorStatus setServo(const CalibrationConfig& cal,
                                  WaypointOp z_pose) = 0;
  virtual ActuatorStatus setMagnet(const CalibrationConfig& cal,
                                   bool on) = 0;
  virtual ActuatorStatus waitSettle(const CalibrationConfig& cal,
                                    uint32_t ms) = 0;
  virtual void emergencyStop() = 0;
};

}  // namespace chess_robot

#endif  // CHESS_ROBOT_ACTUATOR_H
