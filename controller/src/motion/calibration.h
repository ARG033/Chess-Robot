#ifndef CHESS_ROBOT_CALIBRATION_H
#define CHESS_ROBOT_CALIBRATION_H

#include <cmath>
#include <stdint.h>

namespace chess_robot {

struct Vec2Mm {
  double x_mm = 0.0;
  double y_mm = 0.0;
};

// Calibration configuration.
// SAFETY: `valid` MUST default to false. Unmeasured fields stay zero/unset.
// Never energize motors, servo, or electromagnet when !isMotionPermitted().
struct CalibrationConfig {
  static constexpr uint16_t kMinServoUs = 500;
  static constexpr uint16_t kMaxServoUs = 2500;

  bool valid = false;
  bool has_pose_reference = false;

  // Axis scale and direction
  double steps_per_mm_x = 0.0;
  double steps_per_mm_y = 0.0;
  int8_t dir_sign_x = 1;
  int8_t dir_sign_y = 1;

  // Velocity and acceleration limits
  double max_speed_mm_s_x = 0.0;
  double max_speed_mm_s_y = 0.0;
  double accel_mm_s2_x = 0.0;
  double accel_mm_s2_y = 0.0;

  // Measured software travel bounds (mm)
  double min_x_mm = 0.0;
  double max_x_mm = 0.0;
  double min_y_mm = 0.0;
  double max_y_mm = 0.0;

  // Taught board geometry: center(file, rank) = a1 + file*step_file + rank*step_rank
  // (file: 0..7 for a..h, rank: 0..7 for 1..8)
  Vec2Mm a1_mm = {};
  Vec2Mm step_file_mm = {};
  Vec2Mm step_rank_mm = {};

  // Taught non-grid poses (mm)
  Vec2Mm park_mm = {};
  Vec2Mm basket_approach_mm = {};  // Aligned on Y while X remains over the board
  Vec2Mm basket_drop_mm = {};      // Extended on X into the capture chute

  // Z-axis servo PWM pulse widths (microseconds, unset = 0)
  uint16_t servo_travel_us = 0;
  uint16_t servo_pickup_us = 0;
  uint16_t servo_basket_release_us = 0;

  // Settling and magnet duty-cycle safety limits (ms)
  uint32_t pickup_settle_ms = 0;
  uint32_t release_settle_ms = 0;
  uint32_t max_magnet_on_ms = 0;
  uint32_t magnet_cooldown_ms = 0;

  bool isInsideSoftBounds(const Vec2Mm& p) const {
    return p.x_mm >= min_x_mm && p.x_mm <= max_x_mm &&
           p.y_mm >= min_y_mm && p.y_mm <= max_y_mm;
  }

  Vec2Mm squareCenterMm(uint8_t file, uint8_t rank) const {
    return Vec2Mm{
        a1_mm.x_mm + static_cast<double>(file) * step_file_mm.x_mm +
            static_cast<double>(rank) * step_rank_mm.x_mm,
        a1_mm.y_mm + static_cast<double>(file) * step_file_mm.y_mm +
            static_cast<double>(rank) * step_rank_mm.y_mm};
  }

  // Strict lockout gate checked by both planner and actuator interfaces.
  bool isMotionPermitted() const {
    return valid &&
           has_pose_reference &&
           std::isfinite(steps_per_mm_x) && steps_per_mm_x > 0.0 &&
           std::isfinite(steps_per_mm_y) && steps_per_mm_y > 0.0 &&
           (dir_sign_x == 1 || dir_sign_x == -1) &&
           (dir_sign_y == 1 || dir_sign_y == -1) &&
           std::isfinite(max_speed_mm_s_x) && max_speed_mm_s_x > 0.0 &&
           std::isfinite(max_speed_mm_s_y) && max_speed_mm_s_y > 0.0 &&
           std::isfinite(accel_mm_s2_x) && accel_mm_s2_x > 0.0 &&
           std::isfinite(accel_mm_s2_y) && accel_mm_s2_y > 0.0 &&
           std::isfinite(min_x_mm) && std::isfinite(max_x_mm) && max_x_mm > min_x_mm &&
           std::isfinite(min_y_mm) && std::isfinite(max_y_mm) && max_y_mm > min_y_mm &&
           servo_travel_us >= kMinServoUs && servo_travel_us <= kMaxServoUs &&
           servo_pickup_us >= kMinServoUs && servo_pickup_us <= kMaxServoUs &&
           servo_basket_release_us >= kMinServoUs && servo_basket_release_us <= kMaxServoUs &&
           max_magnet_on_ms > 0;
  }
};

}  // namespace chess_robot

#endif  // CHESS_ROBOT_CALIBRATION_H
