#ifndef CHESS_ROBOT_PINS_REV_D_H
#define CHESS_ROBOT_PINS_REV_D_H

#include <stdint.h>

namespace chess_robot {
namespace pins {

// Classic 30-pin ESP32 (U1) — Rev D Electrical Contract.
// Reference: docs/START_HERE_Chess_Robot_Rev_D.md (Section 2).

// X-axis stepper driver (U2, A4988)
constexpr uint8_t X_STEP = 27;
constexpr uint8_t X_DIR  = 26;
constexpr uint8_t X_EN   = 13;  // EN HIGH disables driver

// Y-axis stepper driver (U3, A4988)
constexpr uint8_t Y_STEP = 33;
constexpr uint8_t Y_DIR  = 32;
constexpr uint8_t Y_EN   = 25;  // EN HIGH disables driver

// Shared microstepping mode pins (U2 & U3)
constexpr uint8_t MS1 = 14;
constexpr uint8_t MS2 = 4;
constexpr uint8_t MS3 = 19;

// Electromagnet relay drive (via Q1 BC547, pulls S LOW when HIGH)
constexpr uint8_t RELAY = 18;   // LOW = idle/off, HIGH = energized

// Z-axis servo PWM (MG996R) — do NOT attach in setup() before pose verification
constexpr uint8_t SERVO = 23;

// MOVE momentary button (input-only, external R5 pull-up to 3.3 V; use INPUT)
constexpr uint8_t MOVE_BTN = 34;

// LCD I2C bus (3.3 V side of U4 BSS138 level shifter)
constexpr uint8_t I2C_SDA = 21;
constexpr uint8_t I2C_SCL = 22;

// Wired UART2 link to ESP32-CAM (J8, 3.3 V logic)
constexpr uint8_t UART2_RX = 16;  // Receives camera TX
constexpr uint8_t UART2_TX = 17;  // Transmits to camera RX

// Safe logic levels
constexpr uint8_t STEPPER_EN_DISABLED = 1;  // HIGH disables A4988
constexpr uint8_t STEPPER_EN_ENABLED  = 0;  // LOW enables A4988
constexpr uint8_t RELAY_IDLE          = 0;  // LOW keeps Q1 off
constexpr uint8_t RELAY_ACTIVE        = 1;  // HIGH drives Q1 on
constexpr uint8_t MOVE_BTN_PRESSED    = 0;  // Active LOW

}  // namespace pins
}  // namespace chess_robot

#endif  // CHESS_ROBOT_PINS_REV_D_H
