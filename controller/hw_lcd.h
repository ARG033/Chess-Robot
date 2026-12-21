#ifndef CHESS_ROBOT_HW_LCD_H
#define CHESS_ROBOT_HW_LCD_H

#include <stdint.h>

#include <LiquidCrystal_I2C.h>

#include "src/ui/lcd_formatter.h"

namespace chess_robot {
namespace hw {

// ESP32 I2C LCD hardware adapter (PCF8574 backpack via U4 BSS138 level shifter).
// Uses LiquidCrystal_I2C by Frank de Brabander with Wire.setTimeOut(50) enforced
// both before and after lcd.init(), placement-new storage (zero heap churn),
// diff-only line updates, and graceful no-op fallback on missing/disconnected LCD.
class HwLcd {
 public:
  static constexpr uint16_t kI2cTimeoutMs        = 50;
  static constexpr uint32_t kI2cClockHz          = 100000;
  static constexpr uint32_t kReconnectIntervalMs = 2000;

  ~HwLcd();

  // Initializes Wire on Rev D GPIO 21/22, auto-detects 0x27 / 0x3F (or PCF8574
  // fallback range), initializes the display, and re-applies Wire.setTimeOut(50).
  bool begin(uint8_t cols = ui::kDefaultLcdCols,
             uint8_t rows = ui::kDefaultLcdRows);

  // Scans I2C addresses 0x08..0x77 with Wire timeout protection.
  // Returns the total number of ACKing devices found (stores up to max_addrs).
  uint8_t scanBus(uint8_t* out_addrs, uint8_t max_addrs);

  // Destroys any existing instance, re-runs auto-detection & init, and
  // invalidates `fmt` so the full screen repaints when online.
  bool reprobe(ui::LcdFormatter& fmt);

  // Writes ONLY dirty rows from `fmt` to the LCD and calls fmt.commit().
  // Safe no-op when offline or disconnected mid-run.
  bool render(ui::LcdFormatter& fmt);

  // Displays a short self-test pattern for `hold_ms` milliseconds.
  bool showTestPattern(uint32_t now_ms, uint32_t hold_ms = 4000);

  // Returns true while the test pattern hold timer is still active.
  // Automatically invalidates `fmt` upon expiry so normal UI repaints.
  bool isTestHoldActive(uint32_t now_ms, ui::LcdFormatter& fmt);

  // Periodically attempts safe non-blocking reconnect when offline.
  void serviceReconnect(uint32_t now_ms, ui::LcdFormatter& fmt);

  bool isOnline() const { return online_; }
  uint8_t detectedAddress() const { return detected_addr_; }
  uint8_t cols() const { return cols_; }
  uint8_t rows() const { return rows_; }

  bool takeDisconnectNotice();
  bool takeReconnectNotice();

 private:
  void applyWireConfig();
  bool probeAddress(uint8_t addr);
  uint8_t autoDetectAddress();
  bool initAtAddress(uint8_t addr);
  void destroyInstance();
  void markOffline();

  alignas(LiquidCrystal_I2C) uint8_t lcd_storage_[sizeof(LiquidCrystal_I2C)] = {};
  LiquidCrystal_I2C* lcd_ = nullptr;

  uint8_t cols_ = ui::kDefaultLcdCols;
  uint8_t rows_ = ui::kDefaultLcdRows;
  uint8_t detected_addr_ = 0;
  bool online_ = false;
  bool wire_started_ = false;

  bool disconnect_notice_pending_ = false;
  bool reconnect_notice_pending_ = false;
  uint32_t last_reconnect_attempt_ms_ = 0;

  bool test_hold_active_ = false;
  uint32_t test_hold_start_ms_ = 0;
  uint32_t test_hold_ms_ = 0;
};

}  // namespace hw
}  // namespace chess_robot

#endif  // CHESS_ROBOT_HW_LCD_H
