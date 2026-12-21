#include "hw_lcd.h"

#include <Arduino.h>
#include <Wire.h>
#include <new>
#include <stdio.h>
#include <string.h>

#include "src/shared/pins_rev_d.h"

namespace chess_robot {
namespace hw {
namespace {

void padLine(char* dst, uint8_t cols, const char* src) {
  uint8_t i = 0;
  if (src != nullptr) {
    while (i < cols && src[i] != '\0') {
      dst[i] = src[i];
      ++i;
    }
  }
  while (i < cols) {
    dst[i] = ' ';
    ++i;
  }
  dst[cols] = '\0';
}

}  // namespace

HwLcd::~HwLcd() {
  destroyInstance();
}

void HwLcd::applyWireConfig() {
  Wire.setClock(kI2cClockHz);
  Wire.setTimeOut(kI2cTimeoutMs);
}

bool HwLcd::probeAddress(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

uint8_t HwLcd::autoDetectAddress() {
  // Prefer the two most common PCF8574/PCF8574A backpack addresses first.
  if (probeAddress(0x27)) {
    return 0x27;
  }
  if (probeAddress(0x3F)) {
    return 0x3F;
  }
  // Fallback scan of standard PCF8574 (0x20..0x27) and PCF8574A (0x38..0x3F).
  for (uint8_t addr = 0x20; addr <= 0x26; ++addr) {
    if (probeAddress(addr)) {
      return addr;
    }
  }
  for (uint8_t addr = 0x38; addr <= 0x3E; ++addr) {
    if (probeAddress(addr)) {
      return addr;
    }
  }
  return 0;
}

void HwLcd::destroyInstance() {
  if (lcd_ != nullptr) {
    lcd_->~LiquidCrystal_I2C();
    lcd_ = nullptr;
  }
}

void HwLcd::markOffline() {
  if (online_) {
    online_ = false;
    test_hold_active_ = false;
    disconnect_notice_pending_ = true;
    last_reconnect_attempt_ms_ = static_cast<uint32_t>(millis());
  }
}

bool HwLcd::initAtAddress(uint8_t addr) {
  destroyInstance();
  lcd_ = new (lcd_storage_) LiquidCrystal_I2C(addr, cols_, rows_);
  lcd_->init();

  // Re-apply clock and timeout immediately after init(), since
  // LiquidCrystal_I2C::init() may call Wire.begin() and reset timeout settings.
  applyWireConfig();

  if (!probeAddress(addr)) {
    destroyInstance();
    online_ = false;
    return false;
  }

  lcd_->backlight();
  detected_addr_ = addr;
  online_ = true;
  return true;
}

bool HwLcd::begin(uint8_t cols, uint8_t rows) {
  cols_ = (cols < 1) ? 1 : (cols > ui::kMaxLcdCols ? ui::kMaxLcdCols : cols);
  rows_ = (rows < 1) ? 1 : (rows > ui::kMaxLcdRows ? ui::kMaxLcdRows : rows);

  destroyInstance();
  online_ = false;
  detected_addr_ = 0;
  test_hold_active_ = false;
  disconnect_notice_pending_ = false;
  reconnect_notice_pending_ = false;

  if (!wire_started_) {
    Wire.begin(pins::I2C_SDA, pins::I2C_SCL);
    wire_started_ = true;
  }
  applyWireConfig();

  const uint8_t addr = autoDetectAddress();
  if (addr == 0) {
    last_reconnect_attempt_ms_ = static_cast<uint32_t>(millis());
    return false;
  }

  const bool ok = initAtAddress(addr);
  last_reconnect_attempt_ms_ = static_cast<uint32_t>(millis());
  return ok;
}

uint8_t HwLcd::scanBus(uint8_t* out_addrs, uint8_t max_addrs) {
  if (!wire_started_) {
    Wire.begin(pins::I2C_SDA, pins::I2C_SCL);
    wire_started_ = true;
  }
  applyWireConfig();

  uint8_t count = 0;
  for (uint8_t addr = 0x08; addr <= 0x77; ++addr) {
    if (probeAddress(addr)) {
      if (out_addrs != nullptr && count < max_addrs) {
        out_addrs[count] = addr;
      }
      ++count;
    }
  }
  return count;
}

bool HwLcd::reprobe(ui::LcdFormatter& fmt) {
  const bool was_online = online_;
  const bool ok = begin(cols_, rows_);
  if (ok) {
    fmt.invalidate();
    if (!was_online) {
      reconnect_notice_pending_ = true;
    }
  }
  return ok;
}

bool HwLcd::render(ui::LcdFormatter& fmt) {
  if (!fmt.anyDirty()) {
    return online_;
  }
  if (!online_ || lcd_ == nullptr || detected_addr_ == 0) {
    return false;
  }

  // Guard against mid-run disconnect before issuing row writes.
  if (!probeAddress(detected_addr_)) {
    markOffline();
    return false;
  }

  const uint8_t limit = (fmt.rows() < rows_) ? fmt.rows() : rows_;
  for (uint8_t r = 0; r < limit; ++r) {
    if (fmt.isRowDirty(r)) {
      lcd_->setCursor(0, r);
      lcd_->print(fmt.line(r));
    }
  }

  if (!probeAddress(detected_addr_)) {
    markOffline();
    return false;
  }

  fmt.commit();
  return true;
}

bool HwLcd::showTestPattern(uint32_t now_ms, uint32_t hold_ms) {
  if (!online_) {
    if (!begin(cols_, rows_)) {
      return false;
    }
  }
  if (lcd_ == nullptr || !probeAddress(detected_addr_)) {
    markOffline();
    return false;
  }

  char raw0[32];
  snprintf(raw0,
           sizeof(raw0),
           "LCD OK 0x%02X %ux%u",
           static_cast<unsigned>(detected_addr_),
           static_cast<unsigned>(cols_),
           static_cast<unsigned>(rows_));

  char line[ui::kMaxLcdCols + 1];
  padLine(line, cols_, raw0);
  lcd_->setCursor(0, 0);
  lcd_->print(line);

  if (rows_ >= 2) {
    padLine(line, cols_, "0123456789ABCDEFGHIJ");
    lcd_->setCursor(0, 1);
    lcd_->print(line);
  }
  if (rows_ >= 3) {
    padLine(line, cols_, "I2C TIMEOUT: 50ms");
    lcd_->setCursor(0, 2);
    lcd_->print(line);
  }
  if (rows_ >= 4) {
    padLine(line, cols_, "PHASE 2 BENCH TEST");
    lcd_->setCursor(0, 3);
    lcd_->print(line);
  }

  if (!probeAddress(detected_addr_)) {
    markOffline();
    return false;
  }

  test_hold_active_ = true;
  test_hold_start_ms_ = now_ms;
  test_hold_ms_ = hold_ms;
  return true;
}

bool HwLcd::isTestHoldActive(uint32_t now_ms, ui::LcdFormatter& fmt) {
  if (!test_hold_active_) {
    return false;
  }
  if (static_cast<uint32_t>(now_ms - test_hold_start_ms_) >= test_hold_ms_) {
    test_hold_active_ = false;
    fmt.invalidate();
    return false;
  }
  return true;
}

void HwLcd::serviceReconnect(uint32_t now_ms, ui::LcdFormatter& fmt) {
  if (online_ || !wire_started_) {
    return;
  }
  if (static_cast<uint32_t>(now_ms - last_reconnect_attempt_ms_) <
      kReconnectIntervalMs) {
    return;
  }
  last_reconnect_attempt_ms_ = now_ms;

  applyWireConfig();
  const uint8_t target = (detected_addr_ != 0 && probeAddress(detected_addr_))
                             ? detected_addr_
                             : autoDetectAddress();
  if (target == 0) {
    return;
  }
  if (initAtAddress(target)) {
    fmt.invalidate();
    reconnect_notice_pending_ = true;
  }
}

bool HwLcd::takeDisconnectNotice() {
  if (!disconnect_notice_pending_) {
    return false;
  }
  disconnect_notice_pending_ = false;
  return true;
}

bool HwLcd::takeReconnectNotice() {
  if (!reconnect_notice_pending_) {
    return false;
  }
  reconnect_notice_pending_ = false;
  return true;
}

}  // namespace hw
}  // namespace chess_robot
