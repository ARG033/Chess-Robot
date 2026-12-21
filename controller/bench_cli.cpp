#include "bench_cli.h"

#include <Arduino.h>
#include <string.h>

#include "src/shared/pins_rev_d.h"
#include "src/shared/protocol.h"

namespace chess_robot {
namespace hw {
namespace {

bool isSpace(char c) {
  return c == ' ' || c == '\t';
}

char* trimInPlace(char* s) {
  while (*s != '\0' && isSpace(*s)) {
    ++s;
  }
  size_t n = strlen(s);
  while (n > 0 && isSpace(s[n - 1])) {
    s[--n] = '\0';
  }
  return s;
}

}  // namespace

void BenchCli::begin(HwLcd* lcd,
                     ui::LcdFormatter* lcd_fmt,
                     HwUartCam* cam,
                     const ui::ButtonDebouncer* move_btn,
                     const uint32_t* btn_press_count,
                     const CalibrationConfig* cal,
                     const MockGameCallbacks* game_cb) {
  lcd_ = lcd;
  lcd_fmt_ = lcd_fmt;
  cam_ = cam;
  move_btn_ = move_btn;
  btn_press_count_ = btn_press_count;
  cal_ = cal;
  game_cb_ = (game_cb != nullptr) ? *game_cb : MockGameCallbacks{};

  rx_buf_[0] = '\0';
  rx_len_ = 0;
  rx_overflow_ = false;
  relay_pulse_active_ = false;
  relay_pulse_start_ms_ = 0;
  next_bench_scan_id_ = 100;
  bench_scan_pending_ = false;
  pending_bench_scan_id_ = 0;
  bench_scan_sent_ms_ = 0;
}

bool BenchCli::isMockActive() const {
  return game_cb_.is_active != nullptr && game_cb_.is_active();
}

void BenchCli::update(uint32_t now_ms) {
  // Always enforce bounded relay pulse auto-shutoff first.
  if (relay_pulse_active_ &&
      static_cast<uint32_t>(now_ms - relay_pulse_start_ms_) >= kRelayPulseMs) {
    digitalWrite(pins::RELAY, pins::RELAY_IDLE);
    relay_pulse_active_ = false;
    Serial.println("[RELAY_TEST] GPIO 18 returned LOW (idle).");
  }

  // Report bench SCAN timeout if camera does not reply in time.
  if (bench_scan_pending_ &&
      static_cast<uint32_t>(now_ms - bench_scan_sent_ms_) >= kBenchScanTimeoutMs) {
    bench_scan_pending_ = false;
    Serial.printf("[CAM] SCAN,%lu timed out after %lu ms\n",
                  static_cast<unsigned long>(pending_bench_scan_id_),
                  static_cast<unsigned long>(kBenchScanTimeoutMs));
  }

  while (Serial.available() > 0) {
    const int raw = Serial.read();
    if (raw < 0) {
      break;
    }
    const char c = static_cast<char>(raw);
    if (c == '\r' || c == '\n') {
      if (rx_overflow_) {
        rx_overflow_ = false;
        rx_len_ = 0;
        Serial.println("[CLI] ERR: command too long (ignored)");
        continue;
      }
      if (rx_len_ == 0) {
        continue;
      }
      rx_buf_[rx_len_] = '\0';
      rx_len_ = 0;
      executeLine(rx_buf_, now_ms);
      continue;
    }
    if (rx_overflow_) {
      continue;
    }
    if (rx_len_ + 1 >= kMaxCmdLen) {
      rx_overflow_ = true;
      rx_len_ = 0;
      continue;
    }
    rx_buf_[rx_len_++] = c;
  }
}

void BenchCli::onCameraMessage(const char* line, size_t len, bool oversized) {
  if (!bench_scan_pending_ || oversized || line == nullptr) {
    return;
  }
  protocol::Message msg;
  const protocol::ParseStatus st =
      protocol::parseLine(line, len, msg, true, pending_bench_scan_id_, false);
  if ((st == protocol::ParseStatus::OK ||
       st == protocol::ParseStatus::ERR_UNKNOWN_CELL) &&
      (msg.type == protocol::MsgType::BOARD ||
       msg.type == protocol::MsgType::ERR)) {
    bench_scan_pending_ = false;
  }
}

void BenchCli::executeLine(char* raw_line, uint32_t now_ms) {
  char* line = trimInPlace(raw_line);
  if (line[0] == '\0') {
    return;
  }

  // Split into command token and optional argument.
  char* arg = line;
  while (*arg != '\0' && !isSpace(*arg)) {
    ++arg;
  }
  if (*arg != '\0') {
    *arg++ = '\0';
    arg = trimInPlace(arg);
  }

  if (strcmp(line, "help") == 0) {
    printHelp();
  } else if (strcmp(line, "status") == 0) {
    printStatus();
  } else if (strcmp(line, "i2c_scan") == 0) {
    cmdI2cScan();
  } else if (strcmp(line, "btn_status") == 0) {
    cmdBtnStatus();
  } else if (strcmp(line, "lcd_test") == 0) {
    cmdLcdTest(now_ms);
  } else if (strcmp(line, "cam_ping") == 0) {
    cmdCamPing();
  } else if (strcmp(line, "cam_scan") == 0) {
    cmdCamScan(arg, now_ms);
  } else if (strcmp(line, "relay_test") == 0) {
    cmdRelayTest(now_ms);
  } else if (strcmp(line, "stop") == 0) {
    cmdStop();
  } else if (strcmp(line, "mock_start") == 0) {
    if (game_cb_.start_mock != nullptr) {
      game_cb_.start_mock(now_ms);
    } else {
      Serial.println("[CLI] mock_start unavailable.");
    }
  } else if (strcmp(line, "mock_done") == 0) {
    if (game_cb_.confirm_hand_move != nullptr) {
      game_cb_.confirm_hand_move(now_ms);
    } else {
      Serial.println("[CLI] mock_done unavailable.");
    }
  } else if (strcmp(line, "mock_stop") == 0) {
    if (game_cb_.stop_mock != nullptr) {
      game_cb_.stop_mock();
    } else {
      Serial.println("[CLI] mock_stop unavailable.");
    }
  } else if (strcmp(line, "confirm") == 0) {
    if (game_cb_.confirm_setup != nullptr) {
      game_cb_.confirm_setup(now_ms);
    } else {
      Serial.println("[CLI] confirm unavailable.");
    }
  } else if (strcmp(line, "promo") == 0) {
    cmdPromo(arg, now_ms);
  } else if (strcmp(line, "retry") == 0) {
    if (game_cb_.retry_action != nullptr) {
      game_cb_.retry_action(now_ms);
    } else {
      Serial.println("[CLI] retry unavailable.");
    }
  } else if (strcmp(line, "reconcile") == 0) {
    cmdReconcile(arg, now_ms);
  } else {
    Serial.printf("[CLI] Unknown command '%s'. Type 'help'.\n", line);
  }
}

void BenchCli::printHelp() {
  Serial.println("--- Phase 2 Bench & Mock-Game CLI (115200, Newline) ---");
  Serial.println("  help                    Show this command list");
  Serial.println("  status                  Show safety lockout, pin, LCD, button, UART2, heap & FSM");
  Serial.println("  i2c_scan                Scan GPIO 21/22 I2C bus and re-probe LCD (0x27 / 0x3F)");
  Serial.println("  btn_status              Read MOVE button (GPIO 34) raw/debounced state & count");
  Serial.println("  lcd_test                Show 4 s LCD self-test pattern");
  Serial.println("  cam_ping                Send HELLO,1 over UART2 (TX2=17, RX2=16)");
  Serial.println("  cam_scan [id]           Send SCAN,<id> (bench mode only, 5 s timeout)");
  Serial.println("  relay_test              Opt-in 500 ms GPIO 18 HIGH pulse (UNPLUG MAGNET FIRST!)");
  Serial.println("  stop                    Force RELAY=LOW, stop mock game & lock out calibration");
  Serial.println("  mock_start              Start live mocked-motion game (MockActuator ONLY)");
  Serial.println("  mock_done               Confirm robot piece moved by hand -> VERIFY_REPLY scan");
  Serial.println("  mock_stop               Stop mock game & restore calibration.valid=false");
  Serial.println("  confirm                 Confirm manual setup / retry VERIFY_SETUP scan");
  Serial.println("  promo <q|r|b|n>         Resolve ambiguous human pawn promotion");
  Serial.println("  retry                   Retry VERIFY_REPLY or confirm robot promotion swap");
  Serial.println("  reconcile <commit|clear> Resolve pending move in MANUAL_ASSIST / FAULT");
}

void BenchCli::printStatus() {
  const bool cal_valid = (cal_ != nullptr) ? cal_->valid : false;
  Serial.printf("[STATUS] calibration.valid=%s (mock_game=%s)\n",
                cal_valid ? "true (MOCK ONLY)" : "false (ACTUATION LOCKED OUT)",
                isMockActive() ? "ACTIVE" : "OFF");
  Serial.printf("[STATUS] PINS: X_EN=%d Y_EN=%d MS=%d/%d/%d RELAY=%d SERVO(IO23)=UNATTACHED\n",
                digitalRead(pins::X_EN),
                digitalRead(pins::Y_EN),
                digitalRead(pins::MS1),
                digitalRead(pins::MS2),
                digitalRead(pins::MS3),
                digitalRead(pins::RELAY));
  if (lcd_ != nullptr && lcd_->isOnline()) {
    Serial.printf("[STATUS] LCD: ONLINE at 0x%02X (%ux%u, timeout=%ums)\n",
                  static_cast<unsigned>(lcd_->detectedAddress()),
                  static_cast<unsigned>(lcd_->cols()),
                  static_cast<unsigned>(lcd_->rows()),
                  static_cast<unsigned>(HwLcd::kI2cTimeoutMs));
  } else {
    Serial.println("[STATUS] LCD: OFFLINE (graceful no-op)");
  }
  cmdBtnStatus();
  if (cam_ != nullptr) {
    Serial.printf("[STATUS] UART2: ready=%s rx=%lu tx=%lu discarded_boot=%lu\n",
                  cam_->hasSeenReady() ? "true" : "false",
                  static_cast<unsigned long>(cam_->rxLines()),
                  static_cast<unsigned long>(cam_->txLines()),
                  static_cast<unsigned long>(cam_->discardedBootLines()));
  }
  if (game_cb_.print_game_status != nullptr) {
    game_cb_.print_game_status();
  }
  Serial.printf("[STATUS] HEAP: free=%lu B, max_alloc=%lu B\n",
                static_cast<unsigned long>(ESP.getFreeHeap()),
                static_cast<unsigned long>(ESP.getMaxAllocHeap()));
}

void BenchCli::cmdI2cScan() {
  if (lcd_ == nullptr || lcd_fmt_ == nullptr) {
    Serial.println("[I2C] LCD adapter unavailable.");
    return;
  }
  uint8_t addrs[16] = {};
  const uint8_t count = lcd_->scanBus(addrs, sizeof(addrs));
  if (count == 0) {
    Serial.println("[I2C] No devices responded on SDA=21 SCL=22.");
  } else {
    Serial.printf("[I2C] Found %u device(s):", static_cast<unsigned>(count));
    const uint8_t show = (count < sizeof(addrs)) ? count : sizeof(addrs);
    for (uint8_t i = 0; i < show; ++i) {
      Serial.printf(" 0x%02X", static_cast<unsigned>(addrs[i]));
    }
    Serial.println();
  }
  if (lcd_->reprobe(*lcd_fmt_)) {
    Serial.printf("[I2C] LCD online at 0x%02X (%ux%u, timeout=%ums)\n",
                  static_cast<unsigned>(lcd_->detectedAddress()),
                  static_cast<unsigned>(lcd_->cols()),
                  static_cast<unsigned>(lcd_->rows()),
                  static_cast<unsigned>(HwLcd::kI2cTimeoutMs));
  } else {
    Serial.println("[I2C] LCD not detected (expected 0x27 or 0x3F).");
  }
}

void BenchCli::cmdBtnStatus() {
  const int raw = digitalRead(pins::MOVE_BTN);
  const bool pressed = (move_btn_ != nullptr) ? move_btn_->isPressed() : false;
  const bool armed = (move_btn_ != nullptr) ? move_btn_->isArmed() : false;
  const uint32_t last_ms = (move_btn_ != nullptr) ? move_btn_->lastPressMs() : 0;
  const uint32_t count = (btn_press_count_ != nullptr) ? *btn_press_count_ : 0;
  Serial.printf("[BTN] GPIO34 raw=%s debounced=%s armed=%s last_press_ms=%lu count=%lu\n",
                (raw == LOW) ? "LOW" : "HIGH",
                pressed ? "PRESSED" : "RELEASED",
                armed ? "true" : "false",
                static_cast<unsigned long>(last_ms),
                static_cast<unsigned long>(count));
}

void BenchCli::cmdLcdTest(uint32_t now_ms) {
  if (lcd_ == nullptr) {
    Serial.println("[LCD_TEST] LCD adapter unavailable.");
    return;
  }
  if (lcd_->showTestPattern(now_ms, 4000)) {
    Serial.printf("[LCD_TEST] Displayed test pattern on 0x%02X for 4000 ms.\n",
                  static_cast<unsigned>(lcd_->detectedAddress()));
  } else {
    Serial.println("[LCD_TEST] Failed — LCD not responding on I2C.");
  }
}

void BenchCli::cmdCamPing() {
  if (cam_ == nullptr) {
    Serial.println("[CAM] UART2 adapter unavailable.");
    return;
  }
  if (cam_->sendHello()) {
    Serial.println("[TX -> CAM] HELLO,1");
  } else {
    Serial.println("[CAM] Failed to send HELLO,1.");
  }
}

void BenchCli::cmdCamScan(const char* arg, uint32_t now_ms) {
  if (isMockActive()) {
    Serial.println("[CLI] Blocked while mock game is active (FSM owns SCAN IDs). Run 'mock_stop' first.");
    return;
  }
  if (cam_ == nullptr) {
    Serial.println("[CAM] UART2 adapter unavailable.");
    return;
  }
  uint32_t id = 0;
  if (arg != nullptr && arg[0] != '\0') {
    if (!protocol::parseUint32Strict(arg, strlen(arg), id)) {
      Serial.println("[CAM] Usage: cam_scan [unsigned_id]");
      return;
    }
  } else {
    id = next_bench_scan_id_++;
  }

  if (cam_->sendScan(id)) {
    bench_scan_pending_ = true;
    pending_bench_scan_id_ = id;
    bench_scan_sent_ms_ = now_ms;
    Serial.printf("[TX -> CAM] SCAN,%lu\n", static_cast<unsigned long>(id));
  } else {
    Serial.println("[CAM] Failed to send SCAN command.");
  }
}

void BenchCli::cmdRelayTest(uint32_t now_ms) {
  if (isMockActive()) {
    Serial.println("[CLI] Blocked while mock game is active. Run 'mock_stop' first.");
    return;
  }
  Serial.printf("[RELAY_TEST] WARNING: Keep electromagnet physically UNPLUGGED! "
                "Pulsing GPIO 18 HIGH for %lu ms...\n",
                static_cast<unsigned long>(kRelayPulseMs));
  relay_pulse_active_ = true;
  relay_pulse_start_ms_ = now_ms;
  digitalWrite(pins::RELAY, pins::RELAY_ACTIVE);
}

void BenchCli::cmdStop() {
  digitalWrite(pins::RELAY, pins::RELAY_IDLE);
  relay_pulse_active_ = false;
  bench_scan_pending_ = false;
  if (isMockActive() && game_cb_.stop_mock != nullptr) {
    game_cb_.stop_mock();
  }
  Serial.println("[SAFE] RELAY=LOW, steppers disabled, actuation locked out.");
}

void BenchCli::cmdPromo(const char* arg, uint32_t now_ms) {
  if (game_cb_.submit_promo == nullptr) {
    Serial.println("[CLI] promo unavailable.");
    return;
  }
  if (arg == nullptr || strlen(arg) != 1) {
    Serial.println("[CLI] Usage: promo <q|r|b|n>");
    return;
  }
  char p = arg[0];
  if (p >= 'A' && p <= 'Z') {
    p = static_cast<char>(p - 'A' + 'a');
  }
  if (p != 'q' && p != 'r' && p != 'b' && p != 'n') {
    Serial.println("[CLI] Usage: promo <q|r|b|n>");
    return;
  }
  game_cb_.submit_promo(p, now_ms);
}

void BenchCli::cmdReconcile(const char* arg, uint32_t now_ms) {
  if (game_cb_.reconcile == nullptr) {
    Serial.println("[CLI] reconcile unavailable.");
    return;
  }
  if (arg != nullptr && strcmp(arg, "commit") == 0) {
    game_cb_.reconcile(true, now_ms);
  } else if (arg != nullptr && strcmp(arg, "clear") == 0) {
    game_cb_.reconcile(false, now_ms);
  } else {
    Serial.println("[CLI] Usage: reconcile <commit|clear>");
  }
}

}  // namespace hw
}  // namespace chess_robot
