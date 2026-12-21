#include "hw_uart_cam.h"

#include <Arduino.h>
#include <string.h>

#include "src/shared/pins_rev_d.h"

namespace chess_robot {
namespace hw {

void HwUartCam::begin() {
  Serial2.setRxBufferSize(kRxBufferBytes);
  Serial2.begin(kBaudRate, SERIAL_8N1, pins::UART2_RX, pins::UART2_TX);
  assembler_.reset();
  seen_ready_ = false;
  discarded_boot_lines_ = 0;
  rx_lines_ = 0;
  tx_lines_ = 0;
}

bool HwUartCam::sendRawLine(const char* line) {
  if (line == nullptr || line[0] == '\0') {
    return false;
  }
  const size_t len = strlen(line);
  const size_t written = Serial2.write(reinterpret_cast<const uint8_t*>(line), len);
  if (written != len) {
    return false;
  }
  ++tx_lines_;
  return true;
}

bool HwUartCam::sendHello() {
  char buf[32];
  if (!protocol::formatHello(buf, sizeof(buf))) {
    return false;
  }
  return sendRawLine(buf);
}

bool HwUartCam::sendScan(uint32_t id) {
  char buf[32];
  if (!protocol::formatScan(id, buf, sizeof(buf))) {
    return false;
  }
  return sendRawLine(buf);
}

bool HwUartCam::pollLine(char* out_line,
                         size_t out_cap,
                         size_t& out_len,
                         bool& out_oversized) {
  out_len = 0;
  out_oversized = false;
  if (out_line == nullptr || out_cap == 0) {
    return false;
  }
  out_line[0] = '\0';

  while (Serial2.available() > 0) {
    const int raw = Serial2.read();
    if (raw < 0) {
      break;
    }

    const char* line = nullptr;
    size_t len = 0;
    bool oversized = false;
    if (!assembler_.feed(static_cast<char>(raw), line, len, oversized)) {
      continue;
    }

    if (!seen_ready_) {
      if (oversized) {
        ++discarded_boot_lines_;
        continue;
      }
      protocol::Message msg;
      const protocol::ParseStatus st =
          protocol::parseLine(line, len, msg, false, 0, false);
      if (st == protocol::ParseStatus::OK &&
          (msg.type == protocol::MsgType::READY ||
           msg.type == protocol::MsgType::HELLO ||
           msg.type == protocol::MsgType::BOARD ||
           msg.type == protocol::MsgType::ERR)) {
        seen_ready_ = true;
      } else {
        // Silently discard ESP32-CAM ROM bootloader chatter / noise before READY.
        ++discarded_boot_lines_;
        continue;
      }
    }

    if (oversized) {
      out_oversized = true;
      out_len = 0;
      out_line[0] = '\0';
      ++rx_lines_;
      return true;
    }

    const size_t copy_len = (len < out_cap - 1) ? len : (out_cap - 1);
    if (copy_len > 0) {
      memcpy(out_line, line, copy_len);
    }
    out_line[copy_len] = '\0';
    out_len = copy_len;
    out_oversized = false;
    ++rx_lines_;
    return true;
  }

  return false;
}

}  // namespace hw
}  // namespace chess_robot
