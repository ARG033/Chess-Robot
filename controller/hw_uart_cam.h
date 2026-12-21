#ifndef CHESS_ROBOT_HW_UART_CAM_H
#define CHESS_ROBOT_HW_UART_CAM_H

#include <stddef.h>
#include <stdint.h>

#include "src/shared/protocol.h"

namespace chess_robot {
namespace hw {

// Non-blocking UART2 adapter between U1 (RX2=16, TX2=17) and ESP32-CAM.
// 115200 baud, 8N1, newline-terminated ASCII using a fixed 128-byte LineAssembler.
// Zero String usage, zero dynamic heap allocation.
// Discards ESP32-CAM ROM boot chatter silently until a valid protocol v1 frame arrives.
class HwUartCam {
 public:
  static constexpr uint32_t kBaudRate      = 115200;
  static constexpr size_t   kRxBufferBytes = 512;

  void begin();

  bool sendRawLine(const char* line);
  bool sendHello();
  bool sendScan(uint32_t id);

  // Polls UART2 non-blockingly for one complete newline-terminated line.
  // Returns true when a valid post-boot-chatter line (or oversized line after
  // READY has been seen) is written into `out_line`.
  bool pollLine(char* out_line,
                size_t out_cap,
                size_t& out_len,
                bool& out_oversized);

  bool hasSeenReady() const { return seen_ready_; }
  uint32_t discardedBootLines() const { return discarded_boot_lines_; }
  uint32_t rxLines() const { return rx_lines_; }
  uint32_t txLines() const { return tx_lines_; }

 private:
  protocol::LineAssembler assembler_;
  bool seen_ready_ = false;
  uint32_t discarded_boot_lines_ = 0;
  uint32_t rx_lines_ = 0;
  uint32_t tx_lines_ = 0;
};

}  // namespace hw
}  // namespace chess_robot

#endif  // CHESS_ROBOT_HW_UART_CAM_H
