// Cartesian Chess Robot (Rev D) — Overhead Camera Node (ESP32-CAM)
//
// Target Board Profile : AI Thinker ESP32-CAM (OV2640)
// Target Arduino Core  : ESP32 Arduino Core 3.x
// Active Phase         : Phase 1 — Minimal Compilable Stub (vision deferred to Phase 2)
//
// Notes:
// - No Wi-Fi / Bluetooth.
// - No motion control or direct motor commands from camera.
// - Wired UART link uses 115200 baud 8N1, 3.3 V logic, newline-terminated ASCII.
//   If using UART0 (TX GPIO1 / RX GPIO3), isolate the programmer during runtime
//   and suppress debug logs on that link.
// - In Phase 2, protocol.h will be mirrored into camera/src/shared/protocol.h.

#include <Arduino.h>

void setup() {
  // Phase 1 stub: camera sensor initialization and capture are added in Phase 2.
  Serial.begin(115200);
}

void loop() {
  // Phase 1 stub: idle.
}
