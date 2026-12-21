# Phase 2 Implementation Plan — Isolated Electronics, UI & Overhead Vision

> Reference: `docs/phase2_electronics_ui_vision.md`, `docs/hardware_breadboard_spec.md`, and `AGENTS.md`

---

## 1. Phase 1 Host Test Verification (Baseline Check)

Verified via the mixed C11 + C++17 host test command (`gcc`/`g++ 16.2.0` with `-Wall -Wextra`):

```powershell
gcc -std=c11 -Wall -Wextra -c controller/src/chess/third_party/mcu-max/mcu-max.c -o mcu-max.o
if ($LASTEXITCODE -eq 0) {
  g++ -std=c++17 -Wall -Wextra -Icontroller/src controller/src/chess/third_party/thc/thc.cpp mcu-max.o controller/src/chess/chess_rules_wrapper.cpp controller/src/chess/chess_ai_wrapper.cpp controller/src/motion/waypoint_planner.cpp controller/src/fsm/game_fsm.cpp tests/test_milestone1.cpp -o test_milestone1.exe
  if ($LASTEXITCODE -eq 0) { .\test_milestone1.exe }
}
```

* **Status:** **PASSED — `784 / 784` assertions run, `0` failed** *(commit `9a12468` expanded the original 477-assertion baseline to 784 assertions; all Checks 1–5 plus hardened edge-case tests pass).*
* **Compiler warnings:** **0 warnings** in `mcu-max.c` and all project source/test files (`chess_rules_wrapper.cpp`, `chess_ai_wrapper.cpp`, `waypoint_planner.cpp`, `game_fsm.cpp`, `test_milestone1.cpp`). Only existing upstream warnings inside unmodified vendored `thc.cpp` appeared.
* **Verification scope:** Host-tested only (Arduino IDE compile and hardware bench verification happen during Phase 2).

---

## 2. Hard Safety & Architecture Guardrails

* **Zero physical motor or servo actuation:**
  * `CalibrationConfig::valid` remains `false` as the production default.
  * On boot, reset, and Serial reconnect: `X_EN=HIGH` (GPIO 13), `Y_EN=HIGH` (GPIO 25), `X_STEP/DIR` (27/26) `LOW`, `Y_STEP/DIR` (33/32) `LOW`, `MS1/MS2/MS3` (14/4/19) `LOW`, `RELAY` (18) `LOW`.
  * Do **not** attach servo PWM on `GPIO 23` in Phase 2.
  * Gameplay continues using `MockActuator` to log planned waypoints.
* **Bench electrical safety:**
  * Disconnect external 12 V power before connecting USB to flash U1 or ESP32-CAM.
  * Keep the electromagnet physically unplugged during any `relay_test` bench check.
* **Portable `*/src/` separation:**
  * Zero `<Arduino.h>`, `<Wire.h>`, or ESP32-only headers inside `controller/src/` or `camera/src/`.
  * ESP32 hardware adapters live as Arduino IDE sketch tabs alongside `controller.ino` and `camera.ino` using `"src/..."` relative includes.
* **Protocol single source of truth:**
  * `controller/src/shared/protocol.h` is canonical and mirrored byte-for-byte into `camera/src/shared/protocol.h` in the same commit whenever protocol changes are made.

---

## 3. Proposed Phase 2 File Tree

```text
Chess-Robot/
├── README.md                              # [UPDATE] Add Phase 2 Library Manager deps, Core 3.x settings, bench/cal commands & host test commands
├── controller/
│   ├── controller.ino                     # [UPDATE] Safe pin init + LCD UI, debounced MOVE btn, UART2 link, MockActuator live gameplay, bench CLI
│   ├── hw_lcd.h                           # [NEW] ESP32 I2C LCD adapter: auto-detect 0x27/0x3F, Wire.setTimeOut(ms), zero-heap diff updates
│   ├── hw_lcd.cpp                         # [NEW]
│   ├── hw_uart_cam.h                      # [NEW] ESP32 UART2 (RX2=16, TX2=17) non-blocking 128B LineAssembler + ROM boot-chatter discard
│   ├── hw_uart_cam.cpp                    # [NEW]
│   ├── bench_cli.h                        # [NEW] USB Serial bench CLI (i2c_scan, btn_status, guarded relay_test, cam_ping/scan, mock_start, recovery)
│   ├── bench_cli.cpp                      # [NEW]
│   └── src/                               # 100% pure C++17 (no <Arduino.h>)
│       ├── shared/
│       │   ├── pins_rev_d.h               # [KEEP] Exact Rev D GPIO contract
│       │   └── protocol.h                 # [KEEP] Canonical UART2 protocol v1
│       ├── chess/                         # [KEEP] Vendored thc + mcu-max + wrappers
│       ├── motion/                        # [KEEP] CalibrationConfig (valid=false default), IActuator, MockActuator, WaypointPlanner
│       ├── fsm/                           # [KEEP] Non-blocking 3-slot GameFsm
│       └── ui/                            # [NEW] Pure C++17 host-testable UI logic
│           ├── button_debouncer.h         # [NEW] Non-blocking 30–50 ms debouncer, falling-edge latch, release-to-rearm, rollover-safe millis()
│           ├── lcd_formatter.h            # [NEW] Fixed-buffer 16x2 / 20x4 formatter (state, MM:SS, H/R UCI moves, errors) + per-line diff flags
│           └── lcd_formatter.cpp          # [NEW]
├── camera/
│   ├── camera.ino                         # [UPDATE] AI Thinker ESP32-CAM entry: silent protocol v1 responder + opt-in CAL_* bench calibration CLI
│   ├── cam_capture.h                      # [NEW] AI Thinker OV2640 pin map, QVGA RGB565 init, RAII FrameBufferGuard (zero fb leaks)
│   ├── cam_capture.cpp                    # [NEW]
│   ├── cam_config_store.h                 # [NEW] ESP32 Preferences (NVS) load/save for 4 corners, rotation, and RGB/HSV thresholds
│   ├── cam_config_store.cpp               # [NEW]
│   └── src/                               # 100% pure C++17 (no <Arduino.h> / esp_camera.h)
│       ├── shared/
│       │   └── protocol.h                 # [NEW] Byte-for-byte mirror of controller/src/shared/protocol.h
│       └── vision/                        # [NEW] Pure C++17 host-testable overhead vision math
│           ├── vision_config.h            # [NEW] 4-corner coords, board orientation, HSV/chroma thresholds, patch margins, multi-frame settings
│           ├── homography.h               # [NEW] 3x3 2D homography solver mapping 4 board corners <-> canonical 8x8 grid (a1=0..h8=63)
│           ├── homography.cpp             # [NEW]
│           ├── color_classifier.h         # [NEW] Big-endian RGB565 inner-patch sampler, ./M/O/? classifier, confidence 0..100, multi-frame consensus
│           └── color_classifier.cpp       # [NEW]
└── tests/
    ├── test_milestone1.cpp                # [KEEP] Existing Phase 1 regression suite (784/784)
    └── test_phase2.cpp                    # [NEW] Native g++ C++17 unit tests for ButtonDebouncer, LcdFormatter, Homography, ColorClassifier & protocol sync
```

---

## 4. Global Arduino Library Manager Dependencies (to document in `README.md`)

* **Install from Arduino Library Manager (1 external library for Phase 2):**
  * **`LiquidCrystal I2C`** by **Frank de Brabander** (v`1.1.2`, `#include <LiquidCrystal_I2C.h>`) — PCF8574 I2C LCD backpack driver for `controller/controller.ino`.
    * *ESP32 Arduino Core 3.x note:* Emits a harmless `claims to run on avr architecture(s)` warning; compiles and runs cleanly. Do **not** install `NewLiquidCrystal` (incompatible constructor signature).
* **Built into `esp32` by Espressif Systems (ESP32 Arduino Core 3.x — no separate install):**
  * `Wire.h` (`Wire.setTimeOut(ms)` in milliseconds on U1)
  * `HardwareSerial` / `Serial2` (U1 UART2 on `GPIO 16/17`)
  * `esp_camera.h` (`AI Thinker ESP32-CAM` OV2640 driver; requires **Tools → PSRAM: Enabled** for QVGA RGB565)
  * `Preferences.h` (ESP32-CAM NVS storage for saved corner/color calibration)
* **Deferred to Phase 3 (not installed/used in Phase 2):**
  * `ESP32Servo` (`GPIO 23` remains unattached throughout Phase 2).

---

## 5. Phase 2 Implementation Steps

### Step 1 — Portable UI Logic & Protocol Mirror
* Create `controller/src/ui/button_debouncer.h` (active-LOW `GPIO 34` logic, 40 ms debounce window, single-press latch + release-to-rearm) and `controller/src/ui/lcd_formatter.{h,cpp}` (fixed-size `char[]` buffers supporting `16×2` default and `20×4`, formatting FSM state, `MM:SS` human clock, `H:<uci> R:<uci>`, error prompts, and line-diff tracking).
* Mirror `controller/src/shared/protocol.h` byte-for-byte into `camera/src/shared/protocol.h`.
* Create `tests/test_phase2.cpp` covering debouncer bounce/hold/rollover behavior, LCD layout/diff behavior, and protocol mirror round-trips.
* **Test gate:** Both `test_milestone1` (784/784) and `test_phase2` compile and pass natively via `gcc`/`g++` with zero warnings in project code.

### Step 2 — Controller Isolated Hardware Bring-Up (`controller/`)
* Implement `hw_lcd.{h,cpp}` (I2C scan auto-detecting `0x27` / `0x3F`, `Wire.setTimeOut(50)` enforced before & after `lcd.init()`, diff-only writes, graceful fallback if LCD is unplugged).
* Implement `hw_uart_cam.{h,cpp}` (`Serial2` at 115200 8N1 on `RX2=16`, `TX2=17`, fixed 128-byte `LineAssembler`, discarding ESP32-CAM ROM boot chatter prior to `READY,1`).
* Implement `bench_cli.{h,cpp}` and update `controller/controller.ino` with isolated bench diagnostics (`i2c_scan`, `btn_status`, `cam_ping`, `cam_scan`, and opt-in bounded `relay_test` that warns to keep the electromagnet unplugged and auto-drops `GPIO 18` `LOW`). Keep `CalibrationConfig::valid = false`, `X_EN/Y_EN=HIGH`, `STEP/DIR/MS1..3/RELAY=LOW`, and `GPIO 23` unattached.
* **Test gate:** Host test suites pass + Arduino IDE Verify (`ESP32 Dev Module`, Core 3.x) + isolated breadboard checks for LCD, `MOVE` button (`INPUT` + external 10 kΩ `R5`), and relay boot/reset safety.

### Step 3 — Overhead Vision Pipeline & ESP32-CAM Firmware (`camera/`)
* Implement pure C++17 `camera/src/vision/{vision_config.h, homography.h/.cpp, color_classifier.h/.cpp}`:
  * 3×3 2D homography from 4 board corner pixels to canonical `8×8` (`a1=0 .. h8=63`) with configurable 90° rotation / mirroring.
  * Big-endian `RGB565` inner-patch sampling (avoiding borders, glare highlights, and low-saturation piece symbols) classifying `.`, `M`, `O`, `?` with overall confidence `0..100` and multi-frame consensus.
* Expand `tests/test_phase2.cpp` with synthetic perspective-warped big-endian RGB565 test frames (clean moves, glare, occlusion `?`, multi-frame disagreement).
* Implement `camera/cam_capture.{h,cpp}` (AI Thinker OV2640 QVGA RGB565 + RAII `FrameBufferGuard` guaranteeing `esp_camera_fb_return()` on every path), `camera/cam_config_store.{h,cpp}` (NVS save/load), and `camera/camera.ino` (quiet protocol v1 `HELLO`/`READY`/`SCAN`/`BOARD`/`ERR` mode + opt-in `CAL_*` Serial commands to dump per-square RGB/HSV stats and tune corners/thresholds under real 12 V lighting).
* **Test gate:** Full host tests (`test_milestone1` + `test_phase2`) pass + Arduino IDE Verify (`AI Thinker ESP32-CAM`, Core 3.x, PSRAM Enabled) + standalone camera calibration & `SCAN`/`BOARD` bench test.

### Step 4 — Live Mocked-Motion Integration, Documentation & Phase 2 Acceptance Checkpoint
* Connect U1 `GameFsm` + `hw_lcd` + `ButtonDebouncer` + `hw_uart_cam` + `MockActuator` in `controller/controller.ino`:
  * `CalibrationConfig::valid` remains `false` by default on boot/reset/Serial reconnect (all physical actuation pins locked out).
  * Provide an explicit Phase 2 Serial command (e.g., `mock_start`) that enables nominal CAD geometry **solely for `MockActuator` waypoint logging** and pauses after logging the robot's reply waypoints so the operator can move the robot's piece by hand and press `MOVE` to trigger `VERIFY_REPLY` via the real camera.
* Update `README.md` with Phase 2 dependencies, Core 3.x board settings, host test commands, and bench/calibration CLI usage.
* **Phase 2 Acceptance Checkpoint** (`docs/phase2_electronics_ui_vision.md` §4):
  1. Host regression suite passes (`test_milestone1` 784/784 + `test_phase2`, zero warnings in project code).
  2. Both `controller/controller.ino` (`ESP32 Dev Module`) and `camera/camera.ino` (`AI Thinker ESP32-CAM`) verify cleanly in Arduino IDE 2.x on ESP32 Arduino Core 3.x.
  3. Isolated bench checks pass: I2C LCD auto-detect & non-hanging timeout, `MOVE` button debounce, relay `LOW` on boot/reset, UART2 `HELLO`/`READY` and `SCAN`/`BOARD` round-trips.
  4. End-to-end live mocked-motion gameplay: hand move → physical `MOVE` button → UART2 `SCAN`/`BOARD` → U1 legal move validation & AI reply displayed on real I2C LCD → planned waypoints logged via `MockActuator` with zero physical motor/servo actuation.

---

## 6. Approved Decisions & Additions

1. **File tree, library, and 4-step plan:** Approved (`LiquidCrystal I2C` by Frank de Brabander v`1.1.2`).
2. **LCD dimensions:** **16×2** default (`20×4` support retained in `LcdFormatter`).
3. **Mocked-motion `VERIFY_REPLY` pause:** Approved — pause after `MockActuator` logs the robot's reply so the operator can move the robot's piece by hand and press `MOVE` (or enter a Serial command) to trigger `VERIFY_REPLY`. Handled strictly inside the `controller/controller.ino` Phase 2 harness rather than changing `GameFsm`'s real Phase 3 auto-verify behavior.
4. **Step 2 addition — Controller boot diagnostics (`controller.ino`):** Print chip model, flash size, free heap, largest contiguous heap block, PSRAM status, detected I2C LCD address, and `CalibrationConfig::valid=false` lockout status on USB Serial at boot. Keep `GameFsm` static/global (not on `loop()`'s stack) and guard against a missing LCD cleanly.
5. **Step 3 addition — ESP32-CAM stale-frame & silent-UART guard (`camera/`):** On each `SCAN`, flush/discard stale cached DMA frames (or use `CAMERA_GRAB_LATEST`) so we never classify an old board state. In normal protocol mode, suppress ESP-IDF/Arduino debug output on UART0 (`Serial.setDebugOutput(false)` and `esp_log_level_set("*", ESP_LOG_NONE)`) so driver logs never corrupt `BOARD` frames.
6. **Step 3 addition — ESP32-CAM visual corner check (`CAL_SNAP`):** Add a Serial `CAL_SNAP` command using built-in `frame2jpg()` (`img_converters.h`) that draws the current 4-corner / 8×8 grid overlay onto a copy of the RGB565 frame and dumps it as Base64 JPEG between `---BEGIN_JPG---` / `---END_JPG---` markers (plus a decode note in `README.md`) to visually inspect and confirm the 4 corner pixel coordinates on a laptop.
