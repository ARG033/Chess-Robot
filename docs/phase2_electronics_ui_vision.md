# Phase 2: Isolated Electronics, UI & Overhead Vision (No Motor Actuation)

## 1. Objective
Bring up all non-moving hardware subsystems on the Rev D breadboard and integrate them with the Phase 1 chess/FSM core:
1. **I2C LCD UI** on U1 (`GPIO 21/22`)
2. **Physical `MOVE` button** on U1 (`GPIO 34`)
3. **Wired UART2 link** between U1 (`RX2=16`, `TX2=17`) and **AI Thinker ESP32-CAM**
4. **Overhead 8×8 color-grid vision** (`camera/camera.ino`) with 4-corner 2D homography and color classification (`.`, `M`, `O`, `?`)
5. **End-to-end live gameplay with `MockActuator`**: real human moves on the physical board, real camera scans, real LCD prompts, and mocked motion waypoints.

---

## 2. Hard Safety & Architecture Guardrails
- **Zero physical motor or servo actuation:**
  - `CalibrationConfig::valid` **MUST** remain `false` as the production default.
  - On boot, reset, and Serial reconnect: `X_EN=HIGH` (GPIO 13), `Y_EN=HIGH` (GPIO 25), `X_STEP/DIR` (27/26) `LOW`, `Y_STEP/DIR` (33/32) `LOW`, `MS1/MS2/MS3` (14/4/19) `LOW`, `RELAY` (18) `LOW`.
  - Do **not** attach servo PWM on `GPIO 23` in Phase 2.
  - Gameplay continues using `MockActuator` to log planned waypoints.
- **Bench electrical safety:**
  - Disconnect external 12 V power before connecting USB to flash U1 or ESP32-CAM.
  - Keep the electromagnet physically unplugged during any relay bench test.
- **Keep `controller/src/` portable:**
  - Do **not** include `<Arduino.h>`, `Wire.h`, or ESP32-only headers inside the pure C++17 modules (`chess/`, `fsm/`, `motion/`, `shared/protocol.h`).
  - The existing desktop `gcc`/`g++` host test suite (477/477 assertions) must continue to compile and pass with zero regressions.
  - Place ESP32 hardware adapters (LCD, debounced button, UART2 transport, Serial bench diagnostics) in dedicated Arduino-side files or `controller/controller.ino`.
- **Single source of truth for protocol:**
  - `controller/src/shared/protocol.h` is the canonical protocol header. Mirror it into `camera/src/shared/protocol.h` and update both copies in the same commit whenever protocol changes are made.

---

## 3. Subsystem Requirements

### 3.1 I2C LCD (`GPIO 21` SDA, `GPIO 22` SCL)
- Include an I2C address auto-detect helper (`0x27` / `0x3F`) at startup.
- Enforce `Wire.setTimeOut(...)` so a loose breadboard jumper cannot hang `loop()`.
- Non-blocking, diff-based LCD updates (only write when displayed text changes) showing:
  - Current FSM state & prompts (`BOOT_SAFE`, `HUMAN_TURN`, `OBSERVE`, `THINK`, `CORRECT`, `GAME_OVER`, `FAULT`)
  - Human clock (`MM:SS`)
  - Last validated human move and chosen robot reply (e.g., `H:e2e4 R:e7e5`)
  - Clear error messages on invalid/ambiguous/occluded (`?`) scans or UART timeouts.

### 3.2 `MOVE` Button (`GPIO 34`)
- `GPIO 34` is input-only on ESP32 with **no internal pull-up**. Configure as `INPUT` (never `INPUT_PULLUP`), expecting an external 10 kΩ pull-up to 3.3 V (active-LOW when pressed).
- Implement clean, non-blocking software debouncing (e.g., 30–50 ms stable window) with edge-triggered press events so holding the button does not re-trigger `SCAN`.

### 3.3 Relay Bench Diagnostic (`GPIO 18`)
- Must stay `LOW` at boot, reset, and throughout normal Phase 2 gameplay.
- Provide an explicit, opt-in USB Serial diagnostic command (e.g., `relay_test`) to verify relay switching polarity and reset safety on the bench **only with the electromagnet unplugged**.

### 3.4 UART2 Link (U1 `RX2=16`, `TX2=17` ↔ ESP32-CAM)
- 115200 baud, 8N1, newline-terminated ASCII frames (`HELLO`, `READY`, `SCAN,<id>`, `BOARD,<id>,<64-chars>,<confidence>`, `ERR,<id>,<code>`).
- Non-blocking line reader with fixed 128-byte buffer (no `String` heap fragmentation).
- Gracefully discard ESP32-CAM boot ROM chatter before `READY` is received.
- Enforce scan timeout and sequence-ID matching via `protocol.h`.

### 3.5 Overhead Vision (`camera/camera.ino` — AI Thinker ESP32-CAM)
- Target **AI Thinker ESP32-CAM** (OV2640) on **ESP32 Arduino Core 3.x**.
- Capture frames (e.g., QVGA `320×240` RGB565) using `esp_camera_fb_get()` and **always** release with `esp_camera_fb_return()` on every exit path (zero frame-buffer leaks).
- Implement a lightweight 3×3 **2D homography** transform from 4 calibrated board corner pixels to the 8×8 grid (`a1=0 .. h8=63`).
- Sample an inner patch of each square (avoiding square borders/glare) and classify into `.` (Empty), `M` (Magenta), `O` (Orange), or `?` (Unknown/Occluded), computing an overall confidence (`0..100`).
- Include a lightweight **bench calibration workflow** over Serial (e.g., dumping corner/square RGB/HSV stats and setting the 4 corners + color thresholds) so the team can tune values under the real 12 V board lighting.

---

## 4. Phase 2 Acceptance Checkpoint
Phase 2 is complete when all of the following pass:
1. **Host regression check:** Desktop `gcc`/`g++` host test suite still passes **477/477** assertions with zero warnings in project code.
2. **Arduino IDE Verify (✓):** Both `controller/controller.ino` (`ESP32 Dev Module`) and `camera/camera.ino` (`AI Thinker ESP32-CAM`) compile cleanly on ESP32 Arduino Core 3.x.
3. **Isolated bench checks:** I2C LCD auto-detects and renders without hanging; `MOVE` button debounces cleanly; relay stays `LOW` on boot/reset; UART2 `HELLO`/`READY` and `SCAN`/`BOARD` round-trip reliably.
4. **Live mocked-motion gameplay:** Moving real pieces by hand on the board and pressing the physical `MOVE` button triggers `SCAN` over UART2, receives the 64-char `BOARD` payload from ESP32-CAM, validates the legal move on U1, displays the chosen AI reply on the real I2C LCD, and logs planned waypoints via `MockActuator` with zero physical motor/servo actuation.