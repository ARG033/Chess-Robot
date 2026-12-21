# Cartesian Chess Robot (Rev D)

Offline physical Cartesian chess opponent on two ESP32 boards using **Arduino IDE 2.x (Arduino C++)**.

> **Safety default:** Calibration defaults to `valid = false`. Motors, servo, and electromagnet remain locked out until manually calibrated and confirmed. Zero motion occurs in `setup()`, on reboot/watchdog reset, or on Serial reconnect. No endstops, encoders, Wi-Fi/Bluetooth, or runtime PC are used.

## Target Environment

* **Host C/C++17 compiler (verified):** `gcc`/`g++ 16.2.0` (`BrechtSanders.WinLibs.POSIX.UCRT` `16.2.0-14.0.0-r3`)
  * Ensure `gcc` and `g++` with C++17 support are available on `PATH`.
* **Controller sketch:** [controller/controller.ino](controller/controller.ino)
  * Board profile: `ESP32 Dev Module` (classic 30-pin ESP32, no PSRAM assumed)
  * Arduino core: **ESP32 Arduino Core 3.x** (`esp32` by Espressif Systems)
  * `GPIO 23` (servo) remains **unattached** during Phase 2.
* **Camera sketch:** [camera/camera.ino](camera/camera.ino)
  * Board profile: `AI Thinker ESP32-CAM` (OV2640)
  * Arduino core: **ESP32 Arduino Core 3.x**
  * **Tools → PSRAM:** **`Enabled`** *(required for QVGA `320×240` `RGB565` capture)*

## Arduino Library Manager Dependencies (Phase 2)

* **Install from Arduino Library Manager (1 external library):**
  * **`LiquidCrystal I2C`** by **Frank de Brabander** (v`1.1.2`, `#include <LiquidCrystal_I2C.h>`) — PCF8574 I2C LCD backpack driver (`16×2` default; `20×4` supported in `LcdFormatter`).
    * *Important:* Do **not** install `NewLiquidCrystal` (incompatible constructor signature).
    * *Core 3.x note:* The compiler warning `library LiquidCrystal_I2C claims to run on avr architecture(s)...` is harmless and expected on ESP32 Arduino Core 3.x.
* **Bundled with ESP32 Arduino Core 3.x (no separate install):**
  * `Wire.h` (uses ESP32 `Wire.setTimeOut(ms)` in milliseconds)
  * `HardwareSerial` / `Serial2` (`RX2=16`, `TX2=17`)
  * `esp_camera.h`, `img_converters.h`, `Preferences.h`, `esp_log.h`
* **Deferred to Phase 3 (not used in Phase 2):**
  * `ESP32Servo`

## Repository Layout

All portable host-testable modules live under `controller/src/` and `camera/src/` with zero `<Arduino.h>`, `<Wire.h>`, or ESP32-only includes. `controller/src/shared/protocol.h` is mirrored byte-for-byte into `camera/src/shared/protocol.h`.

```text
Chess-Robot/
├── AGENTS.md                                  # Safety, scope, and coding rules
├── README.md                                  # Build, CLI, calibration, and test guide
├── controller/
│   ├── controller.ino                         # Safe boot, diagnostics, live mocked-motion harness (Phase 2)
│   ├── hw_lcd.{h,cpp}                         # I2C auto-detect (0x27/0x3F), Wire.setTimeOut(50), diff render
│   ├── hw_uart_cam.{h,cpp}                    # Serial2 (RX2=16, TX2=17) fixed 128B parser + boot-chatter discard
│   ├── bench_cli.{h,cpp}                      # Non-blocking USB Serial bench & mock-game CLI
│   └── src/                                   # 100% pure C++17 (host-testable, zero <Arduino.h>)
│       ├── shared/
│       │   ├── pins_rev_d.h                   # Exact Rev D GPIO contract for U1
│       │   └── protocol.h                     # Canonical UART2 ASCII protocol v1
│       ├── motion/
│       │   ├── calibration.h                  # CalibrationConfig (defaults to valid = false)
│       │   ├── actuator.h                     # IActuator interface (lockout-gated)
│       │   ├── mock_actuator.h                # Recording mock actuator (zero hardware output)
│       │   └── waypoint_planner.{h,cpp}       # Normal, capture, castling, en passant planning
│       ├── chess/
│       │   ├── third_party/
│       │   │   ├── thc/                       # Vendored thc-chess-library (thc.h, thc.cpp, LICENSE)
│       │   │   └── mcu-max/                   # Vendored mcu-max 2.0.0 (mcu-max.h, mcu-max.c, LICENSE)
│       │   ├── chess_rules_wrapper.{h,cpp}    # Color projection (./M/O) & legal-successor matcher
│       │   └── chess_ai_wrapper.{h,cpp}       # Stateless FEN handoff, presets, watchdog/time cap
│       ├── fsm/
│       │   └── game_fsm.{h,cpp}               # Non-blocking 3-slot FSM
│       └── ui/
│           ├── button_debouncer.h             # Rollover-safe active-LOW debouncer (GPIO 34)
│           └── lcd_formatter.{h,cpp}          # 16x2 & 20x4 formatter, UiStateTracker & line-diff tracking
├── camera/
│   ├── camera.ino                             # Quiet protocol v1 responder + opt-in CAL_* bench CLI
│   ├── cam_capture.{h,cpp}                    # AI Thinker OV2640 QVGA RGB565, RAII FrameBufferGuard, DMA flush
│   ├── cam_config_store.{h,cpp}               # NVS (Preferences) load/save/reset with FNV-1a checksum
│   └── src/                                   # 100% pure C++17 (host-testable, zero <Arduino.h>)
│       ├── shared/
│       │   └── protocol.h                     # Byte-for-byte mirror of controller/src/shared/protocol.h
│       └── vision/
│           ├── vision_config.h                # 4 corners, rotation/mirror, HSV thresholds, consensus config
│           ├── homography.{h,cpp}             # 3x3 2D projective homography (a1=0..h8=63)
│           └── color_classifier.{h,cpp}       # Big-endian RGB565 sampler, ./M/O/?, consensus & grid overlay
├── docs/
│   ├── phase2_electronics_ui_vision.md        # Active Phase 2 specification & acceptance checkpoint
│   ├── phase2_plan.md                         # Approved Phase 2 implementation plan & additions
│   ├── hardware_breadboard_spec.md            # Active Rev D breadboard pinout & microstepping contract
│   ├── START_HERE_Chess_Robot_Rev_D.md        # Full Rev D electrical, mechanical & protocol contract
│   ├── Rev_D_Assembly.pdf                     # Rev D assembly & mechanical reference
│   ├── phase1_offline_slice.md                # Completed Phase 1 specification
│   └── phase1_plan.md                         # Completed Phase 1 implementation plan
└── tests/
    ├── test_milestone1.cpp                    # Phase 1 regression suite (784 assertions)
    └── test_phase2.cpp                        # Phase 2 UI, protocol mirror & warped vision suite (326 assertions)
```

## Vendored MIT Libraries

Stored locally (unmodified) under `controller/src/chess/third_party/` so firmware and host tests build from identical pinned sources:

1. **`billforsternz/thc-chess-library`** (MIT, commit `aa217cb9b4d759cd7c07e11c98526b0187b0a64b`) — `controller/src/chess/third_party/thc/`. Owns chess rules, legal move generation, board state, FEN export, and game-over detection.
2. **`Gissio/mcu-max`** (MIT, `mcu-max 2.0.0`, commit `a6da8c2e3f26007477088e2a4560825780914983`) — `controller/src/chess/third_party/mcu-max/`. Stateless AI move search engine called via FEN handoff during `THINK`.

## Host Test Commands

### Bash / Linux / macOS
```bash
gcc -std=c11 -Wall -Wextra -c controller/src/chess/third_party/mcu-max/mcu-max.c -o mcu-max.o && \
g++ -std=c++17 -Wall -Wextra -Icontroller/src \
  controller/src/chess/third_party/thc/thc.cpp \
  mcu-max.o \
  controller/src/chess/chess_rules_wrapper.cpp \
  controller/src/chess/chess_ai_wrapper.cpp \
  controller/src/motion/waypoint_planner.cpp \
  controller/src/fsm/game_fsm.cpp \
  tests/test_milestone1.cpp -o test_milestone1 && ./test_milestone1 && \
g++ -std=c++17 -Wall -Wextra -Icontroller/src -Icamera/src \
  controller/src/chess/third_party/thc/thc.cpp \
  mcu-max.o \
  controller/src/chess/chess_rules_wrapper.cpp \
  controller/src/chess/chess_ai_wrapper.cpp \
  controller/src/motion/waypoint_planner.cpp \
  controller/src/fsm/game_fsm.cpp \
  controller/src/ui/lcd_formatter.cpp \
  camera/src/vision/homography.cpp \
  camera/src/vision/color_classifier.cpp \
  tests/test_phase2.cpp -o test_phase2 && ./test_phase2
```

### Windows PowerShell 5.1
```powershell
gcc -std=c11 -Wall -Wextra -c controller/src/chess/third_party/mcu-max/mcu-max.c -o mcu-max.o
if ($LASTEXITCODE -eq 0) {
  g++ -std=c++17 -Wall -Wextra -Icontroller/src controller/src/chess/third_party/thc/thc.cpp mcu-max.o controller/src/chess/chess_rules_wrapper.cpp controller/src/chess/chess_ai_wrapper.cpp controller/src/motion/waypoint_planner.cpp controller/src/fsm/game_fsm.cpp tests/test_milestone1.cpp -o test_milestone1.exe
  if ($LASTEXITCODE -eq 0) { .\test_milestone1.exe }
}
if ($LASTEXITCODE -eq 0) {
  g++ -std=c++17 -Wall -Wextra -Icontroller/src -Icamera/src controller/src/chess/third_party/thc/thc.cpp mcu-max.o controller/src/chess/chess_rules_wrapper.cpp controller/src/chess/chess_ai_wrapper.cpp controller/src/motion/waypoint_planner.cpp controller/src/fsm/game_fsm.cpp controller/src/ui/lcd_formatter.cpp camera/src/vision/homography.cpp camera/src/vision/color_classifier.cpp tests/test_phase2.cpp -o test_phase2.exe
  if ($LASTEXITCODE -eq 0) { .\test_phase2.exe }
}
```

## Controller Bench & Mocked-Motion CLI (`115200` baud, Newline)

| Command | Mode | Description |
| :--- | :--- | :--- |
| `help` | Any | List all bench and mocked-motion commands |
| `status` | Any | Print lockout, pin levels, LCD, button, UART2, heap, and FSM state |
| `i2c_scan` | Any | Scan `GPIO 21/22` I2C bus and re-probe LCD (`0x27` / `0x3F`) |
| `btn_status` | Any | Read `MOVE` button (`GPIO 34`) raw/debounced state & press count |
| `lcd_test` | Any | Show 4 s LCD self-test pattern |
| `cam_ping` | Any | Send `HELLO,1` over UART2 (`TX2=17`, `RX2=16`) |
| `cam_scan [id]` | Bench only | Send `SCAN,<id>` over UART2 (5 s timeout) |
| `relay_test` | Bench only | Opt-in `500 ms` `GPIO 18` `HIGH` pulse (**unplug electromagnet first!**) |
| `stop` | Any | Force `RELAY=LOW`, stop mock game, and restore `calibration.valid=false` |
| `mock_start` | Any | Start live mocked-motion play (`MockActuator` ONLY; zero motor/servo/relay output) |
| `mock_done` | Mock game | Confirm you moved the robot's piece by hand → `PARK` → `VERIFY_REPLY` scan |
| `mock_stop` | Mock game | Stop mock game and lock out calibration (`valid=false`) |
| `confirm` | Mock game | Confirm manual setup / retry `VERIFY_SETUP` scan |
| `promo <q\|r\|b\|n>` | Mock game | Resolve ambiguous human pawn promotion in `MANUAL_ASSIST` |
| `retry` | Mock game | Retry `VERIFY_REPLY` or confirm robot promotion swap |
| `reconcile <commit\|clear>` | Mock game | Resolve pending move in `MANUAL_ASSIST` / `FAULT` |

## ESP32-CAM Calibration Workflow (`115200` baud, Newline)

Connect directly to the ESP32-CAM (disconnect external 12 V power before flashing via USB-serial programmer):

1. `CAL_STATUS` — verify `cam_init=true`, `psram=true`, corners, orientation, and thresholds.
2. `CAL_SNAP` — captures a fresh `QVGA RGB565` frame with the 4-corner/8×8 overlay drawn (`a1`=Green, `h1`=Red, `h8`=Blue, `a8`=White) and outputs Base64 JPEG between `---BEGIN_JPG---` and `---END_JPG---`.
3. `CAL_CORNERS,x0,y0,x1,y1,x2,y2,x3,y3` — set outer `a1,h1,h8,a8` pixel corners.
4. `CAL_ORIENT,rot,mx,my` — set `rot` (`0|90|180|270`) and mirror flags (`0|1`).
5. `CAL_AWB,1` — lock AWB/AEC/AGC once steady 12 V LED lighting settles.
6. `CAL_STATS` or `CAL_STATS,e2` — dump per-square `.`/`M`/`O`/`?`, confidence, RGB/HSV means, and sample counts.
7. `CAL_THRESH,M|O,hmin,hmax,smin,vmin,vmax` — tune Magenta/Orange HSV bands.
8. `CAL_PATCH,margin_pct,grid_n,frames,agree` — adjust inner-patch margin (`5..40`), grid (`3..11`), and consensus (`1..5`).
9. `CAL_SAVE` — persist calibration to NVS (`CAL_LOAD` / `CAL_RESET` also supported).

### Decoding `CAL_SNAP` Base64 JPEG on a Laptop
Save the Serial Monitor output (containing `---BEGIN_JPG---` … `---END_JPG---`) as `snap.txt`, then decode:

* **Windows PowerShell:**
  ```powershell
  $txt = Get-Content snap.txt -Raw
  $b64 = ($txt -split '---BEGIN_JPG---')[1] -split '---END_JPG---' | Select-Object -First 1
  [IO.File]::WriteAllBytes("cal_snap.jpg", [Convert]::FromBase64String(($b64 -replace '\s','')))
  ```
* **Python 3:**
  ```bash
  python3 -c 'import base64,re; s=open("snap.txt").read(); b=re.search(r"---BEGIN_JPG---(.*?)---END_JPG---",s,re.S).group(1); open("cal_snap.jpg","wb").write(base64.b64decode(re.sub(r"\s+","",b)))'
  ```

## Verification Summary

* **Host-tested (`g++ 16.2.0` C++17 + `gcc 16.2.0` C11, 0 warnings in project files):**
  * `test_milestone1` — **`784 / 784`** passed (safety lockout, perft `20/400/8,902`, protocol rejection, `mcu-max` AI presets, full dry-run slice, FSM & draw edge cases)
  * `test_phase2` — **`326 / 326`** passed (`ButtonDebouncer`, `MM:SS` clock, `16×2`/`20×4` `LcdFormatter` diffs, `UiStateTracker` + `GameFsm`, byte-for-byte protocol mirror & boot-chatter discard, 3×3 perspective homography & orientations, big-endian `RGB565`/HSV, synthetic warped opening + `e2e4` + `thc` + `e7e5` + `180°`, glare rejection, occlusion/ambiguity `?`, multi-frame consensus, overlay drawer)
* **Not yet compiled in Arduino IDE:** `controller/controller.ino` and `camera/camera.ino` *(no `arduino-cli` installed in this environment)*
* **Not physically verified:** All breadboard electronics, I2C LCD, `MOVE` button, `relay_test`, UART2 link, OV2640 live capture, and mocked-motion bench run

## Active Documentation

### Rules & Active Phase (Phase 2)
* [AGENTS.md](AGENTS.md) — Safety, scope, and embedded C++ coding rules
* [docs/phase2_electronics_ui_vision.md](docs/phase2_electronics_ui_vision.md) — Phase 2 requirements & acceptance checkpoint
* [docs/phase2_plan.md](docs/phase2_plan.md) — Approved Phase 2 file tree, dependencies & 4-step plan

### Hardware Contract & Reference
* [docs/hardware_breadboard_spec.md](docs/hardware_breadboard_spec.md) — Active Rev D breadboard GPIO pinout & software-controlled microstepping contract
* [docs/START_HERE_Chess_Robot_Rev_D.md](docs/START_HERE_Chess_Robot_Rev_D.md) — Full Rev D electrical, mechanical & protocol contract
* [docs/Rev_D_Assembly.pdf](docs/Rev_D_Assembly.pdf) — Rev D mechanical/assembly drawing

### Completed Baseline (Phase 1)
* [docs/phase1_offline_slice.md](docs/phase1_offline_slice.md) — Phase 1 acceptance criteria
* [docs/phase1_plan.md](docs/phase1_plan.md) — Phase 1 implementation plan
