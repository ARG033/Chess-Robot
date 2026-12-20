# Cartesian Chess Robot (Rev D)

Offline physical Cartesian chess opponent on two ESP32 boards using **Arduino IDE 2.x (Arduino C++)**.

> **Safety default:** Calibration defaults to `valid = false`. Motors, servo, and electromagnet remain locked out until manually calibrated and confirmed. Zero motion occurs in `setup()`, on reboot/watchdog reset, or on Serial reconnect. No endstops, encoders, Wi-Fi/Bluetooth, or runtime PC are used.

## Target Environment

* **Host C++17 compiler (verified):** `g++ 16.2.0` (`BrechtSanders.WinLibs.POSIX.UCRT` `16.2.0-14.0.0-r3`)
  * Installed path (if terminal has not been restarted for `PATH`):
    `C:\Users\Amr\AppData\Local\Microsoft\WinGet\Packages\BrechtSanders.WinLibs.POSIX.UCRT_Microsoft.Winget.Source_8wekyb3d8bbwe\mingw64\bin\g++.exe`
* **Controller sketch:** [controller/controller.ino](controller/controller.ino)
  * Board profile: `ESP32 Dev Module` (classic 30-pin ESP32, budget for no PSRAM)
  * Arduino core: **ESP32 Arduino Core 3.x**
* **Camera sketch:** [camera/camera.ino](camera/camera.ino)
  * Board profile: `AI Thinker ESP32-CAM` (OV2640)
  * Arduino core: **ESP32 Arduino Core 3.x**

## Repository Layout

All host-testable core modules live inside `controller/src/` so Arduino IDE 2.x auto-compiles them cleanly without a Phase 2 refactor. In Phase 2, `protocol.h` will be mirrored into `camera/src/shared/`.

```text
controller/
├── controller.ino
└── src/
    ├── shared/          # pins_rev_d.h, protocol.h
    ├── motion/          # calibration.h, actuator.h, mock_actuator.h, waypoint_planner.{h,cpp}
    ├── chess/           # third_party/{thc,mcu-max}, chess_rules_wrapper.{h,cpp}, chess_ai_wrapper.{h,cpp}
    └── fsm/             # game_fsm.{h,cpp} (non-blocking FSM + 3-slot model)
camera/
└── camera.ino
tests/
└── test_milestone1.cpp
```

## Vendored MIT Libraries

Stored locally (unmodified) under `controller/src/chess/third_party/` so firmware and host tests build from identical pinned sources:

1. **`billforsternz/thc-chess-library`** (MIT, commit `aa217cb9b4d759cd7c07e11c98526b0187b0a64b`) — **Vendored** at `controller/src/chess/third_party/thc/` (`thc.h`, `thc.cpp`, `LICENSE`). Owns chess rules, legal move generation, `thc::ChessRules` board state, FEN export, and game-over detection.
2. **`Gissio/mcu-max`** (MIT, `mcu-max 2.0.0`, commit `a6da8c2e3f26007477088e2a4560825780914983`) — **Vendored** at `controller/src/chess/third_party/mcu-max/` (`mcu-max.h`, `mcu-max.c`, `LICENSE`). Stateless AI move search engine called via FEN handoff during `THINK`.

### `mcu-max` RAM / Hash-Table Footprint

* **Current unmodified default (`MCUMAX_HASHING_ENABLED` not defined):**
  * Measured on x86_64 host (`size mcu-max.o`): `text = 5,636 B`, `data = 0 B`, `bss = 224 B`
  * Hash table: **0 bytes** (disabled)
  * Global `mcumax` state struct: **224 bytes** `.bss` on 64-bit host (~176–200 B on 32-bit ESP32 due to 4-byte pointers)
  * Recursion stack: `~(depth_max + 2) * 144 bytes` on 32-bit MCUs (`HARD` `depth_max = 8` → **~1.44 KB** stack; fits comfortably inside the default 8 KB ESP32 Arduino loop stack)
* **Optional compile-time hashing (`-DMCUMAX_HASHING_ENABLED -DMCUMAX_HASH_TABLE_SIZE=1024`):**
  * `mcumax_scramble_table`: **1,035 bytes**
  * `mcumax_hash_table`: `1,024 * 12 bytes` = **12,288 bytes (12 KB)**
  * Extra hash state in `mcumax`: **8 bytes** (`hash_key`, `hash_lock`)
  * Stack per ply increases from ~144 B to ~176 B (`HARD` → **~1.76 KB** stack)
  * Total extra static RAM: **~13,331 bytes (~13.0 KB)**

## Host Test Command (Phase 1 — Full Milestone 1 Suite)

```bash
gcc -std=c11 -Wall -Wextra -c controller/src/chess/third_party/mcu-max/mcu-max.c -o mcu-max.o && \
g++ -std=c++17 -Wall -Wextra -Icontroller/src \
  controller/src/chess/third_party/thc/thc.cpp \
  mcu-max.o \
  controller/src/chess/chess_rules_wrapper.cpp \
  controller/src/chess/chess_ai_wrapper.cpp \
  controller/src/motion/waypoint_planner.cpp \
  controller/src/fsm/game_fsm.cpp \
  tests/test_milestone1.cpp -o test_milestone1 && ./test_milestone1
```

On Windows PowerShell 5.1:
```powershell
gcc -std=c11 -Wall -Wextra -c controller/src/chess/third_party/mcu-max/mcu-max.c -o mcu-max.o
if ($LASTEXITCODE -eq 0) {
  g++ -std=c++17 -Wall -Wextra -Icontroller/src controller/src/chess/third_party/thc/thc.cpp mcu-max.o controller/src/chess/chess_rules_wrapper.cpp controller/src/chess/chess_ai_wrapper.cpp controller/src/motion/waypoint_planner.cpp controller/src/fsm/game_fsm.cpp tests/test_milestone1.cpp -o test_milestone1.exe
  if ($LASTEXITCODE -eq 0) { .\test_milestone1.exe }
}
```

## Phase 1 Verification Summary

* **Host-tested (`g++ 16.2.0` C++17 + `gcc 16.2.0` C11):**
  * Check 1 — Safety lockout (`CalibrationConfig::valid = false` blocks planning and all actuator calls with zero output)
  * Check 2 — Perft accuracy via vendored `thc` (`d1 = 20`, `d2 = 400`, `d3 = 8,902`)
  * Check 3 — Bounded 128-byte UART2 protocol rejection (stale `<id>`, truncated/oversized lines, `?` cells)
  * Check 4 — Stateless `mcu-max` AI presets (`DETERMINISTIC_TEST`, `EASY`, `MEDIUM`, `HARD`), watchdog/time-cap fallback, and pawn-promotion mapping (`e7e8q`)
  * Check 5 — Full dry-run vertical slice (`MOVE` → pause clock → `SCAN` → `e2e4` → `e7e5` → `pending` → `MockActuator` waypoints → `PARK` → verified `BOARD` → commit, clear `pending`, resume clock) plus FSM edge-case tests
* **Not yet compiled in Arduino IDE:** `controller/controller.ino` and `camera/camera.ino`
* **Not physically verified:** All hardware / Rev D electrical behavior (Phase 2+)

## Active Documentation

* `AGENTS.md` — Safety, scope, and coding rules
* `docs/phase1_offline_slice.md` — Phase 1 acceptance criteria
* `docs/phase1_plan.md` — Step-by-step Phase 1 plan
* `docs/START_HERE_Chess_Robot_Rev_D.md` — Full Rev D electrical & mechanical contract
