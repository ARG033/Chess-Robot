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
    ├── chess/           # third_party/thc, chess_rules_wrapper.{h,cpp}; (Step 3) mcu-max & AI wrapper
    └── fsm/             # (Step 4) game_fsm.{h,cpp}
camera/
└── camera.ino
tests/
└── test_milestone1.cpp
```

## Vendored MIT Libraries

Stored locally (unmodified) under `controller/src/chess/third_party/` so firmware and host tests build from identical pinned sources:

1. **`billforsternz/thc-chess-library`** (MIT, commit `aa217cb9b4d759cd7c07e11c98526b0187b0a64b`) — **Vendored** at `controller/src/chess/third_party/thc/` (`thc.h`, `thc.cpp`, `LICENSE`). Owns chess rules, legal move generation, `thc::ChessRules` board state, FEN export, and game-over detection.
2. **`Gissio/mcu-max`** (MIT) — Stateless AI move search engine called via FEN handoff during `THINK`. *(Planned in Step 3.)*

## Host Test Commands (`g++ -std=c++17`)

**Current (Step 2 — Checks 1, 2, 3, waypoint planner & rules wrapper):**
```bash
g++ -std=c++17 -Wall -Wextra -Icontroller/src \
  controller/src/chess/third_party/thc/thc.cpp \
  controller/src/chess/chess_rules_wrapper.cpp \
  controller/src/motion/waypoint_planner.cpp \
  tests/test_milestone1.cpp -o test_milestone1 && ./test_milestone1
```

On Windows PowerShell 5.1:
```powershell
g++ -std=c++17 -Wall -Wextra -Icontroller/src controller/src/chess/third_party/thc/thc.cpp controller/src/chess/chess_rules_wrapper.cpp controller/src/motion/waypoint_planner.cpp tests/test_milestone1.cpp -o test_milestone1.exe; if ($LASTEXITCODE -eq 0) { .\test_milestone1.exe }
```

**Target (Full Milestone 1 after Step 4 — Checks 1–5):**
```bash
g++ -std=c++17 -Wall -Wextra -Icontroller/src \
  controller/src/chess/third_party/thc/thc.cpp \
  -x c controller/src/chess/third_party/mcu-max/mcu-max.c -x none \
  controller/src/chess/chess_rules_wrapper.cpp \
  controller/src/chess/chess_ai_wrapper.cpp \
  controller/src/motion/waypoint_planner.cpp \
  controller/src/fsm/game_fsm.cpp \
  tests/test_milestone1.cpp -o test_milestone1 && ./test_milestone1
```

## Active Documentation

* `AGENTS.md` — Safety, scope, and coding rules
* `docs/phase1_offline_slice.md` — Phase 1 acceptance criteria
* `docs/phase1_plan.md` — Step-by-step Phase 1 plan
* `docs/START_HERE_Chess_Robot_Rev_D.md` — Full Rev D electrical & mechanical contract
