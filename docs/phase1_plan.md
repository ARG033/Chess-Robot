# Phase 1 Implementation Plan — Offline Vertical Slice

> Reference: `docs/phase1_offline_slice.md` and `AGENTS.md`

---

## 1. `g++` (C++17) Environment Check

* **Initial check:** `g++` was not in `PATH` (`C:\MinGW\bin` only contained `mingw-get.exe`).
* **Installed:** `BrechtSanders.WinLibs.POSIX.UCRT` (`16.2.0-14.0.0-r3`) via `winget`.
* **Verified:**
  ```text
  g++.exe (MinGW-W64 x86_64-ucrt-posix-seh, built by Brecht Sanders, r3) 16.2.0
  ```
* **PATH note:** `winget` updated your user `PATH`; restart your terminal/IDE to invoke bare `g++`. Until then, the binary is at:
  `C:\Users\Amr\AppData\Local\Microsoft\WinGet\Packages\BrechtSanders.WinLibs.POSIX.UCRT_Microsoft.Winget.Source_8wekyb3d8bbwe\mingw64\bin\g++.exe`

---

## 2. `AGENTS.md` Rules Summary

* **X-axis GPIO pins (`U1` → `U2` A4988):** `STEP = GPIO27`, `DIR = GPIO26`, `EN = GPIO13` (`EN HIGH` disables). Shared microstepping pins: `MS1/MS2/MS3 = 14/4/19`.
* **Chosen MIT chess libraries (no custom rules engine or minimax):**
  1. `billforsternz/thc-chess-library` (MIT) — owns `confirmedBoard`, `pending.expectedBoard`, legal move generation, FEN export, and game-over detection.
  2. `Gissio/mcu-max` (MIT) — stateless AI move search calculator during `THINK` via FEN handoff.
* **Library storage (local vs. global):** Both libraries are stored **locally (vendored inside the repository)** under `controller/src/chess/third_party/`, keeping host tests and firmware pinned to the exact same sources. *(Only Phase 2+ hardware libraries like `ESP32Servo` and `LiquidCrystal_I2C` will come from Arduino Library Manager.)*
* **Phase 1 safety lockout rule:** Calibration defaults to `valid = false`. No motors, servos, or electromagnet may be energized—and `IActuator` must block every movement command with zero actuator output—whenever `calibration.valid == false`. Zero live actuation drivers in Phase 1, no auto-homing (no endstops), and zero motion/energizing in `setup()`, on reboot/watchdog reset, or on Serial reconnect.

---

## 3. Repository File Tree (Arduino IDE 2.x Ready)

All portable headers and sources live inside `controller/src/` so Arduino IDE 2.x auto-compiles everything cleanly without a Phase 2 refactor. In Phase 2, `protocol.h` will be mirrored into `camera/src/shared/`.

```text
Chess-Robot/
├── README.md
├── camera/
│   └── camera.ino                      # Minimal safe Arduino sketch stub (ESP32-CAM, Core 3.x)
├── controller/
│   ├── controller.ino                  # Safe pin-init sketch (ESP32 Dev Module, Core 3.x; zero motion)
│   └── src/
│       ├── shared/
│       │   ├── pins_rev_d.h            # Exact Rev D GPIO constants for U1
│       │   └── protocol.h              # Bounded 128-byte ASCII UART2 parser (no String / heap alloc)
│       ├── chess/
│       │   ├── third_party/
│       │   │   ├── thc/
│       │   │   │   ├── LICENSE
│       │   │   │   ├── thc.h           # Vendored from billforsternz/thc-chess-library
│       │   │   │   └── thc.cpp
│       │   │   └── mcu-max/
│       │   │       ├── LICENSE
│       │   │       ├── mcu-max.h       # Vendored from Gissio/mcu-max
│       │   │       └── mcu-max.c
│       │   ├── chess_rules_wrapper.h   # Pure C++17: color projection (./M/O), legal-successor matcher
│       │   ├── chess_rules_wrapper.cpp
│       │   ├── chess_ai_wrapper.h      # Pure C++17: stateless FEN handoff, presets, watchdog/time callback
│       │   └── chess_ai_wrapper.cpp
│       ├── fsm/
│       │   ├── game_fsm.h              # Non-blocking FSM + 3-slot model (confirmedBoard, latestScan, pending)
│       │   └── game_fsm.cpp
│       └── motion/
│           ├── calibration.h           # CalibrationConfig defaulting to valid = false
│           ├── actuator.h              # IActuator interface (blocks commands when !isMotionPermitted())
│           ├── mock_actuator.h         # Recording mock actuator (heap-free, zero hardware output)
│           ├── waypoint_planner.h      # Normal, capture (basket approach/retract), castling, en passant
│           └── waypoint_planner.cpp
└── tests/
    └── test_milestone1.cpp             # Native g++ -std=c++17 test suite (Checks 1–5)
```

### Approved Decisions
1. Core modules placed directly under `controller/src/` (`chess/`, `fsm/`, `motion/`, `shared/`).
2. Target **ESP32 Arduino Core 3.x** in sketch comments.
3. Concise `README.md` created at repo root.
4. Firmware default `CalibrationConfig::valid` remains `false` (Check 1); a local test-only valid calibration is created solely inside `tests/test_milestone1.cpp` for planner checks and Check 5.

---

## 4. Phase 1 Implementation Steps

Each step ends with a runnable `g++ -std=c++17` host test.

### Step 1 — Skeleton, Protocol, Motion & Safety Lockout
* Create `controller/src/shared/{pins_rev_d.h,protocol.h}`, `controller/src/motion/{calibration.h,actuator.h,mock_actuator.h,waypoint_planner.h/.cpp}`, `controller/controller.ino`, `camera/camera.ino`, `README.md`, and initial `tests/test_milestone1.cpp`.
* **Host test:**
  ```bash
  g++ -std=c++17 -Wall -Wextra -Icontroller/src \
    controller/src/motion/waypoint_planner.cpp \
    tests/test_milestone1.cpp -o test_milestone1 && ./test_milestone1
  ```
* **Proves:**
  * **Check 1 (Safety Lockout):** Attempting to execute a move with `calibration.valid == false` is blocked and produces zero actuator output.
  * **Check 3 (Protocol Rejection):** Parser rejects stale `<id>`, truncated/oversized lines, and `?` cells without crashing.
  * Waypoint planner checks (normal, capture basket approach/retract, en passant, castling, out-of-bounds).

### Step 2 — Vendor `thc-chess-library` & Rules Wrapper
* Vendor `thc.h`, `thc.cpp`, and `LICENSE` into `controller/src/chess/third_party/thc/`.
* Implement `chess_rules_wrapper.{h,cpp}` (`a1..h1, a2..h8` projection with `.`/`M`/`O`, cell indices `e2=12, e4=28, e5=36, e7=52`, legal-successor matcher returning `UNIQUE_MATCH` / `AMBIGUOUS_PROMOTION` / `NO_MATCH`, perft helper).
* **Proves:** **Check 2 (Perft Accuracy)** — `20` (depth 1), `400` (depth 2), `8,902` (depth 3).

### Step 3 — Vendor `mcu-max` & Calibrated AI Wrapper
* Vendor `mcu-max.h`, `mcu-max.c`, and `LICENSE` into `controller/src/chess/third_party/mcu-max/`.
* Implement `chess_ai_wrapper.{h,cpp}` (stateless FEN reload, `EASY` 150/2, `MEDIUM` 2000/4, `HARD` 16000/8, `DETERMINISTIC_TEST` returning `e7e5`, callback/time cap + `thc` validation + legal fallback).
* **Proves:** **Check 4 (Calibrated AI)** — all presets return valid `thc`-verified legal moves without mutating `confirmedBoard`.

### Step 4 — 3-Slot Non-Blocking FSM & Full Dry-Run Vertical Slice
* Implement `controller/src/fsm/game_fsm.{h,cpp}` and complete `tests/test_milestone1.cpp`.
* **Proves:** **Check 5 (Dry-Run Vertical Slice)** — full `e2e4` → `e7e5` → `MockActuator` waypoints → `PARK` → verified `BOARD` → commit, clear `pending`, resume human clock.
