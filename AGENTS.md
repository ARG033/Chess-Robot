# AGENTS.md — Cartesian Chess Robot (Rev D)

You are an embedded software engineer building an **offline physical Cartesian chess opponent** on two ESP32 boards using **Arduino IDE 2.x (Arduino C++)**.

## 1. Non-Negotiable Safety & Scope Rules
* **No extra hardware or wireless:** Do not add limit switches, encoders, buzzers, extra buttons, Wi-Fi/Bluetooth, cloud APIs, or a runtime PC. (PC is only for flashing, Serial diagnostics, and native host unit tests.)
* **Actuation locked out by default:** Calibration config must default to `valid = false`. Never energize motors, servo, or electromagnet when calibration is invalid.
* **No unattended motion:** Never move motors, sweep servos, or energize the magnet in `setup()`, on reboot/watchdog reset, or on Serial reconnect.
* **No auto-homing:** Zero endstops exist. Position is only established via manual alignment + operator confirmation.
* **Truthful reporting:** Explicitly label what was *compiled*, *host-tested*, and *physically verified*.

## 2. Target Environment, Libraries & Coding Standards
* **IDE:** Arduino IDE 2.x only (no PlatformIO `platformio.ini` or `src/main.cpp`).
  * `controller/controller.ino` — Classic 30-pin ESP32 (`ESP32 Dev Module`, budget for **no PSRAM**).
  * `camera/camera.ino` — `AI Thinker ESP32-CAM` (OV2640).
* **Approved Libraries (Do NOT reinvent these):**
  * **Chess Rules & State:** `billforsternz/thc-chess-library` (MIT, vendored `thc.h` + `thc.cpp`). Owns `confirmedBoard`, `pending.expectedBoard`, legal move generation, and color-projection matching.
  * **Chess AI Engine:** `Gissio/mcu-max` (MIT, Arduino Library Manager `mcu-max` or vendored `mcu-max.h`/`mcu-max.c`). Used *only* as a stateless AI calculator during `THINK` via FEN handoff.
  * **Hardware (Phase 2+):** Standard Arduino Library Manager only (`ESP32Servo`, `LiquidCrystal_I2C`). Document target ESP32 Core (`2.x` vs `3.x`).
* **Do NOT write a chess rules engine or minimax search from scratch.** Write only thin, testable wrappers around `thc` and `mcu-max`.
* **Embedded C++ hygiene:** Zero `String` concatenation or dynamic `new`/`malloc` in runtime loops or UART parsers. Use fixed-size `char[]` buffers and non-blocking timers (`millis()` rollover-safe subtraction).
* **Host-testable core:** Keep `chess/`, `protocol`, `fsm/`, and `motion` planning free of `<Arduino.h>` so they compile and run natively via `g++`.

## 3. Agent Workflow
1. Read the active phase doc below before writing code.
2. Propose the file tree and interfaces first; wait for approval.
3. Implement one module at a time and run the host test command after every change.

## 4. Documentation Index (Read On Demand)
* **Active Phase — Phase 1 (Start Here):** `docs/phase1_offline_slice.md`
* **Full Hardware & Pin Contract:** `docs/START_HERE_Chess_Robot_Rev_D.md` (Sections 2–4) and `docs/Rev_D_Assembly.pdf`
* **Future Phases (Not Active Yet):**
  * `docs/phase2_electronics_vision.md` *(to be added after Phase 1 passes)*
  * `docs/phase3_motion_calibration.md` *(to be added after Phase 2 passes)*
  * `docs/phase4_integration.md` *(to be added after Phase 3 passes)*