# Phase 1: Offline Vertical Slice (No Hardware Movement)

**Goal:** Build and prove the entire software brain (chess rules, color-map matcher, calibrated AI, 3-slot FSM, UART protocol parser, and simulated motion planner) on your laptop before touching physical hardware.

## 1. Deliverables & File Structure
Scaffold an Arduino-IDE-compatible repository with host-testable C++ core modules:

* `shared/pins_rev_d.h` — Exact Rev D GPIO constants for `U1` (`X: 27/26/13`, `Y: 33/32/25`, `MS1-3: 14/4/19`, `RELAY: 18`, `SERVO: 23`, `MOVE: 34`, `I2C: 21/22`, `UART2: 16/17`).
* `shared/protocol.h` — Bounded ASCII UART2 parser (max 128 bytes/line) for `HELLO,1`, `READY,1`, `SCAN,<id>`, `BOARD,<id>,<64_cells>,<conf>`, and `ERR,<id>,<reason>`. Rejects malformed frames and mismatched `<id>`.
* `controller/chess/` — Pure C/C++ (no `<Arduino.h>`):
  * **Vendored MIT Libraries (`third_party/`):**
    * `thc` (`thc.h`, `thc.cpp` from `billforsternz/thc-chess-library`) — Owns all chess rules, legal move generation, copyable board state (`thc::ChessRules`), FEN export, and game-over detection (mate, stalemate, draws).
    * `mcu-max` (`mcu-max.h`, `mcu-max.c` from `Gissio/mcu-max`) — Used strictly as the AI move calculator during `THINK`.
  * **Rules & Color-Projection Wrapper (`chess_rules_wrapper.h/.cpp`):**
    * Wraps `thc::ChessRules` to project any board to 64 chars (`.` empty, `M` magenta, `O` orange) in order `a1..h1, a2..h8`.
    * Matches `latestScan` against every legal successor of `confirmedBoard` (returns: `UNIQUE_MATCH`, `AMBIGUOUS_PROMOTION`, or `NO_MATCH`).
  * **Calibrated AI Wrapper (`chess_ai_wrapper.h/.cpp`):**
    * Feeds `confirmedBoard`'s FEN into `mcumax_set_fen_position(fen)`, runs `mcumax_search_best_move(node_max, depth_max)`, and validates the returned move back through `thc` (with a legal fallback on timeout).
    * Hooks `mcumax_set_callback()` + `mcumax_stop_search()` to enforce a hard time cap and keep the ESP32 watchdog fed.
    * Supports configurable difficulty presets:
      * `EASY`: `node_max = 150`, `depth_max = 2`
      * `MEDIUM`: `node_max = 2000`, `depth_max = 4`
      * `HARD`: `node_max = 16000`, `depth_max = 8` (with optional 1024-entry / 12 KB hash table)
      * `DETERMINISTIC_TEST`: fixed legal reply (e.g., `e7e5`) for repeatable Milestone 1 unit tests.
* `controller/fsm/` — Non-blocking state machine (`BOOT_SAFE` → `NEED_REFERENCE` → `VERIFY_SETUP` → `HUMAN_TURN` → `OBSERVE` → `VALIDATE` → `THINK` → `PLAN` → `EXECUTE` → `PARK` → `VERIFY_REPLY` → `HUMAN_TURN`, plus `CORRECT`, `MANUAL_ASSIST`, `FAULT`, `GAME_OVER`).
  * **Mandatory 3-Slot State Model:**
    1. `confirmedBoard` (`thc::ChessRules`) — Last verified official game state.
    2. `latestScan` (64-char buffer + `<id>` + confidence) — Raw camera observation.
    3. `pending` (active flag + planned move + `expectedBoard` as `thc::ChessRules`) — In-flight robot move. Commit `pending` to `confirmedBoard` *only* after `VERIFY_REPLY` matches. Preserve `pending` on fault.
* `controller/motion/` — Calibration struct defaulting to `valid = false`, waypoint planner (normal move, capture via basket approach/retract, castling, en passant), and `IActuator` interface with `MockActuator` implementation.
* `controller/controller.ino` & `camera/camera.ino` — Minimal compilable Arduino IDE entry points with safe pin initialization (`EN = HIGH`, `RELAY = LOW`, `STEP/DIR/MS = LOW`) and zero motion in `setup()`.
* `tests/test_milestone1.cpp` — Automated native host test suite.

## 2. Phase 1 Guardrails
* **Do NOT write a chess rules engine or minimax search from scratch:** Use `thc-chess-library` and `mcu-max` exclusively.
* **Keep `mcu-max` stateless:** Never store game history or the 3-slot state inside `mcu-max`'s global board; always reload from `confirmedBoard` FEN before searching.
* **Zero live actuation:** Real stepper/servo/relay drivers are *not* implemented or energized in Phase 1. Assert that `IActuator` refuses any movement command when `calibration.valid == false`.
* **Demo defaults:** Human = White (`M`, moves first), Robot = Black (`O`). Standard starting position. Promotion = Serial prompt (`Q/R/B/N`) in simulation.
* **Cell index verification:** With White = `M`, `e2` = index `12`, `e4` = `28`, `e5` = `36`, `e7` = `52` (zero-based).

## 3. Host Test Command & Acceptance Criteria
Every change must compile and pass natively on the dev machine (including the vendored `thc` and `mcu-max` sources):
```bash
g++ -std=c++17 -Wall -Wextra -I. \
  controller/chess/third_party/thc/thc.cpp \
  controller/chess/third_party/mcu-max/mcu-max.c \
  tests/test_milestone1.cpp -o test_milestone1 && ./test_milestone1
```

**Phase 1 is DONE when `test_milestone1` passes all 5 checks:**
1. **Safety Lockout:** Attempting to execute a move with `calibration.valid == false` is blocked and produces zero actuator output.
2. **Perft Accuracy (`thc`):** Standard start legal move counts equal `20` (depth 1), `400` (depth 2), and `8,902` (depth 3).
3. **Protocol Rejection:** Parser rejects stale `<id>`, truncated/oversized lines, and `?` (unknown) cells without crashing.
4. **Calibrated AI (`mcu-max`):** `EASY`, `MEDIUM`, and `HARD` presets all return valid legal moves (verified by `thc`) within their configured node/depth/time limits without corrupting `confirmedBoard`.
5. **Dry-Run Vertical Slice:** Simulates `MOVE` button press → pauses clock → sends `SCAN` → receives synthetic `BOARD` for `e2e4` → validates & commits `e2e4` → replies (`e7e5` in `DETERMINISTIC_TEST` mode) → writes `pending` → logs waypoints via `MockActuator` → `PARK` → receives verified `BOARD` → commits reply, clears `pending`, and resumes human clock.