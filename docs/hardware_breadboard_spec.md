# Hardware Contract: Breadboard Build & Flexible Microstepping (Rev D Pinout)

> **Purpose:** Single source of truth for the breadboard wiring contract, safety rules, and software-controlled microstepping configuration.  
> **Status:** Active (replaces Rev D PCB layout while preserving the exact Rev D ESP32 GPIO contract in `controller/src/shared/pins_rev_d.h`).

---

## 1. Breadboard GPIO Pinout Contract (ESP32 U1)

Keep the Rev D pin assignments exact so `controller/controller.ino` and `pins_rev_d.h` work out of the box with zero refactoring.

| Subsystem | Signal | ESP32 GPIO | Direction / Logic | Breadboard Wiring Notes |
| :--- | :--- | :---: | :--- | :--- |
| **X Stepper (A4988 U2)** | `X_STEP` | `27` | Output | Pulse HIGH ≥ 3 µs, LOW ≥ 3 µs |
| | `X_DIR` | `26` | Output | Set ≥ 5 µs before `STEP` |
| | `X_ENABLE` | `13` | Output (Active LOW) | `HIGH` = disabled (safe idle). Add 10 kΩ pull-up (`R1`) to 3.3 V |
| **Y Stepper (A4988 U3)** | `Y_STEP` | `33` | Output | Pulse HIGH ≥ 3 µs, LOW ≥ 3 µs |
| | `Y_DIR` | `32` | Output | Set ≥ 5 µs before `STEP` |
| | `Y_ENABLE` | `25` | Output (Active LOW) | `HIGH` = disabled (safe idle). Add 10 kΩ pull-up (`R2`) to 3.3 V |
| **Microstepping Bus** | `MS1` | `14` | Output (Shared) | Wired in parallel to **both** A4988 drivers |
| | `MS2` | `4` | Output (Shared) | Wired in parallel to **both** A4988 drivers |
| | `MS3` | `19` | Output (Shared) | Wired in parallel to **both** A4988 drivers |
| **Z Lift Servo (MG996R)** | `SERVO_SIG` | `23` | Output (PWM) | Powered from 5 V rail; common GND with ESP32 |
| **Electromagnet Relay** | `RELAY_CTRL` | `18` | Output (Active HIGH) | Drives `Q1` (BC547 NPN) via `R3` (1 kΩ) + `R4` (10 kΩ to GND) to pull active-low relay `S` low. Wire magnet to `COM`/`NO` with `D1` (1N4007) flyback diode (stripe to switched `+5 V`) |
| **MOVE Button** | `MOVE_BTN` | `34` | Input-Only (Active LOW) | Normally-open button to `GND` + **required external 10 kΩ pull-up (`R5`) to 3.3 V** (GPIO 34 has no internal pull-up) |
| **I2C LCD (16×2 / 20×4)** | `I2C_SDA` | `21` | Bidirectional | Route through `U4` (BSS138 3.3 V ↔ 5 V level shifter) |
| | `I2C_SCL` | `22` | Bidirectional | Route through `U4` (BSS138 3.3 V ↔ 5 V level shifter) |
| **ESP32-CAM (UART2)** | `UART2_RX` | `16` | Input | Connect to ESP32-CAM `TX` |
| | `UART2_TX` | `17` | Output | Connect to ESP32-CAM `RX` (plus 5 V and common GND) |

---

## 2. Flexible Microstepping Modes (Software-Controlled)

Because `MS1` (`IO14`), `MS2` (`IO4`), and `MS3` (`IO19`) are wired to the ESP32 rather than hardwired on the breadboard, firmware can select any A4988 microstep mode without changing jumper wires.

### Mode Table (Assuming 1.8° / 200-step Motors, 20T GT2 Pulleys, 35 mm Squares)

| Mode | Divisor | `MS1` (IO14) | `MS2` (IO4) | `MS3` (IO19) | Pulses / mm | Pulses / 35 mm Square | Notes |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| **Full** | `1` | `LOW` | `LOW` | `LOW` | `5` | `175` | Default safe boot state (`0/0/0`) |
| **Half** | `2` | `HIGH` | `LOW` | `LOW` | `10` | `350` | Good low-resonance fallback |
| **Quarter** | `4` | `LOW` | `HIGH` | `LOW` | `20` | `700` | Recommended starting sweet spot |
| **Eighth** | `8` | `HIGH` | `HIGH` | `LOW` | `40` | `1,400` | Smooth Y-bridge motion; verify pulse rate |
| **Sixteenth** | `16` | `HIGH` | `HIGH` | `HIGH` | `80` | `2,800` | Highest smoothness; watch step-rate & torque |

### Firmware Rules for Microstepping (`CalibrationConfig` & Phase 3)
1. **Never change `MS1/MS2/MS3` mid-move:** Both A4988 drivers share the bus. Set the configured mode once at initialization (while motors are disabled/idle) and hold it fixed for the entire session.
2. **Store physical units in `CalibrationConfig`:** Store speeds (`mm/s`) and accelerations (`mm/s²`) in physical units, and compute pulse rates dynamically using `base_full_steps_per_mm * microstep_divisor` so switching modes never silently slows down or speeds up the gantry.
3. **Use `int32_t` for all step counters:** At 1/16 step, a 400 mm axis is `32,000` pulses (dangerously close to the `32,767` limit of `int16_t`). All target/current step positions in `RealRevDActuator` must be `int32_t`.
4. **Keep the step timer ISR lean:** At 1/8 or 1/16 step, pulse interrupts fire several thousand times per second. Keep `Serial.print`, I2C LCD writes, and chess AI completely out of pulse generation.
5. **Measure real pulses/mm:** Always verify actual travel distance in both directions during Phase 3 calibration before enabling live play.

---

## 3. Breadboard Safety & Power Integrity Rules

Breadboards have higher contact resistance and looser connections than a PCB. Follow these rules strictly during Phase 2–4:

* **Preset 5 V buck first:** Set the XL4016 buck converter to **5.0 V** with a multimeter *before* connecting the ESP32, ESP32-CAM, servo, or relay.
* **Keep high-current loads off thin breadboard rails:** Route 12 V motor power (`VMOT`) and 5 V servo/electromagnet power directly from the supply/buck with decoupling capacitors (`C1–C4`) so current spikes do not brown out and reset the ESP32 (which wipes open-loop position). Maintain a **common GND** across all modules.
* **Never disconnect or bump stepper wires under 12 V power:** Inductive kickback can instantly destroy an A4988 driver.
* **Disconnect 12 V before USB flashing:** Never power 12 V while flashing the ESP32 over USB.
* **Unplug electromagnet for initial bring-up:** Verify relay logic and boot/reset state (`COM–NO` open at reset/idle) *before* connecting the electromagnet.
* **I2C bus timeout:** Enable `Wire.setTimeOut(...)` in Phase 2 firmware so a loose LCD jumper wire cannot hang the main loop.

---

## 4. Hardware Fallback Matrix (If Parts Are Omitted on Breadboard)

If the hardware team reports any of the following deviations, apply the corresponding one-line firmware adjustment and update this file:

| Omitted / Changed Part | Symptom / Risk | Required Firmware / Wiring Adjustment |
| :--- | :--- | :--- |
| **`R5` (10 kΩ pull-up on GPIO 34)** | Floating input / phantom `MOVE` presses | Add external 10 kΩ pull-up to 3.3 V, **or** move `MOVE_BTN` to a non-input-only GPIO and enable `INPUT_PULLUP` |
| **`Q1` (BC547 NPN on GPIO 18)** | Inverted relay logic; relay may click ON at boot | **Preferred:** Keep `Q1`. If wired directly to an active-low relay, verify reset behavior with magnet unplugged before inverting logic |
| **`U4` (BSS138 I2C level shifter)** | 5 V LCD bus directly on 3.3 V ESP32 pins | Do **not** connect 5 V I2C pull-ups directly to ESP32; keep `U4` or use a 3.3 V-safe I2C setup |
| **`R1/R2` (10 kΩ pull-ups on `EN`)** | Brief motor twitch during ESP32 boot/reset | Add 10 kΩ pull-ups to 3.3 V on `IO13` and `IO25` |
| **Hardwired `MS1/MS2/MS3`** | Software mode switching has no effect | Record the fixed divisor in `CalibrationConfig` and leave `IO14/IO4/IO19` disconnected |

---

## 5. Hardware Verification Status Log (Keep Updated)

- [ ] **Pinout confirmed** on breadboard against Section 1 table
- [ ] **5.0 V rail** verified under idle and load (no ESP32 brownout resets)
- [ ] **`controller/controller.ino`** compiled in Arduino IDE 2.x (Espressif Core: `___`, Flash: `___%`, RAM: `___%`)
- [ ] **Idle safety lockout** verified with multimeter (`EN` ≈ 3.3 V, `STEP/DIR/MS/RELAY` ≈ 0 V)
- [ ] **`ChessModes.ino`** verified `1 / 2 / 4 / 8 / 16` voltages at both A4988 sockets
- [ ] **Selected microstep mode** for Phase 3+: `___` (e.g., `1/4` or `1/8`)