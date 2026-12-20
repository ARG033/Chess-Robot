# Chess robot | Rev D software handoff

**For the teammate** — Upload this file to a new chat. It is a self-contained prompt. If possible, attach Rev_D_Parts.csv and Rev_D_Assembly.pdf from the accompanying folder. Start with “Follow the handoff below and deliver milestone 1.” No previous chat is required.

## Prompt for the new assistant

Act as our embedded software teammate. We are building an offline physical chess opponent for a university robotics course in Egypt. Help us implement, test and debug it incrementally in Arduino C++ for two ESP32 boards. Use English. Keep the agreed hardware and PCB pins. Do not add switches, a buzzer, a computer, wireless dependencies or a new PCB to solve software problems. A development computer is fine for programming, serial diagnostics and tests. Explain conflicts before changing interfaces.

**Start with milestone 1 at the end.** Produce usable files, build instructions and tests. Keep real actuation locked out by default. Distinguish what you compiled, simulated and physically verified. Do not block offline work on missing measurements. Ask only for measurements needed for the next hardware test.

### What is established

- **Rev D** is the electrical baseline. It is a 150 × 100 mm single-sided through-hole carrier with components above, copper below, 28 references, 133 component pads, 33 connected nets and no wire jumpers. It passed the saved layout's design-rule check. This does not prove assembly, module fit or performance under load. Use the pin assignments below over any earlier S3 proposal, Uno test or older layout.
- **Prototype status** — Team members have built and tested parts of the mechanism. The moving bridge previously stuttered, bound and hit the frame. The team preferred full step during trials. The team reports the Z mechanism works without switches. The relay switched the magnet from an Arduino Uno. We do not have a validated full-system run, final travel limits, camera calibration or confirmed relay trigger polarity on Rev D. No complete game firmware is assumed. The supplied ChessModes sketch is only a stationary mode-pin test.
- **Proposed software choices** — The message format, engine algorithm, UI prompts, calibration workflow, timeouts and test milestones below are a starting agreement for development. They are not evidence that firmware is already installed. Keep them configurable. Human as White and first to move is a convenient initial demo choice. Confirm the actual color mapping and time control.

## 1. What should happen during play

1. Start with power and position checks, a clear overhead camera view and a known legal board state, normally the standard initial position. Confirm the observed colors agree. The human plays by hand. Only the human clock runs during their turn.
2. The human completes the whole move, removes any captured robot piece by hand, clears their hand and presses the single **MOVE** button. Debounce one falling edge, latch the event timestamp, pause their timer immediately and take a fresh board observation. Wait for release before rearming. Ignore extra presses while busy. The main power switch is physical.
3. Main ESP32 validates the observation against legal successors. On an uncertain image, retry while parked. On an illegal, unchanged or ambiguous position, keep the old game state, show a specific LCD prompt, permit correction/rescan and never start motion. Define clock policy for invalid attempts explicitly. Suggested demo policy is to resume remaining time once correction is requested, with no extra time awarded.
4. On a unique legal human move, commit it once, update history and check game termination. If play continues, search for a legal robot reply while the human clock stays paused. Plan and validate the entire physical sequence before moving.
5. Execute, release the piece, raise the head and return to the calibrated idle pose outside the camera view. Wait for vibration to settle. Verify the expected board with another capture. Commit the robot move only after verification. Show the result or resume the human clock. If a piece may have moved but verification fails, preserve the pending move, stop and reconcile manually. Never blindly repeat a capture.

Suggested states: BOOT_SAFE → NEED_REFERENCE → VERIFY_SETUP → HUMAN_TURN → OBSERVE → VALIDATE → THINK → PLAN → EXECUTE → PARK → VERIFY_REPLY → HUMAN_TURN. Add CORRECT, MANUAL_ASSIST, FAULT and GAME_OVER. Store the last confirmed position separately from observations and the pending transaction. Only one task owns motion and one owns game state. Use monotonic elapsed time with rollover-safe arithmetic. No automatic motion on boot, reset, watchdog recovery or serial reconnection.

## 2. Electrical contract

**U1** is our second photographed board, classic 30-pin Micro-USB ESP32 development board, 15 pins per side, USB up, antenna down. No S3 pin mapping. Verify exact chip, usable flash, free heap, largest block and whether PSRAM exists at startup. Budget for no PSRAM on U1. Confirm IO16/17 are available on the physical module. Keep UART0 for programming/logging. Historical Uno pins 2/3/4 are obsolete.

| Function | U1 GPIO | Required behavior |
|---|---:|---|
| X STEP / DIR / EN | 27 / 26 / 13 | U2, EN HIGH disables |
| Y STEP / DIR / EN | 33 / 32 / 25 | U3, EN HIGH disables |
| MS1 / MS2 / MS3 | 14 / 4 / 19 | Shared by both drivers |
| Relay drive | 18 | LOW is intended idle, HIGH drives Q1 and pulls S LOW |
| Servo PWM | 23 | MG996R positional servo, calibrated pulse widths |
| MOVE | 34 | Input only, external R5 pull-up to 3.3 V, pressed LOW. Use INPUT |
| LCD SDA / SCL | 21 / 22 | 3.3 V side of U4 |
| U1 RX2 / TX2 | 16 / 17 | GPIO16 receives camera TX, GPIO17 transmits to camera RX |

Read connector pads **from the component side with USB up**. Vertical rows read top down, horizontal rows left to right. Confirm the printed labels on each external module individually.

| Ref | Pins in order | Connection |
|---|---|---|
| J1 | +12 V, GND | DC adapter via external inline fuse and main switch |
| J2 | +12 V, GND | To external XL4016 IN+, IN− |
| J3 | +5 V, GND | From XL4016 OUT+, OUT−. Set and measure 5.0 V first |
| J4 | +12 V, GND | Optional steady 12 V white illumination, on with main power. No GPIO |
| J5 / J6 | 2B, 2A, 1A, 1B | X / Y motor respectively. One winding per pair |
| J7 | SDA, SCL, GND, 5 V | LCD with its existing soldered I2C backpack |
| J8 | 5 V, GND, camera TX, camera RX | Remote ESP32-CAM, UART signals at 3.3 V |
| J9 | GND, IO34 | Normally open momentary MOVE button |
| J10 | IO23 PWM, 5 V, GND | Servo, check actual plug order |
| J11 | GND, 5 V, S | External 5 V single-channel relay module control |
| J12 | COM, NO | Wire to relay contacts. COM receives 5 V, NO feeds MAG. Leave NC open |
| J13 | MAG+, GND | 5 V lifting electromagnet, switched positive |

**Fixed circuitry and limits**

- U2 and U3 are A4988 carriers with heatsinks. VMOT is 12 V. Logic VDD, RESET and SLEEP are at 3.3 V. No software reset/sleep lines or driver fault feedback. R1/R2 are 10 kΩ EN pull-ups. C1/C2 are 100 µF, C3 470 µF and C4 1000 µF, all 25 V polarized. Never unplug a powered motor. Check Vref on each carrier against its sense resistors and that motor's actual phase rating. Firmware cannot set this trim.
- Q1 is BC547, board pad order C/B/E. R3 is 1 kΩ from IO18 to base, R4 is 10 kΩ base to ground. D1 is 1N4007 across the magnet, stripe on MAG+. The Songle SRD-05VDC-SL-C marking identifies the relay coil. The module must operate when S is pulled LOW and release when Q1 is off. A 5.1 V reading and Uno operation alone do not prove this. With magnet unplugged and contacts disconnected from power, verify COM–NO open at reset/idle and closed only on command before enabling pickup. If inverted or unreliable, stop and review the interface. Software inversion alone cannot fix reset behavior.
- U4 is the 4-channel BSS138 bidirectional converter. HV4/LV4 carry SDA, HV3/LV3 SCL. The LCD bus measured about 5.1 V. Keep it isolated from direct ESP32 GPIO. Scan for address and check LCD dimensions and backpack pin mapping. Do not assume 0x27. Show time, turn, error and recovery prompts. No buzzer, spare UI buttons, X/Y/Z endstops, encoders, or pickup sensor.
- One external XL4016 HW-439 is planned for shared 5 V loads. Common ground. Verify the converter, supply, fuse, switch, connectors and wiring under load. Check for brownouts at U1 and J8 with Wi-Fi off and servo/magnet active. Disconnect external power before USB programming and avoid parallel USB power or competing UART drivers. The camera programmer may need removal for runtime. An ESP reset invalidates pose. Check servo signal response at 3.3 V.

## 3. Motion and calibration

**Axes.** Y moves the entire wooden bridge on two 8 mm shafts, four SK8 supports and four SC8UU blocks via a single outboard belt. X moves the lift carriage on a 400 mm 2020 V-slot with four V-wheels. Both use NEMA 17 steppers and nominal open GT2 belts, 2 mm pitch, 6 mm width, 20-tooth drive pulleys. Z is a positional servo with a printed pinion and guided rack. The board is stationary. The 10 mm MDF model is the dimensional reference. Measure the built machine.

One photographed motor was a used Nidec Servo KV4239-N3B002. The tested pairs were red/blue and green/black, about 5.7 Ω each. Check the other motor separately. One carrier had two R100 resistors and Vref 0.8 V, corresponding to a nominal A4988 limit of 1 A using Vref/(8 × 0.1 Ω). This is an observation, not an approved current setting. Step angle and rated current are unconfirmed. Check mechanics and wiring before blaming missed steps on code.

**Pulse conversion** — With a direct drive, pulses/mm = full steps/rev × divisor ÷ (pulley teeth × belt pitch in mm). At 20 teeth the belt advances 40 mm/rev. Only if the motor is 1.8° (200 full steps/rev) and pitch is 35 mm:

| Mode | MS1 MS2 MS3 | Pulses/mm | Pulses/square |
|---|---|---:|---:|
| Full | 0 0 0 | 5 | 175 |
| Half | 1 0 0 | 10 | 350 |
| Quarter | 0 1 0 | 20 | 700 |
| Eighth | 1 1 0 | 40 | 1400 |
| Sixteenth | 1 1 1 | 80 | 2800 |

Initialize EN high, STEP low, MS lines low and relay drive low before enabling anything. Keep outputs disabled during bench checks. Test ChessModes.ino at 115200 baud with Newline and magnet disconnected. Commands 1, 2, 4, 8, 16 set both drivers without STEP pulses. Use full step first. Change mode only when both axes are stationary at known common full-step boundaries. Rescale both axes, including velocity, or require a new reference. Do not switch mid-move.

Use bounded acceleration and deceleration, low initial Y acceleration, independent direction inversion and a hardware-timed pulse generator. Respect A4988 timing, for example ≥3 µs HIGH and LOW and ≥5 µs after direction changes. Keep serial printing, LCD writes and search out of pulse timing. Maintain absolute target counts and round only at conversion. Calibrate each axis using commanded pulses / measured distance, repeat in both directions, then test return drift and binding. Never run indefinitely.

**Coordinates in millimetres, from the CAD checks only.** The retained grid is 8 × 8 at 35 mm, total 280 × 280. The 30 mm proposal was exploratory. There are 245 mm between first and last square centres along each axis. Define physical indices i,j from the lowest CAD X,Y centres, 0 through 7. Confirm which physical corner is a1 and which direction leads to h1 and a8 before assigning algebraic labels.

| Pose | X | Bridge Y | Magnet centre Y |
|---|---:|---:|---:|
| First grid centre | 67.5 | 92.5 | 107.5 |
| Grid centre (i,j) | 67.5 + 35i | 92.5 + 35j | 107.5 + 35j |
| Opposite centre | 312.5 | 337.5 | 352.5 |
| Basket release | 365 | 319 | 334 |

The modeled head sits 15 mm ahead of the bridge. Use either coordinate column consistently. If calibrating by positioning the magnet directly over squares, that calibration already absorbs the offset. Do not add it twice. From the first physical centre the nominal basket centre is (+297.5, +226.5) mm. For a real board, teach three square centres and calculate two basis vectors, then check the fourth corner and all 64 centres with the head raised. Teach park, basket approach and drop separately. Absolute CAD coordinates are never startup motor commands.

**No automatic homing.** Require explicit manual alignment to a repeatable marked reference after power-up or a stall, then operator confirmation via a service command. Establish measured software limits and clearance margins first. Never seek a hard stop. Use a simulated backend until calibration exists. Drivers can lose position if disabled. Invalidate pose after untracked movement. A manual stop must remain possible during waits. A software stop cannot replace cutting power. Support the head and clear people from the mechanism during tests.

**Z and magnet.** MG996R with six-arm star horn, 48-tooth module 1.25 pinion, pitch diameter 60 mm, nominal 75 mm lift. Ideal rack movement is 30 × angle in radians, about 0.524 mm/degree, so 75 mm takes about 143.24°. This does not specify the servo's absolute angles or pulse limits. Check horn indexing, available sweep, backlash, guide friction and drift. Use 50 Hz as a starting servo setting, ramp calibrated microseconds, never sweep 0–180° blindly. Verify power-on pose before attaching PWM. No Z feedback. A completed delay only estimates arrival.

| Taught pose | CAD lift relative to pickup | CAD magnet face Z |
|---|---:|---:|
| Pickup / place on board | 0 | 48.1 mm |
| Raised for travel | 75 mm | 123.1 mm |
| Basket release | 63.69 mm | 111.79 mm |

The nominal LS-P20/15 head is 5 V, Ø20 × 15 mm. Pieces are printed Ø24 × 10 mm tokens with flat symbols and one magnetic steel washer each, OD20, ID4.3, thickness 1 mm. The seated washer top is 0.6 mm below the surface with a 0.4 mm roof and 0.2 mm play. Avoid pressing the roof. Test warm pickup, release, slide and sticking. Limit on-time with a separate deadline and duty/cooling policy based on measured temperature. Never leave the magnet on while searching, waiting for input or rebooting. A fault can drop a piece. Keep the drop zone clear.

**Movement primitives**

- Normal transfer: validate all waypoints → confirm raised → move above source → lower → magnet on → wait pickup → raise → travel at clearance → lower to place → magnet off → wait release → raise. Use bounded settle times. No lateral dragging. Test the route with a carried token.
- Robot capture: transfer victim to the right-hand basket first. While raised and still over the board, align bridge Y to the calibrated approach, then extend X to the chute. Lower to basket release, switch off, wait, raise and retract X back over the board before changing Y. Then move the attacker. Never move diagonally through the rim. The modeled chute is 27 × 200 mm internally, 9.2° slope, 26 mm retaining height, intended for two layers of eight. Only 1.5 mm nominal lateral clearance per side. Test for jams and a blocked entrance. Track a count and request manual clearing if uncertain. No slot indexing or fill sensor.
- Castling requires king and rook transfers. En passant removes the pawn on its actual square before moving the attacker. For promotion, request a manual token swap or agreed relabeling and explicit type confirmation. A color camera cannot verify piece identity. Use serial selection for the first demo or agree on a one-button UI. Never assume automatic underpromotion handling.

## 4. Camera and communications

The ESP32-CAM with planned OV2640 sits on the simple Stage 8b overhead stand, separate from U1. Confirm actual camera board pinout, lens, orientation, sensor ID and PSRAM at boot. Use its matching camera driver configuration. No continuous video or neural model required. Keep pixel buffers on the camera, game history on U1. A QVGA 320 × 240 RGB565 frame alone uses 153,600 bytes. Start with a single frame buffer, measure free memory, release frames promptly and reduce resolution or decode JPEG in blocks if necessary.

Capture only when parked, settled and clear of hands. Confirm the bridge does not block any square. Map the four inner playing-area corners to a canonical grid using a perspective transform. Check all 64 centres, lens distortion, rotation and mirroring. Exclude basket and surroundings. Use central and annular samples per square to classify empty, magenta or orange. Ignore low-saturation symbols and highlights. Learn thresholds from real empty squares and both colors on both backgrounds. Stabilize exposure and white balance under actual light. Use several fresh consistent frames, mark occlusion, disagreement or low confidence as unknown and request a retry. Never treat unknown as empty. Test the camera with the actual 32 pieces.

**Suggested wired protocol v1** — 115200 baud 8N1, 3.3 V UART, newline-terminated ASCII. A common ESP32-CAM uses UART0 TX GPIO1 and RX GPIO3. Verify labels first. If using UART0, isolate the programmer during play, suppress logs on that link, ignore boot chatter and avoid pin contention. Debug U1 separately.

~~~text
HELLO,1
READY,1
SCAN,42
BOARD,42,<64 cells>,<minimum confidence 0..100>
ERR,42,OCCLUDED
~~~

Cells in order a1,b1,…,h1,a2,…,h8. Use . for empty, M for magenta, O for orange and ? for unknown. Example starting projection if White is magenta:

~~~text
BOARD,42,MMMMMMMMMMMMMMMM................................OOOOOOOOOOOOOOOO,98
~~~

Use a bounded parser, e.g. 128 bytes per line, reject malformed frames and stale IDs, use a fresh sequence number for every new image and a bounded timeout/retry policy. Add a shared checksum if testing shows line noise. A camera packet never directly commands a motor. If the camera resets, handshake and reconcile before proceeding. Keep frame orientation identical across both firmware projects.

## 5. Chess logic

U1 owns a complete chess position with piece types, side to move, castling rights, en passant target, halfmove/fullmove counters and repetition history. Keep a move log with UCI moves and FEN checkpoints. A single FEN does not contain repetition history. Initial setup or a manually provided known position is required. Swapping two same-color pieces can be invisible. Reconcile manually after disturbances.

For each legal human move from the last confirmed state, apply it to a copy, project its pieces to the two observed colors and compare all 64 cells. Require one unambiguous legal match. For ordinary captures the destination stays occupied but changes color. Handle castling and en passant through the legal move generator. Multiple promotion choices can project identically. Never guess a move from changed square count alone.

Use an embedded rules library with verified licensing or a tested legal generator. Check king safety, castling through check, pinned pawns, legal en passant and all promotions. Detect mate, stalemate and applicable draws. Distinguish claimable repetition/50-move draws from automatic rules or document demo simplifications. Keep the search separate from legality. Start with deterministic legal replies in simulation, then bounded iterative-deepening negamax with alpha-beta, material and simple positional evaluation. Use a legal fallback on timeout. Cap depth, stack and transposition memory after profiling. Do not assume desktop Stockfish or an external chess service. Keep controls and watchdog responsive.

## 6. Deliverables and acceptance tests

**Milestone 1 — start here, no hardware movement.** Provide a small repository with controller and camera targets, shared protocol and GPIO constants, a calibration configuration marked invalid, simulated motor/servo/relay interfaces and a host test command. Document the chosen board profiles, tool versions and dependencies. Implement a dry-run vertical slice from button event to synthetic camera packet, legal e2e4, deterministic e7e5, logged waypoints, park, verified reply and clock resume. With White magenta, e2 is cell 12, e4 cell 28, e7 cell 52 and e5 cell 36, zero-based. Assert no output on invalid configuration. Include a sample transcript and actual test results if executable. Never insert unattended motion into setup().

**Milestone 2 — isolated electronics.** Confirm rails, IO mapping, mode pins, LCD, UART and button. Test relay reset with the load removed. Record camera data for known positions. Verify repeatability with the lighting on. Then run gameplay with camera and LCD while motion remains mocked.

**Milestone 3 — physical calibration.** Teach pose manually. With verified clearance, test tiny bounded jogs, direction, step scale, acceleration, return drift, safe Z pulses and unloaded routes. Test one token, all square centres, then repeated captures including a partially filled basket. Record real measurements before enabling live mode.

**Milestone 4 — integration.** Exercise normal moves, captures, both castlings, en passant, promotion ambiguity, illegal or unchanged boards, mate, timeout, button bounce, duplicate or corrupt UART messages, stale camera data, lost steps, reset mid-capture and failed release. From the standard start verify legal move tree counts 20, 400, 8,902 through depths 1–3. Check every planned coordinate before activation. Faults must block further motion until reconciled. Log time, state, move, sequence, estimated position and fault reason.

**Calibration record to collect** — exact boards and firmware versions, LCD address/size, camera rotation and four corners, color mapping and confidence thresholds, player side and clock rules, motor steps/rev per axis, pulley teeth, direction signs, measured pulses/mm, speed and acceleration limits, soft bounds, reference pose, a1/h1/a8/h8, clear park, basket waypoints, Z direction and pulse limits, pickup/place/travel/drop pulses, settling times, relay active level, magnet on-time and cooldown, measured power dips. Keep unmeasured fields unset. Never infer a known physical pose from saved step counts.

## Project evidence and references

The folder includes the Rev D EasyEDA Standard PCB and schematic JSON, parts and nets CSV, component view, assembly PDF and non-moving mode test sketch. The mechanical numbers above come from the team's rack geometry checks, basket v2, 10 mm economy assembly, print manifest and trial-piece notes. Earlier models contained switches and a different controller. Physical calibration takes priority over CAD predictions. Record deviations explicitly.

- [Rev D layout](https://easyeda.com/editor#id=76edd5abfd96408eab52a4ad2be4f5b2) and [schematic](https://easyeda.com/editor#id=eaabb51498a74bf2835fe5b8b3eed781) may require project access. Use the included files offline.
- [Pololu A4988 carrier reference](https://www.pololu.com/product/1182) for mode table and current-limit principles. Verify clone components separately.
- [Espressif ESP32 GPIO restrictions](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/peripherals/gpio.html) for input-only pins and reserved flash/PSRAM signals.
- [Espressif camera driver](https://github.com/espressif/esp32-camera) for camera configuration, frame buffers and memory considerations.
