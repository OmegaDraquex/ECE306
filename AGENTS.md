# ECE 306 Robot Car Project - Comprehensive Agent Operational Guide

This document is the authoritative handover reference for any AI agent working on this codebase. It documents the target hardware architecture, low-level peripheral wiring, motor speed regulation physics, toolchain commands, state machines, communication protocols, debugging history, and current active task backlog.

---

## 1. Toolchain & Command Quick Reference (macOS)

### 1.1 Building Firmware
> [!CAUTION]
> **NEVER** run `/usr/bin/make` on macOS (GNU Make 3.81 fails with `invalid option -- O` on CCS makefiles). Always use TI's bundled `gmake`:
```bash
/Applications/ti/ccs1281/ccs/utils/bin/gmake -C ProjectFiles/Release all
```

### 1.2 Flashing Firmware via DSLite
Flash the compiled binary to the MSP430FR2355 LaunchPad:
```bash
/Applications/ti/ccs1281/ccs/ccs_base/DebugServer/bin/DSLite load \
  --config="/Users/ajbianchi/Documents/ECE306/ESP32/IOT_Program_compiled/IOT Program Compiled/targetConfigs/MSP430FR2355.ccxml" \
  "/Users/ajbianchi/Documents/ECE306/ProjectFiles/Release/ProjectFiles.out"
```
> [!IMPORTANT]
> Always let DSLite exit completely before opening the serial port (`/dev/cu.usbmodem1103`). Opening the serial port while DSLite is running locks the macOS CDC driver and freezes the USB port.

### 1.3 Flashing Seeed Studio XIAO SAMD21 (Arduino CLI)
The Seeed XIAO SAMD21 acts as an SPI-to-I2C bridge for the PMW3901 optical flow odometry sensor:
```bash
/Applications/Arduino\ IDE.app/Contents/Resources/app/lib/backend/resources/arduino-cli upload \
  -p /dev/cu.usbmodem101 \
  --fqbn Seeeduino:samd:seeed_XIAO_m0 \
  Arduino_Bridge/XIAO_PMW3901_I2C_Bridge
```
*(If the port does not appear, enter bootloader mode by double-tapping/shorting the RST pads on the underside of the XIAO).*

### 1.4 Backchannel Serial Telemetry & Diagnostics (115200 Baud)
- **MSP430 Backchannel UART Port:** `/dev/cu.usbmodem1103` (or check `ls /dev/cu.usbmodem*`).
- **XIAO PMW3901 USB Port:** `/dev/cu.usbmodem101` or `/dev/cu.usbmodem1101`.

Diagnostic commands implemented in `ProjectFiles/Code/serial.c` (`Process_UCA1_Command`):
- `^P\r\n` : Power telemetry (`VBAT`, `V33`, `V50`, `VDAC`, `A1`, `A4`, `THM` thumbwheel).
- `^D\r\n` : Pin status (`SDA:xx SCL:xx`), sensor query results (IMU/TOF/FLOW), and LCD 4-line text dump.
- `^G\r\n` : I2C bus clock recovery (clocks SCL 9 times to unstick hung slave holding SDA low).
- `^X\r\n` : Isolated transaction test to XIAO SAMD21 (`0x30`).
- `^M\r\n` : Multi-pair I2C pin diagnostic scan across port combinations.
- `^R\r\n` : Reinitialize all sensors (`Init_I2C_BitBang()`, `Init_BNO055()`, `Init_VL53L0X()`, `Init_Flow_Sensor()`).
- `^1234<Dir><4digits>\r\n` : Local motion test command over backchannel UART.
- `^C\r\n` : Master Autonomous Calibration trigger over backchannel UART.

**Python One-Liner to Inspect Live Status:**
```bash
python3 -c '
import serial, time
s = serial.Serial("/dev/cu.usbmodem1103", 115200, timeout=1.0)
time.sleep(0.1)
s.reset_input_buffer()
s.write(b"^D\r\n")
time.sleep(0.4)
print(s.read_all().decode("ascii", errors="replace"))
s.close()
'
```

---

## 2. Target Hardware Environment & Physical Wiring

### 2.1 Power Architecture & Sequencing Rules
1. **Physical Power Sequencing:** The user plugs in USB first, then turns the car battery switch **ON**.
2. **5V Rail Dependency:** At initial USB insertion, the 5V booster rail is `0V`. The I2C sensors (BNO055, VL53L0X, Seeed XIAO) are completely unpowered.
3. **Firmware Guard (`sensors_power_ready`):** All sensor I2C transactions are gated by `sensors_power_ready()`, requiring `bat_voltage_hundredths >= 500` (5.00V) for $> 1.0\text{ s}$ before asserting bus transactions. This prevents bus clamping and lockup during early boot.
4. **Physical Soldering Constraint:** All sensors and headers are soldered. Avoid requesting hardware rewiring/cutting unless physically impossible to solve in software.

### 2.2 I2C Bus Pinout & Driver Implementation
- **SDA (Data):** `P2.0` (`SLOW_CLK`, J1 Pin 10). (Do NOT use `P2.2`, which is `IR_LED`).
- **SCL (Clock):** `P3.4` (`SMCLK`, J16 Pin 1). (Do NOT use `P3.0`, which is `TEST_PROBE`).
- **Driver Model:** Bit-banged open-drain in `bno055.c` with atomic interrupt masking (`__bic_SR_register(GIE)`):
  - LOW = `P2DIR |= SLOW_CLK; P2OUT &= ~SLOW_CLK;`
  - HIGH (float) = `P2DIR &= ~SLOW_CLK;` (relies on pull-up resistors).

### 2.3 Connected Sensors & Verified Status
All 3 sensors operate simultaneously on the single shared I2C bus:
- **BNO055 9-DOF IMU:** Address `0x28` (Write `0x50`, Read `0x51`). Chip ID: `0xA0`. Operating Mode: `0x08` (NDOF).
  - *Trust Level:* **HIGH / RELIABLE**. Output angles ($0^\circ - 359^\circ$) and gyro yaw rates directly correlate to real-world physical orientation and heading changes.
- **VL53L0X Time-of-Flight (ToF):** Address `0x29` (Write `0x52`, Read `0x53`). Model ID: `0xEE`.
  - *Trust Level:* **EMPIRICALLY CHARTERED BEHAVIOR**:
    - **Close-Obstacle Proximity:** When the front bumper is right in front of an obstacle (< 1-2 cm), the ToF outputs **`20-30mm`** (displayed on LCD as `0020m`..`0030m`). Any reading $\le 35\text{ mm}$ indicates an immediate obstacle directly ahead.
    - **Open-Corridor Deepest Path:** When looking down an open room or corridor exceeding ~2.0 meters, the sensor returns `raw_dist >= 2000` / `8190mm` and status `VL53L0X_RANGE_OUT_OF_BOUNDS`, rendering **`OUT RANGE`** on the screen. **`OUT RANGE` is the signature of the clearest, deepest open path!**
  - *Calibration Curve:* Mid-range values (50mm..1500mm) change dynamically with distance but scale non-linearly without empirical point fitting.
- **Seeed Studio XIAO SAMD21 (PMW3901 Optical Flow Bridge):** Address `0x30` (Write `0x60`, Read `0x61`).
  - *Firmware:* `Arduino_Bridge/XIAO_PMW3901_I2C_Bridge/XIAO_PMW3901_I2C_Bridge.ino`.
  - Implements both `Wire.onRequest(requestEvent)` (sends signed 16-bit little-endian `[dX_L, dX_H, dY_L, dY_H]`) and `Wire.onReceive(receiveEvent)` (flushes stray probe bytes).
  - Pin 0 (`D0`) is driven LOW in software as a virtual ground for the PMW3901 board.
  - Pin 4 (`D4`) = SDA $\rightarrow$ connected to MSP430 `P2.0`.
  - Pin 5 (`D5`) = SCL $\rightarrow$ connected to MSP430 `P3.4`.
  - *Trust Level:* **QUESTIONABLE / RAW INTEGRATION ONLY**. The optical flow sensor accumulates relative delta counts, but raw counts have **no calibrated relationship** to centimeters/inches on the current surface (carpet vs. tile vs. wood changes scale factor drastically). Height above ground also heavily shifts the optical magnification ratio.

> [!WARNING]
> **CRITICAL SENSOR REALITY:**
> **Only the BNO055 9-DOF IMU provides trustworthy, physically meaningful numbers right out of the box.**
> The ToF distance and Optical Flow counts are uncalibrated raw values. Never write navigation logic that assumes `tof_distance == real_distance_mm` or `accum_y == real_distance_cm` without empirical scalar scaling or relative thresholding!

---

## 3. Fundamental Motor Control Architecture & Physical Speed Law

> [!CAUTION]
> ### THE CARDINAL RULE: PWM IS NEVER USED FOR SPEED CONTROL!
> In this car, **Timer B3 PWM is strictly 100% duty cycle minus a small steering trim**.
> **Speed is governed 100% by the Smart Analog Combo (SAC-L3) 12-bit DAC regulating the LT1935 booster supply rail!**

### 3.1 Timer B3 PWM Parameters (Steering Trim Only)
- **Period:** `PWM_PERIOD = 1000` (Timer B3 configured with SMCLK 8 MHz / 1000 = 8 kHz).
- **Full Drive:** `PWM_FULL = 1000` (100% duty cycle).
- **Steering Trim:** Calibrated subtraction on the faster wheel to equalize motor RPM:
  - `PWM_DRIVE_LEFT = PWM_FULL - LEFT_STRAIGHT_TRIM` (Default: `1000 - 0 = 1000`)
  - `PWM_DRIVE_RIGHT = PWM_FULL - RIGHT_STRAIGHT_TRIM` (Default: `1000 - 49 = 951`)
- **Safety Trap:** NEVER pass arbitrary duty cycles (e.g. `5000`, `16000`, `8000`) to `Move_Forward()`, `Spin_Clockwise()`, etc. Values $> 1000$ violate Timer B3 CCR limits and saturate the H-bridge at 100%.

### 3.2 12-Bit DAC Speed Regulation (SAC3 / LT1935 Rail)
Motor supply voltage is inversely related to DAC counts:
- `2725` (`DAC_INIT_VALUE` / `DAC_BRAKE_VALUE`): ~2.0V (minimum rail voltage, brake / low current arrest).
- `2550` (`Vmin` nominal): ~2.8V - 3.2V (gentle static breakaway crawl).
- `2400` (`DAC_CREEP_VALUE`): ~3.6V (slow approach and final deadband align).
- `1800` (`DAC_CRUISE_VALUE`): ~4.9V (nominal straight-line drive).
- `1200` (`DAC_TARGET_6V`): ~6.2V (fast speed limit).

Use `Set_DAC_Target(val)` to dynamically change physical vehicle speed.

### 3.3 Minimum Breakaway Voltage ($V_{min}$)
- DC gearmotors have physical stiction and will stall below a specific rail voltage.
- Discovering the exact DAC value where the motor breaks away from a dead stop is foundational.
- We ramp DAC counts down from `2725` in steps of 25 (~0.05V) while monitoring the BNO055 Z-axis gyro yaw rate.
- Breakaway is declared when $|\omega_z| \ge 2^\circ/\text{s}$.
- The discovered $V_{min}$ is then used directly as the analog supply voltage for 360° panoramic clearance sweeps and precision angle turns.

---

## 4. Wireless IoT Architecture & Network Protocols

### 4.1 ESP32-WROOM Configuration
- **UART Port:** MSP430 eUSCI_A0 (`P1.6` UCA0RXD, `P1.7` UCA0TXD) connected to ESP32 AT command interface.
- **Baud Rate:** 115200 baud.
- **Operating Mode:** Pure Station Mode (`AT+CWMODE=1`). SoftAP `192.168.4.1` is explicitly disabled.
- **Wi-Fi Provisioning:**
  1. Primary: Home Wi-Fi (`groovy wifi` / `e235485511`) with a 15-second timeout (`IOT_WIFI_JOIN_TIMEOUT_TICKS = 3000`).
  2. Secondary: Fallback to `ncsu` if home Wi-Fi is unreachable.
- **TCP Server:** Automatically starts a multi-connection TCP server on port `8181` (`AT+CIPMUX=1`, `AT+CIPSERVER=1,8181`).
- **Assigned IP:** Typically `10.0.0.191` on the home network.
- **Background Executive:** `Run_Project_9()` runs in the cooperative foreground loop across **all** thumbwheel modes (Mode 0 through Mode 5) so wireless commands and telemetry remain live regardless of which screen is displayed on the LCD.

### 4.2 Command Protocol & Parser Rules
- **Standard Motion Command:** `^1234<Dir><4digits>` (e.g., `^1234F0002` = Forward 2.0s, `^1234R0090` = Turn Right 90°).
- **Emergency Stop:** `^1234S0000` (instantly cuts PWM to 0, sets DAC to 2725 brake, and purges all queues).
- **Master Autonomous Calibration:** `^1234C0000` (or `^C` on backchannel UART):
  - Purges all queued motion commands.
  - Initiates the autonomous clearance sweep and alignment sequence.
- **Parser Traps:**
  - Pointer advancement on 10-char commands must consume the full length (`p += 6 + IOT_CMD_PIN_LEN = 10`), not 6 characters. Advancing by only 6 characters leaves trailing `0000` in the buffer, which corrupts subsequent commands.
  - In `Process_Serial_IO`, incoming bytes must be checked immediately for `^1234C` and `^1234S` so emergency stops and calibration triggers execute even if no trailing newline was sent.

---

## 5. Autonomous Master Calibration & Spatial Clearance Engine

Implemented in `ProjectFiles/Code/calibration.c` and header `calibration.h`.

### 5.1 The Master Autonomous Sequence (`^1234C0000` / `^C`)
1. **Queue Purge:** Instantly aborts any driving motion, flushes the motion FIFO queue, and sets DAC to 2725.
2. **360° Panoramic Clearance Scan (`CAL_STATE_SCAN360_INIT` & `RUN`):**
   - Regulates DAC motor rail voltage at gentle breakaway speed ($V_{min}$ / `2450`, ~2.9V - 3.2V) with full trimmed PWM (`PWM_DRIVE_LEFT`, `PWM_DRIVE_RIGHT`).
   - Slowly spins clockwise in place for 3.75s (750 ticks of 5ms).
   - Samples VL53L0X ToF rangefinder every 20ms.
   - Filters out sensor errors: only readings between $120\text{ mm}$ and $2500\text{ mm}$ are accepted.
   - Tracks `scan360_max_dist_mm` and records the exact BNO055 heading (`scan360_best_heading`) offering the greatest open clearance.
3. **Closed-Loop Corridor Alignment (`CAL_STATE_SCAN360_ALIGN`):**
   - Calculates heading error using `cur_err = PID_Compute_Heading_Error(turn_target_heading, heading)`.
   - Dynamic DAC Deceleration: Sets DAC to `DAC_CREEP_VALUE` (2400) when $|err| > 25^\circ$, and drops to crawl speed (2550) when within $25^\circ$.
   - Stops within a stable $\pm 3^\circ$ deadband and requires 150ms (30 ticks) in-window settling.
4. **Straight-Line PWM Trim Optimization (`CAL_STATE_TRIM_INIT` $\to$ `DONE`):**
   - **Active Safety Guard:** Reads ToF distance directly ahead before moving. If obstacle $< 200\text{ mm}$, **refuses forward drive** and transitions to reverse pause.
   - **Active Collision Abort:** While moving forward, samples ToF every 50ms. If distance drops below $150\text{ mm}$ (`TOF_COLLISION_ABORT_MM`), immediately kills motors and aborts early.
   - Runs 2.5s forward, pauses 50ms (H-bridge dead-time), and runs 2.5s reverse.
   - Evaluates heading drift via BNO055 and adjusts steering trim `pwm_trim_left` / `pwm_trim_right` until drift $\le 1.0^\circ$.

---

## 6. Optical Flow Odometry & Stability Architecture

Implemented in `ProjectFiles/Code/optical_flow.c` and header `optical_flow.h`.

- **Hardware:** PMW3901 sensor interfaced to Seeed Studio XIAO SAMD21 over SPI; XIAO communicates with MSP430 over I2C at address `0x30`.
- **Stationary Gating:** Odometry counts are only accumulated while motors are actively driven (`DAC_data < 2650` and H-bridge active).
- **Post-Halt Freeze & Auto-Zero:** When motors stop, the final reading is frozen on the LCD for 3.0 seconds (600 ticks of 5ms), allowing the user to read distance, then automatically clears to 0.
- **Drift Error Detection:** If $> 3$ counts arrive while the car is stationary, `flow_drift_error = TRUE` is flagged and `DRIFT ERR` is displayed on the LCD.

---

## 7. Known Debugging History & Traps

| Symptom / Bug | Root Cause | Solution Applied |
| :--- | :--- | :--- |
| **SDA permanently clamped at 0V** | XIAO SAMD21 VIN connected to 3.3V instead of 5V, causing brownout + ESD clamping. | Cut wire from 3.3V and soldered to 5V rail (J5 Pin 2). |
| **I2C premature single-master abort** | Arbitration check `if (bit_one && !SDA_Read()) return FALSE;` triggered on rise time. | Removed abort; single master clocks all 9 bits. |
| **Erratic I2C clock stretching** | Timer & ADC interrupts preempting bit-bang routines. | Added atomic `__bic_SR_register(GIE)` around transactions. |
| **DAC rail disabled after 5ms** | Soft-start DAC ramp in `interrupts_timers.c` cleared `DAC_ENB` (`P2.5`) on completion. | Corrected mask so `P2OUT \|= DAC_ENB;` remains high. |
| **SERCOM freeze on address probes** | SAMD21 lacked `Wire.onReceive()` handler, locking on I2C write probes. | Added `Wire.onReceive(receiveEvent)` to flush probe bytes. |
| **Reversed pin continuity on XIAO** | XIAO Pin 4 (SDA) was wired to SCL and Pin 5 (SCL) was wired to SDA. | Physical swap of the two wires; verified via `^M`. |
| **PMW3901 red LED unpowered** | Ground wired to XIAO Pin 0, which floated before software boot. | Driven LOW in `setup()` as virtual ground. |
| **Robot whipped back & forth in align** | Sign inversion: `PID_Compute_Heading_Error(current, target)` instead of `(target, current)`. | Reversed argument order, added $\pm 3^\circ$ deadband, and DAC creep. |
| **Car drove forward into wall on `^C`** | Parser advanced 6 chars instead of 10 on `^1234C0000`, executing trailing `0000` as forward drive. | Fixed pointer advance (`p += 6 + IOT_CMD_PIN_LEN = 10`) and purged queue. |
| **Speed governed by Timer B3 PWM** | `5000` / `16000` passed to `Spin_Clockwise`, violating Timer B3 `PWM_PERIOD = 1000`. | Strictly enforced: PWM is steering trim only (`1000 - trim`). Speed is 100% controlled by SAC3 DAC. |
| **Instant calibration abort & split-second screen** | `CAL_STATE_TRIM_DONE` immediately resets `cal_state = CAL_STATE_IDLE` with 0 hold time; `TRIM_EVALUATE` treats initial `trim_heading_error == 0` as converged on iteration 1 if forward drive was skipped or aborted. | Require actual motion completed (`trim_iteration >= 1 && fwd_ticks_accum >= min`) before declaring convergence; hold `TRIM_DONE` screen for 3.0s before idling. |
| **Pre-drive obstacle lock at brake DAC** | In `TRIM_INIT`, if ToF reads `< 80mm`, it jumped to `TRIM_PAUSE_REV` before setting DAC target, leaving rail at `DAC_BRAKE_VALUE` (2725). | Set DAC to cruise speed before evaluating drive, and do not trigger false aborts on uncalibrated ToF noise. |
| **Mode 6 SW1 inactive** | `switch.c` switch-case lacked `TEST_MODE_CAL`, defaulting SW1 to optical flow reset instead of calibration start. | Explicitly added `case TEST_MODE_CAL` to route SW1 to `Start_Master_Autonomous_Calibration(SERIAL_PORT_UCA0)` and SW2 to `Stop_Calibration()`. |
| **Sensors dead on Mode 6 idle** | Background I2C polling only ran in diagnostic screens; idle Mode 6 didn't poll BNO055 or VL53L0X. | Added active `BNO055_Read_Motion_Telemetry` and `VL53L0X_Read_Distance_mm` inside `Run_Test_Mode_Cal()`. |
| **Calibration lost on power cycle** | Discovered trims lived only in volatile RAM `car_cal`. | Implemented non-volatile FRAM persistence (`#pragma PERSISTENT(fram_cal)`, `0xA55A` magic tag) in `calibration.c`. |
| **Robot stalled after 1 forward/reverse trim** | `TRIM_EVALUATE` routed to `SCAN360_ALIGN` between iterations; DAC 2350 lacked pivot torque on carpet, and deadband check hung without timeout. | Between iterations, car is already at origin; replaced realignment with 500ms settling pause (`CAL_STATE_TRIM_SETTLE`), launching next forward leg directly. Added 3.0s hard timeout to `SCAN360_ALIGN`. |
| **Out-of-range corridor rejected during 360 scan** | Distance check `< 3500` rejected 8190mm, ignoring clearest open corridors. | Out-of-range (`raw_dist >= 2000` / `8190mm` / `VL53L0X_RANGE_OUT_OF_BOUNDS`) explicitly flagged as maximum clearance corridor; LCD displays `OUT RANGE`. |

---

## 8. Current System State & Baton Pass Backlog

### 8.1 Current Status
- **Firmware:** Cleanly building with TI `gmake` and tested.
- **Thumbwheel Bands (8 Modes across ADC 0..1023, ~128 counts each):**
  - Mode 0 (`0..127`): Project 9 ESP32 IoT Mode.
  - Mode 1 (`128..255`): Homework 9 Menus.
  - Mode 2 (`256..383`): I2C Bus & Pin Health Scanner.
  - Mode 3 (`384..511`): BNO055 IMU Diagnostics.
  - Mode 4 (`512..639`): VL53L0X ToF Rangefinder Diagnostics.
  - Mode 5 (`640..767`): PMW3901 Optical Flow Diagnostics.
  - Mode 6 (`768..895`): Master Autonomous Calibration (`TEST_MODE_CAL`).
    - SW1: Start Master Calibration (`^1234C0000` / `^C`) -> Vmin discovery -> 360° clearance scan -> align -> straight trim back-and-forth (2.0s fwd / 2.0s rev = ~5 feet) -> FRAM save.
    - SW2: Stop Calibration (`^1234S0000` / `^S`).
  - Mode 7 (`896..1023`, fully clockwise): Closed-Loop Shapes (`TEST_MODE_SHAPES`).
    - Screen: Line 1 `SHAPE TEST`, Line 2 `SW1:SQUARE`, Line 3 `SW2:CIRCLE`, Line 4 `I:Y T:Y FY`.
    - SW1 / `^1234Q0000` / `^Q`: Autonomous Closed-Loop Square (4 legs of 1.5s drive + 90° precision pivots, tracked via 9-DOF IMU and PMW3901 Optical Flow).
    - SW2 / `^1234O0000` / `^O`: Autonomous Continuous Circle (Continuous differential drive, integrated heading rotation until exactly 360°, tracked via Optical Flow).
- **LCD Feedback During Calibration & Shapes:** `Cal_Process_Display()` renders live telemetry:
  - Line 1: State name (`VMIN`, `SCAN 360`, `ALIGNING`, `TRIM FWD`, `TRIM REV`, `SQR DRIVE`, `CIRCLE RUN`, `SHAPE DONE`).
  - Line 2: Live IMU heading `HDG: xxxxD` (or integrated rotation `ROT: xxxxD` during circle).
  - Line 3: Best angle / drift / live Optical Flow X (`X: +xxxx`).
  - Line 4: `OUT RANGE ` (during 360 scan when clearest corridor found) or live Optical Flow Y (`Y: +xxxx`) during shapes.
- **Sensors & Speed Architecture:** BNO055, VL53L0X, and PMW3901 are active on shared bit-bang I2C bus (`P2.0`/`P3.4`). Timer B3 PWM is strictly 100% minus trim. Speed is strictly governed by SAC3 DAC motor rail voltage.

### 8.2 Testing & Flashing Procedure
1. **Build Firmware:**
   ```bash
   /Applications/ti/ccs1281/ccs/utils/bin/gmake -C ProjectFiles/Release all
   ```
2. **Flash Firmware via DSLite:**
   ```bash
   /Applications/ti/ccs1281/ccs/ccs_base/DebugServer/bin/DSLite load \
     --config="/Users/ajbianchi/Documents/ECE306/ESP32/IOT_Program_compiled/IOT Program Compiled/targetConfigs/MSP430FR2355.ccxml" \
     "/Users/ajbianchi/Documents/ECE306/ProjectFiles/Release/ProjectFiles.out"
   ```
3. **Power Cycle:**
   - Turn the car battery switch OFF, wait 2 seconds, turn ON to re-energize the LT1935 5V booster rail and I2C sensors.
4. **Floor Execution:**
   - Turn thumbwheel to Mode 6: Press SW1 to run Master Autonomous Calibration (Vmin -> 360 scan -> align -> back-and-forth trim -> FRAM save).
   - Turn thumbwheel to Mode 7 (fully clockwise): Press SW1 for Square; press SW2 for Circle.

---

## 9. Key Areas for Future Improvement & Investigation

Any incoming agent should look toward these targeted domains for architectural improvement:

### 9.1 Sensor Calibration & Trust Harmonization
- **ToF Rangefinder Empirical Curve:** Currently, the VL53L0X millimeter value is uncalibrated. A 2-point physical calibration (e.g. at 10cm and 50cm using a tape measure) should be added to generate an integer linear scalar (`real_mm = (raw_mm * scale) + offset`).
- **ToF Reflection & Outlier Filtering:** Optical reflections off glossy walls or dark floor mats generate false extremes (e.g. 0mm or 8190mm). Introduce an exponential moving average (EMA) or median filter of 3 samples across sweep angles.
- **Optical Flow Surface Scaling:** The PMW3901 counts per centimeter depend heavily on the carpet pile and focal height. Implement an automated calibration routine where the robot drives forward a fixed heading for a known duration/kinematic distance and calculates `counts_per_cm = accum_y / physical_cm`.

### 9.2 Kinematic & Speed Profile Tuning
- **Dynamic Vmin Storage in FRAM:** Currently, $V_{min}$ is discovered in RAM. Storing the left and right breakaway DAC counts into non-volatile FRAM (`#pragma PERSISTENT`) would allow instant breakaway starts without recalibrating every boot.
- **Closed-Loop Speed Maintenance:** Because battery voltage sags over time, low-speed DAC voltage drops. Use the battery ADC (`V_BAT`) and BNO055 accelerometer/gyro readings to adjust the DAC target dynamically to maintain constant linear velocity.

### 9.3 Command Parser Robustness
- **Payload Framing:** Current parser in `serial.c` handles raw byte streams. Migrating toward explicit delimiter-framed packets with length checks will prevent any edge-case command desynchronization.
- **Bidirectional Telemetry Feedback:** After executing `^1234C` or motion pulses, stream completion and obstacle event JSON back over TCP socket `8181` so the client UI has instant status feedback.

