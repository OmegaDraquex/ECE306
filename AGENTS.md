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
  - *Trust Level:* **HIGH / LINEAR WITH SYSTEMATIC OFFSET**:
    - **Physical Correction Offset:** Empirically verified across 4 distance steps ($14.6\text{ cm}$ to $56.2\text{ cm}$) against tape-measured ground truth. Shows a remarkably flat **`+6 mm` systematic offset** (`DEFAULT_TOF_OFFSET_MM = 6`), directly matching the physical standoff of the sensor board behind the leading front bumper edge:
      $$d_{\text{true}} = d_{\text{raw\_tof}} + 6\text{ mm}$$
    - **Close-Obstacle Proximity:** When the front bumper touches an obstacle, the ToF reads **`20-30 mm`** (bumper zero).
    - **Open-Corridor Deepest Path:** When looking down an open room exceeding ~2.0 meters, the sensor returns `raw_dist >= 2000` / `8190 mm` and status `VL53L0X_RANGE_OUT_OF_BOUNDS`, rendering **`OUT RANGE`** on the screen (clearest open path signature).
- **Seeed Studio XIAO SAMD21 (PMW3901 Optical Flow Bridge):** Address `0x30` (Write `0x60`, Read `0x61`).
  - *Firmware:* `Arduino_Bridge/XIAO_PMW3901_I2C_Bridge/XIAO_PMW3901_I2C_Bridge.ino`.
  - *Trust Level:* **CALIBRATED FOR LINEAR TRANSLATION**:
    - Empirically discovered scale factor on low-pile carpet: **`800 counts/cm`** (`DEFAULT_FLOW_COUNTS_PER_CM = 800`, $80\text{ counts/mm}$, $R^2 = 0.9527$).
    - Zeroed at bumper contact and accumulated over reverse steps:
      $$\text{Distance (cm)} = \frac{|\Delta Y|}{800}$$
    - Rotation: In-place pivots produce near-zero linear translation counts ($\Delta X \approx 0, \Delta Y \approx 0$). Optical flow is strictly used for linear odometry.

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
- `1950` (`DEFAULT_DAC_VMIN_LEFT`): ~4.65V (empirically measured Left wheel breakaway on carpet).
- `1850` (`DEFAULT_DAC_VMIN_RIGHT`): ~4.85V (empirically measured Right wheel breakaway on carpet).
- `1800` (`DAC_CRUISE_VALUE`): ~4.9V (nominal straight-line drive).
- `1200` (`DAC_TARGET_6V`): ~6.2V (fast speed limit).

Use `Set_DAC_Target(val)` to dynamically change physical vehicle speed.

### 3.3 Minimum Breakaway Voltage ($V_{min}$)
- DC gearmotors have physical stiction and will stall below a specific rail voltage.
- Discovering the exact DAC value where the motor breaks away from a dead stop is foundational.
- We ramp DAC counts down from `2725` in steps of 25 (~0.05V) while monitoring the BNO055 Z-axis gyro yaw rate.
- **Noise Rejection & Voltage Plausibility:** Ramping DAC counts down from 2725 can be falsely tripped at 2725 by resting gyro jitter (±1°/s to ±2°/s). Firmware must enforce a plausibility guard (`current_dac <= 2400`, ~3.2V) and require $|\omega_z| \ge 4^\circ/\text{s}$ sustained across $\ge 2$ consecutive samples before declaring breakaway.
- **Inter-Wheel Momentum Settling:** A mandatory 500 ms stationary pause (`CAL_STATE_VMIN_PAUSE`) must separate the Left and Right wheel tests so residual angular deceleration does not trip the second wheel prematurely.
- Breakaway is declared when $|\omega_z| \ge 4^\circ/\text{s}$.
- Empirically discovered and hardcoded factory defaults:
  - `DEFAULT_DAC_VMIN_LEFT = 1950` (~4.65V)
  - `DEFAULT_DAC_VMIN_RIGHT = 1850` (~4.85V)

### 3.4 LCD Backlight PWM Dimming (P6.0 / Timer B3.1)
- **Pin & Timer:** `P6.0` connects to DOGS104 LCD backlight, multiplexed with `TB3.1`.
- **PWM Configuration:** Runs at 8 kHz (shared with Timer B3 motor carrier).
- **Power Conservation:** Default duty cycle is set to **25%** (`TB3CCR1 = LCD_BACKLITE_DIM = 250`), reducing backlight current draw by 75% while maintaining clean readability.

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
| **Square test did not turn on floor** | At DAC 2150 (~4.2V), differential scrubbing friction on carpet stalled both motors, timing out after 2.5s and proceeding forward. | Increased pivot voltage to DAC 1850 (~4.8V) with smooth deceleration to 2050 within 15 deg of target heading. |
| **Pre-drive obstacle lock at brake DAC** | In `TRIM_INIT`, if ToF reads `< 80mm`, it jumped to `TRIM_PAUSE_REV` before setting DAC target, leaving rail at `DAC_BRAKE_VALUE` (2725). | Set DAC to cruise speed before evaluating drive, and do not trigger false aborts on uncalibrated ToF noise. |
| **Mode 6 SW1 inactive** | `switch.c` switch-case lacked `TEST_MODE_CAL`, defaulting SW1 to optical flow reset instead of calibration start. | Explicitly added `case TEST_MODE_CAL` to route SW1 to `Start_Master_Autonomous_Calibration(SERIAL_PORT_UCA0)` and SW2 to `Stop_Calibration()`. |
| **Sensors dead on Mode 6 idle** | Background I2C polling only ran in diagnostic screens; idle Mode 6 didn't poll BNO055 or VL53L0X. | Added active `BNO055_Read_Motion_Telemetry` and `VL53L0X_Read_Distance_mm` inside `Run_Test_Mode_Cal()`. |
| **Calibration lost on power cycle** | Discovered trims lived only in volatile RAM `car_cal`. | Implemented non-volatile FRAM persistence (`#pragma PERSISTENT(fram_cal)`, `0xA55A` magic tag) in `calibration.c`. |
| **Robot stalled after 1 forward/reverse trim** | `TRIM_EVALUATE` routed to `SCAN360_ALIGN` between iterations; DAC 2350 lacked pivot torque on carpet, and deadband check hung without timeout. | Between iterations, car is already at origin; replaced realignment with 500ms settling pause (`CAL_STATE_TRIM_SETTLE`), launching next forward leg directly. Added 3.0s hard timeout to `SCAN360_ALIGN`. |
| **Right wheel Vmin false-tripped at 2725** | In `VMIN_HOLD_LEFT`, transition to `VMIN_RAMP_RIGHT` had 0 pause; residual yaw rate from left motor trip triggered right motor on tick 20 at brake DAC (2725). | Added 500ms settling pause (`CAL_STATE_VMIN_PAUSE`) to let yaw rate decay to 0 before starting right ramp. |
| **Vmin false-tripped at 2725 on tick 0** | Resting IMU gyro yaw noise ($\pm 1\text{–}2^\circ/\text{s}$) exceeded raw $\ge 2^\circ/\text{s}$ threshold before DAC ramped down. | Gated detection by `current_dac <= 2400`, required $|\omega_z| \ge 4^\circ/\text{s}$ for 2 consecutive samples, and added 500 ms settling pause between wheels. |
| **Reverse trim terminated on tick 0** | Forward drive accumulated positive counts (`+5600`); reverse checked `flow_accum_y >= 0`, which was immediately true on tick 0. | Reset flow origin (`Flow_Reset_Origin()`) during the intermediate pause; drive reverse until `abs(flow_accum_y) >= target_counts \|\| cal_sub_timer >= fwd_ticks_actual`. |
| **Turn calibration looped indefinitely** | Required 3 consecutive turns $\le 1^\circ$ with no total iteration limit; fixed crawl DAC (1850) stalled on high-friction floors. | Added hard cap of 6 turns maximum (with early exit if 2 consecutive turns settle within $\le 2^\circ$) and derived crawl DAC dynamically from discovered $V_{min}$ (`Vmin - 100`, clamped between 1600 and 2000). |
| **Out-of-range corridor rejected during 360 scan** | Distance check `< 3500` rejected 8190mm, ignoring clearest open corridors. | Out-of-range (`raw_dist >= 2000` / `8190mm` / `VL53L0X_RANGE_OUT_OF_BOUNDS`) explicitly flagged as maximum clearance corridor; LCD displays `OUT RANGE`. |

---

## 8. Current System State & Baton Pass Backlog

### 8.1 Current Status
- **Firmware:** Cleanly building with TI `gmake` and tested.
- **Thumbwheel Bands (10 Modes across ADC 0..1023, ~102 counts each):**
  - Mode 0 (`0..102`): Project 9 ESP32 IoT Mode (`TEST_MODE_PROJECT_9`). Automatic keep-alive ICMP ping to `152.1.1.1` every 20s, auto-reconnect on disconnect, TCP port 8181.
  - Mode 1 (`103..204`): VL53L0X Time-of-Flight Live Diagnostics (`TEST_MODE_TOF_DIAG`).
  - Mode 2 (`205..306`): BNO055 9-DOF IMU Live Diagnostics (`TEST_MODE_IMU_DIAG`).
  - Mode 3 (`307..408`): PMW3901 Optical Flow & 15.0 cm Shuttle Demo (`TEST_MODE_FLOW_DIAG`).
    - SW1: Runs 15.0 cm closed-loop shuttle (12,000 counts fwd -> 1.0s pause -> reverse debt repayment back to exact origin).
  - Mode 4 (`409..510`): Multi-Stage IR Sensor Line Calibration (`TEST_MODE_IR_CAL`).
    - SW1: Stage 1 Ambient -> Stage 2 Black -> Stage 3 White -> Live position tracking (Center/Left/Right/Gray).
  - Mode 5 (`511..612`): 3-Speed Motor Trim Suite (`TEST_MODE_MOTOR_SUITE`).
    - SW1: Vmin discovery -> 360° scan & clear corridor align -> fast 7cm/18cm trim -> medium 18cm trim -> slow 18cm trim -> commits all 3-speed trims to FRAM.
    - SW2: Emergency Stop.
  - Mode 6 (`613..714`): Floor-Adaptive 90°/180° Precision Turn Calibration (`TEST_MODE_TURN_CAL`).
    - SW1: Alternating 90° pivots, self-tuning deceleration lead angle to adapt across hardwood, yoga mat, whiteboard, and tile.
    - SW2: Emergency Stop.
  - Mode 7 (`715..816`): Precision Slalom Multi-Sensor Navigator (`TEST_MODE_SLALOM`).
    - SW1: Autonomous navigation with ToF obstacle detour, Optical Flow odometry, BNO055 heading lock, and IR boundary guards.
    - SW2: Emergency Stop.
  - Mode 8 (`817..918`): System Status & Power Hub (`TEST_MODE_SYS_STATUS`).
    - Live battery voltage (`VBAT: x.xxV`), Wi-Fi IP address, and sensor health flags.
  - Mode 9 (`919..1023`, fully clockwise): 15-Second Roomba & Real-Time 10 Hz Wi-Fi Vector Map (`TEST_MODE_ROOMBA_MAP`).
    - SW1: 15-second vacuum behavior with 10 Hz telemetry streamed over TCP 8181 and backchannel UART (`#MAP,T=%d,X=%d,Y=%d,H=%d,EV=%d\r\n`). Visualizer in `roomba_map_visualizer.py`.
    - SW2: Emergency Stop.
- **Memory Footprint:** 29,262 bytes FRAM used (out of 32,640 bytes); 3,378 bytes free headroom; 1,637 bytes RAM used (out of 4,096 bytes).
- **LCD Feedback During Operations:** `Cal_Process_Display()` renders live telemetry:
  - Line 1: State name (`SHTL FWD`, `SUT VMIN L`, `ADAPT TURN`, `SLALOM`, `ROOMBA MAP`).
  - Line 2: Live IMU heading `HDG: xxxxD`.
  - Line 3: Live secondary telemetry (`ERR`, `DRF`, `X: +xxxx`, `BUMP: xxxx`).
  - Line 4: Live tertiary telemetry (`DAC`, `Y: +xxxx`, `WIFI 10HZ`).
- **Sensors & Speed Architecture:** BNO055, VL53L0X, and PMW3901 are active on shared bit-bang I2C bus (`P2.0`/`P3.4`). Timer B3 PWM is strictly 100% minus trim. Speed is strictly governed by SAC3 DAC motor rail voltage. LCD backlight runs on TB3.1 PWM at 25% duty cycle to conserve battery power.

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
- **ToF Rangefinder Empirical Curve (SOLVED):** Verified flat $+6\text{ mm}$ systematic offset across $14.6\text{ cm} - 56.2\text{ cm}$. Embedded in firmware as `DEFAULT_TOF_OFFSET_MM = 6` with FRAM persistence.
- **Optical Flow Surface Scaling (SOLVED):** Discovered `800 counts/cm` ($R^2 = 0.9527$) on low-pile carpet via 4-step ladder back-off. Embedded in firmware as `DEFAULT_FLOW_COUNTS_PER_CM = 800` with FRAM persistence.
- **ToF Reflection & Outlier Filtering:** Optical reflections off glossy surfaces or deep voids produce out-of-range readings. Handled by explicit bounds checks (`raw_dist >= 2000` / `8190mm` indicates clear path).

### 9.2 Kinematic & Speed Profile Tuning
- **Dynamic Vmin Storage in FRAM:** Currently, $V_{min}$ is discovered in RAM. Storing the left and right breakaway DAC counts into non-volatile FRAM (`#pragma PERSISTENT`) would allow instant breakaway starts without recalibrating every boot.
- **Closed-Loop Speed Maintenance:** Because battery voltage sags over time, low-speed DAC voltage drops. Use the battery ADC (`V_BAT`) and BNO055 accelerometer/gyro readings to adjust the DAC target dynamically to maintain constant linear velocity.

### 9.3 Command Parser Robustness
- **Payload Framing:** Current parser in `serial.c` handles raw byte streams. Migrating toward explicit delimiter-framed packets with length checks will prevent any edge-case command desynchronization.
- **Bidirectional Telemetry Feedback:** After executing `^1234C` or motion pulses, stream completion and obstacle event JSON back over TCP socket `8181` so the client UI has instant status feedback.

