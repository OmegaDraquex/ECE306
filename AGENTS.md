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
  - *Physical Mounting & Lever-Arm Compensation:* Mounted ~3/4 back toward the rear and **`~7.5 cm` (`~1 in` outside chassis edge) to the LEFT** of the axle centerline (`0.1309 cm/deg` = `(d_hdg * cpc * 1072) >> 13`). Clockwise rotation (`+d_hdg`) sweeps the left sensor forward (`+Y`), so both Wi-Fi odometry (`IoT_Update_Flow_Odometry`) and the open-loop Motor Calibration Suite (`Cal_Get_Suite_Linear_Flow_Y`) subtract this rotational arc using BNO055 $\Delta\theta$.
  - *Trust Level:* **CALIBRATED FOR LINEAR TRANSLATION**:
    - Empirically discovered scale factor on low-pile carpet: **`42 counts/cm`** (`DEFAULT_FLOW_COUNTS_PER_CM = 42`, ~`4.2 counts/mm`).
    - Distance conversion (after rotational lever-arm removal):
      $$\text{Distance (cm)} = \frac{|\Delta Y_{\text{net}}|}{42}$$
    - Rotation: Pure in-place pivots disable XY integration and subtract rotational lever-arm sweep on sweeping curves.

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

### 3.4 LCD Backlight Smart Auto-Off Power Policy (`P6.0` / Timer B3.1)
- **Pin & Timer:** `P6.0` connects to DOGS104 LCD backlight, multiplexed with `TB3.1` at 8 kHz (shared with Timer B3 motor carrier).
- **Power Conservation (5.0s Auto-Off):** Active level is **25%** (`TB3CCR1 = LCD_BACKLITE_DIM = 250`). `Timer0_B0_ISR` decrements `backlight_timer_ticks` every 5 ms and sets `TB3CCR1 = LCD_BACKLITE_OFF` (0) after 5.0 seconds (`LCD_BACKLITE_TIMEOUT_TICKS = 1000`).
- **Wakeup Triggers (`Display_Trigger_Backlight()`):** Re-enables `LCD_BACKLITE_DIM` and resets the 1000-tick countdown on boot, SW1/SW2 presses, thumbwheel mode changes, `Ensure_LCD_Big_Mid()`/`4Line` transitions, valid Wi-Fi IP updates/commands, and calibration `*_DONE` completion states.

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
- **Standard Motion Command:** `^1234<Dir><4digits>` (e.g., `^1234F0002` = Forward 2.0s, `^1234R0090` = Turn Right 90°, `^1234D0030` = Forward exact 30 cm via optical flow).
- **Continuous Cadence Arcade Drive:** `^1234G<T><S><Tier><0>` where `T` (`1..9`, centered at `'5'`) is throttle `[-4..+4]`, `S` (`1..9`, centered at `'5'`) is steering `[-4..+4]`, and `Tier` (`0..3`) caps max SAC3 DAC tier. Magnitude scales SAC3 DAC proportionally (`Cal_Get_Arcade_DAC`), active wheels always run at `PWM_FULL - trim`, arcs gate the inside wheel with 4-phase `WHEEL_OFF` cadence (no low-PWM motor choking), straight `G` holds 9-DOF heading lock (`Cal_Drive_Arcade_Locked`), and forward driving (`F`, `D`, forward `G`) stops automatically on 2 consecutive valid VL53L0X obstacle reads `<= 55 mm`.
- **Emergency Stop:** `^1234S0000` (instantly cuts PWM to 0, sets DAC to 2725 brake, and purges all queues).
- **Master Autonomous Calibration:** `^1234C0000` (or `^C` on backchannel UART):
  - Purges all queued motion commands.
  - Initiates the autonomous clearance sweep and alignment sequence.
- **Parser Traps:**
  - Pointer advancement on 10-char commands must consume the full length (`p += 6 + IOT_CMD_PIN_LEN = 10`), not 6 characters. Advancing by only 6 characters leaves trailing `0000` in the buffer, which corrupts subsequent commands.
  - In `Process_Serial_IO`, incoming bytes must be checked immediately for `^1234C` and `^1234S` so emergency stops and calibration triggers execute even if no trailing newline was sent.

---

## 5. Unified Vmin-Anchored Motion, Closed-Loop Steering & Safety Architecture

Implemented in `ProjectFiles/Code/calibration.c` (`calibration.h`) and shared by `serial.c`, `sensor.c`, and `test_modes.c`.

### 5.1 Unified Speed Tier & Uneven L/R Suspension Compensation
- **No Arbitrary DAC Magic Numbers:** Never hardcode `1800` / `2050` / `1400` in motion state machines. All driving and turning DAC targets derive dynamically from FRAM-persisted `Vmin` via `Cal_Get_Vmin_Effective()` and `Cal_Get_Speed_DAC(Cal_Speed_Tier_t tier)`.
- **Rigid Chassis Suspension Rule:** Because the chassis lacks independent L/R suspension, one drive wheel often carries less normal force and stalls earlier than the other. `Cal_Get_Vmin_Effective()` returns `min(car_cal.dac_vmin_left, car_cal.dac_vmin_right)` (the **stronger/higher voltage** of the two wheels, lower DAC count), guaranteeing both motors overcome static friction reliably on uneven floors:
  - `SPEED_TIER_CRAWL`: `vmin_eff - 120` (clamped `[1600, 1980]`) — overcome rear plastic caster & wheel stiction during turn micro-corrections.
  - `SPEED_TIER_SLOW`: `vmin_eff - 150` (clamped `[1550, 1950]`) — precision decel / reverse back-off.
  - `SPEED_TIER_MED`: `vmin_eff - 250` (clamped `[1400, 1850]`) — default Wi-Fi & navigator cruise.
  - `SPEED_TIER_FAST`: `vmin_eff - 350` (clamped `[1250, 1700]`) — Roomba / fast straight legs (respecting ~6.2V booster cap).

### 5.2 9-DOF Closed-Loop Straight Drive vs. Motor Calibration Suite Exemption
- **`Cal_Drive_Straight_Locked(tier, target_heading, cur_heading, yaw_rate, is_forward)`:** Active in **ALL** straight driving modes (`Shuttle` Fwd & Rev, `Slalom` Fwd & Rev, `Roomba` Fwd & Rev, and Wi-Fi `^1234F`/`^1234B`). Sets `Set_DAC_Target(Cal_Get_Speed_DAC(tier))`, applies calibrated feedforward `Cal_Get_Tier_Trim()`, and layers BNO055 heading PI + gyro yaw-rate D damping (inverting correction sign automatically when `is_forward == FALSE`).
- **`Cal_Drive_Straight_OpenLoop(tier, is_forward)`:** Used **strictly** inside the Motor Calibration Suite (`CAL_STATE_SUITE_*`) forward/reverse trim discovery legs so 9-DOF feedback never masks raw wheel/chassis skew while measuring motor trim offsets.
- **Start-Heading Motor Suite (No 360° Scan):** `CAL_STATE_SUITE_INIT` captures `suite_start_heading`, runs Left/Right `Vmin` breakaway discovery (`current_dac <= 2400`, `|yaw_rate| >= 4 dps` for 2 samples, 500 ms settle), aligns **back to `suite_start_heading`** via `Cal_Turn_Start`/`Cal_Turn_Step`, checks non-blocking VL53L0X forward clearance (`< 220 mm` aborts cleanly, whereas `8190 mm` / `VL53L0X_RANGE_OUT_OF_BOUNDS` is treated as open clear room), runs 3-speed open-loop trims, and persists to FRAM (`0xA55A` magic + `dac_vmin_*`/`trim_*` bounds validation in `Init_Vehicle_Calibration()`).

### 5.3 2-Phase Self-Correcting Precision Turns (`Cal_Turn_Start` / `Cal_Turn_Step`)
- **Delta Ticks Contract:** `Cal_Turn_Step(s, heading, yaw_rate, delta_ticks)` expects **incremental ticks since the prior call** (e.g., `1U` in 5 ms `Run_Calibration_Tick()`, `elapsed` in `Run_Project_9()`), NOT cumulative timers.
- **Phase Flow:**
  1. `TURN_PHASE_SPIN`: Decelerates from `SPEED_TIER_MED` -> `SLOW` (inside `turn_decel_deg`) -> `CRAWL` (rear caster friction compensation) with dynamic yaw-rate lead trigger (`2 + (abs_yaw >> 5)` deg).
  2. `TURN_PHASE_SNUB`: Fires a brief counter-torque pulse (`CRAWL` DAC, 2–4 ticks) to arrest rotational inertia.
  3. `TURN_PHASE_SETTLE`: Waits 100 ms (`TURN_SETTLE_TICKS = 20`) with motors off (`DAC_BRAKE_VALUE`), recording `first_settle_err` on the first settle.
  4. `TURN_PHASE_CORRECT`: If `|err| > TURN_SETTLE_TOL_DEG` (`2` deg), performs up to `TURN_MAX_CORR_ATTEMPTS` (`2`) closed-loop `SPEED_TIER_CRAWL` micro-correction pulses (capped at 300 ms each) to eliminate overshoot/undershoot on worn rear casters.

### 5.4 Standardized 1.5s Pre-Start Delays & Non-Locking Mode Exits
- **Hands-Off Pre-Start (`CAL_STATE_PRE_START_DELAY`, `300` ticks = 1.5s):** Modes 3, 5, 6, 7, and 9 hold all motors off (`DAC_BRAKE_VALUE`), display `WAIT x.xs` / `HANDS OFF` / `SW2: ABORT`, and start cleanly only after 1.5s.
- **Mode 4 IR Calibration Delay (`Request_IR_Calibration_Step_Delayed()`):** Waits 1.5s (`300` ticks) without touching emitters until capture fires, letting the user clear their hand before sampling ambient/black/white thresholds.
- **Instant Dial Dismissal:** `Run_Test_Modes()` checks thumbwheel dial movement **before** `Is_Calibration_Active()`, immediately cancelling passive `*_DONE` holds (`Is_Calibration_Finished_Hold()`) or `CAL_STATE_PRE_START_DELAY` countdowns. Wi-Fi commands in `Run_Project_9()` likewise preempt passive `*_DONE` holds once finished.

---

## 6. Optical Flow 8-Byte Health, Non-Blocking ToF & Timing Budget

Implemented in `ProjectFiles/Code/optical_flow.c` (`optical_flow.h`), `vl53l0x.c`, and `Arduino_Bridge/XIAO_PMW3901_I2C_Bridge/`.

- **8-Byte XIAO I2C Frame (`0x30`):** `[dX_H, dX_L, dY_H, dY_L, SQUAL, health_flags, shutter_H, shutter_L]`. `health_flags` bit `0x01` confirms live PMW3901 SPI PID (`0x49`) readback on the SAMD21 bridge; bit `0x02` indicates `SQUAL >= 20`. **Important:** Flash `Arduino_Bridge/XIAO_PMW3901_I2C_Bridge` via `arduino-cli` after firmware updates.
- **Composite Health Classifier (`Flow_Get_Health()`):** Classifies `FLOW_HEALTH_DISCONN`, `FLOW_HEALTH_SPI_ERR`, `FLOW_HEALTH_DRIFT` (`> 3` spurious counts while stationary), `FLOW_HEALTH_STALL` ($\ge 5$ consecutive polls with `0` movement during **linear** driving; in-place spins `left_bridge_dir != right_bridge_dir` are exempt), `FLOW_HEALTH_LOW_QUAL` (`SQUAL < 20`), or `FLOW_HEALTH_OK`. `Flow_Reset_Origin()` clears latched drift/stall flags along with accumulators.
- **Zero-Blocking Polling & Timing Discipline:**
  - `VL53L0X_Poll_Distance_mm(&fresh)` replaces busy waits with async register status checks (`0x13` ready bit) and cached distance fallback.
  - `Run_Calibration_Tick()` polls BNO055 at **100 Hz** (every 10 ms) in active motion/turns and downshifts to **10 Hz** (100 ms) during waits/holds. `Cal_Accessed_I2C_This_Tick()` prevents duplicate `Ensure_Sensors_Initialized()` I2C probes on the same tick.
  - All hot math (`TICKS_5MS_TO_TENTHS`, `Flow_Accum_To_Cm`, `HEXtoBCD` / `Format_Battery_Line`) avoids runtime `%` and `/` on MSP430.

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
- **Sensors & Speed Architecture:** BNO055, VL53L0X (non-blocking async ranging), and XIAO PMW3901 (8-byte SPI/SQUAL/drift/stall health packet) stay initialized across all modes; Wi-Fi `Run_Project_9()` executes in the background across all modes. Timer B3 PWM is strictly 100% minus feedforward trim + 9-DOF PID steering lock (`Cal_Drive_Straight_Locked`), while speed is 100% governed by `Vmin`-anchored SAC3 DAC tiers. LCD backlight (`TB3.1` at 25% duty) auto-dims to 0% after 5.0s idle and wakes on buttons, dial turns, `BigMid` swaps, Wi-Fi events, and completion holds.

### 8.2 Host Verification Suite (`run_tests.ps1`)
Run the 114-test desktop GCC hardware-emulation verification suite (PID math, sensor/BCD/MPY32, H-bridge dead-time & unified DAC/trim tiers, 8-byte flow & async ToF I2C mocks, 10-mode FSM & backlight lifecycle, ESP32/UART parser & 9-DOF Wi-Fi turns/straight lock, calibration/FRAM persistence, and 25 multi-module edge-case integration tests):
```powershell
powershell -ExecutionPolicy Bypass -File .\run_tests.ps1
```

### 8.3 Hardware Testing & Flashing Procedure (macOS)
1. **Build MSP430 Firmware:**
   ```bash
   /Applications/ti/ccs1281/ccs/utils/bin/gmake -C ProjectFiles/Release all
   ```
2. **Flash MSP430 via DSLite:**
   ```bash
   /Applications/ti/ccs1281/ccs/ccs_base/DebugServer/bin/DSLite load \
     --config="/Users/ajbianchi/Documents/ECE306/ESP32/IOT_Program_compiled/IOT Program Compiled/targetConfigs/MSP430FR2355.ccxml" \
     "/Users/ajbianchi/Documents/ECE306/ProjectFiles/Release/ProjectFiles.out"
   ```
3. **Flash Seeed XIAO SAMD21 Optical Flow Bridge (8-Byte Health Firmware):**
   ```bash
   /Applications/Arduino\ IDE.app/Contents/Resources/app/lib/backend/resources/arduino-cli upload \
     -p /dev/cu.usbmodem101 --fqbn Seeeduino:samd:seeed_XIAO_m0 \
     Arduino_Bridge/XIAO_PMW3901_I2C_Bridge
   ```
4. **Power Cycle:** Turn battery switch OFF (2s) then ON so LT1935 5V rail powers I2C sensors cleanly after USB insertion.
5. **Floor Execution:** Select Mode 5 (`SUITE`) -> press SW1 (hands off for 1.5s countdown) to calibrate FRAM `Vmin` & 3-speed trims along your starting corridor, then Mode 6 (`ADAPT TURN`) -> SW1 to tune `turn_decel_deg` for the floor surface.

---

## 9. Solved Architecture Items & Remaining Mechanical Notes

### 9.1 Implemented & Verified Solutions
- **FRAM Vmin + 3-Speed Trim + Bounds Validation (`SOLVED`):** Persisted in FRAM (`#pragma PERSISTENT(fram_cal)`, `0xA55A` magic) with strict bounds checks on `dac_vmin_*`, `trim_*`, `flow_counts_per_cm`, `tof_offset_mm`, and `turn_decel_deg`.
- **Self-Correcting Precision Turns (`SOLVED`):** `Cal_Turn_Step()` performs predictive lead braking, counter-torque snub, 100 ms settle, and up to 2 `SPEED_TIER_CRAWL` micro-corrections across overshoot/undershoot and 0°/360° wraparound boundaries.
- **Universal 9-DOF Straight Lock + Always-On Wi-Fi/Sensors (`SOLVED`):** All straight drives outside Motor Suite calibration legs use `Cal_Drive_Straight_Locked()`, while `Run_Project_9()` and background sensor health polling stay alive in every thumbwheel mode.
- **Smart Power & Latency Budget (`SOLVED`):** 5.0s auto-off LCD backlight (`TB3.1`), non-blocking async VL53L0X ranging, 100 Hz / 10 Hz dynamic BNO055 polling, zero runtime `%`/`/`, and zero `__delay_cycles` in motion loops.

### 9.2 Physical Hardware Mitigations & Future Upgrades
- **Uneven L/R Wheel Normal Force (Rigid Suspension):** Compensated in software via `Cal_Get_Vmin_Effective()` (`min(vmin_l, vmin_r)`) + speed-tiered trims + 9-DOF closed-loop steering; adding compliant springs/Shims or mass balancing helps equalize physical traction.
- **High-Friction Worn Rear Plastic Caster:** Compensated via `Vmin`-anchored `SPEED_TIER_CRAWL` pulses and closed-loop post-snub micro-correction; replacing the plastic skid with a clean ball transfer caster reduces stiction variance.

