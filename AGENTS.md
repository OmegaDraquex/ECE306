# ECE 306 Robot Car Project - Agent Operational Guide

This document teaches any AI agent working on this codebase the exact CLI commands, hardware wiring reality, power sequencing rules, debugging history, and current status of the MSP430FR2355 robot car project.

---

## 1. Toolchain & Command Quick Reference (macOS)

### 1.1 Building Firmware
> **NEVER** run `/usr/bin/make` on macOS (Make 3.81 fails with `invalid option -- O` on CCS makefiles). Always use TI's bundled `gmake`:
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
*Note:* Always let DSLite exit completely before opening the serial port. Accessing the serial port while DSLite is running can cause port lockups.

### 1.3 Flashing Seeed Studio XIAO SAMD21 (Arduino CLI)
```bash
/Applications/Arduino\ IDE.app/Contents/Resources/app/lib/backend/resources/arduino-cli upload \
  -p /dev/cu.usbmodem101 \
  --fqbn Seeeduino:samd:seeed_XIAO_m0 \
  Arduino_Bridge/XIAO_PMW3901_I2C_Bridge
```
*(If the port does not appear, enter bootloader mode by briefly shorting/double-tapping the RST pads on the underside of the XIAO).*

### 1.4 Serial Telemetry & Diagnostics (115200 Baud)
MSP430 backchannel UART port: `/dev/cu.usbmodem1103` (or check `ls /dev/cu.usbmodem*`).
XIAO Optical Flow USB port: `/dev/cu.usbmodem101` or `/dev/cu.usbmodem1101`.

Diagnostic commands implemented in `ProjectFiles/Code/serial.c` (`Process_UCA1_Command`):
- `^P\r\n` : Power telemetry (`VBAT`, `V33`, `V50`, `A1`, `A4`, `THM` thumbwheel).
- `^D\r\n` : I2C bus pin states (`SDA:xx SCL:xx`), sensor query results, LCD 4-line text dump.
- `^G\r\n` : SCL bus recovery clocking routine and unstick probe.
- `^X\r\n` : Isolated transaction test to XIAO SAMD21 (`0x30`).
- `^M\r\n` : Multi-pair I2C pin diagnostic scan across port combinations.
- `^R\r\n` : Reinitialize all sensors (`Init_I2C_BitBang()`, `Init_BNO055()`, `Init_VL53L0X()`, `Init_Flow_Sensor()`).

**One-liner to inspect live status:**
```bash
python3 -c '
import serial, time
s = serial.Serial("/dev/cu.usbmodem1103", 115200, timeout=1.0)
time.sleep(0.1)
s.reset_input_buffer()
s.write(b"^D\r\n")
time.sleep(0.5)
print(s.read_all().decode("ascii", errors="replace"))
s.close()
'
```

---

## 2. Hardware Environment & Verified Wiring Reality

### 2.1 Power Sequencing
1. **The User's Power Sequence:** The user plugs in USB first, and then turns the car battery switch ON.
2. **Consequence:** At initial USB insertion, the 5V rail is `0V` and sensors are unpowered.
3. **Firmware Guard:** Sensor transactions are gated by `sensors_power_ready()` (requiring `bat_voltage_hundredths >= 500` for >1.0s) to prevent bus lockups during boot.
4. **Physical Constraint:** All sensors are soldered to headers. The user stated: *"everything is soldered so the less cutting I have to do, the better"*. Avoid requesting hardware rewiring/cutting unless physically impossible otherwise.

### 2.2 Actual I2C Pinout on MSP430FR2355
- **SDA (Data):** `P2.0` (`SLOW_CLK`, J1 Pin 10). (Do NOT use `P2.2`, which is `IR_LED`).
- **SCL (Clock):** `P3.4` (`SMCLK`, J16 Pin 1). (Do NOT use `P3.0`, which is `TEST_PROBE`).
- Driver is bit-banged open-drain in `bno055.c`:
  - LOW = `P2DIR |= SLOW_CLK; P2OUT &= ~SLOW_CLK;`
  - HIGH (float) = `P2DIR &= ~SLOW_CLK;` (relies on pull-up resistors).

### 2.3 Connected Sensors, Addresses & Verified Status
All 3 optional sensors are verified fully working simultaneously on the single shared I2C bus:
- **BNO055 9-DOF IMU:** `0x28` (Write `0x50`, Read `0x51`). Chip ID: `0xA0`. Operating Mode: `0x08` (NDOF).
- **VL53L0X ToF Distance:** `0x29` (Write `0x52`, Read `0x53`). Model ID: `0xEE`.
- **Seeed XIAO SAMD21 (PMW3901 Bridge):** `0x30` (Write `0x60`, Read `0x61`).
  - *Firmware:* `Arduino_Bridge/XIAO_PMW3901_I2C_Bridge/XIAO_PMW3901_I2C_Bridge.ino`.
  - Sends 4 bytes: `[dX_L, dX_H, dY_L, dY_H]` (signed 16-bit little-endian) and resets accumulators.
  - Implements both `Wire.onRequest(requestEvent)` AND `Wire.onReceive(receiveEvent)` to drain write/probe bytes.

### 2.4 XIAO SAMD21 Pinout & Wiring to MSP430 & PMW3901
- **XIAO Pin 4 (`D4` / `PA08`):** Hardware **SDA** $\rightarrow$ Connected to MSP430 `P2.0` & BNO055 SDA.
- **XIAO Pin 5 (`D5` / `PA09`):** Hardware **SCL** $\rightarrow$ Connected to MSP430 `P3.4` & BNO055 SCL.
- **XIAO Pin 0 (`D0`):** Software virtual ground for PMW3901 optical flow breakout (`pinMode(0, OUTPUT); digitalWrite(0, LOW)`).
- **XIAO 5V (`VIN` pin):** Solder-jumpered to `+5V` (`J5` Pin 2).
- **XIAO SPI to PMW3901:** `D8` = SCLK, `D10` = MOSI, `D9` = MISO, `D7` = CS, `D2` = RST.

---

## 3. History of Bugs Found & Final Fixes Applied

### 3.1 XIAO Undervoltage & ESD Clamping
- **Problem:** XIAO VIN (`5V` pin) was originally connected to `3.3V` from J5 header. Reverse polarity protection diode (`~0.4V`) + internal 3.3V LDO (`~0.25V`) dropped core voltage to `< 2.7V`, causing SAMD21 brownout and locking `SDA` permanently at 0V.
- **Fix:** User cut VCC wire from 3.3V and soldered it to `+5V` (`J5` Pin 2).
- **Trap Learned:** If XIAO VCC is unpowered while GND/SDA/SCL are connected, internal ESD protection diodes clamp BOTH `SDA` and `SCL` to ~0.5V.

### 3.2 Premature Single-Master "Arbitration" Bug
- **Problem:** `I2C_Write_Byte()` had an arbitration check `if (bit_one && !SDA_Read()) return FALSE;`. In single-master mode, bus rise time caused premature abort after 2 bits, leaving slave holding SDA low waiting for remaining clock pulses.
- **Fix:** Removed the abort; master always clocks all 9 bits.

### 3.3 Interrupt Preemption
- **Problem:** Timer/ADC ISRs preempted I2C bit-bang routines, causing erratic clock stretching.
- **Fix:** Atomic transactions using `__bic_SR_register(GIE)` / `__bis_SR_register(GIE)`.

### 3.4 Soft-Start DAC Ramp Disabling DAC_ENB
- **Problem:** In `interrupts_timers.c`, the 5ms timer interrupt DAC soft-start sequence cleared `DAC_ENB` (`P2.5`) on completion, turning off the DAC and sensor reference rail.
- **Fix:** Corrected the mask so `P2OUT |= DAC_ENB;` remains asserted after the soft-start ramp completes.

### 3.5 SAMD21 SERCOM Slave Freeze on Bus Probes (`Wire.onReceive`)
- **Problem:** When the MSP430 probed the I2C bus or addressed `0x30` with a Write bit (`0x60`), the SAMD21 SERCOM slave peripheral fired a write interrupt. Because the Arduino sketch only had `Wire.onRequest()`, the write condition was never cleared, locking the SERCOM hardware and clamping `SDA` permanently LOW.
- **Fix:** Implemented `Wire.onReceive(receiveEvent)` in `XIAO_PMW3901_I2C_Bridge.ino` which reads and flushes all incoming bytes (`while (Wire.available()) Wire.read();`), keeping the SERCOM peripheral clean.

### 3.6 Inverted Pin Continuity (SDA/SCL Swap on XIAO)
- **Problem:** The MSP430 multi-pair pin scan (`^M`) revealed BNO055 & VL53L0X responded on `[P2.0=SDA, P3.4=SCL]`, but the XIAO only responded when the bus was flipped to `[P3.4=SDA, P2.0=SCL]`.
- **Root Cause:** Multimeter continuity testing verified BNO055 SDA was wired to XIAO Pin 5 (`D5` / SCL) and BNO055 SCL was wired to XIAO Pin 4 (`D4` / SDA).
- **Fix:** Physically swapped the two wires. All 3 devices now share `P2.0` (SDA) and `P3.4` (SCL).

### 3.7 Optical Flow Sensor Virtual Ground Dependency
- **Problem:** PMW3901 red LED went out when XIAO was unprogrammed or in bootloader mode.
- **Root Cause:** Ground for the PMW3901 board is wired to XIAO Pin 0 (`D0`), which is driven LOW by software as a "virtual ground". When the SAMD21 is unpowered or in bootloader mode, Pin 0 floats, causing the sensor to lose ground.
- **Resolution:** Once firmware boots, Pin 0 is driven LOW immediately in `setup()`, powering the sensor.

---

## 4. Fundamental Motor Control Architecture & Rules

### 4.1 Strict Motor Speed & Steering Control Law
> **CARDINAL RULE:** PWM is strictly for steering trim only. Speed is governed 100% by the 12-bit Smart Analog Combo DAC (SAC3 / LT1935 rail voltage booster).
- **PWM Parameters (Timer B3):**
  - Frequency: 8 kHz (`PWM_PERIOD = 1000`).
  - Nominal Drive: 100% duty (`PWM_FULL = 1000`).
  - Steering Trim: Small subtraction on the faster wheel (`PWM_DRIVE_LEFT = PWM_FULL - LEFT_STRAIGHT_TRIM`, `PWM_DRIVE_RIGHT = PWM_FULL - RIGHT_STRAIGHT_TRIM`).
  - **NEVER** pass arbitrary duty cycles (e.g. `5000`, `16000`, `8000`) to `Move_Forward()`, `Spin_Clockwise()`, etc. Values $> 1000$ violate Timer B3 CCR limits and cause 100% PWM saturation.
- **Speed Control (SAC3 12-Bit DAC):**
  - Voltage is inversely related to DAC counts:
    - `2725` (`DAC_INIT_VALUE` / `DAC_BRAKE_VALUE`): ~2.0V (minimum rail voltage, brake / arrest).
    - `2550` (`Vmin` default): ~2.8V - 3.2V (gentle breakaway crawl speed).
    - `2400` (`DAC_CREEP_VALUE`): ~3.6V (slow approach).
    - `1800` (`DAC_CRUISE_VALUE`): ~4.9V (medium cruise).
    - `1200` (`DAC_TARGET_6V`): ~6.2V (fast speed limit).
  - Use `Set_DAC_Target(val)` to regulate physical car speed.

### 4.2 Minimum Breakaway Voltage ($V_{min}$)
- Because motors have static friction / stiction, discovering the exact DAC value where the motor breaks away from a dead stop is foundational.
- Ramp DAC count down from `2725` while monitoring BNO055 Z-axis gyro yaw rate. Breakaway is declared when $|\omega_z| \ge 2^\circ/\text{s}$.
- The discovered $V_{min}$ is then used directly as the analog rail voltage for slow 360° panoramic clearance scans and precision angle alignments.

---

## 5. Wireless IoT Operation & Autonomous Calibration Engine

### 5.1 ESP32-WROOM Wi-Fi & Station Mode
- ESP32 boots in pure Station Mode (`AT+CWMODE=1`). SoftAP `192.168.4.1` is disabled.
- Automatically joins home Wi-Fi (`groovy wifi` / `e235485511`) with a 15-second timeout, falling back to `ncsu` if unavailable.
- Once connected, ESP32 binds a TCP server on port `8181` (listening at `10.0.0.191:8181`).
- Background executive `Run_Project_9()` is invoked continuously across **all** thumbwheel modes (Mode 0 through Mode 5) so wireless commands and telemetry remain live regardless of which diagnostic screen is displayed on the LCD.

### 5.2 Command Format & Parsing Traps
- **Standard motion command:** `^1234<Dir><4digits>` (e.g. `^1234F0002` = Forward 2.0s).
- **Emergency Stop:** `^1234S0000` (instantly stops all motors, sets DAC to 2725 brake, and purges queues).
- **Master Autonomous Calibration:** `^1234C0000` (or `^C` on backchannel UART):
  - Purges any queued motion commands.
  - Executes table-safe $V_{min}$ discovery or smooth 360° panoramic clearance sweep.
  - Reads VL53L0X Time-of-Flight rangefinder (filtering valid readings between 120mm and 2500mm).
  - Aligns vehicle to the maximum clearance corridor using closed-loop BNO055 heading control ($\pm 3^\circ$ deadband with DAC creep deceleration).
  - Active safety: Refuses forward drive if obstacle $< 200\text{ mm}$ ahead; aborts immediately if distance drops below $150\text{ mm}$ during travel.
- **Trap Learned:** Pointer advancement on `^1234C0000` must consume the full 10 characters (`p += 6 + IOT_CMD_PIN_LEN`), not 6 characters, otherwise leftover trailing zeros corrupt the parser and accidentally trigger subsequent motion.

### 5.3 Optical Flow (PMW3901) Stabilization
- XIAO SAMD21 I2C bridge at address `0x30`.
- Stationary gating in `ProjectFiles/Code/optical_flow.c`: counts are only accumulated while motors are actively driven (`DAC_data < 2650` and H-bridge active).
- When motors halt, the final distance reading is frozen on the LCD for 3.0 seconds (600 ticks of 5ms), then auto-zeroes.
- If $>3$ counts arrive while the car is stationary, `flow_drift_error = TRUE` is flagged and `DRIFT ERR` is displayed on the screen.

