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
