---
name: i2c-sensor-bringup
description: Complete field-tested runbook, diagnostic commands, toolchain workflows, oscilloscope trace signatures, and hardware debugging history for I2C sensors (BNO055, VL53L0X, XIAO Optical Flow) on MSP430FR2355.
---

# I2C Sensor Hardware Bringup & Diagnostic Runbook

Authoritative reference and historical log of all hardware diagnostic procedures, CLI toolchain commands, electrical bugs found, and ongoing sensor fixes for the NCSU ECE 306 MSP430FR2355 robot car.

---

## 1. Toolchain & CLI Commands (macOS Environment)

### 1.1 Building the Firmware
> [!WARNING]
> Do NOT use macOS system `/usr/bin/make`! macOS ships with GNU Make 3.81, which fails with `invalid option -- O` on Code Composer Studio v12+ generated makefiles. Always use TI's bundled `gmake`.

```bash
# Clean release build
/Applications/ti/ccs1281/ccs/utils/bin/gmake -C ProjectFiles/Release all
```

### 1.2 Flashing the MSP430 via DSLite
```bash
/Applications/ti/ccs1281/ccs/ccs_base/DebugServer/bin/DSLite load \
  --config="/Users/ajbianchi/Documents/ECE306/ESP32/IOT_Program_compiled/IOT Program Compiled/targetConfigs/MSP430FR2355.ccxml" \
  "/Users/ajbianchi/Documents/ECE306/ProjectFiles/Release/ProjectFiles.out"
```
*Note:* Always wait for `DSLite` to complete (`Success`) before opening the serial port; accessing `/dev/cu.usbmodem1103` while DSLite runs causes corrupted transfers or port lockups.

### 1.3 Flashing Seeed Studio XIAO SAMD21 (Arduino CLI)
```bash
/Applications/Arduino\ IDE.app/Contents/Resources/app/lib/backend/resources/arduino-cli upload \
  -p /dev/cu.usbmodem101 \
  --fqbn Seeeduino:samd:seeed_XIAO_m0 \
  Arduino_Bridge/XIAO_PMW3901_I2C_Bridge
```
*(If the port does not appear, enter bootloader mode by briefly shorting/double-tapping the RST pads on the underside of the XIAO).*

### 1.4 Live USB Serial Diagnostics (115200 Baud)
The MSP430 USB backchannel UART appears on macOS as `/dev/cu.usbmodem1103` (or check `ls -la /dev/cu.usbmodem*`).
XIAO Optical Flow USB port: `/dev/cu.usbmodem101` or `/dev/cu.usbmodem1101`.

Diagnostic commands implemented in `ProjectFiles/Code/serial.c` (`Process_UCA1_Command`):

| Command Sent over Serial | Description & Output |
| :--- | :--- |
| `^P\r\n` | **Power & ADC Telemetry:** Returns `VBAT` (hundredths, e.g. `02A6` = 6.78V), `V33`, `V50`, `A1`, `A4`, and `THM` (thumbwheel ADC). |
| `^D\r\n` | **Sensor & LCD Diagnostic Dump:** Probes I2C pin states (`SDA:xx SCL:xx`), queries BNO055 heading/yaw, VL53L0X distance, optical flow odometry, and returns current 4-line LCD text. |
| `^G\r\n` | **Bus Recovery & Unstick Probe:** Executes 9-clock recovery sequence on SCL, tests pin release, and attempts single-shot reads. |
| `^X\r\n` | **Direct XIAO 0x30 Bus Transaction:** Performs isolated Write probe (`0x60`) and Read packet (`0x61`) to test the SAMD21 bridge. |
| `^M\r\n` | **Multi-pair I2C Pin Diagnostic Scan:** Tests 10 port/pin combinations to discover which physical pins slaves respond on. |
| `^R\r\n` | **Reinitialize All Sensors:** Runs `Init_I2C_BitBang()`, `Init_BNO055()`, `Init_VL53L0X()`, `Init_Flow_Sensor()`. |

**Quick Python One-Liner to Poll Diagnostics:**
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

## 2. Electrical Pinout & Physical Connections

### 2.1 Actual I2C Pin Mapping on Robot Board
*Note: Early documentation had SCL on P2.2 and SDA on P3.0. In the actual hardware and working codebase:*
- **SDA (Data):** `P2.0` (`SLOW_CLK` / right header pad)
- **SCL (Clock):** `P3.4` (`SMCLK` / `J16` Pin 1 header)
- `P2.2` is physically the `IR_LED` emitter drive (must NOT be used for I2C).
- `P3.0` is physically `TEST_PROBE` (oscilloscope loop test point).

### 2.2 Connected I2C Devices & Addresses (All 3 Fully Operational)
| Device | 7-bit Address | 8-bit Write | 8-bit Read | ID Register / Response | Working State |
| :--- | :---: | :---: | :---: | :---: | :--- |
| **BNO055 IMU** | `0x28` | `0x50` | `0x51` | Reg `0x00` == `0xA0` | NDOF mode (`0x08`), live yaw/heading |
| **VL53L0X ToF** | `0x29` | `0x52` | `0x53` | Reg `0xC0` == `0xEE` | Continuous ranging, mm accuracy |
| **Seeed XIAO SAMD21** | `0x30` | `0x60` | `0x61` | 4-byte stream | Live XY optical flow odometry |

### 2.3 XIAO SAMD21 Pin Connections
- **Pin 4 (`D4` / `PA08`):** Hardware **SDA** $\rightarrow$ Connected to MSP430 `P2.0` & BNO055 SDA.
- **Pin 5 (`D5` / `PA09`):** Hardware **SCL** $\rightarrow$ Connected to MSP430 `P3.4` & BNO055 SCL.
- **Pin 0 (`D0`):** Software virtual ground for PMW3901 breakout (`pinMode(0, OUTPUT); digitalWrite(0, LOW)`).
- **5V (`VIN` pin):** Solder-jumpered to `+5V` (`J5` Pin 2).
- **SPI to PMW3901:** `D8` = SCLK, `D10` = MOSI, `D9` = MISO, `D7` = CS, `D2` = RST.

---

## 3. History of Bugs, Root Causes & Fixes Applied

### 3.1 XIAO SAMD21 Power & Undervoltage Brownout
- **Issue:** XIAO's `5V` (`VIN`) pin was originally wired to `J5` `3.3V`.
- **Root Cause:** XIAO's `5V` pin feeds a Schottky protection diode (`~0.4V` drop) + 3.3V LDO (`~0.25V` drop). Supplying 3.3V resulted in `< 2.7V` on the SAMD21 MCU, causing it to brown out and permanently latch its SERCOM I2C peripheral with `SDA` (`D4`) held LOW (`0V`).
- **Fix:** The XIAO VCC wire was cut and connected to `+5V` (`J5` Pin 2).
- **Caution:** If the XIAO's VCC is ever disconnected while GND, SDA, and SCL remain wired, the unpowered SAMD21's internal ESD protection diodes conduct, clamping BOTH `SDA` and `SCL` to `~0.5V`!

### 3.2 User Startup Sequence: "USB First, Then Batteries ON"
- **Behavior:** The user connects USB to their Mac first (which powers the eZ-FET emulator and MSP430 logic at 3.3V), and then turns the car battery switch ON (which powers the 5V rail and motor rails).
- **The Pitfall:** While USB is plugged in but the battery is OFF, the 5V rail is `0V`, meaning the XIAO SAMD21 is unpowered.
- **Fix Applied:** In `test_modes.c`, `sensors_power_ready()` was introduced. The MSP430 checks `bat_voltage_hundredths >= 500` (5.00V) and waits for a 1.0-second stable debounce window before initiating I2C bus transactions.

### 3.3 Slave Lockup Caused by "Bus Arbitration" Abort in Single-Master Driver
- **Bug in `bno055.c` (`I2C_Write_Byte`):**
  Premature abort on SDA low check caused incomplete byte transfers.
- **Fix Applied:** Removed premature abort. `I2C_Write_Byte()` always completes all 8 data clocks + 1 ACK clock.

### 3.4 Interrupt Jitter on Bit-Banged I2C Timing
- **Bug:** `ADC_ISR` and timer ISRs preempted I2C bit loops.
- **Fix Applied:** Every I2C transaction is wrapped with `__bic_SR_register(GIE)` / `__bis_SR_register(GIE)` for atomic bus timing.

### 3.5 Soft-Start DAC Ramp Disabling DAC_ENB
- **Bug:** The 5ms timer interrupt DAC soft-start sequence cleared `DAC_ENB` (`P2.5`) on completion.
- **Fix Applied:** Fixed mask so `P2OUT |= DAC_ENB;` remains asserted after the soft-start ramp completes.

### 3.6 SAMD21 SERCOM Slave Freeze on Bus Probes (`Wire.onReceive`)
- **Bug:** The XIAO SAMD21 Arduino bridge sketch only registered `Wire.onRequest(requestEvent)`. When the MSP430 probed address `0x30` or issued a write byte (`0x60`), the SAMD21's SERCOM slave entered an unhandled write state, hanging the peripheral and clamping `SDA` to `0V`.
- **Fix Applied:** Added `Wire.onReceive(receiveEvent)` to `XIAO_PMW3901_I2C_Bridge.ino` which drains incoming bytes with `while (Wire.available()) Wire.read();`.

### 3.7 Inverted SDA / SCL Pinout on XIAO
- **Bug:** BNO055 and VL53L0X worked, but Optical Flow always reported `NO SENSOR`. Multi-pair scanner (`^M`) showed the XIAO responded on swapped polarity (`[P3.4=SDA, P2.0=SCL]`).
- **Root Cause:** Multimeter continuity confirmed BNO055 SDA was connected to XIAO Pin 5 (`D5` / SCL) and SCL was connected to Pin 4 (`D4` / SDA).
- **Fix Applied:** User swapped the two wires. BNO055 SDA connects to XIAO Pin 4 (SDA), and BNO055 SCL connects to XIAO Pin 5 (SCL).

### 3.8 Optical Flow Sensor Grounding via Pin 0
- **Observation:** The PMW3901 breakout red LED only lights up when XIAO is running firmware.
- **Root Cause:** Ground for the PMW3901 is wired to XIAO Pin 0 (`D0`), which is driven LOW by firmware as a virtual ground. When the XIAO is in bootloader mode or unpowered, Pin 0 is high-impedance.
- **Resolution:** Initialized immediately in `setup()`. Once the SAMD21 boots, Pin 0 is driven LOW and the sensor operates continuously.
