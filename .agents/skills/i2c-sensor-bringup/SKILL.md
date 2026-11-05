---
name: i2c-sensor-bringup
description: Field-tested electrical diagnostics, oscilloscope trace signatures, I2C bus recovery, and sensor runbook for BNO055 IMU, VL53L0X ToF, and Optical Flow on MSP430FR2355.
---

# I2C Sensor Hardware Bringup & Oscilloscope Diagnostic Guide

Authoritative field guide for bringing up, debugging, and probing optional I2C sensors on the MSP430FR2355 robot car.

---

## 1. Electrical Pinout & Hardware Bus Topology

The MSP430FR2355 communicates with all optional sensors via software bit-banged I2C (GPIO open-drain emulation with internal pull-up resistors):

- **SCL (Clock):** `P2.2` (routed to `SLOW_CLK` / header)
- **SDA (Data):** `P3.0` (routed to `SMCLK` / header)
- **Pull-ups:** MSP430 internal pull-ups enabled via `PxREN |= BITx; PxOUT |= BITx;`. External 4.7 kΩ pull-ups are provided on breakout sensor boards.
- **Power Rails:** Sensors powered from 3.3V rail. Note: Sudden current draw during motor actuation or Wi-Fi bursts can cause supply droop triggering sensor brownouts.

### Connected Sensor Addresses (7-Bit):
| Sensor | Device / Function | 7-bit Address | 8-bit Write | 8-bit Read | Model / Chip ID Register |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **BNO055** | 9-DOF IMU (Orientation / Yaw) | `0x28` (or `0x29` if ADR=1) | `0x50` | `0x51` | Reg `0x00` == `0xA0` |
| **VL53L0X** | Time-of-Flight Distance | `0x29` (default boot) | `0x52` | `0x53` | Reg `0xC0` == `0xEE` |
| **XIAO Flow** | Optical Flow Tracker | `0x30` | `0x60` | `0x61` | Reg `0x00` (ID) |

> [!WARNING]
> **Address Conflict Hazard:** Both the BNO055 (when `COM3/ADR` pin is pulled HIGH) and the VL53L0X (default power-on address) use address `0x29`. Ensure BNO055 ADR is pulled to GND (`0x28`).

---

## 2. Oscilloscope Waveform Signatures & Fault Diagnosis

When scoping `P2.2 (SCL)` and `P3.0 (SDA)` with an oscilloscope or logic analyzer:

### Normal Healthy Bus (Idle & Transaction)
- **Idle State:** Both `SCL` and `SDA` sit at steady +3.3V (`SDA:H SCLH`).
- **START Condition:** `SDA` falls from 3.3V to 0V while `SCL` remains HIGH (>4 µs).
- **ACK Bit (9th Clock):** The slave pulls `SDA` below 0.4V during the 9th clock pulse while `SCL` is HIGH.
- **STOP Condition:** `SDA` rises from 0V to 3.3V while `SCL` is HIGH.

### Fault Signature A: Slave Driving `SDA:L` (Stuck-Low Lockup)
- **Scope Trace:** `SCL` is HIGH (+3.3V), but `SDA` is flat at 0V continuously.
- **Root Cause:** A previous read was aborted or interrupted (e.g. by an ISR or user pressing SW1/SW2) while a slave device was outputting a `'0'` bit. The slave holds `SDA` low waiting for clock pulses to finish its byte.
- **The "False ACK" Trap:** Because I2C ACK is active-low (`SDA == 0`), an unverified bit-bang driver will read a stuck-low `SDA` line as an ACK for *every* address (`0x08, 0x09, 0x0A...`), causing fake device detection (`I:Y T:Y FY`) and returning all zeroes (`0000D` heading).
- **Correct Recovery Routine:**
  To free the slave, the master must toggle `SCL` through at least 9 clock pulses while leaving `SDA` unasserted (input with pull-up), release `SDA` high, send a NACK, and issue a STOP condition:
  ```c
  void I2C_Bus_Recover(void) {
      SDA_High();
      for (k = 0; k < 18; k++) {
          if (k >= 9 && SDA_Read()) break;
          SCL_High();
          I2C_DELAY();
          SCL_Low();
          I2C_DELAY();
      }
      I2C_Stop();
  }
  ```

### Fault Signature B: Floating / Unpowered Line (`SDA:L SCLL`)
- **Scope Trace:** Both lines read < 0.8V or float between 0.5V and 1.5V.
- **Root Cause:** Ground disconnect, disconnected 3.3V supply pin to daughterboard, or loose breadboard/jumper wires.

### Fault Signature C: Clock Stretching Hang
- **Scope Trace:** `SCL` remains held LOW at 0V by the sensor.
- **Root Cause:** BNO055 internally processing fusion math. If clock stretching exceeds timeout (~10 ms), recover by pulsing reset or reinitializing bus.

---

## 3. Sensor-Specific Quirks & Diagnostics

### 3.1 Bosch BNO055 IMU
1. **Euler Reads Zero (`0000D`) Despite Valid Chip ID (`0xA0`):**
   - BNO055 reboots into `CONFIG_MODE` (`0x00`) if a supply dip occurs. In config mode, fusion stops and registers `0x1A..0x1B` read `0x0000`.
   - Firmware must verify `OPR_MODE` is `0x08` (`NDOF` or `IMU` mode).
2. **Burst Read Timing:**
   - Always read Yaw Rate (`0x18..0x19`) and Euler Heading (`0x1A..0x1B`) in a contiguous 4-byte burst read.
   - Do NOT query `OPR_MODE` or `CALIB_STAT` on every fast 50 ms loop iteration; sample calibration lazily (once per second) to prevent bus contention.

### 3.2 ST VL53L0X Time-of-Flight
1. **Always Reads `1034 mm` (`DIST: 1034m` / `0x040A`):**
   - Register `0x00` (`SYSRANGE_START`) bit 0 clears as soon as the start command is acknowledged (< 1 ms), long before the physical 30 ms measurement finishes.
   - Reading range registers prematurely returns the power-on reset default `1034 mm`.
   - **Fix:** Poll `VL53L0X_REG_RESULT_INTERRUPT_STATUS` (`0x13`) until `(stat & 0x07) != 0` before reading range registers `0x14 + 10`.
2. **Single Reference SPAD Calibration:**
   - Must perform VHV (`0x40`) and Phase (`0x00`) calibration during `Init_VL53L0X()`.

---

## 4. Mac Antigravity Diagnostic Cheatsheet

When connected directly to the car on macOS via USB:

1. **Verify Firmware Flashing:**
   ```bash
   /Applications/ti/ccs1281/ccs/ccs_base/DebugServer/bin/DSLite flash \
     -c ProjectFiles/targetConfigs/MSP430FR2355.ccxml \
     -f ProjectFiles/Debug/ProjectFiles.out
   ```
2. **Check Test Mode Potentiometer Screens:**
   - **Mode 2 (I2C SCAN):** Shows live pin state (`SDA:H SCLH`) and detected device addresses.
   - **Mode 3 (IMU DIAG):** Shows `IMU28 M:08`, heading in degrees, yaw rate, and calibration status (`S:x G:x Ax`).
   - **Mode 4 (TOF DIAG):** Shows distance in mm, status (`OK` vs `OUT RANGE`), and chip ID (`EE`).
   - **Mode 5 (FLOW DIAG):** Shows raw $\Delta X, \Delta Y$ accumulation from optical flow tracker.
