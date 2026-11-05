---
name: esp32-hardware-bringup
description: Complete field-tested runbook for MSP430FR2355 and ESP32-WROOM hardware bringup, J62 jumper modes, factory flashing via DSLite/esptool, and NCSU Wi-Fi provisioning.
---

# ESP32-WROOM & MSP430 Hardware Bringup Runbook

Authoritative reference for hardware configuration, jumper topology, firmware flashing, and Wi-Fi provisioning on the NCSU ECE306 robot car.

---

## 1. J62 Motherboard Jumper Topologies

The 6-pin header **`J62`** connects the MSP430 CPU UART (`UCA0`, `P1.6/P1.7`) to either the ESP32 coprocessor or alternative peripheral ports.

```text
               J62 Pinout (Top View)

     (TX1)     [ Pin 5 ]   [ Pin 6 ]     (RX1)
     (CPU_TX)  [ Pin 3 ]   [ Pin 4 ]     (CPU_RX)
     (TX0)     [ Pin 1 ]   [ Pin 2 ]     (RX0)
```

- **Pin 3:** `CPU_TXDA` (`P1.7` / UCA0TXD output from MSP430)
- **Pin 4:** `CPU_RXDA` (`P1.6` / UCA0RXD input to MSP430)
- **Pin 1:** `TX0` (ESP32 RX input)
- **Pin 2:** `RX0` (ESP32 TX output)
- **Pin 5:** `TX1`
- **Pin 6:** `RX1`

### 1.1 Mode A: ESP32 Flashing / Bootloader Mode (Pins 3-1 & 4-2)
When flashing the ESP32 SPI flash using `esptool`:
- Place **two jumpers vertically on the bottom two rows**:
  - **Jumper 1:** Connect **Pin 3 to Pin 1** (`CPU_TXDA` $\rightarrow$ `TX0` / ESP32 RX).
  - **Jumper 2:** Connect **Pin 4 to Pin 2** (`CPU_RXDA` $\rightarrow$ `RX0` / ESP32 TX).
  - Leave Pins 5 and 6 OPEN.

### 1.2 Mode B: Robot Car Operational Mode (Pins 5-3 & 6-4)
After the ESP32 is flashed and running AT firmware with the car's `ProjectFiles.out`:
- Move the **two jumpers vertically to the top two rows**:
  - **Jumper 1:** Connect **Pin 5 to Pin 3**.
  - **Jumper 2:** Connect **Pin 6 to Pin 4**.
  - Leave Pins 1 and 2 OPEN.

> [!WARNING]
> **Horizontal Loopback Trap:** Placing a jumper horizontally between Pin 3 and Pin 4 directly shorts `CPU_TXDA` into `CPU_RXDA`. Every character sent from the PC immediately echoes back character-by-character, and the ESP32 is completely disconnected.

---

## 2. J52 Jumper on ESP32 Daughterboard

Per Carlson's guide (`ESP32-WROOM_Programing.pdf` Step 2):
- Locate the 6-pin header labeled **`J52`** on the green ESP32 daughterboard.
- Place 2 shorting jumpers onto the bottom pins: short the **middle pin to the bottom pin** on both groups of 3 pins.

---

## 3. ESP32 Flashing Sequence via Mac CLI

If the ESP32 reports `invalid header: 0xffffffff` or `rst:0x10 (RTCWDT_RTC_RESET)`, the SPI flash is blank or corrupted and must be flashed with the course factory image.

### Tools on macOS
- **TI DSLite:** `/Applications/ti/ccs1281/ccs/ccs_base/DebugServer/bin/DSLite`
- **esptool:** `python3 -m esptool`
- **MSP USB Port:** `/dev/cu.usbmodem1103` (Application UART, 115200 baud).

### Step 3.1: Load Carlson's MSP430 Programmer Firmware
In normal car firmware, line 972 of `serial.c` forces `P5.4 (IOT_BOOT_CPU)` HIGH, which prevents the ESP32 from entering download mode (`boot:0x13`). 
Carlson's `IOT Program Compiled.out` controls the reset and boot pins properly:
```bash
/Applications/ti/ccs1281/ccs/ccs_base/DebugServer/bin/DSLite load \
  --config="ESP32/IOT_Program_compiled/IOT Program Compiled/targetConfigs/MSP430FR2355.ccxml" \
  "ESP32/IOT_Program_compiled/IOT Program Compiled/Debug/IOT Program Compiled.out"
```

### Step 3.2: Flash the 4 MB Factory Binary
Ensure `J62` jumpers are in **Mode A (bottom pins 3-1 and 4-2)**.
Launch `esptool`:
```bash
python3 -m esptool \
  --chip esp32 \
  --port /dev/cu.usbmodem1103 \
  --baud 115200 \
  --connect-attempts 60 \
  write_flash -z \
  --flash_mode dio \
  --flash_freq 40m \
  --flash_size 4MB \
  0x0 ESP32/factory_WROOM-32_SP2024.bin
```
When `esptool` begins `Connecting...`, press **SW1 (Button 1 on the left)** on the LaunchPad. This flashes the red LED, pulls IO0 LOW, and resets the ESP32 into `"waiting for download"` mode. `esptool` will latch on, erase flash, and write the 4 MB binary.

### Step 3.3: Restore Robot Car Firmware
Once flashing completes (`Hash of data verified`), reload the car's firmware:
```bash
/Applications/ti/ccs1281/ccs/ccs_base/DebugServer/bin/DSLite load \
  --config="ESP32/IOT_Program_compiled/IOT Program Compiled/targetConfigs/MSP430FR2355.ccxml" \
  "ProjectFiles/Release/ProjectFiles.out"
```

### Step 3.4: Move J62 to Top Position
Move the two jumpers on **`J62`** up to the **top two positions (Pins 5-3 and 6-4)**.

---

## 4. Post-Flashing: Provisioning Wi-Fi & TCP Server

### Step 4.1: Query Station MAC
Open `/dev/cu.usbmodem1103` at 115200 baud:
1. Send `"^^\r\n"` to unlock the MSP430 PC transmission gate (`"I'm here"`).
2. Send `"AT\r\n"` $\rightarrow$ Expect `"OK"`.
3. Send `"AT+CIPSTAMAC?\r\n"` $\rightarrow$ Returns `+CIPSTAMAC:"30:76:f5:73:49:78"`.
4. **Invariant:** The Station MAC must **not** begin with `94`.

### Step 4.2: Register on NCSU Nomad
Register the MAC (e.g. `30:76:f5:73:49:78`) on **[nomad.ncsu.edu](https://nomad.ncsu.edu/)**.

### Step 4.3: Join Campus Wi-Fi & Start Server
Execute via UART:
```text
AT+CWMODE=1\r\n
AT+CWJAP="ncsu",""\r\n
```
Wait for `WIFI CONNECTED` and `WIFI GOT IP`.
Query IP:
```text
AT+CIFSR\r\n
```
Start multi-connection TCP server on port 8181:
```text
AT+CIPMUX=1\r\n
AT+CIPSERVER=1,8181\r\n
```

### Step 4.4: Verify Over Campus Network
From terminal on macOS:
```bash
nc -zv -G 3 <IP_ADDRESS> 8181
```
Expected output: `Connection to <IP_ADDRESS> port 8181 [tcp/*] succeeded!`
