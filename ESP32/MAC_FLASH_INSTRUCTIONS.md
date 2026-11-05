# ESP32-WROOM Firmware Flashing & Wi-Fi Provisioning Guide

This guide is specifically written for an Antigravity agent or developer working on a Mac connected via USB to the MSP430FR2355 LaunchPad and ESP32 robot car.

---

## 1. Hardware & Jumper Status: Do You Need to Change Pins?

### Current Jumper Configuration:
* **`J62` (on the car motherboard):**
  * You previously placed 2 vertical jumpers connecting **Pin 3 to Pin 1** (`CPU_TXDA` $\rightarrow$ `TX0`) and **Pin 4 to Pin 2** (`CPU_RXDA` $\rightarrow$ `RX0`).
  * **KEEP THIS CONFIGURATION!** This is what connects the MSP430 UART (`UCA0`) directly to the ESP32. Do NOT change `J62` while programming through the MSP430 passthrough.
* **`J52` (on the ESP32 daughterboard itself):**
  * Per Carlson's guide (`ESP32-WROOM_Programing.pdf`, Step 2):
    > *"Place 2 shorting jumpers onto the bottom pins of J52 of your ESP32-WROOM Wi-Fi module. The pins should short the bottom pin to the middle pin on both group of 3 pins."*
  * Check the 6-pin header labeled **`J52`** on the green ESP32 daughterboard module. Ensure the two jumper shunts connect the **middle pins to the bottom pins**.

---

## 2. Why the ESP32 is Currently Failing to Boot

When power is applied, the ESP32 ROM bootloader outputs:
```text
rst:0x10 (RTCWDT_RTC_RESET),boot:0x13 (SPI_FAST_FLASH_BOOT)
invalid header: 0xffffffff
```
* The ROM bootloader is alive and attempting to boot from on-board SPI flash.
* `invalid header: 0xffffffff` proves the SPI flash at offset `0x0000` / `0x1000` is currently blank (`0xFFFFFFFF`).
* We must flash the 4 MB course image: `ESP32/factory_WROOM-32_SP2024.bin`.

---

## 3. Step-by-Step Instructions for the Mac Antigravity Instance

The Mac agent can perform the entire process autonomously in the macOS terminal.

### Step 3.1: Verify Port & Dependencies
In terminal, locate the MSP Application UART port:
```bash
ls /dev/cu.usbmodem*
```
*(Expected: `/dev/cu.usbmodem1103` or similar. Do not use `1101`, which is the debugger).*

Install `esptool` if not already present:
```bash
python3 -m pip install esptool pyserial
```

### Step 3.2: Flash the Monolithic Factory Firmware
The binary `ESP32/factory_WROOM-32_SP2024.bin` is located in the repository. It is a full 4,194,304-byte (4 MB) unified image that starts at flash offset **`0x0`**.

Run the following command on macOS:
```bash
python3 -m esptool \
  --chip esp32 \
  --port /dev/cu.usbmodem1103 \
  --baud 115200 \
  --before default_reset \
  --after hard_reset \
  write_flash -z \
  --flash_mode dio \
  --flash_freq 40m \
  --flash_size 4MB \
  0x0 ESP32/factory_WROOM-32_SP2024.bin
```

> **Note on Entering Bootloader Mode:**
> If `esptool` says `Connecting........_____.....` and times out:
> 1. Start the command again.
> 2. While it shows `Connecting...`, press and hold **SW1** (or the reset button on the ESP32), then release it.
> 3. `esptool` will latch on, erase the flash, and write the 4 MB image with a progress percentage bar until it prints `Hash of data verified. Leaving... Hard resetting via RTS pin...`.

---

## 4. Post-Flashing: Query Station MAC Address & Connect Wi-Fi

Run this Python script on the Mac to verify AT communications and get the MAC address for **NCSU Nomad**:

```python
import serial
import time

PORT = '/dev/cu.usbmodem1103'  # Update if port index differs
BAUD = 115200

ser = serial.Serial(PORT, BAUD, timeout=1.5)
time.sleep(0.5)

def send(cmd, wait=1.0):
    print(f"\n>>> SEND: {cmd.strip()}")
    ser.write(cmd.encode('ascii'))
    time.sleep(wait)
    res = ser.read_all().decode('ascii', errors='replace')
    print(res.strip())
    return res

# 1. Unlock PC transmission gate on MSP430
send("^^\r\n", 0.5)

# 2. Check ESP32 AT communication
send("AT\r\n", 0.5)

# 3. Query Station MAC address (must NOT start with 94)
send("AT+CIPSTAMAC?\r\n", 0.5)

# 4. Check network state
send("AT+CIFSR\r\n", 0.5)

ser.close()
```

### Check Station MAC for Nomad:
* The response to `AT+CIPSTAMAC?` will look like:
  ```text
  +CIPSTAMAC:"24:0a:c4:xx:xx:xx"
  OK
  ```
* **Verify:** Ensure the MAC address does **NOT** begin with `94` (Station MACs typically start with `24:0A:C4` or `30:AE:A4`).
* Register this MAC on **[nomad.ncsu.edu](https://nomad.ncsu.edu/)**.

---

## 5. Connect to `ncsu` Wi-Fi Network

Once registered on Nomad:
1. Put the ESP32 into Station mode:
   ```text
   AT+CWMODE=1\r\n
   ```
2. Connect to the campus Wi-Fi network:
   ```text
   AT+CWJAP="ncsu",""\r\n
   ```
3. Within 5–10 seconds, the terminal will report:
   ```text
   WIFI CONNECTED
   WIFI GOT IP
   OK
   ```
4. Query the assigned IP:
   ```text
   AT+CIFSR\r\n
   ```
5. On the physical car LCD (with thumbwheel in **Mode 0**), you will see:
   - Line 1: `   ncsu   `
   - Line 2: `IP Address`
   - Line 3: Upper IP octets (e.g. `  10.154  `)
   - Line 4: Lower IP octets (e.g. `  45.88   `)
