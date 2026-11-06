# Baton Pass: Sensor & Kinematics Calibration Suite & Dual-Network Wi-Fi

This document guides the MacBook Antigravity instance (which is physically connected to the car via USB) to execute the automated calibration and motion test suite.

---

## 1. Quick Toolchain & Workflow (macOS)

### 1.1 Pull and Build Firmware
```bash
git pull origin main

# Build Release binary using TI's bundled gmake (NEVER use macOS /usr/bin/make)
/Applications/ti/ccs1281/ccs/utils/bin/gmake -C ProjectFiles/Release all
```

### 1.2 Flash Firmware via DSLite
```bash
/Applications/ti/ccs1281/ccs/ccs_base/DebugServer/bin/DSLite load \
  --config="ProjectFiles/targetConfigs/MSP430FR2355.ccxml" \
  "ProjectFiles/Release/ProjectFiles.out"
```
*(Wait for `DSLite` to exit cleanly before opening serial ports).*

---

## 2. Dual-Network Wi-Fi Operational Behavior

The ESP32 now automatically associates with:
1. **Home Network (Priority 1):** WPA2 `groovy wifi` with password `e235485511`.
2. **School Network (Priority 2):** Open network `ncsu`.

When booting in Mode 0 (Project 9 IoT mode):
- It tests `groovy wifi` first (with a 5.0-second timeout).
- If unavailable (e.g. on campus), it falls back to `ncsu`.
- Once connected, it spins up the TCP server on port `8181`, queries `AT+CIFSR`, and prints the IP on the 4-line LCD.

---

## 3. Running Automated Calibration via Python Runner

The Python runner script (`scripts/agentic_calibration_runner.py`) connects either via **USB Serial** (`/dev/cu.usbmodem1103`) or **Wi-Fi TCP Socket** (port `8181`).

### 3.1 Test 1: Safe Tabletop Motor $V_{min}$ Discovery
Tests left and right wheels independently, ramping DAC voltage until BNO055 gyro yaw breakout ($|\omega_z| \ge 2^\circ/\text{s}$) is sensed. Drives for only 150ms after breakout, then halts.
```bash
# Over USB Serial:
python3 scripts/agentic_calibration_runner.py --port /dev/cu.usbmodem1103 --test vmin

# Or Over Wi-Fi:
python3 scripts/agentic_calibration_runner.py --host <ROBOT_IP> --test vmin
```
**Output Example:**
```text
VMIN L:2525 R:2500 VBAT:02A8
Recommended defines for macros.h / calibration.h:
#define DEFAULT_DAC_VMIN_LEFT   (2525)
#define DEFAULT_DAC_VMIN_RIGHT  (2500)
```

---

### 3.2 Test 2: Autonomous Straight-Line PWM Trim Optimization
Place the car on a flat floor with ~1.5m to 2.0m of clear space.
The car executes a 3.0-second forward drive, checks BNO055 heading error $\Delta \theta$, reverses 3.0 seconds to return, adjusts the PWM trim multiplier, and loops up to 5 times or until heading drift is $\le 1.0^\circ$:
```bash
python3 scripts/agentic_calibration_runner.py --port /dev/cu.usbmodem1103 --test trim --speed 80
```
**Output Example:**
```text
[TRIM] Iter 01 Error:0004 L:03E8 R:03E8
[TRIM] Iter 02 Error:0001 L:03B8 R:03E8
========================================
  STRAIGHT-LINE TRIM OPTIMIZATION COMPLETE
========================================
FINAL TRIM L:03B8 R:03E8
Recommended defines for macros.h / calibration.h:
#define DEFAULT_PWM_TRIM_LEFT   (952)
#define DEFAULT_PWM_TRIM_RIGHT  (1000)
```

---

### 3.3 Test 3: Precision Closed-Loop Turns
Spins in place to an exact signed degree target using BNO055 closed-loop control:
```bash
# Turn +90 degrees clockwise:
python3 scripts/agentic_calibration_runner.py --port /dev/cu.usbmodem1103 --test turn --angle 90

# Turn -90 degrees counterclockwise:
python3 scripts/agentic_calibration_runner.py --port /dev/cu.usbmodem1103 --test turn --angle -90

# Turn 180 degrees:
python3 scripts/agentic_calibration_runner.py --port /dev/cu.usbmodem1103 --test turn --angle 180
```

---

### 3.4 Test 4: Precision Distance Move with Heading Lock
Drives forward $N$ centimeters while BNO055 heading PID locks the trajectory straight:
```bash
python3 scripts/agentic_calibration_runner.py --port /dev/cu.usbmodem1103 --test dist --distance 50
```

---

### 3.5 Test 5: VL53L0X Target Obstacle Accuracy Reference
Place a flat box or wall in front of the car:
```bash
python3 scripts/agentic_calibration_runner.py --port /dev/cu.usbmodem1103 --test tof
```
Measures initial distance, drives forward 10cm, measures final distance, and reports the delta.
