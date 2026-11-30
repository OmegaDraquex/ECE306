---
name: wifi-hil-testing
description: >-
  Run live Wi-Fi hardware-in-the-loop (HIL) command suites, stream and decode
  #TEL telemetry over TCP port 8181, auto-discover the car IP via ntfy.sh, and
  debug MSP430FR2355/ESP32 Project 10 motion, sensor, and autonomous black-line
  issues. Use when the user asks to test commands on the real car, monitor Wi-Fi
  telemetry, diagnose driving/turn/ToF/BL issues, or iterate on firmware.
---

# Wi-Fi HIL Testing, Telemetry & Debugging Runbook

Use [wifi_hil_runner.py](./scripts/wifi_hil_runner.py) (Python 3 stdlib for Wi-Fi/ntfy; lazy `pyserial` for USB diagnostics) to execute live command sequences and inspect decoded `#TEL` telemetry from the ECE 306 Project 10 robot car.

> **Deprecated legacy script warning:** `scripts/agentic_calibration_runner.py` sends removed `^V`, `^T`, `^K`, `^L`, and `^P` opcodes. Always use [wifi_hil_runner.py](./scripts/wifi_hil_runner.py).

---

## 1. Quick Start Commands

```powershell
# 1) Auto-discover the car's latest Wi-Fi IP & battery voltage from ntfy.sh
python .agents/skills/wifi-hil-testing/scripts/wifi_hil_runner.py discover

# 2) Probe connectivity, latch TCP link ID, and print sensor health summary (omit --host to auto-discover)
python .agents/skills/wifi-hil-testing/scripts/wifi_hil_runner.py probe --host <CAR_IP>

# 3) Zero-motion verification suite (safe on desk: ?0000, Z0000, P0003/0, T0000/1, X0000)
python .agents/skills/wifi-hil-testing/scripts/wifi_hil_runner.py suite --preset static-check --host <CAR_IP>

# 4) Stream live telemetry for 20s and save JSONL log
python .agents/skills/wifi-hil-testing/scripts/wifi_hil_runner.py monitor --host <CAR_IP> --duration 20 --json-log hil_capture.jsonl

# 5) Send ad-hoc commands (commands without leading '^' automatically get '^1234')
python .agents/skills/wifi-hil-testing/scripts/wifi_hil_runner.py send P0002 R0090 --host <CAR_IP> --wait 2.5 --estop-on-exit

# 6) Moving HIL suites (require explicit --allow-motion + clear floor space)
python .agents/skills/wifi-hil-testing/scripts/wifi_hil_runner.py suite --preset turn-check --host <CAR_IP> --allow-motion --estop-on-exit
python .agents/skills/wifi-hil-testing/scripts/wifi_hil_runner.py suite --preset drive-check --host <CAR_IP> --allow-motion --estop-on-exit
python .agents/skills/wifi-hil-testing/scripts/wifi_hil_runner.py suite --preset arcade-check --host <CAR_IP> --allow-motion --estop-on-exit

# 7) Passive or launched Project 10 Black-Line stage/pause/lap monitor
python .agents/skills/wifi-hil-testing/scripts/wifi_hil_runner.py suite --preset bl-monitor --host <CAR_IP>
python .agents/skills/wifi-hil-testing/scripts/wifi_hil_runner.py suite --preset bl-monitor --bl-cmd "^1234I2451" --allow-motion --host <CAR_IP>

# 8) Custom command sequence or JSON suite
python .agents/skills/wifi-hil-testing/scripts/wifi_hil_runner.py suite --steps "Z0000:0.5,R0090:3.0,L0090:3.0" --host <CAR_IP> --estop-on-exit
```

---

## 2. Pre-Flight Safety Checklist

1. **Zero-motion vs. Floor Motion:** Use `discover`, `probe`, `monitor`, and `suite --preset static-check` safely on the bench. Never run `turn-check`, `drive-check`, `arcade-check`, or `F`/`B`/`D`/`G`/`I` unless the car has >= 1.5 m clear floor space. Motion presets enforce `--allow-motion`.
2. **Power & 5V Sensor Rail Guard:** Verify `V >= 500` (`5.00 V`). On USB-only power (`V < 5.00 V`), the 5V booster rail is off so BNO055, VL53L0X, and XIAO PMW3901 are unpowered (`sensors_power_ready()` blocks I2C).
3. **Always Know E-Stop:** Keep `^1234S0000` (or `Ctrl+C` in `wifi_hil_runner.py --estop-on-exit`) ready. It cancels calibration, aborts BL, purges the command queue, sets DAC to `DAC_BRAKE_VALUE`, and sends `#TEL`.
4. **Link-ID Latch & `ntfy.sh` Interlock:** Firmware tracks a single `iot_active_link_id` (`0..3`) set on `+IPD` / `CONNECT` and gates TCP telemetry when `iot_ntfy_state == NTFY_IDLE`. Always open with `^1234?0000` (handled automatically by `handshake_probe()`).

---

## 3. Authoritative Wi-Fi Command & Telemetry Protocol

TCP server listens on port **`8181`** (`AT+CIPMUX=1`, `AT+CIPSERVER=1,8181`). Default PIN is **`1234`**. Fixed 10-char commands take `^1234<Dir><4digits>`; commands may also be concatenated cleanly in one TCP packet.

### 3.1 Wi-Fi Commands (`^1234...`)
| Command | Behavior |
| :--- | :--- |
| `^1234F0002` / `^1234B0002` | Timed forward / reverse (`0..20` = seconds, e.g. `0002` = 2s; `>20` = `val * 2` ticks = 10ms units) with 9-DOF heading lock |
| `^1234R0090` / `^1234L0090` | Closed-loop BNO055 CW / CCW turn (`1..360` deg when >20, else seconds); falls back to timed spin if IMU absent |
| `^1234D0030` | Forward exact `0..500` cm using PMW3901 optical flow + BNO055 heading lock (8.0s max fallback) |
| `^1234G<T><S><Spd>0` | Continuous 800 ms lease Arcade Drive: `T` throttle `1..9` (`5`=0, `-4..+4`), `S` steer `1..9` (`5`=0, `-4..+4`), `Spd` `0`=SLOW, `1`=MED, `2`=FAST |
| `^1234S0000` | Immediate Emergency Stop (works during BL, queues, and Motor Suite) |
| `^1234?0000` / `^1234A0000` | Probe & immediately queue `#TEL` packet |
| `^1234Z0000` | Reset XY odometry, optical flow origin, and clear `iot_stuck_flag` |
| `^1234C0000` | Launch Motor Calibration Suite (1.5s pre-start -> Vmin -> open-loop trims -> FRAM save) |
| `^1234P0003` | Set Project 10 LCD Line 1 `"Arrived 0X"` for pads `1..7` (`0` clears) and start course timer |
| `^1234T0000` / `^1234T0001` | Disable / enable calibrated VL53L0X forward obstacle auto-stop across 2 consecutive fresh polls |
| `^1234T0002` / `^1234T0003` | Calibrate ToF close-stop threshold from current placement (3-sample median + `tof_offset_mm` + 15 mm safety buffer, saved to FRAM; also Band 1 SW1) / Reset to `130 mm` default |
| `^1234X0000` | Course Reset: stop, abort BL, reset clock & odometry, return Band 0 LCD to `" Waiting / for input "` |
| `^1234I<D0><D1><D2><D3>` | Launch autonomous Black-Line mode (RC `F/B/R/L/D/G` are ignored while BL stages `1..6` are active) |
| `^1234E000<X>` | Trigger BL Exit: settle 100ms -> 90 deg outward turn (`0`=Auto from circle dir, `1`=Force Left, `2`=Force Right) -> 85 cm drive -> `BL Stop` |

**`^1234I<D0><D1><D2><D3>` Parameter Encoding:**
- `D0`: `0`=Straight+Auto, `1`=Left+Auto, `2`=Right+Auto, `3`=Left+CW, `4`=Left+CCW, `5`=Right+CW, `6`=Right+CCW
- `D1 D2`: Initial aim turn angle magnitude `00..90` degrees
- `D3`: Optical-flow blanking before looking for white board + black line (`0` = Lab `0 cm`, `1` = Pad 8 `35 cm`, `2` = Far `50 cm`)

### 3.2 `#TEL` Telemetry Format & Cadence
- **Format:** `#TEL A=<ang> D=<tof> V=<vbat_cv> X=<x_cm> Y=<y_cm> F=<flags> B=<bl_stage> L=<laps> T=<secs> P=<pad> S=<tof_stop_mm>`
- **Cadence:** ~6.7 Hz (`150 ms`) during discrete RC motion (`250 ms` during Arcade `G`), ~2.0 Hz (`500 ms`) during Black-Line mode, ~2.0 Hz (`500 ms`) idle heartbeat while TCP client holds active link, plus immediate push on `P`/`T`/`X`/`I`/`E`/`?`/`S`/`Z`/`TOF STOP` & calibration completion.
- **`D` (ToF mm):** `-1` if sensor absent, `9999` if out-of-range (`>= 2000 mm` raw / open room), else `raw_mm + tof_offset_mm`.
- **`F` Flag Bitmask:** `0x01` MOVING, `0x02` STUCK (`TOF STOP` or flow stall), `0x04` TURNING, `0x08` IMU_VALID, `0x10` TOF_GUARD_EN, `0x20` IR_CAL.
- **`B` Black-Line Stages:** `0`=NONE, `1`=START, `2`=INTERCEPT (**12.0s pause**), `3`=TURN (**12.0s pause**), `4`=TRAVEL, `5`=CIRCLE (**12.0s pause** + 360 deg lap counting), `6`=EXIT, `7`=STOP (course clock frozen, emitter OFF).

---

## 4. USB Backchannel Diagnostics (`UCA1` @ 115,200 Baud)

Use `serial-diag` when Wi-Fi is down or to inspect raw I2C/LCD state directly over USB:
```powershell
python .agents/skills/wifi-hil-testing/scripts/wifi_hil_runner.py serial-diag --list-ports
python .agents/skills/wifi-hil-testing/scripts/wifi_hil_runner.py serial-diag --cmd "^D"
python .agents/skills/wifi-hil-testing/scripts/wifi_hil_runner.py serial-diag --cmd "^?"
```

Active `UCA1` commands (`Process_UCA1_Command` in `ProjectFiles/Code/serial.c`):
- `^^` -> `"I'm here"` (un-gates PC TX)
- `^D` -> I2C pin states (`SDA`/`SCL`), BNO055/VL53L0X/PMW3901 health & registers, plus all 4 LCD lines
- `^?` -> Prints `#TEL ...` packet to USB serial
- `^R` -> Power-cycles booster rail (`DAC_ENB`) and reinitializes BNO055, VL53L0X, and PMW3901
- `^C` -> Starts Master Autonomous Calibration
- `^F` / `^S` -> Switches `UCA0` baud to `115,200` / `9,600`
- `^1234...` -> Injects any Project 10 Wi-Fi command locally over USB

*(Removed legacy commands `^P`, `^G`, `^Q` no longer exist in firmware.)*

---

## 5. Symptom-to-Root-Cause Debugging Playbook

| Symptom | Likely Root Cause & Quick Diagnostic |
| :--- | :--- |
| **TCP connects, zero `#TEL` replies** | Link ID not latched or `iot_ntfy_state` busy posting IP. Run `probe`; check `^D` over USB to verify `iot_active_link_id`, LCD Line 1/2/3 IP, and `[P3OUT & IOT_LINK_CPU]`. |
| **Car stops unexpectedly (`STUCK` `0x02` / LCD `" TOF STOP "`)** | VL53L0X saw 2 consecutive reads `<= 130 mm` (`P10_TOF_STOP_MM`) while driving forward, or PMW3901 reported 5 consecutive zero-delta polls during linear drive. Toggle ToF guard off with `T0000` (if false surface trigger) or reset with `Z0000`. |
| **Turns overshoot, oscillate, or never finish** | `imu_valid == 0` (`A=-1`, falls back to open-loop timer) or rear caster drag stalls `SPEED_TIER_CRAWL`. Run `^D` for `IMU P/A/ID/M` (`ID:A0`, `M:08`), check battery `V >= 500`, and run Motor Suite (`^1234C0000`) to re-measure L/R `Vmin` on current surface. |
| **BL triggers Intercept early on dark floor tiles** | Insufficient optical flow blanking (`D3`) or `thresh_gray`/`thresh_black` stale for ambient lighting. Use `D3=1` (`Pad 8 35cm`) or `D3=2` (`50cm`), re-run **Band 2 IR Calibration** (verify `IR_CAL` flag `0x20` = 1 in `#TEL`). |
| **BL misses Circle entry or miscounts laps** | `BL Travel` requires `>= 4.0s` before IMU `150 deg` monotone arc detection (25 deg reverse resets S-curve tally; 12.0s timer fallback). Watch `B=` and `L=` transitions live with `--preset bl-monitor`. |
| **`ntfy.sh` shows no recent IP** | ESP32 still joining `groovy wifi` / `ncsu` or HTTP blocked. Run `serial-diag --cmd "^D"` to inspect LCD Lines 3–4 split IPv4 address. |

---

## 6. Build, Host Test & Flash Loop (Windows)

```powershell
# Host unit + integration suite (118 tests, GCC)
powershell -ExecutionPolicy Bypass -File .\run_tests.ps1

# MSP430FR2355 Release firmware build
C:\ti\ccs1281\ccs\utils\bin\gmake.exe -C ProjectFiles\Release all

# Flash MSP430 (always let DSLite exit completely before opening any COM port!)
C:\ti\ccs1281\ccs\ccs_base\DebugServer\bin\DSLite.exe load `
  --config="ProjectFiles\targetConfigs\MSP430FR2355.ccxml" `
  "ProjectFiles\Release\ProjectFiles.out"

# Build Android controller APK
$env:JAVA_HOME = 'C:\Users\MonsterPC\AppData\Local\Programs\Java\jdk-17.0.21.0.2+1'
$env:PATH = "$env:JAVA_HOME\bin;$env:PATH"
Push-Location Android_Controller; .\gradlew.bat assembleDebug; Pop-Location
```
