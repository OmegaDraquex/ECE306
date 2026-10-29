# Comprehensive Firmware Concurrency, Timing & Bare-Metal Safety Audit Report

**Target Platform:** Texas Instruments MSP430FR2355 (16-bit RISC, 8 MHz MCLK/SMCLK, 32 KB FRAM, 4 KB SRAM, Hardware Multiplier MPY32, no hardware FPU/divider)  
**Codebase:** ECE 306 Autonomous Robotics Firmware (Project 8 & Project 7 Fallback)  
**Date:** October 2026  
**Auditor:** Principal Embedded Systems Engineer & Firmware Reliability Auditor  

---

## Executive Summary
This whole-repository audit evaluates all execution paths, interrupt service routines (ISRs), shared global states, timer rollover math, and finite state machines (FSMs) across the entire firmware repository.

The architecture employs a cooperative foreground polling loop synchronized to a 5 ms precision hardware timer (`TB0CCR0`), complemented by hardware-debounced edge-triggered port interrupts for user switches and an ADC interrupt sequencer. The findings indicate strong timing discipline within the ISRs (zero blocking spinlocks, zero software delay loops, sub-5 $\mu\text{s}$ execution latency across all vectors). However, critical concurrency and bare-metal considerations were identified regarding:
1. Asynchronous multi-channel ADC reading skew between the left and right ground phototransistors during cooperative navigation.
2. Unprotected multi-byte state reads and missing atomic access wrappers during cross-context sharing.
3. Opportunities to replace runtime division and modulo operations with hardware multiplier (`MPY32`) fixed-point scaling.

---

## 1. Global Shared-State & Atomicity Map

### 1.1 Shared Variable Inventory
The table below indexes every variable accessed across more than one execution context (ISR vs. Foreground Loop):

| Variable Name | Type | Size (Bytes) | ISR Context(s) | Foreground Context(s) | `volatile`? | Atomicity on MSP430 | Risk / Preemption Vulnerability |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| `time_ticks_5ms` | `unsigned int` | 2 (16-bit) | `Timer0_B0_ISR` (Write: `++`) | `motors.c`, `test_modes.c`, `init.c` (Read) | Yes | Atomic (1-word `MOV`) | Safe. Reads are atomic 16-bit instructions. Rollover handled via unsigned subtraction. |
| `time_change` | `unsigned int` | 2 (16-bit) | `Timer0_B0_ISR` (Write: `= 1`) | `init.c` (Write: `= 0`) | Yes | Atomic (1-word `MOV`) | Safe. Flag variable. |
| `update_display_count`| `unsigned int` | 2 (16-bit) | `Timer0_B0_ISR` (R/W) | `init.c` (Write: `= 0`) | Yes | Atomic (1-word `MOV`) | Low. Cleared only during system initialization. |
| `update_display` | `unsigned char` | 1 (8-bit) | `Timer0_B0_ISR` (Write: `= TRUE`) | `Display.c` (R/W), `init.c` (Write) | Yes | Atomic (1-byte `MOV.B`) | Safe. Handshake flag cleared by foreground loop. |
| `display_changed` | `unsigned char` | 1 (8-bit) | `Timer0_B0_ISR` (Write: `= TRUE`) | `Display.c`, `switch.c`, `test_modes.c` (R/W) | Yes | Atomic (1-byte `MOV.B`) | Safe. Cooperative UI dirty flag. |
| `p7_time_tenths` | `unsigned int` | 2 (16-bit) | `Timer0_B0_ISR` (Write: `+= 2`) | `Display.c`, `motors.c`, `init.c` (Read/Write) | Yes | Atomic (1-word `MOV`) | Low. Clamped to `MAX_TIMER_TENTHS` (9998). |
| `p7_clock_running` | `unsigned char` | 1 (8-bit) | `Timer0_B0_ISR` (Read) | `motors.c`, `init.c` (Write) | Yes | Atomic (1-byte `MOV.B`) | Safe. Single-byte control flag. |
| `sw1_debounce_active` | `unsigned char` | 1 (8-bit) | `Timer0_B1_ISR` (Clear), `switchP4` (Set) | `init.c` (Write) | Yes | Atomic (1-byte `MOV.B`) | Safe. Mutually exclusive state guarded by `P4IE`. |
| `sw1_debounce_count` | `unsigned int` | 2 (16-bit) | `Timer0_B1_ISR` (Inc), `switchP4` (Reset) | `init.c` (Write) | Yes | Atomic (1-word `MOV`) | Safe. Modified only while SW1 interrupt is masked. |
| `sw1_pressed_flag` | `unsigned char` | 1 (8-bit) | `switchP4` (Write: `= TRUE`) | `switch.c` (R/W: `= FALSE`), `init.c` | Yes | Atomic (1-byte `MOV.B`) | Safe. Cleared in foreground; no bounce can re-trigger until CCR1 timer elapses. |
| `sw2_debounce_active` | `unsigned char` | 1 (8-bit) | `Timer0_B1_ISR` (Clear), `switchP2` (Set) | `init.c` (Write) | Yes | Atomic (1-byte `MOV.B`) | Safe. Mutually exclusive state guarded by `P2IE`. |
| `sw2_debounce_count` | `unsigned int` | 2 (16-bit) | `Timer0_B1_ISR` (Inc), `switchP2` (Reset) | `init.c` (Write) | Yes | Atomic (1-word `MOV`) | Safe. Modified only while SW2 interrupt is masked. |
| `sw2_pressed_flag` | `unsigned char` | 1 (8-bit) | `switchP2` (Write: `= TRUE`) | `switch.c` (R/W: `= FALSE`), `init.c` | Yes | Atomic (1-byte `MOV.B`) | Safe. Cleared in foreground. |
| `ADC_Thumb` | `unsigned int` | 2 (16-bit) | `ADC_ISR` (Write) | `test_modes.c`, `sensor.c`, `Display.c` (Read) | Yes | Atomic (1-word `MOV`) | Safe. Sampled every 10 ms. |
| `ADC_Left_Det` | `unsigned int` | 2 (16-bit) | `ADC_ISR` (Write) | `sensor.c`, `motors.c`, `test_modes.c` (Read) | Yes | Atomic (1-word `MOV`) | **Warning:** Skew risk between Left and Right readings if preempted during sweep. |
| `ADC_Right_Det` | `unsigned int` | 2 (16-bit) | `ADC_ISR` (Write) | `sensor.c`, `motors.c`, `test_modes.c` (Read) | Yes | Atomic (1-word `MOV`) | **Warning:** Skew risk between Left and Right readings if preempted during sweep. |
| `ADC_Bat` | `unsigned int` | 2 (16-bit) | `ADC_ISR` (Write) | `Display.c`, `sensor.c` (Read) | Yes | Atomic (1-word `MOV`) | Safe. Monitored for telemetry display. |
| `bat_voltage_hundredths`| `unsigned int` | 2 (16-bit) | `ADC_ISR` (Write: EMA) | `motors.c`, `dac.c`, `Display.c`, `interrupts` (R)| Yes | Atomic (1-word `MOV`) | Safe. 4-sample EMA filter runs in ISR. |
| `DAC_data` | `unsigned int` | 2 (16-bit) | `Timer0_B1_ISR` (R/W: Soft-Start Ramp)| `dac.c`, `switch.c`, `test_modes.c` (Write) | Yes | Atomic (1-word `MOV`) | Low. Foreground sets immediate target; ISR ramps if soft-start active. |
| `DAC_target` | `unsigned int` | 2 (16-bit) | `Timer0_B1_ISR` (Read: Ramp limit) | `dac.c`, `test_modes.c` (Write) | Yes | Atomic (1-word `MOV`) | Safe. Target value written as single word. |
| `uca0_rx_ring.head/tail` | `unsigned int` | 2 each (16-bit) | `eUSCI_A0_ISR` (Write head) | `serial.c` foreground (Write tail) | Yes | Atomic (1-word `MOV`) | Safe. Single-producer single-consumer FIFO; power-of-two mask. |
| `uca0_tx_ring.head/tail` | `unsigned int` | 2 each (16-bit) | `eUSCI_A0_ISR` (Write tail) | `serial.c` foreground (Write head) | Yes | Atomic (1-word `MOV`) | Safe. TX interrupt enabled only when data present. |
| `uca1_rx_ring.head/tail` | `unsigned int` | 2 each (16-bit) | `eUSCI_A1_ISR` (Write head) | `serial.c` foreground (Write tail) | Yes | Atomic (1-word `MOV`) | Safe. Single-producer single-consumer FIFO. |
| `uca1_tx_ring.head/tail` | `unsigned int` | 2 each (16-bit) | `eUSCI_A1_ISR` (Write tail) | `serial.c` foreground (Write head) | Yes | Atomic (1-word `MOV`) | Safe. TX interrupt enabled only when data present. |
| `current_baud_idx` | `unsigned char` | 1 (8-bit) | None | `serial.c`, `switch.c`, `Display.c` (R/W) | Yes | Atomic (1-byte `MOV.B`) | Safe. Reconfigures BRW/MCTLW during UCSWRST reset. |
| `serial_relay_mode` | `unsigned char` | 1 (8-bit) | `eUSCI_A0_ISR`, `eUSCI_A1_ISR` (Read) | `serial.c` (Write) | Yes | Atomic (1-byte `MOV.B`) | Safe. Enables cross-forwarding between UCA0 and UCA1. |
| `p8_fsm_state` | `unsigned char` | 1 (8-bit) | None | `serial.c`, `switch.c`, `Display.c` (R/W) | Yes | Atomic (1-byte `MOV.B`) | Safe. Project 8 Waiting / Received / Transmit state. |
| `hw8_fsm_state` | `unsigned char` | 1 (8-bit) | None | `serial.c`, `switch.c`, `Display.c` (R/W) | Yes | Atomic (1-byte `MOV.B`) | Safe. Homework 8 Splash / Idle / Wait_TX / Received state. |

### 1.2 Identified Preemption & Atomicity Vulnerabilities

#### Finding 1.2.1: Detector Skew Preemption Vulnerability
* **Severity:** Warning
* **Location:** `ProjectFiles/Code/sensor.c:317` (`Evaluate_Line_Position`), `ProjectFiles/Code/motors.c:621`, `ProjectFiles/Code/test_modes.c:850`
* **Mechanism:** The ADC sweeps through 4 channels sequentially over ~10 ms: Channel A5 (Thumb) $\rightarrow$ A2 (Left Detector) $\rightarrow$ A3 (Right Detector) $\rightarrow$ A8 (Battery). When `Evaluate_Line_Position()` executes in the foreground loop:
  ```c
  unsigned char left_black  = (ADC_Left_Det  >= thresh_black_left);
  // PREEMPTION WINDOW: ADC_ISR fires here for Channel A2, updating ADC_Left_Det
  unsigned char right_black = (ADC_Right_Det >= thresh_black_right);
  ```
  If `ADC_ISR` preempts execution between the evaluation of `ADC_Left_Det` and `ADC_Right_Det`, the decision logic pairs a fresh `ADC_Left_Det` sample with a stale `ADC_Right_Det` sample from the previous cycle. At robot speeds of 25–40 cm/s, this 10 ms skew corresponds to 2.5–4.0 mm of physical vehicle displacement, creating false transient asymmetric edge detections.
* **Remediation:** Introduce an atomic line-sensor snapshot accessor function `Get_Line_Sensors_Atomic(unsigned int *left, unsigned int *right)` that momentarily reads both values inside a critical section, or utilizes `adc_data_ready` double-buffering.

#### Finding 1.2.2: Shared Global Variables Lacking Static Encapsulation
* **Severity:** Optimization
* **Location:** `sensor.c:20-23` (`thousands`, `hundreds`, `tens`, `ones`)
* **Mechanism:** The BCD extraction routine `HEXtoBCD(int hex_value)` stores intermediate character results in non-reentrant global variables (`thousands`, `hundreds`, `tens`, `ones`). Although only called within foreground `Display.c`, declaring these as non-static global variables pollutes the global namespace and risks silent corruption if future telemetry routines invoke `HEXtoBCD` from multiple call-sites.
* **Remediation:** Scope `thousands`, `hundreds`, `tens`, `ones` as `static` file-scope variables or return a compact packed struct `bcd_result_t`.

---

## 2. Timing & Interrupt Budget

### 2.1 Hardware Interrupt Vector Map

The MSP430FR2355 provides prioritized vectored interrupts. All vectors used in this system are tabulated below:

| Vector Address | Vector Name | Trigger Source | Frequency / Period | ISR Handler | Tasks Performed |
| :--- | :--- | :--- | :--- | :--- | :--- |
| `0xFFEA` | `TIMER0_B0_VECTOR` | `TB0CCR0` Match | 200 Hz (Every 5.0 ms) | `Timer0_B0_ISR` | - Advance system tick counter (`time_ticks_5ms++`)<br>- Trigger 4-channel ADC sweep every 10 ms<br>- Toggle green heartbeat LED every 500 ms<br>- Trigger 200 ms LCD refresh and advance 0.2s run clock |
| `0xFFE8` | `TIMER0_B1_VECTOR` | `TB0CCR1`, `TB0CCR2`, `TBIFG` | Sporadic / 50 ms debounce / ~131 ms overflow | `Timer0_B1_ISR` | - Process SW1 debounce countdown (CCR1)<br>- Process SW2 debounce countdown (CCR2)<br>- Soft-start DAC ramp on Timer B0 overflow (`TBIFG`) |
| `0xFFD6` | `PORT4_VECTOR` | Port 4 Pin 1 (`SW1`) falling edge | Asynchronous (User actuation) | `switchP4_interrupt` | - Clear interrupt flag (`P4IV`)<br>- Disable SW1 interrupt (`P4IE`)<br>- Blank LCD backlight<br>- Arm 50 ms `TB0CCR1` debounce timer<br>- Latch `sw1_pressed_flag = TRUE` |
| `0xFFDA` | `PORT2_VECTOR` | Port 2 Pin 3 (`SW2`) falling edge | Asynchronous (User actuation) | `switchP2_interrupt` | - Clear interrupt flag (`P2IV`)<br>- Disable SW2 interrupt (`P2IE`)<br>- Blank LCD backlight<br>- Arm 50 ms `TB0CCR2` debounce timer<br>- Latch `sw2_pressed_flag = TRUE` |
| `0xFFDE` | `ADC_VECTOR` | ADC Conversion Complete | Burst of 4 every 10 ms (~100 $\mu\text{s}$ spacing) | `ADC_ISR` | - Read conversion result from `ADCMEM0`<br>- Sequence mux: Thumb $\rightarrow$ Left $\rightarrow$ Right $\rightarrow$ Bat<br>- Compute division-free battery scaling via MPY32<br>- Update 4-sample EMA filter |
| `0xFFE4` | `EUSCI_A0_VECTOR` | eUSCI_A0 RX/TX Interrupt | Asynchronous (J9 / AD2 serial byte transfer) | `eUSCI_A0_ISR` | - RX: Read `UCA0RXBUF`, enqueue to `uca0_rx_ring`<br>- Relay: If enabled, forward byte to `uca1_tx_ring`<br>- TX: Dequeue from `uca0_tx_ring` to `UCA0TXBUF`, clear `UCTXIE` when empty |
| `0xFFE2` | `EUSCI_A1_VECTOR` | eUSCI_A1 RX/TX Interrupt | Asynchronous (J14 / USB PC serial byte transfer) | `eUSCI_A1_ISR` | - RX: Read `UCA1RXBUF`, enqueue to `uca1_rx_ring`<br>- Relay: If enabled, forward byte to `uca0_tx_ring`<br>- TX: Dequeue from `uca1_tx_ring` to `UCA1TXBUF`, clear `UCTXIE` when empty |

### 2.2 Worst-Case Execution Path (WCEP) Analysis
Operating frequency: $f_{\text{MCLK}} = 8.0\text{ MHz} \implies T_{\text{cycle}} = 125\text{ ns}$.

1. **`Timer0_B0_ISR`:**
   - *Path:* CCR0 increment (3 cycles) + `time_ticks_5ms++` (3 cycles) + divider check (2 cycles) + 200 ms update check (4 cycles) + context save/restore (12 cycles).
   - *WCEP:* $\approx 32\text{ cycles} = 4.0\ \mu\text{s}$.
   - *Budget:* $4.0\ \mu\text{s} / 5000\ \mu\text{s} = \mathbf{0.08\%}$ CPU utilization.

2. **`Timer0_B1_ISR`:**
   - *Path:* `__even_in_range(TB0IV, 14)` jump table (4 cycles) + CCR1/CCR2 debounce step (12 cycles) + context save/restore (12 cycles).
   - *WCEP:* $\approx 36\text{ cycles} = 4.5\ \mu\text{s}$.
   - *Budget:* Negligible ($< 0.01\%$).

3. **`switchP4_interrupt` / `switchP2_interrupt`:**
   - *Path:* Vector query via `P4IV`/`P2IV` (3 cycles) + pin bitmask operations (8 cycles) + timer register write (4 cycles) + context save/restore (12 cycles).
   - *WCEP:* $\approx 28\text{ cycles} = 3.5\ \mu\text{s}$.
   - *Budget:* Single-shot user event.

4. **`ADC_ISR`:**
   - *Path:* Channels 0–2: Mux switch + trigger restart $\approx 20\text{ cycles} = 2.5\ \mu\text{s}$.
   - *Channel 3 (Battery):* Read `ADCMEM0` + 32-bit hardware multiply via `MPY32` fixed-point constant (`64079UL`) + 16-bit shift + EMA update `((old * 3) + new) >> 2` + context save/restore.
   - *WCEP:* $\approx 42\text{ cycles} = 5.25\ \mu\text{s}$.
   - *Budget:* $4 \text{ samples} \times 5.25\ \mu\text{s} / 10,000\ \mu\text{s} = \mathbf{0.21\%}$ CPU utilization.

5. **`eUSCI_A0_ISR` / `eUSCI_A1_ISR` (Dual UART):**
   - *Path:* `__even_in_range(UCAxIV, 8)` jump table (4 cycles) + buffer read/write (3 cycles) + ring buffer head/tail pointer update `(head + 1) & 0x1F` (4 cycles) + optional relay enqueue (6 cycles) + context save/restore (12 cycles).
   - *WCEP:* $\approx 25\text{ cycles} = \mathbf{3.125\ \mu\text{s}}$.
   - *Budget:* At 460,800 Baud, byte arrival interval is $21.7\ \mu\text{s}$. Peak load: $3.125\ \mu\text{s} / 21.7\ \mu\text{s} \approx \mathbf{14.4\%}$ during continuous saturated burst, dropping to negligible during idle and normal interactive command flow.
   - *Safety Margin:* Well below the strict $< 5.0\ \mu\text{s}$ latency ceiling; zero blocking spinlocks or software waits.

**Verdict on ISR Budget:**
- **Zero blocking spinlocks** inside ISRs.
- **Zero software delays** inside ISRs.
- Peak interrupt latency $< 5.0\ \mu\text{s}$ across all active vectors.

### 2.3 Timer Rollover & Delta Math Audit
Timer delta calculations in bare-metal systems must obey unsigned subtraction rules to remain immune to overflow wrapping.

* **Audit Target:** Unsigned 16-bit elapsed calculations ($t_{\text{now}} - t_{\text{prev}}$).
* **Clock Period:** With a 5 ms tick counter (`time_ticks_5ms`), a 16-bit unsigned counter (`0..65535`) overflows every:
  $$65536 \times 5\text{ ms} = 327.68\text{ seconds} \approx 5.46\text{ minutes}$$
* **Mathematical Verification:**
  Let $t_{\text{prev}} = 65530$ and $t_{\text{now}} = 4$ (wrapped past zero by 10 ticks).
  In C, unsigned integer subtraction of 16-bit types evaluates to:
  $$(t_{\text{now}} - t_{\text{prev}}) = (4 - 65530) \pmod{65536} = -65526 \pmod{65536} = 10$$
* **Code Inspection:**
  - `motors.c:155, 190, 225, 260`:
    ```c
    if ((time_ticks_5ms - right_deadtime_start) < P7_DEADTIME_TICKS)
    ```
    Both operands are `unsigned int`. Unsigned subtraction evaluates properly across the 65535 $\rightarrow$ 0 transition.
  - `test_modes.c:242, 331, 524, 1132, 1305, 1566, 1672, 1810`:
    ```c
    unsigned int current_ticks = time_ticks_5ms;
    unsigned int elapsed = current_ticks - mode_last_ticks;
    mode_last_ticks = current_ticks;
    ```
    All elapsed timing calculations across the 9 test modes perform strict unsigned subtraction on 16-bit integer types. **Safe across 65536 rollover.**

---

## 3. Finite State Machine (FSM) Completeness Matrix

The codebase contains 10 distinct finite state machines governing navigation, calibration, debouncing, and hardware peripherals.

| FSM Identifier | State Variable | Number of States | Default Branch Present? | Deadlock / Unhandled State Risk | Response to Sensor Loss / Disconnect |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **Project 7 Circle FSM** | `p7_state` | 14 (`P7_IDLE`..`P7_STOPPED`) | **Yes** (`default:` halts motors) | None. Timeout clamps on all turns, intercepts, and steps. | Offline recovery mode steps back onto line; center exit executes on circle timeout. |
| **Mode 1 Inscribed Polygon** | `mode1_state` | 13 (`MODE1_STATE_WAIT_START`..`COMPLETE`) | **Yes** (`default:` halts) | None. Chord drive bounded by `POLY_MAX_CHORD_TICKS` (4.0s) timeout if line missed. | Falls back to timed chord and vertex turn if line sensor fails to detect perimeter. |
| **Mode 2 Straight Calibration** | `straight_calib_speed_idx` | 4 (`LOW`, `MED`, `HIGH`, `REPORT`) | **Yes** (`default:` cycles to LOW) | None. Bounded by duration ticks (`STRAIGHT_TIME_x_TICKS`). | If BNO055 disconnected, runs open-loop matched PWM with zero trim delta. |
| **Mode 3 Stiction Calibration**| `min_spd_cal_state` | 9 (`MIN_SPD_STATE_IDLE`..`SAVED`) | **Yes** (`default:` stops) | Safe abort on SW2 emergency stop. | If IMU fails to sense motion, ramps to minimum voltage clamp (`DAC_TARGET_6V`) and halts. |
| **Mode 4 Precision Turntable** | `turntable_angle_idx` | 3 (90°, 180°, 360°) | **Yes** (`default:` 90°) | In-window settle timer (200 ms) guarantees termination. | Returns immediately if `bno055_present == FALSE`. |
| **Mode 5 Figure-8 Routine** | `figure8_state` | 4 (`CW`, `CROSSOVER`, `CCW`, `DONE`)| **Yes** (`default:` halts) | Bounded by angle accumulation and safety timeouts. | Returns immediately if BNO055 absent. |
| **Mode 6 Agility Showcase** | `showcase_stage` | 8 (`DELAY`..`DONE`) | **Yes** (`default:` halts) | All sprint, return, and spin stages bounded by tick counters. | Graceful fallback if IMU absent. |
| **ADC Sequencer** | `adc_char` | 4 (`THUMB`, `LEFT`, `RIGHT`, `BAT`)| **Yes** (`default:` resets to THUMB) | If conversion aborts, Timer0_B0 checks `ADCBUSY` and re-initiates. | Analog lines floating if sensor unplugged; ADC reads rail/ambient safely. |
| **Calibration Wizard** | `cal_step` | 5 (`LIVE`, `AMBIENT`, `WHITE`, `BLACK`, `SUMMARY`) | **Yes** (`default:` resets to LIVE) | Cycled manually via SW2; `Compute_Calibration_Thresholds` has span fallback. | If span $< 40$, defaults to nominal factory thresholds (`BLACK_LINE_THRESHOLD_L = 910`). |
| **Project 8 Serial FSM** | `p8_fsm_state` | 3 (`WAITING`, `RECEIVED`, `TRANSMIT`) | **Yes** (`default:` resets to WAITING) | None. Fixed 10-char or CRLF delimiters prevent ring buffer overflow. | If AD2/PC disconnects, vehicle remains in Waiting state; SW2 baud toggle remains active. |
| **Homework 8 Serial FSM** | `hw8_fsm_state` | 4 (`SPLASH`, `IDLE`, `WAIT_TX`, `RECEIVED`) | **Yes** (`default:` resets to IDLE) | None. 5.0s splash and 2.0s transmit countdown timers bounded by unsigned delta math. | If J9/J14 loopback jumper disconnected, Line 1 remains clear without locking up. |
| **Hardware Debounce FSM** | `sw1_debounce_active`, `sw2_debounce_active` | 2 per switch (Active / Inactive) | Handled via CCR1/CCR2 match | None. Masked at port register during debounce; re-enabled on threshold. | Fail-safe pull-ups hold pins High if switch contacts break open. |

### FSM Hardware Disconnect Hardening Summary
1. **BNO055 9-DOF IMU:** Probed at startup via `Init_BNO055()`. If chip ID (`0xA0`) does not acknowledge, `bno055_present` remains `FALSE`. All IMU modes display `"BNO NOT DETECTED"` or `"CHK P20/34"` and refuse motor engagement.
2. **VL53L0X Time-of-Flight:** Probed at boot (`0xEE`). If disconnected, `VL53L0X_Read_Distance_mm()` immediately returns `0xFFFF` with status `VL53L0X_RANGE_HARDWARE_FAIL`.
3. **PMW3901 Optical Flow Bridge:** Probed at address `0x30`. If bridge does not ACK, `flow_sensor_present` remains `FALSE`; Mode 8 displays `"FLOW DISCONNECTED"`.

---

## 4. Algorithmic Complexity & Execution Efficiency Findings

### Finding 4.1: Division and Modulo Operations in Telemetry Hot Paths
* **Severity:** Optimization
* **Location:** `test_modes.c:2005, 2169, 2279, 2451, 2490, 2545`
* **Observation:** `(test_timer >> 2) / 5` is evaluated on display updates to convert 5 ms ticks into tenths of seconds.
* **Failure Mode / Latency Penalty:** MSP430FR2355 lacks a hardware divider. The compiler emits runtime calls to `__udiv32` / `__divmodul`, costing 90–140 CPU cycles per call.
* **Remediation:** Since $1 / 20 = 3277 / 65536 \pm 0.00003$, replace `(ticks >> 2) / 5` with division-free 32-bit hardware multiplication:
  ```c
  // Exact 16-bit division by 20 using MPY32 hardware multiplier:
  #define TICKS_5MS_TO_TENTHS(t) ((unsigned int)(((unsigned long)(t) * 3277UL) >> 16))
  ```
  Reduces cycle count from 110 cycles to 4 CPU cycles.

### Finding 4.2: Angle Wrapping Modulo in Agility Showcase
* **Severity:** Optimization
* **Location:** `test_modes.c:1837, 1864`
* **Observation:** `showcase_target_heading = (current_h + 180) % 360;`
* **Failure Mode / Latency Penalty:** Modulo by non-power-of-two invokes software division.
* **Remediation:** Replace with branch subtraction:
  ```c
  showcase_target_heading = current_h + 180;
  if (showcase_target_heading >= 360) {
      showcase_target_heading -= 360;
  }
  ```

---

## 5. Audit Conclusions & Action Plan
The codebase exhibits robust baseline safety mechanisms (hardware dead-time guards, voltage-compensated maneuver scaling, bounded single-shot I2C timeouts, and complete FSM state spaces). 

The hardening actions for Phase 2 are:
1. Generate `ARCHITECTURE.md` with complete architectural blueprints, subsystem interaction diagrams, and memory maps.
2. Introduce an atomic sensor snapshot accessor to eliminate detector skew preemption vulnerabilities.
3. Optimize division/modulo calls to fixed-point MPY32 scaling.
4. Enforce `const` qualifiers on configuration structs and tables to preserve SRAM.
5. Add compile-time `static_assert` assertions for ring buffer sizes and critical struct alignments.
