---
name: firmware-conventions
description: Authoritative firmware conventions, target hardware constraints, concurrency rules, and architectural patterns for the MSP430FR2355 robot car codebase.
---

# Firmware Engineering Conventions & Target Platform Rules

## 1. Target Hardware Constraints & Memory Budgets

### 1.1 Microcontroller Characteristics
* **Core:** Texas Instruments MSP430FR2355 (16-bit RISC architecture, von Neumann memory model).
* **System Clocks:** 
  - `MCLK` = 8.0 MHz (DCO FLL locked to 32.768 kHz crystal).
  - `SMCLK` = 8.0 MHz (Peripheral clock).
  - `ACLK` = 32.768 kHz (Low-frequency crystal on P2.6/P2.7).
* **Word Size & Atomicity:**
  - Machine word is 16 bits.
  - Aligned 16-bit (`unsigned int`, `int`) and 8-bit (`char`, `uint8_t`) reads and writes are single-cycle atomic machine instructions (`MOV`, `MOV.B`).
  - 32-bit (`long`, `unsigned long`, `uint32_t`) reads and writes require multi-instruction sequences and are **not** atomic. They must be protected by critical sections or read only within a single execution context.
* **Arithmetic Limitations:**
  - **No Hardware Divider:** The MSP430 core lacks a hardware divider. Any 32-bit integer division (`/`) or modulo (`%`) invokes the software runtime library (`__udiv32` / `__divmodul`), consuming 90–140 CPU cycles.
  - **No Floating-Point Unit (FPU):** Software-emulated `float` or `double` is strictly prohibited in real-time loops.
  - **32-Bit Hardware Multiplier (MPY32):** Available and hardware-accelerated. Always replace division by constants with MPY32 fixed-point multiplication and right shifts (e.g., `(x * 64079UL) >> 16` for `/ 1023`, `(t * 3277UL) >> 16` for `/ 20`).

### 1.2 Memory Map Budgets
* **FRAM (Ferroelectric RAM - 32 KB, `0x8000 - 0xFFFF`):**
  - Used for program executable code (`.text`), interrupt vector table (`.intvecs`), and constant lookup assets (`.const`).
  - All lookup tables, read-only configuration structs, and string literals must use `const` storage class to remain in FRAM rather than copying into scarce SRAM.
  - **Headroom & Footprint Governance:** Total addressable user FRAM is 32,640 bytes (`0x7F80`). Program binary (`.text` + `.const` + `.cinit`) must maintain at least **2,048 bytes (2 KB)** of unallocated headroom. Track per-module memory footprint from the compiler linker map (`ProjectFiles.map`) under `MODULE SUMMARY`. When FRAM usage exceeds 90% (29,376 bytes), apply string deduplication, prune verbose UART diagnostic literals, or enable `--opt_for_space` (`-ms`).
* **SRAM (Static RAM - 4 KB, `0x2000 - 0x2FFF`):**
  - **Static Allocation:** `.data` and `.bss` must remain $< 500\text{ bytes}$ (currently $\approx 330\text{ bytes}$).
  - **Dedicated Execution Stack:** Configured to 512 bytes (`--stack_size=512`) located at the top of SRAM (`0x2E00 - 0x3000`).
  - **Zero Dynamic Heap:** Heap allocation (`malloc`, `calloc`, `free`, `new`) is forbidden (`--heap_size=0`).

---

## 2. Concurrency & Timing Conventions

### 2.1 Interrupt Service Routine (ISR) Budget
* **Strict Latency Ceiling:** ISR Worst-Case Execution Path (WCEP) must remain under $5.0\ \mu\text{s}$ ($< 40\text{ CPU cycles}$ at 8 MHz).
* **Zero Delay / Spinlock Rule:** `__delay_cycles()`, software spinlocks, and blocking I2C waits are strictly banned inside any ISR.
* **Volatile Qualification:** Every variable written or read by both an ISR and foreground code must be explicitly qualified with `volatile`.

### 2.2 Critical Section Management & Atomic Accessors
* When reading paired multi-sensor states updated by interrupts (such as the left and right ground phototransistors `ADC_Left_Det` and `ADC_Right_Det`), always use atomic snapshot accessors:
  ```c
  void Get_Line_Sensors_Atomic(unsigned int *left, unsigned int *right)
  {
      unsigned int l, r;
      unsigned short sr = __get_SR_register();
      __bic_SR_register(GIE);
      l = ADC_Left_Det;
      r = ADC_Right_Det;
      __bis_SR_register(sr & GIE);
      if (left)  *left = l;
      if (right) *right = r;
  }
  ```
* Critical sections must disable interrupts only for the minimum necessary machine instructions and restore the previous `GIE` state from the Status Register (`SR`).

### 2.3 Unsigned Timer Rollover Math
* The system tick counter `time_ticks_5ms` increments every 5.0 ms and rolls over every 327.68 seconds ($65536 \times 5\text{ ms}$).
* Always compute elapsed time via unsigned subtraction:
  ```c
  unsigned int current_ticks = time_ticks_5ms;
  unsigned int elapsed = current_ticks - last_ticks;
  last_ticks = current_ticks;
  ```
  Unsigned integer subtraction is guaranteed by the C standard to wrap modulo $2^{16}$, maintaining exact delta math across the zero boundary. Never compare absolute timestamps with `<` or `>`.

---

## 3. Motor Actuation & Power Rail Invariants

### 3.1 Speed vs. Steering Trim Invariant
* **CRITICAL INVARIANT:** PWM is **never** used for overall vehicle drive speed.
* **Speed Regulation:** Speed is governed strictly by the analog motor rail voltage (2.0V – 6.2V) modulated by the Smart Analog Combo 3 (SAC-L3) 12-bit DAC buffer into the LT1935 boost regulator feedback pin.
* **Inverted DAC Scale:**
  - `DAC = 2725`: $\approx 2.0\text{V}$ (Slow approach creep / low-power arrest).
  - `DAC = 1800`: $\approx 4.9\text{V}$ (Medium cruise).
  - `DAC = 1200`: $\approx 6.2\text{V}$ (High-speed sprint limit).
* **Steering Trim Only:** Timer B3 PWM is held at 100% (`PWM_FULL = 1000`) minus calibrated differential steering trim on the faster motor (`RIGHT_STRAIGHT_TRIM = 49`) to ensure straight-line tracking.

### 3.2 H-Bridge Shoot-Through & Back-EMF Dead-Time Guard
* Reversing motor direction on an inductive DC gearmotor induces high back-EMF spikes and risks shoot-through currents across high-side/low-side MOSFETs.
* `Set_Left_Motor_xxx` and `Set_Right_Motor_xxx` must enforce a mandatory 25 ms all-FETs-OFF dead-time (`P7_DEADTIME_TICKS = 5`) whenever wheel direction changes between Forward and Reverse.
* `All_Motors_Off()` must immediately clamp all 4 PWM outputs to 0% and reset bridge direction state to `MOTOR_DIR_OFF`.

### 3.3 Battery Brownout Inrush Protection
* Gate the LT1935 DAC boost enable pin (`P2.5 / DAC_ENB`) on battery presence:
  ```c
  if (bat_voltage_hundredths < BAT_MIN_ENABLE_HUNDREDTHS) // 5.00V
  {
      P2OUT &= ~DAC_ENB; // Keep boost disabled when operating from USB FET
  }
  ```

---

## 4. Buffer Management, Telemetry & Sensor Protocols

### 4.1 DOGS104 LCD Formatting
* The DOGS104 display buffer consists of 4 lines of 10 visible ASCII characters plus a mandatory null terminator:
  ```c
  #define MAX_CHARS       (11) // 10 visible chars + '\0'
  #define DISPLAY_LINES   (4)
  char display_line[DISPLAY_LINES][MAX_CHARS];
  ```
* All telemetry strings pushed to `display_line[line]` must strictly be 10 characters padded with spaces and null-terminated at index 10. Exceeding 10 characters causes display buffer overrun into adjacent lines.

### 4.2 Multi-Platform 16-Bit Sign Extension
* When unpacking signed 16-bit little-endian integer sensor packets from byte arrays (e.g., Optical Flow $dX, dY$ or BNO055 Gyro $Z$):
  ```c
  // CORRECT: Explicit short cast ensures standard sign extension on 16-bit and 32-bit hosts
  dx = (int)(short)((unsigned int)buf[0] | ((unsigned int)buf[1] << 8));
  ```
  Omitting the `(short)` cast causes negative values (`0xFFE2` = -30) to evaluate as positive `65506` on 32-bit test runners.

### 4.3 Graceful Sensor Degradation
* All external I2C drivers (BNO055, VL53L0X, PMW3901) must implement non-blocking boot probes and live disconnect recovery.
* If a sensor fails to respond during initialization or disconnects mid-run:
  1. Driver flags `present = FALSE`.
  2. Motor state machines lock out autonomous motion and enter safe stopped state.
  3. Telemetry displays an actionable diagnostic message (e.g. `"CHK P20/34"`).

### 4.4 Serial UART Ring Buffers & Dynamic Baud Rates
* **Hardware UART Mapping:**
  - `eUSCI_A0` (`UCA0`): Header `J9` (IoT / Digilent AD2), Pins P1.6 (RX) and P1.7 (TX).
  - `eUSCI_A1` (`UCA1`): Header `J14` (eZ-FET USB backchannel PC link), Pins P4.2 (RX) and P4.3 (TX).
* **Power-of-Two Ring Buffers:** Ring buffers must always have a capacity of $2^k$ (e.g. `SERIAL_RING_SIZE = 32`). Incrementing the index uses single-cycle bitwise masking `(index + 1) & (SERIAL_RING_SIZE - 1)`. Modulo arithmetic (`%`) is strictly banned.
* **Prescaler Values ($SMCLK = 8.0\text{ MHz}$, $UCOS16 = 1$):**
  - **115,200 Baud:** `UCAxBRW = 4`, `UCAxMCTLW = 0x5551`.
  - **460,800 Baud:** `UCAxBRW = 1`, `UCAxMCTLW = 0x4A11`.
  - **9,600 Baud:** `UCAxBRW = 52`, `UCAxMCTLW = 0x4911`.
* **Dynamic Reconfiguration Protocol:** Assert `UCSWRST`, load `BRW` and `MCTLW`, clear `UCSWRST`, and re-enable `UCRXIE`. Never reset the microcontroller to alter communication parameters.

### 4.5 Relative Odometry Boundaries & Direction Inversion
* When using optical flow odometry (`flow_accum_y`) or pulse counters for closed-loop motion segments, **always zero the relative origin (`Flow_Reset_Origin()`) during the intermediate pause/settle state** before reversing direction.
* Testing un-zeroed accumulators with signed inequality checks (e.g. `flow_accum_y >= 0`) causes immediate premature termination on tick 0 due to positive residual counts accumulated during the forward stroke.
* Always compare relative absolute displacement:
  ```c
  long abs_fy = (flow_accum_y < 0) ? -flow_accum_y : flow_accum_y;
  if (abs_fy >= target_counts || cal_sub_timer >= fwd_ticks_actual)
  {
      // Segment complete
  }
  ```

---

### 4.6 Unified `Vmin`-Anchored Architecture, Closed-Loop Control & Power Policy
* **Non-Locking Mode Transitions (`*_DONE` Dismiss):** `Run_Test_Modes()` MUST evaluate thumbwheel dial movement **before** `Is_Calibration_Active()` so passive `*_DONE` holds (`Is_Calibration_Finished_Hold()`) and `CAL_STATE_PRE_START_DELAY` countdowns exit cleanly without blocking the dial.
* **Standardized 1.5s Pre-Start Delays:** Modes 3, 5, 6, 7, and 9 must enter `CAL_STATE_PRE_START_DELAY` (`300` ticks = 1.5s, motors off at `DAC_BRAKE_VALUE`), and Mode 4 IR calibration must use `Request_IR_Calibration_Step_Delayed()` (1.5s without touching emitters early) so hands clear before actuation or sampling.
* **Always-On Background Executive:** `Run_Project_9()` (AT keep-alive/reconnect & `+IPD` queue) and `Ensure_Sensors_Initialized()` stay active across all 10 modes. Skip redundant I2C probes when `Cal_Accessed_I2C_This_Tick()` is set.
* **Unified `Vmin`-Anchored Speed Tiers & Suspension Compensation:**
  - Never hardcode arbitrary speed DAC constants (`1400`, `1800`, `2050`) in motion logic. Derive DAC targets via `Cal_Get_Speed_DAC(Cal_Speed_Tier_t)` (`CRAWL`, `SLOW`, `MED`, `FAST`), anchored on `Cal_Get_Vmin_Effective() = min(dac_vmin_left, dac_vmin_right)` to handle uneven L/R wheel loading without suspension.
  - All straight driving (Fwd & Rev across `Shuttle`, `Slalom`, `Roomba`, Wi-Fi `^1234F`/`^1234B`) MUST call `Cal_Drive_Straight_Locked()`. Only the Motor Calibration Suite's forward/reverse trim discovery legs may call `Cal_Drive_Straight_OpenLoop()`.
  - Precision turns MUST use `Cal_Turn_Start()` + `Cal_Turn_Step(..., delta_ticks)` passing **incremental** `delta_ticks` (`1U` or `elapsed`, never cumulative timers) so counter-torque snub, 100 ms settle, and up to 2 `SPEED_TIER_CRAWL` micro-corrections fight worn rear caster friction consistently.
* **Smart 5.0s LCD Backlight Policy (`P6.0` / `TB3.1`):** Keep backlight at `LCD_BACKLITE_DIM` (25%) for `LCD_BACKLITE_TIMEOUT_TICKS` (`1000` ticks = 5.0s) decremented in `Timer0_B0_ISR`; call `Display_Trigger_Backlight()` on boot, SW1/SW2, dial moves, `BigMid`/`4Line` swaps, valid Wi-Fi IP/commands, and `*_DONE` completion.
* **Non-Blocking ToF & 8-Byte Flow Health:** Poll VL53L0X via `VL53L0X_Poll_Distance_mm(&fresh)` (no `__delay_cycles`), poll BNO055 at 100 Hz active / 10 Hz waits, and use `Flow_Get_Health()` across `DISCONN`, `SPI_ERR`, `DRIFT`, `STALL` (linear drive only; spins exempt), and `LOW_QUAL`. Flash `Arduino_Bridge/XIAO_PMW3901_I2C_Bridge` via `arduino-cli` when updating the 8-byte bridge frame.
* **Host Verification (`run_tests.ps1`):** Validate changes with `powershell -ExecutionPolicy Bypass -File .\run_tests.ps1` (**0 warnings, 100% pass**). Remember host `sizeof(unsigned int) == 4` vs MSP430 `2`.

---

## 5. Architectural Anti-Patterns to Avoid

| Anti-Pattern | Failure Mode | Required Practice |
| :--- | :--- | :--- |
| **Using `__delay_cycles` in navigation** | Blocks cooperative loop, drops button events, freezes LCD refresh. | Use non-blocking timer ticks (`test_timer += elapsed`) & `VL53L0X_Poll_Distance_mm()`. |
| **Hardcoding arbitrary DAC speed values** | Bypasses empirically discovered motor stiction/suspension floor ($V_{min}$). | Use `Cal_Get_Speed_DAC(SPEED_TIER_*)` anchored to `Cal_Get_Vmin_Effective()`. |
| **Passing cumulative timer to `Cal_Turn_Step()`** | Causes $O(N^2)$ `total_ticks` overflow and premature phase/timeout exits. | Pass incremental `delta_ticks` (`1U` per 5ms tick or `elapsed`). |
| **9-DOF PID inside Motor Suite trim legs** | Masks raw mechanical motor trim skew, preventing trim convergence. | Use `Cal_Drive_Straight_OpenLoop()` in Suite trim legs; `Cal_Drive_Straight_Locked()` everywhere else. |
| **Runtime `%` or `/` in hot loops** | Invokes 140-cycle software divider on divider-less MSP430 core. | Use MPY32 fixed-point multiplication (`TICKS_5MS_TO_TENTHS`), shifts, or branch subtraction. |
| **Reading dual line detectors asynchronously** | Preemption between left and right ADC samples creates false edge detection skew. | Use `Get_Line_Sensors_Atomic(&left, &right)`. |
| **Using PWM for speed control** | Violates robot design invariant; starves motor torque at low duty cycles. | Modulate SAC3 DAC motor supply rail voltage; hold PWM at 100% minus trim + PID delta. |
| **Delayed Watchdog Timer Disable** | Microcontroller resets in hardware initialization before main starts. | `WDTCTL = WDTPW \| WDTHOLD;` must be line 1 of `main()`. |
| **Indiscriminate Watchdog Kicking** | Masking infinite hangs by clearing watchdog inside ISRs or loops. | Service watchdog only at the top of the validated cooperative foreground loop. |
| **Assuming `int` is 32-bit** | Code fails on MSP430 target where `sizeof(int) == 2`. | Use `int16_t` / `uint16_t` / `uint32_t` or explicit `UINT_MAX` wrap-safe math. |
| **Non-power-of-two ring buffer size** | Forces compiler to emit expensive modulo software division on every enqueue/dequeue. | Allocate ring buffers strictly as powers of two ($2^k$) with bitmask `& (N - 1)`. |
| **Unguarded Vmin Gyro Breakaway** | Resting gyro noise trips breakaway at 0V/brake DAC before motor moves. | Require `DAC <= 2400`, $|\omega_z| \ge 4^\circ/\text{s}$ for $\ge 2$ samples, and 500 ms settling between wheels. |
| **Unbounded Closed-Loop Turn Tuning** | High-friction floors or strict deadbands cause infinite back-and-forth cycling. | Cap iteration count ($\le 6$ turns) and `Cal_Turn_Step` micro-corrections (`<= 2`), and clamp lead angles ($5^\circ\text{–}60^\circ$). |
| **Reversing Without Zeroing Odometry** | Previous forward counts satisfy reverse exit conditions instantly on tick 0. | Reset origin (`Flow_Reset_Origin()`) in settling pause; evaluate absolute relative counts against target. |
| **Locking thumbwheel inside `*_DONE` holds** | Forces user to wait out 3.0s passive banner after finishing a mode. | Process thumbwheel mode changes before `Is_Calibration_Active()` so dial exits holds immediately. |
