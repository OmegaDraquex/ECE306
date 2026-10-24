# Potential Architecture & Design Improvements (Filed for Future Review)

This document catalogs potential optimizations and design refinements identified in the current ECE 306 codebase. In accordance with project instructions, **none of these changes are executed in branch `proj-8` until explicitly confirmed by the user in a future chat**.

---

### 1. Hardware I2C (eUSCI_B0) via Port Pin Remapping
* **Current Implementation:** Bit-banged software I2C on `P2.0` (SDA) and `P3.4` (SCL).
* **Observation:** Bit-banging takes CPU cycles during bus transfers and requires careful cycle counting.
* **Potential Change:** If Grove headers or spare pins are reassigned, the hardware `eUSCI_B0` peripheral could run I2C up to 400 kHz with hardware ACK and automatic clock stretching in silicon, completely freeing CPU cycles.
* **Why Deferred:** Existing PCB wiring maps `eUSCI_B0` (`P1.2`/`P1.3`) to the IR detector analog inputs, which would require hardware trace cutting or rewiring.

---

### 2. Move 32-bit Integer Division to RAM / MSPMATHLIB
* **Current Implementation:** Division in battery EMA filter and kinematic time math generates TI compiler remarks:
  `remark #1530-D: (ULP 5.1) Detected divide operation(s). Recommend moving them to RAM during run time or not using as these are processing/power intensive`.
* **Potential Change:**
  1. Replace remaining division operations with fixed-point binary shifts.
  2. Link `libmath.a` and move critical math subroutines into SRAM for faster execution.
* **Why Deferred:** Current FRAM execution speed at 8 MHz is well within the 5 ms system tick timing margins (foreground loop runs with ample idle time).

---

### 3. Replace Software Delay Loops in Clock Initialization with Hardware Timer Polls
* **Current Implementation:** `clocks.c` uses `__delay_cycles()` for DCO FLL settling, triggering ULP 2.1 compiler advice:
  `remark #1527-D: (ULP 2.1) Detected SW delay loop using __delay_cycles`.
* **Potential Change:** Use Timer A or Timer B capture registers to time FLL lock cycles.
* **Why Deferred:** Clock initialization runs exactly once at boot before interrupts and timers are configured.

---

### 4. Direct BNO055 Quaternion vs. Euler Angle Integration
* **Current Implementation:** Reads Euler heading registers directly (`0x1A` and `0x1B`).
* **Observation:** Euler angles are intuitive and easily formatted in degrees (0..359) for display on the DOGS104 LCD, but exhibit gimbal lock if the chassis undergoes extreme pitch or roll.
* **Potential Change:** Read raw quaternions (`0x20` - `0x27`) and compute planar yaw angle directly.
* **Why Deferred:** The car operates strictly on flat 2D lab floors, where Euler yaw is 100% stable and avoids floating-point quaternion conversion overhead on the MSP430.

---

### 5. Transition State Tracking from Global Variables to Static Enums
* **Current Implementation:** State variables use `volatile unsigned char` and `#define` macros across multiple files.
* **Potential Change:** Encapsulate subsystem states in scoped `typedef enum` structures with module-private getters and setters.
* **Why Deferred:** Preserves compatibility with Professor Carlson's grading scripts and watch-window variable inspections in Code Composer Studio.
