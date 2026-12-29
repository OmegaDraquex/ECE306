# ECE 306: Introduction to Embedded Systems

<p align="center"><img src="docs/hero.webp" alt="Autonomous MSP430 navigation robot car" width="720" /></p>

**North Carolina State University (NCSU)**  
**Author:** Anthony John Bianchi Jr.

This repository contains coursework, source code, and project files for ECE 306. The assignments focus on embedded systems programming, hardware interfacing, and debugging using the MSP430FR2355 microcontroller and Code Composer Studio (CCS).

## Repository Structure & Version Control

This repository utilizes a branch-based organization strategy. Because each project has its own distinct CCS configuration and codebase, **each project is maintained on a separate branch**. 

To review or run a specific project, fetch and checkout the corresponding branch rather than looking in the `main` branch.

## Development Environment

* **Microcontroller:** Texas Instruments MSP430FR2355 (16-bit RISC, 8 MHz MCLK/SMCLK, 32 KB FRAM, 4 KB SRAM)
* **IDE & Toolchain:** Code Composer Studio (CCS) v12+ / TI CGT MSP430 v21.6.2.LTS
* **Host Verification:** MinGW GCC 16.1+ / Desktop Mock Test Harness
* **Language:** Bare-Metal C (MISRA-aligned embedded C)
* **Linker:** `lnk_msp430fr2355.cmd`

## Project Directory & Active Modules

* **Project 8: Dual-UART Serial Communication & Homework 8 Compatibility** *(Active Branch: `proj-8`)*
  * **Description:** Interrupt-driven bidirectional serial communication over `eUSCI_A0` (header `J9` to Digilent AD2) and `eUSCI_A1` (header `J14` to eZ-FET USB debugger). Features circular FIFO ring buffers, dynamic runtime baud rate switching (115,200 & 460,800 Baud), cross-forwarding relay mode for PC Termite and J9 loopback, and complete multi-mode navigation and sensor fusion (BNO055 IMU, VL53L0X ToF, PMW3901 Optical Flow).
  * **Thumbwheel Mode Directory:**
    - **Mode 0:** Project 8 Serial Communication (Waiting / Received / Transmit state machine, SW1 Echo, SW2 Baud Toggle)
    - **Mode 1:** Homework 8 Serial Loopback (5s splash, SW1 115.2k 2s delay, SW2 460.8k 2s delay, `"NCSU  #1"` transmit, Cross-Relay)
    - **Mode 2:** BNO055 9-DOF IMU Live Telemetry & Calibration Diagnostic
    - **Mode 3:** Inscribed Regular Polygon Autonomous Navigation (Triangle, Square, Hexagon, Octagon)
    - **Mode 4:** Closed-Loop Multi-Speed Straight-Line Calibrator
    - **Mode 5:** Safe Minimum Speed & Stiction Calibrator
    - **Mode 6:** Closed-Loop Precision Angle Turntable (90°, 180°, 360°)
    - **Mode 7:** Closed-Loop Autonomous Figure-8 Routine
    - **Mode 8:** Precision Agility & Stunt Showcase
    - **Mode 9:** VL53L0X Time-of-Flight Live Distance Diagnostic
    - **Mode 10:** PMW3901 Optical Flow (X, Y) Live Ground Odometry

## Verification & Test Suites

* **Desktop Host Mock Harness (GCC/Clang):**
  - Execute via PowerShell: `powershell -File .\run_tests.ps1`
  - Execute via Makefile: `make test`
  - Runs 32 automated unit tests covering PID controllers, ADC/sensor math, motor safety guards, I2C drivers, finite state machines, and dual-UART ring buffer communications.
* **Bare-Metal MSP430 Target Build (TI CGT):**
  - Execute via PowerShell: `powershell -File .\scratch\build.ps1`
  - Compiles all firmware modules with `cl430.exe` and links `out.out` with zero warnings and zero errors.

## Build and Flash Instructions

1. Clone the repository to your local machine.
2. Checkout the branch for the specific project you wish to run:
   `git checkout proj-8`
3. Open Code Composer Studio and select your workspace.
4. Import the project: Go to **File** > **Import** > **C/C++** > **CCS Projects**.
5. Browse to the cloned repository directory and select `ProjectFiles`.
6. Click **Finish** to load the `.ccsproject` and `.cproject` settings.
7. Build the active project and launch the Debugger to flash the code to the MSP430.
