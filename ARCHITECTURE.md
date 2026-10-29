# System Architecture & Hardware Abstraction Blueprint

**Target Platform:** Texas Instruments MSP430FR2355 (16-bit RISC, 8 MHz MCLK/SMCLK, 32 KB FRAM, 4 KB SRAM, Hardware Multiplier MPY32)  
**System:** ECE 306 Autonomous Ground Vehicle Robot  
**Author:** Anthony Bianchi  
**Revision:** 2.0 (Hardened Production Architecture)  

---

## 1. System Overview & Hardware Topology

The autonomous robot vehicle is powered by a Texas Instruments MSP430FR2355 16-bit ultra-low-power microcontroller. The microcontroller coordinates high-speed analog/digital sensing, closed-loop heading and odometry navigation, dual DC motor power rail modulation via the Smart Analog Combo (SAC-L3 DAC buffer), H-Bridge motor PWM control, and user interface telemetry.

```mermaid
flowchart TD
    subgraph PowerSystem["Power Supply & Regulation"]
        BAT["2x 18650 Li-Ion (6.4V - 8.4V)"] --> P25_GATE["P2.5 DAC_ENB Gate"]
        P25_GATE --> LT1935["LT1935 Boost Converter Rail"]
        SAC3["SAC-L3 DAC Buffer (P3.5 OA3O)"] -->|Feedback Bias| LT1935
        LT1935 -->|Adjustable 2.0V - 6.2V Rail| HBRIDGE["TI DRV8833 Dual H-Bridge"]
    end

    subgraph Microcontroller["TI MSP430FR2355 MCU (8 MHz)"]
        WDT["Watchdog (Halted on Line 1)"]
        CLK["Clock System (DCO 8MHz FLL, ACLK 32.768kHz)"]
        TB0["Timer B0: 5ms System Tick & SW Debounce"]
        TB3["Timer B3: 8 kHz Motor PWM (Trim Only)"]
        ADC["ADC12_B: 4-Channel Burst Sequencer"]
        SPI_B1["eUSCI_B1 SPI: DOGS104 LCD Driver"]
        GPIO["GPIO / Interrupt Controllers (P1..P6)"]
    end

    subgraph Sensors["Sensors & Peripherals"]
        THUMB["Thumbwheel Potentiometer (ADC A5 / P1.5)"] --> ADC
        IR_DET["Ground IR Phototransistors (ADC A2, A3 / P1.2, P1.3)"] --> ADC
        BAT_MON["Battery Voltage Divider (ADC A8 / P5.0)"] --> ADC
        IMU["Adafruit BNO055 9-DOF IMU (I2C: P2.0 SDA, P3.4 SCL)"]
        TOF["ST VL53L0X Time-of-Flight (I2C: P2.0 SDA, P3.4 SCL)"]
        FLOW["Seeed PMW3901 Optical Flow Bridge (I2C: 0x30)"]
        LCD["Electronic Assembly DOGS104 4-Line LCD"]
        AD2["Digilent Analog Discovery 2 (J9 Header / eUSCI_A0)"]
        PC_TERM["Host PC Terminal / Termite (J14 Header / eUSCI_A1)"]
    end

    subgraph Actuators["Actuators"]
        HBRIDGE --> MOT_L["Left DC Gearmotor"]
        HBRIDGE --> MOT_R["Right DC Gearmotor"]
        IR_EMIT["Center IR Ground Emitter (P2.2)"]
    end

    Microcontroller -->|SPI| LCD
    Microcontroller -->|Bit-Bang I2C| IMU
    Microcontroller -->|Bit-Bang I2C| TOF
    Microcontroller -->|Bit-Bang I2C| FLOW
    Microcontroller <-->|eUSCI_A0 UART P1.6/P1.7| AD2
    Microcontroller <-->|eUSCI_A1 UART P4.2/P4.3| PC_TERM
    TB3 -->|PWM Steering Trim| HBRIDGE
```

---

## 2. Hardware Abstraction Layer (HAL) Architecture

The software architecture is partitioned into four distinct layers: Hardware Register Layer, Hardware Abstraction Layer (HAL), Core Processing & Kinematics Engines, and Application/Mode Dispatcher.

```mermaid
flowchart TD
    subgraph AppLayer["Application Layer"]
        MAIN["Main Cooperative Loop (main.c)"]
        DISPATCH["Test Modes Dispatcher (test_modes.c)"]
        P7_FSM["Project 7 Circle FSM (motors.c)"]
        POLY_FSM["Inscribed Polygon FSM (test_modes.c)"]
    end

    subgraph ServiceLayer["Services & Control Engines"]
        PID["Closed-Loop Heading PID Controller (bno055.c)"]
        KINEMATICS["Kinematic Battery Time Compensation (motors.c)"]
        CALIB["Line Detector Calibration Engine (sensor.c)"]
        TELEMETRY["Display Formatting & 0.2s Clock (Display.c)"]
    end

    subgraph HAL["Hardware Abstraction Layer (HAL)"]
        HAL_MOTORS["Motors HAL: Dead-Time Guard & PWM (motors.c)"]
        HAL_DAC["Power Board HAL: SAC3 DAC Voltage (dac.c)"]
        HAL_I2C["I2C Bit-Bang HAL: BNO055 / VL53L0X / Flow (bno055.c)"]
        HAL_ADC["ADC Sequencer HAL: 4-Channel DMA-like Burst (sensor.c)"]
        HAL_SW["Switch HAL: Edge IRQ + Hardware Debounce (interupt_ports.c)"]
        HAL_LCD["LCD HAL: DOGS104 SPI Driver (Display.c, LCD.obj)"]
        HAL_UART["Dual UART HAL: Ring Buffers, Prescalers, Cross-Relay (serial.c)"]
    end

    subgraph RegLayer["Silicon & Peripheral Registers"]
        TB0_REG["Timer B0 (TB0CCR0, TB0CCR1, TB0CCR2)"]
        TB3_REG["Timer B3 (TB3CCR1..TB3CCR5)"]
        SAC3_REG["Smart Analog Combo 3 (SAC3DAT, SAC3DAC, SAC3OA)"]
        ADC_REG["ADC12_B (ADCCTL0..2, ADCMCTL0, ADCMEM0)"]
        PORT_REG["Digital I/O Ports (P1..P6 DIR, OUT, IN, IES, IE, IFG)"]
        USCI_REG["eUSCI_B1 SPI Registers"]
        USCI_A_REG["eUSCI_A0 / eUSCI_A1 UART Registers (UCAxCTLW0, BRW, MCTLW)"]
    end

    AppLayer --> ServiceLayer
    ServiceLayer --> HAL
    HAL --> RegLayer
```

---

## 3. Main Cooperative Scheduling & Preemption Model

The firmware operates on a single-priority preemptive interrupt model with a non-blocking cooperative foreground dispatch loop.

### 3.1 Execution Timing Model
* **Hardware Timebase:** `Timer0_B0_ISR` fires with hardware precision every 5.0 ms (200 Hz). It increments `time_ticks_5ms`, triggers a 10 ms 4-channel ADC sweep, pulses the green heartbeat LED every 500 ms, and posts the 200 ms LCD refresh flag.
* **Debounce Timebase:** `Timer0_B1_ISR` handles independent 50 ms tick intervals for SW1 (`TB0CCR1`) and SW2 (`TB0CCR2`), safely gating mechanical contact chatter before re-arming falling-edge interrupts.
* **Foreground Dispatcher:** `main()` executes continuous cooperative passes through:
  1. Test probe pin toggle (P3.0) for oscilloscope jitter measurements.
  2. Motor safety and H-Bridge polarity dead-time guard verification.
  3. Latch dispatch for switch press events (`switch_control`).
  4. Active test mode state machine execution (`switch_state_machine`).
  5. Physical LCD SPI update when 200 ms frame flag is asserted (`Display_Process`).

```mermaid
sequenceDiagram
    autonumber
    participant HW as Hardware Timers / Pins
    participant ISR as Interrupt Handlers (ISRs)
    participant FG as Foreground Loop (main.c)
    participant MOT as Motors & Actuators
    participant DISP as LCD Display

    HW->>ISR: TB0CCR0 Match (Every 5.0 ms)
    activate ISR
    ISR->>ISR: time_ticks_5ms++
    ISR->>HW: Trigger ADC Sweep (Every 10ms)
    ISR->>FG: Set update_display = TRUE (Every 200ms)
    deactivate ISR

    FG->>FG: Check_Motor_Safety()
    FG->>FG: switch_control() (Dispatch latched switch events)
    FG->>MOT: switch_state_machine() (Execute PID / FSM navigation)

    opt When update_display == TRUE
        FG->>DISP: Display_Process() -> SPI transfer 4 lines to LCD
        FG->>FG: update_display = FALSE
    end

    HW->>ISR: Pushbutton Press (P4.1 / P2.3 falling edge)
    activate ISR
    ISR->>ISR: Disable Port IE, blank LCD backlight
    ISR->>HW: Arm TB0CCR1 / CCR2 50ms Debounce Timer
    ISR->>FG: sw1_pressed_flag = TRUE
    deactivate ISR
    FG->>FG: Dispatch mode start / calibration step
```

---

## 4. Peripheral Pipelines & Subsystem Details

### 4.1 Dual Motor Power & Steering Architecture
**Critical Hardware Invariant:** Motor PWM duty cycle is **never** used for overall vehicle speed control. Speed is strictly governed by the analog DC voltage output from the LT1935 boost regulator, controlled by the MSP430 SAC3 12-bit DAC:
* **SAC3 Buffer Mode:** The internal 12-bit DAC drives an operational amplifier in unity-gain buffer mode (P3.5 / `OA3O`). Output voltage connects to the LT1935 feedback node (`FB_DAC`).
* **Inverted Control Characteristic:** Higher DAC count injects current into the LT1935 feedback divider, forcing the boost output down:
  - `DAC = 2725` $\implies \approx 2.0\text{V}$ (Minimum crawl voltage / safe startup)
  - `DAC = 2400` $\implies \approx 3.6\text{V}$ (Slow approach creep)
  - `DAC = 1800` $\implies \approx 4.9\text{V}$ (Nominal cruise speed)
  - `DAC = 1200` $\implies \approx 6.2\text{V}$ (High-speed sprint limit)
* **Steering Trim:** Timer B3 generates an 8 kHz PWM signal (`PWM_PERIOD = 1000`). Both motors run at 100% duty cycle (`PWM_FULL = 1000`) minus a calibrated differential steering trim on the faster motor (`RIGHT_STRAIGHT_TRIM = 49`) so the low-cost DC gearmotors track true straight lines.
* **H-Bridge Shoot-Through & Back-EMF Dead-Time Guard:** `Set_Left_Motor_xxx` and `Set_Right_Motor_xxx` enforce a mandatory 25 ms all-FETs-OFF dead-time (`P7_DEADTIME_TICKS = 5`) whenever a wheel transitions between Forward and Reverse, preventing destructive inductive kickback and shoot-through currents.

### 4.2 Multi-Sensor Fusion & Graceful Degradation
* **BNO055 9-DOF IMU:** Communicates over software bit-banged I2C on P2.0 (SDA) and P3.4 (SCL). Reads contiguous registers `0x18-0x1B` in a single 4-byte burst for atomic heading and yaw rate sampling. If disconnected or unpowered, probe initialization safely times out and all IMU-dependent modes gracefully lock out motor drive.
* **VL53L0X Time-of-Flight:** Single-shot ranging polled with a strict 36 ms hardware timeout budget. Auto-detects device ID `0xEE`.
* **PMW3901 Optical Flow:** Polls external Seeed SAMD21 bridge at I2C address `0x30` to integrate real-time $(X, Y)$ ground-plane odometry.

### 4.3 Serial Communication Subsystem (Homework 8 & Project 8)

The robot vehicle integrates two full-duplex hardware UART interfaces on the MSP430FR2355:
1. **`eUSCI_A0` (`UCA0`):** Mapped to Port 1 Pins `P1.6` (RX) and `P1.7` (TX), routed to the $5 \times 2$ right-angle header `J9` (IoT interface / Digilent AD2).
2. **`eUSCI_A1` (`UCA1`):** Mapped to Port 4 Pins `P4.2` (RX) and `P4.3` (TX), routed to the $2 \times 2$ straight header `J14` (eZ-FET USB backchannel debugger link to host PC).

#### 4.3.1 J14 / J9 Jumper Routing Configurations
```mermaid
flowchart LR
    subgraph HostPC["Host PC (Termite)"]
        USB_TX["USB PC TX"]
        USB_RX["USB PC RX"]
    end

    subgraph J14_Header["J14 Crossbar Switch"]
        P42["UCA1RXD (P4.2)"]
        P43["UCA1TXD (P4.3)"]
    end

    subgraph J9_Header["J9 Header / Loopback"]
        P16["UCA0RXD (P1.6)"]
        P17["UCA0TXD (P1.7)"]
        J9_LOOP["J9 Shorting Jumper"]
    end

    USB_TX --> P42
    P42 -->|eUSCI_A1 ISR| P17
    P17 --> J9_LOOP
    J9_LOOP --> P16
    P16 -->|eUSCI_A0 ISR| P43
    P43 --> USB_RX
```

#### 4.3.2 Baud Rate Modulation Calculations ($SMCLK = 8.0\text{ MHz}$)
In accordance with TI MSP430FR2355 User's Guide (SLAU445 Table 22-5), both UART ports use 16x oversampling (`UCOS16 = 1`) for noise immunity:
* **115,200 Baud:** $N = \frac{8,000,000}{115,200} = 69.4444$.
  - $\text{UCBRx} = \lfloor 69.4444 / 16 \rfloor = 4$.
  - $\text{UCFx} = \text{round}((4.3403 - 4) \times 16) = 5$.
  - $\text{UCSx} = 0x55$ (Fractional modulation).
  - Register values: `UCAxBRW = 4`, `UCAxMCTLW = 0x5551`.
* **460,800 Baud:** $N = \frac{8,000,000}{460,800} = 17.3611$.
  - $\text{UCBRx} = \lfloor 17.3611 / 16 \rfloor = 1$.
  - $\text{UCFx} = \text{round}((1.0851 - 1) \times 16) = 1$.
  - $\text{UCSx} = 0x4A$.
  - Register values: `UCAxBRW = 1`, `UCAxMCTLW = 0x4A11`.
* **Dynamic Reconfiguration:** Reconfiguration occurs on-the-fly without resetting the CPU by asserting `UCSWRST`, updating `BRW` and `MCTLW`, and clearing `UCSWRST`.

#### 4.3.3 Project 8 State Machine
```mermaid
stateDiagram-v2
    [*] --> WAITING: Boot / Mode 0 Selected
    WAITING --> WAITING: Idle (Line 1: "Waiting", Line 3: Baud)
    WAITING --> RECEIVED: 10-Char Command Arrives via J9/J14
    RECEIVED --> TRANSMIT: User Presses SW1
    TRANSMIT --> WAITING: Echo Sent (Line 1: "Transmit", Line 2: Cmd, CRLF Sent)
    
    WAITING --> WAITING: SW2 Pressed (Toggle 115.2k <-> 460.8k)
    RECEIVED --> RECEIVED: SW2 Pressed (Toggle Baud)
```

#### 4.3.4 Homework 8 State Machine
```mermaid
stateDiagram-v2
    [*] --> SPLASH: Mode 1 Selected
    SPLASH --> IDLE: 5.0 Seconds Elapses
    IDLE --> WAIT_TX: SW1 Pressed (115.2k) or SW2 Pressed (460.8k)
    WAIT_TX --> IDLE: 2.0s Timer Expires -> Transmit "NCSU  #1"
    IDLE --> RECEIVED: Loopback Received across J9 / J14
    RECEIVED --> IDLE: Line 1 Displays "NCSU  #1"
```

---

## 5. Memory Map & Footprint Optimization

The MSP430FR2355 architecture partitions physical address space into Ferroelectric RAM (FRAM) for non-volatile program code and static constants, and Static RAM (SRAM) for volatile stack and read/write variables:

```
Physical Address Space:
0x0000 - 0x0FFF : Peripheral Special Function Registers (SFRs)
0x2000 - 0x2FFF : SRAM (4,096 Bytes)
                  ├── 0x2000 - 0x2425 : .data & .bss Static Variables (1,061 Bytes)
                  ├── 0x2426 - 0x2DFF : Unallocated Free SRAM (2,522 Bytes)
                  └── 0x2E00 - 0x2FFF : Dedicated Execution Stack (512 Bytes)
0x8000 - 0xFFFF : FRAM (32,768 Bytes)
                  ├── 0x8000 - 0xD924 : Program Code (.text), Vector Tables & ROM Constants (.const) (22,820 Bytes)
                  └── 0xD925 - 0xFFFF : Free Program Space & Vector Table (9,820 Bytes Free)
```

### Storage Class Guidelines
1. **`const` Storage:** All lookup tables (e.g. `turntable_angles`, string literals, PID gain presets) are explicitly qualified with `const` to ensure they reside in FRAM rather than consuming SRAM.
2. **Zero Dynamic Heap:** Heap allocation (`malloc`, `free`) is strictly prohibited (`--heap_size=0`), eliminating SRAM fragmentation and memory leaks.
3. **512-Byte Hardened Stack:** Stack depth is guaranteed with a dedicated 512-byte reservation (`--stack_size=512`), providing $> 4\times$ margin above the deepest nested interrupt call tree (~92 bytes).
