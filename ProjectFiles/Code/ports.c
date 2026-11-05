//==============================================================================
// File Name: ports.c
// Description: Low-level microcontroller I/O port initialization routines
//              matching the Fall 2026 ECE 306 Control Board schematic.
//              Uses atomic PxSELC register writes for analog pins and
//              configures edge-triggered port interrupts for SW1 and SW2.
//
// Author: Anthony Bianchi
// Date: October 2026
// Built with: Code Composer Studio v12+
//==============================================================================

#include "msp430.h"
#include "Include/ports.h"
#include "Include/functions.h"
#include "Include/macros.h"

//------------------------------------------------------------------------------
// Function: Init_Ports
// Description: Master port configuration entry point. Invokes individual
//              subroutines for Ports 1 through 6 to set pin directions,
//              output latches, pull-up resistors, function select registers,
//              and switch interrupt enables.
// Inputs: None
// Outputs: None
// Globals: None
//------------------------------------------------------------------------------
void Init_Ports(void)
{
    Init_Port1();
    Init_Port2();
    Init_Port3();
    Init_Port4();
    Init_Port5();
    Init_Port6();
}

//------------------------------------------------------------------------------
// Function: Init_Port1
// Description: Configures Port 1:
//              - P1.0: RED_LED (GPIO Output low)
//              - P1.1: A1_SEEED (Analog input A1 via P1SELC)
//              - P1.2: V_DETECT_L (Analog input A2 - Left IR detector)
//              - P1.3: V_DETECT_R (Analog input A3 - Right IR detector)
//              - P1.4: A4_SEEED (Analog input A4 via P1SELC)
//              - P1.5: V_THUMB (Analog input A5 - Thumbwheel potentiometer)
//              - P1.6: UCA0RXD (eUSCI_A0 UART RX)
//              - P1.7: UCA0TXD (eUSCI_A0 UART TX)
// Inputs: None
// Outputs: None
// Globals: P1OUT, P1DIR, P1SEL0, P1SEL1, P1SELC, P1REN
//------------------------------------------------------------------------------
void Init_Port1(void)
{
    P1OUT  = P1OUT_INIT;
    P1DIR  = P1DIR_INIT;
    P1SEL0 = P1SEL0_INIT;
    P1SEL1 = P1SEL1_INIT;
    // Set both SEL0 and SEL1 simultaneously for ADC pins (Carlson requirement)
    P1SELC |= P1SELC_ANALOG_PINS;
    P1REN  = P1REN_INIT;
}

//------------------------------------------------------------------------------
// Function: Init_Port2
// Description: Configures Port 2:
//              - P2.0: SLOW_CLK (GPIO Input)
//              - P2.1: CHECK_BAT (GPIO Output low)
//              - P2.2: IR_LED (GPIO Output low - Center IR emitter LED drive)
//              - P2.3: SW2 (GPIO Input with pull-up resistor & falling-edge IRQ)
//              - P2.4: IOT_RUN_CPU (GPIO Output high)
//              - P2.5: DAC_ENB (GPIO Output low initially, enabled in timer ISR)
//              - P2.6: LFXOUT (32.768 kHz crystal output)
//              - P2.7: LFXIN (32.768 kHz crystal input)
// Inputs: None
// Outputs: None
// Globals: P2OUT, P2DIR, P2SEL0, P2SEL1, P2REN, P2IES, P2IFG, P2IE
//------------------------------------------------------------------------------
void Init_Port2(void)
{
    P2OUT  = P2OUT_INIT;
    P2DIR  = P2DIR_INIT;
    P2SEL0 = P2SEL0_INIT;
    P2SEL1 = P2SEL1_INIT;
    P2REN  = P2REN_INIT;
    P2IES  = P2IES_INIT;  // High-to-low edge interrupt transition for SW2
    P2IFG  = P2IFG_INIT;  // Clear pending Port 2 interrupt flags
    P2IE   = P2IE_INIT;   // Enable Port 2 interrupt for SW2
}

//------------------------------------------------------------------------------
// Function: Init_Port3
// Description: Configures Port 3:
//              - P3.0: TEST_PROBE (GPIO Output for oscilloscope loop timing)
//              - P3.1: OA2O (Analog op-amp output)
//              - P3.2: OA2N (Analog op-amp inverting input)
//              - P3.3: OA2P (Analog op-amp non-inverting input)
//              - P3.4: SMCLK (SMCLK clock output)
//              - P3.5: DAC_CNTL / OA3O (SAC3 DAC buffer output to LT1935 FB_DAC)
//              - P3.6: IOT_LINK_CPU (GPIO Output low - IoT Link LED)
//              - P3.7: IOT_EN_CPU (GPIO Output low initially - ESP32 Reset)
// Inputs: None
// Outputs: None
// Globals: P3OUT, P3DIR, P3SEL0, P3SEL1, P3SELC, P3REN
//------------------------------------------------------------------------------
void Init_Port3(void)
{
    P3OUT  = P3OUT_INIT;
    P3DIR  = P3DIR_INIT;
    P3SEL0 = P3SEL0_INIT;
    P3SEL1 = P3SEL1_INIT;
    P3SELC |= P3SELC_ANALOG_PINS;
    P3REN  = P3REN_INIT;
}

//------------------------------------------------------------------------------
// Function: Init_Port4
// Description: Configures Port 4:
//              - P4.0: RESET_LCD (GPIO Output high - active low reset)
//              - P4.1: SW1 (GPIO Input with pull-up resistor & falling-edge IRQ)
//              - P4.2: UCA1RXD (Backchannel UART RX)
//              - P4.3: UCA1TXD (Backchannel UART TX)
//              - P4.4: UCB1_CS_LCD (GPIO Output high - active low SPI CS)
//              - P4.5: UCB1CLK (SPI clock)
//              - P4.6: UCB1SIMO (SPI SIMO)
//              - P4.7: UCB1SOMI (SPI SOMI)
// Inputs: None
// Outputs: None
// Globals: P4OUT, P4DIR, P4SEL0, P4SEL1, P4REN, P4IES, P4IFG, P4IE
//------------------------------------------------------------------------------
void Init_Port4(void)
{
    P4OUT  = P4OUT_INIT;
    P4DIR  = P4DIR_INIT;
    P4SEL0 = P4SEL0_INIT;
    P4SEL1 = P4SEL1_INIT;
    P4REN  = P4REN_INIT;
    P4IES  = P4IES_INIT;  // High-to-low edge interrupt transition for SW1
    P4IFG  = P4IFG_INIT;  // Clear pending Port 4 interrupt flags
    P4IE   = P4IE_INIT;   // Enable Port 4 interrupt for SW1
}

//------------------------------------------------------------------------------
// Function: Init_Port5
// Description: Configures Port 5:
//              - P5.0: V_BAT (Analog input A8)
//              - P5.1: V_5_0 (Analog input A9)
//              - P5.2: V_DAC (Analog input A10)
//              - P5.3: V_3_3 (Analog input A11)
//              - P5.4: IOT_BOOT_CPU (GPIO Output high - must remain high!)
// Inputs: None
// Outputs: None
// Globals: P5OUT, P5DIR, P5SEL0, P5SEL1, P5SELC, P5REN
//------------------------------------------------------------------------------
void Init_Port5(void)
{
    P5OUT  = P5OUT_INIT;
    P5DIR  = P5DIR_INIT;
    P5SEL0 = P5SEL0_INIT;
    P5SEL1 = P5SEL1_INIT;
    P5SELC |= P5SELC_ANALOG_PINS;
    P5REN  = P5REN_INIT;
}

//------------------------------------------------------------------------------
// Function: Init_Port6
// Description: Configures Port 6:
//              - P6.0: LCD_BACKLITE (GPIO Output high - display backlight ON)
//              - P6.1: R_FORWARD (Timer B3.2 PWM output)
//              - P6.2: R_REVERSE (Timer B3.3 PWM output)
//              - P6.3: L_FORWARD (Timer B3.4 PWM output)
//              - P6.4: L_REVERSE (Timer B3.5 PWM output)
//              - P6.5: P6_5 (GPIO Output low)
//              - P6.6: GRN_LED (GPIO Output low - LaunchPad Green LED)
// Inputs: None
// Outputs: None
// Globals: P6OUT, P6DIR, P6SEL0, P6SEL1, P6REN
//------------------------------------------------------------------------------
void Init_Port6(void)
{
    P6OUT  = P6OUT_INIT;
    P6DIR  = P6DIR_INIT;
    P6SEL0 = P6SEL0_INIT;
    P6SEL1 = P6SEL1_INIT;
    P6REN  = P6REN_INIT;
}
