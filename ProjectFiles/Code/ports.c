//==============================================================================
// File Name:    ports.c
// Description:  Low-level microcontroller I/O port initialization routines
//               matching hardware schematic specifications.
//
// Author:       Anthony Bianchi
// Date:         October 2026
// Built with:   Code Composer Studio v12+
//==============================================================================

#include "msp430.h"
#include "Include/ports.h"
#include "Include/functions.h"
#include "Include/macros.h"

//------------------------------------------------------------------------------
// Function: Init_Ports
// Description: Master port configuration entry point. Invokes individual
//              subroutines for Ports 1 through 6 to set pin directions,
//              output latches, pull-up/down resistors, and function select registers.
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
//              - P1.0: RED_LED (Output)
//              - P1.1: A1_SEEED (Analog input)
//              - P1.2: V_DETECT_L (Analog input A2 - Left IR detector)
//              - P1.3: V_DETECT_R (Analog input A3 - Right IR detector)
//              - P1.4: A4_SEEED (Analog input)
//              - P1.5: V_THUMB (Analog input A5 - Thumbwheel)
//              - P1.6: UCA0RXD (eUSCI_A0 UART RX)
//              - P1.7: UCA0TXD (eUSCI_A0 UART TX)
//------------------------------------------------------------------------------
void Init_Port1(void)
{
    P1OUT  = P1OUT_INIT;
    P1DIR  = P1DIR_INIT;
    P1SEL0 = P1SEL0_INIT;
    P1SEL1 = P1SEL1_INIT;
    P1REN  = P1REN_INIT;
}

//------------------------------------------------------------------------------
// Function: Init_Port2
// Description: Configures Port 2:
//              - P2.0: SLOW_CLK (Input)
//              - P2.1: CHECK_BAT (Output low)
//              - P2.2: IR_LED (Output low - Center IR emitter drive)
//              - P2.3: SW2 (Input with internal pull-up resistor)
//              - P2.4: IOT_RUN_CPU (Output high)
//              - P2.5: DAC_ENB (Output high - Power supply boost enable)
//              - P2.6: LFXOUT (32.768 kHz crystal output)
//              - P2.7: LFXIN (32.768 kHz crystal input)
//------------------------------------------------------------------------------
void Init_Port2(void)
{
    P2OUT  = P2OUT_INIT;
    P2DIR  = P2DIR_INIT;
    P2SEL0 = P2SEL0_INIT;
    P2SEL1 = P2SEL1_INIT;
    P2REN  = P2REN_INIT;
    P2IES  = P2IES_INIT;   // High-to-low edge interrupt transition
    P2IFG  = P2IFG_INIT;   // Clear pending interrupt flags
    P2IE   = P2IE_INIT;    // Enable Port 2 interrupt for SW2
}

//------------------------------------------------------------------------------
// Function: Init_Port3
// Description: Configures Port 3:
//              - P3.0: TEST_PROBE (GPIO Output for oscilloscope loop monitoring)
//              - P3.1: OA2O / DAC_CNTL (Analog op-amp connection)
//              - P3.2: OA2N (Analog op-amp inverting input)
//              - P3.3: OA2P (Analog op-amp non-inverting input)
//              - P3.4: SMCLK (Clock output pin)
//              - P3.5: OA3O / DAC_CNTL1 (Analog op-amp connection)
//              - P3.6: IOT_LINK_CPU (Input)
//              - P3.7: IOT_EN_CPU (Output high)
//------------------------------------------------------------------------------
void Init_Port3(void)
{
    P3OUT  = P3OUT_INIT;
    P3DIR  = P3DIR_INIT;
    P3SEL0 = P3SEL0_INIT;
    P3SEL1 = P3SEL1_INIT;
    P3REN  = P3REN_INIT;
}

//------------------------------------------------------------------------------
// Function: Init_Port4
// Description: Configures Port 4:
//              - P4.0: RESET_LCD (Output high - active low reset)
//              - P4.1: SW1 (Input with internal pull-up resistor)
//              - P4.2: UCA1RXD (Backchannel UART RX)
//              - P4.3: UCA1TXD (Backchannel UART TX)
//              - P4.4: UCB1_CS_LCD (Output high - active low SPI CS)
//              - P4.5: UCB1CLK (SPI clock)
//              - P4.6: UCB1SIMO (SPI SIMO)
//              - P4.7: UCB1SOMI (SPI SOMI)
//------------------------------------------------------------------------------
void Init_Port4(void)
{
    P4OUT  = P4OUT_INIT;
    P4DIR  = P4DIR_INIT;
    P4SEL0 = P4SEL0_INIT;
    P4SEL1 = P4SEL1_INIT;
    P4REN  = P4REN_INIT;
    P4IES  = P4IES_INIT;   // High-to-low edge interrupt transition
    P4IFG  = P4IFG_INIT;   // Clear pending interrupt flags
    P4IE   = P4IE_INIT;    // Enable Port 4 interrupt for SW1
}

//------------------------------------------------------------------------------
// Function: Init_Port5
// Description: Configures Port 5:
//              - P5.0: V_BAT (Analog input A8)
//              - P5.1: V_5_0 (Analog input A9)
//              - P5.2: V_DAC (Analog input A10)
//              - P5.3: V_3_3 (Analog input A11)
//              - P5.4: IOT_BOOT_CPU (Output low)
//------------------------------------------------------------------------------
void Init_Port5(void)
{
    P5OUT  = P5OUT_INIT;
    P5DIR  = P5DIR_INIT;
    P5SEL0 = P5SEL0_INIT;
    P5SEL1 = P5SEL1_INIT;
    P5REN  = P5REN_INIT;
}

//------------------------------------------------------------------------------
// Function: Init_Port6
// Description: Configures Port 6:
//              - P6.0: LCD_BACKLITE (Output high - display backlight enabled)
//              - P6.1: R_FORWARD (Timer B3.2 PWM output)
//              - P6.2: R_REVERSE (Timer B3.3 PWM output)
//              - P6.3: L_FORWARD (Timer B3.4 PWM output)
//              - P6.4: L_REVERSE (Timer B3.5 PWM output)
//              - P6.5: P6_5 (Output low)
//              - P6.6: GRN_LED (Output low - Launchpad Green LED)
//------------------------------------------------------------------------------
void Init_Port6(void)
{
    P6OUT  = P6OUT_INIT;
    P6DIR  = P6DIR_INIT;
    P6SEL0 = P6SEL0_INIT;
    P6SEL1 = P6SEL1_INIT;
    P6REN  = P6REN_INIT;
}
