//==============================================================================
// File Name: timers.c
// Description: Timer B0 peripheral configuration and initialization routines.
//              Merges Project 6's 5ms precision system tick (TB0CCR0) with
//              Homework 6's independent switch debounce timers (TB0CCR1 for SW1,
//              TB0CCR2 for SW2) and Project 7's DAC soft-start overflow ramp.
//
// Author: Anthony Bianchi
// Date: October 2026
// Built with: Code Composer Studio v12+
//==============================================================================

#include "msp430.h"
#include "Include/macros.h"
#include "Include/ports.h"
#include "Include/functions.h"

//------------------------------------------------------------------------------
// Function: Init_Timers
// Description: Master entry point for initializing system timers.
// Inputs: None
// Outputs: None
// Globals: None
//------------------------------------------------------------------------------
void Init_Timers(void)
{
    Init_Timer_B0();
}

//------------------------------------------------------------------------------
// Function: Init_Timer_B0
// Description: Configures Timer B0 in continuous mode at 500 kHz:
//              - Clock source: SMCLK (8 MHz) / 2 [ID__2] / 8 [TBIDEX__8] = 500 kHz
//              - TB0CCR0: 5 ms interval (2,500 counts) for system timebase,
//                         10 ms ADC trigger, and 200 ms LCD / 0.2s clock refresh
//              - TB0CCR1: 50 ms interval (25,000 counts) for SW1 debounce
//              - TB0CCR2: 50 ms interval (25,000 counts) for SW2 debounce
//              - TBIE: Enabled initially for DAC soft-start ramp, then disabled
//                      automatically once DAC_data reaches DAC_TARGET_6V
// Inputs: None
// Outputs: None
// Globals: TB0CTL, TB0EX0, TB0CCR0, TB0CCTL0, TB0CCR1, TB0CCTL1,
//          TB0CCR2, TB0CCTL2
//------------------------------------------------------------------------------
void Init_Timer_B0(void)
{
    // Reset Timer B0 control registers before configuration
    TB0CTL = CLEAR_REGISTER;
    TB0EX0 = CLEAR_REGISTER;

    // SMCLK source, continuous count mode, divide by 2, clear counter
    TB0CTL = TBSSEL__SMCLK | MC__CONTINOUS | ID__2 | TBCLR;

    // Expansion divider: divide by 8 (4 MHz / 8 = 500 kHz timer clock)
    TB0EX0 = TBIDEX__8;

    // TB0CCR0: 5 ms periodic system tick (always enabled)
    TB0CCR0  = TB0CCR0_INTERVAL;
    TB0CCTL0 &= ~CCIFG;
    TB0CCTL0 |= CCIE;

    // TB0CCR1: 50 ms SW1 debounce timer (enabled on SW1 Port 4 interrupt)
    TB0CCR1  = TB0CCR1_INTERVAL;
    TB0CCTL1 &= ~CCIFG;
    TB0CCTL1 &= ~CCIE;

    // TB0CCR2: 50 ms SW2 debounce timer (enabled on SW2 Port 2 interrupt)
    TB0CCR2  = TB0CCR2_INTERVAL;
    TB0CCTL2 &= ~CCIFG;
    TB0CCTL2 &= ~CCIE;

    // Enable Timer B0 overflow interrupt for DAC power board soft-start ramp
    TB0CTL &= ~TBIFG;
    TB0CTL |= TBIE;
}
