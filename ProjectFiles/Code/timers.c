//==============================================================================
// File Name:    timers.c
// Description:  Timer B0 peripheral configuration and initialization routines
//               for periodic system timing and capture/compare channels.
//
// Author:       Anthony Bianchi
// Date:         October 2026
// Built with:   Code Composer Studio v12+
//==============================================================================

#include "msp430.h"
#include "Include/macros.h"
#include "Include/ports.h"
#include "Include/functions.h"

//------------------------------------------------------------------------------
// Function:    Init_Timers
// Description: Master entry point for initializing all system timers.
// Inputs:      None
// Outputs:     None
// Globals:     None
//------------------------------------------------------------------------------
void Init_Timers(void)
{
    Init_Timer_B0();
}

//------------------------------------------------------------------------------
// Function:    Init_Timer_B0
// Description: Configures Timer B0 in continuous mode:
//              - SMCLK source (8 MHz)
//              - Input divider /2 (ID__2)
//              - Expansion divider /8 (TBIDEX__8)
//              - Resulting timer clock = 500 kHz (2 us per tick)
//              - TB0CCR0: Configured for 50 ms tick, interrupt enabled (Backlight & system time)
//              - TB0CCR1: Configured for 50 ms tick, interrupt disabled (SW1 debounce)
//              - TB0CCR2: Configured for 50 ms tick, interrupt disabled (SW2 debounce)
//              - Overflow interrupt disabled
// Inputs:      None
// Outputs:     None
// Globals:     TB0CTL, TB0EX0, TB0CCR0, TB0CCTL0, TB0CCR1, TB0CCTL1,
//              TB0CCR2, TB0CCTL2
//------------------------------------------------------------------------------
void Init_Timer_B0(void)
{
    // Clear Timer B0 control registers
    TB0CTL = CLEAR_REGISTER;
    TB0EX0 = CLEAR_REGISTER;

    // Configure SMCLK, continuous mode, divide clock by 2, clear timer counter
    TB0CTL = TBSSEL__SMCLK | MC__CONTINOUS | ID__2 | TBCLR;

    // Expansion register: divide timer clock further by 8 (4 MHz -> 500 kHz)
    TB0EX0 = TBIDEX__8;

    // Capture Compare 0 Configuration (Backlight and system time base)
    TB0CCR0  = TB0CCR0_INTERVAL;
    TB0CCTL0 &= ~CCIFG;
    TB0CCTL0 |= CCIE;           // Enable CCR0 compare interrupt

    // Capture Compare 1 Configuration (SW1 debounce timer - enabled on press)
    TB0CCR1  = TB0CCR1_INTERVAL;
    TB0CCTL1 &= ~CCIFG;
    TB0CCTL1 &= ~CCIE;          // Initially disabled until SW1 actuation

    // Capture Compare 2 Configuration (SW2 debounce timer - enabled on press)
    TB0CCR2  = TB0CCR2_INTERVAL;
    TB0CCTL2 &= ~CCIFG;
    TB0CCTL2 &= ~CCIE;          // Initially disabled until SW2 actuation

    // Disable timer overflow interrupt and clear flag
    TB0CTL &= ~(TBIE | TBIFG);
}
