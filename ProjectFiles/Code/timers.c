//==============================================================================
// File Name:    timers.c
// Description:  Hardware timer configuration and Interrupt Service Routines (ISR)
//               providing independent, interrupt-driven timekeeping for Project 5.
//
// Author:       Anthony Bianchi
// Date:         October 2026
// Built with:   Code Composer Studio v12+
//==============================================================================

#include "msp430.h"
#include "Include/macros.h"
#include "Include/functions.h"

// Global Timing Variables
volatile unsigned int time_ticks_5ms = 0;
volatile unsigned char time_change = 0;

extern volatile unsigned char update_display;
extern volatile unsigned int update_display_count;

//------------------------------------------------------------------------------
// Function: Init_Timers
// Description: Master entry point to configure all hardware timers.
// Parameters: None
// Returns: None
//------------------------------------------------------------------------------
void Init_Timers(void)
{
    Init_Timer_B0();
}

//------------------------------------------------------------------------------
// Function: Init_Timer_B0
// Description: Initializes Timer B0 in Up mode to generate a periodic interrupt
//              every 5 milliseconds using SMCLK (8 MHz / 8 = 1 MHz).
//              Period = 5000 cycles / 1 MHz = 5.0 ms (200 ticks = 1 second).
// Parameters: None
// Returns: None
//------------------------------------------------------------------------------
void Init_Timer_B0(void)
{
    TB0CTL = TBSSEL__SMCLK | MC__UP | ID__8 | TBCLR; // SMCLK (8MHz) / 8 = 1MHz, Up mode, Clear TAR
    TB0CCR0 = TIMER_B0_CCR0_5MS;                     // 5000 - 1 = 4999 counts (5 ms period)
    TB0CCTL0 = CCIE;                                 // Enable TB0CCR0 interrupt
}

//------------------------------------------------------------------------------
// Function: Timer0_B0_ISR
// Description: Interrupt Service Routine for Timer B0 CCR0. Executes every 5 ms.
//              Sets the time_change flag for the foreground state machines and
//              triggers the LCD display refresh every 200 ms (40 ticks).
//------------------------------------------------------------------------------
#pragma vector = TIMER0_B0_VECTOR
__interrupt void Timer0_B0_ISR(void)
{
    // Acknowledge tick for foreground state machines
    time_change = 1;
    time_ticks_5ms++;

    // Refresh LCD every 200 ms (40 * 5 ms = 200 ms)
    if (++update_display_count >= DISPLAY_TICKS_200MS)
    {
        update_display_count = 0;
        update_display = TRUE;
    }
}