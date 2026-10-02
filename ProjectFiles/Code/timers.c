//==============================================================================
// File Name:    timers.c
// Description:
// Author:       Anthony Bianchi
// Date:         October 2026
// Built with:   Code Composer Studio v12+
//==============================================================================

#include "msp430.h"
#include "Include/macros.h"
#include "Include/functions.h"

volatile unsigned int time_ticks_5ms = 0;
volatile unsigned int time_change = 0;

extern volatile unsigned char update_display;
extern volatile unsigned int update_display_count;

void Init_Timers(void)
{
    Init_Timer_B0();
}

//------------------------------------------------------------------------------
// Configures Timer B0
// SMCLK (8MHz) / 2 [ID__2] / 8 [TBIDEX__8] = 500kHz
// 500,000 / 200Hz (5ms) = 2,500 counts
//------------------------------------------------------------------------------
void Init_Timer_B0(void)
{
    TB0CTL = TBSSEL__SMCLK;     // SMCLK clock source (8 MHz)
    TB0CTL |= TBCLR;            // Reset TB0R counter and dividers
    TB0CTL |= MC__CONTINOUS;    // Continuous mode (0 to 0xFFFF)
    TB0CTL |= ID__2;            // Divide clock by 2 (8MHz -> 4MHz)

    TB0EX0 = TBIDEX__8;         // Expansion register: divide by 8 (4MHz -> 500kHz)

    TB0CCR0 = TB0CCR0_INTERVAL; // 2500 counts for 5ms
    TB0CCTL0 |= CCIE;           // Enable CCR0 compare interrupt

    TB0CTL &= ~TBIE;            // Disable overflow interrupt
    TB0CTL &= ~TBIFG;           // Clear overflow flag
}

//------------------------------------------------------------------------------
// Timer B0 CCR0 ISR
//------------------------------------------------------------------------------
#pragma vector = TIMER0_B0_VECTOR
__interrupt void Timer0_B0_ISR(void)
{
    static unsigned int blink_counter = 0;

    // Advance compare target by 2500 counts for the next 5ms interrupt
    TB0CCR0 += TB0CCR0_INTERVAL;

    time_change = TIMECHANGEINIT;
    time_ticks_5ms++;

    // 500ms  LED
    if (++blink_counter >= GREENLEDBLINKRATE)
    {
        blink_counter = STARTCOUNT;
        P6OUT ^= GRN_LED;
    }

    // Refresh LCD every 200ms (40 * 5ms = 200ms)
    if (++update_display_count >= DISPLAY_TICKS_200MS)
    {
        update_display_count = STARTCOUNT;
        update_display = TRUE;
    }
}
