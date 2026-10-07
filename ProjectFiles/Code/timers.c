//==============================================================================
// File Name:    timers.c
// Description:  Timer B0 configuration, hardware timing interrupts, periodic
//               time base generation (5ms tick), and ADC trigger scheduling.
//
// Author:       Anthony Bianchi
// Date:         October 2026
// Built with:   Code Composer Studio v12+
//==============================================================================

#include "msp430.h"
#include "Include/macros.h"
#include "Include/ports.h"
#include "Include/functions.h"
#include "Include/sensor.h"

// System timekeeping
volatile unsigned int time_ticks_5ms = 0;
volatile unsigned int time_change    = 0;

extern volatile unsigned char update_display;
extern volatile unsigned int update_display_count;

//------------------------------------------------------------------------------
// Function: Init_Timers
// Description: Master entry point for initializing all system timers.
//------------------------------------------------------------------------------
void Init_Timers(void)
{
    Init_Timer_B0();
}

//------------------------------------------------------------------------------
// Function: Init_Timer_B0
// Description: Configures Timer B0 in continuous mode with a 5 ms interrupt tick.
//              SMCLK (8MHz) / 2 [ID__2] / 8 [TBIDEX__8] = 500 kHz timer clock.
//              500,000 / 200 Hz (5 ms) = 2,500 count interval.
//------------------------------------------------------------------------------
void Init_Timer_B0(void)
{
    // Continuous mode, SMCLK source, divide by 2, clear timer counter
    TB0CTL = TBSSEL__SMCLK | MC__CONTINOUS | ID__2 | TBCLR;

    // Expansion register: divide timer clock further by 8 (4MHz -> 500kHz)
    TB0EX0 = TBIDEX__8;

    // Set first compare match 5 ms out
    TB0CCR0 = TB0CCR0_INTERVAL;

    // Enable CCR0 compare interrupt
    TB0CCTL0 |= CCIE;

    // Disable timer overflow interrupt and clear flags
    TB0CTL &= ~(TBIE | TBIFG);
}

//------------------------------------------------------------------------------
// Function: Timer0_B0_ISR
// Description: Dedicated ISR for Timer B0 CCR0 compare event (fires every 5 ms).
//              Updates system tick counters, triggers periodic ADC sweeps,
//              and manages LED blinking and display refresh intervals.
//------------------------------------------------------------------------------
#pragma vector = TIMER0_B0_VECTOR
__interrupt void Timer0_B0_ISR(void)
{
    static unsigned int blink_counter = STARTCOUNT;
    static unsigned char adc_sample_divider = 0;

    // Advance compare target by 2,500 counts for the next 5 ms interrupt
    TB0CCR0 += TB0CCR0_INTERVAL;

    time_change = TIMECHANGEINIT;
    time_ticks_5ms++;

    // Trigger an ADC conversion sweep every 10 ms (2 * 5 ms)
    if (++adc_sample_divider >= 2)
    {
        adc_sample_divider = 0;
        if (!(ADCCTL0 & ADCENC))
            {
                adc_char = ADC_CHANNEL_THUMB;
                ADCCTL0 &= ~ADCENC;
                ADCMCTL0 = ADCINCH_5;
                ADCCTL0 |= ADCENC | ADCSC;
            }
    }

    // Toggle Green LED every 500 ms (100 * 5 ms) as heartbeat indicator
    if (++blink_counter >= GREENLEDBLINKRATE)
    {
        blink_counter = STARTCOUNT;
        P6OUT ^= GRN_LED;
    }

    // Flag LCD update every 200 ms (40 * 5 ms)
    if (++update_display_count >= DISPLAY_TICKS_200MS)
    {
        update_display_count = STARTCOUNT;
        update_display = TRUE;
    }
}

//------------------------------------------------------------------------------
// Function: Timer0_B1_ISR
// Description: Vector handler for Timer B0 CCR1, CCR2, and overflow flags.
//              Implements Carlson's recommended switch-case jump table via TB0IV.
//------------------------------------------------------------------------------
#pragma vector = TIMER0_B1_VECTOR
__interrupt void Timer0_B1_ISR(void)
{
    switch (__even_in_range(TB0IV, 14))
    {
    case TB0IV_NONE:
        break;

    case TB0IV_TBCCR1:      // CCR1 compare/capture event
        break;

    case TB0IV_TBCCR2:      // CCR2 compare/capture event
        break;

    case TB0IV_TBIFG:       // Timer B0 overflow event
        break;

    default:
        break;
    }
}
