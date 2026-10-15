//==============================================================================
// File Name:    interrupts_timers.c
// Description:  Timer B0 interrupt service routines handling periodic LCD
//               backlight blinking (2.5 Hz / 200 ms), display update timing,
//               and independent capture/compare pushbutton debouncing
//               (TB0CCR1 for SW1, TB0CCR2 for SW2).
//
// Author:       Anthony Bianchi
// Date:         October 2026
// Built with:   Code Composer Studio v12+
//==============================================================================

#include "msp430.h"
#include "Include/macros.h"
#include "Include/ports.h"
#include "Include/functions.h"

// System timekeeping and debounce state variables
volatile unsigned int backlight_count       = STARTCOUNT;
volatile unsigned int display_update_count  = STARTCOUNT;
volatile unsigned int sw1_debounce_count    = RESET_STATE;
volatile unsigned int sw2_debounce_count    = RESET_STATE;
volatile unsigned char sw1_debounce_active  = FALSE;
volatile unsigned char sw2_debounce_active  = FALSE;
volatile unsigned int Time_Sequence         = RESET_STATE;
volatile char one_time                      = RESET_STATE;

extern volatile unsigned char update_display;
volatile unsigned int time_ticks_5ms        = STARTCOUNT;
volatile unsigned int time_change           = RESET_STATE;
//------------------------------------------------------------------------------
// Function:          Timer0_B0_ISR
// Description:       Dedicated Interrupt Service Routine for Timer B0 CCR0 compare
//                    events (fires every 50 ms). Manages LCD backlight blinking
//                    (toggles every 200 ms for 2.5 blinks/sec), signals 200 ms
//                    display refresh requests, and advances Time_Sequence.
// Interrupt Source:  Timer B0 CCR0 Compare Match
// Trigger Condition: TB0R counter reaching TB0CCR0 value (periodic 50 ms tick)
// Globals Used/Mod:  TB0CCR0 (mod), backlight_count (mod), P6OUT (mod),
//                    display_update_count (mod), update_display (mod),
//                    Time_Sequence (mod), one_time (mod)
// Local Variables:   None
//------------------------------------------------------------------------------
#pragma vector = TIMER0_B0_VECTOR
__interrupt void Timer0_B0_ISR(void)
{
    // Advance compare target by 25,000 counts (50 ms) for next interrupt
    TB0CCR0 += TB0CCR0_INTERVAL;

    // Toggle LCD Backlight every 200 ms (4 * 50 ms) to produce 2.5 blinks per second
    if (++backlight_count >= BLINK_RATE_TICKS)
    {
        backlight_count = STARTCOUNT;
        P6OUT ^= LCD_BACKLITE;
    }

    // Flag physical LCD display refresh every 200 ms (4 * 50 ms)
    if (++display_update_count >= DISPLAY_RATE_TICKS)
    {
        display_update_count = STARTCOUNT;
        update_display = TRUE;
    }

    // Maintain Time_Sequence timebase (increments each 50ms, resets at 250 counts)
    one_time = ONE_TIME_VAL;
    if (++Time_Sequence > TIME_SEQUENCE_LIMIT)
    {
        Time_Sequence = RESET_STATE;
    }
}

//------------------------------------------------------------------------------
// Function:          Timer0_B1_ISR
// Description:       Vector Interrupt Service Routine for Timer B0 CCR1, CCR2, and
//                    overflow flags via TB0IV. Handles independent debounce timing:
//                    - TB0CCR1 (Vector 0x02): Switch 1 debounce counting and re-enable
//                    - TB0CCR2 (Vector 0x04): Switch 2 debounce counting and re-enable
// Interrupt Source:  Timer B0 CCR1/CCR2 Compare Match or Timer Overflow (TB0IV)
// Trigger Condition: TB0R matching TB0CCR1 (SW1 debounce) or TB0CCR2 (SW2 debounce)
// Globals Used/Mod:  TB0CCR1 (mod), TB0CCR2 (mod), TB0CCTL1 (mod), TB0CCTL2 (mod),
//                    TB0CCTL0 (mod), sw1_debounce_count (mod), sw2_debounce_count (mod),
//                    sw1_debounce_active (mod), sw2_debounce_active (mod),
//                    P4IFG (mod), P4IE (mod), P2IFG (mod), P2IE (mod)
// Local Variables:   None
//------------------------------------------------------------------------------
#pragma vector = TIMER0_B1_VECTOR
__interrupt void Timer0_B1_ISR(void)
{
    switch (__even_in_range(TB0IV, TB0IV_TBIFG_MAX))
    {
    case TB0IV_NONE:
        break;

    case TB0IV_TBCCR1: // Switch 1 Debounce Timer Event (CCR1)
        TB0CCR1 += TB0CCR1_INTERVAL;
        if (sw1_debounce_active)
        {
            sw1_debounce_count++;
            if (sw1_debounce_count >= DEBOUNCE_THRESHOLD)
            {
                // Debounce interval expired: clear state and disable CCR1 interrupt
                sw1_debounce_active = FALSE;
                TB0CCTL1 &= ~CCIE;
                TB0CCTL1 &= ~CCIFG;

                // Clear any contact release bounce flags and re-enable SW1 interrupt
                P4IFG &= ~SW1;
                P4IE  |= SW1;

                // Re-enable backlight blinking only if SW2 is not currently debouncing
                if (!sw2_debounce_active)
                {
                    TB0CCTL0 |= CCIE;
                }
            }
        }
        break;

    case TB0IV_TBCCR2: // Switch 2 Debounce Timer Event (CCR2)
        TB0CCR2 += TB0CCR2_INTERVAL;
        if (sw2_debounce_active)
        {
            sw2_debounce_count++;
            if (sw2_debounce_count >= DEBOUNCE_THRESHOLD)
            {
                // Debounce interval expired: clear state and disable CCR2 interrupt
                sw2_debounce_active = FALSE;
                TB0CCTL2 &= ~CCIE;
                TB0CCTL2 &= ~CCIFG;

                // Clear any contact release bounce flags and re-enable SW2 interrupt
                P2IFG &= ~SW2;
                P2IE  |= SW2;

                // Re-enable backlight blinking only if SW1 is not currently debouncing
                if (!sw1_debounce_active)
                {
                    TB0CCTL0 |= CCIE;
                }
            }
        }
        break;

    case TB0IV_TBIFG: // Timer B0 overflow event
        break;

    default:
        break;
    }
}
