//==============================================================================
// File Name: interrupts_timers.c
// Description: Timer B0 Interrupt Service Routines:
//              - Timer0_B0_ISR: 5ms system timebase, 10ms 4-channel ADC trigger,
//                               500ms heartbeat LED, and 200ms LCD + 0.2s clock
//              - Timer0_B1_ISR: SW1/SW2 independent 50ms hardware debounce and
//                               battery-gated DAC soft-start overflow ramp.
//
// Author: Anthony Bianchi
// Date: October 2026
// Built with: Code Composer Studio v12+
//==============================================================================

#include "msp430.h"
#include "Include/macros.h"
#include "Include/ports.h"
#include "Include/functions.h"
#include "Include/sensor.h"

volatile unsigned int time_ticks_5ms = STARTCOUNT;
volatile unsigned int time_change = RESET_STATE;
volatile unsigned int backlight_count = STARTCOUNT;
volatile unsigned int display_update_count = STARTCOUNT;

volatile unsigned int sw1_debounce_count = RESET_STATE;
volatile unsigned int sw2_debounce_count = RESET_STATE;
volatile unsigned char sw1_debounce_active = FALSE;
volatile unsigned char sw2_debounce_active = FALSE;

volatile unsigned int Time_Sequence = RESET_STATE;
volatile char one_time = RESET_STATE;

volatile unsigned int p7_time_tenths = STARTCOUNT;
volatile unsigned char p7_clock_running = FALSE;
volatile unsigned char dac_overflow_count = STARTCOUNT;

extern volatile unsigned char update_display;
extern volatile unsigned char display_changed;
extern volatile unsigned int DAC_data;
extern volatile unsigned int DAC_target;
extern volatile unsigned int update_display_count;
extern volatile unsigned int backlight_timer_ticks;

//------------------------------------------------------------------------------
// Function: Timer0_B0_ISR (Fires every 5 ms)
//------------------------------------------------------------------------------
#pragma vector = TIMER0_B0_VECTOR
__interrupt void Timer0_B0_ISR(void)
{
    static unsigned char adc_sample_divider = STARTCOUNT;
    static unsigned int green_blink_ticks = STARTCOUNT;

    TB0CCR0 += TB0CCR0_INTERVAL;

    time_ticks_5ms++;
    time_change = TIMECHANGEINIT;

    // Smart LCD Backlight auto-off countdown (5ms per tick -> 5.0s inactivity off)
    if (backlight_timer_ticks > 0)
    {
        if (--backlight_timer_ticks == 0)
        {
            TB3CCR1 = LCD_BACKLITE_OFF;
            P6OUT &= ~LCD_BACKLITE;
        }
    }

    // 5ms smooth DAC boost slew toward higher motor voltage (lower DAC count)
    if ((P2OUT & DAC_ENB) && (DAC_data > DAC_target))
    {
        if (DAC_data > (DAC_target + 80U))
        {
            DAC_data -= 80U;
        }
        else
        {
            DAC_data = DAC_target;
        }
        SAC3DAT = DAC_data;
    }

    // Trigger a 4-channel ADC sweep (Thumb -> Left -> Right -> Bat) every 10 ms
    if (++adc_sample_divider >= ADC_SAMPLE_TICKS)
    {
        adc_sample_divider = STARTCOUNT;
        if (!(ADCCTL1 & ADCBUSY))
        {
            adc_char = ADC_CHANNEL_THUMB;
            ADCCTL0 &= ~ADCENC;
            ADCMCTL0 = ADCINCH_5;
            ADCCTL0 |= ADCENC | ADCSC;
        }
    }

    // Blink LaunchPad Green LED every 500 ms as system heartbeat
    if (++green_blink_ticks >= GREENLEDBLINKRATE)
    {
        green_blink_ticks = STARTCOUNT;
        P6OUT ^= GRN_LED;
    }

    // Every 200 ms (40 * 5 ms): trigger LCD update and advance 0.2s run clock
    if (++update_display_count >= DISPLAY_TICKS_200MS)
    {
        update_display_count = STARTCOUNT;
        update_display = TRUE;

        if (p7_clock_running)
        {
            if (p7_time_tenths < MAX_TIMER_TENTHS)
            {
                p7_time_tenths += TIMER_STEP_0_2_SEC;
            }
            display_changed = TRUE;
        }

        one_time = ONE_TIME_VAL;
        if (++Time_Sequence > TIME_SEQUENCE_LIMIT)
        {
            Time_Sequence = RESET_STATE;
        }
    }
}

//------------------------------------------------------------------------------
// Function: Timer0_B1_ISR (SW1/SW2 Debounce + Battery-Gated DAC Overflow Ramp)
//------------------------------------------------------------------------------
#pragma vector = TIMER0_B1_VECTOR
__interrupt void Timer0_B1_ISR(void)
{
    switch (__even_in_range(TB0IV, TB0IV_TBIFG_MAX))
    {
        case TB0IV_NONE:
            break;

        case TB0IV_TBCCR1:
            TB0CCR1 += TB0CCR1_INTERVAL;
            if (sw1_debounce_active)
            {
                if (++sw1_debounce_count >= DEBOUNCE_THRESHOLD)
                {
                    sw1_debounce_active = FALSE;
                    TB0CCTL1 &= ~CCIE;
                    TB0CCTL1 &= ~CCIFG;

                    P4IFG &= ~SW1;
                    P4IE  |= SW1;

                    if (!sw2_debounce_active)
                    {
                        backlight_timer_ticks = LCD_BACKLITE_TIMEOUT_TICKS;
                        P6OUT |= LCD_BACKLITE;
                        TB3CCR1 = LCD_BACKLITE_DIM;
                    }
                }
            }
            break;

        case TB0IV_TBCCR2:
            TB0CCR2 += TB0CCR2_INTERVAL;
            if (sw2_debounce_active)
            {
                if (++sw2_debounce_count >= DEBOUNCE_THRESHOLD)
                {
                    sw2_debounce_active = FALSE;
                    TB0CCTL2 &= ~CCIE;
                    TB0CCTL2 &= ~CCIFG;

                    P2IFG &= ~SW2;
                    P2IE  |= SW2;

                    if (!sw1_debounce_active)
                    {
                        backlight_timer_ticks = LCD_BACKLITE_TIMEOUT_TICKS;
                        P6OUT |= LCD_BACKLITE;
                        TB3CCR1 = LCD_BACKLITE_DIM;
                    }
                }
            }
            break;

        case TB0IV_TBIFG:
            // Gate LT1935 DAC board enable on 2x 18650 battery presence (>= 5.00V).
            // When plugged into USB with batteries OFF for flashing, keep DAC_ENB
            // LOW so the LT1935 boost circuit never browns out the eZ-FET target rail.
            if (bat_voltage_hundredths < BAT_MIN_ENABLE_HUNDREDTHS)
            {
                P2OUT &= ~DAC_ENB;
                dac_overflow_count = STARTCOUNT;
                DAC_data = DAC_INIT_VALUE;
                SAC3DAT  = DAC_data;
            }
            else if (dac_overflow_count < DAC_ENABLE_OVERFLOWS)
            {
                dac_overflow_count++;
                if (dac_overflow_count == DAC_ENABLE_OVERFLOWS)
                {
                    P2OUT |= DAC_ENB;
                }
            }
            else if (DAC_data > DAC_target)
            {
                if ((DAC_data - DAC_RAMP_STEP) >= DAC_target)
                {
                    DAC_data -= DAC_RAMP_STEP;
                }
                else
                {
                    DAC_data = DAC_target;
                }
                SAC3DAT = DAC_data;
            }
            else
            {
                DAC_data = DAC_target;
                SAC3DAT  = DAC_data;
            }
            break;

        default:
            break;
    }
}
