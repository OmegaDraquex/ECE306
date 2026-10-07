//==============================================================================
// File Name:    switch.c
// Description:  Pushbutton debouncing (SW1 and SW2) using Timer B0 5ms ticks,
//               Project 6 initiation, manual Emitter toggle mode, and
//               active motion state machine dispatch.
//
// Author:       Anthony Bianchi
// Date:         October 2026
// Built with:   Code Composer Studio v12+
//==============================================================================

#include "Include/macros.h"
#include "msp430.h"
#include "Include/ports.h"
#include "Include/functions.h"
#include "Include/sensor.h"
#include <string.h>

extern volatile char state;
extern volatile char event;
extern volatile unsigned int time_ticks_5ms;
extern char display_line[4][11];
extern volatile unsigned char display_changed;

extern unsigned int p5_state;
extern unsigned int p5_timer;
extern unsigned int p6_state;
extern unsigned int p6_timer;

//------------------------------------------------------------------------------
// Function: Switches_Process
// Description: Debounces SW1 and SW2 using 5ms timer ticks (4 ticks = 20ms).
//              SW1: Starts Project 6 autonomous circle navigation.
//              SW2: Emergency Stop if moving; Toggles IR Emitter if idle.
//------------------------------------------------------------------------------
void Switches_Process(void)
{
    static unsigned int last_time_tick = 0;
    static unsigned char sw1_last_sample = TRUE;
    static unsigned char sw2_last_sample = TRUE;
    static unsigned char sw1_stable = TRUE;
    static unsigned char sw2_stable = TRUE;
    static unsigned char sw1_count = 0;
    static unsigned char sw2_count = 0;
    unsigned char sw1_sample;
    unsigned char sw2_sample;

    // Sample once per 5 ms interrupt tick
    if (last_time_tick == time_ticks_5ms)
    {
        return;
    }
    last_time_tick = time_ticks_5ms;

    // Read active-low button states (0 = pressed, 1 = released)
    sw1_sample = (P4IN & SW1) ? TRUE : FALSE;
    sw2_sample = (P2IN & SW2) ? TRUE : FALSE;

    /*
     * SW1 Debouncing (Starts Project 6 Autonomous Sequence)
     */
    if (sw1_sample == sw1_last_sample)
    {
        if (sw1_count < DEBOUNCE_TICKS)
        {
            sw1_count++;
        }
    }
    else
    {
        sw1_count = 0;
        sw1_last_sample = sw1_sample;
    }

    if ((sw1_count >= DEBOUNCE_TICKS) && (sw1_stable != sw1_sample))
    {
        sw1_stable = sw1_sample;

        // Trigger on button press (falling edge to ground)
        if (sw1_stable == FALSE)
        {
            P1OUT |= RED_LED;
            Start_Project_6();
        }
    }

    /*
     * SW2 Debouncing (Dual Function: Emergency Stop when running, Emitter Toggle when idle)
     */
    if (sw2_sample == sw2_last_sample)
    {
        if (sw2_count < DEBOUNCE_TICKS)
        {
            sw2_count++;
        }
    }
    else
    {
        sw2_count = 0;
        sw2_last_sample = sw2_sample;
    }

    if ((sw2_count >= DEBOUNCE_TICKS) && (sw2_stable != sw2_sample))
    {
        sw2_stable = sw2_sample;

        // Trigger on button press (falling edge to ground)
        if (sw2_stable == FALSE)
        {
            if (event != NONE)
            {
                // Active motion in progress: Immediate Emergency Stop
                All_Motors_Off();
                event = NONE;
                p5_state = P5_IDLE;
                p5_timer = 0;
                p6_state = P6_IDLE;
                p6_timer = 0;
                P1OUT &= ~RED_LED;

                strcpy(display_line[LINE_1], " STOPPED  ");
                strcpy(display_line[LINE_2], "PRESS SW1 ");
                strcpy(display_line[LINE_3], "  TO RUN  ");
                strcpy(display_line[LINE_4], "SW2:EM TOG");
                display_changed = TRUE;
            }
            else
            {
                // System is idle: Toggle IR Emitter for TA grading demonstration
                Emitter_Toggle();
                display_changed = TRUE;
            }
        }
    }
}

//------------------------------------------------------------------------------
// Function: switch_state_machine
// Description: Dispatches execution to the active project sequence.
//------------------------------------------------------------------------------
void switch_state_machine(void)
{
    switch (event)
    {
    case PROJECT6_RUN:
        Run_Project_6();
        break;

    case PROJECT5_RUN:
        Run_Project_5();
        break;

    default:
        break;
    }
}
