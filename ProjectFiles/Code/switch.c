//==============================================================================
// File Name:    switch.c
// Description:  Switch debouncing and state machine execution using the
//               Timer B0 5ms interrupt tick.
// Author:       Anthony Bianchi
// Date:         October 2026
// Built with:   Code Composer Studio v12+
//==============================================================================

#include "Include/macros.h"
#include "msp430.h"
#include "Include/functions.h"
#include <string.h>

extern volatile char state;
extern volatile char event;
extern volatile unsigned int time_ticks_5ms;
extern char display_line[4][11];
extern volatile unsigned char display_changed;

extern unsigned int p5_state;
extern unsigned int p5_timer;

#define DEBOUNCE_TICKS (4) // 4 * 5ms = 20ms debounce time

//------------------------------------------------------------------------------
// Function: Switches_Process
// Description: Debounces SW1 and SW2 using Timer B0 interrupt ticks.
//              SW1: Starts Project 5 with a 3-second delay.
//              SW2: Emergency Stop / Reset.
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

    // Sample once per 5ms interrupt tick
    if (last_time_tick == time_ticks_5ms) {
        return;
    }
    last_time_tick = time_ticks_5ms;

    // Active low (0 = pressed, 1 = released)
    sw1_sample = (P4IN & SW1) ? TRUE : FALSE;
    sw2_sample = (P2IN & SW2) ? TRUE : FALSE;

    /*
     * SW1 Debounce: Starts Project 5 with 3-second delay
     */
    if (sw1_sample == sw1_last_sample) {
        if (sw1_count < DEBOUNCE_TICKS) {
            sw1_count++;
        }
    } else {
        sw1_count = 0;
        sw1_last_sample = sw1_sample;
    }

    if ((sw1_count >= DEBOUNCE_TICKS) && (sw1_stable != sw1_sample)) {
        sw1_stable = sw1_sample;

        if (sw1_stable == FALSE) {
            // Arm and start Project 5 countdown
            P1OUT |= RED_LED;
            Start_Project_5();
        }
    }

    /*
     * SW2 Debounce: Emergency Stop / Reset
     */
    if (sw2_sample == sw2_last_sample) {
        if (sw2_count < DEBOUNCE_TICKS) {
            sw2_count++;
        }
    } else {
        sw2_count = 0;
        sw2_last_sample = sw2_sample;
    }

    if ((sw2_count >= DEBOUNCE_TICKS) && (sw2_stable != sw2_sample)) {
        sw2_stable = sw2_sample;

        if (sw2_stable == FALSE) {
            // Emergency Stop
            All_Motors_Off();
            event = NONE;
            p5_state = P5_IDLE;
            p5_timer = 0;
            strcpy(display_line[0], " STOPPED  ");
            strcpy(display_line[1], "PRESS SW1 ");
            display_changed = TRUE;
        }
    }
}

//------------------------------------------------------------------------------
// Function: switch_state_machine
// Description: Dispatches active motion sequence.
//------------------------------------------------------------------------------
void switch_state_machine(void)
{
    switch (event)
    {
    case PROJECT5_RUN:
        Run_Project_5();
        break;
    default:
        break;
    }
}
