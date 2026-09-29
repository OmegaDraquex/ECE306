//==============================================================================
// File Name:    switches.c
//==============================================================================
#include "Include/macros.h"
#include "msp430.h"
#include "Include/functions.h"
#include <string.h>

extern volatile char state;
extern volatile char event;
extern volatile unsigned int Time_Sequence;
extern char display_line[4][11];
extern volatile unsigned char display_changed;
#define DEBOUNCE_TICKS (4)

void Switches_Process(void)
{
    static unsigned int last_time_sequence = 0;
    static unsigned char sw1_last_sample = TRUE;
    static unsigned char sw2_last_sample = TRUE;
    static unsigned char sw1_stable = TRUE;
    static unsigned char sw2_stable = TRUE;
    static unsigned char sw1_count = 0;
    static unsigned char sw2_count = 0;
    
    unsigned char sw1_sample;
    unsigned char sw2_sample;

    if (last_time_sequence == Time_Sequence) {
        return;
    }
    last_time_sequence = Time_Sequence;

    sw1_sample = (P4IN & SW1) ? TRUE : FALSE;
    sw2_sample = (P2IN & SW2) ? TRUE : FALSE;

    /* SW1 Debounce */
    if (sw1_sample == sw1_last_sample) {
        if (sw1_count < DEBOUNCE_TICKS) sw1_count++;
    } else {
        sw1_count = 0;
        sw1_last_sample = sw1_sample;
    }

    if ((sw1_count >= DEBOUNCE_TICKS) && (sw1_stable != sw1_sample)) {
        sw1_stable = sw1_sample;

        // HW 5: Pressing SW1 outputs SMCLK to Port 3.4
        if (sw1_stable == FALSE) {
            Init_Port3(USE_SMCLK);
            strcpy(display_line[0], "SMCLK ON  ");
            display_changed = TRUE;
        }
    }

    /* SW2 Debounce */
    if (sw2_sample == sw2_last_sample) {
        if (sw2_count < DEBOUNCE_TICKS) sw2_count++;
    } else {
        sw2_count = 0;
        sw2_last_sample = sw2_sample;
    }

    if ((sw2_count >= DEBOUNCE_TICKS) && (sw2_stable != sw2_sample)) {
        sw2_stable = sw2_sample;

        // HW 5: Pressing SW2 reverts Port 3.4 back to GPIO
        if (sw2_stable == FALSE) {
            Init_Port3(USE_GPIO);
            strcpy(display_line[0], "GPIO ON   ");
            display_changed = TRUE;
        }
    }
}
