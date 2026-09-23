#include "Include/macros.h"
#include "msp430.h"
#include "Include/functions.h"

extern volatile char event;
extern volatile unsigned int Time_Sequence;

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

    /*
     * Only sample once for each timer update. This prevents the debounce
     * counter from running thousands of times faster than the timer.
     */
    if (last_time_sequence == Time_Sequence) {
        return;
    }

    last_time_sequence = Time_Sequence;

    /*
     * Buttons use pull-ups, so:
     *   1 = released
     *   0 = pressed
     */
    sw1_sample = (P4IN & SW1) ? TRUE : FALSE;
    sw2_sample = (P2IN & SW2) ? TRUE : FALSE;

    /*
     * SW1 debounce.
     */
    if (sw1_sample == sw1_last_sample) {
        if (sw1_count < DEBOUNCE_TICKS) {
            sw1_count++;
        }
    } else {
        sw1_count = 0;
        sw1_last_sample = sw1_sample;
    }

    if ((sw1_count >= DEBOUNCE_TICKS) &&
        (sw1_stable != sw1_sample)) {
        sw1_stable = sw1_sample;

        if (sw1_stable == FALSE) {
            event = STRAIGHT;
        }
    }

    /*
     * SW2 debounce.
     */
    if (sw2_sample == sw2_last_sample) {
        if (sw2_count < DEBOUNCE_TICKS) {
            sw2_count++;
        }
    } else {
        sw2_count = 0;
        sw2_last_sample = sw2_sample;
    }

    if ((sw2_count >= DEBOUNCE_TICKS) &&
        (sw2_stable != sw2_sample)) {
        sw2_stable = sw2_sample;

        if (sw2_stable == FALSE) {
            event = CIRCLE;
        }
    }
}

void switch_state_machine(void){
    switch (event){
      case STRAIGHT:
        Run_Straight();
        break;
      case CIRCLE:
        Run_Circle();
        break;
      case FIGURE8:
        Run_Figure8();
        break;
      case TRIANGLE:
        Run_Triangle();
        break;
      default:
        break;
    }
}