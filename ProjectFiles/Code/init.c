//==============================================================================
// File Name: init.c
// Description: System variable, tracking flag, calibration state, and timer
//              initialization routines for safe microcontroller startup.
//
// Author: Anthony Bianchi
// Date: October 2026
// Built with: Code Composer Studio v12+
//==============================================================================

#include "msp430.h"
#include "Include/functions.h"
#include "Include/macros.h"
#include "Include/ports.h"
#include "Include/sensor.h"
#include "Include/test_modes.h"

extern volatile char event;
extern volatile char state;
extern volatile unsigned int time_ticks_5ms;
extern volatile unsigned int time_change;
extern volatile unsigned char display_changed;
extern volatile unsigned char update_display;
extern volatile unsigned int update_display_count;

extern volatile unsigned char p7_state;
extern volatile unsigned int p7_timer;
extern volatile unsigned int p7_time_tenths;
extern volatile unsigned char p7_clock_running;

extern volatile unsigned int backlight_count;
extern volatile unsigned int display_update_count;
extern volatile unsigned int sw1_debounce_count;
extern volatile unsigned int sw2_debounce_count;
extern volatile unsigned char sw1_debounce_active;
extern volatile unsigned char sw2_debounce_active;
extern volatile unsigned char sw1_pressed_flag;
extern volatile unsigned char sw2_pressed_flag;
extern volatile unsigned int Time_Sequence;
extern volatile char one_time;

//------------------------------------------------------------------------------
// Function: Init_Conditions
// Description: Resets all global state machine variables, interrupt flags,
//              debounce counters, 0.2s display timer, and calibration presets
//              prior to entering the main operating loop.
//------------------------------------------------------------------------------
void Init_Conditions(void)
{
    event = NONE;
    state = WAIT;

    time_ticks_5ms = STARTCOUNT;
    time_change = RESET_STATE;

    display_changed = FALSE;
    update_display = FALSE;
    update_display_count = STARTCOUNT;

    // Reset Project 7 state machine
    p7_state = P7_IDLE;
    p7_timer = STARTCOUNT;
    p7_time_tenths = STARTCOUNT;
    p7_clock_running = FALSE;

    // Reset switch interrupt debounce flags
    backlight_count = STARTCOUNT;
    display_update_count = STARTCOUNT;
    sw1_debounce_count = RESET_STATE;
    sw2_debounce_count = RESET_STATE;
    sw1_debounce_active = FALSE;
    sw2_debounce_active = FALSE;
    sw1_pressed_flag = FALSE;
    sw2_pressed_flag = FALSE;
    Time_Sequence = RESET_STATE;
    one_time = RESET_STATE;

    // Reset ADC readings and initialize calibration thresholds
    ADC_Thumb = RESET_STATE;
    ADC_Left_Det = RESET_STATE;
    ADC_Right_Det = RESET_STATE;
    adc_char = ADC_CHANNEL_THUMB;
    adc_data_ready = FALSE;
    emitter_state = EMITTER_OFF;

    Init_Calibration();
}
