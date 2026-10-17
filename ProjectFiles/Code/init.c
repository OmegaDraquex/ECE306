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

unsigned int wheel_move;
char forward;

extern volatile char event;
extern volatile char state;
extern volatile unsigned int time_ticks_5ms;
extern volatile unsigned int time_change;
extern volatile unsigned char display_changed;
extern volatile unsigned char update_display;
extern volatile unsigned int update_display_count;

extern unsigned int p5_state;
extern unsigned int p5_timer;
extern volatile unsigned char p6_state;
extern volatile unsigned int p6_timer;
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
// Inputs: None
// Outputs: None
// Globals: wheel_move, forward, event, state, time_ticks_5ms, time_change,
//          display_changed, update_display, update_display_count, p5_state,
//          p5_timer, p6_state, p6_timer, p7_state, p7_timer, p7_time_tenths,
//          p7_clock_running, backlight_count, display_update_count,
//          sw1_debounce_count, sw2_debounce_count, sw1_debounce_active,
//          sw2_debounce_active, sw1_pressed_flag, sw2_pressed_flag,
//          Time_Sequence, one_time, ADC_Thumb, ADC_Left_Det, ADC_Right_Det,
//          adc_char, adc_data_ready, emitter_state
//------------------------------------------------------------------------------
void Init_Conditions(void)
{
    wheel_move = NO_MOVE;
    forward = RESET_STATE;
    event = NONE;
    state = WAIT;

    time_ticks_5ms = STARTCOUNT;
    time_change = RESET_STATE;

    display_changed = FALSE;
    update_display = FALSE;
    update_display_count = STARTCOUNT;

    // Reset Project 5, Project 6, and Project 7 state machines
    p5_state = P5_IDLE;
    p5_timer = STARTCOUNT;

    p6_state = P6_IDLE;
    p6_timer = STARTCOUNT;

    p7_state = P7_IDLE;
    p7_timer = STARTCOUNT;
    p7_time_tenths = STARTCOUNT;
    p7_clock_running = FALSE;

    // Reset HW6 timer and switch interrupt debounce flags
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
