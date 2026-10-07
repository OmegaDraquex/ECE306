//==============================================================================
// File Name:    init.c
// Description:  System variable, tracking flag, and condition initialization
//               routines for safe startup state.
//
// Author:       Anthony Bianchi
// Date:         October 2026
// Built with:   Code Composer Studio v12+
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
extern unsigned int p6_state;
extern unsigned int p6_timer;

extern volatile unsigned int backlight_count;
extern volatile unsigned int display_update_count;
extern volatile unsigned int sw1_debounce_count;
extern volatile unsigned int sw2_debounce_count;
extern volatile unsigned char sw1_debounce_active;
extern volatile unsigned char sw2_debounce_active;
extern volatile unsigned int Time_Sequence;
extern volatile char one_time;

//------------------------------------------------------------------------------
// Function: Init_Conditions
// Description: Resets all global state machine variables, timers, movement
//              flags, and sensor variables to known safe defaults prior to
//              operating system execution.
//------------------------------------------------------------------------------
void Init_Conditions(void)
{
    wheel_move           = NO_MOVE;
    forward              = RESET_STATE;
    event                = NONE;
    state                = WAIT;

    time_ticks_5ms       = STARTCOUNT;
    time_change          = RESET_STATE;

    display_changed      = FALSE;
    update_display       = FALSE;
    update_display_count = STARTCOUNT;

    p5_state             = P5_IDLE;
    p5_timer             = STARTCOUNT;

    p6_state             = P6_IDLE;
    p6_timer             = STARTCOUNT;

    backlight_count      = STARTCOUNT;
    display_update_count = STARTCOUNT;
    sw1_debounce_count   = RESET_STATE;
    sw2_debounce_count   = RESET_STATE;
    sw1_debounce_active  = FALSE;
    sw2_debounce_active  = FALSE;
    Time_Sequence        = RESET_STATE;
    one_time             = RESET_STATE;

    ADC_Thumb            = RESET_STATE;
    ADC_Left_Det         = RESET_STATE;
    ADC_Right_Det        = RESET_STATE;
    adc_char             = ADC_CHANNEL_THUMB;
    adc_data_ready       = FALSE;
    emitter_state        = EMITTER_OFF;
}
