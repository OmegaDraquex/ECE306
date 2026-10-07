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

    ADC_Thumb            = RESET_STATE;
    ADC_Left_Det         = RESET_STATE;
    ADC_Right_Det        = RESET_STATE;
    adc_char             = ADC_CHANNEL_THUMB;
    adc_data_ready       = FALSE;
    emitter_state        = EMITTER_OFF;
}
