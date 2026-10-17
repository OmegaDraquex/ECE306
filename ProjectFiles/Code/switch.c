//==============================================================================
// File Name: switch.c
// Description: Pushbutton interrupt management, calibration wizard stepping,
//              Project 7 autonomous sequence initiation, emergency stop
//              handling, and active state machine dispatch.
//
// Author: Anthony Bianchi
// Date: October 2026
// Built with: Code Composer Studio v12+
//==============================================================================

#include "msp430.h"
#include <string.h>
#include "Include/macros.h"
#include "Include/ports.h"
#include "Include/functions.h"
#include "Include/sensor.h"

extern volatile char state;
extern volatile char event;
extern volatile unsigned char sw1_pressed_flag;
extern volatile unsigned char sw2_pressed_flag;
extern volatile unsigned char display_changed;

//------------------------------------------------------------------------------
// Function: Init_Switches
// Description: Clears any pending port interrupt flags and enables hardware
//              edge interrupts for Switch 1 (P4.1) and Switch 2 (P2.3).
// Inputs: None
// Outputs: None
// Globals: P4IFG, P4IE, P2IFG, P2IE
//------------------------------------------------------------------------------
void Init_Switches(void)
{
    enable_switch_SW1();
    enable_switch_SW2();
}

//------------------------------------------------------------------------------
// Function: enable_switch_SW1
// Description: Clears pending interrupt flag on Port 4 for SW1 and enables IRQ.
// Inputs: None
// Outputs: None
// Globals: P4IFG, P4IE
//------------------------------------------------------------------------------
void enable_switch_SW1(void)
{
    P4IFG &= ~SW1;
    P4IE  |= SW1;
}

//------------------------------------------------------------------------------
// Function: enable_switch_SW2
// Description: Clears pending interrupt flag on Port 2 for SW2 and enables IRQ.
// Inputs: None
// Outputs: None
// Globals: P2IFG, P2IE
//------------------------------------------------------------------------------
void enable_switch_SW2(void)
{
    P2IFG &= ~SW2;
    P2IE  |= SW2;
}

//------------------------------------------------------------------------------
// Function: disable_switch_SW1
// Description: Disables Port 4 interrupt generation for SW1.
// Inputs: None
// Outputs: None
// Globals: P4IE
//------------------------------------------------------------------------------
void disable_switch_SW1(void)
{
    P4IE &= ~SW1;
}

//------------------------------------------------------------------------------
// Function: disable_switch_SW2
// Description: Disables Port 2 interrupt generation for SW2.
// Inputs: None
// Outputs: None
// Globals: P2IE
//------------------------------------------------------------------------------
void disable_switch_SW2(void)
{
    P2IE &= ~SW2;
}

//------------------------------------------------------------------------------
// Function: switch_control
// Description: Cooperative foreground dispatcher for interrupt-latched switch
//              events:
//              - SW1 Press: Starts Project 7 autonomous circle navigation
//                           (automatically finalizes any pending calibration).
//              - SW2 Press:
//                * When idle (event == NONE): Advances through the Project 7
//                  Calibration Wizard (Live -> Ambient -> White -> Black ->
//                  Summary/Thresholds -> Live).
//                * When running (event != NONE): Executes an immediate
//                  Emergency Stop, halts the 0.2s clock, and turns off Emitter.
// Inputs: None
// Outputs: None
// Globals: sw1_pressed_flag, sw2_pressed_flag, event, P1OUT, display_changed
//------------------------------------------------------------------------------
void switch_control(void)
{
    // Handle Switch 1 actuation (Start Project 7 Autonomous Sequence)
    if (sw1_pressed_flag)
    {
        sw1_pressed_flag = FALSE;

        // If user pressed SW1 while on the Black calibration step, save it first
        if (cal_step == CAL_STEP_BLACK)
        {
            cal_black_left  = ADC_Left_Det;
            cal_black_right = ADC_Right_Det;
            Compute_Calibration_Thresholds();
            cal_step = CAL_STEP_SUMMARY;
        }

        P1OUT |= RED_LED;
        Start_Project_7();
    }

    // Handle Switch 2 actuation (Calibration Wizard when idle / E-Stop when moving)
    if (sw2_pressed_flag)
    {
        sw2_pressed_flag = FALSE;

        if (event != NONE)
        {
            // Vehicle is in motion or in run state: perform Emergency Stop
            Stop_Project_7();
            P1OUT &= ~RED_LED;
        }
        else
        {
            // Vehicle is idle: step through Ambient -> White -> Black calibration
            Advance_Calibration_Step();
        }
        display_changed = TRUE;
    }
}

//------------------------------------------------------------------------------
// Function: Switches_Process
// Description: Legacy wrapper calling switch_control() for compatibility.
// Inputs: None
// Outputs: None
// Globals: None
//------------------------------------------------------------------------------
void Switches_Process(void)
{
    switch_control();
}

//------------------------------------------------------------------------------
// Function: switch_state_machine
// Description: Dispatches foreground execution to the active project state
//              machine (Project 7 by default, retaining Project 6 and Project 5).
// Inputs: None
// Outputs: None
// Globals: event
//------------------------------------------------------------------------------
void switch_state_machine(void)
{
    switch (event)
    {
        case PROJECT7_RUN:
            Run_Project_7();
            break;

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