//==============================================================================
// File Name: switch.c
// Description: Pushbutton interrupt management and non-locking Thumbwheel mode
//              dispatch for Project 09, Homework 09 (menus.c), and the I2C
//              sensor diagnostic suite.
//
// Author: Anthony Bianchi
// Date: November 2026
// Built with: Code Composer Studio v12+
//==============================================================================

#include "msp430.h"
#include <string.h>
#include "Include/macros.h"
#include "Include/ports.h"
#include "Include/functions.h"
#include "Include/sensor.h"
#include "Include/bno055.h"
#include "Include/vl53l0x.h"
#include "Include/optical_flow.h"
#include "Include/test_modes.h"
#include "Include/serial.h"
#include "Include/menus.h"
#include "Include/calibration.h"

extern volatile char state;
extern volatile char event;
extern volatile unsigned char sw1_pressed_flag;
extern volatile unsigned char sw2_pressed_flag;
extern volatile unsigned char display_changed;
extern volatile unsigned int DAC_data;

void Init_Switches(void)
{
    enable_switch_SW1();
    enable_switch_SW2();
}

void enable_switch_SW1(void)
{
    P4IFG &= ~SW1;
    P4IE  |= SW1;
}

void enable_switch_SW2(void)
{
    P2IFG &= ~SW2;
    P2IE  |= SW2;
}

void disable_switch_SW1(void)
{
    P4IE &= ~SW1;
}

void disable_switch_SW2(void)
{
    P2IE &= ~SW2;
}

//------------------------------------------------------------------------------
// Function: switch_control
// Description: Dispatches SW1 and SW2 actuation based on the active mode
//              without locking the thumbwheel across sensor diagnostic screens.
//------------------------------------------------------------------------------
void switch_control(void)
{
    if (!sw1_pressed_flag && !sw2_pressed_flag)
    {
        return;
    }

    Display_Trigger_Backlight();

    // Handle Switch 1 actuation (Band 0: advance boot / IP refresh)
    if (sw1_pressed_flag)
    {
        sw1_pressed_flag = FALSE;
        Project_9_Handle_SW1();
        display_changed = TRUE;
    }

    // Handle Switch 2 actuation (Band 0: emergency stop & ESP32 reset)
    if (sw2_pressed_flag)
    {
        sw2_pressed_flag = FALSE;
        Project_9_Handle_SW2();
        display_changed = TRUE;
    }
}

void Switches_Process(void)
{
    switch_control();
}

void switch_state_machine(void)
{
    Run_Selected_Test_Mode();
}
