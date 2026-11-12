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
    unsigned char mode;

    if (!sw1_pressed_flag && !sw2_pressed_flag)
    {
        return;
    }

    Display_Trigger_Backlight();
    mode = Get_Selected_Test_Mode();

    // Handle Switch 1 actuation
    if (sw1_pressed_flag)
    {
        sw1_pressed_flag = FALSE;

        switch (mode)
        {
            case TEST_MODE_PROJECT_9:
                Project_9_Handle_SW1();
                break;

            case TEST_MODE_TOF_DIAG:
                Start_Test_Mode_7_TOF();
                break;

            case TEST_MODE_IMU_DIAG:
                Start_Test_Mode_0_Diag();
                break;

            case TEST_MODE_FLOW_DIAG:
                if (Is_Calibration_Active())
                {
                    Stop_Calibration();
                }
                else
                {
                    Start_Flow_15cm_Shuttle(SERIAL_PORT_UCA1);
                }
                break;

            case TEST_MODE_IR_CAL:
                Request_IR_Calibration_Step_Delayed();
                break;

            case TEST_MODE_MOTOR_SUITE:
                if (Is_Calibration_Active())
                {
                    Stop_Calibration();
                }
                else
                {
                    Start_Motor_Suite(SERIAL_PORT_UCA1);
                }
                break;

            case TEST_MODE_TURN_CAL:
                if (Is_Calibration_Active())
                {
                    Stop_Calibration();
                }
                else
                {
                    Start_Adaptive_Turn_Cal(SERIAL_PORT_UCA1);
                }
                break;

            case TEST_MODE_SLALOM:
                if (Is_Calibration_Active())
                {
                    Stop_Calibration();
                }
                else
                {
                    Start_Slalom_Navigator(SERIAL_PORT_UCA1);
                }
                break;

            case TEST_MODE_SYS_STATUS:
                display_changed = TRUE;
                break;

            case TEST_MODE_ROOMBA_MAP:
            default:
                if (Is_Calibration_Active())
                {
                    Stop_Calibration();
                }
                else
                {
                    Start_Roomba_15s_Map(SERIAL_PORT_UCA1);
                }
                break;
        }
        display_changed = TRUE;
    }

    // Handle Switch 2 actuation
    if (sw2_pressed_flag)
    {
        sw2_pressed_flag = FALSE;

        switch (mode)
        {
            case TEST_MODE_PROJECT_9:
                Project_9_Handle_SW2();
                break;

            case TEST_MODE_TOF_DIAG:
                Start_Test_Mode_7_TOF();
                break;

            case TEST_MODE_IMU_DIAG:
                Start_Test_Mode_0_Diag();
                break;

            case TEST_MODE_FLOW_DIAG:
                Stop_Calibration();
                Flow_Reset_Origin();
                break;

            case TEST_MODE_IR_CAL:
                Cancel_IR_Calibration_Delay();
                Init_Calibration();
                break;

            case TEST_MODE_MOTOR_SUITE:
            case TEST_MODE_TURN_CAL:
            case TEST_MODE_SLALOM:
            case TEST_MODE_SYS_STATUS:
            case TEST_MODE_ROOMBA_MAP:
            default:
                Stop_Calibration();
                All_Motors_Off();
                Set_DAC_Target(DAC_BRAKE_VALUE);
                break;
        }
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
