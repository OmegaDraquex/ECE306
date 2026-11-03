//==============================================================================
// File Name: switch.c
// Description: Pushbutton interrupt management, Thumbwheel test mode dispatch,
//              Project 7 autonomous sequence initiation, and emergency stop
//              handling for Project 8.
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
#include "Include/vl53l0x.h"
#include "Include/optical_flow.h"
#include "Include/test_modes.h"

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
// Description: Dispatches SW1 and SW2 actuation based on active test mode.
//------------------------------------------------------------------------------
void switch_control(void)
{
    unsigned char mode;

    if (!sw1_pressed_flag && !sw2_pressed_flag)
    {
        return;
    }

    mode = Get_Selected_Test_Mode();

    // Handle Switch 1 actuation
    if (sw1_pressed_flag)
    {
        sw1_pressed_flag = FALSE;

        if (mode == TEST_MODE_PROJECT_8)
        {
            Project_8_Handle_SW1();
            display_changed = TRUE;
            return;
        }
        else if (mode == TEST_MODE_HW_8)
        {
            Homework_8_Handle_SW1();
            display_changed = TRUE;
            return;
        }
        else if (mode == TEST_MODE_FLOW_DIAG)
        {
            Flow_Reset_Origin();
            display_changed = TRUE;
            return;
        }

        if (test_mode_running)
        {
            // If in Mode 3 (Stiction / Min Speed Calibrator), SW1 latches or saves
            if (current_test_mode == TEST_MODE_VOLTAGE_CALIB)
            {
                switch (min_spd_cal_state)
                {
                    case MIN_SPD_STATE_DELAY_LEFT:
                    case MIN_SPD_STATE_RAMP_LEFT:
                        // User manually flagged left wheel movement!
                        All_Motors_Off();
                        min_dac_left = min_cal_current_dac;
                        min_spd_cal_state = MIN_SPD_STATE_PAUSE_RIGHT;
                        min_cal_step_timer = 0;
                        break;

                    case MIN_SPD_STATE_PAUSE_RIGHT:
                    case MIN_SPD_STATE_DELAY_RIGHT:
                    case MIN_SPD_STATE_RAMP_RIGHT:
                        // User manually flagged right wheel movement!
                        All_Motors_Off();
                        min_dac_right = min_cal_current_dac;
                        min_motion_dac_count = (min_dac_left < min_dac_right) ? min_dac_left : min_dac_right;
                        min_spd_cal_state = MIN_SPD_STATE_FOUND;
                        break;

                    case MIN_SPD_STATE_FOUND:
                        // Save calibrated minimum motion speed
                        min_spd_cal_state = MIN_SPD_STATE_SAVED;
                        break;

                    case MIN_SPD_STATE_SAVED:
                    default:
                        Stop_Active_Test_Mode();
                        break;
                }
                display_changed = TRUE;
                return;
            }
            else if (current_test_mode == TEST_MODE_FLOW_DIAG)
            {
                // In Mode 8 (Optical Flow), SW1 zeros the cumulative displacement
                Flow_Reset_Origin();
                display_changed = TRUE;
                return;
            }
        }

        // If idle: start the test mode selected by the Thumbwheel
        if (cal_step == CAL_STEP_BLACK)
        {
            cal_black_left  = ADC_Left_Det;
            cal_black_right = ADC_Right_Det;
            Compute_Calibration_Thresholds();
            cal_step = CAL_STEP_SUMMARY;
        }

        P1OUT |= RED_LED;
        Start_Selected_Test_Mode();
    }

    // Handle Switch 2 actuation
    if (sw2_pressed_flag)
    {
        sw2_pressed_flag = FALSE;

        if (mode == TEST_MODE_PROJECT_8)
        {
            Project_8_Handle_SW2();
            display_changed = TRUE;
            return;
        }
        else if (mode == TEST_MODE_HW_8)
        {
            Homework_8_Handle_SW2();
            display_changed = TRUE;
            return;
        }

        if (test_mode_running)
        {
            if (current_test_mode == TEST_MODE_VOLTAGE_CALIB)
            {
                if (min_spd_cal_state == MIN_SPD_STATE_FOUND)
                {
                    // Trigger a 1.0s verification pulse at this exact DAC count
                    min_spd_cal_state = MIN_SPD_STATE_TESTING_PULSE;
                    min_cal_step_timer = 0;
                    Set_DAC_Target(min_motion_dac_count);
                    Move_Forward(PWM_FULL, PWM_FULL);
                    display_changed = TRUE;
                    return;
                }
            }

            // Emergency Stop if vehicle is in motion
            Stop_Active_Test_Mode();
            Stop_Project_7();
            P1OUT &= ~RED_LED;
        }
        else
        {
            mode = Get_Selected_Test_Mode();
            if (mode == TEST_MODE_CIRCLE_IMU)
            {
                // In Mode 1, SW2 cycles shape (Triangle -> Square -> Hexagon -> Octagon)
                Cycle_Mode1_Shape();
            }
            else if (mode == TEST_MODE_STRAIGHT_CALIB)
            {
                // In Mode 2, SW2 cycles between Low, Med, High, and Report summary
                mode2_cal_state = MODE2_STATE_IDLE;
                if (++straight_calib_speed_idx > STRAIGHT_SPEED_REPORT)
                {
                    straight_calib_speed_idx = STRAIGHT_SPEED_LOW;
                }
            }
            else if (mode == TEST_MODE_VOLTAGE_CALIB)
            {
                // In Mode 3, SW2 from idle triggers a 1.0s verification test pulse
                test_mode_running = TRUE;
                min_spd_cal_state = MIN_SPD_STATE_TESTING_PULSE;
                min_cal_step_timer = 0;
                P2OUT |= DAC_ENB;
                Set_DAC_Target(min_motion_dac_count);
                Move_Forward(PWM_FULL, PWM_FULL);
            }
            else if (mode == TEST_MODE_TURNTABLE)
            {
                // In Mode 4, SW2 cycles target angle (90 -> 180 -> 360 -> 90)
                Cycle_Turntable_Angle();
            }
            else if (mode == TEST_MODE_AGILITY_SHOWCASE)
            {
                // Mode 6 Agility Showcase ready
            }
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
    unsigned char mode = Get_Selected_Test_Mode();

    if (mode == TEST_MODE_PROJECT_8)
    {
        Run_Project_8();
    }
    else if (mode == TEST_MODE_HW_8)
    {
        Run_Homework_8();
    }
    else if (mode == TEST_MODE_IMU_DIAG)
    {
        Run_Test_Mode_0_Diag();
    }
    else if (mode == TEST_MODE_TOF_DIAG)
    {
        Run_Test_Mode_7_TOF();
    }
    else if (mode == TEST_MODE_FLOW_DIAG)
    {
        Run_Test_Mode_8_Flow();
    }
    else if (test_mode_running)
    {
        Run_Selected_Test_Mode();
    }
    else if (event == PROJECT7_RUN)
    {
        Run_Project_7();
    }
}
