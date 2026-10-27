//==============================================================================
// File Name: test_modes.c
// Description: Implementation of Thumbwheel-selectable test modes for Project 8:
//              Mode 1: Smooth Circle Navigation & Heading/Lap Detection (with BNO055 fallback)
//              Mode 2: Straight-Line Drive Calibration at 3 Speeds (Low, Med, High)
//              Mode 3: Safe Min/Max Motor Voltage Macro Calibrator (Jumper disconnect & voltage limits)
//              Mode 4: Original Project 7 IR Circle Run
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
#include "Include/bno055.h"
#include "Include/test_modes.h"

unsigned char current_test_mode = TEST_MODE_CIRCLE_IMU;
unsigned char test_mode_running = FALSE;

unsigned int straight_calib_speed_idx = STRAIGHT_SPEED_LOW;
unsigned int volt_cal_state = VOLT_CAL_PROMPT_DISCONNECT;
unsigned int reported_min_dac_macro = DAC_INIT_VALUE;
unsigned int reported_max_dac_macro = DAC_TARGET_6V;

// IMU Circle tracking variables
static int initial_heading = 0;
static long accumulated_heading_delta = 0;
static int last_sampled_heading = 0;
static unsigned int imu_lap_count = 0;
static unsigned int test_timer = 0;

extern char display_line[DISPLAY_LINES][MAX_CHARS];
extern volatile unsigned char display_changed;
extern volatile unsigned int time_ticks_5ms;
extern volatile unsigned int DAC_data;

//------------------------------------------------------------------------------
// Function: Get_Selected_Test_Mode
// Description: Decodes Thumbwheel potentiometer ADC value (0..1023) into 1 of 4 modes.
//------------------------------------------------------------------------------
unsigned char Get_Selected_Test_Mode(void)
{
    if (ADC_Thumb <= THUMB_MODE_1_MAX)
    {
        return TEST_MODE_CIRCLE_IMU;
    }
    else if (ADC_Thumb <= THUMB_MODE_2_MAX)
    {
        return TEST_MODE_STRAIGHT_CALIB;
    }
    else if (ADC_Thumb <= THUMB_MODE_3_MAX)
    {
        return TEST_MODE_VOLTAGE_CALIB;
    }
    else
    {
        return TEST_MODE_PROJ7_ORIGINAL;
    }
}

//------------------------------------------------------------------------------
// Function: Start_Selected_Test_Mode
// Description: Dispatches start command to the active Thumbwheel mode.
//------------------------------------------------------------------------------
void Start_Selected_Test_Mode(void)
{
    current_test_mode = Get_Selected_Test_Mode();
    test_mode_running = TRUE;

    switch (current_test_mode)
    {
        case TEST_MODE_CIRCLE_IMU:
            Start_Test_Mode_1_IMU_Circle();
            break;

        case TEST_MODE_STRAIGHT_CALIB:
            Start_Test_Mode_2_Straight();
            break;

        case TEST_MODE_VOLTAGE_CALIB:
            Start_Test_Mode_3_Voltage();
            break;

        case TEST_MODE_PROJ7_ORIGINAL:
        default:
            Start_Project_7();
            break;
    }
}

//------------------------------------------------------------------------------
// Function: Run_Selected_Test_Mode
// Description: Periodically called in foreground loop when a test mode is active.
//------------------------------------------------------------------------------
void Run_Selected_Test_Mode(void)
{
    if (!test_mode_running)
    {
        return;
    }

    switch (current_test_mode)
    {
        case TEST_MODE_CIRCLE_IMU:
            Run_Test_Mode_1_IMU_Circle();
            break;

        case TEST_MODE_STRAIGHT_CALIB:
            Run_Test_Mode_2_Straight();
            break;

        case TEST_MODE_VOLTAGE_CALIB:
            Run_Test_Mode_3_Voltage();
            break;

        case TEST_MODE_PROJ7_ORIGINAL:
        default:
            Run_Project_7();
            break;
    }
}

//------------------------------------------------------------------------------
// Function: Stop_Active_Test_Mode
// Description: Halts motors and resets test mode state.
//------------------------------------------------------------------------------
void Stop_Active_Test_Mode(void)
{
    All_Motors_Off();
    Set_DAC_Target(DAC_BRAKE_VALUE);
    Emitter_Off();
    test_mode_running = FALSE;
    display_changed = TRUE;
}

//==============================================================================
// MODE 1: IMU-Aided Smooth Circle & Lap Direction Tracking
//==============================================================================
void Start_Test_Mode_1_IMU_Circle(void)
{
    All_Motors_Off();
    Emitter_On();
    Set_DAC_Target(DAC_CRUISE_VALUE);

    if (bno055_present)
    {
        initial_heading = BNO055_Get_Heading_Degrees();
        last_sampled_heading = initial_heading;
    }
    accumulated_heading_delta = 0;
    imu_lap_count = 0;
    test_timer = 0;

    // Start with smooth circle cruise
    Move_Forward(PWM_DRIVE_LEFT, PWM_DRIVE_RIGHT);
    display_changed = TRUE;
}

void Run_Test_Mode_1_IMU_Circle(void)
{
    static unsigned int last_ticks = 0;
    unsigned int current_ticks = time_ticks_5ms;
    unsigned int elapsed = current_ticks - last_ticks;
    unsigned char line_pos;
    int current_heading;
    int delta;

    if (elapsed == 0)
    {
        return;
    }
    last_ticks = current_ticks;
    test_timer += elapsed;

    // Read IMU if present
    if (bno055_present)
    {
        current_heading = BNO055_Get_Heading_Degrees();

        delta = current_heading - last_sampled_heading;
        // Handle wrap-around across 0/360 degrees
        if (delta > 180)
        {
            delta -= 360;
        }
        else if (delta < -180)
        {
            delta += 360;
        }
        accumulated_heading_delta += delta;
        last_sampled_heading = current_heading;

        // One full circle is 360 degrees of integrated turn
        if (accumulated_heading_delta >= 360 || accumulated_heading_delta <= -360)
        {
            imu_lap_count++;
            if (accumulated_heading_delta >= 360)
            {
                accumulated_heading_delta -= 360;
            }
            else
            {
                accumulated_heading_delta += 360;
            }
        }
    }

    // Smooth line-following: instead of aggressive pivot stops, use smooth differential steering
    line_pos = Evaluate_Line_Position();
    switch (line_pos)
    {
        case LINE_CENTER:
            Move_Forward(PWM_DRIVE_LEFT, PWM_DRIVE_RIGHT);
            break;

        case LINE_LEFT:
        case LINE_GRAY_LEFT:
            // Gentle steering: slow right wheel slightly rather than locking it to zero
            Set_Left_Motor_Forward(PWM_DRIVE_LEFT);
            Set_Right_Motor_Forward(PWM_DRIVE_RIGHT >> 1); // 50% outer/inner ratio
            break;

        case LINE_RIGHT:
        case LINE_GRAY_RIGHT:
            // Gentle steering: slow left wheel slightly
            Set_Left_Motor_Forward(PWM_DRIVE_LEFT >> 1);
            Set_Right_Motor_Forward(PWM_DRIVE_RIGHT);
            break;

        case LINE_NONE:
        default:
            // Line lost recovery
            Move_Forward(PWM_DRIVE_LEFT >> 1, PWM_DRIVE_RIGHT);
            break;
    }

    // Auto-stop after 2 laps if IMU connected
    if (bno055_present && (imu_lap_count >= 2))
    {
        Stop_Active_Test_Mode();
    }
}

//==============================================================================
// MODE 2: Straight-Line Multi-Speed Calibrator
//==============================================================================
void Start_Test_Mode_2_Straight(void)
{
    All_Motors_Off();
    Emitter_Off();
    test_timer = 0;

    // Set DAC voltage target based on selected straight calibration sub-speed
    P2OUT |= DAC_ENB; // Force motor rail enabled
    switch (straight_calib_speed_idx)
    {
        case STRAIGHT_SPEED_LOW:
            Set_DAC_Target(1900); // ~4.2V low speed with enough starting torque
            break;

        case STRAIGHT_SPEED_MED:
            Set_DAC_Target(DAC_CRUISE_VALUE); // ~4.9V medium
            break;

        case STRAIGHT_SPEED_HIGH:
        default:
            Set_DAC_Target(DAC_TARGET_6V); // ~6.0V fast
            break;
    }

    if (bno055_present)
    {
        initial_heading = BNO055_Get_Heading_Degrees();
    }

    Move_Forward(PWM_DRIVE_LEFT, PWM_DRIVE_RIGHT);
    display_changed = TRUE;
}

void Run_Test_Mode_2_Straight(void)
{
    static unsigned int last_ticks = 0;
    unsigned int current_ticks = time_ticks_5ms;
    unsigned int elapsed = current_ticks - last_ticks;
    int current_heading;
    int heading_error;

    if (elapsed == 0)
    {
        return;
    }
    last_ticks = current_ticks;
    test_timer += elapsed;

    // Run each straight test burst for 3.0 seconds (600 ticks)
    if (test_timer >= TIME_5_SEC)
    {
        Stop_Active_Test_Mode();
        return;
    }

    // If IMU is present, run live heading error correction to keep it dead straight
    if (bno055_present)
    {
        current_heading = BNO055_Get_Heading_Degrees();
        heading_error = current_heading - initial_heading;
        if (heading_error > 180)  heading_error -= 360;
        if (heading_error < -180) heading_error += 360;

        // Dynamic trim on PWM registers based on heading deviation
        if (heading_error > 1) // Veering right -> slow left wheel slightly
        {
            Set_Left_Motor_Forward(PWM_DRIVE_LEFT - 20);
            Set_Right_Motor_Forward(PWM_DRIVE_RIGHT);
        }
        else if (heading_error < -1) // Veering left -> slow right wheel slightly
        {
            Set_Left_Motor_Forward(PWM_DRIVE_LEFT);
            Set_Right_Motor_Forward(PWM_DRIVE_RIGHT - 20);
        }
        else
        {
            Move_Forward(PWM_DRIVE_LEFT, PWM_DRIVE_RIGHT);
        }
    }
}

//==============================================================================
// MODE 3: Min/Max Speed & Motor Voltage Macro Calibrator (Safe Bench Calibration)
//==============================================================================
void Start_Test_Mode_3_Voltage(void)
{
    All_Motors_Off();
    Emitter_Off();
    volt_cal_state = VOLT_CAL_PROMPT_DISCONNECT;
    test_timer = 0;
    display_changed = TRUE;
}

void Run_Test_Mode_3_Voltage(void)
{
    // Mode 3 is interactive via SW1 to step through states safely
}

//==============================================================================
// Test Mode Display Telemetry
//==============================================================================
void Test_Modes_Process_Display(void)
{
    unsigned char mode = test_mode_running ? current_test_mode : Get_Selected_Test_Mode();

    switch (mode)
    {
        case TEST_MODE_CIRCLE_IMU:
            if (!test_mode_running)
            {
                strcpy(display_line[LINE_1], "MODE 1:IMU");
                strcpy(display_line[LINE_2], bno055_present ? "IMU: READY" : "IMU: NO-DET");
                strcpy(display_line[LINE_3], "SMOOTH CIRC");
                strcpy(display_line[LINE_4], "SW1: START ");
            }
            else
            {
                strcpy(display_line[LINE_1], "IMU CIRCLE");
                if (bno055_present)
                {
                    display_line[LINE_2][0] = 'H';
                    display_line[LINE_2][1] = 'E';
                    display_line[LINE_2][2] = 'A';
                    display_line[LINE_2][3] = 'D';
                    display_line[LINE_2][4] = ':';
                    Format_4Digits_At(display_line[LINE_2], 5, (unsigned int)last_sampled_heading);
                    display_line[LINE_2][9] = ' ';
                    display_line[LINE_2][10] = '\0';

                    display_line[LINE_3][0] = 'L';
                    display_line[LINE_3][1] = 'A';
                    display_line[LINE_3][2] = 'P';
                    display_line[LINE_3][3] = ':';
                    display_line[LINE_3][4] = ' ';
                    display_line[LINE_3][5] = (char)('0' + imu_lap_count);
                    display_line[LINE_3][6] = '/';
                    display_line[LINE_3][7] = '2';
                    display_line[LINE_3][8] = ' ';
                    display_line[LINE_3][9] = ' ';
                    display_line[LINE_3][10] = '\0';
                }
                else
                {
                    strcpy(display_line[LINE_2], "IR-FALLBCK");
                    strcpy(display_line[LINE_3], "RUNNING... ");
                }
                Format_Timer_Line(display_line[LINE_4], test_timer / 40);
            }
            break;

        case TEST_MODE_STRAIGHT_CALIB:
            if (!test_mode_running)
            {
                strcpy(display_line[LINE_1], "MODE 2:STR");
                if (straight_calib_speed_idx == STRAIGHT_SPEED_LOW)
                    strcpy(display_line[LINE_2], "SPD: LOW  ");
                else if (straight_calib_speed_idx == STRAIGHT_SPEED_MED)
                    strcpy(display_line[LINE_2], "SPD: MED  ");
                else
                    strcpy(display_line[LINE_2], "SPD: HIGH ");
                strcpy(display_line[LINE_3], "SW2: CHG-S");
                strcpy(display_line[LINE_4], "SW1: START");
            }
            else
            {
                strcpy(display_line[LINE_1], "STR CALIB ");
                display_line[LINE_2][0] = 'D';
                display_line[LINE_2][1] = 'A';
                display_line[LINE_2][2] = 'C';
                display_line[LINE_2][3] = ':';
                Format_4Digits_At(display_line[LINE_2], 4, DAC_data);
                display_line[LINE_2][8] = ' ';
                display_line[LINE_2][9] = ' ';
                display_line[LINE_2][10] = '\0';

                display_line[LINE_3][0] = 'H';
                display_line[LINE_3][1] = 'E';
                display_line[LINE_3][2] = 'A';
                display_line[LINE_3][3] = 'D';
                display_line[LINE_3][4] = ':';
                Format_4Digits_At(display_line[LINE_3], 5, (unsigned int)bno055_current_heading);
                display_line[LINE_3][9] = ' ';
                display_line[LINE_3][10] = '\0';
                Format_Timer_Line(display_line[LINE_4], test_timer / 40);
            }
            break;

        case TEST_MODE_VOLTAGE_CALIB:
            switch (volt_cal_state)
            {
                case VOLT_CAL_PROMPT_DISCONNECT:
                    strcpy(display_line[LINE_1], "MODE 3:VLT");
                    strcpy(display_line[LINE_2], "UNPLUG MTR");
                    strcpy(display_line[LINE_3], "JMP-L/R   ");
                    strcpy(display_line[LINE_4], "SW1: NEXT ");
                    break;

                case VOLT_CAL_MEASURING_MIN:
                    strcpy(display_line[LINE_1], "MIN VOLT  ");
                    display_line[LINE_2][0] = 'D';
                    display_line[LINE_2][1] = 'A';
                    display_line[LINE_2][2] = 'C';
                    display_line[LINE_2][3] = ':';
                    Format_4Digits_At(display_line[LINE_2], 4, DAC_data);
                    display_line[LINE_2][8] = ' ';
                    display_line[LINE_2][9] = ' ';
                    display_line[LINE_2][10] = '\0';
                    strcpy(display_line[LINE_3], "MEAS TP1/5");
                    strcpy(display_line[LINE_4], "SW1: SET  ");
                    break;

                case VOLT_CAL_MEASURING_MAX:
                    strcpy(display_line[LINE_1], "MAX VOLT  ");
                    display_line[LINE_2][0] = 'D';
                    display_line[LINE_2][1] = 'A';
                    display_line[LINE_2][2] = 'C';
                    display_line[LINE_2][3] = ':';
                    Format_4Digits_At(display_line[LINE_2], 4, DAC_data);
                    display_line[LINE_2][8] = ' ';
                    display_line[LINE_2][9] = ' ';
                    display_line[LINE_2][10] = '\0';
                    strcpy(display_line[LINE_3], "MAX <= 6.5");
                    strcpy(display_line[LINE_4], "SW1: SET  ");
                    break;

                case VOLT_CAL_REPORT_MACROS:
                default:
                    strcpy(display_line[LINE_1], "MACRO REPT");
                    display_line[LINE_2][0] = 'L';
                    display_line[LINE_2][1] = 'O';
                    display_line[LINE_2][2] = ':';
                    Format_4Digits_At(display_line[LINE_2], 3, reported_min_dac_macro);
                    display_line[LINE_2][7] = ' ';
                    display_line[LINE_2][8] = ' ';
                    display_line[LINE_2][9] = ' ';
                    display_line[LINE_2][10] = '\0';

                    display_line[LINE_3][0] = 'H';
                    display_line[LINE_3][1] = 'I';
                    display_line[LINE_3][2] = ':';
                    Format_4Digits_At(display_line[LINE_3], 3, reported_max_dac_macro);
                    display_line[LINE_3][7] = ' ';
                    display_line[LINE_3][8] = ' ';
                    display_line[LINE_3][9] = ' ';
                    display_line[LINE_3][10] = '\0';
                    strcpy(display_line[LINE_4], "SW1: DONE ");
                    break;
            }
            break;

        case TEST_MODE_PROJ7_ORIGINAL:
        default:
            if (!test_mode_running)
            {
                strcpy(display_line[LINE_1], "MODE 4:P07");
                strcpy(display_line[LINE_2], "ORIG CIRC ");
                strcpy(display_line[LINE_3], "SW2: CALIB");
                strcpy(display_line[LINE_4], "SW1: START");
            }
            break;
    }
    display_changed = TRUE;
}
