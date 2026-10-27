//==============================================================================
// File Name: test_modes.c
// Description: Implementation of Thumbwheel-selectable test modes for Project 8:
//              Mode 1: Smooth Circle Navigation & Heading/Lap Detection (IMU fallback)
//              Mode 2: Straight-Line Drive Calibration at 3 Speeds with Closed-Loop PID
//              Mode 3: Safe Min/Max Motor Voltage Macro Calibrator (Jumper disconnect)
//              Mode 4: Precision Angle Turntable (90, 180, 360 deg PID pivot)
//              Mode 5: Autonomous Closed-Loop Figure-8 Routine
//              Mode 6: Original Project 7 IR Circle Run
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

// Mode 4 Turntable variables
unsigned int turntable_angle_idx = TURNTABLE_IDX_90;
unsigned int turntable_target_deg = TURNTABLE_90_DEG;
static long turntable_accum_deg = 0;
static int turntable_last_heading = 0;

// Mode 5 Figure-8 variables
unsigned int figure8_state = FIG8_CW_CIRCLE;
static long fig8_accum_deg = 0;
static int fig8_last_heading = 0;
static unsigned int fig8_phase_timer = 0;

// Shared test timing and IMU variables
static unsigned int mode_last_ticks = 0;
static unsigned int test_timer = 0;
static int initial_heading = 0;
static long accumulated_heading_delta = 0;
static int last_sampled_heading = 0;
static unsigned int imu_lap_count = 0;

// PID Controllers
static PID_Controller_t straight_pid;

extern char display_line[DISPLAY_LINES][MAX_CHARS];
extern volatile unsigned char display_changed;
extern volatile unsigned int time_ticks_5ms;
extern volatile unsigned int DAC_data;

//------------------------------------------------------------------------------
// Function: Get_Selected_Test_Mode
// Description: Decodes Thumbwheel potentiometer ADC value (0..1023) into 1 of 6 modes.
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
    else if (ADC_Thumb <= THUMB_MODE_4_MAX)
    {
        return TEST_MODE_TURNTABLE;
    }
    else if (ADC_Thumb <= THUMB_MODE_5_MAX)
    {
        return TEST_MODE_FIGURE8;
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

    // Reset common timing baseline so first SW1 press never sees stale elapsed ticks
    mode_last_ticks = time_ticks_5ms;
    test_timer = 0;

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

        case TEST_MODE_TURNTABLE:
            Start_Test_Mode_4_Turntable();
            break;

        case TEST_MODE_FIGURE8:
            Start_Test_Mode_5_Figure8();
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

        case TEST_MODE_TURNTABLE:
            Run_Test_Mode_4_Turntable();
            break;

        case TEST_MODE_FIGURE8:
            Run_Test_Mode_5_Figure8();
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
    P2OUT |= DAC_ENB;
    Set_DAC_Target(DAC_CRUISE_VALUE);

    if (bno055_present)
    {
        initial_heading = BNO055_Get_Heading_Degrees();
        last_sampled_heading = initial_heading;
    }
    accumulated_heading_delta = 0;
    imu_lap_count = 0;
    test_timer = 0;
    mode_last_ticks = time_ticks_5ms;

    // Start with smooth circle cruise
    Move_Forward(PWM_DRIVE_LEFT, PWM_DRIVE_RIGHT);
    display_changed = TRUE;
}

void Run_Test_Mode_1_IMU_Circle(void)
{
    unsigned int current_ticks = time_ticks_5ms;
    unsigned int elapsed = current_ticks - mode_last_ticks;
    unsigned char line_pos;
    int current_heading;
    int delta;

    if (elapsed == 0)
    {
        return;
    }
    mode_last_ticks = current_ticks;
    test_timer += elapsed;

    // Read IMU if present
    if (bno055_present)
    {
        current_heading = BNO055_Get_Heading_Degrees();

        delta = current_heading - last_sampled_heading;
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

    // Smooth line-following: differential steering instead of abrupt pivot stops
    line_pos = Evaluate_Line_Position();
    switch (line_pos)
    {
        case LINE_CENTER:
            Move_Forward(PWM_DRIVE_LEFT, PWM_DRIVE_RIGHT);
            break;

        case LINE_LEFT:
        case LINE_GRAY_LEFT:
            Set_Left_Motor_Forward(PWM_DRIVE_LEFT);
            Set_Right_Motor_Forward(PWM_DRIVE_RIGHT >> 1); // 50% outer/inner ratio
            break;

        case LINE_RIGHT:
        case LINE_GRAY_RIGHT:
            Set_Left_Motor_Forward(PWM_DRIVE_LEFT >> 1);
            Set_Right_Motor_Forward(PWM_DRIVE_RIGHT);
            break;

        case LINE_NONE:
        default:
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
// MODE 2: Straight-Line Drive Calibration with Closed-Loop PID Heading Lock
//==============================================================================
void Start_Test_Mode_2_Straight(void)
{
    All_Motors_Off();
    Emitter_Off();
    test_timer = 0;
    mode_last_ticks = time_ticks_5ms;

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

    // Initialize PID for straight-line lock: Kp=6, Ki=1, Kd=4, limit correction to +/-250
    PID_Init(&straight_pid, 6, 1, 4, -250, 250);

    Move_Forward(PWM_DRIVE_LEFT, PWM_DRIVE_RIGHT);
    display_changed = TRUE;
}

void Run_Test_Mode_2_Straight(void)
{
    unsigned int current_ticks = time_ticks_5ms;
    unsigned int elapsed = current_ticks - mode_last_ticks;
    int current_heading;
    int heading_error;
    int correction;
    int left_speed;
    int right_speed;

    if (elapsed == 0)
    {
        return;
    }
    mode_last_ticks = current_ticks;
    test_timer += elapsed;

    // Run straight burst for 5.0 seconds (1000 ticks)
    if (test_timer >= TIME_5_SEC)
    {
        Stop_Active_Test_Mode();
        return;
    }

    // If IMU is present, run closed-loop PID heading correction to track dead straight
    if (bno055_present)
    {
        current_heading = BNO055_Get_Heading_Degrees();
        heading_error = PID_Compute_Heading_Error(initial_heading, current_heading);
        correction = PID_Compute(&straight_pid, heading_error);

        left_speed = (int)PWM_DRIVE_LEFT - correction;
        right_speed = (int)PWM_DRIVE_RIGHT + correction;

        if (left_speed < 200)
        {
            left_speed = 200;
        }
        else if (left_speed > (int)PWM_FULL)
        {
            left_speed = PWM_FULL;
        }

        if (right_speed < 200)
        {
            right_speed = 200;
        }
        else if (right_speed > (int)PWM_FULL)
        {
            right_speed = PWM_FULL;
        }

        Set_Left_Motor_Forward((unsigned int)left_speed);
        Set_Right_Motor_Forward((unsigned int)right_speed);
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
    mode_last_ticks = time_ticks_5ms;
    display_changed = TRUE;
}

void Run_Test_Mode_3_Voltage(void)
{
    // Mode 3 is interactive via SW1 to step through states safely
}

//==============================================================================
// MODE 4: Precision Angle Turntable (90, 180, 360 deg on-the-spot spin)
//==============================================================================
void Cycle_Turntable_Angle(void)
{
    if (++turntable_angle_idx > TURNTABLE_MAX_IDX)
    {
        turntable_angle_idx = TURNTABLE_IDX_90;
    }

    switch (turntable_angle_idx)
    {
        case TURNTABLE_IDX_90:
            turntable_target_deg = TURNTABLE_90_DEG;
            break;

        case TURNTABLE_IDX_180:
            turntable_target_deg = TURNTABLE_180_DEG;
            break;

        case TURNTABLE_IDX_360:
        default:
            turntable_target_deg = TURNTABLE_360_DEG;
            break;
    }
}

void Start_Test_Mode_4_Turntable(void)
{
    All_Motors_Off();
    Emitter_Off();
    P2OUT |= DAC_ENB;
    Set_DAC_Target(DAC_CRUISE_VALUE);

    if (bno055_present)
    {
        turntable_last_heading = BNO055_Get_Heading_Degrees();
    }
    turntable_accum_deg = 0;
    test_timer = 0;
    mode_last_ticks = time_ticks_5ms;

    Spin_Clockwise(TURNTABLE_MAX_PWM, TURNTABLE_MAX_PWM);
    display_changed = TRUE;
}

void Run_Test_Mode_4_Turntable(void)
{
    unsigned int current_ticks = time_ticks_5ms;
    unsigned int elapsed = current_ticks - mode_last_ticks;
    int current_h;
    int delta;
    long remaining;
    long spin_speed;

    if (elapsed == 0)
    {
        return;
    }
    mode_last_ticks = current_ticks;
    test_timer += elapsed;

    if (!bno055_present)
    {
        // Safe timeout fallback if IMU is absent
        if (test_timer >= TIME_2_SEC)
        {
            Stop_Active_Test_Mode();
        }
        return;
    }

    current_h = BNO055_Get_Heading_Degrees();
    delta = current_h - turntable_last_heading;
    if (delta < -180)
    {
        delta += 360;
    }
    else if (delta > 180)
    {
        delta -= 360;
    }
    turntable_accum_deg += delta;
    turntable_last_heading = current_h;

    remaining = (long)turntable_target_deg - turntable_accum_deg;

    // Target reached or safe maximum timeout reached
    if ((remaining <= TURNTABLE_TOLERANCE_DEG) || (test_timer >= TIME_5_SEC))
    {
        Stop_Active_Test_Mode();
        return;
    }

    // Smooth proportional deceleration as vehicle approaches the exact target angle
    spin_speed = remaining * 12;
    if (spin_speed > TURNTABLE_MAX_PWM)
    {
        spin_speed = TURNTABLE_MAX_PWM;
    }
    else if (spin_speed < TURNTABLE_MIN_PWM)
    {
        spin_speed = TURNTABLE_MIN_PWM; // Keep minimum torque to complete turn
    }

    Spin_Clockwise((unsigned int)spin_speed, (unsigned int)spin_speed);
}

//==============================================================================
// MODE 5: Autonomous Closed-Loop Figure-8 Routine
//==============================================================================
void Start_Test_Mode_5_Figure8(void)
{
    All_Motors_Off();
    Emitter_Off();
    P2OUT |= DAC_ENB;
    Set_DAC_Target(DAC_CRUISE_VALUE);

    if (bno055_present)
    {
        fig8_last_heading = BNO055_Get_Heading_Degrees();
    }
    fig8_accum_deg = 0;
    fig8_phase_timer = 0;
    figure8_state = FIG8_CW_CIRCLE;
    test_timer = 0;
    mode_last_ticks = time_ticks_5ms;

    // Phase 1: Clockwise turn (Left fast, Right half)
    Set_Left_Motor_Forward(PWM_DRIVE_LEFT);
    Set_Right_Motor_Forward(PWM_DRIVE_RIGHT >> 1);
    display_changed = TRUE;
}

void Run_Test_Mode_5_Figure8(void)
{
    unsigned int current_ticks = time_ticks_5ms;
    unsigned int elapsed = current_ticks - mode_last_ticks;
    int current_h;
    int delta;

    if (elapsed == 0)
    {
        return;
    }
    mode_last_ticks = current_ticks;
    test_timer += elapsed;
    fig8_phase_timer += elapsed;

    if (!bno055_present)
    {
        // Safe timeout fallback if IMU not present
        if (test_timer >= TIME_5_SEC)
        {
            Stop_Active_Test_Mode();
        }
        return;
    }

    current_h = BNO055_Get_Heading_Degrees();
    delta = current_h - fig8_last_heading;
    if (delta < -180)
    {
        delta += 360;
    }
    else if (delta > 180)
    {
        delta -= 360;
    }
    fig8_accum_deg += delta;
    fig8_last_heading = current_h;

    switch (figure8_state)
    {
        case FIG8_CW_CIRCLE:
            // First loop: Clockwise 360 degrees
            if (fig8_accum_deg >= 360)
            {
                figure8_state = FIG8_CROSSOVER;
                fig8_phase_timer = 0;
                // Drive straight through intersection
                Move_Forward(PWM_DRIVE_LEFT, PWM_DRIVE_RIGHT);
            }
            break;

        case FIG8_CROSSOVER:
            // Transition: Short straight crossover burst between circles
            if (fig8_phase_timer >= FIG8_CROSSOVER_TICKS)
            {
                figure8_state = FIG8_CCW_CIRCLE;
                fig8_phase_timer = 0;
                // Phase 2: Counter-Clockwise turn (Left half, Right fast)
                Set_Left_Motor_Forward(PWM_DRIVE_LEFT >> 1);
                Set_Right_Motor_Forward(PWM_DRIVE_RIGHT);
            }
            break;

        case FIG8_CCW_CIRCLE:
            // Second loop: Counter-Clockwise 360 degrees (accumulated back to 0)
            if (fig8_accum_deg <= 0)
            {
                figure8_state = FIG8_COMPLETE;
                Stop_Active_Test_Mode();
            }
            break;

        case FIG8_COMPLETE:
        default:
            Stop_Active_Test_Mode();
            break;
    }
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
                Format_Timer_Line(display_line[LINE_4], (test_timer >> 2) / 5);
            }
            break;

        case TEST_MODE_STRAIGHT_CALIB:
            if (!test_mode_running)
            {
                strcpy(display_line[LINE_1], "MODE 2:STR");
                if (straight_calib_speed_idx == STRAIGHT_SPEED_LOW)
                {
                    strcpy(display_line[LINE_2], "SPD: LOW  ");
                }
                else if (straight_calib_speed_idx == STRAIGHT_SPEED_MED)
                {
                    strcpy(display_line[LINE_2], "SPD: MED  ");
                }
                else
                {
                    strcpy(display_line[LINE_2], "SPD: HIGH ");
                }
                strcpy(display_line[LINE_3], "SW2: CHG-S");
                strcpy(display_line[LINE_4], "SW1: START");
            }
            else
            {
                strcpy(display_line[LINE_1], "STR PID   ");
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
                Format_Timer_Line(display_line[LINE_4], (test_timer >> 2) / 5);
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

        case TEST_MODE_TURNTABLE:
            if (!test_mode_running)
            {
                strcpy(display_line[LINE_1], "MODE 4:SPN");
                display_line[LINE_2][0] = 'T';
                display_line[LINE_2][1] = 'G';
                display_line[LINE_2][2] = 'T';
                display_line[LINE_2][3] = ':';
                display_line[LINE_2][4] = ' ';
                Format_4Digits_At(display_line[LINE_2], 5, turntable_target_deg);
                display_line[LINE_2][9] = 'D';
                display_line[LINE_2][10] = '\0';

                strcpy(display_line[LINE_3], "SW2: CHG-A");
                strcpy(display_line[LINE_4], "SW1: START");
            }
            else
            {
                strcpy(display_line[LINE_1], "TURNTABLE ");
                display_line[LINE_2][0] = 'T';
                display_line[LINE_2][1] = 'G';
                display_line[LINE_2][2] = 'T';
                display_line[LINE_2][3] = ':';
                Format_4Digits_At(display_line[LINE_2], 4, turntable_target_deg);
                display_line[LINE_2][8] = ' ';
                display_line[LINE_2][9] = ' ';
                display_line[LINE_2][10] = '\0';

                display_line[LINE_3][0] = 'T';
                display_line[LINE_3][1] = 'U';
                display_line[LINE_3][2] = 'R';
                display_line[LINE_3][3] = 'N';
                display_line[LINE_3][4] = ':';
                Format_4Digits_At(display_line[LINE_3], 5, (unsigned int)turntable_accum_deg);
                display_line[LINE_3][9] = ' ';
                display_line[LINE_3][10] = '\0';
                Format_Timer_Line(display_line[LINE_4], (test_timer >> 2) / 5);
            }
            break;

        case TEST_MODE_FIGURE8:
            if (!test_mode_running)
            {
                strcpy(display_line[LINE_1], "MODE 5:FIG");
                strcpy(display_line[LINE_2], "FIGURE 8  ");
                strcpy(display_line[LINE_3], "IMU CW/CCW");
                strcpy(display_line[LINE_4], "SW1: START");
            }
            else
            {
                strcpy(display_line[LINE_1], "FIGURE 8  ");
                switch (figure8_state)
                {
                    case FIG8_CW_CIRCLE:
                        strcpy(display_line[LINE_2], "PHASE 1:CW");
                        break;
                    case FIG8_CROSSOVER:
                        strcpy(display_line[LINE_2], "CROSSOVER ");
                        break;
                    case FIG8_CCW_CIRCLE:
                        strcpy(display_line[LINE_2], "PHAS 2:CCW");
                        break;
                    case FIG8_COMPLETE:
                    default:
                        strcpy(display_line[LINE_2], "COMPLETE  ");
                        break;
                }
                display_line[LINE_3][0] = 'H';
                display_line[LINE_3][1] = 'D';
                display_line[LINE_3][2] = 'G';
                display_line[LINE_3][3] = ':';
                Format_4Digits_At(display_line[LINE_3], 4, (unsigned int)bno055_current_heading);
                display_line[LINE_3][8] = ' ';
                display_line[LINE_3][9] = ' ';
                display_line[LINE_3][10] = '\0';
                Format_Timer_Line(display_line[LINE_4], (test_timer >> 2) / 5);
            }
            break;

        case TEST_MODE_PROJ7_ORIGINAL:
        default:
            if (!test_mode_running)
            {
                strcpy(display_line[LINE_1], "MODE 6:P07");
                strcpy(display_line[LINE_2], "ORIG CIRC ");
                strcpy(display_line[LINE_3], "SW2: CALIB");
                strcpy(display_line[LINE_4], "SW1: START");
            }
            break;
    }
    display_changed = TRUE;
}
