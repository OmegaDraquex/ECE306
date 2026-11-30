//==============================================================================
// File Name: test_modes.c
// Description: Consolidated 4-band Thumbwheel mode switcher & LCD telemetry:
//              Band 0 (TEST_MODE_PROJECT_10):  Wi-Fi / RC / Project 10 Demo
//              Band 1 (TEST_MODE_SENSORS):     Read-Only IMU + ToF + Flow Diag
//              Band 2 (TEST_MODE_IR_CAL):      IR Line Calibration Wizard
//              Band 3 (TEST_MODE_MOTOR_SUITE): Vmin + 3-Speed Motor Trim Suite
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
#include "Include/calibration.h"
#include "Include/project10.h"

//------------------------------------------------------------------------------
// Display Formatting Constants (Zero Magic Numbers)
//------------------------------------------------------------------------------
#define POWER_READY_STABLE_TICKS    (200U)  // 1.0s at >= 5.00V before I2C
#define WAIT_LINE_TICKS_PER_TENTH   (20U)   // 20 * 5ms = 0.1s
#define WAIT_LINE_MAX_TENTHS        (99U)
#define WAIT_LINE_COL_SEC           (5U)
#define WAIT_LINE_COL_TENTH         (7U)
#define SENSOR_FLOW_DELTA_MOD       (10U)
#define SENSOR_LCD_IMU_COL          (2U)
#define SENSOR_LCD_TOF_COL          (6U)
#define SENSOR_LCD_FLOW_COL         (9U)

//------------------------------------------------------------------------------
// Global Mode & Diagnostic State Variables
//------------------------------------------------------------------------------
unsigned char current_test_mode = TEST_MODE_PROJECT_9;
unsigned char test_mode_running = FALSE;

static unsigned int mode_last_ticks = 0;
static unsigned int test_timer      = 0;

extern char display_line[DISPLAY_LINES][MAX_CHARS];
extern volatile unsigned char display_changed;
extern volatile unsigned int time_ticks_5ms;

//------------------------------------------------------------------------------
// Function: Get_Selected_Test_Mode
// Description: Decodes Thumbwheel ADC (0..1023) into 4 equal 256-count bands.
// Inputs: None (reads ADC_Thumb)
// Outputs: TEST_MODE_PROJECT_9, TEST_MODE_SENSORS, TEST_MODE_IR_CAL, or
//          TEST_MODE_MOTOR_SUITE
//------------------------------------------------------------------------------
unsigned char Get_Selected_Test_Mode(void)
{
    if (ADC_Thumb <= THUMB_MODE_0_MAX)
    {
        return TEST_MODE_PROJECT_9;
    }
    else if (ADC_Thumb <= THUMB_MODE_1_MAX)
    {
        return TEST_MODE_SENSORS;
    }
    else if (ADC_Thumb <= THUMB_MODE_2_MAX)
    {
        return TEST_MODE_IR_CAL;
    }
    else
    {
        return TEST_MODE_MOTOR_SUITE;
    }
}

//------------------------------------------------------------------------------
// Function: Start_Selected_Test_Mode
// Description: Triggers the primary SW1-equivalent action for the active band.
// Inputs: None
// Outputs: None
//------------------------------------------------------------------------------
void Start_Selected_Test_Mode(void)
{
    current_test_mode = Get_Selected_Test_Mode();
    test_mode_running = FALSE;
    mode_last_ticks = time_ticks_5ms;
    test_timer = RESET_STATE;

    switch (current_test_mode)
    {
        case TEST_MODE_PROJECT_9:
            Project_9_Handle_SW1();
            break;

        case TEST_MODE_SENSORS:
            Start_Tof_Stop_Calibration(SERIAL_PORT_UCA1, TRUE);
            break;

        case TEST_MODE_IR_CAL:
            Advance_Calibration_Step();
            break;

        case TEST_MODE_MOTOR_SUITE:
        default:
            if (Is_Calibration_Active()) Stop_Calibration();
            else                         Start_Motor_Suite(SERIAL_PORT_UCA1);
            break;
    }
}

//------------------------------------------------------------------------------
// Function: sensors_power_ready
// Description: Ensures 5V rail has stabilized above 5.00V for 1.0s before I2C.
// Inputs: None
// Outputs: TRUE when ready for I2C transactions, FALSE otherwise
//------------------------------------------------------------------------------
static unsigned char sensors_power_ready(void)
{
    static unsigned int power_good_ticks = RESET_STATE;
    if ((Get_Battery_Voltage_Atomic() >= BAT_MIN_ENABLE_HUNDREDTHS) && (P2OUT & DAC_ENB))
    {
        if (power_good_ticks < POWER_READY_STABLE_TICKS)
        {
            power_good_ticks++;
            return FALSE;
        }
        return TRUE;
    }
    power_good_ticks = RESET_STATE;
    return FALSE;
}

//------------------------------------------------------------------------------
// Function: Ensure_Sensors_Initialized
// Description: Probes missing I2C sensors at 1.0s intervals once 5V is ready.
// Inputs: None
// Outputs: None
//------------------------------------------------------------------------------
static void Ensure_Sensors_Initialized(void)
{
    static unsigned int bg_last_ticks = RESET_STATE;
    static unsigned int bg_reprobe_ticks = RESET_STATE;
    unsigned int cur = time_ticks_5ms;
    unsigned int elapsed = cur - bg_last_ticks;

    if (elapsed == RESET_STATE)
    {
        return;
    }
    bg_last_ticks = cur;
    bg_reprobe_ticks += elapsed;

    if (!sensors_power_ready())
    {
        return;
    }

    if (bg_reprobe_ticks >= BG_SENSOR_REPROBE_TICKS)
    {
        bg_reprobe_ticks = RESET_STATE;
        if (!bno055_present)      Init_BNO055();
        if (!vl53l0x_present)     Init_VL53L0X();
        if (!flow_sensor_present) Init_Flow_Sensor();
    }
}

//------------------------------------------------------------------------------
// Function: Run_Selected_Test_Mode
// Description: Foreground dispatcher keeping Wi-Fi/Project 10 executive live
//              across all 4 thumbwheel modes while handling dial transitions.
// Inputs: None
// Outputs: None
//------------------------------------------------------------------------------
void Run_Selected_Test_Mode(void)
{
    unsigned char mode = Get_Selected_Test_Mode();

    // Check dial transitions FIRST so dial turns are never locked out
    if (mode != current_test_mode)
    {
        current_test_mode = mode;
        test_mode_running = FALSE;
        test_timer = RESET_STATE;
        mode_last_ticks = time_ticks_5ms;
        Cancel_IR_Calibration_Delay();
        Display_Trigger_Backlight();

        if (Is_Calibration_Finished_Hold() || cal_state == CAL_STATE_PRE_START_DELAY)
        {
            Stop_Calibration();
        }

        if (!Is_Calibration_Active())
        {
            Ensure_LCD_4Line();
            if (mode == TEST_MODE_SENSORS)
            {
                Start_Test_Mode_Sensors();
            }
            else if (mode == TEST_MODE_MOTOR_SUITE)
            {
                Start_Test_Mode_Cal();
            }
            else if (mode == TEST_MODE_PROJECT_9 && !P10_BL_Is_Active())
            {
                Emitter_Off();
            }
        }
        display_changed = TRUE;
    }

    // Background ESP32 Wi-Fi, RC motion executive & Project 10 BL across ALL modes
    Run_Project_9();
    Run_IR_Cal_Tick();

    if (Is_Calibration_Active())
    {
        Run_Calibration_Tick();
        if (!Cal_Accessed_I2C_This_Tick() && !P10_BL_Accessed_I2C())
        {
            Ensure_Sensors_Initialized();
        }
        return;
    }

    if (!P10_BL_Accessed_I2C())
    {
        Ensure_Sensors_Initialized();
    }

    switch (mode)
    {
        case TEST_MODE_PROJECT_9:
            break;

        case TEST_MODE_SENSORS:
            Run_Test_Mode_Sensors();
            break;

        case TEST_MODE_IR_CAL:
            break;

        case TEST_MODE_MOTOR_SUITE:
            Run_Test_Mode_Cal();
            break;

        default:
            break;
    }
}

//------------------------------------------------------------------------------
// Function: Stop_Active_Test_Mode
// Description: Halts motors and restores safe 4-line display state.
// Inputs: None
// Outputs: None
//------------------------------------------------------------------------------
void Stop_Active_Test_Mode(void)
{
    All_Motors_Off();
    Set_DAC_Target(DAC_CRUISE_VALUE);
    Emitter_Off();
    test_mode_running = FALSE;
    Ensure_LCD_4Line();
    display_changed = TRUE;
}

//------------------------------------------------------------------------------
// Function: Start_Test_Mode_Sensors
// Description: Prepares Band 1 read-only live sensor diagnostic view.
// Inputs: None
// Outputs: None
//------------------------------------------------------------------------------
void Start_Test_Mode_Sensors(void)
{
    All_Motors_Off();
    Set_DAC_Target(DAC_BRAKE_VALUE);
    Emitter_Off();
    Ensure_LCD_4Line();
    I2C_Bus_Recover();
    if (!bno055_present)      Init_BNO055();
    if (!vl53l0x_present)     Init_VL53L0X();
    if (!flow_sensor_present) Init_Flow_Sensor();
    test_timer = RESET_STATE;
    mode_last_ticks = time_ticks_5ms;
    display_changed = TRUE;
}

//------------------------------------------------------------------------------
// Function: Run_Test_Mode_Sensors
// Description: Polls BNO055, VL53L0X, and PMW3901 at 10 Hz for Band 1 display.
// Inputs: None
// Outputs: None
//------------------------------------------------------------------------------
void Run_Test_Mode_Sensors(void)
{
    unsigned int current_ticks = time_ticks_5ms;
    unsigned int elapsed = current_ticks - mode_last_ticks;

    if (elapsed == RESET_STATE || Is_Calibration_Active())
    {
        return;
    }
    mode_last_ticks = current_ticks;
    test_timer += elapsed;

    if (!sensors_power_ready())
    {
        display_changed = TRUE;
        return;
    }

    if (test_timer >= DIAG_FAST_POLL_TICKS)
    {
        test_timer = RESET_STATE;
        if (bno055_present)      BNO055_Read_Motion_Telemetry(0, 0);
        if (vl53l0x_present)     VL53L0X_Poll_Distance_mm(0);
        if (flow_sensor_present) Flow_Update_Odometry();
        display_changed = TRUE;
    }
}

//------------------------------------------------------------------------------
// Function: Start_Test_Mode_Cal
// Description: Prepares Band 3 Motor Calibration Suite idle screen & sensors.
// Inputs: None
// Outputs: None
//------------------------------------------------------------------------------
void Start_Test_Mode_Cal(void)
{
    Start_Test_Mode_Sensors();
}

//------------------------------------------------------------------------------
// Function: Run_Test_Mode_Cal
// Description: Keeps ToF & BNO055 telemetry alive while idle in Band 3.
// Inputs: None
// Outputs: None
//------------------------------------------------------------------------------
void Run_Test_Mode_Cal(void)
{
    unsigned int current_ticks = time_ticks_5ms;
    unsigned int elapsed = current_ticks - mode_last_ticks;

    if (elapsed == RESET_STATE)
    {
        return;
    }
    mode_last_ticks = current_ticks;
    test_timer += elapsed;

    if (!sensors_power_ready())
    {
        display_changed = TRUE;
        return;
    }

    if (test_timer >= DIAG_TOF_POLL_TICKS)
    {
        test_timer = RESET_STATE;
        if (vl53l0x_present) VL53L0X_Poll_Distance_mm(0);
        if (bno055_present)  BNO055_Read_Motion_Telemetry(0, 0);
        display_changed = TRUE;
    }
}

//------------------------------------------------------------------------------
// Function: Cal_State_Label
// Description: Maps calibration states to fixed 10-character LCD banner text.
// Inputs: state - Current Cal_State_t
// Outputs: Pointer to 10-character string literal
//------------------------------------------------------------------------------
static const char * Cal_State_Label(Cal_State_t state)
{
    if (state == CAL_STATE_PRE_START_DELAY) return "PRE-START ";
    if (state == CAL_STATE_SUITE_INIT)      return "SUITE INIT";
    if (state >= CAL_STATE_SUITE_VMIN_L_RUN && state <= CAL_STATE_SUITE_VMIN_R_HOLD) return "SUT VMIN  ";
    if (state == CAL_STATE_SUITE_SCAN_INIT || state == CAL_STATE_SUITE_SCAN_ALIGN)    return "SUT ALIGN ";
    if (state >= CAL_STATE_SUITE_FAST_7CM_INIT && state <= CAL_STATE_SUITE_FAST_18CM_REV) return "FST TRIM  ";
    if (state >= CAL_STATE_SUITE_MED_18CM_INIT && state <= CAL_STATE_SUITE_MED_18CM_REV)   return "MED TRIM  ";
    if (state >= CAL_STATE_SUITE_SLOW_18CM_INIT && state <= CAL_STATE_SUITE_SLOW_18CM_REV) return "SLW TRIM  ";
    if (state == CAL_STATE_SUITE_DONE)      return "SUT DONE  ";
    if (state == CAL_STATE_TOF_STOP_CAL)    return "TOF CALIB ";
    if (state == CAL_STATE_TOF_STOP_DONE)   return "TOF STOP  ";
    return "CAL IDLE  ";
}

//------------------------------------------------------------------------------
// Function: Format_Line_Val5
// Description: Formats a 5-char label + optional sign + 4 digits + unit.
// Inputs: line, p5, val, is_signed, unit
// Outputs: None
//------------------------------------------------------------------------------
static void Format_Line_Val5(char *line, const char *p5, int val, unsigned char is_signed, char unit)
{
    unsigned int mag = (unsigned int)((is_signed && val < 0) ? -val : val);
    line[COL_0] = p5[COL_0];
    line[COL_1] = p5[COL_1];
    line[COL_2] = p5[COL_2];
    line[COL_3] = p5[COL_3];
    line[COL_4] = is_signed ? ((val >= 0) ? '+' : '-') : p5[COL_4];
    Format_4Digits_At(line, COL_5, mag);
    line[COL_9] = unit;
    line[LAST_CHAR_INDEX] = NULL_CHAR;
}

//------------------------------------------------------------------------------
// Function: Format_Line_FlowXY
// Description: Formats Optical Flow accumulator and optional LSB delta into 10c.
// Inputs: line, axis, accum, delta, show_delta
// Outputs: None
//------------------------------------------------------------------------------
static void Format_Line_FlowXY(char *line, char axis, long accum, int delta, unsigned char show_delta)
{
    unsigned long mag = (accum >= 0L) ? (unsigned long)accum : (unsigned long)(-accum);
    line[COL_0] = axis;
    line[COL_1] = ':';
    line[COL_2] = (accum >= 0L) ? '+' : '-';
    Format_4Digits_At(line, COL_3, (unsigned int)mag);
    if (show_delta)
    {
        unsigned int abs_d = (unsigned int)(delta >= 0 ? delta : -delta);
        while (abs_d >= SENSOR_FLOW_DELTA_MOD) { abs_d -= SENSOR_FLOW_DELTA_MOD; }
        line[COL_7] = BLANK_SPACE;
        line[COL_8] = 'd';
        line[COL_9] = (char)('0' + abs_d);
    }
    else
    {
        line[COL_7] = BLANK_SPACE;
        line[COL_8] = BLANK_SPACE;
        line[COL_9] = BLANK_SPACE;
    }
    line[LAST_CHAR_INDEX] = NULL_CHAR;
}

//------------------------------------------------------------------------------
// Function: Format_Wait_Line
// Description: Formats remaining pre-start / capture countdown as "WAIT x.ys ".
// Inputs: line, ticks (5ms units)
// Outputs: None
//------------------------------------------------------------------------------
static void Format_Wait_Line(char *line, unsigned int ticks)
{
    unsigned char tenths = 0;
    while (ticks >= WAIT_LINE_TICKS_PER_TENTH && tenths < WAIT_LINE_MAX_TENTHS)
    {
        ticks -= WAIT_LINE_TICKS_PER_TENTH;
        tenths++;
    }
    strcpy(line, "WAIT  . s ");
    line[WAIT_LINE_COL_SEC] = (tenths >= P10_ASCII_TEN) ?
        (char)('0' + (char)(tenths >= WAIT_LINE_TICKS_PER_TENTH ? 2 : 1)) : '0';
    line[WAIT_LINE_COL_TENTH] = (char)('0' + (char)(
        (tenths >= WAIT_LINE_TICKS_PER_TENTH) ? (tenths - WAIT_LINE_TICKS_PER_TENTH)
        : ((tenths >= P10_ASCII_TEN) ? (tenths - P10_ASCII_TEN) : tenths)));
}

//------------------------------------------------------------------------------
// Function: Cal_Process_Display
// Description: Renders live Motor Suite calibration progress on the 4-line LCD.
// Inputs: None
// Outputs: None
//------------------------------------------------------------------------------
static void Cal_Process_Display(void)
{
    Cal_State_t state = cal_state;
    Cal_Display_Snapshot_t snap;

    Get_Cal_Display_Snapshot(&snap);
    Ensure_LCD_4Line();

    if (state == CAL_STATE_PRE_START_DELAY)
    {
        Format_Wait_Line(display_line[LINE_1], snap.pre_start_ticks_left);
        strcpy(display_line[LINE_2], "HANDS OFF ");
        strcpy(display_line[LINE_3], Cal_State_Label(snap.pre_start_next_state));
        strcpy(display_line[LINE_4], "SW2: ABORT");
        display_changed = TRUE;
        return;
    }

    if (state == CAL_STATE_TOF_STOP_CAL)
    {
        strcpy(display_line[LINE_1], "TOF CALIB ");
        strcpy(display_line[LINE_2], "HOLD STILL");
        strcpy(display_line[LINE_3], "SAMPLING  ");
        strcpy(display_line[LINE_4], "SW2: ABORT");
        display_changed = TRUE;
        return;
    }

    if (state == CAL_STATE_TOF_STOP_DONE)
    {
        if (snap.tof_cal_ok)
        {
            strcpy(display_line[LINE_1], "TOF SAVED ");
            Format_Line_Val5(display_line[LINE_2], "STOP:", (int)snap.tof_cal_saved_mm, FALSE, 'm');
            strcpy(display_line[LINE_3], "GUARD: ON ");
            strcpy(display_line[LINE_4], "FRAM OK!  ");
        }
        else
        {
            strcpy(display_line[LINE_1], "TOF ERR!  ");
            strcpy(display_line[LINE_2], "NO TARGET ");
            strcpy(display_line[LINE_3], "PLACE WALL");
            strcpy(display_line[LINE_4], "35..600mm ");
        }
        display_changed = TRUE;
        return;
    }

    if (state == CAL_STATE_SUITE_DONE && snap.suite_blocked_abort)
    {
        strcpy(display_line[LINE_1], "BLK <22cm ");
    }
    else
    {
        strcpy(display_line[LINE_1], Cal_State_Label(state));
    }
    Format_Line_Val5(display_line[LINE_2], "HDG: ", bno055_current_heading, FALSE, 'D');
    Format_Line_Val5(display_line[LINE_3], "DRF:", snap.trim_heading_error, TRUE, 'D');

    strcpy(display_line[LINE_4], "I:N T:N FN");
    display_line[LINE_4][SENSOR_LCD_IMU_COL]  = bno055_present      ? 'Y' : 'N';
    display_line[LINE_4][SENSOR_LCD_TOF_COL]  = vl53l0x_present     ? 'Y' : 'N';
    display_line[LINE_4][SENSOR_LCD_FLOW_COL] = flow_sensor_present ? 'Y' : 'N';
    display_changed = TRUE;
}

//------------------------------------------------------------------------------
// Function: Test_Modes_Process_Display
// Description: Dispatches 4x10 DOGS104 LCD content across the 4 Demo-Day bands.
// Inputs: None
// Outputs: None
//------------------------------------------------------------------------------
void Test_Modes_Process_Display(void)
{
    unsigned char mode = Get_Selected_Test_Mode();

    if (Is_Calibration_Active())
    {
        Cal_Process_Display();
        return;
    }

    switch (mode)
    {
        case TEST_MODE_PROJECT_9:
            Project9_Process_Display();
            display_changed = TRUE;
            return;

        case TEST_MODE_SENSORS:
            Ensure_LCD_4Line();
            if (bno055_present)
            {
                Format_Line_Val5(display_line[LINE_1], "HDG: ", bno055_current_heading, FALSE, 'D');
            }
            else
            {
                strcpy(display_line[LINE_1], "IMU: ---- ");
            }
            if (!vl53l0x_present)
            {
                strcpy(display_line[LINE_2], "TOF: ---- ");
            }
            else if (vl53l0x_range_status != VL53L0X_RANGE_VALID)
            {
                strcpy(display_line[LINE_2], "TOF: OUT  ");
            }
            else
            {
                Format_Line_Val5(display_line[LINE_2], "TOF: ", (int)vl53l0x_last_distance_mm, FALSE, 'm');
            }
            if (flow_sensor_present)
            {
                Format_Line_FlowXY(display_line[LINE_3], 'X', flow_accum_x, flow_delta_x, TRUE);
                Format_Line_FlowXY(display_line[LINE_4], 'Y', flow_accum_y, flow_delta_y, TRUE);
            }
            else
            {
                strcpy(display_line[LINE_3], "FLX: ---- ");
                strcpy(display_line[LINE_4], "FLY: ---- ");
            }
            break;

        case TEST_MODE_IR_CAL:
            Ensure_LCD_4Line();
            switch (cal_step)
            {
                case CAL_STEP_AMBIENT: strcpy(display_line[LINE_1], "IR AMBIENT"); strcpy(display_line[LINE_2], "SW1: CAP  "); break;
                case CAL_STEP_WHITE:   strcpy(display_line[LINE_1], "IR WHITE  "); strcpy(display_line[LINE_2], "SW1: CAP  "); break;
                case CAL_STEP_BLACK:   strcpy(display_line[LINE_1], "IR BLACK  "); strcpy(display_line[LINE_2], "SW1: CAP  "); break;
                case CAL_STEP_SUMMARY:
                    strcpy(display_line[LINE_1], "IR READY! ");
                    {
                        unsigned char pos = Evaluate_Line_Position();
                        if (pos == LINE_CENTER) strcpy(display_line[LINE_2], "POS:CENTR ");
                        else if (pos == LINE_LEFT) strcpy(display_line[LINE_2], "POS:LEFT  ");
                        else if (pos == LINE_RIGHT) strcpy(display_line[LINE_2], "POS:RIGHT ");
                        else if (pos == LINE_GRAY_LEFT || pos == LINE_GRAY_RIGHT) strcpy(display_line[LINE_2], "POS:GRAY  ");
                        else strcpy(display_line[LINE_2], "POS:NONE  ");
                    }
                    break;
                case CAL_STEP_LIVE:
                default:
                    strcpy(display_line[LINE_1], "IR CALIB  ");
                    strcpy(display_line[LINE_2], "SW1: START");
                    break;
            }
            if (ir_cal_delay_ticks > RESET_STATE)
            {
                Format_Wait_Line(display_line[LINE_2], ir_cal_delay_ticks);
            }
            display_line[LINE_3][COL_0] = 'L'; display_line[LINE_3][COL_1] = ':'; display_line[LINE_3][COL_2] = BLANK_SPACE;
            Format_4Digits_At(display_line[LINE_3], COL_3, ADC_Left_Det);
            display_line[LINE_3][COL_7] = BLANK_SPACE; display_line[LINE_3][COL_8] = BLANK_SPACE;
            display_line[LINE_3][COL_9] = BLANK_SPACE; display_line[LINE_3][LAST_CHAR_INDEX] = NULL_CHAR;

            display_line[LINE_4][COL_0] = 'R'; display_line[LINE_4][COL_1] = ':'; display_line[LINE_4][COL_2] = BLANK_SPACE;
            Format_4Digits_At(display_line[LINE_4], COL_3, ADC_Right_Det);
            display_line[LINE_4][COL_7] = BLANK_SPACE; display_line[LINE_4][COL_8] = BLANK_SPACE;
            display_line[LINE_4][COL_9] = BLANK_SPACE; display_line[LINE_4][LAST_CHAR_INDEX] = NULL_CHAR;
            break;

        case TEST_MODE_MOTOR_SUITE:
        default:
            Ensure_LCD_4Line();
            strcpy(display_line[LINE_1], "MTR SUITE ");
            strcpy(display_line[LINE_2], "SW1: START");
            strcpy(display_line[LINE_3], "SW2: STOP ");
            strcpy(display_line[LINE_4], "3-SPD TRIM");
            break;
    }
    display_changed = TRUE;
}
