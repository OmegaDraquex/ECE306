//==============================================================================
// File Name: test_modes.c
// Description: Implementation of the 6 Thumbwheel-selectable modes for ECE 306:
//              Mode 0 (TEST_MODE_PROJECT_9): Project 9 ESP32-WROOM IoT Mode
//              Mode 1 (TEST_MODE_HW_9):      Homework 9 Scrolling Menus (menus.c)
//              Mode 2 (TEST_MODE_I2C_SCAN):  Live I2C Bus & Pin Health Scanner
//              Mode 3 (TEST_MODE_IMU_DIAG):  Self-Healing BNO055 IMU Diagnostics
//              Mode 4 (TEST_MODE_TOF_DIAG):  Self-Healing VL53L0X ToF Diagnostics
//              Mode 5 (TEST_MODE_FLOW_DIAG): Self-Healing PMW3901 Flow Diagnostics
//
//              Features non-locking mode transitions so rotating the thumbwheel
//              switches between sensor diagnostic screens immediately without
//              requiring a power cycle.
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

//------------------------------------------------------------------------------
// Global Mode & Diagnostic State Variables
//------------------------------------------------------------------------------
unsigned char current_test_mode = TEST_MODE_PROJECT_9;
unsigned char test_mode_running = FALSE;

unsigned char i2c_scan_found_count = 0;
unsigned char i2c_scan_addrs[I2C_SCAN_MAX_FOUND] = {0, 0, 0};
unsigned char i2c_sda_pin_high = 1;
unsigned char i2c_scl_pin_high = 1;

static unsigned int mode_last_ticks = 0;
static unsigned int test_timer      = 0;
static unsigned int reprobe_timer   = 0;
static unsigned char calib_divider  = 0;
static unsigned char cached_sys_cal = 0;
static unsigned char cached_gyr_cal = 0;
static unsigned char cached_acc_cal = 0;
static unsigned char cached_mag_cal = 0;

extern char display_line[DISPLAY_LINES][MAX_CHARS];
extern volatile unsigned char display_changed;
extern volatile unsigned int time_ticks_5ms;

//------------------------------------------------------------------------------
// Helper: Format_Hex_Byte
// Description: Writes a 2-digit uppercase hexadecimal byte at dst[0..1].
//------------------------------------------------------------------------------
static void Format_Hex_Byte(char *dst, unsigned char val)
{
    static const char hex_chars[] = "0123456789ABCDEF";
    dst[0] = hex_chars[(val >> 4) & 0x0F];
    dst[1] = hex_chars[val & 0x0F];
}

//------------------------------------------------------------------------------
// Helper: Format_Pin_State_Line
// Description: Formats a 10-character line showing live SDA (P2.0) and SCL
//              (P3.4) logic levels: "SDA:H SCLH" or "SDA:L SCLL".
//------------------------------------------------------------------------------
static void Format_Pin_State_Line(char *line_buf)
{
    I2C_Get_Pin_States(&i2c_sda_pin_high, &i2c_scl_pin_high);
    strcpy(line_buf, "SDA:H SCLH");
    line_buf[4] = i2c_sda_pin_high ? 'H' : 'L';
    line_buf[9] = i2c_scl_pin_high ? 'H' : 'L';
}

//------------------------------------------------------------------------------
// Function: Get_Selected_Test_Mode
// Description: Decodes Thumbwheel potentiometer ADC value (0..1023) into 1 of 7
//              modes. When Homework 9 menu is locked (inside Main Menu or a
//              sub-menu), keeps TEST_MODE_HW_9 active so the thumbwheel scrolls
//              the menu items without switching modes.
//
// Thumbwheel ADC bands (0..1023, 7 equal regions of ~146 counts):
//   Mode 0 (IoT)      :   0..146
//   Mode 1 (HW9)      : 147..292
//   Mode 2 (I2C Scan) : 293..438
//   Mode 3 (IMU Diag) : 439..584
//   Mode 4 (ToF Diag) : 585..730
//   Mode 5 (Flow Diag): 731..876
//   Mode 6 (CAL)      : 877..1023
//------------------------------------------------------------------------------
unsigned char Get_Selected_Test_Mode(void)
{
    if (ADC_Thumb <= THUMB_MODE_0_MAX)
    {
        return TEST_MODE_PROJECT_9;
    }
    else if (ADC_Thumb <= THUMB_MODE_1_MAX)
    {
        return TEST_MODE_TOF_DIAG;
    }
    else if (ADC_Thumb <= THUMB_MODE_2_MAX)
    {
        return TEST_MODE_IMU_DIAG;
    }
    else if (ADC_Thumb <= THUMB_MODE_3_MAX)
    {
        return TEST_MODE_FLOW_DIAG;
    }
    else if (ADC_Thumb <= THUMB_MODE_4_MAX)
    {
        return TEST_MODE_IR_CAL;
    }
    else if (ADC_Thumb <= THUMB_MODE_5_MAX)
    {
        return TEST_MODE_MOTOR_SUITE;
    }
    else if (ADC_Thumb <= THUMB_MODE_6_MAX)
    {
        return TEST_MODE_TURN_CAL;
    }
    else if (ADC_Thumb <= THUMB_MODE_7_MAX)
    {
        return TEST_MODE_SLALOM;
    }
    else if (ADC_Thumb <= THUMB_MODE_8_MAX)
    {
        return TEST_MODE_SYS_STATUS;
    }
    else
    {
        return TEST_MODE_ROOMBA_MAP;
    }
}

//------------------------------------------------------------------------------
// Function: Start_Selected_Test_Mode
// Description: Triggers an immediate action or re-probe for the currently
//              selected mode WITHOUT locking test_mode_running across modes.
//------------------------------------------------------------------------------
void Start_Selected_Test_Mode(void)
{
    current_test_mode = Get_Selected_Test_Mode();
    test_mode_running = FALSE;
    mode_last_ticks = time_ticks_5ms;
    test_timer = 0;
    reprobe_timer = 0;

    switch (current_test_mode)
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
            Advance_Calibration_Step();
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
}

//------------------------------------------------------------------------------
// Helper: sensors_power_ready
// Description: Verifies >= 5.00V battery rail stability for 1.0s (200 x 5ms)
//              before permitting shared I2C sensor probing.
//------------------------------------------------------------------------------
static unsigned char sensors_power_ready(void)
{
    static unsigned int power_good_ticks = 0;
    if ((Get_Battery_Voltage_Atomic() >= BAT_MIN_ENABLE_HUNDREDTHS) && (P2OUT & DAC_ENB))
    {
        if (power_good_ticks < 200)
        {
            power_good_ticks++;
            return FALSE;
        }
        return TRUE;
    }
    else
    {
        power_good_ticks = 0;
        return FALSE;
    }
}

//------------------------------------------------------------------------------
// Helper: Ensure_Sensors_Initialized
// Description: Globally probes missing I2C sensors (BNO055, VL53L0X, Optical
//              Flow) at 1.0s intervals once 5V power is stable, across ALL
//              thumbwheel dial modes (including Mode 0 IoT and Mode 8 Status).
//------------------------------------------------------------------------------
static void Ensure_Sensors_Initialized(void)
{
    static unsigned int bg_last_ticks = 0;
    static unsigned int bg_reprobe_ticks = 0;
    static unsigned int bg_poll_ticks = 0;
    unsigned int cur = time_ticks_5ms;
    unsigned int elapsed = cur - bg_last_ticks;

    if (elapsed == 0)
    {
        return;
    }
    bg_last_ticks = cur;
    bg_reprobe_ticks += elapsed;
    bg_poll_ticks += elapsed;

    if (!sensors_power_ready())
    {
        return;
    }

    if (bg_reprobe_ticks >= 200)
    {
        bg_reprobe_ticks = 0;
        if (!bno055_present)
        {
            Init_BNO055();
        }
        if (!vl53l0x_present)
        {
            Init_VL53L0X();
        }
        if (!flow_sensor_present)
        {
            Init_Flow_Sensor();
        }
    }

    // Keep BNO055 telemetry fresh and self-healed every 250ms when in Mode 0/8
    if (bg_poll_ticks >= 50)
    {
        bg_poll_ticks = 0;
        if (bno055_present)
        {
            BNO055_Read_Motion_Telemetry(0, 0);
        }
    }
}

//------------------------------------------------------------------------------
// Function: Run_Selected_Test_Mode
// Description: Dispatches periodic background execution for the active mode.
//------------------------------------------------------------------------------
void Run_Selected_Test_Mode(void)
{
    unsigned char mode = Get_Selected_Test_Mode();

    // Check thumbwheel transitions FIRST so dial turns are never locked out
    // during *_DONE hold screens or a pre-start countdown (#8)
    if (mode != current_test_mode)
    {
        current_test_mode = mode;
        test_mode_running = FALSE;
        test_timer = 0;
        reprobe_timer = 0;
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

            // Initialize mode resources on switch
            if (mode == TEST_MODE_MOTOR_SUITE || mode == TEST_MODE_TURN_CAL ||
                mode == TEST_MODE_SLALOM || mode == TEST_MODE_ROOMBA_MAP)
            {
                Start_Test_Mode_Cal();
            }
        }

        display_changed = TRUE;
    }

    // Always maintain background ESP32 Wi-Fi, ICMP keep-alive, and +IPD parser across ALL modes (#11)
    Run_Project_9();

    if (Is_Calibration_Active())
    {
        Run_Calibration_Tick();
        // Avoid redundant I2C probes on ticks where calibration already used the bus (#10)
        if (!Cal_Accessed_I2C_This_Tick())
        {
            Ensure_Sensors_Initialized();
        }
        return;
    }

    Ensure_Sensors_Initialized();

    switch (mode)
    {
        case TEST_MODE_PROJECT_9:
            break;

        case TEST_MODE_TOF_DIAG:
            Run_Test_Mode_7_TOF();
            break;

        case TEST_MODE_IMU_DIAG:
            Run_Test_Mode_0_Diag();
            break;

        case TEST_MODE_FLOW_DIAG:
            Run_Test_Mode_8_Flow();
            break;

        case TEST_MODE_IR_CAL:
            Run_IR_Cal_Tick();
            break;

        case TEST_MODE_MOTOR_SUITE:
        case TEST_MODE_TURN_CAL:
        case TEST_MODE_SLALOM:
        case TEST_MODE_ROOMBA_MAP:
            Run_Test_Mode_Cal();
            break;

        case TEST_MODE_SYS_STATUS:
        default:
            break;
    }
}

//------------------------------------------------------------------------------
// Function: Stop_Active_Test_Mode
// Description: Halts motors and clears any active test mode lock.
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

//==============================================================================
// MODE 3: Self-Healing BNO055 9-DOF IMU Telemetry Diagnostic
//==============================================================================
void Start_Test_Mode_0_Diag(void)
{
    All_Motors_Off();
    Emitter_Off();
    Ensure_LCD_4Line();
    I2C_Bus_Recover();
    Init_BNO055();
    if (bno055_present)
    {
        BNO055_Get_Calib_Status(&cached_sys_cal, &cached_gyr_cal, &cached_acc_cal, &cached_mag_cal);
    }
    test_timer = 0;
    reprobe_timer = 0;
    calib_divider = 0;
    mode_last_ticks = time_ticks_5ms;
    display_changed = TRUE;
}

void Run_Test_Mode_0_Diag(void)
{
    unsigned int current_ticks = time_ticks_5ms;
    unsigned int elapsed = current_ticks - mode_last_ticks;

    if (elapsed == 0)
    {
        return;
    }
    mode_last_ticks = current_ticks;
    test_timer += elapsed;
    reprobe_timer += elapsed;

    if (!sensors_power_ready())
    {
        display_changed = TRUE;
        return;
    }

    if (bno055_present)
    {
        if (test_timer >= DIAG_FAST_POLL_TICKS)
        {
            test_timer = 0;
            BNO055_Read_Motion_Telemetry(0, 0);
            calib_divider++;
            if (calib_divider >= 10 && bno055_present)
            {
                calib_divider = 0;
                BNO055_Get_Calib_Status(&cached_sys_cal, &cached_gyr_cal, &cached_acc_cal, &cached_mag_cal);
            }
            display_changed = TRUE;
        }
    }
    else
    {
        if (reprobe_timer >= DIAG_REPROBE_TICKS)
        {
            reprobe_timer = 0;
            Init_BNO055();
            display_changed = TRUE;
        }
    }
}

//==============================================================================
// MODE 4: Self-Healing VL53L0X Time-of-Flight Rangefinder Diagnostic
//==============================================================================
void Start_Test_Mode_7_TOF(void)
{
    All_Motors_Off();
    Emitter_Off();
    Ensure_LCD_4Line();
    I2C_Bus_Recover();
    Init_VL53L0X();
    test_timer = 0;
    reprobe_timer = 0;
    mode_last_ticks = time_ticks_5ms;
    display_changed = TRUE;
}

void Run_Test_Mode_7_TOF(void)
{
    unsigned int current_ticks = time_ticks_5ms;
    unsigned int elapsed = current_ticks - mode_last_ticks;

    if (elapsed == 0)
    {
        return;
    }
    mode_last_ticks = current_ticks;
    test_timer += elapsed;
    reprobe_timer += elapsed;

    if (!sensors_power_ready())
    {
        display_changed = TRUE;
        return;
    }

    if (vl53l0x_present)
    {
        if (test_timer >= DIAG_TOF_POLL_TICKS)
        {
            test_timer = 0;
            VL53L0X_Read_Distance_mm();
            display_changed = TRUE;
        }
    }
    else
    {
        if (reprobe_timer >= DIAG_REPROBE_TICKS)
        {
            reprobe_timer = 0;
            Init_VL53L0X();
            display_changed = TRUE;
        }
    }
}

//==============================================================================
// MODE 5: Self-Healing PMW3901 / XIAO Optical Flow Odometry Diagnostic
//==============================================================================
void Start_Test_Mode_8_Flow(void)
{
    All_Motors_Off();
    Emitter_Off();
    Ensure_LCD_4Line();
    I2C_Bus_Recover();
    Init_Flow_Sensor();
    Flow_Reset_Origin();
    test_timer = 0;
    reprobe_timer = 0;
    mode_last_ticks = time_ticks_5ms;
    display_changed = TRUE;
}

void Run_Test_Mode_8_Flow(void)
{
    unsigned int current_ticks = time_ticks_5ms;
    unsigned int elapsed = current_ticks - mode_last_ticks;

    if (elapsed == 0 || Is_Calibration_Active())
    {
        return;
    }
    mode_last_ticks = current_ticks;
    test_timer += elapsed;
    reprobe_timer += elapsed;

    if (!sensors_power_ready())
    {
        display_changed = TRUE;
        return;
    }

    if (flow_sensor_present)
    {
        if (test_timer >= DIAG_TOF_POLL_TICKS)
        {
            test_timer = 0;
            Flow_Update_Odometry();
            display_changed = TRUE;
        }
    }
    else
    {
        if (reprobe_timer >= 200)
        {
            reprobe_timer = 0;
            Init_Flow_Sensor();
            display_changed = TRUE;
        }
    }
}

//==============================================================================
// MODE 6: Master Autonomous Calibration Launcher
//==============================================================================

//------------------------------------------------------------------------------
// Function: Start_Test_Mode_Cal
// Description: Enters CAL mode idle screen. Does NOT start motors.
//              Recovers I2C bus and probes all sensors so the readiness summary
//              and live ToF clearance are active immediately on dial turn.
//              SW1 press (dispatched via Start_Selected_Test_Mode) is what
//              fires Start_Master_Autonomous_Calibration().
//------------------------------------------------------------------------------
void Start_Test_Mode_Cal(void)
{
    All_Motors_Off();
    Set_DAC_Target(DAC_BRAKE_VALUE);
    Emitter_Off();
    Ensure_LCD_4Line();
    I2C_Bus_Recover();

    if (!bno055_present) Init_BNO055();
    if (!vl53l0x_present) Init_VL53L0X();
    if (!flow_sensor_present) Init_Flow_Sensor();

    test_timer = 0;
    reprobe_timer = 0;
    mode_last_ticks = time_ticks_5ms;
    display_changed = TRUE;
}

//------------------------------------------------------------------------------
// Function: Run_Test_Mode_Cal
// Description: Keeps sensors active and polls them while in CAL idle mode so
//              the operator can see live ToF obstacle distance, sensor health,
//              and IMU readiness before triggering SW1.
//------------------------------------------------------------------------------
void Run_Test_Mode_Cal(void)
{
    unsigned int current_ticks = time_ticks_5ms;
    unsigned int elapsed = current_ticks - mode_last_ticks;

    if (elapsed == 0)
    {
        return;
    }
    mode_last_ticks = current_ticks;
    test_timer += elapsed;
    reprobe_timer += elapsed;

    if (!sensors_power_ready())
    {
        display_changed = TRUE;
        return;
    }

    // Poll live sensors every 100ms (20 ticks of 5ms)
    if (test_timer >= DIAG_TOF_POLL_TICKS)
    {
        test_timer = 0;

        if (vl53l0x_present)
        {
            VL53L0X_Read_Distance_mm();
        }
        if (bno055_present)
        {
            BNO055_Read_Motion_Telemetry(0, 0);
        }
        display_changed = TRUE;
    }

    // Reprobe any missing sensors every 1.0s (200 ticks of 5ms)
    if (reprobe_timer >= 200)
    {
        reprobe_timer = 0;
        if (!bno055_present)
        {
            Init_BNO055();
            display_changed = TRUE;
        }
        if (!vl53l0x_present)
        {
            Init_VL53L0X();
            display_changed = TRUE;
        }
        if (!flow_sensor_present)
        {
            Init_Flow_Sensor();
            display_changed = TRUE;
        }
    }
}

//==============================================================================
// Helper: Cal_State_Label
// Description: Returns a 10-char (padded) ASCII label for each calibration
//              state so it can be written directly into display_line[LINE_1].
//              All strings are exactly 10 visible chars + null terminator = 11.
//==============================================================================
static const char * Cal_State_Label(Cal_State_t state)
{
    switch (state)
    {
        case CAL_STATE_PRE_START_DELAY:  return "PRE-START ";
        case CAL_STATE_VMIN_INIT:
        case CAL_STATE_VMIN_RAMP_LEFT:
        case CAL_STATE_VMIN_HOLD_LEFT:   return "VMIN L RMP";
        case CAL_STATE_VMIN_PAUSE:       return "VMIN PAUSE";
        case CAL_STATE_VMIN_RAMP_RIGHT:
        case CAL_STATE_VMIN_HOLD_RIGHT:  return "VMIN R RMP";
        case CAL_STATE_VMIN_DONE:        return "VMIN DONE ";
        case CAL_STATE_SCAN360_INIT:
        case CAL_STATE_SCAN360_RUN:      return "SCAN 360  ";
        case CAL_STATE_SCAN360_ALIGN:    return "ALIGNING  ";
        case CAL_STATE_TRIM_INIT:
        case CAL_STATE_TRIM_DRIVE_FWD:   return "TRIM FWD  ";
        case CAL_STATE_TRIM_PAUSE_REV:   return "TRIM PAUSE";
        case CAL_STATE_TRIM_DRIVE_REV:   return "TRIM REV  ";
        case CAL_STATE_TRIM_EVALUATE:    return "TRIM EVAL ";
        case CAL_STATE_TRIM_SETTLE:      return "TRIM SETTL";
        case CAL_STATE_TRIM_DONE:        return "TRIM DONE ";
        case CAL_STATE_TURN_INIT:
        case CAL_STATE_TURN_RUNNING:     return "TURN RUN  ";
        case CAL_STATE_TURN_DONE:        return "TURN DONE ";
        case CAL_STATE_DIST_INIT:
        case CAL_STATE_DIST_RUNNING:     return "DIST DRIVE";
        case CAL_STATE_DIST_DONE:        return "DIST DONE ";
        case CAL_STATE_TOF_TEST_INIT:
        case CAL_STATE_TOF_TEST_APPROACH:return "TOF TEST  ";
        case CAL_STATE_TOF_TEST_DONE:    return "TOF DONE  ";
        case CAL_STATE_SHUTTLE_FWD_INIT:
        case CAL_STATE_SHUTTLE_FWD_RUN:       return "SHTL FWD  ";
        case CAL_STATE_SHUTTLE_PAUSE:         return "SHTL PAUSE";
        case CAL_STATE_SHUTTLE_REV_INIT:
        case CAL_STATE_SHUTTLE_REV_RUN:       return "SHTL REV  ";
        case CAL_STATE_SHUTTLE_DONE:          return "SHTL DONE ";
        case CAL_STATE_SUITE_INIT:
        case CAL_STATE_SUITE_VMIN_L_RUN:
        case CAL_STATE_SUITE_VMIN_L_HOLD:     return "SUT VMIN L";
        case CAL_STATE_SUITE_VMIN_PAUSE:      return "SUT PAUSE ";
        case CAL_STATE_SUITE_VMIN_R_RUN:
        case CAL_STATE_SUITE_VMIN_R_HOLD:     return "SUT VMIN R";
        case CAL_STATE_SUITE_SCAN_INIT:
        case CAL_STATE_SUITE_SCAN_RUN:        return "SUT SCAN  ";
        case CAL_STATE_SUITE_SCAN_ALIGN:      return "SUT ALIGN ";
        case CAL_STATE_SUITE_FAST_7CM_INIT:
        case CAL_STATE_SUITE_FAST_7CM_FWD:
        case CAL_STATE_SUITE_FAST_7CM_PAUSE:
        case CAL_STATE_SUITE_FAST_7CM_REV:
        case CAL_STATE_SUITE_FAST_18CM_INIT:
        case CAL_STATE_SUITE_FAST_18CM_FWD:
        case CAL_STATE_SUITE_FAST_18CM_PAUSE:
        case CAL_STATE_SUITE_FAST_18CM_REV:   return "FST TRIM  ";
        case CAL_STATE_SUITE_MED_18CM_INIT:
        case CAL_STATE_SUITE_MED_18CM_FWD:
        case CAL_STATE_SUITE_MED_18CM_PAUSE:
        case CAL_STATE_SUITE_MED_18CM_REV:    return "MED TRIM  ";
        case CAL_STATE_SUITE_SLOW_18CM_INIT:
        case CAL_STATE_SUITE_SLOW_18CM_FWD:
        case CAL_STATE_SUITE_SLOW_18CM_PAUSE:
        case CAL_STATE_SUITE_SLOW_18CM_REV:   return "SLW TRIM  ";
        case CAL_STATE_SUITE_EVAL:           return "SUT EVAL  ";
        case CAL_STATE_SUITE_DONE:           return "SUT DONE  ";
        case CAL_STATE_ADAPT_TURN_INIT:
        case CAL_STATE_ADAPT_TURN_RUN:       return "ADAPT TURN";
        case CAL_STATE_ADAPT_TURN_PAUSE:     return "TRN PAUSE ";
        case CAL_STATE_ADAPT_TURN_DONE:      return "TRN OK    ";
        case CAL_STATE_SLALOM_INIT:
        case CAL_STATE_SLALOM_DRIVE:         return "SLALOM RUN";
        case CAL_STATE_SLALOM_AVOID_TURN:
        case CAL_STATE_SLALOM_AVOID_FWD:
        case CAL_STATE_SLALOM_AVOID_RETURN:  return "SLA AVOID ";
        case CAL_STATE_SLALOM_LINE_REV:
        case CAL_STATE_SLALOM_LINE_TURN:     return "SLA LINE  ";
        case CAL_STATE_ROOMBA_MAP_INIT:
        case CAL_STATE_ROOMBA_MAP_DRIVE:     return "MAP DRIVE ";
        case CAL_STATE_ROOMBA_MAP_WALL_PAUSE:return "MAP BUMP  ";
        case CAL_STATE_ROOMBA_MAP_REVERSE:   return "MAP REV   ";
        case CAL_STATE_ROOMBA_MAP_TURN_INIT:
        case CAL_STATE_ROOMBA_MAP_TURN_RUN:  return "MAP TURN  ";
        case CAL_STATE_ROOMBA_MAP_DONE:      return "MAP DONE  ";
        case CAL_STATE_SHAPE_DONE:            return "SHAPE DONE";
        case CAL_STATE_MASTER_AUTO:      return "AUTO CAL  ";
        default:                         return "CAL IDLE  ";
    }
}

//==============================================================================
// Function: Cal_Process_Display
// Description: Overrides normal mode display during any active calibration
//              phase.  Shows all 4 lines of live telemetry regardless of
//              thumbwheel position so the operator never loses visibility.
//
// LCD Layout (10 chars per line):
//   Line 1: Phase label          e.g. "SCAN 360  " / "ALIGNING  "
//   Line 2: Current IMU heading  e.g. "HDG: 0273D"
//   Line 3: Best open heading or ToF distance or trim error
//   Line 4: ToF live / DAC rail / sensor presence summary
//
// All strings are padded to exactly 10 chars before the null at index [10].
//==============================================================================
static void Cal_Process_Display(void)
{
    Cal_State_t state = cal_state;
    Cal_Display_Snapshot_t snap;

    Get_Cal_Display_Snapshot(&snap);
    Ensure_LCD_4Line();

    if (state == CAL_STATE_PRE_START_DELAY)
    {
        unsigned int t = snap.pre_start_ticks_left;
        unsigned char tenths = 0;
        while (t >= 20U && tenths < 99U)
        {
            t -= 20U;
            tenths++;
        }
        strcpy(display_line[LINE_1], "WAIT  . s ");
        display_line[LINE_1][5] = (tenths >= 10U) ? ('0' + (char)(tenths >= 20U ? 2 : 1)) : '0';
        display_line[LINE_1][7] = '0' + (char)(tenths >= 20U ? tenths - 20U : (tenths >= 10U ? tenths - 10U : tenths));
        strcpy(display_line[LINE_2], "HANDS OFF ");
        strcpy(display_line[LINE_3], Cal_State_Label(snap.pre_start_next_state));
        strcpy(display_line[LINE_4], "SW2: ABORT");
        display_changed = TRUE;
        return;
    }

    if (state == CAL_STATE_STEP_BACK_PAUSE)
    {
        strcpy(display_line[LINE_1], "STEP 0/4  ");
        display_line[LINE_1][5] = '0' + (char)snap.step_index;

        display_line[LINE_2][0] = 'T';
        display_line[LINE_2][1] = 'O';
        display_line[LINE_2][2] = 'F';
        display_line[LINE_2][3] = ':';
        display_line[LINE_2][4] = ' ';
        Format_4Digits_At(display_line[LINE_2], 5, snap.step_tof_mm);
        display_line[LINE_2][9] = 'm';
        display_line[LINE_2][10] = '\0';

        display_line[LINE_3][0] = 'F';
        display_line[LINE_3][1] = 'L';
        display_line[LINE_3][2] = 'O';
        display_line[LINE_3][3] = ':';
        display_line[LINE_3][4] = (snap.step_flow_y >= 0) ? '+' : '-';
        Format_4Digits_At(display_line[LINE_3], 5, (unsigned int)(snap.step_flow_y >= 0 ? snap.step_flow_y : -snap.step_flow_y));
        display_line[LINE_3][9] = ' ';
        display_line[LINE_3][10] = '\0';

        strcpy(display_line[LINE_4], "SW1: NEXT ");
        display_changed = TRUE;
        return;
    }

    // ---- Line 1: Phase label ------------------------------------------------
    strcpy(display_line[LINE_1], Cal_State_Label(state));

    // ---- Line 2: Current IMU heading or Arc Rotation -----------------------
    if (state == CAL_STATE_SHAPE_HEART_ARC1_INIT || state == CAL_STATE_SHAPE_HEART_ARC1_RUN ||
        state == CAL_STATE_SHAPE_HEART_ARC2_INIT || state == CAL_STATE_SHAPE_HEART_ARC2_RUN)
    {
        display_line[LINE_2][0] = 'R';
        display_line[LINE_2][1] = 'O';
        display_line[LINE_2][2] = 'T';
        display_line[LINE_2][3] = ':';
        display_line[LINE_2][4] = ' ';
        Format_4Digits_At(display_line[LINE_2], 5, snap.circle_accum_deg);
        display_line[LINE_2][9] = 'D';
        display_line[LINE_2][10] = '\0';
    }
    else
    {
        display_line[LINE_2][0] = 'H';
        display_line[LINE_2][1] = 'D';
        display_line[LINE_2][2] = 'G';
        display_line[LINE_2][3] = ':';
        display_line[LINE_2][4] = ' ';
        Format_4Digits_At(display_line[LINE_2], 5, (unsigned int)bno055_current_heading);
        display_line[LINE_2][9] = 'D';
        display_line[LINE_2][10] = '\0';
    }

    // ---- Line 3: Phase-specific secondary value -----------------------------
    // Scan: best open heading so far ("BST: xxxxD")
    // Align/Turn: heading error ("ERR: sxxxD"  s=+/-)
    // Trim fwd/rev/eval: drift error ("DRF: sxxxD")
    // Distance/ToF: live sensor reading ("TOF: xxxxm")
    // Shapes: Optical Flow displacement ("X: +xxxx  ")
    switch (state)
    {
        case CAL_STATE_VMIN_INIT:
        case CAL_STATE_VMIN_RAMP_LEFT:
        case CAL_STATE_VMIN_HOLD_LEFT:
        case CAL_STATE_VMIN_PAUSE:
        case CAL_STATE_VMIN_RAMP_RIGHT:
        case CAL_STATE_VMIN_HOLD_RIGHT:
        case CAL_STATE_VMIN_DONE:
            display_line[LINE_3][0] = 'Y';
            display_line[LINE_3][1] = 'A';
            display_line[LINE_3][2] = 'W';
            display_line[LINE_3][3] = ':';
            display_line[LINE_3][4] = (bno055_current_yaw_rate >= 0) ? '+' : '-';
            Format_4Digits_At(display_line[LINE_3], 5, (unsigned int)((bno055_current_yaw_rate < 0) ? -bno055_current_yaw_rate : bno055_current_yaw_rate));
            display_line[LINE_3][9] = 'D';
            display_line[LINE_3][10] = '\0';
            break;

        case CAL_STATE_SCAN360_INIT:
        case CAL_STATE_SCAN360_RUN:
            display_line[LINE_3][0] = 'B';
            display_line[LINE_3][1] = 'S';
            display_line[LINE_3][2] = 'T';
            display_line[LINE_3][3] = ':';
            display_line[LINE_3][4] = ' ';
            Format_4Digits_At(display_line[LINE_3], 5, (unsigned int)snap.scan_best_heading);
            display_line[LINE_3][9] = 'D';
            display_line[LINE_3][10] = '\0';
            break;

        case CAL_STATE_SCAN360_ALIGN:
        case CAL_STATE_TURN_INIT:
        case CAL_STATE_TURN_RUNNING:
        {
            int err = PID_Compute_Heading_Error(snap.turn_target_heading, bno055_current_heading);
            int abs_err = (err < 0) ? -err : err;
            display_line[LINE_3][0] = 'E';
            display_line[LINE_3][1] = 'R';
            display_line[LINE_3][2] = 'R';
            display_line[LINE_3][3] = ':';
            display_line[LINE_3][4] = (err >= 0) ? '+' : '-';
            Format_4Digits_At(display_line[LINE_3], 5, (unsigned int)abs_err);
            display_line[LINE_3][9] = 'D';
            display_line[LINE_3][10] = '\0';
            break;
        }

        case CAL_STATE_TRIM_INIT:
        case CAL_STATE_TRIM_DRIVE_FWD:
        case CAL_STATE_TRIM_PAUSE_REV:
        case CAL_STATE_TRIM_DRIVE_REV:
        case CAL_STATE_TRIM_EVALUATE:
        case CAL_STATE_TRIM_DONE:
        {
            int abs_drift = (snap.trim_heading_error < 0) ? -snap.trim_heading_error : snap.trim_heading_error;
            display_line[LINE_3][0] = 'D';
            display_line[LINE_3][1] = 'R';
            display_line[LINE_3][2] = 'F';
            display_line[LINE_3][3] = ':';
            display_line[LINE_3][4] = (snap.trim_heading_error >= 0) ? '+' : '-';
            Format_4Digits_At(display_line[LINE_3], 5, (unsigned int)abs_drift);
            display_line[LINE_3][9] = 'D';
            display_line[LINE_3][10] = '\0';
            break;
        }

        case CAL_STATE_TRIM_SETTLE:
            strcpy(display_line[LINE_3], "PAUSE 0.5s");
            break;

        case CAL_STATE_SHAPE_SQUARE_LEG_INIT:
        case CAL_STATE_SHAPE_SQUARE_LEG_RUN:
        case CAL_STATE_SHAPE_SQUARE_LEG_HALT:
        case CAL_STATE_SHAPE_SQUARE_TURN_INIT:
        case CAL_STATE_SHAPE_SQUARE_TURN_RUN:
        case CAL_STATE_SHAPE_HEART_LEG1_INIT:
        case CAL_STATE_SHAPE_HEART_LEG1_RUN:
        case CAL_STATE_SHAPE_HEART_ARC1_INIT:
        case CAL_STATE_SHAPE_HEART_ARC1_RUN:
        case CAL_STATE_SHAPE_HEART_CLEFT_INIT:
        case CAL_STATE_SHAPE_HEART_CLEFT_RUN:
        case CAL_STATE_SHAPE_HEART_ARC2_INIT:
        case CAL_STATE_SHAPE_HEART_ARC2_RUN:
        case CAL_STATE_SHAPE_HEART_LEG2_INIT:
        case CAL_STATE_SHAPE_HEART_LEG2_RUN:
        case CAL_STATE_SHAPE_DONE:
            display_line[LINE_3][0] = 'X';
            display_line[LINE_3][1] = ':';
            display_line[LINE_3][2] = (flow_accum_x >= 0) ? '+' : '-';
            Format_4Digits_At(display_line[LINE_3], 3, (unsigned int)(flow_accum_x >= 0 ? flow_accum_x : -flow_accum_x));
            display_line[LINE_3][7] = ' ';
            display_line[LINE_3][8] = ' ';
            display_line[LINE_3][9] = ' ';
            display_line[LINE_3][10] = '\0';
            break;

        case CAL_STATE_ROOMBA_INIT:
        case CAL_STATE_ROOMBA_DRIVE:
        case CAL_STATE_ROOMBA_WALL_PAUSE:
        case CAL_STATE_ROOMBA_REVERSE:
        case CAL_STATE_ROOMBA_TURN_INIT:
        case CAL_STATE_ROOMBA_TURN_RUN:
            display_line[LINE_3][0] = 'B';
            display_line[LINE_3][1] = 'U';
            display_line[LINE_3][2] = 'M';
            display_line[LINE_3][3] = 'P';
            display_line[LINE_3][4] = ':';
            Format_4Digits_At(display_line[LINE_3], 5, snap.roomba_bump_count);
            display_line[LINE_3][9] = ' ';
            display_line[LINE_3][10] = '\0';
            break;

        case CAL_STATE_DIST_INIT:
        case CAL_STATE_DIST_RUNNING:
        case CAL_STATE_DIST_DONE:
        case CAL_STATE_TOF_TEST_INIT:
        case CAL_STATE_TOF_TEST_APPROACH:
        case CAL_STATE_TOF_TEST_DONE:
            display_line[LINE_3][0] = 'T';
            display_line[LINE_3][1] = 'O';
            display_line[LINE_3][2] = 'F';
            display_line[LINE_3][3] = ':';
            display_line[LINE_3][4] = ' ';
            Format_4Digits_At(display_line[LINE_3], 5, vl53l0x_last_distance_mm);
            display_line[LINE_3][9] = 'm';
            display_line[LINE_3][10] = '\0';
            break;

        default:
            strcpy(display_line[LINE_3], "          ");
            break;
    }

    // ---- Line 4: Sensor presence summary + max dist found in scan ----------
    // During 360 scan: "MX:xxxxmm " or "OUT RANGE " when clearest path found
    // During shapes: "Y: +xxxx  " (live optical flow Y)
    // All other phases: "I:Y T:Y FY" (sensor liveness flags)
    if (state == CAL_STATE_SCAN360_INIT || state == CAL_STATE_SCAN360_RUN)
    {
        if (snap.scan_max_dist_mm >= 2000)
        {
            strcpy(display_line[LINE_4], "OUT RANGE ");
        }
        else
        {
            display_line[LINE_4][0] = 'M';
            display_line[LINE_4][1] = 'X';
            display_line[LINE_4][2] = ':';
            Format_4Digits_At(display_line[LINE_4], 3, snap.scan_max_dist_mm);
            display_line[LINE_4][7] = 'm';
            display_line[LINE_4][8] = 'm';
            display_line[LINE_4][9] = ' ';
            display_line[LINE_4][10] = '\0';
        }
    }
    else if (state >= CAL_STATE_ROOMBA_INIT && state <= CAL_STATE_ROOMBA_TURN_RUN)
    {
        display_line[LINE_4][0] = 'D';
        display_line[LINE_4][1] = 'A';
        display_line[LINE_4][2] = 'C';
        display_line[LINE_4][3] = ':';
        Format_4Digits_At(display_line[LINE_4], 4, snap.roomba_current_dac);
        display_line[LINE_4][8] = ' ';
        display_line[LINE_4][9] = ' ';
        display_line[LINE_4][10] = '\0';
    }
    else if (state >= CAL_STATE_SHAPE_SQUARE_LEG_INIT && state <= CAL_STATE_SHAPE_DONE)
    {
        display_line[LINE_4][0] = 'Y';
        display_line[LINE_4][1] = ':';
        display_line[LINE_4][2] = (flow_accum_y >= 0) ? '+' : '-';
        Format_4Digits_At(display_line[LINE_4], 3, (unsigned int)(flow_accum_y >= 0 ? flow_accum_y : -flow_accum_y));
        display_line[LINE_4][7] = ' ';
        display_line[LINE_4][8] = ' ';
        display_line[LINE_4][9] = ' ';
        display_line[LINE_4][10] = '\0';
    }
    else
    {
        strcpy(display_line[LINE_4], "I:N T:N FN");
        display_line[LINE_4][2] = bno055_present      ? 'Y' : 'N';
        display_line[LINE_4][6] = vl53l0x_present     ? 'Y' : 'N';
        display_line[LINE_4][9] = flow_sensor_present ? 'Y' : 'N';
    }

    display_changed = TRUE;
}

//==============================================================================
// Test Mode Display Telemetry Dispatcher
//==============================================================================
void Test_Modes_Process_Display(void)
{
    unsigned char mode = Get_Selected_Test_Mode();
    int yaw_rate;

    // Calibration active: override all display content with live cal telemetry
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

        case TEST_MODE_IMU_DIAG:
            Ensure_LCD_4Line();
            if (!bno055_present)
            {
                strcpy(display_line[LINE_1], "IMU: NOT-F");
                strcpy(display_line[LINE_2], "ID:0x00   ");
                Format_Hex_Byte(&display_line[LINE_2][5], bno055_chip_id);
                Format_Pin_State_Line(display_line[LINE_3]);
                strcpy(display_line[LINE_4], "SW1: RETRY");
            }
            else
            {
                // Line 1 shows active I2C address (28 or 29) and live OPR_MODE (08)
                strcpy(display_line[LINE_1], "IMU28 M:08");
                Format_Hex_Byte(&display_line[LINE_1][3], bno055_active_addr);
                Format_Hex_Byte(&display_line[LINE_1][8], bno055_opr_mode);

                // Line 2: Heading in degrees
                display_line[LINE_2][0] = 'H';
                display_line[LINE_2][1] = 'D';
                display_line[LINE_2][2] = 'G';
                display_line[LINE_2][3] = ':';
                display_line[LINE_2][4] = ' ';
                Format_4Digits_At(display_line[LINE_2], 5, (unsigned int)bno055_current_heading);
                display_line[LINE_2][9] = 'D';
                display_line[LINE_2][10] = '\0';

                // Line 3: Yaw rate in deg/s
                yaw_rate = bno055_current_yaw_rate;
                display_line[LINE_3][0] = 'Y';
                display_line[LINE_3][1] = 'A';
                display_line[LINE_3][2] = 'W';
                display_line[LINE_3][3] = ':';
                if (yaw_rate < 0)
                {
                    display_line[LINE_3][4] = '-';
                    yaw_rate = -yaw_rate;
                }
                else
                {
                    display_line[LINE_3][4] = '+';
                }
                Format_4Digits_At(display_line[LINE_3], 5, (unsigned int)yaw_rate);
                display_line[LINE_3][9] = ' ';
                display_line[LINE_3][10] = '\0';

                // Line 4: Calibration status (sampled lazily in Run_Test_Mode_0_Diag)
                strcpy(display_line[LINE_4], "S:0 G:0 A0");
                display_line[LINE_4][2] = (char)('0' + cached_sys_cal);
                display_line[LINE_4][6] = (char)('0' + cached_gyr_cal);
                display_line[LINE_4][9] = (char)('0' + cached_acc_cal);
            }
            break;

        case TEST_MODE_TOF_DIAG:
            Ensure_LCD_4Line();
            strcpy(display_line[LINE_1], "TOF RANGE ");
            if (!vl53l0x_present)
            {
                strcpy(display_line[LINE_2], "NO SENSOR ");
                strcpy(display_line[LINE_3], "ADDR: 0x29");
                Format_Pin_State_Line(display_line[LINE_4]);
            }
            else
            {
                display_line[LINE_2][0] = 'D';
                display_line[LINE_2][1] = 'I';
                display_line[LINE_2][2] = 'S';
                display_line[LINE_2][3] = 'T';
                display_line[LINE_2][4] = ':';
                Format_4Digits_At(display_line[LINE_2], 5, vl53l0x_last_distance_mm);
                display_line[LINE_2][9] = 'm';
                display_line[LINE_2][10] = '\0';

                if (vl53l0x_range_status == VL53L0X_RANGE_VALID)
                {
                    strcpy(display_line[LINE_3], "STAT: OK  ");
                }
                else
                {
                    strcpy(display_line[LINE_3], "OUT RANGE ");
                }
                strcpy(display_line[LINE_4], "ID:EE 0x29");
                Format_Hex_Byte(&display_line[LINE_4][3], vl53l0x_model_id);
            }
            break;

        case TEST_MODE_FLOW_DIAG:
            Ensure_LCD_4Line();
            strcpy(display_line[LINE_1], "FLOW TRACK");
            if (!flow_sensor_present)
            {
                strcpy(display_line[LINE_2], "NO SENSOR ");
                strcpy(display_line[LINE_3], "ADDR: 0x30");
                Format_Pin_State_Line(display_line[LINE_4]);
            }
            else
            {
                // Format X displacement
                display_line[LINE_2][0] = 'X';
                display_line[LINE_2][1] = ':';
                display_line[LINE_2][2] = (flow_accum_x >= 0) ? '+' : '-';
                Format_4Digits_At(display_line[LINE_2], 3, (unsigned int)(flow_accum_x >= 0 ? flow_accum_x : -flow_accum_x));
                display_line[LINE_2][7] = ' ';
                display_line[LINE_2][8] = 'd';
                {
                    unsigned int abs_dx = (unsigned int)(flow_delta_x >= 0 ? flow_delta_x : -flow_delta_x);
                    while (abs_dx >= 10) { abs_dx -= 10; }
                    display_line[LINE_2][9] = (char)('0' + abs_dx);
                }
                display_line[LINE_2][10] = '\0';

                // Format Y displacement
                display_line[LINE_3][0] = 'Y';
                display_line[LINE_3][1] = 'Y';
                display_line[LINE_3][0] = 'Y';
                display_line[LINE_3][1] = ':';
                display_line[LINE_3][2] = (flow_accum_y >= 0) ? '+' : '-';
                Format_4Digits_At(display_line[LINE_3], 3, (unsigned int)(flow_accum_y >= 0 ? flow_accum_y : -flow_accum_y));
                display_line[LINE_3][7] = ' ';
                display_line[LINE_3][8] = 'd';
                {
                    unsigned int abs_dy = (unsigned int)(flow_delta_y >= 0 ? flow_delta_y : -flow_delta_y);
                    while (abs_dy >= 10) { abs_dy -= 10; }
                    display_line[LINE_3][9] = (char)('0' + abs_dy);
                }
                display_line[LINE_3][10] = '\0';

                Flow_Format_Health_Line(display_line[LINE_4]);
            }
            break;

        case TEST_MODE_IR_CAL:
            Ensure_LCD_4Line();
            switch (cal_step)
            {
                case CAL_STEP_AMBIENT:
                    strcpy(display_line[LINE_1], "IR AMBIENT");
                    strcpy(display_line[LINE_2], "SW1: BLACK");
                    break;
                case CAL_STEP_BLACK:
                    strcpy(display_line[LINE_1], "IR BLACK  ");
                    strcpy(display_line[LINE_2], "SW1: WHITE");
                    break;
                case CAL_STEP_WHITE:
                    strcpy(display_line[LINE_1], "IR WHITE  ");
                    strcpy(display_line[LINE_2], "SW1: DONE ");
                    break;
                case CAL_STEP_SUMMARY:
                    strcpy(display_line[LINE_1], "IR TRACK  ");
                    {
                        unsigned char pos = Evaluate_Line_Position();
                        if (pos == LINE_CENTER) strcpy(display_line[LINE_2], "POS: CENTER");
                        else if (pos == LINE_LEFT) strcpy(display_line[LINE_2], "POS: LEFT  ");
                        else if (pos == LINE_RIGHT) strcpy(display_line[LINE_2], "POS: RIGHT ");
                        else if (pos == LINE_GRAY_LEFT || pos == LINE_GRAY_RIGHT) strcpy(display_line[LINE_2], "POS: GRAY  ");
                        else strcpy(display_line[LINE_2], "POS: NONE  ");
                    }
                    break;
                case CAL_STEP_LIVE:
                default:
                    strcpy(display_line[LINE_1], "IR CALIB  ");
                    strcpy(display_line[LINE_2], "SW1: START");
                    break;
            }
            if (ir_cal_delay_ticks > 0U)
            {
                unsigned int t = ir_cal_delay_ticks;
                unsigned char tenths = 0;
                while (t >= 20U && tenths < 99U)
                {
                    t -= 20U;
                    tenths++;
                }
                strcpy(display_line[LINE_2], "WAIT  . s ");
                display_line[LINE_2][5] = (tenths >= 10U) ? ('0' + (char)(tenths >= 20U ? 2 : 1)) : '0';
                display_line[LINE_2][7] = '0' + (char)(tenths >= 20U ? tenths - 20U : (tenths >= 10U ? tenths - 10U : tenths));
            }
            display_line[LINE_3][0] = 'L';
            display_line[LINE_3][1] = ':';
            display_line[LINE_3][2] = ' ';
            Format_4Digits_At(display_line[LINE_3], 3, ADC_Left_Det);
            display_line[LINE_3][7] = ' ';
            display_line[LINE_3][8] = ' ';
            display_line[LINE_3][9] = ' ';
            display_line[LINE_3][10] = '\0';

            display_line[LINE_4][0] = 'R';
            display_line[LINE_4][1] = ':';
            display_line[LINE_4][2] = ' ';
            Format_4Digits_At(display_line[LINE_4], 3, ADC_Right_Det);
            display_line[LINE_4][7] = ' ';
            display_line[LINE_4][8] = ' ';
            display_line[LINE_4][9] = ' ';
            display_line[LINE_4][10] = '\0';
            break;

        case TEST_MODE_MOTOR_SUITE:
            Ensure_LCD_4Line();
            strcpy(display_line[LINE_1], "MTR SUITE ");
            strcpy(display_line[LINE_2], "SW1: START");
            strcpy(display_line[LINE_3], "SW2: STOP ");
            strcpy(display_line[LINE_4], "3-SPD TRIM");
            break;

        case TEST_MODE_TURN_CAL:
            Ensure_LCD_4Line();
            strcpy(display_line[LINE_1], "TURN CALIB");
            strcpy(display_line[LINE_2], "SW1: START");
            strcpy(display_line[LINE_3], "SW2: STOP ");
            strcpy(display_line[LINE_4], "90/180 DEG");
            break;

        case TEST_MODE_SLALOM:
            Ensure_LCD_4Line();
            strcpy(display_line[LINE_1], "SLALOM NAV");
            strcpy(display_line[LINE_2], "SW1: START");
            strcpy(display_line[LINE_3], "SW2: STOP ");
            strcpy(display_line[LINE_4], "AUTO FUSIO");
            break;

        case TEST_MODE_SYS_STATUS:
            Ensure_LCD_4Line();
            strcpy(display_line[LINE_1], "SYS STATUS");
            {
                unsigned int v = Get_Battery_Voltage_Atomic();
                unsigned char ones_v = 0;
                unsigned char tenths_v = 0;
                while (v >= 100U && ones_v < 9U)
                {
                    v -= 100U;
                    ones_v++;
                }
                while (v >= 10U && tenths_v < 9U)
                {
                    v -= 10U;
                    tenths_v++;
                }
                if (v > 9U) v = 9U;
                display_line[LINE_2][0] = 'V';
                display_line[LINE_2][1] = 'B';
                display_line[LINE_2][2] = 'A';
                display_line[LINE_2][3] = 'T';
                display_line[LINE_2][4] = ':';
                display_line[LINE_2][5] = '0' + (char)ones_v;
                display_line[LINE_2][6] = '.';
                display_line[LINE_2][7] = '0' + (char)tenths_v;
                display_line[LINE_2][8] = '0' + (char)v;
                display_line[LINE_2][9] = 'V';
                display_line[LINE_2][10] = '\0';
            }
            if (P3IN & IOT_LINK_CPU)
            {
                strcpy(display_line[LINE_3], iot_ip_line2);
            }
            else
            {
                strcpy(display_line[LINE_3], "WIFI: DISC");
            }
            strcpy(display_line[LINE_4], "I:N T:N FN");
            display_line[LINE_4][2] = bno055_present      ? 'Y' : 'N';
            display_line[LINE_4][6] = vl53l0x_present     ? 'Y' : 'N';
            display_line[LINE_4][9] = flow_sensor_present ? 'Y' : 'N';
            break;

        case TEST_MODE_ROOMBA_MAP:
        default:
            Ensure_LCD_4Line();
            strcpy(display_line[LINE_1], "ROOMBA MAP");
            strcpy(display_line[LINE_2], "SW1: 15s  ");
            strcpy(display_line[LINE_3], "SW2: STOP ");
            strcpy(display_line[LINE_4], "WIFI 10HZ ");
            break;
    }
    display_changed = TRUE;
}
