//==============================================================================
// File Name: test_modes.c
// Description: Lean Band-0-only Project 10 runtime executive & background I2C
//              sensor auto-probing. All calibrations (^1234C/T/K) are driven
//              remotely over Wi-Fi from Android_Controller.
//
// Author: Anthony Bianchi
// Date: November 2026
// Built with: Code Composer Studio v12+
//==============================================================================

#include "msp430.h"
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
// Display & Sensor Power Timing Constants
//------------------------------------------------------------------------------
#define POWER_READY_STABLE_TICKS    (200U)  // 1.0s at >= 5.00V before I2C

//------------------------------------------------------------------------------
// Global Mode State Variables
//------------------------------------------------------------------------------
unsigned char current_test_mode = TEST_MODE_PROJECT_9;
unsigned char test_mode_running = FALSE;

extern volatile unsigned char display_changed;
extern volatile unsigned int time_ticks_5ms;

//------------------------------------------------------------------------------
// Function: Get_Selected_Test_Mode
// Description: Always returns Band 0 (Project 10 Wi-Fi/Autonomous mode).
//------------------------------------------------------------------------------
unsigned char Get_Selected_Test_Mode(void)
{
    return TEST_MODE_PROJECT_9;
}

//------------------------------------------------------------------------------
// Function: Start_Selected_Test_Mode
// Description: Triggers the primary Band 0 SW1 action.
//------------------------------------------------------------------------------
void Start_Selected_Test_Mode(void)
{
    current_test_mode = TEST_MODE_PROJECT_9;
    test_mode_running = FALSE;
    Project_9_Handle_SW1();
}

//------------------------------------------------------------------------------
// Function: sensors_power_ready
// Description: Ensures 5V rail has stabilized above 5.00V for 1.0s before I2C.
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
        if (!bno055_present || !vl53l0x_present || !flow_sensor_present)
        {
            unsigned char sda_hi = 0;
            unsigned char scl_hi = 0;
            I2C_Get_Pin_States(&sda_hi, &scl_hi);
            if (!(sda_hi && scl_hi))
            {
                I2C_Bus_Recover();
                I2C_Get_Pin_States(&sda_hi, &scl_hi);
                if (!(sda_hi && scl_hi))
                {
                    return;
                }
            }
            if (!bno055_present)      Init_BNO055();
            if (!vl53l0x_present)     Init_VL53L0X();
            if (!flow_sensor_present) Init_Flow_Sensor();
        }
    }
}

//------------------------------------------------------------------------------
// Function: Run_Selected_Test_Mode
// Description: Foreground dispatcher keeping Wi-Fi/Project 10, IR calibration,
//              Wi-Fi-triggered motor/ToF calibrations, and I2C probing live.
//------------------------------------------------------------------------------
void Run_Selected_Test_Mode(void)
{
    current_test_mode = TEST_MODE_PROJECT_9;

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
}

//------------------------------------------------------------------------------
// Function: Stop_Active_Test_Mode
// Description: Halts motors and restores safe 4-line display state.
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
// Function: Test_Modes_Process_Display
// Description: Always renders the Band 0 Project 10 DOGS104 LCD screen.
//------------------------------------------------------------------------------
void Test_Modes_Process_Display(void)
{
    Project9_Process_Display();
    display_changed = TRUE;
}
