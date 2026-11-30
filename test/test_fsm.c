//==============================================================================
// File Name: test_fsm.c
// Description: Unit tests for Finite State Machines:
//              - Band-0-only mode locking (Get_Selected_Test_Mode always Band 0)
//              - Switch Interrupt & Timer B0 Hardware Debounce FSM
//              - LCD Backlight wakeups on SW1/SW2 & BigMid/4Line transitions
//==============================================================================

#include "test/test_framework.h"
#include "test/mocks/mock_i2c.h"
#include "Include/macros.h"
#include "Include/ports.h"
#include "Include/sensor.h"
#include "Include/bno055.h"
#include "Include/vl53l0x.h"
#include "Include/optical_flow.h"
#include "Include/test_modes.h"
#include "Include/menus.h"
#include "Include/serial.h"
#include "Include/calibration.h"
#include "Include/functions.h"
#include <string.h>

extern volatile unsigned int time_ticks_5ms;
extern char display_line[4][11];
extern volatile unsigned char sw1_pressed_flag;
extern volatile unsigned char sw2_pressed_flag;
extern volatile unsigned char sw1_debounce_active;
extern volatile unsigned char sw2_debounce_active;
extern volatile unsigned int sw1_debounce_count;
extern volatile unsigned int sw2_debounce_count;
extern volatile unsigned int backlight_timer_ticks;
extern unsigned char mock_lcd_is_big_mid;
extern volatile Cal_State_t cal_state;
extern volatile unsigned int DAC_data;
extern unsigned char left_bridge_dir;
extern unsigned char right_bridge_dir;

static void fsm_reset_modes(void)
{
    current_test_mode = TEST_MODE_PROJECT_9;
    test_mode_running = FALSE;
}

//------------------------------------------------------------------------------
// Test 1: Band-0-Only Thumbwheel Locking Across Full ADC Range
//------------------------------------------------------------------------------
void test_thumbwheel_mode_decoding(void)
{
    TEST_CASE("Band-0-Only Mode Locking Across Full Thumbwheel ADC Range");

    Init_Menus();
    ASSERT_FALSE(Menus_Is_Locked());

    ADC_Thumb = 0;
    ASSERT_EQ(Get_Selected_Test_Mode(), TEST_MODE_PROJECT_9);
    ADC_Thumb = 300;
    ASSERT_EQ(Get_Selected_Test_Mode(), TEST_MODE_PROJECT_9);
    ADC_Thumb = 600;
    ASSERT_EQ(Get_Selected_Test_Mode(), TEST_MODE_PROJECT_9);
    ADC_Thumb = 1023;
    ASSERT_EQ(Get_Selected_Test_Mode(), TEST_MODE_PROJECT_9);

    TEST_PASS();
}

//------------------------------------------------------------------------------
// Test 2: Band 0 Display Rendering & Background Sensor Init Regardless of ADC
//------------------------------------------------------------------------------
void test_non_locking_sensor_mode_switching(void)
{
    TEST_CASE("Band 0 Display Stays Active Across Thumbwheel Positions");

    Mock_I2C_Reset();
    Init_Menus();
    Init_Calibration();
    Init_Serial();
    bat_voltage_hundredths = 750;
    time_ticks_5ms = 200;

    ADC_Thumb = 900;
    switch_state_machine();
    Test_Modes_Process_Display();
    ASSERT_EQ(current_test_mode, TEST_MODE_PROJECT_9);
    ASSERT_EQ(strcmp(display_line[LINE_2], "IP Address"), 0);

    TEST_PASS();
}

//------------------------------------------------------------------------------
// Test 3: Switch Hardware Debounce FSM
//------------------------------------------------------------------------------
void test_switch_hardware_debounce_fsm(void)
{
    TEST_CASE("Switch Interrupt & Timer B0 Hardware Debounce FSM");

    Init_Conditions();
    Init_Menus();
    ADC_Thumb = 0;
    ASSERT_FALSE(sw1_debounce_active);
    ASSERT_FALSE(sw1_pressed_flag);

    // 1. Simulate Port 4 falling edge interrupt (SW1 press)
    P4IV = P4IV__P4IFG1;
    switchP4_interrupt();

    ASSERT_TRUE(sw1_debounce_active);
    ASSERT_TRUE(sw1_pressed_flag);
    ASSERT_EQ(sw1_debounce_count, 0);
    ASSERT_TRUE((P4IE & SW1) == 0); // Port interrupt disabled during debounce!
    ASSERT_TRUE((TB0CCTL1 & CCIE) != 0);

    // 2. Simulate DEBOUNCE_THRESHOLD - 1 Timer B0 CCR1 ticks -> still debouncing
    for (int i = 0; i < DEBOUNCE_THRESHOLD - 1; i++)
    {
        TB0IV = 0x02;
        Timer0_B1_ISR();
        ASSERT_TRUE(sw1_debounce_active);
    }

    // 3. Final tick -> debounce completes and re-enables SW1 interrupt!
    TB0IV = 0x02;
    Timer0_B1_ISR();
    ASSERT_FALSE(sw1_debounce_active);
    ASSERT_TRUE((P4IE & SW1) != 0);

    TEST_PASS();
}

//------------------------------------------------------------------------------
// Test 4: LCD Backlight Triggers on SW1/SW2 & BigMid/4Line Transitions
//------------------------------------------------------------------------------
void test_fsm_backlight_triggers_on_dial_sw_and_bigmid(void)
{
    TEST_CASE("LCD Backlight Auto-Trigger on SW1/SW2 & BigMid Swap");

    Mock_Reset_All_Registers();
    Display_Trigger_Backlight();
    fsm_reset_modes();

    // Expire backlight; SW1 wakes backlight
    backlight_timer_ticks = 0; TB3CCR1 = LCD_BACKLITE_OFF;
    sw1_pressed_flag = TRUE;
    Switches_Process();
    ASSERT_EQ(TB3CCR1, LCD_BACKLITE_DIM);
    ASSERT_EQ(backlight_timer_ticks, LCD_BACKLITE_TIMEOUT_TICKS);

    // Expire again; Ensure_LCD_Big_Mid and Ensure_LCD_4Line wake backlight
    backlight_timer_ticks = 0; TB3CCR1 = LCD_BACKLITE_OFF;
    Ensure_LCD_Big_Mid();
    ASSERT_EQ(TB3CCR1, LCD_BACKLITE_DIM);
    backlight_timer_ticks = 0; TB3CCR1 = LCD_BACKLITE_OFF;
    Ensure_LCD_4Line();
    ASSERT_EQ(TB3CCR1, LCD_BACKLITE_DIM);

    TEST_PASS();
}

//------------------------------------------------------------------------------
// Test 5: Background I2C Auto-Probing Stays Active in Band 0
//------------------------------------------------------------------------------
void test_fsm_sensors_auto_probe_in_band0(void)
{
    TEST_CASE("Band 0 Auto-Probes BNO055 + VL53L0X + Flow After 5V Ready");

    Mock_Reset_All_Registers();
    Mock_I2C_Reset();
    bno055_present = FALSE;
    vl53l0x_present = FALSE;
    flow_sensor_present = FALSE;
    fsm_reset_modes();
    Stop_Calibration();
    bat_voltage_hundredths = 750;
    time_ticks_5ms = 200;

    Mock_I2C_Set_BNO055_Present(TRUE, 123, 0);
    Mock_I2C_Set_VL53L0X_Present(TRUE, 456);
    Mock_I2C_Set_VL53L0X_Ready(TRUE);
    Mock_I2C_Set_Flow_Bridge(TRUE, 12, -34);

    for (int i = 0; i < 210; i++)
    {
        time_ticks_5ms += 1;
        Run_Selected_Test_Mode();
    }

    ASSERT_TRUE(bno055_present);
    ASSERT_TRUE(vl53l0x_present);
    ASSERT_TRUE(flow_sensor_present);

    TEST_PASS();
}

void run_fsm_tests(void)
{
    TEST_SUITE_START("Band-0 Dispatcher, Switch Debounce & Backlight FSM");
    test_thumbwheel_mode_decoding();
    test_non_locking_sensor_mode_switching();
    test_switch_hardware_debounce_fsm();
    test_fsm_backlight_triggers_on_dial_sw_and_bigmid();
    test_fsm_sensors_auto_probe_in_band0();
}
