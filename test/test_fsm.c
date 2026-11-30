//==============================================================================
// File Name: test_fsm.c
// Description: Unit tests for Finite State Machines:
//              - 10-Mode Thumbwheel decoding (Project 9, ToF, IMU, Flow, IR Cal,
//                Motor Suite, Turn Cal, Slalom, Sys Status, Roomba Map)
//              - Non-locking sensor mode transitions (verifies pressing SW1/SW2
//                never locks the screen and turning the thumbwheel switches
//                sensor tests immediately without a power cycle)
//              - Switch Interrupt & Timer B0 Hardware Debounce FSM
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
// Test 1: 4-Mode Demo-Day Thumbwheel Potentiometer ADC Decoding
//------------------------------------------------------------------------------
void test_thumbwheel_mode_decoding(void)
{
    TEST_CASE("4-Mode Demo-Day Thumbwheel Potentiometer ADC Decoding");

    Init_Menus();
    ASSERT_FALSE(Menus_Is_Locked());

    // Band 0: Project 10 Demo / Wi-Fi / RC (0..255)
    ADC_Thumb = 0;
    ASSERT_EQ(Get_Selected_Test_Mode(), TEST_MODE_PROJECT_9);
    ADC_Thumb = 255;
    ASSERT_EQ(Get_Selected_Test_Mode(), TEST_MODE_PROJECT_9);

    // Band 1: Read-Only Live Sensors (256..511)
    ADC_Thumb = 256;
    ASSERT_EQ(Get_Selected_Test_Mode(), TEST_MODE_SENSORS);
    ADC_Thumb = 511;
    ASSERT_EQ(Get_Selected_Test_Mode(), TEST_MODE_SENSORS);

    // Band 2: IR Line Calibration (512..767)
    ADC_Thumb = 512;
    ASSERT_EQ(Get_Selected_Test_Mode(), TEST_MODE_IR_CAL);
    ADC_Thumb = 767;
    ASSERT_EQ(Get_Selected_Test_Mode(), TEST_MODE_IR_CAL);

    // Band 3: 3-Speed Motor Suite (768..1023)
    ADC_Thumb = 768;
    ASSERT_EQ(Get_Selected_Test_Mode(), TEST_MODE_MOTOR_SUITE);
    ADC_Thumb = 1023;
    ASSERT_EQ(Get_Selected_Test_Mode(), TEST_MODE_MOTOR_SUITE);

    TEST_PASS();
}

//------------------------------------------------------------------------------
// Test 2: Non-Locking Sensor Mode Switching Across All 4 Bands + Fixed IR Labels
//------------------------------------------------------------------------------
void test_non_locking_sensor_mode_switching(void)
{
    TEST_CASE("Non-Locking Sensor Mode Switching & Fixed IR Cal Labels");

    Mock_I2C_Reset();
    Init_Menus();
    Init_Calibration();
    Init_BNO055();
    Init_VL53L0X();
    Init_Flow_Sensor();

    // 1. Select Combined Sensors (Band 1)
    ADC_Thumb = 300;
    switch_state_machine();
    Test_Modes_Process_Display();

    ASSERT_FALSE(test_mode_running);
    ASSERT_TRUE(strstr(display_line[LINE_1], "HDG:") != NULL || strstr(display_line[LINE_1], "IMU:") != NULL);
    ASSERT_TRUE(strstr(display_line[LINE_2], "TOF:") != NULL);
    ASSERT_TRUE(strstr(display_line[LINE_3], "X:") != NULL);
    ASSERT_TRUE(strstr(display_line[LINE_4], "Y:") != NULL);

    // 2. Rotate thumbwheel to IR Cal (Band 2) and verify fixed capture labels
    ADC_Thumb = 600;
    switch_state_machine();
    Test_Modes_Process_Display();
    ASSERT_EQ(current_test_mode, TEST_MODE_IR_CAL);
    ASSERT_EQ(strcmp(display_line[LINE_1], "IR CALIB  "), 0);
    ASSERT_EQ(strcmp(display_line[LINE_2], "SW1: START"), 0);

    Advance_Calibration_Step();
    Test_Modes_Process_Display();
    ASSERT_EQ(strcmp(display_line[LINE_1], "IR AMBIENT"), 0);
    ASSERT_EQ(strcmp(display_line[LINE_2], "SW1: CAP  "), 0);

    Advance_Calibration_Step();
    Test_Modes_Process_Display();
    ASSERT_EQ(strcmp(display_line[LINE_1], "IR WHITE  "), 0);
    ASSERT_EQ(strcmp(display_line[LINE_2], "SW1: CAP  "), 0);

    Advance_Calibration_Step();
    Test_Modes_Process_Display();
    ASSERT_EQ(strcmp(display_line[LINE_1], "IR BLACK  "), 0);
    ASSERT_EQ(strcmp(display_line[LINE_2], "SW1: CAP  "), 0);

    Advance_Calibration_Step();
    Test_Modes_Process_Display();
    ASSERT_EQ(strcmp(display_line[LINE_1], "IR READY! "), 0);

    // 3. Rotate thumbwheel to Motor Suite (Band 3) WITHOUT power cycling
    ADC_Thumb = 900;
    switch_state_machine();
    Test_Modes_Process_Display();
    ASSERT_EQ(current_test_mode, TEST_MODE_MOTOR_SUITE);
    ASSERT_EQ(strcmp(display_line[LINE_1], "MTR SUITE "), 0);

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

void test_fsm_dial_exits_suite_done_unlocks_thumbwheel(void)
{
    TEST_CASE("Dial Rotation Dismisses *_DONE Passive Hold Without Delay (#8)");

    Mock_Reset_All_Registers();
    Init_Motors_PWM();
    Init_Vehicle_Calibration();
    fsm_reset_modes();
    Stop_Calibration();
    time_ticks_5ms = 100;

    // Enter Motor Suite mode (band 3 = ADC 900) and place it in CAL_STATE_SUITE_DONE
    ADC_Thumb = 900;
    Run_Selected_Test_Mode();
    ASSERT_EQ(current_test_mode, TEST_MODE_MOTOR_SUITE);
    cal_state = CAL_STATE_SUITE_DONE;
    ASSERT_TRUE(Is_Calibration_Finished_Hold());

    // User rotates thumbwheel to Band 1 (Combined Sensors, ADC 300)
    // Must immediately dismiss SUITE_DONE hold and switch modes!
    ADC_Thumb = 300;
    ADC_Bat = 800; bat_voltage_hundredths = 780;
    Run_Selected_Test_Mode();
    ASSERT_FALSE(Is_Calibration_Active());
    ASSERT_EQ(cal_state, CAL_STATE_IDLE);
    ASSERT_EQ(current_test_mode, TEST_MODE_SENSORS);

    TEST_PASS();
}

void test_fsm_dial_cancels_pre_start_delay(void)
{
    TEST_CASE("Dial Rotation Safely Cancels CAL_STATE_PRE_START_DELAY Countdown");

    Mock_Reset_All_Registers();
    Init_Motors_PWM();
    Init_Vehicle_Calibration();
    fsm_reset_modes();
    time_ticks_5ms = 200;

    ADC_Thumb = 900;
    Run_Selected_Test_Mode();
    sw1_pressed_flag = TRUE;
    Switches_Process(); // Triggers 1.5s PRE_START_DELAY for Motor Suite
    ASSERT_EQ(cal_state, CAL_STATE_PRE_START_DELAY);

    // Rotate thumbwheel off to Band 1 (Combined Sensors) before motors engage
    ADC_Thumb = 300;
    Run_Selected_Test_Mode();
    ASSERT_EQ(cal_state, CAL_STATE_IDLE);
    ASSERT_EQ(current_test_mode, TEST_MODE_SENSORS);

    TEST_PASS();
}

void test_fsm_backlight_triggers_on_dial_sw_and_bigmid(void)
{
    TEST_CASE("LCD Backlight Auto-Trigger on Dial, SW1/SW2 & BigMid Swap (#9)");

    Mock_Reset_All_Registers();
    Display_Trigger_Backlight();
    fsm_reset_modes();

    // Expire backlight manually
    backlight_timer_ticks = 0; TB3CCR1 = LCD_BACKLITE_OFF;
    // Dial rotation wakes backlight for 5.0s
    ADC_Thumb = 900;
    Run_Selected_Test_Mode();
    ASSERT_EQ(TB3CCR1, LCD_BACKLITE_DIM);
    ASSERT_EQ(backlight_timer_ticks, LCD_BACKLITE_TIMEOUT_TICKS);

    // Expire again; SW1 wakes backlight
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

void test_fsm_sw1_ir_cal_1500ms_and_sw2_reset(void)
{
    TEST_CASE("Band 2 IR Cal SW1 1.5s Delay Countdown & SW2 Reset (#3)");

    Mock_Reset_All_Registers();
    Init_Calibration();
    fsm_reset_modes();
    time_ticks_5ms = 300;

    ADC_Thumb = 600; // Band 2 (TEST_MODE_IR_CAL)
    Run_Selected_Test_Mode();
    Advance_Calibration_Step(); // Enter CAL_STEP_AMBIENT preview

    sw1_pressed_flag = TRUE;
    Switches_Process();
    ASSERT_EQ(ir_cal_delay_ticks, 300U);
    ASSERT_EQ(cal_step, CAL_STEP_AMBIENT);

    // SW2 cancels pending countdown and resets to LIVE
    sw2_pressed_flag = TRUE;
    Switches_Process();
    ASSERT_EQ(ir_cal_delay_ticks, 0U);
    ASSERT_EQ(cal_step, CAL_STEP_LIVE);

    TEST_PASS();
}

void test_fsm_sw1_and_sw2_calibration_modes_toggle(void)
{
    TEST_CASE("Band 1 ToF Stop Cal & Band 3 Motor Suite SW1 Trigger + SW2 Abort");

    Mock_Reset_All_Registers();
    Init_Motors_PWM();
    Init_Vehicle_Calibration();
    fsm_reset_modes();
    Stop_Calibration();

    // Band 1 Sensors SW1 starts 1.5s delayed ToF stop calibration; SW2 cancels cleanly
    ADC_Thumb = 300;
    Run_Selected_Test_Mode();
    sw1_pressed_flag = TRUE;
    Switches_Process();
    ASSERT_TRUE(Is_Calibration_Active());
    ASSERT_EQ(cal_state, CAL_STATE_PRE_START_DELAY);

    sw2_pressed_flag = TRUE;
    Switches_Process();
    ASSERT_FALSE(Is_Calibration_Active());

    // Band 3 Motor Suite enters 1.5s pre-start on SW1 and aborts cleanly on SW2
    ADC_Thumb = 900;
    Run_Selected_Test_Mode();
    sw1_pressed_flag = TRUE;
    Switches_Process();
    ASSERT_TRUE(Is_Calibration_Active());
    ASSERT_EQ(cal_state, CAL_STATE_PRE_START_DELAY);

    sw2_pressed_flag = TRUE;
    Switches_Process();
    ASSERT_FALSE(Is_Calibration_Active());
    ASSERT_EQ(LEFT_FORWARD_SPEED, WHEEL_OFF);
    ASSERT_EQ(RIGHT_FORWARD_SPEED, WHEEL_OFF);

    TEST_PASS();
}

void test_fsm_sensors_mode_displays_all_3_sensors(void)
{
    TEST_CASE("Band 1 Combined Sensors Renders BNO055 + VL53L0X + Flow X/Y");

    Mock_Reset_All_Registers();
    Mock_I2C_Reset();
    Init_BNO055();
    Init_VL53L0X();
    Init_Flow_Sensor();
    fsm_reset_modes();
    Stop_Calibration();
    bat_voltage_hundredths = 750;
    time_ticks_5ms = 200;
    ADC_Thumb = 300; // Band 1 (TEST_MODE_SENSORS)
    Run_Selected_Test_Mode();

    Mock_I2C_Set_BNO055_Present(TRUE, 123, 0);
    Mock_I2C_Set_VL53L0X_Present(TRUE, 456);
    Mock_I2C_Set_VL53L0X_Ready(TRUE);
    Mock_I2C_Set_Flow_Bridge(TRUE, 12, -34);
    Mock_I2C_Set_Flow_Health(95, FLOW_HEALTH_FLAG_SPI_OK | FLOW_HEALTH_FLAG_SQUAL, 300);

    // Step >= 200 ticks across power-ready (200 calls) and 100ms sensor poll cadence
    for (int i = 0; i < 210; i++)
    {
        time_ticks_5ms += 1;
        Run_Selected_Test_Mode();
    }
    Test_Modes_Process_Display();

    ASSERT_TRUE(strstr(display_line[LINE_1], "123") != NULL);
    ASSERT_TRUE(strstr(display_line[LINE_2], "456") != NULL);
    ASSERT_TRUE(strstr(display_line[LINE_3], "X:") != NULL);
    ASSERT_TRUE(strstr(display_line[LINE_4], "Y:") != NULL);

    TEST_PASS();
}

void run_fsm_tests(void)
{
    TEST_SUITE_START("4-Mode Dispatcher, Non-Locking Transitions & Switch Debounce");
    test_thumbwheel_mode_decoding();
    test_non_locking_sensor_mode_switching();
    test_switch_hardware_debounce_fsm();
    test_fsm_dial_exits_suite_done_unlocks_thumbwheel();
    test_fsm_dial_cancels_pre_start_delay();
    test_fsm_backlight_triggers_on_dial_sw_and_bigmid();
    test_fsm_sw1_ir_cal_1500ms_and_sw2_reset();
    test_fsm_sw1_and_sw2_calibration_modes_toggle();
    test_fsm_sensors_mode_displays_all_3_sensors();
}
