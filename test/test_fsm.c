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
// Test 1: 10-Mode Thumbwheel Potentiometer ADC Decoding
//------------------------------------------------------------------------------
void test_thumbwheel_mode_decoding(void)
{
    TEST_CASE("10-Mode Thumbwheel Potentiometer ADC Decoding");

    Init_Menus();
    ASSERT_FALSE(Menus_Is_Locked());

    // Mode 0: Project 9 IoT (0..102)
    ADC_Thumb = 0;
    ASSERT_EQ(Get_Selected_Test_Mode(), TEST_MODE_PROJECT_9);
    ADC_Thumb = 102;
    ASSERT_EQ(Get_Selected_Test_Mode(), TEST_MODE_PROJECT_9);

    // Mode 1: VL53L0X ToF Diag (103..204)
    ADC_Thumb = 150;
    ASSERT_EQ(Get_Selected_Test_Mode(), TEST_MODE_TOF_DIAG);

    // Mode 2: BNO055 IMU Diag (205..306)
    ADC_Thumb = 250;
    ASSERT_EQ(Get_Selected_Test_Mode(), TEST_MODE_IMU_DIAG);

    // Mode 3: Optical Flow Diag (307..408)
    ADC_Thumb = 350;
    ASSERT_EQ(Get_Selected_Test_Mode(), TEST_MODE_FLOW_DIAG);

    // Mode 4: IR Line Calibration (409..510)
    ADC_Thumb = 450;
    ASSERT_EQ(Get_Selected_Test_Mode(), TEST_MODE_IR_CAL);

    // Mode 5: 3-Speed Motor Suite (511..612)
    ADC_Thumb = 550;
    ASSERT_EQ(Get_Selected_Test_Mode(), TEST_MODE_MOTOR_SUITE);

    // Mode 6: Adaptive Turn Cal (613..714)
    ADC_Thumb = 650;
    ASSERT_EQ(Get_Selected_Test_Mode(), TEST_MODE_TURN_CAL);

    // Mode 7: Slalom Navigator (715..816)
    ADC_Thumb = 750;
    ASSERT_EQ(Get_Selected_Test_Mode(), TEST_MODE_SLALOM);

    // Mode 8: System Status & Battery (817..918)
    ADC_Thumb = 850;
    ASSERT_EQ(Get_Selected_Test_Mode(), TEST_MODE_SYS_STATUS);

    // Mode 9: 15s Roomba Wi-Fi Vector Map (919..1023)
    ADC_Thumb = 950;
    ASSERT_EQ(Get_Selected_Test_Mode(), TEST_MODE_ROOMBA_MAP);

    TEST_PASS();
}

//------------------------------------------------------------------------------
// Test 2: Non-Locking Sensor Mode Switching After Pressing SW1 / SW2
//------------------------------------------------------------------------------
void test_non_locking_sensor_mode_switching(void)
{
    TEST_CASE("Non-Locking Sensor Mode Switching (No Power Cycle Needed After SW1/SW2)");

    Mock_I2C_Reset();
    Init_Menus();
    Init_BNO055();
    Init_VL53L0X();
    Init_Flow_Sensor();

    // 1. Select IMU Diag (Mode 2) and press SW1
    ADC_Thumb = 250;
    sw1_pressed_flag = TRUE;
    switch_control();
    switch_state_machine();
    Test_Modes_Process_Display();

    ASSERT_FALSE(test_mode_running);
    ASSERT_TRUE(strstr(display_line[LINE_1], "IMU28") != NULL);

    // 2. Rotate thumbwheel to ToF Diag (Mode 1) WITHOUT power cycling!
    ADC_Thumb = 150;
    switch_state_machine();
    Test_Modes_Process_Display();
    ASSERT_EQ(strcmp(display_line[LINE_1], "TOF RANGE "), 0);

    // 3. Rotate thumbwheel to Flow Diag (Mode 3)
    ADC_Thumb = 350;
    switch_state_machine();
    Test_Modes_Process_Display();
    ASSERT_EQ(strcmp(display_line[LINE_1], "FLOW TRACK"), 0);

    // 4. Rotate thumbwheel to System Status (Mode 8)
    ADC_Thumb = 850;
    switch_state_machine();
    Test_Modes_Process_Display();
    ASSERT_EQ(strcmp(display_line[LINE_1], "SYS STATUS"), 0);
    ASSERT_TRUE(strstr(display_line[LINE_2], "VBAT:") != NULL);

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

    // Enter Motor Suite mode (band 5 = ADC 550) and place it in CAL_STATE_SUITE_DONE
    ADC_Thumb = 550;
    Run_Selected_Test_Mode();
    ASSERT_EQ(current_test_mode, TEST_MODE_MOTOR_SUITE);
    cal_state = CAL_STATE_SUITE_DONE;
    ASSERT_TRUE(Is_Calibration_Finished_Hold());

    // User rotates thumbwheel to Mode 8 (Sys Status, ADC 850)
    // Must immediately dismiss SUITE_DONE hold and switch modes!
    ADC_Thumb = 850;
    ADC_Bat = 800; bat_voltage_hundredths = 780;
    Run_Selected_Test_Mode();
    ASSERT_FALSE(Is_Calibration_Active());
    ASSERT_EQ(cal_state, CAL_STATE_IDLE);
    ASSERT_EQ(current_test_mode, TEST_MODE_SYS_STATUS);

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

    ADC_Thumb = 550;
    Run_Selected_Test_Mode();
    sw1_pressed_flag = TRUE;
    Switches_Process(); // Triggers 1.5s PRE_START_DELAY for Motor Suite
    ASSERT_EQ(cal_state, CAL_STATE_PRE_START_DELAY);

    // Rotate thumbwheel off to Mode 1 (ToF) before motors engage
    ADC_Thumb = 150;
    Run_Selected_Test_Mode();
    ASSERT_EQ(cal_state, CAL_STATE_IDLE);
    ASSERT_EQ(current_test_mode, TEST_MODE_TOF_DIAG);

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
    ADC_Thumb = 850;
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
    TEST_CASE("Mode 4 IR Cal SW1 1.5s Delay Countdown & SW2 Reset (#3)");

    Mock_Reset_All_Registers();
    Init_Calibration();
    fsm_reset_modes();
    time_ticks_5ms = 300;

    ADC_Thumb = 450; // Mode 4 (TEST_MODE_IR_CAL)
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
    TEST_CASE("SW1 Toggle & SW2 Emergency Stop Across Modes 3/5/6/7/9");

    unsigned int bands[5] = { 350, 550, 650, 750, 980 };
    for (int i = 0; i < 5; i++)
    {
        Mock_Reset_All_Registers();
        Init_Motors_PWM();
        Init_Vehicle_Calibration();
        fsm_reset_modes();
        Stop_Calibration();
        ADC_Thumb = bands[i];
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
    }

    TEST_PASS();
}

void test_fsm_sys_status_vbat_division_free_format(void)
{
    TEST_CASE("Mode 8 Sys Status Division-Free VBAT Display Across 0.00V..8.42V");

    Mock_Reset_All_Registers();
    fsm_reset_modes();
    Stop_Calibration();
    ADC_Thumb = 850; // Mode 8
    Run_Selected_Test_Mode();

    bat_voltage_hundredths = 0;
    Test_Modes_Process_Display();
    ASSERT_EQ(strcmp(display_line[LINE_2], "VBAT:0.00V"), 0);

    bat_voltage_hundredths = 500;
    Test_Modes_Process_Display();
    ASSERT_EQ(strcmp(display_line[LINE_2], "VBAT:5.00V"), 0);

    bat_voltage_hundredths = 842;
    Test_Modes_Process_Display();
    ASSERT_EQ(strcmp(display_line[LINE_2], "VBAT:8.42V"), 0);

    TEST_PASS();
}

void test_fsm_flow_diag_displays_composite_health(void)
{
    TEST_CASE("Mode 3 Flow Diag LCD Renders 8-Byte Composite Health Status");

    Mock_Reset_All_Registers();
    Mock_I2C_Reset();
    Init_Flow_Sensor();
    fsm_reset_modes();
    Stop_Calibration();
    ADC_Thumb = 350; // Mode 3
    Run_Selected_Test_Mode();

    Mock_I2C_Set_Flow_Bridge(TRUE, 0, 12);
    Mock_I2C_Set_Flow_Health(95, FLOW_HEALTH_FLAG_SPI_OK | FLOW_HEALTH_FLAG_SQUAL, 300);
    DAC_data = 1800; left_bridge_dir = MOTOR_DIR_FWD; right_bridge_dir = MOTOR_DIR_FWD;
    Flow_Update_Odometry();
    Test_Modes_Process_Display();
    ASSERT_EQ(strncmp(display_line[LINE_4], "OK  SQ:095", 10), 0);

    Mock_I2C_Set_Flow_Health(8, FLOW_HEALTH_FLAG_SPI_OK, 300);
    Flow_Update_Odometry();
    Test_Modes_Process_Display();
    ASSERT_EQ(strncmp(display_line[LINE_4], "LOW SQ:008", 10), 0);

    TEST_PASS();
}

void run_fsm_tests(void)
{
    TEST_SUITE_START("10-Mode Dispatcher, Non-Locking Transitions & Switch Debounce");
    test_thumbwheel_mode_decoding();
    test_non_locking_sensor_mode_switching();
    test_switch_hardware_debounce_fsm();
    test_fsm_dial_exits_suite_done_unlocks_thumbwheel();
    test_fsm_dial_cancels_pre_start_delay();
    test_fsm_backlight_triggers_on_dial_sw_and_bigmid();
    test_fsm_sw1_ir_cal_1500ms_and_sw2_reset();
    test_fsm_sw1_and_sw2_calibration_modes_toggle();
    test_fsm_sys_status_vbat_division_free_format();
    test_fsm_flow_diag_displays_composite_health();
}
