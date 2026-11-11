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
extern unsigned char mock_lcd_is_big_mid;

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

void run_fsm_tests(void)
{
    TEST_SUITE_START("10-Mode Dispatcher, Non-Locking Transitions & Switch Debounce");
    test_thumbwheel_mode_decoding();
    test_non_locking_sensor_mode_switching();
    test_switch_hardware_debounce_fsm();
}
