//==============================================================================
// File Name: test_fsm.c
// Description: Unit tests for Finite State Machines (Thumbwheel dispatcher,
//              Inscribed Polygon geometry, Turntable, Figure-8, Mode 2 3-Pass
//              Discrete Trim Calibration, and Debounce FSM).
//==============================================================================

#include "test/test_framework.h"
#include "test/mocks/mock_i2c.h"
#include "Include/macros.h"
#include "Include/ports.h"
#include "Include/sensor.h"
#include "Include/bno055.h"
#include "Include/test_modes.h"
#include "Include/functions.h"

extern volatile unsigned int time_ticks_5ms;
extern char display_line[4][11];
extern volatile unsigned char sw1_pressed_flag;
extern volatile unsigned char sw2_pressed_flag;
extern volatile unsigned char sw1_debounce_active;
extern volatile unsigned char sw2_debounce_active;
extern volatile unsigned int sw1_debounce_count;
extern volatile unsigned int sw2_debounce_count;

void test_thumbwheel_mode_decoding(void)
{
    TEST_CASE("Thumbwheel Potentiometer ADC to Mode Decoding");

    // Mode 0: Project 8 (0..93)
    ADC_Thumb = 0;
    ASSERT_EQ(Get_Selected_Test_Mode(), TEST_MODE_PROJECT_8);
    ADC_Thumb = 93;
    ASSERT_EQ(Get_Selected_Test_Mode(), TEST_MODE_PROJECT_8);

    // Mode 1: Homework 8 (94..186)
    ADC_Thumb = 94;
    ASSERT_EQ(Get_Selected_Test_Mode(), TEST_MODE_HW_8);
    ADC_Thumb = 186;
    ASSERT_EQ(Get_Selected_Test_Mode(), TEST_MODE_HW_8);

    // Mode 2: IMU Diag (187..279)
    ADC_Thumb = 200;
    ASSERT_EQ(Get_Selected_Test_Mode(), TEST_MODE_IMU_DIAG);

    // Mode 3: Circle IMU (280..372)
    ADC_Thumb = 300;
    ASSERT_EQ(Get_Selected_Test_Mode(), TEST_MODE_CIRCLE_IMU);

    // Mode 4: Straight Calib (373..465)
    ADC_Thumb = 400;
    ASSERT_EQ(Get_Selected_Test_Mode(), TEST_MODE_STRAIGHT_CALIB);

    // Mode 5: Voltage Calib (466..558)
    ADC_Thumb = 500;
    ASSERT_EQ(Get_Selected_Test_Mode(), TEST_MODE_VOLTAGE_CALIB);

    // Mode 6: Turntable (559..651)
    ADC_Thumb = 600;
    ASSERT_EQ(Get_Selected_Test_Mode(), TEST_MODE_TURNTABLE);

    // Mode 7: Figure-8 (652..744)
    ADC_Thumb = 700;
    ASSERT_EQ(Get_Selected_Test_Mode(), TEST_MODE_FIGURE8);

    // Mode 8: Agility Showcase (745..837)
    ADC_Thumb = 800;
    ASSERT_EQ(Get_Selected_Test_Mode(), TEST_MODE_AGILITY_SHOWCASE);

    // Mode 9: TOF Diag (838..930)
    ADC_Thumb = 900;
    ASSERT_EQ(Get_Selected_Test_Mode(), TEST_MODE_TOF_DIAG);

    // Mode 10: Flow Diag (931..1023)
    ADC_Thumb = 1000;
    ASSERT_EQ(Get_Selected_Test_Mode(), TEST_MODE_FLOW_DIAG);

    TEST_PASS();
}

void test_mode1_polygon_geometry_and_cycling(void)
{
    TEST_CASE("Mode 1 Inscribed Polygon Geometry & Cycling");

    mode1_shape_idx = INSCRIBED_SHAPE_TRIANGLE;

    // Triangle: 3 sides, 60 entry deg, 120 vertex deg
    ASSERT_EQ(mode1_shape_idx, INSCRIBED_SHAPE_TRIANGLE);

    Cycle_Mode1_Shape();
    ASSERT_EQ(mode1_shape_idx, INSCRIBED_SHAPE_SQUARE);

    Cycle_Mode1_Shape();
    ASSERT_EQ(mode1_shape_idx, INSCRIBED_SHAPE_HEXAGON);

    Cycle_Mode1_Shape();
    ASSERT_EQ(mode1_shape_idx, INSCRIBED_SHAPE_OCTAGON);

    // Wrap-around to Triangle
    Cycle_Mode1_Shape();
    ASSERT_EQ(mode1_shape_idx, INSCRIBED_SHAPE_TRIANGLE);

    TEST_PASS();
}

void test_turntable_angle_cycling(void)
{
    TEST_CASE("Mode 4 Turntable Target Angle Cycling");

    turntable_angle_idx = TURNTABLE_IDX_90;
    turntable_target_deg = TURNTABLE_90_DEG;

    Cycle_Turntable_Angle();
    ASSERT_EQ(turntable_angle_idx, TURNTABLE_IDX_180);
    ASSERT_EQ(turntable_target_deg, 180);

    Cycle_Turntable_Angle();
    ASSERT_EQ(turntable_angle_idx, TURNTABLE_IDX_360);
    ASSERT_EQ(turntable_target_deg, 360);

    // Wrap around to 90 deg
    Cycle_Turntable_Angle();
    ASSERT_EQ(turntable_angle_idx, TURNTABLE_IDX_90);
    ASSERT_EQ(turntable_target_deg, 90);

    TEST_PASS();
}

void test_switch_hardware_debounce_fsm(void)
{
    TEST_CASE("Switch Interrupt & Timer B0 Hardware Debounce FSM");

    Init_Conditions();
    ASSERT_FALSE(sw1_debounce_active);
    ASSERT_FALSE(sw1_pressed_flag);

    // 1. Simulate Port 4 falling edge interrupt (SW1 press)
    P4IV = P4IV__P4IFG1;
    switchP4_interrupt();

    // Verify debounce timer armed, flag latched, and port interrupt masked
    ASSERT_TRUE(sw1_debounce_active);
    ASSERT_TRUE(sw1_pressed_flag);
    ASSERT_EQ(sw1_debounce_count, 0);
    ASSERT_FALSE(P4IE & SW1); // P4IE for SW1 must be cleared to block contact chatter!

    // 2. Consume flag in foreground
    switch_control();
    ASSERT_FALSE(sw1_pressed_flag);

    // 3. First 50ms tick of Timer0_B1 CCR1 (count = 1 < DEBOUNCE_THRESHOLD=2)
    TB0IV = TB0IV_TBCCR1;
    Timer0_B1_ISR();
    ASSERT_TRUE(sw1_debounce_active);
    ASSERT_EQ(sw1_debounce_count, 1);
    ASSERT_FALSE(P4IE & SW1); // Still masked!

    // 4. Second 50ms tick of Timer0_B1 CCR1 (count = 2 == DEBOUNCE_THRESHOLD)
    TB0IV = TB0IV_TBCCR1;
    Timer0_B1_ISR();
    // Debounce complete! Port interrupt re-armed
    ASSERT_FALSE(sw1_debounce_active);
    ASSERT_TRUE(P4IE & SW1);

    TEST_PASS();
}

void test_mode2_discrete_three_pass_trim_calibration(void)
{
    TEST_CASE("Mode 2 Straight-Line 3-Pass Discrete Trim Calibration");

    Mock_I2C_Reset();
    Mock_I2C_Set_BNO055_Present(TRUE, 100, 0);
    Init_BNO055();

    ADC_Thumb = 400; // Mode 4 (TEST_MODE_STRAIGHT_CALIB)
    straight_calib_speed_idx = STRAIGHT_SPEED_LOW;
    time_ticks_5ms = 100;
    Test_Modes_Process_Display();

    // Verify Pass 1 starts with ZERO trim (both wheels at PWM_FULL = 1000)
    test_mode_running = TRUE;
    mode_in_start_delay = FALSE;
    Start_Test_Mode_2_Straight();
    ASSERT_TRUE(test_mode_running);
    ASSERT_EQ(mode2_cal_state, MODE2_STATE_RUN_PASS);
    ASSERT_EQ(mode2_pass_num, 1);
    ASSERT_EQ(mode2_current_trim, 0);
    ASSERT_EQ(LEFT_FORWARD_SPEED, 1000);
    ASSERT_EQ(RIGHT_FORWARD_SPEED, 1000);

    // Simulate +5 deg drift right (heading 100 -> 105, so net_err = -5) during Pass 1 (3.0s = 600 ticks)
    // Since car drifted right, Left wheel is faster -> trim becomes -15 (L=985, R=1000)
    Mock_I2C_Set_BNO055_Present(TRUE, 105, 0);
    time_ticks_5ms += STRAIGHT_PASS_RUN_TICKS;
    Run_Test_Mode_2_Straight();

    // Pass 1 complete: enters 0.8s pause, motors off, trim adjusted (0 + (-5 * 3) = -15)
    ASSERT_EQ(mode2_cal_state, MODE2_STATE_PAUSE_ADJUST);
    ASSERT_EQ(LEFT_FORWARD_SPEED, WHEEL_OFF);
    ASSERT_EQ(RIGHT_FORWARD_SPEED, WHEEL_OFF);
    ASSERT_EQ(mode2_current_trim, -15);

    // Complete 0.8s pause -> starts Pass 2 with L=985, R=1000
    time_ticks_5ms += STRAIGHT_PASS_PAUSE_TICKS;
    Run_Test_Mode_2_Straight();
    ASSERT_EQ(mode2_cal_state, MODE2_STATE_RUN_PASS);
    ASSERT_EQ(mode2_pass_num, 2);
    ASSERT_EQ(LEFT_FORWARD_SPEED, 985);
    ASSERT_EQ(RIGHT_FORWARD_SPEED, 1000);

    // Simulate +2 deg residual drift right (heading 105 -> 107, net_err = -2) during Pass 2 (3.0s)
    Mock_I2C_Set_BNO055_Present(TRUE, 107, 0);
    time_ticks_5ms += STRAIGHT_PASS_RUN_TICKS;
    Run_Test_Mode_2_Straight();
    ASSERT_EQ(mode2_cal_state, MODE2_STATE_PAUSE_ADJUST);
    ASSERT_EQ(mode2_current_trim, -19); // -15 + (-2 * 2) = -19

    // Complete 0.8s pause -> starts Pass 3 with L=981, R=1000
    time_ticks_5ms += STRAIGHT_PASS_PAUSE_TICKS;
    Run_Test_Mode_2_Straight();
    ASSERT_EQ(mode2_cal_state, MODE2_STATE_RUN_PASS);
    ASSERT_EQ(mode2_pass_num, 3);
    ASSERT_EQ(LEFT_FORWARD_SPEED, 981);
    ASSERT_EQ(RIGHT_FORWARD_SPEED, 1000);

    // Simulate +1 deg final drift right (heading 107 -> 108, net_err = -1) during Pass 3 (3.0s)
    Mock_I2C_Set_BNO055_Present(TRUE, 108, 0);
    time_ticks_5ms += STRAIGHT_PASS_RUN_TICKS;
    Run_Test_Mode_2_Straight();

    // All 3 passes done! Motors stopped, trim saved (L-020), state = MODE2_STATE_DONE
    ASSERT_FALSE(test_mode_running);
    ASSERT_EQ(mode2_cal_state, MODE2_STATE_DONE);
    ASSERT_EQ(trim_low_side, 'L');
    ASSERT_EQ(trim_low_val, 20);
    ASSERT_EQ(LEFT_FORWARD_SPEED, WHEEL_OFF);
    ASSERT_EQ(RIGHT_FORWARD_SPEED, WHEEL_OFF);

    // Verify LCD displays L-TRM and R-TRM summary screen
    time_ticks_5ms += 100;
    Test_Modes_Process_Display();
    ASSERT_TRUE(strcmp(display_line[0], "TRIM DONE ") == 0);
    ASSERT_TRUE(strcmp(display_line[1], "L-TRM:0020") == 0);
    ASSERT_TRUE(strcmp(display_line[2], "R-TRM:0000") == 0);

    time_ticks_5ms = 0;
    TEST_PASS();
}

void run_fsm_tests(void)
{
    TEST_SUITE_START("Finite State Machines & Debounce Dynamics");
    test_thumbwheel_mode_decoding();
    test_mode1_polygon_geometry_and_cycling();
    test_turntable_angle_cycling();
    test_switch_hardware_debounce_fsm();
    test_mode2_discrete_three_pass_trim_calibration();
}
