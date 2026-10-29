//==============================================================================
// File Name: test_fsm.c
// Description: Unit tests for Finite State Machines (Thumbwheel dispatcher,
//              Inscribed Polygon geometry, Turntable, Figure-8, and Debounce FSM).
//==============================================================================

#include "test/test_framework.h"
#include "Include/macros.h"
#include "Include/ports.h"
#include "Include/sensor.h"
#include "Include/test_modes.h"
#include "Include/functions.h"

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

void run_fsm_tests(void)
{
    TEST_SUITE_START("Finite State Machines & Debounce Dynamics");
    test_thumbwheel_mode_decoding();
    test_mode1_polygon_geometry_and_cycling();
    test_turntable_angle_cycling();
    test_switch_hardware_debounce_fsm();
}
