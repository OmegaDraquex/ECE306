//==============================================================================
// File Name: test_motors.c
// Description: Unit tests for battery-compensated kinematic time math,
//              H-Bridge reversal dead-time guard, and motor safety invariants.
//==============================================================================

#include "test/test_framework.h"
#include "Include/macros.h"
#include "Include/ports.h"
#include "Include/sensor.h"
#include "Include/functions.h"

extern unsigned int dynamic_net_volt;
extern unsigned int dynamic_intercept_decel;
extern unsigned int dynamic_turn_init_max;
extern unsigned int dynamic_step_timeout;
extern unsigned int dynamic_exit_turn_ticks;
extern unsigned int dynamic_exit_drive_ticks;
extern unsigned int measured_intercept_ticks;
extern volatile unsigned int time_ticks_5ms;

void test_kinematic_battery_compensation_math(void)
{
    TEST_CASE("Kinematic Time Compensation Math & Clamping");

    // Case 1: Nominal battery voltage (7.60V -> 760 hundredths)
    bat_voltage_hundredths = 760;
    measured_intercept_ticks = 180;
    Update_Project7_Time_Math();

    // V_net = 760 - 120 = 640 (= P7_REF_NET_VOLT)
    ASSERT_EQ(dynamic_net_volt, P7_REF_NET_VOLT);
    ASSERT_EQ(dynamic_intercept_decel, P7_INTERCEPT_DECEL_TICKS);
    ASSERT_EQ(dynamic_turn_init_max, P7_TURN_INIT_MAX_TICKS);
    ASSERT_EQ(dynamic_step_timeout, P7_STEP_TIMEOUT_TICKS);
    ASSERT_EQ(dynamic_exit_turn_ticks, P7_EXIT_TURN_TICKS);

    // Case 2: Fresh charged batteries (8.40V -> 840 hundredths)
    // Faster motors -> Scaled maneuver times must shorten proportionally!
    bat_voltage_hundredths = 840;
    Update_Project7_Time_Math();
    // V_net = 840 - 120 = 720. Ratio = 640 / 720 ~= 0.888
    ASSERT_EQ(dynamic_net_volt, 720);
    ASSERT_TRUE(dynamic_intercept_decel < P7_INTERCEPT_DECEL_TICKS);
    ASSERT_TRUE(dynamic_turn_init_max < P7_TURN_INIT_MAX_TICKS);

    // Case 3: Over-voltage clamped at 8.40V (e.g. 9.00V)
    bat_voltage_hundredths = 900;
    Update_Project7_Time_Math();
    ASSERT_EQ(dynamic_net_volt, 840 - P7_MOTOR_DEADZONE_HUNDREDTHS);

    // Case 4: Depleted batteries clamped at 6.40V (e.g. 5.50V)
    bat_voltage_hundredths = 550;
    Update_Project7_Time_Math();
    ASSERT_EQ(dynamic_net_volt, 640 - P7_MOTOR_DEADZONE_HUNDREDTHS);

    // Case 5: Exit drive clamping bounds (120 min, 260 max)
    measured_intercept_ticks = 10;
    bat_voltage_hundredths = 840;
    Update_Project7_Time_Math();
    ASSERT_EQ(dynamic_exit_drive_ticks, P7_EXIT_DRIVE_MIN_TICKS); // 120

    measured_intercept_ticks = 800;
    Update_Project7_Time_Math();
    ASSERT_EQ(dynamic_exit_drive_ticks, P7_EXIT_DRIVE_MAX_TICKS); // 260

    TEST_PASS();
}

void test_hbridge_deadtime_guard(void)
{
    TEST_CASE("H-Bridge Shoot-Through & Reversal Dead-Time Guard");

    Init_Motors_PWM();
    time_ticks_5ms = 100;

    // 1. Set Left Motor Forward
    Set_Left_Motor_Forward(PWM_FULL);
    ASSERT_EQ(LEFT_FORWARD_SPEED, PWM_FULL);
    ASSERT_EQ(LEFT_REVERSE_SPEED, WHEEL_OFF);

    // 2. Immediately command Left Motor Reverse (Reversal request!)
    // Must engage 25ms dead-time: BOTH outputs must be 0 (WHEEL_OFF)
    Set_Left_Motor_Reverse(PWM_FULL);
    ASSERT_EQ(LEFT_FORWARD_SPEED, WHEEL_OFF);
    ASSERT_EQ(LEFT_REVERSE_SPEED, WHEEL_OFF);

    // 3. Advance time by 2 ticks (10ms < 25ms deadtime)
    time_ticks_5ms = 102;
    Set_Left_Motor_Reverse(PWM_FULL);
    // Still inside dead-time window -> must remain OFF!
    ASSERT_EQ(LEFT_REVERSE_SPEED, WHEEL_OFF);

    // 4. Advance time past 25ms (time = 106, delta = 6 ticks = 30ms > 25ms)
    time_ticks_5ms = 106;
    Set_Left_Motor_Reverse(PWM_FULL);
    // Dead-time elapsed -> Reverse speed engaged!
    ASSERT_EQ(LEFT_REVERSE_SPEED, PWM_FULL);
    ASSERT_EQ(LEFT_FORWARD_SPEED, WHEEL_OFF);

    TEST_PASS();
}

void test_deadtime_timer_rollover(void)
{
    TEST_CASE("Dead-Time Protection Across 16-Bit Timer Rollover");

    Init_Motors_PWM();

    // Start forward right before rollover: tick 65530
    time_ticks_5ms = 65530;
    Set_Right_Motor_Forward(PWM_FULL);

    // Request reverse at tick 65533
    time_ticks_5ms = 65533;
    Set_Right_Motor_Reverse(PWM_FULL);
    ASSERT_EQ(RIGHT_FORWARD_SPEED, WHEEL_OFF);
    ASSERT_EQ(RIGHT_REVERSE_SPEED, WHEEL_OFF);

    // Advance across rollover to tick 2 (elapsed = (2 - 65533) % 65536 = 5 ticks = 25ms)
    time_ticks_5ms = 2;
    Set_Right_Motor_Reverse(PWM_FULL);
    // Dead-time satisfied across rollover!
    ASSERT_EQ(RIGHT_REVERSE_SPEED, PWM_FULL);

    TEST_PASS();
}

void test_motor_safety_shoot_through_check(void)
{
    TEST_CASE("Motor Safety Checker (Shoot-Through Interlock)");

    Init_Motors_PWM();
    All_Motors_Off();
    time_ticks_5ms += 100; // Advance time past dead-time window

    // Normal safe forward state
    Set_Left_Motor_Forward(500);
    Set_Right_Motor_Forward(500);
    Check_Motor_Safety();
    ASSERT_EQ(LEFT_FORWARD_SPEED, 500);
    ASSERT_EQ(RIGHT_FORWARD_SPEED, 500);

    // Force corrupted hardware state: both Forward AND Reverse active on Left pin inputs
    P6IN |= (L_FORWARD | L_REVERSE);
    Check_Motor_Safety();
    // Safety check must immediately kill both outputs to prevent H-Bridge destruction!
    ASSERT_EQ(LEFT_FORWARD_SPEED, WHEEL_OFF);
    ASSERT_EQ(LEFT_REVERSE_SPEED, WHEEL_OFF);

    TEST_PASS();
}

void run_motors_tests(void)
{
    TEST_SUITE_START("Motor Drive, Kinematics & H-Bridge Safety");
    test_kinematic_battery_compensation_math();
    test_hbridge_deadtime_guard();
    test_deadtime_timer_rollover();
    test_motor_safety_shoot_through_check();
}
