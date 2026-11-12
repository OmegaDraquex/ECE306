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
#include "Include/calibration.h"
#include "Include/bno055.h"
#include "test/mocks/mock_i2c.h"

extern unsigned int dynamic_net_volt;
extern volatile unsigned int DAC_target;
extern unsigned char left_bridge_dir;
extern unsigned char right_bridge_dir;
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

void test_unified_vmin_and_speed_tiers(void)
{
    TEST_CASE("Unified Vmin-Anchored DAC Tiers Across Uneven L/R Suspension");

    Init_Vehicle_Calibration();
    // Simulate uneven suspension where Right has lower pressure/stiction (1750 = higher voltage)
    // and Left breaks away easier (2020 = lower voltage). Must pick higher-voltage 1750!
    car_cal.dac_vmin_left  = 2020;
    car_cal.dac_vmin_right = 1750;
    ASSERT_EQ(Cal_Get_Vmin_Effective(), 1750U);

    // Tiers step monotonically stronger (lower DAC = higher voltage): CRAWL > SLOW > MED > FAST
    unsigned int crawl = Cal_Get_Speed_DAC(SPEED_TIER_CRAWL);
    unsigned int slow  = Cal_Get_Speed_DAC(SPEED_TIER_SLOW);
    unsigned int med   = Cal_Get_Speed_DAC(SPEED_TIER_MED);
    unsigned int fast  = Cal_Get_Speed_DAC(SPEED_TIER_FAST);
    ASSERT_TRUE(crawl <= 1750U);
    ASSERT_TRUE(crawl > slow);
    ASSERT_TRUE(slow > med);
    ASSERT_TRUE(med > fast);
    ASSERT_TRUE(fast >= DAC_TARGET_6V);

    // Out-of-bounds corrupted Vmin (< 1600 or > 2100) must fall back to safe default 1850
    car_cal.dac_vmin_left  = 900;
    car_cal.dac_vmin_right = 2500;
    ASSERT_EQ(Cal_Get_Vmin_Effective(), 1850U);

    TEST_PASS();
}

void test_unified_tier_trim_selection(void)
{
    TEST_CASE("Unified Speed Tier PWM Trim Selection & Bounds Clamping");

    unsigned int tl = 0, tr = 0;
    Init_Vehicle_Calibration();
    car_cal.trim_slow_left  = 10; car_cal.trim_slow_right = 20;
    car_cal.trim_med_left   = 30; car_cal.trim_med_right  = 40;
    car_cal.trim_fast_left  = 50; car_cal.trim_fast_right = 60;

    Cal_Get_Tier_Trim(SPEED_TIER_CRAWL, &tl, &tr);
    ASSERT_EQ(tl, 10U); ASSERT_EQ(tr, 20U); // CRAWL inherits SLOW trim
    Cal_Get_Tier_Trim(SPEED_TIER_SLOW, &tl, &tr);
    ASSERT_EQ(tl, 10U); ASSERT_EQ(tr, 20U);
    Cal_Get_Tier_Trim(SPEED_TIER_MED, &tl, &tr);
    ASSERT_EQ(tl, 30U); ASSERT_EQ(tr, 40U);
    Cal_Get_Tier_Trim(SPEED_TIER_FAST, &tl, &tr);
    ASSERT_EQ(tl, 50U); ASSERT_EQ(tr, 60U);

    TEST_PASS();
}

void test_open_loop_vs_locked_straight_fwd_rev(void)
{
    TEST_CASE("Open-Loop (Suite) vs 9-DOF Straight Lock (Forward & Reverse)");

    Mock_Reset_All_Registers();
    Mock_I2C_Reset();
    Init_BNO055();
    Mock_I2C_Set_BNO055_Present(TRUE, 0, 0);
    Init_Motors_PWM();
    Init_Vehicle_Calibration();
    time_ticks_5ms = 200;
    car_cal.trim_med_left  = 20;
    car_cal.trim_med_right = 0;

    // 1. Open-loop ignores large heading drift (+15 deg) so Motor Suite measures true wheel skew
    Cal_Drive_Straight_OpenLoop(SPEED_TIER_MED, TRUE);
    ASSERT_EQ(LEFT_FORWARD_SPEED, PWM_FULL - 20);
    ASSERT_EQ(RIGHT_FORWARD_SPEED, PWM_FULL);

    // 2. Closed-loop Forward: heading = 15 vs target = 0 (drifted CW/right: err = -15)
    // Right is lagging / Left too fast -> slows Left, keeps Right high!
    Cal_Reset_Straight_PID(0);
    Cal_Drive_Straight_Locked(SPEED_TIER_MED, 0, 15, 0, TRUE);
    ASSERT_TRUE(LEFT_FORWARD_SPEED < RIGHT_FORWARD_SPEED);

    // 3. Closed-loop Reverse: let dead-time expire first, verify differential sign flips for 'B'
    All_Motors_Off();
    time_ticks_5ms += 20;
    Cal_Reset_Straight_PID(0);
    Cal_Drive_Straight_Locked(SPEED_TIER_MED, 0, 15, 0, FALSE);
    // In reverse, err = 0 - 15 = -15 flips corr so Right Reverse slows vs Left Reverse
    ASSERT_TRUE(LEFT_REVERSE_SPEED > RIGHT_REVERSE_SPEED);

    TEST_PASS();
}

void test_independent_lr_deadtime_reversal(void)
{
    TEST_CASE("Independent Left/Right H-Bridge Reversal Dead-Time Isolation");

    Mock_Reset_All_Registers();
    Init_Motors_PWM();
    time_ticks_5ms = 500;

    // Spin CW: Left FWD, Right REV
    Spin_Clockwise(900, 900);
    ASSERT_EQ(LEFT_FORWARD_SPEED, 900);
    ASSERT_EQ(RIGHT_REVERSE_SPEED, 900);

    // Switch immediately to Move_Forward: Left continues FWD (0 deadtime), Right enters 25ms deadtime!
    time_ticks_5ms += 1;
    Move_Forward(900, 900);
    ASSERT_EQ(LEFT_FORWARD_SPEED, 900);
    ASSERT_EQ(RIGHT_FORWARD_SPEED, WHEEL_OFF);
    ASSERT_EQ(RIGHT_REVERSE_SPEED, WHEEL_OFF);

    // After P7_DEADTIME_TICKS (5 ticks = 25ms), Right Forward engages
    time_ticks_5ms += P7_DEADTIME_TICKS;
    Move_Forward(900, 900);
    ASSERT_EQ(RIGHT_FORWARD_SPEED, 900);

    TEST_PASS();
}

void test_dac_brake_and_creep_saturation(void)
{
    TEST_CASE("DAC Brake & 6.2V Ceiling Enforcement Across Speed Tiers");

    Init_Vehicle_Calibration();
    car_cal.dac_vmin_left  = 1605;
    car_cal.dac_vmin_right = 1605;
    unsigned int fast_dac = Cal_Get_Speed_DAC(SPEED_TIER_FAST);
    ASSERT_TRUE(fast_dac >= DAC_TARGET_6V);

    Set_DAC_Target(fast_dac);
    ASSERT_EQ(DAC_target, fast_dac);
    Set_DAC_Target(DAC_BRAKE_VALUE);
    ASSERT_EQ(DAC_target, DAC_BRAKE_VALUE);

    TEST_PASS();
}

void test_zero_pwm_stops_bridge_cleanly(void)
{
    TEST_CASE("Zero PWM Request Disables Both Forward & Reverse FETs");

    Mock_Reset_All_Registers();
    Init_Motors_PWM();
    time_ticks_5ms = 100;
    Move_Forward(950, 950);
    ASSERT_EQ(left_bridge_dir, MOTOR_DIR_FWD);
    ASSERT_EQ(right_bridge_dir, MOTOR_DIR_FWD);

    Move_Forward(0, 950);
    ASSERT_EQ(LEFT_FORWARD_SPEED, WHEEL_OFF);
    ASSERT_EQ(left_bridge_dir, MOTOR_DIR_OFF);
    ASSERT_EQ(RIGHT_FORWARD_SPEED, 950);

    TEST_PASS();
}

void run_motors_tests(void)
{
    TEST_SUITE_START("Motor Drive, Kinematics & H-Bridge Safety");
    test_kinematic_battery_compensation_math();
    test_hbridge_deadtime_guard();
    test_deadtime_timer_rollover();
    test_motor_safety_shoot_through_check();
    test_unified_vmin_and_speed_tiers();
    test_unified_tier_trim_selection();
    test_open_loop_vs_locked_straight_fwd_rev();
    test_independent_lr_deadtime_reversal();
    test_dac_brake_and_creep_saturation();
    test_zero_pwm_stops_bridge_cleanly();
}
