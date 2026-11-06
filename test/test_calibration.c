#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include "test/test_framework.h"
#include "Include/macros.h"
#include "Include/calibration.h"
#include "Include/bno055.h"
#include "Include/serial.h"
#include "Include/vl53l0x.h"
#include "test/mocks/mock_i2c.h"

extern volatile Cal_State_t cal_state;
extern Vehicle_Calibration_t car_cal;
extern volatile unsigned int time_ticks_5ms;
extern void Run_Calibration_Tick(void);

void test_calibration_vmin_discovery(void)
{
    TEST_CASE("Motor Vmin Discovery State Machine & Breakaway Sensing");

    Mock_I2C_Reset();
    Init_BNO055();
    ASSERT_TRUE(bno055_present);

    Init_Vehicle_Calibration();
    ASSERT_FALSE(Is_Calibration_Active());

    // Start Vmin discovery on serial port UCA1
    Start_Vmin_Discovery(SERIAL_PORT_UCA1);
    ASSERT_TRUE(Is_Calibration_Active());

    // Step into CAL_STATE_VMIN_INIT -> CAL_STATE_VMIN_RAMP_LEFT
    Run_Calibration_Tick();
    ASSERT_EQ(cal_state, CAL_STATE_VMIN_RAMP_LEFT);

    // Simulate Left wheel stationary: no yaw rate, ticks accumulate
    Mock_I2C_Set_BNO055_Present(TRUE, 0, 0);
    for (int i = 0; i < 25; i++)
    {
        Run_Calibration_Tick();
    }
    // Should still be in ramp left
    ASSERT_EQ(cal_state, CAL_STATE_VMIN_RAMP_LEFT);

    // Now inject breakaway motion on Left motor (yaw_rate = 5 deg/s)
    Mock_I2C_Set_BNO055_Present(TRUE, 0, 5);
    Run_Calibration_Tick();
    ASSERT_EQ(cal_state, CAL_STATE_VMIN_HOLD_LEFT);

    // Stop yaw rate during hold so right motor doesn't immediately trip
    Mock_I2C_Set_BNO055_Present(TRUE, 0, 0);
    for (int i = 0; i < 30; i++)
    {
        Run_Calibration_Tick();
    }
    // Should transition to CAL_STATE_VMIN_RAMP_RIGHT
    ASSERT_EQ(cal_state, CAL_STATE_VMIN_RAMP_RIGHT);

    // Inject breakaway on Right motor
    Mock_I2C_Set_BNO055_Present(TRUE, 0, -5);
    Run_Calibration_Tick();
    ASSERT_EQ(cal_state, CAL_STATE_VMIN_HOLD_RIGHT);

    // Hold for 150ms
    for (int i = 0; i < 35; i++)
    {
        Run_Calibration_Tick();
    }
    // Should complete and stop calibration
    ASSERT_FALSE(Is_Calibration_Active());
    ASSERT_EQ(cal_state, CAL_STATE_IDLE);

    TEST_PASS();
}

void test_calibration_straight_trim_convergence(void)
{
    TEST_CASE("Straight-Line 3s Forward / 3s Reverse PWM Trim Convergence");

    Mock_I2C_Reset();
    Init_BNO055();
    ASSERT_TRUE(bno055_present);

    Init_Vehicle_Calibration();
    car_cal.pwm_trim_left = 1000;
    car_cal.pwm_trim_right = 1000;

    Start_Straight_Trim(SERIAL_PORT_UCA1, 80);
    ASSERT_TRUE(Is_Calibration_Active());

    // Step into CAL_STATE_TRIM_INIT -> CAL_STATE_TRIM_DRIVE_FWD (heading initially 0)
    Mock_I2C_Set_BNO055_Present(TRUE, 0, 0);
    Run_Calibration_Tick();
    ASSERT_EQ(cal_state, CAL_STATE_TRIM_DRIVE_FWD);

    // Simulate car drifting right to +5 degrees by end of 3.0s (600 ticks)
    for (int i = 0; i < 599; i++)
    {
        Run_Calibration_Tick();
    }
    Mock_I2C_Set_BNO055_Present(TRUE, 5, 0);
    Run_Calibration_Tick(); // tick 600
    ASSERT_EQ(cal_state, CAL_STATE_TRIM_PAUSE_REV);

    // Deadtime pause (10 ticks)
    for (int i = 0; i < 10; i++)
    {
        Run_Calibration_Tick();
    }
    ASSERT_EQ(cal_state, CAL_STATE_TRIM_DRIVE_REV);

    // Reverse drive 3.0s (600 ticks)
    for (int i = 0; i < 600; i++)
    {
        Run_Calibration_Tick();
    }
    // Transition to CAL_STATE_TRIM_EVALUATE
    ASSERT_EQ(cal_state, CAL_STATE_TRIM_EVALUATE);

    // Evaluate error and adjust trim
    Run_Calibration_Tick();

    // Since car drifted right (+5 deg error), Left trim should have decreased to balance
    ASSERT_TRUE(car_cal.pwm_trim_left < 1000 || car_cal.pwm_trim_right > 1000);

    Stop_Calibration();
    ASSERT_FALSE(Is_Calibration_Active());

    TEST_PASS();
}

void test_calibration_precision_turn(void)
{
    TEST_CASE("Precision In-Place Turn Deceleration & Deadband Stop");

    Mock_I2C_Reset();
    Init_BNO055();
    ASSERT_TRUE(bno055_present);

    Init_Vehicle_Calibration();
    Mock_I2C_Set_BNO055_Present(TRUE, 0, 0);

    // Request +90 degree clockwise turn
    Start_Precision_Turn(SERIAL_PORT_UCA1, 90);
    ASSERT_TRUE(Is_Calibration_Active());

    Run_Calibration_Tick();
    ASSERT_EQ(cal_state, CAL_STATE_TURN_RUNNING);

    // Simulate car rotating to 90 degrees (exact target)
    Mock_I2C_Set_BNO055_Present(TRUE, 90, 0);
    Run_Calibration_Tick(); // detects error == 0, transitions to CAL_STATE_TURN_DONE
    ASSERT_EQ(cal_state, CAL_STATE_TURN_DONE);

    Run_Calibration_Tick(); // executes TURN_DONE, prints, and stops calibration
    ASSERT_FALSE(Is_Calibration_Active());
    ASSERT_EQ(cal_state, CAL_STATE_IDLE);

    TEST_PASS();
}

void test_calibration_dual_wifi_fallback(void)
{
    TEST_CASE("Dual-Network Wi-Fi FSM: Home Priority with School Fallback");

    Init_Project_9_State();
    time_ticks_5ms += IOT_RESET_LOW_TICKS + 10;
    Run_Project_9();
    ASSERT_EQ(iot_fsm_state, IOT_STATE_BOOT_WAIT);

    // Simulate boot wait completed -> SYSSTORE
    time_ticks_5ms += IOT_BOOT_WAIT_TICKS + 10;
    Run_Project_9();
    ASSERT_EQ(iot_fsm_state, IOT_STATE_SEND_SYSSTORE);

    // Step into QUERY_WIFI
    time_ticks_5ms += 1;
    Run_Project_9();
    ASSERT_EQ(iot_fsm_state, IOT_STATE_QUERY_WIFI);

    // Step into JOIN_HOME
    time_ticks_5ms += IOT_AT_STEP_TICKS + 1;
    Run_Project_9();
    ASSERT_EQ(iot_fsm_state, IOT_STATE_JOIN_HOME);

    // Step into WAIT_HOME
    time_ticks_5ms += IOT_AT_STEP_TICKS + 1;
    Run_Project_9();
    ASSERT_EQ(iot_fsm_state, IOT_STATE_WAIT_HOME);

    // Simulate timeout connecting to Home (5.0 seconds = 1000 ticks)
    time_ticks_5ms += IOT_WIFI_JOIN_TIMEOUT_TICKS + 10;
    Run_Project_9();
    ASSERT_EQ(iot_fsm_state, IOT_STATE_JOIN_SCHOOL);

    TEST_PASS();
}

void run_calibration_tests(void)
{
    printf("\n=== Running Test Suite: Kinematics Calibration & Dual-Network Wi-Fi ===\n");
    test_calibration_vmin_discovery();
    test_calibration_straight_trim_convergence();
    test_calibration_precision_turn();
    test_calibration_dual_wifi_fallback();
}
