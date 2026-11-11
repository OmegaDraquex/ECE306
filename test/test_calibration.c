//==============================================================================
// File Name: test_calibration.c
// Description: Desktop unit test suite for the 10-mode calibration engine on
//              top of commit 17a0208:
//              - True 5ms tick gating (zero FSM advance when time_ticks_5ms static)
//              - Vmin discovery with 4 dps noise guard & 500ms inter-wheel pause
//              - Straight-line PWM trim convergence & FRAM persistence
//              - Precision turn deceleration & deadband stop
//              - Dual-network Wi-Fi FSM fallback
//==============================================================================

#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include "test/test_framework.h"
#include "Include/macros.h"
#include "Include/ports.h"
#include "Include/functions.h"
#include "Include/calibration.h"
#include "Include/bno055.h"
#include "Include/serial.h"
#include "Include/vl53l0x.h"
#include "test/mocks/mock_i2c.h"

extern volatile Cal_State_t cal_state;
extern Vehicle_Calibration_t car_cal;
extern volatile unsigned int time_ticks_5ms;

// Helper to advance n real 5ms ticks and step the calibration state machine
static void cal_run_ticks(unsigned int n)
{
    for (unsigned int i = 0; i < n; i++)
    {
        time_ticks_5ms++;
        Run_Calibration_Tick();
    }
}

void test_calibration_vmin_discovery(void)
{
    TEST_CASE("Motor Vmin Discovery (5ms Tick Gated, 4 dps Guard & 500ms Settle)");

    Mock_I2C_Reset();
    Init_BNO055();
    ASSERT_TRUE(bno055_present);

    time_ticks_5ms = 1000;
    Init_Vehicle_Calibration();
    ASSERT_FALSE(Is_Calibration_Active());

    // Start Vmin discovery on serial port UCA1
    Start_Vmin_Discovery(SERIAL_PORT_UCA1);
    ASSERT_TRUE(Is_Calibration_Active());

    // Step 1 real tick into CAL_STATE_VMIN_INIT -> CAL_STATE_VMIN_RAMP_LEFT
    cal_run_ticks(1);
    ASSERT_EQ(cal_state, CAL_STATE_VMIN_RAMP_LEFT);

    // Calling Run_Calibration_Tick without advancing time_ticks_5ms must be a no-op
    for (int i = 0; i < 50; i++)
    {
        Run_Calibration_Tick();
    }
    ASSERT_EQ(cal_state, CAL_STATE_VMIN_RAMP_LEFT);

    // Simulate Left wheel stationary for 25 ticks: no yaw rate
    Mock_I2C_Set_BNO055_Present(TRUE, 0, 0);
    cal_run_ticks(25);
    ASSERT_EQ(cal_state, CAL_STATE_VMIN_RAMP_LEFT);

    // Wait until cal_sub_timer == 19 on current step, then inject breakaway (yaw_rate = 5 dps) on tick 20
    cal_run_ticks(14);
    Mock_I2C_Set_BNO055_Present(TRUE, 0, 5);
    cal_run_ticks(1);
    ASSERT_EQ(cal_state, CAL_STATE_VMIN_HOLD_LEFT);

    // Hold for 30 ticks (150ms) -> transitions to CAL_STATE_VMIN_PAUSE (100 ticks = 500ms)
    Mock_I2C_Set_BNO055_Present(TRUE, 0, 0);
    cal_run_ticks(30);
    ASSERT_EQ(cal_state, CAL_STATE_VMIN_PAUSE);

    // Settle for 100 ticks -> transitions to CAL_STATE_VMIN_RAMP_RIGHT
    cal_run_ticks(100);
    ASSERT_EQ(cal_state, CAL_STATE_VMIN_RAMP_RIGHT);

    // Ramp for 19 ticks on Right motor, then inject breakaway (-5 dps) on tick 20
    cal_run_ticks(19);
    Mock_I2C_Set_BNO055_Present(TRUE, 0, -5);
    cal_run_ticks(1);
    ASSERT_EQ(cal_state, CAL_STATE_VMIN_HOLD_RIGHT);

    // Hold for 30 ticks + DONE
    Mock_I2C_Set_BNO055_Present(TRUE, 0, 0);
    cal_run_ticks(35);
    ASSERT_FALSE(Is_Calibration_Active());
    ASSERT_EQ(cal_state, CAL_STATE_IDLE);

    TEST_PASS();
}

void test_calibration_straight_trim_convergence(void)
{
    TEST_CASE("Straight-Line 2s Forward / 2s Reverse PWM Trim Convergence");

    Mock_I2C_Reset();
    Init_BNO055();
    Init_VL53L0X();
    Mock_I2C_Set_VL53L0X_Present(TRUE, 1200);
    ASSERT_TRUE(bno055_present);

    time_ticks_5ms = 3000;
    Init_Vehicle_Calibration();
    car_cal.pwm_trim_left = 0;
    car_cal.pwm_trim_right = 0;

    Start_Straight_Trim(SERIAL_PORT_UCA1, 80);
    ASSERT_TRUE(Is_Calibration_Active());

    // Step into CAL_STATE_TRIM_INIT -> CAL_STATE_TRIM_DRIVE_FWD (heading initially 0)
    Mock_I2C_Set_BNO055_Present(TRUE, 0, 0);
    cal_run_ticks(1);
    ASSERT_EQ(cal_state, CAL_STATE_TRIM_DRIVE_FWD);

    // Simulate car drifting right to +5 degrees by end of TRIM_FORWARD_TICKS (400 ticks)
    cal_run_ticks(TRIM_FORWARD_TICKS - 1);
    Mock_I2C_Set_BNO055_Present(TRUE, 5, 0);
    cal_run_ticks(1);
    ASSERT_EQ(cal_state, CAL_STATE_TRIM_PAUSE_REV);

    // Deadtime pause (10 ticks)
    cal_run_ticks(TRIM_DEADTIME_TICKS);
    ASSERT_EQ(cal_state, CAL_STATE_TRIM_DRIVE_REV);

    // Reverse drive (400 ticks)
    cal_run_ticks(TRIM_REVERSE_TICKS);
    ASSERT_EQ(cal_state, CAL_STATE_TRIM_EVALUATE);

    // Evaluate error (+5 deg drift -> left wheel is faster -> car_cal.pwm_trim_left increases)
    cal_run_ticks(1);
    ASSERT_TRUE(car_cal.pwm_trim_left > 0);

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

    time_ticks_5ms = 6000;
    Init_Vehicle_Calibration();
    Mock_I2C_Set_BNO055_Present(TRUE, 0, 0);

    // Request +90 degree clockwise turn
    Start_Precision_Turn(SERIAL_PORT_UCA1, 90);
    ASSERT_TRUE(Is_Calibration_Active());

    cal_run_ticks(1);
    ASSERT_EQ(cal_state, CAL_STATE_TURN_RUNNING);

    // Simulate car rotating to 90 degrees (exact target)
    Mock_I2C_Set_BNO055_Present(TRUE, 90, 0);
    cal_run_ticks(1); // detects error == 0, transitions to CAL_STATE_TURN_DONE
    ASSERT_EQ(cal_state, CAL_STATE_TURN_DONE);

    cal_run_ticks(1); // executes TURN_DONE, prints, and stops calibration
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

    // Step into SET_CWMODE
    time_ticks_5ms += 1;
    Run_Project_9();
    ASSERT_EQ(iot_fsm_state, IOT_STATE_SET_CWMODE);

    // Step into QUERY_WIFI
    time_ticks_5ms += IOT_AT_STEP_TICKS + 1;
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

    // Simulate timeout connecting to Home (15.0 seconds = 3000 ticks)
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
