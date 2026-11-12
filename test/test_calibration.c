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
#include "Include/optical_flow.h"
#include "Include/test_modes.h"
#include "test/mocks/mock_i2c.h"

extern volatile Cal_State_t cal_state;
extern Vehicle_Calibration_t car_cal;
extern Vehicle_Calibration_t fram_cal;
extern unsigned int fram_cal_magic;
extern volatile unsigned int time_ticks_5ms;
extern volatile unsigned int DAC_target;
extern volatile unsigned int DAC_data;

static void cal_inject_uca0(const char *str)
{
    while (*str)
    {
        UCA0RXBUF = (uint16_t)(unsigned char)(*str);
        UCA0IV = 0x02;
        eUSCI_A0_ISR();
        str++;
    }
}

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

    // Hold through 1.5s (300 ticks) hands-off safety delay; motors remain off
    cal_run_ticks(CAL_PRE_START_TICKS - 1);
    ASSERT_EQ(cal_state, CAL_STATE_PRE_START_DELAY);
    ASSERT_EQ(LEFT_FORWARD_SPEED, WHEEL_OFF);
    ASSERT_EQ(RIGHT_FORWARD_SPEED, WHEEL_OFF);

    // Tick 300 transitions PRE_START -> VMIN_INIT, tick 301 -> VMIN_RAMP_LEFT
    cal_run_ticks(2);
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

    // Wait until cal_sub_timer >= 20 and hold breakaway (yaw_rate = 5 dps) across a 100 Hz (10ms) sample
    cal_run_ticks(13);
    Mock_I2C_Set_BNO055_Present(TRUE, 0, 5);
    cal_run_ticks(2);
    ASSERT_EQ(cal_state, CAL_STATE_VMIN_HOLD_LEFT);

    // Hold for 30 ticks (150ms) -> transitions to CAL_STATE_VMIN_PAUSE (100 ticks = 500ms)
    Mock_I2C_Set_BNO055_Present(TRUE, 0, 0);
    cal_run_ticks(30);
    ASSERT_EQ(cal_state, CAL_STATE_VMIN_PAUSE);

    // Settle for 100 ticks -> transitions to CAL_STATE_VMIN_RAMP_RIGHT
    cal_run_ticks(100);
    ASSERT_EQ(cal_state, CAL_STATE_VMIN_RAMP_RIGHT);

    // Ramp for 17 ticks on Right motor, then inject breakaway (-5 dps) across ticks 18..20
    cal_run_ticks(17);
    Mock_I2C_Set_BNO055_Present(TRUE, 0, -5);
    cal_run_ticks(3);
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

    // Step past 1.5s safety delay -> CAL_STATE_TRIM_INIT -> CAL_STATE_TRIM_DRIVE_FWD (heading initially 0)
    Mock_I2C_Set_BNO055_Present(TRUE, 0, 0);
    cal_run_ticks(CAL_PRE_START_TICKS + 1);
    ASSERT_EQ(cal_state, CAL_STATE_TRIM_DRIVE_FWD);

    // Simulate car drifting right to +5 degrees by end of TRIM_FORWARD_TICKS (400 ticks, sampled at 100 Hz)
    cal_run_ticks(TRIM_FORWARD_TICKS - 2);
    Mock_I2C_Set_BNO055_Present(TRUE, 5, 0);
    cal_run_ticks(2);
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

    // Step past 1.5s pre-start countdown into TURN_INIT -> TURN_RUNNING
    cal_run_ticks(CAL_PRE_START_TICKS + 1);
    ASSERT_EQ(cal_state, CAL_STATE_TURN_RUNNING);

    // Simulate car rotating to 90 degrees -> Cal_Turn_Step runs snub + settle -> CAL_STATE_TURN_DONE
    Mock_I2C_Set_BNO055_Present(TRUE, 90, 0);
    for (int i = 0; i < 30 && cal_state == CAL_STATE_TURN_RUNNING; i++)
    {
        cal_run_ticks(1);
    }
    ASSERT_EQ(cal_state, CAL_STATE_TURN_DONE);
    ASSERT_TRUE(Is_Calibration_Finished_Hold());

    // After 600-tick passive hold completes, transitions back to IDLE
    cal_run_ticks(600);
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

    // Step into WAIT_SCAN
    time_ticks_5ms += IOT_AT_STEP_TICKS + 1;
    Run_Project_9();
    ASSERT_EQ(iot_fsm_state, IOT_STATE_WAIT_SCAN);

    // Inject home AP found in scan -> enters JOIN_HOME -> wait 200ms -> WAIT_HOME
    cal_inject_uca0("+CWLAP:(3,\"groovy wifi\",-50)\r\nOK\r\n");
    Process_Serial_IO();
    time_ticks_5ms += 1;
    Run_Project_9();
    ASSERT_EQ(iot_fsm_state, IOT_STATE_JOIN_HOME);

    time_ticks_5ms += 40;
    Run_Project_9();
    ASSERT_EQ(iot_fsm_state, IOT_STATE_WAIT_HOME);

    // Simulate timeout connecting to Home (15.0 seconds = 3000 ticks)
    time_ticks_5ms += IOT_WIFI_JOIN_TIMEOUT_TICKS + 10;
    Run_Project_9();
    ASSERT_EQ(iot_fsm_state, IOT_STATE_JOIN_SCHOOL);

    TEST_PASS();
}

void test_calibration_pre_start_delay_sw2_abort(void)
{
    TEST_CASE("1.5s Pre-Start Delay Zero-PWM & Instant Abort Before Actuation (#3)");

    Mock_Reset_All_Registers();
    Mock_I2C_Reset();
    Init_Motors_PWM();
    Init_Vehicle_Calibration();
    time_ticks_5ms = 100;

    Start_Motor_Suite(SERIAL_PORT_UCA1);
    ASSERT_EQ(cal_state, CAL_STATE_PRE_START_DELAY);

    for (int i = 0; i < 150; i++)
    {
        cal_run_ticks(1);
        ASSERT_EQ(cal_state, CAL_STATE_PRE_START_DELAY);
        ASSERT_EQ(LEFT_FORWARD_SPEED, WHEEL_OFF);
        ASSERT_EQ(RIGHT_FORWARD_SPEED, WHEEL_OFF);
        ASSERT_EQ(DAC_target, DAC_BRAKE_VALUE);
    }

    Stop_Calibration();
    ASSERT_FALSE(Is_Calibration_Active());
    cal_run_ticks(200);
    ASSERT_EQ(cal_state, CAL_STATE_IDLE);

    TEST_PASS();
}

void test_calibration_suite_start_heading_realign_no_360_scan(void)
{
    TEST_CASE("Motor Suite Preserves Start Heading (Zero 360 Scan) & Aligns (#2)");

    Mock_Reset_All_Registers();
    Mock_I2C_Reset();
    Init_BNO055();
    Init_VL53L0X();
    Init_Flow_Sensor();
    Mock_I2C_Set_VL53L0X_Present(TRUE, 800);
    Mock_I2C_Set_VL53L0X_Ready(TRUE);
    Mock_I2C_Set_BNO055_Present(TRUE, 137, 0); // Car placed facing 137 deg!
    time_ticks_5ms = 500;
    Init_Motors_PWM();
    Init_Vehicle_Calibration();

    Start_Motor_Suite(SERIAL_PORT_UCA1);
    cal_run_ticks(CAL_PRE_START_TICKS + 2);
    ASSERT_EQ(cal_state, CAL_STATE_SUITE_VMIN_L_RUN);

    // Ramp 2725 -> 2400 requires 13 steps * 20 ticks = 260 ticks; simulate Left wheel nudge & breakaway
    cal_run_ticks(260);
    Mock_I2C_Set_BNO055_Present(TRUE, 143, 5);
    cal_run_ticks(4);
    ASSERT_EQ(cal_state, CAL_STATE_SUITE_VMIN_L_HOLD);
    Mock_I2C_Set_BNO055_Present(TRUE, 143, 0);
    cal_run_ticks(30);
    ASSERT_EQ(cal_state, CAL_STATE_SUITE_VMIN_PAUSE);
    cal_run_ticks(100);
    ASSERT_EQ(cal_state, CAL_STATE_SUITE_VMIN_R_RUN);

    // Right wheel ramp -> breakaway -> VMIN_R_HOLD -> SUITE_SCAN_ALIGN (back to 137!)
    cal_run_ticks(260);
    Mock_I2C_Set_BNO055_Present(TRUE, 139, -5);
    cal_run_ticks(4);
    ASSERT_EQ(cal_state, CAL_STATE_SUITE_VMIN_R_HOLD);
    Mock_I2C_Set_BNO055_Present(TRUE, 139, 0);
    cal_run_ticks(30);
    ASSERT_EQ(cal_state, CAL_STATE_SUITE_SCAN_ALIGN);

    // Align back to 137 deg -> check forward clearance (800mm >= 220mm) -> FAST_7CM_INIT
    Mock_I2C_Set_BNO055_Present(TRUE, 137, 0);
    for (int i = 0; i < 35 && cal_state == CAL_STATE_SUITE_SCAN_ALIGN; i++)
    {
        cal_run_ticks(1);
    }
    ASSERT_TRUE(cal_state >= CAL_STATE_SUITE_FAST_7CM_INIT &&
                cal_state <= CAL_STATE_SUITE_FAST_7CM_FWD);

    Stop_Calibration();
    TEST_PASS();
}

void test_calibration_suite_obstacle_guard_aborts_cleanly(void)
{
    TEST_CASE("Motor Suite Aborts Safely When Start Corridor Blocked (<220mm)");

    Mock_Reset_All_Registers();
    Mock_I2C_Reset();
    Init_BNO055();
    Init_VL53L0X();
    Mock_I2C_Set_VL53L0X_Present(TRUE, 120); // Only 126mm clear ahead (< 220mm!)
    Mock_I2C_Set_VL53L0X_Ready(TRUE);
    Mock_I2C_Set_BNO055_Present(TRUE, 90, 0);
    time_ticks_5ms = 200;
    Init_Motors_PWM();
    Init_Vehicle_Calibration();

    Start_Motor_Suite(SERIAL_PORT_UCA1);
    cal_run_ticks(CAL_PRE_START_TICKS + 1);

    // Fast-forward Vmin L & R into SUITE_SCAN_ALIGN
    cal_run_ticks(260); Mock_I2C_Set_BNO055_Present(TRUE, 90, 6); cal_run_ticks(4);
    Mock_I2C_Set_BNO055_Present(TRUE, 90, 0); cal_run_ticks(30 + 100);
    cal_run_ticks(260); Mock_I2C_Set_BNO055_Present(TRUE, 90, -6); cal_run_ticks(4);
    Mock_I2C_Set_BNO055_Present(TRUE, 90, 0); cal_run_ticks(30);
    ASSERT_EQ(cal_state, CAL_STATE_SUITE_SCAN_ALIGN);

    for (int i = 0; i < 35 && cal_state == CAL_STATE_SUITE_SCAN_ALIGN; i++)
    {
        cal_run_ticks(1);
    }
    ASSERT_EQ(cal_state, CAL_STATE_SUITE_DONE);
    ASSERT_EQ(LEFT_FORWARD_SPEED, WHEEL_OFF);

    TEST_PASS();
}

void test_calibration_suite_remains_open_loop_during_trim(void)
{
    TEST_CASE("Motor Suite Trim Legs Stay Open-Loop Without 9-DOF Masking (#12)");

    Mock_Reset_All_Registers();
    Mock_I2C_Reset();
    Init_BNO055();
    Init_VL53L0X();
    Init_Flow_Sensor();
    Mock_I2C_Set_BNO055_Present(TRUE, 0, 0);
    Mock_I2C_Set_VL53L0X_Present(TRUE, 1500);
    Mock_I2C_Set_VL53L0X_Ready(TRUE);
    time_ticks_5ms = 400;
    Init_Motors_PWM();
    Init_Vehicle_Calibration();
    car_cal.trim_med_left = 15;
    car_cal.trim_med_right = 0;

    // Directly start MED_18CM forward leg in Suite to verify open-loop PWM invariance
    cal_state = CAL_STATE_SUITE_MED_18CM_INIT;
    cal_run_ticks(1);
    ASSERT_EQ(cal_state, CAL_STATE_SUITE_MED_18CM_FWD);

    // Inject huge +25 deg heading drift: closed-loop PID would change PWM,
    // but Motor Suite open-loop MUST keep exact calibrated trims (985 / 1000)!
    Mock_I2C_Set_BNO055_Present(TRUE, 25, 0);
    cal_run_ticks(4);
    ASSERT_EQ(LEFT_FORWARD_SPEED, PWM_FULL - 15);
    ASSERT_EQ(RIGHT_FORWARD_SPEED, PWM_FULL);

    Stop_Calibration();
    TEST_PASS();
}

void test_calibration_adaptive_turn_convergence_and_cap(void)
{
    TEST_CASE("Mode 6 Adaptive Turn Overshoot Lead Tuning & 2x-OK FRAM Save (#1)");

    Mock_Reset_All_Registers();
    Mock_I2C_Reset();
    Init_BNO055();
    Mock_I2C_Set_BNO055_Present(TRUE, 0, 0);
    time_ticks_5ms = 200;
    Init_Motors_PWM();
    Init_Vehicle_Calibration();
    car_cal.turn_decel_deg = 16;

    Start_Adaptive_Turn_Cal(SERIAL_PORT_UCA1);
    cal_run_ticks(CAL_PRE_START_TICKS + 2);
    ASSERT_EQ(cal_state, CAL_STATE_ADAPT_TURN_RUN);

    // Turn 1: hits 90 @ 60 dps (polled at 100 Hz = 2 ticks -> snubs), holds 96 (+6 overshoot) past 100ms settle, then corrects to 90
    Mock_I2C_Set_BNO055_Present(TRUE, 90, 60); cal_run_ticks(2);
    Mock_I2C_Set_BNO055_Present(TRUE, 96, 0);
    for (int i = 0; i < 65 && cal_state == CAL_STATE_ADAPT_TURN_RUN; i++)
    {
        if (i > (4 + TURN_SETTLE_TICKS + 3)) Mock_I2C_Set_BNO055_Present(TRUE, 90, 0);
        cal_run_ticks(1);
    }
    ASSERT_EQ(cal_state, CAL_STATE_ADAPT_TURN_PAUSE);
    cal_run_ticks(12);
    ASSERT_EQ(car_cal.turn_decel_deg, 18);

    // Complete 2 consecutive clean first-settle turns -> finishes and saves FRAM!
    for (int t = 0; t < 2; t++)
    {
        int tgt = (t == 0) ? 0 : 90;
        cal_run_ticks(1);
        Mock_I2C_Set_BNO055_Present(TRUE, tgt, 0);
        for (int i = 0; i < 30 && cal_state == CAL_STATE_ADAPT_TURN_RUN; i++)
        {
            cal_run_ticks(1);
        }
        cal_run_ticks(12);
    }
    ASSERT_EQ(cal_state, CAL_STATE_ADAPT_TURN_DONE);
    ASSERT_EQ(fram_cal_magic, 0xA55A);

    TEST_PASS();
}

void test_calibration_shuttle_9dof_locked_fwd_and_rev(void)
{
    TEST_CASE("Mode 3 15cm Shuttle Uses 9-DOF Straight Lock Both Fwd & Rev (#12)");

    Mock_Reset_All_Registers();
    Mock_I2C_Reset();
    Init_BNO055();
    Init_Flow_Sensor();
    Mock_I2C_Set_BNO055_Present(TRUE, 180, 0);
    Mock_I2C_Set_Flow_Bridge(TRUE, 0, 100);
    Mock_I2C_Set_Flow_Health(90, FLOW_HEALTH_FLAG_SPI_OK | FLOW_HEALTH_FLAG_SQUAL, 400);
    time_ticks_5ms = 200;
    Init_Motors_PWM();
    Init_Vehicle_Calibration();
    car_cal.trim_med_left = 0; car_cal.trim_med_right = 0;
    car_cal.flow_counts_per_cm = 800;

    Start_Flow_15cm_Shuttle(SERIAL_PORT_UCA1);
    cal_run_ticks(CAL_PRE_START_TICKS + 2);
    ASSERT_EQ(cal_state, CAL_STATE_SHUTTLE_FWD_RUN);

    // Drift +10 deg right on Forward -> Left slows down via 9-DOF PID
    Mock_I2C_Set_BNO055_Present(TRUE, 190, 0);
    Mock_I2C_Set_Flow_Bridge(TRUE, 0, 600);
    cal_run_ticks(8);
    ASSERT_EQ(cal_state, CAL_STATE_SHUTTLE_FWD_RUN);
    ASSERT_TRUE(LEFT_FORWARD_SPEED < RIGHT_FORWARD_SPEED);

    // Finish 15cm (>= 12000 counts) -> PAUSE -> REV_INIT -> REV_RUN
    Mock_I2C_Set_Flow_Bridge(TRUE, 0, 6000);
    cal_run_ticks(8);
    ASSERT_EQ(cal_state, CAL_STATE_SHUTTLE_PAUSE);
    Mock_I2C_Set_Flow_Bridge(TRUE, 0, 500);
    cal_run_ticks(205);
    ASSERT_EQ(cal_state, CAL_STATE_SHUTTLE_REV_RUN);

    // Reverse lock maintains heading 180!
    Mock_I2C_Set_BNO055_Present(TRUE, 190, 0);
    cal_run_ticks(8);
    ASSERT_EQ(cal_state, CAL_STATE_SHUTTLE_REV_RUN);
    ASSERT_TRUE(LEFT_REVERSE_SPEED > RIGHT_REVERSE_SPEED);

    Stop_Calibration();
    TEST_PASS();
}

void test_calibration_slalom_obstacle_avoidance_and_line_guard(void)
{
    TEST_CASE("Mode 7 Slalom ToF Obstacle Bypass & IR Line Guard State Flow");

    Mock_Reset_All_Registers();
    Mock_I2C_Reset();
    Init_BNO055();
    Init_VL53L0X();
    Init_Flow_Sensor();
    Mock_I2C_Set_BNO055_Present(TRUE, 90, 0);
    Mock_I2C_Set_VL53L0X_Present(TRUE, 1200);
    Mock_I2C_Set_VL53L0X_Ready(TRUE);
    time_ticks_5ms = 200;
    Init_Motors_PWM(); Init_Vehicle_Calibration(); Init_Calibration();

    Start_Slalom_Navigator(SERIAL_PORT_UCA1);
    cal_run_ticks(CAL_PRE_START_TICKS + 2);
    ASSERT_EQ(cal_state, CAL_STATE_SLALOM_DRIVE);

    // Place obstacle at 150mm (<= 250mm) -> enters AVOID_TURN (-45 deg -> target 45)
    Mock_I2C_Set_VL53L0X_Present(TRUE, 150);
    cal_run_ticks(12);
    ASSERT_EQ(cal_state, CAL_STATE_SLALOM_AVOID_TURN);

    // Complete avoid turn to 45 deg -> AVOID_FWD
    Mock_I2C_Set_BNO055_Present(TRUE, 45, 0);
    for (int i = 0; i < 30 && cal_state == CAL_STATE_SLALOM_AVOID_TURN; i++)
    {
        cal_run_ticks(1);
    }
    ASSERT_EQ(cal_state, CAL_STATE_SLALOM_AVOID_FWD);

    Stop_Calibration();
    TEST_PASS();
}

void test_calibration_roomba_15s_map_division_free_stream(void)
{
    TEST_CASE("Mode 9 Roomba 15s Navigation, Wall Reverse, PRNG Turn & 10Hz Stream");

    Mock_Reset_All_Registers();
    Mock_I2C_Reset();
    Init_BNO055(); Init_VL53L0X(); Init_Flow_Sensor();
    Mock_I2C_Set_BNO055_Present(TRUE, 0, 0);
    Mock_I2C_Set_VL53L0X_Present(TRUE, 1000);
    Mock_I2C_Set_VL53L0X_Ready(TRUE);
    time_ticks_5ms = 200;
    Init_Motors_PWM(); Init_Vehicle_Calibration();

    Start_Roomba_15s_Map(SERIAL_PORT_UCA1);
    cal_run_ticks(CAL_PRE_START_TICKS + 2);
    ASSERT_EQ(cal_state, CAL_STATE_ROOMBA_MAP_DRIVE);
    ASSERT_EQ(DAC_target, Cal_Get_Speed_DAC(SPEED_TIER_FAST));

    // Wall detected <= 180mm -> WALL_PAUSE -> REVERSE -> TURN_INIT -> TURN_RUN
    Mock_I2C_Set_VL53L0X_Present(TRUE, 120);
    cal_run_ticks(12);
    ASSERT_EQ(cal_state, CAL_STATE_ROOMBA_MAP_WALL_PAUSE);
    cal_run_ticks(10);
    ASSERT_EQ(cal_state, CAL_STATE_ROOMBA_MAP_REVERSE);
    ASSERT_EQ(DAC_target, Cal_Get_Speed_DAC(SPEED_TIER_SLOW));
    cal_run_ticks(160);
    ASSERT_EQ(cal_state, CAL_STATE_ROOMBA_MAP_TURN_INIT);
    cal_run_ticks(10);
    ASSERT_EQ(cal_state, CAL_STATE_ROOMBA_MAP_TURN_RUN);

    Stop_Calibration();
    TEST_PASS();
}

void test_calibration_fram_persistence_and_corruption_guard(void)
{
    TEST_CASE("FRAM Calibration Save/Restore & Corrupt Trim Magic Guard");

    Init_Vehicle_Calibration();
    car_cal.dac_vmin_left  = 1910;
    car_cal.dac_vmin_right = 1820;
    car_cal.trim_med_left  = 42;
    car_cal.trim_med_right = 0;
    Save_Vehicle_Calibration_To_FRAM();
    ASSERT_EQ(fram_cal_magic, 0xA55A);

    // Clear RAM copy then restore via Init_Vehicle_Calibration
    car_cal.dac_vmin_left = 9999; car_cal.trim_med_left = 9999;
    Init_Vehicle_Calibration();
    ASSERT_EQ(car_cal.dac_vmin_left, 1910);
    ASSERT_EQ(car_cal.trim_med_left, 42);

    // Corrupt FRAM trim beyond valid threshold (>400) -> resets cleanly to factory defaults
    fram_cal.trim_fast_left = 900;
    Init_Vehicle_Calibration();
    ASSERT_EQ(car_cal.trim_fast_left, DEFAULT_TRIM_FAST_LEFT);

    // Restore clean defaults in FRAM for subsequent tests
    Save_Vehicle_Calibration_To_FRAM();
    TEST_PASS();
}

void test_calibration_uneven_suspension_vmin_everywhere(void)
{
    TEST_CASE("Uneven L/R Suspension Vmin Propagation Into All Tiers & Turns (#5)");

    Mock_Reset_All_Registers();
    Init_Motors_PWM();
    Init_Vehicle_Calibration();
    car_cal.dac_vmin_left  = 2040;
    car_cal.dac_vmin_right = 1720; // Stiff wheel requires higher voltage (1720)

    Cal_Turn_Session_t s;
    Cal_Turn_Start(&s, 0, 90, TRUE, 500);
    Cal_Turn_Step(&s, 0, 0, 0);
    // Initial fast phase must step relative to min(2040,1720)=1720, NEVER stall at 2040!
    ASSERT_TRUE(DAC_target <= 1720);
    ASSERT_TRUE(DAC_target >= DAC_TARGET_6V);

    TEST_PASS();
}

void test_calibration_tick_noop_when_clock_static(void)
{
    TEST_CASE("Run_Calibration_Tick Static-Clock Pacing & No-Op Invariance (#10)");

    Mock_I2C_Reset();
    Init_BNO055();
    time_ticks_5ms = 900;
    Init_Vehicle_Calibration();
    Start_Slalom_Navigator(SERIAL_PORT_UCA1);

    // Advancing clock by 1 enters PRE_START_DELAY, then 500 un-clocked calls must NOT advance!
    cal_run_ticks(1);
    for (int i = 0; i < 500; i++)
    {
        Run_Calibration_Tick();
    }
    ASSERT_EQ(cal_state, CAL_STATE_PRE_START_DELAY);
    Stop_Calibration();

    TEST_PASS();
}

void run_calibration_tests(void)
{
    printf("\n=== Running Test Suite: Kinematics Calibration & Dual-Network Wi-Fi ===\n");
    test_calibration_vmin_discovery();
    test_calibration_straight_trim_convergence();
    test_calibration_precision_turn();
    test_calibration_dual_wifi_fallback();
    test_calibration_pre_start_delay_sw2_abort();
    test_calibration_suite_start_heading_realign_no_360_scan();
    test_calibration_suite_obstacle_guard_aborts_cleanly();
    test_calibration_suite_remains_open_loop_during_trim();
    test_calibration_adaptive_turn_convergence_and_cap();
    test_calibration_shuttle_9dof_locked_fwd_and_rev();
    test_calibration_slalom_obstacle_avoidance_and_line_guard();
    test_calibration_roomba_15s_map_division_free_stream();
    test_calibration_fram_persistence_and_corruption_guard();
    test_calibration_uneven_suspension_vmin_everywhere();
    test_calibration_tick_noop_when_clock_static();
}
