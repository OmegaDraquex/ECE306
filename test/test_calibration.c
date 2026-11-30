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

extern char display_line[DISPLAY_LINES][MAX_CHARS];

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
    Start_Motor_Suite(SERIAL_PORT_UCA1);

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

void test_calibration_suite_stale_tof_does_not_abort_trim(void)
{
    TEST_CASE("Motor Suite Flushes Stale Pre-Align ToF & Shows BLK Banner Only on Fresh Block");

    Mock_Reset_All_Registers();
    Mock_I2C_Reset();
    Init_BNO055();
    Init_VL53L0X();
    Init_Flow_Sensor();
    // Stale 90mm read captured before alignment while car angled toward side wall
    Mock_I2C_Set_VL53L0X_Present(TRUE, 90);
    Mock_I2C_Set_VL53L0X_Ready(TRUE);
    Mock_I2C_Set_BNO055_Present(TRUE, 120, 0);
    time_ticks_5ms = 200;
    Init_Motors_PWM();
    Init_Vehicle_Calibration();

    Start_Motor_Suite(SERIAL_PORT_UCA1);
    cal_run_ticks(CAL_PRE_START_TICKS + 1);
    cal_run_ticks(260); Mock_I2C_Set_BNO055_Present(TRUE, 120, 6); cal_run_ticks(4);
    Mock_I2C_Set_BNO055_Present(TRUE, 120, 0); cal_run_ticks(30 + 100);
    cal_run_ticks(260); Mock_I2C_Set_BNO055_Present(TRUE, 120, -6); cal_run_ticks(4);
    Mock_I2C_Set_BNO055_Present(TRUE, 120, 0); cal_run_ticks(30);
    ASSERT_EQ(cal_state, CAL_STATE_SUITE_SCAN_ALIGN);

    // Run 23 ticks (phase 0 align completes, enters phase 1 flush) while still stale 90mm,
    // then switch to fresh post-align 800mm clear corridor before phase 2 reads!
    cal_run_ticks(23);
    Mock_I2C_Set_VL53L0X_Present(TRUE, 800);
    cal_run_ticks(5);
    ASSERT_TRUE(cal_state >= CAL_STATE_SUITE_FAST_7CM_INIT &&
                cal_state <= CAL_STATE_SUITE_FAST_7CM_FWD);
    Stop_Calibration();

    // Now test genuine 100mm post-align block sets suite_blocked_abort & LCD "BLK <22cm "
    Mock_I2C_Set_VL53L0X_Present(TRUE, 100);
    Start_Motor_Suite(SERIAL_PORT_UCA1);
    cal_run_ticks(CAL_PRE_START_TICKS + 1);
    cal_run_ticks(260); Mock_I2C_Set_BNO055_Present(TRUE, 120, 6); cal_run_ticks(4);
    Mock_I2C_Set_BNO055_Present(TRUE, 120, 0); cal_run_ticks(30 + 100);
    cal_run_ticks(260); Mock_I2C_Set_BNO055_Present(TRUE, 120, -6); cal_run_ticks(4);
    Mock_I2C_Set_BNO055_Present(TRUE, 120, 0); cal_run_ticks(30);
    for (int i = 0; i < 35 && cal_state == CAL_STATE_SUITE_SCAN_ALIGN; i++)
    {
        cal_run_ticks(1);
    }
    ASSERT_EQ(cal_state, CAL_STATE_SUITE_DONE);
    {
        Cal_Display_Snapshot_t snap;
        Get_Cal_Display_Snapshot(&snap);
        ASSERT_TRUE(snap.suite_blocked_abort);
    }
    Stop_Calibration();

    TEST_PASS();
}

void test_turn_no_deadtime_snub_and_ballistic_convergence(void)
{
    TEST_CASE("Turns Skip Snub <=90dps, Oppose Spin >90dps, Early-Cut & Converge <=3deg");

    Mock_Reset_All_Registers();
    Mock_I2C_Reset();
    Init_Motors_PWM();
    Init_Vehicle_Calibration();

    // A: Moderate yaw (<= 90 dps) goes directly to SETTLE (zero wasted deadtime snub)
    Cal_Turn_Session_t s;
    Cal_Turn_Start(&s, 0, 90, TRUE, 600);
    ASSERT_FALSE(Cal_Turn_Step(&s, 88, 75, 1U));
    ASSERT_EQ(s.phase, TURN_PHASE_SETTLE);

    // B: Fast CW spin (>90 dps) overshoots to 95 (err = -5) while still moving CW (+140 dps):
    // Snub must STILL oppose spin (snub_cw = 0 CCW, NOT CW!), span past deadtime, and cut on yaw <= 25
    Cal_Turn_Start(&s, 0, 90, TRUE, 600);
    ASSERT_FALSE(Cal_Turn_Step(&s, 50, 180, 1U)); // Establishes spin_cw = 1
    ASSERT_FALSE(Cal_Turn_Step(&s, 95, 140, 1U)); // Overshoots at 140 dps -> SNUB opposing CW
    ASSERT_EQ(s.phase, TURN_PHASE_SNUB);
    ASSERT_EQ(s.snub_cw, 0);
    ASSERT_TRUE(s.snub_ticks_target >= P7_DEADTIME_TICKS + 2U);
    for (int i = 0; i < P7_DEADTIME_TICKS; i++)
    {
        Cal_Turn_Step(&s, 96, 80, 1U);
    }
    ASSERT_EQ(s.phase, TURN_PHASE_SNUB);
    // As soon as yaw drops <= 25 dps past deadtime, snub cuts early into SETTLE
    Cal_Turn_Step(&s, 96, 15, 1U);
    ASSERT_EQ(s.phase, TURN_PHASE_SETTLE);

    // C: Settle sees -6 deg overshoot -> ballistic micro-jog cuts off halfway at coast_cutoff -> lands in +/-3 deg
    for (int i = 0; i < TURN_SETTLE_TICKS; i++)
    {
        Cal_Turn_Step(&s, 96, 0, 1U);
    }
    ASSERT_EQ(s.phase, TURN_PHASE_CORRECT);
    Cal_Turn_Step(&s, 93, -30, 1U); // Halfway (3 <= 6>>1) with yaw >= 25 dps -> cuts early to SETTLE
    ASSERT_EQ(s.phase, TURN_PHASE_SETTLE);
    unsigned char done = FALSE;
    for (int i = 0; i < TURN_SETTLE_TICKS + 2 && !done; i++)
    {
        done = Cal_Turn_Step(&s, 91, 0, 1U); // Coasts to 91 deg (+1 deg error <= +/-3 tol)
    }
    ASSERT_TRUE(done);
    ASSERT_EQ(s.final_err_deg, -1);

    TEST_PASS();
}

void run_calibration_tests(void)
{
    printf("\n=== Running Test Suite: Kinematics Calibration & Dual-Network Wi-Fi ===\n");
    test_calibration_dual_wifi_fallback();
    test_calibration_pre_start_delay_sw2_abort();
    test_calibration_suite_start_heading_realign_no_360_scan();
    test_calibration_suite_obstacle_guard_aborts_cleanly();
    test_calibration_suite_remains_open_loop_during_trim();
    test_calibration_fram_persistence_and_corruption_guard();
    test_calibration_uneven_suspension_vmin_everywhere();
    test_calibration_tick_noop_when_clock_static();
    test_calibration_suite_stale_tof_does_not_abort_trim();
    test_turn_no_deadtime_snub_and_ballistic_convergence();
}
