//==============================================================================
// File Name: test_integration_unified.c
// Description: Multi-module edge-case integration suite spanning calibration,
//              serial/Wi-Fi, motors, I2C sensors, IR sensors, display/ISR
//              backlight, switches, and mode dispatching.
//==============================================================================

#include <stdio.h>
#include <string.h>
#include <limits.h>
#include "test/test_framework.h"
#include "test/mocks/mock_i2c.h"
#include "Include/macros.h"
#include "Include/ports.h"
#include "Include/functions.h"
#include "Include/sensor.h"
#include "Include/bno055.h"
#include "Include/vl53l0x.h"
#include "Include/optical_flow.h"
#include "Include/serial.h"
#include "Include/menus.h"
#include "Include/test_modes.h"
#include "Include/calibration.h"

extern volatile unsigned int time_ticks_5ms;
extern volatile unsigned int backlight_timer_ticks;
extern volatile unsigned char sw1_pressed_flag;
extern volatile unsigned char sw2_pressed_flag;
extern volatile Cal_State_t cal_state;
extern Vehicle_Calibration_t car_cal;
extern Vehicle_Calibration_t fram_cal;
extern unsigned int fram_cal_magic;
extern volatile unsigned int DAC_target;
extern volatile unsigned int DAC_data;
extern unsigned char left_bridge_dir;
extern unsigned char right_bridge_dir;
extern char display_line[DISPLAY_LINES][MAX_CHARS];
extern unsigned char mock_lcd_is_big_mid;
extern unsigned char iot_cmd_queue_count;
extern void Timer0_B0_ISR(void);

static void int_inject_uca0(const char *str)
{
    while (*str)
    {
        UCA0RXBUF = (uint16_t)(unsigned char)(*str);
        UCA0IV = 0x02;
        eUSCI_A0_ISR();
        str++;
    }
}

static void int_step_system(unsigned int ticks)
{
    for (unsigned int i = 0; i < ticks; i++)
    {
        Timer0_B0_ISR();
        Process_Serial_IO();
        Switches_Process();
        Run_Selected_Test_Mode();
        DAC_data = DAC_target;
    }
}

static void int_reset_baseline(void)
{
    Mock_Reset_All_Registers();
    Mock_I2C_Reset();
    time_ticks_5ms = 200;
    bat_voltage_hundredths = 800;
    ADC_Bat = 820;
    ADC_Thumb = 50; // Mode 0
    Init_Motors_PWM();
    Init_Menus();
    Display_Trigger_Backlight();
    Init_Calibration();
    Init_Vehicle_Calibration();
    Init_BNO055();
    Init_VL53L0X();
    Init_Flow_Sensor();
    Init_Serial();
    current_test_mode = TEST_MODE_PROJECT_9;
    test_mode_running = FALSE;
    Stop_Calibration();
    Mock_I2C_Set_BNO055_Present(TRUE, 0, 0);
    Mock_I2C_Set_VL53L0X_Present(TRUE, 1000);
    Mock_I2C_Set_VL53L0X_Ready(TRUE);
    Mock_I2C_Set_Flow_Bridge(TRUE, 0, 0);
    Mock_I2C_Set_Flow_Health(90, FLOW_HEALTH_FLAG_SPI_OK | FLOW_HEALTH_FLAG_SQUAL, 400);
}

// 1. E2E Suite Calibration -> FRAM -> Wi-Fi Motion Inherits Calibrated Profile
void test_int_suite_calibration_propagates_to_wifi_motion(void)
{
    TEST_CASE("Int 1: FRAM Vmin & Trim Propagates Into Wi-Fi Drive & Turns");
    int_reset_baseline();
    car_cal.dac_vmin_left  = 1980;
    car_cal.dac_vmin_right = 1760; // Uneven L/R -> effective Vmin = 1760
    car_cal.trim_med_left  = 44;
    car_cal.trim_med_right = 0;
    Save_Vehicle_Calibration_To_FRAM();
    Init_Vehicle_Calibration();

    iot_fsm_state = IOT_STATE_READY;
    int_inject_uca0("+IPD,0,10:^1234F0001\r\n");
    int_step_system(2);
    ASSERT_EQ(iot_fsm_state, IOT_STATE_EXECUTING_CMD);
    ASSERT_EQ(DAC_target, Cal_Get_Speed_DAC(SPEED_TIER_MED));
    ASSERT_EQ(LEFT_FORWARD_SPEED, PWM_FULL - 44);
    ASSERT_EQ(RIGHT_FORWARD_SPEED, PWM_FULL);
    TEST_PASS();
}

// 2. Wi-Fi Emergency Stop Preempts Active Slalom Mid-Obstacle-Bypass
void test_int_wifi_estop_preempts_slalom(void)
{
    TEST_CASE("Int 2: Wi-Fi ^1234S0000 Preempts Slalom Across Mode 7 Dispatch");
    int_reset_baseline();
    iot_fsm_state = IOT_STATE_READY;
    ADC_Thumb = 750; // Mode 7 (Slalom)
    int_step_system(1);

    sw1_pressed_flag = TRUE;
    int_step_system(CAL_PRE_START_TICKS + 2);
    ASSERT_EQ(cal_state, CAL_STATE_SLALOM_DRIVE);
    ASSERT_TRUE(LEFT_FORWARD_SPEED > 0);

    // Trigger obstacle avoid turn, then inject Wi-Fi stop while Mode 7 stays active!
    Mock_I2C_Set_VL53L0X_Present(TRUE, 150);
    int_step_system(12);
    ASSERT_EQ(cal_state, CAL_STATE_SLALOM_AVOID_TURN);

    backlight_timer_ticks = 0; TB3CCR1 = LCD_BACKLITE_OFF;
    int_inject_uca0("+IPD,0,10:^1234S0000\r\n");
    Process_Serial_IO();
    ASSERT_FALSE(Is_Calibration_Active());
    ASSERT_EQ(cal_state, CAL_STATE_IDLE);
    ASSERT_EQ(LEFT_FORWARD_SPEED, WHEEL_OFF);
    ASSERT_EQ(RIGHT_REVERSE_SPEED, WHEEL_OFF);
    ASSERT_EQ(TB3CCR1, LCD_BACKLITE_DIM);
    TEST_PASS();
}

// 3. Wi-Fi ^1234C0000 Preempts Active Project 9 Drive & Purges Queue
void test_int_wifi_calib_preempts_iot_drive(void)
{
    TEST_CASE("Int 3: Wi-Fi ^1234C0000 Preempts Project 9 Queue Into Pre-Start");
    int_reset_baseline();
    iot_fsm_state = IOT_STATE_READY;
    int_inject_uca0("+IPD,0,20:^1234F0005^1234B0005\r\n");
    int_step_system(2);
    ASSERT_EQ(iot_fsm_state, IOT_STATE_EXECUTING_CMD);
    ASSERT_EQ(iot_cmd_queue_count, 1);

    int_inject_uca0("+IPD,0,10:^1234C0000\r\n");
    int_step_system(1);
    ASSERT_EQ(iot_cmd_queue_count, 0);
    ASSERT_EQ(iot_fsm_state, IOT_STATE_READY);
    ASSERT_EQ(cal_state, CAL_STATE_PRE_START_DELAY);
    ASSERT_EQ(LEFT_FORWARD_SPEED, WHEEL_OFF);
    Stop_Calibration();
    TEST_PASS();
}

// 4. Concurrent Roomba 15s + Wi-Fi Reconnect Keep-Alive Coexistence
void test_int_roomba_and_wifi_reconnect_concurrent(void)
{
    TEST_CASE("Int 4: Roomba Mode 9 + Concurrent Wi-Fi Reconnect FSM Coexistence");
    int_reset_baseline();
    ADC_Thumb = 980; // Mode 9
    iot_fsm_state = IOT_STATE_READY;
    P3OUT |= IOT_LINK_CPU;
    int_step_system(1);

    sw1_pressed_flag = TRUE;
    int_step_system(CAL_PRE_START_TICKS + 2);
    ASSERT_EQ(cal_state, CAL_STATE_ROOMBA_MAP_DRIVE);

    // Wi-Fi drops mid-Roomba; reconnect AT FSM progresses without disrupting Roomba!
    int_inject_uca0("WIFI DISCONNECT\r\n");
    Process_Serial_IO();
    ASSERT_EQ(iot_fsm_state, IOT_STATE_QUERY_WIFI);

    int_step_system(IOT_AT_STEP_TICKS + 2);
    ASSERT_EQ(cal_state, CAL_STATE_ROOMBA_MAP_DRIVE);
    ASSERT_EQ(iot_fsm_state, IOT_STATE_WAIT_SCAN);
    Stop_Calibration();
    TEST_PASS();
}

// 5. Queued Wi-Fi Command Waits for Shuttle Completion Then Auto-Executes
void test_int_wifi_queue_defers_to_active_shuttle_then_runs(void)
{
    TEST_CASE("Int 5: Wi-Fi Command Defers During Shuttle Then Executes On Hold");
    int_reset_baseline();
    iot_fsm_state = IOT_STATE_READY;
    ADC_Thumb = 350; // Mode 3 (Shuttle)
    int_step_system(1);

    sw1_pressed_flag = TRUE;
    int_step_system(CAL_PRE_START_TICKS + 2);
    ASSERT_EQ(cal_state, CAL_STATE_SHUTTLE_FWD_RUN);

    // Wi-Fi command arrives while Shuttle actively owns motors
    int_inject_uca0("+IPD,0,10:^1234F0002\r\n");
    int_step_system(2);
    ASSERT_EQ(iot_cmd_queue_count, 1);
    ASSERT_EQ(cal_state, CAL_STATE_SHUTTLE_FWD_RUN);
    ASSERT_EQ(iot_fsm_state, IOT_STATE_READY);

    // Transition to SHUTTLE_DONE hold -> Wi-Fi automatically dismisses hold & runs!
    cal_state = CAL_STATE_SHUTTLE_DONE;
    int_step_system(2);
    ASSERT_FALSE(Is_Calibration_Active());
    ASSERT_EQ(iot_fsm_state, IOT_STATE_EXECUTING_CMD);
    ASSERT_EQ(iot_cmd_queue_count, 0);
    TEST_PASS();
}

// 6. Cal_Turn_Step Overshoot Across 0/360 Wraparound Boundary
void test_int_cal_turn_wraparound_overshoot_correction(void)
{
    TEST_CASE("Int 6: Cal_Turn_Step Overshoot Correction Across 355->15 Wraparound");
    int_reset_baseline();
    Cal_Turn_Session_t s;
    Cal_Turn_Start(&s, 355, 20, TRUE, 500); // Target = 15 deg

    // Approaches 14 deg with 55 dps -> triggers snub (delta = 10 ticks)
    ASSERT_FALSE(Cal_Turn_Step(&s, 14, 55, 10));
    // Overshoots to 23 deg (8 deg CW past 15) -> settles -> enters CCW CORRECT!
    for (int i = 0; i < 4 + TURN_SETTLE_TICKS; i++)
    {
        ASSERT_FALSE(Cal_Turn_Step(&s, 23, 0, 1U));
    }
    ASSERT_EQ(s.phase, TURN_PHASE_CORRECT);
    ASSERT_TRUE(LEFT_REVERSE_SPEED > 0 || RIGHT_FORWARD_SPEED > 0);

    // Corrects back to 15 deg -> finishes cleanly with first_settle_err == -8
    unsigned char done = FALSE;
    for (int i = 0; i < 40 && !done; i++)
    {
        done = Cal_Turn_Step(&s, 15, 0, 1U);
    }
    ASSERT_TRUE(done);
    ASSERT_EQ(s.first_settle_err, -8);
    ASSERT_EQ(s.final_err_deg, 0);
    TEST_PASS();
}

// 7. Cal_Turn_Step Max Micro-Correction Cap Guard
void test_int_cal_turn_max_corr_attempts_terminates(void)
{
    TEST_CASE("Int 7: Cal_Turn_Step Exits Cleanly After TURN_MAX_CORR_ATTEMPTS");
    int_reset_baseline();
    Cal_Turn_Session_t s;
    Cal_Turn_Start(&s, 0, 90, TRUE, 800);

    // Trigger initial snub at 90 then stay stuck at 96 (+6 error forever)
    Cal_Turn_Step(&s, 90, 0, 1);
    unsigned char done = FALSE;
    unsigned int t = 2;
    while (!done && t < 500)
    {
        done = Cal_Turn_Step(&s, 96, 0, t++);
    }
    ASSERT_TRUE(done);
    ASSERT_TRUE(t < 500);
    ASSERT_EQ(s.corr_attempts, TURN_MAX_CORR_ATTEMPTS);
    TEST_PASS();
}

// 8. Cal_Turn_Step Hard Timeout Safety Exit When Sensor Frozen
void test_int_cal_turn_hard_timeout_safety(void)
{
    TEST_CASE("Int 8: Cal_Turn_Step Hard Timeout Safety Stop on Frozen Heading");
    int_reset_baseline();
    Cal_Turn_Session_t s;
    Cal_Turn_Start(&s, 0, 90, TRUE, 120);

    ASSERT_FALSE(Cal_Turn_Step(&s, 0, 0, 50));
    ASSERT_TRUE(Cal_Turn_Step(&s, 0, 0, 120));
    ASSERT_EQ(LEFT_FORWARD_SPEED, WHEEL_OFF);
    ASSERT_EQ(DAC_target, DAC_BRAKE_VALUE);
    TEST_PASS();
}

// 9. Pre-Start LCD Countdown Visual Verification (WAIT 1.5s -> WAIT 0.0s)
void test_int_pre_start_lcd_countdown_display(void)
{
    TEST_CASE("Int 9: Pre-Start LCD Countdown WAIT x.xs -> HANDS OFF -> State");
    int_reset_baseline();
    ADC_Thumb = 650; // Mode 6 Turn Cal
    int_step_system(1);

    sw1_pressed_flag = TRUE;
    int_step_system(1);
    Test_Modes_Process_Display();
    ASSERT_EQ(strncmp(display_line[LINE_1], "WAIT 1.", 7), 0);
    ASSERT_EQ(strcmp(display_line[LINE_2], "HANDS OFF "), 0);
    ASSERT_EQ(strcmp(display_line[LINE_4], "SW2: ABORT"), 0);

    // Mid-countdown (~0.5s remaining: 104 ticks left -> WAIT 0.5s)
    int_step_system(195);
    Test_Modes_Process_Display();
    ASSERT_EQ(strncmp(display_line[LINE_1], "WAIT 0.5s", 9), 0);
    Stop_Calibration();
    TEST_PASS();
}

// 10. Optical Flow Stall During Active Shuttle Surfaced to FLOW_HEALTH_STALL
void test_int_flow_stall_mid_shuttle_surfaces_health(void)
{
    TEST_CASE("Int 10: Zero Optical Flow Deltas Mid-Shuttle Flags FLOW_HEALTH_STALL");
    int_reset_baseline();
    ADC_Thumb = 350; // Mode 3
    int_step_system(1);

    sw1_pressed_flag = TRUE;
    int_step_system(CAL_PRE_START_TICKS + 2);
    ASSERT_EQ(cal_state, CAL_STATE_SHUTTLE_FWD_RUN);

    // Keep delta=0, SQUAL=90 while Shuttle actively drives forward -> >=5 flow polls (20 ticks)
    Mock_I2C_Set_Flow_Bridge(TRUE, 0, 0);
    int_step_system(24);
    ASSERT_EQ(Flow_Get_Health(), FLOW_HEALTH_STALL);

    Stop_Calibration();
    Test_Modes_Process_Display();
    ASSERT_EQ(strncmp(display_line[LINE_4], "FLOW STALL", 10), 0);
    TEST_PASS();
}

// 11. Mode 6 Spin Exempt From Optical Flow Stall
void test_int_turn_cal_spin_no_false_flow_stall(void)
{
    TEST_CASE("Int 11: Mode 6 Adaptive Turn Spin With 0 Flow Deltas Never False-Stalls");
    int_reset_baseline();
    ADC_Thumb = 650; // Mode 6
    int_step_system(1);

    sw1_pressed_flag = TRUE;
    int_step_system(CAL_PRE_START_TICKS + 2);
    ASSERT_EQ(cal_state, CAL_STATE_ADAPT_TURN_RUN);

    Mock_I2C_Set_Flow_Bridge(TRUE, 0, 0);
    for (int i = 0; i < 10; i++)
    {
        Flow_Update_Odometry();
    }
    ASSERT_EQ(Flow_Get_Health(), FLOW_HEALTH_OK);
    Stop_Calibration();
    TEST_PASS();
}

// 12. Async VL53L0X Pending->Ready Edge Inside Slalom Drive
void test_int_vl53l0x_async_pending_to_obstacle_in_slalom(void)
{
    TEST_CASE("Int 12: Async ToF Ready=FALSE Preserves Safe Path Until Ready Obstacle");
    int_reset_baseline();
    ADC_Thumb = 750; // Mode 7
    Mock_I2C_Set_VL53L0X_Present(TRUE, 1200);
    Mock_I2C_Set_VL53L0X_Ready(TRUE);
    int_step_system(1);

    sw1_pressed_flag = TRUE;
    int_step_system(CAL_PRE_START_TICKS + 2);
    ASSERT_EQ(cal_state, CAL_STATE_SLALOM_DRIVE);

    // Sensor busy/not-ready with 100mm latched in mock hardware: must NOT trip early!
    Mock_I2C_Set_VL53L0X_Present(TRUE, 100);
    Mock_I2C_Set_VL53L0X_Ready(FALSE);
    int_step_system(20);
    ASSERT_EQ(cal_state, CAL_STATE_SLALOM_DRIVE);

    // Becomes ready -> next 50ms Slalom ToF poll catches obstacle -> AVOID_TURN
    Mock_I2C_Set_VL53L0X_Ready(TRUE);
    int_step_system(12);
    ASSERT_EQ(cal_state, CAL_STATE_SLALOM_AVOID_TURN);
    Stop_Calibration();
    TEST_PASS();
}

// 13. Motor Suite Open-Room Out-Of-Range (8190mm) Passes Clearance Check
void test_int_suite_out_of_range_8190mm_passes_guard(void)
{
    TEST_CASE("Int 13: Suite Treats 8190mm Out-Of-Range ToF as Open Clear Room");
    int_reset_baseline();
    Mock_I2C_Set_VL53L0X_Present(TRUE, 8190); // 8190mm = deepest open room
    Mock_I2C_Set_VL53L0X_Ready(TRUE);
    ADC_Thumb = 550; // Mode 5
    int_step_system(1);

    sw1_pressed_flag = TRUE;
    int_step_system(CAL_PRE_START_TICKS + 2);
    // Walk through Vmin L & R into SUITE_SCAN_ALIGN
    int_step_system(260); Mock_I2C_Set_BNO055_Present(TRUE, 0, 5); int_step_system(4);
    Mock_I2C_Set_BNO055_Present(TRUE, 0, 0); int_step_system(130);
    int_step_system(260); Mock_I2C_Set_BNO055_Present(TRUE, 0, -5); int_step_system(4);
    Mock_I2C_Set_BNO055_Present(TRUE, 0, 0); int_step_system(30);
    ASSERT_EQ(cal_state, CAL_STATE_SUITE_SCAN_ALIGN);

    for (int i = 0; i < 35 && cal_state == CAL_STATE_SUITE_SCAN_ALIGN; i++)
    {
        int_step_system(1);
    }
    // Must proceed to FAST_7CM (NOT abort as <220mm obstacle!)
    ASSERT_TRUE(cal_state == CAL_STATE_SUITE_FAST_7CM_INIT ||
                cal_state == CAL_STATE_SUITE_FAST_7CM_FWD);
    Stop_Calibration();
    TEST_PASS();
}

// 14. I2C Contention Prevention: Calibration Poll Suppresses Duplicate Ensure_Sensors Probe
void test_int_cal_i2c_flag_suppresses_redundant_probe(void)
{
    TEST_CASE("Int 14: Cal_Accessed_I2C_This_Tick Suppresses Redundant Probe (#10)");
    int_reset_baseline();
    Start_Slalom_Navigator(SERIAL_PORT_UCA1);
    int_step_system(2); // Calibration tick read IMU -> cal_accessed_i2c was consumed

    // Simulate runtime VL53L0X flag cleared; wait for a calibration tick WITH I2C access
    cal_state = CAL_STATE_SLALOM_DRIVE;
    vl53l0x_present = FALSE;
    // Tick where BNO055 polls (100 Hz): Cal_Accessed_I2C_This_Tick() == TRUE -> skips Ensure_Sensors!
    time_ticks_5ms++;
    Run_Calibration_Tick();
    ASSERT_TRUE(Cal_Accessed_I2C_This_Tick());
    ASSERT_FALSE(Cal_Accessed_I2C_This_Tick()); // Auto-cleared on read
    Stop_Calibration();
    TEST_PASS();
}

// 15. IR Calibration SW1 Delayed Countdown Renders LCD + Restores Backlight
void test_int_ir_cal_delayed_capture_lcd_and_backlight(void)
{
    TEST_CASE("Int 15: Mode 4 IR Cal Delayed Capture Renders WAIT LCD & Completes");
    int_reset_baseline();
    ADC_Thumb = 450; // Mode 4 (IR Cal)
    int_step_system(1);
    Advance_Calibration_Step(); // -> CAL_STEP_AMBIENT preview

    ADC_Left_Det = 123; ADC_Right_Det = 129;
    sw1_pressed_flag = TRUE;
    int_step_system(1);
    Test_Modes_Process_Display();
    ASSERT_EQ(strncmp(display_line[LINE_2], "WAIT 1.", 7), 0);

    // Expire backlight early then let 1.5s capture finish -> must wake backlight!
    backlight_timer_ticks = 0; TB3CCR1 = LCD_BACKLITE_OFF;
    int_step_system(300);
    ASSERT_EQ(cal_step, CAL_STEP_WHITE);
    ASSERT_EQ(cal_ambient_left, 123);
    ASSERT_EQ(TB3CCR1, LCD_BACKLITE_DIM);
    TEST_PASS();
}

// 16. Full Backlight Budget Lifecycle (Boot -> Off -> BigMid -> Off -> Dial -> SW2)
void test_int_backlight_full_lifecycle(void)
{
    TEST_CASE("Int 16: Full 5.0s Backlight Power Lifecycle Across All Wakeups (#9)");
    int_reset_baseline();
    ASSERT_EQ(TB3CCR1, LCD_BACKLITE_DIM);

    // 1000 ticks idle -> off
    int_step_system(LCD_BACKLITE_TIMEOUT_TICKS);
    ASSERT_EQ(TB3CCR1, LCD_BACKLITE_OFF);

    // BigMid screen swap wakes it for 5.0s, then expires
    Ensure_LCD_Big_Mid();
    ASSERT_EQ(TB3CCR1, LCD_BACKLITE_DIM);
    int_step_system(LCD_BACKLITE_TIMEOUT_TICKS);
    ASSERT_EQ(TB3CCR1, LCD_BACKLITE_OFF);

    // Dial move wakes it -> 700 ticks elapsed -> SW2 refreshes full 1000 ticks -> needs 1000 more to turn off
    ADC_Thumb = 850;
    int_step_system(700);
    ASSERT_EQ(TB3CCR1, LCD_BACKLITE_DIM);
    sw2_pressed_flag = TRUE;
    int_step_system(1);
    ASSERT_EQ(backlight_timer_ticks, LCD_BACKLITE_TIMEOUT_TICKS);
    int_step_system(500);
    ASSERT_EQ(TB3CCR1, LCD_BACKLITE_DIM);
    int_step_system(500);
    ASSERT_EQ(TB3CCR1, LCD_BACKLITE_OFF);
    TEST_PASS();
}

// 17. Chained F->R90->B Over Wi-Fi Exercises 9-DOF Lock + Deadtime + Overshoot Correct
void test_int_wifi_chained_fwd_turn_rev_all_features(void)
{
    TEST_CASE("Int 17: Wi-Fi Chain ^1234F0001^1234R0090^1234B0001 Unified Pipeline");
    int_reset_baseline();
    iot_fsm_state = IOT_STATE_READY;
    Mock_I2C_Set_BNO055_Present(TRUE, 10, 0);

    int_inject_uca0("+IPD,0,30:^1234F0001^1234R0090^1234B0001\r\n");
    Process_Serial_IO();
    ASSERT_EQ(iot_cmd_queue_count, 3);

    // Run 1s F0001 (200 ticks) with +5 drift -> Right stays higher than Left
    int_step_system(2);
    Mock_I2C_Set_BNO055_Present(TRUE, 15, 0);
    int_step_system(5);
    ASSERT_TRUE(LEFT_FORWARD_SPEED < RIGHT_FORWARD_SPEED);

    // Finish F0001 -> starts R0090 (target 105 deg from 15 deg lock)
    int_step_system(195);
    ASSERT_EQ(iot_cmd_queue_count, 1);
    // Right motor reversed -> enters deadtime on first tick then engages
    int_step_system(P7_DEADTIME_TICKS + 1);
    ASSERT_TRUE(LEFT_FORWARD_SPEED > 0 && RIGHT_REVERSE_SPEED > 0);

    // Complete R0090 cleanly at 105 deg -> moves onto B0001
    Mock_I2C_Set_BNO055_Present(TRUE, 105, 0);
    int_step_system(26);
    ASSERT_EQ(iot_cmd_queue_count, 0);
    ASSERT_EQ(iot_fsm_state, IOT_STATE_EXECUTING_CMD);

    // Clear Left reversal dead-time, drift +10 deg in Reverse -> Left Reverse > Right Reverse
    int_step_system(P7_DEADTIME_TICKS + 2);
    Mock_I2C_Set_BNO055_Present(TRUE, 115, 0);
    int_step_system(2);
    ASSERT_TRUE(LEFT_REVERSE_SPEED > RIGHT_REVERSE_SPEED);
    TEST_PASS();
}

// 18. 16-Bit Timer Wraparound (0xFFE0 -> 0x0040) Mid Pre-Start & Wi-Fi Execution
void test_int_16bit_tick_rollover_cross_module(void)
{
    TEST_CASE("Int 18: time_ticks_5ms Rollover Mid Pre-Start & Project 9");
    int_reset_baseline();
    time_ticks_5ms = UINT_MAX - 0x7FU;
    iot_fsm_state = IOT_STATE_READY;
    Start_Slalom_Navigator(SERIAL_PORT_UCA1);

    // Step across UINT_MAX -> 0 wraparound!
    int_step_system(CAL_PRE_START_TICKS + 2);
    ASSERT_TRUE(time_ticks_5ms < 0x0200U);
    ASSERT_EQ(cal_state, CAL_STATE_SLALOM_DRIVE);

    Stop_Calibration();
    int_inject_uca0("+IPD,0,10:^1234F0001\r\n");
    time_ticks_5ms = UINT_MAX - 0x6FU;
    int_step_system(210);
    ASSERT_EQ(iot_fsm_state, IOT_STATE_READY);
    TEST_PASS();
}

// 19. 5V Rail Power Sequencing Gate -> Delayed Online Recovery
void test_int_power_sequencing_5v_gate_recovery(void)
{
    TEST_CASE("Int 19: USB-First (<5V) Blocks I2C Then Recovers Above 5.00V");
    int_reset_baseline();
    bno055_present = FALSE; vl53l0x_present = FALSE; flow_sensor_present = FALSE;
    bat_voltage_hundredths = 450; // 4.50V -> unpowered 5V booster rail

    // Run 250 ticks below 5V -> sensors MUST remain unprobed/FALSE
    int_step_system(250);
    ASSERT_FALSE(bno055_present);

    // Battery turns ON -> climbs to 8.10V; after >1s readiness timer, sensors come online!
    bat_voltage_hundredths = 810;
    int_step_system(250);
    ASSERT_TRUE(bno055_present);
    ASSERT_TRUE(vl53l0x_present);
    ASSERT_TRUE(flow_sensor_present);
    TEST_PASS();
}

// 20. Runtime BNO055 Unplug Mid-Wi-Fi Turn Safely Falls Back
void test_int_bno055_unplug_mid_wifi_turn_fallback(void)
{
    TEST_CASE("Int 20: BNO055 Disconnect Mid-Wi-Fi Turn Never Hangs Execution");
    int_reset_baseline();
    iot_fsm_state = IOT_STATE_READY;
    int_inject_uca0("+IPD,0,10:^1234R0090\r\n");
    int_step_system(2);
    ASSERT_EQ(iot_fsm_state, IOT_STATE_EXECUTING_CMD);

    // Physical I2C unplug mid-turn
    Mock_I2C_Set_BNO055_Present(FALSE, 0, 0);
    int_step_system(IOT_TURN_90_TICKS + 10);
    ASSERT_EQ(iot_fsm_state, IOT_STATE_READY);
    ASSERT_EQ(LEFT_FORWARD_SPEED, WHEEL_OFF);
    TEST_PASS();
}

// 21. Slalom IR Line Boundary Guard -> Reverse -> +90 Turn -> New Heading Lock
void test_int_slalom_ir_boundary_reverse_turn_relock(void)
{
    TEST_CASE("Int 21: Slalom IR Line -> Locked Reverse -> +90 Turn -> Relock");
    int_reset_baseline();
    ADC_Thumb = 750; // Mode 7
    thresh_black_left = 400; thresh_black_right = 400;
    ADC_Left_Det = 200; ADC_Right_Det = 200;
    int_step_system(1);

    sw1_pressed_flag = TRUE;
    int_step_system(CAL_PRE_START_TICKS + 2);
    ASSERT_EQ(cal_state, CAL_STATE_SLALOM_DRIVE);

    // Cross black line on both sensors
    ADC_Left_Det = 700; ADC_Right_Det = 700;
    int_step_system(12);
    ASSERT_EQ(cal_state, CAL_STATE_SLALOM_LINE_REV);

    // Back off clear of line -> transitions to +90 LINE_TURN
    ADC_Left_Det = 200; ADC_Right_Det = 200;
    int_step_system(105);
    ASSERT_EQ(cal_state, CAL_STATE_SLALOM_LINE_TURN);

    Mock_I2C_Set_BNO055_Present(TRUE, 90, 0);
    int_step_system(30);
    ASSERT_EQ(cal_state, CAL_STATE_SLALOM_DRIVE);
    Stop_Calibration();
    TEST_PASS();
}

// 22. Shuttle Respects Custom Flow Scale Calibration (counts_per_cm)
void test_int_shuttle_custom_flow_scale(void)
{
    TEST_CASE("Int 22: Shuttle Honors Custom FRAM flow_counts_per_cm Scale");
    int_reset_baseline();
    car_cal.flow_counts_per_cm = 400; // 15cm = 6000 counts (instead of 12000!)
    ADC_Thumb = 350;
    int_step_system(1);

    sw1_pressed_flag = TRUE;
    int_step_system(CAL_PRE_START_TICKS + 2);
    ASSERT_EQ(cal_state, CAL_STATE_SHUTTLE_FWD_RUN);

    // 1 poll of 6500 counts (>= 6000) finishes forward leg!
    Mock_I2C_Set_Flow_Bridge(TRUE, 0, 6500);
    int_step_system(5);
    ASSERT_EQ(cal_state, CAL_STATE_SHUTTLE_PAUSE);
    Stop_Calibration();
    TEST_PASS();
}

// 23. Straight Lock Integral Windup Saturation Safety
void test_int_straight_lock_windup_bounded(void)
{
    TEST_CASE("Int 23: 9-DOF Straight Lock Integral Windup Bounded Across 200 Ticks");
    int_reset_baseline();
    Cal_Reset_Straight_PID(0);

    // Inject extreme +25 deg persistent drift for 250 ticks
    for (int i = 0; i < 250; i++)
    {
        Cal_Drive_Straight_Locked(SPEED_TIER_MED, 0, 25, 0, TRUE);
    }
    // Left PWM must stay >= PWM_FULL - 350 (650), never wraparound/underflow!
    ASSERT_TRUE(LEFT_FORWARD_SPEED >= (PWM_FULL - 350));
    ASSERT_TRUE(LEFT_FORWARD_SPEED <= PWM_FULL);
    ASSERT_EQ(RIGHT_FORWARD_SPEED, PWM_FULL);
    TEST_PASS();
}

// 24. Dial Exit Unlocks ALL Remaining *_DONE Passive Holds (Turn/Roomba)
void test_int_dial_exits_all_done_passive_holds(void)
{
    TEST_CASE("Int 24: Dial Turn Immediately Dismisses ADAPT_TURN & ROOMBA DONE Holds");
    int_reset_baseline();
    Cal_State_t dones[4] = {
        CAL_STATE_ADAPT_TURN_DONE,
        CAL_STATE_ROOMBA_MAP_DONE,
        CAL_STATE_SHUTTLE_DONE,
        CAL_STATE_TRIM_DONE
    };
    for (int i = 0; i < 4; i++)
    {
        ADC_Thumb = 550; int_step_system(1);
        cal_state = dones[i];
        ASSERT_TRUE(Is_Calibration_Finished_Hold());
        ADC_Thumb = 850; // Dial -> Sys Status
        int_step_system(1);
        ASSERT_FALSE(Is_Calibration_Active());
        ASSERT_EQ(current_test_mode, TEST_MODE_SYS_STATUS);
    }
    TEST_PASS();
}

// 25. ESP32 STAIP "0.0.0.0" vs Valid IPv4 Parsing, Link Bit & LCD Backlight
void test_int_esp32_0000_noip_vs_valid_ip_lifecycle(void)
{
    TEST_CASE("Int 25: ESP32 STAIP 0.0.0.0 Clears Link Then Valid IP Sets & Wakes LCD");
    int_reset_baseline();
    P3OUT |= IOT_LINK_CPU;
    int_inject_uca0("+CIFSR:STAIP,\"0.0.0.0\"\r\n");
    Process_Serial_IO();
    ASSERT_EQ((P3OUT & IOT_LINK_CPU), 0);
    ASSERT_EQ(strcmp(iot_ip_line1, "  NO IP   "), 0);

    backlight_timer_ticks = 0; TB3CCR1 = LCD_BACKLITE_OFF;
    int_inject_uca0("+CIFSR:STAIP,\"10.0.0.191\"\r\n");
    Process_Serial_IO();
    ASSERT_TRUE((P3OUT & IOT_LINK_CPU) != 0);
    ASSERT_EQ(TB3CCR1, LCD_BACKLITE_DIM);
    ASSERT_EQ(backlight_timer_ticks, LCD_BACKLITE_TIMEOUT_TICKS);
    TEST_PASS();
}

void run_integration_unified_tests(void)
{
    TEST_SUITE_START("Unified Multi-Module & Edge-Case Integration Suite");
    test_int_suite_calibration_propagates_to_wifi_motion();
    test_int_wifi_estop_preempts_slalom();
    test_int_wifi_calib_preempts_iot_drive();
    test_int_roomba_and_wifi_reconnect_concurrent();
    test_int_wifi_queue_defers_to_active_shuttle_then_runs();
    test_int_cal_turn_wraparound_overshoot_correction();
    test_int_cal_turn_max_corr_attempts_terminates();
    test_int_cal_turn_hard_timeout_safety();
    test_int_pre_start_lcd_countdown_display();
    test_int_flow_stall_mid_shuttle_surfaces_health();
    test_int_turn_cal_spin_no_false_flow_stall();
    test_int_vl53l0x_async_pending_to_obstacle_in_slalom();
    test_int_suite_out_of_range_8190mm_passes_guard();
    test_int_cal_i2c_flag_suppresses_redundant_probe();
    test_int_ir_cal_delayed_capture_lcd_and_backlight();
    test_int_backlight_full_lifecycle();
    test_int_wifi_chained_fwd_turn_rev_all_features();
    test_int_16bit_tick_rollover_cross_module();
    test_int_power_sequencing_5v_gate_recovery();
    test_int_bno055_unplug_mid_wifi_turn_fallback();
    test_int_slalom_ir_boundary_reverse_turn_relock();
    test_int_shuttle_custom_flow_scale();
    test_int_straight_lock_windup_bounded();
    test_int_dial_exits_all_done_passive_holds();
    test_int_esp32_0000_noip_vs_valid_ip_lifecycle();
}
